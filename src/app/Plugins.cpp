#include "Plugins.hpp"

#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QJsonArray>
#include <QJsonDocument>
#include <QProcess>
#include <QProcessEnvironment>
#include <QSet>
#include <QStandardPaths>

namespace plugins {

QStringList folders() {
  QStringList out;
  // Listed folders first, so a test (or a plugin being written) can stand in
  // front of what is installed.
  const QString env = qEnvironmentVariable("FACECAD_PLUGINS");
  for (const QString& d : env.split(QDir::listSeparator(), Qt::SkipEmptyParts)) out << QDir::cleanPath(d);
  const QString data = QStandardPaths::writableLocation(QStandardPaths::AppDataLocation);
  if (!data.isEmpty()) out << QDir::cleanPath(data + "/plugins");
  out.removeDuplicates();
  return out;
}

namespace {

Arg::Type typeNamed(const QString& t, bool& ok) {
  ok = true;
  if (t == "choice") return Arg::Type::Choice;
  if (t == "bool")   return Arg::Type::Bool;
  if (t == "number") return Arg::Type::Number;
  if (t == "length") return Arg::Type::Length;
  if (t == "text")   return Arg::Type::Text;
  ok = false;
  return Arg::Type::Number;
}

}  // namespace

bool parseManifest(const QByteArray& json, const QString& dir, Plugin& out, QString& error) {
  QJsonParseError pe;
  const QJsonDocument doc = QJsonDocument::fromJson(json, &pe);
  if (pe.error != QJsonParseError::NoError) { error = "plugin.json: " + pe.errorString(); return false; }
  if (!doc.isObject()) { error = "plugin.json is not an object"; return false; }
  const QJsonObject o = doc.object();
  Plugin p;
  p.dir = dir;
  p.id = o.value("id").toString();
  p.name = o.value("name").toString(p.id);
  p.description = o.value("description").toString();
  for (const QJsonValue& v : o.value("command").toArray()) p.command << v.toString();
  if (p.id.isEmpty()) { error = "plugin.json has no id"; return false; }
  if (p.command.isEmpty() || p.command.front().isEmpty()) { error = "plugin.json has no command"; return false; }
  QSet<QString> seen;
  for (const QJsonValue& v : o.value("args").toArray()) {
    const QJsonObject a = v.toObject();
    Arg arg;
    arg.name = a.value("name").toString();
    if (arg.name.isEmpty() || seen.contains(arg.name)) {
      error = "plugin.json: an argument has no name, or one name is used twice";
      return false;
    }
    seen.insert(arg.name);
    arg.label = a.value("label").toString(arg.name);
    arg.tip = a.value("tip").toString();
    bool known = false;
    arg.type = typeNamed(a.value("type").toString("number"), known);
    if (!known) { error = "plugin.json: " + arg.name + " has an unknown type"; return false; }
    for (const QJsonValue& c : a.value("choices").toArray()) {
      // A choice is a plain string, or {"value": ..., "label": ...}.
      if (c.isString()) arg.choices.push_back({c.toString(), c.toString()});
      else arg.choices.push_back({c.toObject().value("value").toString(),
                                  c.toObject().value("label").toString(c.toObject().value("value").toString())});
    }
    if (arg.type == Arg::Type::Choice && arg.choices.empty()) {
      error = "plugin.json: " + arg.name + " is a choice with nothing to choose";
      return false;
    }
    arg.min = a.value("min").toDouble(arg.min);
    arg.max = a.value("max").toDouble(arg.max);
    arg.step = a.value("step").toDouble(arg.step);
    arg.decimals = a.value("decimals").toInt(arg.decimals);
    arg.initial = a.value("default").toVariant();
    if (!arg.initial.isValid() || arg.initial.isNull()) {
      switch (arg.type) {
        case Arg::Type::Choice: arg.initial = arg.choices.front().value; break;
        case Arg::Type::Bool:   arg.initial = false; break;
        case Arg::Type::Text:   arg.initial = QString(); break;
        default:                arg.initial = 0.0; break;
      }
    }
    p.args.push_back(std::move(arg));
  }
  out = std::move(p);
  return true;
}

std::vector<Plugin> discover(QStringList* problems) {
  std::vector<Plugin> out;
  QSet<QString> ids;
  for (const QString& folder : folders()) {
    const QDir root(folder);
    if (!root.exists()) continue;
    for (const QFileInfo& sub : root.entryInfoList(QDir::Dirs | QDir::NoDotAndDotDot, QDir::Name)) {
      QFile f(sub.absoluteFilePath() + "/plugin.json");
      if (!f.exists()) continue;
      if (!f.open(QIODevice::ReadOnly)) {
        if (problems) *problems << sub.fileName() + ": plugin.json cannot be read";
        continue;
      }
      Plugin p;
      QString err;
      // The folder as found (a link stays a link): it is where the command runs.
      if (!parseManifest(f.readAll(), sub.absoluteFilePath(), p, err)) {
        if (problems) *problems << sub.fileName() + ": " + err;
        continue;
      }
      if (ids.contains(p.id)) continue;
      ids.insert(p.id);
      out.push_back(std::move(p));
    }
  }
  return out;
}

QJsonObject startingValues(const Plugin& p, const QJsonObject& saved) {
  QJsonObject v;
  for (const Arg& a : p.args) {
    QJsonValue x = saved.value(a.name);
    // A kept value of the wrong kind, or a choice the plugin no longer offers,
    // falls back to the default rather than reaching the plugin.
    bool fits = !x.isUndefined() && !x.isNull();
    if (fits && a.type == Arg::Type::Bool) fits = x.isBool();
    if (fits && (a.type == Arg::Type::Number || a.type == Arg::Type::Length)) fits = x.isDouble();
    if (fits && a.type == Arg::Type::Text) fits = x.isString();
    if (fits && a.type == Arg::Type::Choice) {
      fits = false;
      for (const Choice& c : a.choices) fits = fits || c.value == x.toString();
    }
    v.insert(a.name, fits ? x : QJsonValue::fromVariant(a.initial));
  }
  return v;
}

RunResult run(const Plugin& p, const QString& documentPath, const QJsonObject& values, int timeoutMs) {
  RunResult r;
  const QString argsPath = documentPath + ".args.json";
  {
    QFile f(argsPath);
    if (!f.open(QIODevice::WriteOnly | QIODevice::Truncate)) {
      r.error = "Could not write the plugin's values to " + argsPath;
      return r;
    }
    f.write(QJsonDocument(values).toJson());
  }
  QProcess proc;
  proc.setWorkingDirectory(p.dir);
  QStringList arguments = p.command.mid(1);
  arguments << "--document" << documentPath << "--args" << argsPath;
  proc.start(p.command.front(), arguments);
  if (!proc.waitForStarted(10000)) {
    r.error = QString("%1 could not be started (%2): %3")
                  .arg(p.name, p.command.front(), proc.errorString());
    return r;
  }
  if (!proc.waitForFinished(timeoutMs)) {
    proc.kill();
    proc.waitForFinished(2000);
    r.error = QString("%1 took longer than %2 s and was stopped").arg(p.name).arg(timeoutMs / 1000);
    return r;
  }
  const QString out = QString::fromUtf8(proc.readAllStandardOutput());
  const QString err = QString::fromUtf8(proc.readAllStandardError()).trimmed();
  for (const QString& line : out.split('\n')) {
    const QString t = line.trimmed();
    if (t.startsWith("NOTE:")) r.notes << t.mid(5).trimmed();
  }
  if (proc.exitStatus() != QProcess::NormalExit || proc.exitCode() != 0) {
    QString tail = err.isEmpty() ? out.trimmed() : err;
    if (tail.size() > 1500) tail = "..." + tail.right(1500);
    r.error = QString("%1 failed (exit %2)%3").arg(p.name).arg(proc.exitCode())
                  .arg(tail.isEmpty() ? QString() : ":\n\n" + tail);
    return r;
  }
  r.ok = true;
  return r;
}

}  // namespace plugins
