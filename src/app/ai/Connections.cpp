#include "Connections.hpp"

#include "Preferences.hpp"

#include <QCollator>
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QSaveFile>
#include <QStandardPaths>
#include <QUuid>

#include <algorithm>

namespace ai {
namespace {

using Kind = Connection::Kind;

const struct { Kind kind; const char* word; } kWords[] = {
    {Kind::ClaudeCode, "claude-code"}, {Kind::Codex, "codex"}, {Kind::Acp, "acp"}, {Kind::ClaudeApi, "claude-api"},
    {Kind::OpenAiApi, "openai-api"}, {Kind::GeminiApi, "gemini-api"}, {Kind::ChatApi, "chat-api"}};
QString word(Kind k) { for (const auto& w : kWords) if (w.kind == k) return w.word; return {}; }

QString file() { return QFileInfo(Preferences::path()).absolutePath() + "/ai.json"; }

QJsonObject load() {
  QFile f(file());
  return f.open(QIODevice::ReadOnly) ? QJsonDocument::fromJson(f.readAll()).object() : QJsonObject();
}
void store(const QJsonObject& o) {
  QSaveFile f(file());
  if (!f.open(QIODevice::WriteOnly)) return;
  // Before anything is in it: there are keys here.
  f.setPermissions(QFileDevice::ReadOwner | QFileDevice::WriteOwner);
  f.write(QJsonDocument(o).toJson());
  f.commit();
}

// The program by its name, or where its own desktop app keeps it. Of several
// versions side by side, the newest.
QString findProgram(const QString& name, const QStringList& places) {
  const QString home = QDir::homePath();
  if (const QString p = QStandardPaths::findExecutable(name); !p.isEmpty()) return p;
  if (const QString p = QStandardPaths::findExecutable(name, {home + "/.local/bin", home + "/." + name + "/bin", "/usr/local/bin", "/opt/homebrew/bin"}); !p.isEmpty())
    return p;
  for (const QString& place : places) {
    // A path with * for any one folder.
    QStringList at{""};
    const QStringList parts = QDir::fromNativeSeparators(place).split('/', Qt::SkipEmptyParts);
    for (int i = 0; i < parts.size(); ++i) {
      QStringList next;
      for (const QString& a : at) {
        const QString base = a.isEmpty() && !parts[i].contains(':') ? "/" : a.isEmpty() ? "" : a + "/";
        if (parts[i] != "*") { if (QFileInfo::exists(base + parts[i])) next << base + parts[i]; continue; }
        QStringList folders = QDir(base).entryList(QDir::Dirs | QDir::NoDotAndDotDot);
        QCollator order;
        order.setNumericMode(true);
        std::sort(folders.begin(), folders.end(), [&](const QString& x, const QString& y) { return order.compare(x, y) > 0; });
        for (const QString& d : folders) next << base + d;
      }
      at = next;
    }
    for (const QString& p : at) if (QFileInfo(p).isExecutable() && QFileInfo(p).isFile()) return p;
  }
  return {};
}

QList<Connection> builtIn() {
  const QString home = QDir::homePath(), data = QStandardPaths::writableLocation(QStandardPaths::GenericDataLocation);
  const QString config = QStandardPaths::writableLocation(QStandardPaths::GenericConfigLocation);
  const QString roaming = qEnvironmentVariable("APPDATA");
  QList<Connection> out;
  auto add = [&](Kind k, const char* id, const char* name, const QString& program = {}, const QStringList& args = {}) {
    Connection c;
    c.kind = k; c.id = id; c.name = name; c.program = program; c.arguments = args; c.ask = c.isApi();
    out << c;
  };
  add(Kind::ClaudeCode, "claude-code", "Claude", findProgram("claude", {
      config + "/Claude/claude-code/*/*/claude", config + "/Claude/claude-code/*/claude",
      home + "/Library/Application Support/Claude/claude-code/*/claude.app/Contents/MacOS/claude",
      roaming + "/Claude/claude-code/*/claude.exe"}));
  add(Kind::Codex, "codex", "Codex", findProgram("codex", {
      "/usr/lib/chatgpt/resources/codex", "/opt/chatgpt/resources/codex", "/Applications/ChatGPT.app/Contents/Resources/codex",
      "/Applications/Codex.app/Contents/Resources/codex"}));
  // The other agents, where they are installed.
  const struct { const char *id, *name, *program; QStringList args; } others[] = {
      {"opencode", "opencode", "opencode", {"acp"}},
      {"gemini-cli", "Gemini CLI", "gemini", {"--acp"}},
      {"copilot", "Copilot", "copilot", {"--acp"}},
      {"qwen", "Qwen Code", "qwen", {"--acp"}}};
  for (const auto& o : others)
    if (const QString p = findProgram(o.program, {}); !p.isEmpty()) add(Kind::Acp, o.id, o.name, p, o.args);
  add(Kind::ClaudeApi, "claude-api", "Claude API");
  add(Kind::OpenAiApi, "openai-api", "OpenAI API");
  add(Kind::GeminiApi, "gemini-api", "Gemini API");
  return out;
}

void read(Connection& c, const QJsonObject& o) {
  // What was found on the computer is looked for each time, unless it was
  // given by hand: a program moves when it is updated.
  if (o.contains("name")) c.name = o["name"].toString();
  if (o.contains("program")) c.program = o["program"].toString();
  if (o.contains("arguments")) { c.arguments.clear(); for (const auto& a : o["arguments"].toArray()) c.arguments << a.toString(); }
  c.address = o["address"].toString();
  c.key = o["key"].toString();
  c.model = o["model"].toString();
  c.ask = o["ask"].toBool(c.isApi());
}

}  // namespace

QString Connection::keyInUse() const {
  if (!key.isEmpty()) return key;
  switch (kind) {
    case Kind::ClaudeApi: return qEnvironmentVariable("ANTHROPIC_API_KEY");
    case Kind::OpenAiApi: return qEnvironmentVariable("OPENAI_API_KEY");
    case Kind::GeminiApi: return qEnvironmentVariable("GEMINI_API_KEY", qEnvironmentVariable("GOOGLE_API_KEY"));
    default:              return {};
  }
}

QString Connection::addressInUse() const {
  QString a = address;
  if (a.isEmpty())
    a = kind == Kind::ClaudeApi ? "https://api.anthropic.com/v1" : kind == Kind::OpenAiApi ? "https://api.openai.com/v1"
      : kind == Kind::GeminiApi ? "https://generativelanguage.googleapis.com/v1beta" : "";
  while (a.endsWith('/')) a.chop(1);
  return a;
}

bool Connection::ready() const {
  if (!isApi()) return !program.isEmpty();
  // A model on this computer (Ollama, LM Studio) wants no key.
  if (kind == Kind::ChatApi) return !address.isEmpty() && !model.isEmpty();
  return !keyInUse().isEmpty();
}

bool Connection::takesVideo() const {
  return kind == Kind::GeminiApi || (kind == Kind::OpenAiApi && (model.isEmpty() || model.contains("astra")) &&
                                     !model.startsWith("gpt-6-") && !model.startsWith("gpt-6.2-"));
}

QList<Connection> connections() {
  QList<Connection> out = builtIn();
  const QJsonArray kept = load()["connections"].toArray();
  for (const auto& v : kept) {
    const QJsonObject o = v.toObject();
    bool known = false;
    for (Connection& c : out) if (c.id == o["id"].toString()) { read(c, o); known = true; }
    if (known) continue;
    Connection c;
    c.id = o["id"].toString();
    bool ok = false;
    for (const auto& w : kWords) if (o["kind"].toString() == w.word) { c.kind = w.kind; ok = true; }
    if (!ok || c.id.isEmpty()) continue;
    read(c, o);
    // (One that was found when it was set up, and has gone since.)
    if (!c.name.isEmpty()) out << c;
  }
  return out;
}

void saveConnection(const Connection& c) {
  QJsonObject all = load();
  QJsonArray kept;
  for (const auto& v : all["connections"].toArray()) if (v.toObject()["id"].toString() != c.id) kept << v;
  QJsonObject o{{"id", c.id}, {"kind", word(c.kind)}, {"key", c.key}, {"model", c.model}, {"address", c.address}, {"ask", c.ask}};
  Connection found;
  for (const Connection& b : builtIn()) if (b.id == c.id) found = b;
  if (c.name != found.name) o["name"] = c.name;
  if (c.program != found.program) o["program"] = c.program;
  if (c.arguments != found.arguments) o["arguments"] = QJsonArray::fromStringList(c.arguments);
  kept << o;
  all["connections"] = kept;
  store(all);
}

void removeConnection(const QString& id) {
  QJsonObject all = load();
  QJsonArray kept;
  for (const auto& v : all["connections"].toArray()) if (v.toObject()["id"].toString() != id) kept << v;
  all["connections"] = kept;
  store(all);
}

Connection newConnection(Connection::Kind kind) {
  Connection c;
  c.kind = kind;
  c.id = QUuid::createUuid().toString(QUuid::WithoutBraces);
  c.ask = c.isApi();
  return c;
}

int columnWidth() { return std::clamp(load()["width"].toInt(380), 320, 900); }
void keepColumnWidth(int px) {
  QJsonObject all = load();
  all["width"] = px;
  store(all);
}

QString chosenConnection() {
  const QString kept = load()["chosen"].toString();
  QString first;
  for (const Connection& c : connections()) {
    if (!c.ready()) continue;
    if (c.id == kept) return kept;
    if (first.isEmpty()) first = c.id;
  }
  return first;
}

void chooseConnection(const QString& id) {
  QJsonObject all = load();
  all["chosen"] = id;
  store(all);
}

}  // namespace ai
