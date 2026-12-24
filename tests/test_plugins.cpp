// Plugins: manifests are read strictly, kept values that no longer fit fall
// back to the defaults, and a run hands the plugin the file and brings back
// what it says -- or why it failed, with the file left as it was.
#include "Plugins.hpp"

#include <QCoreApplication>
#include <QDir>
#include <QFile>
#include <QJsonObject>
#include <QTemporaryDir>

#include <cstdio>
#include <string>

static int failures = 0;
static void check(bool ok, const std::string& w) {
  std::printf("  %-64s %s\n", w.c_str(), ok ? "ok" : "FAIL");
  if (!ok) failures++;
}

static void write(const QString& path, const QByteArray& text) {
  QFile f(path);
  if (f.open(QIODevice::WriteOnly | QIODevice::Truncate)) f.write(text);
}

static QByteArray read(const QString& path) {
  QFile f(path);
  return f.open(QIODevice::ReadOnly) ? f.readAll() : QByteArray();
}

int main(int argc, char** argv) {
  QCoreApplication app(argc, argv);
  std::printf("plugins\n");

  const QByteArray good = R"({
    "id": "demo", "name": "Demo", "description": "says hello",
    "command": ["sh", "run.sh"],
    "args": [
      {"name": "body", "type": "choice", "choices": [{"value": "a", "label": "A"}, "b"]},
      {"name": "lefty", "type": "bool", "default": true},
      {"name": "len", "type": "length", "default": 12.5, "min": 0, "max": 100},
      {"name": "note", "type": "text", "default": "hi"}
    ]})";
  plugins::Plugin p;
  QString err;
  check(plugins::parseManifest(good, "/x", p, err), "a full manifest reads");
  check(p.id == "demo" && p.command == QStringList({"sh", "run.sh"}) && p.args.size() == 4,
        "with its id, command and four values");
  check(p.args[0].choices.size() == 2 && p.args[0].choices[1].label == "b",
        "a choice may be a plain string");
  check(p.args[0].initial.toString() == "a", "a choice with no default starts on its first");

  check(!plugins::parseManifest(R"({"name": "x", "command": ["sh"]})", "/x", p, err), "no id is refused");
  check(!plugins::parseManifest(R"({"id": "x", "command": []})", "/x", p, err), "no command is refused");
  check(!plugins::parseManifest(R"({"id": "x", "command": ["sh"], "args": [{"name": "a", "type": "colour"}]})",
                                "/x", p, err), "an unknown value type is refused");
  check(!plugins::parseManifest(R"({"id": "x", "command": ["sh"], "args": [{"name": "a"}, {"name": "a"}]})",
                                "/x", p, err), "a name used twice is refused");
  check(!plugins::parseManifest("{nope", "/x", p, err) && !err.isEmpty(), "broken JSON is refused, saying why");

  plugins::parseManifest(good, "/x", p, err);
  QJsonObject kept{{"body", "gone"}, {"lefty", false}, {"len", "long"}, {"extra", 1}};
  const QJsonObject v = plugins::startingValues(p, kept);
  check(v.value("body").toString() == "a", "a kept choice the plugin no longer offers falls back");
  check(v.value("lefty").toBool() == false, "a kept value that fits is used");
  check(v.value("len").toDouble() == 12.5, "a kept value of the wrong kind falls back");
  check(!v.contains("extra"), "a kept value the plugin does not ask for is dropped");

  // A real run: a shell plugin that appends to the file and reports a note.
  QTemporaryDir dir;
  write(dir.filePath("run.sh"),
        "doc=\"$2\"; args=\"$4\"\n"
        "grep -q '\"len\"' \"$args\" || exit 3\n"
        "printf ' changed' >> \"$doc\"\n"
        "echo 'NOTE: all done'\n"
        "echo 'ordinary output is not a note'\n");
  plugins::Plugin sh;
  plugins::parseManifest(good, dir.path(), sh, err);
  const QString doc = dir.filePath("design.fcad");
  write(doc, "design");
  const plugins::RunResult r = plugins::run(sh, doc, plugins::startingValues(sh, {}));
  check(r.ok, "the plugin runs, given the file and its values");
  check(read(doc) == "design changed", "and edits the file in place");
  check(r.notes == QStringList({"all done"}), "only NOTE: lines come back as notes");

  write(dir.filePath("run.sh"), "echo 'something broke' >&2\nexit 2\n");
  write(doc, "design");
  const plugins::RunResult bad = plugins::run(sh, doc, {});
  check(!bad.ok && bad.error.contains("something broke") && bad.error.contains("exit 2"),
        "a failing plugin reports its exit status and what it wrote");

  plugins::Plugin missing = sh;
  missing.command = QStringList({"no-such-program-for-facecad"});
  const plugins::RunResult none = plugins::run(missing, doc, {});
  check(!none.ok && none.error.contains("could not be started"), "a command that is not there says so");

  write(dir.filePath("run.sh"), "sleep 5\n");
  const plugins::RunResult slow = plugins::run(sh, doc, {}, 300);
  check(!slow.ok && slow.error.contains("longer than"), "a plugin that hangs is stopped");

  // Discovery reads $FACECAD_PLUGINS; a broken manifest is listed, not fatal.
  QTemporaryDir root;
  QDir(root.path()).mkpath("demo");
  QDir(root.path()).mkpath("broken");
  write(root.filePath("demo/plugin.json"), good);
  write(root.filePath("broken/plugin.json"), "{");
  qputenv("FACECAD_PLUGINS", root.path().toUtf8());
  QStringList problems;
  const auto found = plugins::discover(&problems);
  bool demo = false;
  for (const auto& f : found) demo = demo || (f.id == "demo" && f.dir.endsWith("demo"));
  check(demo, "a plugin in a listed folder is found, with its folder");
  check(problems.size() == 1 && problems.front().startsWith("broken"), "the broken one is named as not loaded");

  std::printf(failures ? "%d FAILED\n" : "all passed\n", failures);
  return failures ? 1 : 0;
}
