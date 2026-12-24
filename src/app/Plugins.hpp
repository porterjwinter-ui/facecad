#pragma once
#include <QJsonObject>
#include <QString>
#include <QStringList>
#include <QVariant>

#include <vector>

// Plugins: programs that change a design. Each one is a folder holding a
// plugin.json manifest -- its name, the command that runs it and the values it
// asks for -- and whatever the command needs. They are found in the plugins
// folder of the app's data (~/.local/share/facecad/plugins), and in any
// folders listed in $FACECAD_PLUGINS.
//
// A plugin is handed the design as a .fcad file and edits that file in place:
//
//     <command...> --document DESIGN.fcad --args VALUES.json
//
// run in the plugin's own folder. Exit status 0 is success, and then the file
// is read back into the design as ONE undoable step. Lines it prints that
// start "NOTE:" are shown to the user; on failure the end of what it wrote to
// stderr is. Because the design goes through the file format rather than an
// API, a plugin can be written in any language, and it cannot leave the
// design half changed: the file either reads back whole or nothing happens.
//
// This part knows nothing about windows, so it can be tested on its own.
namespace plugins {

struct Choice { QString value, label; };

struct Arg {
  enum class Type { Choice, Bool, Number, Length, Text };
  QString name, label, tip;
  Type type = Type::Number;
  QVariant initial;                 // the manifest's default
  std::vector<Choice> choices;      // for Choice
  double min = -1e9, max = 1e9, step = 1;
  int decimals = 2;
};

struct Plugin {
  QString id, name, description;
  QString dir;                      // the plugin's folder, where its command runs
  QStringList command;              // program then its own arguments
  std::vector<Arg> args;
};

// Where plugins are looked for, in order. The first is where new ones go.
QStringList folders();

// Every plugin in those folders. A folder whose manifest cannot be read is
// skipped, and why goes into `problems`. Ids are unique: the first one found wins.
std::vector<Plugin> discover(QStringList* problems = nullptr);

// Reads one manifest. False with `error` set if it is not usable.
bool parseManifest(const QByteArray& json, const QString& dir, Plugin& out, QString& error);

// The manifest's defaults, overlaid with `saved` where it names a value the
// plugin still asks for (a plugin may have changed since the values were kept).
QJsonObject startingValues(const Plugin& p, const QJsonObject& saved);

struct RunResult {
  bool ok = false;
  QString error;                    // why it failed, for the user
  QStringList notes;                // the plugin's NOTE: lines
};

// Runs the plugin on the design file at `documentPath`, which it edits in place.
RunResult run(const Plugin& p, const QString& documentPath, const QJsonObject& values,
              int timeoutMs = 120000);

}  // namespace plugins
