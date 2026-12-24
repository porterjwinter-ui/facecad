// What an AI that is only an address and a key has beyond the design: a shell
// (and with it Python and everything else on this computer) and the web.
//
// The ones that are programs of their own bring all this with them, with
// their own rules for it. Here there are none but this app's, so a command is
// put to the person first, unless they have said not to ask.
#pragma once

#include "Tools.hpp"

#include <QPointer>
#include <QProcess>

namespace ai {

class Outside : public QObject {
  Q_OBJECT
public:
  Outside(const QString& folder, QObject* parent) : QObject(parent), myFolder(folder) {}
  static ToolSpec shell();
  static ToolSpec page();          // for one with no web tools of its own
  static bool     has(const QString& name) { return name == "shell" || name == "read_page"; }
  void call(const QString& name, const QJsonObject& args, std::function<void(ToolResult)> done);
  void stop();                     // whatever is running

private:
  void run(const QString& command, int seconds, std::function<void(ToolResult)> done);
  void read(const QString& address, std::function<void(ToolResult)> done);
  QString            myFolder;
  QPointer<QProcess> myProcess;
};

}  // namespace ai
