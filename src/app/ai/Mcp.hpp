// The tools, for programs that are not this one.
//
// Claude Code, Codex and every ACP agent take tools as an MCP server they
// start themselves. What they start is this same program with --mcp: a pipe
// and nothing more, from its standard input and output to a local socket the
// running window listens on. So the tools run in the window, on the design
// that is open, and the person sees each one happen.
//
// The socket is the user's own (nobody else on the machine can open it), and
// its name is made afresh for each window.
#pragma once

#include "Tools.hpp"

#include <QHash>
#include <QLocalServer>
#include <QObject>

class QLocalSocket;

namespace ai {

class McpServer : public QObject {
  Q_OBJECT
public:
  McpServer(Tools& tools, QObject* parent);
  ~McpServer() override;
  bool    listening() const { return myServer.isListening(); }
  // What a program starts to reach it.
  QString     program() const;
  QStringList arguments() const { return {"--mcp", myServer.serverName()}; }

  // One message, and the answer to it (nothing for a notification). `done` may
  // be called later: a tool can have to wait for a rebuild.
  void answer(const QJsonObject& message, std::function<void(QJsonObject)> done);

private:
  void join(QLocalSocket* s);
  Tools&       myTools;
  QLocalServer myServer;
  QHash<QLocalSocket*, QByteArray> myHeard;
};

// facecad --mcp <socket>: the pipe. Returns the program's exit status.
int relay(const QString& socket);

}  // namespace ai
