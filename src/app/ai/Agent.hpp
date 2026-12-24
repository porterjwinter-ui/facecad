// A conversation with an AI, whichever it is and however it is reached.
//
// Three ways in, because there are three kinds of thing to connect to:
//
//   a subscription   its own program, installed and signed in by its owner:
//                    Claude Code, Codex. The app starts it and talks to it; it
//                    never sees, asks for or keeps the sign-in.
//   another agent    any program that speaks the Agent Client Protocol
//                    (opencode, Gemini CLI, Copilot and others).
//   an API           a key and an address: Claude, OpenAI, Gemini, and
//                    whatever answers like OpenAI's chat API.
//
// All of them get the same tools for the design (Tools.hpp) and say the same few
// things back. Beyond the design, a program is run just as it runs by itself --
// its own tools, settings, instructions and connections -- and one behind an API
// is given a shell and the web (Outside.hpp).
#pragma once

#include "Connections.hpp"
#include "Mcp.hpp"
#include "Media.hpp"

#include <QObject>
#include <QString>
#include <QStringList>

#include <functional>

namespace ai {

// Something it wants to do that is the person's to allow.
enum class Answer { No, Yes, Always };
struct Question {
  QString title;               // "Run a command"
  QString detail;              // the command itself
  bool    always = false;      // whether "from now on" is an answer
  std::function<void(Answer)> answer;
};

class Agent : public QObject {
  Q_OBJECT
public:
  using QObject::QObject;
  // One turn: said() as it comes, then exactly one of finished() and failed().
  virtual void send(const QString& text, const QList<Media>& media) = 0;
  // Give up the turn in hand. finished() follows.
  virtual void stop() = 0;
  // Sign in, where that is the program's to do (it opens the browser itself).
  virtual void signIn() {}
  virtual bool canSignIn() const { return false; }
  // What it calls this conversation, to be taken up again by that name later.
  // Empty for one that keeps none.
  virtual QString session() const { return {}; }

signals:
  void said(QString more);
  // Another passage begins: what comes is not the same sentence going on.
  void paused();
  // It did something outside the design: "Searching the web", and what for.
  void did(QString what, QString detail);
  void asks(ai::Question q);
  void finished();
  // `signIn`: signing in is what would put it right.
  void failed(QString why, bool signIn);
  void signedIn();
};

// The one for a connection, at work in `folder`. `mcp` and `tools` outlive it.
Agent* makeAgent(const Connection& c, Tools& tools, McpServer& mcp, const QString& folder, QObject* parent, const QString& session = {});
// Whether a conversation of that name is still there to go on with.
bool canResume(const Connection& c, const QString& session);
// The models a connection has, asked of it. Empty where it cannot say.
void modelsOf(const Connection& c, QObject* context, std::function<void(QStringList models, QString why)> done);

}  // namespace ai
