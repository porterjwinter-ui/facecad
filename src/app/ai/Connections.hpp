// What the AI card can talk to.
//
// The subscriptions found on this computer are there without being set up.
// The rest are kept in ai.json beside the preferences, readable by its owner
// alone since keys are in it. A key can also come from the environment
// (ANTHROPIC_API_KEY, OPENAI_API_KEY, GEMINI_API_KEY) and is then not written
// down at all.
#pragma once

#include <QList>
#include <QString>
#include <QStringList>

namespace ai {

struct Connection {
  enum class Kind { ClaudeCode, Codex, Acp, ClaudeApi, OpenAiApi, GeminiApi, ChatApi };
  Kind        kind = Kind::ClaudeCode;
  QString     id;             // stable: what the choice is remembered by
  QString     name;
  QString     program;        // of a program: what is started ...
  QStringList arguments;      // ... and with what
  QString     address;        // of an API: where it is
  QString     key;
  QString     model;          // empty: whatever it uses unasked
  // Whether it asks before it runs a command or changes a file. A program has
  // its own judgement of what is safe and asks when in doubt; a bare API has
  // none, so there it is on unless turned off.
  bool        ask = false;
  bool operator==(const Connection&) const = default;

  bool isApi() const { return kind >= Kind::ClaudeApi; }
  // Set up far enough to be used.
  bool ready() const;
  // Takes a video as a video.
  bool takesVideo() const;
  QString keyInUse() const;   // its own, else the environment's
  QString addressInUse() const;
};

// Every connection there can be, ready or not, in the order they are listed.
QList<Connection> connections();
void saveConnection(const Connection& c);
void removeConnection(const QString& id);
Connection newConnection(Connection::Kind kind);

QString chosenConnection();
void    chooseConnection(const QString& id);

// How wide the column was left.
int  columnWidth();
void keepColumnWidth(int px);

}  // namespace ai
