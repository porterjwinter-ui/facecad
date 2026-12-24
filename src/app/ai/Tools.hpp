// What an AI can do to the design, whichever AI it is.
//
// One set of tools, used by every connection: the ones that speak HTTP are
// handed the list directly, the ones that are programs of their own (Claude
// Code, Codex, an ACP agent) are handed it as an MCP server (Mcp.hpp). There
// is no second way in, so what one can do they all can.
//
// Modelling is not a tool for each command. run_command takes any command of
// the registry by its id, with the inputs it declares, and runs it through
// the command panel -- the same checks, the same expressions, the same one
// step for Undo as when a person does it. A command added to the app is one
// the AI has.
//
// Geometry is named by short references ("face:12", "profile:5/0") that stand
// for the durable keys the kernel keeps. They hold for as long as the app
// runs, across rebuilds.
#pragma once

#include "Media.hpp"

#include "Identity.hpp"

#include <QJsonArray>
#include <QJsonObject>
#include <QList>
#include <QObject>
#include <QString>

#include <functional>
#include <map>
#include <vector>

class MainWindow;

namespace ai {

struct ToolSpec {
  QString     name;
  QString     about;
  QJsonObject schema;        // JSON Schema of its arguments
  bool        reads = false; // looks, and changes nothing
};

struct ToolResult {
  QString      text;
  QList<Media> media;
  bool         failed = false;
};

class Tools : public QObject {
  Q_OBJECT
public:
  explicit Tools(MainWindow& window);
  static const QList<ToolSpec>& specs();
  // What an AI is told about the app before anything else, and about the
  // design whose folder it is at work in.
  static QString briefing(const QString& folder = {});
  // Runs it once the design can be read and changed (a rebuild may be going
  // on in the background), and says what came of it.
  void call(const QString& name, const QJsonObject& args, std::function<void(ToolResult)> done);
  // The same, now. For call() and the tests.
  ToolResult run(const QString& name, const QJsonObject& args);

  QString        refOf(const fc::ElementKey& k);
  bool           keyOf(const QString& ref, fc::ElementKey& out) const;

signals:
  // One was asked for: what it is, in a few words, for the person watching.
  void called(QString what);

private:
  ToolResult design();
  ToolResult geometry(const QJsonObject& a);
  ToolResult commands(const QJsonObject& a);
  ToolResult command(const QJsonObject& a);
  ToolResult sketch(const QJsonObject& a);
  ToolResult parameters(const QJsonObject& a);
  ToolResult steps(const QJsonObject& a);
  ToolResult insert(const QJsonObject& a);
  ToolResult look(const QJsonObject& a);
  ToolResult turntable(const QJsonObject& a);
  ToolResult measure(const QJsonObject& a);
  // What the model came to, for the end of an answer about a change.
  QJsonObject outcome() const;
  // Not while a person has something half done: why not, or empty.
  QString inTheWay() const;

  MainWindow& myWin;
  std::vector<fc::ElementKey>   myCells;     // face:N, edge:N, corner:N are these
  std::map<fc::ElementKey, int> myCellNo;
};

}  // namespace ai
