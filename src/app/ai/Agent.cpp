// The connections that are programs of their own: Claude Code, Codex, and any
// agent that speaks ACP. Each is started once for a conversation, given the
// design's tools as an MCP server, and talked to in lines of JSON. (The ones
// that are an address and a key are in Api.cpp.)
//
// Each runs as it does in a terminal, with whatever its owner has set up for it.
// What it would ask there it asks here (Agent::asks); the design's own tools it
// need not ask about.
#include "Agent.hpp"

#include "Api.hpp"

#include <QDesktopServices>
#include <QDir>
#include <QDirIterator>
#include <QFileInfo>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QPointer>
#include <QProcess>
#include <QRegularExpression>
#include <QTemporaryDir>
#include <QUrl>
#include <QUuid>

namespace ai {
namespace {

// What a tool is called in the program's own words, as the design's: "facecad"
// is somewhere in the name of each.
bool isOurs(const QString& name) {
  if (name.contains("facecad", Qt::CaseInsensitive)) return true;
  for (const ToolSpec& t : Tools::specs()) if (name == t.name) return true;
  return false;
}

QJsonObject pictureBlock(const Media& m, bool claude) {
  QString mime;
  const QString data = QString::fromLatin1(encoded(m.image, &mime).toBase64());
  if (claude) return {{"type", "image"}, {"source", QJsonObject{{"type", "base64"}, {"media_type", mime}, {"data", data}}}};
  return {{"type", "image"}, {"mimeType", mime}, {"data", data}};
}

// Where a program keeps the conversation of that name. (The name may come out of
// a design someone else made: it is a name and never a path.)
QString sessionFile(const Connection& c, const QString& session) {
  static const QRegularExpression name("^[0-9a-fA-F-]{16,64}$");
  if (!name.match(session).hasMatch()) return {};
  auto home = [](const char* variable, const char* usual) {
    const QString set = qEnvironmentVariable(variable);
    return set.isEmpty() ? QDir::home().filePath(usual) : set;
  };
  if (c.kind == Connection::Kind::ClaudeCode) {
    const QDir all(home("CLAUDE_CONFIG_DIR", ".claude") + "/projects");
    for (const QString& d : all.entryList(QDir::Dirs | QDir::NoDotAndDotDot))
      if (const QString f = all.filePath(d + "/" + session + ".jsonl"); QFileInfo(f).isFile()) return f;
  } else if (c.kind == Connection::Kind::Codex) {
    QDirIterator it(home("CODEX_HOME", ".codex") + "/sessions", {"*" + session + ".jsonl"}, QDir::Files, QDirIterator::Subdirectories);
    if (it.hasNext()) return it.next();
  }
  return {};
}

// A program that is written JSON a line at a time and answers the same way.
class Program : public Agent {
public:
  Program(const Connection& c, McpServer& mcp, const QString& folder) : my(c), myMcp(mcp), myFolder(folder) {
    QDir().mkpath(folder);
    myProcess.setWorkingDirectory(folder);
    QProcessEnvironment env = QProcessEnvironment::systemEnvironment();
    // A subscription is what was asked for: a key left in the environment
    // would be billed instead. And started from inside another agent's
    // session, it is not part of that one.
    if (c.kind == Connection::Kind::ClaudeCode)
      for (const QString& k : env.keys())
        if (k == "ANTHROPIC_API_KEY" || k == "ANTHROPIC_AUTH_TOKEN" || k == "ANTHROPIC_BASE_URL" || k == "CLAUDECODE" || k.startsWith("CLAUDE_CODE_")) env.remove(k);
    if (c.kind == Connection::Kind::Codex) env.remove("OPENAI_API_KEY");
    myProcess.setProcessEnvironment(env);
    connect(&myProcess, &QProcess::readyReadStandardOutput, this, [this] {
      myHeard += myProcess.readAllStandardOutput();
      for (qsizetype nl; (nl = myHeard.indexOf('\n')) >= 0;) {
        const QByteArray line = myHeard.left(nl);
        myHeard.remove(0, nl + 1);
        if (const QJsonDocument d = QJsonDocument::fromJson(line); d.isObject()) heard(d.object());
      }
    });
    connect(&myProcess, &QProcess::readyReadStandardError, this, [this] {
      myComplaint = (myComplaint + QString::fromUtf8(myProcess.readAllStandardError())).right(2000);
    });
    connect(&myProcess, &QProcess::errorOccurred, this, [this](QProcess::ProcessError e) {
      if (e == QProcess::FailedToStart) lost(QString("%1 could not be started").arg(my.name));
    });
    connect(&myProcess, &QProcess::finished, this, [this] {
      const QString last = myComplaint.trimmed().section('\n', -1).left(300);
      lost(last.isEmpty() ? my.name + " closed" : my.name + ": " + last);
    });
  }
  ~Program() override {
    myProcess.disconnect(this);
    myProcess.closeWriteChannel();
    if (myProcess.state() != QProcess::NotRunning) { myProcess.terminate(); if (!myProcess.waitForFinished(800)) { myProcess.kill(); myProcess.waitForFinished(500); } }
  }

  QString session() const override { return mySession; }
  void resume(const QString& session) { mySession = session; }

protected:
  virtual void heard(const QJsonObject& m) = 0;
  // The program has gone: what was known of the conversation in it goes too.
  virtual void forget() {}
  void start(const QStringList& args) {
    if (myProcess.state() != QProcess::NotRunning) return;
    myComplaint.clear();
    myHeard.clear();
    myProcess.start(my.program, args);
  }
  bool running() const { return myProcess.state() != QProcess::NotRunning; }
  void say(const QJsonObject& o) { myProcess.write(QJsonDocument(o).toJson(QJsonDocument::Compact) + '\n'); }
  void begin() { myBusy = true; }
  void done() { if (myBusy) { myBusy = false; emit finished(); } }
  void lost(const QString& why, bool signIn = false) { forget(); if (myBusy) { myBusy = false; emit failed(why, signIn); } }
  void refuse(const QString& why, bool signIn = false) { if (myBusy) { myBusy = false; emit failed(why, signIn); } }
  bool busy() const { return myBusy; }

  Connection my;
  McpServer& myMcp;
  QString    myFolder;
  QProcess   myProcess;
  QString    mySession;          // outlives the program: started again, it goes on with it

private:
  QByteArray myHeard;
  QString    myComplaint;
  bool       myBusy = false;
};

// ----------------------------------------------------------------- Claude Code

// What a tool of Claude Code's own is doing, in a person's words.
std::pair<QString, QString> doing(const QString& tool, const QJsonObject& in) {
  auto file = [&](const char* key) { return QFileInfo(in[QLatin1String(key)].toString()).fileName(); };
  if (tool == "Bash" || tool == "PowerShell") return {"Running", in["command"].toString()};
  if (tool == "WebSearch") return {"Searching the web", in["query"].toString()};
  if (tool == "WebFetch") return {"Reading", in["url"].toString()};
  if (tool == "Read") return {"Reading", file("file_path")};
  if (tool == "Write") return {"Writing", file("file_path")};
  if (tool == "Edit" || tool == "NotebookEdit") return {"Editing", file(tool == "Edit" ? "file_path" : "notebook_path")};
  if (tool == "Glob" || tool == "Grep") return {"Looking for", in["pattern"].toString()};
  if (tool == "Agent" || tool == "Task") return {"Handing on", in["description"].toString()};
  if (tool == "Skill") return {"Skill", in["skill"].toString()};
  if (tool == "ToolSearch" || tool == "TodoWrite" || tool.startsWith("Task")) return {};
  if (tool.startsWith("mcp__")) return {tool.section("__", 2).replace('_', ' '), tool.section("__", 1, 1)};
  return {tool, {}};
}

class ClaudeCode : public Program {
public:
  using Program::Program;
  bool canSignIn() const override { return true; }
  void signIn() override {
    auto* p = new QProcess(this);
    p->setWorkingDirectory(myFolder);
    p->setProcessEnvironment(myProcess.processEnvironment());
    connect(p, &QProcess::finished, this, [this, p](int status) { p->deleteLater(); if (!status) emit signedIn(); });
    p->start(my.program, {"auth", "login"});
  }
  void send(const QString& text, const QList<Media>& media) override {
    begin();
    if (!running()) {
      const QJsonObject server{{"type", "stdio"}, {"command", myMcp.program()}, {"args", QJsonArray::fromStringList(myMcp.arguments())}};
      QStringList args{"-p", "--input-format", "stream-json", "--output-format", "stream-json", "--verbose", "--include-partial-messages",
                       "--permission-prompt-tool", "stdio", "--permission-mode", my.ask ? "manual" : "auto",
                       // Its question forms and its planning are for its own screen: here it just says.
                       "--disallowedTools", "AskUserQuestion,EnterPlanMode,ExitPlanMode", "--mcp-config",
                       QString::fromUtf8(QJsonDocument(QJsonObject{{"mcpServers", QJsonObject{{"facecad", server}}}}).toJson(QJsonDocument::Compact)),
                       "--allowedTools", "mcp__facecad", "--append-system-prompt", Tools::briefing(myFolder),
                       // The owner's settings and not the folder's: a design from someone else could
                       // bring some that run a program. (AGENTS.md is in the briefing.)
                       "--setting-sources", "user"};
      // By its file, because by name it is only found from the folder it was begun in.
      if (const QString f = sessionFile(my, mySession); !f.isEmpty()) args << "--resume" << f;
      if (!my.model.isEmpty()) args << "--model" << my.model;
      start(args);
    }
    QJsonArray content;
    for (const Media& m : media) content << pictureBlock(m, true);
    content << QJsonObject{{"type", "text"}, {"text", text}};
    say({{"type", "user"}, {"message", QJsonObject{{"role", "user"}, {"content", content}}}});
  }
  void stop() override {
    if (!busy()) return;
    say({{"type", "control_request"}, {"request_id", QUuid::createUuid().toString(QUuid::WithoutBraces)},
         {"request", QJsonObject{{"subtype", "interrupt"}}}});
    myStopped = true;
  }

protected:
  void heard(const QJsonObject& m) override {
    const QString type = m["type"].toString();
    if (const QString s = m["session_id"].toString(); !s.isEmpty()) mySession = s;
    if (type == "stream_event") {
      const QJsonObject e = m["event"].toObject();
      if (e["type"].toString() == "content_block_start" && e["content_block"].toObject()["type"].toString() == "text") emit paused();
      if (e["type"].toString() == "content_block_delta" && e["delta"].toObject()["type"].toString() == "text_delta")
        emit said(e["delta"].toObject()["text"].toString());
    } else if (type == "assistant") {
      for (const auto& v : m["message"].toObject()["content"].toArray()) {
        const QJsonObject b = v.toObject();
        if (b["type"].toString() != "tool_use" || isOurs(b["name"].toString())) continue;
        if (const auto [what, detail] = doing(b["name"].toString(), b["input"].toObject()); !what.isEmpty()) emit did(what, detail);
      }
    } else if (type == "control_request") {
      const QJsonObject r = m["request"].toObject();
      const QString id = m["request_id"].toString();
      if (r["subtype"].toString() != "can_use_tool") {
        say({{"type", "control_response"}, {"response", QJsonObject{{"subtype", "error"}, {"request_id", id}, {"error", "Not supported"}}}});
        return;
      }
      const QJsonObject input = r["input"].toObject();
      const QJsonArray rules = r["permission_suggestions"].toArray();
      auto give = [self = QPointer<ClaudeCode>(this), id, input, rules](Answer a) {
        if (!self) return;
        QJsonObject back{{"behavior", a == Answer::No ? "deny" : "allow"}};
        if (a == Answer::No) back["message"] = "The owner said no.";
        else back["updatedInput"] = input;
        if (a == Answer::Always) {
          // For this conversation, and not written into their settings.
          QJsonArray now;
          for (const auto& v : rules) { QJsonObject o = v.toObject(); o["destination"] = "session"; now << o; }
          back["updatedPermissions"] = now;
        }
        self->say({{"type", "control_response"}, {"response", QJsonObject{{"subtype", "success"}, {"request_id", id}, {"response", back}}}});
      };
      if (isOurs(r["tool_name"].toString())) { give(Answer::Yes); return; }
      const auto [what, detail] = doing(r["tool_name"].toString(), input);
      QString shown = r["tool_name"].toString() == "Bash" ? input["command"].toString()
                    : input.contains("file_path") ? input["file_path"].toString() : detail;
      if (shown.isEmpty()) shown = QString::fromUtf8(QJsonDocument(input).toJson(QJsonDocument::Compact)).left(600);
      emit asks({what == "Running" ? QString("Run this?") : what.isEmpty() ? r["tool_name"].toString() + "?" : what + "?", shown, !rules.isEmpty(), give});
    } else if (type == "result") {
      const bool wrong = m["is_error"].toBool() || m["subtype"].toString().startsWith("error");
      if (wrong && !myStopped) {
        QString why = m["result"].toString();
        if (why.isEmpty()) why = m["errors"].toArray()[0].toString("Claude stopped with an error");
        const bool login = why.contains("/login") || why.contains("Not logged in", Qt::CaseInsensitive) || why.contains("authenticat", Qt::CaseInsensitive);
        refuse(login ? QString("Claude is not signed in") : why, login);
      } else done();
      myStopped = false;
    }
  }

private:
  bool myStopped = false;
};

// ----------------------------------------------------------------------- JSON-RPC

// The two others both speak it, over the same lines.
class Rpc : public Program {
public:
  using Program::Program;

protected:
  using Then = std::function<void(const QJsonObject& result, const QJsonObject& error)>;
  void ask(const QString& method, const QJsonObject& params, Then then) {
    const int id = ++myLast;
    myWaiting[id] = std::move(then);
    say({{"jsonrpc", "2.0"}, {"id", id}, {"method", method}, {"params", params}});
  }
  void tell(const QString& method, const QJsonObject& params) { say({{"jsonrpc", "2.0"}, {"method", method}, {"params", params}}); }
  void reply(const QJsonValue& id, const QJsonObject& result) { say({{"jsonrpc", "2.0"}, {"id", id}, {"result", result}}); }
  void decline(const QJsonValue& id) { say({{"jsonrpc", "2.0"}, {"id", id}, {"error", QJsonObject{{"code", -32601}, {"message", "Not supported"}}}}); }
  virtual void told(const QString& method, const QJsonObject& params) = 0;
  virtual void asked(const QJsonValue& id, const QString& method, const QJsonObject& params) = 0;
  void heard(const QJsonObject& m) final {
    const QString method = m["method"].toString();
    if (!method.isEmpty() && m.contains("id")) asked(m["id"], method, m["params"].toObject());
    else if (!method.isEmpty()) told(method, m["params"].toObject());
    else if (const Then then = myWaiting.take(m["id"].toInt())) then(m["result"].toObject(), m["error"].toObject());
  }
  void forget() override { myWaiting.clear(); }

private:
  int myLast = 0;
  QHash<int, Then> myWaiting;
};

// ----------------------------------------------------------------------- Codex

class Codex : public Rpc {
public:
  using Rpc::Rpc;
  bool canSignIn() const override { return true; }
  void signIn() override {
    open([this] {
      ask("account/login/start", {{"type", "chatgpt"}}, [this](const QJsonObject& r, const QJsonObject&) {
        if (const QString url = r["authUrl"].toString(); url.startsWith("https://")) QDesktopServices::openUrl(QUrl(url));
      });
    });
  }
  void send(const QString& text, const QList<Media>& media) override {
    begin();
    myTurn.clear();
    QJsonArray input;
    for (const Media& m : media) {
      // (Pictures go by file: a line of JSON megabytes long is refused.)
      const QString path = myPictures.filePath(QUuid::createUuid().toString(QUuid::Id128) + ".png");
      m.image.save(path);
      input << QJsonObject{{"type", "localImage"}, {"path", path}};
    }
    input << QJsonObject{{"type", "text"}, {"text", text}, {"text_elements", QJsonArray()}};
    open([this, input] {
      ask("account/read", {{"refreshToken", false}}, [this, input](const QJsonObject& r, const QJsonObject&) {
        if (r["requiresOpenaiAuth"].toBool() && r["account"].isNull()) { refuse("Codex is not signed in", true); return; }
        thread([this, input] {
          ask("turn/start", {{"threadId", myThread}, {"input", input}}, [this](const QJsonObject& turn, const QJsonObject& e) {
            if (!e.isEmpty()) refuse(e["message"].toString());
            else myTurn = turn["turn"].toObject()["id"].toString();
          });
        });
      });
    });
  }
  void stop() override {
    if (busy() && !myTurn.isEmpty()) ask("turn/interrupt", {{"threadId", myThread}, {"turnId", myTurn}}, [](const QJsonObject&, const QJsonObject&) {});
    else done();
  }

protected:
  void forget() override { Rpc::forget(); myOpen = false; myThread.clear(); }
  void open(std::function<void()> then) {
    if (myOpen) { then(); return; }
    if (!running()) {
      auto toml = [](const QJsonValue& v) {      // a TOML string or list of them is a JSON one
        const QString s = QString::fromUtf8(QJsonDocument(QJsonArray{v}).toJson(QJsonDocument::Compact));
        return s.mid(1, s.size() - 2);
      };
      start({"app-server", "-c", "mcp_servers.facecad.command=" + toml(myMcp.program()),
             "-c", "mcp_servers.facecad.args=" + toml(QJsonArray::fromStringList(myMcp.arguments())),
             "-c", "mcp_servers.facecad.default_tools_approval_mode=\"approve\"",
             "-c", "mcp_servers.facecad.tool_timeout_sec=600", "-c", "web_search=\"live\"",
             "-c", "sandbox_workspace_write.network_access=true"});
    }
    ask("initialize", {{"clientInfo", QJsonObject{{"name", "facecad"}, {"title", "facecad"}, {"version", "1"}}}},
        [this, then](const QJsonObject&, const QJsonObject& e) {
      if (!e.isEmpty()) { refuse(e["message"].toString()); return; }
      myOpen = true;
      tell("initialized", {});
      then();
    });
  }
  void thread(std::function<void()> then) {
    if (!myThread.isEmpty()) { then(); return; }
    // Free to work in the folder; it asks before going outside it -- or, if that
    // is what was chosen, before anything it does not know to be harmless.
    QJsonObject p{{"cwd", myFolder}, {"approvalPolicy", my.ask ? "untrusted" : "on-request"}, {"sandbox", "workspace-write"},
                  {"developerInstructions", Tools::briefing(myFolder)}};
    if (!my.model.isEmpty()) p["model"] = my.model;
    const bool again = !sessionFile(my, mySession).isEmpty();
    if (again) p["threadId"] = mySession; else p["serviceName"] = "facecad";
    ask(again ? "thread/resume" : "thread/start", p, [this, then](const QJsonObject& r, const QJsonObject& e) {
      if (!e.isEmpty()) { refuse(e["message"].toString()); return; }
      mySession = myThread = r["thread"].toObject()["id"].toString();
      then();
    });
  }
  void told(const QString& method, const QJsonObject& p) override {
    if (method == "item/agentMessage/delta") emit said(p["delta"].toString());
    else if (method == "item/started") {
      const QJsonObject i = p["item"].toObject();
      const QString type = i["type"].toString();
      if (type == "agentMessage") emit paused();
      else if (type == "commandExecution") emit did("Running", i["command"].toString());
      else if (type == "webSearch") emit did("Searching the web", i["query"].toString());
      else if (type == "fileChange") emit did("Editing", QFileInfo(i["changes"].toArray()[0].toObject()["path"].toString()).fileName());
      else if (type == "mcpToolCall" && i["server"].toString() != "facecad") emit did(i["tool"].toString().replace('_', ' '), i["server"].toString());
    }
    else if (method == "turn/completed") {
      const QJsonObject turn = p["turn"].toObject();
      if (turn["status"].toString() == "failed") refuse(turn["error"].toObject()["message"].toString("Codex stopped with an error"));
      else done();
    } else if (method == "account/login/completed" && p["success"].toBool()) emit signedIn();
  }
  void asked(const QJsonValue& id, const QString& method, const QJsonObject& p) override {
    if (method == "mcpServer/elicitation/request")
      reply(id, {{"action", p["serverName"].toString() == "facecad" ? "accept" : "decline"}, {"content", QJsonObject{}}});
    else if (method == "item/commandExecution/requestApproval" || method == "item/fileChange/requestApproval") {
      const bool command = method.startsWith("item/command");
      QString shown = p["command"].toString();
      if (shown.isEmpty()) shown = p["networkApprovalContext"].toObject()["host"].toString();
      if (shown.isEmpty()) shown = p["reason"].toString(p["grantRoot"].toString());
      emit asks({command ? "Run this?" : "Change files?", shown, true, [self = QPointer<Codex>(this), id](Answer a) {
        if (self) self->reply(id, {{"decision", a == Answer::No ? "decline" : a == Answer::Always ? "acceptForSession" : "accept"}});
      }});
    }
    else decline(id);
  }

private:
  QTemporaryDir myPictures;
  QString myThread, myTurn;
  bool    myOpen = false;
};

// ------------------------------------------------------------------------- ACP

class Acp : public Rpc {
public:
  using Rpc::Rpc;
  void send(const QString& text, const QList<Media>& media) override {
    begin();
    open([this, text, media] {
      QJsonArray prompt;
      if (!myTold) prompt << QJsonObject{{"type", "text"}, {"text", Tools::briefing(myFolder)}};
      myTold = true;
      if (myPictures) for (const Media& m : media) prompt << pictureBlock(m, false);
      prompt << QJsonObject{{"type", "text"}, {"text", !myPictures && !media.isEmpty() ? text + "\n\n(A picture was attached, which you cannot be sent.)" : text}};
      ask("session/prompt", {{"sessionId", myTalk}, {"prompt", prompt}}, [this](const QJsonObject&, const QJsonObject& e) {
        if (!e.isEmpty()) refuse(e["message"].toString(), false); else done();
      });
    });
  }
  void stop() override { if (busy() && !myTalk.isEmpty()) tell("session/cancel", {{"sessionId", myTalk}}); }

protected:
  void forget() override { Rpc::forget(); myTalk.clear(); myTold = false; }
  void open(std::function<void()> then) {
    if (!myTalk.isEmpty()) { then(); return; }
    start(my.arguments);
    ask("initialize", {{"protocolVersion", 1}, {"clientCapabilities", QJsonObject{}},
                       {"clientInfo", QJsonObject{{"name", "facecad"}, {"title", "facecad"}, {"version", "1"}}}},
        [this, then](const QJsonObject& r, const QJsonObject& e) {
      if (!e.isEmpty()) { refuse(e["message"].toString()); return; }
      myPictures = r["agentCapabilities"].toObject()["promptCapabilities"].toObject()["image"].toBool();
      const QJsonObject server{{"name", "facecad"}, {"command", myMcp.program()}, {"args", QJsonArray::fromStringList(myMcp.arguments())}, {"env", QJsonArray()}};
      ask("session/new", {{"cwd", myFolder}, {"mcpServers", QJsonArray{server}}}, [this, then](const QJsonObject& s, const QJsonObject& bad) {
        if (!bad.isEmpty()) {
          refuse(bad["code"].toInt() == -32000 ? my.name + " is not signed in. Sign in with it in a terminal first." : bad["message"].toString());
          return;
        }
        myTalk = s["sessionId"].toString();
        then();
      });
    });
  }
  void told(const QString& method, const QJsonObject& p) override {
    if (method != "session/update") return;
    const QJsonObject u = p["update"].toObject();
    const QString kind = u["sessionUpdate"].toString();
    if (kind == "agent_message_chunk") emit said(u["content"].toObject()["text"].toString());
    else if (kind == "tool_call") {
      emit paused();
      if (const QString title = u["title"].toString(); !title.isEmpty() && !isOurs(title)) emit did(title, {});
    }
  }
  void asked(const QJsonValue& id, const QString& method, const QJsonObject& p) override {
    if (method != "session/request_permission") { decline(id); return; }
    const QJsonObject call = p["toolCall"].toObject();
    QHash<QString, QString> options;           // what kind each is, and its name
    for (const auto& o : p["options"].toArray()) options.insert(o.toObject()["kind"].toString(), o.toObject()["optionId"].toString());
    auto give = [self = QPointer<Acp>(this), id, options](Answer a) {
      if (!self) return;
      QString pick = options.value(a == Answer::No ? "reject_once" : a == Answer::Always ? "allow_always" : "allow_once");
      if (pick.isEmpty()) pick = options.value(a == Answer::No ? "reject_always" : a == Answer::Always ? "allow_once" : "");
      self->reply(id, {{"outcome", pick.isEmpty() ? QJsonObject{{"outcome", "cancelled"}} : QJsonObject{{"outcome", "selected"}, {"optionId", pick}}}});
    };
    if (isOurs(call["title"].toString()) || isOurs(call["name"].toString())) { give(Answer::Yes); return; }
    const QJsonObject in = call["rawInput"].toObject();
    QString shown = in["command"].isString() ? in["command"].toString() : call["title"].toString();
    emit asks({in.contains("command") ? "Run this?" : "Allow this?", shown, options.contains("allow_always"), give});
  }

private:
  QString myTalk;
  bool    myPictures = false, myTold = false;
};

// Sees to it that what an AI is sent is what it can take: a video, for one that
// does not take video, is a row of pictures.
class Fitted : public Agent {
public:
  Fitted(Agent* inner, QObject* parent) : Agent(parent), my(inner) {
    my->setParent(this);
    connect(my, &Agent::said, this, &Agent::said);
    connect(my, &Agent::paused, this, &Agent::paused);
    connect(my, &Agent::did, this, &Agent::did);
    connect(my, &Agent::asks, this, &Agent::asks);
    connect(my, &Agent::finished, this, &Agent::finished);
    connect(my, &Agent::failed, this, &Agent::failed);
    connect(my, &Agent::signedIn, this, &Agent::signedIn);
  }
  void stop() override { my->stop(); }
  void signIn() override { my->signIn(); }
  bool canSignIn() const override { return my->canSignIn(); }
  QString session() const override { return my->session(); }
  void send(const QString& text, const QList<Media>& media) override { next(text, media, {}); }

private:
  void next(const QString& text, QList<Media> left, QList<Media> out) {
    while (!left.isEmpty() && !left.first().isVideo()) out << left.takeFirst();
    if (left.isEmpty()) {
      QString notes;
      for (int i = 0; i < out.size(); ++i) if (out.size() > 1 || !out[i].name.isEmpty()) notes += QString("\nPicture %1: %2").arg(i + 1).arg(out[i].name);
      my->send(notes.isEmpty() ? text : text + "\n" + notes, out);
      return;
    }
    stillsOf(this, left.takeFirst(), 10, [this, text, left, out](const QList<Media>& stills) { next(text, left, out + stills); });
  }
  Agent* my;
};

}  // namespace

Agent* makeAgent(const Connection& c, Tools& tools, McpServer& mcp, const QString& folder, QObject* parent, const QString& session) {
  auto going = [&](Program* p) { p->resume(session); return new Fitted(p, parent); };
  switch (c.kind) {
    case Connection::Kind::ClaudeCode: return going(new ClaudeCode(c, mcp, folder));
    case Connection::Kind::Codex:      return going(new Codex(c, mcp, folder));
    case Connection::Kind::Acp:        return new Fitted(new Acp(c, mcp, folder), parent);
    default: break;
  }
  Agent* a = makeApiAgent(c, tools, folder, nullptr);
  if (c.takesVideo()) { a->setParent(parent); return a; }
  return new Fitted(a, parent);
}

bool canResume(const Connection& c, const QString& session) { return !sessionFile(c, session).isEmpty(); }

void modelsOf(const Connection& c, QObject* context, std::function<void(QStringList, QString)> done) {
  if (c.isApi()) { apiModels(c, context, std::move(done)); return; }
  // The names Claude Code itself takes for "the newest of these".
  if (c.kind == Connection::Kind::ClaudeCode) { done({"fable", "opus", "sonnet", "haiku"}, {}); return; }
  done({}, {});
}

}  // namespace ai
