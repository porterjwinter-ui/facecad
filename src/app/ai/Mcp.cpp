#include "Mcp.hpp"

#include <QCoreApplication>
#include <QJsonArray>
#include <QJsonDocument>
#include <QLocalSocket>
#include <QPointer>
#include <QUuid>

#include <cstdio>
#include <iostream>
#include <string>
#include <thread>

#if defined(_WIN32)
#include <fcntl.h>
#include <io.h>
#endif

namespace ai {

McpServer::McpServer(Tools& tools, QObject* parent) : QObject(parent), myTools(tools) {
  myServer.setSocketOptions(QLocalServer::UserAccessOption);
  myServer.listen("facecad-" + QUuid::createUuid().toString(QUuid::Id128));
  connect(&myServer, &QLocalServer::newConnection, this, [this] {
    while (QLocalSocket* s = myServer.nextPendingConnection()) join(s);
  });
}

// Whoever is still connected is let go of first: closing, each socket says so,
// to a list that would by then be gone.
McpServer::~McpServer() {
  for (QLocalSocket* s : myHeard.keys()) s->disconnect(this);
  myServer.disconnect(this);
}

QString McpServer::program() const { return QCoreApplication::applicationFilePath(); }

void McpServer::join(QLocalSocket* s) {
  myHeard.insert(s, {});
  connect(s, &QLocalSocket::disconnected, this, [this, s] { myHeard.remove(s); s->deleteLater(); });
  connect(s, &QLocalSocket::readyRead, this, [this, s] {
    QByteArray& all = myHeard[s];
    all += s->readAll();
    for (qsizetype nl; (nl = all.indexOf('\n')) >= 0;) {
      const QByteArray line = all.left(nl);
      all.remove(0, nl + 1);
      const QJsonDocument d = QJsonDocument::fromJson(line);
      if (!d.isObject()) continue;
      answer(d.object(), [s = QPointer<QLocalSocket>(s)](const QJsonObject& o) {
        if (s) s->write(QJsonDocument(o).toJson(QJsonDocument::Compact) + '\n');
      });
    }
  });
}

void McpServer::answer(const QJsonObject& m, std::function<void(QJsonObject)> done) {
  if (!m.contains("id")) return;                    // a notification: nothing is wanted back
  const QJsonValue id = m["id"];
  const QString method = m["method"].toString();
  auto result = [id, done](const QJsonObject& r) { done({{"jsonrpc", "2.0"}, {"id", id}, {"result", r}}); };
  if (method == "initialize") {
    result({{"protocolVersion", m["params"].toObject()["protocolVersion"].toString("2025-06-18")},
            {"capabilities", QJsonObject{{"tools", QJsonObject{}}}},
            {"serverInfo", QJsonObject{{"name", "facecad"}, {"version", "1"}}},
            {"instructions", Tools::briefing()}});
    return;
  }
  if (method == "ping") { result({}); return; }
  if (method == "tools/list") {
    QJsonArray list;
    for (const ToolSpec& t : Tools::specs())
      list << QJsonObject{{"name", t.name}, {"description", t.about}, {"inputSchema", t.schema},
                          {"annotations", QJsonObject{{"readOnlyHint", t.reads}, {"destructiveHint", false}, {"openWorldHint", false}}}};
    result({{"tools", list}});
    return;
  }
  if (method == "tools/call") {
    const QJsonObject p = m["params"].toObject();
    myTools.call(p["name"].toString(), p["arguments"].toObject(), [this, result](const ToolResult& r) {
      auto send = [result, r](const QList<Media>& pictures) {
        QJsonArray content{QJsonObject{{"type", "text"}, {"text", r.text}}};
        for (const Media& i : pictures) {
          QString mime;
          const QByteArray bytes = encoded(i.image, &mime);
          if (pictures.size() > 1) content << QJsonObject{{"type", "text"}, {"text", i.name}};
          content << QJsonObject{{"type", "image"}, {"data", QString::fromLatin1(bytes.toBase64())}, {"mimeType", mime}};
        }
        result({{"content", content}, {"isError", r.failed}});
      };
      // MCP has pictures and no video: a turn goes as views from all round.
      if (r.media.size() == 1 && r.media[0].isVideo()) stillsOf(this, r.media[0], 8, send);
      else send(r.media);
    });
    return;
  }
  done({{"jsonrpc", "2.0"}, {"id", id}, {"error", QJsonObject{{"code", -32601}, {"message", "Not supported: " + method}}}});
}

int relay(const QString& socket) {
#if defined(_WIN32)
  // Bytes as they are: no carriage returns put in.
  _setmode(_fileno(stdin), _O_BINARY);
  _setmode(_fileno(stdout), _O_BINARY);
#endif
  QLocalSocket s;
  s.connectToServer(socket);
  if (!s.waitForConnected(5000)) {
    std::fprintf(stderr, "facecad is not running\n");
    return 1;
  }
  QObject::connect(&s, &QLocalSocket::readyRead, [&s] {
    const QByteArray all = s.readAll();
    std::fwrite(all.constData(), 1, std::size_t(all.size()), stdout);
    std::fflush(stdout);
  });
  QObject::connect(&s, &QLocalSocket::disconnected, [] { QCoreApplication::exit(0); });
  // Reading standard input blocks, and there is no other way to wait for it
  // that every system has.
  std::thread([&s] {
    std::string line;
    while (std::getline(std::cin, line)) {
      const QByteArray b = QByteArray::fromStdString(line) + '\n';
      QMetaObject::invokeMethod(&s, [&s, b] { s.write(b); }, Qt::QueuedConnection);
    }
    QMetaObject::invokeMethod(&s, [&s] { s.disconnectFromServer(); }, Qt::QueuedConnection);
  }).detach();
  const int status = QCoreApplication::exec();
  std::fflush(stdout);
  std::_Exit(status);          // the reader may still be waiting for a line
}

}  // namespace ai
