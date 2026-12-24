#include "SelfTestAi.hpp"

#include "Agent.hpp"
#include "CommandPanel.hpp"
#include "MainWindow.hpp"
#include "Panel.hpp"
#include "Radial.hpp"
#include "SketchSession.hpp"
#include "Viewport.hpp"
#include "Units.hpp"

#include <BRepGProp.hxx>
#include <GProp_GProps.hxx>

#include <QApplication>
#include <QElapsedTimer>
#include <QAction>
#include <QCursor>
#include <QDir>
#include <QFile>
#include <QJsonArray>
#include <QMouseEvent>
#include <QTemporaryDir>
#include <QJsonDocument>
#include <QJsonObject>
#include <QLabel>
#include <QProcess>
#include <QTcpServer>
#include <QTcpSocket>

#include <cmath>

namespace {

using namespace ai;

void pump(int ms) {
  QElapsedTimer t;
  t.start();
  do { QApplication::processEvents(QEventLoop::AllEvents, 5); } while (t.elapsed() < ms);
}
bool until(const std::function<bool()>& ok, int ms = 8000) {
  QElapsedTimer t;
  t.start();
  while (!ok() && t.elapsed() < ms) QApplication::processEvents(QEventLoop::AllEvents, 5);
  return ok();
}
QJsonObject json(const char* t) { return QJsonDocument::fromJson(t).object(); }
QJsonObject json(const QString& t) { return QJsonDocument::fromJson(t.toUtf8()).object(); }
double volume(const fc::Document& d) {
  if (d.body().isNull()) return 0;
  GProp_GProps g;
  BRepGProp::VolumeProperties(d.body().shape(), g);
  return g.Mass();
}

// Answers each request with the next of what it was given, and keeps what was
// asked.
class Service : public QTcpServer {
public:
  QStringList answers, paths;
  QList<QByteArray> heads;
  QList<QJsonObject> asked;
  int status = 200;
  Service() {
    listen(QHostAddress::LocalHost);
    connect(this, &QTcpServer::newConnection, this, [this] {
      QTcpSocket* s = nextPendingConnection();
      auto* got = new QByteArray;
      connect(s, &QTcpSocket::disconnected, s, [s, got] { delete got; s->deleteLater(); });
      connect(s, &QTcpSocket::readyRead, s, [this, s, got] {
        *got += s->readAll();
        const qsizetype end = got->indexOf("\r\n\r\n");
        if (end < 0) return;
        const QByteArray head = got->left(end);
        qsizetype length = 0;
        for (const QByteArray& l : head.split('\n')) if (l.toLower().startsWith("content-length:")) length = l.mid(15).trimmed().toLongLong();
        if (got->size() < end + 4 + length) return;
        paths << QString::fromUtf8(head.split(' ').value(1));
        heads << head.toLower();
        asked << QJsonDocument::fromJson(got->mid(end + 4)).object();
        const QByteArray body = answers.isEmpty() ? QByteArray("{}") : answers.takeFirst().toUtf8();
        s->write("HTTP/1.1 " + QByteArray::number(status) + " X\r\nContent-Type: text/event-stream\r\nContent-Length: " +
                 QByteArray::number(body.size()) + "\r\nConnection: close\r\n\r\n" + body);
        s->disconnectFromHost();
      });
    });
  }
  QString address() const { return QString("http://127.0.0.1:%1").arg(serverPort()); }
};

QString event(const QJsonObject& o) { return "data: " + QString::fromUtf8(QJsonDocument(o).toJson(QJsonDocument::Compact)) + "\n\n"; }

// The recording Whisper itself is tested with (16 kHz, one channel).
std::vector<float> recording() {
  std::vector<float> out;
  QFile f(QCoreApplication::applicationDirPath() + "/../../../third_party/whisper/model/sample.wav");
  if (!f.open(QIODevice::ReadOnly)) return out;
  const QByteArray b = f.readAll();
  for (qsizetype i = 44; i + 1 < b.size(); i += 2) out.push_back(float(qint16(quint8(b[i]) | (qint16(b[i + 1]) << 8))) / 32768.0f);
  return out;
}

// Says what it is told to, for the pictures.
class Canned : public Agent {
public:
  void send(const QString&, const QList<Media>&) override {}
  void stop() override { emit finished(); }
};

bool contains(const QJsonValue& v, const QString& word) {
  return QString::fromUtf8(QJsonDocument(v.isArray() ? QJsonDocument(v.toArray()) : QJsonDocument(v.toObject())).toJson()).contains(word);
}

}  // namespace

void selfTestAi(MainWindow& w, const std::function<void(bool, const std::string&)>& check) {
  Tools& tools = *w.aiTools();
  fc::Document& doc = w.doc();
  w.newDesign();
  pump(10);
  auto run = [&](const char* name, const char* args) { const ToolResult r = tools.run(name, json(args)); pump(2); return r; };
  auto why = [](const ToolResult& r) { return " (" + r.text.left(240).toStdString() + ")"; };

  // --- a part, start to finish, with nothing but the tools ---------------------
  bool sound = true;
  for (const ToolSpec& t : Tools::specs()) sound = sound && t.schema["type"].toString() == "object" && !t.about.isEmpty();
  check(sound, "every tool says what it is and what it takes");
  ToolResult r = run("set_parameters", R"({"set":{"half":"wide/2","wide":60}})");
  check(!r.failed && doc.userParameters().size() == 2, "parameters go in whichever order they are given" + why(r));
  r = run("sketch", R"({"on":"plane:xy","name":"Outline","entities":[{"id":"r","type":"rectangle","x1":-30,"y1":-20,"x2":30,"y2":20},
      {"id":"d","type":"line","x1":-30,"y1":-20,"x2":30,"y2":20,"construction":true},{"id":"c","type":"circle","cx":1,"cy":1,"r":5}],
      "constraints":[{"type":"coincident","of":["d.start","r1.start"]},{"type":"coincident","of":["d.end","r3.start"]},
      {"type":"midpoint","of":["origin","d"]},{"type":"distance","of":["r1"],"value":"wide","name":"width"},
      {"type":"distance","of":["r2"],"value":40},{"type":"coincident","of":["c.center","origin"]},{"type":"diameter","of":["c"],"value":12}]})");
  QJsonObject o = json(r.text);
  check(!r.failed && o["free"].toInt(-1) == 0, "a sketch drawn in one go is fully constrained" + why(r));
  const QJsonArray profiles = o["profiles"].toArray();
  QString plate;
  for (const auto& p : profiles) if (p.toObject()["holes"].toInt() == 1) plate = p.toObject()["ref"].toString();
  check(!plate.isEmpty(), "and says which profile is the plate with the hole in it");
  const int outline = o["step"].toInt();
  r = tools.run("run_command", {{"command", "solid.extrude"}, {"picks", QJsonObject{{"profile", QJsonArray{plate}}}}, {"values", QJsonObject{{"h", "half/3"}}}, {"name", "Plate"}});
  const double plateVolume = (60 * 40 - M_PI * 36) * 10;
  check(!r.failed && std::fabs(volume(doc) - plateVolume) < 1e-3, "it is extruded by an expression, to the right volume" + why(r));
  r = run("get_geometry", R"({"kinds":["edge"],"near":[30,20,5],"limit":1})");
  const QString corner = json(r.text)["geometry"].toArray()[0].toObject()["ref"].toString();
  r = tools.run("run_command", {{"command", "modify.fillet"}, {"picks", QJsonObject{{"edges", QJsonArray{corner}}}}, {"values", QJsonObject{{"r", 5}}}});
  const double off = (25 - M_PI * 25 / 4) * 10;
  check(!r.failed && std::fabs(volume(doc) - plateVolume + off) < 1e-2, "the edge nearest a point is found and filleted" + why(r));
  const int fillet = json(r.text)["made"].toArray()[0].toObject()["id"].toInt();
  r = tools.run("run_command", {{"step", fillet}, {"values", QJsonObject{{"r", 8}}}});
  check(!r.failed && std::fabs(volume(doc) - plateVolume + (64 - M_PI * 16) * 10) < 1e-2, "and that step is changed, not another added" + why(r));
  r = tools.run("sketch", {{"step", outline}, {"dimensions", QJsonObject{{"width", 80}}}});
  check(!r.failed && std::fabs(volume(doc) - ((80 * 40 - M_PI * 36) * 10 - (64 - M_PI * 16) * 10)) < 1e-2, "a dimension of the sketch changes the part" + why(r));

  // --- what does not work says why, and leaves no trace ------------------------
  const std::size_t steps = doc.features().size();
  const double kept = volume(doc);
  r = tools.run("run_command", {{"step", fillet}, {"values", QJsonObject{{"radius", 3}}}});
  check(r.failed && r.text.contains("r"), "an input it does not have is refused by name" + why(r));
  r = tools.run("run_command", {{"step", fillet}, {"values", QJsonObject{{"r", 500}}}});
  check(r.failed && !w.panel()->running(), "so is a size that cannot be built" + why(r));
  r = run("sketch", R"({"on":"plane:xy","entities":[{"id":"a","type":"line","x1":0,"y1":0,"x2":10,"y2":0}],"constraints":[{"type":"horizontal","of":["a"]},{"type":"distance","of":["b"],"value":3}]})");
  check(r.failed, "and a sketch that names what is not there" + why(r));
  check(doc.features().size() == steps && std::fabs(volume(doc) - kept) < 1e-9, "none of which changed the design");
  r = tools.run("edit_timeline", {{"action", "delete"}, {"step", fillet}});
  check(!r.failed && doc.features().size() == steps - 1, "a step is deleted" + why(r));
  r = run("edit_timeline", R"({"action":"undo"})");
  check(!r.failed && doc.features().size() == steps, "and undone");
  r = run("measure", R"({"a":"face:9999","b":"face:1"})");
  check(r.failed, "a reference that was never given is refused");

  // --- looking -------------------------------------------------------------------
  r = run("look", R"({"from":"top"})");
  auto inked = [](const QImage& i) {
    int n = 0;
    for (int y = 0; y < i.height(); y += 8) for (int x = 0; x < i.width(); x += 8) n += i.pixel(x, y) != i.pixel(0, 0);
    return n;
  };
  check(!r.failed && r.media.size() == 1 && inked(r.media[0].image) > 500, "it can look at the model from above");
  const QImage top = r.media.value(0).image;
  r = run("look", R"({"from":"front"})");
  check(!r.failed && r.media.size() == 1 && r.media[0].image != top, "and from the front, which is another picture");
  r = run("turntable", R"({"seconds":3})");
  QList<Frame> frames;
  if (r.media.size() == 1 && r.media[0].isVideo())
    framesOf(&w, r.media[0].video, 0, 3, 2, QSize(320, 240), QRect(), [&](const QList<Frame>& f) { frames = f; });
  until([&] { return !frames.isEmpty(); });
  check(frames.size() == 6 && frames[0].image.size() == QSize(320, 240) && frames[0].image != frames[2].image,
        "a turntable gives the frames asked of it (" + std::to_string(frames.size()) + ")");

  // --- outside programs: the same tools, through the pipe ----------------------------
  {
    QProcess p;
    p.start(w.aiServer()->program(), w.aiServer()->arguments());
    QList<QJsonObject> back;
    QByteArray heard;
    QObject::connect(&p, &QProcess::readyReadStandardOutput, &p, [&] {
      heard += p.readAllStandardOutput();
      for (qsizetype nl; (nl = heard.indexOf('\n')) >= 0; heard.remove(0, nl + 1)) back << QJsonDocument::fromJson(heard.left(nl)).object();
    });
    p.write("{\"jsonrpc\":\"2.0\",\"id\":1,\"method\":\"initialize\",\"params\":{\"protocolVersion\":\"2025-06-18\"}}\n"
            "{\"jsonrpc\":\"2.0\",\"method\":\"notifications/initialized\"}\n"
            "{\"jsonrpc\":\"2.0\",\"id\":2,\"method\":\"tools/list\"}\n"
            "{\"jsonrpc\":\"2.0\",\"id\":3,\"method\":\"tools/call\",\"params\":{\"name\":\"turntable\",\"arguments\":{}}}\n");
    until([&] { return back.size() == 3; }, 20000);
    check(back.size() == 3 && back[0]["result"].toObject()["serverInfo"].toObject()["name"].toString() == "facecad" &&
          back[1]["result"].toObject()["tools"].toArray().size() == Tools::specs().size(), "an outside program is given every tool");
    int pictures = 0;
    if (back.size() == 3) for (const auto& c : back[2]["result"].toObject()["content"].toArray()) pictures += c.toObject()["type"].toString() == "image";
    check(pictures == 8, "and a turn of the model as pictures from all round (" + std::to_string(pictures) + ")");
    p.closeWriteChannel();
    check(until([&] { return p.state() == QProcess::NotRunning; }), "the pipe ends when the program does");
  }

  {
    // The window closed with a program still connected.
    auto* server = new McpServer(tools, nullptr);
    QProcess p;
    p.start(server->program(), server->arguments());
    p.write("{\"jsonrpc\":\"2.0\",\"id\":1,\"method\":\"ping\"}\n");
    const bool joined = until([&] { return p.bytesAvailable() > 0; });
    delete server;
    check(joined && until([&] { return p.state() == QProcess::NotRunning; }), "closing with a program still connected lets go of it");
  }

  // --- the four kinds of service --------------------------------------------------------
  Panel& panel = *w.aiPanel();
  w.showAi(true);
  pump(10);
  QTemporaryDir folder;
  auto talk = [&](Connection::Kind kind, const char* model, const QStringList& answers, Service& s) {
    Connection c;
    c.kind = kind; c.id = "test"; c.name = "Test"; c.address = s.address(); c.key = "k-123"; c.model = model;
    s.answers = answers;
    panel.newConversation();
    c.ask = true;
    panel.setAgent(makeAgent(c, tools, *w.aiServer(), folder.path(), &panel));
    panel.send("Look at it");
    until([&] { return !panel.busy(); }, 20000);
    pump(80);
  };
  const QJsonObject lookArgs{{"from", "top"}};
  const QString lookText = "{\"from\":\"top\"}";
  {
    Service s;
    talk(Connection::Kind::ClaudeApi, "", {
        event({{"type", "message_start"}}) +
        event({{"type", "content_block_start"}, {"index", 0}, {"content_block", QJsonObject{{"type", "thinking"}, {"thinking", ""}, {"signature", ""}}}}) +
        event({{"type", "content_block_delta"}, {"index", 0}, {"delta", QJsonObject{{"type", "signature_delta"}, {"signature", "sig"}}}}) +
        event({{"type", "content_block_start"}, {"index", 1}, {"content_block", QJsonObject{{"type", "tool_use"}, {"id", "t1"}, {"name", "look"}, {"input", QJsonObject{}}}}}) +
        event({{"type", "content_block_delta"}, {"index", 1}, {"delta", QJsonObject{{"type", "input_json_delta"}, {"partial_json", "{\"from\":"}}}}) +
        event({{"type", "content_block_delta"}, {"index", 1}, {"delta", QJsonObject{{"type", "input_json_delta"}, {"partial_json", "\"top\"}"}}}}) +
        event({{"type", "message_delta"}, {"delta", QJsonObject{{"stop_reason", "tool_use"}}}}),
        event({{"type", "message_start"}}) +
        event({{"type", "content_block_start"}, {"index", 0}, {"content_block", QJsonObject{{"type", "text"}, {"text", ""}}}}) +
        event({{"type", "content_block_delta"}, {"index", 0}, {"delta", QJsonObject{{"type", "text_delta"}, {"text", "A plate."}}}}) +
        event({{"type", "message_delta"}, {"delta", QJsonObject{{"stop_reason", "end_turn"}}}})}, s);
    const QJsonArray m = s.asked.value(1)["messages"].toArray();
    check(panel.lastSaid() == "A plate." && s.asked.size() == 2 && s.paths[0] == "/messages" && s.heads[0].contains("x-api-key: k-123"),
          "Claude's API: a tool is run and the answer shown (" + panel.lastSaid().toStdString() + ")");
    check(m.size() == 3 && m[1].toObject()["content"].toArray()[0].toObject()["signature"].toString() == "sig" &&
          m[2].toObject()["content"].toArray()[0].toObject()["tool_use_id"].toString() == "t1" && contains(m[2], "\"image/png\""),
          "with its thinking sent back as it came, and the picture in the tool's answer");
  }
  {
    Service s;
    auto done = [](const QJsonArray& output) { return event({{"type", "response.completed"}, {"response", QJsonObject{{"output", output}}}}); };
    talk(Connection::Kind::OpenAiApi, "gpt-6.3-astra", {
        done({QJsonObject{{"type", "function_call"}, {"call_id", "c1"}, {"name", "turntable"}, {"arguments", "{\"seconds\":3}"}}}),
        done({QJsonObject{{"type", "video_read_call"}, {"call_id", "v1"}, {"execution", "client"}, {"video_id", "video-1"}, {"start_seconds", 0},
                          {"end_seconds", 1}, {"modalities", QJsonArray{"frames"}}, {"frames", QJsonObject{{"fps", 2}, {"size", QJsonObject{{"width", 160}, {"height", 120}}}}}}}),
        event({{"type", "response.output_text.delta"}, {"delta", "It turns."}}) + done({})}, s);
    const QJsonArray in1 = s.asked.value(1)["input"].toArray(), in2 = s.asked.value(2)["input"].toArray();
    check(panel.lastSaid() == "It turns." && s.asked.size() == 3 && contains(s.asked[0]["tools"], "video_read"), "OpenAI's API: Astra is given video to read (" +
          panel.lastSaid().toStdString() + ")");
    check(contains(in1, "input_video_reference") && in1.last().toObject()["role"].toString() == "user", "the turn of the model goes to it as a video");
    const QJsonArray f = in2.last().toObject()["output"].toObject()["frames"].toArray();
    check(in2.last().toObject()["type"].toString() == "video_read_call_output" && f.size() == 2 && f[1].toObject()["timestamp_seconds"].toDouble() == 0.5,
          "and it is given the moments it asks for (" + std::to_string(f.size()) + ")");
  }
  {
    Service s;
    auto part = [](const QJsonObject& p) { return event({{"candidates", QJsonArray{QJsonObject{{"content", QJsonObject{{"parts", QJsonArray{p}}}}}}}}); };
    talk(Connection::Kind::GeminiApi, "gemini-4-carbon", {
        part({{"functionCall", QJsonObject{{"name", "turntable"}, {"args", QJsonObject{{"seconds", 2}}}}}, {"thoughtSignature", "ts"}}), part({{"text", "Seen."}})}, s);
    const QJsonArray c = s.asked.value(1)["contents"].toArray();
    check(panel.lastSaid() == "Seen." && s.paths.value(0).startsWith("/models/gemini-4-carbon:streamGenerateContent"), "Gemini's API: the same (" +
          panel.lastSaid().toStdString() + ")");
    check(c.size() == 3 && contains(c[1], "\"ts\"") && contains(c[2], haveFfmpeg() ? "video/mp4" : "image/png"), "and it is sent the turn as a video file");
  }
  {
    Service s;
    talk(Connection::Kind::ChatApi, "local", {
        event({{"choices", QJsonArray{QJsonObject{{"delta", QJsonObject{{"tool_calls", QJsonArray{QJsonObject{{"index", 0}, {"id", "x1"}, {"function", QJsonObject{{"name", "look"}, {"arguments", "{\"from\""}}}}}}}}}}}}) +
        event({{"choices", QJsonArray{QJsonObject{{"delta", QJsonObject{{"tool_calls", QJsonArray{QJsonObject{{"index", 0}, {"function", QJsonObject{{"arguments", ":\"top\"}"}}}}}}}}}}}}) + "data: [DONE]\n\n",
        event({{"choices", QJsonArray{QJsonObject{{"delta", QJsonObject{{"content", "Flat."}}}}}}})}, s);
    const QJsonArray m = s.asked.value(1)["messages"].toArray();
    check(panel.lastSaid() == "Flat." && m.size() == 5 && m[3].toObject()["tool_call_id"].toString() == "x1" && contains(m[4], "data:image/png;base64"),
          "any other API of the usual kind: the same (" + panel.lastSaid().toStdString() + ")");
    s.status = 401;
    s.answers = QStringList{"{\"error\":{\"message\":\"bad key\"}}"};
    panel.send("Again");
    check(until([&] { return !panel.busy(); }) && !panel.busy(), "a key that is not accepted ends the turn and does not hang");
  }
  {
    // Beyond the design: a command is asked about, runs, and its answer goes back.
    Service s;
    auto call = [](const char* id, const QString& command) {
      return event({{"choices", QJsonArray{QJsonObject{{"delta", QJsonObject{{"tool_calls", QJsonArray{QJsonObject{{"index", 0}, {"id", id}, {"function", QJsonObject{{"name", "shell"},
          {"arguments", QString::fromUtf8(QJsonDocument(QJsonObject{{"command", command}}).toJson())}}}}}}}}}}}});
    };
    const QString end = event({{"choices", QJsonArray{QJsonObject{{"delta", QJsonObject{{"content", "Done."}}}}}}});
    Connection c;
    c.kind = Connection::Kind::ChatApi; c.id = "test"; c.name = "Test"; c.address = s.address(); c.model = "m"; c.ask = true;
    s.answers = {call("a", "echo 42 > made.txt; cat made.txt; pwd"), call("b", "touch second"), end};
    panel.newConversation();
    panel.setAgent(makeAgent(c, tools, *w.aiServer(), folder.path(), &panel));
    panel.send("Go");
    check(until([&] { return panel.asking() != nullptr; }) && !QFile::exists(folder.filePath("made.txt")), "a command waits to be allowed");
    if (panel.asking()) panel.asking()->answer(Answer::Yes);
    pump(20);
    until([&] { return s.asked.size() == 2 && panel.asking(); });
    const QJsonArray m = s.asked.value(1)["messages"].toArray();
    check(QFile::exists(folder.filePath("made.txt")) && m.last().toObject()["content"].toString().startsWith("42") && contains(m, folder.path()),
          "allowed, it runs in the design's folder and what it printed goes back");
    if (panel.asking()) panel.asking()->answer(Answer::No);
    until([&] { return !panel.busy(); });
    check(!QFile::exists(folder.filePath("second")) && s.asked.value(2)["messages"].toArray().last().toObject()["content"].toString().contains("said no"),
          "refused, it does not run and is told so");
    s.asked.clear();
    s.answers = {call("c", "sleep 60"), end};
    panel.send("Again");
    until([&] { return panel.asking() != nullptr; });
    if (panel.asking()) panel.asking()->answer(Answer::Always);
    pump(300);
    QElapsedTimer t;
    t.start();
    panel.stop();
    check(until([&] { return !panel.busy(); }) && t.elapsed() < 3000, "Stop ends a command that is still running");
  }
  {
    // A drawing from a file, at its real size, and made solid.
    w.newDesign();
    QFile f(folder.filePath("body.svg"));
    if (f.open(QIODevice::WriteOnly))
      f.write("<svg xmlns='http://www.w3.org/2000/svg' width='200' height='100'><rect x='10' y='10' width='180' height='80'/><circle cx='100' cy='50' r='20'/></svg>");
    f.close();
    r = tools.run("insert", {{"file", f.fileName()}, {"width", 360}, {"name", "Plan"}});
    o = json(r.text);
    const QJsonArray size = o["size"].toArray(), loops = o["profiles"].toArray();
    check(!r.failed && std::fabs(size[0].toDouble() - 360) < 1e-3 && std::fabs(size[1].toDouble() - 160) < 1e-3, "an SVG comes in as a sketch at the width given" + why(r));
    QString outer;
    for (const auto& p : loops) if (p.toObject()["holes"].toInt() == 1) outer = p.toObject()["ref"].toString();
    r = tools.run("run_command", {{"command", "solid.extrude"}, {"picks", QJsonObject{{"profile", QJsonArray{outer}}}}, {"values", QJsonObject{{"h", 10}}}});
    check(!r.failed && std::fabs(volume(doc) - (360.0 * 160 - M_PI * 1600) * 10) < 1, "and its outline extrudes, with its hole" + why(r));
    r = tools.run("look", {{"sketch", o["step"].toInt()}});
    check(!r.failed && r.media.size() == 1 && inked(r.media[0].image) > 100, "the sketch can be looked at flat on");
    QImage(200, 100, QImage::Format_RGB32).save(folder.filePath("photo.png"));
    r = tools.run("insert", {{"file", folder.filePath("photo.png")}, {"width", 50}});
    check(!r.failed && doc.features().back().kind == fc::FeatureKind::Canvas, "a picture comes in as a reference" + why(r));
    r = tools.run("insert", {{"file", "nowhere.svg"}});
    check(r.failed, "a file that is not there is refused");
  }
  {
    // Speech: the recording whisper.cpp itself is tested with.
    check(Voice::available(), "the speech model is beside the program");
    const std::vector<float> sound = recording();
    if (!sound.empty()) {
      panel.newConversation();
      QElapsedTimer t;
      panel.voice()->start(sound);
      pump(1000);
      check(panel.voice()->listening(), "it listens");
      until([&] { return !panel.voice()->listening(); }, 5600);       // (all of it has been played by then)
      t.start();
      panel.talk();
      until([&] { return !panel.voice()->writing() && !panel.typed().isEmpty(); }, 60000);
      check(panel.typed().contains("ask not what your country can do for you", Qt::CaseInsensitive),
            "what was said is written in the message (" + panel.typed().toStdString() + "; " + std::to_string(t.elapsed()) + " ms for " +
            std::to_string(sound.size() / Voice::kRate) + " s)");
      QString bad;
      check(Voice::words(std::vector<float>(Voice::kRate * 2, 0.0f), &bad).isEmpty(), "and silence is not made into words");
      panel.clearLine();
    }
    panel.newConversation();
    panel.heard("make the plate", false);
    panel.heard("ten thick", false);
    check(panel.typed() == "make the plate ten thick", "what is said goes in the message");
  }
  panel.newConversation();

  // --- a design is a folder, and the conversation is in it ----------------------------------
  {
    // Answers "Noted" to anything, and keeps what it was sent.
    struct Listener : Agent {
      QStringList sent;
      QString text;
      void send(const QString& t, const QList<Media>&) override { sent << t; emit said(text.isEmpty() ? "Noted" : text); emit finished(); }
      void stop() override {}
    };
    auto shown = [&] {
      QStringList out;
      for (QLabel* l : panel.findChildren<QLabel*>("aiMine")) if (!l->isHidden()) out << l->text();
      return out;
    };
    auto read = [](const QString& p) { QFile f(p); return f.open(QIODevice::ReadOnly) ? QString::fromUtf8(f.readAll()) : QString(); };
    auto write = [](const QString& p, const char* t) { QFile f(p); if (f.open(QIODevice::WriteOnly)) f.write(t); };
    QTemporaryDir dir;
    const QString guitar = dir.path() + "/guitar.facecad";
    w.newDesign();
    auto* a = new Listener;
    panel.setAgent(a);
    panel.send("The scale length is 648");
    const QString draft = w.workFolder();
    check(QFile::exists(draft + "/AGENTS.md") && QFile::exists(draft + "/conversation.json"), "before it is saved the conversation has a folder already");
    write(draft + "/body.svg", "<svg/>");
    check(w.saveDesign(dir.path() + "/guitar") && QFile::exists(guitar + "/guitar.fcad") && w.workFolder() == guitar, "saved as guitar, it is guitar.facecad with guitar.fcad in it");
    check(QFile::exists(guitar + "/AGENTS.md") && QFile::exists(guitar + "/body.svg") && read(guitar + "/conversation.json").contains("648") && !QFile::exists(draft),
          "and what was there comes along");
    check(!w.saveDesign(dir.path() + "/guitar.facecad/other") || QFile::exists(dir.path() + "/other.facecad/other.fcad"), "saving from inside it goes beside it, not in it");
    check(QFile::exists(dir.path() + "/other.facecad/body.svg") && QFile::exists(guitar + "/body.svg"), "under another name everything is copied");
    w.newDesign();
    check(shown().isEmpty(), "a new design has a conversation of its own");
    check(w.openFile(guitar) && shown() == QStringList{"The scale length is 648"} && panel.lastSaid() == "Noted", "the folder opens, with what was said");
    a = new Listener;
    panel.setAgent(a);
    panel.send("How long is it?");
    check(a->sent.value(0).contains("Owner: The scale length is 648") && a->sent.value(0).endsWith("How long is it?"), "and whoever is asked next is told it");
    panel.send("And now?");
    check(a->sent.value(1) == "And now?", "once");
    write(guitar + "/AGENTS.md", "Neck pocket is 56 wide");
    check(Tools::briefing(guitar).contains("Neck pocket is 56 wide"), "AGENTS.md is read to it");
    panel.newConversation();
    check(shown().isEmpty() && QDir(guitar).entryList({"conversation *.json"}).size() == 1, "a new conversation keeps the old one by its date");
    const QString loose = dir.path() + "/bracket.fcad";
    w.newDesign();
    check(w.saveFile(loose) && w.save() && !QFile::exists(loose) && QFile::exists(dir.path() + "/bracket.facecad/bracket.fcad"), "a file on its own is put in a folder when saved");
    w.newDesign();
    panel.newConversation();
  }
  w.showAi(false);
  w.newDesign();
  pump(10);
}

void selfShotAi(MainWindow& w, const std::function<void(const char*)>& shot) {
  Viewport& vp = *w.viewport();
  SketchSession& ss = *w.sketchSession();
  auto P = [&](double u, double v) { return vp.toScreen(ss.plane().to3d(u, v)); };
  auto send = [&](QWidget* to, QEvent::Type type, QPointF at, Qt::MouseButton b, Qt::KeyboardModifiers m = Qt::NoModifier) {
    QMouseEvent e(type, at, to->mapToGlobal(at), b, type == QEvent::MouseButtonPress ? b : Qt::NoButton, m);
    QApplication::sendEvent(to, &e);
    pump(5);
  };
  auto move = [&](QPointF at) { QCursor::setPos(vp.mapToGlobal(at.toPoint())); send(&vp, QEvent::MouseMove, at, Qt::NoButton); };
  auto click = [&](QPointF at, Qt::KeyboardModifiers m = Qt::NoModifier) {
    move(at);
    send(&vp, QEvent::MouseButtonPress, at, Qt::LeftButton, m);
    send(&vp, QEvent::MouseButtonRelease, at, Qt::LeftButton, m);
  };
  ss.enter(SketchPlane());
  pump(20);
  vp.orientTo(SketchPlane());
  vp.view()->SetSize(170);
  vp.view()->SetAt(0, 0, 0);
  w.setSketchTool(SketchTool::Line);
  click(P(-40, -20)); click(P(0, 0));
  move(P(-20.4, 40));
  shot("constraints-before-the-click");
  click(P(-20.4, 40));
  ss.escape(); ss.escape();
  w.setSketchTool(SketchTool::Select);
  auto* sk = ss.sketch();
  const auto a = sk->addLine(20, -30, 60, -30), b = sk->addLine(35, -20, 35, 30);
  sk->addCircle(-50, 25, 9);
  sk->constrain(fc::sketch::ConstraintType::Horizontal, {a});
  sk->constrain(fc::sketch::ConstraintType::Vertical, {b});
  ss.clearSelection();
  click(P(48, -30));
  move(P(0, -30));
  shot("constraints-on-a-line");
  click(P(48, -30)); click(P(35, 10), Qt::ShiftModifier);
  ss.applyConstraintTool(SketchTool::ConParallel);
  pump(40);
  shot("constraint-in-the-way");
  ss.clearConflict();
  ss.clearSelection();
  move(P(5, 0));
  w.action("Constraints")->trigger();
  pump(20);
  const QRectF at = w.radial()->boxOf(2);
  send(w.radial(), QEvent::MouseMove, at.center(), Qt::NoButton);
  shot("constraint-ring");
  w.radial()->cancel();
  w.action("Perpendicular")->trigger();
  move(P(48, -30));
  shot("constraint-only-what-fits");
  w.discardSketch();
  w.newDesign();

  Panel& panel = *w.aiPanel();
  w.showAi(true);
  pump(60);
  shot("ai-column");
  {
    auto* a = new Canned;
    panel.setAgent(a);
    panel.send("Is a 5 mm hole right for M5? Check the web and work out the stress area.");
    emit a->did("Searching the web", "M5 clearance hole ISO 273");
    emit a->did("Running", "python3 -c \"import math; print(math.pi/4*(5-0.9382*0.8)**2)\"");
    emit a->said("Not quite. An M5 screw needs **5.5 mm** to pass through ([ISO 273](https://example.com), medium fit); 5 mm is an "
                 "interference fit.\n\n- Stress area: `14.2 mm\u00B2`\n- Close fit: 5.3 mm\n\nI can set `hole_dia` to 5.5.");
    pump(120);
    emit a->did("Running", "python3 fit.py");
    pump(120);
    emit a->asks({"Run this?", "curl -sSL -o strat-body.svg https://example.com/guitars/strat-body.svg", true, [](Answer) {}});
    pump(120);
    shot("ai-conversation");
    emit a->finished();
    panel.newConversation();
    if (const auto sound = recording(); !sound.empty()) {
      panel.voice()->start(sound);
      pump(2600);
      shot("ai-speaking");
      panel.voice()->cancel();
    }
  }
  const QString ask = qEnvironmentVariable("FACECAD_AI_ASK");
  if (ask.isEmpty()) return;
  Connection c;
  for (const Connection& k : connections()) if (k.ready() && c.id.isEmpty()) c = k;
  c.model = qEnvironmentVariable("FACECAD_AI_MODEL");
  saveConnection(c);
  panel.use(c.id);
  QElapsedTimer took;
  took.start();
  panel.send(ask);
  pump(100);
  // (Nobody is there to be asked: the picture is of what it does by itself.)
  until([&] { return !panel.busy() || took.elapsed() > 12000; }, 20000);
  shot("ai-working");
  until([&] { return !panel.busy(); }, 400000);
  vp.fitAll();
  pump(100);
  shot("ai-done");
  std::printf("%lld s, %zu steps, %.1f mm3\n%s\n", took.elapsed() / 1000, w.doc().features().size(), volume(w.doc()), panel.lastSaid().toUtf8().constData());
  if (const QString then = qEnvironmentVariable("FACECAD_AI_THEN"); !then.isEmpty()) {
    // Saved, closed, opened again, and asked something else.
    const bool saved = w.saveDesign(qEnvironmentVariable("FACECAD_FOLDER") + "/live");
    w.newDesign();
    const bool back = w.openFile(qEnvironmentVariable("FACECAD_FOLDER") + "/live.facecad");
    panel.send(then);
    pump(100);
    until([&] { return !panel.busy(); }, 200000);
    shot("ai-again");
    std::printf("saved %d, opened %d\n%s\n", saved, back, panel.lastSaid().toUtf8().constData());
  }
  for (const auto& f : w.doc().features()) {
    std::printf("  %s\n", f.name.c_str());
    if (!f.sketch) continue;
    const ToolResult r = w.aiTools()->run("look", {{"sketch", qint64(f.id)}});
    if (!r.media.isEmpty()) r.media[0].image.save(qEnvironmentVariable("FACECAD_FOLDER") + "/sketch-" + QString::number(f.id) + ".png");
  }
}
