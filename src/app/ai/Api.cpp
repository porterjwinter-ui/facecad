// Four ways of saying the same conversation over HTTP: Claude's Messages,
// OpenAI's Responses, Gemini's generateContent, and the chat format most other
// services and local servers answer to. What they share -- sending, reading
// the stream, running the tools that were asked for and going round again --
// is ApiAgent. Each of the four only says how a message, a tool's answer and a
// picture are written, and reads its own events.
//
// The conversation is only ever added to: what a service sent is sent back to
// it as it came, unread parts and all, or it is refused.
#include "Api.hpp"
#include "Outside.hpp"

#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QNetworkAccessManager>
#include <QNetworkReply>
#include <QPointer>
#include <QTimer>
#include <QUrl>
#include <QUuid>

#include <algorithm>
#include <utility>

namespace ai {
namespace {

constexpr int kRounds = 200;       // of tools in one turn: past this it is going in circles

QNetworkAccessManager& net() { static QNetworkAccessManager m; return m; }

QNetworkRequest requestFor(const Connection& c, const QString& path) {
  QNetworkRequest r{QUrl(c.addressInUse() + path)};
  r.setHeader(QNetworkRequest::ContentTypeHeader, "application/json");
  r.setHeader(QNetworkRequest::UserAgentHeader, "facecad");
  // A key goes to the address it was given for and nowhere it sends us on to.
  r.setAttribute(QNetworkRequest::RedirectPolicyAttribute, QNetworkRequest::ManualRedirectPolicy);
  const QByteArray key = c.keyInUse().toUtf8();
  if (c.kind == Connection::Kind::ClaudeApi) { r.setRawHeader("x-api-key", key); r.setRawHeader("anthropic-version", "2026-10-21"); }
  else if (c.kind == Connection::Kind::GeminiApi) r.setRawHeader("x-goog-api-key", key);
  else if (!key.isEmpty()) r.setRawHeader("authorization", "Bearer " + key);
  return r;
}

// What went wrong, for a person. The service's own words where they say it.
QString reason(const Connection& c, QNetworkReply* r, const QByteArray& body) {
  const int status = r->attribute(QNetworkRequest::HttpStatusCodeAttribute).toInt();
  if (!status) return QString("%1 cannot be reached: %2").arg(c.name, r->errorString());
  QJsonDocument d = QJsonDocument::fromJson(body);
  const QJsonObject o = d.isArray() ? d.array()[0].toObject() : d.object();
  const QJsonValue e = o["error"];
  const QString said = e.isString() ? e.toString() : e.toObject()["message"].toString();
  if (status == 401 || status == 403) return QString("%1 did not accept the key").arg(c.name) + (said.isEmpty() ? QString() : ": " + said);
  if (status == 429) return said.isEmpty() ? QString("%1 has reached its limit for now").arg(c.name) : said;
  return said.isEmpty() ? QString("%1 answered with error %2").arg(c.name).arg(status) : said;
}

struct Call { QString id, name; QJsonObject args; bool unread = false; };

class ApiAgent : public Agent {
public:
  ApiAgent(const Connection& c, Tools& tools, const QString& folder, QObject* parent)
      : Agent(parent), my(c), myTools(tools), myBrief(Tools::briefing(folder)), myOutside(new Outside(folder, this)), myAsk(c.ask) {}
  ~ApiAgent() override { drop(); }

  void send(const QString& text, const QList<Media>& media) override {
    myStop = false;
    myRounds = 0;
    myBusy = true;
    write(text, media, [this] { go(); });
  }
  void stop() override {
    if (!myBusy) return;
    myStop = true;
    myOutside->stop();
    if (myReply) { drop(); end(); }         // (tools in hand end by themselves, then see it)
    if (const auto waiting = std::exchange(myWaiting, {})) waiting(Answer::No);
  }

protected:
  // --- what each says for itself -------------------------------------------
  virtual void        write(const QString& text, const QList<Media>& media, std::function<void()> then) = 0;
  virtual QNetworkRequest request() = 0;
  virtual QJsonObject body() = 0;
  virtual void        event(const QJsonObject& e) = 0;
  // The answer is all here: put it in the conversation and say what it asks for.
  virtual QList<Call> take() = 0;
  virtual void        answer(const QList<Call>& calls, const QList<ToolResult>& results, std::function<void()> then) = 0;
  // Set by event(): the answer was cut short or refused.
  QString myTrouble;
  // Set by take(): it has more to say without a tool being run.
  bool    myGoOn = false;
  // Anything it asked for that is not one of the design's tools, seen to
  // before go() is called again.
  virtual void aside(std::function<void()> then) { then(); }

  // Whether the service searches the web itself. One that does not is given a
  // way to read a page.
  virtual bool ownWeb() const { return false; }
  QList<ToolSpec> offered() const {
    QList<ToolSpec> out = Tools::specs();
    out << Outside::shell();
    if (!ownWeb()) out << Outside::page();
    return out;
  }

  Connection my;
  Tools&     myTools;
  const QString myBrief;

private:
  void drop() {
    if (!myReply) return;
    myReply->disconnect(this);
    myReply->abort();
    myReply->deleteLater();
    myReply = nullptr;
  }
  void end() { if (myBusy) { myBusy = false; emit finished(); } }
  void refuse(const QString& why) { if (myBusy) { myBusy = false; emit failed(why, false); } }

  void go(int tries = 0) {
    if (myStop) { end(); return; }
    if (++myRounds > kRounds) { refuse("It went on too long and was stopped"); return; }
    myTrouble.clear();
    myGoOn = false;
    myHeard.clear();
    myAnyEvent = false;
    myReply = net().post(request(), QJsonDocument(body()).toJson(QJsonDocument::Compact));
    connect(myReply, &QNetworkReply::readyRead, this, [this] { if (ok()) read(); });
    connect(myReply, &QNetworkReply::finished, this, [this, tries] {
      QNetworkReply* r = myReply;
      myReply = nullptr;
      r->deleteLater();
      const int status = r->attribute(QNetworkRequest::HttpStatusCodeAttribute).toInt();
      if (status / 100 == 2) { myHeard += r->readAll(); read(true); }
      if (status / 100 != 2 || (r->error() != QNetworkReply::NoError && !myAnyEvent)) {
        // Busy, or a hiccup before anything was said: worth asking again.
        if ((status == 429 || status >= 500 || !status) && tries < 2) {
          const int wait = std::clamp(r->rawHeader("retry-after").toInt(), 1 << tries, 30);
          --myRounds;
          QTimer::singleShot(wait * 1000, this, [this, tries] { go(tries + 1); });
          return;
        }
        refuse(reason(my, r, r->readAll()));
        return;
      }
      if (r->error() != QNetworkReply::NoError) { refuse(QString("The connection to %1 was lost").arg(my.name)); return; }
      if (!myTrouble.isEmpty()) { refuse(myTrouble); return; }
      const QList<Call> calls = take();
      if (!calls.isEmpty()) runAll(calls, {});
      else if (myGoOn) aside([this] { go(); });
      else end();
    });
  }
  bool ok() const { return myReply->attribute(QNetworkRequest::HttpStatusCodeAttribute).toInt() / 100 == 2; }

  // Server-sent events: lines of "data: {...}", an empty one after each.
  void read(bool last = false) {
    if (myReply) myHeard += myReply->readAll();
    if (last) myHeard += '\n';
    for (qsizetype nl; (nl = myHeard.indexOf('\n')) >= 0;) {
      const QByteArray line = myHeard.left(nl).trimmed();
      myHeard.remove(0, nl + 1);
      if (!line.startsWith("data:")) continue;
      const QJsonDocument d = QJsonDocument::fromJson(line.mid(5).trimmed());
      if (d.isObject()) { myAnyEvent = true; event(d.object()); }
    }
  }

  void runAll(const QList<Call>& calls, QList<ToolResult> results) {
    if (results.size() == calls.size()) { answer(calls, results, [this] { aside([this] { go(); }); }); return; }
    const Call c = calls[results.size()];
    // Stopped in the middle: every call still needs its answer, or the next
    // message would be refused.
    if (myStop) { results << ToolResult{"Stopped by the owner before it ran.", {}, true}; runAll(calls, results); return; }
    if (c.unread) { results << ToolResult{"The arguments were not valid JSON. Nothing was run.", {}, true}; runAll(calls, results); return; }
    auto next = [this, calls, results, self = QPointer<ApiAgent>(this)](const ToolResult& r) mutable {
      if (!self) return;
      results << r;
      runAll(calls, results);
    };
    if (!Outside::has(c.name)) { myTools.call(c.name, c.args, next); return; }
    if (c.name == "read_page") { emit did("Reading", c.args["address"].toString()); myOutside->call(c.name, c.args, next); return; }
    const QString command = c.args["command"].toString();
    auto go = [this, c, command, next]() mutable { emit did("Running", command); myOutside->call(c.name, c.args, next); };
    if (!myAsk) { go(); return; }
    myWaiting = [this, go, next](Answer a) mutable {
      if (a == Answer::No) { next({"The owner said no to that command.", {}, true}); return; }
      if (a == Answer::Always) myAsk = false;       // for this conversation
      go();
    };
    emit asks({"Run this?", command, true, [self = QPointer<ApiAgent>(this)](Answer a) {
      if (self) if (const auto waiting = std::exchange(self->myWaiting, {})) waiting(a);
    }});
  }

  Outside*   myOutside;
  bool       myAsk;
  std::function<void(Answer)> myWaiting;      // a command waiting to be allowed
  QPointer<QNetworkReply> myReply;
  QByteArray myHeard;
  bool       myAnyEvent = false, myStop = false, myBusy = false;
  int        myRounds = 0;
};

// Every video among a tool's results as pictures, for one that takes none.
void asPictures(QObject* context, QList<ToolResult> results, int from, std::function<void(QList<ToolResult>)> done) {
  for (int i = from; i < results.size(); ++i)
    if (results[i].media.size() == 1 && results[i].media[0].isVideo()) {
      stillsOf(context, results[i].media[0], 8, [context, results, i, done](const QList<Media>& stills) mutable {
        results[i].media = stills;
        asPictures(context, results, i + 1, done);
      });
      return;
    }
  done(results);
}

QJsonObject jsonIn(const QString& text, bool* unread) {
  if (text.trimmed().isEmpty()) return {};
  const QJsonDocument d = QJsonDocument::fromJson(text.toUtf8());
  *unread = !d.isObject();
  return d.object();
}

QString urlOf(const Media& m) {
  QString mime;
  const QByteArray b = encoded(m.image, &mime);
  return dataUrl(b, mime);
}

// ---------------------------------------------------------------------- Claude

class ClaudeApi : public ApiAgent {
public:
  using ApiAgent::ApiAgent;

protected:
  static QJsonObject block(const Media& m) {
    QString mime;
    const QByteArray b = encoded(m.image, &mime);
    return {{"type", "image"}, {"source", QJsonObject{{"type", "base64"}, {"media_type", mime}, {"data", QString::fromLatin1(b.toBase64())}}}};
  }
  void write(const QString& text, const QList<Media>& media, std::function<void()> then) override {
    QJsonArray content;
    for (const Media& m : media) content << block(m);
    content << QJsonObject{{"type", "text"}, {"text", text}};
    myTurnAt = myTalk.size();
    myTalk << QJsonObject{{"role", "user"}, {"content", content}};
    then();
  }
  QNetworkRequest request() override {
    QNetworkRequest r = requestFor(my, "/messages");
    if (direct()) r.setRawHeader("anthropic-beta", "server-side-fallback-2026-07-01");
    return r;
  }
  QJsonObject body() override {
    QJsonArray tools;
    for (const ToolSpec& t : offered()) tools << QJsonObject{{"name", t.name}, {"description", t.about}, {"input_schema", t.schema}};
    if (direct()) tools << QJsonObject{{"type", "web_search_20260318"}, {"name", "web_search"}} << QJsonObject{{"type", "web_fetch_20260318"}, {"name", "web_fetch"}};
    QJsonObject b{{"model", my.model.isEmpty() ? QString("claude-opus-5-6") : my.model}, {"max_tokens", 64000}, {"stream", true},
                  {"system", QJsonArray{QJsonObject{{"type", "text"}, {"text", myBrief}, {"cache_control", QJsonObject{{"type", "ephemeral"}}}}}},
                  {"cache_control", QJsonObject{{"type", "ephemeral"}}}, {"tools", tools}, {"messages", myTalk}};
    // If the model declines a request on a safety check, another answers it.
    if (direct()) b["fallbacks"] = "default";
    return b;
  }
  void event(const QJsonObject& e) override {
    const QString type = e["type"].toString();
    const int i = e["index"].toInt();
    if (type == "message_start") { myBlocks.clear(); myJson.clear(); myStopReason.clear(); }
    else if (type == "content_block_start") {
      myBlocks[i] = e["content_block"].toObject();
      if (myBlocks[i]["type"].toString() == "text") emit paused();
      if (myBlocks[i]["name"].toString() == "web_search") emit did("Searching the web", {});
      if (myBlocks[i]["name"].toString() == "web_fetch") emit did("Reading a page", {});
    } else if (type == "content_block_delta") {
      const QJsonObject d = e["delta"].toObject();
      const QString kind = d["type"].toString();
      QJsonObject& b = myBlocks[i];
      if (kind == "text_delta") { b["text"] = b["text"].toString() + d["text"].toString(); emit said(d["text"].toString()); }
      else if (kind == "input_json_delta") myJson[i] += d["partial_json"].toString();
      else if (kind == "thinking_delta") b["thinking"] = b["thinking"].toString() + d["thinking"].toString();
      else if (kind == "citations_delta") { QJsonArray all = b["citations"].toArray(); all << d["citation"]; b["citations"] = all; }
      else if (kind == "signature_delta") b["signature"] = b["signature"].toString() + d["signature"].toString();
    } else if (type == "message_delta") {
      const QJsonObject d = e["delta"].toObject();
      if (!d["stop_reason"].isNull()) myStopReason = d["stop_reason"].toString();
    } else if (type == "error") myTrouble = e["error"].toObject()["message"].toString("Claude stopped with an error");
  }
  QList<Call> take() override {
    QList<Call> calls;
    QJsonArray content;
    for (auto it = myBlocks.begin(); it != myBlocks.end(); ++it) {
      QJsonObject b = it.value();
      if (b["type"].toString() == "tool_use") {
        Call c{b["id"].toString(), b["name"].toString(), {}, false};
        c.args = jsonIn(myJson.value(it.key()), &c.unread);
        b["input"] = c.args;
        calls << c;
      } else if (b["type"].toString() == "server_tool_use") {
        bool unread = false;
        b["input"] = jsonIn(myJson.value(it.key()), &unread);
      }
      content << b;
    }
    if (myStopReason == "refusal" || myStopReason == "schema_enforcement_failed") {
      // Its answer is not kept, and the turn that got it is let go of too: with
      // half of it left, the next message would be refused.
      while (myTalk.size() > myTurnAt) myTalk.removeLast();
      emit said(myStopReason == "refusal" ? "Claude declined that request." : "Claude's answer came back unusable. Try again.");
      return {};
    }
    if (!content.isEmpty()) myTalk << QJsonObject{{"role", "assistant"}, {"content", content}};
    if (myStopReason == "max_tokens") {
      for (Call& c : calls) c.unread = true;          // cut off part way: not to be run
      if (calls.isEmpty()) emit said("\n\n(The answer was cut off at its longest.)");
    }
    myGoOn = calls.isEmpty() && myStopReason == "pause_turn";
    return calls;
  }
  void answer(const QList<Call>& calls, const QList<ToolResult>& results, std::function<void()> then) override {
    asPictures(this, results, 0, [this, calls, then](const QList<ToolResult>& r) {
      QJsonArray content;
      for (int i = 0; i < calls.size(); ++i) {
        QJsonArray c{QJsonObject{{"type", "text"}, {"text", r[i].text}}};
        for (const Media& m : r[i].media) c << QJsonObject{{"type", "text"}, {"text", m.name}} << block(m);
        QJsonObject o{{"type", "tool_result"}, {"tool_use_id", calls[i].id}, {"content", c}};
        if (r[i].failed) o["is_error"] = true;
        content << o;
      }
      myTalk << QJsonObject{{"role", "user"}, {"content", content}};
      then();
    });
  }

private:
  bool direct() const { return my.address.isEmpty(); }     // Claude itself, not a gateway to it
  bool ownWeb() const override { return direct(); }
  QJsonArray myTalk;
  qsizetype  myTurnAt = 0;            // where in it the turn in hand began
  QMap<int, QJsonObject> myBlocks;
  QMap<int, QString>     myJson;
  QString myStopReason;
};

// ---------------------------------------------------------------------- OpenAI

class OpenAiApi : public ApiAgent {
public:
  using ApiAgent::ApiAgent;

protected:
  // A video stays here. The model is told there is one, and asks for the
  // moments of it that it wants to see (aside(), below).
  QJsonObject part(const Media& m) {
    if (!m.isVideo()) return {{"type", "input_image"}, {"image_url", urlOf(m)}};
    const QString id = QString("video-%1").arg(myVideos.size() + 1);
    myVideos[id] = m.video;
    return {{"type", "input_video_reference"}, {"execution", "client"}, {"video_id", id}};
  }
  void write(const QString& text, const QList<Media>& media, std::function<void()> then) override {
    QJsonArray content;
    for (const Media& m : media) content << part(m);
    content << QJsonObject{{"type", "input_text"}, {"text", text}};
    myTalk << QJsonObject{{"role", "user"}, {"content", content}};
    then();
  }
  QNetworkRequest request() override { return requestFor(my, "/responses"); }
  QJsonObject body() override {
    QJsonArray tools;
    for (const ToolSpec& t : offered())
      tools << QJsonObject{{"type", "function"}, {"name", t.name}, {"description", t.about}, {"parameters", t.schema}, {"strict", false}};
    if (my.takesVideo()) tools << QJsonObject{{"type", "video_read"}, {"execution", "client"}};
    if (ownWeb()) tools << QJsonObject{{"type", "web_search"}};
    return {{"model", my.model.isEmpty() ? QString("gpt-6.3-astra") : my.model}, {"stream", true}, {"store", false},
            {"include", QJsonArray{"reasoning.encrypted_content"}}, {"instructions", myBrief}, {"tools", tools}, {"input", myTalk}};
  }
  void event(const QJsonObject& e) override {
    const QString type = e["type"].toString();
    if (type == "response.output_text.delta" || type == "response.refusal.delta") emit said(e["delta"].toString());
    else if (type == "response.output_item.added" && e["item"].toObject()["type"].toString() == "message") emit paused();
    else if (type == "response.output_item.done" && e["item"].toObject()["type"].toString() == "web_search_call")
      emit did("Searching the web", e["item"].toObject()["action"].toObject()["query"].toString());
    else if (type == "response.completed" || type == "response.incomplete") myOutput = e["response"].toObject()["output"].toArray();
    else if (type == "response.failed") myTrouble = e["response"].toObject()["error"].toObject()["message"].toString("OpenAI stopped with an error");
    else if (type == "error") myTrouble = e["message"].toString(e["error"].toObject()["message"].toString("OpenAI stopped with an error"));
  }
  QList<Call> take() override {
    QList<Call> calls;
    myReads.clear();
    for (const auto& v : myOutput) {
      const QJsonObject o = v.toObject();
      const QString type = o["type"].toString();
      myTalk << o;
      if (type == "function_call") {
        Call c{o["call_id"].toString(), o["name"].toString(), {}, false};
        c.args = jsonIn(o["arguments"].toString(), &c.unread);
        calls << c;
      } else if ((type == "video_read_call" || type == "video_metadata_call") && o["execution"].toString() == "client") myReads << o;
    }
    myOutput = {};
    myGoOn = !myReads.isEmpty();
    return calls;
  }
  void answer(const QList<Call>& calls, const QList<ToolResult>& results, std::function<void()> then) override {
    QJsonArray videos;
    for (int i = 0; i < calls.size(); ++i) {
      QJsonArray out{QJsonObject{{"type", "input_text"}, {"text", (results[i].failed ? "Failed: " : "") + results[i].text}}};
      for (const Media& m : results[i].media) (m.isVideo() ? videos : out) << part(m);
      myTalk << QJsonObject{{"type", "function_call_output"}, {"call_id", calls[i].id}, {"output", out}};
    }
    // (A tool's answer can hold a picture and not a video: that comes after.)
    if (!videos.isEmpty()) {
      videos << QJsonObject{{"type", "input_text"}, {"text", "The video that tool made."}};
      myLater = QJsonObject{{"role", "user"}, {"content", videos}};
    }
    then();
  }
  void aside(std::function<void()> then) override {
    if (myReads.isEmpty()) {
      if (!myLater.isEmpty()) { myTalk << myLater; myLater = {}; }
      then();
      return;
    }
    const QJsonObject o = myReads.takeFirst();
    const QString id = o["call_id"].toString();
    const auto v = myVideos.value(o["video_id"].toString());
    auto give = [this, then, id, o](const QJsonValue& output) {
      myTalk << QJsonObject{{"type", o["type"].toString() == "video_read_call" ? "video_read_call_output" : "video_metadata_call_output"},
                            {"execution", "client"}, {"call_id", id}, {"status", "completed"}, {"output", output}};
      aside(then);
    };
    if (!v) { give("There is no video of that name."); return; }
    if (o["type"].toString() == "video_metadata_call") {
      give(QJsonObject{{"duration_seconds", v->seconds}, {"width", v->size.width()}, {"height", v->size.height()},
                       {"source_fps", v->fps}, {"has_audio", v->sound}});
      return;
    }
    const double from = o["start_seconds"].toDouble(), to = o["end_seconds"].toDouble(v->seconds);
    const QJsonArray wants = o["modalities"].toArray();
    const QJsonObject f = o["frames"].toObject(), s = f["size"].toObject(), k = f["crop"].toObject();
    auto withSound = [this, v, from, to, wants, give](const QJsonObject& output) {
      if (!v->sound || !wants.contains("audio")) { give(output.isEmpty() ? QJsonValue("Nothing could be read there. Try a shorter stretch.") : QJsonValue(output)); return; }
      soundOf(this, v, from, to, [output, from, give](const QByteArray& wav) mutable {
        if (!wav.isEmpty()) output["audio"] = QJsonObject{{"start_seconds", from}, {"audio_url", dataUrl(wav, "audio/wav")}};
        give(output.isEmpty() ? QJsonValue("Nothing could be read there. Try a shorter stretch.") : QJsonValue(output));
      });
    };
    if (!wants.contains("frames")) { withSound({}); return; }
    const QSize size(s["width"].toInt(), s["height"].toInt());
    const QRect crop(k["x"].toInt(), k["y"].toInt(), k["width"].toInt(), k["height"].toInt());
    framesOf(this, v, from, to, f["fps"].toDouble(1), size.isEmpty() ? QSize() : size, crop.isEmpty() ? QRect() : crop,
             [withSound](const QList<Frame>& frames) {
      QJsonArray list;
      for (const Frame& i : frames) list << QJsonObject{{"timestamp_seconds", i.at}, {"image_url", urlOf(Media::picture(i.image, {}))}};
      withSound(list.isEmpty() ? QJsonObject() : QJsonObject{{"frames", list}});
    });
  }

private:
  bool ownWeb() const override { return my.address.isEmpty(); }
  QJsonArray myTalk, myOutput;
  QJsonObject myLater;
  QList<QJsonObject> myReads;
  QMap<QString, std::shared_ptr<Video>> myVideos;
};

// ---------------------------------------------------------------------- Gemini

class GeminiApi : public ApiAgent {
public:
  using ApiAgent::ApiAgent;

protected:
  // Every picture and video as a part of its own; a video whole, as an MP4.
  void parts(QList<Media> left, QJsonArray out, std::function<void(QJsonArray)> done) {
    if (left.isEmpty()) { done(out); return; }
    const Media m = left.takeFirst();
    auto put = [this, left, out, done](const QByteArray& b, const QString& mime) mutable {
      out << QJsonObject{{"inlineData", QJsonObject{{"mimeType", mime}, {"data", QString::fromLatin1(b.toBase64())}}}};
      parts(left, out, done);
    };
    if (!m.isVideo()) { QString mime; const QByteArray b = encoded(m.image, &mime); put(b, mime); return; }
    mp4Of(this, m.video, [this, m, left, out, done, put](const QByteArray& mp4) mutable {
      // Past what a request can hold, or nothing to make it with: pictures.
      if (!mp4.isEmpty() && mp4.size() < 70 * 1024 * 1024) { put(mp4, "video/mp4"); return; }
      stillsOf(this, m, 10, [this, left, out, done](const QList<Media>& stills) { parts(stills + left, out, done); });
    });
  }
  void write(const QString& text, const QList<Media>& media, std::function<void()> then) override {
    parts(media, {}, [this, text, then](QJsonArray p) {
      p << QJsonObject{{"text", text}};
      myTalk << QJsonObject{{"role", "user"}, {"parts", p}};
      then();
    });
  }
  QNetworkRequest request() override {
    return requestFor(my, "/models/" + (my.model.isEmpty() ? QString("gemini-4-carbon") : my.model) + ":streamGenerateContent?alt=sse");
  }
  QJsonObject body() override {
    QJsonArray tools;
    for (const ToolSpec& t : offered()) tools << QJsonObject{{"name", t.name}, {"description", t.about}, {"parametersJsonSchema", t.schema}};
    return {{"systemInstruction", QJsonObject{{"parts", QJsonArray{QJsonObject{{"text", myBrief}}}}}},
            {"tools", my.address.isEmpty() ? QJsonArray{QJsonObject{{"functionDeclarations", tools}}, QJsonObject{{"googleSearch", QJsonObject{}}}}
                                           : QJsonArray{QJsonObject{{"functionDeclarations", tools}}}},
            {"toolConfig", my.address.isEmpty() ? QJsonObject{{"includeServerSideToolInvocations", true}} : QJsonObject{}}, {"contents", myTalk}};
  }
  void event(const QJsonObject& e) override {
    if (e.contains("error")) { myTrouble = e["error"].toObject()["message"].toString("Gemini stopped with an error"); return; }
    if (const QString no = e["promptFeedback"].toObject()["blockReason"].toString(); !no.isEmpty()) myTrouble = "Gemini declined that request";
    for (const auto& v : e["candidates"].toArray()[0].toObject()["content"].toObject()["parts"].toArray()) {
      const QJsonObject p = v.toObject();
      myParts << p;
      if (p.contains("text") && !p["thought"].toBool()) emit said(p["text"].toString());
    }
  }
  QList<Call> take() override {
    QList<Call> calls;
    for (const auto& v : myParts)
      if (const QJsonObject f = v.toObject()["functionCall"].toObject(); !f.isEmpty())
        calls << Call{f["id"].toString(), f["name"].toString(), f["args"].toObject(), false};
    if (!myParts.isEmpty()) myTalk << QJsonObject{{"role", "model"}, {"parts", myParts}};
    myParts = {};
    if (!calls.isEmpty()) emit paused();
    return calls;
  }
  void answer(const QList<Call>& calls, const QList<ToolResult>& results, std::function<void()> then) override {
    QJsonArray p;
    QList<Media> all;
    for (int i = 0; i < calls.size(); ++i) {
      QJsonObject f{{"name", calls[i].name}, {"response", QJsonObject{{results[i].failed ? "error" : "output", results[i].text}}}};
      if (!calls[i].id.isEmpty()) f["id"] = calls[i].id;
      p << QJsonObject{{"functionResponse", f}};
      all += results[i].media;
    }
    parts(all, p, [this, then](const QJsonArray& whole) { myTalk << QJsonObject{{"role", "user"}, {"parts", whole}}; then(); });
  }

private:
  QJsonArray myTalk, myParts;
};

// ------------------------------------------------------------------- the others

class ChatApi : public ApiAgent {
public:
  using ApiAgent::ApiAgent;

protected:
  static QJsonObject block(const Media& m) { return {{"type", "image_url"}, {"image_url", QJsonObject{{"url", urlOf(m)}}}}; }
  void write(const QString& text, const QList<Media>& media, std::function<void()> then) override {
    if (myTalk.isEmpty()) myTalk << QJsonObject{{"role", "system"}, {"content", myBrief}};
    // Plain words where there is no picture: some know no other form.
    if (media.isEmpty()) myTalk << QJsonObject{{"role", "user"}, {"content", text}};
    else {
      QJsonArray c{QJsonObject{{"type", "text"}, {"text", text}}};
      for (const Media& m : media) c << block(m);
      myTalk << QJsonObject{{"role", "user"}, {"content", c}};
    }
    then();
  }
  QNetworkRequest request() override { return requestFor(my, "/chat/completions"); }
  QJsonObject body() override {
    QJsonArray tools;
    for (const ToolSpec& t : offered())
      tools << QJsonObject{{"type", "function"}, {"function", QJsonObject{{"name", t.name}, {"description", t.about}, {"parameters", t.schema}}}};
    myText.clear();
    myCalls.clear();
    return {{"model", my.model}, {"stream", true}, {"tools", tools}, {"messages", myTalk}};
  }
  void event(const QJsonObject& e) override {
    if (e.contains("error")) { myTrouble = e["error"].isString() ? e["error"].toString() : e["error"].toObject()["message"].toString(my.name + " stopped with an error"); return; }
    const QJsonObject d = e["choices"].toArray()[0].toObject()["delta"].toObject();
    if (const QString t = d["content"].toString(); !t.isEmpty()) { myText += t; emit said(t); }
    for (const auto& v : d["tool_calls"].toArray()) {
      const QJsonObject c = v.toObject(), f = c["function"].toObject();
      QJsonObject& whole = myCalls[c["index"].toInt()];
      if (c.contains("id")) whole["id"] = c["id"];
      whole["name"] = whole["name"].toString() + f["name"].toString();
      whole["arguments"] = whole["arguments"].toString() + f["arguments"].toString();
    }
  }
  QList<Call> take() override {
    QList<Call> calls;
    QJsonArray list;
    for (const QJsonObject& c : std::as_const(myCalls)) {
      Call k{c["id"].toString(QUuid::createUuid().toString(QUuid::Id128)), c["name"].toString(), {}, false};
      k.args = jsonIn(c["arguments"].toString(), &k.unread);
      calls << k;
      list << QJsonObject{{"id", k.id}, {"type", "function"}, {"function", QJsonObject{{"name", k.name}, {"arguments", k.unread ? QString("{}") : c["arguments"].toString()}}}};
    }
    QJsonObject m{{"role", "assistant"}, {"content", myText}};
    if (!list.isEmpty()) { m["tool_calls"] = list; emit paused(); }
    myTalk << m;
    return calls;
  }
  void answer(const QList<Call>& calls, const QList<ToolResult>& results, std::function<void()> then) override {
    asPictures(this, results, 0, [this, calls, then](const QList<ToolResult>& r) {
      QList<Media> seen;
      for (int i = 0; i < calls.size(); ++i) {
        myTalk << QJsonObject{{"role", "tool"}, {"tool_call_id", calls[i].id}, {"content", (r[i].failed ? "Failed: " : "") + r[i].text}};
        seen += r[i].media;
      }
      // A tool's answer is words here: what it shows comes as the next message.
      if (!seen.isEmpty()) {
        QJsonArray c{QJsonObject{{"type", "text"}, {"text", "The pictures those tools took."}}};
        for (const Media& m : seen) c << block(m);
        myTalk << QJsonObject{{"role", "user"}, {"content", c}};
      }
      then();
    });
  }

private:
  QJsonArray myTalk;
  QString    myText;
  QMap<int, QJsonObject> myCalls;
};

}  // namespace

Agent* makeApiAgent(const Connection& c, Tools& tools, const QString& folder, QObject* parent) {
  switch (c.kind) {
    case Connection::Kind::ClaudeApi: return new ClaudeApi(c, tools, folder, parent);
    case Connection::Kind::OpenAiApi: return new OpenAiApi(c, tools, folder, parent);
    case Connection::Kind::GeminiApi: return new GeminiApi(c, tools, folder, parent);
    default:                          return new ChatApi(c, tools, folder, parent);
  }
}

void apiModels(const Connection& c, QObject* context, std::function<void(QStringList, QString)> done) {
  QNetworkReply* r = net().get(requestFor(c, c.kind == Connection::Kind::ClaudeApi ? "/models?limit=100" : c.kind == Connection::Kind::GeminiApi ? "/models?pageSize=200" : "/models"));
  QObject::connect(r, &QNetworkReply::finished, context, [r, c, done] {
    r->deleteLater();
    const QByteArray all = r->readAll();
    if (r->error() != QNetworkReply::NoError) { done({}, reason(c, r, all)); return; }
    const QJsonObject o = QJsonDocument::fromJson(all).object();
    QStringList out;
    for (const auto& v : (c.kind == Connection::Kind::GeminiApi ? o["models"] : o["data"]).toArray()) {
      const QJsonObject m = v.toObject();
      QString id = c.kind == Connection::Kind::GeminiApi ? m["name"].toString().section('/', -1) : m["id"].toString();
      if (c.kind == Connection::Kind::GeminiApi && !m["supportedGenerationMethods"].toArray().contains("generateContent")) continue;
      // OpenAI lists everything it has: only the ones that hold a conversation.
      if (c.kind == Connection::Kind::OpenAiApi && (!id.startsWith("gpt-") || id.contains("image") || id.contains("audio") || id.contains("realtime") || id.contains("transcribe") || id.contains("tts"))) continue;
      out << id;
    }
    done(out, {});
  });
}

}  // namespace ai
