#include "Outside.hpp"

#include <QDir>
#include <QHostAddress>
#include <QJsonDocument>
#include <QNetworkAccessManager>
#include <QNetworkReply>
#include <QRegularExpression>
#include <QTextDocument>
#include <QTimer>
#include <QUrl>

#include <algorithm>
#include <memory>

#if !defined(_WIN32)
#include <signal.h>
#include <unistd.h>
#endif

namespace ai {
namespace {

constexpr int kMostOut = 30000;            // characters of one command's output
constexpr qint64 kMostPage = 6 * 1024 * 1024;

QJsonObject schema(const char* t) { return QJsonDocument::fromJson(t).object(); }

// The middle goes, not the end: how it came out is at the end.
QString fitted(const QString& s, int most) {
  if (s.size() <= most) return s;
  return s.left(most / 3) + QString("\n... %1 characters left out ...\n").arg(s.size() - most) + s.right(most - most / 3);
}

// Not a way to look round the owner's own network.
bool isPrivate(const QUrl& u) {
  const QString h = u.host().toLower();
  const QHostAddress a(h);
  return h.isEmpty() || h == "localhost" || h.endsWith(".local") || h.endsWith(".localhost") || h.endsWith(".internal") ||
         (!a.isNull() && !a.isGlobal());
}

}  // namespace

ToolSpec Outside::shell() {
  return {"shell", "Run a command on the owner's computer and get what it prints: Python for calculations, curl, git, anything installed. "
                   "It starts in the folder of the design. Say what it is for: they may be asked to allow it.",
          schema(R"({"type":"object","properties":{
            "command":{"type":"string"},
            "why":{"type":"string","description":"What it is for, in a few words"},
            "seconds":{"type":"integer","description":"How long it may take. Default 120, at most 600"}},"required":["command"]})"), false};
}

ToolSpec Outside::page() {
  return {"read_page", "Get the text of a web page.",
          schema(R"({"type":"object","properties":{"address":{"type":"string","description":"https://..."}},"required":["address"]})"), true};
}

void Outside::call(const QString& name, const QJsonObject& a, std::function<void(ToolResult)> done) {
  if (name == "shell") run(a["command"].toString(), std::clamp(a["seconds"].toInt(120), 1, 600), std::move(done));
  else read(a["address"].toString(), std::move(done));
}

void Outside::stop() {
  if (!myProcess) return;
#if !defined(_WIN32)
  // It and all that it started: they are a group of their own.
  if (myProcess->processId() > 0) ::kill(-pid_t(myProcess->processId()), SIGKILL);
#endif
  myProcess->kill();
}

void Outside::run(const QString& command, int seconds, std::function<void(ToolResult)> done) {
  if (command.trimmed().isEmpty()) { done({"There was no command.", {}, true}); return; }
  auto* p = new QProcess(this);
  myProcess = p;
  QDir().mkpath(myFolder);
  p->setWorkingDirectory(myFolder);
  p->setProcessChannelMode(QProcess::MergedChannels);
  p->setStandardInputFile(QProcess::nullDevice());
  // The keys to the services are for this app, not for what is run.
  QProcessEnvironment env = QProcessEnvironment::systemEnvironment();
  for (const char* k : {"ANTHROPIC_API_KEY", "OPENAI_API_KEY", "GEMINI_API_KEY", "GOOGLE_API_KEY"}) env.remove(k);
  p->setProcessEnvironment(env);
#if !defined(_WIN32)
  p->setChildProcessModifier([] { ::setpgid(0, 0); });
#endif
  auto out = std::make_shared<QByteArray>();
  auto late = std::make_shared<bool>(false);
  connect(p, &QProcess::readyRead, p, [p, out] { if (out->size() < 4000000) *out += p->readAll(); else p->readAll(); });
  auto finish = [p, out, late, seconds, done](const QString& end, bool failed) {
    QString said = fitted(QString::fromUtf8(*out).trimmed(), kMostOut);
    if (*late) said += QString("\nStopped after %1 seconds.").arg(seconds);
    p->deleteLater();
    done({said.isEmpty() ? end : said + "\n" + end, {}, failed});
  };
  connect(p, &QProcess::finished, p, [p, out, finish](int code, QProcess::ExitStatus s) {
    *out += p->readAll();
    finish(s == QProcess::NormalExit ? QString("(exit status %1)").arg(code) : QString("(it was stopped)"), code != 0 || s != QProcess::NormalExit);
  });
  connect(p, &QProcess::errorOccurred, p, [finish](QProcess::ProcessError e) { if (e == QProcess::FailedToStart) finish("It could not be started.", true); });
  QTimer::singleShot(seconds * 1000, p, [this, p, late] { if (p == myProcess) { *late = true; stop(); } });
#if defined(_WIN32)
  p->start("powershell", {"-NoProfile", "-Command", command});
#else
  p->start(QFile::exists("/bin/bash") ? "/bin/bash" : "/bin/sh", {"-c", command});
#endif
}

void Outside::read(const QString& address, std::function<void(ToolResult)> done) {
  const QUrl u(address.trimmed());
  if ((u.scheme() != "https" && u.scheme() != "http") || isPrivate(u)) { done({"That is not the address of a public web page.", {}, true}); return; }
  static QNetworkAccessManager net;
  QNetworkRequest r(u);
  r.setHeader(QNetworkRequest::UserAgentHeader, "Mozilla/5.0 (compatible; facecad)");
  r.setAttribute(QNetworkRequest::RedirectPolicyAttribute, QNetworkRequest::UserVerifiedRedirectPolicy);
  r.setTransferTimeout(30000);
  QNetworkReply* reply = net.get(r);
  connect(reply, &QNetworkReply::redirected, reply, [reply](const QUrl& to) {
    if (!isPrivate(to) && (to.scheme() == "https" || to.scheme() == "http")) emit reply->redirectAllowed(); else reply->abort();
  });
  connect(reply, &QNetworkReply::downloadProgress, reply, [reply](qint64 got, qint64) { if (got > kMostPage) reply->abort(); });
  connect(reply, &QNetworkReply::finished, this, [reply, done] {
    reply->deleteLater();
    if (reply->error() != QNetworkReply::NoError) { done({"The page could not be read: " + reply->errorString(), {}, true}); return; }
    const QString kind = reply->header(QNetworkRequest::ContentTypeHeader).toString();
    const QByteArray all = reply->readAll();
    if (!kind.contains("text") && !kind.contains("json") && !kind.contains("xml")) { done({"That is not a page of text (" + kind + ").", {}, true}); return; }
    QString text = QString::fromUtf8(all);
    if (kind.contains("html")) {
      static const QRegularExpression kUnseen("<(script|style|noscript|svg|head)\\b.*?</\\1>", QRegularExpression::DotMatchesEverythingOption | QRegularExpression::CaseInsensitiveOption);
      static const QRegularExpression kGaps("\\n\\s*\\n\\s*\\n+");
      text.remove(kUnseen);
      QTextDocument d;
      d.setHtml(text);
      text = d.toPlainText().replace(kGaps, "\n\n");
    }
    done({reply->url().toString() + "\n\n" + fitted(text.trimmed(), 40000), {}, false});
  });
}

}  // namespace ai
