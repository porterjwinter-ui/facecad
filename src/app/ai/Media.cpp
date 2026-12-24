#include "Media.hpp"

#include <QBuffer>
#include <QCoreApplication>
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QImageReader>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QPointer>
#include <QProcess>
#include <QStandardPaths>
#include <QTemporaryDir>
#include <QThreadPool>

#include <algorithm>
#include <cmath>

namespace ai {
namespace {

const QStringList kVideo = {"mp4", "mov", "webm", "mkv", "avi", "m4v"};
constexpr int kMostFrames = 240;        // of one request

QString tool(const char* name) { return QStandardPaths::findExecutable(QString::fromLatin1(name)); }

// Runs a program to its end and returns what it wrote. Never on the main thread
// but for ffprobe, which answers at once.
QByteArray outputOf(const QString& program, const QStringList& args, int ms, const QByteArray& input = {}) {
  QProcess p;
  p.setStandardErrorFile(QProcess::nullDevice());
  p.start(program, args);
  if (!p.waitForStarted(3000)) return {};
  if (!input.isEmpty()) p.write(input);
  p.closeWriteChannel();
  if (!p.waitForFinished(ms)) { p.kill(); p.waitForFinished(1000); return {}; }
  return p.exitCode() == 0 ? p.readAllStandardOutput() : QByteArray();
}

// `work` on another thread, then `done` with its answer on this one.
template <class T>
void aside(QObject* context, std::function<T()> work, std::function<void(T)> done) {
  QPointer<QObject> who(context);
  QThreadPool::globalInstance()->start([who, work = std::move(work), done = std::move(done)] {
    T out = work();
    QMetaObject::invokeMethod(QCoreApplication::instance(), [who, done, out = std::move(out)] {
      if (who) done(out);
    }, Qt::QueuedConnection);
  });
}

// PNGs one after another, as image2pipe writes them.
QList<QImage> pngsIn(const QByteArray& all) {
  static const QByteArray kStart("\x89PNG\r\n\x1a\n", 8);
  QList<QImage> out;
  qsizetype at = all.indexOf(kStart);
  while (at >= 0) {
    const qsizetype next = all.indexOf(kStart, at + 8);
    out << QImage::fromData(all.mid(at, next < 0 ? -1 : next - at), "PNG");
    at = next;
  }
  return out;
}

QImage fitted(QImage i, const QSize& size, const QRect& crop) {
  if (crop.isValid()) i = i.copy(crop);
  if (size.isValid() && i.size() != size) i = i.scaled(size, Qt::IgnoreAspectRatio, Qt::SmoothTransformation);
  return i;
}

}  // namespace

Media Media::picture(const QImage& i, const QString& name) {
  Media m;
  m.image = i;
  m.name = name;
  return m;
}

bool haveFfmpeg() {
  static const bool have = !tool("ffmpeg").isEmpty() && !tool("ffprobe").isEmpty();
  return have;
}

bool canAttach(const QString& path) {
  const QString end = QFileInfo(path).suffix().toLower();
  return kVideo.contains(end) || QImageReader::supportedImageFormats().contains(end.toLatin1());
}

QString fileFilter() {
  QStringList ends;
  for (const QByteArray& f : QImageReader::supportedImageFormats()) ends << "*." + QString::fromLatin1(f);
  for (const QString& f : kVideo) ends << "*." + f;
  return "Pictures and video (" + ends.join(' ') + ")";
}

Media Media::file(const QString& path, QString* why) {
  Media m;
  const QFileInfo f(path);
  m.name = f.fileName();
  auto no = [&](const QString& reason) { if (why) *why = reason; return Media(); };
  if (!f.isReadable()) return no(QString("%1 cannot be read").arg(m.name));
  if (!kVideo.contains(f.suffix().toLower())) {
    QImageReader r(path);
    r.setAutoTransform(true);
    m.image = r.read();
    return m.image.isNull() ? no(QString("%1 is not a picture or video").arg(m.name)) : m;
  }
  if (!haveFfmpeg()) return no("Video needs ffmpeg, which is not installed");
  const QByteArray said = outputOf(tool("ffprobe"), {"-v", "error", "-show_entries",
      "format=duration:stream=codec_type,width,height,avg_frame_rate", "-of", "json", "file:" + f.absoluteFilePath()}, 10000);
  const QJsonObject o = QJsonDocument::fromJson(said).object();
  auto v = std::make_shared<Video>();
  v->path = f.absoluteFilePath();
  v->seconds = o["format"].toObject()["duration"].toString().toDouble();
  for (const auto& s : o["streams"].toArray()) {
    const QJsonObject st = s.toObject();
    if (st["codec_type"].toString() == "audio") v->sound = true;
    if (st["codec_type"].toString() != "video" || v->size.isValid()) continue;
    v->size = QSize(st["width"].toInt(), st["height"].toInt());
    const QStringList rate = st["avg_frame_rate"].toString().split('/');
    v->fps = rate.size() == 2 && rate[1].toDouble() > 0 ? rate[0].toDouble() / rate[1].toDouble() : 30;
  }
  if (!v->size.isValid() || v->seconds <= 0) return no(QString("%1 has no video in it").arg(m.name));
  m.video = v;
  return m;
}

QByteArray encoded(const QImage& i, QString* mime, int edge) {
  QImage s = i;
  if (std::max(s.width(), s.height()) > edge)
    s = s.scaled(edge, edge, Qt::KeepAspectRatio, Qt::SmoothTransformation);
  QByteArray out;
  QBuffer b(&out);
  b.open(QIODevice::WriteOnly);
  s.save(&b, "PNG");
  if (mime) *mime = "image/png";
  if (out.size() > 1500000) {           // a photograph: a PNG of one is all size
    out.clear();
    b.seek(0);
    s.convertToFormat(QImage::Format_RGB888).save(&b, "JPEG", 88);
    if (mime) *mime = "image/jpeg";
  }
  return out;
}

QString dataUrl(const QByteArray& bytes, const QString& mime) {
  return "data:" + mime + ";base64," + QString::fromLatin1(bytes.toBase64());
}

void framesOf(QObject* context, std::shared_ptr<Video> v, double from, double to, double fps, QSize size, QRect crop,
              std::function<void(QList<Frame>)> done) {
  from = std::clamp(from, 0.0, v->seconds);
  to = std::clamp(to, from, v->seconds);
  fps = std::clamp(fps, 0.01, std::max(v->fps, 1.0));
  const int count = std::min(kMostFrames, std::max(1, int(std::ceil((to - from) * fps - 1e-6))));
  if (v->draw) {
    QList<Frame> out;
    for (int i = 0; i < count; ++i) {
      const double t = from + i / fps;
      const QImage f = fitted(v->draw(t), size, crop);
      if (!f.isNull()) out << Frame{t, f};
    }
    QMetaObject::invokeMethod(context, [done, out] { done(out); }, Qt::QueuedConnection);
    return;
  }
  const QString path = v->path;
  aside<QList<Frame>>(context, [=] {
    QStringList filter;
    if (crop.isValid()) filter << QString("crop=%1:%2:%3:%4").arg(crop.width()).arg(crop.height()).arg(crop.x()).arg(crop.y());
    filter << QString("fps=%1").arg(fps);
    if (size.isValid()) filter << QString("scale=%1:%2").arg(size.width()).arg(size.height());
    const QByteArray all = outputOf(tool("ffmpeg"), {"-v", "error", "-ss", QString::number(from, 'f', 3), "-i", "file:" + path,
        "-t", QString::number(std::max(to - from, 0.001), 'f', 3), "-vf", filter.join(','), "-frames:v", QString::number(count),
        "-f", "image2pipe", "-c:v", "png", "-"}, 60000);
    QList<Frame> out;
    int i = 0;
    for (const QImage& f : pngsIn(all)) { if (!f.isNull()) out << Frame{from + i / fps, f}; ++i; }
    return out;
  }, std::move(done));
}

void stillsOf(QObject* context, const Media& video, int count, std::function<void(QList<Media>)> done) {
  const auto v = video.video;
  const QString name = video.name;
  framesOf(context, v, 0, v->seconds, count / std::max(v->seconds, 0.001), QSize(), QRect(), [name, done](const QList<Frame>& frames) {
    QList<Media> out;
    for (const Frame& f : frames) out << Media::picture(f.image, QString("%1 at %2 s").arg(name).arg(f.at, 0, 'f', 1));
    done(out);
  });
}

void mp4Of(QObject* context, std::shared_ptr<Video> v, std::function<void(QByteArray)> done) {
  if (!v->draw) {
    const QString path = v->path;
    // An MP4 goes as it is; anything else is made into one, small.
    aside<QByteArray>(context, [path] {
      if (path.endsWith(".mp4", Qt::CaseInsensitive)) {
        QFile f(path);
        return f.open(QIODevice::ReadOnly) ? f.readAll() : QByteArray();
      }
      return outputOf(tool("ffmpeg"), {"-v", "error", "-i", "file:" + path, "-c:v", "libx264", "-pix_fmt", "yuv420p", "-vf",
          "scale='min(1280,iw)':-2", "-movflags", "frag_keyframe+empty_moov", "-f", "mp4", "-"}, 300000);
    }, std::move(done));
    return;
  }
  if (!haveFfmpeg()) { QMetaObject::invokeMethod(context, [done] { done({}); }, Qt::QueuedConnection); return; }
  const double fps = v->fps;
  framesOf(context, v, 0, v->seconds, fps, QSize(), QRect(), [context, fps, done](const QList<Frame>& frames) {
    aside<QByteArray>(context, [frames, fps] {
      QByteArray all;
      for (const Frame& f : frames) {
        QBuffer b;
        b.open(QIODevice::WriteOnly);
        f.image.save(&b, "PNG");
        all += b.data();
      }
      // (An encoder may be missing from a distribution's ffmpeg: the next is tried.)
      for (const char* codec : {"libx264", "libopenh264", "mpeg4"}) {
        const QByteArray out = outputOf(tool("ffmpeg"), {"-v", "error", "-f", "image2pipe", "-framerate", QString::number(fps), "-i", "-",
            "-c:v", codec, "-pix_fmt", "yuv420p", "-vf", "pad=ceil(iw/2)*2:ceil(ih/2)*2", "-movflags", "frag_keyframe+empty_moov",
            "-f", "mp4", "-"}, 60000, all);
        if (!out.isEmpty()) return out;
      }
      return QByteArray();
    }, done);
  });
}

void soundOf(QObject* context, std::shared_ptr<Video> v, double from, double to, std::function<void(QByteArray)> done) {
  if (!v->sound || v->path.isEmpty()) { QMetaObject::invokeMethod(context, [done] { done({}); }, Qt::QueuedConnection); return; }
  const QString path = v->path;
  aside<QByteArray>(context, [=] {
    // Written to a file: a WAV sent down a pipe cannot say how long it is.
    QTemporaryDir dir;
    const QString out = dir.filePath("s.wav");
    outputOf(tool("ffmpeg"), {"-v", "error", "-ss", QString::number(from, 'f', 3), "-i", "file:" + path, "-t",
        QString::number(std::max(0.0125, to - from), 'f', 3), "-vn", "-ac", "1", "-ar", "16000", out}, 60000);
    QFile f(out);
    return f.open(QIODevice::ReadOnly) ? f.readAll() : QByteArray();
  }, std::move(done));
}

}  // namespace ai
