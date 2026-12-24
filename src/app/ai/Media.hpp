// Pictures and video on their way to an AI.
//
// Each takes what it can: a picture as it is; a video whole, or by the
// moments the AI asks for, or as a row of pictures where video is not taken.
// So a video here is a thing frames can be had from at any time, and only
// becomes a file or a list of pictures when it is known who it is for.
//
// Frames of a video file, its length and its sound come from ffmpeg, which is
// looked for and not required: without it a video file cannot be attached and
// the app says so. A turn round the model is drawn by the canvas and needs
// nothing.
#pragma once

#include <QByteArray>
#include <QImage>
#include <QList>
#include <QRect>
#include <QSize>
#include <QString>

#include <functional>
#include <memory>

class QObject;

namespace ai {

struct Video {
  QString path;                               // a file; empty for one that is drawn
  std::function<QImage(double t)> draw;       // a frame of one that is drawn (main thread)
  double  seconds = 0;
  double  fps = 0;
  QSize   size;
  bool    sound = false;
};

struct Media {
  QString    name;
  QImage     image;                           // a picture
  std::shared_ptr<Video> video;               // or a video
  bool isVideo() const { return bool(video); }

  static Media picture(const QImage& i, const QString& name);
  // A picture or video file. A null Media, with the reason, if it is neither.
  static Media file(const QString& path, QString* why);
  bool isNull() const { return image.isNull() && !video; }
};

// A picture as a PNG (or a JPEG, for photographs), no longer than `edge` on
// its long side.
QByteArray encoded(const QImage& i, QString* mime, int edge = 1568);
QString    dataUrl(const QByteArray& bytes, const QString& mime);

bool haveFfmpeg();
// What can be attached, for a file dialog.
QString fileFilter();
bool    canAttach(const QString& path);

// Frames at `fps` from `from` up to but not including `to`, `size` each
// (invalid: as they are), out of `crop` if that is given. Reading a file is
// done on another thread; `done` is called on this one, unless `context` has
// gone by then.
struct Frame { double at; QImage image; };
void framesOf(QObject* context, std::shared_ptr<Video> v, double from, double to, double fps, QSize size, QRect crop,
              std::function<void(QList<Frame>)> done);
// A few pictures spread over the whole of it, for an AI that does not take
// video, each with its time in its name.
void stillsOf(QObject* context, const Media& video, int count, std::function<void(QList<Media>)> done);
// All of it as an MP4 (empty if it could not be made).
void mp4Of(QObject* context, std::shared_ptr<Video> v, std::function<void(QByteArray)> done);
// Its sound from `from` to `to`, as a WAV.
void soundOf(QObject* context, std::shared_ptr<Video> v, double from, double to, std::function<void(QByteArray)> done);

}  // namespace ai
