#pragma once
#include <QByteArray>
#include <QPointF>
#include <QSize>
#include <QString>

class QWidget;

// A reference picture on an origin plane, as the Canvas dialog edits it.
struct CanvasSpec {
  QByteArray png;            // the picture, as PNG bytes
  double     aspect = 1;     // height / width of the picture
  int        plane = 0;      // 0 XY, 1 XZ, 2 YZ
  double     x = 0, y = 0;   // mm, the lower-left corner on the plane
  double     width = 100;    // mm
  double     angleDeg = 0;
  double     opacity = 0.5;
};

// `requireImage`: a new canvas must have a picture; an edit may keep its own.
// `calibrate`: open the calibration straight away (the picture must be there).
bool askCanvas(QWidget* parent, CanvasSpec& spec, bool requireImage, bool calibrate = false);

// Calibration: `p1` and `p2` are pixels of a picture `px` big (top-down, as
// QImage has them) that are `distance` mm apart. The canvas is scaled so they
// are, with p1 staying where it is on the plane - or put on the origin with
// `atOrigin`. `level` turns the canvas so the line p1-p2 runs along the
// plane's first axis.
CanvasSpec calibrated(const CanvasSpec& spec, QSize px, QPointF p1, QPointF p2, double distance,
                      bool level, bool atOrigin);
// Where pixel `p` of the picture sits on the plane, in mm.
QPointF canvasPoint(const CanvasSpec& spec, QSize px, QPointF p);
