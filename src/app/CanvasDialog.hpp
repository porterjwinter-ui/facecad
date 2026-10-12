#pragma once
#include <QByteArray>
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
bool askCanvas(QWidget* parent, CanvasSpec& spec, bool requireImage);
