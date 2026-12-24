#include "Icons.hpp"
#include "IconKit.hpp"
#include "Theme.hpp"

#include <QApplication>
#include <QFont>
#include <QHash>
#include <QIconEngine>
#include <QPainter>
#include <QPainterPath>
#include <QPixmap>
#include <QPixmapCache>
#include <QPolygonF>
#include <QRect>
#include <QSet>
#include <QStyle>
#include <QStyleOption>
#include <cmath>

namespace icons {
namespace kit {
void setStroke(QPainter& g, QColor c, double w) {
  // Round ends and corners: the icons are soft line drawings.
  g.setPen(QPen(c, w, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
  g.setBrush(Qt::NoBrush);
}

// --- primitives -----------------------------------------------------------

// An isometric box filling `r`. Three visible faces, top lightest.
// `outline` draws the #666 silhouette that grey (existing) bodies carry and
// blue (created) bodies do not.
void isoBox(QPainter& g, QRectF r, QColor top, QColor front, QColor side,
            bool outline, double w) {
  const double x0 = r.left(), x1 = r.right(), xm = r.center().x();
  const double y = r.top(), h = r.height();
  // Isometric: the top rhombus takes the upper 40%, the walls the rest.
  const double ty = y + h * 0.40;          // where the front vertical starts
  const double by = y + h;                 // bottom of the near vertical edge
  const double sy = y + h * 0.80;          // bottom of the outer verticals
  const QPointF T(xm, y), L(x0, y + h * 0.20), R(x1, y + h * 0.20), B(xm, ty);

  QPolygonF topF;   topF   << T << R << B << L;
  QPolygonF frontF; frontF << L << B << QPointF(xm, by) << QPointF(x0, sy);
  QPolygonF sideF;  sideF  << B << R << QPointF(x1, sy) << QPointF(xm, by);

  g.setPen(Qt::NoPen);
  g.setBrush(front); g.drawPolygon(frontF);
  g.setBrush(side);  g.drawPolygon(sideF);
  g.setBrush(top);   g.drawPolygon(topF);

  // Always outlined: the icons are line drawings (IconKit.hpp).
  (void)outline;
  {
    QPen pen(outlineFor(top), w > 0 ? std::min(w, 1.4) : 1.2, Qt::SolidLine, Qt::FlatCap, Qt::RoundJoin);
    g.setPen(pen);
    g.setBrush(Qt::NoBrush);
    QPolygonF sil;
    sil << T << R << QPointF(x1, sy) << QPointF(xm, by) << QPointF(x0, sy) << L;
    g.drawPolygon(sil);
    g.drawLine(B, T);
    g.drawLine(B, L);
    g.drawLine(B, R);
    g.drawLine(B, QPointF(xm, by));
  }
}

// A thin isometric slab -- a plane or a base plate. `r` is the footprint.
void isoSlab(QPainter& g, QRectF r, QColor top, QColor front, QColor side,
             bool outline) {
  const double x0 = r.left(), x1 = r.right(), xm = r.center().x();
  const double y = r.top(), h = r.height();
  const double ry = h * 0.62;              // rhombus height
  const double t  = h - ry;                // slab thickness
  const QPointF T(xm, y), L(x0, y + ry / 2), R(x1, y + ry / 2), B(xm, y + ry);

  QPolygonF topF;   topF   << T << R << B << L;
  QPolygonF frontF; frontF << L << B << QPointF(xm, y + ry + t) << QPointF(x0, y + ry / 2 + t);
  QPolygonF sideF;  sideF  << B << R << QPointF(x1, y + ry / 2 + t) << QPointF(xm, y + ry + t);

  g.setPen(Qt::NoPen);
  g.setBrush(front); g.drawPolygon(frontF);
  g.setBrush(side);  g.drawPolygon(sideF);
  g.setBrush(top);   g.drawPolygon(topF);
  (void)outline;
  {
    g.setPen(QPen(outlineFor(top), 1.2, Qt::SolidLine, Qt::FlatCap, Qt::RoundJoin));
    g.setBrush(Qt::NoBrush);
    QPolygonF sil;
    sil << T << R << QPointF(x1, y + ry / 2 + t) << QPointF(xm, y + ry + t)
        << QPointF(x0, y + ry / 2 + t) << L;
    g.drawPolygon(sil);
    g.drawLine(L, B);
    g.drawLine(B, R);
    g.drawLine(B, QPointF(xm, y + ry + t));
  }
}

// A vertical arrow. Near-black, solid triangular head, 2px shaft.
void arrowV(QPainter& g, double x, double yTail, double yTip, int s,
            QColor c) {
  if (!c.isValid()) c = glyph();
  const double head = std::max(3.5, s * 0.18);
  const double dir  = yTip < yTail ? -1.0 : 1.0;
  setStroke(g, c, lw(s));
  g.drawLine(QPointF(x, yTail), QPointF(x, yTip - dir * head * 0.9));
  QPolygonF h;
  h << QPointF(x, yTip)
    << QPointF(x - head * 0.55, yTip - dir * head)
    << QPointF(x + head * 0.55, yTip - dir * head);
  g.setPen(Qt::NoPen);
  g.setBrush(c);
  g.drawPolygon(h);
}

void arrowH(QPainter& g, double y, double xTail, double xTip, int s,
            QColor c) {
  if (!c.isValid()) c = glyph();
  const double head = std::max(3.5, s * 0.18);
  const double dir  = xTip < xTail ? -1.0 : 1.0;
  setStroke(g, c, lw(s));
  g.drawLine(QPointF(xTail, y), QPointF(xTip - dir * head * 0.9, y));
  QPolygonF h;
  h << QPointF(xTip, y)
    << QPointF(xTip - dir * head, y - head * 0.55)
    << QPointF(xTip - dir * head, y + head * 0.55);
  g.setPen(Qt::NoPen);
  g.setBrush(c);
  g.drawPolygon(h);
}

// A curved sweep arrow, for Revolve and the orbit glyph.
void arcArrow(QPainter& g, QRectF box, int startDeg, int spanDeg, int s,
              QColor c) {
  if (!c.isValid()) c = glyph();
  setStroke(g, c, lw(s));
  g.drawArc(box, startDeg * 16, spanDeg * 16);
  const double a = (startDeg + spanDeg) * M_PI / 180.0;
  const QPointF tip(box.center().x() + box.width() / 2 * std::cos(a),
                    box.center().y() - box.height() / 2 * std::sin(a));
  // Tangent direction at the arc end.
  const double tx = -std::sin(a), ty = -std::cos(a);
  const double head = std::max(3.5, s * 0.17);
  const double px = -ty, py = tx;
  QPolygonF h;
  h << tip
    << QPointF(tip.x() - tx * head + px * head * 0.5,
               tip.y() - ty * head + py * head * 0.5)
    << QPointF(tip.x() - tx * head - px * head * 0.5,
               tip.y() - ty * head - py * head * 0.5);
  g.setPen(Qt::NoPen);
  g.setBrush(c);
  g.drawPolygon(h);
}

// An unfilled #666 rectangle: "the profile", the sketch input to a feature.
void frame(QPainter& g, QRectF r, int s, QColor c) {
  setStroke(g, c.isValid() ? c : stroke(), thin(s));
  g.drawRect(r);
}

void dashFrame(QPainter& g, QRectF r, int s, QColor c) {
  QPen p(c, lw(s), Qt::CustomDashLine, Qt::FlatCap);
  p.setDashPattern({2.0, 1.6});
  g.setPen(p);
  g.setBrush(Qt::NoBrush);
  g.drawRect(r);
}

// An upright cylinder: elliptical top plus a body.
void cylinder(QPainter& g, QRectF r, QColor top, QColor body, QColor shade,
              bool outline) {
  const double eh = r.height() * 0.26;
  QRectF topE(r.left(), r.top(), r.width(), eh);
  QRectF botE(r.left(), r.bottom() - eh, r.width(), eh);
  QPainterPath wall;
  wall.moveTo(r.left(), r.top() + eh / 2);
  wall.lineTo(r.left(), r.bottom() - eh / 2);
  wall.arcTo(botE, 180, 180);
  wall.lineTo(r.right(), r.top() + eh / 2);
  g.setPen(Qt::NoPen);
  g.setBrush(body);
  g.drawPath(wall);
  // A darker lower-right band for the shading Fusion's cylinder carries.
  QPainterPath sh = wall;
  g.setClipPath(sh);
  g.setBrush(shade);
  g.drawRect(QRectF(r.center().x() + r.width() * 0.16, r.top(),
                    r.width() * 0.34, r.height()));
  g.setClipping(false);
  g.setBrush(top);
  g.drawEllipse(topE);
  (void)outline;
  g.setPen(QPen(outlineFor(top), 1.2));
  g.setBrush(Qt::NoBrush);
  g.drawPath(wall);
  g.drawEllipse(topE);
}

// A quarter-round crescent: the blue surface a Fillet creates.
void filletCrescent(QPainter& g, QRectF r, int s) {
  QPainterPath p;
  p.moveTo(r.topLeft());
  p.quadTo(r.center(), r.bottomRight());
  p.lineTo(r.bottomRight().x(), r.bottomRight().y());
  p.lineTo(r.topRight());
  p.closeSubpath();
  QLinearGradient lg(r.topLeft(), r.bottomRight());
  lg.setColorAt(0.0, bTop());
  lg.setColorAt(1.0, bSide());
  g.setPen(Qt::NoPen);
  g.setBrush(lg);
  g.drawPath(p);
  // The round itself, as a line in the accent.
  QPainterPath arc;
  arc.moveTo(r.topLeft());
  arc.quadTo(r.center(), r.bottomRight());
  g.setPen(QPen(QColor(theme::kAccent), lw(s), Qt::SolidLine, Qt::RoundCap));
  g.setBrush(Qt::NoBrush);
  g.drawPath(arc);
}

// A small blue filled square: a sketch endpoint / handle.
void handle(QPainter& g, QPointF at, int s) {
  const double h = s >= 24 ? 3.0 : 2.0;
  g.setPen(Qt::NoPen);
  g.setBrush(bDeep());
  g.drawEllipse(at, h / 2 + 0.3, h / 2 + 0.3);
}

void dot(QPainter& g, QPointF at, double r, QColor c) {
  g.setPen(Qt::NoPen);
  g.setBrush(c);
  g.drawEllipse(at, r, r);
}

// A bold plus, the universal "create" badge.
void plus(QPainter& g, QPointF c, double arm, double w, QColor col) {
  g.setPen(QPen(col, w, Qt::SolidLine, Qt::FlatCap));
  g.drawLine(QPointF(c.x() - arm, c.y()), QPointF(c.x() + arm, c.y()));
  g.drawLine(QPointF(c.x(), c.y() - arm), QPointF(c.x(), c.y() + arm));
}

// A translucent plane standing in space: green for a reference input, orange
// for a construction plane the command outputs.
void planeQuad(QPainter& g, QRectF r, QColor c, int s) {
  QPolygonF p;
  p << QPointF(r.left(), r.top() + r.height() * 0.22)
    << QPointF(r.right(), r.top())
    << QPointF(r.right(), r.bottom() - r.height() * 0.22)
    << QPointF(r.left(), r.bottom());
  QColor fill = c; fill.setAlpha(90);
  g.setPen(QPen(c, thin(s)));
  g.setBrush(fill);
  g.drawPolygon(p);
}

}  // namespace kit

namespace {
using namespace kit;

// ------------------------------------------------------------------------
// The icons. Each case is the drawing described in docs/fusion-spec/chrome.md
// section 2.3, which was written from the shipped PNGs.
// ------------------------------------------------------------------------
void draw(QPainter& g, const QString& n, int s) {
  if (const auto* fn = icons::drawerFor(n)) { (*fn)(g, s); return; }
  const QRectF R(s * 0.06, s * 0.06, s * 0.88, s * 0.88);
  const QPointF C = R.center();
  const double W = R.width(), H = R.height();
  g.setRenderHint(QPainter::Antialiasing, true);

  // ===== CREATE =========================================================
  if (n == "Create Sketch" || n == "Sketch") {
    // Four separated #666 L-corner ticks plus dashed mid-segments -- a
    // rectangle drawn as brackets, never a continuous outline -- with a bold
    // green plus overlapping and BREAKING it at the lower right.
    QRectF b = R.adjusted(W * 0.04, H * 0.14, -W * 0.10, -H * 0.16);
    const double t = std::min(b.width(), b.height()) * 0.30;
    setStroke(g, stroke(), lw(s));
    const QPointF cs[4] = {b.topLeft(), b.topRight(), b.bottomRight(), b.bottomLeft()};
    const double sx[4] = {1, -1, -1, 1}, sy[4] = {1, 1, -1, -1};
    for (int i = 0; i < 4; ++i) {
      g.drawLine(cs[i], QPointF(cs[i].x() + sx[i] * t, cs[i].y()));
      g.drawLine(cs[i], QPointF(cs[i].x(), cs[i].y() + sy[i] * t));
    }
    if (detail(s)) {
      // Broken mid-segments on the top and left edges only; the plus eats the
      // other two.
      const double m = std::min(b.width(), b.height()) * 0.16;
      g.drawLine(QPointF(b.center().x() - m, b.top()), QPointF(b.center().x() + m, b.top()));
      g.drawLine(QPointF(b.left(), b.center().y() - m), QPointF(b.left(), b.center().y() + m));
    }
    const double arm = W * 0.19;
    plus(g, QPointF(b.right() + W * 0.02, b.bottom() + H * 0.01),
         arm, std::max(2.0, s * 0.125), greenHi());
    return;
  }
  if (n == "Box") {
    isoBox(g, R, bTop(), bFront(), bSide(), false);
    return;
  }
  if (n == "Cylinder") {
    cylinder(g, R.adjusted(W * 0.08, 0, -W * 0.08, 0), bTop(), bFront(), bSide(), false);
    return;
  }
  if (n == "Sphere") {
    g.setPen(Qt::NoPen);
    g.setBrush(bFront());
    g.drawEllipse(R);
    // A darker crescent at the lower left, a lighter rim at the upper left.
    QPainterPath cr;
    cr.addEllipse(R);
    QPainterPath cut;
    cut.addEllipse(R.adjusted(-W * 0.18, -H * 0.30, -W * 0.05, -H * 0.02));
    g.setBrush(bDeep());
    g.drawPath(cr.subtracted(cut));
    if (detail(s)) {
      setStroke(g, bTop(), 1.5);
      g.drawArc(R.adjusted(1.2, 1.2, -1.2, -1.2), 100 * 16, 70 * 16);
    }
    return;
  }
  if (n == "Torus") {
    QRectF o = R.adjusted(0, H * 0.18, 0, -H * 0.18);
    g.setPen(Qt::NoPen);
    g.setBrush(bFront());
    g.drawEllipse(o);
    QRectF hole = QRectF(0, 0, o.width() * 0.40, o.height() * 0.42);
    hole.moveCenter(o.center());
    g.setBrush(bSide());
    g.drawEllipse(hole.adjusted(-1.6, -1.6, 1.6, 1.6));
    g.setBrush(Qt::white);
    g.drawEllipse(hole);
    setStroke(g, bTop(), thin(s));
    g.drawArc(o, 30 * 16, 120 * 16);
    return;
  }
  if (n == "Coil") {
    // Stacked blue parallelograms slanting down-left to up-right.
    const int turns = detail(s) ? 5 : 3;
    const double th = H / (turns + 1.2);
    for (int i = 0; i < turns; ++i) {
      const double y = R.top() + i * th * 1.05;
      QPolygonF p;
      p << QPointF(R.left(), y + th * 0.55) << QPointF(R.right(), y)
        << QPointF(R.right(), y + th * 0.52) << QPointF(R.left(), y + th * 1.07);
      g.setPen(Qt::NoPen);
      g.setBrush(i % 2 ? bFront() : bTop());
      g.drawPolygon(p);
      g.setBrush(bSide());
      QPolygonF u;
      u << QPointF(R.left(), y + th * 0.90) << QPointF(R.right(), y + th * 0.36)
        << QPointF(R.right(), y + th * 0.52) << QPointF(R.left(), y + th * 1.07);
      g.drawPolygon(u);
    }
    return;
  }
  if (n == "Pipe") {
    // A swept tube from lower-left to upper-right at ~30 degrees.
    QPainterPath t;
    const double r = H * 0.17;
    t.moveTo(R.left(), R.bottom() - r);
    t.lineTo(R.right() - r * 1.4, R.top() + r * 1.2);
    QPen p(bFront(), r * 2, Qt::SolidLine, Qt::FlatCap);
    g.setPen(p);
    g.drawPath(t);
    setStroke(g, bSide(), std::max(1.2, r * 0.5));
    g.drawLine(QPointF(R.left() + r * 0.5, R.bottom() - r * 0.2),
               QPointF(R.right() - r * 1.0, R.top() + r * 2.0));
    g.setPen(Qt::NoPen);
    g.setBrush(bTop());
    QRectF cap(0, 0, r * 1.1, r * 2);
    cap.moveCenter(QPointF(R.right() - r * 1.4, R.top() + r * 1.2));
    g.drawEllipse(cap);
    return;
  }
  if (n == "Extrude") {
    // A GREY base slab at the bottom = the sketch plane. A BLUE box rising off
    // it. A near-black arrow to the right of the box, separated by a gap.
    isoSlab(g, QRectF(R.left(), R.bottom() - H * 0.28, W * 0.74, H * 0.28),
            gTop(), gFront(), gSide(), true);
    isoBox(g, QRectF(R.left() + W * 0.06, R.top() + H * 0.06, W * 0.58, H * 0.68),
           bTop(), bFront(), bSide(), false);
    arrowV(g, R.right() - W * 0.07, R.bottom() - H * 0.06, R.top() + H * 0.04, s);
    return;
  }
  if (n == "Extrude Thin" || n == "Thicken") {
    isoSlab(g, QRectF(R.left(), R.bottom() - H * 0.26, W * 0.74, H * 0.26),
            gTop(), gFront(), gSide(), true);
    QRectF b(R.left() + W * 0.06, R.top() + H * 0.06, W * 0.58, H * 0.66);
    isoBox(g, b, bTop(), bFront(), bSide(), false);
    // A hollow shell: a second, inset top rhombus in the shadow blue.
    QRectF inner = b.adjusted(b.width() * 0.22, b.height() * 0.10,
                              -b.width() * 0.22, -b.height() * 0.42);
    g.setPen(Qt::NoPen);
    g.setBrush(bDeep());
    QPolygonF r2;
    r2 << QPointF(inner.center().x(), inner.top())
       << QPointF(inner.right(), inner.center().y())
       << QPointF(inner.center().x(), inner.bottom())
       << QPointF(inner.left(), inner.center().y());
    g.drawPolygon(r2);
    arrowV(g, R.right() - W * 0.07, R.bottom() - H * 0.06, R.top() + H * 0.04, s);
    return;
  }
  if (n == "Revolve") {
    // A blue swept annular wall, a #666 profile rectangle at its right end,
    // and a near-black curved arrow above sweeping right to left.
    QPainterPath band;
    const double top = R.top() + H * 0.30, bot = R.bottom() - H * 0.04;
    band.moveTo(R.left() + W * 0.10, bot);
    band.cubicTo(R.left() + W * 0.10, top + H * 0.10,
                 R.right() - W * 0.30, top + H * 0.10,
                 R.right() - W * 0.24, bot - H * 0.06);
    band.lineTo(R.right() - W * 0.06, bot - H * 0.06);
    band.cubicTo(R.right() - W * 0.12, top - H * 0.02,
                 R.left() + W * 0.02, top - H * 0.02,
                 R.left() + W * 0.02, bot);
    g.setPen(Qt::NoPen);
    g.setBrush(bFront());
    g.drawPath(band);
    setStroke(g, bTop(), thin(s));
    g.drawLine(QPointF(R.left() + W * 0.06, bot - H * 0.30),
               QPointF(R.right() - W * 0.16, bot - H * 0.30));
    frame(g, QRectF(R.right() - W * 0.22, bot - H * 0.30, W * 0.18, H * 0.28), s);
    arcArrow(g, QRectF(R.left() + W * 0.14, R.top(), W * 0.66, H * 0.42), 10, 150, s);
    return;
  }
  if (n == "Sweep") {
    // A blue bent solid from upper-left to lower-right with a #666 profile
    // square at the lower left.
    QPainterPath p;
    p.moveTo(R.left() + W * 0.18, R.top() + H * 0.10);
    p.cubicTo(R.center().x(), R.top() + H * 0.10,
              R.center().x(), R.bottom() - H * 0.26,
              R.right() - W * 0.04, R.bottom() - H * 0.30);
    QPen pen(bFront(), std::max(3.0, W * 0.20), Qt::SolidLine, Qt::FlatCap);
    g.setPen(pen);
    g.setBrush(Qt::NoBrush);
    g.drawPath(p);
    pen.setColor(bSide());
    pen.setWidthF(std::max(1.2, W * 0.06));
    g.setPen(pen);
    g.drawPath(p);
    frame(g, QRectF(R.left() + W * 0.02, R.bottom() - H * 0.30, W * 0.24, H * 0.26), s);
    return;
  }
  if (n == "Loft") {
    // A blue frustum flaring from a narrow bottom to a wide top, with a #666
    // unfilled circle at the bottom = the lower profile ring.
    QPolygonF f;
    f << QPointF(R.left() + W * 0.04, R.top() + H * 0.22)
      << QPointF(R.right() - W * 0.04, R.top() + H * 0.22)
      << QPointF(R.right() - W * 0.30, R.bottom() - H * 0.20)
      << QPointF(R.left() + W * 0.30, R.bottom() - H * 0.20);
    g.setPen(Qt::NoPen);
    g.setBrush(bFront());
    g.drawPolygon(f);
    QPolygonF half;
    half << QPointF(R.center().x(), R.top() + H * 0.22)
         << QPointF(R.right() - W * 0.04, R.top() + H * 0.22)
         << QPointF(R.right() - W * 0.30, R.bottom() - H * 0.20)
         << QPointF(R.center().x(), R.bottom() - H * 0.20);
    g.setBrush(bSide());
    g.drawPolygon(half);
    g.setBrush(bTop());
    g.drawEllipse(QRectF(R.left() + W * 0.04, R.top() + H * 0.10,
                         W * 0.92, H * 0.24));
    setStroke(g, stroke(), thin(s));
    g.drawEllipse(QRectF(R.left() + W * 0.26, R.bottom() - H * 0.30,
                         W * 0.48, H * 0.26));
    return;
  }
  if (n == "Rib") {
    // A grey L-corner with a blue right-triangle gusset wedged into it.
    g.setPen(Qt::NoPen);
    g.setBrush(gFront());
    g.drawRect(QRectF(R.left(), R.top(), W * 0.22, H * 0.94));
    g.drawRect(QRectF(R.left(), R.bottom() - H * 0.22, W * 0.94, H * 0.22));
    setStroke(g, stroke(), thin(s));
    g.drawRect(QRectF(R.left(), R.top(), W * 0.22, H * 0.94));
    g.drawRect(QRectF(R.left(), R.bottom() - H * 0.22, W * 0.94, H * 0.22));
    QPolygonF t;
    t << QPointF(R.left() + W * 0.24, R.top() + H * 0.14)
      << QPointF(R.left() + W * 0.24, R.bottom() - H * 0.24)
      << QPointF(R.right() - W * 0.06, R.bottom() - H * 0.24);
    g.setPen(Qt::NoPen);
    g.setBrush(bFront());
    g.drawPolygon(t);
    setStroke(g, bTop(), thin(s));
    g.drawLine(t[0], t[2]);
    return;
  }
  if (n == "Web") {
    // A grey square frame with a blue cross filling the interior.
    g.setPen(Qt::NoPen);
    g.setBrush(gFront());
    g.drawRect(R);
    setStroke(g, stroke(), lw(s) + 0.5);
    g.drawRect(R);
    g.setPen(Qt::NoPen);
    g.setBrush(bFront());
    const double t = W * 0.16;
    g.drawRect(QRectF(C.x() - t / 2, R.top() + H * 0.12, t, H * 0.76));
    g.drawRect(QRectF(R.left() + W * 0.12, C.y() - t / 2, W * 0.76, t));
    return;
  }
  if (n == "Hole") {
    // A LIGHT-GREY iso cube. On its front face a #666 ring, and inside the
    // ring a blue disc with a crescent bite out of the upper right = the bore
    // in shadow.
    isoBox(g, R, gTop(), gFront(), gSide(), true, lw(s) * 0.7);
    QRectF ring(0, 0, W * 0.34, H * 0.34);
    ring.moveCenter(QPointF(C.x() - W * 0.14, C.y() + H * 0.20));
    g.setPen(Qt::NoPen);
    g.setBrush(bFront());
    g.drawEllipse(ring);
    QPainterPath disc; disc.addEllipse(ring);
    QPainterPath bite; bite.addEllipse(ring.adjusted(W * 0.07, -H * 0.05, W * 0.20, -H * 0.06));
    g.setBrush(bSide());
    g.drawPath(disc.subtracted(bite));
    setStroke(g, stroke(), thin(s));
    g.drawEllipse(ring);
    return;
  }
  if (n == "Thread") {
    // A grey cylindrical outline with four blue slanted helical bands across
    // the middle, brighter on the left half of each.
    QRectF c = R.adjusted(W * 0.16, H * 0.04, -W * 0.16, -H * 0.04);
    g.setPen(Qt::NoPen);
    g.setBrush(gSide());
    g.drawRect(QRectF(c.left(), c.top(), c.width(), H * 0.10));
    g.drawRect(QRectF(c.left(), c.bottom() - H * 0.10, c.width(), H * 0.10));
    setStroke(g, stroke(), thin(s));
    g.drawLine(c.topLeft(), c.bottomLeft());
    g.drawLine(c.topRight(), c.bottomRight());
    const int bands = detail(s) ? 4 : 3;
    const double bh = (c.height() - H * 0.24) / bands;
    for (int i = 0; i < bands; ++i) {
      const double y = c.top() + H * 0.12 + i * bh;
      QPolygonF b;
      b << QPointF(c.left(), y + bh * 0.62) << QPointF(c.right(), y)
        << QPointF(c.right(), y + bh * 0.42) << QPointF(c.left(), y + bh * 1.0);
      g.setPen(Qt::NoPen);
      g.setBrush(bFront());
      g.drawPolygon(b);
      g.setBrush(bSide());
      QPolygonF l;
      l << b[0] << QPointF(c.center().x(), (b[0].y() + b[1].y()) / 2)
        << QPointF(c.center().x(), (b[3].y() + b[2].y()) / 2) << b[3];
      g.drawPolygon(l);
    }
    return;
  }
  if (n == "Emboss") {
    QPainterPath surf;
    surf.moveTo(R.left(), R.bottom() - H * 0.10);
    surf.quadTo(C.x(), R.bottom() - H * 0.46, R.right(), R.bottom() - H * 0.10);
    surf.lineTo(R.right(), R.bottom());
    surf.lineTo(R.left(), R.bottom());
    g.setPen(Qt::NoPen);
    g.setBrush(gSide());
    g.drawPath(surf);
    setStroke(g, bFront(), std::max(2.0, W * 0.10));
    g.drawLine(QPointF(R.left() + W * 0.14, R.bottom() - H * 0.30),
               QPointF(R.left() + W * 0.30, R.top() + H * 0.14));
    g.drawLine(QPointF(R.left() + W * 0.30, R.top() + H * 0.14),
               QPointF(C.x(), R.bottom() - H * 0.34));
    g.drawLine(QPointF(C.x(), R.bottom() - H * 0.34),
               QPointF(R.right() - W * 0.26, R.top() + H * 0.14));
    return;
  }
  if (n == "Boss" || n == "Lip" || n == "Groove" || n == "Snap Fit" || n == "Rest") {
    // The plastic family: a grey L-section profile plus the blue feature added
    // into it.
    g.setPen(Qt::NoPen);
    g.setBrush(gFront());
    g.drawRect(QRectF(R.left(), C.y(), W, H * 0.44));
    setStroke(g, stroke(), thin(s));
    g.drawRect(QRectF(R.left(), C.y(), W, H * 0.44));
    g.setPen(Qt::NoPen);
    g.setBrush(bFront());
    g.drawRect(QRectF(C.x() - W * 0.14, R.top() + H * 0.10, W * 0.28, H * 0.44));
    g.setBrush(bTop());
    g.drawRect(QRectF(C.x() - W * 0.14, R.top() + H * 0.10, W * 0.28, H * 0.08));
    return;
  }
  if (n == "Boundary Fill") {
    isoBox(g, R.adjusted(0, H * 0.10, -W * 0.20, 0), gTop(), gFront(), gSide(), true);
    planeQuad(g, QRectF(C.x() - W * 0.10, R.top(), W * 0.50, H * 0.70), bBright(), s);
    return;
  }
  if (n == "Create Form" || n == "Create Base Feature" || n == "Create Mesh" ||
      n == "Create 3D PCB") {
    isoBox(g, R, n == "Create Mesh" ? gold() : (n == "Create Form" ? purple() : gTop()),
           n == "Create Mesh" ? QColor(0xAD, 0x98, 0x56)
                              : (n == "Create Form" ? QColor(0xB1, 0x7C, 0xED) : gFront()),
           n == "Create Form" ? QColor(0x8A, 0x5F, 0xC0) : gSide(),
           n == "Create Base Feature");
    plus(g, QPointF(R.right() - W * 0.10, R.bottom() - H * 0.10), W * 0.13,
         std::max(2.0, s * 0.10), greenHi());
    return;
  }

  // ===== MODIFY =========================================================
  if (n == "Press Pull" || n == "Push/Pull") {
    // A thin light-grey slab at the left edge; a blue iso slab beside it; a
    // short near-black arrow to the right of the blue. "This face is being
    // dragged outward."
    g.setPen(Qt::NoPen);
    g.setBrush(gFront());
    g.drawRect(QRectF(R.left(), R.top() + H * 0.14, W * 0.10, H * 0.72));
    setStroke(g, stroke(), thin(s));
    g.drawRect(QRectF(R.left(), R.top() + H * 0.14, W * 0.10, H * 0.72));
    isoBox(g, QRectF(R.left() + W * 0.14, R.top() + H * 0.06, W * 0.50, H * 0.80),
           bTop(), bFront(), bSide(), false);
    arrowH(g, C.y() + H * 0.08, R.right() - W * 0.26, R.right(), s);
    return;
  }
  if (n == "Fillet") {
    // A grey block whose top-front vertical edge has been replaced by a blue
    // quarter-round: lighter at the top, arcing from the top face to the front.
    isoBox(g, R, gTop(), gFront(), gSide(), true, lw(s) * 0.7);
    filletCrescent(g, QRectF(C.x() - W * 0.12, C.y() - H * 0.18, W * 0.28, H * 0.48), s);
    return;
  }
  if (n == "Chamfer") {
    isoBox(g, R, gTop(), gFront(), gSide(), true, lw(s) * 0.7);
    QPolygonF band;
    band << QPointF(C.x() - W * 0.10, C.y() - H * 0.14)
         << QPointF(C.x() + W * 0.12, C.y() - H * 0.02)
         << QPointF(C.x() + W * 0.12, C.y() + H * 0.28)
         << QPointF(C.x() - W * 0.10, C.y() + H * 0.16);
    g.setPen(Qt::NoPen);
    g.setBrush(bFront());
    g.drawPolygon(band);
    setStroke(g, bTop(), thin(s));
    g.drawLine(band[0], band[1]);
    return;
  }
  if (n == "Shell") {
    // A grey iso cube with the front face removed, wall thickness showing as a
    // #666 frame, a dark blue L-wall inside and a lighter blue floor.
    isoBox(g, R, gTop(), gFront(), gSide(), true, lw(s) * 0.7);
    QRectF op(R.left() + W * 0.10, C.y() - H * 0.04, W * 0.44, H * 0.42);
    g.setPen(Qt::NoPen);
    g.setBrush(Qt::white);
    g.drawRect(op);
    g.setBrush(bSide());
    g.drawRect(QRectF(op.left(), op.top(), op.width() * 0.26, op.height()));
    g.setBrush(bFront());
    g.drawRect(QRectF(op.left(), op.bottom() - op.height() * 0.28,
                      op.width(), op.height() * 0.28));
    g.setBrush(bTop());
    g.drawRect(QRectF(op.left() + op.width() * 0.26, op.top(),
                      op.width() * 0.74, op.height() * 0.20));
    setStroke(g, stroke(), thin(s));
    g.drawRect(op);
    return;
  }
  if (n == "Draft") {
    isoBox(g, R.adjusted(0, 0, -W * 0.16, 0), gTop(), gFront(), gSide(), true, lw(s) * 0.7);
    QPolygonF wedge;
    wedge << QPointF(C.x() - W * 0.22, R.bottom() - H * 0.10)
          << QPointF(C.x() + W * 0.06, R.bottom() - H * 0.10)
          << QPointF(C.x() - W * 0.02, C.y() - H * 0.06)
          << QPointF(C.x() - W * 0.18, C.y() - H * 0.06);
    g.setPen(Qt::NoPen);
    g.setBrush(bFront());
    g.drawPolygon(wedge);
    setStroke(g, glyph(), thin(s));
    g.drawLine(QPointF(R.right() - W * 0.14, R.top() + H * 0.08),
               QPointF(R.right() - W * 0.14, R.top() + H * 0.26));
    g.drawLine(QPointF(R.right() - W * 0.14, R.top() + H * 0.08),
               QPointF(R.right(), R.top() + H * 0.22));
    return;
  }
  if (n == "Scale") {
    // Pure 2D: a small #666 unfilled square at the lower left, a large flat
    // blue square at the upper right, overlapping at the corner.
    g.setPen(Qt::NoPen);
    g.setBrush(bFront());
    g.drawRect(QRectF(C.x() - W * 0.14, R.top() + H * 0.04, W * 0.60, H * 0.60));
    frame(g, QRectF(R.left() + W * 0.04, C.y() - H * 0.02, W * 0.38, H * 0.38), s);
    return;
  }
  if (n == "Combine") {
    // Two blue iso boxes fused into one stepped Z solid. Entirely blue.
    isoBox(g, QRectF(R.left(), R.top(), W * 0.62, H * 0.62), bTop(), bFront(), bSide(), false);
    isoBox(g, QRectF(R.left() + W * 0.34, R.top() + H * 0.36, W * 0.62, H * 0.62),
           bTop(), bFront(), bSide(), false);
    return;
  }
  if (n == "Offset Face") {
    // Concentric #666 frames showing the offset gap, plus a blue L-bracket at
    // the upper right for the new face.
    frame(g, R.adjusted(W * 0.02, H * 0.14, -W * 0.14, -H * 0.02), s);
    frame(g, R.adjusted(W * 0.16, H * 0.28, -W * 0.28, -H * 0.16), s);
    setStroke(g, bFront(), lw(s) + 0.6);
    g.drawLine(QPointF(C.x() + W * 0.06, R.top() + H * 0.06),
               QPointF(R.right() - W * 0.02, R.top() + H * 0.06));
    g.drawLine(QPointF(R.right() - W * 0.02, R.top() + H * 0.06),
               QPointF(R.right() - W * 0.02, C.y() + H * 0.02));
    return;
  }
  if (n == "Split Face") {
    g.setPen(Qt::NoPen);
    g.setBrush(bFront());
    g.drawRect(QRectF(R.left(), R.top() + H * 0.08, W, H * 0.34));
    frame(g, QRectF(R.left(), C.y() + H * 0.10, W, H * 0.34), s);
    setStroke(g, bBright(), std::max(2.0, s * 0.09));
    g.drawLine(QPointF(R.left(), C.y() + H * 0.04), QPointF(R.right(), C.y() + H * 0.04));
    return;
  }
  if (n == "Split Body") {
    isoSlab(g, QRectF(R.left(), R.top() + H * 0.06, W, H * 0.34),
            bTop(), bFront(), bSide(), false);
    isoSlab(g, QRectF(R.left(), C.y() + H * 0.14, W, H * 0.34),
            gTop(), gFront(), gSide(), true);
    setStroke(g, bBright(), std::max(2.0, s * 0.09));
    g.drawLine(QPointF(R.left(), C.y() + H * 0.14), QPointF(R.right(), C.y() - H * 0.02));
    return;
  }
  if (n == "Silhouette Split") {
    g.setPen(Qt::NoPen);
    g.setBrush(gFront());
    g.drawEllipse(R.adjusted(W * 0.06, H * 0.06, -W * 0.06, -H * 0.06));
    g.setBrush(bFront());
    QPainterPath sp; sp.addEllipse(R.adjusted(W * 0.06, H * 0.06, -W * 0.06, -H * 0.06));
    g.setClipPath(sp);
    g.drawRect(QRectF(R.left(), C.y() - H * 0.10, W, H * 0.20));
    g.setClipping(false);
    setStroke(g, stroke(), thin(s));
    g.drawEllipse(R.adjusted(W * 0.06, H * 0.06, -W * 0.06, -H * 0.06));
    return;
  }
  if (n == "Replace Face") {
    isoBox(g, R.adjusted(0, H * 0.18, 0, 0), gTop(), gFront(), gSide(), true, lw(s) * 0.7);
    arrowV(g, C.x(), C.y() + H * 0.30, C.y() - H * 0.04, s);
    setStroke(g, orange(), lw(s));
    g.drawArc(QRectF(R.left() + W * 0.06, R.top(), W * 0.88, H * 0.34), 20 * 16, 140 * 16);
    return;
  }
  if (n == "Move/Copy" || n == "Move") {
    // A solid near-black four-way arrow cross. No colour, no 3D.
    const double a = W * 0.46, t = W * 0.11, hd = W * 0.16;
    g.setPen(Qt::NoPen);
    g.setBrush(glyph());
    g.drawRect(QRectF(C.x() - t / 2, C.y() - a + hd, t, 2 * (a - hd)));
    g.drawRect(QRectF(C.x() - a + hd, C.y() - t / 2, 2 * (a - hd), t));
    const double dx[4] = {0, 0, -1, 1}, dy[4] = {-1, 1, 0, 0};
    for (int i = 0; i < 4; ++i) {
      QPolygonF h;
      h << QPointF(C.x() + dx[i] * a, C.y() + dy[i] * a)
        << QPointF(C.x() + dx[i] * (a - hd) - dy[i] * hd * 0.8,
                   C.y() + dy[i] * (a - hd) - dx[i] * hd * 0.8)
        << QPointF(C.x() + dx[i] * (a - hd) + dy[i] * hd * 0.8,
                   C.y() + dy[i] * (a - hd) + dx[i] * hd * 0.8);
      g.drawPolygon(h);
    }
    return;
  }
  if (n == "Align") {
    setStroke(g, stroke(), std::max(2.0, s * 0.08));
    g.drawLine(QPointF(R.left() + W * 0.06, R.top()), QPointF(R.left() + W * 0.06, R.bottom()));
    frame(g, QRectF(R.left() + W * 0.12, R.top() + H * 0.10, W * 0.62, H * 0.32), s);
    g.setPen(Qt::NoPen);
    g.setBrush(bFront());
    g.drawRect(QRectF(R.left() + W * 0.12, C.y() + H * 0.12, W * 0.48, H * 0.32));
    return;
  }
  if (n == "Mirror") {
    // A #666-stroked right triangle, a blue-filled mirrored one, and a vertical
    // #666 mirror line between them running the full height.
    QPolygonF l, r;
    l << QPointF(R.left() + W * 0.04, R.bottom() - H * 0.08)
      << QPointF(C.x() - W * 0.06, R.bottom() - H * 0.08)
      << QPointF(C.x() - W * 0.06, R.top() + H * 0.08);
    r << QPointF(R.right() - W * 0.04, R.bottom() - H * 0.08)
      << QPointF(C.x() + W * 0.06, R.bottom() - H * 0.08)
      << QPointF(C.x() + W * 0.06, R.top() + H * 0.08);
    setStroke(g, stroke(), thin(s));
    g.drawPolygon(l);
    g.setPen(Qt::NoPen);
    g.setBrush(bFront());
    g.drawPolygon(r);
    setStroke(g, stroke(), thin(s));
    g.drawLine(QPointF(C.x(), R.top()), QPointF(C.x(), R.bottom()));
    return;
  }
  if (n == "Rectangular Pattern" || n == "Rectangular") {
    // Four squares at the corners of a rectangle joined by dashed connectors.
    // The upper-left is the #666 unfilled SEED; the other three are blue.
    const double q = W * 0.28;
    const QRectF cells[4] = {
      QRectF(R.left(), R.top(), q, q),
      QRectF(R.right() - q, R.top(), q, q),
      QRectF(R.left(), R.bottom() - q, q, q),
      QRectF(R.right() - q, R.bottom() - q, q, q)};
    QPen dp(stroke(), thin(s), Qt::CustomDashLine);
    dp.setDashPattern({2.0, 1.8});
    g.setPen(dp);
    g.drawLine(cells[0].center(), cells[1].center());
    g.drawLine(cells[0].center(), cells[2].center());
    g.drawLine(cells[1].center(), cells[3].center());
    g.drawLine(cells[2].center(), cells[3].center());
    for (int i = 1; i < 4; ++i) {
      g.setPen(Qt::NoPen);
      g.setBrush(bFront());
      g.drawRect(cells[i]);
      if (detail(s)) {
        g.setBrush(bTop());
        g.drawRect(cells[i].adjusted(q * 0.28, q * 0.28, -q * 0.28, -q * 0.28));
      }
    }
    setStroke(g, stroke(), thin(s));
    g.drawRect(cells[0]);
    return;
  }
  if (n == "Circular Pattern" || n == "Circular") {
    // Six blue dots on an implied circle, the upper-left one grey = the seed.
    const double rad = W * 0.36, dr = W * 0.11;
    for (int i = 0; i < 6; ++i) {
      const double a = M_PI * (0.75 + i / 3.0);
      const QPointF p(C.x() + rad * std::cos(a), C.y() - rad * std::sin(a));
      if (i == 0) {
        g.setPen(Qt::NoPen);
        g.setBrush(QColor(0xCC, 0xCC, 0xCC));
        g.drawEllipse(p, dr, dr);
        setStroke(g, stroke(), thin(s));
        g.drawEllipse(p, dr, dr);
      } else {
        dot(g, p, dr, bFront());
      }
    }
    return;
  }
  if (n == "Pattern on Path") {
    QPainterPath sc;
    sc.moveTo(R.left(), R.bottom() - H * 0.10);
    sc.cubicTo(C.x() - W * 0.10, R.bottom() - H * 0.10,
               C.x() + W * 0.10, R.top() + H * 0.10,
               R.right(), R.top() + H * 0.10);
    setStroke(g, stroke(), lw(s));
    g.drawPath(sc);
    for (int i = 0; i < 4; ++i) {
      const QPointF p = sc.pointAtPercent(i / 3.0);
      if (i == 0) { dot(g, p, W * 0.10, QColor(0xCC, 0xCC, 0xCC));
                    setStroke(g, stroke(), thin(s)); g.drawEllipse(p, W * 0.10, W * 0.10); }
      else        { dot(g, p, W * 0.10, bFront()); }
    }
    return;
  }
  if (n == "Geometric Pattern") {
    isoBox(g, QRectF(R.left(), C.y() - H * 0.10, W * 0.44, H * 0.44),
           gTop(), gFront(), gSide(), true);
    isoBox(g, QRectF(C.x() + W * 0.04, R.top(), W * 0.44, H * 0.44),
           bTop(), bFront(), bSide(), false);
    return;
  }
  if (n == "Delete" || n == "Remove" || n == "Remove Faces" || n == "Remove Features") {
    setStroke(g, red(), std::max(2.2, s * 0.10));
    g.drawLine(R.adjusted(W * 0.14, H * 0.14, -W * 0.14, -H * 0.14).topLeft(),
               R.adjusted(W * 0.14, H * 0.14, -W * 0.14, -H * 0.14).bottomRight());
    g.drawLine(R.adjusted(W * 0.14, H * 0.14, -W * 0.14, -H * 0.14).topRight(),
               R.adjusted(W * 0.14, H * 0.14, -W * 0.14, -H * 0.14).bottomLeft());
    return;
  }
  if (n == "Physical Material" || n == "Appearance" || n == "Manage Materials") {
    isoBox(g, R.adjusted(0, H * 0.14, -W * 0.22, 0), gTop(), gFront(), gSide(), true);
    for (int i = 0; i < 3; ++i) {
      static const QColor sw[3] = {QColor(0x67, 0xB1, 0xE6), QColor(0xE8, 0x87, 0x3C),
                                   QColor(0x5A, 0xC7, 0x7E)};
      g.setPen(Qt::NoPen);
      g.setBrush(sw[i]);
      g.drawRect(QRectF(R.right() - W * 0.20, R.top() + i * H * 0.20, W * 0.20, H * 0.16));
    }
    return;
  }
  if (n == "Change Parameters" || n == "Parameters") {
    setStroke(g, glyph(), lw(s));
    for (int i = 0; i < 3; ++i) {
      const double y = R.top() + H * (0.18 + i * 0.30);
      g.drawLine(QPointF(R.left(), y), QPointF(R.right(), y));
      g.setPen(Qt::NoPen);
      g.setBrush(i == 1 ? bFront() : glyph());
      g.drawRect(QRectF(R.left() + W * (0.20 + i * 0.26) - W * 0.06, y - H * 0.09,
                        W * 0.12, H * 0.18));
      setStroke(g, glyph(), lw(s));
    }
    return;
  }

  // ===== CONSTRUCT: green = reference input, orange = what is created =====
  if (n == "Offset Plane") {
    isoBox(g, QRectF(R.left(), C.y() - H * 0.04, W * 0.42, H * 0.50),
           gTop(), gFront(), gSide(), true);
    planeQuad(g, QRectF(R.left() + W * 0.06, R.top() + H * 0.06, W * 0.34, H * 0.62), green(), s);
    planeQuad(g, QRectF(C.x() + W * 0.14, R.top() + H * 0.02, W * 0.34, H * 0.62), orange(), s);
    return;
  }
  if (n == "Midplane") {
    planeQuad(g, QRectF(R.left(), R.top() + H * 0.08, W * 0.28, H * 0.66), green(), s);
    planeQuad(g, QRectF(C.x() - W * 0.14, R.top() + H * 0.04, W * 0.28, H * 0.66), orange(), s);
    planeQuad(g, QRectF(R.right() - W * 0.28, R.top(), W * 0.28, H * 0.66), green(), s);
    return;
  }
  if (n.startsWith("Plane ") || n == "Tangent Plane") {
    isoBox(g, QRectF(R.left(), C.y(), W * 0.40, H * 0.44), gTop(), gFront(), gSide(), true);
    planeQuad(g, QRectF(C.x() - W * 0.06, R.top() + H * 0.04, W * 0.44, H * 0.66), orange(), s);
    dot(g, QPointF(R.left() + W * 0.14, C.y() + H * 0.02), W * 0.07, green());
    return;
  }
  if (n.startsWith("Axis ")) {
    // A green reference body with an orange dotted-bead axis through it.
    setStroke(g, green(), lw(s) + 0.5);
    g.drawArc(QRectF(R.left() + W * 0.14, R.top() + H * 0.18, W * 0.50, H * 0.60),
              300 * 16, 300 * 16);
    QPen bead(orange(), lw(s) + 0.8, Qt::CustomDashLine, Qt::RoundCap);
    bead.setDashPattern({0.6, 2.0});
    g.setPen(bead);
    g.drawLine(QPointF(R.left() + W * 0.04, R.bottom() - H * 0.06),
               QPointF(R.right() - W * 0.04, R.top() + H * 0.06));
    return;
  }
  if (n.startsWith("Point ")) {
    // The universal construction-point glyph: an orange four-pointed star with
    // a white square hole at its centre.
    QPolygonF star;
    const double a = W * 0.44, b = W * 0.10;
    star << QPointF(C.x(), C.y() - a) << QPointF(C.x() + b, C.y() - b)
         << QPointF(C.x() + a, C.y())  << QPointF(C.x() + b, C.y() + b)
         << QPointF(C.x(), C.y() + a) << QPointF(C.x() - b, C.y() + b)
         << QPointF(C.x() - a, C.y())  << QPointF(C.x() - b, C.y() - b);
    g.setPen(Qt::NoPen);
    g.setBrush(orange());
    g.drawPolygon(star);
    if (detail(s)) {
      g.setBrush(Qt::white);
      g.drawRect(QRectF(C.x() - W * 0.05, C.y() - W * 0.05, W * 0.10, W * 0.10));
    }
    return;
  }

  // ===== INSPECT ========================================================
  if (n == "Measure") {
    // A near-black dimension line across the top, an amber ruler beneath.
    setStroke(g, glyph(), lw(s));
    const double y = R.top() + H * 0.14;
    g.drawLine(QPointF(R.left() + W * 0.06, y), QPointF(R.right() - W * 0.06, y));
    g.drawLine(QPointF(R.left() + W * 0.06, y - H * 0.08),
               QPointF(R.left() + W * 0.06, y + H * 0.08));
    g.drawLine(QPointF(R.right() - W * 0.06, y - H * 0.08),
               QPointF(R.right() - W * 0.06, y + H * 0.08));
    QRectF ruler(R.left() + W * 0.02, C.y() + H * 0.06, W * 0.96, H * 0.30);
    g.setPen(Qt::NoPen);
    g.setBrush(amber());
    g.drawRect(ruler);
    g.setBrush(QColor(0xD8, 0x8E, 0x00));
    g.drawRect(QRectF(ruler.left(), ruler.bottom() - ruler.height() * 0.22,
                      ruler.width(), ruler.height() * 0.22));
    if (detail(s)) {
      setStroke(g, glyph(), 1.0);
      for (int i = 1; i < 5; ++i) {
        const double x = ruler.left() + ruler.width() * i / 5.0;
        g.drawLine(QPointF(x, ruler.top()),
                   QPointF(x, ruler.top() + ruler.height() * (i % 2 ? 0.40 : 0.62)));
      }
    }
    return;
  }
  if (n == "Section Analysis") {
    setStroke(g, bBright(), std::max(2.0, s * 0.08));
    g.drawLine(QPointF(R.left() + W * 0.10, R.top()), QPointF(R.left() + W * 0.02, R.top()));
    g.drawLine(QPointF(R.left() + W * 0.02, R.top()), QPointF(R.left() + W * 0.02, R.bottom()));
    g.drawLine(QPointF(R.left() + W * 0.02, R.bottom()), QPointF(R.left() + W * 0.10, R.bottom()));
    g.setPen(Qt::NoPen);
    g.setBrush(QColor(0xBF, 0xDF, 0xF5));
    g.drawRect(QRectF(R.left() + W * 0.14, R.top() + H * 0.10, W * 0.36, H * 0.32));
    g.drawRect(QRectF(R.left() + W * 0.14, C.y() + H * 0.10, W * 0.36, H * 0.32));
    setStroke(g, stroke(), std::max(2.0, s * 0.08));
    g.drawLine(QPointF(R.right() - W * 0.10, R.top()), QPointF(R.right() - W * 0.02, R.top()));
    g.drawLine(QPointF(R.right() - W * 0.02, R.top()), QPointF(R.right() - W * 0.02, R.bottom()));
    g.drawLine(QPointF(R.right() - W * 0.02, R.bottom()), QPointF(R.right() - W * 0.10, R.bottom()));
    return;
  }
  if (n == "Interference") {
    QRectF a = QRectF(R.left(), R.top() + H * 0.12, W * 0.62, H * 0.62);
    QRectF b = QRectF(R.right() - W * 0.62, C.y() - H * 0.12, W * 0.62, H * 0.62);
    g.setPen(Qt::NoPen);
    g.setBrush(QColor(0xC8, 0x5A, 0x5A));
    g.drawRect(a.intersected(b));
    frame(g, a, s);
    frame(g, b, s);
    return;
  }
  if (n == "Center of Mass") {
    isoBox(g, R.adjusted(0, H * 0.10, 0, 0), gTop(), gFront(), gSide(), true);
    // The classic quartered target.
    QRectF t(0, 0, W * 0.34, W * 0.34);
    t.moveCenter(QPointF(C.x(), C.y() + H * 0.08));
    g.setPen(Qt::NoPen);
    g.setBrush(glyph());
    QPainterPath q;
    q.moveTo(t.center()); q.arcTo(t, 0, 90);   q.closeSubpath();
    q.moveTo(t.center()); q.arcTo(t, 180, 90); q.closeSubpath();
    g.drawPath(q);
    setStroke(g, glyph(), thin(s));
    g.drawEllipse(t);
    return;
  }
  if (n == "Curvature Comb" || n == "Zebra Analysis" || n == "Draft Analysis" ||
      n == "Curvature Map" || n == "Accessibility Analysis") {
    QPainterPath c;
    c.moveTo(R.left(), R.bottom() - H * 0.20);
    c.quadTo(C.x(), R.bottom() - H * 0.90, R.right(), R.bottom() - H * 0.24);
    setStroke(g, stroke(), lw(s));
    g.drawPath(c);
    setStroke(g, n == "Zebra Analysis" ? glyph() : bFront(), thin(s));
    for (int i = 0; i <= 8; ++i) {
      const QPointF p = c.pointAtPercent(i / 8.0);
      const double len = H * (0.10 + 0.22 * std::sin(M_PI * i / 8.0));
      g.drawLine(p, QPointF(p.x(), p.y() - len));
    }
    return;
  }

  // ===== INSERT =========================================================
  if (n == "Insert Component") {
    isoBox(g, R.adjusted(W * 0.26, H * 0.06, 0, -H * 0.06), gTop(), gFront(), gSide(), true);
    arrowH(g, C.y(), R.left(), R.left() + W * 0.30, s, bBright());
    if (detail(s)) {
      setStroke(g, stroke(), thin(s));
      g.drawEllipse(QRectF(R.left() + W * 0.02, R.bottom() - H * 0.24, W * 0.16, H * 0.16));
      g.drawEllipse(QRectF(R.left() + W * 0.14, R.bottom() - H * 0.24, W * 0.16, H * 0.16));
    }
    return;
  }
  if (n == "New Component") {
    const double q = W * 0.40;
    for (int i = 0; i < 4; ++i) {
      const QRectF c(R.left() + (i % 2) * q * 1.08, R.top() + (i / 2) * q * 1.08, q, q);
      isoBox(g, c, i == 0 ? bTop() : gTop(), i == 0 ? bFront() : gFront(),
             i == 0 ? bSide() : gSide(), i != 0);
    }
    plus(g, QPointF(R.right() - W * 0.06, R.top() + H * 0.08), W * 0.13,
         std::max(2.0, s * 0.10), greenHi());
    return;
  }
  if (n == "Insert Derive") {
    isoBox(g, R.adjusted(W * 0.24, H * 0.08, 0, -H * 0.08), Qt::white,
           QColor(0xF0, 0xF0, 0xF0), QColor(0xE0, 0xE0, 0xE0), true, lw(s));
    arrowH(g, C.y() + H * 0.06, R.left(), R.left() + W * 0.34, s);
    return;
  }
  if (n == "Insert Canvas" || n == "Insert SVG" || n == "Insert DXF") {
    g.setPen(Qt::NoPen);
    g.setBrush(bFront());
    g.drawRoundedRect(R, W * 0.08, W * 0.08);
    g.setBrush(QColor(0xFF, 0xD5, 0x4A));
    g.drawEllipse(QRectF(R.right() - W * 0.34, R.top() + H * 0.10, W * 0.20, W * 0.20));
    QPolygonF mtn;
    mtn << QPointF(R.left() + W * 0.06, R.bottom() - H * 0.10)
        << QPointF(R.left() + W * 0.34, C.y() + H * 0.02)
        << QPointF(C.x() + W * 0.10, R.bottom() - H * 0.10);
    g.setBrush(Qt::white);
    g.drawPolygon(mtn);
    return;
  }
  if (n == "Insert Mesh") {
    // A gold faceted polyhedron with visible triangulation.
    QPolygonF p;
    for (int i = 0; i < 6; ++i) {
      const double a = M_PI * (0.5 + i / 3.0);
      p << QPointF(C.x() + W * 0.34 * std::cos(a) + W * 0.10,
                   C.y() - H * 0.40 * std::sin(a));
    }
    g.setPen(Qt::NoPen);
    g.setBrush(gold());
    g.drawPolygon(p);
    setStroke(g, QColor(0xAD, 0x98, 0x56), thin(s));
    for (int i = 0; i < 6; ++i) g.drawLine(p[i], p[(i + 2) % 6]);
    arrowH(g, C.y(), R.left() - W * 0.02, R.left() + W * 0.20, s, bBright());
    return;
  }
  if (n.startsWith("Insert ")) {
    isoBox(g, R.adjusted(W * 0.24, H * 0.08, 0, -H * 0.08), gTop(), gFront(), gSide(), true);
    arrowH(g, C.y(), R.left(), R.left() + W * 0.30, s, bBright());
    return;
  }

  // ===== SELECT: green dashed marquee + a cursor ========================
  if (n == "Window Selection" || n == "Freeform Selection" || n == "Paint Selection" ||
      n == "Select") {
    if (n == "Window Selection" || n == "Select") {
      dashFrame(g, R.adjusted(0, H * 0.06, -W * 0.18, -H * 0.18), s, green());
    } else if (n == "Freeform Selection") {
      QPen dp(green(), lw(s), Qt::CustomDashLine);
      dp.setDashPattern({2.0, 1.6});
      g.setPen(dp);
      g.setBrush(Qt::NoBrush);
      QPainterPath lasso;
      lasso.addEllipse(R.adjusted(0, H * 0.04, -W * 0.20, -H * 0.24));
      g.drawPath(lasso);
    } else {
      setStroke(g, green(), std::max(3.0, s * 0.14));
      g.drawLine(QPointF(R.left() + W * 0.06, C.y() - H * 0.10),
                 QPointF(C.x() + W * 0.06, R.top() + H * 0.10));
      setStroke(g, tan_(), std::max(3.0, s * 0.14));
      g.drawLine(QPointF(R.left() + W * 0.06, C.y() + H * 0.12),
                 QPointF(C.x() + W * 0.06, C.y() - H * 0.06));
    }
    // The white-with-black-outline arrow cursor, at the lower right.
    QPolygonF cur;
    const QPointF o(C.x() + W * 0.10, C.y() + H * 0.02);
    cur << o << QPointF(o.x(), o.y() + H * 0.40)
        << QPointF(o.x() + W * 0.11, o.y() + H * 0.29)
        << QPointF(o.x() + W * 0.19, o.y() + H * 0.44)
        << QPointF(o.x() + W * 0.26, o.y() + H * 0.40)
        << QPointF(o.x() + W * 0.18, o.y() + H * 0.25)
        << QPointF(o.x() + W * 0.31, o.y() + H * 0.23);
    g.setPen(QPen(glyph(), thin(s)));
    g.setBrush(Qt::white);
    g.drawPolygon(cur);
    return;
  }
  if (n.endsWith(" Priority")) {
    const QString what = n.left(n.size() - 9);
    if (what == "Component") {
      isoBox(g, QRectF(R.left(), C.y() - H * 0.10, W * 0.48, H * 0.52),
             green().lighter(130), green(), green().darker(120), false);
      isoBox(g, QRectF(C.x() + W * 0.02, R.top() + H * 0.04, W * 0.48, H * 0.52),
             gTop(), gFront(), gSide(), true);
    } else if (what == "Body") {
      isoBox(g, R, green().lighter(130), green(), green().darker(120), false);
    } else if (what == "Face") {
      isoBox(g, R, gTop(), green(), gSide(), true);
    } else {  // Edge, Sketch
      isoBox(g, R, gTop(), gFront(), gSide(), false);
      setStroke(g, green(), std::max(2.0, s * 0.08));
      const double x0 = R.left(), x1 = R.right(), xm = C.x();
      const double y = R.top(), h = H;
      QPolygonF sil;
      sil << QPointF(xm, y) << QPointF(x1, y + h * 0.20)
          << QPointF(x1, y + h * 0.80) << QPointF(xm, y + h)
          << QPointF(x0, y + h * 0.80) << QPointF(x0, y + h * 0.20);
      g.drawPolygon(sil);
    }
    return;
  }
  if (n == "Selection Filters" || n == "Select All" || n == "Invert Selection" ||
      n == "Isolate" || n.startsWith("Select by") || n == "Adjacent Faces" ||
      n == "Seed and Boundary" || n == "Similar Occurrences" ||
      n == "Show All Components") {
    QPolygonF cur;
    const QPointF o(R.left() + W * 0.10, R.top() + H * 0.06);
    cur << o << QPointF(o.x(), o.y() + H * 0.50)
        << QPointF(o.x() + W * 0.14, o.y() + H * 0.36)
        << QPointF(o.x() + W * 0.24, o.y() + H * 0.54)
        << QPointF(o.x() + W * 0.33, o.y() + H * 0.50)
        << QPointF(o.x() + W * 0.23, o.y() + H * 0.31)
        << QPointF(o.x() + W * 0.39, o.y() + H * 0.29);
    g.setPen(QPen(stroke(), thin(s)));
    g.setBrush(Qt::white);
    g.drawPolygon(cur);
    QPolygonF fun;
    fun << QPointF(C.x() + W * 0.02, C.y() + H * 0.06)
        << QPointF(R.right(), C.y() + H * 0.06)
        << QPointF(C.x() + W * 0.30, C.y() + H * 0.28)
        << QPointF(C.x() + W * 0.30, R.bottom())
        << QPointF(C.x() + W * 0.20, R.bottom() - H * 0.08)
        << QPointF(C.x() + W * 0.20, C.y() + H * 0.28);
    g.setPen(Qt::NoPen);
    g.setBrush(green());
    g.drawPolygon(fun);
    return;
  }

  // ===== ASSEMBLE =======================================================
  if (n == "Assembly Constraint") {
    frame(g, QRectF(R.left(), C.y() + H * 0.02, W * 0.40, H * 0.42), s);
    g.setPen(Qt::NoPen);
    g.setBrush(bFront());
    g.drawRect(QRectF(R.right() - W * 0.40, R.top() + H * 0.06, W * 0.40, H * 0.42));
    setStroke(g, red(), std::max(2.0, s * 0.08));
    g.drawLine(QPointF(C.x(), R.top()), QPointF(C.x(), R.bottom()));
    return;
  }
  if (n.startsWith("Joint") || n == "As-Built Joint" || n == "Rigid Group") {
    cylinder(g, QRectF(R.left() + W * 0.04, R.top() + H * 0.18, W * 0.40, H * 0.64),
             gTop(), gFront(), gSide(), true);
    cylinder(g, QRectF(C.x() + W * 0.06, R.top() + H * 0.18, W * 0.40, H * 0.64),
             gTop(), gFront(), gSide(), true);
    setStroke(g, bSide(), std::max(2.4, s * 0.10));
    g.drawLine(QPointF(R.left(), C.y()), QPointF(R.right(), C.y()));
    return;
  }

  // ===== SKETCH: #666 geometry with blue square handles =================
  if (n == "Line") {
    setStroke(g, stroke(), lw(s));
    const QPointF a(R.left() + W * 0.10, R.bottom() - H * 0.14);
    const QPointF b(R.right() - W * 0.10, R.top() + H * 0.14);
    g.drawLine(a, b);
    handle(g, a, s);
    handle(g, b, s);
    return;
  }
  if (n == "Polyline") {
    setStroke(g, stroke(), lw(s));
    const QPointF a(R.left() + W * 0.06, R.bottom() - H * 0.12),
                  b(C.x() - W * 0.06, R.top() + H * 0.22),
                  c(R.right() - W * 0.06, R.top() + H * 0.06);
    g.drawLine(a, b); g.drawLine(b, c);
    handle(g, a, s); handle(g, b, s); handle(g, c, s);
    return;
  }
  if (n.startsWith("Rectangle") || n == "2-Point Rectangle" ||
      n == "3-Point Rectangle" || n == "Center Rectangle") {
    QRectF b = R.adjusted(W * 0.08, H * 0.18, -W * 0.08, -H * 0.18);
    setStroke(g, stroke(), lw(s));
    g.drawRect(b);
    if (n == "Center Rectangle") {
      handle(g, b.center(), s);
      handle(g, b.bottomRight(), s);
    } else if (n == "3-Point Rectangle") {
      handle(g, b.topLeft(), s); handle(g, b.topRight(), s); handle(g, b.bottomRight(), s);
    } else {
      handle(g, b.topLeft(), s);
      handle(g, b.bottomRight(), s);
    }
    return;
  }
  if (n.contains("Circle") && !n.contains("Pattern")) {
    QRectF b = R.adjusted(W * 0.06, H * 0.06, -W * 0.06, -H * 0.06);
    setStroke(g, stroke(), lw(s));
    g.drawEllipse(b);
    if (n.startsWith("Center")) {
      setStroke(g, bSide(), thin(s));
      g.drawLine(b.center(), QPointF(b.right(), b.center().y()));
      handle(g, b.center(), s);
      handle(g, QPointF(b.right(), b.center().y()), s);
    } else if (n.startsWith("2-Point")) {
      handle(g, QPointF(b.left(), b.center().y()), s);
      handle(g, QPointF(b.right(), b.center().y()), s);
    } else {
      handle(g, QPointF(b.center().x(), b.top()), s);
      handle(g, QPointF(b.right(), b.center().y()), s);
      handle(g, QPointF(b.left(), b.center().y()), s);
    }
    return;
  }
  if (n == "Ellipse") {
    setStroke(g, stroke(), lw(s));
    QRectF b = R.adjusted(0, H * 0.20, 0, -H * 0.20);
    g.drawEllipse(b);
    handle(g, b.center(), s);
    handle(g, QPointF(b.right(), b.center().y()), s);
    handle(g, QPointF(b.center().x(), b.top()), s);
    return;
  }
  if (n.contains("Arc")) {
    QRectF b = R.adjusted(W * 0.04, H * 0.10, -W * 0.04, -H * 0.10);
    setStroke(g, stroke(), lw(s));
    g.drawArc(b, 10 * 16, 160 * 16);
    const double a0 = 10 * M_PI / 180, a1 = 170 * M_PI / 180;
    const QPointF p0(b.center().x() + b.width() / 2 * std::cos(a0),
                     b.center().y() - b.height() / 2 * std::sin(a0));
    const QPointF p1(b.center().x() + b.width() / 2 * std::cos(a1),
                     b.center().y() - b.height() / 2 * std::sin(a1));
    handle(g, p0, s);
    handle(g, p1, s);
    if (n.startsWith("3-Point")) handle(g, QPointF(b.center().x(), b.top()), s);
    else                         handle(g, b.center(), s);
    return;
  }
  if (n.startsWith("Polygon")) {
    const int k = 6;
    QPolygonF p;
    for (int i = 0; i < k; ++i) {
      const double a = M_PI * (0.5 + 2.0 * i / k);
      p << QPointF(C.x() + W * 0.42 * std::cos(a), C.y() - H * 0.42 * std::sin(a));
    }
    setStroke(g, stroke(), lw(s));
    g.drawPolygon(p);
    if (n.contains("Inscribed")) { g.drawEllipse(QRectF(C.x()-W*0.36, C.y()-H*0.36, W*0.72, H*0.72)); }
    if (n.contains("Circumscribed")) { g.drawEllipse(QRectF(C.x()-W*0.42, C.y()-H*0.42, W*0.84, H*0.84)); }
    handle(g, C, s);
    handle(g, p[0], s);
    return;
  }
  if (n.startsWith("Slot")) {
    QRectF b = R.adjusted(W * 0.02, H * 0.28, -W * 0.02, -H * 0.28);
    setStroke(g, stroke(), lw(s));
    QPainterPath p;
    p.addRoundedRect(b, b.height() / 2, b.height() / 2);
    g.drawPath(p);
    handle(g, QPointF(b.left() + b.height() / 2, b.center().y()), s);
    handle(g, QPointF(b.right() - b.height() / 2, b.center().y()), s);
    return;
  }
  if (n.contains("Spline") || n == "Conic Curve" || n == "Blend Curve") {
    QPainterPath c;
    c.moveTo(R.left() + W * 0.04, R.bottom() - H * 0.12);
    c.cubicTo(C.x() - W * 0.20, R.top() - H * 0.02,
              C.x() + W * 0.24, R.bottom() + H * 0.04,
              R.right() - W * 0.04, R.top() + H * 0.14);
    setStroke(g, stroke(), lw(s));
    g.drawPath(c);
    for (double t : {0.0, 0.34, 0.68, 1.0}) handle(g, c.pointAtPercent(t), s);
    return;
  }
  if (n == "Point") {
    setStroke(g, stroke(), thin(s));
    g.drawLine(QPointF(C.x() - W * 0.30, C.y()), QPointF(C.x() + W * 0.30, C.y()));
    g.drawLine(QPointF(C.x(), C.y() - H * 0.30), QPointF(C.x(), C.y() + H * 0.30));
    handle(g, C, s);
    return;
  }
  if (n == "Text" || n == "Text on Path") {
    QFont f = g.font();
    f.setPixelSize(int(H * 0.86));
    f.setWeight(QFont::DemiBold);
    g.setFont(f);
    g.setPen(stroke());
    g.drawText(R, Qt::AlignCenter, "A");
    setStroke(g, bSide(), thin(s));
    g.drawLine(QPointF(R.left(), R.bottom()), QPointF(R.right(), R.bottom()));
    return;
  }
  if (n == "Trim") {
    // Black scissors cutting a blue dashed segment.
    QPen dp(bSide(), lw(s), Qt::CustomDashLine);
    dp.setDashPattern({2.0, 1.6});
    g.setPen(dp);
    g.drawLine(QPointF(R.left(), C.y() + H * 0.24), QPointF(R.right(), C.y() - H * 0.22));
    setStroke(g, glyph(), lw(s));
    g.drawLine(QPointF(R.left() + W * 0.10, R.top() + H * 0.06),
               QPointF(C.x() + W * 0.14, C.y() + H * 0.14));
    g.drawLine(QPointF(R.left() + W * 0.10, C.y() + H * 0.10),
               QPointF(C.x() + W * 0.14, R.top() + H * 0.10));
    g.setBrush(Qt::NoBrush);
    g.drawEllipse(QRectF(C.x() + W * 0.14, C.y() + H * 0.10, W * 0.18, W * 0.18));
    g.drawEllipse(QRectF(C.x() + W * 0.14, R.top() + H * 0.02, W * 0.18, W * 0.18));
    return;
  }
  if (n == "Extend") {
    setStroke(g, stroke(), lw(s));
    g.drawLine(QPointF(R.left(), C.y()), QPointF(C.x(), C.y()));
    QPen dp(bSide(), lw(s), Qt::CustomDashLine);
    dp.setDashPattern({2.0, 1.6});
    g.setPen(dp);
    g.drawLine(QPointF(C.x(), C.y()), QPointF(R.right() - W * 0.10, C.y()));
    arrowH(g, C.y(), R.right() - W * 0.22, R.right(), s, bSide());
    setStroke(g, stroke(), lw(s));
    g.drawLine(QPointF(R.right(), R.top()), QPointF(R.right(), R.bottom()));
    return;
  }
  if (n == "Break") {
    setStroke(g, stroke(), lw(s));
    g.drawLine(QPointF(R.left(), C.y()), QPointF(C.x() - W * 0.10, C.y()));
    g.drawLine(QPointF(C.x() + W * 0.10, C.y()), QPointF(R.right(), C.y()));
    handle(g, QPointF(C.x() - W * 0.10, C.y()), s);
    handle(g, QPointF(C.x() + W * 0.10, C.y()), s);
    return;
  }
  if (n == "Offset" || n == "Sketch Offset") {
    QPainterPath a;
    a.moveTo(R.left() + W * 0.06, R.bottom() - H * 0.10);
    a.quadTo(C.x(), R.top() + H * 0.30, R.right() - W * 0.06, R.bottom() - H * 0.10);
    setStroke(g, stroke(), lw(s));
    g.drawPath(a);
    QPainterPath b;
    b.moveTo(R.left() + W * 0.02, R.bottom() - H * 0.34);
    b.quadTo(C.x(), R.top() - H * 0.04, R.right() - W * 0.02, R.bottom() - H * 0.34);
    setStroke(g, bSide(), lw(s));
    g.drawPath(b);
    return;
  }
  if (n == "Sketch Fillet") {
    setStroke(g, stroke(), lw(s));
    g.drawLine(QPointF(R.left() + W * 0.06, R.bottom() - H * 0.10),
               QPointF(C.x() + W * 0.06, R.bottom() - H * 0.10));
    g.drawLine(QPointF(R.right() - W * 0.10, R.top() + H * 0.08),
               QPointF(R.right() - W * 0.10, C.y() + H * 0.06));
    setStroke(g, bSide(), lw(s) + 0.6);
    g.drawArc(QRectF(C.x() - W * 0.06, C.y() - H * 0.06, W * 0.50, H * 0.50), 180 * 16, 90 * 16);
    return;
  }
  if (n == "Sketch Scale") {
    frame(g, QRectF(R.left() + W * 0.04, C.y(), W * 0.40, H * 0.40), s);
    setStroke(g, bSide(), lw(s));
    g.drawRect(QRectF(C.x() - W * 0.08, R.top() + H * 0.04, W * 0.56, H * 0.56));
    return;
  }
  if (n == "Sketch Dimension" || n == "Dimension") {
    // A blue dimension line with #666 extension lines.
    setStroke(g, stroke(), thin(s));
    g.drawLine(QPointF(R.left() + W * 0.10, C.y() + H * 0.10),
               QPointF(R.left() + W * 0.10, R.bottom()));
    g.drawLine(QPointF(R.right() - W * 0.10, C.y() + H * 0.10),
               QPointF(R.right() - W * 0.10, R.bottom()));
    setStroke(g, bSide(), lw(s));
    const double y = R.bottom() - H * 0.18;
    g.drawLine(QPointF(R.left() + W * 0.10, y), QPointF(R.right() - W * 0.10, y));
    g.setPen(Qt::NoPen);
    g.setBrush(bSide());
    QPolygonF h1, h2;
    const double hd = W * 0.14;
    h1 << QPointF(R.left() + W * 0.10, y) << QPointF(R.left() + W * 0.10 + hd, y - hd * 0.45)
       << QPointF(R.left() + W * 0.10 + hd, y + hd * 0.45);
    h2 << QPointF(R.right() - W * 0.10, y) << QPointF(R.right() - W * 0.10 - hd, y - hd * 0.45)
       << QPointF(R.right() - W * 0.10 - hd, y + hd * 0.45);
    g.drawPolygon(h1);
    g.drawPolygon(h2);
    if (detail(s)) {
      QFont f = g.font();
      f.setPixelSize(int(H * 0.30));
      g.setFont(f);
      g.setPen(bSide());
      g.drawText(QRectF(R.left(), R.top() + H * 0.02, W, H * 0.34),
                 Qt::AlignCenter, "10");
    }
    return;
  }
  if (n == "Construction" || n == "Centerline" || n == "Construction Geometry") {
    QPen p(orangeHi(), lw(s),
           n == "Centerline" ? Qt::DashDotLine : Qt::CustomDashLine);
    if (n != "Centerline") p.setDashPattern({3.0, 2.0});
    g.setPen(p);
    g.drawLine(QPointF(R.left(), C.y()), QPointF(R.right(), C.y()));
    if (detail(s) && n != "Centerline") {
      setStroke(g, orangeHi(), thin(s));
      g.drawLine(QPointF(R.left() + W * 0.20, C.y() - H * 0.16),
                 QPointF(R.left() + W * 0.20, C.y() + H * 0.16));
      g.drawLine(QPointF(R.right() - W * 0.20, C.y() - H * 0.16),
                 QPointF(R.right() - W * 0.20, C.y() + H * 0.16));
    }
    return;
  }
  if (n == "Project" || n == "Project/Include" || n == "Include 3D Geometry" ||
      n == "Project to Surface" || n == "Intersection Curve" || n == "Intersect") {
    isoBox(g, QRectF(R.left(), R.top(), W * 0.58, H * 0.58), gTop(), gFront(), gSide(), true);
    QPen dp(purple(), lw(s), Qt::CustomDashLine);
    dp.setDashPattern({2.0, 1.6});
    g.setPen(dp);
    g.drawLine(QPointF(R.left() + W * 0.10, C.y() + H * 0.26),
               QPointF(R.right() - W * 0.04, C.y() + H * 0.26));
    setStroke(g, purple(), lw(s));
    g.drawRect(QRectF(C.x() - W * 0.04, C.y() + H * 0.16, W * 0.46, H * 0.28));
    return;
  }
  if (n == "Fit Curves to Mesh Section") {
    g.setPen(Qt::NoPen);
    g.setBrush(gold());
    QPolygonF p;
    p << QPointF(R.left(), C.y()) << QPointF(C.x(), R.top() + H * 0.06)
      << QPointF(R.right(), C.y()) << QPointF(C.x(), R.bottom() - H * 0.06);
    g.drawPolygon(p);
    setStroke(g, bSide(), lw(s));
    g.drawLine(QPointF(R.left(), C.y()), QPointF(R.right(), C.y()));
    return;
  }

  // ===== CONSTRAINTS: all red ===========================================
  if (n.startsWith("Coincident")) {
    setStroke(g, stroke(), lw(s));
    g.drawLine(QPointF(R.left(), R.bottom() - H * 0.10), QPointF(C.x(), C.y() - H * 0.06));
    g.drawLine(QPointF(C.x(), C.y() - H * 0.06), QPointF(R.right(), R.bottom() - H * 0.18));
    dot(g, QPointF(C.x(), C.y() - H * 0.06), W * 0.13, red());
    return;
  }
  if (n == "Horizontal/Vertical") {
    setStroke(g, stroke(), lw(s));
    g.drawLine(QPointF(R.left(), C.y() + H * 0.24), QPointF(R.right(), C.y() + H * 0.24));
    setStroke(g, red(), lw(s));
    g.drawLine(QPointF(R.left() + W * 0.14, R.top() + H * 0.06),
               QPointF(R.left() + W * 0.14, C.y() + H * 0.14));
    g.drawLine(QPointF(R.left() + W * 0.04, C.y() + H * 0.34),
               QPointF(R.right() - W * 0.04, C.y() + H * 0.34));
    return;
  }
  if (n == "Parallel") {
    setStroke(g, stroke(), lw(s));
    g.drawLine(QPointF(R.left() + W * 0.06, R.bottom()), QPointF(C.x() - W * 0.04, R.top()));
    setStroke(g, red(), lw(s));
    g.drawLine(QPointF(C.x() + W * 0.14, R.bottom()), QPointF(R.right() - W * 0.04, R.top()));
    return;
  }
  if (n == "Perpendicular") {
    setStroke(g, stroke(), lw(s));
    g.drawLine(QPointF(R.left() + W * 0.14, R.bottom() - H * 0.08),
               QPointF(R.left() + W * 0.14, R.top() + H * 0.06));
    setStroke(g, red(), lw(s));
    g.drawLine(QPointF(R.left() + W * 0.06, R.bottom() - H * 0.14),
               QPointF(R.right() - W * 0.06, R.bottom() - H * 0.14));
    if (detail(s)) {
      setStroke(g, red(), 1.0);
      g.drawRect(QRectF(R.left() + W * 0.14, R.bottom() - H * 0.32, W * 0.16, H * 0.18));
    }
    return;
  }
  if (n == "Tangent") {
    setStroke(g, red(), lw(s));
    g.drawEllipse(QRectF(R.left() + W * 0.10, C.y() - H * 0.04, W * 0.56, H * 0.56));
    g.drawLine(QPointF(R.left(), C.y() - H * 0.06), QPointF(R.right(), C.y() - H * 0.06));
    return;
  }
  if (n == "Concentric") {
    setStroke(g, red(), lw(s));
    g.drawEllipse(R.adjusted(W * 0.04, H * 0.04, -W * 0.04, -H * 0.04));
    g.drawEllipse(R.adjusted(W * 0.28, H * 0.28, -W * 0.28, -H * 0.28));
    return;
  }
  if (n == "Collinear") {
    QPen p(red(), lw(s), Qt::CustomDashLine);
    p.setDashPattern({3.0, 2.0});
    g.setPen(p);
    g.drawLine(QPointF(R.left(), C.y()), QPointF(R.right(), C.y()));
    setStroke(g, stroke(), lw(s) + 0.8);
    g.drawLine(QPointF(R.left() + W * 0.04, C.y()), QPointF(C.x() - W * 0.12, C.y()));
    g.drawLine(QPointF(C.x() + W * 0.14, C.y()), QPointF(R.right() - W * 0.04, C.y()));
    return;
  }
  if (n == "Midpoint") {
    setStroke(g, stroke(), lw(s));
    g.drawLine(QPointF(R.left() + W * 0.04, C.y() + H * 0.14),
               QPointF(R.right() - W * 0.04, C.y() + H * 0.14));
    QPolygonF t;
    t << QPointF(C.x(), C.y() - H * 0.02)
      << QPointF(C.x() - W * 0.15, C.y() - H * 0.32)
      << QPointF(C.x() + W * 0.15, C.y() - H * 0.32);
    g.setPen(Qt::NoPen);
    g.setBrush(red());
    g.drawPolygon(t);
    return;
  }
  if (n == "Equal") {
    setStroke(g, red(), std::max(2.0, s * 0.09));
    g.drawLine(QPointF(R.left() + W * 0.10, C.y() - H * 0.14),
               QPointF(R.right() - W * 0.10, C.y() - H * 0.14));
    g.drawLine(QPointF(R.left() + W * 0.10, C.y() + H * 0.14),
               QPointF(R.right() - W * 0.10, C.y() + H * 0.14));
    return;
  }
  if (n == "Fix/UnFix" || n == "Fix") {
    // A red padlock.
    g.setPen(Qt::NoPen);
    g.setBrush(red());
    g.drawRoundedRect(QRectF(R.left() + W * 0.14, C.y() - H * 0.02, W * 0.72, H * 0.50),
                      W * 0.06, W * 0.06);
    setStroke(g, red(), std::max(2.2, s * 0.10));
    g.drawArc(QRectF(R.left() + W * 0.28, R.top() + H * 0.06, W * 0.44, H * 0.48),
              0, 180 * 16);
    return;
  }
  if (n == "Symmetry") {
    QPen p(red(), lw(s), Qt::DashDotLine);
    g.setPen(p);
    g.drawLine(QPointF(C.x(), R.top()), QPointF(C.x(), R.bottom()));
    setStroke(g, red(), lw(s));
    g.drawLine(QPointF(R.left() + W * 0.08, R.top() + H * 0.18),
               QPointF(R.left() + W * 0.08, R.bottom() - H * 0.18));
    g.drawLine(QPointF(R.right() - W * 0.08, R.top() + H * 0.18),
               QPointF(R.right() - W * 0.08, R.bottom() - H * 0.18));
    setStroke(g, stroke(), thin(s));
    g.drawLine(QPointF(R.left() + W * 0.08, C.y()), QPointF(C.x(), C.y()));
    g.drawLine(QPointF(C.x(), C.y()), QPointF(R.right() - W * 0.08, C.y()));
    return;
  }
  if (n == "Curvature" || n == "Smooth") {
    setStroke(g, stroke(), lw(s));
    QPainterPath a;
    a.moveTo(R.left(), R.bottom() - H * 0.16);
    a.quadTo(C.x() - W * 0.10, R.bottom() - H * 0.16, C.x(), C.y());
    g.drawPath(a);
    setStroke(g, red(), lw(s));
    QPainterPath b;
    b.moveTo(C.x(), C.y());
    b.quadTo(C.x() + W * 0.10, R.top() + H * 0.16, R.right(), R.top() + H * 0.16);
    g.drawPath(b);
    dot(g, QPointF(C.x(), C.y()), W * 0.09, red());
    return;
  }

  // ===== FINISH SKETCH: a green disc with a white check ==================
  if (n == "Finish Sketch" || n == "Finish with AutoConstrain") {
    g.setPen(Qt::NoPen);
    g.setBrush(QColor(0x5A, 0xC7, 0x7E));
    g.drawEllipse(R);
    QPen p(Qt::white, std::max(2.6, s * 0.13), Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin);
    g.setPen(p);
    g.drawLine(QPointF(R.left() + W * 0.24, C.y() + H * 0.02),
               QPointF(C.x() - W * 0.04, C.y() + H * 0.22));
    g.drawLine(QPointF(C.x() - W * 0.04, C.y() + H * 0.22),
               QPointF(R.right() - W * 0.20, C.y() - H * 0.22));
    return;
  }

  // ===== operation and direction icons for the feature dialogs ==========
  if (n.startsWith("operation-")) {
    const QString k = n.mid(10);
    isoBox(g, QRectF(R.left(), C.y() - H * 0.14, W * 0.56, H * 0.56),
           gTop(), gFront(), gSide(), true);
    QRectF b(C.x() - W * 0.02, R.top() + H * 0.04, W * 0.56, H * 0.56);
    if (k == "cut") {
      QPen dp(bSide(), lw(s), Qt::CustomDashLine);
      dp.setDashPattern({2.0, 1.6});
      g.setPen(dp);
      g.setBrush(Qt::NoBrush);
      g.drawRect(b.adjusted(0, b.height() * 0.18, 0, -b.height() * 0.10));
    } else if (k == "intersect") {
      isoBox(g, b, bTop(), bFront(), bSide(), false);
      g.setPen(Qt::NoPen);
      g.setBrush(QColor(255, 255, 255, 170));
      g.drawRect(QRectF(b.right() - W * 0.14, R.top(), W * 0.20, H));
    } else {
      isoBox(g, b, bTop(), bFront(), bSide(), false);
      if (k == "new-body" || k == "new-component")
        plus(g, QPointF(R.right() - W * 0.06, R.bottom() - H * 0.06), W * 0.11,
             std::max(2.0, s * 0.10), greenHi());
    }
    return;
  }
  if (n.startsWith("direction-")) {
    planeQuad(g, QRectF(R.left() + W * 0.06, C.y() - H * 0.24, W * 0.88, H * 0.48), orange(), s);
    if (n == "direction-one-side") {
      arrowV(g, C.x(), C.y() + H * 0.10, R.top() + H * 0.04, s);
    } else if (n == "direction-two-sides") {
      arrowV(g, C.x() - W * 0.10, C.y(), R.top() + H * 0.04, s);
      arrowV(g, C.x() + W * 0.10, C.y(), R.bottom() - H * 0.04, s);
    } else {
      arrowV(g, C.x(), C.y() - H * 0.06, R.top() + H * 0.04, s);
      arrowV(g, C.x(), C.y() + H * 0.06, R.bottom() - H * 0.04, s);
    }
    return;
  }

  // ===== application-bar glyphs =========================================
  if (n == "appbar-home") {
    QPolygonF roof;
    roof << QPointF(C.x(), R.top() + H * 0.06)
         << QPointF(R.right() - W * 0.02, C.y() - H * 0.02)
         << QPointF(R.left() + W * 0.02, C.y() - H * 0.02);
    g.setPen(Qt::NoPen);
    g.setBrush(QColor(theme::kGlyph));
    g.drawPolygon(roof);
    g.drawRect(QRectF(R.left() + W * 0.18, C.y() - H * 0.04, W * 0.64, H * 0.46));
    g.setBrush(QColor(theme::kAppBar));
    g.drawRect(QRectF(C.x() - W * 0.10, C.y() + H * 0.14, W * 0.20, H * 0.28));
    return;
  }
  if (n == "appbar-data") {
    setStroke(g, QColor(theme::kGlyph), thin(s));
    g.drawRoundedRect(R.adjusted(W * 0.04, H * 0.10, -W * 0.04, -H * 0.10), 2, 2);
    g.setPen(Qt::NoPen);
    g.setBrush(QColor(theme::kGlyph));
    for (int r = 0; r < 2; ++r)
      for (int c = 0; c < 3; ++c)
        g.drawRect(QRectF(R.left() + W * (0.14 + c * 0.26), R.top() + H * (0.24 + r * 0.30),
                          W * 0.16, H * 0.18));
    return;
  }
  if (n == "appbar-file" || n == "doc-page") {
    QPolygonF page;
    page << QPointF(R.left() + W * 0.14, R.top() + H * 0.04)
         << QPointF(R.right() - W * 0.28, R.top() + H * 0.04)
         << QPointF(R.right() - W * 0.14, R.top() + H * 0.20)
         << QPointF(R.right() - W * 0.14, R.bottom() - H * 0.04)
         << QPointF(R.left() + W * 0.14, R.bottom() - H * 0.04);
    g.setPen(QPen(QColor(theme::kGlyph), thin(s)));
    g.setBrush(Qt::white);
    g.drawPolygon(page);
    setStroke(g, QColor(theme::kGlyph), thin(s));
    g.drawLine(QPointF(R.right() - W * 0.28, R.top() + H * 0.04),
               QPointF(R.right() - W * 0.28, R.top() + H * 0.20));
    g.drawLine(QPointF(R.right() - W * 0.28, R.top() + H * 0.20),
               QPointF(R.right() - W * 0.14, R.top() + H * 0.20));
    return;
  }
  if (n == "appbar-save") {
    g.setPen(QPen(QColor(theme::kGlyph), thin(s)));
    g.setBrush(Qt::white);
    g.drawRect(R.adjusted(W * 0.08, H * 0.08, -W * 0.08, -H * 0.08));
    g.setPen(Qt::NoPen);
    g.setBrush(QColor(theme::kGlyph));
    g.drawRect(QRectF(C.x() - W * 0.14, R.top() + H * 0.08, W * 0.28, H * 0.24));
    g.setBrush(Qt::white);
    g.drawRect(QRectF(C.x() - W * 0.04, R.top() + H * 0.12, W * 0.10, H * 0.14));
    g.setBrush(QColor(theme::kGlyph));
    g.drawRect(QRectF(R.left() + W * 0.20, C.y() + H * 0.10, W * 0.60, H * 0.28));
    return;
  }
  if (n == "appbar-undo" || n == "appbar-redo") {
    const bool fwd = n.endsWith("redo");
    setStroke(g, QColor(theme::kGlyph), std::max(1.6, s * 0.10));
    QPainterPath p;
    if (fwd) {
      p.moveTo(R.left() + W * 0.14, R.bottom() - H * 0.16);
      p.cubicTo(R.left() + W * 0.20, C.y() - H * 0.24,
                R.right() - W * 0.24, C.y() - H * 0.30, R.right() - W * 0.18, C.y());
    } else {
      p.moveTo(R.right() - W * 0.14, R.bottom() - H * 0.16);
      p.cubicTo(R.right() - W * 0.20, C.y() - H * 0.24,
                R.left() + W * 0.24, C.y() - H * 0.30, R.left() + W * 0.18, C.y());
    }
    g.drawPath(p);
    g.setPen(Qt::NoPen);
    g.setBrush(QColor(theme::kGlyph));
    const double hx = fwd ? R.right() - W * 0.18 : R.left() + W * 0.18;
    QPolygonF h;
    h << QPointF(hx, C.y() + H * 0.06)
      << QPointF(hx - W * 0.13, C.y() - H * 0.10)
      << QPointF(hx + W * 0.13, C.y() - H * 0.10);
    g.drawPolygon(h);
    return;
  }
  if (n == "appbar-plus") {
    plus(g, C, W * 0.34, std::max(1.6, s * 0.09), QColor(theme::kGlyph));
    return;
  }
  if (n == "appbar-assistant") {
    g.setPen(Qt::NoPen);
    g.setBrush(QColor(theme::kGlyph));
    for (int i = 0; i < 4; ++i) {
      const double a = M_PI * i / 4.0;
      QPolygonF ray;
      ray << QPointF(C.x() + W * 0.40 * std::cos(a), C.y() - H * 0.40 * std::sin(a))
          << QPointF(C.x() - W * 0.06 * std::sin(a), C.y() - H * 0.06 * std::cos(a))
          << QPointF(C.x() - W * 0.40 * std::cos(a), C.y() + H * 0.40 * std::sin(a))
          << QPointF(C.x() + W * 0.06 * std::sin(a), C.y() + H * 0.06 * std::cos(a));
      g.drawPolygon(ray);
    }
    return;
  }
  if (n == "appbar-extensions") {
    setStroke(g, QColor(theme::kGlyph), thin(s) + 0.2);
    g.drawEllipse(R.adjusted(W * 0.08, H * 0.08, -W * 0.08, -H * 0.08));
    g.setPen(Qt::NoPen);
    g.setBrush(QColor(theme::kGlyph));
    QPainterPath pie;
    pie.moveTo(C);
    pie.arcTo(R.adjusted(W * 0.08, H * 0.08, -W * 0.08, -H * 0.08), 90, -110);
    pie.closeSubpath();
    g.drawPath(pie);
    return;
  }
  if (n == "appbar-jobs") {
    setStroke(g, QColor(theme::kGlyph), thin(s) + 0.2);
    g.drawEllipse(R.adjusted(W * 0.08, H * 0.08, -W * 0.08, -H * 0.08));
    g.drawLine(C, QPointF(C.x(), R.top() + H * 0.20));
    g.drawLine(C, QPointF(C.x() + W * 0.20, C.y()));
    return;
  }
  if (n == "appbar-bell") {
    g.setPen(Qt::NoPen);
    g.setBrush(QColor(theme::kGlyph));
    QPainterPath b;
    b.moveTo(R.left() + W * 0.14, C.y() + H * 0.18);
    b.quadTo(R.left() + W * 0.20, R.top() + H * 0.10, C.x(), R.top() + H * 0.08);
    b.quadTo(R.right() - W * 0.20, R.top() + H * 0.10, R.right() - W * 0.14, C.y() + H * 0.18);
    b.closeSubpath();
    g.drawPath(b);
    g.drawRect(QRectF(R.left() + W * 0.10, C.y() + H * 0.18, W * 0.80, H * 0.08));
    g.drawEllipse(QRectF(C.x() - W * 0.09, C.y() + H * 0.26, W * 0.18, H * 0.18));
    return;
  }
  if (n == "appbar-help") {
    g.setPen(Qt::NoPen);
    g.setBrush(QColor(theme::kGlyph));
    g.drawEllipse(R.adjusted(W * 0.04, H * 0.04, -W * 0.04, -H * 0.04));
    QFont f = g.font();
    f.setPixelSize(int(H * 0.62));
    f.setWeight(QFont::Bold);
    g.setFont(f);
    g.setPen(Qt::white);
    g.drawText(R, Qt::AlignCenter, "?");
    return;
  }
  if (n == "appbar-profile") {
    g.setPen(Qt::NoPen);
    g.setBrush(QColor(0x8a, 0x8a, 0x8a));
    g.drawEllipse(R.adjusted(W * 0.02, H * 0.02, -W * 0.02, -H * 0.02));
    g.setBrush(Qt::white);
    g.drawEllipse(QRectF(C.x() - W * 0.15, R.top() + H * 0.16, W * 0.30, H * 0.30));
    QPainterPath body;
    body.moveTo(C.x() - W * 0.28, R.bottom() - H * 0.04);
    body.quadTo(C.x(), C.y() + H * 0.10, C.x() + W * 0.28, R.bottom() - H * 0.04);
    body.closeSubpath();
    g.drawPath(body);
    return;
  }
  if (n == "doc-cube") {
    // Fusion's design-file glyph: a small ORANGE isometric cube.
    isoBox(g, R, QColor(0xF8, 0xB5, 0x84), QColor(0xF3, 0x95, 0x57),
           QColor(0xD6, 0x76, 0x39), false);
    return;
  }

  // ===== navigation bar =================================================
  if (n == "nav-orbit") {
    setStroke(g, glyph(), thin(s) + 0.3);
    g.drawEllipse(R.adjusted(W * 0.08, H * 0.22, -W * 0.08, -H * 0.22));
    g.drawEllipse(R.adjusted(W * 0.22, H * 0.08, -W * 0.22, -H * 0.08));
    plus(g, C, W * 0.14, std::max(1.4, s * 0.08), bBright());
    return;
  }
  if (n == "nav-lookat" || n == "Look At") {
    g.setPen(Qt::NoPen);
    g.setBrush(bFront());
    g.drawRect(QRectF(R.left() + W * 0.22, C.y() - H * 0.18, W * 0.60, H * 0.56));
    setStroke(g, QColor(theme::kGlyph), thin(s));
    g.drawRect(QRectF(R.left() + W * 0.22, C.y() - H * 0.18, W * 0.60, H * 0.56));
    QPolygonF flap;
    flap << QPointF(R.left() + W * 0.06, C.y() - H * 0.02)
         << QPointF(R.left() + W * 0.46, R.top() + H * 0.06)
         << QPointF(R.left() + W * 0.46, C.y() + H * 0.22)
         << QPointF(R.left() + W * 0.06, C.y() + H * 0.30);
    g.setPen(QPen(QColor(theme::kGlyph), thin(s)));
    g.setBrush(gSide());
    g.drawPolygon(flap);
    return;
  }
  if (n == "nav-pan" || n == "Pan") {
    g.setPen(QPen(QColor(theme::kGlyph), thin(s)));
    g.setBrush(Qt::white);
    QPainterPath hand;
    hand.addRoundedRect(QRectF(R.left() + W * 0.22, C.y() - H * 0.06, W * 0.56, H * 0.48),
                        W * 0.10, W * 0.10);
    for (int i = 0; i < 4; ++i)
      hand.addRoundedRect(QRectF(R.left() + W * (0.24 + i * 0.14),
                                 R.top() + H * (0.16 + (i == 0 || i == 3 ? 0.10 : 0.0)),
                                 W * 0.12, H * 0.40), W * 0.05, W * 0.05);
    g.drawPath(hand.simplified());
    return;
  }
  if (n == "nav-zoom" || n == "nav-fit" || n == "Fit" || n == "Zoom") {
    QRectF lens(R.left() + W * 0.06, R.top() + H * 0.06, W * 0.62, H * 0.62);
    g.setPen(QPen(QColor(theme::kGlyph), std::max(1.6, s * 0.08)));
    g.setBrush(gFront());
    g.drawEllipse(lens);
    setStroke(g, amber(), std::max(2.4, s * 0.12));
    g.drawLine(QPointF(lens.right() - W * 0.06, lens.bottom() - H * 0.06),
               QPointF(R.right() - W * 0.04, R.bottom() - H * 0.04));
    if (n == "nav-fit" || n == "Fit") {
      g.setPen(Qt::NoPen);
      g.setBrush(QColor(theme::kGlyph));
      g.drawRect(QRectF(lens.center().x() - W * 0.14, lens.center().y() - H * 0.10,
                        W * 0.28, H * 0.20));
    } else if (detail(s)) {
      plus(g, QPointF(lens.center().x(), lens.center().y()), W * 0.12,
           std::max(1.4, s * 0.07), glyph());
    }
    return;
  }
  if (n == "nav-display") {
    g.setPen(QPen(QColor(theme::kGlyph), thin(s)));
    g.setBrush(gFront());
    g.drawRect(QRectF(R.left() + W * 0.04, R.top() + H * 0.10, W * 0.92, H * 0.56));
    g.setBrush(QColor(theme::kGlyph));
    g.drawRect(QRectF(C.x() - W * 0.10, R.top() + H * 0.66, W * 0.20, H * 0.16));
    g.drawRect(QRectF(C.x() - W * 0.26, R.bottom() - H * 0.14, W * 0.52, H * 0.10));
    return;
  }
  if (n == "nav-grid") {
    setStroke(g, QColor(theme::kGlyph), thin(s));
    QRectF b = R.adjusted(W * 0.08, H * 0.08, -W * 0.08, -H * 0.08);
    g.drawRect(b);
    for (int i = 1; i < 3; ++i) {
      g.drawLine(QPointF(b.left() + b.width() * i / 3.0, b.top()),
                 QPointF(b.left() + b.width() * i / 3.0, b.bottom()));
      g.drawLine(QPointF(b.left(), b.top() + b.height() * i / 3.0),
                 QPointF(b.right(), b.top() + b.height() * i / 3.0));
    }
    return;
  }
  if (n == "nav-viewports") {
    setStroke(g, QColor(theme::kGlyph), thin(s));
    QRectF b = R.adjusted(W * 0.06, H * 0.06, -W * 0.06, -H * 0.06);
    g.drawRect(b);
    g.drawLine(QPointF(b.center().x(), b.top()), QPointF(b.center().x(), b.bottom()));
    g.drawLine(QPointF(b.left(), b.center().y()), QPointF(b.right(), b.center().y()));
    g.setPen(Qt::NoPen);
    g.setBrush(gSide());
    for (int r = 0; r < 2; ++r)
      for (int c = 0; c < 2; ++c)
        g.drawRect(QRectF(b.left() + b.width() * (0.10 + c * 0.50),
                          b.top() + b.height() * (0.12 + r * 0.50),
                          b.width() * 0.30, b.height() * 0.26));
    return;
  }

  // ===== timeline playback ==============================================
  if (n.startsWith("tl-")) {
    g.setPen(Qt::NoPen);
    g.setBrush(QColor(theme::kText));
    auto tri = [&](double x, bool right, double w2, double h2) {
      QPolygonF t;
      const double d = right ? 1.0 : -1.0;
      t << QPointF(x + d * w2, C.y())
        << QPointF(x - d * w2, C.y() - h2)
        << QPointF(x - d * w2, C.y() + h2);
      g.drawPolygon(t);
    };
    const double w2 = W * 0.22, h2 = H * 0.28, bar = W * 0.09;
    if (n == "tl-play")   { tri(C.x(), true, W * 0.30, H * 0.34); }
    else if (n == "tl-begin") {
      tri(C.x() + W * 0.10, false, w2, h2);
      g.drawRect(QRectF(R.left() + W * 0.06, C.y() - h2, bar, 2 * h2));
    } else if (n == "tl-end") {
      tri(C.x() - W * 0.10, true, w2, h2);
      g.drawRect(QRectF(R.right() - W * 0.06 - bar, C.y() - h2, bar, 2 * h2));
    } else if (n == "tl-prev") {
      tri(C.x() + W * 0.04, false, w2, h2);
      g.drawRect(QRectF(R.right() - W * 0.16 - bar, C.y() - h2, bar, 2 * h2));
    } else if (n == "tl-next") {
      tri(C.x() - W * 0.04, true, w2, h2);
      g.drawRect(QRectF(R.left() + W * 0.16, C.y() - h2, bar, 2 * h2));
    } else if (n == "tl-options") {
      setStroke(g, QColor(theme::kText), thin(s) + 0.4);
      g.drawEllipse(R.adjusted(W * 0.22, H * 0.22, -W * 0.22, -H * 0.22));
      for (int i = 0; i < 8; ++i) {
        const double a = M_PI * i / 4.0;
        g.drawLine(QPointF(C.x() + W * 0.30 * std::cos(a), C.y() + H * 0.30 * std::sin(a)),
                   QPointF(C.x() + W * 0.44 * std::cos(a), C.y() + H * 0.44 * std::sin(a)));
      }
    }
    return;
  }

  // ===== browser nodes ==================================================
  if (n == "browser-eye" || n == "browser-eye-off" || n == "browser-eye-dim") {
    const QColor c = n == "browser-eye-dim" ? QColor(0xd0, 0xd0, 0xd0)
                   : n == "browser-eye-off" ? QColor(0x9a, 0x9a, 0x9a)
                                            : QColor(0x5a, 0x5a, 0x5a);
    setStroke(g, c, thin(s));
    QPainterPath almond;
    almond.moveTo(R.left() + W * 0.02, C.y());
    almond.quadTo(C.x(), R.top() + H * 0.14, R.right() - W * 0.02, C.y());
    almond.quadTo(C.x(), R.bottom() - H * 0.14, R.left() + W * 0.02, C.y());
    g.drawPath(almond);
    g.setPen(Qt::NoPen);
    g.setBrush(c);
    g.drawEllipse(C, W * 0.15, H * 0.15);
    if (n == "browser-eye-off") {
      setStroke(g, c, thin(s) + 0.4);
      g.drawLine(QPointF(R.left() + W * 0.08, R.bottom() - H * 0.08),
                 QPointF(R.right() - W * 0.08, R.top() + H * 0.08));
    }
    return;
  }
  if (n == "browser-component" || n == "browser-component-grounded") {
    isoBox(g, R.adjusted(W * 0.06, H * 0.06, -W * 0.06, -H * 0.06),
           gTop(), gFront(), gSide(), true);
    if (n.endsWith("grounded")) {
      setStroke(g, QColor(0xE0, 0x6C, 0x2C), thin(s) + 0.3);
      g.drawLine(QPointF(R.right() - W * 0.20, R.bottom() - H * 0.28),
                 QPointF(R.right() - W * 0.20, R.bottom() - H * 0.02));
      g.drawArc(QRectF(R.right() - W * 0.34, R.bottom() - H * 0.22, W * 0.28, H * 0.22),
                200 * 16, 140 * 16);
    }
    return;
  }
  if (n == "browser-assembly") {
    isoBox(g, QRectF(R.left(), C.y() - H * 0.06, W * 0.52, H * 0.52),
           gTop(), gFront(), gSide(), true);
    isoBox(g, QRectF(C.x(), R.top(), W * 0.52, H * 0.52), gTop(), gFront(), gSide(), true);
    return;
  }
  if (n == "browser-body" || n == "browser-body-solid") {
    isoBox(g, R.adjusted(W * 0.08, H * 0.08, -W * 0.08, -H * 0.08),
           QColor(0xDA, 0xDA, 0xDA), QColor(0xC4, 0xC4, 0xC4), QColor(0xAE, 0xAE, 0xAE), true);
    return;
  }
  if (n == "browser-body-surface") {
    // Surfaces are TAN in Fusion's browser, not grey.
    cylinder(g, R.adjusted(W * 0.14, H * 0.10, -W * 0.14, -H * 0.10),
             tan_().lighter(112), tan_(), tan_().darker(118), true);
    return;
  }
  if (n == "browser-folder") {
    g.setPen(QPen(QColor(0x8a, 0x8a, 0x8a), thin(s)));
    g.setBrush(QColor(0xE4, 0xE4, 0xE4));
    QPolygonF f;
    f << QPointF(R.left(), R.top() + H * 0.22) << QPointF(R.left() + W * 0.34, R.top() + H * 0.22)
      << QPointF(R.left() + W * 0.44, R.top() + H * 0.34) << QPointF(R.right(), R.top() + H * 0.34)
      << QPointF(R.right(), R.bottom() - H * 0.10) << QPointF(R.left(), R.bottom() - H * 0.10);
    g.drawPolygon(f);
    return;
  }
  if (n == "browser-settings") {
    setStroke(g, QColor(0x6a, 0x6a, 0x6a), thin(s) + 0.3);
    g.drawEllipse(R.adjusted(W * 0.28, H * 0.28, -W * 0.28, -H * 0.28));
    for (int i = 0; i < 6; ++i) {
      const double a = M_PI * i / 3.0;
      g.drawLine(QPointF(C.x() + W * 0.26 * std::cos(a), C.y() + H * 0.26 * std::sin(a)),
                 QPointF(C.x() + W * 0.44 * std::cos(a), C.y() + H * 0.44 * std::sin(a)));
    }
    return;
  }
  if (n == "browser-sketch") {
    QRectF b = R.adjusted(W * 0.08, H * 0.16, -W * 0.08, -H * 0.16);
    const double t = std::min(b.width(), b.height()) * 0.34;
    setStroke(g, stroke(), thin(s));
    const QPointF cs[4] = {b.topLeft(), b.topRight(), b.bottomRight(), b.bottomLeft()};
    const double sx[4] = {1, -1, -1, 1}, sy[4] = {1, 1, -1, -1};
    for (int i = 0; i < 4; ++i) {
      g.drawLine(cs[i], QPointF(cs[i].x() + sx[i] * t, cs[i].y()));
      g.drawLine(cs[i], QPointF(cs[i].x(), cs[i].y() + sy[i] * t));
    }
    return;
  }
  if (n == "browser-milestone") {
    g.setPen(Qt::NoPen);
    g.setBrush(bFront());
    QPolygonF f;
    f << QPointF(R.left() + W * 0.20, R.top() + H * 0.06)
      << QPointF(R.right() - W * 0.10, R.top() + H * 0.06)
      << QPointF(R.right() - W * 0.24, C.y() - H * 0.04)
      << QPointF(R.right() - W * 0.10, C.y() + H * 0.12)
      << QPointF(R.left() + W * 0.20, C.y() + H * 0.12);
    g.drawPolygon(f);
    setStroke(g, QColor(0x6a, 0x6a, 0x6a), thin(s));
    g.drawLine(QPointF(R.left() + W * 0.20, R.top() + H * 0.02),
               QPointF(R.left() + W * 0.20, R.bottom() - H * 0.02));
    return;
  }

  // ---- placeholder: deliberately loud -----------------------------------
  // A missing icon must LOOK missing. Falling back to something plausible
  // means an unfinished command ships looking finished.
  setStroke(g, QColor(0xEA, 0x4C, 0x4F), lw(s));
  g.drawRect(R);
  g.drawLine(R.topLeft(), R.bottomRight());
  g.drawLine(R.topRight(), R.bottomLeft());
}

// The list of names draw() handles as a specific case rather than falling
// through to the placeholder. Kept beside draw() so the two stay in step.
const QStringList& nameList() {
  static const QStringList k = {
    // create
    "Create Sketch", "Sketch", "Box", "Cylinder", "Sphere", "Torus", "Coil", "Pipe",
    "Extrude", "Extrude Thin", "Thicken", "Revolve", "Sweep", "Loft", "Rib", "Web",
    "Hole", "Thread", "Emboss", "Boss", "Lip", "Groove", "Snap Fit", "Rest",
    "Boundary Fill", "Create Form", "Create Base Feature", "Create Mesh", "Create 3D PCB",
    // modify
    "Press Pull", "Push/Pull", "Fillet", "Chamfer", "Shell", "Draft", "Scale",
    "Combine", "Offset Face", "Split Face", "Split Body", "Silhouette Split",
    "Replace Face", "Move/Copy", "Move", "Align", "Mirror",
    "Rectangular Pattern", "Rectangular", "Circular Pattern", "Circular",
    "Pattern on Path", "Geometric Pattern", "Delete", "Remove", "Remove Faces",
    "Remove Features", "Physical Material", "Appearance", "Manage Materials",
    "Change Parameters", "Parameters",
    // construct
    "Offset Plane", "Midplane", "Plane at Angle", "Plane Through Two Edges",
    "Plane Through Three Points", "Plane Along Path", "Tangent Plane",
    "Axis Through Cylinder", "Axis Perpendicular at Point", "Axis Through Two Planes",
    "Axis Through Two Points", "Axis Through Edge",
    "Point at Vertex", "Point Through Two Edges", "Point at Center of Circle",
    "Point Along Path", "Point Through Three Planes",
    // inspect
    "Measure", "Section Analysis", "Interference", "Center of Mass", "Curvature Comb",
    "Zebra Analysis", "Draft Analysis", "Curvature Map", "Accessibility Analysis",
    // insert / assemble
    "Insert Component", "New Component", "Insert Derive", "Insert Canvas",
    "Insert SVG", "Insert DXF", "Insert Mesh", "Insert McMaster-Carr",
    "Assembly Constraint", "Joint", "Joint Origin", "As-Built Joint", "Rigid Group",
    // select
    "Select", "Window Selection", "Freeform Selection", "Paint Selection",
    "Component Priority", "Body Priority", "Face Priority", "Edge Priority",
    "Sketch Priority", "Selection Filters", "Select All", "Invert Selection",
    "Isolate", "Adjacent Faces", "Seed and Boundary", "Similar Occurrences",
    "Show All Components",
    // sketch geometry
    "Line", "Polyline", "2-Point Rectangle", "3-Point Rectangle", "Center Rectangle",
    "Center Diameter Circle", "2-Point Circle", "3-Point Circle",
    "2-Tangent Circle", "3-Tangent Circle", "Ellipse",
    "3-Point Arc", "Center Point Arc", "Tangent Arc",
    "Polygon Inscribed", "Polygon Circumscribed", "Polygon Edge",
    "Slot Center to Center", "Slot Overall", "Slot Center Point",
    "Fit Point Spline", "Control Point Spline", "Conic Curve", "Blend Curve",
    "Point", "Text", "Text on Path",
    "Sketch Fillet", "Trim", "Extend", "Break", "Sketch Scale", "Offset",
    "Sketch Offset", "Sketch Dimension", "Dimension",
    "Construction", "Centerline", "Construction Geometry",
    "Project", "Intersect", "Include 3D Geometry", "Project to Surface",
    "Intersection Curve", "Fit Curves to Mesh Section",
    // constraints
    "Horizontal/Vertical", "Coincident", "Tangent", "Equal", "Parallel",
    "Perpendicular", "Fix/UnFix", "Midpoint", "Concentric", "Collinear",
    "Symmetry", "Curvature", "Smooth",
    "Finish Sketch", "Finish with AutoConstrain",
    // dialogs
    "operation-join", "operation-cut", "operation-intersect", "operation-new-body",
    "operation-new-component", "direction-one-side", "direction-two-sides",
    "direction-symmetric",
    // chrome
    "appbar-home", "appbar-data", "appbar-file", "appbar-save", "appbar-undo",
    "appbar-redo", "appbar-plus", "appbar-assistant", "appbar-extensions",
    "appbar-jobs", "appbar-bell", "appbar-help", "appbar-profile", "doc-cube",
    "doc-page",
    "nav-orbit", "nav-lookat", "Look At", "nav-pan", "Pan", "nav-zoom", "Zoom",
    "nav-fit", "Fit", "nav-display", "nav-grid", "nav-viewports",
    "tl-begin", "tl-prev", "tl-play", "tl-next", "tl-end", "tl-options",
    "browser-eye", "browser-eye-off", "browser-eye-dim", "browser-component",
    "browser-component-grounded", "browser-assembly", "browser-body",
    "browser-body-solid", "browser-body-surface", "browser-folder",
    "browser-settings", "browser-sketch", "browser-milestone",
  };
  return k;
}

QPixmap render(const QString& n, int px, qreal dpr) {
  QPixmap pm(int(px * dpr), int(px * dpr));
  pm.setDevicePixelRatio(dpr);
  pm.fill(Qt::transparent);
  // (The painter scales by the picture's ratio itself: scaled here as well, a
  // sharp screen showed the top left quarter of every icon.)
  QPainter g(&pm);
  draw(g, n, px);
  return pm;
}

}  // namespace

namespace {
QHash<QString, Drawer>& extensions() {
  static QHash<QString, Drawer> m;
  return m;
}
QHash<QString, QIcon>& iconCache() {
  static QHash<QString, QIcon> cache;
  return cache;
}
// Moves on when a drawing is registered: what was rendered under that name
// before then was the placeholder.
int gDrawings = 0;

// An icon that is drawn in the colours of the moment.
//
// An icon is handed out once and kept: by an action, and through the action
// by its button and by its line in every menu it is on; by a row of the
// contents tree. Were it a picture, it would stay in the mode it was drawn
// in, and when the mode changes each of those would have to be found and
// given another -- and the one nobody thought of would be left behind. So it
// is not a picture but the drawing: whatever paints it gets it as the theme
// stands at that moment, and a change of mode needs a repaint and no more.
//
// What it hands out is what a pixmap icon holding the 1x and the 2x drawing
// did: the smaller of the two that is not smaller than what is asked for,
// scaled smoothly to size, and the style's greyed version of it for an
// action that is disabled.
class DrawnIcon : public QIconEngine {
public:
  DrawnIcon(QString name, int px) : myName(std::move(name)), myPx(px) {}

  void paint(QPainter* g, const QRect& r, QIcon::Mode mode, QIcon::State state) override {
    const QPaintDevice* dev = g->device();
    const qreal dpr = dev ? dev->devicePixelRatioF() : qApp->devicePixelRatio();
    g->drawPixmap(r, pixmap(r.size() * dpr, mode, state));
  }

  // `size` is in the screen's own pixels: QIcon has multiplied by the device
  // pixel ratio by the time it asks, and sets the ratio on what it gets back.
  QPixmap pixmap(const QSize& size, QIcon::Mode mode, QIcon::State) override {
    const int side = std::min(size.width(), size.height());
    if (side <= 0) return QPixmap();
    const QString key = QString("facecad-icon/%1/%2/%3/%4/%5/%6")
        .arg(myName).arg(myPx).arg(side).arg(int(mode)).arg(theme::serial()).arg(gDrawings);
    QPixmap pm;
    if (QPixmapCache::find(key, &pm)) return pm;
    // Bigger than twice its size it is drawn at the size asked for.
    const qreal scale = side <= myPx ? 1.0 : side <= 2 * myPx ? 2.0 : qreal(side) / myPx;
    pm = render(myName, myPx, scale);
    pm.setDevicePixelRatio(1.0);
    if (pm.width() != side) pm = pm.scaled(side, side, Qt::IgnoreAspectRatio, Qt::SmoothTransformation);
    if (mode != QIcon::Normal) {
      QStyleOption opt(0);
      opt.palette = QGuiApplication::palette();
      const QPixmap said = QApplication::style()->generatedIconPixmap(mode, pm, &opt);
      if (!said.isNull()) pm = said;
    }
    QPixmapCache::insert(key, pm);
    return pm;
  }

  // Square, and as big as there is room for: it is a drawing, it has no size
  // of its own to stop at.
  QSize actualSize(const QSize& size, QIcon::Mode, QIcon::State) override {
    const int side = std::min(size.width(), size.height());
    return QSize(side, side);
  }
  QList<QSize> availableSizes(QIcon::Mode, QIcon::State) override { return {QSize(myPx, myPx)}; }
  QString key() const override { return QStringLiteral("facecad-drawn"); }
  QIconEngine* clone() const override { return new DrawnIcon(myName, myPx); }
  bool isNull() override { return false; }

private:
  QString myName;
  int     myPx;
};
}  // namespace

void registerDrawer(const QString& name, Drawer fn) {
  extensions().insert(name, std::move(fn));
  ++gDrawings;
}

const Drawer* drawerFor(const QString& name) {
  auto it = extensions().constFind(name);
  return it == extensions().constEnd() ? nullptr : &it.value();
}

QIcon get(const QString& command, int px) {
  QHash<QString, QIcon>& cache = iconCache();
  const QString key = command + '@' + QString::number(px);
  auto it = cache.constFind(key);
  if (it != cache.constEnd()) return it.value();

  // One icon for a name and a size, for good: it draws itself in the theme
  // of the moment (DrawnIcon), so nothing here is thrown away when the mode
  // changes, and two icons got by one name stay the same icon (the contents
  // tree tells an open eye from a shut one that way).
  const QIcon ic(new DrawnIcon(command, px));
  cache.insert(key, ic);
  return ic;
}

void paintGlyph(QPainter& g, const QString& name, const QRect& into) {
  g.save();
  g.translate(into.topLeft());
  draw(g, name, std::min(into.width(), into.height()));
  g.restore();
}

QPixmap appMark(int px, double margin) {
  QPixmap pm(px, px);
  pm.fill(Qt::transparent);
  QPainter g(&pm);
  g.setRenderHint(QPainter::Antialiasing, true);
  const double side = px * (1 - 2 * margin), k = side / 22;
  g.translate(px * margin, px * margin);
  g.setPen(Qt::NoPen);
  g.setBrush(QColor(theme::kAccentDim));
  g.drawRoundedRect(QRectF(0, 0, side, side), 5 * k, 5 * k);
  const int in = int(std::lround(14 * k));
  QPixmap ic(in, in);
  ic.fill(Qt::transparent);
  {
    QPainter t(&ic);
    t.setRenderHint(QPainter::Antialiasing, true);
    t.scale(in / 14.0, in / 14.0);
    draw(t, "Box", 14);
    t.resetTransform();
    t.setCompositionMode(QPainter::CompositionMode_SourceIn);
    t.fillRect(ic.rect(), QColor(theme::kTextOnAcc));
  }
  g.drawPixmap(QPointF((side - in) / 2, (side - in) / 2), ic);
  return pm;
}

QStringList known() {
  QStringList out = nameList();
  for (auto it = extensions().constBegin(); it != extensions().constEnd(); ++it)
    if (!out.contains(it.key())) out << it.key();
  return out;
}

bool has(const QString& name) {
  static QSet<QString> s;
  if (s.isEmpty()) for (const auto& n : nameList()) s.insert(n);
  return s.contains(name) || extensions().contains(name);
}

}  // namespace icons
