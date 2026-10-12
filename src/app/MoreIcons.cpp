// Icons for the commands added after Icons.cpp's own set: the surface and
// form tools, the newer construct and inspect entries, simplify and arrange.
// Drawn with the shared kit, so they read as siblings of the rest: grey is
// what exists, blue is what the command makes, green an input, orange
// construction.
#include "IconKit.hpp"
#include "Icons.hpp"

#include <QPainterPath>
#include <QPolygonF>
#include <cmath>
#include <functional>

using namespace icons::kit;

namespace {

struct Box {
  QRectF R;
  QPointF C;
  double W, H;
  explicit Box(int s) : R(s * 0.06, s * 0.06, s * 0.88, s * 0.88), C(R.center()), W(R.width()), H(R.height()) {}
  QPointF at(double fx, double fy) const { return QPointF(R.left() + W * fx, R.top() + H * fy); }
};

using Fn = std::function<void(QPainter&, int, const Box&)>;

void reg(const QString& name, Fn fn) {
  icons::registerDrawer(name, [fn](QPainter& g, int s) {
    g.setRenderHint(QPainter::Antialiasing, true);
    fn(g, s, Box(s));
  });
}

// An existing icon under another command's name.
void alias(const QString& name, const QString& as) {
  icons::registerDrawer(name, [as](QPainter& g, int s) { icons::paintGlyph(g, as, QRect(0, 0, s, s)); });
}

// A quad of a form cage, as lines and corner dots.
void cageQuad(QPainter& g, const Box& b, int s, QColor c = QColor()) {
  setStroke(g, c.isValid() ? c : stroke(), thin(s));
  QPolygonF q;
  q << b.at(0.08, 0.30) << b.at(0.62, 0.10) << b.at(0.92, 0.62) << b.at(0.38, 0.90);
  g.setBrush(Qt::NoBrush);
  g.drawPolygon(q);
  for (const QPointF& p : q) dot(g, p, b.W * 0.05, QColor(170, 225, 255));
}

}  // namespace

void registerMoreIcons() {
  // ---- aliases: an icon that already says it ----------------------------------
  reg("Simplify", [](QPainter& g, int s, const Box& b) {
    // A plain block, with the round and the hole that come off it dashed.
    isoBox(g, QRectF(b.at(0.0, 0.14), b.at(0.86, 0.96)), gTop(), gFront(), gSide(), true, lw(s) * 0.7);
    QPen d(bBright(), thin(s), Qt::DashLine);
    g.setPen(d);
    g.setBrush(Qt::NoBrush);
    g.drawEllipse(QRectF(b.at(0.22, 0.20), b.at(0.50, 0.34)));
    g.drawArc(QRectF(b.at(0.50, 0.08), b.at(0.98, 0.56)), 0, 90 * 16);
    setStroke(g, greenHi(), std::max(2.0, s * 0.09));
    g.drawLine(b.at(0.62, 0.84), b.at(0.98, 0.84));
  });
  alias("Mirror Features", "Mirror");
  alias("Plane Tangent to Face at Point", "Tangent Plane");
  alias("Axis Through Cylinder/Cone/Torus", "Axis Through Cylinder");
  alias("Axis Perpendicular to Face at Point", "Axis Perpendicular at Point");
  alias("Point at Edge and Plane", "Point Through Two Edges");
  alias("Curvature Map Analysis", "Curvature Map");
  alias("Curvature Comb Analysis", "Curvature Comb");

  reg("Discard Sketch", [](QPainter& g, int s, const Box& b) {
    // The sketch frame, struck out.
    QPen d(stroke(), thin(s), Qt::DashLine);
    g.setPen(d);
    g.setBrush(Qt::NoBrush);
    g.drawRect(QRectF(b.at(0.04, 0.12), b.at(0.80, 0.84)));
    setStroke(g, red(), std::max(2.0, s * 0.09));
    g.drawLine(b.at(0.50, 0.50), b.at(0.96, 0.96));
    g.drawLine(b.at(0.96, 0.50), b.at(0.50, 0.96));
  });

  // ---- solid ------------------------------------------------------------------
  reg("Rule Fillet", [](QPainter& g, int s, const Box& b) {
    icons::paintGlyph(g, "Fillet", QRect(0, 0, s, s));
    // A ruler's ticks: the rule that picks the edges.
    setStroke(g, orange(), thin(s));
    const double y = b.R.bottom() - b.H * 0.04;
    g.drawLine(QPointF(b.R.left(), y), QPointF(b.C.x(), y));
    for (int i = 0; i <= 4; ++i) {
      const double x = b.R.left() + (b.C.x() - b.R.left()) * i / 4;
      g.drawLine(QPointF(x, y), QPointF(x, y - b.H * (i % 2 ? 0.06 : 0.11)));
    }
  });
  reg("Arrange", [](QPainter& g, int s, const Box& b) {
    setStroke(g, stroke(), thin(s));
    g.setBrush(Qt::NoBrush);
    g.drawRect(b.R.adjusted(0, b.H * 0.04, 0, -b.H * 0.04));
    const double q = b.W * 0.36;
    for (int i = 0; i < 4; ++i) {
      const QRectF c(b.R.left() + b.W * 0.06 + (i % 2) * (q + b.W * 0.10), b.R.top() + b.H * 0.12 + (i / 2) * (q + b.H * 0.06), q, q * 0.9);
      isoBox(g, c, i == 3 ? bTop() : gTop(), i == 3 ? bFront() : gFront(), i == 3 ? bSide() : gSide(), i != 3);
    }
  });
  reg("Replace with Primitives", [](QPainter& g, int s, const Box& b) {
    g.setPen(Qt::NoPen);
    g.setBrush(gFront());
    QPainterPath blob;
    blob.moveTo(b.at(0.04, 0.50));
    blob.cubicTo(b.at(0.02, 0.10), b.at(0.42, 0.06), b.at(0.40, 0.42));
    blob.cubicTo(b.at(0.46, 0.80), b.at(0.10, 0.92), b.at(0.04, 0.50));
    g.drawPath(blob);
    setStroke(g, stroke(), thin(s));
    g.setBrush(Qt::NoBrush);
    g.drawPath(blob);
    isoBox(g, QRectF(b.at(0.52, 0.22), b.at(0.98, 0.80)), bTop(), bFront(), bSide(), false);
  });
  reg("Move Faces", [](QPainter& g, int s, const Box& b) {
    isoBox(g, QRectF(b.at(0.0, 0.24), b.at(0.62, 0.96)), gTop(), gFront(), gSide(), true, lw(s) * 0.7);
    g.setPen(Qt::NoPen);
    g.setBrush(bFront());
    g.drawEllipse(QRectF(b.at(0.14, 0.52), b.at(0.38, 0.80)));
    arrowH(g, b.at(0, 0.30).y(), b.at(0.46, 0).x(), b.R.right(), s, bBright());
  });

  // ---- construct -------------------------------------------------------------------
  reg("Coordinate System", [](QPainter& g, int s, const Box& b) {
    const QPointF o = b.at(0.30, 0.70);
    setStroke(g, red(), lw(s));
    g.drawLine(o, b.at(0.96, 0.84));
    setStroke(g, green(), lw(s));
    g.drawLine(o, b.at(0.74, 0.30));
    setStroke(g, bBright(), lw(s));
    g.drawLine(o, b.at(0.30, 0.04));
    dot(g, o, b.W * 0.08, orange());
  });

  // ---- inspect ----------------------------------------------------------------------
  reg("Environment Map Analysis", [](QPainter& g, int s, const Box& b) {
    const QRectF ball = b.R.adjusted(b.W * 0.06, b.H * 0.06, -b.W * 0.06, -b.H * 0.06);
    QPainterPath clip;
    clip.addEllipse(ball);
    g.setClipPath(clip);
    g.fillRect(QRectF(ball.left(), ball.top(), ball.width(), ball.height() * 0.52), QColor(0xD6, 0xE8, 0xFF));
    g.fillRect(QRectF(ball.left(), ball.top() + ball.height() * 0.52, ball.width(), ball.height() * 0.48), QColor(0x6E, 0x64, 0x5A));
    setStroke(g, QColor(0x22, 0x22, 0x28), thin(s));
    g.drawLine(QPointF(ball.left(), ball.center().y() + ball.height() * 0.02), QPointF(ball.right(), ball.center().y() + ball.height() * 0.02));
    g.fillRect(QRectF(ball.left() + ball.width() * 0.22, ball.top() + ball.height() * 0.14, ball.width() * 0.10, ball.height() * 0.30), Qt::white);
    g.setClipping(false);
    setStroke(g, stroke(), thin(s));
    g.setBrush(Qt::NoBrush);
    g.drawEllipse(ball);
  });
  reg("Minimum Radius Analysis", [](QPainter& g, int s, const Box& b) {
    QPainterPath c;
    c.moveTo(b.at(0.0, 0.30));
    c.quadTo(b.at(0.50, 1.10), b.at(1.0, 0.30));
    setStroke(g, stroke(), lw(s));
    g.setBrush(Qt::NoBrush);
    g.drawPath(c);
    setStroke(g, bBright(), thin(s));
    const QRectF circ(b.at(0.32, 0.30), b.at(0.68, 0.66));
    g.drawEllipse(circ);
    dot(g, circ.center(), b.W * 0.04, bBright());
    g.drawLine(circ.center(), QPointF(circ.center().x(), circ.bottom()));
  });
  reg("Isocurve Analysis", [](QPainter& g, int s, const Box& b) {
    setStroke(g, stroke(), lw(s));
    QPainterPath top, bot;
    top.moveTo(b.at(0.0, 0.30)); top.quadTo(b.at(0.50, 0.0), b.at(1.0, 0.30));
    bot.moveTo(b.at(0.0, 0.90)); bot.quadTo(b.at(0.50, 0.60), b.at(1.0, 0.90));
    g.setBrush(Qt::NoBrush);
    g.drawPath(top);
    g.drawPath(bot);
    setStroke(g, bFront(), thin(s));
    for (int i = 0; i <= 4; ++i) g.drawLine(top.pointAtPercent(i / 4.0), bot.pointAtPercent(i / 4.0));
    for (int j = 1; j < 3; ++j) {
      QPainterPath mid;
      const double f = j / 3.0;
      mid.moveTo(QPointF(b.R.left(), b.at(0, 0.30 + 0.60 * f).y()));
      mid.quadTo(b.at(0.50, 0.0 + 0.60 * f), QPointF(b.R.right(), b.at(0, 0.30 + 0.60 * f).y()));
      g.drawPath(mid);
    }
  });
  reg("Component Color Cycling", [](QPainter& g, int s, const Box& b) {
    const QColor cs[3] = {QColor(0xE8, 0x87, 0x3C), QColor(0x5A, 0xC7, 0x7E), QColor(0x67, 0xB1, 0xE6)};
    for (int i = 0; i < 3; ++i) {
      const QRectF r(b.R.left() + b.W * 0.08 * i * 1.6, b.R.top() + b.H * 0.12 * i * 1.6, b.W * 0.56, b.H * 0.56);
      isoBox(g, r, cs[i].lighter(130), cs[i], cs[i].darker(130), true, thin(s) * 0.7);
    }
  });

  // ---- surface ------------------------------------------------------------------------
  reg("Patch", [](QPainter& g, int s, const Box& b) {
    QPolygonF q;
    q << b.at(0.06, 0.40) << b.at(0.52, 0.10) << b.at(0.96, 0.46) << b.at(0.48, 0.92);
    g.setPen(Qt::NoPen);
    g.setBrush(bFront());
    g.drawPolygon(q);
    setStroke(g, green(), lw(s));
    g.setBrush(Qt::NoBrush);
    g.drawPolygon(q);
  });
  reg("Ruled", [](QPainter& g, int s, const Box& b) {
    QPolygonF strip;
    strip << b.at(0.04, 0.70) << b.at(0.70, 0.40) << b.at(0.96, 0.12) << b.at(0.30, 0.42);
    g.setPen(Qt::NoPen);
    g.setBrush(bFront());
    g.drawPolygon(strip);
    setStroke(g, bSide(), thin(s));
    for (int i = 1; i < 4; ++i) {
      const double t = i / 4.0;
      g.drawLine(QPointF(b.at(0.04, 0.70) * (1 - t) + b.at(0.70, 0.40) * t), QPointF(b.at(0.30, 0.42) * (1 - t) + b.at(0.96, 0.12) * t));
    }
    setStroke(g, green(), lw(s));
    g.drawLine(b.at(0.04, 0.70), b.at(0.70, 0.40));
  });
  for (int split = 0; split < 2; ++split)
    reg(split ? "Unstitch" : "Stitch", [split](QPainter& g, int s, const Box& b) {
      const double gap = split ? 0.10 : 0.0;
      g.setPen(Qt::NoPen);
      g.setBrush(bFront());
      g.drawRect(QRectF(b.at(0.0, 0.24), b.at(0.48 - gap, 0.78)));
      g.setBrush(split ? gFront() : bTop());
      g.drawRect(QRectF(b.at(0.52 + gap, 0.24), b.at(1.0, 0.78)));
      if (!split) {
        QPen st(bBright(), thin(s), Qt::DashLine);
        g.setPen(st);
        g.drawLine(b.at(0.50, 0.14), b.at(0.50, 0.88));
      } else {
        arrowH(g, b.at(0, 0.92).y(), b.at(0.60, 0).x(), b.R.right(), s, bBright());
      }
    });
  reg("Reverse Normal", [](QPainter& g, int s, const Box& b) {
    QPainterPath sfc;
    sfc.moveTo(b.at(0.0, 0.62));
    sfc.quadTo(b.at(0.50, 0.40), b.at(1.0, 0.62));
    setStroke(g, bFront(), lw(s) + 1);
    g.setBrush(Qt::NoBrush);
    g.drawPath(sfc);
    arrowV(g, b.at(0.30, 0).x(), b.at(0, 0.54).y(), b.R.top(), s, bBright());
    arrowV(g, b.at(0.70, 0).x(), b.at(0, 0.56).y(), b.R.bottom(), s, orange());
  });
  reg("Untrim", [](QPainter& g, int s, const Box& b) {
    QPen d(stroke(), thin(s), Qt::DashLine);
    g.setPen(d);
    g.setBrush(Qt::NoBrush);
    g.drawRect(b.R.adjusted(0, b.H * 0.06, 0, -b.H * 0.06));
    g.setPen(Qt::NoPen);
    g.setBrush(bFront());
    g.drawEllipse(QRectF(b.at(0.14, 0.22), b.at(0.70, 0.78)));
    arrowH(g, b.C.y(), b.at(0.62, 0).x(), b.R.right(), s, bBright());
  });
  reg("Merge", [](QPainter& g, int s, const Box& b) {
    g.setPen(Qt::NoPen);
    g.setBrush(bFront());
    g.drawRect(QRectF(b.at(0.04, 0.24), b.at(0.96, 0.78)));
    QPen d(bTop(), thin(s), Qt::DashLine);
    g.setPen(d);
    g.drawLine(b.at(0.50, 0.24), b.at(0.50, 0.78));
    setStroke(g, stroke(), thin(s));
    g.setBrush(Qt::NoBrush);
    g.drawRect(QRectF(b.at(0.04, 0.24), b.at(0.96, 0.78)));
  });

  // ---- form ---------------------------------------------------------------------------------
  reg("Insert Edge", [](QPainter& g, int s, const Box& b) {
    cageQuad(g, b, s);
    setStroke(g, bBright(), lw(s));
    g.drawLine(b.at(0.35, 0.20), b.at(0.65, 0.76));
  });
  reg("Subdivide", [](QPainter& g, int s, const Box& b) {
    cageQuad(g, b, s);
    setStroke(g, bBright(), thin(s));
    g.drawLine(b.at(0.35, 0.20), b.at(0.65, 0.76));
    g.drawLine(b.at(0.23, 0.60), b.at(0.77, 0.36));
  });
  reg("Bridge", [](QPainter& g, int s, const Box& b) {
    setStroke(g, stroke(), thin(s));
    g.setBrush(Qt::NoBrush);
    g.drawRect(QRectF(b.at(0.0, 0.06), b.at(0.30, 0.36)));
    g.drawRect(QRectF(b.at(0.70, 0.64), b.at(1.0, 0.94)));
    QPolygonF tube;
    tube << b.at(0.30, 0.06) << b.at(1.0, 0.64) << b.at(0.70, 0.94) << b.at(0.0, 0.36);
    g.setPen(Qt::NoPen);
    g.setBrush(QColor(bFront().red(), bFront().green(), bFront().blue(), 170));
    g.drawPolygon(tube);
  });
  reg("Fill Hole", [](QPainter& g, int s, const Box& b) {
    QPolygonF hole;
    for (int i = 0; i < 6; ++i) {
      const double a = M_PI / 3 * i + 0.3;
      hole << QPointF(b.C.x() + b.W * 0.42 * std::cos(a), b.C.y() + b.H * 0.36 * std::sin(a));
    }
    g.setPen(Qt::NoPen);
    g.setBrush(bFront());
    g.drawPolygon(hole);
    setStroke(g, stroke(), thin(s));
    g.setBrush(Qt::NoBrush);
    g.drawPolygon(hole);
    for (const QPointF& p : hole) dot(g, p, b.W * 0.05, QColor(170, 225, 255));
  });
  for (int un = 0; un < 2; ++un)
    reg(un ? "UnCrease" : "Crease", [un](QPainter& g, int s, const Box& b) {
      cageQuad(g, b, s);
      setStroke(g, un ? bBright() : amber(), lw(s) + 1);
      if (un) {
        QPainterPath p;
        p.moveTo(b.at(0.08, 0.30));
        p.quadTo(b.at(0.40, 0.04), b.at(0.62, 0.10));
        g.setBrush(Qt::NoBrush);
        g.drawPath(p);
      } else {
        g.drawLine(b.at(0.08, 0.30), b.at(0.62, 0.10));
      }
    });
  reg("Flatten", [](QPainter& g, int s, const Box& b) {
    planeQuad(g, QRectF(b.at(0.0, 0.40), b.at(1.0, 0.96)), bFront(), s);
    for (int i = 0; i < 4; ++i) dot(g, b.at(0.18 + 0.22 * i, 0.62 + (i % 2) * 0.08), b.W * 0.06, QColor(170, 225, 255));
    arrowV(g, b.C.x(), b.R.top(), b.at(0, 0.40).y(), s, glyph());
  });
  reg("Weld Vertices", [](QPainter& g, int s, const Box& b) {
    dot(g, b.at(0.14, 0.50), b.W * 0.08, QColor(170, 225, 255));
    dot(g, b.at(0.86, 0.50), b.W * 0.08, QColor(170, 225, 255));
    arrowH(g, b.C.y(), b.at(0.22, 0).x(), b.at(0.42, 0).x(), s, bBright());
    arrowH(g, b.C.y(), b.at(0.78, 0).x(), b.at(0.58, 0).x(), s, bBright());
    dot(g, b.C, b.W * 0.07, bBright());
  });
  reg("UnWeld", [](QPainter& g, int s, const Box& b) {
    setStroke(g, stroke(), thin(s));
    g.drawLine(b.at(0.0, 0.40), b.at(0.44, 0.40));
    g.drawLine(b.at(0.56, 0.40), b.at(1.0, 0.40));
    setStroke(g, bBright(), lw(s));
    g.drawLine(b.at(0.10, 0.62), b.at(0.90, 0.62));
    g.drawLine(b.at(0.10, 0.80), b.at(0.90, 0.80));
  });
  reg("Bevel Edge", [](QPainter& g, int s, const Box& b) {
    QPolygonF body;
    body << b.at(0.04, 0.96) << b.at(0.04, 0.40) << b.at(0.40, 0.04) << b.at(0.96, 0.04) << b.at(0.96, 0.96);
    g.setPen(Qt::NoPen);
    g.setBrush(gFront());
    g.drawPolygon(body);
    setStroke(g, bBright(), lw(s) + 1);
    g.drawLine(b.at(0.04, 0.40), b.at(0.40, 0.04));
    setStroke(g, stroke(), thin(s));
    g.setBrush(Qt::NoBrush);
    g.drawPolygon(body);
  });
  reg("Insert Point", [](QPainter& g, int s, const Box& b) {
    setStroke(g, stroke(), lw(s));
    g.drawLine(b.at(0.04, 0.70), b.at(0.96, 0.30));
    dot(g, b.at(0.04, 0.70), b.W * 0.06, QColor(170, 225, 255));
    dot(g, b.at(0.96, 0.30), b.W * 0.06, QColor(170, 225, 255));
    dot(g, b.C, b.W * 0.09, bBright());
    plus(g, b.at(0.78, 0.82), b.W * 0.12, std::max(2.0, s * 0.09), greenHi());
  });
  for (int un = 0; un < 2; ++un)
    reg(un ? "UnFreeze" : "Freeze", [un](QPainter& g, int s, const Box& b) {
      setStroke(g, QColor(0x8F, 0xD3, 0xFF), lw(s));
      for (int i = 0; i < 3; ++i) {
        const double a = M_PI / 3 * i;
        const QPointF d(b.W * 0.40 * std::cos(a), b.H * 0.40 * std::sin(a));
        g.drawLine(b.C - d, b.C + d);
      }
      if (un) {
        setStroke(g, red(), lw(s));
        g.drawLine(b.at(0.06, 0.94), b.at(0.94, 0.06));
      }
    });
  reg("Straighten", [](QPainter& g, int s, const Box& b) {
    QPainterPath wave;
    wave.moveTo(b.at(0.0, 0.30));
    wave.cubicTo(b.at(0.30, 0.0), b.at(0.60, 0.60), b.at(1.0, 0.30));
    setStroke(g, stroke(), thin(s));
    g.setBrush(Qt::NoBrush);
    g.drawPath(wave);
    setStroke(g, bBright(), lw(s));
    g.drawLine(b.at(0.0, 0.80), b.at(1.0, 0.80));
    for (int i = 0; i < 3; ++i) dot(g, b.at(0.12 + 0.38 * i, 0.80), b.W * 0.05, QColor(170, 225, 255));
  });
  reg("Slide Edge", [](QPainter& g, int s, const Box& b) {
    cageQuad(g, b, s);
    setStroke(g, bBright(), lw(s));
    g.drawLine(b.at(0.35, 0.20), b.at(0.65, 0.76));
    arrowH(g, b.at(0, 0.48).y(), b.at(0.50, 0).x(), b.at(0.82, 0).x(), s, orange());
  });
  reg("Interpolate", [](QPainter& g, int s, const Box& b) {
    const QPointF ps[4] = {b.at(0.04, 0.80), b.at(0.32, 0.20), b.at(0.66, 0.70), b.at(0.96, 0.18)};
    setStroke(g, stroke(), thin(s));
    for (int i = 0; i < 3; ++i) g.drawLine(ps[i], ps[i + 1]);
    QPainterPath c;
    c.moveTo(ps[0]);
    c.cubicTo(b.at(0.14, 0.30), b.at(0.40, 0.04), ps[1]);
    c.cubicTo(b.at(0.50, 0.50), b.at(0.56, 0.86), ps[2]);
    c.cubicTo(b.at(0.80, 0.50), b.at(0.88, 0.20), ps[3]);
    setStroke(g, bBright(), lw(s));
    g.setBrush(Qt::NoBrush);
    g.drawPath(c);
    for (const QPointF& p : ps) dot(g, p, b.W * 0.05, QColor(170, 225, 255));
  });
  reg("Display Mode", [](QPainter& g, int s, const Box& b) {
    setStroke(g, stroke(), thin(s));
    g.setBrush(Qt::NoBrush);
    g.drawRect(QRectF(b.at(0.0, 0.10), b.at(0.62, 0.72)));
    g.setPen(Qt::NoPen);
    g.setBrush(bFront());
    g.drawRoundedRect(QRectF(b.at(0.34, 0.34), b.at(1.0, 0.96)), b.W * 0.16, b.H * 0.16);
  });
  reg("Smoothness", [](QPainter& g, int s, const Box& b) {
    QPolygonF poly;
    for (int i = 0; i < 6; ++i) {
      const double a = M_PI / 3 * i;
      poly << QPointF(b.C.x() + b.W * 0.44 * std::cos(a), b.C.y() + b.H * 0.44 * std::sin(a));
    }
    setStroke(g, stroke(), thin(s));
    g.setBrush(Qt::NoBrush);
    g.drawPolygon(poly);
    setStroke(g, bBright(), lw(s));
    g.drawEllipse(b.R.adjusted(b.W * 0.12, b.H * 0.12, -b.W * 0.12, -b.H * 0.12));
  });
}
