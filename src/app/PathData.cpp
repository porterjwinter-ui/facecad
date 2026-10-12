#include "PathData.hpp"

#include <QPointF>
#include <QtMath>

#include <cmath>

namespace pathdata {
namespace {

struct Reader {
  const QString& s;
  int i = 0;
  bool bad = false;

  explicit Reader(const QString& str) : s(str) {}

  void skip() {
    while (i < s.size() && (s[i].isSpace() || s[i] == QLatin1Char(','))) ++i;
  }
  bool atEnd() { skip(); return i >= s.size(); }
  bool nextIsNumber() {
    skip();
    if (i >= s.size()) return false;
    const QChar c = s[i];
    return c.isDigit() || c == QLatin1Char('-') || c == QLatin1Char('+') || c == QLatin1Char('.');
  }
  // One number. The grammar lets numbers abut: "1.5.5" is 1.5 then .5, and
  // "-1-2" is -1 then -2, so the scan stops at a second '.' or a new sign.
  double number() {
    skip();
    const int start = i;
    if (i < s.size() && (s[i] == QLatin1Char('-') || s[i] == QLatin1Char('+'))) ++i;
    bool dot = false, digits = false;
    while (i < s.size()) {
      const QChar c = s[i];
      if (c.isDigit()) { digits = true; ++i; }
      else if (c == QLatin1Char('.') && !dot) { dot = true; ++i; }
      else break;
    }
    if (digits && i < s.size() && (s[i] == QLatin1Char('e') || s[i] == QLatin1Char('E'))) {
      int j = i + 1;
      if (j < s.size() && (s[j] == QLatin1Char('-') || s[j] == QLatin1Char('+'))) ++j;
      if (j < s.size() && s[j].isDigit()) {
        while (j < s.size() && s[j].isDigit()) ++j;
        i = j;
      }
    }
    if (!digits) { bad = true; return 0; }
    return QStringView(s).mid(start, i - start).toDouble();
  }
  // An arc flag is a single character, 0 or 1, and need not be separated from
  // what follows: "a1 1 0 011 1" carries flags 0 and 1 and then x = 1.
  bool flag() {
    skip();
    if (i >= s.size() || (s[i] != QLatin1Char('0') && s[i] != QLatin1Char('1'))) { bad = true; return false; }
    return s[i++] == QLatin1Char('1');
  }
};

// An elliptical arc from the current point to `to`, as cubic Beziers. This is
// the endpoint-to-centre conversion from the SVG implementation notes (F.6.5),
// followed by splitting the sweep into segments of at most a quarter turn.
void arcTo(QPainterPath& p, double rx, double ry, double xAxisRotationDeg,
           bool largeArc, bool sweep, QPointF to) {
  const QPointF from = p.currentPosition();
  if (from == to) return;
  rx = std::fabs(rx);
  ry = std::fabs(ry);
  if (rx < 1e-12 || ry < 1e-12) { p.lineTo(to); return; }

  const double phi = qDegreesToRadians(xAxisRotationDeg);
  const double cosPhi = std::cos(phi), sinPhi = std::sin(phi);
  const double dx2 = (from.x() - to.x()) / 2.0, dy2 = (from.y() - to.y()) / 2.0;
  const double x1p = cosPhi * dx2 + sinPhi * dy2;
  const double y1p = -sinPhi * dx2 + cosPhi * dy2;

  // Radii too small to span the endpoints are scaled up until they just do.
  const double lambda = (x1p * x1p) / (rx * rx) + (y1p * y1p) / (ry * ry);
  if (lambda > 1.0) { const double k = std::sqrt(lambda); rx *= k; ry *= k; }

  const double rx2 = rx * rx, ry2 = ry * ry;
  const double num = rx2 * ry2 - rx2 * y1p * y1p - ry2 * x1p * x1p;
  const double den = rx2 * y1p * y1p + ry2 * x1p * x1p;
  double coef = den > 0 ? std::sqrt(std::max(0.0, num / den)) : 0.0;
  if (largeArc == sweep) coef = -coef;
  const double cxp = coef * (rx * y1p / ry);
  const double cyp = coef * -(ry * x1p / rx);
  const double cx = cosPhi * cxp - sinPhi * cyp + (from.x() + to.x()) / 2.0;
  const double cy = sinPhi * cxp + cosPhi * cyp + (from.y() + to.y()) / 2.0;

  auto angle = [](double ux, double uy, double vx, double vy) {
    const double dot = ux * vx + uy * vy;
    const double len = std::hypot(ux, uy) * std::hypot(vx, vy);
    double a = std::acos(std::clamp(len > 0 ? dot / len : 1.0, -1.0, 1.0));
    if (ux * vy - uy * vx < 0) a = -a;
    return a;
  };
  const double theta1 = angle(1, 0, (x1p - cxp) / rx, (y1p - cyp) / ry);
  double dtheta = angle((x1p - cxp) / rx, (y1p - cyp) / ry,
                        (-x1p - cxp) / rx, (-y1p - cyp) / ry);
  if (!sweep && dtheta > 0) dtheta -= 2 * M_PI;
  else if (sweep && dtheta < 0) dtheta += 2 * M_PI;

  const int segments = std::max(1, int(std::ceil(std::fabs(dtheta) / (M_PI / 2) - 1e-9)));
  const double delta = dtheta / segments;
  const double t = 4.0 / 3.0 * std::tan(delta / 4.0);
  auto point = [&](double a, double ex, double ey) {
    // (ex, ey) on the unit circle frame -> the rotated ellipse.
    const double x = rx * ex, y = ry * ey;
    (void)a;
    return QPointF(cosPhi * x - sinPhi * y + cx, sinPhi * x + cosPhi * y + cy);
  };
  double a0 = theta1;
  for (int k = 0; k < segments; ++k) {
    const double a1 = a0 + delta;
    const double c0 = std::cos(a0), s0 = std::sin(a0);
    const double c1 = std::cos(a1), s1 = std::sin(a1);
    const QPointF q1 = point(a0, c0 - t * s0, s0 + t * c0);
    const QPointF q2 = point(a1, c1 + t * s1, s1 - t * c1);
    const QPointF e = (k == segments - 1) ? to : point(a1, c1, s1);
    p.cubicTo(q1, q2, e);
    a0 = a1;
  }
}

}  // namespace

QPainterPath parse(const QString& d, bool* ok) {
  QPainterPath p;
  Reader r(d);
  QChar cmd;                       // the command in force
  QPointF cur(0, 0), start(0, 0);
  QPointF lastCtrl;                // for S and T reflection
  QChar lastCmd;
  bool good = true;

  while (!r.atEnd()) {
    const QChar c = d[r.i];
    if (c.isLetter()) { cmd = c; ++r.i; }
    else if (cmd.isNull()) { good = false; break; }
    // A coordinate pair after M is an implicit L (and after m, an implicit l).
    else if (cmd == QLatin1Char('M')) cmd = QLatin1Char('L');
    else if (cmd == QLatin1Char('m')) cmd = QLatin1Char('l');

    const bool rel = cmd.isLower();
    const QChar u = cmd.toUpper();
    auto pt = [&]() {
      const double x = r.number(), y = r.number();
      return rel ? QPointF(cur.x() + x, cur.y() + y) : QPointF(x, y);
    };

    if (u == QLatin1Char('Z')) {
      p.closeSubpath();
      cur = start;
    } else if (u == QLatin1Char('M')) {
      cur = pt(); start = cur;
      p.moveTo(cur);
    } else if (u == QLatin1Char('L')) {
      cur = pt(); p.lineTo(cur);
    } else if (u == QLatin1Char('H')) {
      const double x = r.number();
      cur.setX(rel ? cur.x() + x : x); p.lineTo(cur);
    } else if (u == QLatin1Char('V')) {
      const double y = r.number();
      cur.setY(rel ? cur.y() + y : y); p.lineTo(cur);
    } else if (u == QLatin1Char('C')) {
      const QPointF c1 = pt(), c2 = pt(), e = pt();
      p.cubicTo(c1, c2, e); lastCtrl = c2; cur = e;
    } else if (u == QLatin1Char('S')) {
      const bool smooth = lastCmd.toUpper() == QLatin1Char('C') || lastCmd.toUpper() == QLatin1Char('S');
      const QPointF c1 = smooth ? 2 * cur - lastCtrl : cur;
      const QPointF c2 = pt(), e = pt();
      p.cubicTo(c1, c2, e); lastCtrl = c2; cur = e;
    } else if (u == QLatin1Char('Q')) {
      const QPointF c1 = pt(), e = pt();
      p.quadTo(c1, e); lastCtrl = c1; cur = e;
    } else if (u == QLatin1Char('T')) {
      const bool smooth = lastCmd.toUpper() == QLatin1Char('Q') || lastCmd.toUpper() == QLatin1Char('T');
      const QPointF c1 = smooth ? 2 * cur - lastCtrl : cur;
      const QPointF e = pt();
      p.quadTo(c1, e); lastCtrl = c1; cur = e;
    } else if (u == QLatin1Char('A')) {
      const double rx = r.number(), ry = r.number(), rot = r.number();
      const bool large = r.flag(), sweep = r.flag();
      const QPointF e = pt();
      if (!r.bad) arcTo(p, rx, ry, rot, large, sweep, e);
      cur = e;
    } else {
      good = false;
      break;
    }
    if (r.bad) { good = false; break; }
    lastCmd = cmd;
  }
  if (ok) *ok = good && !r.bad;
  return p;
}

}  // namespace pathdata
