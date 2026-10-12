#include "SvgImport.hpp"

#include <QFile>
#include <QRegularExpression>
#include <QTransform>
#include <QXmlStreamReader>

#include <cmath>
#include <vector>

using fc::sketch::EntityId;

namespace {

double lengthIn(const QString& v, double viewport, bool& ok) {
  static const QRegularExpression re(R"(^\s*([-+0-9.eE]+)\s*([a-z%]*)\s*$)");
  const auto m = re.match(v);
  ok = m.hasMatch();
  if (!ok) return 0;
  const double n = m.captured(1).toDouble();
  const QString u = m.captured(2);
  if (u == "mm") return n;
  if (u == "cm") return n * 10;
  if (u == "in") return n * 25.4;
  if (u == "pt") return n * 25.4 / 72;
  if (u == "pc") return n * 25.4 / 6;
  if (u == "%") return viewport * n / 100;
  return n * 25.4 / 96;   // px and bare numbers
}

QTransform parseTransform(const QString& t) {
  QTransform out;
  static const QRegularExpression item(R"((matrix|translate|scale|rotate|skewX|skewY)\s*\(([^)]*)\))");
  auto it = item.globalMatch(t);
  while (it.hasNext()) {
    const auto m = it.next();
    QList<double> a;
    for (const QString& n : m.captured(2).split(QRegularExpression("[\\s,]+"), Qt::SkipEmptyParts)) a << n.toDouble();
    QTransform x;
    const QString f = m.captured(1);
    if (f == "matrix" && a.size() == 6) x = QTransform(a[0], a[1], a[2], a[3], a[4], a[5]);
    else if (f == "translate" && !a.isEmpty()) x.translate(a[0], a.size() > 1 ? a[1] : 0);
    else if (f == "scale" && !a.isEmpty()) x.scale(a[0], a.size() > 1 ? a[1] : a[0]);
    else if (f == "rotate" && !a.isEmpty()) {
      if (a.size() == 3) { x.translate(a[1], a[2]); x.rotate(a[0]); x.translate(-a[1], -a[2]); }
      else x.rotate(a[0]);
    } else if (f == "skewX" && !a.isEmpty()) x.shear(std::tan(a[0] * M_PI / 180), 0);
    else if (f == "skewY" && !a.isEmpty()) x.shear(0, std::tan(a[0] * M_PI / 180));
    // SVG lists apply right to left: "translate(..) scale(..)" scales first.
    out = x * out;
  }
  return out;
}

struct Emitter {
  fc::sketch::Sketch& s;
  QTransform t;           // element -> mm, y up
  std::vector<EntityId>& added;
  QPointF map(QPointF p) const { return t.map(p); }
  void line(QPointF a, QPointF b) {
    a = map(a); b = map(b);
    if (QLineF(a, b).length() > 1e-9) added.push_back(s.addLine(a.x(), a.y(), b.x(), b.y()));
  }
  void cubic(QPointF a, QPointF c1, QPointF c2, QPointF b) {
    // A clamped cubic with four poles IS the Bezier: exact.
    a = map(a); c1 = map(c1); c2 = map(c2); b = map(b);
    added.push_back(s.addSpline({{a.x(), a.y()}, {c1.x(), c1.y()}, {c2.x(), c2.y()}, {b.x(), b.y()}}));
  }
  void quad(QPointF a, QPointF c, QPointF b) {
    a = map(a); c = map(c); b = map(b);
    added.push_back(s.addSpline({{a.x(), a.y()}, {c.x(), c.y()}, {b.x(), b.y()}}));
  }
  // An elliptical arc in endpoint form (SVG 1.1 F.6.5), as cubics of at most
  // a quarter turn each.
  void arc(QPointF p0, double rx, double ry, double phiDeg, bool large, bool sweep, QPointF p1) {
    if (rx == 0 || ry == 0) { line(p0, p1); return; }
    rx = std::fabs(rx); ry = std::fabs(ry);
    const double phi = phiDeg * M_PI / 180, c = std::cos(phi), sn = std::sin(phi);
    const double dx = (p0.x() - p1.x()) / 2, dy = (p0.y() - p1.y()) / 2;
    const double x1 = c * dx + sn * dy, y1 = -sn * dx + c * dy;
    const double lam = (x1 * x1) / (rx * rx) + (y1 * y1) / (ry * ry);
    if (lam > 1) { rx *= std::sqrt(lam); ry *= std::sqrt(lam); }
    double num = rx * rx * ry * ry - rx * rx * y1 * y1 - ry * ry * x1 * x1;
    const double den = rx * rx * y1 * y1 + ry * ry * x1 * x1;
    double k = den > 0 ? std::sqrt(std::max(0.0, num / den)) : 0;
    if (large == sweep) k = -k;
    const double cxp = k * rx * y1 / ry, cyp = -k * ry * x1 / rx;
    const double cx = c * cxp - sn * cyp + (p0.x() + p1.x()) / 2;
    const double cy = sn * cxp + c * cyp + (p0.y() + p1.y()) / 2;
    auto ang = [](double ux, double uy, double vx, double vy) {
      return std::atan2(ux * vy - uy * vx, ux * vx + uy * vy);
    };
    const double t1 = ang(1, 0, (x1 - cxp) / rx, (y1 - cyp) / ry);
    double dt = ang((x1 - cxp) / rx, (y1 - cyp) / ry, (-x1 - cxp) / rx, (-y1 - cyp) / ry);
    if (!sweep && dt > 0) dt -= 2 * M_PI;
    if (sweep && dt < 0) dt += 2 * M_PI;
    const int n = std::max(1, int(std::ceil(std::fabs(dt) / (M_PI / 2) - 1e-9)));
    const double step = dt / n, kappa = 4.0 / 3 * std::tan(step / 4);
    auto pt = [&](double t) { return QPointF(cx + rx * std::cos(t) * c - ry * std::sin(t) * sn,
                                             cy + rx * std::cos(t) * sn + ry * std::sin(t) * c); };
    auto d = [&](double t) { return QPointF(-rx * std::sin(t) * c - ry * std::cos(t) * sn,
                                            -rx * std::sin(t) * sn + ry * std::cos(t) * c); };
    double t = t1;
    QPointF a = p0;
    for (int i = 0; i < n; ++i) {
      const double u = t + step;
      const QPointF b = i == n - 1 ? p1 : pt(u);
      cubic(a, a + d(t) * kappa, b - d(u) * kappa, b);
      a = b; t = u;
    }
  }
  void ellipse(double cx, double cy, double rx, double ry) {
    // Four arcs: correct under any transform, which a sketch ellipse is not.
    const QPointF r(cx + rx, cy), tp(cx, cy + ry), l(cx - rx, cy), b(cx, cy - ry);
    arc(r, rx, ry, 0, false, true, tp);
    arc(tp, rx, ry, 0, false, true, l);
    arc(l, rx, ry, 0, false, true, b);
    arc(b, rx, ry, 0, false, true, r);
  }

  void path(const QString& d) {
    static const QRegularExpression tok(R"([MmLlHhVvCcSsQqTtAaZz]|[-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?)");
    QStringList toks;
    auto it = tok.globalMatch(d);
    while (it.hasNext()) toks << it.next().captured(0);
    QPointF cur, start, lastCtrl;
    QChar cmd, prev;
    int i = 0;
    auto isCmd = [&](int k) { return k < toks.size() && toks[k].size() == 1 && toks[k][0].isLetter(); };
    auto nextNum = [&]() { return i < toks.size() ? toks[i++].toDouble() : 0.0; };
    while (i < toks.size()) {
      if (isCmd(i)) cmd = toks[i++][0];
      else if (cmd.isNull()) break;
      const bool rel = cmd.isLower();
      const QChar C = cmd.toUpper();
      auto P = [&](double x, double y) { return rel ? cur + QPointF(x, y) : QPointF(x, y); };
      if (C == 'Z') {
        line(cur, start);
        cur = start;
        prev = 'Z';
        continue;
      }
      if (C == 'M') {
        const double x = nextNum(), y = nextNum();
        cur = start = P(x, y);
        cmd = rel ? 'l' : 'L';     // further pairs are lines
        prev = 'M';
        continue;
      }
      if (C == 'L') { const double x = nextNum(), y = nextNum(); const QPointF p = P(x, y); line(cur, p); cur = p; }
      else if (C == 'H') { const double x = nextNum(); const QPointF p(rel ? cur.x() + x : x, cur.y()); line(cur, p); cur = p; }
      else if (C == 'V') { const double y = nextNum(); const QPointF p(cur.x(), rel ? cur.y() + y : y); line(cur, p); cur = p; }
      else if (C == 'C') {
        const double a = nextNum(), b = nextNum(), c = nextNum(), e = nextNum(), f = nextNum(), g = nextNum();
        const QPointF c1 = P(a, b), c2 = P(c, e), p = P(f, g);
        cubic(cur, c1, c2, p); lastCtrl = c2; cur = p;
      } else if (C == 'S') {
        const double c = nextNum(), e = nextNum(), f = nextNum(), g = nextNum();
        const QPointF c1 = (prev.toUpper() == 'C' || prev.toUpper() == 'S') ? cur * 2 - lastCtrl : cur;
        const QPointF c2 = P(c, e), p = P(f, g);
        cubic(cur, c1, c2, p); lastCtrl = c2; cur = p;
      } else if (C == 'Q') {
        const double a = nextNum(), b = nextNum(), f = nextNum(), g = nextNum();
        const QPointF c1 = P(a, b), p = P(f, g);
        quad(cur, c1, p); lastCtrl = c1; cur = p;
      } else if (C == 'T') {
        const double f = nextNum(), g = nextNum();
        const QPointF c1 = (prev.toUpper() == 'Q' || prev.toUpper() == 'T') ? cur * 2 - lastCtrl : cur;
        const QPointF p = P(f, g);
        quad(cur, c1, p); lastCtrl = c1; cur = p;
      } else if (C == 'A') {
        const double rx = nextNum(), ry = nextNum(), rot = nextNum();
        const bool large = nextNum() != 0, sweep = nextNum() != 0;
        const double x = nextNum(), y = nextNum();
        const QPointF p = P(x, y);
        arc(cur, rx, ry, rot, large, sweep, p);
        cur = p;
      } else {
        ++i;   // not understood: skip a number and resynchronise
      }
      prev = cmd;
    }
  }
};

QList<QPointF> pointsOf(const QString& v) {
  QList<QPointF> out;
  QList<double> n;
  for (const QString& t : v.split(QRegularExpression("[\\s,]+"), Qt::SkipEmptyParts)) n << t.toDouble();
  for (int i = 0; i + 1 < n.size(); i += 2) out << QPointF(n[i], n[i + 1]);
  return out;
}

}  // namespace

fc::DrawingImport importSVG(fc::sketch::Sketch& s, const QString& path, double dx, double dy) {
  fc::DrawingImport rep;
  QFile f(path);
  if (!f.open(QIODevice::ReadOnly)) { rep.error = "cannot open " + path.toStdString(); return rep; }
  QXmlStreamReader xml(&f);
  std::vector<EntityId> added;
  std::vector<QTransform> stack;
  QTransform root;            // user units -> mm, y up
  bool seenRoot = false;
  int defs = 0;
  while (!xml.atEnd()) {
    xml.readNext();
    if (xml.isEndElement()) {
      if (xml.name() == u"defs" || xml.name() == u"clipPath" || xml.name() == u"mask" || xml.name() == u"symbol") --defs;
      if (!stack.empty()) stack.pop_back();
      continue;
    }
    if (!xml.isStartElement()) continue;
    const auto a = xml.attributes();
    const QString name = xml.name().toString();
    if (name == "defs" || name == "clipPath" || name == "mask" || name == "symbol") ++defs;
    if (!seenRoot && name == "svg") {
      seenRoot = true;
      // Real size: width/height with units over the viewBox; otherwise px.
      const QStringList vb = a.value("viewBox").toString().split(QRegularExpression("[\\s,]+"), Qt::SkipEmptyParts);
      bool okW = false, okH = false;
      const double wmm = lengthIn(a.value("width").toString(), 0, okW);
      const double hmm = lengthIn(a.value("height").toString(), 0, okH);
      double sx = 25.4 / 96, sy = 25.4 / 96, ox = 0, oy = 0, hUser = 0;
      if (vb.size() == 4) {
        ox = vb[0].toDouble(); oy = vb[1].toDouble();
        const double vw = vb[2].toDouble(), vh = vb[3].toDouble();
        hUser = vh;
        if (okW && vw > 0) sx = wmm / vw;
        if (okH && vh > 0) sy = hmm / vh;
        if (okW && !okH) sy = sx;
        if (okH && !okW) sx = sy;
      } else if (okH) {
        hUser = hmm / sy;
      }
      // Flip y about the drawing's height, so the drawing sits above the
      // origin as it looked, not below it upside down.
      root = QTransform().translate(-ox, -oy) * QTransform(sx, 0, 0, -sy, dx, dy + hUser * sy);
      stack.push_back(QTransform());
      continue;
    }
    QTransform here = parseTransform(a.value("transform").toString());
    here = here * (stack.empty() ? QTransform() : stack.back());
    stack.push_back(here);
    if (defs > 0) continue;
    Emitter em{s, here * root, added};
    auto num = [&](const char* k, double d = 0) {
      const QString v = a.value(k).toString();
      return v.isEmpty() ? d : v.toDouble();
    };
    const std::size_t before = added.size();
    if (name == "path") em.path(a.value("d").toString());
    else if (name == "line") em.line({num("x1"), num("y1")}, {num("x2"), num("y2")});
    else if (name == "rect") {
      const double x = num("x"), y = num("y"), w = num("width"), h = num("height");
      double rx = num("rx", -1), ry = num("ry", -1);
      if (rx < 0) rx = ry < 0 ? 0 : ry;
      if (ry < 0) ry = rx;
      rx = std::min(rx, w / 2); ry = std::min(ry, h / 2);
      if (rx <= 0) {
        em.line({x, y}, {x + w, y}); em.line({x + w, y}, {x + w, y + h});
        em.line({x + w, y + h}, {x, y + h}); em.line({x, y + h}, {x, y});
      } else {
        em.line({x + rx, y}, {x + w - rx, y});
        em.arc({x + w - rx, y}, rx, ry, 0, false, true, {x + w, y + ry});
        em.line({x + w, y + ry}, {x + w, y + h - ry});
        em.arc({x + w, y + h - ry}, rx, ry, 0, false, true, {x + w - rx, y + h});
        em.line({x + w - rx, y + h}, {x + rx, y + h});
        em.arc({x + rx, y + h}, rx, ry, 0, false, true, {x, y + h - ry});
        em.line({x, y + h - ry}, {x, y + ry});
        em.arc({x, y + ry}, rx, ry, 0, false, true, {x + rx, y});
      }
    } else if (name == "circle") {
      const QTransform t = here * root;
      const double r = num("r");
      // A circle under a similarity stays a circle: keep it one, so it can
      // be dimensioned by its diameter.
      const bool similar = std::fabs(t.m12() + t.m21()) < 1e-9 * (1 + std::fabs(t.m11())) &&
                           std::fabs(std::fabs(t.m11()) - std::fabs(t.m22())) < 1e-9 * (1 + std::fabs(t.m11())) &&
                           std::fabs(t.m12()) < 1e-12;
      if (similar && r > 0) {
        const QPointF c = t.map(QPointF(num("cx"), num("cy")));
        added.push_back(s.addCircle(c.x(), c.y(), r * std::fabs(t.m11())));
      } else em.ellipse(num("cx"), num("cy"), r, r);
    } else if (name == "ellipse") em.ellipse(num("cx"), num("cy"), num("rx"), num("ry"));
    else if (name == "polyline" || name == "polygon") {
      const auto pts = pointsOf(a.value("points").toString());
      for (int i = 0; i + 1 < pts.size(); ++i) em.line(pts[i], pts[i + 1]);
      if (name == "polygon" && pts.size() > 2) em.line(pts.back(), pts.front());
    } else if (name != "g" && name != "svg" && name != "title" && name != "desc" && name != "metadata" &&
               name != "style" && name != "use" && name != "image" && name != "text" && name != "tspan") {
      rep.skipped++;
    }
    (void)before;
  }
  if (xml.hasError() && added.empty()) { rep.error = xml.errorString().toStdString(); return rep; }
  rep.entities = int(added.size());
  double ext = 1;
  for (const auto& e : s.entities())
    for (const auto& p : fc::polylineOf(s, e.id)) ext = std::max({ext, std::fabs(p.first), std::fabs(p.second)});
  rep.joined = fc::joinEnds(s, added, std::max(1e-6, ext * 1e-7));
  rep.ok = rep.entities > 0;
  if (!rep.ok) rep.error = "no outlines found in the drawing";
  return rep;
}
