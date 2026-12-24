#include "SketchPainter.hpp"
#include <set>
#include "Form.hpp"

#include "Refs.hpp"
#include "SketchSession.hpp"
#include "Icons.hpp"
#include "SketchShape.hpp"
#include "Theme.hpp"
#include "Units.hpp"
#include "ValueEditor.hpp"
#include "Viewport.hpp"

#include <QDateTime>
#include <QFontMetricsF>
#include <QPainter>
#include <QPainterPathStroker>

#include <BRepAdaptor_Curve.hxx>
#include <BRepTools_WireExplorer.hxx>
#include <TopoDS.hxx>

#include <algorithm>
#include <cmath>

using fc::sketch::Constraint;
using fc::sketch::ConstraintId;
using fc::sketch::ConstraintType;
using fc::sketch::Entity;
using fc::sketch::EntityId;
using fc::sketch::GeomType;

namespace {

constexpr double kHandle   = 3.2;    // radius of a point handle, px
constexpr double kHandleHi = 5.0;    // under the cursor
constexpr double kArrow    = 9.0;    // arrowhead length, px
constexpr double kDimGap   = 30.0;   // default offset of a dimension line, px

QColor withAlpha(QColor c, int a) { c.setAlpha(a); return c; }


QPainterPath pathOf(const std::vector<QPointF>& pts, bool closed) {
  QPainterPath path;
  if (pts.empty()) return path;
  // NaN separates loops (a line of text is many of them).
  bool pen = false;
  for (const QPointF& q : pts) {
    if (std::isnan(q.x())) { if (pen && closed) path.closeSubpath(); pen = false; continue; }
    if (!pen) { path.moveTo(q); pen = true; } else path.lineTo(q);
  }
  if (closed) path.closeSubpath();
  return path;
}

QPointF unit(QPointF v) {
  const double l = std::hypot(v.x(), v.y());
  return l > 1e-12 ? v / l : QPointF(1, 0);
}
QPointF perp(QPointF v) { return QPointF(-v.y(), v.x()); }

void arrowHead(QPainter& p, QPointF tip, QPointF dir, const QColor& c) {
  dir = unit(dir);
  const QPointF n = perp(dir);
  QPolygonF tri;
  tri << tip << tip - dir * kArrow + n * (kArrow * 0.32) << tip - dir * kArrow - n * (kArrow * 0.32);
  p.save();
  p.setPen(Qt::NoPen);
  p.setBrush(c);
  p.drawPolygon(tri);
  p.restore();
}

std::uint64_t stampOf(const fc::sketch::Sketch& s) {
  std::uint64_t h = 1469598103934665603ull;
  auto mix = [&](std::uint64_t v) { h ^= v; h *= 1099511628211ull; };
  for (const auto& e : s.entities()) {
    mix(e.id); mix(std::uint64_t(e.type)); mix(e.construction ? 1 : 0);
    if (e.type == GeomType::Text) {
      mix(std::hash<std::string>{}(e.text + '\x1f' + e.font));
      std::uint64_t b[2]; std::memcpy(&b[0], &e.textHeight, 8); std::memcpy(&b[1], &e.textAngle, 8);
      mix(b[0]); mix(b[1]); mix(e.bold * 2 + e.italic); mix(e.textAlign * 2 + e.textFlip); mix(e.textPath);
      // In a box: which lines, and where in it. (Where the lines are is in
      // their own numbers, below.)
      mix(std::uint64_t(e.textVAlign) + 16 * e.textBox.size());
      for (auto line : e.textBox) mix(line);
    }
    for (int ix : e.params) {
      const double v = s.paramAt(ix);
      std::uint64_t bits; std::memcpy(&bits, &v, sizeof bits);
      mix(bits);
    }
  }
  return h;
}

QString formatValue(const Constraint& c) {
  const double v = fc::sketch::Sketch::toUser(c);
  if (c.type == ConstraintType::Angle) return QString::number(v, 'f', 1) + QChar(0x00B0);
  QString t = QString::number(std::fabs(units::show(v)), 'f', units::places());
  // "12.50" reads as noise beside "12.5".
  while (t.contains('.') && (t.endsWith('0') || t.endsWith('.'))) { const bool dot = t.endsWith('.'); t.chop(1); if (dot) break; }
  if (c.type == ConstraintType::Diameter) t.prepend(QChar(0x2300) + QString(" "));
  else if (c.type == ConstraintType::Radius) t.prepend("R ");
  return t;
}

}  // namespace

std::vector<QPointF> sampleEntity(const fc::sketch::Sketch& s, const Entity& e) {
  std::vector<QPointF> out;
  switch (e.type) {
    case GeomType::Point: break;
    case GeomType::Line: {
      double x1, y1, x2, y2;
      if (s.lineOf(e.id, x1, y1, x2, y2)) { out.emplace_back(x1, y1); out.emplace_back(x2, y2); }
      break;
    }
    case GeomType::Circle: {
      double cx, cy, r;
      if (!s.circleOf(e.id, cx, cy, r) || r < 1e-9) break;
      const int n = 96;
      for (int i = 0; i <= n; ++i) {
        const double a = 2 * M_PI * i / n;
        out.emplace_back(cx + r * std::cos(a), cy + r * std::sin(a));
      }
      break;
    }
    case GeomType::Arc: {
      double cx, cy, sx, sy, ex, ey;
      if (!s.pointAt(e.id, 2, cx, cy) || !s.pointAt(e.id, 0, sx, sy) || !s.pointAt(e.id, 1, ex, ey)) break;
      const double r = std::hypot(sx - cx, sy - cy);
      if (r < 1e-9) break;
      const double a0 = std::atan2(sy - cy, sx - cx);
      double a1 = std::atan2(ey - cy, ex - cx);
      while (a1 <= a0) a1 += 2 * M_PI;
      const int n = std::max(8, int(48 * (a1 - a0) / M_PI));
      for (int i = 0; i <= n; ++i) {
        const double a = a0 + (a1 - a0) * i / n;
        out.emplace_back(cx + r * std::cos(a), cy + r * std::sin(a));
      }
      break;
    }
    case GeomType::Ellipse: {
      double cx, cy, radMaj, radMin, ang;
      if (!s.ellipseOf(e.id, cx, cy, radMaj, radMin, ang)) break;
      const int n = 96;
      for (int i = 0; i <= n; ++i) {
        const double t = 2 * M_PI * i / n;
        out.emplace_back(cx + radMaj * std::cos(t) * std::cos(ang) - radMin * std::sin(t) * std::sin(ang),
                         cy + radMaj * std::cos(t) * std::sin(ang) + radMin * std::sin(t) * std::cos(ang));
      }
      break;
    }
    case GeomType::Text: {
      for (const auto& loop : fc::textOutlines(s, e.id)) {
        if (!out.empty()) out.emplace_back(std::nan(""), std::nan(""));
        for (const auto& q : loop) out.emplace_back(q.first, q.second);
      }
      break;
    }
    case GeomType::BSpline: {
      std::vector<std::pair<double,double>> poles;
      if (!s.splinePoles(e.id, poles) || poles.size() < 2) break;
      const int n = 16 * int(poles.size());
      for (int i = 0; i <= n; ++i) {
        double x, y;
        if (s.splinePoint(e.id, double(i) / n, x, y)) out.emplace_back(x, y);
      }
      break;
    }
  }
  return out;
}

double SketchPainter::Map::scale() const { return std::hypot(eu.x(), eu.y()); }

SketchPainter::Map SketchPainter::mapFor(const Viewport& vp, const SketchPlane& pl) const {
  // Orthographic, so the plane maps to the screen affinely: three projected
  // points give the whole map. The unit vectors are measured over a long
  // baseline so the result is exact to well under a pixel.
  const double L = 1000.0;
  Map m;
  m.o = vp.toScreen(pl.to3d(0, 0));
  if (vp.perspectiveActive()) {
    // Local slopes only, for sizes and directions; points are projected.
    const double l = std::max(vp.pixelSize() * 50, 1e-6);
    m.eu = (vp.toScreen(pl.to3d(l, 0)) - m.o) / l;
    m.ev = (vp.toScreen(pl.to3d(0, l)) - m.o) / l;
    m.vp = &vp;
    m.pl = pl;
    return m;
  }
  m.eu = (vp.toScreen(pl.to3d(L, 0)) - m.o) / L;
  m.ev = (vp.toScreen(pl.to3d(0, L)) - m.o) / L;
  return m;
}

QPointF SketchPainter::Map::project(double u, double v) const { return vp->toScreen(pl.to3d(u, v)); }

const std::vector<SketchPainter::Loop>& SketchPainter::loopsOf(fc::FeatureId id,
                                                               const fc::sketch::Sketch& s) {
  LoopCache& c = myLoops[id];
  const std::uint64_t stamp = stampOf(s);
  if (c.stamp == stamp && stamp != 0) return c.loops;
  c.stamp = stamp;
  c.loops.clear();
  auto wireToPoly = [](const TopoDS_Wire& w) {
    std::vector<QPointF> poly;
    try {
      for (BRepTools_WireExplorer ex(w); ex.More(); ex.Next()) {
        BRepAdaptor_Curve cu(ex.Current());
        const bool rev = ex.Current().Orientation() == TopAbs_REVERSED;
        const double f = cu.FirstParameter(), l = cu.LastParameter();
        const int n = cu.GetType() == GeomAbs_Line ? 1 : 32;
        for (int i = 0; i < n; ++i) {
          const double t = rev ? l - (l - f) * i / n : f + (l - f) * i / n;
          const gp_Pnt q = cu.Value(t);
          poly.emplace_back(q.X(), q.Y());
        }
      }
    } catch (const Standard_Failure&) { poly.clear(); }
    return poly;
  };
  try {
    // On the default plane the wires come back in the sketch's own (u, v).
    int index = 0;
    for (const fc::Profile& pr : fc::profilesOf(s)) {
      Loop lp;
      // Its place in the kernel's list, which is what a pick of it says. (It
      // was counted off here instead, so one region too small to draw moved
      // every later pick on to the region after the one clicked.)
      lp.index = index++;
      lp.text = pr.textOwner;
      lp.outer = wireToPoly(pr.wire);
      for (const auto& in : pr.inner) lp.holes.push_back(wireToPoly(in));
      if (lp.outer.size() >= 3) c.loops.push_back(std::move(lp));
    }
  } catch (const Standard_Failure&) {}
  return c.loops;
}

// ---------------------------------------------------------------------------

void SketchPainter::paint(QPainter& p, const Scene& sc) {
  myStats = Stats{};
  myDimBoxes.clear();
  myProfiles.clear();
  mySketches.clear();
  myCurves.clear();
  myCageVerts.clear();
  myCageEdges.clear();
  if (!sc.vp || !sc.doc) return;
  p.save();
  p.setRenderHint(QPainter::Antialiasing, true);
  p.setRenderHint(QPainter::TextAntialiasing, true);

  const bool editing = sc.session && sc.session->active();
  const fc::FeatureId active = editing ? sc.session->sketchFeature() : 0;

  for (const auto& f : sc.doc->features()) {
    if (f.kind != fc::FeatureKind::Sketch || !f.sketch || f.id == active) continue;
    if (std::find(sc.visible.begin(), sc.visible.end(), f.id) == sc.visible.end()) continue;
    paintFinished(p, sc, f);
  }
  paintCages(p, sc);
  if (editing) paintActive(p, sc);
  p.restore();
}

void SketchPainter::paintFinished(QPainter& p, const Scene& sc, const fc::Feature& f) {
  const gp_Pln pln = sc.doc->sketchPlane(f.id);
  SketchPlane pl;
  pl.origin = pln.Location();
  pl.normal = pln.Axis().Direction();
  pl.xdir   = pln.Position().XDirection();
  const Map m = mapFor(*sc.vp, pl);
  const fc::sketch::Sketch& s = *f.sketch;
  myStats.finishedSketches++;

  // While something is being edited the others step back, so the eye stays on
  // the sketch in hand.
  const bool dimmed = sc.session && sc.session->active();

  // Closed profiles, shaded: the thing an Extrude will pick up. A letter is
  // one by itself, and lights with its whole text when the text is what is
  // picked or pointed at.
  for (const Loop& lp : loopsOf(f.id, s)) {
    QPainterPath path;
    std::vector<QPointF> pts;
    for (const QPointF& q : lp.outer) pts.push_back(m.at(q));
    path.addPath(pathOf(pts, true));
    for (const auto& hole : lp.holes) {
      std::vector<QPointF> hp;
      for (const QPointF& q : hole) hp.push_back(m.at(q));
      path.addPath(pathOf(hp, true));
    }
    path.setFillRule(Qt::OddEvenFill);
    const fc::ElementKey key = refs::profile(f.id, lp.index);
    const fc::ElementKey whole = lp.text ? refs::text(f.id, lp.text) : fc::ElementKey();
    auto picked = [&](const fc::ElementKey& k) {
      return sc.selected && std::find(sc.selected->begin(), sc.selected->end(), k) != sc.selected->end();
    };
    const bool sel = picked(key) || (lp.text && picked(whole));
    const bool hov = sc.hasHover && (sc.hover == key || (lp.text && sc.hover == whole));
    QColor fill = QColor(theme::kAccent);
    fill.setAlpha(sel ? 120 : hov ? 80 : dimmed ? 10 : 34);
    p.fillPath(path, fill);
    if (sel || hov) {
      p.setPen(QPen(withAlpha(QColor(theme::kAccentHi), sel ? 255 : 190), sel ? 2.2 : 1.6));
      p.setBrush(Qt::NoBrush);
      p.drawPath(path);
    }
    myProfiles.push_back({key, path, whole});
    myStats.profiles++;
  }

  QPainterPath all;
  const fc::ElementKey whole = refs::sketch(f.id);
  const bool sel = sc.selected &&
      std::find(sc.selected->begin(), sc.selected->end(), whole) != sc.selected->end();
  const bool hov = sc.hasHover && sc.hover == whole;
  for (const Entity& e : s.entities()) {
    if (e.type == GeomType::Point) {
      // The sketch's own origin, where something was constrained to it, is
      // not a point anybody drew: no dot is left behind for it.
      if (e.projected == "origin") continue;
      // A sketch point, as a dot you can pick: where a hole goes.
      double u, v;
      if (!s.pointAt(e.id, 0, u, v)) continue;
      const fc::ElementKey ck = refs::curve(f.id, e.id);
      const bool csel = sc.selected && std::find(sc.selected->begin(), sc.selected->end(), ck) != sc.selected->end();
      const bool chov = sc.hasHover && sc.hover == ck;
      const QPointF at = m.at(u, v);
      QPainterPath dot;
      dot.addEllipse(at, 5, 5);
      myCurves.push_back({ck, dot});
      p.setPen(QPen(QColor(theme::kSurface), 1));
      p.setBrush(csel ? theme::selected() : chov ? QColor(theme::kAccentHi) : QColor(dimmed ? theme::kTextFaint : theme::kTextDim));
      p.drawEllipse(at, csel || chov ? 4.0 : 3.0, csel || chov ? 4.0 : 3.0);
      continue;
    }
    const auto uv = sampleEntity(s, e);
    if (uv.size() < 2) continue;
    std::vector<QPointF> pts;
    for (const QPointF& q : uv) pts.push_back(m.at(q));
    const QPainterPath path = pathOf(pts, false);
    const fc::ElementKey ck = refs::curve(f.id, e.id);
    const bool csel = sc.selected && std::find(sc.selected->begin(), sc.selected->end(), ck) != sc.selected->end();
    const bool chov = sc.hasHover && sc.hover == ck;
    QColor c = e.construction ? theme::sketchConstruction() : QColor(theme::kTextDim);
    c.setAlpha(dimmed ? 70 : 220);
    if (sel || hov || csel || chov) c = csel ? theme::selected() : QColor(theme::kAccentHi);
    QPen pen(c, (sel || csel ? 2.6 : hov || chov ? 2.2 : 1.3));
    myCurves.push_back({ck, path});
    if (e.construction) pen.setStyle(Qt::DashLine);
    p.setPen(pen);
    p.setBrush(Qt::NoBrush);
    p.drawPath(path);
    all.addPath(path);
    myStats.curves++;
  }
  mySketches.push_back({f.id, all});
}

void SketchPainter::paintGrid(QPainter& p, const Scene& sc, const Map& m, const SketchPlane& pl) {
  const double s = m.scale();
  if (s < 1e-9) return;
  // A step that keeps minor lines at least 14 px apart: 1, 2 or 5 times a
  // power of ten, so the grid always reads in round numbers.
  double step = 1.0;
  const double want = 14.0 / s;
  if (myGridStep > 0) {
    // A fixed step; when it is too fine to see, every fifth, 25th... line.
    step = myGridStep;
    while (step < want * 0.5) step *= 5;
  } else {
    // In the design's unit, so an inch grid is in round inches.
    const double k = fc::sketch::lengthUnit();
    const double mag = std::pow(10.0, std::floor(std::log10(want / k)));
    for (double f : {1.0, 2.0, 5.0, 10.0}) { step = f * mag * k; if (step >= want) break; }
  }
  myDrawnStep = step;

  // The visible extent of the plane, from the four corners of the canvas.
  double u0 = 1e30, u1 = -1e30, v0 = 1e30, v1 = -1e30;
  const QSizeF sz = sc.vp->size();
  for (const QPointF& c : {QPointF(0, 0), QPointF(sz.width(), 0), QPointF(0, sz.height()),
                           QPointF(sz.width(), sz.height())}) {
    double u, v;
    if (!sc.vp->screenToPlane(c.x(), c.y(), pl, u, v)) return;
    u0 = std::min(u0, u); u1 = std::max(u1, u);
    v0 = std::min(v0, v); v1 = std::max(v1, v);
  }
  const int iu0 = int(std::floor(u0 / step)), iu1 = int(std::ceil(u1 / step));
  const int iv0 = int(std::floor(v0 / step)), iv1 = int(std::ceil(v1 / step));
  if (iu1 - iu0 > 400 || iv1 - iv0 > 400) return;

  const QColor minor = withAlpha(QColor(myLight ? "#000000" : "#ffffff"), myLight ? 16 : 14);
  const QColor major = withAlpha(QColor(myLight ? "#000000" : "#ffffff"), myLight ? 38 : 34);
  if (myGrid) {
    for (int i = iu0; i <= iu1; ++i) {
      p.setPen(QPen(i % 5 == 0 ? major : minor, 1));
      p.drawLine(m.at(i * step, v0), m.at(i * step, v1));
      myStats.gridLines++;
    }
    for (int i = iv0; i <= iv1; ++i) {
      p.setPen(QPen(i % 5 == 0 ? major : minor, 1));
      p.drawLine(m.at(u0, i * step), m.at(u1, i * step));
      myStats.gridLines++;
    }
  }
  // The sketch's own axes and origin: most of what tells you which plane you
  // are on and which way is up.
  p.setPen(QPen(withAlpha(QColor("#e06c6c"), 200), 1.4));
  p.drawLine(m.at(u0, 0), m.at(u1, 0));
  p.setPen(QPen(withAlpha(QColor("#74c98a"), 200), 1.4));
  p.drawLine(m.at(0, v0), m.at(0, v1));
  // The origin: an open ring with a cross through it, so it is not taken for
  // a point of the sketch (those are filled dots).
  const QPointF o = m.at(0, 0);
  p.setPen(QPen(QColor(theme::kText), 1));
  p.drawLine(o - QPointF(9, 0), o + QPointF(9, 0));
  p.drawLine(o - QPointF(0, 9), o + QPointF(0, 9));
  p.setPen(QPen(QColor(theme::kText), 1.8));
  p.setBrush(QColor(theme::kSurface));
  p.drawEllipse(o, 5.0, 5.0);
}

void SketchPainter::paintActive(QPainter& p, const Scene& sc) {
  const SketchSession& ss = *sc.session;
  const fc::sketch::Sketch* sk = ss.sketch();
  if (!sk) return;
  const Map m = mapFor(*sc.vp, ss.plane());

  paintGrid(p, sc, m, ss.plane());

  // Closed loops, shaded: the moment a profile closes you can see it.
  if (myShow.profiles) for (const Loop& lp : loopsOf(ss.sketchFeature(), *sk)) {
    QPainterPath path;
    std::vector<QPointF> pts;
    for (const QPointF& q : lp.outer) pts.push_back(m.at(q));
    path.addPath(pathOf(pts, true));
    for (const auto& hole : lp.holes) {
      std::vector<QPointF> hp;
      for (const QPointF& q : hole) hp.push_back(m.at(q));
      path.addPath(pathOf(hp, true));
    }
    path.setFillRule(Qt::OddEvenFill);
    p.fillPath(path, withAlpha(QColor(theme::kAccent), 30));
    myStats.profiles++;
  }

  // --- curves ---------------------------------------------------------------
  // Colour is the DOF readout: a curve that can still move is accent blue,
  // one that is fully pinned is near-white. You can see which part of the
  // sketch is still loose without reading a number.
  //
  // "Settled" is ink against the CANVAS: black on a light one, white on a
  // dark one. That is the theme's own ink when the canvas goes with the
  // theme; with a light canvas chosen in the dark theme (or the other way
  // round) the theme's ink would be white on white.
  const QColor settled = myLight == !theme::dark() ? theme::sketchSolved()
                                                   : QColor(myLight ? "#16181c" : "#f2f3f5");
  for (const Entity& e : sk->entities()) {
    if (e.construction && !myShow.construction && !ss.isSelected(e.id)) continue;
    const auto uv = sampleEntity(*sk, e);
    if (uv.size() < 2) continue;
    std::vector<QPointF> pts;
    for (const QPointF& q : uv) pts.push_back(m.at(q));
    if (ss.combShown(e.id) && uv.size() >= 3) {
      // The curvature comb: a tooth along the normal at each sample, as long
      // as the curvature there (from the circle through it and its two
      // neighbours), the tips joined. Scaled so the tallest is ~40 px.
      std::vector<QPointF> tips(uv.size());
      std::vector<double> kappa(uv.size(), 0.0);
      std::vector<QPointF> normal(uv.size(), QPointF());
      double most = 0;
      for (std::size_t i = 1; i + 1 < uv.size(); ++i) {
        const QPointF a = uv[i - 1], b = uv[i], c2 = uv[i + 1];
        const double ab = std::hypot(b.x() - a.x(), b.y() - a.y()), bc = std::hypot(c2.x() - b.x(), c2.y() - b.y());
        const double ca = std::hypot(a.x() - c2.x(), a.y() - c2.y());
        const double cross = (b.x() - a.x()) * (c2.y() - a.y()) - (b.y() - a.y()) * (c2.x() - a.x());
        if (ab * bc * ca < 1e-18) continue;
        kappa[i] = 2 * cross / (ab * bc * ca);           // signed: left turns positive
        const QPointF t = c2 - a;
        const double tl = std::hypot(t.x(), t.y());
        if (tl < 1e-12) continue;
        normal[i] = QPointF(-t.y() / tl, t.x() / tl);
        most = std::max(most, std::fabs(kappa[i]));
      }
      if (most > 1e-12) {
        const double pxPerUnit = std::max(1e-9, std::hypot(m.at(QPointF(1, 0)).x() - m.at(QPointF(0, 0)).x(),
                                                           m.at(QPointF(1, 0)).y() - m.at(QPointF(0, 0)).y()));
        const double scale = 40.0 / pxPerUnit / most;
        QPainterPath comb;
        bool started = false;
        p.setPen(QPen(withAlpha(QColor("#ff9f43"), 150), 1));
        for (std::size_t i = 1; i + 1 < uv.size(); ++i) {
          // Teeth point away from the centre of curvature, as Fusion draws them.
          const QPointF tip = uv[i] - normal[i] * (kappa[i] * scale);
          const QPointF a = m.at(uv[i]), b = m.at(tip);
          if (i % 2 == 0) { p.drawLine(a, b); myStats.combTeeth++; }
          if (!started) { comb.moveTo(b); started = true; } else comb.lineTo(b);
        }
        p.setPen(QPen(QColor("#ff9f43"), 1.4));
        p.drawPath(comb);
      }
    }
    const bool sel = ss.isSelected(e.id);
    const bool hov = e.id == ss.hovered();
    const bool pinned = ss.diagnosis().entityFullyConstrained(e.id);
    // A guide line says it too: settled, it is ink like any settled curve
    // (black on a light canvas, white on a dark one) and only its dashes say
    // it is a guide; still loose, it keeps the guide colour.
    QColor c = !e.projected.empty() ? theme::sketchProjected()
             : pinned ? settled
             : e.construction ? theme::sketchConstruction() : theme::sketchUnderDefined();
    if (pinned && e.construction && e.projected.empty()) myStats.guidesSettled++;
    double w = 2.6;                       // bold: a sketch is drawn, not hinted at
    if (sel) { c = QColor(theme::dark() ? "#ffd166" : "#c2410c"); w = 3.4; }
    else if (hov) { c = c.lighter(125); w = 3.4; }
    if (hov && !sel) {
      // A soft halo, so the curve under the cursor is unmistakable even
      // where several run close together.
      p.setPen(QPen(withAlpha(QColor(theme::kAccentHi), 70), 7, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
      p.drawPath(pathOf(pts, false));
    }
    bool offered = false;            // a click is about to tie the new curve to this one
    for (const auto& h : ss.hints()) if (h.with == e.id) offered = true;
    if (offered || ss.constraintTouches(e.id)) {
      // What the selected constraint (or the one pointed at in the list of
      // a stack) holds: a wide band in the constraint colour behind it.
      p.setPen(QPen(withAlpha(QColor(theme::kConstrain), 120), 8, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
      p.drawPath(pathOf(pts, false));
    }
    // Nothing for the constraint in hand: there, but out of the way.
    if (!ss.pickable(e.id)) c = withAlpha(c, 70);
    QPen pen(c, w, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin);
    if (e.construction) pen.setStyle(Qt::DashLine);
    if (e.centerline) { pen.setStyle(Qt::DashDotLine); pen.setColor(QColor("#e0b44f")); }
    p.setPen(pen);
    p.setBrush(Qt::NoBrush);
    p.drawPath(pathOf(pts, false));
    myStats.curves++;

    // A fit spline, selected: a tangent handle through each fit point, solid
    // where the tangent is set, hollow where the curve runs free.
    if (e.type == GeomType::BSpline && e.fit && ss.isSelected(e.id)) {
      for (int i = 0; i < int(e.params.size() / 2); ++i) {
        double qx, qy, tx, ty;
        bool set = false;
        if (!sk->pointAt(e.id, i, qx, qy) || !sk->fitHandle(e.id, i, tx, ty, set)) continue;
        const QPointF a = m.at(qx - tx, qy - ty), b = m.at(qx + tx, qy + ty);
        p.setPen(QPen(withAlpha(QColor(theme::kAccentHi), set ? 220 : 120), 1.2));
        p.drawLine(a, b);
        p.setBrush(set ? QBrush(QColor(theme::kAccentHi)) : QBrush(QColor(theme::kSurface)));
        for (const QPointF& end : {a, b}) {
          QPolygonF diamond;
          diamond << end + QPointF(0, -4.5) << end + QPointF(4.5, 0) << end + QPointF(0, 4.5) << end + QPointF(-4.5, 0);
          p.drawPolygon(diamond);
        }
      }
    }
    // A spline's control polygon, faint: the poles are what you drag.
    if (e.type == GeomType::BSpline && !e.fit) {
      std::vector<std::pair<double,double>> poles;
      if (sk->splinePoles(e.id, poles)) {
        std::vector<QPointF> hull;
        for (const auto& q : poles) hull.push_back(m.at(q.first, q.second));
        p.setPen(QPen(withAlpha(QColor(theme::kText), 80), 1, Qt::DotLine));
        p.drawPath(pathOf(hull, false));
      }
    }
  }

  // --- points ---------------------------------------------------------------
  EntityId hovEnt = 0; int hovPart = 0;
  const bool pointHover = ss.hoveredPoint(hovEnt, hovPart);
  const EntityId origin = ss.originPoint();
  for (const Entity& e : sk->entities()) {
    // The origin, once it has been picked, is a point of the sketch -- but it
    // is still drawn as the origin (the ring with a cross, below), never as
    // one more dot sitting on it.
    if (e.id == origin) continue;
    // Hidden points still light up under the cursor: that is how you find one.
    if (!myShow.points && e.type != GeomType::Point && !(pointHover && hovEnt == e.id) && !ss.isSelected(e.id))
      continue;
    std::vector<int> parts;
    switch (e.type) {
      case GeomType::Point:
      case GeomType::Text:    parts = {0}; break;
      case GeomType::Line:    parts = {0, 1}; break;
      case GeomType::Circle:  parts = {2}; break;
      case GeomType::Arc:     parts = {0, 1, 2}; break;
      case GeomType::Ellipse: parts = {2, 3}; break;
      case GeomType::BSpline:
        for (int i = 0; i < int(e.params.size() / 2); ++i) parts.push_back(i);
        break;
    }
    const bool pinned = ss.diagnosis().entityFullyConstrained(e.id);
    for (int part : parts) {
      double x, y;
      if (!sk->pointAt(e.id, part, x, y)) continue;
      const QPointF at = m.at(x, y);
      const bool hov = pointHover && hovEnt == e.id && hovPart == part;
      const bool sel = (ss.isSelected(e.id) && e.type == GeomType::Point) || ss.isPointSelected(e.id, part);
      const bool centre = part == 2 && e.type != GeomType::BSpline;
      QColor fill = pinned ? settled : theme::sketchUnderDefined();
      if (sel) fill = QColor(theme::dark() ? "#ffd166" : "#c2410c");
      if (hov) {
        p.setPen(Qt::NoPen);
        p.setBrush(withAlpha(QColor(theme::kAccentHi), 80));
        p.drawEllipse(at, kHandleHi + 4, kHandleHi + 4);
      }
      p.setPen(QPen(QColor(theme::kSurface), 1.2));
      p.setBrush(fill);
      if (sel) {
        // A selected point wears a ring, so it shows even at a busy corner.
        p.setPen(QPen(fill, 1.6));
        p.setBrush(Qt::NoBrush);
        p.drawEllipse(at, kHandleHi + 3, kHandleHi + 3);
        p.setPen(QPen(QColor(theme::kSurface), 1.2));
        p.setBrush(fill);
      }
      const double r = hov || sel ? kHandleHi : kHandle;
      if (centre) {
        // Centres read as a small cross in a ring, so they are not mistaken
        // for an endpoint sitting on the curve.
        p.setBrush(QColor(theme::kSurface));
        p.setPen(QPen(fill, 1.4));
        p.drawEllipse(at, r, r);
        p.drawLine(at - QPointF(r, 0), at + QPointF(r, 0));
        p.drawLine(at - QPointF(0, r), at + QPointF(0, r));
      } else {
        p.drawEllipse(at, r, r);
      }
      myStats.points++;
    }
  }

  // --- the origin, lit --------------------------------------------------------
  // Under the cursor it lights, to say a click will take it -- it is a point
  // to constrain to and dimension from like any other. Picked, it wears the
  // colour of the selection.
  {
    const bool picked = origin && (ss.isSelected(origin) || ss.isPointSelected(origin, 0));
    const bool under = ss.originHovered() || (origin && pointHover && hovEnt == origin);
    if (picked || under) {
      const QPointF o = m.at(0, 0);
      const QColor ink = picked ? QColor(theme::dark() ? "#ffd166" : "#c2410c") : QColor(theme::kAccentHi);
      if (under) {
        p.setPen(Qt::NoPen);
        p.setBrush(withAlpha(QColor(theme::kAccentHi), 80));
        p.drawEllipse(o, 12.0, 12.0);
      }
      p.setPen(QPen(ink, 1.6));
      p.drawLine(o - QPointF(10, 0), o + QPointF(10, 0));
      p.drawLine(o - QPointF(0, 10), o + QPointF(0, 10));
      p.setPen(QPen(ink, 2.2));
      p.setBrush(QColor(theme::kSurface));
      p.drawEllipse(o, 5.5, 5.5);
      myStats.originLit = true;
    }
  }

  // --- the Move/Copy triad ----------------------------------------------------
  if (ss.triadActive()) {
    const QPointF o = m.at(QPointF(ss.triadU(), ss.triadV()));
    auto unit = [](QPointF d) { const double l = std::hypot(d.x(), d.y()); return l > 1e-9 ? d / l : QPointF(1, 0); };
    const QPointF xd = unit(m.at(QPointF(ss.triadU() + 1, ss.triadV())) - o);
    const QPointF yd = unit(m.at(QPointF(ss.triadU(), ss.triadV() + 1)) - o);
    const double L = SketchSession::kTriadArrowPx, R = SketchSession::kTriadRingPx;
    p.save();
    p.setBrush(Qt::NoBrush);
    p.setPen(QPen(withAlpha(QColor("#ffcf5c"), 200), 2.2));
    p.drawEllipse(o, R, R);
    auto arrow = [&](const QPointF& d, const QColor& c) {
      const QPointF tip = o + d * L, n(-d.y(), d.x());
      p.setPen(QPen(c, 2.6, Qt::SolidLine, Qt::RoundCap));
      p.drawLine(o + d * 12, tip);
      QPolygonF head;
      head << tip + d * 10 << tip + n * 6 << tip - n * 6;
      p.setBrush(c);
      p.setPen(Qt::NoPen);
      p.drawPolygon(head);
      p.setBrush(Qt::NoBrush);
    };
    arrow(xd, QColor("#ff6b6b"));
    arrow(yd, QColor("#51cf66"));
    p.setPen(QPen(QColor(theme::kSurface), 1.2));
    p.setBrush(QColor("#ffffff"));
    p.drawRect(QRectF(o - QPointF(6, 6), QSizeF(12, 12)));
    p.restore();
    myStats.triad = true;
  }

  if (ss.showConstraints() && myShow.constraints) paintGlyphs(p, sc, m);
  if (myShow.dimensions) paintDimensions(p, sc, m);
  paintPreview(p, sc, m);

  // --- box selection ----------------------------------------------------------
  double bu0, bv0, bu1, bv1; bool crossing = false;
  if (ss.selectionBox(bu0, bv0, bu1, bv1, crossing)) {
    QPolygonF quad;
    quad << m.at(bu0, bv0) << m.at(bu1, bv0) << m.at(bu1, bv1) << m.at(bu0, bv1);
    // Left-to-right encloses (solid, blue); right-to-left crosses (dashed,
    // green). The look changes the instant the cursor crosses the anchor.
    const QColor c = crossing ? QColor(theme::kCreate) : QColor(theme::kAccent);
    p.setBrush(withAlpha(c, 36));
    p.setPen(QPen(c, 1.2, crossing ? Qt::DashLine : Qt::SolidLine));
    p.drawPolygon(quad);
  }
}

// A constraint's icon -- the one on the button that makes it -- in one colour.
static void constraintIcon(QPainter& p, const QString& icon, const QPointF& at, int size, const QColor& ink) {
  QPixmap pm(size * 2, size * 2);
  pm.setDevicePixelRatio(2);
  pm.fill(Qt::transparent);
  {
    QPainter t(&pm);
    icons::paintGlyph(t, icon, QRect(0, 0, size, size));
    t.setCompositionMode(QPainter::CompositionMode_SourceIn);
    t.fillRect(QRect(0, 0, size, size), ink);
  }
  p.drawPixmap(QPointF(at.x() - size / 2.0, at.y() - size / 2.0), pm);
}

void SketchPainter::paintGlyphs(QPainter& p, const Scene& sc, const Map& m) {
  const SketchSession& ss = *sc.session;
  const auto list = ss.constraintGlyphs();
  // Constraints at one spot draw as ONE badge. When they are several, it is a
  // stack with their number on it: a click on it lists them to choose from.
  // (A selected one shows through, so the red x belongs to something seen.)
  std::vector<QPointF> used;
  for (const auto& first : list) {
    QPointF at = m.at(first.u, first.v);
    bool dup = false;
    for (const QPointF& u : used) if (std::hypot(u.x() - at.x(), u.y() - at.y()) < 13) { dup = true; break; }
    if (dup) continue;
    used.push_back(at);
    const auto here = ss.constraintsNear(first.id);
    auto gl = first;
    bool picked = false;
    for (const auto& other : list)
      if (other.id == ss.selectedConstraint() &&
          std::find(here.begin(), here.end(), other.id) != here.end()) { gl = other; picked = true; }
    // In the way of the one that was just refused: filled, whatever else is here.
    bool wrong = false;
    for (const auto& other : list)
      if (ss.blamed(other.id) && std::find(here.begin(), here.end(), other.id) != here.end()) { gl = other; wrong = true; }
    const bool several = here.size() > 1 && !picked && !wrong;
    if (several) {
      // The sheet behind.
      p.setPen(QPen(QColor(theme::kConstrain), 1.2));
      p.setBrush(QColor(theme::kSurface));
      p.drawRoundedRect(QRectF(at.x() - 10 + 4, at.y() - 10 - 4, 20, 20), 5, 5);
    }
    // Big enough to read and to hit: twenty pixels across.
    // (A join on its own -- there is one at every corner -- is drawn smaller,
    // so a rectangle is not buried under four of them.)
    const bool quiet = !several && !picked && !wrong && ConstraintType(gl.type) == ConstraintType::Coincident;
    const double half = quiet ? 7 : 10;
    const QRectF box(at.x() - half, at.y() - half, 2 * half, 2 * half);
    p.setPen(QPen(picked ? QColor(theme::dark() ? "#ffd166" : "#c2410c") : QColor(theme::kConstrain), picked ? 2 : 1.2));
    p.setBrush(QColor(wrong ? theme::kError : theme::kSurface));
    p.drawRoundedRect(box, 5, 5);
    if (wrong) myStats.blamed++;
    if (picked) {
      // Selected: a red x at its corner takes the constraint away.
      const QPointF c = at + QPointF(SketchSession::kDeleteBadgeDx, SketchSession::kDeleteBadgeDy);
      p.setPen(QPen(QColor(theme::kSurface), 1.5));
      p.setBrush(QColor(theme::kError));
      p.drawEllipse(c, 9, 9);
      p.setPen(QPen(QColor(theme::kTextOnAcc), 1.8, Qt::SolidLine, Qt::RoundCap));
      p.drawLine(c + QPointF(-3.5, -3.5), c + QPointF(3.5, 3.5));
      p.drawLine(c + QPointF(-3.5, 3.5), c + QPointF(3.5, -3.5));
    }
    const QColor ink = wrong ? QColor(theme::kSurface)
                     : picked ? QColor(theme::dark() ? "#ffd166" : "#c2410c") : QColor(theme::kConstrain);
    p.setPen(QPen(ink, 1.8, Qt::SolidLine, Qt::RoundCap));
    p.setBrush(Qt::NoBrush);
    const double h = 5.6;
    const double x = at.x(), y = at.y();
    // The SAME icon as the button that makes the constraint: what is on the
    // sketch and what is on the bar are one picture.
    const QString icon = constraintIconName(gl.type);
    if (several) {
      // How many are here.
      QFont f = p.font(); f.setPixelSize(12); f.setBold(true); p.setFont(f);
      p.setPen(ink);
      p.drawText(box, Qt::AlignCenter, QString::number(here.size()));
    } else if (!icon.isEmpty() && icons::has(icon)) {
      // The button's own icon, in the marker's colour rather than ink.
      constraintIcon(p, icon, at, quiet ? 10 : 16, ink);
    } else if (ConstraintType(gl.type) == ConstraintType::Curvature) {
      // One curve carrying on into another: a smooth S.
      QPainterPath sw;
      sw.moveTo(x - h, y + h * 0.7);
      sw.cubicTo(QPointF(x - h * 0.2, y + h * 0.7), QPointF(x + h * 0.2, y - h * 0.7), QPointF(x + h, y - h * 0.7));
      p.drawPath(sw);
    } else {
      p.drawEllipse(QPointF(x, y), h * 0.6, h * 0.6);
    }
    myStats.glyphs++;
  }

  // Constraints that were just inferred flash their name for a moment, so an
  // automatic constraint is something you saw happen.
  const qint64 now = QDateTime::currentMSecsSinceEpoch();
  QFont f = p.font(); f.setPixelSize(11); p.setFont(f);
  for (const auto& g : ss.glyphs()) {
    const qint64 age = now - g.born;
    if (age > 900) continue;
    const QPointF at = m.at(g.u, g.v) + QPointF(10, -10 - age * 0.012);
    p.setPen(withAlpha(QColor(theme::kConstrain), int(255 * (1.0 - age / 900.0))));
    p.drawText(at, g.text);
  }
}

void SketchPainter::paintDimensions(QPainter& p, const Scene& sc, const Map& m) {
  const SketchSession& ss = *sc.session;
  const fc::sketch::Sketch* sk = ss.sketch();
  const double px = 1.0 / std::max(m.scale(), 1e-9);    // model units per pixel
  const bool naming = const_cast<SketchSession&>(ss).values().armed();

  QFont font = p.font();
  font.setPixelSize(12);
  p.setFont(font);
  const QFontMetricsF fm(font);

  for (const Constraint& c : sk->constraints()) {
    if (!c.isDimension()) continue;
    if (c.type == ConstraintType::CoordinateX || c.type == ConstraintType::CoordinateY) continue;
    const bool hov = ss.hoveredDimension() == c.id;
    const bool sel = ss.selectedConstraint() == c.id;
    QColor col = c.driving ? theme::sketchDimension() : QColor(theme::kTextFaint);
    if (sel) col = QColor(theme::dark() ? "#ffd166" : "#c2410c");
    else if (hov) col = QColor(theme::kText);
    QPen line(col, 1.1);
    p.setPen(line);
    p.setBrush(Qt::NoBrush);

    double lu = 0, lv = 0;
    if (!ss.dimensionAnchor(c.id, lu, lv)) continue;
    const QPointF L(lu, lv);
    QPointF textAt = m.at(L);

    auto pt = [&](std::size_t i, QPointF& out) {
      double x, y;
      if (i >= c.operands.size()) return false;
      if (!sk->pointAt(c.operands[i], c.operandPart[i], x, y)) return false;
      out = QPointF(x, y);
      return true;
    };

    auto linear = [&](QPointF P1, QPointF P2, QPointF n) {
      // The dimension line sits at the label's distance from the measured
      // points along `n`, with an extension line dropped from each.
      n = unit(n);
      const double h = QPointF::dotProduct(L - P1, n);
      const QPointF A = P1 + n * h;
      const QPointF B = P2 + n * (QPointF::dotProduct(L - P2, n));
      const double over = 6 * px * (h >= 0 ? 1 : -1);
      p.setPen(QPen(withAlpha(col, 150), 1));
      p.drawLine(m.at(P1 + n * (3 * px * (h >= 0 ? 1 : -1))), m.at(A + n * over));
      p.drawLine(m.at(P2 + n * (3 * px * (h >= 0 ? 1 : -1))), m.at(B + n * over));
      p.setPen(line);
      const QPointF a = m.at(A), b = m.at(B);
      p.drawLine(a, b);
      // Arrows point outward when the text would not fit between them.
      const double span = std::hypot(b.x() - a.x(), b.y() - a.y());
      if (span > 3 * kArrow) {
        arrowHead(p, a, a - b, col);
        arrowHead(p, b, b - a, col);
      } else {
        arrowHead(p, a, b - a, col);
        arrowHead(p, b, a - b, col);
      }
      // The text rides on the dimension line, at the label's place along it.
      const QPointF d = unit(B - A);
      const double t = QPointF::dotProduct(L - A, d);
      textAt = m.at(A + d * t);
      const QPointF tp = m.at(A + d * t);
      const double along = QPointF::dotProduct(tp - a, unit(b - a));
      if (along < 0 || along > span) p.drawLine(along < 0 ? a : b, tp);
    };

    switch (c.type) {
      case ConstraintType::Distance: {
        QPointF P1, P2;
        if (!pt(0, P1)) continue;
        if (c.operands.size() >= 2 && c.operandPart.size() >= 2 && c.operandPart[1] < 0) {
          // Point to line: measured to the foot of the perpendicular.
          double x1, y1, x2, y2;
          if (!sk->lineOf(c.operands[1], x1, y1, x2, y2)) continue;
          const QPointF a(x1, y1), d = unit(QPointF(x2 - x1, y2 - y1));
          P2 = a + d * QPointF::dotProduct(P1 - a, d);
          linear(P1, P2, perp(P2 - P1));
        } else {
          if (!pt(1, P2)) continue;
          linear(P1, P2, perp(P2 - P1));
        }
        break;
      }
      case ConstraintType::DistanceX: {
        QPointF P1, P2;
        if (!pt(0, P1) || !pt(1, P2)) continue;
        linear(P1, P2, QPointF(0, 1));
        break;
      }
      case ConstraintType::DistanceY: {
        QPointF P1, P2;
        if (!pt(0, P1) || !pt(1, P2)) continue;
        linear(P1, P2, QPointF(1, 0));
        break;
      }
      case ConstraintType::Radius:
      case ConstraintType::Diameter: {
        double cx, cy, r;
        if (c.operands.empty()) continue;
        if (!sk->circleOf(c.operands[0], cx, cy, r)) {
          double sx, sy;
          if (!sk->pointAt(c.operands[0], 2, cx, cy) || !sk->pointAt(c.operands[0], 0, sx, sy)) continue;
          r = std::hypot(sx - cx, sy - cy);
        }
        const QPointF C(cx, cy);
        const QPointF e = unit(L - C);
        const QPointF rim = C + e * r;
        const QPointF from = c.type == ConstraintType::Diameter ? C - e * r : C;
        const QPointF a = m.at(from), b = m.at(rim), t = m.at(L);
        p.drawLine(a, QPointF::dotProduct(L - C, e) > r ? t : b);
        arrowHead(p, b, b - a, col);
        if (c.type == ConstraintType::Diameter) arrowHead(p, a, a - b, col);
        textAt = t;
        break;
      }
      case ConstraintType::Angle: {
        double ax1, ay1, ax2, ay2, bx1, by1, bx2, by2;
        if (c.operands.size() < 2) continue;
        if (!sk->lineOf(c.operands[0], ax1, ay1, ax2, ay2)) continue;
        if (!sk->lineOf(c.operands[1], bx1, by1, bx2, by2)) continue;
        const double d1x = ax2 - ax1, d1y = ay2 - ay1, d2x = bx2 - bx1, d2y = by2 - by1;
        const double den = d1x * d2y - d1y * d2x;
        if (std::fabs(den) < 1e-12) continue;
        const double t = ((bx1 - ax1) * d2y - (by1 - ay1) * d2x) / den;
        const QPointF V(ax1 + t * d1x, ay1 + t * d1y);
        const double rho = std::max(std::hypot(L.x() - V.x(), L.y() - V.y()), 8 * px);
        // The arc is drawn in the corner the dimension measures: from the
        // first line's ray round to the second's (a line's ray is the line
        // turned round where its part is 1). Not wherever the label has been
        // dragged to -- the number would then sit on an arc it does not
        // describe.
        double a0 = std::atan2(d1y, d1x), a1 = std::atan2(d2y, d2x);
        if (c.operandPart.size() > 0 && c.operandPart[0] == 1) a0 += M_PI;
        if (c.operandPart.size() > 1 && c.operandPart[1] == 1) a1 += M_PI;
        const double al = std::atan2(L.y() - V.y(), L.x() - V.x());
        auto norm = [](double a) { while (a < 0) a += 2 * M_PI; while (a >= 2 * M_PI) a -= 2 * M_PI; return a; };
        const double best0 = a0, best1 = a0 + norm(a1 - a0);
        std::vector<QPointF> arc;
        const int n = std::max(6, int(40 * (best1 - best0) / M_PI));
        for (int i = 0; i <= n; ++i) {
          const double a = best0 + (best1 - best0) * i / n;
          arc.push_back(m.at(V + QPointF(std::cos(a), std::sin(a)) * rho));
        }
        p.drawPath(pathOf(arc, false));
        if (arc.size() >= 2) {
          arrowHead(p, arc.front(), arc.front() - arc[1], col);
          arrowHead(p, arc.back(), arc.back() - arc[arc.size() - 2], col);
        }
        textAt = m.at(V + QPointF(std::cos(al), std::sin(al)) * rho);
        break;
      }
      case ConstraintType::Offset: {
        // One number for the whole offset, shown across its first pair:
        // from the copy straight over to the curve it was offset from.
        double su, sv, cu, cv;
        if (!ss.offsetSpan(c, su, sv, cu, cv)) continue;
        const QPointF P1(cu, cv), P2(su, sv);
        linear(P1, P2, perp(P2 - P1));
        break;
      }
      default: continue;
    }

    // --- the text box -----------------------------------------------------
    // The field typing into this dimension IS its text while it is open.
    if (ss.isEditing(c.id)) { myStats.dimensions++; continue; }
    QString text = formatValue(c);
    if (!c.driving) text = "(" + text + ")";
    if (!c.expression.empty()) text = "fx  " + text;
    // While a value is being typed, every other dimension shows its NAME, so
    // you can see what to refer to -- and clicking one inserts it.
    if ((naming || hov) && !c.name.empty())
      text = QString::fromStdString(c.name) + "  " + text;
    const double w = fm.horizontalAdvance(text) + 12, h = fm.height() + 4;
    const QRectF box(textAt.x() - w / 2, textAt.y() - h / 2, w, h);
    p.setPen(QPen(sel ? QColor(theme::dark() ? "#ffd166" : "#c2410c") : hov ? QColor(theme::kAccentHi)
                      : withAlpha(col, 90), hov || sel ? 1.4 : 1));
    const bool wrong = ss.blamed(c.id);
    p.setBrush(QColor(wrong ? theme::kError : theme::kSurface));
    p.drawRoundedRect(box, h / 2, h / 2);
    p.setPen(c.expression.empty() ? QColor(theme::kText) : theme::sketchProjected());
    if (sel) p.setPen(QColor(theme::dark() ? "#ffd166" : "#c2410c"));
    if (wrong) { p.setPen(QColor(theme::kSurface)); myStats.blamed++; }
    p.drawText(box, Qt::AlignCenter, text);
    myDimBoxes.push_back({c.id, box});
    myStats.dimensions++;
  }
}

void SketchPainter::paintPreview(QPainter& p, const Scene& sc, const Map& m) {
  const SketchSession& ss = *sc.session;

  // Where the cursor will actually land: on a point it is snapping to.
  double su, sv;
  if (ss.snapMark(su, sv)) {
    const QPointF at = m.at(su, sv);
    // A diamond: "the cursor has locked on here". Not a dot, which is a point
    // that exists, and not the origin's ring.
    QPolygonF mark;
    mark << at + QPointF(0, -7) << at + QPointF(7, 0) << at + QPointF(0, 7) << at + QPointF(-7, 0);
    p.setPen(QPen(QColor(theme::kAccent), 2));
    p.setBrush(QColor(theme::kSurface));
    p.drawPolygon(mark);
  }

  if (!ss.rubberActive()) return;
  const SketchSession::Preview pv = ss.preview();
  const QColor c(theme::kAccentHi);
  p.setPen(QPen(c, 1.6, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
  p.setBrush(Qt::NoBrush);
  std::vector<QPointF> pts;
  for (const auto& q : pv.polyline) pts.push_back(m.at(q.first, q.second));
  if (pts.size() >= 2) { p.drawPath(pathOf(pts, pv.closed)); myStats.preview = true; }
  for (const auto& ci : pv.circles) {
    std::vector<QPointF> ring;
    for (int i = 0; i <= 72; ++i) {
      const double a = 2 * M_PI * i / 72;
      ring.push_back(m.at(std::get<0>(ci) + std::get<2>(ci) * std::cos(a),
                          std::get<1>(ci) + std::get<2>(ci) * std::sin(a)));
    }
    p.drawPath(pathOf(ring, true));
    myStats.preview = true;
  }
  for (const auto& ar : pv.arcs) {
    const double cx = std::get<0>(ar), cy = std::get<1>(ar), r = std::get<2>(ar);
    double a0 = std::get<3>(ar), a1 = std::get<4>(ar);
    while (a1 <= a0) a1 += 2 * M_PI;
    std::vector<QPointF> arc;
    const int n = std::max(8, int(48 * (a1 - a0) / M_PI));
    for (int i = 0; i <= n; ++i) {
      const double a = a0 + (a1 - a0) * i / n;
      arc.push_back(m.at(cx + r * std::cos(a), cy + r * std::sin(a)));
    }
    p.drawPath(pathOf(arc, false));
    myStats.preview = true;
  }
  // The points already placed.
  p.setPen(QPen(QColor(theme::kSurface), 1));
  p.setBrush(c);
  for (const auto& q : ss.toolPoints()) p.drawEllipse(m.at(q.first, q.second), 3.5, 3.5);

  // What the click is about to add, above the cursor, in the icons of the
  // buttons that make them.
  if (sc.cursorInside) {
    QPointF at = sc.cursor + QPointF(26, -20);
    for (const auto& h : ss.hints()) {
      const QString icon = constraintIconName(h.type);
      if (icon.isEmpty() || !icons::has(icon)) continue;
      p.setPen(QPen(QColor(theme::kConstrain), 1.2));
      p.setBrush(QColor(theme::kSurface));
      p.drawRoundedRect(QRectF(at.x() - 10, at.y() - 10, 20, 20), 5, 5);
      constraintIcon(p, icon, at, 16, QColor(theme::kConstrain));
      at.rx() += 24;
      myStats.hints++;
    }
  }

  // A live readout by the cursor: the size of what is about to be made.
  QString readout;
  if (!pv.circles.empty()) {
    readout = QString("%1 %2").arg(QChar(0x2300)).arg(units::len(2 * std::get<2>(pv.circles.front())));
  } else if (pv.polyline.size() == 2) {
    const double dx = pv.polyline[1].first - pv.polyline[0].first;
    const double dy = pv.polyline[1].second - pv.polyline[0].second;
    readout = QString("%1   %2%3").arg(units::len(std::hypot(dx, dy)))
                  .arg(std::atan2(dy, dx) * 180 / M_PI, 0, 'f', 1).arg(QChar(0x00B0));
  } else if (pv.polyline.size() >= 4 && pv.closed) {
    double u0 = 1e30, u1 = -1e30, v0 = 1e30, v1 = -1e30;
    for (const auto& q : pv.polyline) {
      u0 = std::min(u0, q.first); u1 = std::max(u1, q.first);
      v0 = std::min(v0, q.second); v1 = std::max(v1, q.second);
    }
    readout = QString("%1 x %2").arg(units::show(u1 - u0), 0, 'f', units::places()).arg(units::len(v1 - v0));
  }
  if (!readout.isEmpty() && sc.cursorInside) {
    QFont f = p.font(); f.setPixelSize(11); p.setFont(f);
    const QFontMetricsF fm(f);
    const QRectF box(sc.cursor.x() + 16, sc.cursor.y() + 14, fm.horizontalAdvance(readout) + 12, fm.height() + 4);
    p.setPen(Qt::NoPen);
    p.setBrush(QColor(theme::kText));
    p.drawRoundedRect(box, box.height() / 2, box.height() / 2);
    p.setPen(QColor(theme::kSurface));
    p.drawText(box, Qt::AlignCenter, readout);
  }
}

// ---------------------------------------------------------------- hit tests

bool SketchPainter::dimensionAt(const QPointF& pos, ConstraintId& out) const {
  for (auto it = myDimBoxes.rbegin(); it != myDimBoxes.rend(); ++it)
    if (it->box.adjusted(-3, -3, 3, 3).contains(pos)) { out = it->id; return true; }
  return false;
}

bool SketchPainter::dimensionBox(ConstraintId id, QRectF& out) const {
  for (const auto& d : myDimBoxes) if (d.id == id) { out = d.box; return true; }
  return false;
}

bool SketchPainter::profileAt(const QPointF& pos, fc::ElementKey& out) const {
  // The smallest profile under the cursor wins: a hole's own profile sits
  // inside the one around it, and it is the one being pointed at.
  double bestArea = 1e300;
  bool hit = false;
  for (const auto& pr : myProfiles) {
    if (!pr.path.contains(pos)) continue;
    const QRectF b = pr.path.boundingRect();
    const double area = b.width() * b.height();
    if (area < bestArea) { bestArea = area; out = pr.key; hit = true; }
  }
  return hit;
}

std::vector<fc::ElementKey> SketchPainter::profilesAt(const QPointF& pos) const {
  std::vector<std::pair<double, const ProfileHit*>> under;
  for (const auto& pr : myProfiles) {
    if (!pr.path.contains(pos)) continue;
    const QRectF b = pr.path.boundingRect();
    under.emplace_back(b.width() * b.height(), &pr);
  }
  std::stable_sort(under.begin(), under.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
  std::vector<fc::ElementKey> out;
  for (const auto& [area, pr] : under) {
    out.push_back(pr->key);
    // A letter, and after it the text it is a letter of.
    if (pr->text.feature && std::find(out.begin(), out.end(), pr->text) == out.end()) out.push_back(pr->text);
  }
  return out;
}

bool SketchPainter::textOf(const fc::ElementKey& profile, fc::ElementKey& text) const {
  for (const auto& pr : myProfiles)
    if (pr.key == profile && pr.text.feature) { text = pr.text; return true; }
  return false;
}

void SketchPainter::paintCages(QPainter& p, const Scene& sc) {
  if (!(myShowCages || myCagesForPick) || !sc.doc) return;
  const std::size_t upTo = sc.doc->marker() ? sc.doc->marker() : sc.doc->features().size();
  for (std::size_t i = 0; i < upTo && i < sc.doc->features().size(); ++i) {
    const fc::Feature& f = sc.doc->features()[i];
    if (f.kind != fc::FeatureKind::Form || f.suppressed) continue;
    if (f.p("display") == 2.0 && !myCagesForPick) continue;     // Smooth display: no frame
    auto it = f.props.find("cage");
    fc::Cage cage;
    if (it == f.props.end() || !fc::cageFromText(it->second, cage)) continue;
    std::vector<QPointF> at(cage.v.size());
    for (std::size_t v = 0; v < cage.v.size(); ++v) at[v] = sc.vp->toScreen(cage.v[v]);
    auto hot = [&](const fc::ElementKey& k) {
      const bool sel = sc.selected && std::find(sc.selected->begin(), sc.selected->end(), k) != sc.selected->end();
      const bool hov = sc.hasHover && sc.hover == k;
      return sel ? 2 : hov ? 1 : 0;
    };
    std::set<std::pair<int, int>> drawn;
    for (const auto& face : cage.f)
      for (std::size_t k = 0; k < face.size(); ++k) {
        const int a = face[k], b = face[(k + 1) % face.size()];
        const auto e = fc::Cage::edge(a, b);
        if (!drawn.insert(e).second) continue;
        const fc::ElementKey key = refs::formEdge(f.id, a, b);
        const int h = hot(key);
        const bool crease = cage.creased(a, b);
        QColor c = h == 2 ? theme::selected() : h == 1 ? QColor(theme::kAccentHi) : crease ? QColor("#e0b44f") : QColor(120, 200, 255, 170);
        p.setPen(QPen(c, h ? 2.6 : crease ? 2.0 : 1.2));
        p.drawLine(at[std::size_t(a)], at[std::size_t(b)]);
        myCageEdges.push_back({key, at[std::size_t(a)], at[std::size_t(b)]});
      }
    for (std::size_t v = 0; v < cage.v.size(); ++v) {
      const fc::ElementKey key = refs::formVertex(f.id, int(v));
      const int h = hot(key);
      p.setPen(QPen(QColor(theme::kSurface), 1));
      // Frozen vertices are drawn dark blue: nothing will move them.
      p.setBrush(h == 2 ? theme::selected() : h == 1 ? QColor(theme::kAccentHi)
                 : cage.frozen.count(int(v)) ? QColor(40, 90, 200) : QColor(170, 225, 255));
      p.drawEllipse(at[v], h ? 4.5 : 3.2, h ? 4.5 : 3.2);
      myCageVerts.push_back({key, at[v]});
    }
  }
}

bool SketchPainter::formElementAt(const QPointF& pos, bool vertices, bool edges, fc::ElementKey& out) const {
  double best = 1e9;
  if (vertices)
    for (const auto& v : myCageVerts) {
      const double d = std::hypot(v.at.x() - pos.x(), v.at.y() - pos.y());
      if (d < 7 && d < best) { best = d; out = v.key; }
    }
  if (best < 1e9) return true;
  if (edges)
    for (const auto& e : myCageEdges) {
      const QPointF d = e.b - e.a;
      const double l2 = d.x() * d.x() + d.y() * d.y();
      const double t = l2 > 1e-9 ? std::clamp(((pos.x() - e.a.x()) * d.x() + (pos.y() - e.a.y()) * d.y()) / l2, 0.0, 1.0) : 0.0;
      const double dist = std::hypot(pos.x() - e.a.x() - t * d.x(), pos.y() - e.a.y() - t * d.y());
      if (dist < 5 && dist < best) { best = dist; out = e.key; }
    }
  return best < 1e9;
}

bool SketchPainter::curveAt(const QPointF& pos, fc::ElementKey& out) const {
  QPainterPathStroker stroker;
  stroker.setWidth(10);
  for (auto it = myCurves.rbegin(); it != myCurves.rend(); ++it)
    if (stroker.createStroke(it->path).contains(pos)) { out = it->key; return true; }
  return false;
}

bool SketchPainter::sketchAt(const QPointF& pos, fc::FeatureId& out) const {
  QPainterPathStroker stroker;
  stroker.setWidth(12);
  for (auto it = mySketches.rbegin(); it != mySketches.rend(); ++it)
    if (stroker.createStroke(it->path).contains(pos)) { out = it->id; return true; }
  return false;
}

bool SketchPainter::profileCentre(const fc::ElementKey& k, QPointF& out) const {
  for (const auto& pr : myProfiles) {
    // For a whole text, somewhere in its first letter.
    if (!(pr.key == k) && !(refs::isText(k) && pr.text == k)) continue;
    // A point guaranteed inside: scan the bounding box's middle row.
    const QRectF b = pr.path.boundingRect();
    for (int i = 1; i < 40; ++i)
      for (int j = 1; j < 40; ++j) {
        const QPointF q(b.left() + b.width() * i / 40.0, b.top() + b.height() * j / 40.0);
        if (pr.path.contains(q)) {
          // Prefer one not on the very edge.
          const QPointF q2 = q + QPointF(b.width() / 80.0, b.height() / 80.0);
          out = pr.path.contains(q2) ? q2 : q;
          return true;
        }
      }
  }
  return false;
}
