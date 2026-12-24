// The canvas's half of parts and fits: showing each body where its part
// stands, and taking what the cursor finds there back to the model.
//
// These are Viewport's members declared under "parts where the fits put
// them" in Viewport.hpp. The design's body is always as modelled; the fits
// place the parts on top of it (Document::bodyPlacement). The canvas still
// draws and picks from ONE object: a body that is moved goes into that
// object's shape with a location, which costs nothing (the triangles are the
// body's own) and leaves every other body exactly as it was drawn before.
// A face found under the cursor on a moved body is that body's face with the
// location on it; with the location taken off again it is the face of the
// model, which is what is named, selected and handed to commands.
#include "Viewport.hpp"

#include "Refs.hpp"
#include "SketchSession.hpp"
#include "Theme.hpp"

#include <QGuiApplication>
#include <QPainter>
#include <QPainterPath>
#include <QPolygonF>

#include <BRep_Builder.hxx>
#include <TopExp.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Iterator.hxx>

#include <algorithm>
#include <cmath>

bool Viewport::placing() const {
  if (!myDoc.assembled()) return false;
  if (myPlanePick || (mySketch && mySketch->active())) return false;
  return !myBase || myBasePlaced;
}

// The bodies on show that the fits have moved, as the design stands now.
std::vector<Viewport::Moved> Viewport::movesNow() const {
  std::vector<Moved> out;
  if (!placing() || myDoc.placements(true).empty()) return out;
  for (const auto& [id, shape] : shownParts()) {
    const gp_Trsf at = myDoc.bodyPlacement(id, true);
    if (at.Form() == gp_Identity) continue;
    Moved m;
    m.body = id;
    m.trsf = at;
    m.by = TopLoc_Location(at);
    out.push_back(m);
  }
  return out;
}

void Viewport::showPlacements() {
  if (fc::Document::building()) return;
  const std::vector<Moved> now = movesNow();
  bool same = now.size() == myMoves.size();
  for (std::size_t i = 0; same && i < now.size(); ++i) {
    same = now[i].body == myMoves[i].body;
    for (int r = 1; same && r <= 3; ++r)
      for (int c = 1; same && c <= 4; ++c)
        same = std::abs(now[i].trsf.Value(r, c) - myMoves[i].trsf.Value(r, c)) < 1e-12;
  }
  if (same) return;
  rebuildFromDocument();
  myView->Invalidate();
  update();
}

gp_Trsf Viewport::shownPlacement(fc::FeatureId body) const {
  for (const Moved& m : myMoves)
    if (m.body == body) return m.trsf;
  return gp_Trsf();
}

gp_Trsf Viewport::shownPlacement(const fc::ElementKey& k) const {
  if (myMoves.empty()) return gp_Trsf();
  if (refs::isBody(k)) return shownPlacement(k.feature);
  fc::ElementKey body;
  return bodyOf(k, body) ? shownPlacement(body.feature) : gp_Trsf();
}

TopoDS_Shape Viewport::asShown(const TopoDS_Shape& modelled) const {
  if (myMoves.empty() || modelled.IsNull()) return modelled;
  auto by = [&](fc::FeatureId body) -> const TopLoc_Location* {
    for (const Moved& m : myMoves)
      if (m.body == body) return &m.by;
    return nullptr;
  };
  const auto& parts = shownParts();
  const TopAbs_ShapeEnum type = modelled.ShapeType();
  if (type == TopAbs_FACE || type == TopAbs_EDGE || type == TopAbs_VERTEX) {
    fc::FeatureId id = 0;
    if (myBodyOfCell.Find(modelled, id))
      if (const TopLoc_Location* l = by(id)) return modelled.Moved(*l);
    return modelled;
  }
  for (const auto& [id, shape] : parts)
    if (shape.IsSame(modelled)) {
      const TopLoc_Location* l = by(id);
      return l ? modelled.Moved(*l) : modelled;
    }
  if (type == TopAbs_COMPOUND) {
    // Whatever it holds, each where it is shown.
    BRep_Builder bb;
    TopoDS_Compound all;
    bb.MakeCompound(all);
    for (TopoDS_Iterator it(modelled); it.More(); it.Next()) bb.Add(all, asShown(it.Value()));
    return all;
  }
  return modelled;
}

TopoDS_Shape Viewport::asModelled(const TopoDS_Shape& shownCell) const {
  if (myMoves.empty() || shownCell.IsNull()) return shownCell;
  int at = 0;
  if (!myShownCell.Find(shownCell, at) || at < 0 || at >= int(myMoves.size())) return shownCell;
  // The location put on it is taken off again: what is left is the cell of
  // the model itself, location and all.
  return shownCell.Moved(myMoves[std::size_t(at)].by.Inverted());
}

// ------------------------------------------------------ dragging a part

// A left press on the model has begun to move, with no command running: is
// it on a body, and does whoever moves parts (the window) take it?
bool Viewport::partDragBegins(const QPointF& now) {
  if (!myPartBegin || myPickHandler || myBuilding || !placing() || myAis.IsNull()) return false;
  // Shift or Ctrl held is the selection box adding to what is selected.
  if (QGuiApplication::keyboardModifiers() & (Qt::ShiftModifier | Qt::ControlModifier | Qt::AltModifier)) return false;
  fc::ElementKey k;
  if (!pickAt(myPress.x(), myPress.y(), k)) return false;
  fc::ElementKey body;
  if (refs::isBody(k)) body = k;
  else if (!bodyOf(k, body)) return false;
  return myPartBegin(body.feature, myDetectPoint, myPress, now);
}

// ------------------------------------------- what a fit lets its part do

namespace {
constexpr double kArcPx = 64.0;        // how far out a turn's arrow is drawn
constexpr double kOpenTurn = M_PI / 3;  // how far each way it reaches with no limit
constexpr double kOpenSlidePx = 48.0;  // and a slide's
}  // namespace

bool Viewport::motionPath(const MotionMark& m, int slot, MotionPath& out) const {
  out = MotionPath();
  const bool turn = slot == 0;
  if (turn ? (m.kind != 2 && m.kind != 3) : (m.kind != 1 && m.kind != 3)) return false;
  const double px = std::max(pixelSize(), 1e-9);
  out.stopLo = m.hasMin[slot];
  out.stopHi = m.hasMax[slot];
  double lo = 0, hi = 0;
  const double now = m.now[slot];
  if (turn) {
    lo = m.hasMin[0] ? m.min[0] : now - kOpenTurn;
    hi = m.hasMax[0] ? m.max[0] : now + kOpenTurn;
    // (A range of a whole turn or more is drawn as all but a gap.)
    if (hi - lo > 2 * M_PI - 0.5) { const double mid = (lo + hi) / 2; lo = mid - (M_PI - 0.25); hi = mid + (M_PI - 0.25); }
  } else {
    lo = m.hasMin[1] ? m.min[1] : now - kOpenSlidePx * px;
    hi = m.hasMax[1] ? m.max[1] : now + kOpenSlidePx * px;
  }
  if (hi < lo) std::swap(lo, hi);
  const gp_Vec z(m.axis), x(m.ref), y = z.Crossed(x);
  auto at = [&](double v) {
    if (!turn) return toScreen(m.at.Translated(z * v));
    const double r = kArcPx * px;
    return toScreen(m.at.Translated(x * (r * std::cos(v)) + y * (r * std::sin(v))));
  };
  const int n = turn ? std::max(8, int(std::ceil((hi - lo) / (M_PI / 36)))) : 1;
  for (int i = 0; i <= n; ++i) out.pts.push_back(at(lo + (hi - lo) * i / n));
  out.now = at(std::clamp(now, lo, hi));
  return true;
}

bool Viewport::motionEnd(std::size_t i, int slot, bool most, QPointF& out) const {
  if (i >= myMotionMarks.size() || slot < 0 || slot > 1) return false;
  MotionPath path;
  if (!motionPath(myMotionMarks[i], slot, path) || path.pts.size() < 2) return false;
  out = most ? path.pts.back() : path.pts.front();
  return true;
}

void Viewport::paintMotion(QPainter& p) {
  if (myMotionMarks.empty() || myBuilding) return;
  p.save();
  p.setRenderHint(QPainter::Antialiasing, true);
  auto unit = [](const QPointF& v) {
    const double len = std::hypot(v.x(), v.y());
    return len > 1e-6 ? v / len : QPointF(1, 0);
  };
  for (const MotionMark& m : myMotionMarks) {
    const QPointF c = toScreen(m.at);
    if (m.kind == 0) {
      // Fixed: a small lock, where the two are held together.
      const QColor ink(theme::kAccent);
      p.setPen(QPen(ink, 2.0, Qt::SolidLine, Qt::RoundCap));
      p.setBrush(Qt::NoBrush);
      p.drawArc(QRectF(c.x() - 5, c.y() - 13, 10, 12), 0, 180 * 16);
      p.drawLine(QPointF(c.x() - 5, c.y() - 7), QPointF(c.x() - 5, c.y() - 4));
      p.drawLine(QPointF(c.x() + 5, c.y() - 7), QPointF(c.x() + 5, c.y() - 4));
      p.setPen(Qt::NoPen);
      p.setBrush(ink);
      p.drawRoundedRect(QRectF(c.x() - 8, c.y() - 4, 16, 12), 3, 3);
      continue;
    }
    for (int slot = 0; slot < 2; ++slot) {
      MotionPath path;
      if (!motionPath(m, slot, path) || path.pts.size() < 2) continue;
      const QColor ink(m.held[slot] ? theme::kError : theme::kAccent);
      // The axis itself, faint, for a turn: what it goes round.
      if (slot == 0) {
        QColor faint = ink;
        faint.setAlpha(110);
        p.setPen(QPen(faint, 1.2, Qt::DashLine));
        const double reach = 30 * std::max(pixelSize(), 1e-9);
        p.drawLine(toScreen(m.at.Translated(gp_Vec(m.axis) * -reach)), toScreen(m.at.Translated(gp_Vec(m.axis) * reach)));
      }
      // The arrow: under it a pale line, so it reads over the model's edges.
      QPainterPath line;
      line.moveTo(path.pts.front());
      for (std::size_t i = 1; i < path.pts.size(); ++i) line.lineTo(path.pts[i]);
      QColor under(theme::kSurface);
      under.setAlpha(190);
      p.setBrush(Qt::NoBrush);
      p.setPen(QPen(under, 5.5, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
      p.drawPath(line);
      p.setPen(QPen(ink, 2.4, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
      p.drawPath(line);
      // Each end: an arrow head, and across it a tick where a limit stops it.
      const std::size_t last = path.pts.size() - 1;
      const QPointF heads[2] = {path.pts.front(), path.pts.back()};
      const QPointF outward[2] = {unit(path.pts[0] - path.pts[1]), unit(path.pts[last] - path.pts[last - 1])};
      const bool stops[2] = {path.stopLo, path.stopHi};
      for (int e = 0; e < 2; ++e) {
        const QPointF along = outward[e], side(-along.y(), along.x());
        p.setPen(Qt::NoPen);
        p.setBrush(ink);
        p.drawPolygon(QPolygonF({heads[e] + along * 2, heads[e] - along * 10 + side * 4.5, heads[e] - along * 10 - side * 4.5}));
        if (stops[e]) {
          p.setPen(QPen(ink, 2.6, Qt::SolidLine, Qt::RoundCap));
          p.drawLine(heads[e] + along * 3 + side * 8, heads[e] + along * 3 - side * 8);
        }
      }
      // Where it is now.
      p.setPen(QPen(QColor(theme::kSurface), 1.6));
      p.setBrush(ink);
      p.drawEllipse(path.now, 4.5, 4.5);
    }
  }
  p.restore();
}
