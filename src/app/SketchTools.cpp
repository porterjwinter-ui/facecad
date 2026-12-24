// The sketch tool set: geometry construction, selection, and constraints.
//
// Split from SketchSession.cpp, which owns the pointer plumbing and the
// auto-constrain gate. This file owns what each tool BUILDS.
//
// Composite tools build real geometry plus the constraints that make the
// composite hold together -- a rectangle is four lines with coincident corners
// and horizontal/vertical edges, not four unrelated lines that happen to look
// rectangular. That distinction is the whole difference between a sketch that
// survives a dimension change and one that falls apart, and it is where most
// open-source sketchers stop.

#include <gp_Circ.hxx>
#include <gp_Pln.hxx>
#include <BRepAdaptor_Curve.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS.hxx>
#include <TopExp_Explorer.hxx>
#include "SketchSession.hpp"
#include "AutoConstrain.hpp"
#include <TopExp.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <BRepOffsetAPI_MakeOffset.hxx>
#include "SketchDXF.hpp"
#include "SketchProject.hpp"
#include <BRepAlgoAPI_Section.hxx>
#include "SketchShape.hpp"
#include "SketchPainter.hpp"
#include "Units.hpp"
#include "Viewport.hpp"

#include <algorithm>
#include <map>
#include <set>
#include <cmath>

using fc::sketch::ConstraintType;
using fc::sketch::ConstraintId;
using fc::sketch::EntityId;
using fc::sketch::GeomType;
using fc::sketch::Entity;
using fc::sketch::SolveStatus;

int clicksFor(SketchTool t) {
  switch (t) {
    case SketchTool::Select:                return 0;
    case SketchTool::Point:                 return 1;
    case SketchTool::Text:                  return 2;   // the two corners of its box
    case SketchTool::Line:
    case SketchTool::Polyline:              return 2;
    case SketchTool::Rectangle2Point:
    case SketchTool::RectangleCenter:       return 2;
    case SketchTool::Rectangle3Point:       return 3;
    case SketchTool::CircleCenterDiameter:
    case SketchTool::Circle2Point:          return 2;
    case SketchTool::Circle3Point:          return 3;
    case SketchTool::Arc3Point:             return 3;
    case SketchTool::ArcCenterPoint:        return 3;
    case SketchTool::ArcTangent:            return 2;
    case SketchTool::PolygonInscribed:
    case SketchTool::PolygonCircumscribed:  return 2;
    case SketchTool::PolygonEdge:           return 2;
    // Centre, then the end of the major axis, then a point fixing the minor.
    case SketchTool::Ellipse:               return 3;
    // A spline ends on Escape, not on a count: you keep clicking until the
    // shape is right. Zero means "the session decides", and the chaining rule
    // below keeps the points accumulating.
    case SketchTool::SplineFit:
    case SketchTool::SplineControl:         return 0;
    case SketchTool::SlotCenterToCenter:    return 3;
    case SketchTool::SlotOverall:           return 3;
    case SketchTool::SlotCenterPoint:       return 3;
    case SketchTool::SlotArc3Point:
    case SketchTool::SlotArcCenter:         return 4;
    case SketchTool::LineMidpoint:          return 2;
    case SketchTool::Circle2Tangent:
    case SketchTool::Circle3Tangent:        return 3;
    case SketchTool::Conic:                 return 3;
    case SketchTool::BlendCurve:
    case SketchTool::SketchChamfer:         return 2;
    case SketchTool::SplineInsertPoint:     return 1;
    // Modify tools act on one pick each.
    case SketchTool::Trim:
    case SketchTool::Extend:
    case SketchTool::Break:
    case SketchTool::Offset:                return 1;
    case SketchTool::SketchFillet:          return 2;
    case SketchTool::MirrorGeometry:        return 1;
    case SketchTool::Dimension:             return 0;   // its own pick-then-place flow
    default:                                return 0;   // constraint tools
  }
}

bool isConstraintTool(SketchTool t) {
  switch (t) {
    case SketchTool::ConHorizVert:
    case SketchTool::ConCoincident:
    case SketchTool::ConTangent:
    case SketchTool::ConEqual:
    case SketchTool::ConParallel:
    case SketchTool::ConPerpendicular:
    case SketchTool::ConFix:
    case SketchTool::ConMidpoint:
    case SketchTool::ConConcentric:
    case SketchTool::ConCollinear:
    case SketchTool::ConSymmetry:
    case SketchTool::ConCurvature:
      return true;
    default:
      return false;
  }
}

bool isChainingTool(SketchTool t) {
  return t == SketchTool::Line || t == SketchTool::Polyline;
}

bool isSplineTool(SketchTool t) {
  return t == SketchTool::SplineFit || t == SketchTool::SplineControl;
}

bool SketchSession::rubberIsCircle() const {
  switch (myTool) {
    case SketchTool::CircleCenterDiameter:
    case SketchTool::Circle2Point:
    case SketchTool::Circle3Point:
    case SketchTool::PolygonInscribed:
    case SketchTool::PolygonCircumscribed:
    case SketchTool::Ellipse:
      return true;
    default:
      return false;
  }
}

// --------------------------------------------------------------- preview

namespace {
// The circle through three points. Returns false when they are collinear,
// which is the case a three-point tool must refuse rather than divide by zero
// through.
bool circleFrom3(double x1, double y1, double x2, double y2,
                 double x3, double y3, double& cx, double& cy, double& r) {
  const double d = 2 * (x1 * (y2 - y3) + x2 * (y3 - y1) + x3 * (y1 - y2));
  if (std::fabs(d) < 1e-12) return false;
  const double s1 = x1 * x1 + y1 * y1, s2 = x2 * x2 + y2 * y2, s3 = x3 * x3 + y3 * y3;
  cx = (s1 * (y2 - y3) + s2 * (y3 - y1) + s3 * (y1 - y2)) / d;
  cy = (s1 * (x3 - x2) + s2 * (x1 - x3) + s3 * (x2 - x1)) / d;
  r  = std::hypot(x1 - cx, y1 - cy);
  return r > 1e-9;
}

// The kernel stores an arc as centre, radius and two ANGLES, and sweeps CCW
// from the first to the second. There is no direction flag, so a clockwise arc
// can only be expressed by swapping its ends -- and getting that wrong draws
// the COMPLEMENT of the arc the user asked for, which is how a slot came out
// with its end caps bowing inward.
//
// Returns the (start, end) pair whose CCW sweep passes through `through`.
std::pair<double,double> ccwArcThrough(double a0, double a1, double through) {
  auto norm = [](double a) {
    while (a < 0) a += 2 * M_PI;
    while (a >= 2 * M_PI) a -= 2 * M_PI;
    return a;
  };
  const double s = norm(a0), e = norm(a1), t = norm(through);
  const double sweep = norm(e - s);
  const double toMid = norm(t - s);
  return (toMid <= sweep) ? std::make_pair(a0, a1) : std::make_pair(a1, a0);
}

std::vector<std::pair<double,double>> polygonPoints(double cx, double cy,
                                                    double px, double py,
                                                    int sides, bool circumscribed) {
  std::vector<std::pair<double,double>> out;
  double r = std::hypot(px - cx, py - cy);
  const double a0 = std::atan2(py - cy, px - cx);
  // Circumscribed: the click sets the apothem, so the vertices sit further out.
  if (circumscribed && sides >= 3) r /= std::cos(M_PI / sides);
  for (int i = 0; i < sides; ++i) {
    const double a = a0 + 2 * M_PI * i / sides;
    out.emplace_back(cx + r * std::cos(a), cy + r * std::sin(a));
  }
  return out;
}
}  // namespace

namespace {
// One end of a line moved to a new place, the line staying the line it was.
// Deleting it and drawing a shorter one in its place -- which is how a corner
// was rounded, chamfered or extended -- threw away everything that was known
// about the line: that it was horizontal, what it was joined to at its other
// end, its dimensions. Only what held the END that moves has to go: what
// joined it, pinned it, or measured to it. Returns how many constraints went.
int moveLineEnd(fc::sketch::Sketch& sk, fc::sketch::EntityId id, int end, double tx, double ty) {
  using fc::sketch::ConstraintType;
  std::vector<fc::sketch::ConstraintId> gone;
  for (const auto& c : sk.constraints()) {
    bool holds = false;
    for (std::size_t i = 0; i < c.operands.size() && i < c.operandPart.size(); ++i) {
      if (c.operands[i] != id || c.operandPart[i] != end) continue;
      switch (c.type) {
        case ConstraintType::Coincident: case ConstraintType::Distance: case ConstraintType::DistanceX:
        case ConstraintType::DistanceY: case ConstraintType::CoordinateX: case ConstraintType::CoordinateY:
        case ConstraintType::Symmetric:
          holds = true;
          break;
        case ConstraintType::PointOnObject:
          holds = i == 0;                 // this end lying on something, not something lying on this line
          break;
        default: break;
      }
    }
    // A length is measured between both ends: part 0 and part 1 of the one line.
    if (c.type == ConstraintType::Distance && c.operands.size() == 2 && c.operands[0] == id && c.operands[1] == id) holds = true;
    if (holds) gone.push_back(c.id);
  }
  for (auto cid : gone) sk.removeConstraint(cid);
  // A copy in an offset keeps its place beside its original, but this end of
  // it is no longer held across from the original's end: it is going
  // somewhere else, and would be pulled straight back.
  sk.releaseOffsetEnd(id, end);
  // And a line brought in from the model stops following it: the next
  // rebuild would put the end straight back where the model has it. It is an
  // ordinary guide line from here, as Break Link leaves one.
  if (const fc::sketch::Entity* e = sk.entity(id); e && !e->projected.empty() && e->projected != "origin")
    sk.setProjected(id, std::string());
  double x1, y1, x2, y2;
  if (!sk.lineOf(id, x1, y1, x2, y2)) return int(gone.size());
  if (end == 0) { x1 = tx; y1 = ty; } else { x2 = tx; y2 = ty; }
  sk.placeLine(id, x1, y1, x2, y2);
  return int(gone.size());
}
}  // namespace

namespace {
// What held one end of a line -- its joins, a pin -- handed to an end of
// another line: the far half of a line that has been cut in two keeps what
// the far end of the whole line was joined to.
void handOverEnd(fc::sketch::Sketch& sk, fc::sketch::EntityId from, int fromEnd, fc::sketch::EntityId to, int toEnd) {
  using fc::sketch::ConstraintType;
  struct Again { ConstraintType type; std::vector<fc::sketch::EntityId> ops; std::vector<int> parts; double value; };
  std::vector<Again> again;
  std::vector<fc::sketch::ConstraintId> gone;
  for (const auto& c : sk.constraints()) {
    if (c.type != ConstraintType::Coincident && c.type != ConstraintType::PointOnObject &&
        c.type != ConstraintType::CoordinateX && c.type != ConstraintType::CoordinateY) continue;
    Again a{c.type, c.operands, c.operandPart, c.value};
    a.parts.resize(a.ops.size(), 0);
    bool touches = false;
    for (std::size_t i = 0; i < a.ops.size(); ++i) {
      if (a.ops[i] != from || a.parts[i] != fromEnd) continue;
      if (c.type == ConstraintType::PointOnObject && i != 0) continue;
      a.ops[i] = to;
      a.parts[i] = toEnd;
      touches = true;
    }
    if (!touches) continue;
    gone.push_back(c.id);
    again.push_back(std::move(a));
  }
  for (auto cid : gone) sk.removeConstraint(cid);
  for (const auto& a : again) sk.constrain(a.type, a.ops, a.parts, a.value);
}

// A new piece of a line runs the way the line did: level if it was level,
// upright if it was upright.
void sameBearing(fc::sketch::Sketch& sk, fc::sketch::EntityId from, fc::sketch::EntityId to) {
  using fc::sketch::ConstraintType;
  std::vector<ConstraintType> add;
  for (const auto& c : sk.constraints())
    if ((c.type == ConstraintType::Horizontal || c.type == ConstraintType::Vertical) && c.operands.size() == 1 && c.operands[0] == from)
      add.push_back(c.type);
  for (auto t : add) sk.constrain(t, {to});
}
}  // namespace

namespace {
// The arc that leaves the end of a line smoothly and passes through a point:
// which line and which of its ends (the one under the first click), and the
// arc itself, counter-clockwise from a0 to a1 as the kernel sweeps it.
struct TangentArc {
  fc::sketch::EntityId line = 0;
  int end = 1;
  double cx = 0, cy = 0, r = 0, a0 = 0, a1 = 0;
  bool right = false;      // it turns clockwise away from the line: the line is at its far end
};
bool tangentArcFrom(const fc::sketch::Sketch& sk, double tol, double x0, double y0, double cu, double cv, TangentArc& out) {
  using fc::sketch::GeomType;
  double best = tol, ex = 0, ey = 0, tx = 0, ty = 0;
  for (const fc::sketch::Entity& e : sk.entities()) {
    if (e.type != GeomType::Line) continue;
    double x1, y1, x2, y2;
    if (!sk.lineOf(e.id, x1, y1, x2, y2)) continue;
    for (int part : {1, 0}) {
      const double px = part ? x2 : x1, py = part ? y2 : y1;
      const double d = std::hypot(px - x0, py - y0);
      if (d > best) continue;
      best = d;
      out.line = e.id;
      out.end = part;
      ex = px; ey = py;
      // The way the line runs INTO that end.
      tx = part ? x2 - x1 : x1 - x2;
      ty = part ? y2 - y1 : y1 - y2;
    }
  }
  const double tl = std::hypot(tx, ty);
  if (!out.line || tl < 1e-9) return false;
  // The centre is on the normal through the line's end, as far from the end
  // as from the point.
  const double nx = -ty / tl, ny = tx / tl;
  const double dx = cu - ex, dy = cv - ey;
  const double across = nx * dx + ny * dy;
  if (std::fabs(across) < 1e-9) return false;
  const double k = (dx * dx + dy * dy) / (2 * across);
  out.cx = ex + nx * k;
  out.cy = ey + ny * k;
  out.r = std::fabs(k);
  out.a0 = std::atan2(ey - out.cy, ex - out.cx);
  out.a1 = std::atan2(cv - out.cy, cu - out.cx);
  out.right = tx * dy - ty * dx < 0;
  if (out.right) std::swap(out.a0, out.a1);
  return true;
}
}  // namespace

SketchSession::Preview SketchSession::preview() const {
  Preview p;
  if (!myActive || myPts.empty()) return p;
  const double cu = myCurU, cv = myCurV;
  const auto& q = myPts;
  const double x0 = q[0].first, y0 = q[0].second;

  switch (myTool) {
    case SketchTool::Line:
    case SketchTool::Polyline:
      p.polyline = {{x0, y0}, {cu, cv}};
      break;
    case SketchTool::Rectangle2Point:
    case SketchTool::Text:                  // the box the text will stand in
      p.polyline = {{x0, y0}, {cu, y0}, {cu, cv}, {x0, cv}};
      p.closed = true;
      break;
    case SketchTool::RectangleCenter: {
      const double dx = cu - x0, dy = cv - y0;
      p.polyline = {{x0 - dx, y0 - dy}, {x0 + dx, y0 - dy},
                    {x0 + dx, y0 + dy}, {x0 - dx, y0 + dy}};
      p.closed = true;
      break;
    }
    case SketchTool::Rectangle3Point: {
      if (q.size() == 1) { p.polyline = {{x0, y0}, {cu, cv}}; break; }
      // Two clicks set one edge; the third sets the width perpendicular to it.
      const double ax = q[1].first - x0, ay = q[1].second - y0;
      const double len = std::hypot(ax, ay);
      if (len < 1e-9) break;
      const double nx = -ay / len, ny = ax / len;
      const double w = (cu - q[1].first) * nx + (cv - q[1].second) * ny;
      p.polyline = {{x0, y0}, {q[1].first, q[1].second},
                    {q[1].first + nx * w, q[1].second + ny * w},
                    {x0 + nx * w, y0 + ny * w}};
      p.closed = true;
      break;
    }
    case SketchTool::CircleCenterDiameter:
      p.circles.emplace_back(x0, y0, std::hypot(cu - x0, cv - y0));
      break;
    case SketchTool::Circle2Point:
      p.circles.emplace_back((x0 + cu) / 2, (y0 + cv) / 2,
                             std::hypot(cu - x0, cv - y0) / 2);
      break;
    case SketchTool::Circle3Point: {
      if (q.size() < 2) { p.polyline = {{x0, y0}, {cu, cv}}; break; }
      double cx, cy, r;
      if (circleFrom3(x0, y0, q[1].first, q[1].second, cu, cv, cx, cy, r))
        p.circles.emplace_back(cx, cy, r);
      break;
    }
    case SketchTool::Arc3Point: {
      if (q.size() < 2) { p.polyline = {{x0, y0}, {cu, cv}}; break; }
      double cx, cy, r;
      if (circleFrom3(x0, y0, cu, cv, q[1].first, q[1].second, cx, cy, r)) {
        const auto ends = ccwArcThrough(std::atan2(y0 - cy, x0 - cx),
                                        std::atan2(q[1].second - cy, q[1].first - cx),
                                        std::atan2(cv - cy, cu - cx));
        p.arcs.emplace_back(cx, cy, r, ends.first, ends.second);
      }
      break;
    }
    case SketchTool::ArcCenterPoint: {
      const double r = std::hypot(q.size() > 1 ? q[1].first - x0 : cu - x0,
                                  q.size() > 1 ? q[1].second - y0 : cv - y0);
      if (q.size() == 1) { p.circles.emplace_back(x0, y0, r); break; }
      p.arcs.emplace_back(x0, y0, r, std::atan2(q[1].second - y0, q[1].first - x0),
                          std::atan2(cv - y0, cu - x0));
      break;
    }
    case SketchTool::ArcTangent: {
      // The arc as it will be drawn, not a chord of it.
      TangentArc ta;
      if (mySketch && tangentArcFrom(*mySketch, std::max(snapTol(), 1e-6), x0, y0, cu, cv, ta))
        p.arcs.emplace_back(ta.cx, ta.cy, ta.r, ta.a0, ta.a1);
      else
        p.polyline = {{x0, y0}, {cu, cv}};
      break;
    }
    case SketchTool::SplineFit:
    case SketchTool::SplineControl: {
      // The control POLYGON while drawing, which is what tells you where the
      // next click will pull the curve. Sampling the curve itself here would
      // hide the poles, and the poles are the thing being placed.
      p.polyline.assign(q.begin(), q.end());
      p.polyline.emplace_back(cu, cv);
      break;
    }

    case SketchTool::Ellipse: {
      if (q.size() == 1) { p.polyline = {{x0, y0}, {cu, cv}}; break; }
      const double ax = q[1].first - x0, ay = q[1].second - y0;
      const double radMaj = std::hypot(ax, ay);
      if (radMaj < 1e-9) break;
      const double ux = ax / radMaj, uy = ay / radMaj;
      const double radMin = std::fabs((cu - x0) * -uy + (cv - y0) * ux);
      if (radMin < 1e-9) break;
      // Sampled, because Preview carries lines, circles and arcs -- an
      // ellipse drawn as a 48-gon is indistinguishable at any zoom a user
      // previews at, and it keeps the overlay free of a fourth shape kind.
      for (int k = 0; k <= 48; ++k) {
        const double t = 2 * M_PI * k / 48;
        p.polyline.emplace_back(
            x0 + radMaj * std::cos(t) * ux - radMin * std::sin(t) * uy,
            y0 + radMaj * std::cos(t) * uy + radMin * std::sin(t) * ux);
      }
      p.closed = true;
      break;
    }

    case SketchTool::PolygonInscribed:
    case SketchTool::PolygonCircumscribed:
      p.polyline = polygonPoints(x0, y0, cu, cv, myPolygonSides,
                                 myTool == SketchTool::PolygonCircumscribed);
      p.closed = true;
      break;
    case SketchTool::PolygonEdge: {
      // The two clicks are one edge; the polygon is built on it.
      const double ex = cu - x0, ey = cv - y0;
      const double len = std::hypot(ex, ey);
      if (len < 1e-9) break;
      const double apo = len / (2 * std::tan(M_PI / myPolygonSides));
      const double mx = (x0 + cu) / 2, my = (y0 + cv) / 2;
      const double nx = -ey / len, ny = ex / len;
      p.polyline = polygonPoints(mx + nx * apo, my + ny * apo, x0, y0,
                                 myPolygonSides, false);
      p.closed = true;
      break;
    }
    case SketchTool::SlotCenterToCenter:
    case SketchTool::SlotOverall: {
      if (q.size() == 1) { p.polyline = {{x0, y0}, {cu, cv}}; break; }
      double ax = x0, ay = y0, bx = q[1].first, by = q[1].second;
      const double dx = bx - ax, dy = by - ay;
      const double len = std::hypot(dx, dy);
      if (len < 1e-9) break;
      const double ux = dx / len, uy = dy / len, nx = -uy, ny = ux;
      double w = std::fabs((cu - ax) * nx + (cv - ay) * ny);
      if (myTool == SketchTool::SlotOverall) {
        // The two clicks are the OVERALL extent, so the arc centres pull in by
        // the radius at each end.
        if (w > len / 2) w = len / 2;
        ax += ux * w; ay += uy * w; bx -= ux * w; by -= uy * w;
      }
      p.polyline = {{ax - nx * w, ay - ny * w}, {bx - nx * w, by - ny * w}};
      p.arcs.emplace_back(bx, by, w, std::atan2(-ny, -nx), std::atan2(ny, nx));
      p.arcs.emplace_back(ax, ay, w, std::atan2(ny, nx), std::atan2(-ny, -nx));
      break;
    }
    default:
      p.polyline = {{x0, y0}, {cu, cv}};
      break;
  }
  return p;
}

// --------------------------------------------------------------- building

namespace {
// Chain a closed loop of lines: coincident at every shared corner. Building
// the loop WITHOUT these leaves four lines that merely look like a rectangle
// and come apart the first time anything is dimensioned.
void closeLoop(fc::sketch::Sketch& sk, const std::vector<EntityId>& lines) {
  const std::size_t n = lines.size();
  for (std::size_t i = 0; i < n; ++i)
    sk.constrain(ConstraintType::Coincident,
                 {lines[i], lines[(i + 1) % n]}, {1, 0});
}

// Take an entity out of the sketch with what goes with it. A text's box goes
// with the text. A text whose box is losing a line is first taken out of the
// box, to stay standing where it is -- not thrown back to a corner of what is
// left. Returns how many constraints went.
std::size_t removeWithBox(fc::sketch::Sketch& sk, EntityId id) {
  std::size_t lost = 0;
  if (const Entity* e = sk.entity(id); e && e->type == GeomType::Text) {
    const std::vector<EntityId> box = e->textBox;
    for (EntityId line : box) lost += sk.removeEntity(line).size();
  } else if (const EntityId text = sk.textOfFrame(id)) {
    fc::unboxText(sk, text);
  }
  return lost + sk.removeEntity(id).size();
}
}  // namespace

namespace {
// Poles of the clamped uniform cubic B-spline (the kind the sketch stores)
// that passes through `pts`, with natural ends. One pole per point plus two.
std::vector<std::pair<double,double>> interpolatePoles(const std::vector<std::pair<double,double>>& pts) {
  const int n = int(pts.size());
  if (n < 2) return {};
  if (n == 2) return pts;
  const int m = n + 2, deg = 3;
  auto basis = [&](int j, double t) {
    // De Boor on a unit pole: the j-th basis function at t.
    auto knot = [&](int i) { return i <= deg ? 0.0 : i >= m ? double(m - deg) : double(i - deg); };
    t = std::clamp(t, 0.0, double(m - deg));
    int k = deg;
    while (k < m - 1 && t >= knot(k + 1)) ++k;
    double d[4];
    for (int r = 0; r <= deg; ++r) d[r] = (r + k - deg) == j ? 1.0 : 0.0;
    for (int r = 1; r <= deg; ++r)
      for (int q = deg; q >= r; --q) {
        const double lo = knot(q + k - deg), hi = knot(q + 1 + k - r);
        const double a = hi > lo ? (t - lo) / (hi - lo) : 0.0;
        d[q] = d[q - 1] * (1 - a) + d[q] * a;
      }
    return d[deg];
  };
  std::vector<std::vector<double>> A(std::size_t(m), std::vector<double>(std::size_t(m), 0.0));
  std::vector<double> bx(std::size_t(m), 0.0), by(std::size_t(m), 0.0);
  for (int i = 0; i < n; ++i) {
    for (int j = 0; j < m; ++j) A[std::size_t(i)][std::size_t(j)] = basis(j, double(i));
    bx[std::size_t(i)] = pts[std::size_t(i)].first;
    by[std::size_t(i)] = pts[std::size_t(i)].second;
  }
  const double h = 1e-3, T = double(n - 1);
  for (int j = 0; j < m; ++j) {
    A[std::size_t(n)][std::size_t(j)] = basis(j, 0) - 2 * basis(j, h) + basis(j, 2 * h);
    A[std::size_t(n + 1)][std::size_t(j)] = basis(j, T) - 2 * basis(j, T - h) + basis(j, T - 2 * h);
  }
  // Gaussian elimination with partial pivoting, both right-hand sides.
  for (int c = 0; c < m; ++c) {
    int piv = c;
    for (int r = c + 1; r < m; ++r) if (std::fabs(A[std::size_t(r)][std::size_t(c)]) > std::fabs(A[std::size_t(piv)][std::size_t(c)])) piv = r;
    if (std::fabs(A[std::size_t(piv)][std::size_t(c)]) < 1e-14) return pts;
    std::swap(A[std::size_t(c)], A[std::size_t(piv)]);
    std::swap(bx[std::size_t(c)], bx[std::size_t(piv)]);
    std::swap(by[std::size_t(c)], by[std::size_t(piv)]);
    for (int r = 0; r < m; ++r) {
      if (r == c) continue;
      const double f = A[std::size_t(r)][std::size_t(c)] / A[std::size_t(c)][std::size_t(c)];
      if (f == 0) continue;
      for (int k = c; k < m; ++k) A[std::size_t(r)][std::size_t(k)] -= f * A[std::size_t(c)][std::size_t(k)];
      bx[std::size_t(r)] -= f * bx[std::size_t(c)];
      by[std::size_t(r)] -= f * by[std::size_t(c)];
    }
  }
  auto poles = std::vector<std::pair<double,double>>(std::size_t(m));
  for (int i = 0; i < m; ++i)
    poles[std::size_t(i)] = {bx[std::size_t(i)] / A[std::size_t(i)][std::size_t(i)], by[std::size_t(i)] / A[std::size_t(i)][std::size_t(i)]};
  return poles;
}
}  // namespace

namespace {
// --- what the Offset tool needs to know about the curves it made ----------

// The angle, about the arc's centre, of one end of an arc.
bool arcEndAngle(const fc::sketch::Sketch& sk, EntityId id, int end, double& a) {
  double cx, cy, r, x, y;
  if (!sk.circleOf(id, cx, cy, r) || !sk.pointAt(id, end, x, y)) return false;
  a = std::atan2(y - cy, x - cx);
  return true;
}

// Which way a line or an arc is heading at one of its ends.
bool endHeading(const fc::sketch::Sketch& sk, EntityId id, int end, double& dx, double& dy) {
  double x1, y1, x2, y2;
  if (sk.lineOf(id, x1, y1, x2, y2)) {
    const double l = std::hypot(x2 - x1, y2 - y1);
    if (l < 1e-12) return false;
    dx = (x2 - x1) / l; dy = (y2 - y1) / l;
    return true;
  }
  double cx, cy, r, px, py;
  const Entity* e = sk.entity(id);
  if (!e || e->type != GeomType::Arc || !sk.circleOf(id, cx, cy, r) || r < 1e-12 || !sk.pointAt(id, end, px, py)) return false;
  dx = -(py - cy) / r; dy = (px - cx) / r;
  return true;
}

// The curve among `sources` that `copy` is the offset of, by `d`: for a line
// the one it runs beside at that distance, for an arc the one it shares a
// centre with. None for a spline, or for a corner the offset had to invent.
EntityId offsetSource(const fc::sketch::Sketch& sk, EntityId copy, const std::vector<EntityId>& sources,
                      double d, double tol) {
  const Entity* ne = sk.entity(copy);
  if (!ne || (ne->type != GeomType::Line && ne->type != GeomType::Arc)) return 0;
  EntityId best = 0;
  double bestMiss = 1e300;
  for (EntityId s : sources) {
    const Entity* se = sk.entity(s);
    if (!se || se->type != ne->type) continue;
    double miss = 0;
    if (ne->type == GeomType::Line) {
      double a1, b1, a2, b2, x1, y1, x2, y2;
      if (!sk.lineOf(copy, a1, b1, a2, b2) || !sk.lineOf(s, x1, y1, x2, y2)) continue;
      const double dx = x2 - x1, dy = y2 - y1, len = std::hypot(dx, dy), nl = std::hypot(a2 - a1, b2 - b1);
      if (len < 1e-12 || nl < 1e-12) continue;
      if (std::fabs(dx * (b2 - b1) - dy * (a2 - a1)) > 1e-7 * len * nl) continue;            // not beside it
      const double mx = (a1 + a2) / 2, my = (b1 + b2) / 2;
      if (std::fabs(std::fabs(dx * (my - y1) - dy * (mx - x1)) / len - d) > tol) continue;   // not that far off
      // Of several that qualify, the one the middle of the copy is beside.
      const double t = ((mx - x1) * dx + (my - y1) * dy) / (len * len);
      miss = t < 0 ? -t * len : t > 1 ? (t - 1) * len : 0;
    } else {
      double cx, cy, r, sx, sy, sr, n0, n1, s0, s1;
      if (!sk.circleOf(copy, cx, cy, r) || !sk.circleOf(s, sx, sy, sr)) continue;
      if (std::hypot(cx - sx, cy - sy) > tol || std::fabs(std::fabs(r - sr) - d) > tol) continue;
      if (!arcEndAngle(sk, copy, 0, n0) || !arcEndAngle(sk, copy, 1, n1) ||
          !arcEndAngle(sk, s, 0, s0) || !arcEndAngle(sk, s, 1, s1)) continue;
      auto turn = [](double a) { while (a < 0) a += 2 * M_PI; while (a >= 2 * M_PI) a -= 2 * M_PI; return a; };
      const double mid = turn(n0 + turn(n1 - n0) / 2 - s0), span = turn(s1 - s0);
      miss = mid <= span ? 0 : std::min(mid - span, 2 * M_PI - mid) * sr;
    }
    if (miss < bestMiss) { bestMiss = miss; best = s; }
  }
  return best;
}

// Whether an end of a copy sits square across from the end of its source it
// goes with -- where an offset puts it, unless the corner there was cut back
// or run on to meet the next curve.
bool squareAcross(const fc::sketch::Sketch& sk, EntityId src, EntityId copy, int end, double tol) {
  double x1, y1, x2, y2, a1, b1, a2, b2;
  if (sk.lineOf(src, x1, y1, x2, y2) && sk.lineOf(copy, a1, b1, a2, b2)) {
    const double dx = x2 - x1, dy = y2 - y1, len = std::hypot(dx, dy);
    if (len < 1e-12) return false;
    const bool rev = dx * (a2 - a1) + dy * (b2 - b1) < 0;
    const bool atEnd = (end == 0) == rev;
    const double px = end == 0 ? a1 : a2, py = end == 0 ? b1 : b2;
    const double qx = atEnd ? x2 : x1, qy = atEnd ? y2 : y1;
    return std::fabs((px - qx) * dx + (py - qy) * dy) / len < tol;
  }
  double sa, na, cx, cy, r;
  if (!arcEndAngle(sk, src, end, sa) || !arcEndAngle(sk, copy, end, na) || !sk.circleOf(copy, cx, cy, r)) return false;
  return std::fabs(std::remainder(na - sa, 2 * M_PI)) * r < tol;
}
}  // namespace

bool SketchSession::commitTool(bool ctrl) {
  if (!myActive) return false;
  const auto& q = myPts;
  if (q.empty()) return false;
  markUndo();
  const double x0 = q[0].first, y0 = q[0].second;
  std::vector<EntityId> made;
  auto* sk = mySketch;

  auto line = [&](double ax, double ay, double bx, double by) {
    if (std::hypot(bx - ax, by - ay) < 1e-9) return EntityId(0);
    const EntityId id = sk->addLine(ax, ay, bx, by);
    if (myConstruction) sk->setConstruction(id, true);
    made.push_back(id);
    return id;
  };
  auto circle = [&](double cx, double cy, double r) {
    if (r < 1e-9) return EntityId(0);
    const EntityId id = sk->addCircle(cx, cy, r);
    if (myConstruction) sk->setConstruction(id, true);
    made.push_back(id);
    return id;
  };
  auto arc = [&](double cx, double cy, double r, double a0, double a1) {
    if (r < 1e-9) return EntityId(0);
    const EntityId id = sk->addArc(cx, cy, r, a0, a1);
    if (myConstruction) sk->setConstruction(id, true);
    made.push_back(id);
    return id;
  };

  const double cu = q.back().first, cv = q.back().second;
  EntityId rectW = 0, rectH = 0;
  // Set by a tool that has itself said everything there is to say about what
  // it made (a rounded corner, an offset): nothing is inferred on top of it.
  bool tied = false;

  switch (myTool) {
    case SketchTool::Point:
      made.push_back(sk->addPoint(x0, y0));
      break;

    case SketchTool::Line:
    case SketchTool::Polyline:
      line(x0, y0, cu, cv);
      break;

    case SketchTool::Rectangle2Point:
    case SketchTool::RectangleCenter: {
      double ax = x0, ay = y0, bx = cu, by = cv;
      if (myTool == SketchTool::RectangleCenter) {
        const double dx = cu - x0, dy = cv - y0;
        ax = x0 - dx; ay = y0 - dy; bx = x0 + dx; by = y0 + dy;
      }
      if (std::fabs(bx - ax) < 1e-9 || std::fabs(by - ay) < 1e-9) return false;
      const EntityId b = line(ax, ay, bx, ay);
      const EntityId r = line(bx, ay, bx, by);
      const EntityId t = line(bx, by, ax, by);
      const EntityId l = line(ax, by, ax, ay);
      if (!b || !r || !t || !l) return false;
      closeLoop(*sk, {b, r, t, l});
      rectW = b; rectH = r;
      // Axis alignment is what makes it a rectangle rather than a quadrilateral.
      sk->constrain(ConstraintType::Horizontal, {b});
      sk->constrain(ConstraintType::Horizontal, {t});
      sk->constrain(ConstraintType::Vertical,   {l});
      sk->constrain(ConstraintType::Vertical,   {r});
      if (myTool == SketchTool::RectangleCenter) {
        // The centre is the construction anchor: without it the rectangle
        // slides off the point that defined it.
        const EntityId c = sk->addPoint(x0, y0);
        sk->setConstruction(c, true);
        // Opposite corners symmetric about the centre point pins the
        // rectangle to the point that defined it; without this the whole
        // profile slides the first time an edge is dimensioned.
        sk->constrain(ConstraintType::Symmetric, {b, t, c}, {0, 0, 0});
        made.push_back(c);
      }
      break;
    }

    case SketchTool::Rectangle3Point: {
      if (q.size() < 3) return false;
      const double ax = q[1].first - x0, ay = q[1].second - y0;
      const double len = std::hypot(ax, ay);
      if (len < 1e-9) return false;
      const double nx = -ay / len, ny = ax / len;
      const double w = (q[2].first - q[1].first) * nx + (q[2].second - q[1].second) * ny;
      if (std::fabs(w) < 1e-9) return false;
      const EntityId e0 = line(x0, y0, q[1].first, q[1].second);
      const EntityId e1 = line(q[1].first, q[1].second,
                               q[1].first + nx * w, q[1].second + ny * w);
      const EntityId e2 = line(q[1].first + nx * w, q[1].second + ny * w,
                               x0 + nx * w, y0 + ny * w);
      const EntityId e3 = line(x0 + nx * w, y0 + ny * w, x0, y0);
      if (!e0 || !e1 || !e2 || !e3) return false;
      closeLoop(*sk, {e0, e1, e2, e3});
      sk->constrain(ConstraintType::Perpendicular, {e0, e1});
      sk->constrain(ConstraintType::Parallel,      {e0, e2});
      sk->constrain(ConstraintType::Parallel,      {e1, e3});
      break;
    }

    case SketchTool::CircleCenterDiameter:
      circle(x0, y0, std::hypot(cu - x0, cv - y0));
      break;
    case SketchTool::Circle2Point:
      circle((x0 + cu) / 2, (y0 + cv) / 2, std::hypot(cu - x0, cv - y0) / 2);
      break;
    case SketchTool::Circle3Point: {
      if (q.size() < 3) return false;
      double cx, cy, r;
      if (!circleFrom3(x0, y0, q[1].first, q[1].second, q[2].first, q[2].second,
                       cx, cy, r)) {
        emit message("No circle: collinear");
        return false;
      }
      circle(cx, cy, r);
      break;
    }

    case SketchTool::Arc3Point: {
      if (q.size() < 3) return false;
      // Clicks are start, end, then a point ON the arc -- Fusion's order.
      double cx, cy, r;
      if (!circleFrom3(x0, y0, q[2].first, q[2].second, q[1].first, q[1].second,
                       cx, cy, r)) {
        emit message("No arc: collinear");
        return false;
      }
      // Clicks are start, end, then a point ON the arc. That third point is
      // exactly what decides which of the two arcs between the ends was meant,
      // so it selects the sweep direction rather than being thrown away once
      // the circle is known.
      const auto ends = ccwArcThrough(std::atan2(y0 - cy, x0 - cx),
                                      std::atan2(q[1].second - cy, q[1].first - cx),
                                      std::atan2(q[2].second - cy, q[2].first - cx));
      arc(cx, cy, r, ends.first, ends.second);
      break;
    }
    case SketchTool::ArcCenterPoint: {
      if (q.size() < 3) return false;
      const double r = std::hypot(q[1].first - x0, q[1].second - y0);
      arc(x0, y0, r, std::atan2(q[1].second - y0, q[1].first - x0),
          std::atan2(q[2].second - y0, q[2].first - x0));
      break;
    }
    case SketchTool::ArcTangent: {
      // Tangent to the line whose end the arc starts on, through the new
      // point: the short way round, whichever way it turns. With no line end
      // under the first click this degrades to a line, and says so.
      TangentArc ta;
      if (!tangentArcFrom(*sk, std::max(snapTol(), 1e-6), x0, y0, cu, cv, ta)) {
        emit message(ta.line ? "No tangent arc: line drawn"
                             : "No tangent arc: line drawn");
        line(x0, y0, cu, cv);
        break;
      }
      const EntityId a = arc(ta.cx, ta.cy, ta.r, ta.a0, ta.a1);
      if (a) {
        // Joined first, so the tangency is taken at the point they share.
        sk->constrain(ConstraintType::Coincident, {ta.line, a}, {ta.end, ta.right ? 1 : 0});
        sk->constrain(ConstraintType::Tangent, {ta.line, a});
      }
      break;
    }

    case SketchTool::SplineFit:
    case SketchTool::SplineControl: {
      if (q.size() < 2) return false;
      // Control points are the poles; fit points are points the curve must
      // pass through, so the poles are solved for.
      // A fit point spline keeps its fit points (the poles follow them), so
      // they stay draggable and each can be given a tangent handle.
      std::vector<std::pair<double,double>> poles(q.begin(), q.end());
      const EntityId sp = myTool == SketchTool::SplineFit ? sk->addFitSpline(poles) : sk->addSpline(poles);
      if (!sp) { emit message("Not enough points"); return false; }
      if (myConstruction) sk->setConstruction(sp, true);
      made.push_back(sp);
      break;
    }

    case SketchTool::Ellipse: {
      if (q.size() < 3) return false;
      // Click 1 the centre, click 2 the end of the major axis, click 3 fixes
      // the minor radius by its perpendicular distance from that axis.
      const double ax = q[1].first - x0, ay = q[1].second - y0;
      const double radMaj = std::hypot(ax, ay);
      if (radMaj < 1e-9) return false;
      const double ux = ax / radMaj, uy = ay / radMaj;
      const double radMin =
          std::fabs((q[2].first - x0) * -uy + (q[2].second - y0) * ux);
      if (radMin < 1e-9 || radMin >= radMaj) {
        emit message("Not an ellipse");
        return false;
      }
      // planegcs parameterises an ellipse by a FOCUS, not by a minor axis
      // vector, so the focal distance is computed here once rather than the
      // solver rediscovering it on every solve.
      const double c = std::sqrt(radMaj * radMaj - radMin * radMin);
      const EntityId id2 = sk->addEllipse(x0, y0, x0 + ux * c, y0 + uy * c, radMin);
      if (myConstruction) sk->setConstruction(id2, true);
      made.push_back(id2);
      break;
    }

    case SketchTool::PolygonInscribed:
    case SketchTool::PolygonCircumscribed:
    case SketchTool::PolygonEdge: {
      std::vector<std::pair<double,double>> pts;
      if (myTool == SketchTool::PolygonEdge) {
        const double ex = cu - x0, ey = cv - y0;
        const double len = std::hypot(ex, ey);
        if (len < 1e-9) return false;
        const double apo = len / (2 * std::tan(M_PI / myPolygonSides));
        const double mx = (x0 + cu) / 2, my = (y0 + cv) / 2;
        const double nx = -ey / len, ny = ex / len;
        pts = polygonPoints(mx + nx * apo, my + ny * apo, x0, y0, myPolygonSides, false);
      } else {
        pts = polygonPoints(x0, y0, cu, cv, myPolygonSides,
                            myTool == SketchTool::PolygonCircumscribed);
      }
      if (pts.size() < 3) return false;
      std::vector<EntityId> edges;
      for (std::size_t i = 0; i < pts.size(); ++i) {
        const auto& a = pts[i];
        const auto& b = pts[(i + 1) % pts.size()];
        const EntityId e = line(a.first, a.second, b.first, b.second);
        if (!e) return false;
        edges.push_back(e);
      }
      closeLoop(*sk, edges);
      // Equal edges is what keeps it regular under a dimension change; a
      // polygon without it is just a closed loop that started out regular.
      for (std::size_t i = 1; i < edges.size(); ++i)
        sk->constrain(ConstraintType::Equal, {edges[0], edges[i]});
      // The centre, as construction geometry, so the polygon is anchored.
      if (myTool != SketchTool::PolygonEdge) {
        const EntityId c = sk->addPoint(x0, y0);
        sk->setConstruction(c, true);
        made.push_back(c);
      }
      break;
    }

    case SketchTool::SlotCenterToCenter:
    case SketchTool::SlotOverall: {
      if (q.size() < 3) return false;
      double ax = x0, ay = y0, bx = q[1].first, by = q[1].second;
      const double dx = bx - ax, dy = by - ay;
      const double len = std::hypot(dx, dy);
      if (len < 1e-9) return false;
      const double ux = dx / len, uy = dy / len, nx = -uy, ny = ux;
      double w = std::fabs((q[2].first - ax) * nx + (q[2].second - ay) * ny);
      if (w < 1e-9) return false;
      if (myTool == SketchTool::SlotOverall) {
        if (w > len / 2 - 1e-9) w = len / 2 - 1e-9;
        ax += ux * w; ay += uy * w; bx -= ux * w; by -= uy * w;
      }
      // The loop runs BOTTOM side, right cap, TOP side, left cap, so that each
      // cap is a counter-clockwise sweep through the outward direction. Built
      // the other way round the caps are still valid arcs -- they just bow
      // into the slot instead of closing its ends.
      const EntityId s1 = line(ax - nx * w, ay - ny * w, bx - nx * w, by - ny * w);
      const EntityId c1 = arc(bx, by, w, std::atan2(-ny, -nx), std::atan2(ny, nx));
      const EntityId s2 = line(bx + nx * w, by + ny * w, ax + nx * w, ay + ny * w);
      const EntityId c2 = arc(ax, ay, w, std::atan2(ny, nx), std::atan2(-ny, -nx));
      if (!s1 || !s2 || !c1 || !c2) return false;
      sk->constrain(ConstraintType::Coincident, {s1, c1}, {1, 0});
      sk->constrain(ConstraintType::Coincident, {c1, s2}, {1, 0});
      sk->constrain(ConstraintType::Coincident, {s2, c2}, {1, 0});
      sk->constrain(ConstraintType::Coincident, {c2, s1}, {1, 0});
      sk->constrain(ConstraintType::Tangent, {s1, c1});
      sk->constrain(ConstraintType::Tangent, {c1, s2});
      sk->constrain(ConstraintType::Tangent, {s2, c2});
      sk->constrain(ConstraintType::Tangent, {c2, s1});
      sk->constrain(ConstraintType::Equal,   {c1, c2});
      // NO Parallel between the two sides. With both lines tangent to both
      // caps and the caps equal in radius, parallel is already implied -- and
      // adding it makes the slot report Redundant the moment tangency is
      // actually enforced. It was invisible while tangency on an arc was
      // silently dropped, which is how a redundant constraint hides.
      break;
    }

    case SketchTool::LineMidpoint: {
      // The first click is the middle, the second an end; the line runs as
      // far the other way, with a construction point pinned at its middle.
      const EntityId l = line(2 * x0 - cu, 2 * y0 - cv, cu, cv);
      if (!l) return false;
      const EntityId mpt = sk->addPoint(x0, y0);
      sk->setConstruction(mpt, true);
      sk->constrain(ConstraintType::Symmetric, {l, l, mpt}, {0, 1, 0});
      made.push_back(mpt);
      break;
    }

    case SketchTool::SlotCenterPoint:
    case SketchTool::SlotArc3Point:
    case SketchTool::SlotArcCenter: {
      std::vector<EntityId> loop;
      if (myTool == SketchTool::SlotCenterPoint) {
        // Middle, one end's centre, width: the straight slot built about its middle.
        if (q.size() < 3) return false;
        const double ax = 2 * x0 - q[1].first, ay = 2 * y0 - q[1].second, bx = q[1].first, by = q[1].second;
        const double dx = bx - ax, dy = by - ay, len = std::hypot(dx, dy);
        if (len < 1e-9) return false;
        const double nx = -dy / len, ny = dx / len;
        const double w = std::fabs((q[2].first - x0) * nx + (q[2].second - y0) * ny);
        if (w < 1e-9) return false;
        loop = {line(ax - nx * w, ay - ny * w, bx - nx * w, by - ny * w),
                arc(bx, by, w, std::atan2(-ny, -nx), std::atan2(ny, nx)),
                line(bx + nx * w, by + ny * w, ax + nx * w, ay + ny * w),
                arc(ax, ay, w, std::atan2(ny, nx), std::atan2(-ny, -nx))};
      } else {
        // An arc for the slot's centreline, then its half width.
        if (q.size() < 4) return false;
        double cx, cy, R, a0, a1;
        if (myTool == SketchTool::SlotArcCenter) {
          cx = x0; cy = y0;
          R = std::hypot(q[1].first - cx, q[1].second - cy);
          a0 = std::atan2(q[1].second - cy, q[1].first - cx);
          a1 = std::atan2(q[2].second - cy, q[2].first - cx);
        } else {
          // Start, end, a point on the arc: the circle through all three.
          const double ax = x0, ay = y0, bx = q[1].first, by = q[1].second, mx = q[2].first, my = q[2].second;
          const double d = 2 * (ax * (by - my) + bx * (my - ay) + mx * (ay - by));
          if (std::fabs(d) < 1e-12) return false;
          cx = ((ax * ax + ay * ay) * (by - my) + (bx * bx + by * by) * (my - ay) + (mx * mx + my * my) * (ay - by)) / d;
          cy = ((ax * ax + ay * ay) * (mx - bx) + (bx * bx + by * by) * (ax - mx) + (mx * mx + my * my) * (bx - ax)) / d;
          R = std::hypot(ax - cx, ay - cy);
          a0 = std::atan2(ay - cy, ax - cx);
          a1 = std::atan2(by - cy, bx - cx);
          // Counter-clockwise from start to end must pass the middle point.
          double am = std::atan2(my - cy, mx - cx);
          auto norm = [](double a) { while (a < 0) a += 2 * M_PI; while (a >= 2 * M_PI) a -= 2 * M_PI; return a; };
          if (norm(am - a0) > norm(a1 - a0)) std::swap(a0, a1);
        }
        while (a1 <= a0) a1 += 2 * M_PI;
        const double w = std::fabs(std::hypot(q[3].first - cx, q[3].second - cy) - R);
        if (R < 1e-9 || w < 1e-9 || w >= R) { emit message("No slot fits"); return false; }
        const double e0x = cx + R * std::cos(a0), e0y = cy + R * std::sin(a0);
        const double e1x = cx + R * std::cos(a1), e1y = cy + R * std::sin(a1);
        loop = {arc(cx, cy, R + w, a0, a1),
                arc(e1x, e1y, w, a1, a1 + M_PI),
                arc(cx, cy, R - w, a0, a1),
                arc(e0x, e0y, w, a0 + M_PI, a0 + 2 * M_PI)};
        for (EntityId e : loop) if (!e) return false;
        sk->constrain(ConstraintType::Coincident, {loop[0], loop[1]}, {1, 0});
        sk->constrain(ConstraintType::Coincident, {loop[1], loop[2]}, {1, 1});
        sk->constrain(ConstraintType::Coincident, {loop[2], loop[3]}, {0, 0});
        sk->constrain(ConstraintType::Coincident, {loop[3], loop[0]}, {1, 0});
        sk->constrain(ConstraintType::Coincident, {loop[0], loop[2]}, {2, 2});
        sk->constrain(ConstraintType::Equal, {loop[1], loop[3]});
        // And the caps run smoothly into the long arcs, as a straight slot's
        // do -- at three of the four joins; the fourth follows from those,
        // and saying it as well would be saying it twice. (Without these a
        // cap could be dragged out of true, and the slot was three degrees
        // of freedom looser than it looks.)
        for (std::size_t i = 0; i < 3; ++i) sk->constrain(ConstraintType::Tangent, {loop[i], loop[i + 1]});
        break;
      }
      for (EntityId e : loop) if (!e) return false;
      for (std::size_t i = 0; i < 4; ++i) {
        sk->constrain(ConstraintType::Coincident, {loop[i], loop[(i + 1) % 4]}, {1, 0});
        sk->constrain(ConstraintType::Tangent, {loop[i], loop[(i + 1) % 4]});
      }
      sk->constrain(ConstraintType::Equal, {loop[1], loop[3]});
      break;
    }

    case SketchTool::Circle2Tangent:
    case SketchTool::Circle3Tangent: {
      if (q.size() < 3) return false;
      const EntityId la = entityAt(x0, y0), lb = entityAt(q[1].first, q[1].second);
      double l1[4], l2[4];
      if (!la || !lb || la == lb || !sk->lineOf(la, l1[0], l1[1], l1[2], l1[3]) || !sk->lineOf(lb, l2[0], l2[1], l2[2], l2[3])) {
        emit message("Pick two lines first");
        return false;
      }
      double cx, cy, r;
      EntityId lc = 0;
      if (myTool == SketchTool::Circle2Tangent) {
        // The centre on the bisector, nearest the third click; tangent to both.
        auto normalToward = [](const double* l, double px, double py, double& nx, double& ny, double& off) {
          const double dx = l[2] - l[0], dy = l[3] - l[1], len = std::hypot(dx, dy);
          nx = -dy / len; ny = dx / len;
          if ((px - l[0]) * nx + (py - l[1]) * ny < 0) { nx = -nx; ny = -ny; }
          off = l[0] * nx + l[1] * ny;
        };
        double n1x, n1y, o1, n2x, n2y, o2;
        const double px = q[2].first, py = q[2].second;
        normalToward(l1, px, py, n1x, n1y, o1);
        normalToward(l2, px, py, n2x, n2y, o2);
        const double ax = n1x - n2x, ay = n1y - n2y, b = o1 - o2;
        const double al = ax * ax + ay * ay;
        if (al < 1e-18) { cx = px; cy = py; }
        else {
          const double t = (ax * px + ay * py - b) / al;
          cx = px - ax * t; cy = py - ay * t;
        }
        r = cx * n1x + cy * n1y - o1;
      } else {
        lc = entityAt(q[2].first, q[2].second);
        double l3[4];
        if (!lc || lc == la || lc == lb || !sk->lineOf(lc, l3[0], l3[1], l3[2], l3[3])) {
          emit message("Pick three lines first");
          return false;
        }
        // A start near the picks; the solver makes it touch all three.
        cx = (x0 + q[1].first + q[2].first) / 3;
        cy = (y0 + q[1].second + q[2].second) / 3;
        auto dist = [&](const double* l) {
          const double dx = l[2] - l[0], dy = l[3] - l[1];
          return std::fabs((cx - l[0]) * dy - (cy - l[1]) * dx) / std::hypot(dx, dy);
        };
        r = (dist(l1) + dist(l2) + dist(l3)) / 3;
      }
      if (!(r > 1e-9)) { emit message("No circle fits"); return false; }
      const EntityId c = sk->addCircle(cx, cy, r);
      if (myConstruction) sk->setConstruction(c, true);
      sk->constrain(ConstraintType::Tangent, {la, c});
      sk->constrain(ConstraintType::Tangent, {lb, c});
      if (lc) sk->constrain(ConstraintType::Tangent, {lc, c});
      made.push_back(c);
      break;
    }

    case SketchTool::Conic: {
      // Start, end, and the corner where the end tangents meet: the
      // parabola (rho 0.5), exactly, as a quadratic.
      if (q.size() < 3) return false;
      std::vector<std::pair<double,double>> poles{{x0, y0}, {q[2].first, q[2].second}, {q[1].first, q[1].second}};
      if (std::fabs(myConicRho - 0.5) > 1e-9) {
        // Other conics are rational; sampled and fitted through, closely.
        const double wgt = myConicRho / (1 - myConicRho);
        std::vector<std::pair<double,double>> pts;
        for (int i = 0; i <= 12; ++i) {
          const double t = i / 12.0, a = (1 - t) * (1 - t), b = 2 * t * (1 - t) * wgt, c2 = t * t, den = a + b + c2;
          pts.emplace_back((a * x0 + b * q[2].first + c2 * q[1].first) / den, (a * y0 + b * q[2].second + c2 * q[1].second) / den);
        }
        poles = interpolatePoles(pts);
      }
      const EntityId sp = sk->addSpline(poles);
      if (!sp) return false;
      if (myConstruction) sk->setConstruction(sp, true);
      made.push_back(sp);
      break;
    }

    case SketchTool::BlendCurve: {
      // Two picks near the ends of two curves: a cubic that leaves each end
      // along its tangent.
      if (q.size() < 2) return false;
      struct End { EntityId id = 0; int part = 0; double x = 0, y = 0, tx = 0, ty = 0; };
      auto endNear = [&](double u, double v, End& out) {
        const EntityId id = entityAt(u, v);
        const Entity* e = id ? sk->entity(id) : nullptr;
        if (!e) return false;
        const auto pts = sampleEntity(*sk, *e);
        if (pts.size() < 2) return false;
        const bool atEnd = std::hypot(pts.back().x() - u, pts.back().y() - v) < std::hypot(pts.front().x() - u, pts.front().y() - v);
        const QPointF a = atEnd ? pts[pts.size() - 2] : pts[1], b = atEnd ? pts.back() : pts.front();
        const double l = std::hypot(b.x() - a.x(), b.y() - a.y());
        if (l < 1e-12) return false;
        out.id = id;
        out.x = b.x(); out.y = b.y();
        out.tx = (b.x() - a.x()) / l; out.ty = (b.y() - a.y()) / l;
        out.part = e->type == GeomType::BSpline ? (atEnd ? int(e->params.size() / 2) - 1 : 0) : (atEnd ? 1 : 0);
        return true;
      };
      End e1, e2;
      if (!endNear(x0, y0, e1) || !endNear(q[1].first, q[1].second, e2) || e1.id == e2.id) {
        emit message("Pick two curve ends first");
        return false;
      }
      const double L = std::hypot(e2.x - e1.x, e2.y - e1.y) / 3;
      const EntityId sp = sk->addSpline({{e1.x, e1.y}, {e1.x + e1.tx * L, e1.y + e1.ty * L},
                                         {e2.x + e2.tx * L, e2.y + e2.ty * L}, {e2.x, e2.y}});
      if (!sp) return false;
      sk->constrain(ConstraintType::Coincident, {e1.id, sp}, {e1.part, 0});
      sk->constrain(ConstraintType::Coincident, {e2.id, sp}, {e2.part, 3});
      made.push_back(sp);
      break;
    }

    case SketchTool::SplineInsertPoint: {
      // A pole added where the click is, on the control polygon's nearest
      // leg: more say over that stretch of the curve. The ends keep their
      // joins.
      const EntityId id = entityAt(x0, y0);
      const Entity* e = id ? sk->entity(id) : nullptr;
      std::vector<std::pair<double,double>> poles;
      if (!e || e->type != GeomType::BSpline || !sk->splinePoles(id, poles) || poles.size() < 2) {
        emit message("Pick a spline first");
        return false;
      }
      const bool fit = sk->isFitSpline(id);
      double px = x0, py = y0;
      std::vector<std::pair<double,double>> tangents;
      if (fit) {
        // A fit spline gains a fit point ON the curve, where it was clicked,
        // so its shape barely changes; its params run with chord length.
        sk->splineDefPoints(id, poles);
        tangents = e->fitTangents;
        tangents.resize(poles.size(), {0.0, 0.0});
        double bestS = 0, bestD = 1e300;
        for (int i = 0; i <= 400; ++i) {
          double x, y;
          if (!sk->splinePoint(id, i / 400.0, x, y)) continue;
          if (const double dd = std::hypot(x - x0, y - y0); dd < bestD) { bestD = dd; bestS = i / 400.0; }
        }
        sk->splinePoint(id, bestS, px, py);
      }
      std::size_t leg = 0;
      double best = 1e300;
      for (std::size_t i = 0; i + 1 < poles.size(); ++i) {
        const double ax = poles[i].first, ay = poles[i].second, dx = poles[i + 1].first - ax, dy = poles[i + 1].second - ay;
        const double l2 = dx * dx + dy * dy;
        const double t = l2 > 1e-18 ? std::clamp(((px - ax) * dx + (py - ay) * dy) / l2, 0.0, 1.0) : 0.0;
        const double dd = std::hypot(px - ax - t * dx, py - ay - t * dy);
        if (dd < best) { best = dd; leg = i; }
      }
      // Who the ends were joined to, so the new spline joins them too.
      std::vector<std::pair<EntityId, int>> startJoin, endJoin;
      const int last = int(poles.size()) - 1;
      for (const auto& c : sk->constraints()) {
        if (c.type != ConstraintType::Coincident || c.operands.size() != 2 || c.operandPart.size() != 2) continue;
        for (int side = 0; side < 2; ++side) {
          if (c.operands[std::size_t(side)] != id) continue;
          const auto other = std::make_pair(c.operands[std::size_t(1 - side)], c.operandPart[std::size_t(1 - side)]);
          if (c.operandPart[std::size_t(side)] == 0) startJoin.push_back(other);
          else if (c.operandPart[std::size_t(side)] == last) endJoin.push_back(other);
        }
      }
      poles.insert(poles.begin() + std::ptrdiff_t(leg + 1), {px, py});
      if (fit) tangents.insert(tangents.begin() + std::ptrdiff_t(leg + 1), {0.0, 0.0});
      const bool constr = e->construction;
      const int formDeg = e->splineDeg;
      const bool formClosed = e->periodic;
      markUndo();
      sk->removeEntity(id);
      const EntityId nid = fit ? sk->addFitSpline(poles) : sk->addSpline(poles);
      if (!nid) return false;
      if (fit) for (std::size_t i = 0; i < tangents.size(); ++i) sk->setFitTangent(nid, int(i), tangents[i].first, tangents[i].second);
      else sk->setSplineForm(nid, formDeg, formClosed);
      if (constr) sk->setConstruction(nid, true);
      for (const auto& [o, part] : startJoin) sk->constrain(ConstraintType::Coincident, {o, nid}, {part, 0});
      for (const auto& [o, part] : endJoin) sk->constrain(ConstraintType::Coincident, {o, nid}, {part, int(poles.size()) - 1});
      myDiag = sk->solve();
      emit changed();
      return true;
    }

    case SketchTool::SketchChamfer: {
      // Like the fillet: two lines that meet; the corner is cut by a line at
      // the nearer pick's distance from it.
      if (q.size() < 2) return false;
      const EntityId la = entityAt(x0, y0), lb = entityAt(q[1].first, q[1].second);
      double a[4], b[4];
      if (!la || !lb || la == lb || !sk->lineOf(la, a[0], a[1], a[2], a[3]) || !sk->lineOf(lb, b[0], b[1], b[2], b[3])) {
        emit message("Pick two lines first");
        return false;
      }
      int ea = 0, eb = 0;
      double best = 1e300;
      for (int i = 0; i < 2; ++i)
        for (int j = 0; j < 2; ++j) {
          const double d = std::hypot(a[2 * i] - b[2 * j], a[2 * i + 1] - b[2 * j + 1]);
          if (d < best) { best = d; ea = i; eb = j; }
        }
      if (best > snapTol() * 8) { emit message("No corner there"); return false; }
      const double cxp = a[2 * ea], cyp = a[2 * ea + 1];
      const double la_ = std::hypot(a[2 * (1 - ea)] - cxp, a[2 * (1 - ea) + 1] - cyp);
      const double lb_ = std::hypot(b[2 * (1 - eb)] - cxp, b[2 * (1 - eb) + 1] - cyp);
      double d = std::min(std::hypot(x0 - cxp, y0 - cyp), std::hypot(q[1].first - cxp, q[1].second - cyp));
      d = std::clamp(d, 1e-6, std::min(la_, lb_) * 0.9);
      // Two distances: each line cut back as far as its own pick.
      const double da = (myChamferTwo || myChamferAngle > 1e-6) ? std::clamp(std::hypot(x0 - cxp, y0 - cyp), 1e-6, la_ * 0.9) : d;
      double db = myChamferTwo ? std::clamp(std::hypot(q[1].first - cxp, q[1].second - cyp), 1e-6, lb_ * 0.9) : d;
      if (myChamferAngle > 1e-6) {
        // Distance and angle: the chamfer leaves the first line at the angle
        // and runs until it meets the second.
        const double phi = std::acos(std::clamp(((a[2 * (1 - ea)] - cxp) * (b[2 * (1 - eb)] - cxp) +
                                                 (a[2 * (1 - ea) + 1] - cyp) * (b[2 * (1 - eb) + 1] - cyp)) / (la_ * lb_), -1.0, 1.0));
        const double third = M_PI - phi - myChamferAngle;
        if (third > 1e-6) db = std::clamp(da * std::sin(myChamferAngle) / std::sin(third), 1e-6, lb_ * 0.9);
      }
      const double ux = (a[2 * (1 - ea)] - cxp) / la_, uy = (a[2 * (1 - ea) + 1] - cyp) / la_;
      const double vx = (b[2 * (1 - eb)] - cxp) / lb_, vy = (b[2 * (1 - eb) + 1] - cyp) / lb_;
      markUndo();
      // The two lines stay the lines they were, each with its corner end
      // moved back; only what held that corner is let go.
      int let = moveLineEnd(*sk, la, ea, cxp + ux * da, cyp + uy * da);
      let += moveLineEnd(*sk, lb, eb, cxp + vx * db, cyp + vy * db);
      const EntityId na = la, nb = lb;
      const EntityId ch = sk->addLine(cxp + ux * da, cyp + uy * da, cxp + vx * db, cyp + vy * db);
      sk->constrain(ConstraintType::Coincident, {na, ch}, {ea, 0});
      sk->constrain(ConstraintType::Coincident, {nb, ch}, {eb, 1});
      if (let > 1) emit message(QString("Chamfer · %1 constraints removed").arg(let));
      made.push_back(ch);
      myDiag = sk->solve();
      emit changed();
      return true;
    }

    case SketchTool::SketchFillet: {
      // Two picks, one on each line. The corner they share is rounded and the
      // radius comes from how far the picks landed from it, which is how
      // Fusion seeds it before you type a value.
      if (q.size() < 2) return false;
      const EntityId la = entityAt(x0, y0);
      const EntityId lb = entityAt(q[1].first, q[1].second);
      if (!la || !lb || la == lb) {
        emit message("Pick two lines first");
        return false;
      }
      double a1, b1, a2, b2, c1, d1, c2, d2;
      if (!sk->lineOf(la, a1, b1, a2, b2) || !sk->lineOf(lb, c1, d1, c2, d2)) {
        emit message("Pick two lines first");
        return false;
      }
      // The shared corner: whichever pair of endpoints coincides.
      double cxp = 0, cyp = 0;
      int endA = -1, endB = -1;
      double bestD = 1e30;
      const double ax[2] = {a1, a2}, ay[2] = {b1, b2};
      const double bx[2] = {c1, c2}, by[2] = {d1, d2};
      for (int i = 0; i < 2; ++i)
        for (int j = 0; j < 2; ++j) {
          const double dd = std::hypot(ax[i] - bx[j], ay[i] - by[j]);
          if (dd < bestD) { bestD = dd; endA = i; endB = j; cxp = ax[i]; cyp = ay[i]; }
        }
      if (bestD > snapTol() * 8) {
        emit message("No corner there");
        return false;
      }
      // Unit directions pointing AWAY from the corner along each line.
      const double oax = ax[1 - endA] - cxp, oay = ay[1 - endA] - cyp;
      const double obx = bx[1 - endB] - cxp, oby = by[1 - endB] - cyp;
      const double la_ = std::hypot(oax, oay), lb_ = std::hypot(obx, oby);
      if (la_ < 1e-9 || lb_ < 1e-9) return false;
      const double ux = oax / la_, uy = oay / la_;
      const double vx = obx / lb_, vy = oby / lb_;
      const double cosT = std::clamp(ux * vx + uy * vy, -1.0, 1.0);
      const double theta = std::acos(cosT);
      if (theta < 1e-4 || theta > M_PI - 1e-4) {
        emit message("No corner there");
        return false;
      }
      // Radius seeded from how far the picks were from the corner, capped so
      // the fillet cannot eat more line than exists.
      double setback = std::min(std::hypot(x0 - cxp, y0 - cyp),
                                std::hypot(q[1].first - cxp, q[1].second - cyp));
      // ... or it is the radius typed in the tool's window.
      if (myFilletR > 0) setback = myFilletR / std::tan(theta / 2);
      // The corner this go began with, if it is still there with its radius
      // on it: the ones after it are made its size to begin with, not made
      // some other size and then pulled to it.
      const EntityId lead = filletLead();
      double leadR = 0, leadX = 0, leadY = 0;
      if (lead && myFilletR <= 0 && sk->circleOf(lead, leadX, leadY, leadR) && leadR > 1e-9)
        setback = leadR / std::tan(theta / 2);
      setback = std::clamp(setback, 1e-6, std::min(la_, lb_) * 0.9);
      const double r = setback * std::tan(theta / 2);
      if (r < 1e-9) return false;

      // Trim both lines back to the tangent points and arc between them.
      const double t1x = cxp + ux * setback, t1y = cyp + uy * setback;
      const double t2x = cxp + vx * setback, t2y = cyp + vy * setback;
      // The centre lies along the angle bisector.
      double bxr = ux + vx, byr = uy + vy;
      const double bl = std::hypot(bxr, byr);
      if (bl < 1e-9) return false;
      bxr /= bl; byr /= bl;
      const double dist = r / std::sin(theta / 2);
      const double ccx = cxp + bxr * dist, ccy = cyp + byr * dist;

      markUndo();
      // Each line keeps being the line it was -- horizontal, joined at its
      // far end, whatever it was -- with its corner end moved to the tangent
      // point.
      int let = moveLineEnd(*sk, la, endA, t1x, t1y);
      let += moveLineEnd(*sk, lb, endB, t2x, t2y);
      const EntityId na = la, nb = lb;
      double s0 = std::atan2(t1y - ccy, t1x - ccx);
      double s1 = std::atan2(t2y - ccy, t2x - ccx);
      const auto ends = ccwArcThrough(s0, s1,
          std::atan2(cyp - ccy, cxp - ccx));   // sweep TOWARDS the old corner
      const EntityId fa = sk->addArc(ccx, ccy, r, ends.first, ends.second);
      made = {fa};
      myLastFilletR = r;
      // Remembered while the tool's window is open, so a new radius can do
      // every corner again.
      if (scratching() && !myRefilleting) {
        myFilletCorners.push_back({x0, y0, q[1].first, q[1].second});
        myFilletUndone.clear();
      }
      // The arc runs counter-clockwise, so which of its ends lies on which
      // line depends on which line was picked first: each line is joined to
      // the end that is on it.
      const bool swapped = std::fabs(std::remainder(ends.first - s0, 2 * M_PI)) > 1e-9;
      sk->constrain(ConstraintType::Coincident, {na, fa}, {endA == 0 ? 0 : 1, swapped ? 1 : 0});
      sk->constrain(ConstraintType::Coincident, {nb, fa}, {endB == 0 ? 0 : 1, swapped ? 0 : 1});
      sk->constrain(ConstraintType::Tangent, {na, fa});
      sk->constrain(ConstraintType::Tangent, {nb, fa});
      // The radius is a dimension: the corner stays the size it was made
      // instead of being free to swell and shrink, and it is one number to
      // change. Corners rounded in the same go are held equal to the first,
      // so that one number changes them all. (Where the sketch already says
      // how big the corner must be, it is left to say so.)
      {
        const ConstraintId size = lead ? sk->constrain(ConstraintType::Equal, {lead, fa})
                                       : sk->constrain(ConstraintType::Radius, {fa}, {0}, r);
        const auto asMade = sk->captureParams();
        const auto diag = sk->solve();
        bool over = diag.status == SolveStatus::Conflicting || diag.status == SolveStatus::Failed;
        for (const auto& g : diag.dependencyGroups)
          if (std::find(g.begin(), g.end(), size) != g.end()) over = true;
        if (over) { sk->restoreParams(asMade); sk->removeConstraint(size); }
        else if (!lead && scratching()) myFilletLead = fa;
        // What the window reports is the size the corner has, which is not
        // always the size it was first cut at.
        double fx, fy, fr;
        if (sk->circleOf(fa, fx, fy, fr)) myLastFilletR = fr;
      }
      tied = true;
      if (let > 1) emit message(QString("Fillet · %1 constraints removed").arg(let));
      break;
    }

    case SketchTool::Offset: {
      // Offset the selection as a CHAIN: connected lines, arcs and splines
      // move out together with their corners joined, the way a profile is
      // offset; circles become concentric circles. The click sets the side
      // and the distance.
      if (mySelection.empty()) {
        emit message("Select geometry first");
        return false;
      }
      std::vector<EntityId> chain;
      std::vector<EntityId> circles;
      for (EntityId id : mySelection) {
        const Entity* e = sk->entity(id);
        if (!e) continue;
        if (e->type == GeomType::Circle) circles.push_back(id);
        else if (e->type == GeomType::Line || e->type == GeomType::Arc || e->type == GeomType::BSpline) chain.push_back(id);
      }
      int added = 0;
      // What will hold each copy to the curve it was offset from: gathered as
      // the copies are made, and turned into the offset itself at the end.
      struct Held { EntityId src, copy; int flags; double d; };
      std::vector<Held> held;
      int loose = 0;       // copies with no original to be held to: splines, corners the offset rounded
      // All of it or none of it: when part of what was picked cannot be
      // offset, what was already made of the rest is taken out again, not
      // left in the sketch tied to nothing.
      auto giveUp = [&](const char* why) {
        for (EntityId id : made) sk->removeEntity(id);
        made.clear();
        if (*why) emit message(why);
        return false;
      };
      for (EntityId id : circles) {
        double cx, cy, r;
        sk->circleOf(id, cx, cy, r);
        const double nr = myOffsetByValue ? r + myOffsetD : std::hypot(x0 - cx, y0 - cy);
        if (nr < 1e-9) continue;
        const EntityId c = sk->addCircle(cx, cy, nr);
        if (myConstruction) sk->setConstruction(c, true);
        if (std::fabs(nr - r) > 1e-9) held.push_back({id, c, 0, std::fabs(nr - r)});
        else sk->constrain(ConstraintType::Coincident, {id, c}, {2, 2});
        made.push_back(c);
        ++added;
      }
      // One straight line by itself: its offset is the line, moved over. (The
      // kernel's offset works the plane out from the curves it is given, and
      // one straight line has none -- so the commonest offset there is, a line
      // beside a line, could not be made at all.)
      double lx1 = 0, ly1 = 0, lx2 = 0, ly2 = 0;
      const bool oneLine = chain.size() == 1 && sk->lineOf(chain.front(), lx1, ly1, lx2, ly2);
      if (oneLine) {
        const double dx = lx2 - lx1, dy = ly2 - ly1, len = std::hypot(dx, dy);
        if (len < 1e-9) return giveUp("that line has no length to offset");
        const double nx = -dy / len, ny = dx / len;
        const double across = (x0 - lx1) * nx + (y0 - ly1) * ny;     // the click, measured across the line
        const double d = myOffsetByValue ? std::fabs(myOffsetD) : std::fabs(across);
        if (d < 1e-9) return giveUp("click beside the line, where the offset should go");
        const double side = (myOffsetByValue ? myOffsetD : across) >= 0 ? d : -d;
        const EntityId copy = line(lx1 + nx * side, ly1 + ny * side, lx2 + nx * side, ly2 + ny * side);
        if (!copy) return giveUp("");
        held.push_back({chain.front(), copy, fc::sketch::kOffsetStart | fc::sketch::kOffsetEnd, d});
        ++added;
      }
      if (!chain.empty() && !oneLine) {
        try {
          const TopoDS_Wire w = fc::pathOf(*sk, gp_Pln(), &chain);
          if (w.IsNull()) return giveUp("the selected curves do not join into one chain");
          BRepExtrema_DistShapeShape dist(BRepBuilderAPI_MakeVertex(gp_Pnt(x0, y0, 0)).Vertex(), w);
          dist.Perform();
          // The distance and the side come from the click, or from the value
          // in the tool's window.
          const double d = myOffsetByValue ? std::fabs(myOffsetD) : dist.IsDone() ? dist.Value() : 0;
          if (d < 1e-9) return giveUp("click beside the curves, where the offset should go");
          TopoDS_Shape best;
          double bestGap = 1e300;
          const bool open = !w.Closed();
          for (double sign : {1.0, -1.0}) {
            BRepOffsetAPI_MakeOffset mo(w, GeomAbs_Intersection, open ? Standard_True : Standard_False);
            mo.Perform(sign * d);
            if (!mo.IsDone()) continue;
            if (myOffsetByValue) {
              if ((sign > 0) == (myOffsetD >= 0)) best = mo.Shape();
              continue;
            }
            BRepExtrema_DistShapeShape g(BRepBuilderAPI_MakeVertex(gp_Pnt(x0, y0, 0)).Vertex(), mo.Shape());
            g.Perform();
            if (g.IsDone() && g.Value() < bestGap) { bestGap = g.Value(); best = mo.Shape(); }
          }
          if (best.IsNull()) return giveUp("those curves cannot be offset that far");
          // The result, back into the sketch as curves joined end to end.
          std::vector<EntityId> news;
          for (TopExp_Explorer ex(best, TopAbs_EDGE); ex.More(); ex.Next()) {
            BRepAdaptor_Curve c(TopoDS::Edge(ex.Current()));
            const gp_Pnt pa = c.Value(c.FirstParameter()), pb = c.Value(c.LastParameter());
            EntityId id = 0;
            if (c.GetType() == GeomAbs_Line) id = line(pa.X(), pa.Y(), pb.X(), pb.Y());
            else if (c.GetType() == GeomAbs_Circle) {
              const gp_Circ ci = c.Circle();
              double a0 = std::atan2(pa.Y() - ci.Location().Y(), pa.X() - ci.Location().X());
              double a1 = std::atan2(pb.Y() - ci.Location().Y(), pb.X() - ci.Location().X());
              if (ci.Axis().Direction().Z() < 0) std::swap(a0, a1);
              id = arc(ci.Location().X(), ci.Location().Y(), ci.Radius(), a0, a1);
            } else {
              std::vector<std::pair<double,double>> pts;
              for (int i = 0; i <= 10; ++i) {
                const gp_Pnt q2 = c.Value(c.FirstParameter() + (c.LastParameter() - c.FirstParameter()) * i / 10);
                pts.emplace_back(q2.X(), q2.Y());
              }
              id = sk->addSpline(interpolatePoles(pts));
              if (id) made.push_back(id);
            }
            if (id) news.push_back(id);
          }
          if (news.empty()) return giveUp("those curves cannot be offset that far");
          const double tol = std::max(1e-6, d * 1e-6);
          fc::joinEnds(*sk, news, tol);
          added += int(news.size());

          // Each copy is held to the curve it came from, and each of its ends
          // one of two ways. At a corner it is joined to the next copy, and
          // the two find the corner between them. Where it runs on smoothly
          // into the next -- into the arc of a rounded corner -- or stops, it
          // is held square across from its source's end instead, and the join
          // there is taken out: both curves are already exactly where the
          // offset puts them, and a join as well would say it twice.
          std::map<EntityId, EntityId> sourceOf;
          for (EntityId n : news)
            if (const EntityId s = offsetSource(*sk, n, chain, d, tol * 10)) sourceOf[n] = s;
          loose = int(news.size()) - int(sourceOf.size());
          auto isNew = [&](EntityId id) { return std::find(news.begin(), news.end(), id) != news.end(); };
          auto tieable = [&](EntityId n, int end) {
            const auto it = sourceOf.find(n);
            return it != sourceOf.end() && squareAcross(*sk, it->second, n, end, tol * 10);
          };
          // Two originals that cannot stop running smoothly into one another:
          // a Tangent between them, or both where the model put them. Only
          // then can their copies be left unjoined -- each follows its own
          // original, and they meet for as long as the originals are tangent.
          // Originals that merely happen to be tangent as drawn (an imported
          // outline) may not stay so, and their copies are joined like a
          // corner, to stay a chain whatever the originals do.
          auto heldSmooth = [&](EntityId a, EntityId b) {
            const auto ia = sourceOf.find(a), ib = sourceOf.find(b);
            if (ia == sourceOf.end() || ib == sourceOf.end()) return false;
            const EntityId oa = ia->second, ob = ib->second;
            const Entity *ea = sk->entity(oa), *eb = sk->entity(ob);
            if (ea && eb && !ea->projected.empty() && !eb->projected.empty()) return true;
            for (const auto& t : sk->constraints())
              if (t.type == ConstraintType::Tangent && t.operands.size() == 2 &&
                  ((t.operands[0] == oa && t.operands[1] == ob) || (t.operands[0] == ob && t.operands[1] == oa))) return true;
            return false;
          };
          std::set<std::pair<EntityId, int>> joinedEnds;
          std::vector<ConstraintId> smooth;
          for (const auto& c : sk->constraints()) {
            if (c.type != ConstraintType::Coincident || c.operands.size() != 2 || c.operandPart.size() != 2) continue;
            const EntityId a = c.operands[0], b = c.operands[1];
            const int pa = c.operandPart[0], pb = c.operandPart[1];
            if (!isNew(a) && !isNew(b)) continue;
            double ax, ay, bx, by;
            const bool runsOn = isNew(a) && isNew(b) && tieable(a, pa) && tieable(b, pb) && heldSmooth(a, b) &&
                                endHeading(*sk, a, pa, ax, ay) && endHeading(*sk, b, pb, bx, by) &&
                                std::fabs(ax * by - ay * bx) < 1e-6;
            if (runsOn) { smooth.push_back(c.id); continue; }
            if (isNew(a)) joinedEnds.insert({a, pa});
            if (isNew(b)) joinedEnds.insert({b, pb});
          }
          for (ConstraintId cid : smooth) sk->removeConstraint(cid);
          for (EntityId n : news) {
            const auto it = sourceOf.find(n);
            if (it == sourceOf.end()) continue;
            int flags = 0;
            if (!joinedEnds.count({n, 0}) && tieable(n, 0)) flags |= fc::sketch::kOffsetStart;
            if (!joinedEnds.count({n, 1}) && tieable(n, 1)) flags |= fc::sketch::kOffsetEnd;
            held.push_back({it->second, n, flags, d});
          }
        } catch (const Standard_Failure&) { return giveUp("those curves cannot be offset"); }
      }
      if (!added) { emit message("Nothing to offset"); return false; }

      // The offset itself: one for each distance, so that the copies keep
      // that distance from what they were offset from and it is one number --
      // a dimension, shown on the first pair -- to change. (Clicked with
      // circles and a chain picked together, the click is a different
      // distance from each, and each gets its own.)
      std::vector<ConstraintId> offsets;
      std::vector<char> done(held.size(), 0);
      for (std::size_t i = 0; i < held.size(); ++i) {
        if (done[i]) continue;
        std::vector<EntityId> ops;
        std::vector<int> parts;
        for (std::size_t j = i; j < held.size(); ++j) {
          if (done[j] || std::fabs(held[j].d - held[i].d) > 1e-7 * std::max(1.0, held[i].d)) continue;
          done[j] = 1;
          ops.push_back(held[j].src);  parts.push_back(-1);
          ops.push_back(held[j].copy); parts.push_back(fc::sketch::offsetPart(held[j].flags));
        }
        if (const ConstraintId id = sk->constrain(ConstraintType::Offset, ops, parts, held[i].d)) offsets.push_back(id);
      }
      if (!offsets.empty()) {
        const auto asMade = sk->captureParams();
        const auto diag = sk->solve();
        bool over = diag.status == SolveStatus::Conflicting || diag.status == SolveStatus::Failed;
        for (const auto& g : diag.dependencyGroups)
          for (ConstraintId id : offsets)
            if (std::find(g.begin(), g.end(), id) != g.end()) over = true;
        if (over) {
          // It cannot be held without contradicting something: the copies
          // are left as they were made, joined end to end and free. (Taking
          // the offset out is what joins them again, and leaves a circle
          // about its original's centre.)
          sk->restoreParams(asMade);
          for (ConstraintId id : offsets) sk->removeConstraint(id);
          emit message("Offset · free");
        } else {
          tied = true;
          emit message(loose == 0
              ? QString("Offset %1").arg(units::len(held.front().d))
              : QString("Offset %1 · %2 free").arg(units::len(held.front().d)).arg(loose));
        }
      }
      break;
    }

    case SketchTool::Trim: {
      // Fusion's Trim removes the piece of a curve between its nearest
      // intersections with the OTHER curves, and deletes the whole curve when
      // nothing crosses it. The second half is most of the everyday use.
      const EntityId hit = entityAt(x0, y0);
      if (!hit) { emit message("Nothing to trim"); return false; }
      double lx1, ly1, lx2, ly2;
      if (!sk->lineOf(hit, lx1, ly1, lx2, ly2)) {
        markUndo();
        removeWithBox(*sk, hit);
        myDiag = sk->solve();
        resolveState();
        emit message("Trimmed");
        emit changed();
        myPts.clear();
        myHasStart = false;
        return true;
      }
      // Parameters along the line where other lines cross it.
      const double dx = lx2 - lx1, dy = ly2 - ly1;
      const double len2 = dx * dx + dy * dy;
      if (len2 < 1e-18) return false;
      // Where the other lines cross it, and which line it is that crosses.
      std::vector<std::pair<double, EntityId>> cuts{{0.0, 0}, {1.0, 0}};
      for (const Entity& e : sk->entities()) {
        if (e.id == hit || e.type != GeomType::Line) continue;
        double ox1, oy1, ox2, oy2;
        if (!sk->lineOf(e.id, ox1, oy1, ox2, oy2)) continue;
        const double ex = ox2 - ox1, ey = oy2 - oy1;
        const double den = dx * ey - dy * ex;
        if (std::fabs(den) < 1e-12) continue;      // parallel
        const double t = ((ox1 - lx1) * ey - (oy1 - ly1) * ex) / den;
        const double u2 = ((ox1 - lx1) * dy - (oy1 - ly1) * dx) / den;
        if (t > 1e-9 && t < 1 - 1e-9 && u2 > -1e-9 && u2 < 1 + 1e-9)
          cuts.push_back({t, e.id});
      }
      std::sort(cuts.begin(), cuts.end());
      const double tc = std::clamp(((x0 - lx1) * dx + (y0 - ly1) * dy) / len2, 0.0, 1.0);
      std::size_t seg = 0;
      while (seg + 2 < cuts.size() && cuts[seg + 1].first < tc) ++seg;

      markUndo();
      if (cuts.size() == 2) {
        // Nothing crosses it: the whole line goes.
        removeWithBox(*sk, hit);
        myDiag = sk->solve();
        resolveState();
        emit message("Trimmed");
        emit changed();
        myPts.clear();
        myHasStart = false;
        return true;
      }
      // What is left stays the line it was -- its bearing, the joins at the
      // ends that remain, its other constraints -- with the trimmed end moved
      // to the line that cut it and left lying on that line.
      auto at = [&](double t) { return std::make_pair(lx1 + dx * t, ly1 + dy * t); };
      const bool fromStart = seg == 0, toEnd = seg + 2 == cuts.size();
      if (fromStart) {
        const auto c = at(cuts[1].first);
        moveLineEnd(*sk, hit, 0, c.first, c.second);
        sk->constrain(ConstraintType::PointOnObject, {hit, cuts[1].second}, {0, 0});
      } else if (toEnd) {
        const auto c = at(cuts[seg].first);
        moveLineEnd(*sk, hit, 1, c.first, c.second);
        sk->constrain(ConstraintType::PointOnObject, {hit, cuts[seg].second}, {1, 0});
      } else {
        // A piece out of the middle: the near part stays this line, the far
        // part is a new one that takes over what the far end was joined to.
        const auto c0 = at(cuts[seg].first), c1 = at(cuts[seg + 1].first);
        const EntityId far = sk->addLine(c1.first, c1.second, lx2, ly2);
        handOverEnd(*sk, hit, 1, far, 1);
        moveLineEnd(*sk, hit, 1, c0.first, c0.second);
        sameBearing(*sk, hit, far);
        sk->constrain(ConstraintType::PointOnObject, {hit, cuts[seg].second}, {1, 0});
        sk->constrain(ConstraintType::PointOnObject, {far, cuts[seg + 1].second}, {0, 0});
        made.push_back(far);
      }
      myDiag = sk->solve();
      resolveState();
      emit message("Trimmed");
      emit changed();
      myPts.clear();
      myHasStart = false;
      return true;
    }

    case SketchTool::Extend: {
      // Grow the nearer end of the picked line until it meets another line.
      const EntityId hit = entityAt(x0, y0);
      double lx1, ly1, lx2, ly2;
      if (!hit || !sk->lineOf(hit, lx1, ly1, lx2, ly2)) {
        emit message("Pick a line end first");
        return false;
      }
      const bool nearStart = std::hypot(x0 - lx1, y0 - ly1) <
                             std::hypot(x0 - lx2, y0 - ly2);
      const double dx = lx2 - lx1, dy = ly2 - ly1;
      // Best t beyond the chosen end where another line crosses.
      double best = nearStart ? -1e30 : 1e30;
      bool found = false;
      EntityId onto = 0;
      for (const Entity& e : sk->entities()) {
        if (e.id == hit || e.type != GeomType::Line) continue;
        double ox1, oy1, ox2, oy2;
        if (!sk->lineOf(e.id, ox1, oy1, ox2, oy2)) continue;
        const double ex = ox2 - ox1, ey = oy2 - oy1;
        const double den = dx * ey - dy * ex;
        if (std::fabs(den) < 1e-12) continue;
        const double t = ((ox1 - lx1) * ey - (oy1 - ly1) * ex) / den;
        const double u2 = ((ox1 - lx1) * dy - (oy1 - ly1) * dx) / den;
        if (u2 < -1e-9 || u2 > 1 + 1e-9) continue;
        if (nearStart && t < -1e-9 && t > best) { best = t; found = true; onto = e.id; }
        if (!nearStart && t > 1 + 1e-9 && t < best) { best = t; found = true; onto = e.id; }
      }
      if (!found) { emit message("Nothing to extend to"); return false; }
      markUndo();
      const double nx = lx1 + dx * best, ny = ly1 + dy * best;
      // The same line, longer: what it was (level, joined at its other end,
      // dimensioned from it) it still is, and its grown end lies on the line
      // it was grown to.
      moveLineEnd(*sk, hit, nearStart ? 0 : 1, nx, ny);
      sk->constrain(ConstraintType::PointOnObject, {hit, onto}, {nearStart ? 0 : 1, 0});
      myDiag = sk->solve();
      resolveState();
      emit message("Extended");
      emit changed();
      myPts.clear();
      myHasStart = false;
      return true;
    }

    case SketchTool::Break: {
      // Split the picked curve at the click point into two independent pieces.
      const EntityId hit = entityAt(x0, y0);
      double lx1, ly1, lx2, ly2;
      if (!hit || !sk->lineOf(hit, lx1, ly1, lx2, ly2)) {
        emit message("Pick a line first");
        return false;
      }
      const double dx = lx2 - lx1, dy = ly2 - ly1;
      const double len2 = dx * dx + dy * dy;
      if (len2 < 1e-18) return false;
      const double t = std::clamp(((x0 - lx1) * dx + (y0 - ly1) * dy) / len2, 0.0, 1.0);
      if (t < 1e-6 || t > 1 - 1e-6) {
        emit message("Not at an end");
        return false;
      }
      markUndo();
      const double mx = lx1 + dx * t, my = ly1 + dy * t;
      // Two lines where there was one: the first is still that line up to
      // the break, the second a new one from the break on, taking over what
      // the far end was joined to and running the way the line ran. They
      // stay joined where they were parted.
      const EntityId far = sk->addLine(mx, my, lx2, ly2);
      handOverEnd(*sk, hit, 1, far, 1);
      moveLineEnd(*sk, hit, 1, mx, my);
      sameBearing(*sk, hit, far);
      sk->constrain(ConstraintType::Coincident, {hit, far}, {1, 0});
      made.push_back(far);
      myDiag = sk->solve();
      resolveState();
      emit message("Split");
      emit changed();
      myPts.clear();
      myHasStart = false;
      return true;
    }

    case SketchTool::MirrorGeometry: {
      if (mySelection.empty()) {
        emit message("Select geometry first");
        return false;
      }
      // The click picks the mirror line out of the existing geometry.
      EntityId axis = 0;
      double best = snapTol() * 4;
      for (const Entity& e : sk->entities()) {
        if (e.type != GeomType::Line) continue;
        if (std::find(mySelection.begin(), mySelection.end(), e.id) != mySelection.end())
          continue;
        double ax, ay, bx, by;
        if (!sk->lineOf(e.id, ax, ay, bx, by)) continue;
        const double dx = bx - ax, dy = by - ay;
        const double len = std::hypot(dx, dy);
        if (len < 1e-9) continue;
        const double d = std::fabs((x0 - ax) * (-dy / len) + (y0 - ay) * (dx / len));
        if (d < best) { best = d; axis = e.id; }
      }
      if (!axis) { emit message("Pick a line first"); return false; }
      double ax, ay, bx, by;
      sk->lineOf(axis, ax, ay, bx, by);
      const double dx = bx - ax, dy = by - ay;
      const double len = std::hypot(dx, dy);
      const double ux = dx / len, uy = dy / len;
      auto reflect = [&](double px, double py, double& rx, double& ry) {
        const double t = (px - ax) * ux + (py - ay) * uy;
        const double fx = ax + ux * t, fy = ay + uy * t;
        rx = 2 * fx - px; ry = 2 * fy - py;
      };
      for (EntityId id : mySelection) {
        const Entity* e = sk->entity(id);
        if (!e) continue;
        if (e->type == GeomType::Line) {
          double l1, m1, l2, m2, r1, s1, r2, s2;
          sk->lineOf(id, l1, m1, l2, m2);
          reflect(l1, m1, r1, s1);
          reflect(l2, m2, r2, s2);
          const EntityId n = line(r1, s1, r2, s2);
          if (n) sk->constrain(ConstraintType::Equal, {id, n});
        } else if (e->type == GeomType::Circle) {
          double ccx, ccy, cr, rx, ry;
          sk->circleOf(id, ccx, ccy, cr);
          reflect(ccx, ccy, rx, ry);
          const EntityId n = circle(rx, ry, cr);
          if (n) sk->constrain(ConstraintType::Equal, {id, n});
        }
      }
      if (made.empty()) { emit message("Nothing to mirror"); return false; }
      break;
    }

    default:
      return false;
  }

  if (made.empty()) return false;
  // Consuming the points is part of committing. Leaving them for the caller to
  // clear made "commit twice in a row" silently draw ONE figure spanning the
  // first point and the last, which is a bug the caller cannot see and the
  // geometry looks plausible for.
  myPts.clear();
  myHasStart = false;

  // The gate runs on the LAST primitive: a composite already carries its own
  // constraints, and running inference on every edge of a rectangle would
  // stack redundant horizontals on constraints that are already there.
  if (!tied) runGate(made.back(), ctrl);
  // A point drawn AT the sketch origin is attached to it. Without this
  // nothing ever anchors a sketch, every profile can slide, and no sketch can
  // become fully constrained however carefully it is dimensioned.
  if (!ctrl && !tied) attachToOrigin(made);
  myDiag = mySketch->solve();
  if (rectW && rectH) offerRectFields(rectW, rectH);
  else if (made.size() == 1 && !tied) offerFields(made.back());
  resolveState();
  return true;
}

void SketchSession::attachToOrigin(const std::vector<EntityId>& made) {
  // Once the origin has been picked it is a point of the sketch, and what is
  // drawn on it is joined to it like to any point. Before that there is no
  // point there to join to, and the first thing drawn on it is pinned at
  // (0, 0) -- once: what is drawn there afterwards is joined to that.
  const EntityId origin = originPoint();
  bool pinned = false;
  if (!origin)
    for (const auto& c : mySketch->constraints())
      if (c.type == ConstraintType::CoordinateX) pinned = true;
  auto attach = [&](EntityId id, int part) {
    if (origin) {
      // The gate may have joined it already, to the origin or to something
      // that is itself held there: a second join would say the same thing
      // twice. (A join to anything else -- the next side of a rectangle --
      // does not hold it, and it is still attached.)
      if (!heldAtOrigin(id, part)) mySketch->constrain(ConstraintType::Coincident, {id, origin}, {part, 0});
    } else {
      mySketch->constrain(ConstraintType::CoordinateX, {id}, {part}, 0.0);
      mySketch->constrain(ConstraintType::CoordinateY, {id}, {part}, 0.0);
    }
    pinned = true;
    emit message("On origin");
  };
  for (EntityId id : made) {
    if (pinned) break;
    if (id == origin) continue;
    const Entity* e = mySketch->entity(id);
    if (!e) continue;
    const int nParts = e->type == GeomType::Line ? 2 : e->type == GeomType::Point ? 1 : 0;
    for (int part = 0; part < nParts && !pinned; ++part) {
      double x, y;
      if (!mySketch->pointAt(id, part, x, y) || std::hypot(x, y) > 1e-9) continue;
      attach(id, part);
    }
    if (e->type == GeomType::Circle && !pinned) {
      double cx, cy, r;
      if (mySketch->circleOf(id, cx, cy, r) && std::hypot(cx, cy) < 1e-9) attach(id, 2);
    }
  }
}

void SketchSession::pushToolPoint(double u, double v) {
  myPts.emplace_back(u, v);
}

// ------------------------------------------------------------- selection

bool SketchSession::isPointSelected(EntityId id, int part) const {
  return std::find(myPointSel.begin(), myPointSel.end(), std::make_pair(id, part)) != myPointSel.end();
}

void SketchSession::clearSelection() {
  if (mySelection.empty() && myPointSel.empty() && !mySelConstraint) return;
  mySelection.clear(); myPointSel.clear();
  mySelConstraint = 0;
  emit changed();
}

bool SketchSession::isSelected(EntityId id) const {
  return std::find(mySelection.begin(), mySelection.end(), id) != mySelection.end();
}

EntityId SketchSession::entityAt(double u, double v, const std::function<bool(EntityId)>& ok) const {
  if (!myActive) return 0;
  // Nearest entity by distance to the CURVE, not to its handles: you select a
  // line by clicking the line.
  EntityId best = 0;
  // A floor under the pick radius. snapTol() scales with the camera, and
  // before the view has been fitted it can come back small enough that
  // nothing is ever within range -- so a click selects nothing and the whole
  // constraint toolbar appears dead for a reason that has nothing to do with
  // constraints.
  // About eight pixels: close enough to hit a one-pixel curve without
  // aiming, not so far that a click in open space lands on something.
  double bestD = std::max(snapTol() * 0.9, 1e-9);
  // The origin is a point, and is found as points are (pointAtCursor). It is
  // never "the curve under the cursor": Trim clicked near it would otherwise
  // take it for something to cut away, and delete it with all that is tied
  // to it.
  const EntityId origin = originPoint();
  for (const Entity& e : mySketch->entities()) {
    if (e.id == origin || (ok && !ok(e.id))) continue;
    double d = 1e30;
    if (e.type == GeomType::Line) {
      double ax, ay, bx, by;
      if (!mySketch->lineOf(e.id, ax, ay, bx, by)) continue;
      const double dx = bx - ax, dy = by - ay;
      const double len2 = dx * dx + dy * dy;
      double t = len2 > 1e-18 ? ((u - ax) * dx + (v - ay) * dy) / len2 : 0.0;
      t = std::clamp(t, 0.0, 1.0);
      d = std::hypot(u - (ax + t * dx), v - (ay + t * dy));
    } else if (e.type == GeomType::BSpline) {
      std::vector<std::pair<double,double>> poles;
      if (!mySketch->splinePoles(e.id, poles) || poles.size() < 2) continue;
      // Distance to the curve itself, as a fine polyline.
      poles.clear();
      for (int i = 0, steps = 32 * int(mySketch->entity(e.id)->params.size() / 2 + 1); i <= steps; ++i) {
        double x, y;
        if (mySketch->splinePoint(e.id, double(i) / steps, x, y)) poles.emplace_back(x, y);
      }
      d = 1e30;
      for (std::size_t i = 0; i + 1 < poles.size(); ++i) {
        const double ax2 = poles[i].first,     ay2 = poles[i].second;
        const double bx2 = poles[i + 1].first, by2 = poles[i + 1].second;
        const double dx2 = bx2 - ax2, dy2 = by2 - ay2;
        const double len2 = dx2 * dx2 + dy2 * dy2;
        double t = len2 > 1e-18 ? ((u - ax2) * dx2 + (v - ay2) * dy2) / len2 : 0.0;
        t = std::clamp(t, 0.0, 1.0);
        d = std::min(d, std::hypot(u - (ax2 + t * dx2), v - (ay2 + t * dy2)));
      }
    } else if (e.type == GeomType::Ellipse) {
      double cx, cy, radMaj, radMin, ang;
      if (!mySketch->ellipseOf(e.id, cx, cy, radMaj, radMin, ang)) continue;
      // Distance to an ellipse has no closed form, so the rim is sampled --
      // which is exact enough for a pick radius and avoids a Newton solve on
      // every mouse move.
      d = 1e30;
      for (int k = 0; k < 24; ++k) {
        const double t = 2 * M_PI * k / 24;
        const double ex = cx + radMaj * std::cos(t) * std::cos(ang)
                             - radMin * std::sin(t) * std::sin(ang);
        const double ey = cy + radMaj * std::cos(t) * std::sin(ang)
                             + radMin * std::sin(t) * std::cos(ang);
        d = std::min(d, std::hypot(u - ex, v - ey));
      }
    } else if (e.type == GeomType::Circle || e.type == GeomType::Arc) {
      double cx, cy, r;
      if (e.type == GeomType::Circle) {
        if (!mySketch->circleOf(e.id, cx, cy, r)) continue;
      } else {
        double ux, uy;
        if (!mySketch->pointAt(e.id, 2, cx, cy)) continue;
        if (!mySketch->pointAt(e.id, 0, ux, uy)) continue;
        r = std::hypot(ux - cx, uy - cy);
      }
      d = std::fabs(std::hypot(u - cx, v - cy) - r);
    } else if (e.type == GeomType::Text) {
      // Text is picked anywhere over its letters' box: aiming at a stroke of
      // a 3 mm letter is not a reasonable thing to ask.
      double x0 = 1e300, y0 = 1e300, x1 = -1e300, y1 = -1e300;
      for (const auto& loop : fc::textOutlines(*mySketch, e.id))
        for (const auto& q : loop) {
          x0 = std::min(x0, q.first); y0 = std::min(y0, q.second);
          x1 = std::max(x1, q.first); y1 = std::max(y1, q.second);
        }
      if (x0 > x1) continue;
      const double dx = std::max({x0 - u, 0.0, u - x1}), dy = std::max({y0 - v, 0.0, v - y1});
      d = std::hypot(dx, dy);
      if (d == 0) d = bestD * 0.5;   // inside: a hit, but a curve or point over it still wins
    } else {
      double px, py;
      if (!mySketch->pointAt(e.id, 0, px, py)) continue;
      d = std::hypot(u - px, v - py);
    }
    if (d < bestD) { bestD = d; best = e.id; }
  }
  return best;
}

bool SketchSession::toggleSelectionAt(double u, double v) {
  return selectAt(u, v, Pick::Toggle);
}

bool SketchSession::selectAt(double u, double v, Pick how) {
  const EntityId best = entityAt(u, v);
  if (!best) {
    // Clicking empty space clears, unless the modifier says the user is
    // building a set -- losing a careful multi-selection to one stray click is
    // the single most annoying thing a CAD app can do.
    if (how == Pick::Replace) clearSelection();
    return false;
  }
  auto it = std::find(mySelection.begin(), mySelection.end(), best);
  switch (how) {
    case Pick::Replace:
      mySelection.clear(); myPointSel.clear();
      mySelection.push_back(best);
      break;
    case Pick::Add:
      if (it == mySelection.end()) mySelection.push_back(best);
      break;
    case Pick::Toggle:
      if (it != mySelection.end()) mySelection.erase(it);
      else                          mySelection.push_back(best);
      break;
  }
  emit changed();
  return true;
}

int SketchSession::selectInBox(double u0, double v0, double u1, double v1,
                               bool crossing, Pick how) {
  if (!myActive) return 0;
  const double lo0 = std::min(u0, u1), hi0 = std::max(u0, u1);
  const double lo1 = std::min(v0, v1), hi1 = std::max(v0, v1);
  if (how == Pick::Replace) mySelection.clear(); myPointSel.clear();

  auto inside = [&](double x, double y) {
    return x >= lo0 && x <= hi0 && y >= lo1 && y <= hi1;
  };

  // Does the segment a-b pass through the box at all?
  auto crosses = [&](const QPointF& a, const QPointF& b) {
    double t0 = 0, t1 = 1;
    const double dx = b.x() - a.x(), dy = b.y() - a.y();
    const double p[4] = {-dx, dx, -dy, dy};
    const double q[4] = {a.x() - lo0, hi0 - a.x(), a.y() - lo1, hi1 - a.y()};
    for (int i = 0; i < 4; ++i) {
      if (std::fabs(p[i]) < 1e-15) { if (q[i] < 0) return false; continue; }
      const double r = q[i] / p[i];
      if (p[i] < 0) { if (r > t1) return false; t0 = std::max(t0, r); }
      else          { if (r < t0) return false; t1 = std::min(t1, r); }
    }
    return t0 <= t1;
  };

  int n = 0;
  const EntityId origin = originPoint();
  for (const Entity& e : mySketch->entities()) {
    // The origin is picked on purpose, by a click on it: a box dragged over
    // the middle of the sketch does not sweep it up with everything else.
    if (e.id == origin) continue;
    // The curve as it is actually drawn, so an arc is its arc and not the
    // whole circle it lies on, and a line crossing the box counts even when
    // neither of its ends is inside.
    std::vector<QPointF> pts = sampleEntity(*mySketch, e);
    if (pts.empty()) {
      double x, y;
      if (!mySketch->pointAt(e.id, 0, x, y)) continue;
      pts = {QPointF(x, y)};
    }
    bool all = true, any = false;
    for (const QPointF& p : pts) {
      if (std::isnan(p.x())) continue;          // a break between loops
      if (inside(p.x(), p.y())) any = true; else all = false;
    }
    if (!any && crossing)
      for (std::size_t i = 0; i + 1 < pts.size() && !any; ++i)
        if (!std::isnan(pts[i].x()) && !std::isnan(pts[i + 1].x()) && crosses(pts[i], pts[i + 1])) any = true;
    // Window (left-to-right) takes only what is ENTIRELY inside; crossing
    // (right-to-left) takes anything it touches.
    const bool take = crossing ? any : all;
    if (!take) continue;

    auto it = std::find(mySelection.begin(), mySelection.end(), e.id);
    if (how == Pick::Toggle && it != mySelection.end()) mySelection.erase(it);
    else if (it == mySelection.end()) mySelection.push_back(e.id);
    ++n;
  }
  emit changed();
  return n;
}

bool SketchSession::toggleConstructionOnSelection() {
  if (!myActive) return false;
  if (!mySelection.empty()) markUndo();
  if (mySelection.empty()) {
    // With nothing selected this flips the MODE for what comes next, which is
    // what Fusion's X does when the canvas is empty.
    myConstruction = !myConstruction;
    emit message(myConstruction ? "Construction" : "Normal");
    emit changed();
    return true;
  }
  for (EntityId id : selectionToEdit()) {
    const Entity* e = mySketch->entity(id);
    if (e) mySketch->setConstruction(id, !e->construction);
  }
  myDiag = mySketch->solve();
  resolveState();
  emit changed();
  return true;
}

bool SketchSession::deleteSelection() {
  if (!myActive) return false;
  // A selected CONSTRAINT deletes first: it is what the user picked last, and
  // deleting the geometry instead would be a very expensive misread.
  if (mySelConstraint) return deleteConstraint(mySelConstraint);
  if (mySelection.empty()) return false;
  // The origin is not something to delete: what is tied to it would be cut
  // loose, and there is no second one.
  const std::vector<EntityId> picked = selectionToEdit();
  if (picked.empty()) { emit message("Origin cannot be deleted"); return false; }
  markUndo();
  // Actually DELETE. This used to demote the selection to construction
  // geometry and report how many constraints it had removed, which left the
  // curves on screen and the user pressing Delete again.
  const int n = int(picked.size());
  int lostConstraints = 0;
  // A text in a box. Deleted, its box goes with it: the box was there for the
  // text. A line of the box deleted by itself leaves the text standing where
  // it is, out of the box -- not thrown back to a corner of what is left.
  std::vector<EntityId> doomed = picked;
  for (EntityId id : picked)
    if (const Entity* e = mySketch->entity(id); e && e->type == GeomType::Text)
      for (EntityId line : e->textBox)
        if (std::find(doomed.begin(), doomed.end(), line) == doomed.end()) doomed.push_back(line);
  for (EntityId id : picked)
    if (const EntityId text = mySketch->textOfFrame(id); text && std::find(doomed.begin(), doomed.end(), text) == doomed.end())
      fc::unboxText(*mySketch, text);
  for (EntityId id : doomed)
    lostConstraints += int(mySketch->removeEntity(id).size());
  mySelection.clear(); myPointSel.clear();
  myPts.clear();
  myHasStart = false;
  myDiag = mySketch->solve();
  resolveState();
  emit message(lostConstraints
                 ? QString("Deleted %1 · %2 constraints")
                     .arg(n).arg(lostConstraints)
                 : QString("Deleted %1").arg(n));
  emit changed();
  return true;
}

// ------------------------------------------------------------ constraints

namespace {
// One of the two is a fit point spline with an end on an end of the other
// (a line's or an arc's end, or another spline's).
bool splineMeets(const fc::sketch::Sketch& sk, fc::sketch::EntityId a, fc::sketch::EntityId b) {
  using fc::sketch::GeomType;
  for (int which = 0; which < 2; ++which) {
    const fc::sketch::EntityId sid = which ? a : b, oid = which ? b : a;
    const fc::sketch::Entity* sp = sk.entity(sid);
    const fc::sketch::Entity* other = sk.entity(oid);
    if (!sp || !other || sid == oid || sp->type != GeomType::BSpline || !sk.isFitSpline(sid) || sp->periodic) continue;
    std::vector<std::pair<double, double>> pts;
    if (!sk.splineDefPoints(sid, pts) || pts.size() < 2) continue;
    std::vector<std::pair<double, double>> ends;
    if (other->type == GeomType::Line || other->type == GeomType::Arc) {
      for (int part = 0; part < 2; ++part) {
        double x, y;
        if (sk.pointAt(oid, part, x, y)) ends.push_back({x, y});
      }
    } else if (other->type == GeomType::BSpline && !other->periodic) {
      std::vector<std::pair<double, double>> op;
      if (sk.splineDefPoints(oid, op) && op.size() >= 2) { ends.push_back(op.front()); ends.push_back(op.back()); }
    }
    for (const auto& mine : {pts.front(), pts.back()})
      for (const auto& theirs : ends)
        if (std::hypot(mine.first - theirs.first, mine.second - theirs.second) < 1e-6) return true;
  }
  return false;
}
}  // namespace

int SketchSession::picksFor(SketchTool t) {
  switch (t) {
    case SketchTool::ConHorizVert:
    case SketchTool::ConFix:      return 1;
    case SketchTool::ConSymmetry: return 3;
    default:                      return 2;
  }
}

std::vector<SketchSession::PickRef> SketchSession::picks() const {
  std::vector<PickRef> out(myPointSel.begin(), myPointSel.end());
  for (EntityId id : mySelection) out.emplace_back(id, -1);
  return out;
}

bool SketchSession::takesPoint(SketchTool t) {
  return t == SketchTool::ConCoincident || t == SketchTool::ConMidpoint || t == SketchTool::ConSymmetry ||
         t == SketchTool::ConFix;
}

bool SketchSession::pickFits(SketchTool t, const std::vector<PickRef>& have, const PickRef& pick) const {
  // P a point, L a line, C a circle or an arc, E an ellipse, B a spline, T text.
  auto kindOf = [&](const PickRef& k) {
    const Entity* e = mySketch ? mySketch->entity(k.first) : nullptr;
    if (!e) return '?';
    if (k.second >= 0) return 'P';
    switch (e->type) {
      case GeomType::Point:   return 'P';
      case GeomType::Line:    return 'L';
      case GeomType::Circle:
      case GeomType::Arc:     return 'C';
      case GeomType::Ellipse: return 'E';
      case GeomType::BSpline: return 'B';
      case GeomType::Text:    return 'T';
    }
    return '?';
  };
  if (std::find(have.begin(), have.end(), pick) != have.end()) return false;
  const char k = kindOf(pick), first = have.empty() ? 0 : kindOf(have.front());
  const std::size_t n = have.size();
  if (k == '?') return false;
  switch (t) {
    case SketchTool::ConFix:           return true;
    case SketchTool::ConHorizVert:     return k == 'L';
    case SketchTool::ConEqual:         return (k == 'L' || k == 'C') && (!first || k == first);
    case SketchTool::ConParallel:
    case SketchTool::ConPerpendicular:
    case SketchTool::ConCollinear:     return n < 2 && k == 'L';
    case SketchTool::ConTangent:
      return n < 2 && (k == 'L' || k == 'C' || k == 'E' || k == 'B') && !(first == 'L' && k == 'L');
    case SketchTool::ConConcentric: {
      if (n >= 2) return false;
      // Round things, by the rim or by the centre.
      const Entity* e = mySketch->entity(pick.first);
      const bool round = e->type == GeomType::Circle || e->type == GeomType::Arc || e->type == GeomType::Ellipse;
      return round && (pick.second < 0 || pick.second == 2) && (n == 0 || have.front().first != pick.first);
    }
    case SketchTool::ConCoincident:    return n < 2 && (k == 'P' || k == 'L' || k == 'C' || k == 'B');
    case SketchTool::ConMidpoint:      return n < 2 && (k == 'P' || k == 'L') && k != first;
    case SketchTool::ConSymmetry:
      // Two of a kind, then the line between them.
      if (n == 2) return k == 'L';
      return n < 2 && (k == 'P' || k == 'L' || k == 'C') && (!first || k == first);
    default:                           return true;
  }
}

bool SketchSession::constraintSuits(SketchTool t) const {
  std::vector<PickRef> have;
  for (const PickRef& k : picks()) {
    if (!pickFits(t, have, k)) return false;
    have.push_back(k);
  }
  return true;
}

bool SketchSession::constraintPickAt(double u, double v, EntityId& id, int& part) const {
  if (!mySketch || !isConstraintTool(myTool)) return false;
  const auto have = picks();
  EntityId pid = 0; int pp = 0;
  if (pointAtCursor(u, v, pid, pp)) {
    // A sketch point is an entity of its own, and is picked as one.
    const Entity* e = mySketch->entity(pid);
    const bool whole = e && e->type == GeomType::Point;
    if (pickFits(myTool, have, {pid, whole ? -1 : pp})) { id = pid; part = pp; return true; }
  }
  const EntityId curve = entityAt(u, v, [&](EntityId e) { return pickFits(myTool, have, {e, -1}); });
  if (!curve) return false;
  id = curve; part = -1;
  return true;
}

bool SketchSession::pickable(EntityId id) const {
  if (!isConstraintTool(myTool) || isSelected(id)) return true;
  const auto have = picks();
  if (pickFits(myTool, have, {id, -1})) return true;
  for (const PickRef& k : myPointSel) if (k.first == id) return true;
  // By one of its points, then.
  const Entity* e = mySketch ? mySketch->entity(id) : nullptr;
  return e && e->type != GeomType::Point && e->type != GeomType::Text &&
         pickFits(myTool, have, {id, e->type == GeomType::Circle || e->type == GeomType::Ellipse ? 2 : 0});
}

bool SketchSession::constraintButton(SketchTool t) {
  if (!myActive) return false;
  myConflict = {};
  const bool had = !mySelection.empty() || !myPointSel.empty();
  if (had && constraintSuits(t) && int(mySelection.size() + myPointSel.size()) >= picksFor(t)) {
    // What is selected has it at once, and it is the tool for the next ones.
    const bool ok = applyConstraintTool(t);
    mySelection.clear(); myPointSel.clear();
    const Conflict refused = myConflict;
    const SketchTool back = beforeConstraint();
    setTool(t);
    myReturn = back;
    myConflict = refused;
    emit changed();
    return ok;
  }
  // What is selected is the first of its picks where it can be, and is let go
  // where it cannot: the constraint was asked for, so it is what happens next.
  if (had && !constraintSuits(t)) { mySelection.clear(); myPointSel.clear(); }
  const SketchTool from = beforeConstraint();
  if (myTool == t && !had) {         // pressed again: put it down
    setTool(from);
    emit message("Select");
    return false;
  }
  setTool(t);
  myReturn = from;
  const int left = picksFor(t) - int(mySelection.size() + myPointSel.size());
  emit message(left < picksFor(t)           ? QString("%1 more").arg(left)
               : t == SketchTool::ConSymmetry ? QString("Pick two, then the line")
               : left == 1                    ? QString("Pick one")
                                              : QString("Pick two"));
  emit changed();
  return true;
}

// The tool Escape goes back to out of a constraint. (Fillet and Offset have a
// window of their own, which has closed by then.)
SketchTool SketchSession::beforeConstraint() const {
  const SketchTool from = isConstraintTool(myTool) ? myReturn : myTool;
  return from == SketchTool::SketchFillet || from == SketchTool::Offset ? SketchTool::Select : from;
}

bool SketchSession::applyConstraintTool(SketchTool t) {
  if (!myActive) return false;
  if (mySelection.empty() && myPointSel.empty()) {
    emit message("Select geometry first");
    return false;
  }
  // All of it or none of it: some constraints are made of two (Fix, Collinear),
  // and one that is refused must leave neither half of itself behind nor a
  // step in the undo list that undoes nothing.
  myConflict = {};
  const auto before = mySketch->captureState();
  std::vector<ConstraintId> blame;
  const bool ok = tryConstraint(t, blame);
  if (ok) {
    pushUndo(before);
  } else {
    mySketch->restoreState(before);
    myDiag = mySketch->solve();
    if (!blame.empty()) myConflict = {t, mySelection, myPointSel, blame, {}};
  }
  resolveState();
  emit changed();
  return ok;
}

void SketchSession::clearConflict() {
  if (!myConflict.on()) return;
  myConflict = {};
  myShowConstraint = 0;
  emit message("Cancelled");
  emit changed();
}

bool SketchSession::replaceConflict(ConstraintId id) {
  if (!myActive || !blamed(id)) return false;
  Conflict c = myConflict;
  c.dropped.push_back(id);
  const auto selection = mySelection;
  const auto points = myPointSel;
  const auto before = mySketch->captureState();
  mySelection = c.curves;
  myPointSel = c.points;
  for (ConstraintId gone : c.dropped) dropConstraint(gone);
  mySketch->solve();
  c.blame.clear();
  const bool ok = tryConstraint(c.tool, c.blame);
  mySelection = selection;
  myPointSel = points;
  myShowConstraint = 0;
  if (ok) {
    pushUndo(before);
    emit message("Replaced");
  } else {
    // Something else as well: asked about in its turn, with nothing changed yet.
    mySketch->restoreState(before);
    myDiag = mySketch->solve();
    myConflict = c.blame.empty() ? Conflict{} : c;
  }
  resolveState();
  return ok;
}

bool SketchSession::tryConstraint(SketchTool t, std::vector<ConstraintId>& blame) {
  std::vector<ConstraintId> had;
  for (const auto& c : mySketch->constraints()) had.push_back(c.id);
  const auto sizes = autoc::sizesOf(*mySketch);
  auto isOld = [&](ConstraintId id) { return std::find(had.begin(), had.end(), id) != had.end(); };
  // What it is between: the points picked as points, then the curves (and
  // sketch points) picked whole. `P[i]` is which point of S[i] was picked,
  // -1 for the whole thing.
  std::vector<EntityId> S;
  std::vector<int> P;
  for (const auto& pt : myPointSel) { S.push_back(pt.first); P.push_back(pt.second); }
  for (EntityId id : mySelection) { S.push_back(id); P.push_back(-1); }
  auto* sk = mySketch;
  auto need = [&](std::size_t n, const char* what) {
    if (S.size() == n) return true;
    emit message(QString("%1: select %2 first").arg(what).arg(n));
    return false;
  };
  auto typeOf = [&](EntityId id) {
    const Entity* e = sk->entity(id);
    return e ? e->type : GeomType::Point;
  };

  fc::sketch::ConstraintId made = 0;
  switch (t) {
    case SketchTool::ConHorizVert: {
      // One action, two meanings: Fusion picks by which way the line leans.
      for (EntityId id : S) {
        if (typeOf(id) != GeomType::Line) continue;
        double ax, ay, bx, by;
        sk->lineOf(id, ax, ay, bx, by);
        made = sk->constrain(std::fabs(bx - ax) >= std::fabs(by - ay)
                                 ? ConstraintType::Horizontal
                                 : ConstraintType::Vertical, {id});
      }
      break;
    }
    case SketchTool::ConParallel:
      if (!need(2, "Parallel")) return false;
      made = sk->constrain(ConstraintType::Parallel, {S[0], S[1]});
      break;
    case SketchTool::ConPerpendicular:
      if (!need(2, "Perpendicular")) return false;
      made = sk->constrain(ConstraintType::Perpendicular, {S[0], S[1]});
      break;
    case SketchTool::ConTangent: {
      if (!need(2, "Tangent")) return false;
      // A spline is tangent to another curve where one of its ends meets
      // that curve's end; anywhere else there is nothing to hold it by.
      const bool spline = typeOf(S[0]) == GeomType::BSpline || typeOf(S[1]) == GeomType::BSpline;
      if (spline && !splineMeets(*sk, S[0], S[1])) {
        emit message("Join the ends first");
        return false;
      }
      made = sk->constrain(ConstraintType::Tangent, {S[0], S[1]});
      break;
    }
    case SketchTool::ConEqual:
      if (S.size() < 2) { emit message("Equal: select 2 first"); return false; }
      for (std::size_t i = 1; i < S.size(); ++i)
        made = sk->constrain(ConstraintType::Equal, {S[0], S[i]});
      break;
    case SketchTool::ConCoincident: {
      if (!need(2, "Coincident")) return false;
      // The two points that are nearest each other, of the points each thing
      // has: a line's or an arc's ends, a spline's ends, a circle's centre,
      // a point itself. (It was always the END of the first and the START of
      // the second, which moved ends nobody meant and did nothing at all for
      // a sketch point, which has neither.)
      auto pointsOf = [&](EntityId id) {
        std::vector<int> parts;
        const Entity* e = sk->entity(id);
        if (!e) return parts;
        switch (e->type) {
          case GeomType::Line: case GeomType::Arc: parts = {0, 1}; break;
          case GeomType::Circle: case GeomType::Ellipse: parts = {2}; break;
          case GeomType::BSpline: {
            std::vector<std::pair<double, double>> pts;
            if (!e->periodic && sk->splineDefPoints(id, pts) && pts.size() >= 2) parts = {0, int(pts.size()) - 1};
            break;
          }
          default: parts = {0}; break;
        }
        return parts;
      };
      // A sketch point picked whole -- the origin is one -- is a point picked
      // as a point: with a curve picked by its body it is put ON the curve
      // (the line comes to pass through the origin), not joined to whichever
      // end of that curve happens to be nearer.
      for (std::size_t i = 0; i < 2; ++i)
        if (P[i] < 0 && typeOf(S[i]) == GeomType::Point && sk->entity(S[i])) P[i] = 0;
      if (P[0] < 0 && P[1] >= 0) { std::swap(S[0], S[1]); std::swap(P[0], P[1]); }
      // A point picked as a point is that point. Two of them meet; one, with
      // a curve picked whole, is put ON the curve.
      if (P[0] >= 0 && P[1] >= 0) {
        made = sk->constrain(ConstraintType::Coincident, {S[0], S[1]}, {P[0], P[1]});
        break;
      }
      if (P[0] >= 0 && typeOf(S[1]) != GeomType::Point) {
        made = sk->constrain(ConstraintType::PointOnObject, {S[0], S[1]}, {P[0], 0});
        break;
      }
      int pa = -1, pb = -1;
      double nearest = 1e300;
      for (int a : P[0] >= 0 ? std::vector<int>{P[0]} : pointsOf(S[0]))
        for (int b : pointsOf(S[1])) {
          double ax, ay, bx, by;
          if (!sk->pointAt(S[0], a, ax, ay) || !sk->pointAt(S[1], b, bx, by)) continue;
          const double d = std::hypot(ax - bx, ay - by);
          if (d < nearest) { nearest = d; pa = a; pb = b; }
        }
      if (pa < 0) { emit message("Cannot apply here"); return false; }
      made = sk->constrain(ConstraintType::Coincident, {S[0], S[1]}, {pa, pb});
      break;
    }
    case SketchTool::ConCollinear:
      if (!need(2, "Collinear")) return false;
      // Collinear is parallel plus a shared point; there is no dedicated type.
      sk->constrain(ConstraintType::Parallel, {S[0], S[1]});
      made = sk->constrain(ConstraintType::PointOnObject, {S[0], S[1]}, {0, 0});
      break;
    case SketchTool::ConConcentric: {
      if (!need(2, "Concentric")) return false;
      const int p0 = typeOf(S[0]) == GeomType::Line ? 0 : 2;
      const int p1 = typeOf(S[1]) == GeomType::Line ? 0 : 2;
      made = sk->constrain(ConstraintType::Coincident, {S[0], S[1]}, {p0, p1});
      break;
    }
    case SketchTool::ConMidpoint:
      if (!need(2, "Midpoint")) return false;
      made = sk->constrain(ConstraintType::Midpoint, {S[0], S[1]}, {std::max(P[0], 0), 0});
      break;
    case SketchTool::ConSymmetry:
      if (!need(3, "Symmetry")) return false;
      if (P[0] < 0 && P[1] < 0 && typeOf(S[0]) == GeomType::Line && typeOf(S[1]) == GeomType::Line) {
        // Two lines: both ends of each, paired the way they are drawn -- the
        // end nearest to where the first one's start would be reflected.
        double ax, ay, bx, by, x, y, x0, y0, x1, y1;
        if (!sk->lineOf(S[2], ax, ay, bx, by) || !sk->pointAt(S[0], 0, x, y) ||
            !sk->pointAt(S[1], 0, x0, y0) || !sk->pointAt(S[1], 1, x1, y1)) return false;
        const double dx = bx - ax, dy = by - ay, l2 = dx * dx + dy * dy;
        if (l2 < 1e-18) return false;
        const double f = ((x - ax) * dx + (y - ay) * dy) / l2;
        const double rx = 2 * (ax + f * dx) - x, ry = 2 * (ay + f * dy) - y;
        const int q = std::hypot(rx - x0, ry - y0) <= std::hypot(rx - x1, ry - y1) ? 0 : 1;
        sk->constrain(ConstraintType::Symmetric, {S[0], S[1], S[2]}, {0, q, 0});
        made = sk->constrain(ConstraintType::Symmetric, {S[0], S[1], S[2]}, {1, 1 - q, 0});
        break;
      }
      {
        // A circle or an arc by its centre.
        auto partOf = [&](std::size_t i) {
          return P[i] >= 0 ? P[i] : typeOf(S[i]) == GeomType::Circle || typeOf(S[i]) == GeomType::Arc ? 2 : 0;
        };
        made = sk->constrain(ConstraintType::Symmetric, {S[0], S[1], S[2]}, {partOf(0), partOf(1), 0});
      }
      break;
    case SketchTool::ConFix: {
      // Pin every selected entity's defining point where it sits. The pair of
      // CoordinateX/Y is what makes a sketch stop sliding.
      for (std::size_t i = 0; i < S.size(); ++i) {
        const EntityId id = S[i];
        // Where it is held: the point that was picked; else a circle, an arc
        // or an ellipse by its centre, anything else by its (first) point.
        const GeomType ty = typeOf(id);
        const int part = P[i] >= 0 ? P[i]
                       : (ty == GeomType::Circle || ty == GeomType::Arc || ty == GeomType::Ellipse) ? 2 : 0;
        double x, y;
        if (!sk->pointAt(id, part, x, y)) continue;
        sk->constrain(ConstraintType::CoordinateX, {id}, {part}, x);
        made = sk->constrain(ConstraintType::CoordinateY, {id}, {part}, y);
      }
      break;
    }
    case SketchTool::ConCurvature:
      if (!need(2, "Curvature")) return false;
      // Curvature continuity is something a spline has with the curve it
      // runs on from: same direction and same curvature where they meet.
      if (!splineMeets(*sk, S[0], S[1])) {
        emit message("Join the ends first");
        return false;
      }
      made = sk->constrain(ConstraintType::Curvature, {S[0], S[1]});
      break;
    default:
      return false;
  }

  if (!made) {
    emit message("Cannot apply here");
    return false;
  }
  std::vector<ConstraintId> own;
  for (const auto& c : mySketch->constraints()) if (!isOld(c.id)) own.push_back(c.id);
  // Made, but with nothing behind it: the solver has no form for that pairing
  // (a point on an ellipse, two splines made equal). Kept, it would be listed
  // as a constraint and hold nothing.
  for (ConstraintId id : own)
    if (!mySketch->enforced(id)) { emit message("Cannot apply here"); return false; }
  // FAILED and CONFLICTING are the same situation from the user's side and are
  // handled together: a solve that fails puts the geometry back, so a
  // constraint kept after one would be listed and not be true.
  // Nor is one that is met by squashing something to a point.
  auto solves = [&] {
    myDiag = mySketch->solve();
    return myDiag.status != fc::sketch::SolveStatus::Failed && myDiag.status != fc::sketch::SolveStatus::Conflicting &&
           !autoc::squashed(*mySketch, sizes);
  };
  const auto home = mySketch->captureParams();
  if (solves()) return true;
  // Two lines exactly square, asked to be parallel (or the other way about):
  // turning either way is as good as the other, and the solver, which only
  // follows a slope, stands still on the top of it. So one of them is turned to
  // where it is wanted first, about its middle and at its own length -- the one
  // picked last if it can be, since the first is what it is to be made like.
  if (t == SketchTool::ConParallel || t == SketchTool::ConPerpendicular || t == SketchTool::ConCollinear) {
    for (const std::size_t i : {std::size_t(1), std::size_t(0)}) {
      mySketch->restoreParams(home);
      double x1, y1, x2, y2, u1, v1, u2, v2;
      if (!mySketch->lineOf(S[i], x1, y1, x2, y2) || !mySketch->lineOf(S[1 - i], u1, v1, u2, v2)) continue;
      double turn = std::atan2(v2 - v1, u2 - u1) - std::atan2(y2 - y1, x2 - x1) + (t == SketchTool::ConPerpendicular ? M_PI / 2 : 0);
      turn = std::remainder(turn, M_PI);          // whichever way round is nearer
      mySketch->transformEntities({S[i]}, (x1 + x2) / 2, (y1 + y2) / 2, turn, 1, 0, 0);
      if (solves()) return true;
    }
    mySketch->restoreParams(home);
  }

  // NAME the constraints it fought with, so that one of them can be given up
  // for it: "d3 is in the way" can be acted on where "unsolvable" cannot.
  for (ConstraintId other : autoc::inTheWay(*mySketch, own)) {
    const ConstraintId twin = pinTwin(other);
    if (!twin || std::find(blame.begin(), blame.end(), twin) == blame.end()) blame.push_back(other);
  }
  QStringList names;
  for (ConstraintId id : blame) names << constraintKind(id);
  emit message(names.isEmpty() ? QString("Cannot apply here") : "In the way: " + names.join(", "));
  return false;
}


// ------------------------------------------------------------------- undo

void SketchSession::markUndo() {
  if (!myActive || !mySketch) return;
  pushUndo(mySketch->captureState());
}

void SketchSession::pushUndo(fc::sketch::Sketch::State state) {
  myConflict = {};           // the sketch it was about has moved on
  myUndo.push_back(std::move(state));
  // A new edit invalidates the redo branch, as everywhere else.
  myRedo.clear();
  // Bounded, so a long session cannot grow without limit. Fifty steps is well
  // past what anyone reaches for.
  if (myUndo.size() > 50) myUndo.erase(myUndo.begin());
}

void SketchSession::syncFilletCorners() {
  if (!scratching() || !mySketch) return;
  // One arc for each corner the window has rounded: after a step back or
  // forward, what it remembers is made to match what is there. (Counted, not
  // popped one per step: a step is not always a corner.)
  int arcs = 0;
  for (const Entity& e : mySketch->entities()) arcs += e.type == GeomType::Arc;
  const std::size_t there = std::size_t(std::max(0, arcs - myScratchArcs));
  while (myFilletCorners.size() > there) {
    myFilletUndone.push_back(myFilletCorners.back());
    myFilletCorners.pop_back();
  }
  while (myFilletCorners.size() < there && !myFilletUndone.empty()) {
    myFilletCorners.push_back(myFilletUndone.back());
    myFilletUndone.pop_back();
  }
}

fc::sketch::EntityId SketchSession::filletLead() const {
  if (!mySketch || !myFilletLead || !scratching()) return 0;
  const Entity* e = mySketch->entity(myFilletLead);
  if (!e || e->type != GeomType::Arc) return 0;
  for (const auto& c : mySketch->constraints())
    if (c.type == ConstraintType::Radius && c.driving && !c.operands.empty() && c.operands[0] == myFilletLead) return myFilletLead;
  return 0;
}

bool SketchSession::undo() {
  if (!myActive || !mySketch || myUndo.empty()) {
    emit message("Nothing to undo");
    return false;
  }
  myConflict = {};
  myRedo.push_back(mySketch->captureState());
  mySketch->restoreState(myUndo.back());
  myUndo.pop_back();
  // In the Round window a step back takes the corner out of what the window
  // remembers too, or the next radius typed would round it again.
  syncFilletCorners();
  if (!filletLead()) {
    if (myFilletLead) myFilletLeadWas = myFilletLead;       // a redo may bring it back
    myFilletLead = 0;
  }
  mySelection.clear(); myPointSel.clear();
  myPts.clear();
  myHasStart = false;
  myDiag = mySketch->solve();
  resolveState();
  emit message("Undo");
  emit changed();
  return true;
}

bool SketchSession::redo() {
  if (!myActive || !mySketch || myRedo.empty()) {
    emit message("Nothing to redo");
    return false;
  }
  myConflict = {};
  myUndo.push_back(mySketch->captureState());
  mySketch->restoreState(myRedo.back());
  myRedo.pop_back();
  syncFilletCorners();
  if (!filletLead()) {
    // The corner the redo brought back may be the one with the radius on it.
    myFilletLead = myFilletLeadWas;
    if (!filletLead()) myFilletLead = 0;
  }
  mySelection.clear(); myPointSel.clear();
  myPts.clear();
  myHasStart = false;
  myDiag = mySketch->solve();
  resolveState();
  emit message("Redo");
  emit changed();
  return true;
}

// ------------------------------------------------------- constraint glyphs
//
// Where each constraint's marker sits. Anchored to the geometry it acts on and
// pushed off it along the normal, so a glyph never lands on the curve it is
// describing and two constraints on the same line do not stack.
std::vector<SketchSession::Glyphs> SketchSession::constraintGlyphs() const {
  std::vector<Glyphs> out;
  if (!myActive || !mySketch || !myShowConstraints) return out;

  // How far off the curve to sit, in model units, scaled so the offset stays
  // roughly constant on screen at any zoom.
  const double off = std::max(snapTol() * 1.6, 1e-6);

  // Count how many glyphs each entity already carries, so the second and third
  // step further out instead of overlapping.
  std::map<EntityId, int> stacked;
  double mu = 0, mv = 0;
  const bool haveMid = centroid(mu, mv);

  for (const auto& c : mySketch->constraints()) {
    const bool pin = c.type == ConstraintType::CoordinateX || c.type == ConstraintType::CoordinateY;
    // Dimensions draw their own text and are handled elsewhere.
    if ((c.isDimension() && !pin) || c.operands.empty()) continue;
    // Points that coincide are drawn as one point: that IS the constraint, and
    // a badge on every corner of every profile buries the sketch.
    const EntityId host = c.operands.front();
    const Entity* e = mySketch->entity(host);
    if (!e) continue;
    if (c.type == ConstraintType::Coincident) {
      // A join has a marker too, below and beside the point it joins at, or
      // it could not be picked and taken away. Several joins at one corner
      // (and a Fix there) fall together into one stack.
      double px, py;
      if (!mySketch->pointAt(host, c.operandPart.empty() ? 0 : c.operandPart[0], px, py)) continue;
      out.push_back({c.id, px + off * 0.9, py - off * 0.9, int(c.type)});
      continue;
    }
    if (pin) {
      // A Fix sits right at the point it pins, nudged up so the point shows.
      double px, py;
      if (!mySketch->pointAt(host, c.operandPart.empty() ? 0 : c.operandPart[0], px, py)) continue;
      out.push_back({c.id, px + off * 0.9, py + off * 0.9, int(c.type)});
      continue;
    }

    double ax = 0, ay = 0, nx = 0, ny = 1;
    if (e->type == GeomType::Line) {
      double x1, y1, x2, y2;
      if (!mySketch->lineOf(host, x1, y1, x2, y2)) continue;
      ax = (x1 + x2) / 2; ay = (y1 + y2) / 2;
      const double dx = x2 - x1, dy = y2 - y1;
      const double len = std::hypot(dx, dy);
      if (len > 1e-9) { nx = -dy / len; ny = dx / len; }
      // Outside the profile, like the dimensions.
      if (haveMid && nx * (ax - mu) + ny * (ay - mv) < 0) { nx = -nx; ny = -ny; }
      // Along the line a little, so it does not sit on the dimension that
      // usually measures this line from its middle.
      ax += dx / std::max(len, 1e-9) * off * 1.4;
      ay += dy / std::max(len, 1e-9) * off * 1.4;
    } else if (e->type == GeomType::Circle || e->type == GeomType::Arc) {
      double cx, cy, r;
      if (!mySketch->circleOf(host, cx, cy, r)) continue;
      ax = cx; ay = cy + r;
      nx = 0; ny = 1;
    } else {
      if (!mySketch->pointAt(host, 0, ax, ay)) continue;
    }

    const int n = stacked[host]++;
    const double d = off * (1.0 + n * 0.9);
    out.push_back({c.id, ax + nx * d, ay + ny * d, int(c.type)});
  }
  return out;
}

double SketchSession::glyphScale() const {
  // ~7px half-size. Big enough to hit, small enough not to clutter a dense
  // sketch.
  const double px = myVp.pixelSize();
  return px > 0 ? px * 10.0 : 1.7;
}

bool SketchSession::constraintAt(double u, double v,
                                 fc::sketch::ConstraintId& out) const {
  // The badge is twenty pixels across; its hit area is the badge.
  const double tol = std::max({snapTol(), glyphScale() * 1.1, 1e-9});
  double best = tol * tol;
  bool found = false;
  for (const auto& g : constraintGlyphs()) {
    const double d2 = (g.u - u) * (g.u - u) + (g.v - v) * (g.v - v);
    if (d2 < best) { best = d2; out = g.id; found = true; }
  }
  return found;
}

QString constraintIconName(int constraintType) {
  using CT = ConstraintType;
  switch (CT(constraintType)) {
    case CT::Horizontal:
    case CT::Vertical:      return "Horizontal/Vertical";
    case CT::Parallel:      return "Parallel";
    case CT::Perpendicular: return "Perpendicular";
    case CT::Tangent:       return "Tangent";
    case CT::Equal:         return "Equal";
    case CT::Coincident:
    case CT::PointOnObject: return "Coincident";
    case CT::Symmetric:     return "Symmetry";
    case CT::Midpoint:      return "Midpoint";
    case CT::CoordinateX:
    case CT::CoordinateY:   return "Fix/UnFix";
    default:                return QString();
  }
}

std::vector<fc::sketch::ConstraintId> SketchSession::constraintsNear(fc::sketch::ConstraintId id) const {
  std::vector<ConstraintId> out;
  const auto all = constraintGlyphs();
  const Glyphs* mine = nullptr;
  for (const auto& g : all) if (g.id == id) mine = &g;
  if (!mine) return out;
  const double tol = glyphScale() * 1.3;
  bool fix = false;
  for (const auto& g : all) {
    if (std::hypot(g.u - mine->u, g.v - mine->v) > tol) continue;
    // A Fix is two constraints (across and up) that are one thing to a person.
    const bool pin = ConstraintType(g.type) == ConstraintType::CoordinateX ||
                     ConstraintType(g.type) == ConstraintType::CoordinateY;
    if (pin && fix) continue;
    fix = fix || pin;
    out.push_back(g.id);
  }
  return out;
}

void SketchSession::showConstraint(fc::sketch::ConstraintId id) {
  if (myShowConstraint == id) return;
  myShowConstraint = id;
  emit changed();
}

bool SketchSession::constraintTouches(EntityId e) const {
  const ConstraintId id = myShowConstraint ? myShowConstraint : mySelConstraint;
  if (!id || !mySketch) return false;
  const fc::sketch::Constraint* c = mySketch->constraint(id);
  return c && std::find(c->operands.begin(), c->operands.end(), e) != c->operands.end();
}

QString SketchSession::constraintKind(fc::sketch::ConstraintId id) const {
  const fc::sketch::Constraint* c = mySketch ? mySketch->constraint(id) : nullptr;
  if (!c) return QString();
  using CT = ConstraintType;
  switch (c->type) {
    case CT::Horizontal:    return "Horizontal";
    case CT::Vertical:      return "Vertical";
    case CT::Parallel:      return "Parallel";
    case CT::Perpendicular: return "Perpendicular";
    case CT::Tangent:       return "Tangent";
    case CT::Equal:         return "Equal";
    case CT::Coincident:    return "Coincident";
    case CT::PointOnObject: return "Point on curve";
    case CT::Symmetric:     return "Symmetry";
    case CT::Midpoint:      return "Midpoint";
    case CT::Curvature:     return "Curvature";
    case CT::CoordinateX:
    case CT::CoordinateY:   return "Fix";
    default:                return c->name.empty() ? QString("Constraint") : QString::fromStdString(c->name);
  }
}

QString SketchSession::constraintRow(fc::sketch::ConstraintId id, EntityId on) const {
  const fc::sketch::Constraint* c = mySketch ? mySketch->constraint(id) : nullptr;
  if (!c) return QString();
  const bool pin = c->type == ConstraintType::CoordinateX || c->type == ConstraintType::CoordinateY;
  if (c->isDimension() && !pin) return dimensionLabel(id);
  QStringList with;
  for (EntityId e : c->operands)
    if (const Entity* en = mySketch->entity(e); en && e != on && !with.contains(QString::fromStdString(en->name)))
      with << QString::fromStdString(en->name);
  return with.isEmpty() ? constraintKind(id) : constraintKind(id) + "  " + with.join(", ");
}

std::vector<fc::sketch::ConstraintId> SketchSession::constraintsOn(EntityId id, int part) const {
  std::vector<ConstraintId> out;
  if (!mySketch) return out;
  for (const auto& c : mySketch->constraints()) {
    bool on = false;
    for (std::size_t i = 0; i < c.operands.size(); ++i)
      if (c.operands[i] == id && (part < 0 || (i < c.operandPart.size() && c.operandPart[i] == part))) on = true;
    if (!on) continue;
    const ConstraintId twin = pinTwin(c.id);
    if (twin && std::find(out.begin(), out.end(), twin) != out.end()) continue;
    // A size that is only on offer beside what was just drawn is not one yet.
    if (std::find(myEditorDims.begin(), myEditorDims.end(), c.id) != myEditorDims.end()) continue;
    out.push_back(c.id);
  }
  return out;
}

fc::sketch::ConstraintId SketchSession::pinTwin(fc::sketch::ConstraintId id) const {
  const fc::sketch::Constraint* c = mySketch ? mySketch->constraint(id) : nullptr;
  if (!c || (c->type != ConstraintType::CoordinateX && c->type != ConstraintType::CoordinateY)) return 0;
  const ConstraintType other = c->type == ConstraintType::CoordinateX ? ConstraintType::CoordinateY : ConstraintType::CoordinateX;
  for (const auto& o : mySketch->constraints())
    if (o.type == other && o.operands == c->operands && o.operandPart == c->operandPart) return o.id;
  return 0;
}

void SketchSession::dropConstraint(fc::sketch::ConstraintId id) {
  // (Both halves of a Fix: half of one still held the point one way.)
  const ConstraintId twin = pinTwin(id);
  mySketch->removeConstraint(id);
  if (twin) mySketch->removeConstraint(twin);
}

QString SketchSession::describeConstraint(fc::sketch::ConstraintId id) const {
  const fc::sketch::Constraint* c = mySketch ? mySketch->constraint(id) : nullptr;
  if (!c) return QString();
  if (c->type == ConstraintType::Offset)
    // Pairs, not a list of everything it touches.
    return QString("Offset: %1 curve%2 held to what %3 offset from").arg(c->operands.size() / 2)
        .arg(c->operands.size() / 2 == 1 ? "" : "s").arg(c->operands.size() / 2 == 1 ? "it was" : "they were");
  const QString what = constraintKind(id);
  QStringList of;
  for (EntityId e : c->operands) {
    const Entity* en = mySketch->entity(e);
    if (!en) continue;
    switch (en->type) {
      case GeomType::Line:    of << "line"; break;
      case GeomType::Circle:  of << "circle"; break;
      case GeomType::Arc:     of << "arc"; break;
      case GeomType::Ellipse: of << "ellipse"; break;
      case GeomType::BSpline: of << "spline"; break;
      case GeomType::Text:    of << "text"; break;
      default:                of << "point"; break;
    }
  }
  return of.isEmpty() ? what : what + ": " + of.join(" and ");
}

void SketchSession::selectConstraint(fc::sketch::ConstraintId id) {
  if (mySelConstraint == id) return;
  mySelConstraint = id;
  emit changed();
}

bool SketchSession::deleteConstraint(fc::sketch::ConstraintId id) {
  if (!myActive || !mySketch) return false;
  const fc::sketch::Constraint* c = mySketch->constraint(id);
  if (!c) return false;
  const QString name = constraintKind(id);
  markUndo();
  dropConstraint(id);
  if (!mySketch->constraint(mySelConstraint)) mySelConstraint = 0;
  myShowConstraint = 0;
  myDiag = mySketch->solve();
  resolveState();
  emit message(QString("Removed %1 · %2 free")
                 .arg(name).arg(myDiag.dof));
  emit changed();
  return true;
}

// ------------------------------------------------- patterns and projection

int SketchSession::patternSelection(int count, double dx, double dy) {
  if (!myActive || mySelection.empty() || count < 2) return 0;
  if (std::hypot(dx, dy) < 1e-9) {
    emit message("No spacing");
    return 0;
  }
  markUndo();
  int made = 0;
  // Copy from a SNAPSHOT of the selection: adding to the sketch while walking
  // it would pattern the copies too and run away.
  const std::vector<EntityId> src = selectionToEdit();
  for (int c = 1; c < count; ++c) {
    const double ox = dx * c, oy = dy * c;
    for (EntityId id : src) {
      const Entity* e = mySketch->entity(id);
      if (!e) continue;
      EntityId copy = 0;
      if (e->type == GeomType::Line) {
        double a, b, c2, d;
        if (!mySketch->lineOf(id, a, b, c2, d)) continue;
        copy = mySketch->addLine(a + ox, b + oy, c2 + ox, d + oy);
        if (copy) mySketch->constrain(ConstraintType::Equal, {id, copy});
      } else if (e->type == GeomType::Circle) {
        double cx, cy, r;
        if (!mySketch->circleOf(id, cx, cy, r)) continue;
        copy = mySketch->addCircle(cx + ox, cy + oy, r);
        if (copy) mySketch->constrain(ConstraintType::Equal, {id, copy});
      } else if (e->type == GeomType::Arc) {
        double cx, cy, sx, sy, ex, ey;
        if (!mySketch->pointAt(id, 2, cx, cy)) continue;
        if (!mySketch->pointAt(id, 0, sx, sy)) continue;
        if (!mySketch->pointAt(id, 1, ex, ey)) continue;
        const double r = std::hypot(sx - cx, sy - cy);
        copy = mySketch->addArc(cx + ox, cy + oy, r,
                                std::atan2(sy - cy, sx - cx),
                                std::atan2(ey - cy, ex - cx));
        if (copy) mySketch->constrain(ConstraintType::Equal, {id, copy});
      } else {
        continue;
      }
      if (copy) {
        // (Looked up afresh: `e` died with the add above.)
        if (const Entity* src = mySketch->entity(id); src && src->construction) mySketch->setConstruction(copy, true);
        ++made;
      }
    }
  }
  if (!made) { emit message("Nothing to pattern"); return 0; }
  myDiag = mySketch->solve();
  resolveState();
  emit message(QString("%1 copies").arg(made));
  emit changed();
  return made;
}

int SketchSession::patternSelectionCircular(int count, double cx, double cy,
                                            double spanRad) {
  if (!myActive || mySelection.empty() || count < 2) return 0;
  markUndo();
  int made = 0;
  const std::vector<EntityId> src = selectionToEdit();
  // A full turn divides by count; anything less divides by count-1, so both
  // ends of the span carry a copy. Getting that wrong leaves a visible gap at
  // one end of a 180-degree pattern.
  const bool full = std::fabs(std::fabs(spanRad) - 2 * M_PI) < 1e-6;
  const double step = spanRad / (full ? count : std::max(1, count - 1));

  auto rot = [&](double x, double y, double a, double& rx, double& ry) {
    const double dx = x - cx, dy = y - cy;
    rx = cx + dx * std::cos(a) - dy * std::sin(a);
    ry = cy + dx * std::sin(a) + dy * std::cos(a);
  };

  for (int c = 1; c < count; ++c) {
    const double a = step * c;
    for (EntityId id : src) {
      const Entity* e = mySketch->entity(id);
      if (!e) continue;
      EntityId copy = 0;
      if (e->type == GeomType::Line) {
        double x1, y1, x2, y2, r1x, r1y, r2x, r2y;
        if (!mySketch->lineOf(id, x1, y1, x2, y2)) continue;
        rot(x1, y1, a, r1x, r1y);
        rot(x2, y2, a, r2x, r2y);
        copy = mySketch->addLine(r1x, r1y, r2x, r2y);
        if (copy) mySketch->constrain(ConstraintType::Equal, {id, copy});
      } else if (e->type == GeomType::Circle) {
        double ox, oy, r, rx, ry;
        if (!mySketch->circleOf(id, ox, oy, r)) continue;
        rot(ox, oy, a, rx, ry);
        copy = mySketch->addCircle(rx, ry, r);
        if (copy) mySketch->constrain(ConstraintType::Equal, {id, copy});
      } else {
        continue;
      }
      if (copy) {
        // (Looked up afresh: `e` died with the add above.)
        if (const Entity* src = mySketch->entity(id); src && src->construction) mySketch->setConstruction(copy, true);
        ++made;
      }
    }
  }
  if (!made) { emit message("Nothing to pattern"); return 0; }
  myDiag = mySketch->solve();
  resolveState();
  emit message(QString("%1 copies").arg(made));
  emit changed();
  return made;
}

int SketchSession::bringSeen(const TopoDS_Shape& shape, bool onlyInPlane) {
  // The model as it is seen looking straight at this plane (SketchProject):
  // a circle seen edge-on comes in as the line it looks like, not as a circle
  // laid flat, and a round face brings its outline.
  const fc::Body& body = myDoc.body();
  const gp_Ax3 plane(myPlane.origin, myPlane.normal, myPlane.xdir);
  int made = 0;
  for (const fc::SeenCurve& c : fc::seenFrom(shape, plane)) {
    if (onlyInPlane && !c.inPlane) continue;
    using K = fc::SeenCurve::Kind;
    EntityId id = 0;
    switch (c.kind) {
      case K::Line:    id = mySketch->addLine(c.x1, c.y1, c.x2, c.y2); break;
      case K::Circle:  id = mySketch->addCircle(c.x1, c.y1, c.r); break;
      case K::Arc:     id = mySketch->addArc(c.x1, c.y1, c.r, c.a0, c.a1); break;
      case K::Ellipse: id = mySketch->addEllipse(c.x1, c.y1, c.x2, c.y2, c.r); break;
      case K::Spline:  id = mySketch->addSpline(interpolatePoles(c.points)); break;
    }
    if (!id) continue;
    // CONSTRUCTION, so a projected edge does not accidentally become part of
    // the profile being extruded. Fusion draws these differently for the same
    // reason: they are references, not the thing being made.
    mySketch->setConstruction(id, true);
    // Linked: it follows the model when the model changes -- by the edge it
    // is, or by the face it is the outline of and which outline. (An ellipse
    // and a curve drawn through points are put where they are and stay.)
    fc::ElementKey key;
    if (c.kind == K::Line || c.kind == K::Circle || c.kind == K::Arc) {
      if (!c.edge.IsNull() && body.keyOf(c.edge, key)) mySketch->setProjected(id, fc::encodeKeys({key}));
      else if (!c.face.IsNull() && body.keyOf(c.face, key))
        mySketch->setProjected(id, fc::encodeKeys({key}) + ";o" + c.outline);
    }
    ++made;
  }
  return made;
}

int SketchSession::projectBodyEdges() {
  if (!myActive || !mySketch) return 0;
  const fc::Body& body = myDoc.body();
  if (body.isNull()) { emit message("No body"); return 0; }
  markUndo();
  // Every model edge that LIES IN the sketch plane. Referencing the boundary
  // of the face you are sketching on is the most common reason to project, and
  // it is what makes a sketch follow the model instead of floating beside it.
  const int made = bringSeen(body.shape(), true);
  if (!made) { emit message("No edges in plane"); return 0; }
  myDiag = mySketch->solve();
  resolveState();
  emit message(QString("%1 projected").arg(made));
  emit changed();
  return made;
}

bool SketchSession::startMoveTriad(bool copy) {
  if (!myActive || !mySketch || mySelection.empty()) { emit message("Select geometry first"); return false; }
  // At the middle of what is selected.
  double u0 = 1e300, v0 = 1e300, u1 = -1e300, v1 = -1e300;
  for (EntityId id : mySelection) {
    const Entity* e = mySketch->entity(id);
    if (!e) continue;
    auto pts = fc::polylineOf(*mySketch, id);
    double px, py;
    if (pts.empty() && mySketch->pointAt(id, 0, px, py)) pts.emplace_back(px, py);
    for (const auto& q : pts) {
      u0 = std::min(u0, q.first); v0 = std::min(v0, q.second);
      u1 = std::max(u1, q.first); v1 = std::max(v1, q.second);
    }
  }
  if (u0 > u1) return false;
  myTriad = true;
  myTriadCopy = copy;
  myTriadCopied = false;
  myTriadU = 0.5 * (u0 + u1);
  myTriadV = 0.5 * (v0 + v1);
  myTriadPart = 0;
  emit message(copy ? "Drag to place the copy"
                    : "Drag to move");
  emit changed();
  return true;
}

void SketchSession::endMoveTriad() {
  if (!myTriad) return;
  myTriad = false;
  myTriadPart = 0;
  myDiag = mySketch->solve();
  emit changed();
}

int SketchSession::triadPartAt(const QPointF& screen) const {
  if (!myTriad) return 0;
  const QPointF o = myVp.toScreen(myPlane.to3d(myTriadU, myTriadV));
  const QPointF xs = myVp.toScreen(myPlane.to3d(myTriadU + 1, myTriadV)) - o;
  const QPointF ys = myVp.toScreen(myPlane.to3d(myTriadU, myTriadV + 1)) - o;
  auto unit = [](QPointF d) { const double l = std::hypot(d.x(), d.y()); return l > 1e-9 ? d / l : QPointF(1, 0); };
  const QPointF xt = o + unit(xs) * kTriadArrowPx, yt = o + unit(ys) * kTriadArrowPx;
  auto near = [&](const QPointF& a, const QPointF& b) {
    const QPointF d = b - a;
    const double l2 = QPointF::dotProduct(d, d);
    const double t = l2 > 1e-9 ? std::clamp(QPointF::dotProduct(screen - a, d) / l2, 0.0, 1.0) : 0.0;
    const QPointF q = a + d * t;
    return std::hypot(screen.x() - q.x(), screen.y() - q.y());
  };
  const double r = std::hypot(screen.x() - o.x(), screen.y() - o.y());
  if (r < 9) return 3;
  if (near(o + unit(xs) * 12, xt) < 7) return 1;
  if (near(o + unit(ys) * 12, yt) < 7) return 2;
  if (std::fabs(r - kTriadRingPx) < 6) return 4;
  return 0;
}

int SketchSession::toggleCurvatureComb() {
  if (!myActive || !mySketch) return 0;
  int n = 0;
  for (EntityId id : mySelection) {
    const Entity* e = mySketch->entity(id);
    if (!e || e->type == GeomType::Point || e->type == GeomType::Text) continue;
    auto it = std::find(myCombs.begin(), myCombs.end(), id);
    if (it == myCombs.end()) myCombs.push_back(id);
    else myCombs.erase(it);
    ++n;
  }
  if (!n) emit message("Select curves first");
  emit changed();
  return n;
}

int SketchSession::breakProjectionLinks() {
  if (!myActive || !mySketch) return 0;
  std::vector<EntityId> linked;
  for (EntityId id : mySelection)
    if (const Entity* e = mySketch->entity(id); e && !e->projected.empty() && !isOrigin(id)) linked.push_back(id);
  if (linked.empty()) { emit message("Select projected curves first"); return 0; }
  markUndo();
  for (EntityId id : linked) mySketch->setProjected(id, std::string());
  myDiag = mySketch->solve();
  emit message(QString("%1 unlinked").arg(linked.size()));
  emit changed();
  return int(linked.size());
}

// --- text --------------------------------------------------------------------

fc::sketch::EntityId SketchSession::placeText(double u, double v, const TextSpec& spec, EntityId path) {
  if (!myActive || !mySketch || spec.text.trimmed().isEmpty()) return 0;
  markUndo();
  const EntityId id = mySketch->addText(u, v, spec.text.toStdString(), spec.font.toStdString(),
                                        std::max(0.01, spec.height), spec.angleDeg * M_PI / 180,
                                        spec.bold, spec.italic);
  if (myConstruction) mySketch->setConstruction(id, true);
  const Entity* pe = path ? mySketch->entity(path) : nullptr;
  if (pe && pe->type != GeomType::Point && pe->type != GeomType::Text) {
    // The anchor rides on the path: drag it and the text slides along.
    mySketch->setTextLayout(id, spec.align, path, spec.flip);
    mySketch->constrain(ConstraintType::PointOnObject, {id, path}, {0, 0});
  } else {
    mySketch->setTextLayout(id, spec.align, 0);
  }
  mySelection = {id};
  myDiag = mySketch->solve();
  emit message("Text placed");
  emit changed();
  return id;
}

fc::sketch::EntityId SketchSession::placeTextInBox(double u0, double v0, double u1, double v1, const TextSpec& spec,
                                                   bool ctrl) {
  if (!myActive || !mySketch || spec.text.trimmed().isEmpty()) return 0;
  const double ax = std::min(u0, u1), ay = std::min(v0, v1), bx = std::max(u0, u1), by = std::max(v0, v1);
  if (bx - ax < 1e-9 || by - ay < 1e-9) return 0;
  // What each of the two given corners was dropped on, if it was dropped on
  // a point: looked for now, before the box is there to be found instead.
  struct Under { EntityId id = 0; int part = 0; bool there = false; };
  auto under = [&](double u, double v) {
    Under at;
    double x = 0, y = 0;
    at.there = !ctrl && pointAtCursor(u, v, at.id, at.part) && mySketch->pointAt(at.id, at.part, x, y) &&
               std::hypot(x - u, y - v) < 1e-6;
    return at;
  };
  const Under first = under(u0, v0), second = under(u1, v1);
  markUndo();
  auto* sk = mySketch;
  // The frame: a rectangle of guide lines, whatever the line type is set to.
  // It is there to place the text by, not to be part of a profile. Round from
  // the bottom edge, which is the one the letters stand on.
  const EntityId b = sk->addLine(ax, ay, bx, ay), r = sk->addLine(bx, ay, bx, by),
                 t = sk->addLine(bx, by, ax, by), l = sk->addLine(ax, by, ax, ay);
  for (EntityId line : {b, r, t, l}) sk->setConstruction(line, true);
  closeLoop(*sk, {b, r, t, l});
  sk->constrain(ConstraintType::Horizontal, {b});
  sk->constrain(ConstraintType::Horizontal, {t});
  sk->constrain(ConstraintType::Vertical,   {l});
  sk->constrain(ConstraintType::Vertical,   {r});
  const EntityId id = sk->addText(ax, ay, spec.text.toStdString(), spec.font.toStdString(),
                                  std::max(0.01, spec.height), 0, spec.bold, spec.italic);
  if (myConstruction) sk->setConstruction(id, true);
  sk->setTextLayout(id, spec.align, 0);
  sk->setTextBox(id, {b, r, t, l}, spec.valign);
  // Its anchor rides on a corner of the frame, so nothing of the text is
  // left loose: the box fixed, the sketch is fully constrained.
  sk->constrain(ConstraintType::Coincident, {id, b}, {0, 0});
  // A corner dropped on a point is tied to it. The two corners given are
  // opposite ones, and between them they fix the whole box: drawn from one
  // corner of a plate to the other, the box IS the plate, and its text is in
  // the middle of the plate for good.
  auto tie = [&](double u, double v, const Under& on) {
    if (!on.there) return;
    // Which corner of the box that is: an end of the bottom or the top edge.
    const bool left = std::fabs(u - ax) < std::fabs(u - bx), low = std::fabs(v - ay) < std::fabs(v - by);
    const EntityId edge = low ? b : t;
    const int part = low ? (left ? 0 : 1) : (left ? 1 : 0);
    sk->constrain(ConstraintType::Coincident, {edge, on.id}, {part, on.part});
  };
  tie(u0, v0, first);
  tie(u1, v1, second);
  if (!ctrl) {
    // And one put down on the origin is attached to it, as anything is --
    // unless it has just been tied to a point that is there already, which
    // holds it; pinned as well it would be held twice.
    const bool held = (first.there && std::hypot(u0, v0) < 1e-9) || (second.there && std::hypot(u1, v1) < 1e-9);
    if (!held) attachToOrigin({b, t});
  }
  mySelection = {id};
  myPointSel.clear();
  myDiag = mySketch->solve();
  resolveState();
  emit message("Text placed");
  emit changed();
  return id;
}

void SketchSession::takeBackText() {
  if (!myActive) return;
  undo();
  myRedo.clear();
}

std::vector<fc::sketch::EntityId> SketchSession::withTextBoxes(const std::vector<EntityId>& ids) const {
  std::vector<EntityId> out = ids;
  if (!mySketch) return out;
  // This is what is about to be moved, and the origin is not moved.
  out.erase(std::remove(out.begin(), out.end(), originPoint()), out.end());
  for (EntityId id : ids)
    if (const Entity* e = mySketch->entity(id); e && e->type == GeomType::Text)
      for (EntityId line : e->textBox)
        if (std::find(out.begin(), out.end(), line) == out.end()) out.push_back(line);
  return out;
}

bool SketchSession::editText(EntityId id, const TextSpec& spec) {
  if (!myActive || !mySketch || spec.text.trimmed().isEmpty()) return false;
  const Entity* e = mySketch->entity(id);
  if (!e || e->type != GeomType::Text) return false;
  markUndo();
  const fc::sketch::EntityId path = e->textPath;
  const std::vector<EntityId> box = e->textBox;
  mySketch->setTextProps(id, spec.text.toStdString(), spec.font.toStdString(),
                         std::max(0.01, spec.height), spec.angleDeg * M_PI / 180, spec.bold, spec.italic);
  mySketch->setTextLayout(id, spec.align, path, spec.flip);
  if (!box.empty()) mySketch->setTextBox(id, box, spec.valign);
  myDiag = mySketch->solve();
  emit changed();
  return true;
}

TextSpec SketchSession::textSpecOf(EntityId id) const {
  TextSpec t;
  const Entity* e = mySketch ? mySketch->entity(id) : nullptr;
  if (!e || e->type != GeomType::Text) return t;
  t.text = QString::fromStdString(e->text);
  t.font = QString::fromStdString(e->font);
  t.height = e->textHeight;
  t.angleDeg = e->textAngle * 180 / M_PI;
  t.bold = e->bold; t.italic = e->italic;
  t.align = e->textAlign;
  t.flip = e->textFlip;
  t.boxed = !e->textBox.empty();
  t.valign = e->textVAlign;
  return t;
}

int SketchSession::explodeSelectedText() {
  if (!myActive || !mySketch) return 0;
  std::vector<EntityId> texts;
  for (EntityId id : mySelection)
    if (const Entity* e = mySketch->entity(id); e && e->type == GeomType::Text) texts.push_back(id);
  if (texts.empty()) return 0;
  markUndo();
  std::vector<EntityId> made;
  for (EntityId t : texts) {
    const bool constr = mySketch->entity(t)->construction;
    // The box it stood in goes with it: it was there for the text.
    const std::vector<EntityId> box = mySketch->entity(t)->textBox;
    const auto loops = fc::textOutlines(*mySketch, t);
    for (EntityId line : box) mySketch->removeEntity(line);
    for (const auto& loop : loops) {
      // Consecutive lines share their end points, so the loop stays a loop
      // once it is free to be edited.
      EntityId first = 0, prev = 0;
      for (std::size_t i = 0; i + 1 < loop.size(); ++i) {
        const auto& a = loop[i];
        const auto& b = loop[i + 1];
        if (std::hypot(b.first - a.first, b.second - a.second) < 1e-9) continue;
        const EntityId l = mySketch->addLine(a.first, a.second, b.first, b.second);
        if (constr) mySketch->setConstruction(l, true);
        if (prev) mySketch->constrain(ConstraintType::Coincident, {prev, l}, {1, 0});
        if (!first) first = l;
        prev = l;
        made.push_back(l);
      }
      if (first && prev && first != prev)
        mySketch->constrain(ConstraintType::Coincident, {prev, first}, {1, 0});
    }
    mySketch->removeEntity(t);
  }
  mySelection = made;
  myDiag = mySketch->solve();
  emit message(QString("%1 lines").arg(made.size()));
  emit changed();
  return int(texts.size());
}

fc::DrawingImport SketchSession::insertDrawing(const std::function<fc::DrawingImport(fc::sketch::Sketch&)>& read) {
  fc::DrawingImport rep;
  if (!myActive || !mySketch) { rep.error = "no sketch is open"; return rep; }
  markUndo();
  rep = read(*mySketch);
  if (!rep.ok) { undo(); myRedo.clear(); return rep; }
  myDiag = mySketch->solve();
  emit message(QString("%1 curves · %2 joined").arg(rep.entities).arg(rep.joined));
  emit changed();
  return rep;
}

// --- selection-wide edits ---------------------------------------------------

int SketchSession::setSplineForm(int degree, int closed) {
  if (!myActive || !mySketch) return 0;
  std::vector<EntityId> splines;
  for (EntityId id : mySelection)
    if (const Entity* e = mySketch->entity(id); e && e->type == GeomType::BSpline) splines.push_back(id);
  if (splines.empty()) { emit message("Select a spline first"); return 0; }
  markUndo();
  int n = 0;
  for (EntityId id : splines) {
    const Entity* e = mySketch->entity(id);
    const int deg = degree < 0 ? e->splineDeg : degree;
    const bool per = closed < 0 ? e->periodic : closed == 2 ? !e->periodic : closed == 1;
    if (mySketch->setSplineForm(id, deg, per)) ++n;
  }
  myDiag = mySketch->solve();
  emit changed();
  return n;
}

int SketchSession::transformSelection(double dx, double dy, double angleRad, double scale, bool copy) {
  if (!myActive || !mySketch || mySelection.empty()) { emit message("Select geometry first"); return 0; }
  if (scale <= 0) return 0;
  std::vector<EntityId> ids = selectionToEdit();
  if (ids.empty()) { emit message("Origin cannot move"); return 0; }
  markUndo();
  if (copy) {
    // Copy first, then move the copies: the originals stay put.
    std::vector<EntityId> copies;
    for (EntityId id : ids) {
      const Entity* e = mySketch->entity(id);
      if (!e) continue;
      const bool guide = e->construction;       // `e` dies with the first add below
      EntityId c = 0;
      switch (e->type) {
        case GeomType::Point: { double x, y; mySketch->pointAt(id, 0, x, y); c = mySketch->addPoint(x, y); break; }
        case GeomType::Line: { double a, b, c2, d; mySketch->lineOf(id, a, b, c2, d); c = mySketch->addLine(a, b, c2, d); break; }
        case GeomType::Circle: { double cx, cy, r; mySketch->circleOf(id, cx, cy, r); c = mySketch->addCircle(cx, cy, r); break; }
        case GeomType::Arc: {
          double cx, cy, sx, sy, ex, ey;
          mySketch->pointAt(id, 2, cx, cy); mySketch->pointAt(id, 0, sx, sy); mySketch->pointAt(id, 1, ex, ey);
          c = mySketch->addArc(cx, cy, std::hypot(sx - cx, sy - cy), std::atan2(sy - cy, sx - cx), std::atan2(ey - cy, ex - cx));
          break;
        }
        case GeomType::BSpline: {
          std::vector<std::pair<double,double>> pts;
          mySketch->splineDefPoints(id, pts);
          const int deg = e->splineDeg;            // `e` dies with the next add
          const bool closed = e->periodic, fit = e->fit;
          const auto tangents = e->fitTangents;
          c = fit ? mySketch->addFitSpline(pts) : mySketch->addSpline(pts);
          if (fit) for (std::size_t i = 0; i < tangents.size(); ++i) mySketch->setFitTangent(c, int(i), tangents[i].first, tangents[i].second);
          else mySketch->setSplineForm(c, deg, closed);
          break;
        }
        case GeomType::Text: {
          // The copy stands where the original's letters stand. One in a box
          // is copied out of it (the lines of the box are copied, or not, as
          // the lines they are), so it is written from where its letters
          // start; the others keep their side of the anchor.
          double x, y, turned = e->textAngle;
          mySketch->pointAt(id, 0, x, y);
          const bool boxed = !e->textBox.empty() && fc::textPlace(*mySketch, id, x, y, turned);
          const int side = boxed ? 0 : e->textAlign;
          c = mySketch->addText(x, y, e->text, e->font, e->textHeight, turned, e->bold, e->italic);
          mySketch->setTextLayout(c, side, 0);
          break;
        }
        default: break;
      }
      if (c) { if (guide) mySketch->setConstruction(c, true); copies.push_back(c); }
    }
    ids = copies;
  }
  if (ids.empty()) return 0;
  // About the middle of what moves.
  double x0 = 1e300, y0 = 1e300, x1 = -1e300, y1 = -1e300;
  for (EntityId id : ids)
    if (const Entity* e = mySketch->entity(id))
      for (const QPointF& q : sampleEntity(*mySketch, *e)) {
        if (std::isnan(q.x())) continue;
        x0 = std::min(x0, q.x()); y0 = std::min(y0, q.y()); x1 = std::max(x1, q.x()); y1 = std::max(y1, q.y());
      }
  if (x0 > x1) { double x, y; mySketch->pointAt(ids.front(), 0, x, y); x0 = x1 = x; y0 = y1 = y; }
  // A text in a box moves with its box (a copy is out of its box already).
  mySketch->transformEntities(copy ? ids : withTextBoxes(ids), (x0 + x1) / 2, (y0 + y1) / 2, angleRad, scale, dx, dy);
  myDiag = mySketch->solve();
  mySelection = ids;
  emit message(QString("%1 %2 entit%3").arg(copy ? "Copied" : "Moved").arg(ids.size()).arg(ids.size() == 1 ? "y" : "ies"));
  emit changed();
  return int(ids.size());
}

void SketchSession::selectAll() {
  if (!myActive || !mySketch) return;
  mySelection.clear(); myPointSel.clear();
  const EntityId origin = originPoint();
  for (const auto& e : mySketch->entities()) if (e.id != origin) mySelection.push_back(e.id);
  emit changed();
}

void SketchSession::invertSelection() {
  if (!myActive || !mySketch) return;
  std::vector<EntityId> out;
  const EntityId origin = originPoint();
  for (const auto& e : mySketch->entities())
    if (e.id != origin && std::find(mySelection.begin(), mySelection.end(), e.id) == mySelection.end()) out.push_back(e.id);
  mySelection = out;
  emit changed();
}

bool SketchSession::toggleCenterlineOnSelection() {
  if (!myActive || !mySketch || mySelection.empty()) return false;
  markUndo();
  bool any = false;
  for (EntityId id : mySelection) {
    const Entity* e = mySketch->entity(id);
    if (!e || e->type != GeomType::Line) continue;
    const_cast<Entity*>(e)->centerline = !e->centerline;
    any = true;
  }
  emit changed();
  return any;
}

int SketchSession::autoConstrain() {
  if (!myActive || !mySketch) return 0;
  markUndo();
  int made = 0;
  std::vector<EntityId> all;
  for (const auto& e : mySketch->entities()) all.push_back(e.id);
  made += fc::joinEnds(*mySketch, all, std::max(snapTol() * 0.5, 1e-6));
  // Lines within a degree of level or plumb become so -- unless something
  // already decides their direction.
  for (const auto& e : mySketch->entities()) {
    if (e.type != GeomType::Line) continue;
    bool held = false;
    for (const auto& c : mySketch->constraints())
      if ((c.type == ConstraintType::Horizontal || c.type == ConstraintType::Vertical || c.type == ConstraintType::Parallel ||
           c.type == ConstraintType::Perpendicular || c.type == ConstraintType::Angle) &&
          std::find(c.operands.begin(), c.operands.end(), e.id) != c.operands.end()) held = true;
    if (held) continue;
    double a, b, c2, d;
    mySketch->lineOf(e.id, a, b, c2, d);
    const double ang = std::fabs(std::atan2(d - b, c2 - a)) * 180 / M_PI;
    if (ang < 1 || ang > 179) { mySketch->constrain(ConstraintType::Horizontal, {e.id}); ++made; }
    else if (std::fabs(ang - 90) < 1) { mySketch->constrain(ConstraintType::Vertical, {e.id}); ++made; }
  }
  myDiag = mySketch->solve();
  emit message(QString("%1 constraint%2 added").arg(made).arg(made == 1 ? "" : "s"));
  emit changed();
  return made;
}

int SketchSession::includeBodyEdges() {
  if (!myActive || !mySketch) return 0;
  if (myDoc.body().isNull()) { emit message("No body"); return 0; }
  markUndo();
  const int n = bringSeen(myDoc.body().shape(), false);
  myDiag = mySketch->solve();
  emit message(n ? QString("%1 curve%2").arg(n).arg(n == 1 ? "" : "s")
                 : QString("Nothing seen"));
  emit changed();
  return n;
}

int SketchSession::intersectBody() {
  if (!myActive || !mySketch) return 0;
  if (myDoc.body().isNull()) { emit message("No body"); return 0; }
  markUndo();
  int n = 0;
  try {
    BRepAlgoAPI_Section sec(myDoc.body().shape(), gp_Pln(myPlane.origin, myPlane.normal), Standard_False);
    sec.Build();
    // The cut is a set of curves lying in the plane: seen from it, they are
    // themselves.
    if (sec.IsDone()) n = bringSeen(sec.Shape(), false);
  } catch (const Standard_Failure&) {}
  myDiag = mySketch->solve();
  emit message(n ? QString("%1 curves").arg(n) : QString("No section"));
  emit changed();
  return n;
}

bool SketchSession::redefinePlane(const SketchPlane& p, const fc::ElementKey& face, bool onFace) {
  if (!myActive || !myFeature) return false;
  bool ok = false;
  if (onFace) ok = myDoc.setSketchPlaneOnFace(myFeature, face);
  else ok = myDoc.setSketchPlane(myFeature, p.origin, p.normal, p.xdir);
  if (!ok) return false;
  myPlane = p;
  {
    const gp_Pln pl = myDoc.sketchPlane(myFeature);
    myPlane.origin = pl.Location();
    myPlane.normal = pl.Axis().Direction();
    myPlane.xdir   = pl.Position().XDirection();
  }
  myVp.orientTo(myPlane);
  emit message("Sketch moved");
  emit changed();
  return true;
}

// ------------------------------------------------- tools that have a window

void SketchSession::beginScratch() {
  if (!myActive || !mySketch) return;
  myScratchBase.clear();
  myScratchBase.push_back(mySketch->captureState());
  myScratchUndo = myUndo.size();
  myFilletCorners.clear();
  myFilletUndone.clear();
  myFilletLead = 0;
  myFilletLeadWas = 0;
  myScratchArcs = 0;
  for (const Entity& e : mySketch->entities()) myScratchArcs += e.type == GeomType::Arc;
}

void SketchSession::resetScratch() {
  if (myScratchBase.empty() || !mySketch) return;
  mySketch->restoreState(myScratchBase.front());
  myFilletLead = 0;
  // What the tool did while its window was open is not a string of undo steps.
  if (myUndo.size() > myScratchUndo) myUndo.erase(myUndo.begin() + std::ptrdiff_t(myScratchUndo), myUndo.end());
  myDiag = mySketch->solve();
}

void SketchSession::endScratch(bool keep) {
  if (myScratchBase.empty()) return;
  if (keep) {
    // One step: undo goes back to how the sketch was when the window opened.
    if (myUndo.size() > myScratchUndo) myUndo.erase(myUndo.begin() + std::ptrdiff_t(myScratchUndo), myUndo.end());
    myUndo.push_back(myScratchBase.front());
    myRedo.clear();
  } else {
    resetScratch();
  }
  myScratchBase.clear();
  myFilletCorners.clear();
  myFilletUndone.clear();
  myFilletLead = 0;
  myFilletLeadWas = 0;
  myFilletR = 0;
  myOffsetPanel = false;
  myBringPanel = false;
  myBringFresh.clear();
  myPts.clear();
  myHasStart = false;
  resolveState();
}

void SketchSession::refillet(double r) {
  if (!scratching()) { myFilletR = r; return; }
  const auto corners = myFilletCorners;
  resetScratch();
  myFilletR = r;
  myRefilleting = true;
  for (const auto& c : corners) {
    myPts = {{c[0], c[1]}, {c[2], c[3]}};
    commitTool(false);
  }
  myRefilleting = false;
  myPts.clear();
  myHasStart = false;
  myDiag = mySketch->solve();
  resolveState();
}

int SketchSession::offsetPreview(double d) {
  if (!scratching() || !mySketch) return 0;
  resetScratch();
  // A curve of the last preview may have been clicked: it is gone now.
  mySelection.erase(std::remove_if(mySelection.begin(), mySelection.end(),
                                   [&](EntityId id) { return !mySketch->entity(id); }), mySelection.end());
  const std::vector<EntityId> picked = mySelection;
  if (picked.empty() || std::fabs(d) < 1e-9) { resolveState(); return 0; }
  myOffsetByValue = true;
  myOffsetD = d;
  myPts = {{0.0, 0.0}};
  const std::size_t before = mySketch->entities().size();
  commitTool(false);
  myOffsetByValue = false;
  myPts.clear();
  myHasStart = false;
  mySelection = picked;                  // still what the offset is OF
  myPointSel.clear();
  resolveState();
  return int(mySketch->entities().size() - before);
}

int SketchSession::bringIn(int what, bool construction) {
  if (!scratching() || !mySketch) return 0;
  resetScratch();
  EntityId last = 0;
  for (const Entity& e : mySketch->entities()) last = std::max(last, e.id);
  // 0: the body as it is seen from here. 1: only what lies in the plane. 2: where it is cut by the plane.
  const int n = what == 0 ? includeBodyEdges() : what == 1 ? projectBodyEdges() : intersectBody();
  myBringFresh.clear();
  for (const Entity& e : mySketch->entities()) if (e.id > last) myBringFresh.push_back(e.id);
  for (EntityId id : myBringFresh) {
    if (!construction) mySketch->setConstruction(id, false);
    // Geometry from the model is marked as such: it is drawn purple and
    // stays where the model put it. One that is not linked to an edge (a
    // flattened or a crossing curve) carries a mark that names no edge.
    if (const Entity* e = mySketch->entity(id); e && e->projected.empty()) mySketch->setProjected(id, "ext");
  }
  mySelection.clear(); myPointSel.clear();
  myDiag = mySketch->solve();
  resolveState();
  return n;
}

void SketchSession::setBringConstruction(bool construction) {
  if (!scratching() || !mySketch) return;
  for (EntityId id : myBringFresh)
    if (mySketch->entity(id)) mySketch->setConstruction(id, construction);
  myDiag = mySketch->solve();
  resolveState();
  emit changed();
}

int SketchSession::bringChosen() const {
  int n = 0;
  for (EntityId id : myBringFresh) n += isSelected(id);
  return n;
}

void SketchSession::keepChosenOnly() {
  if (!mySketch || bringChosen() == 0) { mySelection.clear(); myPointSel.clear(); return; }
  for (EntityId id : myBringFresh) if (!isSelected(id)) mySketch->removeEntity(id);
  mySelection.clear(); myPointSel.clear();
  myDiag = mySketch->solve();
  resolveState();
}
