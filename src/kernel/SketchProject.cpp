#include "SketchProject.hpp"

#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepTopAdaptor_FClass2d.hxx>
#include <BRep_Tool.hxx>
#include <ElSLib.hxx>
#include <Precision.hxx>
#include <Standard_Failure.hxx>
#include <TopExp.hxx>
#include <TopTools_IndexedDataMapOfShapeListOfShape.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopTools_ListOfShape.hxx>   // the list and its iterator (OCCT 8 dropped the iterator's own header)
#include <TopoDS.hxx>
#include <gp_Circ.hxx>
#include <gp_Pnt2d.hxx>
#include <gp_Sphere.hxx>
#include <gp_Torus.hxx>

#include <algorithm>
#include <cmath>
#include <functional>

namespace fc {
namespace {

const double kTol = 1e-6;            // lengths: what counts as the same place
const double kTwoPi = 2 * M_PI;

// The sketch plane as a place to measure in.
struct Frame {
  gp_Pnt o;
  gp_Vec x, y, n;
  explicit Frame(const gp_Ax3& ax)
      : o(ax.Location()), x(ax.XDirection()), y(ax.YDirection()), n(ax.Direction()) {}
  void to2(const gp_Pnt& p, double& u, double& v) const {
    const gp_Vec d(o, p);
    u = d.Dot(x);
    v = d.Dot(y);
  }
  double off(const gp_Pnt& p) const { return gp_Vec(o, p).Dot(n); }
};

// Is there a whole number of turns that brings `angle` into [from, to]?
bool reaches(double angle, double from, double to) {
  const double k = std::ceil((from - angle) / kTwoPi - 1e-12);
  return angle + k * kTwoPi <= to + 1e-12;
}

double turned(double a) {            // into [0, 2 pi)
  a = std::fmod(a, kTwoPi);
  return a < 0 ? a + kTwoPi : a;
}

// The stretches of [a, b] over which `in` holds: found on a grid of cells,
// each end then closed in on by halving. With `around`, [a, b] is a closed
// round -- b is a again -- and a stretch that runs through the join comes
// back as one, its end past b.
std::vector<std::pair<double, double>> stretches(double a, double b, int cells, bool around,
                                                 const std::function<bool(double)>& in) {
  std::vector<std::pair<double, double>> out;
  const double h = (b - a) / cells;
  std::vector<char> on(static_cast<std::size_t>(cells), 0);
  int count = 0;
  for (int k = 0; k < cells; ++k) count += (on[std::size_t(k)] = in(a + h * (k + 0.5)) ? 1 : 0);
  if (count == 0) return out;
  if (count == cells && around) { out.emplace_back(a, b); return out; }
  auto border = [&](double inside, double outside) {
    for (int i = 0; i < 50; ++i) {
      const double m = 0.5 * (inside + outside);
      (in(m) ? inside : outside) = m;
    }
    return inside;
  };
  // Round a loop the walk starts on a cell that is off, so that no stretch is
  // cut in two by where the counting happens to begin.
  int start = 0;
  if (around) while (on[std::size_t(start)]) ++start;
  auto at = [&](int i) { return on[std::size_t((start + i) % cells)] != 0; };
  for (int i = 0; i < cells;) {
    if (!at(i)) { ++i; continue; }
    int j = i;
    while (j + 1 < cells && at(j + 1)) ++j;
    const int first = start + i, last = start + j;
    double lo, hi;
    if (!around && first == 0) lo = in(a) ? a : border(a + h * 0.5, a);
    else lo = border(a + h * (first + 0.5), a + h * (first - 0.5));
    if (!around && last == cells - 1) hi = in(b) ? b : border(b - h * 0.5, b);
    else hi = border(a + h * (last + 0.5), a + h * (last + 1.5));
    out.emplace_back(lo, hi);
    i = j + 1;
  }
  return out;
}

SeenCurve lineOf(double x1, double y1, double x2, double y2) {
  SeenCurve c;
  c.kind = SeenCurve::Kind::Line;
  c.x1 = x1; c.y1 = y1; c.x2 = x2; c.y2 = y2;
  return c;
}

double length(const SeenCurve& l) { return std::hypot(l.x2 - l.x1, l.y2 - l.y1); }

// --- one thing said twice ---------------------------------------------------

double toSegment(double px, double py, const SeenCurve& l) {
  const double dx = l.x2 - l.x1, dy = l.y2 - l.y1, len2 = dx * dx + dy * dy;
  const double t = len2 > 0 ? std::clamp(((px - l.x1) * dx + (py - l.y1) * dy) / len2, 0.0, 1.0) : 0.0;
  return std::hypot(px - (l.x1 + t * dx), py - (l.y1 + t * dy));
}

double sweepOf(const SeenCurve& arc) {
  const double s = turned(arc.a1 - arc.a0);
  return s < 1e-12 ? kTwoPi : s;
}

// Does `a` already say everything `b` does?
bool covers(const SeenCurve& a, const SeenCurve& b) {
  using K = SeenCurve::Kind;
  if (a.kind == K::Line && b.kind == K::Line)
    return toSegment(b.x1, b.y1, a) < kTol && toSegment(b.x2, b.y2, a) < kTol;
  const bool roundA = a.kind == K::Circle || a.kind == K::Arc, roundB = b.kind == K::Circle || b.kind == K::Arc;
  if (roundA && roundB) {
    if (std::hypot(a.x1 - b.x1, a.y1 - b.y1) > kTol || std::fabs(a.r - b.r) > kTol) return false;
    if (a.kind == K::Circle) return true;
    if (b.kind == K::Circle) return false;
    const double slack = kTol / std::max(a.r, kTol);
    const double from = turned(b.a0 - a.a0);
    const double lead = from > kTwoPi - slack ? 0.0 : from;       // b starting a hair before a's start
    return lead + sweepOf(b) <= sweepOf(a) + slack;
  }
  if (a.kind == K::Ellipse && b.kind == K::Ellipse) {
    if (std::hypot(a.x1 - b.x1, a.y1 - b.y1) > kTol || std::fabs(a.r - b.r) > kTol) return false;
    const double fx = 2 * a.x1 - a.x2, fy = 2 * a.y1 - a.y2;     // a's other focus
    return std::hypot(a.x2 - b.x2, a.y2 - b.y2) < kTol || std::hypot(fx - b.x2, fy - b.y2) < kTol;
  }
  if (a.kind == K::Spline && b.kind == K::Spline && a.points.size() == b.points.size()) {
    bool same = true, back = true;
    const std::size_t n = a.points.size();
    for (std::size_t i = 0; i < n; ++i) {
      const auto& p = a.points[i];
      if (std::hypot(p.first - b.points[i].first, p.second - b.points[i].second) > kTol) same = false;
      if (std::hypot(p.first - b.points[n - 1 - i].first, p.second - b.points[n - 1 - i].second) > kTol) back = false;
    }
    return same || back;
  }
  return false;
}

}  // namespace

// ------------------------------------------------------------------- an edge

bool seenEdge(const TopoDS_Edge& edge, const gp_Ax3& plane, SeenCurve& out) {
  if (edge.IsNull() || BRep_Tool::Degenerated(edge)) return false;
  try {
    BRepAdaptor_Curve c(edge);
    const double f = c.FirstParameter(), l = c.LastParameter();
    if (!(l > f) || Precision::IsInfinite(f) || Precision::IsInfinite(l)) return false;
    const Frame fr(plane);
    out = SeenCurve();
    out.edge = edge;

    // It as a run of points, which says whether it lies in the plane and is
    // what a curve with no exact form here is drawn through.
    const int n = 32;
    std::vector<std::pair<double, double>> pts(std::size_t(n + 1));
    double away = 0;
    for (int i = 0; i <= n; ++i) {
      const gp_Pnt p = c.Value(f + (l - f) * i / n);
      fr.to2(p, pts[std::size_t(i)].first, pts[std::size_t(i)].second);
      away = std::max(away, std::fabs(fr.off(p)));
    }
    out.inPlane = away < kTol;
    const auto& p0 = pts.front();
    const auto& pn = pts.back();

    if (c.GetType() == GeomAbs_Line) {
      out.kind = SeenCurve::Kind::Line;
      out.x1 = p0.first; out.y1 = p0.second; out.x2 = pn.first; out.y2 = pn.second;
      return length(out) >= kTol;               // seen end-on it is a point
    }

    if (c.GetType() == GeomAbs_Circle) {
      const gp_Circ k = c.Circle();
      const gp_Vec axis(k.Axis().Direction());
      const double along = axis.Dot(fr.n), r = k.Radius();
      const bool whole = std::fabs(l - f - kTwoPi) < 1e-9;
      double cu, cv;
      fr.to2(k.Location(), cu, cv);
      if (std::fabs(along) > 1 - 1e-12) {
        // Square-on: the circle it is.
        out.x1 = cu; out.y1 = cv; out.r = r;
        if (whole) { out.kind = SeenCurve::Kind::Circle; return true; }
        out.kind = SeenCurve::Kind::Arc;
        out.a0 = std::atan2(p0.second - cv, p0.first - cu);
        out.a1 = std::atan2(pn.second - cv, pn.first - cu);
        // The edge runs counter-clockwise about ITS axis. Seen from the side
        // the sketch looks from that may be clockwise -- on any bottom face
        // it is -- and then the ends change places.
        if (along < 0) std::swap(out.a0, out.a1);
        return true;
      }
      // The one direction in which the circle is seen at its full width: the
      // line its own flat makes with the sketch's.
      gp_Vec wide = axis.Crossed(fr.n);
      wide.Normalize();
      const double wu = wide.Dot(fr.x), wv = wide.Dot(fr.y);
      if (r * std::fabs(along) < kTol) {
        // Edge-on: a straight line, as long as the part of the circle that is
        // there is wide. Along `wide` a point of the circle sits at
        // r cos(t - t0); the line runs from the least of that to the most.
        const double t0 = std::atan2(gp_Vec(k.YAxis().Direction()).Dot(wide), gp_Vec(k.XAxis().Direction()).Dot(wide));
        double lo = std::min(r * std::cos(f - t0), r * std::cos(l - t0));
        double hi = std::max(r * std::cos(f - t0), r * std::cos(l - t0));
        if (reaches(t0, f, l)) hi = r;
        if (reaches(t0 + M_PI, f, l)) lo = -r;
        out.kind = SeenCurve::Kind::Line;
        out.x1 = cu + lo * wu; out.y1 = cv + lo * wv;
        out.x2 = cu + hi * wu; out.y2 = cv + hi * wv;
        return length(out) >= kTol;
      }
      if (whole) {
        // At a slant: an ellipse, as wide as the circle and as tall as the
        // slant leaves it.
        const double minor = r * std::fabs(along), focus = std::sqrt(std::max(0.0, r * r - minor * minor));
        out.kind = SeenCurve::Kind::Ellipse;
        out.x1 = cu; out.y1 = cv;
        out.x2 = cu + focus * wu; out.y2 = cv + focus * wv;
        out.r = minor;
        return true;
      }
      // Part of a circle at a slant is part of an ellipse, which a sketch has
      // no curve for: it is drawn through its points, below.
    } else {
      // Any other flat curve seen edge-on is a straight line too.
      std::size_t ia = 0, ib = 0;
      double widest = 0;
      for (std::size_t i = 0; i < pts.size(); ++i)
        for (std::size_t j = i + 1; j < pts.size(); ++j) {
          const double d = std::hypot(pts[j].first - pts[i].first, pts[j].second - pts[i].second);
          if (d > widest) { widest = d; ia = i; ib = j; }
        }
      if (widest < kTol) return false;           // a point
      const double dx = (pts[ib].first - pts[ia].first) / widest, dy = (pts[ib].second - pts[ia].second) / widest;
      double off = 0;
      for (const auto& p : pts)
        off = std::max(off, std::fabs((p.first - pts[ia].first) * dy - (p.second - pts[ia].second) * dx));
      if (off < 1e-7 * std::max(1.0, widest)) {
        // How far along that line the curve reaches each way: between the
        // sampled points it may go a little further than any of them.
        auto along = [&](double t) {
          double u, v;
          fr.to2(c.Value(t), u, v);
          return (u - pts[ia].first) * dx + (v - pts[ia].second) * dy;
        };
        auto furthest = [&](std::size_t i, double sign) {
          double a = f + (l - f) * (i == 0 ? 0.0 : double(i - 1)) / n;
          double b = f + (l - f) * (i == pts.size() - 1 ? double(n) : double(i + 1)) / n;
          for (int k = 0; k < 60; ++k) {
            const double m1 = a + (b - a) / 3, m2 = b - (b - a) / 3;
            if (sign * along(m1) < sign * along(m2)) a = m1; else b = m2;
          }
          return along(0.5 * (a + b));
        };
        const double lo = furthest(ia, -1), hi = furthest(ib, 1);
        out.kind = SeenCurve::Kind::Line;
        out.x1 = pts[ia].first + lo * dx; out.y1 = pts[ia].second + lo * dy;
        out.x2 = pts[ia].first + hi * dx; out.y2 = pts[ia].second + hi * dy;
        return length(out) >= kTol;
      }
    }

    out.kind = SeenCurve::Kind::Spline;
    for (const auto& p : pts)
      if (out.points.empty() || std::hypot(p.first - out.points.back().first, p.second - out.points.back().second) > 1e-7)
        out.points.push_back(p);
    return out.points.size() >= 2;
  } catch (const Standard_Failure&) {
    return false;
  }
}

// ------------------------------------------------------------------ a face

std::vector<SeenCurve> seenOutlines(const TopoDS_Face& face, const gp_Ax3& plane) {
  std::vector<SeenCurve> out;
  if (face.IsNull()) return out;
  try {
    BRepAdaptor_Surface s(face);
    const GeomAbs_SurfaceType type = s.GetType();
    // A face swept straight along a line (an ellipse or a spline extruded)
    // turns away from the eye along whole straight lines of it, exactly as a
    // cylinder does, and is read the same way.
    const bool ruled = type == GeomAbs_Cylinder || type == GeomAbs_Cone || type == GeomAbs_SurfaceOfExtrusion;
    if (!ruled && type != GeomAbs_Sphere && type != GeomAbs_Torus) return out;
    const double u1 = s.FirstUParameter(), u2 = s.LastUParameter(), v1 = s.FirstVParameter(), v2 = s.LastVParameter();
    if (Precision::IsInfinite(u1) || Precision::IsInfinite(u2) || Precision::IsInfinite(v1) || Precision::IsInfinite(v2)) return out;
    const Frame fr(plane);
    BRepTopAdaptor_FClass2d inside(face, 1e-9);
    auto onFace = [&](double u, double v) {
      const TopAbs_State st = inside.Perform(gp_Pnt2d(u, v));
      return st == TopAbs_IN || st == TopAbs_ON;
    };
    // Each outline goes out under a name: what it is, and which of how many
    // (see SeenCurve::outline).
    auto add = [&](SeenCurve c, const std::string& name) {
      c.face = face;
      c.outline = name;
      out.push_back(std::move(c));
    };
    auto nth = [](std::size_t i, std::size_t of) { return std::to_string(i) + "/" + std::to_string(of); };
    // A round seen square-on, of which the face may hold all or only parts.
    // `in(t)` says whether the point at angle t -- measured in the sketch's
    // own X and Y -- is on the face.
    auto rounds = [&](const std::string& what, double cu, double cv, double r, const std::function<bool(double)>& in) {
      if (r < kTol) return;
      std::vector<SeenCurve> made;
      for (const auto& [ta, tb] : stretches(0, kTwoPi, 360, true, in)) {
        SeenCurve c;
        c.x1 = cu; c.y1 = cv; c.r = r;
        if (tb - ta > kTwoPi - 1e-9) c.kind = SeenCurve::Kind::Circle;
        else {
          if ((tb - ta) * r < kTol) continue;
          c.kind = SeenCurve::Kind::Arc;
          c.a0 = ta; c.a1 = tb;
        }
        made.push_back(c);
      }
      for (std::size_t i = 0; i < made.size(); ++i) add(made[i], what + nth(i, made.size()));
    };

    if (ruled) {
      // The face turns away from the eye along whole straight lines of it --
      // at the same angle round the axis all the way along. So: at which
      // angles? Measured where the face is widest (the point of a cone faces
      // nowhere).
      gp_Pnt p;
      gp_Vec du, dv;
      s.D1(u1, v1, p, du, dv);
      const double w1 = du.Magnitude();
      s.D1(u1, v2, p, du, dv);
      const double vAt = w1 >= du.Magnitude() ? v1 : v2;
      auto facing = [&](double u) {                 // 0 where the face is seen exactly side-on
        s.D1(u, vAt, p, du, dv);
        const gp_Vec nrm = du.Crossed(dv);
        const double m = nrm.Magnitude();
        return m < 1e-14 ? 0.0 : nrm.Dot(fr.n) / m;
      };
      const int steps = 720;
      const double zero = 1e-12;
      std::vector<double> g(std::size_t(steps + 1));
      double most = 0;
      for (int i = 0; i <= steps; ++i) most = std::max(most, std::fabs(g[std::size_t(i)] = facing(u1 + (u2 - u1) * i / steps)));
      if (most < 1e-7) return out;                  // seen end-on: it has edges, and no outline
      std::vector<double> angles;
      for (int i = 0; i <= steps; ++i)
        if (std::fabs(g[std::size_t(i)]) < zero) angles.push_back(u1 + (u2 - u1) * i / steps);
      for (int i = 0; i < steps; ++i) {
        const double ga = g[std::size_t(i)], gb = g[std::size_t(i + 1)];
        if (std::fabs(ga) < zero || std::fabs(gb) < zero || (ga < 0) == (gb < 0)) continue;
        double a = u1 + (u2 - u1) * i / steps, b = u1 + (u2 - u1) * (i + 1) / steps;
        for (int k = 0; k < 60; ++k) {
          const double m = 0.5 * (a + b);
          ((facing(m) < 0) == (ga < 0) ? a : b) = m;
        }
        angles.push_back(0.5 * (a + b));
      }
      std::sort(angles.begin(), angles.end());
      // Each such line of the face, in the pieces of it that are on the face
      // (a hole through the side cuts it in two). One line found twice -- at
      // the start of a whole turn and at its end -- is one line.
      struct Side { double across = 0; gp_Pnt at; std::vector<SeenCurve> pieces; };
      std::vector<Side> sides;
      for (double u : angles) {
        Side side;
        side.at = s.Value(u, vAt);
        bool twice = false;
        for (const Side& had : sides) twice = twice || had.at.Distance(side.at) < kTol;
        if (twice) continue;
        for (const auto& [va, vb] : stretches(v1, v2, 64, false, [&](double v) { return onFace(u, v); })) {
          double ax, ay, bx, by;
          fr.to2(s.Value(u, va), ax, ay);
          fr.to2(s.Value(u, vb), bx, by);
          SeenCurve c = lineOf(ax, ay, bx, by);
          if (length(c) >= kTol) side.pieces.push_back(c);
        }
        if (!side.pieces.empty()) sides.push_back(std::move(side));
      }
      // Named by where they stand as seen -- from one side of the face across
      // to the other -- which a wider part, a moved part and a part turned
      // about its own axis all leave as it was; not by the angle round the
      // face they happen to be at, which none of those do.
      if (!sides.empty()) {
        s.D1(u1, vAt, p, du, dv);
        double gx = gp_Vec(dv).Dot(fr.x), gy = gp_Vec(dv).Dot(fr.y);
        const double gl = std::hypot(gx, gy);
        if (gl > 1e-12) { gx /= gl; gy /= gl; } else { gx = 0; gy = 1; }
        for (Side& side : sides) {
          double mu, mv;
          fr.to2(side.at, mu, mv);
          side.across = mu * gy - mv * gx;
        }
        std::stable_sort(sides.begin(), sides.end(), [](const Side& a, const Side& b) { return a.across < b.across; });
        for (std::size_t k = 0; k < sides.size(); ++k)
          for (std::size_t j = 0; j < sides[k].pieces.size(); ++j)
            add(sides[k].pieces[j], "g" + nth(k, sides.size()) + "p" + nth(j, sides[k].pieces.size()));
      }
      return out;
    }

    if (type == GeomAbs_Sphere) {
      // Its outline is the circle of it that faces the eye, as big as it is.
      const gp_Sphere sp = s.Sphere();
      const gp_Pnt c = sp.Location();
      const double r = sp.Radius();
      double cu, cv;
      fr.to2(c, cu, cv);
      rounds("s", cu, cv, r, [&](double t) {
        double u, v;
        ElSLib::Parameters(sp, c.Translated(fr.x * (r * std::cos(t)) + fr.y * (r * std::sin(t))), u, v);
        return onFace(u, v);
      });
      return out;
    }

    // A torus: its ring is R across, its tube r.
    const gp_Torus to = s.Torus();
    const gp_Pnt c = to.Location();
    const gp_Vec axis(to.Axis().Direction());
    const double R = to.MajorRadius(), r = to.MinorRadius(), along = axis.Dot(fr.n);
    auto on = [&](const gp_Pnt& q) {
      double u, v;
      ElSLib::Parameters(to, q, u, v);
      return onFace(u, v);
    };
    double cu, cv;
    fr.to2(c, cu, cv);
    if (std::fabs(along) > 1 - 1e-9) {
      // Seen along its axis: the outside of the ring, and the hole.
      for (double rho : {R + r, R - r})
        rounds(rho > R ? "to" : "ti", cu, cv, rho,
               [&](double t) { return on(c.Translated(fr.x * (rho * std::cos(t)) + fr.y * (rho * std::sin(t)))); });
    } else if (std::fabs(along) < 1e-9) {
      // Seen square across it. At either side, the tube's own round ...
      gp_Vec side = axis.Crossed(fr.n);
      side.Normalize();
      for (double sgn : {1.0, -1.0}) {
        const gp_Pnt m = c.Translated(side * (sgn * R));
        double mu, mv;
        fr.to2(m, mu, mv);
        rounds(sgn > 0 ? "ma" : "mb", mu, mv, r,
               [&](double t) { return on(m.Translated(fr.x * (r * std::cos(t)) + fr.y * (r * std::sin(t)))); });
      }
      // ... and along the top and the bottom, the ring's highest and lowest
      // circles seen edge-on: straight lines, as wide as the part of each
      // circle that is on the face.
      for (double sgn : {1.0, -1.0}) {
        const gp_Pnt k = c.Translated(axis * (sgn * r));
        std::vector<std::pair<double, double>> spans;
        for (const auto& [ta, tb] : stretches(0, kTwoPi, 360, true, [&](double t) {
               return on(k.Translated(side * (R * std::cos(t)) + fr.n * (R * std::sin(t))));
             })) {
          double lo = std::min(std::cos(ta), std::cos(tb)), hi = std::max(std::cos(ta), std::cos(tb));
          if (reaches(0, ta, tb)) hi = 1;
          if (reaches(M_PI, ta, tb)) lo = -1;
          spans.emplace_back(lo * R, hi * R);
        }
        std::sort(spans.begin(), spans.end());
        std::vector<SeenCurve> lines;
        for (std::size_t i = 0; i < spans.size();) {
          double lo = spans[i].first, hi = spans[i].second;
          std::size_t j = i + 1;
          for (; j < spans.size() && spans[j].first <= hi + kTol; ++j) hi = std::max(hi, spans[j].second);
          double ax, ay, bx, by;
          fr.to2(k.Translated(side * lo), ax, ay);
          fr.to2(k.Translated(side * hi), bx, by);
          SeenCurve line = lineOf(ax, ay, bx, by);
          if (length(line) >= kTol) lines.push_back(line);
          i = j;
        }
        for (std::size_t i = 0; i < lines.size(); ++i) add(lines[i], (sgn > 0 ? "la" : "lb") + nth(i, lines.size()));
      }
    }
  } catch (const Standard_Failure&) {
    // A face the kernel cannot be asked about has no outline to offer.
  }
  return out;
}

// --------------------------------------------------------------- all of it

std::vector<SeenCurve> seenFrom(const TopoDS_Shape& shape, const gp_Ax3& plane) {
  std::vector<SeenCurve> all;
  if (shape.IsNull()) return all;
  TopTools_IndexedDataMapOfShapeListOfShape facesOf;
  TopExp::MapShapesAndAncestors(shape, TopAbs_EDGE, TopAbs_FACE, facesOf);
  TopTools_IndexedMapOfShape edges, faces;
  TopExp::MapShapes(shape, TopAbs_EDGE, edges);
  TopExp::MapShapes(shape, TopAbs_FACE, faces);

  for (int i = 1; i <= edges.Extent(); ++i) {
    const TopoDS_Edge e = TopoDS::Edge(edges(i));
    // A seam -- where a round face's surface is sewn to itself -- is not an
    // edge of the model: seen from the wrong side it would be a line down
    // the middle of a cylinder.
    bool seam = false;
    if (facesOf.Contains(e))
      for (TopTools_ListIteratorOfListOfShape it(facesOf.FindFromKey(e)); it.More(); it.Next())
        if (BRep_Tool::IsClosed(e, TopoDS::Face(it.Value()))) seam = true;
    if (seam) continue;
    SeenCurve c;
    if (seenEdge(e, plane, c)) all.push_back(std::move(c));
  }
  for (int i = 1; i <= faces.Extent(); ++i)
    for (SeenCurve& c : seenOutlines(TopoDS::Face(faces(i)), plane)) all.push_back(std::move(c));

  // What lies in the plane first, then the other edges, then the outlines:
  // of two that coincide the one kept is the one that can follow the model
  // most closely.
  std::stable_sort(all.begin(), all.end(), [](const SeenCurve& a, const SeenCurve& b) { return a.inPlane && !b.inPlane; });
  std::vector<SeenCurve> kept;
  // A line that several kept lines cover between them, end to end, has also
  // been said: the round end of half a cylinder, seen edge-on, lies along the
  // two straight edges of its flat side.
  auto saidInPieces = [&](const SeenCurve& c) {
    if (c.kind != SeenCurve::Kind::Line) return false;
    const double len = length(c);
    if (len < kTol) return true;
    const double dx = (c.x2 - c.x1) / len, dy = (c.y2 - c.y1) / len;
    std::vector<std::pair<double, double>> spans;
    for (const SeenCurve& k : kept) {
      if (k.kind != SeenCurve::Kind::Line) continue;
      if (std::fabs((k.x1 - c.x1) * dy - (k.y1 - c.y1) * dx) > kTol || std::fabs((k.x2 - c.x1) * dy - (k.y2 - c.y1) * dx) > kTol) continue;
      const double a = (k.x1 - c.x1) * dx + (k.y1 - c.y1) * dy, b = (k.x2 - c.x1) * dx + (k.y2 - c.y1) * dy;
      spans.emplace_back(std::min(a, b), std::max(a, b));
    }
    std::sort(spans.begin(), spans.end());
    double reached = 0;
    for (const auto& [lo, hi] : spans) {
      if (lo > reached + kTol) break;
      reached = std::max(reached, hi);
    }
    return reached >= len - kTol;
  };
  for (SeenCurve& c : all) {
    bool said = saidInPieces(c);
    for (std::size_t k = 0; k < kept.size() && !said; ++k) said = covers(kept[k], c);
    if (!said) kept.push_back(std::move(c));
  }
  // And a short one that came first, lying wholly along a longer one that
  // came after it, goes too: the longer says all of it.
  for (std::size_t i = 0; i < kept.size();) {
    bool said = false;
    // (Not an edge that lies in the plane for one that merely passes in
    // front of it: that edge is the one a sketch on a face is drawn from.)
    for (std::size_t j = 0; j < kept.size() && !said; ++j)
      said = j != i && (kept[j].inPlane || !kept[i].inPlane) && covers(kept[j], kept[i]);
    if (said) kept.erase(kept.begin() + std::ptrdiff_t(i));
    else ++i;
  }
  return kept;
}

}  // namespace fc
