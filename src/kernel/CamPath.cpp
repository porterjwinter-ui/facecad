// Contours, toolpaths, and the linking of cutting passes into a toolpath.
// All of it arithmetic: nothing here touches the model.

#include "Cam.hpp"
#include "CamText.hpp"

#include <gp_Vec.hxx>

#include <algorithm>
#include <cmath>
#include <iterator>

namespace fc::cam {
namespace {

const double kPi = 3.14159265358979323846;
const double kTwoPi = 2 * kPi;
const double kDeg = kPi / 180.0;
const double kSame = 1e-9;           // lengths: the same place

double turned(double a) {            // into [0, 2 pi)
  a = std::fmod(a, kTwoPi);
  return a < 0 ? a + kTwoPi : a;
}

// The chord angle that keeps a chord within `tol` of an arc of radius r.
double chordAngle(double r, double tol) {
  if (r <= tol) return kPi / 2;
  return 2 * std::acos(1 - std::max(tol, 1e-9) / r);
}

double startAngle(const Span& s) { return std::atan2(s.from.Y() - s.cy, s.from.X() - s.cx); }

Span lineSpan(const gp_Pnt& a, const gp_Pnt& b) {
  Span s;
  s.from = a; s.to = b;
  return s;
}

// The part of one span between two fractions of it.
Span subSpan(const Span& s, double t0, double t1) {
  if (t0 <= 0 && t1 >= 1) return s;
  Span part = s;
  part.from = pointAt(s, t0);
  part.to = pointAt(s, t1);
  return part;
}

// The point of a span nearest a point in plan, as a fraction along it.
double nearestOn(const Span& s, double x, double y, double& distance) {
  if (!s.arc) {
    const double dx = s.to.X() - s.from.X(), dy = s.to.Y() - s.from.Y(), len2 = dx * dx + dy * dy;
    const double t = len2 > 0 ? std::clamp(((x - s.from.X()) * dx + (y - s.from.Y()) * dy) / len2, 0.0, 1.0) : 0.0;
    distance = std::hypot(x - (s.from.X() + t * dx), y - (s.from.Y() + t * dy));
    return t;
  }
  const double r = radiusOf(s), sweep = sweepOf(s), a0 = startAngle(s);
  const double angle = std::atan2(y - s.cy, x - s.cx);
  const double d = s.ccw ? turned(angle - a0) : turned(a0 - angle);
  if (d <= sweep) {
    distance = std::fabs(std::hypot(x - s.cx, y - s.cy) - r);
    return sweep > 0 ? d / sweep : 0;
  }
  const double toStart = std::hypot(x - s.from.X(), y - s.from.Y()), toEnd = std::hypot(x - s.to.X(), y - s.to.Y());
  distance = std::min(toStart, toEnd);
  return toStart <= toEnd ? 0 : 1;
}

// --- a move's own geometry ---------------------------------------------------

// A point in the two axes an arc's plane lies in and the one it is square
// to. The pairs are in the order that makes "counter-clockwise" mean what it
// does looking back along the third axis: X to Y from +Z, Z to X from +Y, Y
// to Z from +X.
void toPlane(ArcPlane plane, const gp_Pnt& p, double& u, double& v, double& w) {
  switch (plane) {
    case ArcPlane::XY: u = p.X(); v = p.Y(); w = p.Z(); break;
    case ArcPlane::XZ: u = p.Z(); v = p.X(); w = p.Y(); break;
    case ArcPlane::YZ: u = p.Y(); v = p.Z(); w = p.X(); break;
  }
}
gp_Pnt fromPlane(ArcPlane plane, double u, double v, double w) {
  switch (plane) {
    case ArcPlane::XY: return gp_Pnt(u, v, w);
    case ArcPlane::XZ: return gp_Pnt(v, w, u);
    case ArcPlane::YZ: return gp_Pnt(w, u, v);
  }
  return gp_Pnt();
}

struct ArcShape { double cu, cv, r, a0, sweep, w0, w1; };   // sweep signed: + counter-clockwise
ArcShape arcOf(const gp_Pnt& from, const Move& m) {
  ArcShape a{};
  double fu, fv, tu, tv, cw;
  toPlane(m.plane, from, fu, fv, a.w0);
  toPlane(m.plane, m.to, tu, tv, a.w1);
  toPlane(m.plane, m.centre, a.cu, a.cv, cw);
  a.r = std::hypot(fu - a.cu, fv - a.cv);
  a.a0 = std::atan2(fv - a.cv, fu - a.cu);
  double sweep;
  if (std::hypot(tu - fu, tv - fv) < 1e-7) sweep = kTwoPi;          // back where it began: a whole turn
  else {
    const double a1 = std::atan2(tv - a.cv, tu - a.cu);
    sweep = m.ccw ? turned(a1 - a.a0) : turned(a.a0 - a1);
  }
  a.sweep = m.ccw ? sweep : -sweep;
  return a;
}

// Does going from `from` through `mid` to `to` about a centre turn
// counter-clockwise in that plane?
bool turnsCcw(const gp_Pnt& from, const gp_Pnt& mid, const gp_Pnt& to, const gp_Pnt& centre, ArcPlane plane) {
  double fu, fv, mu, mv, tu, tv, cu, cv, w;
  toPlane(plane, from, fu, fv, w);
  toPlane(plane, mid, mu, mv, w);
  toPlane(plane, to, tu, tv, w);
  toPlane(plane, centre, cu, cv, w);
  const double a0 = std::atan2(fv - cv, fu - cu);
  const double viaMid = turned(std::atan2(mv - cv, mu - cu) - a0);
  double viaEnd = turned(std::atan2(tv - cv, tu - cu) - a0);
  if (viaEnd < 1e-12) viaEnd = kTwoPi;
  return viaMid < viaEnd;
}

const char* const kMoveNames[] = {"rapid", "cut", "leadin", "leadout", "ramp", "plunge", "link",
                                  "dwell", "spindle", "coolant", "cycle", "comment", "marker"};
const char* const kPlaneNames[] = {"xy", "xz", "yz"};
const char* const kCycleNames[] = {"drill", "drilldwell", "chipbreak", "deeppeck", "tap", "ream", "bore", "boredwell", "finebore"};

}  // namespace

// ------------------------------------------------------------------ contours

double radiusOf(const Span& s) { return s.arc ? std::hypot(s.from.X() - s.cx, s.from.Y() - s.cy) : 0; }

double sweepOf(const Span& s) {
  if (!s.arc) return 0;
  if (std::hypot(s.to.X() - s.from.X(), s.to.Y() - s.from.Y()) < 1e-7) return kTwoPi;
  const double a0 = startAngle(s), a1 = std::atan2(s.to.Y() - s.cy, s.to.X() - s.cx);
  const double d = s.ccw ? turned(a1 - a0) : turned(a0 - a1);
  return d > 0 ? d : kTwoPi;
}

double lengthOf(const Span& s) {
  if (!s.arc) return s.from.Distance(s.to);
  return std::hypot(radiusOf(s) * sweepOf(s), s.to.Z() - s.from.Z());
}
double lengthOf(const Contour& c) {
  double sum = 0;
  for (const Span& s : c.spans) sum += lengthOf(s);
  return sum;
}

gp_Pnt pointAt(const Span& s, double t) {
  const double z = s.from.Z() + (s.to.Z() - s.from.Z()) * t;
  if (!s.arc) return gp_Pnt(s.from.X() + (s.to.X() - s.from.X()) * t, s.from.Y() + (s.to.Y() - s.from.Y()) * t, z);
  if (t <= 0) return s.from;
  if (t >= 1) return s.to;
  const double a = startAngle(s) + (s.ccw ? 1 : -1) * sweepOf(s) * t, r = radiusOf(s);
  return gp_Pnt(s.cx + r * std::cos(a), s.cy + r * std::sin(a), z);
}

void directionAt(const Span& s, double t, double& dx, double& dy) {
  if (!s.arc) {
    dx = s.to.X() - s.from.X();
    dy = s.to.Y() - s.from.Y();
    const double len = std::hypot(dx, dy);
    if (len > 0) { dx /= len; dy /= len; } else { dx = dy = 0; }
    return;
  }
  const double a = startAngle(s) + (s.ccw ? 1 : -1) * sweepOf(s) * std::clamp(t, 0.0, 1.0);
  dx = s.ccw ? -std::sin(a) : std::sin(a);
  dy = s.ccw ? std::cos(a) : -std::cos(a);
}

gp_Pnt pointAlong(const Contour& c, double distance) {
  if (c.spans.empty()) return gp_Pnt();
  for (const Span& s : c.spans) {
    const double len = lengthOf(s);
    if (distance <= len) return pointAt(s, len > 0 ? std::max(0.0, distance) / len : 0);
    distance -= len;
  }
  return c.spans.back().to;
}

Contour reversed(const Contour& c) {
  Contour r;
  r.closed = c.closed;
  for (auto it = c.spans.rbegin(); it != c.spans.rend(); ++it) {
    Span s = *it;
    std::swap(s.from, s.to);
    s.ccw = !s.ccw;
    r.spans.push_back(s);
  }
  return r;
}

double signedArea(const Contour& c) {
  double area = 0;
  for (const Span& s : c.spans) {
    area += (s.from.X() * s.to.Y() - s.to.X() * s.from.Y()) / 2;
    if (s.arc) {
      // The sliver between an arc and its chord.
      const double r = radiusOf(s), sweep = sweepOf(s);
      const double sliver = r * r / 2 * (sweep - std::sin(sweep));
      area += s.ccw ? sliver : -sliver;
    }
  }
  return area;
}

Contour partOf(const Contour& c, double from, double to) {
  if (to < from) return reversed(partOf(c, to, from));
  Contour part;
  double at = 0;
  for (const Span& s : c.spans) {
    const double len = lengthOf(s), end = at + len;
    if (len > 0 && end > from + kSame && at < to - kSame) {
      const double t0 = std::max(0.0, (from - at) / len), t1 = std::min(1.0, (to - at) / len);
      if (t1 - t0 > 1e-12) part.spans.push_back(subSpan(s, t0, t1));
    }
    at = end;
  }
  return part;
}

Contour startedAt(const Contour& c, const gp_Pnt& near) {
  if (!c.closed || c.spans.empty()) return c;
  std::size_t best = 0;
  double bestT = 0, bestD = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i < c.spans.size(); ++i) {
    double d = 0;
    const double t = nearestOn(c.spans[i], near.X(), near.Y(), d);
    if (d < bestD - 1e-12) { bestD = d; best = i; bestT = t; }
  }
  Contour r;
  r.closed = true;
  const std::size_t n = c.spans.size();
  const Span& cut = c.spans[best];
  if (bestT < 1 - 1e-12 && bestT > 1e-12) r.spans.push_back(subSpan(cut, bestT, 1));
  else if (bestT <= 1e-12) r.spans.push_back(cut);
  for (std::size_t k = 1; k < n; ++k) r.spans.push_back(c.spans[(best + k) % n]);
  if (bestT >= 1 - 1e-12) r.spans.push_back(cut);
  else if (bestT > 1e-12) r.spans.push_back(subSpan(cut, 0, bestT));
  return r;
}

Contour extended(const Contour& c, double atStart, double atEnd) {
  if (c.closed || c.spans.empty()) return c;
  Contour r;
  double dx = 0, dy = 0;
  if (atStart > 0) {
    directionAt(c.spans.front(), 0, dx, dy);
    const gp_Pnt p = c.spans.front().from;
    if (dx != 0 || dy != 0) r.spans.push_back(lineSpan(gp_Pnt(p.X() - dx * atStart, p.Y() - dy * atStart, p.Z()), p));
  }
  r.spans.insert(r.spans.end(), c.spans.begin(), c.spans.end());
  if (atEnd > 0) {
    directionAt(c.spans.back(), 1, dx, dy);
    const gp_Pnt p = c.spans.back().to;
    if (dx != 0 || dy != 0) r.spans.push_back(lineSpan(p, gp_Pnt(p.X() + dx * atEnd, p.Y() + dy * atEnd, p.Z())));
  }
  return r;
}

std::vector<gp_Pnt> flatten(const Contour& c, double tolerance) {
  std::vector<gp_Pnt> pts;
  if (c.spans.empty()) return pts;
  pts.push_back(c.spans.front().from);
  for (const Span& s : c.spans) {
    if (s.arc) {
      const int n = std::max(1, int(std::ceil(sweepOf(s) / chordAngle(radiusOf(s), tolerance))));
      for (int k = 1; k < n; ++k) pts.push_back(pointAt(s, double(k) / n));
    }
    pts.push_back(s.to);
  }
  return pts;
}

namespace {

// Do points i..j lie on one arc, within tolerance of the chords between them?
bool arcThrough(const std::vector<gp_Pnt>& q, std::size_t i, std::size_t j, double tol, double& cx, double& cy, bool& ccw) {
  const gp_Pnt& a = q[i];
  const gp_Pnt& b = q[(i + j) / 2];
  const gp_Pnt& c = q[j];
  // The circle through the first, the middle and the last.
  const double bx = b.X() - a.X(), by = b.Y() - a.Y(), ex = c.X() - a.X(), ey = c.Y() - a.Y();
  const double det = 2 * (bx * ey - by * ex);
  const double scale = std::max(bx * bx + by * by, ex * ex + ey * ey);
  if (std::fabs(det) < 1e-12 * std::max(scale, 1e-12)) return false;      // in a line
  const double ux = (ey * (bx * bx + by * by) - by * (ex * ex + ey * ey)) / det;
  const double uy = (bx * (ex * ex + ey * ey) - ex * (bx * bx + by * by)) / det;
  cx = a.X() + ux;
  cy = a.Y() + uy;
  const double r = std::hypot(ux, uy);
  double total = 0;
  int sign = 0;
  for (std::size_t k = i; k < j; ++k) {
    const double x0 = q[k].X() - cx, y0 = q[k].Y() - cy, x1 = q[k + 1].X() - cx, y1 = q[k + 1].Y() - cy;
    if (std::fabs(std::hypot(x1, y1) - r) > tol) return false;
    // The chord's middle is as far inside the circle as the arc bulges
    // beyond the chord: this is the test that tells an arc from a corner.
    if (std::fabs(r - std::hypot((x0 + x1) / 2, (y0 + y1) / 2)) > tol) return false;
    const double step = std::atan2(x0 * y1 - y0 * x1, x0 * x1 + y0 * y1);
    const int way = step > 0 ? 1 : step < 0 ? -1 : 0;
    if (way == 0 || (sign != 0 && way != sign)) return false;
    sign = way;
    total += std::fabs(step);
  }
  if (total > kPi + 1e-6) return false;         // never more than a half turn
  // Its height must change evenly round the arc.
  double turnedSoFar = 0;
  for (std::size_t k = i; k < j; ++k) {
    const double x0 = q[k].X() - cx, y0 = q[k].Y() - cy, x1 = q[k + 1].X() - cx, y1 = q[k + 1].Y() - cy;
    turnedSoFar += std::fabs(std::atan2(x0 * y1 - y0 * x1, x0 * x1 + y0 * y1));
    const double even = a.Z() + (c.Z() - a.Z()) * turnedSoFar / total;
    if (std::fabs(q[k + 1].Z() - even) > tol) return false;
  }
  ccw = sign > 0;
  return true;
}

// Do points i..j lie along the straight line from the first to the last?
bool lineThrough(const std::vector<gp_Pnt>& q, std::size_t i, std::size_t j, double tol) {
  const gp_Vec d(q[i], q[j]);
  const double len = d.Magnitude();
  if (len < 1e-12) return false;
  double last = 0;
  for (std::size_t k = i + 1; k < j; ++k) {
    const gp_Vec v(q[i], q[k]);
    const double along = v.Dot(d) / len;
    if (along < last - 1e-12 || along > len + 1e-12) return false;       // doubles back
    if (v.Crossed(d).Magnitude() / len > tol) return false;
    last = along;
  }
  return true;
}

}  // namespace

Contour fitArcs(const std::vector<gp_Pnt>& points, bool closed, double tolerance) {
  Contour out;
  out.closed = closed;
  std::vector<gp_Pnt> q;
  for (const gp_Pnt& p : points)
    if (q.empty() || q.back().Distance(p) > 1e-12) q.push_back(p);
  if (closed && q.size() > 1 && q.front().Distance(q.back()) > 1e-12) q.push_back(q.front());
  if (q.size() < 2) return out;
  const double tol = std::max(tolerance, 0.0);
  for (std::size_t i = 0; i + 1 < q.size();) {
    // The longest arc from here, if at least three chords make one; else the
    // longest straight run.
    double cx = 0, cy = 0;
    bool ccw = true;
    std::size_t j = i + 3;
    if (j < q.size() && arcThrough(q, i, j, tol, cx, cy, ccw)) {
      double nx = cx, ny = cy;
      bool nccw = ccw;
      while (j + 1 < q.size() && arcThrough(q, i, j + 1, tol, nx, ny, nccw)) { ++j; cx = nx; cy = ny; ccw = nccw; }
      Span s;
      s.from = q[i]; s.to = q[j];
      s.arc = true; s.cx = cx; s.cy = cy; s.ccw = ccw;
      out.spans.push_back(s);
      i = j;
      continue;
    }
    j = i + 1;
    while (j + 1 < q.size() && lineThrough(q, i, j + 1, tol)) ++j;
    out.spans.push_back(lineSpan(q[i], q[j]));
    i = j;
  }
  return out;
}

Contour smoothed(const Contour& c, double tolerance) {
  Contour out;
  out.closed = c.closed;
  std::vector<gp_Pnt> run;
  auto flush = [&]() {
    if (run.size() >= 2) {
      const Contour fitted = fitArcs(run, false, tolerance);
      out.spans.insert(out.spans.end(), fitted.spans.begin(), fitted.spans.end());
    }
    run.clear();
  };
  for (const Span& s : c.spans) {
    if (s.arc) { flush(); out.spans.push_back(s); continue; }
    if (run.empty()) run.push_back(s.from);
    run.push_back(s.to);
  }
  flush();
  return out;
}

// ------------------------------------------------------------------- regions

bool inside(const Region& r, double x, double y) {
  // A ray to the right from the point: inside when it crosses the outline an
  // odd number of times. An edge counts when one end is above the ray and the
  // other is not, which counts a crossing through a corner exactly once.
  int crossings = 0;
  auto edge = [&](double x0, double y0, double x1, double y1) {
    if ((y0 > y) == (y1 > y)) return;
    if (x0 + (y - y0) * (x1 - x0) / (y1 - y0) > x) ++crossings;
  };
  for (const Contour& c : r.loops) {
    for (const Span& s : c.spans) {
      if (!s.arc) { edge(s.from.X(), s.from.Y(), s.to.X(), s.to.Y()); continue; }
      // An arc is taken in pieces that only rise or only fall, each of which
      // meets the ray at most once, on the side of the centre it lies on.
      const double rad = radiusOf(s), sweep = sweepOf(s);
      const double a0 = s.ccw ? startAngle(s) : startAngle(s) - sweep;         // the same arc, counter-clockwise
      std::vector<double> cuts{a0};
      for (double k = std::ceil((a0 - kPi / 2) / kPi); ; ++k) {
        const double a = kPi / 2 + k * kPi;
        if (a >= a0 + sweep - 1e-12) break;
        if (a > a0 + 1e-12) cuts.push_back(a);
      }
      cuts.push_back(a0 + sweep);
      for (std::size_t k = 0; k + 1 < cuts.size(); ++k) {
        const double ya = s.cy + rad * std::sin(cuts[k]), yb = s.cy + rad * std::sin(cuts[k + 1]);
        if ((ya > y) == (yb > y)) continue;
        const double half = std::sqrt(std::max(0.0, rad * rad - (y - s.cy) * (y - s.cy)));
        const bool right = std::cos((cuts[k] + cuts[k + 1]) / 2) > 0;
        if (s.cx + (right ? half : -half) > x) ++crossings;
      }
    }
  }
  return crossings % 2 == 1;
}

double distanceTo(const Region& r, double x, double y) {
  double best = std::numeric_limits<double>::infinity();
  for (const Contour& c : r.loops)
    for (const Span& s : c.spans) {
      double d = 0;
      nearestOn(s, x, y, d);
      best = std::min(best, d);
    }
  return best;
}

bool allows(const Region& r, double x, double y, double toolRadius, Containment c, double offset) {
  const double d = distanceTo(r, x, y);
  const double depth = inside(r, x, y) ? d : -d;       // how far inside the region the centre is
  switch (c) {
    case Containment::Inside:  return depth >= toolRadius + offset - kSame;
    case Containment::Centre:  return depth >= -offset - kSame;
    case Containment::Outside: return depth >= -(toolRadius + offset) - kSame;
  }
  return false;
}

// ------------------------------------------------------------------ toolpath

bool isMotion(Move::Kind k) { return int(k) <= int(Move::Kind::Link); }
const char* moveKindName(Move::Kind k) {
  const int i = int(k);
  return i >= 0 && i < int(std::size(kMoveNames)) ? kMoveNames[i] : "";
}

double moveLength(const gp_Pnt& from, const Move& m) {
  if (!m.arc) return from.Distance(m.to);
  const ArcShape a = arcOf(from, m);
  return std::hypot(a.r * a.sweep, a.w1 - a.w0);
}
gp_Pnt moveAt(const gp_Pnt& from, const Move& m, double t) {
  if (t >= 1) return m.to;
  if (!m.arc) return gp_Pnt(from.XYZ() + (m.to.XYZ() - from.XYZ()) * t);
  const ArcShape a = arcOf(from, m);
  const double angle = a.a0 + a.sweep * t;
  return fromPlane(m.plane, a.cu + a.r * std::cos(angle), a.cv + a.r * std::sin(angle), a.w0 + (a.w1 - a.w0) * t);
}

double feedOf(const Move& m, const FeedRates& f) {
  if (m.kind == Move::Kind::Rapid) return f.rapid;
  if (m.feed > 0) return m.feed * f.scale;
  switch (m.kind) {
    case Move::Kind::Cut: return f.cutting * f.scale;
    case Move::Kind::LeadIn: return f.leadIn * f.scale;
    case Move::Kind::LeadOut: return f.leadOut * f.scale;
    case Move::Kind::Ramp: return f.ramp * f.scale;
    case Move::Kind::Plunge: return f.plunge * f.scale;
    case Move::Kind::Link: return f.link * f.scale;
    default: return 0;
  }
}

std::vector<Move> expandCycle(const Cycle& c) {
  std::vector<Move> out;
  const double x = c.at.X(), y = c.at.Y(), start = c.at.Z();
  auto go = [&](Move::Kind k, double z, double feed = 0, double dx = 0) {
    Move m;
    m.kind = k;
    m.to = gp_Pnt(x + dx, y, z);
    m.feed = feed;
    out.push_back(m);
  };
  auto wait = [&]() {
    if (c.dwell <= 0) return;
    Move m;
    m.kind = Move::Kind::Dwell;
    m.to = gp_Pnt(x, y, c.bottom);
    m.value = c.dwell;
    out.push_back(m);
  };
  const double outFeed = c.retractFeed > 0 ? c.retractFeed : c.feed;
  go(Move::Kind::Rapid, std::max(c.clearance, start));
  go(Move::Kind::Rapid, start);
  switch (c.kind) {
    case Cycle::Kind::Drill:
      go(Move::Kind::Plunge, c.bottom, c.feed);
      go(Move::Kind::Rapid, start);
      break;
    case Cycle::Kind::DrillDwell:
      go(Move::Kind::Plunge, c.bottom, c.feed);
      wait();
      go(Move::Kind::Rapid, start);
      break;
    case Cycle::Kind::ChipBreak:
    case Cycle::Kind::DeepPeck: {
      // Down a bite at a time: backing off a little to break the chip, or
      // right out of the hole to clear it, and back to just above where it
      // had got to.
      double z = start;
      const double bite = c.peck > 0 ? c.peck : start - c.bottom;
      while (z > c.bottom + kSame) {
        z = std::max(c.bottom, z - bite);
        go(Move::Kind::Plunge, z, c.feed);
        if (z <= c.bottom + kSame) break;
        if (c.kind == Cycle::Kind::ChipBreak) {
          if (c.chipBreak > 0) go(Move::Kind::Rapid, z + c.chipBreak);
        } else {
          go(Move::Kind::Rapid, start);
          go(Move::Kind::Rapid, std::min(start, z + c.chipBreak));
        }
      }
      wait();
      go(Move::Kind::Rapid, start);
      break;
    }
    case Cycle::Kind::Tap:
    case Cycle::Kind::Ream:
    case Cycle::Kind::Bore:
      go(Move::Kind::Plunge, c.bottom, c.feed);
      go(Move::Kind::Plunge, start, outFeed);       // out at feed: the tool is still in contact
      break;
    case Cycle::Kind::BoreDwell:
      go(Move::Kind::Plunge, c.bottom, c.feed);
      wait();
      go(Move::Kind::Plunge, start, outFeed);
      break;
    case Cycle::Kind::FineBore:
      go(Move::Kind::Plunge, c.bottom, c.feed);
      wait();
      go(Move::Kind::Rapid, c.bottom, 0, c.shift);  // step off the wall so the way out leaves no mark
      go(Move::Kind::Rapid, start, 0, c.shift);
      go(Move::Kind::Rapid, start);
      break;
  }
  go(Move::Kind::Rapid, std::max(c.clearance, start));
  return out;
}

PathMeasure measure(const Toolpath& p, const FeedRates& f, const gp_Pnt* start) {
  PathMeasure pm;
  gp_Pnt pos = start ? *start : gp_Pnt();
  bool placed = start != nullptr;
  auto reach = [&](const gp_Pnt& q) {
    if (!pm.any) { pm.lo = pm.hi = q; pm.any = true; return; }
    pm.lo = gp_Pnt(std::min(pm.lo.X(), q.X()), std::min(pm.lo.Y(), q.Y()), std::min(pm.lo.Z(), q.Z()));
    pm.hi = gp_Pnt(std::max(pm.hi.X(), q.X()), std::max(pm.hi.Y(), q.Y()), std::max(pm.hi.Z(), q.Z()));
  };
  auto step = [&](const Move& m) {
    if (m.kind == Move::Kind::Dwell) { pm.dwellTime += m.value; pm.timeBy[m.kind] += m.value; return; }
    if (!isMotion(m.kind)) return;
    if (!placed) { pos = m.to; placed = true; reach(pos); return; }
    const double len = moveLength(pos, m), feed = feedOf(m, f);
    // A move with no feed to run at is counted for its length and not for
    // time: better a total that is plainly short than one that is infinite.
    const double time = feed > 0 ? len / feed * 60 : 0;
    if (m.kind == Move::Kind::Rapid) { pm.rapidLength += len; pm.rapidTime += time; }
    else { pm.feedLength += len; pm.feedTime += time; }
    pm.lengthBy[m.kind] += len;
    pm.timeBy[m.kind] += time;
    if (m.arc) {
      // An arc reaches furthest where it runs along an axis of its plane.
      const ArcShape a = arcOf(pos, m);
      for (int k = -8; k <= 8; ++k) {
        const double angle = k * kPi / 2;
        const double d = a.sweep >= 0 ? angle - a.a0 : a.a0 - angle;
        if (d > 0 && d < std::fabs(a.sweep)) reach(moveAt(pos, m, d / std::fabs(a.sweep)));
      }
    }
    reach(m.to);
    pos = m.to;
  };
  for (const Move& m : p.moves) {
    if (m.kind == Move::Kind::Cycle) {
      if (m.cycle < 0 || m.cycle >= int(p.cycles.size())) continue;
      for (const Move& part : expandCycle(p.cycles[std::size_t(m.cycle)])) step(part);
    } else step(m);
  }
  return pm;
}

Toolpath transformed(const Toolpath& p, const gp_Trsf& by) {
  Toolpath out;
  out.passes = p.passes;
  out.warnings = p.warnings;
  const gp_Vec z = gp_Vec(0, 0, 1).Transformed(by);
  const bool keepsZ = z.Z() > 1 - 1e-9;
  const double mirror = by.IsNegative() ? -1 : 1;
  gp_Pnt pos;                        // in the old toolpath
  bool placed = false;
  auto put = [&](const Move& m) {
    Move t = m;
    t.to = m.to.Transformed(by);
    t.centre = m.centre.Transformed(by);
    t.axis = gp_Vec(m.axis).Transformed(by).XYZ();
    if (m.arc) {
      // Where the axis its plane is square to goes decides what plane it is
      // in now and which way round it runs. An arc turned out of all three
      // planes is no longer one a machine can be told: it is written as
      // lines.
      const gp_Vec normal = (m.plane == ArcPlane::XY ? gp_Vec(0, 0, 1) : m.plane == ArcPlane::XZ ? gp_Vec(0, 1, 0) : gp_Vec(1, 0, 0)).Transformed(by);
      const double c[3] = {normal.X(), normal.Y(), normal.Z()};
      int along = -1;
      for (int k = 0; k < 3; ++k) if (std::fabs(c[k]) > 1 - 1e-9) along = k;
      if (along < 0) {
        const double len = placed ? moveLength(pos, m) : 0;
        const ArcShape a = arcOf(pos, m);
        const int n = std::max(1, int(std::ceil(std::fabs(a.sweep) / chordAngle(a.r, 0.005))));
        for (int k = 1; k <= n && len > 0; ++k) {
          Move piece = t;
          piece.arc = false;
          piece.to = moveAt(pos, m, double(k) / n).Transformed(by);
          out.moves.push_back(piece);
        }
        return;
      }
      t.plane = along == 2 ? ArcPlane::XY : along == 1 ? ArcPlane::XZ : ArcPlane::YZ;
      t.ccw = m.ccw == (c[along] * mirror > 0);
    }
    out.moves.push_back(t);
  };
  for (const Move& m : p.moves) {
    if (m.kind == Move::Kind::Cycle && m.cycle >= 0 && m.cycle < int(p.cycles.size())) {
      const Cycle& c = p.cycles[std::size_t(m.cycle)];
      if (keepsZ) {
        // Still upright: the cycle stays a cycle, moved.
        Cycle moved = c;
        moved.at = c.at.Transformed(by);
        const double lift = moved.at.Z() - c.at.Z();
        moved.clearance += lift;
        moved.bottom += lift;
        Move t = m;
        t.to = m.to.Transformed(by);
        t.cycle = int(out.cycles.size());
        out.cycles.push_back(moved);
        out.moves.push_back(t);
        pos = m.to;
        placed = true;
      } else {
        for (Move part : expandCycle(c)) {
          part.pass = m.pass;
          part.axis = m.axis;
          put(part);
          if (isMotion(part.kind)) { pos = part.to; placed = true; }
        }
      }
      continue;
    }
    put(m);
    if (isMotion(m.kind)) { pos = m.to; placed = true; }
  }
  return out;
}

// ---------------------------------------------------------------------- text

void putToolpath(text::Block& b, const Toolpath& p) {
  for (const Move& m : p.moves) {
    std::string v = moveKindName(m.kind);
    v += ' ' + numberText(m.to.X()) + ' ' + numberText(m.to.Y()) + ' ' + numberText(m.to.Z());
    if (m.arc)
      v += " a " + numberText(m.centre.X()) + ' ' + numberText(m.centre.Y()) + ' ' + numberText(m.centre.Z()) + ' ' +
           kPlaneNames[int(m.plane)] + (m.ccw ? " 1" : " 0");
    if (m.axis.X() != 0 || m.axis.Y() != 0 || m.axis.Z() != 1)
      v += " t " + numberText(m.axis.X()) + ' ' + numberText(m.axis.Y()) + ' ' + numberText(m.axis.Z());
    if (m.feed != 0) v += " f " + numberText(m.feed);
    if (m.value != 0) v += " v " + numberText(m.value);
    if (m.cycle != -1) v += " c " + std::to_string(m.cycle);
    if (m.pass != -1) v += " p " + std::to_string(m.pass);
    if (m.compensation != 0) v += " k " + std::to_string(m.compensation);
    if (!m.text.empty()) v += " s " + m.text;            // last: it runs to the end of the line
    b.set("m", v);
  }
  for (const PassNote& n : p.passes)
    b.set("pass", std::to_string(n.area) + (n.leadsOnLeft ? " 1" : " 0") + (n.leads ? " 1" : " 0") + (n.closed ? " 1" : " 0"));
  for (const Cycle& c : p.cycles) {
    text::Block& k = b.add("cycle");
    k.set("kind", kCycleNames[int(c.kind)]);
    k.set("at", std::vector<double>{c.at.X(), c.at.Y(), c.at.Z()});
    k.set("clearance", c.clearance);
    k.set("bottom", c.bottom);
    k.set("feed", c.feed);
    k.set("retractFeed", c.retractFeed);
    k.set("peck", c.peck);
    k.set("chipBreak", c.chipBreak);
    k.set("dwell", c.dwell);
    k.set("pitch", c.pitch);
    k.set("shift", c.shift);
  }
  for (const std::string& w : p.warnings) b.set("warning", w);
}

bool getToolpath(const text::Block& b, Toolpath& p, std::string* why) {
  Toolpath r;
  for (const auto& f : b.fields) {
    const std::string& v = f.second;
    if (f.first == "warning") { r.warnings.push_back(v); continue; }
    // Words parted by single blanks.
    std::size_t at = 0;
    auto word = [&]() {
      const std::size_t sp = v.find(' ', at);
      const std::string w = v.substr(at, sp == std::string::npos ? std::string::npos : sp - at);
      at = sp == std::string::npos ? v.size() : sp + 1;
      return w;
    };
    if (f.first == "pass") {
      PassNote n;
      n.area = int(numberOr(word()));
      n.leadsOnLeft = word() == "1";
      n.leads = word() == "1";
      n.closed = word() == "1";
      r.passes.push_back(n);
      continue;
    }
    if (f.first != "m") continue;
    Move m;
    const std::string kind = word();
    int found = -1;
    for (std::size_t k = 0; k < std::size(kMoveNames); ++k) if (kind == kMoveNames[k]) found = int(k);
    if (found < 0) return refuse(why, "Move not known: " + kind);
    m.kind = Move::Kind(found);
    const double x = numberOr(word()), y = numberOr(word()), z = numberOr(word());
    m.to = gp_Pnt(x, y, z);
    while (at < v.size()) {
      const std::string tag = word();
      if (tag == "a") {
        const double cx = numberOr(word()), cy = numberOr(word()), cz = numberOr(word());
        m.centre = gp_Pnt(cx, cy, cz);
        const std::string plane = word();
        m.plane = plane == "xz" ? ArcPlane::XZ : plane == "yz" ? ArcPlane::YZ : ArcPlane::XY;
        m.ccw = word() == "1";
        m.arc = true;
      } else if (tag == "t") {
        const double ax = numberOr(word()), ay = numberOr(word()), az = numberOr(word());
        m.axis = gp_XYZ(ax, ay, az);
      } else if (tag == "f") m.feed = numberOr(word());
      else if (tag == "v") m.value = numberOr(word());
      else if (tag == "c") m.cycle = int(numberOr(word()));
      else if (tag == "p") m.pass = int(numberOr(word()));
      else if (tag == "k") m.compensation = int(numberOr(word()));
      else if (tag == "s") { m.text = v.substr(at); at = v.size(); }
      else return refuse(why, "Move not readable");
    }
    r.moves.push_back(m);
  }
  for (const text::Block& k : b.blocks) {
    if (k.tag != "cycle") continue;
    Cycle c;
    const std::string kind = k.str("kind");
    int found = -1;
    for (std::size_t i = 0; i < std::size(kCycleNames); ++i) if (kind == kCycleNames[i]) found = int(i);
    if (found < 0) return refuse(why, "Cycle not known: " + kind);
    c.kind = Cycle::Kind(found);
    const std::vector<double> at = k.nums("at");
    if (at.size() == 3) c.at = gp_Pnt(at[0], at[1], at[2]);
    c.clearance = k.num("clearance");
    c.bottom = k.num("bottom");
    c.feed = k.num("feed");
    c.retractFeed = k.num("retractFeed");
    c.peck = k.num("peck");
    c.chipBreak = k.num("chipBreak");
    c.dwell = k.num("dwell");
    c.pitch = k.num("pitch");
    c.shift = k.num("shift");
    r.cycles.push_back(c);
  }
  p = std::move(r);
  return true;
}

std::string writeToolpath(const Toolpath& p) {
  text::Block b;
  b.tag = "toolpath";
  putToolpath(b, p);
  return text::write(b);
}
bool readToolpath(const std::string& textIn, Toolpath& out, std::string* why) {
  text::Block b;
  if (!text::read(textIn, b, why)) return false;
  if (b.tag != "toolpath") return refuse(why, "Not a toolpath");
  return getToolpath(b, out, why);
}

// -------------------------------------------------------------------- passes

std::vector<double> depthLevels(double top, double bottom, const DepthSettings& s) {
  std::vector<double> levels;
  const double depth = top - bottom;
  if (depth <= kSame) { levels.push_back(bottom); return levels; }
  // The finishing steps are measured up from the bottom; roughing has what
  // is above them.
  int finishing = 0;
  if (s.finishingSteps > 0 && s.finishingStepdown > 0)
    finishing = std::min(s.finishingSteps, int(std::floor(depth / s.finishingStepdown + 1e-9)));
  const double roughBottom = bottom + finishing * s.finishingStepdown, rough = top - roughBottom;
  if (rough > kSame) {
    if (s.maxStepdown <= 0) levels.push_back(roughBottom);
    else {
      const int n = std::max(1, int(std::ceil(rough / s.maxStepdown - 1e-9)));
      for (int k = 1; k < n; ++k) levels.push_back(s.even ? top - rough * k / n : top - s.maxStepdown * k);
      levels.push_back(roughBottom);
    }
  }
  for (int k = finishing - 1; k >= 0; --k) levels.push_back(bottom + k * s.finishingStepdown);
  return levels;
}

double taperOffset(double top, double z, double angle) { return (top - z) * std::tan(angle * kDeg); }

double stockOnSlope(double radial, double axial, double slope) {
  const double s = std::sin(slope * kDeg), c = std::cos(slope * kDeg);
  return radial * s * s + axial * c * c;
}

std::vector<SidePass> sidePasses(int roughing, double roughStepover, int finishing, double finishStepover, bool repeat) {
  std::vector<SidePass> out;
  const double left = std::max(0, finishing) * finishStepover;      // what roughing leaves for finishing
  for (int k = roughing - 1; k >= 0; --k) out.push_back({left + k * roughStepover, false, false});
  for (int k = finishing - 1; k >= 0; --k) out.push_back({k * finishStepover, true, false});
  if (repeat && !out.empty()) out.push_back({0, true, true});
  return out;
}

bool materialOnRight(CutDirection d, bool clockwiseSpindle) {
  // A clockwise cutter's teeth run backward along its right side: with the
  // material there they cut from thick to thin, which is climbing.
  const bool climb = d != CutDirection::Conventional;
  return climb == clockwiseSpindle;
}

Contour directed(const Contour& closed, bool around, bool materialRight) {
  // Going clockwise keeps what is inside the loop on the right.
  const bool wantCcw = around != materialRight;
  return (signedArea(closed) > 0) == wantCcw ? closed : reversed(closed);
}

// ------------------------------------------------------------------- linking

namespace {

// A piece of a lead: a line or an arc in space.
struct Seg {
  gp_Pnt from, to;
  bool   arc = false;
  gp_Pnt centre;
  ArcPlane plane = ArcPlane::XY;
  bool   ccw = true;
};
struct LeadPath {
  std::vector<Seg> segs;           // from `start` to the pass
  gp_Pnt start;
  double dx = 0, dy = 0;           // the way the tool is travelling as it sets off
};

// The way onto a pass at P, where the pass sets off in the direction (tx, ty).
LeadPath leadTo(const gp_Pnt& P, double tx, double ty, bool left, const Lead& lead, double tol) {
  LeadPath g;
  g.start = P;
  g.dx = tx; g.dy = ty;
  if (!lead.on || std::hypot(tx, ty) < 0.5) return g;
  const double nx = left ? -ty : ty, ny = left ? tx : -tx;       // toward the side the lead comes from
  const double sweep = lead.sweep * kDeg;
  if (lead.radius > kSame && sweep > 1e-9) {
    // The arc that meets the cut tangent: its centre a radius to the side,
    // its start that far back round it.
    const gp_Pnt C(P.X() + nx * lead.radius, P.Y() + ny * lead.radius, P.Z());
    const double back = left ? -sweep : sweep;
    const double rx = P.X() - C.X(), ry = P.Y() - C.Y();
    const gp_Pnt A(C.X() + rx * std::cos(back) - ry * std::sin(back), C.Y() + rx * std::sin(back) + ry * std::cos(back), P.Z());
    Seg arc;
    arc.from = A; arc.to = P; arc.arc = true; arc.centre = C; arc.ccw = left;
    g.segs.push_back(arc);
    g.start = A;
    const double ax = (A.X() - C.X()) / lead.radius, ay = (A.Y() - C.Y()) / lead.radius;
    g.dx = left ? -ay : ay;
    g.dy = left ? ax : -ax;
    if (lead.linear > kSame) {
      Seg line;
      line.to = A;
      if (lead.perpendicular) {
        line.from = gp_Pnt(A.X() - ax * lead.linear, A.Y() - ay * lead.linear, P.Z());   // from the centre's side
        g.dx = ax; g.dy = ay;
      } else {
        line.from = gp_Pnt(A.X() - g.dx * lead.linear, A.Y() - g.dy * lead.linear, P.Z());
      }
      g.segs.insert(g.segs.begin(), line);
      g.start = line.from;
    }
  } else if (lead.linear > kSame) {
    Seg line;
    line.to = P;
    if (lead.perpendicular) {
      line.from = gp_Pnt(P.X() + nx * lead.linear, P.Y() + ny * lead.linear, P.Z());
      g.dx = -nx; g.dy = -ny;
    } else {
      line.from = gp_Pnt(P.X() - tx * lead.linear, P.Y() - ty * lead.linear, P.Z());
    }
    g.segs.push_back(line);
    g.start = line.from;
  }
  if (lead.verticalRadius > kSame) {
    // A quarter turn down onto the start of all that, in the upright plane
    // the tool is travelling in.
    const double v = lead.verticalRadius;
    const gp_Pnt end = g.start, C(end.X(), end.Y(), end.Z() + v);
    auto on = [&](double phi) {
      return gp_Pnt(C.X() - v * g.dx * std::cos(phi), C.Y() - v * g.dy * std::cos(phi), C.Z() - v * std::sin(phi));
    };
    const gp_Pnt B = on(0);
    std::vector<Seg> down;
    const bool alongX = std::fabs(g.dx) > 1 - 1e-9, alongY = std::fabs(g.dy) > 1 - 1e-9;
    if (alongX || alongY) {
      Seg arc;
      arc.from = B; arc.to = end; arc.arc = true; arc.centre = C;
      arc.plane = alongX ? ArcPlane::XZ : ArcPlane::YZ;
      arc.ccw = turnsCcw(B, on(kPi / 4), end, C, arc.plane);
      down.push_back(arc);
    } else {
      // Not in a plane a machine can be told an arc in: lines, near enough.
      const int n = std::max(2, int(std::ceil(kPi / 2 / chordAngle(v, tol))));
      gp_Pnt last = B;
      for (int k = 1; k <= n; ++k) {
        Seg line;
        line.from = last;
        line.to = k == n ? end : on(kPi / 2 * k / n);
        last = line.to;
        down.push_back(line);
      }
    }
    g.segs.insert(g.segs.begin(), down.begin(), down.end());
    g.start = B;
  }
  return g;
}

// The same pieces walked the other way.
std::vector<Seg> backward(const std::vector<Seg>& segs) {
  std::vector<Seg> out(segs.rbegin(), segs.rend());
  for (Seg& s : out) { std::swap(s.from, s.to); s.ccw = !s.ccw; }
  return out;
}

// Writes moves one after another, knowing where the tool is.
struct Writer {
  Toolpath& out;
  gp_Pnt pos;
  bool placed = false;
  int  pass = -1;
  int  compensation = 0;
  explicit Writer(Toolpath& into) : out(into) {}

  void line(Move::Kind k, const gp_Pnt& to, double feed = 0) {
    if (placed && pos.Distance(to) < kSame) return;
    Move m;
    m.kind = k; m.to = to; m.feed = feed; m.pass = pass; m.compensation = compensation;
    out.moves.push_back(m);
    pos = to;
    placed = true;
  }
  void arc(Move::Kind k, const gp_Pnt& to, const gp_Pnt& centre, ArcPlane plane, bool ccw, double feed = 0) {
    Move m;
    m.kind = k; m.to = to; m.feed = feed; m.pass = pass; m.compensation = compensation;
    m.arc = true; m.centre = centre; m.plane = plane; m.ccw = ccw;
    out.moves.push_back(m);
    pos = to;
    placed = true;
  }
  void seg(Move::Kind k, const Seg& s, double feed = 0) {
    if (s.arc) arc(k, s.to, s.centre, s.plane, s.ccw, feed);
    else line(k, s.to, feed);
  }
  void span(Move::Kind k, const Span& s, double feed = 0) {
    if (s.arc) arc(k, s.to, gp_Pnt(s.cx, s.cy, s.to.Z()), ArcPlane::XY, s.ccw, feed);
    else line(k, s.to, feed);
  }
};

// Along a pass from one distance to another, a height above it that falls
// evenly from hFrom to hTo: one leg of a ramp that follows the pass.
void rampAlong(Writer& w, const Contour& path, double from, double to, double hFrom, double hTo) {
  const Contour part = partOf(path, from, to);
  const double total = lengthOf(part);
  double done = 0;
  for (Span s : part.spans) {
    const double len = lengthOf(s);
    const double h0 = hFrom + (hTo - hFrom) * (total > 0 ? done / total : 0);
    done += len;
    const double h1 = hFrom + (hTo - hFrom) * (total > 0 ? done / total : 1);
    s.from.SetZ(s.from.Z() + h0);
    s.to.SetZ(s.to.Z() + h1);
    if (!w.placed || w.pos.Distance(s.from) > kSame) w.line(Move::Kind::Ramp, s.from);
    w.span(Move::Kind::Ramp, s);
  }
}

double startZ(const Pass& p) { return p.path.spans.front().from.Z(); }
double lowestZ(const Pass& p) {
  double z = std::numeric_limits<double>::infinity();
  for (const Span& s : p.path.spans) z = std::min(z, std::min(s.from.Z(), s.to.Z()));
  return z;
}

std::vector<Pass> ordered(const std::vector<Pass>& in, const LinkSettings& s) {
  std::vector<Pass> out = in;
  auto higher = [](const Pass& a, const Pass& b) { return startZ(a) > startZ(b) + kSame; };
  if (s.order == PassOrder::ByDepth) std::stable_sort(out.begin(), out.end(), higher);
  else if (s.order == PassOrder::ByArea)
    std::stable_sort(out.begin(), out.end(), [&](const Pass& a, const Pass& b) {
      return a.area != b.area ? a.area < b.area : higher(a, b);
    });
  if (s.nearestNext && s.order != PassOrder::AsGiven) {
    // Among passes the order treats alike -- one level, and for "by area"
    // one area -- the one that starts nearest where the last ended.
    auto alike = [&](const Pass& a, const Pass& b) {
      return std::fabs(startZ(a) - startZ(b)) <= kSame && (s.order != PassOrder::ByArea || a.area == b.area);
    };
    for (std::size_t i = 0; i < out.size();) {
      std::size_t j = i + 1;
      while (j < out.size() && alike(out[i], out[j])) ++j;
      for (std::size_t k = i == 0 ? 1 : i; k < j; ++k) {
        const gp_Pnt at = out[k - 1].path.spans.back().to;
        std::size_t best = k;
        double bestD = std::numeric_limits<double>::infinity();
        for (std::size_t c = k; c < j; ++c) {
          const double d = at.Distance(out[c].path.spans.front().from);
          if (d < bestD - kSame) { bestD = d; best = c; }
        }
        std::rotate(out.begin() + std::ptrdiff_t(k), out.begin() + std::ptrdiff_t(best), out.begin() + std::ptrdiff_t(best) + 1);
      }
      i = j;
    }
  }
  if (s.bothWays) {
    int open = 0;
    for (Pass& p : out) {
      if (p.path.closed) continue;
      if (open++ % 2 == 1) { p.path = reversed(p.path); p.leadsOnLeft = !p.leadsOnLeft; }
    }
  }
  return out;
}

}  // namespace

bool link(const std::vector<Pass>& passesIn, const LinkSettings& s, Toolpath& out, std::string* why) {
  Toolpath tp;
  for (const Pass& p : passesIn)
    if (p.path.empty()) return refuse(why, "A pass with nothing in it");
  const bool sloped = s.ramp == RampKind::Helix || s.ramp == RampKind::ZigZag || s.ramp == RampKind::Profile;
  if (sloped && !(s.rampAngle > 0 && s.rampAngle < 90)) return refuse(why, "Ramp angle out of range");
  if ((s.ramp == RampKind::Helix || s.ramp == RampKind::ZigZag) && !(s.rampDiameter > 0)) return refuse(why, "Ramp needs a diameter");
  if (s.ramp == RampKind::Predrill && s.predrill.empty()) return refuse(why, "No predrilled positions");
  const HeightValues& h = s.heights;
  const std::vector<Pass> passes = ordered(passesIn, s);
  Writer w(tp);
  std::map<int, double> cutTo;       // for each area, how low it has been cut so far
  gp_Pnt X;                          // where the last pass left the tool
  for (std::size_t i = 0; i < passes.size(); ++i) {
    Pass pass = passes[i];
    if (pass.path.closed && !s.entry.empty()) {
      // Start at the point of the pass nearest any entry position.
      gp_Pnt best = s.entry.front();
      double bestD = std::numeric_limits<double>::infinity();
      for (const gp_Pnt& e : s.entry)
        for (const Span& sp : pass.path.spans) {
          double d = 0;
          nearestOn(sp, e.X(), e.Y(), d);
          if (d < bestD - kSame) { bestD = d; best = e; }
        }
      pass.path = startedAt(pass.path, best);
    }
    PassNote note;
    note.area = pass.area; note.leadsOnLeft = pass.leadsOnLeft; note.leads = pass.leads; note.closed = pass.path.closed;
    tp.passes.push_back(note);
    const Span& first = pass.path.spans.front();
    const Span& last = pass.path.spans.back();
    const gp_Pnt S = first.from, E = last.to;
    double tx = 0, ty = 0, ex = 0, ey = 0;
    directionAt(first, 0, tx, ty);
    directionAt(last, 1, ex, ey);
    // A ramp that runs along the pass arrives on the pass itself: there is
    // no lead-in for it to arrive at.
    const bool onPath = s.ramp == RampKind::ZigZag || s.ramp == RampKind::Profile;
    LeadPath in;
    in.start = S; in.dx = tx; in.dy = ty;
    if (pass.leads && !onPath) in = leadTo(S, tx, ty, pass.leadsOnLeft, s.leadIn, s.tolerance);
    LeadPath away;
    away.start = E;
    if (pass.leads) away = leadTo(E, -ex, -ey, !pass.leadsOnLeft, s.leadOut, s.tolerance);
    const gp_Pnt Ls = in.start;

    // How the tool gets here decides how high the ramp can start.
    const RetractPolicy policy = pass.retract >= 0 && pass.retract <= int(RetractPolicy::Shortest) ? RetractPolicy(pass.retract) : s.retract;
    const bool firstPass = i == 0;
    const bool stayDown = !firstPass && s.keepDown && std::hypot(Ls.X() - X.X(), Ls.Y() - X.Y()) <= s.maxStayDown + kSame;
    const auto known = cutTo.find(pass.area);
    const double above = (known != cutTo.end() ? std::min(known->second, h.top) : h.top) + s.rampClearance;
    double rampFrom = sloped ? std::max(Ls.Z(), h.feedOff ? above : std::min(above, h.feed)) : Ls.Z();
    double travel = h.retract, linkZ = 0;
    if (stayDown) {
      linkZ = std::max(X.Z(), Ls.Z()) + s.liftHeight;
      rampFrom = std::min(rampFrom, linkZ);
    } else if (!firstPass && policy == RetractPolicy::Minimum) {
      const double standing = s.highest ? s.highest(X, Ls) : h.top;
      travel = std::min(h.retract, std::max(standing, std::max(X.Z(), Ls.Z())) + s.safeDistance);
      rampFrom = std::min(rampFrom, travel);
    }
    const double drop = rampFrom - Ls.Z();

    // The ramp, drawn on scratch first: where it begins is where the tool
    // has to be brought.
    Toolpath scratch;
    Writer ramp(scratch);
    gp_Pnt begin = Ls;
    if (s.ramp == RampKind::Predrill) {
      gp_Pnt hole = s.predrill.front();
      double bestD = std::numeric_limits<double>::infinity();
      for (const gp_Pnt& p : s.predrill) {
        const double d = std::hypot(p.X() - Ls.X(), p.Y() - Ls.Y());
        if (d < bestD - kSame) { bestD = d; hole = p; }
      }
      begin = gp_Pnt(hole.X(), hole.Y(), Ls.Z());
      ramp.pos = begin; ramp.placed = true;
      ramp.line(Move::Kind::Link, Ls);
    } else if (s.ramp == RampKind::Helix && drop > kSame && std::hypot(in.dx, in.dy) > 0.5) {
      // Round a circle beside where the tool is to arrive, so that it comes
      // off the helix already going the right way.
      const double r = s.rampDiameter / 2;
      const double nx = pass.leadsOnLeft ? -in.dy : in.dy, ny = pass.leadsOnLeft ? in.dx : -in.dx;
      const gp_Pnt C(Ls.X() + nx * r, Ls.Y() + ny * r, Ls.Z());
      const double way = pass.leadsOnLeft ? 1 : -1;
      double perRadian = r * std::tan(s.rampAngle * kDeg);
      if (s.maxRampStepdown > 0) perRadian = std::min(perRadian, s.maxRampStepdown / kTwoPi);
      const double total = drop / perRadian;
      const double endAngle = std::atan2(Ls.Y() - C.Y(), Ls.X() - C.X());
      double angle = endAngle - way * total, z = rampFrom;
      begin = gp_Pnt(C.X() + r * std::cos(angle), C.Y() + r * std::sin(angle), z);
      ramp.pos = begin; ramp.placed = true;
      const int turns = int(std::floor(total / kTwoPi + 1e-9));
      const double part = total - turns * kTwoPi;
      if (part > 1e-9) {
        angle += way * part;
        z -= part * perRadian;
        ramp.arc(Move::Kind::Ramp, gp_Pnt(C.X() + r * std::cos(angle), C.Y() + r * std::sin(angle), z), gp_Pnt(C.X(), C.Y(), z), ArcPlane::XY, way > 0);
      }
      for (int t = 0; t < turns; ++t) {
        z = t + 1 == turns ? Ls.Z() : z - kTwoPi * perRadian;
        ramp.arc(Move::Kind::Ramp, gp_Pnt(ramp.pos.X(), ramp.pos.Y(), z), gp_Pnt(C.X(), C.Y(), z), ArcPlane::XY, way > 0);
      }
      ramp.line(Move::Kind::Ramp, Ls);          // closes any rounding left over; nothing when there is none
    } else if (onPath && drop > kSame) {
      const double length = lengthOf(pass.path);
      const double along = drop / std::tan(s.rampAngle * kDeg);        // how far it must travel to come down that much
      if (length <= kSame) return refuse(why, "A pass too short to ramp along");
      if (s.ramp == RampKind::Profile && pass.path.closed) {
        // Forward round the pass, as many times as it takes, ending at its start.
        const double laps = std::floor(along / length + 1e-9), part = along - laps * length;
        double height = drop;
        ramp.placed = false;
        if (part > kSame) {
          const double after = height - drop * part / along;
          rampAlong(ramp, pass.path, length - part, length, height, after);
          height = after;
        }
        for (int l = 0; l < int(laps); ++l) {
          const double after = l + 1 == int(laps) ? 0 : height - drop * length / along;
          rampAlong(ramp, pass.path, 0, length, height, after);
          height = after;
        }
      } else {
        // To and fro over a stretch of the pass, the last leg coming back to
        // its start.
        const double leg = s.ramp == RampKind::ZigZag ? std::min(s.rampDiameter, length) : length;
        const int legs = int(std::floor(along / leg + 1e-9));
        const double part = along - legs * leg;
        double height = drop;
        ramp.placed = false;
        if (part > kSame) {
          const double after = height - drop * part / along;
          // An odd number of whole legs starts from the far end, so the
          // part before them ends there; an even number starts from here.
          if (legs % 2 == 1) rampAlong(ramp, pass.path, leg - part, leg, height, after);
          else rampAlong(ramp, pass.path, part, 0, height, after);
          height = after;
        }
        for (int l = legs; l >= 1; --l) {
          const double after = l == 1 ? 0 : height - drop * leg / along;
          if (l % 2 == 1) rampAlong(ramp, pass.path, leg, 0, height, after);
          else rampAlong(ramp, pass.path, 0, leg, height, after);
          height = after;
        }
      }
      // rampAlong's first move takes the tool to where the ramp begins.
      if (!scratch.moves.empty()) {
        begin = scratch.moves.front().to;
        scratch.moves.erase(scratch.moves.begin());
      }
    }

    // The hop here.
    w.pass = int(i);
    if (firstPass) {
      w.line(Move::Kind::Rapid, gp_Pnt(begin.X(), begin.Y(), h.clearance));
    } else if (stayDown) {
      w.line(Move::Kind::Link, gp_Pnt(X.X(), X.Y(), linkZ));
      w.line(Move::Kind::Link, gp_Pnt(begin.X(), begin.Y(), linkZ));
    } else if (policy == RetractPolicy::Shortest) {
      const double arrive = sloped ? begin.Z() : begin.Z() + s.safeDistance;
      w.line(Move::Kind::Rapid, gp_Pnt(begin.X(), begin.Y(), arrive));
    } else {
      w.line(s.rapidRetract ? Move::Kind::Rapid : Move::Kind::LeadOut, gp_Pnt(X.X(), X.Y(), travel));
      w.line(Move::Kind::Rapid, gp_Pnt(begin.X(), begin.Y(), travel));
    }
    if (firstPass || (!stayDown && policy != RetractPolicy::Shortest)) {
      // Down at rapid as far as the feed height, and no further.
      const double to = h.feedOff ? begin.Z() : std::max(begin.Z(), std::min(w.pos.Z(), h.feed));
      w.line(Move::Kind::Rapid, gp_Pnt(begin.X(), begin.Y(), to));
    }
    w.line(Move::Kind::Plunge, begin);
    for (Move m : scratch.moves) {
      m.pass = int(i);
      tp.moves.push_back(m);
      w.pos = m.to;
    }
    w.compensation = pass.compensation;
    for (const Seg& seg : in.segs) w.seg(Move::Kind::LeadIn, seg);
    for (const Span& sp : pass.path.spans) w.span(Move::Kind::Cut, sp, pass.feed);
    for (const Seg& seg : backward(away.segs)) w.seg(Move::Kind::LeadOut, seg);
    w.compensation = 0;
    X = w.pos;
    const double low = lowestZ(pass);
    cutTo[pass.area] = known != cutTo.end() ? std::min(known->second, low) : low;
  }
  if (w.placed) {
    w.line(s.rapidRetract ? Move::Kind::Rapid : Move::Kind::LeadOut, gp_Pnt(X.X(), X.Y(), h.retract));
    w.pass = -1;
    w.line(Move::Kind::Rapid, gp_Pnt(X.X(), X.Y(), h.clearance));
  }
  out = std::move(tp);
  return true;
}

Toolpath withHighFeed(const Toolpath& p, HighFeedMode mode, double highFeed) {
  Toolpath out = p;
  if (mode == HighFeedMode::Rapids) return out;
  gp_Pnt pos;
  bool placed = false;
  for (Move& m : out.moves) {
    if (!isMotion(m.kind)) continue;
    if (m.kind == Move::Kind::Rapid) {
      // Where it starts from is unknown for the very first move, so it
      // cannot be said to be along an axis: only "never rapid" changes it.
      const double dx = placed ? std::fabs(m.to.X() - pos.X()) : 1, dy = placed ? std::fabs(m.to.Y() - pos.Y()) : 1,
                   dz = placed ? std::fabs(m.to.Z() - pos.Z()) : 1;
      const bool axial = dx < kSame && dy < kSame, radial = dz < kSame;
      const int axes = (dx >= kSame) + (dy >= kSame) + (dz >= kSame);
      bool keep = false;
      switch (mode) {
        case HighFeedMode::Rapids: keep = true; break;
        case HighFeedMode::AxialAndRadial: keep = axial || radial; break;
        case HighFeedMode::Axial: keep = axial; break;
        case HighFeedMode::Radial: keep = radial; break;
        case HighFeedMode::SingleAxis: keep = axes <= 1; break;
        case HighFeedMode::Never: keep = false; break;
      }
      if (!placed && mode != HighFeedMode::Never) keep = true;
      if (!keep) { m.kind = Move::Kind::Link; m.feed = highFeed; }
    }
    pos = m.to;
    placed = true;
  }
  return out;
}

namespace {

// The way a move is heading, in plan, at its start or its end.
bool heading(const gp_Pnt& from, const Move& m, bool atEnd, double& dx, double& dy) {
  if (m.arc) {
    if (m.plane != ArcPlane::XY) return false;
    const ArcShape a = arcOf(from, m);
    const double angle = a.a0 + (atEnd ? a.sweep : 0), way = a.sweep >= 0 ? 1 : -1;
    dx = -way * std::sin(angle);
    dy = way * std::cos(angle);
    return true;
  }
  dx = m.to.X() - from.X();
  dy = m.to.Y() - from.Y();
  const double len = std::hypot(dx, dy);
  if (len < kSame) return false;
  dx /= len; dy /= len;
  return true;
}

}  // namespace

Toolpath slowedAtCorners(const Toolpath& p, const FeedOptimisation& f) {
  Toolpath out = p;
  out.moves.clear();
  if (!(f.reducedFeed > 0)) { out.moves = p.moves; return out; }
  gp_Pnt pos;
  bool placed = false;
  for (std::size_t i = 0; i < p.moves.size(); ++i) {
    const Move& m = p.moves[i];
    if (!isMotion(m.kind)) { out.moves.push_back(m); continue; }
    const gp_Pnt from = pos;
    const bool had = placed;
    pos = m.to;
    placed = true;
    if (m.kind != Move::Kind::Cut || !had) { out.moves.push_back(m); continue; }
    if (m.arc && m.plane == ArcPlane::XY && arcOf(from, m).r < f.reducedRadius) {
      Move slow = m;
      slow.feed = f.reducedFeed;
      out.moves.push_back(slow);
      continue;
    }
    // Is the next cut of this pass round a corner sharp enough?
    bool corner = false;
    if (i + 1 < p.moves.size() && p.moves[i + 1].kind == Move::Kind::Cut && p.moves[i + 1].pass == m.pass) {
      double ax = 0, ay = 0, bx = 0, by = 0;
      if (heading(from, m, true, ax, ay) && heading(m.to, p.moves[i + 1], false, bx, by)) {
        const double cross = ax * by - ay * bx, turn = std::atan2(cross, ax * bx + ay * by) / kDeg;
        // An inside corner of the part is one the path turns away from the
        // material at.
        const bool inner = f.materialRight ? cross > 0 : cross < 0;
        corner = std::fabs(turn) > f.maxDirectionChange && (!f.innerOnly || inner);
      }
    }
    const double len = moveLength(from, m);
    if (!corner || len <= kSame) { out.moves.push_back(m); continue; }
    if (f.reducedDistance <= 0 || len <= f.reducedDistance + kSame) {
      Move slow = m;
      slow.feed = f.reducedFeed;
      out.moves.push_back(slow);
      continue;
    }
    Move fast = m, slow = m;
    fast.to = moveAt(from, m, 1 - f.reducedDistance / len);
    slow.feed = f.reducedFeed;
    out.moves.push_back(fast);
    out.moves.push_back(slow);
  }
  return out;
}

}  // namespace fc::cam
