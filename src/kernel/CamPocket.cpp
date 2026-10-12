// Clearing flat areas: the pocket strategy (rings that follow the walls) and
// steady-load clearing (a path that never bites wider than it is told).

#include "CamMill2D.hpp"
#include "CamMill2DParts.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace fc::cam {

using namespace m2d;

namespace {

const double kInf = std::numeric_limits<double>::infinity();

Span lineSpan(const gp_Pnt& a, const gp_Pnt& b) {
  Span s;
  s.from = a; s.to = b;
  return s;
}

void append(Contour& to, const Contour& more) { to.spans.insert(to.spans.end(), more.spans.begin(), more.spans.end()); }

gp_Pnt endOf(const Contour& c) { return c.spans.back().to; }
gp_Pnt startOf(const Contour& c) { return c.spans.front().from; }

// A closed ring with its inside corners eased to a radius, where that leaves
// one ring; as it was where it does not.
Contour eased(const Contour& ring, double radius, double tolerance) {
  if (radius <= 1e-9) return ring;
  const std::vector<Contour> in = offsetContour(ring, radius, CornerStyle::Round, tolerance);
  if (in.size() != 1) return ring;
  const std::vector<Contour> back = offsetContour(in.front(), -radius, CornerStyle::Round, tolerance);
  return back.size() == 1 ? back.front() : ring;
}

}  // namespace

// ==================================================================== pocket

bool pocketPasses(const Region& areaIn, double z, const PocketSettings& s, PocketPasses& out, std::string* why) {
  auto refuse = [&](const char* reason) { if (why) *why = reason; return false; };
  const Region area = regionOf(areaIn.loops);
  if (area.loops.empty()) return refuse("No pocket");
  if (s.stepover <= 0 || s.toolRadius <= 0) return refuse("No stepover");
  const bool materialRight = materialOnRight(s.direction, s.clockwiseSpindle);
  const double tol = std::max(s.tolerance, 1e-6);
  const double wall = s.toolRadius + s.radialStock;
  const double allowance = std::max(0, s.finishingPasses) * s.finishingStepover;
  // The rings, as drawn, have the pocket's inside on their left and what is
  // still to cut -- cutting from the inside out -- on their right.
  auto turnedFor = [&](const Contour& c) { return materialRight ? c : reversed(c); };

  // With rest machining, only where the tool reaches what the earlier
  // cutter could not.
  Region left;
  if (s.rest) {
    left = unreachedBy(area, s.restDiameter, tol);
    if (left.loops.empty()) return true;
  }
  auto touchesRest = [&](const gp_Pnt& p) {
    return inside(left, p.X(), p.Y()) || distanceTo(left, p.X(), p.Y()) < s.toolRadius - 1e-6;
  };

  bool fell = false;
  const std::vector<Ring> rings = clearingRings(area, wall + allowance, s.stepover, s.toolRadius, tol, &fell);
  out.fellBack = out.fellBack || fell;
  const double ease = std::max(s.minimumRadius, s.smoothing / 0.414);       // the radius that takes that much off a square corner
  Pass run;
  int lastRing = -1;
  auto flush = [&]() {
    if (!run.path.spans.empty()) out.roughing.push_back(run);
    run = Pass();
    lastRing = -1;
  };
  for (int i : insideOut(rings)) {
    const Ring& ring = rings[std::size_t(i)];
    Contour path = turnedFor(atHeight(eased(ring.path, ease, tol), z));
    if (s.rest) {
      flush();
      for (const Contour& part : clipped(path, touchesRest, std::max(4 * tol, s.toolRadius / 8), tol)) {
        Pass p;
        p.path = part;
        p.leads = false;
        p.leadsOnLeft = materialRight;
        out.roughing.push_back(p);
      }
      continue;
    }
    // A ring lying against the last one cut is reached by the shortest
    // straight to it, which stays in the band between the two; anything else
    // is a new pass, with its own way down.
    const bool follows = s.spiral && lastRing >= 0 && rings[std::size_t(lastRing)].parent == i;
    if (!follows) flush();
    if (follows) {
      const gp_Pnt at = endOf(run.path);
      path = startedAt(path, at);
      if (at.Distance(startOf(path)) > 1e-9) run.path.spans.push_back(lineSpan(at, startOf(path)));
      append(run.path, path);
      run.path.closed = false;
    } else {
      // Begun in the middle of its longest side: where there is most room
      // beside it for the way down.
      std::size_t longest = 0;
      for (std::size_t k = 1; k < path.spans.size(); ++k)
        if (lengthOf(path.spans[k]) > lengthOf(path.spans[longest]) + 1e-9) longest = k;
      if (path.closed && path.spans.size() > 1) path = startedAt(path, pointAt(path.spans[longest], 0.5));
      run.path = path;
      run.leads = false;
      run.leadsOnLeft = materialRight;
    }
    lastRing = i;
  }
  flush();

  // Along the walls with the side of the tool, the last pass at size.
  for (const SidePass& side : sidePasses(0, 0, s.finishingPasses, s.finishingStepover, s.repeatFinish)) {
    std::vector<Contour> loops;
    offsetRegion(area, wall + side.offset, CornerStyle::Round, tol, loops);
    for (const Contour& loop : loops) {
      std::vector<Contour> parts{turnedFor(atHeight(eased(loop, s.minimumRadius, tol), z))};
      if (s.rest) parts = clipped(parts.front(), touchesRest, std::max(4 * tol, s.toolRadius / 8), tol);
      for (Contour q : parts) {
        if (q.closed && s.overlap > 1e-9) {
          append(q, partOf(q, 0, std::min(s.overlap, lengthOf(q))));
          q.closed = false;
        }
        Pass p;
        p.path = q;
        p.feed = s.finishFeed;
        p.leadsOnLeft = materialRight;
        out.finishing.push_back(p);
      }
    }
  }
  return true;
}

// ====================================================== steady-load clearing

double contactAngle(double load, double toolRadius) {
  if (toolRadius <= 0) return 0;
  return std::acos(std::clamp(1 - load / toolRadius, -1.0, 1.0)) / kDeg;
}

namespace {

// The stock seen from above, a cell at a time: 1 where there is still
// material.
struct Bitmap {
  double x0 = 0, y0 = 0, h = 1;
  int nx = 0, ny = 0;
  std::vector<unsigned char> mat;
  void size(double xl, double yl, double xh, double yh, double cell) {
    h = cell; x0 = xl; y0 = yl;
    nx = std::max(1, int(std::ceil((xh - xl) / h)));
    ny = std::max(1, int(std::ceil((yh - yl) / h)));
    mat.assign(std::size_t(nx) * std::size_t(ny), 0);
  }
  double cx(int i) const { return x0 + (i + 0.5) * h; }
  double cy(int j) const { return y0 + (j + 0.5) * h; }
  bool at(double x, double y) const {
    const int i = int(std::floor((x - x0) / h)), j = int(std::floor((y - y0) / h));
    return i >= 0 && j >= 0 && i < nx && j < ny && mat[std::size_t(j) * std::size_t(nx) + std::size_t(i)] != 0;
  }
  // Is there material within `radius` of a point? And: all of it taken away.
  template <class Each> bool within(double x, double y, double radius, Each each) {
    const int j0 = std::max(0, int(std::floor((y - radius - y0) / h))), j1 = std::min(ny - 1, int(std::floor((y + radius - y0) / h)));
    for (int j = j0; j <= j1; ++j) {
      const double dy = cy(j) - y, span2 = radius * radius - dy * dy;
      if (span2 < 0) continue;
      const double span = std::sqrt(span2);
      const int i0 = std::max(0, int(std::ceil((x - span - x0) / h - 0.5))), i1 = std::min(nx - 1, int(std::floor((x + span - x0) / h - 0.5)));
      for (int i = i0; i <= i1; ++i)
        if (each(mat[std::size_t(j) * std::size_t(nx) + std::size_t(i)])) return true;
    }
    return false;
  }
  bool any(double x, double y, double radius) {
    return within(x, y, radius, [](unsigned char& c) { return c != 0; });
  }
  void clear(double x, double y, double radius) {
    within(x, y, radius, [](unsigned char& c) { c = 0; return false; });
  }
  // The angle of a tool's leading edge that is against material, in
  // degrees: tried just outside the edge, where the stock has not yet been
  // taken by the tool standing here.
  double leading(double x, double y, double hx, double hy, double radius) const {
    const int n = 72;
    const double base = std::atan2(hy, hx), reach = radius + 0.5 * h;
    int hit = 0;
    for (int k = 0; k < n; ++k) {
      const double a = base - kPi / 2 + kPi * (k + 0.5) / n;
      if (at(x + reach * std::cos(a), y + reach * std::sin(a))) ++hit;
    }
    return 180.0 * hit / n;
  }
};

void boxOf(const Region& r, double& xl, double& yl, double& xh, double& yh) {
  xl = yl = kInf; xh = yh = -kInf;
  for (const Contour& c : r.loops)
    for (const gp_Pnt& p : flatten(c, 0.05)) {
      xl = std::min(xl, p.X()); xh = std::max(xh, p.X());
      yl = std::min(yl, p.Y()); yh = std::max(yh, p.Y());
    }
}

// Points along a contour no further apart than `step`, with the way the
// contour is heading at each.
template <class Each> void walk(const Contour& c, double step, Each each) {
  for (const Span& s : c.spans) {
    const int n = std::max(1, int(std::ceil(lengthOf(s) / std::max(step, 1e-6))));
    for (int k = 0; k <= n; ++k) {
      double dx = 0, dy = 0;
      directionAt(s, double(k) / n, dx, dy);
      each(pointAt(s, double(k) / n), dx, dy);
    }
  }
}

}  // namespace

Engagement engagementAlong(const std::vector<Stretch>& stretches, const Region& stock, double toolRadius, double limit, double cell) {
  Engagement e;
  if (stock.loops.empty() || toolRadius <= 0 || cell <= 0) return e;
  double xl, yl, xh, yh;
  boxOf(stock, xl, yl, xh, yh);
  Bitmap bm;
  bm.size(xl - cell, yl - cell, xh + cell, yh + cell, cell);
  for (int j = 0; j < bm.ny; ++j)
    for (int i = 0; i < bm.nx; ++i)
      bm.mat[std::size_t(j) * std::size_t(bm.nx) + std::size_t(i)] = inside(stock, bm.cx(i), bm.cy(j)) ? 1 : 0;
  double sum = 0, good = 0;
  for (const Stretch& st : stretches) {
    // A crossing is made over ground already cleared, lifted or not: it
    // neither cuts nor counts. A ramp cuts on its way down, with its end:
    // it takes stock away and is not a side cut to measure.
    if (st.kind == Move::Kind::Link || st.kind == Move::Kind::Rapid) continue;
    const bool measured = st.kind != Move::Kind::Ramp && st.kind != Move::Kind::Plunge;
    bool first = true;
    gp_Pnt last;
    walk(st.path, cell, [&](const gp_Pnt& p, double dx, double dy) {
      if (measured && !first && (dx != 0 || dy != 0)) {
        const double step = std::hypot(p.X() - last.X(), p.Y() - last.Y());
        const double angle = bm.leading(p.X(), p.Y(), dx, dy, toolRadius);
        e.worst = std::max(e.worst, angle);
        sum += angle * step;
        if (angle <= limit) good += step;
        e.cutLength += step;
      }
      bm.clear(p.X(), p.Y(), toolRadius);
      first = false;
      last = p;
    });
  }
  if (e.cutLength > 0) { e.mean = sum / e.cutLength; e.within = good / e.cutLength; }
  return e;
}

namespace {

// One level of steady-load clearing, as it is worked out.
struct Clearing {
  const ClearSettings& s;
  double z = 0, r = 0;
  Region allowed;                    // where the tool's centre may be
  Bitmap bm;
  double limit = 0, target = 0;      // degrees: the most the tool's arc of contact may be, and what rings are spaced for
  double cosTarget = 1;
  bool   materialRight = true;
  std::vector<Stretch> out;
  ClearReport report;
  gp_Pnt cur;
  bool   placed = false;
  double tol = 0.01;

  explicit Clearing(const ClearSettings& settings) : s(settings) {}

  // Would a tool standing here cut? A little short of its full radius, so
  // that where it has stood, and a hair to either side, it would not.
  bool needs(const gp_Pnt& p) { return bm.any(p.X(), p.Y(), r - 0.25 * bm.h); }
  // On the very edge of where it may be counts as within.
  bool mayBe(const gp_Pnt& p) const { return inside(allowed, p.X(), p.Y()) || distanceTo(allowed, p.X(), p.Y()) < 1e-6; }
  bool free(const gp_Pnt& p) { return mayBe(p) && !needs(p); }

  // How far out the next ring may be from one that has grown `rho` from its
  // core. Round a corner of the core the tool is inside a hole of radius
  // rho + r that it is making wider: there, a step u puts
  //   cos(contact) = (2 rho (r - u) - u^2) / (2 r (rho + u))
  // of its edge in the cut, which is more than the same step takes along a
  // straight wall. Solved for the step that gives the target contact.
  double stepFor(double rho) const {
    const double b = rho + r * cosTarget;
    const double u = -b + std::sqrt(b * b + 2 * rho * r * (1 - cosTarget));
    return std::max(u, 0.02 * r);
  }

  void emit(const Contour& path, Move::Kind kind, double feed = 0) {
    if (path.spans.empty()) return;
    Stretch st;
    st.path = path;
    st.kind = kind;
    st.feed = feed;
    st.hop = !placed || cur.Distance(startOf(path)) > 1e-6;
    out.push_back(st);
    cur = endOf(path);
    placed = true;
  }
  void take(const Contour& path) {
    walk(path, bm.h, [&](const gp_Pnt& p, double, double) { bm.clear(p.X(), p.Y(), r); });
  }

  // From where the tool is to somewhere else without cutting: straight
  // across cleared ground, lifted a little, when all of the way is clear;
  // otherwise it is left to the linking to go over the top.
  void travel(const gp_Pnt& to) {
    if (!placed) return;
    const double dist = std::hypot(to.X() - cur.X(), to.Y() - cur.Y());
    if (dist < 1e-6) return;
    const int n = std::max(1, int(std::ceil(dist / (2 * bm.h))));
    // All the way but the last point: a cut begins just where the tool
    // starts to touch, so the place it is going to is never quite clear.
    for (int k = 0; k < n; ++k) {
      const gp_Pnt p(cur.X() + (to.X() - cur.X()) * k / n, cur.Y() + (to.Y() - cur.Y()) * k / n, z);
      if (!free(p)) return;
    }
    if (!mayBe(to)) return;
    Contour c;
    const gp_Pnt a(cur.X(), cur.Y(), z), b(to.X(), to.Y(), z);
    if (s.lift > 1e-9) {
      const gp_Pnt a2(a.X(), a.Y(), z + s.lift), b2(b.X(), b.Y(), z + s.lift);
      c.spans = {lineSpan(a, a2), lineSpan(a2, b2), lineSpan(b2, b)};
    } else {
      c.spans = {lineSpan(a, b)};
    }
    report.linkLength += dist;
    emit(c, Move::Kind::Link, s.linkFeed);
  }

  // Down a slope along a path into material there is no room to circle in:
  // to and fro over its first stretch, ending where it begins.
  Contour rampAlong(const Contour& path) const {
    Contour c;
    const double drop = s.rampFrom - z, length = lengthOf(path);
    if (drop <= 1e-9 || length <= 1e-6) return c;
    const double slope = std::tan(std::clamp(s.rampAngle, 0.1, 45.0) * kDeg);
    const double leg = std::min(length, std::max(2 * r, drop / slope));
    const int legs = 2 * std::max(1, int(std::ceil(drop / (slope * leg) / 2)));     // an even number, to come back to the start
    for (int l = 0; l < legs; ++l) {
      Contour part = l % 2 == 0 ? partOf(path, 0, leg) : partOf(path, leg, 0);
      const double zFrom = s.rampFrom - drop * l / legs, zTo = s.rampFrom - drop * (l + 1) / legs;
      const double total = lengthOf(part);
      double done = 0;
      for (Span& sp : part.spans) {
        sp.from.SetZ(zFrom + (zTo - zFrom) * (total > 0 ? done / total : 0));
        done += lengthOf(sp);
        sp.to.SetZ(zFrom + (zTo - zFrom) * (total > 0 ? done / total : 1));
      }
      append(c, part);
    }
    return c;
  }

  // The way onto a ring that is to be cut all the way round. A stretch of a
  // ring begins where the tool first touches, which is as gentle a start as
  // there is; a whole ring has no such place, and stepping straight out onto
  // it would be a cut head on. So the tool comes in along a shallow slant
  // from the ring before, `bite` to the side away from the material, twelve
  // bites back along the ring: that adds under five degrees to its contact.
  Contour slantOnto(const Contour& ring, double bite) {
    Contour lead;
    const double length = lengthOf(ring);
    if (!ring.closed || bite <= 1e-9 || length <= 1e-6) return lead;
    const double back = std::min(12 * bite, length / 2);
    const gp_Pnt B = pointAlong(ring, length - back), B2 = pointAlong(ring, std::min(length, length - back + 1e-3)), S = startOf(ring);
    double dx = B2.X() - B.X(), dy = B2.Y() - B.Y();
    const double len = std::hypot(dx, dy);
    if (len <= 0) return lead;
    dx /= len; dy /= len;
    const double side = materialRight ? 1 : -1;      // the material is on the right when that is how it is to be cut
    const gp_Pnt Q(B.X() - dy * bite * side, B.Y() + dx * bite * side, z);
    if (!free(Q)) return lead;
    const int n = std::max(1, int(std::ceil(Q.Distance(S) / (2 * bm.h))));
    for (int k = 1; k < n; ++k)
      if (!mayBe(gp_Pnt(Q.X() + (S.X() - Q.X()) * k / n, Q.Y() + (S.Y() - Q.Y()) * k / n, z))) return lead;
    lead.spans.push_back(lineSpan(Q, S));
    return lead;
  }

  // The loops of one ring, cut where they would cut anything. `bite` is how
  // far this ring is from the one before it.
  void cutRing(const std::vector<Contour>& loops, bool materialIsOutside, double bite) {
    std::vector<Contour> parts;
    for (const Contour& loop : loops) {
      const Contour turned = atHeight((materialIsOutside == materialRight) ? loop : reversed(loop), z);
      const std::vector<Contour> p = clipped(turned, [&](const gp_Pnt& q) { return needs(q); }, std::max(2 * bm.h, 0.1 * r), bm.h / 2);
      parts.insert(parts.end(), p.begin(), p.end());
    }
    // Nearest next; cutting both ways, from whichever end is nearer.
    while (!parts.empty()) {
      std::size_t best = 0;
      bool backwards = false;
      double bestD = kInf;
      for (std::size_t i = 0; i < parts.size() && placed; ++i) {
        const Contour& c = parts[i];
        const double d0 = c.closed ? 0 : cur.Distance(startOf(c)), d1 = cur.Distance(endOf(c));
        double dc = kInf;
        if (c.closed) nearestAlong(c, cur.X(), cur.Y(), &dc);
        const double d = c.closed ? dc : d0;
        if (d < bestD) { bestD = d; best = i; backwards = false; }
        if (!c.closed && s.direction == CutDirection::BothWays && d1 < bestD) { bestD = d1; best = i; backwards = true; }
      }
      Contour c = parts[best];
      parts.erase(parts.begin() + std::ptrdiff_t(best));
      if (c.closed && placed) c = startedAt(c, cur);
      if (backwards) c = reversed(c);
      // What the stock says this cut will be like, before it is made.
      double worst = 0;
      int tried = 0;
      walk(c, std::max(lengthOf(c) / 12, bm.h), [&](const gp_Pnt& p, double dx, double dy) {
        if (tried++ > 0 && (dx != 0 || dy != 0)) worst = std::max(worst, bm.leading(p.X(), p.Y(), dx, dy, r));
      });
      const bool fullWidth = worst > limit + 12;
      const Contour lead = slantOnto(c, bite);
      const gp_Pnt first = lead.spans.empty() ? startOf(c) : startOf(lead);
      const bool buried = bm.any(first.X(), first.Y(), r - 2 * bm.h);
      travel(first);
      if (buried) {
        // No way in from the side: down a slope along the cut itself.
        const Contour ramp = rampAlong(c);
        if (!ramp.spans.empty()) { emit(ramp, Move::Kind::Ramp); ++report.entries; }
      }
      emit(lead, Move::Kind::LeadIn);
      take(lead);
      emit(c, Move::Kind::Cut, fullWidth ? s.slotFeed : 0);
      take(c);
      (fullWidth ? report.fullWidthLength : report.cutLength) += lengthOf(c);
    }
  }

  // Circles along a loop wherever a circle there would cut: how closed-in
  // material is opened without ever burying the tool. Each circle is a short
  // step on from one that is already clear, so the tool takes, at most, the
  // crescent between the two.
  void slotCircles(const Contour& loop, double rt) {
    const double length = lengthOf(loop);
    if (length <= 1e-6) return;
    const double step = stepFor(rt);
    const int n = std::max(1, int(std::ceil(length / step)));
    const bool ccw = materialRight;          // round the inside of a hole, the wall is on the right going counter-clockwise
    struct At { gp_Pnt g; double tx, ty; };
    auto centre = [&](int k) {
      const double along = length * (k % n) / n;
      const gp_Pnt g = pointAlong(loop, along), a = pointAlong(loop, std::max(0.0, along - 1e-3)), b = pointAlong(loop, std::min(length, along + 1e-3));
      double tx = b.X() - a.X(), ty = b.Y() - a.Y();
      const double len = std::hypot(tx, ty);
      if (len > 0) { tx /= len; ty /= len; } else { tx = 1; ty = 0; }
      return At{gp_Pnt(g.X(), g.Y(), z), tx, ty};
    };
    auto cuts = [&](const gp_Pnt& g) {
      for (int m = 0; m < 20; ++m) {
        const double a = kTwoPi * m / 20;
        if (needs(gp_Pnt(g.X() + rt * std::cos(a), g.Y() + rt * std::sin(a), z))) return true;
      }
      return false;
    };
    int first = -1;
    for (int k = 0; k < n && first < 0; ++k) if (!cuts(centre(k).g)) first = k;
    if (first < 0) {
      // Closed in all the way round: down a helix of the circles' own size,
      // which leaves the first circle clear.
      const At c = centre(0);
      const double back = std::atan2(-c.ty, -c.tx);
      const Contour helix = helixDown(c.g.X(), c.g.Y(), rt, s.rampFrom, z, s.rampAngle, s.maxRampStepdown, ccw, back);
      placed = false;                          // reached over the top
      emit(helix, Move::Kind::Ramp);
      const Contour round = circleContour(c.g.X(), c.g.Y(), rt, z, ccw);
      take(round);
      ++report.entries;
      if (helix.spans.empty()) { cur = gp_Pnt(c.g.X() - c.tx * rt, c.g.Y() - c.ty * rt, z); placed = true; }
      first = 0;
    }
    for (int j = 1; j < n; ++j) {
      const At c = centre(first + j);
      if (!cuts(c.g)) continue;
      // Onto the circle at its back, which is inside the last one, and
      // once round.
      const gp_Pnt back(c.g.X() - c.tx * rt, c.g.Y() - c.ty * rt, z);
      travel(back);
      Contour round;
      Span arc;
      arc.from = arc.to = back;
      arc.arc = true; arc.cx = c.g.X(); arc.cy = c.g.Y(); arc.ccw = ccw;
      round.spans.push_back(arc);
      emit(round, Move::Kind::Cut);
      take(round);
      report.cutLength += kTwoPi * rt;
      report.circleLength += kTwoPi * rt;
    }
  }

  bool run(const Region& area, const Region& stock, std::string* why) {
    auto refuse = [&](const char* reason) { if (why) *why = reason; return false; };
    r = s.toolRadius;
    tol = std::max(s.tolerance, 1e-6);
    if (r <= 0 || s.load <= 0) return refuse("No load");
    materialRight = materialOnRight(s.direction, s.clockwiseSpindle);
    limit = contactAngle(std::min(s.load, 2 * r), r);
    // Rings are spaced for a little under the limit, so that the roughness
    // of the stock model does not read a ring cut at the limit as over it.
    target = 0.9 * limit;
    cosTarget = std::cos(target * kDeg);

    std::vector<Contour> centre;
    offsetRegion(area, r + s.radialStock, CornerStyle::Round, tol, centre);
    if (centre.empty()) return refuse("Tool does not fit");
    if (s.minimumRadius > 1e-9) {
      Region sharp;
      sharp.loops = centre;
      centre.clear();
      roundedRegion(sharp, s.minimumRadius, tol, centre);
      if (centre.empty()) return refuse("Tool does not fit");
    }
    allowed.loops = centre;

    // The stock model: material wherever there is stock that the tool, kept
    // to where it may be, can get at. What it cannot get at is left out, or
    // every ring along a wall would be found to have cutting still to do.
    double xl, yl, xh, yh;
    boxOf(area, xl, yl, xh, yh);
    double h = std::max(r / 20, 0.01);
    h = std::max(h, std::sqrt((xh - xl) * (yh - yl) / 2.0e6));
    bm.size(xl - h, yl - h, xh + h, yh + h, h);
    for (int j = 0; j < bm.ny; ++j)
      for (int i = 0; i < bm.nx; ++i) {
        const double x = bm.cx(i), y = bm.cy(j);
        if (!inside(stock, x, y)) continue;
        if (inside(allowed, x, y) || distanceTo(allowed, x, y) <= r - h) bm.mat[std::size_t(j) * std::size_t(bm.nx) + std::size_t(i)] = 1;
      }

    // The circles that open closed-in material: their size, and the least
    // size worth circling at.
    const double slot = s.slotWidth > 0 ? s.slotWidth : 3 * r;
    const double circleMost = std::clamp(slot / 2 - r, 0.0, 0.9 * r), circleLeast = 0.05 * r;

    // From the widest part outward. Each stage takes the region drawn in by
    // a distance -- its core -- and grows it back out a ring at a time; the
    // next stage starts from a larger core, which reaches further into
    // corners and narrower places.
    const double widest = inradiusOf(allowed, std::max(0.02 * r, tol));
    std::vector<double> stages;
    for (double t = widest - std::min(0.15 * r, 0.3 * widest); t > std::max(0.15 * r, 10 * tol); t *= 0.6) stages.push_back(t);
    for (double t : stages) {
      std::vector<Contour> core;
      offsetRegion(allowed, t, CornerStyle::Round, tol, core);
      if (core.empty()) continue;
      ++report.stages;
      Region coreRegion;
      coreRegion.loops = core;
      const double rt = std::min(circleMost, t);
      double rho = 0;
      if (rt >= circleLeast) {
        for (const Contour& loop : core) slotCircles(atHeight(loop, z), rt);
        // A core wider than the circles reach across: its middle, from its
        // edge inward.
        for (double in = rt, bite = stepFor(rt);; bite = stepFor(in)) {
          in += bite;
          std::vector<Contour> inner;
          offsetRegion(coreRegion, in, CornerStyle::Round, tol, inner);
          if (inner.empty()) break;
          cutRing(inner, false, bite);
        }
        rho = rt;
      } else {
        cutRing(core, true, 0);
      }
      // And outward, to where the core came from.
      for (int guard = 0; rho < t - 1e-9 && guard < 100000; ++guard) {
        const double bite = std::min(t - rho, stepFor(rho));
        rho += bite;
        std::vector<Contour> ring;
        offsetRegion(coreRegion, -rho, CornerStyle::Round, tol, ring);
        cutRing(ring, true, bite);
      }
    }
    // Last along the walls, for what the corners of the last stage left.
    cutRing(allowed.loops, true, std::min(s.load, 0.3 * r));
    return true;
  }
};

}  // namespace

bool clearingStretches(const Region& area, const Region& stock, double z, const ClearSettings& s,
                       std::vector<Stretch>& out, ClearReport* report, std::string* why) {
  Clearing c(s);
  c.z = z;
  if (!c.run(regionOf(area.loops), regionOf(stock.loops), why)) return false;
  out.insert(out.end(), c.out.begin(), c.out.end());
  if (report) *report = c.report;
  return true;
}

namespace m2d {

namespace {

// What one picked area comes to: where the tool's edge may go, where the
// material is, and how deep.
struct Field {
  Region edge, stock;
  double floor = 0;
  bool   own = false;
};

bool fieldsOf(const GenerateInput& in, const Work& w, const std::vector<Area>& areas, std::vector<Field>& out, std::string& why) {
  const Values& v = *in.values;
  // Out past an open side, or past the edge of the stock, the tool's centre
  // goes its own radius and a little more, so that it cuts right through.
  const double beyond = 2 * w.radius + v.number("openExtension") + w.radialStock;
  if (v.flag("stockContours")) {
    // Between the stock's edge and what was picked: the picked outlines
    // stand in the stock as islands.
    Region stock;
    if (!stockRegion(in, "stockContour", w.tolerance, stock, why)) return false;
    std::vector<Contour> edge, material = stock.loops;
    offsetRegion(stock, -beyond, CornerStyle::Round, w.tolerance, edge);
    Field f;
    f.floor = kInf;
    for (const Area& a : areas) {
      edge.push_back(a.region.loops.front());
      material.push_back(a.region.loops.front());
      f.floor = std::min(f.floor, a.floor);
      f.own = f.own || a.ownHeights;
    }
    f.edge = regionOf(edge);
    f.stock = regionOf(material);
    out.push_back(f);
    return true;
  }
  const std::string how = v.text("extension");
  for (const Area& a : areas) {
    Field f;
    f.stock = a.region;
    f.edge = a.region;
    f.floor = a.floor;
    f.own = a.ownHeights;
    if (!a.openSpans.empty()) {
      Contour opened;
      if (!openedOutline(a.region.loops.front(), a.openSpans, beyond,
                         how == "closest" ? OpenEnds::Closest : how == "parallel" ? OpenEnds::Parallel : OpenEnds::Tangent, opened, &why))
        return false;
      f.edge.loops.front() = opened;
    }
    out.push_back(f);
  }
  return true;
}

bool gather(const GenerateInput& in, Work& w, std::vector<Field>& fields, std::string& why) {
  const Values& v = *in.values;
  std::vector<Area> areas;
  if (!pickedAreas(in, "pockets", v.number("tolerance", 0.01), areas, why)) return false;
  if (areas.empty()) return no(why, "Pick a pocket");
  double lowest = kInf;
  for (const Area& a : areas) lowest = std::min(lowest, a.floor);
  if (!begin(in, w, &lowest, nullptr, why)) return false;
  return fieldsOf(in, w, areas, fields, why);
}

// The bottom of one field: its own floor where the bottom is "from
// selection" with nothing picked for it, the operation's otherwise.
double bottomOf(const GenerateInput& in, const Work& w, const Field& f) {
  const bool eachOwn = in.values->text("bottomFrom") == "selection" && !hasPicks(in, "bottomPick");
  return (eachOwn ? f.floor + in.values->number("bottomOffset") : w.h.bottom) + w.axialStock;
}

void declareAreas(Declare& d) {
  using T = ParamType;
  d.start("bottomFrom", "'selection'");
  d.at(ParamGroup::Geometry, "Pockets");
  d.picks("pockets", "Pockets", "", "Pocket floors, or closed outlines");
  d.add("openExtension", "Past open sides", T::Length, "1 mm", "", "How far the cutter's edge runs out over an open side").least = 0;
}

}  // namespace

StrategyDecl pocketDecl() {
  using T = ParamType;
  Declare d("pocket", "Pocket", SharedTool | SharedOrientation | SharedHeights | SharedTolerance | SharedDirection | SharedSidePasses |
            SharedDepths | SharedStockToLeave | SharedSmoothing | SharedFeedSlowing | SharedRetracts | SharedLeads | SharedRamp | SharedContours2D);
  d.without({"roughingPasses"});
  d.start("rampType", "'helix'");
  d.start("keepToolDown", "1");
  declareAreas(d);
  d.at(ParamGroup::Passes, "Clearing");
  d.add("joinRings", "Rings as one path", T::Flag, "1", "", "Each ring led straight into the next");
  d.add("cornerSmoothing", "Round corners by", T::Length, "0 mm", "", "How far a clearing pass may cut inside a corner").least = 0;
  d.add("allowCusps", "Allow ridges", T::Flag, "1", "", "Off: the stepover is kept to the cutter's flat");
  d.add("overlap", "Run past start", T::Length, "0 mm", "finishingPasses > 0").least = 0;
  return d.decl;
}

bool pocketStrategy(const GenerateInput& in, Toolpath& out, std::string& why) {
  Work w;
  std::vector<Field> fields;
  if (!gather(in, w, fields, why)) return false;
  const Values& v = *in.values;
  PocketSettings s;
  s.toolRadius = w.radius;
  s.stepover = v.number("stepover");
  // A cutter with rounded corners leaves a ridge between passes wider apart
  // than its flat.
  if (!v.flag("allowCusps") && in.tool->diameter - 2 * in.tool->cornerRadius > 1e-6)
    s.stepover = std::min(s.stepover, in.tool->diameter - 2 * in.tool->cornerRadius);
  s.direction = w.direction == CutDirection::BothWays ? CutDirection::Climb : w.direction;
  s.clockwiseSpindle = in.tool->clockwise;
  s.radialStock = w.radialStock;
  s.rest = v.flag("restMachining");
  s.restDiameter = v.number("restDiameter");
  s.finishingPasses = int(v.number("finishingPasses"));
  s.finishingStepover = v.number("finishingStepover");
  s.finishFeed = v.number("finishFeed");
  s.repeatFinish = v.flag("repeatFinishingPass");
  s.overlap = v.number("overlap");
  s.spiral = v.flag("joinRings");
  s.minimumRadius = v.number("minimumCuttingRadius");
  s.smoothing = v.number("cornerSmoothing");
  s.tolerance = w.tolerance;

  std::vector<Pass> roughing, finishing;
  for (std::size_t i = 0; i < fields.size(); ++i) {
    const double bottom = bottomOf(in, w, fields[i]);
    if (bottom > w.h.top + 1e-9) return no(why, "Top below bottom");
    for (double z : depthLevels(w.h.top, bottom, w.depths)) {
      PocketPasses made;
      if (!pocketPasses(fields[i].edge, z, s, made, &why)) return false;
      if (made.fellBack) w.warnings.push_back("Offset worked out approximately");
      for (Pass& p : made.roughing) { p.area = int(i); roughing.push_back(p); }
      for (Pass& p : made.finishing) { p.area = int(i); finishing.push_back(p); }
    }
  }
  if (roughing.empty() && finishing.empty()) return no(why, s.rest ? "Nothing left to cut" : "Tool does not fit");

  // A helix stands beside where each pass begins, on the side away from the
  // wall. Where the pocket has no room for it there, at any size down to the
  // smallest allowed, the tool goes down a slope along the pass instead.
  LinkSettings rough = w.link;
  rough.bothWays = false;
  if (rough.ramp == RampKind::Helix && !roughing.empty()) {
    const double least = std::max(1e-3, v.number("minimumRampDiameter") / 2);
    double fits = rough.rampDiameter / 2;
    for (const Pass& p : roughing) {
      Region centre;
      // Where the centre may be at this pass's pocket.
      offsetRegion(fields[std::size_t(p.area)].edge, w.radius + w.radialStock, CornerStyle::Round, w.tolerance, centre.loops);
      double dx = 0, dy = 0;
      directionAt(p.path.spans.front(), 0, dx, dy);
      const gp_Pnt S = p.path.spans.front().from;
      const double side = p.leadsOnLeft ? 1 : -1;
      while (fits >= least) {
        const double cx = S.X() - dy * fits * side, cy = S.Y() + dx * fits * side;
        if (inside(centre, cx, cy) && distanceTo(centre, cx, cy) >= fits - 1e-6) break;
        fits *= 0.85;
      }
      if (fits < least) break;
    }
    if (fits >= least) rough.rampDiameter = 2 * fits;
    else {
      rough.ramp = RampKind::Profile;
      w.warnings.push_back("No room for a helix: ramped along the path");
    }
  }
  if (v.flag("smoothing"))
    for (Pass& p : roughing) p.path = smoothed(p.path, v.number("smoothingTolerance", 0.01));
  Toolpath path;
  if (!roughing.empty() && !link(roughing, rough, path, &why)) return false;
  if (!finishing.empty()) {
    // The walls are finished in a pocket already cleared: straight down
    // beside them, and in along the lead.
    LinkSettings fine = w.link;
    fine.ramp = RampKind::Plunge;
    fine.bothWays = false;
    Toolpath walls;
    if (!link(finishing, fine, walls, &why)) return false;
    appendPath(path, walls);
  }
  polish(w, path);
  out = std::move(path);
  return true;
}

StrategyDecl clearDecl() {
  using T = ParamType;
  Declare d("steady clear", "Steady clear", SharedTool | SharedOrientation | SharedHeights | SharedTolerance | SharedDirection |
            SharedDepths | SharedStockToLeave | SharedSmoothing | SharedRetracts | SharedContours2D);
  // Staying down is this strategy's own business, so the shared settings for
  // it go -- and the lift with them, which is declared again below without
  // the condition that named them.
  d.without({"wallTaperAngle", "keepToolDown", "maxStayDown", "liftHeight", "smoothing", "smoothingTolerance", "restMachining",
             "restDiameter", "restCornerRadius"});
  declareAreas(d);
  d.at(ParamGroup::Passes, "Load");
  d.add("load", "Widest bite", T::Length, "tool_diameter * 0.2", "", "The cutter never takes more than a straight cut this wide would").least = 0;
  d.add("slotClearing", "Open with a slot", T::Flag, "1", "", "Closed-in material is opened along its middle in circles");
  d.add("slotWidth", "Slot width", T::Length, "tool_diameter * 1.5", "slotClearing").least = 0;
  d.add("slotFeed", "Feed at full width", T::Feed, "feedCutting / 2", "", "Where a channel is too narrow for anything else").least = 0;
  d.at(ParamGroup::Linking, "Way down");
  d.add("rampAngle", "Ramp angle", T::Angle, "2").least = 0.01;
  d.add("maxRampStepdown", "Drop per turn", T::Length, "0 mm", "", "0: as the angle gives").least = 0;
  d.add("rampClearance", "Start above", T::Length, "2.5 mm").least = 0;
  d.at(ParamGroup::Linking, "Retracts");
  d.add("liftHeight", "Lift", T::Length, "0.2 mm", "", "How far the tool is raised to cross cleared ground").least = 0;
  return d.decl;
}

bool clearStrategy(const GenerateInput& in, Toolpath& out, std::string& why) {
  Work w;
  std::vector<Field> fields;
  if (!gather(in, w, fields, why)) return false;
  const Values& v = *in.values;
  ClearSettings s;
  s.toolRadius = w.radius;
  s.load = v.number("load");
  s.radialStock = w.radialStock;
  s.direction = w.direction;
  s.clockwiseSpindle = in.tool->clockwise;
  s.minimumRadius = v.number("minimumCuttingRadius");
  // Without the slot, the circles are as small as will still open the way.
  s.slotWidth = v.flag("slotClearing") ? v.number("slotWidth") : in.tool->diameter * 1.1;
  s.rampAngle = v.number("rampAngle", 2);
  s.maxRampStepdown = v.number("maxRampStepdown");
  s.lift = v.number("liftHeight");
  s.linkFeed = v.number("feedTransition");
  s.slotFeed = v.number("slotFeed");
  s.tolerance = w.tolerance;
  std::vector<Stretch> all;
  for (const Field& f : fields) {
    const double bottom = bottomOf(in, w, f);
    if (bottom > w.h.top + 1e-9) return no(why, "Top below bottom");
    const std::vector<double> levels = depthLevels(w.h.top, bottom, w.depths);
    // One level is worked out; the others are the same path lower down,
    // each starting its ramps as far above itself as the first did.
    s.rampFrom = w.h.top + v.number("rampClearance", 2.5);
    std::vector<Stretch> first;
    if (!clearingStretches(f.edge, f.stock, levels.front(), s, first, nullptr, &why)) return false;
    for (double z : levels) {
      bool begun = false;
      for (Stretch st : first) {
        for (Span& sp : st.path.spans) {
          sp.from.SetZ(sp.from.Z() + z - levels.front());
          sp.to.SetZ(sp.to.Z() + z - levels.front());
        }
        if (!begun) st.hop = true;
        begun = true;
        all.push_back(st);
      }
    }
    if (in.progress && !in.progress(double(&f - fields.data() + 1) / double(fields.size()))) return no(why, "Stopped");
  }
  if (all.empty()) return no(why, "Nothing to cut");
  return finish(w, all, out, why);
}

}  // namespace m2d

}  // namespace fc::cam
