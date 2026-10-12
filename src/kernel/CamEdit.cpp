// Changing a finished toolpath, and the stock as toolpaths leave it.

#include "Cam.hpp"
#include "CamText.hpp"

#include <gp_Vec.hxx>

#include <algorithm>
#include <cmath>

namespace fc::cam {
namespace {

const double kPi = 3.14159265358979323846;
const double kTwoPi = 2 * kPi;
const double kSame = 1e-9;

double turned(double a) {
  a = std::fmod(a, kTwoPi);
  return a < 0 ? a + kTwoPi : a;
}

// How far along a span a point of it is, 0 to 1; -1 when the point is not on
// the span.
double fractionOn(const Span& s, double x, double y) {
  const double slack = 1e-7;
  if (!s.arc) {
    const double dx = s.to.X() - s.from.X(), dy = s.to.Y() - s.from.Y(), len2 = dx * dx + dy * dy;
    if (len2 <= 0) return -1;
    const double t = ((x - s.from.X()) * dx + (y - s.from.Y()) * dy) / len2;
    if (t < -slack || t > 1 + slack) return -1;
    if (std::hypot(x - (s.from.X() + t * dx), y - (s.from.Y() + t * dy)) > slack) return -1;
    return std::clamp(t, 0.0, 1.0);
  }
  const double r = radiusOf(s), sweep = sweepOf(s);
  if (std::fabs(std::hypot(x - s.cx, y - s.cy) - r) > slack) return -1;
  const double a0 = std::atan2(s.from.Y() - s.cy, s.from.X() - s.cx), a = std::atan2(y - s.cy, x - s.cx);
  double d = s.ccw ? turned(a - a0) : turned(a0 - a);
  if (d > sweep + slack) {
    if (d < kTwoPi - slack) return -1;
    d = 0;                           // a hair before the start is the start
  }
  return std::clamp(d / sweep, 0.0, 1.0);
}

// Where the line or circle one span lies on meets the line or circle of
// another, in plan.
void meetings(const Span& a, const Span& b, std::vector<std::pair<double, double>>& pts) {
  auto lineCircle = [&](const Span& l, const Span& c) {
    const double dx = l.to.X() - l.from.X(), dy = l.to.Y() - l.from.Y(), len2 = dx * dx + dy * dy;
    if (len2 <= 0) return;
    const double fx = l.from.X() - c.cx, fy = l.from.Y() - c.cy, r = radiusOf(c);
    const double B = 2 * (fx * dx + fy * dy), C = fx * fx + fy * fy - r * r, disc = B * B - 4 * len2 * C;
    if (disc < 0) return;
    const double root = std::sqrt(disc);
    for (double t : {(-B - root) / (2 * len2), (-B + root) / (2 * len2)})
      pts.emplace_back(l.from.X() + t * dx, l.from.Y() + t * dy);
  };
  if (!a.arc && !b.arc) {
    const double ax = a.to.X() - a.from.X(), ay = a.to.Y() - a.from.Y();
    const double bx = b.to.X() - b.from.X(), by = b.to.Y() - b.from.Y();
    const double det = ax * by - ay * bx;
    if (std::fabs(det) < 1e-14) return;          // side by side: they cross nowhere
    const double t = ((b.from.X() - a.from.X()) * by - (b.from.Y() - a.from.Y()) * bx) / det;
    pts.emplace_back(a.from.X() + t * ax, a.from.Y() + t * ay);
  } else if (!a.arc) lineCircle(a, b);
  else if (!b.arc) lineCircle(b, a);
  else {
    const double r1 = radiusOf(a), r2 = radiusOf(b), dx = b.cx - a.cx, dy = b.cy - a.cy, d = std::hypot(dx, dy);
    if (d < 1e-12 || d > r1 + r2 || d < std::fabs(r1 - r2)) return;
    const double along = (d * d + r1 * r1 - r2 * r2) / (2 * d), h2 = r1 * r1 - along * along;
    const double h = h2 > 0 ? std::sqrt(h2) : 0;
    const double mx = a.cx + along * dx / d, my = a.cy + along * dy / d;
    pts.emplace_back(mx - h * dy / d, my + h * dx / d);
    pts.emplace_back(mx + h * dy / d, my - h * dx / d);
  }
}

// The fractions of a pass span at which a region's outline crosses it.
std::vector<double> crossings(const Span& s, const Region& r) {
  std::vector<double> cuts;
  std::vector<std::pair<double, double>> pts;
  for (const Contour& loop : r.loops)
    for (const Span& edge : loop.spans) {
      pts.clear();
      meetings(s, edge, pts);
      for (const auto& p : pts) {
        if (fractionOn(edge, p.first, p.second) < 0) continue;
        const double t = fractionOn(s, p.first, p.second);
        if (t > 1e-9 && t < 1 - 1e-9) cuts.push_back(t);
      }
    }
  std::sort(cuts.begin(), cuts.end());
  return cuts;
}

Pass like(const Pass& p) {           // the same settings, no path yet
  Pass q = p;
  q.path = Contour();
  return q;
}

// A pass cut at the given fractions of each of its spans, and the pieces
// `keep` approves of (judged by their middles) gathered into passes.
template <class Keep>
void keepPieces(const Pass& pass, const std::vector<std::vector<double>>& cuts, Keep keep, std::vector<Pass>& out) {
  std::vector<Pass> runs;
  bool running = false, anyCut = false, allKept = true;
  for (std::size_t i = 0; i < pass.path.spans.size(); ++i) {
    const Span& s = pass.path.spans[i];
    std::vector<double> at{0.0};
    at.insert(at.end(), cuts[i].begin(), cuts[i].end());
    at.push_back(1.0);
    if (!cuts[i].empty()) anyCut = true;
    for (std::size_t k = 0; k + 1 < at.size(); ++k) {
      if (at[k + 1] - at[k] < 1e-12) continue;
      if (!keep(pointAt(s, (at[k] + at[k + 1]) / 2))) { running = false; allKept = false; continue; }
      if (!running) { runs.push_back(like(pass)); running = true; }
      Span part = s;
      if (at[k] > 0) part.from = pointAt(s, at[k]);
      if (at[k + 1] < 1) part.to = pointAt(s, at[k + 1]);
      runs.back().path.spans.push_back(part);
    }
  }
  if (allKept && !anyCut) { out.push_back(pass); return; }
  if (allKept && pass.path.closed) { out.push_back(pass); return; }
  // Round a closed pass the piece that runs through its start came out as
  // two: its end first, its beginning last. They are one piece.
  if (pass.path.closed && runs.size() > 1 && running &&
      runs.front().path.spans.front().from.Distance(pass.path.spans.front().from) < kSame) {
    Pass joined = runs.back();
    joined.path.spans.insert(joined.path.spans.end(), runs.front().path.spans.begin(), runs.front().path.spans.end());
    runs.erase(runs.begin());
    runs.back() = joined;
  }
  for (Pass& r : runs) out.push_back(r);
}

// The cutting passes of a toolpath, leaving out the moves numbered `skipFrom`
// to `skipTo`.
std::vector<Pass> collect(const Toolpath& p, int skipFrom, int skipTo) {
  std::vector<Pass> out;
  std::vector<int> made;             // which pass number each came from
  gp_Pnt pos;
  bool placed = false, running = false;
  int current = -1;
  for (std::size_t i = 0; i < p.moves.size(); ++i) {
    const Move& m = p.moves[i];
    if (!isMotion(m.kind)) continue;
    const gp_Pnt from = pos;
    const bool had = placed;
    pos = m.to;
    placed = true;
    const bool skipped = int(i) >= skipFrom && int(i) <= skipTo;
    if (m.kind != Move::Kind::Cut || m.pass < 0 || !had || skipped) { running = false; continue; }
    if (!running || m.pass != current) {
      Pass made1;
      if (m.pass < int(p.passes.size())) {
        const PassNote& n = p.passes[std::size_t(m.pass)];
        made1.area = n.area; made1.leadsOnLeft = n.leadsOnLeft; made1.leads = n.leads;
      }
      made1.compensation = m.compensation;
      made1.feed = m.feed;
      out.push_back(made1);
      made.push_back(m.pass);
      running = true;
      current = m.pass;
    }
    Pass& pass = out.back();
    // Moves slowed at corners carry feeds of their own; the pass as a whole
    // then has none to give.
    if (pass.feed != m.feed) pass.feed = 0;
    if (!m.arc) {
      Span s;
      s.from = from; s.to = m.to;
      pass.path.spans.push_back(s);
    } else if (m.plane == ArcPlane::XY) {
      Span s;
      s.from = from; s.to = m.to; s.arc = true; s.cx = m.centre.X(); s.cy = m.centre.Y(); s.ccw = m.ccw;
      pass.path.spans.push_back(s);
    } else {
      // An arc standing on edge is not a span: as lines.
      gp_Pnt last = from;
      for (int k = 1; k <= 16; ++k) {
        Span s;
        s.from = last; s.to = moveAt(from, m, k / 16.0);
        last = s.to;
        pass.path.spans.push_back(s);
      }
    }
  }
  for (std::size_t i = 0; i < out.size(); ++i) {
    const int number = made[i];
    const bool whole = std::count(made.begin(), made.end(), number) == 1;
    const bool noted = number < int(p.passes.size()) && p.passes[std::size_t(number)].closed;
    const Contour& c = out[i].path;
    out[i].path.closed = whole && noted && c.spans.front().from.Distance(c.spans.back().to) < 1e-7;
  }
  return out;
}

}  // namespace

std::vector<Pass> passesOf(const Toolpath& p) { return collect(p, -1, -1); }

bool trimToRegion(const Toolpath& p, const Region& r, Keep keep, const LinkSettings& s, Toolpath& out, std::string* why) {
  std::vector<Pass> kept;
  for (const Pass& pass : passesOf(p)) {
    std::vector<std::vector<double>> cuts;
    for (const Span& sp : pass.path.spans) cuts.push_back(crossings(sp, r));
    keepPieces(pass, cuts, [&](const gp_Pnt& q) { return inside(r, q.X(), q.Y()) == (keep == Keep::Inside); }, kept);
  }
  return link(kept, s, out, why);
}

bool trimToPlane(const Toolpath& p, const gp_Pnt& on, const gp_Dir& normal, const LinkSettings& s, Toolpath& out, std::string* why) {
  const gp_Vec n(normal);
  auto side = [&](const gp_Pnt& q) { return gp_Vec(on, q).Dot(n); };
  std::vector<Pass> kept;
  for (Pass pass : passesOf(p)) {
    // An arc the plane cuts through is cut as the lines that stand for it:
    // where a tilted plane meets a helix has no short formula.
    Contour path;
    path.closed = pass.path.closed;
    for (const Span& sp : pass.path.spans) {
      bool above = false, below = false;
      if (sp.arc)
        for (int k = 0; k <= 16; ++k) (side(pointAt(sp, k / 16.0)) >= 0 ? above : below) = true;
      if (above && below) {
        Contour one;
        one.spans.push_back(sp);
        const std::vector<gp_Pnt> pts = flatten(one, s.tolerance);
        for (std::size_t k = 0; k + 1 < pts.size(); ++k) {
          Span line;
          line.from = pts[k]; line.to = pts[k + 1];
          path.spans.push_back(line);
        }
      } else path.spans.push_back(sp);
    }
    pass.path = path;
    std::vector<std::vector<double>> cuts;
    for (const Span& sp : pass.path.spans) {
      std::vector<double> at;
      if (!sp.arc) {
        const double a = side(sp.from), b = side(sp.to);
        if ((a > 0) != (b > 0) && std::fabs(a - b) > 1e-15) {
          const double t = a / (a - b);
          if (t > 1e-9 && t < 1 - 1e-9) at.push_back(t);
        }
      }
      cuts.push_back(at);
    }
    keepPieces(pass, cuts, [&](const gp_Pnt& q) { return side(q) >= 0; }, kept);
  }
  return link(kept, s, out, why);
}

bool deletePasses(const Toolpath& p, const std::vector<int>& passes, const LinkSettings& s, Toolpath& out, std::string* why) {
  const std::vector<Pass> all = passesOf(p);
  std::vector<Pass> kept;
  for (std::size_t i = 0; i < all.size(); ++i)
    if (std::find(passes.begin(), passes.end(), int(i)) == passes.end()) kept.push_back(all[i]);
  return link(kept, s, out, why);
}

bool deleteMoves(const Toolpath& p, int first, int last, const LinkSettings& s, Toolpath& out, std::string* why) {
  if (first < 0 || last < first || last >= int(p.moves.size())) return refuse(why, "No such moves");
  return link(collect(p, first, last), s, out, why);
}

bool moveEntries(const Toolpath& p, const gp_Pnt& a, const gp_Pnt& b, const LinkSettings& s, Toolpath& out, std::string* why) {
  Span line;
  line.from = a; line.to = b;
  std::vector<Pass> all = passesOf(p);
  for (Pass& pass : all) {
    if (!pass.path.closed) continue;
    double best = 2;
    gp_Pnt where;
    std::vector<std::pair<double, double>> pts;
    for (const Span& sp : pass.path.spans) {
      pts.clear();
      meetings(line, sp, pts);
      for (const auto& q : pts) {
        const double onPass = fractionOn(sp, q.first, q.second), onLine = fractionOn(line, q.first, q.second);
        if (onPass < 0 || onLine < 0 || onLine >= best) continue;
        best = onLine;
        where = gp_Pnt(q.first, q.second, pointAt(sp, onPass).Z());
      }
    }
    if (best <= 1) pass.path = startedAt(pass.path, where);
  }
  // The entry positions in the settings would move the starts again.
  LinkSettings kept = s;
  kept.entry.clear();
  return link(all, kept, out, why);
}

bool replaceLink(const Toolpath& p, int before, RetractPolicy with, const LinkSettings& s, Toolpath& out, std::string* why) {
  std::vector<Pass> all = passesOf(p);
  if (before < 0 || before >= int(all.size())) return refuse(why, "No such pass");
  all[std::size_t(before)].retract = int(with);
  return link(all, s, out, why);
}

bool reverseDirection(const Toolpath& p, const LinkSettings& s, Toolpath& out, std::string* why) {
  std::vector<Pass> all = passesOf(p);
  for (Pass& pass : all) {
    pass.path = reversed(pass.path);
    // Turned round, what was on its left is on its right.
    pass.leadsOnLeft = !pass.leadsOnLeft;
    pass.compensation = -pass.compensation;
  }
  return link(all, s, out, why);
}

// ---------------------------------------------------------- in-process stock

namespace {

const double kNone = std::numeric_limits<double>::infinity();

// A tool as heights over distances from its axis, close enough together
// that reading between them is as good as the outline itself.
struct Footprint {
  double radius = 0, step = 1;
  std::vector<double> height;
  Footprint(const ToolOutline& tool, double cell) {
    radius = tool.widest;
    const int n = std::max(64, int(std::ceil(radius / std::max(cell / 8, 1e-6))));
    step = radius > 0 ? radius / n : 1;
    for (int i = 0; i <= n; ++i) height.push_back(heightAt(tool, std::min(radius, i * step)));
  }
  double at(double r) const {
    if (r > radius) return kNone;
    const double f = r / step;
    const std::size_t i = std::min(std::size_t(f), height.size() - 2);
    const double a = height[i], b = height[i + 1];
    // Under an overhang the outline jumps; between a height and "nothing
    // there" there is nothing to read between.
    if (!std::isfinite(a) || !std::isfinite(b)) return std::isfinite(a) ? a : b;
    return a + (b - a) * (f - double(i));
  }
};

// Calls `f(ix, iy, distance)` for every cell whose middle is within `radius`
// of a point.
template <class F>
void cellsNear(const StockModel& s, double x, double y, double radius, F f) {
  const int i0 = std::max(0, int(std::floor((x - radius - s.x0) / s.cell))), i1 = std::min(s.nx - 1, int(std::floor((x + radius - s.x0) / s.cell)));
  const int j0 = std::max(0, int(std::floor((y - radius - s.y0) / s.cell))), j1 = std::min(s.ny - 1, int(std::floor((y + radius - s.y0) / s.cell)));
  for (int iy = j0; iy <= j1; ++iy)
    for (int ix = i0; ix <= i1; ++ix) {
      const double d = std::hypot(s.x0 + (ix + 0.5) * s.cell - x, s.y0 + (iy + 0.5) * s.cell - y);
      if (d <= radius) f(ix, iy, d);
    }
}

}  // namespace

StockModel stockFromMesh(const Mesh& mesh, double cell) {
  StockModel s;
  if (mesh.triangles.empty() || !(cell > 0)) return s;
  double lox = kNone, loy = kNone, hix = -kNone, hiy = -kNone;
  for (const gp_XYZ& p : mesh.points) {
    lox = std::min(lox, p.X()); hix = std::max(hix, p.X());
    loy = std::min(loy, p.Y()); hiy = std::max(hiy, p.Y());
  }
  s.x0 = lox; s.y0 = loy; s.cell = cell;
  s.nx = std::max(1, int(std::ceil((hix - lox) / cell - 1e-9)));
  s.ny = std::max(1, int(std::ceil((hiy - loy) / cell - 1e-9)));
  s.top.assign(std::size_t(s.nx) * std::size_t(s.ny), -kNone);
  s.bottom.assign(std::size_t(s.nx) * std::size_t(s.ny), kNone);
  for (const auto& t : mesh.triangles) {
    const gp_XYZ& a = mesh.points[std::size_t(t[0])];
    const gp_XYZ& b = mesh.points[std::size_t(t[1])];
    const gp_XYZ& c = mesh.points[std::size_t(t[2])];
    const double det = (b.X() - a.X()) * (c.Y() - a.Y()) - (c.X() - a.X()) * (b.Y() - a.Y());
    if (std::fabs(det) < 1e-14) continue;          // seen edge-on: it covers no cell
    const int i0 = std::max(0, int(std::floor((std::min({a.X(), b.X(), c.X()}) - s.x0) / cell)));
    const int i1 = std::min(s.nx - 1, int(std::floor((std::max({a.X(), b.X(), c.X()}) - s.x0) / cell)));
    const int j0 = std::max(0, int(std::floor((std::min({a.Y(), b.Y(), c.Y()}) - s.y0) / cell)));
    const int j1 = std::min(s.ny - 1, int(std::floor((std::max({a.Y(), b.Y(), c.Y()}) - s.y0) / cell)));
    for (int iy = j0; iy <= j1; ++iy)
      for (int ix = i0; ix <= i1; ++ix) {
        // Where the middle of the cell lies in the triangle, as shares of
        // its three corners; outside when a share is negative.
        const double px = s.x0 + (ix + 0.5) * cell, py = s.y0 + (iy + 0.5) * cell;
        const double u = ((px - a.X()) * (c.Y() - a.Y()) - (c.X() - a.X()) * (py - a.Y())) / det;
        const double v = ((b.X() - a.X()) * (py - a.Y()) - (px - a.X()) * (b.Y() - a.Y())) / det;
        if (u < -1e-9 || v < -1e-9 || u + v > 1 + 1e-9) continue;
        const double z = a.Z() + u * (b.Z() - a.Z()) + v * (c.Z() - a.Z());
        const std::size_t k = std::size_t(s.index(ix, iy));
        s.top[k] = std::max(s.top[k], z);
        s.bottom[k] = std::min(s.bottom[k], z);
      }
  }
  return s;
}

double stockVolume(const StockModel& s) {
  double sum = 0;
  for (std::size_t k = 0; k < s.top.size(); ++k)
    if (s.top[k] > s.bottom[k]) sum += s.top[k] - s.bottom[k];
  return sum * s.cell * s.cell;
}

CutResult cutStock(StockModel& s, const Toolpath& p, const ToolOutline& tool, const gp_Trsf* place) {
  CutResult result;
  if (s.empty() || tool.pieces.empty()) return result;
  const Footprint foot(tool, s.cell);
  const double area = s.cell * s.cell;
  // The tool standing at one place, pointing down (from above) or up (the
  // part turned over): every cell under it is cut down to it.
  auto stamp = [&](const gp_Pnt& tip, bool fromAbove, bool cutting, bool& hit) {
    cellsNear(s, tip.X(), tip.Y(), foot.radius, [&](int ix, int iy, double d) {
      const double h = foot.at(d);
      if (!std::isfinite(h)) return;
      const std::size_t k = std::size_t(s.index(ix, iy));
      if (!(s.top[k] > s.bottom[k])) return;
      if (fromAbove) {
        const double to = tip.Z() + h;
        if (to >= s.top[k]) return;
        hit = true;
        if (!cutting) return;
        result.volume += (s.top[k] - std::max(to, s.bottom[k])) * area;
        s.top[k] = std::max(to, s.bottom[k]);
      } else {
        const double to = tip.Z() - h;
        if (to <= s.bottom[k]) return;
        hit = true;
        if (!cutting) return;
        result.volume += (std::min(to, s.top[k]) - s.bottom[k]) * area;
        s.bottom[k] = std::min(to, s.top[k]);
      }
    });
  };
  gp_Pnt pos;
  bool placed = false;
  auto run = [&](const Move& m) {
    if (!isMotion(m.kind)) return;
    const gp_Pnt from = pos;
    const bool had = placed;
    pos = m.to;
    placed = true;
    gp_Vec axis(m.axis);
    if (place) axis.Transform(*place);
    const double az = axis.Magnitude() > 0 ? axis.Z() / axis.Magnitude() : 0;
    if (std::fabs(az) < 1 - 1e-6) { ++result.skipped; return; }
    const bool cutting = m.kind != Move::Kind::Rapid;
    // Stood at places half a cell apart along the move, so no cell under
    // its way is stepped over.
    const double len = had ? moveLength(from, m) : 0;
    const int n = std::max(1, int(std::ceil(len / (s.cell / 2))));
    bool hit = false;
    for (int k = had ? 0 : n; k <= n; ++k) {
      gp_Pnt q = had ? moveAt(from, m, double(k) / n) : m.to;
      if (place) q.Transform(*place);
      stamp(q, az > 0, cutting, hit);
    }
    if (!cutting && hit) ++result.rapidsInStock;
  };
  for (const Move& m : p.moves) {
    if (m.kind == Move::Kind::Cycle) {
      if (m.cycle < 0 || m.cycle >= int(p.cycles.size())) continue;
      for (Move part : expandCycle(p.cycles[std::size_t(m.cycle)])) { part.axis = m.axis; run(part); }
    } else run(m);
  }
  return result;
}

double dropTool(const StockModel& s, const ToolOutline& tool, double x, double y) {
  if (s.empty() || tool.pieces.empty()) return -kNone;
  const Footprint foot(tool, s.cell);
  double lowest = -kNone;
  cellsNear(s, x, y, foot.radius, [&](int ix, int iy, double d) {
    const double h = foot.at(d);
    const std::size_t k = std::size_t(s.index(ix, iy));
    if (std::isfinite(h) && s.top[k] > s.bottom[k]) lowest = std::max(lowest, s.top[k] - h);
  });
  return lowest;
}

double highestAlong(const StockModel& s, const gp_Pnt& a, const gp_Pnt& b, double radius) {
  if (s.empty()) return -kNone;
  double highest = -kNone;
  const double len = std::hypot(b.X() - a.X(), b.Y() - a.Y());
  const int n = std::max(1, int(std::ceil(len / (s.cell / 2))));
  // Wide enough to take in the cell a point stands in even for a tool of no
  // width.
  const double reach = std::max(radius, s.cell * 0.71);
  for (int k = 0; k <= n; ++k) {
    const double t = double(k) / n;
    cellsNear(s, a.X() + (b.X() - a.X()) * t, a.Y() + (b.Y() - a.Y()) * t, reach, [&](int ix, int iy, double) {
      const std::size_t c = std::size_t(s.index(ix, iy));
      if (s.top[c] > s.bottom[c]) highest = std::max(highest, s.top[c]);
    });
  }
  return highest;
}

std::vector<double> remaining(const StockModel& stock, const StockModel& model) {
  std::vector<double> left;
  if (stock.nx != model.nx || stock.ny != model.ny) return left;
  left.assign(stock.top.size(), 0.0);
  for (std::size_t k = 0; k < stock.top.size(); ++k) {
    if (!(stock.top[k] > stock.bottom[k])) continue;
    // Over the part: what stands above it. Beside the part: all of it.
    const double floor = model.top[k] > model.bottom[k] ? model.top[k] : stock.bottom[k];
    left[k] = std::max(0.0, stock.top[k] - floor);
  }
  return left;
}

Mesh stockMesh(const StockModel& s) {
  Mesh mesh;
  if (s.empty()) return mesh;
  mesh.faces.emplace_back();
  auto quad = [&](const gp_XYZ& a, const gp_XYZ& b, const gp_XYZ& c, const gp_XYZ& d) {
    const int base = int(mesh.points.size());
    mesh.points.push_back(a); mesh.points.push_back(b); mesh.points.push_back(c); mesh.points.push_back(d);
    mesh.triangles.push_back({base, base + 1, base + 2});
    mesh.triangles.push_back({base, base + 2, base + 3});
    mesh.face.push_back(0);
    mesh.face.push_back(0);
  };
  // What a neighbouring cell shows of this one: from `lo` up to `hi`.
  auto wall = [&](double xa, double ya, double xb, double yb, double lo, double hi) {
    if (hi - lo > 1e-12) quad(gp_XYZ(xa, ya, lo), gp_XYZ(xb, yb, lo), gp_XYZ(xb, yb, hi), gp_XYZ(xa, ya, hi));
  };
  for (int iy = 0; iy < s.ny; ++iy)
    for (int ix = 0; ix < s.nx; ++ix) {
      if (!s.holds(ix, iy)) continue;
      const std::size_t k = std::size_t(s.index(ix, iy));
      const double x0 = s.x0 + ix * s.cell, x1 = x0 + s.cell, y0 = s.y0 + iy * s.cell, y1 = y0 + s.cell;
      const double top = s.top[k], bottom = s.bottom[k];
      quad(gp_XYZ(x0, y0, top), gp_XYZ(x1, y0, top), gp_XYZ(x1, y1, top), gp_XYZ(x0, y1, top));
      quad(gp_XYZ(x0, y0, bottom), gp_XYZ(x0, y1, bottom), gp_XYZ(x1, y1, bottom), gp_XYZ(x1, y0, bottom));
      // Each side shows where the cell beyond it is missing, stands lower,
      // or starts higher. The corners are given so each wall faces outward.
      struct Side { int dx, dy; double xa, ya, xb, yb; };
      const Side sides[4] = {{1, 0, x1, y0, x1, y1}, {-1, 0, x0, y1, x0, y0}, {0, 1, x1, y1, x0, y1}, {0, -1, x0, y0, x1, y0}};
      for (const Side& side : sides) {
        const int jx = ix + side.dx, jy = iy + side.dy;
        const bool there = jx >= 0 && jx < s.nx && jy >= 0 && jy < s.ny && s.holds(jx, jy);
        if (!there) { wall(side.xa, side.ya, side.xb, side.yb, bottom, top); continue; }
        const std::size_t n = std::size_t(s.index(jx, jy));
        wall(side.xa, side.ya, side.xb, side.yb, std::max(bottom, s.top[n]), top);
        wall(side.xa, side.ya, side.xb, side.yb, bottom, std::min(top, s.bottom[n]));
      }
    }
  return mesh;
}

}  // namespace fc::cam
