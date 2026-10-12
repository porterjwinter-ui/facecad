// Offsetting contours and regions of lines and arcs, and what clearing a
// region needs of it: the rings of successive offsets, the part a tool cannot
// reach, a contour clipped to where something holds.
//
// The exact way is the one a draughtsman would take: move every span over on
// its own, put an arc round every corner that opens, cut everything where it
// crosses, and keep what is the full distance from the original. What is kept
// is right by a test of distance, not by the order the pieces came in, so
// islands, regions that part in two and regions that vanish need nothing of
// their own.

#include "CamMill2D.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>

namespace fc::cam {
namespace {

const double kPi = 3.14159265358979323846;
const double kTwoPi = 2 * kPi;
const double kJoin = 1e-6;           // ends this near are one point
const double kValid = 1e-6;          // how much short of the full distance still counts as the full distance
// Pieces shorter than this are dropped. It has to stay above 1e-7: the core
// reads an arc whose ends are closer than that as one whole turn.
const double kTiny = 2e-7;
const double kInf = std::numeric_limits<double>::infinity();

double turned(double a) {            // into [0, 2 pi)
  a = std::fmod(a, kTwoPi);
  return a < 0 ? a + kTwoPi : a;
}

// A line or an arc in plan, with what the offsetting needs to remember of
// where it came from.
struct Piece {
  double x0 = 0, y0 = 0, x1 = 0, y1 = 0;
  bool   arc = false;
  double cx = 0, cy = 0, r = 0;
  bool   ccw = true;
  double a0 = 0, sweep = 0;          // arc: the angle at its start, and how far round (positive)
  int    source = -1;                // which raw piece it is a part of
  double t0 = 0, t1 = 1;             // and which part
  bool   join = false;               // an arc put in round a corner
  bool   cutter = false;             // cuts the others and is never kept
};

Piece pieceOf(const Span& s) {
  Piece p;
  p.x0 = s.from.X(); p.y0 = s.from.Y(); p.x1 = s.to.X(); p.y1 = s.to.Y();
  if (s.arc) {
    p.arc = true;
    p.cx = s.cx; p.cy = s.cy; p.ccw = s.ccw;
    p.r = std::hypot(p.x0 - p.cx, p.y0 - p.cy);
    p.a0 = std::atan2(p.y0 - p.cy, p.x0 - p.cx);
    p.sweep = sweepOf(s);
  }
  return p;
}

Piece arcPiece(double cx, double cy, double r, double a0, double sweep, bool ccw) {
  Piece p;
  p.arc = true; p.cx = cx; p.cy = cy; p.r = r; p.a0 = a0; p.sweep = sweep; p.ccw = ccw;
  const double a1 = a0 + (ccw ? sweep : -sweep);
  p.x0 = cx + r * std::cos(a0); p.y0 = cy + r * std::sin(a0);
  p.x1 = cx + r * std::cos(a1); p.y1 = cy + r * std::sin(a1);
  return p;
}

double lengthOf(const Piece& p) { return p.arc ? p.r * p.sweep : std::hypot(p.x1 - p.x0, p.y1 - p.y0); }

void at(const Piece& p, double t, double& x, double& y) {
  if (t <= 0) { x = p.x0; y = p.y0; return; }
  if (t >= 1) { x = p.x1; y = p.y1; return; }
  if (!p.arc) { x = p.x0 + (p.x1 - p.x0) * t; y = p.y0 + (p.y1 - p.y0) * t; return; }
  const double a = p.a0 + (p.ccw ? 1 : -1) * p.sweep * t;
  x = p.cx + p.r * std::cos(a); y = p.cy + p.r * std::sin(a);
}

void tangentAt(const Piece& p, double t, double& dx, double& dy) {
  if (!p.arc) {
    dx = p.x1 - p.x0; dy = p.y1 - p.y0;
    const double len = std::hypot(dx, dy);
    if (len > 0) { dx /= len; dy /= len; }
    return;
  }
  const double a = p.a0 + (p.ccw ? 1 : -1) * p.sweep * t;
  dx = p.ccw ? -std::sin(a) : std::sin(a);
  dy = p.ccw ? std::cos(a) : -std::cos(a);
}

Piece partOf(const Piece& p, double t0, double t1) {
  Piece q = p;
  at(p, t0, q.x0, q.y0);
  at(p, t1, q.x1, q.y1);
  if (p.arc) {
    q.a0 = p.a0 + (p.ccw ? 1 : -1) * p.sweep * t0;
    q.sweep = p.sweep * (t1 - t0);
  }
  q.t0 = p.t0 + (p.t1 - p.t0) * t0;
  q.t1 = p.t0 + (p.t1 - p.t0) * t1;
  return q;
}

Span spanOf(const Piece& p, double z) {
  Span s;
  s.from = gp_Pnt(p.x0, p.y0, z);
  s.to = gp_Pnt(p.x1, p.y1, z);
  s.arc = p.arc; s.cx = p.cx; s.cy = p.cy; s.ccw = p.ccw;
  return s;
}

// The point of a piece nearest (x, y), and how far off it is.
double nearestOn(const Piece& p, double x, double y, double& nx, double& ny, double* tOut = nullptr) {
  double t = 0;
  if (!p.arc) {
    const double dx = p.x1 - p.x0, dy = p.y1 - p.y0, len2 = dx * dx + dy * dy;
    t = len2 > 0 ? std::clamp(((x - p.x0) * dx + (y - p.y0) * dy) / len2, 0.0, 1.0) : 0.0;
    nx = p.x0 + t * dx; ny = p.y0 + t * dy;
  } else {
    const double angle = std::atan2(y - p.cy, x - p.cx);
    const double d = p.ccw ? turned(angle - p.a0) : turned(p.a0 - angle);
    if (d <= p.sweep) {
      t = p.sweep > 0 ? d / p.sweep : 0;
      nx = p.cx + p.r * std::cos(angle); ny = p.cy + p.r * std::sin(angle);
      // At the very centre every point of the arc is as near as any other.
      if (std::hypot(x - p.cx, y - p.cy) < 1e-14) { nx = p.x0; ny = p.y0; t = 0; }
    } else if (std::hypot(x - p.x0, y - p.y0) <= std::hypot(x - p.x1, y - p.y1)) {
      nx = p.x0; ny = p.y0; t = 0;
    } else {
      nx = p.x1; ny = p.y1; t = 1;
    }
  }
  if (tOut) *tOut = t;
  return std::hypot(x - nx, y - ny);
}

double distanceTo(const std::vector<Piece>& pieces, double x, double y) {
  double best = kInf, nx = 0, ny = 0;
  for (const Piece& p : pieces) best = std::min(best, nearestOn(p, x, y, nx, ny));
  return best;
}

// Is (x, y) on the piece? Gives where along it.
bool onPiece(const Piece& p, double x, double y, double& t) {
  double nx = 0, ny = 0;
  return nearestOn(p, x, y, nx, ny, &t) < 1e-7;
}

// Where two pieces meet. Pieces that lie along one another meet, for this,
// at each other's ends: cutting both there leaves stretches that are either
// the same or apart.
void meetings(const Piece& a, const Piece& b, std::vector<std::pair<double, double>>& out) {
  if (!a.arc && !b.arc) {
    const double ax = a.x1 - a.x0, ay = a.y1 - a.y0, bx = b.x1 - b.x0, by = b.y1 - b.y0;
    const double den = ax * by - ay * bx, la = std::hypot(ax, ay), lb = std::hypot(bx, by);
    if (la <= 0 || lb <= 0) return;
    if (std::fabs(den) < 1e-12 * la * lb) {
      if (std::fabs((b.x0 - a.x0) * ay - (b.y0 - a.y0) * ax) / la > 1e-8) return;      // side by side, apart
      out.emplace_back(b.x0, b.y0); out.emplace_back(b.x1, b.y1);
      out.emplace_back(a.x0, a.y0); out.emplace_back(a.x1, a.y1);
      return;
    }
    const double t = ((b.x0 - a.x0) * by - (b.y0 - a.y0) * bx) / den;
    out.emplace_back(a.x0 + t * ax, a.y0 + t * ay);
    return;
  }
  if (a.arc != b.arc) {
    const Piece& l = a.arc ? b : a;
    const Piece& c = a.arc ? a : b;
    double ux = l.x1 - l.x0, uy = l.y1 - l.y0;
    const double len = std::hypot(ux, uy);
    if (len <= 0) return;
    ux /= len; uy /= len;
    const double fx = l.x0 - c.cx, fy = l.y0 - c.cy;
    const double along = fx * ux + fy * uy, off = std::fabs(fx * uy - fy * ux);
    if (off > c.r + 1e-9) return;
    const double half = std::sqrt(std::max(0.0, c.r * c.r - off * off));
    // A line that only touches the circle meets it once.
    if (half < 1e-7) { out.emplace_back(l.x0 - along * ux, l.y0 - along * uy); return; }
    out.emplace_back(l.x0 + (-along + half) * ux, l.y0 + (-along + half) * uy);
    out.emplace_back(l.x0 + (-along - half) * ux, l.y0 + (-along - half) * uy);
    return;
  }
  const double dx = b.cx - a.cx, dy = b.cy - a.cy, d = std::hypot(dx, dy);
  if (d < 1e-9) {
    if (std::fabs(a.r - b.r) > 1e-8) return;
    out.emplace_back(b.x0, b.y0); out.emplace_back(b.x1, b.y1);
    out.emplace_back(a.x0, a.y0); out.emplace_back(a.x1, a.y1);
    return;
  }
  if (d > a.r + b.r + 1e-9 || d < std::fabs(a.r - b.r) - 1e-9) return;
  const double along = (a.r * a.r - b.r * b.r + d * d) / (2 * d);
  const double half = std::sqrt(std::max(0.0, a.r * a.r - along * along));
  const double mx = a.cx + along * dx / d, my = a.cy + along * dy / d;
  if (half < 1e-7) { out.emplace_back(mx, my); return; }
  out.emplace_back(mx - half * dy / d, my + half * dx / d);
  out.emplace_back(mx + half * dy / d, my - half * dx / d);
}

void boxOf(const Piece& p, double& xl, double& yl, double& xh, double& yh) {
  if (p.arc) { xl = p.cx - p.r; xh = p.cx + p.r; yl = p.cy - p.r; yh = p.cy + p.r; return; }
  xl = std::min(p.x0, p.x1); xh = std::max(p.x0, p.x1);
  yl = std::min(p.y0, p.y1); yh = std::max(p.y0, p.y1);
}

// Every piece cut wherever another crosses it. Cutters cut and are left out.
std::vector<Piece> cutApart(const std::vector<Piece>& raw) {
  const std::size_t n = raw.size();
  std::vector<std::vector<double>> cuts(n);
  struct Box { double xl, yl, xh, yh; };
  std::vector<Box> box(n);
  std::vector<std::size_t> order(n);
  for (std::size_t i = 0; i < n; ++i) { boxOf(raw[i], box[i].xl, box[i].yl, box[i].xh, box[i].yh); order[i] = i; }
  // Sorted along X, a piece need only be tried against those that begin
  // before it ends.
  std::sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) { return box[a].xl < box[b].xl; });
  std::vector<std::pair<double, double>> pts;
  for (std::size_t oi = 0; oi < n; ++oi) {
    const std::size_t i = order[oi];
    for (std::size_t oj = oi + 1; oj < n; ++oj) {
      const std::size_t j = order[oj];
      if (box[j].xl > box[i].xh + 1e-7) break;
      if (box[j].yl > box[i].yh + 1e-7 || box[j].yh < box[i].yl - 1e-7) continue;
      if (raw[i].cutter && raw[j].cutter) continue;
      pts.clear();
      meetings(raw[i], raw[j], pts);
      for (const auto& p : pts) {
        double ti = 0, tj = 0;
        if (!onPiece(raw[i], p.first, p.second, ti) || !onPiece(raw[j], p.first, p.second, tj)) continue;
        cuts[i].push_back(ti);
        cuts[j].push_back(tj);
      }
    }
  }
  std::vector<Piece> out;
  for (std::size_t i = 0; i < n; ++i) {
    if (raw[i].cutter) continue;
    const double len = lengthOf(raw[i]);
    if (len < kTiny) continue;
    std::vector<double>& c = cuts[i];
    std::sort(c.begin(), c.end());
    double from = 0;
    for (double t : c) {
      if ((t - from) * len < kTiny || (1 - t) * len < kTiny) continue;        // a cut at an end, or the same cut twice
      out.push_back(partOf(raw[i], from, t));
      from = t;
    }
    out.push_back(partOf(raw[i], from, 1));
  }
  return out;
}

// Pieces joined end to end into runs. Closed runs come back with `closed`
// set. Returns false when `wantClosed` and some run does not close.
struct Run { std::vector<Piece> pieces; bool closed = false; };
bool chain(const std::vector<Piece>& pieces, bool wantClosed, std::vector<Run>& out) {
  const std::size_t n = pieces.size();
  std::vector<bool> used(n, false);
  bool whole = true;
  auto follow = [&](std::size_t first) {
    Run run;
    std::size_t cur = first;
    used[cur] = true;
    run.pieces.push_back(pieces[cur]);
    for (;;) {
      const Piece& last = run.pieces.back();
      if (std::hypot(last.x1 - run.pieces.front().x0, last.y1 - run.pieces.front().y0) < kJoin) { run.closed = true; break; }
      double ex = 0, ey = 0;
      tangentAt(last, 1, ex, ey);
      std::size_t best = n;
      double bestTurn = kInf;
      for (std::size_t j = 0; j < n; ++j) {
        if (used[j] || std::hypot(pieces[j].x0 - last.x1, pieces[j].y0 - last.y1) >= kJoin) continue;
        // Of several that leave from here, the one that carries straightest on.
        double sx = 0, sy = 0;
        tangentAt(pieces[j], 0, sx, sy);
        const double turn = std::fabs(std::atan2(ex * sy - ey * sx, ex * sx + ey * sy));
        if (turn < bestTurn) { bestTurn = turn; best = j; }
      }
      if (best == n) break;
      used[best] = true;
      run.pieces.push_back(pieces[best]);
    }
    if (!run.closed && wantClosed) whole = false;
    out.push_back(run);
  };
  // Open runs first, each from the piece nothing leads into; what is then
  // left goes round.
  if (!wantClosed)
    for (std::size_t i = 0; i < n; ++i) {
      if (used[i]) continue;
      bool led = false;
      for (std::size_t j = 0; j < n && !led; ++j)
        led = j != i && std::hypot(pieces[j].x1 - pieces[i].x0, pieces[j].y1 - pieces[i].y0) < kJoin;
      if (!led) follow(i);
    }
  for (std::size_t i = 0; i < n; ++i) if (!used[i]) follow(i);
  return whole;
}

// Neighbours in a run that are parts of one raw piece, back in one piece.
void rejoin(std::vector<Piece>& run) {
  std::vector<Piece> out;
  for (const Piece& p : run) {
    if (!out.empty() && out.back().source == p.source && p.source >= 0 && std::fabs(out.back().t1 - p.t0) < 1e-12) {
      Piece& last = out.back();
      last.x1 = p.x1; last.y1 = p.y1; last.t1 = p.t1;
      if (last.arc) last.sweep += p.sweep;
      continue;
    }
    out.push_back(p);
  }
  run = std::move(out);
}

Contour contourOf(const Run& run, double z) {
  Contour c;
  c.closed = run.closed;
  for (const Piece& p : run.pieces) {
    Span s = spanOf(p, z);
    if (!c.spans.empty()) s.from = c.spans.back().to;       // exactly end to end, whatever the last digits said
    c.spans.push_back(s);
  }
  if (c.closed && c.spans.size() > 1) c.spans.back().to = c.spans.front().from;
  return c;
}

// Straight spans that carry straight on, as one.
void mergeLines(Contour& c) {
  std::vector<Span> out;
  auto carriesOn = [](const Span& a, const Span& b) {
    if (a.arc || b.arc) return false;
    const double ax = a.to.X() - a.from.X(), ay = a.to.Y() - a.from.Y(), bx = b.to.X() - b.from.X(), by = b.to.Y() - b.from.Y();
    const double la = std::hypot(ax, ay), lb = std::hypot(bx, by);
    if (la <= 0 || lb <= 0 || std::fabs(a.to.Z() - a.from.Z()) > 1e-12 || std::fabs(b.to.Z() - b.from.Z()) > 1e-12) return false;
    return std::fabs(ax * by - ay * bx) < 1e-10 * la * lb && ax * bx + ay * by > 0;
  };
  for (const Span& s : c.spans) {
    if (!out.empty() && carriesOn(out.back(), s)) out.back().to = s.to;
    else out.push_back(s);
  }
  if (c.closed && out.size() > 2 && carriesOn(out.back(), out.front())) {
    out.front().from = out.back().from;
    out.pop_back();
  }
  c.spans = std::move(out);
}

struct Source { std::vector<Span> spans; bool closed = false; };

// The offset proper. `d` is to the left of every source. With `region` the
// sources are its loops and what is kept must also be on the right side of
// it. False when the pieces did not come out whole, with what there is in
// `out` all the same.
bool offsetExact(const std::vector<Source>& sources, double d, const Region* region, CornerStyle corners, double z,
                 std::vector<Contour>& out) {
  const double r = std::fabs(d);
  std::vector<Piece> original, raw;
  auto add = [&](Piece p) {
    p.source = int(raw.size());
    raw.push_back(p);
  };
  for (const Source& src : sources) {
    std::vector<Span> spans;
    for (const Span& s : src.spans) if (lengthOf(s) > kTiny) spans.push_back(s);
    const std::size_t n = spans.size();
    for (std::size_t i = 0; i < n; ++i) {
      const Span& s = spans[i];
      const Piece p = pieceOf(s);
      original.push_back(p);
      double tx = 0, ty = 0;
      // The span itself, moved over.
      if (!p.arc) {
        tangentAt(p, 0, tx, ty);
        Piece q = p;
        q.x0 -= ty * d; q.y0 += tx * d; q.x1 -= ty * d; q.y1 += tx * d;
        add(q);
      } else {
        // To the left of a counter-clockwise arc is toward its centre. An
        // arc drawn in past its centre has nothing the full distance away.
        const double nr = p.ccw ? p.r - d : p.r + d;
        if (nr > kTiny) add(arcPiece(p.cx, p.cy, nr, p.a0, p.sweep, p.ccw));
      }
      // The corner after it: an arc about the corner where the two offsets
      // have come apart. Where they overlap instead they cut each other.
      const bool last = i + 1 == n;
      if (last && !src.closed) continue;
      const Span& next = spans[last ? 0 : i + 1];
      double ax = 0, ay = 0, bx = 0, by = 0;
      directionAt(s, 1, ax, ay);
      directionAt(next, 0, bx, by);
      const double cross = ax * by - ay * bx, dot = ax * bx + ay * by;
      if (std::fabs(cross) < 1e-9 && dot > 0) continue;
      const bool turnsLeft = std::fabs(cross) < 1e-9 ? d < 0 : cross > 0;        // a full turn back opens on either side
      if (turnsLeft == (d > 0)) continue;
      const double vx = s.to.X(), vy = s.to.Y();
      const double a0 = std::atan2(ax * d, -ay * d), a1 = std::atan2(bx * d, -by * d);
      const double sweep = turnsLeft ? turned(a1 - a0) : turned(a0 - a1);
      if (r * sweep < kTiny) continue;
      Piece j = arcPiece(vx, vy, r, a0, sweep, turnsLeft);
      j.join = true;
      add(j);
    }
    if (!src.closed && n > 0) {
      // Round each open end a circle that cuts and is not kept: where the
      // offset of another stretch comes within reach of the end, it stops.
      for (const gp_Pnt& e : {spans.front().from, spans.back().to}) {
        Piece cap = arcPiece(e.X(), e.Y(), r, 0, kTwoPi, true);
        cap.cutter = true;
        add(cap);
      }
    }
  }
  if (original.empty()) return true;

  bool trouble = false;
  auto good = [&](const Piece& p, double t) {
    double x = 0, y = 0;
    at(p, t, x, y);
    return distanceTo(original, x, y) >= r - kValid;
  };
  std::vector<Piece> kept;
  for (const Piece& p : cutApart(raw)) {
    const bool mid = good(p, 0.5);
    // Between two cuts a piece is all good or all not. One that is not sure
    // was missed by a cut.
    if (good(p, 0.25) != mid || good(p, 0.75) != mid) trouble = true;
    if (!mid) continue;
    if (region) {
      double x = 0, y = 0;
      at(p, 0.5, x, y);
      if (inside(*region, x, y) != (d > 0)) continue;
    }
    kept.push_back(p);
  }
  // Two that lie on one another: going opposite ways they are the two sides
  // of a strip that has closed to nothing, and both go; going the same way
  // one is enough.
  std::vector<bool> gone(kept.size(), false);
  for (std::size_t i = 0; i < kept.size(); ++i) {
    if (gone[i]) continue;
    double mx = 0, my = 0;
    at(kept[i], 0.5, mx, my);
    for (std::size_t j = i + 1; j < kept.size(); ++j) {
      if (gone[j]) continue;
      double nx = 0, ny = 0;
      at(kept[j], 0.5, nx, ny);
      if (std::hypot(mx - nx, my - ny) >= kJoin) continue;
      const Piece& a = kept[i];
      const Piece& b = kept[j];
      const bool same = std::hypot(a.x0 - b.x0, a.y0 - b.y0) < kJoin && std::hypot(a.x1 - b.x1, a.y1 - b.y1) < kJoin;
      const bool opposite = std::hypot(a.x0 - b.x1, a.y0 - b.y1) < kJoin && std::hypot(a.x1 - b.x0, a.y1 - b.y0) < kJoin;
      if (opposite && !same) { gone[i] = gone[j] = true; break; }
      if (same) gone[j] = true;
    }
  }
  std::vector<Piece> left;
  for (std::size_t i = 0; i < kept.size(); ++i) if (!gone[i]) left.push_back(kept[i]);

  bool allClosed = true;
  for (const Source& src : sources) allClosed = allClosed && src.closed;
  std::vector<Run> runs;
  if (!chain(left, allClosed, runs)) trouble = true;
  if (!allClosed) {
    // In the order they lie along what they were offset from.
    std::stable_sort(runs.begin(), runs.end(), [](const Run& a, const Run& b) {
      const Piece& p = a.pieces.front();
      const Piece& q = b.pieces.front();
      return p.source != q.source ? p.source < q.source : p.t0 < q.t0;
    });
  }
  for (Run& run : runs) {
    rejoin(run.pieces);
    if (corners == CornerStyle::Sharp) {
      // A corner arc that survived whole runs on to the point its two
      // neighbours would meet at, unless that point is far off.
      std::vector<Piece> sharp;
      for (const Piece& p : run.pieces) {
        const bool whole = p.join && p.t0 <= 0 && p.t1 >= 1;
        if (!whole || p.sweep > kTwoPi / 3 + 1e-9) { sharp.push_back(p); continue; }
        double mx = 0, my = 0;
        at(p, 0.5, mx, my);
        const double reach = 1 / std::cos(p.sweep / 2);
        const double px = p.cx + (mx - p.cx) * reach, py = p.cy + (my - p.cy) * reach;
        Piece a, b;
        a.x0 = p.x0; a.y0 = p.y0; a.x1 = px; a.y1 = py;
        b.x0 = px; b.y0 = py; b.x1 = p.x1; b.y1 = p.y1;
        sharp.push_back(a);
        sharp.push_back(b);
      }
      run.pieces = std::move(sharp);
    }
    Contour c = contourOf(run, z);
    mergeLines(c);
    if (c.spans.empty()) continue;
    // A loop with no area to speak of is a strip that closed up.
    if (c.closed && std::fabs(signedArea(c)) < 1e-6 * std::max(1.0, lengthOf(c))) continue;
    out.push_back(c);
  }
  return !trouble;
}

void boxOfLoops(const std::vector<Contour>& loops, double& xl, double& yl, double& xh, double& yh) {
  xl = yl = kInf; xh = yh = -kInf;
  for (const Contour& c : loops)
    for (const Span& s : c.spans) {
      double a, b, cc, d;
      boxOf(pieceOf(s), a, b, cc, d);
      xl = std::min(xl, a); yl = std::min(yl, b); xh = std::max(xh, cc); yh = std::max(yh, d);
    }
}

double heightOf(const std::vector<Contour>& loops) {
  for (const Contour& c : loops) if (!c.spans.empty()) return c.spans.front().from.Z();
  return 0;
}

// The fallback: the distance to the region's edge, counted negative outside
// it, sampled over a grid; the line where it equals `d` traced through the
// grid's cells; each point of that line then pulled onto the true offset,
// and arcs fitted back. It cannot fail, and it is right to `tolerance`
// except that it rounds what is smaller than a cell.
void offsetByGrid(const Region& r, double d, double tolerance, double z, std::vector<Contour>& out) {
  std::vector<Piece> edge;
  for (const Contour& c : r.loops) for (const Span& s : c.spans) edge.push_back(pieceOf(s));
  if (edge.empty()) return;
  double xl, yl, xh, yh;
  boxOfLoops(r.loops, xl, yl, xh, yh);
  const double grow = std::max(0.0, -d);
  const double extent = std::max(xh - xl, yh - yl) + 2 * grow;
  const double h = std::max(extent / 384, std::max(tolerance, 1e-6));
  xl -= grow + 2 * h; yl -= grow + 2 * h; xh += grow + 2 * h; yh += grow + 2 * h;
  const int nx = std::max(2, int(std::ceil((xh - xl) / h))), ny = std::max(2, int(std::ceil((yh - yl) / h)));
  auto depth = [&](double x, double y) {
    const double dist = distanceTo(edge, x, y);
    return (inside(r, x, y) ? dist : -dist) - d;
  };
  std::vector<double> v(std::size_t(nx + 1) * std::size_t(ny + 1));
  auto node = [&](int i, int j) -> double& { return v[std::size_t(j) * std::size_t(nx + 1) + std::size_t(i)]; };
  for (int j = 0; j <= ny; ++j)
    for (int i = 0; i <= nx; ++i) node(i, j) = depth(xl + i * h, yl + j * h);

  // An edge of the grid by number: the one going right from a node, or up.
  auto across = [&](int i, int j) { return 2 * (long(j) * (nx + 1) + i); };
  auto upward = [&](int i, int j) { return 2 * (long(j) * (nx + 1) + i) + 1; };
  std::map<long, long> next;
  std::map<long, gp_Pnt> where;
  for (int j = 0; j < ny; ++j)
    for (int i = 0; i < nx; ++i) {
      const double v0 = node(i, j), v1 = node(i + 1, j), v2 = node(i + 1, j + 1), v3 = node(i, j + 1);
      const int code = (v0 > 0 ? 1 : 0) | (v1 > 0 ? 2 : 0) | (v2 > 0 ? 4 : 0) | (v3 > 0 ? 8 : 0);
      if (code == 0 || code == 15) continue;
      const long B = across(i, j), T = across(i, j + 1), L = upward(i, j), R = upward(i + 1, j);
      const double x0 = xl + i * h, y0 = yl + j * h;
      auto cut = [](double a, double b) { return a / (a - b); };       // where between two nodes the value passes 0
      where[B] = gp_Pnt(x0 + h * cut(v0, v1), y0, z);
      where[T] = gp_Pnt(x0 + h * cut(v3, v2), y0 + h, z);
      where[L] = gp_Pnt(x0, y0 + h * cut(v0, v3), z);
      where[R] = gp_Pnt(x0 + h, y0 + h * cut(v1, v2), z);
      // Each crossing of the cell, from the edge it comes in by to the one
      // it leaves by, the inside on its left.
      const bool middle = (v0 + v1 + v2 + v3) / 4 > 0;
      switch (code) {
        case 1: next[B] = L; break;
        case 2: next[R] = B; break;
        case 4: next[T] = R; break;
        case 8: next[L] = T; break;
        case 3: next[R] = L; break;
        case 6: next[T] = B; break;
        case 12: next[L] = R; break;
        case 9: next[B] = T; break;
        case 14: next[L] = B; break;
        case 13: next[B] = R; break;
        case 11: next[R] = T; break;
        case 7: next[T] = L; break;
        case 5: if (middle) { next[B] = R; next[T] = L; } else { next[B] = L; next[T] = R; } break;
        case 10: if (middle) { next[L] = B; next[R] = T; } else { next[R] = B; next[L] = T; } break;
      }
    }
  std::map<long, bool> done;
  for (const auto& start : next) {
    if (done[start.first]) continue;
    std::vector<gp_Pnt> pts;
    long e = start.first;
    bool closed = false;
    while (!done[e]) {
      done[e] = true;
      pts.push_back(where[e]);
      const auto to = next.find(e);
      if (to == next.end()) break;
      e = to->second;
      if (e == start.first) { closed = true; break; }
    }
    if (!closed || pts.size() < 3) continue;
    for (gp_Pnt& p : pts) {
      // Along the line to the nearest point of the edge, the distance
      // changes one for one: a step of what is missing lands on the offset.
      for (int k = 0; k < 3; ++k) {
        double best = kInf, bx = 0, by = 0;
        for (const Piece& q : edge) {
          double qx = 0, qy = 0;
          const double dist = nearestOn(q, p.X(), p.Y(), qx, qy);
          if (dist < best) { best = dist; bx = qx; by = qy; }
        }
        if (best < 1e-12) break;
        const double sign = inside(r, p.X(), p.Y()) ? 1 : -1;
        const double miss = d - sign * best;
        p = gp_Pnt(p.X() + sign * miss * (p.X() - bx) / best, p.Y() + sign * miss * (p.Y() - by) / best, z);
      }
    }
    Contour c = fitArcs(pts, true, std::max(tolerance, 1e-6));
    c.closed = true;
    if (!c.spans.empty()) out.push_back(c);
  }
}

// Cumulative lengths, for walking a contour by distance without starting
// from its beginning each time.
struct Walk {
  const Contour& c;
  std::vector<double> upTo;          // the distance at which each span ends
  explicit Walk(const Contour& contour) : c(contour) {
    double sum = 0;
    for (const Span& s : c.spans) { sum += lengthOf(s); upTo.push_back(sum); }
  }
  double length() const { return upTo.empty() ? 0 : upTo.back(); }
  gp_Pnt at(double distance) const {
    if (c.spans.empty()) return gp_Pnt();
    const std::size_t i = std::min(std::size_t(std::lower_bound(upTo.begin(), upTo.end(), distance) - upTo.begin()), c.spans.size() - 1);
    const double before = i == 0 ? 0 : upTo[i - 1], len = upTo[i] - before;
    return pointAt(c.spans[i], len > 0 ? std::clamp((distance - before) / len, 0.0, 1.0) : 0.0);
  }
};

std::vector<Source> sourcesOf(const Region& r) {
  std::vector<Source> s;
  for (const Contour& c : r.loops) s.push_back({c.spans, true});
  return s;
}

// How many of the other loops each loop lies inside.
std::vector<int> depthsOf(const std::vector<Contour>& loops) {
  std::vector<int> depth(loops.size(), 0);
  for (std::size_t i = 0; i < loops.size(); ++i) {
    if (loops[i].spans.empty()) continue;
    const gp_Pnt p = pointAt(loops[i].spans.front(), 0.5);
    for (std::size_t j = 0; j < loops.size(); ++j) {
      if (j == i) continue;
      Region one;
      one.loops.push_back(loops[j]);
      if (inside(one, p.X(), p.Y())) ++depth[i];
    }
  }
  return depth;
}

}  // namespace

// ------------------------------------------------------------------- regions

Region regionOf(const std::vector<Contour>& closedLoops) {
  Region r;
  const std::vector<int> depth = depthsOf(closedLoops);
  for (std::size_t i = 0; i < closedLoops.size(); ++i) {
    if (closedLoops[i].spans.empty()) continue;
    Contour c = closedLoops[i];
    c.closed = true;
    const bool wantCcw = depth[i] % 2 == 0;
    r.loops.push_back((signedArea(c) > 0) == wantCcw ? c : reversed(c));
  }
  return r;
}

std::vector<Region> regionsOf(const std::vector<Contour>& closedLoops) {
  std::vector<Contour> loops;
  for (const Contour& c : closedLoops) if (!c.spans.empty()) loops.push_back(c);
  const std::vector<int> depth = depthsOf(loops);
  std::vector<Region> out;
  std::vector<std::size_t> outline;          // the loop each region began from
  auto turnedTo = [](Contour c, bool ccw) {
    c.closed = true;
    return (signedArea(c) > 0) == ccw ? c : reversed(c);
  };
  for (std::size_t i = 0; i < loops.size(); ++i)
    if (depth[i] % 2 == 0) {
      Region r;
      r.loops.push_back(turnedTo(loops[i], true));
      out.push_back(r);
      outline.push_back(i);
    }
  for (std::size_t i = 0; i < loops.size(); ++i) {
    if (depth[i] % 2 == 0) continue;
    // A hole belongs to the outline just outside it: the one a level up
    // that it lies in.
    const gp_Pnt p = pointAt(loops[i].spans.front(), 0.5);
    for (std::size_t k = 0; k < out.size(); ++k) {
      if (depth[outline[k]] != depth[i] - 1) continue;
      Region one;
      one.loops.push_back(out[k].loops.front());
      if (!inside(one, p.X(), p.Y())) continue;
      out[k].loops.push_back(turnedTo(loops[i], false));
      break;
    }
  }
  return out;
}

// ------------------------------------------------------------------- offsets

bool offsetRegion(const Region& r, double inward, CornerStyle corners, double tolerance,
                  std::vector<Contour>& out, bool* fellBack) {
  if (fellBack) *fellBack = false;
  const Region turned = regionOf(r.loops);
  if (turned.loops.empty()) return true;
  const double z = heightOf(turned.loops);
  if (std::fabs(inward) < kTiny) {
    out.insert(out.end(), turned.loops.begin(), turned.loops.end());
    return true;
  }
  std::vector<Contour> exact;
  if (offsetExact(sourcesOf(turned), inward, &turned, corners, z, exact)) {
    out.insert(out.end(), exact.begin(), exact.end());
    return true;
  }
  if (fellBack) *fellBack = true;
  offsetByGrid(turned, inward, tolerance, z, out);
  return true;
}

std::vector<Contour> offsetContour(const Contour& c, double left, CornerStyle corners, double tolerance, bool* fellBack) {
  std::vector<Contour> out;
  if (fellBack) *fellBack = false;
  if (c.spans.empty()) return out;
  if (std::fabs(left) < kTiny) { out.push_back(c); return out; }
  if (c.closed) {
    // As the edge of what it goes round: to the left of a counter-clockwise
    // loop is into it. The loops come back turned as a region's are, and
    // are put back the way this one ran.
    const bool ccw = signedArea(c) > 0;
    Region r;
    r.loops.push_back(c);
    std::vector<Contour> loops;
    offsetRegion(r, ccw ? left : -left, corners, tolerance, loops, fellBack);
    for (const Contour& l : loops) out.push_back((signedArea(l) > 0) == ccw ? l : reversed(l));
    return out;
  }
  const double z = c.spans.front().from.Z();
  if (offsetExact({Source{c.spans, false}}, left, nullptr, corners, z, out)) return out;
  if (fellBack) *fellBack = true;
  // Again on straight chords: nothing can touch without crossing then.
  std::vector<Contour> again;
  const std::vector<gp_Pnt> pts = flatten(c, std::max(tolerance, 1e-6));
  Source chords;
  for (std::size_t i = 0; i + 1 < pts.size(); ++i) {
    Span s;
    s.from = pts[i]; s.to = pts[i + 1];
    chords.spans.push_back(s);
  }
  offsetExact({chords}, left, nullptr, corners, z, again);
  for (Contour& a : again) a = smoothed(a, std::max(tolerance, 1e-6));
  return again;
}

bool roundedRegion(const Region& r, double radius, double tolerance, std::vector<Contour>& out) {
  if (radius <= kTiny) {
    const Region turned = regionOf(r.loops);
    out.insert(out.end(), turned.loops.begin(), turned.loops.end());
    return true;
  }
  // In by the radius and out again: what the way in loses of a corner, the
  // way out gives back as an arc.
  std::vector<Contour> in;
  offsetRegion(r, radius, CornerStyle::Round, tolerance, in);
  if (in.empty()) return true;
  Region core;
  core.loops = in;
  return offsetRegion(core, -radius, CornerStyle::Round, tolerance, out);
}

double inradiusOf(const Region& r, double tolerance, gp_Pnt* deepest) {
  if (r.loops.empty()) return 0;
  double xl, yl, xh, yh;
  boxOfLoops(r.loops, xl, yl, xh, yh);
  double lo = 0, hi = std::min(xh - xl, yh - yl) / 2 + 1e-6;
  const double tol = std::max(tolerance, 1e-6);
  std::vector<Contour> at;
  gp_Pnt point = r.loops.front().spans.empty() ? gp_Pnt() : r.loops.front().spans.front().from;
  // What is left of the region drawn in by a distance is there or it is
  // not; halving between the two finds where it goes.
  while (hi - lo > tol) {
    const double mid = (lo + hi) / 2;
    at.clear();
    offsetRegion(r, mid, CornerStyle::Round, tol, at);
    if (at.empty()) hi = mid;
    else { lo = mid; point = at.front().spans.front().from; }
  }
  if (deepest) *deepest = point;
  return lo;
}

// --------------------------------------------------------------------- rings

std::vector<Ring> clearingRings(const Region& r, double first, double stepover, double reach, double tolerance, bool* fellBack) {
  std::vector<Ring> rings;
  if (fellBack) *fellBack = false;
  if (r.loops.empty() || stepover <= kTiny) return rings;
  double xl, yl, xh, yh;
  boxOfLoops(r.loops, xl, yl, xh, yh);
  const int most = int(std::min(xh - xl, yh - yl) / 2 / stepover) + 3;
  std::vector<int> lastLevel;        // the rings of the level before, as places in `rings`
  auto nearestOf = [&](const std::vector<int>& among, const gp_Pnt& p) {
    int best = -1;
    double bestD = kInf;
    for (int i : among) {
      const Contour& c = rings[std::size_t(i)].path;
      for (const Span& s : c.spans) {
        double nx = 0, ny = 0;
        const double d = nearestOn(pieceOf(s), p.X(), p.Y(), nx, ny);
        if (d < bestD) { bestD = d; best = i; }
      }
    }
    return best;
  };
  for (int level = 0; level <= most; ++level) {
    std::vector<Contour> loops;
    bool fell = false;
    offsetRegion(r, first + level * stepover, CornerStyle::Round, tolerance, loops, &fell);
    if (fell && fellBack) *fellBack = true;
    std::vector<int> thisLevel;
    for (const Contour& c : loops) {
      Ring ring;
      ring.path = c;
      ring.level = level;
      ring.parent = lastLevel.empty() ? -1 : nearestOf(lastLevel, c.spans.front().from);
      thisLevel.push_back(int(rings.size()));
      rings.push_back(ring);
    }
    // A step wider than the tool's radius can leave a strip down the middle
    // of a part that closes up before the next ring: every ring of the last
    // level that got no ring inside it gets one half a step in.
    if (!lastLevel.empty() && stepover > reach + kTiny) {
      std::vector<bool> has(rings.size(), false);
      for (int i : thisLevel) if (rings[std::size_t(i)].parent >= 0) has[std::size_t(rings[std::size_t(i)].parent)] = true;
      std::vector<Contour> between;
      bool any = false;
      for (int i : lastLevel) any = any || !has[std::size_t(i)];
      if (any) offsetRegion(r, first + (level - 0.5) * stepover, CornerStyle::Round, tolerance, between);
      for (const Contour& c : between) {
        const int parent = nearestOf(lastLevel, c.spans.front().from);
        if (parent < 0 || has[std::size_t(parent)]) continue;
        Ring ring;
        ring.path = c;
        ring.level = level;
        ring.parent = parent;
        ring.extra = true;
        rings.push_back(ring);
      }
    }
    if (thisLevel.empty()) break;
    lastLevel = thisLevel;
  }
  return rings;
}

std::vector<int> insideOut(const std::vector<Ring>& rings) {
  std::vector<int> order;
  std::vector<std::vector<int>> children(rings.size());
  for (std::size_t i = 0; i < rings.size(); ++i)
    if (rings[i].parent >= 0) children[std::size_t(rings[i].parent)].push_back(int(i));
  // Children before their parent, without recursion: a stack of what is
  // still to be opened.
  std::vector<std::pair<int, bool>> stack;
  for (std::size_t i = rings.size(); i-- > 0;) if (rings[i].parent < 0) stack.emplace_back(int(i), false);
  while (!stack.empty()) {
    const auto top = stack.back();
    stack.pop_back();
    if (top.second) { order.push_back(top.first); continue; }
    stack.emplace_back(top.first, true);
    const std::vector<int>& c = children[std::size_t(top.first)];
    for (std::size_t k = c.size(); k-- > 0;) stack.emplace_back(c[k], false);
  }
  return order;
}

Region unreachedBy(const Region& r, double diameter, double tolerance) {
  Region out;
  const Region whole = regionOf(r.loops);
  const double radius = diameter / 2;
  if (whole.loops.empty() || radius <= kTiny) return out;
  // Where the tool's centre can be, and from that what its edge covers.
  std::vector<Contour> centre, covered;
  offsetRegion(whole, radius, CornerStyle::Round, tolerance, centre);
  if (centre.empty()) return whole;
  Region core;
  core.loops = centre;
  offsetRegion(core, -radius, CornerStyle::Round, tolerance, covered);
  std::vector<Piece> wall, reach;
  for (const Contour& c : whole.loops) for (const Span& s : c.spans) wall.push_back(pieceOf(s));
  for (const Contour& c : covered) for (const Span& s : c.spans) reach.push_back(pieceOf(s));
  // The covered part touches the wall along stretches and leaves it in
  // arcs. What is not covered is edged by the wall where the two differ and
  // by those arcs, the other way round.
  const double near = 1e-5;
  std::vector<Piece> edge;
  for (const Piece& w : wall) {
    std::vector<double> cuts;
    for (const Piece& q : reach) {
      double t = 0, nx = 0, ny = 0;
      if (nearestOn(w, q.x0, q.y0, nx, ny, &t) < near) cuts.push_back(t);
      if (nearestOn(w, q.x1, q.y1, nx, ny, &t) < near) cuts.push_back(t);
    }
    std::sort(cuts.begin(), cuts.end());
    cuts.push_back(1);
    const double len = lengthOf(w);
    double from = 0;
    for (double t : cuts) {
      if ((t - from) * len < 10 * near) continue;
      const Piece part = partOf(w, from, t);
      from = t;
      double mx = 0, my = 0;
      at(part, 0.5, mx, my);
      if (distanceTo(reach, mx, my) > near) edge.push_back(part);
    }
  }
  for (const Piece& q : reach) {
    double mx = 0, my = 0;
    at(q, 0.5, mx, my);
    if (distanceTo(wall, mx, my) <= near || lengthOf(q) < 10 * near) continue;
    Piece back = q;
    std::swap(back.x0, back.x1);
    std::swap(back.y0, back.y1);
    if (back.arc) {
      back.a0 = q.a0 + (q.ccw ? q.sweep : -q.sweep);
      back.ccw = !q.ccw;
    }
    edge.push_back(back);
  }
  // Joined loosely: the two offsets that made the arcs each put their ends
  // a few digits off the wall.
  for (Piece& p : edge) p.source = -1;
  std::vector<Run> runs;
  {
    std::vector<bool> used(edge.size(), false);
    for (std::size_t i = 0; i < edge.size(); ++i) {
      if (used[i]) continue;
      Run run;
      run.pieces.push_back(edge[i]);
      used[i] = true;
      for (;;) {
        const Piece& last = run.pieces.back();
        // One piece closes only if it is a whole circle; more, when the last
        // comes back to the first.
        const bool mayClose = run.pieces.size() > 1 || (last.arc && last.sweep > kTwoPi - 1e-9);
        if (mayClose && std::hypot(last.x1 - run.pieces.front().x0, last.y1 - run.pieces.front().y0) < 20 * near) { run.closed = true; break; }
        std::size_t best = edge.size();
        double bestD = 20 * near;
        for (std::size_t j = 0; j < edge.size(); ++j) {
          if (used[j]) continue;
          const double d = std::hypot(edge[j].x0 - last.x1, edge[j].y0 - last.y1);
          if (d < bestD) { bestD = d; best = j; }
        }
        if (best == edge.size()) break;
        used[best] = true;
        run.pieces.push_back(edge[best]);
      }
      if (run.closed) runs.push_back(run);
    }
  }
  const double z = heightOf(whole.loops);
  for (const Run& run : runs) {
    const Contour c = contourOf(run, z);
    if (std::fabs(signedArea(c)) > 1e-6) out.loops.push_back(c);
  }
  return out;
}

// ------------------------------------------------------------ small helpers

std::vector<Contour> clipped(const Contour& c, const std::function<bool(const gp_Pnt&)>& keep, double step, double tolerance) {
  std::vector<Contour> out;
  const Walk walk(c);
  const double length = walk.length();
  if (length <= kTiny) return out;
  const int n = std::max(2, int(std::ceil(length / std::max(step, 1e-6))));
  std::vector<std::pair<double, double>> runs;       // from and to, as distances
  bool was = keep(walk.at(0));
  double from = 0;
  for (int i = 1; i <= n; ++i) {
    const double s = length * i / n;
    const bool is = keep(walk.at(s));
    if (is != was) {
      // The change lies between the last point and this one: halve down
      // onto it.
      double lo = length * (i - 1) / n, hi = s;
      while (hi - lo > std::max(tolerance, 1e-9)) {
        const double mid = (lo + hi) / 2;
        if (keep(walk.at(mid)) == was) lo = mid; else hi = mid;
      }
      if (was) runs.emplace_back(from, lo);
      else from = hi;
      was = is;
    }
  }
  if (was) runs.emplace_back(from, length);
  if (runs.size() == 1 && runs[0].first <= 0 && runs[0].second >= length) { out.push_back(c); return out; }
  // Round a closed contour the first and the last stretch may be one.
  const bool wraps = c.closed && runs.size() > 1 && runs.front().first <= 0 && runs.back().second >= length;
  for (std::size_t i = 0; i < runs.size(); ++i) {
    if (runs[i].second - runs[i].first <= kTiny) continue;
    if (wraps && i == 0) continue;
    Contour part = partOf(c, runs[i].first, runs[i].second);
    if (wraps && i + 1 == runs.size()) {
      const Contour head = partOf(c, runs.front().first, runs.front().second);
      part.spans.insert(part.spans.end(), head.spans.begin(), head.spans.end());
    }
    part.closed = false;
    if (!part.spans.empty()) out.push_back(part);
  }
  return out;
}

double nearestAlong(const Contour& c, double x, double y, double* distance) {
  double best = kInf, bestAt = 0, sum = 0;
  for (const Span& s : c.spans) {
    double nx = 0, ny = 0, t = 0;
    const double d = nearestOn(pieceOf(s), x, y, nx, ny, &t);
    const double len = lengthOf(s);
    if (d < best) { best = d; bestAt = sum + t * len; }
    sum += len;
  }
  if (distance) *distance = best;
  return bestAt;
}

std::vector<double> crossings(const Region& r, double x, double y, double dx, double dy) {
  std::vector<double> at;
  const double len = std::hypot(dx, dy);
  if (len <= 0) return at;
  dx /= len; dy /= len;
  // The line as a piece long enough to pass right through the region.
  double xl, yl, xh, yh;
  boxOfLoops(r.loops, xl, yl, xh, yh);
  const double far = std::hypot(xh - xl, yh - yl) + std::hypot(x - (xl + xh) / 2, y - (yl + yh) / 2) + 1;
  Piece line;
  line.x0 = x - dx * far; line.y0 = y - dy * far; line.x1 = x + dx * far; line.y1 = y + dy * far;
  std::vector<std::pair<double, double>> pts;
  for (const Contour& c : r.loops)
    for (const Span& s : c.spans) {
      const Piece p = pieceOf(s);
      pts.clear();
      meetings(line, p, pts);
      for (const auto& q : pts) {
        double t = 0;
        if (onPiece(p, q.first, q.second, t)) at.push_back((q.first - x) * dx + (q.second - y) * dy);
      }
    }
  std::sort(at.begin(), at.end());
  std::vector<double> once;
  for (double a : at) if (once.empty() || a - once.back() > 1e-9) once.push_back(a);
  return once;
}

Contour circleContour(double cx, double cy, double radius, double z, bool ccw) {
  Contour c;
  c.closed = true;
  Span s;
  s.from = s.to = gp_Pnt(cx + radius, cy, z);
  s.arc = true; s.cx = cx; s.cy = cy; s.ccw = ccw;
  c.spans.push_back(s);
  return c;
}

Contour atHeight(const Contour& c, double z) {
  Contour out = c;
  for (Span& s : out.spans) { s.from.SetZ(z); s.to.SetZ(z); }
  return out;
}

bool openedOutline(const Contour& outline, const std::vector<int>& openSpans, double beyond, OpenEnds how,
                   Contour& out, std::string* why) {
  const std::size_t n = outline.spans.size();
  auto refuse = [&](const char* reason) { if (why) *why = reason; return false; };
  if (n == 0) return refuse("No outline");
  std::vector<bool> open(n, false);
  std::size_t count = 0;
  for (int i : openSpans) if (i >= 0 && std::size_t(i) < n && !open[std::size_t(i)]) { open[std::size_t(i)] = true; ++count; }
  if (count == 0) { out = outline; return true; }
  const bool ccw = signedArea(outline) > 0;
  if (count == n) {
    // No wall anywhere: the whole outline moves out.
    Region r;
    r.loops.push_back(outline);
    std::vector<Contour> grown;
    offsetRegion(r, -beyond, CornerStyle::Round, 0.01, grown);
    if (grown.empty()) return refuse("No outline");
    out = ccw ? grown.front() : reversed(grown.front());
    return true;
  }
  // Start on a wall that follows an open span, so that no run of open spans
  // goes round the end of the list.
  std::size_t start = 0;
  while (!(open[(start + n - 1) % n] && !open[start])) ++start;
  Contour made;
  made.closed = true;
  auto line = [](const gp_Pnt& a, const gp_Pnt& b) { Span s; s.from = a; s.to = b; return s; };
  for (std::size_t k = 0; k < n;) {
    const std::size_t i = (start + k) % n;
    if (!open[i]) { made.spans.push_back(outline.spans[i]); ++k; continue; }
    std::size_t run = 1;
    while (k + run < n && open[(start + k + run) % n]) ++run;
    const Span& first = outline.spans[i];
    const Span& last = outline.spans[(i + run - 1) % n];
    const Span& before = outline.spans[(i + n - 1) % n];
    const Span& after = outline.spans[(i + run) % n];
    const gp_Pnt P = first.from, Q = last.to;
    // Out of the pocket, square to the line across the opening.
    double ox = Q.Y() - P.Y(), oy = -(Q.X() - P.X());
    const double chord = std::hypot(ox, oy);
    if (chord <= kTiny) return refuse("An open side with no length");
    ox /= chord; oy /= chord;
    if (!ccw) { ox = -ox; oy = -oy; }
    double ax = ox, ay = oy, bx = ox, by = oy;
    if (how == OpenEnds::Tangent) {
      // Each wall carried on the way it was going, unless that does not
      // lead out at all.
      double tx = 0, ty = 0;
      directionAt(before, 1, tx, ty);
      if (tx * ox + ty * oy > 0.05) { ax = tx; ay = ty; }
      directionAt(after, 0, tx, ty);
      if (-(tx * ox + ty * oy) > 0.05) { bx = -tx; by = -ty; }
    }
    // Far enough along each to be `beyond` out from the opening.
    const double la = beyond / std::max(0.05, ax * ox + ay * oy), lb = beyond / std::max(0.05, bx * ox + by * oy);
    const gp_Pnt P2(P.X() + ax * la, P.Y() + ay * la, P.Z()), Q2(Q.X() + bx * lb, Q.Y() + by * lb, Q.Z());
    // The two must not have crossed on the way: P2 still on P's side of Q2.
    if ((Q2.X() - P2.X()) * (Q.X() - P.X()) + (Q2.Y() - P2.Y()) * (Q.Y() - P.Y()) <= 0) return refuse("Open ends cross");
    made.spans.push_back(line(P, P2));
    made.spans.push_back(line(P2, Q2));
    made.spans.push_back(line(Q2, Q));
    k += run;
  }
  out = made;
  return true;
}

}  // namespace fc::cam
