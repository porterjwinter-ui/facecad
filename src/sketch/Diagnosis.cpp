#include "Diagnosis.hpp"

#include <cstdlib>

#include <Eigen/Dense>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <map>
#include <queue>
#include <set>

namespace fc::sketch {
namespace {

// Implicit rules are not user constraints: they cannot be reported and cannot
// be removed by anyone. They are still real equations and the graph is wrong
// without them, so they get grouping keys above the constraint-id range.
constexpr std::uint64_t kImplicit = 1ull << 63;

// Above this the numerical cross-check is skipped. It is dense linear algebra
// on an m x n matrix, while the structural layer -- which is the authority --
// stays exact and cheap at any size.
constexpr int kNumericCap = 512;

// The solver's view of the geometry, rebuilt here so the two layers cannot
// drift apart. Mirrors Sketch::rebuildSolver exactly, including the detail
// that a circle registers ONLY part 2 as an addressable point.
struct Wiring {
  std::map<std::pair<EntityId, int>, std::pair<int, int>> parts;
  std::map<EntityId, std::array<int, 4>> lines;
  std::map<EntityId, std::array<int, 3>> circles;
};

Wiring wireOf(const Sketch& s) {
  Wiring w;
  for (const auto& e : s.entities()) {
    switch (e.type) {
      case GeomType::Point:
      case GeomType::Text:
        w.parts[{e.id, 0}] = {e.params[0], e.params[1]};
        break;
      case GeomType::Line:
        w.parts[{e.id, 0}] = {e.params[0], e.params[1]};
        w.parts[{e.id, 1}] = {e.params[2], e.params[3]};
        w.lines[e.id] = {e.params[0], e.params[1], e.params[2], e.params[3]};
        break;
      case GeomType::Circle:
        w.parts[{e.id, 2}] = {e.params[0], e.params[1]};
        w.circles[e.id] = {e.params[0], e.params[1], e.params[2]};
        break;
      case GeomType::BSpline:
        // Each pole is two free parameters and there are no implicit rules
        // between them, so a spline's DOF is exactly twice its pole count.
        for (std::size_t i = 0; i + 1 < e.params.size(); i += 2)
          w.parts[{e.id, int(i / 2)}] = {e.params[i], e.params[i + 1]};
        break;
      case GeomType::Ellipse:
        // Five INDEPENDENT parameters -- centre, focus, minor radius -- so an
        // ellipse contributes five degrees of freedom and no implicit
        // equations. A sixth parameter would be a constraint in disguise and
        // the structural count would have to keep rediscovering it.
        w.parts[{e.id, 2}] = {e.params[0], e.params[1]};
        w.parts[{e.id, 3}] = {e.params[2], e.params[3]};
        break;
      case GeomType::Arc:
        w.parts[{e.id, 0}] = {e.params[5], e.params[6]};
        w.parts[{e.id, 1}] = {e.params[7], e.params[8]};
        w.parts[{e.id, 2}] = {e.params[0], e.params[1]};
        // An arc is a circle as far as Tangent, Equal, Radius and Diameter are
        // concerned, and its first three parameters ARE a circle's. Leaving it
        // out of this map meant every one of those constraints on an arc
        // emitted no equation, so the structural DOF silently credited them
        // with zero -- agreeing with the solver, which was dropping them for
        // the same reason, instead of exposing it.
        w.circles[e.id] = {e.params[0], e.params[1], e.params[2]};
        break;
    }
  }
  return w;
}

using Vec = std::vector<double>;

// --- residual / gradient pairs ---------------------------------------------
//
// Gradients are analytic rather than finite differences. That is forced, not
// stylistic: an exact linear dependency between rows has to come out near
// machine zero for a RELATIVE rank threshold to separate it from mere
// ill-conditioning, and central differences floor the residual around 1e-10,
// which is the same order as a genuinely small singular value. The hand
// derivation is measured instead of trusted -- test_diagnosis checks every
// gradient against a difference quotient at random configurations.

double lengthOf(const Vec& p, int x1, int y1, int x2, int y2) {
  return std::hypot(p[x2] - p[x1], p[y2] - p[y1]);
}

// d(atan2(y2-y1, x2-x1)) wrt (x1,y1,x2,y2), scaled by `sign`.
void angleGrad(const Vec& p, int x1, int y1, int x2, int y2, double sign, double* out) {
  const double dx = p[x2] - p[x1], dy = p[y2] - p[y1];
  const double q = dx * dx + dy * dy;
  const double k = q > 0 ? sign / q : 0.0;
  out[0] = k * dy;
  out[1] = -k * dx;
  out[2] = -k * dy;
  out[3] = k * dx;
}

// d(hypot(x2-x1, y2-y1)) wrt (x1,y1,x2,y2). At zero length the true gradient
// does not exist; zero is the honest linearisation, and that vanishing row is
// exactly the case the positional-degeneracy check exists to name rather than
// blame on a constraint.
void lengthGrad(const Vec& p, int x1, int y1, int x2, int y2, double sign, double* out) {
  const double dx = p[x2] - p[x1], dy = p[y2] - p[y1];
  const double d = std::hypot(dx, dy);
  const double k = d > 0 ? sign / d : 0.0;
  out[0] = -k * dx;
  out[1] = -k * dy;
  out[2] = k * dx;
  out[3] = k * dy;
}

// Signed distance from (px,py) to the line through (x1,y1)-(x2,y2). Shared by
// PointOnObject and line/circle Tangent: the same quantity with a different
// right-hand side, which is also how planegcs builds them.
double sideOf(const Vec& p, int px, int py, int x1, int y1, int x2, int y2) {
  const double dx = p[x2] - p[x1], dy = p[y2] - p[y1];
  const double L = std::hypot(dx, dy);
  if (L == 0) return 0;
  return (dx * (p[py] - p[y1]) - dy * (p[px] - p[x1])) / L;
}

void sideGrad(const Vec& p, int px, int py, int x1, int y1, int x2, int y2, double* out) {
  const double dx = p[x2] - p[x1], dy = p[y2] - p[y1];
  const double L = std::hypot(dx, dy);
  if (L == 0) {
    for (int i = 0; i < 6; ++i) out[i] = 0;
    return;
  }
  const double ux = p[px] - p[x1], uy = p[py] - p[y1];
  const double A = dx * uy - dy * ux;
  const double dA[6] = {-dy, dx, -uy + dy, -dx + ux, uy, -ux};
  const double dL[6] = {0, 0, -dx / L, -dy / L, dx / L, dy / L};
  for (int i = 0; i < 6; ++i) out[i] = (dA[i] * L - A * dL[i]) / (L * L);
}

void emit(std::vector<Equation>& out, ConstraintId src, std::uint64_t key,
          std::vector<int> params,
          std::function<double(const Vec&)> r,
          std::function<void(const Vec&, double*)> g) {
  Equation e;
  e.source = src;
  e.key = key;
  e.params = std::move(params);
  e.residual = std::move(r);
  e.gradient = std::move(g);
  out.push_back(std::move(e));
}

}  // namespace

// ----------------------------------------------------------------- equations

std::vector<Equation> equationsOf(const Sketch& s) {
  const Wiring w = wireOf(s);
  std::vector<Equation> out;

  // Arc endpoints must lie on the arc. rebuildSolver registers this through
  // addConstraintArcRules, which expands to two CurveValue pairs -- four
  // scalar equations, not two.
  for (const auto& e : s.entities()) {
    if (e.type != GeomType::Arc) continue;
    const std::uint64_t key = kImplicit | e.id;
    const int cx = e.params[0], cy = e.params[1], rad = e.params[2];
    const int ang[2] = {e.params[3], e.params[4]};
    const int ex[2] = {e.params[5], e.params[7]};
    const int ey[2] = {e.params[6], e.params[8]};
    for (int k = 0; k < 2; ++k) {
      const int a = ang[k], sx = ex[k], sy = ey[k];
      emit(out, 0, key, {sx, cx, rad, a},
           [sx, cx, rad, a](const Vec& p) {
             return p[sx] - (p[cx] + p[rad] * std::cos(p[a]));
           },
           [rad, a](const Vec& p, double* g) {
             g[0] = 1;
             g[1] = -1;
             g[2] = -std::cos(p[a]);
             g[3] = p[rad] * std::sin(p[a]);
           });
      emit(out, 0, key, {sy, cy, rad, a},
           [sy, cy, rad, a](const Vec& p) {
             return p[sy] - (p[cy] + p[rad] * std::sin(p[a]));
           },
           [rad, a](const Vec& p, double* g) {
             g[0] = 1;
             g[1] = -1;
             g[2] = -std::sin(p[a]);
             g[3] = -p[rad] * std::cos(p[a]);
           });
    }
  }

  // A projected entity is fixed where the model put it: one pin per free
  // parameter of its own (an arc's ends follow from its centre, radius and
  // angles by the rules above, so they are not pinned again).
  for (const auto& e : s.entities()) {
    if (e.projected.empty()) continue;
    const std::uint64_t key = kImplicit | e.id;
    const std::size_t own = e.type == GeomType::Arc ? 5 : e.params.size();
    for (std::size_t i = 0; i < own && i < e.params.size(); ++i) {
      const int p = e.params[i];
      const double at = s.paramValue(p);
      emit(out, 0, key, {p}, [p, at](const Vec& v) { return v[p] - at; }, [](const Vec&, double* g) { g[0] = 1; });
    }
  }

  for (const auto& c : s.constraints()) {
    // A driven ("reference") constraint reports a measurement and restricts
    // nothing, so it contributes no equation. planegcs agrees.
    if (!c.driving) continue;

    auto part = [&](std::size_t i) -> const std::pair<int, int>* {
      if (i >= c.operands.size()) return nullptr;
      auto it = w.parts.find({c.operands[i], c.operandPart[i]});
      return it == w.parts.end() ? nullptr : &it->second;
    };
    auto line = [&](std::size_t i) -> const std::array<int, 4>* {
      if (i >= c.operands.size()) return nullptr;
      auto it = w.lines.find(c.operands[i]);
      return it == w.lines.end() ? nullptr : &it->second;
    };
    auto circ = [&](std::size_t i) -> const std::array<int, 3>* {
      if (i >= c.operands.size()) return nullptr;
      auto it = w.circles.find(c.operands[i]);
      return it == w.circles.end() ? nullptr : &it->second;
    };

    const ConstraintId id = c.id;
    const std::uint64_t key = id;
    const double v = c.value;

    switch (c.type) {
      case ConstraintType::Coincident: {
        auto *a = part(0), *b = part(1);
        if (!a || !b) break;
        const int ax = a->first, ay = a->second, bx = b->first, by = b->second;
        emit(out, id, key, {ax, bx},
             [ax, bx](const Vec& p) { return p[ax] - p[bx]; },
             [](const Vec&, double* g) { g[0] = 1; g[1] = -1; });
        emit(out, id, key, {ay, by},
             [ay, by](const Vec& p) { return p[ay] - p[by]; },
             [](const Vec&, double* g) { g[0] = 1; g[1] = -1; });
        break;
      }
      case ConstraintType::PointOnObject: {
        auto* a = part(0);
        auto* l = line(1);
        // On a circle or an arc: distance from the centre equals the radius.
        if (a && !l) {
          if (auto* k = circ(1)) {
            const int px = a->first, py = a->second;
            const int cx = (*k)[0], cy = (*k)[1], rad = (*k)[2];
            emit(out, id, key, {cx, cy, px, py, rad},
                 [=](const Vec& p) { return lengthOf(p, cx, cy, px, py) - p[rad]; },
                 [=](const Vec& p, double* g) { lengthGrad(p, cx, cy, px, py, 1.0, g); g[4] = -1; });
          }
          break;
        }
        if (!a || !l) break;
        const int px = a->first, py = a->second;
        const int x1 = (*l)[0], y1 = (*l)[1], x2 = (*l)[2], y2 = (*l)[3];
        emit(out, id, key, {px, py, x1, y1, x2, y2},
             [=](const Vec& p) { return sideOf(p, px, py, x1, y1, x2, y2); },
             [=](const Vec& p, double* g) { sideGrad(p, px, py, x1, y1, x2, y2, g); });
        break;
      }
      case ConstraintType::Horizontal: {
        // Two points level with each other, with no line between them.
        if (c.operands.size() >= 2) {
          if (auto *a = part(0), *b = part(1); a && b) {
            const int ay = a->second, by = b->second;
            emit(out, id, key, {ay, by},
                 [ay, by](const Vec& p) { return p[by] - p[ay]; },
                 [](const Vec&, double* g) { g[0] = -1; g[1] = 1; });
            break;
          }
        }
        auto* l = line(0);
        if (!l) break;
        const int y1 = (*l)[1], y2 = (*l)[3];
        emit(out, id, key, {y1, y2},
             [y1, y2](const Vec& p) { return p[y2] - p[y1]; },
             [](const Vec&, double* g) { g[0] = -1; g[1] = 1; });
        break;
      }
      case ConstraintType::Vertical: {
        if (c.operands.size() >= 2) {
          if (auto *a = part(0), *b = part(1); a && b) {
            const int ax = a->first, bx = b->first;
            emit(out, id, key, {ax, bx},
                 [ax, bx](const Vec& p) { return p[bx] - p[ax]; },
                 [](const Vec&, double* g) { g[0] = -1; g[1] = 1; });
            break;
          }
        }
        auto* l = line(0);
        if (!l) break;
        const int x1 = (*l)[0], x2 = (*l)[2];
        emit(out, id, key, {x1, x2},
             [x1, x2](const Vec& p) { return p[x2] - p[x1]; },
             [](const Vec&, double* g) { g[0] = -1; g[1] = 1; });
        break;
      }
      case ConstraintType::Parallel: {
        auto *a = line(0), *b = line(1);
        if (!a || !b) break;
        const int ax1 = (*a)[0], ay1 = (*a)[1], ax2 = (*a)[2], ay2 = (*a)[3];
        const int bx1 = (*b)[0], by1 = (*b)[1], bx2 = (*b)[2], by2 = (*b)[3];
        emit(out, id, key, {ax1, ay1, ax2, ay2, bx1, by1, bx2, by2},
             [=](const Vec& p) {
               const double dx1 = p[ax2] - p[ax1], dy1 = p[ay2] - p[ay1];
               const double dx2 = p[bx2] - p[bx1], dy2 = p[by2] - p[by1];
               return dx1 * dy2 - dy1 * dx2;
             },
             [=](const Vec& p, double* g) {
               const double dx1 = p[ax2] - p[ax1], dy1 = p[ay2] - p[ay1];
               const double dx2 = p[bx2] - p[bx1], dy2 = p[by2] - p[by1];
               g[0] = -dy2; g[1] = dx2;  g[2] = dy2;  g[3] = -dx2;
               g[4] = dy1;  g[5] = -dx1; g[6] = -dy1; g[7] = dx1;
             });
        break;
      }
      case ConstraintType::Perpendicular: {
        auto *a = line(0), *b = line(1);
        if (!a || !b) break;
        const int ax1 = (*a)[0], ay1 = (*a)[1], ax2 = (*a)[2], ay2 = (*a)[3];
        const int bx1 = (*b)[0], by1 = (*b)[1], bx2 = (*b)[2], by2 = (*b)[3];
        emit(out, id, key, {ax1, ay1, ax2, ay2, bx1, by1, bx2, by2},
             [=](const Vec& p) {
               const double dx1 = p[ax2] - p[ax1], dy1 = p[ay2] - p[ay1];
               const double dx2 = p[bx2] - p[bx1], dy2 = p[by2] - p[by1];
               return dx1 * dx2 + dy1 * dy2;
             },
             [=](const Vec& p, double* g) {
               const double dx1 = p[ax2] - p[ax1], dy1 = p[ay2] - p[ay1];
               const double dx2 = p[bx2] - p[bx1], dy2 = p[by2] - p[by1];
               g[0] = -dx2; g[1] = -dy2; g[2] = dx2; g[3] = dy2;
               g[4] = -dx1; g[5] = -dy1; g[6] = dx1; g[7] = dy1;
             });
        break;
      }
      case ConstraintType::Tangent: {
        // ENDPOINT TANGENCY, modelled the SAME WAY the solver models it.
        //
        // When the curves meet at a coincident point the solver uses the angle
        // between them at that point. If this layer keeps using the
        // centre-to-line distance instead, the two describe different sketches:
        // at a tangent configuration the distance residual is rank-dependent
        // with the coincidence, so every {Coincident, Tangent} pair in a slot
        // got reported as a redundant group. They are not redundant -- they
        // were being measured with the wrong equation.
        {
          const std::pair<int,int>* sharedPt = nullptr;
          for (const auto& k : s.constraints()) {
            if (k.type != ConstraintType::Coincident || k.operands.size() < 2) continue;
            const bool same = (k.operands[0] == c.operands[0] && k.operands[1] == c.operands[1]);
            const bool swap = (k.operands[0] == c.operands[1] && k.operands[1] == c.operands[0]);
            if ((!same && !swap) || k.operandPart.size() < 2) continue;
            auto pit = w.parts.find({k.operands[0], k.operandPart[0]});
            if (pit != w.parts.end()) { sharedPt = &pit->second; break; }
          }
          if (sharedPt) {
            const int px = sharedPt->first, py = sharedPt->second;
            auto* la = line(0); auto* lb = line(1);
            auto* ka = circ(0); auto* kb = circ(1);
            const std::array<int,4>* L = la ? la : lb;
            const std::array<int,3>* K = la ? kb : ka;
            if (L && K) {
              // A line is tangent to a circle at p exactly when the line's
              // direction is perpendicular to the radius at p. One equation.
              const int x1 = (*L)[0], y1 = (*L)[1], x2 = (*L)[2], y2 = (*L)[3];
              const int cx = (*K)[0], cy = (*K)[1];
              emit(out, id, key, {x1, y1, x2, y2, cx, cy, px, py},
                   [=](const Vec& p) {
                     return (p[x2]-p[x1])*(p[px]-p[cx]) + (p[y2]-p[y1])*(p[py]-p[cy]);
                   },
                   [=](const Vec& p, double* g) {
                     const double rx = p[px]-p[cx], ry = p[py]-p[cy];
                     const double dx = p[x2]-p[x1], dy = p[y2]-p[y1];
                     g[0] = -rx; g[1] = -ry; g[2] = rx; g[3] = ry;
                     g[4] = -dx; g[5] = -dy; g[6] =  dx; g[7] =  dy;
                   });
              break;
            }
            if (ka && kb) {
              // Two curved arcs tangent at p: both radii are perpendicular to
              // the same tangent, so the two centres and p are collinear.
              const int ax = (*ka)[0], ay = (*ka)[1];
              const int bx = (*kb)[0], by = (*kb)[1];
              emit(out, id, key, {ax, ay, bx, by, px, py},
                   [=](const Vec& p) {
                     return (p[px]-p[ax])*(p[py]-p[by]) - (p[py]-p[ay])*(p[px]-p[bx]);
                   },
                   [=](const Vec& p, double* g) {
                     const double uax = p[px]-p[ax], uay = p[py]-p[ay];
                     const double ubx = p[px]-p[bx], uby = p[py]-p[by];
                     g[0] = -uby; g[1] =  ubx;
                     g[2] =  uay; g[3] = -uax;
                     g[4] = uby - uay; g[5] = uax - ubx;
                   });
              break;
            }
          }
        }

        // Otherwise: the free form, in either operand order. The user picks two
        // things and presses Tangent; which one they clicked first is not a
        // statement about geometry.
        auto* l = line(0);
        auto* ci = circ(1);
        if (!l || !ci) { l = line(1); ci = circ(0); }
        if (!l || !ci) {
          // Two circles or arcs with no shared end. The solver holds the
          // distance between their centres to r1 + r2 (side by side) or to
          // |r1 - r2| (one inside the other), whichever the pose is: one
          // equation either way, and it has to be counted or two tangent
          // circles never read as fully constrained.
          auto *ka = circ(0), *kb = circ(1);
          if (!ka || !kb) break;
          const int ax = (*ka)[0], ay = (*ka)[1], ar = (*ka)[2];
          const int bx = (*kb)[0], by = (*kb)[1], br = (*kb)[2];
          const double apart = std::hypot(s.paramValue(bx) - s.paramValue(ax), s.paramValue(by) - s.paramValue(ay));
          const bool inside = apart < s.paramValue(ar) || apart < s.paramValue(br);
          emit(out, id, key, {ax, ay, bx, by, ar, br},
               [=](const Vec& p) {
                 const double len = lengthOf(p, ax, ay, bx, by);
                 return inside ? len - std::fabs(p[ar] - p[br]) : len - (p[ar] + p[br]);
               },
               [=](const Vec& p, double* g) {
                 lengthGrad(p, ax, ay, bx, by, 1.0, g);
                 const double sg = p[ar] >= p[br] ? 1.0 : -1.0;
                 g[4] = inside ? -sg : -1.0;
                 g[5] = inside ?  sg : -1.0;
               });
          break;
        }
        const int x1 = (*l)[0], y1 = (*l)[1], x2 = (*l)[2], y2 = (*l)[3];
        const int cx = (*ci)[0], cy = (*ci)[1], rad = (*ci)[2];
        // Which side the circle sits on is captured data, not a guess. That
        // is the entire point of Alignment, and the residual has to honour it
        // or the diagnosis describes a different sketch than the solver does.
        const double sgn = c.alignment == Alignment::AntiAligned ? -1.0 : 1.0;
        emit(out, id, key, {cx, cy, x1, y1, x2, y2, rad},
             [=](const Vec& p) {
               return sideOf(p, cx, cy, x1, y1, x2, y2) - sgn * p[rad];
             },
             [=](const Vec& p, double* g) {
               sideGrad(p, cx, cy, x1, y1, x2, y2, g);
               g[6] = -sgn;
             });
        break;
      }
      case ConstraintType::Equal: {
        if (auto *a = line(0), *b = line(1); a && b) {
          const int ax1 = (*a)[0], ay1 = (*a)[1], ax2 = (*a)[2], ay2 = (*a)[3];
          const int bx1 = (*b)[0], by1 = (*b)[1], bx2 = (*b)[2], by2 = (*b)[3];
          emit(out, id, key, {ax1, ay1, ax2, ay2, bx1, by1, bx2, by2},
               [=](const Vec& p) {
                 return lengthOf(p, ax1, ay1, ax2, ay2) - lengthOf(p, bx1, by1, bx2, by2);
               },
               [=](const Vec& p, double* g) {
                 lengthGrad(p, ax1, ay1, ax2, ay2, 1.0, g);
                 lengthGrad(p, bx1, by1, bx2, by2, -1.0, g + 4);
               });
        } else if (auto *x = circ(0), *y = circ(1); x && y) {
          const int r1 = (*x)[2], r2 = (*y)[2];
          emit(out, id, key, {r1, r2},
               [r1, r2](const Vec& p) { return p[r1] - p[r2]; },
               [](const Vec&, double* g) { g[0] = 1; g[1] = -1; });
        }
        break;
      }
      case ConstraintType::Distance: {
        auto *a = part(0), *b = part(1);
        // Point to line: the perpendicular distance, on whichever side the
        // point currently sits.
        if (a && !b) {
          if (auto* l = line(1)) {
            const int px = a->first, py = a->second;
            const int x1 = (*l)[0], y1 = (*l)[1], x2 = (*l)[2], y2 = (*l)[3];
            // The side is the one captured when the dimension was made, the
            // same flag the solver is given.
            const double sgn = c.alignment == Alignment::AntiAligned ? -1.0 : 1.0;
            emit(out, id, key, {px, py, x1, y1, x2, y2},
                 [=](const Vec& p) { return sgn * sideOf(p, px, py, x1, y1, x2, y2) - std::fabs(v); },
                 [=](const Vec& p, double* g) {
                   sideGrad(p, px, py, x1, y1, x2, y2, g);
                   for (int i = 0; i < 6; ++i) g[i] *= sgn;
                 });
          }
          break;
        }
        if (!a || !b) break;
        const int ax = a->first, ay = a->second, bx = b->first, by = b->second;
        emit(out, id, key, {ax, ay, bx, by},
             [=](const Vec& p) { return lengthOf(p, ax, ay, bx, by) - v; },
             [=](const Vec& p, double* g) { lengthGrad(p, ax, ay, bx, by, 1.0, g); });
        break;
      }
      case ConstraintType::DistanceX: {
        auto *a = part(0), *b = part(1);
        if (!a || !b) break;
        const int ax = a->first, bx = b->first;
        emit(out, id, key, {ax, bx},
             [=](const Vec& p) { return p[bx] - p[ax] - v; },
             [](const Vec&, double* g) { g[0] = -1; g[1] = 1; });
        break;
      }
      case ConstraintType::DistanceY: {
        auto *a = part(0), *b = part(1);
        if (!a || !b) break;
        const int ay = a->second, by = b->second;
        emit(out, id, key, {ay, by},
             [=](const Vec& p) { return p[by] - p[ay] - v; },
             [](const Vec&, double* g) { g[0] = -1; g[1] = 1; });
        break;
      }
      case ConstraintType::Radius: {
        auto* ci = circ(0);
        if (!ci) break;
        const int rad = (*ci)[2];
        emit(out, id, key, {rad},
             [=](const Vec& p) { return p[rad] - v; },
             [](const Vec&, double* g) { g[0] = 1; });
        break;
      }
      case ConstraintType::Diameter: {
        auto* ci = circ(0);
        if (!ci) break;
        const int rad = (*ci)[2];
        emit(out, id, key, {rad},
             [=](const Vec& p) { return 2.0 * p[rad] - v; },
             [](const Vec&, double* g) { g[0] = 2; });
        break;
      }
      case ConstraintType::Angle: {
        auto *a = line(0), *b = line(1);
        if (!a || !b) break;
        int ax1 = (*a)[0], ay1 = (*a)[1], ax2 = (*a)[2], ay2 = (*a)[3];
        int bx1 = (*b)[0], by1 = (*b)[1], bx2 = (*b)[2], by2 = (*b)[3];
        // Between rays, as the solver has it: a line turned round where its part is 1.
        if (c.operandPart.size() > 0 && c.operandPart[0] == 1) { std::swap(ax1, ax2); std::swap(ay1, ay2); }
        if (c.operandPart.size() > 1 && c.operandPart[1] == 1) { std::swap(bx1, bx2); std::swap(by1, by2); }
        emit(out, id, key, {ax1, ay1, ax2, ay2, bx1, by1, bx2, by2},
             [=](const Vec& p) {
               const double t1 = std::atan2(p[ay2] - p[ay1], p[ax2] - p[ax1]);
               const double t2 = std::atan2(p[by2] - p[by1], p[bx2] - p[bx1]);
               return std::remainder(t2 - t1 - v, 2.0 * M_PI);
             },
             [=](const Vec& p, double* g) {
               angleGrad(p, ax1, ay1, ax2, ay2, -1.0, g);
               angleGrad(p, bx1, by1, bx2, by2, 1.0, g + 4);
             });
        break;
      }
      case ConstraintType::CoordinateX: {
        auto* a = part(0);
        if (!a) break;
        const int ax = a->first;
        emit(out, id, key, {ax},
             [=](const Vec& p) { return p[ax] - v; },
             [](const Vec&, double* g) { g[0] = 1; });
        break;
      }
      case ConstraintType::CoordinateY: {
        auto* a = part(0);
        if (!a) break;
        const int ay = a->second;
        emit(out, id, key, {ay},
             [=](const Vec& p) { return p[ay] - v; },
             [](const Vec&, double* g) { g[0] = 1; });
        break;
      }
      case ConstraintType::Symmetric: {
        // Two scalar equations either way: the pair's midpoint lies on the
        // mirror, and the chord is perpendicular to it. Counting one would
        // understate the DOF removed and report a sketch as under-constrained
        // when it is not.
        auto *a = part(0), *b = part(1);
        if (!a || !b) break;
        const int ax = a->first, ay = a->second, bx = b->first, by = b->second;
        if (auto* l = line(2)) {
          const int x1 = (*l)[0], y1 = (*l)[1], x2 = (*l)[2], y2 = (*l)[3];
          // Midpoint on the line.
          emit(out, id, key, {ax, ay, bx, by, x1, y1, x2, y2},
               [=](const Vec& p) {
                 const double mx = (p[ax] + p[bx]) / 2, my = (p[ay] + p[by]) / 2;
                 return (p[x2] - p[x1]) * (my - p[y1]) - (p[y2] - p[y1]) * (mx - p[x1]);
               },
               [=](const Vec& p, double* g) {
                 const double dx = p[x2] - p[x1], dy = p[y2] - p[y1];
                 const double mx = (p[ax] + p[bx]) / 2, my = (p[ay] + p[by]) / 2;
                 g[0] = -dy / 2; g[1] = dx / 2;
                 g[2] = -dy / 2; g[3] = dx / 2;
                 g[4] = -(my - p[y1]) + dy;            // d/dx1
                 g[5] = -dx + (mx - p[x1]);            // d/dy1
                 g[6] = (my - p[y1]);                  // d/dx2
                 g[7] = -(mx - p[x1]);                 // d/dy2
               });
          // Chord perpendicular to the mirror line.
          emit(out, id, key, {ax, ay, bx, by, x1, y1, x2, y2},
               [=](const Vec& p) {
                 return (p[bx] - p[ax]) * (p[x2] - p[x1]) + (p[by] - p[ay]) * (p[y2] - p[y1]);
               },
               [=](const Vec& p, double* g) {
                 const double dx = p[x2] - p[x1], dy = p[y2] - p[y1];
                 const double cx = p[bx] - p[ax], cy = p[by] - p[ay];
                 g[0] = -dx; g[1] = -dy; g[2] = dx; g[3] = dy;
                 g[4] = -cx; g[5] = -cy; g[6] = cx;  g[7] = cy;
               });
        } else if (auto* c2 = part(2)) {
          // Symmetric about a point: the point IS the midpoint, two equations.
          const int px = c2->first, py = c2->second;
          emit(out, id, key, {ax, bx, px},
               [=](const Vec& p) { return p[ax] + p[bx] - 2 * p[px]; },
               [](const Vec&, double* g) { g[0] = 1; g[1] = 1; g[2] = -2; });
          emit(out, id, key, {ay, by, py},
               [=](const Vec& p) { return p[ay] + p[by] - 2 * p[py]; },
               [](const Vec&, double* g) { g[0] = 1; g[1] = 1; g[2] = -2; });
        }
        break;
      }
      case ConstraintType::Midpoint: {
        // One line's midpoint lies on another line: a single scalar equation.
        auto *a = line(0), *b = line(1);
        if (!a || !b) {
          // A point at the middle of a line, in either pick order, as the
          // solver has it: two equations.
          const std::array<int, 4>* l = b ? b : a;
          const std::pair<int, int>* q = b ? part(0) : a ? part(1) : nullptr;
          if (!l || !q) break;
          const int x1 = (*l)[0], y1 = (*l)[1], x2 = (*l)[2], y2 = (*l)[3], qx = q->first, qy = q->second;
          emit(out, id, key, {x1, x2, qx},
               [=](const Vec& p) { return p[x1] + p[x2] - 2 * p[qx]; },
               [](const Vec&, double* g) { g[0] = 1; g[1] = 1; g[2] = -2; });
          emit(out, id, key, {y1, y2, qy},
               [=](const Vec& p) { return p[y1] + p[y2] - 2 * p[qy]; },
               [](const Vec&, double* g) { g[0] = 1; g[1] = 1; g[2] = -2; });
          break;
        }
        const int ax1 = (*a)[0], ay1 = (*a)[1], ax2 = (*a)[2], ay2 = (*a)[3];
        const int bx1 = (*b)[0], by1 = (*b)[1], bx2 = (*b)[2], by2 = (*b)[3];
        emit(out, id, key, {ax1, ay1, ax2, ay2, bx1, by1, bx2, by2},
             [=](const Vec& p) {
               const double mx = (p[ax1] + p[ax2]) / 2, my = (p[ay1] + p[ay2]) / 2;
               return (p[bx2] - p[bx1]) * (my - p[by1]) - (p[by2] - p[by1]) * (mx - p[bx1]);
             },
             [=](const Vec& p, double* g) {
               const double dx = p[bx2] - p[bx1], dy = p[by2] - p[by1];
               const double mx = (p[ax1] + p[ax2]) / 2, my = (p[ay1] + p[ay2]) / 2;
               g[0] = -dy / 2; g[1] = dx / 2;
               g[2] = -dy / 2; g[3] = dx / 2;
               g[4] = -(my - p[by1]) + dy;
               g[5] = -dx + (mx - p[bx1]);
               g[6] = (my - p[by1]);
               g[7] = -(mx - p[bx1]);
             });
        break;
      }
      case ConstraintType::Offset: {
        // The same equations the solver is given, pair by pair.
        for (std::size_t i = 0; i + 1 < c.operands.size(); i += 2) {
          const int flags = offsetFlags(c.operandPart[i + 1]);
          const bool inward = flags & kOffsetInward;
          if (auto *a = line(i), *b = line(i + 1); a && b) {
            const int x1 = (*a)[0], y1 = (*a)[1], x2 = (*a)[2], y2 = (*a)[3];
            const int bx1 = (*b)[0], by1 = (*b)[1], bx2 = (*b)[2], by2 = (*b)[3];
            // Parallel to its source.
            emit(out, id, key, {x1, y1, x2, y2, bx1, by1, bx2, by2},
                 [=](const Vec& p) {
                   return (p[x2] - p[x1]) * (p[by2] - p[by1]) - (p[y2] - p[y1]) * (p[bx2] - p[bx1]);
                 },
                 [=](const Vec& p, double* g) {
                   const double dx1 = p[x2] - p[x1], dy1 = p[y2] - p[y1];
                   const double dx2 = p[bx2] - p[bx1], dy2 = p[by2] - p[by1];
                   g[0] = -dy2; g[1] = dx2;  g[2] = dy2;  g[3] = -dx2;
                   g[4] = dy1;  g[5] = -dx1; g[6] = -dy1; g[7] = dx1;
                 });
            // `value` away from it, on the side it was put.
            const double sgn = inward ? -1.0 : 1.0;
            emit(out, id, key, {bx1, by1, x1, y1, x2, y2},
                 [=](const Vec& p) { return sgn * sideOf(p, bx1, by1, x1, y1, x2, y2) - std::fabs(v); },
                 [=](const Vec& p, double* g) {
                   sideGrad(p, bx1, by1, x1, y1, x2, y2, g);
                   for (int k = 0; k < 6; ++k) g[k] *= sgn;
                 });
            // A tied end: square across from its source's end.
            const bool rev = flags & kOffsetReversed;
            for (int end = 0; end < 2; ++end) {
              if (!(flags & (end == 0 ? kOffsetStart : kOffsetEnd))) continue;
              const int nx = end == 0 ? bx1 : bx2, ny = end == 0 ? by1 : by2;
              const bool atEnd = (end == 0) == rev;          // which end of the source it goes with
              const int ex = atEnd ? x2 : x1, ey = atEnd ? y2 : y1;
              emit(out, id, key, {x1, y1, x2, y2, nx, ny},
                   [=](const Vec& p) {
                     return (p[nx] - p[ex]) * (p[x2] - p[x1]) + (p[ny] - p[ey]) * (p[y2] - p[y1]);
                   },
                   [=](const Vec& p, double* g) {
                     const double dx = p[x2] - p[x1], dy = p[y2] - p[y1];
                     const double ux = p[nx] - p[ex], uy = p[ny] - p[ey];
                     g[0] = -ux - (atEnd ? 0.0 : dx); g[1] = -uy - (atEnd ? 0.0 : dy);
                     g[2] =  ux - (atEnd ? dx : 0.0); g[3] =  uy - (atEnd ? dy : 0.0);
                     g[4] = dx; g[5] = dy;
                   });
            }
            continue;
          }
          auto *a = circ(i), *b = circ(i + 1);
          if (!a || !b) continue;
          const int ax = (*a)[0], ay = (*a)[1], ar = (*a)[2];
          const int bx = (*b)[0], by = (*b)[1], br = (*b)[2];
          emit(out, id, key, {ax, bx},
               [ax, bx](const Vec& p) { return p[ax] - p[bx]; },
               [](const Vec&, double* g) { g[0] = 1; g[1] = -1; });
          emit(out, id, key, {ay, by},
               [ay, by](const Vec& p) { return p[ay] - p[by]; },
               [](const Vec&, double* g) { g[0] = 1; g[1] = -1; });
          const double sgn = inward ? -1.0 : 1.0;
          emit(out, id, key, {ar, br},
               [=](const Vec& p) { return sgn * (p[br] - p[ar]) - v; },
               [sgn](const Vec&, double* g) { g[0] = -sgn; g[1] = sgn; });
          // A tied end of an arc: the same angle as its source's.
          const Entity* se = s.entity(c.operands[i]);
          const Entity* ne = s.entity(c.operands[i + 1]);
          if (se && ne && se->type == GeomType::Arc && ne->type == GeomType::Arc)
            for (int end = 0; end < 2; ++end) {
              if (!(flags & (end == 0 ? kOffsetStart : kOffsetEnd))) continue;
              const int sa = se->params[std::size_t(3 + end)], na = ne->params[std::size_t(3 + end)];
              emit(out, id, key, {na, sa},
                   [na, sa](const Vec& p) { return p[na] - p[sa]; },
                   [](const Vec&, double* g) { g[0] = 1; g[1] = -1; });
            }
        }
        break;
      }
    }
  }
  return out;
}

// ------------------------------------------------------------ Hopcroft-Karp

int maximumMatching(const std::vector<Equation>& eqs, int parameters,
                    std::vector<int>& eqMatch, std::vector<int>& paramMatch) {
  const int m = int(eqs.size());
  eqMatch.assign(m, -1);
  paramMatch.assign(parameters > 0 ? parameters : 0, -1);
  if (m == 0 || parameters <= 0) return 0;

  const int kInf = std::numeric_limits<int>::max();
  std::vector<int> dist(m, kInf);
  int matched = 0;

  // BFS builds the layer graph over still-unmatched equations; DFS then
  // augments along vertex-disjoint shortest paths, so this is O(E sqrt(V))
  // instead of the O(V E) of augmenting one path at a time. It runs on every
  // solve, which is why the cheaper algorithm is not optional.
  auto bfs = [&]() {
    std::queue<int> q;
    bool reachedFree = false;
    for (int i = 0; i < m; ++i) {
      if (eqMatch[i] < 0) {
        dist[i] = 0;
        q.push(i);
      } else {
        dist[i] = kInf;
      }
    }
    while (!q.empty()) {
      const int u = q.front();
      q.pop();
      for (int p : eqs[u].params) {
        const int w = paramMatch[p];
        if (w < 0) {
          reachedFree = true;
          continue;
        }
        if (dist[w] == kInf) {
          dist[w] = dist[u] + 1;
          q.push(w);
        }
      }
    }
    return reachedFree;
  };

  std::function<bool(int)> dfs = [&](int u) {
    for (int p : eqs[u].params) {
      const int w = paramMatch[p];
      if (w < 0 || (dist[w] == dist[u] + 1 && dfs(w))) {
        eqMatch[u] = p;
        paramMatch[p] = u;
        return true;
      }
    }
    dist[u] = kInf;
    return false;
  };

  while (bfs())
    for (int i = 0; i < m; ++i)
      if (eqMatch[i] < 0 && dfs(i)) ++matched;

  return matched;
}

// ------------------------------------------ Dulmage-Mendelsohn decomposition

Structure analyzeStructure(const Sketch& s) {
  const std::vector<Equation> eqs = equationsOf(s);
  const int m = int(eqs.size());
  const int n = int(s.paramCount());

  Structure st;
  st.equations = m;
  st.parameters = n;

  std::vector<int> eqMatch, paramMatch;
  st.rank = maximumMatching(eqs, n, eqMatch, paramMatch);
  st.dof = n - st.rank;

  std::vector<std::vector<int>> paramEqs(n > 0 ? n : 0);
  for (int i = 0; i < m; ++i)
    for (int p : eqs[i].params) paramEqs[p].push_back(i);

  std::vector<char> underEq(m, 0), underP(n, 0), overEq(m, 0), overP(n, 0);

  // Horizontal (under-determined) block: whatever is reachable by alternating
  // paths from a parameter no equation claimed. That is where the remaining
  // freedom lives, and its size is the DOF the user is still able to move.
  {
    std::queue<int> q;
    for (int p = 0; p < n; ++p)
      if (paramMatch[p] < 0) {
        underP[p] = 1;
        q.push(p);
      }
    while (!q.empty()) {
      const int p = q.front();
      q.pop();
      for (int e : paramEqs[p]) {
        if (underEq[e]) continue;
        underEq[e] = 1;
        const int nextP = eqMatch[e];
        if (nextP >= 0 && !underP[nextP]) {
          underP[nextP] = 1;
          q.push(nextP);
        }
      }
    }
  }

  // Vertical (over-determined) block: whatever is reachable from an equation
  // no parameter could absorb. Excess equations live here, and reporting the
  // BLOCK is the point -- which member of it to blame is not a question that
  // has an answer, which is precisely what planegcs' popularity contest over
  // conflictingMap pretends otherwise about.
  {
    std::queue<int> q;
    for (int e = 0; e < m; ++e)
      if (eqMatch[e] < 0) {
        overEq[e] = 1;
        q.push(e);
      }
    while (!q.empty()) {
      const int e = q.front();
      q.pop();
      for (int p : eqs[e].params) {
        if (overP[p]) continue;
        overP[p] = 1;
        const int nextE = paramMatch[p];
        if (nextE >= 0 && !overEq[nextE]) {
          overEq[nextE] = 1;
          q.push(nextE);
        }
      }
    }
  }

  // A parameter is still free iff it is in the under-determined block and not
  // absorbed into an over-determined one.
  st.freeParam.assign(std::size_t(n), 0);
  for (int p = 0; p < n; ++p)
    st.freeParam[std::size_t(p)] = (underP[p] && !overP[p]) ? 1 : 0;

  auto makeBlock = [&](BlockKind k, const std::vector<int>& rows,
                       const std::vector<int>& cols) {
    Block b;
    b.kind = k;
    b.equations = int(rows.size());
    b.parameters = int(cols.size());
    std::set<ConstraintId> ids;
    for (int e : rows)
      if (!eqs[e].implicit()) ids.insert(eqs[e].source);
    b.constraints.assign(ids.begin(), ids.end());
    st.blocks.push_back(std::move(b));
  };

  std::vector<int> rows, cols;
  for (int e = 0; e < m; ++e)
    if (underEq[e] && !overEq[e]) rows.push_back(e);
  for (int p = 0; p < n; ++p)
    if (underP[p] && !overP[p]) cols.push_back(p);
  if (!rows.empty() || !cols.empty()) makeBlock(BlockKind::Under, rows, cols);

  rows.clear();
  cols.clear();
  for (int e = 0; e < m; ++e)
    if (overEq[e]) rows.push_back(e);
  for (int p = 0; p < n; ++p)
    if (overP[p]) cols.push_back(p);
  if (!rows.empty()) {
    makeBlock(BlockKind::Over, rows, cols);
    st.overDetermined = st.blocks.back().constraints;
  }

  // The square part splits further into irreducible blocks: strongly
  // connected components of the digraph on matched parameters, where an edge
  // p -> p' reads "the equation that claimed p also touches p'".
  std::vector<int> square;
  for (int p = 0; p < n; ++p)
    if (!underP[p] && !overP[p] && paramMatch[p] >= 0) square.push_back(p);

  if (!square.empty()) {
    const int N = int(square.size());
    std::map<int, int> index;
    for (int i = 0; i < N; ++i) index[square[i]] = i;
    std::vector<std::vector<int>> adj(N);
    for (int i = 0; i < N; ++i) {
      const int e = paramMatch[square[i]];
      for (int p2 : eqs[e].params) {
        auto it = index.find(p2);
        if (it != index.end() && it->second != i) adj[i].push_back(it->second);
      }
    }
    // Tarjan, iterative. A large assembly nests deeply enough that the
    // recursive form is a real stack risk.
    std::vector<int> low(N, -1), num(N, -1), comp(N, -1), stk, work;
    std::vector<std::size_t> iter;
    std::vector<char> onStack(N, 0);
    int counter = 0, ncomp = 0;
    for (int root = 0; root < N; ++root) {
      if (num[root] >= 0) continue;
      num[root] = low[root] = counter++;
      stk.push_back(root);
      onStack[root] = 1;
      work.push_back(root);
      iter.push_back(0);
      while (!work.empty()) {
        const int u = work.back();
        if (iter.back() < adj[u].size()) {
          const int v = adj[u][iter.back()++];
          if (num[v] < 0) {
            num[v] = low[v] = counter++;
            stk.push_back(v);
            onStack[v] = 1;
            work.push_back(v);
            iter.push_back(0);
          } else if (onStack[v]) {
            low[u] = std::min(low[u], num[v]);
          }
        } else {
          if (low[u] == num[u]) {
            while (true) {
              const int v = stk.back();
              stk.pop_back();
              onStack[v] = 0;
              comp[v] = ncomp;
              if (v == u) break;
            }
            ++ncomp;
          }
          work.pop_back();
          iter.pop_back();
          if (!work.empty()) low[work.back()] = std::min(low[work.back()], low[u]);
        }
      }
    }
    std::vector<std::vector<int>> members(ncomp);
    for (int i = 0; i < N; ++i) members[comp[i]].push_back(i);
    for (const auto& mem : members) {
      std::vector<int> r, c;
      for (int i : mem) {
        c.push_back(square[i]);
        r.push_back(paramMatch[square[i]]);
      }
      makeBlock(BlockKind::Well, r, c);
    }
  }

  return st;
}

// ---------------------------------------------------------- numerical layer

namespace {

// Row-normalised Jacobian. Normalising is what makes the rank threshold
// relative rather than absolute: every residual family above is homogeneous
// in the geometry, so scaling the whole sketch multiplies each row by one
// constant, and dividing it out leaves the matrix bit-identical. That is the
// fix for #8509 -- the verdict stops depending on whether the user works in
// metres or in millimetres.
Eigen::MatrixXd jacobian(const std::vector<Equation>& eqs,
                         const std::vector<int>& rows, const Vec& p, int n) {
  Eigen::MatrixXd J = Eigen::MatrixXd::Zero(int(rows.size()), n);
  std::vector<double> g;
  for (std::size_t i = 0; i < rows.size(); ++i) {
    const Equation& e = eqs[rows[i]];
    g.assign(e.params.size(), 0.0);
    e.gradient(p, g.data());
    for (std::size_t k = 0; k < e.params.size(); ++k) J(int(i), e.params[k]) += g[k];
    const double nrm = J.row(int(i)).norm();
    if (nrm > 0) J.row(int(i)) /= nrm;
  }
  return J;
}

int rankOf(const Eigen::MatrixXd& J) {
  if (J.rows() == 0 || J.cols() == 0) return 0;
  Eigen::FullPivLU<Eigen::MatrixXd> lu(J);
  lu.setThreshold(1e-9);  // relative to the largest pivot, never absolute
  return int(lu.rank());
}

std::vector<int> allRows(std::size_t m) {
  std::vector<int> r(m);
  for (std::size_t i = 0; i < m; ++i) r[i] = int(i);
  return r;
}

std::vector<int> rowsFor(const std::vector<Equation>& eqs,
                         const std::set<std::uint64_t>& keys) {
  std::vector<int> r;
  for (std::size_t i = 0; i < eqs.size(); ++i)
    if (keys.count(eqs[i].key)) r.push_back(int(i));
  return r;
}

bool dependent(const std::vector<Equation>& eqs, const std::set<std::uint64_t>& keys,
               const Vec& p, int n) {
  const std::vector<int> r = rowsFor(eqs, keys);
  if (r.empty()) return false;
  return rankOf(jacobian(eqs, r, p, n)) < int(r.size());
}

// Every group of constraints that is jointly dependent at `p`, each minimised
// so that dropping any single member restores independence. This is the
// answer planegcs structurally cannot give: its three-tier vote over
// conflictingMap has to name one tag, and dependency is a property of a SET
// with no distinguished member to name.
std::vector<std::vector<ConstraintId>> groupsAt(const std::vector<Equation>& eqs,
                                                const Vec& p, int n, int rank) {
  const int m = int(eqs.size());
  std::vector<std::vector<ConstraintId>> groups;
  if (rank >= m) return groups;

  const Eigen::MatrixXd J = jacobian(eqs, allRows(m), p, n);
  // The left null space of J is the null space of J^T. Each vector in it is
  // one linear dependency among the rows; its support names the rows in it.
  Eigen::FullPivLU<Eigen::MatrixXd> lu(J.transpose());
  lu.setThreshold(1e-9);
  if (lu.dimensionOfKernel() == 0) return groups;
  const Eigen::MatrixXd ker = lu.kernel();

  std::set<std::vector<ConstraintId>> seen;
  for (int k = 0; k < ker.cols(); ++k) {
    Eigen::VectorXd y = ker.col(k);
    const double nrm = y.norm();
    if (nrm <= 0) continue;
    y /= nrm;

    std::set<std::uint64_t> keys;
    for (int i = 0; i < m; ++i)
      if (std::fabs(y(i)) > 1e-7) keys.insert(eqs[i].key);
    if (keys.size() < 2) continue;

    // Deletion filter: drop a member and keep it dropped only if what remains
    // is still dependent. What survives is minimal -- every proper subset of
    // it is independent -- which is exactly what "the group" means.
    const std::vector<std::uint64_t> order(keys.begin(), keys.end());
    for (std::uint64_t one : order) {
      std::set<std::uint64_t> trial = keys;
      trial.erase(one);
      if (dependent(eqs, trial, p, n)) keys = trial;
    }

    std::vector<ConstraintId> ids;
    for (std::uint64_t one : keys)
      if (!(one & kImplicit)) ids.push_back(ConstraintId(one));
    std::sort(ids.begin(), ids.end());
    if (ids.size() < 2) continue;
    if (seen.insert(ids).second) groups.push_back(ids);
  }
  return groups;
}

}  // namespace

// --------------------------------------------------------------- QuickXplain

namespace {

using Oracle = std::function<bool(const std::vector<ConstraintId>&)>;

std::vector<ConstraintId> qx(const std::vector<ConstraintId>& background,
                             const std::vector<ConstraintId>& delta,
                             const std::vector<ConstraintId>& cands,
                             const Oracle& consistent) {
  if (!delta.empty() && !consistent(background)) return {};
  if (cands.size() == 1) return cands;

  const std::size_t half = cands.size() / 2;
  const std::vector<ConstraintId> c1(cands.begin(), cands.begin() + half);
  const std::vector<ConstraintId> c2(cands.begin() + half, cands.end());

  std::vector<ConstraintId> b1 = background;
  b1.insert(b1.end(), c1.begin(), c1.end());
  std::vector<ConstraintId> d1 = qx(b1, c1, c2, consistent);

  std::vector<ConstraintId> b2 = background;
  b2.insert(b2.end(), d1.begin(), d1.end());
  const std::vector<ConstraintId> d2 = qx(b2, d1, c1, consistent);

  d1.insert(d1.end(), d2.begin(), d2.end());
  return d1;
}

}  // namespace

std::vector<ConstraintId> quickXplain(const std::vector<ConstraintId>& background,
                                      const std::vector<ConstraintId>& candidates,
                                      const Oracle& consistent) {
  std::vector<ConstraintId> all = background;
  all.insert(all.end(), candidates.begin(), candidates.end());
  if (consistent(all)) return {};          // nothing in here conflicts
  if (!consistent(background)) return {};  // the background is already broken
  if (candidates.empty()) return {};
  return qx(background, {}, candidates, consistent);
}

// ------------------------------------------------------------------- verdict

void diagnose(Sketch& s, Diagnosis& d) {
  const Structure st = analyzeStructure(s);
  d.structuralDof = st.dof;
  d.overDetermined = st.overDetermined;

  // Per-entity: an entity is still free if ANY of its parameters is.
  d.underConstrained.clear();
  for (const auto& e : s.entities()) {
    for (int p : e.params)
      if (p >= 0 && p < int(st.freeParam.size()) && st.freeParam[std::size_t(p)]) {
        d.underConstrained.push_back(e.id);
        break;
      }
  }
  // The structural layer is the authority on DOF: of the three numbers here
  // it is the only one that cannot move when the units do.
  d.dof = st.dof;

  d.dependencyGroups.clear();
  d.redundant.clear();
  d.positionallyDegenerate = false;
  d.genericDof = st.dof;

  const std::vector<Equation> eqs = equationsOf(s);
  const int m = int(eqs.size());
  const int n = int(s.paramCount());
  if (m == 0 || n == 0 || m > kNumericCap) return;

  const Vec home = s.captureParams();
  const int here = rankOf(jacobian(eqs, allRows(m), home, n));

  // Go and look at other points of the same solution set. A dependency that
  // holds there too is real; one that evaporates was never a dependency at
  // all, only the geometry sitting somewhere special at this instant. Nothing
  // short of actually going to look can tell those two apart, which is why
  // FreeCAD -- which never leaves the current configuration -- reports the
  // second as the first.
  int best = here;
  Vec bestAt = home;
  const int ceiling = std::min(m, st.rank);
  for (std::uint32_t seed = 1; best < ceiling && seed <= 4; ++seed) {
    s.restoreParams(home);
    if (!s.reseat(seed)) continue;
    const Vec elsewhere = s.captureParams();
    const int r = rankOf(jacobian(eqs, allRows(m), elsewhere, n));
    if (r > best) {
      best = r;
      bestAt = elsewhere;
    }
  }
  s.restoreParams(home);

  d.genericDof = n - best;
  d.positionallyDegenerate = best > here;
  d.dependencyGroups = groupsAt(eqs, bestAt, n, best);

  // A constraint the others already imply (a Parallel between two lines that
  // are both Horizontal) claims a parameter in the structural count without
  // taking a freedom away: the count read one too few for each of them, and a
  // rectangle whose height could still be dragged read "fully constrained".
  // Where the geometry itself says equations depend on one another -- the same
  // finding that names the redundant constraints -- it is believed for the
  // number of freedoms too, and for which entities still have one.
  if (d.genericDof > st.dof) {
    d.dof = d.genericDof;
    Eigen::FullPivLU<Eigen::MatrixXd> lu(jacobian(eqs, allRows(m), bestAt, n));
    lu.setThreshold(1e-9);
    const Eigen::MatrixXd ways = lu.kernel();        // each column a way the sketch can still move
    d.underConstrained.clear();
    for (const auto& e : s.entities())
      for (int p : e.params)
        if (p >= 0 && p < n && p < ways.rows() && ways.row(p).cwiseAbs().maxCoeff() > 1e-7) {
          d.underConstrained.push_back(e.id);
          break;
        }
  }

  // A dependency that holds only EXACTLY on the solution -- a rectangle's
  // fourth corner on the circle its other three are on -- is not seen by the
  // rank above: the pose is right to the solver's accuracy, not to the rank
  // threshold's, and the equations read as independent by a hair. So the
  // question is put the way a person puts it: can the sketch actually be
  // moved? Each direction the equations ALMOST leave free is tried -- the
  // numbers pushed a little that way and brought back onto the solution by
  // the shortest way. If that leaves them still displaced, it is a freedom
  // the sketch has, whatever the count said; if they come back (or there is
  // no solution near), it was only the geometry sitting somewhere special.
  {
    const Eigen::MatrixXd J = jacobian(eqs, allRows(m), home, n);
    Eigen::FullPivLU<Eigen::MatrixXd> lu(J);
    lu.setThreshold(1e-5);
    const int loose = int(lu.rank());
    static const bool off = [] { const char* v = std::getenv("FACECAD_NO_MOVE_PROBE"); return v && *v && *v != '0'; }();
    if (!off && n - loose > d.dof) {
      const Eigen::MatrixXd nearly = lu.kernel();            // columns: the directions almost free
      // The size of the sketch itself, so the test is the same one whatever
      // unit it was drawn in.
      double size = 0.0;
      for (double v : home) size = std::max(size, std::fabs(v));
      if (size <= 0.0) size = 1.0;
      const double step = 1e-2 * size;
      std::vector<Eigen::VectorXd> moves;                    // the ones the sketch really can go along
      for (int k = 0; k < nearly.cols(); ++k) {
        Eigen::VectorXd way = nearly.col(k);
        // Apart from the ones already found.
        for (const auto& got : moves) way -= got.dot(way) * got;
        const double len = way.norm();
        if (len < 1e-6) continue;
        way /= len;
        Vec there = home;
        for (int i = 0; i < n; ++i) there[std::size_t(i)] += step * way(i);
        // Brought back onto the solution by the shortest way, here and not by
        // the solver: its "close enough" is an absolute number, and a sketch
        // drawn a thousand times smaller would be let off where this one is
        // not. Each equation is divided by the size of its own gradient, so
        // what is left of it is a distance, and "solved" is that distance
        // against the size of the sketch.
        bool settled = false;
        for (int round = 0; round < 16 && !settled; ++round) {
          Eigen::MatrixXd Jn = Eigen::MatrixXd::Zero(m, n);
          Eigen::VectorXd rn = Eigen::VectorXd::Zero(m);
          std::vector<double> grad;
          for (int i = 0; i < m; ++i) {
            const Equation& e = eqs[std::size_t(i)];
            grad.assign(e.params.size(), 0.0);
            e.gradient(there, grad.data());
            for (std::size_t k = 0; k < e.params.size(); ++k) Jn(i, e.params[k]) += grad[k];
            const double nrm = Jn.row(i).norm();
            if (nrm > 0) { Jn.row(i) /= nrm; rn(i) = e.residual(there) / nrm; }
          }
          const double off = rn.cwiseAbs().maxCoeff();
          if (!std::isfinite(off)) break;
          if (off < 1e-10 * size) { settled = true; break; }
          const Eigen::VectorXd fix = Jn.completeOrthogonalDecomposition().solve(-rn);
          if (!fix.allFinite() || fix.norm() > 4 * step) break;      // no solution near by: it does not go that way
          for (int i = 0; i < n; ++i) there[std::size_t(i)] += fix(i);
        }
        if (!settled) continue;
        double along = 0;
        for (int i = 0; i < n; ++i) along += (there[std::size_t(i)] - home[std::size_t(i)]) * way(i);
        if (along > 0.5 * step) moves.push_back(way);
      }
      if (int(moves.size()) > d.dof) {
        d.dof = int(moves.size());
        d.genericDof = std::max(d.genericDof, d.dof);
        d.underConstrained.clear();
        for (const auto& e : s.entities())
          for (int p : e.params) {
            bool moving = false;
            if (p >= 0 && p < n)
              for (const auto& way : moves) if (std::fabs(way(p)) > 1e-6) moving = true;
            if (moving) { d.underConstrained.push_back(e.id); break; }
          }
      }
    }
  }

  std::set<ConstraintId> flat;
  for (const auto& g : d.dependencyGroups) flat.insert(g.begin(), g.end());
  d.redundant.assign(flat.begin(), flat.end());
}

}  // namespace fc::sketch
