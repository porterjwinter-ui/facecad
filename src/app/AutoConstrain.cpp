#include "AutoConstrain.hpp"
#include "Diagnosis.hpp"

#include <algorithm>
#include <cmath>

namespace autoc {
namespace {

using fc::sketch::Constraint;
using fc::sketch::Entity;
using fc::sketch::GeomType;
using fc::sketch::SolveStatus;

// The point "parts" an entity exposes to a coincidence: see
// Sketch::rebuildSolver, which registers exactly these in its parts map.
std::vector<int> partsOf(GeomType t) {
  switch (t) {
    case GeomType::Point:  return {0};
    case GeomType::Line:   return {0, 1};
    case GeomType::Circle: return {2};
    case GeomType::Arc:    return {0, 1, 2};
  }
  return {};
}

// Returns the id the constraint got in `s`, or 0. The id matters: planegcs
// tags every equation with it, so it is how the gate asks "is THIS candidate
// the redundant one" instead of "is anything redundant".
ConstraintId applyMapped(Sketch& s, const Candidate& c,
                         const std::map<EntityId, EntityId>& emap) {
  std::vector<EntityId> ops;
  ops.reserve(c.ops.size());
  for (EntityId e : c.ops) {
    auto it = emap.find(e);
    if (it == emap.end()) return 0;    // entity is not in the scratch: skip
    ops.push_back(it->second);
  }
  return s.constrain(c.type, ops, c.parts, c.value);
}

bool listed(const std::vector<ConstraintId>& v, ConstraintId id) {
  return std::find(v.begin(), v.end(), id) != v.end();
}

// A solve is usable as evidence only if it converged and planegcs did not
// flag a contradiction. Redundancy is not a failure here -- it is the very
// thing the gate is measuring.
bool solved(const fc::sketch::Diagnosis& d) {
  return d.status != SolveStatus::Failed && d.conflicting.empty();
}

}  // namespace

bool replay(const Sketch& src, Sketch& dst, std::map<EntityId, EntityId>& emap, const std::set<ConstraintId>* only) {
  emap.clear();
  for (const Entity& e : src.entities()) {
    EntityId nid = 0;
    switch (e.type) {
      case GeomType::Point: {
        double x, y;
        if (!src.pointAt(e.id, 0, x, y)) return false;
        nid = dst.addPoint(x, y);
        break;
      }
      case GeomType::Line: {
        double x1, y1, x2, y2;
        if (!src.lineOf(e.id, x1, y1, x2, y2)) return false;
        nid = dst.addLine(x1, y1, x2, y2);
        break;
      }
      case GeomType::Circle: {
        double cx, cy, r;
        if (!src.circleOf(e.id, cx, cy, r)) return false;
        nid = dst.addCircle(cx, cy, r);
        break;
      }
      case GeomType::Arc: {
        double cx, cy, r, sx, sy, ex, ey;
        if (!src.circleOf(e.id, cx, cy, r)) return false;
        if (!src.pointAt(e.id, 0, sx, sy) || !src.pointAt(e.id, 1, ex, ey)) return false;
        nid = dst.addArc(cx, cy, r,
                         std::atan2(sy - cy, sx - cx),
                         std::atan2(ey - cy, ex - cx));
        break;
      }
      default:
        // An ellipse, a spline, a text: not modelled in the scratch sketch.
        // Left out of it -- constraints that touch them are skipped below
        // and none is ever proposed onto them -- rather than failing the
        // whole replay, which switched off every automatic constraint and
        // every offered size in any sketch that held one.
        continue;
    }
    if (!nid) return false;
    emap[e.id] = nid;
    // What is locked in the sketch -- an edge brought in from the model, the
    // origin -- is locked here too, or a constraint that would have to MOVE
    // it reads as one the sketch can take.
    if (!e.projected.empty()) dst.setProjected(nid, e.projected);
  }

  // Branch flags are not copied: constrain() recaptures them from the
  // replayed geometry, which is identical, so they come out identical too.
  // Copying them would make the scratch disagree with the real sketch the
  // first time someone flips one.
  for (const Constraint& c : src.constraints()) {
    if (only && !only->count(c.id)) continue;
    std::vector<EntityId> ops;
    ops.reserve(c.operands.size());
    bool ok = true;
    for (EntityId e : c.operands) {
      auto it = emap.find(e);
      if (it == emap.end()) { ok = false; break; }
      ops.push_back(it->second);
    }
    if (!ok) continue;
    dst.constrain(c.type, ops, c.operandPart, c.value, c.driving);
  }
  return true;
}

namespace {

// A curve in the sketch as numbers. False for the kinds nothing is inferred
// about (an ellipse, a spline, a text, a point).
bool draftOf(const Sketch& s, EntityId id, Draft& d) {
  const Entity* e = s.entity(id);
  if (!e) return false;
  d.type = e->type;
  double a, b, c, f;
  if (e->type == GeomType::Line) {
    if (!s.lineOf(id, a, b, c, f)) return false;
    d.at = {a, b, c, f};
    return true;
  }
  if (e->type == GeomType::Circle || e->type == GeomType::Arc) {
    if (!s.circleOf(id, a, b, c)) return false;
    d.at = {a, b, c};
    if (e->type == GeomType::Circle) return true;
    double sx, sy, ex, ey;
    if (!s.pointAt(id, 0, sx, sy) || !s.pointAt(id, 1, ex, ey)) return false;
    d.at.push_back(std::atan2(sy - b, sx - a));
    d.at.push_back(std::atan2(ey - b, ex - a));
    return true;
  }
  return false;
}

bool pointOf(const Draft& d, int part, double& x, double& y) {
  if (d.type == GeomType::Line) {
    x = d.at[part ? 2 : 0]; y = d.at[part ? 3 : 1];
    return true;
  }
  x = d.at[0]; y = d.at[1];
  if (part == 2) return true;
  if (d.type != GeomType::Arc) return false;
  const double a = d.at[part ? 4 : 3];
  x += d.at[2] * std::cos(a); y += d.at[2] * std::sin(a);
  return true;
}

// Which way a line or an arc runs at one of its ends.
bool directionAt(const Draft& d, int part, double& dx, double& dy) {
  if (part > 1 || d.type == GeomType::Circle) return false;
  if (d.type == GeomType::Line) { dx = d.at[2] - d.at[0]; dy = d.at[3] - d.at[1]; }
  else { const double a = d.at[part ? 4 : 3]; dx = -std::sin(a); dy = std::cos(a); }
  const double len = std::hypot(dx, dy);
  if (len < 1e-9) return false;
  dx /= len; dy /= len;
  return true;
}

// The line joined to `line` at the end that `part` is not.
EntityId lineBeyond(const Sketch& s, EntityId line, int part, EntityId not_) {
  for (const Constraint& c : s.constraints()) {
    if (c.type != ConstraintType::Coincident || c.operands.size() < 2 || c.operandPart.size() < 2) continue;
    for (int k = 0; k < 2; ++k) {
      if (c.operands[std::size_t(k)] != line || c.operandPart[std::size_t(k)] != 1 - part) continue;
      const EntityId o = c.operands[std::size_t(1 - k)];
      const Entity* e = s.entity(o);
      if (o != line && o != not_ && e && e->type == GeomType::Line) return o;
    }
  }
  return 0;
}

}  // namespace

std::vector<Candidate> infer(const Sketch& s, const Draft& d, EntityId self,
                             double tol, double angleTolDeg) {
  std::vector<Candidate> out;
  const double tol2 = tol * tol;
  const double kNear = std::sin(angleTolDeg * M_PI / 180.0);

  auto add = [&](ConstraintType t, std::vector<EntityId> ops, std::vector<int> parts,
                 const char* glyph, const char* what, double u, double v) {
    Candidate c;
    c.type = t; c.ops = std::move(ops); c.parts = std::move(parts);
    c.glyph = glyph; c.what = what; c.gu = u; c.gv = v;
    out.push_back(c);
  };

  // --- coincidence: an endpoint dropped on top of an existing one ---------
  // What each end is joined to is kept: a direction is only ever read against
  // a curve this one meets.
  struct Join { int mine; EntityId other; int part; };
  std::vector<Join> joins;
  for (int p : partsOf(d.type)) {
    double x, y;
    if (!pointOf(d, p, x, y)) continue;
    double best = tol2;
    Join j{p, 0, 0};
    for (const Entity& o : s.entities()) {
      if (o.id == self) continue;
      for (int q : partsOf(o.type)) {
        double ox, oy;
        if (!s.pointAt(o.id, q, ox, oy)) continue;
        const double d2 = (ox - x) * (ox - x) + (oy - y) * (oy - y);
        if (d2 <= best) { best = d2; j.other = o.id; j.part = q; }
      }
    }
    if (!j.other) continue;
    joins.push_back(j);
    add(ConstraintType::Coincident, {self, j.other}, {p, j.part}, "+", "coincident", x, y);
  }

  double dx = 0, dy = 0;
  const bool isLine = d.type == GeomType::Line && directionAt(d, 0, dx, dy);
  const double mu = isLine ? 0.5 * (d.at[0] + d.at[2]) : 0, mv = isLine ? 0.5 * (d.at[1] + d.at[3]) : 0;

  // --- axis alignment ------------------------------------------------------
  bool level = false;
  if (isLine) {
    const double adeg = std::fabs(std::atan2(dy, dx) * 180.0 / M_PI);
    const double fromH = std::min(adeg, 180.0 - adeg);
    const double fromV = std::fabs(adeg - 90.0);
    if (fromH <= angleTolDeg || fromV <= angleTolDeg) {
      const bool horiz = fromH <= fromV;
      level = true;
      add(horiz ? ConstraintType::Horizontal : ConstraintType::Vertical, {self}, {0},
          horiz ? "H" : "V", horiz ? "horizontal" : "vertical", mu, mv);
    }
  }

  // --- point-on-object: an endpoint landing on another line's body ---------
  std::vector<Candidate> onLine;
  if (isLine) {
    for (int p : {0, 1}) {
      double px, py;
      pointOf(d, p, px, py);
      for (const Entity& o : s.entities()) {
        if (o.id == self || o.type != GeomType::Line) continue;
        double ax, ay, bx, by;
        if (!s.lineOf(o.id, ax, ay, bx, by)) continue;
        const double ex = bx - ax, ey = by - ay;
        const double L2 = ex * ex + ey * ey;
        if (L2 < 1e-18) continue;
        const double t = ((px - ax) * ex + (py - ay) * ey) / L2;
        // Only the interior counts: at either end the coincidence above
        // is the stronger and more specific reading of the same gesture.
        if (t < 0.05 || t > 0.95) continue;
        const double qx = ax + ex * t, qy = ay + ey * t;
        if ((qx - px) * (qx - px) + (qy - py) * (qy - py) > tol2) continue;
        Candidate c;
        c.type  = ConstraintType::PointOnObject;
        c.ops   = {self, o.id};
        c.parts = {p, 0};
        c.glyph = "~";
        c.what  = "point on object";
        c.gu = px; c.gv = py;
        onLine.push_back(c);
        break;
      }
    }
  }

  // --- square to, or the same way as, a line this one hangs on -------------
  // Only for a line that is not level or plumb: there the axis says it all.
  // Square is read against the line it starts or ends on; parallel against
  // the one beyond that, the far side of the shape being drawn. Never against
  // every line there is, or a busy sketch would guess all day.
  if (isLine && !level) {
    auto lean = [&](EntityId o, double& sine, double& cosine) {
      Draft od;
      double ox, oy;
      if (!draftOf(s, o, od) || od.type != GeomType::Line || !directionAt(od, 0, ox, oy)) return false;
      sine = std::fabs(dx * oy - dy * ox); cosine = std::fabs(dx * ox + dy * oy);
      return true;
    };
    double sine, cosine;
    for (const Join& j : joins) {
      if (lean(j.other, sine, cosine) && cosine <= kNear)
        add(ConstraintType::Perpendicular, {self, j.other}, {0, 0}, "Perpendicular", "perpendicular", mu, mv);
      const Entity* e = s.entity(j.other);
      if (!e || e->type != GeomType::Line) continue;
      const EntityId far = lineBeyond(s, j.other, j.part, self);
      if (far && lean(far, sine, cosine) && sine <= kNear)
        add(ConstraintType::Parallel, {self, far}, {0, 0}, "Parallel", "parallel", mu, mv);
    }
    for (const Candidate& c : onLine)
      if (lean(c.ops[1], sine, cosine) && cosine <= kNear)
        add(ConstraintType::Perpendicular, {self, c.ops[1]}, {0, 0}, "Perpendicular", "perpendicular", mu, mv);
  }

  // --- tangent: running on smoothly from what it is joined to --------------
  for (const Join& j : joins) {
    Draft od;
    double ax, ay, bx, by, x, y;
    if (!draftOf(s, j.other, od) || (d.type == GeomType::Line && od.type == GeomType::Line)) continue;
    if (!directionAt(d, j.mine, ax, ay) || !directionAt(od, j.part, bx, by)) continue;
    if (std::fabs(ax * by - ay * bx) > kNear) continue;
    pointOf(d, j.mine, x, y);
    add(ConstraintType::Tangent, {self, j.other}, {0, 0}, "Tangent", "tangent", x, y);
  }
  // ...or a line that ends on a circle and only just touches it.
  if (isLine)
    for (int p : {0, 1}) {
      double px, py;
      pointOf(d, p, px, py);
      for (const Entity& o : s.entities()) {
        double cx, cy, r;
        if (o.id == self || o.type != GeomType::Circle || !s.circleOf(o.id, cx, cy, r) || r < 1e-9) continue;
        const double rx = px - cx, ry = py - cy, away = std::hypot(rx, ry);
        if (std::fabs(away - r) > tol || away < 1e-9) continue;
        if (std::fabs((rx * dx + ry * dy) / away) > kNear) continue;
        add(ConstraintType::Tangent, {self, o.id}, {0, 0}, "Tangent", "tangent", px, py);
        break;
      }
    }

  out.insert(out.end(), onLine.begin(), onLine.end());
  return out;
}

std::vector<Candidate> inferFor(const Sketch& s, EntityId justAdded,
                                double tol, double angleTolDeg) {
  Draft d;
  if (draftOf(s, justAdded, d)) return infer(s, d, justAdded, tol, angleTolDeg);
  // A point: it can still have been put on another one.
  const Entity* e = s.entity(justAdded);
  std::vector<Candidate> out;
  double x, y;
  if (!e || e->type != GeomType::Point || !s.pointAt(justAdded, 0, x, y)) return out;
  double best = tol * tol;
  Candidate c;
  for (const Entity& o : s.entities()) {
    if (o.id == justAdded) continue;
    for (int q : partsOf(o.type)) {
      double ox, oy;
      if (!s.pointAt(o.id, q, ox, oy)) continue;
      const double d2 = (ox - x) * (ox - x) + (oy - y) * (oy - y);
      if (d2 <= best) { best = d2; c.ops = {justAdded, o.id}; c.parts = {0, q}; }
    }
  }
  if (c.ops.empty()) return out;
  c.type = ConstraintType::Coincident;
  c.glyph = "+"; c.what = "coincident"; c.gu = x; c.gv = y;
  out.push_back(c);
  return out;
}

std::vector<Candidate> wouldAdd(const Sketch& s, const Draft& d, const std::vector<Candidate>& cands) {
  std::vector<Candidate> out;
  if (cands.empty()) return out;
  Sketch trial;
  std::map<EntityId, EntityId> emap;
  if (!replay(s, trial, emap)) return out;
  emap[0] = d.type == GeomType::Line   ? trial.addLine(d.at[0], d.at[1], d.at[2], d.at[3])
          : d.type == GeomType::Circle ? trial.addCircle(d.at[0], d.at[1], d.at[2])
                                       : trial.addArc(d.at[0], d.at[1], d.at[2], d.at[3], d.at[4]);
  if (!emap[0]) return out;
  std::vector<Candidate> there;
  std::vector<std::size_t> from;
  for (std::size_t i = 0; i < cands.size(); ++i) {
    Candidate c = cands[i];
    bool ok = true;
    for (EntityId& id : c.ops) {
      const auto it = emap.find(id);
      if (it == emap.end()) { ok = false; break; }
      id = it->second;
    }
    if (ok) { there.push_back(c); from.push_back(i); }
  }
  const Verdict v = screen(trial, there);
  if (!v.gateUsable) return out;
  for (std::size_t i = 0; i < there.size(); ++i)
    for (const Candidate& a : v.accepted)
      if (a.type == there[i].type && a.ops == there[i].ops && a.parts == there[i].parts) { out.push_back(cands[from[i]]); break; }
  return out;
}

Verdict screen(const Sketch& s, const std::vector<Candidate>& cands) {
  Verdict v;
  if (cands.empty()) return v;

  Sketch base;
  std::map<EntityId, EntityId> emap;
  if (!replay(s, base, emap)) { v.gateUsable = false; return v; }
  const auto d0 = base.solve();
  if (!solved(d0)) {
    // The sketch is already broken. Inferring MORE constraints into a
    // sketch that does not solve is how the FreeCAD message gets emitted;
    // the honest answer is to infer nothing until it is fixed.
    v.gateUsable = false;
    return v;
  }
  v.dofBefore = d0.dof;
  int dof = d0.dof;

  for (const Candidate& c : cands) {
    Sketch trial;
    std::map<EntityId, EntityId> tmap;
    if (!replay(s, trial, tmap)) { v.conflicting.push_back(c); continue; }
    for (const Candidate& a : v.accepted) applyMapped(trial, a, tmap);
    const ConstraintId cid = applyMapped(trial, c, tmap);
    if (!cid) { v.conflicting.push_back(c); continue; }

    const auto d = trial.solve();
    // Rank-neutral means the sketch has exactly as many degrees of freedom
    // with the candidate as without it: the constraint says nothing new.
    // Asking planegcs whether THIS tag is redundant catches the case where
    // the rank test is fooled by a multi-equation constraint.
    if (!solved(d))                                       v.conflicting.push_back(c);
    else if (d.dof >= dof || listed(d.redundant, cid))    v.redundant.push_back(c);
    else { v.accepted.push_back(c); dof = d.dof; }
  }
  v.dofAfter = dof;
  return v;
}

void apply(Sketch& s, const std::vector<Candidate>& accepted) {
  for (const Candidate& c : accepted)
    s.constrain(c.type, c.ops, c.parts, c.value);
}

std::map<EntityId, double> sizesOf(const Sketch& s) {
  std::map<EntityId, double> out;
  double a, b, c, d;
  for (const Entity& e : s.entities()) {
    if (e.type == GeomType::Line && s.lineOf(e.id, a, b, c, d)) out[e.id] = std::hypot(c - a, d - b);
    else if ((e.type == GeomType::Circle || e.type == GeomType::Arc) && s.circleOf(e.id, a, b, c)) out[e.id] = c;
  }
  return out;
}

bool squashed(const Sketch& s, const std::map<EntityId, double>& before) {
  const auto now = sizesOf(s);
  for (const auto& [id, was] : before)
    if (const auto it = now.find(id); was > 1e-9 && it != now.end() && it->second < 0.02 * was) return true;
  return false;
}

std::vector<ConstraintId> inTheWay(const Sketch& s, const std::vector<ConstraintId>& wanted) {
  const auto sizes = sizesOf(s);
  auto holds = [&](const std::vector<ConstraintId>& set) {
    const std::set<ConstraintId> only(set.begin(), set.end());
    // As drawn first; then from starts knocked a little off that, since where
    // it is drawn can be the one place the solver cannot leave.
    for (std::uint32_t seed = 0; seed <= 3; ++seed) {
      Sketch k;
      std::map<EntityId, EntityId> emap;
      if (!replay(s, k, emap, &only)) return true;
      if (seed ? !k.reseat(seed) : !solved(k.solve())) continue;
      std::map<EntityId, double> before;
      for (const auto& [id, size] : sizes) if (const auto it = emap.find(id); it != emap.end()) before[it->second] = size;
      if (!squashed(k, before)) return true;
    }
    return false;
  };
  std::vector<ConstraintId> others;
  for (const Constraint& c : s.constraints())
    if (c.driving && std::find(wanted.begin(), wanted.end(), c.id) == wanted.end()) others.push_back(c.id);
  return fc::sketch::quickXplain(wanted, others, holds);
}

bool reducesDof(const Sketch& s, const Candidate& c) {
  Sketch base;
  std::map<EntityId, EntityId> emap;
  if (!replay(s, base, emap)) return false;
  const auto d0 = base.solve();
  if (!solved(d0)) return false;

  Sketch trial;
  std::map<EntityId, EntityId> tmap;
  if (!replay(s, trial, tmap)) return false;
  const ConstraintId cid = applyMapped(trial, c, tmap);
  if (!cid) return false;
  const auto d = trial.solve();
  return solved(d) && d.dof < d0.dof && !listed(d.redundant, cid);
}

std::vector<EntityId> fullyConstrainedEntities(const Sketch& s) {
  std::vector<EntityId> out;
  // The rank test costs two solves per entity. Past this size the overlay
  // falls back to colouring by the sketch's global DOF, which is what every
  // other package does all the time.
  if (s.entities().empty() || s.entities().size() > 40) return out;

  Sketch scratch;
  std::map<EntityId, EntityId> emap;
  if (!replay(s, scratch, emap)) return out;
  const auto d0 = scratch.solve();
  if (!solved(d0)) return out;
  if (d0.dof == 0) {
    for (const Entity& e : s.entities()) out.push_back(e.id);
    return out;
  }

  for (const Entity& e : s.entities()) {
    auto it = emap.find(e.id);
    if (it == emap.end()) continue;
    const EntityId se = it->second;

    std::vector<ConstraintId> pins;
    for (int p : partsOf(e.type)) {
      double x, y;
      if (!s.pointAt(e.id, p, x, y)) continue;
      pins.push_back(scratch.constrain(fc::sketch::ConstraintType::CoordinateX, {se}, {p}, x));
      pins.push_back(scratch.constrain(fc::sketch::ConstraintType::CoordinateY, {se}, {p}, y));
    }
    if (e.type == GeomType::Circle || e.type == GeomType::Arc) {
      double cx, cy, r;
      if (s.circleOf(e.id, cx, cy, r))
        pins.push_back(scratch.constrain(fc::sketch::ConstraintType::Radius, {se}, {0}, r));
    }

    const auto d = scratch.solve();
    if (solved(d) && d.dof == d0.dof) out.push_back(e.id);

    for (ConstraintId id : pins) scratch.removeConstraint(id);
    scratch.solve();
  }
  return out;
}

}  // namespace autoc
