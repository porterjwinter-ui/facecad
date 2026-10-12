#include "AutoConstrain.hpp"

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

bool replay(const Sketch& src, Sketch& dst, std::map<EntityId, EntityId>& emap) {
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

std::vector<Candidate> inferFor(const Sketch& s, EntityId justAdded,
                                double tol, double angleTolDeg) {
  std::vector<Candidate> out;
  const Entity* e = s.entity(justAdded);
  if (!e) return out;

  const double tol2 = tol * tol;

  auto nearestOther = [&](double x, double y, EntityId& oid, int& opart) {
    double best = tol2;
    bool found = false;
    for (const Entity& o : s.entities()) {
      if (o.id == justAdded) continue;
      for (int p : partsOf(o.type)) {
        double ox, oy;
        if (!s.pointAt(o.id, p, ox, oy)) continue;
        const double d2 = (ox - x) * (ox - x) + (oy - y) * (oy - y);
        if (d2 <= best) { best = d2; oid = o.id; opart = p; found = true; }
      }
    }
    return found;
  };

  // --- coincidence: an endpoint dropped on top of an existing one ---------
  for (int p : partsOf(e->type)) {
    double x, y;
    if (!s.pointAt(justAdded, p, x, y)) continue;
    EntityId oid = 0; int opart = 0;
    if (!nearestOther(x, y, oid, opart)) continue;
    Candidate c;
    c.type  = fc::sketch::ConstraintType::Coincident;
    c.ops   = {justAdded, oid};
    c.parts = {p, opart};
    c.glyph = "+";
    c.what  = "coincident";
    c.gu = x; c.gv = y;
    out.push_back(c);
  }

  if (e->type == GeomType::Line) {
    double x1, y1, x2, y2;
    if (s.lineOf(justAdded, x1, y1, x2, y2)) {
      const double dx = x2 - x1, dy = y2 - y1;
      const double len = std::hypot(dx, dy);
      if (len > 1e-9) {
        // --- axis alignment ------------------------------------------------
        const double adeg = std::fabs(std::atan2(dy, dx) * 180.0 / M_PI);
        const double fromH = std::min(adeg, 180.0 - adeg);
        const double fromV = std::fabs(adeg - 90.0);
        if (fromH <= angleTolDeg || fromV <= angleTolDeg) {
          Candidate c;
          const bool horiz = fromH <= fromV;
          c.type  = horiz ? fc::sketch::ConstraintType::Horizontal
                          : fc::sketch::ConstraintType::Vertical;
          c.ops   = {justAdded};
          c.parts = {0};
          c.glyph = horiz ? "H" : "V";
          c.what  = horiz ? "horizontal" : "vertical";
          c.gu = 0.5 * (x1 + x2); c.gv = 0.5 * (y1 + y2);
          out.push_back(c);
        }

        // --- point-on-object: an endpoint landing on another line's body ---
        for (int p : {0, 1}) {
          double px, py;
          if (!s.pointAt(justAdded, p, px, py)) continue;
          for (const Entity& o : s.entities()) {
            if (o.id == justAdded || o.type != GeomType::Line) continue;
            double ax, ay, bx, by;
            if (!s.lineOf(o.id, ax, ay, bx, by)) continue;
            const double ex = bx - ax, ey = by - ay;
            const double L2 = ex * ex + ey * ey;
            if (L2 < 1e-18) continue;
            double t = ((px - ax) * ex + (py - ay) * ey) / L2;
            // Only the interior counts: at either end the coincidence above
            // is the stronger and more specific reading of the same gesture.
            if (t < 0.05 || t > 0.95) continue;
            const double qx = ax + ex * t, qy = ay + ey * t;
            if ((qx - px) * (qx - px) + (qy - py) * (qy - py) > tol2) continue;
            Candidate c;
            c.type  = fc::sketch::ConstraintType::PointOnObject;
            c.ops   = {justAdded, o.id};
            c.parts = {p, 0};
            c.glyph = "~";
            c.what  = "point on object";
            c.gu = px; c.gv = py;
            out.push_back(c);
            break;
          }
        }
      }
    }
  }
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
