// Auto-constraint inference, and the gate that decides what actually lands.
//
// Inference itself is the easy half and every CAD package has it. The half
// that decides whether it is trustworthy is the COMMIT GATE: every candidate
// is applied to a scratch copy of the sketch and solved there first, and it
// is kept only if the solve stays clean AND the rank strictly improves.
// A candidate that conflicts is dropped; a candidate that is rank-neutral
// (redundant) is dropped. That makes FreeCAD's
//   "Autoconstraints cause conflicting constraints - Please report!"
// structurally unreachable rather than merely rare: the message exists there
// because its auto-constraints are applied first and diagnosed afterwards.
//
// The scratch copy is a REPLAY, not a copy. fc::sketch::Sketch is
// deliberately non-copyable -- planegcs holds raw double* into its parameter
// deque -- so the only honest way to get a second one is to rebuild it from
// the public geometry and constraint lists.

#pragma once

#include "Sketch.hpp"

#include <map>
#include <string>
#include <vector>

namespace autoc {

using fc::sketch::ConstraintId;
using fc::sketch::ConstraintType;
using fc::sketch::EntityId;
using fc::sketch::Sketch;

struct Candidate {
  ConstraintType        type = ConstraintType::Coincident;
  std::vector<EntityId> ops;
  std::vector<int>      parts;
  double                value = 0;
  std::string           glyph;      // what the viewport draws at the moment of inference
  std::string           what;       // spelled out, for the status line
  double                gu = 0, gv = 0;   // glyph anchor, in sketch coordinates
};

struct Verdict {
  std::vector<Candidate> accepted;
  std::vector<Candidate> conflicting;   // dropped: would not solve
  std::vector<Candidate> redundant;     // dropped: rank-neutral
  int  dofBefore = 0;
  int  dofAfter  = 0;
  bool gateUsable = true;   // false when the sketch did not solve to begin with
};

// Rebuild `src` inside `dst`, filling emap with old -> new entity ids.
bool replay(const Sketch& src, Sketch& dst, std::map<EntityId, EntityId>& emap);

// Candidates implied by an entity that was just drawn. `tol` is in model
// units (the caller converts a pixel radius); `angleTolDeg` is the
// axis-alignment window, a few degrees, as in every other CAD line tool.
std::vector<Candidate> inferFor(const Sketch& s, EntityId justAdded,
                                double tol, double angleTolDeg);

// The gate. Nothing reaches the real sketch that has not passed through here.
Verdict screen(const Sketch& s, const std::vector<Candidate>& cands);

// Put the accepted candidates on the real sketch, in order.
void apply(Sketch& s, const std::vector<Candidate>& accepted);

// Would this dimension actually remove a degree of freedom? Used to decide
// which in-canvas value fields are worth offering: a field for a quantity
// the sketch has already pinned is a field whose value cannot survive, which
// is exactly the confusion the lock glyph exists to prevent.
bool reducesDof(const Sketch& s, const Candidate& c);

// Entities whose every defining point is pinned, by the standard rank test:
// adding a coordinate pin at the current position changes no degree of
// freedom. This is what lets the overlay colour per entity rather than
// colouring the whole sketch by its global DOF.
std::vector<EntityId> fullyConstrainedEntities(const Sketch& s);

}  // namespace autoc
