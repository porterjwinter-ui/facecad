// Structural diagnosis -- Layer S.
//
// planegcs' own diagnosis is disqualified on four counts, each of them
// measured rather than argued:
//
//  * `int diagnose(Algorithm alg = DogLeg)` decides whether a sketch is
//    well-constrained by running a nonlinear solve, so the verdict depends on
//    which line search ran. FreeCAD #5861 ("LM reports Sketch to be fully
//    constrained which it isn't") has been open since 2019, closed as not
//    planned.
//  * `qrpivotThreshold = 1e-13` is an ABSOLUTE pivot tolerance, so the same
//    model in metres and in millimetres gets different answers (#8509).
//  * "which constraint is redundant" is settled by a three-tier popularity
//    contest over conflictingMap, which necessarily names a scapegoat when
//    the truth is a group.
//  * diagnose() runs a whole extra nonlinear solve inside itself.
//
// Layer S answers the same questions from the bipartite incidence graph of
// (scalar equations) x (free parameters): Hopcroft-Karp maximum matching,
// then a Dulmage-Mendelsohn decomposition into under-, well- and
// over-determined blocks. The DOF that falls out counts graph structure, so
// it cannot depend on a line search, on a pivot threshold, or on whether the
// user works in metres. It is the same integer at every scale by
// construction, not by tuning.
//
// Structure alone is generic: it cannot see that `horizontal + vertical`
// already implies a 90-degree angle, because that fact lives in the values
// and not in the incidence pattern. So a numerical layer sits on top of it --
// an analytically differentiated, ROW-NORMALISED Jacobian whose rank
// threshold is relative rather than absolute, which is the #8509 fix -- and
// the two verdicts are compared:
//
//   rank deficient here AND at other points of the same solution set
//       -> a genuine dependency. Report the whole group.
//   rank deficient here but NOT at other points of the same solution set
//       -> positional degeneracy: the geometry merely happens to sit
//          somewhere special right now. FreeCAD calls these redundant, which
//          is wrong, and is the single most complained-about solver message.
//
// Those other points are reached by kicking the geometry and re-solving.
// There is no way round that: telling the two cases apart requires actually
// looking somewhere else on the manifold.

#pragma once

#include "Sketch.hpp"

#include <cstdint>
#include <functional>
#include <vector>

namespace fc::sketch {

// One SCALAR equation. A user constraint contributes one of these per scalar
// it actually imposes -- Coincident contributes two -- because the bipartite
// graph is only meaningful at that granularity. Anything coarser counts a
// coincidence as one equation and lands on the wrong DOF.
struct Equation {
  ConstraintId  source = 0;        // 0 for an implicit rule (arc endpoints)
  std::uint64_t key    = 0;        // grouping key; implicit rules get the top bit
  std::vector<int> params;         // global parameter indices, in gradient order
  std::function<double(const std::vector<double>&)>        residual;
  std::function<void(const std::vector<double>&, double*)> gradient;

  bool implicit() const { return source == 0; }
};

enum class BlockKind : std::uint8_t { Under, Well, Over };

// One block of the Dulmage-Mendelsohn decomposition. `excess` > 0 means the
// block carries more equations than it has parameters to spend them on --
// that is over-determination, and it is a property of the BLOCK, never of one
// constraint inside it.
struct Block {
  BlockKind kind = BlockKind::Well;
  int equations = 0;
  int parameters = 0;
  std::vector<ConstraintId> constraints;
  int excess() const { return equations - parameters; }
};

struct Structure {
  int equations  = 0;
  int parameters = 0;
  int rank       = 0;   // maximum bipartite matching == structural rank
  int dof        = 0;   // parameters - rank
  std::vector<Block> blocks;
  std::vector<ConstraintId> overDetermined;   // constraints in Over blocks
  // One entry per parameter: 1 if the parameter sits in the under-determined
  // (horizontal) block and can therefore still move. This is the per-parameter
  // form of the DOF count, and it is what lets the canvas colour each curve by
  // whether IT is pinned rather than colouring the whole sketch one way.
  std::vector<char> freeParam;
};

// Mirror of what Sketch::rebuildSolver actually registers, expanded to scalar
// equations. If rebuildSolver would skip a constraint (operands of the wrong
// kind, say) this skips it too, so the two layers always look at the same
// system and a disagreement between them means something.
std::vector<Equation> equationsOf(const Sketch& s);

// Hopcroft-Karp. Returns the matching size; fills eqMatch[i] = parameter
// matched to equation i (-1 if none) and paramMatch[j] likewise.
int maximumMatching(const std::vector<Equation>& eqs, int parameters,
                    std::vector<int>& eqMatch, std::vector<int>& paramMatch);

// Pure and read-only: no solve, no geometry touched, no thresholds.
Structure analyzeStructure(const Sketch& s);

// QuickXplain (Junker 2004). Returns a MINIMAL subset of `candidates` that is
// inconsistent together with `background` -- every proper subset of the
// answer is consistent with the background, which is what makes it an
// irreducible inconsistent subset rather than a scapegoat. Empty if the whole
// set is consistent, or if the background alone already is not.
std::vector<ConstraintId> quickXplain(
    const std::vector<ConstraintId>& background,
    const std::vector<ConstraintId>& candidates,
    const std::function<bool(const std::vector<ConstraintId>&)>& consistent);

// Fill the structural fields of `d`. May move the sketch to probe other
// points of the solution set, but restores it exactly before returning.
void diagnose(Sketch& s, Diagnosis& d);

}  // namespace fc::sketch
