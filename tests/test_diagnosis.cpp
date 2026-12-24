// Structural diagnosis conformance.
//
// Each check below is one of the four counts on which planegcs' own diagnosis
// was disqualified, turned into something that either passes or does not:
//
//   unit invariance      the same sketch at 1x, 1e-3x and 1e3x must produce
//                        the SAME integer DOF and the SAME groups (#8509,
//                        where an absolute qrpivotThreshold makes the verdict
//                        depend on whether the user works in metres)
//   determinism          200 diagnoses of an unchanged sketch agree exactly
//                        (#5861, where the verdict depends on which line
//                        search ran)
//   IIS correctness      a reported conflict is irreducible: drop any single
//                        member and the constraint is admitted, drop none and
//                        it is not
//   group, not scapegoat an over-constrained rectangle names the whole
//                        dependent set, where conflictingMap's three-tier
//                        vote can only name one member of it
//   positional degeneracy geometry that merely SITS somewhere special is not
//                        redundantly constrained, and is not reported as if
//                        it were

#include "Diagnosis.hpp"
#include "Sketch.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <random>
#include <string>
#include <vector>

using namespace fc::sketch;

static int failures = 0;
static void check(bool ok, const std::string& what) {
  std::printf("  %-68s %s\n", what.c_str(), ok ? "ok" : "FAIL");
  if (!ok) failures++;
}

static std::string listOf(const std::vector<ConstraintId>& v) {
  std::string s = "{";
  for (std::size_t i = 0; i < v.size(); ++i)
    s += (i ? " " : "") + std::to_string(v[i]);
  return s + "}";
}

static bool same(const std::vector<ConstraintId>& a, const std::vector<ConstraintId>& b) {
  return a == b;
}

// A rectangle: 4 lines, coincident corners, 2 horizontal, 2 vertical. The
// constraint ids come out in creation order, so they are the same integers at
// every scale -- which is what makes "identical group membership" checkable.
//   1..4 coincident   5 H(L0)   6 H(L2)   7 V(L1)   8 V(L3)
struct Rect {
  std::vector<EntityId> L;
  ConstraintId hBottom = 5, vRight = 7;
};

static Rect buildRect(Sketch& s, double w, double h) {
  Rect r;
  r.L = {s.addLine(0, 0, w, 0), s.addLine(w, 0, w, h),
         s.addLine(w, h, 0, h), s.addLine(0, h, 0, 0)};
  for (int i = 0; i < 4; ++i)
    s.constrain(ConstraintType::Coincident, {r.L[i], r.L[(i + 1) % 4]}, {1, 0});
  s.constrain(ConstraintType::Horizontal, {r.L[0]});
  s.constrain(ConstraintType::Horizontal, {r.L[2]});
  s.constrain(ConstraintType::Vertical, {r.L[1]});
  s.constrain(ConstraintType::Vertical, {r.L[3]});
  return r;
}

// Fully dimensioned, then deliberately over-constrained with a 90-degree
// angle between an edge that is already horizontal and one that is already
// vertical. The angle is implied; it is NOT the culprit, it is one third of a
// dependent triple.
static ConstraintId overConstrainedRect(Sketch& s, double k) {
  Rect r = buildRect(s, 40 * k, 25 * k);
  s.constrain(ConstraintType::DistanceX, {r.L[0], r.L[0]}, {0, 1}, 40 * k);
  s.constrain(ConstraintType::DistanceY, {r.L[1], r.L[1]}, {0, 1}, 25 * k);
  s.constrain(ConstraintType::CoordinateX, {r.L[0]}, {0}, 0);
  s.constrain(ConstraintType::CoordinateY, {r.L[0]}, {0}, 0);
  return s.constrain(ConstraintType::Angle, {r.L[0], r.L[1]}, {0, 0}, M_PI / 2);
}

// Two bars hinged at a shared point, drawn COLLINEAR and vertical, with the
// far end held by a DistanceY. The Jacobian loses rank at this pose and only
// at this pose: the drop needs both bars parallel to the DistanceY direction,
// and nothing in the constraint set forces that -- the sketch has a free
// degree of freedom and the drawn pose is one point of that family.
//
// This is the case FreeCAD calls "redundant constraints", and the complaint
// about it is the most common one its solver generates.
static void foldedLinkage(Sketch& s, double k) {
  const double a = 10 * k, b = 6 * k;
  auto l1 = s.addLine(0, 0, 0, a);
  auto l2 = s.addLine(0, a, 0, a - b);
  s.constrain(ConstraintType::Coincident, {l1, l2}, {1, 0});
  s.constrain(ConstraintType::CoordinateX, {l1}, {0}, 0);
  s.constrain(ConstraintType::CoordinateY, {l1}, {0}, 0);
  s.constrain(ConstraintType::Distance, {l1, l1}, {0, 1}, a);
  s.constrain(ConstraintType::Distance, {l2, l2}, {0, 1}, b);
  s.constrain(ConstraintType::DistanceY, {l1, l2}, {0, 1}, a - b);
}

// ---------------------------------------------------------------------------

static void gradientsAreExact() {
  // The rank threshold is relative and tight, which only works because the
  // gradients are analytic. That claim is measured here rather than asserted:
  // every equation of a sketch using every constraint type is differenced
  // against its own residual at pseudo-random configurations.
  Sketch s;
  auto l1 = s.addLine(0, 0, 10, 1);
  auto l2 = s.addLine(11, 2, 3, 9);
  auto l3 = s.addLine(1, 1, 4, 7);
  auto c1 = s.addCircle(5, 5, 3);
  auto c2 = s.addCircle(12, 4, 2);
  auto pt = s.addPoint(6, 2);
  auto ar = s.addArc(2, 3, 4, 0.3, 2.1);

  s.constrain(ConstraintType::Coincident, {l1, l2}, {1, 0});
  s.constrain(ConstraintType::PointOnObject, {pt, l3}, {0, 0});
  s.constrain(ConstraintType::Horizontal, {l1});
  s.constrain(ConstraintType::Vertical, {l2});
  s.constrain(ConstraintType::Parallel, {l1, l3});
  s.constrain(ConstraintType::Perpendicular, {l2, l3});
  s.constrain(ConstraintType::Tangent, {l1, c1});
  s.constrain(ConstraintType::Equal, {l1, l2});
  s.constrain(ConstraintType::Equal, {c1, c2});
  s.constrain(ConstraintType::Distance, {l1, l2}, {0, 1}, 7);
  s.constrain(ConstraintType::DistanceX, {l1, l3}, {0, 1}, 2);
  s.constrain(ConstraintType::DistanceY, {l1, l3}, {0, 1}, 3);
  s.constrain(ConstraintType::Radius, {c1}, {}, 3);
  s.constrain(ConstraintType::Diameter, {c2}, {}, 4);
  s.constrain(ConstraintType::Angle, {l1, l2}, {0, 0}, 0.7);
  s.constrain(ConstraintType::CoordinateX, {pt}, {0}, 6);
  s.constrain(ConstraintType::CoordinateY, {pt}, {0}, 2);
  s.constrain(ConstraintType::Coincident, {ar, c1}, {2, 2});
  // An offset, in every form it takes: a line beside a line with its ends
  // tied (one running the same way, one the other way and on the other
  // side), an arc about an arc with its ends tied, a circle about a circle.
  auto ol = s.addLine(0, 3, 10, 4);
  auto orv = s.addLine(9, -2, 1, -3);
  auto oa = s.addArc(2, 3, 6, 0.3, 2.1);
  auto oc = s.addCircle(5, 5, 1.5);
  const int ends = kOffsetStart | kOffsetEnd;
  s.constrain(ConstraintType::Offset, {l1, ol, l1, orv, ar, oa, c1, oc},
              {-1, offsetPart(ends), -1, offsetPart(ends), -1, offsetPart(ends), -1, offsetPart(0)}, 2);

  const std::vector<Equation> eqs = equationsOf(s);
  std::vector<double> p = s.captureParams();

  std::mt19937 rng(20240101);
  std::uniform_real_distribution<double> jitter(-2.0, 2.0);
  double worst = 0;
  int compared = 0;
  for (int trial = 0; trial < 20; ++trial) {
    for (double& v : p) v += jitter(rng);
    std::vector<double> g;
    for (const Equation& e : eqs) {
      g.assign(e.params.size(), 0.0);
      e.gradient(p, g.data());
      for (std::size_t k = 0; k < e.params.size(); ++k) {
        std::vector<double> q = p;
        const double h = 1e-6 * std::max(1.0, std::fabs(p[e.params[k]]));
        q[e.params[k]] = p[e.params[k]] + h;
        const double up = e.residual(q);
        q[e.params[k]] = p[e.params[k]] - h;
        const double down = e.residual(q);
        const double fd = (up - down) / (2 * h);
        const double scale = std::max({std::fabs(fd), std::fabs(g[k]), 1e-3});
        worst = std::max(worst, std::fabs(fd - g[k]) / scale);
        ++compared;
      }
    }
  }
  std::printf("      %d gradient entries, worst relative error %.2e\n", compared, worst);
  check(compared > 400 && worst < 1e-5,
        "analytic gradients match a difference quotient everywhere");
}

static void structureIsConsistent() {
  Sketch s;
  Rect r = buildRect(s, 40, 25);
  (void)r;
  Structure st = analyzeStructure(s);
  check(st.equations == 12 && st.parameters == 16,
        "4 coincidences + 2 H + 2 V expand to 12 scalar equations on 16 params");
  check(st.rank == 12 && st.dof == 4,
        "maximum matching is 12, so the free rectangle has 4 DOF");

  std::vector<int> eqMatch, paramMatch;
  const std::vector<Equation> eqs = equationsOf(s);
  const int m = maximumMatching(eqs, int(s.paramCount()), eqMatch, paramMatch);
  bool sound = m == st.rank;
  for (std::size_t i = 0; i < eqs.size() && sound; ++i) {
    if (eqMatch[i] < 0) continue;
    if (paramMatch[eqMatch[i]] != int(i)) sound = false;
    bool incident = false;
    for (int p : eqs[i].params)
      if (p == eqMatch[i]) incident = true;
    if (!incident) sound = false;
  }
  check(sound, "the matching is a matching: paired both ways, every pair incident");

  Sketch over;
  overConstrainedRect(over, 1.0);
  Structure ost = analyzeStructure(over);
  int overBlocks = 0, excess = 0;
  for (const Block& b : ost.blocks)
    if (b.kind == BlockKind::Over) {
      ++overBlocks;
      excess += b.excess();
    }
  check(overBlocks == 1 && excess == 1,
        "the over-constrained rectangle yields exactly one block with excess 1");
  check(!ost.overDetermined.empty(),
        "over-determination is reported as a block, not as a single constraint");
}

static void unitInvariance() {
  // This is the check planegcs cannot pass. structuralDof counts graph
  // structure and the numerical layer is row-normalised, so neither has an
  // absolute length anywhere in it to compare against.
  int dof[3];
  int generic[3];
  std::vector<std::vector<ConstraintId>> groups[3];
  const double scales[3] = {1.0, 1e-3, 1e3};

  for (int i = 0; i < 3; ++i) {
    Sketch s;
    overConstrainedRect(s, scales[i]);
    Diagnosis d = s.solve();
    dof[i] = d.structuralDof;
    generic[i] = d.genericDof;
    groups[i] = d.dependencyGroups;
    std::printf("      scale %-8g structuralDof=%d genericDof=%d groups=%zu %s\n",
                scales[i], d.structuralDof, d.genericDof, d.dependencyGroups.size(),
                d.dependencyGroups.empty() ? "" : listOf(d.dependencyGroups[0]).c_str());
  }
  check(dof[0] == dof[1] && dof[1] == dof[2],
        "structuralDof is identical at 1x, 1e-3x and 1e3x");
  check(generic[0] == generic[1] && generic[1] == generic[2],
        "genericDof is identical at 1x, 1e-3x and 1e3x");
  check(groups[0] == groups[1] && groups[1] == groups[2],
        "group membership is identical at 1x, 1e-3x and 1e3x");

  int deg[3];
  for (int i = 0; i < 3; ++i) {
    Sketch s;
    foldedLinkage(s, scales[i]);
    Diagnosis d = s.solve();
    deg[i] = int(d.positionallyDegenerate) * 1000 + d.structuralDof * 10 + d.genericDof;
  }
  check(deg[0] == deg[1] && deg[1] == deg[2],
        "the degeneracy verdict is identical at 1x, 1e-3x and 1e3x");
}

static void determinism() {
  Sketch a;
  overConstrainedRect(a, 1.0);
  Sketch b;
  foldedLinkage(b, 1.0);

  for (Sketch* s : {&a, &b}) {
    const Diagnosis first = s->solve();
    bool stable = true;
    int at = 0;
    for (int i = 0; i < 200 && stable; ++i) {
      const Diagnosis d = s->solve();
      at = i;
      stable = d.dof == first.dof && d.structuralDof == first.structuralDof &&
               d.genericDof == first.genericDof && d.status == first.status &&
               d.positionallyDegenerate == first.positionallyDegenerate &&
               d.dependencyGroups == first.dependencyGroups &&
               d.redundant == first.redundant;
    }
    check(stable, std::string("200 diagnoses of an unchanged sketch agree exactly") +
                      (stable ? "" : " (diverged at " + std::to_string(at) + ")"));
  }
}

// One conflict case: build the sketch, return the candidate constraint that
// cannot be satisfied alongside the rest.
struct Conflict {
  const char* name;
  ConstraintId (*build)(Sketch&);
};

static ConstraintId contradictoryWidth(Sketch& s) {
  Rect r = buildRect(s, 40, 25);
  s.constrain(ConstraintType::DistanceX, {r.L[0], r.L[0]}, {0, 1}, 40);
  return s.constrain(ConstraintType::DistanceX, {r.L[0], r.L[0]}, {0, 1}, 10);
}

static ConstraintId impossibleAngle(Sketch& s) {
  Rect r = buildRect(s, 40, 25);
  return s.constrain(ConstraintType::Angle, {r.L[0], r.L[1]}, {0, 0}, 80.0 * M_PI / 180.0);
}

static ConstraintId radiusVersusDiameter(Sketch& s) {
  auto c = s.addCircle(0, 0, 5);
  s.constrain(ConstraintType::Radius, {c}, {}, 5);
  return s.constrain(ConstraintType::Diameter, {c}, {}, 3);
}

static ConstraintId overDimensionedTriangle(Sketch& s) {
  auto a = s.addLine(0, 0, 30, 0);
  auto b = s.addLine(30, 0, 12, 20);
  auto c = s.addLine(12, 20, 0, 0);
  s.constrain(ConstraintType::Coincident, {a, b}, {1, 0});
  s.constrain(ConstraintType::Coincident, {b, c}, {1, 0});
  s.constrain(ConstraintType::Coincident, {c, a}, {1, 0});
  s.constrain(ConstraintType::Distance, {a, a}, {0, 1}, 30);
  s.constrain(ConstraintType::Distance, {b, b}, {0, 1}, 26.9);
  s.constrain(ConstraintType::Distance, {c, c}, {0, 1}, 23.3);
  // Three sides already fix every angle; this one is not one of them.
  return s.constrain(ConstraintType::Angle, {a, b}, {0, 0}, 10.0 * M_PI / 180.0);
}

// Parallel AND perpendicular is only a contradiction once both lines are
// known to have length: a line collapsed to a point satisfies cross = 0 and
// dot = 0 at the same time, and the solver will happily find that. So the
// conflict set here is three constraints, and any tool that answers "the
// perpendicular fights the parallel" has named the wrong set.
static ConstraintId parallelAndPerpendicular(Sketch& s) {
  auto a = s.addLine(0, 0, 10, 0);
  auto b = s.addLine(0, 4, 10, 4);
  s.constrain(ConstraintType::Parallel, {a, b});
  s.constrain(ConstraintType::Distance, {a, a}, {0, 1}, 10);
  s.constrain(ConstraintType::Distance, {b, b}, {0, 1}, 10);
  return s.constrain(ConstraintType::Perpendicular, {a, b});
}

static void iisCorrectness() {
  const Conflict cases[] = {
      {"two widths on one edge", contradictoryWidth},
      {"80 degrees between an H and a V edge", impossibleAngle},
      {"radius 5 with diameter 3", radiusVersusDiameter},
      {"over-dimensioned triangle", overDimensionedTriangle},
      {"parallel and perpendicular at once", parallelAndPerpendicular},
  };

  int produced = 0, irreducible = 0, sufficient = 0;
  for (const Conflict& c : cases) {
    Sketch s;
    const ConstraintId candidate = c.build(s);
    s.solve();
    const std::vector<ConstraintId> iis = s.minimalConflict(candidate);
    std::printf("      %-42s IIS %s\n", c.name, listOf(iis).c_str());
    if (iis.empty()) continue;
    ++produced;

    // Removing none must NOT admit the candidate.
    std::vector<ConstraintId> whole = iis;
    whole.push_back(candidate);
    if (!s.probe(whole)) ++sufficient;

    // Removing any single member must admit it.
    bool everyOne = true;
    for (ConstraintId drop : iis) {
      std::vector<ConstraintId> less;
      for (ConstraintId m : iis)
        if (m != drop) less.push_back(m);
      less.push_back(candidate);
      if (!s.probe(less)) everyOne = false;
    }
    if (everyOne) ++irreducible;
  }

  const int n = int(sizeof(cases) / sizeof(cases[0]));
  check(produced == n, "every conflicting sketch produces a conflict set (" +
                           std::to_string(produced) + "/" + std::to_string(n) + ")");
  check(sufficient == produced,
        "keeping the whole set never admits the constraint (" +
            std::to_string(sufficient) + "/" + std::to_string(produced) + ")");
  check(irreducible == produced,
        "dropping ANY single member admits it -- the set is irreducible (" +
            std::to_string(irreducible) + "/" + std::to_string(produced) + ")");

  // And it is a set, not a scapegoat: at least one of these conflicts is
  // genuinely a pair, which is exactly the answer Fusion says it cannot give.
  Sketch s;
  const ConstraintId angle = impossibleAngle(s);
  s.solve();
  const std::vector<ConstraintId> pair = s.minimalConflict(angle);
  std::vector<ConstraintId> sorted = pair;
  std::sort(sorted.begin(), sorted.end());
  check(same(sorted, {5, 7}),
        "the 80-degree conflict names BOTH H(L0) and V(L1), not one of them");

  // The same point from the other side: parallel plus perpendicular is NOT a
  // conflict until something stops a line collapsing to a point, so the
  // conflict set has to contain the two length dimensions as well. Naming a
  // pair here would be naming the wrong set.
  Sketch pp;
  const ConstraintId perp = parallelAndPerpendicular(pp);
  pp.solve();
  std::vector<ConstraintId> ppIis = pp.minimalConflict(perp);
  std::sort(ppIis.begin(), ppIis.end());
  check(same(ppIis, {1, 2, 3}),
        "parallel + perpendicular conflicts only WITH both length dimensions");

  Sketch bare;
  auto ba = bare.addLine(0, 0, 10, 0);
  auto bb = bare.addLine(0, 4, 10, 4);
  bare.constrain(ConstraintType::Parallel, {ba, bb});
  const ConstraintId barePerp = bare.constrain(ConstraintType::Perpendicular, {ba, bb});
  bare.solve();
  check(bare.minimalConflict(barePerp).empty(),
        "...and without them there is no conflict to report at all");
}

static void redundancyIsAGroup() {
  Sketch s;
  const ConstraintId angle = overConstrainedRect(s, 1.0);
  const Diagnosis d = s.solve();

  std::printf("      planegcs blames %s; the structural layer reports %s\n",
              listOf(d.numericalRedundant).c_str(),
              d.dependencyGroups.empty() ? "{}" : listOf(d.dependencyGroups[0]).c_str());

  check(d.dependencyGroups.size() == 1, "one dependency, so exactly one group");
  std::vector<ConstraintId> g = d.dependencyGroups.empty() ? std::vector<ConstraintId>()
                                                           : d.dependencyGroups[0];
  std::sort(g.begin(), g.end());
  check(same(g, {5, 7, angle}),
        "the group is H(L0) + V(L1) + the angle -- the whole dependent set");
  check(d.numericalRedundant.size() == 1 && d.numericalRedundant[0] != 5 &&
            d.numericalRedundant[0] != 7,
        "planegcs names ONE member of that set: the scapegoat this replaces");
  check(d.status == SolveStatus::Redundant, "a genuine dependency is still reported");

  // Minimality, checked the same way the IIS is: drop any member and the rest
  // stop being dependent.
  Sketch t;
  overConstrainedRect(t, 1.0);
  bool everyMemberMatters = true;
  for (ConstraintId drop : g) {
    Sketch u;
    overConstrainedRect(u, 1.0);
    u.removeConstraint(drop);
    const Diagnosis e = u.solve();
    if (!e.dependencyGroups.empty()) everyMemberMatters = false;
  }
  check(everyMemberMatters,
        "removing any single member of the group leaves nothing dependent");

  // Three ways of saying the same parallelism: the group is all three.
  Sketch p;
  auto a = p.addLine(0, 0, 10, 0), b = p.addLine(0, 5, 10, 5), c = p.addLine(0, 9, 10, 9);
  p.constrain(ConstraintType::Parallel, {a, b});
  p.constrain(ConstraintType::Parallel, {b, c});
  p.constrain(ConstraintType::Parallel, {a, c});
  const Diagnosis pd = p.solve();
  std::vector<ConstraintId> pg = pd.dependencyGroups.empty()
                                     ? std::vector<ConstraintId>()
                                     : pd.dependencyGroups[0];
  std::sort(pg.begin(), pg.end());
  check(same(pg, {1, 2, 3}),
        "transitive parallelism reports all three constraints, not the last one");
}

static void degeneracyIsNotRedundancy() {
  Sketch s;
  foldedLinkage(s, 1.0);
  const Diagnosis d = s.solve();

  std::printf("      folded pose: structuralDof=%d planegcsDof=%d genericDof=%d "
              "planegcs redundant=%s\n",
              d.structuralDof, d.numericalDof, d.genericDof,
              listOf(d.numericalRedundant).c_str());

  check(d.positionallyDegenerate,
        "two lines parallel by accident are reported as POSITIONALLY degenerate");
  check(d.dependencyGroups.empty() && d.redundant.empty(),
        "...and NOT as redundantly constrained");
  check(d.structuralDof == 1 && d.genericDof == 1,
        "the sketch really does still have its one degree of freedom");
  check(d.numericalDof > d.genericDof,
        "planegcs loses that degree of freedom to the pose, which is the bug");
  check(!d.numericalRedundant.empty(),
        "planegcs calls the same sketch redundantly constrained: " +
            listOf(d.numericalRedundant));

  // The identical constraint set, drawn away from the fold: nothing to report
  // from either layer. The difference is the pose and nothing else.
  Sketch g;
  auto l1 = g.addLine(0, 0, 8, 6);
  auto l2 = g.addLine(8, 6, 12, 2);
  g.constrain(ConstraintType::Coincident, {l1, l2}, {1, 0});
  g.constrain(ConstraintType::CoordinateX, {l1}, {0}, 0);
  g.constrain(ConstraintType::CoordinateY, {l1}, {0}, 0);
  g.constrain(ConstraintType::Distance, {l1, l1}, {0, 1}, 10);
  g.constrain(ConstraintType::Distance, {l2, l2}, {0, 1}, 6);
  g.constrain(ConstraintType::DistanceY, {l1, l2}, {0, 1}, 4);
  const Diagnosis gd = g.solve();
  check(!gd.positionallyDegenerate && gd.dependencyGroups.empty() &&
            gd.structuralDof == 1 && gd.genericDof == 1,
        "the same constraints away from the fold are clean from both layers");

  // Accidental parallelism on its own must never invent a dependency.
  Sketch f;
  auto p1 = f.addLine(0, 0, 10, 0);
  auto p2 = f.addLine(0, 5, 10, 5);
  f.constrain(ConstraintType::Equal, {p1, p2});
  const Diagnosis fd = f.solve();
  check(fd.dependencyGroups.empty() && !fd.positionallyDegenerate &&
            fd.status == SolveStatus::Ok,
        "two free lines drawn parallel are just two lines");
}

static void probesLeaveNoTrace() {
  // Everything above is a question, and a question must not move the model.
  Sketch s;
  const ConstraintId bad = contradictoryWidth(s);
  s.solve();
  const std::vector<double> before = s.captureParams();
  s.minimalConflict(bad);
  s.probe({1, 2, 3});
  s.reseat(9);
  s.restoreParams(before);
  const std::vector<double> after = s.captureParams();
  bool identical = before.size() == after.size();
  for (std::size_t i = 0; i < after.size() && identical; ++i)
    identical = before[i] == after[i];
  check(identical, "probing is bit-identical: minimalConflict moves nothing");

  Sketch t;
  overConstrainedRect(t, 1.0);
  t.solve();
  const std::vector<double> p0 = t.captureParams();
  t.solve();
  const std::vector<double> p1 = t.captureParams();
  bool stable = p0.size() == p1.size();
  for (std::size_t i = 0; i < p1.size() && stable; ++i) stable = p0[i] == p1[i];
  check(stable, "a second solve of an unchanged sketch lands on the same numbers");
}

// A box with its four corners on a circle. A rectangle with three corners on
// a circle has its fourth there too, so one of the four "on the circle"
// constraints takes no freedom away -- but only EXACTLY on the solution, which
// is where a rank threshold as tight as the solver's own accuracy cannot see
// it. The circle can still be made bigger: that must be counted.
static void boxInACircle() {
  Sketch s;
  auto c = s.addCircle(0, 0, 10);
  s.constrain(ConstraintType::CoordinateX, {c}, {2}, 0.0);
  s.constrain(ConstraintType::CoordinateY, {c}, {2}, 0.0);
  const double k = 10 / std::sqrt(2.0), w = 8, h = 6;
  (void)k;
  auto a = s.addLine(-w, -h, w, -h), b = s.addLine(w, -h, w, h), d = s.addLine(w, h, -w, h), e = s.addLine(-w, h, -w, -h);
  s.constrain(ConstraintType::Coincident, {a, b}, {1, 0});
  s.constrain(ConstraintType::Coincident, {b, d}, {1, 0});
  s.constrain(ConstraintType::Coincident, {d, e}, {1, 0});
  s.constrain(ConstraintType::Coincident, {e, a}, {1, 0});
  s.constrain(ConstraintType::Horizontal, {a});
  s.constrain(ConstraintType::Horizontal, {d});
  s.constrain(ConstraintType::Vertical, {b});
  s.constrain(ConstraintType::Vertical, {e});
  for (auto l : {a, b, d, e}) s.constrain(ConstraintType::PointOnObject, {l, c}, {0, 0});
  Diagnosis dg = s.solve();
  check(dg.status == SolveStatus::Ok || dg.status == SolveStatus::Redundant, "a box with its corners on a circle solves");
  check(dg.dof == 2, "it can still change its radius and its proportions: 2 free (" + std::to_string(dg.dof) +
                         ", structural " + std::to_string(dg.structuralDof) + ", generic " + std::to_string(dg.genericDof) + ")");
  s.constrain(ConstraintType::Equal, {a, b});
  dg = s.solve();
  check(dg.dof == 1 && !dg.fullyConstrained(),
        "made square it can still change its radius: 1 free, not fully constrained (" + std::to_string(dg.dof) +
            ", structural " + std::to_string(dg.structuralDof) + ", generic " + std::to_string(dg.genericDof) + ")");
  check(!dg.entityFullyConstrained(c), "and the circle is one of the things that can still move");
}

int main() {
  std::printf("structural diagnosis conformance\n");

  std::printf("\n-- a box in a circle\n");
  boxInACircle();

  std::printf("\n-- gradients\n");
  gradientsAreExact();

  std::printf("\n-- matching and Dulmage-Mendelsohn\n");
  structureIsConsistent();

  std::printf("\n-- unit invariance (#8509)\n");
  unitInvariance();

  std::printf("\n-- determinism (#5861)\n");
  determinism();

  std::printf("\n-- minimal conflicting subsets\n");
  iisCorrectness();

  std::printf("\n-- redundancy is a group, not a scapegoat\n");
  redundancyIsAGroup();

  std::printf("\n-- positional degeneracy told apart from redundancy\n");
  degeneracyIsNotRedundancy();

  std::printf("\n-- probes are read-only\n");
  probesLeaveNoTrace();

  std::printf("\n%s (%d failure%s)\n", failures ? "FAILED" : "PASSED", failures,
              failures == 1 ? "" : "s");
  return failures ? 1 : 0;
}
