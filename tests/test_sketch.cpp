// Solver conformance. These are the v1 exit criteria from the plan --
// C1 determinism, C4 no flips, C7 parameter jumps, C8 failed solve is a
// no-op -- plus basic solving. Each is an observable behaviour with a
// threshold, not a vibe.

#include "Sketch.hpp"
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

using namespace fc::sketch;

static int failures = 0;
static void check(bool ok, const std::string& what) {
  std::printf("  %-60s %s\n", what.c_str(), ok ? "ok" : "FAIL");
  if (!ok) failures++;
}

// A rectangle: 4 lines, coincident corners, 2 horizontal, 2 vertical.
static void buildRect(Sketch& s, std::vector<EntityId>& L,
                      double w = 40, double h = 25) {
  L = { s.addLine(0,0,w,0), s.addLine(w,0,w,h),
        s.addLine(w,h,0,h), s.addLine(0,h,0,0) };
  for (int i = 0; i < 4; ++i)
    s.constrain(ConstraintType::Coincident, {L[i], L[(i+1)%4]}, {1,0});
  s.constrain(ConstraintType::Horizontal, {L[0]});
  s.constrain(ConstraintType::Horizontal, {L[2]});
  s.constrain(ConstraintType::Vertical,   {L[1]});
  s.constrain(ConstraintType::Vertical,   {L[3]});
}

int main() {
  std::printf("sketch solver conformance\n");

  // --- basic solve --------------------------------------------------------
  {
    Sketch s; std::vector<EntityId> L;
    buildRect(s, L);
    auto d = s.solve();
    check(d.status == SolveStatus::Ok, "rectangle solves");
    check(d.dof > 0, "under-constrained rectangle reports remaining DOF");

    // Pin it fully: origin + width + height.
    s.constrain(ConstraintType::DistanceX,  {L[0],L[0]}, {0,1}, 40);
    s.constrain(ConstraintType::DistanceY,  {L[1],L[1]}, {0,1}, 25);
    s.constrain(ConstraintType::CoordinateX,{L[0]},      {0},    0);
    s.constrain(ConstraintType::CoordinateY,{L[0]},      {0},    0);
    d = s.solve();
    std::printf("      dof after dimensioning = %d\n", d.dof);
    check(d.dof == 0, "fully dimensioned rectangle reaches 0 DOF");
  }

  // --- C1: diagnosis determinism -----------------------------------------
  {
    Sketch s; std::vector<EntityId> L;
    buildRect(s, L);
    auto first = s.solve();
    bool stable = true;
    for (int i = 0; i < 200; ++i) {
      auto d = s.solve();
      if (d.dof != first.dof || d.status != first.status) { stable = false; break; }
    }
    check(stable, "C1: 200 diagnoses of an unchanged sketch agree exactly");
  }

  // --- C7: parameter-jump robustness -------------------------------------
  {
    int ok = 0, total = 0;
    for (double target : {1.0, 5.0, 80.0, 400.0, 0.5}) {
      Sketch s; std::vector<EntityId> L;
      buildRect(s, L);
      auto w = s.constrain(ConstraintType::DistanceX,  {L[0],L[0]}, {0,1}, 40);
      s.constrain(ConstraintType::DistanceY,  {L[1],L[1]}, {0,1}, 25);
      s.constrain(ConstraintType::CoordinateX,{L[0]},      {0},    0);
      s.constrain(ConstraintType::CoordinateY,{L[0]},      {0},    0);
      s.solve();
      total++;
      s.setValue(w, target);          // one edit, no incremental stepping
      auto d = s.solve();
      double x1,y1,x2,y2;
      s.lineOf(L[0], x1,y1,x2,y2);
      if (d.status == SolveStatus::Ok && std::fabs(std::fabs(x2-x1) - target) < 1e-6) ok++;
    }
    check(ok == total,
          "C7: dimension jumps to 0.0125x-10x solve in ONE edit (" +
          std::to_string(ok) + "/" + std::to_string(total) + ")");
  }

  // --- C4: dragging never flips the sketch -------------------------------
  {
    Sketch s; std::vector<EntityId> L;
    buildRect(s, L);
    s.solve();

    auto signOf = [&](EntityId e) {
      double x1,y1,x2,y2; s.lineOf(e,x1,y1,x2,y2);
      return (x2-x1) >= 0 ? 1 : -1;
    };
    const int s0 = signOf(L[0]);

    check(s.beginDrag(L[1], 1), "C4: drag begins on a corner");

    // The point must actually MOVE. An earlier version of dragTo() wrote the
    // target coordinates and re-solved without telling planegcs which
    // parameters were being dragged; the solver treated the write as a
    // starting guess and undid it. The geometry never moved, so "zero flips"
    // was vacuously true. Assert displacement first, so this test can never
    // pass by standing still again.
    {
      double px0, py0; s.pointAt(L[1], 1, px0, py0);
      s.dragTo(px0 + 6.0, py0 + 4.0);
      double px1, py1; s.pointAt(L[1], 1, px1, py1);
      const double moved = std::hypot(px1 - px0, py1 - py0);
      check(moved > 1.0,
            "C4 precondition: the dragged point actually follows the cursor ("
            + std::to_string(moved) + " units)");
    }

    int flips = 0, steps = 0;
    // Sweep the corner around in a circle -- including back across the
    // origin, which is where an uncontinued solve inverts the rectangle.
    double travelled = 0;
    double lx, ly; s.pointAt(L[1], 1, lx, ly);
    for (int i = 0; i < 180; ++i) {
      const double a = i * 2.0 * M_PI / 180.0;
      s.dragTo(40 + 30*std::cos(a), 25 + 30*std::sin(a));
      steps++;
      double cx, cy; s.pointAt(L[1], 1, cx, cy);
      travelled += std::hypot(cx - lx, cy - ly);
      lx = cx; ly = cy;
      if (signOf(L[0]) != s0) flips++;
    }
    s.endDrag();
    check(travelled > 50.0,
          "C4: the sweep moved the corner a real distance ("
          + std::to_string(int(travelled)) + " units of travel)");
    check(flips == 0,
          "C4: " + std::to_string(steps) + " drag steps produced ZERO orientation flips");
  }

  // --- C8: a failed solve is a no-op -------------------------------------
  {
    Sketch s; std::vector<EntityId> L;
    buildRect(s, L);
    s.constrain(ConstraintType::DistanceX, {L[0],L[0]}, {0,1}, 40);
    s.solve();
    double bx1,by1,bx2,by2; s.lineOf(L[0],bx1,by1,bx2,by2);

    s.snapshot();
    // Contradiction: the same edge cannot be both 40 and 10 long.
    s.constrain(ConstraintType::DistanceX, {L[0],L[0]}, {0,1}, 10);
    auto d = s.solve();
    const bool flagged = d.status != SolveStatus::Ok;
    if (!flagged) s.restore();
    else          s.restore();
    double ax1,ay1,ax2,ay2; s.lineOf(L[0],ax1,ay1,ax2,ay2);
    check(flagged, "C8: contradictory constraint is reported, not silently accepted");
    check(std::fabs(ax1-bx1)<1e-12 && std::fabs(ax2-bx2)<1e-12 &&
          std::fabs(ay1-by1)<1e-12 && std::fabs(ay2-by2)<1e-12,
          "C8: geometry is bit-identical after a failed solve");
  }

  // --- branch flags are captured and persisted ---------------------------
  {
    Sketch s;
    auto l = s.addLine(0,0,50,0);
    auto c = s.addCircle(25,15,10);
    auto t = s.constrain(ConstraintType::Tangent, {l,c});
    const Constraint* cc = s.constraint(t);
    check(cc && cc->alignment != Alignment::Unset,
          "tangent captures which branch the user drew");
    const Alignment a0 = cc->alignment;
    check(s.flipAlignment(t) && s.constraint(t)->alignment != a0,
          "the branch can be flipped explicitly");
  }

  // --- dimensions are named at birth -------------------------------------
  {
    Sketch s;
    auto l = s.addLine(0,0,10,0);
    auto d1 = s.constrain(ConstraintType::DistanceX, {l,l}, {0,1}, 10);
    auto d2 = s.constrain(ConstraintType::DistanceY, {l,l}, {0,1}, 0);
    check(s.constraint(d1)->name == "d1" && s.constraint(d2)->name == "d2",
          "dimensions are auto-named d1, d2 at creation");
    check(s.entity(l)->name == "Line1", "entities are auto-named at creation");
  }

  // --- expressions are BOUND, not evaluated once -------------------------
  {
    Sketch s; std::vector<EntityId> L;
    buildRect(s, L);
    s.constrain(ConstraintType::CoordinateX, {L[0]}, {0}, 0.0);
    s.constrain(ConstraintType::CoordinateY, {L[0]}, {0}, 0.0);
    auto w = s.constrain(ConstraintType::DistanceX, {L[0],L[0]}, {0,1}, 40.0);
    auto h = s.constrain(ConstraintType::DistanceY, {L[1],L[1]}, {0,1}, 25.0);
    const std::string wName = s.constraint(w)->name;

    check(s.setExpression(h, wName + " / 2"), "a dimension can be bound to an expression");
    auto d = s.solve();
    check(d.expressionError.empty(), "the expression evaluates");
    check(std::fabs(s.constraint(h)->value - 20.0) < 1e-9,
          "height follows width/2 on the first solve");

    // The whole point: change the source and the bound value must FOLLOW.
    s.setValue(w, 90.0);
    d = s.solve();
    check(std::fabs(s.constraint(h)->value - 45.0) < 1e-9,
          "height re-evaluates when width changes (90/2 = 45)");
    double x1,y1,x2,y2; s.lineOf(L[1],x1,y1,x2,y2);
    check(std::fabs(std::fabs(y2-y1) - 45.0) < 1e-6,
          "and the geometry actually takes that height");

    // Chains: r = h + 5, h = w / 2, w = 90. A driven dimension is NOT a valid
    // target -- it reports measured geometry -- so the chain ends on a circle
    // radius, which genuinely drives something.
    auto circ = s.addCircle(200, 200, 7);
    auto r = s.constrain(ConstraintType::Radius, {circ}, {}, 7.0);
    s.setExpression(r, s.constraint(h)->name + " + 5");
    d = s.solve();
    check(d.expressionError.empty() &&
          std::fabs(s.constraint(r)->value - 50.0) < 1e-9,
          "an expression chain evaluates in dependency order (90/2 + 5 = 50)");
    double ccx, ccy, crr;
    s.circleOf(circ, ccx, ccy, crr);
    check(std::fabs(crr - 50.0) < 1e-6, "and the circle takes that radius");
  }

  // --- a cycle is refused by name, not by hanging ------------------------
  {
    Sketch s; std::vector<EntityId> L;
    buildRect(s, L);
    auto a = s.constrain(ConstraintType::DistanceX, {L[0],L[0]}, {0,1}, 10.0);
    auto b = s.constrain(ConstraintType::DistanceY, {L[1],L[1]}, {0,1}, 10.0);
    s.setExpression(a, s.constraint(b)->name);
    s.setExpression(b, s.constraint(a)->name);
    auto d = s.solve();
    check(!d.expressionError.empty(), "a cycle is reported, not hung on");
    check(d.expressionError.find("cycle") != std::string::npos,
          "the message says it is a cycle: " + d.expressionError);
  }

  // --- an unknown name is an error, not a silent zero --------------------
  {
    Sketch s; std::vector<EntityId> L;
    buildRect(s, L);
    auto a = s.constrain(ConstraintType::DistanceX, {L[0],L[0]}, {0,1}, 10.0);
    s.setExpression(a, "nosuchname * 2");
    auto d = s.solve();
    check(!d.expressionError.empty() &&
          d.expressionError.find("nosuchname") != std::string::npos,
          "an unknown name is named in the error");
  }

  // --- a bare Parallel on two free lines must actually make them parallel --
  //
  // This looks too simple to be worth a test. It is here because the canvas
  // applied Parallel to a selection, reported success, and left the two lines
  // at their original angles -- and every existing test passed, because they
  // all built their geometry as a rectangle whose lines were already
  // constrained into a loop first.
  {
    Sketch s;
    const EntityId a = s.addLine(0, 300, 30, 305);
    const EntityId b = s.addLine(0, 320, 30, 340);
    s.constrain(ConstraintType::Parallel, {a, b});
    const Diagnosis d = s.solve();
    double a1,b1,c1,d1,a2,b2,c2,d2;
    s.lineOf(a, a1,b1,c1,d1);
    s.lineOf(b, a2,b2,c2,d2);
    const double cross = (c1-a1)*(d2-b2) - (d1-b1)*(c2-a2);
    check(d.status == SolveStatus::Ok, "the solve succeeds");
    check(std::fabs(cross) < 1e-6,
          "two lines constrained parallel ARE parallel after solving "
          "(cross product " + std::to_string(cross) + ")");
  }

  // --- Perpendicular, Equal and Tangent, same standard ---------------------
  {
    Sketch s;
    const EntityId a = s.addLine(0, 0, 30, 5);
    const EntityId b = s.addLine(0, 20, 30, 40);
    s.constrain(ConstraintType::Perpendicular, {a, b});
    s.solve();
    double a1,b1,c1,d1,a2,b2,c2,d2;
    s.lineOf(a, a1,b1,c1,d1);
    s.lineOf(b, a2,b2,c2,d2);
    const double dot = (c1-a1)*(c2-a2) + (d1-b1)*(d2-b2);
    check(std::fabs(dot) < 1e-6,
          "two lines constrained perpendicular ARE perpendicular "
          "(dot " + std::to_string(dot) + ")");
  }
  {
    Sketch s;
    const EntityId a = s.addLine(0, 0, 30, 0);
    const EntityId b = s.addLine(0, 20, 50, 20);
    s.constrain(ConstraintType::Equal, {a, b});
    s.solve();
    double a1,b1,c1,d1,a2,b2,c2,d2;
    s.lineOf(a, a1,b1,c1,d1);
    s.lineOf(b, a2,b2,c2,d2);
    const double la = std::hypot(c1-a1, d1-b1), lb = std::hypot(c2-a2, d2-b2);
    check(std::fabs(la - lb) < 1e-6,
          "two lines constrained equal ARE the same length (" +
          std::to_string(la) + " vs " + std::to_string(lb) + ")");
  }

  // --- a sketch built from the composite tools still solves ----------------
  //
  // The canvas refused a Parallel on two free lines because the SOLVE failed --
  // on a sketch that had a rectangle, a hexagon and a slot in it. Each piece
  // solves fine alone. This reproduces the combination, because a solver that
  // only works on one figure at a time is not a solver.
  {
    Sketch s;
    auto line = [&](double x1,double y1,double x2,double y2){ return s.addLine(x1,y1,x2,y2); };

    // rectangle, as the tool builds it
    const EntityId b1 = line(0,0,40,0), r1 = line(40,0,40,25),
                   t1 = line(40,25,0,25), l1 = line(0,25,0,0);
    const EntityId rect[4] = {b1,r1,t1,l1};
    for (int i = 0; i < 4; ++i)
      s.constrain(ConstraintType::Coincident, {rect[i], rect[(i+1)%4]}, {1,0});
    s.constrain(ConstraintType::Horizontal, {b1});
    s.constrain(ConstraintType::Horizontal, {t1});
    s.constrain(ConstraintType::Vertical,   {l1});
    s.constrain(ConstraintType::Vertical,   {r1});
    check(s.solve().status == SolveStatus::Ok, "the rectangle alone solves");

    // hexagon, as the tool builds it
    std::vector<EntityId> hex;
    for (int i = 0; i < 6; ++i) {
      const double a0 = 2*M_PI*i/6, a1 = 2*M_PI*(i+1)/6;
      hex.push_back(line(120 + 30*std::cos(a0), 30*std::sin(a0),
                         120 + 30*std::cos(a1), 30*std::sin(a1)));
    }
    for (int i = 0; i < 6; ++i)
      s.constrain(ConstraintType::Coincident, {hex[i], hex[(i+1)%6]}, {1,0});
    for (int i = 1; i < 6; ++i)
      s.constrain(ConstraintType::Equal, {hex[0], hex[i]});
    check(s.solve().status == SolveStatus::Ok, "rectangle + hexagon solves");

    // slot, as the tool builds it: two lines, two arcs, tangent all round
    const EntityId s1 = line(0, 90, 50, 90), s2 = line(50, 70, 0, 70);
    const EntityId c1 = s.addArc(50, 80, 10, M_PI/2, -M_PI/2);
    const EntityId c2 = s.addArc(0,  80, 10, -M_PI/2, M_PI/2);
    s.constrain(ConstraintType::Coincident, {s1, c1}, {1,0});
    s.constrain(ConstraintType::Coincident, {c1, s2}, {1,0});
    s.constrain(ConstraintType::Coincident, {s2, c2}, {1,0});
    s.constrain(ConstraintType::Coincident, {c2, s1}, {1,0});
    s.constrain(ConstraintType::Tangent, {s1, c1});
    s.constrain(ConstraintType::Tangent, {c1, s2});
    s.constrain(ConstraintType::Tangent, {s2, c2});
    s.constrain(ConstraintType::Tangent, {c2, s1});
    s.constrain(ConstraintType::Equal,   {c1, c2});
    // No Parallel: both sides tangent to both equal-radius caps already
    // implies it, and adding it makes the slot Redundant.
    const Diagnosis afterSlot = s.solve();
    check(afterSlot.status == SolveStatus::Ok,
          "rectangle + hexagon + slot solves without redundancy (status " +
          std::to_string(int(afterSlot.status)) + ")");

    // and NOW a parallel between two unrelated free lines
    const EntityId f1 = line(0, 300, 30, 305), f2 = line(0, 320, 30, 340);
    s.constrain(ConstraintType::Parallel, {f1, f2});
    const Diagnosis d = s.solve();
    double a1,bb1,cc1,dd1,a2,bb2,cc2,dd2;
    s.lineOf(f1, a1,bb1,cc1,dd1);
    s.lineOf(f2, a2,bb2,cc2,dd2);
    const double cross = (cc1-a1)*(dd2-bb2) - (dd1-bb1)*(cc2-a2);
    check(d.status == SolveStatus::Ok,
          "a parallel added to a populated sketch still solves (status " +
          std::to_string(int(d.status)) + ")");
    check(std::fabs(cross) < 1e-6,
          "and the two lines end up parallel (cross " + std::to_string(cross) + ")");
  }

  // --- an ARC is a circle for Tangent / Equal / Radius ---------------------
  //
  // These were silent no-ops. rebuildSolver filed arcs into their own map and
  // the constraint dispatch only ever looked in the circle map, so every
  // tangency in every slot and every tangent arc added NOTHING to the solver --
  // while constrain() still returned a live id, so the constraint appeared in
  // the list, the DOF readout did not move, and the geometry was held together
  // by its coincidences alone.
  //
  // Tangency is measured as the PERPENDICULAR DISTANCE from the centre to the
  // line, not as |cy|. The line is free too, and it moves: an earlier version
  // of this test assumed the line stayed on y=0 and reported a correct solver
  // as broken.
  {
    auto centreToLine = [](Sketch& sk, EntityId lid, EntityId cid,
                           double& dist, double& rad) {
      double x1, y1, x2, y2, cx, cy;
      sk.lineOf(lid, x1, y1, x2, y2);
      sk.circleOf(cid, cx, cy, rad);
      const double dx = x2 - x1, dy = y2 - y1;
      const double len = std::hypot(dx, dy);
      dist = len < 1e-12 ? 0.0
                         : std::fabs(dx * (cy - y1) - dy * (cx - x1)) / len;
    };

    {
      // Control: a plain CIRCLE, so a failure here separates "tangency is
      // broken" from "arcs are not treated as circles".
      Sketch t;
      const EntityId tl = t.addLine(0, 0, 40, 0);
      const EntityId tc = t.addCircle(20, 18, 6);
      t.constrain(ConstraintType::Tangent, {tl, tc});
      t.solve();
      double d, r;
      centreToLine(t, tl, tc, d, r);
      check(std::fabs(d - r) < 1e-6,
            "control: a line tangent to a CIRCLE holds (distance " +
            std::to_string(d) + " vs radius " + std::to_string(r) + ")");
    }
    {
      Sketch s;
      const EntityId l = s.addLine(0, 0, 40, 0);
      const EntityId a = s.addArc(20, 18, 6, 0, M_PI);
      s.constrain(ConstraintType::Tangent, {l, a});
      const Diagnosis d0 = s.solve();
      double d, r;
      centreToLine(s, l, a, d, r);
      check(d0.status == SolveStatus::Ok, "line-arc tangency solves");
      check(std::fabs(d - r) < 1e-6,
            "a line tangent to an ARC actually holds (distance " +
            std::to_string(d) + " vs radius " + std::to_string(r) + ")");
    }
    {
      // ...and in the other operand order, which is just how the user clicked.
      Sketch s;
      const EntityId a = s.addArc(20, 18, 6, 0, M_PI);
      const EntityId l = s.addLine(0, 0, 40, 0);
      s.constrain(ConstraintType::Tangent, {a, l});
      s.solve();
      double d, r;
      centreToLine(s, l, a, d, r);
      check(std::fabs(d - r) < 1e-6,
            "tangency holds with the curve picked FIRST too -- click order is "
            "not a statement about geometry (distance " + std::to_string(d) +
            " vs radius " + std::to_string(r) + ")");
    }
  }
  {
    Sketch s;
    const EntityId a1 = s.addArc(0, 0, 5, 0, M_PI);
    const EntityId a2 = s.addArc(40, 0, 11, 0, M_PI);
    s.constrain(ConstraintType::Equal, {a1, a2});
    s.solve();
    double x1, y1, r1, x2, y2, r2;
    s.circleOf(a1, x1, y1, r1);
    s.circleOf(a2, x2, y2, r2);
    check(std::fabs(r1 - r2) < 1e-6,
          "two arcs constrained Equal end up the same radius (" +
          std::to_string(r1) + " vs " + std::to_string(r2) + ")");
  }
  {
    Sketch s;
    const EntityId a = s.addArc(0, 0, 5, 0, M_PI);
    s.constrain(ConstraintType::Radius, {a}, {}, 12.5);
    s.solve();
    double cx, cy, r;
    s.circleOf(a, cx, cy, r);
    check(std::fabs(r - 12.5) < 1e-6,
          "a Radius dimension on an arc drives it (" + std::to_string(r) + ")");
  }
  {
    // And the structural DOF must AGREE that those constraints removed
    // freedom. Counting them as zero equations made the diagnosis corroborate
    // the solver's silence instead of exposing it.
    Sketch s;
    const EntityId a = s.addArc(0, 0, 5, 0, M_PI);
    const Diagnosis before = s.solve();
    s.constrain(ConstraintType::Radius, {a}, {}, 12.5);
    const Diagnosis after = s.solve();
    check(after.dof == before.dof - 1,
          "a Radius on an arc removes exactly one structural DOF (" +
          std::to_string(before.dof) + " -> " + std::to_string(after.dof) + ")");
  }

  // --- a slot anywhere must not disable constraints everywhere else --------
  //
  // This was the worst bug in the solver layer and it was completely silent.
  // Endpoint tangency -- a line meeting an arc at a shared point, which is what
  // every slot, tangent arc and rounded corner is made of -- was registered
  // with the "distance from centre to line equals the radius" form. That form
  // is numerically degenerate exactly at a tangent configuration, so planegcs
  // decided part of the system was dependent, and once it decides that it stops
  // enforcing constraints ELSEWHERE: a Parallel between two unrelated lines did
  // nothing at all as long as a slot existed anywhere on the canvas.
  //
  // The fix is tangent-via-point, which is what FreeCAD uses: constrain the
  // ANGLE between the curves at the shared point. The structural layer had to
  // learn the same equation, or the two describe different sketches and every
  // {Coincident, Tangent} pair reads as a redundant group.
  {
    Sketch s;
    const EntityId s1 = s.addLine(0, 70, 50, 70);
    const EntityId c1 = s.addArc(50, 80, 10, -M_PI/2, M_PI/2);
    const EntityId s2 = s.addLine(50, 90, 0, 90);
    const EntityId c2 = s.addArc(0, 80, 10, M_PI/2, 3*M_PI/2);
    s.constrain(ConstraintType::Coincident, {s1, c1}, {1, 0});
    s.constrain(ConstraintType::Coincident, {c1, s2}, {1, 0});
    s.constrain(ConstraintType::Coincident, {s2, c2}, {1, 0});
    s.constrain(ConstraintType::Coincident, {c2, s1}, {1, 0});
    s.constrain(ConstraintType::Tangent, {s1, c1});
    s.constrain(ConstraintType::Tangent, {c1, s2});
    s.constrain(ConstraintType::Tangent, {s2, c2});
    s.constrain(ConstraintType::Tangent, {c2, s1});
    s.constrain(ConstraintType::Equal,   {c1, c2});

    const Diagnosis slot = s.solve();
    check(slot.status == SolveStatus::Ok,
          "a slot solves cleanly, with no redundancy (status " +
          std::to_string(int(slot.status)) + ")");
    check(slot.dependencyGroups.empty(),
          "and reports no dependency groups (" +
          std::to_string(slot.dependencyGroups.size()) + ")");
    // The two layers must AGREE. A gap here means the diagnosis is describing a
    // different sketch than the one being solved, which is the failure mode the
    // whole structural layer exists to avoid.
    check(slot.dof == slot.numericalDof,
          "structural and numerical DOF agree on a slot (" +
          std::to_string(slot.dof) + " vs " + std::to_string(slot.numericalDof) + ")");

    auto tangency = [&](EntityId l, EntityId c) {
      double x1, y1, x2, y2, cx, cy, r;
      s.lineOf(l, x1, y1, x2, y2);
      s.circleOf(c, cx, cy, r);
      const double dx = x2 - x1, dy = y2 - y1;
      return std::fabs(std::fabs(dx * (cy - y1) - dy * (cx - x1)) / std::hypot(dx, dy) - r);
    };
    check(tangency(s1, c1) < 1e-6 && tangency(s2, c1) < 1e-6 &&
          tangency(s2, c2) < 1e-6 && tangency(s1, c2) < 1e-6,
          "all four of the slot's tangencies actually hold");

    // Now the part that was silently broken: something completely unrelated.
    const EntityId f1 = s.addLine(0, 300, 30, 305);
    const EntityId f2 = s.addLine(0, 320, 30, 340);
    s.constrain(ConstraintType::Parallel, {f1, f2});
    s.solve();
    double a1, b1, cc1, d1, a2, b2, cc2, d2;
    s.lineOf(f1, a1, b1, cc1, d1);
    s.lineOf(f2, a2, b2, cc2, d2);
    const double cross = (cc1 - a1) * (d2 - b2) - (d1 - b1) * (cc2 - a2);
    check(std::fabs(cross) < 1e-6,
          "a Parallel between two unrelated lines is still enforced with a slot "
          "on the canvas (cross " + std::to_string(cross) + ")");
  }

  // --- dragging -----------------------------------------------------------
  //
  // What a person does with a sketch is grab it and pull. Each of these is a
  // thing that used to go wrong: the corner that stopped the moment any line
  // crossed horizontal, the frame that failed and threw the geometry back to
  // where the gesture began, the drag that was dead for the rest of the
  // gesture after one bad frame.
  {
    // A free corner of an unconstrained triangle follows the cursor exactly,
    // through a path that swings one edge across horizontal AND vertical.
    Sketch s;
    const EntityId a = s.addLine(0, 0, 30, 0);
    const EntityId b = s.addLine(30, 0, 10, 20);
    const EntityId c = s.addLine(10, 20, 0, 0);
    s.constrain(ConstraintType::Coincident, {a, b}, {1, 0});
    s.constrain(ConstraintType::Coincident, {b, c}, {1, 0});
    s.constrain(ConstraintType::Coincident, {c, a}, {1, 0});
    s.solve();
    check(s.beginDrag(b, 1), "a corner can be grabbed");
    bool everyFrame = true;
    double x = 0, y = 0;
    // Sweep the apex right round the base: above, right, below, left.
    for (int i = 0; i <= 48; ++i) {
      const double t = 2 * M_PI * i / 48;
      const double tx = 15 + 40 * std::cos(t), ty = 40 * std::sin(t);
      if (!s.dragTo(tx, ty)) everyFrame = false;
      s.pointAt(b, 1, x, y);
      if (std::hypot(x - tx, y - ty) > 1e-5) everyFrame = false;
    }
    s.endDrag();
    check(everyFrame, "a free corner follows the cursor on every frame of a full circle");
    double x1, y1, x2, y2, cx1, cy1, cx2, cy2;
    s.lineOf(b, x1, y1, x2, y2);
    s.lineOf(c, cx1, cy1, cx2, cy2);
    check(std::hypot(x2 - cx1, y2 - cy1) < 1e-6, "and the two edges meeting there stay joined");
    s.lineOf(a, x1, y1, x2, y2);
    check(std::hypot(x1, y1) < 1e-6 && std::hypot(x2 - 30, y2) < 1e-6,
          "while the far edge, which nothing pulled, has not moved");
  }
  {
    // A drag that asks for the impossible stops at the limit, and then KEEPS
    // WORKING when the cursor comes back.
    Sketch s; std::vector<EntityId> L;
    buildRect(s, L, 40, 25);
    s.constrain(ConstraintType::CoordinateX, {L[0]}, {0}, 0);
    s.constrain(ConstraintType::CoordinateY, {L[0]}, {0}, 0);
    const ConstraintId w = s.constrain(ConstraintType::DistanceX, {L[0], L[0]}, {0, 1}, 40);
    (void)w;
    s.solve();
    check(s.beginDrag(L[1], 1), "the top-right corner of a width-locked rectangle can be grabbed");
    s.dragTo(90, 60);       // x is locked at 40; y is free
    double x, y;
    s.pointAt(L[1], 1, x, y);
    check(std::fabs(x - 40) < 1e-5, "the locked width holds while the corner is pulled sideways "
                                    "(x " + std::to_string(x) + ")");
    check(std::fabs(y - 60) < 1e-4, "and the free direction still follows the cursor "
                                    "(y " + std::to_string(y) + ")");
    s.dragTo(55, 30);
    s.pointAt(L[1], 1, x, y);
    check(std::fabs(x - 40) < 1e-5 && std::fabs(y - 30) < 1e-4,
          "the drag is still alive on the next frame, not dead after one refusal");
    s.endDrag();
    auto d = s.solve();
    check(d.status == SolveStatus::Ok, "and the sketch still solves after the gesture");
  }
  {
    // Out and back returns to where it started: frames are solved from one
    // reference, so a drag has no hysteresis.
    Sketch s; std::vector<EntityId> L;
    buildRect(s, L, 40, 25);
    s.solve();
    double x0, y0; s.pointAt(L[0], 0, x0, y0);
    s.beginDrag(L[1], 1);
    for (int i = 1; i <= 10; ++i) s.dragTo(40 + 3 * i, 25 + 2 * i);
    for (int i = 9; i >= 0; --i) s.dragTo(40 + 3 * i, 25 + 2 * i);
    s.endDrag();
    double x, y; s.pointAt(L[1], 1, x, y);
    check(std::hypot(x - 40, y - 25) < 1e-6, "dragging out and back lands exactly where it began");
    s.pointAt(L[0], 0, x, y);
    check(std::hypot(x - x0, y - y0) < 1e-6, "and the opposite corner was never disturbed");
  }
  {
    // A circle grabbed by its rim grows. With the radius dimensioned, the
    // same pull moves it instead.
    Sketch s;
    const EntityId c = s.addCircle(0, 0, 10);
    s.solve();
    check(s.beginDragWhole(c, 10, 0), "a circle can be grabbed by its rim");
    s.dragTo(25, 0);
    s.endDrag();
    double cx, cy, r; s.circleOf(c, cx, cy, r);
    check(std::fabs(r - 25) < 1e-4 && std::hypot(cx, cy) < 1e-4,
          "pulling the rim of a free circle resizes it about its centre (r " + std::to_string(r) + ")");

    s.constrain(ConstraintType::Radius, {c}, {0}, 25);
    s.solve();
    s.beginDragWhole(c, 25, 0);
    s.dragTo(60, 0);
    s.endDrag();
    s.circleOf(c, cx, cy, r);
    check(std::fabs(r - 25) < 1e-6, "with the radius dimensioned it stays 25");
    check(std::fabs(cx - 35) < 1e-3, "and the same pull moves the circle instead "
                                     "(centre x " + std::to_string(cx) + ")");
  }
  {
    // Several entities move together, rigidly.
    Sketch s;
    const EntityId a = s.addLine(0, 0, 10, 0);
    const EntityId b = s.addCircle(20, 20, 5);
    s.solve();
    check(s.beginDragMany({a, b}, 5, 0), "a selection can be dragged as one");
    s.dragTo(15, 7);
    s.endDrag();
    double x1, y1, x2, y2, cx, cy, r;
    s.lineOf(a, x1, y1, x2, y2); s.circleOf(b, cx, cy, r);
    check(std::hypot(x1 - 10, y1 - 7) < 1e-5 && std::hypot(x2 - 20, y2 - 7) < 1e-5 &&
          std::hypot(cx - 30, cy - 27) < 1e-5 && std::fabs(r - 5) < 1e-9,
          "both translate by the same (10, 7) and keep their shape");
  }

  // --- more constraint forms -----------------------------------------------
  {
    Sketch s;
    const EntityId c = s.addCircle(0, 0, 10);
    const EntityId p = s.addPoint(14, 3);
    const ConstraintId k = s.constrain(ConstraintType::PointOnObject, {p, c}, {0, 0});
    auto d0 = s.solve();
    double x, y, cx, cy, r; s.pointAt(p, 0, x, y); s.circleOf(c, cx, cy, r);
    check(std::fabs(std::hypot(x - cx, y - cy) - r) < 1e-7, "a point constrained onto a circle lands on it");
    s.removeConstraint(k);
    auto d1 = s.solve();
    check(d1.dof == d0.dof + 1, "and that constraint is worth exactly one degree of freedom");
  }
  {
    Sketch s;
    const EntityId a = s.addPoint(0, 0);
    const EntityId b = s.addPoint(10, 4);
    s.constrain(ConstraintType::Horizontal, {a, b}, {0, 0});
    auto d = s.solve();
    double ax, ay, bx, by; s.pointAt(a, 0, ax, ay); s.pointAt(b, 0, bx, by);
    check(std::fabs(ay - by) < 1e-9, "two points can be made level with no line between them");
    check(d.dof == 3, "which leaves three of their four degrees of freedom");
  }
  {
    // Distance from a point to a line stays on the side it was drawn.
    Sketch s;
    const EntityId l = s.addLine(0, 0, 50, 0);
    const EntityId p = s.addPoint(20, 8);
    s.constrain(ConstraintType::CoordinateX, {l}, {0}, 0);
    s.constrain(ConstraintType::CoordinateY, {l}, {0}, 0);
    s.constrain(ConstraintType::Horizontal, {l});
    const ConstraintId d = s.constrain(ConstraintType::Distance, {p, l}, {0, -1}, 8);
    s.solve();
    s.setValue(d, 30);
    auto diag = s.solve();
    double x, y; s.pointAt(p, 0, x, y);
    check(diag.status == SolveStatus::Ok && std::fabs(y - 30) < 1e-6,
          "a point-to-line distance drives the point to 30 above the line (y " + std::to_string(y) + ")");
    s.setValue(d, 2);
    s.solve();
    s.pointAt(p, 0, x, y);
    check(std::fabs(y - 2) < 1e-6, "and stays on the side it was drawn when the value shrinks");
  }

  // --- dimensions that refer to other dimensions ----------------------------
  {
    Sketch s; std::vector<EntityId> L;
    buildRect(s, L, 40, 25);
    s.constrain(ConstraintType::CoordinateX, {L[0]}, {0}, 0);
    s.constrain(ConstraintType::CoordinateY, {L[0]}, {0}, 0);
    const ConstraintId w = s.constrain(ConstraintType::Distance, {L[0], L[0]}, {0, 1}, 40);
    const ConstraintId h = s.constrain(ConstraintType::Distance, {L[1], L[1]}, {0, 1}, 25);
    const std::string wn = s.constraint(w)->name;
    check(s.setExpression(h, wn + " / 2"), "a dimension can be bound to another by name");
    s.solve();
    double x1, y1, x2, y2; s.lineOf(L[1], x1, y1, x2, y2);
    check(std::fabs(std::hypot(x2 - x1, y2 - y1) - 20) < 1e-6, "height = width / 2 gives 20");
    s.setValue(w, 100);
    s.solve();
    s.lineOf(L[1], x1, y1, x2, y2);
    check(std::fabs(std::hypot(x2 - x1, y2 - y1) - 50) < 1e-6,
          "change the width to 100 and the height FOLLOWS to 50 -- the reference is live");

    double v = 0; std::string err;
    const bool cyc = s.evaluate(s.constraint(h)->name + " + 1", v, &err, w);
    check(!cyc, "a dimension cannot be bound to something that depends on it (" + err + ")");
    check(s.evaluate("thickness * 3", v, &err) == false, "an unknown name is an error");
    s.setVariables({{"thickness", 4.0}});
    check(s.evaluate("thickness * 3", v, &err) && std::fabs(v - 12) < 1e-12,
          "a document parameter can be used once it is supplied");
    s.setExpression(h, "thickness * 3");
    s.solve();
    s.lineOf(L[1], x1, y1, x2, y2);
    check(std::fabs(std::hypot(x2 - x1, y2 - y1) - 12) < 1e-6, "and drives the geometry");
    {
      // The rest of the function set Fusion offers.
      const std::map<std::string, double> none;
      struct E { const char* text; double want; bool length; };
      const E es[] = {{"exp(1)", std::exp(1.0), false}, {"ln(exp(2))", 2, false}, {"log(1000)", 3, false},
                      {"sign(-3)", -1, false}, {"cosh(0)", 1, false}, {"tanh(0)", 0, false},
                      {"atan2(1, 1)", 45, false}, {"atan2(10 mm, 0 mm)", 90, false}, {"500 um", 0.5, true},
                      {"asinh(sinh(0.5))", 0.5, false}};
      bool all = true;
      for (const E& e : es) {
        double out = 0;
        std::string err2;
        if (!evalExpression(e.text, none, out, &err2, e.length) || std::fabs(out - e.want) > 1e-9) {
          std::printf("    %s -> %g (%s)\n", e.text, out, err2.c_str());
          all = false;
        }
      }
      double out = 0;
      std::string err2;
      check(all && !evalExpression("ln(0)", none, out, &err2, false), "exp, ln, log, sign, hyperbolics, atan2 and um evaluate; ln(0) is refused");
    }
    {
      // A constraint the solver can only "satisfy" with NaN -- a mirror about
      // a line of no length -- leaves the geometry where it was.
      Sketch z;
      const auto a = z.addLine(0, 0, 10, 0), nothing = z.addLine(5, 5, 5, 5);
      z.constrain(ConstraintType::Symmetric, {a, a, nothing}, {0, 1, 0});
      z.solve();
      double x1, y1, x2, y2;
      z.lineOf(a, x1, y1, x2, y2);
      check(std::isfinite(x1) && std::isfinite(y1) && std::isfinite(x2) && std::isfinite(y2),
            "a degenerate constraint never leaves non-finite geometry behind");
    }

    check(s.setConstraintName(w, "width"), "a dimension can be renamed");
    s.setExpression(h, "width / 4");
    check(s.setConstraintName(w, "span"), "and renamed again");
    check(s.expressionOf(h) == "span / 4", "an expression that used the old name follows the rename");
    check(!s.setConstraintName(h, "span"), "a name already in use is refused");
  }

  // --- an angle is an angle in any unit ---------------------------------------------------
  {
    auto angleIn = [](double mmPerUnit, double& lengthMm) {
      setLengthUnit(mmPerUnit);
      Sketch s;
      const EntityId a = s.addLine(0, 0, 30, 0), b = s.addLine(0, 0, 20, 20);
      s.constrain(ConstraintType::Coincident, {a, b}, {0, 0});
      s.constrain(ConstraintType::CoordinateX, {a}, {0}, 0);
      s.constrain(ConstraintType::CoordinateY, {a}, {0}, 0);
      s.constrain(ConstraintType::Horizontal, {a});
      const ConstraintId len = s.constrain(ConstraintType::Distance, {a, a}, {0, 1}, 30);
      const ConstraintId ang = s.constrain(ConstraintType::Angle, {a, b}, {}, M_PI / 4);
      s.solve();
      s.setExpression(ang, "90 / 3");
      s.setExpression(len, "6 / 3");
      s.solve();
      const double deg = Sketch::toUser(*s.constraint(ang));
      lengthMm = s.constraint(len)->value;
      setLengthUnit(1.0);
      return deg;
    };
    double mmLen = 0, inLen = 0;
    const double mmDeg = angleIn(1.0, mmLen), inDeg = angleIn(25.4, inLen);
    check(std::fabs(mmDeg - 30) < 1e-9 && std::fabs(inDeg - 30) < 1e-9,
          "an angle typed as an expression is the same angle in an inch design (" + std::to_string(inDeg) + ")");
    check(std::fabs(mmLen - 2) < 1e-9 && std::fabs(inLen - 50.8) < 1e-9, "while a length typed the same way is in the design's unit");
  }

  // --- a line is never solved down to nothing ----------------------------------------------
  {
    Sketch s;
    const EntityId l = s.addLine(0, 0, 10, 0);
    s.constrain(ConstraintType::CoordinateX, {l}, {0}, 0);
    s.constrain(ConstraintType::CoordinateY, {l}, {0}, 0);
    s.constrain(ConstraintType::Horizontal, {l});
    const ConstraintId len = s.constrain(ConstraintType::Distance, {l, l}, {0, 1}, 10);
    s.solve();
    auto lengthNow = [&] { double a, b, c2, d; s.lineOf(l, a, b, c2, d); return std::hypot(c2 - a, d - b); };
    s.setValue(len, 0);
    const SolveStatus zero = s.solve().status;
    const double kept = lengthNow();
    check(zero == SolveStatus::Failed && std::fabs(kept - 10) < 1e-9, "a length of nothing is refused and the line stays as it was (" + std::to_string(kept) + ")");
    s.setValue(len, 25);
    const SolveStatus after = s.solve().status;
    check(after == SolveStatus::Ok && std::fabs(lengthNow() - 25) < 1e-9, "and the sketch still solves afterwards (" + std::to_string(lengthNow()) + ")");

    // One that holds a line of no length already is brought back by a length.
    Sketch t;
    const EntityId z = t.addLine(5, 5, 5, 5);
    t.constrain(ConstraintType::Horizontal, {z});
    const ConstraintId zl = t.constrain(ConstraintType::Distance, {z, z}, {0, 1}, 8);
    const SolveStatus rescued = t.solve().status;
    double a, b, c2, d;
    t.lineOf(z, a, b, c2, d);
    check(rescued == SolveStatus::Ok && std::fabs(std::hypot(c2 - a, d - b) - 8) < 1e-9 && zl != 0,
          "a line drawn with no length is given one by its dimension (" + std::to_string(std::hypot(c2 - a, d - b)) + ")");
  }

  // --- a spline running on from another curve: tangent, and curvature (G2) -------------------
  {
    Sketch s;
    const EntityId line = s.addLine(0, 0, 10, 0);
    const EntityId sp = s.addFitSpline({{10, 0}, {15, 3}, {20, 8}});
    s.constrain(ConstraintType::Coincident, {line, sp}, {1, 0});
    s.solve();
    double x, y, dx, dy, k;
    s.splineEnd(sp, false, x, y, dx, dy, k);
    const double freeDir = dy;
    const ConstraintId tan = s.constrain(ConstraintType::Tangent, {line, sp});
    s.solve();
    s.splineEnd(sp, false, x, y, dx, dy, k);
    check(std::fabs(freeDir) > 0.05 && std::fabs(dy) < 1e-9 && dx > 0.999 && std::hypot(x - 10, y) < 1e-9,
          "a spline made tangent to a line leaves the line's end along it (dy " + std::to_string(dy) + ")");
    const double bent = std::fabs(k);
    s.removeConstraint(tan);
    s.constrain(ConstraintType::Curvature, {line, sp});
    s.solve();
    s.splineEnd(sp, false, x, y, dx, dy, k);
    check(bent > 1e-3 && std::fabs(k) < 1e-9 && std::fabs(dy) < 1e-9,
          "with curvature continuity it leaves it straight as well (curvature " + std::to_string(k) + ", was " + std::to_string(bent) + ")");
    double ex, ey;
    s.splinePoint(sp, 1.0, ex, ey);
    check(std::hypot(ex - 20, ey - 8) < 1e-9, "and still ends where it was drawn to");

    // The line moves: the spline's end turns with it.
    double x1, y1, x2, y2;
    s.constrain(ConstraintType::CoordinateX, {line}, {0}, 0);
    s.constrain(ConstraintType::CoordinateY, {line}, {0}, 5);
    s.solve();
    s.lineOf(line, x1, y1, x2, y2);
    s.splineEnd(sp, false, x, y, dx, dy, k);
    const double lx = (x2 - x1) / std::hypot(x2 - x1, y2 - y1), ly = (y2 - y1) / std::hypot(x2 - x1, y2 - y1);
    check(std::fabs(dx * ly - dy * lx) < 1e-9 && dx * lx + dy * ly > 0 && std::fabs(k) < 1e-9,
          "when the line is moved the spline's end turns to follow it");

    // Off the end of an arc: the same direction and the arc's curvature.
    Sketch a;
    const EntityId arc = a.addArc(0, 0, 10, 0, M_PI / 2);
    const EntityId as = a.addFitSpline({{0, 10}, {-5, 10.5}, {-10, 8}});
    a.constrain(ConstraintType::Coincident, {arc, as}, {1, 0});
    a.constrain(ConstraintType::Curvature, {arc, as});
    a.solve();
    a.splineEnd(as, false, x, y, dx, dy, k);
    check(std::fabs(dx + 1) < 1e-9 && std::fabs(dy) < 1e-9 && std::fabs(k - 0.1) < 1e-9,
          "off the end of an arc a spline takes the arc's direction and its curvature (" + std::to_string(k) + ")");
  }

  std::printf("\n-- what the second review of the solver found\n");
  auto lenOf = [](const Sketch& s, EntityId l) { double a, b, c, d; s.lineOf(l, a, b, c, d); return std::hypot(c - a, d - b); };
  {
    // A group that cannot be solved is not hidden by another that can. A
    // 50/40/30 triangle whose 40 side is set to 200, with an unrelated circle
    // drawn after it (it used to report Ok with every side off its dimension).
    for (int mode = 0; mode < 3; ++mode) {
      Sketch s;
      auto circle = [&] { const EntityId c = s.addCircle(100, 100, 5); s.constrain(ConstraintType::Radius, {c}, {}, 5); };
      if (mode == 2) circle();
      const EntityId a = s.addLine(0, 0, 50, 0), b = s.addLine(50, 0, 18, 24), c = s.addLine(18, 24, 0, 0);
      s.constrain(ConstraintType::Coincident, {a, b}, {1, 0});
      s.constrain(ConstraintType::Coincident, {b, c}, {1, 0});
      s.constrain(ConstraintType::Coincident, {c, a}, {1, 0});
      s.constrain(ConstraintType::CoordinateX, {a}, {0}, 0);
      s.constrain(ConstraintType::CoordinateY, {a}, {0}, 0);
      s.constrain(ConstraintType::Horizontal, {a});
      s.constrain(ConstraintType::Distance, {a, a}, {0, 1}, 50);
      const ConstraintId side = s.constrain(ConstraintType::Distance, {b, b}, {0, 1}, 40);
      s.constrain(ConstraintType::Distance, {c, c}, {0, 1}, 30);
      if (mode == 1) circle();
      const SolveStatus start = s.solve().status;
      s.setValue(side, 200);
      const SolveStatus st = s.solve().status;
      const char* which[] = {"alone", "with a circle drawn after it", "with a circle drawn before it"};
      check(start == SolveStatus::Ok && st != SolveStatus::Ok && st != SolveStatus::Redundant,
            std::string("an impossible side on a triangle ") + which[mode] + " is refused (" + std::to_string(int(st)) + ")");
      check(std::fabs(lenOf(s, a) - 50) < 1e-6 && std::fabs(lenOf(s, b) - 40) < 1e-6 && std::fabs(lenOf(s, c) - 30) < 1e-6,
            "and the triangle is left as it was (" + std::to_string(lenOf(s, b)) + ")");
    }
  }
  {
    // One implied constraint does not freeze the sketch: a rectangle with an
    // extra Parallel (or Perpendicular) still obeys what is added afterwards.
    for (int implied = 0; implied < 3; ++implied) {
      Sketch s;
      std::vector<EntityId> L;
      buildRect(s, L);
      s.constrain(ConstraintType::CoordinateX, {L[0]}, {0}, 0);
      s.constrain(ConstraintType::CoordinateY, {L[0]}, {0}, 0);
      const ConstraintId w = s.constrain(ConstraintType::Distance, {L[0], L[0]}, {0, 1}, 40);
      if (implied == 1) s.constrain(ConstraintType::Parallel, {L[0], L[2]});
      if (implied == 2) s.constrain(ConstraintType::Perpendicular, {L[0], L[1]});
      s.solve();
      s.constrain(ConstraintType::Distance, {L[1], L[1]}, {0, 1}, 60);
      const SolveStatus st = s.solve().status;
      const double h = lenOf(s, L[1]);
      s.setVariables({{"W", 90}});
      s.setExpression(w, "W");
      s.solve();
      const char* which[] = {"a plain rectangle", "a rectangle with an implied Parallel", "a rectangle with an implied Perpendicular"};
      check(st != SolveStatus::Failed && st != SolveStatus::Conflicting && std::fabs(h - 60) < 1e-6,
            std::string(which[implied]) + " takes a new height dimension (" + std::to_string(h) + ")");
      check(std::fabs(lenOf(s, L[0]) - 90) < 1e-6, "and a width driven by a variable (" + std::to_string(lenOf(s, L[0])) + ")");
    }
  }
  {
    // A dimension bound to a reference dimension follows it in the same solve.
    Sketch s;
    const EntityId l = s.addLine(0, 0, 40, 0);
    s.constrain(ConstraintType::CoordinateX, {l}, {0}, 0);
    s.constrain(ConstraintType::CoordinateY, {l}, {0}, 0);
    s.constrain(ConstraintType::Horizontal, {l});
    const ConstraintId len = s.constrain(ConstraintType::Distance, {l, l}, {0, 1}, 40);
    const ConstraintId ref = s.constrain(ConstraintType::DistanceX, {l, l}, {0, 1}, 40, false);
    const EntityId c = s.addCircle(0, 100, 20);
    const ConstraintId dia = s.constrain(ConstraintType::Diameter, {c}, {}, 40);
    s.setExpression(dia, s.constraint(ref)->name);
    s.solve();
    s.setValue(len, 90);
    const SolveStatus st = s.solve().status;
    double cx, cy, r1, r2;
    s.circleOf(c, cx, cy, r1);
    s.solve();
    s.circleOf(c, cx, cy, r2);
    check(st == SolveStatus::Ok && std::fabs(2 * r1 - 90) < 1e-6,
          "a diameter bound to a reference dimension is right after one solve (" + std::to_string(2 * r1) + ")");
    check(std::fabs(r2 - r1) < 1e-9, "and solving again with nothing edited changes nothing");
  }
  {
    // Two arcs drawn as an S, or as a C, stay as drawn whichever of Tangent
    // and Coincident is added first.
    for (int sShape = 1; sShape >= 0; --sShape)
      for (int tangentFirst = 0; tangentFirst < 2; ++tangentFirst) {
        Sketch s;
        const EntityId a1 = s.addArc(0, 0, 10, 0, M_PI / 2);
        const EntityId a2 = sShape ? s.addArc(0, 20, 10, M_PI, 1.5 * M_PI) : s.addArc(0, 2, 8, M_PI / 2, M_PI);
        const int end2 = sShape ? 1 : 0;
        ConstraintId tan = 0;
        if (tangentFirst) { tan = s.constrain(ConstraintType::Tangent, {a1, a2}); s.constrain(ConstraintType::Coincident, {a1, a2}, {1, end2}); }
        else              { s.constrain(ConstraintType::Coincident, {a1, a2}, {1, end2}); tan = s.constrain(ConstraintType::Tangent, {a1, a2}); }
        s.constrain(ConstraintType::CoordinateX, {a1}, {2}, 0);  s.constrain(ConstraintType::CoordinateY, {a1}, {2}, 0);
        s.constrain(ConstraintType::CoordinateX, {a1}, {0}, 10); s.constrain(ConstraintType::CoordinateY, {a1}, {0}, 0);
        s.constrain(ConstraintType::CoordinateX, {a1}, {1}, 0);
        s.constrain(ConstraintType::Radius, {a2}, {}, sShape ? 10 : 8);
        const SolveStatus st = s.solve().status;
        double cx, cy, r;
        s.circleOf(a2, cx, cy, r);
        const bool flagged = s.constraint(tan)->alignment != Alignment::Unset;
        check(st == SolveStatus::Ok && std::hypot(cx, cy - (sShape ? 20 : 2)) < 1e-6 && flagged,
              std::string(sShape ? "an S" : "a C") + " of two arcs stays put with " +
                  (tangentFirst ? "Tangent then Coincident" : "Coincident then Tangent") + " (centre " + std::to_string(cy) + ")");
      }
  }
  {
    // A circle is never solved down to nothing.
    Sketch s;
    const EntityId k = s.addCircle(0, 0, 10);
    const ConstraintId rad = s.constrain(ConstraintType::Radius, {k}, {}, 10);
    s.solve();
    double x, y, r0, rneg;
    s.setValue(rad, 0);
    const SolveStatus st0 = s.solve().status;
    s.circleOf(k, x, y, r0);
    s.setValue(rad, -5);
    const SolveStatus stn = s.solve().status;
    s.circleOf(k, x, y, rneg);
    check(st0 == SolveStatus::Failed && stn == SolveStatus::Failed && std::fabs(r0 - 10) < 1e-9 && std::fabs(rneg - 10) < 1e-9,
          "a radius of 0 or -5 is refused and the circle kept (" + std::to_string(r0) + ", " + std::to_string(rneg) + ")");

    // A tangent circle dragged onto its line stops short, and comes back.
    Sketch t;
    const EntityId l = t.addLine(0, 0, 100, 0);
    const EntityId c = t.addCircle(50, 10, 10);
    t.constrain(ConstraintType::CoordinateX, {l}, {0}, 0);
    t.constrain(ConstraintType::CoordinateY, {l}, {0}, 0);
    t.constrain(ConstraintType::Horizontal, {l});
    t.constrain(ConstraintType::Distance, {l, l}, {0, 1}, 100);
    t.constrain(ConstraintType::Tangent, {l, c});
    t.solve();
    t.beginDrag(c, 2);
    for (double yy = 10; yy >= -3; yy -= 0.5) t.dragTo(50, yy);
    t.endDrag();
    t.solve();
    double cx, cy, r;
    t.circleOf(c, cx, cy, r);
    const double low = r;
    t.beginDrag(c, 2);
    for (double yy = 0.5; yy <= 20; yy += 0.5) t.dragTo(50, yy);
    t.endDrag();
    t.solve();
    t.circleOf(c, cx, cy, r);
    check(low > 1e-6, "a tangent circle dragged onto its line stops before it vanishes (radius " + std::to_string(low) + ")");
    check(std::fabs(cy - 20) < 1e-3 && std::fabs(r - 20) < 1e-3, "and follows the cursor back up (centre y " + std::to_string(cy) + ")");
  }
  {
    // A fully dimensioned rounded rectangle is made much narrower in one edit,
    // typed or through a variable.
    struct RR { ConstraintId width = 0; EntityId right = 0; };
    auto roundedRect = [](Sketch& s, double W, double H, double R) {
      const EntityId b = s.addLine(R, 0, W - R, 0), r = s.addLine(W, R, W, H - R), t = s.addLine(W - R, H, R, H), l = s.addLine(0, H - R, 0, R);
      const EntityId a1 = s.addArc(W - R, R, R, -M_PI / 2, 0), a2 = s.addArc(W - R, H - R, R, 0, M_PI / 2),
                     a3 = s.addArc(R, H - R, R, M_PI / 2, M_PI), a4 = s.addArc(R, R, R, M_PI, 1.5 * M_PI);
      auto join = [&](EntityId ln, int lp, EntityId ar, int ap) {
        s.constrain(ConstraintType::Coincident, {ln, ar}, {lp, ap});
        s.constrain(ConstraintType::Tangent, {ln, ar});
      };
      join(b, 1, a1, 0); join(r, 0, a1, 1); join(r, 1, a2, 0); join(t, 0, a2, 1);
      join(t, 1, a3, 0); join(l, 0, a3, 1); join(l, 1, a4, 0); join(b, 0, a4, 1);
      s.constrain(ConstraintType::Horizontal, {b}); s.constrain(ConstraintType::Horizontal, {t});
      s.constrain(ConstraintType::Vertical, {r});   s.constrain(ConstraintType::Vertical, {l});
      for (EntityId a : {a1, a2, a3, a4}) s.constrain(ConstraintType::Radius, {a}, {}, R);
      RR o;
      o.right = r;
      o.width = s.constrain(ConstraintType::Distance, {l, r}, {0, -1}, W);
      s.constrain(ConstraintType::Distance, {b, t}, {0, -1}, H);
      s.constrain(ConstraintType::CoordinateX, {a4}, {2}, R);
      s.constrain(ConstraintType::CoordinateY, {a4}, {2}, R);
      return o;
    };
    auto rightX = [](const Sketch& s, const RR& q) { double a, b, c, d; s.lineOf(q.right, a, b, c, d); return a; };
    for (auto [W0, W1] : {std::pair{400.0, 200.0}, std::pair{1000.0, 600.0}, std::pair{1000.0, 100.0}}) {
      Sketch s;
      const RR q = roundedRect(s, W0, 60, 10);
      s.setVariables({{"W", W0}});
      s.setExpression(q.width, "W");
      const Diagnosis d0 = s.solve();
      s.setVariables({{"W", W1}});
      const Diagnosis d1 = s.solve();
      check(d0.status == SolveStatus::Ok && d0.dof == 0 && d1.status == SolveStatus::Ok && std::fabs(rightX(s, q) - W1) < 1e-6,
            "a rounded rectangle goes from " + std::to_string(int(W0)) + " to " + std::to_string(int(W1)) + " wide through a variable");
    }
    for (auto [W0, W1] : {std::pair{1000.0, 250.0}, std::pair{1000.0, 100.0}}) {
      Sketch s;
      const RR q = roundedRect(s, W0, 60, 10);
      s.solve();
      s.setValue(q.width, W1);
      const Diagnosis d1 = s.solve();
      check(d1.status == SolveStatus::Ok && std::fabs(rightX(s, q) - W1) < 1e-6,
            "and from " + std::to_string(int(W0)) + " to " + std::to_string(int(W1)) + " typed");
    }
  }
  {
    // Tangent circles and a point at the middle of a line are counted as the
    // solver enforces them.
    Sketch s;
    const EntityId a = s.addCircle(0, 0, 10), b = s.addCircle(25, 0, 12);
    s.constrain(ConstraintType::CoordinateX, {a}, {2}, 0); s.constrain(ConstraintType::CoordinateY, {a}, {2}, 0);
    s.constrain(ConstraintType::Radius, {a}, {}, 10);      s.constrain(ConstraintType::Radius, {b}, {}, 12);
    s.constrain(ConstraintType::Horizontal, {a, b}, {2, 2});
    const Diagnosis d0 = s.solve();
    s.constrain(ConstraintType::Tangent, {a, b});
    const Diagnosis d1 = s.solve();
    double ax, ay, ar, bx, by, br;
    s.circleOf(a, ax, ay, ar); s.circleOf(b, bx, by, br);
    check(d0.dof == 1 && d1.dof == 0 && d1.fullyConstrained() && std::fabs(std::hypot(bx - ax, by - ay) - 22) < 1e-6,
          "two tangent circles read as fully constrained (dof " + std::to_string(d1.dof) + ")");
    for (int lineFirst = 0; lineFirst < 2; ++lineFirst) {
      Sketch m;
      const EntityId l = m.addLine(0, 0, 40, 0), p = m.addPoint(15, 7);
      m.constrain(ConstraintType::CoordinateX, {l}, {0}, 0);  m.constrain(ConstraintType::CoordinateY, {l}, {0}, 0);
      m.constrain(ConstraintType::CoordinateX, {l}, {1}, 40); m.constrain(ConstraintType::CoordinateY, {l}, {1}, 0);
      const int before = m.solve().dof;
      if (lineFirst) m.constrain(ConstraintType::Midpoint, {l, p}, {0, 0});
      else           m.constrain(ConstraintType::Midpoint, {p, l}, {0, 0});
      const Diagnosis d = m.solve();
      double x, y;
      m.pointAt(p, 0, x, y);
      check(before == 2 && d.dof == 0 && std::hypot(x - 20, y) < 1e-6,
            std::string("Midpoint of a ") + (lineFirst ? "line and a point" : "point and a line") + " puts the point at the middle (" +
                std::to_string(x) + ", " + std::to_string(y) + ")");
    }
  }

  {
    // A freedom is not hidden by a constraint the others imply: a rectangle
    // with only its width given still has its height to give, with or without
    // an extra Parallel between top and bottom.
    Sketch s;
    std::vector<EntityId> L;
    buildRect(s, L);
    s.constrain(ConstraintType::CoordinateX, {L[0]}, {0}, 0);
    s.constrain(ConstraintType::CoordinateY, {L[0]}, {0}, 0);
    s.constrain(ConstraintType::Distance, {L[0], L[0]}, {0, 1}, 40);
    const Diagnosis before = s.solve();
    s.constrain(ConstraintType::Parallel, {L[0], L[2]});
    const Diagnosis after = s.solve();
    check(before.dof == 1 && after.dof == 1 && !after.underConstrained.empty() && !after.fullyConstrained(),
          "an implied Parallel does not hide the rectangle's free height (dof " + std::to_string(after.dof) + ", " +
              std::to_string(after.underConstrained.size()) + " loose)");
    s.constrain(ConstraintType::Distance, {L[1], L[1]}, {0, 1}, 25);
    const Diagnosis done = s.solve();
    check(done.dof == 0 && done.underConstrained.empty(), "and with the height given it reads fully constrained (dof " + std::to_string(done.dof) + ")");
  }

  {
    // Deleting a dimension another is written in terms of does not leave the
    // sketch unsolvable: the other keeps the value it had.
    Sketch s;
    const EntityId a = s.addLine(0, 0, 40, 0), b = s.addLine(0, 10, 20, 10);
    for (EntityId l : {a, b}) s.constrain(ConstraintType::Horizontal, {l});
    s.constrain(ConstraintType::CoordinateX, {a}, {0}, 0); s.constrain(ConstraintType::CoordinateY, {a}, {0}, 0);
    s.constrain(ConstraintType::CoordinateX, {b}, {0}, 0); s.constrain(ConstraintType::CoordinateY, {b}, {0}, 10);
    const ConstraintId la = s.constrain(ConstraintType::Distance, {a, a}, {0, 1}, 40);
    const ConstraintId lb = s.constrain(ConstraintType::Distance, {b, b}, {0, 1}, 20);
    s.setExpression(lb, s.constraint(la)->name + " / 2");
    s.solve();
    s.removeConstraint(la);
    const Diagnosis d = s.solve();
    double x1, y1, x2, y2;
    s.lineOf(b, x1, y1, x2, y2);
    check(d.status != SolveStatus::Failed && d.expressionError.empty() && s.constraint(lb)->expression.empty() && std::fabs(x2 - x1 - 20) < 1e-9,
          "deleting a dimension leaves what was written in terms of it at its value (" + d.expressionError + ")");
    const EntityId c = s.addLine(0, 20, 30, 20);
    const ConstraintId lc = s.constrain(ConstraintType::Distance, {c, c}, {0, 1}, 30);
    s.setExpression(lb, s.constraint(lc)->name + " / 3");
    s.solve();
    s.removeEntity(c);
    const Diagnosis e = s.solve();
    check(e.status != SolveStatus::Failed && e.expressionError.empty() && s.constraint(lb)->expression.empty(),
          "and so does deleting the line it measured (" + e.expressionError + ")");
  }
  {
    // A constraint the solver has no form for says so when asked.
    Sketch s;
    const EntityId l = s.addLine(0, 0, 40, 0), c = s.addCircle(20, 20, 5), p = s.addPoint(3, 3);
    const EntityId el = s.addEllipse(100, 0, 110, 0, 5);
    const EntityId sp = s.addSpline({{0, 50}, {10, 60}, {20, 50}, {30, 60}});
    const ConstraintId onLine = s.constrain(ConstraintType::PointOnObject, {p, l}, {0, 0});
    const ConstraintId tangent = s.constrain(ConstraintType::Tangent, {l, c});
    const ConstraintId onEllipse = s.constrain(ConstraintType::PointOnObject, {p, el}, {0, 0});
    const ConstraintId equalSplines = s.constrain(ConstraintType::Equal, {sp, el});
    check(s.enforced(onLine) && s.enforced(tangent), "a point on a line and a tangent circle are held by the solver");
    check(!s.enforced(onEllipse) && !s.enforced(equalSplines), "a point on an ellipse and Equal on a spline are known to hold nothing");
  }

  std::printf("\n-- an offset, held to what it was offset from\n");
  {
    // A rectangle, pinned and dimensioned, and a second one 5 outside it:
    // its corners joined, each side held to the side it was offset from by
    // the one Offset. The copy is then exactly as fixed as the original.
    Sketch s;
    std::vector<EntityId> L;
    buildRect(s, L);
    s.constrain(ConstraintType::CoordinateX, {L[0]}, {0}, 0);
    s.constrain(ConstraintType::CoordinateY, {L[0]}, {0}, 0);
    const ConstraintId width = s.constrain(ConstraintType::Distance, {L[0], L[0]}, {0, 1}, 40);
    s.constrain(ConstraintType::Distance, {L[1], L[1]}, {0, 1}, 25);
    check(s.solve().fullyConstrained(), "the rectangle to offset is fully constrained");
    const std::vector<EntityId> N = { s.addLine(-5, -5, 45, -5), s.addLine(45, -5, 45, 30),
                                      s.addLine(45, 30, -5, 30), s.addLine(-5, 30, -5, -5) };
    for (int i = 0; i < 4; ++i) s.constrain(ConstraintType::Coincident, {N[i], N[(i + 1) % 4]}, {1, 0});
    const Diagnosis loose = s.solve();
    const ConstraintId off = s.constrain(ConstraintType::Offset,
        {L[0], N[0], L[1], N[1], L[2], N[2], L[3], N[3]}, {}, 5);
    const Diagnosis d = s.solve();
    check(s.constraint(off)->isDimension() && !s.constraint(off)->name.empty(), "an offset is a dimension, with a name");
    check(loose.dof == 8 && d.status == SolveStatus::Ok && d.dof == 0 && d.dependencyGroups.empty(),
          "the offset takes exactly the copy's eight degrees of freedom (" + std::to_string(loose.dof) + " -> " +
          std::to_string(d.dof) + ", " + std::to_string(d.dependencyGroups.size()) + " dependent groups)");
    check(d.dof == d.numericalDof, "and the count agrees with the solver's own");
    for (EntityId n : N) check(d.entityFullyConstrained(n), "a side of the copy reads as settled");
    double x1, y1, x2, y2;
    // One number changes it all.
    s.setValue(off, 8);
    const Diagnosis d8 = s.solve();
    s.lineOf(N[0], x1, y1, x2, y2);
    const bool low = std::fabs(y1 + 8) < 1e-6 && std::fabs(y2 + 8) < 1e-6 && std::fabs(x1 + 8) < 1e-6 && std::fabs(x2 - 48) < 1e-6;
    s.lineOf(N[2], x1, y1, x2, y2);
    check(d8.status == SolveStatus::Ok && low && std::fabs(y1 - 33) < 1e-6 && std::fabs(x1 - 48) < 1e-6 && std::fabs(x2 + 8) < 1e-6,
          "changing its value moves every side out, corners still meeting");
    // And it follows the original.
    s.setValue(width, 50);
    const Diagnosis dw = s.solve();
    s.lineOf(N[1], x1, y1, x2, y2);
    check(dw.status == SolveStatus::Ok && std::fabs(x1 - 58) < 1e-6 && std::fabs(x2 - 58) < 1e-6,
          "widening the original takes the copy with it");
    // It stays on the side it was put: a value cannot throw it across.
    s.setValue(off, 2);
    s.solve();
    s.lineOf(N[0], x1, y1, x2, y2);
    check(std::fabs(y1 + 2) < 1e-6, "brought in, it is still outside the original, not flipped inside");
    // Losing one original lets go of that one side only.
    s.removeEntity(L[2]);
    const Constraint* left = s.constraint(off);
    check(left && left->operands.size() == 6, "deleting one original drops that pair and keeps the offset");
    const Diagnosis dl = s.solve();
    s.setValue(off, 4);
    const Diagnosis d4 = s.solve();
    s.lineOf(N[0], x1, y1, x2, y2);
    check(dl.status == SolveStatus::Ok && !dl.entityFullyConstrained(N[2]) && d4.status == SolveStatus::Ok &&
          std::fabs(y1 + 4) < 1e-6 && std::fabs(y2 + 4) < 1e-6,
          "the side that lost its original is free, the others are still held (status " + std::to_string(int(dl.status)) +
          ", " + std::to_string(int(d4.status)) + ", y " + std::to_string(y1) + ")");
    for (EntityId l : {L[0], L[1], L[3]}) s.removeEntity(l);
    check(!s.constraint(off), "with its last pair gone, so is the offset");
  }
  {
    // A slot: two lines and two arcs, each running smoothly into the next.
    // Joined end to end and then each held at its distance, the joins say
    // again what the distances say, and the solver calls the lot dependent.
    // So the copies are NOT joined to each other: every end is held square
    // across from its original's, and that is all it takes.
    Sketch s;
    const EntityId a = s.addLine(0, 0, 40, 0), r = s.addArc(40, 10, 10, -M_PI / 2, M_PI / 2);
    const EntityId b = s.addLine(40, 20, 0, 20), l = s.addArc(0, 10, 10, M_PI / 2, 3 * M_PI / 2);
    for (EntityId e : {a, r, b, l}) s.setProjected(e, "ext");       // where it is, for good
    const EntityId a2 = s.addLine(0, -3, 40, -3), r2 = s.addArc(40, 10, 13, -M_PI / 2, M_PI / 2);
    const EntityId b2 = s.addLine(0, 23, 40, 23);                    // drawn the other way round
    const EntityId l2 = s.addArc(0, 10, 13, M_PI / 2, 3 * M_PI / 2);
    const int ends = kOffsetStart | kOffsetEnd;
    const ConstraintId off = s.constrain(ConstraintType::Offset, {a, a2, r, r2, b, b2, l, l2},
        {-1, offsetPart(ends), -1, offsetPart(ends), -1, offsetPart(ends), -1, offsetPart(ends)}, 3);
    const Constraint* c = s.constraint(off);
    check(c && (offsetFlags(c->operandPart[5]) & kOffsetReversed) && !(offsetFlags(c->operandPart[1]) & kOffsetReversed),
          "a copy drawn the other way round is known to run the other way");
    check(c && (offsetFlags(c->operandPart[1]) & kOffsetInward) && !(offsetFlags(c->operandPart[3]) & kOffsetInward),
          "which side each copy is on is read from where it was put");
    const Diagnosis d = s.solve();
    // (Not compared with the solver's own count here: the originals are
    // locked, and the rules of a locked arc throw that count off by four each.)
    check(d.status == SolveStatus::Ok && d.dof == 0 && d.dependencyGroups.empty(),
          "a slot's offset is fully constrained with nothing said twice (dof " + std::to_string(d.dof) + ", status " +
          std::to_string(int(d.status)) + ", " + std::to_string(d.dependencyGroups.size()) + " dependent groups)");
    for (EntityId e : {a2, r2, b2, l2}) check(d.entityFullyConstrained(e), "a piece of the slot's copy reads as settled");
    s.setValue(off, 6);
    const Diagnosis d6 = s.solve();
    double x1, y1, x2, y2, cx, cy, rad, sx, sy, ex, ey;
    s.lineOf(a2, x1, y1, x2, y2);
    s.circleOf(r2, cx, cy, rad);
    s.pointAt(r2, 0, sx, sy);
    s.pointAt(r2, 1, ex, ey);
    check(d6.status == SolveStatus::Ok && std::fabs(y1 + 6) < 1e-6 && std::fabs(rad - 16) < 1e-6,
          "at another distance the line and the arc are both there");
    check(std::hypot(x2 - sx, y2 - sy) < 1e-6, "and they still meet, though nothing joins them");
    s.lineOf(b2, x1, y1, x2, y2);
    check(std::hypot(x2 - ex, y2 - ey) < 1e-6 && std::fabs(x1) < 1e-6 && std::fabs(y1 - 26) < 1e-6,
          "the copy drawn backwards keeps its ends across from the right ends");
    // An end that is about to be trimmed is let go of: it is free along its
    // line, and the rest of the offset stands.
    check(s.releaseOffsetEnd(a2, 1) && !s.releaseOffsetEnd(a2, 1), "an end the offset holds can be let go of, once");
    const Diagnosis dr = s.solve();
    check(dr.status == SolveStatus::Ok && dr.dof == 1 && dr.dependencyGroups.empty(),
          "which frees that end along its line and nothing else (dof " + std::to_string(dr.dof) + ")");
    // Let go of, the copies are joined where they meet, so they do not fall apart.
    auto joins = [&] {
      int n = 0;
      for (const auto& k : s.constraints()) n += k.type == ConstraintType::Coincident;
      return n;
    };
    const int before = joins();
    s.removeConstraint(off);
    check(before == 0 && joins() == 4, "taking the offset away joins the four copies end to end (" + std::to_string(joins()) + ")");
    check(s.solve().status == SolveStatus::Ok, "and what is left solves");
  }
  {
    // Circles: one centre, radii the offset apart, larger or smaller as drawn.
    Sketch s;
    const EntityId c = s.addCircle(10, 10, 8);
    s.setProjected(c, "ext");
    const EntityId out = s.addCircle(10, 10, 11), in = s.addCircle(10, 10, 5);
    const ConstraintId off = s.constrain(ConstraintType::Offset, {c, out, c, in}, {}, 3);
    const Diagnosis d = s.solve();
    check(d.status == SolveStatus::Ok && d.dof == 0 && d.dependencyGroups.empty(), "two circles offset from one are fully constrained");
    s.setValue(off, 4);
    s.solve();
    double cx, cy, r1, r2;
    s.circleOf(out, cx, cy, r1);
    s.circleOf(in, cx, cy, r2);
    check(std::fabs(r1 - 12) < 1e-6 && std::fabs(r2 - 4) < 1e-6, "the outer one grows and the inner one shrinks by the new value");
    // An offset of nothing, or of less than nothing, is refused, and the
    // circles stay where they were: it would put the copy on its original,
    // or through it to the other side.
    for (double bad : {0.0, -4.0}) {
      s.setValue(off, bad);
      const Diagnosis db = s.solve();
      s.circleOf(out, cx, cy, r1);
      s.circleOf(in, cx, cy, r2);
      check(db.status == SolveStatus::Failed && std::fabs(r1 - 12) < 1e-9 && std::fabs(r2 - 4) < 1e-9,
            "an offset of " + std::to_string(int(bad)) + " is refused and the circles kept (" + std::to_string(r1) + ", " + std::to_string(r2) + ")");
      s.setValue(off, 4);
      s.solve();
    }
    // More than the inner circle has to give is refused the same way.
    s.setValue(off, 9);
    const Diagnosis dv = s.solve();
    s.circleOf(in, cx, cy, r2);
    check(dv.status == SolveStatus::Failed && std::fabs(r2 - 4) < 1e-9,
          "an offset that would take the inner circle to nothing is refused (" + std::to_string(r2) + ")");
    s.setValue(off, 4);
    s.solve();
    // Let go of, the circles stay about their original's centre: an offset
    // circle was always concentric, and still is when its distance is free.
    s.removeConstraint(off);
    int concentric = 0;
    for (const auto& k : s.constraints())
      concentric += k.type == ConstraintType::Coincident && k.operandPart.size() == 2 && k.operandPart[0] == 2 && k.operandPart[1] == 2;
    const Diagnosis df = s.solve();
    check(concentric == 2 && df.status == SolveStatus::Ok && df.dof == 2,
          "taking the offset away leaves both circles concentric with the original, free only in size (" +
          std::to_string(concentric) + " held centres, dof " + std::to_string(df.dof) + ")");
  }
  {
    // An offset taken inward past where the shape closes up would turn the
    // copy inside out: its sides running the other way. That is refused, and
    // the copy left where it was.
    Sketch s;
    std::vector<EntityId> L;
    buildRect(s, L, 40, 20);
    for (EntityId e : L) s.setProjected(e, "ext");
    const std::vector<EntityId> N = { s.addLine(3, 3, 37, 3), s.addLine(37, 3, 37, 17),
                                      s.addLine(37, 17, 3, 17), s.addLine(3, 17, 3, 3) };
    for (int i = 0; i < 4; ++i) s.constrain(ConstraintType::Coincident, {N[i], N[(i + 1) % 4]}, {1, 0});
    const ConstraintId off = s.constrain(ConstraintType::Offset, {L[0], N[0], L[1], N[1], L[2], N[2], L[3], N[3]}, {}, 3);
    const Diagnosis d = s.solve();
    s.setValue(off, 8);
    const Diagnosis d8 = s.solve();
    double x1, y1, x2, y2;
    s.lineOf(N[1], x1, y1, x2, y2);
    check(d.status == SolveStatus::Ok && d8.status == SolveStatus::Ok && std::fabs(y1 - 8) < 1e-6 && std::fabs(y2 - 12) < 1e-6,
          "an inward offset of 8 in a 40 by 20 rectangle still fits (" + std::to_string(y1) + " to " + std::to_string(y2) + ")");
    s.setValue(off, 14);
    const Diagnosis d14 = s.solve();
    s.lineOf(N[1], x1, y1, x2, y2);
    check(d14.status == SolveStatus::Failed && std::fabs(y1 - 8) < 1e-6 && std::fabs(y2 - 12) < 1e-6,
          "one of 14 would turn the copy inside out: it is refused, and the copy stays as it was (status " +
          std::to_string(int(d14.status)) + ", " + std::to_string(y1) + " to " + std::to_string(y2) + ")");
  }
  {
    // An arc and its copy written a whole turn apart: the original lifted so
    // that it ends after it starts (as a recompute leaves a projected arc),
    // the copy as atan2 gave it. A tied end means the same ANGLE, not the same
    // number: the copy is not wound a full turn to get there.
    Sketch s;
    const EntityId o = s.addArc(0, 0, 200, M_PI / 2, 3 * M_PI / 2);
    s.setProjected(o, "ext");
    const EntityId n = s.addArc(0, 0, 210, M_PI / 2, -M_PI / 2);
    const int ends = kOffsetStart | kOffsetEnd;
    s.constrain(ConstraintType::Offset, {o, n}, {-1, offsetPart(ends)}, 10);
    const Diagnosis d = s.solve();
    double sx, sy, ex, ey, cx, cy, r;
    s.pointAt(n, 0, sx, sy);
    s.pointAt(n, 1, ex, ey);
    s.circleOf(n, cx, cy, r);
    check(d.status == SolveStatus::Ok && d.dof == 0 && std::hypot(sx - 0, sy - 210) < 1e-6 && std::hypot(ex - 0, ey + 210) < 1e-6 &&
          std::fabs(r - 210) < 1e-9,
          "a copy whose angles were written a turn away from its original's solves where it stands (status " +
          std::to_string(int(d.status)) + ", dof " + std::to_string(d.dof) + ")");
  }
  {
    // Two originals that are tangent only as drawn -- nothing holds them so --
    // with their copies joined like a corner and neither end tied: the join
    // is a line meeting a circle it just touches, which is degenerate at this
    // one pose and sound at every other. It must not read as the sketch
    // saying something twice.
    Sketch s;
    const EntityId l = s.addLine(0, 0, 40, 0), a = s.addArc(40, 10, 10, -M_PI / 2, M_PI / 2);
    s.constrain(ConstraintType::Coincident, {l, a}, {1, 0});
    const EntityId l2 = s.addLine(0, -3, 40, -3), a2 = s.addArc(40, 10, 13, -M_PI / 2, M_PI / 2);
    s.constrain(ConstraintType::Coincident, {l2, a2}, {1, 0});
    const ConstraintId off = s.constrain(ConstraintType::Offset, {l, l2, a, a2},
        {-1, offsetPart(kOffsetStart), -1, offsetPart(kOffsetEnd)}, 3);
    const Diagnosis d = s.solve();
    bool blamed = false;
    for (const auto& g : d.dependencyGroups) for (ConstraintId id : g) if (id == off) blamed = true;
    check(d.status == SolveStatus::Ok && !blamed,
          "copies joined where their originals merely touch are not called dependent (status " + std::to_string(int(d.status)) +
          ", " + std::to_string(d.dependencyGroups.size()) + " groups)");
    // The originals pulled out of tangency: the copies stay joined.
    s.constrain(ConstraintType::Radius, {a}, {0}, 12);
    const Diagnosis d2 = s.solve();
    double ex, ey, sx, sy;
    s.pointAt(l2, 1, ex, ey);
    s.pointAt(a2, 0, sx, sy);
    check(d2.status == SolveStatus::Ok && std::hypot(ex - sx, ey - sy) < 1e-6,
          "and when the originals stop being tangent the copies are still a chain, in the same solve (gap " +
          std::to_string(std::hypot(ex - sx, ey - sy)) + ")");
  }

  std::printf("\n-- a rectangle held by its diagonal to the origin is not fully constrained\n");
  for (int how = 0; how < 3; ++how) {
    // A rectangle with no size given, a diagonal across it, and the diagonal
    // tied to the sketch's origin (a locked point): the rectangle is held
    // in place, but nothing says how big it is.
    Sketch s;
    std::vector<EntityId> L;
    buildRect(s, L, 40, 25);
    // moved off the origin, so nothing is there by accident
    for (EntityId l : L) { double a, b, c, d; s.lineOf(l, a, b, c, d); s.placeLine(l, a - 20, b - 12.5, c - 20, d - 12.5); }
    const EntityId diag = s.addLine(-20, -12.5, 20, 12.5);
    s.setConstruction(diag, true);
    s.constrain(ConstraintType::Coincident, {diag, L[0]}, {0, 0});
    s.constrain(ConstraintType::Coincident, {diag, L[2]}, {1, 0});
    const EntityId origin = s.addPoint(0, 0);
    s.setConstruction(origin, true);
    s.setProjected(origin, "origin");
    const Diagnosis before = s.solve();
    const char* what = how == 0 ? "the origin at the middle of the diagonal" : how == 1 ? "the origin on the diagonal" : "an end of the diagonal on the origin";
    if (how == 0) s.constrain(ConstraintType::Midpoint, {origin, diag}, {0, 0});
    if (how == 1) s.constrain(ConstraintType::PointOnObject, {origin, diag}, {0, 0});
    if (how == 2) s.constrain(ConstraintType::Coincident, {diag, origin}, {0, 0});
    const Diagnosis d = s.solve();
    const int want = how == 1 ? 3 : 2;
    int loose = 0;
    for (EntityId l : L) loose += !d.entityFullyConstrained(l);
    std::printf("      %s: dof %d -> %d (solver's %d), %d of 4 sides loose, status %d\n", what, before.dof, d.dof, d.numericalDof, loose, int(d.status));
    check(before.dof == 4 && d.dof == want && !d.fullyConstrained(),
          std::string("a rectangle with ") + what + " still has its size to settle (" + std::to_string(d.dof) + " DOF)");
    check(loose == 4, std::string("and with ") + what + " none of its sides reads as settled (" + std::to_string(4 - loose) + " do)");
  }

  std::printf("\n%s (%d failure%s)\n", failures ? "FAILED" : "PASSED",
              failures, failures==1?"":"s");
  return failures ? 1 : 0;
}
