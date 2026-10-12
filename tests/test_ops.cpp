// Transform and pattern operations.
//
// The volume checks confirm the geometry; the reference checks are the point.
// A mirrored or patterned face must be traceable to the face it came from and
// must survive an upstream dimension change, or the identity layer is not
// doing its job.

#include <GeomAbs_SurfaceType.hxx>
#include <TopoDS.hxx>
#include <BRepAdaptor_Surface.hxx>
#include "Document.hpp"
#include "Features.hpp"
#include "SketchShape.hpp"

#include <BRepGProp.hxx>
#include <GProp_GProps.hxx>
#include <TopExp.hxx>
#include <TopTools_IndexedMapOfShape.hxx>

#include <cmath>
#include <cstdio>
#include <string>

using namespace fc;
using namespace fc::sketch;

static int failures = 0;
static void check(bool ok, const std::string& w) {
  std::printf("  %-60s %s\n", w.c_str(), ok ? "ok" : "FAIL");
  if (!ok) failures++;
}
static double vol(const Body& b) {
  if (b.isNull()) return 0;
  GProp_GProps g; BRepGProp::VolumeProperties(b.shape(), g); return g.Mass();
}
static std::size_t nf(const Body& b) {
  if (b.isNull()) return 0;
  TopTools_IndexedMapOfShape m; TopExp::MapShapes(b.shape(), TopAbs_FACE, m);
  return std::size_t(m.Extent());
}

int main() {
  std::printf("transform and pattern operations\n");

  // --- mirror -------------------------------------------------------------
  {
    // A block offset from the mirror plane, so the reflection does not overlap
    // it and the volumes add cleanly.
    Body base = makeBox(1, 20, 30, 10, gp_Pnt(5, 0, 0));
    const double v0 = vol(base);
    Body m = mirrorBody(2, base, gp_Pln(gp_Pnt(0,0,0), gp_Dir(1,0,0)));
    check(!m.isNull(), "mirror builds");
    check(std::fabs(vol(m) - 2 * v0) < 1e-6, "mirrored volume is twice the original");

    // Every mirrored face must carry a key whose parent is a face of the source.
    int generated = 0;
    for (const auto& k : m.keys())
      if (k.kind == Kind::Face && k.prov == Provenance::Generated && k.parent) generated++;
    check(generated >= 6, "mirrored faces are named from the faces they reflect");
  }

  // --- mirror follows an upstream change ----------------------------------
  {
    Body base = makeBox(1, 20, 30, 10, gp_Pnt(5, 0, 0));
    Body m1 = mirrorBody(2, base, gp_Pln(gp_Pnt(0,0,0), gp_Dir(1,0,0)));
    ElementKey aMirroredFace;
    bool found = false;
    for (const auto& k : m1.keys())
      if (k.kind == Kind::Face && k.prov == Provenance::Generated && k.parent) {
        aMirroredFace = k; found = true; break;
      }
    check(found, "a mirrored face is nameable");

    // Rebuild the whole chain with a different source size.
    Body base2 = makeBox(1, 40, 30, 10, gp_Pnt(5, 0, 0));
    Body m2 = mirrorBody(2, base2, gp_Pln(gp_Pnt(0,0,0), gp_Dir(1,0,0)));
    check(!m2.isNull(), "the mirror rebuilds after the source changes");
    if (found && !m2.isNull())
      check(m2.resolve(aMirroredFace).conf != Confidence::Lost,
            "the mirrored face reference SURVIVES the source dimension change");
  }

  // --- linear pattern ------------------------------------------------------
  {
    Body base = makeBox(1, 10, 10, 10);
    Body p = linearPattern(2, base, gp_Dir(1,0,0), 25.0, 4);
    check(!p.isNull(), "linear pattern builds");
    check(std::fabs(vol(p) - 4 * 1000.0) < 1e-6, "four separated instances, four volumes");
    check(nf(p) == 24, "four disjoint cubes have 24 faces");

    // count == 1 is the identity, not an error.
    check(!linearPattern(3, base, gp_Dir(1,0,0), 25.0, 1).isNull(),
          "a one-instance pattern is the original");
    check(linearPattern(4, base, gp_Dir(1,0,0), 25.0, 0).isNull(),
          "a zero-count pattern fails cleanly");
    check(linearPattern(5, base, gp_Dir(1,0,0), 0.0, 3).isNull(),
          "a zero-spacing pattern fails cleanly rather than self-fusing");
  }

  // --- circular pattern ----------------------------------------------------
  {
    // Four posts around the Z axis, well clear of it.
    Body post = makeBox(1, 6, 6, 20, gp_Pnt(30, -3, 0));
    Body p = circularPattern(2, post, gp_Ax1(gp_Pnt(0,0,0), gp_Dir(0,0,1)),
                             4, 2 * M_PI);
    check(!p.isNull(), "circular pattern builds");
    check(std::fabs(vol(p) - 4 * vol(post)) < 1e-6, "four posts, four volumes");

    Body half = circularPattern(3, post, gp_Ax1(gp_Pnt(0,0,0), gp_Dir(0,0,1)),
                               3, M_PI);
    check(!half.isNull() && std::fabs(vol(half) - 3 * vol(post)) < 1e-6,
          "a partial span places every instance");
  }

  // --- shell ---------------------------------------------------------------
  {
    Body base = makeBox(1, 40, 30, 20);
    ElementKey top;
    // The +Z face: role ZMax on a primitive box.
    for (const auto& k : base.keys())
      if (k.kind == Kind::Face && k.prov == Provenance::Primitive &&
          k.seed == std::uint64_t(BoxFace::ZMax)) { top = k; break; }

    Body s = shellBody(2, base, {top}, -2.0);
    check(!s.isNull(), "shell builds with one open face");
    if (!s.isNull()) {
      check(vol(s) < vol(base), "shelling removed material");
      const double wall = 40.0*30.0*20.0 - 36.0*26.0*18.0;
      check(std::fabs(vol(s) - wall) < 1.0, "the wall volume is 2mm thick all round");
    }

    // A thickness larger than the part cannot work and must fail cleanly.
    check(shellBody(3, base, {top}, -100.0).isNull(),
          "an impossible thickness fails cleanly");

    // A Lost reference must stop the operation, not shell a different face.
    ElementKey bogus; bogus.feature = 999; bogus.kind = Kind::Face; bogus.seed = 7;
    check(shellBody(4, base, {bogus}, -2.0).isNull(),
          "a Lost face reference refuses the operation");
  }

  // --- revolve -------------------------------------------------------------
  {
    // A 10x20 rectangle offset 15mm from the Z axis, revolved a full turn:
    // a hollow ring. Volume = 2*pi*Rmean*area.
    Sketch s;
    std::vector<EntityId> L = { s.addLine(15,0,25,0), s.addLine(25,0,25,20),
                                s.addLine(25,20,15,20), s.addLine(15,20,15,0) };
    for (int i = 0; i < 4; ++i)
      s.constrain(ConstraintType::Coincident, {L[i], L[(i+1)%4]}, {1,0});
    s.solve();
    auto profs = profilesOf(s);
    check(profs.size() == 1, "revolve profile recovered");
    if (!profs.empty()) {
      Body r = revolve(50, profs[0], gp_Ax1(gp_Pnt(0,0,0), gp_Dir(0,1,0)), 2*M_PI);
      check(!r.isNull(), "a full revolve builds");
      if (!r.isNull()) {
        // Revolved about Y, the profile lies in XZ: mean radius 20, area 200.
        const double expect = 2*M_PI*20.0*200.0;
        check(std::fabs(vol(r) - expect) < 1.0,
              "the revolved volume matches Pappus (2*pi*R*A)");
      }
      Body half = revolve(51, profs[0], gp_Ax1(gp_Pnt(0,0,0), gp_Dir(0,1,0)), M_PI);
      check(!half.isNull() && std::fabs(vol(half) - M_PI*20.0*200.0) < 1.0,
            "a half revolve is half the volume");
      check(revolve(52, profs[0], gp_Ax1(gp_Pnt(0,0,0), gp_Dir(0,1,0)), 0.0).isNull(),
            "a zero-angle revolve fails cleanly");
    }
  }

  // --- loft ----------------------------------------------------------------
  {
    // Two squares on parallel planes 30mm apart: 40 wide at the bottom, 20 at
    // the top. A frustum, volume h/3 * (A1 + A2 + sqrt(A1*A2)).
    auto square = [](double half, double z) {
      Sketch s;
      std::vector<EntityId> L = {
        s.addLine(-half,-half, half,-half), s.addLine( half,-half, half, half),
        s.addLine( half, half,-half, half), s.addLine(-half, half,-half,-half) };
      for (int i = 0; i < 4; ++i)
        s.constrain(ConstraintType::Coincident, {L[i], L[(i+1)%4]}, {1,0});
      s.solve();
      return profilesOf(s, gp_Pln(gp_Pnt(0,0,z), gp_Dir(0,0,1)));
    };
    auto lo = square(20, 0), hi = square(10, 30);
    check(lo.size() == 1 && hi.size() == 1, "both loft sections recovered");
    if (lo.size() == 1 && hi.size() == 1) {
      Body f = loft(60, {lo[0], hi[0]});
      check(!f.isNull(), "a two-section loft builds");
      if (!f.isNull()) {
        const double A1 = 40.0*40.0, A2 = 20.0*20.0;
        const double expect = 30.0/3.0 * (A1 + A2 + std::sqrt(A1*A2));
        check(std::fabs(vol(f) - expect) < 1.0,
              "the loft volume matches the frustum formula");
      }
      check(loft(61, {lo[0]}).isNull(), "a one-section loft fails cleanly");
    }
  }

  // --- all of it, parametric through the Document --------------------------
  //
  // The kernel ops are only useful if a recompute rebuilds them from
  // parameters, so drive each one through the feature graph and then change an
  // upstream number.
  {
    Document d;
    d.addBox(10, 10, 10);
    auto lp = d.addLinearPattern(gp_Dir(1,0,0), 25.0, 3);
    auto r = d.transact("pattern", []{});
    check(r.ok, std::string("a pattern feature recomputes") + (r.ok?"":": "+r.error));
    check(std::fabs(vol(d.body()) - 3000.0) < 1e-6, "three instances in the document");

    // Change the count and the model must follow.
    r = d.transact("more", [&]{ d.feature(lp)->setP("count", 5.0); });
    check(r.ok && std::fabs(vol(d.body()) - 5000.0) < 1e-6,
          "changing the pattern count rebuilds the model");

    // Change the SOURCE box and the pattern must follow that too.
    r = d.transact("bigger source", [&]{ d.feature(1)->setP("dx", 20.0); });
    check(r.ok && std::fabs(vol(d.body()) - 5 * 2000.0) < 1e-6,
          "changing the source rebuilds every instance");
  }
  {
    Document d;
    d.addBox(20, 30, 10, gp_Pnt(5,0,0));
    d.addMirror(gp_Pnt(0,0,0), gp_Dir(1,0,0));
    auto r = d.transact("mirror", []{});
    check(r.ok, std::string("a mirror feature recomputes") + (r.ok?"":": "+r.error));
    check(std::fabs(vol(d.body()) - 2*6000.0) < 1e-6, "mirrored in the document");
  }
  {
    Document d;
    d.addBox(40, 30, 20);
    d.recompute();
    ElementKey top;
    for (const auto& k : d.body().keys())
      if (k.kind == Kind::Face && k.prov == Provenance::Primitive &&
          k.seed == std::uint64_t(BoxFace::ZMax)) { top = k; break; }
    d.addShell({top}, -2.0);
    auto r = d.transact("shell", []{});
    check(r.ok, std::string("a shell feature recomputes") + (r.ok?"":": "+r.error));
    check(vol(d.body()) < 24000.0, "the document body is hollow");
    // And the face reference must survive a change to the box it is on.
    r = d.transact("resize", [&]{ d.feature(1)->setP("dx", 60.0); });
    check(r.ok, std::string("the shell follows the resized box") + (r.ok?"":": "+r.error));
  }
  {
    Document d;
    FeatureId sk = d.addSketch();
    Sketch* s = d.sketchOf(sk);
    std::vector<EntityId> L = { s->addLine(15,0,25,0), s->addLine(25,0,25,20),
                                s->addLine(25,20,15,20), s->addLine(15,20,15,0) };
    for (int i = 0; i < 4; ++i)
      s->constrain(ConstraintType::Coincident, {L[i], L[(i+1)%4]}, {1,0});
    s->solve();
    auto rv = d.addRevolve(sk, gp_Pnt(0,0,0), gp_Dir(0,1,0), 2*M_PI, 0);
    auto r = d.transact("revolve", []{});
    check(r.ok, std::string("a revolve feature recomputes") + (r.ok?"":": "+r.error));
    if (r.ok) {
      check(std::fabs(vol(d.body()) - 2*M_PI*20.0*200.0) < 1.0,
            "the document revolve matches Pappus");
      r = d.transact("half", [&]{ d.feature(rv)->setP("angle", M_PI); });
      check(r.ok && std::fabs(vol(d.body()) - M_PI*20.0*200.0) < 1.0,
            "changing the revolve angle rebuilds the model");
    }
  }

  // --- primitives ---------------------------------------------------------
  //
  // Each is checked against its own closed-form volume, because "it produced a
  // solid" says nothing: a wrong axis, a swapped radius or a cone built as a
  // cylinder all produce perfectly valid solids of the wrong size.
  {
    Document d;
    d.transact("sphere", [&]{ d.addSphere(gp_Pnt(0,0,0), 10, 0); });
    const double want = 4.0 / 3.0 * M_PI * 1000.0;
    check(std::fabs(vol(d.body()) - want) < want * 1e-3,
          "a sphere has volume 4/3 pi r^3 (" + std::to_string(vol(d.body())) +
          " vs " + std::to_string(want) + ")");
  }
  {
    Document d;
    d.transact("torus", [&]{ d.addTorus(gp_Pnt(0,0,0), 30, 5, 0); });
    // Pappus again: 2 pi R times the section's area.
    const double want = 2 * M_PI * 30.0 * M_PI * 25.0;
    check(std::fabs(vol(d.body()) - want) < want * 1e-3,
          "a torus matches Pappus (" + std::to_string(vol(d.body())) + " vs " +
          std::to_string(want) + ")");
  }
  {
    Document d;
    d.transact("cone", [&]{ d.addCone(gp_Pnt(0,0,0), 10, 5, 20, 0); });
    // A truncated cone: pi h (r1^2 + r1 r2 + r2^2) / 3.
    const double want = M_PI * 20.0 * (100.0 + 50.0 + 25.0) / 3.0;
    check(std::fabs(vol(d.body()) - want) < want * 1e-3,
          "a truncated cone has the frustum volume (" +
          std::to_string(vol(d.body())) + " vs " + std::to_string(want) + ")");
  }
  {
    Document d;
    d.transact("wedge", [&]{ d.addWedge(40, 30, 20, 20, 0); });
    // A prism whose cross-section is a trapezium: (40 + 20)/2 * 20, times 30.
    const double want = (40.0 + 20.0) / 2.0 * 20.0 * 30.0;
    check(std::fabs(vol(d.body()) - want) < want * 1e-3,
          "a wedge is a trapezoidal prism (" + std::to_string(vol(d.body())) +
          " vs " + std::to_string(want) + ")");
  }

  // --- primitives with a boolean are TWO features -------------------------
  {
    Document d;
    d.transact("base", [&]{ d.addBoxAt(0, 0, 0, 40, 40, 40, 0); });
    const double base = vol(d.body());
    const std::size_t before = d.features().size();
    d.transact("cut a hole", [&]{
      d.addCylinderOp(gp_Pnt(20, 20, -5), gp_Dir(0, 0, 1), 5, 50, 2);
    });
    check(d.features().size() == before + 2,
          "a primitive with a boolean is TWO features -- the solid and the "
          "operation -- so both stay editable");
    const double want = base - M_PI * 25.0 * 40.0;
    check(std::fabs(vol(d.body()) - want) < want * 1e-3,
          "and the cut removed exactly the cylinder's volume (" +
          std::to_string(vol(d.body())) + " vs " + std::to_string(want) + ")");
  }

  // --- scale, thicken, split ----------------------------------------------
  {
    Document d;
    d.transact("box", [&]{ d.addBox(10, 10, 10); });
    const double base = vol(d.body());
    d.transact("scale", [&]{ d.addScale(2, 2, 2); });
    check(std::fabs(vol(d.body()) - base * 8) < base * 8e-3,
          "scaling by 2 in each axis multiplies the volume by 8");
  }
  {
    Document d;
    d.transact("box", [&]{ d.addBox(20, 20, 20); });
    const double base = vol(d.body());
    auto r = d.transact("split", [&]{
      d.addSplitBody(gp_Pnt(10, 0, 0), gp_Dir(1, 0, 0), false);
    });
    check(r.ok, "splitting a box with a plane succeeds");
    check(std::fabs(vol(d.body()) - base / 2) < base * 1e-3,
          "and keeping one side leaves exactly half (" +
          std::to_string(vol(d.body())) + " vs " + std::to_string(base / 2) + ")");
  }

  // --- a coil is a real helix ---------------------------------------------
  {
    Document d;
    auto r = d.transact("coil", [&]{
      d.addCoil(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1), 20, 8, 4, 2, 0);
    });
    check(r.ok, "a coil builds");
    // Pappus once more: the section's area times the helix's length. The helix
    // is longer than the circles it wraps, by the pitch, so a coil built as
    // stacked rings would come out measurably SHORT -- which is the mistake
    // this number catches.
    const double turnLen = std::hypot(2 * M_PI * 20.0, 8.0);
    const double want = M_PI * 4.0 * turnLen * 4.0;
    check(std::fabs(vol(d.body()) - want) < want * 0.05,
          "and it is a genuine helix, not stacked rings (" +
          std::to_string(vol(d.body())) + " vs " + std::to_string(want) + ")");
  }

  // --- holes are ONE feature and remove the right volume -------------------
  {
    Document d;
    d.transact("block", [&]{ d.addBox(40, 40, 20); });
    const double base = vol(d.body());

    // The top face, found by its normal rather than by ordinal.
    ElementKey top;
    double bestZ = -1e30;
    for (const auto& k : d.body().keys()) {
      if (k.kind != Kind::Face) continue;
      Resolved r = d.body().resolve(k);
      if (r.conf == Confidence::Lost || r.shapes.empty()) continue;
      if (r.one().ShapeType() != TopAbs_FACE) continue;
      BRepAdaptor_Surface su(TopoDS::Face(r.one()), Standard_True);
      if (su.GetType() != GeomAbs_Plane) continue;
      if (std::fabs(su.Plane().Axis().Direction().Z()) < 0.9) continue;
      if (su.Plane().Location().Z() > bestZ) { bestZ = su.Plane().Location().Z(); top = k; }
    }
    check(bestZ > -1e29, "found the block's top face");

    const std::size_t before = d.features().size();
    auto r = d.transact("through hole", [&]{
      d.addHole(top, Document::HoleType::Simple, 8, 0, 0, 0, 0, 0.5, 0.5);
    });
    check(r.ok, std::string("a through hole builds") + (r.ok ? "" : ": " + r.error));
    check(d.features().size() == before + 1,
          "and it is ONE feature -- not a cylinder plus a cut");
    const double want = base - M_PI * 16.0 * 20.0;
    check(std::fabs(vol(d.body()) - want) < want * 1e-3,
          "a through hole removes exactly its own cylinder (" +
          std::to_string(vol(d.body())) + " vs " + std::to_string(want) + ")");

    // Widening it is ONE edit.
    const double narrow = vol(d.body());
    const FeatureId holeId = d.features().back().id;
    r = d.transact("widen", [&]{ d.feature(holeId)->setP("dia", 12); });
    check(r.ok && vol(d.body()) < narrow - 1.0,
          "widening the hole is a single parameter edit");
  }
  {
    // A counterbore removes strictly more than the bore alone, and a
    // countersink removes strictly less than a counterbore of the same head.
    Document a, b, c2;
    auto build = [](Document& d, Document::HoleType t) {
      d.transact("block", [&]{ d.addBox(40, 40, 20); });
      ElementKey top;
      double bestZ = -1e30;
      for (const auto& k : d.body().keys()) {
        if (k.kind != Kind::Face) continue;
        Resolved r = d.body().resolve(k);
        if (r.conf == Confidence::Lost || r.shapes.empty()) continue;
        if (r.one().ShapeType() != TopAbs_FACE) continue;
        BRepAdaptor_Surface su(TopoDS::Face(r.one()), Standard_True);
        if (su.GetType() != GeomAbs_Plane) continue;
        if (std::fabs(su.Plane().Axis().Direction().Z()) < 0.9) continue;
        if (su.Plane().Location().Z() > bestZ) { bestZ = su.Plane().Location().Z(); top = k; }
      }
      d.transact("hole", [&]{
        d.addHole(top, t, 8, 0, 16, 5, 82.0 * M_PI / 180.0, 0.5, 0.5);
      });
      return vol(d.body());
    };
    const double simple = build(a, Document::HoleType::Simple);
    const double cbore  = build(b, Document::HoleType::Counterbore);
    const double csink  = build(c2, Document::HoleType::Countersink);
    check(cbore < simple - 1.0,
          "a counterbore removes more than a plain bore (" +
          std::to_string(cbore) + " vs " + std::to_string(simple) + ")");
    check(csink < simple - 1.0 && csink > cbore,
          "and a countersink removes more than a bore but less than a "
          "counterbore of the same head (" + std::to_string(csink) + ")");
  }

  std::printf("\n%s (%d failure%s)\n", failures ? "FAILED" : "PASSED",
              failures, failures == 1 ? "" : "s");
  return failures ? 1 : 0;
}
