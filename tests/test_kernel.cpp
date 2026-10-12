// Kernel conformance tests. These encode what the gate experiments proved,
// so a regression breaks the build rather than being rediscovered later.

#include "Document.hpp"
#include <BRepAdaptor_Surface.hxx>
#include <BRepGProp.hxx>
#include <BRepTools.hxx>
#include <BRep_Tool.hxx>
#include <GProp_GProps.hxx>
#include <GeomLProp_SLProps.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>

#include <cmath>
#include <cstdio>
#include <string>

using namespace fc;

static int failures = 0;
static void check(bool ok, const std::string& what) {
  std::printf("  %-58s %s\n", what.c_str(), ok ? "ok" : "FAIL");
  if (!ok) failures++;
}

static gp_Dir nrm(const TopoDS_Face& f) {
  Standard_Real u1,u2,v1,v2; BRepTools::UVBounds(f,u1,u2,v1,v2);
  GeomLProp_SLProps p(BRep_Tool::Surface(f),0.5*(u1+u2),0.5*(v1+v2),1,1e-7);
  gp_Dir n(0,0,1); if (p.IsNormalDefined()) n = p.Normal();
  if (f.Orientation()==TopAbs_REVERSED) n.Reverse();
  return n;
}
static gp_Pnt ctr(const TopoDS_Face& f){ GProp_GProps g; BRepGProp::SurfaceProperties(f,g); return g.CentreOfMass(); }

static TopoDS_Face topFace(const TopoDS_Shape& s) {
  TopoDS_Face best; double bz = -1e300;
  for (TopExp_Explorer e(s,TopAbs_FACE); e.More(); e.Next()) {
    TopoDS_Face f = TopoDS::Face(e.Current());
    try {
      if (BRepAdaptor_Surface(f).GetType()!=GeomAbs_Plane) continue;
      if (nrm(f).Z() < 0.99) continue;
      double z = ctr(f).Z();
      if (z > bz) { bz = z; best = f; }
    } catch (...) {}
  }
  return best;
}
static std::size_t nfaces(const TopoDS_Shape& s) {
  TopTools_IndexedMapOfShape m; TopExp::MapShapes(s,TopAbs_FACE,m); return m.Extent();
}

int main() {
  std::printf("kernel conformance\n");

  // --- identity survives a parametric rebuild (E4) ------------------------
  {
    Document d;
    d.addBox(40,30,20);
    d.recompute();
    ElementKey top;
    bool named = d.body().keyOf(topFace(d.body().shape()), top);
    check(named, "top face has a generative name");

    auto r = d.transact("resize", [&]{ d.feature(1)->setP("dx", 60); });
    check(r.ok, "resize recomputes");
    Resolved rr = d.body().resolve(top);
    check(rr.conf == Confidence::Exact, "face reference survives a dimension change");
    check(!rr.one().IsNull() && ctr(TopoDS::Face(rr.one())).Z() > 19.9,
          "resolved face is still the top face");
  }

  // --- booleans are always unified (E1's L-bracket finding) ---------------
  {
    Document d;
    d.addBox(40,30,6);
    FeatureId tool = d.addCylinder(20,15,0,5,40);
    d.addCut(tool);
    auto r = d.transact("cut", []{});
    check(r.ok, "cut recomputes");
    // A box with a through hole has 6 + 1 = 7 faces when properly unified.
    check(nfaces(d.body().shape()) == 7,
          "cut result is unified (7 faces, no coplanar splits)");
  }

  // --- push-pull moves a face without changing face count (E1) ------------
  {
    Document d;
    d.addBox(40,30,20);
    d.recompute();
    const std::size_t before = nfaces(d.body().shape());
    ElementKey top; d.body().keyOf(topFace(d.body().shape()), top);
    const double z0 = ctr(topFace(d.body().shape())).Z();

    d.addOffsetFace(top, 5.0);
    auto r = d.transact("push top face", []{});
    check(r.ok, std::string("push-pull recomputes") + (r.ok?"":": "+r.error));
    if (r.ok) {
      check(nfaces(d.body().shape()) == before, "face count invariant under push-pull");
      check(std::fabs(ctr(topFace(d.body().shape())).Z() - (z0+5.0)) < 1e-6,
            "top face moved exactly the requested distance");
    }
  }

  // --- the same face can be pushed repeatedly ----------------------------
  //
  // This is the core interaction, so it gets its own regression: the first
  // implementation lost the face's name after one push because
  // BRepOffset_MakeOffset reports the moved face through its image map
  // rather than through Modified().
  {
    Document d;
    d.addBox(40,30,20);
    d.recompute();
    ElementKey top; d.body().keyOf(topFace(d.body().shape()), top);
    const std::size_t nf = nfaces(d.body().shape());
    double z = ctr(topFace(d.body().shape())).Z();

    bool allOk = true, stableCount = true, keyAlive = true;
    for (int i = 0; i < 4; ++i) {
      auto r = d.transact("push", [&]{ d.addOffsetFace(top, 3.0); });
      if (!r.ok) { allOk = false; break; }
      if (nfaces(d.body().shape()) != nf) stableCount = false;
      z += 3.0;
      if (std::fabs(ctr(topFace(d.body().shape())).Z() - z) > 1e-6) allOk = false;
      if (d.body().resolve(top).conf == Confidence::Lost) { keyAlive = false; break; }
    }
    check(allOk,       "the same face pushes 4 times in a row");
    check(stableCount, "face count stays invariant across repeated pushes");
    check(keyAlive,    "the face keeps its name across repeated pushes");
  }

  // --- a failed transaction leaves the document untouched -----------------
  {
    Document d;
    d.addBox(40,30,20);
    d.recompute();
    const std::size_t before = nfaces(d.body().shape());
    auto r = d.transact("impossible", [&]{ d.feature(1)->setP("dx", 0.0); });
    check(!r.ok, "invalid edit is rejected");
    check(nfaces(d.body().shape()) == before, "document unchanged after a failed edit");
    check(std::fabs(d.feature(1)->p("dx") - 40.0) < 1e-9, "parameter rolled back");
  }

  // --- undo / redo --------------------------------------------------------
  {
    Document d;
    d.addBox(40,30,20);
    d.transact("create", []{});
    d.transact("widen", [&]{ d.feature(1)->setP("dx", 80); });
    check(std::fabs(d.feature(1)->p("dx") - 80) < 1e-9, "edit applied");
    d.undo();
    check(std::fabs(d.feature(1)->p("dx") - 40) < 1e-9, "undo restores the parameter");
    d.redo();
    check(std::fabs(d.feature(1)->p("dx") - 80) < 1e-9, "redo reapplies it");
  }

  // --- edges are derived from faces, not named independently --------------
  {
    Document d; d.addBox(40,30,20); d.recompute();
    int edgeKeys = 0, faceKeys = 0, derivedBad = 0;
    for (const auto& k : d.body().keys()) {
      if (k.kind == Kind::Edge)  { edgeKeys++; if (k.prov != Provenance::Derived) derivedBad++; }
      if (k.kind == Kind::Face)  faceKeys++;
    }
    check(derivedBad == 0, "every edge key is Provenance::Derived");
    check(faceKeys == 6,  "box has 6 named faces");
    check(edgeKeys == 12, "box has 12 derived edges");
  }

  std::printf("\n%s (%d failure%s)\n", failures ? "FAILED" : "PASSED",
              failures, failures==1?"":"s");
  return failures ? 1 : 0;
}
