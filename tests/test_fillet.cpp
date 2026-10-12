// Fillet and chamfer driven by durable element keys.
//
// The case that matters is the second one: a fillet placed on a picked edge
// has to still be on THAT edge after an upstream dimension changes. That is
// where ordinal references ("Edge7") stop meaning anything, and it is the
// reason the identity layer exists at all.

#include "Document.hpp"

#include <BRepAdaptor_Surface.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepGProp.hxx>
#include <GProp_GProps.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>

#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

using namespace fc;

static int failures = 0;
static void check(bool ok, const std::string& what) {
  std::printf("  %-58s %s\n", what.c_str(), ok ? "ok" : "FAIL");
  if (!ok) failures++;
}

static std::size_t nfaces(const TopoDS_Shape& s) {
  TopTools_IndexedMapOfShape m; TopExp::MapShapes(s, TopAbs_FACE, m); return m.Extent();
}
static bool valid(const TopoDS_Shape& s) {
  return !s.IsNull() && BRepCheck_Analyzer(s).IsValid() == Standard_True;
}
static gp_Pnt edgeCentre(const TopoDS_Shape& e) {
  GProp_GProps g; BRepGProp::LinearProperties(e, g); return g.CentreOfMass();
}
static gp_Pnt faceCentre(const TopoDS_Shape& f) {
  GProp_GProps g; BRepGProp::SurfaceProperties(f, g); return g.CentreOfMass();
}

// Stand in for a UI pick: the key of the edge whose midpoint is `p`.
static bool edgeKeyAt(const Body& b, const gp_Pnt& p, ElementKey& out) {
  TopTools_IndexedMapOfShape m; TopExp::MapShapes(b.shape(), TopAbs_EDGE, m);
  double best = 1e300; TopoDS_Shape hit;
  for (int i = 1; i <= m.Extent(); ++i) {
    const double d = edgeCentre(m(i)).Distance(p);
    if (d < best) { best = d; hit = m(i); }
  }
  if (hit.IsNull() || best > 1e-6) return false;
  return b.keyOf(hit, out);
}

// Likewise for a face pick.
static bool faceKeyAt(const Body& b, const gp_Pnt& p, ElementKey& out) {
  TopTools_IndexedMapOfShape m; TopExp::MapShapes(b.shape(), TopAbs_FACE, m);
  double best = 1e300; TopoDS_Shape hit;
  for (int i = 1; i <= m.Extent(); ++i) {
    const double d = faceCentre(m(i)).Distance(p);
    if (d < best) { best = d; hit = m(i); }
  }
  if (hit.IsNull() || best > 1e-6) return false;
  return b.keyOf(hit, out);
}

struct Cyl { double r; gp_Pnt loc; gp_Dir dir; };

static std::vector<Cyl> cylinders(const TopoDS_Shape& s) {
  std::vector<Cyl> out;
  TopTools_IndexedMapOfShape m; TopExp::MapShapes(s, TopAbs_FACE, m);
  for (int i = 1; i <= m.Extent(); ++i) {
    try {
      BRepAdaptor_Surface sa(TopoDS::Face(m(i)));
      if (sa.GetType() != GeomAbs_Cylinder) continue;
      const gp_Cylinder c = sa.Cylinder();
      out.push_back({c.Radius(), c.Axis().Location(), c.Axis().Direction()});
    } catch (...) {}
  }
  return out;
}

// The quarter-cylinder a fillet of radius r on the box's top/+X edge leaves:
// axis parallel to Y, r back from each of the two faces it blends. Asserting
// on the geometry, rather than on a face index, is the point -- an index
// would be satisfied by any face that happened to land in that slot.
static bool filletSitsOnTopXMaxEdge(const TopoDS_Shape& s, double dx, double dz, double r) {
  for (const Cyl& c : cylinders(s)) {
    if (std::fabs(c.r - r) > 1e-6) continue;
    if (std::fabs(std::fabs(c.dir.Dot(gp_Dir(0,1,0))) - 1.0) > 1e-9) continue;
    if (std::fabs(c.loc.X() - (dx - r)) < 1e-6 && std::fabs(c.loc.Z() - (dz - r)) < 1e-6)
      return true;
  }
  return false;
}

static int unnamedFaces(const Body& b) {
  int n = 0;
  TopTools_IndexedMapOfShape m; TopExp::MapShapes(b.shape(), TopAbs_FACE, m);
  for (int i = 1; i <= m.Extent(); ++i) { ElementKey k; if (!b.keyOf(m(i), k)) ++n; }
  return n;
}

// Box 40x30x20 with one edge picked: the line at x=dx, z=dz.
static Document boxWithPickedEdge(ElementKey& pick) {
  Document d;
  d.addBox(40, 30, 20);
  d.recompute();
  edgeKeyAt(d.body(), gp_Pnt(40, 15, 20), pick);
  return d;
}

int main() {
  std::printf("keyed fillet and chamfer\n");

  // --- fillet one edge of a box, by key ----------------------------------
  {
    ElementKey e;
    Document d = boxWithPickedEdge(e);
    check(e.kind == Kind::Edge && e.prov == Provenance::Derived,
          "the pick is an edge key, Derived from its bounding faces");

    auto r = d.transact("fillet", [&]{ d.addFilletByKeys({e}, 3.0); });
    check(r.ok, std::string("fillet by key recomputes") + (r.ok ? "" : ": " + r.error));
    check(nfaces(d.body().shape()) == 7, "one filleted edge turns 6 faces into 7");
    check(valid(d.body().shape()), "result is a valid solid");
    check(filletSitsOnTopXMaxEdge(d.body().shape(), 40, 20, 3.0),
          "the fillet is a r=3 quarter cylinder on the picked edge");
    check(unnamedFaces(d.body()) == 0, "every face of the filleted body has a name");
  }

  // --- the fillet survives an upstream dimension change -------------------
  //
  // This is the whole point. The stored reference is an edge key Derived from
  // the box's ZMax and XMax face keys; both are generative names that do not
  // depend on dx, so the reference resolves Exact against the wider box and
  // the fillet lands on the same edge rather than on whatever now happens to
  // be seventh in the kernel's iteration order.
  {
    ElementKey e;
    Document d = boxWithPickedEdge(e);
    FeatureId fid = 0;
    auto r = d.transact("fillet", [&]{ fid = d.addFilletByKeys({e}, 3.0); });
    check(r.ok, "fillet before the edit");

    auto r2 = d.transact("widen", [&]{ d.feature(1)->setP("dx", 60); });
    check(r2.ok, std::string("widening recomputes") + (r2.ok ? "" : ": " + r2.error));
    check(d.feature(fid)->lastResolve == Confidence::Exact,
          "the stored edge reference still resolves Exact");
    check(nfaces(d.body().shape()) == 7, "still exactly one fillet face");
    check(filletSitsOnTopXMaxEdge(d.body().shape(), 60, 20, 3.0),
          "the fillet moved with the edge it was placed on");
    check(r2.lostRefs == 0 && r2.ambiguousRefs == 0, "no reference degraded");
  }

  // --- a FACE pick rounds every edge of that face -------------------------
  //
  // What the document stores stays the face key. The edges are derived from
  // the current body at recompute time and thrown away again -- the inverse
  // of getContinuousEdges(), which persists the ordinals it found once.
  {
    Document d;
    d.addBox(40, 30, 20);
    d.recompute();
    ElementKey top;
    check(faceKeyAt(d.body(), gp_Pnt(20, 15, 20), top), "top face has a key");

    EdgeSelection sel = selectEdges(d.body(), {top});
    check(sel.edges.size() == 4, "the face pick expands to its 4 bounding edges");

    FeatureId fid = 0;
    auto r = d.transact("round the top", [&]{ fid = d.addFilletByKeys({top}, 2.0); });
    check(r.ok, std::string("face-selected fillet recomputes") + (r.ok ? "" : ": " + r.error));
    check(cylinders(d.body().shape()).size() == 4, "all 4 edges of the face are rounded");
    check(valid(d.body().shape()), "result is a valid solid");
    check(d.feature(fid)->refs.size() == 1 && d.feature(fid)->refs.front().kind == Kind::Face,
          "the persisted reference is still a face, not four edge ordinals");
  }

  // --- a face pick takes its inner loops too ------------------------------
  //
  // The top face of a holed box is bounded by five edges, one of them the
  // hole. A face pick means the face, not its outer wire.
  {
    Document d;
    d.addBox(40, 30, 6);
    FeatureId tool = d.addCylinder(20, 15, 0, 5, 40);
    d.addCut(tool);
    d.recompute();

    ElementKey top;
    check(faceKeyAt(d.body(), gp_Pnt(20, 15, 6), top), "the holed top face has a key");
    EdgeSelection sel = selectEdges(d.body(), {top});
    check(sel.edges.size() == 5, "the pick takes the 4 outer edges and the hole");

    auto r = d.transact("round the holed face", [&]{ d.addFilletByKeys({top}, 1.0); });
    check(r.ok, std::string("it recomputes") + (r.ok ? "" : ": " + r.error));
    check(valid(d.body().shape()), "result is a valid solid");
    check(unnamedFaces(d.body()) == 0, "and no face came out nameless");
  }

  // --- tangent-chain propagation ------------------------------------------
  //
  // A stadium: a box fused with a cylinder at each end. Its top loop is four
  // edges -- two lines, two arcs -- that are tangent to each other end to
  // end. One pick should take the loop and stop there: not the bottom loop,
  // and not the four vertical plane/cylinder tangency seams.
  {
    Body box = makeBox(1, 40, 20, 10);
    Body ca  = makeCylinder(2, gp_Ax2(gp_Pnt( 0,10,0), gp_Dir(0,0,1), gp_Dir(-1,0,0)), 10, 10);
    Body cb  = makeCylinder(3, gp_Ax2(gp_Pnt(40,10,0), gp_Dir(0,0,1), gp_Dir( 1,0,0)), 10, 10);
    Body st  = fuse(5, fuse(4, box, ca), cb);
    check(!st.isNull() && st.faceCount() == 6, "stadium fuses to 6 faces");

    ElementKey e;
    check(edgeKeyAt(st, gp_Pnt(20, 0, 10), e), "one straight top edge has a key");

    EdgeSelection on  = selectEdges(st, {e}, true);
    EdgeSelection off = selectEdges(st, {e}, false);
    check(on.edges.size() == 4,  "the chain picks up all 4 tangent top edges");
    check(off.edges.size() == 1, "with the chain off, only the picked edge");

    bool onlyTop = true;
    for (const TopoDS_Shape& s : on.edges)
      if (std::fabs(edgeCentre(s).Z() - 10.0) > 1e-6) onlyTop = false;
    check(onlyTop, "and nothing off the chain: no bottom loop, no tangency seams");

    EdgeSelection rep;
    Body f = filletByKeys(6, st, {e}, 2.0, true, &rep);
    check(!f.isNull() && valid(f.shape()), "the chain fillets as one contour");
    check(rep.conf == Confidence::Exact, "the pick resolved Exact");
    check(unnamedFaces(f) == 0, "every face of the chain-filleted body has a name");

    // OCCT's own contour builder walks tangency regardless of what we hand
    // it, so turning the chain off changes what facecad stores and names,
    // not the geometry. The sweep in blendByKeys() is what keeps the faces
    // it generated behind our back from being born nameless.
    Body g = filletByKeys(7, st, {e}, 2.0, false, &rep);
    check(!g.isNull() && unnamedFaces(g) == 0,
          "faces OCCT propagated on its own are still named");
  }

  // --- the literal box + cylinder fuse ------------------------------------
  //
  // Here the chain is a single closed circle. "Only the chain" means the
  // cylinder's seam, which shares that circle's vertex, does not come along.
  {
    Document d;
    d.addBox(40, 30, 10);
    FeatureId cyl = d.addCylinder(20, 15, 10, 6, 20);
    d.addFuse(cyl);
    d.recompute();

    ElementKey e;
    check(edgeKeyAt(d.body(), gp_Pnt(20, 15, 10), e), "the intersection circle has a key");
    EdgeSelection sel = selectEdges(d.body(), {e}, true);
    check(sel.edges.size() == 1,
          "the chain stops at the circle: not the seam, not the box edges");

    auto r = d.transact("fillet the circle", [&]{ d.addFilletByKeys({e}, 1.5); });
    check(r.ok, std::string("filleting it recomputes") + (r.ok ? "" : ": " + r.error));
    check(nfaces(d.body().shape()) == 9, "one blend face added to the fused body");
  }

  // --- an impossible radius fails cleanly ---------------------------------
  {
    ElementKey e;
    Document d = boxWithPickedEdge(e);
    const std::size_t before = nfaces(d.body().shape());
    const std::size_t nfeat  = d.features().size();

    auto r = d.transact("absurd radius", [&]{ d.addFilletByKeys({e}, 100.0); });
    check(!r.ok, "a radius larger than the geometry allows is rejected");
    check(!r.error.empty(), "and says so");
    check(nfaces(d.body().shape()) == before, "the model is unchanged");
    check(d.features().size() == nfeat, "and the feature was rolled back off the tree");
  }

  // --- a lost reference is reported, never skipped ------------------------
  {
    ElementKey e;
    Document d = boxWithPickedEdge(e);
    ElementKey gone;
    gone.feature = 99; gone.kind = Kind::Edge; gone.prov = Provenance::Derived; gone.seed = 12345;

    const std::size_t nfeat = d.features().size();
    auto r = d.transact("fillet a ghost", [&]{ d.addFilletByKeys({gone}, 2.0); });
    check(!r.ok, "a Lost reference fails the feature rather than filleting nothing");
    check(r.lostRefs == 1, "and is counted as lost");
    check(d.features().size() == nfeat, "document unchanged");
  }

  // --- a pick made before an upstream feature still names the same edge ---
  //
  // An edge is named by the faces it lies between and nothing else, so a
  // hole put in the box leaves the picked edge under the very name it had.
  // (It was once stamped with whichever feature had last rebuilt the body,
  // which renamed it -- and every fillet face made on it -- at each upstream
  // edit.)
  {
    ElementKey e;
    Document d = boxWithPickedEdge(e);
    check(e.feature == 0 && e.seed != 0, "the pick carries no feature: it is the edge between two faces");

    auto r0 = d.transact("hole", [&]{
      FeatureId t = d.addCylinder(20, 15, 0, 5, 40);
      d.addCut(t);
    });
    check(r0.ok, "a hole goes in upstream of the pick");
    check(d.body().resolve(e).conf == Confidence::Exact,
          "the same key still names it");
    ElementKey stamped = e;
    stamped.feature = 1;
    check(d.body().resolve(stamped).conf == Confidence::Exact,
          "and so does one stamped the old way, as an older design holds it");

    FeatureId fid = 0;
    auto r = d.transact("fillet", [&]{ fid = d.addFilletByKeys({e}, 3.0); });
    check(r.ok, std::string("but the blend still finds the edge") + (r.ok ? "" : ": " + r.error));
    check(d.feature(fid)->lastResolve == Confidence::Exact,
          "exactly: nothing about the edge has changed");
    check(nfaces(d.body().shape()) == 8, "holed box plus one fillet face");
    check(filletSitsOnTopXMaxEdge(d.body().shape(), 40, 20, 3.0),
          "it is the same edge, not a lookalike");
  }

  // --- an ambiguous reference is surfaced, never guessed ------------------
  //
  // Synthesised the way a real one arises: a key whose exact seed has moved
  // but whose lineage still matches live cells. resolve() hands back every
  // candidate; the feature must refuse to pick one.
  {
    Document d;
    d.addBox(40, 30, 6);
    FeatureId tool = d.addCylinder(20, 15, 0, 5, 40);
    d.addCut(tool);
    d.recompute();

    ElementKey amb; bool built = false;
    for (const ElementKey& k : d.body().keys()) {
      if (k.kind != Kind::Face || !k.parent) continue;
      amb = k; amb.seed ^= 1ull; built = true; break;
    }
    check(built, "the cut leaves a face key carrying a lineage");
    check(d.body().resolve(amb).conf == Confidence::Ambiguous, "the perturbed key is Ambiguous");

    const std::size_t nfeat = d.features().size();
    auto r = d.transact("fillet an ambiguous face", [&]{ d.addFilletByKeys({amb}, 1.0); });
    check(!r.ok, "an Ambiguous reference is refused, not guessed at");
    check(r.ambiguousRefs == 1, "and is counted as ambiguous");
    check(d.features().size() == nfeat, "document unchanged");
  }

  // --- chamfer: the same two cases ----------------------------------------
  {
    ElementKey e;
    Document d = boxWithPickedEdge(e);
    auto r = d.transact("chamfer", [&]{ d.addChamfer({e}, 3.0); });
    check(r.ok, std::string("chamfer by key recomputes") + (r.ok ? "" : ": " + r.error));
    check(nfaces(d.body().shape()) == 7, "one chamfered edge turns 6 faces into 7");
    check(valid(d.body().shape()), "result is a valid solid");

    // The chamfer face is the plane at 45 degrees to both faces it cuts.
    int mitres = 0;
    TopTools_IndexedMapOfShape m; TopExp::MapShapes(d.body().shape(), TopAbs_FACE, m);
    for (int i = 1; i <= m.Extent(); ++i) {
      try {
        BRepAdaptor_Surface sa(TopoDS::Face(m(i)));
        if (sa.GetType() != GeomAbs_Plane) continue;
        const gp_Dir n = sa.Plane().Axis().Direction();
        if (std::fabs(std::fabs(n.X()) - std::sqrt(0.5)) < 1e-6 &&
            std::fabs(std::fabs(n.Z()) - std::sqrt(0.5)) < 1e-6) ++mitres;
      } catch (...) {}
    }
    check(mitres == 1, "the new face is a single 45-degree mitre");
  }

  {
    ElementKey e;
    Document d = boxWithPickedEdge(e);
    FeatureId fid = 0;
    auto r = d.transact("chamfer", [&]{ fid = d.addChamfer({e}, 3.0); });
    check(r.ok, "chamfer before the edit");

    auto r2 = d.transact("widen", [&]{ d.feature(1)->setP("dx", 60); });
    check(r2.ok, std::string("widening recomputes") + (r2.ok ? "" : ": " + r2.error));
    check(d.feature(fid)->lastResolve == Confidence::Exact,
          "the chamfer's edge reference still resolves Exact");
    check(nfaces(d.body().shape()) == 7, "still exactly one chamfer face");

    // It followed the +X face out to 60: the mitre's midpoint sits d/2 back
    // from the corner in both x and z.
    bool moved = false;
    TopTools_IndexedMapOfShape m; TopExp::MapShapes(d.body().shape(), TopAbs_FACE, m);
    for (int i = 1; i <= m.Extent(); ++i) {
      try {
        BRepAdaptor_Surface sa(TopoDS::Face(m(i)));
        if (sa.GetType() != GeomAbs_Plane) continue;
        if (std::fabs(std::fabs(sa.Plane().Axis().Direction().X()) - std::sqrt(0.5)) > 1e-6) continue;
        const gp_Pnt c = faceCentre(m(i));
        moved = std::fabs(c.X() - 58.5) < 1e-6 && std::fabs(c.Z() - 18.5) < 1e-6;
      } catch (...) {}
    }
    check(moved, "the chamfer moved with the edge it was placed on");
  }

  std::printf("\n%s (%d failure%s)\n", failures ? "FAILED" : "PASSED",
              failures, failures == 1 ? "" : "s");
  return failures ? 1 : 0;
}
