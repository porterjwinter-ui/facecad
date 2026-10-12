// What a review of the kernel's own fixes found: each block is an ordinary
// part on which an ordinary edit moved, renamed or refused something it had
// no business touching. Every check is a consequence someone would see.
#include "Document.hpp"
#include "Serialize.hpp"
#include "SketchShape.hpp"
#include "Features.hpp"

#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepBndLib.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepClass_FaceClassifier.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <BRepTools.hxx>
#include <BRep_Builder.hxx>
#include <TopoDS_Compound.hxx>
#include <BRepGProp.hxx>
#include <BRep_Tool.hxx>
#include <Bnd_Box.hxx>
#include <GProp_GProps.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <functional>
#include <string>
#include <filesystem>
#include <utility>
#include <vector>

using namespace fc;
using fc::sketch::ConstraintType;

static int failures = 0;
static void check(bool ok, const std::string& w) {
  std::printf("  %-66s %s\n", w.c_str(), ok ? "ok" : "FAIL");
  if (!ok) failures++;
}
static std::string num(double v) { char b[48]; std::snprintf(b, sizeof b, "%.3f", v); return b; }
static gp_Pnt centreOf(const TopoDS_Shape& s) {
  GProp_GProps g;
  if (s.ShapeType() == TopAbs_FACE) BRepGProp::SurfaceProperties(s, g); else BRepGProp::LinearProperties(s, g);
  return g.CentreOfMass();
}
static double areaOf(const TopoDS_Shape& f) { GProp_GProps g; BRepGProp::SurfaceProperties(f, g); return g.Mass(); }
static double vol(const Document& d) {
  if (d.body().isNull()) return 0;
  GProp_GProps g; BRepGProp::VolumeProperties(d.body().shape(), g); return g.Mass();
}
static int solids(const Document& d) {
  if (d.body().isNull()) return 0;
  TopTools_IndexedMapOfShape m; TopExp::MapShapes(d.body().shape(), TopAbs_SOLID, m); return m.Extent();
}
static void bbox(const Document& d, double b[6]) {
  Bnd_Box bb; BRepBndLib::AddOptimal(d.body().shape(), bb, false, false);
  bb.Get(b[0], b[1], b[2], b[3], b[4], b[5]);
}
static void rectangle(sketch::Sketch& s, double x, double y, double w, double h) {
  const auto a = s.addLine(x, y, x + w, y), b = s.addLine(x + w, y, x + w, y + h);
  const auto c = s.addLine(x + w, y + h, x, y + h), e = s.addLine(x, y + h, x, y);
  s.constrain(ConstraintType::Coincident, {a, b}, {1, 0});
  s.constrain(ConstraintType::Coincident, {b, c}, {1, 0});
  s.constrain(ConstraintType::Coincident, {c, e}, {1, 0});
  s.constrain(ConstraintType::Coincident, {e, a}, {1, 0});
}
// The flat face whose centre has coordinate `v` on `axis` (0 x, 1 y, 2 z):
// the largest, when there are several.
static ElementKey flatAt(const Document& d, int axis, double v) {
  ElementKey best; double bestA = 0;
  for (const auto& k : d.body().keys()) {
    if (k.kind != Kind::Face) continue;
    const Resolved r = d.body().resolve(k);
    if (r.conf != Confidence::Exact || r.shapes.empty()) continue;
    if (BRepAdaptor_Surface(TopoDS::Face(r.one())).GetType() != GeomAbs_Plane) continue;
    const gp_Pnt c = centreOf(r.one());
    if (std::fabs((axis == 0 ? c.X() : axis == 1 ? c.Y() : c.Z()) - v) > 1e-6) continue;
    if (areaOf(r.one()) > bestA) { bestA = areaOf(r.one()); best = k; }
  }
  return best;
}
static ElementKey edgeAt(const Document& d, const gp_Pnt& c) {
  for (const auto& k : d.body().keys()) {
    if (k.kind != Kind::Edge) continue;
    const Resolved r = d.body().resolve(k);
    if (r.conf == Confidence::Exact && !r.shapes.empty() && centreOf(r.one()).Distance(c) < 1e-6) return k;
  }
  return ElementKey();
}
static ElementKey boxFace(const Document& d, FeatureId box, BoxFace w) {
  for (const auto& k : d.body().keys())
    if (k.feature == box && k.kind == Kind::Face && k.prov == Provenance::Primitive && k.seed == std::uint64_t(w)) return k;
  return ElementKey();
}
static TopoDS_Face faceCentredAt(const Document& d, const gp_Pnt& c) {
  for (TopExp_Explorer x(d.body().shape(), TopAbs_FACE); x.More(); x.Next())
    if (centreOf(x.Current()).Distance(c) < 1e-6) return TopoDS::Face(x.Current());
  return TopoDS_Face();
}
// The name of the face whose centre is at `c` (to a hundredth).
static ElementKey faceCentredKey(const Document& d, const gp_Pnt& c) {
  for (const auto& k : d.body().keys()) {
    if (k.kind != Kind::Face) continue;
    const Resolved r = d.body().resolve(k);
    if (r.conf == Confidence::Exact && !r.shapes.empty() && centreOf(r.one()).Distance(c) < 0.01) return k;
  }
  return ElementKey();
}
// Centre of the highest flat face: the top of a boss.
static gp_Pnt highestFlat(const Document& d) {
  gp_Pnt best; double bestZ = -1e300;
  for (TopExp_Explorer x(d.body().shape(), TopAbs_FACE); x.More(); x.Next()) {
    if (BRepAdaptor_Surface(TopoDS::Face(x.Current())).GetType() != GeomAbs_Plane) continue;
    const gp_Pnt c = centreOf(x.Current());
    if (c.Z() > bestZ + 1e-9) { bestZ = c.Z(); best = c; }
  }
  return best;
}
static gp_Pnt axisOfRadius(const Document& d, double r) {
  for (TopExp_Explorer x(d.body().shape(), TopAbs_FACE); x.More(); x.Next()) {
    BRepAdaptor_Surface s(TopoDS::Face(x.Current()));
    if (s.GetType() == GeomAbs_Cylinder && std::fabs(s.Cylinder().Radius() - r) < 1e-9) return s.Cylinder().Location();
  }
  return gp_Pnt(-999, -999, -999);
}
static gp_Pnt centreOfRegion(const Profile& p) {
  bool ok = false;
  const TopoDS_Face f = profileToFace(p, ok);
  return centreOf(f);
}
static std::string at(const gp_Pnt& p) { return "(" + num(p.X()) + ", " + num(p.Y()) + ")"; }

// What stands on a face stays where it was put when the sketch the face came
// from is drawn in.
static void onAFace() {
  std::printf("what stands on a face stays put\n");
  {
    Document d; FeatureId plateSketch = 0, topSketch = 0;
    d.transact("sketch", [&] { plateSketch = d.addSketch(); rectangle(*d.sketchOf(plateSketch), 0, 0, 80, 60); });
    d.transact("plate", [&] { d.addPadEx(plateSketch, 10, 0, 0, 0, -1); });
    d.transact("sketch on top", [&] { topSketch = d.addSketch(); d.setSketchPlaneOnFace(topSketch, flatAt(d, 2, 10)); });
    const gp_Pln pl = d.sketchPlane(topSketch);
    const gp_Vec o(pl.Location(), gp_Pnt(20, 18, 10));
    const double u = o.Dot(gp_Vec(pl.Position().XDirection())), v = o.Dot(gp_Vec(pl.Position().YDirection()));
    d.transact("draw", [&] { d.sketchOf(topSketch)->addCircle(u, v, 4); });
    d.transact("boss", [&] { d.addPadEx(topSketch, 6, 1, 0, 0, -1); });
    const gp_Pnt before = highestFlat(d);
    const auto rep = d.transact("hole in the plate", [&] { d.sketchOf(plateSketch)->addCircle(65, 45, 3); });
    const gp_Pnt after = highestFlat(d);
    check(rep.ok && before.Distance(gp_Pnt(20, 18, 16)) < 1e-6 && before.Distance(after) < 1e-6,
          "a boss on a plate stays put when a circle is drawn in the plate's sketch (" + at(before) + " -> " + at(after) + ")");
    // The sketch's own frame: the plane's, and nothing of the face's outline.
    const gp_Pln fr = d.sketchPlane(topSketch);
    check(fr.Location().Distance(gp_Pnt(0, 0, 10)) < 1e-9 && fr.Position().XDirection().IsEqual(gp_Dir(1, 0, 0), 1e-9) &&
              fr.Position().YDirection().IsEqual(gp_Dir(0, 1, 0), 1e-9),
          "a sketch on a top face has the model's origin and X for its own (" + at(fr.Location()) + ")");
  }
  {
    Document d; FeatureId plateSketch = 0;
    d.transact("sketch", [&] { plateSketch = d.addSketch(); rectangle(*d.sketchOf(plateSketch), 0, 0, 80, 60); });
    d.transact("plate", [&] { d.addPadEx(plateSketch, 10, 0, 0, 0, -1); });
    d.transact("hole", [&] { d.addHole(flatAt(d, 2, 10), Document::HoleType::Simple, 5, 0, 0, 0, 0, 0.25, 0.3); });
    const gp_Pnt before = axisOfRadius(d, 2.5);
    const auto rep = d.transact("second hole in the plate", [&] { d.sketchOf(plateSketch)->addCircle(65, 45, 3); });
    const gp_Pnt after = axisOfRadius(d, 2.5);
    check(rep.ok && std::fabs(before.X() - 20) < 1e-6 && std::fabs(before.Y() - 18) < 1e-6 &&
              std::hypot(before.X() - after.X(), before.Y() - after.Y()) < 1e-6,
          "a Hole a quarter across a plate is 20 along X, and stays when the plate's sketch is drawn in (" + at(before) + " -> " + at(after) + ")");
  }
  {
    Document d; FeatureId plateSketch = 0, topSketch = 0; sketch::EntityId hole = 0;
    d.transact("sketch", [&] { plateSketch = d.addSketch(); rectangle(*d.sketchOf(plateSketch), 0, 0, 80, 60); hole = d.sketchOf(plateSketch)->addCircle(65, 45, 3); });
    d.transact("plate", [&] { d.addPadEx(plateSketch, 10, 0, 0, 0, -1); });
    d.transact("sketch on top", [&] { topSketch = d.addSketch(); d.setSketchPlaneOnFace(topSketch, flatAt(d, 2, 10)); });
    const gp_Pln pl = d.sketchPlane(topSketch);
    const gp_Vec o(pl.Location(), gp_Pnt(20, 18, 10));
    const double u = o.Dot(gp_Vec(pl.Position().XDirection())), v = o.Dot(gp_Vec(pl.Position().YDirection()));
    d.transact("draw", [&] { d.sketchOf(topSketch)->addCircle(u, v, 4); });
    d.transact("boss", [&] { d.addPadEx(topSketch, 6, 1, 0, 0, -1); });
    const gp_Pnt before = highestFlat(d);
    const auto rep = d.transact("bigger hole", [&] { d.sketchOf(plateSketch)->placeCircle(hole, 65, 45, 4); });
    const gp_Pnt after = highestFlat(d);
    check(rep.ok && before.Distance(after) < 1e-6, "and when a hole already in the plate is made bigger (" + at(before) + " -> " + at(after) + ")");
  }
  {
    // A design from before the frame was the plane's: its sketch and its
    // hole were placed in the frame of the face's own surface, and stay
    // exactly where they were -- as built, and after a save and a load.
    Document d; FeatureId plateSketch = 0, topSketch = 0, hole = 0;
    d.transact("sketch", [&] { plateSketch = d.addSketch(); rectangle(*d.sketchOf(plateSketch), 10, 5, 80, 60); });
    d.transact("plate", [&] { d.addPadEx(plateSketch, 10, 0, 0, 0, -1); });
    d.transact("sketch on top", [&] {
      topSketch = d.addSketch(); d.setSketchPlaneOnFace(topSketch, flatAt(d, 2, 10));
      d.feature(topSketch)->props.erase("frame");
    });
    d.transact("draw", [&] { d.sketchOf(topSketch)->addCircle(13, 9, 4); });
    d.transact("boss", [&] { d.addPadEx(topSketch, 6, 1, 0, 0, -1); });
    d.transact("hole", [&] {
      hole = d.addHole(flatAt(d, 2, 10), Document::HoleType::Simple, 5, 0, 0, 0, 0, 0.25, 0.3);
      d.feature(hole)->props.erase("frame");
    });
    const gp_Pnt boss = highestFlat(d), bore = axisOfRadius(d, 2.5);
    // (The machine's temporary folder: /tmp on Linux; Windows has no /tmp.)
    const std::string path = (std::filesystem::temp_directory_path() / "facecad_review_frame.fcad").string();
    Document e;
    const bool saved = saveDocument(d, path).ok, loaded = saved && loadDocument(path, e).ok;
    check(loaded && !e.feature(topSketch)->props.count("frame") && !e.feature(hole)->props.count("frame") &&
              highestFlat(e).Distance(boss) < 1e-9 && axisOfRadius(e, 2.5).Distance(bore) < 1e-9,
          "a design saved before that keeps the frames it was drawn in (" + at(boss) + " -> " + (loaded ? at(highestFlat(e)) : std::string("not loaded")) + ")");
    Document n; FeatureId nk = 0;
    n.transact("box", [&] { n.addBox(40, 30, 20); });
    n.transact("sketch", [&] { nk = n.addSketch(); n.setSketchPlaneOnFace(nk, flatAt(n, 2, 20)); });
    Document m;
    const bool again = saveDocument(n, path).ok && loadDocument(path, m).ok;
    check(again && m.feature(nk)->props.count("frame") && m.sketchPlane(nk).Location().Distance(gp_Pnt(0, 0, 20)) < 1e-9,
          "and one saved now comes back in the plane's frame");
  }
  {
    // On the sides: up is up, and the front reads left to right.
    Document d; FeatureId box = 0;
    d.transact("box", [&] { box = d.addBox(40, 30, 20); });
    struct Side { int axis; double v; gp_Dir x, y; const char* name; };
    const Side sides[] = {{1, 0, gp_Dir(1, 0, 0), gp_Dir(0, 0, 1), "front"}, {1, 30, gp_Dir(-1, 0, 0), gp_Dir(0, 0, 1), "back"},
                          {0, 40, gp_Dir(0, 1, 0), gp_Dir(0, 0, 1), "right"}, {0, 0, gp_Dir(0, -1, 0), gp_Dir(0, 0, 1), "left"},
                          {2, 0, gp_Dir(1, 0, 0), gp_Dir(0, -1, 0), "bottom"}};
    for (const auto& s : sides) {
      FeatureId sk = 0;
      d.transact("sketch", [&] { sk = d.addSketch(); d.setSketchPlaneOnFace(sk, flatAt(d, s.axis, s.v)); });
      const gp_Pln pl = d.sketchPlane(sk);
      check(pl.Position().XDirection().IsEqual(s.x, 1e-9) && pl.Position().YDirection().IsEqual(s.y, 1e-9) &&
                pl.Location().Distance(gp_Pnt(s.axis == 0 ? s.v : 0, s.axis == 1 ? s.v : 0, s.axis == 2 ? s.v : 0)) < 1e-9,
            std::string("a sketch on the ") + s.name + " face is the right way up, about the model's origin");
    }
  }
}

// Press Pull moves the face that was picked and no other.
static void pressPull() {
  std::printf("press pull moves the face picked, and only that\n");
  {
    Document d; FeatureId sk = 0;
    d.transact("sketch", [&] {
      sk = d.addSketch(); auto* s = d.sketchOf(sk);
      s->addLine(0, 5, 20, 5); s->addLine(20, -5, 0, -5);
      s->addArc(20, 0, 5, -M_PI / 2, M_PI / 2); s->addArc(0, 0, 5, M_PI / 2, 3 * M_PI / 2);
    });
    d.transact("pad", [&] { d.addPadEx(sk, 10, 0, 0, 0, -1); });
    double b0[6]; bbox(d, b0);
    const ElementKey flat = flatAt(d, 1, 5.0);
    const auto rep = d.transact("press pull", [&] { d.addOffsetFace(flat, 2.0); });
    double b1[6]; bbox(d, b1);
    const bool others = std::fabs(b1[1] - b0[1]) > 1e-6 || std::fabs(b1[0] - b0[0]) > 1e-6 || std::fabs(b1[3] - b0[3]) > 1e-6;
    check(flat.feature && (!rep.ok || !others),
          "one flat of a slot is pulled alone, or not at all (ok " + std::to_string(rep.ok) + ", y " + num(b0[1]) + " -> " + num(b1[1]) + ", x " + num(b0[3]) + " -> " + num(b1[3]) + " " + rep.error + ")");
  }
  {
    Document d;
    d.transact("box", [&] { d.addBox(40, 30, 20); });
    d.transact("round 1", [&] { d.addFilletByKeys({edgeAt(d, gp_Pnt(40, 15, 20))}, 3, false); });
    d.transact("round 2", [&] { d.addFilletByKeys({edgeAt(d, gp_Pnt(40, 0, 8.5))}, 2, false); });
    double b0[6]; bbox(d, b0);
    const double v0 = vol(d);
    const ElementKey front = flatAt(d, 1, 0.0);
    const auto rep = d.transact("press pull", [&] { d.addOffsetFace(front, 5.0); });
    double b1[6]; bbox(d, b1);
    const bool others = std::fabs(b1[3] - b0[3]) > 1e-6 || std::fabs(b1[5] - b0[5]) > 1e-6;
    check(front.feature && (!rep.ok || (!others && std::fabs(b1[1] + 5) < 1e-6 && vol(d) > v0)),
          "the front of a box with two rounds comes forward and nothing else moves (ok " + std::to_string(rep.ok) + ", x " + num(b0[3]) + " -> " + num(b1[3]) + ", z " + num(b0[5]) + " -> " + num(b1[5]) + " " + rep.error + ")");
  }
  {
    Document d;
    d.transact("box", [&] { d.addBox(40, 30, 20); });
    d.transact("rounds", [&] {
      d.addFilletByKeys({edgeAt(d, gp_Pnt(20, 0, 20)), edgeAt(d, gp_Pnt(40, 15, 20)), edgeAt(d, gp_Pnt(20, 30, 20)),
                         edgeAt(d, gp_Pnt(0, 15, 20)), edgeAt(d, gp_Pnt(40, 0, 10))}, 3, false);
    });
    const double v0 = vol(d);
    const double floorArea = areaOf(d.body().resolve(flatAt(d, 2, 0.0)).one());
    const ElementKey bottom = flatAt(d, 2, 0.0);
    const auto rep = d.transact("press pull", [&] { d.addOffsetFace(bottom, 1.0); });
    double b1[6]; bbox(d, b1);
    check(!rep.ok || (solids(d) == 1 && std::fabs(vol(d) - (v0 + floorArea)) < 1 && b1[3] - b1[0] < 41),
          "the bottom of a rounded box comes down 1 and it is still one solid (ok " + std::to_string(rep.ok) + ", solids " + std::to_string(solids(d)) + ", vol " + num(vol(d)) + " want " + num(v0 + floorArea) + " " + rep.error + ")");
    check(rep.ok, "and that pull is not refused (" + rep.error + ")");
  }
  for (double wall : {5.0, 2.0}) {
    Document d; FeatureId box = 0;
    d.transact("box", [&] { box = d.addBox(40, 30, 20); });
    d.transact("shell", [&] { d.addShell({boxFace(d, box, BoxFace::ZMax)}, -wall); });
    const ElementKey rim = flatAt(d, 2, 20.0);
    const double v0 = vol(d);
    const double rimArea = 40 * 30 - (40 - 2 * wall) * (30 - 2 * wall);
    const auto rep = d.transact("press pull", [&] { d.addOffsetFace(rim, 5.0); });
    check(rep.ok && std::fabs(vol(d) - v0 - 5 * rimArea) < 1e-3,
          "the rim of a shell with " + num(wall) + " walls is pulled 5 taller (" + num(vol(d) - v0) + " of " + num(5 * rimArea) + " " + rep.error + ")");
  }
}

static std::string audit(const Document& d);

// Every face of several ordinary parts, pulled and pushed. A pull that is
// refused is refused; one that is accepted leaves a sound solid that has
// grown or shrunk the way it was asked, with every face that had a name
// still answering to it, and every flat or round face that does not touch
// the pulled one still on the surface it was on.
static void pressPullEverywhere() {
  std::printf("press pull, every face of several parts\n");
  struct Model { const char* name; std::function<void(Document&)> build; };
  const std::vector<Model> models = {
      {"a box with a boss, a pocket and a hole", [](Document& d) {
         FeatureId box = 0, sk = 0, sk2 = 0;
         d.transact("b", [&] { box = d.addBox(60, 40, 20); });
         d.transact("s", [&] { sk = d.addSketch(); d.setSketchPlaneOnFace(sk, boxFace(d, box, BoxFace::ZMax)); rectangle(*d.sketchOf(sk), 5, 5, 15, 15); });
         d.transact("p", [&] { d.addPad(sk, 8, 1); });
         d.transact("s2", [&] { sk2 = d.addSketch(); d.setSketchPlaneOnFace(sk2, boxFace(d, box, BoxFace::ZMax)); rectangle(*d.sketchOf(sk2), 30, 10, 20, 15); });
         d.transact("c", [&] { d.addPad(sk2, -6, 2); });
         d.transact("h", [&] { d.addCylinderOp(gp_Pnt(12, 30, -1), gp_Dir(0, 0, 1), 3, 30, 2); });
       }},
      {"an L bracket rounded inside and outside its corner", [](Document& d) {
         d.transact("a", [&] { d.addBox(40, 30, 8); });
         d.transact("b", [&] { d.addBoxAt(0, 0, 8, 8, 30, 30, 1); });
         d.transact("f", [&] { d.addFilletByKeys({edgeAt(d, gp_Pnt(8, 15, 8))}, 4, false); });
         d.transact("g", [&] { d.addFilletByKeys({edgeAt(d, gp_Pnt(0, 15, 0))}, 3, false); });
       }},
      {"a cylinder boss on a plate with a round at its foot", [](Document& d) {
         d.transact("a", [&] { d.addBox(40, 40, 8); });
         d.transact("b", [&] { d.addCylinderOp(gp_Pnt(20, 20, 8), gp_Dir(0, 0, 1), 8, 15, 1); });
         d.transact("f", [&] { d.addFilletByKeys({edgeAt(d, gp_Pnt(20, 20, 8))}, 2, false); });
       }},
      {"a D-shaped pad", [](Document& d) {
         FeatureId sk = 0;
         d.transact("s", [&] { sk = d.addSketch(); d.sketchOf(sk)->addLine(0, -10, 0, 10); d.sketchOf(sk)->addArc(0, 0, 10, -M_PI / 2, M_PI / 2); });
         d.transact("p", [&] { d.addPadEx(sk, 12, 0, 0, 0, -1); });
       }},
      {"a box with a chamfer and a draft", [](Document& d) {
         d.transact("a", [&] { d.addBox(40, 30, 20); });
         d.transact("c", [&] { d.addChamfer({edgeAt(d, gp_Pnt(20, 0, 20))}, 3, false); });
         d.transact("d", [&] { d.addDraft({flatAt(d, 0, 40.0)}, 8 * M_PI / 180, gp_Dir(0, 0, 1)); });
       }},
      {"a box rounded on its four top edges and down one corner", [](Document& d) {
         d.transact("a", [&] { d.addBox(40, 30, 20); });
         d.transact("f", [&] {
           d.addFilletByKeys({edgeAt(d, gp_Pnt(20, 0, 20)), edgeAt(d, gp_Pnt(40, 15, 20)), edgeAt(d, gp_Pnt(20, 30, 20)),
                              edgeAt(d, gp_Pnt(0, 15, 20)), edgeAt(d, gp_Pnt(40, 0, 10))}, 3, false);
         });
       }},
  };
  // The surface a face lies on, as far as "has it moved" goes.
  struct Lies { int type = -1; gp_Pnt at; gp_Dir way; double r = 0; };
  auto liesOn = [](const TopoDS_Shape& s) {
    Lies l;
    BRepAdaptor_Surface su(TopoDS::Face(s));
    if (su.GetType() == GeomAbs_Plane) { l.type = 0; l.at = su.Plane().Location(); l.way = su.Plane().Axis().Direction(); }
    else if (su.GetType() == GeomAbs_Cylinder) { l.type = 1; l.at = su.Cylinder().Location(); l.way = su.Cylinder().Axis().Direction(); l.r = su.Cylinder().Radius(); }
    return l;
  };
  auto sameSurface = [](const Lies& a, const Lies& b) {
    if (a.type != b.type) return false;
    if (a.type == 0) return a.way.IsParallel(b.way, 1e-7) && std::fabs(gp_Vec(a.at, b.at).Dot(gp_Vec(a.way))) < 1e-6;
    if (a.type == 1) return a.way.IsParallel(b.way, 1e-7) && std::fabs(a.r - b.r) < 1e-6 && gp_Vec(a.at, b.at).Crossed(gp_Vec(a.way)).Magnitude() < 1e-6;
    return true;
  };
  int tried = 0, done = 0, broke = 0;
  for (const auto& m : models) {
    Document base;
    m.build(base);
    if (base.body().isNull()) { check(false, std::string(m.name) + " builds"); continue; }
    std::vector<ElementKey> keys;
    for (const auto& k : base.body().keys()) if (k.kind == Kind::Face) keys.push_back(k);
    int mine = 0;
    std::string first;
    for (const auto& target : keys)
      for (double dist : {1.0, -1.0, 4.0, -4.0}) {
        Document d = base;
        const Resolved rt = d.body().resolve(target);
        if (rt.conf != Confidence::Exact) continue;
        TopTools_IndexedMapOfShape tv;
        TopExp::MapShapes(rt.one(), TopAbs_VERTEX, tv);
        struct Was { ElementKey k; Lies lies; bool touches; };
        std::vector<Was> was;
        for (const auto& k : keys) {
          const Resolved r = d.body().resolve(k);
          if (r.conf != Confidence::Exact) continue;
          bool touches = k == target;
          for (TopExp_Explorer v(r.one(), TopAbs_VERTEX); v.More() && !touches; v.Next()) touches = tv.Contains(v.Current());
          was.push_back({k, liesOn(r.one()), touches});
        }
        const gp_Pnt tc = centreOf(rt.one());
        const double v0 = vol(d);
        const auto rep = d.transact("pp", [&] { d.addOffsetFace(target, dist); });
        ++tried;
        if (!rep.ok) continue;
        ++done;
        std::string what;
        if (!BRepCheck_Analyzer(d.body().shape()).IsValid()) what += " not a sound solid;";
        if ((vol(d) - v0) * dist <= 0) what += " the volume went the wrong way;";
        int moved = 0, lost = 0;
        for (const auto& f : was) {
          const Resolved r = d.body().resolve(f.k);
          if (r.conf != Confidence::Exact || r.shapes.empty()) { ++lost; continue; }
          if (!f.touches && f.lies.type >= 0 && !sameSurface(f.lies, liesOn(r.one()))) ++moved;
        }
        if (moved) what += " " + std::to_string(moved) + " faces that do not touch it moved;";
        if (lost) what += " " + std::to_string(lost) + " names lost;";
        what += audit(d);
        if (what.empty()) continue;
        ++broke; ++mine;
        if (first.empty()) first = "face at " + at(tc) + " z " + num(tc.Z()) + " by " + num(dist) + ":" + what;
      }
    check(mine == 0, std::string("on ") + m.name + ", every pull that is accepted is right (" + std::to_string(mine) + " are not: " + first + ")");
  }
  check(done > tried / 2, "and most pulls are accepted (" + std::to_string(done) + " of " + std::to_string(tried) + ", " + std::to_string(broke) + " wrong)");
}

// What is wrong with a part as a thing to go on working with: nothing, when
// it is a sound shape whose every face and every edge has a name that leads
// back to it and to nothing else.
static std::string audit(const Document& d) {
  if (d.body().isNull()) return "no body";
  std::string out;
  if (!BRepCheck_Analyzer(d.body().shape()).IsValid()) out += " not a sound shape;";
  TopTools_IndexedMapOfShape faces, edges;
  TopExp::MapShapes(d.body().shape(), TopAbs_FACE, faces);
  TopExp::MapShapes(d.body().shape(), TopAbs_EDGE, edges);
  TopTools_IndexedDataMapOfShapeListOfShape facesOf;
  TopExp::MapShapesAndAncestors(d.body().shape(), TopAbs_EDGE, TopAbs_FACE, facesOf);
  int bare = 0, astray = 0, bareEdges = 0, astrayEdges = 0;
  for (int i = 1; i <= faces.Extent(); ++i) {
    ElementKey k;
    if (!d.body().keyOf(faces(i), k)) { ++bare; continue; }
    const Resolved r = d.body().resolve(k);
    if (r.conf != Confidence::Exact || r.shapes.size() != 1 || !r.one().IsSame(faces(i))) ++astray;
  }
  for (int i = 1; i <= edges.Extent(); ++i) {
    const TopoDS_Edge e = TopoDS::Edge(edges(i));
    if (BRep_Tool::Degenerated(e)) continue;
    bool seam = false;
    const int at = facesOf.FindIndex(e);
    if (at) for (TopTools_ListOfShape::Iterator it(facesOf(at)); it.More() && !seam; it.Next()) seam = BRep_Tool::IsClosed(e, TopoDS::Face(it.Value()));
    // (So is a joint between two stretches of a long thread: smooth, undrawn, nameless.)
    seam = seam || BRep_Tool::MaxContinuity(e) == GeomAbs_CN;
    if (seam) continue;
    ElementKey k;
    if (!d.body().keyOf(e, k)) { ++bareEdges; continue; }
    const Resolved r = d.body().resolve(k);
    if (r.conf != Confidence::Exact || r.shapes.size() != 1 || !r.one().IsSame(e)) ++astrayEdges;
  }
  if (bare) out += " " + std::to_string(bare) + " faces without a name;";
  if (astray) out += " " + std::to_string(astray) + " faces whose name leads elsewhere;";
  if (bareEdges) out += " " + std::to_string(bareEdges) + " edges without a name;";
  if (astrayEdges) out += " " + std::to_string(astrayEdges) + " edges whose name leads elsewhere;";
  return out;
}

// Two boxes joined, cut and intersected at every kind of meeting: apart,
// face to face, flush along a side, overlapping, one corner in.
static void boxesEveryWay() {
  std::printf("two boxes, every way they can meet\n");
  const double a[3] = {10, 10, 10}, b[3] = {6, 8, 10};
  struct Tally { int tried = 0, wrong = 0; std::string first; };
  Tally join, cut, common;
  for (double x : {-3.0, 0.0, 4.0, 10.0, 12.0})
    for (double y : {0.0, 2.0, 6.0})
      for (double z : {0.0, 5.0, 10.0}) {
        const double at[3] = {x, y, z};
        double shared = 1;
        bool apart = false;
        for (int i = 0; i < 3; ++i) {
          const double lap = std::min(a[i], at[i] + b[i]) - std::max(0.0, at[i]);
          if (lap < -1e-9) apart = true;
          shared *= std::max(0.0, lap);
        }
        // Touching over a face (not along an edge only): two of the three overlaps real, the third nil.
        int real = 0, nil = 0;
        for (int i = 0; i < 3; ++i) {
          const double lap = std::min(a[i], at[i] + b[i]) - std::max(0.0, at[i]);
          if (lap > 1e-9) ++real; else if (std::fabs(lap) <= 1e-9) ++nil;
        }
        const bool faceToFace = !apart && shared < 1e-9 && real == 2 && nil == 1;
        const bool edgeOnly = !apart && shared < 1e-9 && !faceToFace;
        if (edgeOnly) continue;               // meeting along an edge or at a corner: not a part anyone means to make
        const std::string where = "at " + num(x) + " " + num(y) + " " + num(z);
        struct Run { Tally* t; int op; double want; int bodies; bool refused; };
        const Run runs[] = {
            {&join, 1, 1000 + 480 - shared, (shared > 1e-9 || faceToFace) ? 1 : 2, false},
            {&cut, 2, 1000 - shared, 1, false},
            {&common, 3, shared, 1, shared < 1e-9},
        };
        for (const auto& r : runs) {
          Document d;
          d.transact("a", [&] { d.addBox(a[0], a[1], a[2]); });
          const auto rep = d.transact("b", [&] { d.addBoxAt(x, y, z, b[0], b[1], b[2], r.op); });
          ++r.t->tried;
          std::string bad;
          if (r.refused) { if (rep.ok) bad = " should have been refused (nothing in common);"; }
          else if (!rep.ok) bad = " refused: " + rep.error + ";";
          else {
            if (std::fabs(vol(d) - r.want) > 1e-6) bad += " volume " + num(vol(d)) + " not " + num(r.want) + ";";
            if (solids(d) != r.bodies) bad += " " + std::to_string(solids(d)) + " bodies not " + std::to_string(r.bodies) + ";";
            bad += audit(d);
          }
          if (bad.empty()) continue;
          ++r.t->wrong;
          if (r.t->first.empty()) r.t->first = where + ":" + bad;
        }
      }
  check(join.wrong == 0, "joined, they are one sound part of the right size (" + std::to_string(join.wrong) + " of " + std::to_string(join.tried) + " are not: " + join.first + ")");
  check(cut.wrong == 0, "one cut from the other leaves the right part (" + std::to_string(cut.wrong) + " of " + std::to_string(cut.tried) + " do not: " + cut.first + ")");
  check(common.wrong == 0, "what they share is the right part, or nothing and refused (" + std::to_string(common.wrong) + " of " + std::to_string(common.tried) + " are not: " + common.first + ")");
}

// One sketch -- a plate with a hole in it -- extruded every way the Extrude
// command offers, onto a block under it.
static void extrudeEveryWay() {
  std::printf("extrude, every way\n");
  const double A = 40 * 20 - M_PI * 25, block = 60 * 40 * 10;
  int tried = 0, wrong = 0;
  std::string first;
  for (int op = 0; op < 4; ++op)
    for (int extent = 0; extent < 4; ++extent)
      for (int taper = 0; taper < 2; ++taper)
        for (int thin = 0; thin < 2; ++thin) {
          Document d; FeatureId sk = 0, pad = 0;
          d.transact("block", [&] { d.addBoxAt(0, 0, -10, 60, 40, 10, 0); });
          d.transact("sketch", [&] { sk = d.addSketch(); rectangle(*d.sketchOf(sk), 10, 10, 40, 20); d.sketchOf(sk)->addCircle(30, 20, 5); });
          const auto rep = d.transact("extrude", [&] {
            pad = d.addPadEx(sk, 6, op, extent, extent == 2 ? 4.0 : 0.0, -1);
            if (taper) d.feature(pad)->setP("taper", 5 * M_PI / 180);
            if (thin) { d.feature(pad)->setP("thin", 1); d.feature(pad)->setP("thinT", 1.5); }
          });
          ++tried;
          const std::string what = "op " + std::to_string(op) + " extent " + std::to_string(extent) + (taper ? " tapered" : "") + (thin ? " thin" : "");
          // What it should come to, where that is plain: straight sides, the whole region.
          double want = -1;
          bool nothing = false;
          // A cut drawn on top of the block and pointed up, away from it, takes
          // nothing, and is refused. (It used to be turned round and made into
          // the block: the opposite of what was on screen.)
          const bool away = op == 2 && extent == 0;
          if (!taper && !thin) {
            const double up = extent == 1 ? 3 : 6, down = extent == 1 ? 3 : extent == 2 ? 4 : 0;
            if (op == 0 && extent != 3) want = block + A * (up + down);
            if (op == 1 && extent != 3) want = block + A * up;
            if (op == 2 && !away) want = block - A * (extent == 3 ? 10 : down);
            if (op == 3) { if (extent == 0) nothing = true; else want = A * (extent == 3 ? 10 : down); }
          }
          std::string bad;
          if (away) { if (rep.ok) bad = " should have been refused (it points away from the part);"; }
          else if (nothing) { if (rep.ok) bad = " should have been refused (nothing in common);"; }
          // (A thin wall leaning five degrees on both its sides has no thickness left
          // by the far side of the block: right through, there is nothing to make.)
          else if (!rep.ok) { if (!(op == 3 && extent == 0) && !(taper && thin && extent == 3)) bad = " refused: " + rep.error + ";"; }
          else {
            if (want >= 0 && std::fabs(vol(d) - want) > 1e-4) bad += " volume " + num(vol(d)) + " not " + num(want) + ";";
            // (Cut right through, the plate's hole is left standing as a pin of its own.)
            const int bodies = op == 0 ? 2 : (op == 2 && extent == 3 && !thin) ? 2 : 1;
            if (!thin && !taper && solids(d) != bodies) bad += " " + std::to_string(solids(d)) + " bodies not " + std::to_string(bodies) + ";";
            bad += audit(d);
          }
          if (bad.empty()) continue;
          ++wrong;
          if (first.empty()) first = what + ":" + bad;
        }
  check(wrong == 0, "each of the " + std::to_string(tried) + " ways gives a sound, fully named part of the right size (" + std::to_string(wrong) + " do not: " + first + ")");
}

// The ordinary parts the "everywhere" checks are run on.
struct Part { const char* name; std::function<void(Document&)> build; };
static const std::vector<Part>& ordinaryParts() {
  static const std::vector<Part> parts = {
      {"a box with a boss, a pocket and a hole", [](Document& d) {
         FeatureId box = 0, sk = 0, sk2 = 0;
         d.transact("b", [&] { box = d.addBox(60, 40, 20); });
         d.transact("s", [&] { sk = d.addSketch(); d.setSketchPlaneOnFace(sk, boxFace(d, box, BoxFace::ZMax)); rectangle(*d.sketchOf(sk), 5, 5, 15, 15); });
         d.transact("p", [&] { d.addPad(sk, 8, 1); });
         d.transact("s2", [&] { sk2 = d.addSketch(); d.setSketchPlaneOnFace(sk2, boxFace(d, box, BoxFace::ZMax)); rectangle(*d.sketchOf(sk2), 30, 10, 20, 15); });
         d.transact("c", [&] { d.addPad(sk2, -6, 2); });
         d.transact("h", [&] { d.addCylinderOp(gp_Pnt(12, 30, -1), gp_Dir(0, 0, 1), 3, 30, 2); });
       }},
      {"an L bracket", [](Document& d) {
         d.transact("a", [&] { d.addBox(40, 30, 8); });
         d.transact("b", [&] { d.addBoxAt(0, 0, 8, 8, 30, 30, 1); });
       }},
      {"a cylinder boss on a plate", [](Document& d) {
         d.transact("a", [&] { d.addBox(40, 40, 8); });
         d.transact("b", [&] { d.addCylinderOp(gp_Pnt(20, 20, 8), gp_Dir(0, 0, 1), 8, 15, 1); });
       }},
      {"a D-shaped pad", [](Document& d) {
         FeatureId sk = 0;
         d.transact("s", [&] { sk = d.addSketch(); d.sketchOf(sk)->addLine(0, -10, 0, 10); d.sketchOf(sk)->addArc(0, 0, 10, -M_PI / 2, M_PI / 2); });
         d.transact("p", [&] { d.addPadEx(sk, 12, 0, 0, 0, -1); });
       }},
      {"a plate with a slot through it", [](Document& d) {
         FeatureId sk = 0;
         d.transact("s", [&] {
           sk = d.addSketch(); auto* s = d.sketchOf(sk);
           rectangle(*s, 0, 0, 60, 30);
           s->addLine(20, 20, 40, 20); s->addLine(40, 10, 20, 10);
           s->addArc(40, 15, 5, -M_PI / 2, M_PI / 2); s->addArc(20, 15, 5, M_PI / 2, 3 * M_PI / 2);
         });
         d.transact("p", [&] { d.addPadEx(sk, 6, 0, 0, 0, -1); });
       }},
  };
  return parts;
}

// Every edge rounded and chamfered, every flat face drafted, opened as a
// shell and drilled: refused, or right. Right is a sound part of as many
// bodies as before, no bigger than it was by more than the size of the
// change, on which every face that had a name still has it -- but for the
// face a shell was opened at.
static void everyEdgeAndFace() {
  std::printf("every edge and face of several parts\n");
  struct Tally { int tried = 0, done = 0, wrong = 0; std::string first; };
  for (const auto& m : ordinaryParts()) {
    Document base;
    m.build(base);
    if (base.body().isNull()) { check(false, std::string(m.name) + " builds"); continue; }
    std::vector<ElementKey> faces, edges;
    for (const auto& k : base.body().keys()) {
      if (base.body().resolve(k).conf != Confidence::Exact) continue;
      if (k.kind == Kind::Face) faces.push_back(k);
      if (k.kind == Kind::Edge) edges.push_back(k);
    }
    double b0[6]; bbox(base, b0);
    const int solids0 = solids(base);
    auto attempt = [&](Tally& t, const std::string& what, const ElementKey& on, const std::function<void(Document&)>& op, bool opens) {
      Document d = base;
      const Resolved target = d.body().resolve(on);
      const gp_Pnt where = target.shapes.empty() ? gp_Pnt() : centreOf(target.one());
      ++t.tried;
      const auto rep = d.transact("op", [&] { op(d); });
      if (!rep.ok) return;
      ++t.done;
      std::string bad;
      if (d.body().isNull() || !BRepCheck_Analyzer(d.body().shape()).IsValid()) bad += " not a sound solid;";
      else {
        if (solids(d) != solids0) bad += " " + std::to_string(solids(d)) + " bodies;";
        double b[6]; bbox(d, b);
        for (int i = 0; i < 3; ++i) if (b[i] < b0[i] - 5 || b[i + 3] > b0[i + 3] + 5) { bad += " grown out of all proportion;"; break; }
        int lost = 0;
        for (const auto& k : faces) {
          if (opens && k == on) continue;
          const Resolved r = d.body().resolve(k);
          if (r.conf != Confidence::Exact || r.shapes.empty()) ++lost;
        }
        if (lost) bad += " " + std::to_string(lost) + " face names lost;";
        bad += audit(d);
      }
      if (bad.empty()) return;
      ++t.wrong;
      if (t.first.empty()) t.first = what + " at " + at(where) + " z " + num(where.Z()) + ":" + bad;
    };
    Tally round, bevel, tilt, hollow, drill;
    for (const auto& e : edges) {
      attempt(round, "a round", e, [&](Document& d) { d.addFilletByKeys({e}, 1.5, false); }, false);
      attempt(bevel, "a chamfer", e, [&](Document& d) { d.addChamfer({e}, 1.5, false); }, false);
    }
    for (const auto& f : faces) {
      const Resolved r = base.body().resolve(f);
      BRepAdaptor_Surface su(TopoDS::Face(r.one()));
      if (su.GetType() != GeomAbs_Plane) continue;
      const bool level = std::fabs(su.Plane().Axis().Direction().Z()) > 0.99;
      if (!level) attempt(tilt, "a draft", f, [&](Document& d) { d.addDraft({f}, 3 * M_PI / 180, gp_Dir(0, 0, 1)); }, false);
      attempt(hollow, "a shell", f, [&](Document& d) { d.addShell({f}, -1.0); }, true);
      attempt(drill, "a hole", f, [&](Document& d) { d.addHole(f, Document::HoleType::Simple, 2, 2, 0, 0, 0, 0.5, 0.5); }, false);
    }
    const std::pair<const char*, Tally*> all[] = {{"rounds", &round}, {"chamfers", &bevel}, {"drafts", &tilt}, {"shells", &hollow}, {"holes", &drill}};
    for (const auto& [what, t] : all)
      check(t->wrong == 0, std::string("on ") + m.name + ", " + what + " are refused or right (" + std::to_string(t->done) + " of " + std::to_string(t->tried) + " made, " +
                               std::to_string(t->wrong) + " wrong: " + t->first + ")");
  }
}

// What is built on an edge or a face is still on it after the part under it
// changes size, after an undo and a redo, and after the design is saved and
// opened.
static void builtOnSurvives() {
  std::printf("what is built on an edge or a face survives\n");
  struct Sized { const char* name; std::function<void(Document&)> build; std::function<void(Document&)> resize; };
  const std::vector<Sized> parts = {
      {"a box with a boss, a pocket and a hole",
       [](Document& d) {
         FeatureId box = 0, sk = 0, sk2 = 0;
         d.transact("b", [&] { box = d.addBox(60, 40, 20); });
         d.transact("s", [&] { sk = d.addSketch(); d.setSketchPlaneOnFace(sk, boxFace(d, box, BoxFace::ZMax)); rectangle(*d.sketchOf(sk), 5, 5, 15, 15); });
         d.transact("p", [&] { d.addPad(sk, 8, 1); });
         d.transact("s2", [&] { sk2 = d.addSketch(); d.setSketchPlaneOnFace(sk2, boxFace(d, box, BoxFace::ZMax)); rectangle(*d.sketchOf(sk2), 30, 10, 20, 15); });
         d.transact("c", [&] { d.addPad(sk2, -6, 2); });
         d.transact("h", [&] { d.addCylinderOp(gp_Pnt(12, 30, -1), gp_Dir(0, 0, 1), 3, 30, 2); });
       },
       [](Document& d) { Feature* f = d.feature(d.features().front().id); f->setP("dx", 66); f->setP("dz", 23); }},
      {"an L bracket",
       [](Document& d) {
         d.transact("a", [&] { d.addBox(40, 30, 8); });
         d.transact("b", [&] { d.addBoxAt(0, 0, 8, 8, 30, 30, 1); });
       },
       [](Document& d) { Feature* f = d.feature(d.features().front().id); f->setP("dx", 46); f->setP("dz", 9); }},
      {"a D-shaped pad",
       [](Document& d) {
         FeatureId sk = 0;
         d.transact("s", [&] { sk = d.addSketch(); d.sketchOf(sk)->addLine(0, -10, 0, 10); d.sketchOf(sk)->addArc(0, 0, 10, -M_PI / 2, M_PI / 2); });
         d.transact("p", [&] { d.addPadEx(sk, 12, 0, 0, 0, -1); });
       },
       [](Document& d) { for (const auto& f : d.features()) if (f.kind == FeatureKind::Pad) { d.feature(f.id)->setP("h", 15); break; } }},
      {"a plate with a slot through it",
       [](Document& d) {
         FeatureId sk = 0;
         d.transact("s", [&] {
           sk = d.addSketch(); auto* s = d.sketchOf(sk);
           rectangle(*s, 0, 0, 60, 30);
           s->addLine(20, 20, 40, 20); s->addLine(40, 10, 20, 10);
           s->addArc(40, 15, 5, -M_PI / 2, M_PI / 2); s->addArc(20, 15, 5, M_PI / 2, 3 * M_PI / 2);
         });
         d.transact("p", [&] { d.addPadEx(sk, 6, 0, 0, 0, -1); });
       },
       [](Document& d) { for (const auto& f : d.features()) if (f.kind == FeatureKind::Pad) { d.feature(f.id)->setP("h", 8); break; } }},
  };
  auto namesOf = [](const Document& d) {
    std::vector<std::string> out;
    if (!d.body().isNull()) for (const auto& k : d.body().keys()) out.push_back(k.str());
    std::sort(out.begin(), out.end());
    return out;
  };
  int file = 0;
  for (const auto& m : parts) {
    Document base;
    m.build(base);
    // Each face and edge under the name it gives when it is picked.
    std::vector<ElementKey> faces, edges;
    {
      TopTools_IndexedMapOfShape fm, em;
      TopExp::MapShapes(base.body().shape(), TopAbs_FACE, fm);
      TopExp::MapShapes(base.body().shape(), TopAbs_EDGE, em);
      for (int i = 1; i <= fm.Extent(); ++i) {
        ElementKey k;
        if (base.body().keyOf(fm(i), k) && BRepAdaptor_Surface(TopoDS::Face(fm(i))).GetType() == GeomAbs_Plane) faces.push_back(k);
      }
      for (int i = 1; i <= em.Extent(); ++i) {
        ElementKey k;
        if (base.body().keyOf(em(i), k)) edges.push_back(k);
      }
    }
    struct Tally { int made = 0, lost = 0, undone = 0, reopened = 0; std::string first; };
    auto attempt = [&](Tally& t, const std::string& what, const std::function<void(Document&)>& op) {
      Document d = base;
      const auto made = d.transact("op", [&] { op(d); });
      if (!made.ok) return;
      ++t.made;
      const double v1 = vol(d);
      const auto names1 = namesOf(d);
      const auto grown = d.transact("resize", [&] { m.resize(d); });
      const bool held = grown.ok && grown.lostRefs == 0 && grown.ambiguousRefs == 0 && !d.body().isNull() && BRepCheck_Analyzer(d.body().shape()).IsValid();
      if (!held) { ++t.lost; if (t.first.empty()) t.first = what + ": after the resize " + (grown.ok ? "a reference is lost" : grown.error); return; }
      const double v2 = vol(d);
      const auto names2 = namesOf(d);
      d.undo();
      const bool back = std::fabs(vol(d) - v1) < 1e-6 && namesOf(d) == names1;
      d.redo();
      const bool again = std::fabs(vol(d) - v2) < 1e-6 && namesOf(d) == names2;
      if (!back || !again) { ++t.undone; if (t.first.empty()) t.first = what + ": undo/redo does not give the same part back"; }
      if (t.made % 3 == 1) {
        const std::string path = (std::filesystem::temp_directory_path() / ("facecad_review_built_" + std::to_string(file++ % 4) + ".fcad")).string();
        Document e;
        const bool ok = saveDocument(d, path).ok && loadDocument(path, e).ok && std::fabs(vol(e) - v2) < 1e-6 && namesOf(e) == names2;
        if (!ok) { ++t.reopened; if (t.first.empty()) t.first = what + ": saved and opened, it is not the same part"; }
      }
    };
    Tally round, drill, boss;
    for (const auto& e : edges) {
      const gp_Pnt c = centreOf(base.body().resolve(e).one());
      attempt(round, "a round at " + at(c) + " z " + num(c.Z()), [&](Document& d) { d.addFilletByKeys({e}, 1.0, false); });
    }
    for (const auto& f : faces) {
      const gp_Pnt c = centreOf(base.body().resolve(f).one());
      attempt(drill, "a hole at " + at(c) + " z " + num(c.Z()), [&](Document& d) { d.addHole(f, Document::HoleType::Simple, 2, 2, 0, 0, 0, 0.3, 0.3); });
    }
    // A boss sketched on each flat face, where the face has most room for
    // it: after the resize its sketch is still in the plane of that face,
    // wherever the face has gone. (Where in that plane is the sketch's own
    // business: nothing ties the circle to the face's edges.)
    int bossesMade = 0, bossesOff = 0;
    std::string firstOff;
    for (const auto& f : faces) {
      const TopoDS_Face face = TopoDS::Face(base.body().resolve(f).one());
      // The point of the face furthest from its edges, of a grid of them.
      double u0, u1, v0, v1;
      BRepTools::UVBounds(face, u0, u1, v0, v1);
      BRepAdaptor_Surface su(face);
      BRep_Builder bb;
      TopoDS_Compound rim;
      bb.MakeCompound(rim);
      for (TopExp_Explorer ex(face, TopAbs_EDGE); ex.More(); ex.Next()) bb.Add(rim, ex.Current());
      gp_Pnt best;
      double room = 0;
      for (int i = 1; i < 12; ++i)
        for (int j = 1; j < 12; ++j) {
          const gp_Pnt p = su.Value(u0 + (u1 - u0) * i / 12, v0 + (v1 - v0) * j / 12);
          if (BRepClass_FaceClassifier(face, p, 1e-7).State() != TopAbs_IN) continue;
          BRepExtrema_DistShapeShape gap(BRepBuilderAPI_MakeVertex(p).Vertex(), rim);
          if (gap.IsDone() && gap.Value() > room) { room = gap.Value(); best = p; }
        }
      if (room < 2.0) continue;
      Document d = base;
      FeatureId sk = 0;
      const auto drawn = d.transact("sketch", [&] {
        sk = d.addSketch();
        d.setSketchPlaneOnFace(sk, f);
        const gp_Pln pl = d.sketchPlane(sk);
        const gp_Vec o(pl.Location(), best);
        d.sketchOf(sk)->addCircle(o.Dot(gp_Vec(pl.Position().XDirection())), o.Dot(gp_Vec(pl.Position().YDirection())), 1.0);
      });
      const auto padded = d.transact("boss", [&] { d.addPadEx(sk, 1.5, 1, 0, 0, -1); });
      if (!drawn.ok || !padded.ok || std::fabs(vol(d) - vol(base) - M_PI * 1.5) > 1e-3) continue;   // not a clean boss to begin with
      ++bossesMade;
      const auto grown = d.transact("resize", [&] { m.resize(d); });
      const Resolved now = d.body().resolve(f);
      double off = -1;
      if (now.conf == Confidence::Exact && !now.shapes.empty()) {
        gp_Pln on;
        if (flatPlane(TopoDS::Face(now.one()), on)) off = d.sketchPlane(sk).Distance(on.Location());
      }
      const bool stands = grown.ok && grown.lostRefs == 0 && grown.ambiguousRefs == 0 && off >= 0 && off < 1e-6;
      if (!stands) {
        ++bossesOff;
        if (firstOff.empty()) firstOff = "the boss at " + at(best) + " z " + num(best.Z()) + ": " + (grown.ok ? "its sketch is " + num(off) + " off the face" : grown.error);
      }
    }
    check(bossesOff == 0 && bossesMade > 0, std::string("on ") + m.name + ", a boss sketched on any flat face stands on it after a resize (" + std::to_string(bossesMade) + " made, " +
                                                std::to_string(bossesOff) + " do not: " + firstOff + ")");
    const std::pair<const char*, Tally*> all[] = {{"a round on any edge", &round}, {"a hole on any flat face", &drill}};
    for (const auto& [what, t] : all)
      check(t->lost == 0 && t->undone == 0 && t->reopened == 0,
            std::string("on ") + m.name + ", " + what + " survives a resize, undo and redo, and a save (" + std::to_string(t->made) + " made; " +
                std::to_string(t->lost) + " lost, " + std::to_string(t->undone) + " not undone, " + std::to_string(t->reopened) + " not reopened: " + t->first + ")");
  }
}

// The sides of an L made of two boxes joined are each the side of both boxes:
// one face, two names. Whatever is done to the part, a face that is still
// there answers to both.
static void bothNamesKept() {
  std::printf("a face with two names keeps both\n");
  auto build = [](Document& d) {
    d.transact("a", [&] { d.addBox(40, 30, 8); });
    d.transact("b", [&] { d.addBoxAt(0, 0, 8, 8, 30, 30, 1); });
  };
  struct Op { const char* what; std::function<void(Document&)> run; std::vector<gp_Pnt> gone; };
  const std::vector<Op> ops = {
      {"a draft of the end face", [](Document& d) { d.addDraft({flatAt(d, 0, 40.0)}, 5 * M_PI / 180, gp_Dir(0, 0, 1)); }, {}},
      {"a draft of a doubly named side", [](Document& d) { d.addDraft({flatAt(d, 1, 0.0)}, 3 * M_PI / 180, gp_Dir(0, 0, 1)); }, {}},
      {"a round in the corner", [](Document& d) { d.addFilletByKeys({edgeAt(d, gp_Pnt(8, 15, 8))}, 4, false); }, {}},
      {"a chamfer on an outside edge", [](Document& d) { d.addChamfer({edgeAt(d, gp_Pnt(40, 15, 8))}, 2, false); }, {}},
      {"a hole in the step", [](Document& d) { d.addHole(flatAt(d, 2, 8.0), Document::HoleType::Simple, 5, 0, 0, 0, 0, 0.5, 0.5); }, {}},
      {"a hole in a doubly named side", [](Document& d) { d.addHole(flatAt(d, 1, 0.0), Document::HoleType::Simple, 3, 4, 0, 0, 0, 0.1, 0.1); }, {}},
      {"a shell open at the end", [](Document& d) { d.addShell({flatAt(d, 0, 40.0)}, -1.5); }, {gp_Pnt(40, 15, 4)}},
      {"a scale by two", [](Document& d) { d.addScale(2, 2, 2); }, {}},
      {"a stretch in X", [](Document& d) { d.addScale(1.5, 1, 1); }, {}},
      {"a thicken", [](Document& d) { d.addThicken(-1); }, {}},
      {"a move", [](Document& d) { d.addMove(5, 6, 7, false); }, {}},
      {"a split of a doubly named side", [](Document& d) { d.addSplitFaces({flatAt(d, 1, 0.0)}, ElementKey(), gp_Pnt(20, 0, 0), gp_Dir(1, 0, 0)); },
       {gp_Pnt((320 * 20 + 240 * 4) / 560.0, 0, (320 * 4 + 240 * 23) / 560.0)}},
      {"a press pull of the top", [](Document& d) { d.addOffsetFace(flatAt(d, 2, 38.0), 3); }, {}},
  };
  for (const auto& op : ops) {
    Document d;
    build(d);
    struct Was { ElementKey k; gp_Pnt c; };
    std::vector<Was> was;
    for (const auto& k : d.body().keys()) {
      if (k.kind != Kind::Face) continue;
      const Resolved r = d.body().resolve(k);
      if (r.conf == Confidence::Exact && !r.shapes.empty()) was.push_back({k, centreOf(r.one())});
    }
    const auto rep = d.transact("op", [&] { op.run(d); });
    if (!rep.ok) { check(true, std::string(op.what) + " is refused (" + rep.error + ")"); continue; }
    int lost = 0;
    std::string which;
    for (const auto& w : was) {
      bool meant = false;
      for (const auto& g : op.gone) if (g.Distance(w.c) < 0.01) meant = true;
      if (meant) continue;
      const Resolved r = d.body().resolve(w.k);
      if (r.conf == Confidence::Exact && !r.shapes.empty()) continue;
      ++lost;
      if (which.empty()) which = w.k.str() + " at " + at(w.c) + " z " + num(w.c.Z());
    }
    check(lost == 0, std::string("after ") + op.what + " every face answers to every name it had (" + std::to_string(lost) + " lost: " + which + ")");
  }
}

// One Extrude built from several prisms.
static void severalPrisms() {
  std::printf("one extrude of several prisms\n");
  for (int extent : {1, 2}) {
    Document d; FeatureId sk = 0;
    d.transact("sketch", [&] { sk = d.addSketch(); d.sketchOf(sk)->addCircle(0, 0, 5); });
    const auto rep = d.transact("extrude", [&] { d.addPadEx(sk, 50, 0, extent, extent == 2 ? 30.0 : 0.0, -1); });
    check(rep.ok && solids(d) == 1, std::string(extent == 1 ? "a symmetric" : "a two-sided") + " New Body extrude of a circle is one body (" + std::to_string(solids(d)) + ")");
  }
  {
    Document d; FeatureId box = 0, sk = 0;
    d.transact("box", [&] { box = d.addBox(60, 30, 20); });
    d.transact("sketch", [&] {
      sk = d.addSketch(); d.setSketchPlaneOnFace(sk, boxFace(d, box, BoxFace::ZMax));
      d.sketchOf(sk)->addCircle(15, 15, 5); d.sketchOf(sk)->addCircle(45, 15, 5);
    });
    d.transact("join", [&] { d.addPadEx(sk, 5, 1, 0, 0, -1); });
    int named = 0;
    for (double x : {15.0, 45.0}) {
      const TopoDS_Face top = faceCentredAt(d, gp_Pnt(x, 15, 25));
      ElementKey k;
      if (!top.IsNull() && d.body().keyOf(top, k)) ++named;
    }
    check(named == 2, "both bosses of one Join of two circles have named tops (" + std::to_string(named) + ")");
  }
  {
    Document d; FeatureId box = 0, sk = 0;
    d.transact("box", [&] { box = d.addBox(60, 30, 20); });
    d.transact("sketch", [&] {
      sk = d.addSketch(); d.setSketchPlaneOnFace(sk, boxFace(d, box, BoxFace::ZMax));
      d.sketchOf(sk)->addCircle(15, 15, 5); d.sketchOf(sk)->addCircle(45, 15, 5);
    });
    d.transact("cut", [&] { d.addPadEx(sk, -5, 2, 0, 0, -1); });
    int named = 0;
    for (double x : {15.0, 45.0}) {
      const TopoDS_Face floor = faceCentredAt(d, gp_Pnt(x, 15, 15));
      ElementKey k;
      if (!floor.IsNull() && d.body().keyOf(floor, k)) ++named;
    }
    check(named == 2, "both pockets of one Cut of two circles have named floors (" + std::to_string(named) + ")");
  }
  {
    Document d; FeatureId sk = 0;
    d.transact("sketch", [&] { sk = d.addSketch(); d.sketchOf(sk)->addCircle(15, 15, 5); d.sketchOf(sk)->addCircle(45, 15, 5); });
    d.transact("new bodies", [&] { d.addPadEx(sk, 10, 0, 0, 0, -1); });
    double where[2] = {-1, -1};
    int i = 0;
    for (double x : {15.0, 45.0}) {
      const TopoDS_Face top = faceCentredAt(d, gp_Pnt(x, 15, 10));
      ElementKey k;
      if (!top.IsNull() && d.body().keyOf(top, k)) {
        const Resolved r = d.body().resolve(k);
        if (r.conf == Confidence::Exact && r.shapes.size() == 1) where[i] = centreOf(r.one()).X();
      }
      ++i;
    }
    check(std::fabs(where[0] - 15) < 1e-6 && std::fabs(where[1] - 45) < 1e-6,
          "the tops of two bodies made by one extrude have a name each (" + num(where[0]) + ", " + num(where[1]) + ")");
  }
}

// Curves that close nothing change nothing.
static void openCurves() {
  std::printf("curves that close nothing change nothing\n");
  struct Case { const char* what; std::function<void(sketch::Sketch&)> extra; double area; };
  const std::vector<Case> cases = {
      {"nothing else", [](sketch::Sketch&) {}, 800},
      {"a free line inside", [](sketch::Sketch& s) { s.addLine(5, 5, 15, 10); }, 800},
      {"a line running in from its side", [](sketch::Sketch& s) { s.addLine(0, 10, 10, 10); }, 800},
      {"a centre mark of two crossing lines", [](sketch::Sketch& s) { s.addLine(15, 5, 25, 15); s.addLine(15, 15, 25, 5); }, 800},
      {"a free arc inside", [](sketch::Sketch& s) { s.addArc(20, 10, 5, 0, M_PI); }, 800},
      {"two joined lines inside", [](sketch::Sketch& s) { s.addLine(10, 5, 20, 15); s.addLine(20, 15, 30, 5); }, 800},
      {"a hole and a line from the side to it", [](sketch::Sketch& s) { s.addCircle(20, 10, 5); s.addLine(0, 10, 15, 10); }, 800 - M_PI * 25},
      {"a hole and a crosshair through it", [](sketch::Sketch& s) { s.addCircle(20, 10, 5); s.addLine(12, 10, 28, 10); s.addLine(20, 2, 20, 18); }, 800 - M_PI * 25},
  };
  for (const auto& c : cases) {
    Document d; FeatureId sk = 0;
    d.transact("sketch", [&] { sk = d.addSketch(); rectangle(*d.sketchOf(sk), 0, 0, 40, 20); c.extra(*d.sketchOf(sk)); });
    int openInner = 0;
    for (const auto& p : profilesOf(*d.sketchOf(sk))) for (const auto& w : p.inner) if (!BRep_Tool::IsClosed(w)) ++openInner;
    const auto rep = d.transact("extrude", [&] { d.addPadEx(sk, 2, 1, 0, 0, -1); });
    check(rep.ok && std::fabs(vol(d) - 2 * c.area) < 1e-3 && openInner == 0,
          std::string("a rectangle with ") + c.what + " extrudes as the rectangle (" + num(vol(d)) + " of " + num(2 * c.area) + ", open loops " + std::to_string(openInner) + " " + rep.error + ")");
  }
  {
    Document d; FeatureId sk = 0;
    d.transact("sketch", [&] { sk = d.addSketch(); rectangle(*d.sketchOf(sk), 0, 0, 40, 20); d.sketchOf(sk)->addCircle(20, 10, 5); });
    d.transact("extrude", [&] { d.addPadEx(sk, 2, 1, 0, 0, -1); });
    const double want = (800 - M_PI * 25) * 2;
    const auto rep = d.transact("line", [&] { d.sketchOf(sk)->addLine(0, 10, 40, 10); });
    check(rep.ok && std::fabs(vol(d) - want) < 1e-3, "a line drawn across a plate, through its hole, does not fill the hole in (" + num(vol(d)) + " of " + num(want) + ")");
  }
}

// Awkward drawings: tiny, doubled, touching, lying on one another.
static void awkwardSketches() {
  std::printf("awkward sketches\n");
  struct Case { const char* what; std::function<void(sketch::Sketch&)> extra; };
  const std::vector<Case> cases = {
      {"a 5e-7 long line elsewhere", [](sketch::Sketch& s) { s.addLine(60, 60, 60 + 5e-7, 60); }},
      {"a 2e-7 long line on a corner", [](sketch::Sketch& s) { s.addLine(0, 0, 2e-7, 0); }},
      {"a 5e-7 long line on a side", [](sketch::Sketch& s) { s.addLine(20, 0, 20 + 5e-7, 0); }},
      {"a circle of radius 5e-7 inside", [](sketch::Sketch& s) { s.addCircle(20, 10, 5e-7); }},
      {"an arc of zero sweep", [](sketch::Sketch& s) { s.addArc(60, 60, 5, 1, 1); }},
      {"an arc of a full turn", [](sketch::Sketch& s) { s.addArc(60, 60, 5, 0, 2 * M_PI); }},
      {"a line drawn over a side", [](sketch::Sketch& s) { s.addLine(0, 0, 40, 0); }},
      {"a line drawn over a side, the other way", [](sketch::Sketch& s) { s.addLine(40, 0, 0, 0); }},
      {"a line drawn over part of a side", [](sketch::Sketch& s) { s.addLine(10, 0, 30, 0); }},
      {"a line drawn over a side and beyond", [](sketch::Sketch& s) { s.addLine(-10, 0, 50, 0); }},
      {"a line 5e-7 off a side", [](sketch::Sketch& s) { s.addLine(0, 5e-7, 40, 5e-7); }},
      {"a line 2e-6 off a side", [](sketch::Sketch& s) { s.addLine(0, 2e-6, 40, 2e-6); }},
      {"a circle tangent to two sides", [](sketch::Sketch& s) { s.addCircle(5, 5, 5); }},
      {"a circle through two corners", [](sketch::Sketch& s) { s.addCircle(20, 0, 20); }},
      {"a circle round the whole of it", [](sketch::Sketch& s) { s.addCircle(20, 10, std::hypot(20.0, 10.0)); }},
      {"a circle tangent to top and bottom", [](sketch::Sketch& s) { s.addCircle(20, 10, 10); }},
      {"two identical circles inside", [](sketch::Sketch& s) { s.addCircle(20, 10, 5); s.addCircle(20, 10, 5); }},
      {"an arc lying on a circle", [](sketch::Sketch& s) { s.addCircle(20, 10, 5); s.addArc(20, 10, 5, 0, M_PI); }},
      {"two arcs making a circle", [](sketch::Sketch& s) { s.addArc(20, 10, 5, 0, M_PI); s.addArc(20, 10, 5, M_PI, 2 * M_PI); }},
      {"circles tangent in a chain", [](sketch::Sketch& s) { for (int i = 0; i < 6; ++i) s.addCircle(5 + 6 * i, 10, 3); }},
      {"a spline doubling back on itself", [](sketch::Sketch& s) { s.addSpline({{5, 5}, {35, 5}, {5, 5}, {35, 5}}); }},
      {"a spline lying on a side", [](sketch::Sketch& s) { s.addSpline({{0, 0}, {10, 0}, {30, 0}, {40, 0}}); }},
      {"forty lines through one point", [](sketch::Sketch& s) {
         for (int i = 0; i < 40; ++i) { const double a = M_PI * i / 40; s.addLine(20 - 30 * std::cos(a), 10 - 30 * std::sin(a), 20 + 30 * std::cos(a), 10 + 30 * std::sin(a)); } }},
      {"a circle a kilometre across", [](sketch::Sketch& s) { s.addCircle(0, 0, 1e6); }},
  };
  int failed = 0;
  std::string which;
  for (const auto& c : cases) {
    Document d; FeatureId sk = 0;
    d.transact("s", [&] { sk = d.addSketch(); rectangle(*d.sketchOf(sk), 0, 0, 40, 20); c.extra(*d.sketchOf(sk)); });
    const auto profs = profilesOf(*d.sketchOf(sk));
    const auto rep = d.transact("pad", [&] { d.addPadEx(sk, 2, 1, 0, 0, -1); });
    const bool ok = !profs.empty() && rep.ok && !d.body().isNull() && BRepCheck_Analyzer(d.body().shape()).IsValid() && vol(d) > 1;
    if (!ok) { ++failed; which += std::string(which.empty() ? "" : "; ") + c.what + (rep.error.empty() ? "" : " (" + rep.error + ")"); }
  }
  check(failed == 0, "a rectangle with something awkward beside it still extrudes (" + std::to_string(failed) + " of " + std::to_string(cases.size()) + " do not: " + which + ")");

  // Random drawings on a coarse grid, so that curves meet, touch and lie on
  // each other all the time: regions come back, each one a sound face with
  // closed loops, and the same again when asked twice.
  std::uint64_t seed = 99;
  auto next = [&] { seed = seed * 6364136223846793005ull + 1442695040888963407ull; return double((seed >> 11) & 0xFFFFFFFFFFFFFull) / double(0x10000000000000ull); };
  int bad = 0, regions = 0;
  for (int it = 0; it < 400; ++it) {
    sketch::Sketch s;
    const int n = 2 + int(next() * 8);
    for (int i = 0; i < n; ++i) {
      auto q = [&] { return std::round(next() * 8) * 5.0; };
      const double t = next();
      if (t < 0.45) { const double x1 = q(), y1 = q(), x2 = q(), y2 = q(); if (x1 != x2 || y1 != y2) s.addLine(x1, y1, x2, y2); }
      else if (t < 0.7) { const double x = q(), y = q(); s.addCircle(x, y, (1 + int(next() * 4)) * 5.0); }
      else if (t < 0.9) { const double x = q(), y = q(), r = (1 + int(next() * 4)) * 5.0, a0 = int(next() * 4) * M_PI / 2; s.addArc(x, y, r, a0, a0 + int(1 + next() * 3) * M_PI / 2); }
      else { const double x = q(), y = q(), fx = q() + 0.5, fy = q(); s.addEllipse(x, y, fx, fy, (1 + int(next() * 2)) * 5.0); }
    }
    const auto ps = profilesOf(s);
    regions += int(ps.size());
    for (const auto& p : ps) {
      bool ok = false;
      const TopoDS_Face f = profileToFace(p, ok);
      bool sound = ok && !f.IsNull() && BRepCheck_Analyzer(f).IsValid() && areaOf(f) > 0 && p.depth >= 0;
      for (const auto& w : p.inner) if (!BRep_Tool::IsClosed(w)) sound = false;
      if (!sound) { ++bad; break; }
    }
    if (profilesOf(s).size() != ps.size()) ++bad;
  }
  check(bad == 0 && regions > 400, "four hundred random drawings give sound regions (" + std::to_string(regions) + " regions, " + std::to_string(bad) + " drawings with a bad one)");
}

// A picked region stays the region that was picked.
static void pickedRegions() {
  std::printf("a picked region stays the one picked\n");
  {
    Document d; FeatureId sk = 0;
    d.transact("sketch", [&] {
      sk = d.addSketch(); auto* s = d.sketchOf(sk);
      rectangle(*s, 0, 0, 90, 30);
      s->addLine(30, 0, 30, 30);
      s->addLine(60, 0, 60, 30);
    });
    const auto profs = profilesOf(*d.sketchOf(sk));
    int left = -1;
    for (int i = 0; i < int(profs.size()); ++i) if (std::fabs(centreOfRegion(profs[std::size_t(i)]).X() - 15) < 1e-6) left = i;
    d.transact("extrude the left strip", [&] { d.addPadEx(sk, 10, 0, 0, 0, left); });
    const auto rep = d.transact("hole", [&] { d.sketchOf(sk)->addCircle(15, 15, 5); });
    double b[6]; bbox(d, b);
    const double want = (900 - M_PI * 25) * 10;
    check(left >= 0 && rep.ok && std::fabs(vol(d) - want) < 1e-3 && std::fabs(b[3] - 30) < 1e-6,
          "the left of three strips, given a hole, is still the left strip alone (" + num(vol(d)) + " of " + num(want) + ", to x " + num(b[3]) + ")");
  }
  {
    Document d; FeatureId sk = 0, rv = 0;
    d.transact("sketch", [&] { sk = d.addSketch(); rectangle(*d.sketchOf(sk), 10, 0, 10, 10); rectangle(*d.sketchOf(sk), 40, 0, 10, 10); });
    const auto profs = profilesOf(*d.sketchOf(sk));
    int b = -1;
    for (int i = 0; i < int(profs.size()); ++i) if (std::fabs(centreOfRegion(profs[std::size_t(i)]).X() - 45) < 1e-6) b = i;
    d.transact("revolve B", [&] { rv = d.addRevolve(sk, gp_Pnt(0, 0, 0), gp_Dir(0, 1, 0), 2 * M_PI, 0); d.feature(rv)->setP("profile", b); });
    double q0[6]; bbox(d, q0);
    const auto rep = d.transact("line", [&] { d.sketchOf(sk)->addLine(10, 5, 50, 5); });
    double q[6]; bbox(d, q);
    check(b >= 0 && std::fabs(q0[3] - 50) < 1e-6 && rep.ok && std::fabs(q[3] - 50) < 1e-6,
          "a revolve of the outer of two squares is still of that square after a line is drawn across both (radius " + num(q0[3]) + " -> " + num(q[3]) + ")");
  }
  {
    auto draw = [](sketch::Sketch& s) { s.addCircle(0, 0, 10); s.addEllipse(0, 0, std::sqrt(16.0 * 16 - 36.0), 0, 6); };
    sketch::Sketch probe; draw(probe); probe.solve();
    const auto profs = profilesOf(probe);
    int leftTip = -1;
    for (int i = 0; i < int(profs.size()); ++i) if (centreOfRegion(profs[std::size_t(i)]).X() < -10) leftTip = i;
    Document d; FeatureId sk = 0, pad = 0;
    d.transact("sketch", [&] { sk = d.addSketch(); draw(*d.sketchOf(sk)); });
    d.transact("extrude the left tip", [&] { pad = d.addPadEx(sk, 5, 0, 0, 0, leftTip); });
    double b0[6]; bbox(d, b0);
    d.transact("taller", [&] { d.feature(pad)->setP("h", 6); });
    double b1[6]; bbox(d, b1);
    check(leftTip >= 0 && b0[3] < 0 && std::fabs(b1[0] - b0[0]) < 1e-6 && std::fabs(b1[3] - b0[3]) < 1e-6,
          "the left tip of an ellipse across a circle is still the left tip after a rebuild (x " + num(b0[0]) + ".." + num(b0[3]) + " -> " + num(b1[0]) + ".." + num(b1[3]) + ")");
  }
}

// Draft of a face that rounds run off tilts that face alone.
static void draftBesideRounds() {
  std::printf("draft beside rounds\n");
  const double a = 5 * M_PI / 180;
  auto leanOf = [](const Document& d, const ElementKey& k) {
    const Resolved r = d.body().resolve(k);
    if (r.shapes.empty()) return -1.0;
    BRepAdaptor_Surface s(TopoDS::Face(r.one()));
    if (s.GetType() != GeomAbs_Plane) return -2.0;
    return std::asin(std::fabs(s.Plane().Axis().Direction().Z())) * 180 / M_PI;
  };
  Document A;
  A.transact("box", [&] { A.addBox(40, 30, 20); });
  const ElementKey wall0 = flatAt(A, 1, 0.0), wall30 = flatAt(A, 1, 30.0);
  A.transact("rounds", [&] { A.addFilletByKeys({edgeAt(A, gp_Pnt(40, 0, 10)), edgeAt(A, gp_Pnt(40, 30, 10))}, 4, false); });
  const double v0 = vol(A);
  const auto rep = A.transact("draft", [&] { A.addDraft({flatAt(A, 0, 40.0)}, a, gp_Dir(0, 0, 1)); });
  Document B;
  B.transact("box", [&] { B.addBox(40, 30, 20); });
  B.transact("draft", [&] { B.addDraft({flatAt(B, 0, 40.0)}, a, gp_Dir(0, 0, 1)); });
  const double xm = 40 - 10 * std::tan(a);
  const auto repB = B.transact("rounds", [&] { B.addFilletByKeys({edgeAt(B, gp_Pnt(xm, 0, 10)), edgeAt(B, gp_Pnt(xm, 30, 10))}, 4, false); });
  check(!rep.ok || (leanOf(A, wall0) < 0.01 && leanOf(A, wall30) < 0.01),
        "a draft of the face between two rounds leaves the walls beyond them upright (lean " + num(leanOf(A, wall0)) + ", " + num(leanOf(A, wall30)) + " " + rep.error + ")");
  check(rep.ok && repB.ok && std::fabs((v0 - vol(A)) - (v0 - vol(B))) < 0.02 * (v0 - vol(B)),
        "and takes off what the same draft before the rounds would (" + num(v0 - vol(A)) + " against " + num(v0 - vol(B)) + " " + rep.error + ")");
}

// Thicken, Split and Thread.
static void thickenSplitThread() {
  std::printf("thicken, split, thread\n");
  for (double t : {2.0, -2.0}) {
    Document d; FeatureId box = 0;
    d.transact("box", [&] { box = d.addBox(40, 30, 20); });
    const ElementKey top = boxFace(d, box, BoxFace::ZMax);
    const auto rep = d.transact("thicken", [&] { d.addThicken(t); });
    TopTools_IndexedMapOfShape faces, edges;
    TopExp::MapShapes(d.body().shape(), TopAbs_FACE, faces);
    TopExp::MapShapes(d.body().shape(), TopAbs_EDGE, edges);
    int unnamedFaces = 0, unnamedEdges = 0;
    ElementKey k;
    for (int i = 1; i <= faces.Extent(); ++i) if (!d.body().keyOf(faces(i), k)) ++unnamedFaces;
    for (int i = 1; i <= edges.Extent(); ++i) if (!BRep_Tool::Degenerated(TopoDS::Edge(edges(i))) && !d.body().keyOf(edges(i), k)) ++unnamedEdges;
    check(rep.ok && unnamedFaces == 0 && unnamedEdges == 0 && d.body().resolve(top).conf == Confidence::Exact,
          "a box thickened by " + num(t) + " keeps the names of its faces (" + std::to_string(unnamedFaces) + " faces, " + std::to_string(unnamedEdges) + " edges without)");
    const auto hole = d.transact("hole", [&] { d.addHole(top, Document::HoleType::Simple, 6, 5, 0, 0, 0, 0.5, 0.5); });
    check(hole.ok, "and its top can be drilled (" + hole.error + ")");

    Document e; FeatureId b2 = 0, sk = 0;
    e.transact("box", [&] { b2 = e.addBox(40, 30, 20); });
    e.transact("sketch", [&] { sk = e.addSketch(); e.setSketchPlaneOnFace(sk, boxFace(e, b2, BoxFace::ZMax)); rectangle(*e.sketchOf(sk), 10, 10, 10, 10); });
    e.transact("pad", [&] { e.addPad(sk, 5, 1); });
    e.transact("roll back", [&] { e.setMarker(1); });
    e.transact("thicken", [&] { e.addThicken(t); });
    const auto fwd = e.transact("roll forward", [&] { e.setMarker(0); });
    double q[6]; bbox(e, q);
    check(fwd.ok && std::fabs(q[5] - (25 + t)) < 1e-3, "a pad on the top follows the top when a Thicken goes in before it (" + num(q[5]) + " tall, want " + num(25 + t) + " " + fwd.error + ")");
  }
  {
    Document d; FeatureId box = 0;
    d.transact("box", [&] { box = d.addBox(40, 30, 20); });
    d.transact("split", [&] { d.addSplitBody(gp_Pnt(25, 0, 0), gp_Dir(1, 0, 0), true); });
    auto midX = [](const TopoDS_Shape& s) { Bnd_Box bb; BRepBndLib::Add(s, bb); double q[6]; bb.Get(q[0], q[1], q[2], q[3], q[4], q[5]); return 0.5 * (q[0] + q[3]); };
    int right = 0, total = 0;
    ElementKey leftKey;
    for (TopExp_Explorer s(d.body().shape(), TopAbs_SOLID); s.More(); s.Next())
      for (TopExp_Explorer f(s.Current(), TopAbs_FACE); f.More(); f.Next()) {
        if (centreOf(f.Current()).Distance(gp_Pnt(25, 15, 10)) > 1e-6) continue;
        ++total;
        ElementKey k;
        if (!d.body().keyOf(f.Current(), k)) continue;
        const Resolved r = d.body().resolve(k);
        if (r.conf != Confidence::Exact || r.shapes.size() != 1) continue;
        double owner = -1;
        for (TopExp_Explorer s2(d.body().shape(), TopAbs_SOLID); s2.More(); s2.Next())
          for (TopExp_Explorer f2(s2.Current(), TopAbs_FACE); f2.More(); f2.Next()) if (f2.Current().IsSame(r.one())) owner = midX(s2.Current());
        if (std::fabs(owner - midX(s.Current())) < 1e-6) ++right;
        if (midX(s.Current()) < 20) leftKey = k;
      }
    check(total == 2 && right == 2, "the two faces a Split Body makes have a name each, leading to its own half (" + std::to_string(right) + " of " + std::to_string(total) + ")");
    if (leftKey.feature) {
      const auto rep = d.transact("press pull", [&] { d.addOffsetFace(leftKey, 5); });
      double lo = 1e9, hi = -1e9;
      for (const auto& b : d.bodies()) {
        Bnd_Box bb; BRepBndLib::Add(b.shape, bb); double q[6]; bb.Get(q[0], q[1], q[2], q[3], q[4], q[5]);
        if (q[0] < 1) { lo = q[0]; hi = q[3]; }
      }
      check(rep.ok && std::fabs(hi - 30) < 1e-4, "a pull on the left half's cut face grows the left half (to x " + num(hi) + " " + rep.error + ")");
      if (rep.ok) d.undo();
      d.transact("taller", [&] { d.feature(box)->setP("dz", 25); });
      check(d.body().resolve(leftKey).conf == Confidence::Exact, "and that face keeps its name when the box is made taller");
      (void)lo;
    }
  }
  {
    // +1 when the helical edges rise counter-clockwise seen from +Z.
    auto handOf = [](const TopoDS_Shape& s, double R) {
      int votes = 0;
      for (TopExp_Explorer x(s, TopAbs_EDGE); x.More(); x.Next()) {
        BRepAdaptor_Curve c(TopoDS::Edge(x.Current()));
        if (c.GetType() == GeomAbs_Line || c.GetType() == GeomAbs_Circle) continue;
        const double a = c.FirstParameter(), b = c.LastParameter();
        const gp_Pnt p0 = c.Value(a + 0.40 * (b - a)), p1 = c.Value(a + 0.42 * (b - a));
        if (std::hypot(p0.X(), p0.Y()) < 0.5 * R) continue;
        double dth = std::atan2(p1.Y(), p1.X()) - std::atan2(p0.Y(), p0.X());
        while (dth > M_PI) dth -= 2 * M_PI;
        while (dth < -M_PI) dth += 2 * M_PI;
        const double dz = p1.Z() - p0.Z();
        if (std::fabs(dth) < 1e-6 || std::fabs(dz) < 1e-9) continue;
        votes += (dth * dz > 0) ? 1 : -1;
      }
      return votes > 0 ? 1 : votes < 0 ? -1 : 0;
    };
    int hand[2] = {0, 0};
    for (int right : {1, 0}) {
      Document d;
      d.transact("bolt", [&] { d.addCylinderOp(gp_Pnt(), gp_Dir(0, 0, 1), 5, 30, 0); });
      ElementKey wall;
      for (const auto& k : d.body().keys()) {
        if (k.kind != Kind::Face) continue;
        const Resolved r = d.body().resolve(k);
        if (!r.shapes.empty() && BRepAdaptor_Surface(TopoDS::Face(r.one())).GetType() == GeomAbs_Cylinder) wall = k;
      }
      const auto rep = d.transact("thread", [&] { d.addThread(wall, 1.5, 20, right != 0, true, "custom"); });
      hand[right] = rep.ok ? handOf(d.body().shape(), 5) : 0;
    }
    check(hand[1] == 1 && hand[0] == -1, "a right-hand thread winds right and a left-hand one left (" + std::to_string(hand[1]) + ", " + std::to_string(hand[0]) + ")");
  }
}

// A cut through both walls of a hollow part.
static void cutThroughHollow() {
  std::printf("a cut through both walls of a tube\n");
  for (int asHole = 0; asHole < 2; ++asHole)
    for (double z : {30.0, 0.0}) {
      Document d; FeatureId box = 0, sk = 0, cutf = 0;
      d.transact("box", [&] { box = d.addBox(40, 30, 30); });
      d.transact("tube", [&] { d.addShell({flatAt(d, 1, 0.0), flatAt(d, 1, 30.0)}, -3); });
      if (!asHole) {
        d.transact("sketch", [&] {
          sk = d.addSketch(); d.setSketchPlaneOnFace(sk, boxFace(d, box, BoxFace::ZMax));
          const gp_Pln pl = d.sketchPlane(sk);
          const gp_Vec o(pl.Location(), gp_Pnt(20, 15, 30));
          d.sketchOf(sk)->addCircle(o.Dot(gp_Vec(pl.Position().XDirection())), o.Dot(gp_Vec(pl.Position().YDirection())), 3);
        });
        d.transact("cut", [&] { cutf = d.addPadEx(sk, 10, 2, 3, 0, -1); });
      } else {
        d.transact("hole", [&] { cutf = d.addHole(boxFace(d, box, BoxFace::ZMax), Document::HoleType::Simple, 6, 0, 0, 0, 0, 0.5, 0.5); });
      }
      const std::string what = std::string(asHole ? "a Hole" : "an extrude-cut") + " through a tube, chamfered at z " + num(z);
      const ElementKey rim = edgeAt(d, gp_Pnt(20, 15, z));
      auto rep = d.transact("chamfer", [&] { d.addChamfer({rim}, 1, false); });
      check(rep.ok, what + ": the rim takes a chamfer (" + rep.error + ")");
      if (!rep.ok) continue;
      if (!asHole) rep = d.transact("move", [&] { auto* s = d.sketchOf(sk); s->transformEntities({s->entities().front().id}, 0, 0, 0, 1, 1, 0); });
      else rep = d.transact("move", [&] { d.feature(cutf)->setP("u", 0.525); });
      check(rep.ok, what + ": moved 1 mm, the chamfer goes with it (" + rep.error + ")");
    }
}

// The side of a cone is its side and each end is that end, however wide the
// cone: every face has a name of its own.
static void coneFaces() {
  std::printf("the faces of a cone\n");
  struct Cone { double r1, r2, h; };
  for (const Cone& c : {Cone{15, 0, 30}, Cone{10, 5, 5}, Cone{20, 0, 10}, Cone{10, 4, 10.3923}, Cone{4, 12, 6}}) {
    Document d; FeatureId id = 0;
    d.transact("cone", [&] { id = d.addCone(gp_Pnt(0, 0, 0), c.r1, c.r2, c.h, 0); });
    int faces = 0, sides = 0;
    bool sideIsSide = true;
    std::vector<std::string> names;
    for (TopExp_Explorer f(d.body().shape(), TopAbs_FACE); f.More(); f.Next()) {
      ++faces;
      ElementKey k;
      const bool has = d.body().keyOf(f.Current(), k);
      names.push_back(has ? k.str() : "-");
      const bool cone = BRepAdaptor_Surface(TopoDS::Face(f.Current())).GetType() == GeomAbs_Cone;
      if (cone) { ++sides; sideIsSide = has && k.feature == id && k.prov == Provenance::Primitive && k.seed == std::uint64_t(CylFace::Lateral); }
      else if (has && k.seed == std::uint64_t(CylFace::Lateral)) sideIsSide = false;
    }
    std::sort(names.begin(), names.end());
    const bool distinct = std::adjacent_find(names.begin(), names.end()) == names.end();
    check(sides == 1 && sideIsSide && distinct && audit(d).empty(),
          "a cone " + num(c.r1) + " to " + num(c.r2) + " over " + num(c.h) + ": its side is named the side, and each of its " + std::to_string(faces) +
              " faces has a name of its own (" + audit(d) + ")");
  }
}

// A pattern along a path that doubles back turns its copies with the path
// all the way: the one on the return leg faces the other way.
static void patternRoundAU() {
  std::printf("a pattern along a path that doubles back\n");
  Document d; FeatureId sk = 0;
  d.transact("body", [&] { d.addBoxAt(0, -1, 0, 6, 2, 2, 0); });
  d.transact("path", [&] {
    sk = d.addSketch();
    auto* s = d.sketchOf(sk);
    s->addLine(0, 0, 40, 0);
    s->addArc(40, 10, 10, -M_PI / 2, M_PI / 2);
    s->addLine(40, 20, 0, 20);
  });
  Document::PatternSpec sp;
  sp.type = 2; sp.mode = 0; sp.count = 3; sp.fit = true; sp.align = true; sp.pathSketch = sk;
  const auto rep = d.transact("pattern", [&] { d.addPattern(sp); });
  double b[6] = {0, 0, 0, 0, 0, 0};
  if (rep.ok) bbox(d, b);
  // The body lies along the path from its start, 6 long. Turned half round
  // at the far end it lies back along the return leg: from x = 0 to x = -6.
  check(rep.ok && solids(d) == 3 && std::fabs(b[0] + 6) < 1e-6 && std::fabs(b[4] - 21) < 1e-6,
        "the copy at the end of a U is turned half round with the path (x from " + num(b[0]) + ", y to " + num(b[4]) + ", " + std::to_string(solids(d)) + " bodies " + rep.error + ")");
}

// A full round on the top of a thin wall spans the wall the narrow way.
static void fullRoundNarrowWay() {
  std::printf("a full round on a thin wall\n");
  for (int turned = 0; turned < 2; ++turned) {
    Document d;
    d.transact("plate", [&] { d.addBox(60, 60, 5); });
    d.transact("wall", [&] { turned ? d.addBoxAt(28, 10, 5, 3, 40, 20, 1) : d.addBoxAt(10, 28, 5, 40, 3, 20, 1); });
    const ElementKey top = faceCentredKey(d, turned ? gp_Pnt(29.5, 30, 25) : gp_Pnt(30, 29.5, 25));
    const auto rep = d.transact("round", [&] { d.addFilletEx({top}, 3, 1, 1, false); });
    check(rep.ok && axisOfRadius(d, 1.5 * 0.999).X() > -900, std::string("the top of a wall 3 thick and 40 long") + (turned ? ", lying the other way," : "") +
                                                                 " takes a full round of 1.5 (" + rep.error + ")");
  }
}

// An unequal chamfer round a picked face measures its first distance on that
// face, all the way round.
static void chamferRoundAFace() {
  std::printf("an unequal chamfer round a face\n");
  for (BoxFace which : {BoxFace::ZMax, BoxFace::XMax, BoxFace::YMin}) {
    Document d; FeatureId box = 0;
    d.transact("box", [&] { box = d.addBox(40, 30, 20); });
    const ElementKey face = boxFace(d, box, which);
    const double before = areaOf(d.body().resolve(face).one());
    const double w = which == BoxFace::ZMax ? 40 : which == BoxFace::XMax ? 30 : 40, h = which == BoxFace::ZMax ? 30 : 20;
    const auto rep = d.transact("chamfer", [&] { d.addChamferEx({face}, 1, 2, 6, 0, false, true); });
    const Resolved r = d.body().resolve(face);
    const double after = r.conf == Confidence::Exact ? areaOf(r.one()) : -1;
    // 2 comes off the picked face along every edge, 6 off each neighbour.
    check(rep.ok && std::fabs(after - (w - 4) * (h - 4)) < 1e-6,
          "a 2 by 6 chamfer round a " + num(w) + " by " + num(h) + " face takes 2 off that face on every side (" + num(before) + " to " + num(after) + " " + rep.error + ")");
  }
}

// A tool that lies wholly inside the body: cut, it leaves a hollow of the
// right size; intersected, it leaves the tool; and the answer is the same
// every time.
static void toolWhollyInside() {
  std::printf("a tool wholly inside the body\n");
  const double ball = 4.0 / 3 * M_PI * 125;
  for (int op = 2; op <= 3; ++op)
    for (int again = 0; again < 3; ++again) {
      Document d;
      d.transact("box", [&] { d.addBox(40, 40, 30); });
      const auto rep = d.transact("ball", [&] { d.addSphere(gp_Pnt(20, 20, 15), 5, op); });
      const double want = op == 2 ? 48000 - ball : ball;
      check(rep.ok && solids(d) == 1 && std::fabs(vol(d) - want) < 1e-3 * want,
            std::string("a ball of 5 in the middle of a block, ") + (op == 2 ? "cut out" : "intersected") + ": " + num(want) + " (" + num(vol(d)) + " " + rep.error + ")");
    }
}

// A split by a plane given as a direction and a distance cuts the body with
// that plane wherever the body stands. (The cutter was laid out round the
// plane's origin, which is on the axis through the model's origin: a part off
// to one side was cut by the cutter's side as well, or missed.)
static void splitAwayFromOrigin() {
  std::printf("a split of a body that stands away from the origin\n");
  auto each = [](const Document& d) {
    std::vector<double> v;
    if (d.body().isNull()) return v;
    for (TopExp_Explorer s(d.body().shape(), TopAbs_SOLID); s.More(); s.Next()) {
      GProp_GProps g; BRepGProp::VolumeProperties(s.Current(), g); v.push_back(g.Mass());
    }
    std::sort(v.begin(), v.end());
    return v;
  };
  for (double x : {0.0, 30.0, 100.0, -200.0}) {
    const std::string where = "a 20 cube standing at x = " + num(x);
    {
      Document d;
      d.transact("box", [&] { d.addBoxAt(x, 5, 0, 20, 20, 20, 0); });
      const auto rep = d.transact("split", [&] { d.addSplitBody(gp_Pnt(0, 0, 8), gp_Dir(0, 0, 1), true); });
      const auto v = each(d);
      check(rep.ok && v.size() == 2 && std::fabs(v[0] - 3200) < 1e-6 && std::fabs(v[1] - 4800) < 1e-6,
            where + ", split at z = 8: two bodies of 3200 and 4800 (" + std::to_string(v.size()) + " bodies" + (v.empty() ? "" : ", the smallest " + num(v[0])) + " " + rep.error + ")");
      check(audit(d).empty(), "every face and edge of them named (" + audit(d) + ")");
    }
    {
      Document d;
      d.transact("box", [&] { d.addBoxAt(x, 5, 0, 20, 20, 20, 0); });
      const auto rep = d.transact("split", [&] { d.addSplitBody(gp_Pnt(0, 0, 8), gp_Dir(0, 0, 1), false); });
      const auto v = each(d);
      check(rep.ok && v.size() == 1 && std::fabs(v[0] - 3200) < 1e-6, where + ", one side kept: the 3200 behind the plane (" + (v.empty() ? std::string("nothing") : num(v[0])) + " " + rep.error + ")");
    }
    {
      // A plane askew, through the middle of the cube.
      Document d;
      d.transact("box", [&] { d.addBoxAt(x, 5, 0, 20, 20, 20, 0); });
      const gp_Dir n(1, 1, 1);
      const auto rep = d.transact("split", [&] { d.addSplitBody(gp_Pnt(x + 10, 15, 10), n, true); });
      const auto v = each(d);
      check(rep.ok && v.size() == 2 && std::fabs(v[0] - 4000) < 1e-6 && std::fabs(v[1] - 4000) < 1e-6,
            where + ", split corner to corner through its middle: two halves (" + std::to_string(v.size()) + " bodies " + rep.error + ")");
    }
  }
  // A plane that passes the body by is refused, and says so.
  Document m;
  m.transact("box", [&] { m.addBoxAt(30, 5, 0, 20, 20, 20, 0); });
  const auto miss = m.transact("split", [&] { m.addSplitBody(gp_Pnt(0, 0, 50), gp_Dir(0, 0, 1), true); });
  check(!miss.ok && solids(m) == 1 && std::fabs(vol(m) - 8000) < 1e-6, "a plane that passes the body by splits nothing, and is refused (" + miss.error + ")");
  const auto front = m.transact("split", [&] { m.addSplitBody(gp_Pnt(0, 0, -5), gp_Dir(0, 0, 1), false); });
  check(!front.ok && solids(m) == 1 && std::fabs(vol(m) - 8000) < 1e-6, "nor does one with the whole body in front of it take the body away (" + front.error + ")");
}

// The wall of a hole in a mirrored body keeps its name when the face it
// opens on is pulled out: the kernel hands the longer wall back on the same
// cylinder with its axis the other way round.
static void mirroredHoleWall() {
  std::printf("a hole in a mirrored body, the face it opens on pulled\n");
  Document d;
  d.transact("box", [&] { d.addBox(40, 30, 20); });
  d.transact("hole", [&] { d.addCylinderOp(gp_Pnt(20, 15, -1), gp_Dir(0, 0, 1), 4, 30, 2); });
  d.transact("mirror", [&] { d.addMirror(gp_Pnt(-5, 0, 0), gp_Dir(1, 0, 0)); });
  check(solids(d) == 2, "a box with a hole and its mirror image are two bodies (" + std::to_string(solids(d)) + ")");
  const ElementKey top = faceCentredKey(d, gp_Pnt(-30, 15, 20));
  std::vector<ElementKey> had;
  for (const auto& k : d.body().keys())
    if (k.kind == Kind::Face && d.body().resolve(k).conf == Confidence::Exact) had.push_back(k);
  const double v0 = vol(d);
  const auto rep = d.transact("pull", [&] { d.addOffsetFace(top, 3); });
  check(rep.ok, "the top of the mirror image pulls out (" + rep.error + ")");
  int lost = 0;
  for (const auto& k : had) if (d.body().resolve(k).conf != Confidence::Exact) ++lost;
  check(lost == 0, "every face keeps its name, the wall of the hole among them (" + std::to_string(lost) + " of " + std::to_string(had.size()) + " lost)");
  check(std::fabs(vol(d) - v0 - 3 * (40 * 30 - M_PI * 16)) < 1e-3, "and the body is 3 taller, the hole with it (" + num(vol(d) - v0) + " added)");
  check(audit(d).empty(), "every face and edge named (" + audit(d) + ")");
}

// What stands on the rim of a shell stays there when the wall is made
// thicker: the rim is named by the faces it lies between, not by where it is.
static void rimOfAShell() {
  std::printf("the rim of a shell\n");
  for (int lipSide = 0; lipSide < 2; ++lipSide) {
    Document d; FeatureId box = 0, shell = 0;
    d.transact("box", [&] { box = d.addBox(40, 30, 20); });
    d.transact("shell", [&] { shell = d.addShell({boxFace(d, box, BoxFace::ZMax)}, -2); });
    // The inner edge of the lip, and the outer one.
    const ElementKey lip = edgeAt(d, lipSide ? gp_Pnt(20, 0, 20) : gp_Pnt(20, 2, 20));
    const std::string which = lipSide ? "outer" : "inner";
    check(d.body().resolve(lip).conf == Confidence::Exact, "the " + which + " edge of the lip of a shelled box has a name");
    auto rep = d.transact("round", [&] { d.addFilletByKeys({lip}, 0.5, false); });
    check(rep.ok && axisOfRadius(d, 0.5).X() > -900, "and takes a round (" + rep.error + ")");
    rep = d.transact("thicker", [&] { d.feature(shell)->setP("t", -3); });
    check(rep.ok && axisOfRadius(d, 0.5).X() > -900, "the round on the " + which + " edge is still there when the wall is made thicker (" + rep.error + ")");
    check(audit(d).empty(), "and every face and edge is named (" + audit(d) + ")");
    rep = d.transact("thinner", [&] { d.feature(shell)->setP("t", -1); });
    check(rep.ok && axisOfRadius(d, 0.5).X() > -900, "and when it is made thinner (" + rep.error + ")");
  }
}

// Which way is out of a face. The kernel keeps a mirrored plane with a
// left-handed frame, and now and then makes the face of a chamfer that way:
// on every flat face of such parts a hole is to go into the part and an
// extrude from a sketch on the face is to stand out of it.
static void outOfAFace() {
  std::printf("which way is out of a face\n");
  struct Made { const char* name; std::function<void(Document&)> build; };
  const std::vector<Made> parts = {
      {"a box and its mirror image", [](Document& d) {
         d.transact("b", [&] { d.addBox(30, 20, 10); });
         d.transact("m", [&] { d.addMirror(gp_Pnt(-5, 0, 0), gp_Dir(1, 0, 0)); });
       }},
      {"a box mirrored twice over", [](Document& d) {
         d.transact("b", [&] { d.addBox(30, 20, 10); });
         d.transact("m", [&] { d.addMirror(gp_Pnt(-5, 0, 0), gp_Dir(1, 0, 0)); });
         d.transact("n", [&] { d.addMirror(gp_Pnt(0, -5, 0), gp_Dir(0, 1, 0)); });
       }},
      {"a box with its top edges chamfered", [](Document& d) {
         d.transact("b", [&] { d.addBox(30, 20, 10); });
         d.transact("c", [&] {
           d.addChamfer({edgeAt(d, gp_Pnt(15, 0, 10)), edgeAt(d, gp_Pnt(15, 20, 10)), edgeAt(d, gp_Pnt(0, 10, 10)), edgeAt(d, gp_Pnt(30, 10, 10))}, 3, false);
         });
       }},
      {"a chamfered box, mirrored", [](Document& d) {
         d.transact("b", [&] { d.addBox(30, 20, 10); });
         d.transact("c", [&] { d.addChamfer({edgeAt(d, gp_Pnt(15, 0, 10)), edgeAt(d, gp_Pnt(0, 10, 10))}, 3, false); });
         d.transact("m", [&] { d.addMirror(gp_Pnt(0, 0, -5), gp_Dir(0, 0, 1)); });
       }},
      {"a box scaled unevenly", [](Document& d) {
         d.transact("b", [&] { d.addBox(30, 20, 10); });
         d.transact("s", [&] { d.addScale(1.2, 1, 0.8); });
       }},
  };
  for (const auto& m : parts) {
    // Twice over: how the kernel lays a chamfer's plane out can differ from
    // one build to the next.
    for (int again = 0; again < 2; ++again) {
      Document base;
      m.build(base);
      if (base.body().isNull()) { check(false, std::string(m.name) + " builds"); break; }
      const double v0 = vol(base);
      int tried = 0, holes = 0, pads = 0;
      std::string first;
      for (const auto& k : base.body().keys()) {
        if (k.kind != Kind::Face) continue;
        const Resolved r = base.body().resolve(k);
        if (r.conf != Confidence::Exact || r.shapes.empty()) continue;
        gp_Pln flat;
        if (!flatPlane(TopoDS::Face(r.one()), flat)) continue;
        const gp_Pnt c = centreOf(r.one());
        ++tried;
        {
          Document d = base;
          const auto rep = d.transact("hole", [&] { d.addHole(k, Document::HoleType::Simple, 1, 2, 0, 0, 0, 0.5, 0.5); });
          const double gone = v0 - vol(d);
          if (rep.ok && gone > 1.2 && gone < 2.2) ++holes;
          else if (first.empty()) first = "a hole on the face at " + at(c) + " z " + num(c.Z()) + " takes away " + num(gone) + " " + rep.error;
        }
        {
          Document d = base;
          FeatureId sk = 0;
          auto rep = d.transact("sketch", [&] {
            sk = d.addSketch();
            d.setSketchPlaneOnFace(sk, k);
            const gp_Pln pl = d.sketchPlane(sk);
            const gp_Vec o(pl.Location(), c);
            d.sketchOf(sk)->addCircle(o.Dot(gp_Vec(pl.Position().XDirection())), o.Dot(gp_Vec(pl.Position().YDirection())), 0.5);
          });
          if (rep.ok) rep = d.transact("pad", [&] { d.addPad(sk, 2, 1); });
          const double added = vol(d) - v0;
          if (rep.ok && added > 1.2 && added < 2.0) ++pads;
          else if (first.empty()) first = "an extrude from the face at " + at(c) + " z " + num(c.Z()) + " adds " + num(added) + " " + rep.error;
        }
      }
      check(tried > 0 && holes == tried && pads == tried,
            std::string("on ") + m.name + ", every hole goes in and every extrude stands out (" + std::to_string(holes) + " holes and " + std::to_string(pads) +
                " extrudes of " + std::to_string(tried) + " right: " + first + ")");
    }
  }
}

// The two halves a Split Body leaves lie face on face, which is where a thing
// done to both bodies at once goes wrong: each is to be mirrored, copied and
// patterned as itself, and the two are one body only when something joined
// to them reaches both.
static void afterASplit() {
  std::printf("the halves of a split body: mirrored, copied, patterned, joined\n");
  auto halves = [](Document& d) {
    d.transact("box", [&] { d.addBox(40, 30, 20); });
    d.transact("split", [&] { d.addSplitBody(gp_Pnt(15, 0, 0), gp_Dir(1, 0, 0), true); });
  };
  auto faceCount = [](const Document& d) {
    TopTools_IndexedMapOfShape m;
    TopExp::MapShapes(d.body().shape(), TopAbs_FACE, m);
    return m.Extent();
  };
  struct Case { const char* what; std::function<void(Document&)> act; int bodies; double volume; };
  const std::vector<Case> cases = {
      {"mirrored in their end face", [](Document& d) { d.addMirror(gp_Pnt(0, 30, 0), gp_Dir(0, 1, 0)); }, 2, 48000},
      {"mirrored in a plane through them", [](Document& d) { d.addMirror(gp_Pnt(0, 20, 0), gp_Dir(0, 1, 0)); }, 2, 32000},
      // The near half and its reflection overlap and are one piece; the far
      // half and its reflection stand apart.
      {"mirrored in a plane beside the split", [](Document& d) { d.addMirror(gp_Pnt(10, 0, 0), gp_Dir(1, 0, 0)); }, 3, 20 * 30 * 20 + 2 * 25 * 30 * 20},
      // (A copy is a new body beside the one it copies, not joined to it.)
      {"copied 10 along", [](Document& d) { d.addMove(0, 10, 0, true); }, 4, 48000},
      {"copied clear of themselves", [](Document& d) { d.addMove(0, 50, 0, true); }, 4, 48000},
      {"patterned end to end", [](Document& d) { d.addLinearPattern(gp_Dir(0, 1, 0), 30, 3); }, 2, 72000},
      {"patterned round", [](Document& d) { d.addCircularPattern(gp_Pnt(0, -10, 0), gp_Dir(0, 0, 1), 4, 2 * M_PI); }, 8, 96000},
      {"joined by a block across the split", [](Document& d) { d.addBoxAt(10, 10, 20, 10, 10, 10, 1); }, 1, 25000},
      {"joined by a block on one of them", [](Document& d) { d.addBoxAt(20, 10, 20, 10, 10, 10, 1); }, 2, 25000},
  };
  for (const auto& c : cases) {
    double first = 0;
    for (int again = 0; again < 2; ++again) {
      Document d;
      halves(d);
      const auto rep = d.transact(c.what, [&] { c.act(d); });
      const std::string what = std::string("split halves ") + c.what;
      check(rep.ok && solids(d) == c.bodies && std::fabs(vol(d) - c.volume) < 1e-3,
            what + ": " + std::to_string(c.bodies) + " bodies of " + num(c.volume) + " (" + std::to_string(solids(d)) + " of " + num(vol(d)) + " " + rep.error + ")");
      const std::string wrong = audit(d);
      check(wrong.empty(), what + ": every face and edge named (" + wrong + ")");
      if (!again) first = vol(d);
      else check(std::fabs(first - vol(d)) < 1e-6, what + ": the same when built a second time");
      if (c.bodies == 1) check(faceCount(d) == 11, what + ": one body with no seam left in it (" + std::to_string(faceCount(d)) + " faces)");
    }
  }
}

// Deleting what everything stands on.
static void deleteTheBase() {
  std::printf("deleting the base of a part\n");
  Document d; FeatureId box = 0, other = 0;
  d.transact("box", [&] { box = d.addBox(80, 60, 20); });
  d.transact("fillet", [&] { d.addFilletByKeys({edgeAt(d, gp_Pnt(80, 30, 20))}, 3, false); });
  d.transact("mirror", [&] { d.addMirror(gp_Pnt(0, 0, 0), gp_Dir(0, 1, 0)); });
  d.transact("second body", [&] { other = d.addBoxAt(100, 0, 0, 10, 10, 10, 0); });
  const auto rep = d.transact("delete", [&] { d.removeFeature(box, true); });
  check(rep.ok && d.features().size() == 1 && d.features().front().id == other && std::fabs(vol(d) - 1000) < 1e-6,
        "deleting a box takes the mirror of it along, and leaves the body made after (" + std::to_string(d.features().size()) + " left " + rep.error + ")");
  d.undo();
  check(d.features().size() == 4 && solids(d) == 2, "and comes back whole on undo");
  // A mirror that still has something to mirror stays.
  Document e; FeatureId first = 0;
  e.transact("boxes", [&] { first = e.addBoxAt(0, 5, 0, 10, 10, 10, 0); e.addBoxAt(50, 5, 0, 10, 10, 10, 0); });
  e.transact("mirror", [&] { e.addMirror(gp_Pnt(0, 0, 0), gp_Dir(0, 1, 0)); });
  const auto one = e.transact("delete", [&] { e.removeFeature(first, true); });
  check(one.ok && e.features().size() == 2 && std::fabs(vol(e) - 2000) < 1e-6, "a mirror of two bodies goes on mirroring the one that is left (" + num(vol(e)) + " " + one.error + ")");
}

// A timeline of the usual things, each feature deleted and each moved
// wherever it may go: what the document allows must rebuild.
static void buildTimeline(Document& d) {
  FeatureId box = 0, sk1 = 0, sk2 = 0, sk3 = 0;
  auto toSketch = [&](FeatureId sk, double wx, double wy, double& u, double& v) {
    const gp_Pln pl = d.sketchPlane(sk);
    const gp_Vec o(pl.Location(), gp_Pnt(wx, wy, pl.Location().Z()));
    u = o.Dot(gp_Vec(pl.Position().XDirection())); v = o.Dot(gp_Vec(pl.Position().YDirection()));
  };
  d.transact("box", [&] { box = d.addBox(80, 60, 20); });
  d.transact("sk1", [&] { sk1 = d.addSketch(); d.setSketchPlaneOnFace(sk1, boxFace(d, box, BoxFace::ZMax)); rectangle(*d.sketchOf(sk1), 10, 10, 20, 20); });
  d.transact("boss", [&] { d.addPad(sk1, 10, 1); });
  d.transact("fillet boss verticals", [&] { d.addFilletByKeys({edgeAt(d, gp_Pnt(10, 10, 25)), edgeAt(d, gp_Pnt(30, 30, 25))}, 3, false); });
  d.transact("sk2 on boss top", [&] { sk2 = d.addSketch(); d.setSketchPlaneOnFace(sk2, flatAt(d, 2, 30)); });
  d.transact("draw sk2", [&] { double u, v; toSketch(sk2, 20, 20, u, v); d.sketchOf(sk2)->addCircle(u, v, 4); });
  d.transact("pocket in boss", [&] { d.addPad(sk2, -6, 2); });
  d.transact("hole on box top", [&] { d.addHole(flatAt(d, 2, 20), Document::HoleType::Counterbore, 6, 0, 11, 4, 0, 0.75, 0.5); });
  d.transact("chamfer box edge", [&] { d.addChamfer({edgeAt(d, gp_Pnt(80, 30, 20))}, 2, false); });
  d.transact("sk3 on pocket floor", [&] { sk3 = d.addSketch(); d.setSketchPlaneOnFace(sk3, flatAt(d, 2, 24)); });
  d.transact("draw sk3", [&] { double u, v; toSketch(sk3, 20, 20, u, v); d.sketchOf(sk3)->addCircle(u, v, 1.5); });
  d.transact("pin on pocket floor", [&] { d.addPad(sk3, 8, 1); });
  d.transact("shell from bottom", [&] { d.addShell({boxFace(d, box, BoxFace::ZMin)}, -2); });
  d.transact("mirror", [&] { d.addMirror(gp_Pnt(0, 0, 0), gp_Dir(0, 1, 0)); });
  d.transact("second body", [&] { d.addBoxAt(100, 0, 0, 10, 10, 10, 0); });
}
static void timelineEdits() {
  std::printf("a timeline, deleted from and moved about\n");
  Document ref;
  buildTimeline(ref);
  const std::size_t n = ref.features().size();
  check(n == 13 && solids(ref) == 2 && BRepCheck_Analyzer(ref.body().shape()).IsValid(), "the timeline builds (" + std::to_string(n) + " features, " + std::to_string(solids(ref)) + " bodies)");
  int badDeletes = 0;
  std::string firstBad;
  for (std::size_t i = 0; i < n; ++i) {
    Document d = ref;
    const FeatureId id = d.features()[i].id;
    const std::string name = d.features()[i].name;
    const auto rep = d.transact("delete", [&] { d.removeFeature(id, true); });
    if (!rep.ok || rep.lostRefs) { ++badDeletes; if (firstBad.empty()) firstBad = name + ": " + rep.error; }
  }
  check(badDeletes == 0, "every feature of it can be deleted with what is built on it (" + std::to_string(badDeletes) + " cannot: " + firstBad + ")");
  int allowed = 0, broken = 0;
  std::string firstBroken;
  for (std::size_t i = 0; i < n; ++i)
    for (std::size_t to = 0; to < n; ++to) {
      if (to == i) continue;
      Document d = ref;
      const FeatureId id = d.features()[i].id;
      const std::string name = d.features()[i].name;
      bool moved = false;
      const auto rep = d.transact("move", [&] { moved = d.moveFeature(id, to); });
      if (!moved) continue;
      ++allowed;
      // (A face may well be gone afterwards -- a shell moved to before a
      // pocket leaves the pocket no floor -- and what stood on it says so.
      // That is the design's doing. A timeline that will not build is not.)
      if (!rep.ok) { ++broken; if (firstBroken.empty()) firstBroken = name + " " + std::to_string(i) + " -> " + std::to_string(to) + ": " + rep.error; }
    }
  check(broken == 0, "every move of a feature that is allowed leaves a timeline that builds (" + std::to_string(broken) + " of " + std::to_string(allowed) + " do not: " + firstBroken + ")");
  {
    Document d = ref;
    const FeatureId mirror = d.features()[11].id;
    std::string why;
    bool moved = true;
    d.transact("move", [&] { moved = d.moveFeature(mirror, 0, &why); });
    check(!moved && why.find("first body") != std::string::npos, "a Mirror of the part cannot be moved to before the part, and says why (" + why + ")");
  }
}

// A half-round bar hollowed out: the kernel's shell hands the solid back as
// it was, whatever the wall.
static void halfRoundShell() {
  std::printf("a half-round bar, shelled\n");
  // The hollow of a wall `t` thick: the part of a circle of radius 10 - t
  // beyond the line t in from the flat.
  auto hollow = [](double t) { const double r = 10 - t; return r * r * std::acos(t / r) - t * std::sqrt(r * r - t * t); };
  const double outer = M_PI * 100 / 2;
  struct Case { const char* what; int axis; double v; bool both; double height; };
  const Case cases[] = {{"open at the top", 2, 12, false, 11}, {"open at the bottom", 2, 0, false, 11}, {"open at both ends", 2, 12, true, 12}};
  for (const auto& c : cases) {
    Document d; FeatureId sk = 0;
    d.transact("s", [&] { sk = d.addSketch(); d.sketchOf(sk)->addLine(0, -10, 0, 10); d.sketchOf(sk)->addArc(0, 0, 10, -M_PI / 2, M_PI / 2); });
    d.transact("p", [&] { d.addPadEx(sk, 12, 0, 0, 0, -1); });
    std::vector<ElementKey> names;
    for (const auto& k : d.body().keys()) if (k.kind == Kind::Face) names.push_back(k);
    std::vector<ElementKey> open{flatAt(d, c.axis, c.v)};
    if (c.both) open.push_back(flatAt(d, 2, 0));
    const auto rep = d.transact("shell", [&] { d.addShell(open, -1.0); });
    const double want = outer * 12 - hollow(1.0) * c.height;
    int kept = 0, unnamed = 0;
    for (const auto& k : names) if (d.body().resolve(k).conf == Confidence::Exact) ++kept;
    if (!d.body().isNull())
      for (TopExp_Explorer f(d.body().shape(), TopAbs_FACE); f.More(); f.Next()) { ElementKey k; if (!d.body().keyOf(f.Current(), k)) ++unnamed; }
    check(rep.ok && solids(d) == 1 && std::fabs(vol(d) - want) < 1e-3 && BRepCheck_Analyzer(d.body().shape()).IsValid(),
          std::string("a half-round bar shelled ") + c.what + " has a wall of one all round (" + num(vol(d)) + " of " + num(want) + " " + rep.error + ")");
    check(rep.ok && unnamed == 0 && kept >= int(names.size()) - int(open.size()),
          std::string("and, ") + c.what + ", its faces keep their names (" + std::to_string(kept) + " of " + std::to_string(names.size()) + ", " + std::to_string(unnamed) + " unnamed)");
  }
  {
    // What stands on the floor of the hollow follows it when the wall changes.
    Document d; FeatureId sk = 0, shell = 0;
    d.transact("s", [&] { sk = d.addSketch(); d.sketchOf(sk)->addLine(0, -10, 0, 10); d.sketchOf(sk)->addArc(0, 0, 10, -M_PI / 2, M_PI / 2); });
    d.transact("p", [&] { d.addPadEx(sk, 12, 0, 0, 0, -1); });
    d.transact("shell", [&] { shell = d.addShell({flatAt(d, 2, 12)}, -1.0); });
    const ElementKey floor = flatAt(d, 2, 1.0);
    const auto rep = d.transact("thicker", [&] { d.feature(shell)->setP("t", -2.0); });
    const Resolved r = d.body().resolve(floor);
    check(floor.feature && rep.ok && r.conf == Confidence::Exact && std::fabs(centreOf(r.one()).Z() - 2) < 1e-6,
          "the floor of the hollow is the same face when the wall is made thicker (" + rep.error + ")");
  }
}

// Blends that meet: the patch at the corner is a face like any other.
static void blendCorners() {
  std::printf("where blends meet\n");
  for (int chamfer = 0; chamfer < 2; ++chamfer) {
    const std::string what = chamfer ? "chamfers" : "rounds";
    // Three edges at one corner, then all twelve.
    for (int all = 0; all < 2; ++all) {
      Document d; FeatureId blend = 0;
      d.transact("a", [&] { d.addBox(40, 30, 20); });
      std::vector<ElementKey> picks;
      if (all) { for (const auto& k : d.body().keys()) if (k.kind == Kind::Edge) picks.push_back(k); }
      else picks = {edgeAt(d, gp_Pnt(20, 0, 20)), edgeAt(d, gp_Pnt(40, 15, 20)), edgeAt(d, gp_Pnt(40, 0, 10))};
      const auto rep = d.transact("blend", [&] { blend = chamfer ? d.addChamfer(picks, 3, false) : d.addFilletByKeys(picks, 3, false); });
      const std::string made = audit(d);
      check(rep.ok && made.empty(), what + " on " + (all ? "every edge" : "three edges at a corner") + " of a box leave every face named (" + made + rep.error + ")");
      if (!rep.ok) continue;
      // The corner patch keeps its name when the blend changes size.
      std::vector<ElementKey> before;
      for (TopExp_Explorer f(d.body().shape(), TopAbs_FACE); f.More(); f.Next()) { ElementKey k; if (d.body().keyOf(f.Current(), k) && k.feature == blend) before.push_back(k); }
      const auto bigger = d.transact("bigger", [&] { d.feature(blend)->setP(chamfer ? "d" : "r", 4); });
      int kept = 0;
      for (const auto& k : before) if (d.body().resolve(k).conf == Confidence::Exact) ++kept;
      check(bigger.ok && kept == int(before.size()) && audit(d).empty(),
            "and each keeps its name when they are made bigger (" + std::to_string(kept) + " of " + std::to_string(before.size()) + " " + bigger.error + audit(d) + ")");
    }
  }
}

int main() {
  setvbuf(stdout, nullptr, _IONBF, 0);
  std::printf("review\n");
  coneFaces();
  patternRoundAU();
  fullRoundNarrowWay();
  chamferRoundAFace();
  toolWhollyInside();
  splitAwayFromOrigin();
  mirroredHoleWall();
  rimOfAShell();
  outOfAFace();
  afterASplit();
  blendCorners();
  halfRoundShell();
  deleteTheBase();
  timelineEdits();
  onAFace();
  pressPull();
  pressPullEverywhere();
  everyEdgeAndFace();
  boxesEveryWay();
  extrudeEveryWay();
  builtOnSurvives();
  bothNamesKept();
  severalPrisms();
  openCurves();
  awkwardSketches();
  pickedRegions();
  draftBesideRounds();
  thickenSplitThread();
  cutThroughHollow();
  std::printf(failures ? "\nFAILED (%d failure%s)\n" : "\nPASSED (0 failures)\n", failures, failures == 1 ? "" : "s");
  return failures ? 1 : 0;
}
