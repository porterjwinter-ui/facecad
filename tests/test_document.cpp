// The document as a person uses it: undo, rollback, delete, reload, and
// values that refer to other values.
//
// Every check here is a consequence someone would see -- a volume, a height,
// an entity count -- because the things that were wrong in this layer all
// passed tests that only asked whether a call returned true.
#include "Document.hpp"
#include "Serialize.hpp"
#include "SketchShape.hpp"
#include "Interop.hpp"
#include "SketchDXF.hpp"
#include "Features.hpp"
#include "Form.hpp"
#include "MeshOps.hpp"
#include "MeshSteps.hpp"
#include <BRepBuilderAPI_MakeFace.hxx>

#include <BRepBndLib.hxx>
#include <BRepClass3d_SolidClassifier.hxx>
#include <TopoDS.hxx>
#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepGProp.hxx>
#include <Bnd_Box.hxx>
#include <GProp_GProps.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopTools_IndexedDataMapOfShapeListOfShape.hxx>
#include <BRep_Tool.hxx>
#include <TopExp.hxx>

#include <chrono>
#include <cmath>
#include <BRepCheck_Analyzer.hxx>
#include <BRepTools.hxx>
#include <TopoDS_Compound.hxx>
#include <BRep_Builder.hxx>
#include <BRepGProp_Face.hxx>
#include <BRepTopAdaptor_FClass2d.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <gp_Ax3.hxx>
#include <GCPnts_AbscissaPoint.hxx>
#include <BRepAdaptor_CompCurve.hxx>
#include <csignal>
#if defined(__linux__)
#include <execinfo.h>   // backtrace(): glibc's
#include <unistd.h>
#endif
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <limits>
#include <set>
#include <filesystem>
#include <fstream>
#include <string>

using namespace fc;
using fc::sketch::ConstraintType;

static int failures = 0;
static void check(bool ok, const std::string& w) {
  std::printf("  %-66s %s\n", w.c_str(), ok ? "ok" : "FAIL");
  if (!ok) failures++;
}
static double vol(const Document& d) {
  if (d.body().isNull()) return 0;
  GProp_GProps g; BRepGProp::VolumeProperties(d.body().shape(), g); return g.Mass();
}
static double zmax(const Document& d) {
  Bnd_Box b; BRepBndLib::Add(d.body().shape(), b);
  double x1, y1, z1, x2, y2, z2; b.Get(x1, y1, z1, x2, y2, z2); return z2;
}
static int solids(const Document& d) {
  int n = 0;
  for (TopExp_Explorer e(d.body().shape(), TopAbs_SOLID); e.More(); e.Next()) n++;
  return n;
}
// The key of the face whose centre is at `c`.
static ElementKey faceAt(const Document& d, const gp_Pnt& c, double tol = 1e-6) {
  for (const auto& k : d.body().keys()) {
    if (k.kind != Kind::Face) continue;
    Resolved r = d.body().resolve(k);
    if (r.conf != Confidence::Exact || r.shapes.empty()) continue;
    GProp_GProps g;
    BRepGProp::SurfaceProperties(r.one(), g);
    if (g.CentreOfMass().Distance(c) < tol) return k;
  }
  return ElementKey();
}
static int faces(const Document& d) {
  int n = 0;
  for (TopExp_Explorer e(d.body().shape(), TopAbs_FACE); e.More(); e.Next()) n++;
  return n;
}
static ElementKey edgeAt(const Document& d, const gp_Pnt& c, double tol = 1e-6) {
  for (const auto& k : d.body().keys()) {
    if (k.kind != Kind::Edge) continue;
    Resolved r = d.body().resolve(k);
    if (r.conf != Confidence::Exact || r.shapes.empty()) continue;
    GProp_GProps g;
    BRepGProp::LinearProperties(r.one(), g);
    if (g.CentreOfMass().Distance(c) < tol) return k;
  }
  return ElementKey();
}
static ElementKey topOf(const Document& d, FeatureId box) {
  for (const auto& k : d.body().keys())
    if (k.feature == box && k.kind == Kind::Face && k.prov == Provenance::Primitive &&
        k.seed == std::uint64_t(BoxFace::ZMax))
      return k;
  return ElementKey();
}
// A w x h rectangle with one corner at (x, y).
static void square(sketch::Sketch& s, double x, double y, double w, double h) {
  const auto a = s.addLine(x, y, x + w, y), b = s.addLine(x + w, y, x + w, y + h);
  const auto c = s.addLine(x + w, y + h, x, y + h), e = s.addLine(x, y + h, x, y);
  s.constrain(ConstraintType::Coincident, {a, b}, {1, 0});
  s.constrain(ConstraintType::Coincident, {b, c}, {1, 0});
  s.constrain(ConstraintType::Coincident, {c, e}, {1, 0});
  s.constrain(ConstraintType::Coincident, {e, a}, {1, 0});
}

static void onCrash(int sig) {
#if defined(__linux__)
  void* frames[64];
  const int n = backtrace(frames, 64);
  backtrace_symbols_fd(frames, n, 2);
  _exit(128 + sig);
#else
  // Not Linux: no backtrace to print (that is glibc's). The test still ends
  // at once, and with the same exit status, so a crash is still a failure.
  std::_Exit(128 + sig);
#endif
}

// Every part every edit below leaves is looked over: each face and each edge
// of it has a name, and the name leads back to it and to nothing else. What
// is found is counted by the edit it was found after, and reported at the
// end.
static std::map<std::string, int> unnamedAfter;
static void lookOver(const Document& d, const std::string& label) {
  if (d.body().isNull()) return;
  TopTools_IndexedMapOfShape faces, edges;
  TopExp::MapShapes(d.body().shape(), TopAbs_FACE, faces);
  TopExp::MapShapes(d.body().shape(), TopAbs_EDGE, edges);
  if (faces.Extent() > 400) return;                     // the big meshes: looked at by their own tests
  TopTools_IndexedDataMapOfShapeListOfShape facesOf;
  TopExp::MapShapesAndAncestors(d.body().shape(), TopAbs_EDGE, TopAbs_FACE, facesOf);
  int bare = 0, astray = 0, bareEdges = 0;
  for (int i = 1; i <= faces.Extent(); ++i) {
    ElementKey k;
    if (!d.body().keyOf(faces(i), k)) { ++bare; continue; }
    const Resolved r = d.body().resolve(k);
    if (r.conf != Confidence::Exact || r.shapes.size() != 1 || !r.one().IsSame(faces(i))) ++astray;
  }
  for (int i = 1; i <= edges.Extent(); ++i) {
    const TopoDS_Edge e = TopoDS::Edge(edges(i));
    if (BRep_Tool::Degenerated(e)) continue;
    const int at = facesOf.FindIndex(e);
    if (!at) continue;                                   // a curve on its own: not part of a face
    bool seam = false;
    for (TopTools_ListOfShape::Iterator it(facesOf(at)); it.More() && !seam; it.Next()) seam = BRep_Tool::IsClosed(e, TopoDS::Face(it.Value()));
    // A joint between two stretches of a long thread's flank is to the rest
    // of the program what a seam is: marked as perfectly smooth, never drawn,
    // never picked, and so without a name.
    seam = seam || BRep_Tool::MaxContinuity(e) == GeomAbs_CN;
    ElementKey k;
    if (!seam && !d.body().keyOf(e, k)) ++bareEdges;
  }
  if (!bare && !astray && !bareEdges) return;
  std::string timeline;
  for (const auto& f : d.features()) timeline += (timeline.empty() ? "" : ",") + f.name;
  const std::string what = label + " [" + timeline + "]: " + (bare ? std::to_string(bare) + " faces unnamed " : "") + (astray ? std::to_string(astray) + " faces misnamed " : "") +
                           (bareEdges ? std::to_string(bareEdges) + " edges unnamed" : "");
  ++unnamedAfter[what];
}

int main() {
  std::signal(SIGSEGV, onCrash);
  setvbuf(stdout, nullptr, _IONBF, 0);
  std::printf("the document\n");
  Document::watchEdits(lookOver);

  // --- undo covers what is IN a sketch ------------------------------------
  {
    Document d;
    FeatureId sk = 0;
    d.transact("sketch", [&] { sk = d.addSketch(); d.sketchOf(sk)->addLine(0, 0, 10, 0); });
    d.transact("draw", [&] { d.sketchOf(sk)->addCircle(5, 5, 2); });
    check(d.sketchOf(sk)->entities().size() == 2, "a sketch holds a line and a circle");
    d.undo();
    check(d.sketchOf(sk) && d.sketchOf(sk)->entities().size() == 1,
          "undo takes the circle back OUT of the sketch");
    d.redo();
    check(d.sketchOf(sk)->entities().size() == 2, "and redo puts it back");

    // A transaction that fails must not leave its sketch edits behind either.
    const auto rep = d.transact("bad", [&] {
      d.sketchOf(sk)->addCircle(50, 50, 9);
      d.addPad(999999, 5);                       // no such sketch: the rebuild fails
    });
    check(!rep.ok, "a transaction whose rebuild fails is refused");
    check(d.sketchOf(sk)->entities().size() == 2,
          "and the circle it drew on the way is gone again");
  }

  // --- New Body sits beside the existing body ------------------------------
  {
    Document d;
    d.transact("a", [&] { d.addBoxAt(0, 0, 0, 10, 10, 10, 0); });
    d.transact("b", [&] { d.addBoxAt(100, 0, 0, 10, 10, 20, 0); });
    check(std::fabs(vol(d) - 3000) < 1e-6, "a second New Body box ADDS its volume (1000 + 2000)");
    check(solids(d) == 2, "and the document shows two separate solids");
    d.transact("c", [&] { d.addSphere(gp_Pnt(0, 100, 0), 5, 0); });
    check(solids(d) == 3, "a third joins them");
    // A face of the first body is still addressable.
    check(d.body().resolve(topOf(d, 1)).conf == Confidence::Exact,
          "the first body's faces keep their names");
    d.transact("join", [&] { d.addBoxAt(5, 5, 5, 10, 10, 10, 1); });
    check(std::fabs(vol(d) - (3000 + 4.0 / 3 * M_PI * 125 + 1000 - 125)) < 1.0,
          "a Join still fuses into the body it touches");
  }

  // --- a sketch on a face follows the face in the SAME rebuild --------------
  {
    Document d;
    FeatureId box = 0, sk = 0;
    d.transact("box", [&] { box = d.addBox(40, 30, 20); });
    d.transact("sketch", [&] {
      sk = d.addSketch();
      d.setSketchPlaneOnFace(sk, topOf(d, box));
      square(*d.sketchOf(sk), 5, 5, 10, 10);
    });
    d.transact("pad", [&] { d.addPad(sk, 5, 1); });
    check(std::fabs(zmax(d) - 25) < 1e-6, "a pad on the top face reaches z = 25");
    d.transact("taller", [&] { d.feature(box)->setP("dz", 50); });
    check(std::fabs(zmax(d) - 55) < 1e-6,
          "make the box 50 tall and the pad is at 55 after ONE rebuild, not the next");
    check(std::fabs(vol(d) - (40 * 30 * 50 + 500)) < 1e-6, "with exactly the pad's 500 on top");

    // Intersect keeps only the shared part.
    FeatureId sk2 = 0;
    d.transact("sketch2", [&] {
      sk2 = d.addSketch();
      square(*d.sketchOf(sk2), 0, 0, 10, 10);
    });
    // A cut typed as a negative distance goes down into the part; one typed
    // the other way points away from it, removes nothing, and is refused for
    // that -- it is not quietly turned round and made into the part.
    const double full = 40 * 30 * 50 + 500;
    FeatureId c1 = 0;
    d.transact("cut down", [&] {
      FeatureId s3 = d.addSketch();
      d.setSketchPlaneOnFace(s3, topOf(d, box));
      square(*d.sketchOf(s3), 25, 5, 10, 10);
      c1 = d.addPad(s3, -4, 2);
    });
    check(std::fabs(vol(d) - (full - 400)) < 1e-6, "a cut of -4 from the top face removes 10 x 10 x 4");
    const auto outward = d.transact("cut outward", [&] { d.feature(c1)->setP("h", 4); });
    check(!outward.ok && std::fabs(vol(d) - (full - 400)) < 1e-6,
          "and a cut of +4, which points away from the part, is refused and leaves the part as it was");
    d.undo();
    check(std::fabs(vol(d) - full) < 1e-6, "undo puts the material back");

    d.transact("intersect", [&] { d.addPad(sk2, 8, 3); });
    check(std::fabs(vol(d) - 800) < 1e-6, "an Intersect extrude leaves the 10x10x8 they share");
  }

  // --- values that refer to other values ------------------------------------
  {
    Document d;
    FeatureId sk = 0, pad = 0;
    check(d.setUserParameter("t", "5").empty(), "a user parameter can be made");
    check(d.setUserParameter("w", "t * 4").empty(), "and another defined from it");
    check(!d.setUserParameter("t", "w + 1").empty(), "a circular definition is refused");
    d.transact("sketch", [&] {
      sk = d.addSketch();
      auto* s = d.sketchOf(sk);
      square(*s, 0, 0, 30, 10);
      const auto& e = s->entities();
      s->constrain(ConstraintType::CoordinateX, {e[0].id}, {0}, 0);
      s->constrain(ConstraintType::CoordinateY, {e[0].id}, {0}, 0);
      s->constrain(ConstraintType::Horizontal, {e[0].id});
      s->constrain(ConstraintType::Horizontal, {e[2].id});
      s->constrain(ConstraintType::Vertical, {e[1].id});
      s->constrain(ConstraintType::Vertical, {e[3].id});
      const auto dw = s->constrain(ConstraintType::Distance, {e[0].id, e[0].id}, {0, 1}, 30);
      const auto dh = s->constrain(ConstraintType::Distance, {e[1].id, e[1].id}, {0, 1}, 10);
      s->setExpression(dw, "w");
      s->setExpression(dh, "w / 2");
    });
    d.transact("pad", [&] { pad = d.addPad(sk, 1, 1); });
    check(d.setParamExpression(pad, "h", "t * 2").empty(), "an extrude distance can be an expression");
    d.transact("rebuild", [] {});
    check(std::fabs(vol(d) - 20 * 10 * 10) < 1e-6,
          "t = 5 gives a 20 x 10 profile extruded 10 (volume " + std::to_string(vol(d)) + ")");
    d.transact("thicker", [&] { d.setUserParameter("t", "10"); });
    check(std::fabs(vol(d) - 40 * 20 * 20) < 1e-6,
          "change the ONE number to 10 and sketch and extrude both follow (40 x 20 x 20)");
    const std::string name = d.feature(sk)->name + "_d1";
    check(d.variables().count(name) && std::fabs(d.variables().at(name) - 40) < 1e-9,
          "a sketch dimension is visible to the rest of the document as " + name);
    check(!d.setParamExpression(pad, "h", "nonsense + 1").empty(), "an unknown name is refused");
    d.undo();
    check(std::fabs(vol(d) - 2000) < 1e-6, "undo puts the parameter back, and the model with it");
  }

  // --- delete, reorder, roll back -------------------------------------------
  {
    Document d;
    FeatureId box = 0, sk = 0, pad = 0;
    d.transact("box", [&] { box = d.addBox(40, 30, 20); });
    d.transact("sketch", [&] {
      sk = d.addSketch();
      d.setSketchPlaneOnFace(sk, topOf(d, box));
      square(*d.sketchOf(sk), 5, 5, 10, 10);
    });
    d.transact("pad", [&] { pad = d.addPad(sk, 5, 1); });
    const auto deps = d.dependents(sk);
    check(deps.size() == 1 && deps[0] == pad, "the pad is known to depend on its sketch");
    check(d.dependents(box).size() >= 1, "and the sketch on the box's face");

    auto rep = d.transact("delete sketch", [&] { d.removeFeature(sk); });
    check(rep.ok && d.features().size() == 1, "deleting the sketch takes its pad with it");
    check(std::fabs(vol(d) - 24000) < 1e-6, "leaving the plain box");
    d.undo();
    check(d.features().size() == 3 && std::fabs(vol(d) - 24500) < 1e-6, "undo brings both back");
    check(d.sketchOf(sk) && d.sketchOf(sk)->entities().size() == 4, "the sketch with its four lines");

    // Roll back to just after the box, add a feature: it goes in THERE.
    d.transact("roll", [&] { d.setMarker(1); });
    check(std::fabs(vol(d) - 24000) < 1e-6, "rolled back, the model is the bare box");
    FeatureId fil = 0;
    rep = d.transact("fillet", [&] { fil = d.addFillet(2); });
    check(rep.ok && d.indexOf(fil) == 1, "a feature added while rolled back lands at the marker");
    check(d.marker() == 2, "and the marker steps past it");
    d.transact("roll end", [&] { d.setMarker(0); });
    check(vol(d) < 24500 && vol(d) > 23000, "rolled forward, the pad sits on the filleted box");

    // Ids now run 1, 2, 3, 4 with a feature moved: the file must still load.
    const auto dir = std::filesystem::temp_directory_path() / "facecad-test-document";
    std::filesystem::create_directories(dir);
    const std::string path = (dir / "reordered.fcad").string();
    check(bool(saveDocument(d, path)), "a document with an inserted feature saves");
    Document back;
    const auto lr = loadDocument(path, back);
    check(lr.ok, "and loads back" + (lr.ok ? std::string() : ": " + lr.error));
    check(std::fabs(vol(back) - vol(d)) < 1e-6, "to the same volume");
  }

  // --- preview leaves nothing behind ----------------------------------------
  {
    Document d;
    d.transact("box", [&] { d.addBox(10, 10, 10); });
    const auto idBefore = d.nextId();
    const bool couldUndo = d.canUndo();
    const std::string label = d.undoLabel();
    auto rep = d.beginPreview([&] { d.addBoxAt(20, 0, 0, 10, 10, 10, 1); });
    check(rep.ok && std::fabs(vol(d) - 2000) < 1e-6, "a preview shows the real result");
    d.endPreview();
    check(std::fabs(vol(d) - 1000) < 1e-6 && d.features().size() == 1, "ending it restores the model");
    check(d.nextId() == idBefore, "and the ids it used");
    check(d.canUndo() == couldUndo && d.undoLabel() == label, "and it never reached the undo stack");
    rep = d.beginPreview([&] { d.addPad(424242, 5); });
    check(!rep.ok && std::fabs(vol(d) - 1000) < 1e-6, "a preview that cannot build shows the model unchanged");
    d.endPreview();
  }

  // --- a real sketch survives a save -----------------------------------------
  {
    Document d;
    FeatureId sk = 0;
    d.setUserParameter("gap", "3");
    d.transact("sketch", [&] {
      sk = d.addSketch();
      auto* s = d.sketchOf(sk);
      square(*s, 0, 0, 20, 20);
      const auto extra = s->addLine(30, 0, 40, 0);
      const auto c = s->addCircle(10, 10, 4);
      const auto dia = s->constrain(ConstraintType::Diameter, {c}, {0}, 8);
      s->setExpression(dia, "gap * 2");
      s->setLabel(dia, 17.5, 22.25);
      s->removeEntity(extra);                 // leaves a gap in the entity ids
    });
    d.transact("pad", [&] { d.addPad(sk, 5, 0); });
    const double v = vol(d);
    check(std::fabs(v - (400 - M_PI * 9) * 5) < 1e-6,
          "a square with a hole of diameter gap*2 = 6 extrudes to the right volume");
    const auto dir = std::filesystem::temp_directory_path() / "facecad-test-document";
    std::filesystem::create_directories(dir);
    const std::string path = (dir / "gaps.fcad").string();
    check(bool(saveDocument(d, path)), "it saves");
    Document back;
    const auto lr = loadDocument(path, back);
    check(lr.ok, "a sketch something was deleted from loads back" + (lr.ok ? std::string() : ": " + lr.error));
    if (lr.ok) {
      check(std::fabs(vol(back) - v) < 1e-6, "to the same volume");
      check(back.userParameters().size() == 1 && back.userParameters()[0].name == "gap",
            "with its user parameter");
      const auto* s = back.sketchOf(sk);
      bool label = false, expr = false;
      if (s) for (const auto& c : s->constraints()) {
        if (c.hasLabel && std::fabs(c.labelU - 17.5) < 1e-12 && std::fabs(c.labelV - 22.25) < 1e-12) label = true;
        if (c.expression == "gap * 2") expr = true;
      }
      check(label, "the dimension's label is where it was put");
      check(expr, "and it is still bound to gap * 2");
      back.transact("wider", [&] { back.setUserParameter("gap", "5"); });
      check(std::fabs(vol(back) - (400 - M_PI * 25) * 5) < 1e-6,
            "change gap in the LOADED document and the hole grows to 10");
    }
  }

  // --- sketch text: letters are profiles, the text is one pick ------------
  {
    Document d;
    FeatureId sk = 0;
    sketch::EntityId t = 0;
    d.transact("sketch", [&] {
      sk = d.addSketch();
      square(*d.sketchOf(sk), -5, -5, 80, 30);
      t = d.sketchOf(sk)->addText(0, 0, "AB", "DejaVu Sans", 10);
    });
    const auto profs = profilesOf(*d.sketchOf(sk));
    int letters = 0, firstLetter = -1, holes = 0;
    for (int i = 0; i < int(profs.size()); ++i)
      if (profs[std::size_t(i)].textOwner == t) {
        ++letters;
        holes += int(profs[std::size_t(i)].inner.size());
        if (firstLetter < 0) firstLetter = i;
      }
    check(letters == 2, "\"AB\" is two letter profiles (got " + std::to_string(letters) + ")");
    check(holes == 3, "with their counters as holes: A has one, B has two");
    FeatureId pad = 0;
    d.transact("pad", [&] {
      pad = d.addPad(sk, 2, 0);
      d.feature(pad)->props["profiles"] = std::to_string(firstLetter);
    });
    const double v1 = vol(d);
    check(v1 > 20 && v1 < 200, "picking the A extrudes BOTH letters (" + std::to_string(v1) + ")");
    d.transact("bigger", [&] {
      auto* s = d.sketchOf(sk);
      const auto* e = s->entity(t);
      s->setTextProps(t, "ABC", e->font, 20, 0, true, false);
    });
    check(vol(d) > v1 * 4, "longer, taller, bold text is a lot more material");
    const std::string path = (std::filesystem::temp_directory_path() / "fc_text.fcad").string();
    check(saveDocument(d, path).ok, "text saves");
    Document back;
    if (loadDocument(path, back).ok) {
      const auto* e = back.sketchOf(sk) ? back.sketchOf(sk)->entity(t) : nullptr;
      check(e && e->text == "ABC" && e->bold && std::fabs(e->textHeight - 20) < 1e-12,
            "and loads back with its words, height and weight");
      check(std::fabs(vol(back) - vol(d)) < 1e-6, "to the same solid");
    } else check(false, "text loads");
  }

  // --- letters picked one by one, and a text picked whole -------------------
  {
    Document d;
    FeatureId sk = 0;
    sketch::EntityId t = 0;
    d.transact("sketch", [&] {
      sk = d.addSketch();
      t = d.sketchOf(sk)->addText(0, 0, "AB", "DejaVu Sans", 10);
    });
    std::vector<int> letter;
    {
      const auto profs = profilesOf(*d.sketchOf(sk));
      for (int i = 0; i < int(profs.size()); ++i) if (profs[std::size_t(i)].textOwner == t) letter.push_back(i);
    }
    auto volumeWith = [&](const std::string& profiles, const std::string& texts) {
      Document one;
      // The same sketch, in a design of its own.
      FeatureId s2 = 0, pad = 0;
      one.transact("sketch", [&] { s2 = one.addSketch(); one.sketchOf(s2)->addText(0, 0, "AB", "DejaVu Sans", 10); });
      const auto r = one.transact("pad", [&] {
        pad = one.addPad(s2, 2, 0);
        Feature* f = one.feature(pad);
        f->setP("profile", -1);
        f->props["letters"] = "1";
        if (!profiles.empty()) f->props["profiles"] = profiles;
        if (!texts.empty()) f->props["texts"] = texts;
      });
      return r.ok ? vol(one) : -1.0;
    };
    if (letter.size() == 2) {
      const double a = volumeWith(std::to_string(letter[0]), ""), b = volumeWith(std::to_string(letter[1]), "");
      const double both = volumeWith(std::to_string(letter[0]) + "," + std::to_string(letter[1]), "");
      const double whole = volumeWith("", std::to_string(t));
      check(a > 1 && b > 1 && std::fabs(a + b - both) < 1e-6 * both,
            "a letter picked by itself is that letter alone: A " + std::to_string(a) + " and B " + std::to_string(b) +
                " make " + std::to_string(both));
      check(std::fabs(whole - both) < 1e-6 * both, "and the text picked whole is both (" + std::to_string(whole) + ")");
      // The whole text, and then the word is changed: longer, then down to a
      // single letter. It is still the whole text each time.
      FeatureId pad = 0;
      d.transact("pad", [&] {
        pad = d.addPad(sk, 2, 0);
        Feature* f = d.feature(pad);
        f->setP("profile", -1);
        f->props["letters"] = "1";
        f->props["texts"] = std::to_string(t);
      });
      const double v2 = vol(d);
      const auto longer = d.transact("longer", [&] { d.sketchOf(sk)->setTextProps(t, "ABBA", "DejaVu Sans", 10, 0, false, false); });
      const double v4 = vol(d);
      check(longer.ok && std::fabs(v4 - 2 * v2) < 1e-6 * v2, "a text picked whole takes in the letters added to it (" +
                                                                 std::to_string(v2) + " to " + std::to_string(v4) + ")");
      const auto shorter = d.transact("shorter", [&] { d.sketchOf(sk)->setTextProps(t, "A", "DejaVu Sans", 10, 0, false, false); });
      check(shorter.ok && std::fabs(vol(d) - a) < 1e-6 * a, "and is still the whole text when it is cut down to one letter (" +
                                                               std::to_string(vol(d)) + ")");
      const std::string path = (std::filesystem::temp_directory_path() / "fc_letters.fcad").string();
      Document back;
      check(saveDocument(d, path).ok && loadDocument(path, back).ok && std::fabs(vol(back) - vol(d)) < 1e-6,
            "which saves and loads to the same solid");
      const auto gone = d.transact("no text", [&] { d.sketchOf(sk)->removeEntity(t); });
      check(!gone.ok, "deleting a text that is extruded is refused, with the reason (" + gone.error + ")");
    } else check(false, "\"AB\" is two letters");
  }

  // --- a text in a box --------------------------------------------------------
  {
    Document d;
    FeatureId sk = 0;
    sketch::EntityId t = 0, b = 0, r = 0, top = 0, l = 0;
    using CT = sketch::ConstraintType;
    d.transact("sketch", [&] {
      sk = d.addSketch();
      auto* s = d.sketchOf(sk);
      b = s->addLine(10, 10, 70, 10);
      r = s->addLine(70, 10, 70, 40);
      top = s->addLine(70, 40, 10, 40);
      l = s->addLine(10, 40, 10, 10);
      for (auto id : {b, r, top, l}) s->setConstruction(id, true);
      s->constrain(CT::Coincident, {b, r}, {1, 0});
      s->constrain(CT::Coincident, {r, top}, {1, 0});
      s->constrain(CT::Coincident, {top, l}, {1, 0});
      s->constrain(CT::Coincident, {l, b}, {1, 0});
      s->constrain(CT::Horizontal, {b});
      s->constrain(CT::Horizontal, {top});
      s->constrain(CT::Vertical, {l});
      s->constrain(CT::Vertical, {r});
      t = s->addText(10, 10, "Hg", "DejaVu Sans", 10);
      s->setTextLayout(t, 1, 0);
      s->setTextBox(t, {b, r, top, l}, 1);
      s->constrain(CT::Coincident, {t, b}, {0, 0});
      s->solve();
    });
    // Where the letters are: the box round all of them, in the sketch.
    auto lettersBox = [&](Document& doc, double& x0, double& y0, double& x1, double& y1) {
      Bnd_Box box;
      for (const auto& pr : profilesOf(*doc.sketchOf(sk))) if (pr.textOwner == t) BRepBndLib::AddOptimal(pr.wire, box, Standard_False);
      if (box.IsVoid()) return false;
      double z0, z1;
      box.Get(x0, y0, z0, x1, y1, z1);
      return true;
    };
    double x0 = 0, y0 = 0, x1 = 0, y1 = 0;
    const bool drawn = lettersBox(d, x0, y0, x1, y1);
    check(drawn && std::fabs((x0 + x1) / 2 - 40) < 1e-6 && std::fabs((y0 + y1) / 2 - 25) < 1e-6,
          "a text set in the middle of its box is in the middle of it (" + std::to_string((x0 + x1) / 2) + ", " +
              std::to_string((y0 + y1) / 2) + ")");
    const double wide = x1 - x0, tall = y1 - y0;
    {
      double c[4][2];
      const bool ok = textCorners(*d.sketchOf(sk), t, c);
      check(ok && std::fabs(c[0][0] - x0) < 1e-6 && std::fabs(c[0][1] - y0) < 1e-6 && std::fabs(c[2][0] - x1) < 1e-6 &&
                std::fabs(c[2][1] - y1) < 1e-6,
            "and the corners given for it are the corners of its letters");
    }
    // Each side and corner of the box.
    struct At { int across, up; double cx, cy; const char* where; };
    for (const At& a : {At{0, 0, 10 + wide / 2, 10 + tall / 2, "bottom left"}, At{2, 2, 70 - wide / 2, 40 - tall / 2, "top right"},
                        At{1, 2, 40, 40 - tall / 2, "top middle"}, At{0, 1, 10 + wide / 2, 25, "middle left"}}) {
      d.transact("align", [&] {
        auto* s = d.sketchOf(sk);
        s->setTextLayout(t, a.across, 0);
        s->setTextBox(t, {b, r, top, l}, a.up);
      });
      double u0 = 0, v0 = 0, u1 = 0, v1 = 0;
      const bool ok = lettersBox(d, u0, v0, u1, v1);
      check(ok && std::fabs((u0 + u1) / 2 - a.cx) < 1e-6 && std::fabs((v0 + v1) / 2 - a.cy) < 1e-6,
            std::string("set at the ") + a.where + ", its letters touch that side of the box (" +
                std::to_string((u0 + u1) / 2) + ", " + std::to_string((v0 + v1) / 2) + ")");
    }
    d.transact("align", [&] { d.sketchOf(sk)->setTextLayout(t, 1, 0); d.sketchOf(sk)->setTextBox(t, {b, r, top, l}, 1); });
    // The box is geometry like any other: a dimension on it moves the text.
    sketch::ConstraintId width = 0;
    d.transact("dimension", [&] {
      auto* s = d.sketchOf(sk);
      s->constrain(CT::CoordinateX, {b}, {0}, 10);
      s->constrain(CT::CoordinateY, {b}, {0}, 10);
      width = s->constrain(CT::Distance, {b, b}, {0, 1}, 60);
      s->constrain(CT::Distance, {l, l}, {0, 1}, 30);
      s->solve();
    });
    check(d.sketchOf(sk)->lastDiagnosis().dof == 0, "the box dimensioned and pinned, nothing of the text is left loose (" +
                                                        std::to_string(d.sketchOf(sk)->lastDiagnosis().dof) + ")");
    d.transact("wider", [&] { d.sketchOf(sk)->setValue(width, 100); d.sketchOf(sk)->solve(); });
    const bool moved = lettersBox(d, x0, y0, x1, y1);
    check(moved && std::fabs((x0 + x1) / 2 - 60) < 1e-6 && std::fabs((y0 + y1) / 2 - 25) < 1e-6,
          "the box made 100 wide, the text goes to its new middle (" + std::to_string((x0 + x1) / 2) + ")");
    // Extruded, saved and loaded.
    d.transact("pad", [&] {
      const FeatureId pad = d.addPad(sk, 2, 0);
      Feature* f = d.feature(pad);
      f->setP("profile", -1);
      f->props["letters"] = "1";
      f->props["texts"] = std::to_string(t);
    });
    const double v = vol(d);
    const std::string path = (std::filesystem::temp_directory_path() / "fc_textbox.fcad").string();
    Document back;
    const bool round = saveDocument(d, path).ok && loadDocument(path, back).ok;
    const auto* e = round && back.sketchOf(sk) ? back.sketchOf(sk)->entity(t) : nullptr;
    check(e && e->textBox == std::vector<sketch::EntityId>{b, r, top, l} && e->textVAlign == 1 && e->textAlign == 1,
          "a text in a box saves and loads in its box");
    check(round && v > 1 && std::fabs(vol(back) - v) < 1e-6, "to the same solid (" + std::to_string(v) + ")");
    // Turned a quarter turn, the letters run up the edge they stand on.
    {
      sketch::Sketch s;
      const auto b2 = s.addLine(0, 0, 0, 60), r2 = s.addLine(0, 60, -30, 60), t2 = s.addLine(-30, 60, -30, 0),
                 l2 = s.addLine(-30, 0, 0, 0);
      const auto tx = s.addText(0, 0, "Hg", "DejaVu Sans", 10);
      s.setTextLayout(tx, 1, 0);
      s.setTextBox(tx, {b2, r2, t2, l2}, 1);
      double c[4][2];
      const bool ok = textCorners(s, tx, c);
      check(ok && std::fabs((c[0][0] + c[2][0]) / 2 + 15) < 1e-6 && std::fabs((c[0][1] + c[2][1]) / 2 - 30) < 1e-6 &&
                std::fabs(c[1][0] - c[0][0]) < 1e-6 && c[1][1] > c[0][1] + 1,
            "in a box turned a quarter turn the text is in the middle and reads up the page");
      // The same box drawn the other way round: the letters are not mirrored,
      // and still stand on the first edge with their heads to the third.
      sketch::Sketch m;
      const auto b3 = m.addLine(60, 0, 0, 0), r3 = m.addLine(0, 0, 0, 30), t3 = m.addLine(0, 30, 60, 30), l3 = m.addLine(60, 30, 60, 0);
      const auto tm = m.addText(0, 0, "Hg", "DejaVu Sans", 10);
      m.setTextLayout(tm, 0, 0);
      m.setTextBox(tm, {b3, r3, t3, l3}, 0);
      double q[4][2];
      const bool ok2 = textCorners(m, tm, q);
      check(ok2 && std::fabs(q[0][0]) < 1e-6 && std::fabs(q[0][1]) < 1e-6 && q[1][0] > 1 && q[3][1] > 1,
            "a box whose first edge was drawn right to left still has its text left to right, the right way up");
      // Out of its box it stays exactly where it stands.
      double before[4][2], after[4][2];
      textCorners(s, tx, before);
      const bool out = unboxText(s, tx);
      const bool still = textCorners(s, tx, after);
      bool same = out && still && s.entity(tx)->textBox.empty();
      for (int i = 0; i < 4 && same; ++i) same = std::fabs(before[i][0] - after[i][0]) < 1e-6 && std::fabs(before[i][1] - after[i][1]) < 1e-6;
      check(same, "a text taken out of its box stays where it stands");
      // And a box that loses a line is no box.
      sketch::Sketch g;
      const auto b4 = g.addLine(0, 0, 60, 0), r4 = g.addLine(60, 0, 60, 30), t4 = g.addLine(60, 30, 0, 30), l4 = g.addLine(0, 30, 0, 0);
      const auto tg = g.addText(0, 0, "Hg", "DejaVu Sans", 10);
      g.setTextBox(tg, {b4, r4, t4, l4}, 1);
      check(g.textOfFrame(t4) == tg, "a line of the box knows the text it frames");
      g.removeEntity(r4);
      check(g.entity(tg) && g.entity(tg)->textBox.empty() && g.textOfFrame(t4) == 0, "a box that has lost a line is no longer a box");
    }
  }

  // --- a word on a disc: the disc alone is the disc with the word cut out ------
  {
    Document d;
    FeatureId sk = 0;
    d.transact("sketch", [&] {
      sk = d.addSketch();
      d.sketchOf(sk)->addCircle(0, 0, 40);
      d.sketchOf(sk)->addText(-25, -5, "BOLT 8", "DejaVu Sans", 10);
    });
    const auto regions = profilesOf(*d.sketchOf(sk));
    int disc = -1, letters = 0, middles = 0;
    for (std::size_t i = 0; i < regions.size(); ++i) {
      if (regions[i].textOwner) ++letters;
      else if (regions[i].inner.empty() && int(i) > 0) ++middles;
      else if (disc < 0) disc = int(i);
    }
    check(disc == 0 && letters == 5 && regions[0].inner.size() == 5,
          "a word on a disc: the disc has each letter as a hole (" + std::to_string(regions.size()) + " regions, " +
              std::to_string(letters) + " letters, " + std::to_string(disc < 0 ? 0 : regions[std::size_t(disc)].inner.size()) + " holes)");
    check(middles == 5, "and the middles of B, O and 8 are regions of their own (" + std::to_string(middles) + ")");
    const auto t0 = std::chrono::steady_clock::now();
    FeatureId pad = 0;
    const auto rep = d.transact("pad", [&] { pad = d.addPadEx(sk, 5, 0, 0, 0, 0); });
    const double took = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    const double solid = M_PI * 40 * 40 * 5;
    const double got = d.body().isNull() ? 0 : measuredVolume(d.body().shape()).Mass();
    check(rep.ok && got > 0 && got < solid - 1, "extruded by its disc alone it is the disc with the word cut through (" +
                                                    std::to_string(got) + " of " + std::to_string(solid) + ", " + rep.error + ")");
    check(took < 4000, "in " + std::to_string(took) + " ms");

    // Every region of it picked -- the disc, the letters and their middles --
    // is the plain disc again, and no slower: one outline, not eleven prisms
    // joined wall to wall.
    Document all;
    FeatureId s2 = 0;
    all.transact("sketch", [&] {
      s2 = all.addSketch();
      all.sketchOf(s2)->addCircle(0, 0, 40);
      all.sketchOf(s2)->addText(-25, -5, "BOLT 8", "DejaVu Sans", 10);
    });
    std::string every;
    for (std::size_t i = 0; i < regions.size(); ++i) every += (i ? "," : "") + std::to_string(i);
    const auto t1 = std::chrono::steady_clock::now();
    const auto rep2 = all.transact("pad", [&] {
      const FeatureId p2 = all.addPad(s2, 5, 0);
      all.feature(p2)->setP("profile", -1);
      all.feature(p2)->props["profiles"] = every;
    });
    const double took2 = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t1).count();
    const double got2 = all.body().isNull() ? 0 : measuredVolume(all.body().shape()).Mass();
    check(rep2.ok && std::fabs(got2 - solid) < 1e-3 * solid, "with every region of it picked it is the whole disc (" +
                                                               std::to_string(got2) + " of " + std::to_string(solid) + ", " + rep2.error + ")");
    check(took2 < 1000, "in " + std::to_string(took2) + " ms");
  }

  // --- text is quick enough to type and to drag ------------------------------
  //
  // The Text dialog shows the text in the sketch as it is typed, and a text
  // dragged about is laid out at every frame. Measuring a line of text by the
  // exact bounds of every curve of it took the better part of a second, at
  // every key.
  {
    sketch::Sketch s;
    const auto b = s.addLine(0, 0, 120, 0), r = s.addLine(120, 0, 120, 30), t = s.addLine(120, 30, 0, 30), l = s.addLine(0, 30, 0, 0);
    const auto tx = s.addText(0, 0, "Hello", "DejaVu Sans", 10);
    s.setTextLayout(tx, 1, 0);
    s.setTextBox(tx, {b, r, t, l}, 1);
    auto msSince = [](std::chrono::steady_clock::time_point t0) {
      return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    };
    {
      double c[4][2];
      textCorners(s, tx, c);                       // the font is found and opened once, not timed
    }
    const int n = 12;
    auto t0 = std::chrono::steady_clock::now();
    std::size_t letters = 0;
    for (int i = 0; i < n; ++i) {
      s.setTextProps(tx, "Bracket No. " + std::to_string(100 + i), "DejaVu Sans", 10, 0, false, false);
      double c[4][2];
      textCorners(s, tx, c);
      letters += textOutlines(s, tx).size();
      letters += profilesOf(s).size();
    }
    const double typed = msSince(t0) / n;
    check(letters > 0 && typed < 60, "a new line of text is measured, drawn and made into letters in " + std::to_string(typed) +
                                         " ms (it is done at every key typed)");
    t0 = std::chrono::steady_clock::now();
    for (int i = 0; i < n; ++i) {
      s.transformEntities({b, r, t, l, tx}, 0, 0, 0, 1, 0.5, 0.25);
      letters += textOutlines(s, tx).size();
      letters += profilesOf(s).size();
    }
    const double dragged = msSince(t0) / n;
    check(dragged < 40, "and laid out where its box has been dragged to in " + std::to_string(dragged) + " ms (done at every frame of a drag)");
    t0 = std::chrono::steady_clock::now();
    for (int i = 0; i < 200; ++i) {
      letters += textOutlines(s, tx).size();
      letters += profilesOf(s).size();
    }
    const double still = msSince(t0) / 200;
    check(still < 2, "a text that has not changed is not laid out again (" + std::to_string(still) + " ms a look)");
  }

  // --- text on a path ------------------------------------------------------
  {
    Document d;
    FeatureId sk = 0;
    sketch::EntityId t = 0, arc = 0;
    d.transact("sketch", [&] {
      sk = d.addSketch();
      auto* s = d.sketchOf(sk);
      arc = s->addArc(0, 0, 50, M_PI / 6, 5 * M_PI / 6);     // over the top, left to right... CCW
      s->setConstruction(arc, true);
      t = s->addText(50 * std::cos(M_PI / 2), 50 * std::sin(M_PI / 2), "HI", "DejaVu Sans", 8);
      s->setTextLayout(t, 1, arc);
      s->constrain(sketch::ConstraintType::PointOnObject, {t, arc}, {0, 0});
    });
    const auto profs = profilesOf(*d.sketchOf(sk));
    int letters = 0;
    bool onArc = true;
    for (const auto& pr : profs) {
      if (pr.textOwner != t) continue;
      ++letters;
      Bnd_Box b;
      BRepBndLib::Add(pr.wire, b);
      double x0, y0, z0, x1, y1, z1;
      b.Get(x0, y0, z0, x1, y1, z1);
      const double r = std::hypot((x0 + x1) / 2, (y0 + y1) / 2);
      if (r < 50 - 1 || r > 50 + 10) onArc = false;   // letters stand on the arc, outside it
    }
    check(letters == 2, "text on an arc is still letter profiles");
    check(onArc, "and the letters sit on the arc, not on a straight line");
    d.transact("pad", [&] { d.addPad(sk, 2, 0); });
    check(vol(d) > 10, "and extrude");
    const std::string path = (std::filesystem::temp_directory_path() / "fc_textpath.fcad").string();
    Document back;
    check(saveDocument(d, path).ok && loadDocument(path, back).ok, "text on a path saves and loads");
    const auto* e = back.sketchOf(sk) ? back.sketchOf(sk)->entity(t) : nullptr;
    check(e && e->textPath == arc && e->textAlign == 1, "still on its path, still centred");
    check(std::fabs(vol(back) - vol(d)) < 1e-6, "to the same solid");
  }

  // --- a design in inches -------------------------------------------------
  {
    Document d;
    d.transact("units", [&] { d.setProp("units", "in"); });
    check(d.units() == "in", "a design can be in inches");
    d.transact("w", [&] { d.setUserParameter("w", "2"); });
    check(std::fabs(d.userParameters()[0].value - 50.8) < 1e-9, "a bare 2 is two inches, 50.8 mm");
    d.transact("x", [&] { d.setUserParameter("x", "w + 1"); });
    d.transact("y", [&] { d.setUserParameter("y", "w * 2"); });
    d.transact("z", [&] { d.setUserParameter("z", "w + 10 mm"); });
    auto val = [&](const char* n) { for (auto& q : d.userParameters()) if (q.name == n) return q.value; return -1.0; };
    check(std::fabs(val("x") - 76.2) < 1e-9, "w + 1 adds an INCH (" + std::to_string(val("x")) + ")");
    check(std::fabs(val("y") - 101.6) < 1e-9, "w * 2 doubles it (" + std::to_string(val("y")) + ")");
    check(std::fabs(val("z") - 60.8) < 1e-9, "and an explicit unit is that unit");
    FeatureId box = 0;
    d.transact("box", [&] { box = d.addBox(10, 10, 10); });
    check(d.setParamExpression(box, "dz", "1").empty() && std::fabs(d.feature(box)->p("dz") - 25.4) < 1e-9,
          "a feature value typed as 1 is one inch");
    check(d.setParamExpression(box, "dz", "w / 2").empty() && std::fabs(d.feature(box)->p("dz") - 25.4) < 1e-9,
          "and w / 2 is one inch too");
    d.undo(); d.undo(); d.undo(); d.undo(); d.undo();
    d.undo();
    check(d.units() == "mm", "undo takes the unit change back");
    d.redo();
    check(d.units() == "in", "and redo brings it back");
    const std::string path = (std::filesystem::temp_directory_path() / "fc_units.fcad").string();
    Document back;
    check(saveDocument(d, path).ok && loadDocument(path, back).ok && back.units() == "in", "the unit is saved with the design");
    Document mm;
    mm.transact("w", [&] { mm.setUserParameter("w", "2"); });
    check(std::fabs(mm.userParameters()[0].value - 2) < 1e-12, "a new design is back in mm");
  }

  // --- files: export every format, import into the model ------------------
  {
    namespace fs = std::filesystem;
    const fs::path dir = fs::temp_directory_path() / "fc_files";
    fs::create_directories(dir);
    Document d;
    d.transact("box", [&] { d.addBox(40, 30, 20); });
    d.transact("cyl", [&] { d.addSphere(gp_Pnt(100, 0, 0), 10, 0); });
    const double v = vol(d);
    const auto file = [&](const char* n) { return (dir / n).string(); };
    check(exportSTEP(file("a.step"), d.body()), "STEP export");
    check(exportIGES(file("a.iges"), d.body()), "IGES export");
    check(exportBREP(file("a.brep"), d.body()), "BREP export");
    check(exportOBJ(file("a.obj"), d.body()) && fs::file_size(file("a.obj")) > 1000, "OBJ export");
    check(export3MF(file("a.3mf"), d.body()) && fs::file_size(file("a.3mf")) > 1000, "3MF export");
    {
      std::ifstream z(file("a.3mf"), std::ios::binary);
      char pk[2] = {0, 0};
      z.read(pk, 2);
      check(pk[0] == 'P' && pk[1] == 'K', "and the 3MF is a zip");
    }
    {
      // A solid goes out closed: the points its faces share along an edge
      // are one point each, not one for each face.
      fc::mesh::TriMesh obj, mf;
      const bool read = fc::mesh::readFile(file("a.obj"), obj) && fc::mesh::readFile(file("a.3mf"), mf);
      const fc::mesh::Measure a = fc::mesh::measure(obj), b = fc::mesh::measure(mf);
      check(read && a.closed && b.closed && a.pieces == 2 && b.pieces == 2 && std::fabs(a.volume - v) < 0.02 * v &&
                std::fabs(b.volume - v) < 0.02 * v,
            "the OBJ and the 3MF read back closed, two pieces of the bodies' volume (" + std::to_string(a.volume) + ", " +
                std::to_string(b.volume) + " of " + std::to_string(v) + ")");
    }
    check(exportSTL(file("a.stl"), d.body()), "STL export");
    {
      // The closed skins of a mesh file come out of the healing as solids,
      // and are reported as the solids they are.
      TopoDS_Shape s;
      const auto rep = readHealed(file("a.stl"), s);
      int made = 0;
      if (!s.IsNull()) for (TopExp_Explorer e(s, TopAbs_SOLID); e.More(); e.Next()) ++made;
      check(rep.ok && made == 2 && rep.solids == 2 && rep.surfaces == 0,
            "reading the STL of two bodies back gives two solids, and says so (" + std::to_string(rep.solids) + " solids, " + std::to_string(rep.surfaces) + " surfaces, " + std::to_string(made) + " made)");
      Document m;
      m.transact("import", [&] { m.addImport(shapeToText(s), file("a.stl")); });
      check(solids(m) == 2 && std::fabs(vol(m) - v) < v * 1e-2, "and an Import of it has the volume of the two, not its negative (" + std::to_string(vol(m)) + " of " + std::to_string(v) + ")");
    }
    for (const char* n : {"a.step", "a.iges", "a.brep"}) {
      Document m;
      TopoDS_Shape s;
      const auto rep = readHealed(file(n), s);
      check(rep.ok && rep.solids == 2, std::string("reading ") + n + " back finds both solids");
      m.transact("import", [&] { m.addImport(shapeToText(s), file(n)); });
      check(std::fabs(vol(m) - v) < v * 1e-4, std::string("and an Import of ") + n + " has the same volume");
      check(solids(m) == 2, "as two bodies");
      if (std::string(n) == "a.brep") {
        // The imported faces are addressable, so a feature can build on them.
        m.transact("fillet", [&] { m.addBox(10, 10, 10, gp_Pnt(200, 0, 0)); });
        const std::string path = file("imp.fcad");
        Document back;
        const auto sr = saveDocument(m, path);
        const auto lr = sr.ok ? loadDocument(path, back) : sr;
        check(lr.ok, "a design with an import saves and loads" + (lr.ok ? std::string() : ": " + lr.error));
        if (!lr.ok || back.features().empty()) return 1;
        check(std::fabs(vol(back) - vol(m)) < 1e-6, "and the import comes back from inside the file");
        check(back.features().front().name == "a", "named after its file");
      }
    }
    {
      TopoDS_Shape s;
      check(readHealed(file("a.stl"), s).ok, "an STL can be imported too");
    }
  }

  // --- DXF: a sketch out and back in ---------------------------------------
  {
    const std::string path = (std::filesystem::temp_directory_path() / "fc_sketch.dxf").string();
    sketch::Sketch a;
    square(a, 0, 0, 40, 30);
    a.addCircle(20, 15, 5);
    a.addArc(80, 0, 10, 0, M_PI / 2);
    a.addText(0, -20, "Hi", "DejaVu Sans", 6);
    const auto la = a.addLine(-50, 0, -50, 50);
    a.setConstruction(la, true);
    check(exportSketchDXF(a, path), "a sketch exports as DXF");
    sketch::Sketch b;
    const auto rep = importDXF(b, path);
    check(rep.ok && rep.entities == 8, "and reads back with every entity (" + std::to_string(rep.entities) + ")");
    check(rep.joined >= 4, "its square's corners joined (" + std::to_string(rep.joined) + ")");
    int squares = 0, holes = 0;
    for (const auto& pr : profilesOf(b)) if (!pr.textOwner) { ++squares; holes += int(pr.inner.size()); }
    check(squares == 2 && holes == 1, "so the plate and its hole are profiles again (" + std::to_string(squares) + ")");
    bool constr = false, text = false;
    for (const auto& e : b.entities()) {
      if (e.construction && e.type == sketch::GeomType::Line) constr = true;
      if (e.type == sketch::GeomType::Text && e.text == "Hi") text = true;
    }
    check(constr && text, "construction stays construction, and text stays text");
    // A hand-written LWPOLYLINE with a bulge: a slot.
    const std::string slot = (std::filesystem::temp_directory_path() / "fc_slot.dxf").string();
    {
      std::ofstream o(slot);
      o << "0\nSECTION\n2\nHEADER\n9\n$INSUNITS\n70\n1\n0\nENDSEC\n"
        << "0\nSECTION\n2\nENTITIES\n0\nLWPOLYLINE\n8\n0\n90\n4\n70\n1\n"
        << "10\n0\n20\n0\n10\n2\n20\n0\n42\n1\n10\n2\n20\n1\n10\n0\n20\n1\n42\n1\n0\nENDSEC\n0\nEOF\n";
    }
    sketch::Sketch c;
    const auto rs = importDXF(c, slot);
    check(rs.ok && rs.entities == 4, "a polyline with bulges becomes lines and arcs");
    const auto ps = profilesOf(c);
    double area = 0;
    if (ps.size() == 1) {
      GProp_GProps g;
      BRepGProp::SurfaceProperties(BRepBuilderAPI_MakeFace(ps[0].wire).Face(), g);
      area = g.Mass();
    }
    const double want = (2 * 1 + M_PI * 0.25) * 25.4 * 25.4;
    check(std::fabs(area - want) < want * 1e-6, "an inch slot, in mm (" + std::to_string(area) + " vs " + std::to_string(want) + ")");
  }

  // --- bodies: combine, remove, move some, split ---------------------------
  {
    Document d;
    FeatureId a = 0, b = 0;
    d.transact("a", [&] { a = d.addBoxAt(0, 0, 0, 20, 20, 20, 0); });
    d.transact("b", [&] { b = d.addBoxAt(10, 10, 10, 20, 20, 20, 0); });
    check(solids(d) == 2 && d.bodies().size() == 2, "two overlapping bodies");
    FeatureId c = 0;
    d.transact("join", [&] { c = d.addCombine(a, {b}, 0, false); });
    check(solids(d) == 1 && std::fabs(vol(d) - (8000 + 8000 - 1000)) < 1e-6, "Combine/Join makes one body of the union");
    d.undo();
    d.transact("cut", [&] { d.addCombine(a, {b}, 1, true); });
    check(solids(d) == 2 && std::fabs(vol(d) - (8000 - 1000 + 8000)) < 1e-6, "Combine/Cut with Keep Tools: the tool stays");
    d.undo();
    d.transact("common", [&] { d.addCombine(a, {b}, 2, false); });
    check(solids(d) == 1 && std::fabs(vol(d) - 1000) < 1e-6, "Combine/Intersect keeps the overlap");
    d.undo();
    d.transact("remove", [&] { d.addRemoveBodies({b}); });
    check(solids(d) == 1 && std::fabs(vol(d) - 8000) < 1e-6, "Remove takes a body out");
    d.undo();
    // Move one body only, and rotate it.
    d.transact("move b", [&] { d.addMoveEx(gp_Vec(100, 0, 0), gp_Dir(0, 0, 1), gp_Pnt(), 0, false, {b}); });
    {
      Bnd_Box bb; BRepBndLib::Add(d.body().shape(), bb);
      double x1, y1, z1, x2, y2, z2; bb.Get(x1, y1, z1, x2, y2, z2);
      check(std::fabs(x1) < 1e-6 && std::fabs(x2 - 130) < 1e-6, "moving one body leaves the other where it was");
    }
    d.undo();
    d.transact("rotate", [&] { d.addMoveEx(gp_Vec(), gp_Dir(0, 0, 1), gp_Pnt(0, 0, 0), M_PI / 2, false, {a}); });
    {
      Bnd_Box bb; BRepBndLib::Add(d.body().shape(), bb);
      double x1, y1, z1, x2, y2, z2; bb.Get(x1, y1, z1, x2, y2, z2);
      check(std::fabs(x1 + 20) < 1e-6, "a body turns 90 degrees about Z (" + std::to_string(x1) + ")");
    }
    d.undo();
    d.transact("copy", [&] { d.addMoveEx(gp_Vec(0, 100, 0), gp_Dir(0, 0, 1), gp_Pnt(), 0, true, {a}); });
    check(solids(d) == 3 && std::fabs(vol(d) - 24000) < 1e-6, "Create Copy makes a new body");
    d.undo();
    // Split body B by a face of A: A's top face at z = 20 cuts B in two.
    const ElementKey aTop = faceAt(d, gp_Pnt(10, 10, 20));
    check(aTop.feature == a, "A's top face is addressable");
    d.transact("split", [&] { d.addSplitBodyByFace(aTop, true); });
    check(solids(d) == 3 && std::fabs(vol(d) - 16000) < 1e-6, "Split Body by a face cuts the other body in two (" + std::to_string(solids(d)) + ")");
  }

  // --- faces: delete, split -------------------------------------------------
  {
    Document d;
    FeatureId box = 0, sk = 0;
    d.transact("box", [&] { box = d.addBox(40, 30, 20); });
    d.transact("sketch", [&] {
      sk = d.addSketch();
      d.setSketchPlaneOnFace(sk, topOf(d, box));
      d.sketchOf(sk)->addCircle(20, 15, 5);
    });
    d.transact("hole", [&] { d.addPad(sk, -20, 2); });
    const double full = 40 * 30 * 20;
    check(std::fabs(vol(d) - (full - M_PI * 25 * 20)) < 1e-3, "a box with a hole through it");
    ElementKey bore;
    for (const auto& k : d.body().keys()) {
      if (k.kind != Kind::Face) continue;
      Resolved r = d.body().resolve(k);
      if (r.conf != Confidence::Lost && !r.shapes.empty() &&
          BRepAdaptor_Surface(TopoDS::Face(r.shapes.front())).GetType() == GeomAbs_Cylinder) bore = k;
    }
    if (!bore.feature) {
      int cyl = 0, named = 0;
      for (TopExp_Explorer e(d.body().shape(), TopAbs_FACE); e.More(); e.Next())
        if (BRepAdaptor_Surface(TopoDS::Face(e.Current())).GetType() == GeomAbs_Cylinder) {
          ++cyl;
          ElementKey k;
          if (d.body().keyOf(e.Current(), k)) { ++named; bore = k; }
        }
      std::printf("    cylinder faces %d, named %d, keys %zu\n", cyl, named, d.body().keys().size());
    }
    check(bore.feature != 0, "its bore is a named face");
    d.transact("delete", [&] { d.addDeleteFaces({bore}); });
    check(std::fabs(vol(d) - full) < 1e-3, "Delete Face removes the hole and heals the box");
    d.undo();
    const int n0 = faces(d);
    d.transact("splitface", [&] { d.addSplitFaces({topOf(d, box)}, ElementKey(), gp_Pnt(10, 0, 0), gp_Dir(1, 0, 0)); });
    check(faces(d) == n0 + 1, "Split Face cuts the top face in two along a plane (" + std::to_string(faces(d) - n0) + ")");
    check(std::fabs(vol(d) - (full - M_PI * 25 * 20)) < 1e-3, "without changing the solid");
  }

  // --- fillet and chamfer variants -----------------------------------------
  {
    auto build = [](auto&& op) {
      Document d;
      d.transact("box", [&] { d.addBox(40, 30, 20); });
      const ElementKey e = edgeAt(d, gp_Pnt(20, 0, 20));
      d.transact("blend", [&] { op(d, e); });
      return std::make_pair(e.seed != 0, vol(d));
    };
    const double full = 40 * 30 * 20;
    const auto c1 = build([](Document& d, const ElementKey& e) { d.addFilletEx({e}, 0, 4, 4, false); });
    const auto c2 = build([](Document& d, const ElementKey& e) { d.addFilletEx({e}, 2, 2, 6, false); });
    const auto c3 = build([](Document& d, const ElementKey& e) { d.addFilletEx({e}, 1, 4 * std::sqrt(2.0), 0, false); });
    check(c1.first && std::fabs(c1.second - (full - (16 - M_PI * 4) * 40)) < 1e-3, "constant fillet r 4");
    check(c2.second < full && std::fabs(c2.second - c1.second) > 1, "a variable 2 -> 6 fillet is a different shape");
    check(std::fabs(c3.second - c1.second) < 1e-3, "a chord of 4 sqrt 2 on a square edge is radius 4");
    const auto h1 = build([](Document& d, const ElementKey& e) { d.addChamferEx({e}, 0, 3, 3, 0, false, false); });
    const auto h2 = build([](Document& d, const ElementKey& e) { d.addChamferEx({e}, 1, 2, 6, 0, false, false); });
    const auto h3 = build([](Document& d, const ElementKey& e) { d.addChamferEx({e}, 2, 3, 0, M_PI / 4, false, false); });
    check(std::fabs(h1.second - (full - 4.5 * 40)) < 1e-3, "equal chamfer 3");
    check(std::fabs(h2.second - (full - 6 * 40)) < 1e-3, "two-distance chamfer 2 x 6");
    check(std::fabs(h3.second - h1.second) < 1e-3, "distance 3 at 45 degrees is the equal chamfer");
  }

  // --- extrude options -----------------------------------------------------
  {
    auto extrude = [](auto&& tweak) {
      Document d;
      FeatureId sk = 0, pad = 0;
      d.transact("sketch", [&] { sk = d.addSketch(); square(*d.sketchOf(sk), 0, 0, 20, 20); });
      d.transact("pad", [&] { pad = d.addPad(sk, 10, 0); tweak(d, *d.feature(pad)); });
      return d;
    };
    {
      Document d = extrude([](Document&, Feature& f) { f.setP("taper", 10 * M_PI / 180); });
      const double a = 20 - 2 * 10 * std::tan(10 * M_PI / 180);
      const double want = 10.0 / 3 * (400 + a * a + 20 * a);
      check(std::fabs(vol(d) - want) < 1e-3, "a 10 degree taper makes a frustum (" + std::to_string(vol(d)) + " vs " + std::to_string(want) + ")");
    }
    {
      Document d = extrude([](Document&, Feature& f) { f.setP("thin", 1); f.setP("thinT", 2); f.setP("thinSide", 0); });
      check(std::fabs(vol(d) - (400 - 256) * 10) < 1e-6, "a thin extrude is a 2 mm wall inside the outline");
    }
    {
      Document d = extrude([](Document&, Feature& f) { f.setP("thin", 1); f.setP("thinT", 2); f.setP("thinSide", 1); });
      check(std::fabs(vol(d) - (576 - 400) * 10) < 1e-6, "or outside it");
    }
    {
      Document d = extrude([](Document&, Feature& f) { f.setP("start", 5); });
      Bnd_Box b; BRepBndLib::Add(d.body().shape(), b);
      double x1, y1, z1, x2, y2, z2; b.Get(x1, y1, z1, x2, y2, z2);
      check(std::fabs(z1 - 5) < 1e-6 && std::fabs(z2 - 15) < 1e-6, "a start offset lifts it off the sketch plane");
    }
    {
      Document d;
      FeatureId box = 0, sk = 0, pad = 0;
      d.transact("box", [&] { box = d.addBoxAt(50, 0, 0, 10, 10, 30, 0); });
      d.transact("sketch", [&] { sk = d.addSketch(); square(*d.sketchOf(sk), 0, 0, 20, 20); });
      const ElementKey top = topOf(d, box);
      d.transact("pad", [&] {
        pad = d.addPadEx(sk, 10, 0, 4, 0, -1);
        d.feature(pad)->refs = {top};
        d.feature(pad)->props["to"] = "1";
      });
      check(std::fabs(zmax(d) - 30) < 1e-6 && std::fabs(vol(d) - (3000 + 400 * 30)) < 1e-6, "To Object stops at the face it was told to");
      d.transact("taller", [&] { d.feature(box)->setP("dz", 45); });
      check(std::fabs(vol(d) - (4500 + 400 * 45)) < 1e-6, "and follows it when that face moves");
    }
  }

  // --- revolve legs, sweep options, ordered loft ---------------------------
  {
    auto revolved = [](int extent, double a, double a2) {
      Document d;
      FeatureId sk = 0, rv = 0;
      d.transact("sk", [&] { sk = d.addSketch(); square(*d.sketchOf(sk), 10, 0, 5, 5); });
      d.transact("rev", [&] {
        rv = d.addRevolve(sk, gp_Pnt(), gp_Dir(0, 1, 0), a, 0);
        d.feature(rv)->setP("extent", extent);
        d.feature(rv)->setP("angle2", a2);
      });
      return vol(d);
    };
    const double full = M_PI * (15 * 15 - 10 * 10) * 5;
    check(std::fabs(revolved(0, 2 * M_PI, 0) - full) < 1e-3, "a full revolve");
    check(std::fabs(revolved(1, M_PI, 0) - full / 2) < 1e-3, "a symmetric 180 is half of it");
    check(std::fabs(revolved(2, M_PI / 2, M_PI / 4) - full * 3 / 8) < 1e-3, "two sides of 90 and 45 add up");
    {
      Document d;
      FeatureId prof = 0, path = 0;
      d.transact("prof", [&] { prof = d.addSketch(); d.sketchOf(prof)->addCircle(0, 0, 4); });
      d.transact("path", [&] {
        path = d.addSketch();
        d.setSketchPlane(path, gp_Pnt(), gp_Dir(0, -1, 0), gp_Dir(1, 0, 0));
        d.sketchOf(path)->addLine(0, 0, 0, 50);
      });
      d.transact("sweep", [&] { const auto id = d.addSweep(prof, path, false, 0); d.feature(id)->setP("scale", 0.5); });
      const double want = M_PI / 3 * 50 * (16 + 4 + 8);   // a frustum, radius 4 to 2
      check(std::fabs(vol(d) - want) < want * 1e-3, "a sweep scaled to half at the end is a frustum (" + std::to_string(vol(d)) + " vs " + std::to_string(want) + ")");
    }
    {
      Document d;
      FeatureId a = 0, b = 0;
      d.transact("a", [&] { a = d.addSketch(); square(*d.sketchOf(a), -10, -10, 20, 20); });
      d.transact("b", [&] {
        b = d.addSketch();
        d.setSketchPlane(b, gp_Pnt(0, 0, 30), gp_Dir(0, 0, 1), gp_Dir(1, 0, 0));
        square(*d.sketchOf(b), -5, -5, 10, 10);
      });
      d.transact("loft", [&] {
        const auto id = d.addLoft({});
        d.feature(id)->props["sections"] = "p" + std::to_string(a) + ":0,p" + std::to_string(b) + ":0";
        d.feature(id)->setP("ruled", 1);
      });
      const double want = 30.0 / 3 * (400 + 100 + 200);
      check(std::fabs(vol(d) - want) < 1e-3, "a ruled loft between two squares is a frustum");
    }
  }

  // --- holes at points, emboss, rib, thread --------------------------------
  {
    Document d;
    FeatureId box = 0, sk = 0;
    std::uint64_t p1 = 0, p2 = 0;
    d.transact("box", [&] { box = d.addBox(40, 30, 20); });
    d.transact("sk", [&] {
      sk = d.addSketch();
      d.setSketchPlaneOnFace(sk, topOf(d, box));
      p1 = d.sketchOf(sk)->addPoint(10, 10);
      p2 = d.sketchOf(sk)->addPoint(30, 15);
    });
    const double full = 40 * 30 * 20;
    d.transact("holes", [&] { d.addPointHoles(sk, {p1, p2}, 0, 6, 0, 0, 0, 0, 0, false); });
    check(std::fabs(vol(d) - (full - 2 * M_PI * 9 * 20)) < 1e-3, "through holes at two sketch points");
    d.undo();
    const double tip = 3 / std::tan(59 * M_PI / 180);
    d.transact("blind", [&] { d.addPointHoles(sk, {p1}, 0, 6, 10, 0, 0, 0, 118 * M_PI / 180, false); });
    check(std::fabs(vol(d) - (full - M_PI * 9 * 10 - M_PI * 9 * tip / 3)) < 1e-3, "a blind hole with a 118 degree drill point");
    d.undo();
    d.transact("cbore", [&] { d.addPointHoles(sk, {p1}, 1, 6, 0, 11, 4, 0, 0, false); });
    check(std::fabs(vol(d) - (full - M_PI * 9 * 20 - M_PI * (30.25 - 9) * 4)) < 1e-3, "a counterbored one");
  }
  {
    Document d;
    FeatureId box = 0, sk = 0;
    d.transact("box", [&] { box = d.addBox(40, 30, 20); });
    d.transact("sk", [&] { sk = d.addSketch(); d.setSketchPlaneOnFace(sk, topOf(d, box)); square(*d.sketchOf(sk), 5, 5, 10, 10); });
    const double full = 40 * 30 * 20;
    const ElementKey top = topOf(d, box);
    d.transact("emboss", [&] { d.addEmboss(sk, {0}, top, 2, false); });
    check(std::fabs(vol(d) - (full + 200)) < 1e-3, "emboss raises the profile 2 off the face");
    {
      // Moved along the sketch's X and turned: the boss goes with it.
      const gp_Pln pl = d.sketchPlane(sk);
      const gp_Pnt before = pl.Location().Translated(gp_Vec(pl.Position().XDirection()) * 10 + gp_Vec(pl.Position().YDirection()) * 10 + gp_Vec(pl.Axis().Direction()) * 1);
      BRepClass3d_SolidClassifier was(d.body().shape(), before, 1e-7);
      const FeatureId em = d.features().back().id;
      d.transact("shift", [&] { d.feature(em)->setP("shiftX", 15); d.feature(em)->setP("rotate", M_PI / 4); });
      d.recompute();
      const gp_Pnt after = before.Translated(gp_Vec(pl.Position().XDirection()) * 15);
      BRepClass3d_SolidClassifier old(d.body().shape(), before, 1e-7), now(d.body().shape(), after, 1e-7);
      check(was.State() == TopAbs_IN && old.State() == TopAbs_OUT && now.State() == TopAbs_IN && std::fabs(vol(d) - (full + 200)) < 1e-3,
            "an emboss moved and turned on its face takes its boss along");
      d.undo();     // the move, so the undo below takes the emboss away as before
    }
    d.undo();
    d.transact("deboss", [&] { d.addEmboss(sk, {0}, top, 2, true); });
    check(std::fabs(vol(d) - (full - 200)) < 1e-3, "deboss sinks it 2 in");
  }
  {
    Document d;
    FeatureId sk = 0;
    d.transact("cyl", [&] { d.addCylinder(0, 0, 0, 20, 40); });
    const double v0 = vol(d);
    ElementKey side;
    for (const auto& k : d.body().keys()) {
      if (k.kind != Kind::Face) continue;
      Resolved r = d.body().resolve(k);
      if (r.conf != Confidence::Lost && !r.shapes.empty() &&
          BRepAdaptor_Surface(TopoDS::Face(r.shapes.front())).GetType() == GeomAbs_Cylinder) side = k;
    }
    d.transact("sk", [&] {
      sk = d.addSketch();
      d.setSketchPlane(sk, gp_Pnt(0, -30, 0), gp_Dir(0, -1, 0), gp_Dir(1, 0, 0));
      square(*d.sketchOf(sk), -5, 15, 10, 10);
    });
    d.transact("emboss", [&] { d.addEmboss(sk, {0}, side, 2, false); });
    check(vol(d) - v0 > 150 && vol(d) - v0 < 250, "emboss follows a curved face (" + std::to_string(vol(d) - v0) + ")");
    d.undo();
    d.transact("thread", [&] { d.addThread(side, 2.5, 20, true, true, "M40x2.5"); });
    check(v0 - vol(d) > 50 && v0 - vol(d) < 0.2 * v0, "a modelled thread cuts a helical groove (" + std::to_string(v0 - vol(d)) + ")");
    d.undo();
    d.transact("cosmetic", [&] { d.addThread(side, 2.5, 20, true, false, "M40x2.5"); });
    check(std::fabs(vol(d) - v0) < 1e-9, "a cosmetic thread changes no geometry");
  }
  {
    // A U channel and a rib across it.
    Document d;
    FeatureId a = 0, b = 0, c = 0, sk = 0;
    d.transact("floor", [&] { a = d.addBoxAt(0, 0, 0, 40, 20, 4, 0); });
    d.transact("wall1", [&] { b = d.addBoxAt(0, 0, 0, 4, 20, 20, 1); });
    d.transact("wall2", [&] { c = d.addBoxAt(36, 0, 0, 4, 20, 20, 1); });
    (void)a; (void)b; (void)c;
    const double v0 = vol(d);
    std::uint64_t line = 0;
    d.transact("sk", [&] {
      sk = d.addSketch();
      d.setSketchPlane(sk, gp_Pnt(0, 10, 0), gp_Dir(0, -1, 0), gp_Dir(1, 0, 0));
      line = d.sketchOf(sk)->addLine(4, 15, 36, 15);
    });
    const auto rep = d.transact("rib", [&] { d.addRib(sk, {line}, 2, 0, false); });
    check(rep.ok && vol(d) - v0 > 300, "a rib fills down from its curve to the floor (" + std::to_string(vol(d) - v0) + (rep.ok ? "" : ", " + rep.error) + ")");
  }

  // --- patterns of features and bodies ------------------------------------
  {
    Document d;
    FeatureId box = 0, sk = 0, hole = 0;
    d.transact("box", [&] { box = d.addBox(60, 20, 10); });
    d.transact("sk", [&] { sk = d.addSketch(); d.setSketchPlaneOnFace(sk, topOf(d, box)); d.sketchOf(sk)->addCircle(10, 10, 3); });
    d.transact("hole", [&] { hole = d.addPad(sk, -10, 2); });
    const double one = M_PI * 9 * 10, full = 60 * 20 * 10;
    check(std::fabs(vol(d) - (full - one)) < 1e-3, "a box with one hole");
    Document::PatternSpec sp;
    sp.type = 0; sp.mode = 1; sp.sources = {hole}; sp.dir1 = gp_Dir(1, 0, 0); sp.count = 3; sp.step = 20;
    d.transact("rect", [&] { d.addPattern(sp); });
    check(std::fabs(vol(d) - (full - 3 * one)) < 1e-3, "a rectangular pattern of the hole FEATURE makes three holes");
    d.undo();
    sp.suppressed = {1};
    d.transact("rect", [&] { d.addPattern(sp); });
    check(std::fabs(vol(d) - (full - 2 * one)) < 1e-3, "a pattern with its first copy suppressed leaves that hole out");
    d.undo();
    sp.suppressed.clear();
    {
      // The hole's wall as a face, patterned as it is.
      ElementKey wall;
      for (const auto& k : d.body().keys()) {
        if (k.kind != Kind::Face) continue;
        const Resolved r = d.body().resolve(k);
        if (r.conf != Confidence::Exact || r.shapes.empty()) continue;
        if (BRepAdaptor_Surface(TopoDS::Face(r.one())).GetType() == GeomAbs_Cylinder) wall = k;
      }
      Document::PatternSpec fp = sp;
      fp.mode = 2; fp.sources.clear(); fp.faces = {wall};
      d.transact("faces", [&] { d.addPattern(fp); });
      check(std::fabs(vol(d) - (full - 3 * one)) < 1e-3, "a pattern of the hole's FACE makes three holes too (" + std::to_string(vol(d)) + ")");
      d.undo();
    }
    {
      // A boss, by its side and top: the material it adds, repeated.
      Document b;
      b.transact("box", [&] { b.addBox(60, 20, 10); });
      b.transact("boss", [&] { b.addCylinderOp(gp_Pnt(10, 10, 10), gp_Dir(0, 0, 1), 3, 5, 1); });
      std::vector<ElementKey> boss;
      for (const auto& k : b.body().keys()) {
        if (k.kind != Kind::Face) continue;
        const Resolved r = b.body().resolve(k);
        if (r.conf != Confidence::Exact || r.shapes.empty()) continue;
        GProp_GProps g; BRepGProp::SurfaceProperties(r.one(), g);
        if (g.CentreOfMass().Z() > 10 + 1e-6) boss.push_back(k);
      }
      Document::PatternSpec bp;
      bp.type = 0; bp.mode = 2; bp.faces = boss; bp.dir1 = gp_Dir(1, 0, 0); bp.count = 3; bp.step = 20;
      b.transact("rect", [&] { b.addPattern(bp); });
      const double one = M_PI * 9 * 5;
      check(boss.size() == 2 && std::fabs(vol(b) - (12000 + 3 * one)) < 1e-3, "a pattern of a boss's faces makes three bosses (" + std::to_string(vol(b)) + ")");
    }
    {
      // Move a hole by its wall: the old place closes, the new one is cut.
      Document h;
      h.transact("box", [&] { h.addBox(60, 20, 10); });
      const ElementKey top = faceAt(h, gp_Pnt(30, 10, 10));
      h.transact("hole", [&] { h.addHole(top, Document::HoleType::Simple, 6, 0, 0, 0, 0, 0.2, 0.5); });
      ElementKey wall;
      for (const auto& k : h.body().keys()) {
        if (k.kind != Kind::Face) continue;
        const Resolved r = h.body().resolve(k);
        if (r.conf == Confidence::Exact && !r.shapes.empty() && BRepAdaptor_Surface(TopoDS::Face(r.one())).GetType() == GeomAbs_Cylinder) wall = k;
      }
      Document::PatternSpec mv;
      mv.type = 4; mv.mode = 2; mv.faces = {wall}; mv.dir1 = gp_Dir(0, 0, 1);
      FeatureId mid = 0;
      h.transact("move", [&] { mid = h.addPattern(mv); h.feature(mid)->setP("dx", 25); });
      h.recompute();
      const double withHole = 12000 - M_PI * 9 * 10;
      BRepClass3d_SolidClassifier oldPlace(h.body().shape(), gp_Pnt(12, 10, 5), 1e-7), newPlace(h.body().shape(), gp_Pnt(37, 10, 5), 1e-7);
      check(std::fabs(vol(h) - withHole) < 1e-3 && oldPlace.State() == TopAbs_IN && newPlace.State() == TopAbs_OUT,
            "moving a hole's wall moves the hole: filled where it was, cut where it went (" + std::to_string(vol(h)) + " " + h.feature(mid)->error + ")");
      h.transact("copy", [&] { h.feature(mid)->setP("copy", 1); });
      h.recompute();
      check(std::fabs(vol(h) - (12000 - 2 * M_PI * 9 * 10)) < 1e-3, "and as a copy it leaves the first hole too");
    }
    sp.count2 = 1;
    sp.type = 3; sp.origin = gp_Pnt(30, 0, 0); sp.dir1 = gp_Dir(1, 0, 0);
    d.transact("mirror", [&] { d.addPattern(sp); });
    check(std::fabs(vol(d) - (full - 2 * one)) < 1e-3, "mirroring the hole feature makes a second hole");
    d.undo();
    FeatureId path = 0;
    std::uint64_t line = 0;
    d.transact("path", [&] { path = d.addSketch(); d.setSketchPlaneOnFace(path, topOf(d, box)); line = d.sketchOf(path)->addLine(10, 10, 50, 10); });
    sp = Document::PatternSpec();
    sp.type = 2; sp.mode = 1; sp.sources = {hole}; sp.count = 5; sp.fit = true; sp.pathSketch = path; sp.pathCurves = {line};
    d.transact("along", [&] { d.addPattern(sp); });
    check(std::fabs(vol(d) - (full - 5 * one)) < 1e-3, "five holes spread along a path");
  }
  {
    Document d;
    d.transact("box", [&] { d.addBoxAt(20, -2, 0, 5, 4, 4, 0); });
    Document::PatternSpec sp;
    sp.type = 1; sp.mode = 0; sp.dir1 = gp_Dir(0, 0, 1); sp.count = 4; sp.angle = 2 * M_PI;
    d.transact("circ", [&] { d.addPattern(sp); });
    check(solids(d) == 4 && std::fabs(vol(d) - 4 * 80) < 1e-6, "a circular pattern of a body makes four bodies");
    sp.type = 0; sp.dir1 = gp_Dir(0, 0, 1); sp.count = 2; sp.step = 10; sp.dir2 = gp_Dir(1, 0, 0); sp.count2 = 1;
    d.transact("up", [&] { d.addPattern(sp); });
    check(solids(d) == 8, "and a rectangular one stacks them (" + std::to_string(solids(d)) + ")");
  }

  // --- surfaces -------------------------------------------------------------
  {
    auto area = [](const Document& d) {
      if (d.body().isNull()) return 0.0;
      GProp_GProps g; BRepGProp::SurfaceProperties(d.body().shape(), g); return g.Mass();
    };
    auto faceArea = [](const TopoDS_Shape& f) { GProp_GProps g; BRepGProp::SurfaceProperties(f, g); return g.Mass(); };
    {
      Document d;
      FeatureId sk = 0;
      std::uint64_t ln = 0;
      d.transact("sk", [&] { sk = d.addSketch(); ln = d.sketchOf(sk)->addLine(0, 0, 20, 0); });
      Document::SurfaceSpec sp;
      sp.type = 0; sp.sketch = sk; sp.curves = {ln}; sp.distance = 5;
      d.transact("ext", [&] { d.addSurface(sp); });
      check(std::fabs(area(d) - 100) < 1e-6 && solids(d) == 0, "surface extrude of a line is a 20 x 5 face, not a solid");
      d.undo();
      sp.type = 1; sp.origin = gp_Pnt(); sp.axis = gp_Dir(1, 0, 0); sp.angle = 2 * M_PI;
      d.transact("move", [&] { d.sketchOf(sk)->removeEntity(sketch::EntityId(ln)); ln = d.sketchOf(sk)->addLine(0, 4, 10, 4); });
      sp.curves = {ln};
      d.transact("rev", [&] { d.addSurface(sp); });
      check(std::fabs(area(d) - 2 * M_PI * 4 * 10) < 1e-3, "surface revolve of a line is a cylinder");
    }
    {
      // Four walls and two patches, stitched, are a solid box.
      Document d;
      FeatureId bot = 0, top = 0;
      d.transact("bot", [&] { bot = d.addSketch(); square(*d.sketchOf(bot), 0, 0, 10, 10); });
      d.transact("top", [&] {
        top = d.addSketch();
        d.setSketchPlane(top, gp_Pnt(0, 0, 10), gp_Dir(0, 0, 1), gp_Dir(1, 0, 0));
        square(*d.sketchOf(top), 0, 0, 10, 10);
      });
      std::vector<std::uint64_t> ids;
      for (const auto& e : d.sketchOf(bot)->entities()) ids.push_back(e.id);
      std::vector<std::uint64_t> tids;
      for (const auto& e : d.sketchOf(top)->entities()) tids.push_back(e.id);
      Document::SurfaceSpec walls; walls.type = 0; walls.sketch = bot; walls.curves = ids; walls.distance = 10;
      Document::SurfaceSpec p1; p1.type = 4; p1.sketch = bot; p1.curves = ids;
      Document::SurfaceSpec p2; p2.type = 4; p2.sketch = top; p2.curves = tids;
      d.transact("walls", [&] { d.addSurface(walls); });
      d.transact("p1", [&] { d.addSurface(p1); });
      d.transact("p2", [&] { d.addSurface(p2); });
      check(std::fabs(area(d) - 600) < 1e-6 && solids(d) == 0, "four walls and two patches: six faces, no volume");
      std::vector<FeatureId> all;
      for (const auto& b : d.bodies()) all.push_back(b.id);
      d.transact("stitch", [&] { d.addSurfaceEdit(1, all, {}, 1e-4); });
      check(solids(d) == 1 && std::fabs(vol(d) - 1000) < 1e-6, "stitched they close into a solid box");
    }
    {
      Document d;
      FeatureId sk = 0;
      d.transact("sk", [&] { sk = d.addSketch(); square(*d.sketchOf(sk), 0, 0, 10, 10); });
      std::vector<std::uint64_t> ids;
      for (const auto& e : d.sketchOf(sk)->entities()) ids.push_back(e.id);
      Document::SurfaceSpec patch; patch.type = 4; patch.sketch = sk; patch.curves = ids;
      d.transact("patch", [&] { d.addSurface(patch); });
      const FeatureId pid = d.bodies().front().id;
      d.transact("thicken", [&] { d.addSurfaceEdit(0, {pid}, {}, 2); });
      check(solids(d) == 1 && std::fabs(vol(d) - 200) < 1e-6, "thicken turns a 10 x 10 surface into a 2 thick solid");
      d.undo();
      ElementKey face;
      for (const auto& k : d.body().keys()) if (k.kind == Kind::Face) face = k;
      Document::SurfaceSpec off; off.type = 5; off.refs = {face}; off.distance = 5;
      d.transact("offset", [&] { d.addSurface(off); });
      check(d.bodies().size() == 2 && std::fabs(area(d) - 200) < 1e-6, "offset surface: a second face 5 away");
      d.undo();
      d.transact("extend", [&] { d.addSurfaceEdit(6, {}, {face}, 2); });
      check(area(d) > 100 + 1, "extend grows the surface past its edges (" + std::to_string(area(d)) + ")");
      d.undo();
      d.transact("reverse", [&] { d.addSurfaceEdit(3, {}, {face}); });
      check(std::fabs(area(d) - 100) < 1e-9, "reverse normal keeps the face");
    }
    {
      // Replace the top of a box with a surface above it.
      Document d;
      FeatureId box = 0, sk = 0;
      d.transact("box", [&] { box = d.addBoxAt(0, 0, 0, 10, 10, 10, 0); });
      d.transact("sk", [&] {
        sk = d.addSketch();
        d.setSketchPlane(sk, gp_Pnt(0, 0, 15), gp_Dir(0, 0, 1), gp_Dir(1, 0, 0));
        square(*d.sketchOf(sk), -10, -10, 40, 40);
      });
      std::vector<std::uint64_t> ids;
      for (const auto& e : d.sketchOf(sk)->entities()) ids.push_back(e.id);
      Document::SurfaceSpec patch; patch.type = 4; patch.sketch = sk; patch.curves = ids;
      d.transact("patch", [&] { d.addSurface(patch); });
      ElementKey target;
      for (const auto& k : d.body().keys()) {
        Resolved r = d.body().resolve(k);
        if (k.kind == Kind::Face && r.conf == Confidence::Exact && !r.shapes.empty() && std::fabs(faceArea(r.one()) - 1600) < 1e-6) target = k;
      }
      const auto rep = d.transact("replace", [&] { d.addSurfaceEdit(9, {}, {topOf(d, box), target}); });
      double v = 0;
      for (const auto& b : d.bodies()) if (b.solid) { GProp_GProps g; BRepGProp::VolumeProperties(b.shape, g); v += g.Mass(); }
      check(rep.ok && std::fabs(v - 1500) < 1e-6, "replace face moves the box's top up to the surface (" + std::to_string(v) + (rep.ok ? "" : " " + rep.error) + ")");
    }
    {
      Document d;
      FeatureId a = 0, b = 0;
      d.transact("a", [&] { a = d.addBoxAt(0, 0, 0, 20, 20, 20, 0); });
      d.transact("b", [&] { b = d.addBoxAt(10, 10, 10, 20, 20, 20, 0); });
      Document::SurfaceSpec fill; fill.type = 7; fill.bodies = {a, b}; fill.op = 0;
      d.transact("fill", [&] { d.addSurface(fill); });
      check(solids(d) >= 2 + 3, "boundary fill finds the cells two overlapping boxes enclose (" + std::to_string(solids(d) - 2) + ")");
    }
  }

  // --- form (subdivision) ----------------------------------------------------
  {
    auto volOf = [](const TopoDS_Shape& sh) { GProp_GProps g; BRepGProp::VolumeProperties(sh, g); return g.Mass(); };
    auto isSolid = [](const TopoDS_Shape& sh) { return !sh.IsNull() && TopExp_Explorer(sh, TopAbs_SOLID).More(); };
    Cage box = formBox(gp_Pnt(0, 0, 0), 20, 20, 20, 1);
    const TopoDS_Shape smooth = formShape(box, 3);
    check(isSolid(smooth) && volOf(smooth) > 0.3 * 8000 && volOf(smooth) < 0.9 * 8000,
          "a form box smooths into a rounded solid (" + std::to_string(volOf(smooth)) + ")");
    Cage sharp = box;
    for (const auto& f : sharp.f) for (std::size_t i = 0; i < f.size(); ++i) sharp.creases.insert(Cage::edge(f[i], f[(i + 1) % f.size()]));
    const TopoDS_Shape cube = formShape(sharp, 3);
    check(isSolid(cube) && std::fabs(volOf(cube) - 8000) < 80, "creased everywhere it is the box again (" + std::to_string(volOf(cube)) + ")");
    const TopoDS_Shape ball = formShape(formQuadball(gp_Pnt(), 10), 3);
    check(isSolid(ball) && std::fabs(volOf(ball) - 4.0 / 3 * M_PI * 1000) < 0.15 * 4188, "a quadball is nearly a sphere (" + std::to_string(volOf(ball)) + ")");
    Cage grown = box;
    check(extrudeFaces(grown, {1}, 10) && grown.f.size() == 6 + 4, "extruding a cage face adds four sides");
    check(formShape(grown, 3).IsNull() == false && volOf(formShape(grown, 3)) > volOf(smooth), "and the form grows");
    Cage looped = box;
    check(insertEdgeLoop(looped, looped.f[0][0], looped.f[0][1]) && looped.f.size() == 10, "an edge loop splits the ring of four faces");
    Cage split = box;
    check(subdivideFaces(split, {0}) && split.f.size() == 9, "subdividing a face makes four");
    check(isSolid(formShape(split, 3)) && isSolid(formShape(looped, 3)), "and both still smooth into solids");
    const TopoDS_Shape plane = formShape(formPlane(gp_Pnt(), 20, 20, 2), 3);
    check(!plane.IsNull() && !isSolid(plane), "a form plane is a surface, not a solid");
    Cage back;
    check(cageFromText(cageToText(sharp), back) && back.v.size() == sharp.v.size() && back.creases.size() == sharp.creases.size(),
          "a cage survives being written out and read back");
    Document d;
    d.transact("form", [&] { d.addForm(cageToText(box), 3); });
    check(solids(d) == 1 && std::fabs(vol(d) - volOf(smooth)) < 1e-6, "a Form feature is a body in the design");
    bool picks = false;
    for (const auto& k : d.body().keys()) if (k.kind == Kind::Face && k.seed / 64 == 1) picks = true;
    check(picks, "whose faces say which cage face they came from");
  }

  // --- full round, parting draft, loft along a centerline -------------------
  {
    {
      Document d;
      d.transact("rib", [&] { d.addBox(10, 40, 20); });
      const ElementKey top = faceAt(d, gp_Pnt(5, 20, 20));
      d.transact("round", [&] { d.addFilletEx({top}, 3, 0, 0, false); });
      const double r = 5 * 0.999, want = 8000 - (2 * r * r - M_PI * r * r / 2) * 40;
      check(std::fabs(vol(d) - want) < 1.0, "full round turns a rib's top into a half round (" + std::to_string(vol(d)) + " vs " + std::to_string(want) + ")");
    }
    {
      Document d;
      FeatureId box = 0, dr = 0;
      d.transact("box", [&] { box = d.addBox(40, 30, 20); });
      const ElementKey side = faceAt(d, gp_Pnt(40, 15, 10));
      const auto drep = d.transact("draft", [&] {
        dr = d.addDraft({side}, 5 * M_PI / 180, gp_Dir(0, 0, 1));
        Feature* f = d.feature(dr);
        f->setP("fixed", 1); f->setP("parting", 1);
        f->planeOrigin = gp_Pnt(0, 0, 10); f->planeNormal = gp_Dir(0, 0, 1);
      });
      const double want = 24000 - 2 * (0.5 * 10 * 10 * std::tan(5 * M_PI / 180) * 30);
      check(std::fabs(vol(d) - want) < 1.0, "a parting-line draft leans both halves away from the plane (" + std::to_string(vol(d)) + (drep.ok ? "" : ", " + drep.error) + ")");
      d.transact("two", [&] { d.feature(dr)->setP("angle2", 10 * M_PI / 180); });
      d.recompute();
      const double want2 = 24000 - 0.5 * 10 * 10 * 30 * (std::tan(5 * M_PI / 180) + std::tan(10 * M_PI / 180));
      check(std::fabs(vol(d) - want2) < 1.0, "a two-sided parting draft takes its own angle below the plane (" + std::to_string(vol(d)) + ")");
      (void)box;
    }
    {
      Document d;
      FeatureId a = 0, b = 0, path = 0;
      std::uint64_t ln = 0;
      d.transact("a", [&] { a = d.addSketch(); square(*d.sketchOf(a), -10, -10, 20, 20); });
      d.transact("b", [&] { b = d.addSketch(); d.setSketchPlane(b, gp_Pnt(0, 0, 30), gp_Dir(0, 0, 1), gp_Dir(1, 0, 0)); square(*d.sketchOf(b), -5, -5, 10, 10); });
      d.transact("path", [&] { path = d.addSketch(); d.setSketchPlane(path, gp_Pnt(), gp_Dir(0, -1, 0), gp_Dir(1, 0, 0)); ln = d.sketchOf(path)->addLine(0, 0, 0, 30); });
      d.transact("loft", [&] {
        const auto id = d.addLoft({});
        d.feature(id)->props["sections"] = "p" + std::to_string(a) + ":0,p" + std::to_string(b) + ":0";
        d.feature(id)->props["centerline"] = std::to_string(path) + "|" + std::to_string(ln);
      });
      check(std::fabs(vol(d) - 7000) < 7000 * 0.03, "a loft along a centerline (" + std::to_string(vol(d)) + ")");
    }
    {
      // A rail beside the centerline keeps the sections from twisting.
      Document d;
      FeatureId a = 0, b = 0, path = 0, rail = 0;
      std::uint64_t ln = 0, rl = 0;
      d.transact("a", [&] { a = d.addSketch(); square(*d.sketchOf(a), -10, -10, 20, 20); });
      d.transact("b", [&] { b = d.addSketch(); d.setSketchPlane(b, gp_Pnt(0, 0, 30), gp_Dir(0, 0, 1), gp_Dir(1, 0, 0)); square(*d.sketchOf(b), -5, -5, 10, 10); });
      d.transact("path", [&] { path = d.addSketch(); d.setSketchPlane(path, gp_Pnt(), gp_Dir(0, -1, 0), gp_Dir(1, 0, 0)); ln = d.sketchOf(path)->addLine(0, 0, 0, 30); });
      d.transact("rail", [&] { rail = d.addSketch(); d.setSketchPlane(rail, gp_Pnt(), gp_Dir(0, -1, 0), gp_Dir(1, 0, 0)); rl = d.sketchOf(rail)->addLine(10, 0, 10, 30); });
      d.transact("loft", [&] {
        const auto id = d.addLoft({});
        d.feature(id)->props["sections"] = "p" + std::to_string(a) + ":0,p" + std::to_string(b) + ":0";
        d.feature(id)->props["centerline"] = std::to_string(path) + "|" + std::to_string(ln);
        d.feature(id)->props["rail"] = std::to_string(rail) + "|" + std::to_string(rl);
      });
      check(std::fabs(vol(d) - 7000) < 7000 * 0.03, "a loft along a centerline with a rail (" + std::to_string(vol(d)) + ")");
    }
  }

  // --- sweep twist and guide surface ---------------------------------------
  {
    auto endFace = [](const Document& d, double z, double& dx, double& dy) {
      dx = dy = 0;
      for (TopExp_Explorer x(d.body().shape(), TopAbs_FACE); x.More(); x.Next()) {
        GProp_GProps g;
        BRepGProp::SurfaceProperties(x.Current(), g);
        if (std::fabs(g.CentreOfMass().Z() - z) > 1e-3) continue;
        Bnd_Box bb;
        BRepBndLib::Add(x.Current(), bb);
        double a, b, c, e, f, h;
        bb.Get(a, b, c, e, f, h);
        dx = e - a; dy = f - b;
      }
    };
    auto setup = [](Document& d, FeatureId& prof, FeatureId& path) {
      d.transact("prof", [&] { prof = d.addSketch(); square(*d.sketchOf(prof), -10, -2, 20, 4); });
      d.transact("path", [&] {
        path = d.addSketch();
        d.setSketchPlane(path, gp_Pnt(), gp_Dir(0, -1, 0), gp_Dir(1, 0, 0));
        d.sketchOf(path)->addLine(0, 0, 0, 50);
      });
    };
    {
      Document d;
      FeatureId prof = 0, path = 0;
      setup(d, prof, path);
      d.transact("sweep", [&] { const auto id = d.addSweep(prof, path, false, 0); d.feature(id)->setP("twist", M_PI / 2); });
      double dx, dy;
      endFace(d, 50, dx, dy);
      check(std::fabs(vol(d) - 4000) < 40 && std::fabs(dx - 4) < 0.1 && std::fabs(dy - 20) < 0.1,
            "a sweep twisted a quarter turn ends turned (" + std::to_string(vol(d)) + ", end " + std::to_string(dx) + " x " + std::to_string(dy) + ")");
      d.transact("half", [&] { d.feature(d.features().back().id)->setP("extent", 0.5); });
      d.recompute();
      check(std::fabs(vol(d) - 2000) < 20, "a sweep stopped half way along its path (" + std::to_string(vol(d)) + ")");
      sketch::Sketch L;
      const auto l1 = L.addLine(0, 0, 10, 0), l2 = L.addLine(10, 10, 10, 0);   // the second runs backwards
      L.constrain(ConstraintType::Coincident, {l1, l2}, {1, 1});
      const TopoDS_Wire w = trimWire(pathOf(L), 0.75);
      BRepAdaptor_CompCurve cc(w);
      const gp_Pnt end = cc.Value(cc.LastParameter()), start = cc.Value(cc.FirstParameter());
      check(!w.IsNull() && std::fabs(GCPnts_AbscissaPoint::Length(cc) - 15) < 1e-6 &&
                (end.Distance(gp_Pnt(10, 5, 0)) < 1e-6 || start.Distance(gp_Pnt(10, 5, 0)) < 1e-6),
            "a path trimmed to three quarters stops half way up its second edge");
    }
    {
      Document d;
      FeatureId prof = 0, path = 0;
      d.transact("box", [&] { d.addBox(5, 5, 50); });
      const ElementKey wall = faceAt(d, gp_Pnt(5, 2.5, 25));
      setup(d, prof, path);
      d.transact("sweep", [&] {
        const auto id = d.addSweep(prof, path, false, 0);
        d.feature(id)->refs = {wall};
      });
      double dx, dy;
      endFace(d, 50, dx, dy);
      check(std::fabs(vol(d) - 4000 - 1250) < 40 && std::fabs(dx - 20) < 0.1 && std::fabs(dy - 4) < 0.1,
            "a sweep held to a guide surface keeps facing it (" + std::to_string(vol(d)) + ", end " + std::to_string(dx) + " x " + std::to_string(dy) + ")");
    }
  }

  // --- loft end conditions -------------------------------------------------
  {
    auto inside = [](const Document& d, const gp_Pnt& p) {
      BRepClass3d_SolidClassifier cl(d.body().shape(), p, 1e-7);
      return cl.State() == TopAbs_IN;
    };
    auto twoSquares = [](Document& d, FeatureId& a, FeatureId& b) {
      d.transact("a", [&] { a = d.addSketch(); square(*d.sketchOf(a), -10, -10, 20, 20); });
      d.transact("b", [&] { b = d.addSketch(); d.setSketchPlane(b, gp_Pnt(0, 0, 30), gp_Dir(0, 0, 1), gp_Dir(1, 0, 0)); square(*d.sketchOf(b), -5, -5, 10, 10); });
    };
    {
      Document d;
      FeatureId a = 0, b = 0;
      twoSquares(d, a, b);
      d.transact("loft", [&] {
        const auto id = d.addLoft({});
        d.feature(id)->props["sections"] = "p" + std::to_string(a) + ":0,p" + std::to_string(b) + ":0";
      });
      const bool freeIn = inside(d, gp_Pnt(9.9, 0, 1));
      d.transact("dir", [&] { d.feature(d.features().back().id)->setP("start", 1); });
      d.recompute();
      check(!freeIn && inside(d, gp_Pnt(9.9, 0, 1)) && vol(d) > 7100,
            "a loft with a direction start leaves its first section square (" + std::to_string(vol(d)) + ")");
    }
    {
      Document d;
      FeatureId a = 0, pt = 0;
      std::uint64_t e = 0;
      d.transact("a", [&] { a = d.addSketch(); square(*d.sketchOf(a), -10, -10, 20, 20); });
      d.transact("pt", [&] { pt = d.addSketch(); d.setSketchPlane(pt, gp_Pnt(0, 0, 30), gp_Dir(0, 0, 1), gp_Dir(1, 0, 0)); e = d.sketchOf(pt)->addPoint(0, 0); });
      d.transact("loft", [&] {
        const auto id = d.addLoft({});
        d.feature(id)->props["sections"] = "p" + std::to_string(a) + ":0";
        d.feature(id)->props["endPoint"] = std::to_string(pt) + "|" + std::to_string(e);
      });
      check(std::fabs(vol(d) - 4000) < 40, "a loft to a point is a pyramid (" + std::to_string(vol(d)) + ")");
    }
    {
      Document d;
      FeatureId a = 0, pt = 0;
      std::uint64_t e = 0;
      d.transact("a", [&] { a = d.addSketch(); d.sketchOf(a)->addCircle(0, 0, 10); });
      d.transact("pt", [&] { pt = d.addSketch(); d.setSketchPlane(pt, gp_Pnt(0, 0, 10), gp_Dir(0, 0, 1), gp_Dir(1, 0, 0)); e = d.sketchOf(pt)->addPoint(0, 0); });
      d.transact("loft", [&] {
        const auto id = d.addLoft({});
        d.feature(id)->props["sections"] = "p" + std::to_string(a) + ":0";
        d.feature(id)->props["endPoint"] = std::to_string(pt) + "|" + std::to_string(e);
        d.feature(id)->setP("end", 2);
        d.feature(id)->setP("start", 1);
      });
      check(vol(d) > 1600 && vol(d) < 2700, "a loft to a point with a tangent end is a dome (" + std::to_string(vol(d)) + ")");
    }
    {
      Document d;
      FeatureId b = 0;
      d.transact("box", [&] { d.addBox(20, 20, 10); });
      const ElementKey top = faceAt(d, gp_Pnt(10, 10, 10));
      d.transact("b", [&] { b = d.addSketch(); d.setSketchPlane(b, gp_Pnt(0, 0, 30), gp_Dir(0, 0, 1), gp_Dir(1, 0, 0)); square(*d.sketchOf(b), 5, 5, 10, 10); });
      FeatureId lid = 0;
      d.transact("loft", [&] {
        lid = d.addLoft({});
        Feature* f = d.feature(lid);
        f->refs = {top};
        f->props["sections"] = "f0,p" + std::to_string(b) + ":0";
        f->setP("op", 1);
      });
      const bool freeIn = inside(d, gp_Pnt(19.9, 10, 11));
      d.transact("tan", [&] { d.feature(lid)->setP("start", 2); });
      d.recompute();
      check(!freeIn && inside(d, gp_Pnt(19.9, 10, 11)) && d.feature(lid)->error.empty(),
            "a loft tangent to the faces around its start face carries on up them (" + std::to_string(vol(d)) + " " + d.feature(lid)->error + ")");
    }
  }

  // --- loft rails ------------------------------------------------------------
  {
    auto inside = [](const Document& d, const gp_Pnt& p) {
      BRepClass3d_SolidClassifier cl(d.body().shape(), p, 1e-7);
      return cl.State() == TopAbs_IN;
    };
    for (int bulge = 0; bulge < 2; ++bulge) {
      Document d;
      FeatureId a = 0, b = 0, rail = 0;
      std::vector<std::uint64_t> rl;
      d.transact("a", [&] { a = d.addSketch(); square(*d.sketchOf(a), -10, -10, 20, 20); });
      d.transact("b", [&] { b = d.addSketch(); d.setSketchPlane(b, gp_Pnt(0, 0, 30), gp_Dir(0, 0, 1), gp_Dir(1, 0, 0)); square(*d.sketchOf(b), -10, -10, 20, 20); });
      d.transact("rail", [&] {
        rail = d.addSketch();
        d.setSketchPlane(rail, gp_Pnt(), gp_Dir(0, -1, 0), gp_Dir(1, 0, 0));
        auto* sk = d.sketchOf(rail);
        if (bulge) {
          const auto l1 = sk->addLine(10, 0, 15, 15), l2 = sk->addLine(15, 15, 10, 30);
          sk->constrain(ConstraintType::Coincident, {l1, l2}, {1, 0});
          rl = {l1, l2};
        } else rl = {sk->addLine(10, 0, 10, 30)};
      });
      FeatureId lid = 0;
      d.transact("loft", [&] {
        lid = d.addLoft({});
        Feature* f = d.feature(lid);
        f->props["sections"] = "p" + std::to_string(a) + ":0,p" + std::to_string(b) + ":0";
        std::string spec = std::to_string(rail) + "|";
        for (std::size_t i = 0; i < rl.size(); ++i) spec += (i ? "," : "") + std::to_string(rl[i]);
        f->props["rail"] = spec;
      });
      if (!bulge)
        check(std::fabs(vol(d) - 12000) < 12, "a loft held to a straight rail is a prism (" + std::to_string(vol(d)) + " " + d.feature(lid)->error + ")");
      else
        check(inside(d, gp_Pnt(14, 0, 15)) && !inside(d, gp_Pnt(16, 0, 15)) && !inside(d, gp_Pnt(-10.5, 0, 15)) && vol(d) > 12500,
              "a loft follows a rail that bows out (" + std::to_string(vol(d)) + " " + d.feature(lid)->error + ")");
    }
  }

  // --- spline degree and closed splines ----------------------------------------
  {
    Document d;
    FeatureId sk = 0;
    sketch::EntityId sp = 0;
    d.transact("sk", [&] {
      sk = d.addSketch();
      sp = d.sketchOf(sk)->addSpline({{-10, -10}, {10, -10}, {10, 10}, {-10, 10}});
      d.sketchOf(sk)->setSplineForm(sp, 0, true);
    });
    // The area the sketch's own evaluator traces.
    double area = 0, px = 0, py = 0;
    for (int i = 0; i <= 2000; ++i) {
      double x, y;
      d.sketchOf(sk)->splinePoint(sp, i / 2000.0, x, y);
      if (i) area += px * y - x * py;
      px = x; py = y;
    }
    area = std::fabs(area) / 2;
    d.transact("pad", [&] { d.addPad(sk, 5); });
    check(area > 100 && std::fabs(vol(d) - area * 5) < area * 5 * 1e-3,
          "a closed spline is a profile that pads to its own area (" + std::to_string(vol(d)) + " vs " + std::to_string(area * 5) + ")");
    const auto dir = std::filesystem::temp_directory_path() / "facecad-test-document";
    std::filesystem::create_directories(dir);
    const std::string path = (dir / "spline-form.fcad").string();
    d.transact("deg", [&] {
      sketch::EntityId q = d.sketchOf(sk)->addSpline({{0, 20}, {5, 30}, {10, 20}, {15, 30}, {20, 20}, {25, 30}});
      d.sketchOf(sk)->setConstruction(q, true);
      d.sketchOf(sk)->setSplineForm(q, 5, false);
      sketch::EntityId fq = d.sketchOf(sk)->addFitSpline({{0, 40}, {10, 45}, {20, 40}});
      d.sketchOf(sk)->setConstruction(fq, true);
      d.sketchOf(sk)->setFitTangent(fq, 1, 2, -1);
    });
    const bool saved = bool(saveDocument(d, path));
    Document e;
    const bool loaded = saved && bool(loadDocument(path, e));
    bool kept = false;
    if (loaded)
      for (const auto& f : e.features())
        if (f.sketch)
          for (const auto& en : f.sketch->entities())
            if (en.type == sketch::GeomType::BSpline && en.splineDeg == 5 && f.sketch->splineDegree(en.id) == 5) kept = true;
    check(loaded && kept && std::fabs(vol(e) - vol(d)) < 1e-6, "spline degree and closure survive a save and load");
    bool fitKept = false;
    if (loaded)
      for (const auto& f : e.features())
        if (f.sketch)
          for (const auto& en : f.sketch->entities()) {
            double tx, ty, x, y;
            bool set = false;
            if (en.fit && f.sketch->fitHandle(en.id, 1, tx, ty, set) && set && tx == 2 && ty == -1 &&
                f.sketch->pointAt(en.id, 1, x, y) && x == 10 && y == 45)
              fitKept = true;
          }
    check(fitKept, "a fit point spline keeps its fit points and handles through a save and load");
    // Degree 5 as the sketch evaluates it is the curve OCCT builds.
    double x, y;
    const sketch::Sketch& s5 = *d.sketchOf(sk);
    sketch::EntityId q5 = 0;
    for (const auto& en : s5.entities()) if (en.type == sketch::GeomType::BSpline && en.splineDeg == 5) q5 = en.id;
    s5.splinePoint(q5, 0.5, x, y);
    // A clamped quintic on six poles is a Bezier curve: check against Bernstein weights.
    std::vector<std::pair<double,double>> poles;
    s5.splinePoles(q5, poles);
    const double w[6] = {1, 5, 10, 10, 5, 1};
    double bx = 0, by = 0;
    for (int i = 0; i < 6; ++i) { bx += w[i] * std::pow(0.5, 5) * poles[std::size_t(i)].first; by += w[i] * std::pow(0.5, 5) * poles[std::size_t(i)].second; }
    check(std::fabs(x - bx) < 1e-9 && std::fabs(y - by) < 1e-9, "a degree-5 spline on six poles is their quintic Bezier");
  }

  // --- fillet / chamfer selection sets -------------------------------------
  {
    for (int chamfer = 0; chamfer < 2; ++chamfer) {
      Document d;
      d.transact("box", [&] { d.addBox(40, 30, 20); });
      // Two vertical edges: x=0,y=0 and x=40,y=30.
      const ElementKey a = edgeAt(d, gp_Pnt(0, 0, 10)), b = edgeAt(d, gp_Pnt(40, 30, 10));
      FeatureId id = 0;
      d.transact("blend", [&] {
        id = chamfer ? d.addChamferEx({a, b}, 0, 2, 2, M_PI / 4, false, false) : d.addFilletEx({a, b}, 0, 2, 2, false);
        d.feature(id)->props["pickSizes"] = "2,5";
      });
      const double cut2 = chamfer ? 0.5 * 2 * 2 : (4 - M_PI) * 1.0, cut5 = chamfer ? 0.5 * 5 * 5 : (25 - M_PI * 25 / 4);
      const double want = chamfer ? 24000 - (cut2 + cut5) * 20 : 24000 - ((4 - M_PI) + cut5) * 20;
      check(std::fabs(vol(d) - want) < 0.5 && d.feature(id)->error.empty(),
            std::string(chamfer ? "a chamfer" : "a fillet") + " with two sets gives each its own size (" + std::to_string(vol(d)) + " vs " + std::to_string(want) + ")");
      (void)cut2;
    }
  }

  // --- shell: both sides, rounded ---------------------------------------------
  {
    Document d;
    d.transact("box", [&] { d.addBox(40, 30, 20); });
    const ElementKey top = faceAt(d, gp_Pnt(20, 15, 20));
    FeatureId sh = 0;
    d.transact("shell", [&] { sh = d.addShell({top}, -2); d.feature(sh)->setP("t2", 1); });
    // Inside 2: 24000 - 36*26*18. Outside 1, sharp: a 42x32x21 block less the box.
    const double want = (24000 - 36 * 26 * 18) + (42 * 32 * 21 - 24000);
    check(std::fabs(vol(d) - want) < 1e-3 && d.feature(sh)->error.empty(),
          "a shell both sides has walls inside and outside the surface (" + std::to_string(vol(d)) + " vs " + std::to_string(want) + ")");
    d.transact("round", [&] { d.feature(sh)->setP("t2", 0); d.feature(sh)->props.erase("t2"); d.feature(sh)->setP("t", 2); d.feature(sh)->setP("rounded", 1); });
    d.recompute();
    // Outward 2, rounded: the box grown by 2 with rounded edges and corners, open at the top.
    const double sharpOut = 44 * 34 * 22 - 24000;
    check(vol(d) > 0 && vol(d) < sharpOut - 10 && d.feature(sh)->error.empty(),
          "a rounded shell rolls its outside corners (" + std::to_string(vol(d)) + " < " + std::to_string(sharpOut) + ")");
  }

  // --- counterdrill -----------------------------------------------------------
  {
    Document d;
    d.transact("box", [&] { d.addBox(40, 30, 20); });
    const ElementKey top = faceAt(d, gp_Pnt(20, 15, 20));
    d.transact("hole", [&] { d.addHole(top, Document::HoleType::Counterdrill, 6, 0, 12, 4, M_PI / 2, 0.5, 0.5); });
    // Through 6, a 12 bore 4 deep, then a 90-degree cone from 12 to 6 (3 deep).
    const double cone = M_PI * 3 / 3 * (36 + 9 + 18) - M_PI * 9 * 3;
    const double want = 24000 - M_PI * 9 * 20 - (M_PI * 36 - M_PI * 9) * 4 - cone;
    check(std::fabs(vol(d) - want) < 1e-3, "a counterdrilled hole steps down to the drill on a cone (" + std::to_string(vol(d)) + " vs " + std::to_string(want) + ")");
  }

  // --- coil sections, spiral --------------------------------------------------
  {
    // Pappus: a section of area A whose centroid runs a path of length L sweeps A * L.
    auto helixLen = [](double r, double pitch, double turns) { return turns * std::hypot(2 * M_PI * r, pitch); };
    struct Case { int section, position; double area, centroid; const char* what; };
    const double w = 1, h = std::sqrt(3.0) * w;
    const Case cases[] = {
      {1, 0, 4 * w * w, 20, "a square-section coil"},
      {1, 1, 4 * w * w, 20 - w, "a square section inside the radius"},
      {2, 2, h * w, 20 + h / 3, "a triangular section outside the radius"},
      {3, 0, h * w, 20, "a triangular section pointing in"},
    };
    for (const auto& cs : cases) {
      Document d;
      FeatureId id = 0;
      d.transact("coil", [&] {
        id = d.addCoil(gp_Pnt(), gp_Dir(0, 0, 1), 20, 8, 3, w, 0);
        d.feature(id)->setP("section", cs.section);
        d.feature(id)->setP("position", cs.position);
      });
      d.recompute();
      // The section is in the plane through the axis, so it sweeps the turns'
      // horizontal length: area * 2 pi * centroid radius per turn.
      const double want = cs.area * 2 * M_PI * cs.centroid * 3;
      check(std::fabs(vol(d) - want) < want * 0.01 && d.feature(id)->error.empty(),
            std::string(cs.what) + " (" + std::to_string(vol(d)) + " vs " + std::to_string(want) + ")");
    }
    (void)helixLen;
    Document d;
    FeatureId id = 0;
    d.transact("spiral", [&] { id = d.addCoil(gp_Pnt(), gp_Dir(0, 0, 1), 10, 5, 2, 1, 0); d.feature(id)->setP("spiral", 1); });
    d.recompute();
    Bnd_Box bb;
    BRepBndLib::AddOptimal(d.body().shape(), bb, Standard_False, Standard_False);
    double x0, y0, z0, x1, y1, z1;
    bb.Get(x0, y0, z0, x1, y1, z1);
    check(d.feature(id)->error.empty() && z1 - z0 < 2.2 && x1 > 19, "a spiral coil stays flat and grows outward (" + std::to_string(z1 - z0) + " thick, out to " + std::to_string(x1) + ")");
  }

  // --- projection link ---------------------------------------------------------
  {
    Document d;
    FeatureId bx = 0, sk = 0;
    d.transact("box", [&] { bx = d.addBox(40, 30, 20); });
    const ElementKey top = faceAt(d, gp_Pnt(20, 15, 20));
    const ElementKey front = edgeAt(d, gp_Pnt(20, 0, 20));
    sketch::EntityId pl = 0, mine = 0;
    d.transact("sk", [&] {
      sk = d.addSketch();
      d.setSketchPlaneOnFace(sk, top);
    });
    d.recompute();
    const gp_Pln plane = d.sketchPlane(sk);
    const gp_Ax3 ax = plane.Position();
    auto to2 = [&](const gp_Pnt& p, double& uu, double& vv) {
      const gp_Vec dv(ax.Location(), p);
      uu = dv.Dot(gp_Vec(ax.XDirection())); vv = dv.Dot(gp_Vec(ax.YDirection()));
    };
    auto to3 = [&](double uu, double vv) {
      return ax.Location().Translated(gp_Vec(ax.XDirection()) * uu + gp_Vec(ax.YDirection()) * vv);
    };
    d.transact("project", [&] {
      auto* s = d.sketchOf(sk);
      double au, av, bu, bv;
      to2(gp_Pnt(0, 0, 20), au, av);
      to2(gp_Pnt(40, 0, 20), bu, bv);
      pl = s->addLine(au, av, bu, bv);
      s->setConstruction(pl, true);
      s->setProjected(pl, encodeKeys({front}));
      // A line of my own hanging off the projected line's far end.
      mine = s->addLine(bu, bv, bu + 5, bv + 5);
      s->constrain(ConstraintType::Coincident, {pl, mine}, {1, 0});
    });
    d.recompute();
    const auto diag = d.sketchOf(sk)->solve();
    d.transact("wider", [&] { d.feature(bx)->setP("dx", 60); });
    d.recompute();
    double x1, y1, x2, y2, m1, n1, m2, n2;
    d.sketchOf(sk)->lineOf(pl, x1, y1, x2, y2);
    d.sketchOf(sk)->lineOf(mine, m1, n1, m2, n2);
    const gp_Pnt far = to3(x2, y2), hang = to3(m1, n1);
    check(far.Distance(gp_Pnt(60, 0, 20)) < 1e-6 && hang.Distance(far) < 1e-6 && diag.status != sketch::SolveStatus::Redundant,
          "a projected edge follows the model, and what hangs off it follows too");
    const std::string path = (std::filesystem::temp_directory_path() / "facecad-test-document" / "projected.fcad").string();
    Document e;
    check(bool(saveDocument(d, path)) && bool(loadDocument(path, e)) && !e.sketchOf(sk)->entity(pl)->projected.empty(),
          "the projection link is saved");
  }

  // --- simplify: remove small features ------------------------------------
  {
    auto build = [&](Document& d) {
      d.transact("box", [&] { d.addBox(40, 30, 20); });
      const ElementKey top = faceAt(d, gp_Pnt(20, 15, 20));
      d.transact("hole", [&] { d.addHole(top, Document::HoleType::Simple, 6, 0, 0, 0, 0, 0.25, 0.5); });
      std::vector<ElementKey> edges;
      for (const auto& k : d.body().keys()) {
        if (k.kind != Kind::Edge) continue;
        const Resolved r = d.body().resolve(k);
        if (r.conf != Confidence::Exact || r.shapes.empty()) continue;
        BRepAdaptor_Curve c(TopoDS::Edge(r.one()));
        if (c.GetType() != GeomAbs_Line) continue;
        GProp_GProps g; BRepGProp::LinearProperties(r.one(), g);
        if (std::fabs(g.CentreOfMass().Z() - 20) < 1e-6) edges.push_back(k);
      }
      d.transact("round", [&] { d.addFilletEx(edges, 0, 2, 2, true); });
    };
    auto simplify = [&](Document& d, double fillet, double hole) {
      std::vector<ElementKey> keys;
      for (const auto& f : smallFeatureFaces(d.body().shape(), fillet, hole)) {
        ElementKey k;
        if (d.body().keyOf(f, k)) keys.push_back(k);
      }
      if (!keys.empty()) d.transact("simplify", [&] { d.addDeleteFaces(keys); });
      return keys.size();
    };
    Document a;
    build(a);
    const double rounded = vol(a);
    const std::size_t n = simplify(a, 3, 8);
    check(n >= 5 && std::fabs(vol(a) - 24000) < 1e-3, "removing rounds up to 3 and holes up to 8 gives back the plain box (" + std::to_string(n) + " faces, " + std::to_string(vol(a)) + ")");
    Document b;
    build(b);
    simplify(b, 3, 5);
    check(std::fabs(vol(b) - (24000 - M_PI * 9 * 20)) < 1e-3 && vol(b) > rounded, "a 6 mm hole stays when only holes up to 5 go");
  }

  // --- form tools: bevel, insert point, straighten, freeze, unweld, circular, interpolate, box --
  {
    auto volOf = [](const TopoDS_Shape& s) { GProp_GProps g; BRepGProp::VolumeProperties(s, g); return g.Mass(); };
    const Cage cube = formBox(gp_Pnt(0, 0, 0), 10, 10, 10, 1);
    check(std::fabs(volOf(cageBoxShape(cube)) - 1000) < 1e-6, "Box display shows the cage itself: a 10 mm cube");
    {
      Cage c = cube;
      const double smooth = volOf(formShape(c, 3));
      // The top four edges.
      std::vector<std::pair<int, int>> top;
      for (const auto& f : c.f)
        for (std::size_t i = 0; i < f.size(); ++i) {
          const int a = f[i], b = f[(i + 1) % f.size()];
          if (a < b && c.v[std::size_t(a)].Z() > 4.9 && c.v[std::size_t(b)].Z() > 4.9) top.push_back({a, b});
        }
      Cage bev = c;
      check(top.size() == 4 && bevelEdges(bev, {top[0]}, 0.15) && bev.v.size() > c.v.size() && volOf(formShape(bev, 3)) > smooth,
            "a bevelled cage edge holds the smooth form out towards it");
      Cage ip = c;
      check(insertPoint(ip, top[0].first, top[0].second, 0.5) && ip.v.size() == 9 && !formShape(ip, 3).IsNull(),
            "insert point puts a vertex on an edge and the form still smooths");
      Cage fr = c;
      setFrozen(fr, {0}, true);
      gp_Trsf up;
      up.SetTranslation(gp_Vec(0, 0, 5));
      std::vector<int> all;
      for (int i = 0; i < int(fr.v.size()); ++i) all.push_back(i);
      moveVertices(fr, all, up);
      Cage back;
      check(fr.v[0].Distance(c.v[0]) < 1e-12 && fr.v[1].Distance(c.v[1]) > 4.9 && cageFromText(cageToText(fr), back) && back.frozen.count(0),
            "a frozen vertex stays put when the rest move, and is saved frozen");
      Cage circ = formBox(gp_Pnt(10, 0, 0), 2, 2, 2, 1);
      check(circularCage(circ, gp_Ax1(gp_Pnt(), gp_Dir(0, 0, 1)), 4) && circ.v.size() == 32 && circ.f.size() == 24,
            "circular symmetry makes four copies round Z");
      Cage in = c;
      interpolateCage(in);
      const TopoDS_Shape s = formShape(in, 4);
      BRepExtrema_DistShapeShape dd(s, BRepBuilderAPI_MakeVertex(c.v[0]).Vertex());
      check(dd.IsDone() && dd.Value() < 0.1, "interpolated, the smooth form passes through the old corner (" + std::to_string(dd.Value()) + ")");
    }
    {
      Cage c = formBox(gp_Pnt(0, 0, 0), 10, 10, 10, 2);
      std::vector<std::pair<int, int>> ring;
      for (const auto& f : c.f)
        for (std::size_t i = 0; i < f.size(); ++i) {
          const int a = f[i], b = f[(i + 1) % f.size()];
          if (a < b && std::fabs(c.v[std::size_t(a)].Z()) < 1e-9 && std::fabs(c.v[std::size_t(b)].Z()) < 1e-9) ring.push_back({a, b});
        }
      Cage cut = c;
      check(ring.size() == 8 && unweldEdges(cut, ring) && cut.v.size() == c.v.size() + 8 && !cut.closed(),
            "unwelding the middle ring of a cage opens it into two halves");
      Cage line = c;
      std::vector<int> col;
      for (int i = 0; i < int(line.v.size()); ++i)
        if (std::fabs(line.v[std::size_t(i)].X() - 5) < 1e-9 && std::fabs(line.v[std::size_t(i)].Y() - 5) < 1e-9) col.push_back(i);
      for (int i : col) if (std::fabs(line.v[std::size_t(i)].Z()) < 1e-9) line.v[std::size_t(i)].Translate(gp_Vec(2, 0, 0));
      bool onLine = col.size() == 3 && straighten(line, col);
      for (int i : col) onLine = onLine && std::fabs(line.v[std::size_t(i)].X() - 5) < 1e-9;
      check(onLine, "straighten puts a bent column of vertices back on its line");
      Cage sl = c;
      check(slideEdges(sl, ring, 0.5), "slide edge moves the middle ring");
      double zMoved = 0;
      for (const auto& e : ring) zMoved = std::max(zMoved, std::fabs(sl.v[std::size_t(e.first)].Z()));
      bool level = true;
      for (const auto& e : ring) level = level && std::fabs(std::fabs(sl.v[std::size_t(e.first)].Z()) - zMoved) < 1e-9;
      check(zMoved > 2 && level, "half way to the next ring, all of it the same way (" + std::to_string(zMoved) + ")");
    }
  }

  // --- scale about a point ---------------------------------------------------
  {
    Document d;
    d.transact("box", [&] { d.addBoxAt(10, 10, 0, 10, 10, 10, 0); });
    FeatureId sc = 0;
    d.transact("scale", [&] { sc = d.addScale(2, 2, 2); d.feature(sc)->axisOrigin = gp_Pnt(10, 10, 0); });
    d.recompute();
    Bnd_Box bb;
    BRepBndLib::Add(d.body().shape(), bb);
    double x0, y0, z0, x1, y1, z1;
    bb.Get(x0, y0, z0, x1, y1, z1);
    check(std::fabs(vol(d) - 8000) < 1e-6 && std::fabs(x0 - 10) < 1e-6 && std::fabs(y0 - 10) < 1e-6 && std::fabs(z0) < 1e-6,
          "scaling about the box's corner leaves that corner where it was");
  }

  // --- silhouette split -----------------------------------------------------
  {
    auto faces = [](const Document& d) { int n = 0; for (TopExp_Explorer x(d.body().shape(), TopAbs_FACE); x.More(); x.Next()) ++n; return n; };
    // Every face on one side of the outline: N.D keeps its sign across it.
    auto oneSided = [](const Document& d, const gp_Dir& dir) {
      for (TopExp_Explorer x(d.body().shape(), TopAbs_FACE); x.More(); x.Next()) {
        const TopoDS_Face f = TopoDS::Face(x.Current());
        double u0, u1, v0, v1;
        BRepTools::UVBounds(f, u0, u1, v0, v1);
        BRepTopAdaptor_FClass2d in(f, 1e-7);
        bool pos = false, neg = false;
        for (int i = 1; i < 12; ++i)
          for (int j = 1; j < 12; ++j) {
            const gp_Pnt2d uv(u0 + (u1 - u0) * i / 12, v0 + (v1 - v0) * j / 12);
            if (in.Perform(uv) != TopAbs_IN) continue;
            gp_Pnt p;
            gp_Vec n;
            BRepGProp_Face(f).Normal(uv.X(), uv.Y(), p, n);
            const double s = n.Magnitude() > 1e-12 ? n.Normalized().Dot(gp_Vec(dir)) : 0;
            if (s > 1e-3) pos = true;
            if (s < -1e-3) neg = true;
          }
        if (pos && neg) return false;
      }
      return true;
    };
    {
      // A cylinder lying along Y, seen from above: split along its two side lines.
      Document d;
      d.transact("cyl", [&] { d.addCylinderOp(gp_Pnt(0, 0, 0), gp_Dir(0, 1, 0), 5, 20, 0); });
      const double v0 = vol(d);
      FeatureId s = 0;
      d.transact("split", [&] {
        s = d.addSplitFaces({}, ElementKey(), gp_Pnt(), gp_Dir(0, 0, 1));
        d.feature(s)->setP("silhouette", 1);
        d.feature(s)->axisDir = gp_Dir(0, 0, 1);
      });
      d.recompute();
      check(faces(d) >= 4 && oneSided(d, gp_Dir(0, 0, 1)) && std::fabs(vol(d) - v0) < 1e-6 && d.feature(s)->error.empty(),
            "a silhouette split cuts a lying cylinder's side into top and bottom halves (" + std::to_string(faces(d)) + " faces " + d.feature(s)->error + ")");
      d.transact("bodies", [&] { d.feature(s)->setP("silhouette", 2); });
      d.recompute();
      int solids = 0;
      for (TopExp_Explorer x(d.body().shape(), TopAbs_SOLID); x.More(); x.Next()) ++solids;
      check(solids == 2 && std::fabs(vol(d) - v0) < 1e-3 && d.feature(s)->error.empty(),
            "into bodies, the outline closed across its flat ends: two half cylinders (" + std::to_string(solids) + " " + d.feature(s)->error + ")");
    }
    {
      Document d;
      d.transact("ball", [&] { d.addSphere(gp_Pnt(0, 0, 0), 8, 0); });
      FeatureId s = 0;
      d.transact("split", [&] {
        s = d.addSplitFaces({}, ElementKey(), gp_Pnt(), gp_Dir(0, 0, 1));
        d.feature(s)->setP("silhouette", 1);
        d.feature(s)->axisDir = gp_Dir(1, 0, 0);
      });
      d.recompute();
      check(faces(d) >= 2 && oneSided(d, gp_Dir(1, 0, 0)) && d.feature(s)->error.empty(), "and a ball seen from the side into halves facing either way (" + std::to_string(faces(d)) + " faces)");
      d.transact("bodies", [&] { d.feature(s)->setP("silhouette", 2); });
      d.recompute();
      int solids = 0;
      for (TopExp_Explorer x(d.body().shape(), TopAbs_SOLID); x.More(); x.Next()) ++solids;
      check(solids == 2 && std::fabs(vol(d) - 4.0 / 3 * M_PI * 512) < 1 && d.feature(s)->error.empty(),
            "and into two bodies, cut across its outline (" + std::to_string(solids) + " solids " + d.feature(s)->error + ")");
    }
    {
      Document d;
      d.transact("ring", [&] { d.addTorus(gp_Pnt(0, 0, 0), 20, 5, 0); });
      FeatureId s = 0;
      d.transact("split", [&] {
        s = d.addSplitFaces({}, ElementKey(), gp_Pnt(), gp_Dir(0, 0, 1));
        d.feature(s)->setP("silhouette", 1);
        d.feature(s)->axisDir = gp_Dir(1, 0.3, 0.4);
      });
      d.recompute();
      check(faces(d) >= 2 && oneSided(d, gp_Dir(1, 0.3, 0.4)) && d.feature(s)->error.empty(),
            "a ring seen at a slant is split along its outline (" + std::to_string(faces(d)) + " faces)");
    }
  }

  // --- sweep with a guide rail that scales the profile ---------------------------
  {
    Document d;
    FeatureId prof = 0, path = 0, rail = 0;
    d.transact("prof", [&] { prof = d.addSketch(); d.sketchOf(prof)->addCircle(0, 0, 5); });
    d.transact("path", [&] { path = d.addSketch(); d.setSketchPlane(path, gp_Pnt(), gp_Dir(0, -1, 0), gp_Dir(1, 0, 0)); d.sketchOf(path)->addLine(0, 0, 0, 50); });
    d.transact("rail", [&] { rail = d.addSketch(); d.setSketchPlane(rail, gp_Pnt(), gp_Dir(0, -1, 0), gp_Dir(1, 0, 0)); d.sketchOf(rail)->addLine(5, 0, 10, 50); });
    FeatureId sw = 0;
    d.transact("sweep", [&] {
      sw = d.addSweep(prof, path, false, 0);
      d.feature(sw)->profiles.push_back(rail);
      d.feature(sw)->setP("railScale", 1);
    });
    d.recompute();
    const double cone = M_PI / 3 * 50 * (25 + 100 + 50);
    check(std::fabs(vol(d) - cone) < cone * 1e-3, "a sweep scaled to its rail grows into a cone (" + std::to_string(vol(d)) + " vs " + std::to_string(cone) + ")");
    d.transact("plain", [&] { d.feature(sw)->setP("railScale", 0); });
    d.recompute();
    check(std::fabs(vol(d) - M_PI * 25 * 50) < 1, "and without scaling the rail only steers it (" + std::to_string(vol(d)) + ")");
  }

  // --- local operations with several bodies ---------------------------------
  {
    Document d;
    d.transact("a", [&] { d.addBoxAt(0, 0, 0, 20, 20, 20, 0); });
    d.transact("b", [&] { d.addBoxAt(50, 0, 0, 20, 20, 20, 0); });
    const ElementKey topB = faceAt(d, gp_Pnt(60, 10, 20));
    const auto o = d.transact("pull", [&] { d.addOffsetFace(topB, 3); });
    check(o.ok && std::fabs(vol(d) - (8000 + 8000 + 1200)) < 1e-6, "press pull on the second of two bodies (" + std::to_string(vol(d)) + " " + o.error + ")");
    const ElementKey topA = faceAt(d, gp_Pnt(10, 10, 20));
    const auto sh = d.transact("shell", [&] { d.addShell({topA}, -2); });
    check(sh.ok && std::fabs(vol(d) - (8000 - 16 * 16 * 18 + 8000 + 1200)) < 1e-6 && d.bodies().size() == 2,
          "and a shell of the first, the other body untouched (" + std::to_string(vol(d)) + " " + sh.error + ")");
  }

  // --- shells OCCT's thick solid refuses ------------------------------------------
  {
    // A box with its top edges rounded, opened at a side: the open face touches the rounds.
    Document d;
    d.transact("box", [&] { d.addBox(40, 30, 20); });
    std::vector<ElementKey> topEdges;
    for (const auto& k : d.body().keys()) {
      if (k.kind != Kind::Edge) continue;
      const Resolved r = d.body().resolve(k);
      if (r.conf != Confidence::Exact || r.shapes.empty()) continue;
      GProp_GProps g; BRepGProp::LinearProperties(r.one(), g);
      if (std::fabs(g.CentreOfMass().Z() - 20) < 1e-6) topEdges.push_back(k);
    }
    d.transact("round", [&] { d.addFilletEx(topEdges, 0, 3, 3, true); });
    const double solid = vol(d);
    const ElementKey side = faceAt(d, gp_Pnt(40, 15, 8.5));
    const auto rep = d.transact("shell", [&] { d.addShell({side}, -1.5); });
    BRepClass3d_SolidClassifier inside(d.body().shape(), gp_Pnt(20, 15, 10), 1e-7), wall(d.body().shape(), gp_Pnt(0.7, 15, 10), 1e-7),
        opening(d.body().shape(), gp_Pnt(39.5, 15, 10), 1e-7);
    check(rep.ok && vol(d) < solid * 0.5 && inside.State() == TopAbs_OUT && wall.State() == TopAbs_IN && opening.State() == TopAbs_OUT,
          "a rounded box shelled open at a side that touches the rounds (" + std::to_string(vol(d)) + " " + rep.error + ")");
    // The walls round the opening stand to their full height: the rim lies in
    // the open face's plane. (The cut that opened it took the ends off them.)
    {
      BRepClass3d_SolidClassifier sideWall(d.body().shape(), gp_Pnt(39.5, 0.7, 10), 1e-7), floorAtRim(d.body().shape(), gp_Pnt(39.5, 15, 0.7), 1e-7);
      int skins = 0;
      for (TopExp_Explorer x(d.body().shape(), TopAbs_SHELL); x.More(); x.Next()) ++skins;
      check(sideWall.State() == TopAbs_IN && floorAtRim.State() == TopAbs_IN && skins == 1,
            "and its walls reach the open face (" + std::to_string(int(sideWall.State())) + " " + std::to_string(int(floorAtRim.State())) + ", " + std::to_string(skins) + " skins)");
      check(d.body().resolve(side).conf != Confidence::Exact, "the opened face is gone, its name with it");
    }
    // An L block opened at the face in its inside corner.
    Document e;
    e.transact("box", [&] { e.addBox(40, 30, 20); });
    e.transact("cut", [&] { e.addBoxAt(20, -1, 10, 30, 40, 20, 2); });
    const ElementKey step = faceAt(e, gp_Pnt(30, 15, 10));
    const auto rep2 = e.transact("shell", [&] { e.addShell({step}, -1.5); });
    check(rep2.ok && BRepCheck_Analyzer(e.body().shape()).IsValid(), "an L block shelled open at its step (" + rep2.error + ")");
    if (rep2.ok) {
      auto at = [&](double x, double y, double z) { return BRepClass3d_SolidClassifier(e.body().shape(), gp_Pnt(x, y, z), 1e-7).State(); };
      int skins = 0;
      for (TopExp_Explorer x(e.body().shape(), TopAbs_SHELL); x.More(); x.Next()) ++skins;
      check(skins == 1 && at(30, 15, 5) == TopAbs_OUT && at(30, 15, 0.7) == TopAbs_IN && at(39.25, 15, 9.5) == TopAbs_IN && at(30, 0.7, 9.5) == TopAbs_IN &&
                at(19.25, 15, 15) == TopAbs_IN && at(10, 15, 15) == TopAbs_OUT,
            "hollow, open, and its walls up to the step (" + std::to_string(skins) + " skins; " + std::to_string(int(at(30, 15, 5))) + std::to_string(int(at(30, 15, 0.7))) +
                std::to_string(int(at(39.25, 15, 9.5))) + std::to_string(int(at(30, 0.7, 9.5))) + std::to_string(int(at(19.25, 15, 15))) + std::to_string(int(at(10, 15, 15))) + ")");
    }
  }

  // --- press pull next to rounds and chamfers -----------------------------------------
  {
    auto topEdgesOf = [](const Document& d) {
      std::vector<ElementKey> out;
      for (const auto& k : d.body().keys()) {
        if (k.kind != Kind::Edge) continue;
        const Resolved r = d.body().resolve(k);
        if (r.conf != Confidence::Exact || r.shapes.empty()) continue;
        GProp_GProps g; BRepGProp::LinearProperties(r.one(), g);
        if (std::fabs(g.CentreOfMass().Z() - 20) < 1e-6) out.push_back(k);
      }
      return out;
    };
    auto allFaces = [](const Document& d) {
      std::vector<ElementKey> out;
      for (const auto& k : d.body().keys()) if (k.kind == Kind::Face) out.push_back(k);
      return out;
    };
    auto lost = [](const Document& d, const std::vector<ElementKey>& keys) {
      int n = 0;
      for (const auto& k : keys) if (d.body().resolve(k).conf != Confidence::Exact) ++n;
      return n;
    };
    const double corner = (1 - M_PI / 4) * 9;      // what a round of 3 takes off a square corner, per mm

    // The top edges rounded. A side face runs smoothly into the round above it.
    Document d;
    d.transact("box", [&] { d.addBox(40, 30, 20); });
    d.transact("round", [&] { d.addFilletEx(topEdgesOf(d), 0, 3, 3, true); });
    const double v0 = vol(d);
    const int n0 = faces(d);
    const auto before = allFaces(d);
    const ElementKey back = faceAt(d, gp_Pnt(20, 30, 8.5), 0.6), left = faceAt(d, gp_Pnt(0, 15, 8.5), 0.6);
    const ElementKey bottom = faceAt(d, gp_Pnt(20, 15, 0)), top = faceAt(d, gp_Pnt(20, 15, 20));

    auto rep = d.transact("pull", [&] { d.addOffsetFace(back, 2); });
    double dv = vol(d) - v0;
    check(rep.ok && std::fabs(dv - 2 * (800 - 2 * corner)) < 1e-3 && faces(d) == n0,
          "a face under a round pulled out takes the round with it (" + std::to_string(dv) + " " + rep.error + ")");
    check(lost(d, before) == 0 && BRepCheck_Analyzer(d.body().shape()).IsValid(), "and every face keeps its name");
    rep = d.transact("pull again", [&] { d.addOffsetFace(back, 1); });
    dv = vol(d) - v0;
    check(rep.ok && std::fabs(dv - 3 * (800 - 2 * corner)) < 1e-3, "and can be pulled again (" + std::to_string(dv) + " " + rep.error + ")");
    d.undo(); d.undo();
    check(std::fabs(vol(d) - v0) < 1e-9, "undo puts both back");

    rep = d.transact("push", [&] { d.addOffsetFace(left, -1); });
    dv = vol(d) - v0;
    check(rep.ok && std::fabs(dv + (600 - 2 * corner)) < 1e-3 && faces(d) == n0,
          "pushed in, it takes material away (" + std::to_string(dv) + " " + rep.error + ")");
    d.undo();

    rep = d.transact("pull", [&] { d.addOffsetFace(bottom, 2); });
    dv = vol(d) - v0;
    check(rep.ok && std::fabs(dv - 2400) < 1e-3 && faces(d) == n0 && lost(d, before) == 0,
          "the bottom of a rounded block pulled down (" + std::to_string(dv) + " " + rep.error + ")");
    d.undo();
    rep = d.transact("pull", [&] { d.addOffsetFace(top, 2); });
    dv = vol(d) - v0;
    check(rep.ok && std::fabs(dv - 2400) < 1e-3 && faces(d) == n0 && lost(d, before) == 0,
          "the top between four rounds pulled up, rounds and all (" + std::to_string(dv) + " " + rep.error + ")");
    d.undo();

    // Drafted, the same: the result is the block drafted first and rounded after.
    rep = d.transact("draft", [&] { d.addDraft({back}, 3 * M_PI / 180, gp_Dir(0, 0, 1)); });
    Document after;
    after.transact("box", [&] { after.addBox(40, 30, 20); });
    const auto plainFaces = allFaces(after);
    after.transact("draft", [&] { after.addDraft({faceAt(after, gp_Pnt(20, 30, 10))}, 3 * M_PI / 180, gp_Dir(0, 0, 1)); });
    check(lost(after, plainFaces) == 0, "a drafted block keeps the name of every face (" + std::to_string(lost(after, plainFaces)) + " lost)");
    after.transact("round", [&] { after.addFilletEx(topEdgesOf(after), 0, 3, 3, true); });
    check(rep.ok && std::fabs(vol(d) - vol(after)) < 1e-3 && std::fabs(vol(d) - v0) > 100 && faces(d) == n0 && lost(d, before) == 0,
          "a face under a round drafted, the round going with it (" + std::to_string(vol(d) - v0) + " vs " + std::to_string(vol(after) - v0) + " " + rep.error + ")");
    d.undo();

    // A round moved is a round resized: its middle goes that far.
    Document e;
    e.transact("box", [&] { e.addBox(40, 30, 20); });
    e.transact("round", [&] { e.addFilletEx({edgeAt(e, gp_Pnt(20, 30, 20))}, 0, 3, 3, true); });
    const double ev = vol(e);
    const ElementKey round = faceAt(e, gp_Pnt(20, 28.91, 18.91), 0.05);
    rep = e.transact("push round", [&] { e.addOffsetFace(round, -1); });
    const double bigger = 3 + 1 / (std::sqrt(2.0) - 1);
    dv = vol(e) - ev;
    check(rep.ok && std::fabs(dv + (1 - M_PI / 4) * (bigger * bigger - 9) * 40) < 1e-3 && e.body().resolve(round).conf == Confidence::Exact,
          "a round pushed in 1 becomes a round of " + std::to_string(bigger) + " (" + std::to_string(dv) + " " + rep.error + ")");
    rep = e.transact("pull round", [&] { e.addOffsetFace(round, 5); });
    check(!rep.ok && rep.error.find("round") != std::string::npos, "pulled out past the corner it is refused, and says why (" + rep.error + ")");

    // The top edges chamfered: at each corner four faces meet, and moving a
    // side face has to give one of them a new edge.
    Document c;
    c.transact("box", [&] { c.addBox(40, 30, 20); });
    c.transact("chamfer", [&] { c.addChamferEx(topEdgesOf(c), 0, 3, 3, 0, false, true); });
    const double cv = vol(c);
    const int cn = faces(c);
    const auto cBefore = allFaces(c);
    // The chamfer above it is a face like any other: it carries on along its
    // own plane to meet the side where it now is, so the side ends lower.
    const ElementKey cBack = faceAt(c, gp_Pnt(20, 30, 8.5), 0.6);
    rep = c.transact("pull", [&] { c.addOffsetFace(cBack, 2); });
    dv = vol(c) - cv;
    check(rep.ok && std::fabs(dv - 40 * 2 * 16) < 1e-3 && faces(c) == cn && lost(c, cBefore) == 0 && BRepCheck_Analyzer(c.body().shape()).IsValid(),
          "a side of a chamfered block pulled out, the chamfer running on to meet it (" + std::to_string(dv) + " " + rep.error + ")");
    c.undo();
    rep = c.transact("push", [&] { c.addOffsetFace(cBack, -1); });
    dv = vol(c) - cv;
    check(rep.ok && std::fabs(dv + (40 * 17.5 - 1.0 / 3)) < 1e-3 && faces(c) == cn && lost(c, cBefore) == 0,
          "and pushed in, the chamfer cut back (" + std::to_string(dv) + " " + rep.error + ")");
    c.undo();
    // A chamfer face itself: pushed in, a bigger chamfer.
    Document one;
    one.transact("box", [&] { one.addBox(40, 30, 20); });
    one.transact("chamfer", [&] { one.addChamferEx({edgeAt(one, gp_Pnt(20, 30, 20))}, 0, 3, 3, 0, false, true); });
    const double ov = vol(one);
    const ElementKey slope = faceAt(one, gp_Pnt(20, 28.5, 18.5), 0.2);
    rep = one.transact("push chamfer", [&] { one.addOffsetFace(slope, -std::sqrt(0.5)); });
    dv = vol(one) - ov;
    check(rep.ok && std::fabs(dv + 0.5 * (16 - 9) * 40) < 1e-3, "a chamfer face pushed in is a wider chamfer (" + std::to_string(dv) + " " + rep.error + ")");
  }

  // --- edges told apart, and seams not offered ----------------------------------------
  {
    // A notch through the corner where the top meets the back: those two
    // faces now meet along two edges, one either side of it.
    Document d;
    d.transact("box", [&] { d.addBox(40, 30, 20); });
    d.transact("notch", [&] { d.addBoxAt(15, 25, 15, 10, 10, 10, 2); });
    const ElementKey left = edgeAt(d, gp_Pnt(7.5, 30, 20)), right = edgeAt(d, gp_Pnt(32.5, 30, 20));
    auto middleOf = [&](const ElementKey& k) {
      const Resolved r = d.body().resolve(k);
      if (r.conf != Confidence::Exact || r.shapes.empty()) return gp_Pnt(1e9, 1e9, 1e9);
      GProp_GProps g; BRepGProp::LinearProperties(r.one(), g);
      return g.CentreOfMass();
    };
    check(!(left == right) && middleOf(left).Distance(gp_Pnt(7.5, 30, 20)) < 1e-6 && middleOf(right).Distance(gp_Pnt(32.5, 30, 20)) < 1e-6,
          "two edges between the same two faces each have their own name");
    const double v0 = vol(d);
    const auto rep = d.transact("round", [&] { d.addFilletEx({left}, 0, 2, 2, true); });
    const double took = v0 - vol(d);
    // What is left of the sharp corner on the right is still sharp.
    check(rep.ok && std::fabs(took - (1 - M_PI / 4) * 4 * 15) < 1e-3 && edgeAt(d, gp_Pnt(32.5, 30, 20)).seed != 0,
          "rounding the left one rounds the left one (" + std::to_string(took) + " " + rep.error + ")");

    // An edge rounded first and split afterwards, by a notch moved to before
    // the round: the round is asked which piece it means, not given one.
    Document m;
    m.transact("box", [&] { m.addBox(40, 30, 20); });
    FeatureId roundId = 0, notchId = 0;
    m.transact("round", [&] { roundId = m.addFilletEx({edgeAt(m, gp_Pnt(20, 30, 20))}, 0, 2, 2, true); });
    m.transact("notch", [&] { notchId = m.addBoxAt(15, 25, 10, 10, 10, 20, 2); });
    // (The notch is two features: the block, and the cut that takes it away.)
    const auto moved = m.transact("reorder", [&] { m.moveFeature(notchId, 1); m.moveFeature(notchId + 1, 2); });
    check(!moved.ok && moved.error.find("ambiguous") != std::string::npos && roundId != 0,
          "an edge split under a round is refused, the round asking which piece (" + moved.error + ")");

    Document c;
    c.transact("cyl", [&] { c.addCylinderOp(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1), 10, 30, 0); });
    int edges = 0;
    for (const auto& k : c.body().keys()) if (k.kind == Kind::Edge) ++edges;
    check(edges == 2, "a cylinder has two edges, its seam not among them (" + std::to_string(edges) + ")");
    Document sp;
    sp.transact("ball", [&] { sp.addSphere(gp_Pnt(0, 0, 0), 10, 0); });
    edges = 0;
    for (const auto& k : sp.body().keys()) if (k.kind == Kind::Edge) ++edges;
    check(edges == 0, "and a ball has none (" + std::to_string(edges) + ")");
  }

  // --- the regions of a sketch ----------------------------------------------------------
  {
    using sketch::Sketch;
    auto areas = [](const Sketch& sk) {
      std::vector<double> a;
      for (const auto& p : profilesOf(sk)) {
        bool ok = false;
        const TopoDS_Face f = profileToFace(p, ok);
        GProp_GProps g;
        if (ok) BRepGProp::SurfaceProperties(f, g);
        a.push_back(ok ? g.Mass() : -1);
      }
      std::sort(a.begin(), a.end());
      return a;
    };
    auto are = [](const std::vector<double>& got, std::vector<double> want) {
      std::sort(want.begin(), want.end());
      if (got.size() != want.size()) return false;
      for (std::size_t i = 0; i < got.size(); ++i) if (std::fabs(got[i] - want[i]) > 1e-3) return false;
      return true;
    };
    auto list = [](const std::vector<double>& a) { std::string t; for (double v : a) t += std::to_string(v) + " "; return t; };

    Sketch across;
    across.addLine(0, 0, 25, 0); across.addLine(25, 0, 25, 10); across.addLine(25, 10, 0, 10); across.addLine(0, 10, 0, 0);
    across.addLine(10, 0, 10, 10);
    check(are(areas(across), {100, 150}), "a line across a rectangle makes two regions of it (" + list(areas(across)) + ")");

    Sketch venn;
    venn.addCircle(0, 0, 10); venn.addCircle(10, 0, 10);
    const double lens = 200 * std::acos(0.5) - 5 * std::sqrt(300.0);
    check(are(areas(venn), {lens, 100 * M_PI - lens, 100 * M_PI - lens}), "two overlapping circles are three regions (" + list(areas(venn)) + ")");

    Sketch stray;
    stray.addLine(0, 0, 10, 0); stray.addLine(10, 0, 0, 10); stray.addLine(0, 10, 0, 0); stray.addLine(0, 0, -5, -5);
    check(are(areas(stray), {50}), "a stray line at a corner leaves the triangle a region (" + list(areas(stray)) + ")");

    Sketch first;        // the same, the stray line drawn first and running into the corner
    first.addLine(-5, -5, 0, 0); first.addLine(0, 0, 10, 0); first.addLine(10, 0, 0, 10); first.addLine(0, 10, 0, 0);
    check(are(areas(first), {50}), "whichever was drawn first (" + list(areas(first)) + ")");

    Sketch twice;
    twice.addLine(0, 0, 10, 0); twice.addLine(10, 0, 10, 10); twice.addLine(10, 10, 0, 10); twice.addLine(0, 10, 0, 0); twice.addLine(0, 0, 10, 0);
    check(are(areas(twice), {100}), "a side drawn twice is still one square (" + list(areas(twice)) + ")");

    Sketch shared;       // two rectangles drawn side by side: the side between them is two lines
    shared.addLine(0, 0, 10, 0); shared.addLine(10, 0, 10, 10); shared.addLine(10, 10, 0, 10); shared.addLine(0, 10, 0, 0);
    shared.addLine(10, 0, 25, 0); shared.addLine(25, 0, 25, 10); shared.addLine(25, 10, 10, 10); shared.addLine(10, 10, 10, 0);
    check(are(areas(shared), {100, 150}), "two rectangles sharing a side are two regions (" + list(areas(shared)) + ")");

    Sketch nested;
    nested.addLine(0, 0, 40, 0); nested.addLine(40, 0, 40, 20); nested.addLine(40, 20, 0, 20); nested.addLine(0, 20, 0, 0);
    nested.addCircle(20, 10, 6); nested.addCircle(20, 10, 2);
    const auto np = profilesOf(nested);
    check(are(areas(nested), {800 - 36 * M_PI, 32 * M_PI, 4 * M_PI}) && np.size() == 3 && np[0].depth == 0 && np[1].depth == 1 && np[2].depth == 2 &&
          np[0].inner.size() == 1 && np[1].inner.size() == 1,
          "a plate, the ring in its hole and the island, in the order drawn (" + list(areas(nested)) + ")");

    // The outline drawn clockwise, as a rectangle dragged from its top left is.
    Sketch cw;
    cw.addLine(0, 20, 40, 20); cw.addLine(40, 20, 40, 0); cw.addLine(40, 0, 0, 0); cw.addLine(0, 0, 0, 20);
    cw.addCircle(20, 10, 4);
    const auto cp = profilesOf(cw);
    const Body plate = cp.empty() ? Body() : pad(1, cp[0], 5);
    check(!plate.isNull() && std::fabs(plate.volume() - (800 - 16 * M_PI) * 5) < 1e-3,
          "a plate drawn clockwise with a hole in it extrudes (" + std::to_string(plate.isNull() ? 0.0 : plate.volume()) + ")");

    // A picked region stays that region.
    Document d;
    FeatureId sk = 0, pd = 0;
    sketch::EntityId circle = 0;
    d.transact("sketch", [&] { sk = d.addSketch(); circle = d.sketchOf(sk)->addCircle(10, 0, 4); });
    d.transact("pad", [&] { pd = d.addPadEx(sk, 5, 0, 0, 0, -1); d.feature(pd)->props["profiles"] = "0"; });
    const double disk = M_PI * 16 * 5;
    d.transact("more", [&] { auto* s2 = d.sketchOf(sk); s2->addLine(60, 0, 70, 0); s2->addLine(70, 0, 60, 8); s2->addLine(60, 8, 60, 0); });
    check(std::fabs(vol(d) - disk) < 1e-3, "an extruded disk is still the disk once a triangle is drawn beside it (" + std::to_string(vol(d)) + ")");
    d.transact("cut", [&] { d.sketchOf(sk)->addLine(10, -4, 10, 4); });
    check(std::fabs(vol(d) - disk) < 1e-3, "and both halves of it once a line is drawn across it (" + std::to_string(vol(d)) + ")");
    const auto gone = d.transact("erase", [&] { d.sketchOf(sk)->removeEntity(circle); });
    check(!gone.ok && gone.error.find("profile") != std::string::npos, "its circle deleted, the extrude says its profile is gone (" + gone.error + ")");

    // A path in whatever order it was drawn; legs that meet at a corner; a ring swept.
    Sketch inOrder, shuffled;
    inOrder.addLine(0, 0, 10, 0); inOrder.addLine(10, 0, 20, 0); inOrder.addLine(20, 0, 30, 0);
    shuffled.addLine(0, 0, 10, 0); shuffled.addLine(20, 0, 30, 0); shuffled.addLine(10, 0, 20, 0);
    auto lengthOf = [](const TopoDS_Wire& w) { if (w.IsNull()) return 0.0; GProp_GProps g; BRepGProp::LinearProperties(w, g); return g.Mass(); };
    check(std::fabs(lengthOf(pathOf(inOrder)) - 30) < 1e-9 && std::fabs(lengthOf(pathOf(shuffled)) - 30) < 1e-9,
          "a path is all its curves whatever order they were drawn in (" + std::to_string(lengthOf(pathOf(shuffled))) + ")");
    const gp_Dir xz(0, -1, 0);
    {
      Document t; FeatureId prof = 0, path = 0;
      t.transact("profile", [&] { prof = t.addSketch(); t.sketchOf(prof)->addCircle(0, 0, 5); t.sketchOf(prof)->addCircle(0, 0, 3); });
      t.transact("path", [&] { path = t.addSketch(); t.setSketchPlane(path, gp_Pnt(), xz, gp_Dir(1, 0, 0)); t.sketchOf(path)->addLine(0, 0, 0, 30); });
      const auto ps = profilesOf(*t.sketchOf(prof));
      int ring = -1;
      for (std::size_t i = 0; i < ps.size(); ++i) if (ps[i].inner.size() == 1) ring = int(i);
      const auto r = t.transact("sweep", [&] { const auto id = t.addSweep(prof, path, false, 0); t.feature(id)->setP("profile", ring); });
      check(r.ok && std::fabs(vol(t) - M_PI * 16 * 30) < 0.5, "a ring swept along a path is a tube (" + std::to_string(vol(t)) + " " + r.error + ")");
    }
    {
      Document t; FeatureId prof = 0, path = 0;
      t.transact("profile", [&] { prof = t.addSketch(); t.sketchOf(prof)->addCircle(0, 0, 2); });
      t.transact("path", [&] { path = t.addSketch(); t.setSketchPlane(path, gp_Pnt(), xz, gp_Dir(1, 0, 0)); auto* s2 = t.sketchOf(path); s2->addLine(0, 0, 0, 30); s2->addLine(0, 30, 40, 30); });
      const auto r = t.transact("sweep", [&] { t.addSweep(prof, path, false, 0); });
      check(r.ok && std::fabs(vol(t) - M_PI * 4 * 70) < 1.0, "a sweep round a sharp corner has both legs (" + std::to_string(vol(t)) + " " + r.error + ")");
    }
    {
      Document t; FeatureId prof = 0, path = 0;
      t.transact("profile", [&] { prof = t.addSketch(); t.setSketchPlane(prof, gp_Pnt(20, 0, 0), xz, gp_Dir(1, 0, 0)); t.sketchOf(prof)->addCircle(0, 0, 2); });
      t.transact("path", [&] { path = t.addSketch(); t.sketchOf(path)->addCircle(0, 0, 20); });
      const auto r = t.transact("sweep", [&] { t.addSweep(prof, path, false, 0); });
      check(r.ok && std::fabs(vol(t) - 2 * M_PI * M_PI * 20 * 4) < 1.0, "a circle swept round a circle is a ring (" + std::to_string(vol(t)) + " " + r.error + ")");
    }
  }

  // --- drawings and models read from files ----------------------------------------------
  {
    const std::string dir = std::filesystem::temp_directory_path().string();
    // A polyline segment bulging more than half a turn: bulge 2 on (0,0)->(2,0)
    // is centred below the chord and passes through (1, -2).
    const std::string dxf = dir + "/facecad_bulge.dxf";
    { std::ofstream o(dxf); o << "0\nSECTION\n2\nENTITIES\n0\nLWPOLYLINE\n8\n0\n90\n2\n70\n0\n10\n0\n20\n0\n42\n2\n10\n2\n20\n0\n0\nENDSEC\n0\nEOF\n"; }
    sketch::Sketch s;
    const DrawingImport di = importDXF(s, dxf);
    double cx = 0, cy = 0, r = 0;
    bool arc = false;
    for (const auto& e : s.entities())
      if (e.type == sketch::GeomType::Arc) arc = s.circleOf(e.id, cx, cy, r);
    check(di.ok && arc && std::fabs(cx - 1) < 1e-9 && std::fabs(cy + 0.75) < 1e-9 && std::fabs(r - 1.25) < 1e-9,
          "a DXF bulge of more than half a turn is the long way round (centre " + std::to_string(cx) + ", " + std::to_string(cy) + ")");
    std::remove(dxf.c_str());

    // A file with a solid and a loose face: both come in.
    const std::string brep = dir + "/facecad_solid_and_face.brep";
    {
      BRep_Builder bb;
      TopoDS_Compound c;
      bb.MakeCompound(c);
      bb.Add(c, makeBox(1, 10, 10, 10).shape());
      bb.Add(c, BRepBuilderAPI_MakeFace(gp_Pln(gp_Pnt(30, 0, 0), gp_Dir(0, 0, 1)), 0, 10, 0, 10).Face());
      BRepTools::Write(c, brep.c_str());
    }
    std::vector<Body> bodies;
    const ImportReport ir = importFile(brep, 5, bodies);
    check(ir.ok && ir.solids == 1 && ir.surfaces == 1 && bodies.size() == 2,
          "a file with a solid and a surface gives both (" + std::to_string(ir.solids) + " + " + std::to_string(ir.surfaces) + ")");
    std::remove(brep.c_str());
  }

  // --- half a round part mirrored back into a whole one ----------------------------------
  {
    auto ringSketch = [](Document& d) {
      FeatureId sk = 0;
      d.transact("sketch", [&] {
        sk = d.addSketch(); d.setSketchPlane(sk, gp_Pnt(), gp_Dir(0, -1, 0), gp_Dir(1, 0, 0));
        auto* s = d.sketchOf(sk);
        s->addLine(10, 0, 15, 0); s->addLine(15, 0, 15, 5); s->addLine(15, 5, 10, 5); s->addLine(10, 5, 10, 0);
      });
      return sk;
    };
    const double ring = M_PI * 125 * 5;
    Document d;
    const FeatureId sk = ringSketch(d);
    d.transact("revolve", [&] { d.addRevolve(sk, gp_Pnt(), gp_Dir(0, 0, 1), M_PI, 0); });
    auto r = d.transact("mirror", [&] { d.addMirror(gp_Pnt(), gp_Dir(0, 1, 0)); });
    check(r.ok && std::fabs(vol(d) - ring) < 1e-2 && BRepCheck_Analyzer(d.body().shape()).IsValid(),
          "half a ring mirrored about its cut is the ring (" + std::to_string(vol(d)) + " " + r.error + ")");

    Document b;
    b.transact("ball", [&] { b.addSphere(gp_Pnt(), 10, 0); });
    b.transact("split", [&] { b.addSplitBody(gp_Pnt(), gp_Dir(1, 0, 0), false); });
    r = b.transact("mirror", [&] { b.addMirror(gp_Pnt(), gp_Dir(1, 0, 0)); });
    check(r.ok && std::fabs(vol(b) - 4.0 / 3 * M_PI * 1000) < 1e-2, "half a ball mirrored is the ball (" + std::to_string(vol(b)) + " " + r.error + ")");

    Document v;
    const FeatureId vs = ringSketch(v);
    r = v.transact("revolve", [&] { const auto id = v.addRevolve(vs, gp_Pnt(), gp_Dir(0, 0, 1), 2 * M_PI, 0); v.feature(id)->setP("extent", 1); });
    check(r.ok && std::fabs(vol(v) - ring) < 1e-2, "a symmetric revolve all the way round closes up (" + std::to_string(vol(v)) + " " + r.error + ")");
  }

  // --- scale, thicken, split, thread ------------------------------------------------------
  {
    // Scaled the same every way, a box is still six flat faces: a hole and a
    // sketch still find the top.
    Document d;
    d.transact("box", [&] { d.addBox(20, 15, 10); });
    auto r = d.transact("scale", [&] { d.addScale(2, 2, 2); });
    int flat = 0;
    for (TopExp_Explorer e(d.body().shape(), TopAbs_FACE); e.More(); e.Next())
      if (BRepAdaptor_Surface(TopoDS::Face(e.Current())).GetType() == GeomAbs_Plane) ++flat;
    check(r.ok && flat == 6 && std::fabs(vol(d) - 8 * 3000) < 1e-6, "a box scaled x2 is still flat-faced (" + std::to_string(flat) + " of 6)");
    const ElementKey top = faceAt(d, gp_Pnt(20, 15, 20));
    FeatureId sk = 0;
    bool placed = false;
    d.transact("sketch", [&] { sk = d.addSketch(); placed = d.setSketchPlaneOnFace(sk, top); });
    check(placed && std::fabs(d.sketchPlane(sk).Location().Z() - 20) < 1e-9, "a sketch on its top is on its top (z " + std::to_string(d.sketchPlane(sk).Location().Z()) + ")");
    r = d.transact("hole", [&] { d.addHole(top, Document::HoleType::Simple, 6, 0, 0, 0, 0, 0.5, 0.5); });
    check(r.ok && std::fabs(vol(d) - (24000 - M_PI * 9 * 20)) < 1e-3, "and a hole goes through it (" + std::to_string(vol(d)) + " " + r.error + ")");

    // Scaled unevenly, flat faces are still planes: a stretched box is a box.
    Document u;
    u.transact("box", [&] { u.addBox(20, 15, 10); });
    u.transact("scale", [&] { u.addScale(2, 1, 0.5); });
    int uflat = 0;
    for (TopExp_Explorer e(u.body().shape(), TopAbs_FACE); e.More(); e.Next())
      if (BRepAdaptor_Surface(TopoDS::Face(e.Current())).GetType() == GeomAbs_Plane) ++uflat;
    check(uflat == 6 && std::fabs(vol(u) - 3000) < 1e-6, "a box stretched 2 x 1 x 0.5 has six flat faces (" + std::to_string(uflat) + ")");
    const ElementKey utop = faceAt(u, gp_Pnt(20, 7.5, 5));
    r = u.transact("hole", [&] { u.addHole(utop, Document::HoleType::Simple, 6, 0, 0, 0, 0, 0.5, 0.5); });
    check(r.ok && std::fabs(vol(u) - (3000 - M_PI * 9 * 5)) < 1e-2, "a hole in its top (" + std::to_string(vol(u)) + " " + r.error + ")");
    r = u.transact("pull", [&] { u.addOffsetFace(utop, 2); });
    check(r.ok && std::fabs(vol(u) - (3000 - M_PI * 9 * 5 + (600 - M_PI * 9) * 2)) < 1e-2, "and the top pulls up (" + std::to_string(vol(u)) + " " + r.error + ")");

    // A stretched cylinder is an elliptic one, and measures as one.
    Document ec;
    ec.transact("cyl", [&] { ec.addCylinderOp(gp_Pnt(), gp_Dir(0, 0, 1), 10, 20, 0); });
    ec.transact("scale", [&] { ec.addScale(2, 1, 1); });
    const double ecv = ec.body().volume(), ell = 2 * M_PI * 100 * 20;
    check(std::fabs(ecv - ell) < 1e-4 * ell, "the volume of a stretched cylinder is right to four figures (" + std::to_string(ecv) + " for " + std::to_string(ell) + ")");

    Document t;
    t.transact("box", [&] { t.addBox(40, 30, 20); });
    r = t.transact("thicken", [&] { t.addThicken(2); });
    check(r.ok && vol(t) > 24000 && std::fabs(vol(t) - 35564.484) < 1.0, "thickened outwards a box is bigger, and the right way out (" + std::to_string(vol(t)) + " " + r.error + ")");

    // Split in two and both kept: two bodies, two names, every face pickable.
    Document sp;
    sp.transact("box", [&] { sp.addBox(40, 30, 20); });
    r = sp.transact("split", [&] { sp.addSplitBody(gp_Pnt(10, 0, 0), gp_Dir(1, 0, 0), true); });
    const auto parts = sp.bodies();
    int unnamed = 0;
    for (TopExp_Explorer e(sp.body().shape(), TopAbs_FACE); e.More(); e.Next()) { ElementKey k; if (!sp.body().keyOf(e.Current(), k)) ++unnamed; }
    check(r.ok && parts.size() == 2 && parts[0].id != parts[1].id && parts[0].id != 0 && parts[1].id != 0 && unnamed == 0,
          "split and both kept: two bodies with their own ids, no face without a name (" + std::to_string(unnamed) + " unnamed)");
    if (parts.size() == 2) {
      const double before = vol(sp);
      const auto rm = sp.transact("remove", [&] { sp.addRemoveBodies({parts[1].id}); });
      check(rm.ok && vol(sp) > 1 && vol(sp) < before - 1, "removing one of them leaves the other (" + std::to_string(vol(sp)) + ")");
    }

    // A thread over the whole of a bolt takes the groove out and nothing else.
    Document b;
    b.transact("bolt", [&] { b.addCylinderOp(gp_Pnt(), gp_Dir(0, 0, 1), 5, 30, 0); });
    ElementKey wall;
    for (const auto& k : b.body().keys()) {
      if (k.kind != Kind::Face) continue;
      const Resolved rr = b.body().resolve(k);
      if (!rr.shapes.empty() && BRepAdaptor_Surface(TopoDS::Face(rr.one())).GetType() == GeomAbs_Cylinder) wall = k;
    }
    const double bolt = vol(b);
    r = b.transact("thread", [&] { b.addThread(wall, 1.5, 0, true, true, "custom"); });
    const double removed = bolt - vol(b);
    check(r.ok && removed > 120 && removed < 360 && solids(b) == 1, "a thread the length of a bolt cuts its groove (" + std::to_string(removed) + " " + r.error + ")");
  }

  // --- names that hold through edits to the timeline -------------------------------------
  {
    auto faceKeys = [](const Document& d) {
      std::vector<ElementKey> out;
      for (const auto& k : d.body().keys()) if (k.kind == Kind::Face) out.push_back(k);
      return out;
    };
    auto fresh = [&](const Document& d, const std::vector<ElementKey>& before) {
      // The face that is there now and was not before.
      ElementKey found;
      for (const auto& k : faceKeys(d)) if (std::find(before.begin(), before.end(), k) == before.end()) found = k;
      return found;
    };

    // Deleting a hole takes the hole, not a round on an edge that has nothing to do with it.
    Document d;
    FeatureId hole = 0, fil = 0;
    d.transact("box", [&] { d.addBox(40, 30, 20); });
    d.transact("hole", [&] { hole = d.addHole(faceAt(d, gp_Pnt(20, 15, 20)), Document::HoleType::Simple, 6, 0, 0, 0, 0, 0.5, 0.5); });
    d.transact("round", [&] { fil = d.addFilletEx({edgeAt(d, gp_Pnt(0, 0, 10))}, 0, 3, 3, true); });
    check(d.dependents(hole).empty(), "a round on a corner of the box is not built on a hole in its top (" + std::to_string(d.dependents(hole).size()) + ")");
    const auto del = d.transact("delete", [&] { d.removeFeature(hole); });
    check(del.ok && d.feature(fil) && std::fabs(vol(d) - (24000 - (9 - 9 * M_PI / 4) * 20)) < 1e-3,
          "deleting the hole leaves the round (" + std::to_string(vol(d)) + ")");

    // A boss with a round on it, and a hole made in between: the round is the boss's.
    Document b;
    FeatureId sk = 0, pad = 0;
    b.transact("box", [&] { b.addBox(40, 30, 20); });
    b.transact("boss", [&] { sk = b.addSketch(); b.setSketchPlaneOnFace(sk, faceAt(b, gp_Pnt(20, 15, 20))); square(*b.sketchOf(sk), 5, 5, 10, 10); pad = b.addPad(sk, 5, 1); });
    b.transact("hole", [&] { b.addHole(faceAt(b, gp_Pnt(20, 15, 0)), Document::HoleType::Simple, 4, 5, 0, 0, 0, 0.5, 0.5); });
    b.transact("round", [&] { b.addFilletByKeys({edgeAt(b, gp_Pnt(5, 5, 22.5))}, 1, true); });
    check(b.dependents(pad).size() == 1, "a round on the boss is built on the boss, whatever was made in between (" + std::to_string(b.dependents(pad).size()) + ")");
    const auto delBoss = b.transact("delete", [&] { b.removeFeature(sk); });
    check(delBoss.ok, "and goes with it when the boss is deleted (" + delBoss.error + ")");

    // A sketch does not go after the pad made from it.
    Document m;
    FeatureId ms = 0, mp = 0;
    m.transact("box", [&] { m.addBox(40, 30, 20); });
    m.transact("sketch", [&] { ms = m.addSketch(); m.setSketchPlaneOnFace(ms, faceAt(m, gp_Pnt(20, 15, 20))); square(*m.sketchOf(ms), 5, 5, 10, 10); });
    m.transact("pad", [&] { mp = m.addPad(ms, 5, 1); });
    std::string why;
    const bool movedSketch = m.moveFeature(ms, 2, &why);
    check(!movedSketch && why.find("built on it") != std::string::npos, "a sketch cannot be moved after its extrude (" + why + ")");
    std::string why2;
    const bool movedPad = m.moveFeature(mp, 0, &why2);
    check(!movedPad && !why2.empty(), "nor the extrude before the box its sketch is on (" + why2 + ")");

    // The wall of a hole is the wall of the hole, moved, resized, or the part made taller.
    Document h;
    FeatureId hbox = 0, hh = 0;
    h.transact("box", [&] { hbox = h.addBox(40, 30, 20); });
    const auto beforeHole = faceKeys(h);
    h.transact("hole", [&] { hh = h.addHole(faceAt(h, gp_Pnt(20, 15, 20)), Document::HoleType::Simple, 6, 0, 0, 0, 0, 0.5, 0.5); });
    const ElementKey wall = fresh(h, beforeHole);
    h.transact("bigger", [&] { h.feature(hh)->setP("dia", 8); });
    const bool afterDia = h.body().resolve(wall).conf == Confidence::Exact;
    h.transact("moved", [&] { h.feature(hh)->setP("u", 0.25); });
    const bool afterMove = h.body().resolve(wall).conf == Confidence::Exact;
    h.transact("taller", [&] { h.feature(hbox)->setP("dz", 30); });
    check(afterDia && afterMove && h.body().resolve(wall).conf == Confidence::Exact, "the wall of a hole keeps its name when the hole is resized or moved or the part grows");

    // The inside of a shell's floor, when the wall is made thicker.
    Document sh;
    FeatureId shell = 0;
    sh.transact("box", [&] { sh.addBox(40, 30, 20); });
    sh.transact("shell", [&] { shell = sh.addShell({faceAt(sh, gp_Pnt(20, 15, 20))}, -2); });
    const ElementKey floor = faceAt(sh, gp_Pnt(20, 15, 2));
    sh.transact("thicker", [&] { sh.feature(shell)->setP("t", -5); });
    const Resolved fr = sh.body().resolve(floor);
    GProp_GProps fg;
    if (!fr.shapes.empty()) BRepGProp::SurfaceProperties(fr.one(), fg);
    check(fr.conf == Confidence::Exact && std::fabs(fg.CentreOfMass().Z() - 5) < 1e-6, "the floor inside a shell keeps its name when the wall is made thicker");

    // Half a face keeps its name, and a hole on it stays on it.
    Document sp;
    FeatureId spBox = 0;
    sp.transact("box", [&] { spBox = sp.addBox(40, 30, 20); });
    sp.transact("slot", [&] { sp.addBoxAt(15, -1, 15, 10, 32, 10, 2); });
    const ElementKey left = faceAt(sp, gp_Pnt(7.5, 15, 20));
    sp.transact("hole", [&] { sp.addHole(left, Document::HoleType::Simple, 4, 5, 0, 0, 0, 0.5, 0.5); });
    bool stayed = true;
    for (double dz : {22.0, 24.0, 18.0, 21.0}) {
      const auto r = sp.transact("dz", [&] { sp.feature(spBox)->setP("dz", dz); });
      const Resolved lr = sp.body().resolve(left);
      GProp_GProps g;
      if (!lr.shapes.empty()) BRepGProp::SurfaceProperties(lr.one(), g);
      // The piece with the hole in it is the one on the left.
      if (!r.ok || lr.conf != Confidence::Exact || g.CentreOfMass().X() > 15) stayed = false;
    }
    check(stayed, "the left half of a slotted top is still the left half, with its hole, as the part is resized");
    // Tall enough that the slot is a tunnel and the top is whole again.
    const auto whole = sp.transact("dz", [&] { sp.feature(spBox)->setP("dz", 31.0); });
    check(whole.ok && sp.body().resolve(left).conf == Confidence::Matched, "and when the top is whole again, the half is found in it (" + whole.error + ")");

    // A part mirrored in one of its own faces: one solid, every face and edge named.
    Document mi;
    mi.transact("box", [&] { mi.addBox(40, 30, 20); });
    const auto mr = mi.transact("mirror", [&] { mi.addMirrorOnFace(faceAt(mi, gp_Pnt(0, 15, 10))); });
    int unnamedFaces = 0, unnamedEdges = 0;
    for (TopExp_Explorer e(mi.body().shape(), TopAbs_FACE); e.More(); e.Next()) { ElementKey k; if (!mi.body().keyOf(e.Current(), k)) ++unnamedFaces; }
    TopTools_IndexedMapOfShape em;
    TopExp::MapShapes(mi.body().shape(), TopAbs_EDGE, em);
    for (int i = 1; i <= em.Extent(); ++i) { ElementKey k; if (!mi.body().keyOf(em(i), k)) ++unnamedEdges; }
    const auto mb = mi.bodies();
    check(mr.ok && std::fabs(vol(mi) - 48000) < 1e-6 && unnamedFaces == 0 && unnamedEdges == 0 && mb.size() == 1 && mb[0].id != 0,
          "a box mirrored in its own face is one body with every face and edge named (" + std::to_string(unnamedFaces) + ", " + std::to_string(unnamedEdges) + " unnamed)");
    const auto pull = mi.transact("pull", [&] { mi.addOffsetFace(faceAt(mi, gp_Pnt(0, 15, 20)), 3); });
    check(pull.ok && std::fabs(vol(mi) - (48000 + 80 * 30 * 3)) < 1e-3, "and its top, now twice as long, pulls up as one face (" + std::to_string(vol(mi)) + " " + pull.error + ")");

    // A round keeps the name of its face when something is added before it.
    Document r;
    r.transact("box", [&] { r.addBox(40, 30, 20); });
    const auto beforeRound = faceKeys(r);
    r.transact("round", [&] { r.addFilletEx({edgeAt(r, gp_Pnt(0, 0, 10))}, 0, 3, 3, true); });
    const ElementKey roundFace = fresh(r, beforeRound);
    r.transact("back", [&] { r.setMarker(1); });
    r.transact("hole", [&] { r.addHole(faceAt(r, gp_Pnt(20, 15, 0)), Document::HoleType::Simple, 4, 5, 0, 0, 0, 0.5, 0.5); });
    const auto fwd = r.transact("forward", [&] { r.setMarker(0); });
    check(fwd.ok && r.body().resolve(roundFace).conf == Confidence::Exact, "the face of a round has the same name after a hole is put in before it");
  }

  std::printf("\n-- what the second review of bodies and features found\n");
  auto solidAt = [](const Document& d, const gp_Pnt& p) {
    for (TopExp_Explorer e(d.body().shape(), TopAbs_SOLID); e.More(); e.Next())
      if (BRepClass3d_SolidClassifier(e.Current(), p, 1e-7).State() == TopAbs_IN) return true;
    return false;
  };
  {
    // A countersink is the head diameter asked for at the face, on a small
    // plate and on a large one (the error grew with the part).
    for (double dx : {40.0, 400.0}) {
      Document d;
      d.transact("plate", [&] { d.addBox(dx, 30, 20); });
      const auto r = d.transact("hole", [&] {
        d.addHole(faceAt(d, gp_Pnt(dx / 2, 15, 20)), Document::HoleType::Countersink, 6, 0, 12, 0, M_PI / 2, 0.5, 0.5);
      });
      double mouth = 0;
      if (r.ok)
        for (TopExp_Explorer e(d.body().shape(), TopAbs_EDGE); e.More(); e.Next()) {
          BRepAdaptor_Curve cu(TopoDS::Edge(e.Current()));
          if (cu.GetType() == GeomAbs_Circle && std::fabs(cu.Circle().Location().Z() - 20) < 1e-6) mouth = std::max(mouth, 2 * cu.Circle().Radius());
        }
      const double removed = dx * 30 * 20 - vol(d);
      check(r.ok && std::fabs(mouth - 12) < 1e-6 && std::fabs(removed - 678.584) < 1e-2,
            "a 12 mm countersink on a " + std::to_string(int(dx)) + " mm plate is 12 across at the face (" + std::to_string(mouth) + ")");
    }
    // The same at sketch points.
    Document p;
    p.transact("plate", [&] { p.addBox(400, 30, 20); });
    FeatureId sk = 0;
    std::uint64_t pt = 0;
    p.transact("sk", [&] {
      sk = p.addSketch();
      p.setSketchPlane(sk, gp_Pnt(0, 0, 20), gp_Dir(0, 0, 1), gp_Dir(1, 0, 0));
      pt = p.sketchOf(sk)->addPoint(200, 15);
    });
    const auto pr = p.transact("holes", [&] { p.addPointHoles(sk, {pt}, 2, 6, 0, 12, 0, M_PI / 2, 0, false); });
    double mouth = 0;
    if (pr.ok)
      for (TopExp_Explorer e(p.body().shape(), TopAbs_EDGE); e.More(); e.Next()) {
        BRepAdaptor_Curve cu(TopoDS::Edge(e.Current()));
        if (cu.GetType() == GeomAbs_Circle && std::fabs(cu.Circle().Location().Z() - 20) < 1e-6) mouth = std::max(mouth, 2 * cu.Circle().Radius());
      }
    check(pr.ok && std::fabs(mouth - 12) < 1e-6, "and at a sketch point (" + std::to_string(mouth) + " " + pr.error + ")");
  }
  {
    // A pattern of a pocket and the pin standing in it: each copy has its pin.
    Document d;
    FeatureId sk = 0, pocket = 0, sk2 = 0, pin = 0;
    d.transact("plate", [&] { d.addBox(60, 40, 10); });
    d.transact("sk", [&] {
      sk = d.addSketch();
      d.setSketchPlane(sk, gp_Pnt(0, 0, 10), gp_Dir(0, 0, 1), gp_Dir(1, 0, 0));
      square(*d.sketchOf(sk), 5, 5, 10, 10);
    });
    d.transact("pocket", [&] { pocket = d.addPad(sk, -4, 2); });
    d.transact("sk2", [&] {
      sk2 = d.addSketch();
      d.setSketchPlane(sk2, gp_Pnt(0, 0, 6), gp_Dir(0, 0, 1), gp_Dir(1, 0, 0));
      d.sketchOf(sk2)->addCircle(10, 10, 2);
    });
    d.transact("pin", [&] { pin = d.addPad(sk2, 4, 1); });
    const double unit = 400 - M_PI * 16;
    const bool made = std::fabs((24000 - vol(d)) - unit) < 1e-3;
    Document::PatternSpec sp;
    sp.type = 0; sp.mode = 1; sp.sources = {pin, pocket};       // in whatever order they were picked
    sp.dir1 = gp_Dir(1, 0, 0); sp.count = 2; sp.step = 30;
    const auto r = d.transact("pattern", [&] { d.addPattern(sp); });
    check(made && r.ok && solidAt(d, gp_Pnt(40, 10, 8)) && std::fabs((24000 - vol(d)) - 2 * unit) < 1e-2,
          "a pattern of a pocket and the pin in it copies the pin too (removed " + std::to_string(24000 - vol(d)) + ", want " +
              std::to_string(2 * unit) + " " + r.error + ")");
  }
  {
    // An Intersect of bodies that share nothing is refused, and the bodies stay.
    Document d;
    FeatureId a = 0, b = 0;
    d.transact("a", [&] { a = d.addBoxAt(0, 0, 0, 20, 20, 20, 0); });
    d.transact("b", [&] { b = d.addBoxAt(50, 0, 0, 20, 20, 20, 0); });
    const auto r = d.transact("intersect", [&] { d.addCombine(a, {b}, 2, false); });
    check(!r.ok && !r.error.empty() && solids(d) == 2, "Combine/Intersect of bodies 30 apart is refused (" + r.error + ")");
    const auto r2 = d.transact("box", [&] { d.addBoxAt(100, 0, 0, 5, 5, 5, 3); });
    check(!r2.ok && solids(d) == 2, "so is a box set to Intersect that touches nothing (" + r2.error + ")");
    FeatureId sk = 0;
    d.transact("sk", [&] {
      sk = d.addSketch();
      d.setSketchPlane(sk, gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1), gp_Dir(1, 0, 0));
      square(*d.sketchOf(sk), 200, 0, 5, 5);
    });
    const auto r3 = d.transact("pad", [&] { d.addPad(sk, 8, 3); });
    check(!r3.ok && solids(d) == 2, "and an Intersect extrude beside the model (" + r3.error + ")");
    // A cut that would leave nothing is refused too.
    Document c;
    c.transact("box", [&] { c.addBox(10, 10, 10); });
    const auto r4 = c.transact("cut", [&] { c.addBoxAt(-5, -5, -5, 30, 30, 30, 2); });
    check(!r4.ok && solids(c) == 1 && std::fabs(vol(c) - 1000) < 1e-6, "a Cut that would swallow the whole body is refused (" + r4.error + ")");
  }
  {
    // One piece of a split face is pulled on its own: the other piece stays.
    for (double dist : {5.0, -5.0}) {
      Document d;
      d.transact("box", [&] { d.addBox(40, 30, 20); });
      d.transact("split", [&] { d.addSplitFaces({faceAt(d, gp_Pnt(20, 15, 20))}, ElementKey(), gp_Pnt(10, 0, 0), gp_Dir(1, 0, 0)); });
      const ElementKey small = faceAt(d, gp_Pnt(5, 15, 20)), big = faceAt(d, gp_Pnt(25, 15, 20));
      const auto r = d.transact("press pull", [&] { d.addOffsetFace(small, dist); });
      const bool otherMoved = dist > 0 ? solidAt(d, gp_Pnt(25, 15, 20.5)) : !solidAt(d, gp_Pnt(25, 15, 19.5));
      int unnamed = 0;
      for (TopExp_Explorer e(d.body().shape(), TopAbs_FACE); e.More(); e.Next()) { ElementKey k; if (!d.body().keyOf(e.Current(), k)) ++unnamed; }
      check(small.feature && big.feature && !(small == big) && r.ok && !otherMoved && std::fabs(vol(d) - (24000 + 300 * dist)) < 1e-3,
            "one piece of a split top pulled by " + std::to_string(int(dist)) + " moves alone (" + std::to_string(vol(d)) + " " + r.error + ")");
      check(unnamed == 0 && d.body().resolve(small).conf == Confidence::Exact && d.body().resolve(big).conf == Confidence::Exact,
            "and every face, the new wall included, has a name (" + std::to_string(unnamed) + " without)");
      const auto again = d.transact("again", [&] { d.addOffsetFace(small, dist); });
      check(again.ok && std::fabs(vol(d) - (24000 + 600 * dist)) < 1e-3, "the piece can be pulled a second time (" + again.error + ")");
    }
    Document c;
    c.transact("cyl", [&] { c.addCylinder(0, 0, 0, 10, 30); });
    auto walls = [&] {
      std::vector<std::pair<double, ElementKey>> out;
      for (const auto& k : c.body().keys()) {
        if (k.kind != Kind::Face) continue;
        const Resolved rr = c.body().resolve(k);
        if (rr.conf != Confidence::Exact || rr.shapes.empty() || BRepAdaptor_Surface(TopoDS::Face(rr.one())).GetType() != GeomAbs_Cylinder) continue;
        GProp_GProps g;
        BRepGProp::SurfaceProperties(rr.one(), g);
        out.push_back({g.CentreOfMass().Z(), k});
      }
      return out;
    };
    const ElementKey wall = walls().front().second;
    c.transact("split", [&] { c.addSplitFaces({wall}, ElementKey(), gp_Pnt(0, 0, 15), gp_Dir(0, 0, 1)); });
    ElementKey upper;
    for (const auto& [z, k] : walls()) if (z > 15) upper = k;
    const auto r = c.transact("press pull", [&] { c.addOffsetFace(upper, 2); });
    const double want = M_PI * 100 * 15 + M_PI * 144 * 15;
    check(upper.feature && r.ok && std::fabs(vol(c) - want) < 1e-2,
          "the upper half of a split cylinder wall pressed out by 2 moves alone (" + std::to_string(vol(c)) + ", want " + std::to_string(want) + " " + r.error + ")");
  }
  {
    // Surface Extend grows a face past its edges and keeps its outline.
    auto areaOf = [](const Document& d) { GProp_GProps g; BRepGProp::SurfaceProperties(d.body().shape(), g); return g.Mass(); };
    auto faceOf = [](const Document& d, FeatureId made) {
      for (const auto& k : d.body().keys()) if (k.kind == Kind::Face && k.feature == made) return k;
      return ElementKey();
    };
    auto count = [](const Document& d, TopAbs_ShapeEnum t) { TopTools_IndexedMapOfShape m; TopExp::MapShapes(d.body().shape(), t, m); return m.Extent(); };
    {
      Document d;
      FeatureId sk = 0, patch = 0;
      std::uint64_t c = 0;
      d.transact("sk", [&] { sk = d.addSketch(); c = d.sketchOf(sk)->addCircle(0, 0, 5); });
      Document::SurfaceSpec sp;
      sp.type = 4; sp.sketch = sk; sp.curves = {c};
      d.transact("patch", [&] { patch = d.addSurface(sp); });
      const auto r = d.transact("extend", [&] { d.addSurfaceEdit(6, {}, {faceOf(d, patch)}, 2); });
      int straight = 0;
      for (TopExp_Explorer e(d.body().shape(), TopAbs_EDGE); e.More(); e.Next())
        if (BRepAdaptor_Curve(TopoDS::Edge(e.Current())).GetType() == GeomAbs_Line) ++straight;
      check(r.ok && std::fabs(areaOf(d) - M_PI * 49) < 1e-3 && straight == 0,
            "a round patch of radius 5 extended by 2 is a disc of radius 7 (area " + std::to_string(areaOf(d)) + " " + r.error + ")");
    }
    {
      Document d;
      FeatureId sk = 0, patch = 0;
      std::vector<std::uint64_t> ids;
      d.transact("sk", [&] {
        sk = d.addSketch();
        auto* s = d.sketchOf(sk);
        const auto a = s->addLine(0, 0, 20, 0), b = s->addLine(20, 0, 0, 20), c = s->addLine(0, 20, 0, 0);
        s->constrain(ConstraintType::Coincident, {a, b}, {1, 0});
        s->constrain(ConstraintType::Coincident, {b, c}, {1, 0});
        s->constrain(ConstraintType::Coincident, {c, a}, {1, 0});
        ids = {a, b, c};
      });
      Document::SurfaceSpec sp;
      sp.type = 4; sp.sketch = sk; sp.curves = ids;
      d.transact("patch", [&] { patch = d.addSurface(sp); });
      const auto r = d.transact("extend", [&] { d.addSurfaceEdit(6, {}, {faceOf(d, patch)}, 2); });
      const double inr = 400 / (40 + 20 * std::sqrt(2.0)), want = 200 * std::pow(1 + 2 / inr, 2);
      check(r.ok && std::fabs(areaOf(d) - want) < 1e-3 && count(d, TopAbs_VERTEX) == 3,
            "a triangular patch extended by 2 is a larger triangle (area " + std::to_string(areaOf(d)) + ", want " + std::to_string(want) + ")");
    }
    {
      Document d;
      FeatureId sk = 0, sheet = 0;
      std::uint64_t arc = 0;
      d.transact("sk", [&] { sk = d.addSketch(); arc = d.sketchOf(sk)->addArc(0, 0, 10, 0, M_PI / 2); });
      Document::SurfaceSpec sp;
      sp.type = 0; sp.sketch = sk; sp.curves = {arc}; sp.distance = 20;
      d.transact("sheet", [&] { sheet = d.addSurface(sp); });
      const auto r = d.transact("extend", [&] { d.addSurfaceEdit(6, {}, {faceOf(d, sheet)}, 2); });
      double a0 = 1e9, a1 = -1e9, z0 = 1e9, z1 = -1e9;
      for (TopExp_Explorer e(d.body().shape(), TopAbs_VERTEX); e.More(); e.Next()) {
        const gp_Pnt q = BRep_Tool::Pnt(TopoDS::Vertex(e.Current()));
        const double a = std::atan2(q.Y(), q.X());
        a0 = std::min(a0, a); a1 = std::max(a1, a); z0 = std::min(z0, q.Z()); z1 = std::max(z1, q.Z());
      }
      check(r.ok && std::fabs(-a0 * 10 - 2) < 1e-6 && std::fabs((a1 - M_PI / 2) * 10 - 2) < 1e-6 && std::fabs(z0 + 2) < 1e-6 && std::fabs(z1 - 22) < 1e-6,
            "a quarter-cylinder sheet extended by 2 grows 2 past all four edges (" + std::to_string(-a0 * 10) + " and " +
                std::to_string((a1 - M_PI / 2) * 10) + " along the arc " + r.error + ")");
    }
    // On a solid: Delete Face opens it into a valid surface body; Extend is refused.
    Document s;
    s.transact("box", [&] { s.addBox(40, 30, 20); });
    const auto del = s.transact("delete", [&] { s.addSurfaceEdit(7, {}, {faceAt(s, gp_Pnt(20, 15, 20))}, 0); });
    const auto bodies = s.bodies();
    check(del.ok && bodies.size() == 1 && !bodies[0].solid && faces(s) == 5 && BRepCheck_Analyzer(s.body().shape()).IsValid(),
          "Surface Delete Face on a solid leaves a valid surface body of five faces (" + del.error + ")");
    Document e;
    e.transact("box", [&] { e.addBox(40, 30, 20); });
    const auto ext = e.transact("extend", [&] { e.addSurfaceEdit(6, {}, {faceAt(e, gp_Pnt(20, 15, 20))}, 5); });
    check(!ext.ok && !ext.error.empty() && std::fabs(vol(e) - 24000) < 1e-6 && BRepCheck_Analyzer(e.body().shape()).IsValid(),
          "Surface Extend on a face of a solid is refused with the reason (" + ext.error + ")");
  }
  {
    // What a feature makes keeps its names when the feature is edited, so
    // what was built on it follows instead of being lost.
    auto circleAt = [](const Document& d, const gp_Pnt& centre, double radius) {
      for (const auto& k : d.body().keys()) {
        if (k.kind != Kind::Edge) continue;
        const Resolved r = d.body().resolve(k);
        if (r.conf != Confidence::Exact || r.shapes.empty()) continue;
        BRepAdaptor_Curve c(TopoDS::Edge(r.one()));
        if (c.GetType() == GeomAbs_Circle && c.Circle().Location().Distance(centre) < 1e-4 && std::fabs(c.Circle().Radius() - radius) < 1e-4) return k;
      }
      return ElementKey();
    };
    {
      // A hole at a sketch point, its rim chamfered; then the hole made wider,
      // and another point added to the sketch.
      Document d;
      FeatureId sk = 0, hole = 0;
      std::uint64_t pt = 0;
      d.transact("box", [&] { d.addBox(40, 30, 20); });
      d.transact("sk", [&] { sk = d.addSketch(); d.setSketchPlaneOnFace(sk, faceAt(d, gp_Pnt(20, 15, 20))); pt = d.sketchOf(sk)->addPoint(20, 15); });
      d.transact("hole", [&] { hole = d.addPointHoles(sk, {pt}, 0, 6, 0, 0, 0, 0, 0, false); });
      const auto c = d.transact("chamfer", [&] { d.addChamferEx({circleAt(d, gp_Pnt(20, 15, 20), 3)}, 0, 1, 1, 0, false, false); });
      const double before = vol(d);
      const auto r = d.transact("wider", [&] { d.feature(hole)->setP("dia", 8); });
      check(c.ok && r.ok && vol(d) < before - 100, "a sketch-point hole with a chamfered rim is made wider, chamfer and all (" + r.error + ")");
    }
    {
      // A pattern of a hole, the rim of one copy chamfered; then the spacing changed.
      Document d;
      FeatureId hole = 0, pat = 0;
      d.transact("box", [&] { d.addBox(100, 30, 10); });
      d.transact("hole", [&] { hole = d.addHole(faceAt(d, gp_Pnt(50, 15, 10)), Document::HoleType::Simple, 6, 0, 0, 0, 0, 0.1, 0.5); });
      Document::PatternSpec sp;
      sp.type = 0; sp.mode = 1; sp.sources = {hole}; sp.dir1 = gp_Dir(1, 0, 0); sp.count = 3; sp.step = 20;
      d.transact("pattern", [&] { pat = d.addPattern(sp); });
      const auto c = d.transact("chamfer", [&] { d.addChamferEx({circleAt(d, gp_Pnt(30, 15, 10), 3)}, 0, 1, 1, 0, false, false); });
      const double before = vol(d);
      const auto r = d.transact("spacing", [&] { d.feature(pat)->setP("step", 25); });
      // The chamfered copy is now at x = 35: its rim there is 1 wider at the top.
      auto rimAt = [&](double x) {            // is the chamfer's wide rim (radius 4) round the hole at x?
        for (TopExp_Explorer e(d.body().shape(), TopAbs_EDGE); e.More(); e.Next()) {
          BRepAdaptor_Curve cu(TopoDS::Edge(e.Current()));
          if (cu.GetType() == GeomAbs_Circle && cu.Circle().Location().Distance(gp_Pnt(x, 15, 10)) < 1e-6 && std::fabs(cu.Circle().Radius() - 4) < 1e-6) return true;
        }
        return false;
      };
      check(c.ok && r.ok && std::fabs(vol(d) - before) < 1e-6 && rimAt(35) && !rimAt(10) && !rimAt(60),
            "a pattern's spacing is changed and the chamfer on a copy's rim goes with the copy (" + r.error + ")");
      const auto more = d.transact("count", [&] { d.feature(pat)->setP("count", 4); });
      check(more.ok && rimAt(35) && !rimAt(10) && !rimAt(60) && !rimAt(85), "and stays on that copy when a fourth is added (" + more.error + ")");
    }
    {
      // An emboss with a pin padded from a sketch on the boss's top; then the emboss made higher.
      Document d;
      FeatureId sk = 0, em = 0, sk2 = 0;
      d.transact("box", [&] { d.addBox(40, 30, 20); });
      d.transact("sk", [&] { sk = d.addSketch(); d.setSketchPlaneOnFace(sk, faceAt(d, gp_Pnt(20, 15, 20))); square(*d.sketchOf(sk), 10, 10, 10, 10); });
      d.transact("emboss", [&] { em = d.addEmboss(sk, {0}, faceAt(d, gp_Pnt(20, 15, 20)), 2, false); });
      const ElementKey bossTop = faceAt(d, gp_Pnt(15, 15, 22));
      d.transact("sk2", [&] { sk2 = d.addSketch(); d.setSketchPlaneOnFace(sk2, bossTop); });
      const gp_Pln pl = d.sketchPlane(sk2);
      const auto p = d.transact("pin", [&] {
        const gp_Vec to(pl.Location(), gp_Pnt(15, 15, 22));
        d.sketchOf(sk2)->addCircle(to.Dot(gp_Vec(pl.Position().XDirection())), to.Dot(gp_Vec(pl.Position().YDirection())), 2);
        d.addPad(sk2, 3, 1);
      });
      const bool made = p.ok && std::fabs(vol(d) - (24000 + 200 + M_PI * 4 * 3)) < 1e-3;
      const auto r = d.transact("higher", [&] { d.feature(em)->setP("depth", 5); });
      const double want = 24000 + 500 + M_PI * 4 * 3;
      check(made && r.ok && r.lostRefs == 0 && std::fabs(vol(d) - want) < 1e-3,
            "an emboss is made higher and the pin sketched on its top rises with it (" + std::to_string(vol(d)) + ", want " +
                std::to_string(want) + " " + r.error + ")");
    }
    {
      // A rib with its top edge rounded; then the rib made thicker.
      Document d;
      FeatureId sk = 0, rib = 0;
      std::uint64_t line = 0;
      d.transact("floor", [&] { d.addBoxAt(0, 0, 0, 40, 20, 4, 0); });
      d.transact("wall1", [&] { d.addBoxAt(0, 0, 0, 4, 20, 20, 1); });
      d.transact("wall2", [&] { d.addBoxAt(36, 0, 0, 4, 20, 20, 1); });
      d.transact("sk", [&] {
        sk = d.addSketch();
        d.setSketchPlane(sk, gp_Pnt(0, 10, 0), gp_Dir(0, -1, 0), gp_Dir(1, 0, 0));
        line = d.sketchOf(sk)->addLine(4, 15, 36, 15);
      });
      d.transact("rib", [&] { rib = d.addRib(sk, {line}, 2, 0, false); });
      const auto f = d.transact("round", [&] { d.addFilletEx({edgeAt(d, gp_Pnt(20, 9, 15))}, 0, 0.5, 0.5, false); });
      const double before = vol(d);
      const auto r = d.transact("thicker", [&] { d.feature(rib)->setP("t", 3); });
      check(f.ok && r.ok && vol(d) > before + 100, "a rib with a rounded top edge is made thicker, round and all (" + f.error + r.error + ")");
    }
    auto faceKeysOf = [](const Document& d, FeatureId made) {
      std::vector<ElementKey> out;
      for (const auto& k : d.body().keys()) if (k.kind == Kind::Face && k.feature == made) out.push_back(k);
      return out;
    };
    auto allStill = [](const Document& d, const std::vector<ElementKey>& keys) {
      int lost = 0;
      for (const auto& k : keys) if (d.body().resolve(k).conf != Confidence::Exact) ++lost;
      return lost;
    };
    {
      // A surface extruded from a line, another offset from its face; then the extrude made taller.
      Document d;
      FeatureId sk = 0, ext = 0;
      std::uint64_t ln = 0;
      d.transact("sk", [&] { sk = d.addSketch(); ln = d.sketchOf(sk)->addLine(0, 0, 20, 0); });
      Document::SurfaceSpec sp;
      sp.type = 0; sp.sketch = sk; sp.curves = {ln}; sp.distance = 10;
      d.transact("sheet", [&] { ext = d.addSurface(sp); });
      Document::SurfaceSpec off;
      off.type = 5; off.refs = faceKeysOf(d, ext); off.distance = 5;
      const auto o = d.transact("offset", [&] { d.addSurface(off); });
      const auto r = d.transact("taller", [&] { d.feature(ext)->setP("d", 12); });
      GProp_GProps g;
      BRepGProp::SurfaceProperties(d.body().shape(), g);
      check(o.ok && r.ok && std::fabs(g.Mass() - 480) < 1e-6,
            "a surface extrude is made taller and the surface offset from it follows (area " + std::to_string(g.Mass()) + " " + r.error + ")");
    }
    {
      // A loft between two squares, a top edge rounded; then the top section moved up.
      Document d;
      FeatureId a = 0, b = 0;
      d.transact("a", [&] { a = d.addSketch(); square(*d.sketchOf(a), -10, -10, 20, 20); });
      d.transact("b", [&] { b = d.addSketch(); d.setSketchPlane(b, gp_Pnt(0, 0, 30), gp_Dir(0, 0, 1), gp_Dir(1, 0, 0)); square(*d.sketchOf(b), -5, -5, 10, 10); });
      for (int ruled = 0; ruled < 2; ++ruled) {
        Document c = d;
        FeatureId loft = 0;
        c.transact("loft", [&] {
          loft = c.addLoft({});
          c.feature(loft)->props["sections"] = "p" + std::to_string(a) + ":0,p" + std::to_string(b) + ":0";
          c.feature(loft)->setP("ruled", ruled);
        });
        const auto before = faceKeysOf(c, loft);
        const auto f = c.transact("round", [&] { c.addFilletEx({edgeAt(c, gp_Pnt(0, -5, 30))}, 0, 1, 1, false); });
        const auto r = c.transact("taller", [&] { c.setSketchPlane(b, gp_Pnt(0, 0, 40), gp_Dir(0, 0, 1), gp_Dir(1, 0, 0)); });
        check(before.size() == 6 && f.ok && r.ok,
              std::string(ruled ? "a ruled" : "a smooth") + " loft's top section is moved up and the round on its top edge follows (" + f.error + r.error + ")");
      }
    }
    {
      // A coil and a pipe keep the names of their faces when they are resized.
      Document d;
      FeatureId coil = 0;
      d.transact("coil", [&] { coil = d.addCoil(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1), 20, 8, 3, 2, 0); });
      const auto before = faceKeysOf(d, coil);
      const auto r = d.transact("pitch", [&] { d.feature(coil)->setP("pitch", 10); d.feature(coil)->setP("r", 25); });
      check(!before.empty() && r.ok && allStill(d, before) == 0,
            "a coil's faces keep their names when its pitch and radius change (" + std::to_string(allStill(d, before)) + " of " +
                std::to_string(before.size()) + " lost)");
      const auto more = d.transact("turns", [&] { d.feature(coil)->setP("turns", 4); });
      check(more.ok && allStill(d, before) == 0, "and when it gains a turn (" + std::to_string(allStill(d, before)) + " lost)");

      Document p;
      FeatureId path = 0, pipe = 0;
      p.transact("path", [&] { path = p.addSketch(); p.sketchOf(path)->addLine(0, 0, 50, 0); });
      p.transact("pipe", [&] { pipe = p.addPipe(path, 5, 3, 0); });
      const auto pb = faceKeysOf(p, pipe);
      const auto pr = p.transact("wider", [&] { p.feature(pipe)->setP("outer", 6); });
      check(pb.size() == 4 && pr.ok && allStill(p, pb) == 0,
            "a pipe's faces keep their names when it is made wider (" + std::to_string(allStill(p, pb)) + " of " + std::to_string(pb.size()) + " lost)");
    }
  }
  std::printf("\n-- what the second review of the document found\n");
  {
    // A size below zero builds the primitive the other way; nothing that
    // builds nothing is reported as built.
    Document d;
    d.transact("base", [&] { d.addBox(40, 30, 20); });
    const auto cyl = d.transact("cyl", [&] { d.addCylinderOp(gp_Pnt(100, 0, 0), gp_Dir(0, 0, 1), 3, -5, 0); });
    check(cyl.ok && solids(d) == 2 && BRepCheck_Analyzer(d.body().shape()).IsValid() && std::fabs(vol(d) - (24000 + M_PI * 45)) < 1e-6 &&
              std::fabs(d.body().volume() - (24000 + M_PI * 45)) < 1e-6,
          "a cylinder of height -5 is a sound cylinder 5 the other way (" + std::to_string(vol(d)) + " " + cyl.error + ")");
    const auto box = d.transact("box", [&] { d.addBoxAt(200, 0, 0, -5, 6, 7, 0); });
    Bnd_Box bb;
    BRepBndLib::Add(d.body().shape(), bb);
    double x0, y0, z0, x1, y1, z1;
    bb.Get(x0, y0, z0, x1, y1, z1);
    check(box.ok && solids(d) == 3 && std::fabs(vol(d) - (24000 + M_PI * 45 + 210)) < 1e-6 && std::fabs(x1 - 200) < 1e-6,
          "a box of width -5 runs 5 the other way from its corner (" + std::to_string(vol(d)) + " " + box.error + ")");
    Document e;
    const auto first = e.transact("box", [&] { e.addBox(-5, 6, 7); });
    check(first.ok && !e.body().isNull() && std::fabs(vol(e) - 210) < 1e-6, "also as the first feature of a design (" + first.error + ")");
  }
  {
    // Nothing is built from a value that is not a number.
    const double NaN = std::numeric_limits<double>::quiet_NaN(), Inf = std::numeric_limits<double>::infinity();
    for (const char* typed : {"nan", "inf", "-inf", "infinity", "NaN"}) {
      Document d;
      d.transact("box", [&] { d.addBox(40, 30, 20); });
      std::string err;
      d.transact("parameter", [&] { err = d.setUserParameter("width", typed); });
      const bool held = !d.userParameters().empty() && !std::isfinite(d.userParameters()[0].value);
      check(!err.empty() && !held, std::string("'") + typed + "' is refused as a parameter's value (" + err + ")");
    }
    struct Case { const char* name; std::function<void(Document&)> fn; };
    const std::vector<Case> cases = {
        {"Move by NaN", [&](Document& d) { d.addMove(NaN, 0, 0, false); }},
        {"Move by infinity", [&](Document& d) { d.addMove(Inf, 0, 0, false); }},
        {"a new box at x = NaN", [&](Document& d) { d.addBoxAt(NaN, 0, 0, 5, 5, 5, 0); }},
        {"a joined box at x = NaN", [&](Document& d) { d.addBoxAt(NaN, 0, 0, 5, 5, 5, 1); }},
        {"a sphere centred at NaN", [&](Document& d) { d.addSphere(gp_Pnt(NaN, 0, 0), 5, 0); }},
        {"a cylinder based at NaN", [&](Document& d) { d.addCylinderOp(gp_Pnt(NaN, 0, 0), gp_Dir(0, 0, 1), 3, 5, 0); }},
        {"a hole NaN deep", [&](Document& d) { d.addHole(faceAt(d, gp_Pnt(20, 15, 20)), Document::HoleType::Simple, 4, NaN, 0, 0, 0); }},
        {"an offset plane NaN away", [&](Document& d) { d.addOffsetPlane(faceAt(d, gp_Pnt(20, 15, 20)), NaN); }},
        {"a construction point at NaN", [&](Document& d) { d.addConstructionPoint(gp_Pnt(NaN, 0, 0)); }},
    };
    const std::string path = (std::filesystem::temp_directory_path() / "facecad-nonfinite.fcad").string();
    for (const auto& c : cases) {
      Document d;
      d.transact("box", [&] { d.addBox(40, 30, 20); });
      const std::size_t n = d.features().size();
      const auto r = d.transact("x", [&] { c.fn(d); });
      check(!r.ok && !r.error.empty() && d.features().size() == n && std::fabs(vol(d) - 24000) < 1e-6 && saveDocument(d, path).ok,
            std::string(c.name) + " is refused at once and the design is as it was (" + r.error + ")");
    }
  }
  {
    // A count, a ratio and an angle written as a parameter or as arithmetic
    // are the same in an inch or a centimetre design as in a millimetre one.
    for (const char* unit : {"mm", "in", "cm"}) {
      const double u = Document::unitScale(unit);
      Document d;
      FeatureId box = 0, pat = 0, sc = 0, sk = 0, rev = 0;
      d.transact("units", [&] { d.setProp("units", unit); });
      d.transact("parameters", [&] { d.setUserParameter("len", "2"); d.setUserParameter("n", "4"); d.setUserParameter("k", "3"); d.setUserParameter("ang", "90"); });
      d.transact("box", [&] { box = d.addBox(u, u, u); });
      auto rep = d.transact("pattern", [&] { pat = d.addLinearPattern(gp_Dir(1, 0, 0), 2 * u, 2); d.feature(pat)->params[1].expression = "n"; });
      const double byName = d.feature(pat) ? d.feature(pat)->p("count") : -1;
      const int copies = rep.ok ? solids(d) : 0;
      if (rep.ok) d.undo();
      rep = d.transact("pattern", [&] { pat = d.addLinearPattern(gp_Dir(1, 0, 0), 2 * u, 2); d.feature(pat)->params[1].expression = "2 + 1"; });
      const double bySum = d.feature(pat) ? d.feature(pat)->p("count") : -1;
      if (rep.ok) d.undo();
      rep = d.transact("pattern", [&] { pat = d.addLinearPattern(gp_Dir(1, 0, 0), 2 * u, 2); d.setParamExpression(pat, "count", "3"); });
      const double typed = d.feature(pat) ? d.feature(pat)->p("count") : -1;
      if (rep.ok) d.undo();
      check(std::fabs(byName - 4) < 1e-9 && copies == 4 && std::fabs(bySum - 3) < 1e-9 && std::fabs(typed - 3) < 1e-9,
            std::string("in a ") + unit + " design a pattern count of n = 4, of 2 + 1 and of 3 is 4, 3 and 3 (" + std::to_string(byName) + ", " +
                std::to_string(bySum) + ", " + std::to_string(typed) + ")");
      rep = d.transact("scale", [&] { sc = d.addScale(1, 1, 1); for (auto& q : d.feature(sc)->params) q.expression = "2"; });
      const double sx = d.feature(sc) ? d.feature(sc)->p("sx") : -1;
      const double scaled = vol(d);
      if (rep.ok) d.undo();
      std::string err = d.setParamExpression(box, "dz", "len * k");
      rep = d.transact("rebuild", [] {});
      const double dz = d.feature(box)->p("dz");
      d.transact("reset", [&] { d.setParamExpression(box, "dz", ""); d.feature(box)->setP("dz", u); });
      check(std::fabs(sx - 2) < 1e-9 && std::fabs(scaled - 8 * u * u * u) < 1e-6 * u * u * u && err.empty() && rep.ok && std::fabs(dz - 6 * u) < 1e-6,
            std::string("a scale factor of 2 is 2, and len * k with 2 and 3 is 6 ") + unit + " (" + std::to_string(sx) + ", " +
                std::to_string(dz / u) + ")");
      d.transact("sketch", [&] { sk = d.addSketch(); square(*d.sketchOf(sk), 5 * u, 0, u, u); });
      rep = d.transact("revolve", [&] {
        rev = d.addRevolve(sk, gp_Pnt(0, 0, 0), gp_Dir(0, 1, 0), M_PI, 0);
        auto& q = d.feature(rev)->params[0];
        q.isAngle = true;
        q.expression = "ang";
      });
      const double deg = d.feature(rev) ? d.feature(rev)->p("angle") * 180 / M_PI : -1;
      check(rep.ok && std::fabs(deg - 90) < 1e-6, std::string("and a revolve angle of ang = 90 is 90 degrees (") + std::to_string(deg) + " " + rep.error + ")");
    }
  }
  {
    // A sketch can be renamed whatever refers to its dimensions, and a second
    // sketch given the same name does not change what those references mean.
    auto dimSketch = [](Document& d, double x, double w) {
      FeatureId sk = 0;
      d.transact("sketch", [&] {
        sk = d.addSketch();
        auto* s = d.sketchOf(sk);
        square(*s, x, 0, w, 10);
        const auto& e = s->entities();
        s->constrain(ConstraintType::CoordinateX, {e[0].id}, {0}, x);
        s->constrain(ConstraintType::CoordinateY, {e[0].id}, {0}, 0);
        s->constrain(ConstraintType::Horizontal, {e[0].id});
        s->constrain(ConstraintType::Horizontal, {e[2].id});
        s->constrain(ConstraintType::Vertical, {e[1].id});
        s->constrain(ConstraintType::Vertical, {e[3].id});
        s->constrain(ConstraintType::Distance, {e[0].id, e[0].id}, {0, 1}, w);
        s->constrain(ConstraintType::Distance, {e[1].id, e[1].id}, {0, 1}, 10);
      });
      return sk;
    };
    {
      Document d;
      FeatureId pad = 0;
      const FeatureId sk = dimSketch(d, 0, 20);
      d.transact("pad", [&] { pad = d.addPad(sk, 5, 0); });
      const std::string err = d.setParamExpression(pad, "h", d.feature(sk)->name + "_d1 / 2");
      d.transact("rebuild", [] {});
      const auto direct = d.transact("rename", [&] { d.feature(sk)->name = "Base"; });
      check(err.empty() && direct.ok && std::fabs(d.feature(pad)->p("h") - 10) < 1e-9,
            "a sketch is renamed and the height written with its dimension still holds (" + direct.error + ")");
      const std::string err2 = d.setParamExpression(pad, "h", "Base_d1 / 4");
      const auto again = d.transact("rename", [&] { d.renameFeature(sk, "Plate 2 (final)"); });
      check(err2.empty() && again.ok && std::fabs(d.feature(pad)->p("h") - 5) < 1e-9 &&
                d.feature(pad)->params[0].expression.find("Plate_2__final_") != std::string::npos,
            "renamed again, an expression written with the name it had follows to the new one (" + d.feature(pad)->params[0].expression + " " + again.error + ")");
    }
    {
      Document d;
      FeatureId pad = 0;
      const FeatureId a = dimSketch(d, 0, 20), b = dimSketch(d, 100, 30);
      d.transact("pad", [&] { pad = d.addPad(a, 5, 0); });
      d.transact("name", [&] { d.renameFeature(a, "Plate"); });
      const std::string err = d.setParamExpression(pad, "h", "Plate_d1 / 2");
      d.transact("rebuild", [] {});
      const double h0 = d.feature(pad)->p("h");
      const auto r = d.transact("same name", [&] { d.renameFeature(b, "Plate"); });
      check(err.empty() && std::fabs(h0 - 10) < 1e-9 && r.ok && std::fabs(d.feature(pad)->p("h") - 10) < 1e-9,
            "a second sketch named the same does not take over the first one's dimensions (h " + std::to_string(d.feature(pad)->p("h")) + ")");
      const std::string viaNumber = d.setParamExpression(pad, "h", "Sketch" + std::to_string(b) + "_d1 / 2");
      d.transact("rebuild", [] {});
      check(viaNumber.empty() && std::fabs(d.feature(pad)->p("h") - 15) < 1e-9, "and its own are still reached by its number (" + viaNumber + ")");
    }
  }
  {
    // A body keeps the name it is shown under whatever happens to the others.
    Document d;
    FeatureId a = 0, b = 0, c = 0;
    d.transact("a", [&] { a = d.addBoxAt(0, 0, 0, 10, 10, 10, 0); });
    d.transact("b", [&] { b = d.addBoxAt(50, 0, 0, 10, 10, 10, 0); });
    d.transact("c", [&] { c = d.addBoxAt(100, 0, 0, 10, 10, 10, 0); });
    auto nameOf = [&](FeatureId id) { for (const auto& bi : d.bodies()) if (bi.id == id) return bi.name; return std::string(); };
    const bool started = nameOf(a) == "Body1" && nameOf(b) == "Body2" && nameOf(c) == "Body3";
    d.transact("round", [&] { d.addFilletEx({edgeAt(d, gp_Pnt(55, 0, 10))}, 0, 1, 1, false); });
    const bool afterFillet = nameOf(a) == "Body1" && nameOf(b) == "Body2" && nameOf(c) == "Body3";
    d.transact("move", [&] { const FeatureId mv = d.addMove(0, 30, 0, false); d.feature(mv)->props["bodies"] = std::to_string(b); });
    const bool afterMove = nameOf(a) == "Body1" && nameOf(b) == "Body2" && nameOf(c) == "Body3";
    check(started && afterFillet && afterMove, "three bodies are Body1, Body2 and Body3 and stay so when one is rounded and moved (" +
                                                   nameOf(a) + " " + nameOf(b) + " " + nameOf(c) + ")");
    const std::string path = (std::filesystem::temp_directory_path() / "facecad-bodynames.fcad").string();
    Document back;
    const bool reloaded = saveDocument(d, path).ok && loadDocument(path, back).ok;
    std::string names;
    for (const auto& bi : back.bodies()) names += bi.name + " ";
    check(reloaded && names.find("Body1") != std::string::npos && names.find("Body2") != std::string::npos && names.find("Body3") != std::string::npos,
          "the names are kept in the file (" + names + ")");
    d.transact("fourth", [&] { d.addBoxAt(150, 0, 0, 10, 10, 10, 0); });
    std::string all;
    for (const auto& bi : d.bodies()) all += bi.name + " ";
    check(all.find("Body4") != std::string::npos, "and the next body made is Body4 (" + all + ")");
  }
  {
    // A tapered coil is as tall as its turns times its pitch.
    for (double deg : {10.0, 30.0}) {
      Document d;
      const auto r = d.transact("coil", [&] {
        const FeatureId c = d.addCoil(gp_Pnt(), gp_Dir(0, 0, 1), 20, 10, 3, 1, 0);
        d.feature(c)->setP("section", 1);
        d.feature(c)->setP("taper", deg * M_PI / 180);
      });
      Bnd_Box bb;
      if (r.ok) BRepBndLib::AddOptimal(d.body().shape(), bb, Standard_False, Standard_False);
      double x0 = 0, y0 = 0, z0 = 0, x1 = 0, y1 = 0, z1 = 0;
      if (!bb.IsVoid()) bb.Get(x0, y0, z0, x1, y1, z1);
      check(r.ok && std::fabs((z1 - z0 - 2) - 30) < 0.05,
            "a coil of 3 turns at pitch 10 with a " + std::to_string(int(deg)) + " degree taper is 30 high (" + std::to_string(z1 - z0 - 2) + " " + r.error + ")");
    }
    // A Form torus is the size it was asked for.
    {
      const TopoDS_Shape s = formShape(formTorus(gp_Pnt(), 20, 5), 3);
      Bnd_Box bb;
      if (!s.IsNull()) BRepBndLib::AddOptimal(s, bb, Standard_False, Standard_False);
      double x0 = 0, y0 = 0, z0 = 0, x1 = 0, y1 = 0, z1 = 0;
      if (!bb.IsVoid()) bb.Get(x0, y0, z0, x1, y1, z1);
      GProp_GProps g;
      if (!s.IsNull()) BRepGProp::VolumeProperties(s, g);
      const double exact = 2 * M_PI * M_PI * 20 * 25;
      check(!s.IsNull() && std::fabs(x1 - 25) < 0.5 && std::fabs(z1 - 5) < 0.25 && std::fabs(g.Mass() - exact) < 0.06 * exact,
            "a Form torus of 20 and 5 reaches 25 out and 5 up (" + std::to_string(x1) + ", " + std::to_string(z1) + ", volume " +
                std::to_string(g.Mass()) + " of " + std::to_string(exact) + ")");
    }
    // A Form cylinder is as wide as it was asked to be.
    {
      const TopoDS_Shape s = formShape(formCylinder(gp_Pnt(), 10, 30), 3);
      Bnd_Box bb;
      if (!s.IsNull()) BRepBndLib::AddOptimal(s, bb, Standard_False, Standard_False);
      double x0 = 0, y0 = 0, z0 = 0, x1 = 0, y1 = 0, z1 = 0;
      if (!bb.IsVoid()) bb.Get(x0, y0, z0, x1, y1, z1);
      check(!s.IsNull() && std::fabs(x1 - 10) < 0.3 && std::fabs(y1 - 10) < 0.3,
            "a Form cylinder of radius 10 is 10 across at its widest (" + std::to_string(x1) + ", " + std::to_string(y1) + ")");
    }
    // A Form bridge faces outward: extruding its top goes up.
    {
      Cage c = formBox(gp_Pnt(0, 0, 0), 10, 10, 10, 1);
      const Cage b = formBox(gp_Pnt(30, 0, 0), 10, 10, 10, 1);
      const int off = int(c.v.size());
      for (const auto& p : b.v) c.v.push_back(p);
      for (auto f : b.f) { for (int& i : f) i += off; c.f.push_back(f); }
      auto centre = [&](const Cage& g, int fi) {
        gp_XYZ s(0, 0, 0);
        for (int i : g.f[std::size_t(fi)]) s += g.v[std::size_t(i)].XYZ();
        return gp_Pnt(s / double(g.f[std::size_t(fi)].size()));
      };
      int fa = -1, fb = -1, top = -1;
      for (int i = 0; i < int(c.f.size()); ++i) {
        if (centre(c, i).Distance(gp_Pnt(5, 0, 0)) < 1e-6) fa = i;
        if (centre(c, i).Distance(gp_Pnt(25, 0, 0)) < 1e-6) fb = i;
      }
      const bool bridged = fa >= 0 && fb >= 0 && bridgeFaces(c, fa, fb);
      for (int i = 0; i < int(c.f.size()); ++i) if (centre(c, i).Distance(gp_Pnt(15, 0, 5)) < 1e-6) top = i;
      Cage e = c;
      if (top >= 0) extrudeFaces(e, {top}, 5);
      double zmax = -1e9;
      for (const auto& p : e.v) zmax = std::max(zmax, p.Z());
      const TopoDS_Shape s = formShape(e, 3);
      check(bridged && top >= 0 && std::fabs(zmax - 10) < 1e-6 && !s.IsNull() && BRepCheck_Analyzer(s).IsValid(),
            "extruding the top of a Form bridge by 5 goes up, and the form is a sound solid (cage top at " + std::to_string(zmax) + ")");
    }
    // A patch needs a closed boundary; two loops give two patches.
    {
      Document d;
      FeatureId sk = 0;
      std::uint64_t circle = 0;
      std::vector<std::uint64_t> sq;
      d.transact("sk", [&] {
        sk = d.addSketch();
        auto& s = *d.sketchOf(sk);
        const auto a = s.addLine(0, 0, 10, 0), b = s.addLine(10, 0, 10, 10), c = s.addLine(10, 10, 0, 10), e = s.addLine(0, 10, 0, 0);
        s.constrain(ConstraintType::Coincident, {a, b}, {1, 0}); s.constrain(ConstraintType::Coincident, {b, c}, {1, 0});
        s.constrain(ConstraintType::Coincident, {c, e}, {1, 0}); s.constrain(ConstraintType::Coincident, {e, a}, {1, 0});
        sq = {a, b, c, e};
        circle = s.addCircle(30, 0, 5);
      });
      Document::SurfaceSpec open;
      open.type = 4; open.sketch = sk; open.curves = {sq[0], sq[1], sq[2]};
      const auto ro = d.transact("patch", [&] { d.addSurface(open); });
      check(!ro.ok && !ro.error.empty(), "a patch of three sides of a square is refused: the boundary does not close (" + ro.error + ")");
      Document::SurfaceSpec two;
      two.type = 4; two.sketch = sk; two.curves = {sq[0], sq[1], sq[2], sq[3], circle};
      const auto rt = d.transact("patch", [&] { d.addSurface(two); });
      GProp_GProps g;
      if (rt.ok) BRepGProp::SurfaceProperties(d.body().shape(), g);
      check(rt.ok && std::fabs(g.Mass() - (100 + M_PI * 25)) < 1e-3, "a patch of a square and a separate circle patches both (area " + std::to_string(rt.ok ? g.Mass() : 0.0) + " " + rt.error + ")");
    }
    // A straight line swept along a path is a ribbon.
    {
      struct Case { const char* what; bool arcPath; double want; };
      for (const Case& c : {Case{"a straight path", false, 300.0}, Case{"a quarter arc", true, 10 * 20 * M_PI / 2}}) {
        Document d;
        FeatureId prof = 0, path = 0;
        std::vector<std::uint64_t> pc, qc;
        d.transact("profile", [&] { prof = d.addSketch(); pc = {c.arcPath ? d.sketchOf(prof)->addLine(0, -5, 0, 5) : d.sketchOf(prof)->addLine(-5, 0, 5, 0)}; });
        d.transact("path", [&] {
          path = d.addSketch();
          d.setSketchPlane(path, gp_Pnt(), gp_Dir(0, -1, 0), gp_Dir(1, 0, 0));
          qc = {c.arcPath ? d.sketchOf(path)->addArc(20, 0, 20, M_PI / 2, M_PI) : d.sketchOf(path)->addLine(0, 0, 0, 30)};
        });
        Document::SurfaceSpec sp;
        sp.type = 2; sp.sketch = prof; sp.curves = pc; sp.pathSketch = path; sp.pathCurves = qc;
        const auto r = d.transact("sweep", [&] { d.addSurface(sp); });
        GProp_GProps g;
        if (r.ok) BRepGProp::SurfaceProperties(d.body().shape(), g);
        check(r.ok && std::fabs(g.Mass() - c.want) < 1e-2 * c.want,
              std::string("a line swept along ") + c.what + " is a ribbon (area " + std::to_string(r.ok ? g.Mass() : 0.0) + ", want " + std::to_string(c.want) + " " + r.error + ")");
      }
    }
  }
  {
    // The same file inserted twice is two bodies, each its own import's.
    Document src;
    src.transact("box", [&] { src.addBox(10, 10, 10); });
    const std::string brep = shapeToText(src.body().shape());
    Document d;
    FeatureId i1 = 0, i2 = 0;
    d.transact("first", [&] { i1 = d.addImport(brep, "part.step"); });
    d.transact("second", [&] { i2 = d.addImport(brep, "part.step"); });
    const auto bs = d.bodies();
    const bool own = bs.size() == 2 && ((bs[0].id == i1 && bs[1].id == i2) || (bs[0].id == i2 && bs[1].id == i1));
    const auto mv = d.transact("move", [&] { const FeatureId m = d.addMove(50, 0, 0, false); d.feature(m)->props["bodies"] = std::to_string(i2); });
    check(own && mv.ok && solidAt(d, gp_Pnt(55, 5, 5)) && solidAt(d, gp_Pnt(5, 5, 5)),
          "a file inserted twice is two bodies with their own ids, and the second can be moved (" + mv.error + ")");

    // A mesh export holds the surface bodies as well as the solids.
    Document e;
    FeatureId sk = 0;
    std::uint64_t ln = 0;
    e.transact("box", [&] { e.addBox(10, 10, 10); });
    const std::string dir = std::filesystem::temp_directory_path().string() + "/";
    auto vertices = [&](const std::string& path) {
      std::ifstream in(path);
      std::string line;
      int n = 0;
      while (std::getline(in, line)) if (line.rfind("v ", 0) == 0) ++n;
      return n;
    };
    const bool wroteSolid = exportOBJ(dir + "facecad-solid.obj", e.body());
    const int solidOnly = vertices(dir + "facecad-solid.obj");
    e.transact("sk", [&] { sk = e.addSketch(); e.setSketchPlane(sk, gp_Pnt(100, 0, 0), gp_Dir(0, 0, 1), gp_Dir(1, 0, 0)); ln = e.sketchOf(sk)->addLine(0, 0, 20, 0); });
    Document::SurfaceSpec sp;
    sp.type = 0; sp.sketch = sk; sp.curves = {ln}; sp.distance = 10;
    e.transact("sheet", [&] { e.addSurface(sp); });
    const bool wroteBoth = exportOBJ(dir + "facecad-both.obj", e.body());
    check(wroteSolid && wroteBoth && solidOnly > 0 && vertices(dir + "facecad-both.obj") > solidOnly,
          "an OBJ export of a solid and a surface holds both (" + std::to_string(solidOnly) + " then " +
              std::to_string(vertices(dir + "facecad-both.obj")) + " vertices)");

    // Delete Face on a face nothing can close over is refused, not a silent no-op.
    Document f;
    f.transact("box", [&] { f.addBox(40, 30, 20); });
    const auto del = f.transact("delete", [&] { f.addDeleteFaces({faceAt(f, gp_Pnt(20, 15, 20))}); });
    check(!del.ok && f.features().size() == 1, "Delete Face on a box's top, which nothing can close over, is refused (" + del.error + ")");
    f.transact("round", [&] { f.addFilletEx({edgeAt(f, gp_Pnt(0, 0, 10))}, 0, 3, 3, false); });
    ElementKey round;
    for (const auto& k : f.body().keys()) {
      if (k.kind != Kind::Face) continue;
      const Resolved rr = f.body().resolve(k);
      if (!rr.shapes.empty() && BRepAdaptor_Surface(TopoDS::Face(rr.one())).GetType() == GeomAbs_Cylinder) round = k;
    }
    const auto heal = f.transact("delete", [&] { f.addDeleteFaces({round}); });
    check(heal.ok && std::fabs(vol(f) - 24000) < 1e-6, "and on a round it takes the round away (" + heal.error + ")");

    // A draft of one piece of a split face says why it cannot be done, rather
    // than tilting the piece that was not asked for along with it.
    Document sd;
    sd.transact("box", [&] { sd.addBox(40, 30, 20); });
    sd.transact("split", [&] { sd.addSplitFaces({faceAt(sd, gp_Pnt(40, 15, 10))}, ElementKey(), gp_Pnt(0, 15, 0), gp_Dir(0, 1, 0)); });
    const ElementKey near = faceAt(sd, gp_Pnt(40, 7.5, 10)), far = faceAt(sd, gp_Pnt(40, 22.5, 10));
    const auto one = sd.transact("draft", [&] { sd.addDraft({near}, 5 * M_PI / 180, gp_Dir(0, 0, 1)); });
    // The near half of the side tilts about the base: a wedge 15 wide, 20
    // high and 20 tan(5 degrees) across at the top comes off (or goes on).
    const double wedge = 0.5 * 15 * 20 * (20 * std::tan(5 * M_PI / 180));
    const bool farStayed = BRepClass3d_SolidClassifier(sd.body().shape(), gp_Pnt(40, 22.5, 10), 1e-6).State() == TopAbs_ON;
    int unnamed = 0;
    for (TopExp_Explorer e(sd.body().shape(), TopAbs_FACE); e.More(); e.Next()) { ElementKey k; if (!sd.body().keyOf(e.Current(), k)) ++unnamed; }
    check(near.feature && far.feature && one.ok && std::fabs(std::fabs(vol(sd) - 24000) - wedge) < 1e-3 && farStayed && solids(sd) == 1,
          "a draft of one piece of a split side tilts that piece alone (" + std::to_string(vol(sd) - 24000) + ", wedge " + std::to_string(wedge) + " " + one.error + ")");
    check(unnamed == 0 && sd.body().resolve(near).conf != Confidence::Lost && sd.body().resolve(far).conf != Confidence::Lost,
          "and both pieces, and the step between them, have names (" + std::to_string(unnamed) + " without)");
    sd.undo();
    const auto both = sd.transact("draft", [&] { sd.addDraft({near, far}, 5 * M_PI / 180, gp_Dir(0, 0, 1)); });
    check(both.ok && std::fabs(std::fabs(vol(sd) - 24000) - 2 * wedge) < 1e-3, "and of both pieces tilts the whole side (" + both.error + ")");

    // After Boundary Fill a tool body is still the body it was.
    {
      Document d;
      FeatureId box = 0, bsk = 0, sheet = 0;
      std::uint64_t bl = 0;
      d.transact("box", [&] { box = d.addBoxAt(0, 0, 0, 20, 20, 20, 0); });
      d.setBodyName(box, "Housing");
      d.transact("sk", [&] { bsk = d.addSketch(); bl = d.sketchOf(bsk)->addLine(5, -10, 5, 30); });
      Document::SurfaceSpec ext;
      ext.type = 0; ext.sketch = bsk; ext.curves = {bl}; ext.distance = 60; ext.symmetric = true;
      d.transact("sheet", [&] { sheet = d.addSurface(ext); });
      Document::SurfaceSpec fill;
      fill.type = 7; fill.bodies = {box, sheet}; fill.op = 0;
      const auto r = d.transact("fill", [&] { d.addSurface(fill); });
      double housing = -1, byId = -1;
      auto volumeOf = [](const TopoDS_Shape& s) { GProp_GProps g; BRepGProp::VolumeProperties(s, g); return g.Mass(); };
      for (const auto& b : d.bodies()) {
        if (b.name == "Housing") housing = volumeOf(b.shape);
        if (b.id == box) byId = volumeOf(b.shape);
      }
      check(r.ok && std::fabs(housing - 8000) < 1e-6 && std::fabs(byId - 8000) < 1e-6,
            "after Boundary Fill the body named Housing is still the 8000 mm3 box (" + std::to_string(housing) + " " + r.error + ")");
      const auto rm = d.transact("remove", [&] { d.addRemoveBodies({box}); });
      double left = 0;
      for (const auto& b : d.bodies()) if (b.solid) left += volumeOf(b.shape);
      check(rm.ok && std::fabs(left - 8000) < 1e-6, "and removing it leaves the two cells (" + std::to_string(left) + ")");
    }

    // Boundary Fill joined, cut or intersected with the model.
    {
      double got[4] = {0, 0, 0, 0};
      std::string errs;
      for (int op = 1; op <= 3; ++op) {
        Document d;
        FeatureId b = 0;
        d.transact("a", [&] { d.addBoxAt(0, 0, 0, 40, 30, 20, 0); });
        d.transact("b", [&] { b = d.addBoxAt(60, 0, 0, 20, 30, 20, 0); });
        Document::SurfaceSpec fill;
        fill.type = 7; fill.bodies = {b}; fill.op = op;
        const auto r = d.transact("fill", [&] { d.addSurface(fill); });
        got[op] = r.ok ? vol(d) : -1;
        if (!r.ok) errs += " [" + std::to_string(op) + ": " + r.error + "]";
      }
      // The volume a body encloses is the body: joined it changes nothing,
      // cut it takes the body away, intersected it leaves only the body.
      check(std::fabs(got[1] - 36000) < 1e-6 && std::fabs(got[2] - 24000) < 1e-6 && std::fabs(got[3] - 12000) < 1e-6,
            "Boundary Fill of a body joins, cuts and intersects (" + std::to_string(got[1]) + ", " + std::to_string(got[2]) + ", " +
                std::to_string(got[3]) + errs + ")");
    }

    // A hole through all of one body leaves the body behind it alone; a Join
    // of bodies that do not touch is refused.
    {
      Document d;
      FeatureId a = 0, b = 0;
      d.transact("a", [&] { a = d.addBoxAt(0, 0, 20, 20, 20, 10, 0); });
      d.transact("b", [&] { b = d.addBoxAt(0, 0, 0, 20, 20, 10, 0); });       // under it, 10 below
      const auto r = d.transact("hole", [&] { d.addHole(faceAt(d, gp_Pnt(10, 10, 30)), Document::HoleType::Simple, 6, 0, 0, 0, 0, 0.5, 0.5); });
      check(r.ok && std::fabs(vol(d) - (8000 - M_PI * 9 * 10)) < 1e-6 && solidAt(d, gp_Pnt(10, 10, 5)),
            "a through-all hole in one body does not go on through the body beneath (" + std::to_string(8000 - vol(d)) + " removed " + r.error + ")");
      const auto j = d.transact("join", [&] { d.addCombine(a, {b}, 0, false); });
      bool same = false;
      for (const auto& bi : d.bodies()) if (bi.id == b) same = true;
      check(!j.ok && j.error.find("touch") != std::string::npos && d.bodies().size() == 2 && same,
            "joining two bodies that do not touch is refused, and they stay the bodies they were (" + j.error + ")");
    }

    // A coil whose turns would pass through each other is refused.
    Document c;
    const auto tight = c.transact("coil", [&] { c.addCoil(gp_Pnt(), gp_Dir(0, 0, 1), 20, 3, 4, 2, 0); });
    check(!tight.ok && !tight.error.empty(), "a coil with a 4 mm section at a 3 mm pitch is refused (" + tight.error + ")");
  }
  {
    // Drawings come in where and as big as they are in the file.
    const std::string dir = std::filesystem::temp_directory_path().string() + "/";
    auto dxf = [&](const std::string& name, const std::string& text) {
      const std::string path = dir + name;
      std::ofstream(path) << text;
      return path;
    };
    {
      // An arc that was mirrored: stored along -Z, centre (-10, 0), 0..90 degrees.
      sketch::Sketch s;
      const auto rep = importDXF(s, dxf("facecad-ocs.dxf",
          "0\nSECTION\n2\nENTITIES\n0\nARC\n8\n0\n10\n-10.0\n20\n0.0\n30\n0.0\n40\n5.0\n50\n0.0\n51\n90.0\n210\n0.0\n220\n0.0\n230\n-1.0\n0\nENDSEC\n0\nEOF\n"));
      double cx = 0, cy = 0, r = 0, sx = 0, sy = 0, ex = 0, ey = 0;
      if (rep.ok && !s.entities().empty()) {
        const auto a = s.entities()[0].id;
        s.circleOf(a, cx, cy, r); s.pointAt(a, 0, sx, sy); s.pointAt(a, 1, ex, ey);
      }
      check(rep.ok && std::hypot(cx - 10, cy) < 1e-6 && std::hypot(sx - 10, sy - 5) < 1e-6 && std::hypot(ex - 5, ey) < 1e-6,
            "a mirrored arc in a DXF lands where the drawing has it (centre " + std::to_string(cx) + ", " + std::to_string(cy) + ")");
    }
    {
      // Microns, behind a byte-order mark and with blank lines at the end.
      sketch::Sketch s;
      const auto rep = importDXF(s, dxf("facecad-um.dxf",
          "\xEF\xBB\xBF" "0\nSECTION\n2\nHEADER\n9\n$INSUNITS\n70\n13\n0\nENDSEC\n"
          "0\nSECTION\n2\nENTITIES\n0\nCIRCLE\n8\n0\n10\n0.0\n20\n0.0\n30\n0.0\n40\n2500.0\n0\nENDSEC\n0\nEOF\n\n\n\n\n"));
      double x = 0, y = 0, r = 0;
      if (rep.ok && !s.entities().empty()) s.circleOf(s.entities()[0].id, x, y, r);
      check(rep.ok && std::fabs(r - 2.5) < 1e-9, "a drawing in microns, with a byte-order mark and blank lines after it, comes in at size (" +
                                                     std::to_string(r) + " " + rep.error + ")");
    }
    {
      // A closed outline that repeats its first corner: four sides, not five.
      sketch::Sketch s;
      const auto rep = importDXF(s, dxf("facecad-closed.dxf",
          "0\nSECTION\n2\nENTITIES\n0\nLWPOLYLINE\n8\n0\n90\n5\n70\n1\n10\n0\n20\n0\n10\n10\n20\n0\n10\n10\n20\n10\n10\n0\n20\n10\n10\n0\n20\n0\n0\nENDSEC\n0\nEOF\n"));
      check(rep.ok && s.entities().size() == 4, "a closed polyline that repeats its first corner has no side of no length (" +
                                                    std::to_string(s.entities().size()) + " sides)");
    }
    {
      // A quarter circle held as a weighted spline; and a spline given only by the points it passes through.
      sketch::Sketch s;
      const auto rep = importDXF(s, dxf("facecad-nurbs.dxf",
          "0\nSECTION\n2\nENTITIES\n0\nSPLINE\n8\n0\n70\n4\n71\n2\n72\n6\n73\n3\n40\n0\n40\n0\n40\n0\n40\n1\n40\n1\n40\n1\n"
          "41\n1.0\n41\n0.7071067811865476\n41\n1.0\n10\n10\n20\n0\n10\n10\n20\n10\n10\n0\n20\n10\n0\nENDSEC\n0\nEOF\n"));
      double worst = 0;
      for (const auto& e : s.entities()) {
        double x1, y1, x2, y2;
        if (!s.lineOf(e.id, x1, y1, x2, y2)) continue;
        worst = std::max({worst, std::fabs(std::hypot(x1, y1) - 10), std::fabs(std::hypot(x2, y2) - 10)});
      }
      check(rep.ok && s.entities().size() > 8 && worst < 1e-9, "a weighted spline that is a quarter circle comes in on the circle (off by " + std::to_string(worst) + ")");
      sketch::Sketch f;
      const auto fr = importDXF(f, dxf("facecad-fit.dxf",
          "0\nSECTION\n2\nENTITIES\n0\nSPLINE\n8\n0\n70\n8\n71\n3\n74\n4\n11\n0\n21\n0\n11\n10\n21\n5\n11\n20\n21\n0\n11\n30\n21\n5\n0\nENDSEC\n0\nEOF\n"));
      check(fr.ok && f.entities().size() == 1 && f.entities()[0].type == sketch::GeomType::BSpline,
            "a spline given by the points it passes through comes in as one curve, not chords (" + std::to_string(f.entities().size()) + ")");
    }
  }
  {
    // A copy of a design is a design of its own, drawings included.
    Document a;
    FeatureId sk = 0;
    a.transact("sketch", [&] { sk = a.addSketch(); square(*a.sketchOf(sk), 0, 0, 10, 10); });
    a.transact("pad", [&] { a.addPad(sk, 5, 0); });
    Document b = a;
    b.transact("draw", [&] { b.sketchOf(sk)->addCircle(50, 50, 3); });
    check(a.sketchOf(sk) != b.sketchOf(sk) && a.sketchOf(sk)->entities().size() == 4 && b.sketchOf(sk)->entities().size() == 5,
          "drawing in a copy of a design leaves the original's sketch alone");
    b.undo(); b.undo(); b.undo();
    a.recompute();
    check(a.sketchOf(sk)->entities().size() == 4 && std::fabs(vol(a) - 500) < 1e-6, "and so does undoing in the copy");

    // An edit that is refused, or only previewed, leaves no trace: not in the
    // features, and not in the values sketches solve with.
    Document d;
    FeatureId s2 = 0;
    sketch::ConstraintId wd = 0;
    d.transact("w", [&] { d.setUserParameter("w", "40"); });
    d.transact("sketch", [&] {
      s2 = d.addSketch();
      auto* s = d.sketchOf(s2);
      const auto e0 = s->addLine(0, 0, 40, 0);
      s->constrain(ConstraintType::CoordinateX, {e0}, {0}, 0);
      s->constrain(ConstraintType::CoordinateY, {e0}, {0}, 0);
      s->constrain(ConstraintType::Horizontal, {e0});
      wd = s->constrain(ConstraintType::Distance, {e0, e0}, {0, 1}, 40);
      s->setExpression(wd, "w");
    });
    auto widthNow = [&] { d.sketchOf(s2)->solve(); double x1, y1, x2, y2; d.sketchOf(s2)->lineOf(d.sketchOf(s2)->entities()[0].id, x1, y1, x2, y2); return x2 - x1; };
    const auto refused = d.transact("bad", [&] { d.setUserParameter("w", "60"); d.addCut(999); });
    const double afterRefusal = widthNow();
    d.beginPreview([&] { d.setUserParameter("w", "45"); });
    d.endPreview();
    const double afterPreview = widthNow();
    check(!refused.ok && std::fabs(afterRefusal - 40) < 1e-9 && std::fabs(afterPreview - 40) < 1e-9 && std::fabs(d.variables().at("w") - 40) < 1e-9,
          "a refused edit and a cancelled preview leave the sketch solving with the values it had (" + std::to_string(afterRefusal) + ", " +
              std::to_string(afterPreview) + ")");
    const std::size_t n0 = d.features().size();
    const auto threw = d.transact("throws", [&] { d.addBox(1, 1, 1); throw std::runtime_error("stopped half way"); });
    check(!threw.ok && threw.error == "stopped half way" && d.features().size() == n0, "an edit that throws changes nothing, and says why");
    const auto outer = d.transact("outer", [&] {
      d.transact("inner", [&] { d.addBox(1, 1, 1); });
      d.addCut(999);
    });
    check(!outer.ok && d.features().size() == n0 && !d.canRedo(), "a step inside a refused edit is refused with it");
    std::string bound;
    const auto fresh = d.transact("new parameter", [&] {
      const FeatureId bx = d.addBox(10, 10, 10);
      d.setUserParameter("tall", "25");
      bound = d.setParamExpression(bx, "dz", "tall");
    });
    check(fresh.ok && bound.empty(), "a parameter made and used in the same edit is known (" + bound + fresh.error + ")");
    d.setMarker(d.features().size());
    const auto past = d.transact("box", [&] { d.addBoxAt(500, 0, 0, 5, 5, 5, 0); });
    check(past.ok && d.marker() == 0 && solidAt(d, gp_Pnt(502, 2, 2)), "a feature added with the marker after the last feature is built");

    // Deleting around the marker.
    Document m;
    FeatureId first = 0, last = 0;
    m.transact("boxes", [&] {
      first = m.addBoxAt(0, 0, 0, 5, 5, 5, 0);
      m.addBoxAt(100, 0, 0, 5, 5, 5, 0);
      last = m.addBoxAt(200, 0, 0, 5, 5, 5, 0);
    });
    m.transact("roll", [&] { m.setMarker(1); });
    m.transact("delete", [&] { m.removeFeature(first, true); });
    check(m.marker() == 1 && solidAt(m, gp_Pnt(102, 2, 2)) && !solidAt(m, gp_Pnt(202, 2, 2)),
          "deleting the only feature ahead of the marker does not roll the whole timeline forward");
    m.transact("delete", [&] { m.removeFeature(last, true); });
    const auto after = m.transact("box", [&] { m.addBoxAt(300, 0, 0, 5, 5, 5, 0); });
    check(after.ok && m.marker() == 0 && solidAt(m, gp_Pnt(302, 2, 2)), "and a marker left after the last feature is the end");

    // A long row of copies: joined one at a time, two hundred never finished.
    Document lp;
    lp.transact("box", [&] { lp.addBox(4, 4, 4); });
    const auto many = lp.transact("pattern", [&] { lp.addLinearPattern(gp_Dir(1, 0, 0), 6.0, 200); });
    check(many.ok && solids(lp) == 200 && std::fabs(vol(lp) - 200 * 64.0) < 1e-3, "a row of two hundred copies builds (" + many.error + ")");
    Document lt;
    lt.transact("box", [&] { lt.addBox(4, 4, 4); });
    const auto touching = lt.transact("pattern", [&] { lt.addLinearPattern(gp_Dir(1, 0, 0), 4.0, 50); });
    check(touching.ok && solids(lt) == 1 && lt.body().faceCount() == 6 && std::fabs(vol(lt) - 50 * 64.0) < 1e-3,
          "and fifty that touch are one bar of six faces (" + std::to_string(lt.body().faceCount()) + " " + touching.error + ")");
  }
  {
    // Smaller things the same review turned up.
    Document n;
    check(!n.canUndo(), "a new design has nothing to undo");
    n.transact("box", [&] { n.addBox(40, 30, 20); });
    check(n.canUndo(), "and something once a box is in it");
    std::string unit, fn, fine;
    n.transact("names", [&] { unit = n.setUserParameter("m", "3"); fn = n.setUserParameter("min", "3"); fine = n.setUserParameter("module", "3"); });
    check(!unit.empty() && !fn.empty() && fine.empty(), "a parameter cannot be called m or min, which expressions read as a unit and a function (" + unit + ")");
    sketch::Sketch sk;
    const auto ln = sk.addLine(0, 0, 10, 0);
    const auto dim = sk.constrain(ConstraintType::Distance, {ln, ln}, {0, 1}, 10);
    check(!sk.setConstraintName(dim, "in") && !sk.setConstraintName(dim, "rad") && sk.setConstraintName(dim, "inside"),
          "nor a dimension in or rad");
    // The faces of a box are the ones their names say.
    auto centreOf = [&](BoxFace which) {
      for (const auto& k : n.body().keys())
        if (k.kind == Kind::Face && k.prov == Provenance::Primitive && k.seed == std::uint64_t(which)) {
          GProp_GProps g;
          BRepGProp::SurfaceProperties(n.body().resolve(k).one(), g);
          return g.CentreOfMass();
        }
      return gp_Pnt(1e9, 1e9, 1e9);
    };
    check(centreOf(BoxFace::XMin).Distance(gp_Pnt(0, 15, 10)) < 1e-6 && centreOf(BoxFace::XMax).Distance(gp_Pnt(40, 15, 10)) < 1e-6 &&
              centreOf(BoxFace::YMin).Distance(gp_Pnt(20, 0, 10)) < 1e-6 && centreOf(BoxFace::YMax).Distance(gp_Pnt(20, 30, 10)) < 1e-6 &&
              centreOf(BoxFace::ZMin).Distance(gp_Pnt(20, 15, 0)) < 1e-6 && centreOf(BoxFace::ZMax).Distance(gp_Pnt(20, 15, 20)) < 1e-6,
          "a box's XMin, XMax, YMin, YMax, ZMin and ZMax faces are where the names say");

    // A hole wider than the part, or one drilled away from it, is refused.
    Document h;
    h.transact("box", [&] { h.addBox(10, 10, 10); });
    const auto wide = h.transact("hole", [&] { h.addHole(faceAt(h, gp_Pnt(5, 5, 10)), Document::HoleType::Simple, 50, 0, 0, 0, 0, 0.5, 0.5); });
    check(!wide.ok && std::fabs(vol(h) - 1000) < 1e-6, "a hole wider than the whole part is refused (" + wide.error + ")");
    FeatureId hs = 0;
    std::uint64_t hp = 0;
    h.transact("sk", [&] {
      hs = h.addSketch();
      h.setSketchPlane(hs, gp_Pnt(0, 0, 10), gp_Dir(0, 0, 1), gp_Dir(1, 0, 0));
      hp = h.sketchOf(hs)->addPoint(5, 5);
    });
    const auto into = h.transact("hole", [&] { h.addPointHoles(hs, {hp}, 0, 4, 3, 0, 0, 0, 0, false); });
    const double drilled = 1000 - vol(h);
    if (into.ok) h.undo();
    const auto away = h.transact("hole", [&] { h.addPointHoles(hs, {hp}, 0, 4, 3, 0, 0, 0, 0, true); });
    check((into.ok && std::fabs(drilled - M_PI * 4 * 3) < 1e-6) != away.ok && std::fabs(vol(h) - 1000) < 1e-6 || (into.ok && !away.ok),
          "a hole at a sketch point drills into the part one way and is refused the other (" + into.error + away.error + ")");

    // A cut that would leave nothing of the body is refused, whichever way
    // it is asked for.
    Document cw;
    FeatureId small = 0, big = 0;
    cw.transact("boxes", [&] { small = cw.addBoxAt(0, 0, 0, 10, 10, 10, 0); big = cw.addBoxAt(-5, -5, -5, 20, 20, 20, 0); });
    const std::size_t cwn = cw.features().size();
    const auto whole = cw.transact("combine", [&] { cw.addCombine(small, {big}, 1, false); });
    check(!whole.ok && cw.features().size() == cwn && solids(cw) == 2, "a Combine cut that would take the whole body is refused (" + whole.error + ")");
    Document cs;
    FeatureId only = 0;
    cs.transact("box", [&] { only = cs.addBox(10, 10, 10); });
    const auto self = cs.transact("cut", [&] { cs.addCut(only); });
    check(!self.ok && std::fabs(vol(cs) - 1000) < 1e-6, "and so is a cut of a body by itself (" + self.error + ")");

    // A split that parts nothing is refused; so is a surface offset of an edge.
    Document s;
    s.transact("box", [&] { s.addBox(40, 30, 20); });
    const auto miss = s.transact("split", [&] { s.addSplitBody(gp_Pnt(0, 0, 100), gp_Dir(0, 0, 1), true); });
    check(!miss.ok && s.features().size() == 1, "a split by a plane that misses the body is refused (" + miss.error + ")");
    const auto hit = s.transact("split", [&] { s.addSplitBody(gp_Pnt(0, 0, 10), gp_Dir(0, 0, 1), true); });
    check(hit.ok && solids(s) == 2, "and one through it splits it");
    Document o;
    o.transact("box", [&] { o.addBox(40, 30, 20); });
    Document::SurfaceSpec off;
    off.type = 5; off.refs = {edgeAt(o, gp_Pnt(20, 0, 20))}; off.distance = 5;
    const auto edge = o.transact("offset", [&] { o.addSurface(off); });
    check(!edge.ok && o.bodies().size() == 1, "a surface offset of an edge is refused (" + edge.error + ")");

    // A symmetric pattern is the number asked for, evenly spaced, the original among them.
    Document p;
    FeatureId hole = 0;
    p.transact("box", [&] { p.addBox(120, 30, 10); });
    p.transact("hole", [&] { hole = p.addHole(faceAt(p, gp_Pnt(60, 15, 10)), Document::HoleType::Simple, 6, 0, 0, 0, 0, 5.0 / 12, 0.5); });
    Document::PatternSpec sp;
    sp.type = 0; sp.mode = 1; sp.sources = {hole}; sp.dir1 = gp_Dir(1, 0, 0); sp.count = 4; sp.step = 20; sp.symmetric = true;
    const auto pr = p.transact("pattern", [&] { p.addPattern(sp); });
    std::vector<double> xs;
    for (TopExp_Explorer e(p.body().shape(), TopAbs_EDGE); e.More(); e.Next()) {
      BRepAdaptor_Curve cu(TopoDS::Edge(e.Current()));
      if (cu.GetType() != GeomAbs_Circle || std::fabs(cu.Circle().Location().Z() - 10) > 1e-6) continue;
      const double x = cu.Circle().Location().X();
      if (std::none_of(xs.begin(), xs.end(), [&](double q) { return std::fabs(q - x) < 1e-6; })) xs.push_back(x);
    }
    std::sort(xs.begin(), xs.end());
    check(pr.ok && xs.size() == 4 && std::fabs(xs[0] - 30) < 1e-6 && std::fabs(xs[1] - 50) < 1e-6 && std::fabs(xs[2] - 70) < 1e-6 && std::fabs(xs[3] - 90) < 1e-6,
          "a symmetric pattern of 4 is four holes 20 apart with the original among them (" + std::to_string(xs.size()) + " holes " + pr.error + ")");
  }
  {
    // Form bodies close up: one sound solid from a closed cage at every
    // smoothness, on the plain cages and after ordinary cage edits.
    auto openEdges = [](const TopoDS_Shape& s) {
      TopTools_IndexedDataMapOfShapeListOfShape m;
      TopExp::MapShapesAndAncestors(s, TopAbs_EDGE, TopAbs_FACE, m);
      int n = 0;
      for (int i = 1; i <= m.Extent(); ++i) {
        const TopoDS_Edge e = TopoDS::Edge(m.FindKey(i));
        if (BRep_Tool::Degenerated(e) || m(i).Extent() >= 2) continue;
        if (BRep_Tool::IsClosed(e, TopoDS::Face(m(i).First()))) continue;
        ++n;
      }
      return n;
    };
    auto countOf = [](const TopoDS_Shape& s, TopAbs_ShapeEnum t) { TopTools_IndexedMapOfShape m; TopExp::MapShapes(s, t, m); return m.Extent(); };
    auto volumeOf = [](const TopoDS_Shape& s) { GProp_GProps g; BRepGProp::VolumeProperties(s, g); return g.Mass(); };
    Cage looped = formBox(gp_Pnt(), 20, 20, 20, 1);
    insertEdgeLoop(looped, looped.f[0][0], looped.f[0][1], 0.25);
    Cage pointed = formBox(gp_Pnt(), 20, 20, 20, 1);
    insertPoint(pointed, pointed.f[0][0], pointed.f[0][1], 0.5);
    Cage divided = formBox(gp_Pnt(), 20, 20, 20, 1);
    subdivideFaces(divided, {0});
    Cage bevelled = formBox(gp_Pnt(), 20, 20, 20, 1);
    bevelEdges(bevelled, {{bevelled.f[0][0], bevelled.f[0][1]}}, 0.2);
    struct Case { const char* what; Cage cage; int level; };
    const Case cases[] = {
        {"a cube at Coarse", formBox(gp_Pnt(), 20, 20, 20, 1), 2},
        {"a cube divided twice a side, at Coarse", formBox(gp_Pnt(), 20, 20, 20, 2), 2},
        {"a cylinder at Coarse", formCylinder(gp_Pnt(), 10, 30), 2},
        {"a quadball at Coarse", formQuadball(gp_Pnt(), 10), 2},
        {"a sphere at Coarse", formSphere(gp_Pnt(), 10), 2},
        {"a 100 x 60 x 5 plate", formBox(gp_Pnt(), 100, 60, 5, 1), 3},
        {"a 100 x 60 x 5 plate at Fine", formBox(gp_Pnt(), 100, 60, 5, 1), 4},
        {"a 200 x 10 x 10 bar", formBox(gp_Pnt(), 200, 10, 10, 1), 3},
        {"a cube with an edge loop", looped, 3},
        {"a cube with an inserted point", pointed, 3},
        {"a cube with one face subdivided", divided, 3},
        {"a cube with a bevelled edge", bevelled, 3},
    };
    for (const Case& c : cases) {
      Document d;
      const auto r = d.transact("form", [&] { d.addForm(cageToText(c.cage), c.level); });
      const TopoDS_Shape s = r.ok ? d.body().shape() : TopoDS_Shape();
      const bool sound = r.ok && countOf(s, TopAbs_SOLID) == 1 && openEdges(s) == 0 && BRepCheck_Analyzer(s).IsValid() && volumeOf(s) > 0;
      check(c.cage.closed() && sound, std::string("the form of ") + c.what + " is one watertight solid (" +
                                          (r.ok ? std::to_string(openEdges(s)) + " open edges" : r.error) + ")");
    }
    // A cage in two pieces is two bodies.
    Cage two = formBox(gp_Pnt(30, 0, 0), 10, 10, 10, 1);
    const double one = volumeOf(formShape(two, 3));
    const bool mirrored = mirrorCage(two, gp_Pln(gp_Pnt(0, 0, 0), gp_Dir(1, 0, 0)));
    const TopoDS_Shape both = formShape(two, 3);
    check(mirrored && !both.IsNull() && countOf(both, TopAbs_SOLID) == 2 && std::fabs(volumeOf(both) - 2 * one) < 1e-6,
          "a form cage in two pieces smooths into two solids (" + std::to_string(both.IsNull() ? 0 : countOf(both, TopAbs_SOLID)) + ")");
    // Every face of a form is named after the cage face it lies on, smooth or boxed.
    for (int display = 0; display < 2; ++display) {
      const Cage cube = formBox(gp_Pnt(), 20, 20, 20, 1);
      Document d;
      FeatureId form = 0;
      d.transact("form", [&] { form = d.addForm(cageToText(cube), 3); if (display) d.feature(form)->setP("display", 1); });
      int wrong = 0, total = 0;
      for (const auto& k : d.body().keys()) {
        if (k.kind != Kind::Face || k.feature != form) continue;
        const Resolved rr = d.body().resolve(k);
        if (rr.shapes.empty()) continue;
        GProp_GProps g;
        BRepGProp::SurfaceProperties(rr.one(), g);
        const gp_XYZ ctr = g.CentreOfMass().XYZ();
        int actual = -1;
        double best = -1e300;
        for (int j = 0; j < int(cube.f.size()); ++j) {
          gp_XYZ q(0, 0, 0);
          for (int v : cube.f[std::size_t(j)]) q += cube.v[std::size_t(v)].XYZ();
          if (q.Dot(ctr) > best) { best = q.Dot(ctr); actual = j; }
        }
        ++total;
        if (int(k.seed / 64) != actual) ++wrong;
      }
      check(total == 24 && wrong == 0, std::string("each face of a ") + (display ? "boxed" : "smooth") +
                                           " form cube is named after the cage face it lies on (" + std::to_string(wrong) + " of " +
                                           std::to_string(total) + " wrong)");
    }
  }

  // --- mesh bodies: beside exact ones, through every step --------------------
  std::printf("\n-- mesh bodies: each step done, undone and saved, or refused in a few words\n");
  {
    namespace fm = fc::mesh;
    using Props = std::map<std::string, std::string>;
    using Values = std::vector<std::pair<std::string, double>>;
    const auto dir = std::filesystem::temp_directory_path() / "facecad-test-document";
    std::filesystem::create_directories(dir);
    auto text = [](FeatureId id) { return std::to_string(id); };
    // What a design holds, in a line: its mesh bodies, then the exact ones.
    auto meshesOf = [](const Document& x) {
      std::string s;
      for (const auto& [id, part] : x.body().meshes()) {
        const fm::Measure m = fm::measure(*part.mesh);
        char b[160];
        std::snprintf(b, sizeof b, "[%llu: %d faces, %d groups, %.4f, %s] ", static_cast<unsigned long long>(id), m.triangles,
                      m.groups, m.volume, m.closed ? "closed" : "open");
        s += b;
      }
      return s;
    };
    auto state = [&](const Document& x) {
      char b[96];
      std::snprintf(b, sizeof b, "%d solids %.4f", x.body().isNull() ? 0 : solids(x), vol(x));
      return meshesOf(x) + b;
    };
    auto measured = [](const Document& x, FeatureId id) {
      const auto at = x.body().meshes().find(id);
      return at == x.body().meshes().end() ? fm::Measure() : fm::measure(*at->second.mesh);
    };
    auto words = [](const std::string& s) {
      int n = 0;
      bool in = false;
      for (char c : s) { const bool w = c != ' '; if (w && !in) ++n; in = w; }
      return n;
    };
    // One step: done, undone, done again, and the same design after a save.
    int saves = 0;
    auto step = [&](Document& x, const std::string& what, const std::function<void()>& edit) {
      const std::string before = state(x);
      const std::size_t n = x.features().size();
      const auto rep = x.transact(what, edit);
      if (!rep.ok) { check(false, what + ": " + rep.error); return false; }
      const std::string after = state(x);
      x.undo();
      const bool back = state(x) == before && x.features().size() == n;
      x.redo();
      const bool again = state(x) == after;
      const std::string path = (dir / ("mesh-" + std::to_string(++saves) + ".fcad")).string();
      Document opened;
      const auto sv = saveDocument(x, path);
      const auto ld = sv.ok ? loadDocument(path, opened) : IoResult();
      const bool same = ld.ok && state(opened) == after;
      check(back && again && same, what + ": " + after + (back ? "" : " -- UNDO: " + before) + (again ? "" : " -- REDO differs") +
                                       (same ? "" : " -- OPENED: " + sv.error + ld.error + (ld.ok ? state(opened) : std::string())));
      return true;
    };
    // A step that cannot be: said in a few words, and the design as it was.
    auto refused = [&](Document& x, const std::string& what, const std::function<void()>& edit, int most = 5) {
      const std::string before = state(x);
      const std::size_t n = x.features().size();
      const auto rep = x.transact(what, edit);
      const bool said = !rep.ok && !rep.error.empty() && words(rep.error) <= most;
      check(said && state(x) == before && x.features().size() == n,
            what + " is refused: \"" + rep.error + "\"" + (rep.ok ? " -- IT WAS DONE: " + state(x) : std::string()));
      if (rep.ok) x.undo();
    };
    // A 40 x 30 x 20 box as a mesh body, no edge longer than 5, the box not kept.
    auto meshBox = [&](Document& x, double atX = 0) {
      FeatureId box = 0, mesh = 0;
      x.transact("box", [&] { box = x.addBoxAt(atX, 0, 0, 40, 30, 20); });
      x.transact("mesh", [&] { mesh = x.addMesh("tessellate", {{"bodies", text(box)}}, {{"deviation", 0.1}, {"angle", 0.5}, {"longest", 5}, {"keep", 0}}); });
      return mesh;
    };
    auto on = [&](FeatureId mesh) { return Props{{"target", text(mesh)}}; };
    const std::vector<std::string> ops = {"repair", "reduce", "remesh", "smooth", "cut", "shell", "combine", "separate",
                                          "reverse", "scale", "move", "groups", "erase", "solid"};

    // ---- an exact body and a mesh in one design
    Document d;
    FeatureId box = 0, tess = 0;
    d.transact("box", [&] { box = d.addBox(40, 30, 20); });
    for (const std::string& op : ops) {
      refused(d, op + " aimed at nothing", [&] { d.addMesh(op); });
      refused(d, op + " aimed at an exact body", [&] { d.addMesh(op, on(box)); });
    }
    refused(d, "tessellate of nothing", [&] { d.addMesh("tessellate"); });
    refused(d, "a file step with no mesh in it", [&] { d.addMesh("file"); });
    refused(d, "a file step of nonsense", [&] { d.addMesh("file", {{"mesh", "ply\nnot one\n"}}); });
    refused(d, "a step nobody knows", [&] { d.addMesh("polish"); });
    step(d, "tessellated, the box kept", [&] {
      tess = d.addMesh("tessellate", {{"bodies", text(box)}}, {{"deviation", 0.1}, {"angle", 0.5}, {"longest", 5}, {"keep", 1}});
    });
    fm::Measure m = measured(d, tess);
    check(m.closed && m.groups == 6 && std::fabs(m.volume - 24000) < 1e-6 && solids(d) == 1 && std::fabs(vol(d) - 24000) < 1e-6,
          "a mesh of the box beside the box");
    refused(d, "tessellate of a mesh", [&] { d.addMesh("tessellate", {{"bodies", text(tess)}}); });
    {
      bool mesh = false, exact = false;
      std::string names;
      for (const auto& b : d.bodies()) { (b.mesh ? mesh : exact) = true; names += b.name + " "; }
      check(d.bodies().size() == 2 && mesh && exact, "listed as two bodies: " + names);
    }

    // What is made for exact bodies is refused a mesh, whichever way it is aimed.
    const std::string meshWas = meshesOf(d);
    refused(d, "Move aimed at the mesh", [&] { d.addMoveEx(gp_Vec(5, 0, 0), gp_Dir(0, 0, 1), gp_Pnt(), 0, false, {tess}); });
    refused(d, "Combine with the mesh as tool", [&] { d.addCombine(box, {tess}, 0, false); });
    refused(d, "Combine with the mesh as target", [&] { d.addCombine(tess, {box}, 1, false); });
    refused(d, "Mirror aimed at the mesh", [&] { d.setTargetBodies(d.addMirror(gp_Pnt(-5, 0, 0), gp_Dir(1, 0, 0)), {tess}); });
    refused(d, "Scale aimed at the mesh", [&] { d.setTargetBodies(d.addScale(2, 2, 2), {tess}); });
    refused(d, "a pattern of the mesh", [&] {
      Document::PatternSpec sp;
      sp.sources = {tess};
      sp.step = 60;
      d.addPattern(sp);
    });
    refused(d, "Thicken (surface) aimed at the mesh", [&] { d.addSurfaceEdit(0, {tess}, {}, 2); });

    // And what is aimed at the exact body, or at everything, leaves the mesh be.
    step(d, "a round on an edge of the box", [&] { d.addFilletByKeys({edgeAt(d, gp_Pnt(20, 0, 20))}, 2.0, true); });
    step(d, "a cut through the box (and through where the mesh is)", [&] { d.addCylinderOp(gp_Pnt(20, 15, -5), gp_Dir(0, 0, 1), 5, 40, 2); });
    // (A wall of 1: one as thick as the round's own radius leaves the kernel
    // a round of no radius to make inside, which it does not come back from.)
    step(d, "the box hollowed", [&] { d.addShell({faceAt(d, gp_Pnt(20, 15, 0), 1.0)}, -1.0); });
    step(d, "Move, aimed at nothing", [&] { d.addMove(0, 0, 50); });
    step(d, "Mirror", [&] { d.addMirror(gp_Pnt(-10, 0, 0), gp_Dir(1, 0, 0)); });
    step(d, "a pattern along Y", [&] { d.addLinearPattern(gp_Dir(0, 1, 0), 60, 2); });
    check(meshesOf(d) == meshWas, "through all of those the mesh is as it was: " + meshesOf(d));

    // The timeline: before the mesh step, after it, the step off, the step gone.
    {
      const std::size_t at = d.indexOf(tess);
      const std::string whole = state(d);
      d.transact("roll", [&] { d.setMarker(at); });
      const bool before = d.body().meshes().empty() && solids(d) == 1 && std::fabs(vol(d) - 24000) < 1e-6;
      d.transact("roll", [&] { d.setMarker(at + 1); });
      const bool after = d.body().meshes().size() == 1 && solids(d) == 1 && std::fabs(vol(d) - 24000) < 1e-6;
      const std::string path = (dir / "mesh-rolled.fcad").string();
      Document opened;
      const bool saved = saveDocument(d, path).ok && loadDocument(path, opened).ok && state(opened) == state(d) && opened.marker() == at + 1;
      d.transact("roll", [&] { d.setMarker(0); });
      check(before && after && saved && state(d) == whole, "rolled back to before the mesh step there is none; after it, one; saved there, it opens there");

      const int exact = solids(d);
      const auto off = d.transact("suppress", [&] { d.feature(tess)->suppressed = true; });
      check(off.ok && d.body().meshes().empty() && solids(d) == exact, "the mesh step suppressed: no mesh, the rest as it was" + (off.ok ? std::string() : ": " + off.error));
      d.undo();
      check(state(d) == whole, "and back");

      // A step on the mesh, then the mesh step deleted: both go.
      FeatureId reduce = 0;
      d.transact("reduce", [&] { reduce = d.addMesh("reduce", on(tess), {{"mode", 1}, {"share", 0.5}}); });
      const auto deps = d.dependents(tess);
      check(deps.size() == 1 && deps.front() == reduce, "a step on a mesh is built on the step that made it");
      const std::size_t n = d.features().size();
      const auto del = d.transact("delete", [&] { d.removeFeature(tess, true); });
      check(del.ok && d.features().size() == n - 2 && d.body().meshes().empty() && solids(d) == exact,
            "deleted, the mesh step takes the steps on it along" + (del.ok ? std::string() : ": " + del.error));
      d.undo();
      // The mesh step with the step on it switched off: that one is told why.
      const auto off2 = d.transact("suppress", [&] { d.feature(tess)->suppressed = true; });
      check(!off2.ok && words(off2.error) <= 5 && d.body().meshes().size() == 1,
            "suppressed with a step on it, the step says what it lacks: \"" + off2.error + "\"");
      // Removed as a body, it is gone; the box removed, the mesh stays.
      step(d, "Remove Body on the mesh", [&] { d.addRemoveBodies({tess}); });
      check(d.body().meshes().empty() && solids(d) == exact, "the mesh is gone and nothing else");
      d.undo();
    }

    // ---- every mesh step, on a mesh of the box
    {
      Document x;
      const FeatureId mesh = meshBox(x);
      step(x, "repair of a sound mesh", [&] { x.addMesh("repair", on(mesh), {{"join", 0.001}, {"fill", 1}}); });
      check(x.body().meshes().at(mesh).said == "Nothing to repair", "says there was nothing to repair: " + x.body().meshes().at(mesh).said);
      const int fine = measured(x, mesh).triangles;
      step(x, "reduced to a share", [&] { x.addMesh("reduce", on(mesh), {{"mode", 1}, {"share", 0.25}}); });
      m = measured(x, mesh);
      check(m.triangles <= fine / 4 + 8 && m.closed && std::fabs(m.volume - 24000) < 1e-3, "a quarter of the faces, the same box");
      step(x, "reduced to a count", [&] { x.addMesh("reduce", on(mesh), {{"mode", 0}, {"count", 40}}); });
      check(measured(x, mesh).triangles <= 40 && measured(x, mesh).closed, "forty faces or fewer");
      step(x, "reduced within a tolerance", [&] { x.addMesh("reduce", on(mesh), {{"mode", 2}, {"tolerance", 0.01}}); });
      check(measured(x, mesh).triangles == 12 && std::fabs(measured(x, mesh).volume - 24000) < 1e-3, "twelve faces are a box");
      // What cannot be done as typed is not done as something near it.
      refused(x, "reduced to two faces", [&] { x.addMesh("reduce", on(mesh), {{"mode", 0}, {"count", 2}}); });
      refused(x, "reduced to a share of 0", [&] { x.addMesh("reduce", on(mesh), {{"mode", 1}, {"share", 0}}); });
      refused(x, "reduced to a share of 2", [&] { x.addMesh("reduce", on(mesh), {{"mode", 1}, {"share", 2}}); });
      refused(x, "reduced within a tolerance of 0", [&] { x.addMesh("reduce", on(mesh), {{"mode", 2}, {"tolerance", 0}}); });
      refused(x, "remesh to an edge of 0", [&] { x.addMesh("remesh", on(mesh), {{"edge", 0}}); });
      refused(x, "remesh to an edge that is not a number", [&] { x.addMesh("remesh", on(mesh), {{"edge", std::nan("")}}); }, 6);
      step(x, "remeshed to an edge of 4", [&] { x.addMesh("remesh", on(mesh), {{"edge", 4}, {"passes", 6}}); });
      m = measured(x, mesh);
      check(m.closed && m.triangles > 100 &&std::fabs(m.volume - 24000) < 240, "closed, many faces, the box's volume within a hundredth (" + std::to_string(m.volume) + ")");
      step(x, "smoothed", [&] { x.addMesh("smooth", on(mesh), {{"passes", 3}}); });
      check(measured(x, mesh).closed, "still closed");
      step(x, "face groups by the bend", [&] { x.addMesh("groups", on(mesh), {{"angle", 60 * M_PI / 180}}); });
      step(x, "walled", [&] { x.addMesh("shell", on(mesh), {{"thickness", 2}}); });
      m = measured(x, mesh);
      check(m.closed && m.pieces == 2 && m.volume > 0 && m.volume < 24000, "a skin inside the skin: less volume (" + std::to_string(m.volume) + ")");
      refused(x, "a wall of 0", [&] { x.addMesh("shell", on(mesh), {{"thickness", 0}}); });
      step(x, "separated into its pieces", [&] { x.addMesh("separate", on(mesh), {{"by", 0}}); });
      check(x.body().meshes().size() == 2 && x.bodies().size() == 2, "two bodies");
      refused(x, "one piece separated", [&] { x.addMesh("separate", on(mesh), {{"by", 0}}); });
    }

    // Plane Cut, each way.
    {
      auto cut = [&](Document& x, FeatureId mesh, double at, int keep, bool cap) {
        const FeatureId id = x.addMesh("cut", on(mesh), {{"offset", 0}, {"keep", double(keep)}, {"cap", cap ? 1.0 : 0.0}});
        x.feature(id)->planeOrigin = gp_Pnt(at, 0, 0);
        x.feature(id)->planeNormal = gp_Dir(1, 0, 0);
        return id;
      };
      Document x;
      const FeatureId mesh = meshBox(x);
      step(x, "cut at X 10, behind kept", [&] { cut(x, mesh, 10, 0, true); });
      check(std::fabs(measured(x, mesh).volume - 6000) < 1e-3 && measured(x, mesh).closed, "a quarter of the box, closed");
      x.undo();
      step(x, "cut at X 10, in front kept", [&] { cut(x, mesh, 10, 1, true); });
      check(std::fabs(measured(x, mesh).volume - 18000) < 1e-3 && measured(x, mesh).closed, "three quarters, closed");
      x.undo();
      step(x, "cut at X 10, left open", [&] { cut(x, mesh, 10, 0, false); });
      check(!measured(x, mesh).closed, "open where it was cut");
      x.undo();
      step(x, "scored at X 10", [&] { cut(x, mesh, 10, 3, true); });
      check(std::fabs(measured(x, mesh).volume - 24000) < 1e-3 && measured(x, mesh).closed && x.body().meshes().size() == 1, "all of it, one body");
      x.undo();
      refused(x, "a cut that misses, both kept", [&] { cut(x, mesh, 100, 2, true); });
      refused(x, "a cut that leaves nothing", [&] { cut(x, mesh, -5, 0, true); });
      FeatureId both = 0, moved = 0;
      step(x, "cut at X 10, both kept", [&] { both = cut(x, mesh, 10, 2, true); });
      check(x.body().meshes().size() == 2 && std::fabs(measured(x, mesh).volume - 6000) < 1e-3 &&
                std::fabs(measured(x, both).volume - 18000) < 1e-3 && x.bodies().size() == 2,
            "two bodies, the far one the cut's own");
      {
        std::string a, b;
        for (const auto& info : x.bodies()) (info.id == mesh ? a : b) = info.name;
        check(!a.empty() && !b.empty() && a != b, "each with a name: " + a + ", " + b);
      }
      step(x, "the far one moved", [&] { moved = x.addMesh("move", on(both), {{"dx", 100}}); });
      check(std::fabs(measured(x, both).lo.X() - 110) < 1e-9, "by a hundred");
      const auto del = x.transact("delete", [&] { x.removeFeature(both, true); });
      check(del.ok && x.body().meshes().size() == 1 && std::fabs(measured(x, mesh).volume - 24000) < 1e-3 && !x.feature(moved),
            "the cut deleted: one whole mesh, and the move of the far side gone with it" + (del.ok ? std::string() : ": " + del.error));
    }

    // Reverse, Scale, Move, Erase.
    {
      Document x;
      const FeatureId mesh = meshBox(x);
      const int group = x.body().meshes().at(mesh).mesh->group.front();
      step(x, "turned inside out", [&] { x.addMesh("reverse", on(mesh)); });
      check(std::fabs(measured(x, mesh).volume + 24000) < 1e-6, "its volume is the box's, negative");
      x.undo();
      step(x, "one face group turned", [&] { x.addMesh("reverse", {{"target", text(mesh)}, {"groups", std::to_string(group)}}); });
      check(!measured(x, mesh).consistent, "it no longer faces one way");
      x.undo();
      refused(x, "a face group that is not there turned", [&] { x.addMesh("reverse", {{"target", text(mesh)}, {"groups", "9999"}}); });
      step(x, "scaled by two", [&] { x.addMesh("scale", on(mesh), {{"sx", 2}, {"sy", 2}, {"sz", 2}}); });
      check(std::fabs(measured(x, mesh).volume - 192000) < 1e-3, "eight times the volume");
      x.undo();
      step(x, "scaled by -1 in Z", [&] { x.addMesh("scale", on(mesh), {{"sx", 1}, {"sy", 1}, {"sz", -1}}); });
      m = measured(x, mesh);
      check(std::fabs(m.volume - 24000) < 1e-6 && std::fabs(m.lo.Z() + 20) < 1e-9, "below the ground, and still facing outward");
      x.undo();
      refused(x, "scaled by nothing", [&] { x.addMesh("scale", on(mesh), {{"sx", 0}, {"sy", 1}, {"sz", 1}}); });
      step(x, "turned a quarter about Z", [&] { x.addMesh("move", on(mesh), {{"angle", M_PI / 2}}); });
      m = measured(x, mesh);
      check(std::fabs(m.lo.X() + 30) < 1e-9 && std::fabs(m.hi.Y() - 40) < 1e-9, "it lies along Y");
      x.undo();
      FeatureId copy = 0;
      step(x, "copied 100 along X", [&] { copy = x.addMesh("move", on(mesh), {{"dx", 100}, {"copy", 1}}); });
      check(x.body().meshes().size() == 2 && std::fabs(measured(x, copy).lo.X() - 100) < 1e-9 && std::fabs(measured(x, mesh).lo.X()) < 1e-9,
            "two bodies, the first where it was");
      x.undo();
      refused(x, "Erase of no face group", [&] { x.addMesh("erase", on(mesh)); });
      refused(x, "Erase of a face group that is not there", [&] { x.addMesh("erase", {{"target", text(mesh)}, {"groups", "9999"}}); });
      refused(x, "Erase of every face group", [&] {
        std::vector<FeatureId> all;
        for (int g : x.body().meshes().at(mesh).groups) all.push_back(FeatureId(g));
        x.addMesh("erase", {{"target", text(mesh)}, {"groups", Document::idList(all)}});
      });
      step(x, "a face group erased and left open", [&] { x.addMesh("erase", {{"target", text(mesh)}, {"groups", std::to_string(group)}}, {{"fill", 0}}); });
      m = measured(x, mesh);
      check(!m.closed && m.groups == 5, "five face groups, open");
      // An open mesh is a surface when it is turned into an exact body.
      if (step(x, "the open mesh made exact", [&] { x.addMesh("solid", on(mesh), {{"merge", 1}, {"keep", 0}}); })) {
        check(x.body().meshes().empty() && x.bodies().size() == 1 && !x.bodies().front().solid && faces(x) == 5, "a surface of five faces");
        x.undo();
      }
      x.undo();
      step(x, "a face group erased and filled", [&] { x.addMesh("erase", {{"target", text(mesh)}, {"groups", std::to_string(group)}}, {{"fill", 1}}); });
      check(measured(x, mesh).closed && std::fabs(measured(x, mesh).volume - 24000) < 1e-3, "closed, the box's volume");
    }

    // Separate into face groups: six bodies, each of them one to work on.
    {
      Document x;
      const FeatureId mesh = meshBox(x);
      FeatureId sep = 0;
      step(x, "separated into its face groups", [&] { sep = x.addMesh("separate", on(mesh), {{"by", 1}}); });
      std::vector<FeatureId> ids;
      std::set<std::string> names;
      for (const auto& b : x.bodies()) { ids.push_back(b.id); names.insert(b.name); }
      check(ids.size() == 6 && names.size() == 6, "six bodies, six names");
      if (ids.size() == 6) {
        const FeatureId last = ids.back();
        step(x, "the last of them turned over", [&] { x.addMesh("reverse", on(last)); });
        step(x, "and removed", [&] { x.addRemoveBodies({last}); });
        check(x.body().meshes().size() == 5, "five left");
        const std::size_t n = x.features().size();
        const auto del = x.transact("delete", [&] { x.removeFeature(sep, true); });
        check(del.ok && x.body().meshes().size() == 1 && x.features().size() == n - 3,
              "the separate step deleted, the steps on its pieces go with it" + (del.ok ? std::string() : ": \"" + del.error + "\""));
      }
    }

    // Combine: two boxes that overlap by 20 x 30 x 20.
    {
      for (int how = 0; how < 4; ++how) {
        Document x;
        const FeatureId a = meshBox(x), b = meshBox(x, 20);
        static const char* const kHow[] = {"joined", "one cut from the other", "what two share", "merged as they are"};
        static const double kVolume[] = {36000, 12000, 12000, 48000};
        if (how == 0) {
          refused(x, "combined with nothing", [&] { x.addMesh("combine", on(a), {{"how", 0}}); });
          refused(x, "combined with itself", [&] { x.addMesh("combine", {{"target", text(a)}, {"tools", text(a)}}, {{"how", 0}}); });
          refused(x, "combined with a mesh that is not there", [&] { x.addMesh("combine", {{"target", text(a)}, {"tools", "9999"}}, {{"how", 0}}); });
        }
        step(x, kHow[how], [&] { x.addMesh("combine", {{"target", text(a)}, {"tools", text(b)}}, {{"how", double(how)}, {"keep", 0}}); });
        m = measured(x, a);
        check(x.body().meshes().size() == 1 && std::fabs(m.volume - kVolume[how]) < 1e-3 && m.closed,
              std::string(kHow[how]) + ": one body of " + std::to_string(m.volume));
        x.undo();
        step(x, std::string(kHow[how]) + ", the tool kept", [&] { x.addMesh("combine", {{"target", text(a)}, {"tools", text(b)}}, {{"how", double(how)}, {"keep", 1}}); });
        check(x.body().meshes().size() == 2 && std::fabs(measured(x, b).volume - 24000) < 1e-3, "two bodies, the tool whole");
        if (how == 3) {
          x.undo();
          x.transact("merge", [&] { x.addMesh("combine", {{"target", text(a)}, {"tools", text(b)}}, {{"how", 3}, {"keep", 0}}); });
          step(x, "the merged two separated again", [&] { x.addMesh("separate", on(a), {{"by", 0}}); });
          check(x.body().meshes().size() == 2, "two bodies");
        }
      }
      // An exact body is no tool for a mesh, and an open mesh is not joined.
      Document x;
      const FeatureId a = meshBox(x);
      FeatureId solid = 0;
      x.transact("box", [&] { solid = x.addBoxAt(20, 0, 0, 40, 30, 20); });
      refused(x, "a mesh combined with an exact body", [&] { x.addMesh("combine", {{"target", text(a)}, {"tools", text(solid)}}, {{"how", 0}}); });
      const FeatureId b = meshBox(x, 20);
      x.transact("open", [&] { x.addMesh("erase", {{"target", text(b)}, {"groups", std::to_string(x.body().meshes().at(b).groups.front())}}, {{"fill", 0}}); });
      refused(x, "an open mesh joined to a closed one", [&] { x.addMesh("combine", {{"target", text(a)}, {"tools", text(b)}}, {{"how", 0}}); }, 8);
    }

    // Turned into a solid, and worked on as one.
    {
      Document x;
      const FeatureId mesh = meshBox(x);
      FeatureId solid = 0;
      step(x, "made a solid, the mesh kept", [&] { solid = x.addMesh("solid", on(mesh), {{"merge", 1}, {"keep", 1}}); });
      check(x.body().meshes().size() == 1 && solids(x) == 1 && faces(x) == 6 && std::fabs(vol(x) - 24000) < 1e-6, "a solid of six faces beside it");
      step(x, "an edge of that solid rounded", [&] { x.addFilletByKeys({edgeAt(x, gp_Pnt(20, 0, 20))}, 2.0, true); });
      check(vol(x) < 24000 && x.body().meshes().size() == 1, "less volume, the mesh as it was");
      x.undo();
      x.undo();
      x.transact("reduce", [&] { x.addMesh("reduce", on(mesh), {{"mode", 2}, {"tolerance", 0.01}}); });
      step(x, "made a solid, a face a triangle", [&] { solid = x.addMesh("solid", on(mesh), {{"merge", 0}, {"keep", 0}}); });
      check(x.body().meshes().empty() && solids(x) == 1 && faces(x) == 12 && std::fabs(vol(x) - 24000) < 1e-6, "twelve faces, the mesh gone");
      refused(x, "a step on the mesh that became a solid", [&] { x.addMesh("smooth", on(mesh)); });
    }

    // From a file: kept in the design, in the file's unit, stood up, placed.
    {
      const std::string path = (dir / "box.stl").string();
      Document src;
      const FeatureId srcMesh = meshBox(src);
      const std::string kept = meshToText(*src.body().meshes().at(srcMesh).mesh);
      check(fm::writeFile(path, *src.body().meshes().at(srcMesh).mesh, fm::Format::STL), "a mesh is written to a file");
      Document x;
      FeatureId file = 0;
      auto insert = [&](Values values) { file = x.addMesh("file", {{"mesh", kept}, {"source", path}}, values); };
      step(x, "a mesh from a file", [&] { insert({{"unit", 1}}); });
      check(std::fabs(measured(x, file).volume - 24000) < 1e-6 && measured(x, file).groups == 6, "the box, with its face groups");
      x.undo();
      step(x, "in inches", [&] { insert({{"unit", 25.4}}); });
      check(std::fabs(measured(x, file).volume / (24000 * 25.4 * 25.4 * 25.4) - 1) < 1e-12, "25.4 times as large each way");
      x.undo();
      step(x, "its Y up, centred, on the ground", [&] { insert({{"unit", 1}, {"flip", 1}, {"centre", 1}, {"ground", 1}}); });
      m = measured(x, file);
      check(std::fabs(m.lo.X() + 20) < 1e-9 && std::fabs(m.hi.Z() - 30) < 1e-9 && std::fabs(m.lo.Z()) < 1e-9 && std::fabs(m.lo.Y() + 10) < 1e-9 &&
                std::fabs(m.volume - 24000) < 1e-6,
            "30 tall, standing on the ground about the origin");
      x.undo();
      refused(x, "in a unit of 0", [&] { insert({{"unit", 0}}); });
      refused(x, "in a unit below 0", [&] { insert({{"unit", -1}}); });
    }

    // A big one: a ball of more than a hundred thousand faces, timed.
    {
      using Clock = std::chrono::steady_clock;
      auto since = [](Clock::time_point t) { return std::chrono::duration<double>(Clock::now() - t).count(); };
      auto secs = [](double s) { char b[32]; std::snprintf(b, sizeof b, "%.2f s", s); return std::string(b); };
      Document x;
      FeatureId ball = 0, mesh = 0;
      x.transact("ball", [&] { ball = x.addSphere(gp_Pnt(0, 0, 0), 50); });
      double deviation = 0.004;
      Clock::time_point t = Clock::now();
      for (int tries = 0; tries < 4; ++tries, deviation /= 2) {
        if (mesh) x.undo();
        t = Clock::now();
        x.transact("mesh", [&] { mesh = x.addMesh("tessellate", {{"bodies", text(ball)}}, {{"deviation", deviation}, {"angle", 0.5}, {"keep", 0}}); });
        if (measured(x, mesh).triangles >= 100000) break;
      }
      const double made = since(t);
      const int big = measured(x, mesh).triangles;
      check(big >= 100000 && made < 20, "a ball tessellated to " + std::to_string(big) + " faces in " + secs(made));
      t = Clock::now();
      const std::string kept = meshToText(*x.body().meshes().at(mesh).mesh);
      const double toText = since(t);
      t = Clock::now();
      FeatureId file = 0;
      const auto in = x.transact("insert", [&] { file = x.addMesh("file", {{"mesh", kept}, {"source", "ball.ply"}}, {{"unit", 1}}); });
      const double inserted = since(t);
      check(in.ok && measured(x, file).triangles == big && inserted < 10,
            "the same as a file step (" + std::to_string(kept.size() / 1000000) + " MB of text, written in " + secs(toText) + "): inserted in " + secs(inserted));
      t = Clock::now();
      const auto other = x.transact("box", [&] { x.addBoxAt(200, 0, 0, 10, 10, 10); });
      const double beside = since(t);
      check(other.ok && beside < 2, "a box added beside the two of them in " + secs(beside));
      t = Clock::now();
      const auto less = x.transact("reduce", [&] { x.addMesh("reduce", on(file), {{"mode", 1}, {"share", 0.5}}); });
      const double reduced = since(t);
      m = measured(x, file);
      check(less.ok && m.triangles <= big / 2 + 8 && m.closed && reduced < 30,
            "reduced by half to " + std::to_string(m.triangles) + " faces in " + secs(reduced));
      t = Clock::now();
      x.undo();
      const double undone = since(t);
      t = Clock::now();
      x.redo();
      const double redone = since(t);
      check(measured(x, file).triangles == m.triangles && undone < 10 && redone < 30, "Undo in " + secs(undone) + ", Redo in " + secs(redone));
      const std::string path = (dir / "ball.fcad").string();
      t = Clock::now();
      const bool saved = saveDocument(x, path).ok;
      const double save = since(t);
      t = Clock::now();
      Document opened;
      const auto ld = loadDocument(path, opened);
      const double open = since(t);
      check(saved && ld.ok && state(opened) == state(x) && save < 10 && open < 60,
            "saved in " + secs(save) + " (" + std::to_string(std::filesystem::file_size(path) / 1000000) + " MB), opened in " + secs(open) +
                (ld.ok ? std::string() : ": " + ld.error));
    }
  }

  Document::watchEdits({});
  {
    int edits = 0;
    for (const auto& [what, n] : unnamedAfter) { std::printf("    unnamed after %s (x%d)\n", what.c_str(), n); edits += n; }
    check(unnamedAfter.empty(), "every part every edit above left has a name on each face and edge (" + std::to_string(edits) + " edits left one without)");
  }

  std::printf("\n%s (%d failure%s)\n", failures ? "FAILED" : "PASSED", failures,
              failures == 1 ? "" : "s");
  return failures ? 1 : 0;
}
