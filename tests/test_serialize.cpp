// The file format.
//
// What is actually being tested here is not "can we write JSON". It is that
// a document which has been through a file is the SAME document: same
// volume, same faces, and -- the one that matters -- every ElementKey taken
// before the save still resolves after the load. A format that loses a face
// reference has lost the thing this kernel exists to keep.
//
// Two more properties get their own sections because they are the reason the
// format is being designed now rather than later:
//
//  - alignment and halfSpace survive. They record which solution branch the
//    user drew, and they are re-derivable from the geometry only until the
//    first time someone flips one. The tangent test flips one WITHOUT
//    re-solving, so the file and the geometry disagree, and then checks
//    which of the two the loader believed.
//
//  - a truncated file fails cleanly and leaves the target document exactly
//    as it was. "The model is unchanged" has to stay a true statement on the
//    load path too, not only inside transact().

#include "Serialize.hpp"
#include "MeshOps.hpp"
#include "MeshSteps.hpp"
#include "SketchShape.hpp"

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

#include <clocale>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>
#include <vector>

using namespace fc;

static double volumeOf(const Document& d) {
  if (d.body().isNull()) return 0;
  GProp_GProps g; BRepGProp::VolumeProperties(d.body().shape(), g); return g.Mass();
}
using namespace fc::sketch;

// A file of this name in the machine's temporary folder: /tmp on Linux, as it
// always was here; Windows has no /tmp.
static std::string tmpFile(const std::string& name) { return (std::filesystem::temp_directory_path() / name).string(); }

static int failures = 0;
static void check(bool ok, const std::string& what) {
  std::printf("  %-66s %s\n", what.c_str(), ok ? "ok" : "FAIL");
  if (!ok) failures++;
}

static std::size_t nfaces(const TopoDS_Shape& s) {
  if (s.IsNull()) return 0;
  TopTools_IndexedMapOfShape m; TopExp::MapShapes(s, TopAbs_FACE, m); return m.Extent();
}
static double vol(const TopoDS_Shape& s) {
  if (s.IsNull()) return 0;
  GProp_GProps g; BRepGProp::VolumeProperties(s, g); return g.Mass();
}
static gp_Dir nrm(const TopoDS_Face& f) {
  Standard_Real u1,u2,v1,v2; BRepTools::UVBounds(f,u1,u2,v1,v2);
  GeomLProp_SLProps p(BRep_Tool::Surface(f),0.5*(u1+u2),0.5*(v1+v2),1,1e-7);
  gp_Dir n(0,0,1); if (p.IsNormalDefined()) n = p.Normal();
  if (f.Orientation()==TopAbs_REVERSED) n.Reverse();
  return n;
}
static gp_Pnt ctr(const TopoDS_Face& f) {
  GProp_GProps g; BRepGProp::SurfaceProperties(f,g); return g.CentreOfMass();
}
static TopoDS_Face topFace(const TopoDS_Shape& s) {
  TopoDS_Face best; double bz = -1e300;
  for (TopExp_Explorer e(s,TopAbs_FACE); e.More(); e.Next()) {
    TopoDS_Face f = TopoDS::Face(e.Current());
    try {
      if (BRepAdaptor_Surface(f).GetType()!=GeomAbs_Plane) continue;
      if (nrm(f).Z() < 0.99) continue;
      const double z = ctr(f).Z();
      if (z > bz) { bz = z; best = f; }
    } catch (...) {}
  }
  return best;
}

static std::string readAll(const std::filesystem::path& p) {
  std::ifstream f(p, std::ios::binary);
  return std::string((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
}
static void writeAll(const std::filesystem::path& p, const std::string& s) {
  std::ofstream f(p, std::ios::binary | std::ios::trunc);
  f.write(s.data(), static_cast<std::streamsize>(s.size()));
}

// Everything a document is, compared field by field. Volume and face count
// alone would pass on a document whose expressions or branch flags had been
// quietly dropped.
static bool sameDocument(const Document& a, const Document& b, std::string& why) {
  auto no = [&](const std::string& m) { why = m; return false; };
  if (a.features().size() != b.features().size()) return no("feature count differs");
  if (a.marker() != b.marker()) return no("marker differs");
  if (a.nextId() != b.nextId()) return no("nextId differs");

  for (std::size_t i = 0; i < a.features().size(); ++i) {
    const Feature& x = a.features()[i];
    const Feature& y = b.features()[i];
    const std::string at = "feature " + std::to_string(i) + ": ";
    if (x.id != y.id)                 return no(at + "id");
    if (x.kind != y.kind)             return no(at + "kind");
    if (x.name != y.name)             return no(at + "name");
    if (x.suppressed != y.suppressed) return no(at + "suppressed");
    if (x.profileOf != y.profileOf)   return no(at + "profileOf");
    if (x.params.size() != y.params.size()) return no(at + "parameter count");
    for (std::size_t j = 0; j < x.params.size(); ++j) {
      if (x.params[j].name != y.params[j].name)   return no(at + "parameter name");
      if (x.params[j].value != y.params[j].value) return no(at + "parameter value");
      if (x.params[j].expression != y.params[j].expression) return no(at + "parameter expression");
    }
    if (x.refs != y.refs)             return no(at + "face references");
    if (bool(x.sketch) != bool(y.sketch)) return no(at + "sketch presence");
    if (!x.sketch) continue;

    const Sketch& p = *x.sketch;
    const Sketch& q = *y.sketch;
    if (p.entities().size() != q.entities().size()) return no(at + "entity count");
    for (std::size_t j = 0; j < p.entities().size(); ++j) {
      const Entity& e = p.entities()[j];
      const Entity& g = q.entities()[j];
      if (e.id != g.id || e.type != g.type || e.name != g.name ||
          e.construction != g.construction) return no(at + "entity " + std::to_string(j));
    }
    if (p.constraints().size() != q.constraints().size()) return no(at + "constraint count");
    for (std::size_t j = 0; j < p.constraints().size(); ++j) {
      const Constraint& c = p.constraints()[j];
      const Constraint& e = q.constraints()[j];
      const std::string cat = at + "constraint " + std::to_string(j) + ": ";
      if (c.id != e.id)                   return no(cat + "id");
      if (c.type != e.type)               return no(cat + "type");
      if (c.name != e.name)               return no(cat + "name");
      if (c.operands != e.operands)       return no(cat + "operands");
      if (c.operandPart != e.operandPart) return no(cat + "operandPart");
      if (c.driving != e.driving)         return no(cat + "driving");
      if (c.alignment != e.alignment)     return no(cat + "alignment");
      if (c.halfSpace != e.halfSpace)     return no(cat + "halfSpace");
      if (c.expression != e.expression)   return no(cat + "expression");
      if (std::fabs(c.value - e.value) > 1e-9) return no(cat + "value");
    }
  }
  return true;
}

// A dimensioned rectangle, the same shape test_sketch2solid pads.
static void rect(Sketch& s, std::vector<EntityId>& L, double w, double h) {
  L = { s.addLine(0,0,w,0), s.addLine(w,0,w,h),
        s.addLine(w,h,0,h), s.addLine(0,h,0,0) };
  for (int i = 0; i < 4; ++i)
    s.constrain(ConstraintType::Coincident, {L[i], L[(i+1)%4]}, {1,0});
  s.constrain(ConstraintType::Horizontal, {L[0]});
  s.constrain(ConstraintType::Horizontal, {L[2]});
  s.constrain(ConstraintType::Vertical,   {L[1]});
  s.constrain(ConstraintType::Vertical,   {L[3]});
  s.constrain(ConstraintType::CoordinateX,{L[0]}, {0}, 0);
  s.constrain(ConstraintType::CoordinateY,{L[0]}, {0}, 0);
  s.constrain(ConstraintType::DistanceX, {L[0],L[0]}, {0,1}, w);
  s.constrain(ConstraintType::DistanceY, {L[1],L[1]}, {0,1}, h);
}

int main(int argc, char** argv) {
  std::printf("file format\n");

  std::filesystem::path dir =
      std::filesystem::temp_directory_path() / "facecad-test-serialize";
  std::error_code ec;
  std::filesystem::remove_all(dir, ec);
  std::filesystem::create_directories(dir, ec);
  const std::filesystem::path solidPath  = dir / "solid.fcad";
  const std::filesystem::path sketchPath = dir / "sketch.fcad";

  // --- box + fillet + push-pull ------------------------------------------
  double solidVolume = 0;
  std::size_t solidFaces = 0;
  {
    Document d;
    d.addBox(40,30,20);
    d.addFillet(3.0);
    auto r0 = d.transact("build", []{});
    check(r0.ok, std::string("box + fillet builds") + (r0.ok ? "" : ": " + r0.error));

    ElementKey top;
    check(d.body().keyOf(topFace(d.body().shape()), top), "top face of the filleted box is named");
    d.addOffsetFace(top, 5.0);
    // An expression on a parameter has nowhere to be evaluated yet, but the
    // file has to carry it or the day it is evaluated every old file is empty.
    // The expression means something now: it is evaluated against the
    // document's user parameters on every rebuild.
    d.setUserParameter("width", "40");
    d.feature(1)->params[0].expression = "width";
    auto r = d.transact("push", []{});
    check(r.ok, std::string("push-pull builds") + (r.ok ? "" : ": " + r.error));
    solidVolume = vol(d.body().shape());
    solidFaces  = nfaces(d.body().shape());

    auto sv = saveDocument(d, solidPath.string());
    check(sv.ok, std::string("box + fillet + push-pull saves") + (sv.ok ? "" : ": " + sv.error));

    const std::string text = readAll(solidPath);
    check(text.find("\"version\": 1") != std::string::npos, "the file states its format version");
    check(text.find("\"seed\"") != std::string::npos,
          "face references are on disk as structured fields, greppable by name");
    check(text.find("\"expression\": \"width\"") != std::string::npos,
          "a parameter expression reaches the file");

    Document e;
    auto ld = loadDocument(solidPath.string(), e);
    check(ld.ok, std::string("it loads back") + (ld.ok ? "" : ": " + ld.error));

    std::string why;
    check(sameDocument(d, e, why), "every feature field round-trips" + (why.empty() ? "" : ": " + why));
    check(std::fabs(vol(e.body().shape()) - solidVolume) < 1e-9, "volume is identical after a round trip");
    check(nfaces(e.body().shape()) == solidFaces, "face count is identical after a round trip");

    // The pushed face was named on the ORIGINAL body; it has to mean the
    // same face on the rebuilt one.
    const ElementKey& pushed = d.features().back().refs.front();
    check(e.body().resolve(pushed).conf != Confidence::Lost,
          "the face the push-pull refers to still resolves after loading");

    // Saving the loaded document must produce the same bytes, or a diff of
    // two files says nothing about whether the models differ. Asserted on
    // this document because it has no sketch: loading one re-solves it, and
    // the solver lands a few ULPs away from where it started, so a sketch
    // file converges rather than repeating exactly.
    const std::filesystem::path again = dir / "solid-again.fcad";
    auto sv2 = saveDocument(e, again.string());
    check(sv2.ok && readAll(again) == text, "save -> load -> save is byte-identical");
  }

  // --- sketch + pad, and the reference that has to survive it -------------
  //
  // This is the real test of the format: the key is taken BEFORE the save,
  // against a body that no longer exists by the time it is resolved.
  {
    Document d;
    const FeatureId sid = d.addSketch();
    std::vector<EntityId> L;
    rect(*d.sketchOf(sid), L, 40, 25);
    d.addPad(sid, 12.0, 0);
    auto r = d.transact("sketch + pad", []{});
    check(r.ok, std::string("sketch + pad builds") + (r.ok ? "" : ": " + r.error));

    const auto padId = d.features().back().id;
    ElementKey wall; bool found = false;
    for (const auto& k : d.body().keys())
      if (k.kind == Kind::Face && k.prov == Provenance::Generated && k.parent == L[0]) {
        wall = k; found = true; break;
      }
    check(found, "the wall swept by the first sketch line is nameable");
    check(wall.feature == padId, "that name belongs to the pad feature");

    const double v0 = vol(d.body().shape());
    const std::size_t n0 = nfaces(d.body().shape());

    auto sv = saveDocument(d, sketchPath.string());
    check(sv.ok, std::string("sketch + pad saves") + (sv.ok ? "" : ": " + sv.error));

    Document e;
    auto ld = loadDocument(sketchPath.string(), e);
    check(ld.ok, std::string("sketch + pad loads") + (ld.ok ? "" : ": " + ld.error));

    std::string why;
    check(sameDocument(d, e, why), "sketch entities and constraints round-trip" + (why.empty() ? "" : ": " + why));
    check(std::fabs(vol(e.body().shape()) - v0) < 1e-6, "padded volume is identical after a round trip");
    check(nfaces(e.body().shape()) == n0, "padded face count is identical after a round trip");

    const Resolved rr = e.body().resolve(wall);
    check(rr.conf == Confidence::Exact,
          "a face reference taken BEFORE the save resolves exactly AFTER the load");

    // Every key the saved body carried has to survive, not just the one the
    // test happened to pick.
    int lost = 0;
    for (const auto& k : d.body().keys())
      if (e.body().resolve(k).conf == Confidence::Lost) lost++;
    check(lost == 0, "no key from the saved body is lost by the loaded one");

    // And the loaded document is still parametric: driving the sketch
    // dimension has to rebuild the pad, exactly as before it was saved.
    Sketch* ls = e.sketchOf(sid);
    check(ls != nullptr, "the loaded sketch is reachable by its feature id");
    if (ls) {
      ConstraintId dw = 0;
      for (const auto& c : ls->constraints())
        if (c.type == ConstraintType::DistanceX) dw = c.id;
      auto r2 = e.transact("widen", [&]{ ls->setValue(dw, 90.0); });
      check(r2.ok, std::string("a loaded sketch still drives its pad") + (r2.ok ? "" : ": " + r2.error));
      if (r2.ok) {
        check(std::fabs(vol(e.body().shape()) - 90*25*12) < 1e-6,
              "the rebuilt volume follows the edited dimension");
        check(e.body().resolve(wall).conf != Confidence::Lost,
              "the reference survives an edit made after the load");
      }
    }
  }

  // --- the branch the user drew ------------------------------------------
  //
  // A tangent is flipped WITHOUT re-solving, so the file says AntiAligned
  // while the geometry still says Aligned. A loader that re-derived the
  // branch from the geometry -- which is the tempting shortcut, since the
  // geometry is right there -- would silently put the sketch back on the
  // other branch. That is the flip this project exists not to do.
  {
    Document d;
    const FeatureId sid = d.addSketch();
    Sketch* s = d.sketchOf(sid);
    const EntityId ln = s->addLine(0,0,10,0);
    const EntityId ci = s->addCircle(5,0.5,0.5);
    // An arc rides along, so the round trip covers every entity type. Its
    // sweep is deliberately wider than pi, which is where an arc's angles
    // stop being recoverable from atan2 alone.
    const EntityId arc = s->addArc(20, 0, 4, 0.3, 0.3 + 4.0);
    const ConstraintId tg = s->constrain(ConstraintType::Tangent, {ln, ci});
    // A negative signed dimension, which is what halfSpace records.
    const ConstraintId dx = s->constrain(ConstraintType::DistanceX, {ln,ln}, {1,0}, -10.0);
    // And an offset: a line beside the first, drawn the other way round. It
    // keeps its branch pair by pair, in the parts.
    const EntityId beside = s->addLine(10, -2, 0, -2);
    const ConstraintId off = s->constrain(ConstraintType::Offset, {ln, beside},
                                          {-1, offsetPart(kOffsetStart | kOffsetEnd)}, 2.0);
    auto r = d.transact("tangent", []{});
    check(r.ok, std::string("tangent sketch builds") + (r.ok ? "" : ": " + r.error));

    check(s->constraint(tg)->alignment == Alignment::Aligned,
          "the tangent captured the branch it was drawn on");
    check(s->constraint(dx)->halfSpace == -1,
          "a negative signed dimension captured its half-space");

    check(s->flipAlignment(tg), "the tangent flips");
    check(s->constraint(tg)->alignment == Alignment::AntiAligned, "it is now on the other branch");

    const std::filesystem::path p = dir / "tangent.fcad";
    auto sv = saveDocument(d, p.string());
    check(sv.ok, std::string("the flipped sketch saves") + (sv.ok ? "" : ": " + sv.error));
    check(readAll(p).find("\"alignment\": \"AntiAligned\"") != std::string::npos,
          "the flipped branch is on disk by name");

    Document e;
    auto ld = loadDocument(p.string(), e);
    check(ld.ok, std::string("the flipped sketch loads") + (ld.ok ? "" : ": " + ld.error));
    if (ld.ok) {
      const Sketch* q = e.sketchOf(sid);
      check(q && q->constraint(tg) &&
            q->constraint(tg)->alignment == Alignment::AntiAligned,
            "ALIGNMENT SURVIVES: the loader believed the file, not the geometry");
      check(q && q->constraint(dx) && q->constraint(dx)->halfSpace == -1,
            "halfSpace survives the round trip");
      const Constraint* was = s->constraint(off);
      const Constraint* now = q ? q->constraint(off) : nullptr;
      check(was && now && now->type == ConstraintType::Offset && now->operands == was->operands &&
            now->operandPart == was->operandPart && now->name == was->name && std::fabs(now->value - 2.0) < 1e-12 &&
            (offsetFlags(now->operandPart[1]) & kOffsetReversed) && (offsetFlags(now->operandPart[1]) & kOffsetStart),
            "an offset comes back with its pairs, its sides, its tied ends and its name");

      // The contrast, stated directly: rebuilding this geometry through the
      // authoring API captures the OTHER branch, so the field above can only
      // have come from the file.
      Sketch fresh;
      const EntityId fl = fresh.addLine(0,0,10,0);
      const EntityId fc = fresh.addCircle(5,0.5,0.5);
      const ConstraintId ft = fresh.constrain(ConstraintType::Tangent, {fl, fc});
      check(fresh.constraint(ft)->alignment == Alignment::Aligned,
            "the same geometry, drawn fresh, captures the opposite branch");

      // An arc's angle slots are not readable through the sketch API, so the
      // file recovers them from the endpoints. Whether that is faithful is
      // answered by the arc itself.
      double cx0,cy0,r0,sx0,sy0,ex0,ey0, cx1,cy1,r1,sx1,sy1,ex1,ey1;
      const bool got = q
                    && s->circleOf(arc,cx0,cy0,r0) && s->pointAt(arc,0,sx0,sy0) && s->pointAt(arc,1,ex0,ey0)
                    && q->circleOf(arc,cx1,cy1,r1) && q->pointAt(arc,0,sx1,sy1) && q->pointAt(arc,1,ex1,ey1);
      check(got && std::fabs(cx1-cx0) < 1e-9 && std::fabs(cy1-cy0) < 1e-9 && std::fabs(r1-r0) < 1e-9 &&
            std::fabs(sx1-sx0) < 1e-9 && std::fabs(sy1-sy0) < 1e-9 &&
            std::fabs(ex1-ex0) < 1e-9 && std::fabs(ey1-ey0) < 1e-9,
            "an arc comes back with the same centre, radius and endpoints");
      // ...and wound the way it was drawn. atan2 alone would hand back the
      // 2*pi complement for a sweep this wide, which is a different arc and
      // therefore a different profile.
      check(readAll(p).find(", 4.3,") != std::string::npos,
            "an arc sweeping more than pi keeps its sweep, not its complement");
    }
  }

  // --- the timeline is part of the file ----------------------------------
  //
  // A marker and a suppressed feature change which model the document HAS.
  // Dropping them would load a different solid from the one that was saved,
  // which is the quietest way a file format can be wrong.
  {
    Document d;
    d.addBox(40,30,20);
    d.addFillet(3.0);
    d.addBox(10,10,10);              // parked after the marker
    d.setMarker(2);
    d.feature(2)->suppressed = true; // fillet off
    auto r = d.transact("timeline", []{});
    check(r.ok, std::string("a document with a marker and a suppressed feature builds")
                + (r.ok ? "" : ": " + r.error));
    check(std::fabs(vol(d.body().shape()) - 40*30*20) < 1e-9,
          "the suppressed fillet is genuinely off");

    const std::filesystem::path p = dir / "timeline.fcad";
    check(saveDocument(d, p.string()).ok, "it saves");
    Document e;
    auto ld = loadDocument(p.string(), e);
    check(ld.ok, std::string("it loads") + (ld.ok ? "" : ": " + ld.error));
    check(e.marker() == 2, "the marker survives");
    check(e.features().size() == 3, "the feature parked after the marker is still in the file");
    check(e.feature(2) && e.feature(2)->suppressed, "the suppressed flag survives");
    check(std::fabs(vol(e.body().shape()) - vol(d.body().shape())) < 1e-9,
          "and the loaded document builds the same solid");

    std::string why;
    check(sameDocument(d, e, why), "timeline document round-trips" + (why.empty() ? "" : ": " + why));
  }

  // --- the boolean features ----------------------------------------------
  //
  // Cut, Fuse and Cylinder reach the loader through their own branches, and
  // each reconstructs its feature from a parameter rather than from a face
  // reference -- a tool id, which is a feature id wearing a double's
  // clothing. A cut is also where the unified face map earns its keep, so
  // the keys are checked as well as the volume.
  {
    Document d;
    d.addBox(40,30,20);
    d.addCylinder(20,15,-5, 6, 40);
    d.addCut(2);
    auto r = d.transact("box minus cylinder", []{});
    check(r.ok, std::string("box + cylinder + cut builds") + (r.ok ? "" : ": " + r.error));

    const std::filesystem::path p = dir / "cut.fcad";
    check(saveDocument(d, p.string()).ok, "a boolean document saves");
    Document e;
    auto ld = loadDocument(p.string(), e);
    check(ld.ok, std::string("a boolean document loads") + (ld.ok ? "" : ": " + ld.error));

    std::string why;
    check(sameDocument(d, e, why), "cut document round-trips" + (why.empty() ? "" : ": " + why));
    check(std::fabs(vol(e.body().shape()) - vol(d.body().shape())) < 1e-9,
          "cut volume is identical after a round trip");
    check(nfaces(e.body().shape()) == nfaces(d.body().shape()),
          "cut face count is identical after a round trip");

    int lost = 0;
    for (const auto& k : d.body().keys())
      if (e.body().resolve(k).conf == Confidence::Lost) lost++;
    check(lost == 0, "no key of the cut body is lost by the loaded one");

    Document f;
    f.addBox(20,20,20);
    f.addCylinder(10,10,20, 5, 15);
    f.addFuse(2);
    auto rf = f.transact("fuse", []{});
    check(rf.ok, std::string("fuse builds") + (rf.ok ? "" : ": " + rf.error));
    const std::filesystem::path pf = dir / "fuse.fcad";
    check(saveDocument(f, pf.string()).ok, "a fused document saves");
    Document g;
    auto ldf = loadDocument(pf.string(), g);
    check(ldf.ok, std::string("a fused document loads") + (ldf.ok ? "" : ": " + ldf.error));
    check(std::fabs(vol(g.body().shape()) - vol(f.body().shape())) < 1e-9,
          "fused volume is identical after a round trip");

    // A document with nothing in it is still a document, and it is what the
    // application holds the moment before the user draws anything.
    Document empty;
    const std::filesystem::path pe = dir / "empty.fcad";
    check(saveDocument(empty, pe.string()).ok, "an empty document saves");
    Document back;
    back.addBox(1,1,1);
    back.transact("something to overwrite", []{});
    auto lde = loadDocument(pe.string(), back);
    check(lde.ok && back.features().empty(), "an empty document loads, and empties the target");
  }

  // --- a truncated file must not half-load --------------------------------
  {
    const std::string good = readAll(sketchPath);
    check(!good.empty(), "a good file is available to truncate");

    // The document being loaded into already holds a model. Its survival is
    // the property under test.
    Document target;
    auto ld0 = loadDocument(solidPath.string(), target);
    check(ld0.ok, "the target document starts out holding a valid model");
    const std::size_t nf0 = target.features().size();
    const double      v0  = vol(target.body().shape());
    const FeatureId   id0 = target.nextId();

    int cleanFailures = 0, mutated = 0, silent = 0;
    const double cuts[] = {0.0, 0.05, 0.17, 0.33, 0.5, 0.66, 0.8, 0.93, 0.995};
    for (const double c : cuts) {
      const std::filesystem::path t = dir / "truncated.fcad";
      writeAll(t, good.substr(0, static_cast<std::size_t>(good.size() * c)));
      auto r = loadDocument(t.string(), target);
      if (!r.ok) cleanFailures++;
      if (r.error.empty()) silent++;
      if (target.features().size() != nf0 || target.nextId() != id0 ||
          std::fabs(vol(target.body().shape()) - v0) > 1e-9) mutated++;
    }
    check(cleanFailures == int(std::size(cuts)), "every truncation is rejected");
    check(silent == 0, "every rejection carries an error message");
    check(mutated == 0, "the target document is untouched by every failed load");

    // The same guarantee for the other ways a file goes wrong. Each corrupt
    // file is a real one with one thing changed, so the check is that the
    // loader rejects THAT thing rather than tripping over something else.
    int patched = 0;
    auto corrupt = [&](const std::string& src, const std::string& needle, const std::string& with) {
      const auto i = src.find(needle);
      if (i == std::string::npos) return src;      // leaves the file valid, and the count below notices
      patched++;
      return std::string(src).replace(i, needle.size(), with);
    };
    const std::string solid = readAll(solidPath);

    struct Bad { const char* what; std::string text; };
    const Bad bad[] = {
      {"empty file",                  ""},
      {"not JSON at all",             "this is not a cad file\n"},
      {"JSON but not a document",     "[1, 2, 3]\n"},
      {"another program's JSON",      "{\"format\": \"something-else\", \"version\": 1}\n"},
      {"unterminated string",         good.substr(0, good.find("\"format\"") + 4)},
      {"unknown feature kind",        corrupt(good,  "\"kind\": \"Pad\"", "\"kind\": \"Lathe\"")},
      {"a seed that is not a number", corrupt(solid, "\"seed\": \"",      "\"seed\": \"x")},
      {"an entity id out of sequence",corrupt(good,  "{\"id\": 3, \"type\":", "{\"id\": 9, \"type\":")},
      {"a constraint on no entity",   corrupt(good,  "\"operands\": [1, 2]", "\"operands\": [1, 77]")},
      {"a parameter with no value",   corrupt(good,  "\"value\": 12,",    "\"value\": null,")},
    };
    check(patched == 5, "every corruption actually landed in the file it was aimed at");

    int rejected = 0, held = 0;
    for (const auto& b : bad) {
      const std::filesystem::path t = dir / "bad.fcad";
      writeAll(t, b.text);
      auto r = loadDocument(t.string(), target);
      if (!r.ok && !r.error.empty()) rejected++;
      else std::printf("    (accepted \"%s\")\n", b.what);
      if (target.features().size() == nf0 && std::fabs(vol(target.body().shape()) - v0) < 1e-9) held++;
    }
    check(rejected == int(std::size(bad)), "malformed files are rejected with a message");
    check(held == int(std::size(bad)), "the target document survives every malformed file");

    auto missing = loadDocument((dir / "nothing-here.fcad").string(), target);
    check(!missing.ok && !missing.error.empty(), "a missing file fails with a message");
    check(target.features().size() == nf0, "and leaves the document alone");
  }

  // --- a file from the future is refused, not guessed at -------------------
  {
    std::string good = readAll(sketchPath);
    const auto at = good.find("\"version\": 1");
    check(at != std::string::npos, "the version field is where it is expected");

    Document target;
    loadDocument(solidPath.string(), target);
    const std::size_t nf0 = target.features().size();

    std::string future = good;
    future.replace(at, std::string("\"version\": 1").size(), "\"version\": 2");
    const std::filesystem::path p = dir / "future.fcad";
    writeAll(p, future);
    auto r = loadDocument(p.string(), target);
    check(!r.ok, "a file one version ahead is refused");
    check(r.error.find("version") != std::string::npos,
          "and says so in terms of the version, not a parse error");
    check(r.version == 2, "the refusal reports which version it saw");
    check(target.features().size() == nf0, "the document is untouched by a refused version");

    std::string old = good;
    old.replace(at, std::string("\"version\": 1").size(), "\"version\": 0");
    writeAll(p, old);
    check(!loadDocument(p.string(), target).ok, "version 0 is refused too");
  }

  std::filesystem::remove_all(dir, ec);
  // --- every feature kind must round-trip ---------------------------------
  //
  // This exists because it did not. The reader's switch stopped at Pad, so a
  // document containing a fillet SAVED successfully and FAILED to load --
  // silent data loss. A kind without a case here fails the id-continuity
  // check with a confusing message, so cover them all explicitly.
  {
    auto roundTrip = [&](const char* what, Document& d) {
      const std::string p = tmpFile(std::string("facecad_rt_") + what + ".fcad");
      const double v0 = volumeOf(d);
      const std::size_t n0 = d.body().faceCount();
      IoResult sr = saveDocument(d, p);
      check(sr.ok, std::string(what) + ": saves");
      Document back;
      IoResult lr = loadDocument(p, back);
      check(lr.ok, std::string(what) + ": loads" +
                   (lr.ok ? "" : " -- " + lr.error));
      if (!lr.ok) return;
      check(std::fabs(volumeOf(back) - v0) < 1e-6, std::string(what) + ": volume matches");
      check(back.body().faceCount() == n0, std::string(what) + ": face count matches");
    };

    { Document d; d.addBox(40,30,20); d.recompute();
      ElementKey e;
      for (const auto& k : d.body().keys()) if (k.kind == Kind::Edge) { e = k; break; }
      d.addFilletByKeys({e}, 2.0, true); d.transact("f", []{});
      roundTrip("fillet", d); }

    { Document d; d.addBox(40,30,20); d.recompute();
      ElementKey e;
      for (const auto& k : d.body().keys()) if (k.kind == Kind::Edge) { e = k; break; }
      d.addChamfer({e}, 2.0, true); d.transact("c", []{});
      roundTrip("chamfer", d); }

    // Saved while rolled back to before the fillet, the fillet still knows
    // which box its edge is on: deleting the box takes it along.
    { Document d; d.addBox(40,30,20); d.recompute();
      const FeatureId box = d.features().front().id;
      ElementKey e;
      for (const auto& k : d.body().keys()) if (k.kind == Kind::Edge) { e = k; break; }
      d.addFilletByKeys({e}, 2.0, true); d.transact("f", []{});
      d.addBox(5,5,5, gp_Pnt(200,0,0)); d.transact("b", []{});
      d.transact("roll", [&]{ d.setMarker(1); });
      const std::string p = tmpFile("facecad_rt_rolledback.fcad");
      const IoResult sr = saveDocument(d, p);
      check(sr.ok, "rolled back: saves" + (sr.ok ? std::string() : " -- " + sr.error));
      Document back;
      const IoResult lr = loadDocument(p, back);
      check(lr.ok && back.marker() == 1 && std::fabs(volumeOf(back) - 24000) < 1e-6, "rolled back: loads as it was saved" + (lr.ok ? std::string() : " -- " + lr.error));
      std::string why;
      check(sameDocument(d, back, why), "rolled back: round-trips" + (why.empty() ? "" : ": " + why));
      const auto del = back.transact("delete", [&]{ back.removeFeature(box, true); });
      check(del.ok && back.features().size() == 1, "rolled back: deleting the box takes the fillet on its edge with it (" + del.error + ")"); }

    { Document d; d.addBox(10,10,10);
      d.addLinearPattern(gp_Dir(1,0,0), 25.0, 3); d.transact("lp", []{});
      roundTrip("linear-pattern", d); }

    { Document d; d.addBox(6,6,20, gp_Pnt(30,-3,0));
      d.addCircularPattern(gp_Pnt(0,0,0), gp_Dir(0,0,1), 4, 6.283185307179586);
      d.transact("cp", []{});
      roundTrip("circular-pattern", d); }

    { Document d; d.addBox(20,30,10, gp_Pnt(5,0,0));
      d.addMirror(gp_Pnt(0,0,0), gp_Dir(1,0,0)); d.transact("m", []{});
      roundTrip("mirror", d); }

    { Document d; d.addBox(40,30,20); d.recompute();
      ElementKey top;
      for (const auto& k : d.body().keys())
        if (k.kind == Kind::Face && k.prov == Provenance::Primitive &&
            k.seed == std::uint64_t(BoxFace::ZMax)) { top = k; break; }
      d.addShell({top}, -2.0); d.transact("s", []{});
      roundTrip("shell", d); }

    { Document d;
      FeatureId sk = d.addSketch();
      auto* s = d.sketchOf(sk);
      std::vector<sketch::EntityId> L = { s->addLine(15,0,25,0), s->addLine(25,0,25,20),
                                          s->addLine(25,20,15,20), s->addLine(15,20,15,0) };
      for (int i = 0; i < 4; ++i)
        s->constrain(sketch::ConstraintType::Coincident, {L[i], L[(i+1)%4]}, {1,0});
      s->solve();
      d.addRevolve(sk, gp_Pnt(0,0,0), gp_Dir(0,1,0), 6.283185307179586, 0);
      d.transact("rv", []{});
      roundTrip("revolve", d); }
  }

  // --- the sketch plane round-trips ---------------------------------------
  //
  // Also previously missing: a sketch on a non-XY plane came back on XY,
  // silently relocating the solid.
  {
    Document d;
    FeatureId sk = d.addSketch();
    d.setSketchPlane(sk, gp_Pnt(0,0,100), gp_Dir(0,1,0), gp_Dir(1,0,0));
    auto* s = d.sketchOf(sk);
    std::vector<sketch::EntityId> L = { s->addLine(0,0,20,0), s->addLine(20,0,20,10),
                                        s->addLine(20,10,0,10), s->addLine(0,10,0,0) };
    for (int i = 0; i < 4; ++i)
      s->constrain(sketch::ConstraintType::Coincident, {L[i], L[(i+1)%4]}, {1,0});
    s->solve();
    d.addPad(sk, 5.0, 0);
    auto rep = d.transact("pad on XZ", []{});
    check(rep.ok, "a sketch on XZ pads before saving");

    IoResult sr = saveDocument(d, tmpFile("facecad_rt_plane.fcad"));
    check(sr.ok, "the plane-placed document saves");
    Document back;
    IoResult lr = loadDocument(tmpFile("facecad_rt_plane.fcad"), back);
    check(lr.ok, std::string("it loads") + (lr.ok ? "" : " -- " + lr.error));
    if (lr.ok) {
      const gp_Pln pl = back.sketchPlane(sk);
      check(std::fabs(pl.Location().Z() - 100.0) < 1e-9,
            "the sketch plane came back at z=100, not the origin");
      check(std::fabs(pl.Axis().Direction().Y() - 1.0) < 1e-9,
            "the sketch plane normal came back as +Y");
      check(std::fabs(volumeOf(back) - volumeOf(d)) < 1e-6,
            "and the solid is in the same place");
    }
  }

    // --- an ellipse survives the round trip EXACTLY -------------------------
  //
  // Written as the solver's own five parameters rather than as a friendlier
  // (centre, major, minor, angle) form: the major radius is derived from a
  // focal distance, and that conversion is not exact in both directions. A
  // file that does not reload bit-for-bit is not a file format.
  {
    Document d;
    const FeatureId sk = d.addSketch();
    auto* s2 = d.sketchOf(sk);
    const auto el = s2->addEllipse(3.25, -7.5, 21.125, -7.5, 9.75);
    s2->solve();
    double cx, cy, rMaj, rMin, ang;
    s2->ellipseOf(el, cx, cy, rMaj, rMin, ang);

    // The suite removes its scratch directory before this point, so recreate
    // it rather than depending on the order blocks happen to run in.
    std::filesystem::create_directories(dir);
    const std::filesystem::path path = dir / "ellipse.fcad";
    auto sv = saveDocument(d, path.string());
    check(sv.ok, std::string("a document with an ellipse saves") +
                     (sv.ok ? "" : ": " + sv.error));
    Document back;
    auto r = loadDocument(path.string(), back);
    check(r.ok, std::string("and loads") + (r.ok ? "" : ": " + r.error));
    auto* s3 = back.sketchOf(sk);
    check(s3 != nullptr, "the sketch came back");
    if (s3) {
      double bx, by, bMaj, bMin, bAng;
      check(s3->ellipseOf(el, bx, by, bMaj, bMin, bAng),
            "and the ellipse with it");
      check(std::fabs(bx - cx) < 1e-12 && std::fabs(by - cy) < 1e-12,
            "its centre is bit-identical");
      check(std::fabs(bMaj - rMaj) < 1e-12 && std::fabs(bMin - rMin) < 1e-12,
            "and so are both radii (" + std::to_string(bMaj) + "/" +
            std::to_string(bMin) + " vs " + std::to_string(rMaj) + "/" +
            std::to_string(rMin) + ")");
    }
  }

  // --- files that used to save and not open ---------------------------------------------
  {
    std::filesystem::create_directories(dir);
    auto valueOf = [](const Document& d, const char* n) {
      for (const auto& q : d.userParameters()) if (q.name == n) return q.value;
      return std::nan("");
    };
    // A parameter that refers to one further down the list.
    Document a;
    a.setUserParameter("a", "1"); a.setUserParameter("b", "2"); a.setUserParameter("a", "b * 2");
    a.recompute();
    const std::string pa = (dir / "forward.fcad").string();
    Document a2;
    const auto ra = saveDocument(a, pa).ok ? loadDocument(pa, a2) : IoResult();
    check(ra.ok && std::fabs(valueOf(a2, "a") - 4) < 1e-12, "a parameter that refers to a later one opens again" + (ra.ok ? std::string() : ": " + ra.error));

    // An inch design: bare numbers in its parameters are inches when it opens too.
    Document b;
    b.transact("units", [&] { b.setProp("units", "in"); });
    b.setUserParameter("x", "3"); b.setUserParameter("y", "sqrt(5^2 - x^2)");
    b.recompute();
    const std::string pb = (dir / "inches.fcad").string();
    Document b2;
    const auto rb = saveDocument(b, pb).ok ? loadDocument(pb, b2) : IoResult();
    check(rb.ok && std::fabs(valueOf(b2, "y") - 4 * 25.4) < 1e-9, "an inch design's parameters are worked out in inches on opening" + (rb.ok ? std::string() : ": " + rb.error));

    // Saved and opened under a locale that writes 10,5.
    const std::string before = std::setlocale(LC_NUMERIC, nullptr);
    const char* comma = std::setlocale(LC_NUMERIC, "de_DE.UTF-8");
    if (!comma) comma = std::setlocale(LC_NUMERIC, "fr_FR.UTF-8");
    if (comma) {
      Document c;
      c.transact("box", [&] { c.addBox(10.5, 20.25, 0.125); });
      const std::string pc = (dir / "comma.fcad").string();
      const auto sc = saveDocument(c, pc);
      Document c2;
      const auto rc = sc.ok ? loadDocument(pc, c2) : sc;
      double v = 0;
      const bool reads = sketch::isPlainNumber("10.5", v) && std::fabs(v - 10.5) < 1e-12;
      std::setlocale(LC_NUMERIC, before.c_str());
      std::ifstream in(pc);
      const std::string text((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
      check(rc.ok && text.find("10,5") == std::string::npos && text.find("10.5") != std::string::npos && std::fabs(c2.body().volume() - 10.5 * 20.25 * 0.125) < 1e-9,
            "a design saved under a decimal-comma locale is written with points and opens" + (rc.ok ? std::string() : ": " + rc.error));
      check(reads, "and an expression's 10.5 is ten and a half there too");
    } else {
      std::setlocale(LC_NUMERIC, before.c_str());
      std::printf("  (no decimal-comma locale installed: that check is skipped)\n");
    }

    // A damaged file is refused, not thrown at the caller.
    Document z;
    z.transact("box", [&] { z.addBox(10, 10, 10); });
    FeatureId zs = 0;
    z.transact("sketch", [&] { zs = z.addSketch(); z.sketchOf(zs)->addCircle(0, 0, 3); });
    const std::string pz = (dir / "zero.fcad").string();
    saveDocument(z, pz);
    std::string text;
    { std::ifstream in(pz); text.assign((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>()); }
    const std::string good = "\"planeNormal\": [0, 0, 1]";
    const std::size_t at = text.find(good);
    bool threw = false;
    IoResult rz;
    if (at != std::string::npos) {
      text.replace(at, good.size(), "\"planeNormal\": [0, 0, 0]");
      { std::ofstream o(pz); o << text; }
      Document z2;
      try { rz = loadDocument(pz, z2); } catch (...) { threw = true; }
    }
    check(at != std::string::npos && !threw && !rz.ok && !rz.error.empty(), "a file with a direction of no length is refused with a reason (" + rz.error + ")");
  }

  {
    // A blind hole on a face has a drill point, and keeps it through a save.
    Document h;
    h.transact("box", [&] { h.addBox(40, 30, 20); });
    ElementKey top;
    for (const auto& k : h.body().keys()) {
      if (k.kind != Kind::Face) continue;
      const Resolved r = h.body().resolve(k);
      if (r.shapes.empty()) continue;
      GProp_GProps g;
      BRepGProp::SurfaceProperties(r.one(), g);
      if (g.CentreOfMass().Distance(gp_Pnt(20, 15, 20)) < 1e-6) top = k;
    }
    h.transact("hole", [&] { h.addHole(top, Document::HoleType(0), 6, 10, 0, 0, 0, 0.5, 0.5, 118 * M_PI / 180); });
    const double point = M_PI * 9 * (3 / std::tan(59 * M_PI / 180)) / 3;
    const double removed = 24000 - h.body().volume();
    check(std::fabs(removed - (M_PI * 90 + point)) < 1e-3,
          "a 6 mm hole 10 deep with a 118 degree point removes the bore and the cone (" + std::to_string(removed) + ")");
    const std::string ph = (dir / "hole-tip.fcad").string();
    Document h2;
    const auto rh = saveDocument(h, ph).ok ? loadDocument(ph, h2) : IoResult();
    check(rh.ok && std::fabs(h2.body().volume() - h.body().volume()) < 1e-9,
          "and is the same hole when the file is opened" + (rh.ok ? std::string() : ": " + rh.error));
    Document flat;
    flat.transact("box", [&] { flat.addBox(40, 30, 20); });
    flat.transact("hole", [&] { flat.addHole(top, Document::HoleType(0), 6, 10, 0, 0, 0); });
    check(std::fabs(24000 - flat.body().volume() - M_PI * 90) < 1e-6, "without a point angle the bottom is flat");
  }

  // --- designs from before mesh bodies ------------------------------------------
  //
  // A kind is written by its name, and the names are a table in the order of
  // the enum: a kind put in anywhere but at the end hands every kind after it
  // the name of another. The places of the kinds that were there are pinned
  // here, one from every line of the table.
  {
    const bool unmoved =
        int(FeatureKind::Box) == 0 && int(FeatureKind::Pad) == 7 && int(FeatureKind::Chamfer) == 9 &&
        int(FeatureKind::Shell) == 15 && int(FeatureKind::Move) == 16 && int(FeatureKind::Wedge) == 20 &&
        int(FeatureKind::Intersect) == 25 && int(FeatureKind::Pipe) == 28 && int(FeatureKind::Hole) == 32 &&
        int(FeatureKind::Import) == 33 && int(FeatureKind::SplitFace) == 38 && int(FeatureKind::Thread) == 42 &&
        int(FeatureKind::Form) == 46 && int(FeatureKind::Part) == 47 && int(FeatureKind::Fit) == 48 &&
        int(FeatureKind::Mesh) == 49;
    check(unmoved, "the kinds there were are where they were; Mesh is the last");

    // A design as it was saved on 6 October 2026, to the letter.
    const std::string old =
        "{\n  \"format\": \"facecad\",\n  \"version\": 1,\n  \"marker\": 0,\n  \"nextId\": 112,\n"
        "  \"props\": {\n    \"body.111\": \"Body1\"\n  },\n  \"features\": [\n    {\n      \"id\": 111,\n"
        "      \"kind\": \"Box\",\n      \"name\": \"Box111\",\n      \"suppressed\": false,\n"
        "      \"axisOrigin\": [0, 0, 0],\n      \"axisDir\": [0, 0, 1],\n      \"planeOrigin\": [0, 0, 0],\n"
        "      \"planeNormal\": [0, 0, 1],\n      \"planeXDir\": [1, 0, 0],\n      \"hasPlaneFace\": false,\n"
        "      \"profiles\": [],\n      \"params\": [\n        {\"name\": \"dx\", \"value\": 10, \"expression\": \"\"},\n"
        "        {\"name\": \"dy\", \"value\": 20, \"expression\": \"\"},\n        {\"name\": \"dz\", \"value\": 30, \"expression\": \"\"},\n"
        "        {\"name\": \"x\", \"value\": 0, \"expression\": \"\"},\n        {\"name\": \"y\", \"value\": 0, \"expression\": \"\"},\n"
        "        {\"name\": \"z\", \"value\": 0, \"expression\": \"\"}\n      ],\n      \"refs\": []\n    }\n  ]\n}\n";
    const std::string po = tmpFile("facecad_rt_before-mesh.fcad");
    writeAll(po, old);
    Document was;
    const IoResult lo = loadDocument(po, was);
    check(lo.ok && was.features().size() == 1 && was.features().front().kind == FeatureKind::Box &&
              std::fabs(was.body().volume() - 6000) < 1e-9 && was.body().meshes().empty(),
          "a design saved before there were mesh bodies opens as it was" + (lo.ok ? std::string() : ": " + lo.error));
    check(saveDocument(was, po).ok && readAll(po) == old, "and is saved again to the same letters");
  }

  // --- a mesh body is in the file, not beside it --------------------------------
  {
    Document d;
    FeatureId box = 0, mesh = 0;
    d.transact("box", [&] { box = d.addBox(40, 30, 20); });
    d.transact("mesh", [&] { mesh = d.addMesh("tessellate", {{"bodies", std::to_string(box)}}, {{"deviation", 0.1}, {"angle", 0.5}, {"keep", 0}}); });
    const std::string kept = meshToText(*d.body().meshes().at(mesh).mesh);
    FeatureId file = 0;
    d.transact("file", [&] {
      file = d.addMesh("file", {{"mesh", kept}, {"source", "/nowhere/box \"one\".stl"}}, {{"unit", 25.4}, {"flip", 1}, {"centre", 0}, {"ground", 1}});
    });
    d.transact("cut", [&] {
      const FeatureId cut = d.addMesh("cut", {{"target", std::to_string(file)}}, {{"offset", 100}, {"keep", 2}, {"cap", 1}});
      d.feature(cut)->planeNormal = gp_Dir(1, 0, 0);
    });
    d.transact("name", [&] { d.setBodyName(file, "Scan"); });
    const std::string pm = tmpFile("facecad_rt_mesh.fcad");
    const IoResult sm = saveDocument(d, pm);
    Document e;
    const IoResult lm = sm.ok ? loadDocument(pm, e) : IoResult();
    check(sm.ok && lm.ok, "a design with mesh bodies saves and opens" + (lm.ok ? std::string() : ": " + sm.error + lm.error));
    std::string why;
    check(lm.ok && sameDocument(d, e, why), "every step of it round-trips" + (why.empty() ? "" : ": " + why));
    bool same = lm.ok && d.body().meshes().size() == 3 && e.body().meshes().size() == 3;
    if (same)
      for (const auto& [id, part] : d.body().meshes()) {
        const auto at = e.body().meshes().find(id);
        same = same && at != e.body().meshes().end() && at->second.mesh->v.size() == part.mesh->v.size() && at->second.mesh->t == part.mesh->t &&
               at->second.mesh->group == part.mesh->group;
        for (std::size_t i = 0; same && i < part.mesh->v.size(); ++i) same = at->second.mesh->v[i].IsEqual(part.mesh->v[i], 0);
      }
    check(same, "each mesh body the same: every point to the last digit, every face, every face group");
    std::string named;
    for (const auto& b : e.bodies()) if (b.id == file) named = b.name;
    check(named == "Scan", "and its name");
    const std::string pm2 = tmpFile("facecad_rt_mesh2.fcad");
    check(lm.ok && saveDocument(e, pm2).ok && readAll(pm2) == readAll(pm), "save -> open -> save is the same file");
  }

  // --- any design named on the command line opens --------------------------------
  for (int i = 1; i < argc; ++i) {
    Document given;
    IoResult r;
    bool threw = false;
    try { r = loadDocument(argv[i], given); } catch (...) { threw = true; }
    check(r.ok && !threw, std::string(argv[i]) + " opens (" + std::to_string(given.features().size()) + " steps)" + (r.ok ? "" : ": " + r.error));
  }

std::printf("\n%s (%d failure%s)\n", failures ? "FAILED" : "PASSED",
              failures, failures==1?"":"s");
  return failures ? 1 : 0;
}
