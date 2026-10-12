// Parts and fits: placement as a layer over the model, not history.
//
// What is checked is what a person would see. A fit moves a part and leaves
// the model exactly as it was built; switched off, rolled back before, or
// looked at "as modelled", the part is where it was modelled; a fit's motion
// is a number that can be typed, stops at its limits, and rebuilds nothing;
// all of it comes back from a file; and a reference that is gone is said,
// never an error that refuses the edit.
#include "Document.hpp"
#include "Parts.hpp"
#include "Serialize.hpp"

#include <BRepBndLib.hxx>
#include <BRepGProp.hxx>
#include <Bnd_Box.hxx>
#include <GProp_GProps.hxx>
#include <TopExp_Explorer.hxx>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <string>
#include <vector>

using namespace fc;

static int failures = 0;
static void check(bool ok, const std::string& what) {
  std::printf("  %-74s %s\n", what.c_str(), ok ? "ok" : "FAIL");
  if (!ok) failures++;
}

static bool isAt(const gp_Pnt& p, double x, double y, double z, double tol = 1e-6) {
  return p.Distance(gp_Pnt(x, y, z)) <= tol;
}
static std::string said(const gp_Pnt& p) {
  return "(" + std::to_string(p.X()) + ", " + std::to_string(p.Y()) + ", " + std::to_string(p.Z()) + ")";
}
static double volumeOf(const Document& d) {
  if (d.body().isNull()) return 0;
  GProp_GProps g;
  BRepGProp::VolumeProperties(d.body().shape(), g);
  return g.Mass();
}
// The model's own box: where its geometry is, whatever the fits say.
static bool modelSpans(const Document& d, double x0, double x1, double z1) {
  if (d.body().isNull()) return false;
  Bnd_Box box;
  BRepBndLib::AddOptimal(d.body().shape(), box, Standard_False, Standard_False);
  if (box.IsVoid()) return false;
  return std::fabs(box.CornerMin().X() - x0) < 1e-6 && std::fabs(box.CornerMax().X() - x1) < 1e-6 &&
         std::fabs(box.CornerMax().Z() - z1) < 1e-6;
}
// The body whose box begins at this X.
static FeatureId bodyFrom(const Document& d, double x0) {
  for (const auto& b : d.bodies()) {
    Bnd_Box box;
    BRepBndLib::AddOptimal(b.shape, box, Standard_False, Standard_False);
    if (!box.IsVoid() && std::fabs(box.CornerMin().X() - x0) < 1e-6) return b.id;
  }
  return 0;
}
// The middle of the flat face that has its middle here, as a reference that
// remembers the face.
static bool faceFrame(const Document& d, double x, double y, double z, parts::Frame& out) {
  for (TopExp_Explorer ex(d.body().shape(), TopAbs_FACE); ex.More(); ex.Next()) {
    parts::Frame f;
    if (!parts::frameAt(d.body(), ex.Current(), gp_Pnt(x, y, z), f)) continue;
    if (f.from != parts::Frame::From::FaceMiddle || f.origin.Distance(gp_Pnt(x, y, z)) > 1e-6) continue;
    out = f;
    return f.keyed;
  }
  return false;
}
// Where a point of a body is shown.
static gp_Pnt shown(const Document& d, FeatureId body, double x, double y, double z, bool assembled = true) {
  return gp_Pnt(x, y, z).Transformed(d.bodyPlacement(body, assembled));
}
static bool unmoved(const Document& d, FeatureId body, bool assembled = true) {
  return isAt(shown(d, body, 55, 5, 0, assembled), 55, 5, 0) && isAt(shown(d, body, 60, 5, 10, assembled), 60, 5, 10);
}
static const Document::FitInfo* fitOf(const std::vector<Document::FitInfo>& all, FeatureId id) {
  for (const auto& f : all)
    if (f.id == id) return &f;
  return nullptr;
}

int main() {
  std::printf("parts and fits\n");

  // A base 20 x 20 x 20 at the origin and a block 10 x 10 x 10 standing 50
  // away along X: two bodies.
  Document d;
  d.transact("base", [&] { d.addBoxAt(0, 0, 0, 20, 20, 20, 0); });
  d.transact("block", [&] { d.addBoxAt(50, 0, 0, 10, 10, 10, 0); });
  const FeatureId baseBody = bodyFrom(d, 0), blockBody = bodyFrom(d, 50);
  check(d.bodies().size() == 2 && baseBody != 0 && blockBody != 0 && baseBody != blockBody, "two bodies to make parts of");
  const double volume = volumeOf(d);
  const std::size_t faces = d.body().faceCount();
  const std::size_t modelSteps = d.features().size();

  std::printf("\n-- parts\n");
  FeatureId base = 0, block = 0;
  std::string why;
  const RecomputeReport made = d.transact("parts", [&] {
    base = d.addPart("Base", {baseBody}, &why);
    block = d.addPart("Block", {blockBody}, &why);
  });
  check(made.ok && base != 0 && block != 0 && d.parts().size() == 2, "a part is a named set of bodies, and a step " + why);
  check(d.partOf(baseBody) == base && d.partOf(blockBody) == block && d.partOf(999999) == 0,
        "each body knows its part; a body in none is in the world");
  {
    const auto all = d.parts();
    check(all.size() == 2 && all[0].name == "Base" && all[0].on && all[0].bodies == std::vector<FeatureId>{baseBody} &&
              all[1].name == "Block" && all[1].note.empty(),
          "the parts are listed with their names and bodies");
  }
  why.clear();
  check(d.addPart("Again", {blockBody}, &why) == 0 && !why.empty() && d.parts().size() == 2,
        "a body already in a part is refused for another: " + why);
  check(d.lastRebuiltFrom() >= modelSteps && std::fabs(volumeOf(d) - volume) < 1e-9 && d.body().faceCount() == faces,
        "making parts built no modelling step again and changed nothing in the model");
  check(unmoved(d, blockBody) && d.fitsOk(), "with no fit, every part is where it was modelled");

  std::printf("\n-- a fit: the block set on the base, face to face\n");
  parts::Frame onBase, onBlock;
  const bool picked = faceFrame(d, 10, 10, 20, onBase) && faceFrame(d, 55, 5, 0, onBlock);
  check(picked, "the top of the base and the underside of the block are picked, and remembered by face");
  check(d.addFit(base, onBase, base, onBlock, Document::FitMotion::Fixed) == 0 &&
            d.addFit(base, onBase, 999999, onBlock, Document::FitMotion::Fixed) == 0,
        "a fit of a part to itself, or to what is not a part, is refused");
  FeatureId fit = 0;
  const RecomputeReport fitted =
      d.transact("fit", [&] { fit = d.addFit(base, onBase, block, onBlock, Document::FitMotion::Fixed, true); });
  check(fitted.ok && fit != 0 && d.fits().size() == 1, "a fit is a step in the timeline");
  check(isAt(shown(d, blockBody, 55, 5, 0), 10, 10, 20) && isAt(shown(d, blockBody, 55, 5, 10), 10, 10, 30),
        "the block stands on the middle of the base's top " + said(shown(d, blockBody, 55, 5, 0)));
  check(isAt(shown(d, baseBody, 3, 4, 5), 3, 4, 5), "the base, earlier in the timeline, has not moved");
  check(std::fabs(volumeOf(d) - volume) < 1e-9 && d.body().faceCount() == faces && modelSpans(d, 0, 60, 20) &&
            bodyFrom(d, 50) == blockBody,
        "the model is untouched: the block's geometry is still 50 along X");
  check(d.lastRebuiltFrom() >= modelSteps, "and no modelling step was built again for it");
  {
    const auto all = d.fits();
    const Document::FitInfo* f = fitOf(all, fit);
    check(f && f->on && f->placed && f->note.empty() && f->a == base && f->b == block && f->flip &&
              f->motion == Document::FitMotion::Fixed && d.fitsOk(),
          "the fit is listed: on, placed, nothing to say");
    const Feature* step = d.feature(fit);
    check(step && step->kind == FeatureKind::Fit && step->error.empty() && step->refs.size() == 2,
          "it carries its two references as a step's refs");
  }
  {
    std::string no;
    const auto gone = d.removedWith(block);
    check(!d.moveFeature(fit, 0, &no) && !no.empty() && std::find(gone.begin(), gone.end(), fit) != gone.end(),
          "it stays after what it stands on, and goes with its part: " + no);
  }

  std::printf("\n-- as modelled: the switch, the fit off, the marker before it\n");
  check(unmoved(d, blockBody, false) && d.placements(false).empty() && !d.placements(true).empty(),
        "as modelled, the block is where it was built; assembled, it is not");
  check(d.assembled(), "a design is shown assembled unless said otherwise");
  d.setAssembled(false);
  check(!d.assembled() && d.placements().empty() && d.lastRebuiltFrom() >= modelSteps, "the switch, off: as modelled, nothing rebuilt");
  d.undo();
  check(d.assembled() && isAt(shown(d, blockBody, 55, 5, 0, d.assembled()), 10, 10, 20), "and undone, assembled again");

  const RecomputeReport off = d.transact("off", [&] { d.feature(fit)->suppressed = true; });
  {
    const auto all = d.fits();
    const Document::FitInfo* f = fitOf(all, fit);
    check(off.ok && unmoved(d, blockBody) && f && !f->on && !f->placed, "the fit switched off: the block is where it was modelled");
    check(d.lastRebuiltFrom() == d.features().size(), "switching it off built nothing again");
  }
  const RecomputeReport on = d.transact("on", [&] { d.feature(fit)->suppressed = false; });
  check(on.ok && isAt(shown(d, blockBody, 55, 5, 0), 10, 10, 20), "switched on again, it is back on the base");

  d.setMarker(d.indexOf(fit));
  RecomputeReport rolled = d.recompute();
  {
    const auto all = d.fits();
    const Document::FitInfo* f = fitOf(all, fit);
    check(rolled.ok && unmoved(d, blockBody) && f && !f->on && d.partOf(blockBody) == block,
          "rolled back before the fit: the parts are there, where they were modelled");
  }
  d.setMarker(0);
  rolled = d.recompute();
  check(rolled.ok && isAt(shown(d, blockBody, 55, 5, 0), 10, 10, 20), "rolled forward again: fitted");

  std::printf("\n-- motion: a number that can be typed\n");
  const RecomputeReport turning = d.setFitMotion(fit, Document::FitMotion::Turn);
  // A point of the block 5 from the axis the fit turns about.
  const gp_Pnt axis(10, 10, 20), before = shown(d, blockBody, 60, 5, 0);
  check(turning.ok && isAt(shown(d, blockBody, 55, 5, 0), 10, 10, 20) && std::fabs(before.Distance(axis) - 5) < 1e-6 &&
            std::fabs(before.Z() - 20) < 1e-6,
        "allowed to turn, and not yet turned, it stands as before");
  RecomputeReport moved = d.setFitValue(fit, 0, M_PI / 2);
  gp_Pnt after = shown(d, blockBody, 60, 5, 0);
  check(moved.ok && isAt(shown(d, blockBody, 55, 5, 0), 10, 10, 20) && std::fabs(after.Distance(axis) - 5) < 1e-6 &&
            std::fabs(after.Z() - 20) < 1e-6 && std::fabs(gp_Vec(axis, before).Dot(gp_Vec(axis, after))) < 1e-6,
        "turned a quarter: a point 5 from the axis has gone a quarter round it " + said(after));
  check(d.lastRebuiltFrom() == d.features().size() && std::fabs(volumeOf(d) - volume) < 1e-9 && modelSpans(d, 0, 60, 20),
        "typing the value built nothing again, and the model is as it was");
  check(!d.setFitValue(fit, 0, std::nan("")).ok && !d.setFitValue(fit, 2, 1.0).ok && !d.setFitValue(block, 0, 1.0).ok,
        "what is not a number, not a motion of the fit, or not a fit, is refused");

  moved = d.setFitLimits(fit, 0, false, 0, true, M_PI / 4);
  after = shown(d, blockBody, 60, 5, 0);
  {
    const auto all = d.fits();
    const Document::FitInfo* f = fitOf(all, fit);
    check(moved.ok && f && f->hasMax[0] && std::fabs(f->value[0] - M_PI / 2) < 1e-12 && std::fabs(f->used[0] - M_PI / 4) < 1e-12 &&
              f->held[0] && f->placed,
          "limited to an eighth of a turn: asked a quarter, held at an eighth, and said");
    check(std::fabs(gp_Vec(axis, before).Dot(gp_Vec(axis, after)) - 25 * std::cos(M_PI / 4)) < 1e-6,
          "and the block stands an eighth round, no further");
  }
  // While a value is dragged: a preview, which is not a step to undo.
  d.beginPreview([&] { d.setFitValue(fit, 0, 0.1); });
  {
    const auto all = d.fits();
    const Document::FitInfo* f = fitOf(all, fit);
    check(d.previewing() && f && std::fabs(f->used[0] - 0.1) < 1e-12, "a value being dragged is shown as a preview");
  }
  d.endPreview();
  {
    const auto all = d.fits();
    const Document::FitInfo* f = fitOf(all, fit);
    check(f && std::fabs(f->used[0] - M_PI / 4) < 1e-12 && std::fabs(f->value[0] - M_PI / 2) < 1e-12,
          "and let go without committing, the fit is as it was");
  }

  std::printf("\n-- clashes\n");
  {
    std::string no;
    check(d.clashes(true, &no).empty() && no.empty(), "standing on the base, the block only touches it: no clash " + no);
    const RecomputeReport sunk = d.transact("sink", [&] { d.feature(fit)->setP("offset", -2); });
    const auto hits = d.clashes(true, &no);
    check(sunk.ok && hits.size() == 1 && std::fabs(hits[0].volume - 200) < 1e-4,
          "set 2 into the base, it overlaps by 10 x 10 x 2" +
              (hits.empty() ? std::string(" (none found)") : " (" + std::to_string(hits[0].volume) + ")"));
    check(d.clashes(false).empty(), "as modelled the two are 30 apart: nothing overlaps");
    check(d.lastRebuiltFrom() == d.features().size(), "and the offset, too, built nothing again");
  }

  std::printf("\n-- through a file\n");
  {
    const auto dir = std::filesystem::temp_directory_path() / "facecad-test-fits";
    std::filesystem::create_directories(dir);
    const std::string path = (dir / "fits.fcad").string();
    const IoResult saved = saveDocument(d, path);
    Document back;
    const IoResult loaded = loadDocument(path, back);
    check(bool(saved) && bool(loaded), "a design with parts and a fit saves and loads " + saved.error + loaded.error);
    const auto partsBack = back.parts();
    const auto fitsBack = back.fits();
    const Document::FitInfo* f = fitOf(fitsBack, fit);
    check(partsBack.size() == 2 && partsBack[0].id == base && partsBack[0].name == "Base" && partsBack[1].id == block &&
              partsBack[1].bodies == std::vector<FeatureId>{blockBody},
          "the parts come back: their ids, names and bodies");
    check(f && f->a == base && f->b == block && f->motion == Document::FitMotion::Turn && f->flip &&
              std::fabs(f->offset + 2) < 1e-12 && std::fabs(f->value[0] - M_PI / 2) < 1e-12 && f->hasMax[0] &&
              std::fabs(f->max[0] - M_PI / 4) < 1e-12 && f->placed && f->held[0],
          "the fit comes back: its parts, motion, offset, value and limit");
    check(shown(back, blockBody, 60, 5, 0).Distance(shown(d, blockBody, 60, 5, 0)) < 1e-9 &&
              isAt(shown(back, blockBody, 55, 5, 0), 10, 10, 18) && unmoved(back, blockBody, false),
          "and the block stands where it stood, over a model that is where it was built");
    std::error_code ignored;
    std::filesystem::remove_all(dir, ignored);
  }

  std::printf("\n-- a reference that is gone\n");
  {
    // The block's own step switched off: its body, and the face the fit was
    // picked on, are no longer there.
    FeatureId blockStep = 0;
    for (const Feature& f : d.features())
      if (f.id == blockBody) blockStep = f.id;
    const RecomputeReport gone = d.transact("no block", [&] { d.feature(blockStep)->suppressed = true; });
    const auto all = d.fits();
    const Document::FitInfo* f = fitOf(all, fit);
    const Feature* step = d.feature(fit);
    check(blockStep != 0 && gone.ok && d.bodies().size() == 1, "the block's step switched off: the edit is accepted");
    check(f && f->on && !f->placed && f->note == "Reference lost" && step && step->error.empty() &&
              step->lastResolve == Confidence::Lost,
          "the fit says its reference is lost; it is not an error" + (f ? ": " + f->note : std::string()));
    const auto partsNow = d.parts();
    check(partsNow.size() == 2 && !partsNow[1].note.empty() && isAt(shown(d, baseBody, 3, 4, 5), 3, 4, 5),
          "its part says a body is gone, and the base stays where it is: " + (partsNow.size() == 2 ? partsNow[1].note : ""));
    const RecomputeReport again = d.transact("block back", [&] { d.feature(blockStep)->suppressed = false; });
    const auto healed = d.fits();
    const Document::FitInfo* h = fitOf(healed, fit);
    check(again.ok && h && h->placed && h->note.empty() && isAt(shown(d, blockBody, 55, 5, 0), 10, 10, 18),
          "switched on again, the fit finds its face and places the block as before");
  }

  std::printf("\n%s\n", failures ? "FAILED" : "all passed");
  return failures ? 1 : 0;
}
