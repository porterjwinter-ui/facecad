// Parts and fits, driven the way a person drives them: the Part and Fit cards,
// the switch, a step turned off, the marker rolled back, a number typed on
// the model, the lamp. What is checked is what would be seen -- where a part
// is SHOWN, that the model under it has not moved, what a click on the moved
// part takes.
#include "SelfTestParts.hpp"

#include "Assist.hpp"
#include "Browser.hpp"
#include "CommandPanel.hpp"
#include "Icons.hpp"
#include "MainWindow.hpp"
#include "Refs.hpp"
#include "Timeline.hpp"
#include "Toolbar.hpp"
#include "Viewport.hpp"

#include "Serialize.hpp"

#include <BRepBndLib.hxx>
#include <BRepGProp.hxx>
#include <Bnd_Box.hxx>
#include <GProp_GProps.hxx>

#include <QAction>
#include <QApplication>
#include <QDir>
#include <QElapsedTimer>
#include <QMouseEvent>
#include <QFile>
#include <QPushButton>
#include <QTreeWidgetItem>

#include <cmath>
#include <cstdio>

namespace {

void pump(int ms = 20) {
  QElapsedTimer t;
  t.start();
  do { QApplication::processEvents(QEventLoop::AllEvents, 5); } while (t.elapsed() < ms);
}

std::string num(double v) { char b[64]; std::snprintf(b, sizeof b, "%.3f", v); return b; }
std::string said(const gp_Pnt& p) { return "(" + num(p.X()) + ", " + num(p.Y()) + ", " + num(p.Z()) + ")"; }

double volumeOf(const fc::Document& d) {
  if (d.body().isNull()) return 0;
  GProp_GProps g;
  BRepGProp::VolumeProperties(d.body().shape(), g);
  return g.Mass();
}
// The model's own box along X, whatever the fits say.
bool modelSpansX(const fc::Document& d, double x0, double x1) {
  if (d.body().isNull()) return false;
  Bnd_Box box;
  BRepBndLib::AddOptimal(d.body().shape(), box, Standard_False, Standard_False);
  return !box.IsVoid() && std::fabs(box.CornerMin().X() - x0) < 1e-6 && std::fabs(box.CornerMax().X() - x1) < 1e-6;
}
fc::FeatureId bodyFrom(const fc::Document& d, double x0) {
  for (const auto& b : d.bodies()) {
    Bnd_Box box;
    BRepBndLib::AddOptimal(b.shape, box, Standard_False, Standard_False);
    if (!box.IsVoid() && std::fabs(box.CornerMin().X() - x0) < 1e-6) return b.id;
  }
  return 0;
}
fc::ElementKey faceAt(const fc::Document& d, const gp_Pnt& c) {
  for (const auto& k : d.body().keys()) {
    if (k.kind != fc::Kind::Face) continue;
    const fc::Resolved r = d.body().resolve(k);
    if (r.conf != fc::Confidence::Exact || r.shapes.empty()) continue;
    GProp_GProps g;
    BRepGProp::SurfaceProperties(r.one(), g);
    if (g.CentreOfMass().Distance(c) < 1e-6) return k;
  }
  return fc::ElementKey();
}
const fc::Document::FitInfo* fitOf(const std::vector<fc::Document::FitInfo>& all, fc::FeatureId id) {
  for (const auto& f : all)
    if (f.id == id) return &f;
  return nullptr;
}

// Two boxes as two bodies: a base 20 x 20 x 20 at the origin, a block
// 10 x 10 x 10 standing 50 away along X.
void twoBoxes(MainWindow& w) {
  fc::Document& doc = w.doc();
  w.newDesign();
  pump(20);
  doc.transact("base", [&] { doc.addBoxAt(0, 0, 0, 20, 20, 20, 0); });
  doc.transact("block", [&] { doc.addBoxAt(50, 0, 0, 10, 10, 10, 0); });
  w.refreshAll();
  w.viewport()->setStandardView(0);
  w.viewport()->fitAll();
  pump(60);
}

// A part of one body, made through the Part card.
fc::FeatureId makePart(MainWindow& w, fc::FeatureId body, const char* name) {
  const std::size_t before = w.doc().parts().size();
  w.runCommand("parts.part");
  w.panel()->setPicks("bodies", {refs::body(body)});
  w.panel()->setText("name", name);
  w.panel()->flush();
  if (w.panel()->previewOk()) w.panel()->accept();
  else w.panel()->cancel();
  pump(30);
  const auto parts = w.doc().parts();
  return parts.size() == before + 1 ? parts.back().id : 0;
}

}  // namespace

void selfTestParts(MainWindow& w, const std::function<void(bool, const std::string&)>& check) {
  fc::Document& doc = w.doc();
  Viewport& vp = *w.viewport();
  CommandPanel& panel = *w.panel();
  const QString dot = QString::fromUtf8(" · ");

  twoBoxes(w);
  const fc::FeatureId baseBody = bodyFrom(doc, 0), blockBody = bodyFrom(doc, 50);
  check(doc.bodies().size() == 2 && baseBody && blockBody && baseBody != blockBody, "two boxes, two bodies");
  const double volume = volumeOf(doc);
  check(!w.assembledPill()->isVisibleTo(&vp) && !w.clashLamp()->isVisible() && w.fitValues().empty(),
        "a design with no fit shows no switch, no lamp and no number");
  check(icons::has("Part") && icons::has("Part Fit") && icons::has("Assembled") &&
            QString(Timeline::iconFor(fc::FeatureKind::Part)) == "Part" && QString(Timeline::iconFor(fc::FeatureKind::Fit)) == "Part Fit",
        "a part and a fit have pictures of their own in the timeline");
  {
    const auto hits = w.findLine("fit");
    const auto parts = w.findLine("part");
    check(!hits.empty() && hits.front().word == "fit" && hits.front().action && hits.front().action->objectName() == "Part Fit" &&
              !parts.empty() && parts.front().word == "part",
          "\"part\" and \"fit\" are words of the command line");
    QAction* a = w.action("Part Fit");
    check(a && a->text() == "Fit" && w.action("Part") && w.action("Assembled"), "on the bar they are Part, Fit and Assembled");
    w.modelBar()->showPage("Parts");
    pump(20);
    check(w.modelBar()->pages().contains("Parts") && w.modelBar()->button("Part") && w.modelBar()->button("Fit") &&
              w.modelBar()->button("Assembled"),
          "on a page of their own, Parts");
  }

  // ---- parts, through the card
  const fc::FeatureId base = makePart(w, baseBody, "Base"), block = makePart(w, blockBody, "Block");
  check(base && block && doc.parts().size() == 2 && doc.parts()[0].name == "Base" && doc.partOf(blockBody) == block,
        "Part: pick a body, name it -- a step that holds it");
  check(std::fabs(volumeOf(doc) - volume) < 1e-9 && !vp.movedShown(), "a part changes nothing in the model, and moves nothing");
  check(w.browser()->item("Parts (2)") && w.browser()->item("Base") && w.browser()->item("Block") &&
            w.browser()->item("Base")->childCount() == 1,
        "the tree lists the parts, each with its bodies under it");
  w.runCommand("parts.part");
  panel.setPicks("bodies", {refs::body(blockBody)});
  panel.flush();
  check(panel.running() && !panel.previewOk() && panel.error().contains("already"),
        "a body already in a part is refused for another (\"" + panel.error().toStdString() + "\")");
  panel.cancel();
  pump(20);

  // ---- a fit, face to face, through the card
  const fc::ElementKey top = faceAt(doc, gp_Pnt(10, 10, 20)), under = faceAt(doc, gp_Pnt(55, 5, 0)),
                       blockTop = faceAt(doc, gp_Pnt(55, 5, 10));
  auto shown = [&](double x, double y, double z) { return gp_Pnt(x, y, z).Transformed(vp.shownPlacement(blockBody)); };
  auto at = [](const gp_Pnt& p, double x, double y, double z) { return p.Distance(gp_Pnt(x, y, z)) < 1e-6; };
  const std::size_t stepsBefore = doc.features().size();
  w.runCommand("parts.fit");
  check(panel.running() && panel.title() == "Fit" && panel.rowShown("motion") && panel.rowShown("offset") && panel.rowShown("angle") &&
            panel.rowShown("flip") && !panel.rowShown("lim") && !panel.rowShown("tmin"),
        "Fit: A, B, Motion, Offset, Angle, Flip -- and no limits for a fit that is fixed");
  panel.setPicks("a", {top});
  panel.setPicks("b", {under});
  panel.flush();
  pump(30);
  check(panel.previewOk() && !vp.hasGhost() && vp.movedShown() && at(shown(55, 5, 0), 10, 10, 20) &&
            doc.features().size() == stepsBefore + 1,
        "its preview is the part itself, standing where the fit would put it " + said(shown(55, 5, 0)));
  check(vp.motionMarks().size() == 1 && vp.motionMarks()[0].kind == 0 && vp.motionMarks()[0].at.Distance(gp_Pnt(10, 10, 20)) < 1e-6 &&
            w.motionFit() != 0,
        "and a lock at its reference: fixed, it will not move");
  panel.accept();
  pump(40);
  check(vp.motionMarks().empty() && w.motionFit() == 0, "the card closed, nothing is drawn of it");
  const fc::FeatureId fit = doc.fits().empty() ? 0 : doc.fits().front().id;
  {
    const auto all = doc.fits();
    const fc::Document::FitInfo* f = fitOf(all, fit);
    check(!panel.running() && f && f->on && f->placed && f->flip && f->a == base && f->b == block && f->motion == fc::Document::FitMotion::Fixed &&
              doc.features().size() == stepsBefore + 1 && !doc.previewing(),
          "accepted, it is one step in the timeline: the block set on the base, face to face");
  }
  check(vp.movedShown() && at(shown(55, 5, 0), 10, 10, 20) && at(shown(55, 5, 10), 10, 10, 30),
        "the block is shown standing on the middle of the base's top " + said(shown(55, 5, 10)));
  check(std::fabs(volumeOf(doc) - volume) < 1e-9 && modelSpansX(doc, 0, 60) && bodyFrom(doc, 50) == blockBody,
        "and the model has not moved: the block's geometry is still 50 along X");
  check(w.assembledPill()->isVisibleTo(&vp) && w.assembledPill()->isChecked() && w.assembledPill()->text() == "Assembled",
        "the switch is on the canvas, and on");
  check(w.browser()->item("Fits (1)") && w.browser()->item("Fit1"), "the tree lists the fit");

  // ---- what the cursor finds on the moved part is the model's
  {
    QPointF on;
    const bool there = vp.screenPointOf(blockTop, on);
    const QPointF where = vp.toScreen(gp_Pnt(10, 10, 30));
    fc::ElementKey got;
    const bool hit = there && vp.pickAt(on.x(), on.y(), got);
    check(there && std::hypot(on.x() - where.x(), on.y() - where.y()) < 3.0, "the block's top is on screen where it is shown, not where it was modelled");
    check(hit && got == blockTop, "the cursor on it finds the block's own top face, by the model's name");
    vp.clickAt(on.x(), on.y());
    pump(30);
    check(vp.selectionCount() == 1 && vp.selectionKey() == blockTop && vp.litFaceCount() >= 1, "a click selects it, and it lights where it stands");
    check(w.sizes().empty(), "a moved part shows no size chips (its sizes are of where it was modelled)");
    fc::ElementKey nothing;
    const QPointF old = vp.toScreen(gp_Pnt(55, 5, 10));
    check(!vp.pickAt(old.x(), old.y(), nothing) || !(nothing == blockTop), "and where it was modelled there is nothing of it to find");
    vp.clearSelection();
    pump(20);
  }

  // ---- the switch, at any time
  w.setAssembled(false);
  pump(30);
  check(!doc.assembled() && !vp.movedShown() && w.assembledPill()->isVisibleTo(&vp) && !w.assembledPill()->isChecked() &&
            w.statusText() == "As modelled",
        "Assembled, off: everything where it was modelled, and the switch stays to be put on again");
  {
    QPointF on;
    fc::ElementKey got;
    const QPointF where = vp.toScreen(gp_Pnt(55, 5, 10));
    check(vp.screenPointOf(blockTop, on) && std::hypot(on.x() - where.x(), on.y() - where.y()) < 3.0 && vp.pickAt(on.x(), on.y(), got) &&
              got == blockTop,
          "the block is back where it was built, and found there");
  }
  w.doUndo();
  pump(30);
  check(doc.assembled() && vp.movedShown() && w.assembledPill()->isChecked(), "undone: assembled again");
  check(w.runLine("assembled") && !doc.assembled() && !vp.movedShown(), "\"assembled\", typed, is the same switch");
  w.runLine("assembled");
  pump(20);
  check(doc.assembled() && vp.movedShown() && at(shown(55, 5, 0), 10, 10, 20), "and typed again, on");

  // ---- the fit is a step: off, and rolled back before
  w.applyAndRefresh("Off", [&] { doc.feature(fit)->suppressed = true; });
  pump(30);
  check(!vp.movedShown() && w.browser()->item("Fit1" + dot + "off") && w.assembledPill()->isVisibleTo(&vp),
        "the fit turned off like any step: the block is where it was modelled, and the tree says off");
  w.doUndo();
  pump(30);
  check(vp.movedShown() && w.browser()->item("Fit1"), "undone: on, and fitted");
  doc.transact("roll", [&] { doc.setMarker(doc.indexOf(fit)); });
  w.refreshAll();
  pump(30);
  check(!vp.movedShown() && doc.partOf(blockBody) == block, "the marker rolled back before the fit: the parts are there, as modelled");
  w.doUndo();
  pump(30);
  check(vp.movedShown() && at(shown(55, 5, 0), 10, 10, 20), "rolled forward again: fitted");

  // ---- while a modelling command runs, the model is where it was modelled
  w.runCommand("solid.box");
  pump(30);
  check(panel.running() && !vp.movedShown(), "a modelling command works on the model as modelled");
  panel.cancel();
  pump(30);
  check(vp.movedShown(), "and with it closed the parts stand fitted again");

  // ---- so does a sketch: its plane is chosen on the model as modelled
  w.startSketch();
  pump(40);
  check(vp.pickingPlane() && !vp.movedShown(), "choosing a plane to sketch on: the model is where it was modelled");
  vp.endPlanePick();
  pump(60);
  check(!vp.pickingPlane() && vp.movedShown(), "no plane chosen after all: the parts stand fitted again");

  // ---- motion: the fit reopened, allowed to turn; a number on the model
  w.editFeature(fit);
  check(panel.running() && panel.args().picks("a").size() == 1 && panel.args().pick("a") == top && panel.args().pick("b") == under &&
            panel.args().flag("flip"),
        "editing the fit opens the same card, on what it was made from");
  panel.setChoice("motion", 2);
  panel.flush();
  check(panel.previewOk() && panel.rowShown("lim") && !panel.rowShown("tmin"), "Turn: limits are offered");
  panel.accept();
  pump(40);
  {
    const auto all = doc.fits();
    const fc::Document::FitInfo* f = fitOf(all, fit);
    check(all.size() == 1 && f && f->motion == fc::Document::FitMotion::Turn && f->placed && doc.features().size() == stepsBefore + 1,
          "the same step, now a fit that turns");
  }
  check(w.fitValues().size() == 1 && w.fitChip(0) && w.fitChip(0)->isVisibleTo(&vp) && w.fitChip(0)->value() == "0" &&
            w.fitChip(0)->tag() == "Fit1" && !w.fitChip(0)->warned(),
        "its number is on the model: 0, with the fit's name under it");
  {
    const QPointF ref = vp.toScreen(gp_Pnt(10, 10, 20));
    const QRect g = w.fitChip(0) ? w.fitChip(0)->geometry() : QRect();
    check(std::abs(g.center().x() - ref.x()) < 60 && std::abs(g.center().y() - ref.y()) < 80, "at the fit's reference");
  }
  const gp_Pnt axis(10, 10, 20), before = shown(60, 5, 0);
  w.fitChip(0)->type("90");
  pump(60);
  {
    const auto all = doc.fits();
    const fc::Document::FitInfo* f = fitOf(all, fit);
    const gp_Pnt after = shown(60, 5, 0);
    check(f && std::fabs(f->value[0] - M_PI / 2) < 1e-9 && std::fabs(after.Distance(axis) - 5) < 1e-6 &&
              std::fabs(gp_Vec(axis, before).Dot(gp_Vec(axis, after))) < 1e-6 && at(shown(55, 5, 0), 10, 10, 20),
          "90 typed there: the block is shown a quarter turn round " + said(after));
    check(w.fitChip(0)->value() == "90" && doc.lastRebuiltFrom() == doc.features().size() && modelSpansX(doc, 0, 60),
          "the chip says 90, and nothing of the model was built again for it");
  }
  w.doUndo();
  pump(40);
  check(w.fitChip(0)->value() == "0" && std::fabs(gp_Vec(axis, before).Angle(gp_Vec(axis, shown(60, 5, 0)))) < 1e-9,
        "undone: at 0 again, on the chip and on the model");
  w.doRedo();
  pump(40);
  check(w.fitChip(0)->value() == "90", "and done again: 90");
  // Dragged: the parts follow, and the design is as it was until it is let go.
  {
    const bool looked = w.previewFitValue(0, "30");
    const gp_Pnt during = shown(60, 5, 0);
    const double turned = gp_Vec(axis, before).Angle(gp_Vec(axis, during)) * 180.0 / M_PI;
    const auto all = doc.fits();
    const fc::Document::FitInfo* f = fitOf(all, fit);
    check(looked && std::fabs(turned - 30.0) < 1e-6 && f && std::fabs(f->value[0] - M_PI / 2) < 1e-9 && !doc.previewing(),
          "dragged to 30 the block is shown at 30, and the design still says 90 (" + num(turned) + ")");
    vp.showPlacements();
    check(std::fabs(gp_Vec(axis, before).Dot(gp_Vec(axis, shown(60, 5, 0)))) < 1e-6, "let go where it began, it is back at 90");
  }
  // A limit, typed on the card: asked 90, held at 45, and said.
  w.editFeature(fit);
  panel.setChoice("lim", 3);
  panel.flush();
  check(panel.rowShown("tmin") && panel.rowShown("tmax") && !panel.rowShown("smin") && !panel.rowShown("lim2"),
        "Limits, Min Max: a least and a most, in degrees for a turn");
  panel.setChoice("lim", 2);
  panel.flush();
  check(!panel.rowShown("tmin") && panel.rowShown("tmax"), "Limits, Max: the most by itself");
  {
    const auto& marks = vp.motionMarks();
    check(marks.size() == 1 && marks[0].kind == 2 && marks[0].hasMax[0] && !marks[0].hasMin[0] && w.motionFit() == fit,
          "the card draws the turn on the model, stopped at its most and open the other way");
  }
  panel.setText("tmax", "45");
  panel.flush();
  panel.accept();
  pump(40);
  {
    const auto all = doc.fits();
    const fc::Document::FitInfo* f = fitOf(all, fit);
    const double turned = gp_Vec(axis, before).Angle(gp_Vec(axis, shown(60, 5, 0))) * 180.0 / M_PI;
    check(f && f->hasMax[0] && !f->hasMin[0] && std::fabs(f->max[0] - M_PI / 4) < 1e-9 && std::fabs(f->value[0] - M_PI / 2) < 1e-9 &&
              std::fabs(f->used[0] - M_PI / 4) < 1e-9 && f->held[0] && std::fabs(turned - 45.0) < 1e-6,
          "Max 45: asked for 90, the block stands at 45 (" + num(turned) + ")");
    check(w.fitChip(0)->value() == "45" && w.fitChip(0)->warned(), "the chip says 45, outlined in the error colour: held at its limit");
    w.showStepCard(fit);
    const auto& rows = w.stepCard()->info().rows;
    check(!rows.empty() && rows.front().first == "Motion" && rows.front().second == "Turn" && rows.size() >= 2 &&
              rows[1].second == QString::fromUtf8("45°"),
          "the step's card says how it moves, and where it is");
    w.stepCard()->hide();
  }
  w.doUndo();
  pump(40);
  {
    const auto all = doc.fits();
    const fc::Document::FitInfo* f = fitOf(all, fit);
    check(f && !f->hasMax[0] && !f->held[0] && w.fitChip(0)->value() == "90" && !w.fitChip(0)->warned(), "the limit undone: at 90, as asked");
  }

  // ---- a clash is counted, and shown
  check(w.clashCount() == 0 && !w.clashLamp()->isVisible(), "standing on the base the block only touches it: no lamp");
  w.editFeature(fit);
  panel.setText("offset", "-2");
  panel.flush();
  panel.accept();
  pump(40);
  check(w.clashCount() == 1 && w.clashLamp()->isVisible() && w.clashLamp()->text() == QString::fromUtf8("Clash · 1") &&
            at(shown(55, 5, 0), 10, 10, 18),
        "set 2 into the base: the lamp says Clash " + std::to_string(w.clashCount()));
  w.clashLamp()->click();
  pump(30);
  check(w.clashShown() && vp.hasGlow(), "a click on it lights the two parts");
  w.setAssembled(false);
  pump(30);
  check(w.clashCount() == 0 && !w.clashLamp()->isVisible() && !w.clashShown(), "as modelled the two are 30 apart: the lamp is out");
  w.doUndo();
  pump(30);
  check(doc.assembled() && w.clashCount() == 1, "assembled again, it is lit again");
  w.doUndo();
  pump(40);
  check(w.clashCount() == 0 && !w.clashLamp()->isVisible() && !vp.hasGlow() && at(shown(55, 5, 0), 10, 10, 20),
        "the offset undone: nothing clashes, and nothing is lit");

  // ---- a body in no part is the world: a part can be fitted to it
  {
    doc.transact("post", [&] { doc.addBoxAt(0, 60, 0, 10, 10, 10, 0); });
    w.refreshAll();
    pump(30);
    const fc::ElementKey postTop = faceAt(doc, gp_Pnt(5, 65, 10));
    const fc::ElementKey baseUnder = faceAt(doc, gp_Pnt(10, 10, 0));
    w.runCommand("parts.fit");
    panel.setPicks("a", {postTop});
    panel.setPicks("b", {baseUnder});
    panel.flush();
    pump(30);
    const gp_Pnt stands = gp_Pnt(10, 10, 0).Transformed(vp.shownPlacement(baseBody));
    check(panel.previewOk() && at(stands, 5, 65, 10), "a fit to a loose body is allowed: the base would stand on it " + said(stands));
    panel.setPicks("b", {faceAt(doc, gp_Pnt(5, 65, 0))});
    panel.flush();
    check(!panel.previewOk() && !panel.error().isEmpty(), "two references on what stands still are refused (\"" + panel.error().toStdString() + "\")");
    panel.cancel();
    pump(30);
    w.doUndo();
    pump(30);
    check(doc.bodies().size() == 2 && at(shown(55, 5, 0), 10, 10, 20), "cancelled and undone: as it was");
  }

  // ---- a part from a file
  {
    const QString path = QDir::tempPath() + "/facecad-selftest-part.fcad";
    fc::Document other;
    other.transact("pin", [&] { other.addBoxAt(0, 0, 0, 4, 4, 30, 0); });
    const bool saved = bool(fc::saveDocument(other, path.toStdString()));
    const std::size_t parts = doc.parts().size(), bodies = doc.bodies().size();
    const bool in = saved && w.insertPart(path);
    pump(40);
    const auto all = doc.parts();
    check(in && all.size() == parts + 1 && doc.bodies().size() == bodies + 1 && all.back().bodies.size() == 1 &&
              doc.partOf(all.back().bodies.front()) == all.back().id && all.back().name == "facecad-selftest-part",
          "Insert: a file comes in as a body and the part that holds it");
    w.doUndo();
    pump(30);
    check(doc.parts().size() == parts && doc.bodies().size() == bodies, "one step to undo");
    QFile::remove(path);
  }
  check(std::fabs(volumeOf(doc) - volume) < 1e-9 && modelSpansX(doc, 0, 60), "after all of it the model is as it was built");

  // ---- the references clicked on the model, as a person picks them
  {
    twoBoxes(w);
    const fc::FeatureId b1 = bodyFrom(doc, 0), b2 = bodyFrom(doc, 50);
    const fc::FeatureId p1 = makePart(w, b1, "Base"), p2 = makePart(w, b2, "Block");
    const fc::ElementKey onBase = faceAt(doc, gp_Pnt(10, 10, 20)), onBlock = faceAt(doc, gp_Pnt(55, 5, 10));
    w.runCommand("parts.fit");
    // (Off the middle of each face: seen from the home corner the middle of
    // a box's top is exactly in front of its far upright edge, and an edge
    // behind the cursor is what a command that takes edges is given.)
    const QPointF pa = vp.toScreen(gp_Pnt(6, 8, 20)), pb = vp.toScreen(gp_Pnt(53, 4, 10));
    const bool seen = true;
    vp.clickAt(pa.x(), pa.y());
    pump(30);
    check(seen && panel.args().pick("a") == onBase && panel.focusedInput() == "b", "a click on the base's top is A, and B is asked for next");
    vp.clickAt(pb.x(), pb.y());
    pump(60);
    panel.flush();
    const gp_Pnt stands = gp_Pnt(55, 5, 10).Transformed(vp.shownPlacement(b2));
    const gp_Pnt far = gp_Pnt(55, 5, 0).Transformed(vp.shownPlacement(b2));
    check(panel.args().pick("b") == onBlock && panel.previewOk() && at(stands, 10, 10, 20) && at(far, 10, 10, 30),
          "a click on the block's top is B: face to face, the block turned over onto the base " + said(far));
    // Picked again on the part where it is now shown: still the model's face.
    QPointF again;
    fc::ElementKey got;
    const fc::ElementKey side = faceAt(doc, gp_Pnt(60, 5, 5));
    const bool there = vp.screenPointOf(side, again);
    check(there && (!vp.pickAt(again.x(), again.y(), got) || refs::isCell(got)), "the moved block still answers the cursor while the card is open");
    panel.setFlag("flip", false);
    panel.flush();
    const gp_Pnt through = gp_Pnt(55, 5, 0).Transformed(vp.shownPlacement(b2));
    check(panel.previewOk() && at(through, 10, 10, 10), "Flip off: the two faces the same way round, the block inside the base " + said(through));
    panel.cancel();
    pump(30);
    check(doc.fits().empty() && !vp.movedShown() && p1 && p2, "cancelled: no fit, and nothing moved");
  }

  // ---- what a fit allows: drawn, dragged with the mouse, and limited
  {
    using Motion = fc::Document::FitMotion;
    const fc::FeatureId b2 = bodyFrom(doc, 50);
    auto blockAt = [&](double x, double y, double z) { return gp_Pnt(x, y, z).Transformed(vp.shownPlacement(b2)); };
    auto fitNow = [&](fc::FeatureId id) {
      for (const auto& f : doc.fits())
        if (f.id == id) return f;
      return fc::Document::FitInfo();
    };
    w.runCommand("parts.fit");
    panel.setPicks("a", {faceAt(doc, gp_Pnt(10, 10, 20))});
    panel.setPicks("b", {faceAt(doc, gp_Pnt(55, 5, 0))});
    panel.setChoice("motion", 1);
    panel.flush();
    pump(30);
    {
      const auto& marks = vp.motionMarks();
      QPointF least, most;
      const bool ends = vp.motionEnd(0, 1, false, least) && vp.motionEnd(0, 1, true, most);
      check(panel.previewOk() && marks.size() == 1 && marks[0].kind == 1 && !marks[0].hasMin[1] && !marks[0].hasMax[1] &&
                std::fabs(gp_Vec(marks[0].axis).Dot(gp_Vec(0, 0, 1))) > 0.999 && ends &&
                std::hypot(most.x() - least.x(), most.y() - least.y()) > 40,
            "Slide, in the card: a straight arrow along the axis, at the fit's reference");
      check(!w.motionPlaying(), "the motion is not played while the tests run");
      const bool played = w.playFitMotion(true);
      pump(120);
      const bool moving = w.motionPlaying() && panel.previewOk();
      pump(900);
      check(played && moving && !w.motionPlaying() && panel.previewOk() && blockAt(55, 5, 0).Distance(gp_Pnt(10, 10, 20)) < 1e-6 &&
                doc.previewing(),
            "asked for, it is played once -- the part along its slide and back -- and the card is as it was");
    }
    panel.accept();
    pump(40);
    const fc::FeatureId fit = doc.fits().empty() ? 0 : doc.fits().front().id;
    check(fit && fitNow(fit).motion == Motion::Slide && w.fitValues().size() == 1 && w.fitChip(0)->value() == "0", "a fit that slides, at 0");

    // Pointed at, selected: the arrow outside the card.
    check(vp.motionMarks().empty(), "nothing is drawn until the fit is pointed at or selected");
    w.glowStep(fit);
    check(vp.motionMarks().size() == 1 && w.motionFit() == fit, "its step pointed at: the arrow shows");
    w.glowStep(0);
    check(vp.motionMarks().empty(), "and goes with the cursor");

    // Dragged: the cursor's travel along the axis as it lies on screen.
    const gp_Pnt grab = blockAt(53, 4, 10);
    const QPointF from = vp.toScreen(grab);
    const QPointF perMm = (vp.toScreen(grab.Translated(gp_Vec(0, 0, 10))) - from) / 10.0;
    auto press = [&](const QPointF& at) {
      QMouseEvent e(QEvent::MouseButtonPress, at, vp.mapToGlobal(at), Qt::LeftButton, Qt::LeftButton, Qt::NoModifier);
      QApplication::sendEvent(&vp, &e);
    };
    auto move = [&](const QPointF& at) {
      QMouseEvent e(QEvent::MouseMove, at, vp.mapToGlobal(at), Qt::NoButton, Qt::LeftButton, Qt::NoModifier);
      QApplication::sendEvent(&vp, &e);
    };
    auto release = [&](const QPointF& at) {
      QMouseEvent e(QEvent::MouseButtonRelease, at, vp.mapToGlobal(at), Qt::LeftButton, Qt::NoButton, Qt::NoModifier);
      QApplication::sendEvent(&vp, &e);
      pump(40);
    };
    auto drag = [&](const QPointF& a, const QPointF& b, bool letGo = true) {
      press(a);
      for (int i = 1; i <= 6; ++i) move(a + (b - a) * (i / 6.0));
      if (letGo) release(b);
    };
    const std::string undoBefore = doc.undoLabel();
    drag(from, from + perMm * 6.0, false);
    {
      const auto& marks = vp.motionMarks();
      check(vp.partDragging() && !doc.previewing() && std::fabs(fitNow(fit).value[0]) < 1e-12 &&
                blockAt(55, 5, 0).Distance(gp_Pnt(10, 10, 26)) < 1e-6 && w.fitChip(0)->value() == "6" && marks.size() == 1 &&
                std::fabs(marks[0].now[1] - 6) < 1e-9,
            "pressed on the block and dragged up its axis: it follows, 6 along, and the design is not yet changed " +
                said(blockAt(55, 5, 0)));
    }
    release(from + perMm * 6.0);
    check(!vp.partDragging() && std::fabs(fitNow(fit).value[0] - 6) < 1e-9 && blockAt(55, 5, 0).Distance(gp_Pnt(10, 10, 26)) < 1e-6 &&
              vp.selectionCount() == 0 && w.selectedFit() == fit && doc.lastRebuiltFrom() == doc.features().size(),
          "let go: the fit is at 6, along its axis and no other way, and nothing was selected or rebuilt");
    w.doUndo();
    pump(30);
    check(std::fabs(fitNow(fit).value[0]) < 1e-12 && doc.undoLabel() == undoBefore && w.fitChip(0)->value() == "0",
          "one step to undo: at 0 again");
    // Across the axis: the part does not go where its fit does not let it.
    {
      const QPointF across(-perMm.y(), perMm.x());
      drag(from, from + across / std::hypot(across.x(), across.y()) * 60.0);
      check(std::fabs(fitNow(fit).value[0]) < 1e-12 && doc.undoLabel() == undoBefore && blockAt(55, 5, 0).Distance(gp_Pnt(10, 10, 20)) < 1e-6,
            "dragged across its axis it stays where it is, and there is nothing to undo");
    }
    // A press that does not move is a click.
    vp.clickAt(from.x(), from.y());
    pump(30);
    check(vp.selectionCount() == 1 && std::fabs(fitNow(fit).value[0]) < 1e-12 && w.selectedFit() == 0,
          "a press that does not move selects, as ever");
    vp.clearSelection();
    pump(20);

    // Limits on the model: the selected fit's Min and Max, typed.
    w.selectFit(fit);
    pump(30);
    check(w.selectedFit() == fit && w.limitChip(0, false)->isVisibleTo(&vp) && w.limitChip(0, true)->isVisibleTo(&vp) &&
              !w.limitChip(1, true)->isVisibleTo(&vp) && w.limitChip(0, true)->tag() == "Max" &&
              w.limitChip(0, true)->value() == QString::fromUtf8("–") && w.fitPill()->isVisibleTo(&vp) && vp.motionMarks().size() == 1,
          "selected: a Min and a Max chip at the ends of its arrow, a dash for no limit, and Set min / Set max by its number");
    w.limitChip(0, true)->type("4");
    pump(60);
    check(fitNow(fit).hasMax[0] && !fitNow(fit).hasMin[0] && std::fabs(fitNow(fit).max[0] - 4) < 1e-9 && w.limitChip(0, true)->value() == "4" &&
              vp.motionMarks().size() == 1 && vp.motionMarks()[0].hasMax[1] && std::fabs(vp.motionMarks()[0].max[1] - 4) < 1e-9,
          "4 typed on Max: a most by itself, and the arrow ends there");
    {
      QPointF end;
      const bool there = vp.motionEnd(0, 1, true, end);
      const QPointF want = vp.toScreen(gp_Pnt(10, 10, 24));
      check(there && std::hypot(end.x() - want.x(), end.y() - want.y()) < 1.5, "exactly there: 4 up the axis from the reference");
    }
    // Dragged past it: held, shown held, and let go AT the limit.
    drag(from, from + perMm * 10.0, false);
    check(vp.partDragging() && blockAt(55, 5, 0).Distance(gp_Pnt(10, 10, 24)) < 1e-6 && w.fitChip(0)->value() == "4" && w.fitChip(0)->warned() &&
              vp.motionMarks().size() == 1 && vp.motionMarks()[0].held[1],
          "dragged past its most it stops at 4: the chip and the arrow say held");
    release(from + perMm * 10.0);
    check(std::fabs(fitNow(fit).value[0] - 4) < 1e-9 && !fitNow(fit).held[0] && !w.fitChip(0)->warned(), "let go, it is at 4: at its limit, not past it");
    w.doUndo();
    pump(30);
    check(std::fabs(fitNow(fit).value[0]) < 1e-12 && fitNow(fit).hasMax[0], "one step to undo, and the limit stays");
    // The pill: a limit where the part stands; the card agrees with the model.
    w.selectFit(fit);
    w.action("Fit Min")->trigger();
    pump(40);
    check(fitNow(fit).hasMin[0] && std::fabs(fitNow(fit).min[0]) < 1e-12 && fitNow(fit).hasMax[0] && w.limitChip(0, false)->value() == "0",
          "Set min: the least is where the part is now");
    w.editFeature(fit);
    check(panel.running() && panel.args().choice("lim") == 3 && std::fabs(panel.args().number("smax") - 4) < 1e-9 &&
              std::fabs(panel.args().number("smin")) < 1e-9 && panel.rowShown("smin") && panel.rowShown("smax"),
          "the fit's card opens on the same limits");
    panel.cancel();
    pump(30);
    w.selectFit(fit);
    w.limitChip(0, false)->type("off");
    pump(60);
    check(!fitNow(fit).hasMin[0] && fitNow(fit).hasMax[0], "\"off\" typed on Min takes that limit away, and leaves the other");
    w.doUndo();
    pump(30);
    check(fitNow(fit).hasMin[0], "undone: it is back");
    w.selectFit(fit);
    w.action("Fit Free")->trigger();
    pump(40);
    check(!fitNow(fit).hasMin[0] && !fitNow(fit).hasMax[0] && w.limitChip(0, true)->value() == QString::fromUtf8("–"), "Free: no limits");

    // A turn: the angle the cursor sweeps round the axis, as it is seen.
    doc.setFitMotion(fit, Motion::Turn);
    w.refreshAll();
    w.selectFit(0);
    pump(40);
    {
      const QPointF centre = vp.toScreen(gp_Pnt(10, 10, 20));
      const gp_Pnt held = blockAt(58, 8, 10);
      const QPointF a = vp.toScreen(held);
      const double by = 30.0 * M_PI / 180.0;
      const QPointF r = a - centre;
      const QPointF b = centre + QPointF(r.x() * std::cos(by) - r.y() * std::sin(by), r.x() * std::sin(by) + r.y() * std::cos(by));
      press(a);
      for (int i = 1; i <= 10; ++i) {
        const double t = by * i / 10.0;
        move(centre + QPointF(r.x() * std::cos(t) - r.y() * std::sin(t), r.x() * std::sin(t) + r.y() * std::cos(t)));
      }
      const bool dragging = vp.partDragging() && vp.motionMarks().size() == 1 && vp.motionMarks()[0].kind == 2;
      release(b);
      const double turned = fitNow(fit).value[0] * 180.0 / M_PI;
      const QPointF after = vp.toScreen(blockAt(58, 8, 10));
      const double followed = (after.x() - a.x()) * (b.x() - a.x()) + (after.y() - a.y()) * (b.y() - a.y());
      check(dragging && std::fabs(turned) > 10.0 && std::fabs(turned - std::round(turned)) < 1e-6 && followed > 0 &&
                blockAt(55, 5, 0).Distance(gp_Pnt(10, 10, 20)) < 1e-6 && std::fabs(blockAt(55, 5, 10).Z() - 30) < 1e-6,
            "dragged round its axis the block turns with the cursor, about the axis and no other way (" + num(turned) + ")");
      w.doUndo();
      pump(30);
      check(std::fabs(fitNow(fit).value[0]) < 1e-12, "one step to undo");
    }
    // Fixed: it does not move, and says so.
    doc.setFitMotion(fit, Motion::Fixed);
    w.refreshAll();
    pump(30);
    {
      const QPointF a = vp.toScreen(blockAt(53, 4, 10));
      drag(a, a + QPointF(0, -50));
      check(!vp.partDragging() && w.statusText() == "Fixed" && blockAt(55, 5, 0).Distance(gp_Pnt(10, 10, 20)) < 1e-6,
            "a part held by a fixed fit does not move: \"Fixed\"");
      vp.clearSelection();
    }
  }
}

void selfShotParts(MainWindow& w, const std::function<void(const char*)>& shot) {
  fc::Document& doc = w.doc();
  Viewport& vp = *w.viewport();
  CommandPanel& panel = *w.panel();
  if (panel.running()) panel.cancel();
  twoBoxes(w);
  const fc::FeatureId base = makePart(w, bodyFrom(doc, 0), "Base"), block = makePart(w, bodyFrom(doc, 50), "Block");
  (void)base; (void)block;
  w.modelBar()->showPage("Parts");
  vp.fitAll();
  pump(60);
  shot("parts-as-modelled");
  // The Fit card open, the block previewed standing on the base.
  w.runCommand("parts.fit");
  panel.setPicks("a", {faceAt(doc, gp_Pnt(10, 10, 20))});
  panel.setPicks("b", {faceAt(doc, gp_Pnt(55, 5, 0))});
  panel.setChoice("motion", 2);
  panel.setChoice("lim", 3);
  panel.flush();
  vp.fitAll();
  pump(120);
  shot("fit-card");
  panel.setChoice("lim", 0);
  panel.flush();
  panel.accept();
  pump(80);
  vp.fitAll();
  pump(80);
  // The motion chip: turned to 30.
  if (w.fitChip(0)) w.fitChip(0)->type("30");
  pump(120);
  shot("fit-motion-chip");
  // Held at a limit.
  const fc::FeatureId fit = doc.fits().empty() ? 0 : doc.fits().front().id;
  doc.setFitLimits(fit, 0, true, 0, true, 20.0 * M_PI / 180.0);
  w.refreshAll();
  pump(100);
  shot("fit-held-at-limit");
  doc.undo();
  w.refreshAll();
  // The tree, with Parts and Fits.
  pump(80);
  shot("parts-tree");
  // The switch off: as modelled.
  w.setAssembled(false);
  vp.fitAll();
  pump(100);
  shot("assembled-off");
  w.setAssembled(true);
  vp.fitAll();
  pump(60);
  // The clash lamp, lit.
  w.editFeature(fit);
  panel.setText("offset", "-3");
  panel.flush();
  panel.accept();
  pump(80);
  if (w.clashLamp()->isVisible()) w.clashLamp()->click();
  pump(120);
  shot("clash-lamp");
  if (w.clashShown()) w.clashLamp()->click();
  w.doUndo();
  pump(60);
  // The turn selected: its arc, with a least and a most on the model.
  w.selectFit(fit);
  w.setFitLimit(fit, 0, false, true, -20.0 * M_PI / 180.0);
  w.selectFit(fit);
  w.setFitLimit(fit, 0, true, true, 70.0 * M_PI / 180.0);
  w.selectFit(fit);
  pump(120);
  shot("fit-turn-limits");
  // A slide: the straight arrow, open both ways.
  doc.setFitMotion(fit, fc::Document::FitMotion::Slide);
  w.refreshAll();
  w.selectFit(fit);
  vp.fitAll();
  pump(120);
  shot("fit-slide-arrow");
  // Dragged up its axis past a most of 6: held there, the button still down.
  w.setFitLimit(fit, 0, true, true, 6.0);
  w.selectFit(0);
  pump(60);
  {
    const fc::FeatureId b2 = bodyFrom(doc, 50);
    const gp_Pnt grab = gp_Pnt(53, 4, 10).Transformed(vp.shownPlacement(b2));
    const QPointF from = vp.toScreen(grab);
    const QPointF to = from + (vp.toScreen(grab.Translated(gp_Vec(0, 0, 10))) - from);
    QMouseEvent down(QEvent::MouseButtonPress, from, vp.mapToGlobal(from), Qt::LeftButton, Qt::LeftButton, Qt::NoModifier);
    QApplication::sendEvent(&vp, &down);
    for (int i = 1; i <= 6; ++i) {
      const QPointF at = from + (to - from) * (i / 6.0);
      QMouseEvent step(QEvent::MouseMove, at, vp.mapToGlobal(at), Qt::NoButton, Qt::LeftButton, Qt::NoModifier);
      QApplication::sendEvent(&vp, &step);
    }
    pump(120);
    shot("fit-drag-held");
    QMouseEvent up(QEvent::MouseButtonRelease, to, vp.mapToGlobal(to), Qt::LeftButton, Qt::NoButton, Qt::NoModifier);
    QApplication::sendEvent(&vp, &up);
    pump(60);
  }
}
