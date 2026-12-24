// Parts and fits: the window's share.
//
// Placement is a layer over the model, not history. A part names bodies; a
// fit sets one part against another by picked references and is a step in
// the timeline like any other -- off and on, rolled back before, reordered,
// edited. None of it changes the model: the design is always as modelled,
// and the fits that are on, up to the timeline's marker, say where each part
// is SHOWN (Viewport's "parts where the fits put them").
//
// What is here:
//
//   the switch     "Assembled", a pill on the canvas for as long as the design
//                  has a fit. Off: everything where it was modelled. It works
//                  at any place in the timeline, and is one step for Undo.
//   motion         a fit that can move has a NUMBER, shown on the model at the
//                  fit's reference: its angle or its distance, with the fit's
//                  name under it. Typed, or dragged sideways with the parts
//                  following; outlined in the error colour where a limit
//                  holds it. Nothing is dragged about and nothing snaps.
//   the clash lamp "Clash · n" on the status line when parts run into each
//                  other as they stand; a click lights them. Looked at again
//                  after each rebuild and each change of a fit's value --
//                  never while the mouse moves.
//   a part from a file
//
// The commands themselves (Part, Fit) are commands/Parts.cpp.
#include "MainWindow.hpp"

#include "Assist.hpp"
#include "AppearancePanel.hpp"
#include "Browser.hpp"
#include "Build.hpp"
#include "CommandPanel.hpp"
#include "Qml.hpp"
#include "Refs.hpp"
#include "SketchSession.hpp"
#include "Theme.hpp"
#include "Units.hpp"
#include "Viewport.hpp"

#include "Interop.hpp"
#include "Serialize.hpp"

#include <BRep_Builder.hxx>
#include <TopExp.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS_Compound.hxx>

#include <QBoxLayout>
#include <QFileDialog>
#include <QFileInfo>
#include <QPushButton>
#include <QRegularExpression>
#include <QSignalBlocker>

#include <cmath>
#include <set>

namespace {

using Motion = fc::Document::FitMotion;

// A number as a chip shows it: two places at most, no noughts trailing.
QString figure(double v) {
  QString t = QString::number(v, 'f', 2);
  while (t.contains('.') && (t.endsWith('0') || t.endsWith('.'))) t.chop(1);
  return t == "-0" ? QString("0") : t;
}

// What was typed for a value: a number, with or without its unit after it.
bool typedNumber(const QString& text, double& out) {
  static const QRegularExpression number(QStringLiteral("^\\s*([-+]?(?:\\d+\\.?\\d*|\\.\\d+))\\s*(?:°|deg|mm|cm|m|in|ft)?\\s*$"));
  const auto m = number.match(text);
  if (!m.hasMatch()) return false;
  bool ok = false;
  out = m.captured(1).toDouble(&ok);
  return ok && std::isfinite(out);
}

const char* motionWord(Motion m) {
  switch (m) {
    case Motion::Fixed: return "Fixed";
    case Motion::Slide: return "Slide";
    case Motion::Turn:  return "Turn";
    case Motion::Both:  return "Both";
  }
  return "Fixed";
}

// What the clashes were last worked out for: the model, the switch and where
// every part stands. Unchanged, they are as they were.
struct ClashKey {
  TopoDS_Shape model;
  bool assembled = true;
  std::vector<double> at;
  bool operator==(const ClashKey& o) const {
    return model.IsEqual(o.model) && assembled == o.assembled && at == o.at;
  }
};
ClashKey clashKeyOf(const fc::Document& doc) {
  ClashKey k;
  k.model = doc.body().isNull() ? TopoDS_Shape() : doc.body().shape();
  k.assembled = doc.assembled();
  for (const auto& p : doc.parts()) {
    k.at.push_back(double(p.id));
    k.at.push_back(p.on ? 1 : 0);
    for (fc::FeatureId b : p.bodies) k.at.push_back(double(b));
  }
  for (const auto& [part, trsf] : doc.placements(k.assembled)) {
    k.at.push_back(double(part));
    for (int r = 1; r <= 3; ++r)
      for (int c = 1; c <= 4; ++c) k.at.push_back(trsf.Value(r, c));
  }
  return k;
}

}  // namespace

void MainWindow::buildFits() {
  // The switch: on the canvas, beside the mirror pill, while the design has a
  // fit. Lit when the parts are shown where the fits put them.
  myAssembledPill = new QPushButton("Assembled", myViewport);
  myAssembledPill->setCheckable(true);
  myAssembledPill->setCursor(Qt::PointingHandCursor);
  myAssembledPill->setFocusPolicy(Qt::NoFocus);
  myAssembledPill->setToolTip("Assembled, or as modelled");
  theme::sheet(myAssembledPill, [] {
    return QString("QPushButton { background:%1; color:%2; border:1px solid %3; border-radius:14px; padding:4px 12px;"
                   " font-weight:600; font-size:12px; }"
                   "QPushButton:checked { background:%4; color:%5; border:2px solid %6; }")
        .arg(theme::kSurface, theme::kTextDim, theme::kBorder, theme::kActive, theme::kText, theme::kAccent);
  });
  new SheetFace(myAssembledPill, 14, [this](QWidget*, face::Paint& p) {
    const bool on = myAssembledPill->isChecked();
    p.sheet["fill"] = QString(on ? theme::kActive : theme::kSurface);
    p.sheet["line"] = QString(on ? theme::kAccent : theme::kBorder);
    p.sheet["lineWidth"] = on ? 2 : 1;
    p.text(p.of(myAssembledPill), myAssembledPill->text(), on ? theme::kText : theme::kTextDim, 12, 600, Qt::AlignCenter);
    return true;
  });
  myAssembledPill->hide();
  connect(myAssembledPill, &QPushButton::clicked, this, [this](bool on) {
    build::whenIdle(this, [this, on] { setAssembled(on); });
  });

  // The lamp: on the status line, before the print lamp.
  if (myPrintLamp) {
    QWidget* bar = myPrintLamp->parentWidget();
    myClashLamp = new QPushButton(bar);
    myClashLamp->setCheckable(true);
    myClashLamp->setCursor(Qt::PointingHandCursor);
    myClashLamp->setFocusPolicy(Qt::NoFocus);
    myClashLamp->setToolTip("Parts overlap: click to show them");
    myClashLamp->setStyleSheet("QPushButton { background:#fdeceb; color:#7a1a14; border:1px solid #b3261e; border-radius:9px;"
                               " padding:0 9px; font-size:11px; font-weight:600; }"
                               "QPushButton:checked { background:#b3261e; color:#ffffff; }");
    myClashLamp->setFixedHeight(18);
    myClashLamp->hide();
    connect(myClashLamp, &QPushButton::toggled, this, [this](bool on) { showClash(on); });
    if (auto* row = qobject_cast<QBoxLayout*>(bar->layout())) {
      const int at = row->indexOf(myPrintLamp);
      row->insertWidget(std::max(0, at), myClashLamp, 0);
      row->insertSpacing(std::max(0, at) + 1, 8);
    }
  }

  // The contents tree: a part's row selects its bodies; a double-click on a
  // part or a fit opens its card.
  connect(myBrowser, &Browser::partPicked, this, [this](fc::FeatureId id) {
    if (myPanel->running() || mySketch->active() || build::busy()) return;
    std::vector<fc::ElementKey> keys;
    for (const auto& p : myDoc.parts())
      if (p.id == id)
        for (fc::FeatureId b : p.bodies) keys.push_back(refs::body(b));
    myViewport->setSelection(keys);
  });
  connect(myBrowser, &Browser::editStep, this, [this](fc::FeatureId id) {
    if (myPanel->running() || mySketch->active() || build::busy()) return;
    editFeature(id);
  });
  buildFitMotion();        // the motion drawn, dragged and limited (FitMotion.cpp)
}

void MainWindow::setAssembled(bool on) {
  if (!myAssembledPill) return;
  if (mySketch->active() || myPanel->running() || build::busy()) {
    status("Finish first");
    updateFits(false);
    return;
  }
  if (myDoc.assembled() != on) {
    myDoc.setAssembled(on);
    status(on ? "Assembled" : "As modelled");
  }
  refreshAll();
}

void MainWindow::updateFits(bool clashes) {
  if (!myAssembledPill) return;
  if (clashes ? held("updateFits", [this] { updateFits(true); }) : held("updateFitChips", [this] { updateFits(false); })) return;
  const auto fits = myDoc.fits();
  const bool sketching = mySketch->active(), running = myPanel->running();
  const bool busy = sketching || running || myMeasuring || myViewport->pickingPlane() || (myAppearance && myAppearance->isOpen());
  const bool assembled = myDoc.assembled();

  // The switch.
  {
    const QSignalBlocker quiet(myAssembledPill);
    if (myAssembledPill->isChecked() != assembled) myAssembledPill->setChecked(assembled);
  }
  const bool pill = !fits.empty() && !sketching;
  if (myAssembledPill->isVisibleTo(myViewport) != pill) {
    myAssembledPill->setVisible(pill);
    myAssembledPill->adjustSize();
  }
  // The parts, where the fits now have them. (While a command runs its card
  // looks after that: CommandPanel::refresh.)
  if (!running && !myDoc.previewing()) myViewport->showPlacements();

  // Each moving fit's number, on the model at the fit's reference.
  myFitValues.clear();
  if (!busy && assembled && !myDoc.previewing()) {
    const fc::parts::Placements& where = myDoc.placements(true);
    for (const auto& f : fits) {
      if (!f.on || !f.placed || f.motion == Motion::Fixed) continue;
      gp_Pnt at = f.onA.origin;
      if (const auto it = where.find(f.a); it != where.end()) at.Transform(it->second);
      const int n = f.motion == Motion::Both ? 2 : 1;
      for (int k = 0; k < n; ++k) {
        FitValue v;
        v.fit = f.id;
        v.which = k;
        v.angle = k == 0 && f.motion != Motion::Slide;
        v.held = f.held[k];
        v.at = at;
        v.value = figure(v.angle ? f.used[k] * 180.0 / M_PI : units::show(f.used[k]));
        v.unit = v.angle ? QString::fromUtf8("°") : units::suffix().trimmed();
        v.tag = QString::fromStdString(f.name);
        if (n == 2) v.tag += QString::fromUtf8(k == 0 ? " · turn" : " · slide");
        myFitValues.push_back(v);
      }
    }
  }
  while (myFitChips.size() < myFitValues.size()) {
    auto* chip = new SizeChip(myViewport);
    chip->setSigned(true);
    liftCard(chip);
    const std::size_t i = myFitChips.size();
    connect(chip, &SizeChip::edited, this, [this, i](QString text) {
      build::whenIdle(this, [this, i, text] { applyFitValue(i, text); });
    }, Qt::QueuedConnection);
    connect(chip, &SizeChip::scrubbed, this, [this, i](QString text) { previewFitValue(i, text); });
    connect(chip, &SizeChip::scrubDone, this, [this](bool changed) {
      // Let go where it started: the parts go back. Let go somewhere else:
      // they stay as dragged until the real change is in (applyFitValue).
      if (changed || build::busy()) return;
      myViewport->showPlacements();
      updateFits(false);
    });
    // Pointed at, it shows what the fit lets its part do; pressed, the fit is
    // the one selected (its limits come up on the model).
    connect(chip, &SizeChip::pointedAt, this, [this, i](bool on) {
      if (build::busy()) return;
      hoverFit(on && i < myFitValues.size() ? myFitValues[i].fit : 0);
    });
    connect(chip, &SizeChip::pressed, this, [this, i] {
      if (!build::busy() && i < myFitValues.size()) selectFit(myFitValues[i].fit);
    }, Qt::QueuedConnection);
    myFitChips.push_back(chip);
  }
  for (std::size_t i = 0; i < myFitChips.size(); ++i) {
    SizeChip* chip = myFitChips[i];
    if (i < myFitValues.size()) {
      const FitValue& v = myFitValues[i];
      chip->setSize(QString(), v.value, v.unit, v.tag);
      chip->setWarn(v.held);
      chip->setToolTip(v.held ? "At its limit" : "Type, or drag sideways");
      chip->show();
    } else {
      chip->hide();
    }
  }

  // The lamp.
  if (myClashLamp) {
    if (clashes) {
      static ClashKey last;
      static std::vector<fc::parts::Overlap> found;
      const bool any = !myDoc.parts().empty() && !myDoc.body().isNull() && !sketching;
      if (!any) {
        myClashes.clear();
      } else if (const ClashKey now = clashKeyOf(myDoc); now == last && !last.model.IsNull()) {
        myClashes = found;
      } else {
        std::string why;
        myClashes = myDoc.clashes(assembled, &why);
        last = now;
        found = myClashes;
      }
    }
    const int n = int(myClashes.size());
    myClashLamp->setText(QString::fromUtf8("Clash · %1").arg(n));
    myClashLamp->setVisible(n > 0 && !sketching);
    if (!n && myClashShown) showClash(false);
    else if (myClashShown && clashes) showClash(true);
  }
  updateMotion();          // what the fit pointed at or selected allows, and its limits (FitMotion.cpp)
  placeFits();
}

void MainWindow::placeFits() {
  if (!myAssembledPill) return;
  if (build::busy()) return;
  const QSize v = myViewport->size();
  if (myAssembledPill->isVisibleTo(myViewport)) {
    int left = myBrowser && myBrowser->isVisibleTo(myViewport) ? myBrowser->geometry().right() + 13 : 12;
    if (myMirrorPill && myMirrorPill->isVisibleTo(myViewport)) left = myMirrorPill->geometry().right() + 9;
    if (myAssembledPill->pos() != QPoint(left, 12)) myAssembledPill->move(left, 12);
    myAssembledPill->raise();
  }
  std::vector<QRect> taken;
  for (std::size_t i = 0; i < myFitValues.size() && i < myFitChips.size(); ++i) {
    SizeChip* chip = myFitChips[i];
    if (!chip->isVisibleTo(myViewport)) continue;
    // Under the reference it turns or slides about, clear of the arrow drawn there.
    const QPointF at = myViewport->toScreen(myFitValues[i].at);
    QRect r(QPoint(int(at.x()) - chip->width() / 2, int(at.y()) + 52), chip->size());
    for (int tries = 0; tries < 6; ++tries) {
      bool clash = false;
      for (const QRect& t : taken) if (t.adjusted(-4, -4, 4, 4).intersects(r)) { r.moveTop(t.bottom() + 6); clash = true; }
      if (!clash) break;
    }
    r.moveLeft(std::clamp(r.left(), 8, std::max(8, v.width() - r.width() - 8)));
    const int floor = myDock ? myDock->geometry().top() - 8 : v.height() - 8;
    r.moveTop(std::clamp(r.top(), 8, std::max(8, floor - r.height())));
    taken.push_back(r);
    if (chip->pos() != r.topLeft()) chip->move(r.topLeft());
    chip->raise();
  }
  placeFitLimits();
}

bool MainWindow::previewFitValue(std::size_t index, const QString& text) {
  if (build::busy() || index >= myFitValues.size() || mySketch->active() || myPanel->running() || myDoc.previewing()) return false;
  const FitValue v = myFitValues[index];
  double typed = 0;
  if (!typedNumber(text, typed)) return false;
  const double value = v.angle ? typed * M_PI / 180.0 : units::take(typed);
  // The parts as they would stand: shown, and the design put back at once.
  // Nothing of the model is built for it.
  myDoc.beginPreview([&] { myDoc.setFitValue(v.fit, v.which, value); });
  myViewport->showPlacements();
  bool held = false;
  for (const auto& f : myDoc.fits())
    if (f.id == v.fit) held = f.held[v.which];
  myDoc.endPreview();
  if (index < myFitChips.size()) myFitChips[index]->setWarn(held);
  return true;
}

bool MainWindow::applyFitValue(std::size_t index, const QString& text) {
  if (index >= myFitValues.size() || mySketch->active() || myPanel->running()) return false;
  const FitValue v = myFitValues[index];
  double typed = 0;
  if (!typedNumber(text, typed)) {
    status("Not a number");
    updateFits(false);
    return false;
  }
  if (myDoc.previewing()) myDoc.endPreview();
  const double value = v.angle ? typed * M_PI / 180.0 : units::take(typed);
  const fc::RecomputeReport rep = myDoc.setFitValue(v.fit, v.which, value);
  const QString label = QString("%1 = %2%3").arg(v.tag, figure(typed), v.angle ? v.unit : " " + v.unit);
  status(rep.ok ? label : QString("%1 could not be done: %2").arg(label, QString::fromStdString(rep.error)));
  refreshAll();
  myViewport->setFocus();
  return rep.ok;
}

void MainWindow::showClash(bool on) {
  myClashShown = on && !myClashes.empty();
  if (myClashLamp) {
    const QSignalBlocker quiet(myClashLamp);
    if (myClashLamp->isChecked() != myClashShown) myClashLamp->setChecked(myClashShown);
  }
  if (!myClashShown) {
    if (!myPrintShown) myViewport->setGlow(TopoDS_Shape());
    return;
  }
  // The parts that run into each other, whole, in the error colour. (Part 0
  // is every body that is in no part.)
  std::set<fc::FeatureId> hit;
  for (const auto& c : myClashes) { hit.insert(c.a); hit.insert(c.b); }
  BRep_Builder bb;
  TopoDS_Compound all;
  bb.MakeCompound(all);
  bool any = false;
  for (const auto& [body, shape] : myDoc.bodyParts(myDoc.body()))
    if (hit.count(myDoc.partOf(body))) { bb.Add(all, shape); any = true; }
  if (myPrintShown && myPrintLamp) {
    myPrintShown = false;
    const QSignalBlocker quiet(myPrintLamp);
    myPrintLamp->setChecked(false);
  }
  myViewport->setGlow(any ? TopoDS_Shape(all) : TopoDS_Shape(), QColor(theme::kError));
  // Which, and by how much.
  QStringList said;
  auto name = [&](fc::FeatureId part) {
    const fc::Feature* f = part ? myDoc.feature(part) : nullptr;
    return f ? QString::fromStdString(f->name) : QString("Bodies");
  };
  for (const auto& c : myClashes)
    if (said.size() < 3) said << QString("%1 / %2: %3").arg(name(c.a), name(c.b), units::volume(c.volume));
  status(said.join(QString::fromUtf8("  ·  ")));
}

void MainWindow::fitStepInfo(const fc::Feature& f, StepCard::Info& info) const {
  const QString dot = QString::fromUtf8("  ·  ");
  if (f.kind == fc::FeatureKind::Part) {
    for (const auto& p : myDoc.parts()) {
      if (p.id != f.id) continue;
      info.rows.insert(info.rows.begin(), std::make_pair(QString("Bodies"), QString::number(p.bodies.size())));
      if (!p.note.empty()) info.sub += dot + QString::fromStdString(p.note);
    }
  } else if (f.kind == fc::FeatureKind::Fit) {
    for (const auto& fit : myDoc.fits()) {
      if (fit.id != f.id) continue;
      std::vector<std::pair<QString, QString>> rows;
      rows.emplace_back("Motion", motionWord(fit.motion));
      if (fit.motion == Motion::Turn || fit.motion == Motion::Both)
        rows.emplace_back("Turn", figure(fit.used[0] * 180.0 / M_PI) + QString::fromUtf8("°"));
      if (fit.motion == Motion::Slide) rows.emplace_back("Slide", units::len(fit.used[0]));
      if (fit.motion == Motion::Both) rows.emplace_back("Slide", units::len(fit.used[1]));
      info.rows.insert(info.rows.begin(), rows.begin(), rows.end());
      if (info.rows.size() > 4) info.rows.resize(4);
      if (!fit.note.empty()) info.sub += dot + QString::fromStdString(fit.note);
    }
  }
}

TopoDS_Shape MainWindow::placedCell(const fc::Body& body, const TopoDS_Shape& cell) const {
  if (cell.IsNull() || !myDoc.assembled() || myDoc.placements(true).empty()) return cell;
  for (const auto& [id, shape] : myDoc.bodyParts(body)) {
    const gp_Trsf at = myDoc.bodyPlacement(id, true);
    if (at.Form() == gp_Identity) continue;
    TopTools_IndexedMapOfShape cells;
    TopExp::MapShapes(shape, cell.ShapeType(), cells);
    if (cells.Contains(cell)) return cell.Moved(TopLoc_Location(at));
  }
  return cell;
}

bool MainWindow::insertPart(const QString& given) {
  if (mySketch->active() || myPanel->running() || build::busy()) { status("Finish first"); return false; }
  QString path = given;
  if (path.isEmpty())
    path = QFileDialog::getOpenFileName(this, "Insert", QString(), "Models (*.step *.stp *.iges *.igs *.brep *.stl *.fcad)",
                                        nullptr, QFileDialog::DontUseNativeDialog);
  if (path.isEmpty()) return false;
  std::string brep;
  if (path.endsWith(".fcad", Qt::CaseInsensitive)) {
    // Another design: what it builds, copied in.
    fc::Document other;
    if (!fc::loadDocument(path.toStdString(), other)) { status("Could not open"); return false; }
    other.recompute();
    if (other.body().isNull()) { status("Nothing to insert"); return false; }
    brep = fc::shapeToText(other.body().shape());
  } else {
    TopoDS_Shape shape;
    const fc::ImportReport r = fc::readHealed(path.toStdString(), shape);
    if (!r.ok) { status("Could not read: " + QString::fromStdString(r.error)); return false; }
    brep = fc::shapeToText(shape);
  }
  // The body, and straight after it the part that holds it: one step for Undo.
  const QString name = QFileInfo(path).completeBaseName();
  fc::FeatureId part = 0;
  std::string why;
  applyAndRefresh("Insert " + QFileInfo(path).fileName(), [&] {
    const fc::FeatureId body = myDoc.addImport(brep, path.toStdString());
    part = body ? myDoc.addPart(name.toStdString(), {body}, &why) : 0;
  });
  myViewport->fitAll();
  status(part ? QString("Inserted %1").arg(name) : QString("Inserted %1, no part: %2").arg(name, QString::fromStdString(why)));
  return part != 0;
}
