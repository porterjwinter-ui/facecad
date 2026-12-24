// What a fit lets its part do: seen, dragged, and limited.
//
// More of the window's share of parts and fits (Fits.cpp has the switch, the
// number and the lamp). Three things, all about a fit's freedom -- the turn
// about its axis, the slide along it:
//
//   seen      the freedom is drawn on the model at the fit's reference
//             (Viewport::MotionMark): a curved arrow, a straight one, both,
//             or a lock. In the Fit card it follows the picks and the Motion
//             chosen, and a moving kind, when it is chosen, is played once:
//             the part swept through its range and back. Outside the card it
//             shows for the fit whose number or step is pointed at, and for
//             the fit that is selected.
//   dragged   with no command running, a press on a part that then moves
//             takes the part along its fit's freedom and no other way: the
//             cursor's travel along the axis as it lies on screen is the
//             slide, the angle it sweeps round the axis the turn. It follows
//             as placement previews (nothing of the model is built), stops
//             at the limits, and is one step for Undo when let go.
//   limited   a selected fit has a "Min" and a "Max" chip at the ends of its
//             arrow, typed like any number ("off" takes a limit away), and a
//             pill that puts a limit where the part stands now.
//
// Nothing here is free dragging and nothing snaps: a part moves by a fit's
// number, and the mouse is one more way of saying that number.
#include "MainWindow.hpp"

#include "AppearancePanel.hpp"
#include "Assist.hpp"
#include "Browser.hpp"
#include "Build.hpp"
#include "CommandPanel.hpp"
#include "SketchSession.hpp"
#include "Units.hpp"
#include "Viewport.hpp"

#include <BRepBndLib.hxx>
#include <Bnd_Box.hxx>

#include <QAction>
#include <QCoreApplication>
#include <QElapsedTimer>
#include <QRegularExpression>
#include <QTimer>

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace {

using Motion = fc::Document::FitMotion;
using FitInfo = fc::Document::FitInfo;

const char* const kValue[2] = {"value", "value2"};
const char* const kMin[2] = {"min", "min2"};
const char* const kMax[2] = {"max", "max2"};
const char* const kHasMin[2] = {"hasMin", "hasMin2"};
const char* const kHasMax[2] = {"hasMax", "hasMax2"};

QString figure(double v) {
  QString t = QString::number(v, 'f', 2);
  while (t.contains('.') && (t.endsWith('0') || t.endsWith('.'))) t.chop(1);
  return t == "-0" ? QString("0") : t;
}
bool typedNumber(const QString& text, double& out) {
  static const QRegularExpression number(QStringLiteral("^\\s*([-+]?(?:\\d+\\.?\\d*|\\.\\d+))\\s*(?:°|deg|mm|cm|m|in|ft)?\\s*$"));
  const auto m = number.match(text);
  if (!m.hasMatch()) return false;
  bool ok = false;
  out = m.captured(1).toDouble(&ok);
  return ok && std::isfinite(out);
}

int freedoms(Motion m) { return m == Motion::Fixed ? 0 : m == Motion::Both ? 2 : 1; }
bool isTurn(Motion m, int which) { return which == 0 && (m == Motion::Turn || m == Motion::Both); }
// A value as it is shown: degrees for a turn, the design's unit for a slide.
double shownOf(bool angle, double v) { return angle ? v * 180.0 / M_PI : units::show(v); }
double takenFrom(bool angle, double v) { return angle ? v * M_PI / 180.0 : units::take(v); }
QString unitOf(bool angle) { return angle ? QString::fromUtf8("°") : units::suffix().trimmed(); }

const FitInfo* fitIn(const std::vector<FitInfo>& all, fc::FeatureId id) {
  for (const auto& f : all)
    if (f.id == id) return &f;
  return nullptr;
}

// A fit's freedom as the canvas draws it, where the parts now stand.
Viewport::MotionMark markOf(const FitInfo& f, const fc::parts::Placements& where) {
  Viewport::MotionMark m;
  m.fit = f.id;
  m.kind = int(f.motion);                 // Fixed, Slide, Turn, Both: 0 to 3
  gp_Trsf at;
  if (const auto it = where.find(f.a); it != where.end()) at = it->second;
  m.at = f.onA.origin.Transformed(at);
  m.axis = f.onA.z.Transformed(at);
  m.ref = f.onA.x.Transformed(at);
  for (int k = 0; k < freedoms(f.motion); ++k) {
    const int slot = isTurn(f.motion, k) ? 0 : 1;
    m.now[slot] = f.used[k];
    m.hasMin[slot] = f.hasMin[k];
    m.hasMax[slot] = f.hasMax[k];
    m.min[slot] = f.min[k];
    m.max[slot] = f.max[k];
    m.held[slot] = f.held[k];
  }
  return m;
}

double dot(const QPointF& a, const QPointF& b) { return a.x() * b.x() + a.y() * b.y(); }
double len(const QPointF& a) { return std::hypot(a.x(), a.y()); }

// A part being dragged along its fit.
struct PartDrag {
  bool on = false, changed = false;
  fc::FeatureId fit = 0, body = 0;
  QPointF press;
  int n = 0;                              // freedoms driven: 1, or the 2 of a fit that does both
  int which[2] = {0, 0};
  bool angle[2] = {false, false};
  double from[2] = {0, 0}, used[2] = {0, 0};
  QPointF per[2];                         // how the grabbed point moves on screen, px per rad or mm
  // A turn seen face on: the angle the cursor sweeps round the axis.
  bool swept = false;
  QPointF centre;
  double sign = 1, lastAngle = 0, turned = 0;
} gDrag;

// A motion being played in the Fit card.
struct Play {
  int n = 0;
  double base[2] = {0, 0}, amp[2] = {0, 0};
  QElapsedTimer clock;
} gPlay;
constexpr int kPlayMs = 600;

// The step the open Fit card is making or changing, in the design as it is
// previewed: the one being edited, or the newest fit there is.
fc::FeatureId fitInCard(const fc::Document& doc, fc::FeatureId editing) {
  if (editing) return editing;
  fc::FeatureId last = 0;
  for (const auto& f : doc.features())
    if (f.kind == fc::FeatureKind::Fit) last = f.id;
  return last;
}

}  // namespace

// ------------------------------------------------------------------ set up

void MainWindow::buildFitMotion() {
  // The limits of the selected fit: a chip at each end of each freedom's arrow.
  for (int k = 0; k < 2; ++k)
    for (int e = 0; e < 2; ++e) {
      auto* chip = new SizeChip(myViewport);
      chip->setSigned(true);
      chip->setToolTip(e ? "Most: type it, or off" : "Least: type it, or off");
      liftCard(chip);
      connect(chip, &SizeChip::edited, this, [this, k, e](QString text) {
        build::whenIdle(this, [this, k, e, text] { applyFitLimit(k, e != 0, text); });
      }, Qt::QueuedConnection);
      myLimitChips[k][e] = chip;
    }
  // A limit put where the part stands now, and none at all.
  QAction* setMin = makeAction("Fit Min", "", [this] { setFitLimitHere(false); }, "The least: where the part is now");
  QAction* setMax = makeAction("Fit Max", "", [this] { setFitLimitHere(true); }, "The most: where the part is now");
  QAction* freeAct = makeAction("Fit Free", "", [this] { freeFit(); }, "No limits");
  myFitPill = new ActionPill(myViewport);
  liftCard(myFitPill);
  myFitPill->setActions({setMin, setMax, freeAct});
  myFitPill->hide();

  myPlayTimer = new QTimer(this);
  myPlayTimer->setInterval(16);
  connect(myPlayTimer, &QTimer::timeout, this, [this] {
    if (build::busy()) return;
    const double t = double(gPlay.clock.elapsed()) / kPlayMs;
    const bool over = t >= 1.0;
    const double s = over ? 0.0 : std::sin(2 * M_PI * t);
    // The card's own preview, with the fit moved on top of it. (Over: as it was.)
    std::function<void()> moved;
    if (!over)
      moved = [&] {
        if (fc::Feature* f = myDoc.feature(fitInCard(myDoc, myPanel->editing())))
          for (int k = 0; k < gPlay.n; ++k) f->setP(kValue[k], gPlay.base[k] + gPlay.amp[k] * s);
      };
    const bool shown = myPanel->previewWith(moved);
    if (over || !shown) myPlayTimer->stop();
  });

  // The card's preview has changed (or the card has opened or closed).
  connect(myPanel, &CommandPanel::changed, this, [this] { onFitCard(); });
  // The tree: a fit's row selects it, and a second click lets it go.
  connect(myBrowser, &Browser::fitPicked, this, [this](fc::FeatureId id) {
    if (!build::busy()) selectFit(id == myFitSelected ? 0 : id);
  });
  // Something of the model selected instead: the fit is let go.
  connect(myViewport, &Viewport::selectionChanged, this, [this] {
    if (myFitSelected && myViewport->hasSelection() && !build::busy()) selectFit(0);
  });
  // A part dragged along what its fit allows.
  myViewport->setPartDragger(
      [this](fc::FeatureId body, const gp_Pnt& grab, const QPointF& press, const QPointF& now) {
        return beginPartDrag(body, grab, press, now);
      },
      [this](const QPointF& now) { movePartDrag(now); }, [this](const QPointF& now) { endPartDrag(now); });
}

// ---------------------------------------------------------------- the marks

fc::FeatureId MainWindow::cardFit() const {
  if (!myPanel->running() || !myPanel->previewOk() || !myDoc.previewing()) return 0;
  const QStringList ids = myPanel->inputIds();
  if (!ids.contains("motion") || !ids.contains("lim")) return 0;
  const fc::FeatureId id = fitInCard(myDoc, myPanel->editing());
  const fc::Feature* f = myDoc.feature(id);
  return f && f->kind == fc::FeatureKind::Fit ? id : 0;
}

void MainWindow::onFitCard() {
  if (!myAssembledPill || build::busy()) return;
  const QStringList ids = myPanel->running() ? myPanel->inputIds() : QStringList();
  const bool card = ids.contains("motion") && ids.contains("lim");
  if (!card) {
    if (myCardMotion >= 0) { myCardMotion = -1; myPlayWaiting = false; updateMotion(); }
    return;
  }
  // A moving kind chosen: played once, as soon as there is a fit to play.
  const int motion = myPanel->args().choice("motion");
  if (myCardMotion < 0) myCardMotion = motion;
  else if (motion != myCardMotion) { myCardMotion = motion; myPlayWaiting = motion != 0; }
  if (motionPlaying()) return;                 // (its own previews come through here)
  updateMotion();
  if (myPlayWaiting && cardFit()) { myPlayWaiting = false; playFitMotion(); }
}

void MainWindow::updateMotion() {
  if (!myAssembledPill || !myFitPill || build::busy() || gDrag.on) return;
  const bool running = myPanel->running();
  const bool busy = mySketch->active() || running || myMeasuring || myViewport->pickingPlane() ||
                    (myAppearance && myAppearance->isOpen());
  const auto fits = myDoc.fits();
  const bool idle = !busy && myDoc.assembled() && !myDoc.previewing();

  // The selected fit, while it is there to be moved.
  const FitInfo* selected = idle ? fitIn(fits, myFitSelected) : nullptr;
  if (selected && (!selected->on || !selected->placed || selected->motion == Motion::Fixed)) selected = nullptr;
  if (!busy && myFitSelected && !fitIn(fits, myFitSelected)) myFitSelected = 0;

  // Whose freedom is drawn: the card's fit, else the one pointed at, else
  // the one selected.
  fc::FeatureId id = cardFit();
  const bool card = id != 0;
  if (!card && idle) id = myFitHover ? myFitHover : selected ? selected->id : 0;
  std::vector<Viewport::MotionMark> marks;
  if (const FitInfo* f = id ? fitIn(fits, id) : nullptr; f && f->placed && (card || f->on))
    marks.push_back(markOf(*f, myDoc.placements(true)));
  myMotionFit = marks.empty() ? 0 : id;
  myViewport->setMotionMarks(std::move(marks));

  // Its limits, on the model: a number at each end, or a dash for none.
  for (int k = 0; k < 2; ++k)
    for (int e = 0; e < 2; ++e) {
      SizeChip* chip = myLimitChips[k][e];
      const bool on = selected && k < freedoms(selected->motion);
      if (on) {
        const bool angle = isTurn(selected->motion, k);
        const bool has = e ? selected->hasMax[k] : selected->hasMin[k];
        const double v = e ? selected->max[k] : selected->min[k];
        chip->setSize(QString(), has ? figure(shownOf(angle, v)) : QString::fromUtf8("–"), has ? unitOf(angle) : QString(),
                      e ? "Max" : "Min");
      }
      if (chip->isVisibleTo(myViewport) != on) chip->setVisible(on);
    }
  if (myFitPill->isVisibleTo(myViewport) != bool(selected)) myFitPill->setVisible(bool(selected));
  placeFitLimits();
}

void MainWindow::placeFitLimits() {
  if (!myFitPill || build::busy()) return;
  const QSize v = myViewport->size();
  const auto& marks = myViewport->motionMarks();
  auto within = [&](QRect r) {
    r.moveLeft(std::clamp(r.left(), 8, std::max(8, v.width() - r.width() - 8)));
    r.moveTop(std::clamp(r.top(), 8, std::max(8, v.height() - r.height() - 8)));
    return r;
  };
  if (!marks.empty() && marks.front().fit == myFitSelected) {
    const Viewport::MotionMark& m = marks.front();
    const QPointF c = myViewport->toScreen(m.at);
    for (int k = 0; k < 2; ++k)
      for (int e = 0; e < 2; ++e) {
        SizeChip* chip = myLimitChips[k][e];
        if (!chip->isVisibleTo(myViewport)) continue;
        // Freedom k of the fit is the turn (drawn as slot 0) or the slide (slot 1).
        const int slot = m.kind == 1 || k == 1 ? 1 : 0;
        QPointF end;
        if (!myViewport->motionEnd(0, slot, e != 0, end)) continue;
        // Beyond the end of the arrow, away from the reference.
        QPointF out = end - c;
        const double far = len(out);
        out = far > 1e-6 ? out / far : QPointF(e ? 1 : -1, 0);
        const QPointF mid = end + out * (10 + std::max(chip->width(), chip->height()) / 2.0);
        QRect r(QPoint(int(mid.x()) - chip->width() / 2, int(mid.y()) - chip->height() / 2), chip->size());
        // Not on the fit's own number, nor on the other limit: beside them.
        for (std::size_t i = 0; i < myFitValues.size() && i < myFitChips.size(); ++i)
          if (myFitValues[i].fit == myFitSelected && myFitChips[i]->geometry().adjusted(-4, -4, 4, 4).intersects(r))
            r.moveLeft(e ? myFitChips[i]->geometry().right() + 8 : myFitChips[i]->geometry().left() - 8 - r.width());
        for (int k2 = 0; k2 < 2; ++k2)
          for (int e2 = 0; e2 < 2; ++e2) {
            const SizeChip* other = myLimitChips[k2][e2];
            if ((k2 < k || (k2 == k && e2 < e)) && other->isVisibleTo(myViewport) && other->geometry().adjusted(-4, -4, 4, 4).intersects(r))
              r.moveTop(other->geometry().bottom() + 6);
          }
        r = within(r);
        if (chip->pos() != r.topLeft()) chip->move(r.topLeft());
        chip->raise();
      }
  }
  if (myFitPill->isVisibleTo(myViewport)) {
    // Under the fit's number.
    QRect under;
    for (std::size_t i = 0; i < myFitValues.size() && i < myFitChips.size(); ++i)
      if (myFitValues[i].fit == myFitSelected) under = under.united(myFitChips[i]->geometry());
    myFitPill->adjustSize();
    if (under.isValid()) {
      const QRect r = within(QRect(QPoint(under.center().x() - myFitPill->width() / 2, under.bottom() + 8), myFitPill->size()));
      if (myFitPill->pos() != r.topLeft()) myFitPill->move(r.topLeft());
    }
    myFitPill->raise();
  }
}

void MainWindow::selectFit(fc::FeatureId id) {
  if (!myFitPill || build::busy()) return;
  const fc::Feature* f = id ? myDoc.feature(id) : nullptr;
  myFitSelected = f && f->kind == fc::FeatureKind::Fit ? id : 0;
  updateMotion();
}

void MainWindow::hoverFit(fc::FeatureId id) {
  if (!myFitPill || build::busy()) return;
  const fc::Feature* f = id ? myDoc.feature(id) : nullptr;
  const fc::FeatureId fit = f && f->kind == fc::FeatureKind::Fit ? id : 0;
  if (fit == myFitHover) return;
  myFitHover = fit;
  updateMotion();
}

// ------------------------------------------------------------------ playing

bool MainWindow::motionPlaying() const { return myPlayTimer && myPlayTimer->isActive(); }

bool MainWindow::playFitMotion(bool force) {
  if (!myPlayTimer) return false;
  if (!force) {
    // Not where what is on screen has to be the same every time.
    const QStringList args = QCoreApplication::arguments();
    if (qEnvironmentVariableIsSet("FACECAD_NO_MOTION_PLAY") || args.contains("--selftest") || args.contains("--shot")) return false;
  }
  const fc::FeatureId id = cardFit();
  const auto fits = myDoc.fits();
  const FitInfo* f = id ? fitIn(fits, id) : nullptr;
  if (!f || f->motion == Motion::Fixed || !f->placed) return false;
  // How far: through its range where it has limits; otherwise 15 degrees each
  // way, or a tenth of the part's size.
  double size = 0;
  {
    const fc::FeatureId part = f->b ? f->b : f->a;
    Bnd_Box box;
    for (const auto& b : myDoc.bodies())
      if (myDoc.partOf(b.id) == part && !b.shape.IsNull()) BRepBndLib::Add(b.shape, box);
    size = box.IsVoid() ? 50.0 : std::sqrt(box.SquareExtent());
  }
  gPlay = Play();
  gPlay.n = freedoms(f->motion);
  for (int k = 0; k < gPlay.n; ++k) {
    gPlay.base[k] = f->value[k];
    double reach = isTurn(f->motion, k) ? 15.0 * M_PI / 180.0 : 0.1 * size;
    if (f->hasMin[k] || f->hasMax[k])
      reach = std::max({f->hasMax[k] ? f->max[k] - f->used[k] : reach, f->hasMin[k] ? f->used[k] - f->min[k] : reach, 1e-6});
    gPlay.amp[k] = reach;
  }
  gPlay.clock.start();
  myPlayTimer->start();
  return true;
}

// ------------------------------------------------------------------- limits

namespace {

// Both ends of both freedoms of a fit, written as one step: the step's own
// numbers, and what its card opens on (so the card and the model agree).
bool writeLimits(MainWindow& w, const FitInfo& f, const bool hasMin[2], const double min[2], const bool hasMax[2],
                 const double max[2]) {
  fc::Document& doc = w.doc();
  for (int k = 0; k < freedoms(f.motion); ++k)
    if (hasMin[k] && hasMax[k] && min[k] > max[k]) { w.status("Min over Max"); return false; }
  const fc::FeatureId id = f.id;
  const Motion motion = f.motion;
  const fc::RecomputeReport rep = doc.transact("Fit limits", [&] {
    fc::Feature* g = doc.feature(id);
    if (!g) return;
    const bool carded = g->props.count("cmd") != 0;
    for (int k = 0; k < freedoms(motion); ++k) {
      g->setP(kHasMin[k], hasMin[k] ? 1 : 0);
      g->setP(kHasMax[k], hasMax[k] ? 1 : 0);
      g->setP(kMin[k], min[k]);
      g->setP(kMax[k], max[k]);
      if (!carded) continue;
      auto number = [](double v) { char b[64]; std::snprintf(b, sizeof b, "%.17g", v); return std::string(b); };
      g->props[k == 0 ? "arg.lim" : "arg.lim2"] = std::to_string((hasMin[k] ? 1 : 0) + (hasMax[k] ? 2 : 0));
      const char* least = k == 1 ? "arg.smin2" : isTurn(motion, k) ? "arg.tmin" : "arg.smin";
      const char* most = k == 1 ? "arg.smax2" : isTurn(motion, k) ? "arg.tmax" : "arg.smax";
      g->props[least] = number(min[k]);
      g->props[most] = number(max[k]);
    }
  });
  w.status(rep.ok ? QString("Limits") : QString("Limits could not be done: %1").arg(QString::fromStdString(rep.error)));
  w.refreshAll();
  return rep.ok;
}

}  // namespace

bool MainWindow::setFitLimit(fc::FeatureId fit, int which, bool most, bool on, double value) {
  if (mySketch->active() || myPanel->running() || build::busy() || myDoc.previewing() || !std::isfinite(value)) return false;
  const auto fits = myDoc.fits();
  const FitInfo* f = fitIn(fits, fit);
  if (!f || which < 0 || which >= freedoms(f->motion)) return false;
  bool hasMin[2] = {f->hasMin[0], f->hasMin[1]}, hasMax[2] = {f->hasMax[0], f->hasMax[1]};
  double min[2] = {f->min[0], f->min[1]}, max[2] = {f->max[0], f->max[1]};
  (most ? hasMax : hasMin)[which] = on;
  if (on) (most ? max : min)[which] = value;
  return writeLimits(*this, *f, hasMin, min, hasMax, max);
}

bool MainWindow::applyFitLimit(int which, bool most, const QString& text) {
  const auto fits = myDoc.fits();
  const FitInfo* f = fitIn(fits, myFitSelected);
  if (!f || which < 0 || which >= freedoms(f->motion)) return false;
  const QString t = text.trimmed().toLower();
  if (t.isEmpty() || t == "off" || t == "none" || t == "free" || t == "-" || t == QString::fromUtf8("–"))
    return setFitLimit(f->id, which, most, false, 0);
  double typed = 0;
  if (!typedNumber(text, typed)) {
    status("Not a number");
    updateMotion();
    return false;
  }
  return setFitLimit(f->id, which, most, true, takenFrom(isTurn(f->motion, which), typed));
}

bool MainWindow::setFitLimitHere(bool most) {
  if (mySketch->active() || myPanel->running() || build::busy() || myDoc.previewing()) return false;
  const auto fits = myDoc.fits();
  const FitInfo* f = fitIn(fits, myFitSelected);
  if (!f || f->motion == Motion::Fixed) { status("Select a fit"); return false; }
  bool hasMin[2] = {f->hasMin[0], f->hasMin[1]}, hasMax[2] = {f->hasMax[0], f->hasMax[1]};
  double min[2] = {f->min[0], f->min[1]}, max[2] = {f->max[0], f->max[1]};
  for (int k = 0; k < freedoms(f->motion); ++k) {
    (most ? hasMax : hasMin)[k] = true;
    (most ? max : min)[k] = f->used[k];
    // (The other end gives way where it would now be on the wrong side.)
    if (hasMin[k] && hasMax[k] && min[k] > max[k]) (most ? min : max)[k] = f->used[k];
  }
  return writeLimits(*this, *f, hasMin, min, hasMax, max);
}

bool MainWindow::freeFit() {
  if (mySketch->active() || myPanel->running() || build::busy() || myDoc.previewing()) return false;
  const auto fits = myDoc.fits();
  const FitInfo* f = fitIn(fits, myFitSelected);
  if (!f || f->motion == Motion::Fixed) { status("Select a fit"); return false; }
  const bool none[2] = {false, false};
  const double min[2] = {f->min[0], f->min[1]}, max[2] = {f->max[0], f->max[1]};
  return writeLimits(*this, *f, none, min, none, max);
}

// ----------------------------------------------------------------- dragging

bool MainWindow::beginPartDrag(fc::FeatureId body, const gp_Pnt& grab, const QPointF& press, const QPointF& now) {
  if (!myFitPill || build::busy() || mySketch->active() || myPanel->running() || myMeasuring || myDoc.previewing() ||
      !myDoc.assembled() || (myAppearance && myAppearance->isOpen()))
    return false;
  const auto fits = myDoc.fits();
  bool any = false;
  for (const auto& f : fits) any = any || (f.on && f.placed);
  if (!any) return false;                       // a design with no fit: a drag is the box it always was

  // Where on the body the press was, and how each freedom of each moving fit
  // would carry that point across the screen: tried, not worked out, so a
  // part moved by a fit further up the chain is found as well.
  const gp_Pnt onBody = grab.Transformed(myViewport->shownPlacement(body).Inverted());
  const QPointF p0 = myViewport->toScreen(grab);
  struct Way { const FitInfo* fit; int which; bool angle; QPointF per; };
  std::vector<Way> ways;
  for (const auto& f : fits) {
    if (!f.on || !f.placed || f.motion == Motion::Fixed) continue;
    for (int k = 0; k < freedoms(f.motion); ++k) {
      const bool angle = isTurn(f.motion, k);
      const double h = angle ? 0.02 : std::max(10.0 * myViewport->pixelSize(), 1e-6);
      for (const double side : {1.0, -1.0}) {
        gp_Pnt p;
        const fc::FeatureId id = f.id;
        const double to = f.used[k] + side * h;
        myDoc.beginPreview([&] { myDoc.setFitValue(id, k, to); });
        p = onBody.Transformed(myDoc.bodyPlacement(body, true));
        myDoc.endPreview();
        const QPointF moved = (myViewport->toScreen(p) - p0) / (side * h);
        if (len(moved) * h > 0.05) { ways.push_back({&f, k, angle, moved}); break; }   // (at a limit one side is held: the other is tried)
      }
    }
  }
  if (ways.empty()) {
    status("Fixed");
    return false;
  }
  // Of several, the one the cursor is moving along.
  const QPointF delta = now - press;
  const Way* best = nullptr;
  double most = -1;
  for (const Way& w : ways) {
    const double along = std::fabs(dot(delta, w.per)) / std::max(len(w.per), 1e-12);
    if (along > most) { most = along; best = &w; }
  }
  gDrag = PartDrag();
  gDrag.on = true;
  gDrag.fit = best->fit->id;
  gDrag.body = body;
  gDrag.press = press;
  for (const Way& w : ways) {
    if (w.fit != best->fit || gDrag.n >= 2) continue;       // a fit that does both is driven both ways
    const int i = gDrag.n++;
    gDrag.which[i] = w.which;
    gDrag.angle[i] = w.angle;
    gDrag.from[i] = gDrag.used[i] = w.fit->used[w.which];
    gDrag.per[i] = w.per;
    if (w.angle) {
      // Seen from along its axis, a turn is the angle the cursor sweeps
      // round it; seen from the side it is the cursor's travel across.
      const Viewport::MotionMark m = markOf(*w.fit, myDoc.placements(true));
      const QPointF c = myViewport->toScreen(m.at);
      const double facing = std::fabs(gp_Vec(m.axis).Dot(gp_Vec(myViewport->viewDirection())));
      if (facing > 0.35 && len(p0 - c) > 12.0) {
        gDrag.swept = true;
        gDrag.centre = c;
        const QPointF r = p0 - c;
        gDrag.sign = r.x() * w.per.y() - r.y() * w.per.x() >= 0 ? 1.0 : -1.0;
        gDrag.lastAngle = std::atan2(press.y() - c.y(), press.x() - c.x());
      }
    }
  }
  myFitSelected = gDrag.fit;
  myFitHover = 0;
  for (int k = 0; k < 2; ++k)
    for (int e = 0; e < 2; ++e) myLimitChips[k][e]->hide();
  myFitPill->hide();
  movePartDrag(now);
  return true;
}

void MainWindow::movePartDrag(const QPointF& now) {
  if (!gDrag.on || build::busy() || myDoc.previewing()) return;
  const QPointF delta = now - gDrag.press;
  int slide = -1, turn = -1;
  for (int i = 0; i < gDrag.n; ++i) (gDrag.angle[i] ? turn : slide) = i;
  double want[2] = {gDrag.from[0], gDrag.from[1]};
  QPointF along;
  if (slide >= 0) {
    // The cursor's travel along the axis as it lies on screen.
    const double per = len(gDrag.per[slide]);
    along = gDrag.per[slide] / per;
    want[slide] = gDrag.from[slide] + dot(delta, along) / per;
  }
  if (turn >= 0) {
    if (gDrag.swept) {
      const double a = std::atan2(now.y() - gDrag.centre.y(), now.x() - gDrag.centre.x());
      double d = a - gDrag.lastAngle;
      while (d > M_PI) d -= 2 * M_PI;
      while (d < -M_PI) d += 2 * M_PI;
      gDrag.turned += d;
      gDrag.lastAngle = a;
      want[turn] = gDrag.from[turn] + gDrag.sign * gDrag.turned;
    } else {
      // (Beside a slide, only the travel that is not along the slide.)
      QPointF across = gDrag.per[turn], rest = delta;
      if (slide >= 0) { across -= along * dot(across, along); rest -= along * dot(rest, along); }
      const double per = len(across);
      if (per > 1e-6) want[turn] = gDrag.from[turn] + dot(rest, across / per) / per;
    }
  }
  // Round figures: whole degrees, tenths of the design's unit.
  for (int i = 0; i < gDrag.n; ++i) {
    const double shown = shownOf(gDrag.angle[i], want[i]);
    want[i] = takenFrom(gDrag.angle[i], gDrag.angle[i] ? std::round(shown) : std::round(shown * 10.0) / 10.0);
  }
  // The parts as they would stand: shown, the design put back at once.
  const fc::FeatureId fit = gDrag.fit;
  myDoc.beginPreview([&] {
    for (int i = 0; i < gDrag.n; ++i) myDoc.setFitValue(fit, gDrag.which[i], want[i]);
  });
  myViewport->showPlacements();
  std::vector<Viewport::MotionMark> marks;
  bool held[2] = {false, false};
  {
    const auto fits = myDoc.fits();
    if (const FitInfo* f = fitIn(fits, fit)) {
      for (int i = 0; i < gDrag.n; ++i) {
        gDrag.used[i] = f->used[gDrag.which[i]];
        held[i] = f->held[gDrag.which[i]];
      }
      marks.push_back(markOf(*f, myDoc.placements(true)));
    }
  }
  myDoc.endPreview();
  myMotionFit = marks.empty() ? 0 : fit;
  myViewport->setMotionMarks(std::move(marks));
  // The number follows, and says when a limit holds it.
  for (std::size_t j = 0; j < myFitValues.size() && j < myFitChips.size(); ++j)
    for (int i = 0; i < gDrag.n; ++i)
      if (myFitValues[j].fit == fit && myFitValues[j].which == gDrag.which[i]) {
        myFitChips[j]->setSize(QString(), figure(shownOf(gDrag.angle[i], gDrag.used[i])), myFitValues[j].unit, myFitValues[j].tag);
        myFitChips[j]->setWarn(held[i]);
      }
  gDrag.changed = false;
  for (int i = 0; i < gDrag.n; ++i) gDrag.changed = gDrag.changed || std::fabs(gDrag.used[i] - gDrag.from[i]) > 1e-12;
}

void MainWindow::endPartDrag(const QPointF&) {
  if (!gDrag.on) return;
  const PartDrag d = gDrag;
  gDrag.on = false;
  if (build::busy()) return;
  if (!d.changed) {
    // Let go where it began: as it was.
    myViewport->showPlacements();
    updateFits(false);
    return;
  }
  // Where it was let go, as one step: at a limit, the limit.
  fc::RecomputeReport rep;
  if (d.n == 1) {
    rep = myDoc.setFitValue(d.fit, d.which[0], d.used[0]);
  } else {
    rep = myDoc.transact("Move fit", [&] {
      if (fc::Feature* f = myDoc.feature(d.fit))
        for (int i = 0; i < d.n; ++i) f->setP(kValue[d.which[i]], d.used[i]);
    });
  }
  const fc::Feature* step = myDoc.feature(d.fit);
  QStringList said;
  for (int i = 0; i < d.n; ++i)
    said << figure(shownOf(d.angle[i], d.used[i])) + (d.angle[i] ? unitOf(true) : " " + unitOf(false));
  const QString label = QString("%1 = %2").arg(step ? QString::fromStdString(step->name) : QString("Fit"), said.join(", "));
  status(rep.ok ? label : QString("%1 could not be done: %2").arg(label, QString::fromStdString(rep.error)));
  refreshAll();
}
