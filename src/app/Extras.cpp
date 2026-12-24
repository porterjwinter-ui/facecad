// Ten small things that put the work where the cursor is (the canvas boards
// numbered 3 to 12):
//
//   pull         an arrow on the one flat face selected, when a size of the
//                design ends at it: drag it and THAT size changes (never a
//                new step)
//   link         with a number field in hand, a click on the model puts that
//                edge's size in the field -- by name, where it has one
//   glow         the step pointed at in the timeline lights what it made
//   gaps         in a sketch, two loose ends that nearly meet are marked with
//                how far apart they are, and one press joins them
//   peek         hold Z: the part is sliced where the cursor is; the wheel
//                moves the slice; let go and it is whole
//   name         a size on the model is given a name where it sits
//   copy         a step copied in the timeline is made again on what is
//                selected, with the values it had
//   mirror       a switch: the design is kept mirrored about a plane, the
//                mirror staying the last step whatever is added
//   print        a lamp that counts what will not 3D print well, and shows it
//
// (A broken step's card says what it lost in the words of its error; drawing
// the lost edge where it was needs the model from before the break, which is
// not kept.)
#include "MainWindow.hpp"
#include "Build.hpp"

#include "Assist.hpp"
#include "AppearancePanel.hpp"
#include "CommandPanel.hpp"
#include "CommandRegistry.hpp"
#include "Refs.hpp"
#include "SketchSession.hpp"
#include "Theme.hpp"
#include "Timeline.hpp"
#include "Units.hpp"
#include "Viewport.hpp"
#include "commands/Frames.hpp"

#include <QApplication>
#include <QPushButton>
#include <QRegularExpression>
#include <QTimer>

#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepBndLib.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <BRep_Builder.hxx>
#include <Bnd_Box.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>
#include <gp_Pln.hxx>

#include <algorithm>
#include <cmath>

namespace {

QString trimmed(double v, int places) {
  QString s = QString::number(v, 'f', places);
  if (s.contains('.')) {
    while (s.endsWith('0')) s.chop(1);
    if (s.endsWith('.')) s.chop(1);
  }
  return s;
}

bool idle(const MainWindow& w) {
  return !w.sketchSession()->active() && !w.panel()->running() && !w.measuring() && !w.viewport()->pickingPlane() &&
         !(w.appearancePanel() && w.appearancePanel()->isOpen());
}

}  // namespace

// ----------------------------------------------------------------------- pull

// The arrow never makes a step of its own. It is a way of changing a size
// the design already has: the distance of the extrude that ends at this face,
// the sketch dimension this face is at the end of. It appears only when one
// of the sizes shown for the face runs square to it -- so a face nothing
// sizes that way has no arrow, and cannot be moved.
void MainWindow::updatePull() {
  if (myPanel->running()) { myPullOn = false; return; }       // the handles are the command's
  bool on = false;
  const auto& keys = myViewport->selectionKeys();
  TopoDS_Shape shape;
  if (idle(*this) && keys.size() == 1 && refs::isCell(keys.front()) && keys.front().kind == fc::Kind::Face &&
      myViewport->shownPlacement(keys.front()).Form() == gp_Identity &&      // (not on a part the fits have moved)
      myViewport->shapeOf(keys.front(), shape) && shape.ShapeType() == TopAbs_FACE) {
    try {
      if (BRepAdaptor_Surface(TopoDS::Face(shape)).GetType() == GeomAbs_Plane &&
          cmd::frames::faceFrame(myDoc.body(), keys.front(), myPullAt, myPullDir)) {
        // Asked once for a face as it stands, not at every refresh.
        QString asked = QString::number(qHash(QByteArray(reinterpret_cast<const char*>(&keys.front()), sizeof(fc::ElementKey))));
        for (const SizeRef& s : mySizes) asked += "|" + s.tag + "=" + s.value;
        if (asked == myPullAsked) {
          on = myPullFound;
        } else {
          myPullAsked = asked;
          for (std::size_t i = 0; i < mySizes.size() && !on; ++i) {
            const SizeRef& s = mySizes[i];
            if (!s.span || s.angle || s.mm <= 1e-9 || myDoc.marker() != 0) continue;
            const gp_Vec run(s.a, s.b);
            if (run.Magnitude() < 1e-9 || !run.IsParallel(gp_Vec(myPullDir), 1e-3)) continue;
            // Which way does THIS face go when the size grows? Tried, on the
            // design built only as far as the step that made the face: the
            // size a little bigger, and where the face is then. A face that
            // stays where it is (the other end is the one that moves) has no
            // arrow; one that moves is followed by the arrow exactly, so it
            // goes the way it is dragged, as far as it is dragged.
            const double more = std::max(0.5, s.mm * 0.05);
            const std::string bigger = trimmed(units::show(s.mm + more), 6).toStdString();
            const std::size_t at = mySizesStep ? myDoc.indexOf(mySizesStep) : myDoc.features().size();
            const fc::ElementKey key = keys.front();
            gp_Pnt then;
            gp_Dir n;
            bool found = false;
            QString why;
            const fc::RecomputeReport rep = myDoc.beginPreview([&] {
              editSize(s, bigger, why);
              if (at + 1 < myDoc.features().size()) myDoc.setMarker(at + 1);
            });
            if (rep.ok && why.isEmpty() && !myDoc.body().isNull()) found = cmd::frames::faceFrame(myDoc.body(), key, then, n);
            myDoc.endPreview();
            if (!found) continue;
            const double moved = gp_Vec(myPullAt, then).Dot(gp_Vec(myPullDir));
            if (std::abs(moved) < 1e-4 * more) continue;
            myPullGain = more / moved;
            myPullSize = i;
            on = true;
          }
          myPullFound = on;
        }
      }
    } catch (...) {
    }
  }
  if (on) {
    Viewport::HandleSpec h;
    h.type = cmd::Manipulator::Type::Linear;
    h.frame.origin = myPullAt;
    h.frame.dir = myPullDir;
    h.value = 0;
    myViewport->setHandles({h});
  } else if (myPullOn) {
    myViewport->setHandles({});
  }
  if (!on && (keys.size() != 1 || !idle(*this))) myPullAsked.clear();
  myPullOn = on;
}

void MainWindow::onPullDragged(double v, bool finished) {
  if (!myPullOn || myPanel->running() || myPullSize >= mySizes.size()) return;
  // The size it stands for, that much bigger or smaller.
  const double to = std::max(0.01, mySizes[myPullSize].mm + v * myPullGain);
  const QString text = trimmed(units::show(to), units::places());
  if (!finished) {
    myViewport->setHandleText(0, text + units::suffix());
    previewSize(myPullSize, text);
    return;
  }
  if (std::abs(v) < 1e-6) {
    if (mySizeTimer) mySizeTimer->stop();
    myViewport->setGhostQuick(false);
    myViewport->setGhost(TopoDS_Shape());
    return;
  }
  applySize(myPullSize, text);
}

bool MainWindow::pullBy(double v) {
  if (!myPullOn) return false;
  onPullDragged(v, true);
  return true;
}

// ----------------------------------------------------------------------- link

// What a click on an edge puts in a number field: the NAME of whatever that
// edge's length comes from, so the field is tied to it and follows when it
// changes. A sketch dimension has a name already (Sketch1_d2). A size of a
// step (a box's width, an extrude's distance) has none until it is wanted:
// it is then made a parameter of the design, named after the step, and the
// step is tied to that parameter -- one change, of its own, before the
// command goes on. An edge whose length nothing in the design sets gives
// just its length.
QString MainWindow::linkFor(const fc::ElementKey& k) {
  TopoDS_Shape shape;
  if (!refs::isCell(k) || k.kind != fc::Kind::Edge || !myViewport->shapeOf(k, shape) || shape.IsNull()) return QString();
  // Where its length comes from: the same working out as the sizes shown on
  // a selected edge, done for this one and put back.
  const std::vector<SizeRef> shown = mySizes;
  const gp_Pnt from = mySizesFrom;
  const fc::FeatureId step = mySizesStep;
  mySizes.clear();
  fillSizes(k, shape);
  const std::vector<SizeRef> found = mySizes;
  mySizes = shown;
  mySizesFrom = from;
  mySizesStep = step;

  for (const SizeRef& s : found) {
    if (s.angle) continue;
    if (s.dim) {
      const fc::Feature* sf = myDoc.feature(s.feature);
      const auto* c = sf && sf->sketch ? sf->sketch->constraint(s.dim) : nullptr;
      if (c && !c->name.empty()) return QString::fromStdString(sf->name + "_" + c->name);
      continue;
    }
    const fc::Feature* f = myDoc.feature(s.feature);
    if (!f) continue;
    static const QRegularExpression word("^[A-Za-z][A-Za-z0-9_]*$");
    for (const auto& q : f->params) {
      if (q.name != s.param) continue;
      // Tied to a name already: that name.
      if (word.match(QString::fromStdString(q.expression)).hasMatch()) return QString::fromStdString(q.expression);
    }
    // A name for it: the step's and the size's, made fit to be one.
    QString name = QString::fromStdString(f->name + "_" + s.param);
    name.replace(QRegularExpression("[^A-Za-z0-9_]"), "_");
    if (!word.match(name).hasMatch()) name.prepend("p_");
    for (const auto& u : myDoc.userParameters())
      if (QString::fromStdString(u.name) == name) name += "_" + QString::number(f->id);
    QString why;
    const fc::RecomputeReport rep = myDoc.transact(("name " + name).toStdString(), [&] {
      why = QString::fromStdString(myDoc.setUserParameter(name.toStdString(), s.value.toStdString()));
      if (why.isEmpty()) why = QString::fromStdString(myDoc.setParamExpression(s.feature, s.param, name.toStdString()));
    });
    if (why.isEmpty() && rep.ok) return name;
    break;
  }
  // Nothing in the design sets it: its length, as a number.
  try {
    BRepAdaptor_Curve c(TopoDS::Edge(shape));
    const double size = c.GetType() == GeomAbs_Circle ? c.Circle().Radius()
                                                      : c.Value(c.FirstParameter()).Distance(c.Value(c.LastParameter()));
    return size > 1e-9 ? trimmed(units::show(size), units::places()) : QString();
  } catch (...) {
    return QString();
  }
}

// ----------------------------------------------------------------------- glow

void MainWindow::glowStep(fc::FeatureId id) {
  hoverFit(id);                    // a fit pointed at shows what it lets its part do (Fits.cpp)
  if (!id || myDoc.body().isNull() || mySketch->active() || myPanel->running()) {
    if (!myPrintShown) myViewport->setGlow(TopoDS_Shape());
    return;
  }
  BRep_Builder bb;
  TopoDS_Compound all;
  bb.MakeCompound(all);
  int n = 0;
  for (const auto& k : myDoc.body().keys()) {
    if (k.kind != fc::Kind::Face || myDoc.makerOf(k) != id) continue;
    TopoDS_Shape s;
    if (myViewport->shapeOf(k, s)) { bb.Add(all, s); ++n; }
  }
  myPrintShown = false;
  myViewport->setGlow(n ? TopoDS_Shape(all) : TopoDS_Shape(), QColor(theme::kAccent));
}

// ----------------------------------------------------------------------- gaps

void MainWindow::updateGaps() {
  struct Gap { fc::sketch::EntityId a, b; int pa, pb; double u, v, d; };
  std::vector<Gap> gaps;
  auto* sk = mySketch->active() ? mySketch->sketch() : nullptr;
  if (sk && mySketch->tool() == SketchTool::Select && !mySketch->dragging() && !mySketchPanelKind) {
    using G = fc::sketch::GeomType;
    struct End { fc::sketch::EntityId id; int part; double u, v; bool loose = true; };
    std::vector<End> ends;
    double lo[2] = {1e300, 1e300}, hi[2] = {-1e300, -1e300};
    for (const auto& e : sk->entities()) {
      if (e.construction || e.centerline || !e.projected.empty() || (e.type != G::Line && e.type != G::Arc)) continue;
      for (int part = 0; part < 2; ++part) {
        End p{e.id, part, 0, 0};
        if (!sk->pointAt(e.id, part, p.u, p.v)) continue;
        lo[0] = std::min(lo[0], p.u); hi[0] = std::max(hi[0], p.u);
        lo[1] = std::min(lo[1], p.v); hi[1] = std::max(hi[1], p.v);
        ends.push_back(p);
      }
    }
    // An end is loose when no other end is on it.
    for (std::size_t i = 0; i < ends.size(); ++i)
      for (std::size_t j = 0; j < ends.size(); ++j)
        if (i != j && std::hypot(ends[i].u - ends[j].u, ends[i].v - ends[j].v) < 1e-6) ends[i].loose = false;
    // Two loose ends that nearly meet are a gap someone did not mean.
    const double reach = ends.empty() ? 0 : std::max(0.5, 0.03 * std::hypot(hi[0] - lo[0], hi[1] - lo[1]));
    std::vector<bool> used(ends.size(), false);
    for (std::size_t i = 0; i < ends.size() && gaps.size() < 4; ++i) {
      if (!ends[i].loose || used[i]) continue;
      std::size_t best = ends.size();
      double near = reach;
      for (std::size_t j = i + 1; j < ends.size(); ++j) {
        if (!ends[j].loose || used[j] || ends[j].id == ends[i].id) continue;
        const double d = std::hypot(ends[i].u - ends[j].u, ends[i].v - ends[j].v);
        if (d < near) { near = d; best = j; }
      }
      if (best == ends.size()) continue;
      used[i] = used[best] = true;
      gaps.push_back({ends[i].id, ends[best].id, ends[i].part, ends[best].part,
                      (ends[i].u + ends[best].u) / 2, (ends[i].v + ends[best].v) / 2, near});
    }
  }
  while (myGapChips.size() < gaps.size()) {
    auto* b = new QPushButton(myViewport);
    b->setCursor(Qt::PointingHandCursor);
    b->setFocusPolicy(Qt::NoFocus);
    theme::sheet(b, [] {
      return QString("QPushButton { background:%1; color:%2; border:1px solid %2; border-radius:10px; padding:4px 10px;"
                     " font-size:12px; } QPushButton:hover { background:%2; color:white; }")
          .arg(theme::kSurface, theme::kError);
    });
    // Drawn with Qt Quick, by a face that lies over it (Qml.hpp): outlined
    // in the error colour, and filled with it under the mouse.
    new SheetFace(b, 10, [b](QWidget*, face::Paint& p) {
      const bool hot = b->underMouse();
      p.sheet["fill"] = QString(hot ? theme::kError : theme::kSurface);
      p.sheet["line"] = QString(theme::kError);
      p.text(p.of(b), b->text(), hot ? "#ffffff" : theme::kError, 12, 400, Qt::AlignCenter);
      return true;
    });
    liftCard(b);
    const std::size_t i = myGapChips.size();
    connect(b, &QPushButton::clicked, this, [this, i] { build::whenIdle(this, [this, i] {
      if (i >= myGaps.size() || !mySketch->active()) return;
      const auto g = myGaps[i];
      if (mySketch->joinPoints(g.a, g.pa, g.b, g.pb)) status("Gap closed");
      myViewport->update();
    }); }, Qt::QueuedConnection);
    myGapChips.push_back(b);
  }
  myGaps.clear();
  for (const Gap& g : gaps) myGaps.push_back({g.a, g.b, g.pa, g.pb, g.u, g.v});
  for (std::size_t i = 0; i < myGapChips.size(); ++i) {
    if (i < gaps.size()) {
      myGapChips[i]->setText(QString("gap %1   Close").arg(trimmed(units::show(gaps[i].d), 3)));
      myGapChips[i]->adjustSize();
      myGapChips[i]->show();
    } else {
      myGapChips[i]->hide();
    }
  }
  placeGaps();
}

void MainWindow::placeGaps() {
  if (!mySketch->active()) return;
  for (std::size_t i = 0; i < myGaps.size() && i < myGapChips.size(); ++i) {
    if (!myGapChips[i]->isVisibleTo(myViewport)) continue;
    const QPointF at = myViewport->toScreen(mySketch->plane().to3d(myGaps[i].u, myGaps[i].v));
    const QPoint to(int(at.x()) + 14, int(at.y()) + 12);
    if (myGapChips[i]->pos() != to) myGapChips[i]->move(to);
    myGapChips[i]->raise();
  }
}

// ----------------------------------------------------------------------- peek

void MainWindow::peek(bool on) {
  if (on == myPeekOn) return;
  if (on) {
    if (!idle(*this) || myDoc.body().isNull()) return;
    // Across the way you are looking, along the nearest of the three axes,
    // so the cut face is the one turned to you; where the cursor is on the
    // part, or through its middle.
    const gp_Dir look = myViewport->viewDirection();
    const double ax[3] = {std::abs(look.X()), std::abs(look.Y()), std::abs(look.Z())};
    const int k = ax[0] >= ax[1] && ax[0] >= ax[2] ? 0 : ax[1] >= ax[2] ? 1 : 2;
    const double sign = (k == 0 ? look.X() : k == 1 ? look.Y() : look.Z()) >= 0 ? 1.0 : -1.0;
    myPeekDir = gp_Dir(k == 0 ? sign : 0, k == 1 ? sign : 0, k == 2 ? sign : 0);
    Bnd_Box box;
    BRepBndLib::Add(myDoc.body().shape(), box);
    double x0, y0, z0, x1, y1, z1;
    box.Get(x0, y0, z0, x1, y1, z1);
    myPeekStep = std::max(0.05, std::sqrt(box.SquareExtent()) / 60.0);
    myPeekAt = myViewport->hasHover() ? myViewport->hoverPoint() : gp_Pnt((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2);
    myPeekOn = true;
    myViewport->setSection(true, gp_Pln(myPeekAt, myPeekDir));
    status("Slice on");
  } else {
    myPeekOn = false;
    myViewport->setSection(false);
    status(QString());
  }
}

void MainWindow::peekScroll(int notches) {
  if (!myPeekOn || !notches) return;
  myPeekAt.Translate(gp_Vec(myPeekDir) * (myPeekStep * notches));
  myViewport->setSection(true, gp_Pln(myPeekAt, myPeekDir));
}

// ----------------------------------------------------------------------- name

bool MainWindow::nameSize(std::size_t index, const QString& name) {
  if (index >= mySizes.size() || mySketch->active() || myPanel->running()) return false;
  const SizeRef s = mySizes[index];
  const QString n = name.trimmed();
  static const QRegularExpression ok("^[A-Za-z][A-Za-z0-9_]*$");
  if (s.angle) { status("Only lengths can be named"); return false; }
  if (!ok.match(n).hasMatch() || fc::sketch::isReservedName(n.toStdString())) {
    status(QString("\"%1\" cannot be a name").arg(n));
    return false;
  }
  QString why;
  // The name is a parameter of the design holding the size as it is now, and
  // the size is tied to it: change either and the other follows.
  const fc::RecomputeReport rep = myDoc.transact(("name " + n).toStdString(), [&] {
    why = QString::fromStdString(myDoc.setUserParameter(n.toStdString(), s.value.toStdString()));
    if (!why.isEmpty()) return;
    editSize(s, n.toStdString(), why);
  });
  const bool done = why.isEmpty() && rep.ok;
  status(done ? QString("%1 = %2 %3.").arg(n, s.value, s.unit)
              : QString("%1 could not be named: %2.").arg(s.tag, why.isEmpty() ? QString::fromStdString(rep.error) : why));
  refreshAll();
  return done;
}

// ----------------------------------------------------------------------- copy

void MainWindow::copyStep() {
  const fc::Feature* f = myDoc.feature(myTimeline->selected());
  if (!f) { status("Point at a step first"); return; }
  if (!f->props.count("cmd")) { status(QString::fromStdString(f->name) + " cannot be copied"); return; }
  myCopiedStep = f->id;
  status(QString("%1 copied").arg(QString::fromStdString(f->name)));
}

bool MainWindow::pasteStep() {
  const fc::Feature* f = myDoc.feature(myCopiedStep);
  if (!f || mySketch->active() || myPanel->running()) { status("Nothing copied"); return false; }
  if (!myViewport->hasSelection()) { status("Select a place first"); return false; }
  closeAppearance();
  const QString name = QString::fromStdString(f->name);
  if (!myPanel->startLike(f->id)) { status(name + " cannot go there"); return false; }
  if (myPanel->running()) {
    // It wants something the selection did not give: its panel says what.
    if (auto it = f->props.find("cmd"); it != f->props.end())
      if (const cmd::Def* d = cmd::Registry::instance().find(QString::fromStdString(it->second))) armCommand(action(d->name));
  }
  return true;
}

// --------------------------------------------------------------------- mirror

fc::FeatureId MainWindow::mirrorStep() const {
  const fc::FeatureId id = fc::FeatureId(QString::fromStdString(myDoc.prop("symmetry.step")).toULongLong());
  return id && myDoc.feature(id) ? id : 0;
}

void MainWindow::setMirror(int plane) {
  if (mySketch->active() || myPanel->running()) return;
  const fc::FeatureId had = mirrorStep();
  static const char* const kNames[] = {"", "YZ", "XZ", "XY"};
  if (plane <= 0) {
    // Off: the design stays mirrored as it is; new steps are no longer.
    if (had) applyAndRefresh("Mirror off", [this] { myDoc.setProp("symmetry.step", ""); myDoc.setProp("symmetry.plane", ""); });
  } else if (myDoc.body().isNull()) {
    status("Nothing to mirror");
  } else {
    const gp_Dir n(plane == 1 ? 1 : 0, plane == 2 ? 1 : 0, plane == 3 ? 1 : 0);
    applyAndRefresh(QString("Mirror about %1").arg(kNames[plane]), [&] {
      if (had) myDoc.removeFeature(had, false);
      const fc::FeatureId id = myDoc.addMirror(gp_Pnt(0, 0, 0), n);
      myDoc.setProp("symmetry.step", std::to_string(id));
      myDoc.setProp("symmetry.plane", kNames[plane]);
    });
  }
  updateMirror();
}

// The mirror is the last step, whatever was added after it.
void MainWindow::keepMirrorLast() {
  const fc::FeatureId id = mirrorStep();
  if (!id || myDoc.features().empty() || myDoc.features().back().id == id || myDoc.marker() != 0) return;
  std::string why;
  bool moved = true;
  const auto rep = myDoc.transact("mirror last", [&] { moved = myDoc.moveFeature(id, myDoc.features().size() - 1, &why); });
  if (!moved || !rep.ok) status(QString("Mirror could not follow: %1").arg(QString::fromStdString(why.empty() ? rep.error : why)));
  refreshAll();
}

void MainWindow::updateMirror() {
  if (!myMirrorPill) return;
  const bool on = mirrorStep() != 0;
  myMirrorPill->setText(on ? QString::fromUtf8("Mirror · %1").arg(QString::fromStdString(myDoc.prop("symmetry.plane"))) : QString("Mirror"));
  myMirrorPill->setVisible(on && !mySketch->active());
  myMirrorPill->adjustSize();
}

// ---------------------------------------------------------------------- print

// What will not 3D print well, found cheaply: a hole too small to come out
// round, and a wall too thin to be laid down. (What overhangs depends on
// which way up it is printed, which the design does not say.)
void MainWindow::updatePrint() {
  if (!myPrintLamp) return;
  myPrintWhat.clear();
  BRep_Builder bb;
  TopoDS_Compound all;
  bb.MakeCompound(all);
  int holes = 0, walls = 0;
  const double minHole = 2.0, minWall = 0.8;
  if (!myDoc.body().isNull() && !mySketch->active()) {
    try {
      struct Flat { TopoDS_Face face; gp_Pln pl; gp_Pnt mid; Bnd_Box box; };
      std::vector<Flat> flats;
      int seen = 0;
      for (TopExp_Explorer ex(myDoc.body().shape(), TopAbs_FACE); ex.More() && seen < 600; ex.Next(), ++seen) {
        const TopoDS_Face f = TopoDS::Face(ex.Current());
        BRepAdaptor_Surface su(f);
        if (su.GetType() == GeomAbs_Cylinder && 2 * su.Cylinder().Radius() < minHole - 1e-9 && f.Orientation() == TopAbs_REVERSED) {
          bb.Add(all, f);
          ++holes;
          myPrintWhat << QString::fromUtf8("hole ⌀ %1").arg(trimmed(units::show(2 * su.Cylinder().Radius()), 2));
        } else if (su.GetType() == GeomAbs_Plane) {
          Flat fl{f, su.Plane(), su.Value((su.FirstUParameter() + su.LastUParameter()) / 2, (su.FirstVParameter() + su.LastVParameter()) / 2), Bnd_Box()};
          if (f.Orientation() == TopAbs_REVERSED) fl.pl = gp_Pln(fl.pl.Location(), fl.pl.Axis().Direction().Reversed());
          BRepBndLib::Add(f, fl.box);
          flats.push_back(fl);
        }
      }
      // Two flat faces back to back, closer than a wall can be, one over the other.
      std::vector<bool> thin(flats.size(), false);
      for (std::size_t i = 0; i < flats.size(); ++i)
        for (std::size_t j = i + 1; j < flats.size(); ++j) {
          const gp_Dir a = flats[i].pl.Axis().Direction(), b = flats[j].pl.Axis().Direction();
          if (a.Dot(b) > -0.999) continue;
          const double d = gp_Vec(flats[i].mid, flats[j].mid).Dot(gp_Vec(a));
          // Outward normals facing away from each other: material between.
          if (d > -1e-6 || -d > minWall - 1e-9) continue;
          Bnd_Box grown = flats[j].box;
          grown.Enlarge(minWall);
          if (grown.IsOut(flats[i].mid)) continue;
          if (!thin[i]) { thin[i] = true; bb.Add(all, flats[i].face); }
          if (!thin[j]) { thin[j] = true; bb.Add(all, flats[j].face); }
          ++walls;
          myPrintWhat << QString("wall %1").arg(trimmed(units::show(-d), 2));
        }
    } catch (...) {
      holes = walls = 0;
      myPrintWhat.clear();
    }
  }
  const int n = holes + walls;
  myPrintShape = n ? TopoDS_Shape(all) : TopoDS_Shape();
  myPrintLamp->setText(QString::fromUtf8("Print · %1").arg(n));
  myPrintLamp->setVisible(n > 0);
  if (!n && myPrintShown) { myPrintShown = false; myViewport->setGlow(TopoDS_Shape()); }
  else if (myPrintShown) myViewport->setGlow(myPrintShape, QColor("#f2a33a"));
}

void MainWindow::showPrint(bool on) {
  myPrintShown = on && !myPrintShape.IsNull();
  myViewport->setGlow(myPrintShown ? myPrintShape : TopoDS_Shape(), QColor("#f2a33a"));
  if (myPrintShown) status(myPrintWhat.mid(0, 4).join(QString::fromUtf8("  ·  ")) + (myPrintWhat.size() > 4 ? QString("  +%1").arg(myPrintWhat.size() - 4) : QString()));
}
