// Two ways of seeing the rest of the design from where the work is. Both are
// view options: off unless asked for (Settings), kept in Preferences, and
// neither changes the design or adds anything to it.
//
//   Later steps, faint      The timeline rolled back, or a step in the middle
//                           of it being changed: what the later steps come to
//                           is drawn as faint dashed outlines over the model
//                           as it stands, and a pill at the top says where the
//                           work is -- "At 2 / 6" -- with "To end" beside it.
//
//   Result while sketching  A sketch that later steps are built from is open:
//                           a small card at the top right shows the finished
//                           part, the design built to its end with the sketch
//                           as it stands, a moment after the sketch last
//                           changed. A still picture, drawn off screen.
//
// Both ask the same thing of the document -- the design built to its end as
// it is now -- as a preview, which touches neither the design nor Undo.
#include "MainWindow.hpp"
#include "Build.hpp"

#include "CommandPanel.hpp"
#include "Preferences.hpp"
#include "Qml.hpp"
#include "SketchSession.hpp"
#include "Theme.hpp"
#include "Viewport.hpp"

#include <BRepAdaptor_Curve.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <Standard_Failure.hxx>
#include <TopExp.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>

#include <QAction>
#include <QFrame>
#include <QHBoxLayout>
#include <QLabel>
#include <QPushButton>
#include <QTimer>
#include <QVBoxLayout>

#include <array>
#include <cmath>
#include <cstring>
#include <set>

namespace {

constexpr int kPicW = 220, kPicH = 118;

// An edge by where it is: its two ends (whichever way round) and its middle,
// to a tenth of a micron.
using EdgePlace = std::array<long long, 9>;
bool placeOf(const TopoDS_Edge& e, EdgePlace& out) {
  if (BRep_Tool::Degenerated(e)) return false;
  try {
    BRepAdaptor_Curve c(e);
    const double f = c.FirstParameter(), l = c.LastParameter();
    if (!std::isfinite(f) || !std::isfinite(l)) return false;
    auto q = [](double v) { return std::llround(v * 1e4); };
    const gp_Pnt a = c.Value(f), b = c.Value(l), m = c.Value((f + l) / 2);
    std::array<long long, 3> pa{q(a.X()), q(a.Y()), q(a.Z())}, pb{q(b.X()), q(b.Y()), q(b.Z())};
    if (pb < pa) std::swap(pa, pb);
    out = {pa[0], pa[1], pa[2], pb[0], pb[1], pb[2], q(m.X()), q(m.Y()), q(m.Z())};
    return true;
  } catch (const Standard_Failure&) { return false; }
}

// The edges of `full` that are not edges of `now`: what the steps between
// the two come to, as outlines. Null when there are none.
TopoDS_Shape edgesBeyond(const TopoDS_Shape& full, const TopoDS_Shape& now) {
  if (full.IsNull()) return TopoDS_Shape();
  std::set<EdgePlace> have;
  if (!now.IsNull()) {
    TopTools_IndexedMapOfShape edges;
    TopExp::MapShapes(now, TopAbs_EDGE, edges);
    for (int i = 1; i <= edges.Extent(); ++i) {
      EdgePlace p;
      if (placeOf(TopoDS::Edge(edges(i)), p)) have.insert(p);
    }
  }
  TopTools_IndexedMapOfShape edges, fresh, covered;
  TopExp::MapShapes(full, TopAbs_EDGE, edges);
  for (int i = 1; i <= edges.Extent(); ++i) {
    EdgePlace p;
    if (placeOf(TopoDS::Edge(edges(i)), p) && !have.count(p)) fresh.Add(edges(i));
  }
  if (fresh.IsEmpty()) return TopoDS_Shape();
  BRep_Builder bb;
  TopoDS_Compound out;
  bb.MakeCompound(out);
  // A face every edge of which is new is new itself, and goes in whole; of
  // the others, the new edges alone (the rim of a hole in a face that was
  // there already).
  TopTools_IndexedMapOfShape faces;
  TopExp::MapShapes(full, TopAbs_FACE, faces);
  for (int i = 1; i <= faces.Extent(); ++i) {
    TopTools_IndexedMapOfShape round;
    TopExp::MapShapes(faces(i), TopAbs_EDGE, round);
    bool all = !round.IsEmpty();
    for (int k = 1; k <= round.Extent() && all; ++k)
      if (!BRep_Tool::Degenerated(TopoDS::Edge(round(k))) && !fresh.Contains(round(k))) all = false;
    if (!all) continue;
    bb.Add(out, faces(i));
    for (int k = 1; k <= round.Extent(); ++k) covered.Add(round(k));
  }
  for (int i = 1; i <= fresh.Extent(); ++i)
    if (!covered.Contains(fresh(i))) bb.Add(out, fresh(i));
  return TopoDS_Shape(out);
}

// The open sketch as it stands, in one number: where everything in it is,
// and how much of it there is.
std::size_t sketchMark(const fc::sketch::Sketch& s) {
  std::size_t h = s.entities().size() * 1000003u + s.constraints().size();
  for (double v : s.captureParams()) {
    std::uint64_t b = 0;
    std::memcpy(&b, &v, sizeof b);
    h ^= std::size_t(b) + 0x9e3779b97f4a7c15ULL + (h << 6) + (h >> 2);
  }
  for (const auto& e : s.entities()) h = h * 31 + (e.construction ? 1 : 0) + e.text.size();
  return h;
}

}  // namespace

void MainWindow::buildViews() {
  // The pill: where the work is in the timeline, and the way back to its end.
  myLaterPill = new QFrame(myViewport);
  myLaterPill->setObjectName("laterPill");
  myLaterPill->setAttribute(Qt::WA_NoMousePropagation, true);
  theme::sheet(myLaterPill, [] {
    return QString("#laterPill { background:%1; border:1px solid %2; border-radius:15px; }"
                   "QLabel { color:%3; font-size:12px; font-weight:600; }"
                   "QPushButton { background:%4; color:%3; border:1px solid %5; border-radius:9px; font-size:12px;"
                   " padding:3px 10px; }"
                   "QPushButton:hover { background:%6; }")
        .arg(theme::kSurface, theme::kLine, theme::kText, theme::kField, theme::kBorder, theme::kHover);
  });
  auto* row = new QHBoxLayout(myLaterPill);
  row->setContentsMargins(12, 4, 5, 4);
  row->setSpacing(10);
  myLaterText = new QLabel(myLaterPill);
  myLaterEnd = new QPushButton("To end", myLaterPill);
  myLaterEnd->setCursor(Qt::PointingHandCursor);
  myLaterEnd->setFocusPolicy(Qt::NoFocus);
  row->addWidget(myLaterText);
  row->addWidget(myLaterEnd);
  connect(myLaterEnd, &QPushButton::clicked, this, [this] { build::whenIdle(this, [this] { laterToEnd(); }); },
          Qt::QueuedConnection);
  new SheetFace(myLaterPill, 15);
  myLaterPill->hide();

  // The card: the finished part, while a sketch it is built from is open.
  myResultCard = new QFrame(myViewport);
  myResultCard->setObjectName("resultCard");
  myResultCard->setAttribute(Qt::WA_TransparentForMouseEvents, true);
  myResultCard->setFixedSize(kPicW + 10, kPicH + 32);
  theme::sheet(myResultCard, [] {
    return QString("#resultCard { background:%1; border:1px solid %2; border-radius:14px; }"
                   "QLabel { color:%3; font-size:11px; }")
        .arg(theme::kSurface, theme::kLine, theme::kTextDim);
  });
  auto* col = new QVBoxLayout(myResultCard);
  col->setContentsMargins(5, 6, 5, 5);
  col->setSpacing(3);
  myResultCap = new QLabel("Result", myResultCard);
  myResultCap->setContentsMargins(7, 0, 0, 0);
  myResultPic = new QLabel(myResultCard);
  myResultPic->setFixedSize(kPicW, kPicH);
  myResultPic->setAlignment(Qt::AlignCenter);
  col->addWidget(myResultCap);
  col->addWidget(myResultPic);
  new SheetFace(myResultCard, 14);
  myResultCard->hide();

  // A moment after the sketch last changed, not at every move of a point.
  myViewsTimer = new QTimer(this);
  myViewsTimer->setSingleShot(true);
  myViewsTimer->setInterval(200);
  connect(myViewsTimer, &QTimer::timeout, this, [this] {
    // (Both are worked out from the design: not while it is being rebuilt.)
    if (build::busy()) { myViewsTimer->start(); return; }
    refreshViews();
  });
  connect(mySketch, &SketchSession::changed, this, [this] { viewsSketchChanged(); });
  // The mode changed: the outlines and the picture are in the old one's colours.
  theme::follow(myResultCard, [this] { myLaterRev = 0; if (myViewsTimer) myViewsTimer->start(); });
}

void MainWindow::setLaterFaint(bool on) {
  prefs().laterStepsFaint = on;
  prefs().save();
  if (QAction* a = action("Later steps, faint")) a->setChecked(on);
  myLaterRev = 0;
  refreshViews();
}

void MainWindow::setResultWhileSketching(bool on) {
  prefs().resultWhileSketching = on;
  prefs().save();
  if (QAction* a = action("Result while sketching")) a->setChecked(on);
  refreshViews();
}

QImage MainWindow::resultPicture() const { return myResultPic ? myResultPic->pixmap().toImage() : QImage(); }
bool MainWindow::laterShown() const { return myViewport->hasLater(); }
QString MainWindow::laterText() const { return myLaterPill && !myLaterPill->isHidden() ? myLaterText->text() : QString(); }
bool MainWindow::laterCanEnd() const { return myLaterPill && !myLaterPill->isHidden() && !myLaterEnd->isHidden(); }

void MainWindow::laterToEnd() {
  if (mySketch->active() || myPanel->running() || myDoc.marker() == 0) return;
  applyAndRefresh("Rolled to the end", [this] { myDoc.setMarker(0); });
}

void MainWindow::viewsSketchChanged() {
  if (!myViewsTimer || !mySketch->active() || !mySketch->sketch()) return;
  if (!prefs().resultWhileSketching && !prefs().laterStepsFaint) return;
  const std::size_t now = sketchMark(*mySketch->sketch());
  if (now == myViewsSketch) return;
  myViewsSketch = now;
  myViewsTimer->start();
}

bool MainWindow::builtToEnd(fc::Body& out) {
  // (A command's own preview is the document's for now; so is a size being dragged.)
  if (myDoc.previewing()) return false;
  if (mySketch->active() && mySketch->dragging()) return false;
  const std::size_t end = mySketch->active() && myRolledForSketch ? myMarkerBeforeSketch : 0;
  if (myDoc.marker() == end) { out = myDoc.body(); return true; }
  const fc::RecomputeReport rep = myDoc.beginPreview([&] { myDoc.setMarker(end); });
  if (rep.ok) out = myDoc.body();
  myDoc.endPreview();
  return rep.ok;
}

void MainWindow::refreshViews() {
  if (!myLaterPill) return;
  if (held("refreshViews", [this] { refreshViews(); })) return;
  myViewsTimer->stop();
  const std::size_t n = myDoc.features().size();
  const bool sketching = mySketch->active(), running = myPanel->running();
  const bool rolledSketch = sketching && myRolledForSketch;
  if (sketching && mySketch->sketch()) myViewsSketch = sketchMark(*mySketch->sketch());

  const bool wantCard = prefs().resultWhileSketching && rolledSketch &&
                        !myDoc.dependents(mySketch->sketchFeature()).empty();
  // The design built to its end, when either of them needs it built.
  fc::Body full;
  int built = 0;                         // 1 built, -1 it does not build, 0 not asked or not now
  auto build = [&] {
    if (built != 0 || myDoc.previewing() || (sketching && mySketch->dragging())) return;
    built = builtToEnd(full) ? 1 : -1;
  };

  // ---- later steps, faint ---------------------------------------------------
  std::size_t at = 0;                    // how many steps are built where the work is; 0: all of them
  bool canEnd = false, keep = false, worked = false;
  TopoDS_Shape edges;
  if (prefs().laterStepsFaint && n > 1) {
    const std::size_t last = myDoc.marker() ? myDoc.marker() : n;
    if (running) {
      const fc::FeatureId id = myPanel->editing();
      if (id && myDoc.indexOf(id) + 1 < last) {
        // A step in the middle being changed: its preview IS the design built
        // to the end, and what is on show is the model before the step.
        at = myDoc.indexOf(id) + 1;
        if (myDoc.previewing() && myPanel->previewOk() && !myDoc.body().isNull())
          edges = edgesBeyond(myDoc.body().shape(), myViewport->shownBody().isNull() ? TopoDS_Shape()
                                                                                  : myViewport->shownBody().shape());
      } else if (!id && myLaterAt) {
        // A new step being made with the timeline rolled back: as it was.
        at = myLaterAt;
        keep = true;
      }
    } else if (rolledSketch || (!sketching && myDoc.marker())) {
      at = myDoc.marker();
      canEnd = !sketching;
      // (Nothing rebuilt since they were last worked out for this place: as they are.)
      if (!sketching && myLaterRev && myDoc.revision() == myLaterRev && at == myLaterAt) keep = true;
      else {
        build();
        if (built == 1 && !full.isNull())
          edges = edgesBeyond(full.shape(), myDoc.body().isNull() ? TopoDS_Shape() : myDoc.body().shape());
        else if (built == 0) keep = true;
        worked = built == 1;
      }
    }
  }
  if (!keep) myViewport->setLater(edges);
  if (!keep || worked) myLaterRev = worked ? myDoc.revision() : 0;
  myLaterAt = at;
  if (at) {
    myLaterText->setText(QString("At %1 / %2").arg(at).arg(n));
    myLaterEnd->setVisible(canEnd);
    myLaterPill->adjustSize();
  }
  myLaterPill->setVisible(at != 0);

  // ---- result while sketching -----------------------------------------------
  if (wantCard) {
    build();
    if (built == 1) {
      const qreal dpr = myViewport->devicePixelRatioF();
      const QImage picture = full.isNull() ? QImage()
          : myViewport->picture(full.shape(), QSize(int(kPicW * dpr), int(kPicH * dpr)));
      if (!picture.isNull()) {
        QPixmap pm = QPixmap::fromImage(picture);
        pm.setDevicePixelRatio(dpr);
        myResultPic->setPixmap(pm);
      } else {
        myResultPic->setPixmap(QPixmap());
      }
      myResultOk = !picture.isNull();
      myResultCap->setText("Result");
      myResultCap->setStyleSheet(QString());
    } else if (built == -1) {
      // The later steps cannot be built from the sketch as it is: said, and
      // the last picture that could be made is not left up as if it were this one.
      myResultOk = false;
      myResultPic->setPixmap(QPixmap());
      myResultCap->setText("Result  ·  broken");
      myResultCap->setStyleSheet(QString("color:%1;").arg(theme::kError));
    } else {
      myViewsTimer->start();             // not now (a point is being dragged): a moment later
    }
  } else {
    myResultOk = false;
  }
  myResultCard->setVisible(wantCard);
  placeViews();
}

void MainWindow::placeViews() {
  if (!myLaterPill) return;
  const QSize v = myViewport->size();
  if (!myLaterPill->isHidden()) {
    myLaterPill->move((v.width() - myLaterPill->width()) / 2, 12);
    myLaterPill->raise();
  }
  if (!myResultCard->isHidden()) {
    // Top right, under the view cube -- and under the window of a sketch tool
    // when one is open there.
    int top = prefs().viewCube ? 160 : 12;
    if (mySketchPanel && mySketchPanel->isVisibleTo(myViewport)) top = mySketchPanel->geometry().bottom() + 13;
    myResultCard->move(v.width() - myResultCard->width() - 12, top);
    myResultCard->raise();
  }
}
