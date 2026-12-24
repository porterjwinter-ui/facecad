#include "SketchSession.hpp"
#include "Build.hpp"
#include "Preferences.hpp"
#include "Units.hpp"

#include "AutoConstrain.hpp"
#include "ValueField.hpp"
#include "Viewport.hpp"

#include <QDateTime>
#include <QStringList>

#include <algorithm>
#include <cmath>

using fc::sketch::Constraint;
using fc::sketch::ConstraintId;
using fc::sketch::ConstraintType;
using fc::sketch::Entity;
using fc::sketch::EntityId;
using fc::sketch::GeomType;
using fc::sketch::SolveStatus;

namespace {

// A few degrees, as in every other line tool. Wider and a deliberately
// slanted short segment becomes undrawable; narrower and the inference never
// fires on a hand-drawn line.
constexpr double kAxisToleranceDeg = 3.0;
constexpr int    kSnapPixels = 9;
constexpr int    kClickPixels = 4;

std::vector<int> handlesOf(const fc::sketch::Sketch& s, const Entity& e) {
  switch (e.type) {
    case GeomType::Point:
    case GeomType::Text:    return {0};
    case GeomType::Line:    return {0, 1};
    case GeomType::Circle:  return {2};
    case GeomType::Arc:     return {0, 1, 2};
    case GeomType::Ellipse: return {2, 3};
    case GeomType::BSpline: {
      // Its poles, or for a fit spline its fit points: the params either way.
      std::vector<int> out;
      for (int i = 0; i < int(e.params.size() / 2); ++i) out.push_back(i);
      return out;
    }
  }
  return {};
}

}  // namespace

SketchSession::SketchSession(fc::Document& doc, Viewport& vp, QObject* parent)
  : QObject(parent), myDoc(doc), myVp(vp) {
  myValues = new ValueEditor(&vp, this);
  myValues->setProjector([this](const gp_Pnt& p, int& x, int& y) {
    return myVp.projectToScreen(p, x, y);
  });
  // A field's text is an EXPRESSION: a number, or anything written in terms
  // of this sketch's other dimensions and the document's parameters. The
  // sketch evaluates it, so what previews is what will be stored.
  myValues->setEvaluator([this](int index, const QString& text, double& out) {
    if (!mySketch || index < 0 || index >= myValues->count()) return false;
    return mySketch->evaluate(text.toStdString(), out, nullptr, myValues->spec(index).dim);
  });
  connect(myValues, &ValueEditor::preview,     this, &SketchSession::onPreview);
  connect(myValues, &ValueEditor::cancelled,   this, &SketchSession::onCancelled);
  connect(myValues, &ValueEditor::committed,   this, &SketchSession::onCommitted);
  connect(myValues, &ValueEditor::fieldAccepted, this, [this](int i, QString text) {
    applyField(i, text, true);
  });
  connect(myValues, &ValueEditor::fieldLocked, this, [this](int i, double v) {
    emit message(QString("%1 = %2 locked")
                   .arg(myValues->spec(i).label).arg(v, 0, 'f', 3));
  });
}

SketchSession::~SketchSession() = default;

double SketchSession::snapTol() const {
  const double px = myVp.pixelSize();
  return px > 0 ? px * kSnapPixels : 0.5;
}

double SketchSession::clickSlop() const {
  const double px = myVp.pixelSize();
  return px > 0 ? px * kClickPixels : 0.2;
}

// ------------------------------------------------------------ mode

bool SketchSession::enterOnFace(const SketchPlane& p, const fc::ElementKey& face) {
  myPlaneFace = face;
  myPlaneFaceValid = true;
  const bool ok = enter(p);
  myPlaneFaceValid = false;
  return ok;
}

bool SketchSession::enter(const SketchPlane& p) {
  if (myActive) return false;
  fc::FeatureId id = 0;
  // The plane is set INSIDE the transaction that creates the sketch, so the
  // sketch is never in the document without knowing where it is.
  auto rep = myDoc.transact("sketch", [&] {
    id = myDoc.addSketch();
    if (!(myPlaneFaceValid && myDoc.setSketchPlaneOnFace(id, myPlaneFace)))
      myDoc.setSketchPlane(id, p.origin, p.normal, p.xdir);
  });
  if (!rep.ok || !id) {
    emit message(QString("Could not start sketch: %1")
                   .arg(QString::fromStdString(rep.error)));
    return false;
  }
  myFeature = id;
  mySketch  = myDoc.sketchOf(id);
  if (!mySketch) return false;
  myPlane = p;
  {
    // Where the document has put it: the two must be one frame, or what is
    // drawn here lands somewhere else in the model.
    const gp_Pln pl = myDoc.sketchPlane(id);
    myPlane.origin = pl.Location();
    myPlane.normal = pl.Axis().Direction();
    myPlane.xdir   = pl.Position().XDirection();
  }
  myCreatedHere = true;
  myEntryState = mySketch->captureState();

  myActive = true;
  myTool = SketchTool::Line;
  myHasStart = myButtonDown = myDragging = myDragBlocked = false;
  myArmed = Armed::None;
  myBoxLive = false;
  myPts.clear();
  myDimPicks.clear();
  mySelection.clear(); myPointSel.clear();
  myUndo.clear();
  myRedo.clear();
  myGlyphs.clear();
  myAccepted = myRejected = myRejConflict = myRejRedundant = 0;
  mySketch->setVariables(myDoc.variables());
  myDiag = mySketch->solve();

  myVp.orientTo(myPlane);        // a sketch is always drawn face on
  emit activeChanged(true);
  emit message(QString("Sketching on %1")
                 .arg(QString::fromStdString(myPlane.label)));
  emit changed();
  return true;
}

bool SketchSession::reopen(fc::FeatureId sketchFeature, const SketchPlane& p) {
  if (myActive) return false;
  fc::sketch::Sketch* sk = myDoc.sketchOf(sketchFeature);
  if (!sk) return false;

  myFeature = sketchFeature;
  mySketch  = sk;
  myPlane   = p;
  myPlaneFaceValid = false;
  myCreatedHere = false;
  myEntryState = mySketch->captureState();
  myActive = true;
  myTool = SketchTool::Select;
  myHasStart = myButtonDown = myDragging = myDragBlocked = false;
  myArmed = Armed::None;
  myBoxLive = false;
  myPts.clear();
  myDimPicks.clear();
  mySelection.clear(); myPointSel.clear();
  myUndo.clear();
  myRedo.clear();
  myGlyphs.clear();
  mySketch->setVariables(myDoc.variables());
  myDiag = mySketch->solve();
  myVp.orientTo(myPlane);        // a sketch is always drawn face on
  emit activeChanged(true);
  emit message("Editing sketch");
  emit changed();
  return true;
}

void SketchSession::cancel() { discard(); }

void SketchSession::discard() {
  if (!myActive) return;
  if (myValues->isOpen()) myValues->pressEscape();
  if (mySketch) {
    if (mySketch->dragging()) mySketch->endDrag();
    mySketch->restoreState(myEntryState);
  }
  const fc::FeatureId id = myFeature;
  const bool created = myCreatedHere;
  myActive = false;
  mySketch = nullptr;
  myHasStart = myButtonDown = myDragging = false;
  myArmed = Armed::None;
  myTool = SketchTool::Select;
  // A sketch this session created never existed as far as the user is
  // concerned, so it leaves the timeline too.
  if (created) myDoc.transact("discard sketch", [&] { myDoc.removeFeature(id); });
  else myDoc.transact("discard sketch edits", [] {});
  emit activeChanged(false);
  emit message("Sketch discarded");
  emit changed();
}

bool SketchSession::finish() {
  if (!myActive || !mySketch) return false;
  closeFields(true);
  if (mySketch->dragging()) mySketch->endDrag();
  myActive = false;
  mySketch = nullptr;
  myHasStart = myButtonDown = myDragging = false;
  myArmed = Armed::None;
  myPts.clear();
  myDimPicks.clear();
  mySelection.clear(); myPointSel.clear();
  myUndo.clear();
  myRedo.clear();
  myTool = SketchTool::Select;
  // One transaction, so finishing a sketch is one undo step, and so that
  // anything built on this sketch rebuilds from it: change a dimension,
  // finish, and the solid that consumed the profile follows.
  const auto rep = myDoc.transact("finish sketch", [] {});
  emit activeChanged(false);
  emit message(rep.ok ? QString("Sketch done")
                      : QString("Sketch done · rebuild failed: %1")
                            .arg(QString::fromStdString(rep.error)));
  emit changed();
  return true;
}

fc::FeatureId SketchSession::finishAndPad(double height, int op) {
  if (!myActive || !mySketch) return 0;
  const fc::FeatureId sketchFeature = myFeature;
  if (!finish()) return 0;
  fc::FeatureId padId = 0;
  auto rep = myDoc.transact("extrude",
                            [&] { padId = myDoc.addPad(sketchFeature, height, op); });
  if (!rep.ok) {
    emit message(QString("Extrude failed: %1")
                   .arg(QString::fromStdString(rep.error)));
    emit changed();
    return 0;
  }
  emit changed();
  return padId;
}

void SketchSession::setTool(SketchTool t) {
  if (myTool == t) return;
  if (myValues->isOpen()) closeFields(true);
  myTool = t;
  myReturn = SketchTool::Select;
  myConflict = {};
  clearHints();
  myPts.clear();
  myDimPicks.clear();
  myHasStart = false;
  myButtonDown = false;
  myArmed = Armed::None;
  myBoxLive = false;
  // The Dimension tool starts from whatever is already selected, which is how
  // "select two lines, press D" gives the angle between them.
  // Only when ONE or TWO things are selected, though: with more (the four
  // lines of a rectangle just drawn) the tool would quietly take the first
  // two and measure something nobody asked for. Then it starts clean.
  if (t == SketchTool::Dimension) {
    if (mySelection.size() + myPointSel.size() <= 2) {
      for (const auto& pt : myPointSel) myDimPicks.push_back(pt);
      // A sketch point (the origin among them) picked whole is that point,
      // not a curve: "select the origin and a corner, press D" measures
      // between the two.
      for (EntityId id : mySelection) {
        const Entity* e = mySketch ? mySketch->entity(id) : nullptr;
        myDimPicks.emplace_back(id, e && e->type == GeomType::Point ? 0 : -1);
      }
    } else {
      mySelection.clear(); myPointSel.clear();
    }
  }
  if (t == SketchTool::Dimension)
    emit message(myDimPicks.empty() ? "Pick what to measure"
                                    : "Place it");
  emit changed();
}

void SketchSession::rubber(double& u0, double& v0, double& u1, double& v1) const {
  if (!myPts.empty()) { u0 = myPts.front().first; v0 = myPts.front().second; }
  else                { u0 = myStartU; v0 = myStartV; }
  u1 = myCurU; v1 = myCurV;
}

bool SketchSession::selectionBox(double& u0, double& v0, double& u1, double& v1,
                                 bool& crossing) const {
  if (!myBoxLive) return false;
  u0 = myPressU; v0 = myPressV; u1 = myCurU; v1 = myCurV;
  // Decided live by which side of the anchor the cursor is on, so the box
  // changes its look the instant the cursor crosses back.
  const SketchPlane& pl = myPlane;
  const QPointF a = myVp.toScreen(pl.to3d(u0, v0)), b = myVp.toScreen(pl.to3d(u1, v1));
  crossing = b.x() < a.x();
  return true;
}

// ------------------------------------------------------------ pointer

bool SketchSession::pointAtCursor(double u, double v, EntityId& id, int& part) const {
  if (!mySketch) return false;
  const double tol = std::max(snapTol(), 1e-9);
  double best = tol * tol;
  bool hit = false;
  for (const Entity& e : mySketch->entities())
    for (int p : handlesOf(*mySketch, e)) {
      double x, y;
      if (!mySketch->pointAt(e.id, p, x, y)) continue;
      const double d2 = (x - u) * (x - u) + (y - v) * (y - v);
      // Strictly closer, so coincident points -- of which a closed profile is
      // full -- always resolve to the lowest entity id.
      if (d2 < best) { best = d2; id = e.id; part = p; hit = true; }
    }
  return hit;
}

bool SketchSession::handleAtCursor(double u, double v, EntityId& id, int& point, int& side) const {
  if (!mySketch) return false;
  const double tol = std::max(snapTol(), 1e-9);
  double best = tol * tol;
  bool hit = false;
  for (EntityId sel : mySelection) {
    if (!mySketch->isFitSpline(sel)) continue;
    const Entity* e = mySketch->entity(sel);
    for (int i = 0; i < int(e->params.size() / 2); ++i) {
      double qx, qy, tx, ty;
      bool set = false;
      if (!mySketch->pointAt(sel, i, qx, qy) || !mySketch->fitHandle(sel, i, tx, ty, set)) continue;
      for (int s : {1, -1}) {
        const double hx = qx + s * tx, hy = qy + s * ty;
        const double d2 = (hx - u) * (hx - u) + (hy - v) * (hy - v);
        if (d2 < best) { best = d2; id = sel; point = i; side = s; hit = true; }
      }
    }
  }
  return hit;
}

int SketchSession::freeSplineTangents() {
  if (!myActive || !mySketch) return 0;
  int n = 0;
  bool marked = false;
  for (EntityId sel : mySelection) {
    if (!mySketch->isFitSpline(sel)) continue;
    if (!marked) { markUndo(); marked = true; }
    const Entity* e = mySketch->entity(sel);
    for (int i = 0; i < int(e->params.size() / 2); ++i) mySketch->setFitTangent(sel, i, 0, 0);
    ++n;
  }
  if (!n) { emit message("Select a spline first"); return 0; }
  myDiag = mySketch->solve();
  emit changed();
  return n;
}

bool SketchSession::snapPoint(double& u, double& v) const {
  EntityId id = 0; int part = 0;
  if (pointAtCursor(u, v, id, part)) return mySketch->pointAt(id, part, u, v);
  // The sketch origin is always there to be snapped to.
  if (std::hypot(u, v) < snapTol()) { u = 0; v = 0; return true; }
  // Then the grid, when asked for: the step the grid is DRAWN at, so what
  // you snap to is what you can see.
  if (prefs().snapToGrid) {
    const double g = myVp.painter().gridStep();
    if (g > 1e-9) { u = std::round(u / g) * g; v = std::round(v / g) * g; return true; }
  }
  return false;
}

// ------------------------------------------------------------- the origin

fc::sketch::EntityId originEntity(fc::sketch::Sketch& s, bool make) {
  for (const Entity& e : s.entities())
    if (e.type == GeomType::Point && e.projected == "origin") return e.id;
  if (!make) return 0;
  // A point at (0, 0) that is where it is: marked as coming from outside the
  // drawing, which is what keeps the solver's hands off it and counts it as
  // fixed. Whatever is constrained to it comes to the origin; it never goes
  // to them.
  const EntityId id = s.addPoint(0, 0);
  s.setConstruction(id, true);
  s.setProjected(id, "origin");
  s.setEntityName(id, "Origin");
  return id;
}

fc::sketch::EntityId SketchSession::originPoint() const { return mySketch ? originEntity(*mySketch, false) : 0; }
fc::sketch::EntityId SketchSession::ensureOrigin() { return mySketch ? originEntity(*mySketch, true) : 0; }

bool SketchSession::heldAtOrigin(EntityId id, int part) const {
  if (!mySketch) return false;
  const EntityId origin = originPoint();
  // Out from the point over its joins: a corner of a closed shape is joined
  // to the next side, which says nothing about the origin -- only reaching
  // the origin's own point (or an old pin) does.
  std::vector<std::pair<EntityId, int>> seen{{id, part}};
  for (std::size_t i = 0; i < seen.size(); ++i) {
    const auto at = seen[i];
    if (origin && at.first == origin) return true;
    for (const auto& c : mySketch->constraints()) {
      if (c.operands.empty() || c.operandPart.empty()) continue;
      if (c.type == ConstraintType::CoordinateX && c.operands[0] == at.first && c.operandPart[0] == at.second &&
          std::fabs(c.value) < 1e-9) {
        double x, y;
        if (mySketch->pointAt(at.first, at.second, x, y) && std::hypot(x, y) < 1e-9) return true;
      }
      if (c.type != ConstraintType::Coincident || c.operands.size() < 2 || c.operandPart.size() < 2) continue;
      for (int k = 0; k < 2; ++k) {
        if (c.operands[std::size_t(k)] != at.first || c.operandPart[std::size_t(k)] != at.second) continue;
        const auto other = std::make_pair(c.operands[std::size_t(1 - k)], c.operandPart[std::size_t(1 - k)]);
        if (std::find(seen.begin(), seen.end(), other) == seen.end()) seen.push_back(other);
      }
    }
  }
  return false;
}

std::vector<fc::sketch::EntityId> SketchSession::selectionToEdit() const {
  std::vector<EntityId> out;
  const EntityId origin = originPoint();
  for (EntityId id : mySelection) if (id != origin) out.push_back(id);
  return out;
}

bool SketchSession::onBareOrigin(double u, double v) const {
  if (!mySketch || std::hypot(u, v) >= snapTol()) return false;
  EntityId id = 0; int part = 0;
  return !pointAtCursor(u, v, id, part);
}

void SketchSession::setHoverAt(double u, double v) {
  if (!myActive) return;
  EntityId pid = 0; int part = 0;
  bool onPoint = pointAtCursor(u, v, pid, part);
  // On the origin, with no point of the drawing there: it lights, to say a
  // click will take it. (Once it has been picked it is a point of the
  // sketch, and lights as points do.) With Select it is the origin that the
  // click takes, so a line running through it does not light as well.
  const bool onOrigin = !onPoint && std::hypot(u, v) < snapTol() &&
                        (!isConstraintTool(myTool) || takesPoint(myTool));
  EntityId h = onPoint || (onOrigin && myTool == SketchTool::Select) ? 0 : entityAt(u, v);
  if (isConstraintTool(myTool) && !onOrigin) {
    // Only what the constraint can take lights up.
    const bool hit = constraintPickAt(u, v, pid, part);
    onPoint = hit && part >= 0;
    h = hit && part < 0 ? pid : 0;
  }
  if (!onPoint) pid = 0;
  if (onOrigin != myHoverOrigin) { myHoverOrigin = onOrigin; emit changed(); }
  if (h == myHover && pid == myHoverPoint && (!pid || part == myHoverPart)) return;
  myHover = h;
  myHoverPoint = onPoint ? pid : 0;
  myHoverPart = part;
  emit changed();
}

void SketchSession::pointerMoved(double u, double v, bool ctrl) {
  if (!myActive) return;
  myCurU = u; myCurV = v;
  if (myTriad && myTriadPart && myButtonDown) {
    // From where the drag started, every move: the selection put back, then
    // moved by the whole of the drag so far.
    mySketch->restoreParams(myTriadParams);
    double du = u - myTriadPressU, dv = v - myTriadPressV, angle = 0;
    if (myTriadPart == 1) dv = 0;
    else if (myTriadPart == 2) du = 0;
    else if (myTriadPart == 4) {
      angle = std::atan2(v - myTriadV, u - myTriadU) - std::atan2(myTriadPressV - myTriadV, myTriadPressU - myTriadU);
      const double step = M_PI / 180;
      angle = std::round(angle / step) * step;
      du = dv = 0;
    }
    mySketch->transformEntities(withTextBoxes(mySelection), myTriadU, myTriadV, angle, 1, du, dv);
    emit changed();
    return;
  }

  // Where the next point would land.
  mySnapOn = false;
  if (myTool != SketchTool::Select && !isConstraintTool(myTool) && !myDragging) {
    double su = u, sv = v;
    if (snapPoint(su, sv)) { mySnapOn = true; mySnapU = su; mySnapV = sv; myCurU = su; myCurV = sv; }
  }

  if (myHandleDrag) {
    double qx, qy;
    if (mySketch->pointAt(myArmedEntity, myArmedPart, qx, qy))
      mySketch->setFitTangent(myArmedEntity, myArmedPart, myHandleSide * (u - qx), myHandleSide * (v - qy));
    emit changed();
    return;
  }
  if (myButtonDown && myArmed == Armed::Handle && std::hypot(u - myPressU, v - myPressV) > clickSlop()) {
    markUndo();                            // one undo step per handle drag
    myHandleDrag = true;
    myArmed = Armed::None;
    pointerMoved(u, v, false);
    return;
  }

  if (myDragging) {
    const bool ok = mySketch->dragTo(u, v);
    if (ok != !myDragBlocked) {
      myDragBlocked = !ok;
      emit message(ok ? QString() : QString("Constrained"));
    }
    myValues->reposition();
    emit changed();
    return;
  }

  // A press that has now moved far enough to be a drag.
  if (myButtonDown && myArmed != Armed::None &&
      std::hypot(u - myPressU, v - myPressV) > clickSlop()) {
    if (myArmed == Armed::Box) {
      myBoxLive = true;
    } else {
      bool began = false;
      if (myArmed == Armed::Point) {
        began = mySketch->beginDrag(myArmedEntity, myArmedPart);
        myDragPart = myArmedPart;
      } else if (myArmed == Armed::Curve) {
        // Dragging one of several selected curves moves them all together.
        const bool inSel = isSelected(myArmedEntity) && mySelection.size() > 1;
        // A text in a box is moved with its box: by itself its anchor is on
        // a corner of the box, and dragging it pulled that one corner about.
        std::vector<EntityId> withBox;
        if (const Entity* ae = mySketch->entity(myArmedEntity); ae && ae->type == GeomType::Text && !ae->textBox.empty()) {
          withBox = ae->textBox;
          withBox.push_back(myArmedEntity);
        }
        began = inSel ? mySketch->beginDragMany(withTextBoxes(mySelection), myPressU, myPressV)
              : !withBox.empty() ? mySketch->beginDragMany(withBox, myPressU, myPressV)
                                 : mySketch->beginDragWhole(myArmedEntity, myPressU, myPressV);
        myDragPart = -1;
      }
      if (began) {
        markUndo();                        // one undo step per DRAG
        myDragging = true; myDragBlocked = false;
        myDragEntity = myArmedEntity;
        mySketch->dragTo(u, v);
      }
      myArmed = Armed::None;
    }
    emit changed();
    return;
  }
  updateHints(ctrl);
  if (myHasStart || myBoxLive) emit changed();
}

void SketchSession::pointerPressed(double u, double v, bool ctrl, bool shift) {
  if (!myActive) return;
  myConflict = {};               // a press is an answer: the refused one is let go
  clearHints();
  myButtonDown = true;
  myPressU = u; myPressV = v;
  myCurU = u; myCurV = v;
  if (myTriad) {
    // The triad takes its own handles; a press anywhere else ends it.
    myTriadPart = triadPartAt(myVp.toScreen(myPlane.to3d(u, v)));
    if (myTriadPart) {
      markUndo();
      if (myTriadCopy && !myTriadCopied) {
        // The copies are made now and moved instead of the originals.
        transformSelection(0, 0, 0, 1, true);
        myTriadCopied = true;
      }
      myTriadPressU = u;
      myTriadPressV = v;
      myTriadParams = mySketch->captureParams();
      return;
    }
    endMoveTriad();
  }
  myArmed = Armed::None;
  myBoxLive = false;
  const Pick how = shift ? Pick::Add : (ctrl ? Pick::Toggle : Pick::Replace);

  // The origin is picked like any other point -- by a constraint, by a
  // dimension, or selected to be one of the things a constraint is put on.
  // (There was nothing there to pick: to tie something to the origin, a
  // point had to be drawn on it first.) It becomes a point of the sketch at
  // this click, and the code below finds it as it finds any point.
  // (With Select it is made on the release of a plain click, below: a press
  // there may as well be the start of a box, and must not leave a point
  // behind.)
  if ((takesPoint(myTool) || (myTool == SketchTool::Dimension && myDimPicks.size() < 2)) && onBareOrigin(u, v)) {
    ensureOrigin();
    myHoverOrigin = false;
  }
  // A click on the origin means the origin. Once something is tied to it
  // there are other points on that spot, and the nearest-point search would
  // hand back one of those: the constraint would then hang on that piece of
  // geometry, and go when it is deleted.
  auto originIfThere = [&](EntityId& id, int& part) {
    const EntityId origin = originPoint();
    double x, y;
    if (!origin || id == origin || !mySketch->pointAt(id, part, x, y) || std::hypot(x, y) > 1e-9) return;
    if (heldAtOrigin(id, part)) { id = origin; part = 0; }
  };

  if (isConstraintTool(myTool)) {
    // The constraint was chosen first: each click picks one of the things it
    // is between -- a point where there is one under the cursor, else the
    // curve -- and it is applied as soon as there are enough of them. It
    // stays the tool, ready for the next ones, until Escape.
    // Only what it can take is picked: the rest is not there for it.
    EntityId id = 0; int part = 0;
    if (!constraintPickAt(u, v, id, part)) return;
    if (part >= 0) {
      originIfThere(id, part);
      const Entity* e = mySketch->entity(id);
      if (e && e->type == GeomType::Point) {
        if (!isSelected(id)) mySelection.push_back(id);
      } else if (!isPointSelected(id, part)) {
        myPointSel.emplace_back(id, part);
      }
    } else if (!isSelected(id)) {
      mySelection.push_back(id);
    }
    const int have = int(mySelection.size() + myPointSel.size());
    const int want = picksFor(myTool);
    if (have >= want) {
      applyConstraintTool(myTool);     // says what it did, or why not
      // It stays the tool, for the next ones. Escape goes back to the one before.
      mySelection.clear(); myPointSel.clear();
    } else {
      emit message(want - have == 1 ? "1 more" : QString("%1 more").arg(want - have));
    }
    emit changed();
    return;
  }

  if (myTool == SketchTool::Text && myPts.empty()) {
    // Over an existing text the click edits it. Anywhere else the press is
    // the first corner of the box the new text will stand in: it goes on to
    // the drawing path below, which snaps it, shows the box as the cursor
    // moves and takes the second corner from the next click or from the end
    // of a drag. (A text used to be put down by one point and nothing else,
    // which is no way to set it in the middle of anything.)
    //
    // Pressed on a curve -- on the run of it, not at an end -- and let go
    // without moving, the text runs along that curve instead (pointerReleased).
    const EntityId hit = entityAt(u, v);
    const Entity* he = hit ? mySketch->entity(hit) : nullptr;
    if (he && he->type == GeomType::Text) { emit textRequested(0, 0, hit, 0); return; }
    EntityId pid = 0; int part = 0;
    myTextPath = he && he->type != GeomType::Point && !pointAtCursor(u, v, pid, part) ? hit : 0;
  }

  if (myTool == SketchTool::Dimension) {
    EntityId id = 0; int part = 0;
    const bool onPoint = pointAtCursor(u, v, id, part);
    if (onPoint) originIfThere(id, part);
    const EntityId curve = onPoint ? 0 : entityAt(u, v);
    const bool hit = onPoint || curve;
    if (hit && myDimPicks.size() < 2) {
      const std::pair<EntityId, int> pick = onPoint ? std::make_pair(id, part)
                                                    : std::make_pair(curve, -1);
      if (std::find(myDimPicks.begin(), myDimPicks.end(), pick) == myDimPicks.end())
        myDimPicks.push_back(pick);
      mySelection.clear(); myPointSel.clear();
      for (const auto& pk : myDimPicks) mySelection.push_back(pk.first);
      emit message("Place it, or pick a second");
      emit changed();
      return;
    }
    if (myDimPicks.empty()) {
      emit message("Pick a line, circle or two points first");
      return;
    }
    const auto picks = myDimPicks;
    myDimPicks.clear();
    mySelection.clear(); myPointSel.clear();
    createDimension(picks, u, v);
    return;
  }

  if (myTool == SketchTool::Select && myBringPanel) {
    // Choosing which model edges to keep: a click on one of those on offer
    // takes it or lets it go, and nothing else is touched.
    const EntityId c = entityAt(u, v);
    if (c && std::find(myBringFresh.begin(), myBringFresh.end(), c) != myBringFresh.end()) {
      toggleSelect(c);
      emit panelPicksChanged();
    }
    return;
  }

  if (myTool == SketchTool::Select) {
    // A point wins over everything: over the curve it sits on, and over a
    // constraint badge that happens to have landed on top of it. Being able
    // to grab a point matters more than being able to pick a badge.
    EntityId id = 0; int part = 0;
    // A selected constraint shows a red x at its corner: a click on that
    // removes the constraint.
    if (mySelConstraint) {
      for (const auto& g : constraintGlyphs()) {
        if (g.id != mySelConstraint) continue;
        const QPointF badge = myVp.toScreen(myPlane.to3d(g.u, g.v)) + QPointF(kDeleteBadgeDx, kDeleteBadgeDy);
        const QPointF here = myVp.toScreen(myPlane.to3d(u, v));
        if (std::hypot(badge.x() - here.x(), badge.y() - here.y()) <= 11) {
          const ConstraintId gone = mySelConstraint;
          mySelConstraint = 0;
          deleteConstraint(gone);
          emit changed();
          return;
        }
        break;
      }
    }
    // A selected fit spline's tangent handles sit over everything else.
    int side = 1;
    if (handleAtCursor(u, v, id, part, side)) {
      myArmed = Armed::Handle; myArmedEntity = id; myArmedPart = part; myHandleSide = side; myArmedPick = how;
      return;
    }
    if (pointAtCursor(u, v, id, part)) {
      selectConstraint(0);
      myArmed = Armed::Point; myArmedEntity = id; myArmedPart = part; myArmedPick = how;
      return;
    }
    // Then a constraint badge: it sits off the curve on purpose, and clicking
    // it is the only way to pick a constraint.
    ConstraintId cid = 0;
    if (constraintAt(u, v, cid)) {
      // Several at this spot: which one is asked, in a list that shows each
      // on the sketch as it is pointed at.
      const auto here = constraintsNear(cid);
      if (here.size() > 1) {
        myChoice = here;
        mySelection.clear(); myPointSel.clear();
        emit constraintChoice();
        return;
      }
      selectConstraint(cid);
      mySelection.clear(); myPointSel.clear();
      emit message("Constraint selected");
      emit changed();
      return;
    }
    selectConstraint(0);
    // On the origin, the origin is what is clicked -- it is lit there to say
    // so -- and not the line that happens to run through it: a diagonal across
    // a square drawn about the origin could not be tied to the origin from a
    // selection, because the second click only took the diagonal again. (The
    // line is picked anywhere else along it.)
    const bool origin = onBareOrigin(u, v);
    if (const EntityId curve = origin ? 0 : entityAt(u, v)) {
      myArmed = Armed::Curve; myArmedEntity = curve; myArmedPart = -1; myArmedPick = how;
      // Selecting happens now, so the curve lights up on the press; whether
      // it then MOVES is decided by whether the pointer does.
      if (!(how == Pick::Replace && isSelected(curve))) selectAt(u, v, how);
      return;
    }
    // Empty canvas: a drag from here draws a selection box.
    myArmed = Armed::Box; myArmedPick = how;
    return;
  }

  if (myTool == SketchTool::Offset && myOffsetPanel) {
    // With the Offset window open, a click picks or unpicks a curve; the
    // distance and the side are in the window.
    if (const EntityId curve = entityAt(u, v)) {
      toggleSelect(curve);
      emit panelPicksChanged();
    }
    emit changed();
    return;
  }

  if (myTool == SketchTool::SketchFillet && myPts.empty()) {
    // A click ON a corner rounds it: the two lines that end there.
    EntityId pid = 0; int part = 0;
    double px = 0, py = 0;
    if (pointAtCursor(u, v, pid, part) && mySketch->pointAt(pid, part, px, py)) {
      const double tol = std::max(snapTol(), 1e-9);
      // A point on each line, a little way from the corner: where it would
      // have been clicked.
      const double f = myFilletR > 0 ? 0.4 : 0.15;
      std::vector<std::pair<double, double>> along;
      for (const Entity& e : mySketch->entities()) {
        double x1, y1, x2, y2;
        if (e.type != GeomType::Line || !mySketch->lineOf(e.id, x1, y1, x2, y2)) continue;
        if (std::hypot(x1 - px, y1 - py) < tol) along.emplace_back(x1 + (x2 - x1) * f, y1 + (y2 - y1) * f);
        else if (std::hypot(x2 - px, y2 - py) < tol) along.emplace_back(x2 + (x1 - x2) * f, y2 + (y1 - y2) * f);
      }
      if (along.size() == 2) {
        myPts = along;
        commitTool(false);
        myPts.clear();
        myHasStart = false;
        emit panelPicksChanged();
        emit changed();
        return;
      }
    }
  }

  // --- a drawing tool: the point lands on the PRESS, so the rubber band is
  //     there for the whole of the gesture, not only after the first release.
  if (myValues->isOpen()) closeFields(true);
  double su = u, sv = v;
  snapPoint(su, sv);
  myCurU = su; myCurV = sv;

  if (isSplineTool(myTool)) {
    pushToolPoint(su, sv);
    myHasStart = true;
    emit changed();
    return;
  }
  const int want = clicksFor(myTool);
  if (want <= 0) { emit changed(); return; }

  if (!myPts.empty() &&
      std::hypot(su - myPts.back().first, sv - myPts.back().second) < 1e-9) {
    emit changed();
    return;                               // the same spot twice is not a point
  }
  pushToolPoint(su, sv);
  myHasStart = true;
  if (int(myPts.size()) < want) {
    if (myTool == SketchTool::Text)
      emit message("Pick the other corner");
    emit changed();
    return;
  }

  // Enough points: build it.
  const double firstU = myPts.front().first, firstV = myPts.front().second;
  const double endU = myPts.back().first, endV = myPts.back().second;
  if (myTool == SketchTool::Text) {
    // The two corners of the box: the window asks what to write in it --
    // once this press is over and done with, not in the middle of it.
    myPts.clear();
    myHasStart = false;
    myTextPath = 0;
    emit changed();
    // A second click all but on the first (the second half of a slow double
    // click) is no box: it would be a few hundredths across with the text
    // spilling out of it. It is text at that point.
    const bool noBox = std::fabs(endU - firstU) <= clickSlop() || std::fabs(endV - firstV) <= clickSlop();
    // (And, here and below, not while a rebuild is running in the background.)
    QMetaObject::invokeMethod(this, [this, firstU, firstV, endU, endV, ctrl, noBox] { build::whenIdle(this, [=, this] {
      if (!myActive) return;
      if (noBox) emit textRequested(firstU, firstV, 0, 0);
      else emit textBoxRequested(firstU, firstV, endU, endV, ctrl);
    }); }, Qt::QueuedConnection);
    return;
  }
  const bool ok = commitTool(ctrl);
  // A chain carries on from where this segment ended -- unless it has just
  // come back to where it started, which closes the loop and ends it.
  const bool closed = isChainingTool(myTool) && myChainStartValid &&
      std::hypot(endU - myChainStartU, endV - myChainStartV) < 1e-9;
  if (isChainingTool(myTool) && ok && !closed) {
    if (!myChainStartValid) { myChainStartValid = true; myChainStartU = firstU; myChainStartV = firstV; }
    pushToolPoint(endU, endV);
    myStartU = endU; myStartV = endV;
    myHasStart = true;
  } else {
    myPts.clear();
    myHasStart = false;
    myChainStartValid = false;
    if (closed) emit message("Profile closed");
  }
  emit changed();
}

void SketchSession::pointerReleased(double u, double v, bool ctrl) {
  if (!myActive) return;
  const bool wasDown = myButtonDown;
  myButtonDown = false;
  if (myTriad && myTriadPart) {
    // The triad follows what it moved.
    if (myTriadPart != 4) {
      double du = u - myTriadPressU, dv = v - myTriadPressV;
      if (myTriadPart == 1) dv = 0;
      if (myTriadPart == 2) du = 0;
      myTriadU += du;
      myTriadV += dv;
    }
    myTriadPart = 0;
    myDiag = mySketch->solve();
    resolveState();
    emit changed();
    return;
  }

  if (myHandleDrag) {
    myHandleDrag = false;
    myDiag = mySketch->solve();
    resolveState();
    return;
  }
  if (myArmed == Armed::Handle) { myArmed = Armed::None; return; }   // a click on a handle: nothing

  if (myDragging) {
    mySketch->endDrag();
    myDragging = false;
    myDragBlocked = false;
    myDiag = mySketch->solve();
    resolveState();
    return;
  }

  if (myTool == SketchTool::Select) {
    const Armed armed = myArmed;
    myArmed = Armed::None;
    if (myBoxLive) {
      myBoxLive = false;
      // Left-to-right encloses, right-to-left crosses.
      const QPointF a = myVp.toScreen(myPlane.to3d(myPressU, myPressV));
      const QPointF b = myVp.toScreen(myPlane.to3d(u, v));
      selectInBox(myPressU, myPressV, u, v, b.x() < a.x(), myArmedPick);
      return;
    }
    if (armed == Armed::Point) {
      const Entity* pe = mySketch->entity(myArmedEntity);
      if (pe && pe->type == GeomType::Point) {
        // A sketch point is a thing of its own: it is what is selected.
        auto it = std::find(mySelection.begin(), mySelection.end(), myArmedEntity);
        if (myArmedPick == Pick::Replace) { mySelection.clear(); myPointSel.clear(); mySelection.push_back(myArmedEntity); }
        else if (myArmedPick == Pick::Toggle && it != mySelection.end()) mySelection.erase(it);
        else if (it == mySelection.end()) mySelection.push_back(myArmedEntity);
      } else {
        // The end of a line, a centre, a pole: that POINT is selected, not
        // the curve it belongs to. Two of them can then be made to meet.
        const auto pk = std::make_pair(myArmedEntity, myArmedPart);
        auto it = std::find(myPointSel.begin(), myPointSel.end(), pk);
        if (myArmedPick == Pick::Replace) { mySelection.clear(); myPointSel.clear(); myPointSel.push_back(pk); }
        else if (myArmedPick == Pick::Toggle && it != myPointSel.end()) myPointSel.erase(it);
        else if (it == myPointSel.end()) myPointSel.push_back(pk);
        emit message(myPointSel.size() == 1 ? "1 point"
                                            : QString("%1 points").arg(myPointSel.size()));
      }
      emit changed();
    } else if (armed == Armed::Curve) {
      // A plain click on one of several selected curves reduces the selection
      // to that one -- it was left alone on the press in case this was a drag.
      if (myArmedPick == Pick::Replace && mySelection.size() > 1) {
        mySelection.clear(); myPointSel.clear();
        mySelection.push_back(myArmedEntity);
        emit changed();
      }
    } else if (armed == Armed::Box) {
      if (myArmedPick == Pick::Replace) clearSelection();
      // A plain click on the origin, with nothing drawn there: the origin is
      // what was clicked. It becomes a point of the sketch now (one step to
      // undo) and is selected, to be one of the things a constraint is put
      // between.
      if (onBareOrigin(myPressU, myPressV) && onBareOrigin(u, v)) {
        markUndo();
        const EntityId origin = ensureOrigin();
        myHoverOrigin = false;
        auto it = std::find(mySelection.begin(), mySelection.end(), origin);
        if (myArmedPick == Pick::Toggle && it != mySelection.end()) mySelection.erase(it);
        else if (it == mySelection.end()) mySelection.push_back(origin);
        emit changed();
      }
    }
    return;
  }

  if (isConstraintTool(myTool) || myTool == SketchTool::Dimension || isSplineTool(myTool)) return;
  if (!wasDown) return;

  // Press, DRAG, release with a two-point tool: the release is the second
  // point. A plain click leaves the first point down and waits for the next.
  const int want = clicksFor(myTool);
  double su = u, sv = v;
  snapPoint(su, sv);
  if (myTool == SketchTool::Text && myPts.size() == 1) {
    const bool dragged = std::hypot(su - myPts.front().first, sv - myPts.front().second) > clickSlop() &&
                         std::hypot(u - myPressU, v - myPressV) > clickSlop();
    const EntityId path = myTextPath;
    myTextPath = 0;
    if (dragged) {
      // Pressed, dragged, let go: the box is from the one to the other.
      const double firstU = myPts.front().first, firstV = myPts.front().second;
      myPts.clear();
      myHasStart = false;
      emit changed();
      QMetaObject::invokeMethod(this, [this, firstU, firstV, su, sv, ctrl] { build::whenIdle(this, [=, this] {
        if (myActive) emit textBoxRequested(firstU, firstV, su, sv, ctrl);
      }); }, Qt::QueuedConnection);
    } else if (path && mySketch->entity(path)) {
      // A click on a curve: the text runs along it.
      const double pu = myPressU, pv = myPressV;
      myPts.clear();
      myHasStart = false;
      emit changed();
      QMetaObject::invokeMethod(this, [this, pu, pv, path] { build::whenIdle(this, [=, this] {
        if (myActive && mySketch->entity(path)) emit textRequested(pu, pv, 0, path);
      }); }, Qt::QueuedConnection);
    }
    return;                                  // a plain click: the first corner is down, the next click is the other
  }
  if (want == 2 && myPts.size() == 1 &&
      std::hypot(su - myPts.front().first, sv - myPts.front().second) > clickSlop() &&
      std::hypot(u - myPressU, v - myPressV) > clickSlop()) {
    pushToolPoint(su, sv);
    const double endU = su, endV = sv;
    const double firstU = myPts.front().first, firstV = myPts.front().second;
    const bool ok = commitTool(ctrl);
    if (isChainingTool(myTool) && ok) {
      if (!myChainStartValid) { myChainStartValid = true; myChainStartU = firstU; myChainStartV = firstV; }
      pushToolPoint(endU, endV);
      myStartU = endU; myStartV = endV;
      myHasStart = true;
    } else {
      myPts.clear();
      myHasStart = false;
    }
    emit changed();
  }
}

void SketchSession::pointerDoubleClicked(double u, double v) {
  if (!myActive) return;
  // Double-click ends a chain where it stands, as Enter does.
  if (myTool != SketchTool::Select && (myHasStart || !myPts.empty())) { finishChain(); return; }
  ConstraintId id = 0;
  if (dimensionAt(u, v, id)) { editDimension(id); return; }
  const EntityId hit = entityAt(u, v);
  if (const Entity* e = hit ? mySketch->entity(hit) : nullptr; e && e->type == GeomType::Text)
    emit textRequested(0, 0, hit, 0);
}

void SketchSession::finishChain() {
  if (!myActive) return;
  if (myValues->isOpen()) { myValues->pressEnter(); return; }
  if (myTool == SketchTool::Text && myPts.size() == 1) {
    // One corner down and no second wanted: a text at that point, by its
    // anchor alone, with no box.
    const double pu = myPts.front().first, pv = myPts.front().second;
    myPts.clear();
    myHasStart = false;
    myTextPath = 0;
    emit changed();
    QMetaObject::invokeMethod(this, [this, pu, pv] { build::whenIdle(this, [=, this] {
      if (myActive) emit textRequested(pu, pv, 0, 0);
    }); }, Qt::QueuedConnection);
    return;
  }
  if (isSplineTool(myTool) && myPts.size() >= 2) {
    commitTool(false);
    myPts.clear();
    myHasStart = false;
    emit message("Spline done");
    emit changed();
    return;
  }
  if (myHasStart || !myPts.empty()) {
    myPts.clear();
    myHasStart = false;
    myChainStartValid = false;
    emit message("Chain ended");
    emit changed();
  }
}

void SketchSession::escape() {
  if (!myActive) return;
  if (myConflict.on()) { clearConflict(); return; }
  if (myValues->isOpen()) { myValues->pressEscape(); return; }
  if (myTriad) { endMoveTriad(); return; }
  clearHints();
  // Escape COMMITS a spline rather than discarding it: the points were the
  // whole gesture.
  if (isSplineTool(myTool) && myPts.size() >= 2) { finishChain(); return; }
  if (myHasStart || !myPts.empty() || !myDimPicks.empty()) {
    myPts.clear();
    myDimPicks.clear();
    myHasStart = false;
    myChainStartValid = false;
    emit message("Cancelled");
    emit changed();
    return;
  }
  if (!mySelection.empty() || !myPointSel.empty() || mySelConstraint) {
    clearSelection();
    selectConstraint(0);
    emit message("Cleared");
    return;
  }
  if (myTool != SketchTool::Select) {
    // Out of a constraint: back to the tool before it. Out of that: to none.
    const SketchTool back = isConstraintTool(myTool) ? myReturn : SketchTool::Select;
    setTool(back);
    if (back == SketchTool::Select) emit message("Select");
  }
}

// ------------------------------------------------- what a click will add
//
// Worked out the way the click itself will: the same inference and the same
// gate. The gate solves, so it is only asked again when what is on offer
// changes, not at every step of the mouse.

void SketchSession::updateHints(bool ctrl) {
  const bool line = myTool == SketchTool::Line || myTool == SketchTool::Polyline;
  const bool circle = myTool == SketchTool::CircleCenterDiameter || myTool == SketchTool::Circle2Point ||
                      myTool == SketchTool::Circle3Point;
  const bool arc = myTool == SketchTool::Arc3Point || myTool == SketchTool::ArcCenterPoint;
  if (ctrl || !myHasStart || !mySketch || !(line || circle || arc)) { clearHints(); return; }
  const Preview pv = preview();
  autoc::Draft d;
  if (line && pv.polyline.size() == 2 &&
      std::hypot(pv.polyline[1].first - pv.polyline[0].first, pv.polyline[1].second - pv.polyline[0].second) > clickSlop()) {
    d.type = GeomType::Line;
    d.at = {pv.polyline[0].first, pv.polyline[0].second, pv.polyline[1].first, pv.polyline[1].second};
  } else if (circle && !pv.circles.empty() && std::get<2>(pv.circles.front()) > clickSlop()) {
    d.type = GeomType::Circle;
    d.at = {std::get<0>(pv.circles.front()), std::get<1>(pv.circles.front()), std::get<2>(pv.circles.front())};
  } else if (arc && !pv.arcs.empty() && std::get<2>(pv.arcs.front()) > clickSlop()) {
    d.type = GeomType::Arc;
    const auto& a = pv.arcs.front();
    d.at = {std::get<0>(a), std::get<1>(a), std::get<2>(a), std::get<3>(a), std::get<4>(a)};
  } else {
    clearHints();
    return;
  }
  const auto cands = autoc::infer(*mySketch, d, 0, snapTol(), kAxisToleranceDeg);
  std::string key = std::to_string(mySketch->entities().size()) + "/" + std::to_string(mySketch->constraints().size()) +
                    "/" + std::to_string(mySketch->entities().empty() ? 0 : mySketch->entities().back().id);
  for (const auto& c : cands) {
    key += ";" + std::to_string(int(c.type));
    for (std::size_t i = 0; i < c.ops.size(); ++i) key += "," + std::to_string(c.ops[i]) + ":" + std::to_string(c.parts[i]);
  }
  if (key == myHintKey) return;
  myHintKey = key;
  myHints.clear();
  for (const auto& c : autoc::wouldAdd(*mySketch, d, cands))
    myHints.push_back({int(c.type), c.ops.size() > 1 ? c.ops[1] : EntityId(0)});
}

// ------------------------------------------------------- geometry commits

void SketchSession::commitLine(double u0, double v0, double u1, double v1, bool ctrl) {
  markUndo();
  const EntityId id = mySketch->addLine(u0, v0, u1, v1);
  if (myConstruction) mySketch->setConstruction(id, true);
  runGate(id, ctrl);
  myDiag = mySketch->solve();
  resolveState();
}

void SketchSession::commitCircle(double cu, double cv, double ru, double rv, bool ctrl) {
  const double r = std::hypot(ru - cu, rv - cv);
  if (r < 1e-9) return;
  markUndo();
  const EntityId id = mySketch->addCircle(cu, cv, r);
  if (myConstruction) mySketch->setConstruction(id, true);
  runGate(id, ctrl);
  myDiag = mySketch->solve();
  resolveState();
}

void SketchSession::runGate(EntityId justAdded, bool ctrl) {
  if (ctrl) {
    // Held Ctrl means "I meant exactly what I drew".
    emit message("Snap off");
    return;
  }
  const auto cands = autoc::inferFor(*mySketch, justAdded, snapTol(), kAxisToleranceDeg);
  if (cands.empty()) return;
  const auto verdict = autoc::screen(*mySketch, cands);
  if (!verdict.gateUsable) return;
  autoc::apply(*mySketch, verdict.accepted);

  const qint64 now = QDateTime::currentMSecsSinceEpoch();
  QStringList named;
  for (const auto& c : verdict.accepted) {
    myGlyphs.push_back({QString::fromStdString(c.glyph), c.gu, c.gv, now});
    named << QString::fromStdString(c.what);
  }
  myAccepted     += int(verdict.accepted.size());
  myRejConflict  += int(verdict.conflicting.size());
  myRejRedundant += int(verdict.redundant.size());
  myRejected      = myRejConflict + myRejRedundant;
  if (!named.isEmpty()) emit message(named.join(", "));
}

// ------------------------------------------------------- in-canvas values
//
// After a line, a circle or a rectangle is drawn its size is offered in a
// field at the geometry. Type a number and it becomes a dimension; carry on
// drawing and it does not. Nothing the user did not ask for is ever added to
// the sketch -- the earlier version dimensioned every line it drew.

void SketchSession::offerFields(EntityId e) {
  const Entity* ent = mySketch->entity(e);
  if (!ent) return;

  std::vector<FieldSpec> specs;
  std::vector<ConstraintId> made;
  auto tryDim = [&](ConstraintType t, const std::vector<EntityId>& ops,
                    const std::vector<int>& parts, double value, const QString& label) {
    autoc::Candidate c;
    c.type = t; c.ops = ops; c.parts = parts; c.value = value;
    // Only offer a field for a quantity the sketch has not already pinned.
    if (!autoc::reducesDof(*mySketch, c)) return;
    const ConstraintId id = mySketch->constrain(t, ops, parts, value);
    // A size that is only being offered holds nothing: see applyField().
    mySketch->setDriving(id, false);
    made.push_back(id);
    const Constraint* cc = mySketch->constraint(id);
    double au = 0, av = 0;
    if (!cc || !dimensionAnchor(id, au, av)) return;
    // Shown in the design's unit: the field is read back in it.
    specs.push_back({id, label, units::show(value), myPlane.to3d(au, av), {}});
  };

  if (ent->type == GeomType::Line) {
    double x1, y1, x2, y2;
    if (!mySketch->lineOf(e, x1, y1, x2, y2)) return;
    tryDim(ConstraintType::Distance, {e, e}, {0, 1}, std::hypot(x2 - x1, y2 - y1), "length");
  } else if (ent->type == GeomType::Circle) {
    double cx, cy, r;
    if (!mySketch->circleOf(e, cx, cy, r)) return;
    tryDim(ConstraintType::Diameter, {e}, {0}, 2 * r, "diameter");
  }
  if (specs.empty()) { for (ConstraintId id : made) mySketch->removeConstraint(id); return; }
  myEditorDims = made;
  openFields(specs, false);
}

void SketchSession::offerRectFields(EntityId width, EntityId height) {
  std::vector<FieldSpec> specs;
  std::vector<ConstraintId> made;
  for (const auto& [e, label] : {std::make_pair(width, QString("width")),
                                 std::make_pair(height, QString("height"))}) {
    double x1, y1, x2, y2;
    if (!mySketch->lineOf(e, x1, y1, x2, y2)) continue;
    const double len = std::hypot(x2 - x1, y2 - y1);
    const ConstraintId id = mySketch->constrain(ConstraintType::Distance, {e, e}, {0, 1}, len);
    // A size that is only being offered holds nothing: see applyField().
    mySketch->setDriving(id, false);
    made.push_back(id);
    double au = 0, av = 0;
    if (!dimensionAnchor(id, au, av)) continue;
    specs.push_back({id, label, units::show(len), myPlane.to3d(au, av), {}});
  }
  if (specs.empty()) { for (ConstraintId id : made) mySketch->removeConstraint(id); return; }
  myEditorDims = made;
  openFields(specs, false);
}

void SketchSession::openFields(const std::vector<FieldSpec>& specs, bool focus) {
  // Snapshot the pose so Escape can put the geometry back exactly.
  mySketch->snapshot();
  myEditorOwnsSnapshot = true;
  myFieldExpr.clear();
  for (const auto& sp : specs) myFieldExpr.push_back(mySketch->expressionOf(sp.dim));
  myDiag = mySketch->solve();
  myValues->open(specs, focus);
  emit changed();
}

void SketchSession::editDimension(ConstraintId id) {
  if (!mySketch) return;
  const Constraint* c = mySketch->constraint(id);
  if (!c || !c->isDimension()) return;
  closeFields(true);
  c = mySketch->constraint(id);
  if (!c) return;
  double au = 0, av = 0;
  if (!dimensionAnchor(id, au, av)) return;
  markUndo();
  myEditorDims.clear();   // an existing dimension is not ours to remove
  FieldSpec sp;
  sp.dim = id;
  sp.label = QString::fromStdString(c->name);
  sp.initial = std::fabs(fc::sketch::Sketch::toUser(*c));
  if (c->type != ConstraintType::Angle) sp.initial = units::show(sp.initial);
  sp.anchor = myPlane.to3d(au, av);
  sp.text = QString::fromStdString(c->expression);     // shows the expression, if bound
  openFields({sp}, true);
  emit message(QString("%1")
                 .arg(sp.label));
}

void SketchSession::closeFields(bool commit) {
  if (!myValues->isOpen()) { myEditorDims.clear(); myEditorOwnsSnapshot = false; return; }
  if (commit) {
    // Fields nobody typed in are simply dismissed.
    bool any = false;
    for (int i = 0; i < myValues->count(); ++i) if (myValues->touched(i)) any = true;
    if (any) myValues->pressEnter();
    if (myValues->isOpen()) onCommitted();
  } else {
    myValues->pressEscape();
  }
}

// Store what a field says: a plain number as a value, anything else as an
// expression the dimension stays bound to.
void SketchSession::applyField(int index, const QString& text, bool final) {
  if (!mySketch || index < 0 || index >= myValues->count()) return;
  const ConstraintId dim = myValues->spec(index).dim;
  const Constraint* c = mySketch->constraint(dim);
  if (!c) return;
  // A size offered at what was just drawn is a question, and until it is
  // answered it holds nothing: the sketch is exactly as free as it was, and
  // says so. (The offers were dimensions from the moment they appeared, so a
  // rectangle drawn about the origin read "Fully constrained" with nothing
  // about it dimensioned.) Typing in the field is the answer.
  if (!c->driving && std::find(myEditorDims.begin(), myEditorDims.end(), dim) != myEditorDims.end())
    mySketch->setDriving(dim, true);
  const std::string t = text.trimmed().toStdString();
  double typed = 0;
  if (fc::sketch::isPlainNumber(t, typed)) {
    mySketch->setExpression(dim, "");
    if (c->type != ConstraintType::Angle) typed = units::take(typed);
    double v = fc::sketch::Sketch::fromUser(*c, typed);
    // A dimension drawn on the negative side keeps its side: the number the
    // user types is a size, not a signed coordinate.
    if (c->value < 0 && v > 0) v = -v;
    mySketch->setValue(dim, v);
  } else {
    double v = 0;
    if (!mySketch->evaluate(t, v, nullptr, dim)) return;
    mySketch->setExpression(dim, t);
    mySketch->setValue(dim, fc::sketch::Sketch::fromUser(*c, v));
  }
  if (final) emit message(QString("%1 = %2").arg(QString::fromStdString(c->name), text.trimmed()));
}

void SketchSession::onPreview(int index, double) {
  if (!mySketch) return;
  const ConstraintId dim = myValues->spec(index).dim;
  const Constraint* c = mySketch->constraint(dim);
  if (!c) return;
  const double previous = c->value;
  const std::string previousExpr = c->expression;

  applyField(index, myValues->fieldText(index), false);
  auto d = mySketch->solve();
  if (d.status == SolveStatus::Failed || d.status == SolveStatus::Conflicting) {
    // Hold the last solvable pose. No dialog, and the text the user typed
    // stays in the field: a red border is enough to say "not yet".
    mySketch->setExpression(dim, previousExpr);
    mySketch->setValue(dim, previous);
    myDiag = mySketch->solve();
    myValues->setFieldInvalid(index, true);
    emit message(QString("%1 cannot be that")
                   .arg(myValues->spec(index).label));
  } else {
    myDiag = d;
    myValues->setFieldInvalid(index, false);
  }
  myValues->reposition();
  resolveState();
}

void SketchSession::onCancelled() {
  if (!mySketch) { myValues->close(); return; }
  for (int i = 0; i < myValues->count() && i < int(myFieldExpr.size()); ++i)
    mySketch->setExpression(myValues->spec(i).dim, myFieldExpr[std::size_t(i)]);
  for (ConstraintId id : myEditorDims) mySketch->removeConstraint(id);
  myEditorDims.clear();
  if (myEditorOwnsSnapshot) mySketch->restore();
  myEditorOwnsSnapshot = false;
  myValues->close();
  myDiag = mySketch->solve();
  emit message("Cancelled");
  resolveState();
}

void SketchSession::onCommitted() {
  // Offered dimensions the user never touched are removed: they were a
  // question, and it was not answered.
  if (mySketch)
    for (int i = 0; i < myValues->count(); ++i) {
      const ConstraintId dim = myValues->spec(i).dim;
      const bool offered = std::find(myEditorDims.begin(), myEditorDims.end(), dim) != myEditorDims.end();
      if (offered && !myValues->touched(i)) mySketch->removeConstraint(dim);
    }
  myEditorDims.clear();
  myEditorOwnsSnapshot = false;
  myValues->close();
  if (mySketch) myDiag = mySketch->solve();
  resolveState();
}

// ------------------------------------------------------------ dimensions

// Where a dimension's text sits: where the user put it, or a sensible place
// off the geometry it measures.
bool SketchSession::dimensionAnchor(ConstraintId id, double& u, double& v) const {
  if (!mySketch) return false;
  const Constraint* cp = mySketch->constraint(id);
  if (!cp) return false;
  const Constraint& c = *cp;
  if (c.hasLabel) { u = c.labelU; v = c.labelV; return true; }
  const fc::sketch::Sketch& s = *mySketch;
  const double gap = std::max(myVp.pixelSize() * 30.0, 1e-6);
  switch (c.type) {
    case ConstraintType::Distance:
    case ConstraintType::DistanceX:
    case ConstraintType::DistanceY: {
      if (c.operands.size() < 2 || c.operandPart.size() < 2) return false;
      double x1, y1, x2, y2;
      if (!s.pointAt(c.operands[0], c.operandPart[0], x1, y1)) return false;
      if (c.operandPart[1] < 0) {
        // Point to line: halfway to the foot of the perpendicular.
        double ax, ay, bx, by;
        if (!s.lineOf(c.operands[1], ax, ay, bx, by)) return false;
        const double dx = bx - ax, dy = by - ay, len = std::hypot(dx, dy);
        if (len < 1e-12) return false;
        const double t = ((x1 - ax) * dx + (y1 - ay) * dy) / (len * len);
        x2 = ax + t * dx; y2 = ay + t * dy;
        u = 0.5 * (x1 + x2) + dx / len * gap; v = 0.5 * (y1 + y2) + dy / len * gap;
        return true;
      }
      if (!s.pointAt(c.operands[1], c.operandPart[1], x2, y2)) return false;
      u = 0.5 * (x1 + x2); v = 0.5 * (y1 + y2);
      {
        double mu = 0, mv = 0;
        const bool haveMid = centroid(mu, mv);
        if (c.type == ConstraintType::DistanceY) { u += (haveMid && u < mu) ? -gap : gap; return true; }
        if (c.type == ConstraintType::DistanceX) { v += (haveMid && v > mv) ? gap : -gap; return true; }
      }
      const double dx = x2 - x1, dy = y2 - y1, len = std::hypot(dx, dy);
      if (len < 1e-12) return true;
      // Off to the side, AWAY from the middle of the sketch, so a profile's
      // dimensions sit around it rather than piled up inside it.
      double nx = -dy / len, ny = dx / len;
      double mu = 0, mv = 0;
      if (centroid(mu, mv) && nx * (u - mu) + ny * (v - mv) < 0) { nx = -nx; ny = -ny; }
      u += nx * gap; v += ny * gap;
      return true;
    }
    case ConstraintType::Radius:
    case ConstraintType::Diameter: {
      if (c.operands.empty()) return false;
      double cx, cy, r;
      if (!s.circleOf(c.operands[0], cx, cy, r)) {
        double sx, sy;
        if (!s.pointAt(c.operands[0], 2, cx, cy) || !s.pointAt(c.operands[0], 0, sx, sy)) return false;
        r = std::hypot(sx - cx, sy - cy);
      }
      u = cx + 0.707 * (r + gap); v = cy + 0.707 * (r + gap);
      return true;
    }
    case ConstraintType::Angle: {
      if (c.operands.size() < 2) return false;
      double ax1, ay1, ax2, ay2, bx1, by1, bx2, by2;
      if (!s.lineOf(c.operands[0], ax1, ay1, ax2, ay2)) return false;
      if (!s.lineOf(c.operands[1], bx1, by1, bx2, by2)) return false;
      const double d1x = ax2 - ax1, d1y = ay2 - ay1, d2x = bx2 - bx1, d2y = by2 - by1;
      const double den = d1x * d2y - d1y * d2x;
      if (std::fabs(den) < 1e-12) return false;
      const double t = ((bx1 - ax1) * d2y - (by1 - ay1) * d2x) / den;
      const double vx = ax1 + t * d1x, vy = ay1 + t * d1y;
      // Along the bisector of the two lines as drawn.
      const double l1 = std::hypot(d1x, d1y), l2 = std::hypot(d2x, d2y);
      double bx = d1x / l1 + d2x / l2, by = d1y / l1 + d2y / l2;
      const double bl = std::hypot(bx, by);
      if (bl < 1e-9) { bx = -d1y / l1; by = d1x / l1; } else { bx /= bl; by /= bl; }
      const double rho = std::max(0.35 * std::min(l1, l2), gap);
      u = vx + bx * rho; v = vy + by * rho;
      return true;
    }
    case ConstraintType::CoordinateX:
    case ConstraintType::CoordinateY:
      if (c.operands.empty()) return false;
      return s.pointAt(c.operands[0], c.operandPart.empty() ? 0 : c.operandPart[0], u, v);
    case ConstraintType::Offset: {
      // Beside the gap it measures, not in it: the gap is often too narrow
      // for a number.
      double su, sv, cu, cv;
      if (!offsetSpan(c, su, sv, cu, cv)) return false;
      const double dx = cu - su, dy = cv - sv, len = std::hypot(dx, dy);
      u = 0.5 * (su + cu); v = 0.5 * (sv + cv);
      if (len > 1e-12) { u += -dy / len * gap; v += dx / len * gap; }
      return true;
    }
    default: return false;
  }
}

bool SketchSession::offsetSpan(const Constraint& c, double& su, double& sv, double& cu, double& cv) const {
  if (!mySketch || c.type != ConstraintType::Offset || c.operands.size() < 2) return false;
  const fc::sketch::Sketch& s = *mySketch;
  const EntityId src = c.operands[0], copy = c.operands[1];
  double x1, y1, x2, y2, a1, b1, a2, b2;
  if (s.lineOf(src, x1, y1, x2, y2) && s.lineOf(copy, a1, b1, a2, b2)) {
    // From the middle of the copy straight across to its source.
    const double dx = x2 - x1, dy = y2 - y1, len2 = dx * dx + dy * dy;
    if (len2 < 1e-18) return false;
    cu = (a1 + a2) / 2; cv = (b1 + b2) / 2;
    const double t = ((cu - x1) * dx + (cv - y1) * dy) / len2;
    su = x1 + t * dx; sv = y1 + t * dy;
    return true;
  }
  double cx, cy, r, nx, ny, nr;
  if (!s.circleOf(src, cx, cy, r) || !s.circleOf(copy, nx, ny, nr)) return false;
  // Out from the centre: through the middle of an arc; for a circle towards
  // where its text has been put, or up and to the right, where a radius is
  // written.
  double ang = c.hasLabel ? std::atan2(c.labelV - cy, c.labelU - cx) : M_PI / 4;
  double e0x, e0y, e1x, e1y;
  const Entity* ce = s.entity(copy);
  if (ce && ce->type == GeomType::Arc && s.pointAt(copy, 0, e0x, e0y) && s.pointAt(copy, 1, e1x, e1y)) {
    const double a0 = std::atan2(e0y - ny, e0x - nx);
    double sweep = std::atan2(e1y - ny, e1x - nx) - a0;
    while (sweep <= 0) sweep += 2 * M_PI;
    ang = a0 + sweep / 2;
  }
  su = cx + r * std::cos(ang);   sv = cy + r * std::sin(ang);
  cu = nx + nr * std::cos(ang);  cv = ny + nr * std::sin(ang);
  return true;
}

bool SketchSession::isEditing(ConstraintId id) const {
  if (!myValues->isOpen()) return false;
  for (int i = 0; i < myValues->count(); ++i)
    if (myValues->spec(i).dim == id) return true;
  return false;
}

bool SketchSession::centroid(double& u, double& v) const {
  if (!mySketch) return false;
  double su = 0, sv = 0; int n = 0;
  for (const Entity& e : mySketch->entities())
    for (int p : handlesOf(*mySketch, e)) {
      double x, y;
      if (!mySketch->pointAt(e.id, p, x, y)) continue;
      su += x; sv += y; ++n;
    }
  if (!n) return false;
  u = su / n; v = sv / n;
  return true;
}

bool SketchSession::dimensionAt(double u, double v, ConstraintId& out) const {
  if (!mySketch) return false;
  // The painter knows exactly where it drew each dimension's box; this is the
  // fallback for callers that only have sketch coordinates.
  const QPointF at = myVp.toScreen(myPlane.to3d(u, v));
  return const_cast<Viewport&>(myVp).painter().dimensionAt(at, out);
}

QString SketchSession::dimensionLabel(ConstraintId id) const {
  if (!mySketch) return {};
  const Constraint* c = mySketch->constraint(id);
  if (!c) return {};
  double v = fc::sketch::Sketch::toUser(*c);
  if (c->type != ConstraintType::Angle) v = units::show(v);
  QString text = QString("%1 = %2").arg(QString::fromStdString(c->name)).arg(std::fabs(v), 0, 'f', units::places());
  if (c->type == ConstraintType::Angle) text += QChar(0x00B0);
  else text += units::suffix();
  if (!c->expression.empty()) text += QString("   (%1)").arg(QString::fromStdString(c->expression));
  return text;
}

void SketchSession::setHoveredDimension(ConstraintId id) {
  if (myHoverDim == id) return;
  myHoverDim = id;
  if (id) emit message(dimensionLabel(id) +
                       (myValues->armed() ? QString()
                                          : QString()));
  emit changed();
}

// While a value is being typed, clicking another dimension REFERS to it: its
// name goes in at the caret, and the dimension being edited stays bound to it.
bool SketchSession::clickDimension(ConstraintId id) {
  if (!mySketch) return false;
  const Constraint* c = mySketch->constraint(id);
  if (!c || c->name.empty()) return false;
  if (!myValues->armed()) return false;
  // Not itself.
  if (myValues->focusIndex() >= 0 && myValues->spec(myValues->focusIndex()).dim == id) return false;
  myValues->insertReference(QString::fromStdString(c->name));
  emit message(QString("= %1").arg(QString::fromStdString(c->name)));
  return true;
}

void SketchSession::moveDimensionLabel(ConstraintId id, double u, double v) {
  if (!mySketch) return;
  mySketch->setLabel(id, u, v);
  emit changed();
}

ConstraintId SketchSession::createDimension(
    const std::vector<std::pair<EntityId, int>>& given, double u, double v) {
  if (!mySketch || given.empty()) return 0;
  auto* sk = mySketch;
  // A sketch point has one point, whichever way it was picked.
  std::vector<std::pair<EntityId, int>> picks = given;
  for (auto& p : picks)
    if (const Entity* e = sk->entity(p.first); e && e->type == GeomType::Point && p.second < 0) p.second = 0;
  auto typeOf = [&](EntityId id) { const Entity* e = sk->entity(id); return e ? e->type : GeomType::Point; };
  auto isCurve = [&](const std::pair<EntityId, int>& p) { return p.second < 0; };

  ConstraintType type = ConstraintType::Distance;
  std::vector<EntityId> ops;
  std::vector<int> parts;
  double value = 0;

  // Two points measured straight across, level, or plumb -- decided by where
  // the text is put, as Fusion does: beside the pair gives the vertical
  // distance, above or below gives the horizontal one, anywhere else the
  // direct distance.
  auto betweenPoints = [&](EntityId a, int pa, EntityId b, int pb) {
    double x1, y1, x2, y2;
    if (!sk->pointAt(a, pa, x1, y1) || !sk->pointAt(b, pb, x2, y2)) return false;
    const double lo_u = std::min(x1, x2), hi_u = std::max(x1, x2);
    const double lo_v = std::min(y1, y2), hi_v = std::max(y1, y2);
    const bool slanted = std::fabs(x2 - x1) > 1e-7 && std::fabs(y2 - y1) > 1e-7;
    ops = {a, b}; parts = {pa, pb};
    if (slanted && u > lo_u && u < hi_u && (v < lo_v || v > hi_v)) {
      type = ConstraintType::DistanceX;
      if (x2 < x1) { ops = {b, a}; parts = {pb, pa}; }
      value = std::fabs(x2 - x1);
    } else if (slanted && v > lo_v && v < hi_v && (u < lo_u || u > hi_u)) {
      type = ConstraintType::DistanceY;
      if (y2 < y1) { ops = {b, a}; parts = {pb, pa}; }
      value = std::fabs(y2 - y1);
    } else {
      type = ConstraintType::Distance;
      value = std::hypot(x2 - x1, y2 - y1);
    }
    return value > 1e-9;
  };
  auto pointToLine = [&](EntityId p, int pp, EntityId l) {
    double px, py, x1, y1, x2, y2;
    if (!sk->pointAt(p, pp, px, py) || !sk->lineOf(l, x1, y1, x2, y2)) return false;
    const double len = std::hypot(x2 - x1, y2 - y1);
    if (len < 1e-12) return false;
    type = ConstraintType::Distance;
    ops = {p, l}; parts = {pp, -1};
    value = std::fabs((x2 - x1) * (py - y1) - (y2 - y1) * (px - x1)) / len;
    return value > 1e-9;
  };

  bool ok = false;
  if (picks.size() == 1) {
    const auto& a = picks[0];
    const GeomType t = typeOf(a.first);
    if (isCurve(a) && t == GeomType::Line) ok = betweenPoints(a.first, 0, a.first, 1);
    else if (isCurve(a) && t == GeomType::Circle) {
      double cx, cy, r;
      if (sk->circleOf(a.first, cx, cy, r)) { type = ConstraintType::Diameter; ops = {a.first}; parts = {0}; value = 2 * r; ok = true; }
    } else if (isCurve(a) && t == GeomType::Arc) {
      double cx, cy, sx, sy;
      if (sk->pointAt(a.first, 2, cx, cy) && sk->pointAt(a.first, 0, sx, sy)) {
        type = ConstraintType::Radius; ops = {a.first}; parts = {0};
        value = std::hypot(sx - cx, sy - cy); ok = true;
      }
    }
    if (!ok) { emit message("Pick a line, circle or two points first"); return 0; }
  } else {
    auto a = picks[0], b = picks[1];
    const GeomType ta = typeOf(a.first), tb = typeOf(b.first);
    const bool la = isCurve(a) && ta == GeomType::Line, lb = isCurve(b) && tb == GeomType::Line;
    auto centreOf = [&](std::pair<EntityId, int>& p, GeomType t) {
      // A circle or arc picked by its curve stands for its centre.
      if (isCurve(p) && (t == GeomType::Circle || t == GeomType::Arc)) p.second = 2;
    };
    if (la && lb) {
      double ax1, ay1, ax2, ay2, bx1, by1, bx2, by2;
      sk->lineOf(a.first, ax1, ay1, ax2, ay2);
      sk->lineOf(b.first, bx1, by1, bx2, by2);
      const double cross = (ax2 - ax1) * (by2 - by1) - (ay2 - ay1) * (bx2 - bx1);
      const double l1 = std::hypot(ax2 - ax1, ay2 - ay1), l2 = std::hypot(bx2 - bx1, by2 - by1);
      if (l1 < 1e-12 || l2 < 1e-12) { emit message("No length"); return 0; }
      if (std::fabs(cross) < 1e-6 * l1 * l2) {
        // Parallel: the distance between them.
        ok = pointToLine(a.first, 0, b.first);
      } else {
        // Two lines make four corners. The one measured is the one the label
        // was put in: the two rays from where the lines cross, one along each
        // line, that the label lies between -- the narrowest such pair.
        const double a1 = std::atan2(ay2 - ay1, ax2 - ax1), a2 = std::atan2(by2 - by1, bx2 - bx1);
        const double tv = ((bx1 - ax1) * (by2 - by1) - (by1 - ay1) * (bx2 - bx1)) / cross;
        const double vx = ax1 + tv * (ax2 - ax1), vy = ay1 + tv * (ay2 - ay1);
        const double al = std::atan2(v - vy, u - vx);
        auto norm = [](double x) { while (x < 0) x += 2 * M_PI; while (x >= 2 * M_PI) x -= 2 * M_PI; return x; };
        double best = 1e9;
        type = ConstraintType::Angle;
        for (int fa = 0; fa < 2; ++fa)
          for (int fb = 0; fb < 2; ++fb) {
            const double ra = a1 + fa * M_PI, rb = a2 + fb * M_PI;
            // counter-clockwise from the first line's ray to the second's ...
            double span = norm(rb - ra);
            if (span > 1e-9 && norm(al - ra) <= span && span < best) {
              best = span; ops = {a.first, b.first}; parts = {fa, fb}; value = span;
            }
            // ... or from the second's to the first's
            span = norm(ra - rb);
            if (span > 1e-9 && norm(al - rb) <= span && span < best) {
              best = span; ops = {b.first, a.first}; parts = {fb, fa}; value = span;
            }
          }
        ok = best < 1e8;
      }
    } else if (la || lb) {
      auto& ln = la ? a : b;
      auto& other = la ? b : a;
      centreOf(other, la ? tb : ta);
      if (isCurve(other)) { emit message("Pick a point first"); return 0; }
      ok = pointToLine(other.first, other.second, ln.first);
    } else {
      centreOf(a, ta);
      centreOf(b, tb);
      if (isCurve(a) || isCurve(b)) { emit message("Cannot measure those"); return 0; }
      ok = betweenPoints(a.first, a.second, b.first, b.second);
    }
    if (!ok) { emit message("Nothing to measure"); return 0; }
  }

  markUndo();
  const ConstraintId made = sk->constrain(type, ops, parts, value);
  if (!made) return 0;
  sk->setLabel(made, u, v);
  myDiag = sk->solve();
  // Fusion offers a DRIVEN (reference) dimension when a driving one would
  // over-constrain. That is better than refusing: the measurement is usually
  // what was wanted anyway.
  bool over = myDiag.status == SolveStatus::Conflicting || myDiag.status == SolveStatus::Failed;
  if (!over)
    for (const auto& g : myDiag.dependencyGroups)
      if (std::find(g.begin(), g.end(), made) != g.end()) { over = true; break; }
  if (!over)
    over = std::find(myDiag.overDetermined.begin(), myDiag.overDetermined.end(), made) !=
           myDiag.overDetermined.end();
  if (over) {
    sk->setDriving(made, false);
    myDiag = sk->solve();
    emit message("Reference dimension");
    resolveState();
    return made;
  }
  resolveState();
  editDimension(made);
  return made;
}

// ------------------------------------------------------------ state

void SketchSession::resolveState() { emit changed(); }
