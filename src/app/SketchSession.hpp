// Sketch mode: the controller that turns pointer gestures into sketch
// geometry, constraints and dimensions.
//
// Every gesture enters through pointerPressed / pointerMoved /
// pointerReleased in SKETCH PLANE coordinates. The viewport converts pixels
// to plane coordinates and calls these; --selftest-ui calls exactly the same
// functions with plane coordinates directly. There is no second path, so the
// test drives the code the user drives.
//
// Dragging an existing sketch point goes through Sketch::beginDrag /
// dragTo / endDrag and nothing else: those already sub-step the move as a
// homotopy and reject a step that would flip the sketch, and a dragTo that
// returns false means the entity has hit a constraint limit. That is
// reported as the entity STOPPING -- the geometry is already back at its
// last good pose when dragTo returns -- not as a flicker.

#pragma once
#include <algorithm>
#include <array>
#include "SketchDXF.hpp"
#include <functional>

#include "SketchPlane.hpp"
#include "ValueEditor.hpp"

#include <QObject>
#include <QString>

#include "Document.hpp"
#include "Sketch.hpp"

#include <tuple>
#include <utility>
#include <vector>

class Viewport;

// Fusion's sketch tool set. The order is the CREATE then MODIFY dropdown
// order, and every value below is a tool the user can actually reach from the
// SKETCH tab -- there are no reserved-for-later members.
//
// Tools are driven by a CLICK COUNT, not by bespoke state per tool: a tool
// declares how many points it needs, the session accumulates them, and the
// commit runs once the last one lands. That is what makes a 3-point arc and a
// 2-point rectangle the same amount of code, and it is why press-drag-release
// and click-click both work for every two-point tool.
enum class SketchTool {
  Select,
  // geometry
  Line, Polyline,
  Rectangle2Point, Rectangle3Point, RectangleCenter,
  CircleCenterDiameter, Circle2Point, Circle3Point,
  Arc3Point, ArcCenterPoint, ArcTangent,
  PolygonInscribed, PolygonCircumscribed, PolygonEdge,
  Ellipse,
  SplineFit, SplineControl,
  SketchRectPattern, SketchCircPattern, ProjectGeometry,
  SlotCenterToCenter, SlotOverall,
  Point, Text,
  LineMidpoint, Circle2Tangent, Circle3Tangent, SlotCenterPoint, SlotArc3Point, SlotArcCenter,
  Conic, BlendCurve, SketchChamfer, SplineInsertPoint,
  // modify
  SketchFillet, Trim, Extend, Break, Offset, MirrorGeometry,
  // annotation
  Dimension,
  // constraints -- these consume the current selection, not clicks
  ConHorizVert, ConCoincident, ConTangent, ConEqual, ConParallel,
  ConPerpendicular, ConFix, ConMidpoint, ConConcentric, ConCollinear,
  ConSymmetry, ConCurvature,
};

// What a line of sketch text is made of, as the Text dialog edits it.
struct TextSpec {
  QString text = "Text";
  QString font = "DejaVu Sans";
  double  height = 10;       // mm
  double  angleDeg = 0;
  bool    bold = false, italic = false;
  int     align = 0;         // 0 left, 1 centre, 2 right
  bool    flip = false;      // on a path: the other side
  // In a box (a frame of guide lines the text is placed by): `align` is then
  // left, centre or right ACROSS the box, `valign` bottom (0), middle (1) or
  // top (2) UP it, and the angle is the box's own.
  bool    boxed = false;
  int     valign = 1;
};

// How many clicks the tool needs before it commits. 0 means the tool acts on
// the current selection or on a single pick rather than on accumulated points.
int clicksFor(SketchTool t);
bool isConstraintTool(SketchTool t);
// The icon that stands for a kind of constraint (a fc::sketch::ConstraintType
// as an int): the one on the button that makes it. Empty when it has none.
QString constraintIconName(int constraintType);
// A tool that restarts at the previous end point, so a chain of segments is
// one gesture per segment rather than a fresh start each time.
bool isChainingTool(SketchTool t);
// A spline ends on Escape rather than after a fixed number of clicks.
bool isSplineTool(SketchTool t);

// The point of a sketch that is its origin: a fixed one, there once something
// has been tied to it. 0 when it is not there and `make` does not ask for it.
fc::sketch::EntityId originEntity(fc::sketch::Sketch& s, bool make);

class SketchSession : public QObject {
  Q_OBJECT
public:
  SketchSession(fc::Document& doc, Viewport& vp, QObject* parent = nullptr);
  ~SketchSession() override;

  bool active() const { return myActive; }
  bool enter(const SketchPlane& p);
  // Start a sketch anchored to a picked face, so the sketch follows that face
  // when the model changes rather than floating on a fixed plane.
  bool enterOnFace(const SketchPlane& p, const fc::ElementKey& face);
  // Re-open an EXISTING sketch for editing, rather than creating a new one.
  // Double-clicking a Sketch node has to land here: routing it through enter()
  // would add a second empty sketch beside the one the user wanted to change.
  bool reopen(fc::FeatureId sketchFeature, const SketchPlane& p);
  void cancel();
  // Exit sketch mode, keeping the sketch. This is what Fusion's Finish Sketch
  // does -- it does NOT extrude. Extrude is a separate command, and
  // conflating them means re-opening a sketch to change a dimension and
  // finishing it adds a SECOND solid instead of updating the one that was
  // already built on it.
  bool finish();
  // Exit and extrude in one step. Kept for the marking menu's quick path and
  // for tests; Finish Sketch does not use it.
  fc::FeatureId finishAndPad(double height, int op = 1);

  void       setTool(SketchTool t);
  SketchTool tool() const { return myTool; }
  void       setConstructionMode(bool on) { myConstruction = on; }
  bool       constructionMode() const { return myConstruction; }

  // --- pointer, in sketch plane coordinates ------------------------------
  void pointerMoved   (double u, double v, bool ctrl);
  // `shift` adds to the selection, `ctrl` toggles membership, neither
  // replaces it -- the convention every CAD app and every file manager shares.
  // While a DRAWING tool is armed, ctrl means something different (suppress
  // inference), which is also what Fusion does.
  void pointerPressed (double u, double v, bool ctrl, bool shift = false);
  void pointerReleased(double u, double v, bool ctrl);
  void pointerDoubleClicked(double u, double v);
  void escape();
  // End the chain or spline in hand, keeping what was drawn. Enter does this.
  void finishChain();
  // Leave the sketch and throw away everything done since it was opened; a
  // sketch that was created by this session is removed altogether.
  void discard();

  // --- constraint glyphs --------------------------------------------------
  //
  // A constraint you cannot see is a constraint you cannot reason about, and
  // one you cannot delete without a dialog. Fusion draws a small glyph beside
  // the geometry each one acts on; clicking it selects it and Delete removes
  // it. Without this the CONSTRAINTS panel is a one-way door.
  struct Glyphs { fc::sketch::ConstraintId id; double u, v; int type; };
  std::vector<Glyphs> constraintGlyphs() const;
  // Half-size of a constraint glyph in MODEL units, derived from the view
  // scale so the marks stay a constant size on screen as you zoom.
  double glyphScale() const;
  bool constraintAt(double u, double v, fc::sketch::ConstraintId& out) const;
  bool deleteConstraint(fc::sketch::ConstraintId id);
  void setShowConstraints(bool on) { myShowConstraints = on; }
  bool showConstraints() const { return myShowConstraints; }
  fc::sketch::ConstraintId selectedConstraint() const { return mySelConstraint; }
  void selectConstraint(fc::sketch::ConstraintId id);

  // --- dimensions --------------------------------------------------------
  bool dimensionAt(double u, double v, fc::sketch::ConstraintId& out) const;
  bool dimensionAnchor(fc::sketch::ConstraintId id, double& u, double& v) const;
  QString dimensionLabel(fc::sketch::ConstraintId id) const;
  void setHoveredDimension(fc::sketch::ConstraintId id);
  // A dimension whose value field is open: the field takes the place of its
  // text, so the painter does not draw both on top of each other.
  bool isEditing(fc::sketch::ConstraintId id) const;
  // The middle of everything drawn, so labels and badges can be put on the
  // OUTSIDE of a profile rather than in it.
  bool centroid(double& u, double& v) const;
  fc::sketch::ConstraintId hoveredDimension() const { return myHoverDim; }
  // Route a click on a dimension: while a value field is armed this inserts
  // the dimension's name at the caret instead of selecting it.
  bool clickDimension(fc::sketch::ConstraintId id);
  // Open the in-canvas editor on an existing dimension.
  void editDimension(fc::sketch::ConstraintId id);
  // Put a dimension's text somewhere else. One undo step per drag.
  void moveDimensionLabel(fc::sketch::ConstraintId id, double u, double v);
  // Make a dimension from what was picked, with its text at (u, v). `picks`
  // are (entity, part) with part -1 meaning the curve itself. Returns the new
  // dimension, or 0 with the reason in message().
  fc::sketch::ConstraintId createDimension(
      const std::vector<std::pair<fc::sketch::EntityId, int>>& picks, double u, double v);
  // What the Dimension tool has picked so far.
  const std::vector<std::pair<fc::sketch::EntityId, int>>& dimensionPicks() const { return myDimPicks; }

  fc::sketch::Sketch* sketch() const { return mySketch; }
  fc::FeatureId       sketchFeature() const { return myFeature; }
  const SketchPlane&  plane() const { return myPlane; }
  ValueEditor&        values() { return *myValues; }

  const fc::sketch::Diagnosis& diagnosis() const { return myDiag; }
  int autoAccepted() const { return myAccepted; }
  int autoRejected() const { return myRejected; }
  // Candidates the gate threw out, split by reason. The conflicting count
  // staying at zero in normal use is the point: a conflicting candidate is
  // supposed to be impossible to reach the sketch, not rare.
  int autoRejectedConflicting() const { return myRejConflict; }
  int autoRejectedRedundant() const { return myRejRedundant; }

  // --- what the overlay draws --------------------------------------------
  struct Glyph { QString text; double u = 0, v = 0; qint64 born = 0; };

  bool rubberActive() const { return myHasStart; }
  bool rubberIsCircle() const;
  void rubber(double& u0, double& v0, double& u1, double& v1) const;
  // The points already clicked for the tool in flight, so the overlay can
  // draw the partial figure a three-point tool has committed to so far.
  const std::vector<std::pair<double,double>>& toolPoints() const { return myPts; }
  // A live preview of the geometry the tool would commit if released here.
  // Returned as a polyline plus optional circles so the overlay needs no
  // per-tool knowledge.
  struct Preview {
    std::vector<std::pair<double,double>> polyline;
    bool                                  closed = false;
    std::vector<std::tuple<double,double,double>> circles;   // cx, cy, r
    std::vector<std::tuple<double,double,double,double,double>> arcs; // cx,cy,r,a0,a1
  };
  Preview preview() const;
  const std::vector<Glyph>& glyphs() const { return myGlyphs; }
  const std::vector<fc::sketch::EntityId>& constrainedEntities() const { return myConstrained; }
  bool dragBlocked() const { return myDragBlocked; }
  bool dragging() const { return myDragging; }

  // --- selection ---------------------------------------------------------
  // Constraints apply to what is selected, which is how Fusion works: pick
  // two lines, press Parallel. Without a selection model the constraint
  // toolbar has nothing to act on and the whole CONSTRAINTS panel is dead.
  const std::vector<fc::sketch::EntityId>& selection() const { return mySelection; }
  void clearSelection();
  bool toggleSelectionAt(double u, double v);
  enum class Pick { Replace, Add, Toggle };
  bool selectAt(double u, double v, Pick how);
  // Everything inside (Window) or touching (Crossing) the rectangle. Fusion
  // distinguishes these by drag direction: left-to-right encloses,
  // right-to-left crosses.
  int  selectInBox(double u0, double v0, double u1, double v1, bool crossing,
                   Pick how);

  // What the cursor is over, for pre-highlight. Hover feedback is not a
  // decoration: without it you cannot tell what a click is going to hit, and
  // in a sketch the curves are one pixel wide.
  void setHoverAt(double u, double v);
  fc::sketch::EntityId hovered() const { return myHover; }
  // Light a curve up as if the cursor were on it, or select it and nothing
  // else: for a list of curves beside the sketch (what can still move).
  void pointAt(fc::sketch::EntityId id) { myHover = id; }
  // Join two loose ends: one undo step.
  bool joinPoints(fc::sketch::EntityId a, int pa, fc::sketch::EntityId b, int pb) {
    mySelection.clear();
    myPointSel = {{a, pa}, {b, pb}};
    const bool ok = applyConstraintTool(SketchTool::ConCoincident);
    mySelection.clear();
    myPointSel.clear();
    emit changed();
    return ok;
  }
  void selectOnly(fc::sketch::EntityId id) { mySelection = {id}; myPointSel.clear(); emit changed(); }
  // The HANDLE under the cursor: an endpoint, a centre, a spline pole. A point
  // wins over the curve it sits on, or you could never grab a corner.
  bool hoveredPoint(fc::sketch::EntityId& id, int& part) const {
    id = myHoverPoint; part = myHoverPart; return myHoverPoint != 0;
  }
  bool pointAtCursor(double u, double v, fc::sketch::EntityId& id, int& part) const;
  // A tangent handle end of a selected fit spline under the cursor: which
  // fit point, and which end (+1 the way the curve runs, -1 back).
  bool handleAtCursor(double u, double v, fc::sketch::EntityId& id, int& point, int& side) const;
  // Free the tangents of the selected fit splines.
  int freeSplineTangents();
  // Where the next point will land when the cursor is snapping to something.
  bool snapMark(double& u, double& v) const {
    u = mySnapU; v = mySnapV; return mySnapOn;
  }
  // The selection rectangle being dragged, if one is.
  bool selectionBox(double& u0, double& v0, double& u1, double& v1, bool& crossing) const;
  // The curve under (u,v), or 0. Shared by picking and by whole-entity
  // dragging so the two can never disagree about what you clicked on.
  // With `ok`, the nearest of the curves it says yes to.
  fc::sketch::EntityId entityAt(double u, double v,
                                const std::function<bool(fc::sketch::EntityId)>& ok = {}) const;
  bool isSelected(fc::sketch::EntityId id) const;
  // POINTS are selected as points: the end of a line, the centre of a circle,
  // a spline's pole -- (entity, which point of it). A sketch point, which is
  // an entity in its own right, is in selection() instead.
  const std::vector<std::pair<fc::sketch::EntityId, int>>& pointSelection() const { return myPointSel; }
  bool isPointSelected(fc::sketch::EntityId id, int part) const;
  // Apply the tool's constraint to the current selection. Reports what it did
  // (or why it could not) through message(). Public so the ribbon and the
  // self-test both go through one path.
  bool applyConstraintTool(SketchTool t);
  // A constraint button was pressed. With something selected, the constraint
  // is applied to it. With nothing selected, the constraint becomes the tool:
  // click the things it is for, it is applied as soon as there are enough of
  // them, and it stays for the next ones until Escape.
  bool constraintButton(SketchTool t);
  // How many things a constraint is between.
  static int picksFor(SketchTool t);
  // (entity, which point of it; -1 the whole of it)
  using PickRef = std::pair<fc::sketch::EntityId, int>;
  // Whether a constraint can take this, with those picked already.
  bool pickFits(SketchTool t, const std::vector<PickRef>& have, const PickRef& pick) const;
  // Whether everything selected is something the constraint can take. True
  // with nothing selected.
  bool constraintSuits(SketchTool t) const;
  // While a constraint is the tool: what a click at (u, v) would pick for it.
  bool constraintPickAt(double u, double v, fc::sketch::EntityId& id, int& part) const;
  // While a constraint is the tool: false for a curve it cannot take, which is
  // drawn faint.
  bool pickable(fc::sketch::EntityId id) const;

  // --- a constraint that was refused -----------------------------------------
  // What it was, what it was for, and the constraints that stand in its way.
  struct Conflict {
    SketchTool tool = SketchTool::Select;
    std::vector<fc::sketch::EntityId> curves;
    std::vector<PickRef> points;
    std::vector<fc::sketch::ConstraintId> blame;
    std::vector<fc::sketch::ConstraintId> dropped;   // given up for it so far
    bool on() const { return !blame.empty(); }
  };
  const Conflict& conflict() const { return myConflict; }
  bool blamed(fc::sketch::ConstraintId id) const {
    return std::find(myConflict.blame.begin(), myConflict.blame.end(), id) != myConflict.blame.end();
  }
  // Take this one away and make the refused one instead: one undo step. If
  // something else is in the way as well, nothing changes and that is asked.
  bool replaceConflict(fc::sketch::ConstraintId id);
  void clearConflict();

  // --- the constraints on one thing --------------------------------------------
  // Every constraint and dimension on a curve, or on one point of it.
  std::vector<fc::sketch::ConstraintId> constraintsOn(fc::sketch::EntityId id, int part = -1) const;
  // "Parallel", "Fix": what the constraint is called. A dimension: its name.
  QString constraintKind(fc::sketch::ConstraintId id) const;
  // The same for a list of what is on `on`: with what it is held to.
  QString constraintRow(fc::sketch::ConstraintId id, fc::sketch::EntityId on) const;

  // --- what a click is about to add ----------------------------------------------
  // The constraints the curve following the cursor will get if it is put down
  // where it is, and the curve each is with (0: none).
  struct Hint { int type; fc::sketch::EntityId with; };
  const std::vector<Hint>& hints() const { return myHints; }
  // --- tools that have a window ---------------------------------------------
  // Round, Offset and bringing model edges in each open a small window with
  // their value in it. While it is open the sketch is a SCRATCH copy: every
  // change of the value starts again from how the sketch was when the window
  // opened, OK keeps the result as one undo step, Cancel puts it all back.
  void beginScratch();
  void resetScratch();
  void endScratch(bool keep);
  bool scratching() const { return !myScratchBase.empty(); }
  // Round (sketch fillet): the radius to use (0: from where the lines were
  // clicked), the corners rounded so far, and doing them all again at a
  // new radius.
  void   setFilletRadius(double r) { myFilletR = r; }
  double lastFilletRadius() const { return myLastFilletR; }
  int    filletCount() const { return int(myFilletCorners.size()); }
  void   refillet(double r);
  // Offset: while its window is open a click picks or unpicks a curve, and
  // the offset is made of what is picked, `d` to one side (negative: the other).
  void setOffsetPanel(bool on) { myOffsetPanel = on; }
  int  offsetPreview(double d);
  // Bring model edges in: 0 the ones lying on this plane, 1 every edge
  // flattened onto it, 2 where the body crosses it.
  int  bringIn(int what, bool construction);
  // The curves on offer made guide lines, or real ones: the same curves, the
  // chosen ones still chosen.
  void setBringConstruction(bool construction);
  // While that window is open the edges on offer are all shown, and a click
  // chooses one (or lets it go). OK keeps the chosen ones -- all of them if
  // none was chosen.
  void setBringPanel(bool on) { myBringPanel = on; }
  int  bringChosen() const;
  void keepChosenOnly();

  // Several constraints can sit at one spot (the joins at a corner, a Fix).
  // These are all the ones whose marker is where `id`'s is, `id` included; a
  // click on such a stack asks which one is meant (constraintChoice), and the
  // one being pointed at in that list is shown on the sketch: what it holds
  // lights up.
  std::vector<fc::sketch::ConstraintId> constraintsNear(fc::sketch::ConstraintId id) const;
  const std::vector<fc::sketch::ConstraintId>& pendingChoice() const { return myChoice; }
  void showConstraint(fc::sketch::ConstraintId id);
  bool constraintTouches(fc::sketch::EntityId e) const;
  // "Coincident: line and line", for a list of them.
  QString describeConstraint(fc::sketch::ConstraintId id) const;

  // Where, from a selected constraint's marker, its red "remove" x is drawn
  // and clicked (pixels).
  static constexpr double kDeleteBadgeDx = 14, kDeleteBadgeDy = -14;

  // --- undo, inside the sketch -------------------------------------------
  //
  // While a sketch is open, Ctrl+Z must undo the last SKETCH edit -- the line
  // just drawn, the constraint just applied, the geometry just deleted. Going
  // to the document's undo stack instead would roll back the whole sketch
  // feature, or worse the feature before it, which is not what the user asked
  // for and loses everything they have drawn.
  //
  // One user action is one step. A drag is one step, not one per mouse sample.
  void markUndo();
  bool undo();
  bool redo();
  bool canUndo() const { return !myUndo.empty(); }
  bool canRedo() const { return !myRedo.empty(); }
  // Toggle construction on every selected entity, Fusion's X shortcut.
  bool toggleConstructionOnSelection();

  // --- sketch patterns and projection --------------------------------------
  //
  // Patterns copy the SELECTION, adding Equal constraints between the copies
  // and the original so the family stays a family when one member is
  // re-dimensioned. A pattern of unrelated duplicates is not a pattern.
  int patternSelection(int count, double dx, double dy);
  int patternSelectionCircular(int count, double cx, double cy, double spanRad);
  // Bring the body's edges that lie IN the sketch plane into the sketch, as
  // construction geometry. Referencing the face you are sketching on is the
  // single most common reason to project, and it is what makes a sketch
  // follow the model rather than float beside it.
  int projectBodyEdges();
  // Unlink the selected projected curves: they stay, as ordinary geometry.
  int breakProjectionLinks();
  // The Move/Copy triad on the selection: X and Y arrows, a free-move centre
  // and a rotation ring, dragged on the canvas. `copy` moves copies instead.
  bool startMoveTriad(bool copy);
  void endMoveTriad();
  bool triadActive() const { return myTriad; }
  // Where it sits (sketch coordinates), and its size on screen.
  double triadU() const { return myTriadU; }
  double triadV() const { return myTriadV; }
  static constexpr double kTriadArrowPx = 70, kTriadRingPx = 48;
  // Which part of the triad is at a screen point: 1 X arrow, 2 Y arrow,
  // 3 centre, 4 ring; 0 none.
  int triadPartAt(const QPointF& screen) const;
  // The curvature comb on the selected curves, on or off (each toggles).
  int toggleCurvatureComb();
  bool combShown(fc::sketch::EntityId id) const {
    return std::find(myCombs.begin(), myCombs.end(), id) != myCombs.end();
  }
  // Delete the selected entities and any constraint that referenced them.
  bool deleteSelection();

  // --- text ------------------------------------------------------------------
  // A line of text anchored at (u, v). Its letters are profiles: extrude the
  // text and every letter goes, counters and all.
  // With a path, the text runs along that curve from where it was clicked.
  fc::sketch::EntityId placeText(double u, double v, const TextSpec& spec, fc::sketch::EntityId path = 0);
  // A text in a box whose opposite corners are (u0, v0) and (u1, v1). The
  // box is four guide lines made into a rectangle: it is dimensioned and
  // constrained like anything else drawn, and the text goes where it goes --
  // in the middle of it, or to whichever side spec.align and spec.valign
  // say. Corners dropped on existing points are tied to them.
  fc::sketch::EntityId placeTextInBox(double u0, double v0, double u1, double v1, const TextSpec& spec,
                                      bool ctrl = false);
  bool     editText(fc::sketch::EntityId id, const TextSpec& spec);
  TextSpec textSpecOf(fc::sketch::EntityId id) const;
  // What the last text was written in (font, size, where in its box): the
  // next one starts the same.
  const TextSpec& lastText() const { return myLastText; }
  void setLastText(const TextSpec& t) { myLastText = t; }
  // Where in its box the last boxed text was set (across: left, centre,
  // right; up: bottom, middle, top). A box starts with its text in the
  // middle, which is what a box is mostly drawn for.
  int  boxAcross() const { return myBoxAcross; }
  int  boxUp() const { return myBoxUp; }
  void setBoxPlace(int across, int up) { myBoxAcross = std::clamp(across, 0, 2); myBoxUp = std::clamp(up, 0, 2); }
  // A text just placed and then not wanted (its dialog was cancelled): gone,
  // with nothing left to redo.
  void takeBackText();
  // These entities, and with every boxed text among them the lines of its
  // box: what has to move when the text is moved, or it is pulled back to
  // where its box still is.
  std::vector<fc::sketch::EntityId> withTextBoxes(const std::vector<fc::sketch::EntityId>& ids) const;

  // --- the origin ------------------------------------------------------------
  // The sketch's origin is a point like any other to pick: to make something
  // coincident with it, to dimension from it, to mirror about it. It is put
  // into the sketch as a point the first time it is picked -- a fixed one,
  // which the solver never moves and which is not deleted, moved or copied --
  // so a sketch that never uses it is as it always was.
  // The origin's point, or 0 when this sketch has none yet.
  fc::sketch::EntityId originPoint() const;
  // The same, made if it is not there.
  fc::sketch::EntityId ensureOrigin();
  bool isOrigin(fc::sketch::EntityId id) const { return id != 0 && id == originPoint(); }
  // The cursor is on the origin and a click would pick it: drawn lit.
  bool originHovered() const { return myHoverOrigin; }
  // Whichever of these was drawn ON the origin is attached to it.
  void attachToOrigin(const std::vector<fc::sketch::EntityId>& made);
  // Whether a point is held at the origin already: joined to the origin's
  // point, straight or through the points it is joined to, or one of those is
  // pinned at 0, 0 the way sketches were anchored before the origin could be
  // picked.
  bool heldAtOrigin(fc::sketch::EntityId id, int part) const;
  // The selection without the origin: what may be deleted, moved, copied or
  // changed. The origin can be picked; nothing is done TO it.
  std::vector<fc::sketch::EntityId> selectionToEdit() const;
  // The two points an offset's dimension is drawn between: on its first
  // pair, from the source across to the copy.
  bool offsetSpan(const fc::sketch::Constraint& c, double& su, double& sv, double& cu, double& cv) const;
  // The selected texts become ordinary lines, which can then be trimmed,
  // dimensioned and constrained like anything drawn by hand.
  int explodeSelectedText();
  // Move, turn or scale the selection about its centre; with `copy`, a moved
  // copy. Returns how many entities moved.
  int transformSelection(double dx, double dy, double angleRad, double scale, bool copy);
  // The selected splines' degree (-1 keeps it, 0 cubic) and closure (-1 keep,
  // 0 open, 1 closed, 2 toggle). Returns how many changed.
  int setSplineForm(int degree, int closed);
  void selectAll();
  // Conic shape: 0.5 is a parabola, less an ellipse arc, more a hyperbola.
  void   setConicRho(double rho) { myConicRho = std::clamp(rho, 0.05, 0.95); }
  double conicRho() const { return myConicRho; }
  // Sketch chamfer: equal distances, or each line cut back by its own pick.
  void setChamferTwoDistances(bool on) { myChamferTwo = on; }
  // Distance and angle: the first line cut back by its pick, the chamfer
  // at this angle (radians) to it; 0 is off.
  void setChamferAngle(double a) { myChamferAngle = a; }
  double chamferAngle() const { return myChamferAngle; }
  bool chamferTwoDistances() const { return myChamferTwo; }
  void selectEntity(fc::sketch::EntityId id) { mySelection = {id}; emit changed(); }
  void toggleSelect(fc::sketch::EntityId id) {
    auto it = std::find(mySelection.begin(), mySelection.end(), id);
    if (it == mySelection.end()) mySelection.push_back(id); else mySelection.erase(it);
    emit changed();
  }
  void invertSelection();
  // Centerline: dash-dot, never part of a profile; the natural revolve axis.
  bool toggleCenterlineOnSelection();
  // H/V on nearly-level lines and coincidence on meeting ends: what a
  // dropped-in drawing needs to behave.
  int autoConstrain();
  // Every edge of the body, flattened onto the sketch plane (Include 3D
  // Geometry), or where the body crosses the plane (Intersect).
  int includeBodyEdges();
  int intersectBody();
  // A shape as it is seen from this sketch's plane, put into the sketch as
  // guide curves that follow the model where they can; `onlyInPlane` keeps
  // just what lies in the plane itself. Returns how many came in.
  int bringSeen(const TopoDS_Shape& shape, bool onlyInPlane);
  // Move the open sketch onto another plane or face; its geometry keeps its
  // sketch coordinates.
  bool redefinePlane(const SketchPlane& p, const fc::ElementKey& face, bool onFace);
  // Run an importer into this sketch as one undoable step, then re-solve.
  fc::DrawingImport insertDrawing(const std::function<fc::DrawingImport(fc::sketch::Sketch&)>& read);

signals:
  void changed();
  void message(QString text);
  // A click picked or unpicked something for the tool window that is open.
  void panelPicksChanged();
  // A stack of constraints was clicked: pendingChoice() is what to offer.
  void constraintChoice();
  // Emitted whenever sketch mode opens or closes, from ANY entry point.
  //
  // The contextual SKETCH tab and the Sketch Palette used to be shown by
  // MainWindow::startSketch(), which meant every other way into a sketch --
  // the marking menu, editing an existing sketch from the browser, the Python
  // API, a test -- left the window in modelling chrome while the canvas was in
  // sketch mode. The window reacts to this instead of driving it.
  void activeChanged(bool active);
  // The Text tool was clicked at (u, v), or a text was double-clicked
  // (editing != 0): the window asks what to write.
  // Clicked on a curve, `path` is that curve: the text will follow it.
  void textRequested(double u, double v, fc::sketch::EntityId editing, fc::sketch::EntityId path);
  // The Text tool was given the two corners of a box: the window asks what
  // to write in it.
  void textBoxRequested(double u0, double v0, double u1, double v1, bool ctrl);

private:
  bool myHoverOrigin = false;
  // At the origin, with no point of the drawing there to take the click.
  bool onBareOrigin(double u, double v) const;
  TextSpec myLastText;
  int myBoxAcross = 1, myBoxUp = 1;
  // The curve a Text press landed on: let go without moving, the text runs
  // along it; dragged, the press was the first corner of a box.
  fc::sketch::EntityId myTextPath = 0;
public:
  // Exposed so the self-test can drive the real drawing path rather than a
  // parallel one. A test that goes around the code it is testing proves
  // nothing -- which is how sketching on a picked face stayed broken while
  // every assertion passed.
  void   commitLine(double u0, double v0, double u1, double v1, bool ctrl = false);
  // The single commit path for every point-driven tool. The self-test drives
  // tools by pushing points through here so it exercises the same code the
  // pointer does.
  bool   commitTool(bool ctrl);
  void   pushToolPoint(double u, double v);
private:
  void   commitCircle(double cu, double cv, double ru, double rv, bool ctrl);
  void   runGate(fc::sketch::EntityId justAdded, bool ctrl);
  // Makes the constraint, or leaves the sketch in any state and says why not;
  // applyConstraintTool() puts it back.
  bool   tryConstraint(SketchTool t, std::vector<fc::sketch::ConstraintId>& blame);
  // A Fix is two constraints that are one thing to a person: the other one.
  fc::sketch::ConstraintId pinTwin(fc::sketch::ConstraintId id) const;
  void   dropConstraint(fc::sketch::ConstraintId id);
  void   pushUndo(fc::sketch::Sketch::State state);
  std::vector<PickRef> picks() const;
  void   updateHints(bool ctrl);
  void   clearHints() { myHints.clear(); myHintKey.clear(); }
  // Whether a constraint is ever put on a point (the origin is one).
  static bool takesPoint(SketchTool t);
  Conflict          myConflict;
  std::vector<Hint> myHints;
  std::string       myHintKey;                     // what myHints was worked out for
  // The tool to go back to once the constraint asked for in the middle of it
  // is made. Select: none, the constraint stays the tool.
  SketchTool        myReturn = SketchTool::Select;
  SketchTool        beforeConstraint() const;
  void   offerFields(fc::sketch::EntityId e);
  void   offerRectFields(fc::sketch::EntityId width, fc::sketch::EntityId height);
  void   openFields(const std::vector<FieldSpec>& specs, bool focus = false);
  void   closeFields(bool commit);
  void   onPreview(int index, double value);
  void   onCancelled();
  void   onCommitted();
  void   resolveState();
  double snapTol() const;
  bool   snapPoint(double& u, double& v) const;

  fc::Document&       myDoc;
  Viewport&           myVp;
  ValueEditor*        myValues = nullptr;

  bool                myActive = false;
  fc::FeatureId       myFeature = 0;
  double              myConicRho = 0.5;
  bool                myChamferTwo = false;
  double              myChamferAngle = 0;
  fc::sketch::Sketch* mySketch = nullptr;
  SketchPlane         myPlane;
  // Set only while enterOnFace() is running, so enter() knows to anchor the
  // sketch to a durable face key rather than to fixed numbers.
  fc::ElementKey      myPlaneFace;
  bool                myPlaneFaceValid = false;
  SketchTool          myTool = SketchTool::Select;
  bool                myConstruction = false;

  // line/circle gesture
  bool   myHasStart = false;
  double myStartU = 0, myStartV = 0;
  // Points clicked so far for the tool in flight.
  std::vector<std::pair<double,double>> myPts;
  std::vector<fc::sketch::EntityId>     mySelection;
  std::vector<std::pair<fc::sketch::EntityId, int>> myPointSel;
  std::vector<fc::sketch::Sketch::State> myUndo, myRedo;
  std::vector<fc::sketch::Sketch::State> myScratchBase;     // none, or the one state
  std::size_t myScratchUndo = 0;
  double myFilletR = 0, myLastFilletR = 0;
  fc::sketch::EntityId myFilletLead = 0;   // the first corner of this go: the one with the radius on it
  // That corner, if it is still an arc with its radius dimension on it (an
  // undo may have taken it, or put another entity under its number).
  fc::sketch::EntityId filletLead() const;
  std::vector<std::array<double, 4>> myFilletUndone;        // corners undone in the window, for redo
  fc::sketch::EntityId myFilletLeadWas = 0;                 // and the lead an undo took, likewise
  int myScratchArcs = 0;                                    // arcs in the sketch when the window opened
  void syncFilletCorners();
  bool   myRefilleting = false;
  std::vector<std::array<double, 4>> myFilletCorners;       // the two clicks of each
  bool   myBringPanel = false;
  std::vector<fc::sketch::EntityId> myBringFresh;           // the edges on offer
  bool   myOffsetPanel = false, myOffsetByValue = false;
  double myOffsetD = 0;
  fc::sketch::EntityId myHover = 0;
  bool myShowConstraints = true;
  fc::sketch::ConstraintId mySelConstraint = 0;
  fc::sketch::ConstraintId myShowConstraint = 0;            // pointed at in the list
  std::vector<fc::sketch::ConstraintId> myChoice;
  // Polygon side count, settable from the Sketch Palette while a polygon tool
  // is armed. Fusion defaults to 6.
  int    myPolygonSides = 6;
  double myCurU = 0, myCurV = 0;
  // Where the chain in hand began, so coming back to it closes the profile.
  bool   myChainStartValid = false;
  double myChainStartU = 0, myChainStartV = 0;
  bool   myButtonDown = false;
  double myPressU = 0, myPressV = 0;

  // point drag
  bool                 myDragging = false;
  bool                 myDragBlocked = false;
  fc::sketch::EntityId myDragEntity = 0;
  int                  myDragPart = 0;
  // What a press landed on, held until the pointer either moves far enough to
  // be a drag or comes back up as a click. Starting the drag on the press
  // itself made every click a tiny drag.
  std::vector<fc::sketch::EntityId> myCombs;
  bool                 myTriad = false, myTriadCopy = false, myTriadCopied = false;
  double               myTriadU = 0, myTriadV = 0;
  int                  myTriadPart = 0;
  double               myTriadPressU = 0, myTriadPressV = 0;
  std::vector<double>  myTriadParams;
  enum class Armed { None, Point, Curve, Box, Handle };
  int                  myHandleSide = 1;
  bool                 myHandleDrag = false;
  Armed                myArmed = Armed::None;
  fc::sketch::EntityId myArmedEntity = 0;
  int                  myArmedPart = 0;
  Pick                 myArmedPick = Pick::Replace;
  bool                 myBoxLive = false;
  fc::sketch::EntityId myHoverPoint = 0;
  int                  myHoverPart = 0;
  bool                 mySnapOn = false;
  double               mySnapU = 0, mySnapV = 0;
  std::vector<std::pair<fc::sketch::EntityId, int>> myDimPicks;
  bool                 myLabelUndoMarked = false;
  // For Discard: what the sketch held when it was opened.
  fc::sketch::Sketch::State myEntryState;
  bool                 myCreatedHere = false;
  // The expression each open field's dimension had, to put back on Escape.
  std::vector<std::string> myFieldExpr;
  void applyField(int index, const QString& text, bool final);
  double clickSlop() const;

  // value-input operation in flight
  std::vector<fc::sketch::ConstraintId> myEditorDims;
  bool myEditorOwnsSnapshot = false;

  fc::sketch::Diagnosis myDiag;
  std::vector<Glyph>    myGlyphs;
  std::vector<fc::sketch::EntityId> myConstrained;
  fc::sketch::ConstraintId myHoverDim = 0;

  int myAccepted = 0, myRejected = 0, myRejConflict = 0, myRejRedundant = 0;
};
