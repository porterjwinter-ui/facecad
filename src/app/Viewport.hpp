// The canvas: OCCT's 3D scene and a 2D painter on ONE composited surface.
//
// The first viewport handed OCCT a native X window. Nothing Qt draws can
// blend with one, so every overlay was a hard-edged rectangle punched over
// the scene, and the sketch had to be drawn by the 3D engine as wireframe
// because there was no painter to draw it with -- no antialiasing, no real
// text, no dimension lines. This is a QOpenGLWidget instead: OCCT renders
// into Qt's framebuffer, then a QPainter pass draws the sketch, the
// dimensions and the feedback on the same surface, and ordinary child widgets
// (the in-canvas value fields) composite over the result.
//
// Three rules it keeps:
//  * What is highlighted under the cursor IS what a click selects. The pick is
//    whatever OCCT detected; nothing re-chooses behind the highlight's back.
//  * A click never changes the model. Moving a face is a command you start,
//    not something a slightly unsteady click does by accident.
//  * Faces, edges and vertices are all selectable, and what a command can use
//    decides which of them the cursor will find.
#pragma once

#include <QOpenGLWidget>
#include <QColor>
#include <QPoint>
#include <QPointF>
#include <QElapsedTimer>

#include <AIS_InteractiveContext.hxx>
#include <AIS_Shape.hxx>
#include <AIS_ViewCube.hxx>
#include <NCollection_DataMap.hxx>
#include <TopTools_ShapeMapHasher.hxx>
#include <Graphic3d_ClipPlane.hxx>
#include <OpenGl_GraphicDriver.hxx>
#include <V3d_View.hxx>
#include <V3d_Viewer.hxx>

#include "CommandRegistry.hpp"
#include "Document.hpp"
#include "SketchPainter.hpp"
#include "SketchPlane.hpp"

#include <functional>
#include <vector>

class SketchSession;
class QTimer;

class Viewport : public QOpenGLWidget {
  Q_OBJECT
public:
  explicit Viewport(fc::Document& doc, QWidget* parent = nullptr);
  ~Viewport() override;

  // --- lifecycle ---------------------------------------------------------
  // The scene exists from construction; the GL side exists once the widget
  // has been shown and painted. Tests call this to wait for it.
  bool ready() const { return myGlReady; }
  void ensureInitialized();
  void rebuildUnguarded();
  void rebuildFromDocument();
  // The design is being rebuilt on another thread (Build.hpp) and is not to
  // be looked at: until this is taken off again the canvas only moves the
  // camera -- the middle and right button and the wheel -- and draws the
  // model as it was shown, with nothing over it that is read off the design
  // (no sketches, no highlight under the cursor, no selecting, no menu).
  void setBuilding(bool on);
  bool building() const { return myBuilding; }
  void fitAll();
  void redraw() { update(); }
  // The sketch calls this whenever it changes. It is a repaint now: the
  // sketch is drawn fresh by the painter every frame, not rebuilt as geometry.
  void refreshOverlay() { update(); }

  // --- coordinates, in logical pixels ------------------------------------
  QPointF toScreen(const gp_Pnt& p) const;
  bool    projectToScreen(const gp_Pnt& p, int& x, int& y) const;
  bool    rayAt(double x, double y, gp_Pnt& eye, gp_Dir& dir) const;
  bool    screenToPlane(double x, double y, const SketchPlane& p, double& u, double& v) const;
  // Model units per logical pixel.
  double  pixelSize() const;
  void    orientTo(const SketchPlane& p);
  // The ground grid of the model view. Off while sketching: the sketch has a
  // grid of its own, on its own plane.
  void    setGroundGrid(bool on);
  bool    lookAtSelection();
  void    setStandardView(int which);   // 0 home, 1 top, 2 front, 3 right
  // Arrow drags snap to `move` (0: a step that follows the zoom), ring drags to `angle` (radians).
  void    setDragIncrements(double move, double angle) { myMoveStep = move; myAngleStep = angle; }
  // The standard views turned so that the current view is Front (kept in the
  // design), or back to the usual Front.
  void    setCurrentViewAsFront();
  void    resetFront();
  const Handle(V3d_View)& view() const { return myView; }

  // --- selection ---------------------------------------------------------
  // What the cursor may find. A running command sets this to what its
  // focused input can use; with no command it is everything.
  void setAccepts(cmd::Accepts a);
  cmd::Accepts accepts() const { return myAccepts; }

  bool           hasHover() const { return myHasHover; }
  fc::ElementKey hoverKey() const { return myHoverKey; }
  bool           hasSelection() const { return !mySelKeys.empty(); }
  // The most recent pick, for commands that want exactly one.
  fc::ElementKey selectionKey() const {
    return mySelKeys.empty() ? fc::ElementKey() : mySelKeys.back();
  }
  // Every selected thing, in pick order.
  const std::vector<fc::ElementKey>& selectionKeys() const { return mySelKeys; }
  int  selectionCount() const { return int(mySelKeys.size()); }
  bool isSelected(const fc::ElementKey& k) const;
  void clearSelection();
  bool selectKey(const fc::ElementKey& k);
  void setSelection(const std::vector<fc::ElementKey>& keys);
  bool selectionShape(TopoDS_Shape& out) const;
  // The face, edge or corner a key names in the body on show.
  bool shapeOf(const fc::ElementKey& k, TopoDS_Shape& out) const;
  std::vector<TopoDS_Shape> selectedShapes() const;
  QString describe(const fc::ElementKey& k) const;

  // What is under a pixel, without changing anything. Returns false when
  // nothing selectable is there.
  bool pickAt(double x, double y, fc::ElementKey& out);
  // Window (everything wholly inside) or crossing (everything touching) box
  // selection, in widget pixels: the faces, edges, vertices or bodies the
  // current filter or command takes.
  std::vector<fc::ElementKey> keysInBox(const QRectF& box, bool crossing) const;
  // Everything selectable under a pixel, nearest first: faces, edges,
  // vertices, and the bodies they belong to.
  std::vector<fc::ElementKey> candidatesAt(double x, double y);
  // --- what is behind ----------------------------------------------------
  // Everything under a pixel that the filter or the running command can
  // take: first what a click takes, then what is hidden behind it, nearest
  // first.
  struct Behind {
    fc::ElementKey key;
    QString text;          // what it is, as the list says it
    bool    hidden = false;
  };
  std::vector<Behind> behindAt(double x, double y);
  // The list of those to pick from, put up at the cursor. Press and hold on
  // the model opens it by itself; the right-click menu and the tests ask for
  // it. It is not modal: hovering a row lights that thing up through the
  // part, a click on a row takes it. False (and no list) when there is
  // nothing behind what a click would take.
  bool openBehindList(const QPointF& pos);
  void closeBehindList();
  bool behindListOpen() const;
  const std::vector<Behind>& behindList() const { return myBehind; }
  // Light one row's thing up through whatever hides it (-1: none).
  void peekBehind(int row);
  // Take a row, as a click on that thing would have.
  void chooseBehind(int row, Qt::KeyboardModifiers mods = Qt::NoModifier);
  // Whether what the cursor is on is hidden behind a face (it is offered
  // while a command collects picks, and shown through the part).
  bool hoverIsBehind() const { return myHasHover && myHoverBehind; }
  // How long the button is held before the list comes up, in milliseconds:
  // longer than an unhurried click, short enough not to be waited for.
  static constexpr int kHoldMs = 550;

  // Click as a person would, for tests: press and release at one pixel.
  void clickAt(double x, double y, Qt::KeyboardModifiers mods = Qt::NoModifier);
  // The pixel at the middle of a face, edge or vertex, for tests.
  bool screenPointOf(const fc::ElementKey& k, QPointF& out) const;

  // --- while a command runs ------------------------------------------------
  // The body shown and picked from. A running command sets this to the model
  // as it was BEFORE the command, so a pick always names something the
  // command can use -- never a face its own preview just made.
  void setBase(const fc::Body* base);
  const fc::Body& shownBody() const { return myBase ? *myBase : myDoc.body(); }
  // The command's result, drawn as a translucent ghost over the base.
  void setGhost(const TopoDS_Shape& result);
  // While a value is being dragged the preview is put up many times a
  // second: quick, it is the result and nothing more -- what changed is not
  // worked out (two cuts of the whole part) until the drag rests.
  void setGhostQuick(bool on) { myGhostQuick = on; }
  // A DRAFT of what a command is about to make, for while its arrow is being
  // dragged: just that piece, see-through, over the model as it stands.
  // Nothing is rebuilt for it. It is drawn over everything, so it never
  // fights the faces it shares with the model. A null shape takes it away.
  void setDraft(const TopoDS_Shape& piece, const QColor& tint = QColor());
  bool hasDraft() const { return !myDraft.IsNull(); }
  // Faces lit up, see-through, over the model: what a timeline step made,
  // what will not print. A null shape puts it out.
  void setGlow(const TopoDS_Shape& faces, const QColor& tint = QColor());
  bool hasGlow() const { return !myGlow.IsNull(); }
  // What the later steps of a rolled-back design come to, as very faint
  // dashed outlines over the model as it stands: edges, drawn over all, that
  // the cursor never finds. A null shape takes them away.
  void setLater(const TopoDS_Shape& edges);
  bool hasLater() const { return !myLater.IsNull(); }
  // A still picture of a shape by itself, shaded as the body is, seen from
  // the home corner and fitted: drawn off screen, in a scene of its own.
  // Null when it could not be drawn.
  // From another side: `eye` the way to the viewer, `up` what is up.
  // The canvas as it is on the screen.
  QImage shown();
  QImage picture(const TopoDS_Shape& shape, const QSize& size, const gp_Dir* eye = nullptr, const gp_Dir* up = nullptr);
  // The way the camera looks, and where on the model the cursor last was.
  gp_Dir viewDirection() const;
  gp_Pnt hoverPoint() const { return myDetectPoint; }
  // The colour the ghost leans to and is outlined in, set before setGhost():
  // it says what the command does to the model (join, cut, ...). Invalid:
  // the accent.
  void setGhostTint(const QColor& c) { myGhostTint = c; }
  // Whether the command takes material away (a Cut): what it takes is then
  // what is shown coloured, see-through, where it used to be.
  void setGhostCuts(bool on) { myGhostCuts = on; }
  // A command whose preview is the result and nothing more (Hollow): what it
  // takes away is the whole inside of the part, and drawn see-through in the
  // cavity it read as a second body sitting in the one being hollowed.
  void setGhostResultOnly(bool on) { myGhostResultOnly = on; }
  // Whether the preview on show has a see-through "what changes" part to it.
  bool ghostShowsChange() const { return !myGhostDiff.IsNull(); }
  bool hasGhost() const { return !myGhost.IsNull(); }
  // The ghost that is up, again, in the colours as they are now: after its
  // tint was changed under it, or the mode was.
  void recolourGhost();
  // Where clicks go while a command wants them: the handler gets what was
  // clicked (`hit` false for empty space) and the viewport leaves its own
  // selection alone.
  using PickHandler = std::function<void(bool hit, const fc::ElementKey&, Qt::KeyboardModifiers)>;
  void setPickHandler(PickHandler h) { myPickHandler = std::move(h); }
  // Show these as selected without telling anyone.
  void showSelection(const std::vector<fc::ElementKey>& keys);

  // --- a command's handles ----------------------------------------------
  // The arrow on an Extrude, the arc on a Revolve. The running command says
  // where they are; dragging one reports a new value through handleDragged.
  struct HandleSpec {
    cmd::Manipulator::Type type = cmd::Manipulator::Type::Linear;
    cmd::Frame frame;
    double  value = 0;       // linear: distance in the input's units; angular: radians
    QString text;            // the value as the panel shows it
    // The model cannot be built at this value (a radius too big for the
    // edge). The handle stays -- it is how the value is brought back -- and is
    // drawn as a warning.
    bool    failed = false;
  };
  void setHandles(std::vector<HandleSpec> handles);
  int  handleCount() const { return int(myHandles.size()); }
  const HandleSpec& handle(int i) const { return myHandles[std::size_t(i)]; }
  // Where to grab handle i, and which way on screen dragging it increases the
  // value -- for tests that drag it as a person would.
  bool handleGrip(int i, QPointF& at, QPointF& increase) const;
  int  handleAt(const QPointF& pos) const;

  // --- sketching ---------------------------------------------------------
  void setSketchSession(SketchSession* s);
  SketchSession* sketchSession() const { return mySketch; }
  SketchPainter& painter() { return myPainter; }
  void setSketchGridVisible(bool on) { myPainter.setGridVisible(on); update(); }
  bool sketchGridVisible() const { return myPainter.gridVisible(); }
  // Finished sketches drawn in the model, each by feature id.
  void setSketchVisible(fc::FeatureId id, bool on);
  bool sketchVisible(fc::FeatureId id) const;

  // --- bodies and origin ----------------------------------------------------
  void setBodyVisible(fc::FeatureId body, bool on);
  bool bodyVisible(fc::FeatureId body) const;
  // The three origin planes and axes, shown as reference geometry.
  void setOriginVisible(bool on);
  bool originVisible() const { return myShowOrigin; }
  // The body a cell belongs to, as a body key; false when it is not a cell.
  bool bodyOf(const fc::ElementKey& cell, fc::ElementKey& body) const;

  // --- parts where the fits put them ---------------------------------------
  // The design's fits place its parts as a layer over the model (Document's
  // "parts and fits"): the model, and every key, stays as modelled, and the
  // canvas SHOWS each body moved by its part's placement. One object is still
  // what is drawn and picked from: a moved body goes into it with a location,
  // and what the cursor finds on it is taken back to the modelled cell before
  // it is named -- so hover, a click and every key are of the model as built.
  // Shown as modelled, whatever the fits say: with the switch off, in a
  // sketch, while a plane is chosen, and while a modelling command runs (its
  // preview is of the model, where it was modelled).
  bool placing() const;
  // A command that changes the placement itself (Part, Fit) keeps the parts
  // where they stand while it runs; said before setBase().
  void setBasePlaced(bool on) { myBasePlaced = on; }
  // The placements have changed and nothing else (a fit's value, the switch,
  // a fit previewed): the model is put where they now say. Nothing is done
  // when they are as shown.
  void showPlacements();
  bool movedShown() const { return !myMoves.empty(); }
  // What a body, or the body a face, edge or corner is on, is shown moved by.
  gp_Trsf shownPlacement(fc::FeatureId body) const;
  gp_Trsf shownPlacement(const fc::ElementKey& k) const;
  // A cell, a body or a compound of them, of the model: as it is shown.
  TopoDS_Shape asShown(const TopoDS_Shape& modelled) const;
  // A cell of what is shown: the cell of the model it is.
  TopoDS_Shape asModelled(const TopoDS_Shape& shownCell) const;
  // Where on the MODEL the cursor last was (hoverPoint() is where on screen).
  gp_Pnt hoverPointModelled() const { return myDetectModel; }

  // What a fit lets its part do, drawn on the model at the fit's reference in
  // screen pixels: a curved double-headed arrow round the axis for a turn, a
  // straight one along it for a slide, both for both, a small lock for a fit
  // that is fixed. Where a limit is set the arrow ends exactly there, with a
  // tick; a dot marks where the part is now. In the accent colour -- the
  // error colour for a freedom a limit is holding. Everything is in the
  // canvas's own (shown) coordinates.
  struct MotionMark {
    fc::FeatureId fit = 0;
    int    kind = 0;                       // 0 fixed, 1 slide, 2 turn, 3 both
    gp_Pnt at;
    gp_Dir axis {0, 0, 1}, ref {1, 0, 0};  // the axis, and where a turn of nothing points
    // [0] the turn, radians; [1] the slide, mm.
    double now[2] = {0, 0}, min[2] = {0, 0}, max[2] = {0, 0};
    bool   hasMin[2] = {false, false}, hasMax[2] = {false, false}, held[2] = {false, false};
  };
  void setMotionMarks(std::vector<MotionMark> marks) { myMotionMarks = std::move(marks); update(); }
  const std::vector<MotionMark>& motionMarks() const { return myMotionMarks; }
  // Where on screen a freedom's arrow ends (slot 0 the turn, 1 the slide):
  // its least end, or its most. False when mark i draws no such arrow.
  bool motionEnd(std::size_t i, int slot, bool most, QPointF& out) const;

  // Dragging a part along what its fit allows. With no command running, a
  // left press on a body that then moves is offered to `begin` (the body,
  // where on it -- as shown -- the press was, and the press and the cursor on
  // screen): true takes the drag, and every further move goes to `move` and
  // the release to `end`; false leaves it the selection box it always was.
  // A press that does not move is a click, as ever; the camera's buttons are
  // not looked at here at all.
  using PartBegin = std::function<bool(fc::FeatureId body, const gp_Pnt& grab, const QPointF& press, const QPointF& now)>;
  void setPartDragger(PartBegin begin, std::function<void(const QPointF&)> move, std::function<void(const QPointF&)> end) {
    myPartBegin = std::move(begin); myPartMove = std::move(move); myPartEnd = std::move(end);
  }
  bool partDragging() const { return myDrag == Drag::Part; }

  // --- choosing a plane to sketch on -------------------------------------
  void beginPlanePick();
  void endPlanePick();
  bool pickingPlane() const { return myPlanePick; }
  // For tests: how many things the scene is showing.
  int displayedCount() const;
  // How many faces are lit as selected or hovered (for the self-test: a
  // thread's flank, made in stretches, lights as one).
  int litFaceCount() const;
  int  originPlaneCount() const { return int(myOriginPlanes.size()); }

  // --- display -----------------------------------------------------------
  void setViewCubeVisible(bool on);
  bool toggleSectionAnalysis();
  bool sectionActive() const { return !myClip.IsNull() && myClip->IsOn(); }
  void refreshDatums();
  void setDatumsVisible(bool on);
  int  canvasCount() const;
  int  commandPlaneCount() const { return int(myCmdPlanes.size()); }
  // The plane a plane key names: an origin plane, a construction plane or a
  // flat face. False when it names none.
  bool planeOfKey(const fc::ElementKey& k, gp_Pln& out) const;
  bool datumsVisible() const { return myShowDatums; }
  // One line of guidance at the bottom of the canvas: what the running
  // command is waiting for.
  void setHint(const QString& text);
  QString hint() const { return myHint; }
  // Height taken at the bottom of the canvas by what floats there (the tool
  // bar): the hint line is drawn above it.
  void setBottomInset(int px) { if (px != myBottomInset) { myBottomInset = px; update(); } }
  void refreshCursor();

  // --- inspect -------------------------------------------------------------
  // A measured distance drawn between two points, with its value.
  // The sizes of what is selected, as dimension lines: each runs beside the
  // span a-b it measures, on the side away from `from`, with a line out to
  // it from each end. The number itself is a card the window puts on it.
  struct SizeLine { gp_Pnt a, b, from; };
  void setSizeLines(std::vector<SizeLine> lines) { mySizeLines = std::move(lines); update(); }
  void setHotSizeLine(int i) { if (myHotSizeLine != i) { myHotSizeLine = i; update(); } }
  // Where line i is drawn, on screen. False when there is no such line.
  bool sizeLineAt(std::size_t i, QPointF& a2, QPointF& b2) const;
  void setMeasureLine(bool on, const gp_Pnt& a = gp_Pnt(), const gp_Pnt& b = gp_Pnt(), const QString& text = QString());
  // Where the figure of that distance is drawn (empty when there is none):
  // a click on it pins the distance as a guard.
  QRectF measureFigure() const;
  // The guards pinned to the model: each a thin line between the two things
  // it is between, in the colour of whether it holds. (Its figure is a pill
  // the window puts at the middle of the line.)
  struct GuardLine { gp_Pnt a, b; bool held = true; };
  void setGuardLines(std::vector<GuardLine> lines) { myGuardLines = std::move(lines); update(); }
  int  guardLineCount() const { return int(myGuardLines.size()); }
  // Section analysis: everything on the normal's side of `plane` is cut away.
  void setSection(bool on, const gp_Pln& plane = gp_Pln());
  // Surface analysis drawn over the model: 0 off, 1 zebra, 2 curvature map,
  // 3 draft (against `pull`, within `draftDeg`).
  void setAnalysis(int mode, const gp_Dir& pull = gp_Dir(0, 0, 1), double draftDeg = 1.0, int stripes = 12);
  int  analysis() const { return myAnalysis; }
  void setIsocurves(bool on);
  bool isocurves() const { return myIsos; }
  // Each body its own colour, to tell them apart.
  void setColorCycling(bool on);
  bool colorCycling() const { return myCycle; }
  // Curvature combs along these edges.
  void setCurvatureCombs(const std::vector<TopoDS_Shape>& edges, double scale = 0);
  int  combCount() const { return int(myCombAis.size()); }
  bool analysisShown() const { return !myAnalysisAis.IsNull(); }
  bool sectionOn() const { return sectionActive(); }

  // --- preferences ----------------------------------------------------------
  // Shaded, shaded with edges, shaded with hidden edges, wireframe, wireframe
  // with hidden edges, visible edges only (Preferences::Style).
  void setVisualStyle(int style);
  int  visualStyle() const { return myStyle; }
  // Perspective applies to modelling; a sketch is always drawn square-on.
  void setPerspective(bool on);
  bool perspective() const { return myPerspective; }
  bool perspectiveActive() const;
  // The ground: the theme's own, a light gradient, white or dark
  // (Preferences::background). The ground grid and the sketch's grid are
  // drawn for the ground chosen here, light or dark, whatever the mode is.
  void setBackgroundStyle(int b);
  int  backgroundStyle() const { return myBackground; }
  // The mode changed (light, dark): everything here that was made from the
  // theme's values is made from them again -- the ground, the grid, the cube,
  // the body's own colour and its edges, what is lit up, a preview. What is
  // selected, a running command, an open sketch and the looks painted on
  // bodies and faces stay as they are. The viewport calls this itself
  // (theme::follow); nobody else needs to.
  void restyle();
  void setNavigation(int preset, bool invertZoom, bool zoomToCursor);
  int  navigation() const { return myNav; }
  // Y up instead of Z up: the standard views, the cube and the ground grid.
  void setYUp(bool on);
  bool yUp() const { return myYUp; }
  // The camera as text, for named views and the home view.
  QString cameraState() const;
  bool    setCameraState(const QString& s);
  void    setHomeState(const QString& s) { myHome = s; }
  QString homeState() const { return myHome; }

  // The last frame, for tests that assert on what was drawn.
  QImage frame() { return grabFramebuffer(); }
  // How many bodies and faces are drawn in an appearance of their own, and
  // how many of those as glass: for tests.
  int paintedCount() const { return myPainted; }
  int glassCount() const { return int(myGlass.size()); }
  // What the 3-D scene is holding, asked of the scene itself and not of the
  // theme: for tests that a change of mode or of background reached it, and
  // brought nothing back that was put away.
  struct SceneLook {
    QColor grid, gridTenth;        // the ground grid's lines, and every tenth one
    QColor cube;                   // the view cube's box
    QColor body;                   // the body's own colour (not a look painted on it); invalid with none on show
    QColor ghost;                  // a preview's; invalid with none up
    std::vector<QColor> marks;     // what is selected or under the cursor, each mark
    std::vector<QColor> offered;   // the planes, axes and points a command offers to pick
    bool cubeDrawn = false;        // the cube is on show
    bool gridDrawn = false;        // and the ground grid
  };
  SceneLook sceneLook() const;

signals:
  // A handle was dragged to a new value. `finished` on release.
  void handleDragged(int index, double value, bool finished);
  void hoverChanged(QString description);
  void selectionChanged();
  void planeChosen(SketchPlane plane, fc::ElementKey face, bool onFace);
  void planePickCancelled();
  // Double-click on a face: the feature that made it wants editing.
  void featureEditRequested(fc::FeatureId id);
  void contextRequested(QPoint globalPos);
  // A double-click on a finished sketch in the model.
  void sketchEditRequested(fc::FeatureId id);

protected:
  void initializeGL() override;
  void paintGL() override;
  void mousePressEvent(QMouseEvent*) override;
  void mouseReleaseEvent(QMouseEvent*) override;
  void mouseMoveEvent(QMouseEvent*) override;
  void mouseDoubleClickEvent(QMouseEvent*) override;
  void wheelEvent(QWheelEvent*) override;
  void keyPressEvent(QKeyEvent*) override;
  void leaveEvent(QEvent*) override;

private:
  double dpr() const { return devicePixelRatioF(); }
  void   scaleToScreen();
  double myScaledTo = 1;
  void   applyAccepts();
  void   syncSelectionFromContext();
  bool   detect(double x, double y, fc::ElementKey& out, TopoDS_Shape& shape);
  gp_Pnt myDetectPoint;   // where on the model the last detect hit
  gp_Pnt myDetectModel;   // the same, on the model as built (a moved part's own place)
  // The bodies shown moved, each with what it is moved by; and which of them
  // each cell of what is shown belongs to (an index into myMoves).
  struct Moved { fc::FeatureId body = 0; TopLoc_Location by; gp_Trsf trsf; };
  std::vector<Moved> myMoves;
  NCollection_DataMap<TopoDS_Shape, int, TopTools_ShapeMapHasher> myShownCell;
  bool   myBasePlaced = false;
  std::vector<Moved> movesNow() const;
  // What fits allow, drawn over the model; and a part dragged along it.
  std::vector<MotionMark> myMotionMarks;
  void   paintMotion(QPainter& p);
  // A freedom's arrow on screen: the points of it, where it is now, and
  // whether each end is a limit. False when there is nothing to draw.
  struct MotionPath { std::vector<QPointF> pts; QPointF now; bool stopLo = false, stopHi = false; };
  bool   motionPath(const MotionMark& m, int slot, MotionPath& out) const;
  PartBegin myPartBegin;
  std::function<void(const QPointF&)> myPartMove, myPartEnd;
  bool   partDragBegins(const QPointF& now);
  bool   cubeAt(double x, double y);
  // The arrows round the view cube: 1 left, 2 right, 3 up, 4 down, 5 and 6
  // roll one way and the other; 0 none. A click turns the view an eighth.
  int    cubeArrowAt(const QPointF& p) const;
  void   paintCubeArrows(QPainter& p);
  void   turnView(int arrow);
  bool   myCubeShown = true;
  int    myCubeArrowHover = 0;
  void   paintOverlay(QPainter& p);
  void   ping(const QPointF& at);
  bool   sketchPress(QMouseEvent*);
  bool   sketchMove(QMouseEvent*);
  bool   sketchRelease(QMouseEvent*);

  fc::Document&                  myDoc;
  Handle(OpenGl_GraphicDriver)   myDriver;
  Handle(V3d_Viewer)             myViewer;
  Handle(V3d_View)               myView;
  Handle(AIS_InteractiveContext) myCtx;
  Handle(AIS_Shape)              myAis;
  Handle(AIS_Shape)              myGhost;
  QColor                         myGhostTint;
  Handle(AIS_Shape)              myGlow;
  Handle(AIS_Shape)              myDraft;          // the piece being dragged out, drawn over all
  Handle(AIS_Shape)              myLater;          // what later steps come to, faint
  // The scene pictures are drawn in (picture()): made the first time one is asked for.
  Handle(V3d_Viewer)             myPicViewer;
  Handle(V3d_View)               myPicView;
  Handle(AIS_InteractiveContext) myPicCtx;
  bool                           myGhostQuick = false;
  Handle(AIS_Shape)              myGhostDiff;      // what the command adds or takes, over the ghost
  bool                           myGhostCuts = false;
  bool                           myGhostResultOnly = false;
  // Hover and selection are drawn by the viewport itself, from the same keys
  // the picks return -- so what lights up is always what a click takes.
  std::vector<Handle(AIS_Shape)> myMarks;
  void   refreshMarks();
  const fc::Body*                myBase = nullptr;
  PickHandler                    myPickHandler;
  Handle(AIS_ViewCube)           myCube;
  bool myGlReady = false;
  bool myPendingFit = true;
  bool myBuilding = false;          // setBuilding()
  QTimer* myAnim = nullptr;

  cmd::Accepts myAccepts = cmd::Accepts::Any;
  bool           myHasHover = false;
  fc::ElementKey myHoverKey;
  std::vector<fc::ElementKey> mySelKeys;
  // What is behind: the hold that opens the list, the list, and the row
  // being looked at.
  bool    myDetectBehind = false;   // the last detect() chose something hidden
  bool    myHoverBehind = false;    // the hover is on something hidden: drawn through the part
  QTimer* myHold = nullptr;
  bool    myHeld = false;           // this press opened the list: its release is no click
  class QMenu* myBehindMenu = nullptr;
  std::vector<Behind> myBehind;
  int     myPeekRow = -1;
  std::vector<fc::ElementKey> myThroughKeys;   // selected from behind the part: marked through it
  int     myPainted = 0;                                    // bodies and faces drawn in an appearance of their own
  std::vector<std::pair<TopoDS_Shape, double>> myGlass;     // the glass among them, and how clear each is
  void    applyAppearances();
  // The bodies of what is on show, and which of them each face, edge and
  // corner is on: worked out once for the body shown, not at every hover.
  const std::vector<std::pair<fc::FeatureId, TopoDS_Shape>>& shownParts() const;
  mutable std::vector<std::pair<fc::FeatureId, TopoDS_Shape>> myParts;
  mutable NCollection_DataMap<TopoDS_Shape, fc::FeatureId, TopTools_ShapeMapHasher> myBodyOfCell;
  mutable TopoDS_Shape myPartsFor;
  mutable bool    myPartsValid = false;
public:
  // A look has changed and nothing else: repaint the model as it stands.
  void refreshAppearances();
private:
  void    forgetUnselectedThrough();
public:
  // The figure by handle i, changed without working its place out again
  // (while it is being dragged the place is the viewport's own).
  void setHandleText(int i, const QString& text) {
    if (i >= 0 && i < int(myHandles.size())) { myHandles[std::size_t(i)].text = text; update(); }
  }
private:

  // Command handles.
  std::vector<HandleSpec> myHandles;
  int    myHandleHover = -1;
  int    myHandleDrag = -1;
  double myHandleStart = 0, myHandleGrab = 0, myHandleLastAngle = 0;
  struct LinearGeo { QPointF base, tip, head, dir; bool ok = false; };
  LinearGeo linearGeo(const HandleSpec& h) const;
  std::vector<QPointF> arcGeo(const HandleSpec& h, double upTo) const;
  bool   axisParam(const QPointF& pos, const cmd::Frame& f, double& t) const;
  bool   angleAt(const QPointF& pos, const cmd::Frame& f, double& a) const;
  double arcRadius(const HandleSpec& h) const;
  void   paintHandles(QPainter& p);

  // Navigation and click tracking.
  enum class Drag { None, Pan, Orbit, Zoom, MaybeClick, SketchDim, Handle, Box, Part };
  Drag    myDrag = Drag::None;
  double  myMoveStep = 0, myAngleStep = M_PI / 180;
  QPointF myPress, myLast;
  Qt::MouseButton myPressButton = Qt::NoButton;
  bool    myMoved = false;

  SketchSession* mySketch = nullptr;
  SketchPainter  myPainter;
  std::vector<fc::FeatureId> myHiddenSketches;
  std::uint64_t myDragDim = 0;

  bool myPlanePick = false;
  std::vector<Handle(AIS_Shape)> myOriginPlanes;
  std::vector<SketchPlane>       myOriginDefs;
  std::vector<fc::ElementKey>    myOriginKeys;
  std::vector<Handle(AIS_Shape)> myDatumAis;
  bool myShowDatums = true;
  std::vector<fc::FeatureId> myHiddenBodies;
  bool myShowOrigin = false;
  std::vector<Handle(AIS_Shape)> myOriginAis;
  void refreshOrigin();

  Handle(Graphic3d_ClipPlane) myClip;
  gp_Dir mySectionNormal {1, 0, 0};

  QString myHint;
  int  myStyle = 1;
  bool myPerspective = false;
  int  myBackground = 0;
  int  myBottomInset = 0;
  int  myNav = 0;
  bool myInvertZoom = false, myZoomToCursor = true;
  bool myYUp = false;
  QString myHome;
  bool    myMeasureOn = false;
  gp_Pnt  myMeasureA, myMeasureB;
  QString myMeasureText;
  std::vector<GuardLine> myGuardLines;
  std::vector<SizeLine> mySizeLines;
  int     myHotSizeLine = -1;
  int     myAnalysis = 0;
  gp_Dir  myPull {0, 0, 1};
  double  myDraftDeg = 1.0;
  int     myStripes = 12;
  bool    myIsos = false, myCycle = false;
  Handle(AIS_InteractiveObject) myAnalysisAis;
  std::vector<Handle(AIS_Shape)> myCombAis;
  void    buildAnalysis(const TopoDS_Shape& shown);
  Handle(AIS_Shape) myHiddenEdges;
  // Planes a running command can pick (origin and construction), shown while
  // its focused input accepts planes.
  std::vector<Handle(AIS_Shape)> myCmdPlanes;
  std::vector<fc::ElementKey>    myCmdPlaneKeys;
  std::vector<QColor>            myCmdPlaneTint;
  void refreshCommandPlanes();
  void applyProjection();
  void zoomAt(const QPointF& at, double steps);
  // Click acknowledgement: a ring that expands from where the button went
  // down, so a click registers on screen even when it selects nothing.
  struct Ping { QPointF at; QElapsedTimer age; };
  std::vector<Ping> myPings;
};
