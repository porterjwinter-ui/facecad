// The window: a thin strip, the canvas, the timeline and a status line.
//
//   strip        Solid / Skin / Sculpt, and views, settings, selection
//   canvas       the model and the sketch, edge to edge, with three cards
//                floating over it:
//                  the tool bar      bottom middle; a page per group of
//                                    commands; the sketch tools in a sketch
//                  the contents tree top left; folds to one row
//                  the command panel top right, only while a command runs
//   timeline     every feature, in order, as icons, and the slider
//   status       what just happened, and what the thing under the cursor is
//
// A command still never runs in a dialog over the model: its panel is a card
// at the canvas's edge, sized to its rows.
#pragma once
#include "Assist.hpp"
#include "CommandRegistry.hpp"
#include "Measure.hpp"

#include <QImage>
#include <QLockFile>
#include <QMainWindow>
#include <QStringList>
#include <TopoDS_Shape.hxx>

#include "Document.hpp"
#include "SketchPlane.hpp"

#include <functional>
#include <optional>
#include <vector>

class Browser;
class CommandPanel;
class AppearancePanel;
struct Appearance;
class QAction;
class QLabel;
class QTimer;
class QCheckBox;
class QDoubleSpinBox;
class QComboBox;
class QFrame;
class QColor;
class QMenu;
class QStackedWidget;
class SketchSession;
class Timeline;
class Toolbar;
class Viewport;
namespace plugins { struct Plugin; }
struct Preferences;
enum class SketchTool;

namespace ai { class Panel; class Tools; class McpServer; }

class MainWindow : public QMainWindow {
  Q_OBJECT
public:
  MainWindow();

  fc::Document&  doc() { return myDoc; }
  const fc::Document& document() const { return myDoc; }
  Viewport*      viewport() const { return myViewport; }
  SketchSession* sketchSession() const { return mySketch; }
  Timeline*      timeline() const { return myTimeline; }
  CommandPanel*  panel() const { return myPanel; }
  Browser*       browser() const { return myBrowser; }
  Toolbar*       modelBar() const { return myModelBar; }
  Toolbar*       sketchBar() const { return mySketchBar; }
  Toolbar*       surfaceBar() const { return mySurfaceBar; }
  Toolbar*       rightBar() const { return myRightBar; }
  Toolbar*       formBar() const { return myFormBar; }
  void           showWorkspace(int i);   // 0 SOLID, 1 SURFACE
  // Any other workspace, by the tab its commands are registered under
  // ("MESH", "SHEET" ...; also "SOLID", "SURFACE", "FORM"). A command that
  // declares a tab of its own gets a workspace of that name with no more
  // code than that: its panels are the pages of the bar (buildSpaceBars).
  bool           showWorkspace(const QString& tab);
  QString        workspace() const;      // the tab of the workspace that is up
  Toolbar*       workspaceBar() const;   // and its bar (not the sketch bar)
  // Told each time another workspace comes up: what has a view or a card of
  // its own (a drawing sheet, tool paths) shows and hides it from here.
  void           onWorkspace(std::function<void(const QString& tab)> fn) { myWorkspaceWatchers.push_back(std::move(fn)); }
  bool           sketchBarShown() const;
  QAction*       action(const QString& name) const;
  QString        statusText() const;

  // --- commands ----------------------------------------------------------
  // Run a command from the registry by id: the toolbar, the context menu, a
  // shortcut and a test all go through here.
  void runCommand(const QString& id);
  void editFeature(fc::FeatureId id);
  void editSketch(fc::FeatureId id);
  void startSketch();
  void finishSketch();
  void discardSketch();
  void setSketchTool(SketchTool t);
  void deleteFeature(fc::FeatureId id);
  void showParameters();

  // Run `edit` as one undoable step and refresh every view.
  void applyAndRefresh(const QString& label, const std::function<void()>& edit);
  void refreshAll();
  void status(const QString& text);

  // --- files -------------------------------------------------------------
  void newDesign();
  // asCopy: the file's design becomes a new, unnamed one (Recover Autosave,
  // New Design from File).
  bool openFile(const QString& path, bool asCopy = false);
  // The design as a folder (Project.hpp): saveDesign() makes one of that name,
  // save() writes the one it has. saveFile() writes just the file.
  bool saveFile(const QString& path);
  bool save();
  bool saveDesign(const QString& chosen);
  // Runs a plugin on the design: its form, the program, and the result as one undoable step.
  void runPlugin(const plugins::Plugin& p);

  bool saveAs();
  // Whether the design differs from what was last saved or opened, and the
  // question asked before something would throw that away (false: stay).
  bool modified() const;
  bool confirmDiscard(const QString& title);
  // For tests: the answer that question gets (a QMessageBox button) instead
  // of being asked.
  void setUnsavedAnswer(int button) { myUnsavedAnswer = button; }
  // Timeline groups.
  void makeGroup(fc::FeatureId first, fc::FeatureId last, const QString& name = QString());
  bool setGroupRange(int index, fc::FeatureId first, fc::FeatureId last);
  void showGroupMenu(int index, const QPoint& globalPos);
  void toggleGroup(int index);
  // Model selection: what clicks may pick when no command runs, select all
  // or the rest, isolate, and choosing among what is under the cursor.
  void setSelectionFilter(cmd::Accepts mask);
  cmd::Accepts selectionFilter() const { return mySelectionFilter; }
  void selectAllBodies();
  void invertBodySelection();
  // Grow the face selection: 0 across smooth (tangent) edges, 1 to the faces
  // next to it, 2 the region round the last face picked (the seed), bounded
  // by the faces picked before it. Returns the faces selected.
  int selectFaces(int how);
  // Bodies whose names match a pattern (* and ? wildcards).
  int selectBodiesByName(const QString& pattern);
  // Named selections kept in the design: save what is selected, select it again.
  bool createSelectionSet(const QString& name);
  int  activateSelectionSet(const QString& name);
  QStringList selectionSets() const;
  void isolateSelection(bool on);
  void selectBodiesUpTo(double size);
  void createBaseFeature(bool ask = true);
  bool isolated() const { return myIsolated; }
  void selectOtherAt(const QPoint& viewportPos);
  // Appearance and physical material, kept in the design (props "color.<body>",
  // "facecolor.<key hash>", "material.<body>"). An invalid colour clears.
  void setAppearance(const QColor& c, bool facesOnly);
  // The Appearance card: colours and glass, put on bodies or on faces by
  // clicking them. openAppearance() shows it (made the first time).
  void openAppearance();
  void closeAppearance();
  AppearancePanel* appearancePanel() const { return myAppearance; }
  // Put a look on these bodies or faces (an invalid look takes it off): one
  // step for Undo.
  void paintAppearance(const Appearance& look, const std::vector<fc::ElementKey>& what, bool faces);
  void setMaterial(const QString& name);
  std::vector<fc::FeatureId> selectedBodies() const;
  double lastMass() const { return myLastMass; }   // grams, from the last Mass Properties
  // Insert: a model as an Import feature; a DXF or SVG into the open sketch
  // (or a new one on XY); a reference picture.
  bool insertModel(const QString& path);
  // A mesh file as a mesh body: the Insert Mesh card opened on it (the file
  // is asked for when none is given), to be accepted like any command.
  bool insertMesh(const QString& path = QString());
  // The model written to a file, by the file's ending: the exact formats,
  // and every mesh format (mesh bodies go into those; `text` for the STL and
  // PLY kinds that are read by eye).
  bool exportTo(const QString& path, bool text = false);
  // A mesh body's counts and measures, in a line; empty when it is not one.
  QString meshFacts(fc::FeatureId body) const;
  bool insertDrawing(const QString& path);
  bool insertCanvas(const struct CanvasSpec* given = nullptr);
  bool editCanvas(fc::FeatureId id, bool calibrate = false);
  // Autosave: a copy of the design beside the user's files, on a timer.
  QString autosavePath() const;
  bool    autosaveNow();

  // --- preferences, views -------------------------------------------------
  void applyPrefs();
  void showPreferences();
  void showShortcuts();
  // Light or dark, changed at once -- everything on screen, and whatever is
  // made afterwards -- and kept for the next start. This is the one way the
  // mode is changed while the window is open: Settings > Dark Mode, the tick
  // in Preferences and the tests all come through here.
  void setDarkMode(bool on);
  // The mode on screen now. (Not always the saved preference: FACECAD_DARK=1
  // starts a session dark whatever that says.)
  bool darkMode() const;
  // Named views live in the design (props "view:<name>"), so they travel
  // with it; so does the home view ("view.home").
  void        saveNamedView(const QString& name);
  bool        activateNamedView(const QString& name);
  void        deleteNamedView(const QString& name);
  QStringList namedViews() const;
  void        setHomeFromView();
  void        resetHome();
  void        setDesignUnits(const QString& unit);

  // --- inspect -----------------------------------------------------------
  void runMeasure();
  void runMassProperties();
  void runBoundingBox();
  void runInterference();
  void runModelStatistics();
  void runSectionAnalysis();
  void runAnalysis(int mode);          // 1 zebra, 2 curvature, 3 draft (again: off)
  void runMinimumRadius();
  void runCurvatureComb();
  void updateMeasure();
  void closeInspect();
  bool measuring() const { return myMeasuring; }
  const Measurement& lastMeasure() const { return myLastMeasure; }
  double lastMinRadius() const { return myLastMinRadius; }
  // For tests: the section panel's controls.
  QComboBox* sectionPlane() const { return mySectionPlane; }
  QDoubleSpinBox* sectionOffset() const { return mySectionOffset; }
  // What the window says of the sketch that is open: "3 degrees of freedom",
  // "Fully constrained"...
  QString sketchStateText() const;

  // --- the helping cards (Assist.hpp) ---------------------------------------
  // What each shows follows the state of the window: updateAssist() is asked
  // whenever that changes, and puts them where they belong.
  void updateAssist();
  void openCommandSearch();
  // The command line (CommandLine.cpp): a line typed there that carries a
  // command and its values -- "round 3", "extrude 12 cut" -- as it is read,
  // and run on what is selected. False when it is not such a line, or has a
  // word in it that was not understood.
  CommandSearch::Line readLine(const QString& text) const;
  bool runLine(const QString& text);
  // The commands, and forms of commands, a few letters find: each by the one
  // word it is typed as.
  std::vector<CommandSearch::Hit> findLine(const QString& typed) const;
  class ActionPill*    selectionPill() const { return mySelPill; }
  class ActionPill*    constrainPill() const { return myConPill; }
  class StepCard*      stepCard() const { return myStep; }
  class CommandSearch* commandSearch() const { return mySearch; }
  class FreeCard*      freeCard() const { return myFree; }
  class GuardCard*     constraintCard() const { return myConCard; }
  class Radial*        radial() const { return myRadial; }
  // The AI (ai/): the column it is talked to in, and what it can do here.
  class ai::Panel*     aiPanel() const { return myAiPanel; }
  class ai::Tools*     aiTools() const { return myAiTools; }
  class ai::McpServer* aiServer() const { return myAiServer; }
  void                 showAi(bool on);
  // The folder of the design, or the one kept for it until it is saved. It may
  // not be there yet.
  QString              workFolder();
  // The card of a timeline step, as pointing at it brings up.
  void showStepCard(fc::FeatureId id);
  // The sizes of the one face or edge that is selected, shown on it and
  // changed there (Sizes.cpp): a sketch dimension, or a size of the step.
  struct SizeRef {
    fc::FeatureId feature = 0;      // the sketch, or the step
    std::uint64_t dim = 0;          // a sketch dimension; 0: `param` of the step
    std::string   param;
    gp_Pnt        at;
    // What it measures, end to end, when that can be drawn as a line.
    bool          span = false;
    gp_Pnt        a, b;
    bool          angle = false;
    double        mm = 0;           // a length's value, to find what it is the length of
    QString       prefix, value, unit, tag;
  };
  const std::vector<SizeRef>& sizes() const { return mySizes; }
  class SizeChip* sizeChip(std::size_t i) const { return i < mySizeChips.size() ? mySizeChips[i] : nullptr; }
  // Type a new value (or an expression) into one of them.
  bool applySize(std::size_t index, const QString& text);
  // The look of a size being dragged is put up when the cursor rests a
  // moment: this puts it up now (for tests). False when none was waiting, or
  // there was nothing to show.
  bool flushSizePreview();
  bool runSizePreview();
  // Watch the part being built, a step at a time; then as it was.
  void playBuild();
  // The last command again, on what is selected now.
  bool repeatLast();
  // The line of facts about the part, always on show: its size and its mass.
  QString factsText() const;
  class ActionPill* donePill() const { return myDone; }
  // --- Extras.cpp ------------------------------------------------------------
  QString linkFor(const fc::ElementKey& k);
  void glowStep(fc::FeatureId id);
  void peek(bool on);
  void peekScroll(int notches);
  bool peeking() const { return myPeekOn; }
  bool nameSize(std::size_t index, const QString& name);
  void copyStep();
  bool pasteStep();
  fc::FeatureId copiedStep() const { return myCopiedStep; }
  // Keep the design mirrored about a plane: 0 off, 1 YZ, 2 XZ, 3 XY.
  void setMirror(int plane);
  fc::FeatureId mirrorStep() const;
  // What will not 3D print well: how many, and lighting them up.
  int  printProblems() const { return int(myPrintWhat.size()); }
  void showPrint(bool on);
  int  gapCount() const { return int(myGaps.size()); }
  bool pulling() const { return myPullOn; }
  // As if the arrow were dragged that far and let go (for tests).
  bool pullBy(double v);
  // The distance shown while Alt is held: whether it is, and the figure.
  void updateAltMeasure();
  bool altMeasuring() const { return myAltOn; }
  double altMeasure() const { return myAltValue; }

  // --- Guards.cpp -------------------------------------------------------------
  // A guard is a rule pinned to the model: the distance between two picked
  // things, and the limit it has to keep (">= 2", "<= 30"). It is kept in the
  // design (prop "guards": the two element keys, the comparison, the limit in
  // mm), shown on the model as a pill at the middle of its measure line --
  // what it measures now and its limit, green while it holds and the error
  // colour when it is broken -- and looked at again after every rebuild and
  // during every preview. It changes nothing and stops nothing: it says.
  struct Guard {
    fc::ElementKey a, b;
    bool   atLeast = true;        // >= ; otherwise <=
    double limit = 0;             // mm
    // As the model stands now (or as the preview on show has it):
    bool   lost = false;          // one of the two is no longer there
    bool   held = true;
    double value = 0;
    gp_Pnt pa, pb;                // where it is measured between
  };
  const std::vector<Guard>& guards() const { return myGuards; }
  int  guardsBroken() const;
  // What the pill of one says: "12.4 ≥ 2", or "lost".
  QString guardText(std::size_t i) const;
  // Pin the distance between two things. `limit` as typed: ">= 2", "<= 30"
  // (a bare number in the design's unit, or with its unit). False, and
  // nothing pinned, when that is not a limit or the two cannot be measured.
  bool addGuard(const fc::ElementKey& a, const fc::ElementKey& b, const QString& limit);
  void removeGuard(std::size_t i);
  void selectGuard(std::size_t i);
  // The tiny field the limit is typed into, opened for two things: by a click
  // on the figure Alt shows, or by Guard with two things selected.
  bool beginGuard(const fc::ElementKey& a, const fc::ElementKey& b);
  bool guardFieldOpen() const;
  void typeGuard(const QString& text);        // as if typed there, and Enter
  class GuardCard* guardCard() const { return myGuardCard; }
  void updateGuards();

  // --- Fits.cpp ---------------------------------------------------------------
  // Parts and the fits between them: placement as a layer over the model
  // (Document's "parts and fits"). The window's share of it:
  //
  //  * the switch, "Assembled": a pill on the canvas while the design has a
  //    fit, on or off at any place in the timeline;
  //  * a fit's motion as a NUMBER on the model: a chip at the fit's reference
  //    for each fit that is on and can move -- typed, or dragged sideways with
  //    the parts following, outlined in the error colour where a limit holds
  //    it;
  //  * the clash lamp on the status line, "Clash · n", worked out after each
  //    rebuild and each change of a fit's value: a click lights the parts
  //    that run into each other.
  void setAssembled(bool on);
  class QPushButton* assembledPill() const { return myAssembledPill; }
  struct FitValue {
    fc::FeatureId fit = 0;
    int     which = 0;          // 0 or 1, as FitInfo::value
    bool    angle = false;      // degrees on the chip, not a length
    bool    held = false;       // stopped at a limit
    gp_Pnt  at;                 // where on screen's model it is shown
    QString value, unit, tag;
  };
  const std::vector<FitValue>& fitValues() const { return myFitValues; }
  class SizeChip* fitChip(std::size_t i) const { return i < myFitChips.size() ? myFitChips[i] : nullptr; }
  // Type a fit's value: degrees for a turn, the design's unit for a slide.
  bool applyFitValue(std::size_t index, const QString& text);
  // The parts as they would stand at that value: shown, not kept.
  bool previewFitValue(std::size_t index, const QString& text);
  int  clashCount() const { return int(myClashes.size()); }
  bool clashShown() const { return myClashShown; }
  void showClash(bool on);
  class QPushButton* clashLamp() const { return myClashLamp; }
  // A model or another design from a file, as a part (the file is asked for
  // when none is given).
  bool insertPart(const QString& path = QString());
  // Everything above, from the design as it stands.
  void updateFits(bool clashes = true);
  //  * what a fit lets its part do, drawn at its reference (Viewport's
  //    MotionMark): for the fit in the Fit card as it is previewed, for one
  //    whose chip or step is pointed at, for the one that is selected, for
  //    the one a part is being dragged by. motionFit() is that fit, 0: none.
  fc::FeatureId motionFit() const { return myMotionFit; }
  //  * a fit SELECTED -- its chip pressed, its row in the tree clicked, a part
  //    dragged by it: its limits are then on the model, a "Min" and a "Max"
  //    chip at the ends of its arrow, each typed ("off" takes one away); and
  //    a pill by its number puts a limit where the part stands now.
  fc::FeatureId selectedFit() const { return myFitSelected; }
  void selectFit(fc::FeatureId id);
  void hoverFit(fc::FeatureId id);
  class SizeChip* limitChip(int which, bool most) const { return myLimitChips[which ? 1 : 0][most ? 1 : 0]; }
  class ActionPill* fitPill() const { return myFitPill; }
  // One end of one freedom's range, set or taken away: one step for Undo.
  bool setFitLimit(fc::FeatureId fit, int which, bool most, bool on, double value);
  bool applyFitLimit(int which, bool most, const QString& text);    // as typed on its chip
  // "Set min" / "Set max": that end of every freedom of the selected fit, put
  // where the part stands now. "Free": no limits.
  bool setFitLimitHere(bool most);
  bool freeFit();
  //  * a part dragged with the mouse along what its fit allows, and no other
  //    way (Viewport::setPartDragger gives these the press and the moves).
  bool beginPartDrag(fc::FeatureId body, const gp_Pnt& grab, const QPointF& press, const QPointF& now);
  void movePartDrag(const QPointF& now);
  void endPartDrag(const QPointF& now);
  //  * the motion played once when a moving kind is chosen in the Fit card.
  //  Not in the tests or with FACECAD_NO_MOTION_PLAY set, unless forced.
  bool playFitMotion(bool force = false);
  bool motionPlaying() const;

  // --- Views.cpp --------------------------------------------------------------
  // Two ways of seeing the rest of the design from where the work is. Both
  // are off unless asked for (Settings), and kept in Preferences.
  //
  // Later steps, faint: with the timeline rolled back, or a step in the
  // middle of it being changed, what the later steps come to is drawn as
  // faint dashed outlines over the model, and a pill says where the work is
  // ("At 2 / 6") and takes it back to the end.
  void setLaterFaint(bool on);
  bool laterShown() const;               // the outlines are up
  QString laterText() const;             // what the pill says; empty when it is not up
  bool laterCanEnd() const;              // its "To end" is offered
  void laterToEnd();
  // Result while sketching: while a sketch that later steps are built from
  // is open, a small card shows the finished part with the sketch as it
  // stands, a moment after the sketch last changed.
  void setResultWhileSketching(bool on);
  QFrame* resultCard() const { return myResultCard; }
  bool resultPictured() const { return myResultOk; }
  QImage resultPicture() const;
  // Both, worked out now rather than a moment after the last change.
  void refreshViews();

  // --- building in the background (Build.hpp) ---------------------------------
  // A rebuild expected to be slow runs on a worker thread while the window
  // stays alive. Off unless switched on (Settings > Background Build, kept
  // in Preferences): it is not yet proven.
  class BuildRunner* buildRunner() const { return myBuild; }
  void setBackgroundBuild(bool on);

public slots:
  void doUndo();
  void doRedo();

protected:
  bool eventFilter(QObject* o, QEvent* e) override;
  void closeEvent(QCloseEvent* e) override;

private:
  void buildModelBar();
  void buildSketchBar();
  void buildSurfaceBar();
  void buildFormBar();
  // The workspaces after the first three: one for each tab of the command
  // registry that is not SOLID / SURFACE / FORM / SKETCH, in the order they
  // were registered. The pill gets one more place for all of them, which
  // names the one that is up and opens the list.
  struct Space { QString tab, shown; Toolbar* bar = nullptr; QWidget* scroll = nullptr; };
  std::vector<Space> mySpaces;
  int  mySpace = -1;                 // which of them the fourth place stands for
  int  myPlainTab = 0;               // the last of the first three that was up
  std::function<QWidget*(Toolbar*)> myScrolled;
  std::vector<std::function<void(const QString&)>> myWorkspaceWatchers;
  void buildSpaceBars();
  void chooseSpace();
  QWidget* workspaceScroll() const;
  void placeFloating();
  // The window of a sketch tool that has a value (Round, Offset, bringing
  // model edges in): 0 none open.
  QFrame*      mySketchPanel = nullptr;
  QLabel*      mySketchTitle = nullptr;
  QLabel*      mySketchHint = nullptr;
  QLabel*      mySketchInfo = nullptr;
  class QFormLayout* mySketchForm = nullptr;
  int          mySketchPanelKind = 0;
  std::function<void()> mySketchPanelRefresh;
  std::function<void()> mySketchPanelPicked;   // a click picked something; else Refresh
  void openSketchPanel(int kind, const QString& title, const QString& hint);
  void closeSketchPanel(bool keep);
  void openFilletPanel();
  void openOffsetPanel();
  void openBringInPanel(int what);
  // A page of the tool bar whose buttons can be chosen: what could be on it,
  // what is on it when nothing was chosen, and what always stays in its menu.
  struct BarPage {
    Toolbar* bar = nullptr; int page = 0; QString key;
    QList<QAction*> all, defaults, extras;
    QList<QMenu*> families;
  };
  std::vector<BarPage> myBarPages;
  void setUpBarPages();
  void applyBarPage(BarPage& p);
  void pinMenu(std::size_t index, QAction* a, const QPoint& at);
  void onSketchActive(bool on);
  void onSketchChanged();
  void onSelectionChanged();
  void showContextMenu(const QPoint& globalPos);
  void showFeatureMenu(fc::FeatureId id, const QPoint& globalPos);
  QAction* makeAction(const QString& name, const QString& shortcut,
                      std::function<void()> fn, const QString& tip = QString());
  SketchPlane planeOf(fc::FeatureId sketch) const;
  std::size_t designMark() const;
  void dropAutosave();

  fc::Document    myDoc;
  Viewport*       myViewport = nullptr;
  SketchSession*  mySketch = nullptr;
  Timeline*       myTimeline = nullptr;
  CommandPanel*   myPanel = nullptr;
  Browser*        myBrowser = nullptr;
  QStackedWidget* myBars = nullptr;
  QFrame*         myDock = nullptr;     // the floating tool bar's card
  QWidget*        myStrip = nullptr;    // along the top
  QLabel*         myNameLabel = nullptr;
  QLabel*         myMark = nullptr;     // the app's mark, left of the name
  QLabel*         myStatusDot = nullptr;
  QAction*        myArmed = nullptr;    // the command whose panel is open
  void            armCommand(QAction* a);
  void            paintMark();
  QLabel*         myKey = nullptr;      // sketch line colours, on the status line
  QString         stripSheet() const;
  QString         designName() const;
  void            renameDesign();
  QString         placeOf(const QString& name) const;
  bool            taken(const QString& chosen) const;
  QString         pickDesign(const QString& title);
  QString         draftsFolder() const;
  void            gatherDraft();
  void            freshDraft();
  static void     liftCard(QWidget* card);
  QLabel*         myBand = nullptr;     // "Sketching ..." across the top
  Toolbar*        myModelBar = nullptr;
  Toolbar*        mySketchBar = nullptr;
  Toolbar*        mySurfaceBar = nullptr;
  Toolbar*        myFormBar = nullptr;
  QWidget*        myFormScroll = nullptr;
  Toolbar*        myRightBar = nullptr;
  Toolbar*        myLeftBar = nullptr;   // File and Edit, on the top strip
  QWidget*        myModelScroll = nullptr;
  QWidget*        mySketchScroll = nullptr;
  QWidget*        mySurfaceScroll = nullptr;
  class QTabBar*  myTabs = nullptr;
  QMenu*          myInsertMenu = nullptr;
  QMenu*          mySettingsMenu = nullptr;
  QMenu*          myPrefMenu = nullptr;
  QMenu*          mySelectMenu = nullptr;
  QMenu*          myPluginMenu = nullptr;   // re-read from the plugins folders each time it opens
  QLabel*         myStatus = nullptr;
  QLabel*         myHover = nullptr;
  QLabel*         myChip = nullptr;
  QString         myPath;
  QString         myDraft;                  // left to be brought into the design's folder
  std::unique_ptr<QLockFile> myDraftLock;
  int             myDraftNumber = 0;
  std::vector<QAction*> myActions;
  std::vector<std::pair<SketchTool, QAction*>> myToolActions;
  QAction*        myConstructionAct = nullptr;
  std::size_t     myMarkerBeforeSketch = 0;
  bool            myRolledForSketch = false;
  QTimer*         myAutosave = nullptr;
  std::uint64_t   myAutosavedRev = 0;
  qint64          myAutosavedAt = 0;
  QString         myAutosaveWrote;      // the autosave this session wrote
  QString         myRecoveredFrom;      // the autosave the design was recovered from
  std::size_t     mySavedMark = 0;      // of the design as last saved or opened
  bool            myNeverSaved = false; // a recovered or copied design
  std::optional<int> myUnsavedAnswer;
  QMenu*          myRecentMenu = nullptr;
  double          myLastMass = 0;
  bool            myRedefining = false;
  fc::FeatureId   myGroupStart = 0;
  cmd::Accepts    mySelectionFilter = cmd::Accepts::Any;
  bool            myIsolated = false;
  // Sketches put out of the way because a feature was made from them. One
  // that nothing is made from any more (the feature was undone) comes back.
  std::vector<fc::FeatureId> myPutAway;
  AppearancePanel* myAppearance = nullptr;
  void showFreedSketches();
  void putAwaySketch(fc::FeatureId sketch);
  void putAwayUsedSketches();
  QPoint          myLastContextPos;
  QFrame*         myInspect = nullptr;
  QLabel*         myInspectTitle = nullptr;
  QWidget*        myInspectBody = nullptr;
  QLabel*         myMeasureText = nullptr;
  bool            myMeasuring = false;
  Measurement     myLastMeasure;
  double          myLastMinRadius = 0;
  QComboBox*      mySectionPlane = nullptr;
  QDoubleSpinBox* mySectionOffset = nullptr;
  QCheckBox*      mySectionFlip = nullptr;
  QFrame*         inspectPanel(const QString& title);
  // The mode put on screen, and the Settings entry with it; nothing saved.
  void showMode(bool dark);
  QAction*        myDarkAct = nullptr;      // Settings > Dark Mode
  Preferences*    myPrefsEdit = nullptr;    // the Preferences dialog's own copy, while it is open
  class ActionPill*    mySelPill = nullptr;   // tools for what is selected in the model
  class ActionPill*    myConPill = nullptr;   // constraints for what is selected in the sketch
  class StepCard*      myStep = nullptr;
  class CommandSearch* mySearch = nullptr;
  class FreeCard*      myFree = nullptr;
  class GuardCard*     myConCard = nullptr;   // the constraints on what is selected in the sketch
  std::vector<fc::sketch::ConstraintId> myConRows;
  class Radial*        myRadial = nullptr;    // the constraints, round the cursor
  QAction*             myRadialAct = nullptr;
  class ai::Tools*     myAiTools = nullptr;
  class ai::McpServer* myAiServer = nullptr;
  class ai::Panel*     myAiPanel = nullptr;
  void openRadial();
  QList<QAction*>      myReplaceActs;         // "Replace d3": for a constraint that was refused
  std::vector<fc::sketch::ConstraintId> myReplaceFor;
  QAction*        myMoreAct = nullptr;        // "More" on the selection's tools
  QTimer*         myStepTimer = nullptr;
  fc::FeatureId   myStepWanted = 0;
  QRect           myStepBox;
  double          myConU = 0, myConV = 0;   // the middle of what is selected in the sketch
  void placeAssist();
  class QPushButton* myFacts = nullptr;
  void updateFacts();
  class ActionPill* myDone = nullptr;      // "Round done": Undo, Edit
  QAction*        myEditLastAct = nullptr;
  QTimer*         myDoneTimer = nullptr;
  QTimer*         myGhostTimer = nullptr;
  void showDone(const QString& what);
  // pull
  bool            myPullOn = false;
  gp_Pnt          myPullAt;
  gp_Dir          myPullDir;
  double          myPullGain = 1;      // how much the size changes per unit the face moves (signed)
  QString         myPullAsked;         // the face and sizes the arrow was last worked out for
  bool            myPullFound = false;
  std::size_t     myPullSize = 0;      // which of the sizes on show the arrow changes
  void updatePull();
  void onPullDragged(double v, bool finished);
  // gaps
  struct GapRef { std::uint64_t a, b; int pa, pb; double u, v; };
  std::vector<GapRef> myGaps;
  std::vector<class QPushButton*> myGapChips;
  void updateGaps();
  void placeGaps();
  // peek
  bool            myPeekOn = false;
  gp_Pnt          myPeekAt;
  gp_Dir          myPeekDir;
  double          myPeekStep = 1;
  // copy
  fc::FeatureId   myCopiedStep = 0;
  // mirror
  class QPushButton* myMirrorPill = nullptr;
  void keepMirrorLast();
  void updateMirror();
  // print
  class QPushButton* myPrintLamp = nullptr;
  QStringList     myPrintWhat;
  TopoDS_Shape    myPrintShape;
  bool            myPrintShown = false;
  void updatePrint();
  std::vector<SizeRef> mySizes;
  gp_Pnt          mySizesFrom;      // the middle of what they are the sizes of
  std::vector<class SizeChip*> mySizeChips;
  void updateSizes();
  void fillSizes(const fc::ElementKey& key, const TopoDS_Shape& shape);
  // The change itself, shared by the look while dragging and the real thing.
  void editSize(const SizeRef& asked, const std::string& typed, QString& why);
  // The model as it would be with size `index` at `text`: shown, not kept.
  void previewSize(std::size_t index, const QString& text);
  fc::FeatureId   mySizesStep = 0;     // the step that made what the sizes are shown on
  bool            mySizeSlow = false;  // the last look took long: the next ones leave later steps out
  QTimer*         mySizeTimer = nullptr;
  std::size_t     mySizePending = 0;
  QString         mySizePendingText;
  void placeSizes();
  bool            myFreshSelection = false;   // something was selected since the last command ended
  bool            myAltOn = false;
  double          myAltValue = 0;
  // guards (Guards.cpp)
  std::vector<Guard> myGuards;
  std::vector<class QPushButton*> myGuardChips;
  class GuardCard* myGuardCard = nullptr;
  QFrame*         myGuardField = nullptr;
  class QLineEdit* myGuardLine = nullptr;
  QLabel*         myGuardNow = nullptr;      // the distance as it is, beside the field
  fc::ElementKey  myGuardA, myGuardB;        // what the field is open for
  fc::ElementKey  myAltA, myAltB;            // what the Alt figure is between
  bool            myAltHeld = false;         // Alt, as the canvas's own events last said
  QPointF         myAltCursor;               // and where the cursor then was
  bool            myGuardPress = false;      // the press on the figure was taken: so is its release
  void buildGuards();
  void placeGuards();
  bool measureGuard(Guard& g, const fc::Body& body) const;
  // parts and fits (Fits.cpp)
  class QPushButton* myAssembledPill = nullptr;
  class QPushButton* myClashLamp = nullptr;
  std::vector<fc::parts::Overlap> myClashes;
  bool            myClashShown = false;
  std::vector<FitValue> myFitValues;
  std::vector<class SizeChip*> myFitChips;
  void buildFits();
  void placeFits();
  void fitStepInfo(const fc::Feature& f, StepCard::Info& info) const;
  // A face, edge or corner of `body` where its part stands (itself, when the
  // design is shown as modelled or its part has not moved).
  TopoDS_Shape placedCell(const fc::Body& body, const TopoDS_Shape& cell) const;
  fc::FeatureId   myMotionFit = 0, myFitSelected = 0, myFitHover = 0;
  class SizeChip* myLimitChips[2][2] = {{nullptr, nullptr}, {nullptr, nullptr}};
  class ActionPill* myFitPill = nullptr;
  int             myCardMotion = -1;        // the Motion the Fit card last showed; -1: no card
  bool            myPlayWaiting = false;    // a moving kind was chosen: played once its preview is good
  QTimer*         myPlayTimer = nullptr;
  void updateMotion();
  void buildFitMotion();
  void placeFitLimits();
  void onFitCard();
  fc::FeatureId cardFit() const;            // the fit the open card is making or changing; 0: none
  // views (Views.cpp)
  QFrame*         myLaterPill = nullptr;
  QLabel*         myLaterText = nullptr;
  class QPushButton* myLaterEnd = nullptr;
  std::uint64_t   myLaterRev = 0;           // the rebuild the outlines were last worked out after
  std::size_t     myLaterAt = 0;
  QFrame*         myResultCard = nullptr;
  QLabel*         myResultPic = nullptr;
  QLabel*         myResultCap = nullptr;
  bool            myResultOk = false;
  QTimer*         myViewsTimer = nullptr;
  std::size_t     myViewsSketch = 0;        // the open sketch as it was when they were last worked out
  void buildViews();
  void placeViews();
  void viewsSketchChanged();
  // The design built to its end with everything as it stands. False when it
  // does not build, or cannot be asked for now.
  bool builtToEnd(fc::Body& out);
  void rebuildRecentMenu();
  void rebuildPluginMenu();
  void syncFromDocument();     // home view and units after a load or new
  // building in the background (Build.hpp)
  class BuildRunner* myBuild = nullptr;
  QStringList     myHeld;                   // what is waiting for the rebuild to end, once each
  QString         myStatusBeforeBuild;      // what the status line said before "Building"
  bool            myStatusBuilding = false;
  // For the top of anything a timer, a queued call or a repaint can reach
  // that reads the design: true while it is being rebuilt in the background
  // (leave at once), and `again` is then run once that is over -- once, however
  // often it was asked for under the same name meanwhile.
  bool held(const char* what, std::function<void()> again);
};
