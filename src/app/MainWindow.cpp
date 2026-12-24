#include "MainWindow.hpp"

#include "Browser.hpp"
#include "Build.hpp"
#include "CommandPanel.hpp"
#include "CommandRegistry.hpp"
#include "Icons.hpp"
#include "Measure.hpp"
#include "Names.hpp"
#include "ParametersDialog.hpp"
#include "PluginDialog.hpp"
#include "Plugins.hpp"
#include "Materials.hpp"
#include "AppearancePanel.hpp"
#include "Assist.hpp"
#include "Project.hpp"
#include "Radial.hpp"
#include "ai/Panel.hpp"
#include "CanvasDialog.hpp"
#include "SvgImport.hpp"
#include "ShortcutsDialog.hpp"
#include "PreferencesDialog.hpp"
#include "Preferences.hpp"
#include "TextDialog.hpp"
#include "Units.hpp"
#include "Refs.hpp"
#include "SketchSession.hpp"
#include "Theme.hpp"
#include "Timeline.hpp"
#include "Toolbar.hpp"
#include "ValueEditor.hpp"
#include "Viewport.hpp"

#include "Interop.hpp"
#include "MeshOps.hpp"
#include "MeshSteps.hpp"
#include "Serialize.hpp"

#include <QAction>
#include <QQuickWidget>
#include <QClipboard>
#include <QScrollBar>
#include <QScrollArea>
#include <QToolButton>
#include <QWheelEvent>
#include <QTabBar>
#include <QPainter>
#include <QSignalBlocker>
#include <QCheckBox>
#include <QSlider>
#include <QDoubleSpinBox>
#include <QComboBox>
#include <QFormLayout>
#include <QDialog>
#include <QDialogButtonBox>
#include <QListWidget>
#include <QShortcut>
#include <QWidgetAction>
#include <QGraphicsDropShadowEffect>
#include <QPushButton>
#include <QFrame>
#include <QFontInfo>
#include <QHash>
#include <map>
#include <QColorDialog>
#include <QMessageBox>
#include <QTimer>
#include <QStandardPaths>
#include <QDesktopServices>
#include <QJsonDocument>
#include <QTemporaryDir>
#include <QUrl>
#include <QDir>
#include <QDateTime>
#include <QActionGroup>
#include <QApplication>
#include <QCloseEvent>
#include <QFileDialog>
#include <QLockFile>
#include <QFile>
#include <QFileInfo>
#include <QHBoxLayout>
#include <QInputDialog>
#include <QKeyEvent>
#include <QLabel>
#include <QLineEdit>
#include <QMenu>
#include <QStackedWidget>
#include <QVBoxLayout>

#include <BRepAdaptor_Surface.hxx>
#include <QRegularExpression>
#include <TopExp.hxx>
#include <TopTools_IndexedDataMapOfShapeListOfShape.hxx>
#include <BRepGProp_Face.hxx>
#include <BRepAdaptor_Curve2d.hxx>
#include <BRep_Tool.hxx>
#include <GeomLProp_SLProps.hxx>
#include <BRepAlgoAPI_Common.hxx>
#include <BRepBndLib.hxx>
#include <BRepBuilderAPI_Copy.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepGProp.hxx>
#include <Bnd_Box.hxx>
#include <GProp_GProps.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <gp_Ax3.hxx>

namespace {
// Solid / Skin / Sculpt: a pill. One grey track with fully round ends, and
// the chosen one a white thumb, itself fully round, sitting inside it. Drawn
// here rather than styled: a style sheet rounds each tab on its own, and the
// thumb then meets the track's end with a square corner showing behind it.
class PillTabs : public QTabBar {
public:
  using QTabBar::QTabBar;
  QSize tabSizeHint(int i) const override {
    QFont f = font();
    f.setPixelSize(12);
    f.setWeight(QFont::DemiBold);
    return QSize(QFontMetrics(f).horizontalAdvance(tabText(i)) + 30, 28);
  }
  QSize minimumTabSizeHint(int i) const override { return tabSizeHint(i); }

protected:
  void paintEvent(QPaintEvent*) override {
    QPainter g(this);
    g.setRenderHint(QPainter::Antialiasing, true);
    QRectF all;
    for (int i = 0; i < count(); ++i) all = all.united(QRectF(tabRect(i)));
    g.setPen(Qt::NoPen);
    g.setBrush(QColor(theme::kHover));
    g.drawRoundedRect(all, all.height() / 2, all.height() / 2);
    for (int i = 0; i < count(); ++i) {
      const QRectF r = QRectF(tabRect(i));
      const bool on = i == currentIndex();
      if (on) {
        const QRectF thumb = r.adjusted(3, 3, -3, -3);
        g.setPen(QPen(QColor(theme::kLine), 1));
        g.setBrush(QColor(theme::kSurface));
        g.drawRoundedRect(thumb, thumb.height() / 2, thumb.height() / 2);
      }
      QFont f = font();
      f.setPixelSize(12);
      f.setWeight(on ? QFont::DemiBold : QFont::Normal);
      g.setFont(f);
      g.setPen(QColor(on ? theme::kText : theme::kTextDim));
      g.drawText(r, Qt::AlignCenter, tabText(i));
    }
  }
};

const char* kFileFilter = "facecad document (*.fcad)";

// The small chevron beside a menu's name on the strip, in one colour.
QPixmap chevron(const QString& colour) {
  static QHash<QString, QPixmap> made;
  QPixmap& pm = made[colour];
  if (pm.isNull()) {
    pm = QPixmap(20, 16);
    pm.setDevicePixelRatio(2);
    pm.fill(Qt::transparent);
    QPainter g(&pm);
    g.setRenderHint(QPainter::Antialiasing, true);
    g.setPen(QPen(QColor(colour), 1.3));
    const QPointF c(5, 4);
    g.drawLine(c + QPointF(-3, -1.5), c + QPointF(0, 1.5));
    g.drawLine(c + QPointF(0, 1.5), c + QPointF(3, -1.5));
  }
  return pm;
}

// A button of the strip along the top, as a face draws it (Qml.hpp): a name
// (with a chevron when it opens a menu), or an icon alone in the view group.
// White on the strip while that is the accent colour.
void slimButton(const BarButton* b, face::Paint& p, bool onAccent, bool outlined) {
  const QRect at = p.of(b);
  const QRectF r = QRectF(at).adjusted(1, 1, -1, -1);
  const int standing = b->standing();
  const bool hovered = standing & 1, down = standing & 2, on = standing & 4, able = standing & 8;
  QVariantMap said;
  b->describe(said);
  const bool compact = said.value("kind").toString() == "compact";
  const int nudge = down ? 1 : 0;
  QString fill;
  if (onAccent) fill = compact ? QString(theme::kSurface) : hovered ? QString("#32ffffff") : QString();
  else if (down) fill = theme::kPressed;
  else if (on) fill = hovered ? theme::kActiveHi : theme::kActive;
  else if (hovered) fill = theme::kHover;
  if (on && !down) p.box(r, theme::kRadiusSm, fill, theme::kAccent, 1.5);
  else if (outlined) p.box(r, theme::kRadiusSm, fill, onAccent ? theme::kTextOnAcc : theme::kBorder);
  else if (!fill.isEmpty()) p.box(r, theme::kRadiusSm, fill);
  // The acknowledgement: an accent wash that fades after the click.
  if (b->flash() > 0.001) p.box(r, theme::kRadiusSm, theme::kAccent, QString(), 1, 0.40 * b->flash());
  if (compact) {
    p.image(QRectF(at.x() + (at.width() - 18) / 2, at.y() + (at.height() - 18) / 2 + nudge, 18, 18),
            p.picture(b->icon(), 18), able ? 1.0 : 0.38);
    return;
  }
  const bool menu = b->menu() != nullptr;
  const QString ink = !able ? theme::kTextFaint : onAccent ? theme::kTextOnAcc
                      : outlined || hovered || on ? theme::kText : theme::kTextDim;
  p.text(QRectF(at.x(), at.y() + nudge, at.width() - (menu ? 12 : 0), at.height()), b->label(), ink,
         QFontInfo(b->font()).pixelSize(), 400, Qt::AlignCenter);
  if (menu)
    p.image(QRectF(at.x() + at.width() - 16, at.y() + at.height() / 2 - 4 + nudge, 10, 8),
            p.picture(b, chevron(onAccent ? theme::kTextOnAcc : theme::kTextDim)));
}
}  // namespace

MainWindow::MainWindow() {
  setWindowTitle("facecad");
  resize(1360, 880);

  auto* centre = new QWidget(this);
  auto* col = new QVBoxLayout(centre);
  col->setContentsMargins(0, 0, 0, 0);
  col->setSpacing(0);

  // The canvas takes the whole middle of the window. The tool bar, the command
  // panel and the contents tree are cards floating over it (placeFloating()).
  myViewport = new Viewport(myDoc, centre);
  mySketch = new SketchSession(myDoc, *myViewport, this);
  myViewport->setSketchSession(mySketch);
  myPanel = new CommandPanel(myDoc, myViewport, myViewport);

  // The strip along the top: which kind of modelling (solids, skins, sculpted
  // shapes) on the left; views, settings, selection and parameters on the right.
  myTabs = new PillTabs(centre);
  myTabs->addTab("Solid");
  myTabs->addTab("Skin");
  myTabs->addTab("Sculpt");
  myTabs->setExpanding(false);
  myTabs->setDrawBase(false);
  // Three short names always fit: no scroll arrows, and no "..." in a name.
  myTabs->setUsesScrollButtons(false);
  myTabs->setElideMode(Qt::ElideNone);
  myTabs->setSizePolicy(QSizePolicy::Fixed, QSizePolicy::Fixed);
  myTabs->setFocusPolicy(Qt::NoFocus);

  // The tool bars, one shown at a time in the floating bar: one per kind of
  // modelling, and the sketch tools while a sketch is open. Each group of
  // commands is a page of its bar.
  myDock = new QFrame(myViewport);
  myDock->setObjectName("dock");
  // Here and below: a style sheet written from the theme's values is set
  // through theme::sheet(), which writes it again when the mode changes.
  theme::sheet(myDock, [] {
    return QString("#dock { background:%1; border:1px solid %2; border-radius:%3px; }")
        .arg(theme::kSurface, theme::kLine).arg(theme::kRadiusLg);
  });
  auto* dockLay = new QVBoxLayout(myDock);
  dockLay->setContentsMargins(8, 7, 8, 7);
  myBars = new QStackedWidget(myDock);
  dockLay->addWidget(myBars);
  myModelBar = new Toolbar();
  mySketchBar = new Toolbar();
  mySurfaceBar = new Toolbar();
  myFormBar = new Toolbar();
  for (Toolbar* t : {myModelBar, mySketchBar, mySurfaceBar, myFormBar}) {
    t->setMode(Toolbar::Mode::Paged);
    connect(t, &Toolbar::pageChanged, this, [this] { placeFloating(); });
  }
  // Starting a sketch is on every page; so, in a sketch, are the things used
  // all the time and the way out.
  for (Toolbar* t : {myModelBar, mySurfaceBar, myFormBar}) t->setPinned({"Sketch"});
  mySketchBar->setPinned({"Select", "Dimension", "Line type", "Sketch"});
  // Each bar scrolls sideways rather than forcing the window wider than the
  // screen: a narrow window keeps every tool, one flick away.
  // When a bar is wider than the window, a chevron at each end says there is
  // more that way and steps to it, and the wheel scrolls it sideways.
  auto scrolled = [this](Toolbar* bar) {
    auto* box = new QWidget(myBars);
    auto* lay = new QHBoxLayout(box);
    lay->setContentsMargins(0, 0, 0, 0);
    lay->setSpacing(0);
    auto* sc = new QScrollArea(box);
    sc->setWidget(bar);
    sc->setWidgetResizable(false);
    sc->setFrameShape(QFrame::NoFrame);
    sc->setVerticalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    sc->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    auto chevron = [box](const QString& t) {
      auto* b = new QToolButton(box);
      b->setText(t);
      b->setAutoRaise(true);
      b->setFixedWidth(18);
      b->setSizePolicy(QSizePolicy::Fixed, QSizePolicy::Expanding);
      theme::sheet(b, [] {
        return QString("QToolButton { color:%1; background:%2; border:none; border-radius:%4px; font-size:16px; }"
                       "QToolButton:hover { background:%3; }")
            .arg(theme::kText, theme::kSurface, theme::kHover).arg(theme::kRadiusSm);
      });
      b->hide();
      return b;
    };
    auto* left = chevron(QString::fromUtf8("\u2039"));
    auto* right = chevron(QString::fromUtf8("\u203A"));
    lay->addWidget(left);
    lay->addWidget(sc, 1);
    lay->addWidget(right);
    QScrollBar* h = sc->horizontalScrollBar();
    // Only when the bar really is wider than its card: a chevron takes room
    // itself, and must not be the reason it is needed.
    auto update = [h, left, right, sc, box] {
      const bool over = sc->widget() && sc->widget()->width() > box->width();
      left->setVisible(over && h->value() > h->minimum());
      right->setVisible(over && h->value() < h->maximum());
    };
    connect(h, &QScrollBar::valueChanged, box, update);
    connect(h, &QScrollBar::rangeChanged, box, update);
    connect(left, &QToolButton::clicked, box, [h] { h->setValue(h->value() - 240); });
    connect(right, &QToolButton::clicked, box, [h] { h->setValue(h->value() + 240); });
    sc->viewport()->installEventFilter(this);
    sc->setProperty("sidewaysWheel", true);
    myBars->addWidget(box);
    return box;
  };
  myModelScroll = scrolled(myModelBar);
  mySketchScroll = scrolled(mySketchBar);
  mySurfaceScroll = scrolled(mySurfaceBar);
  myFormScroll = scrolled(myFormBar);
  myScrolled = scrolled;           // for the bars made once the commands are known (buildSpaceBars)
  myRightBar = new Toolbar(centre);
  myRightBar->setMode(Toolbar::Mode::Slim);
  {
    auto* strip = new QWidget(centre);
    strip->setObjectName("topStrip");
    strip->setAttribute(Qt::WA_StyledBackground, true);
    strip->setFixedHeight(44);
    myStrip = strip;
    // White, with a hairline under it -- and the accent colour edge to edge
    // while a sketch is open: nothing else in the window says "you are in a
    // sketch" as plainly.
    theme::sheet(strip, [this] { return stripSheet(); });
    auto* row = new QHBoxLayout(strip);
    row->setContentsMargins(14, 0, 12, 0);
    row->setSpacing(10);
    // The design's name (the sketch's, while one is open), then File and Edit.
    // The app's mark: a small tile of the accent with a box in it (white with
    // a pencil while sketching, when the strip itself is the accent).
    myMark = new QLabel(strip);
    myMark->setFixedSize(22, 22);
    theme::follow(myMark, [this] { paintMark(); });
    row->addWidget(myMark, 0, Qt::AlignVCenter);
    myNameLabel = new QLabel("Untitled", strip);
    myNameLabel->setTextFormat(Qt::RichText);
    myNameLabel->setObjectName("designName");
    myNameLabel->setToolTip("Double-click to rename the design");
    myNameLabel->installEventFilter(this);
    row->addWidget(myNameLabel, 0, Qt::AlignVCenter);
    myLeftBar = new Toolbar(strip);
    myLeftBar->setMode(Toolbar::Mode::Slim);
    row->addWidget(myLeftBar, 0, Qt::AlignVCenter);
    // Solid / Skin / Sculpt sits with the design it belongs to, at the left:
    // it says what kind of thing is being made, and so which tools the
    // floating bar holds. (Alone in the middle of the strip it belonged to
    // nothing.)
    row->addSpacing(6);
    row->addWidget(myTabs, 0, Qt::AlignVCenter);
    row->addStretch(1);
    // How much of the sketch can still move, where the eye already is.
    myChip = new QLabel(strip);
    myChip->hide();
    row->addWidget(myChip, 0, Qt::AlignVCenter);
    row->addWidget(myRightBar, 0, Qt::AlignVCenter);
    col->addWidget(strip, 0);
  }
  connect(myTabs, &QTabBar::currentChanged, this, [this](int i) {
    if (i < 3) myPlainTab = i;
    if (!mySketch || !mySketch->active()) myBars->setCurrentWidget(workspaceScroll());
    // Cages are drawn while working on forms.
    myViewport->painter().setShowCages(i == 2);
    myViewport->update();
    placeFloating();
    const QString now = workspace();
    for (const auto& fn : myWorkspaceWatchers) fn(now);
  });
  // The place after the first three stands for every other workspace: a
  // click on it lists them. (After the click has been dealt with: the list
  // opens under the pill, and the pill has by then moved its thumb.)
  connect(myTabs, &QTabBar::tabBarClicked, this, [this](int i) {
    if (i == 3 && mySpaces.size() > 1)
      QTimer::singleShot(0, this, [this] { build::whenIdle(this, [this] { chooseSpace(); }); });
  });

  // The canvas, and the AI's column beside it when that is open.
  auto* across = new QHBoxLayout;
  across->setContentsMargins(0, 0, 0, 0);
  across->setSpacing(0);
  across->addWidget(myViewport, 1);
  myAiTools = new ai::Tools(*this);
  myAiServer = new ai::McpServer(*myAiTools, this);
  myAiPanel = new ai::Panel(*myAiTools, *myAiServer, [this](bool make) {
    const QString f = workFolder();
    if (make) project::prepare(f);
    return f;
  }, centre);
  myAiPanel->hide();
  connect(myAiPanel, &ai::Panel::closed, this, [this] { showAi(false); });
  connect(myAiPanel, &ai::Panel::rested, this, [this] { gatherDraft(); });
  QTimer::singleShot(0, myAiPanel, [this] { if (myPath.isEmpty() && !myAiPanel->busy()) myAiPanel->opened(); });
  across->addWidget(myAiPanel, 0);
  col->addLayout(across, 1);
  myBrowser = new Browser(myDoc, myViewport, myViewport);
  connect(myBrowser, &Browser::resized, this, [this] { placeFloating(); });
  connect(myBrowser, &Browser::renamed, this, [this] { myTimeline->refresh(); myViewport->update(); });
  connect(myBrowser, &Browser::renameDesignRequested, this, [this] { renameDesign(); });
  connect(myBrowser, &Browser::message, this, [this](QString m) { status(m); });
  myPanel->installEventFilter(this);
  // A click on a card is a click on the card. Without this, one that lands
  // between its buttons falls through to the canvas underneath and places a
  // point of whatever is being drawn.
  for (QWidget* card : {static_cast<QWidget*>(myDock), static_cast<QWidget*>(myBrowser),
                        static_cast<QWidget*>(myPanel)}) {
    card->setAttribute(Qt::WA_NoMousePropagation, true);
    if (card != myDock) liftCard(card);
  }
  // The tool bar's card is drawn with Qt Quick, shadow and all, by a scene
  // that lies over it and follows it (Toolbar.hpp).
  new DockFace(myDock);
  // So is the contents tree's (Browser.hpp); its scene takes the shadow
  // liftCard() gave the widget off it and casts its own.
  new BrowserFace(myBrowser);
  // And the command panel's (CommandPanel.hpp), likewise.
  new CommandFace(myPanel);
  // The helping cards (Assist.hpp): each shows when the state of the window
  // calls for it (updateAssist()).
  mySelPill = new ActionPill(myViewport);
  myConPill = new ActionPill(myViewport);
  myStep = new StepCard(myViewport);
  mySearch = new CommandSearch(myViewport);
  myFree = new FreeCard(myViewport);
  myConCard = new GuardCard(myViewport, "Constraints", 210, [] { return theme::kText; });
  myRadial = new Radial(myViewport);
  myDone = new ActionPill(myViewport);
  liftCard(myDone);
  for (QWidget* card : {static_cast<QWidget*>(mySelPill), static_cast<QWidget*>(myConPill),
                        static_cast<QWidget*>(myStep),
                        static_cast<QWidget*>(mySearch), static_cast<QWidget*>(myFree),
                        static_cast<QWidget*>(myConCard)})
    liftCard(card);

  myTimeline = new Timeline(myDoc, centre);
  col->addWidget(myTimeline, 0);
  // Drawn with Qt Quick, by a scene that lies over it (Timeline.hpp).
  new TimelineFace(myTimeline);

  // The status line: what just happened on the left, what the cursor is over
  // and the sketch's state on the right.
  auto* bar = new QWidget(centre);
  bar->setObjectName("statusLine");
  bar->setAttribute(Qt::WA_StyledBackground, true);
  bar->setFixedHeight(26);
  theme::sheet(bar, [] {
    return QString("#statusLine { background:%1; border-top:1px solid %2; }").arg(theme::kSurface, theme::kLine);
  });
  auto* barRow = new QHBoxLayout(bar);
  barRow->setContentsMargins(12, 0, 12, 0);
  myStatus = new QLabel(bar);
  theme::sheet(myStatus, [] { return QString("color:%1;").arg(theme::kText); });
  myHover = new QLabel(bar);
  theme::sheet(myHover, [] { return QString("color:%1;").arg(theme::kTextDim); });
  // While sketching: what the three line colours mean.
  myKey = new QLabel(bar);
  myKey->setTextFormat(Qt::RichText);
  myKey->hide();
  theme::follow(myKey, [this] {
    myKey->setText(QString("<span style='color:%1'>&#9473;&#9473;</span> fixed &nbsp;&nbsp; "
                           "<span style='color:%2'>&#9473;&#9473;</span> can move &nbsp;&nbsp; "
                           "<span style='color:%3'>&#9473;&#9473;</span> from the model")
                       .arg(theme::sketchSolved().name(), theme::sketchUnderDefined().name(),
                            theme::sketchProjected().name()));
    myKey->setStyleSheet(QString("color:%1;").arg(theme::kTextDim));
  });
  myStatusDot = new QLabel(bar);
  myStatusDot->setFixedSize(8, 8);
  barRow->addWidget(myStatusDot, 0, Qt::AlignVCenter);
  barRow->addWidget(myStatus, 1);
  barRow->addWidget(myKey, 0);
  barRow->addSpacing(16);
  // The part's size and mass, always there; a click copies them.
  myFacts = new QPushButton(bar);
  myFacts->setFlat(true);
  myFacts->setCursor(Qt::PointingHandCursor);
  myFacts->setFocusPolicy(Qt::NoFocus);
  myFacts->setToolTip("Size and mass. Click to copy.");
  theme::sheet(myFacts, [] {
    return QString("QPushButton { background:transparent; border:none; color:%1; padding:0 4px; }"
                   "QPushButton:hover { color:%2; }").arg(theme::kTextDim, theme::kText);
  });
  connect(myFacts, &QPushButton::clicked, this, [this] {
    QApplication::clipboard()->setText(myFacts->text());
    status("Copied");
  });
  // What will not print well: how many; a click lights them up.
  myPrintLamp = new QPushButton(bar);
  myPrintLamp->setCheckable(true);
  myPrintLamp->setCursor(Qt::PointingHandCursor);
  myPrintLamp->setFocusPolicy(Qt::NoFocus);
  myPrintLamp->setToolTip("Thin walls and small holes: click to show them");
  myPrintLamp->setStyleSheet("QPushButton { background:#fff4e0; color:#16202b; border:1px solid #b26a00; border-radius:9px;"
                             " padding:0 9px; font-size:11px; font-weight:600; }"
                             "QPushButton:checked { background:#f2a33a; }");
  myPrintLamp->setFixedHeight(18);
  myPrintLamp->hide();
  connect(myPrintLamp, &QPushButton::toggled, this, [this](bool on) { showPrint(on); });
  barRow->addWidget(myPrintLamp, 0);
  barRow->addSpacing(12);
  barRow->addWidget(myFacts, 0);
  barRow->addSpacing(16);
  barRow->addWidget(myHover, 0);
  col->addWidget(bar, 0);
  setCentralWidget(centre);

  // The strip along the top and the status line are drawn with Qt Quick,
  // each by a face that lies over it (Qml.hpp). Everything on them stays the
  // widget it was -- the name, the menus, the pill, the bars' buttons (which
  // still paint themselves underneath, for whoever takes a picture of one)
  // -- and the face shows each where it is and in the state it is in.
  new SheetFace(myStrip, 0, [this, params = static_cast<BarButton*>(nullptr)](QWidget* w, face::Paint& p) mutable {
    const bool sketching = mySketch && mySketch->active();
    if (w == myStrip) {
      // White with a hairline under it; the accent edge to edge in a sketch.
      p.sheet["fill"] = QString(sketching ? theme::kAccentDim : theme::kSurface);
      if (!sketching) p.box(QRectF(0, myStrip->height() - 1, myStrip->width(), 1), 0, theme::kLine);
      params = myRightBar->button("Parameters");
      return false;
    }
    if (w == myChip) {
      // A white pill on the blue strip, in both light and dark.
      const QRect at = p.of(myChip);
      p.box(at, at.height() / 2.0, "#ffffff");
      p.text(at, myChip->text(), myChip->palette().color(QPalette::WindowText).name(), 12, 600, Qt::AlignCenter);
      return true;
    }
    if (w == myTabs) {
      // Solid / Skin / Sculpt: one grey track, the chosen one a white thumb.
      const QPoint o = p.of(myTabs).topLeft();
      QRectF all;
      for (int i = 0; i < myTabs->count(); ++i) all = all.united(QRectF(myTabs->tabRect(i)));
      p.box(all.translated(o), all.height() / 2, theme::kHover);
      for (int i = 0; i < myTabs->count(); ++i) {
        const QRectF r = QRectF(myTabs->tabRect(i)).translated(o);
        const bool on = i == myTabs->currentIndex();
        if (on) p.box(r.adjusted(3, 3, -3, -3), r.height() / 2, theme::kSurface, theme::kLine);
        p.text(r, myTabs->tabText(i), on ? theme::kText : theme::kTextDim, 12, on ? 600 : 400, Qt::AlignCenter);
      }
      return true;
    }
    if (w->objectName() == "framed") {
      // The view buttons, held together by one outline.
      p.box(p.of(w), 9, QString(), theme::kBorder);
      return false;
    }
    if (auto* b = qobject_cast<BarButton*>(w)) {
      slimButton(b, p, sketching, b == params);
      return true;
    }
    return false;
  }, true);
  new SheetFace(bar, 0, [this, bar](QWidget* w, face::Paint& p) {
    if (w == bar) {
      p.box(QRectF(0, 0, bar->width(), 1), 0, theme::kLine);
      return false;
    }
    if (w == myStatusDot) {
      // The accent for what was done, the error colour for what was refused.
      const QString which = myStatusDot->property("dot").toString();
      if (!which.isEmpty()) p.box(p.of(myStatusDot), 4, which == "error" ? theme::kError : theme::kAccent);
      return true;
    }
    if (w == myClashLamp && myClashLamp) {
      // Parts that run into each other: the error colour, in both modes.
      const QRect at = p.of(myClashLamp);
      p.box(at, 9, myClashLamp->isChecked() ? "#b3261e" : "#fdeceb", "#b3261e");
      p.text(at, myClashLamp->text(), myClashLamp->isChecked() ? "#ffffff" : "#7a1a14", 11, 600, Qt::AlignCenter);
      return true;
    }
    if (w == myPrintLamp) {
      // Amber on its own pale ground, in both light and dark.
      const QRect at = p.of(myPrintLamp);
      p.box(at, 9, myPrintLamp->isChecked() ? "#f2a33a" : "#fff4e0", "#b26a00");
      p.text(at, myPrintLamp->text(), "#16202b", 11, 600, Qt::AlignCenter);
      return true;
    }
    return false;
  }, true);

  cmd::registerAll();
  buildModelBar();
  buildSketchBar();
  buildSurfaceBar();
  buildFormBar();
  buildSpaceBars();
  {
    // File and Edit, on the top strip: the design itself rather than a tool.
    myLeftBar->beginGroup(QString());
    auto* file = new QMenu(this);
    for (const char* n : {"New", "Open"}) if (QAction* a = action(n)) file->addAction(a);
    if (myRecentMenu) file->addMenu(myRecentMenu)->setText("Open Recent");
    file->addSeparator();
    for (const char* n : {"Save", "Save As"}) if (QAction* a = action(n)) file->addAction(a);
    file->addSeparator();
    // (The mesh workspace's own insert, where every other insert is.)
    if (myInsertMenu) if (QAction* a = action("Insert Mesh")) myInsertMenu->addAction(a);
    if (myInsertMenu) file->addMenu(myInsertMenu);
    if (QAction* a = action("Export")) file->addAction(a);
    file->addSeparator();
    for (const char* n : {"Recover Autosave", "New Design from File"}) if (QAction* a = action(n)) file->addAction(a);
    myLeftBar->addMenu("File", "appbar-file", file);
    auto* edit = new QMenu(this);
    for (const char* n : {"Undo", "Redo"}) if (QAction* a = action(n)) edit->addAction(a);
    myLeftBar->addMenu("Edit", "appbar-undo", edit);
    myLeftBar->adjustSize();
  }
  if (BarButton* b = myRightBar->button("Parameters")) b->setOutlined(true);
  for (Toolbar* t : {myModelBar, mySurfaceBar, myFormBar}) t->showPage("Shape");
  mySketchBar->showPage("Draw");
  for (Toolbar* t : {myModelBar, mySketchBar, mySurfaceBar, myFormBar}) t->adjustSize();
  for (const Space& s : mySpaces) {
    // (Its first page of its own: the one after Sketch, which is on every page.)
    const QStringList pages = s.bar->pages();
    for (const QString& p : pages) if (p != "Sketch") { s.bar->showPage(p); break; }
    s.bar->adjustSize();
  }
  myRightBar->adjustSize();
  myBars->setFixedHeight(myModelBar->height());

  // --- the canvas ---------------------------------------------------------
  connect(myViewport, &Viewport::hoverChanged, this, [this](QString what) {
    myHover->setText(what);
    // The step that made what the cursor is on lights up in the timeline.
    if (!mySketch->active() && !myPanel->running() && !myDoc.previewing()) {
      const fc::ElementKey k = myViewport->hoverKey();
      myTimeline->setSelected(myViewport->hasHover() && refs::isCell(k) ? myDoc.makerOf(k) : fc::FeatureId(0));
    }
  });
  connect(myViewport, &Viewport::selectionChanged, this, [this] { onSelectionChanged(); });
  connect(myViewport, &Viewport::planePickCancelled, this, [this] {
    myRedefining = false;
    myViewport->setHint(QString());
    status("Sketch cancelled");
    updateAssist();
  });
  connect(myViewport, &Viewport::planeChosen, this,
          [this](SketchPlane plane, fc::ElementKey face, bool onFace) {
    myViewport->setHint(QString());
    if (myRedefining) {
      myRedefining = false;
      if (!mySketch->redefinePlane(plane, face, onFace)) status("Could not move sketch");
      return;
    }
    // A model face is entered BY KEY, so the sketch follows that face when the
    // model changes rather than floating on a fixed plane.
    const bool ok = onFace ? mySketch->enterOnFace(plane, face) : mySketch->enter(plane);
    if (!ok) status("Could not sketch there");
    myViewport->setFocus();
  });
  connect(myViewport, &Viewport::featureEditRequested, this, [this](fc::FeatureId id) {
    if (!mySketch->active() && !myPanel->running()) editFeature(id);
  });
  connect(myViewport, &Viewport::sketchEditRequested, this, [this](fc::FeatureId id) {
    if (!mySketch->active() && !myPanel->running()) editSketch(id);
  });
  connect(myViewport, &Viewport::contextRequested, this,
          [this](QPoint at) { showContextMenu(at); });
  myViewport->installEventFilter(this);

  connect(myBrowser, &Browser::editSketch, this, [this](fc::FeatureId id) {
    if (!mySketch->active() && !myPanel->running()) editSketch(id);
  });
  connect(myBrowser, &Browser::bodyPicked, this, [this](fc::FeatureId id) {
    if (!myPanel->running() && !mySketch->active()) myViewport->setSelection({refs::body(id)});
  });

  // --- the sketch ---------------------------------------------------------
  // The window FOLLOWS the session's mode rather than setting it, so every way
  // into a sketch -- the toolbar, a double-click, a test -- brings up the same
  // chrome.
  connect(mySketch, &SketchSession::activeChanged, this, [this](bool on) { onSketchActive(on); });
  connect(mySketch, &SketchSession::changed, this, [this] { onSketchChanged(); });
  // A stack of constraints was clicked: a list of them, each with the icon
  // of the button that makes it. The one pointed at lights up what it holds
  // on the sketch; the one chosen is selected (its red x then removes it).
  connect(mySketch, &SketchSession::constraintChoice, this, [this] {
    QTimer::singleShot(0, this, [this] { build::whenIdle(this, [this] {
      auto* sk = mySketch->sketch();
      if (!sk) return;
      QMenu menu(this);
      {
        // Its heading: how many are here.
        auto* head = new QLabel(QString("%1 CONSTRAINTS HERE").arg(mySketch->pendingChoice().size()), &menu);
        head->setStyleSheet(QString("color:%1; font-size:11px; letter-spacing:1px; padding:6px 14px 4px;").arg(theme::kTextDim));
        auto* title = new QWidgetAction(&menu);
        title->setDefaultWidget(head);
        menu.addAction(title);
      }
      for (const auto id : mySketch->pendingChoice()) {
        const auto* c = sk->constraint(id);
        if (!c) continue;
        const QString icon = constraintIconName(int(c->type));
        QAction* a = menu.addAction(icon.isEmpty() ? QIcon() : icons::get(icon, 16), mySketch->describeConstraint(id));
        a->setData(qulonglong(id));
      }
      if (menu.actions().size() < 2) return;
      connect(&menu, &QMenu::hovered, this, [this](QAction* a) {
        mySketch->showConstraint(fc::sketch::ConstraintId(a->data().toULongLong()));
        myViewport->update();
      });
      QAction* got = menu.exec(QCursor::pos());
      mySketch->showConstraint(0);
      if (got && got->data().toULongLong()) {
        mySketch->selectConstraint(fc::sketch::ConstraintId(got->data().toULongLong()));
        status("Constraint selected");
      }
      myViewport->update();
    }); });
  });
  connect(mySketch, &SketchSession::message, this, [this](QString m) {
    if (!m.isEmpty()) status(m);
  });
  connect(mySketch, &SketchSession::textRequested, this,
          [this](double u, double v, fc::sketch::EntityId editing, fc::sketch::EntityId path) {
    auto* sk = mySketch->sketch();
    if (!sk) return;
    // The sketch is the preview: the text is there while the dialog is open,
    // and changes as you type.
    auto apply = [this, sk](fc::sketch::EntityId id, const TextSpec& t) {
      sk->setTextProps(id, t.text.toStdString(), t.font.toStdString(), std::max(0.01, t.height),
                       t.angleDeg * M_PI / 180, t.bold, t.italic);
      if (const auto* e = sk->entity(id)) {
        const auto box = e->textBox;
        sk->setTextLayout(id, t.align, e->textPath, t.flip);
        if (!box.empty()) sk->setTextBox(id, box, t.valign);
      }
      myViewport->update();
    };
    if (!editing) {
      // By its anchor alone: written from the point, as the last one was.
      TextSpec last = mySketch->lastText();
      last.boxed = false;
      last.text = "Text";
      const auto id = mySketch->placeText(u, v, last, path);
      if (!id) return;
      myViewport->update();
      TextSpec t = last;
      if (askText(this, t, [&](const TextSpec& x) { apply(id, x); })) {
        apply(id, t);
        mySketch->setLastText(t);            // the next one is written the same
      } else {
        mySketch->takeBackText();
      }
    } else {
      const TextSpec was = mySketch->textSpecOf(editing);
      TextSpec t = was;
      const bool ok = askText(this, t, [&](const TextSpec& x) { apply(editing, x); });
      apply(editing, was);                 // so the edit is ONE undo step
      if (ok) mySketch->editText(editing, t);
    }
    myViewport->update();
  });
  // The Text tool was given the two corners of a box. The text goes into it
  // at once -- the sketch is the preview -- and the dialog asks what it is to
  // say and where in the box it is to stand.
  connect(mySketch, &SketchSession::textBoxRequested, this,
          [this](double u0, double v0, double u1, double v1, bool ctrl) {
    auto* sk = mySketch->sketch();
    if (!sk) return;
    // Written as the last text was; set in the box where the last boxed one
    // was (the middle, to begin with).
    const TextSpec written = mySketch->lastText();
    TextSpec t = written;
    t.text = "Text";
    t.boxed = true;
    t.angleDeg = 0;
    t.flip = false;
    t.align = mySketch->boxAcross();
    t.valign = mySketch->boxUp();
    const auto id = mySketch->placeTextInBox(u0, v0, u1, v1, t, ctrl);
    if (!id) { status("No size"); return; }
    myViewport->update();
    auto apply = [this, sk, id](const TextSpec& x) {
      sk->setTextProps(id, x.text.toStdString(), x.font.toStdString(), std::max(0.01, x.height), 0, x.bold, x.italic);
      if (const auto* e = sk->entity(id)) {
        const auto box = e->textBox;
        sk->setTextLayout(id, x.align, 0, false);
        if (!box.empty()) sk->setTextBox(id, box, x.valign);
      }
      myViewport->update();
    };
    if (askText(this, t, apply)) {
      apply(t);
      mySketch->setBoxPlace(t.align, t.valign);
      // The font and size carry over to the next text of either kind; which
      // side of its anchor a text with no box is written from does not change.
      TextSpec keep = t;
      keep.boxed = false;
      keep.align = written.align;
      keep.angleDeg = written.angleDeg;
      keep.flip = written.flip;
      mySketch->setLastText(keep);
    } else {
      mySketch->takeBackText();
    }
    myViewport->update();
    onSketchChanged();
  });

  // --- the command panel ---------------------------------------------------
  connect(myPanel, &CommandPanel::changed, this, [this] {
    myViewport->update();
    updateAssist();
    // A choice that brings rows with it (an end that goes to a face: the
    // face, and an offset) makes the card taller.
    if (myPanel->running() && myPanel->wantedHeight() != myPanel->height()) placeFloating();
    // A step in the middle being changed: what the later steps come to follows.
    if (prefs().laterStepsFaint && myPanel->running()) refreshViews();
    // The guards are looked at as the preview has the model: one that would
    // break is seen to before OK.
    if (!myGuards.empty()) updateGuards();
  });
  connect(myPanel, &CommandPanel::finished, this, [this](bool committed, QString what) {
    armCommand(nullptr);
    myViewport->setAccepts(mySelectionFilter);
    if (committed) {
      // A sketch a feature now consumes steps out of the way, as in Fusion.
      // It is still in the timeline and can be shown again.
      putAwayUsedSketches();
      status(what + " done");
      {
        // A mesh step says what it came to instead: "2 holes filled",
        // "1,204 faces". The step is the one that was being changed, or the
        // newest there is.
        const fc::Feature* step = myDoc.feature(myPanel->closedOn());
        if (!myPanel->closedOn())
          for (const auto& f : myDoc.features()) if (!step || f.id > step->id) step = &f;
        QString said;
        if (step && step->kind == fc::FeatureKind::Mesh) {
          for (const auto& [id, part] : myDoc.body().meshes())
            if (part.saidBy == step->id && said.isEmpty()) said = QString::fromStdString(part.said);
          // Turned into an exact body, the mesh may be gone: the body speaks.
          if (said.isEmpty())
            for (const auto& b : myDoc.bodies())
              if (b.id == step->id && !b.mesh) {
                int faces = 0;
                for (TopExp_Explorer x(b.shape, TopAbs_FACE); x.More(); x.Next()) ++faces;
                said = QString("%1, %2 face%3").arg(b.solid ? "Solid" : "Surface").arg(faces).arg(faces == 1 ? "" : "s");
              }
        } else if (step && step->sketch && step->props.count("cmd") && step->props.at("cmd") == "mesh.section") {
          int n = 0;
          for (const auto& e : step->sketch->entities()) n += e.type != fc::sketch::GeomType::Point ? 1 : 0;
          said = QString("%1 curve%2").arg(n).arg(n == 1 ? "" : "s");
        }
        if (!said.isEmpty()) status(said);
      }
      myFreshSelection = false;
      showDone(what);
      // (After this handler: the move is a change of its own.)
      QTimer::singleShot(0, this, [this] { build::whenIdle(this, [this] { keepMirrorLast(); }); });
    } else {
      status(what);
    }
    refreshAll();
    myViewport->setFocus();
  });

  // --- the timeline --------------------------------------------------------
  connect(myTimeline, &Timeline::markerMoved, this, [this](std::size_t pos) {
    if (mySketch->active() || myPanel->running()) return;
    const std::size_t n = myDoc.features().size();
    const std::size_t want = pos >= n ? 0 : pos;       // 0 means "the end"
    if (want == myDoc.marker()) return;
    applyAndRefresh(want ? QString("Rolled back to feature %1 of %2").arg(pos).arg(n)
                         : QString("Rolled to the end"),
                    [this, want] { myDoc.setMarker(want); });
  });
  connect(myTimeline, &Timeline::featureEditRequested, this, [this](fc::FeatureId id) {
    if (!mySketch->active() && !myPanel->running()) editFeature(id);
  });
  connect(myTimeline, &Timeline::featureActivated, this, [this](fc::FeatureId id) {
    if (const fc::Feature* f = myDoc.feature(id))
      status(QString("%1")
                 .arg(QString::fromStdString(f->name)));
  });
  connect(myTimeline, &Timeline::featureMenuRequested, this,
          [this](fc::FeatureId id, QPoint at) { showFeatureMenu(id, at); });
  connect(myTimeline, &Timeline::groupMenuRequested, this, [this](int g, QPoint at) { showGroupMenu(g, at); });
  connect(myTimeline, &Timeline::groupToggled, this, [this](int g) { toggleGroup(g); });
  // Groups are made and changed by dragging in the lane under the steps.
  connect(myTimeline, &Timeline::groupRequested, this, [this](fc::FeatureId a, fc::FeatureId b) { setGroupRange(-1, a, b); });
  connect(myTimeline, &Timeline::groupRangeChanged, this,
          [this](int g, fc::FeatureId a, fc::FeatureId b) { setGroupRange(g, a, b); });
  connect(myTimeline, &Timeline::groupRemoveRequested, this, [this](int g) {
    auto gs = Timeline::groupsOf(myDoc);
    if (g < 0 || g >= int(gs.size())) return;
    gs.erase(gs.begin() + g);
    applyAndRefresh("Ungrouped", [&] { Timeline::setGroups(myDoc, gs); });
  });
  connect(myTimeline, &Timeline::groupRenameRequested, this, [this](int g) {
    auto gs = Timeline::groupsOf(myDoc);
    if (g < 0 || g >= int(gs.size())) return;
    bool ok = false;
    const QString n = QInputDialog::getText(this, "Group", "Name:", QLineEdit::Normal, gs[std::size_t(g)].name, &ok);
    if (!ok || n.trimmed().isEmpty()) return;
    gs[std::size_t(g)].name = n.trimmed();
    applyAndRefresh("Renamed group", [&] { Timeline::setGroups(myDoc, gs); });
  });
  connect(myTimeline, &Timeline::featureReordered, this, [this](fc::FeatureId id, std::size_t to) {
    if (mySketch->active() || myPanel->running()) return;
    const fc::Feature* f = myDoc.feature(id);
    const QString name = f ? QString::fromStdString(f->name) : QString("feature");
    std::string why;
    bool moved = true;
    applyAndRefresh("Moved " + name, [&] { moved = myDoc.moveFeature(id, to, &why); });
    if (!moved && !why.empty()) status(QString::fromStdString(why) + ".");
  });

  // --- the helping cards ---------------------------------------------------
  myMoreAct = new QAction("More", this);
  if (icons::has("More")) myMoreAct->setIcon(icons::get("More", 32));
  connect(myMoreAct, &QAction::triggered, this, [this] { showContextMenu(QCursor::pos()); });
  makeAction("Find Command", "", [this] { openCommandSearch(); }, "Type a few letters of any command   Space");
  myStepTimer = new QTimer(this);
  myStepTimer->setSingleShot(true);
  connect(myStepTimer, &QTimer::timeout, this, [this] {
    // (The card is read off the step: not while the design is being rebuilt.)
    if (build::busy()) { myStepTimer->start(60); return; }
    if (QApplication::mouseButtons() == Qt::NoButton) showStepCard(myStepWanted);
  });
  connect(myTimeline, &Timeline::featureHovered, this, [this](fc::FeatureId id, QRect box) {
    glowStep(id);
    if (!id || mySketch->active() || myPanel->running()) {
      myStepTimer->stop();
      myStepWanted = 0;
      myStep->leaveSoon();
      return;
    }
    myStepWanted = id;
    myStepBox = box;
    myStep->stay();
    // Slowly the first time, so scrubbing along the steps brings nothing up;
    // at once from one step to the next when a card is already showing.
    myStepTimer->start(myStep->isVisible() ? 60 : 380);
  });
  connect(myStep, &StepCard::edit, this, [this](std::uint64_t id) {
    if (!mySketch->active() && !myPanel->running()) editFeature(fc::FeatureId(id));
  });
  connect(myStep, &StepCard::rollHere, this, [this](std::uint64_t id) {
    const fc::Feature* f = myDoc.feature(fc::FeatureId(id));
    if (!f || mySketch->active() || myPanel->running()) return;
    const std::size_t at = myDoc.indexOf(f->id) + 1;
    applyAndRefresh("Rolled back to " + QString::fromStdString(f->name), [this, at] {
      myDoc.setMarker(at >= myDoc.features().size() ? 0 : at);
    });
  });
  connect(myStep, &StepCard::toggle, this, [this](std::uint64_t id) {
    const fc::Feature* f = myDoc.feature(fc::FeatureId(id));
    if (!f || mySketch->active() || myPanel->running()) return;
    const bool now = !f->suppressed;
    const fc::FeatureId fid = f->id;
    applyAndRefresh(QString(now ? "Turned off " : "Turned on ") + QString::fromStdString(f->name), [this, fid, now] {
      if (fc::Feature* g = myDoc.feature(fid)) g->suppressed = now;
    });
  });
  // After a command: its name, and the two things most often wanted next.
  myEditLastAct = new QAction("Edit", this);
  if (icons::has("Sketch Dimension")) myEditLastAct->setIcon(icons::get("Sketch Dimension", 32));
  connect(myEditLastAct, &QAction::triggered, this, [this] {
    myDone->hide();
    if (!myDoc.features().empty() && !mySketch->active() && !myPanel->running()) editFeature(myDoc.features().back().id);
  });
  myDoneTimer = new QTimer(this);
  myDoneTimer->setSingleShot(true);
  myDoneTimer->setInterval(5000);
  connect(myDoneTimer, &QTimer::timeout, this, [this] { if (myDone->underMouse()) myDoneTimer->start(); else myDone->hide(); });
  myGhostTimer = new QTimer(this);
  myGhostTimer->setSingleShot(true);
  myGhostTimer->setInterval(2000);
  connect(myGhostTimer, &QTimer::timeout, this, [this] {
    if (build::busy()) { myGhostTimer->start(); return; }
    if (!myPanel->running()) { myViewport->setGhost(TopoDS_Shape()); myViewport->update(); }
  });
  connect(myViewport, &Viewport::handleDragged, this, [this](int, double v, bool done) { onPullDragged(v, done); });
  myPanel->setLinkSource([this](const fc::ElementKey& k) { return linkFor(k); });
  makeAction("Copy Step", "Ctrl+C", [this] { copyStep(); }, "Copy the step pointed at");
  makeAction("Paste Step", "Ctrl+V", [this] { pasteStep(); }, "Make the copied step again on what is selected");
  makeAction("Mirror about YZ", "", [this] { setMirror(1); }, "Keep the design mirrored left to right");
  makeAction("Mirror about XZ", "", [this] { setMirror(2); }, "Keep the design mirrored front to back");
  makeAction("Mirror about XY", "", [this] { setMirror(3); }, "Keep the design mirrored top to bottom");
  makeAction("Mirror Off", "", [this] { setMirror(0); }, "Stop mirroring new steps");
  // The switch itself, on the canvas while it is on: a click turns it off.
  myMirrorPill = new QPushButton(myViewport);
  myMirrorPill->setCursor(Qt::PointingHandCursor);
  myMirrorPill->setFocusPolicy(Qt::NoFocus);
  myMirrorPill->setToolTip("The design is kept mirrored. Click to stop.");
  theme::sheet(myMirrorPill, [] {
    return QString("QPushButton { background:%1; color:%2; border:2px solid %3; border-radius:14px; padding:4px 12px;"
                   " font-weight:600; font-size:12px; }").arg(theme::kActive, theme::kText, theme::kAccent);
  });
  // Drawn with Qt Quick, by a face that lies over it (Qml.hpp): it is on, so
  // a pale accent wash inside an accent outline.
  new SheetFace(myMirrorPill, 14, [this](QWidget*, face::Paint& p) {
    p.sheet["fill"] = QString(theme::kActive);
    p.sheet["line"] = QString(theme::kAccent);
    p.sheet["lineWidth"] = 2;
    p.text(p.of(myMirrorPill), myMirrorPill->text(), theme::kText, 12, 600, Qt::AlignCenter);
    return true;
  });
  myMirrorPill->hide();
  connect(myMirrorPill, &QPushButton::clicked, this, [this] { setMirror(0); });
  connect(myTimeline, &Timeline::playRequested, this, [this] { playBuild(); });
  makeAction("Play Build", "", [this] { playBuild(); }, "Watch the part being built, step by step");
  makeAction("Repeat Last", "", [this] { repeatLast(); }, "The last command again, on what is selected   Enter");
  connect(mySearch, &CommandSearch::closed, this, [this] { myViewport->setFocus(); });
  // A line that carries values with the command is read here, and run here.
  buildViews();
  buildGuards();
  buildFits();
  mySearch->setReader([this](const QString& text) { return readLine(text); });
  mySearch->setFinder([this](const QString& text) { return findLine(text); });
  connect(mySearch, &CommandSearch::lineEntered, this, [this](const QString& text) { runLine(text); });
  connect(mySearch, &CommandSearch::pinRequested, this, [this](QAction* a, QPoint at) {
    for (std::size_t i = 0; i < myBarPages.size(); ++i)
      if (myBarPages[i].all.contains(a)) { pinMenu(i, a, at); return; }
    status(a->text() + " cannot be pinned");
  });
  connect(myFree, &FreeCard::pointedAt, this, [this](std::uint64_t id) {
    if (mySketch->active()) { mySketch->pointAt(id); myViewport->update(); }
  });
  connect(myFree, &FreeCard::picked, this, [this](std::uint64_t id) {
    if (!mySketch->active()) return;
    if (mySketch->tool() != SketchTool::Select) setSketchTool(SketchTool::Select);
    mySketch->selectOnly(id);
    myViewport->update();
  });
  connect(myFree, &FreeCard::resized, this, [this] { placeFloating(); });
  // A constraint in the list lights what it holds; a click picks it, as a
  // click on its marker does; the x takes it away.
  connect(myConCard, &GuardCard::pointedAt, this, [this](int row) {
    if (!mySketch->active()) return;
    mySketch->showConstraint(row >= 0 && row < int(myConRows.size()) ? myConRows[std::size_t(row)] : 0);
    myViewport->update();
  });
  connect(myConCard, &GuardCard::picked, this, [this](int row) {
    if (!mySketch->active() || row < 0 || row >= int(myConRows.size())) return;
    const auto id = myConRows[std::size_t(row)];
    mySketch->showConstraint(0);
    mySketch->clearSelection();
    mySketch->selectConstraint(id);
    myViewport->setFocus();
    myViewport->update();
  });
  connect(myConCard, &GuardCard::removed, this, [this](int row) {
    if (!mySketch->active() || row < 0 || row >= int(myConRows.size())) return;
    mySketch->deleteConstraint(myConRows[std::size_t(row)]);
    myViewport->setFocus();
    myViewport->update();
  });
  connect(myConPill, &ActionPill::pointedAt, this, [this](int i) {
    if (!mySketch->active() || !mySketch->conflict().on()) return;
    mySketch->showConstraint(i >= 0 && i < int(myReplaceFor.size()) ? myReplaceFor[std::size_t(i)] : 0);
    myViewport->update();
  });

  prefs().load();
  setUpBarPages();
  applySavedShortcuts(this, myActions);
  {
    // A new design takes the preferred unit.
    const QString u = prefs().defaultUnits;
    if (u != "mm") { myDoc.setProp("units", u.toStdString()); myDoc.recompute(); }
  }
  applyPrefs();

  myAutosave = new QTimer(this);
  myAutosave->setInterval(30 * 1000);
  connect(myAutosave, &QTimer::timeout, this, [this] {
    const int every = prefs().autosaveMinutes;
    if (every <= 0) return;
    // (Not while the design is being rebuilt: it is tried again at the next
    // turn of this timer, half a minute on.)
    if (build::busy()) return;
    if (QDateTime::currentMSecsSinceEpoch() - myAutosavedAt < qint64(every) * 60 * 1000) return;
    autosaveNow();
  });
  myAutosave->start();
  myAutosavedAt = QDateTime::currentMSecsSinceEpoch();
  mySavedMark = designMark();

  refreshAll();
  onSketchActive(false);
  // From here on a rebuild that is expected to be slow runs on a worker, and
  // the window is kept alive while it does (Build.hpp). A click or a key it
  // has to swallow meanwhile is answered in the status line.
  myBuild = new BuildRunner(myDoc, myViewport, myTimeline, this);
  myBuild->setEnabled(prefs().backgroundBuild);
  connect(myBuild, &BuildRunner::held, this, [this] {
    if (myStatusBuilding) return;
    myStatusBuilding = true;
    myStatusBeforeBuild = statusText();
    status("Building");
  });
  connect(myBuild, &BuildRunner::finished, this, [this] {
    if (!myStatusBuilding) return;
    myStatusBuilding = false;
    if (statusText() == "Building") status(myStatusBeforeBuild);
  });
  // The sketch's state in the status line is written in a colour that says
  // how it stands (onSketchChanged()): said again when the mode changes.
  theme::follow(myChip, [this] { if (mySketch->active()) onSketchChanged(); });
  status("Ready");
  {
    // Something autosaved and never cleaned up is a design that did not get
    // closed properly. Say so, once; Recover opens it.
    QDir dir(QFileInfo(autosavePath()).absolutePath());
    const auto left = dir.entryInfoList({"*.fcad"}, QDir::Files, QDir::Time);
    if (!left.isEmpty() && qEnvironmentVariable("FACECAD_PREFS").isEmpty())
      status(QString("Autosave from %1 available")
                 .arg(left.front().lastModified().toString("ddd hh:mm")));
  }
}

// ------------------------------------------------------------------ insert

bool MainWindow::insertModel(const QString& path) {
  if (mySketch->active() || myPanel->running()) { status("Finish first"); return false; }
  if (path.endsWith(".fcad", Qt::CaseInsensitive)) {
    // Another design: what it builds comes in, as a body of this one. The
    // geometry is copied, so the other file can move or change.
    fc::Document other;
    if (!fc::loadDocument(path.toStdString(), other)) { status("Could not open"); return false; }
    other.recompute();
    if (other.body().isNull()) { status("Nothing to insert"); return false; }
    const std::string brep = fc::shapeToText(other.body().shape());
    applyAndRefresh("Insert " + QFileInfo(path).fileName(), [&] { myDoc.addImport(brep, path.toStdString()); });
    myViewport->fitAll();
    status(QString("Inserted %1").arg(QFileInfo(path).fileName()));
    return true;
  }
  TopoDS_Shape shape;
  const fc::ImportReport r = fc::readHealed(path.toStdString(), shape);
  if (!r.ok) { status("Could not read: " + QString::fromStdString(r.error)); return false; }
  const std::string brep = fc::shapeToText(shape);
  applyAndRefresh("Insert " + QFileInfo(path).fileName(),
                  [&] { myDoc.addImport(brep, path.toStdString()); });
  myViewport->fitAll();
  QStringList held;
  if (r.solids) held << QString("%1 solid%2").arg(r.solids).arg(r.solids == 1 ? "" : "s");
  if (r.surfaces) held << QString("%1 surface%2").arg(r.surfaces).arg(r.surfaces == 1 ? "" : "s");
  status(QString("Inserted %1: %2%3").arg(QFileInfo(path).fileName(), held.join(" and "),
             r.healed ? QString(", %1 repaired").arg(r.healed) : QString()));
  return true;
}

bool MainWindow::insertMesh(const QString& given) {
  if (mySketch->active() || myPanel->running()) { status("Finish first"); return false; }
  const cmd::Def* d = cmd::Registry::instance().find("mesh.insert");
  if (!d) return false;
  QString path = given;
  if (path.isEmpty())
    path = QFileDialog::getOpenFileName(this, "Insert Mesh", QString(), "Meshes (*.stl *.obj *.ply *.3mf *.off)", nullptr,
                                        QFileDialog::DontUseNativeDialog);
  if (path.isEmpty()) return false;
  closeAppearance();
  myPanel->start(*d);
  myPanel->setText("file", path);
  armCommand(myPanel->running() ? action(d->name) : nullptr);
  return myPanel->running();
}

QString MainWindow::meshFacts(fc::FeatureId body) const {
  const auto found = myDoc.body().meshes().find(body);
  if (found == myDoc.body().meshes().end() || !found->second.mesh) return QString();
  const fc::mesh::Measure m = fc::mesh::measure(*found->second.mesh);
  QString name;
  for (const auto& b : myDoc.bodies()) if (b.id == body) name = QString::fromStdString(b.name);
  QStringList facts{name,
                    QString::fromStdString(fc::countText(m.triangles)) + (m.triangles == 1 ? " face" : " faces"),
                    QString::fromStdString(fc::countText(m.vertices)) + (m.vertices == 1 ? " point" : " points")};
  if (m.groups > 1) facts << QString("%1 groups").arg(m.groups);
  if (m.pieces > 1) facts << QString("%1 pieces").arg(m.pieces);
  facts << "Area " + units::area(m.area);
  // A volume means something only where the mesh closes.
  if (m.closed) facts << "Volume " + units::volume(std::fabs(m.volume));
  facts << (m.closed ? (m.volume < 0 ? "Inside out" : "Closed") : QString("Not closed"));
  return facts.join(QString::fromUtf8("  ·  "));
}

bool MainWindow::exportTo(const QString& path, bool text) {
  const std::string f = path.toStdString();
  const QString ext = QFileInfo(path).suffix().toLower();
  const fc::Body& b = myDoc.body();
  namespace fm = fc::mesh;
  const fm::Format kind = ext == "stl" ? (text ? fm::Format::STLText : fm::Format::STL)
                        : ext == "ply" ? (text ? fm::Format::PLYText : fm::Format::PLY)
                        : ext == "obj" ? fm::Format::OBJ : ext == "3mf" ? fm::Format::ThreeMF
                        : ext == "off" ? fm::Format::OFF : ext == "glb" ? fm::Format::GLB
                        : (ext == "usda" || ext == "usd") ? fm::Format::USDA : fm::Format::Unknown;
  if (kind == fm::Format::Unknown) {
    // An exact format: the exact bodies, which is all it can hold.
    if (b.isNull()) return false;
    return ext == "brep" ? fc::exportBREP(f, b) : (ext == "iges" || ext == "igs") ? fc::exportIGES(f, b) : fc::exportSTEP(f, b);
  }
  // A design of exact bodies alone goes out the way it always has.
  const bool own = kind == fm::Format::STL || kind == fm::Format::OBJ || kind == fm::Format::ThreeMF;
  if (b.meshes().empty() && own) return ext == "stl" ? fc::exportSTL(f, b) : ext == "obj" ? fc::exportOBJ(f, b) : fc::export3MF(f, b);
  // Otherwise as one mesh: the mesh bodies as they are, and the exact ones
  // as triangles.
  std::vector<fm::TriMesh> parts;
  if (!b.isNull()) {
    fm::TriMesh exact = fm::fromShape(BRepBuilderAPI_Copy(b.shape(), Standard_False, Standard_False).Shape(), 0.05, 0.35);
    if (!exact.empty()) parts.push_back(std::move(exact));
  }
  for (const auto& [id, part] : b.meshes()) if (part.mesh) parts.push_back(*part.mesh);
  if (parts.empty()) return false;
  return fm::writeFile(f, parts.size() == 1 ? parts.front() : fm::join(parts), kind);
}

bool MainWindow::insertDrawing(const QString& path) {
  if (myPanel->running()) myPanel->cancel();
  if (!mySketch->active()) mySketch->enter(SketchPlane());
  if (!mySketch->active()) return false;
  const bool svg = path.endsWith(".svg", Qt::CaseInsensitive);
  const fc::DrawingImport r = mySketch->insertDrawing([&](fc::sketch::Sketch& s) {
    return svg ? importSVG(s, path) : fc::importDXF(s, path.toStdString());
  });
  if (!r.ok) { status("Could not insert: " + QString::fromStdString(r.error)); return false; }
  myViewport->update();
  return true;
}

bool MainWindow::insertCanvas(const CanvasSpec* given) {
  if (mySketch->active() || myPanel->running()) { status("Finish first"); return false; }
  CanvasSpec spec;
  if (given) spec = *given;
  else if (!askCanvas(this, spec, true)) return false;
  const std::string b64 = spec.png.toBase64().toStdString();
  applyAndRefresh("Canvas", [&] {
    myDoc.addCanvas(b64, spec.aspect, spec.plane, spec.x, spec.y, spec.width,
                    spec.angleDeg * M_PI / 180, spec.opacity);
  });
  return true;
}

bool MainWindow::editCanvas(fc::FeatureId id, bool calibrate) {
  const fc::Feature* f = myDoc.feature(id);
  if (!f || f->kind != fc::FeatureKind::Canvas) return false;
  CanvasSpec spec;
  if (auto it = f->props.find("image"); it != f->props.end())
    spec.png = QByteArray::fromBase64(QByteArray::fromStdString(it->second));
  spec.aspect = f->p("aspect", 1);
  spec.plane = int(f->p("plane"));
  spec.x = f->p("x"); spec.y = f->p("y"); spec.width = f->p("w");
  spec.angleDeg = f->p("angle") * 180 / M_PI;
  spec.opacity = f->p("opacity", 0.5);
  if (!askCanvas(this, spec, false, calibrate)) return false;
  const std::string b64 = spec.png.toBase64().toStdString();
  applyAndRefresh("Edit " + QString::fromStdString(f->name), [&] {
    fc::Feature* g = myDoc.feature(id);
    g->props["image"] = b64;
    g->setP("aspect", spec.aspect); g->setP("plane", spec.plane);
    g->setP("x", spec.x); g->setP("y", spec.y); g->setP("w", spec.width);
    g->setP("angle", spec.angleDeg * M_PI / 180); g->setP("opacity", spec.opacity);
  });
  return true;
}

// ------------------------------------------------------------- timeline groups

void MainWindow::makeGroup(fc::FeatureId first, fc::FeatureId last, const QString& givenName) {
  QString name = givenName;
  if (name.isEmpty()) {
    bool ok = false;
    name = QInputDialog::getText(this, "Group", "Name:", QLineEdit::Normal,
                                 QString("Group%1").arg(Timeline::groupsOf(myDoc).size() + 1), &ok);
    if (!ok || name.trimmed().isEmpty()) return;
  }
  auto groups = Timeline::groupsOf(myDoc);
  // A group may not cross another's edge.
  const std::size_t a = myDoc.indexOf(first), b = myDoc.indexOf(last);
  for (const auto& g : groups) {
    const std::size_t ga = myDoc.indexOf(g.first), gb = myDoc.indexOf(g.last);
    if ((a < ga && b >= ga && b < gb) || (a > ga && a <= gb && b > gb)) { status("Groups cannot overlap"); return; }
  }
  groups.push_back({first, last, true, name.trimmed()});
  applyAndRefresh("Group " + name.trimmed(), [&] { Timeline::setGroups(myDoc, groups); });
}

// A group drawn in the timeline's lane (index -1), or one whose bar was
// dragged to run from `first` to `last`. Open, so what is in it stays in
// sight; it may sit inside another group or hold one, but not cut across one.
bool MainWindow::setGroupRange(int index, fc::FeatureId first, fc::FeatureId last) {
  auto groups = Timeline::groupsOf(myDoc);
  if (index >= int(groups.size())) return false;
  const std::size_t a = myDoc.indexOf(first), b = myDoc.indexOf(last);
  if (a >= myDoc.features().size() || b < a) return false;
  for (int g = 0; g < int(groups.size()); ++g) {
    if (g == index) continue;
    const std::size_t ga = myDoc.indexOf(groups[std::size_t(g)].first), gb = myDoc.indexOf(groups[std::size_t(g)].last);
    const bool apart = b < ga || a > gb, inside = a >= ga && b <= gb, around = a <= ga && b >= gb;
    if (!apart && !inside && !around) { status("Groups cannot cross"); return false; }
  }
  if (index < 0) {
    int n = int(groups.size()) + 1;
    auto taken = [&](const QString& name) { for (const auto& g : groups) if (g.name == name) return true; return false; };
    while (taken(QString("Group%1").arg(n))) ++n;
    groups.push_back({first, last, false, QString("Group%1").arg(n)});
    applyAndRefresh("Grouped", [&] { Timeline::setGroups(myDoc, groups); });
  } else {
    groups[std::size_t(index)].first = first;
    groups[std::size_t(index)].last = last;
    applyAndRefresh("Group changed", [&] { Timeline::setGroups(myDoc, groups); });
  }
  return true;
}

void MainWindow::showGroupMenu(int index, const QPoint& globalPos) {
  auto groups = Timeline::groupsOf(myDoc);
  if (index < 0 || index >= int(groups.size())) return;
  QMenu menu(this);
  menu.addAction(groups[std::size_t(index)].collapsed ? "Expand Group" : "Collapse Group", this, [this, index] { toggleGroup(index); });
  menu.addAction("Rename Group...", this, [this, index] {
    auto gs = Timeline::groupsOf(myDoc);
    bool ok = false;
    const QString n = QInputDialog::getText(this, "Rename Group", "Name:", QLineEdit::Normal, gs[std::size_t(index)].name, &ok);
    if (!ok || n.trimmed().isEmpty()) return;
    gs[std::size_t(index)].name = n.trimmed();
    applyAndRefresh("Renamed group", [&] { Timeline::setGroups(myDoc, gs); });
  });
  menu.addAction("Ungroup", this, [this, index] {
    auto gs = Timeline::groupsOf(myDoc);
    gs.erase(gs.begin() + index);
    applyAndRefresh("Ungrouped", [&] { Timeline::setGroups(myDoc, gs); });
  });
  menu.exec(globalPos);
}

void MainWindow::toggleGroup(int index) {
  auto gs = Timeline::groupsOf(myDoc);
  if (index < 0 || index >= int(gs.size())) return;
  gs[std::size_t(index)].collapsed = !gs[std::size_t(index)].collapsed;
  // A view choice, not an edit: no undo step for it.
  Timeline::setGroups(myDoc, gs);
  myTimeline->refresh();
}

// ------------------------------------------------------------- model selection

void MainWindow::setSelectionFilter(cmd::Accepts mask) {
  mySelectionFilter = mask;
  // Kept for when the canvas is free again: a command, or the Appearance
  // card, has its own say over what the cursor finds while it is up.
  if (!myPanel->running() && !(myAppearance && myAppearance->isOpen())) myViewport->setAccepts(mask);
}

void MainWindow::selectAllBodies() {
  std::vector<fc::ElementKey> keys;
  for (const auto& b : myDoc.bodies()) if (myViewport->bodyVisible(b.id)) keys.push_back(refs::body(b.id));
  myViewport->setSelection(keys);
}

void MainWindow::invertBodySelection() {
  std::vector<fc::FeatureId> chosen = selectedBodies();
  if (myViewport->selectionKeys().empty()) chosen.clear();
  std::vector<fc::ElementKey> keys;
  for (const auto& b : myDoc.bodies())
    if (std::find(chosen.begin(), chosen.end(), b.id) == chosen.end()) keys.push_back(refs::body(b.id));
  myViewport->setSelection(keys);
}

int MainWindow::selectFaces(int how) {
  const fc::Body& body = myDoc.body();
  if (body.isNull()) return 0;
  std::vector<TopoDS_Face> picked;
  for (const auto& k : myViewport->selectionKeys()) {
    if (!refs::isCell(k) || k.kind != fc::Kind::Face) continue;
    const fc::Resolved r = body.resolve(k);
    if (r.conf == fc::Confidence::Lost || r.shapes.empty()) continue;
    picked.push_back(TopoDS::Face(r.one()));
  }
  if (picked.empty() || (how == 2 && picked.size() < 2)) {
    status(how == 2 ? "Pick boundary, then seed" : "Select a face first");
    return 0;
  }
  TopTools_IndexedDataMapOfShapeListOfShape ef;
  TopExp::MapShapesAndAncestors(body.shape(), TopAbs_EDGE, TopAbs_FACE, ef);
  // Whether two faces meet smoothly along an edge: their normals at its middle.
  auto smooth = [](const TopoDS_Edge& e, const TopoDS_Face& a, const TopoDS_Face& b) {
    try {
      gp_Vec n[2];
      const TopoDS_Face fs[2] = {a, b};
      for (int i = 0; i < 2; ++i) {
        BRepAdaptor_Curve2d c(e, fs[i]);
        const gp_Pnt2d uv = c.Value(0.5 * (c.FirstParameter() + c.LastParameter()));
        gp_Pnt p;
        BRepGProp_Face(fs[i]).Normal(uv.X(), uv.Y(), p, n[i]);
        if (n[i].Magnitude() < 1e-12) return false;
      }
      return n[0].Normalized().Dot(n[1].Normalized()) > std::cos(1.0 * M_PI / 180);
    } catch (const Standard_Failure&) { return false; }
  };
  auto in = [](const std::vector<TopoDS_Face>& v, const TopoDS_Shape& f) {
    for (const auto& g : v) if (g.IsSame(f)) return true;
    return false;
  };
  std::vector<TopoDS_Face> out;
  std::vector<TopoDS_Face> stop;
  std::vector<TopoDS_Face> todo;
  if (how == 2) {
    stop.assign(picked.begin(), picked.end() - 1);
    todo = {picked.back()};
  } else {
    todo = picked;
  }
  for (const auto& f : todo) out.push_back(f);
  while (!todo.empty()) {
    const TopoDS_Face f = todo.back();
    todo.pop_back();
    for (TopExp_Explorer x(f, TopAbs_EDGE); x.More(); x.Next()) {
      const int i = ef.FindIndex(x.Current());
      if (!i) continue;
      for (TopTools_ListOfShape::Iterator it(ef(i)); it.More(); it.Next()) {
        const TopoDS_Face g = TopoDS::Face(it.Value());
        if (g.IsSame(f) || in(out, g) || in(stop, g)) continue;
        if (how == 0 && !smooth(TopoDS::Edge(x.Current()), f, g)) continue;
        out.push_back(g);
        if (how != 1) todo.push_back(g);       // adjacent: one ring only
      }
    }
  }
  std::vector<fc::ElementKey> keys;
  for (const auto& f : out) {
    fc::ElementKey k;
    if (body.keyOf(f, k)) keys.push_back(k);
  }
  myViewport->setSelection(keys);
  status(QString("%1 faces").arg(keys.size()));
  return int(keys.size());
}

bool MainWindow::createSelectionSet(const QString& name) {
  const auto keys = myViewport->selectionKeys();
  if (keys.empty() || name.trimmed().isEmpty()) { status("Select something first"); return false; }
  myDoc.setProp("selset." + name.trimmed().toStdString(), fc::encodeKeys(keys));
  status(QString("Set %1 · %2").arg(name.trimmed()).arg(keys.size()));
  return true;
}

int MainWindow::activateSelectionSet(const QString& name) {
  const std::string text = myDoc.prop("selset." + name.toStdString());
  if (text.empty()) return 0;
  // Only what still exists: a face a later edit removed is skipped.
  std::vector<fc::ElementKey> keys;
  for (const auto& k : fc::decodeKeys(text)) {
    if (refs::isCell(k)) {
      const fc::Resolved r = myDoc.body().resolve(k);
      if (r.conf == fc::Confidence::Lost || r.shapes.empty()) continue;
    }
    keys.push_back(k);
  }
  myViewport->setSelection(keys);
  status(QString("Set %1 · %2").arg(name).arg(keys.size()));
  return int(keys.size());
}

QStringList MainWindow::selectionSets() const {
  QStringList out;
  for (const auto& [k, v] : myDoc.props())
    if (k.rfind("selset.", 0) == 0 && !v.empty()) out << QString::fromStdString(k.substr(7));
  return out;
}

int MainWindow::selectBodiesByName(const QString& pattern) {
  const QRegularExpression re(QRegularExpression::wildcardToRegularExpression(pattern.trimmed()),
                              QRegularExpression::CaseInsensitiveOption);
  std::vector<fc::ElementKey> keys;
  for (const auto& b : myDoc.bodies())
    if (myViewport->bodyVisible(b.id) && re.match(QString::fromStdString(b.name)).hasMatch()) keys.push_back(refs::body(b.id));
  myViewport->setSelection(keys);
  status(QString("%1 bodies").arg(keys.size()));
  return int(keys.size());
}

void MainWindow::createBaseFeature(bool ask) {
  if (myDoc.body().isNull()) { status("No model"); return; }
  if (ask && QMessageBox::question(this, "Create Base Feature",
          "Fold the whole history into one base feature? Ctrl+Z brings the history back.") != QMessageBox::Yes) return;
  const std::string brep = fc::shapeToText(myDoc.body().shape());
  std::vector<fc::FeatureId> all;
  for (const auto& f : myDoc.features()) all.push_back(f.id);
  applyAndRefresh("Create Base Feature", [&] {
    for (auto it = all.rbegin(); it != all.rend(); ++it) myDoc.removeFeature(*it, true);
    myDoc.addImport(brep, "Base");
  });
}

void MainWindow::selectBodiesUpTo(double size) {
  std::vector<fc::ElementKey> keys;
  for (const auto& b : myDoc.bodies()) {
    Bnd_Box bb;
    BRepBndLib::Add(b.shape, bb);
    if (bb.IsVoid()) continue;
    double x0, y0, z0, x1, y1, z1;
    bb.Get(x0, y0, z0, x1, y1, z1);
    if (std::max({x1 - x0, y1 - y0, z1 - z0}) <= size + 1e-9) keys.push_back(refs::body(b.id));
  }
  myViewport->setSelection(keys);
  status(QString("%1 bod%2").arg(keys.size()).arg(keys.size() == 1 ? "y" : "ies"));
}

void MainWindow::isolateSelection(bool on) {
  if (!on) {
    for (const auto& b : myDoc.bodies()) myViewport->setBodyVisible(b.id, true);
    myIsolated = false;
    status("All shown");
    return;
  }
  const auto keep = selectedBodies();
  if (myViewport->selectionKeys().empty()) { status("Select first"); return; }
  for (const auto& b : myDoc.bodies())
    myViewport->setBodyVisible(b.id, std::find(keep.begin(), keep.end(), b.id) != keep.end());
  myIsolated = true;
  status("Isolated");
}

void MainWindow::selectOtherAt(const QPoint& viewportPos) {
  // The same list a press-and-hold brings up: each row lights its thing up
  // through the part, and a pick from it goes to the running command when
  // there is one. (It was a plain menu of names -- "Face of Extrude1" three
  // times over -- that only ever changed the selection, and could not be
  // reached at all while a command wanted picks.)
  if (!myViewport->openBehindList(QPointF(viewportPos)))
    status("Nothing behind");
}

// --------------------------------------------------- appearance, material

// The bodies a body-level setting applies to: the selected bodies, the bodies
// of selected faces, or every body when nothing is selected.
std::vector<fc::FeatureId> MainWindow::selectedBodies() const {
  std::vector<fc::FeatureId> out;
  for (const auto& k : myViewport->selectionKeys()) {
    fc::ElementKey b;
    if (refs::isBody(k)) b = k;
    else if (!myViewport->bodyOf(k, b)) continue;
    if (std::find(out.begin(), out.end(), b.feature) == out.end()) out.push_back(b.feature);
  }
  if (out.empty()) for (const auto& b : myDoc.bodies()) out.push_back(b.id);
  return out;
}

void MainWindow::setAppearance(const QColor& c, bool facesOnly) {
  std::vector<std::string> keys;
  if (facesOnly) {
    for (const auto& k : myViewport->selectionKeys())
      if (refs::isCell(k) && k.kind == fc::Kind::Face)
        keys.push_back("facecolor." + QString::number(qulonglong(k.hash()), 16).toStdString());
  } else {
    for (fc::FeatureId id : selectedBodies()) keys.push_back("color." + std::to_string(id));
  }
  if (keys.empty()) { status("Select faces or bodies first"); return; }
  const std::string v = c.isValid() ? c.name().toStdString() : std::string();
  const QString label = c.isValid() ? "Appearance" : "Clear appearance";
  // A note on the design, not a modelling step: nothing is rebuilt.
  myDoc.transactNotes(label.toStdString(), [&] { for (const auto& k : keys) myDoc.setProp(k, v); });
  myViewport->refreshAppearances();
  if (QAction* a = action("Undo")) a->setEnabled(myDoc.canUndo());
  if (QAction* a = action("Redo")) a->setEnabled(myDoc.canRedo());
  status(label);
}

void MainWindow::paintAppearance(const Appearance& look, const std::vector<fc::ElementKey>& what, bool faces) {
  std::vector<std::string> keys;
  for (const auto& k : what) {
    std::string key;
    if (faces) {
      if (!refs::isCell(k) || k.kind != fc::Kind::Face) continue;
      key = "facecolor." + QString::number(qulonglong(k.hash()), 16).toStdString();
    } else {
      fc::ElementKey body = k;
      if (!refs::isBody(k) && !myViewport->bodyOf(k, body)) continue;
      key = "color." + std::to_string(body.feature);
    }
    if (std::find(keys.begin(), keys.end(), key) == keys.end()) keys.push_back(key);
  }
  if (keys.empty()) { status(faces ? "Pick a face" : "Pick a body"); return; }
  const std::string v = look.text();
  // What already wears it is left alone: painting red over red is not a
  // change, and is not a step for Undo to take back.
  keys.erase(std::remove_if(keys.begin(), keys.end(), [&](const std::string& k) { return myDoc.prop(k) == v; }), keys.end());
  if (keys.empty()) { status(look.valid() ? QString("Already %1").arg(appearanceLabel(look)) : QString("No appearance")); return; }
  const QString on = QString("%1 %2").arg(keys.size()).arg(faces ? (keys.size() == 1 ? "face" : "faces")
                                                                 : (keys.size() == 1 ? "body" : "bodies"));
  const QString label = look.valid() ? QString("%1 on %2").arg(appearanceLabel(look), on) : QString("Appearance off %1").arg(on);
  // A look is a note on the design, not a change to the model: nothing is
  // rebuilt, and the canvas is repainted as it stands. (It went through the
  // same door as a modelling step, and every click of a colour built the
  // whole design again.)
  myDoc.transactNotes(label.toStdString(), [&] { for (const auto& k : keys) myDoc.setProp(k, v); });
  myViewport->refreshAppearances();
  if (QAction* a = action("Undo")) a->setEnabled(myDoc.canUndo());
  if (QAction* a = action("Redo")) a->setEnabled(myDoc.canRedo());
  status(label);
}

// The canvas has one owner at a time. Whatever is about to take its clicks --
// a command, a sketch, Measure -- has the Appearance card step aside FIRST,
// so that the card, in going, does not take the canvas back off it.
void MainWindow::closeAppearance() {
  if (myAppearance && myAppearance->isOpen()) myAppearance->end();
}

void MainWindow::openAppearance() {
  if (mySketch->active()) { status("Finish the sketch first"); return; }
  if (myPanel->running()) myPanel->cancel();
  // And the card takes it from whatever else had it.
  if (myViewport->pickingPlane()) { myViewport->endPlanePick(); myViewport->setHint(QString()); myRedefining = false; }
  if (myMeasuring) closeInspect();
  if (!myAppearance) {
    myAppearance = new AppearancePanel(myViewport, myViewport);
    myAppearance->setPainter([this](const Appearance& look, const std::vector<fc::ElementKey>& what, bool faces) {
      paintAppearance(look, what, faces);
    });
    // Closed, the cursor finds what the selection filter says again.
    connect(myAppearance, &AppearancePanel::closed, this, [this] {
      myViewport->setAccepts(mySelectionFilter);
      myViewport->setFocus();
    });
  }
  myAppearance->open();
}

void MainWindow::setMaterial(const QString& name) {
  const auto ids = selectedBodies();
  if (ids.empty()) { status("No bodies"); return; }
  applyAndRefresh("Material: " + name, [&] {
    for (fc::FeatureId id : ids) myDoc.setProp("material." + std::to_string(id), name.toStdString());
  });
}

// --------------------------------------------------------- preferences, views

void MainWindow::applyPrefs() {
  const Preferences& p = prefs();
  myViewport->setNavigation(p.navPreset, p.invertZoom, p.zoomToCursor);
  myViewport->setDragIncrements(p.moveIncrement, p.angleIncrement * M_PI / 180);
  myViewport->setBackgroundStyle(p.background);
  myViewport->setVisualStyle(p.visualStyle);
  myViewport->setPerspective(p.perspective);
  myViewport->setYUp(p.yUp);
  myViewport->setViewCubeVisible(p.viewCube);
  myViewport->setGroundGrid(p.groundGrid && !mySketch->active());
  SketchPainter::Show show;
  show.constraints = p.showConstraints;
  show.dimensions = p.showDimensions;
  show.points = p.showPoints;
  show.profiles = p.showProfiles;
  myViewport->painter().setShow(show);
  myViewport->painter().setGridStep(p.gridSpacing);
  myViewport->setSketchGridVisible(p.showSketchGrid);
  for (QAction* a : myActions) {
    const QString n = a->objectName();
    if (n.startsWith("Style: ")) a->setChecked(a->data().toInt() == p.visualStyle);
  }
  if (QAction* a = action("Perspective")) a->setChecked(p.perspective);
  if (QAction* a = action("Later steps, faint")) a->setChecked(p.laterStepsFaint);
  if (QAction* a = action("Result while sketching")) a->setChecked(p.resultWhileSketching);
  if (QAction* a = action("Ground Grid")) a->setChecked(p.groundGrid);
  if (QAction* a = action("Background Build")) a->setChecked(p.backgroundBuild);
  if (myBuild && myBuild->enabled() != p.backgroundBuild) myBuild->setEnabled(p.backgroundBuild);
  myViewport->update();
}

void MainWindow::setBackgroundBuild(bool on) {
  prefs().backgroundBuild = on;
  prefs().save();
  applyPrefs();
  status(on ? "Background build on" : "Background build off");
}

bool MainWindow::held(const char* what, std::function<void()> again) {
  if (!build::busy()) return false;
  const QString key = QString::fromLatin1(what);
  if (myHeld.contains(key)) return true;      // already waiting, and once is enough
  myHeld << key;
  build::whenIdle(this, [this, key, again = std::move(again)] {
    myHeld.removeAll(key);
    again();
  });
  return true;
}

void MainWindow::showPreferences() {
  const Preferences before = prefs();
  const bool darkBefore = darkMode();
  const QString unitsBefore = QString::fromStdString(myDoc.units());
  Preferences edit = prefs();
  QString units = unitsBefore;
  // While the dialog is open the mode is still changed by setDarkMode() -- at
  // once, as from Settings -- which then writes it into the dialog's copy
  // rather than saving it there and then: OK saves it with the rest.
  myPrefsEdit = &edit;
  const bool ok = editPreferences(this, edit, units, [this](const Preferences& p, const QString&) {
    prefs() = p;
    applyPrefs();
  }, [this](bool on) { setDarkMode(on); });
  myPrefsEdit = nullptr;
  prefs() = ok ? edit : before;
  if (ok) prefs().save();
  // Cancel puts back what there was, the mode with the rest: the one that was
  // on screen, and the preference as it was saved (set back just above).
  if (!ok) showMode(darkBefore);
  applyPrefs();
  if (ok && units != unitsBefore) setDesignUnits(units);
}

// Light or dark: shown at once, and kept for the next start.
//
// The mode a session starts in is the saved preference, or dark whatever that
// says when FACECAD_DARK=1 (main.cpp), and starting never writes anything. So
// a session forced dark has a preference that still says light; the tick in
// Settings and in Preferences shows what is on screen, and choosing a mode
// here is a choice like any other: it is what is shown, and it is what is
// saved. (Next time FACECAD_DARK=1 still starts dark, and without it the app
// starts in the mode chosen here.)
void MainWindow::setDarkMode(bool on) {
  prefs().darkMode = on;
  // With Preferences open, its copy is kept in step and nothing is saved yet:
  // the preferences in hand are the dialog's unconfirmed ones, which OK
  // saves and Cancel throws away.
  if (myPrefsEdit) myPrefsEdit->darkMode = on;
  else prefs().save();
  showMode(on);
}

bool MainWindow::darkMode() const { return theme::dark(); }

void MainWindow::showMode(bool dark) {
  // The tokens, the application's palette and style sheet, then everything
  // that set itself up through theme::follow() -- the cards and their style
  // sheets, the canvas -- and a repaint of the lot. Icons draw themselves in
  // the colours of the moment, and whatever is made after this (a card, a
  // dialog, a menu) is made from the new values to begin with.
  theme::change(dark);
  if (myDarkAct) myDarkAct->setChecked(darkMode());
  // Every card has been polished again: each is put where it belongs and
  // given the size it now asks for (the same, unless a style says otherwise).
  placeFloating();
}

void MainWindow::showShortcuts() { editShortcuts(this, myActions); }

void MainWindow::setDesignUnits(const QString& unit) {
  applyAndRefresh("Units: " + unit, [this, unit] { myDoc.setProp("units", unit.toStdString()); });
  if (myPanel->running()) myPanel->cancel();
}

QStringList MainWindow::namedViews() const {
  QStringList out;
  for (const auto& kv : myDoc.props())
    if (kv.first.rfind("view:", 0) == 0) out << QString::fromStdString(kv.first.substr(5));
  return out;
}

void MainWindow::saveNamedView(const QString& name) {
  const QString n = name.trimmed();
  if (n.isEmpty()) return;
  const std::string cam = myViewport->cameraState().toStdString();
  applyAndRefresh("Named view " + n, [this, n, cam] { myDoc.setProp("view:" + n.toStdString(), cam); });
}

bool MainWindow::activateNamedView(const QString& name) {
  const std::string cam = myDoc.prop("view:" + name.toStdString());
  if (cam.empty() || !myViewport->setCameraState(QString::fromStdString(cam))) return false;
  status("View: " + name);
  return true;
}

void MainWindow::deleteNamedView(const QString& name) {
  applyAndRefresh("Deleted view " + name, [this, name] { myDoc.setProp("view:" + name.toStdString(), ""); });
}

void MainWindow::setHomeFromView() {
  const std::string cam = myViewport->cameraState().toStdString();
  applyAndRefresh("Home view set", [this, cam] { myDoc.setProp("view.home", cam); });
  myViewport->setHomeState(QString::fromStdString(cam));
}

void MainWindow::resetHome() {
  applyAndRefresh("Home view reset", [this] { myDoc.setProp("view.home", ""); });
  myViewport->setHomeState(QString());
  myViewport->setStandardView(0);
}

void MainWindow::syncFromDocument() {
  myViewport->setHomeState(QString::fromStdString(myDoc.prop("view.home")));
}

QString MainWindow::autosavePath() const {
  QString dir = QStandardPaths::writableLocation(QStandardPaths::AppDataLocation) + "/autosave";
  if (!qEnvironmentVariable("FACECAD_PREFS").isEmpty())
    dir = QFileInfo(qEnvironmentVariable("FACECAD_PREFS")).absolutePath() + "/autosave";
  QDir().mkpath(dir);
  // A design without a name gets one of this session's own: two sessions,
  // or one after a crash, never write over each other's copy.
  const QString base = myPath.isEmpty() ? QString("Untitled-%1").arg(QCoreApplication::applicationPid())
                                        : QFileInfo(myPath).completeBaseName();
  return dir + "/" + base + ".fcad";
}

bool MainWindow::autosaveNow() {
  // Never mid-command: the document holds a preview, not the design.
  if (build::busy()) return false;         // the design is being rebuilt: not now
  if (myDoc.previewing() || myPanel->running()) return false;
  myAutosavedAt = QDateTime::currentMSecsSinceEpoch();
  if (myDoc.revision() == myAutosavedRev || myDoc.features().empty()) return false;
  const QString to = autosavePath();
  if (to != myAutosaveWrote && QFileInfo::exists(to)) {
    // A copy by this name that this session did not write is from one that
    // did not end properly: it is kept, under a name of its own.
    const QFileInfo was(to);
    QFile::rename(to, was.absolutePath() + "/" + was.completeBaseName() + "-" +
                          was.lastModified().toString("yyyyMMdd-hhmmss") + ".fcad");
  }
  // With a sketch reopened the model is rolled back to it: the copy holds the
  // user's marker, not that one.
  const std::size_t shown = myDoc.marker();
  if (myRolledForSketch) myDoc.setMarker(myMarkerBeforeSketch);
  const fc::IoResult r = fc::saveDocument(myDoc, to.toStdString());
  if (myRolledForSketch) myDoc.setMarker(shown);
  if (r.ok) { myAutosavedRev = myDoc.revision(); myAutosaveWrote = to; }
  return r.ok;
}

void MainWindow::dropAutosave() {
  if (!myAutosaveWrote.isEmpty()) QFile::remove(myAutosaveWrote);
  if (!myRecoveredFrom.isEmpty()) QFile::remove(myRecoveredFrom);
  myAutosaveWrote.clear();
  myRecoveredFrom.clear();
}

std::size_t MainWindow::designMark() const {
  return std::hash<std::string>{}(fc::documentText(myDoc));
}

bool MainWindow::modified() const {
  // An open sketch or command is work in progress whatever the design holds.
  if (mySketch->active() || myPanel->running() || myDoc.previewing()) return true;
  if (myNeverSaved) return !myDoc.features().empty();
  return designMark() != mySavedMark;
}

bool MainWindow::confirmDiscard(const QString& title) {
  if (!modified()) return true;
  const int b = myUnsavedAnswer ? *myUnsavedAnswer
      : int(QMessageBox::question(this, title,
            mySketch->active() ? "The sketch is still open and this design has changes that are not saved."
            : myPanel->running() ? "A command is still open and this design has changes that are not saved."
            : "This design has changes that are not saved.",
            QMessageBox::Save | QMessageBox::Discard | QMessageBox::Cancel, QMessageBox::Save));
  if (b == QMessageBox::Discard) return true;
  if (b != QMessageBox::Save) return false;
  // Saving keeps the sketch as drawn; a command that was never confirmed is
  // not part of the design.
  if (myPanel->running()) myPanel->cancel();
  if (mySketch->active()) finishSketch();
  return save();
}

// A file on its own goes into a folder of its own the first time it is saved.
bool MainWindow::save() {
  if (myPath.isEmpty()) return saveAs();
  const QFileInfo was(myPath);
  if (project::isOne(was.absolutePath())) return saveFile(myPath);
  const QString folder = project::folderFor(myPath);
  const bool there = QFileInfo::exists(folder);
  if (!project::prepare(folder)) return saveFile(myPath);       // (no folders can be made there)
  if (!saveFile(folder + "/" + was.completeBaseName() + ".fcad")) {
    if (!there) { QFile::remove(folder + "/AGENTS.md"); QDir().rmdir(folder); }
    return false;
  }
  QFile::remove(was.absoluteFilePath());
  prefs().recentFiles.removeAll(was.absoluteFilePath());
  prefs().save();
  return true;
}

bool MainWindow::saveAs() {
  if (myPanel->running() || myDoc.previewing()) { status("Finish the command first"); return false; }
  QString p = placeOf(designName());
  for (QString title = "Save As";; title = QFileInfo(project::pathFor(p)).completeBaseName() + " is already there") {
    p = QFileDialog::getSaveFileName(this, title, p, "facecad design (*.facecad)", nullptr,
                                     QFileDialog::DontUseNativeDialog | QFileDialog::DontConfirmOverwrite);
    if (p.isEmpty()) return false;
    if (!taken(p)) return saveDesign(p);
  }
}

// Beside the design on screen, or where the last one was.
QString MainWindow::placeOf(const QString& name) const {
  QString in = myPath.isEmpty() ? QString() : QFileInfo(myPath).absolutePath();
  while (project::isOne(in)) in = QFileInfo(in).absolutePath();
  return in.isEmpty() ? name : in + "/" + name;
}

bool MainWindow::taken(const QString& chosen) const {
  const QString to = project::pathFor(chosen);
  return QFileInfo::exists(QFileInfo(to).absolutePath()) && QFileInfo(to) != QFileInfo(myPath);
}

bool MainWindow::saveDesign(const QString& chosen) {
  const QString to = project::pathFor(chosen), folder = QFileInfo(to).absolutePath();
  if (!myPath.isEmpty() && QFileInfo(to) == QFileInfo(myPath)) return saveFile(myPath);
  if (taken(chosen)) { status(QFileInfo(folder).fileName() + " is already there"); return false; }
  const bool first = myPath.isEmpty();
  if (!first && myAiPanel->busy()) { status("Wait for the AI to finish"); return false; }
  const QString from = workFolder();
  if (!QDir().mkpath(folder)) { status("Could not make " + folder); return false; }
  if (!saveFile(to)) { QDir().rmdir(folder); return false; }
  if (first) { myDraft = from; gatherDraft(); return true; }
  // A copy under another name, with all that belongs to it.
  if (QFileInfo(from).isDir() && !project::bring(from, folder, true)) status("Saved, but not everything in the folder could be copied");
  project::prepare(folder);
  myAiPanel->moved(true);
  return true;
}

// What was kept for the design before it had a folder goes into the one it has
// now: once nobody is at work in it.
void MainWindow::gatherDraft() {
  if (myDraft.isEmpty() || myAiPanel->busy()) return;
  const QString from = std::exchange(myDraft, {});
  const QString to = workFolder();
  if (QFileInfo(from).isDir()) {
    myAiPanel->letGo();
    if (!project::bring(from, to, false)) status("Not everything could be moved to " + QFileInfo(to).fileName());
  }
  project::prepare(to);
  myAiPanel->moved();
}

QString MainWindow::pickDesign(const QString& title) {
  QFileDialog d(this, title, placeOf({}), "facecad design (*.fcad)");
  d.setOption(QFileDialog::DontUseNativeDialog);
  d.setFileMode(QFileDialog::ExistingFile);
  // A design's folder is the design: going into it opens it.
  QString folder;
  connect(&d, &QFileDialog::directoryEntered, &d, [&](const QString& in) {
    if (!project::isOne(in) || project::designIn(in).isEmpty()) return;
    folder = in;
    d.reject();
  });
  const bool ok = d.exec() == QDialog::Accepted;
  return !folder.isEmpty() ? folder : ok ? d.selectedFiles().value(0) : QString();
}

void MainWindow::rebuildRecentMenu() {
  if (!myRecentMenu) return;
  myRecentMenu->clear();
  for (const QString& f : prefs().recentFiles) {
    QAction* a = myRecentMenu->addAction(QFileInfo(f).fileName());
    a->setToolTip(f);
    connect(a, &QAction::triggered, this, [this, f] { openFile(f); });
  }
  if (prefs().recentFiles.isEmpty()) myRecentMenu->addAction("No recent designs")->setEnabled(false);
  else {
    myRecentMenu->addSeparator();
    connect(myRecentMenu->addAction("Clear"), &QAction::triggered, this, [] { prefs().recentFiles.clear(); prefs().save(); });
  }
}

// ------------------------------------------------------------------ actions

QAction* MainWindow::makeAction(const QString& name, const QString& shortcut,
                                std::function<void()> fn, const QString& tip) {
  // The text is what the command is called on screen; the object name is the
  // name everything else knows it by.
  const QString shown = shownName(name);
  auto* a = new QAction(shown, this);
  a->setObjectName(name);
  // Only a drawn icon: an action without one shows its text alone in menus
  // rather than the red placeholder.
  if (icons::has(name)) a->setIcon(icons::get(name, 32));
  if (!shortcut.isEmpty()) {
    a->setShortcut(QKeySequence(shortcut));
    // Window-wide, so a shortcut works with the canvas focused -- which is
    // where the keyboard is while modelling.
    a->setShortcutContext(Qt::WindowShortcut);
    addAction(a);
  }
  a->setToolTip(tip.isEmpty() ? shown : shown + "\n" + tip);
  connect(a, &QAction::triggered, this, [fn] { fn(); });
  myActions.push_back(a);
  return a;
}

QAction* MainWindow::action(const QString& name) const {
  for (QAction* a : myActions) if (a->objectName() == name) return a;
  return nullptr;
}

void MainWindow::buildModelBar() {
  Toolbar* T = myModelBar;

  // New, Open, Save, Undo, Redo, Export and Insert are made here and live in
  // the File and Edit menus on the top strip (buildMenus()).
  {
    QAction* a;
    a = makeAction("New", "Ctrl+N", [this] { newDesign(); }, "Start an empty design");
    a->setIcon(icons::get("appbar-plus", 32));
    a = makeAction("Open", "Ctrl+O", [this] {
      const QString p = pickDesign("Open");
      if (!p.isEmpty()) openFile(p);
    }, "Open a saved design");
    a->setIcon(icons::get("appbar-file", 32));
    a = makeAction("Save", "Ctrl+S", [this] {
      save();
    }, "Save this design");
    a->setIcon(icons::get("appbar-save", 32));
    makeAction("Save As", "Ctrl+Shift+S", [this] { saveAs(); }, "Save this design under a new name");
    myRecentMenu = new QMenu(this);
    connect(myRecentMenu, &QMenu::aboutToShow, this, [this] { rebuildRecentMenu(); });
    makeAction("Recover Autosave", "", [this] {
      const QString p = QFileDialog::getOpenFileName(this, "Recover Autosave",
                                                     QFileInfo(autosavePath()).absolutePath(), kFileFilter,
                                                     nullptr, QFileDialog::DontUseNativeDialog);
      if (p.isEmpty() || !openFile(p, true)) return;
      // Once it is saved under a name (or given up), the copy has done its job.
      if (QFileInfo(p).absolutePath() == QFileInfo(autosavePath()).absolutePath()) myRecoveredFrom = p;
      status("Recovered");
    }, "Open a design autosaved before an unexpected exit");
    makeAction("New Design from File", "", [this] {
      const QString p = pickDesign("New Design from File");
      if (p.isEmpty() || !openFile(p, true)) return;
      freshDraft();
      myAiPanel->opened();
      status("New from " + QFileInfo(p).completeBaseName());
    }, "Start a new, unsaved design as a copy of a saved one");
    a = makeAction("Undo", "Ctrl+Z", [this] { doUndo(); });
    a->setIcon(icons::get("appbar-undo", 32));
    a = makeAction("Redo", "Ctrl+Shift+Z", [this] { doRedo(); });
    a->setIcon(icons::get("appbar-redo", 32));
    a = makeAction("Export", "", [this] {
      if (myPanel->running() || myDoc.previewing()) { status("Finish the command first"); return; }
      if (myDoc.body().isNull() && myDoc.body().meshes().empty()) { status("Nothing to export"); return; }
      QString filter;
      QString p = QFileDialog::getSaveFileName(
          this, "Export", "part.step",
          "STEP (*.step *.stp);;IGES (*.iges *.igs);;STL (*.stl);;STL text (*.stl);;OBJ (*.obj);;3MF (*.3mf);;"
          "PLY (*.ply);;PLY text (*.ply);;OFF (*.off);;GLB (*.glb);;USD text (*.usda);;BREP (*.brep)",
          &filter, QFileDialog::DontUseNativeDialog);
      if (p.isEmpty()) return;
      // The extension decides; one picked from the filter is added if missing.
      QString ext = QFileInfo(p).suffix().toLower();
      if (ext.isEmpty()) {
        ext = filter.section("*.", 1, 1).section(' ', 0, 0).section(')', 0, 0);
        p += "." + ext;
      }
      const bool ok = exportTo(p, filter.contains(" text"));
      status(ok ? "Exported " + p : "Export failed");
    }, "Export the model as STEP, IGES or BREP, or as a mesh: STL, OBJ, 3MF, PLY, OFF, GLB or USD");
    {
      // Insert: geometry from elsewhere.
      auto* ins = new QMenu(this);
      ins->addAction(makeAction("Insert Model", "", [this] {
        const QString p = QFileDialog::getOpenFileName(this, "Insert Model", QString(),
            "Models (*.step *.stp *.iges *.igs *.brep *.stl *.fcad)", nullptr, QFileDialog::DontUseNativeDialog);
        if (!p.isEmpty()) insertModel(p);
      }, "A STEP, IGES, BREP or STL file, or another design, as a body in this design"));
      ins->addAction(makeAction("Insert Design", "", [this] {
        const QString p = QFileDialog::getOpenFileName(this, "Insert Design", QString(), "Designs (*.fcad)", nullptr,
                                                       QFileDialog::DontUseNativeDialog);
        if (!p.isEmpty()) insertModel(p);
      }, "Another design's geometry, as a body in this one"));
      ins->addAction(makeAction("Insert DXF", "", [this] {
        const QString p = QFileDialog::getOpenFileName(this, "Insert DXF", QString(), "DXF (*.dxf)", nullptr,
                                                       QFileDialog::DontUseNativeDialog);
        if (!p.isEmpty()) insertDrawing(p);
      }, "A DXF drawing into the open sketch, or a new one on XY"));
      ins->addAction(makeAction("Insert SVG", "", [this] {
        const QString p = QFileDialog::getOpenFileName(this, "Insert SVG", QString(), "SVG (*.svg)", nullptr,
                                                       QFileDialog::DontUseNativeDialog);
        if (!p.isEmpty()) insertDrawing(p);
      }, "An SVG's outlines into the open sketch, or a new one on XY"));
      ins->addAction(makeAction("Insert Canvas", "", [this] { insertCanvas(); },
                                "A reference picture on a plane, to trace over"));
      ins->setTitle("Insert");
      myInsertMenu = ins;
    }
    a->setIcon(icons::get("appbar-data", 32));
  }

  T->beginGroup("Sketch");
  {
    QAction* a = makeAction("Create Sketch", "S", [this] { startSketch(); }, "Draw on a plane or a flat face");
    a->setIconText("Sketch");            // on the bar; menus and tips say Create Sketch
    T->addAction(a);
  }

  // Everything else comes from the command registry: a pinned command is a
  // button, the rest of its group are one click away under More.
  struct Group { const char* panel; const char* caption; };
  std::map<QString, QMenu*> moreOf;
  for (const Group& grp : {Group{"CREATE", "Shape"}, Group{"MODIFY", "Refine"},
                           Group{"CONSTRUCT", "Reference"}, Group{"INSPECT", "Check"}, Group{"PARTS", "Parts"}}) {
    T->beginGroup(grp.caption);
    auto* more = new QMenu(this);
    moreOf[grp.panel] = more;
    for (const cmd::Def& d : cmd::Registry::instance().all()) {
      // The Surface group is the SURFACE tab's commands; the rest are by panel.
      const bool otherTab = d.where.tab == "SURFACE" || d.where.tab == "FORM";
      if (otherTab || d.where.panel != grp.panel) continue;
      if (!d.implemented()) continue;
      const QString id = d.id;
      QAction* a = makeAction(d.name, d.shortcut, [this, id] { runCommand(id); }, d.summary);
      a->setIcon(icons::get(d.iconName(), 32));
      if (d.where.pinned) T->addAction(a);
      else more->addAction(a);
    }
    if (grp.panel == QString("MODIFY")) {
      // Appearance and material are settings of the design, not steps in
      // its history, so they are here rather than in the registry.
      more->addSeparator();
      // On the bar, not under More: how a part looks is asked for often.
      T->addAction(makeAction("Appearance", "A", [this] { openAppearance(); },
                              "Colour or glass, on bodies or faces"));
      more->addAction(makeAction("Clear Appearance", "", [this] {
        bool faces = false;
        for (const auto& k : myViewport->selectionKeys()) faces |= refs::isCell(k) && k.kind == fc::Kind::Face;
        setAppearance(QColor(), faces);
      }));
      auto* mat = more->addMenu("Physical Material");
      for (const auto& m : materials())
        connect(mat->addAction(QString("%1  (%2 g/cm\u00B3)").arg(m.name).arg(m.density)), &QAction::triggered,
                this, [this, n = m.name] { setMaterial(n); });
    }
    if (!more->isEmpty()) T->addMenu("More", "tl-options", more);
  }

  // View, settings, selection and values stay in sight whatever workspace
  // or however narrow the window: a fixed bar on the right.
  T = myRightBar;
  T->beginGroup("View", 2);
  {
    QAction* a;
    a = makeAction("Home View", "", [this] { myViewport->setStandardView(0); });
    a->setIcon(icons::get("appbar-home", 32)); T->addAction(a, true);
    a = makeAction("Fit", "F6", [this] { myViewport->fitAll(); }, "Fit the model in the view");
    a->setIcon(icons::get("nav-fit", 32)); T->addAction(a, true);
    a = makeAction("Look At", "", [this] {
      if (!myViewport->lookAtSelection()) status("Select a flat face first");
    }, "Look straight at the selected face");
    a->setIcon(icons::get("nav-lookat", 32)); T->addAction(a, true);
    a = makeAction("Top View", "", [this] { myViewport->setStandardView(1); });
    a->setIcon(icons::get("nav-viewports", 32)); T->addAction(a, true);
  }
  {
    QAction* a = makeAction("Browser", "Ctrl+B", [this] { myBrowser->setVisible(!myBrowser->isVisible()); },
                            "Show or hide the browser");
    a->setIcon(icons::get("browser-folder", 32));
  }
  {
    // Display: style, camera, grid; named views and home; preferences.
    auto* menu = new QMenu(this);
    auto* style = menu->addMenu("Visual Style");
    auto* styles = new QActionGroup(this);
    const char* names[] = {"Shaded", "Shaded with Visible Edges", "Shaded with Hidden Edges",
                           "Wireframe", "Wireframe with Hidden Edges", "Visible Edges Only"};
    for (int i = 0; i < 6; ++i) {
      QAction* a = makeAction(QString("Style: ") + names[i], "", [this, i] {
        prefs().visualStyle = i; prefs().save(); applyPrefs();
      });
      a->setText(names[i]);
      a->setData(i);
      a->setCheckable(true);
      styles->addAction(a);
      style->addAction(a);
    }
    QAction* a = makeAction("Perspective", "", [this] {
      prefs().perspective = !prefs().perspective; prefs().save(); applyPrefs();
    }, "Perspective or orthographic camera");
    a->setCheckable(true);
    menu->addAction(a);
    a = makeAction("Ground Grid", "", [this] {
      prefs().groundGrid = !prefs().groundGrid; prefs().save(); applyPrefs();
    });
    a->setCheckable(true);
    menu->addAction(a);
    // Seeing the rest of the design from where the work is (Views.cpp).
    // (Shown in two words each; the names they are known by say more.)
    a = makeAction("Later steps, faint", "", [this] { setLaterFaint(!prefs().laterStepsFaint); }, "Faint outlines");
    a->setText("Later Steps");
    a->setToolTip("Later Steps\nFaint outlines");
    a->setCheckable(true);
    menu->addAction(a);
    a = makeAction("Result while sketching", "", [this] { setResultWhileSketching(!prefs().resultWhileSketching); },
                   "Finished part");
    a->setText("Sketch Result");
    a->setToolTip("Sketch Result\nFinished part");
    a->setCheckable(true);
    menu->addAction(a);
    // Light or dark without going into Preferences. The tick is the mode on
    // screen, which is what a click turns over (setDarkMode keeps it so).
    a = makeAction("Dark Mode", "", [this] { setDarkMode(!darkMode()); },
                   "Light or dark: the whole app changes at once, and stays that way next time");
    a->setCheckable(true);
    a->setChecked(darkMode());
    menu->addAction(a);
    myDarkAct = a;
    // A slow rebuild on a worker thread, the window alive meanwhile (Build.hpp).
    a = makeAction("Background Build", "", [this] { setBackgroundBuild(!prefs().backgroundBuild); },
                   "Window stays live");
    a->setCheckable(true);
    a->setChecked(prefs().backgroundBuild);
    menu->addAction(a);
    menu->addSeparator();
    auto* views = menu->addMenu("Named Views");
    connect(views, &QMenu::aboutToShow, this, [this, views] {
      views->clear();
      connect(views->addAction("Save Current View..."), &QAction::triggered, this, [this] {
        bool ok = false;
        const QString n = QInputDialog::getText(this, "Named View", "Name:", QLineEdit::Normal,
                                                QString("View%1").arg(namedViews().size() + 1), &ok);
        if (ok) saveNamedView(n);
      });
      const QStringList names = namedViews();
      if (!names.isEmpty()) views->addSeparator();
      for (const QString& n : names)
        connect(views->addAction(n), &QAction::triggered, this, [this, n] { activateNamedView(n); });
      if (!names.isEmpty()) {
        auto* del = views->addMenu("Delete");
        for (const QString& n : names)
          connect(del->addAction(n), &QAction::triggered, this, [this, n] { deleteNamedView(n); });
      }
    });
    menu->addAction(makeAction("Set Current View as Home", "", [this] { setHomeFromView(); }));
    menu->addAction(makeAction("Reset Home", "", [this] { resetHome(); }));
    menu->addAction(makeAction("Set Current View as Front", "", [this] {
      myViewport->setCurrentViewAsFront();
      status("Front set");
    }, "Make the current view the Front the standard views are taken from"));
    menu->addAction(makeAction("Reset Front", "", [this] { myViewport->resetFront(); }, "Front back to the usual one"));
    // Settings is how THIS design is shown: style, camera, grid, views. (Open
    // Recent, Save As and the recovery items are under File.)
    T->beginGroup("Menus");          // the outline round the view icons ends here
    T->addMenu("Settings", "tl-options", menu);
    mySettingsMenu = menu;
    // Preferences is how the app behaves for this person, kept between
    // sessions: its own menu, not the last lines of another.
    auto* pref = new QMenu(this);
    pref->addAction(makeAction("Preferences", "Ctrl+,", [this] { showPreferences(); },
                               "Units, display, sketch, navigation"));
    pref->addAction(makeAction("Keyboard Shortcuts", "Ctrl+/", [this] { showShortcuts(); },
                               "Every command and its key; change them here"));
    myPrefMenu = pref;
  }
  {
    auto* selm = new QMenu(this);
    struct F { const char* name; cmd::Accepts bits; };
    auto* filters = new QActionGroup(this);
    filters->setExclusive(true);
    for (const F& f : {F{"Select Anything", cmd::Accepts::Any},
                       F{"Faces Only", cmd::Accepts::Face}, F{"Edges Only", cmd::Accepts::Edge},
                       F{"Vertices Only", cmd::Accepts::Vertex}, F{"Bodies (Body Priority)", cmd::Accepts::Body},
                       F{"Sketch Profiles Only", cmd::Accepts::Profile}}) {
      QAction* a = makeAction(QString("Filter: ") + f.name, "", [this, bits = f.bits] { setSelectionFilter(bits); });
      a->setText(f.name);
      a->setCheckable(true);
      a->setChecked(f.bits == cmd::Accepts::Any);
      filters->addAction(a);
      selm->addAction(a);
    }
    selm->addSeparator();
    selm->addAction(makeAction("Select All", "Ctrl+A", [this] {
      if (mySketch->active()) { mySketch->selectAll(); myViewport->update(); }
      else selectAllBodies();
    }));
    selm->addAction(makeAction("Invert Selection", "", [this] {
      if (mySketch->active()) { mySketch->invertSelection(); myViewport->update(); }
      else invertBodySelection();
    }));
    selm->addAction(makeAction("Select Tangent Faces", "", [this] { selectFaces(0); },
                               "Grow the selected faces across every smooth edge"));
    selm->addAction(makeAction("Select Adjacent Faces", "", [this] { selectFaces(1); },
                               "Add the faces that share an edge with the selected ones"));
    selm->addAction(makeAction("Select by Boundary", "", [this] { selectFaces(2); },
                               "Pick the boundary faces, then a face inside them: everything they enclose"));
    selm->addAction(makeAction("Create Selection Set...", "", [this] {
      bool ok = false;
      const QString n = QInputDialog::getText(this, "Create Selection Set", "Name:", QLineEdit::Normal,
                                              QString("Selection Set %1").arg(selectionSets().size() + 1), &ok);
      if (ok) createSelectionSet(n);
    }, "Keep what is selected, by name, to select again later"));
    {
      auto* sets = new QMenu("Selection Sets", this);
      connect(sets, &QMenu::aboutToShow, this, [this, sets] {
        sets->clear();
        const QStringList names = selectionSets();
        if (names.isEmpty()) { sets->addAction("(none yet)")->setEnabled(false); return; }
        for (const QString& n : names) sets->addAction(n, this, [this, n] { activateSelectionSet(n); });
        sets->addSeparator();
        auto* del = sets->addMenu("Delete");
        for (const QString& n : names) del->addAction(n, this, [this, n] { myDoc.setProp("selset." + n.toStdString(), ""); });
      });
      selm->addMenu(sets);
    }
    selm->addAction(makeAction("Select by Name...", "", [this] {
      bool ok = false;
      const QString p = QInputDialog::getText(this, "Select by Name", "Bodies named (* and ? allowed):", QLineEdit::Normal, "Body*", &ok);
      if (ok && !p.trimmed().isEmpty()) selectBodiesByName(p);
    }, "Select the bodies whose names match"));
    selm->addSeparator();
    selm->addAction(makeAction("Compute All", "Ctrl+Shift+R", [this] {
      const auto rep = myDoc.recompute();
      refreshAll();
      status(rep.ok ? "Recomputed" : "Recompute stopped: " + QString::fromStdString(rep.error));
    }, "Rebuild every feature from the start"));
    selm->addAction(makeAction("Create Base Feature", "", [this] { createBaseFeature(); },
                               "Turn the model as it stands into one base feature: its history is folded away"));
    selm->addSeparator();
    selm->addAction(makeAction("Select by Size", "", [this] {
      bool ok = false;
      const double v = units::take(QInputDialog::getDouble(this, "Select by Size",
          "Bodies whose largest size is at most (" + units::name() + "):", units::show(10), 0, 1e6, units::places(), &ok));
      if (ok) selectBodiesUpTo(v);
    }, "Select the bodies no bigger than a size: fasteners, small parts"));
    selm->addAction(makeAction("Isolate", "", [this] { isolateSelection(true); }, "Show only the selected bodies"));
    selm->addAction(makeAction("Unisolate", "", [this] { isolateSelection(false); }));
    T->addMenu("Select", "tl-options", selm);
    mySelectMenu = selm;
    // Plugins: read from the folders each time the menu opens, so one dropped
    // in while the app is running is there without a restart.
    myPluginMenu = new QMenu(this);
    connect(myPluginMenu, &QMenu::aboutToShow, this, [this] { rebuildPluginMenu(); });
    T->addMenu("Plugins", "tl-options", myPluginMenu);
    if (myPrefMenu) T->addMenu("Preferences", "tl-options", myPrefMenu);
  }
  T->beginGroup("AI");
  {
    QAction* a = makeAction("AI", "Ctrl+I", [this] { showAi(!myAiPanel->isVisible()); }, "Ask an AI to work on the design");
    a->setCheckable(true);
    T->addAction(a);
    makeAction("Voice", "Ctrl+M", [this] { showAi(true); myAiPanel->talk(); }, "Speak to the AI")->setAutoRepeat(false);
  }
  T->beginGroup("Values");
  T->addAction(makeAction("Parameters", "Ctrl+P", [this] { showParameters(); },
                          "Named values the whole design can use"));

  makeAction("Delete", "Del", [this] {
    if (mySketch->active()) { if (mySketch->deleteSelection()) myViewport->update(); return; }
    if (myTimeline->selected()) deleteFeature(myTimeline->selected());
    else status("Select a step first");
  });
  makeAction("Redo alternate", "Ctrl+Y", [this] { doRedo(); });
}

void MainWindow::buildSurfaceBar() {
  Toolbar* T = mySurfaceBar;
  T->beginGroup("Sketch");
  if (QAction* a = action("Create Sketch")) T->addAction(a);
  for (const char* panel : {"CREATE", "MODIFY"}) {
    T->beginGroup(QString(panel) == "CREATE" ? "Shape" : "Refine");
    auto* more = new QMenu(this);
    for (const cmd::Def& d : cmd::Registry::instance().all()) {
      if (d.where.tab != "SURFACE" || d.where.panel != panel || !d.implemented()) continue;
      const QString id = d.id;
      QAction* a = makeAction(d.name, d.shortcut, [this, id] { runCommand(id); }, d.summary);
      a->setIcon(icons::get(d.iconName(), 32));
      if (d.where.pinned) T->addAction(a); else more->addAction(a);
    }
    if (!more->isEmpty()) T->addMenu("More", "tl-options", more);
  }
  T->beginGroup("Reference");
  for (const char* n : {"Offset Plane", "Midplane", "Construction Axis"}) if (QAction* a = action(n)) T->addAction(a);
  T->beginGroup("Check");
  for (const char* n : {"Measure", "Section Analysis", "Zebra Analysis"}) if (QAction* a = action(n)) T->addAction(a);
}

void MainWindow::buildFormBar() {
  Toolbar* T = myFormBar;
  for (const char* panel : {"CREATE", "MODIFY", "UTILITIES"}) {
    T->beginGroup(QString(panel) == "CREATE" ? "Shape" : QString(panel) == "MODIFY" ? "Refine" : "Display");
    auto* more = new QMenu(this);
    for (const cmd::Def& d : cmd::Registry::instance().all()) {
      if (d.where.tab != "FORM" || d.where.panel != panel || !d.implemented()) continue;
      const QString id = d.id;
      QAction* a = makeAction(d.name, d.shortcut, [this, id] { runCommand(id); }, d.summary);
      a->setIcon(icons::get(d.iconName(), 32));
      if (d.where.pinned) T->addAction(a); else more->addAction(a);
    }
    if (QString(panel) == "MODIFY") {
      if (QAction* a = action("Surface Thicken")) more->addAction(a);
      if (QAction* a = action("Create Base Feature")) more->addAction(a);
    }
    if (!more->isEmpty()) T->addMenu("More", "tl-options", more);
  }
  T->beginGroup("Check");
  for (const char* n : {"Measure", "Zebra Analysis", "Curvature Map Analysis"}) if (QAction* a = action(n)) T->addAction(a);
}

namespace {
// "SHEET METAL" as it is shown: Sheet metal.
QString asShown(const QString& id) {
  QString s = id.toLower();
  if (!s.isEmpty()) s[0] = s[0].toUpper();
  return s;
}
}  // namespace

void MainWindow::buildSpaceBars() {
  const QStringList own = {"SOLID", "SURFACE", "FORM", "SKETCH"};
  const cmd::Registry& reg = cmd::Registry::instance();
  for (const QString& tab : reg.tabs()) {
    if (own.contains(tab)) continue;
    bool any = false;
    for (const cmd::Def& d : reg.all()) any = any || (d.where.tab == tab && d.implemented());
    if (!any) continue;
    Space s;
    s.tab = tab;
    s.shown = asShown(tab);
    s.bar = new Toolbar();
    s.bar->setMode(Toolbar::Mode::Paged);
    connect(s.bar, &Toolbar::pageChanged, this, [this] { placeFloating(); });
    s.bar->setPinned({"Sketch"});
    Toolbar* T = s.bar;
    T->beginGroup("Sketch");
    if (QAction* a = action("Create Sketch")) T->addAction(a);
    // Its panels are its pages, in the order they were first registered;
    // a pinned command is a button, the rest are under More.
    bool checks = false;
    for (const QString& panel : reg.panels(tab)) {
      const QString caption = asShown(panel);
      checks = checks || caption == "Check";
      T->beginGroup(caption);
      auto* more = new QMenu(this);
      for (const cmd::Def* d : reg.in(tab, panel)) {
        if (!d->implemented()) continue;
        const QString id = d->id;
        QAction* a = makeAction(d->name, d->shortcut, [this, id] { runCommand(id); }, d->summary);
        a->setIcon(icons::get(d->iconName(), 32));
        if (d->where.pinned) T->addAction(a); else more->addAction(a);
      }
      if (!more->isEmpty()) T->addMenu("More", "tl-options", more);
    }
    if (!checks) {
      T->beginGroup("Check");
      for (const char* n : {"Measure", "Section Analysis"}) if (QAction* a = action(n)) T->addAction(a);
    }
    s.scroll = myScrolled(s.bar);
    mySpaces.push_back(s);
  }
  if (mySpaces.empty()) return;
  // One workspace more: the place is its name. Several: it names the one
  // last used, and a click lists them.
  mySpace = mySpaces.size() == 1 ? 0 : -1;
  myTabs->addTab(mySpace == 0 ? mySpaces[0].shown : QString::fromUtf8("More ▾"));
}

void MainWindow::chooseSpace() {
  QMenu menu(this);
  for (std::size_t i = 0; i < mySpaces.size(); ++i) {
    QAction* a = menu.addAction(mySpaces[i].shown);
    a->setCheckable(true);
    a->setChecked(int(i) == mySpace);
    a->setData(int(i));
  }
  const QRect r = myTabs->tabRect(3);
  const QAction* got = menu.exec(myTabs->mapToGlobal(r.bottomLeft() + QPoint(0, 4)));
  if (got) showWorkspace(mySpaces[std::size_t(got->data().toInt())].tab);
  else if (mySpace < 0) myTabs->setCurrentIndex(myPlainTab);     // none chosen, none to stay on
}

bool MainWindow::showWorkspace(const QString& tab) {
  const QStringList own = {"SOLID", "SURFACE", "FORM"};
  if (const int i = int(own.indexOf(tab)); i >= 0) { myTabs->setCurrentIndex(i); return true; }
  for (std::size_t i = 0; i < mySpaces.size(); ++i) {
    if (mySpaces[i].tab != tab) continue;
    const bool same = mySpace == int(i) && myTabs->currentIndex() == 3;
    mySpace = int(i);
    if (mySpaces.size() > 1) myTabs->setTabText(3, mySpaces[i].shown + QString::fromUtf8(" ▾"));
    if (same) return true;
    if (myTabs->currentIndex() != 3) myTabs->setCurrentIndex(3);
    else emit myTabs->currentChanged(3);        // the same place, another workspace behind it
    return true;
  }
  return false;
}

// (On the fourth place with nothing chosen yet -- its list is open -- the
// workspace is still the one that was up.)
QString MainWindow::workspace() const {
  int i = myTabs->currentIndex();
  if (i >= 3 && mySpace >= 0) return mySpaces[std::size_t(mySpace)].tab;
  if (i >= 3) i = myPlainTab;
  return i == 2 ? "FORM" : i == 1 ? "SURFACE" : "SOLID";
}

Toolbar* MainWindow::workspaceBar() const {
  int i = myTabs->currentIndex();
  if (i >= 3 && mySpace >= 0) return mySpaces[std::size_t(mySpace)].bar;
  if (i >= 3) i = myPlainTab;
  return i == 2 ? myFormBar : i == 1 ? mySurfaceBar : myModelBar;
}

QWidget* MainWindow::workspaceScroll() const {
  int i = myTabs->currentIndex();
  if (i >= 3 && mySpace >= 0) return mySpaces[std::size_t(mySpace)].scroll;
  if (i >= 3) i = myPlainTab;
  return i == 2 ? myFormScroll : i == 1 ? mySurfaceScroll : myModelScroll;
}

void MainWindow::buildSketchBar() {
  Toolbar* T = mySketchBar;
  // The button's label; the action keeps its full name for lookups and menus.
  auto named = [](QAction* a, const char* label) {
    a->setIconText(label);
    return a;
  };
  auto* group = new QActionGroup(this);
  group->setExclusive(true);
  auto tool = [&](const QString& name, const QString& key, SketchTool t, const QString& tip) {
    QAction* a = makeAction(name, key, [this, t] { setSketchTool(t); }, tip);
    a->setCheckable(true);
    group->addAction(a);
    myToolActions.emplace_back(t, a);
    return a;
  };

  T->beginGroup("Select");
  // No shortcut: Escape belongs to the canvas, where it steps back one level
  // at a time -- closes a value field, ends a chain, clears the selection --
  // and only then returns to Select. As a window shortcut it would never get
  // past the first of those.
  T->addAction(tool("Select", "", SketchTool::Select,
                    "Pick, box-select and drag sketch geometry.  Esc gets back here."));

  T->beginGroup("Draw");
  T->addAction(tool("Line", "L", SketchTool::Line, "Click point to point; Enter ends the chain"));
  T->addAction(named(tool("2-Point Rectangle", "R", SketchTool::Rectangle2Point, "Two opposite corners"), "Rectangle"));
  T->addAction(named(tool("Center Diameter Circle", "C", SketchTool::CircleCenterDiameter,
                    "Centre, then a point on the rim"), "Circle"));
  T->addAction(named(tool("3-Point Arc", "A", SketchTool::Arc3Point, "Start, end, then a point on the arc"), "Arc"));
  {
    auto* more = new QMenu(this);
    more->addAction(tool("Center Rectangle", "", SketchTool::RectangleCenter, "Centre, then a corner"));
    more->addAction(tool("3-Point Rectangle", "", SketchTool::Rectangle3Point, "An edge, then the width"));
    more->addSeparator();
    more->addAction(tool("2-Point Circle", "", SketchTool::Circle2Point, "Two ends of a diameter"));
    more->addAction(tool("3-Point Circle", "", SketchTool::Circle3Point, "Three points on the rim"));
    more->addAction(tool("Ellipse", "", SketchTool::Ellipse, "Centre, major axis, minor radius"));
    more->addSeparator();
    more->addAction(tool("Center Point Arc", "", SketchTool::ArcCenterPoint, "Centre, start, end"));
    more->addAction(tool("Tangent Arc", "", SketchTool::ArcTangent, "Continues the last line smoothly"));
    more->addSeparator();
    more->addAction(tool("Polygon Inscribed", "", SketchTool::PolygonInscribed, "Centre, then a corner"));
    more->addAction(tool("Polygon Circumscribed", "", SketchTool::PolygonCircumscribed, "Centre, then a flat"));
    more->addAction(tool("Slot Center to Center", "", SketchTool::SlotCenterToCenter, "Two centres, then the width"));
    more->addAction(tool("Slot Overall", "", SketchTool::SlotOverall, "Two ends, then the width"));
    more->addSeparator();
    more->addAction(tool("Midpoint Line", "", SketchTool::LineMidpoint, "The middle, then an end"));
    more->addAction(tool("2-Tangent Circle", "", SketchTool::Circle2Tangent, "Two lines, then where the circle sits between them"));
    more->addAction(tool("3-Tangent Circle", "", SketchTool::Circle3Tangent, "Three lines it touches"));
    more->addAction(tool("Edge Polygon", "", SketchTool::PolygonEdge, "Two ends of one edge"));
    more->addAction(tool("Center Point Slot", "", SketchTool::SlotCenterPoint, "The middle, an end's centre, then the width"));
    more->addAction(tool("3-Point Arc Slot", "", SketchTool::SlotArc3Point, "Start, end, a point on the arc, then the width"));
    more->addAction(tool("Center Point Arc Slot", "", SketchTool::SlotArcCenter, "Centre, start, end, then the width"));
    more->addAction(tool("Fit Point Spline", "", SketchTool::SplineFit, "Click points the curve passes through; Enter finishes"));
    more->addAction(tool("Conic Curve", "", SketchTool::Conic, "Start, end, then where the end tangents meet"));
    more->addAction(makeAction("Conic Rho...", "", [this] {
      bool ok = false;
      const double r = QInputDialog::getDouble(this, "Conic", "Rho (0.5 parabola, below ellipse, above hyperbola):",
                                               mySketch->conicRho(), 0.05, 0.95, 3, &ok);
      if (ok) mySketch->setConicRho(r);
    }, "The shape of the next conic"));
    more->addAction(tool("Blend Curve", "", SketchTool::BlendCurve, "Near the ends of two curves: a smooth curve joining them"));
    more->addAction(tool("Insert Spline Point", "", SketchTool::SplineInsertPoint, "Click a spline where it needs another control point"));
    more->addAction(tool("Control Point Spline", "", SketchTool::SplineControl, "Click poles; Enter finishes"));
    more->addAction(makeAction("Spline: Degree 3", "", [this] { mySketch->setSplineForm(3, -1); }, "Make the selected splines cubic"));
    more->addAction(makeAction("Spline: Degree 5", "", [this] { mySketch->setSplineForm(5, -1); }, "Make the selected splines quintic (smoother, needs six poles)"));
    more->addAction(makeAction("Spline: Close / Open", "", [this] { mySketch->setSplineForm(-1, 2); },
                               "Close the selected splines into smooth loops, or open them again"));
    more->addAction(makeAction("Spline: Free Tangents", "", [this] { mySketch->freeSplineTangents(); },
                               "Let the selected fit point splines run free through their points again"));
    more->addAction(tool("Point", "", SketchTool::Point, "A single point"));
    more->addSeparator();
    more->addAction(tool("Text", "", SketchTool::Text,
                         "Two corners: text in a box\n"
                         "Double-click: text at a point · a curve: text along it"));
    more->addAction(makeAction("Explode Text", "", [this] {
      if (mySketch->explodeSelectedText() == 0) status("Select a text first");
      myViewport->update();
    }, "Turn the selected text into lines you can edit"));
    more->addSeparator();
    if (QAction* a = action("Insert DXF")) more->addAction(a);
    if (QAction* a = action("Insert SVG")) more->addAction(a);
    more->addAction(makeAction("Export DXF", "", [this] {
      if (!mySketch->sketch()) return;
      const QString p = QFileDialog::getSaveFileName(this, "Export DXF", "sketch.dxf", "DXF (*.dxf)", nullptr,
                                                     QFileDialog::DontUseNativeDialog);
      if (p.isEmpty()) return;
      std::string err;
      status(fc::exportSketchDXF(*mySketch->sketch(), p.toStdString(), &err) ? "Exported " + p
                                                                             : "Export failed: " + QString::fromStdString(err));
    }, "Write this sketch as a DXF drawing, in mm"));
    T->addMenu("More", "tl-options", more);
  }

  T->beginGroup("Modify");
  T->addAction(tool("Trim", "T", SketchTool::Trim, "Click the part of a curve to remove"));
  T->addAction(named(tool("Sketch Fillet", "", SketchTool::SketchFillet, "Round the corner between two lines"), "Fillet"));
  T->addAction(tool("Offset", "O", SketchTool::Offset, "A parallel copy of the selected lines"));
  {
    auto* more = new QMenu(this);
    more->addAction(tool("Extend", "", SketchTool::Extend, "Lengthen a curve to the next one"));
    more->addAction(tool("Break", "", SketchTool::Break, "Split a curve where you click"));
    more->addAction(tool("Mirror", "", SketchTool::MirrorGeometry, "Mirror the selection about a line"));
    more->addAction(tool("Sketch Chamfer", "", SketchTool::SketchChamfer, "Cut the corner between two lines"));
    {
      more->addAction(makeAction("Chamfer: Distance and Angle...", "", [this] {
        bool ok = false;
        const double a = QInputDialog::getDouble(this, "Sketch Chamfer", "Angle from the first line (degrees, 0 off):",
                                                 mySketch->chamferAngle() * 180 / M_PI, 0, 179, 2, &ok);
        if (ok) mySketch->setChamferAngle(a * M_PI / 180);
      }, "The next sketch chamfer leaves the first line at this angle"));
      QAction* two = makeAction("Chamfer: Two Distances", "", [this] {
        mySketch->setChamferTwoDistances(!mySketch->chamferTwoDistances());
      }, "Cut each line back as far as its own pick, rather than equally");
      two->setCheckable(true);
      more->addAction(two);
    }
    more->addSeparator();
    more->addAction(makeAction("Sketch Move/Copy", "", [this] {
      const bool copy = QMessageBox::question(this, "Move/Copy", "Move copies (and leave the originals)?") == QMessageBox::Yes;
      mySketch->startMoveTriad(copy);
      myViewport->update();
    }, "Move, turn or copy the selected sketch geometry with the triad on the canvas"));
    more->addAction(makeAction("Sketch Move/Copy by Values...", "", [this] {
      bool ok = false;
      const double dx = units::take(QInputDialog::getDouble(this, "Move/Copy", "X distance (" + units::name() + "):", 0, -1e6, 1e6, units::places(), &ok));
      if (!ok) return;
      const double dy = units::take(QInputDialog::getDouble(this, "Move/Copy", "Y distance (" + units::name() + "):", 0, -1e6, 1e6, units::places(), &ok));
      if (!ok) return;
      const double a = QInputDialog::getDouble(this, "Move/Copy", "Rotate (degrees):", 0, -360, 360, 2, &ok);
      if (!ok) return;
      const bool copy = QMessageBox::question(this, "Move/Copy", "Make a copy?") == QMessageBox::Yes;
      mySketch->transformSelection(dx, dy, a * M_PI / 180, 1, copy);
      myViewport->update();
    }, "Move, turn or copy the selected sketch geometry"));
    more->addAction(makeAction("Sketch Scale", "", [this] {
      bool ok = false;
      const double k = QInputDialog::getDouble(this, "Sketch Scale", "Scale factor:", 2, 0.0001, 1e4, 4, &ok);
      if (ok) { mySketch->transformSelection(0, 0, 0, k, false); myViewport->update(); }
    }, "Scale the selected sketch geometry about its middle"));
    more->addAction(makeAction("Centerline", "", [this] {
      if (!mySketch->toggleCenterlineOnSelection()) status("Select lines first");
      myViewport->update();
    }, "Make the selected lines centerlines: dash-dot, never part of a profile"));
    more->addAction(makeAction("AutoConstrain", "", [this] { mySketch->autoConstrain(); myViewport->update(); },
                               "Join meeting ends and level nearly-level lines"));
    more->addSeparator();
    more->addAction(makeAction("Include 3D Geometry", "", [this] { openBringInPanel(1); },
                               "Only the edges of the body that lie in this sketch's plane, linked: they follow the model"));
    more->addAction(makeAction("Intersect", "", [this] { openBringInPanel(2); },
                               "Where the body crosses this sketch's plane, as construction"));
    more->addSeparator();
    if (QAction* a = action("Select All")) more->addAction(a);
    if (QAction* a = action("Invert Selection")) more->addAction(a);
    more->addSeparator();
    more->addAction(makeAction("Rectangular Pattern", "", [this] {
      bool ok = false;
      const int n = QInputDialog::getInt(this, "Rectangular Pattern", "Copies (including the original):", 3, 2, 200, 1, &ok);
      if (!ok) return;
      const double d = units::take(QInputDialog::getDouble(this, "Rectangular Pattern", "Spacing along X (" + units::name() + "):",
                                                           units::show(20), -1e5, 1e5, units::places(), &ok));
      if (!ok) return;
      if (mySketch->patternSelection(n, d, 0) == 0) status("Select geometry first");
    }));
    more->addAction(makeAction("Circular Pattern", "", [this] {
      bool ok = false;
      const int n = QInputDialog::getInt(this, "Circular Pattern", "Copies (including the original):", 6, 2, 200, 1, &ok);
      if (!ok) return;
      if (mySketch->patternSelectionCircular(n, 0, 0, 2 * M_PI) == 0)
        status("Select geometry first");
    }));
    more->addAction(makeAction("Project", "P", [this] { openBringInPanel(0); },
                               "The body as seen from this plane, linked to the model"));
    more->addAction(makeAction("Break Link", "", [this] { mySketch->breakProjectionLinks(); myViewport->update(); },
                               "Stop the selected projected curves following the model"));
    more->addAction(makeAction("Toggle Curvature Display", "", [this] { mySketch->toggleCurvatureComb(); myViewport->update(); },
                               "Show or hide the curvature comb on the selected curves"));
    T->addMenu("More", "tl-options", more);
  }

  T->beginGroup("View");
  {
    auto* pal = new QMenu(this);
    pal->addAction(makeAction("Look At", "", [this] {
      if (mySketch->active()) myViewport->orientTo(mySketch->plane());
    }, "Turn to face the sketch"));
    QAction* slice = makeAction("Slice", "", [this] {
      static bool on = false;
      on = !on;
      if (on && mySketch->active()) {
        const SketchPlane& pl = mySketch->plane();
        // Cut away what is in front of the sketch plane.
        myViewport->setSection(true, gp_Pln(pl.origin, pl.normal.Reversed()));
      } else {
        myViewport->setSection(false);
      }
    }, "Cut the model at the sketch plane so the sketch is not hidden");
    slice->setCheckable(true);
    pal->addAction(slice);
    QAction* constr = makeAction("Show Construction", "", [this] {
      auto show = myViewport->painter().show();
      show.construction = !show.construction;
      myViewport->painter().setShow(show);
      myViewport->update();
    });
    constr->setCheckable(true);
    constr->setChecked(true);
    pal->addAction(constr);
    pal->addSeparator();
    pal->addAction(makeAction("Redefine Sketch Plane", "", [this] {
      if (!mySketch->active()) return;
      myRedefining = true;
      myViewport->beginPlanePick();
      myViewport->setHint("Pick a plane");
    }, "Move this sketch onto another plane or face"));
    T->addMenu("Options", "tl-options", pal);
  }

  T->beginGroup("Dimension");
  T->addAction(named(tool("Sketch Dimension", "D", SketchTool::Dimension,
                    "Click what to measure, then where to put the number"), "Dimension"));

  // One key for every constraint, at the cursor, in the middle of anything. On
  // the bar beside Dimension, on every page, so that it is found.
  myRadialAct = named(makeAction("Constraints", "Q", [this] { openRadial(); }, "All of them, round the cursor"), "Constrain");
  myRadialAct->setAutoRepeat(false);
  T->addAction(myRadialAct);

  // Constraints act on what is selected: pick two lines, press Parallel.
  T->beginGroup("Constrain", 6);
  auto constraint = [&](const QString& name, SketchTool t, const QString& tip) {
    QAction* a = makeAction(name, "", [this, t] {
      mySketch->constraintButton(t);
      onSketchChanged();                 // the button that looks pressed follows the tool
      myViewport->setFocus();
      myViewport->update();
    }, tip + "\nClick this, then the things it is between. Or select them first.");
    // It is a tool while it waits for its clicks, and looks pressed then.
    a->setCheckable(true);
    myToolActions.push_back({t, a});
    T->addAction(a, true);
  };
  constraint("Coincident", SketchTool::ConCoincident, "Two points meet");
  constraint("Horizontal/Vertical", SketchTool::ConHorizVert, "A line is level or plumb");
  constraint("Parallel", SketchTool::ConParallel, "Two lines run the same way");
  constraint("Perpendicular", SketchTool::ConPerpendicular, "Two lines are square");
  constraint("Tangent", SketchTool::ConTangent, "A line and a curve touch smoothly");
  constraint("Equal", SketchTool::ConEqual, "Same length, or same radius");
  constraint("Midpoint", SketchTool::ConMidpoint, "A point at the middle of a line");
  constraint("Concentric", SketchTool::ConConcentric, "Two circles share a centre");
  constraint("Collinear", SketchTool::ConCollinear, "Two lines on one line");
  constraint("Symmetry", SketchTool::ConSymmetry, "Two things mirror about a line");
  constraint("Fix/UnFix", SketchTool::ConFix, "Pin a point where it is");

  T->beginGroup("Line type");
  myConstructionAct = makeAction("Construction", "X", [this] {
    mySketch->toggleConstructionOnSelection();
    myConstructionAct->setChecked(mySketch->constructionMode());
    myViewport->update();
  }, "Guide geometry: helps you draw, is not part of the profile");
  myConstructionAct->setCheckable(true);
  T->addAction(myConstructionAct);

  T->addStretch();
  // The way out: Finish, filled, with Discard quiet under it.
  T->beginGroup("Sketch", 1);
  BarButton* finish = T->addPill(named(makeAction("Finish Sketch", "Ctrl+Return",
                                              [this] { finishSketch(); }, "Keep the sketch and leave it"),
                                       "Finish sketch"), true, theme::kCreate);
  T->addPill(named(makeAction("Discard Sketch", "", [this] { discardSketch(); },
                              "Leave the sketch and throw away what was done in it"), "Discard"), false);
  // The button keeps the colour it is given, so it is given it again when the
  // mode changes.
  theme::follow(finish, [finish] { finish->setAccent(theme::kCreate); });
  makeAction("Finish with AutoConstrain", "", [this] {
    mySketch->autoConstrain();
    finishSketch();
  }, "Join meeting ends and level nearly-level lines, then keep the sketch and leave it");
}

// ------------------------------------------------------------------- state

void MainWindow::showWorkspace(int i) { myTabs->setCurrentIndex(i); }

void MainWindow::paintMark() {
  if (!myMark) return;
  const bool sketching = mySketch && mySketch->active();
  QPixmap pm(44, 44);
  pm.setDevicePixelRatio(2);
  pm.fill(Qt::transparent);
  QPainter g(&pm);
  g.setRenderHint(QPainter::Antialiasing, true);
  g.setPen(Qt::NoPen);
  g.setBrush(QColor(sketching ? theme::kTextOnAcc : theme::kAccentDim));
  g.drawRoundedRect(QRectF(0, 0, 22, 22), 6, 6);
  // The icon, in the other colour of the pair.
  QPixmap ic(28, 28);
  ic.setDevicePixelRatio(2);
  ic.fill(Qt::transparent);
  {
    QPainter t(&ic);
    icons::paintGlyph(t, sketching ? "Create Sketch" : "Box", QRect(0, 0, 14, 14));
    t.setCompositionMode(QPainter::CompositionMode_SourceIn);
    t.fillRect(QRect(0, 0, 14, 14), QColor(sketching ? theme::kAccentDim : theme::kTextOnAcc));
  }
  g.drawPixmap(QPointF(4, 4), ic);
  g.end();
  myMark->setPixmap(pm);
}

// What the design is called: the name it was given (double-click the name
// on the strip), else its file's, else "Untitled".
QString MainWindow::designName() const {
  const QString given = QString::fromStdString(myDoc.prop("title"));
  if (!given.isEmpty()) return given;
  return myPath.isEmpty() ? QString("Untitled") : QFileInfo(myPath).completeBaseName();
}

void MainWindow::renameDesign() {
  if (mySketch->active() || myPanel->running()) { status("Finish first"); return; }
  bool ok = false;
  const QString n = QInputDialog::getText(this, "Rename design", "Name:", QLineEdit::Normal, designName(), &ok).trimmed();
  if (!ok || n.isEmpty() || n == designName()) return;
  if (n.contains('/') || n.contains('\\')) { status("Name cannot have a slash"); return; }
  if (myPath.isEmpty()) {
    // Not saved yet: the name is kept in the design, and is what Save offers.
    applyAndRefresh("Design named " + n, [this, n] { myDoc.setProp("title", n.toStdString()); });
    return;
  }
  // Saved: the design's name IS its folder's and its file's, so they are
  // renamed with it.
  if (myAiPanel->busy()) { status("Wait for the AI to finish"); return; }
  const QString old = myPath;
  if (const QString folder = project::folderFor(myPath); QFileInfo(folder).isDir()) {
    const QString now = QFileInfo(folder).absolutePath() + "/" + n + ".facecad";
    if (QFileInfo::exists(now)) { status("Could not rename: " + QFileInfo(now).fileName() + " exists"); return; }
    myAiPanel->letGo();
    if (!QDir().rename(folder, now)) { status("Could not rename"); return; }
    if (project::isOne(QFileInfo(myPath).absolutePath())) myPath = now + "/" + QFileInfo(myPath).fileName();
  }
  const QFileInfo was(myPath);
  const QString to = was.absolutePath() + "/" + n + "." + (was.suffix().isEmpty() ? QString("fcad") : was.suffix());
  if (QFileInfo::exists(to)) { status("Could not rename: " + QFileInfo(to).fileName() + " exists"); return; }
  if (!QFile::rename(myPath, to)) { status("Could not rename"); return; }
  myPath = to;
  myAiPanel->moved();
  prefs().recentFiles.removeAll(old);
  prefs().addRecent(to);
  // A name given before it was saved would now hide the file's.
  if (!myDoc.prop("title").empty()) myDoc.transact("design name", [this] { myDoc.setProp("title", ""); });
  refreshAll();
  status(QString("Renamed to %1").arg(QFileInfo(to).fileName()));
}

// A soft shadow under a floating card, so it sits above the canvas rather
// than being cut into it.
void MainWindow::liftCard(QWidget* card) {
  // A card drawn with Qt Quick casts its own shadow; so does the face of one
  // that has a face (Qml.hpp).
  if (qobject_cast<QQuickWidget*>(card) || card->property("faced").toBool()) return;
  auto* shadow = new QGraphicsDropShadowEffect(card);
  shadow->setBlurRadius(26);
  shadow->setOffset(0, 6);
  shadow->setColor(QColor(22, 32, 43, 44));
  card->setGraphicsEffect(shadow);
}

// The strip along the top: white with a hairline under it, and the accent
// colour edge to edge while a sketch is open.
QString MainWindow::stripSheet() const {
  const bool sketching = mySketch && mySketch->active();
  return QString("#topStrip { background:%1; border-bottom:1px solid %2; }"
                 "#designName { color:%3; font-weight:600; }")
      .arg(sketching ? theme::kAccentDim : theme::kSurface, sketching ? theme::kAccentDim : theme::kLine,
           sketching ? theme::kTextOnAcc : theme::kText);
}

// ------------------------------------------- sketch tools that have a window
//
// Round, Offset and bringing model edges in are not one click: they have a
// value, and you want to see the result before it is kept. Each opens a small
// card where the command panel sits, with that value in it, a live result in
// the sketch, and OK / Cancel. Enter and Esc do the same from the canvas.

void MainWindow::openSketchPanel(int kind, const QString& title, const QString& hint) {
  if (mySketchPanelKind) closeSketchPanel(!(mySketchPanelKind == 3 && mySketch->bringChosen() == 0));
  if (!mySketchPanel) {
    mySketchPanel = new QFrame(myViewport);
    mySketchPanel->setObjectName("sketchPanel");
    mySketchPanel->setAttribute(Qt::WA_NoMousePropagation, true);
    mySketchPanel->installEventFilter(this);
    liftCard(mySketchPanel);
    mySketchPanel->setFixedWidth(300);
    // Through theme::sheet(), like the cards made with the window: this one
    // is made the first time it is wanted, in the mode of that moment, and
    // changes with the mode from then on.
    theme::sheet(mySketchPanel, [] {
      return QString(
          "#sketchPanel { background:%1; border:1px solid %2; border-radius:14px; }"
          "QLabel { color:%3; }"
          "QLineEdit, QDoubleSpinBox, QComboBox { border-radius:8px; padding:4px 9px; }")
          .arg(theme::kSurface, theme::kLine, theme::kTextDim);
    });
    // The command card's rhythm: 12 round the sheet, 8 between rows.
    auto* col = new QVBoxLayout(mySketchPanel);
    col->setContentsMargins(12, 12, 12, 12);
    col->setSpacing(8);
    mySketchTitle = new QLabel(mySketchPanel);
    theme::sheet(mySketchTitle, [] { return QString("color:%1; font-size:15px; font-weight:600;").arg(theme::kText); });
    col->addWidget(mySketchTitle);
    // What the tool does is the title's tool tip, not a paragraph on the card.
    mySketchHint = new QLabel(mySketchPanel);
    mySketchHint->hide();
    auto* host = new QWidget(mySketchPanel);
    mySketchForm = new QFormLayout(host);
    mySketchForm->setContentsMargins(0, 0, 0, 0);
    mySketchForm->setHorizontalSpacing(10);
    mySketchForm->setVerticalSpacing(8);
    col->addWidget(host);
    mySketchInfo = new QLabel(mySketchPanel);
    mySketchInfo->setWordWrap(true);
    theme::sheet(mySketchInfo, [] { return QString("color:%1; font-size:12px;").arg(theme::kTextDim); });
    col->addWidget(mySketchInfo);
    auto* foot = new QHBoxLayout();
    foot->setSpacing(8);
    auto* cancel = new QPushButton("Cancel", mySketchPanel);
    auto* ok = new QPushButton("OK", mySketchPanel);
    cancel->setToolTip("Esc");
    ok->setToolTip("Enter");
    cancel->setFixedHeight(30);
    ok->setFixedHeight(30);
    ok->setDefault(true);
    foot->addWidget(cancel, 1);
    foot->addWidget(ok, 1);
    col->addLayout(foot);
    connect(ok, &QPushButton::clicked, this, [this] { closeSketchPanel(true); });
    connect(cancel, &QPushButton::clicked, this, [this] { closeSketchPanel(false); });
    connect(mySketch, &SketchSession::panelPicksChanged, this, [this] {
      if (mySketchPanelPicked) mySketchPanelPicked();
      else if (mySketchPanelRefresh) mySketchPanelRefresh();
    });
    // Esc and Enter work with the keyboard in the window as well as on the canvas.
    for (int key : {int(Qt::Key_Escape), int(Qt::Key_Return), int(Qt::Key_Enter)}) {
      auto* sc = new QShortcut(QKeySequence(key), mySketchPanel);
      sc->setContext(Qt::WidgetWithChildrenShortcut);
      connect(sc, &QShortcut::activated, this, [this, key] { closeSketchPanel(key != Qt::Key_Escape); });
    }
    // Drawn with Qt Quick, by a face that lies over it (Qml.hpp), as the
    // command panel is: the sheet and its shadow, the words and Cancel / OK;
    // what is typed into, chosen from or ticked is the real widget, seen
    // through a hole in the sheet.
    new SheetFace(mySketchPanel, 14);
  }
  mySketchPanelPicked = nullptr;
  while (mySketchForm->rowCount() > 0) mySketchForm->removeRow(0);
  mySketchTitle->setText(title);
  mySketchTitle->setToolTip(hint);
  mySketchInfo->clear();
  mySketchPanelKind = kind;
  mySketch->beginScratch();
  mySketchPanel->show();
  mySketchPanel->raise();
  placeFloating();
  // Once more when the rows the caller is about to add have appeared.
  QTimer::singleShot(0, this, [this] { placeFloating(); });
}

void MainWindow::closeSketchPanel(bool keep) {
  if (!mySketchPanelKind) return;
  // Of the model edges on offer, the chosen ones stay.
  if (keep && mySketchPanelKind == 3) mySketch->keepChosenOnly();
  mySketchPanelKind = 0;
  mySketchPanelRefresh = nullptr;
  mySketchPanelPicked = nullptr;
  mySketch->endScratch(keep);
  if (mySketchPanel) mySketchPanel->hide();
  if (mySketch->active() && mySketch->tool() != SketchTool::Select) mySketch->setTool(SketchTool::Select);
  status(keep ? "Done" : "Cancelled");
  myViewport->refreshCursor();
  myViewport->setFocus();
  myViewport->update();
}

void MainWindow::openFilletPanel() {
  openSketchPanel(1, "Fillet",
                  "Click a corner, or the two lines that meet at it");
  auto* row = new QWidget(mySketchPanel);
  auto* lay = new QHBoxLayout(row);
  lay->setContentsMargins(0, 0, 0, 0);
  auto* radius = new QLineEdit(row);
  radius->setPlaceholderText("Auto");
  radius->setToolTip("Empty: the radius comes from where you click");
  lay->addWidget(radius, 1);
  lay->addWidget(new QLabel(units::name(), row));
  mySketchForm->addRow("Radius", row);
  mySketchPanelRefresh = [this, radius] {
    const int n = mySketch->filletCount();
    mySketchInfo->setText(n == 0 ? QString("Pick corners")
                                 : QString("%1 corner%2").arg(n).arg(n == 1 ? "" : "s"));
    // The first corner shows what radius the click gave: a number to change.
    if (radius->text().isEmpty() && n > 0 && !radius->hasFocus())
      radius->setText(QString::number(units::show(mySketch->lastFilletRadius()), 'f', units::places()));
    myViewport->update();
  };
  // A radius that cannot be used is outlined in the error colour. The outline
  // goes by what is typed, so it can be worked out again at any time -- which
  // is what a change of mode does (theme::sheet).
  auto outline = [radius] {
    bool ok = false;
    const QString t = radius->text();
    const double v = t.toDouble(&ok);
    return (ok && v > 0) || t.trimmed().isEmpty() ? QString() : QString("border:1px solid %1;").arg(theme::kError);
  };
  theme::sheet(radius, outline);
  connect(radius, &QLineEdit::textEdited, this, [this, radius, outline](const QString& t) {
    bool ok = false;
    const double v = t.toDouble(&ok);
    radius->setStyleSheet(outline());
    if (ok && v > 0) mySketch->refillet(units::take(v));
    else if (t.trimmed().isEmpty()) mySketch->refillet(0);
    if (mySketchPanelRefresh) mySketchPanelRefresh();
  });
  mySketchPanelRefresh();
  placeFloating();
}

void MainWindow::openOffsetPanel() {
  openSketchPanel(2, "Offset", "Click curves; joined ones go together");
  auto* dist = new QDoubleSpinBox(mySketchPanel);
  dist->setRange(0.001, 100000);
  dist->setDecimals(units::places());
  dist->setSingleStep(0.5);
  dist->setValue(units::show(2.0));
  dist->setSuffix(units::suffix());
  mySketchForm->addRow("Distance", dist);
  auto* flip = new QCheckBox("Flip", mySketchPanel);
  mySketchForm->addRow("", flip);
  mySketch->setOffsetPanel(true);
  mySketchPanelRefresh = [this, dist, flip] {
    const int picked = int(mySketch->selection().size());
    const int made = mySketch->offsetPreview(units::take(dist->value()) * (flip->isChecked() ? -1 : 1));
    mySketchInfo->setText(picked == 0 ? QString("Pick curves")
                          : made == 0 ? QString("%1 picked · too far").arg(picked)
                                      : QString("%1 picked").arg(picked));
    myViewport->update();
  };
  connect(dist, &QDoubleSpinBox::valueChanged, this, [this] { if (mySketchPanelRefresh) mySketchPanelRefresh(); });
  connect(flip, &QCheckBox::toggled, this, [this] { if (mySketchPanelRefresh) mySketchPanelRefresh(); });
  mySketchPanelRefresh();
  placeFloating();
}

void MainWindow::openBringInPanel(int what) {
  if (!mySketch->active()) return;
  // Asked for again while it is open (P pressed twice, or another of its
  // three commands chosen from the menu): the window turns to that choice.
  // It used to be closed as if OK had been pressed -- keeping everything on
  // offer -- and opened afresh, which put the same curves in a second time.
  if (mySketchPanelKind == 3 && mySketchPanel) {
    if (auto* which = mySketchPanel->findChild<QComboBox*>()) which->setCurrentIndex(std::clamp(what, 0, 2));
    return;
  }
  if (mySketch->tool() != SketchTool::Select) mySketch->setTool(SketchTool::Select);
  openSketchPanel(3, "Project", "Click edges to keep; none keeps all");
  mySketch->setBringPanel(true);
  auto* which = new QComboBox(mySketchPanel);
  // What a person means by "project": the body as it looks from here -- a
  // cylinder from beside it is a rectangle. Only what lies in the plane, and
  // where the plane cuts the body, are the other two.
  which->addItems({"As seen", "In plane", "Section"});
  which->setCurrentIndex(std::clamp(what, 0, 2));
  mySketchForm->addRow("Edges", which);
  auto* guide = new QCheckBox("Construction", mySketchPanel);
  guide->setChecked(true);
  mySketchForm->addRow("", guide);
  mySketchPanelRefresh = [this, which, guide] {
    const int n = mySketch->bringIn(which->currentIndex(), guide->isChecked());
    mySketch->setBringPanel(true);
    mySketchInfo->setProperty("offered", n);
    mySketchInfo->setText(n == 0 ? QString("None") : QString("%1 offered").arg(n));
    myViewport->update();
  };
  // A click chose one or let it go: say how many, and leave what is on offer alone.
  mySketchPanelPicked = [this] {
    mySketchInfo->setText(QString("%1 offered \u00b7 %2 chosen")
                              .arg(mySketchInfo->property("offered").toInt()).arg(mySketch->bringChosen()));
    myViewport->update();
  };
  connect(which, &QComboBox::currentIndexChanged, this, [this] { if (mySketchPanelRefresh) mySketchPanelRefresh(); });
  // The tick changes what the curves on offer ARE, not which are on offer:
  // the ones already chosen stay chosen.
  connect(guide, &QCheckBox::toggled, this, [this](bool on) { mySketch->setBringConstruction(on); myViewport->update(); });
  mySketchPanelRefresh();
  placeFloating();
  myViewport->setFocus();
}

// ------------------------------------------------- what is on the tool bar

namespace {
// The family a command belongs to in a More menu. A menu of thirty commands
// in a row is a wall; the six kinds of rectangle are one line, "Rectangles",
// that opens onto them. Empty: it stands on its own.
QString familyOf(const QString& n) {
  const QStringList w = n.split(' ');
  auto has = [&](const char* s) { return n.contains(QLatin1String(s)); };
  static const QStringList basic = {"Cylinder", "Sphere", "Torus", "Cone", "Wedge", "Coil"};
  if (has("Slot")) return "Slots";
  if (has("Spline") || has("Conic") || has("Blend Curve")) return "Splines and curves";
  if (has("Rectangle")) return "Rectangles";
  if (has("Circle")) return "Circles";
  if (w.contains("Arc")) return "Arcs";
  if (has("Polygon")) return "Polygons";
  if (w.contains("Text")) return "Text";
  if (has("DXF") || has("SVG")) return "Bring in and send out";
  if (has("Pattern") || n.startsWith("Mirror")) return "Patterns and mirror";
  if (has("Chamfer")) return "Chamfers";
  if (w.contains("Plane")) return "Planes";
  if (w.contains("Axis")) return "Axes";
  if (w.contains("Point")) return "Points";
  if (has("Analysis") || has("Color Cycling")) return "Analysis";
  if (basic.contains(n)) return "Basic shapes";
  if (w.contains("Face") || w.contains("Faces")) return "Faces";
  if (has("Select")) return "Selection";
  return QString();
}
}  // namespace

void MainWindow::setUpBarPages() {
  struct Bar { Toolbar* bar; QString key; };
  std::vector<Bar> bars = {Bar{myModelBar, "solid"}, Bar{mySurfaceBar, "skin"}, Bar{myFormBar, "sculpt"},
                           Bar{mySketchBar, "sketch"}};
  for (const Space& s : mySpaces) bars.push_back(Bar{s.bar, s.tab.toLower()});
  for (const Bar& b : bars) {
    const QStringList captions = b.bar->pages();
    for (int i = 0; i < captions.size(); ++i) {
      if (!b.bar->pageCustomisable(i)) continue;
      BarPage p;
      p.bar = b.bar;
      p.page = i;
      p.key = QString("%1/%2").arg(b.key, captions[i]);
      p.defaults = b.bar->pageActions(i);
      p.all = p.defaults;
      for (QAction* a : b.bar->pageMenu(i)->actions()) {
        if (a->isSeparator()) continue;
        if (a->menu()) p.extras << a;        // a menu of its own (materials, ...): stays as it is
        else if (!p.all.contains(a)) p.all << a;
      }
      myBarPages.push_back(p);
    }
  }
  for (BarPage& p : myBarPages) applyBarPage(p);
  // A right-click on a button of the bar offers to take it off.
  for (const Bar& b : bars)
    connect(b.bar, &Toolbar::buttonContext, this, [this, t = b.bar](QAction* a, QPoint at) {
      for (std::size_t i = 0; i < myBarPages.size(); ++i)
        if (myBarPages[i].bar == t && myBarPages[i].page == t->page() && myBarPages[i].all.contains(a)) {
          pinMenu(i, a, at);
          return;
        }
    });
}

void MainWindow::applyBarPage(BarPage& p) {
  // On the bar: what was chosen for this page, else what it comes with.
  QList<QAction*> pins;
  if (prefs().barPins.contains(p.key)) {
    for (const QString& name : prefs().barPins.value(p.key))
      for (QAction* a : p.all)
        if (a->objectName() == name && !pins.contains(a)) pins << a;
  } else {
    pins = p.defaults;
  }
  if (pins != p.bar->pageActions(p.page)) p.bar->setPageActions(p.page, pins);

  // Under More: everything else, kinds of the same thing folded into one line.
  QMenu* m = p.bar->pageMenu(p.page);
  for (QAction* a : m->actions()) {
    m->removeAction(a);
    if (a->property("barOwn").toBool()) a->deleteLater();
  }
  for (QMenu* f : p.families) f->deleteLater();
  p.families.clear();

  // More holds EVERY command of the page, the ones on the bar too: it is the
  // full list, and where a command is pinned or unpinned with a right-click.
  const std::size_t index = std::size_t(&p - myBarPages.data());
  m->setProperty("barPage", int(index));
  m->installEventFilter(this);
  const QList<QAction*> rest = p.all;
  QHash<QString, int> count;
  for (QAction* a : rest) ++count[familyOf(a->objectName())];
  QHash<QString, QMenu*> sub;
  for (QAction* a : rest) {
    const QString fam = familyOf(a->objectName());
    if (fam.isEmpty() || count.value(fam) < 2) { m->addAction(a); continue; }
    if (!sub.contains(fam)) {
      sub[fam] = m->addMenu(fam);
      sub[fam]->setProperty("barPage", int(index));
      sub[fam]->installEventFilter(this);
      p.families << sub[fam];
    }
    sub[fam]->addAction(a);
  }
  auto rule = [m] { m->addSeparator()->setProperty("barOwn", true); };
  if (!p.extras.isEmpty()) {
    if (!rest.isEmpty()) rule();
    for (QAction* a : p.extras) m->addAction(a);
  }
  placeFloating();
}

// Right-click a command, on the bar or under More: pin it to the bar, or
// take it off. `at` is where the little menu opens.
void MainWindow::pinMenu(std::size_t index, QAction* a, const QPoint& at) {
  if (index >= myBarPages.size() || !a) return;
  BarPage& p = myBarPages[index];
  if (!p.all.contains(a)) return;
  const bool on = p.bar->pageActions(p.page).contains(a);
  QMenu pop(this);
  QAction* act = pop.addAction(on ? "Unpin from the bar" : "Pin to the bar");
  if (pop.exec(at) != act) return;
  // Whatever menu this was asked from closes first: it is about to be rebuilt.
  while (QWidget* w = QApplication::activePopupWidget()) w->close();
  QTimer::singleShot(0, this, [this, index, a, on] {
    BarPage& pg = myBarPages[index];
    QList<QAction*> pins = pg.bar->pageActions(pg.page);
    if (on) pins.removeAll(a); else pins << a;
    QStringList names;
    for (QAction* x : pins) names << x->objectName();
    prefs().barPins[pg.key] = names;
    prefs().save();
    applyBarPage(pg);
    status(a->text() + (on ? " unpinned" : " pinned"));
  });
}

// Where the floating cards sit over the canvas: the tool bar along the bottom
// in the middle, the contents tree top left, the command panel top right.
// Each is as big as what it holds and no bigger; none is allowed off the
// canvas, and the two side cards stop short of the tool bar when the window
// is narrow enough for them to meet it.
void MainWindow::placeFloating() {
  if (!myDock || !myBrowser || !myPanel) return;
  // (Some of what is placed is placed by the model: once the rebuild in the
  // background is over.)
  if (held("placeFloating", [this] { placeFloating(); })) return;
  const int m = 12;
  const QSize v = myViewport->size();
  if (v.width() < 50 || v.height() < 50) return;

  Toolbar* bar = mySketch && mySketch->active() ? mySketchBar : workspaceBar();
  // The bar is as wide as its page; a window narrower than that scrolls it
  // sideways (the chevrons at its ends).
  bar->adjustSize();
  const int dockW = std::min(std::max(bar->width(), bar->sizeHint().width()) + 22, v.width() - 2 * m);
  const int dockH = bar->height() + 14 + 2;
  const QRect dock((v.width() - dockW) / 2, v.height() - dockH - m, dockW, dockH);
  myDock->setGeometry(dock);
  myDock->raise();
  myViewport->setBottomInset(dockH + m);

  auto bottomFor = [&](int left, int right) {
    return (right > dock.left() - m && left < dock.right() + m) ? dock.top() - m : v.height() - m;
  };

  int x = m;
  if (myBrowser->isVisibleTo(myViewport)) {
    const int h = std::min(myBrowser->wantedHeight(), bottomFor(m, m + myBrowser->width()) - m);
    myBrowser->setGeometry(m, m, myBrowser->width(), std::max(38, h));
    x = m + myBrowser->width() + m;
  }
  if (myInspect) myInspect->move(x, m);
  if (myFree && myFree->isVisibleTo(myViewport)) {
    // What can still move, under the contents tree.
    const int top = myBrowser->isVisibleTo(myViewport) ? myBrowser->geometry().bottom() + 1 + m : m;
    myFree->setGeometry(m, top, myFree->width(), myFree->wantedHeight());
    myFree->raise();
  }
  if (myConCard && myConCard->isVisibleTo(myViewport)) {
    // What is on the one selected, under that.
    const int top = (myFree->isVisibleTo(myViewport)      ? myFree->geometry().bottom() + 1
                     : myBrowser->isVisibleTo(myViewport) ? myBrowser->geometry().bottom() + 1 : 0) + m;
    const int h = myConCard->wantedHeight();
    myConCard->setGeometry(m, std::max(m, std::min(top, bottomFor(m, m + myConCard->width()) - h)), myConCard->width(), h);
    myConCard->raise();
  }
  if (myGuardCard && myGuardCard->isVisibleTo(myViewport)) {
    // The guards, in the same place when no sketch is open.
    const int top = myBrowser->isVisibleTo(myViewport) ? myBrowser->geometry().bottom() + 1 + m : m;
    myGuardCard->setGeometry(m, top, myGuardCard->width(), myGuardCard->wantedHeight());
    myGuardCard->raise();
  }

  if (mySketchPanel && mySketchPanel->isVisibleTo(myViewport)) {
    // As tall as its rows need at this width (its hint wraps).
    const int w = mySketchPanel->width();
    mySketchPanel->layout()->activate();
    const int h = std::max(mySketchPanel->sizeHint().height(), mySketchPanel->layout()->totalHeightForWidth(w));
    mySketchPanel->setGeometry(v.width() - w - m, prefs().viewCube ? 160 : m, w, h);
    mySketchPanel->raise();
  }
  if (myPanel->isVisibleTo(myViewport)) {
    // Under the view cube (and its arrows) when that is shown: it stays clickable.
    const int top = prefs().viewCube ? 160 : m;
    const int left = v.width() - myPanel->width() - m;
    const int h = std::min(myPanel->wantedHeight(), bottomFor(left, v.width() - m) - top);
    myPanel->setGeometry(left, top, myPanel->width(), std::max(160, h));
    myPanel->raise();
  }
  placeAssist();
  placeViews();
}

// ------------------------------------------------------------ helping cards

namespace {

// Where on the canvas a card goes so that it sits beside `at` and all of it
// is on the canvas.
QPoint beside(const QPointF& at, const QSize& card, const QSize& canvas, int topMin, int bottomMax) {
  int x = int(at.x()) + 22, y = int(at.y()) - card.height() - 22;
  if (x + card.width() > canvas.width() - 12) x = int(at.x()) - card.width() - 22;
  if (y < topMin) y = int(at.y()) + 22;
  x = std::clamp(x, 12, std::max(12, canvas.width() - card.width() - 12));
  y = std::clamp(y, topMin, std::max(topMin, bottomMax - card.height()));
  return QPoint(x, y);
}

// The kind of constraint a constraint tool makes, to tell whether what is
// selected has it already. (Only the ones that is simple for.)
bool makes(SketchTool t, fc::sketch::ConstraintType c) {
  using C = fc::sketch::ConstraintType;
  switch (t) {
    case SketchTool::ConPerpendicular: return c == C::Perpendicular;
    case SketchTool::ConParallel:      return c == C::Parallel;
    case SketchTool::ConEqual:         return c == C::Equal;
    case SketchTool::ConTangent:       return c == C::Tangent;
    case SketchTool::ConHorizVert:     return c == C::Horizontal || c == C::Vertical;
    case SketchTool::ConMidpoint:      return c == C::Midpoint;
    case SketchTool::ConSymmetry:      return c == C::Symmetric;
    default:                           return false;
  }
}

QString degreesOff(double off) {
  const double r = std::round(off * 10.0) / 10.0;
  return r < 0.05 ? QString() : QString::number(r) + QString::fromUtf8("\u00B0 off");
}

}  // namespace

void MainWindow::updateAssist() {
  if (!mySelPill || !myTimeline) return;
  if (held("updateAssist", [this] { updateAssist(); })) return;
  const bool sketching = mySketch->active(), running = myPanel->running();
  const bool busy = running || myMeasuring || myViewport->pickingPlane() || (myAppearance && myAppearance->isOpen());

  // The model: tools for what is selected, beside it.
  QList<QAction*> tools;
  if (!sketching && !busy) {
    bool faces = false, edges = false, profiles = false, bodies = false;
    for (const auto& k : myViewport->selectionKeys()) {
      if (refs::isProfile(k) || refs::isSketch(k)) profiles = true;
      else if (refs::isBody(k)) bodies = true;
      else if (refs::isCell(k) && k.kind == fc::Kind::Face) faces = true;
      else if (refs::isCell(k) && k.kind == fc::Kind::Edge) edges = true;
    }
    auto add = [&](std::initializer_list<const char*> names) {
      for (const char* n : names)
        if (QAction* a = action(n); a && a->isEnabled() && !tools.contains(a)) tools << a;
    };
    if (profiles) add({"Extrude", "Revolve"});
    if (faces)    add({"Create Sketch", "Press Pull", "Shell", "Look At"});
    if (edges)    add({"Fillet", "Chamfer"});
    if (bodies)   add({"Shell", "Appearance", "Part"});
    // Two things of the model: the distance between them can be pinned.
    {
      const auto& keys = myViewport->selectionKeys();
      if (keys.size() == 2 && refs::isCell(keys[0]) && refs::isCell(keys[1])) add({"Guard"});
      // ...and, in a design that has parts, the two can be the references of a fit.
      if (keys.size() == 2 && refs::isCell(keys[0]) && refs::isCell(keys[1]) && !myDoc.parts().empty()) add({"Part Fit"});
    }
    if (!tools.isEmpty()) tools << myMoreAct;
  }
  mySelPill->setActions(tools);
  mySelPill->setVisible(!tools.isEmpty());

  // The sketch: the constraints that fit what is selected, the likeliest
  // first; and what can still move.
  QList<QAction*> cons;
  QAction* first = nullptr;
  QString note;
  std::vector<std::pair<std::uint64_t, QString>> loose;
  std::vector<fc::sketch::ConstraintId> onIt;
  fc::sketch::EntityId onWhat = 0;
  int dof = 0;
  if (auto* sk = sketching ? mySketch->sketch() : nullptr) {
    using G = fc::sketch::GeomType;
    struct Item { fc::sketch::EntityId id; int part; char kind; };
    std::vector<Item> items;
    if (mySketch->tool() == SketchTool::Select && !mySketchPanelKind && !mySketch->dragging()) {
      for (const auto& [id, part] : mySketch->pointSelection()) items.push_back({id, part, 'P'});
      for (const auto id : mySketch->selection())
        if (const auto* e = sk->entity(id))
          items.push_back({id, -1, e->type == G::Point ? 'P' : e->type == G::Line ? 'L'
                                   : e->type == G::Circle || e->type == G::Arc ? 'C' : 'O'});
    }
    int nL = 0, nC = 0, nP = 0, nO = 0;
    for (const Item& it : items) (it.kind == 'L' ? nL : it.kind == 'C' ? nC : it.kind == 'P' ? nP : nO)++;
    // Which of them it has already: not offered again.
    auto has = [&](SketchTool t) {
      for (const auto& c : sk->constraints()) {
        if (!makes(t, c.type) || c.operands.size() != items.size()) continue;
        bool all = true;
        for (const Item& it : items)
          if (std::find(c.operands.begin(), c.operands.end(), it.id) == c.operands.end()) all = false;
        if (all) return true;
      }
      return false;
    };
    auto offer = [&](std::initializer_list<SketchTool> list) {
      for (SketchTool t : list) {
        if (has(t)) continue;
        for (auto& ta : myToolActions) if (ta.first == t && !cons.contains(ta.second)) cons << ta.second;
      }
    };
    auto of = [&](SketchTool t) -> QAction* {
      for (auto& ta : myToolActions) if (ta.first == t && cons.contains(ta.second)) return ta.second;
      return nullptr;
    };
    // The angle a line makes with +u, 0 to 180.
    auto lineAngle = [&](fc::sketch::EntityId id, double& a) {
      double x0, y0, x1, y1;
      if (!sk->pointAt(id, 0, x0, y0) || !sk->pointAt(id, 1, x1, y1)) return false;
      a = std::fmod(std::atan2(y1 - y0, x1 - x0) * 180.0 / M_PI + 360.0, 180.0);
      return true;
    };
    const std::size_t n = items.size();
    if (nO == 0 && n == 1 && nL == 1) {
      offer({SketchTool::ConHorizVert});
      double a = 0;
      if (lineAngle(items[0].id, a)) {
        const double off = std::min({a, std::abs(a - 90.0), 180.0 - a});
        if (off <= 10.0) { first = of(SketchTool::ConHorizVert); if (first) note = degreesOff(off); }
      }
    } else if (nO == 0 && n == 1 && nP == 1) {
      offer({SketchTool::ConFix});
    } else if (nO == 0 && n == 2 && nL == 2) {
      offer({SketchTool::ConPerpendicular, SketchTool::ConParallel, SketchTool::ConEqual, SketchTool::ConCollinear});
      double a = 0, b = 0;
      if (lineAngle(items[0].id, a) && lineAngle(items[1].id, b)) {
        double between = std::abs(a - b);
        if (between > 90.0) between = 180.0 - between;       // 0 parallel .. 90 square
        if (between >= 80.0)      { first = of(SketchTool::ConPerpendicular); if (first) note = degreesOff(90.0 - between); }
        else if (between <= 10.0) { first = of(SketchTool::ConParallel);      if (first) note = degreesOff(between); }
      }
    } else if (nO == 0 && n == 2 && nL == 1 && nC == 1) {
      offer({SketchTool::ConTangent});
      first = of(SketchTool::ConTangent);
    } else if (nO == 0 && n == 2 && nC == 2) {
      offer({SketchTool::ConConcentric, SketchTool::ConEqual, SketchTool::ConTangent});
    } else if (nO == 0 && n == 2 && nP == 2) {
      offer({SketchTool::ConCoincident});
      first = of(SketchTool::ConCoincident);
    } else if (nO == 0 && n == 2 && nP == 1 && nL == 1) {
      offer({SketchTool::ConCoincident, SketchTool::ConMidpoint});
    } else if (nO == 0 && n == 2 && nP == 1 && nC == 1) {
      offer({SketchTool::ConCoincident});
    } else if (nO == 0 && n == 3) {
      offer({SketchTool::ConSymmetry});
    }
    // Where it goes: beside the middle of what is selected.
    double su = 0, sv = 0;
    int got = 0;
    for (const Item& it : items) {
      double u = 0, v = 0, u1 = 0, v1 = 0;
      bool ok = false;
      if (it.kind == 'L' && sk->pointAt(it.id, 0, u, v) && sk->pointAt(it.id, 1, u1, v1)) { u = (u + u1) / 2; v = (v + v1) / 2; ok = true; }
      else if (it.kind == 'C') ok = sk->pointAt(it.id, 2, u, v) || sk->pointAt(it.id, 0, u, v);
      else if (it.kind == 'P') ok = sk->pointAt(it.id, std::max(0, it.part), u, v);
      if (ok) { su += u; sv += v; ++got; }
    }
    if (got) { myConU = su / got; myConV = sv / got; } else cons.clear();

    // A constraint was refused: what it would replace, one button for each.
    // (Any one of them given up is enough, so which is asked.)
    const auto& clash = mySketch->conflict();
    if (clash.blame != myReplaceFor) {
      for (QAction* a : myReplaceActs) a->deleteLater();
      myReplaceActs.clear();
      myReplaceFor = clash.blame;
      for (const auto id : myReplaceFor) {
        const auto* c = sk->constraint(id);
        auto* a = new QAction("Replace " + mySketch->constraintKind(id), this);
        const QString icon = c ? constraintIconName(int(c->type)) : QString();
        a->setIcon(icons::get(icon.isEmpty() ? QString("Sketch Dimension") : icon, 32));
        connect(a, &QAction::triggered, this, [this, id] {
          mySketch->replaceConflict(id);
          myViewport->setFocus();
          myViewport->update();
        });
        myReplaceActs << a;
      }
    }
    if (clash.on()) {
      cons = myReplaceActs;
      first = cons.size() == 1 ? cons.front() : nullptr;
      note = "In the way";
      double u = 0, v = 0, su2 = 0, sv2 = 0;
      int k = 0;
      auto put = [&](fc::sketch::EntityId id, int part) {
        if (sk->pointAt(id, part, u, v)) { su2 += u; sv2 += v; ++k; }
      };
      for (const auto& pt : clash.points) put(pt.first, pt.second);
      for (const auto id : clash.curves)
        if (const auto* e = sk->entity(id)) {
          if (e->type == G::Line) { put(id, 0); put(id, 1); }
          else put(id, e->type == G::Point ? 0 : 2);
        }
      if (k) { myConU = su2 / k; myConV = sv2 / k; }
    }
    // One thing selected: what is on it.
    if (items.size() == 1 && !clash.on()) onIt = mySketch->constraintsOn(items[0].id, items[0].part), onWhat = items[0].id;

    const auto& d = mySketch->diagnosis();
    dof = d.dof;
    if (d.dof > 0)
      for (const auto id : d.underConstrained)
        if (const auto* e = sk->entity(id); e && e->projected.empty() && !mySketch->isOrigin(id))
          loose.emplace_back(id, QString::fromStdString(e->name));
  }
  myConPill->setActions(cons, first, note);
  myConPill->setVisible(!cons.isEmpty());
  const bool freeWas = myFree->isVisibleTo(myViewport);
  const int freeH = myFree->wantedHeight();
  const bool cardWas = myConCard->isVisibleTo(myViewport);
  const int cardH = myConCard->wantedHeight();
  myFree->setRows(dof, loose);
  myFree->setVisible(!loose.empty());
  myConRows = onIt;
  {
    std::vector<GuardCard::Row> rows;
    for (const auto id : onIt) rows.push_back({mySketch->constraintRow(id, onWhat), true});
    myConCard->setRows(rows);
    myConCard->setVisible(!rows.empty());
    if (rows.empty() && cardWas && sketching) mySketch->showConstraint(0);
  }
  if (sketching || running) { myStep->hide(); myDone->hide(); }
  updateSizes();
  updatePull();
  updateGaps();
  updateFits(false);
  if (freeWas != !loose.empty() || freeH != myFree->wantedHeight() ||
      cardWas != !onIt.empty() || cardH != myConCard->wantedHeight()) placeFloating();
  else placeAssist();
}

void MainWindow::placeAssist() {
  if (!mySelPill) return;
  if (build::busy()) return;       // placed again at the first paint after the rebuild
  const QSize v = myViewport->size();
  if (v.width() < 50 || v.height() < 50) return;
  const int bottom = myDock ? myDock->geometry().top() - 12 : v.height() - 12;
  placeSizes();
  placeGaps();
  placeGuards();
  placeFits();
  if (myMirrorPill && myMirrorPill->isVisibleTo(myViewport)) {
    const int left = myBrowser->isVisibleTo(myViewport) ? myBrowser->geometry().right() + 13 : 12;
    myMirrorPill->move(left, 12);
    myMirrorPill->raise();
  }
  if (mySelPill->isVisibleTo(myViewport)) {
    QPointF at(v.width() / 2.0, 90);
    const auto& keys = myViewport->selectionKeys();
    if (!keys.empty()) myViewport->screenPointOf(keys.back(), at);
    mySelPill->adjustSize();
    mySelPill->move(beside(at, mySelPill->size(), v, 12, bottom));
    mySelPill->raise();
  }
  if (myConPill->isVisibleTo(myViewport) && mySketch->active()) {
    const QPointF at = myViewport->toScreen(mySketch->plane().to3d(myConU, myConV));
    myConPill->adjustSize();
    myConPill->move(beside(at, myConPill->size(), v, 12, bottom));
    myConPill->raise();
  }
  if (myDone->isVisibleTo(myViewport)) {
    myDone->adjustSize();
    // Beside the tool bar, out of the way of the model; above it when the
    // window is too narrow for that.
    const QRect dock = myDock->geometry();
    if (dock.left() - myDone->width() - 12 >= 12)
      myDone->move(dock.left() - myDone->width() - 12, dock.bottom() - myDone->height() + 1);
    else
      myDone->move((v.width() - myDone->width()) / 2, bottom - myDone->height());
    myDone->raise();
  }
  if (mySearch->isVisibleTo(myViewport)) {
    mySearch->move((v.width() - mySearch->width()) / 2, 56);
    mySearch->raise();
  }
}

void MainWindow::openCommandSearch() {
  QList<QAction*> all;
  for (QAction* a : myActions) if (a->objectName() != "Find Command") all << a;
  mySearch->open(all);
  placeAssist();
}

void MainWindow::showStepCard(fc::FeatureId id) {
  const fc::Feature* f = myDoc.feature(id);
  if (!f || mySketch->active() || myPanel->running()) { myStep->hide(); return; }
  StepCard::Info info;
  info.id = id;
  info.name = QString::fromStdString(f->name);
  info.icon = Timeline::iconFor(f->kind);
  info.off = f->suppressed;
  info.error = QString::fromStdString(f->error);
  info.sub = QString("Step %1 / %2%3").arg(myDoc.indexOf(id) + 1).arg(myDoc.features().size())
                 .arg(f->suppressed ? QString::fromUtf8("  \u00B7  off") : QString());
  // Its sizes, called what its command calls them.
  const cmd::Def* def = nullptr;
  if (auto it = f->props.find("cmd"); it != f->props.end()) def = cmd::Registry::instance().find(QString::fromStdString(it->second));
  for (const auto& q : f->params) {
    if (info.rows.size() >= 3) break;
    QString label;
    if (def) {
      for (const cmd::Input& in : def->inputs)
        if (in.id.toStdString() == q.name && in.kind != cmd::Kind::Enum && in.kind != cmd::Kind::Bool &&
            in.kind != cmd::Kind::Selection && in.kind != cmd::Kind::Text) label = in.label;
      // Only the sizes that are in play: one left at nothing says nothing.
      if (label.isEmpty() || (q.expression.empty() && std::abs(q.value) < 1e-9)) continue;
    } else {
      static const char* const kInternal[] = {"tool", "profile", "op", "u", "v"};
      bool internal = false;
      for (const char* k : kInternal) if (q.name == k) internal = true;
      if (internal) continue;
      label = QString::fromStdString(q.name);
    }
    const QString value = !q.expression.empty() ? QString::fromStdString(q.expression)
                        : q.isAngle ? QString::number(q.value * 180.0 / M_PI, 'g', 6) + QString::fromUtf8("\u00B0")
                        : q.plain   ? QString::number(q.value, 'g', 6)
                                    : units::len(q.value);
    info.rows.emplace_back(label, value);
  }
  if (f->kind == fc::FeatureKind::Sketch && f->sketch)
    info.rows.emplace_back("Curves", QString::number(f->sketch->entities().size()));
  fitStepInfo(*f, info);       // a part or a fit: what it holds, how it moves (Fits.cpp)
  myStep->setInfo(info);
  QRect box = myStepBox;
  if (!box.isValid() || myStepWanted != id) {
    const QRect r = myTimeline->nodeRect(id);
    box = QRect(myTimeline->mapToGlobal(r.topLeft()), r.size());
  }
  const QSize v = myViewport->size();
  const int x = std::clamp(myViewport->mapFromGlobal(box.center()).x() - 44, 8, std::max(8, v.width() - myStep->width() - 8));
  myStep->move(x, v.height() - myStep->height() - 4);
  myStep->show();
  myStep->raise();
}

bool MainWindow::sketchBarShown() const { return myBars->currentWidget() == mySketchScroll; }

QString MainWindow::statusText() const { return myStatus->text(); }

void MainWindow::status(const QString& text) {
  myStatus->setText(text);
  // The dot before it: the accent for what was done, the error colour for
  // what was refused.
  if (myStatusDot) {
    // (The messages are a few words each; these are the words a refusal has.)
    const QString t = text.toLower();
    const bool refused = t.contains("could not") || t.contains("cannot") || t.contains("not be ") ||
                         t.contains("refused") || t.contains("removes nothing") || t.contains("first.") ||
                         t.endsWith(" first") || t.contains("failed") || t.contains("unavailable") ||
                         t.startsWith("no ") || t.startsWith("nothing") || t.startsWith("not ") ||
                         t.startsWith("only ") || t.startsWith("unknown");
    myStatusDot->setStyleSheet(QString("background:%1; border-radius:4px;")
                                   .arg(text.isEmpty() ? "transparent" : refused ? theme::kError : theme::kAccent));
    // (For the face that draws the status line: which of the two it is.)
    myStatusDot->setProperty("dot", text.isEmpty() ? QString() : QString(refused ? "error" : "accent"));
  }
}

void MainWindow::refreshAll() {
  // Everything here is read off the design: not while it is being rebuilt in
  // the background, but as soon as that is over.
  if (held("refreshAll", [this] { refreshAll(); })) return;
  // However the feature went -- undone, deleted -- the sketch it was made
  // from is back on the canvas.
  showFreedSketches();
  // The design has changed under the Appearance card (an undo, a delete):
  // what it last painted is no longer its to paint again.
  if (myAppearance) myAppearance->forgetLast();
  myViewport->rebuildFromDocument();
  myViewport->refreshDatums();
  myTimeline->refresh();
  if (myBrowser) {
    myBrowser->setTitle(designName());
    // An empty design says how to begin, on the canvas where the eye is.
    static const QString kBegin = "Sketch or Box";
    const bool empty = myDoc.features().empty() && !mySketch->active() && !myPanel->running();
    if (empty && myViewport->hint().isEmpty()) myViewport->setHint(kBegin);
    else if (!empty && myViewport->hint() == kBegin) myViewport->setHint(QString());
    if (myNameLabel && !mySketch->active())
      myNameLabel->setText(designName());
    myBrowser->refresh();
  }
  if (QAction* a = action("Undo")) a->setEnabled(mySketch->active() ? mySketch->canUndo() : myDoc.canUndo());
  if (QAction* a = action("Redo")) a->setEnabled(mySketch->active() ? mySketch->canRedo() : myDoc.canRedo());
  setWindowTitle((myPath.isEmpty() ? QString("Untitled") : QFileInfo(myPath).fileName()) + " - facecad");
  updateFacts();
  updatePrint();
  updateMirror();
  updateAssist();
  updateGuards();
  updateFits();
  refreshViews();
}

void MainWindow::applyAndRefresh(const QString& label, const std::function<void()>& edit) {
  const auto rep = myDoc.transact(label.toStdString(), edit);
  if (rep.ok) status(label);
  else status(QString("%1 could not be done: %2")
                  .arg(label, QString::fromStdString(rep.error)));
  refreshAll();
}

void MainWindow::rebuildPluginMenu() {
  myPluginMenu->clear();
  QStringList problems;
  const auto found = plugins::discover(&problems);
  for (const auto& p : found) {
    QAction* a = myPluginMenu->addAction(p.name);
    a->setToolTip(p.description);
    a->setStatusTip(p.description);
    connect(a, &QAction::triggered, this, [this, p] { runPlugin(p); });
  }
  if (found.empty()) myPluginMenu->addAction("No plugins installed")->setEnabled(false);
  for (const QString& why : problems) myPluginMenu->addAction("Not loaded: " + why)->setEnabled(false);
  myPluginMenu->addSeparator();
  myPluginMenu->addAction("Open Plugins Folder", this, [] {
    const QStringList dirs = plugins::folders();
    if (dirs.isEmpty()) return;
    QDir().mkpath(dirs.back());
    QDesktopServices::openUrl(QUrl::fromLocalFile(dirs.back()));
  });
}

void MainWindow::runPlugin(const plugins::Plugin& p) {
  // The plugin is handed the design as it is: an open sketch, a command half
  // done or a rebuild in progress is not that.
  if (mySketch->active() || myPanel->running() || myDoc.previewing() || build::busy()) {
    status("Finish what is open first, then run " + p.name);
    return;
  }
  // The values last used, kept in the design, so a plugin run again starts
  // from where it was left.
  const std::string key = "plugin:" + p.id.toStdString();
  QJsonObject saved;
  if (auto it = myDoc.props().find(key); it != myDoc.props().end())
    saved = QJsonDocument::fromJson(QByteArray::fromStdString(it->second)).object();
  QJsonObject values = plugins::startingValues(p, saved);
  if (!askPluginValues(this, p, values)) return;

  QTemporaryDir tmp;
  if (!tmp.isValid()) { status("Could not make a folder for " + p.name); return; }
  const QString path = tmp.filePath("design.fcad");
  const fc::IoResult w = fc::saveDocument(myDoc, path.toStdString());
  if (!w.ok) { status("Could not hand the design to " + p.name + ": " + QString::fromStdString(w.error)); return; }

  QApplication::setOverrideCursor(Qt::WaitCursor);
  status("Running " + p.name + "...");
  QApplication::processEvents(QEventLoop::ExcludeUserInputEvents);
  const plugins::RunResult r = plugins::run(p, path, values);
  QApplication::restoreOverrideCursor();
  // With the form driven by the self-test there is no one to close a box.
  auto tell = [&](const QString& text, bool problem) {
    if (gPluginDialogOverride) status(text.left(300));
    else if (problem) QMessageBox::warning(this, p.name, text);
    else QMessageBox::information(this, p.name, text);
  };
  if (!r.ok) {
    tell(r.error, true);
    status(p.name + " did not change the design");
    return;
  }
  // Read back whole into a document of its own first: a file that does not
  // read leaves the design exactly as it was.
  fc::Document loaded;
  const fc::IoResult l = fc::loadDocument(path.toStdString(), loaded);
  if (!l.ok) {
    tell("The design " + p.name + " returned could not be read:\n\n" + QString::fromStdString(l.error), true);
    status(p.name + " did not change the design");
    return;
  }
  const std::string kept = QJsonDocument(values).toJson(QJsonDocument::Compact).toStdString();
  // One step: Undo puts back everything the plugin changed.
  applyAndRefresh(p.name, [&] {
    myDoc.clear();
    for (const fc::Feature& f : loaded.features()) myDoc.addFeature(f);
    myDoc.props() = loaded.props();
    myDoc.props()[key] = kept;
    myDoc.setUserParametersForLoad(loaded.userParameters());
    myDoc.setNextId(loaded.nextId());
    // The marker at the end: moved anywhere else, transact() would move the
    // features the plugin added in front of it.
    myDoc.setMarker(0);
  });
  putAwayUsedSketches();
  if (!r.notes.isEmpty()) tell(r.notes.join("\n\n"), false);
}

void MainWindow::onSelectionChanged() {
  if (!myPanel->running()) myFreshSelection = myViewport->hasSelection();
  updateAssist();
  if (myPanel->running()) return;
  if (myMeasuring) { updateMeasure(); return; }
  const auto& keys = myViewport->selectionKeys();
  if (keys.empty()) return;
  // A mesh body selected says what it is made of.
  if (keys.size() == 1 && refs::isBody(keys.front()) && myDoc.body().meshes().count(keys.front().feature))
    status(meshFacts(keys.front().feature));
  else if (keys.size() == 1) status(myViewport->describe(keys.front()));
  else status(QString("%1 selected").arg(keys.size()));
}

void MainWindow::onSketchActive(bool on) {
  myBars->setCurrentWidget(on ? mySketchScroll : workspaceScroll());
  myTabs->setVisible(!on);
  // The strip along the top turns the accent colour and names the sketch.
  {
    const fc::Feature* f = on ? myDoc.feature(mySketch->sketchFeature()) : nullptr;
    // "Sketching Sketch4  on the XY plane": the plane said lighter, after it.
    const QString where = QString::fromStdString(mySketch->plane().label);
    myNameLabel->setText(on ? QString("Sketching %1%2")
                                  .arg(f ? QString::fromStdString(f->name) : QString("a new sketch"),
                                       where.isEmpty() ? QString()
                                           : QString("<span style='font-weight:400'>&nbsp;&nbsp;on %1</span>").arg(where.toHtmlEscaped()))
                            : designName());
    myLeftBar->setOnAccent(on);
    myRightBar->setOnAccent(on);
    myStrip->setStyleSheet(stripSheet());
    paintMark();
    myKey->setVisible(on);
  }
  if (!on && mySketchPanel) { mySketchPanelKind = 0; mySketchPanelRefresh = nullptr; mySketchPanel->hide(); }
  placeFloating();
  myViewport->setGroundGrid(!on && prefs().groundGrid);
  if (on) {
    for (auto& ta : myToolActions) ta.second->setChecked(ta.first == mySketch->tool());
    if (myConstructionAct) myConstructionAct->setChecked(false);
  }
  {
    // A key means one thing at a time: A is the arc while sketching and the
    // Appearance card otherwise. With both actions live the key was
    // ambiguous, and pressing it did neither. So the sketch's tools answer
    // only in a sketch, and whatever shares a key with one of them answers
    // only outside.
    QList<QKeySequence> sketchKeys;
    QList<QAction*> tools;
    auto onlyHere = [&](QAction* a) {
      a->setEnabled(on);
      tools << a;
      if (!a->shortcut().isEmpty()) sketchKeys << a->shortcut();
    };
    for (auto& ta : myToolActions) onlyHere(ta.second);
    onlyHere(myRadialAct);
    if (!on) myRadial->cancel();
    for (QAction* a : actions())
      if (!tools.contains(a) && !a->shortcut().isEmpty() && sketchKeys.contains(a->shortcut())) a->setEnabled(!on);
  }
  refreshAll();
  onSketchChanged();
  myViewport->setFocus();
}

void MainWindow::onSketchChanged() {
  // The tool the session is in and the button that looks pressed must agree,
  // whichever of them changed.
  if (mySketch->active())
    for (auto& ta : myToolActions)
      if (ta.second->isChecked() != (ta.first == mySketch->tool()))
        ta.second->setChecked(ta.first == mySketch->tool());
  if (QAction* a = action("Undo")) a->setEnabled(mySketch->active() ? mySketch->canUndo() : myDoc.canUndo());
  if (QAction* a = action("Redo")) a->setEnabled(mySketch->active() ? mySketch->canRedo() : myDoc.canRedo());

  if (!mySketch->active()) { myChip->clear(); myChip->hide(); myViewport->update(); updateAssist(); return; }
  // How much of the sketch can still move: the one number a sketcher wants
  // all the time.
  const auto& d = mySketch->diagnosis();
  // It is a white pill on the blue strip, in both light and dark, so its
  // colours are fixed ones that read on white.
  QString text; const char* colour = "#55616e";
  if (d.status == fc::sketch::SolveStatus::Conflicting || d.status == fc::sketch::SolveStatus::Failed) {
    text = "Over-constrained"; colour = "#b3261e";
  } else if (!mySketch->sketch() || mySketch->sketch()->entities().empty() ||
             (mySketch->sketch()->entities().size() == 1 && mySketch->isOrigin(mySketch->sketch()->entities().front().id))) {
    // (The origin, where it has been clicked, is a point of the sketch --
    // but a sketch that holds nothing else is still an empty one.)
    text = "Empty sketch";
  } else if (d.dof == 0) {
    text = "Fully constrained"; colour = "#1a7f4b";
  } else {
    text = QString("%1 free").arg(d.dof);
    colour = "#1740b0";
  }
  myChip->setText(text);
  myChip->setStyleSheet(QString("background:#ffffff; color:%1; font-weight:600; font-size:12px;"
                                " border-radius:12px; padding:4px 12px;").arg(colour));
  myChip->show();
  myViewport->refreshCursor();
  myViewport->update();
  updateAssist();
}

SketchPlane MainWindow::planeOf(fc::FeatureId sketch) const {
  const gp_Pln pl = myDoc.sketchPlane(sketch);
  SketchPlane p;
  p.origin = pl.Location();
  p.normal = pl.Axis().Direction();
  p.xdir   = pl.Position().XDirection();
  if (const fc::Feature* f = myDoc.feature(sketch)) p.label = f->name;
  return p;
}

// ----------------------------------------------------------------- commands

void MainWindow::runCommand(const QString& id) {
  const cmd::Def* d = cmd::Registry::instance().find(id);
  if (!d) { status("Unknown command: " + id); return; }
  if (mySketch->active()) { status("Finish the sketch first"); return; }
  closeAppearance();
  if (d->act) { d->act(*this); return; }
  if (!d->build) { status(d->name + " unavailable"); return; }
  if (myViewport->pickingPlane()) myViewport->endPlanePick();
  myPanel->start(*d);
  // Its button on the bar looks armed for as long as its panel is open.
  armCommand(myPanel->running() ? action(d->name) : nullptr);
}

void MainWindow::armCommand(QAction* a) {
  if (myArmed == a) return;
  if (myArmed) {
    QSignalBlocker quiet(myArmed);
    myArmed->setChecked(false);
    myArmed->setCheckable(false);
  }
  myArmed = a;
  if (myArmed) {
    QSignalBlocker quiet(myArmed);
    myArmed->setCheckable(true);
    myArmed->setChecked(true);
  }
  for (Toolbar* t : {myModelBar, mySurfaceBar, myFormBar}) t->update();
  for (const Space& s : mySpaces) s.bar->update();
}

QString MainWindow::workFolder() {
  if (!myDraft.isEmpty()) return myDraft;
  if (!myPath.isEmpty()) return project::folderFor(myPath);
  // Not saved yet: a folder kept for it, which goes with it when it is. It is
  // there the next time as well. Two windows have one each.
  const QString in = draftsFolder();
  for (int n = 1; !myDraftLock; ++n) {
    auto lock = std::make_unique<QLockFile>(QString("%1/%2.lock").arg(in).arg(n));
    lock->setStaleLockTime(0);
    if (!lock->tryLock(0) && lock->error() == QLockFile::LockFailedError) continue;
    myDraftLock = std::move(lock);
    myDraftNumber = n;
  }
  return myDraftNumber == 1 ? in + "/Untitled.facecad" : QString("%1/Untitled %2.facecad").arg(in).arg(myDraftNumber);
}

QString MainWindow::draftsFolder() const {
  const QString own = qEnvironmentVariable("FACECAD_PREFS");       // (the tests)
  const QString in = (own.isEmpty() ? QStandardPaths::writableLocation(QStandardPaths::AppLocalDataLocation)
                                    : QFileInfo(own).absolutePath()) + "/drafts";
  QDir().mkpath(in);
  return in;
}

// The design that was never saved is given up, and what was kept for it.
void MainWindow::freshDraft() {
  if (!myPath.isEmpty() || !myDraft.isEmpty() || myAiPanel->busy()) return;
  const QString f = workFolder();
  if (!QFileInfo(f).isDir()) return;
  myAiPanel->letGo();
  if (!qEnvironmentVariable("FACECAD_PREFS").isEmpty()) QDir(f).removeRecursively();
  else if (!QFile::moveToTrash(f)) QDir().rename(f, f.chopped(8) + QDateTime::currentDateTime().toString(" yyyy-MM-dd HHmmss'.facecad'"));
}

void MainWindow::showAi(bool on) {
  myAiPanel->setVisible(on);
  if (QAction* a = action("AI")) a->setChecked(on);
  if (on) myAiPanel->focusLine(); else myViewport->setFocus();
}

void MainWindow::openRadial() {
  if (!mySketch->active()) return;
  if (myRadial->isVisible()) { myRadial->cancel(); return; }
  QList<Radial::Item> items;
  // Always in this order, so each is always in the same direction.
  for (SketchTool t : {SketchTool::ConHorizVert, SketchTool::ConPerpendicular, SketchTool::ConParallel,
                       SketchTool::ConEqual, SketchTool::ConTangent, SketchTool::ConConcentric,
                       SketchTool::ConFix, SketchTool::ConSymmetry, SketchTool::ConCollinear,
                       SketchTool::ConMidpoint, SketchTool::ConCoincident})
    for (auto& ta : myToolActions) if (ta.first == t) items << Radial::Item{ta.second, mySketch->constraintSuits(t)};
  QPoint at = myViewport->mapFromGlobal(QCursor::pos());
  // (From its button, the cursor is on the bar: in the middle, then.)
  if (!myViewport->rect().contains(at) || myDock->geometry().contains(at)) at = myViewport->rect().center();
  const QKeySequence key = myRadialAct->shortcut();
  myRadial->open(at, items, key.isEmpty() ? 0 : int(key[0].key()));
}

void MainWindow::startSketch() {
  if (mySketch->active()) return;
  if (myPanel->running()) myPanel->cancel();
  closeAppearance();
  // A flat face already selected: sketch on it straight away.
  TopoDS_Shape s;
  if (myViewport->hasSelection() && refs::isCell(myViewport->selectionKey()) &&
      myViewport->selectionKey().kind == fc::Kind::Face && myViewport->selectionShape(s) &&
      s.ShapeType() == TopAbs_FACE) {
    SketchPlane p;
    if (SketchPlane::fromFace(TopoDS::Face(s), p)) {
      const fc::ElementKey face = myViewport->selectionKey();
      myViewport->clearSelection();
      if (mySketch->enterOnFace(p, face)) return;
    }
  }
  // Otherwise ask where: the three origin planes appear, and every flat face
  // is a target.
  myViewport->beginPlanePick();
  myViewport->setHint("Pick a plane");
  status("Pick a plane");
  myViewport->setFocus();
  updateAssist();
}

void MainWindow::finishSketch() {
  if (!mySketch->active()) return;
  if (mySketchPanelKind) closeSketchPanel(!(mySketchPanelKind == 3 && mySketch->bringChosen() == 0));
  const fc::FeatureId id = mySketch->sketchFeature();
  if (myRolledForSketch) { myDoc.setMarker(myMarkerBeforeSketch); myRolledForSketch = false; }
  mySketch->finish();
  // A sketch something is built on goes back out of the way.
  if (!myDoc.dependents(id).empty()) putAwaySketch(id);
  refreshAll();
}

void MainWindow::discardSketch() {
  if (!mySketch->active()) return;
  if (mySketchPanelKind) closeSketchPanel(false);
  if (myRolledForSketch) { myDoc.setMarker(myMarkerBeforeSketch); myRolledForSketch = false; }
  mySketch->discard();
}

void MainWindow::setSketchTool(SketchTool t) {
  if (!mySketch->active()) return;
  // Choosing another tool accepts what the open tool window has done -- but
  // model edges that were only on offer, with none of them chosen, are not
  // something that was done: they go.
  if (mySketchPanelKind) closeSketchPanel(!(mySketchPanelKind == 3 && mySketch->bringChosen() == 0));
  mySketch->setTool(t);
  if (t == SketchTool::SketchFillet) openFilletPanel();
  if (t == SketchTool::Offset) openOffsetPanel();
  myViewport->refreshCursor();
  myViewport->setFocus();
  myViewport->update();
}

void MainWindow::editSketch(fc::FeatureId id) {
  if (mySketch->active() || !myDoc.sketchOf(id)) return;
  if (myPanel->running()) myPanel->cancel();
  closeAppearance();
  // Roll the model back to this sketch while it is open, so what is on screen
  // is what the sketch was drawn against.
  const std::size_t at = myDoc.indexOf(id);
  myMarkerBeforeSketch = myDoc.marker();
  myRolledForSketch = false;
  if (at + 1 < myDoc.features().size() && (myDoc.marker() == 0 || myDoc.marker() > at + 1)) {
    myDoc.setMarker(at + 1);
    // Not a state to undo to: left as the undo baseline, one Ctrl+Z after the
    // sketch was finished rolled the model back to the sketch and everything
    // built after it was gone from the screen.
    myDoc.recompute(false);
    myRolledForSketch = true;
  }
  myViewport->setSketchVisible(id, true);
  if (!mySketch->reopen(id, planeOf(id))) status("Could not open sketch");
}

QString MainWindow::sketchStateText() const { return myChip ? myChip->text() : QString(); }

void MainWindow::editFeature(fc::FeatureId id) {
  const fc::Feature* f = myDoc.feature(id);
  if (!f) return;
  closeAppearance();
  if (f->kind == fc::FeatureKind::Sketch) { editSketch(id); return; }
  if (f->kind == fc::FeatureKind::Canvas) { editCanvas(id); return; }
  if (f->kind == fc::FeatureKind::Form) {
    myTabs->setCurrentIndex(2);
    status("Use the Form tools");
    return;
  }
  if (f->kind == fc::FeatureKind::Import) {
    status(QString("%1 is imported").arg(QString::fromStdString(f->name)));
    return;
  }
  if (mySketch->active()) { status("Finish the sketch first"); return; }
  if (!myPanel->edit(id))
    status(QString("%1: nothing to edit").arg(QString::fromStdString(f->name)));
}

void MainWindow::deleteFeature(fc::FeatureId id) {
  const fc::Feature* f = myDoc.feature(id);
  if (!f || mySketch->active() || myPanel->running()) return;
  const QString name = QString::fromStdString(f->name);
  // By name: what is about to go with it is the user's to see, not a count.
  QStringList also;
  for (fc::FeatureId d : myDoc.removedWith(id))
    if (const fc::Feature* g = myDoc.feature(d)) also << QString::fromStdString(g->name);
  const auto rep = myDoc.transact(("delete " + name).toStdString(), [&] { myDoc.removeFeature(id); });
  if (rep.ok) {
    if (also.isEmpty()) status(QString("Deleted %1").arg(name));
    else {
      const QString list = also.size() <= 4 ? also.join(", ") : also.mid(0, 4).join(", ") + QString(" and %1 more").arg(also.size() - 4);
      status(QString("Deleted %1 + %2").arg(name, list));
    }
  }
  else
    status(QString("%1 cannot be deleted: %2").arg(name, QString::fromStdString(rep.error)));
  refreshAll();
}

void MainWindow::showParameters() {
  if (myPanel->running()) myPanel->cancel();
  ParametersDialog dlg(myDoc, this);
  connect(&dlg, &ParametersDialog::documentChanged, this, [this] { refreshAll(); });
  dlg.exec();
  refreshAll();
}

void MainWindow::showFeatureMenu(fc::FeatureId id, const QPoint& globalPos) {
  const fc::Feature* f = myDoc.feature(id);
  if (!f) return;
  QMenu menu(this);
  const QString name = QString::fromStdString(f->name);
  menu.addAction(f->kind == fc::FeatureKind::Sketch ? "Edit Sketch" : "Edit Feature", this,
                 [this, id] { editFeature(id); });
  if (f->kind == fc::FeatureKind::Canvas)
    menu.addAction("Calibrate", this, [this, id] { closeAppearance(); editCanvas(id, true); });
  // Grouping: a run of features from here to the one picked next.
  menu.addAction("Rename...", this, [this, id, name] {
    bool ok = false;
    const QString n = QInputDialog::getText(this, "Rename", "Name:", QLineEdit::Normal, name, &ok);
    if (!ok || n.trimmed().isEmpty()) return;
    applyAndRefresh("Renamed to " + n.trimmed(), [this, id, n] {
      myDoc.renameFeature(id, n.trimmed().toStdString());
    });
  });
  menu.addSeparator();
  menu.addAction(f->suppressed ? "Turn On" : "Turn Off", this, [this, id, name] {
    const bool now = !myDoc.feature(id)->suppressed;
    applyAndRefresh(QString(now ? "Turned off " : "Turned on ") + name, [this, id, now] {
      if (fc::Feature* g = myDoc.feature(id)) g->suppressed = now;
    });
  });
  menu.addAction("Roll back to here", this, [this, id, name] {
    const std::size_t at = myDoc.indexOf(id) + 1;
    applyAndRefresh("Rolled back to " + name, [this, at] {
      myDoc.setMarker(at >= myDoc.features().size() ? 0 : at);
    });
  });
  if (f->kind == fc::FeatureKind::Sketch) {
    const bool vis = myViewport->sketchVisible(id);
    menu.addAction(vis ? "Hide Sketch" : "Show Sketch", this,
                   [this, id, vis] { myViewport->setSketchVisible(id, !vis); myBrowser->refresh(); });
  }
  menu.addSeparator();
  menu.addAction("Delete", this, [this, id] { deleteFeature(id); });
  menu.exec(globalPos);
}

void MainWindow::showContextMenu(const QPoint& globalPos) {
  if (myPanel->running()) {
    // A command is collecting picks: what a right click can do for it.
    QMenu menu(this);
    const QPoint at = myViewport->mapFromGlobal(globalPos);
    menu.addAction("Pick What Is Behind...", this, [this, at] { selectOtherAt(at); });
    menu.addSeparator();
    menu.addAction("OK", this, [this] { myPanel->accept(); });
    menu.addAction("Cancel", this, [this] { myPanel->cancel(); });
    menu.exec(globalPos);
    return;
  }
  QMenu menu(this);
  if (mySketch->active()) {
    menu.addAction("Finish Sketch", this, [this] { finishSketch(); });
    if (QAction* a = action("Finish with AutoConstrain")) menu.addAction(a);
    menu.addSeparator();
    menu.addAction(myRadialAct);
    for (const char* n : {"Select", "Line", "2-Point Rectangle", "Center Diameter Circle",
                          "Sketch Dimension", "Trim"})
      if (QAction* a = action(n)) menu.addAction(a);
    menu.exec(globalPos);
    return;
  }
  const auto& keys = myViewport->selectionKeys();
  bool faces = false, edges = false, profiles = false;
  for (const auto& k : keys) {
    if (refs::isProfile(k)) profiles = true;
    else if (refs::isCell(k) && k.kind == fc::Kind::Face) faces = true;
    else if (refs::isCell(k) && k.kind == fc::Kind::Edge) edges = true;
  }
  // What makes sense for what is selected comes first.
  if (profiles) for (const char* n : {"Extrude", "Revolve"}) if (QAction* a = action(n)) menu.addAction(a);
  if (faces) for (const char* n : {"Create Sketch", "Press Pull", "Shell", "Fillet"}) if (QAction* a = action(n)) menu.addAction(a);
  if (edges) for (const char* n : {"Fillet", "Chamfer"}) if (QAction* a = action(n)) menu.addAction(a);
  if (!menu.isEmpty()) menu.addSeparator();
  if (keys.empty()) for (const char* n : {"Create Sketch", "Extrude"}) if (QAction* a = action(n)) menu.addAction(a);
  if (faces) if (QAction* a = action("Look At")) menu.addAction(a);
  if (!myDoc.body().isNull()) if (QAction* a = action("Appearance")) menu.addAction(a);
  for (const char* n : {"Fit", "Home View", "Find Command"}) if (QAction* a = action(n)) menu.addAction(a);
  menu.addSeparator();
  const QPoint at = myViewport->mapFromGlobal(globalPos);
  menu.addAction("Pick What Is Behind...", this, [this, at] { selectOtherAt(at); });
  for (const char* n : {"Select All", "Invert Selection"}) if (QAction* a = action(n)) menu.addAction(a);
  menu.addAction(myIsolated ? "Unisolate" : "Isolate", this, [this] { isolateSelection(!myIsolated); });
  menu.exec(globalPos);
}

// ------------------------------------------------------------- undo / redo

void MainWindow::doUndo() {
  if (myPanel->running()) { myPanel->cancel(); return; }
  // Inside a sketch, undo means the last SKETCH edit. Falling through to the
  // document would roll back the whole sketch when only the last line was
  // wanted back.
  if (mySketch->active()) {
    if (!mySketch->undo()) status("Nothing to undo");
    myViewport->update();
    onSketchChanged();
    return;
  }
  if (!myDoc.canUndo()) { status("Nothing to undo"); return; }
  const QString what = QString::fromStdString(myDoc.undoLabel());
  myDoc.undo();
  refreshAll();
  status("Undid: " + what);
}

// A sketch that was put out of the way when a feature was made from it is
// shown again once nothing is made from it: undo an extrude and the profile
// it was made from is back on the canvas to be picked again, not hidden with
// nothing to say where it went.
void MainWindow::putAwaySketch(fc::FeatureId sketch) {
  if (std::find(myPutAway.begin(), myPutAway.end(), sketch) == myPutAway.end()) myPutAway.push_back(sketch);
  if (myViewport->sketchVisible(sketch)) myViewport->setSketchVisible(sketch, false);
}

void MainWindow::putAwayUsedSketches() {
  for (const auto& f : myDoc.features()) {
    if (f.profileOf) putAwaySketch(f.profileOf);
    // (0 is no sketch: a sweep whose path is on the body has none for it.)
    for (fc::FeatureId p : f.profiles) if (p) putAwaySketch(p);
  }
}

void MainWindow::showFreedSketches() {
  for (auto it = myPutAway.begin(); it != myPutAway.end();) {
    bool used = false, there = false;
    for (const auto& f : myDoc.features()) {
      if (f.id == *it) there = true;
      if (f.profileOf == *it || std::find(f.profiles.begin(), f.profiles.end(), *it) != f.profiles.end()) used = true;
    }
    if (used) { ++it; continue; }
    if (there) myViewport->setSketchVisible(*it, true);
    it = myPutAway.erase(it);
  }
}

void MainWindow::doRedo() {
  if (myPanel->running()) return;
  if (mySketch->active()) {
    if (!mySketch->redo()) status("Nothing to redo");
    myViewport->update();
    onSketchChanged();
    return;
  }
  if (!myDoc.canRedo()) { status("Nothing to redo"); return; }
  const QString what = QString::fromStdString(myDoc.redoLabel());
  myDoc.redo();
  putAwayUsedSketches();                 // the feature is back, and its sketch steps out of the way again
  refreshAll();
  status("Redid: " + what);
}

// --------------------------------------------------------------------- files

void MainWindow::newDesign() {
  if (!confirmDiscard("New Design")) return;
  if (mySketch->active()) discardSketch();
  if (myPanel->running()) myPanel->cancel();
  closeAppearance();
  myPutAway.clear();
  myPanel->forgetSizes();
  dropAutosave();
  const std::string units = prefs().defaultUnits.toStdString();
  applyAndRefresh("New design", [this, units] { myDoc.clear(); if (units != "mm") myDoc.setProp("units", units); });
  myPath.clear();
  freshDraft();
  myAiPanel->opened();
  myNeverSaved = false;
  mySavedMark = designMark();
  syncFromDocument();
  refreshAll();
  myHover->clear();      // what the cursor was over belonged to the old design
  myViewport->setStandardView(0);
}

bool MainWindow::openFile(const QString& given, bool asCopy) {
  const QString path = QFileInfo(given).isDir() ? project::designIn(given) : given;
  if (path.isEmpty()) { status("No design in " + QFileInfo(QDir::cleanPath(given)).fileName()); return false; }
  if (!confirmDiscard("Open")) return false;
  // Into a document of its own first: the sketch or command that is open is
  // let go only once the file is known to open.
  fc::Document opened;
  const fc::IoResult r = fc::loadDocument(path.toStdString(), opened);
  if (!r.ok) {
    status("Could not open: " + QString::fromStdString(r.error) +
           QString());
    return false;
  }
  if (mySketch->active()) discardSketch();
  if (myPanel->running()) myPanel->cancel();
  dropAutosave();
  myDoc = std::move(opened);
  myHover->clear();
  if (asCopy) myPath.clear();
  else {
    myPath = path;
    prefs().addRecent(QFileInfo(path).absoluteFilePath());
  }
  myAiPanel->opened();
  myNeverSaved = asCopy;
  mySavedMark = designMark();
  syncFromDocument();
  myAutosavedRev = myDoc.revision();
  // Sketches that features consume start hidden, as they were when saved.
  // (What was put away in the design before is that design's business, as
  // are the sizes its commands were last used at.)
  closeAppearance();
  myPutAway.clear();
  myPanel->forgetSizes();
  putAwayUsedSketches();
  refreshAll();
  myViewport->fitAll();
  // An autosaved copy newer than the file is work the file does not hold.
  const QFileInfo copy(autosavePath());
  if (!asCopy && copy.exists() && copy.lastModified() > QFileInfo(path).lastModified())
    status("Opened " + QFileInfo(path).fileName() + " · autosave " +
           copy.lastModified().toString("ddd hh:mm") + " is newer");
  else
    status("Opened " + QFileInfo(path).fileName());
  return true;
}

bool MainWindow::saveFile(const QString& path) {
  // A preview is not the design: what a command shows before OK must never
  // reach the file.
  if (myPanel->running() || myDoc.previewing()) {
    status("Finish the command first");
    return false;
  }
  QString p = path;
  if (!p.endsWith(".fcad", Qt::CaseInsensitive)) p += ".fcad";
  // With a sketch reopened the model is rolled back to it: the file holds the
  // user's marker, not that one.
  const std::size_t shown = myDoc.marker();
  if (myRolledForSketch) myDoc.setMarker(myMarkerBeforeSketch);
  const fc::IoResult r = fc::saveDocument(myDoc, p.toStdString());
  const std::size_t mark = designMark();
  if (myRolledForSketch) myDoc.setMarker(shown);
  if (!r.ok) { status("Could not save: " + QString::fromStdString(r.error)); return false; }
  // The autosaved copies are no longer the newest.
  dropAutosave();
  myPath = p;
  myNeverSaved = false;
  mySavedMark = mark;
  prefs().addRecent(QFileInfo(p).absoluteFilePath());
  myAutosavedRev = myDoc.revision();
  refreshAll();
  status("Saved " + QFileInfo(p).fileName());
  return true;
}

// ------------------------------------------------------------------- events

bool MainWindow::eventFilter(QObject* o, QEvent* e) {
  // While the design is being rebuilt in the background nothing below is
  // done: what gets this far then is a repaint, a resize or the camera being
  // moved, and all of what follows reads the design or acts on it. The cards
  // are put where they belong once it is over.
  if (build::busy()) {
    if (o == myViewport && e->type() == QEvent::Resize) placeFloating();   // (held, and done then)
    return QMainWindow::eventFilter(o, e);
  }
  if (e->type() == QEvent::Wheel) {
    // Over a toolbar: the wheel scrolls it sideways.
    auto* vp = qobject_cast<QWidget*>(o);
    auto* sc = vp ? qobject_cast<QScrollArea*>(vp->parentWidget()) : nullptr;
    if (sc && sc->property("sidewaysWheel").toBool()) {
      auto* w = static_cast<QWheelEvent*>(e);
      const int d = w->angleDelta().y() != 0 ? w->angleDelta().y() : w->angleDelta().x();
      sc->horizontalScrollBar()->setValue(sc->horizontalScrollBar()->value() - d);
      return true;
    }
  }
  if (o == myNameLabel && e->type() == QEvent::MouseButtonDblClick) { renameDesign(); return true; }
  if (e->type() == QEvent::MouseButtonPress || e->type() == QEvent::MouseButtonRelease) {
    // A right-click on a command in a More menu pins or unpins it; it does
    // not run the command.
    auto* menu = qobject_cast<QMenu*>(o);
    auto* me = static_cast<QMouseEvent*>(e);
    if (menu && menu->property("barPage").isValid() && me->button() == Qt::RightButton) {
      if (e->type() == QEvent::MouseButtonRelease) {
        QAction* a = menu->actionAt(me->pos());
        if (a && !a->menu() && !a->isSeparator())
          pinMenu(std::size_t(menu->property("barPage").toInt()), a, me->globalPosition().toPoint());
      }
      return true;
    }
  }
  // A card is placed again when it appears and whenever what is in it changes
  // size -- rows added to one that is already showing become visible a moment
  // later, and it has to be measured then, not before.
  if ((o == myViewport && e->type() == QEvent::Resize) ||
      ((o == myPanel || (mySketchPanel && o == mySketchPanel)) &&
       (e->type() == QEvent::Show || e->type() == QEvent::LayoutRequest)))
    placeFloating();
  if (o == myViewport && e->type() == QEvent::Paint && mySelPill &&
      (mySelPill->isVisible() || myConPill->isVisible() || !mySizes.empty() || !myGaps.empty() || !myGuards.empty()))
    placeAssist();
  // The figure Alt shows, clicked: that distance is pinned as a guard, in a
  // tiny field where its limit is typed.
  if (o == myViewport && myAltOn && e->type() == QEvent::MouseButtonPress) {
    auto* me = static_cast<QMouseEvent*>(e);
    if (me->button() == Qt::LeftButton && myViewport->measureFigure().contains(me->position())) {
      myGuardPress = true;
      beginGuard(myAltA, myAltB);
      return true;
    }
  }
  if (o == myViewport && e->type() == QEvent::MouseButtonRelease && myGuardPress) {
    myGuardPress = false;
    return true;
  }
  if (myGuardLine && o == myGuardLine && guardFieldOpen()) {
    // Esc, or a click anywhere else: nothing is pinned.
    const bool esc = e->type() == QEvent::KeyPress && static_cast<QKeyEvent*>(e)->key() == Qt::Key_Escape;
    if (esc || e->type() == QEvent::FocusOut) {
      myGuardField->hide();
      if (esc) { myViewport->setFocus(); return true; }
    }
  }
  // Alt held over the model: how far the selected thing is from what the
  // cursor is on. Asked after the canvas has worked out what that is.
  if (o == myViewport && mySelPill &&
      (e->type() == QEvent::MouseMove ||
       ((e->type() == QEvent::KeyPress || e->type() == QEvent::KeyRelease) &&
        static_cast<QKeyEvent*>(e)->key() == Qt::Key_Alt))) {
    // (Alt as these events say it is: the cursor's move carries it, and the
    // key itself going down or up.)
    const bool was = myAltHeld;
    if (e->type() == QEvent::MouseMove) {
      auto* me = static_cast<QMouseEvent*>(e);
      myAltHeld = (me->modifiers() & Qt::AltModifier) != 0;
      myAltCursor = me->position();
    } else {
      myAltHeld = e->type() == QEvent::KeyPress;
    }
    if (myAltOn || myAltHeld || was) QTimer::singleShot(0, this, [this] { updateAltMeasure(); });
  }
  // Z held: the part sliced where the cursor is; the wheel moves the slice.
  if (o == myViewport && (e->type() == QEvent::KeyPress || e->type() == QEvent::KeyRelease)) {
    auto* k = static_cast<QKeyEvent*>(e);
    if (k->key() == Qt::Key_Z && !k->modifiers() && !k->isAutoRepeat()) {
      peek(e->type() == QEvent::KeyPress);
      if (myPeekOn || e->type() == QEvent::KeyRelease) return true;
    } else if (k->key() == Qt::Key_Z && k->isAutoRepeat() && myPeekOn) {
      return true;
    }
  }
  if (o == myViewport && e->type() == QEvent::Wheel && myPeekOn) {
    const int d = static_cast<QWheelEvent*>(e)->angleDelta().y();
    peekScroll(d > 0 ? 1 : d < 0 ? -1 : 0);
    return true;
  }
  if (o == myViewport && e->type() == QEvent::FocusOut && myPeekOn) peek(false);
  if (o == myViewport && e->type() == QEvent::KeyPress) {
    auto* k = static_cast<QKeyEvent*>(e);
    // A sketch tool's window is open: Enter keeps what it did, Esc does not.
    if (mySketchPanelKind) {
      if (k->key() == Qt::Key_Escape) { closeSketchPanel(false); return true; }
      if (k->key() == Qt::Key_Return || k->key() == Qt::Key_Enter) { closeSketchPanel(true); return true; }
    }
    // The constraint offered first for what is selected: Enter applies it.
    if ((k->key() == Qt::Key_Return || k->key() == Qt::Key_Enter) && !k->modifiers() && myConPill &&
        myConPill->isVisible() && myConPill->first() && !myPanel->running()) {
      myConPill->first()->trigger();
      return true;
    }
    // Nothing running, something selected: Enter is the last command again.
    if ((k->key() == Qt::Key_Return || k->key() == Qt::Key_Enter) && !k->modifiers() && !myPanel->running() &&
        !mySketch->active() && !mySketchPanelKind && myPanel->canRepeat() && myViewport->hasSelection() &&
        myFreshSelection) {
      repeatLast();
      return true;
    }
    if (k->key() == Qt::Key_Space && !k->modifiers() && mySearch && !mySearch->isVisible()) {
      openCommandSearch();
      return true;
    }
    // With the canvas focused, Enter and Escape still belong to the command
    // that is running.
    if (myPanel->running()) {
      if (k->key() == Qt::Key_Escape) { myPanel->cancel(); return true; }
      if (k->key() == Qt::Key_Return || k->key() == Qt::Key_Enter) { myPanel->accept(); return true; }
    }
  }
  return QMainWindow::eventFilter(o, e);
}

void MainWindow::closeEvent(QCloseEvent* e) {
  // (Never in the middle of a rebuild: asked again when it is over.)
  if (build::busy()) { e->ignore(); return; }
  if (!confirmDiscard("Close")) { e->ignore(); return; }
  if (myPanel->running()) myPanel->cancel();
  // A clean exit leaves no autosave of its own behind: one that is there next
  // time is from a session that did not end this way.
  dropAutosave();
  QMainWindow::closeEvent(e);
}

// ------------------------------------------------------------------ inspect
//
// These tell you about the model rather than changing it, so they take no
// transaction and leave no undo entry.

// A small panel over the canvas, top left: Measure and Section Analysis use
// it, and it stays while you keep picking.
QFrame* MainWindow::inspectPanel(const QString& title) {
  if (!myInspect) {
    myInspect = new QFrame(myViewport);
    myInspect->setAttribute(Qt::WA_NoMousePropagation, true);
    myInspect->setObjectName("inspect");
    // Made the first time it is wanted, in the mode of that moment; it
    // changes with the mode from then on (theme::sheet).
    theme::sheet(myInspect, [] {
      return QString("#inspect { background:%1; border:1px solid %2; border-radius:14px; }"
                     "QLabel { color:%3; }").arg(theme::kSurface, theme::kLine, theme::kText);
    });
    auto* lay = new QVBoxLayout(myInspect);
    lay->setContentsMargins(12, 10, 12, 12);
    // As big as what the tool puts in it, whenever that changes, and never
    // narrower than its heading needs. (It kept the size it was first shown
    // at, and what was put in it afterwards was cut off.)
    lay->setSizeConstraint(QLayout::SetFixedSize);
    lay->addStrut(260);
    auto* head = new QHBoxLayout;
    myInspectTitle = new QLabel;
    QFont f = myInspectTitle->font();
    f.setBold(true);
    myInspectTitle->setFont(f);
    auto* close = new QPushButton("Close");
    connect(close, &QPushButton::clicked, this, [this] { closeInspect(); });
    head->addWidget(myInspectTitle, 1);
    head->addWidget(close);
    lay->addLayout(head);
    myInspectBody = new QWidget;
    new QVBoxLayout(myInspectBody);
    myInspectBody->layout()->setContentsMargins(0, 0, 0, 0);
    lay->addWidget(myInspectBody);
    // Drawn with Qt Quick, by a face that lies over it (Qml.hpp), as the
    // command panel is; its fields are the real ones, seen through holes.
    new SheetFace(myInspect, 14);
  }
  // A fresh body for the new tool.
  while (QLayoutItem* it = myInspectBody->layout()->takeAt(0)) { if (it->widget()) it->widget()->deleteLater(); delete it; }
  myInspectTitle->setText(title);
  myInspect->setMinimumWidth(280);
  myInspect->show();
  myInspect->raise();
  placeFloating();
  return myInspect;
}

void MainWindow::closeInspect() {
  if (myInspect) myInspect->hide();
  myMeasuring = false;
  myViewport->setMeasureLine(false);
  myViewport->setSection(false);
  myViewport->setHint(QString());
}

void MainWindow::runMeasure() {
  myMeasuring = true;
  inspectPanel("Measure");
  myMeasureText = new QLabel("Pick one or two");
  myMeasureText->setWordWrap(true);
  myMeasureText->setTextInteractionFlags(Qt::TextSelectableByMouse);
  myInspectBody->layout()->addWidget(myMeasureText);
  updateMeasure();
}

void MainWindow::updateMeasure() {
  if (!myMeasuring || !myMeasureText) return;
  auto shapes = myViewport->selectedShapes();
  // (Between parts where they stand: what the fits have moved is measured where it is shown.)
  for (TopoDS_Shape& s : shapes) s = myViewport->asShown(s);
  if (shapes.empty()) {
    myMeasureText->setText("Pick one or two");
    myViewport->setMeasureLine(false);
    return;
  }
  const Measurement m = measureShapes(shapes);
  // What was decided to be measured goes with the number: two faces can
  // reasonably mean several things.
  const QString text = m.ok ? QString("<b>%1</b><br>%2").arg(m.kind, m.text)
                            : QString("%1 - %2").arg(m.kind, m.text);
  myMeasureText->setText(text);
  myLastMeasure = m;
  status(QString("%1: %2").arg(m.kind, m.text));
  if (m.hasLine) myViewport->setMeasureLine(true, gp_Pnt(m.ax, m.ay, m.az), gp_Pnt(m.bx, m.by, m.bz), m.text.section(',', 0, 0));
  else myViewport->setMeasureLine(false);
}

void MainWindow::runAnalysis(int mode) {
  if (myViewport->analysis() == mode) { myViewport->setAnalysis(0); status("Analysis off"); return; }
  gp_Dir pull(0, 0, 1);
  TopoDS_Shape sel;
  if (myViewport->selectionShape(sel) && sel.ShapeType() == TopAbs_FACE) {
    try {
      BRepAdaptor_Surface su(TopoDS::Face(sel));
      if (su.GetType() == GeomAbs_Plane) {
        pull = fc::asItLooks(su.Plane()).Axis().Direction();
        if (sel.Orientation() == TopAbs_REVERSED) pull.Reverse();
      }
    } catch (const Standard_Failure&) {}
  }
  myViewport->setAnalysis(mode, pull, 1.0, 12);
  static const char* const kWhat[] = {"", "Zebra",
                                      "Curvature",
                                      "Draft",
                                      "Accessibility",
                                      "Environment"};
  status(kWhat[std::clamp(mode, 0, 5)]);
}

void MainWindow::runMinimumRadius() {
  if (myDoc.body().isNull()) { status("No body"); return; }
  double best = 1e300;
  gp_Pnt where;
  for (TopExp_Explorer f(myDoc.body().shape(), TopAbs_FACE); f.More(); f.Next()) {
    try {
      const TopoDS_Face face = TopoDS::Face(f.Current());
      BRepAdaptor_Surface su(face);
      if (su.GetType() == GeomAbs_Plane) continue;
      Handle(Geom_Surface) g = BRep_Tool::Surface(face);
      for (int i = 0; i <= 12; ++i)
        for (int j = 0; j <= 12; ++j) {
          const double u = su.FirstUParameter() + (su.LastUParameter() - su.FirstUParameter()) * i / 12;
          const double v = su.FirstVParameter() + (su.LastVParameter() - su.FirstVParameter()) * j / 12;
          GeomLProp_SLProps pr(g, u, v, 2, 1e-7);
          if (!pr.IsCurvatureDefined()) continue;
          const double k = std::max(std::fabs(pr.MaxCurvature()), std::fabs(pr.MinCurvature()));
          if (k > 1e-9 && 1 / k < best) { best = 1 / k; where = pr.Value(); }
        }
    } catch (const Standard_Failure&) {}
  }
  if (best > 1e299) { status("No curved face"); return; }
  myLastMinRadius = best;
  status(QString("Minimum radius %1 at (%2, %3, %4)").arg(units::len(best))
             .arg(units::show(where.X()), 0, 'f', 2).arg(units::show(where.Y()), 0, 'f', 2).arg(units::show(where.Z()), 0, 'f', 2));
}

void MainWindow::runCurvatureComb() {
  std::vector<TopoDS_Shape> edges;
  for (const auto& s : myViewport->selectedShapes()) if (s.ShapeType() == TopAbs_EDGE) edges.push_back(s);
  if (edges.empty() && myViewport->combCount()) { myViewport->setCurvatureCombs({}); status("Combs off"); return; }
  if (edges.empty()) { status("Select curved edges first"); return; }
  myViewport->setCurvatureCombs(edges);
  status(QString("Combs on %1 edge%2")
             .arg(edges.size()).arg(edges.size() == 1 ? "" : "s"));
}

void MainWindow::runMassProperties() {
  {
    // A mesh body has properties of its own kind: the one selected, or the
    // only body there is.
    fc::FeatureId mesh = 0;
    for (const auto& k : myViewport->selectionKeys())
      if (refs::isBody(k) && myDoc.body().meshes().count(k.feature) && !mesh) mesh = k.feature;
    if (!mesh && myDoc.body().isNull() && myDoc.body().meshes().size() == 1) mesh = myDoc.body().meshes().begin()->first;
    if (mesh) { status(meshFacts(mesh)); return; }
  }
  if (myDoc.body().isNull()) { status("No body"); return; }
  const GProp_GProps vol = fc::measuredVolume(myDoc.body().shape());
  const GProp_GProps surf = fc::measuredArea(myDoc.body().shape());
  const gp_Pnt c = vol.CentreOfMass();
  // Mass, body by body, from each body's material (steel when it has none).
  double grams = 0;
  bool anyMaterial = false;
  for (const auto& b : myDoc.bodies()) {
    if (b.mesh) continue;              // the volume and surface above are the exact bodies'
    const GProp_GProps g = fc::measuredVolume(b.shape);
    const Material* m = materialNamed(QString::fromStdString(myDoc.prop("material." + std::to_string(b.id))));
    anyMaterial |= m != nullptr;
    grams += g.Mass() / 1000.0 * (m ? m->density : 7.85);
  }
  myLastMass = grams;
  status(QString("Volume %1    Surface %2    Centre of mass (%3, %4, %5)%6")
             .arg(units::volume(vol.Mass()), units::area(surf.Mass()))
             .arg(units::show(c.X()), 0, 'f', 2).arg(units::show(c.Y()), 0, 'f', 2)
             .arg(units::show(c.Z()), 0, 'f', 2).arg(units::suffix())
         + QString("    Mass %1 %2").arg(grams >= 1000 ? grams / 1000 : grams, 0, 'f', 3)
                                     .arg(grams >= 1000 ? "kg" : "g")
         + (anyMaterial ? QString() : QString(" (as steel)")));
}

void MainWindow::runBoundingBox() {
  if (myDoc.body().isNull() && myDoc.body().meshes().empty()) { status("No body"); return; }
  Bnd_Box b;
  if (!myDoc.body().isNull()) BRepBndLib::Add(myDoc.body().shape(), b);
  // The mesh bodies are part of the design's size: left out, a design of a
  // box and a scan beside it was said to be as big as the box.
  for (const auto& [id, part] : myDoc.body().meshes()) BRepBndLib::Add(part.shown, b);
  if (b.IsVoid()) { status("No extent"); return; }
  Standard_Real xm, ym, zm, xM, yM, zM;
  b.Get(xm, ym, zm, xM, yM, zM);
  status(QString("Overall size  %1 x %2 x %3")
             .arg(units::show(xM - xm), 0, 'f', units::places()).arg(units::show(yM - ym), 0, 'f', units::places())
             .arg(units::len(zM - zm)));
}

void MainWindow::runInterference() {
  if (myDoc.body().isNull()) { status("No body"); return; }
  std::vector<TopoDS_Shape> parts;
  for (TopExp_Explorer e(myDoc.body().shape(), TopAbs_SOLID); e.More(); e.Next())
    parts.push_back(e.Current());
  if (parts.size() < 2) { status("Only one body"); return; }
  double worst = 0;
  int clashes = 0;
  for (std::size_t i = 0; i < parts.size(); ++i)
    for (std::size_t j = i + 1; j < parts.size(); ++j) {
      try {
        BRepAlgoAPI_Common op(parts[i], parts[j]);
        op.Build();
        if (!op.IsDone() || op.Shape().IsNull()) continue;
        GProp_GProps g;
        BRepGProp::VolumeProperties(op.Shape(), g);
        if (g.Mass() > 1e-6) { ++clashes; worst = std::max(worst, g.Mass()); }
      } catch (const Standard_Failure&) {}
    }
  status(clashes ? QString("%1 overlap%2 in %3 bodies · largest %4")
                       .arg(clashes).arg(clashes == 1 ? "" : "s").arg(parts.size()).arg(units::volume(worst))
                 : QString("%1 bodies · no overlap").arg(parts.size()));
}

void MainWindow::runModelStatistics() {
  int faces = 0, edges = 0, solids = 0;
  if (!myDoc.body().isNull()) {
    const TopoDS_Shape& s = myDoc.body().shape();
    for (TopExp_Explorer e(s, TopAbs_FACE);  e.More(); e.Next()) ++faces;
    for (TopExp_Explorer e(s, TopAbs_EDGE);  e.More(); e.Next()) ++edges;
    for (TopExp_Explorer e(s, TopAbs_SOLID); e.More(); e.Next()) ++solids;
  }
  int sketches = 0;
  for (const auto& f : myDoc.features()) if (f.kind == fc::FeatureKind::Sketch) ++sketches;
  // (The mesh bodies are counted too, apart: they are bodies, and not solids.)
  const int meshes = int(myDoc.body().meshes().size());
  status(QString("%1 features (%2 sketches), %3 bod%4, %5 faces")
             .arg(myDoc.features().size()).arg(sketches).arg(solids)
             .arg(solids == 1 ? "y" : "ies").arg(faces) +
         (meshes ? QString(", %1 mesh%2").arg(meshes).arg(meshes == 1 ? "" : "es") : QString()));
}

void MainWindow::runSectionAnalysis() {
  myMeasuring = false;
  myViewport->setMeasureLine(false);
  inspectPanel("Section");
  auto* form = new QWidget;
  auto* f = new QFormLayout(form);
  f->setContentsMargins(0, 0, 0, 0);
  auto* plane = new QComboBox;
  plane->addItems({"XY", "XZ", "YZ", "Selected face"});
  auto* offset = new QDoubleSpinBox;
  offset->setRange(-1e5, 1e5);
  offset->setDecimals(units::places());
  offset->setSuffix(units::suffix());
  auto* slider = new QSlider(Qt::Horizontal);
  slider->setRange(-1000, 1000);
  auto* flip = new QCheckBox("Flip");
  f->addRow("Plane", plane);
  f->addRow("Offset", offset);
  f->addRow("", slider);
  f->addRow("", flip);
  myInspectBody->layout()->addWidget(form);
  // The slider runs across the model's extent along the plane's normal.
  auto range = [this](const gp_Dir& n) {
    double lo = -50, hi = 50;
    if (!myDoc.body().isNull()) {
      Bnd_Box b;
      BRepBndLib::Add(myDoc.body().shape(), b);
      if (!b.IsVoid()) {
        double x0, y0, z0, x1, y1, z1;
        b.Get(x0, y0, z0, x1, y1, z1);
        lo = 1e300; hi = -1e300;
        for (double x : {x0, x1}) for (double y : {y0, y1}) for (double z : {z0, z1}) {
          const double t = x * n.X() + y * n.Y() + z * n.Z();
          lo = std::min(lo, t); hi = std::max(hi, t);
        }
      }
    }
    return std::make_pair(lo, hi);
  };
  auto planeNow = [this, plane, offset, flip]() {
    gp_Pnt o(0, 0, 0);
    gp_Dir n = plane->currentIndex() == 0 ? gp_Dir(0, 0, 1) : plane->currentIndex() == 1 ? gp_Dir(0, 1, 0) : gp_Dir(1, 0, 0);
    if (plane->currentIndex() == 3) {
      gp_Pln pl;
      if (!myViewport->hasSelection() || !myViewport->planeOfKey(myViewport->selectionKey(), pl)) return std::make_pair(false, gp_Pln());
      o = pl.Location(); n = pl.Axis().Direction();
    }
    o.Translate(gp_Vec(n) * units::take(offset->value()));
    if (flip->isChecked()) n.Reverse();
    return std::make_pair(true, gp_Pln(o, n));
  };
  auto apply = [this, planeNow] {
    const auto [ok, pl] = planeNow();
    myViewport->setSection(ok, pl);
    status(ok ? "Section on" : "Pick a flat face first.");
  };
  connect(plane, &QComboBox::currentIndexChanged, this, [=] {
    const gp_Dir n = plane->currentIndex() == 0 ? gp_Dir(0, 0, 1) : plane->currentIndex() == 1 ? gp_Dir(0, 1, 0) : gp_Dir(1, 0, 0);
    const auto [lo, hi] = range(n);
    offset->setValue(units::show((lo + hi) / 2));
    apply();
  });
  connect(offset, &QDoubleSpinBox::valueChanged, this, [=] { apply(); });
  connect(flip, &QCheckBox::toggled, this, [=] { apply(); });
  connect(slider, &QSlider::valueChanged, this, [=](int v) {
    const gp_Dir n = plane->currentIndex() == 0 ? gp_Dir(0, 0, 1) : plane->currentIndex() == 1 ? gp_Dir(0, 1, 0) : gp_Dir(1, 0, 0);
    const auto [lo, hi] = range(n);
    QSignalBlocker b(offset);
    offset->setValue(units::show(lo + (hi - lo) * (v + 1000) / 2000.0));
    apply();
  });
  {
    const auto [lo, hi] = range(gp_Dir(0, 0, 1));
    offset->setValue(units::show((lo + hi) / 2));
  }
  apply();
  mySectionPlane = plane; mySectionOffset = offset; mySectionFlip = flip;
}
