#include "SelfTest.hpp"
#include <QJsonObject>
#include <QTemporaryDir>
#include "SelfTestParts.hpp"

#include "Browser.hpp"
#include "Build.hpp"
#include "CommandPanel.hpp"
#include "AppearancePanel.hpp"
#include <QAbstractButton>
#include "CommandRegistry.hpp"
#include "Icons.hpp"
#include "MainWindow.hpp"
#include "Assist.hpp"
#include "Radial.hpp"
#include "ai/SelfTestAi.hpp"
#include "Standards.hpp"
#include "ParametersDialog.hpp"
#include "Refs.hpp"
#include "Form.hpp"
#include "commands/Frames.hpp"
#include "SketchDXF.hpp"
#include "Interop.hpp"
#include "MeshOps.hpp"
#include "MeshSteps.hpp"
#include "Names.hpp"
#include "CanvasDialog.hpp"
#include "Serialize.hpp"
#include "Preferences.hpp"
#include "SketchSession.hpp"
#include "TextDialog.hpp"
#include "PluginDialog.hpp"
#include "Plugins.hpp"
#include "SketchShape.hpp"
#include "Timeline.hpp"
#include "Toolbar.hpp"
#include "ValueEditor.hpp"
#include "ValueField.hpp"
#include "Viewport.hpp"
#include "Refs.hpp"
#include "Form.hpp"

#include <QAction>
#include <BRep_Tool.hxx>
#include <QDoubleSpinBox>
#include <BRepAdaptor_Curve.hxx>
#include <TopoDS.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <QImage>
#include <set>
#include <QBuffer>
#include <QFileInfo>
#include <QFile>
#include <QApplication>
#include <QCloseEvent>
#include <QMessageBox>
#include <QGuiApplication>
#include <QScreen>
#include <QDir>
#include <QElapsedTimer>
#include <QMouseEvent>
#include <QProcess>
#include <QStandardPaths>
#include <QTabBar>
#include <QTimer>

#include <BRepBndLib.hxx>
#include <BRepGProp.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <Bnd_Box.hxx>
#include <array>
#include <GProp_GProps.hxx>
#include <TopExp_Explorer.hxx>
#include <TopExp.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopTools_IndexedDataMapOfShapeListOfShape.hxx>
#include <TopTools_ListOfShape.hxx>
#include <map>

#include <cmath>
#include <cstdio>
#include <string>

using fc::sketch::ConstraintType;
using fc::sketch::GeomType;

namespace {

int failures = 0;
void check(bool ok, const std::string& what) {
  std::printf("  %-72s %s\n", what.c_str(), ok ? "ok" : "FAIL");
  if (!ok) failures++;
}
void note(const std::string& what) { std::printf("      %s\n", what.c_str()); }
// A section of the test. Every one runs -- unless "--only <words>" follows
// --selftest on the command line: then only the sections whose name has those
// words in it do, which is how one behaviour is tried in seconds and not the
// ten minutes the whole of it takes. (Sections that lean on what an earlier
// one left behind cannot be run alone; the ones that start a new design can.)
bool section(const char* name) {
  static const QString only = [] {
    const QStringList args = QCoreApplication::arguments();
    const int at = int(args.indexOf("--only"));
    return at >= 0 && at + 1 < args.size() ? args[at + 1] : QString();
  }();
  if (!only.isEmpty() && !QString::fromUtf8(name).contains(only, Qt::CaseInsensitive)) return false;
  std::printf("\n-- %s\n", name);
  return true;
}
std::string num(double v) { char b[64]; std::snprintf(b, sizeof b, "%.3f", v); return b; }

void pump(int ms = 20) {
  QElapsedTimer t; t.start();
  do { QApplication::processEvents(QEventLoop::AllEvents, 5); } while (t.elapsed() < ms);
}

double volumeOf(const fc::Document& d) {
  if (d.body().isNull()) return 0;
  GProp_GProps g; BRepGProp::VolumeProperties(d.body().shape(), g); return g.Mass();
}
double topOf(const fc::Document& d) {
  if (d.body().isNull()) return 0;
  Bnd_Box b; BRepBndLib::Add(d.body().shape(), b);
  double x1, y1, z1, x2, y2, z2; b.Get(x1, y1, z1, x2, y2, z2); return z2;
}
int solidsOf(const fc::Document& d) {
  int n = 0;
  if (!d.body().isNull())
    for (TopExp_Explorer e(d.body().shape(), TopAbs_SOLID); e.More(); e.Next()) n++;
  return n;
}

// The mouse, as events delivered to the canvas widget: the same path a real
// pointer takes through the widget's own handlers.
struct Mouse {
  Viewport* vp;
  void send(QEvent::Type type, QPointF p, Qt::MouseButton b, Qt::MouseButtons held,
            Qt::KeyboardModifiers mods) {
    QMouseEvent e(type, p, vp->mapToGlobal(p), b, held, mods);
    QApplication::sendEvent(vp, &e);
    pump(2);
  }
  void move(QPointF p, Qt::KeyboardModifiers m = Qt::NoModifier, Qt::MouseButtons held = Qt::NoButton) {
    send(QEvent::MouseMove, p, Qt::NoButton, held, m);
  }
  void press(QPointF p, Qt::KeyboardModifiers m = Qt::NoModifier) {
    send(QEvent::MouseButtonPress, p, Qt::LeftButton, Qt::LeftButton, m);
  }
  void release(QPointF p, Qt::KeyboardModifiers m = Qt::NoModifier) {
    send(QEvent::MouseButtonRelease, p, Qt::LeftButton, Qt::NoButton, m);
  }
  void click(QPointF p, Qt::KeyboardModifiers m = Qt::NoModifier) {
    move(p, m); press(p, m); release(p, m);
    vp->repaint(); pump(5);
  }
  void drag(QPointF a, QPointF b, Qt::KeyboardModifiers m = Qt::NoModifier, int steps = 10) {
    move(a, m); press(a, m);
    for (int i = 1; i <= steps; ++i) move(a + (b - a) * (double(i) / steps), m, Qt::LeftButton);
    release(b, m);
    vp->repaint(); pump(5);
  }
  void dclick(QPointF p) {
    click(p);
    send(QEvent::MouseButtonDblClick, p, Qt::LeftButton, Qt::LeftButton, Qt::NoModifier);
    release(p);
    vp->repaint(); pump(5);
  }
  void key(int k, const QString& text = QString()) {
    QKeyEvent down(QEvent::KeyPress, k, Qt::NoModifier, text);
    QApplication::sendEvent(vp, &down);
    pump(2);
  }
};

int countOf(const fc::sketch::Sketch& s, GeomType t) {
  int n = 0;
  for (const auto& e : s.entities()) if (e.type == t) n++;
  return n;
}
int dimsOf(const fc::sketch::Sketch& s) {
  int n = 0;
  for (const auto& c : s.constraints())
    if (c.isDimension() && c.type != ConstraintType::CoordinateX && c.type != ConstraintType::CoordinateY) n++;
  return n;
}
const fc::sketch::Constraint* dimNamed(const fc::sketch::Sketch& s, const std::string& name) {
  for (const auto& c : s.constraints()) if (c.name == name) return &c;
  return nullptr;
}

// Every part every command below leaves is looked over: each face and each
// edge of it has a name, and the name leads back to it and to nothing else.
// A face without one cannot be picked. What is found is counted by the edit
// it was found after and reported at the end.
std::map<std::string, int> gUnnamedAfter;
void lookOver(const fc::Document& d, const std::string& label) {
  if (d.body().isNull()) return;
  TopTools_IndexedMapOfShape faces, edges;
  TopExp::MapShapes(d.body().shape(), TopAbs_FACE, faces);
  TopExp::MapShapes(d.body().shape(), TopAbs_EDGE, edges);
  if (faces.Extent() > 400) return;                     // imported meshes: a face a triangle
  TopTools_IndexedDataMapOfShapeListOfShape facesOf;
  TopExp::MapShapesAndAncestors(d.body().shape(), TopAbs_EDGE, TopAbs_FACE, facesOf);
  int bare = 0, astray = 0, bareEdges = 0;
  for (int i = 1; i <= faces.Extent(); ++i) {
    fc::ElementKey k;
    if (!d.body().keyOf(faces(i), k)) { ++bare; continue; }
    const fc::Resolved r = d.body().resolve(k);
    if (r.conf != fc::Confidence::Exact || r.shapes.size() != 1 || !r.one().IsSame(faces(i))) ++astray;
  }
  for (int i = 1; i <= edges.Extent(); ++i) {
    const TopoDS_Edge e = TopoDS::Edge(edges(i));
    if (BRep_Tool::Degenerated(e)) continue;
    const int at = facesOf.FindIndex(e);
    if (!at) continue;
    bool seam = false;
    for (TopTools_ListOfShape::Iterator it(facesOf(at)); it.More() && !seam; it.Next()) seam = BRep_Tool::IsClosed(e, TopoDS::Face(it.Value()));
    // (So is a joint between two stretches of a long thread: smooth, undrawn, nameless.)
    seam = seam || BRep_Tool::MaxContinuity(e) == GeomAbs_CN;
    fc::ElementKey k;
    if (!seam && !d.body().keyOf(e, k)) ++bareEdges;
  }
  if (!bare && !astray && !bareEdges) return;
  std::string last;
  for (const auto& f : d.features()) last = f.name;
  ++gUnnamedAfter[label + " (" + std::to_string(d.features().size()) + " features, last " + last + "): " + (bare ? std::to_string(bare) + " faces unnamed " : "") +
                  (astray ? std::to_string(astray) + " faces misnamed " : "") + (bareEdges ? std::to_string(bareEdges) + " edges unnamed" : "")];
}

}  // namespace

int selfTest() {
  setvbuf(stdout, nullptr, _IONBF, 0);
  std::printf("facecad, end to end\n");
  fc::Document::watchEdits(lookOver);
  MainWindow w;
  // The ground grid is off unless asked for; the checks on it ask for it.
  prefs().groundGrid = true;
  w.applyPrefs();
  w.setUnsavedAnswer(QMessageBox::Discard);    // nobody is there to answer "save the changes?"
  w.resize(1360, 880);
  w.show();
  Viewport& vp = *w.viewport();
  vp.ensureInitialized();
  pump(150);
  SketchSession& ss = *w.sketchSession();
  fc::Document& doc = w.doc();
  Mouse mouse{&vp};
  auto P = [&](double u, double v) { return vp.toScreen(ss.plane().to3d(u, v)); };
  auto W = [&](double x, double y, double z) { return vp.toScreen(gp_Pnt(x, y, z)); };

  // =====================================================================
  section("the window");
  check(vp.ready(), "the canvas came up");
  check(!vp.testAttribute(Qt::WA_NativeWindow),
        "the canvas is an ordinary composited widget, not a native window");
  {
    const QStringList labels = w.modelBar()->labels();
    note("toolbar: " + labels.join(", ").toStdString());
    bool allNamed = true, allEnabled = true;
    for (const QString& l : labels) {
      if (l.trimmed().isEmpty()) allNamed = false;
      // Undo and Redo are greyed out until there is something to undo; that
      // is state, not a placeholder.
      if (l == "Undo" || l == "Redo") continue;
      if (BarButton* b = w.modelBar()->button(l)) if (!b->isEnabled()) allEnabled = false;
    }
    check(labels.size() >= 14, "the toolbar carries the modelling commands");
    check(allNamed, "every toolbar button says what it is");
    check(allEnabled, "and none of them is a disabled placeholder");
    for (const char* n : {"Create Sketch", "Extrude", "Revolve", "Hole", "Box", "Press Pull",
                          "Fillet", "Chamfer", "Shell", "Measure", "Parameters"})
      check(w.modelBar()->button(n) != nullptr || w.rightBar()->button(n) != nullptr, std::string(n) + " is on the toolbar");
    check(!w.sketchBarShown(), "the sketch tools are not shown until a sketch is open");
    {
      // Every command has a drawn icon: none falls through to the red placeholder.
      QStringList missing;
      for (const cmd::Def& d : cmd::Registry::instance().all())
        if (!icons::has(d.iconName()) && !missing.contains(d.iconName())) missing << d.iconName();
      if (!missing.isEmpty()) note("icons missing: " + missing.join(", ").toStdString());
      check(missing.isEmpty(), "every command has an icon of its own (" + std::to_string(missing.size()) + " missing)");
    }
    {
      QStringList bare;
      for (Toolbar* t : {w.modelBar(), w.sketchBar(), w.surfaceBar(), w.formBar(), w.rightBar()}) bare += t->withoutIcons();
      if (!bare.isEmpty()) note("toolbar buttons without icons: " + bare.join(", ").toStdString());
      check(bare.isEmpty(), "and so does every toolbar button (" + std::to_string(bare.size()) + " without)");
    }
    // A button acknowledges being clicked.
    BarButton* b = w.rightBar()->button("Fit");
    check(b != nullptr, "there is a Fit button");
    if (b) {
      QMouseEvent down(QEvent::MouseButtonPress, QPointF(5, 5), b->mapToGlobal(QPointF(5, 5)),
                       Qt::LeftButton, Qt::LeftButton, Qt::NoModifier);
      QApplication::sendEvent(b, &down);
      QMouseEvent up(QEvent::MouseButtonRelease, QPointF(5, 5), b->mapToGlobal(QPointF(5, 5)),
                     Qt::LeftButton, Qt::NoButton, Qt::NoModifier);
      QApplication::sendEvent(b, &up);
      pump(40);
      const double during = b->flash();
      // The fade is 280 ms of animation; under load its ticks come late, so
      // wait for it (within reason) rather than for a fixed time.
      for (int i = 0; i < 40 && b->flash() >= 0.05; ++i) pump(50);
      check(during > 0.3, "a clicked button flashes (" + num(during) + ")");
      check(b->flash() < 0.05, "and the flash fades away afterwards");
    }
  }

  // =====================================================================
  section("starting a sketch");
  w.action("Create Sketch")->trigger();
  pump(60); vp.repaint(); pump(20);
  check(vp.pickingPlane(), "Create Sketch asks where to draw");
  check(vp.originPlaneCount() == 3, "and shows the three origin planes to choose from");
  check(!vp.hint().isEmpty(), "with a line saying what to click (\"" + vp.hint().toStdString() + "\")");
  // Click the XY plane, well away from the other two.
  mouse.click(W(30, -30, 0));
  check(ss.active(), "clicking a plane opens a sketch on it");
  check(ss.active() && std::fabs(ss.plane().normal.Z() - 1) < 1e-9, "the plane that was clicked: XY");
  check(w.sketchBarShown(), "the toolbar changes to the sketch tools");
  check(doc.features().size() == 1 && doc.features()[0].kind == fc::FeatureKind::Sketch,
        "and the sketch is in the timeline");
  vp.repaint(); pump(30);
  check(vp.painter().stats().gridLines > 10, "the sketch grid is drawn");

  // =====================================================================
  section("drawing");
  if (ss.active()) {
    auto* sk = ss.sketch();
    w.action("2-Point Rectangle")->trigger();
    check(ss.tool() == SketchTool::Rectangle2Point, "R / Rectangle arms the rectangle tool");
    // Click, move, click: the corner lands on the press, and there is a
    // preview all the way in between.
    mouse.move(P(0.4, -0.3));
    mouse.press(P(0.4, -0.3)); mouse.release(P(0.4, -0.3));
    mouse.move(P(25, 14));
    vp.repaint(); pump(10);
    check(vp.painter().stats().preview, "the rectangle is previewed while the cursor moves");
    mouse.click(P(41.3, 24.2));
    check(countOf(*sk, GeomType::Line) == 4, "two clicks make a rectangle of four lines");
    double x, y;
    sk->pointAt(sk->entities()[0].id, 0, x, y);
    check(std::hypot(x, y) < 1e-9, "the first corner snapped onto the sketch origin");
    bool pinned = false;
    for (const auto& c : sk->constraints()) if (c.type == ConstraintType::CoordinateX) pinned = true;
    check(pinned, "and is attached to it, so the profile cannot slide away");
    check(ss.values().isOpen() && ss.values().count() == 2,
          "width and height are offered at the rectangle");
    check(dimsOf(*sk) == 2, "as two dimensions waiting for a value");

    // Type the sizes: digits go straight into the offered field.
    mouse.key(Qt::Key_4, "4"); mouse.key(Qt::Key_0, "0");
    check(ss.values().field(0) && ss.values().field(0)->text() == "40",
          "typing 40 on the canvas goes into the width field");
    ss.values().pressTab();
    ss.values().field(1)->typeText("25");
    ss.values().pressEnter();
    pump(20);
    check(!ss.values().isOpen(), "Enter accepts the sizes");
    double x1, y1, x2, y2;
    sk->lineOf(sk->entities()[0].id, x1, y1, x2, y2);
    check(std::fabs(std::hypot(x2 - x1, y2 - y1) - 40) < 1e-6, "the rectangle is now exactly 40 wide");
    sk->lineOf(sk->entities()[1].id, x1, y1, x2, y2);
    check(std::fabs(std::hypot(x2 - x1, y2 - y1) - 25) < 1e-6, "and exactly 25 high");
    check(ss.diagnosis().dof == 0, "pinned and dimensioned, it is fully constrained ("
                                   + std::to_string(ss.diagnosis().dof) + " DOF)");
    vp.repaint(); pump(20);
    check(vp.painter().stats().profiles == 1, "the closed profile is shaded ("
          + std::to_string(vp.painter().stats().profiles) + ")");
    check(vp.painter().stats().dimensions == 2, "both dimensions are drawn");

    // A line that is drawn and NOT given a size gets no dimension.
    w.action("Line")->trigger();
    mouse.click(P(60, 5));
    mouse.click(P(75, 18));
    check(countOf(*sk, GeomType::Line) == 5, "two clicks with the Line tool make a line");
    check(ss.values().isOpen(), "its length is offered");
    mouse.key(Qt::Key_Return);            // ends the chain without typing anything
    mouse.key(Qt::Key_Escape);
    check(dimsOf(*sk) == 2, "a size nobody typed does not become a dimension");
    // Remove that stray line again: select it and press Delete.
    w.action("Select")->trigger();
    mouse.click(P(67.5, 11.5));
    check(ss.selection().size() == 1, "clicking a line selects it");
    mouse.key(Qt::Key_Delete);
    check(countOf(*sk, GeomType::Line) == 4, "Delete removes it");

    // A circle, by pressing and dragging.
    w.action("Center Diameter Circle")->trigger();
    mouse.drag(P(20, 12.5), P(26, 12.5));
    check(countOf(*sk, GeomType::Circle) == 1, "press, drag, release makes a circle");
    mouse.key(Qt::Key_Escape);
    mouse.key(Qt::Key_Escape);
    check(ss.tool() == SketchTool::Select, "Escape goes back to Select");
  }

  // =====================================================================
  section("dimensions that refer to other dimensions");
  if (ss.active()) {
    auto* sk = ss.sketch();
    fc::sketch::EntityId circle = 0;
    for (const auto& e : sk->entities()) if (e.type == GeomType::Circle) circle = e.id;
    w.action("Sketch Dimension")->trigger();
    check(ss.tool() == SketchTool::Dimension, "D arms the Dimension tool");
    mouse.click(P(26, 12.5));                 // on the circle's rim
    check(ss.dimensionPicks().size() == 1, "clicking the circle picks it to be measured");
    const int before = dimsOf(*sk);
    mouse.click(P(31, 31));                   // empty space: where the text goes
    check(dimsOf(*sk) == before + 1, "clicking empty space places the dimension");
    const fc::sketch::Constraint* dia = nullptr;
    for (const auto& c : sk->constraints()) if (c.type == ConstraintType::Diameter) dia = &c;
    check(dia != nullptr, "a circle gets a diameter");
    check(dia && dia->hasLabel && std::fabs(dia->labelU - 31) < 0.5 && std::fabs(dia->labelV - 31) < 0.5,
          "its text is where it was put");
    check(ss.values().isOpen() && ss.values().armed(), "and its value is ready to be typed");

    // Click the height dimension to refer to it, then finish the expression.
    const fc::sketch::Constraint* height = dimNamed(*sk, "d2");
    check(height != nullptr && height->type == ConstraintType::Distance,
          "the rectangle's height is the sketch's second dimension, d2");
    vp.repaint(); pump(20);
    QRectF box;
    if (height && ss.values().isOpen() && vp.painter().dimensionBox(height->id, box)) {
      ss.values().field(0)->line()->clear();
      mouse.click(box.center());
      check(ss.values().field(0)->text() == "d2", "clicking another dimension writes its name into the field");
      ss.values().field(0)->line()->insert(" / 2");
      ss.values().field(0)->typeText(ss.values().field(0)->text());
      ss.values().pressEnter();
      pump(20);
    } else {
      check(false, "the height dimension has a box to click");
    }
    dia = nullptr;
    for (const auto& c : sk->constraints()) if (c.type == ConstraintType::Diameter) dia = &c;
    check(dia && dia->expression == "d2 / 2", "the diameter is stored as the expression d2 / 2");
    double cx, cy, r;
    sk->circleOf(circle, cx, cy, r);
    check(std::fabs(2 * r - 12.5) < 1e-6, "which makes the circle 12.5 across (" + num(2 * r) + ")");

    // Change the height: the circle follows.
    w.action("Select")->trigger();
    vp.repaint(); pump(20);
    if (height && vp.painter().dimensionBox(height->id, box)) {
      mouse.dclick(box.center());
      check(ss.values().isOpen(), "double-clicking a dimension opens it for editing");
      if (ss.values().isOpen()) {
        ss.values().field(0)->typeText("30");
        ss.values().pressEnter();
        pump(20);
      }
    }
    sk->circleOf(circle, cx, cy, r);
    check(std::fabs(2 * r - 15) < 1e-6,
          "change the height to 30 and the circle FOLLOWS to 15 (" + num(2 * r) + ")");
    vp.repaint(); pump(20);
    check(vp.painter().stats().dimensions == 3, "all three dimensions are drawn");

    // Dragging a dimension's text moves it and nothing else.
    dia = nullptr;
    for (const auto& c : sk->constraints()) if (c.type == ConstraintType::Diameter) dia = &c;
    if (dia && vp.painter().dimensionBox(dia->id, box)) {
      const QPointF from = box.center(), to = from + QPointF(40, -30);
      mouse.drag(from, to);
      QRectF after;
      vp.repaint(); pump(20);
      check(vp.painter().dimensionBox(dia->id, after) &&
            std::hypot(after.center().x() - to.x(), after.center().y() - to.y()) < 6,
            "a dimension's text can be dragged to where it is out of the way");
      sk->circleOf(circle, cx, cy, r);
      check(std::fabs(2 * r - 15) < 1e-9, "and that changes nothing about the circle");
    }
  }

  // =====================================================================
  section("picking and dragging in a sketch");
  if (ss.active()) {
    auto* sk = ss.sketch();
    fc::sketch::EntityId circle = 0;
    for (const auto& e : sk->entities()) if (e.type == GeomType::Circle) circle = e.id;
    double cx0, cy0, r0;
    sk->circleOf(circle, cx0, cy0, r0);

    // Hover lights up the handle under the cursor before any click.
    mouse.move(P(cx0, cy0));
    fc::sketch::EntityId he = 0; int hp = 0;
    check(ss.hoveredPoint(he, hp) && he == circle, "hovering the circle's centre lights up that point");
    mouse.move(P(cx0 + r0, cy0));
    check(!ss.hoveredPoint(he, hp) && ss.hovered() == circle, "hovering its rim lights up the curve instead");

    // A click is not a drag.
    const std::vector<double> before = sk->captureParams();
    mouse.click(P(cx0, cy0));
    check(sk->captureParams() == before, "a click on a point moves NOTHING");
    check(ss.pointSelection().size() == 1 && ss.pointSelection().front().first == circle,
          "it selects the point that was clicked");
    {
      fc::sketch::ConstraintId dd = 0;
      const bool onDim = vp.painter().dimensionAt(P(cx0, cy0), dd);
      note("after the click: " + std::to_string(ss.selection().size()) + " selected, constraint "
           + std::to_string(ss.selectedConstraint()) + ", tool " + std::to_string(int(ss.tool()))
           + ", values open " + std::to_string(ss.values().isOpen()) + ", on a dimension box "
           + std::to_string(onDim) + " (" + std::to_string(dd) + ")");
      for (const auto& c : sk->constraints())
        if (c.isDimension()) {
          double lu, lv; ss.dimensionAnchor(c.id, lu, lv);
          note("  dim " + c.name + " type " + std::to_string(int(c.type)) + " label at " + num(lu) + ", " + num(lv));
        }
      note("  circle centre " + num(cx0) + ", " + num(cy0));
    }

    // A drag moves the point, and only as far as the cursor went.
    mouse.drag(P(cx0, cy0), P(cx0 + 6, cy0 - 4));
    double cx, cy, r;
    sk->circleOf(circle, cx, cy, r);
    check(std::hypot(cx - (cx0 + 6), cy - (cy0 - 4)) < 0.2,
          "dragging the centre moves the circle to where it was dropped ("
          + num(cx) + ", " + num(cy) + ")");
    check(std::fabs(r - r0) < 1e-9, "its dimensioned size holds while it moves");

    // A fully constrained corner does not move, and does not jitter.
    const std::vector<double> held = sk->captureParams();
    mouse.drag(P(40, 30), P(55, 45));
    double x1, y1, x2, y2;
    sk->lineOf(sk->entities()[0].id, x1, y1, x2, y2);
    check(std::fabs(std::hypot(x2 - x1, y2 - y1) - 40) < 1e-6,
          "dragging a fully constrained corner leaves the rectangle 40 wide");

    // Undo inside the sketch takes back the last sketch edit, not the sketch.
    w.doUndo();
    sk->circleOf(circle, cx, cy, r);
    check(std::hypot(cx - cx0, cy - cy0) < 1e-6 || std::hypot(cx - (cx0 + 6), cy - (cy0 - 4)) < 0.2,
          "Ctrl+Z inside a sketch undoes one sketch step");
    check(ss.active() && doc.features().size() == 1, "and does not throw the sketch away");

    // Box selection: left to right encloses, right to left crosses.
    mouse.key(Qt::Key_Escape);
    mouse.drag(P(-6, -6), P(46, 36));
    const std::size_t enclosed = ss.selection().size();
    check(enclosed == 5, "a box dragged left to right selects the five curves inside it ("
                         + std::to_string(enclosed) + ")");
    mouse.key(Qt::Key_Escape);
    mouse.drag(P(46, 20), P(35, 5));
    check(ss.selection().size() >= 1 && ss.selection().size() < 5,
          "a box dragged right to left takes what it only touches ("
          + std::to_string(ss.selection().size()) + ")");
    mouse.key(Qt::Key_Escape);
    check(ss.selection().empty(), "Escape clears the selection");
  }

  // =====================================================================
  section("finishing the sketch");
  fc::FeatureId sketch1 = ss.sketchFeature();
  w.action("Finish Sketch")->trigger();
  pump(40); vp.repaint(); pump(20);
  check(!ss.active(), "Finish leaves the sketch");
  check(!w.sketchBarShown(), "and brings the modelling toolbar back");
  check(doc.features().size() == 1 && doc.body().isNull(), "it makes no solid by itself");
  check(vp.painter().stats().finishedSketches == 1 && vp.painter().stats().curves >= 5,
        "the finished sketch is still drawn in the model");
  check(vp.painter().stats().profiles >= 1, "with its profiles shaded, ready to be picked");
  check(w.timeline()->nodeCount() == 1, "and it is a node in the timeline");

  CommandPanel& panel = *w.panel();
  const double ring = 40.0 * 30.0 - M_PI * 7.5 * 7.5;   // the plate, less its hole

  // =====================================================================
  section("extruding the profile you click");
  vp.setStandardView(0);
  pump(30); vp.repaint(); pump(20);
  w.action("Extrude")->trigger();
  pump(30);
  check(panel.running() && panel.title() == "Extrude", "Extrude opens its panel beside the canvas");
  check(panel.focusedInput() == "profile", "waiting for a profile");
  check(cmd::has(vp.accepts(), cmd::Accepts::Profile) && cmd::has(vp.accepts(), cmd::Accepts::PlanarFace),
        "the cursor finds profiles and flat faces while it waits");
  check(!panel.previewOk() && doc.features().size() == 1 && vp.handleCount() == 0,
        "nothing is picked for you: no preview, no arrow, until you click something");
  vp.repaint(); pump(20);
  QPointF ringAt;
  check(vp.screenPointOf(refs::profile(sketch1, 0), ringAt), "the plate's profile is on screen");
  mouse.move(ringAt);
  check(vp.hasHover() && vp.hoverKey() == refs::profile(sketch1, 0),
        "hovering the plate highlights that profile");
  mouse.click(ringAt);
  check(panel.args().picks("profile").size() == 1, "clicking it picks it");
  pump(30);
  check(vp.handleCount() == 1, "and an arrow appears on it");
  {
    QPointF grip, inc;
    if (vp.handleGrip(0, grip, inc)) {
      const double before = panel.args().number("h");
      mouse.move(grip);
      check(vp.handleAt(grip) == 0, "hovering the arrow finds it");
      mouse.drag(grip, grip + inc * 60);
      pump(60);
      panel.flush();
      const double after = panel.args().number("h");
      check(after > before + 1, "dragging the arrow out lengthens the extrude (" + num(before) + " -> " + num(after) + ")");
      check(panel.previewOk(), "and the preview follows the arrow");
      mouse.drag(vp.handle(0).type == cmd::Manipulator::Type::Linear ? grip + inc * 60 : grip, grip);
      pump(60);
      panel.flush();
    } else {
      check(false, "the arrow can be grabbed");
    }
  }
  panel.setText("h", "10");
  panel.flush();
  check(panel.previewOk() && vp.hasGhost(), "the result is previewed as a ghost over the model");
  check(doc.features().size() == 2, "the preview is a real build of the feature");
  panel.accept();
  pump(30);
  check(!panel.running(), "OK closes the panel");
  check(std::fabs(volumeOf(doc) - ring * 10) < 1e-3,
        "the plate is extruded 10, hole and all (" + num(volumeOf(doc)) + " vs " + num(ring * 10) + ")");
  check(w.timeline()->nodeCount() == 2, "the extrude is the second node in the timeline");
  check(!vp.sketchVisible(sketch1), "the sketch it used steps out of the way");
  const fc::FeatureId extrude = doc.features().back().id;

  // =====================================================================
  section("selecting faces and edges");
  vp.setStandardView(0);
  pump(20); vp.repaint(); pump(20);
  fc::ElementKey top;
  const QPointF onTop = vp.toScreen(gp_Pnt(4, 4, 10));
  check(vp.pickAt(onTop.x(), onTop.y(), top) && top.kind == fc::Kind::Face, "the top face is under the cursor");
  mouse.move(onTop);
  check(vp.hasHover() && vp.hoverKey() == top, "hovering it highlights exactly what a click will take");
  mouse.click(onTop);
  check(vp.selectionCount() == 1 && vp.selectionKey() == top, "clicking it selects it");
  // A click that wobbles a few pixels is still a click, and never moves anything.
  const double v0 = volumeOf(doc);
  mouse.move(onTop); mouse.press(onTop);
  mouse.move(onTop + QPointF(2, 1), Qt::NoModifier, Qt::LeftButton);
  mouse.release(onTop + QPointF(2, 1));
  check(std::fabs(volumeOf(doc) - v0) < 1e-9 && doc.features().size() == 2,
        "an unsteady click does not push or pull the face");
  const QPointF onFront = vp.toScreen(gp_Pnt(20, 0, 5));
  fc::ElementKey front;
  check(vp.pickAt(onFront.x(), onFront.y(), front) && front.kind == fc::Kind::Face, "the front face is there");
  mouse.click(onFront, Qt::ShiftModifier);
  check(vp.selectionCount() == 2, "Shift-click adds the front face");
  mouse.click(onTop, Qt::ControlModifier);
  check(vp.selectionCount() == 1 && vp.selectionKey() == front, "Ctrl-click takes the top one away again");
  const QPointF onEdge = vp.toScreen(gp_Pnt(20, 0, 10));
  fc::ElementKey edge;
  check(vp.pickAt(onEdge.x(), onEdge.y(), edge) && edge.kind == fc::Kind::Edge,
        "on the top front edge, the EDGE is what the cursor finds");
  mouse.click(onEdge);
  check(vp.selectionCount() == 1 && vp.selectionKey().kind == fc::Kind::Edge, "and clicking it selects the edge");
  mouse.click(vp.toScreen(gp_Pnt(400, 400, 400)));
  check(vp.selectionCount() == 0, "a click on empty space clears the selection");

  // =====================================================================
  section("a fillet, previewed, then changed later");
  // The back edge: the hole was dragged close to the front, and a round
  // there would run into it and take off less than the formula says.
  const QPointF onBack = vp.toScreen(gp_Pnt(20, 30, 10));
  {
    // Pointing AT an edge finds the edge from either side of it, not the face
    // that happens to win the depth sort there.
    bool allEdge = true;
    for (double dy : {-3.0, -1.0, 0.0, 1.0, 3.0}) {
      fc::ElementKey k;
      if (!vp.pickAt(onBack.x(), onBack.y() + dy, k) || k.kind != fc::Kind::Edge) allEdge = false;
    }
    check(allEdge, "within a few pixels of an edge, the cursor finds the edge");
  }
  mouse.click(onBack);
  w.action("Fillet")->trigger();
  pump(30);
  check(panel.running() && panel.args().picks("edges").size() == 1,
        "Fillet starts with the edge that was already selected");
  panel.setText("r", "2");
  panel.flush();
  check(panel.previewOk() && vp.hasGhost(), "and previews a 2 mm round" +
        (panel.error().isEmpty() ? std::string() : " -- " + panel.error().toStdString()));
  if (!panel.args().picks("edges").empty())
    note("picked " + vp.describe(panel.args().picks("edges").front()).toStdString() + " kind "
         + std::to_string(int(panel.args().picks("edges").front().kind)));
  // A second edge picked while the command runs.
  mouse.click(onEdge);
  check(panel.args().picks("edges").size() == 2, "a click on another edge adds it to the fillet");
  mouse.click(onEdge);
  check(panel.args().picks("edges").size() == 1, "clicking it again takes it back out");
  panel.accept();
  pump(30);
  const double round2 = (1 - M_PI / 4) * 4 * 40;       // what a 2 mm round takes off a 40 mm edge
  check(std::fabs(volumeOf(doc) - (ring * 10 - round2)) < 0.05,
        "the edge is rounded: " + num(ring * 10 - volumeOf(doc)) + " mm3 removed, expected " + num(round2));
  const fc::FeatureId fillet = doc.features().back().id;

  check(doc.features().back().kind == fc::FeatureKind::FilletEdges, "the fillet is a timeline feature");

  w.editFeature(fillet);
  pump(30);
  check(panel.running() && panel.title().startsWith("Edit"), "editing it reopens the same panel");
  check(panel.args().picks("edges").size() == 1, "with the edge it was made on");
  check(std::fabs(panel.args().number("r") - 2) < 1e-9, "and its radius");
  panel.setText("r", "4");
  panel.accept();
  pump(30);
  const double round4 = (1 - M_PI / 4) * 16 * 40;
  check(std::fabs(volumeOf(doc) - (ring * 10 - round4)) < 0.1,
        "changed to 4 mm, the model follows (" + num(ring * 10 - volumeOf(doc)) + " removed)");
  check(doc.features().size() == 3, "editing changed the feature rather than adding one");
  note("undo label: " + doc.undoLabel() + ", features " + std::to_string(doc.features().size())
       + ", marker " + std::to_string(doc.marker()) + ", r = " + num(doc.feature(fillet) ? doc.feature(fillet)->p("r") : -1));
  w.doUndo();
  note("after undo: features " + std::to_string(doc.features().size()) + ", r = "
       + num(doc.feature(fillet) ? doc.feature(fillet)->p("r") : -1) + ", volume " + num(volumeOf(doc))
       + ", status: " + w.statusText().toStdString());
  check(std::fabs(volumeOf(doc) - (ring * 10 - round2)) < 0.05, "undo puts the 2 mm round back");

  // =====================================================================
  section("the timeline");
  emit w.timeline()->markerMoved(2);
  pump(20);
  check(std::fabs(volumeOf(doc) - ring * 10) < 1e-3, "dragging the marker back shows the model before the fillet");
  emit w.timeline()->markerMoved(3);
  pump(20);
  check(std::fabs(volumeOf(doc) - (ring * 10 - round2)) < 0.05, "and forward again brings it back");
  w.deleteFeature(fillet);
  check(doc.features().size() == 2 && std::fabs(volumeOf(doc) - ring * 10) < 1e-3, "a feature can be deleted");
  w.doUndo();
  check(doc.features().size() == 3, "and undeleted");

  // =====================================================================
  section("changing the sketch after it has been extruded");
  w.editSketch(sketch1);
  pump(30);
  check(ss.active() && ss.sketchFeature() == sketch1, "double-clicking the sketch in the timeline reopens it");
  check(doc.body().isNull(), "with the model rolled back to when it was drawn");
  if (ss.active()) {
    auto* sk = ss.sketch();
    const fc::sketch::Constraint* width = dimNamed(*sk, "d1");
    check(width != nullptr, "its width dimension is there");
    if (width) {
      ss.editDimension(width->id);
      if (ss.values().isOpen()) { ss.values().field(0)->typeText("60"); ss.values().pressEnter(); }
    }
    w.finishSketch();
    pump(30);
  }
  const double ring60 = 60.0 * 30.0 - M_PI * 7.5 * 7.5;
  check(!ss.active() && doc.features().size() == 3, "finished, the timeline is as it was");
  check(std::fabs(volumeOf(doc) - (ring60 * 10 - (1 - M_PI / 4) * 4 * 60)) < 0.1,
        "and the extrude and the fillet rebuilt on the wider plate (" + num(volumeOf(doc)) + ")");

  // =====================================================================
  section("a sketch on a face, cut into the model");
  vp.setStandardView(0);
  pump(20); vp.repaint(); pump(20);
  const QPointF topNow = vp.toScreen(gp_Pnt(45, 8, 10));
  mouse.click(topNow);
  check(vp.selectionCount() == 1, "the top face is selected");
  note("selected: " + vp.describe(vp.selectionKey()).toStdString() + ", kind "
       + std::to_string(int(vp.selectionKey().kind)) + ", marker " + std::to_string(doc.marker()));
  w.action("Create Sketch")->trigger();
  pump(40);
  note("after Create Sketch: picking plane " + std::to_string(vp.pickingPlane()) + ", status: "
       + w.statusText().toStdString());
  check(ss.active(), "Create Sketch with a flat face selected sketches straight on it");
  fc::FeatureId sketch2 = 0;
  if (ss.active()) {
    sketch2 = ss.sketchFeature();
    check(std::fabs(ss.plane().origin.Z() - 10) < 1e-9 && std::fabs(ss.plane().normal.Z() - 1) < 1e-9,
          "on the face itself: z = 10, facing up");
    double cu, cv, ru, rv;
    ss.plane().to2d(gp_Pnt(45, 15, 10), cu, cv);
    ss.plane().to2d(gp_Pnt(49, 15, 10), ru, rv);
    w.action("Center Diameter Circle")->trigger();
    mouse.drag(P(cu, cv), P(ru, rv));
    mouse.key(Qt::Key_Escape);
    w.finishSketch();
    pump(30);
  }
  check(!ss.active() && doc.features().size() == 4, "a second sketch is in the timeline");
  const double before = volumeOf(doc);
  w.action("Extrude")->trigger();
  pump(30); vp.repaint(); pump(20);
  QPointF disk;
  if (vp.screenPointOf(refs::profile(sketch2, 0), disk)) mouse.click(disk);
  check(panel.args().picks("profile").size() == 1 && panel.args().picks("profile")[0].feature == sketch2,
        "the circle on the face is picked");
  panel.setChoice("op", 2);
  panel.setText("h", "-5");
  panel.flush();
  panel.accept();
  pump(30);
  check(std::fabs((before - volumeOf(doc)) - M_PI * 16 * 5) < 0.05,
        "a 5 deep, 8 across cut comes out of the top (" + num(before - volumeOf(doc)) + " vs " + num(M_PI * 80) + ")");
  const fc::FeatureId cut = doc.features().back().id;

  // =====================================================================
  if (section("values with names"))
  {
    ParametersDialog dlg(doc);
    check(dlg.setParameter("depth", "3").isEmpty(), "a parameter called depth can be made");
    w.editFeature(cut);
    pump(20);
    panel.setText("h", "-depth");
    check(panel.previewOk(), "the cut's distance can be written as -depth");
    panel.accept();
    pump(20);
    check(std::fabs((before - volumeOf(doc)) - M_PI * 16 * 3) < 0.05, "and cuts 3 deep");
    check(dlg.setParameter("depth", "7").isEmpty(), "change depth to 7");
    check(std::fabs((before - volumeOf(doc)) - M_PI * 16 * 7) < 0.05,
          "and the cut follows to 7 deep (" + num(before - volumeOf(doc)) + ")");
    check(dlg.setParameter("depth", "nope + 1").size() > 0, "a parameter that refers to nothing is refused");
  }

  // =====================================================================
  if (section("saving and opening"))
  {
    const QString dir = QDir::tempPath() + "/facecad-selftest";
    QDir().mkpath(dir);
    const QString path = dir + "/part.fcad";
    const double v = volumeOf(doc);
    const std::size_t n = doc.features().size();
    {
      // A save never holds what a command is only previewing, nor the
      // roll-back a reopened sketch is drawn in.
      w.runCommand("solid.box"); pump(10);
      const bool previewing = panel.previewOk();
      const QString mid = dir + "/mid-command.fcad";
      const bool wrote = w.saveFile(mid);
      panel.cancel(); pump(5);
      check(previewing && !wrote && !QFileInfo::exists(mid), "Save is refused while a command previews");
      fc::FeatureId sk = 0;
      for (const auto& f : doc.features())
        if (f.kind == fc::FeatureKind::Sketch && !doc.dependents(f.id).empty()) { sk = f.id; break; }
      const std::size_t marker = doc.marker();
      w.editSketch(sk); pump(10);
      const std::size_t rolled = doc.marker();
      const QString in = dir + "/in-sketch.fcad";
      const bool saved = w.saveFile(in);
      w.finishSketch(); pump(10);
      fc::Document held;
      const bool opens = fc::loadDocument(in.toStdString(), held).ok;
      check(sk && rolled != marker && saved && opens && held.marker() == marker && std::fabs(volumeOf(held) - v) < 1e-6,
            "a save made inside a reopened sketch holds the whole model, not its roll-back (marker " +
                std::to_string(held.marker()) + ")");
    }
    check(w.saveFile(path), "the design saves");
    check(!w.modified(), "and then has nothing unsaved");
    w.newDesign();
    check(doc.features().empty() && doc.body().isNull(), "New Design empties the canvas");
    check(w.openFile(path), "and the file opens again");
    check(doc.features().size() == n && std::fabs(volumeOf(doc) - v) < 1e-6,
          "with every feature and the same model");
    check(doc.userParameters().size() == 1, "and its parameter");
    check(!w.modified(), "a design just opened has nothing unsaved");
    doc.transact("box", [&] { doc.addBoxAt(500, 0, 0, 1, 1, 1, 0); });
    const bool changed = w.modified();
    doc.undo();
    w.refreshAll();
    check(changed && !w.modified(), "a change makes it unsaved; undoing the change makes it saved again");
  }

  // =====================================================================
  if (section("extruding a face, and pulling one"))
  {
    vp.setStandardView(0);
    pump(20); vp.repaint(); pump(20);
    // The front face of the part: Extrude it 4 out as new material.
    const QPointF onFrontFace = vp.toScreen(gp_Pnt(50, 0, 5));
    mouse.click(vp.toScreen(gp_Pnt(400, 400, 400)));
    mouse.click(onFrontFace);
    fc::ElementKey fk = vp.selectionKey();
    check(vp.selectionCount() == 1 && fk.kind == fc::Kind::Face, "a face of the part is selected");
    const double v0 = volumeOf(doc);
    w.action("Extrude")->trigger();
    pump(30);
    check(panel.args().picks("profile").size() == 1, "Extrude takes the selected FACE as what to extrude");
    check(vp.handleCount() == 1, "with its arrow on the face");
    panel.setText("h", "4");
    panel.setChoice("op", 1);
    panel.flush();
    panel.accept();
    pump(30);
    check(volumeOf(doc) - v0 > 60 * 10 * 4 * 0.5, "the face is extruded into new material (+"
          + num(volumeOf(doc) - v0) + ")");
    // Press Pull: select, Q, drag the arrow.
    mouse.click(vp.toScreen(gp_Pnt(400, 400, 400)));
    vp.setStandardView(0);
    pump(20); vp.repaint(); pump(20);
    const QPointF onTop2 = vp.toScreen(gp_Pnt(50, 15, 10));
    mouse.click(onTop2);
    const double v1 = volumeOf(doc);
    w.action("Press Pull")->trigger();
    pump(30);
    check(panel.running() && vp.handleCount() == 1, "Press Pull on a selected face shows its arrow");
    QPointF grip, inc;
    if (vp.handleGrip(0, grip, inc)) {
      mouse.drag(grip, grip + inc * 40);
      pump(60);
      panel.flush();
      check(panel.args().number("d") > 2.5, "dragging it sets how far (" + num(panel.args().number("d")) + ")");
    }
    panel.accept();
    pump(30);
    check(volumeOf(doc) > v1 + 1, "and the face is pulled out by that much");
  }

  section("a second body");
  w.runCommand("solid.box");
  pump(20);
  check(panel.running(), "Box opens its panel");
  panel.setText("x", "200");
  panel.setChoice("op", 0);
  panel.flush();
  panel.accept();
  pump(20);
  check(solidsOf(doc) == 2, "a New Body box stands beside the model instead of replacing it ("
        + std::to_string(solidsOf(doc)) + " solids" + (panel.error().isEmpty() ? std::string() : ", " + panel.error().toStdString()) + ")");

  if (section("the browser"))
  {
    Browser& br = *w.browser();
    check(br.bodyCount() == 2, "the browser lists both bodies");
    check(br.item("Body1") && br.item("Body2"), "as Body1 and Body2");
    const double v = volumeOf(doc);
    br.clickEye("Body2");
    vp.repaint(); pump(20);
    check(!br.rowVisible("Body2"), "clicking a body's eye hides it");
    check(std::fabs(volumeOf(doc) - v) < 1e-9, "hiding changes nothing about the model");
    br.clickEye("Body2");
    check(br.rowVisible("Body2"), "and clicking again shows it");
    check(!br.rowVisible("Origin"), "the origin planes start hidden");
    br.clickEye("Origin");
    check(vp.originVisible(), "and can be shown");
    br.clickEye("Origin");
    check(br.item("Sketch1") != nullptr, "sketches are listed");
    const bool shown = br.rowVisible("Sketch1");
    br.clickEye("Sketch1");
    check(br.rowVisible("Sketch1") != shown && vp.sketchVisible(sketch1) != shown, "and their eyes work");
    br.clickEye("Sketch1");
  }

  if (section("text in a sketch"))
  {
    vp.setStandardView(0);
    pump(20);
    SketchPlane xy;
    ss.enter(xy);
    pump(20);
    check(ss.active(), "a sketch opens for the text");
    w.setSketchTool(SketchTool::Text);
    int asked = 0;
    gTextDialogOverride = [&](TextSpec& t) { ++asked; t.text = "FC"; t.height = 12; t.align = 0; t.angleDeg = 0; return true; };
    // A double click: text at that point, by its anchor, with no box. (One
    // click is the first corner of a box -- see "text in a box" below.)
    mouse.dclick(P(-120, -90));
    pump(40);
    auto* sk = ss.sketch();
    const fc::sketch::Entity* te = nullptr;
    if (sk) for (const auto& e : sk->entities()) if (e.type == GeomType::Text) te = &e;
    check(asked == 1, "the Text tool asks what to write");
    check(te && te->text == "FC" && std::fabs(te->textHeight - 12) < 1e-12 && te->textBox.empty(),
          "and a double click puts that text at the point, with no box");
    const fc::sketch::EntityId tid = te ? te->id : 0;
    vp.repaint(); pump(20);
    check(vp.painter().stats().curves >= 1, "its letters are drawn");
    // Double-click edits it.
    w.setSketchTool(SketchTool::Select);
    gTextDialogOverride = [&](TextSpec& t) { ++asked; check(t.text == "FC", "the dialog opens on the text it edits"); t.text = "FCAD"; return true; };
    mouse.dclick(P(-120 + 3, -90 + 4));
    te = sk ? sk->entity(tid) : nullptr;
    check(asked == 2 && te && te->text == "FCAD", "double-clicking the text edits it");
    ss.undo();
    te = sk ? sk->entity(tid) : nullptr;
    check(te && te->text == "FC", "and undo takes the edit back in one step");
    gTextDialogOverride = nullptr;
    if (sk) {
      mouse.click(P(-120 + 3, -90 + 4));
      check(ss.isSelected(tid), "clicking the text selects it");
      w.action("Explode Text")->trigger();
      pump(10);
      check(countOf(*sk, GeomType::Text) == 0 && countOf(*sk, GeomType::Line) > 10,
            "Explode Text turns it into lines (" + std::to_string(countOf(*sk, GeomType::Line)) + ")");
      ss.undo();
      check(countOf(*sk, GeomType::Text) == 1, "and undo brings the text back");
      ss.clearSelection();
    }
    const fc::FeatureId tsk = ss.sketchFeature();
    w.action("Finish Sketch")->trigger();
    pump(30); vp.repaint(); pump(20);
    int letter = -1;
    if (const auto* fs = doc.sketchOf(tsk)) {
      const auto profs = fc::profilesOf(*fs);
      for (int i = 0; i < int(profs.size()); ++i) if (profs[std::size_t(i)].textOwner == tid) { letter = i; break; }
    }
    check(letter >= 0, "the letters are profiles");
    const double v0 = volumeOf(doc);
    const int n0 = solidsOf(doc);
    w.action("Extrude")->trigger();
    pump(30); vp.repaint(); pump(20);
    QPointF at;
    if (letter >= 0 && vp.screenPointOf(refs::profile(tsk, letter), at)) {
      mouse.click(at);
      pump(30);
      check(panel.args().picks("profile").size() == 1, "clicking a letter picks it");
      panel.setText("h", "3");
      panel.setChoice("op", 0);
      panel.flush();
      check(panel.previewOk(), "and the text previews as a solid" + (panel.error().isEmpty() ? std::string() : ": " + panel.error().toStdString()));
      panel.accept();
      pump(30);
      check(solidsOf(doc) == n0 + 1, "extruding one letter extrudes that letter (" + std::to_string(solidsOf(doc) - n0) + " new solid)");
      check(volumeOf(doc) > v0 + 20, "with real volume (" + num(volumeOf(doc) - v0) + ")");
    } else {
      check(false, "a letter of the text is on screen to click");
      panel.cancel();
    }
  }

  if (section("units, views and preferences"))
  {
    if (ss.active()) w.discardSketch();
    const double v = volumeOf(doc);
    w.setDesignUnits("in");
    check(doc.units() == "in", "the design can be switched to inches");
    check(std::fabs(volumeOf(doc) - v) < 1e-6, "which changes nothing about the model");
    w.runCommand("solid.box");
    pump(20);
    check(panel.running(), "Box opens");
    panel.setText("dx", "2");
    panel.setText("dy", "1");
    panel.setText("dz", "0.5");
    panel.setText("x", "-20");
    panel.setChoice("op", 0);
    panel.flush();
    panel.accept();
    pump(20);
    const double inch3 = 25.4 * 25.4 * 25.4;
    check(std::fabs(volumeOf(doc) - v - inch3) < 1e-3,
          "a 2 x 1 x 0.5 box typed in an inch design is one cubic inch (" + num((volumeOf(doc) - v) / inch3) + ")");
    w.runCommand("solid.box");
    pump(20);
    check(panel.unitOfRow("dx") == "in", "the panel says its values are in inches");
    panel.cancel();
    w.setDesignUnits("mm");
    check(doc.units() == "mm", "and back to millimetres");

    // Named views and home.
    vp.setStandardView(1);
    pump(10);
    const QString top = vp.cameraState();
    w.saveNamedView("Plan");
    check(w.namedViews().contains("Plan"), "a named view is saved in the design");
    vp.setStandardView(2);
    pump(10);
    check(vp.cameraState() != top, "turning the view changes the camera");
    check(w.activateNamedView("Plan") && vp.cameraState() == top, "and the named view brings it back exactly");
    w.setHomeFromView();
    vp.setStandardView(2);
    vp.setStandardView(0);
    check(vp.cameraState() == top, "Set Current View as Home makes Home go there");
    w.resetHome();
    check(vp.cameraState() != top, "and Reset Home goes back to the standard home");
    doc.undo(); doc.undo(); doc.undo();
    w.deleteNamedView("Plan");

    // Display preferences take effect without a restart.
    for (int st = 0; st < 6; ++st) {
      prefs().visualStyle = st;
      w.applyPrefs();
      vp.repaint(); pump(5);
      if (vp.visualStyle() != st) check(false, "visual style " + std::to_string(st));
    }
    check(vp.visualStyle() == 5, "every visual style applies");
    prefs().visualStyle = Preferences::ShadedEdges;
    prefs().perspective = true;
    w.applyPrefs();
    vp.repaint(); pump(10);
    check(vp.perspectiveActive(), "the camera can be perspective");
    {
      vp.fitAll();
      vp.repaint(); pump(10);
      const QPointF at = vp.toScreen(gp_Pnt(-508 + 25.4, 12.7, 12.7));
      fc::ElementKey k;
      check(vp.pickAt(at.x(), at.y(), k), "and the model is still pickable in perspective");
    }
    prefs().perspective = false;
    prefs().navPreset = Preferences::SolidWorks;
    prefs().yUp = true;
    w.applyPrefs();
    check(vp.navigation() == 1 && vp.yUp(), "navigation preset and Y up apply");
    prefs() = Preferences();
    w.applyPrefs();
    check(!vp.yUp() && vp.navigation() == 0 && !vp.perspectiveActive(), "and defaults restore");

    // Autosave writes a copy when something changed, and only then.
    const QString as = w.autosavePath();
    QFile::remove(as);
    w.runCommand("solid.box");
    pump(10);
    panel.setChoice("op", 0);
    panel.setText("x", "300");
    panel.flush();
    panel.accept();
    pump(10);
    check(w.autosaveNow() && QFileInfo::exists(as), "autosave writes the design beside the preferences");
    check(!w.autosaveNow(), "and does nothing when nothing changed");
    fc::Document rec;
    check(fc::loadDocument(as.toStdString(), rec).ok && std::fabs(volumeOf(rec) - volumeOf(doc)) < 1e-6,
          "the autosaved copy opens to the same model");
  }

  if (section("inserting models, drawings and pictures"))
  {
    const QString dir = QDir::tempPath() + "/facecad-selftest";
    QDir().mkpath(dir);
    // A model: the design so far, exported and brought back in as a body.
    const QString step = dir + "/part.step";
    check(fc::exportSTEP(step.toStdString(), doc.body()), "the model exports as STEP");
    const int n0 = solidsOf(doc);
    const double v0 = volumeOf(doc);
    check(w.insertModel(step), "Insert Model reads it");
    check(solidsOf(doc) == 2 * n0, "and adds its bodies beside the design's (" + std::to_string(solidsOf(doc)) + ")");
    check(std::fabs(volumeOf(doc) - 2 * v0) < v0 * 1e-3, "with the same volume again");
    check(doc.features().back().kind == fc::FeatureKind::Import, "as an Import in the timeline");
    doc.undo();
    w.refreshAll();

    // An SVG: a rounded rectangle, a circle and a path with an arc.
    const QString svg = dir + "/shape.svg";
    {
      QFile f(svg);
      f.open(QIODevice::WriteOnly);
      f.write("<svg xmlns='http://www.w3.org/2000/svg' width='100mm' height='50mm' viewBox='0 0 100 50'>"
              "<g transform='translate(0 0)'><rect x='5' y='5' width='40' height='30' rx='4'/>"
              "<circle cx='25' cy='20' r='5'/></g>"
              "<path d='M 60 10 L 90 10 A 10 10 0 0 1 90 30 L 60 30 Z'/></svg>");
    }
    check(w.insertDrawing(svg) && ss.active(), "Insert SVG opens a sketch and draws into it");
    {
      const auto profs = fc::profilesOf(*ss.sketch());
      check(profs.size() == 3, "the rounded box, its hole and the D shape are profiles (" + std::to_string(profs.size()) + ")");
      double xmin = 1e9, xmax = -1e9;
      for (const auto& e : ss.sketch()->entities())
        for (const auto& q : fc::polylineOf(*ss.sketch(), e.id)) { xmin = std::min(xmin, q.first); xmax = std::max(xmax, q.first); }
      check(std::fabs(xmin - 5) < 1e-6 && std::fabs(xmax - 100) < 1e-6, "at the drawing's real size in mm");
    }
    ss.undo();
    check(ss.sketch()->entities().empty(), "and one undo takes the whole drawing back out");
    const QString dxf = dir + "/shape.dxf";
    {
      fc::sketch::Sketch tmp;
      tmp.addCircle(0, 0, 12);
      fc::exportSketchDXF(tmp, dxf.toStdString());
    }
    check(w.insertDrawing(dxf) && countOf(*ss.sketch(), GeomType::Circle) == 1, "Insert DXF draws into the open sketch");
    w.discardSketch();
    pump(10);

    // A canvas.
    QImage img(64, 32, QImage::Format_RGB32);
    img.fill(Qt::red);
    CanvasSpec cs;
    QBuffer buf(&cs.png);
    buf.open(QIODevice::WriteOnly);
    img.save(&buf, "PNG");
    cs.aspect = 0.5;
    cs.width = 120;
    const double vc = volumeOf(doc);
    check(w.insertCanvas(&cs), "Insert Canvas puts a picture on a plane");
    vp.repaint(); pump(10);
    check(vp.canvasCount() == 1, "and it is drawn");
    check(std::fabs(volumeOf(doc) - vc) < 1e-9, "without touching the model");
    const std::string path = (dir + "/canvas.fcad").toStdString();
    fc::Document back;
    check(fc::saveDocument(doc, path).ok && fc::loadDocument(path, back).ok &&
          back.features().back().kind == fc::FeatureKind::Canvas &&
          !back.features().back().props.at("image").empty(), "and the picture is saved inside the design");

    // Calibrate: two pixels and the distance between them.
    const QSize px = img.size();
    const QPointF p1(8, 8), p2(40, 8), p3(40, 24);
    const CanvasSpec c1 = calibrated(cs, px, p1, p2, 50, false, false);
    const QPointF was = canvasPoint(cs, px, p1), now = canvasPoint(c1, px, p1);
    check(std::fabs(c1.width - 100) < 1e-9 && QLineF(was, now).length() < 1e-9,
          "Calibrate scales the canvas so the two points are the typed distance apart, point 1 staying put");
    const CanvasSpec c2 = calibrated(cs, px, p1, p3, 80, true, true);
    const QPointF q1 = canvasPoint(c2, px, p1), q3 = canvasPoint(c2, px, p3);
    check(QLineF(QPointF(0, 0), q1).length() < 1e-9 && std::fabs(q3.y()) < 1e-9 &&
          std::fabs(q3.x() - 80) < 1e-9 && std::fabs(c2.angleDeg) < 90,
          "with Level and At origin, point 1 is on the origin and point 2 on the X axis");
    const fc::FeatureId canvasId = doc.features().back().id;
    const QImage stored = QImage::fromData(QByteArray::fromBase64(QByteArray::fromStdString(
        doc.feature(canvasId)->props.at("image"))));
    check(stored.size() == px, "the stored picture keeps its pixel size, so picked points stay true");
  }

  if (section("bodies and faces: combine, press pull, planes, appearance"))
  {
    w.newDesign();
    pump(20);
    fc::FeatureId a = 0, b = 0;
    doc.transact("a", [&] { a = doc.addBoxAt(-10, -10, -10, 20, 20, 20, 0); });
    doc.transact("b", [&] { b = doc.addBoxAt(0, 0, 0, 20, 20, 20, 0); });
    w.refreshAll();
    vp.fitAll(); vp.repaint(); pump(20);
    check(solidsOf(doc) == 2, "two bodies to work with");
    {
      // Move/Copy previews from the start: the body under the cursor is still
      // a body, found in the model the preview stands on.
      w.runCommand("modify.move"); pump(10);
      vp.repaint(); pump(10);
      const bool waits = panel.previewOk() && panel.focusedInput() == "bodies";
      const QPointF onB = vp.toScreen(gp_Pnt(10, 10, 20));      // the top of b
      fc::ElementKey got;
      const bool found = vp.pickAt(onB.x(), onB.y(), got) && got == refs::body(b);
      check(waits && found, "with Move/Copy previewing, the cursor still finds the body");
      mouse.click(onB);
      const auto picked = panel.args().picks("bodies");
      check(picked.size() == 1 && picked.front() == refs::body(b), "and a click picks it");
      // Again, on the body and off the arrows that now stand on it.
      for (const gp_Pnt& corner : {gp_Pnt(18, 18, 20), gp_Pnt(2, 18, 20), gp_Pnt(18, 2, 20)}) {
        if (panel.args().picks("bodies").empty()) break;
        mouse.click(vp.toScreen(corner));
      }
      check(panel.args().picks("bodies").empty(), "clicking it again takes it back out");
      panel.cancel(); pump(5);
    }

    w.runCommand("modify.combine");
    pump(20);
    check(panel.running() && panel.focusedInput() == "target", "Combine waits for a target body");
    check(vp.accepts() == cmd::Accepts::Body, "and the cursor finds bodies, not faces");
    panel.setPicks("target", {refs::body(a)});
    panel.setPicks("tools", {refs::body(b)});
    panel.setChoice("op", 1);
    panel.flush();
    check(panel.previewOk(), "Combine/Cut previews" + (panel.error().isEmpty() ? std::string() : ": " + panel.error().toStdString()));
    panel.accept();
    pump(20);
    check(solidsOf(doc) == 1 && std::fabs(volumeOf(doc) - 7000) < 1e-6, "and cuts the tool out of the target");
    doc.undo();
    w.refreshAll();

    // Press Pull on an EDGE rounds it.
    w.runCommand("modify.offsetface");
    pump(20);
    check(cmd::has(vp.accepts(), cmd::Accepts::Edge) && cmd::has(vp.accepts(), cmd::Accepts::Profile),
          "Press Pull takes faces, edges and profiles");
    fc::ElementKey edge;
    for (const auto& k : doc.body().keys()) {
      if (k.kind != fc::Kind::Edge || doc.makerOf(k) != a) continue;
      const fc::Resolved r = doc.body().resolve(k);
      if (r.conf != fc::Confidence::Exact || r.shapes.empty()) continue;
      GProp_GProps g;
      BRepGProp::LinearProperties(r.one(), g);
      if (g.CentreOfMass().Distance(gp_Pnt(0, -10, -10)) < 1e-6) edge = k;
    }
    check(doc.makerOf(edge) == a, "an outer bottom edge of the first box");
    panel.setPicks("faces", {edge});
    panel.setText("d", "3");
    panel.flush();
    panel.accept();
    pump(20);
    check(doc.features().back().kind == fc::FeatureKind::FilletEdges, "pulling an edge makes a fillet");
    doc.undo();
    w.refreshAll();

    // A command that takes planes shows them, and a click on one picks it.
    w.runCommand("modify.splitbody");
    pump(20);
    vp.repaint(); pump(10);
    check(vp.commandPlaneCount() >= 3, "Split Body shows the origin planes to pick (" + std::to_string(vp.commandPlaneCount()) + ")");
    const QPointF onYZ = vp.toScreen(gp_Pnt(0, -25, 25));
    fc::ElementKey k;
    check(vp.pickAt(onYZ.x(), onYZ.y(), k) && refs::isPlane(k), "clicking beside the model on a plane picks the plane");
    mouse.click(onYZ);
    pump(10);
    check(panel.args().picks("tool").size() == 1 && refs::isPlane(panel.args().picks("tool").front()),
          "and it lands in the tool row");
    panel.flush();
    panel.accept();
    pump(20);
    check(solidsOf(doc) >= 3, "the bodies are split by that plane (" + std::to_string(solidsOf(doc)) + " solids)");
    doc.undo();
    w.refreshAll();
    check(vp.commandPlaneCount() == 0, "and the planes go away with the command");

    // Editing a feature made from several picks brings every pick back, and
    // the edit changes the same feature in place.
    w.runCommand("modify.combine");
    pump(10);
    panel.setPicks("target", {refs::body(a)});
    panel.setPicks("tools", {refs::body(b)});
    panel.flush();
    panel.accept();
    pump(10);
    const fc::FeatureId comb = doc.features().back().id;
    const std::size_t nFeat = doc.features().size();
    check(std::fabs(volumeOf(doc) - 15000) < 1e-6, "a Combine/Join to edit");
    w.editFeature(comb);
    pump(10);
    check(panel.running() && panel.args().picks("target").size() == 1 && panel.args().picks("tools").size() == 1 &&
          panel.args().picks("target").front() == refs::body(a), "Edit Feature shows the target and the tool it was made with");
    panel.setChoice("op", 2);
    panel.flush();
    panel.accept();
    pump(10);
    check(doc.features().size() == nFeat && doc.features().back().id == comb, "the edit changes that feature, not a new one");
    check(std::fabs(volumeOf(doc) - 1000) < 1e-6, "and it is now an Intersect (" + num(volumeOf(doc)) + ")");
    doc.undo(); doc.undo();
    w.refreshAll();

    // Appearance and material.
    vp.setSelection({refs::body(a)});
    w.setAppearance(QColor("#d04040"), false);
    check(doc.prop("color." + std::to_string(a)) == "#d04040", "Appearance colours the selected body");
    w.setMaterial("Aluminum");
    w.runMassProperties();
    check(std::fabs(w.lastMass() - (8000 * 2.70 + 8000 * 7.85) / 1000) < 1e-6,
          "Mass uses aluminium for that body and steel for the other (" + num(w.lastMass()) + " g)");
    vp.repaint(); pump(10);
    vp.clearSelection();
  }

  if (section("revolve about a sketch line, loft, sweep"))
  {
    w.newDesign();
    pump(20);
    fc::FeatureId sk = 0;
    fc::sketch::EntityId axisLine = 0;
    doc.transact("sketch", [&] {
      sk = doc.addSketch();
      auto* s2 = doc.sketchOf(sk);
      const auto l1 = s2->addLine(10, 0, 15, 0), l2 = s2->addLine(15, 0, 15, 5);
      const auto l3 = s2->addLine(15, 5, 10, 5), l4 = s2->addLine(10, 5, 10, 0);
      s2->constrain(ConstraintType::Coincident, {l1, l2}, {1, 0});
      s2->constrain(ConstraintType::Coincident, {l2, l3}, {1, 0});
      s2->constrain(ConstraintType::Coincident, {l3, l4}, {1, 0});
      s2->constrain(ConstraintType::Coincident, {l4, l1}, {1, 0});
      axisLine = s2->addLine(0, -5, 0, 20);
    });
    w.refreshAll();
    vp.fitAll(); vp.repaint(); pump(20);
    w.runCommand("solid.revolve");
    pump(20);
    QPointF at;
    if (vp.screenPointOf(refs::profile(sk, 0), at)) mouse.click(at);
    pump(10);
    check(panel.args().picks("profile").size() == 1, "the profile is picked");
    check(panel.focusedInput() == "axisPick", "and the axis row takes the next click");
    vp.repaint(); pump(10);
    mouse.click(vp.toScreen(gp_Pnt(0, 17, 0)));
    pump(10);
    check(panel.args().hasPick("axisPick") && refs::isCurve(panel.args().pick("axisPick")),
          "clicking the sketch line picks it as the axis");
    panel.flush();
    panel.accept();
    pump(20);
    check(std::fabs(volumeOf(doc) - M_PI * (225 - 100) * 5) < 1e-3, "and the profile spins about that line (" + num(volumeOf(doc)) + ")");
  }

  if (section("holes at sketch points, emboss"))
  {
    w.newDesign();
    pump(20);
    fc::FeatureId box = 0, sk = 0;
    doc.transact("box", [&] { box = doc.addBox(40, 30, 20); });
    fc::ElementKey top;
    for (const auto& k : doc.body().keys()) {
      if (k.kind != fc::Kind::Face) continue;
      const fc::Resolved r = doc.body().resolve(k);
      GProp_GProps g;
      if (r.conf == fc::Confidence::Exact && !r.shapes.empty()) {
        BRepGProp::SurfaceProperties(r.one(), g);
        if (g.CentreOfMass().Distance(gp_Pnt(20, 15, 20)) < 1e-6) top = k;
      }
    }
    std::uint64_t pt = 0;
    doc.transact("sk", [&] {
      sk = doc.addSketch();
      doc.setSketchPlaneOnFace(sk, top);
      pt = doc.sketchOf(sk)->addPoint(10, 10);
    });
    w.refreshAll();
    vp.setStandardView(1);
    vp.repaint(); pump(20);
    w.runCommand("modify.hole");
    pump(20);
    check(cmd::has(vp.accepts(), cmd::Accepts::SketchCurve), "Hole takes sketch points");
    const gp_Pln pl = doc.sketchPlane(sk);
    const gp_Pnt p3 = pl.Location().Translated(gp_Vec(pl.Position().XDirection()) * 10 + gp_Vec(pl.Position().YDirection()) * 10);
    mouse.click(vp.toScreen(p3));
    pump(10);
    check(panel.args().picks("face").size() == 1 && refs::isCurve(panel.args().picks("face").front()),
          "clicking the sketch point picks it");
    panel.setChoice("size", 7);      // M8
    panel.setChoice("fit", 0);       // tapped: 6.8
    panel.flush();
    panel.accept();
    pump(20);
    check(std::fabs(volumeOf(doc) - (24000 - M_PI * 3.4 * 3.4 * 20)) < 1e-3,
          "an M8 tapped hole is a 6.8 drill through (" + num(24000 - volumeOf(doc)) + ")");
    // Pattern the hole by picking its wall.
    fc::ElementKey wall;
    for (const auto& k : doc.body().keys()) {
      if (k.kind != fc::Kind::Face) continue;
      const fc::Resolved r = doc.body().resolve(k);
      if (r.conf != fc::Confidence::Lost && !r.shapes.empty() &&
          BRepAdaptor_Surface(TopoDS::Face(r.shapes.front())).GetType() == GeomAbs_Cylinder) wall = k;
    }
    w.runCommand("modify.rectpattern");
    pump(10);
    panel.setPicks("objects", {wall});
    panel.setText("count", "3");
    panel.setText("step", "10");
    panel.flush();
    check(panel.previewOk(), "a pattern of the hole previews" + (panel.error().isEmpty() ? std::string() : ": " + panel.error().toStdString()));
    panel.accept();
    pump(20);
    check(std::fabs(volumeOf(doc) - (24000 - 3 * M_PI * 3.4 * 3.4 * 20)) < 1e-3, "and makes three holes");
    (void)pt; (void)box;
  }

  if (section("construction geometry from picks"))
  {
    w.newDesign();
    pump(10);
    doc.transact("cyl", [&] { doc.addCylinder(5, 5, 0, 4, 20); });
    w.refreshAll();
    fc::ElementKey cylFace;
    for (const auto& k : doc.body().keys()) {
      if (k.kind != fc::Kind::Face) continue;
      const fc::Resolved r = doc.body().resolve(k);
      if (r.conf != fc::Confidence::Lost && !r.shapes.empty() &&
          BRepAdaptor_Surface(TopoDS::Face(r.shapes.front())).GetType() == GeomAbs_Cylinder) cylFace = k;
    }
    auto run = [&](const char* id, auto&& picks) {
      w.runCommand(id);
      pump(5);
      picks();
      panel.flush();
      const bool ok = panel.previewOk();
      panel.accept();
      pump(5);
      return ok;
    };
    check(run("construct.axiscylinder", [&] { panel.setPicks("face", {cylFace}); }) &&
          doc.datums().back().kind == fc::Datum::Kind::Axis &&
          doc.datums().back().origin.Distance(gp_Pnt(5, 5, doc.datums().back().origin.Z())) < 1e-6,
          "an axis through a cylinder lies on its axis");
    check(run("construct.point3planes", [&] { panel.setPicks("planes", {refs::plane(0, 0), refs::plane(0, 1), refs::plane(0, 2)}); }) &&
          doc.datums().back().kind == fc::Datum::Kind::Point && doc.datums().back().origin.Distance(gp_Pnt()) < 1e-9,
          "the three origin planes meet at the origin");
    check(run("construct.axis2planes", [&] { panel.setPicks("planes", {refs::plane(0, 0), refs::plane(0, 1)}); }) &&
          doc.datums().back().kind == fc::Datum::Kind::Axis && doc.datums().back().normal.IsParallel(gp_Dir(1, 0, 0), 1e-9),
          "XY and XZ meet along X");
    vp.repaint(); pump(5);
    w.runCommand("construct.axis");
    pump(5);
    vp.repaint(); pump(5);
    check(vp.commandPlaneCount() >= 2, "a command taking points shows the construction points to pick");
    panel.cancel();
  }

  if (section("inspect"))
  {
    w.newDesign();
    pump(10);
    fc::FeatureId box = 0;
    doc.transact("box", [&] { box = doc.addBox(40, 30, 20); });
    doc.transact("cyl", [&] { doc.addCylinder(80, 0, 0, 4, 20); });
    w.refreshAll();
    vp.fitAll(); vp.repaint(); pump(10);
    fc::ElementKey bottom, top, rim;
    for (const auto& k : doc.body().keys()) {
      const fc::Resolved r = doc.body().resolve(k);
      if (r.conf != fc::Confidence::Exact || r.shapes.empty()) continue;
      GProp_GProps g;
      if (k.kind == fc::Kind::Face) {
        BRepGProp::SurfaceProperties(r.one(), g);
        if (g.CentreOfMass().Distance(gp_Pnt(20, 15, 0)) < 1e-6) bottom = k;
        if (g.CentreOfMass().Distance(gp_Pnt(20, 15, 20)) < 1e-6) top = k;
      } else if (k.kind == fc::Kind::Edge && BRepAdaptor_Curve(TopoDS::Edge(r.one())).GetType() == GeomAbs_Circle) rim = k;
    }
    w.runMeasure();
    check(w.measuring(), "Measure stays open while you pick");
    vp.setSelection({bottom, top});
    pump(5);
    check(w.lastMeasure().ok && std::fabs(w.lastMeasure().value - 20) < 1e-6 && w.lastMeasure().hasLine,
          "two faces measure 20 apart, with a line between them");
    w.closeInspect();
    vp.clearSelection();
    for (int mode = 1; mode <= 3; ++mode) {
      w.runAnalysis(mode);
      vp.repaint(); pump(5);
      if (!vp.analysisShown() || vp.analysis() != mode) check(false, "analysis " + std::to_string(mode));
    }
    check(vp.analysisShown(), "zebra, curvature and draft analyses draw");
    w.runAnalysis(3);
    check(!vp.analysisShown(), "and switch off again");
    w.runMinimumRadius();
    check(std::fabs(w.lastMinRadius() - 4) < 1e-6, "the minimum radius is the cylinder's 4");
    vp.setSelection({rim});
    w.runCurvatureComb();
    check(vp.combCount() == 1, "a curvature comb on the circular edge");
    vp.setCurvatureCombs({});
    vp.clearSelection();
    w.runSectionAnalysis();
    check(vp.sectionOn(), "Section Analysis cuts the view");
    w.sectionOffset()->setValue(5);
    pump(5);
    check(vp.sectionOn(), "and follows its offset");
    w.closeInspect();
    check(!vp.sectionOn(), "closing it puts the model back");
    vp.setColorCycling(true); vp.repaint(); pump(5);
    vp.setIsocurves(true); vp.repaint(); pump(5);
    vp.setColorCycling(false); vp.setIsocurves(false);
    (void)box;
  }

  if (section("every sketch tool"))
  {
    w.newDesign();
    pump(10);
    ss.enter(SketchPlane());
    pump(10);
    vp.setSketchGridVisible(false);
    auto* sk = ss.sketch();
    struct Count { int lines, circles, arcs, splines, points, ellipses; };
    auto count = [&] {
      Count c{0, 0, 0, 0, 0, 0};
      for (const auto& e : sk->entities()) {
        if (e.type == GeomType::Line) c.lines++;
        else if (e.type == GeomType::Circle) c.circles++;
        else if (e.type == GeomType::Arc) c.arcs++;
        else if (e.type == GeomType::BSpline) c.splines++;
        else if (e.type == GeomType::Point) c.points++;
        else if (e.type == GeomType::Ellipse) c.ellipses++;
      }
      return c;
    };
    // The view big enough for everything, flat on.
    vp.orientTo(SketchPlane());
    vp.view()->SetSize(260);
    vp.view()->SetAt(60, 80, 0);
    vp.repaint(); pump(10);
    auto draw = [&](SketchTool t, std::initializer_list<std::pair<double, double>> pts, bool enter = false) {
      w.setSketchTool(t);
      const Count before = count();
      for (const auto& q : pts) mouse.click(P(q.first, q.second));
      if (enter) mouse.key(Qt::Key_Return);
      mouse.key(Qt::Key_Escape);
      mouse.key(Qt::Key_Escape);
      pump(5);
      const Count after = count();
      return Count{after.lines - before.lines, after.circles - before.circles, after.arcs - before.arcs,
                   after.splines - before.splines, after.points - before.points, after.ellipses - before.ellipses};
    };
    auto c = draw(SketchTool::Rectangle3Point, {{0, 0}, {20, 0}, {20, 10}});
    check(c.lines == 4, "3-point rectangle: four lines");
    c = draw(SketchTool::RectangleCenter, {{50, 5}, {60, 10}});
    check(c.lines == 4, "centre rectangle: four lines");
    c = draw(SketchTool::Circle2Point, {{0, 40}, {10, 40}});
    check(c.circles == 1, "2-point circle");
    c = draw(SketchTool::Circle3Point, {{30, 40}, {40, 40}, {35, 45}});
    check(c.circles == 1, "3-point circle");
    c = draw(SketchTool::Arc3Point, {{60, 40}, {70, 40}, {65, 44}});
    check(c.arcs == 1, "3-point arc");
    c = draw(SketchTool::ArcCenterPoint, {{90, 40}, {95, 40}, {90, 45}});
    check(c.arcs == 1, "centre point arc");
    c = draw(SketchTool::PolygonInscribed, {{0, 80}, {5, 80}});
    check(c.lines >= 3, "inscribed polygon (" + std::to_string(c.lines) + " sides)");
    c = draw(SketchTool::PolygonCircumscribed, {{110, 80}, {115, 80}});
    check(c.lines >= 3, "circumscribed polygon");
    c = draw(SketchTool::PolygonEdge, {{20, 80}, {26, 80}});
    check(c.lines >= 3, "edge polygon");
    c = draw(SketchTool::Ellipse, {{50, 80}, {60, 80}, {50, 84}});
    check(c.ellipses == 1, "ellipse");
    c = draw(SketchTool::SlotOverall, {{70, 80}, {90, 80}, {80, 83}});
    check(c.lines == 2 && c.arcs == 2, "overall slot");
    c = draw(SketchTool::SlotCenterToCenter, {{70, 95}, {90, 95}, {80, 98}});
    check(c.lines == 2 && c.arcs == 2, "centre to centre slot");
    c = draw(SketchTool::SlotCenterPoint, {{10, 110}, {18, 110}, {10, 113}});
    check(c.lines == 2 && c.arcs == 2, "centre point slot");
    auto profileCount = [&] { return int(fc::profilesOf(*sk).size()); };
    int pc = profileCount();
    c = draw(SketchTool::SlotArcCenter, {{40, 110}, {50, 110}, {40, 120}, {52, 110}});
    check(c.arcs == 4 && profileCount() == pc + 1, "centre point arc slot, a closed profile");
    pc = profileCount();
    c = draw(SketchTool::SlotArc3Point, {{70, 110}, {90, 110}, {80, 116}, {80, 119}});
    check(c.arcs == 4 && profileCount() == pc + 1, "3-point arc slot, a closed profile");
    c = draw(SketchTool::LineMidpoint, {{0, 150}, {10, 150}});
    {
      double a = 0, b = 0, cc = 0, d = 0;
      for (const auto& e : sk->entities()) if (e.type == GeomType::Line) sk->lineOf(e.id, a, b, cc, d);
      check(c.lines == 1 && std::fabs(std::min(a, cc) + 10) < 0.5 && std::fabs(std::max(a, cc) - 10) < 0.5,
            "midpoint line runs both ways from its middle");
    }
    draw(SketchTool::Line, {{20, 140}, {45, 140}});
    draw(SketchTool::Line, {{20, 141}, {20, 165}});
    c = draw(SketchTool::Circle2Tangent, {{32, 140}, {20, 155}, {27, 147}});
    check(c.circles == 1, "2-tangent circle");
    c = draw(SketchTool::SplineFit, {{50, 150}, {55, 156}, {60, 150}, {65, 156}}, true);
    bool through = false;
    for (const auto& e : sk->entities())
      if (e.type == GeomType::BSpline)
        for (const QPointF& q : sampleEntity(*sk, e)) if (std::hypot(q.x() - 55, q.y() - 156) < 0.3) through = true;
    check(c.splines == 1 && through, "fit point spline passes through its points");
    {
      // The fit points stay the spline's points, and a handle sets the tangent.
      fc::sketch::EntityId fitId = 0;
      for (const auto& e : sk->entities()) if (e.type == GeomType::BSpline && e.fit) fitId = e.id;
      check(fitId != 0, "a fit point spline keeps its fit points");
      ss.clearSelection();
      ss.selectEntity(fitId);
      w.setSketchTool(SketchTool::Select);
      double qx = 0, qy = 0, tx = 0, ty = 0;
      bool set = true;
      sk->pointAt(fitId, 1, qx, qy);
      sk->fitHandle(fitId, 1, tx, ty, set);
      check(!set && std::hypot(tx, ty) > 0.1, "a free fit point shows the curve's own handle");
      ss.pointerPressed(qx + tx, qy + ty, false);
      ss.pointerMoved(qx + tx + 1, qy + ty + 1, false);
      ss.pointerMoved(qx + 3, qy + 3, false);
      ss.pointerReleased(qx + 3, qy + 3, false);
      sk->fitHandle(fitId, 1, tx, ty, set);
      // Where the curve passes that point, it now runs at 45 degrees.
      double bestS = 0, bestD = 1e9;
      for (int i = 0; i <= 2000; ++i) {
        double x, y;
        sk->splinePoint(fitId, i / 2000.0, x, y);
        if (const double d = std::hypot(x - qx, y - qy); d < bestD) { bestD = d; bestS = i / 2000.0; }
      }
      double x0, y0, x1, y1;
      sk->splinePoint(fitId, bestS - 0.002, x0, y0);
      sk->splinePoint(fitId, bestS + 0.002, x1, y1);
      check(set && std::fabs(tx - 3) < 1e-9 && std::fabs(ty - 3) < 1e-9 && bestD < 1e-2 &&
                std::fabs(std::atan2(y1 - y0, x1 - x0) - M_PI / 4) < 0.02,
            "dragging a fit point's handle turns the curve there (" + num(std::atan2(y1 - y0, x1 - x0) * 180 / M_PI) + " deg)");
      ss.freeSplineTangents();
      sk->fitHandle(fitId, 1, tx, ty, set);
      check(!set, "free tangents lets it run free again");
      check(ss.toggleCurvatureComb() == 1, "the curvature comb turns on for the selected spline");
      vp.repaint(); pump(5);
      check(vp.painter().stats().combTeeth > 10, "and draws its teeth (" + std::to_string(vp.painter().stats().combTeeth) + ")");
      ss.toggleCurvatureComb();
      vp.repaint(); pump(5);
      check(vp.painter().stats().combTeeth == 0, "and goes again");
      ss.clearSelection();
    }
    c = draw(SketchTool::Conic, {{80, 150}, {100, 150}, {90, 160}});
    check(c.splines == 1, "conic curve");
    c = draw(SketchTool::Point, {{110, 150}});
    check(c.points == 1, "point");
    // Modify: a chamfer on a fresh rectangle's corner.
    draw(SketchTool::Rectangle2Point, {{0, 180}, {30, 200}});
    c = draw(SketchTool::SketchChamfer, {{3, 180}, {0, 183}});
    check(c.lines == 1, "sketch chamfer cuts the corner with a line");
    // Distance and angle: 3 along the top edge at 30 degrees meets the side 3 tan 30 down.
    ss.setChamferAngle(30 * M_PI / 180);
    draw(SketchTool::SketchChamfer, {{27, 200}, {30, 197}});
    ss.setChamferAngle(0);
    bool angled = false;
    for (const auto& e : sk->entities()) {
      double l[4];
      if (e.type == GeomType::Line && sk->lineOf(e.id, l[0], l[1], l[2], l[3]) &&
          std::fabs(std::hypot(l[2] - l[0], l[3] - l[1]) - std::sqrt(12.0)) < 0.05) angled = true;
    }
    check(angled, "distance-and-angle sketch chamfer");
    // Move/copy and scale the selection.
    ss.clearSelection();
    fc::sketch::EntityId circ = 0;
    for (const auto& e : sk->entities()) if (e.type == GeomType::Circle) circ = e.id;
    ss.selectEntity(circ);
    const int n0 = int(sk->entities().size());
    check(ss.transformSelection(0, 30, 0, 1, true) == 1 && int(sk->entities().size()) == n0 + 1, "move/copy makes a moved copy");
    double cx0, cy0, r0;
    sk->circleOf(ss.selection().front(), cx0, cy0, r0);
    ss.transformSelection(0, 0, 0, 2, false);
    double cx1, cy1, r1;
    sk->circleOf(ss.selection().front(), cx1, cy1, r1);
    check(std::fabs(r1 - 2 * r0) < 1e-6, "sketch scale doubles it");
    ss.selectAll();
    check(ss.selection().size() == sk->entities().size(), "select all");
    ss.invertSelection();
    check(ss.selection().empty(), "invert selection");
    w.discardSketch();
    pump(5);
  }

  if (section("sketch modify tools and constraints"))
  {
    ss.enter(SketchPlane());
    pump(10);
    vp.orientTo(SketchPlane());
    vp.view()->SetSize(160);
    vp.view()->SetAt(40, 40, 0);
    vp.repaint(); pump(10);
    auto* sk = ss.sketch();
    auto lineEnds = [&](fc::sketch::EntityId id) {
      double a, b, c, d; sk->lineOf(id, a, b, c, d); return std::array<double, 4>{a, b, c, d};
    };
    auto lineNear = [&](double u, double v) {
      fc::sketch::EntityId best = 0; double bd = 1e9;
      for (const auto& e : sk->entities()) {
        if (e.type != GeomType::Line) continue;
        const auto l = lineEnds(e.id);
        const double dx = l[2] - l[0], dy = l[3] - l[1], len2 = dx * dx + dy * dy;
        const double t = std::clamp(((u - l[0]) * dx + (v - l[1]) * dy) / len2, 0.0, 1.0);
        const double dd = std::hypot(u - l[0] - t * dx, v - l[1] - t * dy);
        if (dd < bd) { bd = dd; best = e.id; }
      }
      return best;
    };
    auto use = [&](SketchTool t, std::initializer_list<std::pair<double, double>> pts) {
      w.setSketchTool(t);
      for (const auto& q : pts) mouse.click(P(q.first, q.second));
      // Offset and Round have a window: Enter keeps what it shows (Esc would
      // put the sketch back).
      if (t == SketchTool::Offset || t == SketchTool::SketchFillet) mouse.key(Qt::Key_Return);
      mouse.key(Qt::Key_Escape); mouse.key(Qt::Key_Escape);
      pump(5);
    };
    const int nl = [&] { int n = 0; for (const auto& e : sk->entities()) n += e.type == GeomType::Line; return n; }();
    (void)nl;
    // Trim: a cross, the right arm clicked away.
    const auto h = sk->addLine(0, 0, 20, 0), v = sk->addLine(10, -10, 10, 10);
    (void)h; (void)v;
    ss.markUndo();
    use(SketchTool::Trim, {{16, 0}});
    {
      const auto l = lineEnds(lineNear(5, 0));
      check(std::fabs(std::max(l[0], l[2]) - 10) < 1e-6, "trim cuts the clicked piece back to the crossing");
    }
    // Extend: a short line reaches the wall in front of it.
    const auto s1 = sk->addLine(0, 20, 5, 20);
    sk->addLine(15, 15, 15, 25);
    use(SketchTool::Extend, {{4, 20}});
    {
      fc::sketch::EntityId id = lineNear(2, 20);
      const auto l = lineEnds(id);
      check(std::fabs(std::max(l[0], l[2]) - 15) < 1e-6, "extend runs the line to the next curve");
    }
    (void)s1;
    // Break: one line in two at the crossing.
    sk->addLine(0, 40, 20, 40);
    sk->addLine(10, 35, 10, 45);
    const int before = int(sk->entities().size());
    use(SketchTool::Break, {{5, 40}});
    check(int(sk->entities().size()) == before + 1, "break splits the line where it is crossed");
    // Offset a chain: an L of two lines, offset as one joined chain.
    const auto la = sk->addLine(40, 0, 60, 0), lb = sk->addLine(60, 0, 60, 20);
    sk->constrain(ConstraintType::Coincident, {la, lb}, {1, 0});
    ss.clearSelection();
    ss.selectEntity(la);
    ss.toggleSelect(lb);
    const int beforeOffset = int(sk->entities().size());
    use(SketchTool::Offset, {{55, 3}});
    check(int(sk->entities().size()) == beforeOffset + 2, "offset copies the chain (" + std::to_string(int(sk->entities().size()) - beforeOffset) + " curves)");
    // Fillet a corner.
    sk->addLine(0, 60, 20, 60);
    sk->addLine(20, 60, 20, 80);
    const int arcs0 = [&] { int n = 0; for (const auto& e : sk->entities()) n += e.type == GeomType::Arc; return n; }();
    use(SketchTool::SketchFillet, {{17, 60}, {20, 63}});
    const int arcs1 = [&] { int n = 0; for (const auto& e : sk->entities()) n += e.type == GeomType::Arc; return n; }();
    check(arcs1 == arcs0 + 1, "sketch fillet rounds the corner");
    // Mirror about a line.
    const auto axis = sk->addLine(80, 0, 80, 40);
    const auto m1 = sk->addCircle(70, 20, 3);
    (void)axis;
    ss.selectEntity(m1);
    const int beforeMirror = int(sk->entities().size());
    use(SketchTool::MirrorGeometry, {{80, 30}});
    bool mirrored = false;
    for (const auto& e : sk->entities()) {
      double cx, cy, r;
      if (e.type == GeomType::Circle && sk->circleOf(e.id, cx, cy, r) && std::fabs(cx - 90) < 1e-6 && std::fabs(cy - 20) < 1e-6) mirrored = true;
    }
    check(int(sk->entities().size()) > beforeMirror && mirrored, "mirror reflects the circle across the line");
    // Patterns.
    ss.selectEntity(m1);
    check(ss.patternSelection(3, 0, 10) > 0, "rectangular sketch pattern");
    ss.selectEntity(m1);
    check(ss.patternSelectionCircular(4, 70, 30, 2 * M_PI) > 0, "circular sketch pattern");
    // Constraints act on what is selected.
    const auto p1 = sk->addLine(0, 100, 20, 103), p2 = sk->addLine(0, 110, 20, 118);
    ss.selectEntity(p1); ss.toggleSelect(p2);
    ss.applyConstraintTool(SketchTool::ConParallel);
    {
      const auto a = lineEnds(p1), b = lineEnds(p2);
      const double c = (a[2] - a[0]) * (b[3] - b[1]) - (a[3] - a[1]) * (b[2] - b[0]);
      check(std::fabs(c) < 1e-6, "parallel makes the lines parallel");
    }
    ss.selectEntity(p1); ss.toggleSelect(p2);
    ss.applyConstraintTool(SketchTool::ConEqual);
    {
      const auto a = lineEnds(p1), b = lineEnds(p2);
      check(std::fabs(std::hypot(a[2] - a[0], a[3] - a[1]) - std::hypot(b[2] - b[0], b[3] - b[1])) < 1e-6, "equal makes them the same length");
    }
    ss.selectEntity(p1);
    ss.applyConstraintTool(SketchTool::ConHorizVert);
    {
      const auto a = lineEnds(p1);
      check(std::fabs(a[3] - a[1]) < 1e-6, "horizontal levels a line");
    }
    const auto q1 = sk->addLine(40, 100, 60, 104), q2 = sk->addLine(40, 110, 44, 128);
    ss.selectEntity(q1); ss.toggleSelect(q2);
    ss.applyConstraintTool(SketchTool::ConPerpendicular);
    {
      const auto a = lineEnds(q1), b = lineEnds(q2);
      check(std::fabs((a[2] - a[0]) * (b[2] - b[0]) + (a[3] - a[1]) * (b[3] - b[1])) < 1e-6, "perpendicular squares them");
    }
    const auto c1 = sk->addCircle(80, 100, 5), c2 = sk->addCircle(83, 102, 2);
    ss.selectEntity(c1); ss.toggleSelect(c2);
    ss.applyConstraintTool(SketchTool::ConConcentric);
    {
      double x1, y1, r1, x2, y2, r2;
      sk->circleOf(c1, x1, y1, r1); sk->circleOf(c2, x2, y2, r2);
      check(std::hypot(x1 - x2, y1 - y2) < 1e-6, "concentric shares a centre");
    }
    const auto tl = sk->addLine(60, 140, 100, 141), tc = sk->addCircle(80, 150, 4);
    ss.selectEntity(tl); ss.toggleSelect(tc);
    ss.applyConstraintTool(SketchTool::ConTangent);
    {
      const auto a = lineEnds(tl);
      double cx, cy, r; sk->circleOf(tc, cx, cy, r);
      const double dx = a[2] - a[0], dy = a[3] - a[1];
      const double dd = std::fabs((cx - a[0]) * dy - (cy - a[1]) * dx) / std::hypot(dx, dy);
      check(std::fabs(dd - r) < 1e-6, "tangent sets the circle on the line");
    }
    // A spline running on from a line: Curvature makes it leave straight.
    {
      const auto gl = sk->addLine(120, 100, 140, 100);
      const auto gs = sk->addFitSpline({{142, 101}, {150, 106}, {160, 118}});
      double x, y, dx, dy, k;
      ss.selectEntity(gl); ss.toggleSelect(gs);
      const bool apart = ss.applyConstraintTool(SketchTool::ConCurvature);
      sk->constrain(ConstraintType::Coincident, {gl, gs}, {1, 0});
      sk->solve();
      ss.selectEntity(gl); ss.toggleSelect(gs);
      const bool joined = ss.applyConstraintTool(SketchTool::ConCurvature);
      sk->splineEnd(gs, false, x, y, dx, dy, k);
      int curv = 0;
      for (const auto& c : sk->constraints()) curv += c.type == ConstraintType::Curvature;
      check(!apart, "Curvature is refused while the spline does not meet the line");
      check(joined && curv == 1 && std::fabs(dy) < 1e-9 && std::fabs(k) < 1e-9,
            "and once they are joined runs the spline on with no kink and no bend (" + num(k) + ")");
    }
    w.discardSketch();
    pump(5);
  }

  if (section("selection tools and timeline groups"))
  {
    w.newDesign();
    pump(10);
    doc.transact("a", [&] { doc.addBoxAt(0, 0, 0, 20, 20, 20, 0); });
    doc.transact("b", [&] { doc.addBoxAt(40, 0, 0, 20, 20, 20, 0); });
    doc.transact("c", [&] { doc.addBoxAt(80, 0, 0, 20, 20, 20, 0); });
    w.refreshAll();
    vp.fitAll(); vp.repaint(); pump(10);
    w.selectAllBodies();
    check(vp.selectionCount() == 3, "Select All takes every body");
    vp.setSelection({refs::body(doc.bodies().front().id)});
    w.invertBodySelection();
    check(vp.selectionCount() == 2, "Invert Selection takes the others");
    w.isolateSelection(true);
    check(!vp.bodyVisible(doc.bodies().front().id), "Isolate hides the rest");
    w.isolateSelection(false);
    check(vp.bodyVisible(doc.bodies().front().id), "and Unisolate shows them again");
    vp.clearSelection();
    w.setSelectionFilter(cmd::Accepts::Body);
    const QPointF onA = vp.toScreen(gp_Pnt(10, 10, 20));
    mouse.click(onA);
    check(vp.selectionCount() == 1 && refs::isBody(vp.selectionKey()), "with body priority a click takes the whole body");
    w.setSelectionFilter(cmd::Accepts::Any);
    vp.clearSelection();
    const auto cands = vp.candidatesAt(onA.x(), onA.y());
    bool face = false, body = false;
    for (const auto& k : cands) { face |= refs::isCell(k) && k.kind == fc::Kind::Face; body |= refs::isBody(k); }
    check(face && body, "Select Other offers the face and the body under the cursor");
    // Groups.
    const auto ids = std::vector<fc::FeatureId>{doc.features()[0].id, doc.features()[1].id};
    w.makeGroup(ids[0], ids[1], "Blocks");
    check(w.timeline()->visibleNodes() == 2, "a collapsed group is one node in the timeline");
    w.toggleGroup(0);
    check(w.timeline()->visibleNodes() == 3, "expanded, its features are back");
    w.toggleGroup(0);
    fc::Document back;
    const std::string path = (QDir::tempPath() + "/facecad-selftest/groups.fcad").toStdString();
    check(fc::saveDocument(doc, path).ok && fc::loadDocument(path, back).ok &&
          Timeline::groupsOf(back).size() == 1 && Timeline::groupsOf(back).front().name == "Blocks",
          "groups are saved with the design");
  }

  if (section("the surface workspace"))
  {
    w.newDesign();
    pump(10);
    check(w.action("Patch") && w.action("Stitch") && w.action("Surface Extrude") && w.action("Boundary Fill"),
          "the Surface tools are on the toolbar");
    fc::FeatureId bot = 0, top = 0;
    doc.transact("bot", [&] { bot = doc.addSketch(); auto* s2 = doc.sketchOf(bot);
      const auto a = s2->addLine(0, 0, 10, 0), b = s2->addLine(10, 0, 10, 10), c2 = s2->addLine(10, 10, 0, 10), d2 = s2->addLine(0, 10, 0, 0);
      s2->constrain(ConstraintType::Coincident, {a, b}, {1, 0}); s2->constrain(ConstraintType::Coincident, {b, c2}, {1, 0});
      s2->constrain(ConstraintType::Coincident, {c2, d2}, {1, 0}); s2->constrain(ConstraintType::Coincident, {d2, a}, {1, 0}); });
    doc.transact("top", [&] { top = doc.addSketch(); doc.setSketchPlane(top, gp_Pnt(0, 0, 10), gp_Dir(0, 0, 1), gp_Dir(1, 0, 0));
      auto* s2 = doc.sketchOf(top);
      const auto a = s2->addLine(0, 0, 10, 0), b = s2->addLine(10, 0, 10, 10), c2 = s2->addLine(10, 10, 0, 10), d2 = s2->addLine(0, 10, 0, 0);
      s2->constrain(ConstraintType::Coincident, {a, b}, {1, 0}); s2->constrain(ConstraintType::Coincident, {b, c2}, {1, 0});
      s2->constrain(ConstraintType::Coincident, {c2, d2}, {1, 0}); s2->constrain(ConstraintType::Coincident, {d2, a}, {1, 0}); });
    w.refreshAll();
    std::vector<fc::ElementKey> botCurves, topCurves;
    for (const auto& e : doc.sketchOf(bot)->entities()) botCurves.push_back(refs::curve(bot, e.id));
    for (const auto& e : doc.sketchOf(top)->entities()) topCurves.push_back(refs::curve(top, e.id));
    auto run = [&](const char* id, auto&& setup) {
      w.runCommand(id);
      pump(5);
      setup();
      panel.flush();
      const bool ok = panel.previewOk();
      if (!ok) std::printf("      %s: %s\n", id, panel.error().toStdString().c_str());
      panel.accept();
      pump(5);
      return ok;
    };
    check(run("surface.extrude", [&] { panel.setPicks("curves", botCurves); panel.setText("d", "10"); }), "surface extrude of the square: four walls");
    check(run("surface.patch", [&] { panel.setPicks("boundary", botCurves); }), "a patch closes the bottom");
    check(run("surface.patch", [&] { panel.setPicks("boundary", topCurves); }), "and another the top");
    check(solidsOf(doc) == 0 && doc.bodies().size() == 3, "three surface bodies, no solid yet");
    std::vector<fc::ElementKey> all;
    for (const auto& b : doc.bodies()) all.push_back(refs::body(b.id));
    check(run("surface.stitch", [&] { panel.setPicks("objects", all); }), "stitch them");
    check(solidsOf(doc) == 1 && std::fabs(volumeOf(doc) - 1000) < 1e-6, "into a solid box");
    vp.fitAll(); vp.repaint(); pump(5);
  }

  if (section("primitives and solid edits, checked by volume"))
  {
    auto fresh = [&] { w.newDesign(); pump(5); };
    auto run = [&](const char* id, std::initializer_list<std::pair<const char*, const char*>> vals,
                   std::initializer_list<std::pair<const char*, int>> choices = {}) {
      w.runCommand(id);
      pump(5);
      for (const auto& [k, v] : vals) panel.setText(k, v);
      for (const auto& [k, v] : choices) panel.setChoice(k, v);
      panel.flush();
      const bool ok = panel.previewOk();
      if (!ok) std::printf("      %s: %s\n", id, panel.error().toStdString().c_str());
      panel.accept();
      pump(5);
      return ok;
    };
    auto near = [](double a, double b, double rel) { return std::fabs(a - b) <= rel * std::max(1.0, std::fabs(b)); };
    fresh();
    check(run("solid.cylinder", {{"r", "10"}, {"h", "30"}}) && near(volumeOf(doc), M_PI * 100 * 30, 1e-6), "cylinder");
    fresh();
    check(run("solid.sphere", {{"r", "20"}}) && near(volumeOf(doc), 4.0 / 3 * M_PI * 8000, 1e-6), "sphere");
    fresh();
    check(run("solid.torus", {{"R", "30"}, {"r", "8"}}) && near(volumeOf(doc), 2 * M_PI * M_PI * 30 * 64, 1e-6), "torus");
    fresh();
    check(run("solid.cone", {{"r1", "15"}, {"r2", "0"}, {"h", "30"}}) && near(volumeOf(doc), M_PI * 225 * 30 / 3, 1e-6), "cone");
    fresh();
    check(run("solid.wedge", {{"dx", "40"}, {"dy", "30"}, {"dz", "20"}, {"tx", "12"}}) && near(volumeOf(doc), 26 * 20 * 30, 1e-6), "wedge");
    fresh();
    check(run("solid.coil", {{"r", "20"}, {"pitch", "8"}, {"turns", "4"}, {"wire", "2"}}) &&
          near(volumeOf(doc), M_PI * 4 * std::hypot(2 * M_PI * 20, 8) * 4, 0.02), "coil (" + num(volumeOf(doc)) + ")");
    // Edits on a 40 x 30 x 20 box.
    auto box = [&] { fresh(); run("solid.box", {{"dx", "40"}, {"dy", "30"}, {"dz", "20"}}); };
    auto topFace = [&] {
      for (const auto& k : doc.body().keys()) {
        const fc::Resolved r = doc.body().resolve(k);
        if (k.kind != fc::Kind::Face || r.conf != fc::Confidence::Exact || r.shapes.empty()) continue;
        GProp_GProps g; BRepGProp::SurfaceProperties(r.one(), g);
        if (g.CentreOfMass().Distance(gp_Pnt(20, 15, 20)) < 1e-6) return k;
      }
      return fc::ElementKey();
    };
    auto sideFace = [&] {
      for (const auto& k : doc.body().keys()) {
        const fc::Resolved r = doc.body().resolve(k);
        if (k.kind != fc::Kind::Face || r.conf != fc::Confidence::Exact || r.shapes.empty()) continue;
        GProp_GProps g; BRepGProp::SurfaceProperties(r.one(), g);
        if (g.CentreOfMass().Distance(gp_Pnt(40, 15, 10)) < 1e-6) return k;
      }
      return fc::ElementKey();
    };
    box();
    w.runCommand("modify.shell"); pump(5);
    panel.setPicks("faces", {topFace()}); panel.setText("t", "2"); panel.flush(); panel.accept(); pump(5);
    check(near(volumeOf(doc), 24000 - 36 * 26 * 18, 1e-6), "shell 2 inside, top open (" + num(volumeOf(doc)) + ")");
    box();
    w.runCommand("modify.draft"); pump(5);
    panel.setPicks("faces", {sideFace()}); panel.setText("angle", "5"); panel.flush(); panel.accept(); pump(5);
    check(volumeOf(doc) < 24000 - 1 || volumeOf(doc) > 24000 + 1, "draft tilts a side face (" + num(volumeOf(doc)) + ")");
    box();
    check(run("modify.scale", {{"s", "2"}}) && near(volumeOf(doc), 24000 * 8, 1e-6), "uniform scale 2 is 8 times the volume");
    box();
    check(run("modify.thicken", {{"t", "2"}}) && volumeOf(doc) > 24000 + 100, "thicken grows the body");
    box();
    check(run("modify.splitbody", {{"at", "20"}}, {{"normal", 0}}) && solidsOf(doc) == 2 && near(volumeOf(doc), 24000, 1e-6), "split body by a plane");
    // A hole on a face: one face, into it, with the drill point it is offered.
    box();
    {
      const fc::ElementKey t7 = topFace(), s7 = sideFace();
      w.runCommand("modify.hole"); pump(5);
      panel.setPicks("face", {t7, s7});
      panel.flush();
      const bool refused = !panel.previewOk() && panel.error().contains("one face");
      panel.cancel(); pump(5);
      check(refused, "two faces picked for one hole are refused with the reason, not half drilled");
    }
    box();
    w.runCommand("modify.hole"); pump(5);
    panel.setPicks("face", {topFace()});
    panel.setText("depth", "10");
    panel.flush();
    {
      const bool tipShown = panel.rowShown("tip"), flipShown = panel.rowShown("flip"), uShown = panel.rowShown("u");
      panel.accept(); pump(5);
      // 6 across and 10 deep, then the cone a 118 degree drill leaves.
      const double point = M_PI * 9 * (3 / std::tan(59 * M_PI / 180)) / 3;
      const double removed = 24000 - volumeOf(doc);
      check(tipShown && near(removed, M_PI * 9 * 10 + point, 1e-4),
            "a blind hole on a face has the drill point it offers (" + num(removed) + " removed)");
      check(!flipShown && uShown, "Flip Direction is not offered where it does nothing; the place on the face is");
      const fc::FeatureId hole = doc.features().back().id;
      w.editFeature(hole); pump(5);
      const double tipSeen = panel.args().number("tip");
      panel.setText("tip", "0"); panel.flush(); panel.accept(); pump(5);
      const double flat = 24000 - volumeOf(doc);
      check(near(tipSeen, 118 * M_PI / 180, 1e-9) && near(flat, M_PI * 9 * 10, 1e-6),
            "its edit opens on 118 degrees, and 0 leaves a flat bottom (" + num(flat) + " removed)");
    }
    w.setDesignUnits("in");
    w.runCommand("modify.hole"); pump(5);
    {
      const double shown = panel.args().number("u");
      const bool bare = panel.unitOfRow("u").isEmpty();
      panel.setText("u", "0.25"); panel.flush();
      const double typed = panel.args().number("u");
      panel.cancel(); pump(5);
      check(bare && std::fabs(shown - 0.5) < 1e-9 && std::fabs(typed - 0.25) < 1e-9,
            "in an inch design the hole's place on the face is still a fraction (" + num(shown) + ", then " + num(typed) + ")");
    }
    w.setDesignUnits("mm");
    box();
    check(run("modify.mirror", {{"at", "0"}}, {{"normal", 0}}) && near(volumeOf(doc), 48000, 1e-6), "mirror the body about YZ");
    box();
    check(run("construct.offsetplane", {{"d", "25"}}, {{"base", 0}}) && !doc.datums().empty() &&
          std::fabs(doc.datums().back().origin.Z() - 25) < 1e-6, "offset plane 25 above XY");
    w.runMassProperties();
    check(w.statusText().contains("Centre of mass"), "center of mass reports");
    w.runBoundingBox();
    check(w.statusText().contains("Overall size"), "bounding box reports");
    w.runModelStatistics();
    check(!w.statusText().isEmpty(), "model statistics report");
    w.runInterference();
    check(w.statusText().contains("one body") || w.statusText().contains("overlap") || w.statusText().contains("do not"), "interference reports");
  }

  if (section("sketch behaviours"))
  {
    w.newDesign();
    pump(5);
    ss.enter(SketchPlane());
    pump(5);
    vp.orientTo(SketchPlane());
    vp.view()->SetSize(120);
    vp.view()->SetAt(30, 30, 0);
    vp.repaint(); pump(5);
    auto* sk = ss.sketch();
    auto hasH = [&] {
      int n = 0;
      for (const auto& c : sk->constraints()) n += c.type == ConstraintType::Horizontal;
      return n;
    };
    w.setSketchTool(SketchTool::Line);
    const int h0 = hasH();
    mouse.click(P(0, 0)); mouse.click(P(30, 0.4));
    mouse.key(Qt::Key_Escape); mouse.key(Qt::Key_Escape);
    check(hasH() == h0 + 1, "a nearly level line is made horizontal");
    const int h1 = hasH();
    mouse.click(P(0, 20), Qt::ControlModifier); mouse.click(P(30, 20.4), Qt::ControlModifier);
    mouse.key(Qt::Key_Escape); mouse.key(Qt::Key_Escape);
    check(hasH() == h1, "holding Ctrl suppresses that");
    // A tangent arc carries on from the end of a line.
    w.setSketchTool(SketchTool::Line);
    mouse.click(P(0, 40)); mouse.click(P(20, 40));
    mouse.key(Qt::Key_Escape); mouse.key(Qt::Key_Escape);
    w.setSketchTool(SketchTool::ArcTangent);
    int arcs = 0, tangents = 0;
    mouse.click(P(20, 40)); mouse.click(P(30, 50));
    mouse.key(Qt::Key_Escape); mouse.key(Qt::Key_Escape);
    for (const auto& e : sk->entities()) arcs += e.type == GeomType::Arc;
    for (const auto& c : sk->constraints()) tangents += c.type == ConstraintType::Tangent;
    check(arcs == 1 && tangents >= 1, "tangent arc from the end of a line");
    w.discardSketch();
    pump(5);
    // Project: the edges of the face being sketched on come in.
    doc.transact("box", [&] { doc.addBox(40, 30, 20); });
    w.refreshAll();
    fc::ElementKey top;
    for (const auto& k : doc.body().keys()) {
      const fc::Resolved r = doc.body().resolve(k);
      if (k.kind != fc::Kind::Face || r.conf != fc::Confidence::Exact || r.shapes.empty()) continue;
      GProp_GProps g; BRepGProp::SurfaceProperties(r.one(), g);
      if (g.CentreOfMass().Distance(gp_Pnt(20, 15, 20)) < 1e-6) top = k;
    }
    vp.setSelection({top});
    w.startSketch();
    pump(5);
    const int projected = ss.active() ? ss.projectBodyEdges() : -1;
    if (projected != 4) std::printf("      active %d projected %d plane n=(%g,%g,%g) o=(%g,%g,%g)\n", ss.active(), projected,
        ss.plane().normal.X(), ss.plane().normal.Y(), ss.plane().normal.Z(), ss.plane().origin.X(), ss.plane().origin.Y(), ss.plane().origin.Z());
    check(projected == 4, "Project brings the face's four edges in");
    w.discardSketch();
    pump(5);
  }

  if (section("align, placed primitives, point to point"))
  {
    w.newDesign();
    pump(5);
    fc::FeatureId a = 0, b = 0;
    doc.transact("a", [&] { a = doc.addBoxAt(0, 0, 0, 20, 20, 20, 0); });
    doc.transact("b", [&] { b = doc.addBoxAt(50, 0, 0, 10, 10, 10, 0); });
    w.refreshAll();
    auto faceAt = [&](const gp_Pnt& c) {
      for (const auto& k : doc.body().keys()) {
        const fc::Resolved r = doc.body().resolve(k);
        if (k.kind != fc::Kind::Face || r.conf != fc::Confidence::Exact || r.shapes.empty()) continue;
        GProp_GProps g; BRepGProp::SurfaceProperties(r.one(), g);
        if (g.CentreOfMass().Distance(c) < 1e-6) return k;
      }
      return fc::ElementKey();
    };
    w.runCommand("modify.align"); pump(5);
    panel.setPicks("bodies", {refs::body(b)});
    panel.setPicks("from", {faceAt(gp_Pnt(55, 5, 0))});
    panel.setPicks("to", {faceAt(gp_Pnt(10, 10, 20))});
    panel.flush();
    check(panel.previewOk(), "align previews");
    panel.accept(); pump(5);
    {
      Bnd_Box bb;
      for (const auto& body : doc.bodies()) if (body.id == b) BRepBndLib::Add(body.shape, bb);
      double x0 = 0, y0 = 0, z0 = 0, x1 = 0, y1 = 0, z1 = 0;
      if (!bb.IsVoid()) bb.Get(x0, y0, z0, x1, y1, z1);
      check(!bb.IsVoid() && std::fabs(z0 - 20) < 1e-6 && std::fabs(x0 - 5) < 1e-6 && std::fabs(y0 - 5) < 1e-6,
            "align sets the small box's bottom on the big one's top, centred");
    }
    // Reopened and accepted with nothing touched, it is the same align: the
    // faces are measured on the model as it was before the move, not after.
    {
      const fc::FeatureId al = doc.features().back().id;
      w.editFeature(al); pump(5);
      check(panel.running() && panel.previewOk(), "the align reopens" + (panel.error().isEmpty() ? std::string() : ": " + panel.error().toStdString()));
      if (panel.running()) panel.accept();
      pump(5);
      Bnd_Box bb;
      for (const auto& body : doc.bodies()) if (body.id == b) BRepBndLib::Add(body.shape, bb);
      double x0 = 0, y0 = 0, z0 = 0, x1 = 0, y1 = 0, z1 = 0;
      if (!bb.IsVoid()) bb.Get(x0, y0, z0, x1, y1, z1);
      check(!bb.IsVoid() && std::fabs(z0 - 20) < 1e-6 && std::fabs(x0 - 5) < 1e-6,
            "Edit and OK with nothing touched leaves the box aligned (x0 " + num(x0) + ", z0 " + num(z0) + ")");
    }
    // A box placed on a picked face sits on it. (The face is found before
    // the command opens: its live preview changes the model.)
    const fc::ElementKey side = faceAt(gp_Pnt(20, 10, 10));   // the big box's +X side
    w.runCommand("solid.box"); pump(5);
    panel.setPicks("on", {side});
    panel.setText("dx", "5"); panel.setText("dy", "5"); panel.setText("dz", "5");
    panel.setChoice("op", 0);
    panel.flush(); panel.accept(); pump(5);
    {
      Bnd_Box bb;
      const auto bodies = doc.bodies();
      BRepBndLib::Add(bodies.back().shape, bb);
      double x0 = 0, y0 = 0, z0 = 0, x1 = 0, y1 = 0, z1 = 0;
      if (!bb.IsVoid()) bb.Get(x0, y0, z0, x1, y1, z1);
      check(std::fabs(x0 - 20) < 1e-6 && std::fabs(x1 - 25) < 1e-6, "a box placed on a side face grows out of it");
    }
    // Point to point.
    doc.undo(); w.refreshAll();
    fc::ElementKey vtx;
    for (const auto& k : doc.body().keys()) {
      const fc::Resolved r = doc.body().resolve(k);
      if (k.kind == fc::Kind::Vertex && r.conf != fc::Confidence::Lost && !r.shapes.empty() &&
          BRep_Tool::Pnt(TopoDS::Vertex(r.shapes.front())).Distance(gp_Pnt(0, 0, 0)) < 1e-6) vtx = k;
    }
    fc::ElementKey far;
    for (const auto& k : doc.body().keys()) {
      const fc::Resolved r = doc.body().resolve(k);
      if (k.kind == fc::Kind::Vertex && r.conf != fc::Confidence::Lost && !r.shapes.empty() &&
          BRep_Tool::Pnt(TopoDS::Vertex(r.shapes.front())).Distance(gp_Pnt(20, 20, 20)) < 1e-6) far = k;
    }
    w.runCommand("modify.move"); pump(5);
    panel.setPicks("bodies", {refs::body(a)});
    panel.setPicks("from", {vtx});
    panel.setPicks("to", {far});
    panel.setText("dz", "0");
    panel.flush();
    panel.accept(); pump(5);
    {
      Bnd_Box bb;
      for (const auto& body : doc.bodies()) if (body.id == a) BRepBndLib::Add(body.shape, bb);
      double x0 = 0, y0 = 0, z0 = 0, x1, y1, z1;
      if (!bb.IsVoid()) bb.Get(x0, y0, z0, x1, y1, z1);
      check(!bb.IsVoid() && std::fabs(x0 - 20) < 1e-6 && std::fabs(z0 - 20) < 1e-6, "point to point moves the body corner onto the other point");
    }
  }

  if (section("spline points, select by size, the move triad"))
  {
    w.newDesign();
    pump(5);
    ss.enter(SketchPlane());
    pump(5);
    vp.orientTo(SketchPlane());
    vp.view()->SetSize(80);
    vp.view()->SetAt(20, 10, 0);
    vp.repaint(); pump(5);
    auto* sk = ss.sketch();
    const auto sp = sk->addSpline({{0, 0}, {20, 20}, {40, 0}});
    (void)sp;
    vp.repaint(); pump(5);
    w.setSketchTool(SketchTool::SplineInsertPoint);
    mouse.click(P(10, 7.5));     // on the curve: x = 40t, y = 40t(1 - t)
    mouse.key(Qt::Key_Escape);
    std::size_t poles = 0;
    for (const auto& e : sk->entities())
      if (e.type == GeomType::BSpline) { std::vector<std::pair<double,double>> pp; sk->splinePoles(e.id, pp); poles = pp.size(); }
    check(poles == 4, "inserting a spline point adds a pole (" + std::to_string(poles) + ")");
    {
      // The sketch Move/Copy triad: drag the X arrow, then swing the ring.
      w.setSketchTool(SketchTool::Select);
      const auto ln = sk->addLine(0, -10, 10, -10);
      ss.clearSelection();
      ss.selectEntity(ln);
      check(ss.startMoveTriad(false) && ss.triadActive(), "the triad comes up on the selection");
      vp.repaint(); pump(5);
      check(vp.painter().stats().triad, "and is drawn");
      const QPointF o = P(ss.triadU(), ss.triadV());
      QPointF xd = P(ss.triadU() + 1, ss.triadV()) - o;
      xd /= std::hypot(xd.x(), xd.y());
      const QPointF grip = o + xd * 45;
      const QPointF by = P(ss.triadU() + 15, ss.triadV() + 7) - o;   // the Y part is ignored on the X arrow
      mouse.drag(grip, grip + by);
      pump(5);
      double x1, y1, x2, y2;
      sk->lineOf(ln, x1, y1, x2, y2);
      check(std::fabs(x1 - 15) < 0.3 && std::fabs(y1 + 10) < 1e-6 && std::fabs(x2 - 25) < 0.3,
            "the X arrow slides the line along X only (" + std::to_string(x1) + ", " + std::to_string(y1) + ")");
      // The ring, a quarter turn about the triad.
      const QPointF o2 = P(ss.triadU(), ss.triadV());
      QPointF yd = P(ss.triadU(), ss.triadV() + 1) - o2;
      yd /= std::hypot(yd.x(), yd.y());
      QPointF xd2 = P(ss.triadU() + 1, ss.triadV()) - o2;
      xd2 /= std::hypot(xd2.x(), xd2.y());
      const double R = SketchSession::kTriadRingPx;
      // Off the arrows: from 45 degrees round to 135.
      mouse.drag(o2 + (xd2 + yd) * (R / std::sqrt(2.0)), o2 + (yd - xd2) * (R / std::sqrt(2.0)), Qt::NoModifier, 20);
      pump(5);
      sk->lineOf(ln, x1, y1, x2, y2);
      // Within the few degrees whole-pixel mouse positions on a 48 px ring allow.
      const double turned = std::atan2(y2 - y1, x2 - x1) * 180 / M_PI;
      check(std::fabs(std::fabs(turned) - 90) < 3, "the ring turns it a quarter turn (" + std::to_string(turned) + " deg)");
      mouse.key(Qt::Key_Escape);
      check(!ss.triadActive(), "Escape puts the triad away");
    }
    w.discardSketch();
    pump(5);
    doc.transact("big", [&] { doc.addBoxAt(0, 0, 0, 50, 50, 50, 0); });
    doc.transact("small", [&] { doc.addBoxAt(100, 0, 0, 5, 5, 5, 0); });
    w.refreshAll();
    w.selectBodiesUpTo(10);
    check(vp.selectionCount() == 1, "select by size takes only the small body");
    vp.clearSelection();
    w.runCommand("modify.move");
    pump(5);
    vp.repaint(); pump(5);
    check(vp.handleCount() == 4, "Move shows three arrows and a rotation ring (" + std::to_string(vp.handleCount()) + ")");
    panel.cancel();
  }

  if (section("rule fillet, accessibility, base feature"))
  {
    w.newDesign();
    pump(5);
    fc::FeatureId bx = 0;
    doc.transact("box", [&] { bx = doc.addBox(40, 30, 20); });
    w.refreshAll();
    fc::ElementKey top;
    for (const auto& k : doc.body().keys()) {
      const fc::Resolved r = doc.body().resolve(k);
      if (k.kind != fc::Kind::Face || r.conf != fc::Confidence::Exact || r.shapes.empty()) continue;
      GProp_GProps g; BRepGProp::SurfaceProperties(r.one(), g);
      if (g.CentreOfMass().Distance(gp_Pnt(20, 15, 20)) < 1e-6) top = k;
    }
    w.runCommand("modify.rulefillet"); pump(5);
    panel.setPicks("faces", {top});
    panel.setText("r", "2");
    panel.flush();
    check(panel.previewOk(), "rule fillet: every edge of the top face");
    panel.accept(); pump(5);
    check(volumeOf(doc) < 24000 - 4 * 0.8, "rounds all four top edges (" + num(24000 - volumeOf(doc)) + " removed)");
    // Reopened, its rule is applied to the block as it was before the rounds.
    {
      const fc::FeatureId rf = doc.features().back().id;
      const double v2 = volumeOf(doc);
      w.editFeature(rf); pump(5);
      panel.setText("r", "3"); panel.flush();
      check(panel.previewOk(), "a rule fillet can be reopened and its radius changed" + (panel.error().isEmpty() ? std::string() : ": " + panel.error().toStdString()));
      if (panel.running()) panel.accept();
      pump(5);
      check(volumeOf(doc) < v2 - 1, "and the rounds grow to 3 (" + num(v2 - volumeOf(doc)) + " more removed)");
    }
    w.runAnalysis(4);
    vp.repaint(); pump(5);
    check(vp.analysisShown() && vp.analysis() == 4, "accessibility analysis draws");
    w.runAnalysis(4);
    w.runAnalysis(5);
    vp.repaint(); pump(5);
    check(vp.analysisShown() && vp.analysis() == 5, "environment map analysis draws");
    w.runAnalysis(5);
    const double v = volumeOf(doc);
    const std::size_t n = doc.features().size();
    w.createBaseFeature(false);
    check(doc.features().size() == 1 && n > 1 && std::fabs(volumeOf(doc) - v) < 1e-6, "Create Base Feature folds the history into one feature");
    doc.undo();
    w.refreshAll();
    check(doc.features().size() == n, "and undo brings the history back");
    (void)bx;
  }

  if (section("form modelling"))
  {
    w.newDesign();
    pump(5);
    w.showWorkspace(2);
    pump(5);
    check(w.action("Form Box") && w.action("Edit Form") && w.action("Insert Edge") && w.action("Crease"), "the FORM tab has its tools");
    w.runCommand("form.box"); pump(5);
    panel.setText("dx", "40"); panel.setText("dy", "40"); panel.setText("dz", "40"); panel.setText("n", "1");
    panel.flush();
    check(panel.previewOk(), "a form box previews" + (panel.error().isEmpty() ? std::string() : ": " + panel.error().toStdString()));
    panel.accept(); pump(5);
    const double v0 = volumeOf(doc);
    check(solidsOf(doc) == 1 && v0 > 0.3 * 64000 && v0 < 0.9 * 64000, "a smooth solid from the cage (" + num(v0) + ")");
    vp.fitAll(); vp.repaint(); pump(10);
    check(vp.painter().cageVertexCount() == 8, "the cage is drawn on the FORM tab (" + std::to_string(vp.painter().cageVertexCount()) + " vertices)");
    const fc::FeatureId form = doc.features().back().id;
    // Extrude the top cage face, picked by clicking the smooth surface.
    w.runCommand("form.extrude"); pump(5);
    vp.repaint(); pump(5);
    const QPointF onTop = vp.toScreen(gp_Pnt(0, 0, 40 * 0.8));
    fc::ElementKey k;
    const bool hit = vp.pickAt(onTop.x(), onTop.y(), k);
    check(hit && refs::isForm(k) && k.kind == fc::Kind::Face, "clicking the smooth surface picks its cage face");
    mouse.click(onTop);
    pump(5);
    panel.setText("d", "20");
    panel.flush();
    check(panel.previewOk(), "form extrude previews" + (panel.error().isEmpty() ? std::string() : ": " + panel.error().toStdString()));
    panel.accept(); pump(5);
    check(volumeOf(doc) > v0 * 1.1 && doc.features().size() == 1, "the form grows, and is still one feature (" + num(volumeOf(doc)) + ")");
    // Move a cage vertex, picked on the canvas.
    const double v1 = volumeOf(doc);
    fc::Cage cage;
    fc::cageFromText(doc.feature(form)->props.at("cage"), cage);
    w.runCommand("form.edit"); pump(5);
    vp.repaint(); pump(5);
    const QPointF onV = vp.toScreen(cage.v[0]);
    mouse.click(onV);
    pump(5);
    check(panel.args().picks("elements").size() == 1 && panel.args().picks("elements").front().kind == fc::Kind::Vertex,
          "a cage vertex is picked on the canvas");
    panel.setText("dx", "-15"); panel.setText("dz", "0");
    panel.flush(); panel.accept(); pump(5);
    check(std::fabs(volumeOf(doc) - v1) > 1, "moving it reshapes the form");
    // Crease the whole cage: the form goes square.
    fc::cageFromText(doc.feature(form)->props.at("cage"), cage);
    std::vector<fc::ElementKey> edges;
    for (const auto& f : cage.f) for (std::size_t i = 0; i < f.size(); ++i) edges.push_back(refs::formEdge(form, f[i], f[(i + 1) % f.size()]));
    w.runCommand("form.crease"); pump(5);
    panel.setPicks("elements", edges);
    panel.flush(); panel.accept(); pump(5);
    check(volumeOf(doc) > v1, "creased, it fills out to its cage");
    const std::string path = (QDir::tempPath() + "/facecad-selftest/form.fcad").toStdString();
    fc::Document back;
    check(fc::saveDocument(doc, path).ok && fc::loadDocument(path, back).ok && std::fabs(volumeOf(back) - volumeOf(doc)) < 1e-6,
          "a form saves and opens to the same shape");
    w.showWorkspace(0);
  }

  if (section("command options: half-length symmetric, selection sets, suppressed copies, two-sided shell"))
  {
    w.newDesign();
    pump(5);
    fc::FeatureId sk = 0;
    doc.transact("sk", [&] {
      sk = doc.addSketch();
      auto* s2 = doc.sketchOf(sk);
      const auto a = s2->addLine(0, 0, 10, 0), b = s2->addLine(10, 0, 10, 10), c2 = s2->addLine(10, 10, 0, 10), d2 = s2->addLine(0, 10, 0, 0);
      s2->constrain(ConstraintType::Coincident, {a, b}, {1, 0}); s2->constrain(ConstraintType::Coincident, {b, c2}, {1, 0});
      s2->constrain(ConstraintType::Coincident, {c2, d2}, {1, 0}); s2->constrain(ConstraintType::Coincident, {d2, a}, {1, 0});
    });
    w.refreshAll();
    auto run = [&](const char* id, auto&& setup) {
      w.runCommand(id);
      pump(5);
      setup();
      panel.flush();
      const bool ok = panel.previewOk();
      if (!ok) std::printf("      %s: %s\n", id, panel.error().toStdString().c_str());
      panel.accept();
      pump(5);
      return ok;
    };
    // Rows that only apply sometimes are shown only then.
    w.runCommand("solid.extrude"); pump(5);
    const bool hiddenFirst = !panel.rowShown("h2") && !panel.rowShown("thinT") && panel.rowShown("h");
    panel.setChoice("extent", 2);
    panel.setFlag("thin", true);
    panel.flush(); pump(5);
    check(hiddenFirst && panel.rowShown("h2") && panel.rowShown("thinT"),
          "the extrude shows its second distance and wall only when they apply");
    panel.cancel(); pump(5);
    bool ok = run("solid.extrude", [&] {
      panel.setPicks("profile", {refs::profile(sk, 0)});
      panel.setChoice("extent", 1);
      panel.setChoice("measure", 1);
      panel.setText("h", "5");
    });
    check(ok && std::fabs(volumeOf(doc) - 1000) < 1e-6, "a symmetric extrude measured each side is 5 each way (" + num(volumeOf(doc)) + ")");
    auto faceNear = [&](const gp_Pnt& p) {
      for (const auto& k : doc.body().keys()) {
        const fc::Resolved r = doc.body().resolve(k);
        if (k.kind != fc::Kind::Face || r.conf != fc::Confidence::Exact || r.shapes.empty()) continue;
        GProp_GProps g; BRepGProp::SurfaceProperties(r.one(), g);
        if (g.CentreOfMass().Distance(p) < 1e-6) return k;
      }
      return fc::ElementKey();
    };
    auto edgeNear = [&](const gp_Pnt& p) {
      for (const auto& k : doc.body().keys()) {
        const fc::Resolved r = doc.body().resolve(k);
        if (k.kind != fc::Kind::Edge || r.conf != fc::Confidence::Exact || r.shapes.empty()) continue;
        GProp_GProps g; BRepGProp::LinearProperties(r.one(), g);
        if (g.CentreOfMass().Distance(p) < 1e-6) return k;
      }
      return fc::ElementKey();
    };
    const fc::ElementKey e1 = edgeNear(gp_Pnt(0, 0, 0)), e2 = edgeNear(gp_Pnt(10, 10, 0));
    const double v0 = volumeOf(doc);
    ok = run("modify.chamfer", [&] {
      panel.setPicks("edges", {e1});
      panel.setText("d", "1");
      panel.setPicks("set2", {e2});
      panel.setText("size2", "3");
    });
    check(ok && std::fabs(v0 - volumeOf(doc) - (0.5 * 1 + 0.5 * 9) * 10) < 1e-6,
          "a chamfer with a second set bevels it at its own distance (" + num(v0 - volumeOf(doc)) + ")");
    doc.undo();
    w.refreshAll();
    ok = run("modify.rectpattern", [&] {
      panel.setChoice("axis1", 0);
      panel.setText("count", "4");
      panel.setText("step", "20");
      panel.setText("suppress", "2");
    });
    check(ok && std::fabs(volumeOf(doc) - 3000) < 1e-6, "a pattern of four with copy 2 suppressed makes three (" + num(volumeOf(doc)) + ")");
    doc.undo();
    w.refreshAll();
    const fc::ElementKey top = faceNear(gp_Pnt(5, 5, 5));
    ok = run("modify.shell", [&] {
      panel.setPicks("faces", {top});
      panel.setText("t", "1");
      panel.setChoice("side", 2);
      panel.setText("t2", "1");
    });
    check(ok && std::fabs(volumeOf(doc) - ((1000 - 8 * 8 * 9) + (12 * 12 * 11 - 1000))) < 1e-6,
          "a shell both ways walls in and out (" + num(volumeOf(doc)) + ")");
  }

  if (section("window and crossing selection in the canvas"))
  {
    w.newDesign();
    pump(5);
    doc.transact("a", [&] { doc.addBoxAt(0, 0, 0, 10, 10, 10, 0); });
    doc.transact("b", [&] { doc.addBoxAt(30, 0, 0, 10, 10, 10, 0); });
    w.refreshAll();
    vp.setStandardView(1);            // looking down
    vp.fitAll(); vp.repaint(); pump(10);
    // Left to right around the first box only: its six faces, wholly inside.
    const QPointF a0 = vp.toScreen(gp_Pnt(-3, -3, 0)), a1 = vp.toScreen(gp_Pnt(13, 13, 0));
    mouse.drag(QPointF(std::min(a0.x(), a1.x()), std::min(a0.y(), a1.y())), QPointF(std::max(a0.x(), a1.x()), std::max(a0.y(), a1.y())));
    pump(5);
    check(vp.selectionCount() == 6, "a window round one box selects its six faces (" + std::to_string(vp.selectionCount()) + ")");
    // Right to left over just the edge of the second box: crossing catches what it touches.
    const QPointF b0 = vp.toScreen(gp_Pnt(28, 4, 0)), b1 = vp.toScreen(gp_Pnt(32, 6, 0));
    mouse.drag(QPointF(std::max(b0.x(), b1.x()), std::min(b0.y(), b1.y())), QPointF(std::min(b0.x(), b1.x()), std::max(b0.y(), b1.y())));
    pump(5);
    const int crossed = vp.selectionCount();
    check(crossed >= 1 && crossed < 6, "a crossing box over one side of the other box catches the faces it touches (" + std::to_string(crossed) + ")");
    w.setSelectionFilter(cmd::Accepts::Body);
    mouse.drag(QPointF(std::min(a0.x(), a1.x()), std::min(a0.y(), a1.y())), QPointF(std::max(a0.x(), a1.x()), std::max(a0.y(), a1.y())));
    pump(5);
    check(vp.selectionCount() == 1 && refs::isBody(vp.selectionKey()), "with body priority the window takes the body");
    w.setSelectionFilter(cmd::Accepts::Any);
    vp.clearSelection();
  }

  if (section("selection tools: tangent, adjacent, boundary, by name"))
  {
    w.newDesign();
    pump(5);
    doc.transact("box", [&] { doc.addBox(40, 30, 20); });
    w.refreshAll();
    auto faceNear = [&](const gp_Pnt& p) {
      for (const auto& k : doc.body().keys()) {
        const fc::Resolved r = doc.body().resolve(k);
        if (k.kind != fc::Kind::Face || r.conf != fc::Confidence::Exact || r.shapes.empty()) continue;
        GProp_GProps g; BRepGProp::SurfaceProperties(r.one(), g);
        if (g.CentreOfMass().Distance(p) < 1e-6) return k;
      }
      return fc::ElementKey();
    };
    const fc::ElementKey top = faceNear(gp_Pnt(20, 15, 20)), bottom = faceNear(gp_Pnt(20, 15, 0)), side = faceNear(gp_Pnt(40, 15, 10));
    vp.setSelection({top});
    check(w.selectFaces(1) == 5, "adjacent faces of the top: itself and the four sides");
    vp.setSelection({top, bottom, side});
    check(w.selectFaces(2) == 4, "bounded by top and bottom, a side seeds the four sides");
    vp.setSelection({top});
    check(w.selectFaces(0) == 1, "a box's top has no smooth neighbours");
    std::vector<fc::ElementKey> edges;
    for (const auto& k : doc.body().keys()) {
      if (k.kind != fc::Kind::Edge) continue;
      const fc::Resolved r = doc.body().resolve(k);
      if (r.conf != fc::Confidence::Exact || r.shapes.empty()) continue;
      GProp_GProps g; BRepGProp::LinearProperties(r.one(), g);
      if (std::fabs(g.CentreOfMass().Z() - 20) < 1e-6) edges.push_back(k);
    }
    doc.transact("round", [&] { doc.addFilletEx(edges, 0, 3, 3, true); });
    w.refreshAll();
    const fc::ElementKey top2 = faceNear(gp_Pnt(20, 15, 20));
    vp.setSelection({top2});
    const int n = w.selectFaces(0);
    check(n == int(doc.body().keys().size()) ? false : n >= 9, "with its top edges rounded, the tangent chain runs over the rounds and down the sides (" + std::to_string(n) + ")");
    doc.setBodyName(doc.bodies().front().id, "Bracket");
    check(w.selectBodiesByName("brack*") == 1 && w.selectBodiesByName("Plate?") == 0, "select by name matches body names with wildcards");
    vp.setSelection({top2});
    check(w.createSelectionSet("tops") && w.selectionSets().contains("tops"), "a selection set is kept by name");
    vp.clearSelection();
    check(w.activateSelectionSet("tops") == 1 && vp.selectionCount() == 1, "and selects its faces again");
    vp.clearSelection();
  }

  if (section("parameters: search, comments, favourites, used by, CSV"))
  {
    w.newDesign();
    pump(5);
    {
      ParametersDialog pd(doc);
      pd.setParameter("wall", "3");
      pd.setParameter("width", "wall * 10");
      pd.setParameter("depth", "25");
      fc::FeatureId bx = 0;
      doc.transact("box", [&] { bx = doc.addBox(10, 10, 10); });
      doc.setParamExpression(bx, "dz", "depth");
      doc.setProp("param.comment.depth", "how deep, in mm");
      doc.setProp("param.fav.wall", "1");
      pd.setFilter("");
      check(pd.usedBy("wall").size() == 1 && pd.usedBy("depth").size() == 1 && pd.usedBy("width").isEmpty(),
            "used by: wall by width, depth by the box");
      check(pd.modelRowCount() >= 3, "the box's sizes are listed as model parameters");
      const bool set = pd.setModelParameter(bx, "dx", "wall * 4").isEmpty();
      check(set && std::fabs(volumeOf(doc) - 12 * 10 * 25) < 1e-6, "and setting one by expression rebuilds the box (" + num(volumeOf(doc)) + ")");
      pd.setFilter("deep");
      check(pd.visibleUserRows() == 1, "search finds a parameter by its comment");
      pd.setFilter("", true);
      check(pd.visibleUserRows() == 1, "favourites only shows the starred one");
      pd.setFilter("");
      const QString csv = QDir::tempPath() + "/facecad-selftest/params.csv";
      QDir().mkpath(QDir::tempPath() + "/facecad-selftest");
      check(pd.exportCsv(csv), "parameters export as CSV");
    }
    w.newDesign();
    pump(5);
    {
      ParametersDialog pd(doc);
      QString err;
      const int n = pd.importCsv(QDir::tempPath() + "/facecad-selftest/params.csv", &err);
      double width = 0;
      for (const auto& p : doc.userParameters()) if (p.name == "width") width = p.value;
      check(n == 3 && err.isEmpty() && std::fabs(width - 30) < 1e-9 && doc.prop("param.comment.depth") == "how deep, in mm" &&
                doc.prop("param.fav.wall") == "1",
            "and import back into a new design, expressions, comments and stars intact (" + std::to_string(n) + " " + err.toStdString() + ")");
    }
  }

  if (section("arrange"))
  {
    w.newDesign();
    pump(5);
    doc.transact("a", [&] { doc.addBoxAt(0, 0, 0, 40, 30, 20, 0); });
    doc.transact("b", [&] { doc.addBoxAt(5, 5, 50, 40, 20, 10, 0); });
    doc.transact("c", [&] { doc.addBoxAt(-30, 0, 5, 30, 10, 10, 0); });
    w.refreshAll();
    w.runCommand("modify.arrange"); pump(5);
    panel.setText("width", "90");
    panel.setText("gap", "5");
    panel.flush();
    const bool ok = panel.previewOk();
    panel.accept(); pump(5);
    // All on the ground, none overlapping, within 90 wide.
    bool ground = true, apart = true, inside = true;
    std::vector<std::array<double, 4>> boxes;     // x0 y0 x1 y1
    for (const auto& b : doc.bodies()) {
      Bnd_Box bb;
      BRepBndLib::AddOptimal(b.shape, bb, Standard_False, Standard_False);
      double x0, y0, z0, x1, y1, z1;
      bb.Get(x0, y0, z0, x1, y1, z1);
      ground = ground && std::fabs(z0) < 1e-6;
      inside = inside && x0 > -1e-6 && x1 < 90 + 1e-6;
      for (const auto& o : boxes)
        if (std::min(o[2], x1) - std::max(o[0], x0) > 1e-3 && std::min(o[3], y1) - std::max(o[1], y0) > 1e-3) apart = false;
      boxes.push_back({x0, y0, x1, y1});
    }
    check(ok && doc.bodies().size() == 3 && ground && apart && inside, "Arrange lays the bodies on the ground, apart, within the envelope");
  }

  if (section("simplify: replace with primitives"))
  {
    w.newDesign();
    pump(5);
    fc::FeatureId cyl = 0;
    doc.transact("cyl", [&] { cyl = doc.addCylinderOp(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1), 5, 30, 0); });
    w.refreshAll();
    w.runCommand("modify.primitives"); pump(5);
    panel.setPicks("bodies", {refs::body(doc.bodies().front().id)});
    panel.setChoice("shape", 0);
    panel.flush();
    const bool ok = panel.previewOk();
    panel.accept(); pump(5);
    check(ok && std::fabs(volumeOf(doc) - 10 * 10 * 30) < 1e-3, "a cylinder replaced by the box that holds it (" + num(volumeOf(doc)) + ")");
    (void)cyl;
  }

  if (section("insert a design, set the front view"))
  {
    w.newDesign();
    pump(5);
    doc.transact("box", [&] { doc.addBox(10, 20, 30); });
    w.refreshAll();
    const std::string path = (QDir::tempPath() + "/facecad-selftest/part.fcad").toStdString();
    QDir().mkpath(QDir::tempPath() + "/facecad-selftest");
    check(bool(fc::saveDocument(doc, path)), "a part saved to insert later");
    w.newDesign();
    pump(5);
    doc.transact("plate", [&] { doc.addBoxAt(50, 0, 0, 10, 10, 2, 0); });
    w.refreshAll();
    check(w.insertModel(QString::fromStdString(path)) && std::fabs(volumeOf(doc) - (6000 + 200)) < 1e-6 && doc.bodies().size() == 2,
          "Insert Design brings the other design's body in beside this one");
    vp.setStandardView(3);
    double rx, ry, rz;
    vp.view()->Proj(rx, ry, rz);
    vp.setCurrentViewAsFront();
    vp.setStandardView(2);
    double fx, fy, fz;
    vp.view()->Proj(fx, fy, fz);
    check(std::fabs(fx - rx) < 1e-6 && std::fabs(fy - ry) < 1e-6 && std::fabs(fz - rz) < 1e-6,
          "with the right view set as front, Front looks the way Right did");
    vp.resetFront();
    vp.setStandardView(2);
    vp.view()->Proj(fx, fy, fz);
    check(std::fabs(fy + 1) < 1e-6, "and Reset Front puts it back");
  }

  if (section("form display modes and freeze"))
  {
    w.newDesign();
    pump(5);
    w.runCommand("form.box"); pump(5);
    panel.flush(); panel.accept(); pump(5);
    fc::FeatureId form = 0;
    for (const auto& f : doc.features()) if (f.kind == fc::FeatureKind::Form) form = f.id;
    const double smooth = volumeOf(doc);
    w.runCommand("form.display"); pump(5);
    panel.setPicks("elements", {refs::formVertex(form, 0)});
    panel.setChoice("mode", 1);
    panel.flush(); panel.accept(); pump(5);
    const double box = volumeOf(doc);
    check(form && box > smooth, "Box display shows the cage, bigger than the smooth form (" + num(box) + " > " + num(smooth) + ")");
    w.runCommand("form.freeze"); pump(5);
    panel.setPicks("elements", {refs::formVertex(form, 0)});
    panel.flush(); panel.accept(); pump(5);
    fc::Cage cage;
    fc::cageFromText(doc.feature(form)->props["cage"], cage);
    check(cage.frozen.count(0) == 1, "Freeze marks the vertex in the cage");
  }

  if (section("user coordinate system"))
  {
    w.newDesign();
    pump(5);
    w.runCommand("construct.ucs"); pump(5);
    panel.setText("x", "10"); panel.setText("y", "5"); panel.setText("z", "2");
    panel.setText("turn", "90");
    panel.flush();
    const bool ok = panel.previewOk();
    panel.accept(); pump(5);
    int planes = 0, axes = 0, points = 0;
    gp_Dir xy(0, 0, 1), xyX(1, 0, 0);
    for (const auto& d : doc.datums()) {
      if (d.name.rfind("UCS1", 0) != 0) continue;
      if (d.kind == fc::Datum::Kind::Plane) ++planes;
      if (d.kind == fc::Datum::Kind::Axis) ++axes;
      if (d.kind == fc::Datum::Kind::Point) ++points;
      if (d.name == "UCS1 XY") { xy = d.normal; xyX = d.xdir; }
    }
    check(ok && planes == 3 && axes == 3 && points == 1, "a coordinate system: an origin, three axes, three planes");
    check(xy.IsParallel(gp_Dir(0, 0, 1), 1e-9) && xyX.IsParallel(gp_Dir(0, 1, 0), 1e-9),
          "its XY plane keeps the system's X (turned 90 degrees, along global Y)");
  }

  if (section("sketcher: what the review of the app found"))
  {
    auto open = [&](double size, double cx, double cy) {
      w.newDesign();
      pump(5);
      ss.enter(SketchPlane());
      pump(10);
      vp.orientTo(SketchPlane());
      vp.view()->SetSize(size);
      vp.view()->SetAt(cx, cy, 0);
      vp.repaint(); pump(10);
      return ss.sketch();
    };
    auto ends = [&](fc::sketch::Sketch* sk, fc::sketch::EntityId id) {
      std::array<double, 4> a{};
      sk->lineOf(id, a[0], a[1], a[2], a[3]);
      return a;
    };
    auto esc = [&] { mouse.key(Qt::Key_Escape); mouse.key(Qt::Key_Escape); };

    // Sizes are offered in the design's unit, which is the unit they are read in.
    {
      w.newDesign(); pump(5);
      w.setDesignUnits("in");
      ss.enter(SketchPlane());
      pump(10);
      vp.orientTo(SketchPlane());
      vp.view()->SetSize(160);
      vp.view()->SetAt(25, 12, 0);
      vp.repaint(); pump(10);
      auto* sk = ss.sketch();
      w.setSketchTool(SketchTool::Rectangle2Point);
      mouse.click(P(0, 0)); mouse.click(P(50.8, 25.4));
      const bool offered = ss.values().isOpen() && ss.values().count() == 2;
      check(offered, "in an inch design a rectangle's width and height are offered");
      if (offered) {
        const double fw = ss.values().field(0)->text().toDouble(), fh = ss.values().field(1)->text().toDouble();
        check(std::fabs(fw - 2) < 0.05 && std::fabs(fh - 1) < 0.05, "in inches: 2 by 1 (" + num(fw) + " x " + num(fh) + ")");
        ss.values().field(0)->typeText("3");
        ss.values().pressTab();        // on to the height, accepted as offered
        ss.values().pressEnter();
        pump(20);
        const auto a = ends(sk, sk->entities()[0].id), b = ends(sk, sk->entities()[1].id);
        check(std::fabs(std::hypot(a[2] - a[0], a[3] - a[1]) - 76.2) < 1e-6, "3 typed for the width is 3 in");
        check(std::fabs(std::hypot(b[2] - b[0], b[3] - b[1]) - 25.4) < 0.6,
              "and the height accepted as offered is still 1 in (" + num(std::hypot(b[2] - b[0], b[3] - b[1]) / 25.4) + ")");
      }
      esc();
      w.discardSketch(); pump(5);
      w.setDesignUnits("mm");
    }

    // An ellipse in the sketch does not switch the automatic constraints off.
    {
      auto* sk = open(120, 30, 30);
      sk->addEllipse(60, 50, 66, 50, 3);
      w.setSketchTool(SketchTool::Line);
      mouse.click(P(10, 10)); mouse.click(P(40, 10.4)); mouse.click(P(40, 30));
      esc();
      int joined = 0, level = 0;
      for (const auto& c : sk->constraints()) {
        joined += c.type == ConstraintType::Coincident;
        level  += c.type == ConstraintType::Horizontal;
      }
      check(countOf(*sk, GeomType::Line) == 2 && joined >= 1, "a chain's corner is still joined in a sketch that holds an ellipse");
      check(level == 1, "and its nearly level segment is still made horizontal");
      w.discardSketch(); pump(5);
    }

    // A corner rounded with its second line picked first; the lines keep what they were.
    {
      auto* sk = open(120, 30, 15);
      w.setSketchTool(SketchTool::Rectangle2Point);
      mouse.click(P(10, 5)); mouse.click(P(50, 25));
      esc();
      auto tally = [&] {
        int co = 0, hv = 0;
        for (const auto& c : sk->constraints()) {
          co += c.type == ConstraintType::Coincident;
          hv += c.type == ConstraintType::Horizontal || c.type == ConstraintType::Vertical;
        }
        return std::pair<int, int>(co, hv);
      };
      const auto before = tally();
      const int linesBefore = countOf(*sk, GeomType::Line);
      w.setSketchTool(SketchTool::SketchFillet);
      mouse.click(P(14, 5)); mouse.click(P(10, 9));      // the bottom edge first, then the left one
      mouse.key(Qt::Key_Return);                         // OK in the Round window
      esc();
      fc::sketch::EntityId arc = 0;
      for (const auto& e : sk->entities()) if (e.type == GeomType::Arc) arc = e.id;
      double cx = 0, cy = 0, r = 0;
      const bool round = arc && sk->circleOf(arc, cx, cy, r);
      check(round && std::fabs(r - 4) < 1e-6 && std::hypot(cx - 14, cy - 9) < 1e-6,
            "a sketch fillet gives the round that was picked whichever line is clicked first (r " + num(r) + ")");
      bool level = false, plumb = false;
      for (const auto& e : sk->entities()) {
        double a, b, c, d;
        if (e.type != GeomType::Line || !sk->lineOf(e.id, a, b, c, d)) continue;
        if (std::fabs(b - 5) < 1e-6 && std::fabs(d - 5) < 1e-6) level = true;
        if (std::fabs(a - 10) < 1e-6 && std::fabs(c - 10) < 1e-6) plumb = true;
      }
      const auto after = tally();
      check(level && plumb && countOf(*sk, GeomType::Line) == linesBefore, "the two lines it rounds stay where they were, and are the same lines");
      check(after.second == before.second && after.first == before.first + 1,
            "keeping their horizontal and vertical and their joins at the far ends (" + std::to_string(after.first) + " joins, " + std::to_string(after.second) + " h/v)");
      w.discardSketch(); pump(5);
    }

    // A tangent arc turning right is the short way round, off the line that was clicked.
    {
      auto* sk = open(120, 40, 20);
      const auto first = sk->addLine(40, 20, 60, 20);
      sk->addLine(0, 40, 20, 40);                 // drawn later: not the one the arc starts from
      w.setSketchTool(SketchTool::ArcTangent);
      mouse.click(P(60, 20)); mouse.click(P(70, 10));
      esc();
      fc::sketch::EntityId arc = 0;
      for (const auto& e : sk->entities()) if (e.type == GeomType::Arc) arc = e.id;
      double len = 0;
      const auto pts = fc::polylineOf(*sk, arc);
      for (std::size_t i = 0; i + 1 < pts.size(); ++i)
        len += std::hypot(pts[i + 1].first - pts[i].first, pts[i + 1].second - pts[i].second);
      bool tied = false;
      for (const auto& c : sk->constraints())
        if (c.type == ConstraintType::Tangent && c.operands.size() == 2 && (c.operands[0] == first || c.operands[1] == first)) tied = true;
      check(arc && std::fabs(len - M_PI * 5) < 0.5, "a tangent arc turning right is the quarter turn, not the other three (" + num(len) + " long)");
      check(tied, "and it is tangent to the line whose end was clicked");
      w.discardSketch(); pump(5);
    }

    // An angle dimension reads, and drives, the corner its label is put in.
    {
      auto* sk = open(120, 30, 130);
      const auto g1 = sk->addLine(0, 120, 40, 120), g2 = sk->addLine(40, 120, 60, 150);
      sk->constrain(ConstraintType::Coincident, {g1, g2}, {1, 0});
      sk->constrain(ConstraintType::CoordinateX, {g1}, {0}, 0);
      sk->constrain(ConstraintType::CoordinateY, {g1}, {0}, 120);
      sk->constrain(ConstraintType::Horizontal, {g1});
      sk->solve();
      auto corner = [&] {          // between the two segments, at the point they share
        const auto A = ends(sk, g1), B = ends(sk, g2);
        const double ux = A[0] - A[2], uy = A[1] - A[3], vx = B[2] - B[0], vy = B[3] - B[1];
        return std::acos((ux * vx + uy * vy) / (std::hypot(ux, uy) * std::hypot(vx, vy))) * 180 / M_PI;
      };
      const double drawn = corner();                     // 123.7
      const auto id = ss.createDimension({{g1, -1}, {g2, -1}}, 35, 130);   // the label inside that corner
      const auto* c = sk->constraint(id);
      const double reads = c ? fc::sketch::Sketch::toUser(*c) : -1;
      check(c && std::fabs(reads - drawn) < 0.1, "an angle dimension placed inside a corner reads that corner (" + num(reads) + " for " + num(drawn) + ")");
      if (c) { sk->setValue(id, 120 * M_PI / 180); sk->solve(); }
      check(std::fabs(corner() - 120) < 0.1, "and set to 120 makes that corner 120 (" + num(corner()) + ")");
      esc();
      w.discardSketch(); pump(5);
    }

    // Coincident joins the ends that are nearest; Fix holds a point.
    {
      auto* sk = open(120, 30, 30);
      const auto l1 = sk->addLine(0, 0, 20, 0), l2 = sk->addLine(21, 1, 40, 10);
      const auto l3 = sk->addLine(0, 30, 20, 30), l4 = sk->addLine(-1, 31, -10, 45);
      ss.selectEntity(l1); ss.toggleSelect(l2);
      ss.applyConstraintTool(SketchTool::ConCoincident);
      ss.selectEntity(l3); ss.toggleSelect(l4);
      ss.applyConstraintTool(SketchTool::ConCoincident);
      const auto a = ends(sk, l1), b = ends(sk, l2), c = ends(sk, l3), d = ends(sk, l4);
      check(std::hypot(a[2] - b[0], a[3] - b[1]) < 1e-6, "Coincident joins the end of one line to the start of the next when those are the near ones");
      check(std::hypot(c[0] - d[0], c[1] - d[1]) < 1e-6 && std::hypot(c[2] - 20, c[3] - 30) < 1.5,
            "and two starts when those are (the far end left where it was)");
      const auto pt = sk->addPoint(50, 50);
      const int before = int(sk->constraints().size());
      ss.selectEntity(pt);
      ss.applyConstraintTool(SketchTool::ConFix);
      sk->solve();
      // Pinned for real: with a pull on it the point does not move.
      double px = 0, py = 0;
      sk->pointAt(pt, 0, px, py);
      check(int(sk->constraints().size()) == before + 2 && std::hypot(px - 50, py - 50) < 1e-9, "Fix on a sketch point pins it where it is");
      w.discardSketch(); pump(5);
    }

    // Undo after a sketch that has things built on it was edited: only the edit comes back.
    {
      w.newDesign(); pump(5);
      fc::FeatureId sid = 0;
      doc.transact("sketch", [&] {
        sid = doc.addSketch();
        auto& s2 = *doc.sketchOf(sid);
        s2.addLine(0, 0, 40, 0); s2.addLine(40, 0, 40, 20); s2.addLine(40, 20, 0, 20); s2.addLine(0, 20, 0, 0);
      });
      doc.transact("extrude", [&] { doc.addPad(sid, 10, 0); });
      w.refreshAll();
      const double v0 = volumeOf(doc);
      w.editSketch(sid); pump(10);
      ss.sketch()->addCircle(20, 10, 4);
      w.finishSketch(); pump(10);
      w.doUndo(); pump(20);
      check(doc.marker() == 0, "undo after a sketch edit leaves the timeline at its end (marker " + std::to_string(doc.marker()) + ")");
      check(std::fabs(volumeOf(doc) - v0) < 1e-6, "with everything built on the sketch still there (" + num(volumeOf(doc)) + ")");
    }

    // Projected onto a face seen from below, an arc comes in as the edge's own arc.
    {
      w.newDesign(); pump(5);
      fc::FeatureId slot = 0;
      doc.transact("slot", [&] {
        slot = doc.addSketch();
        auto& s2 = *doc.sketchOf(slot);
        const auto s1 = s2.addLine(0, -3, 20, -3);
        const auto c1 = s2.addArc(20, 0, 3, -M_PI / 2, M_PI / 2);
        const auto s3 = s2.addLine(20, 3, 0, 3);
        const auto c2 = s2.addArc(0, 0, 3, M_PI / 2, 3 * M_PI / 2);
        s2.constrain(ConstraintType::Coincident, {s1, c1}, {1, 0});
        s2.constrain(ConstraintType::Coincident, {c1, s3}, {1, 0});
        s2.constrain(ConstraintType::Coincident, {s3, c2}, {1, 0});
        s2.constrain(ConstraintType::Coincident, {c2, s1}, {1, 0});
      });
      doc.transact("extrude", [&] { doc.addPad(slot, 5, 0); });
      w.refreshAll();
      fc::ElementKey bottom;
      for (const auto& k : doc.body().keys()) {
        const fc::Resolved r = doc.body().resolve(k);
        if (k.kind != fc::Kind::Face || r.conf != fc::Confidence::Exact || r.shapes.empty()) continue;
        GProp_GProps g; BRepGProp::SurfaceProperties(r.one(), g);
        if (g.CentreOfMass().Distance(gp_Pnt(10, 0, 0)) < 0.5) bottom = k;
      }
      vp.setSelection({bottom});
      w.startSketch();
      pump(5);
      const fc::FeatureId under = ss.sketchFeature();
      const int n = ss.active() ? ss.projectBodyEdges() : -1;
      auto capsRight = [&] {
        // The middle of each projected arc is the far side of its end cap: 3 out from the slot's ends.
        const auto* s2 = doc.sketchOf(under);
        const gp_Pln pl = doc.sketchPlane(under);
        int good = 0, arcs = 0;
        if (!s2) return std::pair<int, int>(0, 0);
        for (const auto& e : s2->entities()) {
          if (e.type != GeomType::Arc) continue;
          ++arcs;
          const auto pts = fc::polylineOf(*s2, e.id);
          if (pts.size() < 3) continue;
          const auto mid = pts[pts.size() / 2];
          const gp_Pnt m3 = pl.Location().Translated(gp_Vec(pl.Position().XDirection()) * mid.first + gp_Vec(pl.Position().YDirection()) * mid.second);
          if (m3.Distance(gp_Pnt(23, 0, 0)) < 0.2 || m3.Distance(gp_Pnt(-3, 0, 0)) < 0.2) ++good;
        }
        return std::pair<int, int>(good, arcs);
      };
      const auto in = capsRight();
      check(n >= 4 && in.second == 2 && in.first == 2, "projected onto a bottom face, the slot's end arcs are the ends of the slot (" + std::to_string(in.first) + " of " + std::to_string(in.second) + ")");
      w.finishSketch(); pump(10);
      doc.recompute();
      const auto after = capsRight();
      check(after.first == 2, "and stay so after a rebuild (" + std::to_string(after.first) + ")");
    }
  }

  if (section("editing a feature: what the review of the app found"))
  {
    // Every input comes back as it was set, and OK with nothing touched changes nothing.
    w.newDesign(); pump(5);
    doc.transact("base", [&] { doc.addBoxAt(-20, -20, -20, 40, 40, 40, 0); });
    fc::FeatureId sk = 0;
    doc.transact("sk", [&] { sk = doc.addSketch(); doc.sketchOf(sk)->addCircle(0, 0, 5); });
    w.refreshAll();
    w.runCommand("solid.extrude"); pump(5);
    panel.setPicks("profile", {refs::profile(sk, 0)});
    panel.setChoice("extent", 1);            // Symmetric
    panel.setText("h", "25");
    panel.setChoice("op", 2);                // Cut
    panel.flush(); panel.accept(); pump(5);
    const fc::FeatureId ex = doc.features().back().id;
    const double v = volumeOf(doc);
    check(std::fabs(v - (64000 - M_PI * 25 * 25)) < 1e-3, "a symmetric 25 mm cut to edit (" + num(v) + ")");
    w.editFeature(ex); pump(5);
    const double shownH = panel.args().number("h");
    const int shownExtent = panel.args().choice("extent"), shownOp = panel.args().choice("op");
    check(shownExtent == 1 && std::fabs(shownH - 25) < 1e-9 && shownOp == 2,
          "Edit Feature shows Symmetric, 25 and Cut again (h " + num(shownH) + ", op " + std::to_string(shownOp) + ")");
    if (panel.running()) panel.accept();
    pump(5);
    check(std::fabs(volumeOf(doc) - v) < 1e-6, "and OK with nothing touched leaves the model as it was (" + num(volumeOf(doc)) + ")");
  }
  {
    // A value changed in Change Parameters is the value an edit opens on; a
    // profile the kernel renumbered is still the profile.
    w.newDesign(); pump(5);
    fc::FeatureId sk = 0;
    doc.transact("sk", [&] { sk = doc.addSketch(); doc.sketchOf(sk)->addCircle(0, 0, 5); });
    w.refreshAll();
    w.runCommand("solid.extrude"); pump(5);
    panel.setPicks("profile", {refs::profile(sk, 0)});
    panel.setText("h", "10"); panel.setChoice("op", 0);
    panel.flush(); panel.accept(); pump(5);
    const fc::FeatureId ex = doc.features().back().id;
    {
      ParametersDialog pd(doc);
      const bool set = pd.setModelParameter(ex, "h", "25").isEmpty();
      const double made = volumeOf(doc);
      check(set && std::fabs(made - M_PI * 25 * 25) < 1e-3, "Change Parameters makes the extrude 25 long (" + num(made) + ")");
    }
    w.editFeature(ex); pump(5);
    const double shown = panel.args().number("h");
    check(std::fabs(shown - 25) < 1e-9, "Edit Feature shows 25, not the 10 it was made with (" + num(shown) + ")");
    if (panel.running()) panel.cancel();
    pump(5);
    doc.transact("more", [&] {
      auto* s2 = doc.sketchOf(sk);
      s2->addLine(40, 40, 60, 40); s2->addLine(60, 40, 60, 60); s2->addLine(60, 60, 40, 60); s2->addLine(40, 60, 40, 40);
    });
    w.refreshAll();
    const double v = volumeOf(doc);
    w.editFeature(ex); pump(5);
    if (panel.running()) panel.accept();
    pump(5);
    check(std::fabs(volumeOf(doc) - v) < 1e-6, "an edit keeps the circle it was made from once a rectangle is drawn beside it (" + num(volumeOf(doc)) + " for " + num(v) + ")");
  }
  {
    // A thickness typed as a parameter stays tied to it, inside as outside;
    // a count typed as a sum is that many, in any unit.
    w.newDesign(); pump(5);
    doc.transact("box", [&] { doc.addBox(40, 30, 20); });
    doc.setUserParameter("wall", "2");
    w.refreshAll();
    fc::ElementKey top;
    for (const auto& k : doc.body().keys()) {
      const fc::Resolved r = doc.body().resolve(k);
      if (k.kind != fc::Kind::Face || r.conf != fc::Confidence::Exact || r.shapes.empty()) continue;
      GProp_GProps g; BRepGProp::SurfaceProperties(r.one(), g);
      if (g.CentreOfMass().Distance(gp_Pnt(20, 15, 20)) < 1e-6) top = k;
    }
    w.runCommand("modify.shell"); pump(5);
    panel.setPicks("faces", {top}); panel.setText("t", "wall"); panel.flush(); panel.accept(); pump(5);
    const double inside2 = 24000 - 36 * 26 * 18;
    check(std::fabs(volumeOf(doc) - inside2) < 1e-3, "a shell of thickness 'wall' is 2 thick, inside (" + num(volumeOf(doc)) + ")");
    doc.transact("thicker", [&] { doc.setUserParameter("wall", "3"); });
    w.refreshAll();
    check(std::fabs(volumeOf(doc) - (24000 - 34 * 24 * 17)) < 1e-3, "and follows the parameter to 3, still inside (" + num(volumeOf(doc)) + ")");
  }

  if (section("editing a primitive that was joined"))
  {
    w.newDesign(); pump(5);
    w.runCommand("solid.box"); pump(5);            // Operation defaults to Join: a Box and its Fuse
    panel.flush(); panel.accept(); pump(5);
    const fc::FeatureId bx = doc.features().front().id;
    check(doc.features().size() == 2 && std::fabs(volumeOf(doc) - 24000) < 1e-6, "a default box is 40 x 30 x 20, joined");
    w.editFeature(bx); pump(5);
    panel.setText("dz", "35"); panel.flush(); panel.accept(); pump(5);
    check(std::fabs(volumeOf(doc) - 42000) < 1e-6, "edited to 35 high (" + num(volumeOf(doc)) + ")");
    w.editFeature(bx); pump(5);
    const double reopened = panel.args().number("dz");
    panel.accept(); pump(5);
    check(std::fabs(reopened - 35) < 1e-9 && doc.features().size() == 2 && std::fabs(volumeOf(doc) - 42000) < 1e-6,
          "a second edit opens on 35, and OK with nothing touched changes nothing (" + num(reopened) + ")");
    w.editFeature(doc.features()[1].id); pump(5);
    const QString fuseTitle = panel.title();
    panel.cancel(); pump(5);
    check(fuseTitle.contains("Box"), "editing its Fuse opens the box (" + fuseTitle.toStdString() + ")");

    // On a face: it stays there through an edit that touches nothing.
    fc::ElementKey top;
    for (const auto& k : doc.body().keys()) {
      const fc::Resolved r = doc.body().resolve(k);
      if (k.kind != fc::Kind::Face || r.shapes.empty()) continue;
      GProp_GProps g; BRepGProp::SurfaceProperties(r.one(), g);
      if (g.CentreOfMass().Distance(gp_Pnt(20, 15, 35)) < 1e-6) top = k;
    }
    w.runCommand("solid.box"); pump(5);
    panel.setPicks("on", {top}); panel.setText("dx", "5"); panel.setText("dy", "5"); panel.setText("dz", "5");
    panel.flush(); panel.accept(); pump(5);
    const fc::FeatureId on = doc.features().size() > 2 ? doc.features()[2].id : 0;
    const double z0 = on ? doc.feature(on)->p("z") : 0;
    const double joined = volumeOf(doc);
    w.editFeature(on); pump(5); panel.accept(); pump(5);
    check(on && std::fabs(z0 - 35) < 1e-9 && std::fabs(doc.feature(on)->p("z") - z0) < 1e-9 && std::fabs(volumeOf(doc) - joined) < 1e-6,
          "a box placed on a face stays on it when its edit is accepted untouched (z " + num(on ? doc.feature(on)->p("z") : 0) + ")");

    // Its Operation is the boolean beside it: changed, removed and put back.
    w.editFeature(on); pump(5);
    panel.setChoice("op", 2); panel.setText("z", "-5"); panel.flush(); panel.accept(); pump(5);
    const bool isCut = doc.features().size() == 4 && doc.features()[3].kind == fc::FeatureKind::Cut &&
                       doc.features()[3].name.rfind("Cut", 0) == 0;
    check(isCut && std::fabs(volumeOf(doc) - (42000 - 125)) < 1e-6,
          "changing its Operation to Cut turns its Fuse into a Cut (" + num(volumeOf(doc)) + ")");
    w.editFeature(on); pump(5);
    const int opShown = panel.args().choice("op");
    panel.setChoice("op", 0); panel.flush(); panel.accept(); pump(5);
    check(opShown == 2 && doc.features().size() == 3 && solidsOf(doc) == 2,
          "New Body takes the boolean out of the timeline: two bodies (" + std::to_string(doc.features().size()) + " features)");
    w.editFeature(on); pump(5);
    const int opNow = panel.args().choice("op");
    panel.setChoice("op", 1); panel.flush(); panel.accept(); pump(5);
    const bool back = doc.features().size() == 4 && doc.features()[3].kind == fc::FeatureKind::Fuse &&
                      fc::FeatureId(doc.features()[3].p("tool")) == on;
    check(opNow == 0 && back && solidsOf(doc) == 1 && std::fabs(volumeOf(doc) - 42000) < 1e-6,
          "and Join puts one back, straight after the box (" + num(volumeOf(doc)) + ")");
    w.editFeature(on); pump(5);
    const double zAgain = panel.args().number("z");
    panel.cancel(); pump(5);
    check(std::fabs(zAgain + 5) < 1e-9, "its position reopens as it was typed, on the face's plane (" + num(zAgain) + ")");
  }

  if (section("options that do what they say: split by a face, boundary fill"))
  {
    auto faceAt = [&](const gp_Pnt& p) {
      for (const auto& k : doc.body().keys()) {
        const fc::Resolved r = doc.body().resolve(k);
        if (k.kind != fc::Kind::Face || r.conf != fc::Confidence::Exact || r.shapes.empty()) continue;
        GProp_GProps g; BRepGProp::SurfaceProperties(r.one(), g);
        if (g.CentreOfMass().Distance(p) < 1e-6) return k;
      }
      return fc::ElementKey();
    };
    // b's face at x = 10 lies in a plane that crosses a. b is on its +x side.
    int solids[2] = {0, 0};
    double vol[2] = {0, 0};
    for (int both = 0; both < 2; ++both) {
      w.newDesign(); pump(5);
      doc.transact("a", [&] { doc.addBoxAt(0, 0, 0, 40, 30, 20, 0); });
      doc.transact("b", [&] { doc.addBoxAt(10, -50, 0, 2, 20, 20, 0); });
      w.refreshAll();
      const fc::ElementKey tool = faceAt(gp_Pnt(10, -40, 10));
      w.runCommand("modify.splitbody"); pump(5);
      panel.setPicks("tool", {tool});
      panel.setFlag("both", both == 1);
      panel.flush(); panel.accept(); pump(5);
      solids[both] = solidsOf(doc);
      vol[both] = volumeOf(doc);
    }
    check(solids[1] == 3 && std::fabs(vol[1] - 24800) < 1e-6, "split by a face, keeping both sides: three bodies");
    check(solids[0] == 2 && std::fabs(vol[0] - (800 + 30 * 30 * 20)) < 1e-6,
          "Keep Both Sides unticked keeps the side behind the face (" + std::to_string(solids[0]) + " solids, " + num(vol[0]) + ")");

    w.newDesign(); pump(5);
    fc::FeatureId b = 0;
    doc.transact("a", [&] { doc.addBoxAt(0, 0, 0, 40, 30, 20, 0); });
    doc.transact("b", [&] { b = doc.addBoxAt(60, 0, 0, 20, 30, 20, 0); });
    w.refreshAll();
    double got[2] = {0, 0};
    bool built[2] = {false, false};
    for (int i = 0; i < 2; ++i) {
      w.runCommand("surface.boundaryfill"); pump(5);
      panel.setPicks("tools", {refs::body(b)});
      panel.setChoice("op", 2 + i);                // Cut, then Intersect
      panel.flush();
      built[i] = panel.previewOk();
      panel.accept(); pump(5);
      got[i] = volumeOf(doc);
      if (panel.running()) panel.cancel(); else doc.undo();
      w.refreshAll(); pump(5);
    }
    check(built[0] && built[1] && std::fabs(got[0] - got[1]) > 1e-3 && got[1] > 1 && got[1] < 12000 + 1e-3,
          "Boundary Fill set to Intersect keeps what the fill and the model share (" + num(got[1]) + "; Cut leaves " + num(got[0]) + ")");
  }

  if (section("choosing a sketch plane leaves nothing behind"))
  {
    w.newDesign(); pump(5);
    doc.transact("box", [&] { doc.addBoxAt(0, 0, 0, 40, 30, 20, 0); });
    w.refreshAll(); vp.setStandardView(0); vp.fitAll(); vp.repaint(); pump(10);
    const QPointF off(3, vp.height() - 3);                       // off the model: nothing lit
    mouse.move(off);
    const int shown0 = vp.displayedCount();
    w.action("Create Sketch")->trigger(); pump(20);              // nothing selected: asks for a plane
    check(vp.pickingPlane(), "Create Sketch asks where to draw");
    vp.repaint(); pump(10);
    const QPointF onTop = vp.toScreen(gp_Pnt(20, 15, 20));
    mouse.move(onTop);
    const int lit = vp.displayedCount();
    for (int i = 0; i < 12; ++i) mouse.move(onTop + QPointF(i % 3, i % 2));
    check(vp.displayedCount() == lit, "moving over a flat face lights it once, however far the cursor travels (" +
                                          std::to_string(vp.displayedCount() - lit) + " more)");
    mouse.move(off);
    mouse.key(Qt::Key_Escape); pump(10);
    const int left = vp.displayedCount() - shown0;
    check(!vp.pickingPlane() && left == 0,
          "and Esc leaves no highlight on the model (" + std::to_string(left) + " extra things displayed)");
  }

  if (section("round: a radius that fits the part, an arrow that stays"))
  {
    w.newDesign(); pump(5);
    // A small part, 4 x 3 x 2. Round used to open at 3 whatever the part: more
    // than this one is thick, so it could not even be previewed.
    doc.transact("box", [&] { doc.addBoxAt(0, 0, 0, 4, 3, 2, 0); });
    w.refreshAll(); vp.setStandardView(0); vp.fitAll(); vp.repaint(); pump(10);
    auto edgeNear = [&](const gp_Pnt& p) {
      for (const auto& k : doc.body().keys()) {
        const fc::Resolved r = doc.body().resolve(k);
        if (k.kind != fc::Kind::Edge || r.conf != fc::Confidence::Exact || r.shapes.empty()) continue;
        GProp_GProps g; BRepGProp::LinearProperties(r.one(), g);
        if (g.CentreOfMass().Distance(p) < 1e-6) return k;
      }
      return fc::ElementKey();
    };
    auto faceNear = [&](const gp_Pnt& p) {
      for (const auto& k : doc.body().keys()) {
        const fc::Resolved r = doc.body().resolve(k);
        if (k.kind != fc::Kind::Face || r.conf != fc::Confidence::Exact || r.shapes.empty()) continue;
        GProp_GProps g; BRepGProp::SurfaceProperties(r.one(), g);
        if (g.CentreOfMass().Distance(p) < 1e-6) return k;
      }
      return fc::ElementKey();
    };
    const fc::ElementKey none;
    const fc::ElementKey edge = edgeNear(gp_Pnt(2, 0, 2)), other = edgeNear(gp_Pnt(4, 1.5, 2)), top = faceNear(gp_Pnt(2, 1.5, 2));
    const fc::ElementKey low = edgeNear(gp_Pnt(2, 3, 0)), bottom = faceNear(gp_Pnt(2, 1.5, 0));
    check(!(edge == none) && !(other == none) && !(top == none) && !(low == none) && !(bottom == none),
          "the block has the edges and the faces this looks for");
    w.runCommand("modify.fillet"); pump(5);
    panel.setPicks("edges", {edge});
    panel.flush(); pump(5);
    const double r0 = panel.args().number("r");
    const bool fits = panel.previewOk();
    check(std::fabs(r0 - 0.2) < 1e-9 && fits,
          "Round on a 4 x 3 x 2 block starts at a radius that fits it, and previews (" + num(r0) + (fits ? "" : ": " + panel.error().toStdString()) + ")");
    check(vp.handleCount() == 1 && !vp.handle(0).failed, "with its arrow on the edge");
    // Too big: said so, and the arrow is still there to drag it back with.
    panel.setText("r", "3");
    panel.flush(); pump(5);
    const bool refused = !panel.previewOk();
    const QString why = panel.error();
    check(refused && why.contains("does not fit"), "a radius of 3 is refused, with what to do about it (\"" + why.toStdString() + "\")");
    check(vp.handleCount() == 1 && vp.handle(0).failed, "and the arrow stays, drawn as a warning");
    panel.setText("r", "60");
    panel.flush(); pump(5); vp.repaint(); pump(5);
    QPointF grip, inc;
    const bool onCanvas = vp.handleGrip(0, grip, inc) && QRectF(vp.rect()).adjusted(10, 10, -10, -10).contains(grip) && vp.handleAt(grip) == 0;
    check(onCanvas, "at a radius that would put it far off the canvas the arrow is kept where it can be taken hold of");
    panel.setText("r", "3");
    panel.flush(); pump(5); vp.repaint(); pump(5);
    bool back = false;
    for (int i = 0; i < 40 && !back && vp.handleGrip(0, grip, inc); ++i) {
      mouse.drag(grip, grip - inc * 80);
      pump(40);
      panel.flush();
      back = panel.previewOk();
    }
    const double dragged = panel.args().number("r");
    check(back && dragged > 0 && dragged < 1.5 && vp.handleCount() == 1 && !vp.handle(0).failed,
          "dragged back, it comes to a radius that can be built (" + num(dragged) + ")");
    // What was typed or dragged is not worked out again when more is picked.
    panel.setText("r", "0.3");
    panel.setPicks("edges", {edge, other});
    panel.flush(); pump(5);
    check(std::fabs(panel.args().number("r") - 0.3) < 1e-9 && panel.previewOk(), "a radius that was typed is left alone when another edge is picked");
    panel.accept(); pump(10);
    // A face is as good a pick as an edge: it has an arrow too. And the next
    // round starts where the last one was made.
    w.runCommand("modify.fillet"); pump(5);
    panel.setPicks("edges", {low});
    panel.flush(); pump(5);
    check(std::fabs(panel.args().number("r") - 0.3) < 1e-9 && panel.previewOk(),
          "the next round starts at the radius the last one was made at (" + num(panel.args().number("r")) + ")");
    panel.setPicks("edges", {bottom});
    panel.flush(); pump(5);
    check(vp.handleCount() == 1, "a face picked to be rounded has an arrow as an edge does (" + std::to_string(vp.handleCount()) + ")");
    panel.cancel(); pump(5);
    // Hollow: a wall that suits the part, not 2 on a part 2 thick.
    w.runCommand("modify.shell"); pump(5);
    panel.setPicks("faces", {bottom});
    panel.flush(); pump(5);
    const double wall = panel.args().number("t");
    check(std::fabs(wall - 0.1) < 1e-9 && panel.previewOk(), "Hollow starts at a wall the part has room for (" + num(wall) + ")");
    panel.cancel(); pump(5);
    // On a big part the same command starts big.
    w.newDesign(); pump(5);
    doc.transact("box", [&] { doc.addBoxAt(0, 0, 0, 400, 300, 200, 0); });
    w.refreshAll(); vp.fitAll(); vp.repaint(); pump(10);
    w.runCommand("modify.fillet"); pump(5);
    panel.setPicks("edges", {edgeNear(gp_Pnt(200, 0, 200))});
    panel.flush(); pump(5);
    check(std::fabs(panel.args().number("r") - 20) < 1e-9 && panel.previewOk(),
          "and on a 400 x 300 x 200 block Round starts at 20 (" + num(panel.args().number("r")) + ")");
    panel.cancel(); pump(5);
    // Beside a round that is already there the next one is not measured by
    // the little arc the first left at its end: a 40 x 30 x 20 block with its
    // upright edges rounded at 2, and then a top edge.
    w.newDesign(); pump(5);
    doc.transact("box", [&] { doc.addBoxAt(0, 0, 0, 40, 30, 20, 0); });
    w.refreshAll(); vp.fitAll(); vp.repaint(); pump(10);
    const std::vector<fc::ElementKey> upright = {edgeNear(gp_Pnt(0, 0, 10)), edgeNear(gp_Pnt(40, 0, 10)),
                                                 edgeNear(gp_Pnt(40, 30, 10)), edgeNear(gp_Pnt(0, 30, 10))};
    w.runCommand("modify.fillet"); pump(5);
    panel.setPicks("edges", upright);
    panel.flush(); pump(5);
    const double first = panel.args().number("r");
    panel.accept(); pump(10);
    const fc::ElementKey along = edgeNear(gp_Pnt(20, 0, 20));
    w.runCommand("modify.fillet"); pump(5);
    panel.setPicks("edges", {along});
    panel.flush(); pump(5);
    const double next = panel.args().number("r");
    check(std::fabs(first - 2) < 1e-9 && !(along == none) && std::fabs(next - 2) < 1e-9 && panel.previewOk(),
          "a round beside rounds already there starts at their size, not a tenth of it (" + num(first) + ", then " + num(next) + ")");
    panel.cancel(); pump(5);
  }

  if (section("picking what is behind"))
  {
    w.newDesign(); pump(5);
    doc.transact("box", [&] { doc.addBoxAt(0, 0, 0, 40, 30, 20, 0); });
    w.refreshAll(); vp.setStandardView(0); vp.fitAll(); vp.repaint(); pump(10);
    vp.clearSelection();
    // Somewhere on a face that is in view, with another face behind it.
    fc::ElementKey front, behind;
    QPointF at;
    for (const auto& k : doc.body().keys()) {
      if (k.kind != fc::Kind::Face) continue;
      QPointF p;
      fc::ElementKey got;
      if (!vp.screenPointOf(k, p) || !vp.pickAt(p.x(), p.y(), got) || !(got == k)) continue;
      front = k; at = p;
      break;
    }
    const auto here = front.feature ? vp.behindAt(at.x(), at.y()) : std::vector<Viewport::Behind>();
    int behindRow = -1, faces = 0;
    for (int i = 0; i < int(here.size()); ++i)
      if (refs::isCell(here[std::size_t(i)].key) && here[std::size_t(i)].key.kind == fc::Kind::Face) {
        ++faces;
        if (i > 0 && behindRow < 0) { behindRow = i; behind = here[std::size_t(i)].key; }
      }
    check(!here.empty() && here[0].key == front && !here[0].hidden && behindRow > 0 && here[std::size_t(std::max(behindRow, 0))].hidden,
          "under a point on a face are that face, in front, and the face behind it (" + std::to_string(faces) + " faces, " +
              std::to_string(here.size()) + " things)");
    // A click is a click: it takes what is in front and brings up no list.
    mouse.click(at); pump(20);
    check(vp.selectionCount() == 1 && vp.selectionKey() == front && !vp.behindListOpen(), "a plain click takes the face in front");
    vp.clearSelection();
    // A drag is a drag.
    mouse.move(at); mouse.press(at);
    mouse.move(at + QPointF(30, 20), Qt::NoModifier, Qt::LeftButton);
    pump(Viewport::kHoldMs + 200);
    const bool listOnDrag = vp.behindListOpen();
    mouse.release(at + QPointF(30, 20)); pump(10);
    check(!listOnDrag, "a press that moves is a drag, and brings up no list");
    vp.clearSelection();
    // Held still, the press brings up the list of what is here.
    mouse.move(at); mouse.press(at);
    pump(Viewport::kHoldMs + 250);
    const bool listed = vp.behindListOpen();
    const int rows = int(vp.behindList().size());
    mouse.release(at); pump(10);
    check(listed && rows == int(here.size()), "press and hold on the model lists what is under the cursor (" + std::to_string(rows) + " rows)");
    check(vp.selectionCount() == 0 && vp.behindListOpen(), "letting go picks nothing: the list stays, to be chosen from");
    vp.peekBehind(behindRow); pump(5);
    check(vp.hasHover() && vp.hoverKey() == behind && vp.hoverIsBehind(), "pointing at a row lights its face up through the part");
    vp.chooseBehind(behindRow); pump(10);
    check(vp.selectionCount() == 1 && vp.selectionKey() == behind && !vp.behindListOpen(), "and choosing the row selects the face behind");
    vp.clearSelection();
    // With nothing behind there is no list: on empty canvas, say.
    const QPointF off(4, vp.height() - 4);
    mouse.move(off); mouse.press(off);
    pump(Viewport::kHoldMs + 200);
    const bool listOnNothing = vp.behindListOpen();
    mouse.release(off); pump(10);
    check(!listOnNothing, "held over nothing, no list comes up");

    // An edge on the far side of the part. With no command running a click
    // near where it would be takes the face in front, as it looks like it
    // will; while Round is picking, the edge lights up through the part and
    // is taken.
    fc::ElementKey farEdge;
    QPointF onFar;
    bool haveFar = false;
    for (const auto& k : doc.body().keys()) {
      if (k.kind != fc::Kind::Edge || haveFar) continue;
      QPointF p;
      fc::ElementKey got;
      if (!vp.screenPointOf(k, p) || !vp.pickAt(p.x(), p.y(), got)) continue;
      if (refs::isCell(got) && got.kind == fc::Kind::Face) { farEdge = k; onFar = p; haveFar = true; }
    }
    check(haveFar, "with nothing running, a click where a hidden edge lies takes the face in front of it");
    if (haveFar) {
      // Shown as a wireframe the far edges are on screen, and are clicked
      // like any other.
      const int style = vp.visualStyle();
      vp.setVisualStyle(3); vp.repaint(); pump(20);
      fc::ElementKey inWire;
      const bool hitWire = vp.pickAt(onFar.x(), onFar.y(), inWire);
      vp.setVisualStyle(style); vp.repaint(); pump(20);
      check(hitWire && inWire == farEdge, "in wireframe, where the far edges are drawn, a click on one takes it");
      w.runCommand("modify.fillet"); pump(5);
      mouse.move(onFar + QPointF(40, 40)); mouse.move(onFar); pump(5);
      check(vp.hasHover() && vp.hoverKey() == farEdge && vp.hoverIsBehind(), "while Round is picking, that edge lights up through the part");
      mouse.click(onFar); pump(20);
      panel.flush();
      const auto got = panel.args().picks("edges");
      check(got.size() == 1 && got[0] == farEdge && panel.previewOk(), "and a click takes it: the far edge is rounded without turning the part over");
      check(vp.hint().contains("hold"), "the line on the canvas says what holding the button does (\"" + vp.hint().toStdString() + "\")");
      // The list, inside the command: only what the command can take, and a
      // pick from it is the command's.
      panel.setPicks("edges", {});
      mouse.move(at); mouse.press(at);
      pump(Viewport::kHoldMs + 250);
      const bool inCommand = vp.behindListOpen();
      mouse.release(at); pump(10);
      bool onlyCells = inCommand;
      int row = -1;
      for (int i = 0; i < int(vp.behindList().size()); ++i) {
        const auto& b = vp.behindList()[std::size_t(i)];
        if (!refs::isCell(b.key)) onlyCells = false;
        if (b.key == behind) row = i;
      }
      check(inCommand && onlyCells && row > 0, "held during Round, the list offers the faces and edges there and no bodies");
      vp.chooseBehind(row); pump(10);
      panel.flush();
      const auto picked = panel.args().picks("edges");
      check(picked.size() == 1 && picked[0] == behind, "and the row chosen goes to the command as its pick");
      panel.cancel(); pump(5);
    }
    vp.closeBehindList();
    vp.clearSelection();
  }

  if (section("letters one by one, and a text whole"))
  {
    w.newDesign(); pump(5);
    fc::FeatureId sk = 0;
    fc::sketch::EntityId t = 0;
    doc.transact("sk", [&] {
      sk = doc.addSketch();
      t = doc.sketchOf(sk)->addText(0, 0, "FCAD", "DejaVu Sans", 12);
    });
    w.refreshAll(); vp.setStandardView(1); vp.fitAll(); vp.repaint(); pump(20);
    std::vector<int> letters;
    {
      const auto profs = fc::profilesOf(*doc.sketchOf(sk));
      for (int i = 0; i < int(profs.size()); ++i) if (profs[std::size_t(i)].textOwner == t) letters.push_back(i);
    }
    check(letters.size() == 4, "\"FCAD\" is four letters (" + std::to_string(letters.size()) + ")");
    QPointF onC;
    if (letters.size() == 4) {
      w.runCommand("solid.extrude"); pump(20); vp.repaint(); pump(20);
      const bool there = vp.screenPointOf(refs::profile(sk, letters[1]), onC);
      mouse.click(onC); pump(20);
      const auto one = panel.args().picks("profile");
      check(there && one.size() == 1 && one[0] == refs::profile(sk, letters[1]), "a click on a letter picks that letter");
      panel.setText("h", "2");
      panel.setChoice("op", 0);
      panel.flush();
      panel.accept(); pump(20);
      const int solids1 = solidsOf(doc);
      const double v1 = volumeOf(doc);
      check(solids1 == 1 && v1 > 1, "and extrudes that letter alone (" + std::to_string(solids1) + " solid, " + num(v1) + ")");
      const bool away = !vp.sketchVisible(sk);  // the extrude put its sketch out of the way
      doc.undo(); w.refreshAll();
      check(away && vp.sketchVisible(sk), "with the extrude undone, its sketch is back on the canvas to be picked again");
      vp.repaint(); pump(20);
      // A double click takes the whole text.
      w.runCommand("solid.extrude"); pump(20); vp.repaint(); pump(20);
      mouse.dclick(onC); pump(20);
      const auto all = panel.args().picks("profile");
      check(all.size() == 1 && all[0] == refs::text(sk, t), "a double click on a letter picks the whole text");
      panel.setText("h", "2");
      panel.setChoice("op", 0);
      panel.flush();
      panel.accept(); pump(20);
      const int solids4 = solidsOf(doc);
      check(solids4 == 4 && volumeOf(doc) > v1 * 2, "which extrudes every letter (" + std::to_string(solids4) + " solids)");
      fc::FeatureId pad = 0;
      for (const auto& f : doc.features()) if (f.kind == fc::FeatureKind::Pad) pad = f.id;
      // It is the text that was picked, not the letters it had that day.
      const auto shorter = doc.transact("word", [&] { doc.sketchOf(sk)->setTextProps(t, "FC", "DejaVu Sans", 12, 0, false, false); });
      w.refreshAll(); pump(10);
      check(shorter.ok && solidsOf(doc) == 2, "the word changed to \"FC\", the extrude is of both its letters (" + std::to_string(solidsOf(doc)) + ")");
      w.editFeature(pad); pump(20);
      const auto again = panel.args().picks("profile");
      check(panel.running() && again.size() == 1 && again[0] == refs::text(sk, t), "and the extrude reopens on the whole text");
      panel.cancel(); pump(5);
    }
  }

  if (section("text in a box"))
  {
    w.newDesign(); pump(5);
    vp.setStandardView(0); pump(20);
    SketchPlane xy;
    ss.enter(xy); pump(20);
    auto* sk = ss.sketch();
    // Something to set it in the middle of: a plate 60 by 30, from the origin.
    w.setSketchTool(SketchTool::Rectangle2Point);
    mouse.click(P(0, 0)); mouse.click(P(60, 30)); pump(20);
    if (ss.values().isOpen()) { ss.values().field(0)->typeText("60"); ss.values().pressTab(); ss.values().field(1)->typeText("30"); ss.values().pressEnter(); }
    pump(20);
    mouse.key(Qt::Key_Escape); mouse.key(Qt::Key_Escape); pump(10);
    const int lines0 = sk ? countOf(*sk, GeomType::Line) : 0;
    const int dof0 = ss.diagnosis().dof;
    check(lines0 == 4 && dof0 == 0, "a plate 60 by 30, pinned and dimensioned (" + std::to_string(dof0) + " DOF)");
    // The Text tool: a box from corner to corner of the plate, by dragging.
    w.setSketchTool(SketchTool::Text);
    int asked = 0;
    bool wasBoxed = false;
    gTextDialogOverride = [&](TextSpec& t) {
      ++asked; wasBoxed = t.boxed;
      t.text = "Hg"; t.font = "DejaVu Sans"; t.height = 10; t.bold = false; t.italic = false;
      return true;
    };
    mouse.move(P(0, 0)); mouse.press(P(0, 0));
    mouse.move(P(20, 10), Qt::NoModifier, Qt::LeftButton);
    vp.repaint(); pump(10);
    const bool previewed = vp.painter().stats().preview;
    mouse.move(P(60, 30), Qt::NoModifier, Qt::LeftButton);
    mouse.release(P(60, 30));
    pump(60);
    const fc::sketch::Entity* te = nullptr;
    if (sk) for (const auto& e : sk->entities()) if (e.type == GeomType::Text) te = &e;
    const fc::sketch::EntityId tid = te ? te->id : 0;
    check(previewed, "dragging with the Text tool shows the box the text will stand in");
    check(asked == 1 && wasBoxed && te && te->text == "Hg" && te->textBox.size() == 4,
          "letting go asks what to write, and the text is in a box of four lines");
    bool guides = te != nullptr;
    if (te) for (auto line : te->textBox) { const auto* le = sk->entity(line); guides = guides && le && le->construction; }
    check(guides && countOf(*sk, GeomType::Line) == lines0 + 4, "the box is guide lines, not part of any profile");
    vp.repaint(); pump(20);
    check(vp.painter().stats().profiles == 3, "the plate and the two letters are the profiles (" +
                                                 std::to_string(vp.painter().stats().profiles) + ")");
    // Where the letters are: in the middle of the plate, because the box's
    // corners landed on the plate's corners and the text is set in the
    // middle of its box.
    auto middleOf = [&](double& mx, double& my) {
      double c[4][2];
      if (!sk || !tid || !fc::textCorners(*sk, tid, c)) return false;
      mx = (c[0][0] + c[2][0]) / 2; my = (c[0][1] + c[2][1]) / 2;
      return true;
    };
    double mx = 0, my = 0;
    const bool placed = middleOf(mx, my);
    check(placed && std::fabs(mx - 30) < 1e-6 && std::fabs(my - 15) < 1e-6,
          "the text is in the middle of the plate (" + num(mx) + ", " + num(my) + ")");
    check(ss.diagnosis().dof == 0, "and tied to it: the box's corners are on the plate's, so nothing is left loose (" +
                                       std::to_string(ss.diagnosis().dof) + " DOF)");
    // The plate made wider: the text goes to its new middle.
    if (sk) {
      fc::sketch::ConstraintId width = 0;
      for (const auto& c : sk->constraints())
        if (c.type == ConstraintType::Distance && std::fabs(c.value - 60) < 1e-9) width = c.id;
      ss.markUndo();
      sk->setValue(width, 100);
      sk->solve();
      const bool wider = middleOf(mx, my);
      check(width && wider && std::fabs(mx - 50) < 1e-6 && std::fabs(my - 15) < 1e-6,
            "the plate made 100 wide, the text is in the middle of that (" + num(mx) + ", " + num(my) + ")");
      ss.undo(); pump(10);
    }
    // Double-click edits it, and can set it at a side of the box.
    w.setSketchTool(SketchTool::Select);
    gTextDialogOverride = [&](TextSpec& t) { ++asked; wasBoxed = t.boxed; t.align = 0; t.valign = 2; return true; };
    mouse.dclick(P(30, 15)); pump(40);
    te = sk && tid ? sk->entity(tid) : nullptr;
    double c[4][2] = {};
    const bool cornered = te && fc::textCorners(*sk, tid, c);
    check(asked == 2 && wasBoxed && cornered && std::fabs(c[0][0]) < 1e-6 && std::fabs(c[2][1] - 30) < 1e-6,
          "set to the top left of its box, its letters touch the top and the left of the plate (" + num(c[0][0]) + ", " + num(c[2][1]) + ")");
    ss.undo(); pump(10);
    // Dragging the text moves it and its box together -- here they are tied
    // to the plate, so first a text in a box of its own.
    w.setSketchTool(SketchTool::Text);
    gTextDialogOverride = [&](TextSpec& t) { ++asked; t.text = "Hg"; return true; };
    mouse.click(P(80, 40)); mouse.click(P(120, 60)); pump(60);
    fc::sketch::EntityId loose = 0;
    if (sk) for (const auto& e : sk->entities()) if (e.type == GeomType::Text && e.id != tid) loose = e.id;
    const bool second = loose && middleOf(mx, my);          // (middleOf looks at the first; this one is checked by its own corners)
    double q[4][2] = {};
    const bool had = loose && fc::textCorners(*sk, loose, q);
    const double qx = (q[0][0] + q[2][0]) / 2, qy = (q[0][1] + q[2][1]) / 2;
    check(second && had && std::fabs(qx - 100) < 1e-6 && std::fabs(qy - 50) < 1e-6,
          "two clicks make a box as well: the text is in the middle of it (" + num(qx) + ", " + num(qy) + ")");
    w.setSketchTool(SketchTool::Select);
    mouse.drag(P(100, 50), P(110, 58)); pump(20);
    double q2[4][2] = {};
    const bool still = loose && fc::textCorners(*sk, loose, q2);
    const double dx = (q2[0][0] + q2[2][0]) / 2 - qx, dy = (q2[0][1] + q2[2][1]) / 2 - qy;
    double bx1 = 0, by1 = 0, bx2 = 0, by2 = 0, up = 0;
    const bool boxStill = loose && sk->textBoxOf(loose, bx1, by1, bx2, by2, up);
    check(still && std::fabs(dx - 10) < 0.5 && std::fabs(dy - 8) < 0.5 && boxStill && std::fabs(bx2 - bx1 - 40) < 1e-6 && std::fabs(up - 20) < 1e-6,
          "dragging the text moves it and its box together, the box keeping its size (moved " + num(dx) + ", " + num(dy) + ")");
    // Moved by the Move tool, the same: the box goes with the text.
    double m0x = 0, m0y = 0, m0bx = 0, m0by = 0, m0up = 0, m1x = 0, m1y = 0, m1bx = 0, m1by = 0, m1up = 0;
    const bool mb0 = loose && sk->textBoxOf(loose, m0x, m0y, m0bx, m0by, m0up);
    ss.selectEntity(loose);
    ss.transformSelection(5, -3, 0, 1, false); pump(10);
    const bool mb1 = loose && sk->textBoxOf(loose, m1x, m1y, m1bx, m1by, m1up);
    double q3[4][2] = {};
    const bool mt = loose && fc::textCorners(*sk, loose, q3);
    check(mb0 && mb1 && mt && std::fabs(m1x - m0x - 5) < 1e-6 && std::fabs(m1y - m0y + 3) < 1e-6 &&
              std::fabs((q3[0][0] + q3[2][0]) / 2 - (q2[0][0] + q2[2][0]) / 2 - 5) < 1e-6,
          "Move by values moves a boxed text with its box (the box went " + num(m1x - m0x) + ", " + num(m1y - m0y) + ")");
    // Deleted, its box goes with it.
    const int linesBefore = countOf(*sk, GeomType::Line);
    mouse.click(P(115, 55)); pump(10);
    const bool sel = loose && ss.isSelected(loose);
    mouse.key(Qt::Key_Delete); pump(10);
    check(sel && !sk->entity(loose) && countOf(*sk, GeomType::Line) == linesBefore - 4, "deleting the text takes its box with it");
    // A line of the box deleted by itself leaves the text where it stands.
    te = tid ? sk->entity(tid) : nullptr;
    double before[4][2] = {}, after[4][2] = {};
    const bool b0 = te && fc::textCorners(*sk, tid, before);
    const fc::sketch::EntityId frameLine = te && te->textBox.size() == 4 ? te->textBox[2] : 0;
    ss.selectEntity(frameLine); pump(5);
    mouse.key(Qt::Key_Delete); pump(10);
    te = tid ? sk->entity(tid) : nullptr;
    const bool a0 = te && fc::textCorners(*sk, tid, after);
    bool same = b0 && a0 && te->textBox.empty();
    for (int i = 0; i < 4 && same; ++i) same = std::fabs(before[i][0] - after[i][0]) < 1e-6 && std::fabs(before[i][1] - after[i][1]) < 1e-6;
    check(same, "with a line of its box deleted the text stays where it stood, out of the box");
    ss.undo(); pump(10);
    te = tid ? sk->entity(tid) : nullptr;
    check(te && te->textBox.size() == 4, "and undo puts it back in its box");
    // Cancelled in the dialog, nothing is left behind -- no text, no box, and
    // nothing to redo.
    w.setSketchTool(SketchTool::Text);
    const int linesNow = countOf(*sk, GeomType::Line), textsNow = countOf(*sk, GeomType::Text);
    gTextDialogOverride = [&](TextSpec&) { ++asked; return false; };
    mouse.drag(P(-60, -40), P(-20, -20)); pump(60);
    check(countOf(*sk, GeomType::Line) == linesNow && countOf(*sk, GeomType::Text) == textsNow && !ss.canRedo(),
          "cancelling the dialog leaves no text and no box behind");
    gTextDialogOverride = nullptr;
    w.setSketchTool(SketchTool::Select);
    // Finished, saved and opened again, and extruded: the letters where they were.
    const fc::FeatureId tsk = ss.sketchFeature();
    w.action("Finish Sketch")->trigger();
    pump(30);
    const QString path = QDir::temp().filePath("facecad-selftest-textbox.fcad");
    const bool saved = fc::saveDocument(doc, path.toStdString()).ok;
    fc::Document back;
    const bool loaded = saved && fc::loadDocument(path.toStdString(), back).ok;
    const auto* bs = loaded ? back.sketchOf(tsk) : nullptr;
    const auto* be = bs ? bs->entity(tid) : nullptr;
    double r[4][2] = {};
    const bool there = be && be->textBox.size() == 4 && fc::textCorners(*bs, tid, r);
    check(there && std::fabs((r[0][0] + r[2][0]) / 2 - 30) < 1e-6 && std::fabs((r[0][1] + r[2][1]) / 2 - 15) < 1e-6,
          "saved and opened again, the text is in its box in the middle of the plate");
    QFile::remove(path);
  }

  if (section("appearance: colours and glass, on bodies and on faces"))
  {
    w.newDesign(); pump(5);
    fc::FeatureId idA = 0, idB = 0;
    doc.transact("a", [&] { doc.addBoxAt(0, 0, 0, 40, 30, 20, 0); });
    doc.transact("b", [&] { doc.addBoxAt(60, 0, 0, 20, 20, 20, 0); });
    w.refreshAll(); vp.setStandardView(0); vp.fitAll(); vp.repaint(); pump(10);
    vp.clearSelection();
    auto faceNear = [&](const gp_Pnt& p) {
      for (const auto& k : doc.body().keys()) {
        const fc::Resolved r = doc.body().resolve(k);
        if (k.kind != fc::Kind::Face || r.conf != fc::Confidence::Exact || r.shapes.empty()) continue;
        GProp_GProps g; BRepGProp::SurfaceProperties(r.one(), g);
        if (g.CentreOfMass().Distance(p) < 1e-6) return k;
      }
      return fc::ElementKey();
    };
    const fc::ElementKey topA = faceNear(gp_Pnt(20, 15, 20)), topB = faceNear(gp_Pnt(70, 10, 20));
    QPointF onA, onB;
    const bool seen = vp.screenPointOf(topA, onA) && vp.screenPointOf(topB, onB);
    {
      // Each body by the face that is on it.
      fc::ElementKey bodyA, bodyB;
      if (vp.bodyOf(topA, bodyA)) idA = bodyA.feature;
      if (vp.bodyOf(topB, bodyB)) idB = bodyB.feature;
    }
    const std::string colA = "color." + std::to_string(idA), colB = "color." + std::to_string(idB);
    const std::string faceA = "facecolor." + QString::number(qulonglong(topA.hash()), 16).toStdString();
    check(seen && doc.bodies().size() == 2, "two bodies, each with its top in view");

    w.action("Appearance")->trigger(); pump(20);
    AppearancePanel* ap = w.appearancePanel();
    check(ap && ap->isOpen() && !ap->faces() && !ap->armed(), "Appearance puts up its card, set to Bodies, with no look in hand");
    if (ap) {
      check(ap->swatch("Red") && ap->swatch("Red Glass") && ap->swatch("Clear Glass") && ap->swatch("None"),
            "the card offers plain colours, the same tints as glass, and None");
      mouse.click(onA); pump(10);
      check(doc.prop(colA).empty(), "a click on the model before a look is chosen paints nothing");
      ap->swatch("Red")->click(); pump(10);
      mouse.move(onB); mouse.move(onA); pump(5);
      check(ap->armed() && vp.hasHover() && refs::isBody(vp.hoverKey()), "with Red in hand, the cursor finds whole bodies");
      const TopoDS_Shape modelBefore = doc.body().shape();
      const std::size_t stepsBefore = doc.features().size();
      mouse.click(onA); pump(20);
      check(doc.prop(colA) == "#d64545" && doc.prop(colB).empty(), "a click on a body paints that body Red and no other");
      check(doc.body().shape().IsEqual(modelBefore) && doc.features().size() == stepsBefore,
            "and builds nothing: the model is the very one it was, with a note of its colour");
      mouse.click(onA); pump(20);
      const bool once = doc.undoLabel().find("Red") != std::string::npos;
      w.action("Undo")->trigger(); pump(20);
      check(once && doc.prop(colA).empty() && doc.body().shape().IsEqual(modelBefore),
            "painting it Red again changes nothing, so one Undo takes the colour off - and rebuilds nothing either");
      w.action("Redo")->trigger(); pump(20);
      check(doc.prop(colA) == "#d64545", "and Redo puts it back");
      // Glass: the same click, a different look.
      ap->swatch("Blue Glass")->click(); pump(10);
      mouse.click(onB); pump(20);
      vp.repaint(); pump(10);
      check(doc.prop(colB) == "glass:#3d7fe0", "Blue Glass on the second body is kept as glass (" + doc.prop(colB) + ")");
      check(vp.paintedCount() == 2 && vp.glassCount() == 1,
            "and is drawn as glass: " + std::to_string(vp.paintedCount()) + " painted, " + std::to_string(vp.glassCount()) + " of them glass");
      // Faces: one face, over its body's colour.
      ap->setFaces(true); pump(10);
      ap->swatch("Yellow")->click(); pump(10);
      mouse.move(onB); mouse.move(onA); pump(5);
      const bool onFace = vp.hasHover() && vp.hoverKey() == topA;
      mouse.click(onA); pump(20);
      check(onFace && doc.prop(faceA) == "#e6c229" && doc.prop(colA) == "#d64545",
            "set to Faces, a click paints the one face and leaves its body's colour alone");
      // Another look chosen is for the next click: it does not go back over
      // what was just painted.
      ap->swatch("Green Glass")->click(); pump(20);
      const bool untouched = doc.prop(faceA) == "#e6c229" && doc.prop(colA) == "#d64545" && doc.prop(colB) == "glass:#3d7fe0";
      mouse.click(onA); pump(20);
      vp.repaint(); pump(10);
      check(untouched && doc.prop(faceA) == "glass:#4caf6a" && vp.glassCount() == 2,
            "choosing another look changes nothing until the next click, which paints with it (" + doc.prop(faceA) + ")");
      w.action("Undo")->trigger(); pump(20);
      check(doc.prop(faceA) == "#e6c229", "and Undo takes back that one change");
      ap->swatch("None")->click(); pump(10);
      mouse.click(onA); pump(20);
      check(doc.prop(faceA).empty() && doc.prop(colA) == "#d64545", "None takes the face's own look off; its body's stays");
      ap->end(); pump(10);
      check(!ap->isOpen() && vp.accepts() == cmd::Accepts::Any && vp.hint().isEmpty(), "Done closes the card and gives the canvas back");
      // Selected first, then the look: both at once.
      vp.setSelection({refs::body(idA), refs::body(idB)});
      w.action("Appearance")->trigger(); pump(20);
      ap->swatch("Black")->click(); pump(20);
      check(doc.prop(colA) == "#2b2d31" && doc.prop(colB) == "#2b2d31" && vp.selectionCount() == 0,
            "bodies selected beforehand are painted as soon as a look is clicked");
      // Painted by way of the selection, another look tried straight after
      // goes on the same bodies. And it is the design's: saved and opened again.
      ap->swatch("Clear Glass")->click(); pump(20);
      const std::string path = QDir::temp().filePath("facecad-selftest-appearance.fcad").toStdString();
      fc::Document back;
      const bool round = fc::saveDocument(doc, path).ok && fc::loadDocument(path, back).ok;
      check(round && back.prop(colA) == "glass:#f2f3f5" && back.prop(colB) == "glass:#f2f3f5", "appearances are saved with the design");
      QFile::remove(QString::fromStdString(path));
      // A command takes the canvas: the card steps aside first, and the
      // command has the clicks.
      ap->end(); pump(10);
      w.action("Appearance")->trigger(); pump(20);
      ap->swatch("Red")->click(); pump(10);
      w.runCommand("modify.fillet"); pump(20);
      const bool commandsCanvas = !ap->isOpen() && panel.running() && cmd::has(vp.accepts(), cmd::Accepts::Edge) &&
                                  vp.hint().contains("Edges");
      mouse.click(onA); pump(20);
      panel.flush();
      check(commandsCanvas && panel.args().picks("edges").size() == 1 && doc.prop(colA) == "glass:#f2f3f5",
            "starting a command closes the card, and the next click is the command's pick, not paint");
      panel.cancel(); pump(10);
      // One key, one meaning: A is the card out of a sketch and the arc in one.
      const bool outside = w.action("Appearance")->isEnabled() && !w.action("3-Point Arc")->isEnabled();
      SketchPlane xy;
      ss.enter(xy); pump(20);
      const bool inside = !w.action("Appearance")->isEnabled() && w.action("3-Point Arc")->isEnabled();
      w.discardSketch(); pump(20);
      check(outside && inside && w.action("Appearance")->isEnabled(),
            "the A key is Appearance outside a sketch and the arc inside one, never both at once");
    }
    vp.clearSelection();
  }

  if (section("the origin to pick, guide lines that show they are settled, rounds and offsets that hold"))
  {
    auto open = [&](double size, double cx, double cy) {
      w.newDesign();
      pump(5);
      ss.enter(SketchPlane());
      pump(10);
      vp.orientTo(SketchPlane());
      vp.view()->SetSize(size);
      vp.view()->SetAt(cx, cy, 0);
      vp.repaint(); pump(10);
      return ss.sketch();
    };
    auto esc = [&] { mouse.key(Qt::Key_Escape); mouse.key(Qt::Key_Escape); pump(10); };
    auto tally = [&](fc::sketch::Sketch* sk, ConstraintType t) {
      int n = 0;
      for (const auto& c : sk->constraints()) n += c.type == t;
      return n;
    };
    auto plate = [&](double x0, double y0, double x1, double y1) {
      w.setSketchTool(SketchTool::Rectangle2Point);
      mouse.click(P(x0, y0)); mouse.click(P(x1, y1)); pump(20);
      if (ss.values().isOpen()) {
        ss.values().field(0)->typeText(QString::number(x1 - x0)); ss.values().pressTab();
        ss.values().field(1)->typeText(QString::number(y1 - y0)); ss.values().pressEnter();
      }
      pump(20);
      esc();
    };

    // --- the origin: picked like any point, with nothing drawn on it ---------
    {
      auto* sk = open(120, 20, 5);
      const auto c = sk->addCircle(30, 20, 8);
      const auto pt = sk->addPoint(25, -15);
      vp.repaint(); pump(10);
      check(ss.originPoint() == 0, "a sketch that has not used its origin has no point there");
      w.setSketchTool(SketchTool::ConCoincident);
      mouse.move(P(0, 0)); vp.repaint(); pump(10);
      check(ss.originHovered() && vp.painter().stats().originLit, "the origin lights under the cursor: it can be picked");
      mouse.click(P(30, 20));          // the circle's centre
      mouse.click(P(0, 0));            // the origin itself: nothing was ever drawn there
      pump(10);
      double cx = 9, cy = 9, r = 0, ox = 9, oy = 9;
      sk->circleOf(c, cx, cy, r);
      const auto origin = ss.originPoint();
      check(origin != 0 && sk->pointAt(origin, 0, ox, oy) && std::hypot(ox, oy) < 1e-12,
            "clicked with a constraint tool, the origin is a point of the sketch, at 0, 0");
      check(std::hypot(cx, cy) < 1e-6 && std::fabs(r - 8) < 1e-6,
            "Coincident, a circle's centre, the origin: the circle comes to the origin (" + num(cx) + ", " + num(cy) + ")");
      esc();
      // A dimension from it: the point goes to the dimension, the origin stays.
      w.setSketchTool(SketchTool::Dimension);
      mouse.click(P(0, 0));
      mouse.click(P(25, -15));
      mouse.click(P(12, -25));         // below the pair: the level distance
      pump(10);
      if (ss.values().isOpen()) { ss.values().field(0)->typeText("30"); ss.values().pressEnter(); }
      pump(10);
      esc();
      double px = 0, py = 0;
      sk->pointAt(pt, 0, px, py);
      sk->pointAt(origin, 0, ox, oy);
      check(std::fabs(px - 30) < 1e-6 && std::hypot(ox, oy) < 1e-12,
            "a dimension from the origin moves the other point to it, not the origin (x " + num(px) + ")");
      // Picked, it shows; and nothing is done TO it.
      w.setSketchTool(SketchTool::Select);
      ss.clearSelection();
      ss.selectEntity(origin);
      vp.repaint(); pump(10);
      const bool litPicked = vp.painter().stats().originLit;
      const bool refused = !ss.deleteSelection() && ss.originPoint() == origin;
      ss.selectAll();
      const bool notSwept = std::find(ss.selection().begin(), ss.selection().end(), origin) == ss.selection().end();
      ss.selectEntity(origin);
      ss.toggleSelect(pt);
      ss.transformSelection(5, 5, 0, 1, false);
      sk->pointAt(origin, 0, ox, oy);
      check(litPicked && refused && notSwept && std::hypot(ox, oy) < 1e-12 && ss.originPoint() == origin,
            "picked it shows as picked; it is not deleted, not swept up by Select All, and not moved");
      // Something drawn on it is joined to it -- once, not pinned a second way.
      ss.clearSelection();
      w.setSketchTool(SketchTool::Line);
      mouse.click(P(0, 0)); mouse.click(P(-20, 12));
      esc();
      fc::sketch::EntityId ln = 0;
      for (const auto& e : sk->entities()) if (e.type == GeomType::Line) ln = e.id;
      double a = 9, b = 9, e2 = 0, f = 0;
      const bool drawn = ln && sk->lineOf(ln, a, b, e2, f);
      const auto d = ss.diagnosis();
      check(drawn && std::hypot(a, b) < 1e-9 && tally(sk, ConstraintType::CoordinateX) == 0 &&
            d.status == fc::sketch::SolveStatus::Ok && d.dependencyGroups.empty(),
            "a line drawn from the origin is joined to it, and nothing is said twice (" +
            std::to_string(d.dependencyGroups.size()) + " dependent groups)");
      check(d.dof == 4, "what is left free is the circle's size, the point's height and the line's far end (" +
                         std::to_string(d.dof) + " DOF)");
      w.discardSketch(); pump(5);
    }

    // --- the origin picked first, with Select; and what was found in review ---
    {
      auto* sk = open(120, 0, 0);
      w.setSketchTool(SketchTool::Select);
      mouse.click(P(0, 0)); pump(10);
      const auto origin = ss.originPoint();
      check(origin && ss.selection().size() == 1 && ss.selection().front() == origin,
            "a plain click on the origin with Select picks it");
      ss.undo(); pump(5);
      const bool undone = ss.originPoint() == 0;
      ss.redo(); pump(5);
      check(undone && ss.originPoint() == origin, "which is one step, to undo and to redo");
      // Trim clicked on the origin is a click on nothing: the origin is not a
      // curve to cut away.
      const auto far = sk->addLine(10, 5, 30, 12);
      vp.repaint(); pump(10);
      w.setSketchTool(SketchTool::Trim);
      mouse.click(P(0, 0));
      esc();
      check(ss.originPoint() == origin && sk->entity(far), "Trim clicked on the origin leaves it, and everything else, alone");
      // Coincident between the origin and a line picked by its body puts the
      // line THROUGH the origin; it does not drag the nearer end onto it.
      w.setSketchTool(SketchTool::ConCoincident);
      mouse.click(P(0, 0));
      mouse.click(P(20, 8.5));
      esc();
      double x1 = 0, y1 = 0, x2 = 0, y2 = 0;
      sk->lineOf(far, x1, y1, x2, y2);
      const double off = std::fabs((x2 - x1) * (0 - y1) - (y2 - y1) * (0 - x1)) / std::max(1e-9, std::hypot(x2 - x1, y2 - y1));
      check(off < 1e-6 && std::hypot(x1, y1) > 1 && std::hypot(x2, y2) > 1 && tally(sk, ConstraintType::PointOnObject) == 1,
            "Coincident, the origin, a line's body: the line comes to pass through the origin, its ends where they were along it (" + num(off) + " off)");
      // Select the origin and a point, then Dimension: measured between the two.
      const auto pt = sk->addPoint(-12, 9);
      vp.repaint(); pump(10);
      w.setSketchTool(SketchTool::Select);
      ss.clearSelection();
      ss.selectEntity(origin);
      ss.toggleSelect(pt);
      const int dims0 = [&] { int n = 0; for (const auto& c : sk->constraints()) n += c.isDimension(); return n; }();
      w.setSketchTool(SketchTool::Dimension);
      mouse.click(P(-20, 20));
      pump(10);
      if (ss.values().isOpen()) { ss.values().field(0)->typeText("15"); ss.values().pressEnter(); }
      pump(10);
      esc();
      const int dims1 = [&] { int n = 0; for (const auto& c : sk->constraints()) n += c.isDimension(); return n; }();
      double px = 0, py = 0;
      sk->pointAt(pt, 0, px, py);
      check(dims1 == dims0 + 1 && std::fabs(std::hypot(px, py) - 15) < 1e-6,
            "the origin and a point selected, then Dimension: one click places the distance between them (" + num(std::hypot(px, py)) + ")");
      // With the origin a point of the sketch, a rectangle with a corner on it
      // is still attached there -- its corner being joined to its own next
      // side is not the same thing.
      const int dofBefore = ss.diagnosis().dof;
      plate(-40, -20, 0, 0);
      check(ss.diagnosis().dof == dofBefore && tally(sk, ConstraintType::CoordinateX) == 0 && ss.diagnosis().dependencyGroups.empty(),
            "a plate drawn to the origin and dimensioned adds no freedom: it is held by the origin itself (" +
            std::to_string(dofBefore) + " -> " + std::to_string(ss.diagnosis().dof) + " DOF)");
      w.discardSketch(); pump(5);
    }

    // --- a guide line shows when it is fully constrained ----------------------
    {
      auto* sk = open(140, 40, 15);
      plate(0, 0, 60, 30);
      check(ss.diagnosis().dof == 0, "a plate, pinned and dimensioned");
      ss.clearSelection();
      ss.toggleConstructionOnSelection();           // nothing selected: guide lines from here on
      w.setSketchTool(SketchTool::Line);
      mouse.click(P(0, 0)); mouse.click(P(60, 30)); // corner to corner: both ends on corners that cannot move
      esc();
      w.setSketchTool(SketchTool::Line);
      mouse.click(P(70, 3)); mouse.click(P(88, 14)); // and one out on its own
      esc();
      ss.toggleConstructionOnSelection();           // back to ordinary lines
      fc::sketch::EntityId held = 0, loose = 0;
      for (const auto& e : sk->entities()) {
        double x1, y1, x2, y2;
        if (e.type != GeomType::Line || !e.construction || !sk->lineOf(e.id, x1, y1, x2, y2)) continue;
        (std::min(x1, x2) < 1 ? held : loose) = e.id;
      }
      vp.repaint(); pump(10);
      const auto diag = ss.diagnosis();
      check(held && loose && diag.entityFullyConstrained(held) && !diag.entityFullyConstrained(loose),
            "a guide line between two fixed corners is fully constrained, one drawn on its own is not");
      check(vp.painter().stats().guidesSettled == 1,
            "and it is drawn in ink for it, the loose one in the guide colour (" +
            std::to_string(vp.painter().stats().guidesSettled) + " in ink)");
      w.discardSketch(); pump(5);
    }

    // --- a rounded corner keeps its radius, as a dimension --------------------
    {
      auto* sk = open(120, 30, 15);
      w.setSketchTool(SketchTool::Rectangle2Point);
      mouse.click(P(10, 5)); mouse.click(P(50, 25));
      esc();
      w.setSketchTool(SketchTool::SketchFillet);
      mouse.click(P(14, 5)); mouse.click(P(10, 9));          // bottom left: 4 from the clicks
      mouse.click(P(44, 5)); mouse.click(P(50, 11));         // bottom right: clicked for 6
      mouse.key(Qt::Key_Return);                             // OK in the Round window
      esc();
      std::vector<fc::sketch::EntityId> arcs;
      for (const auto& e : sk->entities()) if (e.type == GeomType::Arc) arcs.push_back(e.id);
      fc::sketch::ConstraintId radius = 0;
      int equalArcs = 0;
      for (const auto& c : sk->constraints()) {
        if (c.type == ConstraintType::Radius && c.driving) radius = c.id;
        if (c.type == ConstraintType::Equal && c.operands.size() == 2 && sk->entity(c.operands[0])->type == GeomType::Arc) ++equalArcs;
      }
      auto radii = [&] {
        std::pair<double, double> out{0, 0};
        double cx, cy;
        if (arcs.size() == 2) { sk->circleOf(arcs[0], cx, cy, out.first); sk->circleOf(arcs[1], cx, cy, out.second); }
        return out;
      };
      check(arcs.size() == 2 && radius && tally(sk, ConstraintType::Radius) == 1 && equalArcs == 1,
            "two corners rounded in one go: a radius dimension on the first, the second held equal to it");
      check(std::fabs(radii().first - 4) < 1e-6 && std::fabs(radii().second - 4) < 1e-6,
            "so both are the first one's size (" + num(radii().first) + ", " + num(radii().second) + ")");
      check(ss.diagnosis().status == fc::sketch::SolveStatus::Ok && ss.diagnosis().dependencyGroups.empty(),
            "and nothing in the sketch is said twice");
      if (radius) {
        ss.editDimension(radius);
        if (ss.values().isOpen()) { ss.values().field(0)->typeText("6"); ss.values().pressEnter(); }
        pump(10);
      }
      // The level edge that is rounded at both ends: the lower one. (The plate
      // is not dimensioned, so it is free to take up the change; what has to
      // hold is that the edge still runs from one round to the other.)
      double lo = 1e9, left = 0, right = 0;
      for (const auto& e : sk->entities()) {
        double x1, y1, x2, y2;
        if (e.type != GeomType::Line || !sk->lineOf(e.id, x1, y1, x2, y2)) continue;
        if (std::fabs(y1 - y2) < 1e-6 && std::fabs(x1 - x2) > 1 && std::min(y1, y2) < lo) {
          lo = std::min(y1, y2); left = std::min(x1, x2); right = std::max(x1, x2);
        }
      }
      check(std::fabs(radii().first - 6) < 1e-6 && std::fabs(radii().second - 6) < 1e-6,
            "changing that one dimension changes both corners (" + num(radii().first) + ", " + num(radii().second) + ")");
      bool meets = arcs.size() == 2;
      for (auto a : arcs) {
        double cx = 0, cy = 0, r = 0;
        sk->circleOf(a, cx, cy, r);
        // A round off a level edge starts straight below its centre.
        meets = meets && std::fabs(cy - (lo + 6)) < 1e-6 && (std::fabs(cx - left) < 1e-6 || std::fabs(cx - right) < 1e-6);
      }
      check(meets, "and the edge between them still runs from one round to the other (" + num(left) + " to " + num(right) + ")");
      w.discardSketch(); pump(5);
    }

    // --- a corner undone in the Round window stays undone ----------------------
    {
      auto* sk = open(120, 30, 15);
      w.setSketchTool(SketchTool::Rectangle2Point);
      mouse.click(P(10, 5)); mouse.click(P(50, 25));
      esc();
      w.setSketchTool(SketchTool::SketchFillet);
      mouse.click(P(14, 5)); mouse.click(P(10, 9));          // bottom left, 4
      ss.undo(); pump(10);                                   // ... and not wanted after all
      mouse.click(P(44, 5)); mouse.click(P(50, 11));         // bottom right, clicked for 6
      mouse.key(Qt::Key_Return);
      esc();
      double cx = 0, cy = 0, r = 0;
      for (const auto& e : sk->entities()) if (e.type == GeomType::Arc) sk->circleOf(e.id, cx, cy, r);
      check(countOf(*sk, GeomType::Arc) == 1 && tally(sk, ConstraintType::Radius) == 1 && tally(sk, ConstraintType::Equal) == 0 &&
            std::fabs(r - 6) < 1e-6 && cx > 30,
            "a corner undone in the Round window stays undone, and the next one is rounded as clicked with the radius on it (r " + num(r) + ")");
      w.discardSketch(); pump(5);
    }

    // --- an offset keeps its distance, as one dimension ------------------------
    {
      auto* sk = open(160, 30, 15);
      plate(0, 0, 60, 30);
      w.setSketchTool(SketchTool::SketchFillet);
      mouse.click(P(55, 30)); mouse.click(P(60, 25));        // the top right corner, rounded 5
      mouse.key(Qt::Key_Return);
      esc();
      const int dof0 = ss.diagnosis().dof;
      const int curves0 = int(sk->entities().size()), joins0 = tally(sk, ConstraintType::Coincident);
      vp.repaint(); pump(10);
      const int dims0 = vp.painter().stats().dimensions;
      ss.selectAll();
      w.setSketchTool(SketchTool::Offset);                   // its window, at 2 mm
      pump(20);
      mouse.key(Qt::Key_Return);
      esc();
      const fc::sketch::Constraint* off = nullptr;
      for (const auto& c : sk->constraints()) if (c.type == ConstraintType::Offset) off = &c;
      const fc::sketch::ConstraintId offId = off ? off->id : 0;
      check(int(sk->entities().size()) == curves0 + 5 && tally(sk, ConstraintType::Offset) == 1 && off &&
            off->operands.size() == 10 && std::fabs(off->value - 2) < 1e-9 && off->isDimension(),
            "offsetting the outline makes five curves and ONE offset that holds all five to their originals (" +
            std::to_string(off ? off->operands.size() / 2 : 0) + " pairs)");
      const auto d = ss.diagnosis();
      check(d.status == fc::sketch::SolveStatus::Ok && d.dependencyGroups.empty() && d.dof == dof0,
            "the copy is exactly as constrained as what it was offset from: nothing loose, nothing said twice (" +
            std::to_string(dof0) + " -> " + std::to_string(d.dof) + " DOF, " + std::to_string(d.dependencyGroups.size()) + " dependent groups)");
      check(tally(sk, ConstraintType::Coincident) == joins0 + 3,
            "its three sharp corners are joined; where a line runs into the rounded corner nothing needs to be (" +
            std::to_string(tally(sk, ConstraintType::Coincident) - joins0) + " joins)");
      vp.repaint(); pump(10);
      check(vp.painter().stats().dimensions == dims0 + 1, "it shows as one dimension on the drawing (" +
            std::to_string(vp.painter().stats().dimensions - dims0) + " more)");
      // The copy of the bottom edge, and of the rounded corner.
      fc::sketch::EntityId lowCopy = 0, arcCopy = 0;
      if (off)
        for (std::size_t i = 0; i + 1 < off->operands.size(); i += 2) {
          double x1, y1, x2, y2;
          if (sk->lineOf(off->operands[i], x1, y1, x2, y2) && std::fabs(y1) < 1e-6 && std::fabs(y2) < 1e-6) lowCopy = off->operands[i + 1];
          if (sk->entity(off->operands[i])->type == GeomType::Arc) arcCopy = off->operands[i + 1];
        }
      auto where = [&] {
        std::pair<double, double> out{0, 0};
        double x1, y1, x2, y2, cx, cy;
        if (lowCopy && sk->lineOf(lowCopy, x1, y1, x2, y2)) out.first = std::fabs(y1);
        if (arcCopy) sk->circleOf(arcCopy, cx, cy, out.second);
        return out;
      };
      check(lowCopy && arcCopy && std::fabs(where().first - 2) < 1e-6 && std::fabs(std::fabs(where().second - 5) - 2) < 1e-6,
            "the copies are 2 from their originals (" + num(where().first) + ", arc " + num(where().second) + ")");
      if (offId) {
        ss.editDimension(offId);
        if (ss.values().isOpen()) { ss.values().field(0)->typeText("4"); ss.values().pressEnter(); }
        pump(10);
      }
      check(std::fabs(where().first - 4) < 1e-6 && std::fabs(std::fabs(where().second - 5) - 4) < 1e-6 &&
            ss.diagnosis().status == fc::sketch::SolveStatus::Ok,
            "changing the one dimension moves the whole offset (" + num(where().first) + ", arc " + num(where().second) + ")");
      // Deleted, the copies are let go -- and joined where they met, so they do not fall apart.
      if (offId) { ss.selectConstraint(offId); ss.deleteSelection(); pump(10); }
      check(tally(sk, ConstraintType::Offset) == 0 && tally(sk, ConstraintType::Coincident) == joins0 + 5 &&
            int(sk->entities().size()) == curves0 + 5 && ss.diagnosis().status == fc::sketch::SolveStatus::Ok,
            "deleting the dimension lets the copies go, joined end to end all the way round (" +
            std::to_string(tally(sk, ConstraintType::Coincident) - joins0) + " joins)");
      ss.undo(); pump(10);
      check(tally(sk, ConstraintType::Offset) == 1 && tally(sk, ConstraintType::Coincident) == joins0 + 3,
            "and Undo brings the offset back as it was");
      w.discardSketch(); pump(5);
    }

    // --- a copy can still be trimmed: the end that is cut is let go of --------
    {
      auto* sk = open(120, 20, 0);
      const auto src = sk->addLine(0, 0, 40, 0);
      sk->addLine(30, -10, 30, 10);                          // something to trim against
      vp.repaint(); pump(10);
      ss.clearSelection();
      ss.selectEntity(src);
      w.setSketchTool(SketchTool::Offset);
      pump(20);
      mouse.key(Qt::Key_Return);
      esc();
      fc::sketch::EntityId copy = 0;
      for (const auto& c : sk->constraints())
        if (c.type == ConstraintType::Offset && c.operands.size() == 2) copy = c.operands[1];
      double x1 = 0, y1 = 0, x2 = 0, y2 = 0;
      const bool made = copy && sk->lineOf(copy, x1, y1, x2, y2);
      check(made && std::fabs(std::fabs(y1) - 2) < 1e-6 && std::fabs(std::max(x1, x2) - 40) < 1e-6 && ss.diagnosis().dof == 8,
            "a line offset by itself: a copy as long as it and 2 away, with no freedom of its own (" +
            std::to_string(ss.diagnosis().dof) + " DOF: the two loose lines' eight)");
      w.setSketchTool(SketchTool::Trim);
      mouse.click(P(35, y1));
      esc();
      const bool still = copy && sk->lineOf(copy, x1, y1, x2, y2);
      check(still && std::fabs(std::max(x1, x2) - 30) < 1e-6 && tally(sk, ConstraintType::Offset) == 1 &&
            ss.diagnosis().status == fc::sketch::SolveStatus::Ok && ss.diagnosis().dependencyGroups.empty(),
            "the copy trims back to a line that crosses it and stays trimmed: the offset lets go of the end that was cut (" +
            num(std::max(x1, x2)) + ")");
      w.discardSketch(); pump(5);
    }
  }

  if (section("hollow: one body, before, while and after it is edited"))
  {
    w.newDesign(); pump(5);
    doc.transact("box", [&] { doc.addBox(40, 30, 20); });
    w.refreshAll(); vp.setStandardView(0); vp.fitAll(); pump(10);
    auto faceAt = [&](const gp_Pnt& c) {
      fc::ElementKey out;
      for (const auto& k : doc.body().keys()) {
        const fc::Resolved r = doc.body().resolve(k);
        if (k.kind != fc::Kind::Face || r.shapes.empty()) continue;
        GProp_GProps g; BRepGProp::SurfaceProperties(r.one(), g);
        if (g.CentreOfMass().Distance(c) < 1e-6) out = k;
      }
      return out;
    };
    auto solids = [&] { int n = 0; for (TopExp_Explorer e(doc.body().shape(), TopAbs_SOLID); e.More(); e.Next()) ++n; return n; };
    auto shells = [&] { int n = 0; for (TopExp_Explorer e(doc.body().shape(), TopAbs_SHELL); e.More(); e.Next()) ++n; return n; };
    const fc::ElementKey top = faceAt(gp_Pnt(20, 15, 20));
    const int shown = vp.displayedCount();          // the body, and whatever else the canvas always has up
    w.runCommand("modify.shell"); pump(10);
    panel.setPicks("faces", {top}); panel.setText("t", "2"); panel.flush(); pump(20);
    check(panel.running() && panel.previewOk() && vp.hasGhost() && !vp.ghostShowsChange(),
          "a hollow is previewed as the hollowed part alone: nothing is drawn in the cavity for what comes out of it");
    panel.accept(); pump(20);
    const std::size_t feats = doc.features().size();
    const double tub = 40 * 30 * 20 - 36 * 26 * 18;
    check(solids() == 1 && shells() == 1 && doc.bodies().size() == 1 && std::fabs(volumeOf(doc) - tub) < 1e-6,
          "hollowed with the top open: one body, one skin, walls 2 thick (" + std::to_string(solids()) + " solids, " +
          std::to_string(shells()) + " skins, " + std::to_string(doc.bodies().size()) + " bodies, " + num(volumeOf(doc)) + " mm3)");
    // Edited: the same one body, with nothing on show but the part as it will be.
    fc::FeatureId hollow = 0;
    for (const auto& f : doc.features()) if (f.kind == fc::FeatureKind::Shell) hollow = f.id;
    w.editFeature(hollow); pump(20);
    check(panel.running() && vp.hasGhost() && !vp.ghostShowsChange(),
          "editing the hollow shows the hollowed part alone, as making it did");
    check(vp.displayedCount() == shown + 1, "with one thing more on the canvas than before - the part as it will be - not two (" +
          std::to_string(vp.displayedCount() - shown) + " more)");
    panel.setText("t", "3"); panel.flush(); pump(20);
    panel.accept(); pump(20);
    const double tub3 = 40 * 30 * 20 - 34 * 24 * 17;
    check(doc.features().size() == feats && solids() == 1 && shells() == 1 && doc.bodies().size() == 1 && std::fabs(volumeOf(doc) - tub3) < 1e-6,
          "after the edit: still one feature, one body, one skin, walls 3 thick (" + std::to_string(solids()) + " solids, " +
          std::to_string(shells()) + " skins, " + std::to_string(doc.bodies().size()) + " bodies, " + num(volumeOf(doc)) + " mm3)");
    check(!vp.hasGhost() && vp.displayedCount() == shown, "and the canvas has on it what it had before: the one body (" +
          std::to_string(vp.displayedCount() - shown) + " more)");
    // A cut still shows what it takes: that is what is being decided there.
    // (A block through the tub's wall.)
    w.runCommand("solid.box"); pump(10);
    panel.setText("x", "-5"); panel.setText("y", "10"); panel.setText("z", "5");
    panel.setText("dx", "10"); panel.setText("dy", "10"); panel.setText("dz", "10");
    panel.setChoice("op", 2); panel.flush(); pump(20);
    check(panel.running() && vp.hasGhost() && vp.ghostShowsChange(), "a Cut still shows, see-through, what it will take");
    panel.cancel(); pump(10);
  }

  if (section("the solver's word: a rectangle held by its diagonal has a size to settle"))
  {
    auto open = [&](double size, double cx, double cy) {
      w.newDesign(); pump(5);
      ss.enter(SketchPlane()); pump(10);
      vp.orientTo(SketchPlane());
      vp.view()->SetSize(size);
      vp.view()->SetAt(cx, cy, 0);
      vp.repaint(); pump(10);
      return ss.sketch();
    };
    auto esc = [&] { mouse.key(Qt::Key_Escape); mouse.key(Qt::Key_Escape); pump(10); };
    for (int how = 0; how < 3; ++how) {
      auto* sk = open(160, 0, 0);
      // A rectangle off to one side, nothing dimensioned; a diagonal across it.
      w.setSketchTool(SketchTool::Rectangle2Point);
      mouse.click(P(-30, -20)); mouse.click(P(20, 12));
      esc();
      w.setSketchTool(SketchTool::Line);
      mouse.click(P(-30, -20)); mouse.click(P(20, 12));
      esc();
      const int before = ss.diagnosis().dof;
      // The diagonal tied to the origin, three ways a person might.
      const SketchTool tool = how == 0 ? SketchTool::ConCoincident : how == 1 ? SketchTool::ConMidpoint : SketchTool::ConCoincident;
      w.setSketchTool(tool);
      if (how == 2) { mouse.click(P(-30, -20)); mouse.click(P(0, 0)); }      // a corner of it, onto the origin
      else { mouse.click(P(-5, -4)); mouse.click(P(0, 0)); }                // its body, and the origin
      esc();
      vp.repaint(); pump(10);
      const auto d = ss.diagnosis();
      int lines = 0, settled = 0;
      for (const auto& e : sk->entities()) {
        if (e.type != GeomType::Line) continue;
        ++lines;
        settled += d.entityFullyConstrained(e.id);
      }
      const QString chip = w.sketchStateText();
      const char* what = how == 0 ? "the origin on its diagonal" : how == 1 ? "the origin at the middle of its diagonal" : "a corner on the origin";
      std::printf("      %s: %d -> %d DOF, %d of %d lines settled, status %d, the window says \"%s\"\n", what, before, d.dof, settled, lines,
                  int(d.status), chip.toUtf8().constData());
      check(lines == 5 && before == 4 && d.dof >= 2 && !d.fullyConstrained(),
            std::string("a rectangle with ") + what + " still has its size to settle (" + std::to_string(d.dof) + " DOF)");
      check(settled == 0, std::string("with ") + what + ", none of its lines is drawn as settled (" + std::to_string(settled) + " are)");
      check(!chip.contains("Fully", Qt::CaseInsensitive), std::string("and with ") + what + " the window does not say fully constrained");
      w.discardSketch(); pump(5);
    }
    // A size that is only being offered is not a dimension. Worked the way a
    // person does -- nothing cancelled between the steps -- a rectangle drawn
    // about the origin has its width and its height waiting in two boxes, and
    // read "Fully constrained" for as long as they waited.
    {
      auto* sk = open(160, 0, 0);
      w.setSketchTool(SketchTool::RectangleCenter);
      mouse.click(P(0, 0)); mouse.click(P(20, 20));
      vp.repaint(); pump(10);
      int settled = 0;
      for (const auto& e : sk->entities()) settled += e.type == GeomType::Line && ss.diagnosis().entityFullyConstrained(e.id);
      std::printf("      a rectangle about the origin, its sizes on offer: %d DOF, %d lines settled, the window says \"%s\"\n",
                  ss.diagnosis().dof, settled, w.sketchStateText().toUtf8().constData());
      check(ss.values().isOpen() && ss.values().count() == 2, "a rectangle drawn about the origin has its width and height on offer");
      check(ss.diagnosis().dof == 2 && settled == 0 && w.sketchStateText() == "2 free",
            "and with neither answered it has both still to settle: the window says 2 free, not fully constrained");
      // The diagonal, with its own length on offer.
      w.setSketchTool(SketchTool::Line);
      mouse.click(P(-20, -20)); mouse.click(P(20, 20));
      vp.repaint(); pump(10);
      check(ss.diagnosis().dof == 2 && w.sketchStateText() == "2 free",
            "a diagonal across it, its length on offer, takes nothing away (" + w.sketchStateText().toStdString() + ")");
      w.setSketchTool(SketchTool::ConMidpoint);
      mouse.click(P(10, 10)); mouse.click(P(0, 0));
      esc();
      vp.repaint(); pump(10);
      settled = 0;
      for (const auto& e : sk->entities()) settled += e.type == GeomType::Line && ss.diagnosis().entityFullyConstrained(e.id);
      int sizes = 0;
      for (const auto& c : sk->constraints())
        sizes += c.isDimension() && c.type != ConstraintType::CoordinateX && c.type != ConstraintType::CoordinateY;
      check(ss.diagnosis().dof == 2 && settled == 0 && w.sketchStateText() == "2 free" && sizes == 0,
            "tied to the origin by the middle of its diagonal it is still 2 free, with no size left on it by the offers (" +
            w.sketchStateText().toStdString() + ", " + std::to_string(settled) + " lines settled, " + std::to_string(sizes) + " sizes)");
      w.discardSketch(); pump(5);
    }
    {
      // An answered offer is a dimension; the one left alone goes.
      auto* sk = open(160, 0, 0);
      w.setSketchTool(SketchTool::Rectangle2Point);
      mouse.click(P(-30, -20)); mouse.click(P(20, 12));
      vp.repaint(); pump(10);
      check(ss.diagnosis().dof == 4 && w.sketchStateText() == "4 free", "a rectangle with its sizes on offer is 4 free (" +
            w.sketchStateText().toStdString() + ")");
      mouse.key(Qt::Key_6, "6"); mouse.key(Qt::Key_0, "0");
      pump(10);
      double x1, y1, x2, y2;
      sk->lineOf(sk->entities()[0].id, x1, y1, x2, y2);
      check(std::fabs(std::hypot(x2 - x1, y2 - y1) - 60) < 1e-6 && ss.diagnosis().dof == 3,
            "typing a width makes it that wide as it is typed, and one less free (" + std::to_string(ss.diagnosis().dof) + " DOF)");
      ss.values().pressEnter(); pump(20);
      int driving = 0, dims = 0;
      for (const auto& c : sk->constraints()) if (c.isDimension()) { ++dims; driving += c.driving; }
      sk->lineOf(sk->entities()[0].id, x1, y1, x2, y2);
      check(!ss.values().isOpen() && dims == 1 && driving == 1 && std::fabs(std::hypot(x2 - x1, y2 - y1) - 60) < 1e-6 &&
            ss.diagnosis().dof == 3 && w.sketchStateText() == "3 free",
            "Enter keeps the width as a dimension and lets the unanswered height go: 3 free (" + std::to_string(dims) + " dimensions, " +
            w.sketchStateText().toStdString() + ")");
      w.discardSketch(); pump(5);
    }
    {
      // Tied to the origin from a selection: the diagonal, and Shift-click on
      // the origin it runs through. There it is the origin that is taken.
      auto* sk = open(160, 0, 0);
      w.setSketchTool(SketchTool::Rectangle2Point);
      mouse.click(P(-30, -16)); mouse.click(P(30, 16));
      esc();
      w.setSketchTool(SketchTool::Line);
      mouse.click(P(-30, -16)); mouse.click(P(30, 16));
      esc();
      w.setSketchTool(SketchTool::Select);
      vp.repaint(); pump(10);
      mouse.click(P(15, 8)); mouse.click(P(0, 0), Qt::ShiftModifier);
      check(ss.selection().size() == 2 && ss.isOrigin(ss.selection().back()),
            "Shift-click on the origin, where a selected line runs through it, adds the origin (" + std::to_string(ss.selection().size()) + " selected)");
      const std::size_t had = sk->constraints().size();
      ss.constraintButton(SketchTool::ConMidpoint); pump(10);
      check(sk->constraints().size() == had + 1 && sk->constraints().back().type == ConstraintType::Midpoint,
            "and Midpoint then ties the line to it");
      check(ss.diagnosis().dof == 2 && w.sketchStateText() == "2 free", "which leaves the rectangle its two sizes to settle (" +
            w.sketchStateText().toStdString() + ")");
      w.discardSketch(); pump(5);
    }
  }

  if (section("constraining: the ring, what can be picked, what is in the way"))
  {
    auto open = [&] {
      w.newDesign(); pump(5);
      ss.enter(SketchPlane()); pump(10);
      vp.orientTo(SketchPlane());
      vp.view()->SetSize(200);
      vp.view()->SetAt(0, 0, 0);
      vp.repaint(); pump(10);
      return ss.sketch();
    };
    auto count = [&](ConstraintType t) {
      int n = 0;
      for (const auto& c : ss.sketch()->constraints()) n += c.type == t;
      return n;
    };
    Radial& ring = *w.radial();
    auto ringMouse = [&](QEvent::Type type, QPointF at, Qt::MouseButton b) {
      QMouseEvent e(type, at, ring.mapToGlobal(at), b, type == QEvent::MouseButtonPress ? b : Qt::NoButton, Qt::NoModifier);
      QApplication::sendEvent(&ring, &e);
      pump(2);
    };
    auto pickFromRing = [&](const char* name) {
      w.action("Constraints")->trigger(); pump(5);
      for (int i = 0; i < ring.items().size(); ++i)
        if (ring.items()[i].action->objectName() == name) {
          const QPointF c = ring.boxOf(i).center();
          ringMouse(QEvent::MouseMove, c, Qt::NoButton);
          ringMouse(QEvent::MouseButtonPress, c, Qt::LeftButton);
          ringMouse(QEvent::MouseButtonRelease, c, Qt::LeftButton);
          return true;
        }
      return false;
    };
    {
      // In the middle of drawing: the ring, two picks, and the line tool again.
      auto* sk = open();
      const auto a = sk->addLine(-60, -20, -20, -8), b = sk->addLine(-60, 10, -20, 30);
      w.setSketchTool(SketchTool::Line);
      w.action("Constraints")->trigger(); pump(5);
      bool inside = ring.isVisible() && ring.items().size() == 11, apart = true;
      for (int i = 0; i < ring.items().size(); ++i) {
        inside = inside && vp.rect().contains(ring.boxOf(i).toRect());
        for (int j = 0; j < i; ++j) apart = apart && !ring.boxOf(i).intersects(ring.boxOf(j));
      }
      check(inside && apart, "the key opens a ring of all eleven constraints, all on the canvas and none over another");
      bool aimed = true;
      for (int i = 0; i < ring.items().size(); ++i) {
        ringMouse(QEvent::MouseMove, ring.boxOf(i).center(), Qt::NoButton);
        aimed = aimed && ring.pointed() == i;
      }
      check(aimed, "pointing at each one points at that one");
      ring.cancel(); pump(5);
      check(!ring.isVisible() && ss.tool() == SketchTool::Line, "closed again, nothing has changed");
      pickFromRing("Parallel");
      check(!ring.isVisible() && ss.tool() == SketchTool::ConParallel, "choosing Parallel from it makes that the tool");
      mouse.click(P(-40, -14)); mouse.click(P(-40, 20)); pump(10);
      double x1, y1, x2, y2, u1, v1, u2, v2;
      sk->lineOf(a, x1, y1, x2, y2); sk->lineOf(b, u1, v1, u2, v2);
      check(count(ConstraintType::Parallel) == 1 && std::fabs((x2 - x1) * (v2 - v1) - (y2 - y1) * (u2 - u1)) < 1e-6,
            "two clicks make the lines parallel");
      check(ss.tool() == SketchTool::ConParallel, "and Parallel is still the tool");
      const auto c = sk->addLine(20, -30, 60, -10);
      mouse.click(P(-40, 20)); mouse.click(P(40, -20)); pump(10);
      check(count(ConstraintType::Parallel) == 2 && ss.tool() == SketchTool::ConParallel, "so the next two clicks do it again");
      (void)c;
      mouse.key(Qt::Key_Escape); pump(5);
      const bool line = ss.tool() == SketchTool::Line;
      mouse.key(Qt::Key_Escape); pump(5);
      check(line && ss.tool() == SketchTool::Select, "Escape goes back to the line tool, and again to none");
      w.setSketchTool(SketchTool::Line);
      w.action("Constraints")->trigger(); pump(5);
      QKeyEvent up(QEvent::KeyRelease, Qt::Key_Q, Qt::NoModifier);
      QApplication::sendEvent(&ring, &up); pump(5);
      check(ring.isVisible(), "a tap of the key leaves the ring open");
      ringMouse(QEvent::MouseMove, ring.boxOf(3).center(), Qt::NoButton);
      QKeyEvent up2(QEvent::KeyRelease, Qt::Key_Q, Qt::NoModifier);
      QApplication::sendEvent(&ring, &up2); pump(5);
      check(!ring.isVisible() && ss.tool() == SketchTool::ConEqual, "letting the key go over one takes it");
      mouse.key(Qt::Key_Escape); pump(5);
      check(ss.tool() == SketchTool::Line, "Escape goes back to the line tool");
      w.discardSketch(); pump(5);
    }
    {
      // Only what it can take.
      auto* sk = open();
      sk->addLine(-60, 0, -20, 12);
      sk->addCircle(30, 0, 15);
      w.setSketchTool(SketchTool::Select);
      w.action("Parallel")->trigger(); pump(5);
      mouse.click(P(45, 0));
      check(ss.selection().empty(), "Parallel does not pick a circle");
      mouse.click(P(-60, 0));
      check(ss.selection().size() == 1 && ss.pointSelection().empty(), "clicked at its end, a line is picked and not the point");
      w.discardSketch(); pump(5);
      // One thing selected is the first of two.
      sk = open();
      const auto a = sk->addLine(-60, -20, -20, -8);
      sk->addLine(-60, 10, -20, 30);
      w.setSketchTool(SketchTool::Select);
      ss.selectEntity(a);
      w.action("Equal")->trigger(); pump(5);
      mouse.click(P(-40, 20)); pump(5);
      check(count(ConstraintType::Equal) == 1, "with one line selected, Equal asks only for the other");
      w.discardSketch(); pump(5);
    }
    {
      // Refused: nothing left behind, no empty undo step, and Replace.
      auto* sk = open();
      const auto a = sk->addLine(-60, 0, -20, 0), b = sk->addLine(0, -30, 0, 30);
      sk->constrain(ConstraintType::Horizontal, {a});
      sk->constrain(ConstraintType::Vertical, {b});
      sk->solve();
      w.setSketchTool(SketchTool::Select);
      const std::size_t had = sk->constraints().size();
      ss.selectEntity(a); ss.toggleSelect(b);
      const bool took = ss.applyConstraintTool(SketchTool::ConCollinear);
      check(!took && sk->constraints().size() == had, "Collinear refused leaves none of itself behind (" +
            std::to_string(sk->constraints().size() - had) + " more)");
      check(!ss.canUndo(), "and no undo step");
      vp.repaint(); pump(10);
      check(ss.conflict().on() && vp.painter().stats().blamed > 0, "what is in the way is marked on the sketch");
      const auto offers = w.constrainPill()->actions();
      check(w.constrainPill()->isVisibleTo(&vp) && int(offers.size()) == int(ss.conflict().blame.size()) &&
            !offers.isEmpty() && offers.front()->text().startsWith("Replace "), "with a Replace for each (" +
            (offers.isEmpty() ? std::string("none") : offers.front()->text().toStdString()) + ")");
      mouse.key(Qt::Key_Escape); pump(5);
      check(!ss.conflict().on() && ss.selection().size() == 2, "Escape lets it go and keeps the selection");
      const bool square = ss.applyConstraintTool(SketchTool::ConParallel);
      const auto give = ss.conflict().on() ? ss.conflict().blame.front() : 0;
      if (give) ss.replaceConflict(give);
      pump(5);
      double x1, y1, x2, y2, u1, v1, u2, v2;
      sk->lineOf(a, x1, y1, x2, y2); sk->lineOf(b, u1, v1, u2, v2);
      check(!square && give && count(ConstraintType::Parallel) == 1 && sk->constraints().size() == had &&
            std::fabs((x2 - x1) * (v2 - v1) - (y2 - y1) * (u2 - u1)) < 1e-6 && std::fabs(std::hypot(x2 - x1, y2 - y1) - 40) < 1e-3 &&
            std::fabs(std::hypot(u2 - u1, v2 - v1) - 60) < 1e-3, "Replace gives up one and makes the lines parallel, each as long as it was");
      ss.undo(); pump(5);
      check(count(ConstraintType::Parallel) == 0 && sk->constraints().size() == had && !ss.canUndo(), "in one undo step");
      w.discardSketch(); pump(5);
    }
    {
      // Before the click: what it will add. And the click adds just that.
      auto* sk = open();
      w.setSketchTool(SketchTool::Line);
      mouse.click(P(-40, -20)); mouse.click(P(0, 0));
      mouse.move(P(-20.4, 40)); vp.repaint(); pump(5);
      auto offered = [&](ConstraintType t) {
        for (const auto& h : ss.hints()) if (h.type == int(t)) return true;
        return false;
      };
      // (The picture follows when the machine has time for it.)
      for (int i = 0; i < 40 && vp.painter().stats().hints != int(ss.hints().size()); ++i) { vp.update(); pump(25); }
      check(offered(ConstraintType::Perpendicular) && offered(ConstraintType::Coincident) && vp.painter().stats().hints == int(ss.hints().size()),
            "square to the last line, the cursor says so before the click (" + std::to_string(ss.hints().size()) + " offered, " +
            std::to_string(vp.painter().stats().hints) + " drawn)");
      // (The length on offer beside the line just drawn is not a constraint, and goes at the next click.)
      auto held = [&] { std::size_t n = 0; for (const auto& c : sk->constraints()) n += !c.isDimension() || c.type == ConstraintType::CoordinateX || c.type == ConstraintType::CoordinateY; return n; };
      const std::size_t before = held(), said = ss.hints().size();
      ss.pointerMoved(-20.4, 40, true);
      check(ss.hints().empty(), "with Ctrl held it offers nothing");
      mouse.move(P(-20.4, 40));
      mouse.click(P(-20.4, 40)); pump(5);
      check(count(ConstraintType::Perpendicular) == 1 && held() == before + said,
            "and the click adds what was shown (" + std::to_string(held()) + " now, " + std::to_string(before) +
            " before, " + std::to_string(said) + " shown)");
      mouse.move(P(-60, 20.3)); pump(5);
      check(offered(ConstraintType::Parallel) || offered(ConstraintType::Perpendicular), "and so on round the shape");
      w.discardSketch(); pump(5);
      // Smoothly off the end of an arc.
      sk = open();
      sk->addArc(0, 0, 20, -M_PI / 2, M_PI / 6);
      const double ex = 20 * std::cos(M_PI / 6), ey = 20 * std::sin(M_PI / 6);
      w.setSketchTool(SketchTool::Line);
      mouse.click(P(ex, ey));
      mouse.move(P(ex - 20, ey + 20 * std::sqrt(3.0) + 0.3)); pump(5);
      check(offered(ConstraintType::Tangent), "running on from an arc, tangent");
      mouse.click(P(ex - 20, ey + 20 * std::sqrt(3.0) + 0.3)); pump(5);
      check(count(ConstraintType::Tangent) == 1, "which the click makes");
      w.discardSketch(); pump(5);
    }
    {
      // What is on a curve, and taking it off.
      auto* sk = open();
      const auto a = sk->addLine(-60, -20, -20, -8), b = sk->addLine(-60, 10, -20, 30);
      w.setSketchTool(SketchTool::Select);
      ss.selectEntity(a); ss.toggleSelect(b);
      ss.applyConstraintTool(SketchTool::ConParallel);
      ss.selectEntity(a);
      ss.applyConstraintTool(SketchTool::ConFix);
      ss.selectEntity(a); pump(10);
      GuardCard& card = *w.constraintCard();
      check(card.isVisibleTo(&vp) && card.rowCount() == 2, "a line selected lists its constraints: a Parallel and a Fix (" +
            std::to_string(card.rowCount()) + ": " + card.rowText(0).toStdString() + ", " + card.rowText(1).toStdString() + ")");
      const int fix = card.rowText(0).startsWith("Fix") ? 0 : 1;
      emit card.removed(fix); pump(10);
      check(count(ConstraintType::CoordinateX) == 0 && count(ConstraintType::CoordinateY) == 0 && card.rowCount() == 1,
            "the x beside Fix takes all of it away");
      ss.clearSelection(); pump(10);
      check(!card.isVisibleTo(&vp), "with nothing selected there is no list");
      w.discardSketch(); pump(5);
    }
  }

  if (section("a thread: one face along the helix, not one a turn"))
  {
    auto threaded = [&](double height) {
      w.newDesign(); pump(5);
      doc.transact("rod", [&] { doc.addCylinder(0, 0, 0, 5, height); });
      fc::ElementKey wall;
      for (TopExp_Explorer f(doc.body().shape(), TopAbs_FACE); f.More(); f.Next())
        if (BRepAdaptor_Surface(TopoDS::Face(f.Current())).GetType() == GeomAbs_Cylinder) doc.body().keyOf(f.Current(), wall);
      const auto rep = doc.transact("thread", [&] { doc.addThread(wall, 1.5, 0, true, true, "M10x1.5"); });
      w.refreshAll(); pump(10);
      return rep.ok;
    };
    // The thread's own faces: the two flanks of the groove and the land left
    // between its turns. (The rod's ends are flat; nothing else is curved.)
    auto ofThread = [&] {
      std::vector<TopoDS_Shape> out;
      for (TopExp_Explorer f(doc.body().shape(), TopAbs_FACE); f.More(); f.Next())
        if (BRepAdaptor_Surface(TopoDS::Face(f.Current())).GetType() == GeomAbs_BSplineSurface) out.push_back(f.Current());
      return out;
    };
    const bool ten = threaded(15);
    std::size_t faces = ofThread().size();
    check(ten && faces == 3, "ten turns of thread are three faces: each flank one, and the crest (" + std::to_string(faces) + ")");
    // A long thread is made in a few stretches -- the kernel cannot be trusted
    // with one face wound through dozens of turns -- joined so that nothing is
    // drawn between them, and lit as one.
    const bool forty = threaded(60);
    const auto long40 = ofThread();
    faces = long40.size();
    const int stretches = int(faces / 3);
    check(forty && faces % 3 == 0 && stretches >= 2 && stretches <= 5,
          "forty turns are the same three, each in a few stretches and not in forty (" + std::to_string(faces) + " faces)");
    fc::ElementKey one;
    const bool named = !long40.empty() && doc.body().keyOf(long40.front(), one);
    vp.setSelection({one});
    vp.repaint(); pump(10);
    const int lit = vp.litFaceCount();
    check(named && lit == stretches, "selecting one stretch lights that face the whole length of the thread (" +
          std::to_string(lit) + " of " + std::to_string(stretches) + " stretches)");
    vp.clearSelection(); pump(5);
  }

  if (section("Project: the body as it is seen from the sketch"))
  {
    w.newDesign(); pump(5);
    // A circle on the ground, extruded: a cylinder 20 across and 30 tall.
    fc::FeatureId base = 0;
    doc.transact("circle", [&] {
      base = doc.addSketch();
      auto& s2 = *doc.sketchOf(base);
      const auto c = s2.addCircle(0, 0, 10);
      s2.constrain(ConstraintType::CoordinateX, {c}, {2}, 0);
      s2.constrain(ConstraintType::CoordinateY, {c}, {2}, 0);
      s2.constrain(ConstraintType::Diameter, {c}, {0}, 20);
    });
    doc.transact("extrude", [&] { doc.addPad(base, 30, 0); });
    w.refreshAll(); pump(5);
    auto count = [&](GeomType t) { return ss.sketch() ? countOf(*ss.sketch(), t) : -1; };
    auto rounds = [&] { return count(GeomType::Circle) + count(GeomType::Arc) + count(GeomType::Ellipse) + count(GeomType::BSpline); };
    // The size of what a sketch holds, across and up.
    auto extent = [&](const fc::sketch::Sketch* sk2) {
      double x0 = 1e300, y0 = 1e300, x1 = -1e300, y1 = -1e300;
      if (sk2)
        for (const auto& e : sk2->entities()) {
          double a, b, c, d;
          if (e.type != GeomType::Line || !sk2->lineOf(e.id, a, b, c, d)) continue;
          x0 = std::min({x0, a, c}); x1 = std::max({x1, a, c});
          y0 = std::min({y0, b, d}); y1 = std::max({y1, b, d});
        }
      return std::pair<double, double>(x1 - x0, y1 - y0);
    };

    // A sketch standing on the plane through the cylinder's axis, and Project.
    ss.enter(SketchPlane::XZ()); pump(20);
    w.action("Project")->trigger(); pump(20);
    const int offered = count(GeomType::Line), roundsOffered = rounds();
    check(offered == 4 && roundsOffered == 0,
          "a cylinder seen from beside it: Project offers four lines, and not a circle among them (" +
          std::to_string(offered) + " lines, " + std::to_string(roundsOffered) + " round)");
    mouse.key(Qt::Key_Return); pump(20);                       // OK: keep what is on offer
    const auto size = extent(ss.sketch());
    int linked = 0, guides = 0;
    if (ss.sketch())
      for (const auto& e : ss.sketch()->entities()) {
        linked += !e.projected.empty() && e.projected != "ext";
        guides += e.construction;
      }
    check(count(GeomType::Line) == 4 && rounds() == 0 && std::fabs(size.first - 20) < 1e-6 && std::fabs(size.second - 30) < 1e-6,
          "kept, they are the rectangle the cylinder is from there: 20 across and 30 tall (" + num(size.first) + " by " + num(size.second) + ")");
    check(linked == 4 && guides == 4, "all four are guide lines linked to the model - its two sides to the face they are the outline of");
    const fc::FeatureId sideSketch = ss.sketchFeature();
    w.finishSketch(); pump(10);
    // The circle made wider: the rectangle in the other sketch follows it.
    doc.transact("wider", [&] {
      auto* s2 = doc.sketchOf(base);
      for (const auto& c : s2->constraints()) if (c.type == ConstraintType::Diameter) { s2->setValue(c.id, 30); break; }
    });
    w.refreshAll(); pump(10);
    const auto wider = extent(doc.sketchOf(sideSketch));
    check(std::fabs(wider.first - 30) < 1e-6 && std::fabs(wider.second - 30) < 1e-6,
          "the circle made 30 across: the projected rectangle is 30 across too (" + num(wider.first) + " by " + num(wider.second) + ")");

    // From above, the same cylinder is one circle.
    ss.enter(SketchPlane::XY()); pump(20);
    w.action("Project")->trigger(); pump(20);
    check(count(GeomType::Circle) == 1 && count(GeomType::Line) == 0 && count(GeomType::Arc) + count(GeomType::Ellipse) + count(GeomType::BSpline) == 0,
          "seen from above it is one circle (" + std::to_string(count(GeomType::Circle)) + " circles, " + std::to_string(count(GeomType::Line)) + " lines)");
    mouse.key(Qt::Key_Escape); pump(10);                        // Cancel: nothing kept
    check(ss.sketch() && ss.sketch()->entities().empty(), "and Cancel leaves the sketch as it was");
    w.discardSketch(); pump(5);
  }

  if (section("light and dark, changed while the app runs"))
  {
    if (ss.active()) w.discardSketch();
    CommandPanel& cp = *w.panel();
    if (cp.running()) cp.cancel();
    w.closeAppearance();
    w.closeInspect();
    w.newDesign(); pump(5);
    doc.transact("box", [&] { doc.addBoxAt(0, 0, 0, 40, 30, 20, 0); });
    w.applyPrefs();                              // the canvas as the preferences have it: cube, grid, ground
    w.refreshAll(); vp.setStandardView(0); vp.fitAll(); vp.repaint(); pump(10);
    vp.clearSelection();
    // What is on screen and what is saved are two things: FACECAD_DARK=1
    // starts a run dark whatever the preference says. Both are put back at the
    // end. (The file written is the self-test's own: main() points
    // FACECAD_PREFS at a scratch file before anything is loaded.)
    const bool wasDark = w.darkMode();
    const bool prefWas = prefs().darkMode;
    auto saved = [] { Preferences onDisk; onDisk.load(); return onDisk.darkMode; };
    QAction* entry = w.action("Dark Mode");
    check(entry && entry->isCheckable() && entry->isChecked() == wasDark,
          "Settings has a Dark Mode entry, ticked when the app is dark");
    w.setDarkMode(false); pump(20);              // from light, whatever the run started in

    QWidget* dock = w.findChild<QWidget*>("dock");
    QWidget* strip = w.findChild<QWidget*>("topStrip");
    QWidget* line = w.findChild<QWidget*>("statusLine");
    check(dock && strip && line, "the tool bar's card, the top strip and the status line are there to look at");
    struct Look {
      QString dock, strip, line, panel, browser, madeCard, madeField;
      QImage  icon, bar, timeline;
      QColor  ground, ink;
      Viewport::SceneLook scene;                 // what the 3-D scene holds, read back from it
    };
    auto look = [&] {
      Look l;
      vp.repaint(); pump(20);
      if (dock) l.dock = dock->styleSheet();
      if (strip) l.strip = strip->styleSheet();
      if (line) l.line = line->styleSheet();
      l.panel = cp.styleSheet();
      l.browser = w.browser()->styleSheet();
      { AppearancePanel made(&vp, &vp); l.madeCard = made.styleSheet(); }    // a card made this moment
      { ValueField made; l.madeField = made.styleSheet(); }                  // and a value field
      l.icon = w.action("Fit")->icon().pixmap(32, 32).toImage();
      l.bar = w.rightBar()->grab().toImage();
      l.timeline = w.timeline()->grab().toImage();
      const QImage drawn = vp.frame();                                       // the canvas as it was just drawn
      if (!drawn.isNull()) l.ground = drawn.pixelColor(3, 3);                // its top left corner: only ground
      l.ink = w.browser()->palette().color(QPalette::WindowText);
      l.scene = vp.sceneLook();
      return l;
    };
    auto sameGrid = [](const Viewport::SceneLook& a, const Viewport::SceneLook& b) {
      return a.grid.isValid() && a.grid == b.grid && a.gridTenth == b.gridTenth;
    };
    // The ground grid is off unless asked for; these checks are about it, so
    // it is asked for here (earlier steps have reloaded the preferences).
    prefs().groundGrid = true;
    w.applyPrefs();
    const Look light = look();
    check(light.ground.isValid() && light.ground.lightness() > 190 && light.ink.lightness() < 90,
          "light: a pale canvas and dark ink (ground " + light.ground.name().toStdString() + ", ink " + light.ink.name().toStdString() + ")");
    check(light.scene.grid.isValid() && light.scene.cube.isValid() && light.scene.body.isValid() &&
          light.scene.gridDrawn && light.scene.cubeDrawn,
          "the scene holds a ground grid and a view cube, both on show, and a body (grid " + light.scene.grid.name().toStdString() +
          ", cube " + light.scene.cube.name().toStdString() + ", body " + light.scene.body.name().toStdString() + ")");

    // What has to come through a change of mode as it is: a look painted on
    // the body, something selected, and (below) a command with its preview up.
    fc::ElementKey face;
    for (const auto& k : doc.body().keys()) if (k.kind == fc::Kind::Face) { face = k; break; }
    const fc::FeatureId body = doc.bodies().empty() ? 0 : doc.bodies().front().id;
    w.paintAppearance(Appearance::from("#d64545"), {refs::body(body)}, false); pump(10);
    vp.setSelection({face}); pump(10);
    const int painted = vp.paintedCount();
    const std::vector<QColor> marked = vp.sceneLook().marks;
    check(painted == 1 && vp.selectionCount() == 1 && !marked.empty(), "a body painted red and a face selected and marked, to carry across");

    w.setDarkMode(true); pump(30);
    const Look dark = look();
    check(w.darkMode() && prefs().darkMode && entry && entry->isChecked(),
          "setDarkMode(true): the app is dark, the preference says so, and the Settings entry is ticked");
    check(saved(), "and it is saved, for the next start");
    check(dark.dock != light.dock && dark.strip != light.strip && dark.line != light.line,
          "the tool bar's card, the top strip and the status line were given new style sheets");
    check(dark.panel != light.panel && dark.browser != light.browser,
          "so were the command panel and the contents tree");
    check(dark.icon != light.icon, "an action's icon draws itself differently, with nobody handing it a new one");
    check(dark.bar != light.bar && dark.timeline != light.timeline, "the bar on the top strip and the timeline paint differently");
    check(dark.ground.isValid() && dark.ground.lightness() < 90 && dark.ink.lightness() > 190,
          "dark: a dark canvas and pale ink (ground " + dark.ground.name().toStdString() + ", ink " + dark.ink.name().toStdString() + ")");
    check(dark.scene.grid != light.scene.grid && dark.scene.gridTenth != light.scene.gridTenth &&
          dark.scene.cube != light.scene.cube && dark.scene.body != light.scene.body,
          "the scene was handed its ground grid, its view cube and the body's own colour again (grid " + dark.scene.grid.name().toStdString() +
          ", cube " + dark.scene.cube.name().toStdString() + ", body " + dark.scene.body.name().toStdString() + ")");
    check(dark.scene.gridDrawn && dark.scene.cubeDrawn, "with the grid and the cube still on show");
    check(vp.paintedCount() == painted && vp.selectionCount() == 1 && vp.isSelected(face),
          "the look painted on the body and the selection came through the change");
    check(dark.scene.marks.size() == marked.size() && dark.scene.marks != marked,
          "and what is selected is marked in the dark mode's colour");
    check(dark.madeCard != light.madeCard && dark.madeField != light.madeField,
          "a card and a value field made after the change come up dark");

    // The ground grid goes by the ground that is there, which is the mode's
    // own only while the background follows the theme.
    vp.setBackgroundStyle(2);
    check(sameGrid(vp.sceneLook(), light.scene), "dark mode, a ground chosen white: the grid is the one for a light ground");
    vp.setBackgroundStyle(0);
    check(sameGrid(vp.sceneLook(), dark.scene), "and on the theme's own ground again, the one for a dark ground");

    vp.clearSelection();
    w.openAppearance(); pump(20);
    check(w.appearancePanel() && w.appearancePanel()->styleSheet() == dark.madeCard,
          "and the window's own Appearance card, whenever it was made, looks the same as one made now");
    w.closeAppearance(); pump(10);
    w.runMeasure(); pump(10);
    QWidget* inspect = w.findChild<QWidget*>("inspect");
    const QString inspectDark = inspect ? inspect->styleSheet() : QString();
    w.closeInspect(); pump(10);

    // A command running, with its preview on the canvas: still running, still
    // previewed, and the preview in the new colours. The mode is changed over
    // a ground chosen dark, which keeps the dark ground's grid.
    w.runCommand("solid.box"); pump(20);
    cp.setText("x", "80");
    cp.setChoice("op", 0);
    cp.flush(); pump(10);
    const bool previewed = cp.running() && cp.previewOk() && vp.hasGhost();
    const double dxBefore = cp.args().number("dx");
    const QColor ghostDark = vp.sceneLook().ghost;
    vp.setBackgroundStyle(3);
    w.setDarkMode(false); pump(30);
    check(previewed && cp.running() && cp.previewOk() && vp.hasGhost() && cp.args().number("dx") == dxBefore,
          "a command that was running keeps running, with its values and its preview");
    check(ghostDark.isValid() && vp.sceneLook().ghost.isValid() && vp.sceneLook().ghost != ghostDark,
          "and its preview is put up again in the light mode's colour");
    check(sameGrid(vp.sceneLook(), dark.scene), "light mode, a ground chosen dark: the grid is still the one for a dark ground");
    vp.setBackgroundStyle(0);
    check(sameGrid(vp.sceneLook(), light.scene), "and on the theme's own ground, the one for a light ground");
    cp.cancel(); pump(10);

    // Construction hidden, the view cube switched off, and a command that
    // offers construction points to pick: what is on offer changes colour with
    // the mode like everything else, and the cube is not brought back.
    const bool datumsWere = vp.datumsVisible();
    vp.setDatumsVisible(false);
    vp.setViewCubeVisible(false);
    w.runCommand("construct.axis"); pump(20);
    const std::vector<QColor> offered = vp.sceneLook().offered;
    w.setDarkMode(true); pump(30);
    const std::vector<QColor> offeredDark = vp.sceneLook().offered;
    check(!offered.empty() && offeredDark.size() == offered.size() && offeredDark != offered,
          "with Construction hidden, the points a command offers still change colour with the mode");
    check(!vp.sceneLook().cubeDrawn, "a view cube that is switched off is not brought back by the change");
    cp.cancel(); pump(10);
    w.runCommand("construct.axis"); pump(20);
    check(vp.sceneLook().offered == offeredDark, "they are the colour they have when the command is started in this mode");
    cp.cancel(); pump(10);
    vp.setDatumsVisible(datumsWere);
    vp.setViewCubeVisible(true);
    check(vp.sceneLook().cubeDrawn, "and switched on again, the cube is there");

    // An open sketch stays open, and the ground grid that was put away for it
    // stays away.
    ss.enter(SketchPlane()); pump(20);
    const bool sketching = ss.active() && w.sketchBarShown();
    const bool gridAway = !vp.sceneLook().gridDrawn;
    if (entry) entry->trigger();                 // as a click on Settings > Dark Mode: dark to light
    pump(30);
    check(sketching && ss.active() && w.sketchBarShown() && !w.darkMode() && entry && !entry->isChecked(),
          "the Settings entry turns the mode over, with a sketch open and left open");
    check(gridAway && !vp.sceneLook().gridDrawn, "the ground grid, put away for the sketch, is not brought back by the change");
    if (entry) entry->trigger();                 // and light to dark
    pump(30);
    check(ss.active() && w.darkMode() && prefs().darkMode && saved() && entry && entry->isChecked(),
          "and over again: dark, ticked and saved");
    w.discardSketch(); pump(20);
    check(vp.sceneLook().gridDrawn, "the grid comes back with the model, when the sketch is closed");

    // Preferences. It is a dialog that waits for an answer, so what is done in
    // it is queued before it is opened and runs inside it: its "Dark mode" box
    // is looked at, clicked if `tick`, and the dialog is closed with OK or
    // Cancel. What was seen while it was open comes back.
    struct Seen {
      bool box = false;          // the dialog and its box were found
      bool tickedAtFirst = false;
      bool ticked = false, dark = false, entryTicked = false, paleInk = false, savedDark = false;   // after the click, still open
    };
    auto inPreferences = [&](bool tick, bool ok) {
      Seen seen;
      QMetaObject::invokeMethod(&w, [&] {
        QDialog* dlg = nullptr;
        for (QWidget* top : QApplication::topLevelWidgets())
          if (auto* d = qobject_cast<QDialog*>(top); d && d->isVisible() && d->windowTitle() == "Preferences") dlg = d;
        if (!dlg) {
          // Not found: whatever is waiting for an answer is closed, so that the
          // test fails on its checks and does not sit there for ever.
          if (QWidget* modal = QApplication::activeModalWidget()) modal->close();
          return;
        }
        QAbstractButton* box = nullptr;
        for (QAbstractButton* b : dlg->findChildren<QAbstractButton*>())
          if (b->text() == "Dark mode") box = b;
        if (box) {
          seen.box = true;
          seen.tickedAtFirst = box->isChecked();
          if (tick) { box->click(); pump(30); }
          seen.ticked = box->isChecked();
          seen.dark = w.darkMode();
          seen.entryTicked = entry && entry->isChecked();
          seen.paleInk = dlg->palette().color(QPalette::WindowText).lightness() > 190;
          seen.savedDark = saved();
        }
        if (ok) dlg->accept(); else dlg->reject();
      }, Qt::QueuedConnection);
      w.showPreferences();
      pump(20);
      return seen;
    };
    {
      // Dark, and saved as dark. A click and OK: light at once, saved by OK.
      const Seen s = inPreferences(true, true);
      check(s.box && s.tickedAtFirst, "Preferences opens with its Dark mode box ticked, the app being dark");
      check(!s.ticked && !s.dark && !s.entryTicked && !s.paleInk,
            "a click on it turns the whole app light at once: the open dialog and the Settings entry with it");
      check(s.savedDark, "nothing is saved while the dialog is open");
      check(!w.darkMode() && !prefs().darkMode && !saved() && entry && !entry->isChecked(), "OK keeps it: light on screen, and saved as light");
    }
    {
      // Light, saved as light. A click and Cancel: dark at once, and back.
      const Seen s = inPreferences(true, false);
      check(s.box && !s.tickedAtFirst && s.ticked && s.dark && s.entryTicked && s.paleInk && !s.savedDark,
            "opened light, a click turns the app dark at once, with nothing saved");
      check(!w.darkMode() && !prefs().darkMode && !saved() && entry && !entry->isChecked(),
            "Cancel puts the mode back as it was, and the preference stays as it was saved");
    }
    {
      // As FACECAD_DARK=1 leaves a session: dark on screen, the preference
      // saying light. OK with the box untouched must not write dark over it.
      w.setDarkMode(true); pump(20);
      prefs().darkMode = false;
      prefs().save();
      const Seen s = inPreferences(false, true);
      check(s.box && s.tickedAtFirst && s.dark, "a session dark over a preference that says light: the box shows what is on screen");
      check(w.darkMode() && !prefs().darkMode && !saved() && entry && entry->isChecked(),
            "OK with the box untouched leaves it dark on screen and does not save dark");
      // And a click and Cancel from there: light at once, then dark again as
      // the session was, the preference still light.
      const Seen t = inPreferences(true, false);
      check(t.box && t.tickedAtFirst && !t.ticked && !t.dark, "from there a click turns it light at once");
      check(w.darkMode() && !prefs().darkMode && !saved() && entry && entry->isChecked(),
            "and Cancel puts the dark session back, the preference still saying light");
    }
    w.setDarkMode(false); pump(30);

    const Look back = look();
    check(!w.darkMode() && !prefs().darkMode && !saved() && entry && !entry->isChecked(), "and back: light, saved as light, the entry not ticked");
    check(back.dock == light.dock && back.strip == light.strip && back.line == light.line &&
          back.panel == light.panel && back.browser == light.browser,
          "every style sheet is the light one it was");
    check(back.icon == light.icon && back.madeCard == light.madeCard && back.madeField == light.madeField,
          "the icon draws as it did, and what is made now is made light");
    check(back.ground.isValid() && back.ground.lightness() > 190 && back.ink.lightness() < 90, "the canvas is pale again and the ink dark");
    check(sameGrid(back.scene, light.scene) && back.scene.cube == light.scene.cube && back.scene.body == light.scene.body &&
          back.scene.gridDrawn && back.scene.cubeDrawn,
          "the scene holds the light grid, cube and body colour it began with, the grid and the cube on show");
    check(inspect && !inspectDark.isEmpty() && inspect->styleSheet() != inspectDark,
          "a card that was hidden while the mode changed changed with it");

    // As it was found: the mode on screen, the saved preference, and the
    // canvas as the preferences have it.
    w.setDarkMode(wasDark); pump(20);
    prefs().darkMode = prefWas;
    prefs().save();
    w.applyPrefs();
    check(w.darkMode() == wasDark && prefs().darkMode == prefWas, "the mode and the saved preference are put back as they were");
    vp.clearSelection();
  }

  if (section("sweep along the edges of a body, and round a face of it"))
  {
    // A box, and a profile on the plane of its left side where the top front
    // edge starts: 3 out from the front and 4 down.
    w.newDesign(); pump(5);
    fc::FeatureId box = 0, sk = 0;
    doc.transact("box", [&] { box = doc.addBox(40, 30, 20); });
    doc.transact("profile", [&] {
      sk = doc.addSketch();
      doc.setSketchPlane(sk, gp_Pnt(0, 0, 20), gp_Dir(1, 0, 0), gp_Dir(0, 1, 0));
      auto* s = doc.sketchOf(sk);
      s->addLine(-3, -4, 0, -4); s->addLine(0, -4, 0, 0); s->addLine(0, 0, -3, 0); s->addLine(-3, 0, -3, -4);
    });
    w.refreshAll();
    auto cellAt = [&](fc::Kind kind, const gp_Pnt& c) {
      for (const auto& k : doc.body().keys()) {
        const fc::Resolved r = doc.body().resolve(k);
        if (k.kind != kind || r.conf != fc::Confidence::Exact || r.shapes.empty()) continue;
        GProp_GProps g;
        if (kind == fc::Kind::Face) BRepGProp::SurfaceProperties(r.one(), g);
        else BRepGProp::LinearProperties(r.one(), g);
        if (g.CentreOfMass().Distance(c) < 1e-6) return k;
      }
      return fc::ElementKey();
    };
    // (Found before the command opens: its live preview changes the model.)
    const fc::ElementKey front = cellAt(fc::Kind::Edge, gp_Pnt(20, 0, 20)), right = cellAt(fc::Kind::Edge, gp_Pnt(40, 15, 20));
    const fc::ElementKey top = cellAt(fc::Kind::Face, gp_Pnt(20, 15, 20));
    const double kBox = 40.0 * 30 * 20;
    auto why = [&] { return panel.error().isEmpty() ? std::string() : ": " + panel.error().toStdString(); };

    w.runCommand("solid.sweep"); pump(5);
    panel.setPicks("profile", {refs::profile(sk, 0)});
    panel.focusInput("path");
    check(panel.running() && cmd::has(vp.accepts(), cmd::Accepts::Edge) && cmd::has(vp.accepts(), cmd::Accepts::Face) &&
              cmd::has(vp.accepts(), cmd::Accepts::SketchCurve),
          "Sweep's Path row takes edges and faces of the model as well as sketch curves");
    check(vp.hint().contains("an edge") && vp.hint().contains("a face") && vp.hint().contains("sketch"),
          "and the line on the canvas says so (\"" + vp.hint().toStdString() + "\")");
    panel.setPicks("path", {front});
    panel.flush();
    check(panel.previewOk(), "one edge of the box as the path previews" + why());
    panel.accept(); pump(5);
    const fc::FeatureId sw = doc.features().back().id;
    check(!panel.running() && doc.feature(sw) && doc.feature(sw)->kind == fc::FeatureKind::Sweep && solidsOf(doc) == 1 &&
              std::fabs(volumeOf(doc) - (kBox + 12 * 40)) < 1e-3,
          "OK: a 3 x 4 ledge along the top front edge, joined to the box (" + num(volumeOf(doc)) + " vs " + num(kBox + 12 * 40) + ")");
    check(!vp.sketchVisible(sk), "the profile's sketch steps out of the way");

    // Reopened, the edge is there to add to: the next one round the corner.
    w.editFeature(sw); pump(5);
    const auto shown = panel.args().picks("path");
    check(panel.running() && shown.size() == 1 && shown.front() == front, "Edit Feature shows the edge it runs along");
    panel.setPicks("path", {front, right});
    panel.flush();
    check(panel.previewOk(), "a second edge, round the corner from the first, previews" + why());
    if (panel.running()) panel.accept();
    pump(5);
    const double ell = 12 * (40 + 1.5) + 12 * (30 + 1.5);
    check(doc.features().back().id == sw && solidsOf(doc) == 1 && std::fabs(volumeOf(doc) - (kBox + ell)) < 1e-3,
          "the ledge now turns the corner, mitred, and is still the one feature (" + num(volumeOf(doc)) + " vs " + num(kBox + ell) + ")");

    // The top face instead: all the way round it.
    w.editFeature(sw); pump(5);
    panel.setPicks("path", {top});
    panel.flush();
    check(panel.previewOk(), "the top face as the path previews" + why());
    if (panel.running()) panel.accept();
    pump(5);
    const double frame = (46.0 * 36 - 40 * 30) * 4;
    const fc::Feature* f = doc.feature(sw);
    check(solidsOf(doc) == 1 && std::fabs(volumeOf(doc) - (kBox + frame)) < 1e-3,
          "a face picked as the path is followed all the way round: a ledge on four sides (" + num(volumeOf(doc)) + " vs " + num(kBox + frame) + ")");
    check(f && f->refs.size() == 1 && f->refs.front() == top && f->profiles.size() == 2 && f->profiles[1] == 0,
          "kept as the face's name, with no path sketch");
    // The box made longer: the face is larger, and the ledge goes round it.
    doc.transact("longer", [&] { doc.feature(box)->setP("dx", 60); });
    w.refreshAll();
    const double longer = 60.0 * 30 * 20 + (66.0 * 36 - 60 * 30) * 4;
    check(solidsOf(doc) == 1 && std::fabs(volumeOf(doc) - longer) < 1e-3,
          "the box made 60 long, the ledge goes round the longer top (" + num(volumeOf(doc)) + " vs " + num(longer) + ")");
    // As a body of its own, through the same panel.
    w.editFeature(sw); pump(5);
    check(panel.running() && panel.args().picks("path").size() == 1 && panel.args().picks("path").front() == top, "Edit Feature shows the face");
    panel.setChoice("op", 0);
    panel.flush();
    if (panel.running()) panel.accept();
    pump(5);
    check(solidsOf(doc) == 2 && std::fabs(volumeOf(doc) - longer) < 1e-3, "as a New Body it is the ledge beside the box (" + std::to_string(solidsOf(doc)) + " bodies)");
    // A face and an edge together are not a path, and the panel says what to do.
    w.editFeature(sw); pump(5);
    panel.setPicks("path", {top, front});
    panel.flush();
    check(!panel.previewOk() && panel.error().contains("one face"), "a face and an edge together are refused, in words (\"" + panel.error().toStdString() + "\")");
    if (panel.running()) panel.cancel();
    pump(5);
    // Deleted, the box is as it was and the profile is back to be picked.
    w.deleteFeature(sw); pump(5);
    check(!doc.feature(sw) && solidsOf(doc) == 1 && std::fabs(volumeOf(doc) - 60.0 * 30 * 20) < 1e-6 && vp.sketchVisible(sk),
          "deleted, the box is as it was and the profile's sketch is back on the canvas");
    vp.clearSelection();
  }

  if (section("unsaved work is not thrown away"))
  {
    w.newDesign(); pump(5);
    w.runCommand("solid.box"); pump(5); panel.accept(); pump(5);      // a design that was never saved
    const std::size_t n = doc.features().size();
    check(n > 0 && w.modified(), "a design that was never saved counts as unsaved");
    const QString as = w.autosavePath();
    QFile::remove(as);
    check(w.autosaveNow() && QFileInfo::exists(as), "it has an autosaved copy");
    w.setUnsavedAnswer(QMessageBox::Cancel);
    QCloseEvent ev;
    QApplication::sendEvent(&w, &ev);
    check(!ev.isAccepted(), "closing asks first, and Cancel keeps the window open");
    check(QFileInfo::exists(as), "with its autosave still there");
    const QString saved = QDir::tempPath() + "/facecad-selftest/part.fcad";
    check(!w.openFile(saved) && doc.features().size() == n, "Open asks too: on Cancel the design on screen stays");
    w.newDesign();
    check(doc.features().size() == n, "and so does New");
    // An open that fails lets go of nothing: the sketch being drawn stays open.
    w.setUnsavedAnswer(QMessageBox::Discard);
    ss.enter(SketchPlane()); pump(10);
    const bool drawing = ss.active();
    const QString bad = QDir::tempPath() + "/facecad-selftest/not-a-design.fcad";
    { QFile f(bad); if (f.open(QIODevice::WriteOnly)) f.write("{ \"format\": \"facecad\", "); }
    check(drawing && !w.openFile(bad) && ss.active(), "a file that does not open leaves the sketch being drawn open");
    w.discardSketch(); pump(5);
    // Another session's copy under the same name is kept, not written over.
    const QString other = QFileInfo(as).absolutePath() + "/part.fcad";
    check(w.openFile(saved), "with Discard the file opens");
    QFile::remove(other);
    { QFile f(other); if (f.open(QIODevice::WriteOnly)) f.write("someone else's copy"); }
    doc.transact("box", [&] { doc.addBoxAt(700, 0, 0, 1, 1, 1, 0); });
    const bool wrote = w.autosaveNow();
    const QStringList kept = QDir(QFileInfo(as).absolutePath()).entryList({"part-*.fcad"}, QDir::Files);
    check(wrote && kept.size() == 1, "an autosave left by another session is kept under a name of its own (" +
                                         std::to_string(kept.size()) + ")");
    QCloseEvent bye;
    QApplication::sendEvent(&w, &bye);
    check(bye.isAccepted() && !QFileInfo::exists(other) && kept.size() == 1 &&
              QFileInfo::exists(QFileInfo(as).absolutePath() + "/" + kept.front()),
          "a clean exit removes this session's autosave and no other");
    w.show(); pump(20);
  }

  fc::Document::watchEdits({});
  if (section("every part every command left"))
  {
    int edits = 0;
    for (const auto& [what, n] : gUnnamedAfter) { note("unnamed after " + what + " (x" + std::to_string(n) + ")"); edits += n; }
    check(gUnnamedAfter.empty(), "has a name on each face and edge (" + std::to_string(edits) + " edits left one without)");
  }

  if (section("the extrude's two ends"))
  {
    w.newDesign();
    pump(20);
    fc::FeatureId box = 0, sk = 0;
    doc.transact("box", [&] { box = doc.addBoxAt(-20, -20, 10, 40, 40, 20, 0); });
    doc.transact("sk", [&] { sk = doc.addSketch(); doc.sketchOf(sk)->addCircle(0, 0, 5); });
    w.refreshAll();
    const double plate = 40.0 * 40.0 * 20.0, disc = M_PI * 25.0;
    auto faceAt = [&](const gp_Pnt& c) {
      for (const auto& k : doc.body().keys()) {
        const fc::Resolved r = doc.body().resolve(k);
        if (k.kind != fc::Kind::Face || r.conf != fc::Confidence::Exact || r.shapes.empty()) continue;
        GProp_GProps g; BRepGProp::SurfaceProperties(r.one(), g);
        if (g.CentreOfMass().Distance(c) < 1e-6) return k;
      }
      return fc::ElementKey();
    };
    auto vertexAt = [&](const gp_Pnt& c) {
      for (const auto& k : doc.body().keys()) {
        const fc::Resolved r = doc.body().resolve(k);
        if (k.kind == fc::Kind::Vertex && r.conf != fc::Confidence::Lost && !r.shapes.empty() &&
            BRep_Tool::Pnt(TopoDS::Vertex(r.shapes.front())).Distance(c) < 1e-6) return k;
      }
      return fc::ElementKey();
    };
    const fc::ElementKey under = faceAt(gp_Pnt(0, 0, 10)), corner = vertexAt(gp_Pnt(20, 20, 30));
    // How long the extrusion is, by what it adds to the plate (a body of its own).
    auto added = [&] { return (volumeOf(doc) - plate) / disc; };

    // The card: two ends, and the old list gone from it but still answering.
    w.runCommand("solid.extrude"); pump(5);
    panel.setPicks("profile", {refs::profile(sk, 0)});
    panel.setChoice("op", 0);
    check(panel.rowShown("end1") && panel.rowShown("end2") && !panel.rowShown("extent") && panel.rowShown("h") &&
              !panel.rowShown("to") && !panel.rowShown("off1"),
          "the card has End 1 and End 2, and a distance");
    panel.setChoice("extent", 1);
    check(panel.args().choice("end1") == 0 && panel.args().choice("end2") == 1, "the old Symmetric is Distance, Same as End 1");
    panel.setChoice("extent", 3);
    check(panel.args().choice("end1") == 3 && panel.args().choice("end2") == 4, "the old Through All is through all, both ends");
    // To a face, and an offset past it.
    panel.setChoice("end1", 1);
    panel.setChoice("end2", 0);
    panel.flush();
    check(panel.rowShown("to") && panel.rowShown("off1") && !panel.rowShown("h") && !panel.previewOk(),
          "To face asks for the face and an offset (\"" + panel.error().toStdString() + "\")");
    panel.setPicks("to", {under});
    panel.setText("off1", "3");
    panel.flush();
    check(panel.previewOk(), "and previews once it is picked" + (panel.error().isEmpty() ? std::string() : ": " + panel.error().toStdString()));
    panel.accept(); pump(5);
    const fc::FeatureId ex = doc.features().back().id;
    check(std::fabs(added() - 13.0) < 1e-6, "to the face 10 away and 3 further is 13 long (" + num(added()) + ")");

    // Same as End 1, with End 1 to a face: both ends follow the face.
    w.editFeature(ex); pump(5);
    check(panel.running() && panel.args().choice("end1") == 1 && panel.args().picks("to").size() == 1 &&
              std::fabs(panel.args().number("off1") - 3.0) < 1e-9,
          "it reopens on To face, its face and its offset");
    panel.setText("off1", "0");
    panel.setChoice("end2", 1);
    panel.flush();
    panel.accept(); pump(5);
    check(std::fabs(added() - 20.0) < 1e-6, "Same as End 1 goes as far the other way: 10 each (" + num(added()) + ")");
    doc.transact("move", [&] { for (auto& q : doc.feature(box)->params) if (q.name == "z") q.value = 14; });
    w.refreshAll();
    check(std::fabs(added() - 28.0) < 1e-6, "and when the face moves to 14, both ends go with it (" + num(added()) + ")");
    w.doUndo(); pump(5);

    // To a point.
    w.editFeature(ex); pump(5);
    panel.setChoice("end2", 0);
    panel.setChoice("end1", 2);
    panel.setPicks("toPoint", {corner});
    panel.setText("off1", "-5");
    panel.flush();
    panel.accept(); pump(5);
    check(std::fabs(added() - 25.0) < 1e-6, "to a corner 30 up, less 5, is 25 long (" + num(added()) + ")");

    // A distance one way, a face the other; a distance and through all.
    w.editFeature(ex); pump(5);
    panel.setChoice("end1", 0);
    panel.setText("h", "4");
    panel.setChoice("end2", 3);
    panel.setPicks("to2", {under});
    panel.setText("off2", "0");
    panel.flush();
    const bool both = panel.previewOk();
    panel.accept(); pump(5);
    // (The face is the way End 1 goes: End 2 reaches it by going that way.)
    check(both && std::fabs(added() - 10.0) < 1e-6, "End 2 to a face reaches it (" + num(added()) + ")");
    w.editFeature(ex); pump(5);
    panel.setChoice("end2", 4);
    panel.flush();
    panel.accept(); pump(5);
    // Nothing of the plate is behind the sketch: through all that way is the little it goes past.
    check(std::fabs(added() - 7.0) < 1e-6, "4 one way and through all the other (" + num(added()) + ")");

    // A step from before the ends: its list is its ends.
    w.editFeature(ex); pump(5);
    panel.setChoice("extent", 2);
    panel.setText("h", "6"); panel.setText("h2", "2");
    panel.flush();
    check(panel.args().choice("end2") == 2 && panel.rowShown("h2"), "the old Two Sides is a distance at each end");
    panel.accept(); pump(5);
    check(std::fabs(added() - 8.0) < 1e-6 && int(doc.feature(ex)->p("extent")) == 2 && !doc.feature(ex)->props.count("end1"),
          "and is kept the way it always was (" + num(added()) + ")");
    w.newDesign();
    pump(20);
  }

  if (section("the command line"))
  {
    w.newDesign();
    pump(20);
    doc.transact("box", [&] { doc.addBoxAt(0, 0, 0, 20, 10, 5, 0); });
    w.refreshAll();
    vp.setStandardView(0);
    vp.fitAll();
    pump(40);
    auto cellAt = [&](fc::Kind kind, const gp_Pnt& p) {
      for (const auto& k : doc.body().keys()) {
        const fc::Resolved r = doc.body().resolve(k);
        if (k.kind != kind || r.conf != fc::Confidence::Exact || r.shapes.empty()) continue;
        GProp_GProps g;
        if (kind == fc::Kind::Edge) BRepGProp::LinearProperties(r.one(), g); else BRepGProp::SurfaceProperties(r.one(), g);
        if (g.CentreOfMass().Distance(p) < 1e-6) return k;
      }
      return fc::ElementKey();
    };
    CommandSearch& line = *w.commandSearch();
    auto read = [&] { return line.understood().join(" | ").toStdString(); };

    vp.setSelection({cellAt(fc::Kind::Edge, gp_Pnt(10, 0, 5))});
    pump(10);
    w.openCommandSearch();
    line.setText("fil");
    check(line.understood().isEmpty() && line.results().value(0) == "Fillet" && line.words().value(0) == "fillet",
          "a few letters are a search: the command, as the one word it is typed as (" + line.shown(0).toStdString() + ")");
    line.setText("fillet 3");
    check(line.understood().value(0) == "Command  Fillet" && line.understood().contains("Radius  3 mm") &&
              line.understood().contains("Edges  1 picked"),
          "\"fillet 3\" is read as the command, its size and what it is run on (" + read() + ")");
    line.setText("round 0.5cm");
    check(line.understood().value(0) == "Command  Fillet" && line.understood().contains("Radius  5 mm"),
          "an old word still finds it, and a unit said with the number is that length (" + read() + ")");
    line.setText("fillet 3");
    std::size_t steps = doc.features().size();
    bool ran = line.run();
    pump(60);
    check(ran && !panel.running() && !line.isVisible() && doc.features().size() == steps + 1 &&
              std::fabs(doc.features().back().p("r") - 3.0) < 1e-9,
          "Enter runs it on what is selected, with that size");
    w.doUndo();
    pump(20);

    // Several values, by name, in the order the card has them; the next one waiting.
    vp.clearSelection();
    pump(10);
    w.openCommandSearch();
    line.setText("box 40 30");
    check(line.understood() == QStringList({"Command  Box", "Length  40 mm", "Width  30 mm", QString::fromUtf8("Height  20 mm …")}),
          "\"box 40 30\" names each value and shows the next one waiting (" + read() + ")");
    line.setText("box 40 30 12 1 2 3 9");
    check(line.understood().contains("Z  3 mm") && line.understood().contains("9  extra !") && !line.run() && line.isVisible(),
          "a number more than it has fields for is marked, and nothing runs (" + read() + ")");
    line.setText("box 40 30 12");
    steps = doc.features().size();
    ran = line.run();
    pump(60);
    {
      bool made = false;
      for (std::size_t i = steps; i < doc.features().size(); ++i)
        if (std::fabs(doc.features()[i].p("dx") - 40) < 1e-9 && std::fabs(doc.features()[i].p("dy") - 30) < 1e-9 &&
            std::fabs(doc.features()[i].p("dz") - 12) < 1e-9) made = true;
      check(ran && !panel.running() && made, "and with three it makes the box");
    }
    w.doUndo();
    pump(20);

    // One word a command; a digit for its other forms, each said in two words.
    w.openCommandSearch();
    line.setText("chamfer");
    check(line.words().mid(0, 3) == QStringList({"chamfer", "chamfer2", "chamfer3"}) &&
              line.shown(0).startsWith("chamfer  equal  distance") && line.shown(1) == "chamfer2  two lengths  distance   distance 2" &&
              line.shown(2) == "chamfer3  length angle  distance   angle",
          "chamfer has three forms, each a word (" + line.shown(1).toStdString() + " / " + line.shown(2).toStdString() + ")");
    line.setText("deleteface");
    const bool oneWord = line.words().value(0) == "deleteface";
    line.setText("plane");
    check(oneWord && line.words().value(0) == "plane" && line.words().value(1) == "plane2" && line.shown(0).startsWith("plane  offset") &&
              !line.words().contains("arc"),
          "a name of two words is typed as one, and the planes are plane, plane2 ... (" + line.shown(0).toStdString() + " / " +
              line.shown(1).toStdString() + ")");
    vp.setSelection({cellAt(fc::Kind::Edge, gp_Pnt(10, 0, 5))});
    pump(10);
    w.openCommandSearch();
    line.setText("chamfer2 3 1");
    check(line.understood() == QStringList({"Command  Chamfer", "Type  two lengths", "Distance  3 mm", "Distance 2  1 mm", "Edges  1 picked"}),
          "\"chamfer2 3 1\" is the second form with its two lengths (" + read() + ")");
    steps = doc.features().size();
    ran = line.run();
    pump(60);
    check(ran && !panel.running() && doc.features().size() == steps + 1 && int(doc.features().back().p("type")) == 1 &&
              std::fabs(doc.features().back().p("d") - 3.0) < 1e-9 && std::fabs(doc.features().back().p("d2") - 1.0) < 1e-9,
          "and Enter makes it");
    w.doUndo();
    pump(20);

    vp.setSelection({cellAt(fc::Kind::Face, gp_Pnt(10, 5, 5))});
    pump(10);
    w.openCommandSearch();
    line.setText("extrude -2 cut");
    check(line.understood().mid(0, 3) == QStringList({"Command  Extrude", "Distance  -2 mm", "Result  Cut"}) &&
              line.understood().contains("Profile  1 picked"),
          "\"extrude -2 cut\" has a size and a result (" + read() + ")");
    const double v0 = volumeOf(doc);
    ran = line.run();
    pump(60);
    check(ran && !panel.running() && std::fabs(v0 - volumeOf(doc) - 400.0) < 1e-6,
          "and cuts 2 into the face (" + num(v0 - volumeOf(doc)) + ")");
    w.doUndo();
    pump(20);

    // What is missing is said, and the card stays open asking for it.
    vp.setSelection({cellAt(fc::Kind::Face, gp_Pnt(10, 5, 5))});
    pump(10);
    w.openCommandSearch();
    line.setText("extrude to face sym cut");
    check(line.understood().mid(0, 4) == QStringList({"Command  Extrude", "End 1  To face", "End 2  Same", "Result  Cut"}) &&
              line.understood().contains("Profile  1 picked") && line.understood().contains("To face  pick it !"),
          "\"extrude to face sym cut\" says what it still needs (" + read() + ")");
    ran = line.run();
    pump(60);
    check(ran && panel.running() && panel.args().choice("end1") == 1 && panel.args().choice("end2") == 1 &&
              panel.args().choice("op") == 2 && !panel.previewOk() && panel.rowShown("to"),
          "Enter opens its card with those set, waiting for the face");
    panel.cancel();
    pump(20);

    // Strict: a word that is not a choice of the command stops the line.
    w.openCommandSearch();
    line.setText("fillet 3 sideways");
    steps = doc.features().size();
    check(line.understood().contains("sideways  ? !") && !line.run() && line.isVisible() && doc.features().size() == steps,
          "a word it does not know is marked, and nothing runs (" + read() + ")");
    // Up on an empty line brings back the lines run before.
    line.setText("");
    line.recall(1);
    const QString last = line.text();
    line.recall(1);
    check(last == "extrude to face sym cut" && line.text() == "extrude -2 cut",
          "Up recalls the lines run before (\"" + last.toStdString() + "\", \"" + line.text().toStdString() + "\")");
    line.hide();
    vp.clearSelection();

    // In a sketch: its tools, each form a word, armed by Enter; and no command that needs a card.
    ss.enter(SketchPlane());
    pump(60);
    w.openCommandSearch();
    line.setText("arc");
    const QStringList arcs = line.words().mid(0, 3);
    const QString second = line.shown(1);
    line.setText("box");
    const bool noBox = !line.words().contains("box");
    line.setText("arc2");
    ran = line.run();
    pump(60);
    check(arcs == QStringList({"arc", "arc2", "arc3"}) && second == "arc2  centre" && noBox && ran &&
              ss.tool() == SketchTool::ArcCenterPoint,
          "in a sketch, arc2 arms the second arc (" + second.toStdString() + ")");
    ss.discard();
    pump(40);
    line.hide();
    vp.clearSelection();
    w.newDesign();
    pump(20);
  }

  if (section("guards"))
  {
    w.newDesign();
    pump(20);
    fc::FeatureId box = 0;
    doc.transact("box", [&] { box = doc.addBoxAt(0, 0, 0, 20, 10, 5, 0); });
    w.refreshAll();
    vp.setStandardView(0);
    vp.fitAll();
    pump(40);
    auto faceAt = [&](const gp_Pnt& c) {
      for (const auto& k : doc.body().keys()) {
        const fc::Resolved r = doc.body().resolve(k);
        if (k.kind != fc::Kind::Face || r.conf != fc::Confidence::Exact || r.shapes.empty()) continue;
        GProp_GProps g; BRepGProp::SurfaceProperties(r.one(), g);
        if (g.CentreOfMass().Distance(c) < 1e-6) return k;
      }
      return fc::ElementKey();
    };
    const fc::ElementKey left = faceAt(gp_Pnt(0, 5, 2.5)), right = faceAt(gp_Pnt(20, 5, 2.5)),
                         top = faceAt(gp_Pnt(10, 5, 5)), bottom = faceAt(gp_Pnt(10, 5, 0));
    auto said = [&](std::size_t i) { return w.guardText(i).toStdString(); };
    const QString dot = QString::fromUtf8("  ·  ");
    check(w.guards().empty() && !w.guardCard()->isVisible(), "a design has no guards until one is pinned");

    // One thing selected, Alt over another: the figure shown is clicked, and a limit typed.
    vp.setSelection({left});
    pump(20);
    QPointF on;
    vp.screenPointOf(right, on);
    mouse.move(on, Qt::AltModifier);
    pump(30);
    const QPointF figure = vp.measureFigure().center();
    check(w.altMeasuring() && std::fabs(w.altMeasure() - 20.0) < 1e-6 && !vp.measureFigure().isEmpty(),
          "Alt over another thing shows how far apart they are (" + num(w.altMeasure()) + ")");
    mouse.move(figure, Qt::AltModifier);
    pump(30);
    check(w.altMeasuring() && vp.measureFigure().contains(figure), "the figure stays put with the cursor on it");
    mouse.click(figure, Qt::AltModifier);
    pump(30);
    check(w.guardFieldOpen() && w.guards().empty() && vp.selectionCount() == 1, "a click on it opens a field for the limit, and picks nothing");
    w.typeGuard("at least 25");
    check(w.guardFieldOpen() && w.guards().empty(), "what is not a limit pins nothing");
    w.typeGuard(">= 25");
    pump(30);
    check(!w.guardFieldOpen() && w.guards().size() == 1 && !w.guards()[0].held && w.guardText(0) == QString::fromUtf8("20 ≥ 25"),
          "\">= 25\" pins it, and 20 is said to break it (\"" + said(0) + "\")");
    check(w.guardsBroken() == 1 && w.guardCard()->isVisible() && w.guardCard()->heading() == "Guards" + dot + "1 broken" &&
              vp.guardLineCount() == 1 && !doc.prop("guards").empty(),
          "it is kept in the design, drawn on the model and listed (\"" + w.guardCard()->heading().toStdString() + "\")");
    mouse.move(W(400, 400, 400));
    pump(20);

    // Two things selected: Guard.
    vp.setSelection({top, bottom});
    pump(20);
    check(w.selectionPill()->actions().contains(w.action("Guard")), "two things selected are offered Guard");
    w.action("Guard")->trigger();
    pump(20);
    const bool opened = w.guardFieldOpen();
    w.typeGuard("<= 30");
    pump(20);
    check(opened && w.guards().size() == 2 && w.guards()[1].held && w.guardText(1) == QString::fromUtf8("5 ≤ 30"),
          "and \"<= 30\" on a height of 5 holds (\"" + said(1) + "\")");

    // After a rebuild.
    doc.transact("longer", [&] { for (auto& q : doc.feature(box)->params) if (q.name == "dx") q.value = 30; });
    w.refreshAll();
    check(w.guards()[0].held && w.guardText(0) == QString::fromUtf8("30 ≥ 25") && w.guardsBroken() == 0 &&
              w.guardCard()->heading() == "Guards" + dot + "2",
          "the model made longer, the first holds (\"" + said(0) + "\", \"" + w.guardCard()->heading().toStdString() + "\")");
    // While a command previews: seen to break before OK.
    w.editFeature(box);
    pump(20);
    panel.setText("dz", "40");
    panel.flush();
    pump(10);
    check(panel.running() && panel.previewOk() && !w.guards()[1].held && w.guardText(1) == QString::fromUtf8("40 ≤ 30"),
          "a change being previewed that would break one is seen to (\"" + said(1) + "\")");
    panel.cancel();
    pump(20);
    check(w.guards()[1].held && w.guardsBroken() == 0, "and cancelled, it holds as before");
    // While a size is dragged.
    vp.setSelection({top});
    pump(30);
    std::size_t dx = w.sizes().size();
    for (std::size_t i = 0; i < w.sizes().size(); ++i) if (w.sizes()[i].param == "dx") dx = i;
    if (dx < w.sizes().size() && w.sizeChip(dx)) {
      emit w.sizeChip(dx)->scrubbed("10");
      const bool looked = w.flushSizePreview();       // (the look comes when the cursor rests: not waited for here)
      const bool broke = !w.guards()[0].held;
      const std::string shown = said(0);
      emit w.sizeChip(dx)->scrubDone(false);
      pump(30);
      check(looked && broke && w.guards()[0].held, "a size being dragged that would break one is seen to, and let go where it was, it holds (\"" + shown + "\"" + (looked ? "" : ", no look") + ")");
    } else {
      check(false, "the top face shows the length to drag");
    }
    // A click on one selects its two things.
    vp.clearSelection();
    w.selectGuard(0);
    check(vp.selectionCount() == 2 && vp.isSelected(left) && vp.isSelected(right), "a click on a guard selects the two things it is between");
    vp.clearSelection();

    // One of its things gone: lost, said, and not dropped.
    fc::FeatureId other = 0;
    doc.transact("other", [&] { other = doc.addBoxAt(50, 0, 0, 5, 5, 5, 0); });
    w.refreshAll();
    const bool third = w.addGuard(right, faceAt(gp_Pnt(50, 2.5, 2.5)), ">= 1");
    check(third && w.guards().size() == 3 && w.guards()[2].held && w.guardText(2) == QString::fromUtf8("20 ≥ 1"),
          "a guard between two bodies (\"" + said(2) + "\")");
    doc.transact("gone", [&] { doc.removeFeature(other); });
    w.refreshAll();
    check(w.guards().size() == 3 && w.guards()[2].lost && !w.guards()[2].held && w.guardText(2) == QString::fromUtf8("lost ≥ 1") &&
              w.guardCard()->heading() == "Guards" + dot + "1 broken" && vp.guardLineCount() == 2,
          "with one of its things gone it says lost (\"" + said(2) + "\")");
    w.removeGuard(2);
    check(w.guards().size() == 2 && w.guardsBroken() == 0, "the x removes it");
    w.doUndo();
    pump(20);
    check(w.guards().size() == 3, "and Undo puts it back: guards are part of the design");
    w.newDesign();
    pump(20);
    check(w.guards().empty() && !w.guardCard()->isVisible() && vp.guardLineCount() == 0, "a new design has none");
  }

  if (section("later steps, faint"))
  {
    w.newDesign();
    pump(20);
    fc::FeatureId plate = 0;
    doc.transact("plate", [&] { plate = doc.addBoxAt(0, 0, 0, 40, 30, 10, 0); });
    doc.transact("boss", [&] { doc.addBoxAt(10, 10, 10, 10, 10, 10, 1); });      // a box and its join: two steps
    w.refreshAll();
    vp.setStandardView(0);
    vp.fitAll();
    pump(40);
    const std::size_t n = doc.features().size();
    doc.transact("roll", [&] { doc.setMarker(1); });
    w.refreshAll();
    pump(20);
    check(n == 3 && !w.laterShown() && w.laterText().isEmpty(), "rolled back, nothing more is drawn unless it is asked for");
    w.setLaterFaint(true);
    pump(20);
    check(w.laterShown() && w.laterText() == "At 1 / 3" && w.laterCanEnd(),
          "asked for, what the later steps add is outlined and the pill says where the work is (\"" +
              w.laterText().toStdString() + "\")");
    check(w.action("Later steps, faint")->isChecked() && prefs().laterStepsFaint, "it is a tick in Settings, and kept");
    // Looked at, not touched: the design is as it was, and the cursor finds the model alone.
    fc::ElementKey under;
    const QPointF onBoss = W(15, 15, 20);
    const bool hit = vp.pickAt(onBoss.x(), onBoss.y(), under);
    check(doc.marker() == 1 && doc.features().size() == n && !doc.previewing() &&
              (!hit || doc.body().resolve(under).conf != fc::Confidence::Lost),
          "the outlines are not there to be picked, and the design is untouched");
    w.laterToEnd();
    pump(40);
    check(doc.marker() == 0 && !w.laterShown() && w.laterText().isEmpty(), "To end rolls to the end, and they go");
    // A step in the middle being changed.
    w.editFeature(plate);
    pump(40);
    check(panel.running() && w.laterShown() && w.laterText() == "At 1 / 3" && !w.laterCanEnd(),
          "changing a step in the middle shows what comes after it (\"" + w.laterText().toStdString() + "\")");
    panel.cancel();
    pump(40);
    check(!w.laterShown() && w.laterText().isEmpty(), "and not once the change is over");
    w.setLaterFaint(false);
    doc.transact("roll", [&] { doc.setMarker(1); });
    w.refreshAll();
    check(!w.laterShown() && w.laterText().isEmpty() && !prefs().laterStepsFaint, "switched off, it is off");
    w.newDesign();
    pump(20);
  }

  if (section("the result while sketching"))
  {
    w.newDesign();
    pump(20);
    fc::FeatureId sk = 0, loose = 0;
    doc.transact("sk", [&] { sk = doc.addSketch(); doc.sketchOf(sk)->addCircle(0, 0, 5); });
    doc.transact("pad", [&] { doc.addPadEx(sk, 10, 0, 0); });
    doc.transact("loose", [&] { loose = doc.addSketch(); doc.sketchOf(loose)->addCircle(30, 0, 4); });
    w.refreshAll();
    pump(20);
    auto colours = [](const QImage& im) {
      std::set<QRgb> seen;
      for (int y = 0; y < im.height(); y += 2)
        for (int x = 0; x < im.width(); x += 2) seen.insert(im.pixel(x, y));
      return seen.size();
    };
    w.editSketch(sk);
    pump(60);
    check(ss.active() && !w.resultCard()->isVisible(), "a sketch open, there is no picture unless it is asked for");
    w.setResultWhileSketching(true);
    pump(60);
    const QImage first = w.resultPicture();
    check(w.resultCard()->isVisible() && w.resultPictured() && colours(first) > 8,
          "asked for, a card shows the finished part (" + std::to_string(colours(first)) + " colours)");
    check(w.action("Result while sketching")->isChecked() && prefs().resultWhileSketching, "it is a tick in Settings, and kept");
    // The sketch changes: the picture follows a moment later, and the design is not touched.
    const std::size_t steps = doc.features().size(), at = doc.marker();
    const bool undo = doc.canUndo();
    ss.sketch()->addCircle(14, 0, 3);
    ss.sketch()->solve();
    ss.selectAll();
    pump(600);
    const QImage second = w.resultPicture();
    check(w.resultPictured() && second != first, "the picture follows the sketch, a moment after it changes");
    check(doc.features().size() == steps && doc.marker() == at && doc.canUndo() == undo && !doc.previewing() &&
              ss.active() && ss.sketch()->entities().size() >= 2,
          "and neither the design nor the open sketch is touched by it");
    w.discardSketch();
    pump(40);
    check(!w.resultCard()->isVisible(), "the sketch closed, the card goes");
    // A sketch nothing is built from has no result to show.
    w.editSketch(loose);
    pump(60);
    check(ss.active() && !w.resultCard()->isVisible(), "a sketch nothing is built from has no picture");
    w.discardSketch();
    pump(40);
    w.setResultWhileSketching(false);
    w.newDesign();
    pump(20);
  }

  if (section("the helping cards"))
  {
    w.newDesign();
    pump(40);
    doc.transact("box", [&] { doc.addBoxAt(0, 0, 0, 20, 10, 5, 0); });
    w.refreshAll();
    vp.setStandardView(0);
    vp.fitAll();
    pump(60);

    mouse.click(W(10, 5, 5));
    pump(30);
    check(w.selectionPill()->isVisible() && w.selectionPill()->actions().contains(w.action("Create Sketch")),
          "a selected face is offered its tools beside it (" + std::to_string(w.selectionPill()->actions().size()) + ")");
    check(w.factsText().contains("20") && w.factsText().contains("g"),
          "the status line says how big the part is and what it weighs (\"" + w.factsText().toStdString() + "\")");
    check(!standards::sizes("hole").empty() && QFileInfo::exists(standards::path()),
          "standard sizes come from a file that can be replaced (" + std::to_string(standards::sizes("hole").size()) + " holes)");
    // Its sizes are on it, and typing in one changes the model.
    check(!w.sizes().empty(), "the face shows the sizes that make it (" + std::to_string(w.sizes().size()) + ")");
    if (!w.sizes().empty()) {
      const QString was = w.sizes()[0].value;
      const std::string name = w.sizes()[0].param;
      const bool changed = w.applySize(0, "33");
      pump(30);
      double now = 0;
      for (const auto& q : doc.features().front().params) if (q.name == name) now = q.value;
      check(changed && std::abs(now - 33.0) < 1e-9, "typing in one changes the step (" + name + " " + was.toStdString() +
                                                       " -> " + num(now) + ")");
      w.doUndo();
      pump(30);
      for (const auto& q : doc.features().front().params) if (q.name == name) now = q.value;
      check(std::abs(now - was.toDouble()) < 1e-6, "and Undo puts it back (" + num(now) + ")");
    }
    // Dragged sideways with the mouse, a size changes by whole steps.
    if (!w.sizes().empty() && w.sizeChip(0)) {
      SizeChip* chip = w.sizeChip(0);
      const std::string name = w.sizes()[0].param;
      const double from = w.sizes()[0].mm;
      const QPointF at(chip->width() / 2.0, chip->height() / 2.0);
      const QPointF g = chip->mapToGlobal(at);
      QMouseEvent down(QEvent::MouseButtonPress, at, g, Qt::LeftButton, Qt::LeftButton, Qt::NoModifier);
      QApplication::sendEvent(chip, &down);
      QMouseEvent move(QEvent::MouseMove, at + QPointF(31, 0), g + QPointF(31, 0), Qt::NoButton, Qt::LeftButton, Qt::NoModifier);
      QApplication::sendEvent(chip, &move);
      QMouseEvent up(QEvent::MouseButtonRelease, at + QPointF(31, 0), g + QPointF(31, 0), Qt::LeftButton, Qt::NoButton, Qt::NoModifier);
      QApplication::sendEvent(chip, &up);
      pump(60);
      double now = 0;
      for (const auto& q : doc.features().front().params) if (q.name == name) now = q.value;
      check(std::abs(now - (std::round(from) + 5)) < 1e-6, "dragging a size sideways changes it (" + num(from) + " -> " + num(now) + ")");
      w.doUndo();
      pump(30);
    }
    // An edge shows the one size that is its length.
    vp.clearSelection();
    mouse.click(W(10, 0, 5));
    pump(30);
    check(w.sizes().size() == 1 && std::abs(w.sizes()[0].mm - 20.0) < 1e-6,
          "a selected edge shows its own length and nothing else (" + std::to_string(w.sizes().size()) + ")");
    vp.clearSelection();
    w.updateAssist();
    check(!w.selectionPill()->isVisible() && w.sizes().empty(), "and with nothing selected there are none");

    // The rest of what works where the cursor is.
    mouse.click(W(10, 5, 5));
    pump(30);
    check(w.pulling(), "a flat face selected has an arrow, for the size that ends at it");
    {
      // Pulled, it changes that size and adds nothing to the timeline.
      const std::size_t steps = doc.features().size();
      double was = 0, now = 0;
      for (const auto& q : doc.features().front().params) if (q.name == "dz") was = q.value;
      w.pullBy(3);
      pump(40);
      for (const auto& q : doc.features().front().params) if (q.name == "dz") now = q.value;
      check(doc.features().size() == steps && std::abs(now - (was + 3)) < 1e-6,
            "pulling it changes the box's own height and adds no step (" + num(was) + " -> " + num(now) + ", " +
            std::to_string(doc.features().size()) + " steps)");
      w.doUndo();
      pump(30);
      mouse.click(W(10, 5, 5));
      pump(30);
    }
    if (!w.sizes().empty()) {
      const bool named = w.nameSize(0, "width");
      pump(30);
      bool has = false;
      for (const auto& u : doc.userParameters()) if (u.name == "width") has = true;
      check(named && has, "a size is given a name where it sits");
      w.doUndo();
      pump(20);
    }
    // The face at the box's fixed end does not move when a size changes: it
    // has no arrow, rather than one that pushes the far side.
    vp.setStandardView(0);
    vp.clearSelection();
    w.updateAssist();
    {
      const std::vector<fc::ElementKey> all = doc.body().keys();
      int moving = 0, fixed = 0;
      for (const auto& k : all) {
        if (k.kind != fc::Kind::Face) continue;
        vp.setSelection({k});
        pump(10);
        (w.pulling() ? moving : fixed)++;
      }
      check(moving == 3 && fixed == 3, "three faces of a box move with its sizes and have arrows, the three at its corner do not (" +
                                           std::to_string(moving) + " / " + std::to_string(fixed) + ")");
    }
    vp.clearSelection();
    mouse.click(W(10, 0, 5));
    pump(30);
    {
      // An edge's length, for a field: the name of what sets it, the box's
      // own size made a parameter and the box tied to it.
      const QString link = w.linkFor(vp.selectionKey());
      bool named = false;
      for (const auto& u : doc.userParameters()) if (QString::fromStdString(u.name) == link) named = true;
      std::string tied;
      for (const auto& q : doc.features().front().params) if (q.name == "dx") tied = q.expression;
      check(named && tied == link.toStdString(),
            "a click on an edge gives a field the name of what sets its length (\"" + link.toStdString() + "\")");
      check(w.linkFor(vp.selectionKey()) == link, "and the same name the next time");
      // Changing the box's size on the model now changes THAT name: the tie
      // stays, and whatever else refers to it follows.
      w.updateAssist();
      bool changed = false;
      if (!w.sizes().empty()) changed = w.applySize(0, "25");
      pump(30);
      double value = 0;
      for (const auto& u : doc.userParameters()) if (QString::fromStdString(u.name) == link) value = u.value;
      double dx = 0;
      tied.clear();
      for (const auto& q : doc.features().front().params) if (q.name == "dx") { tied = q.expression; dx = q.value; }
      check(changed && std::abs(value - 25) < 1e-9 && std::abs(dx - 25) < 1e-9 && tied == link.toStdString(),
            "a size tied to a name changes the name, not the tie (" + link.toStdString() + " = " + num(value) + ", box " +
            num(dx) + ", still \"" + tied + "\")");
      w.doUndo();
      pump(20);
      w.doUndo();
      pump(20);
    }
    vp.clearSelection();
    w.updateAssist();
    w.glowStep(doc.features().front().id);
    check(vp.hasGlow(), "pointing at a step lights up what it made");
    w.glowStep(0);
    check(!vp.hasGlow(), "and stops when the cursor leaves");
    w.peek(true);
    check(w.peeking() && vp.sectionActive(), "holding Z slices the part");
    w.peekScroll(2);
    w.peek(false);
    check(!w.peeking() && !vp.sectionActive(), "and letting go makes it whole again");
    doc.transact("thin", [&] { doc.addBoxAt(100, 0, 0, 20, 0.5, 10, 0); });
    w.refreshAll();
    check(w.printProblems() >= 1, "a wall too thin to print is counted (" + std::to_string(w.printProblems()) + ")");
    w.doUndo();
    pump(20);
    check(w.printProblems() == 0, "and not once it is gone");
    w.setMirror(1);
    pump(30);
    check(w.mirrorStep() != 0 && doc.features().back().id == w.mirrorStep(), "the mirror switch adds a mirror as the last step");
    w.setMirror(0);
    check(w.mirrorStep() == 0, "and switching it off leaves the design as it is");

    const fc::FeatureId box = doc.features().front().id;
    w.showStepCard(box);
    check(w.stepCard()->isVisible() && w.stepCard()->feature() == box &&
              w.stepCard()->info().name == QString::fromStdString(doc.features().front().name),
          "a timeline step's card names it (\"" + w.stepCard()->info().sub.toStdString() + "\")");
    w.stepCard()->hide();

    w.openCommandSearch();
    w.commandSearch()->setText("ext");
    check(w.commandSearch()->isVisible() && w.commandSearch()->results().value(0) == "Extrude",
          "typing a few letters finds the command (\"" + w.commandSearch()->results().join(", ").toStdString() + "\")");
    const bool ran = w.commandSearch()->run();
    pump(60);
    check(ran && w.panel()->running() && w.panel()->title() == "Extrude" && !w.commandSearch()->isVisible(),
          "and Enter runs it");
    check(w.panel()->hasMore() && !w.panel()->moreOpen() && w.panel()->rowShown("op"),
          "its panel opens on what is needed, the rest folded under More");
    const int shortH = w.panel()->wantedHeight();
    w.panel()->setMoreOpen(true);
    pump(30);
    check(w.panel()->wantedHeight() > shortH, "which opens them");
    w.panel()->cancel();
    pump(30);

    // Two lines nearly square: Perpendicular is offered first, and Enter makes them so.
    ss.enter(SketchPlane());
    pump(60);
    const auto a = ss.sketch()->addLine(30, 30, 60, 30);
    const auto b = ss.sketch()->addLine(60, 30, 61, 55);
    ss.sketch()->solve();
    w.setSketchTool(SketchTool::Select);
    ss.selectOnly(a);
    mouse.click(P(60.5, 42.5), Qt::ShiftModifier);
    pump(30);
    QAction* perp = w.action("Perpendicular");
    check(ss.selection().size() == 2 && ss.isSelected(b) && w.constrainPill()->isVisible() &&
              w.constrainPill()->first() == perp && w.constrainPill()->note().contains("off"),
          "two lines nearly square are offered Perpendicular (\"" + w.constrainPill()->note().toStdString() + "\")");
    const std::size_t before = ss.sketch()->constraints().size();
    mouse.key(Qt::Key_Return);
    pump(30);
    check(ss.sketch()->constraints().size() == before + 1 && w.constrainPill()->first() != perp,
          "Enter applies it, and it is not offered again");
    check(w.freeCard()->isVisible() && w.freeCard()->rowCount() >= 2, "and what can still move is listed (" +
                                                                         std::to_string(w.freeCard()->rowCount()) + ")");
    ss.discard();
    pump(40);
    w.newDesign();
    pump(20);
  }

  if (section("building in the background"))
  {
    // A rebuild that takes a while runs on a worker thread, and the window is
    // alive meanwhile (Build.hpp). Every step is made slow here, so that it
    // does take a while, and takes the same while every time.
    w.newDesign();
    pump(40);
    BuildRunner* runner = w.buildRunner();
    Timeline* tl = w.timeline();
    doc.transact("box", [&] { doc.addBoxAt(0, 0, 0, 40, 30, 10, 0); });
    for (int i = 0; i < 4; ++i)
      doc.transact("post", [&] { doc.addCylinderOp(gp_Pnt(8 + 8 * i, 15, 10), gp_Dir(0, 0, 1), 2, 6, 1); });
    w.refreshAll();
    vp.setStandardView(0);
    vp.fitAll();
    vp.clearSelection();
    pump(60);
    const fc::FeatureId box = doc.features().front().id;
    const int steps = int(doc.features().size());
    check(runner != nullptr && w.action("Background Build") && w.action("Background Build")->isCheckable(),
          "building in the background is a tick in Settings");
    if (!runner || qEnvironmentVariableIntValue("FACECAD_SYNC_BUILD") == 1) {
      note("switched off for this run (FACECAD_SYNC_BUILD): the rest is not tried");
    } else {
      // Off unless switched on (it is not yet proven); a run that sends every
      // rebuild to the worker starts with it on.
      const bool wasOn = prefs().backgroundBuild;
      const bool everyOne = qEnvironmentVariableIntValue("FACECAD_BUILD_ALWAYS_THREADED") == 1;
      check(Preferences().backgroundBuild == everyOne && runner->enabled() == wasOn && w.action("Background Build")->isChecked() == wasOn,
            std::string("and is off unless switched on") + (everyOne ? " (on, in this run)" : ""));
      struct Restore { MainWindow& w; bool on; ~Restore() { w.setBackgroundBuild(on); } } restore{w, wasOn};
      // What the design has to come to: the same change on a copy, built the
      // plain way -- which is also what having it off does.
      w.setBackgroundBuild(false);
      fc::Document plain = doc;
      const fc::RecomputeReport plainRep = plain.transact("wider", [&] { plain.feature(box)->setP("dx", 52); });
      check(plainRep.ok && !plain.lastBuildViaRunner() && !runner->enabled() && !w.action("Background Build")->isChecked(),
            "switched off, a rebuild runs where it is asked for");
      w.setBackgroundBuild(true);
      check(runner->enabled() && prefs().backgroundBuild && w.action("Background Build")->isChecked(), "and switched on");

      fc::Document::setSlowStepForTests(110);
      int ticks = 0, most = 0;
      std::set<fc::FeatureId> seen;
      bool shown = false, ranCommand = false, saidBuilding = false, refused = false, touched = false, moved = false;
      int selectedDuring = -1, swallowed = 0, selectedEarly = -1, earlyAt = -1;
      bool acted = false;
      QElapsedTimer took;
      QTimer tick;
      tick.setInterval(15);
      QObject::connect(&tick, &QTimer::timeout, &w, [&] {
        if (!runner->waiting()) return;
        ++ticks;
        if (tl->buildingStep()) seen.insert(tl->buildingStep());
        most = std::max(most, tl->waitingSteps());
        shown = shown || tl->buildShown();
        if (ticks == 1 && took.elapsed() < 300) {     // (a busy machine can be later than that: then it is not tried)
          // As it begins, before anything of it is on show: a click on the
          // model. It is not lost -- it lands when the rebuild is over.
          const QPointF at = W(20, 15, 10);
          QMouseEvent down(QEvent::MouseButtonPress, at, vp.mapToGlobal(at), Qt::LeftButton, Qt::LeftButton, Qt::NoModifier);
          QApplication::sendEvent(&vp, &down);
          QMouseEvent up(QEvent::MouseButtonRelease, at, vp.mapToGlobal(at), Qt::LeftButton, Qt::NoButton, Qt::NoModifier);
          QApplication::sendEvent(&vp, &up);
          earlyAt = int(took.elapsed());
          selectedEarly = vp.selectionCount();
        }
        if (acted || took.elapsed() < 500) return;
        acted = true;
        // Part way through: a command is clicked, the model is clicked, a
        // second edit is asked for -- and the view is dragged.
        if (BarButton* b = w.modelBar()->button("Box")) {
          const QPointF at(b->width() / 2.0, b->height() / 2.0);
          QMouseEvent down(QEvent::MouseButtonPress, at, b->mapToGlobal(at), Qt::LeftButton, Qt::LeftButton, Qt::NoModifier);
          QApplication::sendEvent(b, &down);
          QMouseEvent up(QEvent::MouseButtonRelease, at, b->mapToGlobal(at), Qt::LeftButton, Qt::NoButton, Qt::NoModifier);
          QApplication::sendEvent(b, &up);
        }
        ranCommand = w.panel()->running();
        saidBuilding = w.statusText() == "Building";
        {
          const QPointF at = W(20, 15, 10);
          QMouseEvent down(QEvent::MouseButtonPress, at, vp.mapToGlobal(at), Qt::LeftButton, Qt::LeftButton, Qt::NoModifier);
          QApplication::sendEvent(&vp, &down);
          QMouseEvent up(QEvent::MouseButtonRelease, at, vp.mapToGlobal(at), Qt::LeftButton, Qt::NoButton, Qt::NoModifier);
          QApplication::sendEvent(&vp, &up);
          QKeyEvent key(QEvent::KeyPress, Qt::Key_Delete, Qt::NoModifier);
          QApplication::sendEvent(&vp, &key);
        }
        selectedDuring = vp.selectionCount();
        swallowed = runner->swallowed();
        const fc::RecomputeReport again = doc.transact("again", [&] { touched = true; });
        refused = !again.ok && again.error == "Building";
        {
          const gp_Pnt eye = vp.view()->Camera()->Eye();
          const QPointF a(vp.width() / 2.0, vp.height() / 2.0), b = a + QPointF(60, 35);
          QMouseEvent down(QEvent::MouseButtonPress, a, vp.mapToGlobal(a), Qt::MiddleButton, Qt::MiddleButton, Qt::NoModifier);
          QApplication::sendEvent(&vp, &down);
          for (int k = 1; k <= 4; ++k) {
            const QPointF p = a + (b - a) * (k / 4.0);
            QMouseEvent drag(QEvent::MouseMove, p, vp.mapToGlobal(p), Qt::NoButton, Qt::MiddleButton, Qt::NoModifier);
            QApplication::sendEvent(&vp, &drag);
          }
          QMouseEvent up(QEvent::MouseButtonRelease, b, vp.mapToGlobal(b), Qt::MiddleButton, Qt::NoButton, Qt::NoModifier);
          QApplication::sendEvent(&vp, &up);
          moved = vp.view()->Camera()->Eye().Distance(eye) > 1e-6;
          // (And back again, so that what was clicked before is where it was.)
          QMouseEvent down2(QEvent::MouseButtonPress, b, vp.mapToGlobal(b), Qt::MiddleButton, Qt::MiddleButton, Qt::NoModifier);
          QApplication::sendEvent(&vp, &down2);
          QMouseEvent drag2(QEvent::MouseMove, a, vp.mapToGlobal(a), Qt::NoButton, Qt::MiddleButton, Qt::NoModifier);
          QApplication::sendEvent(&vp, &drag2);
          QMouseEvent up2(QEvent::MouseButtonRelease, a, vp.mapToGlobal(a), Qt::MiddleButton, Qt::NoButton, Qt::NoModifier);
          QApplication::sendEvent(&vp, &up2);
        }
      });
      tick.start();
      const int builds = runner->builds(), waits = runner->waits();
      const QString camera = vp.cameraState();      // put back below: the drag back is a pixel or two out
      took.start();
      const fc::RecomputeReport rep = doc.transact("wider", [&] { doc.feature(box)->setP("dx", 52); });
      const qint64 ms = took.elapsed();
      const bool overAtOnce = !fc::Document::building() && !runner->waiting() && !vp.building() && tl->buildingStep() == 0;
      tick.stop();
      check(rep.ok && doc.lastBuildViaRunner() && runner->builds() == builds + 1 && runner->waits() == waits + 1,
            "a rebuild expected to be slow goes to the worker (" + std::to_string(ms) + " ms)");
      check(ticks >= 8, "the window's event loop is alive while it runs (" + std::to_string(ticks) + " turns of a timer)");
      check(int(seen.size()) >= 3 && most >= 3,       // (every one of them, on a machine with nothing else to do)
            "the timeline is told which step is being built (" + std::to_string(seen.size()) + " of " + std::to_string(steps) +
                " seen in hand, up to " + std::to_string(most) + " waiting)");
      check(shown, "and shows it, once it has gone on a moment");
      check(acted && !ranCommand && swallowed >= 3 && saidBuilding, "a click on a command meanwhile does nothing but say \"Building\"");
      check(selectedDuring == 0, "a click on the model selects nothing");
      check(refused && !touched, "a second edit asked for meanwhile is refused, not run inside the first");
      check(moved, "the view can be moved meanwhile");
      check(overAtOnce && !tl->buildShown(), "when it is over, it is over: nothing is left building");
      w.refreshAll();
      pump(120);
      check(!w.panel()->running() && w.statusText() != "Building", "and none of what was clicked meanwhile happens afterwards");
      if (earlyAt < 0) note("the machine was too busy to click as the rebuild began: that is not tried in this run");
      else check(selectedEarly == 0 && vp.selectionCount() == 1,
                 "but a click made as it began (" + std::to_string(earlyAt) + " ms in) is kept, and lands when it is over");
      vp.clearSelection();
      vp.setCameraState(camera);
      pump(20);
      check(std::fabs(volumeOf(doc) - volumeOf(plain)) < 1e-6 * volumeOf(plain) && doc.body().faceCount() == plain.body().faceCount() &&
                solidsOf(doc) == solidsOf(plain),
            "the model is the one a plain rebuild makes (" + num(volumeOf(doc)) + " mm3, " + num(volumeOf(plain)) + ")");
      // What cannot be built is refused from the worker as it is from here.
      const double before = volumeOf(doc);
      const fc::RecomputeReport bad = doc.transact("no width", [&] { doc.feature(box)->setP("dx", 0); });
      check(!bad.ok && !bad.error.empty() && bad.error != "Building" && doc.lastBuildViaRunner() &&
                std::fabs(volumeOf(doc) - before) < 1e-9 && std::fabs(doc.feature(box)->p("dx") - 52) < 1e-12,
            "a step that fails on the worker is refused as ever, the design as it was (\"" + bad.error + "\")");
      // The kernel's time limit, on the worker. Only when a run asks for it by
      // setting the limit under a second (FACECAD_KERNEL_SECONDS=0.5): a step
      // that sleeps four seconds, looking at nothing, has to be thrown out of
      // its sleep by the timer aimed at the worker's thread.
      if (const double limit = qEnvironmentVariable("FACECAD_KERNEL_SECONDS").toDouble(); limit > 0 && limit < 1) {
        fc::Document::setSlowStepForTests(4000);
        QElapsedTimer stuck;
        stuck.start();
        const fc::RecomputeReport late = doc.transact("stuck", [&] { doc.feature(box)->setP("dx", 53); });
        check(!late.ok && QString::fromStdString(late.error).contains("too long") && doc.lastBuildViaRunner() &&
                  stuck.elapsed() < 3700 && std::fabs(volumeOf(doc) - before) < 1e-9,
              "a step past its time on the worker is stopped there (" + std::to_string(stuck.elapsed()) + " ms: \"" + late.error + "\")");
      }
      fc::Document::setSlowStepForTests(0);
      // A quick rebuild is not sent anywhere (unless every one is asked to be).
      // Which it is goes by how long the steps took the last time: so the
      // first one after the slow ones still goes to the worker, and the next
      // does not.
      doc.transact("narrower", [&] { doc.feature(box)->setP("dx", 46); });
      const bool afterSlow = doc.lastBuildViaRunner();
      // (What the steps took just now, all told: under 60 ms, unless the
      // machine is busy with something else.)
      double lastTime = 0;
      for (const auto& f : doc.features()) lastTime += std::max(0.0, doc.stepBuildMs(f.id));
      const fc::RecomputeReport quick = doc.transact("narrower", [&] { doc.feature(box)->setP("dx", 44); });
      const bool always = qEnvironmentVariableIntValue("FACECAD_BUILD_ALWAYS_THREADED") == 1;
      check(afterSlow && quick.ok && doc.lastBuildViaRunner() == (always || lastTime >= 60.0),
            "a quick rebuild runs where it is asked for (its steps took " + num(lastTime) + " ms the time before" +
                (always ? "; all of them go to the worker in this run)" : ")"));
      check(doc.stepBuildMs(box) >= 0 && doc.stepBuildMs(box) < 100, "how long each step took is kept (" + num(doc.stepBuildMs(box)) + " ms)");
      w.doUndo(); w.doUndo(); w.doUndo();
      pump(30);
      check(std::fabs(doc.feature(box)->p("dx") - 40) < 1e-12, "and Undo goes back through all of it");

      // The case that froze a real session: a sketch holding a circle and a
      // text, on show, extruded through the command while the canvas and the
      // timeline are asked to paint the whole time the worker builds. Done
      // first with the background build off, for what it has to come to.
      {
        w.newDesign();
        pump(20);
        fc::FeatureId sk = 0;
        doc.transact("sk", [&] {
          sk = doc.addSketch();
          doc.sketchOf(sk)->addCircle(0, 0, 30);
          doc.sketchOf(sk)->addText(-20, -5, "FCAD 8", "DejaVu Sans", 10);
        });
        w.refreshAll(); vp.setStandardView(1); vp.fitAll(); vp.repaint(); pump(30);
        std::vector<fc::ElementKey> all;
        for (int i = 0; i < int(fc::profilesOf(*doc.sketchOf(sk)).size()); ++i) all.push_back(refs::profile(sk, i));
        int paints = 0;
        QTimer paint;
        paint.setInterval(3);
        QObject::connect(&paint, &QTimer::timeout, &w, [&] {
          if (!runner->waiting()) return;
          vp.update(); tl->update(); vp.repaint();
          ++paints;
        });
        auto extrude = [&] {
          w.runCommand("solid.extrude"); pump(20); vp.repaint(); pump(20);
          panel.setPicks("profile", all);
          panel.setText("h", "3");
          panel.setChoice("op", 0);
          panel.flush();
          pump(20);
          const bool ok = panel.running();
          panel.accept(); pump(30);
          return ok && !panel.running();
        };
        w.setBackgroundBuild(false);
        QElapsedTimer plainTook;
        plainTook.start();
        const bool plainDone = extrude();
        const qint64 plainMs = plainTook.elapsed();
        const double want = volumeOf(doc);
        const int wantSolids = solidsOf(doc);
        w.doUndo(); pump(20);
        if (!vp.sketchVisible(sk)) vp.setSketchVisible(sk, true);
        w.refreshAll(); vp.repaint(); pump(20);
        w.setBackgroundBuild(true);
        fc::Document::setSlowStepForTests(40);        // long enough to be painted over, every time
        paint.start();
        const int before2 = runner->waits();
        QElapsedTimer textTook;
        textTook.start();
        const bool done = extrude();
        const qint64 textMs = textTook.elapsed();
        check(plainDone && done && all.size() >= 6 && want > 1 && std::fabs(volumeOf(doc) - want) < 1e-6 * want && solidsOf(doc) == wantSolids,
              "a circle and a text extruded on the worker, the canvas painting meanwhile: the same part (" + num(volumeOf(doc)) +
                  " mm3, " + std::to_string(wantSolids) + " solids, " + std::to_string(textMs) + " ms; " +
                  std::to_string(plainMs) + " ms with it off and nothing painting)");
        check(runner->waits() > before2 && paints >= 3, "and it was painted over while it built (" + std::to_string(paints) +
                                                              " paints in " + std::to_string(runner->waits() - before2) + " waits)");
        // And again, back and forth: built, taken back and built, with the
        // sketch back on show each time.
        bool same = true;
        for (int k = 0; k < 3; ++k) {
          w.doUndo(); pump(10);
          vp.setSketchVisible(sk, true); vp.repaint(); pump(10);
          w.doRedo(); pump(10);
          same = same && std::fabs(volumeOf(doc) - want) < 1e-6 * want;
        }
        paint.stop();
        fc::Document::setSlowStepForTests(0);
        check(same && !fc::Document::building(), "undone and done again three times over, it is the same part each time");
      }
    }
    fc::Document::setSlowStepForTests(0);
    w.newDesign();
    pump(20);
  }

  if (section("mesh: a body of triangles, kept, changed and turned back into a solid"))
  {
    namespace fm = fc::mesh;
    const QString dir = QDir::tempPath() + "/facecad-selftest";
    QDir().mkpath(dir);
    w.newDesign(); pump(5);
    check(w.showWorkspace("MESH") && w.workspace() == "MESH", "there is a Mesh workspace");
    pump(10);
    doc.transact("box", [&] { doc.addBox(40, 30, 20); });
    w.refreshAll(); vp.setStandardView(0); vp.fitAll(); pump(10);
    const fc::FeatureId box = doc.bodies().front().id;
    auto newest = [&] { return doc.body().meshes().empty() ? fc::FeatureId(0) : doc.body().meshes().rbegin()->first; };
    auto measured = [&](fc::FeatureId id) {
      const auto at = doc.body().meshes().find(id);
      return at == doc.body().meshes().end() ? fm::Measure() : fm::measure(*at->second.mesh);
    };
    auto said = [&](const fm::Measure& m) {
      return std::to_string(m.triangles) + " faces, " + num(m.volume) + " mm3, " + (m.closed ? "closed" : "open") +
             ", status: " + w.statusText().toStdString();
    };

    // The box as triangles, in its place: no edge longer than 5.
    w.runCommand("mesh.tessellate"); pump(10);
    panel.setPicks("body", {refs::body(box)});
    panel.setText("longest", "5"); panel.setFlag("keep", false);
    panel.flush(); pump(20);
    check(panel.running() && panel.previewOk() && vp.hasGhost(), "the mesh it would be is previewed on the canvas");
    panel.accept(); pump(20);
    const fc::FeatureId mesh = newest();
    fm::Measure m = measured(mesh);
    const int fine = m.triangles;
    check(doc.bodies().size() == 1 && doc.bodies().front().mesh && solidsOf(doc) == 0,
          "tessellated and not kept, the box is one mesh body and no solid (" + std::to_string(doc.bodies().size()) + " bodies)");
    check(fine > 12 && m.closed && m.groups == 6 && std::fabs(m.volume - 24000) < 1e-6,
          "closed, a face group for each face, the box's volume (" + said(m) + ")");
    check(w.statusText() == QString::fromStdString(fc::countText(fine)) + " faces", "the status line gives its face count");
    check(doc.features().back().kind == fc::FeatureKind::Mesh && doc.bodies().front().name == "Mesh1",
          "it is a step in the timeline and a body called " + doc.bodies().front().name);
    check(w.browser()->bodyCount() == 1 && w.browser()->rowVisible("Mesh1"), "listed with the bodies, and shown");
    w.browser()->clickEye("Mesh1"); pump(10);
    const bool hidden = !vp.bodyVisible(mesh);
    w.browser()->clickEye("Mesh1"); pump(10);
    check(hidden && vp.bodyVisible(mesh), "its eye hides it and shows it again");
    vp.setStandardView(0); vp.fitAll(); vp.repaint(); pump(20);
    w.setSelectionFilter(cmd::Accepts::Any);
    vp.clearSelection();
    mouse.click(vp.toScreen(gp_Pnt(20, 15, 20))); pump(20);
    check(vp.selectionKeys().size() == 1 && vp.selectionKeys().front() == refs::body(mesh),
          "a click on it picks the mesh body whole");
    check(w.statusText().contains("faces") && w.statusText().contains("Closed") && w.statusText().contains("Volume"),
          "and its properties are said: " + w.statusText().toStdString());
    vp.clearSelection(); pump(5);
    doc.transact("rename body", [&] { doc.setBodyName(mesh, "Scan"); });
    w.refreshAll(); pump(5);
    check(doc.bodies().front().name == "Scan" && w.browser()->rowVisible("Scan"), "it takes a name");

    // A step for exact bodies says why it will not take it.
    const auto refused = doc.transact("move", [&] { doc.addMoveEx(gp_Vec(5, 0, 0), gp_Dir(0, 0, 1), gp_Pnt(), 0, false, {mesh}); });
    check(!refused.ok && refused.error.find("mesh") != std::string::npos && doc.body().meshes().size() == 1,
          "a step for exact bodies refuses it: " + refused.error);

    // Reduced to half as many faces: the same box.
    w.runCommand("mesh.reduce"); pump(10);
    panel.setPicks("mesh", {refs::body(mesh)}); panel.setChoice("mode", 1); panel.setText("share", "0.5");
    panel.flush(); pump(20);
    panel.accept(); pump(20);
    m = measured(mesh);
    check(m.triangles < fine && m.triangles <= fine / 2 + 8 && m.closed && std::fabs(m.volume - 24000) < 1e-3,
          "reduced by half, it is the same box in fewer faces (" + std::to_string(fine) + " -> " + said(m) + ")");
    check(w.statusText().endsWith(" faces"), "and the count is said");

    // Cut in half by the YZ plane moved 20 along X, the cut closed.
    w.runCommand("mesh.planecut"); pump(10);
    panel.setPicks("mesh", {refs::body(mesh)}); panel.setPicks("plane", {refs::plane(0, 2)}); panel.setText("offset", "20");
    panel.flush(); pump(20);
    panel.accept(); pump(20);
    m = measured(mesh);
    const int half = m.triangles;
    check(m.closed && std::fabs(m.volume - 12000) < 1e-3 && std::fabs(m.hi.X() - 20) < 1e-9,
          "cut in half and closed: half the volume (" + said(m) + ")");
    const std::size_t steps = doc.features().size();
    w.doUndo(); pump(10);
    const double whole = measured(mesh).volume;
    w.doRedo(); pump(10);
    check(std::fabs(whole - 24000) < 1e-3 && std::fabs(measured(mesh).volume - 12000) < 1e-3 && doc.features().size() == steps,
          "Undo brings the whole mesh back, Redo the half");

    // Every format, written and read back as a mesh body of its own.
    struct Kind { const char* ending; bool text; bool reads; };
    for (const Kind& k : {Kind{"stl", false, true}, Kind{"stl", true, true}, Kind{"obj", false, true}, Kind{"ply", false, true},
                          Kind{"ply", true, true}, Kind{"3mf", false, true}, Kind{"off", false, true},
                          Kind{"glb", false, false}, Kind{"usda", false, false}}) {
      const QString path = dir + QString("/half%1.%2").arg(k.text ? "-text" : "", k.ending);
      QFile::remove(path);
      const bool wrote = w.exportTo(path, k.text) && QFileInfo(path).size() > 0;
      const std::string name = std::string(k.ending) + (k.text ? " (text)" : "");
      if (!k.reads) { check(wrote, name + " is written"); continue; }
      const bool opened = w.insertMesh(path);
      pump(10); panel.flush(); pump(20);
      if (opened) panel.accept();
      pump(20);
      const fc::FeatureId back = newest();
      const fm::Measure r = measured(back);
      check(wrote && opened && back != mesh && doc.body().meshes().size() == 2 && r.triangles == half && r.closed &&
                std::fabs(r.volume - 12000) < 1.0,          // (an STL's numbers are single precision)
            name + " is written, and inserted again is the same mesh (" + said(r) + ")");
      if (back != mesh) { w.doUndo(); pump(10); }
    }
    check(doc.body().meshes().size() == 1, "each of those inserts undone, the one mesh is left");
    // Removed as a body is, and back.
    const auto removed = doc.transact("remove", [&] { doc.addRemoveBodies({mesh}); });
    const bool gone = removed.ok && doc.body().meshes().empty() && doc.bodies().empty();
    doc.undo(); w.refreshAll(); pump(10);
    check(gone && doc.body().meshes().size() == 1, "Remove takes a mesh body out like any other, and Undo brings it back");

    // A damaged mesh from a file: a box with one side missing and a face
    // turned the wrong way.
    const QString bad = dir + "/damaged.stl";
    {
      fm::TriMesh hurt = fm::fromShape(BRepPrimAPI_MakeBox(gp_Pnt(60, 0, 0), 40, 30, 20).Shape());
      const int side = hurt.group.empty() ? 0 : hurt.group.front();
      std::vector<int> gone;
      for (int t = 0; t < int(hurt.t.size()); ++t) if (hurt.group[std::size_t(t)] == side) gone.push_back(t);
      fm::deleteTriangles(hurt, gone, false);
      fm::reverseTriangles(hurt, {0});
      check(fm::writeFile(bad.toStdString(), hurt, fm::Format::STL), "a damaged mesh is written to a file");
    }
    const bool openedBad = w.insertMesh(bad);
    pump(10); panel.flush(); pump(20);
    if (openedBad) panel.accept();
    pump(20);
    const fc::FeatureId scan = newest();
    m = measured(scan);
    check(scan != mesh && !m.closed && m.triangles == 10, "inserted, it is a second mesh body, and not closed (" + said(m) + ")");
    w.runCommand("mesh.repair"); pump(10);
    panel.setPicks("mesh", {refs::body(scan)});
    panel.flush(); pump(20);
    panel.accept(); pump(20);
    m = measured(scan);
    check(m.closed && m.consistent && m.triangles == 12 && std::fabs(m.volume - 24000) < 1e-6,
          "repaired: closed, every face outward, the box's volume (" + said(m) + ")");
    check(w.statusText().startsWith("1 hole filled"), "and what was done is said: " + w.statusText().toStdString());

    // Back into a solid: six flat faces, the box's volume.
    w.runCommand("mesh.solid"); pump(10);
    panel.setPicks("mesh", {refs::body(scan)});
    panel.flush(); pump(20);
    panel.accept(); pump(20);
    int flat = 0;
    if (!doc.body().isNull()) for (TopExp_Explorer f(doc.body().shape(), TopAbs_FACE); f.More(); f.Next()) ++flat;
    check(solidsOf(doc) == 1 && flat == 6 && std::fabs(volumeOf(doc) - 24000) < 1e-6 && doc.body().meshes().size() == 1,
          "turned into a solid: one body of six faces with the box's volume, the mesh gone (" + std::to_string(flat) +
          " faces, " + num(volumeOf(doc)) + " mm3, status: " + w.statusText().toStdString() + ")");
    w.doUndo(); pump(10);
    const bool meshAgain = solidsOf(doc) == 0 && doc.body().meshes().size() == 2;
    w.doRedo(); pump(10);
    check(meshAgain && solidsOf(doc) == 1 && doc.body().meshes().size() == 1, "Undo makes it a mesh again, Redo a solid");

    // Face groups, one of them taken out and the hole closed; and the line a
    // plane cuts the mesh along, as a sketch.
    w.runCommand("mesh.groups"); pump(10);
    panel.setPicks("mesh", {refs::body(mesh)});
    panel.flush(); pump(20);
    panel.accept(); pump(20);
    m = measured(mesh);
    check(m.groups == 6 && w.statusText() == "6 face groups", "its faces are sorted into groups by where it bends: " + w.statusText().toStdString());
    const int groupNo = doc.body().meshes().at(mesh).groups.empty() ? 0 : doc.body().meshes().at(mesh).groups.front();
    w.runCommand("mesh.smooth"); pump(10);
    panel.setPicks("mesh", {refs::body(mesh)}); panel.setPicks("groups", {refs::meshGroup(mesh, groupNo)});
    panel.flush(); pump(20);
    panel.accept(); pump(20);
    m = measured(mesh);
    check(m.closed && std::fabs(m.volume - 12000) < 1e-3 && w.statusText() == "10 passes",
          "smoothed inside one flat face group, it is the same shape (" + said(m) + ")");
    w.runCommand("mesh.erase"); pump(10);
    panel.setPicks("groups", {refs::meshGroup(mesh, groupNo)});
    panel.flush(); pump(20);
    panel.accept(); pump(20);
    m = measured(mesh);
    check(m.closed && std::fabs(m.volume - 12000) < 1e-3, "a face group erased and filled leaves it closed (" + said(m) + ")");
    const std::size_t before = doc.features().size();
    w.runCommand("mesh.section"); pump(10);
    panel.setPicks("mesh", {refs::body(mesh)}); panel.setPicks("plane", {refs::plane(0, 0)}); panel.setText("offset", "10");
    panel.flush(); pump(20);
    panel.accept(); pump(20);
    const fc::Feature& drawn = doc.features().back();
    std::size_t curves = 0;
    if (drawn.sketch) for (const auto& e : drawn.sketch->entities()) curves += e.type == GeomType::Line ? 1 : 0;
    check(doc.features().size() == before + 1 && drawn.kind == fc::FeatureKind::Sketch && curves == 4,
          "its section by a plane is a sketch of four lines (" + std::to_string(curves) + ", status: " + w.statusText().toStdString() + ")");

    // Saved and opened again: the meshes are in the design, not in the files.
    QFile::remove(bad);
    const QString saved = dir + "/mesh.fcad";
    const std::size_t count = doc.features().size();
    const fm::Measure kept = measured(mesh);
    check(w.saveFile(saved), "the design saves");
    w.newDesign(); pump(10);
    check(w.openFile(saved), "and opens again");
    pump(20);
    m = measured(mesh);
    check(doc.features().size() == count && doc.body().meshes().size() == 1 && m.triangles == kept.triangles && m.closed &&
              std::fabs(m.volume - kept.volume) < 1e-9 && solidsOf(doc) == 1 && std::fabs(volumeOf(doc) - 24000) < 1e-6,
          "with the mesh as it was and the solid made from the file that is gone (" + said(m) + ")");
    bool named = false;
    for (const auto& b : doc.bodies()) named = named || (b.mesh && b.name == "Scan");
    check(named, "still called Scan");
    w.showWorkspace("SOLID");
    w.newDesign(); pump(10);
  }

  if (section("mesh: what refuses one, what passes it by, and a big one"))
  {
    namespace fm = fc::mesh;
    const QString dir = QDir::tempPath() + "/facecad-selftest";
    QDir().mkpath(dir);
    const cmd::Registry& reg = cmd::Registry::instance();
    auto words = [](const QString& s) { return int(s.split(' ', Qt::SkipEmptyParts).size()); };
    auto newest = [&] { return doc.body().meshes().empty() ? fc::FeatureId(0) : doc.body().meshes().rbegin()->first; };
    auto measured = [&](fc::FeatureId id) {
      const auto at = doc.body().meshes().find(id);
      return at == doc.body().meshes().end() ? fm::Measure() : fm::measure(*at->second.mesh);
    };
    // A design in a line: each mesh body -- its faces, its volume, where it
    // starts along X -- then the exact ones.
    auto stateOf = [&](const fc::Document& d) {
      std::string s;
      for (const auto& [id, part] : d.body().meshes()) {
        const fm::Measure m = fm::measure(*part.mesh);
        s += "[" + std::to_string(id) + ": " + std::to_string(m.triangles) + " faces, " + num(m.volume) + ", from X " + num(m.lo.X()) +
             (m.closed ? ", closed] " : ", open] ");
      }
      return s + std::to_string(solidsOf(d)) + " solids, " + num(volumeOf(d));
    };
    // A command run on what `fill` gives it, and accepted. False, with what
    // its card said, when it would not go ahead.
    auto run = [&](const QString& id, const std::function<void()>& fill) {
      vp.clearSelection();
      w.runCommand(id); pump(5);
      fill();
      panel.flush(); pump(10);
      const bool ok = panel.running() && panel.previewOk();
      if (ok) panel.accept();
      else { note((id + " would not run: " + panel.error()).toStdString()); panel.cancel(); }
      pump(10);
      return ok;
    };
    // What a step just accepted has to be: said in a few words, undone and
    // done again, and the same design when it is saved and opened.
    int saves = 0;
    auto settled = [&](const std::string& what, const std::string& before) {
      const QString said = w.statusText();
      const std::string after = stateOf(doc);
      w.doUndo(); pump(5);
      const bool back = stateOf(doc) == before;
      w.doRedo(); pump(5);
      const bool again = stateOf(doc) == after;
      const std::string path = (dir + QString("/mesh-step-%1.fcad").arg(++saves)).toStdString();
      fc::Document opened;
      const bool same = fc::saveDocument(doc, path).ok && fc::loadDocument(path, opened).ok && stateOf(opened) == after;
      check(after != before && !said.isEmpty() && words(said) <= 5 && back && again && same,
            what + ": " + after + " (\"" + said.toStdString() + "\")" + (back ? "" : " -- UNDO DIFFERS") + (again ? "" : " -- REDO DIFFERS") +
                (same ? "" : " -- OPENED DIFFERS"));
    };

    // ---- the commands themselves: an icon each, and few words
    w.newDesign(); pump(5);
    w.showWorkspace("MESH"); pump(10);
    Toolbar* bar = w.workspaceBar();
    {
      QStringList without, wordy;
      int count = 0;
      for (const cmd::Def& d : reg.all()) {
        if (d.where.tab != "MESH") continue;
        ++count;
        if (!icons::has(d.iconName())) without << d.name;
        if (words(d.name) > 3 || words(shownName(d.name)) > 2) wordy << d.name;
        for (const cmd::Input& in : d.inputs) {
          if (words(in.label) > 3) wordy << d.name + ": " + in.label;
          if (words(in.hint) > 5) wordy << d.name + ": " + in.hint;
          for (const QString& o : in.options) if (words(o) > 3) wordy << d.name + ": " + o;
        }
      }
      if (!wordy.isEmpty()) note("wordy: " + wordy.join("; ").toStdString());
      check(count == 17 && without.isEmpty(), "each of the " + std::to_string(count) + " mesh commands has an icon (" +
                                                  std::to_string(without.size()) + " without)");
      check(wordy.isEmpty(), "and a name, labels and choices of a few words each (" + std::to_string(wordy.size()) + " wordy)");
      note("the mesh bar: " + bar->pages().join(" | ").toStdString() + " -- " + bar->labels().join(", ").toStdString());
      check(bar != w.modelBar() && bar->withoutIcons().isEmpty() && bar->pages().size() >= 4,
            "its bar has a page for each kind of command, no button without an icon");
    }

    // ---- the workspace switch
    {
      QTabBar* pill = nullptr;
      for (QTabBar* t : w.findChildren<QTabBar*>()) if (t->count() >= 4 && t->tabText(0) == "Solid") pill = t;
      const QString fourth = pill ? pill->tabText(3) : QString();
      check(pill && pill->currentIndex() == 3 && fourth.startsWith("Mesh") && w.workspace() == "MESH",
            "the workspace switch says Mesh in its fourth place (\"" + fourth.toStdString() + "\")");
      if (pill) pill->setCurrentIndex(0);
      pump(10);
      const bool solid = w.workspace() == "SOLID" && w.workspaceBar() == w.modelBar() && w.modelBar()->isVisible() && !bar->isVisible();
      if (pill) pill->setCurrentIndex(3);
      pump(10);
      check(solid && w.workspace() == "MESH" && w.workspaceBar() == bar && bar->isVisible(), "Solid brings the solid bar up, and Mesh the mesh bar back");
      ss.enter(SketchPlane()); pump(20);
      const bool sketching = ss.active() && w.sketchBarShown() && !bar->isVisible();
      w.runCommand("mesh.repair"); pump(5);
      const QString held = w.statusText();
      const bool off = !panel.running() && words(held) <= 4;
      w.discardSketch(); pump(20);
      check(sketching && off && !w.sketchBarShown() && w.workspace() == "MESH" && bar->isVisible(),
            "a sketch takes the bar over and holds a mesh command off (\"" + held.toStdString() + "\"); closed, the mesh bar is back");
    }

    // ---- nothing picked
    w.newDesign(); pump(5);
    {
      QStringList bad;
      for (const cmd::Def& d : reg.all()) {
        if (d.where.tab != "MESH") continue;
        vp.clearSelection();
        // (From the bar Insert Mesh asks for its file first: here its card is opened on none.)
        if (d.id == "mesh.insert") panel.start(d); else w.runCommand(d.id);
        pump(5); panel.flush(); pump(5);
        const bool open = panel.running();
        const QString said = panel.error();
        panel.accept(); pump(5);
        const bool waits = open && panel.running() && !panel.previewOk() && doc.features().empty();
        note((d.id + ": " + said).toStdString());
        if (!waits || said.isEmpty() || words(said) > 6) bad << d.id;
        panel.cancel(); pump(5);
      }
      check(bad.isEmpty(), "with nothing picked each mesh command waits, and says for what in a few words (" + bad.join(", ").toStdString() + ")");

      // A file that is not there, and one that is no mesh.
      const QString junk = dir + "/not-a-mesh.stl";
      { QFile f(junk); if (f.open(QIODevice::WriteOnly)) f.write("solid nothing\nthis is no mesh\n"); }
      for (const QString& path : {dir + "/no-such-file.stl", junk}) {
        const bool opened = w.insertMesh(path);
        pump(5); panel.flush(); pump(5);
        const QString said = panel.error();
        panel.accept(); pump(5);
        check(opened && panel.running() && !said.isEmpty() && words(said) <= 5 && doc.features().empty(),
              QFileInfo(path).fileName().toStdString() + " is not inserted: \"" + said.toStdString() + "\"");
        panel.cancel(); pump(5);
      }
    }

    // ---- an exact body and a mesh of it, side by side
    fc::FeatureId box = 0;
    doc.transact("box", [&] { box = doc.addBox(40, 30, 20); });
    w.refreshAll(); vp.setStandardView(0); vp.fitAll(); pump(10);
    std::string before = stateOf(doc);
    const bool tessellated = run("mesh.tessellate", [&] { panel.setPicks("body", {refs::body(box)}); panel.setText("longest", "5"); });
    const fc::FeatureId mesh = newest();
    const fc::FeatureId tessStep = doc.features().back().id;
    check(tessellated && mesh && solidsOf(doc) == 1 && doc.bodies().size() == 2, "tessellated and kept: the box, and a mesh of it");
    settled("Body to Mesh, the body kept", before);
    before = stateOf(doc);
    if (run("mesh.move", [&] { panel.setPicks("mesh", {refs::body(mesh)}); panel.setText("dx", "60"); })) settled("Mesh Move, 60 along X", before);
    const fc::FeatureId moveStep = doc.features().back().id;
    check(std::fabs(measured(mesh).lo.X() - 60) < 1e-9 && solidsOf(doc) == 1 && std::fabs(volumeOf(doc) - 24000) < 1e-6,
          "the mesh stands 60 along X, the box where it was");
    vp.setStandardView(0); vp.fitAll(); vp.repaint(); pump(20);

    // Each mesh command given the exact body (and Tessellate the mesh).
    {
      QStringList bad;
      const std::size_t n = doc.features().size();
      auto refusal = [&](const QString& label) {
        panel.flush(); pump(5);
        const QString said = panel.error();
        panel.accept(); pump(5);
        note((label + ": " + said).toStdString());
        if (!panel.running() || panel.previewOk() || said.isEmpty() || words(said) > 5 || doc.features().size() != n) bad << label;
        panel.cancel(); pump(5);
        if (doc.features().size() != n) { w.doUndo(); pump(5); }
      };
      for (const cmd::Def& d : reg.all()) {
        if (d.where.tab != "MESH" || d.id == "mesh.insert") continue;
        vp.clearSelection();
        w.runCommand(d.id); pump(5);
        for (const cmd::Input& in : d.inputs) {
          if (in.kind != cmd::Kind::Selection) continue;
          if (cmd::has(in.accepts, cmd::Accepts::Body)) panel.setPicks(in.id, {refs::body(d.id == "mesh.tessellate" ? mesh : box)});
          else if (cmd::has(in.accepts, cmd::Accepts::MeshGroup) && !in.optional) panel.setPicks(in.id, {refs::meshGroup(box, 0)});
          else if (cmd::has(in.accepts, cmd::Accepts::Plane)) panel.setPicks(in.id, {refs::plane(0, 2)});
        }
        refusal(d.id);
      }
      vp.clearSelection();
      w.runCommand("mesh.combine"); pump(5);
      panel.setPicks("mesh", {refs::body(mesh)}); panel.setPicks("tools", {refs::body(box)});
      refusal("mesh.combine with an exact body");
      check(bad.isEmpty(), "given an exact body for a mesh (and Tessellate a mesh), each refuses in a few words (" + bad.join(", ").toStdString() + ")");
    }

    // Each command that is not a mesh command and takes bodies, given the
    // mesh: with whatever else it needs (the box, an origin plane, an axis),
    // so that it gets as far as it can.
    {
      QStringList took, wordy;
      int tried = 0;
      const std::string was = stateOf(doc);
      for (const cmd::Def& d : reg.all()) {
        if (d.where.tab == "MESH" || !d.build) continue;
        for (const cmd::Input& in : d.inputs) {
          if (in.kind != cmd::Kind::Selection || !cmd::has(in.accepts, cmd::Accepts::Body)) continue;
          vp.clearSelection();
          panel.start(d); pump(2);
          for (const cmd::Input& other : d.inputs) {
            if (other.kind != cmd::Kind::Selection || other.id == in.id) continue;
            if (cmd::has(other.accepts, cmd::Accepts::Body)) panel.setPicks(other.id, {refs::body(box)});
            else if (cmd::has(other.accepts, cmd::Accepts::Plane)) panel.setPicks(other.id, {refs::plane(0, 2)});
            else if (cmd::has(other.accepts, cmd::Accepts::Axis)) panel.setPicks(other.id, {refs::axis(0, 2)});
          }
          panel.setPicks(in.id, {refs::body(mesh)});
          panel.flush(); pump(5);
          ++tried;
          const QString said = panel.error();
          note((d.id + " / " + in.id + ": " + (panel.previewOk() ? QString("TAKES IT") : said)).toStdString());
          if (panel.previewOk()) took << d.id;
          else if (said.contains("mesh") && words(said) > 6) wordy << d.id;
          panel.cancel(); pump(2);
        }
      }
      // Taking a body out of the design, or putting one in a part, is not
      // modelling: those two may.
      took.removeAll("modify.remove");
      took.removeAll("parts.part");
      check(tried > 5 && took.isEmpty() && stateOf(doc) == was,
            std::to_string(tried) + " commands for exact bodies given the mesh: none goes ahead on it (" + took.join(", ").toStdString() + ")");
      check(wordy.isEmpty(), "and what they say of it is a few words (" + std::to_string(wordy.size()) + " say more)");
    }

    // On the canvas: to a command that wants faces or edges the mesh is not
    // there; to one that wants face groups, the group under the cursor is.
    const QPointF onMesh = vp.toScreen(gp_Pnt(80, 15, 20));
    {
      bool unseen = true;
      for (const char* id : {"modify.fillet", "modify.shell"}) {
        vp.clearSelection();
        w.runCommand(id); pump(10);
        mouse.move(onMesh); pump(10);
        mouse.click(onMesh); pump(10);
        unseen = unseen && panel.running();
        for (const QString& in : panel.inputIds()) unseen = unseen && panel.args().picks(in).empty();
        panel.cancel(); pump(5);
      }
      check(unseen, "a click on the mesh gives Fillet and Shell nothing");
      // And every other command there is, opened and given that click: none
      // falls over, and none comes away with a face or an edge of the mesh.
      int opened = 0;
      QStringList wrong;
      for (const cmd::Def& d : reg.all()) {
        if (d.where.tab == "MESH" || d.where.tab == "SKETCH" || !d.build) continue;
        vp.clearSelection();
        panel.start(d); pump(2);
        if (!panel.running()) continue;
        mouse.click(onMesh); pump(2);
        panel.flush(); pump(2);
        ++opened;
        for (const cmd::Input& in : d.inputs)
          if (in.kind == cmd::Kind::Selection)
            for (const auto& k : panel.args().picks(in.id))
              if (k.feature == mesh && !refs::isBody(k) && !wrong.contains(d.id)) wrong << d.id;
        panel.cancel(); pump(2);
      }
      check(opened > 20 && wrong.isEmpty(), std::to_string(opened) + " other commands opened and clicked on the mesh: it is a body to them or nothing (" +
                                                wrong.join(", ").toStdString() + ")");
      vp.clearSelection();
      w.runCommand("mesh.erase"); pump(10);
      mouse.move(onMesh); pump(10);
      const bool lit = vp.hasHover() && refs::isMeshGroup(vp.hoverKey());
      mouse.click(onMesh); pump(10);
      const auto picked = panel.args().picks("groups");
      panel.flush(); pump(10);
      check(lit && picked.size() == 1 && refs::isMeshGroup(picked.front()) && picked.front().feature == mesh && panel.previewOk(),
            "Erase: the face group under the cursor lights up, and a click picks it");
      panel.cancel(); pump(5);
    }

    // What is not a command at all, with a mesh in the design.
    {
      vp.clearSelection();
      vp.setSelection({refs::body(mesh)}); pump(5);
      w.runMeasure(); pump(5);
      const QString one = w.statusText();
      vp.setSelection({refs::body(mesh), refs::body(box)}); pump(5);
      const QString two = w.statusText();
      w.closeInspect(); vp.clearSelection(); pump(5);
      note("Measure, the mesh: " + one.toStdString());
      note("Measure, the mesh and the box: " + two.toStdString());
      for (int mode = 1; mode <= 3; ++mode) { w.runAnalysis(mode); vp.repaint(); pump(5); }
      w.runAnalysis(3);
      w.runMinimumRadius();
      w.runSectionAnalysis(); pump(5);
      w.sectionOffset()->setValue(5); vp.repaint(); pump(10);
      const bool cut = vp.sectionOn();
      w.closeInspect(); vp.repaint(); pump(5);
      w.runBoundingBox();
      const QString size = w.statusText();
      w.runModelStatistics();
      const QString counts = w.statusText();
      w.runInterference();
      w.showPrint(true); pump(5); w.showPrint(false);
      vp.setSelection({refs::body(mesh)}); pump(5);
      w.runMassProperties();
      const QString mass = w.statusText();
      vp.clearSelection();
      w.selectAllBodies(); pump(5);
      const bool both = vp.selectionKeys().size() == 2;
      vp.setSelection({refs::body(box)}); pump(5);
      w.isolateSelection(true); pump(5);
      const bool alone = !vp.bodyVisible(mesh) && vp.bodyVisible(box);
      w.isolateSelection(false); vp.clearSelection(); pump(5);
      check(size.contains("100") && counts.contains("1 body") && counts.contains("1 mesh"),
            "the mesh counts in the design's size and in its statistics: \"" + size.toStdString() + "\", \"" + counts.toStdString() + "\"");
      check(cut && both && alone && vp.bodyVisible(mesh) && mass.contains("faces") && !w.factsText().isEmpty(),
            "Measure, the analyses, a section view, Select All and Isolate all pass a mesh by; Properties gives its counts");

      // A colour on it, as on any body.
      const int painted = vp.paintedCount();
      w.paintAppearance(Appearance::from("#d64545"), {refs::body(mesh)}, false); pump(10);
      vp.repaint(); pump(20);
      const QImage drawn = vp.frame();
      const QColor seen = drawn.isNull() ? QColor() : drawn.pixelColor(onMesh.toPoint());
      const bool red = doc.prop("color." + std::to_string(mesh)) == "#d64545" && vp.paintedCount() == painted + 1 &&
                       seen.isValid() && seen.red() > seen.blue() + 40 && seen.red() > seen.green() + 40;
      w.doUndo(); pump(10);
      check(red && doc.prop("color." + std::to_string(mesh)).empty(),
            "painted red, the mesh is drawn red (" + seen.name().toStdString() + "); Undo takes the colour off");
    }

    // The timeline: rolled back, a step turned off, a step deleted.
    {
      const std::string whole = stateOf(doc);
      emit w.timeline()->markerMoved(1); pump(20);
      const bool none = doc.body().meshes().empty() && solidsOf(doc) == 1 && w.browser()->bodyCount() == 1;
      emit w.timeline()->markerMoved(2); pump(20);
      const bool unmoved = std::fabs(measured(mesh).lo.X()) < 1e-9 && w.browser()->bodyCount() == 2;
      emit w.timeline()->markerMoved(3); pump(20);
      check(none && unmoved && stateOf(doc) == whole, "rolled back to before the mesh there is none; to before its move, it is unmoved; at the end, as it was");
      w.applyAndRefresh("Turned off", [&] { if (fc::Feature* f = doc.feature(moveStep)) f->suppressed = true; });
      pump(10);
      const bool offOk = std::fabs(measured(mesh).lo.X()) < 1e-9;
      w.applyAndRefresh("Turned on", [&] { if (fc::Feature* f = doc.feature(moveStep)) f->suppressed = false; });
      pump(10);
      w.applyAndRefresh("Turned off", [&] { if (fc::Feature* f = doc.feature(tessStep)) f->suppressed = true; });
      pump(10);
      const QString why = w.statusText();
      check(offOk && stateOf(doc) == whole && why.contains("Mesh is gone"),
            "its move turned off and on again; the mesh step is not turned off from under the move: \"" + why.toStdString() + "\"");
      const std::size_t n = doc.features().size();
      w.deleteFeature(tessStep); pump(10);
      const QString deleted = w.statusText();
      const bool gone = doc.features().size() == n - 2 && doc.body().meshes().empty() && solidsOf(doc) == 1;
      w.doUndo(); pump(10);
      check(gone && stateOf(doc) == whole, "the mesh step deleted takes its move along (\"" + deleted.toStdString() + "\"); Undo brings both back");
    }

    // Both kinds of body in one file, in every format that can be read back.
    struct Kind { const char* ending; bool text; };
    const std::vector<Kind> kinds = {{"stl", false}, {"stl", true}, {"obj", false}, {"ply", false}, {"ply", true}, {"3mf", false}, {"off", false}};
    auto startsWith = [](const QString& path, const char* letters) {
      QFile f(path);
      const QByteArray want(letters);
      return f.open(QIODevice::ReadOnly) && f.read(want.size()) == want;
    };
    {
      QStringList bad;
      const double want = volumeOf(doc) + measured(mesh).volume;
      for (const Kind& k : kinds) {
        const QString path = dir + QString("/both%1.%2").arg(k.text ? "-text" : "", k.ending);
        QFile::remove(path);
        fm::TriMesh back;
        const bool ok = w.exportTo(path, k.text) && fm::readFile(path.toStdString(), back) && !back.empty();
        const fm::Measure r = fm::measure(back);
        if (!ok || std::fabs(r.volume - want) > 1 || r.pieces != 2) bad << QString("%1%2 (%3)").arg(k.ending, k.text ? " text" : "").arg(r.volume);
      }
      const QString glb = dir + "/both.glb", usda = dir + "/both.usda";
      QFile::remove(glb); QFile::remove(usda);
      const bool others = w.exportTo(glb) && startsWith(glb, "glTF") && w.exportTo(usda) && startsWith(usda, "#usda");
      check(bad.isEmpty() && others, "the box and the mesh in one file read back as two pieces of their volumes, in each format (" +
                                         bad.join(", ").toStdString() + "); GLB and USD are written as such");
    }

    // A file that has changed since it was last inserted is read again.
    {
      const QString path = dir + "/twice.stl";
      auto writeBox = [&](double side) {
        return fm::writeFile(path.toStdString(), fm::fromShape(BRepPrimAPI_MakeBox(side, side, side).Shape()), fm::Format::STL);
      };
      auto insertIt = [&] {
        const bool opened = w.insertMesh(path);
        pump(10); panel.flush(); pump(10);
        if (opened) panel.accept();
        pump(10);
        return opened ? newest() : fc::FeatureId(0);
      };
      const bool one = writeBox(10);
      const fc::FeatureId first = insertIt();
      pump(30);
      const bool two = writeBox(20);
      const fc::FeatureId second = insertIt();
      check(one && two && first && second != first && std::fabs(measured(first).volume - 1000) < 1e-3 &&
                std::fabs(measured(second).volume - 8000) < 1e-3,
            "a file changed and inserted again comes in as it is now (" + num(measured(second).volume) + " mm3), the first as it was (" +
                num(measured(first).volume) + ")");
      QFile::remove(path);
      if (second != first) { w.doUndo(); pump(5); }
      if (first) { w.doUndo(); pump(5); }
    }

    // An inserted mesh is the design's own: its step is changed after the
    // file has gone.
    {
      const QString path = dir + "/both.ply";
      before = stateOf(doc);
      const bool opened = w.insertMesh(path);
      pump(10); panel.flush(); pump(10);
      if (opened) panel.accept();
      pump(10);
      const fc::FeatureId file = newest();
      const fc::FeatureId step = doc.features().back().id;
      const double was = measured(file).volume;
      if (opened && file != mesh) settled("Insert Mesh", before);
      QFile::remove(path);
      const std::size_t n = doc.features().size();
      w.editFeature(step); pump(10);
      const bool reopened = panel.running() && panel.editing() == step && panel.args().text("file") == path;
      panel.setChoice("unit", 1); panel.flush(); pump(10);
      const bool previewed = panel.previewOk();
      panel.accept(); pump(10);
      check(opened && reopened && previewed && !panel.running() && doc.features().size() == n && std::fabs(was) > 1 &&
                std::fabs(measured(file).volume / was - 1000) < 1e-6,
            "its step reopened and its unit changed to cm: a thousand times the volume, from the design's own copy (\"" +
                w.statusText().toStdString() + "\")");
    }

    // ---- the commands the first mesh section leaves out, each on its card
    w.newDesign(); pump(5);
    doc.transact("box", [&] { box = doc.addBox(40, 30, 20); });
    w.refreshAll(); vp.setStandardView(0); vp.fitAll(); pump(10);
    {
      before = stateOf(doc);
      if (run("mesh.tessellate", [&] { panel.setPicks("body", {refs::body(box)}); panel.setText("longest", "5"); panel.setFlag("keep", false); }))
        settled("Body to Mesh, the body not kept", before);
      const fc::FeatureId a = newest();
      auto onA = [&] { panel.setPicks("mesh", {refs::body(a)}); };
      auto atX20 = [&] { panel.setPicks("plane", {refs::plane(0, 2)}); panel.setText("offset", "20"); };

      before = stateOf(doc);
      // (Scored at 17, where no edge of the mesh runs already.)
      if (run("mesh.planecut", [&] { onA(); atX20(); panel.setText("offset", "17"); panel.setChoice("keep", 3); }))
        settled("Plane Cut, all of it scored", before);
      check(doc.body().meshes().size() == 1 && std::fabs(measured(a).volume - 24000) < 1e-3 && measured(a).closed, "scored: one body, all its volume");

      before = stateOf(doc);
      if (run("mesh.planecut", [&] { onA(); atX20(); panel.setChoice("keep", 2); })) settled("Plane Cut, both sides kept", before);
      const fc::FeatureId b = newest();
      check(doc.body().meshes().size() == 2 && b != a && std::fabs(measured(a).volume - 12000) < 1e-3 && std::fabs(measured(b).volume - 12000) < 1e-3 &&
                w.browser()->bodyCount() == 2,
            "two bodies of half the volume each, both listed");
      auto onB = [&] { panel.setPicks("mesh", {refs::body(b)}); };

      // "Only in" means face groups of the mesh that was picked.
      {
        const auto found = doc.body().meshes().find(b);
        const int far = found == doc.body().meshes().end() || found->second.groups.empty() ? 0 : found->second.groups.front();
        vp.clearSelection();
        w.runCommand("mesh.smooth"); pump(5);
        onA(); panel.setPicks("groups", {refs::meshGroup(b, far)});
        panel.flush(); pump(10);
        const QString said = panel.error();
        check(panel.running() && !panel.previewOk() && said == "Face group of another mesh",
              "Smooth, only in a face group of the OTHER mesh, is refused: \"" + said.toStdString() + "\"");
        panel.cancel(); pump(5);
      }

      before = stateOf(doc);
      if (run("mesh.move", [&] { onB(); panel.setText("dx", "30"); panel.setFlag("copy", true); })) settled("Mesh Move, a copy 30 along X", before);
      const fc::FeatureId c = newest();
      check(doc.body().meshes().size() == 3 && c != b && std::fabs(measured(c).lo.X() - 50) < 1e-9 && std::fabs(measured(b).lo.X() - 20) < 1e-9,
            "a third body 30 further along, the one it was copied from where it was");

      before = stateOf(doc);
      if (run("mesh.scale", [&] { onB(); panel.setText("s", "2"); })) settled("Mesh Scale, by two", before);
      const fc::FeatureId scaleStep = doc.features().back().id;
      check(std::fabs(measured(b).volume - 96000) < 1e-3, "eight times the volume");

      // A step changed afterwards opens on what it was given.
      {
        const std::size_t n = doc.features().size();
        w.editFeature(scaleStep); pump(10);
        const bool reopened = panel.running() && panel.editing() == scaleStep && panel.args().picks("mesh").size() == 1 &&
                              std::fabs(panel.args().number("s") - 2) < 1e-12;
        panel.setText("s", "3"); panel.flush(); pump(10);
        panel.accept(); pump(10);
        const bool changed = !panel.running() && doc.features().size() == n && std::fabs(measured(b).volume - 324000) < 1e-3;
        w.doUndo(); pump(10);
        check(reopened && changed && std::fabs(measured(b).volume - 96000) < 1e-3,
              "Edit Feature on the scale: its mesh and its factor are there; changed to 3 it is 27 times the volume, and Undo makes it 8 again");
      }

      before = stateOf(doc);
      if (run("mesh.reverse", [&] { onA(); })) settled("Mesh Reverse", before);
      check(std::fabs(measured(a).volume + 12000) < 1e-3, "inside out: its volume is negative");
      vp.setSelection({refs::body(a)}); pump(5);
      check(w.statusText().contains("Inside out"), "and its properties say so: " + w.statusText().toStdString());
      before = stateOf(doc);
      if (run("mesh.reverse", [&] { onA(); })) settled("Mesh Reverse, again", before);

      before = stateOf(doc);
      if (run("mesh.combine", [&] { onA(); panel.setPicks("tools", {refs::body(c)}); panel.setChoice("how", 3); })) settled("Mesh Combine, merged", before);
      check(doc.body().meshes().size() == 2 && measured(a).pieces == 2 && std::fabs(measured(a).volume - 24000) < 1e-3, "one body of two pieces, the tool gone");

      before = stateOf(doc);
      if (run("mesh.separate", [&] { onA(); })) settled("Separate, into pieces", before);
      check(doc.body().meshes().size() == 3 && measured(a).pieces == 1 && w.browser()->bodyCount() == 3, "three bodies again, each one piece");

      before = stateOf(doc);
      if (run("mesh.shell", [&] { onA(); panel.setText("thickness", "2"); })) settled("Mesh Shell, a wall of 2", before);
      check(measured(a).volume < 12000 - 1 && measured(a).volume > 0 && measured(a).closed, "hollow: less volume, still closed");

      before = stateOf(doc);
      if (run("mesh.remesh", [&] { onB(); panel.setText("edge", "8"); })) settled("Remesh, to an edge of 8", before);
      check(measured(b).closed && std::fabs(measured(b).volume - 96000) < 96, "the same shape in other faces");

      // Saved by the window and opened by it: all three as they were.
      const std::string whole = stateOf(doc);
      const QString saved = dir + "/mesh-all.fcad";
      const bool wrote = w.saveFile(saved);
      w.newDesign(); pump(10);
      const bool read = w.openFile(saved);
      pump(20);
      check(wrote && read && stateOf(doc) == whole && w.browser()->bodyCount() == 3, "saved and opened by the window, the three mesh bodies are as they were");
    }

    // ---- a design with no mesh in it, in every mesh format
    w.newDesign(); pump(5);
    doc.transact("box", [&] { doc.addBox(40, 30, 20); });
    w.refreshAll(); pump(10);
    {
      QStringList bad;
      for (const Kind& k : kinds) {
        const QString path = dir + QString("/exact%1.%2").arg(k.text ? "-text" : "", k.ending);
        QFile::remove(path);
        fm::TriMesh back;
        const bool ok = w.exportTo(path, k.text) && fm::readFile(path.toStdString(), back) && !back.empty();
        const fm::Measure r = fm::measure(back);
        if (!ok || !r.closed || std::fabs(r.volume - 24000) > 1) bad << QString("%1%2").arg(k.ending, k.text ? " text" : "");
      }
      const QString glb = dir + "/exact.glb", usda = dir + "/exact.usda";
      QFile::remove(glb); QFile::remove(usda);
      const bool others = w.exportTo(glb) && startsWith(glb, "glTF") && w.exportTo(usda) && startsWith(usda, "#usda");
      check(bad.isEmpty() && others, "an exact box goes out in each mesh format and reads back closed, with its volume (" + bad.join(", ").toStdString() + ")");
    }

    // ---- a big one: a ball of more than a hundred thousand faces, timed
    w.newDesign(); pump(5);
    {
      fc::FeatureId ball = 0;
      doc.transact("ball", [&] { ball = doc.addSphere(gp_Pnt(0, 0, 0), 50); });
      w.refreshAll(); vp.setStandardView(0); vp.fitAll(); pump(10);
      QElapsedTimer t;
      auto secs = [](qint64 ms) { return num(double(ms) / 1000) + " s"; };
      vp.clearSelection();
      w.runCommand("mesh.tessellate"); pump(5);
      panel.setPicks("body", {refs::body(ball)}); panel.setFlag("keep", false);
      int big = 0;
      qint64 previewed = 0;
      for (const char* deviation : {"0.004", "0.002", "0.001", "0.0005"}) {
        panel.setText("deviation", deviation);
        t.start();
        panel.flush(); pump(5);
        previewed = t.elapsed();
        big = doc.body().meshes().empty() ? 0 : int(doc.body().meshes().rbegin()->second.mesh->t.size());
        if (big >= 100000) break;
      }
      t.start();
      panel.accept(); pump(5);
      const qint64 accepted = t.elapsed();
      const fc::FeatureId first = newest();
      t.start();
      vp.fitAll(); vp.repaint(); pump(5);
      const qint64 drawn = t.elapsed();
      const QPointF mid(vp.width() / 2.0, vp.height() / 2.0);
      t.start();
      mouse.move(mid); pump(5);
      const qint64 hovered = t.elapsed();
      w.setSelectionFilter(cmd::Accepts::Any);
      vp.clearSelection();
      t.start();
      mouse.click(mid); pump(5);
      const qint64 picked = t.elapsed();
      const bool whole = vp.selectionKeys().size() == 1 && vp.selectionKeys().front() == refs::body(first);
      check(big >= 100000 && measured(first).triangles == big && whole && previewed < 20000 && accepted < 20000 && drawn < 3000 &&
                hovered < 3000 && picked < 5000,
            "a ball of " + fc::countText(big) + " faces: previewed in " + secs(previewed) + ", accepted in " + secs(accepted) + ", drawn in " +
                secs(drawn) + ", found by the cursor in " + secs(hovered) + ", picked whole in " + secs(picked));

      vp.clearSelection();
      const QString path = dir + "/ball.stl";
      QFile::remove(path);
      t.start();
      const bool wrote = w.exportTo(path);
      const qint64 written = t.elapsed();
      t.start();
      const bool opened = w.insertMesh(path);
      pump(5); panel.flush(); pump(5);
      const qint64 read = t.elapsed();
      t.start();
      panel.setFlag("ground", true); panel.flush(); pump(5);
      const qint64 again = t.elapsed();
      t.start();
      if (opened) panel.accept();
      pump(5);
      const qint64 inserted = t.elapsed();
      const fc::FeatureId file = newest();
      check(wrote && opened && file != first && measured(file).triangles == big && std::fabs(measured(file).lo.Z()) < 1e-3 && written < 10000 &&
                read < 30000 && again < 20000 && inserted < 20000,
            "written as STL in " + secs(written) + "; inserted again: read and previewed in " + secs(read) + ", an option changed in " +
                secs(again) + ", accepted in " + secs(inserted));

      w.runCommand("mesh.reduce"); pump(5);
      panel.setPicks("mesh", {refs::body(file)}); panel.setChoice("mode", 1); panel.setText("share", "0.5");
      t.start();
      panel.flush(); pump(5);
      const qint64 reducing = t.elapsed();
      t.start();
      panel.accept(); pump(5);
      const qint64 reduced = t.elapsed();
      const int fewer = measured(file).triangles;
      t.start();
      w.doUndo(); pump(5);
      const qint64 undone = t.elapsed();
      t.start();
      w.doRedo(); pump(5);
      const qint64 redone = t.elapsed();
      check(fewer <= big / 2 + 8 && fewer > big / 4 && measured(file).closed && measured(file).triangles == fewer && reducing < 60000 &&
                reduced < 60000 && undone < 10000 && redone < 60000,
            "reduced by half to " + fc::countText(fewer) + " faces: previewed in " + secs(reducing) + ", accepted in " + secs(reduced) +
                ", Undo in " + secs(undone) + ", Redo in " + secs(redone));

      const std::string whole2 = stateOf(doc);
      const QString saved = dir + "/ball.fcad";
      t.start();
      const bool kept = w.saveFile(saved);
      const qint64 save = t.elapsed();
      const qint64 size = QFileInfo(saved).size();
      w.newDesign(); pump(5);
      t.start();
      const bool back = w.openFile(saved);
      pump(5);
      const qint64 open = t.elapsed();
      check(kept && back && stateOf(doc) == whole2 && save < 20000 && open < 120000,
            "saved in " + secs(save) + " (" + std::to_string(size / 1000000) + " MB), opened in " + secs(open) + ", the two balls as they were");
      // (Megabytes each: not left behind.)
      QFile::remove(saved); QFile::remove(path);
    }
    w.showWorkspace("SOLID");
    w.newDesign(); pump(10);
  }

  // Plugins: a program edits the design file; it comes back as one step that
  // Undo takes away, and a plugin that fails changes nothing (Plugins.cpp).
  if (section("plugins"))
  {
    w.newDesign(); pump(10);
    QTemporaryDir dir;
    auto put = [&](const QString& name, const QByteArray& text) {
      QFile f(dir.filePath(name));
      if (f.open(QIODevice::WriteOnly | QIODevice::Truncate)) f.write(text);
    };
    put("plugin.json", R"({"id": "st", "name": "Self Test", "command": ["python3", "edit.py"],
                          "args": [{"name": "r", "type": "length", "default": 7}]})");
    // Adds a user parameter and a sketch whose circle is sized by it.
    put("edit.py", R"PY(import json, sys
a = sys.argv
path = a[a.index('--document') + 1]
vals = json.load(open(a[a.index('--args') + 1]))
d = json.load(open(path))
d['parameters'] = [q for q in d.get('parameters', []) if q['name'] != 'st_r'] + [{'name': 'st_r', 'value': vals['r'], 'expression': ''}]
d['features'].append({'id': d['nextId'], 'kind': 'Sketch', 'name': 'Plugin sketch', 'suppressed': False,
  'axisOrigin': [0, 0, 0], 'axisDir': [0, 0, 1], 'planeOrigin': [0, 0, 0], 'planeNormal': [0, 0, 1],
  'planeXDir': [1, 0, 0], 'hasPlaneFace': False, 'profiles': [], 'props': {'plugin': 'st'}, 'params': [], 'refs': [],
  'sketch': {'entities': [{'id': 1, 'type': 'Circle', 'name': 'c', 'construction': False, 'values': [0, 0, 1]}],
             'constraints': [{'id': 1, 'type': 'Diameter', 'name': 'cd', 'operands': [1], 'parts': [0], 'value': 2,
                              'driving': True, 'alignment': 'Unset', 'halfSpace': 0, 'expression': '2*st_r'}]}})
d['nextId'] += 1
json.dump(d, open(path, 'w'))
print('NOTE: added a sketch')
)PY");
    plugins::Plugin p;
    QString err;
    QFile mf(dir.filePath("plugin.json"));
    check(mf.open(QIODevice::ReadOnly) && plugins::parseManifest(mf.readAll(), dir.path(), p, err),
          "a plugin's manifest reads");
    const std::size_t before = doc.features().size();
    int asked = 0;
    QJsonObject offered;
    gPluginDialogOverride = [&](const plugins::Plugin&, QJsonObject& v) { ++asked; offered = v; v["r"] = 9.0; return true; };
    w.runPlugin(p); pump(10);
    auto paramValue = [&](const std::string& n) {
      for (const auto& u : doc.userParameters()) if (u.name == n) return u.value;
      return -1.0;
    };
    const fc::Feature* made = doc.features().empty() ? nullptr : &doc.features().back();
    check(asked == 1 && offered.value("r").toDouble() == 7, "it asks first, starting from the manifest's default");
    check(doc.features().size() == before + 1 && made && made->name == "Plugin sketch",
          "what the plugin wrote is in the design");
    check(paramValue("st_r") == 9 && doc.props().count("plugin:st") == 1,
          "with its parameter, and the values it was run with kept");
    double radius = 0;
    if (made) {
      if (const fc::sketch::Sketch* sk = doc.sketchOf(made->id)) {
        double cx, cy;
        sk->circleOf(1, cx, cy, radius);
      }
    }
    check(std::fabs(radius - 9) < 1e-6, "and its dimension follows the parameter: radius " + num(radius));
    w.runPlugin(p); pump(10);
    check(asked == 2 && offered.value("r").toDouble() == 9, "run again, it starts from the values kept in the design");
    check(doc.features().size() == before + 2, "and runs again");
    doc.undo(); w.refreshAll(); pump(5);
    check(doc.features().size() == before + 1, "Undo takes back one run, whole");
    put("edit.py", "import sys\nsys.stderr.write('nothing to do here')\nsys.exit(4)\n");
    const std::size_t now = doc.features().size();
    const auto params = doc.userParameters().size();
    w.runPlugin(p); pump(10);
    check(doc.features().size() == now && doc.userParameters().size() == params,
          "a plugin that fails leaves the design as it was");
    gPluginDialogOverride = [&](const plugins::Plugin&, QJsonObject&) { return false; };
    w.runPlugin(p); pump(5);
    check(doc.features().size() == now, "Cancel runs nothing");
    gPluginDialogOverride = nullptr;
    w.newDesign(); pump(10);
  }

  // Parts, and the fits that place them: a layer over the model (SelfTestParts.cpp).
  if (section("parts and fits"))
  {
    selfTestParts(w, check);
    w.newDesign(); pump(10);
  }

  // What an AI can do here, and every way it is reached (ai/SelfTestAi.cpp).
  if (section("ai")) selfTestAi(w, check);

  // The verdict, after everything that can fail has had its turn.
  std::printf("\n%s (%d failure%s)\n", failures ? "SELFTEST FAILED" : "SELFTEST PASSED",
              failures, failures == 1 ? "" : "s");
  (void)topOf;
  return failures;
}

int selfShot(const char* dir) {
  QDir().mkpath(dir);
  MainWindow w;
  w.setUnsavedAnswer(QMessageBox::Discard);
  w.resize(1360, 880);
  w.show();
  Viewport& vp = *w.viewport();
  vp.ensureInitialized();
  pump(200);
  SketchSession& ss = *w.sketchSession();
  Mouse mouse{&vp};
  auto P = [&](double u, double v) { return vp.toScreen(ss.plane().to3d(u, v)); };
  const QString base = QString::fromLocal8Bit(dir);
  int n = 0;
  auto shot = [&](const char* name) {
    vp.repaint(); pump(60);
    const QString path = QString("%1/%2-%3.png").arg(base).arg(++n, 2, 10, QChar('0')).arg(name);
    // What the X server actually shows, not a re-render: the pixels a person
    // would see.
#if defined(__APPLE__)
    // (Qt cannot read the screen there, and what grab() makes leaves out what
    // is drawn over the canvas. The system's own program needs leave to.)
    const QRect at = w.frameGeometry() & w.screen()->geometry();
    QProcess::execute("/usr/sbin/screencapture", {"-x", "-R", QString("%1,%2,%3,%4").arg(at.x()).arg(at.y()).arg(at.width()).arg(at.height()), path});
#else
    QGuiApplication::primaryScreen()->grabWindow(w.winId()).save(path);
#endif
    std::printf("wrote %s\n", path.toLocal8Bit().constData());
  };

  // "--shot DIR --only parts": the pictures of parts and fits, and no others.
  if (const QStringList args = QCoreApplication::arguments(); args.contains("--only") && args.contains("parts")) {
    selfShotParts(w, shot);
    return 0;
  }
  // "--shot DIR --only new": constraining, and the AI column.
  if (const QStringList args = QCoreApplication::arguments(); args.contains("--only") && args.contains("new")) {
    selfShotAi(w, shot);
    return 0;
  }
  shot("empty");
  w.action("Create Sketch")->trigger();
  pump(80);
  shot("choose-plane");
  mouse.click(vp.toScreen(gp_Pnt(30, -30, 0)));
  pump(80);
  w.action("2-Point Rectangle")->trigger();
  mouse.click(P(0, 0));
  mouse.move(P(30, 18));
  shot("rectangle-preview");
  mouse.click(P(40, 25));
  shot("rectangle-sizes-offered");
  ss.values().field(0)->typeText("40"); ss.values().pressTab();
  ss.values().field(1)->typeText("25"); ss.values().pressEnter();
  w.action("Center Diameter Circle")->trigger();
  mouse.drag(P(20, 12.5), P(26, 12.5));
  mouse.key(Qt::Key_Escape); mouse.key(Qt::Key_Escape);
  w.action("Sketch Dimension")->trigger();
  mouse.click(P(26, 12.5));
  mouse.click(P(31, 31));
  shot("dimension-being-typed");
  ss.values().field(0)->typeText("d2 / 2"); ss.values().pressEnter();
  w.action("Select")->trigger();
  mouse.move(P(20, 12.5));
  shot("sketch-constrained");
  // What is selected is offered its constraints, beside it.
  mouse.click(P(20, 18.5));
  mouse.click(P(10, 0), Qt::ShiftModifier);
  pump(40);
  shot("sketch-constraints-offered");
  ss.clearSelection();
  ss.selectAll();
  ss.startMoveTriad(false);
  shot("sketch-move-triad");
  ss.endMoveTriad();
  ss.clearSelection();
  // The windows of the sketch tools that have one.
  ss.selectAll();
  w.setSketchTool(SketchTool::Offset);
  pump(20);
  shot("sketch-offset-window");
  mouse.key(Qt::Key_Escape);
  ss.clearSelection();
  w.setSketchTool(SketchTool::SketchFillet);
  pump(20);
  shot("sketch-round-window");
  mouse.key(Qt::Key_Escape);
  w.action("Finish Sketch")->trigger();
  pump(80);
  vp.setStandardView(0);
  pump(80);
  shot("sketch-finished");

  const fc::FeatureId sk = w.doc().features().front().id;
  w.action("Extrude")->trigger();
  pump(60); vp.repaint(); pump(30);
  QPointF at;
  if (vp.screenPointOf(refs::profile(sk, 0), at)) { mouse.move(at); shot("extrude-hover-profile"); mouse.click(at); }
  w.panel()->setText("h", "10");
  w.panel()->flush();
  shot("extrude-preview");
  if (w.panel()->hasMore()) { w.panel()->setMoreOpen(true); pump(60); shot("extrude-more"); }
  w.panel()->accept();
  pump(60);
  vp.fitAll();
  pump(60);
  const QPointF edge = vp.toScreen(gp_Pnt(20, 25, 10));
  mouse.move(edge);
  shot("edge-hover");
  // One face selected: its sizes, on it.
  mouse.click(vp.toScreen(gp_Pnt(40, 12, 5)));
  pump(40);
  shot("sizes-on-face");
  mouse.click(vp.toScreen(gp_Pnt(20, 12.5, 10)));
  pump(40);
  shot("sizes-on-top");
  mouse.click(vp.toScreen(gp_Pnt(400, 400, 400)));
  mouse.click(edge);
  mouse.click(vp.toScreen(gp_Pnt(40, 12, 5)), Qt::ShiftModifier);
  shot("edge-and-face-selected");
  mouse.click(vp.toScreen(gp_Pnt(400, 400, 400)));
  mouse.click(edge);
  w.action("Fillet")->trigger();
  w.panel()->setText("r", "3");
  w.panel()->flush();
  shot("fillet-preview");
  w.panel()->accept();
  pump(60);
  mouse.click(vp.toScreen(gp_Pnt(400, 400, 400)));
  shot("model-with-timeline");
  if (w.buildRunner() && qEnvironmentVariableIntValue("FACECAD_SYNC_BUILD") != 1) {
    // (It is off unless switched on: on for this one picture.)
    w.buildRunner()->setEnabled(true);
    // A rebuild in the background, part way: the extrusion is being built
    // again (the arc turning over its box), the round is still to come (faint,
    // with a ring), the sketch before them is as it was. Every step is made
    // slow for it; the picture is taken from inside the wait.
    fc::Document& d = w.doc();
    const fc::FeatureId pad = d.features()[1].id;
    fc::Document::setSlowStepForTests(700);
    QTimer snap;
    snap.setSingleShot(true);
    QObject::connect(&snap, &QTimer::timeout, &w, [&] {
      if (!w.buildRunner()->waiting()) return;
      w.timeline()->showBuildNow();
      pump(260);                              // a part of a turn of the arc
      shot("building-in-the-background");
    });
    snap.start(120);
    d.transact("taller", [&] {
      for (auto& q : d.feature(pad)->params) if (std::fabs(q.value - 10) < 1e-9) q.value = 11;
    });
    fc::Document::setSlowStepForTests(0);
    w.doUndo();
    w.buildRunner()->setEnabled(prefs().backgroundBuild);
    w.refreshAll();
    pump(60);
  }
  w.showStepCard(w.doc().features()[1].id);
  pump(40);
  shot("step-card");
  w.stepCard()->hide();
  w.openCommandSearch();
  pump(40);
  shot("command-search-empty");
  w.commandSearch()->setText("fil");
  pump(40);
  shot("command-search");
  w.commandSearch()->hide();
  vp.setFocus();

  // Inspect and display, on a part with curves in it.
  w.doc().transact("sphere", [&] { w.doc().addSphere(gp_Pnt(20, 12.5, 10), 9, 1); });
  w.refreshAll();
  vp.fitAll(); pump(40);
  w.runAnalysis(1); shot("zebra");
  w.runAnalysis(2); shot("curvature-map");
  w.runAnalysis(3); shot("draft-analysis");
  w.runAnalysis(5); shot("environment-map");
  w.runAnalysis(5);
  {
    ParametersDialog pd(w.doc(), &w);
    pd.setParameter("thickness", "3");
    pd.setParameter("width", "thickness * 12");
    pd.show();
    pump(120);
    const QString path = QString("%1/%2-parameters.png").arg(base).arg(++n, 2, 10, QChar('0'));
    QGuiApplication::primaryScreen()->grabWindow(pd.winId()).save(path);
    std::printf("wrote %s\n", path.toLocal8Bit().constData());
  }
  vp.setVisualStyle(2); shot("shaded-hidden-edges");
  vp.setVisualStyle(5); shot("visible-edges-only");
  vp.setVisualStyle(1);
  w.runSectionAnalysis(); shot("section");
  w.closeInspect();
  // A form, with its cage.
  w.newDesign();
  pump(20);
  {
    fc::Cage cage = fc::formBox(gp_Pnt(0, 0, 20), 40, 30, 40, 2);
    fc::extrudeFaces(cage, {12}, 15);
    w.doc().transact("form", [&] { w.doc().addForm(fc::cageToText(cage), 3); });
  }
  w.refreshAll();
  w.showWorkspace(2);
  vp.fitAll(); pump(40);
  shot("form-with-cage");
  w.showWorkspace(0);
  // Round bodies: no line where a cylinder or a ball closes on itself.
  w.newDesign();
  pump(20);
  w.doc().transact("round bodies", [&] {
    w.doc().addCylinderOp(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1), 15, 40, 0);
    w.doc().addSphere(gp_Pnt(50, 0, 20), 18, 0);
    w.doc().addBoxAt(-60, -15, 0, 30, 30, 30, 0);
  });
  w.refreshAll();
  vp.fitAll(); pump(40);
  shot("round-bodies");
  // A plain box: each of its three sizes on the edge it is the length of.
  w.newDesign();
  w.doc().transact("box", [&] { w.doc().addBoxAt(0, 0, 0, 40, 30, 20, 0); });
  w.refreshAll();
  vp.setStandardView(0);
  vp.fitAll();
  pump(60);
  mouse.click(vp.toScreen(gp_Pnt(20, 15, 20)));
  pump(60);
  shot("sizes-box");

  // ---- the five newer things, each as it looks -----------------------------
  auto cellAt = [&](fc::Kind kind, const gp_Pnt& p) {
    for (const auto& k : w.doc().body().keys()) {
      const fc::Resolved r = w.doc().body().resolve(k);
      if (k.kind != kind || r.conf != fc::Confidence::Exact || r.shapes.empty()) continue;
      GProp_GProps g;
      if (kind == fc::Kind::Edge) BRepGProp::LinearProperties(r.one(), g); else BRepGProp::SurfaceProperties(r.one(), g);
      if (g.CentreOfMass().Distance(p) < 1e-6) return k;
    }
    return fc::ElementKey();
  };
  // The extrude's two ends: End 1 to a face of the box, End 2 the same.
  vp.clearSelection();
  fc::FeatureId boss = 0;
  w.doc().transact("sketch", [&] {
    boss = w.doc().addSketch();
    w.doc().setSketchPlane(boss, gp_Pnt(60, 15, 10), gp_Dir(1, 0, 0), gp_Dir(0, 1, 0));
    w.doc().sketchOf(boss)->addCircle(0, 0, 6);
  });
  w.refreshAll();
  vp.fitAll();
  pump(60);
  {
    const fc::ElementKey side = cellAt(fc::Kind::Face, gp_Pnt(40, 15, 10));
    w.runCommand("solid.extrude");
    pump(40);
    w.panel()->setPicks("profile", {refs::profile(boss, 0)});
    w.panel()->setChoice("end1", 1);
    w.panel()->setPicks("to", {side});
    w.panel()->setChoice("end2", 1);
    w.panel()->flush();
    pump(80);
    shot("extrude-ends");
    w.panel()->accept();
    pump(60);
  }
  // The command line: a command and its values, read back row by row.
  vp.setSelection({cellAt(fc::Kind::Edge, gp_Pnt(20, 0, 20))});
  pump(40);
  w.openCommandSearch();
  w.commandSearch()->setText("chamfer");
  pump(60);
  shot("command-line-forms");
  w.commandSearch()->setText("box 40 30");
  pump(60);
  shot("command-line-values");
  w.commandSearch()->setText("chamfer2 3 1");
  pump(60);
  shot("command-line");
  w.commandSearch()->setText("extrude to face sym cut");
  pump(60);
  shot("command-line-missing");
  w.commandSearch()->hide();
  vp.setFocus();
  vp.clearSelection();
  // Later steps, faint: rolled back to the box, what comes after it in outline.
  w.setLaterFaint(true);
  w.doc().transact("roll", [&] { w.doc().setMarker(1); });
  w.refreshAll();
  pump(80);
  shot("later-steps-faint");
  w.laterToEnd();
  pump(60);
  w.setLaterFaint(false);
  // The result while sketching: the boss's sketch open, the finished part in a card.
  w.setResultWhileSketching(true);
  w.editSketch(boss);
  pump(300);
  shot("result-while-sketching");
  w.discardSketch();
  pump(60);
  w.setResultWhileSketching(false);
  // Guards: one that holds and one that is broken, on the model and listed;
  // and the field a limit is typed into.
  vp.setStandardView(0);
  vp.fitAll();
  pump(80);
  w.addGuard(cellAt(fc::Kind::Face, gp_Pnt(20, 0, 10)), cellAt(fc::Kind::Face, gp_Pnt(20, 30, 10)), ">= 25");
  w.addGuard(cellAt(fc::Kind::Face, gp_Pnt(20, 15, 20)), cellAt(fc::Kind::Face, gp_Pnt(20, 15, 0)), "<= 15");
  pump(80);
  shot("guards");
  w.beginGuard(cellAt(fc::Kind::Face, gp_Pnt(0, 15, 10)), cellAt(fc::Kind::Edge, gp_Pnt(40, 0, 10)));
  pump(80);
  shot("guard-field");
  // Parts and fits: the Fit card, a fit's number on the model, the switch
  // off, the tree, the clash lamp (SelfTestParts.cpp).
  w.typeGuard(">= 1");            // (the field of the picture before, closed)
  selfShotParts(w, shot);
  return 0;
}
