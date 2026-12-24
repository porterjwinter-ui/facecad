#include "Viewport.hpp"
#include <Standard_ErrorHandler.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopLoc_Location.hxx>
#include <IntCurvesFace_ShapeIntersector.hxx>
#include <gp_Lin.hxx>
#include <Prs3d_IsoAspect.hxx>
#include <TColStd_HArray1OfInteger.hxx>
#include <Poly_Triangulation.hxx>
#include <TopoDS_Iterator.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRepLProp_CLProps.hxx>
#include <AIS_Triangulation.hxx>
#include "Materials.hpp"
#include "Appearance.hpp"
#include <AIS_ColoredShape.hxx>
#include <AIS_ColoredDrawer.hxx>
#include <AIS_ListOfInteractive.hxx>
#include <QImage>
#include <Image_PixMap.hxx>
#include <AIS_TexturedShape.hxx>
#include <gp_Ax3.hxx>

#include "Cursors.hpp"
#include "Refs.hpp"
#include "SketchSession.hpp"
#include "Theme.hpp"
#include "ValueEditor.hpp"

#include <QApplication>
#include <QGuiApplication>
#include <QKeyEvent>
#include <QMenu>
#include <QMouseEvent>
#include <QOpenGLContext>
#include <QOpenGLFunctions>
#include <QPainter>
#include <QPainterPath>
#include <QFontMetricsF>
#include <QTimer>
#include <QWheelEvent>

#include <AIS_Trihedron.hxx>
#include <AIS_ViewCube.hxx>
#include <Aspect_Grid.hxx>
#include <Geom_Axis2Placement.hxx>
#include <Aspect_DisplayConnection.hxx>
#include <Aspect_NeutralWindow.hxx>
#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepBndLib.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepGProp.hxx>
#include <BRepTools.hxx>
#include <BRep_Tool.hxx>
#include <Bnd_Box.hxx>
#include <GProp_GProps.hxx>
#include <GeomLProp_SLProps.hxx>
#include <Graphic3d_Camera.hxx>
#include <Graphic3d_MaterialAspect.hxx>
#include <Graphic3d_TransformPers.hxx>
#include <Image_PixMap.hxx>
#include <OpenGl_Context.hxx>
#include <OpenGl_FrameBuffer.hxx>
#include <V3d_ImageDumpOptions.hxx>
#include <Prs3d_Drawer.hxx>
#include <Prs3d_LineAspect.hxx>
#include <Prs3d_PointAspect.hxx>
#include <Prs3d_ShadingAspect.hxx>
#include <Standard_Failure.hxx>
#include <StdSelect_BRepOwner.hxx>
#include <TopExp.hxx>
#include <TColStd_ListOfInteger.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_IndexedDataMapOfShapeListOfShape.hxx>
#include <TopTools_ListOfShape.hxx>
#include <BRep_Builder.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS.hxx>

#include <algorithm>
#include <cmath>

namespace {

Quantity_Color occ(const QColor& c) {
  return Quantity_Color(c.redF(), c.greenF(), c.blueF(), Quantity_TOC_sRGB);
}

gp_Dir faceNormalAt(const TopoDS_Face& f) {
  Standard_Real u1, u2, v1, v2;
  BRepTools::UVBounds(f, u1, u2, v1, v2);
  GeomLProp_SLProps p(BRep_Tool::Surface(f), 0.5 * (u1 + u2), 0.5 * (v1 + v2), 1, 1e-7);
  gp_Dir n(0, 0, 1);
  if (p.IsNormalDefined()) n = p.Normal();
  if (f.Orientation() == TopAbs_REVERSED) n.Reverse();
  return n;
}

// Qt's framebuffer object for a QOpenGLWidget is plain RGBA8, not sRGB. OCCT
// assumes any FBO it is handed converts linear to sRGB on write, so without
// this every colour comes out as its linear value -- a 10% grey renders at 1%.
// Saying "this FBO is not sRGB" each time it is bound makes OCCT do the
// conversion itself.
class QtFbo : public OpenGl_FrameBuffer {
public:
  void BindBuffer(const Handle(OpenGl_Context)& c) override {
    OpenGl_FrameBuffer::BindBuffer(c); c->SetFrameBufferSRGB(true, false);
  }
  void BindDrawBuffer(const Handle(OpenGl_Context)& c) override {
    OpenGl_FrameBuffer::BindDrawBuffer(c); c->SetFrameBufferSRGB(true, false);
  }
  void BindReadBuffer(const Handle(OpenGl_Context)& c) override {
    OpenGl_FrameBuffer::BindReadBuffer(c);
  }
};

constexpr double kClickSlop = 4.0;   // px a press may wander and still be a click
constexpr int    kPingMs = 320;

}  // namespace

Viewport::Viewport(fc::Document& doc, QWidget* parent)
    : QOpenGLWidget(parent), myDoc(doc) {
  QSurfaceFormat smooth = format();
  smooth.setSamples(4);
  setFormat(smooth);
  setMouseTracking(true);          // hover pre-highlight needs every move
  setFocusPolicy(Qt::StrongFocus);
  setMinimumSize(480, 360);

  // OCCT must talk to the SAME X connection Qt's GL context lives on.
  Handle(Aspect_DisplayConnection) disp;
#if defined(__linux__)
  if (auto* x11 = qApp->nativeInterface<QNativeInterface::QX11Application>())
    disp = new Aspect_DisplayConnection(reinterpret_cast<Aspect_XDisplay*>(x11->display()));
  else
    disp = new Aspect_DisplayConnection();
#else
  // Not Linux: no X connection to share (Qt there has no QX11Application at
  // all). OCCT's display connection is an empty thing on Windows and macOS,
  // made the plain way.
  disp = new Aspect_DisplayConnection();
#endif
  myDriver = new OpenGl_GraphicDriver(disp, Standard_False);
  myDriver->ChangeOptions().buffersNoSwap = Standard_True;       // Qt swaps, not OCCT
  myDriver->ChangeOptions().buffersOpaqueAlpha = Standard_True;  // the scene is opaque
  myDriver->ChangeOptions().useSystemBuffer = Standard_False;

  myViewer = new V3d_Viewer(myDriver);
  myViewer->SetDefaultLights();
  myViewer->SetLightOn();
  myViewer->SetDefaultBackgroundColor(occ(theme::viewportBottom()));

  myCtx = new AIS_InteractiveContext(myViewer);
  // 6px is where the pick experiments measured 99.93% face primacy. Below
  // that edges start to win legitimately; above it nothing improves.
  myCtx->SetPixelTolerance(6);
  // OCCT's own highlighting shows ITS top-ranked candidate, which is not
  // always the one this viewport hands to a click (an edge right under the
  // cursor loses to the face beside it). The viewport draws hover and
  // selection itself, from the keys it returns.
  myCtx->SetAutomaticHilight(Standard_False);

  // The colours -- of the ground, of what is lit up, of the cube, the grid
  // and the body -- are not given here but in restyle(), which the end of
  // this constructor runs and every change of mode runs again.
  myView = myViewer->CreateView();
  myView->SetImmediateUpdate(Standard_False);
  myView->SetProj(V3d_XposYnegZpos);
  // Real antialiasing: OCCT renders into its own framebuffers before the
  // result reaches Qt's, so the samples have to be asked for here.
  // Smooth edges, two ways at once. Multisampling alone left the bold outlines
  // of the model stair-stepped on a real display (it is the driver's to grant,
  // and not every one grants it to an offscreen buffer). So the scene is also
  // drawn at twice the size and scaled down, which smooths a diagonal line
  // whatever the driver does. FACECAD_SSAA=1 turns that off on a slow machine.
  const double ssaa = qEnvironmentVariableIsSet("FACECAD_SSAA")
      ? std::clamp(qEnvironmentVariable("FACECAD_SSAA").toDouble(), 1.0, 3.0) : 2.0;
  myView->ChangeRenderingParams().RenderResolutionScale = Standard_ShortReal(ssaa);
  myView->ChangeRenderingParams().NbMsaaSamples = qEnvironmentVariableIsSet("FACECAD_MSAA")
      ? qEnvironmentVariableIntValue("FACECAD_MSAA") : (ssaa > 1.0 ? 2 : 4);
  myView->ChangeRenderingParams().IsAntialiasingEnabled = Standard_True;

  myCube = new AIS_ViewCube();
  myCube->SetSize(52.0);
  myCube->SetFontHeight(14.0);
  myCube->SetDuration(0.35);
  myCube->SetAutoStartAnimation(Standard_True);
  myCube->SetFixedAnimationLoop(Standard_False);
  myCube->SetDrawAxes(Standard_False);
  myCube->SetTransformPersistence(new Graphic3d_TransformPers(
      Graphic3d_TMF_TriedronPers, Aspect_TOTP_RIGHT_UPPER, Graphic3d_Vec2i(84, 84)));
  myCtx->Display(myCube, Standard_False);

  // The origin and the ground: an empty canvas still has to say where things
  // are and which way is up.
  {
    Handle(AIS_Trihedron) tri = new AIS_Trihedron(new Geom_Axis2Placement(gp::XOY()));
    tri->SetDatumDisplayMode(Prs3d_DM_WireFrame);
    tri->SetSize(18.0);
    tri->SetDrawArrows(Standard_False);
    tri->SetDatumPartColor(Prs3d_DatumParts_XAxis, Quantity_Color(0.88, 0.42, 0.42, Quantity_TOC_sRGB));
    tri->SetDatumPartColor(Prs3d_DatumParts_YAxis, Quantity_Color(0.45, 0.79, 0.54, Quantity_TOC_sRGB));
    tri->SetDatumPartColor(Prs3d_DatumParts_ZAxis, Quantity_Color(0.36, 0.55, 0.94, Quantity_TOC_sRGB));
    tri->SetTextColor(Quantity_Color(0.60, 0.63, 0.68, Quantity_TOC_sRGB));
    myCtx->Display(tri, 0, -1, Standard_False);
    myViewer->SetRectangularGridValues(0, 0, 10, 10, 0);
    myViewer->SetRectangularGridGraphicValues(250, 250, 0);
    myViewer->ActivateGrid(Aspect_GT_Rectangular, Aspect_GDM_Lines);
    myViewer->SetGridEcho(Standard_False);
    // A sensible first view of nothing: about 200 mm across.
    myView->SetSize(260.0);
  }

  // Press and hold on the model: the list of what is under the cursor, in
  // front and behind, to pick from.
  myHold = new QTimer(this);
  myHold->setSingleShot(true);
  myHold->setInterval(kHoldMs);
  connect(myHold, &QTimer::timeout, this, [this] {
    if (myBuilding) return;                     // the design is being rebuilt: nothing is looked up in it
    if (myDrag != Drag::MaybeClick || myPressButton != Qt::LeftButton || myMoved) return;
    if (!openBehindList(myPress)) return;       // nothing behind: the release is a plain click
    myHeld = true;
    myDrag = Drag::None;
  });

  // Drives camera animations and the click acknowledgement; idle otherwise.
  myAnim = new QTimer(this);
  myAnim->setInterval(16);
  connect(myAnim, &QTimer::timeout, this, [this] {
    bool busy = false;
    if (!myCube.IsNull() && myCube->HasAnimation()) {
      myCube->UpdateAnimation(Standard_False);
      myView->Invalidate();
      busy = true;
    }
    myPings.erase(std::remove_if(myPings.begin(), myPings.end(),
                                 [](const Ping& p) { return p.age.elapsed() > kPingMs; }),
                  myPings.end());
    if (!myPings.empty()) busy = true;
    update();
    if (!busy) myAnim->stop();
  });

  // The colours, and with them the model on show: now, and again whenever
  // the mode changes.
  theme::follow(this, [this] { restyle(); });
}

// ------------------------------------------------------------------ the mode
//
// What the canvas makes from the theme's values, it keeps: OCCT is handed a
// colour, it does not come back and ask for it. So when the mode changes all
// of it is handed over again -- the ground, what is lit up, the cube, the
// grid, the body in its own colour with its edges, the planes on offer, a
// preview. Nothing else changes: what is selected, a running command's
// preview, an open sketch and the looks painted on bodies and faces are as
// they were. (What the 2D pass draws -- the sketch, the handles, the hint, the
// arrows round the cube -- reads the theme at every frame and needs nothing.)
void Viewport::restyle() {
  if (myView.IsNull()) return;
  myViewer->SetDefaultBackgroundColor(occ(theme::viewportBottom()));

  // Highlighting a PART of the body uses the Local styles, not the plain
  // ones. Setting only Dynamic and Selected left faces, edges and vertices on
  // OCCT's defaults, which is why the theme's colours never appeared.
  for (auto t : {Prs3d_TypeOfHighlight_Dynamic, Prs3d_TypeOfHighlight_LocalDynamic}) {
    Handle(Prs3d_Drawer) d = myCtx->HighlightStyle(t);
    d->SetColor(occ(theme::highlight()));
    d->SetTransparency(0.35f);
    d->SetDisplayMode(1);
  }
  for (auto t : {Prs3d_TypeOfHighlight_Selected, Prs3d_TypeOfHighlight_LocalSelected}) {
    Handle(Prs3d_Drawer) d = myCtx->HighlightStyle(t);
    d->SetColor(occ(theme::selected()));
    d->SetTransparency(0.15f);
    d->SetDisplayMode(1);
  }
  // Edges and vertices need weight to read as selected: a one-pixel line in
  // the selection colour is invisible against a lit face.
  for (auto t : {Prs3d_TypeOfHighlight_LocalDynamic, Prs3d_TypeOfHighlight_LocalSelected}) {
    Handle(Prs3d_Drawer) d = myCtx->HighlightStyle(t);
    const Quantity_Color c = occ(t == Prs3d_TypeOfHighlight_LocalDynamic ? theme::highlight()
                                                                         : theme::selected());
    d->SetLineAspect(new Prs3d_LineAspect(c, Aspect_TOL_SOLID, 3.5));
    d->SetWireAspect(new Prs3d_LineAspect(c, Aspect_TOL_SOLID, 3.5));
    d->SetPointAspect(new Prs3d_PointAspect(Aspect_TOM_O_POINT, c, 3.0));
  }

  // The cube. (Shown or not is not touched: one that is switched off stays
  // away -- a Redisplay draws again only what is on show.)
  if (!myCube.IsNull()) {
    myCube->SetBoxColor(occ(QColor(theme::dark() ? "#38414c" : "#ffffff")));
    myCube->SetTextColor(occ(QColor(theme::kText)));
    myCtx->Redisplay(myCube, Standard_False);
  }

  // The ground, and with it the ground grid's colours and whether the
  // sketch's own grid is drawn for a light ground or a dark one: those go by
  // the ground that is there, which is the mode's only while the background
  // follows the theme. Then the model: the body's own colour and its
  // edges, the construction geometry, the planes a command can pick, and the
  // marks on what is selected. The rebuild keeps the selection and puts every
  // painted look back on. (In the two styles whose faces wear the ground's
  // colour, setting the ground has built it already.)
  setBackgroundStyle(myBackground);
  if (myStyle < 4) rebuildFromDocument();

  if (myPlanePick) {
    // Choosing a plane to sketch on: only faces answer the cursor (the
    // rebuild gave the body back every kind the filter takes), and a
    // construction plane on offer is in the construction colour.
    if (!myAis.IsNull()) {
      myCtx->Activate(myAis, 4);
      myCtx->Deactivate(myAis, 2);
      myCtx->Deactivate(myAis, 1);
    }
    for (std::size_t i = 3; i < myOriginPlanes.size(); ++i) {
      if (myOriginPlanes[i].IsNull()) continue;
      myOriginPlanes[i]->SetColor(occ(QColor(theme::kConstruct)));
      myCtx->Redisplay(myOriginPlanes[i], Standard_False);
    }
  }
  recolourGhost();
  if (!myLater.IsNull()) {
    const TopoDS_Shape edges = myLater->Shape();
    setLater(edges);
  }
  myView->Invalidate();
  update();
}

Viewport::~Viewport() {
  // The OCCT objects own GL resources; release them with the context current.
  makeCurrent();
  if (!myPicCtx.IsNull()) {
    myPicCtx->RemoveAll(Standard_False);
    myPicCtx.Nullify();
    myPicView->Remove();
    myPicView.Nullify();
    myPicViewer.Nullify();
  }
  myCtx->RemoveAll(Standard_False);
  myCtx.Nullify();
  myView->Remove();
  myView.Nullify();
  myViewer.Nullify();
  myDriver.Nullify();
  doneCurrent();
}

void Viewport::ensureInitialized() {
  if (myGlReady) return;
  if (!isVisible()) show();
  for (int i = 0; i < 400 && !myGlReady; ++i) {
    QApplication::processEvents(QEventLoop::AllEvents, 10);
    if (!myGlReady) repaint();
  }
}

// ------------------------------------------------------------------- GL

void Viewport::initializeGL() {
  Handle(OpenGl_Context) gl = new OpenGl_Context();
  if (!gl->Init(Standard_False)) {
    qWarning("facecad: OCCT could not wrap Qt's OpenGL context");
    return;
  }
  Handle(Aspect_NeutralWindow) win = new Aspect_NeutralWindow();
  win->SetVirtual(Standard_True);
  // OCCT inspects the X visual of the handle it is given, so it must be a
  // real X window: the top-level one this widget is composited into. The
  // drawable Qt has bound is its own offscreen surface, which is not.
  // (Written as a plain conversion: the handle is a number on X and on
  // macOS, and a pointer -- the HWND -- on Windows.)
  win->SetNativeHandle(Aspect_Drawable(effectiveWinId()));
  win->SetSize(std::max(1, int(width() * dpr())), std::max(1, int(height() * dpr())));
  try {
    myView->SetWindow(win, gl->RenderingContext());
  } catch (const Standard_Failure& e) {
    qWarning("facecad: could not attach the 3D view: %s", e.GetMessageString());
    return;
  }
  myGlReady = true;
}

// What stands on the canvas at a size in pixels -- the view cube, the widths of
// lines, how near a pick must be -- is that size as Qt counts them. OCCT counts
// the screen's own, of which a sharp screen has two or more to each.
void Viewport::scaleToScreen() {
  const double k = dpr();
  if (k == myScaledTo) return;
  myScaledTo = k;
  myView->ChangeRenderingParams().Resolution = (unsigned int)std::lround(72 * k);
  myCtx->SetPixelTolerance(int(std::lround(6 * k)));
  myCube->SetSize(52.0 * k);
  myCube->SetFontHeight(14.0);          // (lettering goes by the resolution)
  const int in = int(std::lround(84 * k));
  myCube->SetTransformPersistence(new Graphic3d_TransformPers(
      Graphic3d_TMF_TriedronPers, Aspect_TOTP_RIGHT_UPPER, Graphic3d_Vec2i(in, in)));
  if (myCubeShown) myCtx->Redisplay(myCube, Standard_False);
}

void Viewport::paintGL() {
  if (!myGlReady) return;
  applyProjection();
  QPainter p(this);
  p.beginNativePainting();
  try {
    Handle(OpenGl_Context) gl = myDriver->GetSharedContext();
    if (!gl.IsNull()) {
      // Qt renders this widget into a framebuffer of its own and replaces it
      // on resize, so OCCT is told every frame which one is "the screen".
      Handle(OpenGl_FrameBuffer) fbo = gl->DefaultFrameBuffer();
      if (fbo.IsNull()) { fbo = new QtFbo(); gl->SetDefaultFrameBuffer(fbo); }
      if (fbo->InitWrapper(gl)) {
        Handle(Aspect_NeutralWindow) win = Handle(Aspect_NeutralWindow)::DownCast(myView->Window());
        Standard_Integer w = 0, h = 0;
        win->Size(w, h);
        const Graphic3d_Vec2i now = fbo->GetVPSize();
        if (now.x() != w || now.y() != h) {
          win->SetSize(now.x(), now.y());
          myView->MustBeResized();
          myView->Invalidate();
        }
        scaleToScreen();
        if (myPendingFit && !myBuilding && !fc::Document::building()) {
          myPendingFit = false;
          if (!shownBody().isNull() || !shownBody().meshes().empty()) myView->FitAll(0.12, Standard_False);
          myView->ZFitAll();
        }
        myView->InvalidateImmediate();
        myView->Redraw();
        // Leave OCCT's cached state saying "nothing bound" and the real GL
        // state matching it, so neither side trusts a binding the other made.
        gl->BindProgram(Handle(OpenGl_ShaderProgram)());
        QOpenGLFunctions* f = QOpenGLContext::currentContext()->functions();
        f->glBindBuffer(GL_ARRAY_BUFFER, 0);
        f->glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, 0);
        f->glActiveTexture(GL_TEXTURE0);
        f->glBindTexture(GL_TEXTURE_2D, 0);
        // How rows are packed when a picture is sent: OCCT leaves it as its own
        // lettering wanted it, and Qt, which counts on 4, sent letters skewed.
        f->glPixelStorei(GL_UNPACK_ALIGNMENT, 4);
        f->glPixelStorei(GL_UNPACK_ROW_LENGTH, 0);
        f->glDisable(GL_DEPTH_TEST);
        f->glDisable(GL_CULL_FACE);
        f->glDisable(GL_SCISSOR_TEST);
      }
    }
  } catch (const Standard_Failure& e) {
    qWarning("facecad: 3D redraw failed: %s", e.GetMessageString());
  }
  p.endNativePainting();
  paintOverlay(p);
  p.end();
}

QImage Viewport::shown() {
  QImage img = grabFramebuffer();
#if defined(__APPLE__)
  // A frame drawn into a picture there comes without what goes over the model.
  QPainter p(&img);
  paintOverlay(p);
#endif
  return img;
}

bool Viewport::sizeLineAt(std::size_t i, QPointF& a2, QPointF& b2) const {
  if (i >= mySizeLines.size()) return false;
  const SizeLine& l = mySizeLines[i];
  const QPointF a = toScreen(l.a), b = toScreen(l.b), c = toScreen(l.from);
  QPointF along = b - a;
  const double len = std::hypot(along.x(), along.y());
  if (len < 1e-6) return false;
  along /= len;
  QPointF out(-along.y(), along.x());
  // Away from the middle of what is selected: outside the part, not across it.
  const QPointF mid = (a + b) / 2;
  if (QPointF::dotProduct(out, mid - c) < 0) out = -out;
  // ... unless that side is under the tool bar or off the canvas.
  const QPointF there = mid + out * 34;
  if (there.y() > height() - myBottomInset - 24 || there.y() < 24 || there.x() < 24 || there.x() > width() - 24) out = -out;
  a2 = a + out * 34;
  b2 = b + out * 34;
  return true;
}

void Viewport::paintOverlay(QPainter& p) {
  paintCubeArrows(p);
  for (std::size_t i = 0; i < mySizeLines.size(); ++i) {
    QPointF a2, b2;
    if (!sizeLineAt(i, a2, b2)) continue;
    const QPointF a = toScreen(mySizeLines[i].a), b = toScreen(mySizeLines[i].b);
    const bool hot = int(i) == myHotSizeLine;
    QColor ink(theme::kAccentHi);
    p.save();
    p.setRenderHint(QPainter::Antialiasing, true);
    // What is measured, marked on the model itself.
    QColor span(theme::kAccent);
    span.setAlpha(hot ? 255 : 170);
    p.setPen(QPen(span, hot ? 5.5 : 4, Qt::SolidLine, Qt::RoundCap));
    p.drawLine(a, b);
    // Out from each end, and the line between with its arrows.
    p.setPen(QPen(ink, hot ? 1.8 : 1.3));
    const QPointF out = (a2 - a) / 34.0;
    p.drawLine(a + out * 5, a2 + out * 7);
    p.drawLine(b + out * 5, b2 + out * 7);
    p.drawLine(a2, b2);
    const QPointF along = (b2 - a2) / std::max(1e-6, std::hypot(b2.x() - a2.x(), b2.y() - a2.y()));
    const QPointF side(-along.y(), along.x());
    p.setPen(Qt::NoPen);
    p.setBrush(ink);
    p.drawPolygon(QPolygonF({a2, a2 + along * 11 + side * 4, a2 + along * 11 - side * 4}));
    p.drawPolygon(QPolygonF({b2, b2 - along * 11 + side * 4, b2 - along * 11 - side * 4}));
    p.restore();
  }
  // The guards: a thin line each, green while it holds and the error colour
  // when it is broken.
  for (const GuardLine& g : myGuardLines) {
    const QPointF a = toScreen(g.a), b = toScreen(g.b);
    QColor ink(g.held ? theme::kCreate : theme::kError);
    p.save();
    p.setRenderHint(QPainter::Antialiasing, true);
    p.setPen(QPen(ink, g.held ? 1.4 : 2.0));
    p.drawLine(a, b);
    p.setPen(Qt::NoPen);
    p.setBrush(ink);
    p.drawEllipse(a, 3, 3);
    p.drawEllipse(b, 3, 3);
    p.restore();
  }
  if (myMeasureOn) {
    const QPointF a = toScreen(myMeasureA), b = toScreen(myMeasureB);
    p.save();
    p.setRenderHint(QPainter::Antialiasing, true);
    // A measure is the one orange thing on the canvas.
    const QColor measure(theme::dark() ? "#f08a4b" : "#c2410c");
    p.setPen(QPen(measure, 2));
    p.drawLine(a, b);
    p.setBrush(measure);
    p.drawEllipse(a, 4, 4);
    p.drawEllipse(b, 4, 4);
    if (!myMeasureText.isEmpty()) {
      QFont f = font();
      f.setBold(true);
      p.setFont(f);
      const QRectF r = measureFigure();
      p.setPen(Qt::NoPen);
      p.setBrush(measure);
      p.drawRoundedRect(r, r.height() / 2, r.height() / 2);
      p.setPen(Qt::white);
      p.drawText(r, Qt::AlignCenter, myMeasureText);
    }
    p.restore();
  }
  p.setRenderHint(QPainter::Antialiasing, true);

  // While the design is being rebuilt (setBuilding) nothing that is read off
  // it is drawn: the sketches are the worker's for now, and come back with
  // the first frame after it. What is above is drawn from points this canvas
  // keeps itself, and so is the rest below.
  if (!myBuilding && !fc::Document::building()) {
  SketchPainter::Scene sc;
  sc.vp = this;
  sc.doc = &myDoc;
  sc.session = mySketch;
  sc.selected = &mySelKeys;
  sc.hasHover = myHasHover;
  sc.hover = myHoverKey;
  sc.cursor = mapFromGlobal(QCursor::pos());
  sc.cursorInside = underMouse();
  const std::size_t upTo = myDoc.marker() ? myDoc.marker() : myDoc.features().size();
  for (std::size_t i = 0; i < upTo && i < myDoc.features().size(); ++i) {
    const fc::Feature& f = myDoc.features()[i];
    if (f.kind == fc::FeatureKind::Sketch && !f.suppressed && sketchVisible(f.id))
      sc.visible.push_back(f.id);
  }
  myPainter.paint(p, sc);
  }
  paintHandles(p);
  paintMotion(p);            // what a fit lets its part do (ViewportParts.cpp)

  // --- selection box --------------------------------------------------------
  if (myDrag == Drag::Box) {
    const bool crossing = myLast.x() < myPress.x();
    const QColor c = crossing ? QColor(theme::kCreate) : QColor(theme::kAccent);
    QColor fill = c;
    fill.setAlpha(36);
    p.save();
    p.setBrush(fill);
    p.setPen(QPen(c, 1.2, crossing ? Qt::DashLine : Qt::SolidLine));
    p.drawRect(QRectF(myPress, myLast).normalized());
    p.restore();
  }

  // --- click acknowledgement ---------------------------------------------
  for (const Ping& pg : myPings) {
    const double t = std::min(1.0, pg.age.elapsed() / double(kPingMs));
    const double ease = 1.0 - (1.0 - t) * (1.0 - t);
    QColor c(theme::kAccentHi);
    c.setAlphaF(0.75 * (1.0 - t));
    p.setPen(QPen(c, 2.0));
    p.setBrush(Qt::NoBrush);
    p.drawEllipse(pg.at, 4 + 14 * ease, 4 + 14 * ease);
  }

  // --- the hint line ------------------------------------------------------
  if (!myHint.isEmpty()) {
    QFont f = font();
    f.setPixelSize(12);
    p.setFont(f);
    const QFontMetrics fm(f);
    const int w = fm.horizontalAdvance(myHint) + 28;
    // Ink on the canvas, just above whatever floats along the bottom edge.
    const QRect box((width() - w) / 2, height() - 36 - myBottomInset, w, 26);
    p.setPen(Qt::NoPen);
    p.setBrush(QColor(theme::kText));
    p.drawRoundedRect(box, 13, 13);
    p.setPen(QColor(theme::kSurface));
    p.drawText(box, Qt::AlignCenter, myHint);
  }
}

void Viewport::ping(const QPointF& at) {
  Ping pg;
  pg.at = at;
  pg.age.start();
  myPings.push_back(pg);
  if (!myAnim->isActive()) myAnim->start();
}

void Viewport::setHint(const QString& text) {
  if (myHint == text) return;
  myHint = text;
  update();
}

// ----------------------------------------------------------- coordinates

QPointF Viewport::toScreen(const gp_Pnt& p) const {
  const gp_Pnt ndc = myView->Camera()->Project(p);
  return QPointF((ndc.X() + 1.0) * 0.5 * width(), (1.0 - ndc.Y()) * 0.5 * height());
}

bool Viewport::projectToScreen(const gp_Pnt& p, int& x, int& y) const {
  const QPointF s = toScreen(p);
  x = int(std::lround(s.x()));
  y = int(std::lround(s.y()));
  return true;
}

bool Viewport::rayAt(double x, double y, gp_Pnt& eye, gp_Dir& dir) const {
  if (width() <= 0 || height() <= 0) return false;
  const double nx = 2.0 * x / width() - 1.0, ny = 1.0 - 2.0 * y / height();
  const gp_Pnt a = myView->Camera()->UnProject(gp_Pnt(nx, ny, -1.0));
  const gp_Pnt b = myView->Camera()->UnProject(gp_Pnt(nx, ny, 1.0));
  if (a.Distance(b) < 1e-12) return false;
  eye = a;
  dir = gp_Dir(gp_Vec(a, b));
  return true;
}

bool Viewport::screenToPlane(double x, double y, const SketchPlane& p,
                             double& u, double& v) const {
  gp_Pnt eye; gp_Dir dir;
  if (!rayAt(x, y, eye, dir)) return false;
  const gp_Vec n(p.normal), ray(dir);
  const double denom = n.Dot(ray);
  if (std::fabs(denom) < 1e-12) return false;     // looking along the plane
  const double t = n.Dot(gp_Vec(eye, p.origin)) / denom;
  p.to2d(eye.Translated(ray * t), u, v);
  return true;
}

double Viewport::pixelSize() const {
  // Two pixels a hundred apart, unprojected: exact for the orthographic
  // camera and independent of whether the GL side exists yet.
  gp_Pnt a, b; gp_Dir d;
  if (!rayAt(0, height() / 2.0, a, d) || !rayAt(100, height() / 2.0, b, d)) return 0.0;
  const gp_Vec ab(a, b);
  // Drop the component along the view direction.
  const gp_Vec lateral = ab - gp_Vec(d) * ab.Dot(gp_Vec(d));
  return lateral.Magnitude() / 100.0;
}

void Viewport::setGroundGrid(bool on) {
  if (on) myViewer->ActivateGrid(Aspect_GT_Rectangular, Aspect_GDM_Lines);
  else    myViewer->DeactivateGrid();
  myView->Invalidate();
  update();
}

void Viewport::orientTo(const SketchPlane& p) {
  // Look straight down the plane normal, with the plane's own X running
  // across the screen, so "right" in the sketch is right on screen.
  myView->SetProj(p.normal.X(), p.normal.Y(), p.normal.Z());
  try {
    const gp_Dir up = p.ydir();
    myView->SetUp(up.X(), up.Y(), up.Z());
  } catch (const Standard_Failure&) {}
  if (myGlReady && (!shownBody().isNull() || !shownBody().meshes().empty())) { myView->FitAll(0.25, Standard_False); }
  else {
    // Nothing to fit: about 120 mm across, centred on the sketch's origin, so
    // a first profile is drawn at a size you can see and grab.
    myView->SetSize(120.0);
    myView->SetAt(p.origin.X(), p.origin.Y(), p.origin.Z());
  }
  myView->ZFitAll();
  myView->Invalidate();
  update();
}

void Viewport::setCurrentViewAsFront() {
  double ex, ey, ez, ux, uy, uz;
  myView->Proj(ex, ey, ez);
  myView->Up(ux, uy, uz);
  char buf[256];
  std::snprintf(buf, sizeof buf, "%.12g %.12g %.12g %.12g %.12g %.12g", ex, ey, ez, ux, uy, uz);
  myDoc.setProp("view.front", buf);
}

void Viewport::resetFront() { myDoc.setProp("view.front", ""); }

void Viewport::setStandardView(int which) {
  if (which == 0 && !myHome.isEmpty() && setCameraState(myHome)) return;
  // A custom front: each standard view carried by the turn that takes the
  // usual front onto it.
  double f[6];
  const std::string front = myDoc.prop("view.front");
  if (!front.empty() && std::sscanf(front.c_str(), "%lf %lf %lf %lf %lf %lf", &f[0], &f[1], &f[2], &f[3], &f[4], &f[5]) == 6) {
    try {
      const gp_Ax3 usual(gp_Pnt(), myYUp ? gp_Dir(0, 0, 1) : gp_Dir(0, -1, 0), myYUp ? gp_Dir(0, 1, 0) : gp_Dir(0, 0, 1));
      const gp_Dir e(f[0], f[1], f[2]);
      gp_Vec up(f[3], f[4], f[5]);
      up -= gp_Vec(e) * up.Dot(gp_Vec(e));
      const gp_Ax3 custom(gp_Pnt(), e, gp_Dir(up));
      gp_Trsf turn;
      turn.SetDisplacement(usual, custom);
      gp_Dir eye, top;
      if (myYUp) {
        switch (which) {
          case 1: eye = gp_Dir(0, 1, 0); top = gp_Dir(0, 0, -1); break;
          case 2: eye = gp_Dir(0, 0, 1); top = gp_Dir(0, 1, 0); break;
          case 3: eye = gp_Dir(1, 0, 0); top = gp_Dir(0, 1, 0); break;
          default: eye = gp_Dir(1, 1, 1); top = gp_Dir(0, 1, 0); break;
        }
      } else {
        switch (which) {
          case 1: eye = gp_Dir(0, 0, 1); top = gp_Dir(0, 1, 0); break;
          case 2: eye = gp_Dir(0, -1, 0); top = gp_Dir(0, 0, 1); break;
          case 3: eye = gp_Dir(1, 0, 0); top = gp_Dir(0, 0, 1); break;
          default: eye = gp_Dir(1, -1, 1); top = gp_Dir(0, 0, 1); break;
        }
      }
      eye.Transform(turn);
      top.Transform(turn);
      myView->SetProj(eye.X(), eye.Y(), eye.Z());
      myView->SetUp(top.X(), top.Y(), top.Z());
      fitAll();
      return;
    } catch (const Standard_Failure&) {}
  }
  if (myYUp) {
    switch (which) {
      case 1: myView->SetProj(V3d_Ypos, Standard_True); break;
      case 2: myView->SetProj(V3d_Zpos, Standard_True); break;
      case 3: myView->SetProj(V3d_Xpos, Standard_True); break;
      default: myView->SetProj(V3d_XposYposZpos, Standard_True); break;
    }
  } else {
    switch (which) {
      case 1: myView->SetProj(V3d_Zpos); break;
      case 2: myView->SetProj(V3d_Yneg); break;
      case 3: myView->SetProj(V3d_Xpos); break;
      default: myView->SetProj(V3d_XposYnegZpos); break;
    }
  }
  fitAll();
}

// ------------------------------------------------------------ preferences

void Viewport::setVisualStyle(int style) {
  myStyle = std::clamp(style, 0, 5);
  rebuildFromDocument();
  update();
}

bool Viewport::perspectiveActive() const {
  return myPerspective && !(mySketch && mySketch->active()) && !myPlanePick;
}

void Viewport::applyProjection() {
  if (myView.IsNull()) return;
  const auto want = perspectiveActive() ? Graphic3d_Camera::Projection_Perspective
                                        : Graphic3d_Camera::Projection_Orthographic;
  if (myView->Camera()->ProjectionType() != want) {
    myView->Camera()->SetProjectionType(want);
    myView->ZFitAll();
    myView->Invalidate();
  }
}

void Viewport::setPerspective(bool on) {
  myPerspective = on;
  applyProjection();
  update();
}

void Viewport::setBackgroundStyle(int b) {
  myBackground = std::clamp(b, 0, 3);
  if (myView.IsNull()) return;
  switch (myBackground) {
    case 1:
      myView->SetBgGradientColors(Quantity_Color(0.96, 0.97, 0.98, Quantity_TOC_sRGB),
                                  Quantity_Color(0.76, 0.80, 0.85, Quantity_TOC_sRGB),
                                  Aspect_GradientFillMethod_Vertical, Standard_False);
      break;
    case 2:
      myView->SetBgGradientStyle(Aspect_GradientFillMethod_None, Standard_False);
      myView->SetBackgroundColor(Quantity_Color(1, 1, 1, Quantity_TOC_sRGB));
      break;
    case 3:
      myView->SetBgGradientStyle(Aspect_GradientFillMethod_None, Standard_False);
      myView->SetBackgroundColor(Quantity_Color(0.10, 0.11, 0.13, Quantity_TOC_sRGB));
      break;
    default:
      myView->SetBgGradientColors(occ(theme::viewportTop()), occ(theme::viewportBottom()),
                                  Aspect_GradientFillMethod_Vertical, Standard_False);
      break;
  }
  const bool lightBg = myBackground == 1 || myBackground == 2 || (myBackground == 0 && !theme::dark());
  myPainter.setLightBackground(lightBg);
  // The ground grid is drawn for the ground it lies on, not for the mode: a
  // ground chosen dark in the light mode had the light mode's pale lines on
  // it, the loudest thing on the canvas, and a white one in the dark mode had
  // near-black ones. (Colours only: a grid that is switched off, or put away
  // for a sketch, stays away and has them when it comes back.)
  if (!myViewer->Grid().IsNull())
    myViewer->Grid()->SetColors(occ(QColor(lightBg ? "#dfe4ea" : "#262c34")),
                                occ(QColor(lightBg ? "#cfd6de" : "#323a44")));
  if (myStyle >= 4) rebuildFromDocument();     // the faces wear the background colour
  myView->Invalidate();
  update();
}

void Viewport::setNavigation(int preset, bool invertZoom, bool zoomToCursor) {
  myNav = std::clamp(preset, 0, 2);
  myInvertZoom = invertZoom;
  myZoomToCursor = zoomToCursor;
}

void Viewport::setYUp(bool on) {
  if (myYUp == on) return;
  myYUp = on;
  if (!myCube.IsNull()) {
    myCube->SetYup(on);
    myCtx->Redisplay(myCube, Standard_False);
  }
  myViewer->SetPrivilegedPlane(on ? gp_Ax3(gp_Pnt(0, 0, 0), gp_Dir(0, 1, 0), gp_Dir(1, 0, 0))
                                  : gp_Ax3(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1), gp_Dir(1, 0, 0)));
  setStandardView(0);
}

QString Viewport::cameraState() const {
  if (myView.IsNull()) return {};
  const Handle(Graphic3d_Camera)& c = myView->Camera();
  const gp_Pnt e = c->Eye(), a = c->Center();
  const gp_Dir u = c->Up();
  return QString::asprintf("%.12g %.12g %.12g %.12g %.12g %.12g %.12g %.12g %.12g %.12g",
                           e.X(), e.Y(), e.Z(), a.X(), a.Y(), a.Z(), u.X(), u.Y(), u.Z(), c->Scale());
}

bool Viewport::setCameraState(const QString& text) {
  const QStringList f = text.split(' ', Qt::SkipEmptyParts);
  if (f.size() != 10 || myView.IsNull()) return false;
  double v[10];
  for (int i = 0; i < 10; ++i) { bool ok = false; v[i] = f[i].toDouble(&ok); if (!ok) return false; }
  try {
    const gp_Pnt e(v[0], v[1], v[2]), a(v[3], v[4], v[5]);
    if (e.Distance(a) < 1e-12 || v[9] <= 0) return false;
    const Handle(Graphic3d_Camera)& c = myView->Camera();
    c->SetEyeAndCenter(e, a);
    c->SetUp(gp_Dir(v[6], v[7], v[8]));
    c->SetScale(v[9]);
  } catch (const Standard_Failure&) { return false; }
  myView->ZFitAll();
  myView->Invalidate();
  update();
  return true;
}

void Viewport::fitAll() {
  if (!myGlReady) { myPendingFit = true; update(); return; }
  if (!shownBody().isNull() || !shownBody().meshes().empty()) myView->FitAll(0.12, Standard_False);
  else myView->SetSize(260.0);
  myView->ZFitAll();
  myView->Invalidate();
  update();
}

bool Viewport::lookAtSelection() {
  TopoDS_Shape s;
  if (!selectionShape(s) || s.ShapeType() != TopAbs_FACE) return false;
  try {
    if (BRepAdaptor_Surface(TopoDS::Face(s)).GetType() != GeomAbs_Plane) return false;
  } catch (...) { return false; }
  const gp_Dir n = faceNormalAt(TopoDS::Face(s));
  myView->SetProj(n.X(), n.Y(), n.Z());
  fitAll();
  return true;
}

// ------------------------------------------------------------------ scene

void Viewport::rebuildFromDocument() {
  // Never while the design is being rebuilt on another thread: the body is
  // not there to be read. (Whoever would have asked waits: build::whenIdle.)
  if (fc::Document::building()) {
    qWarning("facecad: asked to show the model while it is being rebuilt");
    return;
  }
  // Meshing and displaying a shape is OCCT too: a crash in it leaves the
  // canvas as it was rather than closing the application.
  try {
    OCC_CATCH_SIGNALS
    rebuildUnguarded();
  } catch (const Standard_Failure& e) {
    qWarning("facecad: the model could not be displayed: %s", e.GetMessageString());
  }
}

void Viewport::rebuildUnguarded() {
  const std::vector<fc::ElementKey> keep = mySelKeys;
  if (!myAis.IsNull()) myCtx->Remove(myAis, Standard_False);
  myAis.Nullify();
  myHasHover = false;
  myPartsValid = false;                // the bodies are worked out again for what is now on show
  myMoves.clear();                     // and so is where the fits put them (ViewportParts.cpp)
  myShownCell.Clear();

  refreshDatums();
  refreshOrigin();
  if (!shownBody().isNull() || !shownBody().meshes().empty()) {
    // Hidden bodies are left out of what is drawn and picked.
    TopoDS_Shape shown = shownBody().shape();
    // (While a command previews too: what is on show then is the model as it
    // was before the command, with the same bodies.)
    const bool someHidden = !myHiddenBodies.empty();
    if (someHidden || !shownBody().meshes().empty()) {
      BRep_Builder bb;
      TopoDS_Compound c;
      bb.MakeCompound(c);
      bool any = false;
      if (someHidden && myBase) {
        for (const auto& [id, shape] : shownParts())
          if (bodyVisible(id)) { bb.Add(c, shape); any = true; }
      } else if (someHidden) {
        for (const auto& b : myDoc.bodies())
          if (!b.mesh && bodyVisible(b.id)) { bb.Add(c, b.shape); any = true; }
      } else if (!shown.IsNull()) {
        bb.Add(c, shown);
        any = true;
      }
      // The mesh bodies beside the exact ones, each by the faces it is drawn
      // by: the same object on the canvas, so the cursor finds them the same
      // way.
      // (shownParts() has them already.)
      if (!(someHidden && myBase))
        for (const auto& [id, part] : shownBody().meshes())
          if (bodyVisible(id)) { bb.Add(c, part.shown); any = true; }
      shown = any ? TopoDS_Shape(c) : TopoDS_Shape();
    }
    // Parts the fits have moved are shown where they stand: each such body
    // goes in with a location on it, the rest as they are. (What the cursor
    // finds on one is taken back to the model: asModelled().)
    if (!shown.IsNull())
      if (const std::vector<Moved> moves = movesNow(); !moves.empty()) {
        BRep_Builder bb;
        TopoDS_Compound c;
        bb.MakeCompound(c);
        for (const auto& [id, shape] : shownParts()) {
          if (!bodyVisible(id)) continue;
          int at = -1;
          for (std::size_t i = 0; i < moves.size(); ++i) if (moves[i].body == id) at = int(i);
          if (at < 0) { bb.Add(c, shape); continue; }
          const TopoDS_Shape moved = shape.Moved(moves[std::size_t(at)].by);
          bb.Add(c, moved);
          TopTools_IndexedMapOfShape cells;
          TopExp::MapShapes(moved, TopAbs_FACE, cells);
          TopExp::MapShapes(moved, TopAbs_EDGE, cells);
          TopExp::MapShapes(moved, TopAbs_VERTEX, cells);
          for (int i = 1; i <= cells.Extent(); ++i)
            if (!myShownCell.IsBound(cells(i))) myShownCell.Bind(cells(i), at);
        }
        myMoves = moves;
        shown = c;
      }
    if (shown.IsNull()) { myAis.Nullify(); refreshMarks(); return; }
    myAis = new AIS_ColoredShape(shown);
    // A seam is where a round face closes on itself, not an edge of the part.
    myAis->Attributes()->SetFaceBoundaryUpperContinuity(GeomAbs_C3);
    // An explicit MATERIAL, not just a colour. OCCT's default plastic has a
    // strong specular lobe that saturates under the headlight, and the body
    // renders as a flat white blob with no readable shading -- the worst
    // outcome for the one thing on screen the user is looking at. This is a
    // matte metal, so curvature reads and the colour asked for is the colour
    // that appears.
    Graphic3d_MaterialAspect mat(Graphic3d_NameOfMaterial_UserDefined);
    const Quantity_Color base = occ(theme::shape());
    mat.SetAmbientColor(Quantity_Color(0.10, 0.11, 0.13, Quantity_TOC_sRGB));
    mat.SetDiffuseColor(base);
    mat.SetSpecularColor(Quantity_Color(0.16, 0.16, 0.17, Quantity_TOC_sRGB));
    mat.SetEmissiveColor(Quantity_Color(0.0, 0.0, 0.0, Quantity_TOC_sRGB));
    mat.SetShininess(0.18f);
    myAis->SetMaterial(mat);
    myAis->SetColor(base);
    const bool edges = myStyle != 0;
    const bool flat = myStyle == 4 || myStyle == 5;          // faces only hide what is behind
    const bool wire = myStyle == 3;
    const bool hidden = myStyle == 2 || myStyle == 4;
    myAis->Attributes()->SetFaceBoundaryDraw(edges ? Standard_True : Standard_False);
    // Edges on a background-coloured body must stand out from the background.
    const bool lightBg = myBackground == 1 || myBackground == 2 || (myBackground == 0 && !theme::dark());
    const Quantity_Color edgeColour = !flat ? occ(theme::edge())
        : lightBg ? Quantity_Color(0.12, 0.13, 0.15, Quantity_TOC_sRGB) : Quantity_Color(0.82, 0.85, 0.89, Quantity_TOC_sRGB);
    myAis->Attributes()->SetFaceBoundaryAspect(
        // A bold outline: the part reads as a drawn thing, edges first.
        new Prs3d_LineAspect(edgeColour, Aspect_TOL_SOLID, flat ? 2.4 : 2.4));
    if (flat) {
      // The faces wear the background colour, unlit: they are there only to
      // hide the edges behind them.
      Quantity_Color bg;
      switch (myBackground) {
        case 1: bg = Quantity_Color(0.88, 0.90, 0.93, Quantity_TOC_sRGB); break;
        case 2: bg = Quantity_Color(1, 1, 1, Quantity_TOC_sRGB); break;
        case 3: bg = Quantity_Color(0.10, 0.11, 0.13, Quantity_TOC_sRGB); break;
        default: bg = occ(theme::viewportBottom()); break;
      }
      myAis->SetColor(bg);
      myAis->Attributes()->SetupOwnShadingAspect();
      myAis->Attributes()->ShadingAspect()->Aspect()->SetShadingModel(Graphic3d_TypeOfShadingModel_Unlit);
      myAis->Attributes()->ShadingAspect()->SetColor(bg);
      // Faces pushed back a little, so the edges on them win the depth test.
      myAis->Attributes()->ShadingAspect()->Aspect()->SetPolygonOffsets(Aspect_POM_Fill, 1.0f, 1.0f);
      // SetColor recoloured the edges too; give them theirs back.
      myAis->Attributes()->SetFaceBoundaryDraw(Standard_True);
      myAis->Attributes()->SetFaceBoundaryAspect(new Prs3d_LineAspect(edgeColour, Aspect_TOL_SOLID, 1.6));
    }
    if (wire) {
      myAis->Attributes()->SetWireAspect(new Prs3d_LineAspect(occ(theme::edge()), Aspect_TOL_SOLID, 2.4));
      myAis->Attributes()->SetFreeBoundaryAspect(new Prs3d_LineAspect(occ(theme::edge()), Aspect_TOL_SOLID, 2.4));
      myAis->Attributes()->SetUnFreeBoundaryAspect(new Prs3d_LineAspect(occ(theme::edge()), Aspect_TOL_SOLID, 2.4));
    }
    applyAppearances();
    if (myIsos) {
      myAis->Attributes()->SetIsoOnPlane(Standard_True);
      myAis->Attributes()->SetUIsoAspect(new Prs3d_IsoAspect(occ(theme::edge()), Aspect_TOL_SOLID, 0.8, 8));
      myAis->Attributes()->SetVIsoAspect(new Prs3d_IsoAspect(occ(theme::edge()), Aspect_TOL_SOLID, 0.8, 8));
      myAis->Attributes()->SetIsoOnTriangulation(Standard_True);
    }
    // A real selection mode here, not -1: passing -1 skips loading the object
    // into the selection manager, so every MoveTo finds nothing.
    myCtx->Display(myAis, wire ? AIS_WireFrame : AIS_Shaded, 4 /* faces */, Standard_False);
    if (myIsos && !wire) {
      // The isolines are a wireframe presentation; show it over the shading.
      myCtx->SetDisplayMode(myAis, AIS_Shaded, Standard_False);
    }
    buildAnalysis(myAnalysis && myGhost.IsNull() ? shown : TopoDS_Shape());
    if (!myAnalysisAis.IsNull()) {
      // The model fades out under the analysis -- glass with it, which has a
      // transparency of its own that the fade does not reach.
      if (Handle(AIS_ColoredShape) cs = Handle(AIS_ColoredShape)::DownCast(myAis); !cs.IsNull() && !myGlass.empty()) {
        for (const auto& [shape, clear] : myGlass) cs->SetCustomTransparency(shape, 0.999);
        myCtx->Redisplay(myAis, Standard_False);
      }
      myCtx->SetTransparency(myAis, 0.999, Standard_False);
    }
    if (!myHiddenEdges.IsNull()) { myCtx->Remove(myHiddenEdges, Standard_False); myHiddenEdges.Nullify(); }
    if (hidden && myGhost.IsNull()) {
      // Every edge, dashed, over everything: the visible ones are drawn solid
      // on top by the body, so what shows as dashed is what is hidden.
      myHiddenEdges = new AIS_Shape(shown);
      auto la = new Prs3d_LineAspect(Quantity_Color(0.55, 0.58, 0.63, Quantity_TOC_sRGB), Aspect_TOL_DASH, 1.0);
      myHiddenEdges->Attributes()->SetWireAspect(la);
      myHiddenEdges->Attributes()->SetFreeBoundaryAspect(la);
      myHiddenEdges->Attributes()->SetUnFreeBoundaryAspect(la);
      myHiddenEdges->SetZLayer(Graphic3d_ZLayerId_Topmost);
      myCtx->Display(myHiddenEdges, AIS_WireFrame, -1, Standard_False);
      myCtx->Deactivate(myHiddenEdges);
    }
    if (!myGhost.IsNull()) {
      myAis->Attributes()->SetFaceBoundaryDraw(Standard_False);
      // Glass too: it has a transparency of its own (see setGhost).
      if (Handle(AIS_ColoredShape) cs = Handle(AIS_ColoredShape)::DownCast(myAis); !cs.IsNull())
        for (const auto& [shape, clear] : myGlass) cs->SetCustomTransparency(shape, 1.0);
      myCtx->Redisplay(myAis, Standard_False);
      myCtx->SetTransparency(myAis, 1.0, Standard_False);
    }
    applyAccepts();
  }

  // Selection survives a rebuild where the things selected still exist.
  const bool blocked = blockSignals(true);
  mySelKeys.clear();
  for (const auto& k : keep) selectKey(k);
  blockSignals(blocked);
  refreshMarks();
}

// The bodies of what is shown, worked out once for the body on show and not
// at every move of the mouse: finding the body a face is on by asking the
// document afresh made every hover over a part of any size crawl.
const std::vector<std::pair<fc::FeatureId, TopoDS_Shape>>& Viewport::shownParts() const {
  const TopoDS_Shape now = shownBody().isNull() ? TopoDS_Shape() : shownBody().shape();
  if (!myPartsValid || !myPartsFor.IsEqual(now)) {
    myParts = myDoc.bodyParts(shownBody());
    for (const auto& [id, part] : shownBody().meshes()) myParts.emplace_back(id, part.shown);
    myPartsFor = now;
    myPartsValid = true;
    myBodyOfCell.Clear();
    for (const auto& [id, shape] : myParts) {
      TopTools_IndexedMapOfShape cells;
      TopExp::MapShapes(shape, TopAbs_FACE, cells);
      TopExp::MapShapes(shape, TopAbs_EDGE, cells);
      TopExp::MapShapes(shape, TopAbs_VERTEX, cells);
      for (int i = 1; i <= cells.Extent(); ++i)
        if (!myBodyOfCell.IsBound(cells(i))) myBodyOfCell.Bind(cells(i), id);
    }
  }
  return myParts;
}

// The looks: a body's colour or glass (or its material's colour), then any
// face's own, which wins over its body's. On the body as it is on show; used
// by the rebuild, and by itself when a look has changed and nothing else.
void Viewport::applyAppearances() {
  myPainted = 0;
  myGlass.clear();
  Handle(AIS_ColoredShape) cs = Handle(AIS_ColoredShape)::DownCast(myAis);
  const bool flat = myStyle == 4 || myStyle == 5, wire = myStyle == 3;
  if (cs.IsNull() || flat || wire) return;
  const auto& parts = shownParts();
  // Is there glass anywhere? Then what is behind it can be seen from behind:
  // a painted face is drawn from both sides, or it vanishes when looked at
  // through the glass from the back.
  bool anyGlass = false;
  for (const auto& kv : myDoc.props())
    if ((kv.first.rfind("color.", 0) == 0 || kv.first.rfind("facecolor.", 0) == 0) && Appearance::from(kv.second).glass) anyGlass = true;
  auto wear = [&](const TopoDS_Shape& shape, const Appearance& a) {
    if (!a.valid() || shape.IsNull()) return;
    // The look replaces whatever this shape wore before, whole: a plain
    // colour over glass is not glass of that colour.
    cs->UnsetCustomAspects(shape, Standard_True);
    myGlass.erase(std::remove_if(myGlass.begin(), myGlass.end(), [&](const auto& g) { return g.first.IsSame(shape); }), myGlass.end());
    if (a.glass) {
      // Glass is glossy as well as see-through: a material of its own, with
      // a highlight. A modest one: the light shines from the eye, and in a
      // flat-on view a strong highlight is the whole face at once -- every
      // glass came out as a white film with its tint gone.
      Graphic3d_MaterialAspect glass(Graphic3d_NameOfMaterial_UserDefined);
      glass.SetAmbientColor(Quantity_Color(0.12, 0.13, 0.15, Quantity_TOC_sRGB));
      glass.SetDiffuseColor(occ(a.colour));
      glass.SetSpecularColor(Quantity_Color(0.30, 0.31, 0.33, Quantity_TOC_sRGB));
      glass.SetEmissiveColor(Quantity_Color(0.0, 0.0, 0.0, Quantity_TOC_sRGB));
      glass.SetShininess(0.80f);
      Handle(AIS_ColoredDrawer) own = cs->CustomAspects(shape);
      own->SetupOwnShadingAspect();
      own->ShadingAspect()->SetMaterial(glass);
      own->SetOwnMaterial();
    }
    cs->SetCustomColor(shape, occ(a.colour));
    if (a.glass) {
      cs->SetCustomTransparency(shape, a.transparency());
      myGlass.emplace_back(shape, a.transparency());
    }
    if (anyGlass) {
      Handle(AIS_ColoredDrawer) own = cs->CustomAspects(shape);
      if (own->HasOwnShadingAspect())
        own->ShadingAspect()->Aspect()->SetFaceCulling(Graphic3d_TypeOfBackfacingModel_DoubleSided);
    }
    ++myPainted;
  };
  for (const auto& [bid, shape] : parts) {
    Appearance a = Appearance::from(myDoc.prop("color." + std::to_string(bid)));
    if (!a.valid())
      if (const Material* m = materialNamed(QString::fromStdString(myDoc.prop("material." + std::to_string(bid)))))
        a.colour = m->colour;
    wear(asShown(shape), a);
  }
  // The faces with looks of their own, by the hash each is kept under.
  std::map<std::uint64_t, Appearance> faceLooks;
  for (const auto& kv : myDoc.props()) {
    if (kv.first.rfind("facecolor.", 0) != 0) continue;
    const Appearance a = Appearance::from(kv.second);
    if (a.valid()) faceLooks[std::strtoull(kv.first.c_str() + 10, nullptr, 16)] = a;
  }
  if (!faceLooks.empty())
    for (const auto& k : shownBody().keys()) {
      if (k.kind != fc::Kind::Face) continue;
      const auto look = faceLooks.find(k.hash());
      if (look == faceLooks.end()) continue;
      const fc::Resolved r = shownBody().resolve(k);
      if (r.conf != fc::Confidence::Lost && !r.shapes.empty()) wear(asShown(r.one()), look->second);
    }
  if (myCycle) {
    // Each body its own colour, round a palette.
    static const char* const kPalette[] = {"#5b8def", "#e0705f", "#58c27d", "#e0b44f", "#a77ee8", "#4fc4cf", "#e07fb6", "#9aa86b"};
    int i = 0;
    for (const auto& [bid, shape] : parts) cs->SetCustomColor(asShown(shape), occ(QColor(kPalette[i++ % 8])));
  }
}

// A look has changed and nothing else: the model on show is repainted as it
// stands. (The full rebuild made the shape over again, with its marks, its
// hidden edges and its analysis, for a change of colour.)
void Viewport::refreshAppearances() {
  Handle(AIS_ColoredShape) cs = Handle(AIS_ColoredShape)::DownCast(myAis);
  if (cs.IsNull() || !myGhost.IsNull() || !myAnalysisAis.IsNull()) { rebuildFromDocument(); return; }
  cs->ClearCustomAspects();
  applyAppearances();
  myCtx->Redisplay(myAis, Standard_False);
  myView->Invalidate();
  update();
}

void Viewport::setBase(const fc::Body* base) {
  myBase = base;
  rebuildFromDocument();
}

void Viewport::setGhost(const TopoDS_Shape& given) {
  // (Beside parts the fits have moved, the bodies of the result that are
  // theirs unchanged are shown where they stand, as the model under it is.)
  const TopoDS_Shape result = asShown(given);
  if (!myGhost.IsNull()) myCtx->Remove(myGhost, Standard_False);
  myGhost.Nullify();
  if (!myGhostDiff.IsNull()) myCtx->Remove(myGhostDiff, Standard_False);
  myGhostDiff.Nullify();
  // While a command previews, the canvas shows its RESULT, exactly as OK will
  // leave it. The model the picks refer to stays where it is, invisible but
  // still answering the cursor -- a translucent result over a visible model
  // fought it for every shared face.
  // The model as it was, shown or put out of sight (still answering the
  // cursor). Out of sight when the preview is the whole result; on show when
  // the preview is only the piece that changes, drawn over it.
  auto showModel = [this](bool on) {
    if (myAis.IsNull()) return;
    myCtx->SetTransparency(myAis, on ? 0.0 : 1.0, Standard_False);
    // Glass has a transparency of its own, which the line above does not
    // reach: it is hidden with the rest, and comes back as it was.
    if (Handle(AIS_ColoredShape) cs = Handle(AIS_ColoredShape)::DownCast(myAis); !cs.IsNull())
      for (const auto& [shape, clear] : myGlass)
        cs->SetCustomTransparency(shape, !on ? 1.0 : !myAnalysisAis.IsNull() ? 0.999 : clear);
    // Its edges too, or the outline of what the preview replaced shows through.
    myAis->Attributes()->SetFaceBoundaryDraw(on ? Standard_True : Standard_False);
    myCtx->Redisplay(myAis, Standard_False);
  };
  if (result.IsNull()) showModel(true);
  if (!result.IsNull()) {
    myGhost = new AIS_Shape(result);
    myGhost->Attributes()->SetFaceBoundaryUpperContinuity(GeomAbs_C3);
    Graphic3d_MaterialAspect mat(Graphic3d_NameOfMaterial_UserDefined);
    // The body's own colour leaning a little toward the accent: it reads as
    // "this is what you will get", not as a different object.
    const QColor base = theme::shape();
    const QColor acc = myGhostTint.isValid() ? myGhostTint : QColor(theme::kAccent);
    const QColor tint(int(base.red() * 0.66 + acc.red() * 0.34), int(base.green() * 0.66 + acc.green() * 0.34),
                      int(base.blue() * 0.66 + acc.blue() * 0.34));
    mat.SetAmbientColor(Quantity_Color(0.10, 0.11, 0.13, Quantity_TOC_sRGB));
    mat.SetDiffuseColor(occ(tint));
    mat.SetSpecularColor(Quantity_Color(0.16, 0.16, 0.17, Quantity_TOC_sRGB));
    mat.SetEmissiveColor(Quantity_Color(0.0, 0.0, 0.0, Quantity_TOC_sRGB));
    mat.SetShininess(0.18f);
    // WHAT CHANGES is what is coloured, not the whole part: the result with
    // the model as it was taken away is what the command adds; the other way
    // round is what it takes. Extruding a boss on a plate colours the boss.
    TopoDS_Shape changed;
    bool taken = false;
    // (A hollow is shown as the hollowed part and nothing else: what it takes
    // is everything inside, and that, drawn in the cavity, hid the cavity.)
    // (Mesh bodies take no part in that: the faces they are drawn by have no
    // surfaces for the kernel to cut. A result that holds some is shown
    // whole; and the model is compared without its own.)
    bool meshInResult = false;
    for (TopExp_Explorer f(result, TopAbs_FACE); f.More() && !meshInResult; f.Next()) {
      TopLoc_Location where;
      meshInResult = BRep_Tool::Surface(TopoDS::Face(f.Current()), where).IsNull();
    }
    if (!meshInResult && !myGhostResultOnly && !myGhostQuick && !myAis.IsNull() && !myAis->Shape().IsNull()) {
      TopoDS_Shape before = myAis->Shape();
      if (!shownBody().meshes().empty()) {
        BRep_Builder bb;
        TopoDS_Compound exact;
        bb.MakeCompound(exact);
        for (TopoDS_Iterator it(before); it.More(); it.Next()) {
          bool mesh = false;
          for (const auto& [id, part] : shownBody().meshes()) mesh = mesh || part.shown.IsSame(it.Value());
          if (!mesh) bb.Add(exact, it.Value());
        }
        before = exact;
      }
      auto without = [](const TopoDS_Shape& a, const TopoDS_Shape& b) {
        try {
          OCC_CATCH_SIGNALS
          BRepAlgoAPI_Cut cut(a, b);
          if (cut.IsDone() && TopExp_Explorer(cut.Shape(), TopAbs_SOLID).More()) return cut.Shape();
        } catch (const Standard_Failure&) {}
        return TopoDS_Shape();
      };
      if (myGhostCuts) { changed = without(before, result); taken = !changed.IsNull(); }
      if (changed.IsNull()) changed = without(result, before);
      if (changed.IsNull() && !myGhostCuts) { changed = without(before, result); taken = !changed.IsNull(); }
    }
    if (changed.IsNull() && !myGhostResultOnly) {
      // It could not be told apart (or all of it is new): the whole result
      // wears the tint, dashed, as a thing still only proposed.
      myGhost->SetMaterial(mat);
      myGhost->SetColor(occ(tint));
      myGhost->Attributes()->SetFaceBoundaryDraw(Standard_True);
      myGhost->Attributes()->SetFaceBoundaryAspect(new Prs3d_LineAspect(occ(acc), Aspect_TOL_DASH, 2.2));
    } else {
      // The part itself, as it will be, in its own colour and outline...
      mat.SetDiffuseColor(occ(base));
      myGhost->SetMaterial(mat);
      myGhost->SetColor(occ(base));
      myGhost->Attributes()->SetFaceBoundaryDraw(Standard_True);
      myGhost->Attributes()->SetFaceBoundaryAspect(new Prs3d_LineAspect(occ(theme::edge()), Aspect_TOL_SOLID, 2.4));
      // ...and over it what is added (or, see-through, what is taken away),
      // in the colour of what the command does, dashed.
      const QColor strong(int(base.red() * 0.45 + acc.red() * 0.55), int(base.green() * 0.45 + acc.green() * 0.55),
                          int(base.blue() * 0.45 + acc.blue() * 0.55));
      if (!changed.IsNull()) {
        myGhostDiff = new AIS_Shape(changed);
        Graphic3d_MaterialAspect dm = mat;
        dm.SetDiffuseColor(occ(acc));
        dm.SetSpecularColor(Quantity_Color(0.0, 0.0, 0.0, Quantity_TOC_sRGB));
        myGhostDiff->SetMaterial(dm);
        myGhostDiff->SetColor(occ(acc));
        myGhostDiff->SetTransparency(taken ? 0.7f : 0.62f);
        myGhostDiff->Attributes()->SetFaceBoundaryDraw(Standard_True);
        myGhostDiff->Attributes()->SetFaceBoundaryAspect(new Prs3d_LineAspect(occ(acc), Aspect_TOL_DASH, 2.2));
        // Over everything, as the piece dragged out is (setDraft()): it
        // shares faces with the model, and in the same depth as them the
        // model cut through it. A piece taken away is inside the model, and
        // is seen through it this way.
        myGhostDiff->SetZLayer(Graphic3d_ZLayerId_Topmost);
      }
    }
    // The piece that changes is the whole preview: the model stays as it is
    // under it, and the result is not drawn as a body until OK makes it one.
    // (With no piece to show -- a hollow, a drag in progress, something that
    // could not be told apart -- the result stands in for the model.)
    // Neither is pickable: the cursor goes through to the model.
    showModel(!myGhostDiff.IsNull());
    if (myGhostDiff.IsNull()) myCtx->Display(myGhost, AIS_Shaded, -1, Standard_False);
    else myCtx->Display(myGhostDiff, AIS_Shaded, -1, Standard_False);
  }
  myView->Invalidate();
  update();
}

gp_Dir Viewport::viewDirection() const { return myView->Camera()->Direction(); }

void Viewport::setGlow(const TopoDS_Shape& faces, const QColor& tint) {
  if (myGlow.IsNull() && faces.IsNull()) return;
  if (!myGlow.IsNull()) myCtx->Remove(myGlow, Standard_False);
  myGlow.Nullify();
  if (!faces.IsNull()) {
    const QColor acc = tint.isValid() ? tint : QColor(theme::kAccent);
    myGlow = new AIS_Shape(asShown(faces));
    Graphic3d_MaterialAspect mat(Graphic3d_NameOfMaterial_UserDefined);
    mat.SetAmbientColor(Quantity_Color(0.10, 0.11, 0.13, Quantity_TOC_sRGB));
    mat.SetDiffuseColor(occ(acc));
    mat.SetSpecularColor(Quantity_Color(0.0, 0.0, 0.0, Quantity_TOC_sRGB));
    mat.SetEmissiveColor(Quantity_Color(0.0, 0.0, 0.0, Quantity_TOC_sRGB));
    myGlow->SetMaterial(mat);
    myGlow->SetColor(occ(acc));
    myGlow->SetTransparency(0.5f);
    myGlow->Attributes()->SetFaceBoundaryDraw(Standard_True);
    myGlow->Attributes()->SetFaceBoundaryAspect(new Prs3d_LineAspect(occ(acc), Aspect_TOL_SOLID, 2.6));
    myGlow->SetZLayer(Graphic3d_ZLayerId_Topmost);
    myCtx->Display(myGlow, AIS_Shaded, -1, Standard_False);
  }
  myView->Invalidate();
  update();
}

void Viewport::setLater(const TopoDS_Shape& edges) {
  if (myLater.IsNull() && edges.IsNull()) return;
  if (!myLater.IsNull()) myCtx->Remove(myLater, Standard_False);
  myLater.Nullify();
  if (!edges.IsNull()) {
    // Faint: the colour of an edge, most of the way to the ground it is on.
    const QColor e = theme::edge(), g = theme::viewportBottom();
    const double k = 0.42;
    const QColor ink = QColor::fromRgbF(e.redF() * k + g.redF() * (1 - k), e.greenF() * k + g.greenF() * (1 - k),
                                        e.blueF() * k + g.blueF() * (1 - k));
    myLater = new AIS_Shape(edges);
    // Whole faces among them are the faintest of veils (a round body has no
    // edges down its sides to say where it is); every edge is a dashed line.
    Graphic3d_MaterialAspect mat(Graphic3d_NameOfMaterial_UserDefined);
    mat.SetAmbientColor(occ(ink));
    mat.SetDiffuseColor(occ(ink));
    mat.SetSpecularColor(Quantity_Color(0.0, 0.0, 0.0, Quantity_TOC_sRGB));
    mat.SetEmissiveColor(Quantity_Color(0.0, 0.0, 0.0, Quantity_TOC_sRGB));
    myLater->SetMaterial(mat);
    myLater->SetColor(occ(ink));
    myLater->SetTransparency(0.9f);
    Handle(Prs3d_LineAspect) line = new Prs3d_LineAspect(occ(ink), Aspect_TOL_DASH, 1.3);
    myLater->Attributes()->SetFaceBoundaryDraw(Standard_True);
    myLater->Attributes()->SetFaceBoundaryAspect(line);
    myLater->Attributes()->SetWireAspect(line);
    myLater->Attributes()->SetFreeBoundaryAspect(line);
    myLater->Attributes()->SetUnFreeBoundaryAspect(line);
    myLater->Attributes()->SetLineAspect(line);
    // Over the model (what a later step adds inside it is seen too), and
    // shown with no selection mode: the cursor does not find it.
    myLater->SetZLayer(Graphic3d_ZLayerId_Topmost);
    myCtx->Display(myLater, AIS_Shaded, -1, Standard_False);
  }
  myView->Invalidate();
  update();
}

QImage Viewport::picture(const TopoDS_Shape& shape, const QSize& size, const gp_Dir* eye, const gp_Dir* up) {
  if (!myGlReady || shape.IsNull() || size.isEmpty()) return QImage();
  QImage out;
  makeCurrent();
  try {
    Handle(OpenGl_Context) gl = myDriver->GetSharedContext();
    if (gl.IsNull()) { doneCurrent(); return out; }
    const int w = size.width(), h = size.height();
    if (myPicViewer.IsNull()) {
      myPicViewer = new V3d_Viewer(myDriver);
      myPicViewer->SetDefaultLights();
      myPicViewer->SetLightOn();
      myPicCtx = new AIS_InteractiveContext(myPicViewer);
      myPicView = myPicViewer->CreateView();
      myPicView->SetImmediateUpdate(Standard_False);
      // Smooth edges by drawing at twice the size (as the canvas does).
      myPicView->ChangeRenderingParams().NbMsaaSamples = 0;
      myPicView->ChangeRenderingParams().RenderResolutionScale = 2.0f;
      Handle(Aspect_NeutralWindow) win = new Aspect_NeutralWindow();
      win->SetVirtual(Standard_True);
      win->SetNativeHandle(Aspect_Drawable(effectiveWinId()));
      win->SetSize(w, h);
      myPicView->SetWindow(win, gl->RenderingContext());
    }
    myPicCtx->RemoveAll(Standard_False);
    Handle(AIS_Shape) body = new AIS_Shape(shape);
    body->Attributes()->SetFaceBoundaryUpperContinuity(GeomAbs_C3);
    Graphic3d_MaterialAspect mat(Graphic3d_NameOfMaterial_UserDefined);
    const Quantity_Color base = occ(theme::shape());
    mat.SetAmbientColor(Quantity_Color(0.10, 0.11, 0.13, Quantity_TOC_sRGB));
    mat.SetDiffuseColor(base);
    mat.SetSpecularColor(Quantity_Color(0.16, 0.16, 0.17, Quantity_TOC_sRGB));
    mat.SetEmissiveColor(Quantity_Color(0.0, 0.0, 0.0, Quantity_TOC_sRGB));
    mat.SetShininess(0.18f);
    body->SetMaterial(mat);
    body->SetColor(base);
    body->Attributes()->SetFaceBoundaryDraw(Standard_True);
    body->Attributes()->SetFaceBoundaryAspect(new Prs3d_LineAspect(occ(theme::edge()), Aspect_TOL_SOLID, 1.6));
    myPicCtx->Display(body, AIS_Shaded, -1, Standard_False);
    // On the card's own ground, from the home corner, all of it in view.
    myPicView->SetBackgroundColor(occ(QColor(theme::kSurface)));
    if (eye) myPicView->SetProj(eye->X(), eye->Y(), eye->Z());
    else if (myYUp) myPicView->SetProj(V3d_XposYposZpos); else myPicView->SetProj(V3d_XposYnegZpos);
    if (up) myPicView->SetUp(up->X(), up->Y(), up->Z());
    else if (myYUp) myPicView->SetUp(0, 1, 0); else myPicView->SetUp(0, 0, 1);
    Handle(Aspect_NeutralWindow) win = Handle(Aspect_NeutralWindow)::DownCast(myPicView->Window());
    Standard_Integer ww = 0, wh = 0;
    win->Size(ww, wh);
    if (ww != w || wh != h) { win->SetSize(w, h); myPicView->MustBeResized(); }
    myPicView->FitAll(0.03, Standard_False);
    myPicView->ZFitAll();
    Image_PixMap pix;
    V3d_ImageDumpOptions how;
    how.Width = w;
    how.Height = h;
    how.BufferType = Graphic3d_BT_RGB;
    if (myPicView->ToPixMap(pix, how) && pix.Format() == Image_Format_RGB && int(pix.Width()) == w && int(pix.Height()) == h) {
      out = QImage(w, h, QImage::Format_RGB888);
      for (int y = 0; y < h; ++y) {
        const int row = pix.IsTopDown() ? y : h - 1 - y;
        std::memcpy(out.scanLine(y), pix.Row(std::size_t(row)), std::size_t(w) * 3);
      }
    }
    myPicCtx->RemoveAll(Standard_False);
    // As after a frame: OCCT's cached state says "nothing bound" and GL agrees.
    gl->BindProgram(Handle(OpenGl_ShaderProgram)());
    QOpenGLFunctions* f = QOpenGLContext::currentContext()->functions();
    f->glBindBuffer(GL_ARRAY_BUFFER, 0);
    f->glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, 0);
    f->glActiveTexture(GL_TEXTURE0);
    f->glBindTexture(GL_TEXTURE_2D, 0);
  } catch (const Standard_Failure& e) {
    qWarning("facecad: the picture could not be drawn: %s", e.GetMessageString());
    out = QImage();
  }
  doneCurrent();
  myView->Invalidate();
  update();
  return out;
}

void Viewport::setDraft(const TopoDS_Shape& piece, const QColor& tint) {
  if (!myDraft.IsNull()) myCtx->Remove(myDraft, Standard_False);
  myDraft.Nullify();
  if (!piece.IsNull()) {
    // The model itself is what it is drawn over: a result left up from
    // before the drag began is out of date, and goes.
    if (!myGhost.IsNull()) setGhost(TopoDS_Shape());
    const QColor acc = tint.isValid() ? tint : QColor(theme::kAccent);
    myDraft = new AIS_Shape(piece);
    Graphic3d_MaterialAspect mat(Graphic3d_NameOfMaterial_UserDefined);
    mat.SetAmbientColor(Quantity_Color(0.10, 0.11, 0.13, Quantity_TOC_sRGB));
    mat.SetDiffuseColor(occ(acc));
    mat.SetSpecularColor(Quantity_Color(0.0, 0.0, 0.0, Quantity_TOC_sRGB));
    mat.SetEmissiveColor(Quantity_Color(0.0, 0.0, 0.0, Quantity_TOC_sRGB));
    myDraft->SetMaterial(mat);
    myDraft->SetColor(occ(acc));
    myDraft->SetTransparency(0.62f);
    myDraft->Attributes()->SetFaceBoundaryDraw(Standard_True);
    myDraft->Attributes()->SetFaceBoundaryAspect(new Prs3d_LineAspect(occ(acc), Aspect_TOL_DASH, 2.2));
    // Over everything: it shares faces with the model (the one it grows
    // from, the sides it runs along), and in the same depth as them the two
    // would flicker through each other.
    myDraft->SetZLayer(Graphic3d_ZLayerId_Topmost);
    myCtx->Display(myDraft, AIS_Shaded, -1, Standard_False);
  }
  myView->Invalidate();
  update();
}

// The ghost is made from the body's colour and its tint when it is put up,
// and keeps them. When either has changed under it (the mode, or the tint
// that goes with the mode) the same result is put up again.
void Viewport::recolourGhost() {
  if (myGhost.IsNull()) return;
  const TopoDS_Shape result = myGhost->Shape();   // its own copy: setGhost() lets the old ghost go first
  setGhost(result);
}

void Viewport::showSelection(const std::vector<fc::ElementKey>& keys) {
  const bool blocked = blockSignals(true);
  mySelKeys.clear();
  for (const auto& k : keys) selectKey(k);
  blockSignals(blocked);
  forgetUnselectedThrough();
  refreshMarks();
}

void Viewport::forgetUnselectedThrough() {
  myThroughKeys.erase(std::remove_if(myThroughKeys.begin(), myThroughKeys.end(),
                                     [&](const fc::ElementKey& k) { return !isSelected(k); }),
                      myThroughKeys.end());
}

void Viewport::setAccepts(cmd::Accepts a) {
  if (myAccepts == a) return;
  myAccepts = a;
  myPainter.setCagesForPick(a != cmd::Accepts::Any && (cmd::has(a, cmd::Accepts::FormVertex) || cmd::has(a, cmd::Accepts::FormEdge) ||
                                                     cmd::has(a, cmd::Accepts::FormFace)));
  applyAccepts();
  refreshCommandPlanes();
  myHasHover = false;
  update();
}

void Viewport::applyAccepts() {
  if (myAis.IsNull()) return;
  using A = cmd::Accepts;
  const bool faces = cmd::has(myAccepts, A::Face) || cmd::has(myAccepts, A::PlanarFace) ||
                     cmd::has(myAccepts, A::Body) || cmd::has(myAccepts, A::FormFace) || cmd::has(myAccepts, A::MeshGroup);
  const bool edges = cmd::has(myAccepts, A::Edge);
  const bool verts = cmd::has(myAccepts, A::Vertex);
  // Only the kinds the cursor is allowed to find are active, so what
  // highlights is always something a click will take.
  auto set = [&](int mode, bool on) {
    if (on) myCtx->Activate(myAis, mode); else myCtx->Deactivate(myAis, mode);
  };
  set(4, faces);
  set(2, edges);
  set(1, verts);
}

namespace {
// A mesh body is drawn by faces of its own that are no faces of the model:
// which mesh one of them belongs to, and which of its face groups it is (-1:
// the mesh is drawn as one face and has no group to name).
bool meshOfFace(const fc::Body& body, const TopoDS_Shape& face, fc::FeatureId& mesh, int& group) {
  for (const auto& [id, part] : body.meshes()) {
    int at = 0;
    for (TopoDS_Iterator it(part.shown); it.More(); it.Next(), ++at) {
      if (!it.Value().IsSame(face)) continue;
      mesh = id;
      group = at < int(part.groups.size()) ? part.groups[std::size_t(at)] : -1;
      return true;
    }
  }
  return false;
}
// The face one face group of a mesh is drawn by.
bool faceOfMeshGroup(const fc::Body& body, const fc::ElementKey& k, TopoDS_Shape& face) {
  const auto found = body.meshes().find(k.feature);
  if (found == body.meshes().end()) return false;
  int at = 0;
  for (TopoDS_Iterator it(found->second.shown); it.More(); it.Next(), ++at)
    if (at < int(found->second.groups.size()) && found->second.groups[std::size_t(at)] == refs::meshGroupOf(k)) {
      face = it.Value();
      return true;
    }
  return false;
}
}  // namespace

QString Viewport::describe(const fc::ElementKey& k) const {
  if (refs::isMeshGroup(k)) {
    for (const auto& b : myDoc.bodies())
      if (b.id == k.feature) return QString("Group %1 of %2").arg(refs::meshGroupOf(k)).arg(QString::fromStdString(b.name));
    return "Face group";
  }
  // An edge or a corner belongs to the feature that made it: the latest of
  // those whose faces meet there.
  const fc::FeatureId made = refs::isCell(k) ? myDoc.makerOf(k) : k.feature;
  const fc::Feature* f = myDoc.feature(made);
  const QString owner = f ? QString::fromStdString(f->name) : QString("the body");
  if (refs::isText(k) || refs::isProfile(k)) {
    // A letter is said as a letter, and its text by what it says.
    fc::ElementKey whole = k;
    const bool letter = refs::isProfile(k) && myPainter.textOf(k, whole);
    if (letter || refs::isText(k)) {
      QString words;
      if (f && f->sketch)
        if (const auto* e = f->sketch->entity(fc::sketch::EntityId(refs::textEntity(whole)))) words = QString::fromStdString(e->text);
      if (words.size() > 24) words = words.left(23) + QChar(0x2026);
      return letter ? QString("Letter of \"%1\"").arg(words) : QString("All of \"%1\"").arg(words);
    }
    return QString("Profile of %1").arg(owner);
  }
  if (refs::isBody(k)) {
    for (const auto& b : myDoc.bodies())
      if (b.id == k.feature) return QString::fromStdString(b.name);
    return "Body";
  }
  if (refs::isSketch(k))  return owner;
  if (refs::isPlane(k)) {
    if (k.feature == 0) return QStringList{"XY plane", "XZ plane", "YZ plane"}.value(int(k.seed), "plane");
    return owner;
  }
  const char* kind = k.kind == fc::Kind::Face ? "Face" : k.kind == fc::Kind::Edge ? "Edge" : "Vertex";
  return QString("%1 of %2").arg(kind, owner);
}

// What OCCT detected under the pixel, turned into a durable name. Nothing
// here re-chooses among the candidates: the highlight and the answer are the
// same owner.
bool Viewport::detect(double x, double y, fc::ElementKey& out, TopoDS_Shape& shape) {
  if (!myGlReady || myAis.IsNull()) return false;
  myCtx->MoveTo(int(std::lround(x * dpr())), int(std::lround(y * dpr())), myView, Standard_False);
  const QPointF at(x, y);

  // Every candidate under the cursor, then an explicit choice: a vertex
  // within 7 px, else an edge within 5 px, else the nearest face. Pointing
  // AT an edge means the edge, even where OCCT's depth sort would hand the
  // pixel to the face beside it.
  //
  // An edge or a corner BEHIND the face under the cursor is another matter.
  // The selector reports it all the same (it goes by where things are on
  // screen, not by what hides what), and it used to be taken like any other:
  // a click on a face landed on an edge on the far side of the part, with no
  // sign of it on screen. Now what is in front always comes first. What is
  // behind is offered only while a command is collecting picks -- that is
  // how the far edges of a part are rounded without turning it over -- and
  // from closer in; and it lights up through the part, so it can be seen
  // before it is taken. (Press and hold lists everything behind, in any
  // mode: openBehindList.)
  Handle(StdSelect_BRepOwner) bestFace, bestEdge, bestVert, behindEdge, behindVert;
  double edgeDist = 1e9, vertDist = 1e9, behindEdgeDist = 1e9, behindVertDist = 1e9, faceDepth = 0;
  const int n = myCtx->MainSelector()->NbPicked();
  for (int i = 1; i <= n && bestFace.IsNull(); ++i) {
    Handle(StdSelect_BRepOwner) b = Handle(StdSelect_BRepOwner)::DownCast(myCtx->MainSelector()->Picked(i));
    if (b.IsNull() || !b->HasShape() || b->Selectable() != myAis || b->Shape().ShapeType() != TopAbs_FACE) continue;
    bestFace = b;
    myDetectPoint = myCtx->MainSelector()->PickedPoint(i);
    faceDepth = myCtx->MainSelector()->PickedData(i).Depth;
  }
  // What hides things is the face the cursor is ON. The selector also
  // reports a nearer face whose outline merely passes within its tolerance
  // of the cursor; taken for the one in front, that made a plainly visible
  // edge of the face beyond it count as hidden. The face the cursor is on is
  // the first whose picked point is under the cursor itself.
  Handle(StdSelect_BRepOwner) occluder;
  for (int i = 1; i <= n && occluder.IsNull(); ++i) {
    Handle(StdSelect_BRepOwner) b = Handle(StdSelect_BRepOwner)::DownCast(myCtx->MainSelector()->Picked(i));
    if (b.IsNull() || !b->HasShape() || b->Selectable() != myAis || b->Shape().ShapeType() != TopAbs_FACE) continue;
    const QPointF hit = toScreen(myCtx->MainSelector()->PickedPoint(i));
    if (std::hypot(hit.x() - at.x(), hit.y() - at.y()) > 2.5) continue;
    occluder = b;
    faceDepth = myCtx->MainSelector()->PickedData(i).Depth;
  }
  // In the styles that draw the far edges (wireframe, hidden edges shown)
  // they are on screen to be clicked, and nothing counts as hidden.
  if (myStyle == 2 || myStyle == 3 || myStyle == 4) occluder.Nullify();
  // The edges and corners of the face in front are in front with it.
  TopTools_IndexedMapOfShape ofFront;
  if (!occluder.IsNull()) {
    TopExp::MapShapes(occluder->Shape(), TopAbs_EDGE, ofFront);
    TopExp::MapShapes(occluder->Shape(), TopAbs_VERTEX, ofFront);
  }
  const double depthSlack = std::max(pixelSize() * 8.0, 1e-7);
  for (int i = 1; i <= n; ++i) {
    Handle(StdSelect_BRepOwner) b = Handle(StdSelect_BRepOwner)::DownCast(myCtx->MainSelector()->Picked(i));
    if (b.IsNull() || !b->HasShape() || b->Selectable() != myAis) continue;
    const TopoDS_Shape s = b->Shape();
    if (s.ShapeType() != TopAbs_EDGE && s.ShapeType() != TopAbs_VERTEX) continue;
    try {
      // A seam has no name: it is not an edge of the part, and the face
      // it runs across is what is under the cursor.
      fc::ElementKey named;
      if (!shownBody().keyOf(asModelled(s), named)) continue;
      const bool behind = !occluder.IsNull() && !ofFront.Contains(s) &&
                          myCtx->MainSelector()->PickedData(i).Depth > faceDepth + depthSlack;
      if (s.ShapeType() == TopAbs_EDGE) {
        BRepAdaptor_Curve c(TopoDS::Edge(s));
        const double f = c.FirstParameter(), l = c.LastParameter();
        const int steps = c.GetType() == GeomAbs_Line ? 1 : 48;
        QPointF prev = toScreen(c.Value(f));
        double nearest = 1e9;
        for (int k = 1; k <= steps; ++k) {
          const QPointF cur = toScreen(c.Value(f + (l - f) * k / steps));
          const QPointF d = cur - prev;
          const double len2 = QPointF::dotProduct(d, d);
          double t = len2 > 1e-12 ? QPointF::dotProduct(at - prev, d) / len2 : 0.0;
          t = std::clamp(t, 0.0, 1.0);
          const QPointF q = prev + d * t;
          nearest = std::min(nearest, std::hypot(at.x() - q.x(), at.y() - q.y()));
          prev = cur;
        }
        if (behind) { if (nearest < behindEdgeDist) { behindEdgeDist = nearest; behindEdge = b; } }
        else if (nearest < edgeDist) { edgeDist = nearest; bestEdge = b; }
      } else {
        const QPointF q = toScreen(BRep_Tool::Pnt(TopoDS::Vertex(s)));
        const double dist = std::hypot(at.x() - q.x(), at.y() - q.y());
        if (behind) { if (dist < behindVertDist) { behindVertDist = dist; behindVert = b; } }
        else if (dist < vertDist) { vertDist = dist; bestVert = b; }
      }
    } catch (const Standard_Failure&) {}
  }
  const bool through = bool(myPickHandler) && myAccepts != cmd::Accepts::Any;
  Handle(StdSelect_BRepOwner) chosen;
  myDetectBehind = false;
  if (!bestVert.IsNull() && vertDist <= 7.0) chosen = bestVert;
  else if (!bestEdge.IsNull() && edgeDist <= 5.0) chosen = bestEdge;
  else if (through && !behindVert.IsNull() && behindVertDist <= 5.0) { chosen = behindVert; myDetectBehind = true; }
  else if (through && !behindEdge.IsNull() && behindEdgeDist <= 4.0) { chosen = behindEdge; myDetectBehind = true; }
  else if (!bestFace.IsNull()) chosen = bestFace;
  else if (!bestEdge.IsNull()) chosen = bestEdge;
  else chosen = bestVert;
  if (chosen.IsNull()) return false;
  shape = asModelled(chosen->Shape());
  // Where that is on the model as built: on a part the fits have moved, the
  // point under the cursor taken back with it.
  myDetectModel = myDetectPoint;
  if (int at = 0; !myMoves.empty() && myShownCell.Find(chosen->Shape(), at) && at >= 0 && at < int(myMoves.size()))
    myDetectModel.Transform(myMoves[std::size_t(at)].trsf.Inverted());
  {
    // On a mesh: the mesh whole, or the face group under the cursor for a
    // command that takes those.
    fc::FeatureId mesh = 0;
    int group = -1;
    if (meshOfFace(shownBody(), shape, mesh, group)) {
      const bool byGroup = myAccepts != cmd::Accepts::Any && cmd::has(myAccepts, cmd::Accepts::MeshGroup) && group >= 0;
      out = byGroup ? refs::meshGroup(mesh, group) : refs::body(mesh);
      return true;
    }
  }
  if (!shownBody().keyOf(shape, out)) return false;
  // A command that wants a flat face is not offered a curved one.
  if (cmd::has(myAccepts, cmd::Accepts::PlanarFace) && !cmd::has(myAccepts, cmd::Accepts::Face) &&
      shape.ShapeType() == TopAbs_FACE) {
    try {
      if (BRepAdaptor_Surface(TopoDS::Face(shape)).GetType() != GeomAbs_Plane) return false;
    } catch (...) { return false; }
  }
  return true;
}

// The hover and selection marks: copies of the cells in the highlight
// colours, drawn over the model. Faces sit in the scene with a polygon offset
// so they win over the face they cover; edges and vertices draw on top, so a
// thin selected edge cannot vanish into the faces beside it.
namespace {
// What is one face to the eye: the face given, and whatever runs on from it
// across a joint the kernel has marked as perfectly smooth. A long thread's
// flank is made in stretches joined that way (the kernel cannot be trusted
// with one face that winds through dozens of turns); nothing is drawn at
// such a joint, so what lights up must not stop there either.
std::vector<TopoDS_Shape> asOne(const TopoDS_Shape& whole, const TopoDS_Shape& face) {
  std::vector<TopoDS_Shape> out{face};
  if (whole.IsNull() || face.IsNull() || face.ShapeType() != TopAbs_FACE) return out;
  auto joint = [](const TopoDS_Edge& e, const TopoDS_Face& of) {
    // (A seam is as smooth, but it is the face meeting itself.)
    return !BRep_Tool::Degenerated(e) && !BRep_Tool::IsClosed(e, of) && BRep_Tool::MaxContinuity(e) == GeomAbs_CN;
  };
  bool any = false;
  for (TopExp_Explorer e(face, TopAbs_EDGE); e.More() && !any; e.Next()) any = joint(TopoDS::Edge(e.Current()), TopoDS::Face(face));
  if (!any) return out;                       // nearly every face: nothing to look up
  TopTools_IndexedDataMapOfShapeListOfShape facesOf;
  TopExp::MapShapesAndAncestors(whole, TopAbs_EDGE, TopAbs_FACE, facesOf);
  for (std::size_t i = 0; i < out.size(); ++i) {
    const TopoDS_Face here = TopoDS::Face(out[i]);
    for (TopExp_Explorer e(here, TopAbs_EDGE); e.More(); e.Next()) {
      const TopoDS_Edge edge = TopoDS::Edge(e.Current());
      if (!joint(edge, here)) continue;
      const int at = facesOf.FindIndex(edge);
      if (!at) continue;
      for (TopTools_ListOfShape::Iterator it(facesOf(at)); it.More(); it.Next()) {
        const TopoDS_Face next = TopoDS::Face(it.Value());
        if (next.IsSame(here) || BRep_Tool::Continuity(edge, here, next) != GeomAbs_CN) continue;
        bool have = false;
        for (const TopoDS_Shape& o : out) have = have || o.IsSame(next);
        if (!have) out.push_back(next);
      }
    }
  }
  return out;
}
}  // namespace

void Viewport::refreshMarks() {
  for (auto& m : myMarks) if (!m.IsNull()) myCtx->Remove(m, Standard_False);
  myMarks.clear();
  // `through`: drawn over everything, for what is hidden behind the part --
  // a mark that the part itself covers says nothing.
  auto add = [&](const std::vector<TopoDS_Shape>& shapes, const QColor& colour, float alpha, bool through = false) {
    BRep_Builder bb;
    TopoDS_Compound faces, lines;
    bb.MakeCompound(faces);
    bb.MakeCompound(lines);
    bool anyFace = false, anyLine = false;
    for (const TopoDS_Shape& modelled : shapes) {
      if (modelled.IsNull()) continue;
      const TopoDS_Shape s = asShown(modelled);      // on a moved part: where it is shown
      if (s.ShapeType() == TopAbs_FACE) { bb.Add(faces, s); anyFace = true; }
      else { bb.Add(lines, s); anyLine = true; }
    }
    if (anyFace) {
      Handle(AIS_Shape) a = new AIS_Shape(faces);
      a->SetColor(occ(colour));
      a->SetTransparency(alpha);
      a->Attributes()->SetFaceBoundaryDraw(Standard_True);
      // (Not along a seam or a smooth joint: the model has no line there.)
      a->Attributes()->SetFaceBoundaryUpperContinuity(GeomAbs_C3);
      a->Attributes()->SetFaceBoundaryAspect(new Prs3d_LineAspect(occ(colour), Aspect_TOL_SOLID, 2.5));
      a->Attributes()->SetShadingAspect(new Prs3d_ShadingAspect());
      a->Attributes()->ShadingAspect()->SetColor(occ(colour));
      a->Attributes()->ShadingAspect()->SetTransparency(alpha);
      a->Attributes()->ShadingAspect()->Aspect()->SetPolygonOffsets(Aspect_POM_Fill, -2.0f, -2.0f);
      myCtx->Display(a, AIS_Shaded, -1, Standard_False);
      if (through) myCtx->SetZLayer(a, Graphic3d_ZLayerId_Topmost);
      myMarks.push_back(a);
    }
    if (anyLine) {
      Handle(AIS_Shape) a = new AIS_Shape(lines);
      a->SetColor(occ(colour));
      a->SetWidth(4.0);
      a->Attributes()->SetPointAspect(new Prs3d_PointAspect(Aspect_TOM_BALL, occ(colour), 2.6));
      myCtx->Display(a, AIS_WireFrame, -1, Standard_False);
      // Over everything, always: an edge picked on the far side of the part
      // (by a box, through the part, from the list of what is behind) lit up
      // behind the part, which is to say not at all.
      myCtx->SetZLayer(a, Graphic3d_ZLayerId_Topmost);
      myMarks.push_back(a);
    }
  };
  // Bodies as they are shown: under a preview that is the model before it.
  const bool anyBody = (myHasHover && refs::isBody(myHoverKey)) ||
                       std::any_of(mySelKeys.begin(), mySelKeys.end(), refs::isBody);
  const auto parts = anyBody ? shownParts() : decltype(myDoc.bodyParts(shownBody())){};
  // Faces taken from behind the part stay lit through it for as long as they
  // are selected. (What is no longer selected is forgotten where the
  // selection is set as a whole -- not here, which runs while it is still
  // being put together key by key.)
  std::vector<TopoDS_Shape> sel, selThrough;
  for (const auto& k : mySelKeys) {
    if (refs::isBody(k)) {
      for (const auto& [id, shape] : parts)
        if (id == k.feature)
          for (TopExp_Explorer f(shape, TopAbs_FACE); f.More(); f.Next()) sel.push_back(f.Current());
      continue;
    }
    if (refs::isMeshGroup(k)) {
      TopoDS_Shape face;
      if (faceOfMeshGroup(shownBody(), k, face)) sel.push_back(face);
      continue;
    }
    if (!refs::isCell(k)) continue;
    const fc::Resolved r = shownBody().resolve(k);
    if (r.conf == fc::Confidence::Lost || r.shapes.empty()) continue;
    const bool through = std::find(myThroughKeys.begin(), myThroughKeys.end(), k) != myThroughKeys.end();
    for (const TopoDS_Shape& s : asOne(shownBody().shape(), r.one())) (through ? selThrough : sel).push_back(s);
  }
  if (!sel.empty()) add(sel, theme::selected(), 0.35f);
  if (!selThrough.empty()) add(selThrough, theme::selected(), 0.35f, true);
  if (myHasHover && refs::isBody(myHoverKey) && !isSelected(myHoverKey)) {
    std::vector<TopoDS_Shape> faces;
    for (const auto& [id, shape] : parts)
      if (id == myHoverKey.feature)
        for (TopExp_Explorer f(shape, TopAbs_FACE); f.More(); f.Next()) faces.push_back(f.Current());
    if (!faces.empty()) add(faces, theme::highlight(), 0.6f, myHoverBehind);
  }
  if (myHasHover && refs::isMeshGroup(myHoverKey) && !isSelected(myHoverKey)) {
    TopoDS_Shape face;
    if (faceOfMeshGroup(shownBody(), myHoverKey, face)) add({face}, theme::highlight(), 0.6f);
  }
  if (myHasHover && refs::isCell(myHoverKey) && (!isSelected(myHoverKey) || myHoverBehind)) {
    const fc::Resolved r = shownBody().resolve(myHoverKey);
    if (r.conf != fc::Confidence::Lost && !r.shapes.empty())
      add(asOne(shownBody().shape(), r.one()), theme::highlight(), 0.55f, myHoverBehind);
  }
  // Pickable planes light up like faces do.
  for (std::size_t i = 0; i < myCmdPlanes.size(); ++i) {
    const bool sel = isSelected(myCmdPlaneKeys[i]);
    const bool hov = myHasHover && myHoverKey == myCmdPlaneKeys[i];
    if (refs::isPlane(myCmdPlaneKeys[i])) myCmdPlanes[i]->SetTransparency(sel ? 0.45f : hov ? 0.6f : 0.82f);
    myCmdPlanes[i]->SetColor(occ(sel ? theme::selected() : hov ? theme::highlight() : myCmdPlaneTint[i]));
    myCtx->Redisplay(myCmdPlanes[i], Standard_False);
  }
  myView->Invalidate();
  update();
}

void Viewport::refreshCommandPlanes() {
  for (auto& a : myCmdPlanes) if (!a.IsNull()) myCtx->Remove(a, Standard_False);
  myCmdPlanes.clear();
  myCmdPlaneKeys.clear();
  myCmdPlaneTint.clear();
  const bool planes = cmd::has(myAccepts, cmd::Accepts::Plane), axes = cmd::has(myAccepts, cmd::Accepts::Axis);
  const bool points = cmd::has(myAccepts, cmd::Accepts::Point);
  if ((!planes && !axes && !points) || myAccepts == cmd::Accepts::Any || myPlanePick) {
    if (!myView.IsNull()) myView->Invalidate();
    return;
  }
  double half = 50.0;
  if (!myDoc.body().isNull()) {
    Bnd_Box b;
    BRepBndLib::Add(myDoc.body().shape(), b);
    if (!b.IsVoid()) half = 0.6 * std::max(std::sqrt(b.SquareExtent()), 30.0);
  }
  auto add = [&](const gp_Ax3& ax, const QColor& c, const fc::ElementKey& k) {
    try {
      Handle(AIS_Shape) a = new AIS_Shape(BRepBuilderAPI_MakeFace(gp_Pln(ax), -half, half, -half, half).Face());
      a->SetColor(occ(c));
      a->SetTransparency(0.82f);
      myCtx->Display(a, AIS_Shaded, 0, Standard_False);
      myCmdPlanes.push_back(a);
      myCmdPlaneKeys.push_back(k);
      myCmdPlaneTint.push_back(c);
    } catch (const Standard_Failure&) {}
  };
  const SketchPlane o[3] = {SketchPlane::XY(), SketchPlane::XZ(), SketchPlane::YZ()};
  const QColor tint[3] = {QColor("#5b8def"), QColor("#58c27d"), QColor("#e0705f")};
  if (planes) {
    for (int i = 0; i < 3; ++i) add(gp_Ax3(o[i].origin, o[i].normal, o[i].xdir), tint[i], refs::plane(0, i));
    for (const auto& d : myDoc.datums())
      if (d.kind == fc::Datum::Kind::Plane)
        add(gp_Ax3(d.origin, d.normal, d.xdir), QColor(theme::kConstruct), refs::plane(d.id));
  }
  if (axes) {
    auto line = [&](const gp_Pnt& at, const gp_Dir& d, const QColor& c, const fc::ElementKey& k) {
      try {
        Handle(AIS_Shape) a = new AIS_Shape(BRepBuilderAPI_MakeEdge(at.Translated(gp_Vec(d) * -half),
                                                                    at.Translated(gp_Vec(d) * half)).Edge());
        a->SetColor(occ(c));
        a->SetWidth(3.0);
        myCtx->Display(a, AIS_WireFrame, 0, Standard_False);
        myCmdPlanes.push_back(a);
        myCmdPlaneKeys.push_back(k);
        myCmdPlaneTint.push_back(c);
      } catch (const Standard_Failure&) {}
    };
    const QColor axc[3] = {QColor("#e0705f"), QColor("#58c27d"), QColor("#5b8def")};
    const gp_Dir ad[3] = {gp_Dir(1, 0, 0), gp_Dir(0, 1, 0), gp_Dir(0, 0, 1)};
    for (int i = 0; i < 3; ++i) line(gp_Pnt(), ad[i], axc[i], refs::axis(0, i));
    for (const auto& d : myDoc.datums())
      if (d.kind == fc::Datum::Kind::Axis) line(d.origin, d.normal, QColor(theme::kConstruct), refs::axis(d.id));
  }
  if (points) {
    auto dot = [&](const gp_Pnt& at, const fc::ElementKey& k) {
      Handle(AIS_Shape) a = new AIS_Shape(BRepBuilderAPI_MakeVertex(at).Vertex());
      a->SetColor(occ(QColor(theme::kConstruct)));
      a->Attributes()->SetPointAspect(new Prs3d_PointAspect(Aspect_TOM_BALL, occ(QColor(theme::kConstruct)), 3.0));
      myCtx->Display(a, AIS_WireFrame, 0, Standard_False);
      myCmdPlanes.push_back(a);
      myCmdPlaneKeys.push_back(k);
      myCmdPlaneTint.push_back(QColor(theme::kConstruct));
    };
    dot(gp_Pnt(), refs::point(0));
    for (const auto& d : myDoc.datums())
      if (d.kind == fc::Datum::Kind::Point) dot(d.origin, refs::point(d.id));
  }
  myView->Invalidate();
  update();
}

bool Viewport::planeOfKey(const fc::ElementKey& k, gp_Pln& out) const {
  if (refs::isPlane(k)) {
    if (k.feature == 0) {
      const SketchPlane o[3] = {SketchPlane::XY(), SketchPlane::XZ(), SketchPlane::YZ()};
      const SketchPlane& p = o[std::min<std::uint64_t>(k.seed, 2)];
      out = gp_Pln(gp_Ax3(p.origin, p.normal, p.xdir));
      return true;
    }
    for (const auto& d : myDoc.datums())
      if (d.id == k.feature && d.kind == fc::Datum::Kind::Plane) { out = gp_Pln(gp_Ax3(d.origin, d.normal, d.xdir)); return true; }
    return false;
  }
  if (!refs::isCell(k) || k.kind != fc::Kind::Face) return false;
  const fc::Resolved r = shownBody().resolve(k);
  if (r.conf == fc::Confidence::Lost || r.shapes.empty()) return false;
  try {
    BRepAdaptor_Surface su(TopoDS::Face(r.one()));
    if (su.GetType() != GeomAbs_Plane) return false;
    out = fc::asItLooks(su.Plane());
    if (r.one().Orientation() == TopAbs_REVERSED) out.SetAxis(out.Axis().Reversed());
    return true;
  } catch (const Standard_Failure&) { return false; }
}

bool Viewport::cubeAt(double x, double y) {
  if (myCube.IsNull() || !myGlReady) return false;
  myCtx->MoveTo(int(std::lround(x * dpr())), int(std::lround(y * dpr())), myView, Standard_False);
  Handle(SelectMgr_EntityOwner) own = myCtx->DetectedOwner();
  return !own.IsNull() && own->Selectable() == myCube;
}

std::vector<fc::ElementKey> Viewport::candidatesAt(double x, double y) {
  std::vector<fc::ElementKey> out;
  if (!myGlReady || myAis.IsNull()) return out;
  // Every kind active for a moment, so the selector reports them all.
  myCtx->Activate(myAis, 4); myCtx->Activate(myAis, 2); myCtx->Activate(myAis, 1);
  myCtx->MoveTo(int(std::lround(x * dpr())), int(std::lround(y * dpr())), myView, Standard_False);
  const int n = myCtx->MainSelector()->NbPicked();
  for (int i = 1; i <= n; ++i) {
    Handle(StdSelect_BRepOwner) b = Handle(StdSelect_BRepOwner)::DownCast(myCtx->MainSelector()->Picked(i));
    if (b.IsNull() || !b->HasShape() || b->Selectable() != myAis) continue;
    fc::ElementKey k;
    if (!shownBody().keyOf(asModelled(b->Shape()), k)) continue;
    if (std::find(out.begin(), out.end(), k) == out.end()) out.push_back(k);
    fc::ElementKey body;
    if (bodyOf(k, body) && std::find(out.begin(), out.end(), body) == out.end()) out.push_back(body);
  }
  applyAccepts();
  return out;
}

// ------------------------------------------------------------ what is behind

std::vector<Viewport::Behind> Viewport::behindAt(double x, double y) {
  using A = cmd::Accepts;
  std::vector<Behind> out;
  if (!myGlReady) return out;
  const bool any = myAccepts == A::Any;
  const bool faces = any || cmd::has(myAccepts, A::Face) || cmd::has(myAccepts, A::PlanarFace);
  const bool flatOnly = !any && cmd::has(myAccepts, A::PlanarFace) && !cmd::has(myAccepts, A::Face);
  const bool edges = any || cmd::has(myAccepts, A::Edge);
  const bool verts = any || cmd::has(myAccepts, A::Vertex);
  const bool bodies = any || cmd::has(myAccepts, A::Body);
  auto add = [&](const fc::ElementKey& k) {
    for (const Behind& b : out) if (b.key == k) return;
    out.push_back({k, QString(), false});
  };
  // Sketch regions under the cursor, the smallest (a hole, a letter) first.
  if (cmd::has(myAccepts, A::Profile))
    for (const auto& k : myPainter.profilesAt(QPointF(x, y)))
      if (!refs::isText(k) || cmd::has(myAccepts, A::Text)) add(k);
  if (!myAis.IsNull() && (faces || edges || verts || bodies)) {
    // Every kind the filter takes, active for a moment: the selector then
    // reports all of them, whatever hides what, nearest first.
    if (faces || bodies) myCtx->Activate(myAis, 4);
    if (edges) myCtx->Activate(myAis, 2);
    if (verts) myCtx->Activate(myAis, 1);
    myCtx->MoveTo(int(std::lround(x * dpr())), int(std::lround(y * dpr())), myView, Standard_False);
    const int n = myCtx->MainSelector()->NbPicked();
    for (int i = 1; i <= n; ++i) {
      Handle(StdSelect_BRepOwner) b = Handle(StdSelect_BRepOwner)::DownCast(myCtx->MainSelector()->Picked(i));
      if (b.IsNull() || !b->HasShape() || b->Selectable() != myAis) continue;
      const TopoDS_Shape s = b->Shape();
      fc::ElementKey k;
      if (!shownBody().keyOf(asModelled(s), k)) continue;
      bool cell = false;
      if (s.ShapeType() == TopAbs_FACE) {
        cell = faces;
        if (cell && flatOnly) {
          try { cell = BRepAdaptor_Surface(TopoDS::Face(s)).GetType() == GeomAbs_Plane; }
          catch (const Standard_Failure&) { cell = false; }
        }
      } else if (s.ShapeType() == TopAbs_EDGE) cell = edges;
      else if (s.ShapeType() == TopAbs_VERTEX) cell = verts;
      if (cell) add(k);
      fc::ElementKey body;
      if (bodies && bodyOf(k, body)) add(body);
    }
    applyAccepts();
  }
  // What a plain click takes comes first; everything after it is what that
  // click cannot reach.
  fc::ElementKey front;
  const bool hit = pickAt(x, y, front);
  if (hit) {
    auto it = std::find_if(out.begin(), out.end(), [&](const Behind& b) { return b.key == front; });
    if (it == out.end()) out.insert(out.begin(), {front, QString(), false});
    else std::rotate(out.begin(), it, it + 1);
  }
  for (std::size_t i = 0; i < out.size(); ++i) {
    // Everything but what a click takes is out of a click's reach.
    out[i].hidden = !hit || i > 0;
    out[i].text = describe(out[i].key);
  }
  return out;
}

bool Viewport::behindListOpen() const { return myBehindMenu && myBehindMenu->isVisible(); }

void Viewport::closeBehindList() {
  if (behindListOpen()) myBehindMenu->hide();     // puts the hover back (aboutToHide)
  else if (myPeekRow >= 0) peekBehind(-1);
}

bool Viewport::openBehindList(const QPointF& pos) {
  closeBehindList();
  myBehind = behindAt(pos.x(), pos.y());
  // Nothing here, or only what a plain click takes anyway: there is nothing
  // to choose. (One thing that a click cannot take -- the flat face behind a
  // curved one, for a command that wants a flat face -- is worth the list.)
  if (myBehind.empty() || (myBehind.size() == 1 && !myBehind[0].hidden)) { myBehind.clear(); return false; }
  if (!myBehindMenu) {
    myBehindMenu = new QMenu(this);
    connect(myBehindMenu, &QMenu::aboutToHide, this, [this] { peekBehind(-1); });
  }
  myBehindMenu->clear();
  QAction* title = myBehindMenu->addAction("Pick from what is here");
  title->setEnabled(false);
  myBehindMenu->addSeparator();
  for (int i = 0; i < int(myBehind.size()); ++i) {
    const Behind& b = myBehind[std::size_t(i)];
    // A face or an edge is in front or behind; a body or a whole text is
    // neither, it is what the thing under the cursor belongs to.
    const QString where = !refs::isCell(b.key) && !refs::isProfile(b.key) ? QString()
                        : b.hidden ? QString("\tbehind") : QString("\tin front");
    QAction* a = myBehindMenu->addAction(b.text + where);
    connect(a, &QAction::hovered, this, [this, i] { peekBehind(i); });
    connect(a, &QAction::triggered, this, [this, i] { chooseBehind(i, QGuiApplication::keyboardModifiers()); });
  }
  // Not exec(): the list is there to be looked through, with the model
  // answering each row, and nothing waits on it.
  myBehindMenu->popup(mapToGlobal(pos.toPoint()) + QPoint(12, 8));
  return true;
}

void Viewport::peekBehind(int row) {
  if (row < 0 || row >= int(myBehind.size())) {
    if (myPeekRow < 0) return;
    myPeekRow = -1;
    myHasHover = false;
    myHoverBehind = false;
    emit hoverChanged(QString());
  } else {
    if (row == myPeekRow) return;
    myPeekRow = row;
    const Behind& b = myBehind[std::size_t(row)];
    myHasHover = true;
    myHoverKey = b.key;
    myHoverBehind = true;                         // lit through the part, wherever it is
    emit hoverChanged(b.text + (b.hidden ? QString(" (behind)") : QString()));
  }
  refreshMarks();
  update();
}

void Viewport::chooseBehind(int row, Qt::KeyboardModifiers mods) {
  if (row < 0 || row >= int(myBehind.size())) return;
  const Behind b = myBehind[std::size_t(row)];
  closeBehindList();
  if (b.hidden && refs::isCell(b.key) &&
      std::find(myThroughKeys.begin(), myThroughKeys.end(), b.key) == myThroughKeys.end())
    myThroughKeys.push_back(b.key);
  if (myPickHandler) {
    // A command is collecting picks: this is one, like a click on it.
    myPickHandler(true, b.key, mods);
    return;
  }
  const bool add = mods & Qt::ShiftModifier, toggle = mods & Qt::ControlModifier;
  std::vector<fc::ElementKey> next = (add || toggle) ? mySelKeys : std::vector<fc::ElementKey>{};
  auto it = std::find(next.begin(), next.end(), b.key);
  if (it != next.end()) { if (toggle) next.erase(it); }
  else next.push_back(b.key);
  setSelection(next);
}

bool Viewport::pickAt(double x, double y, fc::ElementKey& out) {
  using A = cmd::Accepts;
  TopoDS_Shape shape;
  fc::ElementKey cellKey;
  bool cell = detect(x, y, cellKey, shape);
  const bool wantsCell = cmd::has(myAccepts, A::Face) || cmd::has(myAccepts, A::PlanarFace) ||
                         cmd::has(myAccepts, A::Edge) || cmd::has(myAccepts, A::Vertex) ||
                         cmd::has(myAccepts, A::Body) || cmd::has(myAccepts, A::MeshGroup);
  const QPointF pos(x, y);
  // A mesh under the cursor is taken whole, or by face group, and only by
  // what asks for one: it has no faces or edges of the model to offer, and
  // to anything else it is not there (a plane behind it can be picked).
  const bool onMesh = cell && !refs::isCell(cellKey);
  if (onMesh && !refs::isMeshGroup(cellKey) && !cmd::has(myAccepts, A::Body)) cell = false;
  // A profile and a face both under the cursor: whichever is NEARER wins. A
  // sketch drawn on a face is level with it and wins, which is how you pick
  // the circle you just drew on the top of a part; a sketch behind the part
  // loses to the face in front of it.
  if ((cmd::has(myAccepts, A::FormVertex) || cmd::has(myAccepts, A::FormEdge)) && myAccepts != A::Any) {
    fc::ElementKey c;
    if (myPainter.formElementAt(pos, cmd::has(myAccepts, A::FormVertex), cmd::has(myAccepts, A::FormEdge), c)) { out = c; return true; }
  }
  if (cmd::has(myAccepts, A::FormFace) && myAccepts != A::Any && cell) {
    // The smooth surface stands for the cage face it came from.
    const fc::Feature* f = myDoc.feature(cellKey.feature);
    if (f && f->kind == fc::FeatureKind::Form && cellKey.kind == fc::Kind::Face) {
      out = refs::formFace(cellKey.feature, int(cellKey.seed / 64));
      return true;
    }
  }
  if (cmd::has(myAccepts, A::SketchCurve) && myAccepts != A::Any) {
    fc::ElementKey c;
    if (myPainter.curveAt(pos, c)) { out = c; return true; }
  }
  if (cmd::has(myAccepts, A::Profile)) {
    fc::ElementKey prof;
    if (myPainter.profileAt(pos, prof)) {
      bool profileInFront = !(cell && wantsCell);
      if (!profileInFront && shape.ShapeType() == TopAbs_FACE) {
        gp_Pnt eye; gp_Dir rd;
        const gp_Pln pl = myDoc.sketchPlane(prof.feature);
        if (rayAt(x, y, eye, rd)) {
          const gp_Vec n(pl.Axis().Direction()), r(rd);
          const double den = n.Dot(r);
          if (std::fabs(den) > 1e-12) {
            const double tProf = n.Dot(gp_Vec(eye, pl.Location())) / den;
            const double tFace = gp_Vec(eye, myDetectPoint).Dot(r);
            const double tol = std::max(pixelSize() * 2.0, 1e-6);
            profileInFront = tProf <= tFace + tol;
          }
        }
      }
      if (profileInFront) { out = prof; return true; }
    }
  }
  if (!myCmdPlanes.empty()) {
    // A plane in front of the model (or with nothing else there) is the pick.
    if (myAis.IsNull()) myCtx->MoveTo(int(std::lround(x * dpr())), int(std::lround(y * dpr())), myView, Standard_False);
    const int n = myCtx->MainSelector()->NbPicked();
    for (int i = 1; i <= n; ++i) {
      Handle(SelectMgr_EntityOwner) own = myCtx->MainSelector()->Picked(i);
      if (own.IsNull()) continue;
      if (own->Selectable() == myAis && cell && wantsCell) break;
      for (std::size_t j = 0; j < myCmdPlanes.size(); ++j)
        if (own->Selectable() == myCmdPlanes[j]) { out = myCmdPlaneKeys[j]; return true; }
    }
  }
  if (cell && onMesh) { out = cellKey; return true; }
  if (cell && wantsCell) {
    // A command that takes BODIES gets the body the cursor is on, not the face.
    if (cmd::has(myAccepts, A::Body) && !cmd::has(myAccepts, A::Face) &&
        !cmd::has(myAccepts, A::PlanarFace) && !cmd::has(myAccepts, A::Edge) &&
        bodyOf(cellKey, out))
      return true;
    out = cellKey;
    return true;
  }
  if (cmd::has(myAccepts, A::Sketch)) {
    fc::FeatureId sk = 0;
    if (myPainter.sketchAt(pos, sk)) { out = refs::sketch(sk); return true; }
  }
  return false;
}

std::vector<fc::ElementKey> Viewport::keysInBox(const QRectF& box, bool crossing) const {
  using A = cmd::Accepts;
  std::vector<fc::ElementKey> out;
  const fc::Body& body = shownBody();
  if (body.isNull()) return out;
  // What the box collects: a command's own kind, else the filter's.
  enum { Faces, Edges, Vertices, Bodies } want = Faces;
  const bool any = myAccepts == A::Any;
  if (!any && cmd::has(myAccepts, A::Edge)) want = Edges;
  else if (!any && !cmd::has(myAccepts, A::Face) && !cmd::has(myAccepts, A::PlanarFace) && cmd::has(myAccepts, A::Vertex)) want = Vertices;
  else if (!any && !cmd::has(myAccepts, A::Face) && !cmd::has(myAccepts, A::PlanarFace) && cmd::has(myAccepts, A::Body)) want = Bodies;
  else if (!any && !cmd::has(myAccepts, A::Face) && !cmd::has(myAccepts, A::PlanarFace)) return out;

  auto segHitsBox = [&](const QPointF& a, const QPointF& b) {
    if (box.contains(a) || box.contains(b)) return true;
    const QPointF c[4] = {box.topLeft(), box.topRight(), box.bottomRight(), box.bottomLeft()};
    auto cross = [](const QPointF& o, const QPointF& p, const QPointF& q) {
      return (p.x() - o.x()) * (q.y() - o.y()) - (p.y() - o.y()) * (q.x() - o.x());
    };
    for (int i = 0; i < 4; ++i) {
      const QPointF& p = c[i];
      const QPointF& q = c[(i + 1) % 4];
      const double d1 = cross(a, b, p), d2 = cross(a, b, q), d3 = cross(p, q, a), d4 = cross(p, q, b);
      if (((d1 > 0) != (d2 > 0)) && ((d3 > 0) != (d4 > 0))) return true;
    }
    return false;
  };
  auto inTriangle = [](const QPointF& p, const QPointF& a, const QPointF& b, const QPointF& c) {
    auto s = [](const QPointF& u, const QPointF& v, const QPointF& w) {
      return (v.x() - u.x()) * (w.y() - u.y()) - (v.y() - u.y()) * (w.x() - u.x());
    };
    const double d1 = s(a, b, p), d2 = s(b, c, p), d3 = s(c, a, p);
    return !(((d1 < 0) || (d2 < 0) || (d3 < 0)) && ((d1 > 0) || (d2 > 0) || (d3 > 0)));
  };
  // How a face meets the box: 0 not at all, 1 touching, 2 wholly inside.
  auto faceIn = [&](const TopoDS_Face& f) {
    TopLoc_Location loc;
    Handle(Poly_Triangulation) tri = BRep_Tool::Triangulation(f, loc);
    if (tri.IsNull()) return 0;
    const gp_Trsf t = loc.Transformation();
    std::vector<QPointF> pts;
    for (int i = 1; i <= tri->NbNodes(); ++i) pts.push_back(toScreen(tri->Node(i).Transformed(t)));
    bool all = true, some = false;
    for (const auto& q : pts) { if (box.contains(q)) some = true; else all = false; }
    if (all && !pts.empty()) return 2;
    if (some) return 1;
    for (int i = 1; i <= tri->NbTriangles(); ++i) {
      int a, b, c;
      tri->Triangle(i).Get(a, b, c);
      const QPointF& pa = pts[std::size_t(a - 1)];
      const QPointF& pb = pts[std::size_t(b - 1)];
      const QPointF& pc = pts[std::size_t(c - 1)];
      if (segHitsBox(pa, pb) || segHitsBox(pb, pc) || segHitsBox(pc, pa) || inTriangle(box.center(), pa, pb, pc)) return 1;
    }
    return 0;
  };
  auto edgeIn = [&](const TopoDS_Edge& e) {
    try {
      BRepAdaptor_Curve c(e);
      const int n = c.GetType() == GeomAbs_Line ? 1 : 32;
      bool all = true, some = false;
      QPointF prev = toScreen(c.Value(c.FirstParameter()));
      if (box.contains(prev)) some = true; else all = false;
      for (int i = 1; i <= n; ++i) {
        const QPointF cur = toScreen(c.Value(c.FirstParameter() + (c.LastParameter() - c.FirstParameter()) * i / n));
        if (box.contains(cur)) some = true; else all = false;
        if (!some && segHitsBox(prev, cur)) some = true;
        prev = cur;
      }
      return all ? 2 : some ? 1 : 0;
    } catch (const Standard_Failure&) { return 0; }
  };
  auto keep = [&](int how) { return crossing ? how > 0 : how == 2; };
  auto visible = [&](const TopoDS_Shape& s) {
    for (const auto& b : myDoc.bodies()) {
      if (bodyVisible(b.id)) continue;
      for (TopExp_Explorer x(b.shape, s.ShapeType()); x.More(); x.Next())
        if (x.Current().IsSame(s)) return false;
    }
    return true;
  };
  if (want == Bodies) {
    for (const auto& b : myDoc.bodies()) {
      if (!bodyVisible(b.id)) continue;
      bool all = true, some = false;
      for (TopExp_Explorer x(b.shape, TopAbs_FACE); x.More(); x.Next()) {
        const int how = faceIn(TopoDS::Face(asShown(x.Current())));
        if (how != 2) all = false;
        if (how > 0) some = true;
      }
      if (crossing ? some : (all && some)) out.push_back(refs::body(b.id));
    }
    return out;
  }
  const TopAbs_ShapeEnum kind = want == Faces ? TopAbs_FACE : want == Edges ? TopAbs_EDGE : TopAbs_VERTEX;
  TopTools_IndexedMapOfShape cells;
  TopExp::MapShapes(body.shape(), kind, cells);
  for (int i = 1; i <= cells.Extent(); ++i) {
    const TopoDS_Shape& s = cells(i);
    if (!visible(s)) continue;
    int how = 0;
    const TopoDS_Shape on = asShown(s);        // where it is on screen: a moved part's own place
    if (kind == TopAbs_FACE) how = faceIn(TopoDS::Face(on));
    else if (kind == TopAbs_EDGE) how = edgeIn(TopoDS::Edge(on));
    else how = box.contains(toScreen(BRep_Tool::Pnt(TopoDS::Vertex(on)))) ? 2 : 0;
    if (!keep(how)) continue;
    fc::ElementKey k;
    if (body.keyOf(s, k)) out.push_back(k);
  }
  return out;
}

bool Viewport::isSelected(const fc::ElementKey& k) const {
  return std::find(mySelKeys.begin(), mySelKeys.end(), k) != mySelKeys.end();
}

void Viewport::clearSelection() {
  const bool had = !mySelKeys.empty();
  mySelKeys.clear();
  refreshMarks();
  if (had) emit selectionChanged();
}

bool Viewport::selectKey(const fc::ElementKey& k) {
  if (isSelected(k)) return true;
  if (refs::isCell(k)) {
    const fc::Resolved r = shownBody().resolve(k);
    if (r.conf == fc::Confidence::Lost || r.shapes.empty()) return false;
  }
  mySelKeys.push_back(k);
  refreshMarks();
  emit selectionChanged();
  return true;
}

void Viewport::setSelection(const std::vector<fc::ElementKey>& keys) {
  const bool blocked = blockSignals(true);
  mySelKeys.clear();
  for (const auto& k : keys) selectKey(k);
  blockSignals(blocked);
  forgetUnselectedThrough();
  refreshMarks();
  emit selectionChanged();
}

bool Viewport::selectionShape(TopoDS_Shape& out) const {
  for (auto it = mySelKeys.rbegin(); it != mySelKeys.rend(); ++it) {
    if (!refs::isCell(*it)) continue;
    const fc::Resolved r = shownBody().resolve(*it);
    if (r.conf == fc::Confidence::Lost || r.shapes.empty()) continue;
    out = r.one();
    return true;
  }
  return false;
}

bool Viewport::shapeOf(const fc::ElementKey& k, TopoDS_Shape& out) const {
  if (!refs::isCell(k)) return false;
  const fc::Resolved r = shownBody().resolve(k);
  if (r.conf == fc::Confidence::Lost || r.shapes.empty()) return false;
  out = r.one();
  return true;
}

std::vector<TopoDS_Shape> Viewport::selectedShapes() const {
  std::vector<TopoDS_Shape> out;
  for (const auto& k : mySelKeys) {
    if (!refs::isCell(k)) continue;
    const fc::Resolved r = shownBody().resolve(k);
    if (r.conf != fc::Confidence::Lost && !r.shapes.empty()) out.push_back(r.one());
  }
  return out;
}

bool Viewport::screenPointOf(const fc::ElementKey& k, QPointF& out) const {
  if (!refs::isCell(k)) return myPainter.profileCentre(k, out);
  const fc::Resolved r = shownBody().resolve(k);
  if (r.conf == fc::Confidence::Lost || r.shapes.empty()) return false;
  const TopoDS_Shape s = asShown(r.one());     // where it is on screen
  try {
    if (s.ShapeType() == TopAbs_FACE) {
      // A point ON the face: the middle of its parameter box, nudged inward
      // until it is genuinely inside the trimmed region.
      const TopoDS_Face f = TopoDS::Face(s);
      Standard_Real u1, u2, v1, v2;
      BRepTools::UVBounds(f, u1, u2, v1, v2);
      BRepAdaptor_Surface su(f);
      out = toScreen(su.Value(0.5 * (u1 + u2), 0.5 * (v1 + v2)));
      return true;
    }
    if (s.ShapeType() == TopAbs_EDGE) {
      BRepAdaptor_Curve c(TopoDS::Edge(s));
      out = toScreen(c.Value(0.5 * (c.FirstParameter() + c.LastParameter())));
      return true;
    }
    if (s.ShapeType() == TopAbs_VERTEX) {
      out = toScreen(BRep_Tool::Pnt(TopoDS::Vertex(s)));
      return true;
    }
  } catch (const Standard_Failure&) {}
  return false;
}

// ----------------------------------------------------------------- sketches

void Viewport::setSketchSession(SketchSession* s) { mySketch = s; }

bool Viewport::sketchVisible(fc::FeatureId id) const {
  if (std::find(myHiddenSketches.begin(), myHiddenSketches.end(), id) != myHiddenSketches.end())
    return false;
  return true;
}

void Viewport::setSketchVisible(fc::FeatureId id, bool on) {
  auto it = std::find(myHiddenSketches.begin(), myHiddenSketches.end(), id);
  if (on && it != myHiddenSketches.end()) myHiddenSketches.erase(it);
  if (!on && it == myHiddenSketches.end()) myHiddenSketches.push_back(id);
  update();
}

bool Viewport::sketchPress(QMouseEvent* e) {
  if (!mySketch || !mySketch->active() || e->button() != Qt::LeftButton) return false;
  const QPointF pos = e->position();
  double u = 0, v = 0;
  if (!screenToPlane(pos.x(), pos.y(), mySketch->plane(), u, v)) return true;
  const bool ctrl = e->modifiers() & Qt::ControlModifier;
  const bool shift = e->modifiers() & Qt::ShiftModifier;

  // A dimension's box takes the click before the geometry does.
  fc::sketch::ConstraintId dim = 0;
  if (myPainter.dimensionAt(pos, dim)) {
    // While a value is being typed, clicking a dimension REFERS to it.
    if (mySketch->clickDimension(dim)) { update(); return true; }
    if (mySketch->tool() == SketchTool::Select || mySketch->tool() == SketchTool::Dimension) {
      mySketch->selectConstraint(dim);
      myDrag = Drag::SketchDim;
      myDragDim = dim;
      update();
      return true;
    }
  }
  mySketch->pointerPressed(u, v, ctrl, shift);
  update();
  return true;
}

bool Viewport::sketchMove(QMouseEvent* e) {
  if (!mySketch || !mySketch->active()) return false;
  const QPointF pos = e->position();
  double u = 0, v = 0;
  if (!screenToPlane(pos.x(), pos.y(), mySketch->plane(), u, v)) return true;

  if (myDrag == Drag::SketchDim && (e->buttons() & Qt::LeftButton)) {
    if (myMoved) mySketch->moveDimensionLabel(myDragDim, u, v);
    update();
    return true;
  }
  fc::sketch::ConstraintId dim = 0;
  mySketch->setHoveredDimension(myPainter.dimensionAt(pos, dim) ? dim : 0);
  mySketch->setHoverAt(u, v);
  mySketch->pointerMoved(u, v, (e->modifiers() & Qt::ControlModifier) != 0);
  refreshCursor();
  update();
  return true;
}

bool Viewport::sketchRelease(QMouseEvent* e) {
  if (!mySketch || !mySketch->active() || e->button() != Qt::LeftButton) return false;
  if (myDrag == Drag::SketchDim) { myDrag = Drag::None; update(); return true; }
  const QPointF pos = e->position();
  double u = 0, v = 0;
  if (!screenToPlane(pos.x(), pos.y(), mySketch->plane(), u, v)) return true;
  mySketch->pointerReleased(u, v, (e->modifiers() & Qt::ControlModifier) != 0);
  update();
  return true;
}

// ------------------------------------------------------------------- input

void Viewport::setBuilding(bool on) {
  if (myBuilding == on) return;
  myBuilding = on;
  if (on) myHold->stop();
  // The sketches are left out of a frame drawn meanwhile: one with them in
  // it again as soon as there may be.
  else update();
}

void Viewport::mousePressEvent(QMouseEvent* e) {
  if (myBuilding) {
    // The design is being rebuilt: the camera's buttons, and nothing else.
    // (A drag of something on the model that was under way when the rebuild
    // began is left as it stands: its release comes when the rebuild is over.)
    if (e->button() != Qt::MiddleButton && e->button() != Qt::RightButton) return;
    if (myDrag == Drag::Handle || myDrag == Drag::Box || myDrag == Drag::SketchDim) return;
    myPress = myLast = e->position();
    myPressButton = e->button();
    myMoved = false;
    myHeld = false;
    if (e->button() == Qt::RightButton) { myDrag = Drag::MaybeClick; return; }
    const bool shift = e->modifiers() & Qt::ShiftModifier, ctrl = e->modifiers() & Qt::ControlModifier;
    switch (myNav) {
      case 1:  myDrag = ctrl ? Drag::Pan : shift ? Drag::Zoom : Drag::Orbit; break;
      case 2:  myDrag = shift ? Drag::Pan : ctrl ? Drag::Zoom : Drag::Orbit; break;
      default: myDrag = shift ? Drag::Orbit : Drag::Pan; break;
    }
    if (myDrag == Drag::Orbit)
      myView->StartRotation(int(e->position().x() * dpr()), int(e->position().y() * dpr()));
    if (myDrag != Drag::Zoom) setCursor(Qt::ClosedHandCursor);
    return;
  }
  setFocus();
  myPress = myLast = e->position();
  myPressButton = e->button();
  myMoved = false;
  myHeld = false;
  myHold->stop();
  closeBehindList();

  // Navigation is the same in every mode. Middle pans, Shift+middle orbits,
  // and a right DRAG orbits too, for anyone without a middle button.
  if (e->button() == Qt::MiddleButton) {
    // The middle button by preset: Fusion pans and orbits with Shift;
    // SolidWorks orbits, pans with Ctrl and zooms with Shift; Blender orbits,
    // pans with Shift and zooms with Ctrl.
    const bool shift = e->modifiers() & Qt::ShiftModifier, ctrl = e->modifiers() & Qt::ControlModifier;
    switch (myNav) {
      case 1:  myDrag = ctrl ? Drag::Pan : shift ? Drag::Zoom : Drag::Orbit; break;
      case 2:  myDrag = shift ? Drag::Pan : ctrl ? Drag::Zoom : Drag::Orbit; break;
      default: myDrag = shift ? Drag::Orbit : Drag::Pan; break;
    }
    if (myDrag == Drag::Orbit)
      myView->StartRotation(int(e->position().x() * dpr()), int(e->position().y() * dpr()));
    refreshCursor();
    return;
  }
  if (e->button() == Qt::RightButton) { myDrag = Drag::MaybeClick; return; }
  if (e->button() != Qt::LeftButton) return;

  ping(e->position());

  // The arrows round the cube, then the cube itself, answer first in every
  // mode: they are on top of everything.
  if (const int arrow = cubeArrowAt(e->position())) {
    turnView(arrow);
    myDrag = Drag::None;
    myHeld = true;          // the press was the cube's: its release picks nothing behind it
    return;
  }
  if (cubeAt(e->position().x(), e->position().y())) {
    Handle(AIS_ViewCubeOwner) own = Handle(AIS_ViewCubeOwner)::DownCast(myCtx->DetectedOwner());
    if (!own.IsNull()) {
      myCube->HandleClick(own);
      if (!myAnim->isActive()) myAnim->start();
    }
    myDrag = Drag::None;
    myHeld = true;          // as for the arrows: no pick through the cube
    return;
  }

  // A command's handle takes the press before the model does: it is drawn on
  // top, and grabbing it is the whole point of it being there.
  if (const int h = handleAt(e->position()); h >= 0) {
    myDrag = Drag::Handle;
    myHandleDrag = h;
    myHandleStart = myHandles[std::size_t(h)].value;
    const cmd::Frame& f = myHandles[std::size_t(h)].frame;
    if (myHandles[std::size_t(h)].type == cmd::Manipulator::Type::Linear) {
      if (!axisParam(e->position(), f, myHandleGrab)) myHandleGrab = 0;
    } else {
      double a = 0;
      angleAt(e->position(), f, a);
      myHandleGrab = a;
      myHandleLastAngle = a;
    }
    setCursor(Qt::ClosedHandCursor);
    return;
  }

  if (!myPlanePick && sketchPress(e)) return;
  myDrag = Drag::MaybeClick;
  // Held still, the press asks what else is here (see myHold).
  if (!myPlanePick && !(mySketch && mySketch->active())) myHold->start();
}

void Viewport::mouseMoveEvent(QMouseEvent* e) {
  const QPointF pos = e->position();
  if (myBuilding) {
    // The design is being rebuilt: the camera follows the cursor, and that
    // is all -- nothing under the cursor is looked up or lit.
    const bool cameraDrag = myDrag == Drag::Orbit || myDrag == Drag::Pan || myDrag == Drag::Zoom;
    const bool rightHeld = myDrag == Drag::MaybeClick && myPressButton == Qt::RightButton;
    if (!cameraDrag && !rightHeld) return;
    if (!myMoved && (pos - myPress).manhattanLength() > kClickSlop) myMoved = true;
    if (myDrag == Drag::Orbit) {
      myView->Rotation(int(pos.x() * dpr()), int(pos.y() * dpr()));
      myView->Invalidate();
      update();
    } else if (myDrag == Drag::Zoom) {
      const double dy = myLast.y() - pos.y();
      myLast = pos;
      if (std::fabs(dy) > 0) zoomAt(myPress, (myInvertZoom ? -dy : dy) * 8);
    } else if (myDrag == Drag::Pan) {
      myView->Pan(int((pos.x() - myLast.x()) * dpr()), int((myLast.y() - pos.y()) * dpr()));
      myLast = pos;
      myView->Invalidate();
      update();
    } else if (myMoved) {
      myDrag = Drag::Orbit;                       // the right button moved: an orbit
      myView->StartRotation(int(myPress.x() * dpr()), int(myPress.y() * dpr()));
      setCursor(Qt::ClosedHandCursor);
    }
    return;
  }
  if (!myMoved && (pos - myPress).manhattanLength() > kClickSlop) myMoved = true;
  if (myMoved) myHold->stop();                  // a drag, not a hold
  if (const int arrow = cubeArrowAt(pos); arrow != myCubeArrowHover) { myCubeArrowHover = arrow; update(); }

  if (myDrag == Drag::Orbit) {
    myView->Rotation(int(pos.x() * dpr()), int(pos.y() * dpr()));
    myView->Invalidate();
    update();
    return;
  }
  if (myDrag == Drag::Zoom) {
    const double dy = myLast.y() - pos.y();
    myLast = pos;
    if (std::fabs(dy) > 0) zoomAt(myPress, (myInvertZoom ? -dy : dy) * 8);
    return;
  }
  if (myDrag == Drag::Pan) {
    myView->Pan(int((pos.x() - myLast.x()) * dpr()), int((myLast.y() - pos.y()) * dpr()));
    myLast = pos;
    myView->Invalidate();
    update();
    return;
  }
  if (myDrag == Drag::Box) {
    myLast = pos;
    update();
    return;
  }
  if (myDrag == Drag::Part) {
    // A part being dragged along what its fit allows (ViewportParts.cpp).
    if (myPartMove) myPartMove(pos);
    return;
  }
  if (myDrag == Drag::MaybeClick && myPressButton == Qt::LeftButton && myMoved && !myPlanePick &&
      !(mySketch && mySketch->active()) && partDragBegins(pos)) {
    myDrag = Drag::Part;
    setCursor(Qt::ClosedHandCursor);
    return;
  }
  if (myDrag == Drag::MaybeClick && myPressButton == Qt::LeftButton && myMoved && !myPlanePick &&
      !(mySketch && mySketch->active())) {
    // A left drag (off any handle, outside a sketch): a selection box.
    myDrag = Drag::Box;
    myLast = pos;
    update();
    return;
  }
  if (myDrag == Drag::MaybeClick && myPressButton == Qt::RightButton && myMoved) {
    // The right button moved: this is an orbit, not a request for a menu.
    myDrag = Drag::Orbit;
    myView->StartRotation(int(myPress.x() * dpr()), int(myPress.y() * dpr()));
    refreshCursor();
    return;
  }

  if (myDrag == Drag::Handle && myHandleDrag >= 0 && myHandleDrag < int(myHandles.size())) {
    HandleSpec& h = myHandles[std::size_t(myHandleDrag)];
    double v = h.value;
    if (h.type == cmd::Manipulator::Type::Linear) {
      double t = 0;
      if (axisParam(pos, h.frame, t)) {
        v = myHandleStart + (t - myHandleGrab) / std::max(h.frame.scale, 1e-9);
        // Snap to the set increment, or to a round step that suits the zoom:
        // about six pixels.
        double step = myMoveStep;
        if (!(step > 0)) {
          const double raw = std::max(pixelSize() * 6.0, 1e-4);
          const double mag = std::pow(10.0, std::floor(std::log10(raw)));
          step = mag;
          for (double k : {1.0, 2.0, 5.0, 10.0}) { step = k * mag; if (step >= raw) break; }
        }
        v = std::round(v / step) * step;
      }
    } else {
      double a = 0;
      if (angleAt(pos, h.frame, a)) {
        // Unwrapped, so swinging past 180 degrees keeps going instead of
        // jumping back.
        double d = a - myHandleLastAngle;
        while (d > M_PI) d -= 2 * M_PI;
        while (d < -M_PI) d += 2 * M_PI;
        myHandleLastAngle += d;
        v = myHandleStart + (myHandleLastAngle - myHandleGrab);
        v = std::clamp(v, -2 * M_PI, 2 * M_PI);
        const double step = myAngleStep > 0 ? myAngleStep : M_PI / 180.0;
        v = std::round(v / step) * step;
      }
    }
    if (std::fabs(v - h.value) > 1e-12) {
      h.value = v;
      emit handleDragged(myHandleDrag, v, false);
    }
    update();
    return;
  }

  if (sketchMove(e)) return;

  // A handle under the cursor lights up, before anything else does.
  {
    const int h = handleAt(pos);
    if (h != myHandleHover) { myHandleHover = h; update(); }
    if (h >= 0) { setCursor(Qt::OpenHandCursor); return; }
  }

  // Hover: whatever a click would take, highlighted before the click.
  if (myPlanePick) {
    myCtx->MoveTo(int(pos.x() * dpr()), int(pos.y() * dpr()), myView, Standard_False);
    Handle(SelectMgr_EntityOwner) own = myCtx->DetectedOwner();
    bool usable = false;
    QString what;
    if (!own.IsNull()) {
      for (std::size_t i = 0; i < myOriginPlanes.size(); ++i)
        if (own->Selectable() == myOriginPlanes[i]) {
          usable = true;
          what = QString::fromStdString(myOriginDefs[i].label) + " plane";
        }
      if (!usable && !myAis.IsNull() && own->Selectable() == myAis) {
        Handle(StdSelect_BRepOwner) b = Handle(StdSelect_BRepOwner)::DownCast(own);
        SketchPlane tmp;
        if (!b.IsNull() && b->HasShape() && b->Shape().ShapeType() == TopAbs_FACE &&
            SketchPlane::fromFace(TopoDS::Face(b->Shape()), tmp)) {
          usable = true;
          what = "flat face";
        } else {
          what = "that face is curved - pick a flat one";
        }
      }
    }
    if (usable != myHasHover) { myHasHover = usable; refreshCursor(); }
    // The plane or face that a click would choose, lit up.
    for (auto& a : myOriginPlanes) a->SetTransparency(0.78f);
    for (std::size_t i = 0; i < myOriginPlanes.size(); ++i)
      if (!own.IsNull() && own->Selectable() == myOriginPlanes[i]) myOriginPlanes[i]->SetTransparency(0.45f);
    for (auto& a : myOriginPlanes) myCtx->Redisplay(a, Standard_False);
    // refreshMarks() takes down the marks it put up: the list is its only
    // record of them, so it is never emptied here.
    myHoverKey = fc::ElementKey{};
    if (usable && !own.IsNull() && !myAis.IsNull() && own->Selectable() == myAis) {
      fc::ElementKey fk;
      Handle(StdSelect_BRepOwner) b = Handle(StdSelect_BRepOwner)::DownCast(own);
      if (!b.IsNull() && shownBody().keyOf(b->Shape(), fk)) myHoverKey = fk;
    }
    refreshMarks();
    emit hoverChanged(what);
    update();
    return;
  }

  // While the list of what is behind is up, the list says what is lit.
  if (behindListOpen()) { update(); return; }
  fc::ElementKey k;
  const bool hit = pickAt(pos.x(), pos.y(), k);
  const bool behind = hit && myDetectBehind && refs::isCell(k);
  if (hit != myHasHover || (hit && !(k == myHoverKey)) || behind != myHoverBehind) {
    myHasHover = hit;
    myHoverKey = k;
    myHoverBehind = behind;
    QString what = hit ? describe(k) + (behind ? QString(" (behind)") : QString()) : QString();
    // On a letter, while a command can take the whole text: how.
    fc::ElementKey whole;
    if (hit && myPickHandler && refs::isProfile(k) && cmd::has(myAccepts, cmd::Accepts::Text) && myPainter.textOf(k, whole))
      what += " - double-click for the whole text";
    emit hoverChanged(what);
    refreshCursor();
    refreshMarks();
  }
  update();
}

void Viewport::mouseReleaseEvent(QMouseEvent* e) {
  if (myBuilding) {
    // The design is being rebuilt: a camera drag ends; a right button let go
    // without moving asks for no menu.
    const bool cameraDrag = myDrag == Drag::Orbit || myDrag == Drag::Pan || myDrag == Drag::Zoom;
    const bool rightHeld = myDrag == Drag::MaybeClick && myPressButton == Qt::RightButton;
    if (cameraDrag || rightHeld) { myDrag = Drag::None; setCursor(Qt::ArrowCursor); }
    return;
  }
  myHold->stop();
  if (myHeld && e->button() == Qt::LeftButton) {
    // The press that brought the list up: letting go picks nothing. The
    // list stays, to be chosen from.
    myHeld = false;
    myDrag = Drag::None;
    return;
  }
  const Drag was = myDrag;
  if (was == Drag::Handle) {
    myDrag = Drag::None;
    const int h = myHandleDrag;
    myHandleDrag = -1;
    if (h >= 0 && h < int(myHandles.size())) emit handleDragged(h, myHandles[std::size_t(h)].value, true);
    refreshCursor();
    update();
    return;
  }
  if (was == Drag::Part) {
    myDrag = Drag::None;
    if (myPartEnd) myPartEnd(e->position());
    refreshCursor();
    return;
  }
  if (was == Drag::Orbit || was == Drag::Pan) {
    myDrag = Drag::None;
    refreshCursor();
    return;
  }
  // A press that wandered a few pixels is a click, not a box: as a box it
  // took everything under those pixels, the far side of the part included.
  const bool slip = was == Drag::Box &&
                    std::max(std::fabs(e->position().x() - myPress.x()), std::fabs(e->position().y() - myPress.y())) < 8.0;
  if (slip) myMoved = false;
  if (was == Drag::Box && !slip) {
    myDrag = Drag::None;
    // Left to right encloses; right to left crosses.
    const QRectF box = QRectF(myPress, e->position()).normalized();
    const bool crossing = e->position().x() < myPress.x();
    const std::vector<fc::ElementKey> got = keysInBox(box, crossing);
    if (myPickHandler) {
      for (const auto& k : got) myPickHandler(true, k, Qt::ShiftModifier);
    } else {
      const bool keep = e->modifiers() & (Qt::ShiftModifier | Qt::ControlModifier);
      std::vector<fc::ElementKey> next = keep ? mySelKeys : std::vector<fc::ElementKey>{};
      for (const auto& k : got) if (std::find(next.begin(), next.end(), k) == next.end()) next.push_back(k);
      setSelection(next);
    }
    update();
    return;
  }
  if (e->button() == Qt::RightButton) {
    myDrag = Drag::None;
    if (!myMoved) emit contextRequested(e->globalPosition().toPoint());
    return;
  }
  if (sketchRelease(e)) { myDrag = Drag::None; return; }
  myDrag = Drag::None;
  if (e->button() != Qt::LeftButton || myMoved) return;

  const QPointF pos = e->position();

  // --- choosing a plane: the click picks the plane and nothing else --------
  if (myPlanePick) {
    myCtx->MoveTo(int(pos.x() * dpr()), int(pos.y() * dpr()), myView, Standard_False);
    Handle(SelectMgr_EntityOwner) own = myCtx->DetectedOwner();
    if (own.IsNull()) return;
    for (std::size_t i = 0; i < myOriginPlanes.size(); ++i) {
      if (own->Selectable() != myOriginPlanes[i]) continue;
      const SketchPlane chosen = myOriginDefs[i];
      endPlanePick();
      emit planeChosen(chosen, fc::ElementKey(), false);
      return;
    }
    fc::ElementKey k; TopoDS_Shape sh;
    if (!myAis.IsNull() && own->Selectable() == myAis) {
      Handle(StdSelect_BRepOwner) b = Handle(StdSelect_BRepOwner)::DownCast(own);
      if (!b.IsNull() && b->HasShape() && b->Shape().ShapeType() == TopAbs_FACE &&
          shownBody().keyOf(b->Shape(), k)) {
        SketchPlane p;
        if (SketchPlane::fromFace(TopoDS::Face(b->Shape()), p)) {
          endPlanePick();
          emit planeChosen(p, k, true);
        } else {
          emit hoverChanged("that face is curved - pick a flat face or an origin plane");
        }
      }
    }
    return;
  }

  // --- ordinary selection -------------------------------------------------
  // Shift adds, Ctrl toggles, a plain click replaces: the rule every other
  // application uses. A click on nothing clears, unless a set is being built.
  const bool add = e->modifiers() & Qt::ShiftModifier;
  const bool toggle = e->modifiers() & Qt::ControlModifier;
  fc::ElementKey k;
  if (myPickHandler) {
    // A command is collecting picks: the click is its, not the selection's.
    const bool hit = pickAt(pos.x(), pos.y(), k);
    // Taken from behind the part, it is marked through the part.
    if (hit && myDetectBehind && refs::isCell(k) &&
        std::find(myThroughKeys.begin(), myThroughKeys.end(), k) == myThroughKeys.end())
      myThroughKeys.push_back(k);
    myPickHandler(hit, k, e->modifiers());
    return;
  }
  if (!pickAt(pos.x(), pos.y(), k)) {
    if (!add && !toggle) clearSelection();
    return;
  }
  std::vector<fc::ElementKey> next = (add || toggle) ? mySelKeys : std::vector<fc::ElementKey>{};
  auto it = std::find(next.begin(), next.end(), k);
  if (it != next.end()) { if (toggle) next.erase(it); }
  else next.push_back(k);
  setSelection(next);
}

void Viewport::mouseDoubleClickEvent(QMouseEvent* e) {
  if (myBuilding) return;
  if (e->button() != Qt::LeftButton) return;
  const QPointF pos = e->position();
  if (mySketch && mySketch->active()) {
    fc::sketch::ConstraintId dim = 0;
    if (myPainter.dimensionAt(pos, dim)) { mySketch->editDimension(dim); update(); return; }
    double u = 0, v = 0;
    if (screenToPlane(pos.x(), pos.y(), mySketch->plane(), u, v))
      mySketch->pointerDoubleClicked(u, v);
    update();
    return;
  }
  if (myPickHandler) {
    // A command is collecting picks. A double click on a letter takes its
    // whole text: the first click of the two took the letter, which goes
    // back, and the text comes in whole. (And no double click opens a sketch
    // or a feature for editing in the middle of a command.)
    fc::ElementKey prof, whole;
    if (cmd::has(myAccepts, cmd::Accepts::Text) && pickAt(pos.x(), pos.y(), prof) && refs::isProfile(prof) &&
        myPainter.textOf(prof, whole)) {
      if (isSelected(prof)) myPickHandler(true, prof, e->modifiers());
      if (!isSelected(whole)) myPickHandler(true, whole, e->modifiers());
    }
    // The release that follows is not another click: the first click of the
    // two has done what a click does (it used to pick, and then unpick).
    myHeld = true;
    return;
  }
  // A finished sketch: open it. A face: edit the feature that made it.
  fc::FeatureId sk = 0;
  if (myPainter.sketchAt(pos, sk)) { emit sketchEditRequested(sk); return; }
  fc::ElementKey k; TopoDS_Shape s;
  if (detect(pos.x(), pos.y(), k, s) && myDoc.makerOf(k)) emit featureEditRequested(myDoc.makerOf(k));
}

void Viewport::wheelEvent(QWheelEvent* e) {
  if (!myGlReady) return;
  // Zoom about the cursor, so the thing being pointed at stays put.
  const QPointF pos = e->position();
  const int x = int(pos.x() * dpr()), y = int(pos.y() * dpr());
  (void)x; (void)y;
  const int steps = e->angleDelta().y();
  if (steps == 0) return;
  zoomAt(pos, myInvertZoom ? -steps : steps);
}

void Viewport::zoomAt(const QPointF& at, double steps) {
  const QPointF c = myZoomToCursor ? at : QPointF(width() / 2.0, height() / 2.0);
  myView->StartZoomAtPoint(int(c.x() * dpr()), int(c.y() * dpr()));
  myView->ZoomAtPoint(0, 0, int(steps * 0.12), 0);
  myView->Invalidate();
  if (mySketch && mySketch->active() && !myBuilding) mySketch->values().reposition();
  update();
}

void Viewport::keyPressEvent(QKeyEvent* e) {
  if (myBuilding) { e->accept(); return; }
  if (e->key() == Qt::Key_Escape && myPlanePick) {
    endPlanePick();
    emit planePickCancelled();
    return;
  }
  if (mySketch && mySketch->active()) {
    if (e->key() == Qt::Key_Delete || e->key() == Qt::Key_Backspace) {
      if (mySketch->deleteSelection()) { update(); return; }
    }
    if (e->key() == Qt::Key_Escape) { mySketch->escape(); refreshCursor(); update(); return; }
    if (e->key() == Qt::Key_Return || e->key() == Qt::Key_Enter) {
      mySketch->finishChain();
      update();
      return;
    }
    // A number typed while a size is on offer goes straight into it.
    const QString t = e->text();
    if (mySketch->values().isOpen() && t.size() == 1 &&
        (t[0].isDigit() || t[0] == '.' || t[0] == '-' || t[0] == '(') &&
        mySketch->values().beginTyping(t)) {
      update();
      return;
    }
    if (e->key() == Qt::Key_Tab && mySketch->values().isOpen()) { mySketch->values().pressTab(); return; }
  } else if (e->key() == Qt::Key_Escape) {
    clearSelection();
  }
  QOpenGLWidget::keyPressEvent(e);
}

void Viewport::leaveEvent(QEvent* e) {
  // The list of what is behind takes the cursor when it comes up, and what
  // it lights is still to be seen.
  if (myHasHover && !behindListOpen() && !myBuilding) {
    myHasHover = false;
    myHoverBehind = false;
    refreshMarks();
  }
  QOpenGLWidget::leaveEvent(e);
}

void Viewport::clickAt(double x, double y, Qt::KeyboardModifiers mods) {
  const QPointF local(x, y), global = mapToGlobal(local);
  QMouseEvent move(QEvent::MouseMove, local, global, Qt::NoButton, Qt::NoButton, mods);
  QApplication::sendEvent(this, &move);
  QMouseEvent press(QEvent::MouseButtonPress, local, global, Qt::LeftButton, Qt::LeftButton, mods);
  QApplication::sendEvent(this, &press);
  QMouseEvent release(QEvent::MouseButtonRelease, local, global, Qt::LeftButton, Qt::NoButton, mods);
  QApplication::sendEvent(this, &release);
}

// ------------------------------------------------------------ plane pick

void Viewport::beginPlanePick() {
  if (myPlanePick) return;
  myPlanePick = true;
  clearSelection();
  showPlacements();          // a sketch is made on the model where it was modelled

  // Sized to the model so they are visible without swamping it.
  double half = 50.0;
  if (!myDoc.body().isNull()) {
    Bnd_Box b;
    BRepBndLib::Add(myDoc.body().shape(), b);
    if (!b.IsVoid()) {
      Standard_Real xm, ym, zm, xM, yM, zM;
      b.Get(xm, ym, zm, xM, yM, zM);
      half = 0.75 * std::max({xM - xm, yM - ym, zM - zm, 20.0});
    }
  }
  myOriginDefs = {SketchPlane::XY(), SketchPlane::XZ(), SketchPlane::YZ()};
  // Construction planes are targets too -- that is what they are for.
  for (const auto& d : myDoc.datums()) {
    if (d.kind != fc::Datum::Kind::Plane) continue;
    SketchPlane p;
    p.origin = d.origin; p.normal = d.normal; p.xdir = d.xdir;
    p.label = d.name;
    myOriginDefs.push_back(p);
  }
  const QColor tint[3] = {QColor("#5b8def"), QColor("#58c27d"), QColor("#e0705f")};
  for (std::size_t i = 0; i < myOriginDefs.size(); ++i) {
    const SketchPlane& p = myOriginDefs[i];
    try {
      const gp_Pln pln(gp_Ax3(p.origin, p.normal, p.xdir));
      Handle(AIS_Shape) a = new AIS_Shape(BRepBuilderAPI_MakeFace(pln, -half, half, -half, half).Face());
      a->SetColor(occ(i < 3 ? tint[i] : QColor(theme::kConstruct)));
      a->SetTransparency(0.78f);
      myCtx->Display(a, AIS_Shaded, 4, Standard_False);
      myOriginPlanes.push_back(a);
    } catch (const Standard_Failure&) {}
  }
  // Only faces can be sketched on, so only faces answer the cursor.
  if (!myAis.IsNull()) {
    myCtx->Activate(myAis, 4);
    myCtx->Deactivate(myAis, 2);
    myCtx->Deactivate(myAis, 1);
  }
  myHasHover = false;
  refreshCursor();
  if (myGlReady) { myView->FitAll(0.2, Standard_False); myView->ZFitAll(); }
  myView->Invalidate();
  update();
}

int Viewport::displayedCount() const {
  AIS_ListOfInteractive shown;
  myCtx->DisplayedObjects(shown);
  return shown.Extent();
}

int Viewport::litFaceCount() const {
  int n = 0;
  for (const Handle(AIS_Shape)& m : myMarks)
    if (!m.IsNull())
      for (TopExp_Explorer f(m->Shape(), TopAbs_FACE); f.More(); f.Next()) ++n;
  return n;
}

// Read back from OCCT, which is the point of it: the theme says what the
// colours should be, this says what the scene was last handed. To the nearest
// of 255 a channel, so a colour reads back equal to the one that was given.
Viewport::SceneLook Viewport::sceneLook() const {
  auto qt = [](const Quantity_Color& c) {
    Standard_Real r, g, b;
    c.Values(r, g, b, Quantity_TOC_sRGB);
    return QColor(qRound(r * 255), qRound(g * 255), qRound(b * 255));
  };
  auto of = [&](const Handle(AIS_Shape)& a) { Quantity_Color c; a->Color(c); return qt(c); };
  SceneLook l;
  // The grid that is there, if there is one: asking must not make it.
  if (const Handle(Aspect_Grid) grid = myViewer->Grid(false); !grid.IsNull()) {
    Quantity_Color fine, tenth;
    grid->Colors(fine, tenth);
    l.grid = qt(fine);
    l.gridTenth = qt(tenth);
    l.gridDrawn = grid->IsDisplayed();
  }
  if (!myCube.IsNull()) {
    l.cube = qt(myCube->BoxColor());
    // Its picture, not the context's note of it: that is what would be back
    // on screen if something had drawn a switched-off cube again.
    l.cubeDrawn = myCtx->MainPrsMgr()->IsDisplayed(myCube, 0);
  }
  if (!myAis.IsNull()) l.body = of(myAis);
  if (!myGhost.IsNull()) l.ghost = of(myGhost);
  for (const auto& m : myMarks) if (!m.IsNull()) l.marks.push_back(of(m));
  for (const auto& p : myCmdPlanes) if (!p.IsNull()) l.offered.push_back(of(p));
  return l;
}

void Viewport::endPlanePick() {
  if (!myPlanePick) return;
  myPlanePick = false;
  for (auto& a : myOriginPlanes)
    if (!a.IsNull()) myCtx->Remove(a, Standard_False);
  myOriginPlanes.clear();
  myOriginDefs.clear();
  applyAccepts();
  myHasHover = false;
  refreshMarks();
  refreshCursor();
  myView->Invalidate();
  update();
  // No plane was chosen after all (a sketch that begins shows the model as
  // modelled by itself): the parts go back where the fits have them.
  if (!myDoc.placements(true).empty())
    QTimer::singleShot(0, this, [this] { if (!fc::Document::building()) showPlacements(); });
}

// ---------------------------------------------------------------- display

// The cursor is the clearest running commentary on what is armed and whether
// the thing under the pointer can be used.
void Viewport::refreshCursor() {
  if (myDrag == Drag::Orbit || myDrag == Drag::Pan) { setCursor(Qt::ClosedHandCursor); return; }
  if (myPlanePick) { setCursor(cursors::crosshair(myHasHover ? "add" : "forbidden")); return; }
  if (mySketch && mySketch->active()) {
    if (mySketch->dragging()) { setCursor(cursors::grabbing()); return; }
    const SketchTool t = mySketch->tool();
    if (isConstraintTool(t)) { setCursor(cursors::arrow("pick")); return; }
    if (t == SketchTool::Select) {
      fc::sketch::EntityId e = 0; int part = 0;
      const bool overPoint = mySketch->hoveredPoint(e, part);
      setCursor((overPoint || mySketch->hovered()) ? cursors::grab() : cursors::arrow());
      return;
    }
    if (t == SketchTool::Dimension) { setCursor(cursors::crosshair("Sketch Dimension")); return; }
    if (t == SketchTool::Trim)      { setCursor(cursors::crosshair("Trim")); return; }
    if (t == SketchTool::Extend)    { setCursor(cursors::crosshair("Extend")); return; }
    if (t == SketchTool::Offset)    { setCursor(cursors::crosshair("Offset")); return; }
    setCursor(cursors::crosshair(mySketch->toolPoints().empty() ? QString() : "add"));
    return;
  }
  setCursor(myHasHover ? cursors::arrow("pick") : cursors::arrow());
}

namespace {
// Where each arrow sits, from the cube's centre (which is 84 px in from the
// canvas's top right corner).
const QPointF kCubeArrow[7] = {{0, 0}, {-62, 0}, {62, 0}, {0, -62}, {0, 62}, {-50, -50}, {50, -50}};
}  // namespace

int Viewport::cubeArrowAt(const QPointF& p) const {
  if (!myCubeShown) return 0;
  const QPointF c(width() - 84, 84);
  for (int i = 1; i <= 6; ++i) {
    const QPointF d = p - (c + kCubeArrow[i]);
    if (std::hypot(d.x(), d.y()) <= 13) return i;
  }
  return 0;
}

void Viewport::paintCubeArrows(QPainter& p) {
  if (!myCubeShown) return;
  const QPointF c(width() - 84, 84);
  p.save();
  p.setRenderHint(QPainter::Antialiasing, true);
  for (int i = 1; i <= 6; ++i) {
    const QPointF at = c + kCubeArrow[i];
    const bool hot = i == myCubeArrowHover;
    const QColor ink(hot ? theme::kAccent : theme::kTextDim);
    if (hot) {
      p.setPen(Qt::NoPen);
      p.setBrush(QColor(theme::kActive));
      p.drawEllipse(at, 12, 12);
    }
    if (i <= 4) {
      // A triangle pointing away from the cube: the view turns that way.
      const QPointF d = kCubeArrow[i] / 62.0, n(-d.y(), d.x());
      QPolygonF t;
      t << at + d * 7 << at - d * 4 + n * 7 << at - d * 4 - n * 7;
      p.setPen(QPen(ink, 1.2, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
      p.setBrush(ink);
      p.drawPolygon(t);
    } else {
      // A curved arrow: roll the view about the line of sight.
      // The left one turns the picture anticlockwise, the right one
      // clockwise: an arc that runs that way, with its head at the end it
      // runs to, pointing along it.
      const bool anti = i == 5;
      const double r = 8, start = anti ? -40 : 220, span = anti ? 230 : -230;
      p.setPen(QPen(ink, 1.8, Qt::SolidLine, Qt::RoundCap));
      p.setBrush(Qt::NoBrush);
      p.drawArc(QRectF(at.x() - r, at.y() - r, 2 * r, 2 * r), int(start * 16), int(span * 16));
      const double e = (start + span) * M_PI / 180;
      const QPointF end(at.x() + r * std::cos(e), at.y() - r * std::sin(e));
      // Which way the arc is going where it ends (the screen's y runs down).
      const QPointF along = anti ? QPointF(-std::sin(e), -std::cos(e)) : QPointF(std::sin(e), std::cos(e));
      const QPointF across(-along.y(), along.x());
      QPolygonF h;
      h << end + along * 5 << end + across * 4 - along * 1.5 << end - across * 4 - along * 1.5;
      p.setPen(QPen(ink, 1, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
      p.setBrush(ink);
      p.drawPolygon(h);
    }
  }
  p.restore();
}

void Viewport::turnView(int arrow) {
  if (myView.IsNull() || arrow < 1 || arrow > 6) return;
  const double q = M_PI / 4;          // an eighth of a turn: two clicks is a side
  // Done on the camera itself, about what it is looking at, so that each
  // arrow means one thing whatever way the view is already turned:
  //   an arrow beside the cube moves the EYE that way round the model -- the
  //   right arrow brings the model's right side into view, the up arrow its
  //   top;
  //   a curved arrow turns the picture the way the arrow curves.
  Handle(Graphic3d_Camera) cam = myView->Camera();
  if (cam.IsNull()) return;
  const gp_Pnt centre = cam->Center();
  const gp_Dir up = cam->Up();
  const gp_Dir toEye = cam->Direction().Reversed();
  const gp_Dir right = up.Crossed(toEye);
  gp_Trsf turn;
  switch (arrow) {
    case 1: turn.SetRotation(gp_Ax1(centre, up), -q); break;       // eye to the left
    case 2: turn.SetRotation(gp_Ax1(centre, up),  q); break;       // eye to the right
    case 3: turn.SetRotation(gp_Ax1(centre, right), -q); break;    // eye up and over
    case 4: turn.SetRotation(gp_Ax1(centre, right),  q); break;    // eye down and under
    case 5: turn.SetRotation(gp_Ax1(centre, toEye), -q); break;    // picture anticlockwise
    case 6: turn.SetRotation(gp_Ax1(centre, toEye),  q); break;    // picture clockwise
  }
  cam->Transform(turn);
  myView->Invalidate();
  update();
}

void Viewport::setViewCubeVisible(bool on) {
  myCubeShown = on;
  if (myCube.IsNull()) return;
  if (on) myCtx->Display(myCube, Standard_False);
  else    myCtx->Erase(myCube, Standard_False);
  update();
}

// A real clip plane, capped, so a sectioned solid reads as solid.
void Viewport::setSection(bool on, const gp_Pln& plane) {
  if (myClip.IsNull()) myClip = new Graphic3d_ClipPlane();
  if (myClip->IsOn()) { myClip->SetOn(Standard_False); myView->RemoveClipPlane(myClip); }
  if (on) {
    myClip->SetEquation(plane);
    myClip->SetCapping(Standard_True);
    myClip->SetUseObjectMaterial(Standard_True);
    myClip->SetOn(Standard_True);
    myView->AddClipPlane(myClip);
  }
  myView->Invalidate();
  update();
}

QRectF Viewport::measureFigure() const {
  if (!myMeasureOn || myMeasureText.isEmpty()) return QRectF();
  const QPointF mid = (toScreen(myMeasureA) + toScreen(myMeasureB)) / 2 + QPointF(8, -8);
  QFont f = font();
  f.setBold(true);
  return QFontMetricsF(f).boundingRect(myMeasureText).adjusted(-6, -3, 6, 3).translated(mid);
}

void Viewport::setMeasureLine(bool on, const gp_Pnt& a, const gp_Pnt& b, const QString& text) {
  myMeasureOn = on;
  myMeasureA = a; myMeasureB = b;
  myMeasureText = text;
  update();
}

void Viewport::setAnalysis(int mode, const gp_Dir& pull, double draftDeg, int stripes) {
  myAnalysis = std::clamp(mode, 0, 5);
  myPull = pull;
  myDraftDeg = draftDeg;
  myStripes = std::max(2, stripes);
  rebuildFromDocument();
}

void Viewport::setIsocurves(bool on) { myIsos = on; rebuildFromDocument(); }
void Viewport::setColorCycling(bool on) { myCycle = on; rebuildFromDocument(); }

void Viewport::setCurvatureCombs(const std::vector<TopoDS_Shape>& edges, double scale) {
  for (auto& a : myCombAis) if (!a.IsNull()) myCtx->Remove(a, Standard_False);
  myCombAis.clear();
  for (const auto& e : edges) {
    if (e.IsNull() || e.ShapeType() != TopAbs_EDGE) continue;
    try {
      BRepAdaptor_Curve c(TopoDS::Edge(e));
      const int n = 60;
      // Teeth along the curve, each as long as the curvature there (scaled
      // so the longest is a fifth of the edge), and the line joining their
      // tips: kinks in that line are kinks in the curvature.
      std::vector<gp_Pnt> base(n + 1), tip(n + 1);
      std::vector<double> k(n + 1, 0.0);
      std::vector<gp_Vec> nrm(n + 1);
      double kmax = 0;
      BRepLProp_CLProps pr(c, 2, 1e-7);
      for (int i = 0; i <= n; ++i) {
        const double t = c.FirstParameter() + (c.LastParameter() - c.FirstParameter()) * i / n;
        pr.SetParameter(t);
        base[i] = pr.Value();
        if (pr.IsTangentDefined() && pr.Curvature() > 1e-12) {
          gp_Dir nd;
          pr.Normal(nd);
          nrm[i] = gp_Vec(nd);
          k[i] = pr.Curvature();
          kmax = std::max(kmax, k[i]);
        }
      }
      GProp_GProps g;
      BRepGProp::LinearProperties(e, g);
      const double s = scale > 0 ? scale : (kmax > 1e-12 ? 0.2 * g.Mass() / kmax : 0);
      BRep_Builder bb;
      TopoDS_Compound comb;
      bb.MakeCompound(comb);
      for (int i = 0; i <= n; ++i) {
        tip[i] = base[i].Translated(nrm[i] * (-k[i] * s));
        if (base[i].Distance(tip[i]) > 1e-9) bb.Add(comb, BRepBuilderAPI_MakeEdge(base[i], tip[i]).Edge());
        if (i && tip[i - 1].Distance(tip[i]) > 1e-9) bb.Add(comb, BRepBuilderAPI_MakeEdge(tip[i - 1], tip[i]).Edge());
      }
      Handle(AIS_Shape) a = new AIS_Shape(comb);
      a->SetColor(occ(QColor("#ff9f43")));
      a->SetWidth(1.4);
      myCtx->Display(a, AIS_WireFrame, -1, Standard_False);
      myCtx->SetZLayer(a, Graphic3d_ZLayerId_Top);
      myCombAis.push_back(a);
    } catch (const Standard_Failure&) {}
  }
  myView->Invalidate();
  update();
}

void Viewport::buildAnalysis(const TopoDS_Shape& shown) {
  if (!myAnalysisAis.IsNull()) { myCtx->Remove(myAnalysisAis, Standard_False); myAnalysisAis.Nullify(); }
  if (!myAnalysis || shown.IsNull()) return;
  try {
    BRepMesh_IncrementalMesh(shown, 0.02, Standard_False, 0.08, Standard_True);
    // Count, then fill one triangulation with every face's nodes.
    int nodes = 0, tris = 0;
    for (TopExp_Explorer f(shown, TopAbs_FACE); f.More(); f.Next()) {
      TopLoc_Location loc;
      Handle(Poly_Triangulation) t = BRep_Tool::Triangulation(TopoDS::Face(f.Current()), loc);
      if (t.IsNull()) continue;
      nodes += t->NbNodes(); tris += t->NbTriangles();
    }
    if (!nodes) return;
    Handle(Poly_Triangulation) all = new Poly_Triangulation(nodes, tris, Standard_False);
    all->AddNormals();
    Handle(TColStd_HArray1OfInteger) colors = new TColStd_HArray1OfInteger(1, nodes);
    const gp_Dir eye = myView->Camera()->Direction().Reversed();
    std::vector<double> curv(std::size_t(nodes) + 1, 0.0);
    int ni = 0, ti = 0;
    auto pack = [](int r, int g, int b) { return r | (g << 8) | (b << 16); };
    for (TopExp_Explorer f(shown, TopAbs_FACE); f.More(); f.Next()) {
      const TopoDS_Face face = TopoDS::Face(f.Current());
      TopLoc_Location loc;
      Handle(Poly_Triangulation) t = BRep_Tool::Triangulation(face, loc);
      if (t.IsNull()) continue;
      Handle(Geom_Surface) surf = BRep_Tool::Surface(face);
      const bool rev = face.Orientation() == TopAbs_REVERSED;
      const int base = ni;
      for (int i = 1; i <= t->NbNodes(); ++i) {
        ++ni;
        all->SetNode(ni, t->Node(i).Transformed(loc.Transformation()));
        gp_Dir n(0, 0, 1);
        double meanK = 0;
        if (t->HasUVNodes()) {
          const gp_Pnt2d uv = t->UVNode(i);
          GeomLProp_SLProps pr(surf, uv.X(), uv.Y(), 2, 1e-7);
          if (pr.IsNormalDefined()) { n = pr.Normal(); if (rev) n.Reverse(); }
          if (pr.IsCurvatureDefined()) meanK = pr.MeanCurvature();
        }
        n.Transform(loc.Transformation());
        all->SetNormal(ni, n);
        curv[std::size_t(ni)] = std::fabs(meanK);
        int col = pack(200, 200, 200);
        if (myAnalysis == 1) {
          // Zebra: stripes of the angle to the eye. Smooth surfaces give
          // smooth stripes; a crease shows as a break.
          const double a = std::acos(std::clamp(gp_Vec(n).Dot(gp_Vec(eye)), -1.0, 1.0));
          col = std::sin(a * myStripes) > 0 ? pack(245, 245, 245) : pack(20, 20, 20);
        } else if (myAnalysis == 4) {
          col = -1;   // decided below, by casting rays
        } else if (myAnalysis == 5) {
          // Environment map: the view ray reflected off the surface, looked up
          // in a studio -- a sky that brightens to the horizon with soft light
          // strips across it, a dark horizon line, and a floor.
          const gp_Vec d = -gp_Vec(eye);
          const gp_Vec r = d - gp_Vec(n) * (2 * d.Dot(gp_Vec(n)));
          const gp_Dir up = myYUp ? gp_Dir(0, 1, 0) : gp_Dir(0, 0, 1);
          const gp_Dir side = myYUp ? gp_Dir(1, 0, 0) : gp_Dir(1, 0, 0);
          const gp_Dir fwd = up.Crossed(side);
          const double h = r.Dot(gp_Vec(up)) / std::max(1e-12, r.Magnitude());
          const double az = std::atan2(r.Dot(gp_Vec(fwd)), r.Dot(gp_Vec(side)));
          // Colours are per vertex and blend across triangles, so every edge
          // in the studio is a soft ramp rather than a step that would turn
          // into a staircase on a coarse mesh.
          auto smooth = [](double a, double b, double x) { const double t = std::clamp((x - a) / (b - a), 0.0, 1.0); return t * t * (3 - 2 * t); };
          double rr, gg, bb;
          if (h >= 0) {
            const double t = std::clamp(h, 0.0, 1.0);
            rr = 250 - 90 * t; gg = 250 - 60 * t; bb = 255;
            const double strip = smooth(0.80, 0.97, std::cos(az * 3)) * (1 - smooth(0.45, 0.65, h));
            rr += (255 - rr) * strip; gg += (255 - gg) * strip; bb += (255 - bb) * strip;
          } else {
            const double t = std::clamp(-h, 0.0, 1.0);
            rr = 110 - 70 * t; gg = 100 - 65 * t; bb = 90 - 60 * t;
          }
          const double line = std::exp(-(h / 0.06) * (h / 0.06));
          rr += (25 - rr) * line; gg += (25 - gg) * line; bb += (30 - bb) * line;
          col = pack(int(rr), int(gg), int(bb));
        } else if (myAnalysis == 3) {
          const double s = gp_Vec(n).Dot(gp_Vec(myPull));
          const double lim = std::sin(myDraftDeg * M_PI / 180);
          col = s > lim ? pack(60, 190, 90) : s < -lim ? pack(220, 70, 60) : pack(235, 200, 50);
        }
        colors->SetValue(ni, col);
      }
      for (int i = 1; i <= t->NbTriangles(); ++i) {
        int a, b, c;
        t->Triangle(i).Get(a, b, c);
        if (rev) std::swap(b, c);
        all->SetTriangle(++ti, Poly_Triangle(base + a, base + b, base + c));
      }
    }
    if (myAnalysis == 4) {
      // Accessibility: can a tool coming along the direction reach it? A
      // point is reachable when it faces that way and nothing is in front.
      IntCurvesFace_ShapeIntersector hit;
      hit.Load(shown, 1e-6);
      const double eps = 1e-3;
      for (int i = 1; i <= nodes; ++i) {
        const gp_Pnt q = all->Node(i);
        const gp_Dir nn = all->Normal(i);
        bool ok = gp_Vec(nn).Dot(gp_Vec(myPull)) > 0;
        if (ok) {
          hit.Perform(gp_Lin(q.Translated(gp_Vec(myPull) * eps), myPull), 0, 1e9);
          ok = !hit.IsDone() || hit.NbPnt() == 0;
        }
        colors->SetValue(i, ok ? pack(60, 190, 90) : pack(220, 70, 60));
      }
    }
    if (myAnalysis == 2) {
      // Curvature: blue flat, through green, to red at the sharpest 5%.
      std::vector<double> sorted(curv.begin() + 1, curv.end());
      std::sort(sorted.begin(), sorted.end());
      const double top = std::max(1e-9, sorted[std::size_t(0.95 * (sorted.size() - 1))]);
      for (int i = 1; i <= nodes; ++i) {
        const double x = std::clamp(curv[std::size_t(i)] / top, 0.0, 1.0);
        const int r = int(255 * std::clamp(2 * x - 1, 0.0, 1.0));
        const int g = int(255 * (1 - std::fabs(2 * x - 1)));
        const int b = int(255 * std::clamp(1 - 2 * x, 0.0, 1.0));
        colors->SetValue(i, pack(r, g, b));
      }
    }
    Handle(AIS_Triangulation) at = new AIS_Triangulation(all);
    at->SetColors(colors);
    // White, matte, mostly ambient: the analysis colours are the colours that
    // appear, with just enough shading to read the shape.
    Graphic3d_MaterialAspect mat(Graphic3d_NameOfMaterial_UserDefined);
    mat.SetAmbientColor(Quantity_Color(0.55, 0.55, 0.55, Quantity_TOC_RGB));
    mat.SetDiffuseColor(Quantity_Color(0.6, 0.6, 0.6, Quantity_TOC_RGB));
    mat.SetSpecularColor(Quantity_Color(0.05, 0.05, 0.05, Quantity_TOC_RGB));
    mat.SetEmissiveColor(Quantity_Color(0, 0, 0, Quantity_TOC_RGB));
    at->SetMaterial(mat);
    at->SetColor(Quantity_NOC_WHITE);
    myCtx->Display(at, 0, -1, Standard_False);
    myAnalysisAis = at;
  } catch (const Standard_Failure&) {}
}

bool Viewport::toggleSectionAnalysis() {
  if (!myClip.IsNull() && myClip->IsOn()) {
    myClip->SetOn(Standard_False);
    myView->RemoveClipPlane(myClip);
    myView->Invalidate();
    update();
    return false;
  }
  gp_Pnt at(0, 0, 0);
  if (!myDoc.body().isNull()) {
    Bnd_Box box;
    BRepBndLib::Add(myDoc.body().shape(), box);
    if (!box.IsVoid()) {
      Standard_Real xm, ym, zm, xM, yM, zM;
      box.Get(xm, ym, zm, xM, yM, zM);
      at = gp_Pnt((xm + xM) / 2, (ym + yM) / 2, (zm + zM) / 2);
    }
  }
  if (myClip.IsNull()) myClip = new Graphic3d_ClipPlane();
  myClip->SetEquation(gp_Pln(at, mySectionNormal));
  myClip->SetCapping(Standard_True);
  myClip->SetUseObjectMaterial(Standard_True);
  myClip->SetOn(Standard_True);
  myView->AddClipPlane(myClip);
  myView->Invalidate();
  update();
  return true;
}

void Viewport::refreshDatums() {
  for (auto& a : myDatumAis)
    if (!a.IsNull()) myCtx->Remove(a, Standard_False);
  myDatumAis.clear();
  if (!myShowDatums) {
    // Hidden, the construction geometry is still on offer to a command that
    // picks planes, axes or points, and what it offers is made again here as
    // it is below: left as it was, it kept the size of a model since changed
    // and, after a change of mode, the other mode's colour.
    refreshCommandPlanes();
    update();
    return;
  }

  double half = 40.0;
  if (!myDoc.body().isNull()) {
    Bnd_Box b;
    BRepBndLib::Add(myDoc.body().shape(), b);
    if (!b.IsVoid()) {
      Standard_Real xm, ym, zm, xM, yM, zM;
      b.Get(xm, ym, zm, xM, yM, zM);
      half = 0.6 * std::max({xM - xm, yM - ym, zM - zm, 20.0});
    }
  }
  for (const auto& d : myDoc.datums()) {
    try {
      Handle(AIS_Shape) a;
      if (d.kind == fc::Datum::Kind::Plane) {
        a = new AIS_Shape(BRepBuilderAPI_MakeFace(gp_Pln(d.origin, d.normal),
                                                  -half, half, -half, half).Face());
        a->SetTransparency(0.86f);
        a->SetDisplayMode(AIS_Shaded);
      } else if (d.kind == fc::Datum::Kind::Axis) {
        a = new AIS_Shape(BRepBuilderAPI_MakeEdge(
            d.origin.Translated(gp_Vec(d.normal) * -half),
            d.origin.Translated(gp_Vec(d.normal) * half)).Edge());
        a->SetWidth(2.0);
      } else {
        a = new AIS_Shape(BRepBuilderAPI_MakeVertex(d.origin).Vertex());
      }
      a->SetColor(occ(QColor(theme::kConstruct)));
      myCtx->Display(a, a->DisplayMode(), -1, Standard_False);
      myDatumAis.push_back(a);
    } catch (const Standard_Failure&) {}
  }
  // Canvases: a picture on a plane, textured onto a rectangle of its size.
  const std::size_t upTo = myDoc.marker() ? myDoc.marker() : myDoc.features().size();
  for (std::size_t i = 0; i < upTo && i < myDoc.features().size(); ++i) {
    const fc::Feature& f = myDoc.features()[i];
    if (f.kind != fc::FeatureKind::Canvas || f.suppressed) continue;
    auto it = f.props.find("image");
    if (it == f.props.end() || it->second.empty()) continue;
    try {
      const QImage img = QImage::fromData(QByteArray::fromBase64(QByteArray::fromStdString(it->second)))
                             .convertToFormat(QImage::Format_RGBA8888);
      if (img.isNull()) continue;
      const int pl = int(f.p("plane"));
      const SketchPlane sp = pl == 1 ? SketchPlane::XZ() : pl == 2 ? SketchPlane::YZ() : SketchPlane();
      const double w = std::max(1e-6, f.p("w")), h = w * f.p("aspect", 1);
      gp_Ax3 ax(sp.to3d(f.p("x"), f.p("y")), sp.normal, sp.xdir);
      ax.Rotate(gp_Ax1(ax.Location(), sp.normal), f.p("angle"));
      const TopoDS_Face face = BRepBuilderAPI_MakeFace(gp_Pln(ax), 0, w, 0, h).Face();
      Handle(Image_PixMap) pix = new Image_PixMap();
      if (!pix->InitTrash(Image_Format_RGBA, std::size_t(img.width()), std::size_t(img.height()))) continue;
      // OCCT's rows run bottom-up; the picture's top-down.
      pix->SetTopDown(false);
      for (int r = 0; r < img.height(); ++r)
        std::memcpy(pix->ChangeRow(std::size_t(img.height() - 1 - r)), img.constScanLine(r), std::size_t(img.width()) * 4);
      Handle(AIS_TexturedShape) t = new AIS_TexturedShape(face);
      t->SetTexturePixMap(pix);
      t->SetTextureMapOn();
      t->SetTextureRepeat(Standard_False);
      t->DisableTextureModulate();
      t->SetDisplayMode(3);
      t->SetTransparency(1.0 - std::clamp(f.p("opacity", 0.5), 0.05, 1.0));
      myCtx->Display(t, 3, -1, Standard_False);
      myDatumAis.push_back(t);
    } catch (const Standard_Failure&) {}
  }
  refreshCommandPlanes();
  myView->Invalidate();
  update();
}

int Viewport::canvasCount() const {
  int n = 0;
  for (const auto& a : myDatumAis) if (!Handle(AIS_TexturedShape)::DownCast(a).IsNull()) ++n;
  return n;
}

void Viewport::setDatumsVisible(bool on) {
  if (myShowDatums == on) return;
  myShowDatums = on;
  refreshDatums();
}

// ------------------------------------------------------------------ handles
//
// Drawn in the 2D pass, in screen space: an arrow is always the same size on
// screen whatever the zoom, and always drawn over the model so it can be
// grabbed even when the face it stands on points away.

namespace {
constexpr double kArrowLen = 58.0;    // px
QPointF unitOf(const QPointF& v) {
  const double l = std::hypot(v.x(), v.y());
  return l > 1e-9 ? v / l : QPointF(0, -1);
}
}  // namespace

void Viewport::setHandles(std::vector<HandleSpec> handles) {
  if (myDrag == Drag::Handle) {
    // Mid-drag the viewport owns the value; take the new frame, keep the value.
    for (std::size_t i = 0; i < handles.size() && i < myHandles.size(); ++i)
      handles[i].value = myHandles[i].value;
  }
  myHandles = std::move(handles);
  if (myHandleHover >= int(myHandles.size())) myHandleHover = -1;
  update();
}

Viewport::LinearGeo Viewport::linearGeo(const HandleSpec& h) const {
  LinearGeo g;
  const gp_Pnt base = h.frame.origin;
  const gp_Pnt tip = base.Translated(gp_Vec(h.frame.dir) * (h.value * h.frame.scale));
  g.base = toScreen(base);
  g.tip = toScreen(tip);
  const double reach = std::max(pixelSize() * 40.0, 1e-6);
  const QPointF ahead = toScreen(tip.Translated(gp_Vec(h.frame.dir) * reach));
  QPointF d = ahead - g.tip;
  if (std::hypot(d.x(), d.y()) < 4.0) d = QPointF(0, -1);   // pointing at the viewer
  g.dir = unitOf(d);
  g.head = g.tip + g.dir * kArrowLen;
  // Kept where it can be seen and taken hold of. A value that puts the arrow
  // off the canvas -- a radius of 3 on a part 2 across, zoomed in on -- left
  // nothing to drag it back with. A drag goes by how far the cursor moves
  // along the axis, so where the arrow is drawn does not change what dragging
  // it does.
  const QRectF view = QRectF(rect()).adjusted(26, 26, -26, -26);
  // On the canvas, and not under one of the cards that float over it (the
  // command's own panel, the tool bar, the tree).
  std::vector<QRectF> cards;
  for (const QWidget* c : findChildren<QWidget*>(QString(), Qt::FindDirectChildrenOnly))
    if (c->isVisible() && c->width() > 40 && c->height() > 20) cards.push_back(QRectF(c->geometry()).adjusted(-6, -6, 6, 6));
  auto clear = [&](const QPointF& p) {
    if (!view.contains(p)) return false;
    for (const QRectF& c : cards) if (c.contains(p)) return false;
    return true;
  };
  if (view.width() > 2 * kArrowLen && view.height() > 2 * kArrowLen && !(clear(g.tip) && clear(g.head))) {
    auto into = [&](const QPointF& p) {
      return QPointF(std::clamp(p.x(), view.left(), view.right()), std::clamp(p.y(), view.top(), view.bottom()));
    };
    // Back along its own line toward where the value is zero, no further
    // than it has to go.
    const QPointF home = into(g.base);
    const QPointF away = g.tip - home;
    auto fits = [&](double t) {
      const QPointF p = home + away * t;
      return clear(p) && clear(p + g.dir * kArrowLen);
    };
    if (fits(0)) {
      double lo = 0, hi = 1;
      for (int i = 0; i < 24; ++i) {
        const double mid = (lo + hi) / 2;
        if (fits(mid)) lo = mid; else hi = mid;
      }
      g.tip = home + away * lo;
    } else {
      // Even from there the head runs off the canvas: stand it just inside.
      g.tip = into(into(home + g.dir * kArrowLen) - g.dir * kArrowLen);
    }
    g.head = g.tip + g.dir * kArrowLen;
  }
  g.ok = true;
  return g;
}

double Viewport::arcRadius(const HandleSpec& h) const {
  // Out at the profile when that is a sensible size on screen; otherwise a
  // fixed 70 px, so the arc can always be grabbed.
  const double px = std::max(pixelSize(), 1e-9);
  const double r = h.frame.radius;
  if (r / px < 40 || r / px > 400) return 70 * px;
  return r;
}

std::vector<QPointF> Viewport::arcGeo(const HandleSpec& h, double upTo) const {
  std::vector<QPointF> pts;
  const gp_Vec ref(h.frame.ref), side = gp_Vec(h.frame.dir).Crossed(ref);
  const double r = arcRadius(h);
  const int n = std::max(2, int(std::fabs(upTo) / (M_PI / 48)) + 1);
  for (int i = 0; i <= n; ++i) {
    const double a = upTo * i / n;
    pts.push_back(toScreen(h.frame.origin.Translated((ref * std::cos(a) + side * std::sin(a)) * r)));
  }
  return pts;
}

bool Viewport::axisParam(const QPointF& pos, const cmd::Frame& f, double& t) const {
  gp_Pnt eye; gp_Dir rd;
  if (!rayAt(pos.x(), pos.y(), eye, rd)) return false;
  // The point on the handle's axis closest to the cursor's ray.
  const gp_Vec d(f.dir), r(rd), w0(eye, f.origin);
  const double a = d.Dot(d), b = d.Dot(r), c = r.Dot(r), dd = d.Dot(w0), ee = r.Dot(w0);
  const double den = a * c - b * b;
  if (std::fabs(den) < 1e-9) return false;          // looking straight down the axis
  t = (b * ee - c * dd) / den;
  return true;
}

bool Viewport::angleAt(const QPointF& pos, const cmd::Frame& f, double& out) const {
  gp_Pnt eye; gp_Dir rd;
  if (!rayAt(pos.x(), pos.y(), eye, rd)) return false;
  const gp_Vec n(f.dir), r(rd);
  const double den = n.Dot(r);
  if (std::fabs(den) < 1e-9) return false;
  const double t = n.Dot(gp_Vec(eye, f.origin)) / den;
  const gp_Vec v(f.origin, eye.Translated(r * t));
  const gp_Vec ref(f.ref);
  out = std::atan2(ref.Crossed(v).Dot(n), ref.Dot(v));
  return true;
}

int Viewport::handleAt(const QPointF& pos) const {
  for (int i = int(myHandles.size()) - 1; i >= 0; --i) {
    const HandleSpec& h = myHandles[std::size_t(i)];
    if (h.type == cmd::Manipulator::Type::Linear) {
      const LinearGeo g = linearGeo(h);
      const QPointF d = g.head - g.tip;
      const double len2 = QPointF::dotProduct(d, d);
      double t = len2 > 1e-9 ? QPointF::dotProduct(pos - g.tip, d) / len2 : 0;
      t = std::clamp(t, 0.0, 1.0);
      const QPointF q = g.tip + d * t;
      if (std::hypot(pos.x() - q.x(), pos.y() - q.y()) <= 9.0) return i;
    } else {
      const auto arc = arcGeo(h, h.value);
      if (!arc.empty() && std::hypot(pos.x() - arc.back().x(), pos.y() - arc.back().y()) <= 13.0) return i;
    }
  }
  return -1;
}

bool Viewport::handleGrip(int i, QPointF& at, QPointF& increase) const {
  if (i < 0 || i >= int(myHandles.size())) return false;
  const HandleSpec& h = myHandles[std::size_t(i)];
  if (h.type == cmd::Manipulator::Type::Linear) {
    const LinearGeo g = linearGeo(h);
    at = g.tip + g.dir * (kArrowLen * 0.7);
    increase = g.dir;
    return true;
  }
  const auto arc = arcGeo(h, h.value);
  if (arc.size() < 2) return false;
  at = arc.back();
  const auto ahead = arcGeo(h, h.value + 0.05);
  increase = unitOf(ahead.back() - arc.back());
  return true;
}

void Viewport::paintHandles(QPainter& p) {
  if (myHandles.empty()) return;
  p.save();
  p.setRenderHint(QPainter::Antialiasing, true);
  QFont font = p.font();
  font.setPixelSize(12);
  p.setFont(font);
  const QFontMetricsF fm(font);
  for (int i = 0; i < int(myHandles.size()); ++i) {
    const HandleSpec& h = myHandles[std::size_t(i)];
    const bool hot = i == myHandleHover || i == myHandleDrag;
    // In the warning colour while the value it stands at cannot be built.
    const QColor c = h.failed ? (hot ? QColor(theme::kWarn).lighter(135) : QColor(theme::kWarn))
                              : hot ? QColor("#8ec5ff") : QColor(theme::kAccent);
    QPointF labelAt;
    if (h.type == cmd::Manipulator::Type::Linear) {
      const LinearGeo g = linearGeo(h);
      // How far it has gone: a dashed line from where it started.
      if (std::hypot(g.tip.x() - g.base.x(), g.tip.y() - g.base.y()) > 3) {
        p.setPen(QPen(QColor(255, 255, 255, 150), 1.2, Qt::DashLine));
        p.drawLine(g.base, g.tip);
      }
      // The arrow: a dark outline under the accent, so it reads on a light
      // face and on the dark background alike.
      const QPointF n(-g.dir.y(), g.dir.x());
      QPolygonF headPoly;
      headPoly << g.head + g.dir * 4 << g.head - g.dir * 13 + n * 7 << g.head - g.dir * 13 - n * 7;
      p.setPen(QPen(QColor(10, 14, 20, 200), hot ? 7.5 : 6.5, Qt::SolidLine, Qt::RoundCap));
      p.drawLine(g.tip, g.head - g.dir * 10);
      p.setPen(QPen(c, hot ? 4.0 : 3.0, Qt::SolidLine, Qt::RoundCap));
      p.drawLine(g.tip, g.head - g.dir * 10);
      p.setPen(QPen(QColor(10, 14, 20, 200), 1.5));
      p.setBrush(c);
      p.drawPolygon(headPoly);
      p.drawEllipse(g.tip, hot ? 5.0 : 4.0, hot ? 5.0 : 4.0);
      labelAt = g.head + g.dir * 14 + n * 4;
    } else {
      const auto ref = arcGeo(h, 0);
      if (!ref.empty()) {
        p.setPen(QPen(QColor(255, 255, 255, 120), 1.2, Qt::DashLine));
        p.drawLine(toScreen(h.frame.origin), ref.front());
      }
      const auto arc = arcGeo(h, h.value);
      QPainterPath path;
      if (!arc.empty()) {
        path.moveTo(arc.front());
        for (std::size_t k = 1; k < arc.size(); ++k) path.lineTo(arc[k]);
      }
      p.setBrush(Qt::NoBrush);
      p.setPen(QPen(QColor(10, 14, 20, 200), hot ? 7.5 : 6.5, Qt::SolidLine, Qt::RoundCap));
      p.drawPath(path);
      p.setPen(QPen(c, hot ? 4.0 : 3.0, Qt::SolidLine, Qt::RoundCap));
      p.drawPath(path);
      if (arc.size() >= 2) {
        const QPointF end = arc.back();
        const QPointF d = unitOf(arc.back() - arc[arc.size() - 2]);
        const QPointF n(-d.y(), d.x());
        QPolygonF headPoly;
        headPoly << end + d * 8 << end - d * 8 + n * 7 << end - d * 8 - n * 7;
        p.setPen(QPen(QColor(10, 14, 20, 200), 1.5));
        p.setBrush(c);
        p.drawPolygon(headPoly);
        labelAt = end + n * 18;
      }
    }
    // The value, by the handle, where the eye already is.
    if (!h.text.isEmpty() && !labelAt.isNull()) {
      const double w = fm.horizontalAdvance(h.text) + 14, hh = fm.height() + 6;
      const QRectF box(labelAt.x() - w / 2, labelAt.y() - hh / 2, w, hh);
      p.setPen(QPen(c, 1));
      p.setBrush(QColor(theme::kSurface));
      p.drawRoundedRect(box, hh / 2, hh / 2);
      p.setPen(QColor(theme::kText));
      p.drawText(box, Qt::AlignCenter, h.text);
    }
  }
  p.restore();
}

// ------------------------------------------------------- bodies and origin

bool Viewport::bodyVisible(fc::FeatureId body) const {
  return std::find(myHiddenBodies.begin(), myHiddenBodies.end(), body) == myHiddenBodies.end();
}

void Viewport::setBodyVisible(fc::FeatureId body, bool on) {
  auto it = std::find(myHiddenBodies.begin(), myHiddenBodies.end(), body);
  if (on && it != myHiddenBodies.end()) myHiddenBodies.erase(it);
  if (!on && it == myHiddenBodies.end()) myHiddenBodies.push_back(body);
  rebuildFromDocument();
}

bool Viewport::bodyOf(const fc::ElementKey& cell, fc::ElementKey& out) const {
  if (!refs::isCell(cell)) return false;
  const fc::Resolved r = shownBody().resolve(cell);
  if (r.conf == fc::Confidence::Lost || r.shapes.empty()) return false;
  // In the body the cell was found in: while a command previews, the
  // document's own body is the preview's rebuild and shares nothing with it.
  // (From the bodies as they were worked out for what is on show.)
  shownParts();
  fc::FeatureId id = 0;
  if (!myBodyOfCell.Find(r.one(), id)) return false;
  out = refs::body(id);
  return true;
}

void Viewport::setOriginVisible(bool on) {
  if (myShowOrigin == on) return;
  myShowOrigin = on;
  refreshOrigin();
}

void Viewport::refreshOrigin() {
  for (auto& a : myOriginAis) if (!a.IsNull()) myCtx->Remove(a, Standard_False);
  myOriginAis.clear();
  if (myShowOrigin) {
    double half = 40.0;
    if (!myDoc.body().isNull()) {
      Bnd_Box b;
      BRepBndLib::Add(myDoc.body().shape(), b);
      if (!b.IsVoid()) {
        Standard_Real xm, ym, zm, xM, yM, zM;
        b.Get(xm, ym, zm, xM, yM, zM);
        half = 0.6 * std::max({xM - xm, yM - ym, zM - zm, 20.0});
      }
    }
    const QColor tint[3] = {QColor("#5b8def"), QColor("#58c27d"), QColor("#e0705f")};
    const SketchPlane planes[3] = {SketchPlane::XY(), SketchPlane::XZ(), SketchPlane::YZ()};
    for (int i = 0; i < 3; ++i) {
      try {
        const gp_Pln pln(gp_Ax3(planes[i].origin, planes[i].normal, planes[i].xdir));
        Handle(AIS_Shape) a = new AIS_Shape(BRepBuilderAPI_MakeFace(pln, -half, half, -half, half).Face());
        a->SetColor(occ(tint[i]));
        a->SetTransparency(0.88f);
        myCtx->Display(a, AIS_Shaded, -1, Standard_False);
        myOriginAis.push_back(a);
      } catch (const Standard_Failure&) {}
    }
  }
  myView->Invalidate();
  update();
}
