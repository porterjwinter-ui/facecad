// E2 — pick determinism under priority override.
//
// Verified by disassembly of /usr/lib64/libTKV3d.so.7.9.1 at 0x177a2b:
// OCCT's standard selection priority ladder ranks VERTEX > EDGE > FACE --
// the SAME inversion as FreeCAD's getPriority() Face=1/Edge=2/Vertex=3 with
// max-wins. "AIS gives face selection for free" is false.
//
// The difference that matters is that in OCCT the ladder is a `thePriority`
// ARGUMENT at Load time, whereas FreeCAD hardcodes it in an arbitration
// function. So the question this measures is narrow and decisive:
//
//   With face priority raised above edge priority at load time, and BOTH
//   face and edge selection modes active, does a click in face interior
//   >= N pixels from every projected edge return the FACE?
//
// If yes, the viewport is weeks of work on AIS. If no, a GPU ID buffer
// enters the critical path and every downstream estimate grows.
//
// Runs fully offscreen -- no Qt, no window, no display server needed.

#include <AIS_InteractiveContext.hxx>
#include <AIS_Shape.hxx>
#include <Aspect_DisplayConnection.hxx>
#include <Xw_Window.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepFilletAPI_MakeFillet.hxx>
#include <BRep_Tool.hxx>
#include <OpenGl_GraphicDriver.hxx>
#include <Prs3d_Drawer.hxx>
#include <SelectMgr_EntityOwner.hxx>
#include <SelectMgr_Selection.hxx>
#include <StdSelect_BRepOwner.hxx>
#include <StdSelect_BRepSelectionTool.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>
#include <V3d_View.hxx>
#include <V3d_Viewer.hxx>
#include <gp_Ax2.hxx>
#include <gp_Trsf.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <Geom_Curve.hxx>

#include <AIS_StatusOfDetection.hxx>
#include <Image_AlienPixMap.hxx>
#include <Quantity_ColorRGBA.hxx>
#include <TColStd_ListOfInteger.hxx>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <vector>

// An AIS_Shape that loads its selection primitives with an EXPLICIT priority
// per shape type, instead of accepting OCCT's vertex>edge>face default.
class PriorityShape : public AIS_Shape {
  DEFINE_STANDARD_RTTI_INLINE(PriorityShape, AIS_Shape)
public:
  PriorityShape(const TopoDS_Shape& s, int facePri, int edgePri, int vertPri)
    : AIS_Shape(s), myFacePri(facePri), myEdgePri(edgePri), myVertPri(vertPri) {}

  void ComputeSelection(const Handle(SelectMgr_Selection)& sel, const Standard_Integer mode) override {
    TopAbs_ShapeEnum t;
    int pri;
    switch (mode) {
      case 1: t = TopAbs_VERTEX; pri = myVertPri; break;
      case 2: t = TopAbs_EDGE;   pri = myEdgePri; break;
      case 4: t = TopAbs_FACE;   pri = myFacePri; break;
      default: AIS_Shape::ComputeSelection(sel, mode); return;
    }
    StdSelect_BRepSelectionTool::Load(
        sel, this, Shape(), t,
        /*deflection*/ Attributes()->MaximalChordialDeviation(),
        /*angle*/      Attributes()->DeviationAngle(),
        /*autoTriang*/ Standard_True,
        /*priority*/   pri);
  }
private:
  int myFacePri, myEdgePri, myVertPri;
};

struct Probe { int total=0, face=0, edge=0, vert=0, none=0; };

static void run(const char* label, const TopoDS_Shape& shape, double scale,
                bool overridePriority, int minPx, FILE* csv) {
  Handle(Aspect_DisplayConnection) disp = new Aspect_DisplayConnection();
  Handle(OpenGl_GraphicDriver) drv = new OpenGl_GraphicDriver(disp, Standard_False);
  drv->ChangeOptions().swapInterval = 0;

  Handle(V3d_Viewer) viewer = new V3d_Viewer(drv);
  viewer->SetDefaultLights();
  viewer->SetLightOn();

  // OCCT here is built against GLX, not EGL, so a real X drawable is
  // required. XWayland provides one. The window is mapped but never
  // interacted with -- the probe is entirely programmatic.
  const int W = 1200, H = 900;
  Handle(Xw_Window) win = new Xw_Window(disp, "e2-probe", 0, 0, W, H);
  win->Map();

  Handle(V3d_View) view = viewer->CreateView();
  view->SetWindow(win);
  view->MustBeResized();

  Handle(AIS_InteractiveContext) ctx = new AIS_InteractiveContext(viewer);

  Handle(AIS_Shape) ais;
  if (overridePriority) ais = new PriorityShape(shape, /*face*/ 9, /*edge*/ 5, /*vert*/ 3);
  else                  ais = new AIS_Shape(shape);

  // selMode must NOT be -1 here: that skips loading the object into the
  // selection manager entirely, so selections compute but the selector's
  // tree never receives them and every MoveTo returns AIS_SOD_Nothing.
  ctx->Display(ais, /*dispMode*/ AIS_Shaded, /*selMode*/ 4, Standard_True);
  // BOTH faces and edges selectable at once. Activating faces alone is the
  // cheat that makes AIS look better than it is.
  ctx->Activate(ais, 4);   // TopAbs_FACE
  ctx->Activate(ais, 2);   // TopAbs_EDGE
  ctx->Activate(ais, 1);   // TopAbs_VERTEX

  view->SetProj(V3d_XposYnegZpos);
  view->FitAll(0.01, Standard_False);
  view->Redraw();

  // The selector's BVH is populated lazily and is bound to a view. Without
  // an explicit rebuild against a sized, redrawn view, MoveTo picks nothing
  // even though the selections themselves are computed.
  view->Redraw();
  {
    Standard_Integer ww=0,hh=0; win->Size(ww,hh);
    std::fprintf(stderr,"  [diag] window=%dx%d activeView=%d\n",
                 ww,hh,(int)(!ctx->LastActiveView().IsNull()));
    Image_AlienPixMap pix;
    const bool okDump = view->ToPixMap(pix, ww, hh);
    long nonBg = 0;
    if (okDump) {
      for (Standard_Size y=0;y<pix.SizeY();y+=4)
        for (Standard_Size x=0;x<pix.SizeX();x+=4) {
          Quantity_ColorRGBA c = pix.PixelColor((Standard_Integer)x,(Standard_Integer)y);
          if (c.GetRGB().Red()>0.02||c.GetRGB().Green()>0.02||c.GetRGB().Blue()>0.02) nonBg++;
        }
    }
    std::fprintf(stderr,"  [diag] ToPixMap=%d nonBackgroundPixels=%ld\n",(int)okDump,nonBg);
  }

  // Project every edge to screen once, so "distance to the nearest edge in
  // pixels" is a real measurement rather than an assumption.
  std::vector<std::pair<double,double>> edgePts;
  {
    TopTools_IndexedMapOfShape em;
    TopExp::MapShapes(shape, TopAbs_EDGE, em);
    for (int i = 1; i <= em.Extent(); ++i) {
      Standard_Real a, b;
      Handle(Geom_Curve) c = BRep_Tool::Curve(TopoDS::Edge(em(i)), a, b);
      if (c.IsNull()) continue;
      const int N = 60;
      for (int k = 0; k <= N; ++k) {
        gp_Pnt p = c->Value(a + (b - a) * k / double(N));
        Standard_Integer px, py;
        view->Convert(p.X(), p.Y(), p.Z(), px, py);
        edgePts.emplace_back(px, py);
      }
    }
  }
  auto pxToNearestEdge = [&](int x, int y) {
    double best = 1e18;
    for (auto& e : edgePts) {
      double dx = e.first - x, dy = e.second - y;
      double d = std::sqrt(dx*dx + dy*dy);
      if (d < best) best = d;
    }
    return best;
  };

  Probe p;
  std::vector<double> pickMs;
  // Deterministic lattice, no RNG: reproducible across runs.
  for (int y = 40; y < H - 40; y += 7) {
    for (int x = 40; x < W - 40; x += 7) {
      if (pxToNearestEdge(x, y) < minPx) continue;   // only face interiors
      auto t0 = std::chrono::steady_clock::now();
      ctx->MoveTo(x, y, view, Standard_False);
      auto t1 = std::chrono::steady_clock::now();
      pickMs.push_back(std::chrono::duration<double,std::milli>(t1-t0).count());
      Handle(SelectMgr_EntityOwner) own = ctx->DetectedOwner();
      if (own.IsNull()) continue;                    // background, not a miss
      Handle(StdSelect_BRepOwner) bo = Handle(StdSelect_BRepOwner)::DownCast(own);
      if (bo.IsNull() || !bo->HasShape()) continue;
      p.total++;
      switch (bo->Shape().ShapeType()) {
        case TopAbs_FACE:   p.face++; break;
        case TopAbs_EDGE:   p.edge++; break;
        case TopAbs_VERTEX: p.vert++; break;
        default: p.none++; break;
      }
    }
  }

  double p50=0,p95=0,p99=0;
  if (!pickMs.empty()) {
    std::sort(pickMs.begin(), pickMs.end());
    auto pc=[&](double f){ return pickMs[std::min(pickMs.size()-1,(size_t)(f*pickMs.size()))]; };
    p50=pc(0.50); p95=pc(0.95); p99=pc(0.99);
  }
  const double rate = p.total ? 100.0 * p.face / p.total : 0.0;
  std::fprintf(csv, "%s,%.0f,%s,%d,%d,%d,%d,%d,%.2f,%.3f,%.3f,%.3f\n",
               label, scale, overridePriority ? "override" : "default",
               minPx, p.total, p.face, p.edge, p.vert, rate, p50, p95, p99);
  std::fflush(csv);
  std::fprintf(stderr, "%-6s scale=%-7.3g %-8s minPx=%-3d n=%-6d face=%6.2f%%  edge=%-3d vert=%-3d  pick p50=%.2fms p95=%.2fms p99=%.2fms\n",
               label, scale, overridePriority ? "override" : "default",
               minPx, p.total, rate, p.edge, p.vert, p50, p95, p99);

  ctx->Remove(ais, Standard_False);
  view->Remove();
}

static TopoDS_Shape scaled(const TopoDS_Shape& s, double f) {
  gp_Trsf t; t.SetScale(gp_Pnt(0,0,0), f);
  return BRepBuilderAPI_Transform(s, t, Standard_True).Shape();
}

int main(int argc, char** argv) {
  const char* outp = argc > 1 ? argv[1] : "out/e2.csv";
  FILE* csv = std::fopen(outp, "w");
  std::fprintf(csv, "model,scale,mode,minPx,n,face,edge,vert,facePct,pickP50ms,pickP95ms,pickP99ms\n");

  // A part with plenty of edges, so edges have every chance to steal picks.
  TopoDS_Shape box = BRepPrimAPI_MakeBox(40., 30., 20.).Shape();
  TopoDS_Shape cyl = BRepPrimAPI_MakeCylinder(
      gp_Ax2(gp_Pnt(20,15,-5), gp_Dir(0,0,1)), 6., 40.).Shape();
  TopoDS_Shape holed = BRepAlgoAPI_Cut(box, cyl).Shape();

  BRepFilletAPI_MakeFillet mf(holed);
  for (TopExp_Explorer e(holed, TopAbs_EDGE); e.More(); e.Next()) mf.Add(1.5, TopoDS::Edge(e.Current()));
  mf.Build();
  TopoDS_Shape part = mf.IsDone() ? mf.Shape() : holed;

  for (int minPx : {4, 6, 10}) {
    run("part", part, 1.0,    false, minPx, csv);
    run("part", part, 1.0,    true,  minPx, csv);
  }
  // Scale invariance: FreeCAD's 0.2 world-space tolerance is exactly what
  // breaks here, so it has to be tested, not assumed.
  run("part", scaled(part, 1000.0), 1000.0, true, 6, csv);
  run("part", scaled(part, 0.001),  0.001,  true, 6, csv);

  std::fclose(csv);
  return 0;
}
