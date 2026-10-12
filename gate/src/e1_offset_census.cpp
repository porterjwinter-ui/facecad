// E1 — OCCT local face-offset robustness census.
//
// The GO/NO-GO gate for the whole project. For every face of every input
// solid, attempt a LOCAL face offset (move that one face along its own
// normal and re-heal the solid) and classify the outcome.
//
// If OCCT cannot do this reliably on real geometry, face push-pull does not
// exist on this kernel and no amount of UI work will create it.
//
// Emits one CSV row per (shape, face, distance).

#include <BRepAdaptor_Surface.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepOffset_MakeOffset.hxx>
#include <BRepTools.hxx>
#include <BRep_Builder.hxx>
#include <BRepBndLib.hxx>
#include <Bnd_Box.hxx>
#include <GeomAbs_SurfaceType.hxx>
#include <IGESControl_Reader.hxx>
#include <STEPControl_Reader.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopTools_IndexedDataMapOfShapeListOfShape.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Shape.hxx>
#include <BRepAdaptor_Curve.hxx>
#include <BRepLProp_SLProps.hxx>
#include <GeomLProp_SLProps.hxx>
#include <BRep_Tool.hxx>
#include <gp_Pnt.hxx>
#include <gp_Dir.hxx>
#include <Standard_Failure.hxx>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

// Offset tuning, overridable from the environment so the census can be
// swept against DRAW's defaults rather than guessed at.
static double           gTol   = 1e-7;
static Standard_Boolean gInter = Standard_False;
static GeomAbs_JoinType gJoin  = GeomAbs_Intersection;

static const char* surfName(GeomAbs_SurfaceType t) {
  switch (t) {
    case GeomAbs_Plane:               return "Plane";
    case GeomAbs_Cylinder:            return "Cylinder";
    case GeomAbs_Cone:                return "Cone";
    case GeomAbs_Sphere:              return "Sphere";
    case GeomAbs_Torus:               return "Torus";
    case GeomAbs_BezierSurface:       return "Bezier";
    case GeomAbs_BSplineSurface:      return "BSpline";
    case GeomAbs_SurfaceOfRevolution: return "Revolution";
    case GeomAbs_SurfaceOfExtrusion:  return "Extrusion";
    case GeomAbs_OffsetSurface:       return "OffsetSurf";
    default:                          return "Other";
  }
}

static bool readShape(const std::string& path, TopoDS_Shape& out) {
  auto ends = [&](const char* e) {
    std::string s = path, x = e;
    if (s.size() < x.size()) return false;
    std::string tail = s.substr(s.size() - x.size());
    std::transform(tail.begin(), tail.end(), tail.begin(), ::tolower);
    return tail == x;
  };
  try {
    if (ends(".brep")) {
      BRep_Builder b;
      return BRepTools::Read(out, path.c_str(), b) == Standard_True;
    }
    if (ends(".step") || ends(".stp")) {
      STEPControl_Reader r;
      if (r.ReadFile(path.c_str()) != IFSelect_RetDone) return false;
      r.TransferRoots();
      out = r.OneShape();
      return !out.IsNull();
    }
    if (ends(".iges") || ends(".igs")) {
      IGESControl_Reader r;
      if (r.ReadFile(path.c_str()) != IFSelect_RetDone) return false;
      r.TransferRoots();
      out = r.OneShape();
      return !out.IsNull();
    }
  } catch (const Standard_Failure&) { return false; }
  return false;
}

// True when the face meets a neighbour smoothly (tangent) across a shared
// edge. Fillets and blends are exactly the tangent-adjacent faces, and they
// are where offsetting is hardest — so this is the bucket that matters.
static bool isTangentAdjacent(const TopoDS_Face& f,
                              const TopTools_IndexedDataMapOfShapeListOfShape& edgeFaces) {
  try {
    for (TopExp_Explorer ex(f, TopAbs_EDGE); ex.More(); ex.Next()) {
      const TopoDS_Edge& e = TopoDS::Edge(ex.Current());
      if (!edgeFaces.Contains(e)) continue;
      const TopTools_ListOfShape& nb = edgeFaces.FindFromKey(e);
      for (TopTools_ListOfShape::Iterator it(nb); it.More(); it.Next()) {
        TopoDS_Face g = TopoDS::Face(it.Value());
        if (g.IsSame(f)) continue;
        Standard_Real a, b;
        Handle(Geom2d_Curve) pc1 = BRep_Tool::CurveOnSurface(e, f, a, b);
        Handle(Geom2d_Curve) pc2 = BRep_Tool::CurveOnSurface(e, g, a, b);
        if (pc1.IsNull() || pc2.IsNull()) continue;
        Standard_Real m = 0.5 * (a + b);
        gp_Pnt2d uv1, uv2;
        pc1->D0(m, uv1);
        pc2->D0(m, uv2);
        GeomLProp_SLProps p1(BRep_Tool::Surface(f), uv1.X(), uv1.Y(), 1, 1e-6);
        GeomLProp_SLProps p2(BRep_Tool::Surface(g), uv2.X(), uv2.Y(), 1, 1e-6);
        if (!p1.IsNormalDefined() || !p2.IsNormalDefined()) continue;
        gp_Dir n1 = p1.Normal(), n2 = p2.Normal();
        if (f.Orientation() == TopAbs_REVERSED) n1.Reverse();
        if (g.Orientation() == TopAbs_REVERSED) n2.Reverse();
        if (n1.Angle(n2) < 0.0873) return true;   // < 5 degrees == smooth
      }
    }
  } catch (const Standard_Failure&) {}
  return false;
}

int main(int argc, char** argv) {
  if (argc < 3) {
    std::cerr << "usage: e1_offset_census <shapefile> <out.csv>\n";
    return 2;
  }
  const std::string path = argv[1], outp = argv[2];
  if (const char* e = getenv("E1_TOL"))   gTol = atof(e);
  if (const char* e = getenv("E1_INTER")) gInter = (atoi(e) ? Standard_True : Standard_False);
  if (const char* e = getenv("E1_JOIN"))  gJoin =
      (*e == 'a') ? GeomAbs_Arc : (*e == 't') ? GeomAbs_Tangent : GeomAbs_Intersection;
  std::string base = path.substr(path.find_last_of('/') + 1);
  base = base.substr(0, base.find_last_of('.'));

  std::ofstream csv(outp, std::ios::app);
  int solidIdx = 0;
  auto emit = [&](const std::string& face, const std::string& st, bool tang,
                  double d, const std::string& outcome, const std::string& detail) {
    csv << base << ',' << solidIdx << ',' << face << ',' << st << ',' << (tang ? 1 : 0)
        << ',' << d << ',' << outcome << ",\"" << detail << "\"\n";
    csv.flush();
  };

  TopoDS_Shape shape;
  if (!readShape(path, shape) || shape.IsNull()) {
    emit("-", "-", false, 0, "loadfail", "");
    return 0;
  }

  // BRepOffset_MakeOffset operates on a single solid. Handed a COMPOUND it
  // silently yields nothing -- which is how most real STEP assemblies arrive.
  // So decompose first and offset each solid on its own.
  std::vector<TopoDS_Shape> solids;
  for (TopExp_Explorer ex(shape, TopAbs_SOLID); ex.More(); ex.Next())
    solids.push_back(ex.Current());
  if (solids.empty()) solids.push_back(shape);   // shell / face / open body

  std::fprintf(stderr, "%s: %zu solid(s)\n", base.c_str(), solids.size());

  const double fracs[] = { 0.002, -0.002, 0.01, -0.01, 0.05, -0.05 };

  for (size_t si = 0; si < solids.size(); ++si) {
    const TopoDS_Shape& solid = solids[si];
    solidIdx = static_cast<int>(si) + 1;

    Bnd_Box bb;
    try { BRepBndLib::Add(solid, bb); } catch (const Standard_Failure&) {}
    double diag = 1.0;
    if (!bb.IsVoid()) {
      double x1, y1, z1, x2, y2, z2;
      bb.Get(x1, y1, z1, x2, y2, z2);
      diag = std::sqrt((x2-x1)*(x2-x1) + (y2-y1)*(y2-y1) + (z2-z1)*(z2-z1));
      if (!(diag > 0)) diag = 1.0;
    }

    TopTools_IndexedMapOfShape faces;
    TopExp::MapShapes(solid, TopAbs_FACE, faces);
    TopTools_IndexedDataMapOfShapeListOfShape edgeFaces;
    TopExp::MapShapesAndAncestors(solid, TopAbs_EDGE, TopAbs_FACE, edgeFaces);

    for (int i = 1; i <= faces.Extent(); ++i) {
      const TopoDS_Face& f = TopoDS::Face(faces(i));
      std::string st = "Other";
      try { st = surfName(BRepAdaptor_Surface(f).GetType()); }
      catch (const Standard_Failure&) {}
      bool tang = isTangentAdjacent(f, edgeFaces);
      std::string fname = "Face" + std::to_string(i);

      for (double fr : fracs) {
        double d = fr * diag;
        std::string outcome = "exception", detail;
        try {
          BRepOffset_MakeOffset mko;
          mko.Initialize(solid, 0.0, gTol, BRepOffset_Skin,
                         gInter, Standard_False, gJoin,
                         Standard_False, Standard_False);
          mko.SetOffsetOnFace(f, d);
          mko.MakeOffsetShape();
          if (!mko.IsDone()) {
            outcome = "notdone";
          } else {
            const TopoDS_Shape& r = mko.Shape();
            if (r.IsNull()) {
              outcome = "nullresult";
            } else {
              TopTools_IndexedMapOfShape rf;
              TopExp::MapShapes(r, TopAbs_FACE, rf);
              BRepCheck_Analyzer an(r);
              if (!an.IsValid())                 outcome = "invalid";
              else if (rf.Extent() != faces.Extent()) {
                outcome = "topochange";
                detail = std::to_string(faces.Extent()) + "->" + std::to_string(rf.Extent());
              } else                              outcome = "success";
            }
          }
        } catch (const Standard_Failure& e) {
          outcome = "exception";
          detail = e.GetMessageString() ? e.GetMessageString() : "";
          std::replace(detail.begin(), detail.end(), ',', ';');
          std::replace(detail.begin(), detail.end(), '"', '\'');
          if (detail.size() > 90) detail = detail.substr(0, 90);
        }
        emit(fname, st, tang, d, outcome, detail);
      }
    }
  }
  std::fprintf(stderr, "%s: done\n", base.c_str());
  return 0;
}
