// E1b — local face push-pull census, measured as the FALLBACK LADDER the
// product would actually ship, not as a single kernel call.
//
// Rung 1 (planar faces): BRepFeat_MakePrism  -- extrude the face region
//                        along its normal and fuse/cut. This is what a user
//                        means by "push this face".
// Rung 2 (any face):     BRepOffset_MakeOffset + SetOffsetOnFace -- move the
//                        surface and re-heal against unchanged neighbours.
//
// Records which rung won, so the ladder's real coverage is visible and the
// cost of each rung is known.

#include <BRepAdaptor_Surface.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepFeat_MakePrism.hxx>
#include <BRepOffset_MakeOffset.hxx>
#include <BRepTools.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <BRepBndLib.hxx>
#include <Bnd_Box.hxx>
#include <GeomLProp_SLProps.hxx>
#include <IGESControl_Reader.hxx>
#include <STEPControl_Reader.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Face.hxx>
#include <Standard_Failure.hxx>
#include <gp_Dir.hxx>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <string>
#include <vector>

static const char* surfName(GeomAbs_SurfaceType t) {
  switch (t) {
    case GeomAbs_Plane: return "Plane";      case GeomAbs_Cylinder: return "Cylinder";
    case GeomAbs_Cone: return "Cone";        case GeomAbs_Sphere: return "Sphere";
    case GeomAbs_Torus: return "Torus";      case GeomAbs_BezierSurface: return "Bezier";
    case GeomAbs_BSplineSurface: return "BSpline";
    case GeomAbs_SurfaceOfRevolution: return "Revolution";
    case GeomAbs_SurfaceOfExtrusion: return "Extrusion";
    case GeomAbs_OffsetSurface: return "OffsetSurf";
    default: return "Other";
  }
}

static bool readShape(const std::string& p, TopoDS_Shape& out) {
  auto ends=[&](const char* e){ std::string s=p,x=e; if(s.size()<x.size()) return false;
    std::string t=s.substr(s.size()-x.size());
    std::transform(t.begin(),t.end(),t.begin(),::tolower); return t==x; };
  try {
    if (ends(".brep")) { BRep_Builder b; return BRepTools::Read(out,p.c_str(),b)==Standard_True; }
    if (ends(".step")||ends(".stp")) { STEPControl_Reader r;
      if(r.ReadFile(p.c_str())!=IFSelect_RetDone) return false;
      r.TransferRoots(); out=r.OneShape(); return !out.IsNull(); }
    if (ends(".iges")||ends(".igs")) { IGESControl_Reader r;
      if(r.ReadFile(p.c_str())!=IFSelect_RetDone) return false;
      r.TransferRoots(); out=r.OneShape(); return !out.IsNull(); }
  } catch (const Standard_Failure&) {}
  return false;
}

// Outward normal at the face's parametric midpoint.
static bool faceNormal(const TopoDS_Face& f, gp_Dir& n) {
  try {
    Standard_Real u1,u2,v1,v2;
    BRepTools::UVBounds(f,u1,u2,v1,v2);
    GeomLProp_SLProps p(BRep_Tool::Surface(f),0.5*(u1+u2),0.5*(v1+v2),1,1e-7);
    if (!p.IsNormalDefined()) return false;
    n = p.Normal();
    if (f.Orientation()==TopAbs_REVERSED) n.Reverse();
    return true;
  } catch (const Standard_Failure&) { return false; }
}

// A result counts only if it is a valid solid whose face count is unchanged.
// A different face count means the kernel rebuilt the shape rather than
// moving the face -- that is not push-pull.
static bool acceptable(const TopoDS_Shape& r, int nFacesBefore, std::string& why) {
  if (r.IsNull()) { why="null"; return false; }
  TopTools_IndexedMapOfShape rf; TopExp::MapShapes(r,TopAbs_FACE,rf);
  BRepCheck_Analyzer a(r);
  if (!a.IsValid()) { why="invalid"; return false; }
  if (rf.Extent()!=nFacesBefore) {
    why="topo"+std::to_string(nFacesBefore)+"->"+std::to_string(rf.Extent());
    return false;
  }
  return true;
}

int main(int argc,char**argv){
  if(argc<3){ std::fprintf(stderr,"usage: e1_ladder_census <shape> <out.csv>\n"); return 2; }
  const std::string path=argv[1], outp=argv[2];
  std::string base=path.substr(path.find_last_of('/')+1);
  base=base.substr(0,base.find_last_of('.'));

  TopoDS_Shape shape;
  std::ofstream csv(outp,std::ios::app);
  if(!readShape(path,shape)||shape.IsNull()){
    csv<<base<<",-,-,-,-,0,loadfail,none,\"\"\n"; return 0;
  }

  std::vector<TopoDS_Shape> solids;
  for(TopExp_Explorer e(shape,TopAbs_SOLID);e.More();e.Next()) solids.push_back(e.Current());
  if(solids.empty()) solids.push_back(shape);

  // Magnitude is a first-order driver, so sweep it properly rather than
  // sampling three points.
  const double fracs[]={0.0005,0.002,0.005,0.01,0.02,0.05};

  for(size_t si=0;si<solids.size();++si){
    const TopoDS_Shape& solid=solids[si];
    Bnd_Box bb; try{BRepBndLib::Add(solid,bb);}catch(const Standard_Failure&){}
    double diag=1.0;
    if(!bb.IsVoid()){ double a,b,c,d,e,f2; bb.Get(a,b,c,d,e,f2);
      diag=std::sqrt((d-a)*(d-a)+(e-b)*(e-b)+(f2-c)*(f2-c)); if(!(diag>0))diag=1.0; }

    TopTools_IndexedMapOfShape F; TopExp::MapShapes(solid,TopAbs_FACE,F);
    const int nF=F.Extent();

    for(int i=1;i<=nF;++i){
      const TopoDS_Face& f=TopoDS::Face(F(i));
      std::string st="Other";
      try{ st=surfName(BRepAdaptor_Surface(f).GetType()); }catch(const Standard_Failure&){}
      gp_Dir nrm; bool haveN=faceNormal(f,nrm);

      for(double fr:fracs){
        for(int sign=1;sign>=-1;sign-=2){
          const double d=sign*fr*diag;
          std::string rung="none", why;
          bool ok=false;

          // ---- rung 1: BRepFeat_MakePrism, planar faces only
          if(st=="Plane" && haveN){
            try{
              BRepFeat_MakePrism mk;
              gp_Dir dir = (d>=0) ? nrm : gp_Dir(-nrm.X(),-nrm.Y(),-nrm.Z());
              mk.Init(solid,f,f,dir,(d>=0)?1:0,Standard_False);
              mk.Perform(std::fabs(d));
              if(mk.IsDone() && acceptable(mk.Shape(),nF,why)){ ok=true; rung="prism"; }
            }catch(const Standard_Failure&){}
          }

          // ---- rung 2: BRepOffset_MakeOffset with a per-face offset
          if(!ok){
            try{
              BRepOffset_MakeOffset mko;
              mko.Initialize(solid,0.0,1e-7,BRepOffset_Skin,Standard_False,Standard_False,
                             GeomAbs_Intersection,Standard_False,Standard_False);
              mko.SetOffsetOnFace(f,d);
              mko.MakeOffsetShape();
              if(mko.IsDone() && acceptable(mko.Shape(),nF,why)){ ok=true; rung="offset"; }
            }catch(const Standard_Failure&){ if(why.empty()) why="exception"; }
          }

          csv<<base<<','<<(si+1)<<",Face"<<i<<','<<st<<','<<fr<<','<<sign<<','
             <<(ok?"success":"fail")<<','<<rung<<",\""<<why<<"\"\n";
          csv.flush();
        }
      }
    }
  }
  std::fprintf(stderr,"%s: done (%zu solids)\n",base.c_str(),solids.size());
  return 0;
}
