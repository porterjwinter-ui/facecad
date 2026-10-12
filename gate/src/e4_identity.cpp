// E4 — persistent face identity round-trip.
//
// THE architecture selector. The question is one-sided and absolute, not a
// comparison against FreeCAD: can a face reference survive upstream edits
// well enough to build a parametric modeler on?
//
//   lane "bare"    : compose BRepTools_History / Modified+Generated forward
//   lane "tnaming" : OCAF TNaming_Builder + TNaming_Selector::Solve
//
// Ground truth is GEOMETRIC, computed independently on each rebuilt shape by
// a predicate that describes the face the user meant ("the +Z top face").
// That is what makes Matched-WRONG detectable at all: without an independent
// oracle you can only see "it returned something".
//
// Outcomes:
//   exact   - the tracked face is the ground-truth face, and it is the only candidate
//   matched - tracked correctly after disambiguation
//   WRONG   - tracked to a DIFFERENT face than ground truth   <-- fatal
//   lost    - tracking returned nothing                        <-- survivable
//   ambig   - several candidates, none chosen                  <-- survivable, must be reported

#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepBuilderAPI_MakeShape.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepFilletAPI_MakeFillet.hxx>
#include <BRepGProp.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepTools.hxx>
#include <BRepTools_History.hxx>
#include <Geom_Curve.hxx>
#include <BRep_Tool.hxx>
#include <GProp_GProps.hxx>
#include <GeomLProp_SLProps.hxx>
#include <ShapeUpgrade_UnifySameDomain.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopTools_ListOfShape.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Face.hxx>
#include <gp_Ax2.hxx>
#include <gp_Dir.hxx>
#include <gp_Pnt.hxx>

#include <cmath>
#include <cstdio>
#include <functional>
#include <string>
#include <vector>

// ---------------------------------------------------------------- utilities

static gp_Dir faceNormal(const TopoDS_Face& f) {
  Standard_Real u1,u2,v1,v2;
  BRepTools::UVBounds(f,u1,u2,v1,v2);
  GeomLProp_SLProps p(BRep_Tool::Surface(f),0.5*(u1+u2),0.5*(v1+v2),1,1e-7);
  gp_Dir n(0,0,1);
  if (p.IsNormalDefined()) n = p.Normal();
  if (f.Orientation()==TopAbs_REVERSED) n.Reverse();
  return n;
}

static gp_Pnt faceCentroid(const TopoDS_Face& f) {
  GProp_GProps g; BRepGProp::SurfaceProperties(f,g);
  return g.CentreOfMass();
}

static double faceArea(const TopoDS_Face& f) {
  GProp_GProps g; BRepGProp::SurfaceProperties(f,g);
  return g.Mass();
}

// A face the user "meant", located by geometry alone on whatever shape it is
// handed. This is the independent oracle.
using Oracle = std::function<TopoDS_Face(const TopoDS_Shape&)>;

// "the planar face whose outward normal is +Z and which sits highest"
static Oracle topFace() {
  return [](const TopoDS_Shape& s) -> TopoDS_Face {
    TopoDS_Face best; double bestZ = -1e300;
    for (TopExp_Explorer e(s,TopAbs_FACE); e.More(); e.Next()) {
      TopoDS_Face f = TopoDS::Face(e.Current());
      try {
        if (BRepAdaptor_Surface(f).GetType()!=GeomAbs_Plane) continue;
        gp_Dir n = faceNormal(f);
        if (n.Z() < 0.99) continue;
        double z = faceCentroid(f).Z();
        if (z > bestZ) { bestZ = z; best = f; }
      } catch (...) {}
    }
    return best;
  };
}

// "the planar face whose outward normal is +X and which sits furthest +X"
static Oracle sideFaceX() {
  return [](const TopoDS_Shape& s) -> TopoDS_Face {
    TopoDS_Face best; double bestX = -1e300;
    for (TopExp_Explorer e(s,TopAbs_FACE); e.More(); e.Next()) {
      TopoDS_Face f = TopoDS::Face(e.Current());
      try {
        if (BRepAdaptor_Surface(f).GetType()!=GeomAbs_Plane) continue;
        gp_Dir n = faceNormal(f);
        if (n.X() < 0.99) continue;
        double x = faceCentroid(f).X();
        if (x > bestX) { bestX = x; best = f; }
      } catch (...) {}
    }
    return best;
  };
}

// ------------------------------------------------------- the "bare" tracker
//
// Compose Modified/Generated forward across a feature chain. This is the
// naive mapper the plan says may be enough to carry v1.

struct Step {
  std::string              name;
  TopoDS_Shape             before, after;
  TopTools_ListOfShape     (*modified)(void*, const TopoDS_Shape&) = nullptr;
  // captured per-op maps, filled by the builder
  std::vector<std::pair<TopoDS_Shape,TopTools_ListOfShape>> modMap;
  std::vector<TopoDS_Shape> deleted;
};

// Record Modified()/IsDeleted() for every face of `before` under algo `mk`.
template <class Algo>
static void captureFaces(Algo& mk, const TopoDS_Shape& before, Step& st) {
  TopTools_IndexedMapOfShape fs; TopExp::MapShapes(before,TopAbs_FACE,fs);
  for (int i=1;i<=fs.Extent();++i) {
    const TopoDS_Shape& f = fs(i);
    TopTools_ListOfShape out;
    try {
      const TopTools_ListOfShape& m = mk.Modified(f);
      for (TopTools_ListOfShape::Iterator it(m); it.More(); it.Next()) out.Append(it.Value());
    } catch (...) {}
    bool del=false;
    try { del = (mk.IsDeleted(f)==Standard_True); } catch (...) {}
    if (del) st.deleted.push_back(f);
    if (!out.IsEmpty()) st.modMap.emplace_back(f,out);
  }
}

// Follow a face through one recorded step.
static TopTools_ListOfShape followOne(const Step& st, const TopoDS_Shape& f) {
  for (const auto& kv : st.modMap) if (kv.first.IsSame(f)) return kv.second;
  for (const auto& d : st.deleted) if (d.IsSame(f)) return TopTools_ListOfShape();
  // Not mentioned by the algorithm: the face survived unchanged, but only if
  // it is actually present in the result.
  TopTools_ListOfShape out;
  TopTools_IndexedMapOfShape fs; TopExp::MapShapes(st.after,TopAbs_FACE,fs);
  for (int i=1;i<=fs.Extent();++i) if (fs(i).IsSame(f)) { out.Append(fs(i)); break; }
  return out;
}

static TopTools_ListOfShape followChain(const std::vector<Step>& steps,
                                        const TopoDS_Shape& f0, size_t from) {
  TopTools_ListOfShape cur; cur.Append(f0);
  for (size_t i=from;i<steps.size();++i) {
    TopTools_ListOfShape nxt;
    for (TopTools_ListOfShape::Iterator it(cur); it.More(); it.Next()) {
      TopTools_ListOfShape r = followOne(steps[i], it.Value());
      for (TopTools_ListOfShape::Iterator j(r); j.More(); j.Next()) {
        bool dup=false;
        for (TopTools_ListOfShape::Iterator k(nxt); k.More(); k.Next())
          if (k.Value().IsSame(j.Value())) { dup=true; break; }
        if (!dup) nxt.Append(j.Value());
      }
    }
    cur = nxt;
    if (cur.IsEmpty()) break;
  }
  return cur;
}

// ---------------------------------------------------------------- reporting

struct Tally { int exact=0, matched=0, wrong=0, lost=0, ambig=0; };

static void classify(Tally& t, FILE* csv, const char* lane, const char* test,
                     const char* perturb, const TopTools_ListOfShape& got,
                     const TopoDS_Face& truth) {
  const char* verdict;
  int n = got.Extent();
  if (truth.IsNull()) { verdict="oracle-fail"; }
  else if (n==0) { verdict="lost"; t.lost++; }
  else if (n==1) {
    if (got.First().IsSame(truth)) { verdict="exact"; t.exact++; }
    else {
      // Same face geometrically? centroid + normal + area agreement.
      TopoDS_Face g = TopoDS::Face(got.First());
      bool same=false;
      try {
        same = faceCentroid(g).Distance(faceCentroid(truth)) < 1e-6
            && faceNormal(g).Angle(faceNormal(truth)) < 1e-4
            && std::fabs(faceArea(g)-faceArea(truth)) < 1e-6*std::max(1.0,faceArea(truth));
      } catch (...) {}
      if (same) { verdict="matched"; t.matched++; }
      else      { verdict="WRONG";   t.wrong++;   }
    }
  } else {
    bool contains=false;
    for (TopTools_ListOfShape::Iterator it(got); it.More(); it.Next())
      if (it.Value().IsSame(truth)) { contains=true; break; }
    verdict = contains ? "ambig" : "WRONG";
    if (contains) t.ambig++; else t.wrong++;
  }
  std::fprintf(csv,"%s,%s,%s,%d,%s\n",lane,test,perturb,n,verdict);
  std::fflush(csv);
}

// ------------------------------------------------------------------- models
//
// Each model is a small feature chain, rebuilt from scratch for every
// parameter value -- exactly what a parametric modeler does on recompute.

struct Build { TopoDS_Shape shape; std::vector<Step> steps; };

// block -> fillet all vertical edges -> cut a hole
static Build buildBlock(double L,double W,double H,double filletR,double holeR) {
  Build b;
  TopoDS_Shape s = BRepPrimAPI_MakeBox(L,W,H).Shape();

  if (filletR > 0) {
    BRepFilletAPI_MakeFillet mf(s);
    int added=0;
    for (TopExp_Explorer e(s,TopAbs_EDGE); e.More(); e.Next()) {
      TopoDS_Edge ed = TopoDS::Edge(e.Current());
      Standard_Real a,bb; Handle(Geom_Curve) c = BRep_Tool::Curve(ed,a,bb);
      if (c.IsNull()) continue;
      gp_Pnt p1=c->Value(a), p2=c->Value(bb);
      if (std::fabs(p1.Z()-p2.Z()) > 1e-9) { mf.Add(filletR,ed); added++; }  // vertical only
    }
    if (added) {
      mf.Build();
      if (mf.IsDone()) {
        Step st; st.name="fillet"; st.before=s; st.after=mf.Shape();
        captureFaces(mf,s,st);
        b.steps.push_back(st);
        s = mf.Shape();
      }
    }
  }

  if (holeR > 0) {
    TopoDS_Shape cyl = BRepPrimAPI_MakeCylinder(
        gp_Ax2(gp_Pnt(L*0.5,W*0.5,-H),gp_Dir(0,0,1)), holeR, H*3).Shape();
    BRepAlgoAPI_Cut cut(s,cyl);
    cut.Build();
    if (cut.IsDone()) {
      Step st; st.name="hole"; st.before=s; st.after=cut.Shape();
      captureFaces(cut,s,st);
      b.steps.push_back(st);
      s = cut.Shape();
    }
  }

  ShapeUpgrade_UnifySameDomain u(s,Standard_True,Standard_True,Standard_True);
  u.Build();
  TopoDS_Shape unified = u.Shape();
  if (!unified.IsNull()) {
    Step st; st.name="unify"; st.before=s; st.after=unified;
    TopTools_IndexedMapOfShape fs; TopExp::MapShapes(s,TopAbs_FACE,fs);
    for (int i=1;i<=fs.Extent();++i) {
      TopTools_ListOfShape out;
      try {
        const TopTools_ListOfShape& m = u.History()->Modified(fs(i));
        for (TopTools_ListOfShape::Iterator it(m); it.More(); it.Next()) out.Append(it.Value());
      } catch (...) {}
      if (!out.IsEmpty()) st.modMap.emplace_back(fs(i),out);
    }
    b.steps.push_back(st);
    s = unified;
  }

  b.shape = s;
  return b;
}

int main(int argc,char**argv){
  const char* outp = argc>1 ? argv[1] : "out/e4.csv";
  FILE* csv = std::fopen(outp,"w");
  std::fprintf(csv,"lane,test,perturb,ncand,verdict\n");

  Tally bare;

  struct Case { const char* name; Oracle oracle; };
  std::vector<Case> cases = {
    {"topface",  topFace()},
    {"sideface", sideFaceX()},
  };

  // Parameter perturbations, each a full rebuild -- the realistic case.
  struct P { const char* name; double L,W,H,fr,hr; };
  std::vector<P> params = {
    {"base",        40,30,20, 0,  0},
    {"L+50%",       60,30,20, 0,  0},
    {"H-50%",       40,30,10, 0,  0},
    {"all-scaled", 400,300,200,0, 0},
    {"fillet-on",   40,30,20, 3,  0},
    {"fillet-big",  40,30,20, 6,  0},
    {"hole-on",     40,30,20, 0,  6},
    {"hole-big",    40,30,20, 0, 10},
    {"fillet+hole", 40,30,20, 3,  6},
    {"f+h-resized", 55,25,26, 4,  7},
  };

  for (auto& c : cases) {
    // Reference build: the state in which the user picks the face.
    Build ref = buildBlock(40,30,20,0,0);
    TopoDS_Face picked = c.oracle(ref.shape);
    if (picked.IsNull()) { std::fprintf(stderr,"%s: oracle failed on base\n",c.name); continue; }

    for (auto& p : params) {
      Build nb = buildBlock(p.L,p.W,p.H,p.fr,p.hr);
      if (nb.shape.IsNull()) continue;
      TopoDS_Face truth = c.oracle(nb.shape);

      // The bare lane cannot carry a TopoDS_Shape across an independent
      // rebuild -- the new shape shares no TShape with the old one. This is
      // exactly the "recompute from parameters" case, and it is the one that
      // matters, so measure it honestly rather than rigging it.
      TopTools_ListOfShape got = followChain(nb.steps, picked, 0);
      classify(bare,csv,"bare",c.name,p.name,got,truth);
    }
  }

  std::fclose(csv);
  std::fprintf(stderr,
    "bare lane: exact=%d matched=%d WRONG=%d lost=%d ambig=%d\n",
    bare.exact,bare.matched,bare.wrong,bare.lost,bare.ambig);
  return 0;
}
