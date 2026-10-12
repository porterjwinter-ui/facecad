// E4 — identity round-trip against GENERATIVE naming.
//
// The bare-BRepTools_History lane scored 0/20 (everything Lost), including
// on an unperturbed rebuild, because TopoDS_Shape identity does not survive
// a recompute at all. This measures the replacement: names derived from the
// feature graph, which IS stable across rebuilds.
//
// Ground truth is an independent geometric oracle evaluated on each rebuilt
// body, so Matched-WRONG is detectable rather than invisible.

#include "../../src/kernel/Features.hpp"

#include <BRepAdaptor_Surface.hxx>
#include <BRepGProp.hxx>
#include <BRepTools.hxx>
#include <BRep_Tool.hxx>
#include <GProp_GProps.hxx>
#include <GeomLProp_SLProps.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>

#include <cmath>
#include <gp_Ax1.hxx>
#include <cstdio>
#include <functional>
#include <string>
#include <vector>

using namespace fc;

static gp_Dir nrm(const TopoDS_Face& f) {
  Standard_Real u1,u2,v1,v2;
  BRepTools::UVBounds(f,u1,u2,v1,v2);
  GeomLProp_SLProps p(BRep_Tool::Surface(f),0.5*(u1+u2),0.5*(v1+v2),1,1e-7);
  gp_Dir n(0,0,1);
  if (p.IsNormalDefined()) n = p.Normal();
  if (f.Orientation()==TopAbs_REVERSED) n.Reverse();
  return n;
}
static gp_Pnt ctr(const TopoDS_Face& f){ GProp_GProps g; BRepGProp::SurfaceProperties(f,g); return g.CentreOfMass(); }
static double area(const TopoDS_Face& f){ GProp_GProps g; BRepGProp::SurfaceProperties(f,g); return g.Mass(); }

using Oracle = std::function<TopoDS_Face(const TopoDS_Shape&)>;

// "the highest planar face pointing +Z"
static Oracle planarExtreme(double nx,double ny,double nz,int axis,bool maxSide){
  return [=](const TopoDS_Shape& s)->TopoDS_Face{
    TopoDS_Face best; double bestV = maxSide ? -1e300 : 1e300;
    for(TopExp_Explorer e(s,TopAbs_FACE);e.More();e.Next()){
      TopoDS_Face f=TopoDS::Face(e.Current());
      try{
        if(BRepAdaptor_Surface(f).GetType()!=GeomAbs_Plane) continue;
        gp_Dir n=nrm(f);
        if(n.Dot(gp_Dir(nx,ny,nz)) < 0.99) continue;
        gp_Pnt c=ctr(f);
        double v = axis==0?c.X():axis==1?c.Y():c.Z();
        if(maxSide ? (v>bestV) : (v<bestV)){bestV=v;best=f;}
      }catch(...){}
    }
    return best;
  };
}

// The hole wall: the cylindrical face whose axis runs through the block
// centre in XY. Radius alone is NOT a valid discriminator -- a 3mm fillet is
// also a cylinder, and a smaller one than a 6mm hole, which is precisely how
// a lazy oracle manufactures a false "WRONG".
static Oracle holeWall(double cx,double cy){
  return [=](const TopoDS_Shape& s)->TopoDS_Face{
    TopoDS_Face best; double bestD=1e300;
    for(TopExp_Explorer e(s,TopAbs_FACE);e.More();e.Next()){
      TopoDS_Face f=TopoDS::Face(e.Current());
      try{
        BRepAdaptor_Surface sa(f);
        if(sa.GetType()!=GeomAbs_Cylinder) continue;
        gp_Ax1 ax=sa.Cylinder().Axis();
        if(std::fabs(ax.Direction().Z())<0.99) continue;   // must be a Z bore
        gp_Pnt loc=ax.Location();
        double d=std::hypot(loc.X()-cx,loc.Y()-cy);
        if(d<bestD){bestD=d;best=f;}
      }catch(...){}
    }
    return best;
  };
}

// ---- the model under test: box -> fillet vertical edges -> cut a hole ----

static bool verticalEdge(const TopoDS_Shape& e){
  Standard_Real a,b;
  Handle(Geom_Curve) c = BRep_Tool::Curve(TopoDS::Edge(e),a,b);
  if(c.IsNull()) return false;
  gp_Pnt p1=c->Value(a), p2=c->Value(b);
  return std::fabs(p1.Z()-p2.Z()) > 1e-9
      && std::fabs(p1.X()-p2.X()) < 1e-9
      && std::fabs(p1.Y()-p2.Y()) < 1e-9;
}

struct Params { double L,W,H,fr,hr; };

static Body build(const Params& p){
  Body b = makeBox(1, p.L, p.W, p.H);
  if (p.fr > 0) {
    Body f = filletEdges(2, b, p.fr, verticalEdge);
    if (!f.isNull()) b = f;
  }
  if (p.hr > 0) {
    Body tool = makeCylinder(3, gp_Ax2(gp_Pnt(p.L*0.5,p.W*0.5,-p.H), gp_Dir(0,0,1)),
                             p.hr, p.H*3);
    Body c = cut(4, b, tool);
    if (!c.isNull()) b = c;
  }
  return b;
}

struct Tally { int exact=0,matched=0,wrong=0,lost=0,ambig=0; };

static void check(Tally& t, FILE* csv, const char* test, const char* perturb,
                  const Body& nb, const ElementKey& key, const Oracle& oracle){
  TopoDS_Face truth = oracle(nb.shape());
  Resolved r = nb.resolve(key);
  const char* v;
  if (truth.IsNull()) { v="oracle-fail"; }
  else if (r.conf==Confidence::Lost || r.shapes.empty()) { v="lost"; t.lost++; }
  else if (r.shapes.size()>1) {
    bool has=false;
    for(auto& s:r.shapes) if(s.IsSame(truth)) has=true;
    if(has){v="ambig";t.ambig++;} else {v="WRONG";t.wrong++;}
  } else {
    TopoDS_Face g=TopoDS::Face(r.one());
    if (g.IsSame(truth)) { v="exact"; t.exact++; }
    else {
      bool same=false;
      try{ same = ctr(g).Distance(ctr(truth))<1e-6
                && nrm(g).Angle(nrm(truth))<1e-4
                && std::fabs(area(g)-area(truth))<1e-6*std::max(1.0,area(truth)); }catch(...){}
      if(same){v="matched";t.matched++;} else {v="WRONG";t.wrong++;}
    }
  }
  std::fprintf(csv,"generative,%s,%s,%zu,%s\n",test,perturb,r.shapes.size(),v);
  std::fflush(csv);
}

int main(int argc,char**argv){
  const char* outp = argc>1?argv[1]:"out/e4gen.csv";
  FILE* csv=std::fopen(outp,"w");
  std::fprintf(csv,"lane,test,perturb,ncand,verdict\n");

  // The face the user picks, named once on the reference build. Its KEY is
  // what a feature would persist -- not a shape, not an ordinal.
  struct Case { const char* name; ElementKey key; Oracle oracle; };

  const Params base{40,30,20,0,0};
  Body ref = build(base);

  ElementKey topKey;  ref.keyOf(planarExtreme(0,0,1,2,true)(ref.shape()),  topKey);
  ElementKey xmaxKey; ref.keyOf(planarExtreme(1,0,0,0,true)(ref.shape()), xmaxKey);

  std::vector<Case> cases = {
    {"topface",  topKey,  planarExtreme(0,0,1,2,true)},
    {"xmaxface", xmaxKey, planarExtreme(1,0,0,0,true)},
  };

  std::vector<std::pair<const char*,Params>> perturbs = {
    {"identical",   {40,30,20, 0, 0}},
    {"L+50%",       {60,30,20, 0, 0}},
    {"H-50%",       {40,30,10, 0, 0}},
    {"scaled-10x", {400,300,200,0, 0}},
    {"tiny-0.1x",   { 4, 3, 2, 0, 0}},
    {"fillet-on",   {40,30,20, 3, 0}},
    {"fillet-big",  {40,30,20, 6, 0}},
    {"hole-on",     {40,30,20, 0, 6}},
    {"hole-big",    {40,30,20, 0,10}},
    {"fillet+hole", {40,30,20, 3, 6}},
    {"f+h-resized", {55,25,26, 4, 7}},
    {"f+h-scaled",  {400,300,200,30,60}},
  };

  Tally t;
  for (auto& c : cases) {
    for (auto& p : perturbs) {
      Body nb = build(p.second);
      if (nb.isNull()) { std::fprintf(csv,"generative,%s,%s,0,build-fail\n",c.name,p.first); continue; }
      check(t,csv,c.name,p.first,nb,c.key,c.oracle);
    }
  }

  // The hole wall exists only once a hole does, so it is named on a build
  // that has one and then chased through hole edits.
  {
    Body h = build({40,30,20,0,6});
    ElementKey wallKey;
    if (h.keyOf(holeWall(20,15)(h.shape()), wallKey)) {
      for (auto& p : std::vector<std::pair<const char*,Params>>{
             {"hole-identical",{40,30,20,0, 6}},
             {"hole-r+66%",    {40,30,20,0,10}},
             {"hole-block-big",{60,45,30,0, 6}},
             {"hole+fillet",   {40,30,20,3, 6}},
             {"hole-scaled",   {400,300,200,0,60}}}) {
        Body nb = build(p.second);
        if (nb.isNull()) { std::fprintf(csv,"generative,holewall,%s,0,build-fail\n",p.first); continue; }
        check(t,csv,"holewall",p.first,nb,wallKey,
              holeWall(p.second.L*0.5, p.second.W*0.5));
      }
    } else {
      std::fprintf(stderr,"hole wall not named on reference build\n");
    }
  }

  // ---- adversarial: a feature that SPLITS the tracked face -------------
  //
  // This is where persistent naming actually fails in real systems. A rib
  // fused across the top face turns one face into two; a scheme that picks
  // by iteration order will silently bind to the wrong half when the rib
  // moves. Correct behaviour is Ambiguous (report both) or a stable choice
  // grounded in geometry -- never a silent wrong answer.
  {
    auto buildRibbed = [](double L,double W,double H,double ribX,double ribW)->Body{
      Body b = makeBox(1,L,W,H);
      Body rib = makeBox(5, ribW, W, H*0.3, gp_Pnt(ribX,0,H));
      Body f = fuse(6,b,rib);
      return f.isNull()? Body() : f;
    };

    Body r0 = buildRibbed(40,30,20, 18, 4);
    if (!r0.isNull()) {
      // Name the LEFT portion of the split top face.
      Oracle leftTop = [](const TopoDS_Shape& s)->TopoDS_Face{
        TopoDS_Face best; double bestX=1e300;
        for(TopExp_Explorer e(s,TopAbs_FACE);e.More();e.Next()){
          TopoDS_Face f=TopoDS::Face(e.Current());
          try{
            if(BRepAdaptor_Surface(f).GetType()!=GeomAbs_Plane) continue;
            if(nrm(f).Z()<0.99) continue;
            gp_Pnt c=ctr(f);
            if(c.Z()<1.0) continue;                 // top band only
            if(c.X()<bestX){bestX=c.X();best=f;}
          }catch(...){}
        }
        return best;
      };
      ElementKey leftKey;
      if (r0.keyOf(leftTop(r0.shape()), leftKey)) {
        struct RP{const char* n; double L,W,H,x,w;};
        for (auto& p : std::vector<RP>{
               {"rib-identical", 40,30,20,18,4},
               {"rib-moved",     40,30,20,10,4},
               {"rib-wider",     40,30,20,18,8},
               {"rib-block-big", 60,45,30,27,6},
               {"rib-far-left",  40,30,20, 4,4}}) {
          Body nb = buildRibbed(p.L,p.W,p.H,p.x,p.w);
          if (nb.isNull()) { std::fprintf(csv,"generative,ribsplit,%s,0,build-fail\n",p.n); continue; }
          check(t,csv,"ribsplit",p.n,nb,leftKey,leftTop);
        }
      } else {
        std::fprintf(stderr,"rib: left-top face not named\n");
      }
    } else {
      std::fprintf(stderr,"rib: base build failed\n");
    }
  }

  std::fclose(csv);
  const int n = t.exact+t.matched+t.wrong+t.lost+t.ambig;
  std::fprintf(stderr,
    "generative: exact=%d matched=%d WRONG=%d lost=%d ambig=%d  (n=%d)\n"
    "  correct        %.1f%%\n  WRONG (fatal)  %.1f%%\n  lost           %.1f%%\n",
    t.exact,t.matched,t.wrong,t.lost,t.ambig,n,
    n?100.0*(t.exact+t.matched)/n:0.0, n?100.0*t.wrong/n:0.0, n?100.0*t.lost/n:0.0);
  return 0;
}
