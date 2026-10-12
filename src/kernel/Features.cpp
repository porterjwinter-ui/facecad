#include "Features.hpp"
#include <BRepBuilderAPI_NurbsConvert.hxx>
#include <Geom_Curve.hxx>
#include <Geom2d_Curve.hxx>
#include <GeomAPI.hxx>
#include <BRepTools_Modifier.hxx>
#include <BRepTools_GTrsfModification.hxx>
#include <BRepTools_History.hxx>
#include <GeomLib_IsPlanarSurface.hxx>
#include "Watch.hpp"
#include <TopoDS_Shell.hxx>
#include <TopoDS_Wire.hxx>
#include <BRepBuilderAPI_Sewing.hxx>
#include <BRepTools_WireExplorer.hxx>
#include <TopoDS_Solid.hxx>
#include <BRepBuilderAPI_MakeSolid.hxx>
#include <BRepOffsetAPI_MakeOffsetShape.hxx>
#include <Standard_ErrorHandler.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <BRepFill_Filling.hxx>
#include <TopTools_HSequenceOfShape.hxx>
#include <ShapeAnalysis_FreeBounds.hxx>
#include <map>
#include <set>
#include <BRepTopAdaptor_FClass2d.hxx>
#include <TColgp_HArray1OfPnt2d.hxx>
#include <Geom2dAPI_Interpolate.hxx>
#include <Geom2d_BSplineCurve.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepLib.hxx>
#include <gp_Lin.hxx>
#include <ElCLib.hxx>
#include <BRepGProp_Face.hxx>
#include <BRepAdaptor_Curve2d.hxx>
#include "Identity.inl"
#include <BRepAdaptor_CompCurve.hxx>
#include "SketchShape.hpp"
#include <memory>
#include <gp_Cylinder.hxx>
#include <BRepAlgoAPI_BooleanOperation.hxx>
#include <BRepOffsetAPI_MakePipeShell.hxx>
#include <BRepPrimAPI_MakeRevol.hxx>
#include <BRepTools_ReShape.hxx>
#include <ElSLib.hxx>
#include <Geom2d_Line.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom_BSplineSurface.hxx>
#include <Geom_Circle.hxx>
#include <Geom_Line.hxx>
#include <Poly_Polygon3D.hxx>
#include <Poly_PolygonOnTriangulation.hxx>
#include <Poly_Triangulation.hxx>
#include <TColStd_Array1OfInteger.hxx>
#include <TColStd_Array1OfReal.hxx>
#include <TColgp_Array1OfPnt.hxx>
#include <TColgp_Array2OfPnt.hxx>
#include <TopTools_DataMapOfShapeShape.hxx>
#include <gp_Circ.hxx>
#include <tuple>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <Geom_Plane.hxx>
#include <BRepFeat_MakeLinearForm.hxx>
#include <functional>
#include <TopTools_ListOfShape.hxx>   // the list and its iterator (OCCT 8 dropped the iterator's own header)
#include <BRepClass3d_SolidClassifier.hxx>
#include <BRepClass_FaceClassifier.hxx>
#include <BRepFeat_SplitShape.hxx>
#include <BRepAlgoAPI_Splitter.hxx>
#include <BRepAlgoAPI_Section.hxx>
#include <BRepAlgoAPI_Defeaturing.hxx>

#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <TopTools_ListOfShape.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_Copy.hxx>
#include <Bnd_Box.hxx>
#include <BRepBndLib.hxx>
#include <gp_GTrsf.hxx>
#include <BRepBuilderAPI_GTransform.hxx>
#include <BRepOffsetAPI_DraftAngle.hxx>
#include <BRepAlgoAPI_Common.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepFeat_MakePrism.hxx>
#include <BRepFilletAPI_MakeChamfer.hxx>
#include <BRepFilletAPI_MakeFillet.hxx>
#include <BRepOffset_MakeOffset.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeWedge.hxx>
#include <BRepPrimAPI_MakeCone.hxx>
#include <BRepPrimAPI_MakeTorus.hxx>
#include <BRepPrimAPI_MakeSphere.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepTools.hxx>
#include <BRep_Tool.hxx>
#include <BRep_Builder.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Iterator.hxx>
#include <GeomLProp_SLProps.hxx>
#include <ShapeUpgrade_UnifySameDomain.hxx>
#include <ShapeCustom.hxx>
#include <GeomAPI_ProjectPointOnSurf.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_IndexedDataMapOfShapeListOfShape.hxx>
#include <TopTools_DataMapOfShapeInteger.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Vertex.hxx>

#include <BRepAlgo_Image.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepOffsetAPI_MakeThickSolid.hxx>
#include <gp_Ax2.hxx>
#include <gp_Trsf.hxx>
#include <gp_Vec.hxx>
#include <BRepGProp.hxx>
#include <GProp_GProps.hxx>
#include <Precision.hxx>
#include <Standard_Failure.hxx>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <string>

namespace fc {
namespace {

ElementKey primKey(FeatureId f, std::uint32_t role) {
  ElementKey k;
  k.feature = f; k.kind = Kind::Face; k.prov = Provenance::Primitive; k.seed = role;
  return k;
}

gp_Dir normalAt(const TopoDS_Face& f) {
  Standard_Real u1,u2,v1,v2;
  BRepTools::UVBounds(f,u1,u2,v1,v2);
  GeomLProp_SLProps p(BRep_Tool::Surface(f),0.5*(u1+u2),0.5*(v1+v2),1,1e-7);
  gp_Dir n(0,0,1);
  if (p.IsNormalDefined()) n = p.Normal();
  if (f.Orientation()==TopAbs_REVERSED) n.Reverse();
  return n;
}

// Unify coplanar/cosurface splits left behind by booleans. Mandatory: see
// the header comment and E1's L-bracket result.
TopoDS_Shape unify(const TopoDS_Shape& s, ShapeUpgrade_UnifySameDomain& u) {
  return unifySafely(s, u);
}


// Several algorithms run one after the other, seen by FeatureBuilder::carry
// as one. Each step maps a shape to its images: false when it was deleted,
// an empty list when it came through untouched.
struct HistoryChain {
  using Step = std::function<bool(const TopoDS_Shape&, TopTools_ListOfShape&)>;
  std::vector<Step> steps;
  TopTools_ListOfShape out;
  Standard_Boolean IsDeleted(const TopoDS_Shape&) { return Standard_False; }
  const TopTools_ListOfShape& Modified(const TopoDS_Shape& s) {
    std::vector<TopoDS_Shape> cur{s};
    auto add = [](std::vector<TopoDS_Shape>& v, const TopoDS_Shape& x) {
      for (const auto& y : v) if (y.IsSame(x)) return;
      v.push_back(x);
    };
    for (auto& step : steps) {
      std::vector<TopoDS_Shape> next;
      for (const auto& c : cur) {
        TopTools_ListOfShape m;
        bool alive = true;
        try { alive = step(c, m); } catch (...) { m.Clear(); }
        if (!alive) continue;
        if (m.IsEmpty()) add(next, c);
        else for (TopTools_ListOfShape::Iterator it(m); it.More(); it.Next()) add(next, it.Value());
      }
      cur = std::move(next);
    }
    out.Clear();
    for (const auto& c : cur) out.Append(c);
    if (out.Extent() == 1 && out.First().IsSame(s)) out.Clear();   // untouched
    return out;
  }
  template <class Algo> static Step of(Algo& a) {
    return [&a](const TopoDS_Shape& s, TopTools_ListOfShape& m) {
      if (a.IsDeleted(s)) return false;
      m = a.Modified(s);
      return true;
    };
  }
};

void nameRest(FeatureBuilder& b, FeatureId id, const TopoDS_Shape& out, std::uint64_t salt);

// What the kernel lists as having come of one thing, in the order of where
// the pieces are. Its own order follows where they sit in memory: "the first
// one" was a different piece from one build to the next, and where the first
// is given the plain name, so was the name.
std::vector<TopoDS_Shape> inPlaceOrder(const TopTools_ListOfShape& l) {
  std::vector<TopoDS_Shape> faces, rest;
  for (TopTools_ListOfShape::Iterator it(l); it.More(); it.Next())
    (it.Value().ShapeType() == TopAbs_FACE ? faces : rest).push_back(it.Value());
  if (faces.size() > 1) sortByPlace(faces);
  faces.insert(faces.end(), rest.begin(), rest.end());
  return faces;
}

// Whether what a join made still holds a piece that went into it: the middle
// of the piece's bounds lies within the bounds of the whole. (A coarse test,
// and meant to be: it is there to notice a piece the kernel has dropped
// altogether.)
bool holdsMiddleOf(const TopoDS_Shape& whole, const TopoDS_Shape& piece) {
  Bnd_Box w, p;
  BRepBndLib::Add(whole, w);
  BRepBndLib::Add(piece, p);
  if (p.IsVoid()) return true;
  if (w.IsVoid()) return false;
  Standard_Real x0, y0, z0, x1, y1, z1;
  p.Get(x0, y0, z0, x1, y1, z1);
  w.Enlarge(1e-6);
  return !w.IsOut(gp_Pnt((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2));
}

// A point of the face proper -- its middle can lie in a hole -- and the
// normal there, out of the material.
bool pointIn(const TopoDS_Face& f, gp_Pnt& p, gp_Dir& n) {
  try {
    double u0, u1, v0, v1;
    BRepTools::UVBounds(f, u0, u1, v0, v1);
    BRepTopAdaptor_FClass2d inside(f, 1e-7);
    BRepGProp_Face gf(f);
    for (int k = 2; k <= 9; ++k)                 // finer and finer until one lands on the face
      for (int i = 1; i < k; ++i)
        for (int j = 1; j < k; ++j) {
          const gp_Pnt2d uv(u0 + (u1 - u0) * i / k, v0 + (v1 - v0) * j / k);
          if (inside.Perform(uv) != TopAbs_IN) continue;
          gp_Vec nv;
          gf.Normal(uv.X(), uv.Y(), p, nv);
          if (nv.Magnitude() < 1e-12) continue;
          n = gp_Dir(nv);
          return true;
        }
    // A face too narrow for any of those to land on -- the rim of a
    // thin-walled shell is a ring two millimetres wide round a hole the size
    // of the part: a point just in from the middle of one of its edges.
    const double span = std::max(u1 - u0, v1 - v0);
    for (TopExp_Explorer e(f, TopAbs_EDGE); e.More(); e.Next()) {
      const TopoDS_Edge edge = TopoDS::Edge(e.Current());
      if (BRep_Tool::Degenerated(edge)) continue;
      BRepAdaptor_Curve2d c(edge, f);
      gp_Pnt2d at;
      gp_Vec2d t;
      c.D1(0.5 * (c.FirstParameter() + c.LastParameter()), at, t);
      if (t.Magnitude() < 1e-12) continue;
      const gp_Vec2d across(-t.Y() / t.Magnitude(), t.X() / t.Magnitude());
      for (double d : {1e-2, 1e-3, 1e-4})
        for (double way : {1.0, -1.0}) {
          const gp_Pnt2d uv = at.Translated(across * (way * d * span));
          if (inside.Perform(uv) != TopAbs_IN) continue;
          gp_Vec nv;
          gf.Normal(uv.X(), uv.Y(), p, nv);
          if (nv.Magnitude() < 1e-12) continue;
          n = gp_Dir(nv);
          return true;
        }
    }
  } catch (const Standard_Failure&) {}
  return false;
}

// Whether a face moved `dist` from `p` along `n` took the material with it:
// half way along there is material now if it moved out, and none if it moved
// in. A solid measured before and after would say the same, but on a part
// full of free-form faces that takes minutes.
bool materialFollowed(const TopoDS_Shape& s, const gp_Pnt& p, const gp_Dir& n, double dist) {
  try {
    TopoDS_Shape solid = s;
    if (s.ShapeType() == TopAbs_SHELL) {
      if (!BRep_Tool::IsClosed(s)) return true;          // a surface: nothing to be inside of
      BRepBuilderAPI_MakeSolid ms(TopoDS::Shell(s));
      if (!ms.IsDone()) return false;
      TopoDS_Solid so = ms.Solid();
      BRepLib::OrientClosedSolid(so);
      solid = so;
    } else if (!TopExp_Explorer(s, TopAbs_SOLID).More()) return true;
    BRepClass3d_SolidClassifier where(solid, p.Translated(gp_Vec(n) * (0.5 * dist)), 1e-7);
    return where.State() == (dist > 0 ? TopAbs_IN : TopAbs_OUT);
  } catch (const Standard_Failure&) { return false; }
}

int faceCountOf(const TopoDS_Shape& s) {
  TopTools_IndexedMapOfShape m;
  TopExp::MapShapes(s, TopAbs_FACE, m);
  return m.Extent();
}

// The face as it sits in the solid: a face handed around on its own can have
// lost the orientation that says which side the material is on.
TopoDS_Face inPlace(const TopoDS_Shape& whole, const TopoDS_Face& f) {
  for (TopExp_Explorer x(whole, TopAbs_FACE); x.More(); x.Next())
    if (x.Current().IsSame(f)) return TopoDS::Face(x.Current());
  return f;
}

// Two faces lying on one and the same surface.
bool sameSurface(const TopoDS_Face& a, const TopoDS_Face& b) {
  try {
    BRepAdaptor_Surface sa(a), sb(b);
    auto freeForm = [](GeomAbs_SurfaceType t) {
      return t != GeomAbs_Plane && t != GeomAbs_Cylinder && t != GeomAbs_Cone && t != GeomAbs_Sphere && t != GeomAbs_Torus;
    };
    if (freeForm(sa.GetType()) && freeForm(sb.GetType())) {
      // The very same surface -- or the same shape of surface under another
      // description: a face the local offset leaves alone comes back on "an
      // offset, by nothing, of" a copy of the surface it was on. Points of
      // the one lie on the other.
      if (BRep_Tool::Surface(a) == BRep_Tool::Surface(b)) return true;
      double u0, u1, v0, v1;
      BRepTools::UVBounds(a, u0, u1, v0, v1);
      const Handle(Geom_Surface) other = BRep_Tool::Surface(b);
      for (const auto& [fu, fv] : {std::pair<double, double>{0.3, 0.3}, {0.5, 0.6}, {0.7, 0.4}}) {
        GeomAPI_ProjectPointOnSurf foot(sa.Value(u0 + (u1 - u0) * fu, v0 + (v1 - v0) * fv), other);
        if (foot.NbPoints() < 1 || foot.LowerDistance() > 1e-6) return false;
      }
      return true;
    }
    if (sa.GetType() != sb.GetType()) return false;
    const double tol = 1e-6, ang = 1e-9;
    // One line, whichever way along it each axis points: the wall of a hole
    // in a mirrored body, made longer by the kernel, comes back on the same
    // cylinder with its axis the other way round -- and was not "the same
    // surface", so the wall lost its name.
    auto oneLine = [&](const gp_Ax1& l, const gp_Ax1& r) { return l.IsCoaxial(r, ang, tol) || l.IsCoaxial(r.Reversed(), ang, tol); };
    switch (sa.GetType()) {
      case GeomAbs_Plane:
        return sa.Plane().Axis().Direction().IsParallel(sb.Plane().Axis().Direction(), ang) &&
               sa.Plane().Distance(sb.Plane().Location()) < tol;
      case GeomAbs_Cylinder:
        return std::fabs(sa.Cylinder().Radius() - sb.Cylinder().Radius()) < tol &&
               oneLine(sa.Cylinder().Axis(), sb.Cylinder().Axis());
      case GeomAbs_Cone:
        return std::fabs(std::fabs(sa.Cone().SemiAngle()) - std::fabs(sb.Cone().SemiAngle())) < ang &&
               oneLine(sa.Cone().Axis(), sb.Cone().Axis()) &&
               sa.Cone().Apex().Distance(sb.Cone().Apex()) < tol;
      case GeomAbs_Sphere:
        return std::fabs(sa.Sphere().Radius() - sb.Sphere().Radius()) < tol &&
               sa.Sphere().Location().Distance(sb.Sphere().Location()) < tol;
      case GeomAbs_Torus:
        return std::fabs(sa.Torus().MajorRadius() - sb.Torus().MajorRadius()) < tol &&
               std::fabs(sa.Torus().MinorRadius() - sb.Torus().MinorRadius()) < tol &&
               oneLine(sa.Torus().Axis(), sb.Torus().Axis()) &&
               sa.Torus().Location().Distance(sb.Torus().Location()) < tol;
      default:
        return BRep_Tool::Surface(a) == BRep_Tool::Surface(b);
    }
  } catch (const Standard_Failure&) { return false; }
}

// Has this name come through onto the shape being built: itself, on a face
// that is in it, or as the pieces it was cut into (which are named as its
// pieces)? A name that only seems found because others of its family are
// there has not -- the patch where three rounds meet is of the family of
// those rounds, one piece of a split face of the family of the other -- and
// nor has one the algorithm says went to a face that is not in what it made.
//
// Pieces it was cut into by THIS operation, that is: pieces `prev` already
// had beside the face itself (an earlier cut took a corner off it, say) do
// not account for the face having gone missing now.
bool cameThrough(const FeatureBuilder& b, const ElementKey& k, const TopTools_IndexedMapOfShape& resultFaces,
                 const std::vector<ElementKey>& carried, const Body& prev) {
  const Resolved has = b.body().resolve(k);
  if (has.conf == Confidence::Lost) return false;
  if (has.conf == Confidence::Exact) return !has.shapes.empty() && resultFaces.Contains(has.one());
  for (const auto& c : carried) {
    if (c.kind != Kind::Face || c.parent != k.hash()) continue;
    if (prev.resolve(c).conf == Confidence::Exact) continue;
    const Resolved piece = b.body().resolve(c);
    if (piece.conf == Confidence::Exact && !piece.shapes.empty() && resultFaces.Contains(piece.one())) return true;
  }
  return false;
}

// Faces of `prev` whose names the algorithm's own history did not carry. A
// face move leaves every other face on the surface it had, longer or shorter,
// so that surface is how each one is found again.
void rebindBySurface(FeatureBuilder& b, const Body& prev, const TopoDS_Shape& result) {
  TopTools_IndexedMapOfShape res;
  TopExp::MapShapes(result, TopAbs_FACE, res);
  // A face can answer to more than one name -- the side of an L made of two
  // boxes is the side of each -- and all of them go where it went. Found one
  // name at a time among the faces not yet named, the second name found the
  // face taken by the first and was dropped.
  std::vector<std::pair<TopoDS_Shape, TopoDS_Shape>> went;      // the face as it was, and as it is
  const std::vector<ElementKey> carried = b.body().keys();
  for (const auto& k : prev.keys()) {
    if (k.kind != Kind::Face) continue;
    if (cameThrough(b, k, res, carried, prev)) continue;
    const Resolved r = prev.resolve(k);
    if (r.conf != Confidence::Exact || r.shapes.empty()) continue;
    try {
      const TopoDS_Face old = TopoDS::Face(r.one());
      bool known = false;
      for (const auto& [was, now] : went)
        if (was.IsSame(old)) { b.bind(k, now); known = true; break; }
      if (known) continue;
      GProp_GProps g0;
      BRepGProp::SurfaceProperties(old, g0);
      TopoDS_Shape best;
      double bestD = 1e300;
      for (int i = 1; i <= res.Extent(); ++i) {
        ElementKey existing;
        if (b.body().keyOf(res(i), existing)) continue;
        if (!sameSurface(old, TopoDS::Face(res(i)))) continue;
        GProp_GProps g;
        BRepGProp::SurfaceProperties(res(i), g);
        const double d = g.CentreOfMass().Distance(g0.CentreOfMass());
        if (d < bestD) { bestD = d; best = res(i); }
      }
      if (best.IsNull()) {
        // A face that is where it was and the size it was, made again by the
        // algorithm on a surface of its own (a free-form one is not "the
        // same surface" to anything but itself): it is that face.
        // (Whatever kind of surface the kernel now says it is: a free-form
        // face the local offset left alone comes back as "an offset, by
        // nothing, of" the surface it was.)
        for (int i = 1; i <= res.Extent() && best.IsNull(); ++i) {
          ElementKey existing;
          if (b.body().keyOf(res(i), existing)) continue;
          GProp_GProps g;
          BRepGProp::SurfaceProperties(res(i), g);
          // (To a ten-thousandth: measured on a free-form surface, the same face made twice does not come out the same to the last digit.)
          if (g.CentreOfMass().Distance(g0.CentreOfMass()) < 1e-4 && std::fabs(g.Mass() - g0.Mass()) < 1e-4 * std::max(1.0, g0.Mass())) best = res(i);
        }
      }
      if (!best.IsNull()) { b.bind(k, best); went.push_back({old, best}); }
    } catch (const Standard_Failure&) {}
  }
}

// The face of `result` that the flat face `f` became, `dist` along its normal.
TopoDS_Face movedPlanarFace(const TopoDS_Shape& result, const TopoDS_Face& f, double dist) {
  TopoDS_Face best;
  try {
    if (BRepAdaptor_Surface(f).GetType() != GeomAbs_Plane) return best;
    const gp_Dir n = normalAt(f);
    GProp_GProps g0;
    BRepGProp::SurfaceProperties(f, g0);
    const gp_Pnt want = g0.CentreOfMass().Translated(gp_Vec(n) * dist);
    double bestD = 1e300;
    for (TopExp_Explorer x(result, TopAbs_FACE); x.More(); x.Next()) {
      const TopoDS_Face c = TopoDS::Face(x.Current());
      BRepAdaptor_Surface sc(c);
      if (sc.GetType() != GeomAbs_Plane) continue;
      if (normalAt(c).Angle(n) > 1e-6) continue;
      if (sc.Plane().Distance(want) > 1e-6) continue;
      GProp_GProps g;
      BRepGProp::SurfaceProperties(c, g);
      const double d = g.CentreOfMass().Distance(want);
      if (d < bestD) { bestD = d; best = c; }
    }
  } catch (const Standard_Failure&) {}
  return best;
}

// Re-attach the moved face's key to whatever the algorithm produced for it.
//
// Both rungs report the correspondence differently, and neither is covered
// by the generic carry() path: BRepOffset_MakeOffset uses an image map,
// BRepFeat_MakePrism uses Modified(). If neither yields a single surviving
// face we fall back to a geometric match -- legitimate here and only here,
// because we know exactly which face we asked to move and in which
// direction, so there is nothing to guess.
void rebindMovedFace(FeatureBuilder& b,
                     const ElementKey& key,
                     const TopoDS_Face& before,
                     const TopoDS_Shape& result,
                     const BRepAlgo_Image* image,
                     BRepFeat_MakePrism* prism) {
  TopTools_IndexedMapOfShape resFaces;
  TopExp::MapShapes(result, TopAbs_FACE, resFaces);
  auto present = [&](const TopoDS_Shape& s) {
    for (int i = 1; i <= resFaces.Extent(); ++i) if (resFaces(i).IsSame(s)) return true;
    return false;
  };

  TopTools_ListOfShape cands;
  if (image && image->HasImage(before)) {
    TopTools_ListOfShape l;
    image->LastImage(before, l);
    for (TopTools_ListOfShape::Iterator it(l); it.More(); it.Next())
      if (present(it.Value())) cands.Append(it.Value());
  }
  if (cands.IsEmpty() && prism) {
    try {
      const TopTools_ListOfShape& m = prism->Modified(before);
      for (TopTools_ListOfShape::Iterator it(m); it.More(); it.Next())
        if (present(it.Value())) cands.Append(it.Value());
    } catch (...) {}
  }
  if (cands.IsEmpty()) {
    // Geometric fallback: same surface type, parallel normal, nearest area.
    GeomAbs_SurfaceType want = GeomAbs_OtherSurface;
    gp_Dir wantN(0,0,1); bool haveN = false;
    double wantA = 0;
    try {
      want = BRepAdaptor_Surface(before).GetType();
      wantN = normalAt(before); haveN = true;
      GProp_GProps g; BRepGProp::SurfaceProperties(before, g); wantA = g.Mass();
    } catch (...) {}
    double bestScore = 1e300; TopoDS_Shape best;
    for (int i = 1; i <= resFaces.Extent(); ++i) {
      const TopoDS_Face rf = TopoDS::Face(resFaces(i));
      ElementKey existing;
      if (b.body().keyOf(rf, existing)) continue;     // already named
      try {
        if (BRepAdaptor_Surface(rf).GetType() != want) continue;
        if (haveN && normalAt(rf).Angle(wantN) > 1e-3) continue;
        GProp_GProps g; BRepGProp::SurfaceProperties(rf, g);
        const double score = std::fabs(g.Mass() - wantA);
        if (score < bestScore) { bestScore = score; best = rf; }
      } catch (...) {}
    }
    if (!best.IsNull()) cands.Append(best);
  }

  if (cands.Extent() == 1) {
    b.bind(key, cands.First());
  } else {
    // Several: counted off in the order of where they are.
    std::uint64_t n = 0;
    for (const TopoDS_Shape& cand : inPlaceOrder(cands)) {
      ElementKey k = key;
      k.parent = key.hash();
      k.seed   = hashCombine(key.hash(), hashCombine(0x4E5448ull, n++));
      b.bind(k, cand);
    }
  }
}

}  // namespace

Body makeBox(FeatureId id, double dx, double dy, double dz, const gp_Pnt& at, const gp_Dir& up, const gp_Dir& xdir) {
  // Degenerate or non-finite dimensions must fail cleanly, not raise out of
  // recompute. A feature that throws turns one bad parameter into a crash.
  if (!std::isfinite(dx) || !std::isfinite(dy) || !std::isfinite(dz)) return Body();
  if (std::fabs(dx) < Precision::Confusion() ||
      std::fabs(dy) < Precision::Confusion() ||
      std::fabs(dz) < Precision::Confusion()) return Body();
  try {
    // A size below zero is the box built the other way from its corner, as a
    // negative extrude distance is: the kernel itself only takes positive
    // sizes (and raises, without a word, on any other).
    const gp_Ax2 frame(at, up, xdir);
    const gp_Pnt corner = at.Translated(gp_Vec(frame.XDirection()) * std::min(dx, 0.0) +
                                        gp_Vec(frame.YDirection()) * std::min(dy, 0.0) +
                                        gp_Vec(frame.Direction()) * std::min(dz, 0.0));
    BRepPrimAPI_MakeBox mk(gp_Ax2(corner, frame.Direction(), frame.XDirection()), std::fabs(dx), std::fabs(dy), std::fabs(dz));
    mk.Build(kernelProgress());
    if (!mk.IsDone()) return Body();
    FeatureBuilder b(id);
    b.setShape(mk.Shape());
    // BRepPrimAPI_MakeBox names its own faces -- canonical, not positional.
    b.bind(primKey(id, static_cast<std::uint32_t>(BoxFace::YMin)), mk.LeftFace());
    b.bind(primKey(id, static_cast<std::uint32_t>(BoxFace::YMax)), mk.RightFace());
    b.bind(primKey(id, static_cast<std::uint32_t>(BoxFace::XMax)), mk.FrontFace());
    b.bind(primKey(id, static_cast<std::uint32_t>(BoxFace::XMin)), mk.BackFace());
    b.bind(primKey(id, static_cast<std::uint32_t>(BoxFace::ZMin)), mk.BottomFace());
    b.bind(primKey(id, static_cast<std::uint32_t>(BoxFace::ZMax)), mk.TopFace());
    b.deriveLowerCells();
    return b.take();
  } catch (const Standard_Failure&) { return Body(); }
}

// Primitives whose faces OCCT does not name for us. Each face is bound by a
// geometric discriminator that is canonical for the shape -- a sphere's single
// face, a torus's single face, a cone's lateral versus its two caps -- rather
// than by iteration order, so the names survive a parameter change.
Body makeSphere(FeatureId id, const gp_Pnt& centre, double r) {
  if (!std::isfinite(r) || r < Precision::Confusion()) return Body();
  try {
    BRepPrimAPI_MakeSphere mk(centre, r);
    mk.Build(kernelProgress());
    if (!mk.IsDone()) return Body();
    FeatureBuilder b(id);
    b.setShape(mk.Shape());
    // A sphere has exactly one face; there is nothing to disambiguate.
    std::uint32_t n = 0;
    for (TopExp_Explorer e(mk.Shape(), TopAbs_FACE); e.More(); e.Next())
      b.bind(primKey(id, n++), TopoDS::Face(e.Current()));
    b.deriveLowerCells();
    return b.take();
  } catch (const Standard_Failure&) { return Body(); }
}

Body makeTorus(FeatureId id, const gp_Pnt& centre, double ring, double tube, const gp_Dir& axis) {
  if (!std::isfinite(ring) || !std::isfinite(tube)) return Body();
  if (tube < Precision::Confusion() || ring <= tube) return Body();
  try {
    BRepPrimAPI_MakeTorus mk(gp_Ax2(centre, axis), ring, tube);
    mk.Build(kernelProgress());
    if (!mk.IsDone()) return Body();
    FeatureBuilder b(id);
    b.setShape(mk.Shape());
    std::uint32_t n = 0;
    for (TopExp_Explorer e(mk.Shape(), TopAbs_FACE); e.More(); e.Next())
      b.bind(primKey(id, n++), TopoDS::Face(e.Current()));
    b.deriveLowerCells();
    return b.take();
  } catch (const Standard_Failure&) { return Body(); }
}

Body makeCone(FeatureId id, const gp_Ax2& ax, double r1, double r2, double h) {
  if (!std::isfinite(r1) || !std::isfinite(r2) || !std::isfinite(h)) return Body();
  if (std::fabs(h) < Precision::Confusion()) return Body();
  // Both radii zero is a line, not a solid.
  if (r1 < Precision::Confusion() && r2 < Precision::Confusion()) return Body();
  if (r1 < 0 || r2 < 0) return Body();
  if (h < 0) {
    // The other way from its base: the same cone, described from its far end.
    return makeCone(id, gp_Ax2(ax.Location().Translated(gp_Vec(ax.Direction()) * h), ax.Direction(), ax.XDirection()), r2, r1, -h);
  }
  try {
    BRepPrimAPI_MakeCone mk(ax, r1, r2, h);
    mk.Build(kernelProgress());
    if (!mk.IsDone()) return Body();
    FeatureBuilder b(id);
    b.setShape(mk.Shape());
    // The side is the face the kernel says is the side; a cap is whichever
    // way along the axis it looks. (The side used to be told from the caps
    // by how far its normal leans to the axis, with the line at 30 degrees:
    // a cone wider than that had its side named as a cap -- on a truncated
    // one, under the very name of the real cap -- and a cone edited across
    // the line changed the name of its side.)
    const gp_Dir axis = ax.Direction();
    b.bind(primKey(id, static_cast<std::uint32_t>(CylFace::Lateral)), mk.Face());
    for (TopExp_Explorer e(mk.Shape(), TopAbs_FACE); e.More(); e.Next()) {
      const TopoDS_Face f = TopoDS::Face(e.Current());
      if (f.IsSame(mk.Face())) continue;
      const double d = normalAt(f).Dot(axis);
      b.bind(primKey(id, static_cast<std::uint32_t>(d > 0 ? CylFace::Top : CylFace::Bottom)), f);
    }
    b.deriveLowerCells();
    return b.take();
  } catch (const Standard_Failure&) { return Body(); }
}

Body makeWedge(FeatureId id, double dx, double dy, double dz, double topX) {
  if (!std::isfinite(dx) || !std::isfinite(dy) || !std::isfinite(dz) ||
      !std::isfinite(topX)) return Body();
  if (std::fabs(dx) < Precision::Confusion() ||
      std::fabs(dy) < Precision::Confusion() ||
      std::fabs(dz) < Precision::Confusion()) return Body();
  if (topX < 0) return Body();
  try {
    BRepPrimAPI_MakeWedge mk(dx, dy, dz, topX);
    mk.Build(kernelProgress());
    if (!mk.IsDone()) return Body();
    FeatureBuilder b(id);
    b.setShape(mk.Shape());
    std::uint32_t n = 0;
    for (TopExp_Explorer e(mk.Shape(), TopAbs_FACE); e.More(); e.Next())
      b.bind(primKey(id, n++), TopoDS::Face(e.Current()));
    b.deriveLowerCells();
    return b.take();
  } catch (const Standard_Failure&) { return Body(); }
}

Body makeCylinder(FeatureId id, const gp_Ax2& ax, double r, double h) {
  if (!std::isfinite(r) || !std::isfinite(h)) return Body();
  if (r < Precision::Confusion() || std::fabs(h) < Precision::Confusion()) return Body();
  // A height below zero is the cylinder the other way from its base. Handed
  // to the kernel as it is, it came back inside out: accepted, invalid, and
  // enough to make measuring the model throw.
  if (h < 0) return makeCylinder(id, gp_Ax2(ax.Location().Translated(gp_Vec(ax.Direction()) * h), ax.Direction(), ax.XDirection()), r, -h);
  try {
    BRepPrimAPI_MakeCylinder mk(ax, r, h);
    mk.Build(kernelProgress());
    if (!mk.IsDone()) return Body();
    FeatureBuilder b(id);
    b.setShape(mk.Shape());
    b.bind(primKey(id, static_cast<std::uint32_t>(CylFace::Lateral)), mk.Face());
    // Caps are not exposed by name; identify them by axis alignment, which is
    // canonical for a cylinder and independent of iteration order.
    const gp_Dir axis = ax.Direction();
    for (TopExp_Explorer e(mk.Shape(), TopAbs_FACE); e.More(); e.Next()) {
      TopoDS_Face f = TopoDS::Face(e.Current());
      if (f.IsSame(mk.Face())) continue;
      const double d = normalAt(f).Dot(axis);
      b.bind(primKey(id, static_cast<std::uint32_t>(d > 0 ? CylFace::Top : CylFace::Bottom)), f);
    }
    b.deriveLowerCells();
    return b.take();
  } catch (const Standard_Failure&) { return Body(); }
}

namespace {

template <class Op>
Body booleanOp(FeatureId id, const Body& base, const Body& tool) {
  // Several bodies are cut, or intersected, one at a time. Done all at once
  // the kernel makes ONE face of two that lie on each other -- the faces a
  // Split Body left on its two halves do -- and hands it to both bodies: they
  // are then one piece of topology under two names, and the next thing done
  // to one of them leaves two faces answering to one name. (A join is done
  // all at once: bodies the tool bridges become one body.)
  std::vector<TopoDS_Shape> parts;
  // A join of several bodies: the ones the tool reaches are handed over each
  // as itself and become one body with it, and the rest are left as they
  // are. Handed over as one thing, two bodies lying face on face -- the
  // halves of a split -- are an argument that runs into itself: a block
  // joined across the split gave one body with the split still in it as a
  // crack (two faces on top of each other), and a block on one half is not
  // to pull the other half in.
  std::vector<TopoDS_Shape> each, reached;
  std::vector<char> isReached;
  if (!std::is_same<Op, BRepAlgoAPI_Fuse>::value) {
    for (TopExp_Explorer e(base.shape(), TopAbs_SOLID); e.More(); e.Next()) parts.push_back(e.Current());
    for (TopExp_Explorer e(base.shape(), TopAbs_SHELL, TopAbs_SOLID); e.More(); e.Next()) parts.push_back(e.Current());
    for (TopExp_Explorer e(base.shape(), TopAbs_FACE, TopAbs_SHELL); e.More(); e.Next()) parts.push_back(e.Current());
  } else {
    std::function<bool(const TopoDS_Shape&)> take = [&](const TopoDS_Shape& s) {
      if (s.ShapeType() == TopAbs_SOLID) { each.push_back(s); return true; }
      if (s.ShapeType() != TopAbs_COMPOUND) return false;
      for (TopoDS_Iterator it(s); it.More(); it.Next()) if (!take(it.Value())) return false;
      return true;
    };
    int toolSolids = 0;
    for (TopExp_Explorer e(tool.shape(), TopAbs_SOLID); e.More(); e.Next()) ++toolSolids;
    if (!take(base.shape()) || !toolSolids) each.clear();
    Bnd_Box toolBox;
    if (!each.empty()) BRepBndLib::Add(tool.shape(), toolBox);
    std::vector<char> near;
    bool anyNear = false;
    for (const auto& s : each) {
      Bnd_Box box;
      BRepBndLib::Add(s, box);
      near.push_back(!box.IsOut(toolBox));
      anyNear = anyNear || near.back();
    }
    // One body is simply joined; of several, the ones the tool reaches are
    // found first: joined with the tool alone, a body it reaches is fewer
    // bodies.
    if (each.size() >= 2) {
      // The tool's own bodies, each on its own (two that touch are not to go
      // in as one argument), and how many bodies they make joined with one
      // another: that many more than one body is "not reached".
      std::vector<TopoDS_Shape> toolBodies;
      for (TopExp_Explorer e(tool.shape(), TopAbs_SOLID); e.More(); e.Next()) toolBodies.push_back(e.Current());
      int toolAlone = toolSolids;
      if (toolBodies.size() > 1) {
        try {
          BRepAlgoAPI_Fuse self;
          TopTools_ListOfShape a, t;
          a.Append(toolBodies.front());
          for (std::size_t k = 1; k < toolBodies.size(); ++k) t.Append(toolBodies[k]);
          self.SetArguments(a);
          self.SetTools(t);
          self.Build(kernelProgress());
          int n = 0;
          if (self.IsDone()) for (TopExp_Explorer e(self.Shape(), TopAbs_SOLID); e.More(); e.Next()) ++n;
          if (n > 0) toolAlone = n;
        } catch (const Standard_Failure&) {}
      }
      for (std::size_t i = 0; i < each.size(); ++i) {
        bool joins = false;
        if (near[i]) {
          try {
            BRepAlgoAPI_Fuse probe;
            TopTools_ListOfShape a, t;
            a.Append(each[i]);
            for (const auto& tb : toolBodies) t.Append(tb);
            probe.SetArguments(a);
            probe.SetTools(t);
            probe.Build(kernelProgress());
            int n = 0;
            if (probe.IsDone()) for (TopExp_Explorer e(probe.Shape(), TopAbs_SOLID); e.More(); e.Next()) ++n;
            joins = n > 0 && n < 1 + toolAlone;
          } catch (const Standard_Failure&) {}
        }
        isReached.push_back(joins);
        if (joins) reached.push_back(each[i]);
      }
    }
    // A tool that comes near none of them joins nothing: the bodies and the
    // tool, side by side, with no working-out at all. (Worked out, the kernel
    // has lost the tool: on a body it is not sure of the inside of, a solid
    // standing clear of it was taken to be within and left out -- at one
    // build and not at the next.)
    if (!each.empty() && (!anyNear || (each.size() >= 2 && reached.empty()))) {
      BRep_Builder bb;
      TopoDS_Compound all;
      bb.MakeCompound(all);
      for (const auto& s : each) bb.Add(all, s);
      for (TopoDS_Iterator it(tool.shape()); tool.shape().ShapeType() == TopAbs_COMPOUND && it.More(); it.Next()) bb.Add(all, it.Value());
      if (tool.shape().ShapeType() != TopAbs_COMPOUND) bb.Add(all, tool.shape());
      std::vector<std::pair<ElementKey, TopoDS_Shape>> names;
      for (const auto& k : base.keys()) {
        if (k.kind != Kind::Face) continue;
        const Resolved r = base.resolve(k);
        if (r.conf == Confidence::Exact && !r.shapes.empty()) names.push_back({k, r.one()});
      }
      // The tool's faces under the names a join gives them.
      for (const auto& tk : tool.keys()) {
        if (tk.kind != Kind::Face) continue;
        const Resolved r = tool.resolve(tk);
        if (r.conf != Confidence::Exact || r.shapes.empty()) continue;
        ElementKey k;
        k.feature = id; k.kind = Kind::Face; k.prov = Provenance::Generated;
        k.parent = tk.hash();
        k.seed = hashCombine(tk.hash(), 0);
        names.push_back({k, r.one()});
      }
      std::sort(names.begin(), names.end(), [](const auto& l, const auto& r) { return l.first < r.first; });
      FeatureBuilder side(id);
      side.setShape(all);
      for (const auto& [k, s] : names) side.bind(k, s);
      side.deriveLowerCells();
      return side.take();
    }
    if (each.size() < 2 || reached.empty()) { each.clear(); isReached.clear(); reached.clear(); }
  }
  if (parts.size() < 2) parts.assign(1, base.shape());
  std::vector<std::unique_ptr<Op>> ops;
  // Each body after the first meets a copy of the tool of its own: what one
  // tool leaves in two bodies would otherwise be one face in both.
  std::vector<std::unique_ptr<BRepBuilderAPI_Copy>> toolFor;
  TopoDS_Shape raw;
  {
    BRep_Builder bb;
    TopoDS_Compound all;
    bb.MakeCompound(all);
    int kept = 0;
    for (const auto& part : parts) {
      toolFor.push_back(ops.empty() ? nullptr : std::make_unique<BRepBuilderAPI_Copy>(tool.shape()));
      const TopoDS_Shape with = toolFor.back() ? toolFor.back()->Shape() : tool.shape();
      std::unique_ptr<Op> op;
      // A join holds all of what went into it. On a body the kernel is not
      // sure of the inside of -- one scaled unevenly and then thickened -- it
      // has handed back the body alone, the solid added beside it gone: at
      // one build and not at the next. So what comes back is looked at (the
      // middle of each thing joined lies within the bounds of the result),
      // and the join is made again, another way, when it does not hold.
      auto within = [](const TopoDS_Shape& whole, const TopoDS_Shape& piece) { return holdsMiddleOf(whole, piece); };
      // A cut holds no more than the body did and no less than the body
      // less the tool; what two bodies share is no more than either. With a
      // tool that lies wholly inside the body nothing crosses, the kernel has
      // only its judgement of which is inside which, and on a body it is
      // unsure of that judgement has handed back the tool alone as "the
      // body with the tool cut out". Measured, such an answer does not pass;
      // it is asked for again another way, and refused if it comes the same.
      const bool isFuse = std::is_same<Op, BRepAlgoAPI_Fuse>::value;
      const bool isCut = std::is_same<Op, BRepAlgoAPI_Cut>::value;
      auto volumeOf = [](const TopoDS_Shape& s) {
        if (s.IsNull() || !TopExp_Explorer(s, TopAbs_FACE).More()) return 0.0;
        GProp_GProps g;
        BRepGProp::VolumeProperties(s, g);
        return g.Mass();
      };
      auto allSolid = [](const TopoDS_Shape& s) {
        return TopExp_Explorer(s, TopAbs_SOLID).More() && !TopExp_Explorer(s, TopAbs_FACE, TopAbs_SOLID).More();
      };
      const bool measured = !isFuse && allSolid(part) && allSolid(with);
      const double vp = measured ? volumeOf(part) : 0, vt = measured ? volumeOf(with) : 0;
      bool toolWithin = false;
      if (measured && isCut) {
        Bnd_Box pb, tb;
        BRepBndLib::Add(part, pb);
        BRepBndLib::Add(with, tb);
        if (!pb.IsVoid() && !tb.IsVoid()) {
          Standard_Real p0, p1, p2, p3, p4, p5, t0, t1, t2, t3, t4, t5;
          pb.Get(p0, p1, p2, p3, p4, p5);
          tb.Get(t0, t1, t2, t3, t4, t5);
          const double m = 1e-6;
          toolWithin = t0 > p0 + m && t1 > p1 + m && t2 > p2 + m && t3 < p3 - m && t4 < p4 - m && t5 < p5 - m;
        }
      }
      for (int attempt = 0; attempt < 3; ++attempt) {
        op = std::make_unique<Op>();
        TopTools_ListOfShape args, tools;
        if (reached.empty()) args.Append(part);
        else for (const auto& s : reached) args.Append(s);
        // Each body of the tool on its own. Two tool bodies that touch or
        // overlap, handed over as one, are an argument that runs into itself
        // (see above): the faces between them came through as a skin across
        // the pocket, or did not, by the build.
        {
          std::function<void(const TopoDS_Shape&)> each = [&](const TopoDS_Shape& s) {
            if (s.ShapeType() == TopAbs_COMPOUND) { for (TopoDS_Iterator it(s); it.More(); it.Next()) each(it.Value()); return; }
            tools.Append(s);
          };
          each(with);
        }
        op->SetArguments(args);
        op->SetTools(tools);
        if (attempt == 1) op->SetNonDestructive(Standard_True);
        if (attempt == 2) op->SetFuzzyValue(1e-6);
        op->Build(kernelProgress());
        if (!op->IsDone()) return Body();
        if (!isFuse) {
          if (!measured) break;
          const double vr = volumeOf(op->Shape());
          const double eps = 1e-3 * std::max(vp, vt) + 1e-6;
          bool holds = isCut ? (vr <= vp + eps && vr >= vp - vt - eps) : vr <= std::min(vp, vt) + eps;
          if (holds && isCut && toolWithin && vr > eps) {
            // The tool is within the body's bounds, so the body's outside
            // cannot all have gone: some face of it is still there.
            bool any = false;
            for (TopExp_Explorer fx(part, TopAbs_FACE); fx.More() && !any; fx.Next()) any = !op->IsDeleted(fx.Current());
            holds = any;
          }
          if (holds) break;
          if (attempt == 2) return Body();
          continue;
        }
        bool whole = !op->Shape().IsNull() && within(op->Shape(), with);
        for (TopTools_ListOfShape::Iterator it(args); it.More() && whole; it.Next()) whole = within(op->Shape(), it.Value());
        if (whole) break;
        if (attempt == 2) return Body();
      }
      const TopoDS_Shape made = op->Shape();
      if (!made.IsNull() && TopExp_Explorer(made, TopAbs_FACE).More()) {
        if (made.ShapeType() == TopAbs_COMPOUND) for (TopoDS_Iterator it(made); it.More(); it.Next()) bb.Add(all, it.Value());
        else bb.Add(all, made);
        ++kept;
        if (parts.size() == 1) raw = made;
      }
      ops.push_back(std::move(op));
    }
    // A boolean that leaves nothing -- an Intersect of bodies that do not
    // overlap, a Cut that swallows the body -- is "done", with an empty
    // compound that passes every validity check. It is a failure: every
    // caller has words for a null result ("the bodies do not overlap") and
    // none for an empty one, which was reported as success with the bodies
    // gone.
    if (!kept) return Body();
    if (parts.size() > 1) raw = all;
  }

  ShapeUpgrade_UnifySameDomain u;
  TopoDS_Shape unified = unify(raw, u);
  if (!reached.empty() && reached.size() < each.size()) {
    // The bodies the tool did not reach, as they were and where they were;
    // what was joined stands where the first of the joined bodies did.
    BRep_Builder bb;
    TopoDS_Compound all;
    bb.MakeCompound(all);
    bool placed = false;
    for (std::size_t i = 0; i < each.size(); ++i) {
      if (!isReached[i]) { bb.Add(all, each[i]); continue; }
      if (placed) continue;
      placed = true;
      if (unified.ShapeType() == TopAbs_COMPOUND) for (TopoDS_Iterator it(unified); it.More(); it.Next()) bb.Add(all, it.Value());
      else bb.Add(all, unified);
    }
    unified = all;
  }

  BRepCheck_Analyzer an(unified);
  if (!an.IsValid()) return Body();

  // Names are given on the finished shape: what each face became through
  // the boolean AND the joining-up after it. Given before the joining-up, a
  // face the boolean had cut in two and the join had made one again was
  // named as two pieces and never as itself -- which is what happens to the
  // side of an L of two boxes the moment one box is resized into the other:
  // its name was gone, and with it the name of every edge round it and
  // whatever had been built on those.
  HistoryChain whole;
  whole.steps.push_back([&ops](const TopoDS_Shape& s, TopTools_ListOfShape& m) {
    // What it became in each body's own operation: gone only if it is gone
    // from every one.
    bool gone = true;
    for (auto& op : ops) {
      if (op->IsDeleted(s)) continue;
      gone = false;
      const TopTools_ListOfShape& now = op->Modified(s);
      for (TopTools_ListOfShape::Iterator it(now); it.More(); it.Next()) m.Append(it.Value());
    }
    return !gone;
  });
  whole.steps.push_back([&u](const TopoDS_Shape& s, TopTools_ListOfShape& m) {
    const Handle(BRepTools_History)& h = u.History();
    if (h.IsNull()) return true;
    if (h->IsRemoved(s)) return false;
    m = h->Modified(s);
    return true;
  });
  FeatureBuilder b(id);
  b.carry(base, whole, unified);

  // Faces the tool contributed: Generated from the tool's own named faces,
  // so a hole wall keeps its identity when the hole moves or resizes.
  TopTools_IndexedMapOfShape resultFaces;
  TopExp::MapShapes(unified, TopAbs_FACE, resultFaces);
  // A tool face that comes out in several pieces -- the wall of a cut that
  // goes through both walls of a tube -- is named after the rest.
  struct InPieces { ElementKey key; TopTools_ListOfShape pieces; };
  std::vector<InPieces> inPieces;
  // Which body each face the tool left is in, and what each body is: the
  // faces it had. (One tool wholly inside two bodies that overlap leaves the
  // same faces in both, with nothing beside them to tell them apart.)
  TopTools_DataMapOfShapeInteger inBody;
  int whichBody = 0;
  std::vector<std::uint64_t> bodyIs(parts.size(), 0);
  if (parts.size() > 1)
    for (std::size_t i = 0; i < parts.size(); ++i) {
      std::vector<std::uint64_t> h;
      for (TopExp_Explorer fx(parts[i], TopAbs_FACE); fx.More(); fx.Next()) {
        ElementKey fk;
        if (base.keyOf(fx.Current(), fk)) h.push_back(fk.hash());
      }
      std::sort(h.begin(), h.end());
      std::uint64_t is = 0x424F4459ull;
      for (auto x : h) is = hashCombine(is, x);
      bodyIs[i] = is;
    }
  for (const auto& tk : tool.keys()) {
    if (tk.kind != Kind::Face) continue;
    Resolved r = tool.resolve(tk);
    if (r.conf == Confidence::Lost) continue;
    // What it left in each body, through that body's own operation and the
    // joining-up after. A tool face that went into the result whole has no
    // "modified" history -- a through hole whose wall is exactly the part's
    // height is one. It is still the tool's face, and still needs its name.
    TopTools_ListOfShape mod;
    TopTools_IndexedMapOfShape seen;
    for (std::size_t i = 0; i < ops.size(); ++i) {
      try {
        whichBody = int(i);
        const TopoDS_Shape mine = toolFor[i] ? toolFor[i]->ModifiedShape(r.one()) : r.one();
        if (mine.IsNull() || ops[i]->IsDeleted(mine)) continue;
        TopTools_ListOfShape cut;
        {
          const TopTools_ListOfShape& m = ops[i]->Modified(mine);
          for (TopTools_ListOfShape::Iterator it(m); it.More(); it.Next()) cut.Append(it.Value());
        }
        if (cut.IsEmpty()) cut.Append(mine);
        for (TopTools_ListOfShape::Iterator it(cut); it.More(); it.Next()) {
          TopTools_ListOfShape joined;
          const Handle(BRepTools_History)& h = u.History();
          if (!h.IsNull() && h->IsRemoved(it.Value())) continue;
          if (!h.IsNull()) {
            const TopTools_ListOfShape& m = h->Modified(it.Value());
            for (TopTools_ListOfShape::Iterator jt(m); jt.More(); jt.Next()) joined.Append(jt.Value());
          }
          if (joined.IsEmpty()) joined.Append(it.Value());
          for (TopTools_ListOfShape::Iterator jt(joined); jt.More(); jt.Next()) {
            const int at = resultFaces.FindIndex(jt.Value());
            if (!at || seen.Contains(resultFaces(at))) continue;
            seen.Add(resultFaces(at));
            mod.Append(resultFaces(at));
            if (!inBody.IsBound(resultFaces(at))) inBody.Bind(resultFaces(at), whichBody);
          }
        }
      } catch (const Standard_Failure&) {}
    }
    if (mod.Extent() > 1) { inPieces.push_back({tk, mod}); continue; }
    for (TopTools_ListOfShape::Iterator it(mod); it.More(); it.Next()) {
      ElementKey k;
      k.feature = id; k.kind = Kind::Face; k.prov = Provenance::Generated;
      k.parent  = tk.hash();
      k.seed = hashCombine(tk.hash(), 0);
      b.bind(k, it.Value());
    }
  }
  // Each piece by the named faces it touches: the piece in the top wall of
  // the tube touches the top's outside and inside, and goes on doing so
  // wherever the cut is moved to. Named by where it was, one of the two
  // changed its name with every edit and took what was built on it along.
  // Only pieces that touch the same faces fall back on what they look like.
  if (!inPieces.empty()) {
    TopTools_IndexedDataMapOfShapeListOfShape facesOf;
    TopExp::MapShapesAndAncestors(unified, TopAbs_EDGE, TopAbs_FACE, facesOf);
    TopTools_IndexedMapOfShape pieceFaces;
    for (const auto& sp : inPieces)
      for (TopTools_ListOfShape::Iterator it(sp.pieces); it.More(); it.Next()) pieceFaces.Add(it.Value());
    auto besides = [&](const TopoDS_Shape& piece) {
      std::vector<std::uint64_t> h;
      for (TopExp_Explorer e(piece, TopAbs_EDGE); e.More(); e.Next()) {
        const int at = facesOf.FindIndex(e.Current());
        if (!at) continue;
        for (TopTools_ListOfShape::Iterator it(facesOf(at)); it.More(); it.Next()) {
          if (it.Value().IsSame(piece) || pieceFaces.Contains(it.Value())) continue;
          ElementKey nk;
          if (b.body().keyOf(it.Value(), nk)) h.push_back(nk.hash());
        }
      }
      std::sort(h.begin(), h.end());
      h.erase(std::unique(h.begin(), h.end()), h.end());
      std::uint64_t sig = 0x4E454947ull;
      for (auto x : h) sig = hashCombine(sig, x);
      return sig;
    };
    for (const auto& sp : inPieces) {
      // (In the order of where they are: see sortByPlace.)
      std::vector<TopoDS_Shape> ordered;
      for (TopTools_ListOfShape::Iterator it(sp.pieces); it.More(); it.Next()) ordered.push_back(it.Value());
      sortByPlace(ordered);
      std::vector<std::pair<TopoDS_Shape, std::uint64_t>> named;
      for (const auto& piece : ordered) {
        std::uint64_t sig = besides(piece);
        if (parts.size() > 1 && inBody.IsBound(piece)) sig = hashCombine(sig, bodyIs[std::size_t(inBody.Find(piece))]);
        named.push_back({piece, sig});
      }
      for (std::size_t i = 0; i < named.size(); ++i) {
        // (Pieces that touch the same faces: counted off in the order of
        // where they are -- see nameByNeighbours.)
        bool tie = false;
        std::uint64_t nth = 0;
        for (std::size_t j = 0; j < named.size(); ++j) {
          if (j == i || named[j].second != named[i].second) continue;
          tie = true;
          if (j < i) ++nth;
        }
        ElementKey k;
        k.feature = id; k.kind = Kind::Face; k.prov = Provenance::Generated;
        k.parent  = sp.key.hash();
        k.seed = hashCombine(sp.key.hash(), tie ? hashCombine(named[i].second, hashCombine(0x4E5448ull, nth)) : named[i].second);
        // And never one name on two faces, whatever else fails to tell them apart.
        for (std::uint64_t again = 1; b.body().resolve(k).conf == Confidence::Exact; ++again) k.seed = hashCombine(k.seed, again);
        b.bind(k, named[i].first);
      }
    }
  }

  // A face that answers to several names -- one made of a face of each body
  // -- reports the same one of them whichever order they were given in: the
  // names are set down in their own order. (The edges round it are named
  // after the name it reports.)
  Body pre = b.take();
  FeatureBuilder ub(id);
  ub.setShape(unified);
  for (const auto& k : pre.keys()) {
    if (k.kind != Kind::Face) continue;
    const Resolved r = pre.resolve(k);
    if (r.conf != Confidence::Exact || r.shapes.empty()) continue;
    ub.bind(k, r.one());
  }
  ub.deriveLowerCells();
  return ub.take();
}

}  // namespace

Body common(FeatureId id, const Body& a, const Body& b) {
  return booleanOp<BRepAlgoAPI_Common>(id, a, b);
}

Body together(const Body& a, const Body& b) {
  if (a.isNull()) return b;
  if (b.isNull()) return a;
  BRep_Builder bb;
  TopoDS_Compound comp;
  bb.MakeCompound(comp);
  // Flatten, so a third body joins the first two rather than nesting.
  auto addParts = [&](const TopoDS_Shape& s) {
    if (s.ShapeType() == TopAbs_COMPOUND) {
      for (TopoDS_Iterator it(s); it.More(); it.Next()) bb.Add(comp, it.Value());
    } else {
      bb.Add(comp, s);
    }
  };
  addParts(a.shape());
  addParts(b.shape());
  FeatureBuilder fb(0);
  fb.setShape(comp);
  for (const Body* src : {&a, &b})
    for (const auto& k : src->keys()) {
      Resolved r = src->resolve(k);
      if (r.conf == Confidence::Exact && !r.shapes.empty()) fb.bind(k, r.one());
    }
  return fb.take();
}

namespace {
Body draftAroundRounds(FeatureId id, const Body& base, const std::vector<ElementKey>& faces,
                       double angle, const gp_Dir& pullDir, const gp_Pln* fixedPlane);
Body draftSplitPieces(FeatureId id, const Body& base, const std::vector<ElementKey>& faces,
                      double angle, const gp_Dir& pullDir, const gp_Pln* fixedPlane);

// The faces tilted as they stand: OCCT's draft, which cannot tilt a face
// that a round runs off.
Body draftAsIs(FeatureId id, const Body& base,
               const std::vector<ElementKey>& faces,
               double angle, const gp_Dir& pullDir, const gp_Pln* fixedPlane) {
  try {
    BRepOffsetAPI_DraftAngle mk(base.shape());
    // The neutral plane passes through the body's centre along the pull
    // direction. Fusion lets you pick it; this is the sensible default, and
    // picking one is a later input rather than a different algorithm.
    Bnd_Box bb;
    BRepBndLib::Add(base.shape(), bb);
    if (bb.IsVoid()) return Body();
    Standard_Real xm, ym, zm, xM, yM, zM;
    bb.Get(xm, ym, zm, xM, yM, zM);
    // The fixed (neutral) plane: the one given, else the base of the body
    // along the pull -- the face a moulded part sits on stays the size it is.
    double lo = 1e300;
    for (double x : {xm, xM}) for (double y : {ym, yM}) for (double z : {zm, zM})
      lo = std::min(lo, x * pullDir.X() + y * pullDir.Y() + z * pullDir.Z());
    const gp_Pln neutral = fixedPlane ? *fixedPlane
                                      : gp_Pln(gp_Pnt(pullDir.X() * lo, pullDir.Y() * lo, pullDir.Z() * lo), pullDir);

    int added = 0;
    for (const auto& k : faces) {
      Resolved r = base.resolve(k);
      if (r.conf == Confidence::Lost || r.shapes.empty()) continue;
      if (r.one().ShapeType() != TopAbs_FACE) continue;
      mk.Add(TopoDS::Face(r.one()), pullDir, angle, neutral);
      // OCCT reports a face it cannot draft rather than raising, and carrying
      // on with a half-built modification would produce a silently wrong solid.
      if (!mk.AddDone()) { mk.Remove(TopoDS::Face(r.one())); continue; }
      ++added;
    }
    if (!added) return Body();
    mk.Build(kernelProgress());
    if (!mk.IsDone()) return Body();
    const TopoDS_Shape out = mk.Shape();
    if (out.IsNull()) return Body();
    // OCCT can hand back a solid that does not hold together (faces that no
    // longer meet once tilted); that is a refusal, not a result.
    if (!BRepCheck_Analyzer(out).IsValid()) return Body();

    FeatureBuilder b(id);
    b.carry(base, mk, out);
    // The draft does not report every face it leaves changed. One that kept
    // its surface is found by that; a tilted one by asking for it by name,
    // and failing that as the unnamed face nearest where it was.
    rebindBySurface(b, base, out);
    TopTools_IndexedMapOfShape outFaces;
    TopExp::MapShapes(out, TopAbs_FACE, outFaces);
    std::vector<std::pair<TopoDS_Shape, TopoDS_Shape>> went;      // a face as it was and as it is: all its names go there
    const std::vector<ElementKey> carried = b.body().keys();
    for (const auto& k : base.keys()) {
      if (k.kind != Kind::Face || cameThrough(b, k, outFaces, carried, base)) continue;
      const Resolved r = base.resolve(k);
      if (r.conf != Confidence::Exact || r.shapes.empty()) continue;
      try {
        bool known = false;
        for (const auto& [was, is] : went)
          if (was.IsSame(r.one())) { b.bind(k, is); known = true; break; }
        if (known) continue;
        TopoDS_Shape now = mk.ModifiedShape(r.one());
        ElementKey taken;
        if (now.IsNull() || !outFaces.Contains(now) || b.body().keyOf(now, taken)) {
          now.Nullify();
          GProp_GProps g0;
          BRepGProp::SurfaceProperties(r.one(), g0);
          double bestD = 1e300;
          for (int i = 1; i <= outFaces.Extent(); ++i) {
            if (b.body().keyOf(outFaces(i), taken)) continue;
            GProp_GProps g;
            BRepGProp::SurfaceProperties(outFaces(i), g);
            const double dd = g.CentreOfMass().Distance(g0.CentreOfMass());
            if (dd < bestD) { bestD = dd; now = outFaces(i); }
          }
        }
        if (!now.IsNull()) { b.bind(k, now); went.push_back({r.one(), now}); }
      } catch (const Standard_Failure&) {}
    }
    b.deriveLowerCells();
    return b.take();
  } catch (const Standard_Failure&) { return Body(); }
}
}  // namespace

Body draftFaces(FeatureId id, const Body& base,
                const std::vector<ElementKey>& faces,
                double angle, const gp_Dir& pullDir, const gp_Pln* fixedPlane, std::string* why) {
  if (base.isNull() || faces.empty()) return Body();
  if (!std::isfinite(angle) || std::fabs(angle) < 1e-9) return Body();
  // The other pieces of a split face: beside a picked face, on its very
  // surface, and not picked. The kernel's draft cannot tell them from the
  // piece that was -- it tilts the whole surface -- so what it hands back is
  // checked: a piece nobody asked to draft has to be where it was.
  std::vector<gp_Pnt> stay;
  // And the flat faces that were not picked at all: wherever the draft's
  // edges fall on them, each is in the plane it was in. The kernel's draft
  // carries on through a round into the wall beyond it -- a draft of the face
  // between two rounds leaned the walls either side as well, and said
  // nothing.
  struct Flat { ElementKey key; gp_Pln plane; };
  std::vector<Flat> flats;
  try {
    TopTools_IndexedDataMapOfShapeListOfShape facesOf;
    TopExp::MapShapesAndAncestors(base.shape(), TopAbs_EDGE, TopAbs_FACE, facesOf);
    TopTools_IndexedMapOfShape picked;
    for (const auto& k : faces) {
      const Resolved r = base.resolve(k);
      for (const auto& s : r.shapes) if (s.ShapeType() == TopAbs_FACE) picked.Add(s);
    }
    for (const auto& k : base.keys()) {
      if (k.kind != Kind::Face) continue;
      const Resolved r = base.resolve(k);
      if (r.conf != Confidence::Exact || r.shapes.empty() || picked.Contains(r.one())) continue;
      gp_Pln pl;
      if (flatPlane(TopoDS::Face(r.one()), pl)) flats.push_back({k, pl});
    }
    for (int i = 1; i <= picked.Extent(); ++i) {
      const TopoDS_Face f = TopoDS::Face(picked(i));
      for (TopExp_Explorer x(f, TopAbs_EDGE); x.More(); x.Next()) {
        const int at = facesOf.FindIndex(x.Current());
        if (!at) continue;
        for (TopTools_ListOfShape::Iterator it(facesOf(at)); it.More(); it.Next()) {
          if (picked.Contains(it.Value()) || !sameSurface(f, TopoDS::Face(it.Value()))) continue;
          gp_Pnt p;
          gp_Dir n;
          if (pointIn(TopoDS::Face(it.Value()), p, n)) stay.push_back(p);
        }
      }
    }
  } catch (const Standard_Failure&) { stay.clear(); }
  auto stayed = [&](const Body& b) {
    if (b.isNull()) return false;
    if (stay.empty() || !TopExp_Explorer(b.shape(), TopAbs_SOLID).More()) return true;
    for (const gp_Pnt& p : stay)
      if (BRepClass3d_SolidClassifier(b.shape(), p, 1e-6).State() != TopAbs_ON) return false;
    return true;
  };
  // A piece of a split face: the body parted along the split, the piece
  // drafted in its own part, the parts joined again.
  auto othersStood = [&](const Body& b) {
    if (b.isNull()) return false;
    for (const auto& fl : flats) {
      const Resolved r = b.resolve(fl.key);
      if (r.conf != Confidence::Exact || r.shapes.empty() || r.one().ShapeType() != TopAbs_FACE) continue;
      gp_Pln now;
      if (!flatPlane(TopoDS::Face(r.one()), now)) return false;
      if (!now.Axis().Direction().IsParallel(fl.plane.Axis().Direction(), 1e-7) || now.Distance(fl.plane.Location()) > 1e-6) return false;
    }
    return true;
  };
  if (!stay.empty()) {
    const Body pieces = draftSplitPieces(id, base, faces, angle, pullDir, fixedPlane);
    if (stayed(pieces) && othersStood(pieces)) return pieces;
  }
  // Rounds running off a picked face come out, the face is tilted, and they
  // go in again between the same faces. (Nothing to do, and nothing made,
  // when there are none.)
  Body out = draftAroundRounds(id, base, faces, angle, pullDir, fixedPlane);
  if (out.isNull() || !stayed(out) || !othersStood(out)) out = draftAsIs(id, base, faces, angle, pullDir, fixedPlane);
  if (!out.isNull() && !stayed(out)) {
    if (why) *why = "this is one piece of a split face, and it could not be drafted on its own - pick every piece of the face";
    return Body();
  }
  if (!out.isNull() && !othersStood(out)) {
    if (why) *why = "a face beside this one runs smoothly into it, so it cannot be tilted on its own";
    return Body();
  }
  return out;
}

namespace {
// A stretch that leaves flat faces flat.
//
// OCCT's general transform turns every surface into a free-form one before
// moving it, a plane included -- and a plane stretched is still a plane. This
// is that transform with the planes put back: a flat face comes out on a real
// plane, with the curves round it drawn on that plane, so that after an uneven
// scale a hole, a sketch or a pull finds the flat face it needs.
class StretchKeepingFlat : public BRepTools_GTrsfModification {
public:
  explicit StretchKeepingFlat(const gp_GTrsf& t) : BRepTools_GTrsfModification(t), myStretch(t) {}

  Standard_Boolean NewSurface(const TopoDS_Face& F, Handle(Geom_Surface)& S, TopLoc_Location& L,
                              Standard_Real& Tol, Standard_Boolean& RevWires, Standard_Boolean& RevFace) override {
    if (!BRepTools_GTrsfModification::NewSurface(F, S, L, Tol, RevWires, RevFace)) return Standard_False;
    try {
      // What it is given has been through the kernel's conversion already
      // (the transform takes nothing else): a flat face is a free-form
      // surface that lies in a plane.
      gp_Pln was;
      if (!flatPlane(F, was)) return Standard_True;
      gp_XYZ o = was.Location().XYZ(), x = was.Position().XDirection().XYZ(), y = was.Position().YDirection().XYZ();
      gp_XYZ ox = o + x, oy = o + y;
      myStretch.Transforms(o);
      myStretch.Transforms(ox);
      myStretch.Transforms(oy);
      const gp_Vec ax(ox - o), ay(oy - o);
      const gp_Vec n = ax.Crossed(ay);        // the way the stretched surface looks
      if (n.Magnitude() < 1e-12 || ax.Magnitude() < 1e-12) return Standard_True;
      S = new Geom_Plane(gp_Ax3(gp_Pnt(o), gp_Dir(n), gp_Dir(ax)));
      L.Identity();
    } catch (const Standard_Failure&) {}
    return Standard_True;
  }

  Standard_Boolean NewCurve2d(const TopoDS_Edge& E, const TopoDS_Face& F, const TopoDS_Edge& NewE,
                              const TopoDS_Face& NewF, Handle(Geom2d_Curve)& C, Standard_Real& Tol) override {
    try {
      TopLoc_Location loc;
      Handle(Geom_Plane) plane = Handle(Geom_Plane)::DownCast(BRep_Tool::Surface(NewF, loc));
      if (!plane.IsNull()) {
        // The stretched curve, laid on the plane: same parameter, point for point.
        Handle(Geom_Curve) c3;
        TopLoc_Location cl;
        Standard_Real ctol = Tol;
        if (BRepTools_GTrsfModification::NewCurve(E, c3, cl, ctol) && !c3.IsNull()) {
          if (!cl.IsIdentity()) c3 = Handle(Geom_Curve)::DownCast(c3->Transformed(cl.Transformation()));
          gp_Pln pl = plane->Pln();
          if (!loc.IsIdentity()) pl.Transform(loc.Transformation());
          C = GeomAPI::To2d(c3, pl);
          if (!C.IsNull()) { Tol = std::max(Tol, ctol); return Standard_True; }
        }
      }
    } catch (const Standard_Failure&) {}
    return BRepTools_GTrsfModification::NewCurve2d(E, F, NewE, NewF, C, Tol);
  }

  DEFINE_STANDARD_RTTI_INLINE(StretchKeepingFlat, BRepTools_GTrsfModification)

private:
  gp_GTrsf myStretch;
};

}  // namespace

std::string notABody(const TopoDS_Shape& before, const TopoDS_Shape& now) {
  if (now.IsNull()) return {};
  try {
    TopTools_IndexedMapOfShape had;
    if (!before.IsNull()) TopExp::MapShapes(before, TopAbs_SOLID, had);
    for (TopExp_Explorer s(now, TopAbs_SOLID); s.More(); s.Next()) {
      if (had.Contains(s.Current())) continue;      // as it was: looked at when it was made
      Bnd_Box box;
      BRepBndLib::Add(s.Current(), box);
      if (box.IsVoid()) continue;
      if (box.IsOpen()) return "the result has a face that goes on without end";
      Standard_Real x0, y0, z0, x1, y1, z1;
      box.Get(x0, y0, z0, x1, y1, z1);
      // (A kilometre across is already no part; the kernel's "for ever" is
      // ten to the hundredth.)
      if (!(std::max({x1 - x0, y1 - y0, z1 - z0}) < 1e9)) return "the result has a face that goes on without end";
      GProp_GProps g;
      BRepGProp::VolumeProperties(s.Current(), g);
      if (!(g.Mass() > 0)) return "the result comes out inside out";
    }
  } catch (const Standard_Failure&) {}
  return {};
}

gp_Pln asItLooks(const gp_Pln& pl) {
  if (pl.Direct()) return pl;
  // The same plane, laid out the same way across (its X and Y stay put),
  // with the main direction turned to where X and Y say it looks.
  return gp_Pln(gp_Ax3(pl.Location(), pl.Axis().Direction().Reversed(), pl.XAxis().Direction()));
}

bool flatPlane(const TopoDS_Face& f, gp_Pln& pl) {
  try {
    BRepAdaptor_Surface su(f);
    if (su.GetType() == GeomAbs_Plane) { pl = asItLooks(su.Plane()); return true; }
    // Flat all the same: a plane scaled unevenly comes back from the kernel
    // as a free-form surface that happens to lie in a plane.
    GeomLib_IsPlanarSurface flat(BRep_Tool::Surface(f), 1e-7);
    if (!flat.IsPlanar()) return false;
    pl = flat.Plan();
    // Looking the way the surface itself looks, as a real plane's would.
    gp_Pnt at;
    gp_Vec du, dv;
    su.D1(0.5 * (su.FirstUParameter() + su.LastUParameter()), 0.5 * (su.FirstVParameter() + su.LastVParameter()), at, du, dv);
    const gp_Vec n = du.Crossed(dv);
    if (n.Magnitude() > 1e-12 && n.Dot(gp_Vec(pl.Axis().Direction())) < 0) {
      gp_Ax1 ax = pl.Axis();
      ax.Reverse();
      pl.SetAxis(ax);
    }
    return true;
  } catch (const Standard_Failure&) { return false; }
}

gp_Ax3 steadyFrame(const gp_Dir& outward, const gp_Pnt& on) {
  const gp_Vec n(outward);
  // More level than upright: the model's X, laid in the plane. Otherwise
  // level, and such that Y is the way up.
  // (The line between the two is drawn where no face is likely to lie. Drawn
  // at 45 degrees it ran through every chamfer: which side one fell on was
  // down to the last digit of its normal, and a hole on a chamfer stood at
  // one end of it or the other from one rebuild to the next.)
  gp_Vec x = std::fabs(n.Z()) > 0.65 ? gp_Vec(1, 0, 0) : gp_Vec(0, 0, 1).Crossed(n);
  x -= n * x.Dot(n);
  if (x.Magnitude() < 1e-9) x = gp_Vec(0, 1, 0) - n * n.Y();
  const gp_Pnt origin = gp_Pnt(0, 0, 0).Translated(n * gp_Vec(gp_Pnt(0, 0, 0), on).Dot(n));
  return gp_Ax3(origin, outward, gp_Dir(x));
}

Body scaleBody(FeatureId id, const Body& base, double sx, double sy, double sz, const gp_Pnt& about) {
  if (base.isNull()) return Body();
  if (!std::isfinite(sx) || !std::isfinite(sy) || !std::isfinite(sz)) return Body();
  if (sx <= 1e-9 || sy <= 1e-9 || sz <= 1e-9) return Body();
  // A scale of exactly 1 in every axis is not an error and not a feature
  // either: rebuilding the identity would rename every face for nothing.
  if (std::fabs(sx - 1) < 1e-12 && std::fabs(sy - 1) < 1e-12 &&
      std::fabs(sz - 1) < 1e-12) return base;
  try {
    // The same in every direction: a plain scaling, under which a plane is
    // still a plane and a cylinder a cylinder. (The general transform below
    // turns every face into a free-form surface first, and after that no
    // hole, sketch or extrude finds a flat face to stand on.)
    if (std::fabs(sx - sy) < 1e-12 && std::fabs(sy - sz) < 1e-12) {
      gp_Trsf t;
      t.SetScale(about, sx);
      BRepBuilderAPI_Transform xf(base.shape(), t, Standard_True);
      if (!xf.IsDone() || xf.Shape().IsNull()) return Body();
      if (!BRepCheck_Analyzer(xf.Shape()).IsValid()) return Body();
      FeatureBuilder b(id);
      b.carry(base, xf, xf.Shape());
      b.deriveLowerCells();
      return b.take();
    }
    // About a point: it stays where it is, x' = about + S (x - about).
    gp_GTrsf g;
    g.SetValue(1, 1, sx);
    g.SetValue(2, 2, sy);
    g.SetValue(3, 3, sz);
    g.SetTranslationPart(gp_XYZ(about.X() * (1 - sx), about.Y() * (1 - sy), about.Z() * (1 - sz)));
    // Flat faces stay planes (StretchKeepingFlat); if that does not come out
    // a sound shape, the kernel's own stretch, which makes them free-form.
    try {
      OCC_CATCH_SIGNALS
      BRepBuilderAPI_NurbsConvert conv(base.shape(), Standard_True);
      if (conv.IsDone()) {
        BRepTools_Modifier mod(conv.Shape());
        mod.Perform(new StretchKeepingFlat(g));
        if (mod.IsDone()) {
          const TopoDS_Shape out = mod.ModifiedShape(conv.Shape());
          if (!out.IsNull() && BRepCheck_Analyzer(out).IsValid() == Standard_True) {
            FeatureBuilder b(id);
            HistoryChain chain;
            chain.steps.push_back([&](const TopoDS_Shape& x, TopTools_ListOfShape& m) {
              const TopoDS_Shape now = conv.ModifiedShape(x);
              if (!now.IsNull() && !now.IsSame(x)) m.Append(now);
              return true;
            });
            chain.steps.push_back([&](const TopoDS_Shape& x, TopTools_ListOfShape& m) {
              const TopoDS_Shape now = mod.ModifiedShape(x);
              if (!now.IsNull() && !now.IsSame(x)) m.Append(now);
              return true;
            });
            b.carry(base, chain, out);
            b.deriveLowerCells();
            return b.take();
          }
        }
      }
    } catch (const Standard_Failure&) {}

    BRepBuilderAPI_GTransform xf(base.shape(), g, Standard_True);
    if (!xf.IsDone()) return Body();
    const TopoDS_Shape out = xf.Shape();
    if (out.IsNull()) return Body();
    // A stretch the kernel cannot make a sound shape of is refused: what it
    // hands back then is "done", and a body whose faces do not meet.
    if (!BRepCheck_Analyzer(out).IsValid()) return Body();

    FeatureBuilder b(id);
    // Face-for-face: a scale is a bijection on the faces, so a downstream
    // fillet on a scaled face still resolves. carry() reads that mapping out
    // of the algorithm's own history rather than re-deriving it.
    b.carry(base, xf, out);
    b.deriveLowerCells();
    return b.take();
  } catch (const Standard_Failure&) { return Body(); }
}

namespace {
// Two algorithms that between them say what became of each face.
struct EitherHistory {
  BRepBuilderAPI_MakeShape& a;
  BRepBuilderAPI_MakeShape& b;
  TopTools_ListOfShape out;
  Standard_Boolean IsDeleted(const TopoDS_Shape& s) { return a.IsDeleted(s) && b.IsDeleted(s); }
  const TopTools_ListOfShape& Modified(const TopoDS_Shape& s) {
    out.Clear();
    for (BRepBuilderAPI_MakeShape* m : {&a, &b}) {
      if (m->IsDeleted(s)) continue;
      const TopTools_ListOfShape& l = m->Modified(s);
      for (TopTools_ListOfShape::Iterator it(l); it.More(); it.Next()) out.Append(it.Value());
    }
    return out;
  }
};

// The faces of `within` that have no name yet, named as what `role` made:
// the face a cut left on one side of it, say. One such face is that and
// nothing more, so it is the same face whatever size the part is made;
// several are told apart by the named faces they touch, and by what they
// look like only when those are the same too. (Named by what it looks like
// from the start, the face a split made lost its name whenever the body
// changed height -- and the two it made, one on each half, shared one.)
void nameByNeighbours(FeatureBuilder& b, FeatureId id, const TopoDS_Shape& within, std::uint64_t role) {
  TopTools_IndexedMapOfShape bare;
  {
    // In the order of where they are, not of how the kernel lists them
    // (see sortByPlace): it matters only when two cannot be told apart.
    TopTools_IndexedMapOfShape found;
    for (TopExp_Explorer e(within, TopAbs_FACE); e.More(); e.Next()) {
      ElementKey k;
      if (!b.body().keyOf(e.Current(), k)) found.Add(e.Current());
    }
    std::vector<TopoDS_Shape> ordered;
    for (int i = 1; i <= found.Extent(); ++i) ordered.push_back(found(i));
    if (ordered.size() > 1) sortByPlace(ordered);
    for (const auto& f : ordered) bare.Add(f);
  }
  if (bare.IsEmpty()) return;
  const std::uint64_t family = hashCombine(role, 0x46414D494C59ull);
  auto bindAs = [&](const TopoDS_Shape& f, std::uint64_t seed) {
    ElementKey k;
    k.feature = id; k.kind = Kind::Face; k.prov = Provenance::Generated;
    k.parent = family;
    k.seed = seed;
    // Never one name on two faces, whatever else fails to tell them apart.
    for (std::uint64_t again = 1; b.body().resolve(k).conf == Confidence::Exact; ++again) k.seed = hashCombine(k.seed, again);
    b.bind(k, f);
  };
  if (bare.Extent() == 1) { bindAs(bare(1), role); return; }
  TopTools_IndexedDataMapOfShapeListOfShape facesOf;
  TopExp::MapShapesAndAncestors(within, TopAbs_EDGE, TopAbs_FACE, facesOf);
  const int count = bare.Extent();
  std::vector<char> named(std::size_t(count) + 1, 0);
  std::vector<std::uint64_t> sig(std::size_t(count) + 1, 0);
  auto touching = [&] {
    for (int i = 1; i <= count; ++i) {
      if (named[std::size_t(i)]) continue;
      std::vector<std::uint64_t> h;
      for (TopExp_Explorer e(bare(i), TopAbs_EDGE); e.More(); e.Next()) {
        const int at = facesOf.FindIndex(e.Current());
        if (!at) continue;
        for (TopTools_ListOfShape::Iterator it(facesOf(at)); it.More(); it.Next()) {
          const int other = bare.FindIndex(it.Value());
          if (other && !named[std::size_t(other)]) continue;
          ElementKey nk;
          if (b.body().keyOf(it.Value(), nk)) h.push_back(nk.hash());
        }
      }
      std::sort(h.begin(), h.end());
      h.erase(std::unique(h.begin(), h.end()), h.end());
      std::uint64_t s = 0x4E454947ull;
      for (auto x : h) s = hashCombine(s, x);
      sig[std::size_t(i)] = s;
    }
  };
  auto alike = [&](int i, int j) { return j != i && !named[std::size_t(j)] && sig[std::size_t(j)] == sig[std::size_t(i)]; };
  // Round after round: a face that alone touches what it touches is named
  // by that, and may then be what tells its own neighbours apart.
  for (;;) {
    touching();
    std::vector<int> alone;
    for (int i = 1; i <= count; ++i) {
      if (named[std::size_t(i)]) continue;
      bool tie = false;
      for (int j = 1; j <= count && !tie; ++j) tie = alike(i, j);
      if (!tie) alone.push_back(i);
    }
    if (alone.empty()) break;
    for (int i : alone) {
      bindAs(bare(i), hashCombine(role, sig[std::size_t(i)]));
      named[std::size_t(i)] = 1;
    }
  }
  // What is left touches the same faces as another: counted off in the order
  // of where they are. (They were told apart by what each looks like: a name
  // that was gone as soon as the part changed size and, on a face the kernel
  // does not place to the last digit, now and then at a rebuild.)
  for (int i = 1; i <= count; ++i) {
    if (named[std::size_t(i)]) continue;
    int nth = 0;
    for (int j = 1; j < i; ++j) if (alike(i, j)) ++nth;
    bindAs(bare(i), hashCombine(role, hashCombine(sig[std::size_t(i)], hashCombine(0x4E5448ull, std::uint64_t(nth)))));
  }
}

// The pieces a split leaves are bodies of their own, and a body is known by
// the feature that made its faces. So one piece of each body stays what it
// was (`stays` says which) and the faces of the others are named afresh as
// the split's, each remembering the face it came from: two halves are then
// two bodies with two names, and removing one does not remove the other.
// The faces the cut made get names too, those on the side that stays and
// those on the other side their own.
Body splitNamed(FeatureId id, const Body& named, const TopoDS_Shape& out,
                const std::function<bool(const TopoDS_Shape&)>& stays) {
  std::vector<TopoDS_Shape> pieces;
  for (TopExp_Explorer e(out, TopAbs_SOLID); e.More(); e.Next()) pieces.push_back(e.Current());
  for (TopExp_Explorer e(out, TopAbs_SHELL, TopAbs_SOLID); e.More(); e.Next()) pieces.push_back(e.Current());
  for (TopExp_Explorer e(out, TopAbs_FACE, TopAbs_SHELL); e.More(); e.Next()) pieces.push_back(e.Current());
  TopTools_IndexedMapOfShape kept, moved;
  BRep_Builder bld;
  TopoDS_Compound keptSide, movedSide;
  bld.MakeCompound(keptSide);
  bld.MakeCompound(movedSide);
  for (const auto& piece : pieces) {
    const bool here = stays(piece);
    TopExp::MapShapes(piece, TopAbs_FACE, here ? kept : moved);
    bld.Add(here ? keptSide : movedSide, piece);
  }

  FeatureBuilder b(id);
  b.setShape(out);
  for (const auto& k : named.keys()) {
    if (k.kind != Kind::Face) continue;
    const Resolved r = named.resolve(k);
    if (r.conf != Confidence::Exact || r.shapes.empty()) continue;
    if (kept.Contains(r.one())) { b.bind(k, r.one()); continue; }
    if (!moved.Contains(r.one())) continue;
    ElementKey n;
    n.feature = id;
    n.kind = Kind::Face;
    n.prov = Provenance::Modified;
    n.parent = k.parent ? k.parent : k.hash();
    n.seed = hashCombine(0x53504C4954ull, hashCombine(k.hash(), k.parent));
    b.bind(n, r.one());
  }
  nameByNeighbours(b, id, keptSide, 0x53504C4954ull);
  nameByNeighbours(b, id, movedSide, hashCombine(0x53504C4954ull, 2));
  nameRest(b, id, out, 0x53504C4954ull);
  b.deriveLowerCells();
  return b.take();
}
}  // namespace

Body splitBody(FeatureId id, const Body& base, const gp_Pln& plane, bool keepBoth) {
  if (base.isNull()) return Body();
  try {
    // A half-space large enough to contain the body, cut against it.
    Bnd_Box bb;
    BRepBndLib::Add(base.shape(), bb);
    if (bb.IsVoid()) return Body();
    Standard_Real xm, ym, zm, xM, yM, zM;
    bb.Get(xm, ym, zm, xM, yM, zM);
    // Laid out round the model, in the plane's own frame: where the model's
    // bounds reach across the plane and how far in front of it. (It was laid
    // out round the plane's ORIGIN, as wide as the model is big -- and the
    // origin of a plane typed as "Z, 10 up" is on the axis through the
    // model's origin. A part drawn 30 to one side was cut by the cutter's
    // side wall as well as by the plane, into an L and a block; one further
    // off was missed altogether and "not cut through".)
    const gp_Ax3 fr = plane.Position();
    const gp_Vec X(fr.XDirection()), Y(fr.YDirection()), N(plane.Axis().Direction());
    double u0 = 1e300, u1 = -1e300, v0 = 1e300, v1 = -1e300, w0 = 1e300, w1 = -1e300;
    for (int i = 0; i < 8; ++i) {
      const gp_Vec to(fr.Location(), gp_Pnt(i & 1 ? xM : xm, i & 2 ? yM : ym, i & 4 ? zM : zm));
      u0 = std::min(u0, to.Dot(X)); u1 = std::max(u1, to.Dot(X));
      v0 = std::min(v0, to.Dot(Y)); v1 = std::max(v1, to.Dot(Y));
      w0 = std::min(w0, to.Dot(N)); w1 = std::max(w1, to.Dot(N));
    }
    // The plane clear of everything: nothing to split.
    if (w1 <= 0 || w0 >= 0) return Body();
    const double pad = std::max({xM - xm, yM - ym, zM - zm, 1.0});

    BRepBuilderAPI_MakeFace mf(plane, u0 - pad, u1 + pad, v0 - pad, v1 + pad);
    if (!mf.IsDone()) return Body();
    BRepPrimAPI_MakePrism prism(mf.Face(), N * (w1 + pad));
    prism.Build(kernelProgress());
    if (!prism.IsDone()) return Body();

    const TopoDS_Shape cutter = prism.Shape();
    // Each body cut on its own. All at once, the kernel makes one face of
    // any two that lie on each other -- the two halves an earlier split left
    // touch like that -- and gives it to both bodies, which are then no
    // longer two things.
    std::vector<TopoDS_Shape> parts;
    for (TopExp_Explorer e(base.shape(), TopAbs_SOLID); e.More(); e.Next()) parts.push_back(e.Current());
    for (TopExp_Explorer e(base.shape(), TopAbs_SHELL, TopAbs_SOLID); e.More(); e.Next()) parts.push_back(e.Current());
    for (TopExp_Explorer e(base.shape(), TopAbs_FACE, TopAbs_SHELL); e.More(); e.Next()) parts.push_back(e.Current());
    if (parts.size() < 2) parts.assign(1, base.shape());
    std::vector<std::unique_ptr<BRepAlgoAPI_BooleanOperation>> steps;
    struct Every {
      std::vector<std::unique_ptr<BRepAlgoAPI_BooleanOperation>>& all;
      TopTools_ListOfShape out;
      Standard_Boolean IsDeleted(const TopoDS_Shape& s) {
        for (auto& m : all) if (!m->IsDeleted(s)) return Standard_False;
        return Standard_True;
      }
      const TopTools_ListOfShape& Modified(const TopoDS_Shape& s) {
        out.Clear();
        for (auto& m : all) {
          if (m->IsDeleted(s)) continue;
          const TopTools_ListOfShape& l = m->Modified(s);
          for (TopTools_ListOfShape::Iterator it(l); it.More(); it.Next()) out.Append(it.Value());
        }
        return out;
      }
    };
    BRep_Builder bld;
    TopoDS_Compound kept, others, both;
    bld.MakeCompound(kept);
    bld.MakeCompound(others);
    bld.MakeCompound(both);
    bool anyOther = false;
    auto add = [&](TopoDS_Compound& to, const TopoDS_Shape& made) {
      if (made.IsNull() || !TopExp_Explorer(made, TopAbs_FACE).More()) return false;
      if (made.ShapeType() == TopAbs_COMPOUND) for (TopoDS_Iterator it(made); it.More(); it.Next()) { bld.Add(to, it.Value()); bld.Add(both, it.Value()); }
      else { bld.Add(to, made); bld.Add(both, made); }
      return true;
    };
    for (const auto& part : parts) {
      auto keep = std::make_unique<BRepAlgoAPI_Cut>(part, cutter, kernelProgress());
      if (!keep->IsDone()) return Body();
      add(kept, keep->Shape());
      steps.push_back(std::move(keep));
      if (!keepBoth) continue;
      auto other = std::make_unique<BRepAlgoAPI_Common>(part, cutter, kernelProgress());
      if (other->IsDone() && add(others, other->Shape())) anyOther = true;
      steps.push_back(std::move(other));
    }
    Every every{steps, {}};
    const TopoDS_Shape out = parts.size() == 1 && !steps.empty() ? steps.front()->Shape() : TopoDS_Shape(kept);

    if (keepBoth && anyOther) {
      // Both halves, as one compound of two solids: two bodies. The half
      // behind the plane stays the body it was; the half in front of it is
      // a new body, made by the split.
      TopTools_IndexedMapOfShape behind;
      TopExp::MapShapes(kept, TopAbs_SOLID, behind);
      TopExp::MapShapes(kept, TopAbs_SHELL, behind);
      TopExp::MapShapes(kept, TopAbs_FACE, behind);
      FeatureBuilder first(id);
      first.carry(base, every, both);
      return splitNamed(id, first.take(), both, [&](const TopoDS_Shape& piece) { return behind.Contains(piece); });
    }
    if (out.IsNull()) return Body();

    FeatureBuilder b(id);
    b.carry(base, every, out);
    nameByNeighbours(b, id, out, 0x53504C4954ull);       // the face the cut made
    nameRest(b, id, out, 0x53504C4954ull);
    b.deriveLowerCells();
    return b.take();
  } catch (const Standard_Failure&) { return Body(); }
}

Body thickenBody(FeatureId id, const Body& base, double t) {
  if (base.isNull()) return Body();
  if (!std::isfinite(t) || std::fabs(t) < Precision::Confusion()) return Body();
  try {
    BRepOffsetAPI_MakeThickSolid mk;
    // An empty face list means "offset every face", which is what thicken is.
    mk.MakeThickSolidByJoin(base.shape(), TopTools_ListOfShape(), t,
                            Precision::Confusion());
    if (!mk.IsDone()) return Body();
    TopoDS_Shape out = mk.Shape();
    if (out.IsNull()) return Body();
    // Thickened outwards, the kernel hands the result back inside out --
    // every face looking into the material, a volume below zero, and every
    // boolean after it wrong -- and sometimes as a closed skin rather than a
    // solid. Made a solid, and turned the right way round, face for face.
    auto outward = [](const TopoDS_Shape& x) -> TopoDS_Shape {
      TopoDS_Shape s = x;
      if (s.ShapeType() == TopAbs_SHELL && BRep_Tool::IsClosed(s)) {
        BRepBuilderAPI_MakeSolid ms(TopoDS::Shell(s));
        if (ms.IsDone()) s = ms.Solid();
      }
      if (s.ShapeType() != TopAbs_SOLID) return s;
      TopoDS_Solid so = TopoDS::Solid(s);
      BRepLib::OrientClosedSolid(so);
      GProp_GProps g;
      BRepGProp::VolumeProperties(so, g);
      if (g.Mass() < 0) so.Reverse();
      return so;
    };
    if (out.ShapeType() == TopAbs_COMPOUND) {
      BRep_Builder bb;
      TopoDS_Compound c;
      bb.MakeCompound(c);
      for (TopoDS_Iterator it(out); it.More(); it.Next()) bb.Add(c, outward(it.Value()));
      out = c;
    } else out = outward(out);

    // The same postcondition Shell needs, for the same reason: at a thickness
    // it cannot honour, OCCT reports success and returns the ORIGINAL solid.
    // Thicker is more material and thinner is less, and less is still some.
    GProp_GProps before, after;
    BRepGProp::VolumeProperties(base.shape(), before);
    BRepGProp::VolumeProperties(out, after);
    const double eps = Precision::Confusion();
    if (before.Mass() > eps) {
      if (t > 0 && !(after.Mass() > before.Mass() + eps)) return Body();
      if (t < 0 && !(after.Mass() > eps && after.Mass() < before.Mass() - eps)) return Body();
    } else if (std::fabs(after.Mass() - before.Mass()) < eps) return Body();
    // And a sound shape: on a part with thin walls or tight corners the
    // offset hands back one whose faces cross each other, and says it is
    // done.
    if (!BRepCheck_Analyzer(out).IsValid()) return Body();

    // Every face is the face it was, moved out or in: it keeps its name, and
    // what stood on it stands on it still. (The offset reports each as
    // "generated from" the old one, not as the old one "modified", so asked
    // only for the second none of them had a name at all.) The rounds an
    // outward offset puts along the edges and at the corners are named after
    // the edge or the corner each came from.
    FeatureBuilder b(id);
    b.setShape(out);
    TopTools_IndexedMapOfShape made;
    TopExp::MapShapes(out, TopAbs_FACE, made);
    auto faceFrom = [&](const TopoDS_Shape& s) -> TopoDS_Shape {
      for (int pass = 0; pass < 2; ++pass) {
        try {
          const TopTools_ListOfShape& l = pass == 0 ? mk.Generated(s) : mk.Modified(s);
          for (TopTools_ListOfShape::Iterator it(l); it.More(); it.Next())
            if (it.Value().ShapeType() == TopAbs_FACE && made.Contains(it.Value())) return made.FindKey(made.FindIndex(it.Value()));
        } catch (const Standard_Failure&) {}
      }
      if (s.ShapeType() == TopAbs_FACE && made.Contains(s)) return made.FindKey(made.FindIndex(s));
      return TopoDS_Shape();
    };
    for (const auto& k : base.keys()) {
      const Resolved r = base.resolve(k);
      if (r.conf != Confidence::Exact || r.shapes.empty()) continue;
      const TopoDS_Shape now = faceFrom(r.one());
      if (now.IsNull()) continue;
      if (k.kind == Kind::Face) { b.bind(k, now); continue; }
      ElementKey probe;
      if (b.body().keyOf(now, probe)) continue;
      ElementKey n;
      n.feature = id; n.kind = Kind::Face; n.prov = Provenance::Generated;
      n.parent = k.hash();
      n.seed = hashCombine(k.hash(), 0x54484B4E);
      b.bind(n, now);
    }
    nameRest(b, id, out, 0x54484B4Eull);
    b.deriveLowerCells();
    return b.take();
  } catch (const Standard_Failure&) { return Body(); }
}

Body cut (FeatureId id, const Body& base, const Body& tool) {
  return booleanOp<BRepAlgoAPI_Cut>(id, base, tool);
}
Body fuse(FeatureId id, const Body& base, const Body& tool) {
  return booleanOp<BRepAlgoAPI_Fuse>(id, base, tool);
}

Body filletEdges(FeatureId id, const Body& base, double radius,
                 bool (*pred)(const TopoDS_Shape&)) {
  BRepFilletAPI_MakeFillet mf(base.shape());
  std::vector<std::pair<TopoDS_Shape, ElementKey>> seeded;
  int added = 0;
  for (TopExp_Explorer e(base.shape(), TopAbs_EDGE); e.More(); e.Next()) {
    const TopoDS_Shape& ed = e.Current();
    if (pred && !pred(ed)) continue;
    ElementKey ek;
    if (!base.keyOf(ed, ek)) continue;      // unnamed edge: skip, never guess
    mf.Add(radius, TopoDS::Edge(ed));
    seeded.emplace_back(ed, ek);
    ++added;
  }
  if (!added) return base;
  mf.Build(kernelProgress());
  if (!mf.IsDone()) return Body();

  BRepCheck_Analyzer an(mf.Shape());
  if (!an.IsValid()) return Body();

  FeatureBuilder b(id);
  b.carry(base, mf, mf.Shape());
  // Each fillet face is named from the edge that produced it. That edge key
  // is itself derived from its two bounding faces, so the fillet's name is
  // ultimately grounded in faces and survives dimension changes.
  for (const auto& sk : seeded) {
    TopTools_ListOfShape gen;
    try {
      const TopTools_ListOfShape& g = mf.Generated(sk.first);
      for (TopTools_ListOfShape::Iterator it(g); it.More(); it.Next()) gen.Append(it.Value());
    } catch (...) {}
    int n = 0;
    for (const TopoDS_Shape& made : inPlaceOrder(gen)) {
      ElementKey k;
      k.feature = id; k.kind = Kind::Face; k.prov = Provenance::Generated;
      k.parent  = sk.second.hash();
      k.seed = hashCombine(sk.second.hash(), n == 0 ? 0 : hashCombine(0x4E5448ull, std::uint64_t(n)));
      b.bind(k, made);
      ++n;
    }
  }
  // And the patches at the corners, where three of them meet.
  nameByNeighbours(b, id, mf.Shape(), 0x424C454E44ull);
  b.deriveLowerCells();
  return b.take();
}

namespace {

// unify(), flat faces only. The full one can spin for ever on a round that
// has been made longer, and no round needs joining where this is used.
TopoDS_Shape unifyFlat(const TopoDS_Shape& s, ShapeUpgrade_UnifySameDomain& u) {
  return unifySafely(s, u, true);
}

// The solid between a flat, straight-edged face and where it will be, `dist`
// along its normal, each side of it lying in the plane of the face that is
// over that edge now. Added on, or cut away, it moves the face and lets the
// faces around it grow or shrink along their own planes -- which a plain slab
// cannot do when they lean, as a chamfer or a drafted wall does. Null when
// the face is not of that kind or an edge of it would shrink to nothing on
// the way; `leaning` says whether any face around it leans at all.
TopoDS_Shape wedgeOf(const TopoDS_Shape& whole, const TopoDS_Face& f, double dist, bool& leaning) {
  leaning = false;
  const TopoDS_Shape none;
  if (BRepAdaptor_Surface(f).GetType() != GeomAbs_Plane) return none;
  const gp_Vec n(normalAt(f));
  TopTools_IndexedDataMapOfShapeListOfShape facesOf;
  TopExp::MapShapesAndAncestors(whole, TopAbs_EDGE, TopAbs_FACE, facesOf);

  auto polygon = [](const std::vector<gp_Pnt>& pts) {
    BRepBuilderAPI_MakePolygon p;
    for (const auto& q : pts) p.Add(q);
    p.Close();
    return BRepBuilderAPI_MakeFace(p.Wire(), Standard_True).Face();
  };

  struct Side { gp_Pnt from; gp_Vec across; };    // where an edge starts, and the normal of the face over it
  const TopoDS_Wire outer = BRepTools::OuterWire(f);
  TopoDS_Shape body;
  std::vector<TopoDS_Shape> holes;
  for (TopExp_Explorer w(f, TopAbs_WIRE); w.More(); w.Next()) {
    const TopoDS_Wire wire = TopoDS::Wire(w.Current());
    std::vector<Side> sides;
    for (BRepTools_WireExplorer x(wire, f); x.More(); x.Next()) {
      const TopoDS_Edge e = x.Current();
      if (BRepAdaptor_Curve(e).GetType() != GeomAbs_Line) return none;
      const int at = facesOf.FindIndex(e);
      if (!at) return none;
      TopoDS_Face g;
      for (TopTools_ListOfShape::Iterator it(facesOf(at)); it.More(); it.Next())
        if (!it.Value().IsSame(f)) g = TopoDS::Face(it.Value());
      if (g.IsNull()) return none;
      BRepAdaptor_Surface sg(g);
      if (sg.GetType() != GeomAbs_Plane) return none;
      const gp_Vec m(sg.Plane().Axis().Direction());
      if (std::fabs(m.Dot(n)) > 1e-7) leaning = true;
      sides.push_back({BRep_Tool::Pnt(x.CurrentVertex()), m});
    }
    const std::size_t k = sides.size();
    if (k < 3) return none;

    // Each corner slides along the line where the two faces over it meet.
    std::vector<gp_Pnt> from(k), to(k);
    for (std::size_t i = 0; i < k; ++i) {
      const Side& here = sides[i];
      const Side& prev = sides[(i + k - 1) % k];
      gp_Vec t = prev.across.Crossed(here.across);
      if (t.Magnitude() < 1e-9) {
        // One plane over both edges: along it, square to the edge.
        t = gp_Vec(here.from, sides[(i + 1) % k].from).Crossed(here.across);
        if (t.Magnitude() < 1e-12) return none;
      }
      const double rise = t.Dot(n);
      if (std::fabs(rise) < 1e-9 * t.Magnitude()) return none;
      const gp_Vec move = t * (dist / rise);
      if (move.Magnitude() > 50 * std::fabs(dist)) return none;   // all but flat on the face: no telling where it ends
      from[i] = here.from;
      to[i] = here.from.Translated(move);
    }
    for (std::size_t i = 0; i < k; ++i) {
      const gp_Vec a(from[i], from[(i + 1) % k]), b(to[i], to[(i + 1) % k]);
      if (b.Magnitude() < 1e-6 || a.Dot(b) <= 0) return none;     // an edge gone, or turned round
    }

    BRepBuilderAPI_Sewing sew(1e-6);
    sew.Add(polygon(from));
    sew.Add(polygon(to));
    for (std::size_t i = 0; i < k; ++i) {
      const std::size_t j = (i + 1) % k;
      sew.Add(polygon({from[i], from[j], to[j], to[i]}));
    }
    sew.Perform();
    const TopoDS_Shape sh = sew.SewedShape();
    if (sh.IsNull() || sh.ShapeType() != TopAbs_SHELL) return none;
    BRepBuilderAPI_MakeSolid ms(TopoDS::Shell(sh));
    if (!ms.IsDone()) return none;
    TopoDS_Solid solid = ms.Solid();
    BRepLib::OrientClosedSolid(solid);
    if (BRepCheck_Analyzer(solid).IsValid() != Standard_True) return none;
    if (wire.IsSame(outer)) body = solid;
    else holes.push_back(solid);
  }
  if (body.IsNull()) return none;
  for (const auto& h : holes) {
    BRepAlgoAPI_Cut cut(body, h, kernelProgress());
    if (!cut.IsDone() || cut.HasErrors()) return none;
    body = cut.Shape();
  }
  return body;
}

// A face moved along its normal on a solid where nothing runs smoothly into
// it. Two ways: a slab added or taken away under a flat face, and OCCT's
// local offset, which lengthens or shortens the faces around it.
//
// `stay` holds a point of each face that carries on smoothly from this one --
// the other piece of a split face. Those are not part of the move: they stay
// where they are, and a wall (`steps` of them at most) appears between.
Body offsetFaceSharp(FeatureId id, const Body& base, const ElementKey& faceKey, const TopoDS_Face& f, double dist,
                     const std::vector<gp_Pnt>& stay = {}, int steps = 0) {
  const int nBefore = faceCountOf(base.shape());
  gp_Pnt on;
  gp_Dir out;
  if (!pointIn(f, on, out)) return Body();

  // A face move: the same faces as before, a valid shape, and material gone
  // the way that was asked -- out along the normal adds, in takes away. The
  // last part matters: a slab cut out of thin air leaves a perfectly valid
  // solid that has not changed at all. And what was to stay has stayed: the
  // local offset cannot tell two faces that meet smoothly apart, and moved
  // both pieces of a split face as one.
  // What bounds a volume: solids, and closed skins not yet made into one.
  auto closedParts = [](const TopoDS_Shape& s) {
    int n = 0;
    for (TopExp_Explorer e(s, TopAbs_SOLID); e.More(); e.Next()) ++n;
    for (TopExp_Explorer e(s, TopAbs_SHELL, TopAbs_SOLID); e.More(); e.Next()) if (BRep_Tool::IsClosed(e.Current())) ++n;
    return n;
  };
  const int partsBefore = closedParts(base.shape());
  Bnd_Box boxBefore;
  BRepBndLib::Add(base.shape(), boxBefore);
  auto accept = [&](const TopoDS_Shape& s) {
    if (s.IsNull()) return false;
    const int n = faceCountOf(s);
    if (n < nBefore || n > nBefore + steps) return false;
    if (BRepCheck_Analyzer(s).IsValid() != Standard_True) return false;
    // A solid is a solid still, and about the size it was. The kernel's own
    // face moves can hand back an open skin flung millions of millimetres
    // wide that passes its validity check -- a pull on the bottom of a box
    // with a round down one corner did -- and with no solid in it there was
    // nothing here to say it was not what had been asked for.
    if (closedParts(s) != partsBefore) return false;
    if (!boxBefore.IsVoid()) {
      Bnd_Box now;
      BRepBndLib::Add(s, now);
      if (now.IsVoid()) return false;
      Bnd_Box most = boxBefore;
      most.Enlarge(50 * std::fabs(dist) + 1e-3);
      Standard_Real x0, y0, z0, x1, y1, z1, X0, Y0, Z0, X1, Y1, Z1;
      now.Get(x0, y0, z0, x1, y1, z1);
      most.Get(X0, Y0, Z0, X1, Y1, Z1);
      if (x0 < X0 || y0 < Y0 || z0 < Z0 || x1 > X1 || y1 > Y1 || z1 > Z1) return false;
    }
    if (!stay.empty() && TopExp_Explorer(s, TopAbs_SOLID).More())
      for (const gp_Pnt& p : stay)
        if (BRepClass3d_SolidClassifier(s, p, 1e-6).State() != TopAbs_ON) return false;
    return materialFollowed(s, on, out, dist);
  };
  const bool alone = stay.empty();      // rungs 1 and 2 name no wall, and make none
  // The moved face under every name it had, not only the one it was picked
  // by: the side of an L made of two boxes is the side of each.
  auto allItsNames = [&](FeatureBuilder& b) {
    const Resolved now = b.body().resolve(faceKey);
    if (now.conf != Confidence::Exact || now.shapes.empty()) return;
    for (const auto& k : base.keys()) {
      if (k.kind != Kind::Face || k == faceKey) continue;
      const Resolved was = base.resolve(k);
      if (was.conf != Confidence::Exact || was.shapes.empty() || !was.one().IsSame(f)) continue;
      if (b.body().resolve(k).conf == Confidence::Lost) b.bind(k, now.one());
    }
  };

  // Rung 1: prism, planar faces only. E1: wins the cut direction.
  if (alone) try {
    BRepAdaptor_Surface sa(f);
    if (sa.GetType() == GeomAbs_Plane) {
      gp_Dir n = normalAt(f);
      if (dist < 0) n.Reverse();
      BRepFeat_MakePrism mk;
      mk.Init(base.shape(), f, f, n, dist >= 0 ? 1 : 0, Standard_False);
      mk.Perform(std::fabs(dist));
      if (mk.IsDone() && accept(mk.Shape())) {
        FeatureBuilder b(id);
        b.carry(base, mk, mk.Shape());
        rebindMovedFace(b, faceKey, f, mk.Shape(), nullptr, &mk);
        allItsNames(b);
        rebindBySurface(b, base, mk.Shape());
        // (Nothing is to be left without a name, whatever was not found.)
        nameRest(b, id, mk.Shape(), 0x4F464653ull);
        b.deriveLowerCells();
        return b.take();
      }
    }
  } catch (...) {}

  // Rung 2: local surface offset with adjacent-face re-healing.
  if (alone) try {
    BRepOffset_MakeOffset mko;
    mko.Initialize(base.shape(), 0.0, 1e-7, BRepOffset_Skin,
                   Standard_False, Standard_False, GeomAbs_Intersection,
                   Standard_False, Standard_False);
    mko.SetOffsetOnFace(f, dist);
    mko.MakeOffsetShape();
    if (mko.IsDone() && accept(mko.Shape())) {
      FeatureBuilder b(id);
      b.carry(base, mko, mko.Shape());
      // BRepOffset_MakeOffset reports the moved face through its own image
      // map, not through Modified(). Without this the pushed face loses its
      // name and cannot be pushed a second time -- which is the core
      // interaction, so it has to be exact.
      rebindMovedFace(b, faceKey, f, mko.Shape(), &mko.OffsetFacesFromShapes(), nullptr);
      allItsNames(b);
      // Nor does it report the faces around it, which it made longer.
      rebindBySurface(b, base, mko.Shape());
      nameRest(b, id, mko.Shape(), 0x4F464653ull);
      b.deriveLowerCells();
      return b.take();
    }
  } catch (...) {}

  // Rungs 3 and 4 add or cut a solid and join the pieces that leaves. `step`
  // is the history of the boolean; the moved face is found by where it is.
  auto joinedUp = [&](const TopoDS_Shape& made, HistoryChain::Step step, bool flatOnly = true) {
    ShapeUpgrade_UnifySameDomain u;
    const TopoDS_Shape joined = flatOnly ? unifyFlat(made, u) : unifySafely(made, u);
    TopoDS_Face now = accept(joined) ? movedPlanarFace(joined, f, dist) : TopoDS_Face();
    if (now.IsNull() && accept(joined) && BRepAdaptor_Surface(f).GetType() != GeomAbs_Plane) {
      // A curved face: the one that now passes through where its point went.
      const TopoDS_Vertex at = BRepBuilderAPI_MakeVertex(on.Translated(gp_Vec(out) * dist));
      for (TopExp_Explorer x(joined, TopAbs_FACE); x.More() && now.IsNull(); x.Next()) {
        const TopoDS_Face c = TopoDS::Face(x.Current());
        if (BRepAdaptor_Surface(c).GetType() != BRepAdaptor_Surface(f).GetType()) continue;
        BRepExtrema_DistShapeShape gap(at, c);
        if (gap.IsDone() && gap.Value() < 1e-6) now = c;
      }
    }
    if (now.IsNull()) return Body();
    HistoryChain chain;
    chain.steps.push_back([&](const TopoDS_Shape& s, TopTools_ListOfShape&) { return !s.IsSame(f); });
    chain.steps.push_back(step);
    chain.steps.push_back([&](const TopoDS_Shape& s, TopTools_ListOfShape& m) {
      const Handle(BRepTools_History)& h = u.History();
      if (h.IsNull()) return true;
      if (h->IsRemoved(s)) return false;
      m = h->Modified(s);
      return true;
    });
    FeatureBuilder b(id);
    b.carry(base, chain, joined);
    ElementKey other;
    if (b.body().keyOf(now, other)) return Body();
    b.bind(faceKey, now);
    allItsNames(b);
    rebindBySurface(b, base, joined);
    nameRest(b, id, joined, 0x4F464653ull);
    b.deriveLowerCells();
    return b.take();
  };

  // Rung 3: a slab added on leaves each face around it in two pieces. Joined
  // again they are the faces there were, and one of them has moved.
  try {
    if (BRepAdaptor_Surface(f).GetType() == GeomAbs_Plane) {
      gp_Dir n = normalAt(f);
      if (dist < 0) n.Reverse();
      BRepFeat_MakePrism mk;
      mk.Init(base.shape(), f, f, n, dist >= 0 ? 1 : 0, Standard_False);
      mk.Perform(std::fabs(dist));
      if (mk.IsDone()) {
        Body out = joinedUp(mk.Shape(), HistoryChain::of(mk));
        if (!out.isNull()) return out;
      }
    }
  } catch (...) {}

  // Rung 3b: every face round it stands square to it -- flat walls, and
  // rounds that run straight down to it. Then the move is a slab of the
  // face's own outline, added on or cut away, and each wall and each round
  // joined to the length of itself the slab brought. The kernel's own two
  // ways above give up on, or make nonsense of, the bottom of a box with a
  // round down one corner.
  if (alone) try {
    bool square = BRepAdaptor_Surface(f).GetType() == GeomAbs_Plane;
    const gp_Vec n(normalAt(f));
    if (square) {
      TopTools_IndexedDataMapOfShapeListOfShape facesOf;
      TopExp::MapShapesAndAncestors(base.shape(), TopAbs_EDGE, TopAbs_FACE, facesOf);
      for (TopExp_Explorer x(f, TopAbs_EDGE); x.More() && square; x.Next()) {
        const int at = facesOf.FindIndex(x.Current());
        if (!at) { square = false; break; }
        for (TopTools_ListOfShape::Iterator it(facesOf(at)); it.More() && square; it.Next()) {
          if (it.Value().IsSame(f)) continue;
          BRepAdaptor_Surface sg(TopoDS::Face(it.Value()));
          if (sg.GetType() == GeomAbs_Plane) square = std::fabs(gp_Vec(sg.Plane().Axis().Direction()).Dot(n)) < 1e-7;
          else if (sg.GetType() == GeomAbs_Cylinder) square = sg.Cylinder().Axis().Direction().IsParallel(gp_Dir(n), 1e-7);
          else square = false;
        }
      }
    }
    if (square) {
      BRepPrimAPI_MakePrism slab(f, n * dist);
      slab.Build(kernelProgress());
      if (slab.IsDone() && !slab.Shape().IsNull()) {
        // The side an arc sweeps is kept by the kernel as "an arc, swept",
        // which is not the cylinder the round is as far as joining the two
        // goes: made the cylinder it is first.
        TopoDS_Shape tool = slab.Shape();
        try {
          const TopoDS_Shape plain = ShapeCustom::SweptToElementary(tool);
          if (!plain.IsNull()) tool = plain;
        } catch (const Standard_Failure&) {}
        std::unique_ptr<BRepAlgoAPI_BooleanOperation> op;
        if (dist > 0) op = std::make_unique<BRepAlgoAPI_Fuse>();
        else op = std::make_unique<BRepAlgoAPI_Cut>();
        TopTools_ListOfShape args, tools;
        args.Append(base.shape());
        tools.Append(tool);
        op->SetArguments(args);
        op->SetTools(tools);
        op->SetRunParallel(Standard_False);
        op->Build(kernelProgress());
        if (op->IsDone() && !op->HasErrors()) {
          Body out = joinedUp(op->Shape(), HistoryChain::of(*op), false);
          if (!out.isNull()) return out;
        }
      }
    }
  } catch (...) {}

  // Rung 4: the faces around it lean, and one of them has to gain or lose an
  // edge as it moves -- the corner of a chamfered block, where four faces
  // meet. The local offset cannot change which faces touch; a wedge can.
  try {
    bool leaning = false;
    const TopoDS_Shape wedge = wedgeOf(base.shape(), f, dist, leaning);
    if (!wedge.IsNull() && leaning) {
      std::unique_ptr<BRepAlgoAPI_BooleanOperation> op;
      if (dist > 0) op = std::make_unique<BRepAlgoAPI_Fuse>();
      else op = std::make_unique<BRepAlgoAPI_Cut>();
      TopTools_ListOfShape args, tools;
      args.Append(base.shape());
      tools.Append(wedge);
      op->SetArguments(args);
      op->SetTools(tools);
      op->SetRunParallel(Standard_False);
      op->Build(kernelProgress());
      if (op->IsDone() && !op->HasErrors()) {
        Body out = joinedUp(op->Shape(), HistoryChain::of(*op));
        if (!out.isNull()) return out;
      }
    }
  } catch (...) {}

  // Rung 5: one piece of a curved face (a cylinder's wall split at mid
  // height): the piece thickened on its own, outward or inward, and that
  // added or taken away. The rest of the wall is not touched.
  if (!alone) try {
    if (BRepAdaptor_Surface(f).GetType() != GeomAbs_Plane) {
      BRepOffset_MakeOffset thick;
      thick.Initialize(f, dist, 1e-6, BRepOffset_Skin, Standard_False, Standard_False, GeomAbs_Intersection, Standard_True);
      thick.MakeOffsetShape();
      if (thick.IsDone() && !thick.Shape().IsNull()) {
        std::unique_ptr<BRepAlgoAPI_BooleanOperation> op;
        if (dist > 0) op = std::make_unique<BRepAlgoAPI_Fuse>();
        else op = std::make_unique<BRepAlgoAPI_Cut>();
        TopTools_ListOfShape args, tools;
        args.Append(base.shape());
        tools.Append(thick.Shape());
        op->SetArguments(args);
        op->SetTools(tools);
        op->SetRunParallel(Standard_False);
        op->Build(kernelProgress());
        if (op->IsDone() && !op->HasErrors()) {
          Body out = joinedUp(op->Shape(), HistoryChain::of(*op));
          if (!out.isNull()) return out;
        }
      }
    }
  } catch (...) {}

  return Body();
}

// A round: a cylindrical face that runs smoothly into the face on each side
// of it along a straight edge -- what a fillet between two flat faces leaves.
struct Round {
  TopoDS_Face face, sideA, sideB;
  ElementKey key, a, b;
  bool named = false;
  double r = 0;
  gp_Pnt at;                 // its middle, to find its edge again once it is gone
  bool convex = true;
  double spread = 0;         // how far its middle sits from the corner it rounds, per unit of radius
};

// The rounds of a solid and what joins them, as far as moving one face needs.
class Blends {
public:
  explicit Blends(const Body& b) : myBase(b) {
    TopExp::MapShapesAndAncestors(b.shape(), TopAbs_EDGE, TopAbs_FACE, myFacesOf);
  }

  std::vector<Round> rounds;
  std::vector<TopoDS_Face> corners;   // the patches where three rounds meet

  TopoDS_Face across(const TopoDS_Shape& edge, const TopoDS_Shape& from) const {
    const int i = myFacesOf.FindIndex(edge);
    if (!i) return TopoDS_Face();
    for (TopTools_ListOfShape::Iterator it(myFacesOf(i)); it.More(); it.Next())
      if (!it.Value().IsSame(from)) return TopoDS::Face(it.Value());
    return TopoDS_Face();
  }

  static bool normalOn(const TopoDS_Edge& e, const TopoDS_Face& f, gp_Vec& n) {
    try {
      BRepAdaptor_Curve2d c2(e, f);
      const gp_Pnt2d uv = c2.Value(0.5 * (c2.FirstParameter() + c2.LastParameter()));
      gp_Pnt p;
      BRepGProp_Face(f).Normal(uv.X(), uv.Y(), p, n);
      if (n.Magnitude() < 1e-12) return false;
      n.Normalize();
      return true;
    } catch (const Standard_Failure&) { return false; }
  }

  // The two faces carry on into each other across the edge without a crease.
  static bool smooth(const TopoDS_Edge& e, const TopoDS_Face& a, const TopoDS_Face& b) {
    gp_Vec na, nb;
    return normalOn(e, a, na) && normalOn(e, b, nb) && na.Dot(nb) > std::cos(1.0 * M_PI / 180);
  }

  bool roundOf(const TopoDS_Face& n, Round& out) const {
    try {
      BRepAdaptor_Surface su(n);
      if (su.GetType() != GeomAbs_Cylinder) return false;
      const gp_Ax1 axis = su.Cylinder().Axis();
      std::vector<std::pair<TopoDS_Face, gp_Vec>> sides;
      for (TopExp_Explorer x(n, TopAbs_EDGE); x.More(); x.Next()) {
        const TopoDS_Edge e = TopoDS::Edge(x.Current());
        if (BRep_Tool::Degenerated(e)) continue;
        BRepAdaptor_Curve c(e);
        if (c.GetType() != GeomAbs_Line || !c.Line().Direction().IsParallel(axis.Direction(), 1e-6)) continue;
        const TopoDS_Face o = across(e, n);
        if (o.IsNull() || !smooth(e, n, o)) continue;
        bool seen = false;
        for (const auto& s : sides) if (s.first.IsSame(o)) seen = true;
        gp_Vec no;
        if (!seen && normalOn(e, o, no)) sides.push_back({o, no});
      }
      if (sides.size() != 2) return false;
      const double between = sides[0].second.Angle(sides[1].second);
      // Two faces looking the same way or straight away from each other have
      // no corner between them to round: that is a slot end, not a round.
      if (between < 1e-3 || between > M_PI - 1e-3) return false;
      // Between plain faces only. Taking a round out means running the faces
      // beside it on until they meet, and on a free-form face that is slow
      // at best.
      for (const auto& sd : sides) {
        const GeomAbs_SurfaceType t = BRepAdaptor_Surface(sd.first).GetType();
        if (t != GeomAbs_Plane && t != GeomAbs_Cylinder && t != GeomAbs_Cone) return false;
      }
      out = Round();
      out.face = n;
      out.sideA = sides[0].first;
      out.sideB = sides[1].first;
      if (!myBase.keyOf(out.sideA, out.a) || !myBase.keyOf(out.sideB, out.b)) return false;
      out.named = myBase.keyOf(n, out.key);
      out.r = su.Cylinder().Radius();
      out.spread = 1.0 / std::cos(0.5 * between) - 1.0;
      GProp_GProps g;
      BRepGProp::SurfaceProperties(n, g);
      out.at = g.CentreOfMass();
      // Convex when the material is on the axis side of the face.
      double u0, u1, v0, v1;
      BRepTools::UVBounds(n, u0, u1, v0, v1);
      gp_Pnt p;
      gp_Vec nn;
      BRepGProp_Face(n).Normal(0.5 * (u0 + u1), 0.5 * (v0 + v1), p, nn);
      const gp_Pnt onAxis = ElCLib::Value(ElCLib::Parameter(gp_Lin(axis), p), gp_Lin(axis));
      out.convex = gp_Vec(onAxis, p).Dot(nn) > 0;
      return true;
    } catch (const Standard_Failure&) { return false; }
  }

  static bool plain(const TopoDS_Face& f) {
    try {
      const GeomAbs_SurfaceType t = BRepAdaptor_Surface(f).GetType();
      return t == GeomAbs_Plane || t == GeomAbs_Cylinder || t == GeomAbs_Cone || t == GeomAbs_Sphere || t == GeomAbs_Torus;
    } catch (const Standard_Failure&) { return false; }
  }

  bool holds(const TopoDS_Face& f) const {
    for (const auto& r : rounds) if (r.face.IsSame(f)) return true;
    for (const auto& c : corners) if (c.IsSame(f)) return true;
    return false;
  }

  // Every round joined to the ones already held, through a shared edge or
  // through the patch at a corner: they were made together and have to be
  // made again together, or the ends where they meet come out wrong. False
  // when something smooth is joined on that cannot be made again.
  bool gather() {
    for (std::size_t i = 0; i < rounds.size(); ++i) {
      if (rounds.size() + corners.size() > 40) return false;   // a whole part's worth: not a local change any more
      const Round cur = rounds[i];
      for (TopExp_Explorer x(cur.face, TopAbs_EDGE); x.More(); x.Next()) {
        const TopoDS_Edge e = TopoDS::Edge(x.Current());
        const TopoDS_Face o = across(e, cur.face);
        if (o.IsNull() || o.IsSame(cur.sideA) || o.IsSame(cur.sideB) || holds(o)) continue;
        Round next;
        if (roundOf(o, next)) { rounds.push_back(next); continue; }
        // Whatever the round ends on is run on to close the gap it leaves:
        // quick for a plain face, minutes or never for a free-form one.
        if (!plain(o)) return false;
        if (!smooth(e, cur.face, o)) continue;             // an ordinary face the round ends on
        // A corner patch: every face around it is a round, or a face the rounds run into.
        std::vector<Round> around;
        for (TopExp_Explorer y(o, TopAbs_EDGE); y.More(); y.Next()) {
          if (BRep_Tool::Degenerated(TopoDS::Edge(y.Current()))) continue;
          const TopoDS_Face q = across(y.Current(), o);
          if (q.IsNull()) continue;
          if (!plain(q)) return false;
          Round rq;
          if (!roundOf(q, rq)) {
            // Rounds of different sizes meet in a patch that also touches one
            // of the faces they run between, and runs smoothly into it.
            if (smooth(TopoDS::Edge(y.Current()), o, q)) continue;
            return false;
          }
          around.push_back(rq);
        }
        corners.push_back(o);
        for (const auto& rq : around) if (!holds(rq.face)) rounds.push_back(rq);
      }
    }
    return true;
  }

private:
  const Body& myBase;
  TopTools_IndexedDataMapOfShapeListOfShape myFacesOf;
};

// The solid with the gathered rounds taken out: the edges they rounded are
// sharp again.
Body withoutRounds(FeatureId id, const Body& base, const Blends& net) {
  BRepAlgoAPI_Defeaturing df;
  df.SetShape(base.shape());
  for (const auto& rd : net.rounds) df.AddFaceToRemove(rd.face);
  for (const auto& c : net.corners) df.AddFaceToRemove(c);
  df.SetRunParallel(Standard_False);
  df.Build(kernelProgress());
  if (!df.IsDone() || df.HasErrors()) return Body();
  if (BRepCheck_Analyzer(df.Shape()).IsValid() != Standard_True) return Body();
  FeatureBuilder b(id);
  b.carry(base, df, df.Shape());
  rebindBySurface(b, base, df.Shape());
  b.deriveLowerCells();
  return b.take();
}

// A patch where gathered rounds meet, under the name it has, with the rounds
// it lies between: how it is known again once they have all been made anew.
struct CornerName { ElementKey key; std::vector<std::uint64_t> between; };
std::vector<CornerName> cornerNames(const Body& base, const Blends& net) {
  std::vector<CornerName> out;
  for (const auto& c : net.corners) {
    CornerName cn;
    if (!base.keyOf(c, cn.key)) continue;
    for (TopExp_Explorer x(c, TopAbs_EDGE); x.More(); x.Next()) {
      const TopoDS_Face o = net.across(x.Current(), c);
      if (o.IsNull()) continue;
      for (const auto& rd : net.rounds) if (rd.named && rd.face.IsSame(o)) cn.between.push_back(rd.key.hash());
    }
    std::sort(cn.between.begin(), cn.between.end());
    cn.between.erase(std::unique(cn.between.begin(), cn.between.end()), cn.between.end());
    if (!cn.between.empty()) out.push_back(cn);
  }
  return out;
}

// The gathered rounds made again on `sharp`, each on the edge between the
// two faces it ran between, each under the name it had -- and the patches
// where they meet (`corners`) under theirs.
Body roundAgain(FeatureId id, const Body& sharp, const std::vector<Round>& rounds, const std::vector<CornerName>& corners = {}) {
  TopTools_IndexedDataMapOfShapeListOfShape facesOf;
  TopExp::MapShapesAndAncestors(sharp.shape(), TopAbs_EDGE, TopAbs_FACE, facesOf);
  BRepFilletAPI_MakeFillet mk(sharp.shape());
  std::vector<std::pair<TopoDS_Edge, const Round*>> made;
  for (const auto& rd : rounds) {
    const Resolved ra = sharp.resolve(rd.a), rb = sharp.resolve(rd.b);
    if (ra.conf == Confidence::Lost || rb.conf == Confidence::Lost) return Body();
    TopoDS_Edge best;
    double bestD = 1e300;
    for (const auto& fa : ra.shapes)
      for (TopExp_Explorer x(fa, TopAbs_EDGE); x.More(); x.Next()) {
        const int i = facesOf.FindIndex(x.Current());
        if (!i) continue;
        bool shared = false;
        for (TopTools_ListOfShape::Iterator it(facesOf(i)); it.More() && !shared; it.Next())
          for (const auto& fb : rb.shapes) if (it.Value().IsSame(fb)) shared = true;
        if (!shared) continue;
        GProp_GProps g;
        BRepGProp::LinearProperties(x.Current(), g);
        const double d = g.CentreOfMass().Distance(rd.at);
        if (d < bestD) { bestD = d; best = TopoDS::Edge(x.Current()); }
      }
    if (best.IsNull()) return Body();
    bool twice = false;
    for (const auto& m : made) if (m.first.IsSame(best)) twice = true;
    if (twice) continue;
    mk.Add(rd.r, best);
    made.push_back({best, &rd});
  }
  mk.Build(kernelProgress());
  if (!mk.IsDone()) return Body();
  const TopoDS_Shape out = mk.Shape();
  if (out.IsNull() || BRepCheck_Analyzer(out).IsValid() != Standard_True) return Body();
  FeatureBuilder b(id);
  b.carry(sharp, mk, out);
  TopTools_IndexedMapOfShape outFaces;
  TopExp::MapShapes(out, TopAbs_FACE, outFaces);
  for (const auto& [edge, rd] : made) {
    if (!rd->named) continue;
    const TopTools_ListOfShape& gen = mk.Generated(edge);
    for (TopTools_ListOfShape::Iterator it(gen); it.More(); it.Next())
      if (it.Value().ShapeType() == TopAbs_FACE && outFaces.Contains(it.Value())) { b.bind(rd->key, it.Value()); break; }
  }
  // Faces the rounds touch are made again without a word about it: found by
  // the surface each lies on, or by being exactly where it was.
  rebindBySurface(b, sharp, out);
  if (!corners.empty()) {
    TopTools_IndexedDataMapOfShapeListOfShape around;
    TopExp::MapShapesAndAncestors(out, TopAbs_EDGE, TopAbs_FACE, around);
    std::vector<std::uint64_t> roundKeys;
    for (const auto& rd : rounds) if (rd.named) roundKeys.push_back(rd.key.hash());
    for (int i = 1; i <= outFaces.Extent(); ++i) {
      ElementKey has;
      if (b.body().keyOf(outFaces(i), has)) continue;
      std::vector<std::uint64_t> between;
      for (TopExp_Explorer x(outFaces(i), TopAbs_EDGE); x.More(); x.Next()) {
        const int at = around.FindIndex(x.Current());
        if (!at) continue;
        for (TopTools_ListOfShape::Iterator it(around(at)); it.More(); it.Next()) {
          ElementKey nk;
          if (it.Value().IsSame(outFaces(i)) || !b.body().keyOf(it.Value(), nk)) continue;
          if (std::find(roundKeys.begin(), roundKeys.end(), nk.hash()) != roundKeys.end()) between.push_back(nk.hash());
        }
      }
      std::sort(between.begin(), between.end());
      between.erase(std::unique(between.begin(), between.end()), between.end());
      for (const auto& cn : corners)
        if (cn.between == between) { b.bind(cn.key, outFaces(i)); break; }
    }
  }
  nameRest(b, id, out, 0x5245424Cull);     // corner patches there were none of before
  b.deriveLowerCells();
  return b.take();
}

// A draft of faces that rounds run off: the rounds out, the faces tilted,
// the rounds in again between the same faces.
Body draftAroundRounds(FeatureId id, const Body& base, const std::vector<ElementKey>& faces,
                       double angle, const gp_Dir& pullDir, const gp_Pln* fixedPlane) {
  try {
    Blends net(base);
    for (const auto& k : faces) {
      const Resolved r = base.resolve(k);
      if (r.conf == Confidence::Lost || r.shapes.empty() || r.one().ShapeType() != TopAbs_FACE) continue;
      const TopoDS_Face f = inPlace(base.shape(), TopoDS::Face(r.one()));
      for (TopExp_Explorer x(f, TopAbs_EDGE); x.More(); x.Next()) {
        const TopoDS_Edge e = TopoDS::Edge(x.Current());
        if (BRep_Tool::Degenerated(e)) continue;
        const TopoDS_Face o = net.across(e, f);
        if (o.IsNull() || net.holds(o) || !Blends::smooth(e, f, o)) continue;
        Round rd;
        if (!net.roundOf(o, rd)) return Body();
        net.rounds.push_back(rd);
      }
    }
    if (net.rounds.empty() || !net.gather()) return Body();
    const Body sharp = withoutRounds(id, base, net);
    if (sharp.isNull()) return Body();
    const Body tilted = draftAsIs(id, sharp, faces, angle, pullDir, fixedPlane);
    if (tilted.isNull()) return Body();
    // Where two rounds met square they may now meet through a small patch:
    // the count of faces is free to change, unlike in a face move.
    return roundAgain(id, tilted, net.rounds, cornerNames(base, net));
  } catch (const Standard_Failure&) { return Body(); }
}

}  // namespace

Body offsetFace(FeatureId id, const Body& base, const ElementKey& faceKey, double dist, std::string* why) {
  auto fail = [&](const char* text) {
    if (why && why->empty()) *why = text;
    return Body();
  };
  Resolved r = base.resolve(faceKey);
  if (r.conf == Confidence::Lost || r.shapes.empty()) return Body();
  const TopoDS_Face f = inPlace(base.shape(), TopoDS::Face(r.one()));
  const int nBefore = faceCountOf(base.shape());
  gp_Pnt on;
  gp_Dir outward;
  if (!pointIn(f, on, outward)) return fail("the face could not be moved");
  // The same test as for a plain move, on the finished result.
  auto accept = [&](const Body& b) {
    return !b.isNull() && faceCountOf(b.shape()) == nBefore && materialFollowed(b.shape(), on, outward, dist);
  };

  try {
    Blends net(base);

    // A round itself: pulled out or pushed in, it stays a round between the
    // same two faces at whatever radius puts its middle that far along.
    Round self;
    if (net.roundOf(f, self)) {
      if (self.spread < 1e-6) return fail("this round is too shallow to resize by moving it");
      const double radius = self.r + (self.convex ? -dist : dist) / self.spread;
      if (radius < 1e-3) return fail("moved that far, the round would be gone - delete it instead");
      net.rounds.push_back(self);
      if (!net.gather()) return fail("this round runs into a face that cannot be rebuilt around it");
      const Body sharp = withoutRounds(id, base, net);
      if (sharp.isNull()) return fail("the round could not be taken out to be resized");
      std::vector<Round> again = net.rounds;
      again.front().r = radius;
      const Body out = roundAgain(id, sharp, again, cornerNames(base, net));
      if (!accept(out)) return fail("no round of that size fits there");
      return out;
    }

    // Rounds running off the face go with it: out, the face moved, in again.
    // Any other face that carries on smoothly from it -- the other piece of
    // a split face -- stays put, and a wall appears between the two.
    bool tangentOther = false;
    std::vector<gp_Pnt> stay;
    int steps = 0;
    for (TopExp_Explorer x(f, TopAbs_EDGE); x.More(); x.Next()) {
      const TopoDS_Edge e = TopoDS::Edge(x.Current());
      if (BRep_Tool::Degenerated(e)) continue;
      const TopoDS_Face o = net.across(e, f);
      if (o.IsNull() || net.holds(o) || !Blends::smooth(e, f, o)) continue;
      Round rd;
      if (net.roundOf(o, rd)) net.rounds.push_back(rd);
      else {
        tangentOther = true;
        ++steps;
        gp_Pnt p;
        gp_Dir n;
        if (pointIn(o, p, n)) stay.push_back(p);
      }
    }
    if (!net.rounds.empty() && !tangentOther) {
      if (!net.gather()) return fail("the rounds next to this face run into something that cannot be rebuilt");
      const Body sharp = withoutRounds(id, base, net);
      if (sharp.isNull()) return fail("the rounds next to this face could not be taken out to move it");
      const Resolved rs = sharp.resolve(faceKey);
      if (rs.conf != Confidence::Exact) return fail("the face could not be followed once its rounds were taken out");
      const Body moved = offsetFaceSharp(id, sharp, faceKey, inPlace(sharp.shape(), TopoDS::Face(rs.one())), dist);
      if (moved.isNull()) return fail("the face could not be moved that far");
      const Body out = roundAgain(id, moved, net.rounds, cornerNames(base, net));
      if (!accept(out)) return fail("the rounds next to this face do not fit once it is moved that far");
      return out;
    }

    const Body out = offsetFaceSharp(id, base, faceKey, f, dist, stay, steps);
    if (!out.isNull()) return out;
    if (!tangentOther) {
      // Rounds that END on the face -- one running down the corner of a box
      // to its bottom -- get longer or shorter as it moves, which neither of
      // the kernel's face moves will do and the join of a round to more of
      // itself will not either. So they go the way of the rounds that run
      // off it: out (with every round made along with them), the face
      // moved on what is then a plain solid, and in again.
      Blends ends(base);
      for (TopExp_Explorer x(f, TopAbs_EDGE); x.More(); x.Next()) {
        const TopoDS_Edge e = TopoDS::Edge(x.Current());
        if (BRep_Tool::Degenerated(e)) continue;
        const TopoDS_Face o = ends.across(e, f);
        if (o.IsNull() || ends.holds(o)) continue;
        Round rd;
        if (ends.roundOf(o, rd)) ends.rounds.push_back(rd);
      }
      if (!ends.rounds.empty() && ends.gather()) {
        const Body sharp = withoutRounds(id, base, ends);
        const Resolved rs = sharp.isNull() ? Resolved() : sharp.resolve(faceKey);
        if (!sharp.isNull() && rs.conf == Confidence::Exact && !rs.shapes.empty()) {
          const Body moved = offsetFaceSharp(id, sharp, faceKey, inPlace(sharp.shape(), TopoDS::Face(rs.one())), dist);
          if (!moved.isNull()) {
            const Body again = roundAgain(id, moved, ends.rounds, cornerNames(base, ends));
            if (accept(again)) return again;
          }
        }
      }
    }
    return fail(tangentOther ? "a face next to this one runs smoothly into it, so it cannot be moved on its own"
                             : "the face could not be moved that far");
  } catch (const Standard_Failure&) { return fail("the face could not be moved"); }
}

// ------------------------------------------------- keyed fillet / chamfer

namespace {

bool containsSame(const std::vector<TopoDS_Shape>& v, const TopoDS_Shape& s) {
  for (const auto& x : v) if (x.IsSame(s)) return true;
  return false;
}
bool containsSame(const TopTools_ListOfShape& l, const TopoDS_Shape& s) {
  for (TopTools_ListOfShape::Iterator it(l); it.More(); it.Next())
    if (it.Value().IsSame(s)) return true;
  return false;
}

// Tangent of an edge at one of its own vertices. Returns false at a
// degenerate parameter rather than inventing a direction.
bool edgeTangentAt(const TopoDS_Edge& e, const TopoDS_Vertex& v, gp_Dir& out) {
  try {
    const Standard_Real p = BRep_Tool::Parameter(v, e);
    BRepAdaptor_Curve c(e);
    gp_Pnt pt; gp_Vec d1;
    c.D1(p, pt, d1);
    if (d1.Magnitude() < Precision::Confusion()) return false;
    out = gp_Dir(d1);
    return true;
  } catch (...) { return false; }
}

// Outward surface normal of a face at a vertex lying on it. Evaluated AT the
// vertex, not at the face's UV midpoint: on a cylinder the two differ by
// most of a right angle, and the junction is the only place the comparison
// means anything.
bool faceNormalAt(const TopoDS_Face& f, const TopoDS_Vertex& v, gp_Dir& out) {
  try {
    const gp_Pnt2d uv = BRep_Tool::Parameters(v, f);
    GeomLProp_SLProps p(BRep_Tool::Surface(f), uv.X(), uv.Y(), 1, 1e-7);
    if (!p.IsNormalDefined()) return false;
    gp_Dir n = p.Normal();
    if (f.Orientation() == TopAbs_REVERSED) n.Reverse();
    out = n;
    return true;
  } catch (...) { return false; }
}

// Undirected angle: an edge's tangent has no meaningful sign here, since
// which end of the curve the shared vertex sits at is an accident of how the
// kernel happened to orient it.
double axisAngle(const gp_Dir& a, const gp_Dir& b) {
  const double t = a.Angle(b);
  return t > M_PI_2 ? M_PI - t : t;
}

// Do `a` and `b`, which meet at `v`, continue each other smoothly?
//
// Both conditions are needed. The curves must be G1 across v, or a box corner
// -- three mutually perpendicular edges sharing a vertex -- would chain into
// the whole wireframe. And the faces on either side must line up: pair a's
// two faces against b's two and require both pairs' normals to agree. That
// second test is the "angle between adjacent face normals" one, evaluated
// where the two edges actually meet.
bool continuesSmoothly(const TopoDS_Edge& a, const TopoDS_Edge& b,
                       const TopoDS_Vertex& v,
                       const TopTools_ListOfShape& fa,
                       const TopTools_ListOfShape& fb,
                       double angTol) {
  gp_Dir ta, tb;
  if (!edgeTangentAt(a, v, ta) || !edgeTangentAt(b, v, tb)) return false;
  if (axisAngle(ta, tb) > angTol) return false;

  gp_Dir na[2], nb[2];
  int ia = 0, ib = 0;
  for (TopTools_ListOfShape::Iterator it(fa); it.More() && ia < 2; it.Next())
    if (faceNormalAt(TopoDS::Face(it.Value()), v, na[ia])) ++ia;
  for (TopTools_ListOfShape::Iterator it(fb); it.More() && ib < 2; it.Next())
    if (faceNormalAt(TopoDS::Face(it.Value()), v, nb[ib])) ++ib;
  if (ia != 2 || ib != 2) return false;

  const double p0 = std::max(na[0].Angle(nb[0]), na[1].Angle(nb[1]));
  const double p1 = std::max(na[0].Angle(nb[1]), na[1].Angle(nb[0]));
  return std::min(p0, p1) <= angTol;
}

// Breadth-first walk of the tangent chain `seed` belongs to.
void growChain(const TopoDS_Edge& seed,
               const TopTools_IndexedDataMapOfShapeListOfShape& vertEdges,
               const TopTools_IndexedDataMapOfShapeListOfShape& edgeFaces,
               double angTol,
               TopTools_ListOfShape& out) {
  TopTools_ListOfShape queue;
  out.Append(seed);
  queue.Append(seed);
  while (!queue.IsEmpty()) {
    const TopoDS_Edge cur = TopoDS::Edge(queue.First());
    queue.RemoveFirst();
    if (!edgeFaces.Contains(cur)) continue;
    const TopTools_ListOfShape& fcur = edgeFaces.FindFromKey(cur);
    for (TopExp_Explorer ve(cur, TopAbs_VERTEX); ve.More(); ve.Next()) {
      const TopoDS_Vertex v = TopoDS::Vertex(ve.Current());
      if (!vertEdges.Contains(v)) continue;
      const TopTools_ListOfShape& nbrs = vertEdges.FindFromKey(v);
      for (TopTools_ListOfShape::Iterator it(nbrs); it.More(); it.Next()) {
        const TopoDS_Edge nxt = TopoDS::Edge(it.Value());
        if (nxt.IsSame(cur) || containsSame(out, nxt)) continue;
        if (!edgeFaces.Contains(nxt)) continue;
        if (!continuesSmoothly(cur, nxt, v, fcur, edgeFaces.FindFromKey(nxt), angTol)) continue;
        out.Append(nxt);
        queue.Append(nxt);
      }
    }
  }
}

// The same cell under a different feature's stamp.
//
// deriveLowerCells() stamps every Derived key with whichever feature last
// rebuilt the body, while the seed is the combined hash of the bounding
// faces' keys. So inserting a feature upstream of a blend renames its stored
// pick from f1:E:der:S to f3:E:der:S -- same cell, same bounding faces, same
// seed, different stamp -- and the exact lookup misses.
//
// Recovering it is not a guess: every Derived key in a body carries that
// body's own feature id, so at most one key can match on the seed. If more
// than one somehow does, we decline rather than choose. Reported as Matched,
// never Exact, because something genuinely did change.
bool restampedAlias(const Body& base, const ElementKey& pick, ElementKey& out) {
  int n = 0;
  for (const ElementKey& k : base.keys()) {
    if (k.kind != pick.kind || k.prov != pick.prov) continue;
    if (k.seed != pick.seed || k.feature == pick.feature) continue;
    out = k;
    ++n;
  }
  return n == 1;
}

// Name every face the algorithm generated from `srcEdge`.
//
// `mixGeometry` is for the one case where the source edge carries no key of
// its own: then the only durable thing left is the pick the user made, which
// several chain edges share, so the geometric fingerprint has to come in to
// keep them apart. Elsewhere the first face of an edge gets a clean seed.
template <class Algo>
void bindGenerated(FeatureBuilder& b, FeatureId id, Algo& mk,
                   const TopoDS_Shape& srcEdge, const ElementKey& from,
                   bool mixGeometry, bool skipNamed) {
  TopTools_ListOfShape gen;
  try {
    const TopTools_ListOfShape& g = mk.Generated(srcEdge);
    for (TopTools_ListOfShape::Iterator it(g); it.More(); it.Next()) gen.Append(it.Value());
  } catch (...) { return; }

  // (In the order of where they are; a second face of one edge is counted
  // off, and no name is given twice.)
  int n = 0;
  for (const TopoDS_Shape& made : inPlaceOrder(gen)) {
    if (made.IsNull() || made.ShapeType() != TopAbs_FACE) continue;
    ElementKey seen;
    if (skipNamed && b.body().keyOf(made, seen)) continue;
    ElementKey k;
    k.feature = id; k.kind = Kind::Face; k.prov = Provenance::Generated;
    k.parent  = from.hash();
    k.seed    = hashCombine(from.hash(), mixGeometry ? geometricDiscriminator(made) : n == 0 ? 0 : hashCombine(0x4E5448ull, std::uint64_t(n)));
    for (std::uint64_t again = 1; b.body().resolve(k).conf == Confidence::Exact; ++again) k.seed = hashCombine(k.seed, again);
    b.bind(k, made);
    ++n;
  }
}

// Whether what a round or a chamfer handed back can be the part with those
// edges taken off. The kernel now and then hands back a solid that passes
// its own checker and is not: on the end a thread runs out of, a chamfer
// came back 49 mm3 BIGGER than the bolt it was cut on. Two things hold of
// every blend that is right, whatever it is a blend of (`blended`: each edge
// it went along, and the largest size -- radius, or distance -- it had there):
//   - taking the edge off where two faces meet outwards removes material,
//     and filling it in where they meet inwards adds some: when every edge
//     is of the one kind, the volume moves the one way;
//   - what it removes or adds lies along the edges. Across an edge whose
//     faces' normals stand at an angle t to one another, a round of radius s
//     takes s^2 (tan(t/2) - t/2) and a chamfer of s by s takes s^2 sin(t) / 2:
//     neither more than s^2 tan(t/2), and unequal distances or a radius that
//     changes no more than the larger of them would. That much, carried
//     along the edge: its length, and at each end as far again as the blend
//     reaches from the edge (a blend runs out past the ends of its edges,
//     and meets its neighbours in a corner patch); and on a curved edge as
//     much more as lying outside the curve can add, which is the reach
//     times the edge's curvature. Half as much again is allowed on top: the
//     angle between the faces is looked at in a few places only.
// A result outside either is not the blend. Where an edge is not between
// two faces there is nothing to go by, and nothing is said against it.
// (The volumes are taken the careful way. The kernel's quick integration is
// itself wrong on a face that winds through many turns, which is the very
// part this was first needed on.)
bool blendBelievable(const TopoDS_Shape& before, const TopoDS_Shape& after, const std::vector<std::pair<TopoDS_Edge, double>>& blended) {
  TopTools_IndexedDataMapOfShapeListOfShape facesOf;
  TopExp::MapShapesAndAncestors(before, TopAbs_EDGE, TopAbs_FACE, facesOf);
  double most = 0;
  bool outward = false, inward = false;
  for (const auto& [e, size] : blended) {
    const int at = facesOf.FindIndex(e);
    if (!at || facesOf(at).Extent() != 2 || facesOf(at).First().IsSame(facesOf(at).Last())) return true;
    const TopoDS_Face faces[2] = {TopoDS::Face(facesOf(at).First()), TopoDS::Face(facesOf(at).Last())};
    // The way the first face goes along the edge: its inside on the left,
    // seen from outside the part.
    bool with = true;
    for (TopExp_Explorer x(faces[0], TopAbs_EDGE); x.More(); x.Next())
      if (x.Current().IsSame(e)) { with = x.Current().Orientation() == TopAbs_FORWARD; break; }
    BRepAdaptor_Curve curve(e);
    BRepAdaptor_Surface surfaces[2] = {BRepAdaptor_Surface(faces[0]), BRepAdaptor_Surface(faces[1])};
    Handle(Geom2d_Curve) onFace[2];
    for (int k = 0; k < 2; ++k) {
      double f = 0, l = 0;
      onFace[k] = BRep_Tool::CurveOnSurface(e, faces[k], f, l);
      if (onFace[k].IsNull()) return true;
    }
    const double from = curve.FirstParameter(), to = curve.LastParameter();
    double widest = 0, bent = 0;
    for (int i = 0; i < 5; ++i) {
      const double t = from + (to - from) * (i + 0.5) / 5;
      gp_Pnt P;
      gp_Vec along, bend, normal[2];
      curve.D2(t, P, along, bend);
      if (along.Magnitude() < 1e-12) continue;
      bent = std::max(bent, along.Crossed(bend).Magnitude() / std::pow(along.Magnitude(), 3));
      bool flat = false;
      for (int k = 0; k < 2; ++k) {
        const gp_Pnt2d uv = onFace[k]->Value(t);
        gp_Vec du, dv;
        surfaces[k].D1(uv.X(), uv.Y(), P, du, dv);
        normal[k] = du.Crossed(dv);
        if (normal[k].Magnitude() < 1e-12) flat = true;
        else if (faces[k].Orientation() == TopAbs_REVERSED) normal[k].Reverse();
      }
      if (flat) continue;
      const double turn = normal[0].Angle(normal[1]);
      if (turn > 1e-3) (normal[0].Crossed(normal[1]).Dot(with ? along : -along) > 0 ? outward : inward) = true;
      widest = std::max(widest, std::tan(std::min(turn, 3.1) / 2));
    }
    GProp_GProps length;
    BRepGProp::LinearProperties(e, length);
    const double reach = size * std::max(1.0, widest);
    most += size * size * widest * (length.Mass() + 2 * reach) * (1 + bent * reach);
  }
  const double was = measuredVolume(before).Mass(), change = measuredVolume(after).Mass() - was, slack = 1e-6 * std::fabs(was) + 1e-9;
  if (outward && !inward && change > slack) return false;
  if (inward && !outward && change < -slack) return false;
  return std::fabs(change) <= 1.5 * most + slack;
}

// (`add`: how an edge is given to the kernel when it is not simply by `size`;
// it answers with the largest size it gave the edge.)
template <class Algo>
Body blendByKeys(FeatureId id, const Body& base,
                 const std::vector<ElementKey>& picks, double size,
                 bool tangentChain, EdgeSelection* report,
                 const std::function<double(Algo&, const TopoDS_Edge&)>& add = {}) {
  EdgeSelection sel = selectEdges(base, picks, tangentChain);
  if (report) *report = sel;
  if (!sel.ok() || sel.edges.empty()) return Body();
  if (!std::isfinite(size) || size < Precision::Confusion()) return Body();

  try {
    Algo mk(base.shape());
    std::vector<double> sizes;
    for (const TopoDS_Shape& e : sel.edges) {
      if (add) sizes.push_back(add(mk, TopoDS::Edge(e)));
      else { mk.Add(size, TopoDS::Edge(e)); sizes.push_back(size); }
    }
    mk.Build(kernelProgress());
    if (!mk.IsDone()) return Body();

    const TopoDS_Shape out = mk.Shape();
    if (out.IsNull()) return Body();
    if (!BRepCheck_Analyzer(out).IsValid()) return Body();
    // Sound is not yet right (see blendBelievable()). Every edge the kernel
    // went along -- it follows a run of edges that go smoothly into one
    // another by itself -- with the largest size any edge of its run was
    // given. A result that cannot be the blend is refused as a size that
    // does not fit is.
    {
      std::vector<std::pair<TopoDS_Edge, double>> blended;
      for (int c = 1; c <= mk.NbContours(); ++c) {
        double largest = 0;
        for (int j = 1; j <= mk.NbEdges(c); ++j)
          for (std::size_t i = 0; i < sel.edges.size(); ++i)
            if (sel.edges[i].IsSame(mk.Edge(c, j))) largest = std::max(largest, sizes[i]);
        if (largest <= 0) largest = *std::max_element(sizes.begin(), sizes.end());
        for (int j = 1; j <= mk.NbEdges(c); ++j) blended.push_back({mk.Edge(c, j), largest});
      }
      if (!blendBelievable(base.shape(), out, blended)) return Body();
    }

    FeatureBuilder b(id);
    b.carry(base, mk, out);

    // Each blend face is named from the edge that produced it, and that edge
    // key is itself Derived from its two bounding faces -- so the blend's own
    // name bottoms out in faces and survives a dimension change upstream.
    for (std::size_t i = 0; i < sel.edges.size(); ++i) {
      ElementKey ek;
      const bool named = base.keyOf(sel.edges[i], ek);
      bindGenerated(b, id, mk, sel.edges[i], named ? ek : sel.sources[i],
                    /*mixGeometry=*/!named, /*skipNamed=*/false);
    }

    // OCCT's contour builder walks the tangent chain by itself: measured,
    // handing it one of the four tangent top edges of a stadium comes back
    // with NbEdges(1) == 4. Faces it generated from edges we did not select
    // would otherwise be born nameless, so sweep them up from their own keys.
    TopTools_IndexedMapOfShape baseEdges;
    TopExp::MapShapes(base.shape(), TopAbs_EDGE, baseEdges);
    for (int i = 1; i <= baseEdges.Extent(); ++i) {
      if (containsSame(sel.edges, baseEdges(i))) continue;
      ElementKey ek;
      if (!base.keyOf(baseEdges(i), ek)) continue;
      bindGenerated(b, id, mk, baseEdges(i), ek, /*mixGeometry=*/false,
                    /*skipNamed=*/true);
    }

    // The patch at a corner where blends meet comes from no one edge, and
    // was left without a name: it could not be picked, and nothing later
    // could say what had become of it. It is the patch between those
    // blends -- named by the faces round it.
    nameByNeighbours(b, id, out, 0x424C454E44ull);

    b.deriveLowerCells();
    return b.take();
  } catch (const Standard_Failure&) {
    // BRepFilletAPI raises rather than reporting status on several paths --
    // an over-large radius among them. A feature never propagates: it comes
    // back null and the transaction rolls the document back intact.
    return Body();
  } catch (...) {
    return Body();
  }
}

}  // namespace

EdgeSelection selectEdges(const Body& base, const std::vector<ElementKey>& picks,
                          bool tangentChain, double angleTolDeg) {
  EdgeSelection sel;
  auto note = [&](const std::string& s) {
    if (!sel.error.empty()) sel.error += "; ";
    sel.error += s;
  };
  // The report carries the WORST outcome over all the picks: one lost
  // reference is not made acceptable by three good ones.
  auto degrade = [&](Confidence c) {
    auto rank = [](Confidence x) {
      switch (x) {
        case Confidence::Exact:     return 0;
        case Confidence::Matched:   return 1;
        case Confidence::Ambiguous: return 2;
        default:                    return 3;
      }
    };
    if (rank(c) > rank(sel.conf)) sel.conf = c;
  };

  if (base.isNull()) {
    degrade(Confidence::Lost);
    note("no body to resolve against");
    return sel;
  }
  if (picks.empty()) {
    degrade(Confidence::Lost);
    note("no edge or face reference");
    return sel;
  }

  const double angTol = angleTolDeg * M_PI / 180.0;

  TopTools_IndexedDataMapOfShapeListOfShape edgeFaces, vertEdges;
  TopExp::MapShapesAndAncestors(base.shape(), TopAbs_EDGE,   TopAbs_FACE, edgeFaces);
  TopExp::MapShapesAndAncestors(base.shape(), TopAbs_VERTEX, TopAbs_EDGE, vertEdges);

  for (const ElementKey& pick : picks) {
    if (pick.kind == Kind::Vertex) {
      sel.lost.push_back(pick);
      degrade(Confidence::Lost);
      note(pick.str() + " is a vertex; a blend takes an edge or a face");
      continue;
    }

    Resolved r = base.resolve(pick);
    Confidence how = r.conf;
    if (r.conf == Confidence::Lost && pick.prov == Provenance::Derived) {
      ElementKey alias;
      if (restampedAlias(base, pick, alias)) {
        r = base.resolve(alias);
        how = (r.conf == Confidence::Exact) ? Confidence::Matched : r.conf;
      }
    }

    if (r.conf == Confidence::Lost || r.shapes.empty()) {
      sel.lost.push_back(pick);
      degrade(Confidence::Lost);
      note(pick.str() + " is lost");
      continue;
    }
    if (r.conf == Confidence::Ambiguous) {
      // Do not guess. The caller gets every candidate through Body::resolve
      // and picks one; blending the first would be a silent wrong answer,
      // which is the failure mode this whole layer exists to avoid.
      sel.ambiguous.push_back(pick);
      degrade(Confidence::Ambiguous);
      note(pick.str() + " is ambiguous: " + std::to_string(r.shapes.size()) +
           (r.shapes.size() == 1 ? " candidate" : " candidates") + ", pick one");
      continue;
    }
    degrade(how);

    std::vector<TopoDS_Shape> seeds;
    if (pick.kind == Kind::Face) {
      for (TopExp_Explorer e(r.one(), TopAbs_EDGE); e.More(); e.Next())
        if (!containsSame(seeds, e.Current())) seeds.push_back(e.Current());
    } else {
      seeds.push_back(r.one());
    }
    if (seeds.empty()) {
      sel.lost.push_back(pick);
      degrade(Confidence::Lost);
      note(pick.str() + " bounds no edges");
      continue;
    }

    for (const TopoDS_Shape& s : seeds) {
      TopTools_ListOfShape chain;
      if (tangentChain) growChain(TopoDS::Edge(s), vertEdges, edgeFaces, angTol, chain);
      else              chain.Append(s);
      for (TopTools_ListOfShape::Iterator it(chain); it.More(); it.Next()) {
        if (containsSame(sel.edges, it.Value())) continue;
        sel.edges.push_back(it.Value());
        sel.sources.push_back(pick);
      }
    }
  }

  if (sel.ok() && sel.edges.empty()) {
    degrade(Confidence::Lost);
    note("no edges selected");
  }
  return sel;
}

Body filletByKeys(FeatureId id, const Body& base,
                  const std::vector<ElementKey>& picks, double radius,
                  bool tangentChain, EdgeSelection* report) {
  return blendByKeys<BRepFilletAPI_MakeFillet>(id, base, picks, radius,
                                               tangentChain, report);
}

Body blendSets(FeatureId id, const Body& base, const std::vector<ElementKey>& picks,
               const std::vector<double>& sizes, bool fillet, bool tangentChain, EdgeSelection* report) {
  if (picks.empty() || sizes.size() != picks.size()) return Body();
  std::vector<std::pair<TopoDS_Shape, double>> sized;
  double biggest = 0;
  for (std::size_t i = 0; i < picks.size(); ++i) {
    if (!std::isfinite(sizes[i]) || sizes[i] < Precision::Confusion()) return Body();
    biggest = std::max(biggest, sizes[i]);
    const EdgeSelection one = selectEdges(base, {picks[i]}, tangentChain);
    for (const auto& e : one.edges) {
      bool found = false;
      for (auto& s : sized) if (s.first.IsSame(e)) { s.second = sizes[i]; found = true; }
      if (!found) sized.emplace_back(e, sizes[i]);
    }
  }
  auto sizeOf = [&](const TopoDS_Edge& e) {
    for (const auto& s : sized) if (s.first.IsSame(e)) return s.second;
    return biggest;
  };
  if (fillet)
    return blendByKeys<BRepFilletAPI_MakeFillet>(id, base, picks, biggest, tangentChain, report,
                                                 [&](BRepFilletAPI_MakeFillet& mk, const TopoDS_Edge& e) { mk.Add(sizeOf(e), e); return sizeOf(e); });
  return blendByKeys<BRepFilletAPI_MakeChamfer>(id, base, picks, biggest, tangentChain, report,
                                                [&](BRepFilletAPI_MakeChamfer& mk, const TopoDS_Edge& e) { mk.Add(sizeOf(e), e); return sizeOf(e); });
}

Body chamferByKeys(FeatureId id, const Body& base,
                   const std::vector<ElementKey>& picks, double distance,
                   bool tangentChain, EdgeSelection* report) {
  return blendByKeys<BRepFilletAPI_MakeChamfer>(id, base, picks, distance,
                                                tangentChain, report);
}

// ------------------------------------------------- transforms and patterns

namespace {

// Name the faces a transformed copy contributes, from the key of the face they
// came from. That is what makes a mirrored or patterned face traceable, and
// what lets it survive an upstream dimension change: the name is grounded in
// the original's generative name, not in where the copy landed.
void bindTransformedFaces(FeatureBuilder& b, FeatureId id, const Body& src,
                          BRepBuilderAPI_Transform& xf, const TopoDS_Shape& result,
                          std::uint64_t salt) {
  TopTools_IndexedMapOfShape resFaces;
  TopExp::MapShapes(result, TopAbs_FACE, resFaces);
  auto present = [&](const TopoDS_Shape& s) {
    for (int i = 1; i <= resFaces.Extent(); ++i) if (resFaces(i).IsSame(s)) return true;
    return false;
  };

  for (const auto& k : src.keys()) {
    if (k.kind != Kind::Face) continue;
    Resolved r = src.resolve(k);
    if (r.conf == Confidence::Lost || r.shapes.empty()) continue;
    TopoDS_Shape moved;
    try { moved = xf.ModifiedShape(r.one()); } catch (...) { continue; }
    if (moved.IsNull() || !present(moved)) continue;
    ElementKey nk;
    nk.feature = id;
    nk.kind    = Kind::Face;
    nk.prov    = Provenance::Generated;
    nk.parent  = k.hash();
    nk.seed    = hashCombine(k.hash(), salt);
    b.bind(nk, moved);
  }
}

// The base's own face names, on where those faces went.
void keepNames(FeatureBuilder& b, const Body& base, BRepBuilderAPI_Transform& xf) {
  for (const auto& k : base.keys()) {
    if (k.kind != Kind::Face) continue;
    Resolved r = base.resolve(k);
    if (r.conf != Confidence::Exact || r.shapes.empty()) continue;
    TopoDS_Shape moved;
    try { moved = xf.ModifiedShape(r.one()); } catch (...) { continue; }
    if (!moved.IsNull()) b.bind(k, moved);
  }
}

// Fuse a list of shapes pairwise, unifying at the end. Returns a null shape if
// any step fails or the result is invalid -- a pattern that self-intersects
// must fail loudly, not emit a broken solid.
// Several shapes fused into one and their same-surface faces joined. `history`,
// when given, is told what became of each face on the way -- the fuse cuts
// faces where the shapes meet and the join replaces them again, so without it
// nothing of what went in can be found in what comes out.
TopoDS_Shape fuseAllAndUnify(const std::vector<TopoDS_Shape>& parts, HistoryChain* history = nullptr) {
  if (parts.empty()) return {};
  TopoDS_Shape acc = parts.front();
  // Every part is the same bodies in the same order: the first as it stands
  // and the rest copies of it, moved. Where that is several bodies, each is
  // joined with its own copies and no other. Handed over whole, bodies that
  // touch are one argument that runs into itself, which the kernel answers
  // differently from one run to the next (a split body, mirrored, came out
  // with a different volume each time), and where it did answer, two bodies
  // that only touched were one afterwards.
  std::vector<std::vector<TopoDS_Shape>> bodies(parts.size());
  bool bodyByBody = parts.size() > 1;
  for (std::size_t i = 0; i < parts.size() && bodyByBody; ++i) {
    std::function<bool(const TopoDS_Shape&)> take = [&](const TopoDS_Shape& s) {
      if (s.ShapeType() == TopAbs_SOLID) { bodies[i].push_back(s); return true; }
      if (s.ShapeType() != TopAbs_COMPOUND) return false;
      for (TopoDS_Iterator it(s); it.More(); it.Next()) if (!take(it.Value())) return false;
      return true;
    };
    if (!take(parts[i]) || bodies[i].size() != bodies[0].size()) bodyByBody = false;
  }
  // One group of pieces joined, in one operation. (Fused one after another,
  // each step went over everything joined so far and left a step of history
  // for every face to be followed through: eighty copies took two seconds
  // and two hundred never finished.) A piece whose bounds are clear of every
  // other piece's is not put to the kernel at all: it goes into the result
  // as it stands. Worked out, the kernel can lose such a piece -- a mirror
  // image standing clear of the original, on a body it is unsure of the
  // inside of -- and what comes back is the original alone and "done". What
  // is fused is looked at afterwards: it holds the middle of every piece
  // that went in, or it is asked for again another way, and then refused.
  auto ops = std::make_shared<std::vector<std::shared_ptr<BRepAlgoAPI_Fuse>>>();
  auto join = [&](const std::vector<TopoDS_Shape>& group, std::vector<TopoDS_Shape>& out) {
    std::vector<Bnd_Box> box(group.size());
    for (std::size_t i = 0; i < group.size(); ++i) BRepBndLib::Add(group[i], box[i]);
    std::vector<TopoDS_Shape> meet, apart;
    for (std::size_t i = 0; i < group.size(); ++i) {
      bool clear = true;
      for (std::size_t k = 0; k < group.size() && clear; ++k) clear = k == i || box[i].IsVoid() || box[k].IsVoid() || box[i].IsOut(box[k]);
      (clear ? apart : meet).push_back(group[i]);
    }
    if (meet.size() == 1) { apart.push_back(meet.front()); meet.clear(); }
    if (!meet.empty()) {
      std::shared_ptr<BRepAlgoAPI_Fuse> f;
      for (int attempt = 0; attempt < 3; ++attempt) {
        f = std::make_shared<BRepAlgoAPI_Fuse>();
        TopTools_ListOfShape args, tools;
        args.Append(meet.front());
        for (std::size_t i = 1; i < meet.size(); ++i) tools.Append(meet[i]);
        f->SetArguments(args);
        f->SetTools(tools);
        if (attempt == 1) f->SetNonDestructive(Standard_True);
        if (attempt == 2) f->SetFuzzyValue(1e-6);
        f->Build(kernelProgress());
        if (!f->IsDone() || f->HasErrors() || f->Shape().IsNull()) return false;
        bool whole = true;
        for (std::size_t i = 0; i < meet.size() && whole; ++i) whole = holdsMiddleOf(f->Shape(), meet[i]);
        if (whole) break;
        if (attempt == 2) return false;
      }
      const TopoDS_Shape made = f->Shape();
      if (made.ShapeType() == TopAbs_COMPOUND) { for (TopoDS_Iterator it(made); it.More(); it.Next()) out.push_back(it.Value()); }
      else out.push_back(made);
      ops->push_back(f);
    }
    for (const auto& a : apart) out.push_back(a);
    return !out.empty();
  };
  auto gathered = [](const std::vector<TopoDS_Shape>& pieces) {
    if (pieces.size() == 1) return pieces.front();
    BRep_Builder bld;
    TopoDS_Compound all;
    bld.MakeCompound(all);
    for (const auto& p : pieces) bld.Add(all, p);
    return TopoDS_Shape(all);
  };
  if (parts.size() > 1) {
    try {
      std::vector<TopoDS_Shape> out;
      if (bodyByBody && bodies[0].size() > 1) {
        for (std::size_t j = 0; j < bodies[0].size(); ++j) {
          std::vector<TopoDS_Shape> group;
          for (std::size_t i = 0; i < parts.size(); ++i) group.push_back(bodies[i][j]);
          if (!join(group, out)) return {};
        }
      } else if (!join(parts, out)) {
        return {};
      }
      acc = gathered(out);
      if (history)
        history->steps.push_back([ops](const TopoDS_Shape& s, TopTools_ListOfShape& m) {
          for (const auto& f : *ops) {
            if (f->IsDeleted(s)) return false;
            const TopTools_ListOfShape& l = f->Modified(s);
            for (TopTools_ListOfShape::Iterator it(l); it.More(); it.Next()) m.Append(it.Value());
          }
          return true;
        });
    } catch (const Standard_Failure&) { return {}; }
  }
  // Joined up where that comes out sound: half a ring mirrored into a ring
  // is a valid solid as fused, and was thrown away because the unifier made
  // an invalid one of it.
  auto u = std::make_shared<ShapeUpgrade_UnifySameDomain>();
  acc = unifySafely(acc, *u);
  if (history)
    history->steps.push_back([u](const TopoDS_Shape& s, TopTools_ListOfShape& m) {
      const Handle(BRepTools_History)& h = u->History();
      if (h.IsNull()) return true;
      if (h->IsRemoved(s)) return false;
      m = h->Modified(s);
      return true;
    });
  if (!BRepCheck_Analyzer(acc).IsValid()) return {};
  return acc;
}

// The names of a body and of the copies of it that were fused with it.
// The body's own faces keep theirs wherever they still are, cut or joined;
// each copy's faces are Generated from the faces they copy, as they always
// were -- but found through what the fuse and the join did to them, where
// before they were looked for as they left the transform and, once two
// halves had fused, not one was there to find.
void nameFused(FeatureBuilder& b, FeatureId id, const Body& base, HistoryChain& chain, const TopoDS_Shape& joined,
               const std::vector<std::pair<BRepBuilderAPI_Transform*, std::uint64_t>>& copies) {
  b.carry(base, chain, joined);
  TopTools_IndexedMapOfShape made;
  TopExp::MapShapes(joined, TopAbs_FACE, made);
  for (const auto& [xf, salt] : copies) {
    for (const auto& k : base.keys()) {
      if (k.kind != Kind::Face) continue;
      const Resolved r = base.resolve(k);
      if (r.conf == Confidence::Lost || r.shapes.empty()) continue;
      TopoDS_Shape moved;
      try { moved = xf->ModifiedShape(r.one()); } catch (...) { continue; }
      if (moved.IsNull()) continue;
      TopTools_ListOfShape now;
      {
        const TopTools_ListOfShape& m = chain.Modified(moved);
        for (TopTools_ListOfShape::Iterator it(m); it.More(); it.Next()) now.Append(it.Value());
      }
      if (now.IsEmpty()) now.Append(moved);
      int n = 0;
      for (const TopoDS_Shape& piece : inPlaceOrder(now)) {
        ElementKey taken;
        if (!made.Contains(piece) || b.body().keyOf(piece, taken)) continue;
        ElementKey nk;
        nk.feature = id;
        nk.kind    = Kind::Face;
        nk.prov    = Provenance::Generated;
        nk.parent  = k.hash();
        nk.seed    = hashCombine(k.hash(), n == 0 ? salt : hashCombine(salt, hashCombine(0x4E5448ull, std::uint64_t(n))));
        b.bind(nk, piece);
        ++n;
      }
    }
  }
  nameRest(b, id, joined, 0x46555345ull);
}

}  // namespace

Body mirrorBody(FeatureId id, const Body& base, const gp_Pln& plane) {
  if (base.isNull()) return Body();
  try {
    gp_Trsf t;
    t.SetMirror(gp_Ax2(plane.Location(), plane.Axis().Direction()));
    BRepBuilderAPI_Transform xf(base.shape(), t, Standard_True);
    if (!xf.IsDone()) return Body();

    HistoryChain chain;
    const TopoDS_Shape joined = fuseAllAndUnify({base.shape(), xf.Shape()}, &chain);
    if (joined.IsNull()) return Body();

    FeatureBuilder b(id);
    // The original half keeps its own names; the mirrored half is Generated
    // from the faces it reflects.
    nameFused(b, id, base, chain, joined, {{&xf, 0x4D4952524F52ull}});
    b.deriveLowerCells();
    return b.take();
  } catch (const Standard_Failure&) { return Body(); }
}

namespace {
// Whether what a drill left is a hole. It opens somewhere: the body has no
// more skins than it had (a drill started under a boss and stopped inside
// the plate leaves a sealed void, and a body of two skins that no later check
// can be trusted on). And it took no more than the drill holds: with nothing
// crossing the body's skin the kernel has handed back the DRILL as the body,
// which passed "something was removed" easily.
bool drilled(const TopoDS_Shape& body, const TopoDS_Shape& out, const TopoDS_Shape& drill, double removed) {
  // (Sealed voids: skins beyond one to a solid.)
  auto voids = [](const TopoDS_Shape& s) {
    int skins = 0, solids = 0;
    for (TopExp_Explorer x(s, TopAbs_SHELL); x.More(); x.Next()) ++skins;
    for (TopExp_Explorer x(s, TopAbs_SOLID); x.More(); x.Next()) ++solids;
    return skins - solids;
  };
  if (voids(out) > voids(body)) return false;
  GProp_GProps g;
  BRepGProp::VolumeProperties(drill, g);
  return removed <= std::fabs(g.Mass()) * (1 + 1e-6) + 1e-9;
}
}  // namespace

Body drillHole(FeatureId id, const Body& base, const ElementKey& face,
               int type, double diameter, double depth,
               double headDiameter, double headDepth, double sinkAngle,
               double u, double v, double tipAngle, bool steady) {
  if (base.isNull()) return Body();
  if (!std::isfinite(diameter) || diameter < Precision::Confusion()) return Body();

  Resolved r = base.resolve(face);
  if (r.conf == Confidence::Lost || r.shapes.empty()) return Body();
  if (r.one().ShapeType() != TopAbs_FACE) return Body();
  const TopoDS_Face f = TopoDS::Face(r.one());

  try {
    BRepAdaptor_Surface su(f, Standard_True);
    gp_Pln flat;
    if (!flatPlane(f, flat)) return Body();

    // The placement is PARAMETRIC across the face, so moving or resizing the
    // face carries the hole with it instead of leaving it behind in space.
    gp_Dir n = flat.Axis().Direction();
    if (f.Orientation() == TopAbs_REVERSED) n.Reverse();
    const gp_Dir into = n.Reversed();

    gp_Pnt at;
    if (steady) {
      // Across the face as the plane's own frame has it. The surface's own
      // parameters run from wherever the outline that made the face began,
      // and turned round -- taking the hole with them -- when that outline
      // was drawn in.
      const gp_Ax3 frame = steadyFrame(n, flat.Location());
      gp_Trsf toFrame;
      toFrame.SetTransformation(frame);
      Bnd_Box box;
      BRepBndLib::AddOptimal(f.Moved(TopLoc_Location(toFrame)), box, Standard_False, Standard_False);
      if (box.IsVoid()) return Body();
      Standard_Real x0, y0, z0, x1, y1, z1;
      box.Get(x0, y0, z0, x1, y1, z1);
      at = frame.Location().Translated(gp_Vec(frame.XDirection()) * (x0 + (x1 - x0) * u) +
                                       gp_Vec(frame.YDirection()) * (y0 + (y1 - y0) * v));
    } else {
      Standard_Real u0, u1, v0, v1;
      BRepTools::UVBounds(f, u0, u1, v0, v1);
      at = su.Value(u0 + (u1 - u0) * u, v0 + (v1 - v0) * v);
    }

    // Through-all: long enough to leave the body whatever its size.
    double drill = depth;
    if (!(drill > Precision::Confusion())) {
      Bnd_Box bb;
      BRepBndLib::Add(base.shape(), bb);
      if (bb.IsVoid()) return Body();
      Standard_Real xm, ym, zm, xM, yM, zM;
      bb.Get(xm, ym, zm, xM, yM, zM);
      drill = 2.0 * std::max({xM - xm, yM - ym, zM - zm, 1.0});
    }

    // Start slightly ABOVE the face, so the mouth is a clean cut rather than
    // tangent to the surface -- a boolean at exact tangency is where OCCT
    // produces slivers.
    const double lift = std::max(diameter, drill) * 1e-3 + Precision::Confusion();
    const gp_Pnt mouth = at.Translated(gp_Vec(n) * lift);

    // Each face the hole will leave, with the part it plays: that, and not
    // where it ends up or how big it is, is what it is named by, so the wall
    // of a hole is the same face after the hole is moved, resized or the
    // part made thicker.
    enum Role : std::uint64_t { BoreWall = 1, BoreFloor, HeadWall, HeadFloor, Taper, Tip };
    std::vector<std::pair<TopoDS_Shape, std::uint64_t>> roles;
    std::vector<TopoDS_Shape> tools;
    BRepPrimAPI_MakeCylinder bore(gp_Ax2(mouth, into), diameter / 2, drill + lift);
    bore.Build(kernelProgress());
    if (!bore.IsDone()) return Body();
    tools.push_back(bore.Shape());
    roles.push_back({bore.Cylinder().LateralFace(), BoreWall});
    roles.push_back({bore.Cylinder().TopFace(), BoreFloor});

    if (tipAngle > 1e-6 && tipAngle < M_PI - 1e-6 && depth > Precision::Confusion()) {
      // The drill point: a cone below the bottom of a blind hole. (The flat
      // floor is then inside the tool, and leaves no face.)
      const double tip = diameter / 2 / std::tan(tipAngle / 2);
      BRepPrimAPI_MakeCone point(gp_Ax2(mouth.Translated(gp_Vec(into) * (drill + lift)), into), diameter / 2, 0, tip);
      point.Build(kernelProgress());
      if (point.IsDone()) { tools.push_back(point.Shape()); roles.push_back({point.Cone().LateralFace(), Tip}); }
    }

    if ((type == 1 || type == 3) && headDiameter > diameter && headDepth > Precision::Confusion()) {
      // Counterbore: a wider flat-bottomed pocket at the mouth.
      BRepPrimAPI_MakeCylinder cb(gp_Ax2(mouth, into), headDiameter / 2,
                                  headDepth + lift);
      cb.Build(kernelProgress());
      if (cb.IsDone()) {
        tools.push_back(cb.Shape());
        roles.push_back({cb.Cylinder().LateralFace(), HeadWall});
        roles.push_back({cb.Cylinder().TopFace(), HeadFloor});
      }
      if (type == 3) {
        // Counterdrill: its floor a cone down to the drill, at the angle.
        const double half = (sinkAngle > 1e-6 ? sinkAngle : M_PI / 2) / 2;
        const double step = (headDiameter - diameter) / 2 / std::tan(half);
        if (step > Precision::Confusion()) {
          BRepPrimAPI_MakeCone cone(gp_Ax2(mouth.Translated(gp_Vec(into) * (headDepth + lift)), into),
                                    headDiameter / 2, diameter / 2, step);
          cone.Build(kernelProgress());
          if (cone.IsDone()) { tools.push_back(cone.Shape()); roles.push_back({cone.Cone().LateralFace(), Taper}); }
        }
      }
    } else if (type == 2 && headDiameter > diameter) {
      // Countersink: a cone from the head diameter down to the bore. Its depth
      // follows from the angle rather than being asked for separately, which
      // is how a real countersink is specified -- an 82-degree screw head has
      // one depth for a given head diameter and the user should not have to
      // compute it.
      const double half = (sinkAngle > 1e-6 ? sinkAngle : (82.0 * M_PI / 180.0)) / 2;
      const double sinkDepth = (headDiameter - diameter) / 2 / std::tan(half);
      if (sinkDepth > Precision::Confusion()) {
        // The cone starts at the lifted mouth, so it is wider there by what the
        // lift adds at this angle: at the FACE it is the head diameter asked
        // for. (Made head-wide at the lifted mouth it was already narrower at
        // the face, and by more the bigger the part.)
        BRepPrimAPI_MakeCone cone(gp_Ax2(mouth, into), headDiameter / 2 + lift * std::tan(half),
                                  diameter / 2, sinkDepth + lift);
        cone.Build(kernelProgress());
        if (cone.IsDone()) { tools.push_back(cone.Shape()); roles.push_back({cone.Cone().LateralFace(), Taper}); }
      }
    }

    // What became of each of those faces, through the joining of the tool
    // and the cut.
    HistoryChain chain;
    TopoDS_Shape tool = tools.front();
    for (std::size_t i = 1; i < tools.size(); ++i) {
      auto fu = std::make_shared<BRepAlgoAPI_Fuse>(tool, tools[i], kernelProgress());
      if (!fu->IsDone()) return Body();
      tool = fu->Shape();
      chain.steps.push_back([fu](const TopoDS_Shape& x, TopTools_ListOfShape& m) {
        if (fu->IsDeleted(x)) return false;
        m = fu->Modified(x);
        return true;
      });
    }

    BRepAlgoAPI_Cut op(base.shape(), tool, kernelProgress());
    if (!op.IsDone()) return Body();
    TopoDS_Shape out = op.Shape();
    if (out.IsNull()) return Body();
    if (!TopExp_Explorer(out, TopAbs_FACE).More()) return Body();      // wider than the part: nothing would be left
    chain.steps.push_back(HistoryChain::of(op));

    // The cut must actually REMOVE material. A hole placed off the face, or
    // one whose diameter is larger than the feature it sits on, otherwise
    // reports success and changes nothing.
    // (Measured the careful way: on a part with a thread's faces the quick
    // integration is out by more than "no more than the drill holds" allows,
    // and a hole in the plain end of a threaded bolt was refused for it.)
    const GProp_GProps before = measuredVolume(base.shape()), after = measuredVolume(out);
    if (before.Mass() - after.Mass() < Precision::Confusion()) return Body();
    if (!drilled(base.shape(), out, tool, before.Mass() - after.Mass())) return Body();

    FeatureBuilder b(id);
    b.carry(base, op, out);
    // The bore wall and the head are Generated from the face the hole was
    // placed on, so a downstream fillet on the mouth survives the hole moving.
    TopTools_IndexedMapOfShape made;
    TopExp::MapShapes(out, TopAbs_FACE, made);
    for (const auto& [toolFace, role] : roles) {
      std::vector<std::pair<double, TopoDS_Shape>> found;
      {
        TopTools_ListOfShape now;
        const TopTools_ListOfShape& m = chain.Modified(toolFace);
        for (TopTools_ListOfShape::Iterator it(m); it.More(); it.Next()) now.Append(it.Value());
        if (now.IsEmpty()) now.Append(toolFace);
        for (TopTools_ListOfShape::Iterator it(now); it.More(); it.Next()) {
          ElementKey taken;
          if (!made.Contains(it.Value()) || b.body().keyOf(it.Value(), taken)) continue;
          GProp_GProps g;
          BRepGProp::SurfaceProperties(it.Value(), g);
          found.push_back({gp_Vec(at, g.CentreOfMass()).Dot(gp_Vec(into)), it.Value()});
        }
      }
      // A wall that passes through a cavity is in pieces: nearest the mouth first.
      std::sort(found.begin(), found.end(), [](const auto& l, const auto& r2) { return l.first < r2.first; });
      for (std::size_t n = 0; n < found.size(); ++n) {
        ElementKey k;
        k.feature = id; k.kind = Kind::Face; k.prov = Provenance::Generated;
        k.parent = face.hash();
        k.seed = hashCombine(face.hash(), hashCombine(0x484F4C45ull, role * 64 + n));
        b.bind(k, found[n].second);
      }
    }
    // Anything left (there should be nothing) by the faces it touches.
    nameByNeighbours(b, id, out, hashCombine(face.hash(), 0x484F4C45ull));
    b.deriveLowerCells();
    return b.take();
  } catch (const Standard_Failure&) { return Body(); }
}

Body moveBody(FeatureId id, const Body& base, const gp_Vec& delta,
              bool keepOriginal) {
  if (base.isNull()) return Body();
  // A zero move is not an error and not a feature either: returning the base
  // unchanged keeps the identity map intact, where rebuilding it would rename
  // every face for nothing.
  if (delta.Magnitude() < Precision::Confusion()) return base;
  try {
    gp_Trsf t;
    t.SetTranslation(delta);
    BRepBuilderAPI_Transform xf(base.shape(), t, Standard_True);
    if (!xf.IsDone()) return Body();

    TopoDS_Shape result = xf.Shape();
    if (keepOriginal) {
      HistoryChain chain;
      result = fuseAllAndUnify({base.shape(), xf.Shape()}, &chain);
      if (result.IsNull()) return Body();
      FeatureBuilder fb(id);
      nameFused(fb, id, base, chain, result, {{&xf, 0x4D4F5645ull}});
      fb.deriveLowerCells();
      return fb.take();
    }

    FeatureBuilder b(id);
    b.setShape(result);
    // A moved body is the same body: its faces keep their names (bound
    // first, so they are the ones a face reports), which keeps the body's
    // identity -- its name, colour, material -- and every reference to it.
    if (!keepOriginal) keepNames(b, base, xf);
    // Every face is Generated from the face it came from, so a downstream
    // fillet on a moved face still resolves. A pure translation is the one
    // transform where that mapping is exact, which is why Move is worth having
    // as a feature rather than as an edit to the coordinates.
    bindTransformedFaces(b, id, base, xf, result, 0x4D4F5645ull);
    if (keepOriginal)
      for (const auto& k : base.keys()) {
        if (k.kind != Kind::Face) continue;
        Resolved r = base.resolve(k);
        if (r.conf == Confidence::Lost || r.shapes.empty()) continue;
        ElementKey probe;
        if (!b.body().keyOf(r.one(), probe)) b.bind(k, r.one());
      }
    b.deriveLowerCells();
    return b.take();
  } catch (const Standard_Failure&) { return Body(); }
}

Body linearPattern(FeatureId id, const Body& base, const gp_Dir& dir,
                   double step, int count) {
  if (base.isNull() || count < 1) return Body();
  if (count == 1) return base;
  if (std::fabs(step) < Precision::Confusion()) return Body();

  try {
    std::vector<TopoDS_Shape> parts{base.shape()};
    std::vector<BRepBuilderAPI_Transform> xfs;
    xfs.reserve(std::size_t(count - 1));
    for (int i = 1; i < count; ++i) {
      gp_Trsf t;
      t.SetTranslation(gp_Vec(dir) * (step * i));
      xfs.emplace_back(base.shape(), t, Standard_True);
      if (!xfs.back().IsDone()) return Body();
      parts.push_back(xfs.back().Shape());
    }
    HistoryChain chain;
    const TopoDS_Shape joined = fuseAllAndUnify(parts, &chain);
    if (joined.IsNull()) return Body();

    FeatureBuilder b(id);
    std::vector<std::pair<BRepBuilderAPI_Transform*, std::uint64_t>> copies;
    for (std::size_t i = 0; i < xfs.size(); ++i) copies.push_back({&xfs[i], 0x4C494E00ull + i + 1});
    nameFused(b, id, base, chain, joined, copies);
    b.deriveLowerCells();
    return b.take();
  } catch (const Standard_Failure&) { return Body(); }
}

Body circularPattern(FeatureId id, const Body& base, const gp_Ax1& axis,
                     int count, double angleSpan) {
  if (base.isNull() || count < 1) return Body();
  if (count == 1) return base;
  if (std::fabs(angleSpan) < 1e-9) return Body();

  try {
    std::vector<TopoDS_Shape> parts{base.shape()};
    std::vector<BRepBuilderAPI_Transform> xfs;
    xfs.reserve(std::size_t(count - 1));
    // A full turn divides by count; a partial span divides by count-1 so the
    // last instance lands ON the span rather than short of it.
    const bool full = std::fabs(std::fabs(angleSpan) - 2 * M_PI) < 1e-9;
    const double stepAngle = angleSpan / (full ? count : (count - 1));
    for (int i = 1; i < count; ++i) {
      gp_Trsf t;
      t.SetRotation(axis, stepAngle * i);
      xfs.emplace_back(base.shape(), t, Standard_True);
      if (!xfs.back().IsDone()) return Body();
      parts.push_back(xfs.back().Shape());
    }
    HistoryChain chain;
    const TopoDS_Shape joined = fuseAllAndUnify(parts, &chain);
    if (joined.IsNull()) return Body();

    FeatureBuilder b(id);
    std::vector<std::pair<BRepBuilderAPI_Transform*, std::uint64_t>> copies;
    for (std::size_t i = 0; i < xfs.size(); ++i) copies.push_back({&xfs[i], 0x43495200ull + i + 1});
    nameFused(b, id, base, chain, joined, copies);
    b.deriveLowerCells();
    return b.take();
  } catch (const Standard_Failure&) { return Body(); }
}

namespace {
// A shell made the long way, for the solids OCCT's thick-solid refuses (an
// open face that touches a round, or sits in an inside corner): the whole
// solid offset inward and cut out, leaving a closed hollow, then the wall cut
// through under each flat open face. Inward only.
Body shellByHollowing(FeatureId id, const Body& base, const TopTools_ListOfShape& toOpen, double thickness, bool rounded) {
  if (thickness >= 0) return Body();
  try {
    for (TopTools_ListOfShape::Iterator it(toOpen); it.More(); it.Next())
      if (BRepAdaptor_Surface(TopoDS::Face(it.Value())).GetType() != GeomAbs_Plane) return Body();
    // One solid of one skin: a body that has a hollow already is not hollowed
    // again this way.
    TopoDS_Shape outer;
    {
      int solidsIn = 0, skins = 0;
      for (TopExp_Explorer x(base.shape(), TopAbs_SOLID); x.More(); x.Next()) { outer = x.Current(); ++solidsIn; }
      for (TopExp_Explorer x(base.shape(), TopAbs_SHELL); x.More(); x.Next()) ++skins;
      if (solidsIn != 1 || skins != 1) return Body();
    }
    const double wall = -thickness;
    TopoDS_Shape inner;
    double innerVolume = 0, outerVolume = 0;
    // (Kept: the one that is used says which face of the inner skin is the
    // offset of which face of the body.)
    BRepOffsetAPI_MakeOffsetShape offs[2];
    BRepOffsetAPI_MakeOffsetShape* made = nullptr;
    for (int attempt = 0; attempt < 2 && inner.IsNull(); ++attempt) {
      try {
        OCC_CATCH_SIGNALS
        BRepOffsetAPI_MakeOffsetShape& off = offs[attempt];
        off.PerformByJoin(base.shape(), thickness, 1e-6, BRepOffset_Skin, Standard_False, Standard_False,
                          (attempt ? !rounded : rounded) ? GeomAbs_Arc : GeomAbs_Intersection);
        if (!off.IsDone()) continue;
        TopoDS_Shape out = off.Shape();
        if (out.IsNull()) continue;
        // The offset of a solid comes back as its closed shell.
        if (out.ShapeType() == TopAbs_SHELL) {
          BRepBuilderAPI_MakeSolid ms(TopoDS::Shell(out));
          if (!ms.IsDone()) continue;
          TopoDS_Solid so = ms.Solid();
          BRepLib::OrientClosedSolid(so);
          out = so;
        }
        // One skin in one piece. A hollow in several (a neck thinner than two
        // walls pinches it off) is not made this way: whole, such a result
        // cannot be put to the kernel's check -- see below.
        int skins = 0, solidsOut = 0;
        for (TopExp_Explorer x(out, TopAbs_SHELL); x.More(); x.Next()) ++skins;
        for (TopExp_Explorer x(out, TopAbs_SOLID); x.More(); x.Next()) ++solidsOut;
        if (skins != 1 || solidsOut != 1) continue;
        if (!BRepCheck_Analyzer(out).IsValid()) continue;
        GProp_GProps a, b2;
        BRepGProp::VolumeProperties(base.shape(), a);
        BRepGProp::VolumeProperties(out, b2);
        if (!(b2.Mass() > Precision::Confusion()) || b2.Mass() >= a.Mass()) continue;
        // And it lies a wall's thickness inside, everywhere: measured. Holding
        // less does not say so -- where the body is thinner than two walls the
        // offset of one side passes through the offset of the other, and the
        // skin comes back whole, sound and smaller, with its inside out or
        // poking through. A true inward offset is nowhere nearer the surface
        // than the wall is thick.
        // (Skin to skin: asked of the solids, the kernel answers "one is
        // inside the other, so nothing apart".)
        BRepExtrema_DistShapeShape gap;
        gap.LoadS1(TopExp_Explorer(outer, TopAbs_SHELL).Current());
        gap.LoadS2(TopExp_Explorer(out, TopAbs_SHELL).Current());
        gap.Perform(kernelProgress());
        if (!gap.IsDone() || gap.Value() < wall * (1 - 1e-3) - 1e-7) continue;
        inner = out;
        made = &off;
        innerVolume = b2.Mass();
        outerVolume = a.Mass();
      } catch (const Standard_Failure&) {}
    }
    if (inner.IsNull() || !made) return Body();
    // The hollow: the solid's own skin, and the offset one inside it turned
    // inside out as a second skin. Put together as they are -- not cut one
    // out of the other. Nothing of the two crosses, so a cut has only the
    // kernel's judgement of which lies within which to go by, and on a body
    // it is unsure of the inside of (one thickened, then rounded) that came
    // out wrong at one build in three: the "hollow" was the inner solid
    // alone, sometimes inside out, and the shell failed or not by chance.
    TopoDS_Shape cur;
    {
      BRep_Builder bb;
      TopoDS_Solid hollow;
      bb.MakeSolid(hollow);
      for (TopoDS_Iterator it(outer); it.More(); it.Next())
        if (it.Value().ShapeType() == TopAbs_SHELL) bb.Add(hollow, it.Value());
      for (TopExp_Explorer x(inner, TopAbs_SHELL); x.More(); x.Next()) bb.Add(hollow, x.Current().Reversed());
      // Each skin was found sound on its own. The two together are not put to
      // the kernel's check here: for a solid of two skins that check asks the
      // same question -- which lies within which -- and gives the same
      // changeable answer. What is left holding the one less the other says
      // the inner one is the right way round; the result is checked whole
      // once the wall has been cut through and it is one skin again.
      GProp_GProps g;
      BRepGProp::VolumeProperties(hollow, g);
      if (std::fabs(g.Mass() - (outerVolume - innerVolume)) > 1e-6 * std::max(1.0, outerVolume)) return Body();
      cur = hollow;
    }
    // The wall is cut through under each open face: from the face of the
    // hollow that lies behind it, out to just past the face itself, and no
    // wider than that face of the hollow. So the walls round the opening
    // stand to their full height and the rim lies in the open face's plane,
    // as it does in the kernel's own shell. (The cut used to be the whole of
    // the open face pushed in a wall and a bit: it took the ends off every
    // wall that met the face, so the part came out shorter by the wall
    // thickness whenever a shell was made this way and not that.)
    TopTools_IndexedMapOfShape innerFaces;
    TopExp::MapShapes(inner, TopAbs_FACE, innerFaces);
    std::vector<std::unique_ptr<BRepAlgoAPI_Cut>> cuts;
    for (TopTools_ListOfShape::Iterator it(toOpen); it.More(); it.Next()) {
      const TopoDS_Face f = inPlace(base.shape(), TopoDS::Face(it.Value()));
      BRepAdaptor_Surface su(f);
      gp_Dir n = asItLooks(su.Plane()).Axis().Direction();
      if (f.Orientation() == TopAbs_REVERSED) n.Reverse();
      TopTools_ListOfShape behind;
      {
        const TopTools_ListOfShape& g = made->Generated(f);
        for (TopTools_ListOfShape::Iterator gt(g); gt.More(); gt.Next()) behind.Append(gt.Value());
      }
      int through = 0;
      for (const TopoDS_Shape& g : inPlaceOrder(behind)) {
        if (g.ShapeType() != TopAbs_FACE || !innerFaces.Contains(g)) continue;
        if (BRepAdaptor_Surface(TopoDS::Face(g)).GetType() != GeomAbs_Plane) return Body();
        BRepPrimAPI_MakePrism prism(g, gp_Vec(n) * (wall * 1.01));
        prism.Build(kernelProgress());
        if (!prism.IsDone()) return Body();
        TopoDS_Shape plug = prism.Shape();
        GProp_GProps pv, before, after;
        BRepGProp::VolumeProperties(plug, pv);
        if (pv.Mass() < 0) plug.Reverse();
        BRepGProp::VolumeProperties(cur, before);
        cuts.push_back(std::make_unique<BRepAlgoAPI_Cut>(cur, plug, kernelProgress()));
        if (!cuts.back()->IsDone() || cuts.back()->Shape().IsNull()) return Body();
        BRepGProp::VolumeProperties(cuts.back()->Shape(), after);
        // It took something, and no more than it holds.
        const double gone = before.Mass() - after.Mass();
        if (!(gone > Precision::Confusion()) || gone > std::fabs(pv.Mass()) * (1 + 1e-6) + 1e-9) return Body();
        cur = cuts.back()->Shape();
        ++through;
      }
      // No face of the hollow behind it (the offset left it out): there is
      // nothing to say where the opening goes.
      if (!through) return Body();
    }
    const bool opened = !cuts.empty();
    if (cur.IsNull()) return Body();
    if (opened) {
      // Opened, outside and hollow are one skin, joined through the opening.
      // Two still: a cut that stopped short of the hollow, which is then a
      // sealed void with a groove over it -- not a shell, and not something
      // to put to the check below.
      int skins = 0;
      for (TopExp_Explorer x(cur, TopAbs_SHELL); x.More(); x.Next()) ++skins;
      if (skins != 1) return Body();
    }
    // (With nothing opened it is two skins still, and not put to that check:
    // see above.)
    if (opened && !BRepCheck_Analyzer(cur).IsValid()) return Body();
    // The cut ends a hair outside the face it opens, and where that face
    // stands on another -- the side of a boss on the top of a box -- the
    // hair's width of it lies flat on that other face and is left marked on
    // it: a sliver a hundredth of a millimetre wide, a face of its own, with
    // the face it was cut from no longer one face under its name. Joined
    // back; and the sides of each opening join the walls of the hollow they
    // carry on from.
    ShapeUpgrade_UnifySameDomain joinedUp;
    if (opened) cur = unifyFlat(cur, joinedUp);
    if (cur.IsNull() || (opened && !BRepCheck_Analyzer(cur).IsValid())) return Body();
    // One solid, hollow and open: the inside reachable from outside.
    int solids = 0;
    TopoDS_Shape solid;
    for (TopExp_Explorer x(cur, TopAbs_SOLID); x.More(); x.Next()) { solid = x.Current(); ++solids; }
    if (solids != 1) return Body();
    HistoryChain chain;
    // An opened face is gone, as it is from the kernel's own shell: what is
    // left of it round the opening is the rim, named with the rest below.
    // (Left to itself the name of the open face went to the rim on this way
    // of making the shell and was lost on the other.)
    TopTools_IndexedMapOfShape openedFaces;
    for (TopTools_ListOfShape::Iterator it(toOpen); it.More(); it.Next()) openedFaces.Add(it.Value());
    chain.steps.push_back([&openedFaces](const TopoDS_Shape& s, TopTools_ListOfShape&) { return !openedFaces.Contains(s); });
    for (auto& cptr : cuts) chain.steps.push_back(HistoryChain::of(*cptr));
    chain.steps.push_back([&](const TopoDS_Shape& s, TopTools_ListOfShape& m) {
      const Handle(BRepTools_History)& h = joinedUp.History();
      if (h.IsNull()) return true;
      if (h->IsRemoved(s)) return false;
      m = h->Modified(s);
      return true;
    });
    FeatureBuilder b(id);
    b.carry(base, chain, solid);
    // The inside of each wall under the name the kernel's own shell gives
    // it -- Generated from the face the wall is behind -- so that a shell
    // made this way one day and that way the next (a change of thickness is
    // enough) is the same faces under the same names. A face is the inside
    // of the wall behind `g` when a point of it lies the thickness of the
    // wall from `g`, straight in from a point of `g`.
    {
      const double t = std::fabs(thickness);
      struct Outer { ElementKey key; TopoDS_Face face; GeomAbs_SurfaceType type; };
      std::vector<Outer> outers;
      for (TopExp_Explorer x(base.shape(), TopAbs_FACE); x.More(); x.Next()) {
        ElementKey bk;
        if (base.keyOf(x.Current(), bk)) outers.push_back({bk, TopoDS::Face(x.Current()), BRepAdaptor_Surface(TopoDS::Face(x.Current())).GetType()});
      }
      std::vector<TopoDS_Shape> bare;
      for (TopExp_Explorer x(solid, TopAbs_FACE); x.More(); x.Next()) {
        ElementKey has;
        if (!b.body().keyOf(x.Current(), has)) bare.push_back(x.Current());
      }
      if (bare.size() > 1) sortByPlace(bare);
      for (const auto& f : bare) {
        gp_Pnt p;
        gp_Dir n;
        if (!pointIn(TopoDS::Face(f), p, n)) continue;
        const GeomAbs_SurfaceType type = BRepAdaptor_Surface(TopoDS::Face(f)).GetType();
        const Outer* behind = nullptr;
        int found = 0;
        for (const auto& o : outers) {
          if (o.type != type) continue;
          try {
            GeomAPI_ProjectPointOnSurf foot(p, BRep_Tool::Surface(o.face));
            if (foot.NbPoints() < 1 || std::fabs(foot.LowerDistance() - t) > 1e-6 * std::max(1.0, t)) continue;
            const gp_Pnt q = foot.NearestPoint();
            if (gp_Vec(p, q).Crossed(gp_Vec(n)).Magnitude() > 1e-6 * std::max(1.0, t)) continue;
            BRepClass_FaceClassifier on(o.face, q, 1e-6);
            if (on.State() != TopAbs_IN && on.State() != TopAbs_ON) continue;
            behind = &o;
            ++found;
          } catch (const Standard_Failure&) {}
        }
        if (found != 1) continue;
        ElementKey k;
        k.feature = id; k.kind = Kind::Face; k.prov = Provenance::Generated;
        k.parent = behind->key.hash();
        k.seed = hashCombine(behind->key.hash(), 0x5348454C4Cull);
        if (b.body().resolve(k).conf == Confidence::Exact) continue;      // that wall's inside is named already
        b.bind(k, f);
      }
    }
    // The rim, and whatever else is left: by the faces each touches.
    nameByNeighbours(b, id, solid, 0x5348454C4Cull);
    b.deriveLowerCells();
    return b.take();
  } catch (const Standard_Failure&) { return Body(); }
}

// How the two faces at an edge meet, seen from outside the solid: +1 along a
// ridge, -1 in a valley (an inside corner), 0 where one runs smoothly into
// the other or it cannot be told.
int ridgeOrValley(const TopoDS_Edge& e, const TopTools_ListOfShape& faces) {
  try {
    if (BRep_Tool::Degenerated(e) || faces.Extent() != 2) return 0;
    const TopoDS_Face f1 = TopoDS::Face(faces.First()), f2 = TopoDS::Face(faces.Last());
    if (f1.IsSame(f2)) return 0;
    BRepAdaptor_Curve2d c1(e, f1), c2(e, f2);
    const gp_Pnt2d uv2 = c2.Value(0.5 * (c2.FirstParameter() + c2.LastParameter()));
    gp_Pnt at2;
    gp_Vec n2;
    BRepGProp_Face(f2).Normal(uv2.X(), uv2.Y(), at2, n2);
    if (n2.Magnitude() < 1e-12) return 0;
    n2.Normalize();
    // A point of the first face a little way in from the edge.
    gp_Pnt2d uv1;
    gp_Vec2d t;
    c1.D1(0.5 * (c1.FirstParameter() + c1.LastParameter()), uv1, t);
    if (t.Magnitude() < 1e-12) return 0;
    double u0, u1, v0, v1;
    BRepTools::UVBounds(f1, u0, u1, v0, v1);
    const double span = std::max(u1 - u0, v1 - v0);
    const gp_Vec2d across(-t.Y() / t.Magnitude(), t.X() / t.Magnitude());
    BRepTopAdaptor_FClass2d inside(f1, 1e-9);
    BRepAdaptor_Surface s1(f1);
    const gp_Pnt on = s1.Value(uv1.X(), uv1.Y());
    for (double step : {1e-3, 1e-4})
      for (double way : {1.0, -1.0}) {
        const gp_Pnt2d in = uv1.Translated(across * (way * step * span));
        if (inside.Perform(in) != TopAbs_IN) continue;
        const gp_Vec d(on, s1.Value(in.X(), in.Y()));
        if (d.Magnitude() < 1e-12) continue;
        const double bend = d.Dot(n2) / d.Magnitude();
        return bend < -1e-4 ? 1 : bend > 1e-4 ? -1 : 0;
      }
  } catch (const Standard_Failure&) {}
  return 0;
}

// A shell made a third way, for what both of the kernel's own refuse (a
// half-round bar: it hands the solid back as it was, at any thickness). On a
// solid with no inside corners, what lies within the wall thickness of its
// surface is what lies within it of one face or another, straight in from
// that face: each face thickened inward on its own, all but the open ones,
// and the solid kept only where those reach. Inward only, and only where no
// two faces meet in a valley -- there the wall would come out thin.
Body shellByWalls(FeatureId id, const Body& base, const TopTools_ListOfShape& toOpen, double thickness) {
  if (thickness >= 0) return Body();
  try {
    int solidsIn = 0;
    for (TopExp_Explorer x(base.shape(), TopAbs_SOLID); x.More(); x.Next()) ++solidsIn;
    if (solidsIn != 1) return Body();
    TopTools_IndexedDataMapOfShapeListOfShape facesOf;
    TopExp::MapShapesAndAncestors(base.shape(), TopAbs_EDGE, TopAbs_FACE, facesOf);
    for (int i = 1; i <= facesOf.Extent(); ++i)
      if (ridgeOrValley(TopoDS::Edge(facesOf.FindKey(i)), facesOf(i)) < 0) return Body();
    TopTools_IndexedMapOfShape open;
    for (TopTools_ListOfShape::Iterator it(toOpen); it.More(); it.Next()) open.Add(it.Value());

    struct Wall { TopoDS_Shape from, slab, inside; };       // a face, itself thickened, and the far side of that
    std::vector<Wall> walls;
    for (TopExp_Explorer x(base.shape(), TopAbs_FACE); x.More(); x.Next()) {
      const TopoDS_Face f = TopoDS::Face(x.Current());
      if (open.Contains(f)) continue;
      Wall w;
      w.from = f;
      if (BRepAdaptor_Surface(f).GetType() == GeomAbs_Plane) {
        BRepPrimAPI_MakePrism mk(f, gp_Vec(normalAt(f)) * thickness);
        mk.Build(kernelProgress());
        if (!mk.IsDone()) return Body();
        w.slab = mk.Shape();
        w.inside = mk.LastShape();
      } else {
        BRepOffset_MakeOffset thick;
        thick.Initialize(f, thickness, 1e-6, BRepOffset_Skin, Standard_False, Standard_False, GeomAbs_Intersection, Standard_True);
        thick.MakeOffsetShape();
        if (!thick.IsDone() || thick.Shape().IsNull()) return Body();
        w.slab = thick.Shape();
        // Its far side: the one face of it that shares no corner with the face it was made from.
        TopTools_IndexedMapOfShape corners;
        TopExp::MapShapes(f, TopAbs_VERTEX, corners);
        std::vector<gp_Pnt> at;
        for (int i = 1; i <= corners.Extent(); ++i) at.push_back(BRep_Tool::Pnt(TopoDS::Vertex(corners(i))));
        for (TopExp_Explorer sx(w.slab, TopAbs_FACE); sx.More() && w.inside.IsNull(); sx.Next()) {
          bool touches = false;
          for (TopExp_Explorer vx(sx.Current(), TopAbs_VERTEX); vx.More() && !touches; vx.Next())
            for (const gp_Pnt& p : at) if (p.Distance(BRep_Tool::Pnt(TopoDS::Vertex(vx.Current()))) < 1e-7) { touches = true; break; }
          if (!touches && !at.empty()) w.inside = sx.Current();
        }
      }
      if (w.slab.IsNull() || !TopExp_Explorer(w.slab, TopAbs_SOLID).More()) return Body();
      walls.push_back(w);
    }
    if (walls.empty()) return Body();

    TopoDS_Shape wall = walls.front().slab;
    std::unique_ptr<BRepAlgoAPI_Fuse> all;
    if (walls.size() > 1) {
      all = std::make_unique<BRepAlgoAPI_Fuse>();
      TopTools_ListOfShape args, tools;
      args.Append(walls.front().slab);
      for (std::size_t i = 1; i < walls.size(); ++i) tools.Append(walls[i].slab);
      all->SetArguments(args);
      all->SetTools(tools);
      all->Build(kernelProgress());
      if (!all->IsDone() || all->HasErrors()) return Body();
      wall = all->Shape();
    }
    BRepAlgoAPI_Common kept(base.shape(), wall, kernelProgress());
    if (!kept.IsDone() || kept.HasErrors() || kept.Shape().IsNull()) return Body();
    ShapeUpgrade_UnifySameDomain joinedUp;
    const TopoDS_Shape out = unifySafely(kept.Shape(), joinedUp);
    if (out.IsNull()) return Body();
    if (!toOpen.IsEmpty()) {
      // One skin, the hollow reached from outside. Two is a sealed void with
      // a notch over it (an open face narrower than the wall is thick), and
      // is not to be put to the check below either: for two skins that check
      // gives a changeable answer.
      int skins = 0;
      for (TopExp_Explorer x(out, TopAbs_SHELL); x.More(); x.Next()) ++skins;
      if (skins != 1) return Body();
    }
    if (!BRepCheck_Analyzer(out).IsValid()) return Body();
    int solids = 0;
    for (TopExp_Explorer x(out, TopAbs_SOLID); x.More(); x.Next()) ++solids;
    GProp_GProps before, after;
    BRepGProp::VolumeProperties(base.shape(), before);
    BRepGProp::VolumeProperties(out, after);
    if (solids != 1 || !(after.Mass() > Precision::Confusion()) || !(after.Mass() < before.Mass() - Precision::Confusion())) return Body();

    auto joined = [&](const TopoDS_Shape& s, TopTools_ListOfShape& m) {
      const Handle(BRepTools_History)& h = joinedUp.History();
      if (h.IsNull()) return true;
      if (h->IsRemoved(s)) return false;
      m = h->Modified(s);
      return true;
    };
    HistoryChain outer;
    outer.steps.push_back(HistoryChain::of(kept));
    outer.steps.push_back(joined);
    FeatureBuilder b(id);
    b.carry(base, outer, out);
    // The inside of each wall is Generated from the face the wall is behind,
    // under the name the kernel's own shell gives it.
    HistoryChain inner;
    if (all) inner.steps.push_back(HistoryChain::of(*all));
    inner.steps.push_back(HistoryChain::of(kept));
    inner.steps.push_back(joined);
    TopTools_IndexedMapOfShape made;
    TopExp::MapShapes(out, TopAbs_FACE, made);
    for (const auto& w : walls) {
      ElementKey bk;
      if (w.inside.IsNull() || !base.keyOf(w.from, bk)) continue;
      TopTools_ListOfShape now;
      {
        const TopTools_ListOfShape& m = inner.Modified(w.inside);
        for (TopTools_ListOfShape::Iterator it(m); it.More(); it.Next()) now.Append(it.Value());
      }
      if (now.IsEmpty()) now.Append(w.inside);
      // The first of them, by where they are, is the inside of that wall;
      // any other is named with the rest below.
      for (const TopoDS_Shape& piece : inPlaceOrder(now)) {
        ElementKey taken;
        if (!made.Contains(piece) || b.body().keyOf(piece, taken)) continue;
        ElementKey k;
        k.feature = id; k.kind = Kind::Face; k.prov = Provenance::Generated;
        k.parent = bk.hash();
        k.seed = hashCombine(bk.hash(), 0x5348454C4Cull);
        b.bind(k, piece);
        break;
      }
    }
    // The rim, and whatever else the shell made: by the faces each touches.
    nameByNeighbours(b, id, out, 0x5348454C4Cull);
    b.deriveLowerCells();
    return b.take();
  } catch (const Standard_Failure&) { return Body(); }
}
}  // namespace

Body shellBody(FeatureId id, const Body& base,
               const std::vector<ElementKey>& openFaces, double thickness, bool rounded) {
  if (base.isNull() || std::fabs(thickness) < Precision::Confusion()) return Body();

  TopTools_ListOfShape toOpen;
  for (const auto& k : openFaces) {
    Resolved r = base.resolve(k);
    // Lost is reported by returning null, never by quietly shelling a
    // different set of faces than the user picked.
    if (r.conf == Confidence::Lost || r.shapes.empty()) return Body();
    if (r.conf == Confidence::Ambiguous) return Body();
    toOpen.Append(r.one());
  }

  try {
    // Sharp: the offset faces meet where they intersect. Rounded: outward
    // corners are rolled round with the thickness as radius. OCCT refuses
    // some solids with one join and not the other (a box with rounded edges
    // fails the sharp one), so the other is tried before giving up; where
    // the offset has no outward corners the two are the same shape anyway.
    BRepOffsetAPI_MakeThickSolid mk, other;
    TopoDS_Shape r;
    BRepOffsetAPI_MakeThickSolid* used = nullptr;
    GProp_GProps before;
    BRepGProp::VolumeProperties(base.shape(), before);
    for (int attempt = 0; attempt < 2 && !used; ++attempt) {
      BRepOffsetAPI_MakeThickSolid& m = attempt ? other : mk;
      const bool arc = attempt ? !rounded : rounded;
      try {
        OCC_CATCH_SIGNALS
        m.MakeThickSolidByJoin(base.shape(), toOpen, thickness, 1e-6,
                               BRepOffset_Skin, Standard_False, Standard_False,
                               arc ? GeomAbs_Arc : GeomAbs_Intersection);
        if (!m.IsDone()) continue;
        TopoDS_Shape out = m.Shape();
        if (out.IsNull() || !BRepCheck_Analyzer(out).IsValid()) continue;
        // Postcondition, and it is not optional: at an absurd thickness OCCT
        // reports IsDone() and returns THE ORIGINAL SOLID, unshelled. Measured
        // on a 40x30x20 box -- t=-14 hollows it correctly, t=-15 fails
        // honestly, and t=-100 hands back 24000mm3, exactly the input. Without
        // this check the caller cannot tell "shelled" from "silently did
        // nothing".
        GProp_GProps after;
        BRepGProp::VolumeProperties(out, after);
        const double dv = after.Mass() - before.Mass();
        if (std::fabs(dv) < Precision::Confusion()) continue;
        if (thickness < 0 && dv >= 0) continue;        // inward must remove material
        // And it is a body: on a part with a round, a draft and a chamfer the
        // kernel has handed back the solid untouched with, for its hollow, one
        // flat face that goes on for ever -- "done", "valid", and of a volume
        // of minus ten to the hundred-and-first.
        if (!notABody(TopoDS_Shape(), out).empty()) continue;
        // Outward, the result is the wall alone, which may hold more or less
        // than the solid it wraps: only "unchanged" says it did nothing.
        r = out;
        used = &m;
      } catch (const Standard_Failure&) {}
    }
    if (!used) {
      Body other = shellByHollowing(id, base, toOpen, thickness, rounded);
      if (other.isNull()) other = shellByWalls(id, base, toOpen, thickness);
      return other;
    }
    BRepOffsetAPI_MakeThickSolid& done = *used;

    FeatureBuilder b(id);
    b.carry(base, done, r);
    TopTools_IndexedMapOfShape all;
    TopExp::MapShapes(r, TopAbs_FACE, all);
    // The inside of the wall behind each face is Generated from that face:
    // the floor of the hollow is "the inside of the bottom" whatever the
    // wall thickness, where named by its position it was a different face
    // after every change of thickness and whatever stood on it was lost.
    for (const auto& bk : base.keys()) {
      if (bk.kind != Kind::Face) continue;
      const Resolved br = base.resolve(bk);
      if (br.conf != Confidence::Exact || br.shapes.empty()) continue;
      try {
        TopTools_ListOfShape gen;
        {
          const TopTools_ListOfShape& g = done.Generated(br.one());
          for (TopTools_ListOfShape::Iterator it(g); it.More(); it.Next()) gen.Append(it.Value());
        }
        // The first of them, by where they are, is the inside of that wall;
        // any other is named with the rest below.
        for (const TopoDS_Shape& piece : inPlaceOrder(gen)) {
          ElementKey taken;
          if (piece.ShapeType() != TopAbs_FACE || !all.Contains(piece) || b.body().keyOf(piece, taken)) continue;
          ElementKey k;
          k.feature = id; k.kind = Kind::Face; k.prov = Provenance::Generated;
          k.parent = bk.hash();
          k.seed = hashCombine(bk.hash(), 0x5348454C4Cull);
          b.bind(k, piece);
          break;
        }
      } catch (const Standard_Failure&) {}
    }
    // Whatever else the offset created (the rim, a rolled corner) has no
    // counterpart upstream: each is named by the faces it touches, which it
    // goes on touching when the wall is made thicker. (Named by where it was,
    // the rim was a different face after every change of thickness, and a
    // round on the lip of a shelled box was lost with it.)
    nameByNeighbours(b, id, r, 0x5348454C4Cull);
    b.deriveLowerCells();
    return b.take();
  } catch (const Standard_Failure&) { return Body(); }
}


namespace {
// The first face of `shape` that has `edge` on it: the reference side of an
// unequal chamfer.
TopoDS_Face faceOfEdge(const TopoDS_Shape& shape, const TopoDS_Edge& edge) {
  TopTools_IndexedDataMapOfShapeListOfShape m;
  TopExp::MapShapesAndAncestors(shape, TopAbs_EDGE, TopAbs_FACE, m);
  const int i = m.FindIndex(edge);
  if (i == 0 || m(i).IsEmpty()) return TopoDS_Face();
  return TopoDS::Face(m(i).First());
}
// The angle between the outward normals of the two faces at an edge's
// middle: zero for a flat seam, pi/2 for a square corner.
double bendAt(const TopoDS_Shape& shape, const TopoDS_Edge& edge) {
  TopTools_IndexedDataMapOfShapeListOfShape m;
  TopExp::MapShapesAndAncestors(shape, TopAbs_EDGE, TopAbs_FACE, m);
  const int i = m.FindIndex(edge);
  if (i == 0 || m(i).Extent() < 2) return M_PI / 2;
  BRepAdaptor_Curve c(edge);
  const gp_Pnt mid = c.Value((c.FirstParameter() + c.LastParameter()) / 2);
  gp_Dir n[2];
  int k = 0;
  for (TopTools_ListIteratorOfListOfShape it(m(i)); it.More() && k < 2; it.Next(), ++k) {
    const TopoDS_Face f = TopoDS::Face(it.Value());
    BRepAdaptor_Surface su(f);
    double u = 0, v = 0;
    // Project the midpoint for its (u, v); a coarse sample is enough here.
    double best = 1e300;
    for (int a = 0; a <= 8; ++a)
      for (int b = 0; b <= 8; ++b) {
        const double uu = su.FirstUParameter() + (su.LastUParameter() - su.FirstUParameter()) * a / 8;
        const double vv = su.FirstVParameter() + (su.LastVParameter() - su.FirstVParameter()) * b / 8;
        const double d = su.Value(uu, vv).Distance(mid);
        if (d < best) { best = d; u = uu; v = vv; }
      }
    GeomLProp_SLProps pr(su.Surface().Surface(), u, v, 1, 1e-7);
    if (!pr.IsNormalDefined()) return M_PI / 2;
    n[k] = pr.Normal();
    if (f.Orientation() == TopAbs_REVERSED) n[k].Reverse();
  }
  return n[0].Angle(n[1]);
}
}  // namespace

Body filletVariable(FeatureId id, const Body& base, const std::vector<ElementKey>& picks,
                    double r1, double r2, bool tangentChain, EdgeSelection* report) {
  return blendByKeys<BRepFilletAPI_MakeFillet>(id, base, picks, std::min(r1, r2), tangentChain, report,
      [&](BRepFilletAPI_MakeFillet& mk, const TopoDS_Edge& e) { mk.Add(r1, r2, e); return std::max(r1, r2); });
}

Body filletChord(FeatureId id, const Body& base, const std::vector<ElementKey>& picks,
                 double chord, bool tangentChain, EdgeSelection* report) {
  // The chord spans the arc between the two faces: for faces whose normals
  // differ by b, chord = 2 r sin(b / 2).
  return blendByKeys<BRepFilletAPI_MakeFillet>(id, base, picks, chord, tangentChain, report,
      [&](BRepFilletAPI_MakeFillet& mk, const TopoDS_Edge& e) {
        const double b = std::max(1e-3, bendAt(base.shape(), e));
        mk.Add(chord / (2 * std::sin(b / 2)), e);
        return chord / (2 * std::sin(b / 2));
      });
}

Body chamferEx(FeatureId id, const Body& base, const std::vector<ElementKey>& picks,
               int type, double d1, double d2OrAngle, bool flip, bool tangentChain,
               EdgeSelection* report) {
  if (type == 0) return chamferByKeys(id, base, picks, d1, tangentChain, report);
  TopTools_IndexedDataMapOfShapeListOfShape m;
  TopExp::MapShapesAndAncestors(base.shape(), TopAbs_EDGE, TopAbs_FACE, m);
  // A face that was picked: round it, the first distance is the one on it.
  std::vector<TopoDS_Shape> pickedFaces;
  for (const auto& k : picks) {
    if (k.kind != Kind::Face) continue;
    const Resolved r = base.resolve(k);
    if (r.conf == Confidence::Exact && !r.shapes.empty()) pickedFaces.push_back(r.one());
  }
  return blendByKeys<BRepFilletAPI_MakeChamfer>(id, base, picks, d1, tangentChain, report,
      [&](BRepFilletAPI_MakeChamfer& mk, const TopoDS_Edge& e) {
        // The side the first distance is measured on. On a picked face, that
        // face; otherwise the one of the edge's two faces whose name comes
        // first -- not whichever the body happens to list first, which
        // changes from one build to the next (2 and 6 became 6 and 2) and is
        // not even the same side all the way round one face.
        std::vector<TopoDS_Face> two;
        const int i = m.FindIndex(e);
        if (i) for (TopTools_ListOfShape::Iterator it(m(i)); it.More(); it.Next()) two.push_back(TopoDS::Face(it.Value()));
        TopoDS_Face f;
        if (!two.empty()) {
          int ref = -1;
          for (std::size_t j = 0; j < two.size() && ref < 0; ++j)
            for (const auto& p : pickedFaces) if (two[j].IsSame(p)) { ref = int(j); break; }
          if (ref < 0 && two.size() > 1) {
            ElementKey a, b;
            ref = base.keyOf(two[0], a) && base.keyOf(two[1], b) && b < a ? 1 : 0;
          }
          if (ref < 0) ref = 0;
          if (flip && two.size() > 1) ref = 1 - ref;
          f = two[std::size_t(ref)];
        }
        if (f.IsNull()) f = faceOfEdge(base.shape(), e);
        if (type == 1) mk.Add(d1, d2OrAngle, e, f);
        else mk.AddDA(d1, d2OrAngle, e, f);
        // (By a distance and an angle, the other distance is the first times
        // the angle's tangent where the faces meet squarely.)
        return type == 1 ? std::max(d1, d2OrAngle) : d1 * std::max(1.0, std::fabs(std::tan(d2OrAngle)));
      });
}

Body subsetOf(const Body& b, const std::vector<TopoDS_Shape>& parts) {
  if (parts.empty()) return Body();
  BRep_Builder bb;
  TopoDS_Compound comp;
  bb.MakeCompound(comp);
  TopTools_IndexedMapOfShape sub;
  for (const auto& p : parts) {
    bb.Add(comp, p);
    TopExp::MapShapes(p, TopAbs_FACE, sub);
    TopExp::MapShapes(p, TopAbs_EDGE, sub);
    TopExp::MapShapes(p, TopAbs_VERTEX, sub);
  }
  FeatureBuilder fb(0);
  fb.setShape(parts.size() == 1 ? parts.front() : TopoDS_Shape(comp));
  for (const auto& k : b.keys()) {
    Resolved r = b.resolve(k);
    if (r.conf == Confidence::Exact && !r.shapes.empty() && sub.Contains(r.one())) fb.bind(k, r.one());
  }
  return fb.take();
}

Body independentBodies(FeatureId id, const Body& prev, const Body& now) {
  if (now.isNull()) return now;
  try {
    std::vector<TopoDS_Shape> solids;
    for (TopExp_Explorer e(now.shape(), TopAbs_SOLID); e.More(); e.Next()) solids.push_back(e.Current());
    if (solids.size() < 2) return now;
    std::vector<TopTools_IndexedMapOfShape> facesOf(solids.size());
    for (std::size_t i = 0; i < solids.size(); ++i) TopExp::MapShapes(solids[i], TopAbs_FACE, facesOf[i]);
    auto holders = [&](const TopoDS_Shape& face) {
      std::vector<std::size_t> out;
      for (std::size_t i = 0; i < solids.size(); ++i) if (facesOf[i].Contains(face)) out.push_back(i);
      return out;
    };
    TopTools_IndexedMapOfShape all, shared;
    TopExp::MapShapes(now.shape(), TopAbs_FACE, all);
    for (int i = 1; i <= all.Extent(); ++i) if (holders(all(i)).size() > 1) shared.Add(all(i));
    if (shared.IsEmpty()) return now;

    // What each body was before: the names of its faces. And what each is
    // now, by the names of the faces that are its alone.
    std::vector<std::vector<std::uint64_t>> were;
    std::vector<TopTools_IndexedMapOfShape> wereFaces;
    if (!prev.isNull())
      for (TopExp_Explorer e(prev.shape(), TopAbs_SOLID); e.More(); e.Next()) {
        wereFaces.emplace_back();
        TopExp::MapShapes(e.Current(), TopAbs_FACE, wereFaces.back());
        were.emplace_back();
      }
    std::vector<ElementKey> faceKeys;
    for (const auto& k : now.keys()) if (k.kind == Kind::Face) faceKeys.push_back(k);
    if (!prev.isNull())
      for (const auto& k : prev.keys()) {
        if (k.kind != Kind::Face) continue;
        const Resolved r = prev.resolve(k);
        if (r.conf != Confidence::Exact || r.shapes.empty()) continue;
        for (std::size_t j = 0; j < wereFaces.size(); ++j) if (wereFaces[j].Contains(r.one())) were[j].push_back(k.hash());
      }
    std::vector<std::vector<std::uint64_t>> own(solids.size());
    for (const auto& k : faceKeys) {
      const Resolved r = now.resolve(k);
      if (r.conf != Confidence::Exact || r.shapes.empty() || shared.Contains(r.one())) continue;
      const auto in = holders(r.one());
      if (in.size() == 1) own[in.front()].push_back(k.hash());
    }
    for (auto& v : were) std::sort(v.begin(), v.end());
    for (auto& v : own) std::sort(v.begin(), v.end());

    // Every body but the first that has a face of another's gets its own.
    std::vector<std::unique_ptr<BRepBuilderAPI_Copy>> own3d(solids.size());
    bool first = true;
    for (std::size_t i = 0; i < solids.size(); ++i) {
      bool has = false;
      for (int s = 1; s <= shared.Extent() && !has; ++s) has = facesOf[i].Contains(shared(s));
      if (!has) continue;
      if (first) { first = false; continue; }
      own3d[i] = std::make_unique<BRepBuilderAPI_Copy>(solids[i]);
    }
    BRep_Builder bb;
    TopoDS_Compound whole;
    bb.MakeCompound(whole);
    for (std::size_t i = 0; i < solids.size(); ++i) bb.Add(whole, own3d[i] ? own3d[i]->Shape() : solids[i]);
    for (TopExp_Explorer e(now.shape(), TopAbs_SHELL, TopAbs_SOLID); e.More(); e.Next()) bb.Add(whole, e.Current());
    for (TopExp_Explorer e(now.shape(), TopAbs_FACE, TopAbs_SHELL); e.More(); e.Next()) bb.Add(whole, e.Current());

    FeatureBuilder fb(0);
    fb.setShape(whole);
    for (const auto& k : faceKeys) {
      const Resolved r = now.resolve(k);
      if (r.conf != Confidence::Exact || r.shapes.empty()) continue;
      const auto in = holders(r.one());
      if (in.empty()) { fb.bind(k, r.one()); continue; }
      std::size_t which = in.front();
      if (in.size() > 1 && !prev.isNull()) {
        // The body this name was on before: of the bodies the face is in
        // now, the one that has most of that body's other names.
        const Resolved before = prev.resolve(k);
        if (before.conf == Confidence::Exact && !before.shapes.empty())
          for (std::size_t j = 0; j < wereFaces.size(); ++j) {
            if (!wereFaces[j].Contains(before.one())) continue;
            std::size_t best = 0;
            for (std::size_t c : in) {
              std::vector<std::uint64_t> both;
              std::set_intersection(own[c].begin(), own[c].end(), were[j].begin(), were[j].end(), std::back_inserter(both));
              if (both.size() > best) { best = both.size(); which = c; }
            }
            break;
          }
      }
      fb.bind(k, own3d[which] ? own3d[which]->ModifiedShape(r.one()) : r.one());
    }
    // A face that was two faces under two names may have come back under
    // one of them only. The body that has been given a face of its own then
    // has it nameless: it is the face that body had there before, under the
    // name it had -- a name `prev` knows and `now` has lost, of a face of
    // that same body on that same surface.
    if (!prev.isNull())
      for (std::size_t i = 0; i < solids.size(); ++i) {
        if (!own3d[i]) continue;
        std::size_t was = wereFaces.size();
        {
          std::size_t best = 0;
          for (std::size_t j = 0; j < wereFaces.size(); ++j) {
            std::vector<std::uint64_t> both;
            std::set_intersection(own[i].begin(), own[i].end(), were[j].begin(), were[j].end(), std::back_inserter(both));
            if (both.size() > best) { best = both.size(); was = j; }
          }
        }
        if (was == wereFaces.size()) continue;
        for (TopExp_Explorer fx(own3d[i]->Shape(), TopAbs_FACE); fx.More(); fx.Next()) {
          ElementKey has;
          if (fb.body().keyOf(fx.Current(), has)) continue;
          GProp_GProps g;
          BRepGProp::SurfaceProperties(fx.Current(), g);
          ElementKey found;
          double nearest = 1e300;
          for (const auto& k : prev.keys()) {
            if (k.kind != Kind::Face || now.resolve(k).conf == Confidence::Exact || fb.body().resolve(k).conf == Confidence::Exact) continue;
            const Resolved r = prev.resolve(k);
            if (r.conf != Confidence::Exact || r.shapes.empty() || !wereFaces[was].Contains(r.one())) continue;
            if (!sameSurface(TopoDS::Face(r.one()), TopoDS::Face(fx.Current()))) continue;
            GProp_GProps g0;
            BRepGProp::SurfaceProperties(r.one(), g0);
            const double d = g0.CentreOfMass().Distance(g.CentreOfMass());
            if (d < nearest) { nearest = d; found = k; }
          }
          if (nearest < 1e299) fb.bind(found, fx.Current());
        }
      }
    // And whatever of a body's new faces still has none is named by the
    // faces round it, as the feature's: never left without.
    for (std::size_t i = 0; i < solids.size(); ++i)
      if (own3d[i]) nameByNeighbours(fb, id, own3d[i]->Shape(), 0x4F574Eull);
    fb.deriveLowerCells();
    return fb.take();
  } catch (const Standard_Failure&) { return now; }
}

Body deleteFaces(FeatureId id, const Body& base, const std::vector<ElementKey>& faces) {
  if (base.isNull() || faces.empty()) return Body();
  try {
    BRepAlgoAPI_Defeaturing df;
    df.SetShape(base.shape());
    std::vector<TopoDS_Shape> going;
    for (const auto& k : faces) {
      Resolved r = base.resolve(k);
      if (r.conf == Confidence::Lost || r.shapes.empty()) return Body();
      for (const auto& f : r.shapes) { df.AddFaceToRemove(f); going.push_back(f); }
    }
    df.SetRunParallel(Standard_False);
    df.SetToFillHistory(Standard_True);
    df.Build(kernelProgress());
    if (!df.IsDone() || df.HasErrors()) return Body();
    const TopoDS_Shape out = df.Shape();
    if (out.IsNull() || !BRepCheck_Analyzer(out).IsValid()) return Body();
    // A face the neighbours cannot close over is left where it was, and the
    // kernel calls that a warning, not a failure: the feature then sat in the
    // timeline having deleted nothing. Every face asked for has to be gone.
    TopTools_IndexedMapOfShape left;
    TopExp::MapShapes(out, TopAbs_FACE, left);
    for (const auto& f : going) if (left.Contains(f)) return Body();
    FeatureBuilder b(id);
    b.carry(base, df, out);
    // The faces that grew to close the gap are made again, and the kernel
    // does not always say which each one was -- sometimes not for one face
    // of the whole part. Each still lies on the surface it lay on: that is
    // how it gets its name back. What is left after that (there should be
    // nothing) is named by the faces round it.
    rebindBySurface(b, base, out);
    nameByNeighbours(b, id, out, 0x44454C46ull);
    b.deriveLowerCells();
    return b.take();
  } catch (const Standard_Failure&) { return Body(); }
}

Body transformBody(FeatureId id, const Body& base, const gp_Trsf& t, bool keepOriginal) {
  if (base.isNull()) return Body();
  try {
    BRepBuilderAPI_Transform xf(base.shape(), t, Standard_True);
    if (!xf.IsDone()) return Body();
    TopoDS_Shape result = xf.Shape();
    if (keepOriginal) {
      // A copy is a body of its own beside the original, as in Fusion.
      BRep_Builder bb;
      TopoDS_Compound c;
      bb.MakeCompound(c);
      for (const TopoDS_Shape* s : {&base.shape(), static_cast<const TopoDS_Shape*>(&result)}) {
        if (s->ShapeType() == TopAbs_COMPOUND) for (TopoDS_Iterator it(*s); it.More(); it.Next()) bb.Add(c, it.Value());
        else bb.Add(c, *s);
      }
      result = c;
    }
    FeatureBuilder b(id);
    b.setShape(result);
    if (!keepOriginal) keepNames(b, base, xf);
    bindTransformedFaces(b, id, base, xf, result, 0x54524E53ull);
    if (keepOriginal)
      for (const auto& k : base.keys()) {
        Resolved r = base.resolve(k);
        if (r.conf == Confidence::Exact && !r.shapes.empty()) b.bind(k, r.one());
      }
    b.deriveLowerCells();
    return b.take();
  } catch (const Standard_Failure&) { return Body(); }
}

Body splitFacesBy(FeatureId id, const Body& base, const std::vector<ElementKey>& faces,
                  const TopoDS_Shape& tool) {
  if (base.isNull() || faces.empty() || tool.IsNull()) return Body();
  try {
    BRepFeat_SplitShape sp(base.shape());
    int added = 0;
    for (const auto& k : faces) {
      Resolved r = base.resolve(k);
      if (r.conf == Confidence::Lost || r.shapes.empty()) return Body();
      const TopoDS_Face f = TopoDS::Face(r.one());
      BRepAlgoAPI_Section sec(f, tool, Standard_False);
      sec.ComputePCurveOn1(Standard_True);
      sec.Approximation(Standard_True);
      sec.Build(kernelProgress());
      if (!sec.IsDone()) continue;
      for (TopExp_Explorer e(sec.Shape(), TopAbs_EDGE); e.More(); e.Next()) {
        sp.Add(TopoDS::Edge(e.Current()), f);
        ++added;
      }
    }
    if (!added) return Body();
    sp.Build(kernelProgress());
    if (!sp.IsDone()) return Body();
    const TopoDS_Shape out = sp.Shape();
    FeatureBuilder b(id);
    b.carry(base, sp, out);
    b.deriveLowerCells();
    return b.take();
  } catch (const Standard_Failure&) { return Body(); }
}

Body splitByShape(FeatureId id, const Body& base, const TopoDS_Shape& tool, bool keepBoth,
                  const gp_Pnt& keepSide) {
  if (base.isNull() || tool.IsNull()) return Body();
  try {
    BRepAlgoAPI_Splitter sp;
    TopTools_ListOfShape args, tools;
    args.Append(base.shape());
    tools.Append(tool);
    sp.SetArguments(args);
    sp.SetTools(tools);
    sp.Build(kernelProgress());
    if (!sp.IsDone() || sp.HasErrors()) return Body();
    TopoDS_Shape out = sp.Shape();
    if (!keepBoth) {
      // Keep the pieces on the side of `keepSide`: the half the tool's
      // normal points away from.
      BRep_Builder bb;
      TopoDS_Compound c;
      bb.MakeCompound(c);
      int n = 0;
      for (TopExp_Explorer e(out, TopAbs_SOLID); e.More(); e.Next()) {
        GProp_GProps g;
        BRepGProp::VolumeProperties(e.Current(), g);
        if (g.CentreOfMass().Distance(keepSide) < 1e300) {
          BRepClass3d_SolidClassifier cl(e.Current(), keepSide, 1e-7);
          if (cl.State() != TopAbs_OUT) { bb.Add(c, e.Current()); ++n; }
        }
      }
      if (n) out = c;
    }
    FeatureBuilder first(id);
    first.carry(base, sp, out);
    if (!keepBoth) {
      nameRest(first, id, out, 0x53504C4954ull);
      first.deriveLowerCells();
      return first.take();
    }
    // Of the pieces each body was cut into, the largest stays that body.
    TopTools_IndexedMapOfShape keepers;
    auto sizeOf = [](const TopoDS_Shape& x) {
      GProp_GProps g;
      if (x.ShapeType() == TopAbs_SOLID) BRepGProp::VolumeProperties(x, g);
      else BRepGProp::SurfaceProperties(x, g);
      return std::fabs(g.Mass());
    };
    auto wholes = [&](TopAbs_ShapeEnum what, TopAbs_ShapeEnum avoid) {
      for (TopExp_Explorer e(base.shape(), what, avoid); e.More(); e.Next()) {
        const TopTools_ListOfShape& made = sp.Modified(e.Current());
        if (made.IsEmpty()) { keepers.Add(e.Current()); continue; }
        TopoDS_Shape best;
        double bestSize = -1;
        for (TopTools_ListOfShape::Iterator it(made); it.More(); it.Next()) {
          const double v = sizeOf(it.Value());
          if (v > bestSize) { bestSize = v; best = it.Value(); }
        }
        if (!best.IsNull()) keepers.Add(best);
      }
    };
    wholes(TopAbs_SOLID, TopAbs_SHAPE);
    wholes(TopAbs_SHELL, TopAbs_SOLID);
    wholes(TopAbs_FACE, TopAbs_SHELL);
    return splitNamed(id, first.take(), out, [&](const TopoDS_Shape& piece) { return keepers.Contains(piece); });
  } catch (const Standard_Failure&) { return Body(); }
}



namespace {
// Faces of `out` nobody named yet: named from their own geometry, so nothing
// a feature makes is unselectable.
void nameRest(FeatureBuilder& b, FeatureId id, const TopoDS_Shape& out, std::uint64_t salt) {
  // By the named faces each touches, and counted off where that tells
  // nothing. (They were named by what each looks like -- where it is and how
  // big: a name gone as soon as the part changed size, and one that a face
  // the kernel does not place to the last digit could lose between one
  // rebuild and the next.)
  nameByNeighbours(b, id, out, salt);
}

// A face a tool will leave in the part, the part it plays (a number that does
// not change when the tool is moved or resized) and where the tool starts.
struct RoleFace {
  TopoDS_Shape face;
  std::uint64_t role = 0;
  gp_Pnt from;
};

// Name what each of those faces became by the part it plays. `chain` is what
// happened to the tools on the way into `out`. A face that ends up in several
// pieces (a wall that passes through a cavity) has them numbered outward from
// where the tool starts, along `along`.
void nameRoles(FeatureBuilder& b, FeatureId id, std::uint64_t salt, const std::vector<RoleFace>& roles,
               HistoryChain& chain, const TopoDS_Shape& out, const gp_Dir& along) {
  TopTools_IndexedMapOfShape made;
  TopExp::MapShapes(out, TopAbs_FACE, made);
  for (const RoleFace& rf : roles) {
    TopTools_ListOfShape now;
    const TopTools_ListOfShape& m = chain.Modified(rf.face);
    for (TopTools_ListOfShape::Iterator it(m); it.More(); it.Next()) now.Append(it.Value());
    if (now.IsEmpty()) now.Append(rf.face);
    std::vector<std::pair<double, TopoDS_Shape>> found;
    for (TopTools_ListOfShape::Iterator it(now); it.More(); it.Next()) {
      ElementKey taken;
      if (!made.Contains(it.Value()) || b.body().keyOf(it.Value(), taken)) continue;
      GProp_GProps g;
      BRepGProp::SurfaceProperties(it.Value(), g);
      found.push_back({gp_Vec(rf.from, g.CentreOfMass()).Dot(gp_Vec(along)), it.Value()});
    }
    std::sort(found.begin(), found.end(), [](const auto& l, const auto& r) { return l.first < r.first; });
    for (std::size_t n = 0; n < found.size(); ++n) {
      ElementKey k;
      k.feature = id; k.kind = Kind::Face; k.prov = Provenance::Generated;
      k.seed = hashCombine(salt, hashCombine(rf.role, n));
      b.bind(k, found[n].second);
    }
  }
}

// The parts of a hole: what its faces are named by, so the wall of a hole is
// the same face after the hole is moved, resized or the part made thicker.
enum HolePart : std::uint64_t { BoreWall = 1, BoreFloor, HeadWall, HeadFloor, Taper, Tip };

// One hole's cutting tool. With `parts`, the faces it will leave and the part
// each plays, and in `chain` what joining the tool's pieces did to them.
TopoDS_Shape holeTool(const gp_Pnt& at, const gp_Dir& into, const HoleSpec& h, double drill,
                      std::vector<std::pair<TopoDS_Shape, std::uint64_t>>* parts = nullptr, HistoryChain* chain = nullptr) {
  const double lift = std::max(h.diameter, drill) * 1e-3 + Precision::Confusion();
  const gp_Pnt mouth = at.Translated(gp_Vec(into) * -lift);
  std::vector<TopoDS_Shape> tools;
  auto part = [&](const TopoDS_Shape& face, HolePart what) { if (parts) parts->push_back({face, what}); };
  {
    BRepPrimAPI_MakeCylinder bore(gp_Ax2(mouth, into), h.diameter / 2, drill + lift);
    tools.push_back(bore.Shape());
    part(bore.Cylinder().LateralFace(), BoreWall);
    part(bore.Cylinder().TopFace(), BoreFloor);
  }
  if (h.tipAngle > 1e-6 && h.depth > Precision::Confusion()) {
    // The drill point: a cone at the bottom of a blind hole.
    const double tip = h.diameter / 2 / std::tan(h.tipAngle / 2);
    BRepPrimAPI_MakeCone point(gp_Ax2(mouth.Translated(gp_Vec(into) * (drill + lift)), into), h.diameter / 2, 0, tip);
    tools.push_back(point.Shape());
    part(point.Cone().LateralFace(), Tip);
  }
  if ((h.type == 1 || h.type == 3) && h.headDiameter > h.diameter && h.headDepth > Precision::Confusion()) {
    BRepPrimAPI_MakeCylinder head(gp_Ax2(mouth, into), h.headDiameter / 2, h.headDepth + lift);
    tools.push_back(head.Shape());
    part(head.Cylinder().LateralFace(), HeadWall);
    part(head.Cylinder().TopFace(), HeadFloor);
    if (h.type == 3) {
      // Counterdrill: the bore's floor is a cone down to the drill, at the angle.
      const double half = (h.sinkAngle > 1e-6 ? h.sinkAngle : M_PI / 2) / 2;
      const double step = (h.headDiameter - h.diameter) / 2 / std::tan(half);
      if (step > Precision::Confusion()) {
        BRepPrimAPI_MakeCone cone(gp_Ax2(mouth.Translated(gp_Vec(into) * (h.headDepth + lift)), into),
                                  h.headDiameter / 2, h.diameter / 2, step);
        tools.push_back(cone.Shape());
        part(cone.Cone().LateralFace(), Taper);
      }
    }
  }
  else if (h.type == 2 && h.headDiameter > h.diameter) {
    const double half = (h.sinkAngle > 1e-6 ? h.sinkAngle : M_PI / 2) / 2;
    const double sinkDepth = (h.headDiameter - h.diameter) / 2 / std::tan(half);
    if (sinkDepth > Precision::Confusion()) {    // head-wide at the face, not at the lifted mouth
      BRepPrimAPI_MakeCone cone(gp_Ax2(mouth, into), h.headDiameter / 2 + lift * std::tan(half), h.diameter / 2, sinkDepth + lift);
      tools.push_back(cone.Shape());
      part(cone.Cone().LateralFace(), Taper);
    }
  }
  TopoDS_Shape tool = tools.front();
  for (std::size_t i = 1; i < tools.size(); ++i) {
    auto fu = std::make_shared<BRepAlgoAPI_Fuse>(tool, tools[i]);
    tool = fu->Shape();
    if (chain)
      chain->steps.push_back([fu](const TopoDS_Shape& x, TopTools_ListOfShape& m) {
        if (fu->IsDeleted(x)) return false;
        m = fu->Modified(x);
        return true;
      });
  }
  return tool;
}
}  // namespace

Body holesAt(FeatureId id, const Body& base, const std::vector<gp_Pnt>& points, const gp_Dir& into,
             const HoleSpec& spec, const std::vector<std::uint64_t>& ids) {
  if (base.isNull() || points.empty() || spec.diameter < Precision::Confusion()) return Body();
  try {
    double drill = spec.depth;
    if (!(drill > Precision::Confusion())) {
      Bnd_Box bb;
      BRepBndLib::Add(base.shape(), bb);
      if (bb.IsVoid()) return Body();
      drill = 2 * std::sqrt(bb.SquareExtent()) + 1;
    }
    BRep_Builder bb;
    TopoDS_Compound tools;
    bb.MakeCompound(tools);
    // Each face a hole leaves is named by the point it is drilled at and the
    // part of the hole it is: the same name whatever the hole's size, and
    // whatever other points are added to the sketch.
    std::vector<RoleFace> roles;
    HistoryChain chain;
    for (std::size_t i = 0; i < points.size(); ++i) {
      std::vector<std::pair<TopoDS_Shape, std::uint64_t>> parts;
      bb.Add(tools, holeTool(points[i], into, spec, drill, &parts, &chain));
      const std::uint64_t who = i < ids.size() ? ids[i] : i + 1;
      for (const auto& [face, what] : parts) roles.push_back({face, hashCombine(who, what), points[i]});
    }
    BRepAlgoAPI_Cut op(base.shape(), tools, kernelProgress());
    if (!op.IsDone()) return Body();
    const TopoDS_Shape out = op.Shape();
    // (The careful way, as drillHole() and for its reason.)
    const GProp_GProps before = measuredVolume(base.shape()), after = measuredVolume(out);
    if (before.Mass() - after.Mass() < Precision::Confusion()) return Body();
    if (!TopExp_Explorer(out, TopAbs_FACE).More()) return Body();      // the holes took the whole body
    if (!drilled(base.shape(), out, tools, before.Mass() - after.Mass())) return Body();
    chain.steps.push_back(HistoryChain::of(op));
    FeatureBuilder b(id);
    b.carry(base, op, out);
    nameRoles(b, id, 0x484F4C45ull, roles, chain, out, into);
    nameRest(b, id, out, 0x484F4C45ull);
    // Drilled away from the part, a hole still takes a sliver: its tool
    // starts a hair behind the sketch so the mouth is a clean cut. A hole is
    // one that goes somewhere -- some face of it lies past the sketch, the
    // way it drills.
    {
      double reach = -1e300;
      for (TopExp_Explorer fx(out, TopAbs_FACE); fx.More(); fx.Next()) {
        ElementKey k;
        if (!b.body().keyOf(fx.Current(), k) || k.feature != id) continue;
        for (TopExp_Explorer vx(fx.Current(), TopAbs_VERTEX); vx.More(); vx.Next())
          reach = std::max(reach, gp_Vec(points.front(), BRep_Tool::Pnt(TopoDS::Vertex(vx.Current()))).Dot(gp_Vec(into)));
      }
      if (reach < 1e-6) return Body();
    }
    b.deriveLowerCells();
    return b.take();
  } catch (const Standard_Failure&) { return Body(); }
}

Body embossFaces(FeatureId id, const Body& base, const std::vector<TopoDS_Face>& profiles,
                 const gp_Dir& along, const ElementKey& onFace, double depth, bool deboss) {
  if (base.isNull() || profiles.empty() || depth < Precision::Confusion()) return Body();
  Resolved r = base.resolve(onFace);
  if (r.conf == Confidence::Lost || r.shapes.empty() || r.one().ShapeType() != TopAbs_FACE) return Body();
  try {
    const TopoDS_Face target = TopoDS::Face(r.one());
    // A shell of the face, `depth` thick, outward for an emboss and inward
    // for a deboss: the letters are this shell where they shadow it.
    BRepOffset_MakeOffset thick;
    thick.Initialize(target, deboss ? -depth : depth, 1e-6, BRepOffset_Skin, Standard_False, Standard_False,
                     GeomAbs_Intersection, Standard_True);
    thick.MakeOffsetShape();
    if (!thick.IsDone()) return Body();
    const TopoDS_Shape slab = thick.Shape();
    Bnd_Box bb;
    BRepBndLib::Add(base.shape(), bb);
    const double reach = 4 * std::sqrt(bb.SquareExtent()) + 10;
    BRep_Builder bld;
    TopoDS_Compound prisms;
    bld.MakeCompound(prisms);
    // Each profile swept through the part; the sweeps are kept, to say
    // afterwards which wall of which letter each face is.
    std::vector<std::unique_ptr<BRepPrimAPI_MakePrism>> swept;
    std::vector<TopoDS_Shape> outlines;
    for (const auto& f : profiles) {
      gp_Trsf back;
      back.SetTranslation(gp_Vec(along) * -reach / 2);
      const TopoDS_Shape moved = BRepBuilderAPI_Transform(f, back, Standard_True).Shape();
      swept.push_back(std::make_unique<BRepPrimAPI_MakePrism>(moved, gp_Vec(along) * reach));
      outlines.push_back(moved);
      bld.Add(prisms, swept.back()->Shape());
    }
    BRepAlgoAPI_Common shadow(prisms, slab, kernelProgress());
    if (!shadow.IsDone() || shadow.Shape().IsNull()) return Body();
    // The projection passes right through a curved part; only the side
    // facing the sketch is embossed. Keep the pieces nearest its plane.
    gp_Pnt origin;
    {
      GProp_GProps g;
      BRepGProp::SurfaceProperties(profiles.front(), g);
      origin = g.CentreOfMass();
    }
    std::vector<std::pair<double, TopoDS_Shape>> pieces;
    double nearest = 1e300;
    for (TopExp_Explorer e(shadow.Shape(), TopAbs_SOLID); e.More(); e.Next()) {
      GProp_GProps g;
      BRepGProp::VolumeProperties(e.Current(), g);
      const double dist = std::fabs(gp_Vec(origin, g.CentreOfMass()).Dot(gp_Vec(along)));
      pieces.emplace_back(dist, e.Current());
      nearest = std::min(nearest, dist);
    }
    if (pieces.empty()) return Body();
    TopoDS_Compound near;
    bld.MakeCompound(near);
    for (const auto& [dist, piece] : pieces)
      if (dist <= nearest + 2 * depth + 1e-6) bld.Add(near, piece);
    const TopoDS_Shape letters = near;
    TopoDS_Shape out;
    std::unique_ptr<BRepAlgoAPI_BooleanOperation> op;
    // (Given its two shapes, the operation is carried out as it is made.)
    if (deboss) op = std::make_unique<BRepAlgoAPI_Cut>(base.shape(), letters, kernelProgress());
    else op = std::make_unique<BRepAlgoAPI_Fuse>(base.shape(), letters, kernelProgress());
    if (!op->IsDone()) return Body();
    out = op->Shape();
    GProp_GProps before, after;
    BRepGProp::VolumeProperties(base.shape(), before);
    BRepGProp::VolumeProperties(out, after);
    if (std::fabs(before.Mass() - after.Mass()) < Precision::Confusion()) return Body();
    FeatureBuilder b(id);
    b.carry(base, *op, out);
    // The walls: by the profile and which side of its outline they rise
    // from. The tops (or floors): by the profile whose walls they meet. The
    // same names at any height, so a sketch on a raised face stays on it.
    {
      const std::uint64_t salt = 0x454D424Full;
      HistoryChain chain;
      chain.steps.push_back(HistoryChain::of(shadow));
      chain.steps.push_back(HistoryChain::of(*op));
      TopTools_IndexedMapOfShape made;
      TopExp::MapShapes(out, TopAbs_FACE, made);
      std::vector<RoleFace> walls;
      TopTools_DataMapOfShapeInteger profileOf;       // a finished wall -> its profile
      for (std::size_t p = 0; p < swept.size(); ++p) {
        std::uint64_t e = 0;
        TopTools_IndexedMapOfShape edges;
        TopExp::MapShapes(outlines[p], TopAbs_EDGE, edges);
        for (int i = 1; i <= edges.Extent(); ++i, ++e)
          for (TopTools_ListOfShape::Iterator g(swept[p]->Generated(edges(i))); g.More(); g.Next()) {
            walls.push_back({g.Value(), hashCombine(p + 1, hashCombine(1, e)), origin});
            const TopTools_ListOfShape& now = chain.Modified(g.Value());
            for (TopTools_ListOfShape::Iterator it(now); it.More(); it.Next())
              if (made.Contains(it.Value()) && !profileOf.IsBound(it.Value())) profileOf.Bind(it.Value(), int(p));
            if (now.IsEmpty() && made.Contains(g.Value()) && !profileOf.IsBound(g.Value())) profileOf.Bind(g.Value(), int(p));
          }
      }
      nameRoles(b, id, salt, walls, chain, out, along);
      TopTools_IndexedDataMapOfShapeListOfShape facesOf;
      TopExp::MapShapesAndAncestors(out, TopAbs_EDGE, TopAbs_FACE, facesOf);
      std::uint64_t si = 0;
      for (TopExp_Explorer s(slab, TopAbs_FACE); s.More(); s.Next(), ++si) {
        TopTools_ListOfShape now;
        const TopTools_ListOfShape& m = chain.Modified(s.Current());
        for (TopTools_ListOfShape::Iterator it(m); it.More(); it.Next()) now.Append(it.Value());
        if (now.IsEmpty()) now.Append(s.Current());
        std::map<int, std::vector<std::pair<double, TopoDS_Shape>>> perProfile;
        for (TopTools_ListOfShape::Iterator it(now); it.More(); it.Next()) {
          ElementKey taken;
          if (!made.Contains(it.Value()) || b.body().keyOf(it.Value(), taken)) continue;
          int owner = -1;
          for (TopExp_Explorer x(it.Value(), TopAbs_EDGE); x.More() && owner < 0; x.Next()) {
            const int at = facesOf.FindIndex(x.Current());
            if (!at) continue;
            for (TopTools_ListOfShape::Iterator nb(facesOf(at)); nb.More(); nb.Next())
              if (profileOf.IsBound(nb.Value())) { owner = profileOf.Find(nb.Value()); break; }
          }
          if (owner < 0) continue;
          GProp_GProps g;
          BRepGProp::SurfaceProperties(it.Value(), g);
          perProfile[owner].push_back({gp_Vec(origin, g.CentreOfMass()).Dot(gp_Vec(along)), it.Value()});
        }
        for (auto& [owner, pieces2] : perProfile) {
          std::sort(pieces2.begin(), pieces2.end(), [](const auto& l, const auto& r2) { return l.first < r2.first; });
          for (std::size_t n = 0; n < pieces2.size(); ++n) {
            ElementKey k;
            k.feature = id; k.kind = Kind::Face; k.prov = Provenance::Generated;
            k.seed = hashCombine(salt, hashCombine(hashCombine(std::uint64_t(owner) + 1, hashCombine(2, si)), n));
            b.bind(k, pieces2[n].second);
          }
        }
      }
    }
    nameRest(b, id, out, 0x454D424Full);
    b.deriveLowerCells();
    return b.take();
  } catch (const Standard_Failure&) { return Body(); }
}

Body ribFrom(FeatureId id, const Body& base, const TopoDS_Wire& wire, const gp_Pln& plane,
             double thickness, int side) {
  if (base.isNull() || wire.IsNull() || thickness < Precision::Confusion()) return Body();
  try {
    // The curve's ends, its chord, and the in-plane direction across it.
    TopoDS_Vertex v0, v1;
    TopExp::Vertices(wire, v0, v1);
    const gp_Pnt e0 = BRep_Tool::Pnt(v0), e1 = BRep_Tool::Pnt(v1);
    if (e0.Distance(e1) < Precision::Confusion()) return Body();
    const gp_Dir n = plane.Axis().Direction();
    const gp_Dir chord(gp_Vec(e0, e1));
    const gp_Dir across = n.Crossed(chord);
    BRepAdaptor_CompCurve cc(wire);
    const gp_Pnt mid = cc.Value((cc.FirstParameter() + cc.LastParameter()) / 2);
    Bnd_Box bb;
    BRepBndLib::Add(base.shape(), bb);
    const double reach = 2 * std::sqrt(bb.SquareExtent()) + 1;
    const double eps = std::min(thickness, 1.0) * 1e-2;
    const double lo = side == 0 ? -thickness / 2 : side == 1 ? 0 : -thickness;
    // The wall swept from the curve, `reach` across, one way or the other;
    // what of it lies between the curve and the body is the rib. The side
    // that meets the body nearer is the one meant.
    Body best;
    double bestVol = -1;
    for (int dirSign : {1, -1}) {
      const gp_Vec sweep = gp_Vec(across) * (reach * dirSign);
      BRepPrimAPI_MakePrism sheetOf(wire, sweep);
      const TopoDS_Shape sheet = sheetOf.Shape();
      gp_Trsf shift;
      shift.SetTranslation(gp_Vec(n) * lo);
      BRepBuilderAPI_Transform placed(sheet, shift, Standard_True);
      const TopoDS_Shape moved = placed.Shape();
      BRepPrimAPI_MakePrism slabOf(moved, gp_Vec(n) * thickness);
      const TopoDS_Shape slab = slabOf.Shape();
      // What each face of the slab is to the rib -- one side, the other, the
      // top that runs along the sketched curve, an end -- which is what its
      // faces are named by: the same at any thickness.
      std::vector<RoleFace> parts;
      {
        std::uint64_t e = 0;
        for (TopExp_Explorer x(wire, TopAbs_EDGE); x.More(); x.Next(), ++e) {
          for (TopTools_ListOfShape::Iterator g(sheetOf.Generated(x.Current())); g.More(); g.Next()) {
            const TopoDS_Shape wall = placed.ModifiedShape(g.Value());
            parts.push_back({slabOf.FirstShape(wall), hashCombine(1, e), mid});
            parts.push_back({slabOf.LastShape(wall), hashCombine(2, e), mid});
          }
          for (TopTools_ListOfShape::Iterator g(slabOf.Generated(placed.ModifiedShape(x.Current()))); g.More(); g.Next())
            parts.push_back({g.Value(), hashCombine(3, e), mid});
        }
        std::uint64_t end = 0;
        for (const TopoDS_Vertex& v : {v0, v1}) {
          for (TopTools_ListOfShape::Iterator g(sheetOf.Generated(v)); g.More(); g.Next())
            for (TopTools_ListOfShape::Iterator h(slabOf.Generated(placed.ModifiedShape(g.Value()))); h.More(); h.Next())
              parts.push_back({h.Value(), hashCombine(4, end), mid});
          ++end;
        }
      }
      BRepAlgoAPI_Cut free(slab, base.shape(), kernelProgress());
      if (!free.IsDone()) continue;
      const gp_Pnt probe = mid.Translated(gp_Vec(across) * (eps * dirSign) + gp_Vec(n) * (lo + thickness / 2));
      BRep_Builder bld;
      TopoDS_Compound keep;
      bld.MakeCompound(keep);
      int kept = 0;
      double vol = 0;
      for (TopExp_Explorer e(free.Shape(), TopAbs_SOLID); e.More(); e.Next()) {
        BRepClass3d_SolidClassifier cl(e.Current(), probe, 1e-7);
        if (cl.State() == TopAbs_OUT) continue;
        // A piece that runs all the way to the end of the sweep never met
        // the body: that side is open.
        Bnd_Box pb;
        BRepBndLib::Add(e.Current(), pb);
        const gp_Pnt far = mid.Translated(sweep);
        if (!pb.IsOut(far)) continue;
        GProp_GProps g;
        BRepGProp::VolumeProperties(e.Current(), g);
        vol += g.Mass();
        bld.Add(keep, e.Current());
        ++kept;
      }
      if (!kept) continue;
      if (bestVol < 0 || vol < bestVol) {
        BRepAlgoAPI_Fuse op(base.shape(), keep, kernelProgress());
        if (!op.IsDone()) continue;
        ShapeUpgrade_UnifySameDomain u;
        const TopoDS_Shape out = unifySafely(op.Shape(), u);
        FeatureBuilder fb(id);
        fb.carry(base, op, op.Shape());
        {
          HistoryChain chain;
          chain.steps.push_back(HistoryChain::of(free));
          chain.steps.push_back(HistoryChain::of(op));
          nameRoles(fb, id, 0x524942ull, parts, chain, op.Shape(), n);
        }
        Body pre = fb.take();
        FeatureBuilder ub(id);
        ub.setShape(out);
        TopTools_IndexedMapOfShape fm;
        TopExp::MapShapes(out, TopAbs_FACE, fm);
        for (const auto& k : pre.keys()) {
          if (k.kind != Kind::Face) continue;
          Resolved r = pre.resolve(k);
          if (r.conf == Confidence::Lost || r.shapes.empty()) continue;
          const TopTools_ListOfShape& m = u.History()->Modified(r.one());
          if (!m.IsEmpty()) ub.bind(k, m.First());
          else if (fm.Contains(r.one())) ub.bind(k, r.one());
        }
        nameRest(ub, id, out, 0x524942ull);
        ub.deriveLowerCells();
        best = ub.take();
        bestVol = vol;
      }
    }
    return best;
  } catch (const Standard_Failure&) { return Body(); }
}

namespace {
// Which way the last thread was cut -- 1 made outright, 2 by the booleans, 0
// not at all -- and whether making it outright is switched off (for the test
// that sets the one beside the other).
int& threadRouteWas() { static thread_local int route = 0; return route; }
bool& threadBooleansOnly() { static thread_local bool only = false; return only; }

// A thread made, not cut.
//
// Cutting a swept groove out of a body has the kernel find where every turn
// of the groove's faces meets the cylinder: a fifth of a second a turn, ten
// seconds and more for a long bolt. But there is nothing to find. Where a V
// groove that follows a helix meets the cylinder it is cut into, and the
// planes it stops at, is known outright: two helices on the cylinder and one
// at the root, straight lines from the one to the other, and a spiral where
// a flank meets an end plane. So the faces of the threaded stretch are made
// from that and set into the solid in place of the cylinder's face. Each
// edge is made once and handed to both the faces it lies between: the skin
// is closed because it is one skin, not because pieces were sewn together.
//
// What is made is what a thread is, and no more faces than that. For a
// thread of up to kTurnsToAFace turns (twelve):
//   - each flank of the groove: ONE face from the spiral it starts with to
//     the spiral it finishes with, however many turns lie between;
//   - the crest, the land left standing between one turn of the groove and
//     the next: ONE ribbon from end to end. It cannot stay on the cylinder's
//     own surface -- that surface closes on itself, the kernel keeps a face
//     within one turn of it, and the land would be in a piece for every
//     turn. So it is given a surface that does not close: the helix along
//     the upper side of the groove's mouth, carried straight up the axis to
//     the lower side of the mouth one turn on. That is the cylinder to
//     within a hundredth of a micron;
//   - where the thread stops short of the end of the face, the plain stretch
//     beyond: still a face of the cylinder itself, ending at a full circle
//     where the thread stops;
//   - a small flat wall wherever the groove stops against the body.
// One edge runs along each side of the mouth and one along the root, from
// end to end; nothing crosses a flank or the crest between its two ends.
//
// That is the whole of it up to twelve turns: seven faces on a plain bolt
// threaded part of the way (two flanks, the crest, the wall, the plain
// stretch and the two flat ends), five when it is threaded whole. Across
// what the booleans leave as a joint at every turn there is nothing: each
// surface is one polynomial to the turn, and goes from one turn into the
// next with its direction and its bend unbroken (see wound()).
// (The booleans leave a face and an edge for every turn. The two ways do not
// divide the thread alike, and so do not give its faces the same names: the
// faces made here are named for the part each plays.)
//
// A longer thread has each flank and the crest in STRETCHES: the fewest
// equal ones that keep each within twelve turns (two for 13 turns, four for
// 40, nine for 100), so three faces more for every stretch more and none for
// a turn. One face that winds round the axis forty times is what was asked
// for, and the rest of the kernel cannot be trusted with it. Measured on
// M10 x 1.5, by the number of turns in one face (test_thread, "m"):
//   - whether a place is in the solid (BRepClass3d_SolidClassifier, which the
//     booleans go by, and beyond() and clear() here): right at 96 places of
//     96 up to 40 turns in that measurement, but wrong at 1 of 78 at 40
//     turns and at 7 of 30 at 300 in another, and slower with every turn --
//     0.03 s a place at 8 and 12 turns, 0.05 at 16, 0.07 at 20, 0.15 at 40;
//   - a box cut, a block joined on, a cross hole, after the thread: 1.5,
//     2.5 and 1.2 s at 8 and at 12 turns; the join twice that at 16 and 20;
//     the cut refused outright at 30; the join 9 s at 40;
//   - the kernel's mesher (BRepMesh), at the fineness the viewport asks: a
//     face of up to 13 turns right; of 16, triangles 0.06 mm off it; of 19
//     to 21 and of 40, triangles half a millimetre off a groove 0.8 deep
//     and the area some percent out -- and slow at any length, about a
//     second for 13 turns and a quarter of a minute for 40. (It sizes a
//     face up from twenty points along it, which on a long helix are turns
//     apart and all but in a row.) Faces as they come from here do not go
//     to the mesher at all (see triangles()); a face a later feature has
//     cut does, and then it has to be one the mesher gets right;
//   - the kernel's quick way of taking a volume (BRepGProp with no tolerance
//     given) steps along a face with a fixed handful of points: a tenth of
//     a percent of the groove out at 8 turns, more than the groove at 40.
//     measuredVolume() and measuredArea() are right at any length, and are
//     what is used on a threaded body (threadBuilt() does).
// Twelve is the most that was clean on every count, with sixteen the first
// that was not.
//
// Where one stretch goes into the next there is a joint: an edge straight
// across the face. In shape it is nothing -- the surfaces either side are
// the same polynomial there, each going on past the joint (surfaceOf()) --
// and it is to be nothing to the person either, as the seam of a cylinder is
// nothing: build() marks it for the kernel as smooth through and through
// between its two faces (the mark a seam is given, which is what keeps an
// edge from being drawn), and threadBuilt() leaves it and its two ends
// without a name (what has no name is not offered for picking). A click on
// the thread still picks the stretch under it. Two faces that share an edge
// so marked, with no name, are one face in stretches: that is what there is
// for the viewport to go by in picking and lighting them up as one.
//
// The flanks and the crest come with their triangles (see triangles()).
//
// Everything is measured the way the swept groove is laid out: an angle round
// the axis from where the groove's helix starts, counted the way the thread
// winds (so a left-hand thread is the same arithmetic with the frame turned
// over), and a height along the axis.
class ThreadBuilt {
 public:
  ThreadBuilt(const TopoDS_Shape& whole, const TopoDS_Face& picked, double pitch, double length, bool rightHand)
      : myWhole(whole), myFace(picked), p(pitch), myLength(length), myHand(rightHand ? 1.0 : -1.0) {}

  // False when this is not a face it knows how to thread, or when what it
  // made did not come together. The thread is then cut the old way.
  bool make() {
    try {
      return measure() && ends() && clear() && wind() && plan() && settle() && build() && join();
    } catch (const Standard_Failure&) { return false; }
  }
  const TopoDS_Shape& shape() const { return myResult; }
  // What the groove holds, exactly: its section -- a triangle `m` wide at the
  // face and `h` deep -- taken round the axis, len / p turns of it.
  double removed() const { return M_PI * m * h * (len / p) * (internal ? R + h / 3 : R - h / 3); }

  // What became of the faces of the body, the way FeatureBuilder::carry()
  // asks an algorithm: the cylinder's face is now what is left of it -- the
  // crest, and the plain stretch beyond the thread when there is one -- and
  // a face that lost part of an edge is itself. (A thread the whole length
  // of the face leaves the crest alone, and carry() gives it the face's own
  // name. With a plain stretch as well the two are the pieces of a face cut
  // in two: each is named after the cylinder and told from the other by the
  // faces it touches, the crest those at the end the thread starts from and
  // the plain stretch those at the far end. The plain stretch is listed
  // first, being the cylinder still; carry() does not go by the order.)
  Standard_Boolean IsDeleted(const TopoDS_Shape&) { return Standard_False; }
  const TopTools_ListOfShape& Modified(const TopoDS_Shape& s) {
    myAnswer.Clear();
    if (s.IsSame(myFace)) {
      if (!myRest.IsNull()) myAnswer.Append(myRest);
      for (const Stretch& crest : myStretches[2])
        if (!crest.face.IsNull()) myAnswer.Append(crest.face);
    } else if (const TopoDS_Shape* now = myBecame.Seek(s)) {
      myAnswer.Append(*now);
    }
    return myAnswer;
  }
  // The faces there were none of before, each with the part it plays: 1 the
  // flank above the root and 2 the one below it, 3 the wall the groove starts
  // at and 4 the one it finishes at. (The crest is not here: it is what the
  // cylinder's face became.) That is what they are named by: the same at
  // every build and whatever the thread's pitch or length, and nothing has
  // to be measured to tell one from another. (A flank in stretches: the
  // first stretch is 1 or 2, as the flank is when it is in one piece, and
  // each one after it eight more than the one before -- so the name a flank
  // has on a short thread leads to the start of it on a long one.)
  std::vector<std::pair<TopoDS_Face, std::uint64_t>> fresh() const {
    std::vector<std::pair<TopoDS_Face, std::uint64_t>> out;
    for (int f = 0; f < 2; ++f)
      for (std::size_t i = 0; i < myStretches[f].size(); ++i)
        if (!myStretches[f][i].face.IsNull()) out.push_back({myStretches[f][i].face, std::uint64_t(1 + f) + 8 * i});
    for (int i = 0; i < 2; ++i)
      if (!myWallFace[i].IsNull()) out.push_back({myWallFace[i], std::uint64_t(3 + i)});
    return out;
  }
  // The edges where one stretch of a flank or of the crest goes into the
  // next, and the points they end at: not edges or corners of the part.
  TopTools_IndexedMapOfShape joints() const {
    TopTools_IndexedMapOfShape out;
    for (const auto& [key, r] : myRails)
      if (r.line == JointLine && !r.edges.empty() && !r.edges.front().IsNull()) TopExp::MapShapes(r.edges.front(), out);
    return out;
  }

 private:
  static constexpr double kTurn = 2 * M_PI;
  static double turned(double a) {
    a = std::fmod(a, kTurn);
    return a < 0 ? a + kTurn : a;
  }

  // ---- lines that edges lie along -----------------------------------------
  // Each line the new faces meet along is marked wherever a face has a corner
  // on it, and holds one edge from each mark to the next. A face asks for
  // the edges from one of its corners to another, and so do its neighbours:
  // they get the same ones.
  // (RingA and RingB are the circles the face ends at, which the body has
  // already; Stop is the circle a thread that ends short of RingB stops at,
  // which is new.)
  // (JointLine: where one stretch of a flank or of the crest goes into the
  // next, straight across the face from one long side of it to the other.)
  enum Line { MouthAbove, MouthBelow, RootLine, SeamLine, RingA, RingB, Stop, SpiralLine, JointLine };
  struct Mark {
    double at = 0;
    TopoDS_Vertex v;
  };
  struct Rail {
    Line line = SeamLine;
    int flank = 0, n = 0;          // a spiral's flank, and which end of the thread it is at; a joint's face (2: the crest) and the stretch it starts
    bool round = false;            // goes round the axis and meets itself
    double speed = 1;              // length for one of whatever it is measured in
    std::vector<Mark> marks;
    std::vector<TopoDS_Edge> edges;   // edges[i]: from marks[i] to the next
    std::vector<char> along;          // whether edges[i] runs the way the marks do
    // For the triangles (see triangles()): the edge's own parameter at
    // marks[i] and at the next, the places along it the triangles have a
    // corner (how far past marks[i], the first 0 and the last the whole of
    // it), and whether it has been given them as a line of its own yet.
    std::vector<std::pair<double, double>> params;
    std::vector<std::vector<double>> nodes;
    std::vector<char> drawn;
  };
  // An edge the body already has, that the new faces keep or keep part of.
  struct Old {
    TopoDS_Edge e;
    double f = 0, l = 0;           // its parameters
    double from = 0, span = 0;     // a ring's edge: the angle it starts at, and how far round it goes
    bool along = true;             // whether it runs the way the angle (the seam: the height) grows
    TopoDS_Vertex first, last;
    bool whole = false;            // kept as it is
    std::vector<std::pair<double, TopoDS_Edge>> parts;
  };
  struct Side {
    Rail* rail = nullptr;          // none: the ring at the far end of the cylinder, whole
    double a = 0, b = 0;           // from where to where along it
    gp_Pnt2d from, to;             // the same in the parameters of the face's surface
  };
  enum What { Crest, Rest, Flank, Wall };
  struct Patch {
    What what = Crest;
    int flank = 0;
    bool finish = false;
    int stretch = 0;               // of a flank or the crest: which stretch of it
    std::vector<Side> sides;
  };
  // A flank or the crest is one face up to kTurnsToAFace turns of thread, and
  // beyond that as many equal stretches as keep each within it (see the top).
  // A stretch runs between two angles, counted on the side of the mouth the
  // face's surface is counted from: straight across the face at each, where
  // that is not an end of the thread.
  struct Stretch {
    double from = 0, to = 0;
    Handle(Geom_BSplineSurface) surface;
    TopoDS_Face face;
  };
  static constexpr int kTurnsToAFace = 12;

  Rail& rail(Line l, int flank = 0, int n = 0) {
    auto [it, fresh] = myRails.try_emplace(std::make_tuple(int(l), flank, n));
    Rail& r = it->second;
    if (fresh) {
      r.line = l; r.flank = flank; r.n = n;
      r.round = l == RingA || l == RingB || l == Stop;
      switch (l) {
        case MouthAbove: case MouthBelow: r.speed = std::hypot(R, p / kTurn); break;
        case RootLine: r.speed = std::hypot(Rr, p / kTurn); break;
        case RingA: case RingB: case Stop: r.speed = R; break;
        case SpiralLine: r.speed = std::hypot(h, std::max(R, Rr) * across); break;
        case SeamLine: case JointLine: r.speed = 1; break;
      }
    }
    return r;
  }

  // ---- where things are ---------------------------------------------------
  gp_Pnt at(double r, double th, double z) const {
    return O.Translated(X * (r * std::cos(th)) + Y * (r * std::sin(th)) + D * z);
  }
  double along(const gp_Pnt& P) const { return gp_Vec(O, P).Dot(D); }
  double angleOf(const gp_Pnt& P) const {
    const gp_Vec d(O, P);
    return std::atan2(d.Dot(Y), d.Dot(X));
  }
  // The height of the groove's root at an angle.
  double zc(double th) const { return za - p / 2 + p * th / kTurn; }
  // A flank (0 the one above the root, 1 the one below) is straight lines
  // from the mouth (w = 0) to the root (w = 1), each in a plane through the axis.
  gp_Pnt onFlank(int f, double th, double w) const {
    return at(R + w * (Rr - R), th, zc(th) + (f ? -1 : 1) * (1 - w) * m / 2);
  }
  // Where a flank meets the plane the thread starts (0) or finishes (1) at:
  // a spiral from the mouth in to the root, the angle moving evenly with w.
  double spiralAngle(int f, int end, double w) const {
    return (f ? (end ? thLb : thLa) : (end ? thUb : thUa)) + (f ? -1 : 1) * w * across;
  }
  gp_Pnt pointOn(const Rail& r, double x) const {
    switch (r.line) {
      case MouthAbove: return at(R, x, zc(x) + m / 2);
      case MouthBelow: return at(R, x, zc(x) - m / 2);
      case RootLine: return at(Rr, x, zc(x));
      case SeamLine: return at(R, thS, x);
      case RingA: return at(R, x, za);
      case RingB: case Stop: return at(R, x, zb);
      case SpiralLine: return at(R + x * (Rr - R), spiralAngle(r.flank, r.n, x), r.n ? zb : za);
      case JointLine: {
        // Across a flank from the mouth to the root; across the crest from
        // the upper side of the mouth straight up the axis.
        const double th = myStretches[r.flank][std::size_t(r.n)].from;
        return r.flank == 2 ? at(R, th, zc(th) + m / 2 + x) : onFlank(r.flank, th, x / Lr);
      }
    }
    return gp_Pnt();
  }
  // Which stretch of a flank (0, 1) or of the crest (2) an angle is in.
  int stretchAt(int which, double th) const {
    const std::vector<Stretch>& all = myStretches[which];
    for (std::size_t i = 0; i + 1 < all.size(); ++i)
      if (th < all[i].to) return int(i);
    return int(all.size()) - 1;
  }
  // How far along a helix an angle is, in the parameter the curves along the
  // thread all share (and the flanks and the crest with them, lengthways).
  double qOf(double th) const { return T * (th - th0) / kTurn; }
  // Whether an angle on the circle the thread starts at (0) or finishes at
  // (1) is where the crest ends, not where the groove does.
  bool crestEndsAt(int end, double th) const { return turned(th - (end ? thUb : thUa)) > 2 * across; }
  // A point of the cylinder in the parameters of its surface, `x` round from
  // the seam the way the thread winds.
  gp_Pnt2d onCylinder(double x, double v) const { return gp_Pnt2d(omega > 0 ? uLo + x : uLo + kTurn - x, v); }

  // One corner for one place, whoever asks. Two corners a hair apart are a
  // sliver of a face in the making: that is left to the old way.
  TopoDS_Vertex corner(const gp_Pnt& P) {
    for (const auto& [where, v] : myCorners) {
      const double d = where.Distance(P);
      if (d < 2e-7) return v;
      if (d < 1e-4) mySliver = true;
    }
    TopoDS_Vertex v;
    BRep_Builder().MakeVertex(v, P, 1e-7);
    myCorners.push_back({P, v});
    return v;
  }
  void known(const TopoDS_Vertex& v) {
    for (const auto& c : myCorners) if (c.second.IsSame(v)) return;
    myCorners.push_back({BRep_Tool::Pnt(v), v});
  }

  // ---- curves -------------------------------------------------------------
  // A curve that winds round the axis while its distance from the axis, its
  // angle and its height all change evenly: a helix, or the spiral a flank
  // leaves on a plane. No spline is one exactly. This is the one polynomial
  // through points of it set closer together towards its ends -- about as
  // near as a polynomial of that degree can be got to it -- and of a degree
  // high enough to lie within a hundredth of a micron of it: well inside the
  // tolerance the edges carry, so that a helix made this way lies on the
  // cylinder as far as the kernel is concerned. One polynomial to a turn, not
  // several, and on purpose: the kernel measures a face (its area, its
  // volume, whether it is sound) piece by piece of its surface, and a flank
  // in a dozen pieces to the turn took ten times as long to check as to make.
  struct Winding {
    double length = 1;             // of its parameter, which starts at 0
    double r0 = 0, r1 = 0, a0 = 0, a1 = 0, z0 = 0, z1 = 0;
  };
  gp_Pnt onWinding(const Winding& c, double q) const {
    const double s = q / c.length;
    return at(c.r0 + (c.r1 - c.r0) * s, c.a0 + (c.a1 - c.a0) * s, c.z0 + (c.z1 - c.z0) * s);
  }
  // How fast it goes there, and how fast that is changing, for the whole of
  // it gone along in one unit.
  void bendOfWinding(const Winding& c, double s, gp_Vec& d1, gp_Vec& d2) const {
    const double r = c.r0 + (c.r1 - c.r0) * s, a = c.a0 + (c.a1 - c.a0) * s;
    const double dr = c.r1 - c.r0, da = c.a1 - c.a0, dz = c.z1 - c.z0;
    const gp_Vec out = X * std::cos(a) + Y * std::sin(a), round = Y * std::cos(a) - X * std::sin(a);
    d1 = out * dr + round * (r * da) + D * dz;
    d2 = round * (2 * dr * da) - out * (r * da * da);
  }
  // The degree that gets within that of an arc of this angle and radius.
  static int degreeFor(double angle, double r) {
    for (int n = 9; n < 21; n += 2) {
      double off = 4 * r / std::pow(2.0, n);
      for (int k = 1; k <= n + 1; ++k) off *= std::fabs(angle) / 2 / k;
      if (off < 1e-8) return n;
    }
    return 21;
  }
  // Its poles: what a polynomial in Bernstein's form has to have for poles to
  // pass through those points. `held` poles at each end are not found that
  // way but given: one, the end itself; three, the end and the two after it,
  // which are what give the polynomial the curve's own direction and bend
  // there. (For each pole given beyond the first, the point next to that end
  // is not passed through: it has moved into the end, as it were.) Two such
  // polynomials laid end to end, the second going on with the curve where
  // the first stops, meet with nothing to show for it: the same direction
  // and the same bend on both sides.
  std::vector<gp_Pnt> polesOf(const Winding& c, int n, int held) const {
    const int count = n + 1, found = count - 2 * held, wide = found + 3;
    std::vector<gp_Pnt> poles(static_cast<std::size_t>(count));
    poles.front() = onWinding(c, 0);
    poles.back() = onWinding(c, c.length);
    if (held == 3) {
      gp_Vec d1, d2;
      bendOfWinding(c, 0, d1, d2);
      poles[1] = poles[0].Translated(d1 / n);
      poles[2] = gp_Pnt(poles[1].XYZ() * 2 - poles[0].XYZ() + d2.XYZ() / (n * (n - 1.0)));
      bendOfWinding(c, 1, d1, d2);
      const std::size_t last = std::size_t(n);
      poles[last - 1] = poles[last].Translated(-d1 / n);
      poles[last - 2] = gp_Pnt(poles[last - 1].XYZ() * 2 - poles[last].XYZ() + d2.XYZ() / (n * (n - 1.0)));
    }
    if (found < 1) throw Standard_Failure("thread: no curve");
    std::vector<double> rows(std::size_t(found * wide), 0.0), share(static_cast<std::size_t>(count));
    auto el = [&](int row, int col) -> double& { return rows[std::size_t(row * wide + col)]; };
    for (int i = 0; i < found; ++i) {
      const double s = (1 - std::cos(M_PI * (i + held) / n)) / 2;
      // How much of each pole there is in the polynomial at s.
      std::fill(share.begin(), share.end(), 0.0);
      share[0] = 1;
      for (int d = 1; d <= n; ++d) {
        for (int j = d; j >= 1; --j) share[std::size_t(j)] = (1 - s) * share[std::size_t(j)] + s * share[std::size_t(j - 1)];
        share[0] *= 1 - s;
      }
      gp_XYZ P = onWinding(c, s * c.length).XYZ();
      for (int j = 0; j < count; ++j) {
        if (j >= held && j < count - held) el(i, j - held) = share[std::size_t(j)];
        else P -= poles[std::size_t(j)].XYZ() * share[std::size_t(j)];
      }
      el(i, found) = P.X(); el(i, found + 1) = P.Y(); el(i, found + 2) = P.Z();
    }
    for (int col = 0; col < found; ++col) {
      int best = col;
      for (int row = col + 1; row < found; ++row)
        if (std::fabs(el(row, col)) > std::fabs(el(best, col))) best = row;
      if (std::fabs(el(best, col)) < 1e-14) throw Standard_Failure("thread: no curve");
      if (best != col)
        for (int k = 0; k < wide; ++k) std::swap(el(best, k), el(col, k));
      for (int row = col + 1; row < found; ++row) {
        const double by = el(row, col) / el(col, col);
        for (int k = col; k < wide; ++k) el(row, k) -= by * el(col, k);
      }
    }
    for (int row = found - 1; row >= 0; --row) {
      double v[3];
      for (int k = 0; k < 3; ++k) {
        v[k] = el(row, found + k);
        for (int col = row + 1; col < found; ++col) v[k] -= el(row, col) * poles[std::size_t(col + held)].Coord(k + 1);
        v[k] /= el(row, row);
      }
      poles[std::size_t(row + held)].SetCoord(v[0], v[1], v[2]);
    }
    return poles;
  }
  Handle(Geom_BSplineCurve) curveOf(const Winding& c, int n) const {
    const std::vector<gp_Pnt> through = polesOf(c, n, 1);
    TColgp_Array1OfPnt poles(1, n + 1);
    for (int i = 0; i <= n; ++i) poles.SetValue(i + 1, through[std::size_t(i)]);
    TColStd_Array1OfReal knots(1, 2);
    TColStd_Array1OfInteger mults(1, 2);
    knots.SetValue(1, 0); knots.SetValue(2, c.length);
    mults.SetValue(1, n + 1); mults.SetValue(2, n + 1);
    Handle(Geom_BSplineCurve) made = new Geom_BSplineCurve(poles, knots, mults, n);
    // Taken on trust nowhere: between the points it was put through, it is
    // where the curve is, or there is no thread made this way.
    for (int i = 0; i < 2 * n; ++i) {
      const double q = c.length * (i + 0.5) / (2 * n);
      if (made->Value(q).Distance(onWinding(c, q)) > 3e-8) throw Standard_Failure("thread: curve off");
    }
    return made;
  }
  // ---- the helices, and the faces that lie along them ------------------------
  // One turn of a mouth or of the root, from where the curves' parameter
  // starts. Every other turn is this one moved along the axis.
  Winding turnAlong(Line l) const {
    Winding c;
    c.length = T;
    c.r0 = c.r1 = l == RootLine ? Rr : R;
    c.a0 = th0; c.a1 = th0 + kTurn;
    c.z0 = zc(th0) + (l == MouthAbove ? m / 2 : l == MouthBelow ? -m / 2 : 0);
    c.z1 = c.z0 + p;
    return c;
  }
  // The poles of a whole helix: one curve from end to end, a polynomial to
  // the turn, going from each turn into the next with its direction and its
  // bend unbroken. The turns are the first one moved along the axis, and the
  // first is made (polesOf, three poles held at each end) to set off with
  // the helix's own direction and bend and to arrive with them. Laid end to
  // end as they are, two turns would share the pole they meet at and no
  // more, and the kernel would take the meeting for a possible crease: a
  // line across the flank, there to be drawn and to be tripped over by
  // whatever is done to the face later. A curve that cannot crease there has
  // two poles fewer at each meeting. The meeting point and the pole on
  // either side of it go, and one pole stands in for the three: as far
  // beyond the last but one of the turn before as that is beyond the one
  // before it. (Which is also as far short of the second of the turn after
  // as that is short of the third -- that is what the same direction and
  // bend on both sides comes to. So it is the same curve, written down with
  // fewer poles: nothing is smoothed, and no tolerance comes into it.)
  // (`from` and `to`: which of the turns. Any run of them is the same curve
  // there as the whole is, pole for pole within each turn, so that a face
  // made on some of the turns lies on the edges made on all of them.)
  std::vector<gp_Pnt> wound(Line l, int n, int from, int to) const {
    const std::vector<gp_Pnt> one = polesOf(turnAlong(l), n, 3);
    const std::size_t last = std::size_t(n);
    const gp_Pnt meeting(one[last - 1].XYZ() * 2 - one[last - 2].XYZ());
    std::vector<gp_Pnt> all;
    all.push_back(one[0].Translated(D * (p * from)));
    all.push_back(one[1].Translated(D * (p * from)));
    for (int k = from; k < to; ++k) {
      const gp_Vec up = D * (p * k);
      for (std::size_t i = 2; i + 2 <= last; ++i) all.push_back(one[i].Translated(up));
      if (k + 1 < to) all.push_back(meeting.Translated(up));
    }
    const gp_Vec up = D * (p * (to - 1));
    all.push_back(one[last - 1].Translated(up));
    all.push_back(one[last].Translated(up));
    return all;
  }
  // Where the turns meet in the curves' parameter, and how many times over
  // each meeting is counted: twice fewer than would let the curve crease.
  void turnsOf(TColStd_Array1OfReal& knots, TColStd_Array1OfInteger& times, int from, int to) const {
    for (int k = from; k <= to; ++k) {
      knots.SetValue(k - from + 1, T * k);
      times.SetValue(k - from + 1, k == from || k == to ? myDegree + 1 : myDegree - 2);
    }
  }
  Handle(Geom_BSplineCurve) helixThrough(const std::vector<gp_Pnt>& through) const {
    TColgp_Array1OfPnt poles(1, int(through.size()));
    for (std::size_t i = 0; i < through.size(); ++i) poles.SetValue(int(i) + 1, through[i]);
    TColStd_Array1OfReal knots(1, myTurns + 1);
    TColStd_Array1OfInteger times(1, myTurns + 1);
    turnsOf(knots, times, 0, myTurns);
    return new Geom_BSplineCurve(poles, knots, times, myDegree);
  }
  // Taken on trust nowhere: turn by turn it is where the helix is, and the
  // kernel agrees that it does not crease.
  bool onHelix(Line l, const Handle(Geom_BSplineCurve)& made) const {
    if (myTurns > 1 && made->Continuity() < GeomAbs_C2) return false;
    const Winding first = turnAlong(l);
    for (int k = 0; k < myTurns; ++k)
      for (int i = 0; i < 2 * myDegree; ++i) {
        const double q = T * (k + (i + 0.5) / (2 * myDegree));
        if (made->Value(q).Distance(onWinding(first, q)) > 3e-8) return false;
      }
    return true;
  }
  // The three helices. The degree is the one that should do; if the curves
  // it gives are not near enough, the next one up.
  bool wind() {
    for (int n = degreeFor(kTurn, std::max(R, Rr));; n += 2) {
      myDegree = n;
      const std::vector<gp_Pnt> above = wound(MouthAbove, n, 0, myTurns), root = wound(RootLine, n, 0, myTurns);
      myHelix[MouthAbove] = helixThrough(above);
      myHelix[RootLine] = helixThrough(root);
      if (onHelix(MouthAbove, myHelix[MouthAbove]) && onHelix(RootLine, myHelix[RootLine])) {
        // The lower side of the mouth is the upper side set down by the
        // mouth's width: pole for pole, so that the two are one curve in two
        // places.
        std::vector<gp_Pnt> below = above;
        for (gp_Pnt& P : below) P.Translate(D * -m);
        myHelix[MouthBelow] = helixThrough(below);
        return onHelix(MouthBelow, myHelix[MouthBelow]);
      }
      if (n >= 23) return false;
    }
  }
  // The surface of a stretch of a flank (0, 1) or of the crest (2): straight
  // across from one curve along the thread to another, over the turns of
  // them the stretch lies in and a little to spare (so that no face has a
  // corner on the very end of its surface). Counted along as the curves are,
  // from where they all start: the surfaces of two stretches of one face are
  // the same surface where they overlap, each going on where the other is cut
  // off.
  //   - a flank: from its side of the mouth to the root;
  //   - the crest: from the upper side of the mouth straight up the axis to
  //     the lower side of the mouth one turn on -- which is the upper side
  //     again, higher by what the groove leaves of the pitch. A straight
  //     line between two points of a cylinder, one above the other, lies on
  //     the cylinder; so this does, as nearly as the helix it is made from.
  const Handle(Geom_BSplineSurface)& surfaceOf(int which, int stretch) {
    Stretch& s = myStretches[which][std::size_t(stretch)];
    if (!s.surface.IsNull()) return s.surface;
    const int from = std::max(0, int(std::floor((s.from - 0.1 - th0) / kTurn)));
    const int to = std::min(myTurns, int(std::ceil((s.to + 0.1 - th0) / kTurn)));
    std::vector<gp_Pnt> one = wound(MouthAbove, myDegree, from, to), other;
    if (which == 2) {
      other = one;
      for (gp_Pnt& P : other) P.Translate(D * W);
    } else {
      other = wound(RootLine, myDegree, from, to);
      if (which == 1)
        for (gp_Pnt& P : one) P.Translate(D * -m);
    }
    const int count = int(one.size());
    TColgp_Array2OfPnt poles(1, count, 1, 2);
    for (int i = 0; i < count; ++i) {
      poles.SetValue(i + 1, 1, one[std::size_t(i)]);
      poles.SetValue(i + 1, 2, other[std::size_t(i)]);
    }
    TColStd_Array1OfReal turns(1, to - from + 1), over(1, 2);
    TColStd_Array1OfInteger turnTimes(1, to - from + 1), overTimes(1, 2);
    turnsOf(turns, turnTimes, from, to);
    over.SetValue(1, 0); over.SetValue(2, which == 2 ? W : Lr);
    overTimes.SetValue(1, 2); overTimes.SetValue(2, 2);
    s.surface = new Geom_BSplineSurface(poles, turns, over, turnTimes, overTimes, myDegree, 1);
    return s.surface;
  }
  Handle(Geom_Curve) spiralOf(int f, int end) {
    Handle(Geom_Curve)& made = mySpirals[{f, end}];
    if (made.IsNull()) {
      Winding c;
      c.length = Q;
      c.r0 = R; c.r1 = Rr;
      c.a0 = spiralAngle(f, end, 0); c.a1 = spiralAngle(f, end, 1);
      c.z0 = c.z1 = end ? zb : za;
      made = curveOf(c, degreeFor(across, std::max(R, Rr)));
    }
    return made;
  }

  // ---- what the face is ---------------------------------------------------
  bool measure() {
    if (!myFace.Location().IsIdentity()) return false;
    mySurf = BRep_Tool::Surface(myFace, myLoc);
    if (mySurf.IsNull() || !myLoc.IsIdentity()) return false;
    BRepAdaptor_Surface su(myFace);
    if (su.GetType() != GeomAbs_Cylinder) return false;
    myCyl = su.Cylinder();
    R = myCyl.Radius();
    O = myCyl.Location();
    D = gp_Vec(myCyl.Axis().Direction());
    // Its extent along the axis, and how much of that is threaded: as the
    // old way has them.
    double t0 = 1e300;
    t1 = -1e300;
    for (TopExp_Explorer v(myFace, TopAbs_VERTEX); v.More(); v.Next()) {
      const double t = along(BRep_Tool::Pnt(TopoDS::Vertex(v.Current())));
      t0 = std::min(t0, t); t1 = std::max(t1, t);
    }
    if (t0 > t1) return false;
    za = t0;
    len = myLength > Precision::Confusion() ? std::min(myLength, t1 - t0) : t1 - t0;
    if (len < p) return false;
    zb = za + len;
    myFull = t1 - zb < 1e-7;
    if (myFull) zb = t1;
    else if (t1 - zb < 1e-3) return false;        // a ring of plain cylinder too thin to be worth a face
    len = zb - za;
    {
      const double vm = (su.FirstVParameter() + su.LastVParameter()) / 2;
      const gp_Pnt onFace = su.Value(su.FirstUParameter(), vm);
      gp_Vec radial(O, onFace);
      radial -= D * radial.Dot(D);
      gp_Pnt pu;
      gp_Vec du, dv;
      su.D1(su.FirstUParameter(), vm, pu, du, dv);
      gp_Vec nrm = du.Crossed(dv);
      if (myFace.Orientation() == TopAbs_REVERSED) nrm.Reverse();
      internal = nrm.Dot(radial) < 0;
    }
    h = 0.866025 * p * 0.625;
    m = 0.9 * p * h / (h + 0.2 * p);
    Rr = internal ? R + h : R - h;
    if (!internal && Rr < 0.25 * R) return false;   // a groove most of the way to the axis
    // The triangles: corners near enough together along the helix that a
    // straight line from one to the next is within a few microns of it --
    // and within a six-hundredth of the groove's depth, or the little wall
    // at the end of a groove, which the mesher makes to these corners, is
    // out in its area by more than a part in a thousand -- and never so few
    // to the turn that the thread looks cut with a file. (The fifth more: a
    // corner of a face can put two a little further apart, and a flank
    // twists a little between them.)
    myPerTurn = std::max(80, int(std::ceil(M_PI / std::acos(std::max(-1.0, 1 - std::min(0.0025, h / 600) / std::max(R, Rr))))));
    myFine = 1.2 * std::max(R, Rr) * (1 - std::cos(M_PI / myPerTurn));
    // The frame the groove's helix is laid out in (see helix()).
    const gp_Ax2 hax(O.Translated(D * (za - p / 2)), gp_Dir(D));
    X = gp_Vec(hax.XDirection());
    Y = gp_Vec(hax.YDirection()) * myHand;
    T = kTurn * std::hypot(1.0, p / kTurn);
    Lr = std::hypot(h, m / 2);
    across = M_PI * m / p;
    Q = std::hypot(T / kTurn * across, Lr);
    thUa = M_PI * (1 - m / p); thLa = M_PI * (1 + m / p);
    thUb = thUa + kTurn * len / p; thLb = thLa + kTurn * len / p;

    // One face going right round, between two circles, closed by a seam.
    const TopoDS_Face flat = TopoDS::Face(myFace.Oriented(TopAbs_FORWARD));
    TopoDS_Wire wire;
    int wires = 0;
    for (TopoDS_Iterator it(flat); it.More(); it.Next()) {
      if (it.Value().ShapeType() != TopAbs_WIRE) return false;
      wire = TopoDS::Wire(it.Value());
      ++wires;
    }
    if (wires != 1) return false;
    std::vector<TopoDS_Edge> round;
    for (BRepTools_WireExplorer x(wire, flat); x.More(); x.Next()) round.push_back(x.Current());
    std::size_t count = 0, seamAt = 0, seams = 0;
    for (TopoDS_Iterator it(wire); it.More(); it.Next()) ++count;
    if (round.size() != count || count < 4) return false;
    for (std::size_t i = 0; i < round.size(); ++i)
      if (BRep_Tool::IsClosed(round[i], flat)) { if (!seams++) seamAt = i; }
    if (seams != 2) return false;
    std::rotate(round.begin(), round.begin() + std::ptrdiff_t(seamAt), round.end());
    const TopoDS_Edge seam = TopoDS::Edge(round[0].Oriented(TopAbs_FORWARD));
    {
      BRepAdaptor_Curve sc(seam);
      if (sc.GetType() != GeomAbs_Line || std::fabs(std::fabs(gp_Vec(sc.Line().Direction()).Dot(D)) - 1) > 1e-12) return false;
      mySeam.e = seam;
      mySeam.f = sc.FirstParameter(); mySeam.l = sc.LastParameter();
      const double vf = along(sc.Value(mySeam.f)), vl = along(sc.Value(mySeam.l));
      mySeam.along = vl > vf;
      if (std::fabs(std::min(vf, vl) - za) > 1e-7 || std::fabs(std::max(vf, vl) - t1) > 1e-7) return false;
      TopExp::Vertices(seam, mySeam.first, mySeam.last);
      if (mySeam.first.IsNull() || mySeam.last.IsNull()) return false;
    }
    // Where the seam is in the parameters of the surface: the face lies from
    // there one turn on. Going round a face its inside is on the left, so
    // the seam is gone down at the low side.
    {
      double us[2] = {0, 0};
      TopAbs_Orientation ways[2] = {TopAbs_FORWARD, TopAbs_FORWARD};
      int k = 0;
      for (const TopoDS_Edge& e : round) {
        if (!e.IsSame(seam)) continue;
        if (k == 2) return false;
        double f = 0, l = 0;
        const Handle(Geom2d_Curve) c = BRep_Tool::CurveOnSurface(e, flat, f, l);
        if (c.IsNull()) return false;
        const gp_Pnt2d a = c->Value(f), b = c->Value(l);
        if (std::fabs(a.X() - b.X()) > 1e-9) return false;
        us[k] = a.X(); ways[k] = e.Orientation();
        ++k;
      }
      if (k != 2 || ways[0] == ways[1] || std::fabs(std::fabs(us[0] - us[1]) - kTurn) > 1e-9) return false;
      uLo = std::min(us[0], us[1]);
      const TopAbs_Orientation low = us[0] < us[1] ? ways[0] : ways[1];
      if ((low == TopAbs_FORWARD) == mySeam.along) return false;
    }
    {
      double u0 = 0, u1 = 0, v = 0;
      ElSLib::Parameters(myCyl, at(R, 0, za), u0, v);
      ElSLib::Parameters(myCyl, at(R, 0.5, za), u1, v);
      double d = u1 - u0;
      if (d > M_PI) d -= kTurn;
      if (d < -M_PI) d += kTurn;
      omega = d > 0 ? 1 : -1;
      thS = turned(omega * (uLo - u0));
    }
    // The curves along the thread start a little before the lowest angle
    // anything reaches -- where the crest's upper edge leaves the plane the
    // thread starts at -- and run a whole number of turns, to a little past
    // the highest, where the lower side of the mouth meets the plane the
    // thread finishes at. (A little: so that no face has a corner on the
    // very end of its surface.)
    W = p - m;
    th0 = thLa - kTurn - 0.1;
    myTurns = int(std::ceil((thLb + 0.1 - th0) / kTurn));
    // The two circles.
    for (const TopoDS_Edge& e : round) {
      if (e.IsSame(seam)) continue;
      if (BRep_Tool::Degenerated(e)) return false;
      BRepAdaptor_Curve c(e);
      if (c.GetType() != GeomAbs_Circle) return false;
      const gp_Circ circ = c.Circle();
      const gp_Vec axis(circ.Axis().Direction());
      gp_Vec off(O, circ.Location());
      const double v = off.Dot(D);
      off -= D * v;
      if (std::fabs(circ.Radius() - R) > 1e-7 || std::fabs(std::fabs(axis.Dot(D)) - 1) > 1e-12 || off.Magnitude() > 1e-7) return false;
      const int end = std::fabs(v - za) < 1e-7 ? 0 : std::fabs(v - t1) < 1e-7 ? 1 : -1;
      if (end < 0) return false;
      Old o;
      o.e = TopoDS::Edge(e.Oriented(TopAbs_FORWARD));
      o.f = c.FirstParameter(); o.l = c.LastParameter();
      o.span = o.l - o.f;
      o.along = axis.Dot(X.Crossed(Y)) > 0;
      o.from = turned(angleOf(c.Value(o.along ? o.f : o.l)));
      TopExp::Vertices(o.e, o.first, o.last);
      if (o.first.IsNull() || o.last.IsNull()) return false;
      myRing[end].push_back(o);
      if (end == 1) myFarRound.push_back(e);
    }
    for (int end = 0; end < 2; ++end) {
      double all = 0;
      for (const Old& o : myRing[end]) all += o.span;
      if (myRing[end].empty() || std::fabs(all - kTurn) > 1e-7) return false;
    }
    // The corners the body has there already.
    for (int end = 0; end < 2; ++end) {
      if (end && !myFull) break;
      Rail& ring = rail(end ? RingB : RingA);
      for (const Old& o : myRing[end]) {
        ring.marks.push_back({o.from, o.along ? o.first : o.last});
        ring.marks.push_back({turned(o.from + o.span), o.along ? o.last : o.first});
        known(o.first);
        known(o.last);
      }
    }
    {
      Rail& line = rail(SeamLine);
      line.marks.push_back({za, mySeam.along ? mySeam.first : mySeam.last});
      line.marks.push_back({t1, mySeam.along ? mySeam.last : mySeam.first});
      known(mySeam.first);
      known(mySeam.last);
    }
    TopExp::MapShapesAndAncestors(myWhole, TopAbs_EDGE, TopAbs_FACE, myFacesOf);
    for (TopExp_Explorer s(myWhole, TopAbs_SOLID); s.More() && mySolid.IsNull(); s.Next())
      for (TopExp_Explorer f(s.Current(), TopAbs_FACE); f.More(); f.Next())
        if (f.Current().IsSame(myFace)) { mySolid = s.Current(); break; }
    if (mySolid.IsNull()) return false;
    myWithin.Load(mySolid);
    return true;
  }

  // What lies just past the plane the groove stops at, where the groove
  // meets it: +1 the body everywhere, -1 nothing anywhere, 0 neither.
  // (Asked of myWithin, which is got ready once for all the asking that is
  // done: on a body that has a long thread already, getting ready is what
  // takes the time.)
  int beyond(double z, double way) {
    int in = 0, out = 0;
    for (int i = 0; i < 6; ++i)
      for (double deep : {0.2, 0.8}) {
        myWithin.Perform(at(R + deep * (Rr - R), kTurn * (i + 0.5) / 6, z + way * 1e-3 * p), 1e-7);
        if (myWithin.State() == TopAbs_IN) ++in;
        else if (myWithin.State() == TopAbs_OUT) ++out;
      }
    return in == 12 ? 1 : out == 12 ? -1 : 0;
  }

  // The two ends. Where there is body beyond the plane the groove stops at
  // -- a head, a chamfer, the floor of a blind hole, the rest of the shank --
  // the groove leaves a small flat wall. Where there is none the groove runs
  // out through a flat end face, and that face is given the outline it
  // leaves. Anything else (a groove running out through a cone, say) is not
  // made here.
  bool ends() {
    for (int end = 0; end < 2; ++end) {
      myOpen[end] = false;
      const int past = beyond(end ? zb : za, end ? 1 : -1);
      if (past == 0) return false;
      if (past > 0) continue;
      if (end && !myFull) return false;
      TopoDS_Face flat;
      for (const Old& o : myRing[end]) {
        const int found = myFacesOf.FindIndex(o.e);
        if (!found || myFacesOf(found).Extent() != 2) return false;
        for (TopTools_ListOfShape::Iterator it(myFacesOf(found)); it.More(); it.Next()) {
          if (it.Value().IsSame(myFace)) continue;
          if (flat.IsNull()) flat = TopoDS::Face(it.Value());
          else if (!flat.IsSame(it.Value())) return false;
        }
      }
      if (flat.IsNull()) return false;
      BRepAdaptor_Surface fs(flat);
      if (fs.GetType() != GeomAbs_Plane) return false;
      const gp_Pln pl = fs.Plane();
      if (std::fabs(std::fabs(gp_Vec(pl.Axis().Direction()).Dot(D)) - 1) > 1e-12 || pl.Distance(at(0, 0, end ? zb : za)) > 1e-7) return false;
      myOpen[end] = true;
      myFlat[end] = flat;
    }
    return true;
  }

  // A ring about the axis.
  TopoDS_Shape ringOf(double r1, double r2, double z1, double z2) const {
    BRepBuilderAPI_MakePolygon outline(at(r1, 0, z1), at(r2, 0, z1), at(r2, 0, z2), at(r1, 0, z2), Standard_True);
    BRepBuilderAPI_MakeFace flat(outline.Wire(), Standard_True);
    BRepPrimAPI_MakeRevol round(flat.Face(), gp_Ax1(O, gp_Dir(D)));
    return round.Shape();
  }

  // That the groove has the body to itself. The faces are made on the
  // understanding that under the cylinder, as deep as the groove goes, there
  // is nothing but material, and that over it, as far as the old groove's
  // mouth stood out, there is nothing at all: a tube with a wall thinner
  // than the thread is deep, a cross hole that stops short of the surface,
  // another body in the way -- the booleans make of those whatever they
  // make, and so they are left to them.
  bool clear() {
    const double gap = 1e-3 * p, more = 0.01 * p, way = internal ? 1 : -1;
    struct Ring { double r0, r1, z0, z1; TopoDS_Shape skin; gp_Pnt mid; };
    Ring rings[2] = {{std::min(R + way * gap, Rr + way * more), std::max(R + way * gap, Rr + way * more), za, zb, {}, {}},
                     {std::min(R - way * gap, R - way * (0.2 * p + more)), std::max(R - way * gap, R - way * (0.2 * p + more)), za + gap, zb - gap, {}, {}}};
    if (rings[0].r0 < 1e-6 || rings[1].r0 < 1e-6) return false;
    double rmin = 1e300, rmax = 0;
    for (Ring& g : rings) {
      const TopoDS_Shape solid = ringOf(g.r0, g.r1, g.z0, g.z1);
      TopExp_Explorer sh(solid, TopAbs_SHELL);
      if (!sh.More()) return false;
      g.skin = sh.Current();
      g.mid = at((g.r0 + g.r1) / 2, 0, (g.z0 + g.z1) / 2);
      rmin = std::min(rmin, g.r0); rmax = std::max(rmax, g.r1);
    }
    // The ring under the face is in this body and in no other; the ring over
    // it is in none.
    for (TopExp_Explorer s(myWhole, TopAbs_SOLID); s.More(); s.Next()) {
      const bool mine = s.Current().IsSame(mySolid);
      BRepClass3d_SolidClassifier other;
      if (!mine) other.Load(s.Current());
      BRepClass3d_SolidClassifier& where = mine ? myWithin : other;
      where.Perform(rings[0].mid, 1e-7);
      if (where.State() != (mine ? TopAbs_IN : TopAbs_OUT)) return false;
      where.Perform(rings[1].mid, 1e-7);
      if (where.State() != TopAbs_OUT) return false;
    }
    auto within = [&](const Ring& g, const gp_Pnt& P) {
      gp_Vec off(O, P);
      const double z = off.Dot(D);
      off -= D * z;
      const double r = off.Magnitude();
      return r > g.r0 && r < g.r1 && z > g.z0 && z < g.z1;
    };
    auto touches = [&](const TopoDS_Shape& s) {
      TopExp_Explorer v(s, TopAbs_VERTEX);
      for (const Ring& g : rings) {
        if (v.More() && within(g, BRep_Tool::Pnt(TopoDS::Vertex(v.Current())))) return true;
        BRepExtrema_DistShapeShape apart(s, g.skin);
        if (!apart.IsDone() || apart.Value() < 1e-7) return true;
      }
      return false;
    };
    for (TopExp_Explorer f(myWhole, TopAbs_FACE); f.More(); f.Next()) {
      const TopoDS_Shape& face = f.Current();
      if (face.IsSame(myFace)) continue;
      // A flat end the groove runs out through lies against the ring by
      // rights. What must keep clear is the rest of its outline.
      bool flatEnd = false;
      for (int end = 0; end < 2; ++end) flatEnd = flatEnd || (myOpen[end] && face.IsSame(myFlat[end]));
      if (flatEnd) {
        for (TopExp_Explorer e(face, TopAbs_EDGE); e.More(); e.Next()) {
          bool ofRing = false;
          for (int end = 0; end < 2 && !ofRing; ++end)
            for (const Old& o : myRing[end]) if (o.e.IsSame(e.Current())) { ofRing = true; break; }
          if (!ofRing && touches(e.Current())) return false;
        }
        continue;
      }
      // Most faces are nowhere near: off one end, or well out from the axis.
      Bnd_Box box;
      BRepBndLib::Add(face, box);
      if (box.IsVoid()) continue;
      if (!box.IsOpen()) {
        Standard_Real x0, y0, z0, x1, y1, z1;
        box.Get(x0, y0, z0, x1, y1, z1);
        double lo = 1e300, hi = -1e300;
        for (int i = 0; i < 8; ++i) {
          const double t = along(gp_Pnt(i & 1 ? x1 : x0, i & 2 ? y1 : y0, i & 4 ? z1 : z0));
          lo = std::min(lo, t); hi = std::max(hi, t);
        }
        if (hi < za - 1e-6 || lo > zb + 1e-6) continue;
        const gp_Pnt mid((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2);
        gp_Vec off(O, mid);
        off -= D * off.Dot(D);
        const double reach = gp_Pnt(x0, y0, z0).Distance(gp_Pnt(x1, y1, z1)) / 2;
        if (off.Magnitude() - reach > rmax + 1e-6 || off.Magnitude() + reach < rmin - 1e-6) continue;
      }
      if (touches(face)) return false;
    }
    return true;
  }

  // ---- the faces, as outlines ---------------------------------------------
  static bool goRound(std::vector<Side>& sides) {
    for (std::size_t i = 0; i + 1 < sides.size(); ++i) {
      std::size_t found = sides.size();
      for (std::size_t j = i + 1; j < sides.size() && found == sides.size(); ++j) {
        if (sides[j].from.Distance(sides[i].to) < 1e-8) found = j;
        else if (sides[j].to.Distance(sides[i].to) < 1e-8) {
          std::swap(sides[j].a, sides[j].b);
          std::swap(sides[j].from, sides[j].to);
          found = j;
        }
      }
      if (found == sides.size()) return false;
      std::swap(sides[i + 1], sides[found]);
    }
    return sides.size() > 2 && sides.back().to.Distance(sides.front().from) < 1e-8;
  }
  // Round a face with its inside on the left, as the kernel wants a wire.
  static void insideOnLeft(std::vector<Side>& sides) {
    double area = 0;
    for (const Side& s : sides) area += s.from.X() * s.to.Y() - s.to.X() * s.from.Y();
    if (area >= 0) return;
    std::reverse(sides.begin(), sides.end());
    for (Side& s : sides) {
      std::swap(s.a, s.b);
      std::swap(s.from, s.to);
    }
  }

  bool plan() {
    // The crest. In its own parameters -- along the helix, and up the axis
    // from the upper side of the mouth -- it is a parallelogram: the two
    // sides of the mouth for its long sides (the lower side of the mouth a
    // turn further on than the upper, so the same turn of the crest has both)
    // and, slanting across each end, the arc of the circle there that the
    // groove does not take.
    // A thread of more turns than the kernel can be trusted with in one face
    // has each of them in equal stretches, cut straight across (see the top).
    // Its top is counted the way its bottom is: the lower side of the mouth
    // is a turn further on.
    const int stretches = std::max(1, int(std::ceil(len / p / kTurnsToAFace - 1e-9)));
    const double topFrom = thLa - kTurn, topTo = thLb - kTurn;
    auto on = [&](double th, double v) { return gp_Pnt2d(qOf(th), v); };
    auto divided = [&](int which, double lo, double hi) {
      for (int i = 0; i < stretches; ++i) {
        Stretch s;
        s.from = lo + (hi - lo) * i / stretches;
        s.to = lo + (hi - lo) * (i + 1) / stretches;
        myStretches[which].push_back(s);
      }
    };
    divided(2, topFrom, thUb);
    for (int i = 0; i < stretches; ++i) {
      const Stretch& s = myStretches[2][std::size_t(i)];
      const bool first = i == 0, last = i + 1 == stretches;
      // A cut has to cross the crest from one side of the mouth to the
      // other, clear of the slant at either end of it.
      if ((!first && s.from < thUa + 1e-3) || (!last && s.to > topTo - 1e-3)) return false;
      Patch crest;
      crest.what = Crest;
      crest.stretch = i;
      const double bottomFrom = first ? thUa : s.from, bottomTo = s.to, upFrom = s.from, upTo = last ? topTo : s.to;
      crest.sides.push_back({&rail(MouthAbove), bottomFrom, bottomTo, on(bottomFrom, 0), on(bottomTo, 0)});
      if (last) crest.sides.push_back({&rail(myFull ? RingB : Stop), thUb, topTo, on(thUb, 0), on(topTo, W)});
      else crest.sides.push_back({&rail(JointLine, 2, i + 1), 0, W, on(s.to, 0), on(s.to, W)});
      crest.sides.push_back({&rail(MouthBelow), upTo + kTurn, upFrom + kTurn, on(upTo, W), on(upFrom, W)});
      if (first) crest.sides.push_back({&rail(RingA), topFrom, thUa, on(topFrom, W), on(thUa, 0)});
      else crest.sides.push_back({&rail(JointLine, 2, i), W, 0, on(s.from, W), on(s.from, 0)});
      insideOnLeft(crest.sides);
      myPatches.push_back(crest);
    }
    // The plain stretch beyond a thread that stops short: the cylinder's own
    // face from the circle the thread stops at to the far end, closed by
    // what is left of the seam.
    if (!myFull) {
      Rail& seam = rail(SeamLine);
      Patch rest;
      rest.what = Rest;
      rest.sides.push_back({&seam, t1, zb, gp_Pnt2d(uLo, t1), gp_Pnt2d(uLo, zb)});
      rest.sides.push_back({&rail(Stop), thS, thS + kTurn, onCylinder(0, zb), onCylinder(kTurn, zb)});
      rest.sides.push_back({&seam, zb, t1, gp_Pnt2d(uLo + kTurn, zb), gp_Pnt2d(uLo + kTurn, t1)});
      rest.sides.push_back({nullptr, 0, 0, gp_Pnt2d(uLo + kTurn, t1), gp_Pnt2d(uLo, t1)});
      if (!goRound(rest.sides)) return false;
      insideOnLeft(rest.sides);
      myPatches.push_back(rest);
    }

    // The flanks. In its own parameters -- along the helix, and across from
    // the mouth to the root -- each is one slanting strip, from the spiral
    // it starts with to the one it finishes with.
    for (int f = 0; f < 2; ++f) {
      const double way = f ? -1 : 1;
      const double starts = spiralAngle(f, 0, 0), finishes = spiralAngle(f, 1, 0);
      const double rootStarts = starts + way * across, rootFinishes = finishes + way * across;
      divided(f, std::min(starts, rootStarts), std::max(finishes, rootFinishes));
      for (int i = 0; i < stretches; ++i) {
        const Stretch& s = myStretches[f][std::size_t(i)];
        const bool first = i == 0, last = i + 1 == stretches;
        if ((!first && s.from < std::max(starts, rootStarts) + 1e-3) || (!last && s.to > std::min(finishes, rootFinishes) - 1e-3)) return false;
        Patch flank;
        flank.what = Flank;
        flank.flank = f;
        flank.stretch = i;
        const double mouthFrom = first ? starts : s.from, mouthTo = last ? finishes : s.to, rootFrom = first ? rootStarts : s.from, rootTo = last ? rootFinishes : s.to;
        flank.sides.push_back({&rail(f ? MouthBelow : MouthAbove), mouthFrom, mouthTo, on(mouthFrom, 0), on(mouthTo, 0)});
        if (last) flank.sides.push_back({&rail(SpiralLine, f, 1), 0, 1, on(finishes, 0), on(rootFinishes, Lr)});
        else flank.sides.push_back({&rail(JointLine, f, i + 1), 0, Lr, on(s.to, 0), on(s.to, Lr)});
        flank.sides.push_back({&rail(RootLine), rootTo, rootFrom, on(rootTo, Lr), on(rootFrom, Lr)});
        if (first) flank.sides.push_back({&rail(SpiralLine, f, 0), 1, 0, on(rootStarts, Lr), on(starts, 0)});
        else flank.sides.push_back({&rail(JointLine, f, i), Lr, 0, on(s.from, Lr), on(s.from, 0)});
        insideOnLeft(flank.sides);
        myPatches.push_back(flank);
      }
    }

    // The walls: the arc of the cylinder's circle the groove takes out, and
    // the two spirals in to the root. Written down here the outline goes the
    // way the thread winds along the arc, which is round the wall's own
    // outward side or against it according to which way the thread winds,
    // whether the root is inside the arc or outside it, and which end it is.
    for (int end = 0; end < 2; ++end) {
      if (myOpen[end]) continue;
      Patch wall;
      wall.what = Wall;
      wall.finish = end;
      wall.sides.push_back({&rail(end ? (myFull ? RingB : Stop) : RingA), end ? thUb : thUa, end ? thLb : thLa, gp_Pnt2d(), gp_Pnt2d()});
      wall.sides.push_back({&rail(SpiralLine, 1, end), 0, 1, gp_Pnt2d(), gp_Pnt2d()});
      wall.sides.push_back({&rail(SpiralLine, 0, end), 1, 0, gp_Pnt2d(), gp_Pnt2d()});
      if (myHand * (internal ? -1 : 1) * (end ? -1 : 1) < 0) {
        std::reverse(wall.sides.begin(), wall.sides.end());
        for (Side& s : wall.sides) std::swap(s.a, s.b);
      }
      myPatches.push_back(wall);
    }

    for (const Patch& pt : myPatches)
      for (const Side& s : pt.sides)
        if (s.rail)
          for (double x : {s.a, s.b}) s.rail->marks.push_back({s.rail->round ? turned(x) : x, TopoDS_Vertex()});
    return true;
  }

  // The marks in order, each with its corner.
  bool settle() {
    for (auto& [key, r] : myRails) {
      std::stable_sort(r.marks.begin(), r.marks.end(), [](const Mark& l, const Mark& o) { return l.at < o.at; });
      std::vector<Mark> kept;
      auto same = [&](Mark& held, const Mark& again, double gap) {
        if (gap * r.speed >= 2e-7) return false;
        if (held.v.IsNull()) held.v = again.v;
        return true;
      };
      for (const Mark& mk : r.marks) {
        if (!kept.empty()) {
          const double gap = mk.at - kept.back().at;
          if (same(kept.back(), mk, gap)) continue;
          if (gap * r.speed < 1e-4) return false;
        }
        kept.push_back(mk);
      }
      if (r.round && kept.size() > 1) {
        const double gap = kept.front().at + kTurn - kept.back().at;
        if (same(kept.front(), kept.back(), gap)) kept.pop_back();
        else if (gap * r.speed < 1e-4) return false;
      }
      r.marks = kept;
      r.edges.assign(r.marks.size(), TopoDS_Edge());
      r.along.assign(r.marks.size(), 1);
      r.params.assign(r.marks.size(), {0.0, 0.0});
      r.nodes.assign(r.marks.size(), {});
      r.drawn.assign(r.marks.size(), 0);
    }
    for (auto& [key, r] : myRails)
      for (Mark& mk : r.marks)
        if (mk.v.IsNull()) mk.v = corner(pointOn(r, mk.at));
    return !mySliver;
  }

  // ---- edges --------------------------------------------------------------
  static void between(TopoDS_Edge& e, const TopoDS_Vertex& v1, double p1, const TopoDS_Vertex& v2, double p2) {
    BRep_Builder bb;
    bb.Add(e, v1.Oriented(TopAbs_FORWARD));
    bb.Add(e, v2.Oriented(TopAbs_REVERSED));
    bb.Range(e, p1, p2);
  }
  // Part of an edge the body has: the same curve, on the same faces, between
  // two new corners.
  static TopoDS_Edge partOf(const TopoDS_Edge& e, const TopoDS_Vertex& v1, double p1, const TopoDS_Vertex& v2, double p2) {
    BRep_Builder bb;
    TopoDS_Edge part = TopoDS::Edge(e.Oriented(TopAbs_FORWARD).EmptyCopied());
    between(part, v1, p1, v2, p2);
    const double tol = BRep_Tool::Tolerance(e);
    bb.UpdateVertex(v1, tol);
    bb.UpdateVertex(v2, tol);
    return part;
  }
  // The line a helix on the cylinder is in the cylinder's own parameters,
  // placed in the turn of them the face lies in.
  Handle(Geom2d_Line) onSurface(double mid, double vAtMid, double thAtZero, double rise) const {
    const double um = uLo + turned(omega * (mid - thS));
    const double step = std::hypot(1.0, rise);
    return new Geom2d_Line(gp_Pnt2d(um - omega * (mid - thAtZero), vAtMid - rise * (mid - thAtZero)), gp_Dir2d(omega / step, rise / step));
  }
  // An arc of the circle the thread starts or finishes at, as an end of the
  // crest: in the crest's own parameters a straight line slanting across it,
  // gone along evenly as the arc is -- from the angle `a` to the angle `b`
  // while the edge's own parameter goes from p1 to p2 (or the other way, for
  // an edge that runs against the angle). The arc is a true arc of the
  // cylinder and the crest only very nearly on the cylinder, so it is looked
  // at: the arc lies on the crest to well within what the edge is allowed,
  // or there is no thread made this way.
  void ontoCrest(const TopoDS_Edge& e, int end, double a, double b, double p1, double p2, bool along) {
    const double z = end ? zb : za, top = end ? thUb : thUa;
    // The angles as the crest counts them: within the last turn up to where
    // its lower edge reaches this plane.
    const double mid = top - turned(top - (a + b) / 2), from = mid - (b - a) / 2, to = mid + (b - a) / 2;
    auto on = [&](double th) { return gp_Pnt2d(qOf(th), z - (zc(th) + m / 2)); };
    TColgp_Array1OfPnt2d poles(1, 2);
    poles.SetValue(1, on(along ? from : to));
    poles.SetValue(2, on(along ? to : from));
    TColStd_Array1OfReal knots(1, 2);
    TColStd_Array1OfInteger times(1, 2);
    knots.SetValue(1, p1); knots.SetValue(2, p2);
    times.SetValue(1, 2); times.SetValue(2, 2);
    const Handle(Geom2d_BSplineCurve) line = new Geom2d_BSplineCurve(poles, knots, times, 1);
    // (The crest's first stretch has the one end of it and its last the other.)
    const Handle(Geom_BSplineSurface) crest = surfaceOf(2, end ? int(myStretches[2].size()) - 1 : 0);
    BRep_Builder bb;
    bb.UpdateEdge(e, line, crest, TopLoc_Location(), 1e-7);
    bb.Range(e, p1, p2);
    double f = 0, l = 0;
    const Handle(Geom_Curve) arc = BRep_Tool::Curve(e, f, l);
    if (arc.IsNull()) { myFailed = true; return; }
    for (int i = 0; i <= 8; ++i) {
      const double t = p1 + (p2 - p1) * i / 8;
      const gp_Pnt2d uv = line->Value(t);
      if (arc->Value(t).Distance(crest->Value(uv.X(), uv.Y())) > 5e-8) myFailed = true;
    }
  }

  void makeEdge(Rail& r, std::size_t i) {
    BRep_Builder bb;
    const Mark& m1 = r.marks[i];
    const Mark& m2 = r.marks[(i + 1) % r.marks.size()];
    const double a = m1.at, b = r.round && m2.at <= m1.at ? m2.at + kTurn : m2.at, mid = (a + b) / 2;
    const TopLoc_Location here;
    TopoDS_Edge e;
    bool along = true;
    switch (r.line) {
      case MouthAbove: case MouthBelow: case RootLine: {
        // One edge on one curve from each corner to the next, however many
        // turns that is: the curve is the long side of both the faces it
        // lies between -- the stretch of each that this part of it is in --
        // so on each it is a straight line along one side of the surface.
        bb.MakeEdge(e, myHelix[r.line], 1e-7);
        if (r.line == RootLine) {
          for (int f = 0; f < 2; ++f)
            bb.UpdateEdge(e, new Geom2d_Line(gp_Pnt2d(0, Lr), gp_Dir2d(1, 0)), surfaceOf(f, stretchAt(f, mid)), here, 1e-7);
        } else {
          const int f = r.line == MouthBelow;
          bb.UpdateEdge(e, new Geom2d_Line(gp_Pnt2d(0, 0), gp_Dir2d(1, 0)), surfaceOf(f, stretchAt(f, mid)), here, 1e-7);
          // On the crest the upper side of the mouth is the bottom, and the
          // lower side of the mouth the top a turn back.
          bb.UpdateEdge(e, new Geom2d_Line(f ? gp_Pnt2d(-T, W) : gp_Pnt2d(0, 0), gp_Dir2d(1, 0)), surfaceOf(2, stretchAt(2, f ? mid - kTurn : mid)), here, 1e-7);
        }
        between(e, m1.v, qOf(a), m2.v, qOf(b));
        r.params[i] = {qOf(a), qOf(b)};
        break;
      }
      case SpiralLine: {
        bb.MakeEdge(e, spiralOf(r.flank, r.n), 1e-7);
        bb.UpdateEdge(e, new Geom2d_Line(gp_Pnt2d(qOf(spiralAngle(r.flank, r.n, 0)), 0), gp_Dir2d((r.flank ? -1 : 1) * T / kTurn * across / Q, Lr / Q)),
                      surfaceOf(r.flank, r.n ? int(myStretches[r.flank].size()) - 1 : 0), here, 1e-7);
        between(e, m1.v, a * Q, m2.v, b * Q);
        r.params[i] = {a * Q, b * Q};
        break;
      }
      case JointLine: {
        // Straight across the face, and so a straight line: on the surface of
        // the stretch either side of it, the line across at that place.
        const double th = myStretches[r.flank][std::size_t(r.n)].from;
        const gp_Pnt from = pointOn(r, 0);
        bb.MakeEdge(e, new Geom_Line(from, gp_Dir(gp_Vec(from, pointOn(r, 1)))), 1e-7);
        for (int next = 0; next < 2; ++next)
          bb.UpdateEdge(e, new Geom2d_Line(gp_Pnt2d(qOf(th), 0), gp_Dir2d(0, 1)), surfaceOf(r.flank, r.n - 1 + next), here, 1e-7);
        between(e, m1.v, a, m2.v, b);
        r.params[i] = {a, b};
        break;
      }
      case Stop: {
        // A new circle, for the plain stretch of the cylinder to end at; the
        // part of it the groove does not take is the end of the crest too.
        const gp_Vec out = X * std::cos(a) + Y * std::sin(a);
        bb.MakeEdge(e, new Geom_Circle(gp_Ax2(at(0, 0, zb), gp_Dir(X.Crossed(Y)), gp_Dir(out)), R), 1e-7);
        bb.UpdateEdge(e, onSurface(mid, zb, a, 0), mySurf, myLoc, 1e-7);
        between(e, m1.v, 0, m2.v, b - a);
        if (crestEndsAt(1, mid)) ontoCrest(e, 1, a, b, 0, b - a, true);
        r.params[i] = {0, b - a};
        break;
      }
      case SeamLine: {
        Old& o = mySeam;
        along = o.along;
        if (a < za + 1e-7 && b > t1 - 1e-7) { e = o.e; break; }
        e = o.along ? partOf(o.e, m1.v, o.f + (a - za), m2.v, o.f + (b - za))
                    : partOf(o.e, m2.v, o.f + (t1 - b), m1.v, o.f + (t1 - a));
        break;
      }
      case RingA: case RingB: {
        const int end = r.line == RingB;
        const bool crest = crestEndsAt(end, mid);
        for (Old& o : myRing[end]) {
          const double in = turned(mid - o.from);
          if (in > o.span) continue;
          const double d1 = in - (b - a) / 2, d2 = in + (b - a) / 2;
          along = o.along;
          // An edge of the body's that the crest ends at is never kept as it
          // is, even when all of it is wanted: the crest has to write on it
          // where it lies on the crest's surface, and the edge as it is
          // belongs to the body the thread is cut from as well, which is not
          // to be written on. A copy is, and takes its place here.
          if (!crest && d1 < 1e-9 && d2 > o.span - 1e-9) {
            e = o.e;
            o.whole = true;
          } else {
            const double p1 = o.along ? o.f + d1 : o.l - d2, p2 = o.along ? o.f + d2 : o.l - d1;
            e = partOf(o.e, o.along ? m1.v : m2.v, p1, o.along ? m2.v : m1.v, p2);
            if (crest) ontoCrest(e, end, a, b, p1, p2, o.along);
            r.params[i] = o.along ? std::make_pair(p1, p2) : std::make_pair(p2, p1);
            o.parts.push_back({p1, e});
          }
          break;
        }
        break;
      }
    }
    if (e.IsNull()) myFailed = true;
    r.edges[i] = e;
    r.along[i] = along;
  }

  bool markAt(const Rail& r, double x, std::size_t& found) const {
    for (std::size_t i = 0; i < r.marks.size(); ++i) {
      double gap = std::fabs(r.marks[i].at - x);
      if (r.round) gap = std::min(gap, kTurn - gap);
      if (gap * r.speed < 1e-6) { found = i; return true; }
    }
    return false;
  }
  // The edges of a line from one place on it to another, turned the way they
  // are gone along.
  bool edgesAlong(Rail& r, double a, double b, TopoDS_Wire& into) {
    BRep_Builder bb;
    if (std::fabs(b - a) * r.speed < 2e-7) return true;
    std::size_t ia = 0, ib = 0;
    if (!markAt(r, r.round ? turned(a) : a, ia) || !markAt(r, r.round ? turned(b) : b, ib)) return false;
    const std::size_t n = r.marks.size();
    const bool up = b > a;
    if (!r.round && (up ? ia >= ib : ia <= ib)) return false;
    for (std::size_t i = ia, steps = 0; i != ib || steps == 0; ++steps) {
      if (steps > n) return false;
      const std::size_t at = up ? i : (i + n - 1) % n;
      if (r.edges[at].IsNull()) makeEdge(r, at);
      if (r.edges[at].IsNull()) return false;
      bb.Add(into, r.edges[at].Oriented((r.along[at] != 0) == up ? TopAbs_FORWARD : TopAbs_REVERSED));
      i = up ? (i + 1) % n : at;
    }
    return true;
  }

  // ---- triangles ----------------------------------------------------------
  // The flanks and the crest are handed over with their triangles on them.
  // The kernel's mesher is slow on a long thin face that winds round an axis,
  // and on a long enough one wrong (see the top); and there is nothing for it
  // to find out. Each of these faces is straight across from one curve to
  // another, so a strip of triangles with its corners on the two long sides
  // lies as close to it as the corners are close together along the helix.
  // Each edge is given its corners once, and both the faces it lies between
  // take those, so the faces meet corner to corner. The mesher keeps
  // triangles it finds on a face that are fine enough for what it is asked,
  // and makes those of the faces round about -- the flat ends, the walls, the
  // plain cylinder -- to the corners these edges have.
  // (A face that a later feature cuts is another face and has no triangles:
  // that one the mesher does, as it can -- none is longer than kTurnsToAFace
  // turns.)

  // The corners along the edge from marks[i] of a line to the next: on one
  // grid of angles for every line, so that across a face they stand opposite
  // one another, and none within a twentieth of a step of an end.
  const std::vector<double>& nodesOf(Rail& r, std::size_t i) const {
    std::vector<double>& nodes = r.nodes[i];
    if (!nodes.empty()) return nodes;
    const double a = r.marks[i].at, next = r.marks[(i + 1) % r.marks.size()].at, b = r.round && next <= a ? next + kTurn : next;
    nodes.push_back(0);
    if (r.line != SeamLine && r.line != JointLine) {
      // The angle a place on the line is at: the place itself, but on a spiral.
      const double base = r.line == SpiralLine ? spiralAngle(r.flank, r.n, 0) : 0, rate = r.line == SpiralLine ? (r.flank ? -1 : 1) * across : 1;
      const double step = kTurn / myPerTurn, lo = base + rate * (rate > 0 ? a : b), hi = base + rate * (rate > 0 ? b : a);
      for (double k = std::ceil((lo - th0) / step + 0.05); th0 + k * step < hi - 0.05 * step; ++k) nodes.push_back((th0 + k * step - base) / rate - a);
      std::sort(nodes.begin(), nodes.end());
    }
    nodes.push_back(b - a);
    return nodes;
  }
  // Where one of them is: at an end of the edge, the corner that is there.
  gp_Pnt nodeAt(const Rail& r, std::size_t i, std::size_t k) const {
    if (k == 0) return BRep_Tool::Pnt(r.marks[i].v);
    if (k + 1 == r.nodes[i].size()) return BRep_Tool::Pnt(r.marks[(i + 1) % r.marks.size()].v);
    return pointOn(r, r.marks[i].at + r.nodes[i][k]);
  }
  // (The walls are left to the mesher. They were given triangles here as
  // well, once; in the one run of the test that had them, shelling a
  // threaded rod -- which the kernel's offset is stopped on after a minute --
  // had not come back after five. Whether the one caused the other was not
  // run down.)
  void triangles(const Patch& pt) {
    const TopoDS_Face face = myStretches[pt.what == Crest ? 2 : pt.flank][std::size_t(pt.stretch)].face;
    const Handle(Geom_Surface) surface = BRep_Tool::Surface(face);
    // Round the face: every corner once, where it is and where on the
    // surface; and for each edge gone along, which of them each of the
    // edge's own corners is. (On the surface every side of these faces is a
    // straight line, gone along evenly.)
    struct Used {
      Rail* rail;
      std::size_t edge;
      std::vector<int> corner;
    };
    std::vector<gp_Pnt> points;
    std::vector<gp_Pnt2d> places;
    std::vector<Used> used;
    for (const Side& side : pt.sides) {
      Rail& r = *side.rail;
      std::size_t ia = 0, ib = 0;
      if (!markAt(r, r.round ? turned(side.a) : side.a, ia) || !markAt(r, r.round ? turned(side.b) : side.b, ib)) { myFailed = true; return; }
      const std::size_t n = r.marks.size();
      const bool up = side.b > side.a;
      double x = side.a;
      for (std::size_t i = ia, steps = 0; i != ib || steps == 0; ++steps) {
        if (steps > n) { myFailed = true; return; }
        const std::size_t at = up ? i : (i + n - 1) % n;
        const std::vector<double>& nodes = nodesOf(r, at);
        Used u{&r, at, std::vector<int>(nodes.size(), 0)};
        for (std::size_t step = 0; step < nodes.size(); ++step) {
          const std::size_t k = up ? step : nodes.size() - 1 - step;
          // (Where an edge starts is where the one before it ended.)
          if (step > 0 || points.empty()) {
            const double part = ((up ? x + nodes[k] : x - (nodes.back() - nodes[k])) - side.a) / (side.b - side.a);
            points.push_back(nodeAt(r, at, k));
            places.push_back(gp_Pnt2d(side.from.XY() * (1 - part) + side.to.XY() * part));
          }
          u.corner[k] = int(points.size());
        }
        x += up ? nodes.back() : -nodes.back();
        used.push_back(u);
        i = up ? (i + 1) % n : at;
      }
    }
    // (The last is the first again.)
    const int count = int(points.size()) - 1;
    if (count < 3) { myFailed = true; return; }
    for (Used& u : used)
      for (int& c : u.corner)
        if (c == count + 1) c = 1;
    // From the corner furthest back along the thread to the one furthest on,
    // by both ways round at once: whichever way has the nearer corner next
    // takes it, and that corner with the two the ways have reached is a
    // triangle. (The face's outline bulges nowhere inwards, so every such
    // triangle is inside it.)
    int lo = 0, hi = 0;
    for (int i = 1; i < count; ++i) {
      if (places[std::size_t(i)].X() < places[std::size_t(lo)].X()) lo = i;
      if (places[std::size_t(i)].X() > places[std::size_t(hi)].X()) hi = i;
    }
    std::vector<Poly_Triangle> made;
    for (int a = lo, b = lo; a != hi || b != hi;) {
      const int an = (a + 1) % count, bn = (b + count - 1) % count;
      const bool byA = b == hi || (a != hi && places[std::size_t(an)].X() <= places[std::size_t(bn)].X());
      const int c1 = a, c2 = b, c3 = byA ? an : bn;
      (byA ? a : b) = c3;
      if (c1 == c2 || c2 == c3 || c1 == c3) continue;
      // The way round that the surface itself goes.
      const bool round = (places[std::size_t(c2)].XY() - places[std::size_t(c1)].XY()).Crossed(places[std::size_t(c3)].XY() - places[std::size_t(c1)].XY()) > 0;
      made.push_back(round ? Poly_Triangle(c1 + 1, c2 + 1, c3 + 1) : Poly_Triangle(c1 + 1, c3 + 1, c2 + 1));
    }
    Handle(Poly_Triangulation) mesh = new Poly_Triangulation(count, int(made.size()), Standard_True, Standard_True);
    for (int i = 0; i < count; ++i) {
      const gp_Pnt2d& uv = places[std::size_t(i)];
      mesh->SetNode(i + 1, points[std::size_t(i)]);
      mesh->SetUVNode(i + 1, uv);
      gp_Pnt P;
      gp_Vec du, dv;
      surface->D1(uv.X(), uv.Y(), P, du, dv);
      const gp_Vec normal = du.Crossed(dv);
      mesh->SetNormal(i + 1, normal.Magnitude() > 1e-12 ? gp_Dir(normal) : gp_Dir(D));
    }
    for (std::size_t i = 0; i < made.size(); ++i) mesh->SetTriangle(int(i) + 1, made[i]);
    mesh->Deflection(myFine);
    BRep_Builder bb;
    bb.UpdateFace(face, mesh);
    for (const Used& u : used) {
      Rail& r = *u.rail;
      const std::vector<double>& nodes = r.nodes[u.edge];
      const int last = int(nodes.size()) - 1;
      // In the order of the edge's own parameter.
      const double p1 = r.params[u.edge].first, p2 = r.params[u.edge].second;
      TColStd_Array1OfInteger corners(1, last + 1);
      TColStd_Array1OfReal params(1, last + 1);
      TColgp_Array1OfPnt line(1, last + 1);
      for (int k = 0; k <= last; ++k) {
        const std::size_t j = std::size_t(p2 > p1 ? k : last - k);
        corners.SetValue(k + 1, u.corner[j]);
        params.SetValue(k + 1, p1 + (p2 - p1) * (nodes[j] / nodes.back()));
        line.SetValue(k + 1, points[std::size_t(u.corner[j]) - 1]);
      }
      Handle(Poly_PolygonOnTriangulation) onFace = new Poly_PolygonOnTriangulation(corners, params);
      onFace->Deflection(myFine);
      bb.UpdateEdge(r.edges[u.edge], onFace, mesh);
      if (!r.drawn[u.edge]) {
        Handle(Poly_Polygon3D) own = new Poly_Polygon3D(line, params);
        own->Deflection(myFine);
        bb.UpdateEdge(r.edges[u.edge], own);
        r.drawn[u.edge] = 1;
      }
    }
  }

  bool build() {
    BRep_Builder bb;
    for (const Patch& pt : myPatches) {
      TopoDS_Wire w;
      bb.MakeWire(w);
      for (const Side& s : pt.sides) {
        if (!s.rail) {
          for (const TopoDS_Edge& e : myFarRound) bb.Add(w, e);
          continue;
        }
        if (!edgesAlong(*s.rail, s.a, s.b, w)) return false;
      }
      w.Closed(Standard_True);
      TopoDS_Face f;
      switch (pt.what) {
        case Crest: {
          Stretch& s = myStretches[2][std::size_t(pt.stretch)];
          const Handle(Geom_BSplineSurface) surface = surfaceOf(2, pt.stretch);
          bb.MakeFace(f, surface, 1e-7);
          bb.Add(f, w);
          // It is the cylinder, or it is not the crest: looked at along the
          // middle of it and along both sides, a few places to the turn.
          const double from = qOf(s.from), to = qOf(s.to);
          for (int i = 0, count = 8 * (int((s.to - s.from) / kTurn) + 1); i <= count && !myFailed; ++i)
            for (double v : {0.0, W / 2, W}) {
              const gp_Pnt P = surface->Value(from + (to - from) * i / count, v);
              if (std::fabs(P.Distance(at(0, 0, along(P))) - R) > 5e-8) myFailed = true;
            }
          // Out of the material is away from the axis; in a hole, towards it.
          gp_Pnt P;
          gp_Vec du, dv;
          surface->D1((from + to) / 2, W / 2, P, du, dv);
          if (du.Crossed(dv).Dot(gp_Vec(at(0, 0, along(P)), P)) * (internal ? -1 : 1) < 0) f.Orientation(TopAbs_REVERSED);
          s.face = f;
          break;
        }
        case Rest:
          bb.MakeFace(f, mySurf, myLoc, BRep_Tool::Tolerance(myFace));
          bb.Add(f, w);
          f.Orientation(myFace.Orientation());
          myRest = f;
          break;
        case Flank: {
          Stretch& s = myStretches[pt.flank][std::size_t(pt.stretch)];
          const Handle(Geom_BSplineSurface) surface = surfaceOf(pt.flank, pt.stretch);
          bb.MakeFace(f, surface, 1e-7);
          bb.Add(f, w);
          // It is the flank -- straight lines from the mouth in to the root,
          // each in a plane through the axis -- or it is not made.
          const double from = s.from, to = s.to;
          for (int i = 0, count = 8 * (int((to - from) / kTurn) + 1); i <= count && !myFailed; ++i)
            for (double w01 : {0.0, 0.5, 1.0}) {
              const double th = from + (to - from) * i / count;
              if (surface->Value(qOf(th), w01 * Lr).Distance(onFlank(pt.flank, th, w01)) > 5e-8) myFailed = true;
            }
          // Out of the material is into the groove: towards the middle of
          // its mouth.
          gp_Pnt P;
          gp_Vec du, dv;
          const double th = (from + to) / 2;
          surface->D1(qOf(th), Lr / 2, P, du, dv);
          if (du.Crossed(dv).Dot(gp_Vec(P, at(R, th, zc(th)))) < 0) f.Orientation(TopAbs_REVERSED);
          s.face = f;
          break;
        }
        case Wall:
          bb.MakeFace(f, new Geom_Plane(gp_Pln(at(0, 0, pt.finish ? zb : za), gp_Dir(pt.finish ? -D : D))), 1e-7);
          bb.Add(f, w);
          myWallFace[pt.finish ? 1 : 0] = f;
          break;
      }
      myMade.push_back(f);
    }
    if (myFailed) return false;
    // Where one stretch goes into the next there is nothing: the two are one
    // surface there. Said to the kernel as a seam is said to be smooth (see
    // FeatureBuilder::take()), which is what keeps it from being drawn.
    for (auto& [key, r] : myRails)
      if (r.line == JointLine && !r.edges.front().IsNull())
        bb.Continuity(r.edges.front(), myStretches[r.flank][std::size_t(r.n) - 1].face, myStretches[r.flank][std::size_t(r.n)].face, GeomAbs_CN);
    for (const Patch& pt : myPatches)
      if (pt.what == Flank || pt.what == Crest) triangles(pt);
    return !myFailed;
  }

  // The new faces in place of the cylinder's, and the body's other faces
  // given the edges they now share with them.
  bool join() {
    BRep_Builder bb;
    Handle(BRepTools_ReShape) change = new BRepTools_ReShape;
    for (int end = 0; end < 2; ++end) {
      if (end && !myFull) break;
      bool outlined = !myOpen[end];
      for (Old& o : myRing[end]) {
        if (o.whole) continue;
        if (o.parts.empty()) {
          // All of it was where the groove runs out.
          if (!myOpen[end]) return false;
          change->Remove(o.e);
          continue;
        }
        std::sort(o.parts.begin(), o.parts.end(), [](const auto& l, const auto& r) { return l.first < r.first; });
        TopoDS_Wire w;
        bb.MakeWire(w);
        for (const auto& part : o.parts) bb.Add(w, part.second);
        if (!outlined) {
          // The flat end's outline leaves the circle where the groove
          // begins, goes in along one flank to the root and out along the
          // other: in the direction this edge runs.
          const int first = o.along ? 0 : 1;
          if (!edgesAlong(rail(SpiralLine, first, end), 0, 1, w) || !edgesAlong(rail(SpiralLine, 1 - first, end), 1, 0, w)) return false;
          outlined = true;
        }
        change->Replace(o.e, w);
      }
      if (!outlined) return false;
    }
    TopoDS_Compound made;
    bb.MakeCompound(made);
    for (const TopoDS_Face& f : myMade) bb.Add(made, f);
    change->Replace(myFace, made);
    myResult = change->Apply(myWhole);
    if (myResult.IsNull() || myFailed) return false;
    TopTools_IndexedMapOfShape now;
    TopExp::MapShapes(myResult, TopAbs_FACE, now);
    for (TopExp_Explorer f(myWhole, TopAbs_FACE); f.More(); f.Next()) {
      const TopoDS_Shape& was = f.Current();
      if (was.IsSame(myFace) || now.Contains(was)) continue;
      const TopoDS_Shape is = change->Value(was);
      if (is.IsNull() || !now.Contains(is)) return false;
      if (!myBecame.IsBound(was)) myBecame.Bind(was, is);
    }
    for (TopExp_Explorer sh(myResult, TopAbs_SHELL); sh.More(); sh.Next()) {
      TopoDS_Shape skin = sh.Current();
      if (!BRep_Tool::IsClosed(skin)) return false;
      skin.Closed(Standard_True);
    }
    return true;
  }

  // ---- given
  TopoDS_Shape myWhole;
  TopoDS_Face myFace;
  double p = 1, myLength = 0, myHand = 1;
  // ---- the cylinder, and the groove on it
  Handle(Geom_Surface) mySurf;
  TopLoc_Location myLoc;
  gp_Cylinder myCyl;
  TopoDS_Shape mySolid;
  BRepClass3d_SolidClassifier myWithin;      // of mySolid: whether a place is in it
  gp_Pnt O;
  gp_Vec D, X, Y;                  // the axis; the direction the helix starts in; a quarter turn on
  double R = 0, Rr = 0, h = 0, m = 0;        // the face's radius and the root's; the groove's depth, and its width at the face
  double za = 0, zb = 0, t1 = 0, len = 0;    // the threaded stretch; the far end of the face
  bool internal = false, myFull = true;
  double uLo = 0, omega = 1;       // the seam in the surface's parameters; which way the thread's angle runs in them
  double thS = 0;                  // the angle the seam is at
  double T = 1, Lr = 1, Q = 1, across = 0;   // one turn, the width of a flank and a spiral in the flank's parameters; the angle a spiral covers
  double W = 0;                    // the width of the crest: what the groove leaves of the pitch
  double th0 = 0;                  // the angle the curves along the thread start at
  int myTurns = 1, myDegree = 0;   // how many turns they run for, a polynomial to the turn; and of what degree
  double thUa = 0, thLa = 0, thUb = 0, thLb = 0;   // where the mouths meet the planes the thread starts and finishes at
  bool myOpen[2] = {false, false};
  TopoDS_Face myFlat[2];
  std::vector<Old> myRing[2];
  std::vector<TopoDS_Edge> myFarRound;
  Old mySeam;
  TopTools_IndexedDataMapOfShapeListOfShape myFacesOf;
  // ---- what is made
  std::map<std::tuple<int, int, int>, Rail> myRails;
  std::vector<Patch> myPatches;
  std::vector<std::pair<gp_Pnt, TopoDS_Vertex>> myCorners;
  bool mySliver = false, myFailed = false;
  Handle(Geom_BSplineCurve) myHelix[3];           // the two sides of the mouth and the root, end to end: by MouthAbove, MouthBelow, RootLine
  std::vector<Stretch> myStretches[3];            // the two flanks and (2) the crest, each in its stretches
  int myPerTurn = 80;                             // how many corners to the turn the triangles have, and how far
  double myFine = 0;                              // off their faces that puts them at the most
  std::map<std::pair<int, int>, Handle(Geom_Curve)> mySpirals;
  std::vector<TopoDS_Face> myMade;
  TopoDS_Face myRest, myWallFace[2];
  TopTools_DataMapOfShapeShape myBecame;
  TopTools_ListOfShape myAnswer;
  TopoDS_Shape myResult;
};

// The thread, cut out of the body with the kernel's booleans: the way that
// takes whatever it is given, and takes its time.
Body threadByBooleans(FeatureId id, const Body& base, const ElementKey& cylFace, double pitch,
                      double length, bool rightHand) {
  if (base.isNull() || pitch < Precision::Confusion()) return Body();
  Resolved r = base.resolve(cylFace);
  if (r.conf == Confidence::Lost || r.shapes.empty() || r.one().ShapeType() != TopAbs_FACE) return Body();
  try {
    const TopoDS_Face face = TopoDS::Face(r.one());
    BRepAdaptor_Surface su(face);
    if (su.GetType() != GeomAbs_Cylinder) return Body();
    const gp_Cylinder cyl = su.Cylinder();
    const double R = cyl.Radius();
    gp_Ax1 ax = cyl.Axis();
    // The face's extent along its axis.
    double t0 = 1e300, t1 = -1e300;
    for (TopExp_Explorer v(face, TopAbs_VERTEX); v.More(); v.Next()) {
      const double t = gp_Vec(ax.Location(), BRep_Tool::Pnt(TopoDS::Vertex(v.Current()))).Dot(gp_Vec(ax.Direction()));
      t0 = std::min(t0, t); t1 = std::max(t1, t);
    }
    if (t0 > t1) {   // a full seamless cylinder: from the UV bounds
      t0 = su.FirstVParameter(); t1 = su.LastVParameter();
    }
    const double len = length > Precision::Confusion() ? std::min(length, t1 - t0) : t1 - t0;
    if (len < pitch) return Body();
    // A hole when the face's normal points at the axis.
    const gp_Pnt onFace = su.Value(su.FirstUParameter(), (su.FirstVParameter() + su.LastVParameter()) / 2);
    gp_Vec radial(ax.Location(), onFace);
    radial -= gp_Vec(ax.Direction()) * radial.Dot(gp_Vec(ax.Direction()));
    gp_Pnt pu; gp_Vec du, dv;
    su.D1(su.FirstUParameter(), (su.FirstVParameter() + su.LastVParameter()) / 2, pu, du, dv);
    gp_Vec nrm = du.Crossed(dv);
    if (face.Orientation() == TopAbs_REVERSED) nrm.Reverse();
    const bool internal = nrm.Dot(radial) < 0;
    // ISO 60 degree thread: the V is 0.866 P tall; cut 5/8 of it.
    const double h = 0.866025 * pitch * 0.625;
    const double turns = len / pitch + 1;
    const gp_Pnt start = ax.Location().Translated(gp_Vec(ax.Direction()) * (t0 - pitch / 2));
    const gp_Ax2 hax(start, ax.Direction());
    // One edge to a turn: see helix(). A left-hand thread winds the other
    // way; it used to be the same groove started half a turn round.
    const TopoDS_Wire spine = helix(hax, R, pitch, turns, 0, 1, !rightHand);
    if (spine.IsNull()) return Body();
    // The V profile in the plane through the axis at the helix start: its
    // tip pointing INTO the material, its mouth wider than the face.
    TopoDS_Vertex spineStart, spineEnd;
    TopExp::Vertices(spine, spineStart, spineEnd);
    if (spineStart.IsNull()) return Body();
    const gp_Pnt s0 = BRep_Tool::Pnt(spineStart);
    gp_Vec out(ax.Location(), s0);
    out -= gp_Vec(ax.Direction()) * out.Dot(gp_Vec(ax.Direction()));
    out.Normalize();
    const gp_Vec up(ax.Direction());
    const gp_Vec into = internal ? out : -out;
    const double half = pitch * 0.5 * 0.9;
    const double over = 0.2 * pitch;     // past the surface, for a clean cut
    const gp_Pnt va = s0.Translated(-into * over + up * half);
    const gp_Pnt vb = s0.Translated(-into * over - up * half);
    const gp_Pnt vc = s0.Translated(into * h);
    BRepBuilderAPI_MakePolygon poly(va, vb, vc, Standard_True);
    BRepOffsetAPI_MakePipeShell mk(spine);
    mk.SetMode(gp_Dir(up));          // binormal: the V stays in planes through the axis
    mk.Add(poly.Wire());
    mk.Build(kernelProgress());
    if (!mk.IsDone() || !mk.MakeSolid()) return Body();
    TopoDS_Shape groove = mk.Shape();
    // Trim the groove to the threaded length.
    const gp_Pnt c0 = ax.Location().Translated(gp_Vec(ax.Direction()) * t0);
    const TopoDS_Shape keep = BRepPrimAPI_MakeCylinder(gp_Ax2(c0, ax.Direction()), R + 2 * pitch, len).Shape();
    groove = BRepAlgoAPI_Common(groove, keep).Shape();
    BRepAlgoAPI_Cut op(base.shape(), groove, kernelProgress());
    if (!op.IsDone()) return Body();
    const TopoDS_Shape result = op.Shape();
    if (result.IsNull() || op.HasErrors()) return Body();
    // A thread is a groove: the same bodies as before, sound, and less by
    // about what a groove of that section and length holds. A cut against a
    // helix that comes back with nothing removed, or with the bolt gone, has
    // gone wrong whatever it reports.
    auto solidsIn = [](const TopoDS_Shape& x) { int n = 0; for (TopExp_Explorer e(x, TopAbs_SOLID); e.More(); e.Next()) ++n; return n; };
    if (solidsIn(result) != solidsIn(base.shape())) return Body();
    if (BRepCheck_Analyzer(result).IsValid() != Standard_True) return Body();
    GProp_GProps before, after;
    BRepGProp::VolumeProperties(base.shape(), before);
    BRepGProp::VolumeProperties(result, after);
    const double removed = before.Mass() - after.Mass();
    const double mouth = 0.9 * pitch * h / (h + over);                 // the V's width where it meets the face
    const double around = std::hypot(2 * M_PI * (internal ? R + h / 3 : R - h / 3), pitch);
    const double expected = 0.5 * mouth * h * (len / pitch) * around;
    if (removed < 0.5 * expected || removed > 1.6 * expected) return Body();
    FeatureBuilder b(id);
    b.carry(base, op, result);
    nameRest(b, id, result, 0x544852ull);
    b.deriveLowerCells();
    return b.take();
  } catch (const Standard_Failure&) { return Body(); }
}

// The thread, made outright (see ThreadBuilt): null when the face is not one
// that can be, or when what was made does not pass every check the cut
// thread has to pass and one more.
Body threadBuilt(FeatureId id, const Body& base, const ElementKey& cylFace, double pitch,
                 double length, bool rightHand) {
  if (base.isNull() || pitch < Precision::Confusion()) return Body();
  Resolved r = base.resolve(cylFace);
  if (r.conf == Confidence::Lost || r.shapes.empty() || r.one().ShapeType() != TopAbs_FACE) return Body();
  try {
    ThreadBuilt made(base.shape(), inPlace(base.shape(), TopoDS::Face(r.one())), pitch, length, rightHand);
    if (!made.make() || gKernelStop) return Body();
    const TopoDS_Shape result = made.shape();
    auto solidsIn = [](const TopoDS_Shape& x) { int n = 0; for (TopExp_Explorer e(x, TopAbs_SOLID); e.More(); e.Next()) ++n; return n; };
    if (solidsIn(result) != solidsIn(base.shape())) return Body();
    if (BRepCheck_Analyzer(result).IsValid() != Standard_True) return Body();
    // Less by what a groove holds -- and here that is known to the last
    // digit, so it is held to a hundredth of it: well inside the half to
    // one-and-a-half times the cut thread is allowed. (Faces put together
    // inside out, or one left out, change the volume by far more.)
    // Measured the careful way. The kernel's quick integration is not to be
    // trusted on a face that winds through many turns (see ThreadBuilt): it
    // put a sound thread of twenty turns three percent out and one of forty
    // at twice its size, which is what used to send every long thread back
    // to the booleans.
    const double removed = measuredVolume(base.shape()).Mass() - measuredVolume(result).Mass();
    if (std::fabs(removed - made.removed()) > 0.01 * made.removed()) return Body();
    FeatureBuilder b(id);
    b.carry(base, made, result);
    // The flanks and the walls are new, and each is named for the part it
    // plays: the same name at every build, and whatever the pitch or the
    // length is changed to. (Left to nameRest they came by names too, but by
    // way of measuring each -- on a flank forty turns long that was most of
    // the time the thread took -- to tell apart two flanks that touch the
    // very same faces, which in the end it could only do by where they lie.)
    // They are of one family with what nameRest would have called them, so
    // that a name from a thread cut the other way still leads to them.
    {
      const std::uint64_t salt = 0x544852ull, family = hashCombine(salt, 0x46414D494C59ull);
      for (const auto& [face, part] : made.fresh()) {
        ElementKey k;
        k.feature = id; k.kind = Kind::Face; k.prov = Provenance::Generated;
        k.parent = family;
        k.seed = hashCombine(salt, hashCombine(0x50415254ull, part));
        b.bind(k, face);
      }
    }
    nameRest(b, id, result, 0x544852ull);      // nothing, unless a face has been overlooked
    b.deriveLowerCells();
    // Stopped while it was being named: no thread, rather than one that may
    // have been left half named.
    if (gKernelStop) return Body();
    // Where one stretch of a long flank or crest goes into the next is no
    // more an edge of the part than a seam is, and is to have no more of a
    // name: what has no name is not offered for picking, and the face it runs
    // across is what is under the cursor. deriveLowerCells() leaves a seam
    // out because it can tell one; these it has named like any edge between
    // two faces, and their ends like any corner. So the body is handed over
    // with every name it was given but those -- each cell's first name first
    // again, since that is the one it goes by.
    // (This holds for the body the thread hands on. A later feature names
    // the edges of its own result afresh, by deriveLowerCells() again, and
    // that will name these unless it is taught to leave out an edge the
    // kernel has marked as smooth between two faces, as build() marks them.)
    const TopTools_IndexedMapOfShape joints = made.joints();
    if (joints.IsEmpty()) return b.take();
    FeatureBuilder kept(id);
    kept.setShape(result);
    const std::vector<ElementKey> names = b.body().keys();
    for (const bool first : {true, false})
      for (const ElementKey& k : names) {
        const TopoDS_Shape cell = b.body().resolve(k).one();
        ElementKey goesBy;
        if (cell.IsNull() || joints.Contains(cell) || !b.body().keyOf(cell, goesBy)) continue;
        if ((goesBy == k) == first) kept.bind(k, cell);
      }
    return kept.take();
  } catch (const Standard_Failure&) { return Body(); }
}

// The thread itself, cut: threadOn(), below, is this with a memory. Made
// outright where it can be, which is a hundred times quicker; cut out with
// the booleans where it cannot.
Body cutThread(FeatureId id, const Body& base, const ElementKey& cylFace, double pitch,
               double length, bool rightHand) {
  threadRouteWas() = 0;
  if (!threadBooleansOnly()) {
    Body made = threadBuilt(id, base, cylFace, pitch, length, rightHand);
    if (!made.isNull()) {
      threadRouteWas() = 1;
      return made;
    }
    // Told to stop is not a reason to start on the slow way.
    if (gKernelStop) return Body();
  }
  Body cut = threadByBooleans(id, base, cylFace, pitch, length, rightHand);
  if (!cut.isNull()) threadRouteWas() = 2;
  return cut;
}

// A thread that has been cut, and what it was cut from and with.
struct ThreadMade {
  std::uint64_t from = 0;
  Body body;
};
std::map<FeatureId, ThreadMade>& threadsMade() {
  // The process's, not a thread's: a rebuild may run on the application's
  // worker one time and where it was asked for the next (Document::
  // setBuildRunner), and a thread kept by one and not found by the other was
  // cut again. Only one rebuild runs at a time (Document::building).
  static std::map<FeatureId, ThreadMade> made;
  return made;
}

// The solid a thread is cut into and how, boiled down to one number: every
// name the solid has, and its volume, where its weight is, how it is spread
// about that and its area -- to the bit. The same features with the same
// values make the same numbers every time; anything that changes the solid,
// by however little, changes them.
std::uint64_t threadFrom(const Body& base, const ElementKey& cylFace, double pitch, double length, bool rightHand) {
  std::uint64_t h = hashCombine(cylFace.hash(), rightHand ? 0x52ull : 0x4Cull);
  auto mix = [&](double v) {
    std::uint64_t bits = 0;
    std::memcpy(&bits, &v, sizeof bits);
    h = hashCombine(h, bits);
  };
  mix(pitch);
  mix(length);
  for (const ElementKey& k : base.keys()) h = hashCombine(h, k.hash());
  GProp_GProps vol, area;
  BRepGProp::VolumeProperties(base.shape(), vol);
  BRepGProp::SurfaceProperties(base.shape(), area);
  mix(vol.Mass());
  mix(area.Mass());
  const gp_Pnt c = vol.CentreOfMass();
  mix(c.X()); mix(c.Y()); mix(c.Z());
  const gp_Mat m = vol.MatrixOfInertia();
  for (int i = 1; i <= 3; ++i)
    for (int j = i; j <= 3; ++j) mix(m(i, j));
  return h;
}
}  // namespace

int threadRouteTaken() { return threadRouteWas(); }
void threadByBooleansOnly(bool only) { threadBooleansOnly() = only; }

Body threadOn(FeatureId id, const Body& base, const ElementKey& cylFace, double pitch,
              double length, bool rightHand) {
  // Cutting a thread is the slowest thing this kernel does -- seconds, where
  // most features take milliseconds -- and the whole design is built again at
  // every edit and at every preview of every command. So a thread that is
  // being cut again from exactly what it was cut from last time is not cut
  // again: it is the one that was made then. (It is cut afresh the moment
  // anything before it in the timeline, or the thread itself, changes.)
  if (base.isNull()) return Body();
  std::uint64_t from = 0;
  try {
    from = threadFrom(base, cylFace, pitch, length, rightHand);
  } catch (const Standard_Failure&) {
    return cutThread(id, base, cylFace, pitch, length, rightHand);
  }
  auto& made = threadsMade();
  if (const auto it = made.find(id); it != made.end() && it->second.from == from && !it->second.body.isNull())
    return it->second.body;
  Body cut = cutThread(id, base, cylFace, pitch, length, rightHand);
  if (!cut.isNull()) {
    // A design has a handful of threads; this is a bound, not a policy.
    if (made.size() > 64) made.clear();
    made[id] = ThreadMade{from, cut};
  }
  return cut;
}


Body applyDeltas(FeatureId id, const Body& base, const TopoDS_Shape& added, const TopoDS_Shape& removed,
                 const std::vector<gp_Trsf>& transforms, const std::vector<std::pair<TopoDS_Shape, ElementKey>>& named) {
  if (base.isNull() || transforms.empty()) return Body();
  try {
    // A face of a copy is named by the face it is a copy of and which copy it
    // is -- not by where it lands, which changes with the spacing.
    std::vector<RoleFace> roles;
    // The copies, each a thing of its own. (They went to the kernel as one
    // lump. Copies that touch or overlap each other -- a row of bosses set
    // closer than they are wide, spokes that meet at the hub -- were then one
    // argument that runs into itself: walls of one copy left standing inside
    // the next, by the build.)
    auto under = [&](const TopoDS_Shape& s) {
      std::vector<TopoDS_Shape> copies;
      if (!s.IsNull())
        for (std::size_t ti = 0; ti < transforms.size(); ++ti) {
          for (TopExp_Explorer e(s, TopAbs_SOLID); e.More(); e.Next()) {
            BRepBuilderAPI_Transform tr(e.Current(), transforms[ti], Standard_True);
            copies.push_back(tr.Shape());
            if (named.empty()) continue;
            TopTools_IndexedMapOfShape mine;
            TopExp::MapShapes(e.Current(), TopAbs_FACE, mine);
            for (const auto& [face, key] : named)
              if (mine.Contains(face)) roles.push_back({tr.ModifiedShape(face), hashCombine(key.hash(), ti + 1), gp_Pnt()});
          }
        }
      return copies;
    };
    const std::vector<TopoDS_Shape> add = under(added), rem = under(removed);
    if (add.empty() && rem.empty()) return Body();
    auto volumeOf = [](const TopoDS_Shape& s) {
      if (s.IsNull() || !TopExp_Explorer(s, TopAbs_FACE).More()) return 0.0;
      GProp_GProps g;
      BRepGProp::VolumeProperties(s, g);
      return std::fabs(g.Mass());
    };
    auto voids = [](const TopoDS_Shape& s) {
      int skins = 0, solids = 0;
      for (TopExp_Explorer x(s, TopAbs_SHELL); x.More(); x.Next()) ++skins;
      for (TopExp_Explorer x(s, TopAbs_SOLID); x.More(); x.Next()) ++solids;
      return skins - solids;
    };
    Body cur = base;
    if (!add.empty()) {
      BRepAlgoAPI_Fuse op;
      TopTools_ListOfShape args, tools;
      args.Append(cur.shape());
      double most = volumeOf(cur.shape());
      const double had = most;
      for (const auto& c : add) { tools.Append(c); most += volumeOf(c); }
      op.SetArguments(args);
      op.SetTools(tools);
      op.Build(kernelProgress());
      if (!op.IsDone() || op.HasErrors() || op.Shape().IsNull()) return Body();
      // What was there is still there, and no more was added than the
      // copies hold.
      const double now = volumeOf(op.Shape()), eps = 1e-6 * std::max(1.0, most);
      if (now < had - eps || now > most + eps) return Body();
      FeatureBuilder b(id);
      b.carry(cur, op, op.Shape());
      HistoryChain chain;
      chain.steps.push_back(HistoryChain::of(op));
      nameRoles(b, id, 0x50415441ull, roles, chain, op.Shape(), gp_Dir(0, 0, 1));
      nameRest(b, id, op.Shape(), 0x50415441ull);
      b.deriveLowerCells();
      cur = b.take();
    }
    if (!rem.empty()) {
      BRepAlgoAPI_Cut op;
      TopTools_ListOfShape args, tools;
      args.Append(cur.shape());
      const double had = volumeOf(cur.shape());
      double could = 0;
      for (const auto& c : rem) { tools.Append(c); could += volumeOf(c); }
      op.SetArguments(args);
      op.SetTools(tools);
      op.Build(kernelProgress());
      if (!op.IsDone() || op.HasErrors() || op.Shape().IsNull()) return Body();
      // No more went than the copies hold, nothing was added, and no copy
      // was left as a sealed void inside the material (one that lands under
      // a boss, say): that is not the feature repeated.
      const double now = volumeOf(op.Shape()), eps = 1e-6 * std::max(1.0, had);
      if (now > had + eps || now < had - could - eps || voids(op.Shape()) > voids(cur.shape())) return Body();
      FeatureBuilder b(id);
      b.carry(cur, op, op.Shape());
      HistoryChain chain;
      chain.steps.push_back(HistoryChain::of(op));
      nameRoles(b, id, 0x50415452ull, roles, chain, op.Shape(), gp_Dir(0, 0, 1));
      nameRest(b, id, op.Shape(), 0x50415452ull);
      b.deriveLowerCells();
      cur = b.take();
    }
    return cur;
  } catch (const Standard_Failure&) { return Body(); }
}

Body copyBodies(FeatureId id, const Body& base, const Body& bodies, const std::vector<gp_Trsf>& transforms) {
  if (bodies.isNull() || transforms.empty()) return Body();
  Body out = base;
  std::uint64_t salt = 0x434F5059ull;
  for (const auto& t : transforms) {
    Body copy = transformBody(id, bodies, t, false);
    if (copy.isNull()) return Body();
    // Each copy's names differ from the next one's.
    FeatureBuilder b(id);
    b.setShape(copy.shape());
    for (const auto& k : copy.keys()) {
      Resolved r = copy.resolve(k);
      if (r.conf != Confidence::Exact || r.shapes.empty()) continue;
      ElementKey nk = k;
      nk.seed = hashCombine(k.seed, ++salt);
      b.bind(nk, r.one());
    }
    out = together(out, b.take());
  }
  return out;
}



// Draft both sides of a parting plane away from it. One draft over the whole
// body cannot do it: the two halves of a split face are tangent across the
// parting line, and OCCT's draft carries one angle over tangent faces, so
// the body is cut into its two halves, each drafted on its own (the plane is
// the neutral plane of both), and fused back.
Body draftParting(FeatureId id, const Body& base, const std::vector<ElementKey>& faces, double angle,
                  const gp_Dir& pull, const gp_Pln& parting, double angleBelow) {
  if (angleBelow < 0) angleBelow = angle;
  if (base.isNull() || faces.empty()) return Body();
  try {
    std::vector<TopoDS_Shape> wanted;
    for (const auto& k : faces) {
      Resolved r = base.resolve(k);
      if (r.conf == Confidence::Lost) return Body();
      for (const auto& f : r.shapes) wanted.push_back(f);
    }
    BRepAlgoAPI_Splitter split;
    TopTools_ListOfShape args, tools;
    args.Append(base.shape());
    tools.Append(BRepBuilderAPI_MakeFace(parting, -1e4, 1e4, -1e4, 1e4).Face());
    split.SetArguments(args);
    split.SetTools(tools);
    split.Build(kernelProgress());
    if (!split.IsDone()) return Body();

    // The faces to draft, as pieces of the split.
    std::vector<TopoDS_Shape> pieces;
    for (const auto& f : wanted) {
      const TopTools_ListOfShape& m = split.Modified(f);
      if (m.IsEmpty()) pieces.push_back(f);
      else for (TopTools_ListOfShape::Iterator it(m); it.More(); it.Next()) pieces.push_back(it.Value());
    }

    std::vector<std::unique_ptr<BRepOffsetAPI_DraftAngle>> drafts;
    std::vector<TopTools_IndexedMapOfShape> halfFaces;
    int added = 0;
    for (TopExp_Explorer sx(split.Shape(), TopAbs_SOLID); sx.More(); sx.Next()) {
      const TopoDS_Shape half = sx.Current();
      TopTools_IndexedMapOfShape mine;
      TopExp::MapShapes(half, TopAbs_FACE, mine);
      GProp_GProps g;
      BRepGProp::VolumeProperties(half, g);
      const bool above = gp_Vec(parting.Location(), g.CentreOfMass()).Dot(gp_Vec(parting.Axis().Direction())) >= 0;
      auto mk = std::make_unique<BRepOffsetAPI_DraftAngle>(half);
      int here = 0;
      for (const auto& p : pieces) {
        if (!mine.Contains(p)) continue;
        mk->Add(TopoDS::Face(p), above ? pull : pull.Reversed(), above ? angle : angleBelow, parting);
        if (!mk->AddDone()) { mk->Remove(TopoDS::Face(p)); continue; }
        ++here;
      }
      if (here) {
        mk->Build(kernelProgress());
        if (!mk->IsDone()) return Body();
        added += here;
      }
      drafts.push_back(std::move(mk));
      halfFaces.push_back(mine);
    }
    if (!added) return Body();

    BRepAlgoAPI_Fuse fuse;
    {
      TopTools_ListOfShape a, t;
      int i = 0;
      for (TopExp_Explorer sx(split.Shape(), TopAbs_SOLID); sx.More(); sx.Next(), ++i) {
        const TopoDS_Shape s = drafts[i]->IsDone() ? drafts[i]->Shape() : sx.Current();
        (i == 0 ? a : t).Append(s);
      }
      if (t.IsEmpty()) {     // the plane missed the body: one side only
        FeatureBuilder b(id);
        HistoryChain chain;
        chain.steps.push_back(HistoryChain::of(split));
        chain.steps.push_back(HistoryChain::of(*drafts[0]));
        b.carry(base, chain, a.First());
        nameRest(b, id, a.First(), 0x50415254ull);
        b.deriveLowerCells();
        return b.take();
      }
      fuse.SetArguments(a);
      fuse.SetTools(t);
      fuse.Build(kernelProgress());
      if (!fuse.IsDone()) return Body();
    }
    ShapeUpgrade_UnifySameDomain u;
    const TopoDS_Shape result = unify(fuse.Shape(), u);
    if (!BRepCheck_Analyzer(result).IsValid()) return Body();

    HistoryChain chain;
    chain.steps.push_back(HistoryChain::of(split));
    chain.steps.push_back([&](const TopoDS_Shape& s, TopTools_ListOfShape& m) {
      for (std::size_t i = 0; i < drafts.size(); ++i)
        if (halfFaces[i].Contains(s) && drafts[i]->IsDone()) {
          if (drafts[i]->IsDeleted(s)) return false;
          m = drafts[i]->Modified(s);
          return true;
        }
      return true;
    });
    chain.steps.push_back(HistoryChain::of(fuse));
    chain.steps.push_back([&](const TopoDS_Shape& s, TopTools_ListOfShape& m) {
      const Handle(BRepTools_History)& h = u.History();
      if (h.IsNull()) return true;
      if (h->IsRemoved(s)) return false;
      m = h->Modified(s);
      return true;
    });
    FeatureBuilder b(id);
    b.carry(base, chain, result);
    nameRest(b, id, result, 0x50415254ull);
    b.deriveLowerCells();
    return b.take();
  } catch (const Standard_Failure&) { return Body(); }
}

namespace {
// A draft of faces of which some are one piece of a split face.
//
// The kernel's draft tilts a whole surface: every face lying on it goes, the
// pieces nobody picked included. So the body is parted first, by a wall
// through each split line square to the face; each picked piece is then a
// face of its own in its own part, is drafted there, and the parts are joined
// again. Flat faces only: a split line on a curved face has no one wall
// through it.
Body draftSplitPieces(FeatureId id, const Body& base, const std::vector<ElementKey>& faces,
                      double angle, const gp_Dir& pullDir, const gp_Pln* fixedPlane) {
  try {
    Bnd_Box bb;
    BRepBndLib::Add(base.shape(), bb);
    if (bb.IsVoid()) return Body();
    Standard_Real xm, ym, zm, xM, yM, zM;
    bb.Get(xm, ym, zm, xM, yM, zM);
    const double reach = 2 * std::sqrt(bb.SquareExtent()) + 10;
    double lo = 1e300;
    for (double x : {xm, xM}) for (double y : {ym, yM}) for (double z : {zm, zM})
      lo = std::min(lo, x * pullDir.X() + y * pullDir.Y() + z * pullDir.Z());
    const gp_Pln neutral = fixedPlane ? *fixedPlane
                                      : gp_Pln(gp_Pnt(pullDir.X() * lo, pullDir.Y() * lo, pullDir.Z() * lo), pullDir);

    // The picked faces, and the walls through the lines that part them from
    // the rest of their own surface.
    TopTools_IndexedDataMapOfShapeListOfShape facesOf;
    TopExp::MapShapesAndAncestors(base.shape(), TopAbs_EDGE, TopAbs_FACE, facesOf);
    TopTools_IndexedMapOfShape picked;
    std::vector<TopoDS_Shape> wanted;
    for (const auto& k : faces) {
      const Resolved r = base.resolve(k);
      if (r.conf == Confidence::Lost) return Body();
      for (const auto& s : r.shapes) if (s.ShapeType() == TopAbs_FACE) { picked.Add(s); wanted.push_back(s); }
    }
    TopTools_ListOfShape walls;
    for (int i = 1; i <= picked.Extent(); ++i) {
      const TopoDS_Face f = TopoDS::Face(picked(i));
      gp_Pln pl;
      const bool flat = flatPlane(f, pl);
      for (TopExp_Explorer x(f, TopAbs_EDGE); x.More(); x.Next()) {
        const int at = facesOf.FindIndex(x.Current());
        if (!at) continue;
        bool parts = false;
        for (TopTools_ListOfShape::Iterator it(facesOf(at)); it.More(); it.Next())
          if (!picked.Contains(it.Value()) && sameSurface(f, TopoDS::Face(it.Value()))) parts = true;
        if (!parts) continue;
        if (!flat) return Body();
        const gp_Vec n(pl.Axis().Direction());
        gp_Trsf back;
        back.SetTranslation(n * -reach);
        const TopoDS_Shape low = BRepBuilderAPI_Transform(x.Current(), back, Standard_True).Shape();
        walls.Append(BRepPrimAPI_MakePrism(low, n * (2 * reach)).Shape());
      }
    }
    if (walls.IsEmpty()) return Body();

    BRepAlgoAPI_Splitter split;
    TopTools_ListOfShape args;
    args.Append(base.shape());
    split.SetArguments(args);
    split.SetTools(walls);
    split.Build(kernelProgress());
    if (!split.IsDone() || split.HasErrors()) return Body();

    // The faces to draft, as they are after the parting.
    std::vector<TopoDS_Shape> pieces;
    for (const auto& f : wanted) {
      const TopTools_ListOfShape& m = split.Modified(f);
      if (m.IsEmpty()) pieces.push_back(f);
      else for (TopTools_ListOfShape::Iterator it(m); it.More(); it.Next()) pieces.push_back(it.Value());
    }

    // Each original solid's parts, drafted where they hold a picked face and
    // joined to one another again.
    std::vector<std::unique_ptr<BRepOffsetAPI_DraftAngle>> drafts;
    std::vector<TopTools_IndexedMapOfShape> partFaces;
    std::vector<std::unique_ptr<BRepAlgoAPI_Fuse>> joins;
    std::vector<std::unique_ptr<ShapeUpgrade_UnifySameDomain>> unifies;
    std::vector<TopoDS_Shape> results;
    int added = 0;
    for (TopExp_Explorer ox(base.shape(), TopAbs_SOLID); ox.More(); ox.Next()) {
      std::vector<TopoDS_Shape> parts;
      const TopTools_ListOfShape& m = split.Modified(ox.Current());
      if (m.IsEmpty()) parts.push_back(ox.Current());
      else
        for (TopTools_ListOfShape::Iterator it(m); it.More(); it.Next())
          for (TopExp_Explorer sx(it.Value(), TopAbs_SOLID); sx.More(); sx.Next()) parts.push_back(sx.Current());
      std::vector<TopoDS_Shape> done;
      for (const auto& part : parts) {
        TopTools_IndexedMapOfShape mine;
        TopExp::MapShapes(part, TopAbs_FACE, mine);
        auto mk = std::make_unique<BRepOffsetAPI_DraftAngle>(part);
        int here = 0;
        for (const auto& p : pieces) {
          if (!mine.Contains(p)) continue;
          mk->Add(TopoDS::Face(p), pullDir, angle, neutral);
          if (!mk->AddDone()) { mk->Remove(TopoDS::Face(p)); continue; }
          ++here;
        }
        TopoDS_Shape now = part;
        if (here) {
          mk->Build(kernelProgress());
          if (!mk->IsDone() || mk->Shape().IsNull()) return Body();
          now = mk->Shape();
          added += here;
          drafts.push_back(std::move(mk));
          partFaces.push_back(mine);
        }
        done.push_back(now);
      }
      if (done.size() == 1) { results.push_back(done.front()); continue; }
      auto join = std::make_unique<BRepAlgoAPI_Fuse>();
      TopTools_ListOfShape a, t;
      a.Append(done.front());
      for (std::size_t i = 1; i < done.size(); ++i) t.Append(done[i]);
      join->SetArguments(a);
      join->SetTools(t);
      join->Build(kernelProgress());
      if (!join->IsDone() || join->HasErrors()) return Body();
      auto u = std::make_unique<ShapeUpgrade_UnifySameDomain>();
      results.push_back(unify(join->Shape(), *u));
      joins.push_back(std::move(join));
      unifies.push_back(std::move(u));
    }
    if (!added || results.empty()) return Body();
    // Whatever in the model is not a solid stays as it was.
    for (TopExp_Explorer sx(base.shape(), TopAbs_SHELL, TopAbs_SOLID); sx.More(); sx.Next()) results.push_back(sx.Current());
    for (TopExp_Explorer sx(base.shape(), TopAbs_FACE, TopAbs_SHELL); sx.More(); sx.Next()) results.push_back(sx.Current());
    TopoDS_Shape result = results.front();
    if (results.size() > 1) {
      BRep_Builder bld;
      TopoDS_Compound c;
      bld.MakeCompound(c);
      for (const auto& s : results) bld.Add(c, s);
      result = c;
    }
    if (!BRepCheck_Analyzer(result).IsValid()) return Body();

    HistoryChain chain;
    chain.steps.push_back(HistoryChain::of(split));
    chain.steps.push_back([&](const TopoDS_Shape& s, TopTools_ListOfShape& m) {
      for (std::size_t i = 0; i < drafts.size(); ++i)
        if (partFaces[i].Contains(s)) {
          if (drafts[i]->IsDeleted(s)) return false;
          m = drafts[i]->Modified(s);
          return true;
        }
      return true;
    });
    chain.steps.push_back([&](const TopoDS_Shape& s, TopTools_ListOfShape& m) {
      for (auto& j : joins) {
        if (j->IsDeleted(s)) return false;
        const TopTools_ListOfShape& now = j->Modified(s);
        if (!now.IsEmpty()) { m = now; return true; }
      }
      return true;
    });
    chain.steps.push_back([&](const TopoDS_Shape& s, TopTools_ListOfShape& m) {
      for (auto& u : unifies) {
        const Handle(BRepTools_History)& h = u->History();
        if (h.IsNull()) continue;
        if (h->IsRemoved(s)) return false;
        const TopTools_ListOfShape& now = h->Modified(s);
        if (!now.IsEmpty()) { m = now; return true; }
      }
      return true;
    });
    FeatureBuilder b(id);
    b.carry(base, chain, result);
    nameRest(b, id, result, 0x44524654ull);
    b.deriveLowerCells();
    return b.take();
  } catch (const Standard_Failure&) { return Body(); }
}
}  // namespace

std::vector<TopoDS_Edge> silhouetteEdges(const TopoDS_Face& face, const gp_Dir& dir) {
  std::vector<TopoDS_Edge> out;
  try {
    BRepAdaptor_Surface ad(face, Standard_False);
    if (ad.GetType() == GeomAbs_Plane) return out;
    Handle(Geom_Surface) surf = BRep_Tool::Surface(face);
    double fu0, fu1, fv0, fv1;
    BRepTools::UVBounds(face, fu0, fu1, fv0, fv1);
    // A little past the face, where the surface goes on, so the curves cross
    // its boundary and split it cleanly -- except round a direction the face
    // closes on itself, where the grid wraps instead.
    double su0, su1, sv0, sv1;
    surf->Bounds(su0, su1, sv0, sv1);
    const bool wrapU = surf->IsUPeriodic() && std::fabs((fu1 - fu0) - surf->UPeriod()) < 1e-6;
    const bool wrapV = surf->IsVPeriodic() && std::fabs((fv1 - fv0) - surf->VPeriod()) < 1e-6;
    const double PU = wrapU ? surf->UPeriod() : 0, PV = wrapV ? surf->VPeriod() : 0;
    const double mu = 0.08 * (fu1 - fu0), mv = 0.08 * (fv1 - fv0);
    const double u0 = wrapU ? fu0 : surf->IsUPeriodic() ? fu0 - mu : std::max(su0, fu0 - mu);
    const double u1 = wrapU ? fu1 : surf->IsUPeriodic() ? fu1 + mu : std::min(su1, fu1 + mu);
    const double v0 = wrapV ? fv0 : surf->IsVPeriodic() ? fv0 - mv : std::max(sv0, fv0 - mv);
    const double v1 = wrapV ? fv1 : surf->IsVPeriodic() ? fv1 + mv : std::min(sv1, fv1 + mv);
    const int n = 64;
    auto value = [&](double u, double v, bool& ok) {
      GeomLProp_SLProps pr(surf, u, v, 1, 1e-9);
      ok = pr.IsNormalDefined();
      return ok ? gp_Vec(pr.Normal()).Dot(gp_Vec(dir)) : 0.0;
    };
    // Node values; a wrapped direction has n distinct nodes, else n + 1.
    const int NU = wrapU ? n : n + 1, NV = wrapV ? n : n + 1;
    std::vector<double> f(std::size_t(NU * NV));
    std::vector<char> good(f.size());
    double most = 0;
    auto U = [&](int i) { return u0 + (u1 - u0) * i / n; };
    auto V = [&](int j) { return v0 + (v1 - v0) * j / n; };
    auto wi = [&](int i) { return wrapU ? ((i % n) + n) % n : i; };
    auto wj = [&](int j) { return wrapV ? ((j % n) + n) % n : j; };
    for (int i = 0; i < NU; ++i)
      for (int j = 0; j < NV; ++j) {
        bool ok;
        const double x = value(U(i), V(j), ok);
        f[std::size_t(i * NV + j)] = x;
        good[std::size_t(i * NV + j)] = ok;
        if (ok) most = std::max(most, std::fabs(x));
      }
    if (most < 1e-6) return out;      // edge-on everywhere (a wall along the direction): nothing to split
    auto F = [&](int i, int j) { return f[std::size_t(wi(i) * NV + wj(j))]; };
    auto G = [&](int i, int j) { return good[std::size_t(wi(i) * NV + wj(j))] != 0; };
    // Marching squares: each cell's crossings, keyed by the grid edge they are on.
    // Key: (i, j, 0) the edge from (i,j) to (i+1,j); (i, j, 1) from (i,j) to (i,j+1).
    auto key = [&](int i, int j, int k) { return (wi(i) * (n + 1) + wj(j)) * 2 + k; };
    std::map<int, gp_Pnt2d> at;
    auto cross = [&](int i, int j, int k) -> bool {
      const int i2 = k == 0 ? i + 1 : i, j2 = k == 0 ? j : j + 1;
      if (!G(i, j) || !G(i2, j2)) return false;
      const double a = F(i, j), b = F(i2, j2);
      if ((a > 0) == (b > 0)) return false;
      const double t = a / (a - b);
      const int kk = key(i, j, k);
      if (!at.count(kk)) at[kk] = gp_Pnt2d(U(wi(i)) + (U(wi(i) + (i2 - i)) - U(wi(i))) * t, V(wj(j)) + (V(wj(j) + (j2 - j)) - V(wj(j))) * t);
      return true;
    };
    std::map<int, std::vector<int>> links;
    for (int i = 0; i < n; ++i)
      for (int j = 0; j < n; ++j) {
        std::vector<int> ks;
        if (cross(i, j, 0)) ks.push_back(key(i, j, 0));
        if (cross(i + 1, j, 1)) ks.push_back(key(i + 1, j, 1));
        if (cross(i, j + 1, 0)) ks.push_back(key(i, j + 1, 0));
        if (cross(i, j, 1)) ks.push_back(key(i, j, 1));
        if (ks.size() == 2) { links[ks[0]].push_back(ks[1]); links[ks[1]].push_back(ks[0]); }
        else if (ks.size() == 4) {      // a saddle: pair them up either way
          links[ks[0]].push_back(ks[1]); links[ks[1]].push_back(ks[0]);
          links[ks[2]].push_back(ks[3]); links[ks[3]].push_back(ks[2]);
        }
      }
    // Chains of crossings.
    std::set<int> used;
    BRepTopAdaptor_FClass2d inFace(face, 1e-7);
    for (const auto& [start, nb] : links) {
      if (used.count(start)) continue;
      // Walk to one end, then collect from there.
      int a = start, prev = -1;
      for (int guard = 0; guard < 100000; ++guard) {
        const auto& l = links[a];
        int next = -1;
        for (int x : l) if (x != prev) { next = x; break; }
        if (next < 0 || next == start) break;
        prev = a; a = next;
      }
      std::vector<gp_Pnt2d> chain;
      prev = -1;
      int cur = a;
      bool closed = false;
      for (int guard = 0; guard < 100000; ++guard) {
        used.insert(cur);
        chain.push_back(at[cur]);
        int next = -1;
        for (int x : links[cur]) if (x != prev && !used.count(x)) { next = x; break; }
        if (next < 0) {
          for (int x : links[cur]) if (x != prev && x == a && chain.size() > 2) closed = true;
          break;
        }
        prev = cur; cur = next;
      }
      if (chain.size() < 2) continue;
      // Across a wrapped seam the stored points jump a period: keep them running on.
      for (std::size_t q = 1; q < chain.size(); ++q) {
        double du = chain[q].X() - chain[q - 1].X(), dv = chain[q].Y() - chain[q - 1].Y();
        double x = chain[q].X(), y = chain[q].Y();
        if (PU > 0) while (std::fabs(du) > PU / 2) { x -= du > 0 ? PU : -PU; du = x - chain[q - 1].X(); }
        if (PV > 0) while (std::fabs(dv) > PV / 2) { y -= dv > 0 ? PV : -PV; dv = y - chain[q - 1].Y(); }
        chain[q].SetCoord(x, y);
      }
      // A loop that winds round a period is closed in space, not in (u, v):
      // its last step goes on to the first point a period along.
      if (closed && std::max(PU, PV) > 0) {
        gp_Pnt2d first = chain.front();
        double x = first.X(), y = first.Y();
        const gp_Pnt2d& last = chain.back();
        if (PU > 0) while (std::fabs(x - last.X()) > PU / 2) x += x < last.X() ? PU : -PU;
        if (PV > 0) while (std::fabs(y - last.Y()) > PV / 2) y += y < last.Y() ? PV : -PV;
        if (std::fabs(x - first.X()) > 1e-9 || std::fabs(y - first.Y()) > 1e-9) {
          chain.push_back(gp_Pnt2d(x, y));
          closed = false;
        }
      }
      // Onto the curve: a few Newton steps along the gradient of N.D.
      for (auto& p : chain) {
        for (int it = 0; it < 4; ++it) {
          bool ok1, ok2, ok3;
          const double h = 1e-6 * std::max(1.0, std::max(u1 - u0, v1 - v0));
          const double x = value(p.X(), p.Y(), ok1);
          const double gu = (value(p.X() + h, p.Y(), ok2) - x) / h, gv = (value(p.X(), p.Y() + h, ok3) - x) / h;
          const double g2 = gu * gu + gv * gv;
          if (!ok1 || !ok2 || !ok3 || g2 < 1e-24) break;
          p.SetCoord(p.X() - x * gu / g2, p.Y() - x * gv / g2);
        }
      }
      // Only what crosses the face itself.
      bool touches = false;
      for (const auto& p : chain) {
        double x = p.X(), y = p.Y();
        if (PU > 0) { while (x < fu0) x += PU; while (x > fu1) x -= PU; }
        if (PV > 0) { while (y < fv0) y += PV; while (y > fv1) y -= PV; }
        if (x >= fu0 - 1e-9 && x <= fu1 + 1e-9 && y >= fv0 - 1e-9 && y <= fv1 + 1e-9 && inFace.Perform(gp_Pnt2d(x, y)) == TopAbs_IN) { touches = true; break; }
      }
      if (!touches) continue;
      // Thin out points that ended up on top of each other.
      std::vector<gp_Pnt2d> pts;
      for (const auto& p : chain) if (pts.empty() || pts.back().Distance(p) > 1e-9) pts.push_back(p);
      if (closed && pts.size() > 2 && pts.front().Distance(pts.back()) < 1e-9) pts.pop_back();
      if (pts.size() < 2) continue;
      Handle(TColgp_HArray1OfPnt2d) arr = new TColgp_HArray1OfPnt2d(1, int(pts.size()));
      for (int i = 0; i < int(pts.size()); ++i) arr->SetValue(i + 1, pts[std::size_t(i)]);
      Geom2dAPI_Interpolate ip(arr, closed && pts.size() > 2 ? Standard_True : Standard_False, 1e-9);
      ip.Perform();
      if (!ip.IsDone()) continue;
      TopoDS_Edge e = BRepBuilderAPI_MakeEdge(ip.Curve(), surf).Edge();
      BRepLib::BuildCurves3d(e);
      out.push_back(e);
    }
  } catch (const Standard_Failure&) {}
  return out;
}

Body silhouetteSplit(FeatureId id, const Body& base, const gp_Dir& dir, bool intoBodies) {
  if (base.isNull()) return Body();
  try {
    TopTools_ListOfShape tools;
    for (TopExp_Explorer x(base.shape(), TopAbs_FACE); x.More(); x.Next())
      for (const auto& e : silhouetteEdges(TopoDS::Face(x.Current()), dir)) tools.Append(e);
    if (tools.IsEmpty()) return Body();
    BRepAlgoAPI_Splitter sp;
    TopTools_ListOfShape args;
    args.Append(base.shape());
    sp.SetArguments(args);
    sp.SetTools(tools);
    sp.Build(kernelProgress());
    if (!sp.IsDone() || sp.HasErrors()) return Body();
    // The edges themselves come back as loose pieces beside the solid: only
    // the solids (or, for a skin, the shells and faces) are the body.
    TopoDS_Shape out = sp.Shape();
    BRep_Builder bb;
    TopoDS_Compound keep;
    bb.MakeCompound(keep);
    int n = 0;
    for (TopExp_Explorer x(out, TopAbs_SOLID); x.More(); x.Next()) { bb.Add(keep, x.Current()); ++n; }
    if (!n) for (TopExp_Explorer x(out, TopAbs_SHELL); x.More(); x.Next()) { bb.Add(keep, x.Current()); ++n; }
    if (!n) for (TopExp_Explorer x(out, TopAbs_FACE, TopAbs_SHELL); x.More(); x.Next()) { bb.Add(keep, x.Current()); ++n; }
    if (!n) return Body();
    const TopoDS_Shape result = n == 1 ? TopoDS_Iterator(keep).Value() : TopoDS_Shape(keep);
    if (!intoBodies) {
      FeatureBuilder b(id);
      b.carry(base, sp, result);
      nameRest(b, id, result, 0x53494C48ull);
      b.deriveLowerCells();
      return b.take();
    }
    // Into bodies: each closed outline filled across the inside, and the
    // solid cut along those fills.
    TopTools_IndexedMapOfShape resultEdges;
    TopExp::MapShapes(result, TopAbs_EDGE, resultEdges);
    Handle(TopTools_HSequenceOfShape) loose = new TopTools_HSequenceOfShape();
    for (TopTools_ListOfShape::Iterator it(tools); it.More(); it.Next()) {
      TopTools_ListOfShape im = sp.Modified(it.Value());
      if (im.IsEmpty()) im.Append(it.Value());
      for (TopTools_ListOfShape::Iterator j(im); j.More(); j.Next())
        if (resultEdges.Contains(j.Value())) loose->Append(j.Value());
    }
    Handle(TopTools_HSequenceOfShape) wires;
    ShapeAnalysis_FreeBounds::ConnectEdgesToWires(loose, 1e-5, Standard_False, wires);
    // An outline that stops at a flat face lying along the direction (the
    // end of a cylinder on its side) is ambiguous there; it is closed across
    // that face by the straight line between the ends that reach it.
    {
      std::vector<gp_Pnt> ends;
      for (int i = 1; !wires.IsNull() && i <= wires->Length(); ++i) {
        const TopoDS_Wire w = TopoDS::Wire(wires->Value(i));
        if (BRep_Tool::IsClosed(w)) continue;
        TopoDS_Vertex v1, v2;
        TopExp::Vertices(w, v1, v2);
        if (!v1.IsNull()) ends.push_back(BRep_Tool::Pnt(v1));
        if (!v2.IsNull()) ends.push_back(BRep_Tool::Pnt(v2));
      }
      auto onFace = [&](const gp_Pnt& p, const TopoDS_Face& f) {
        BRepExtrema_DistShapeShape d(BRepBuilderAPI_MakeVertex(p).Vertex(), f);
        return d.IsDone() && d.Value() < 1e-5;
      };
      std::vector<char> used(ends.size(), 0);
      bool bridged = false;
      for (TopExp_Explorer x(result, TopAbs_FACE); x.More(); x.Next()) {
        const TopoDS_Face f = TopoDS::Face(x.Current());
        BRepAdaptor_Surface su(f);
        if (su.GetType() != GeomAbs_Plane || std::fabs(su.Plane().Axis().Direction().Dot(dir)) > 1e-6) continue;
        std::vector<std::size_t> here;
        for (std::size_t i = 0; i < ends.size(); ++i) if (!used[i] && onFace(ends[i], f)) here.push_back(i);
        if (here.size() != 2 || ends[here[0]].Distance(ends[here[1]]) < 1e-7) continue;
        loose->Append(BRepBuilderAPI_MakeEdge(ends[here[0]], ends[here[1]]).Edge());
        used[here[0]] = used[here[1]] = 1;
        bridged = true;
      }
      if (bridged) {
        wires.Nullify();
        ShapeAnalysis_FreeBounds::ConnectEdgesToWires(loose, 1e-5, Standard_False, wires);
      }
    }
    TopTools_ListOfShape fills;
    for (int i = 1; !wires.IsNull() && i <= wires->Length(); ++i) {
      const TopoDS_Wire w = TopoDS::Wire(wires->Value(i));
      if (!BRep_Tool::IsClosed(w)) continue;
      BRepBuilderAPI_MakeFace flat(w, Standard_True);
      if (flat.IsDone()) { fills.Append(flat.Face()); continue; }
      BRepFill_Filling fill;
      for (TopExp_Explorer e(w, TopAbs_EDGE); e.More(); e.Next()) fill.Add(TopoDS::Edge(e.Current()), GeomAbs_C0);
      fill.Build();
      if (fill.IsDone()) fills.Append(fill.Face());
    }
    if (fills.IsEmpty()) return Body();         // the outline never closes
    BRepAlgoAPI_Splitter cut;
    TopTools_ListOfShape a2;
    a2.Append(result);
    cut.SetArguments(a2);
    cut.SetTools(fills);
    cut.Build(kernelProgress());
    if (!cut.IsDone() || cut.HasErrors()) return Body();
    TopoDS_Compound solids;
    bb.MakeCompound(solids);
    int ns = 0;
    for (TopExp_Explorer x(cut.Shape(), TopAbs_SOLID); x.More(); x.Next()) { bb.Add(solids, x.Current()); ++ns; }
    if (ns < 2) return Body();
    HistoryChain chain;
    chain.steps.push_back(HistoryChain::of(sp));
    chain.steps.push_back(HistoryChain::of(cut));
    FeatureBuilder b(id);
    b.carry(base, chain, solids);
    nameRest(b, id, solids, 0x53494C42ull);
    b.deriveLowerCells();
    return b.take();
  } catch (const Standard_Failure&) { return Body(); }
}

std::vector<TopoDS_Shape> smallFeatureFaces(const TopoDS_Shape& shape, double filletMax, double holeMax) {
  std::vector<TopoDS_Shape> out;
  if (shape.IsNull()) return out;
  TopTools_IndexedDataMapOfShapeListOfShape ef;
  TopExp::MapShapesAndAncestors(shape, TopAbs_EDGE, TopAbs_FACE, ef);
  auto normalAt = [](const TopoDS_Face& f, double u, double v, gp_Pnt& p, gp_Vec& n) {
    BRepGProp_Face(f).Normal(u, v, p, n);
    return n.Magnitude() > 1e-12;
  };
  // Smooth across an edge: the two faces' normals agree at its middle.
  auto smoothAcross = [&](const TopoDS_Edge& e, const TopoDS_Face& a, const TopoDS_Face& b) {
    try {
      gp_Vec n[2];
      const TopoDS_Face fs[2] = {a, b};
      for (int i = 0; i < 2; ++i) {
        BRepAdaptor_Curve2d c(e, fs[i]);
        const gp_Pnt2d uv = c.Value(0.5 * (c.FirstParameter() + c.LastParameter()));
        gp_Pnt p;
        if (!normalAt(fs[i], uv.X(), uv.Y(), p, n[i])) return false;
      }
      return n[0].Normalized().Dot(n[1].Normalized()) > std::cos(2.0 * M_PI / 180);
    } catch (const Standard_Failure&) { return false; }
  };
  // A blend: tangent to at least two of the faces around it.
  auto isBlend = [&](const TopoDS_Face& f) {
    int smooth = 0;
    for (TopExp_Explorer x(f, TopAbs_EDGE); x.More(); x.Next()) {
      const int i = ef.FindIndex(x.Current());
      if (!i) continue;
      for (TopTools_ListOfShape::Iterator it(ef(i)); it.More(); it.Next())
        if (!it.Value().IsSame(f) && smoothAcross(TopoDS::Edge(x.Current()), f, TopoDS::Face(it.Value()))) { ++smooth; break; }
    }
    return smooth >= 2;
  };
  struct Cyl { TopoDS_Face face; gp_Ax1 axis; double r, span; bool concave; };
  std::vector<Cyl> cyls;
  for (TopExp_Explorer x(shape, TopAbs_FACE); x.More(); x.Next()) {
    const TopoDS_Face f = TopoDS::Face(x.Current());
    try {
      BRepAdaptor_Surface su(f);
      double u0, u1, v0, v1;
      BRepTools::UVBounds(f, u0, u1, v0, v1);
      if (su.GetType() == GeomAbs_Cylinder) {
        const gp_Cylinder cy = su.Cylinder();
        gp_Pnt p;
        gp_Vec n;
        if (!normalAt(f, 0.5 * (u0 + u1), 0.5 * (v0 + v1), p, n)) continue;
        // Concave when the outward normal points at the axis: a bore.
        const gp_Lin ax(cy.Axis());
        const gp_Vec toAxis(p, ElCLib::Value(ElCLib::Parameter(ax, p), ax));
        cyls.push_back({f, cy.Axis(), cy.Radius(), u1 - u0, n.Dot(toAxis) > 0});
      } else if (filletMax > 0 && su.GetType() == GeomAbs_Torus) {
        if (su.Torus().MinorRadius() <= filletMax + 1e-9 && isBlend(f)) out.push_back(f);
      } else if (filletMax > 0 && su.GetType() == GeomAbs_Sphere) {
        if (su.Sphere().Radius() <= filletMax + 1e-9 && isBlend(f)) out.push_back(f);
      }
    } catch (const Standard_Failure&) {}
  }
  for (std::size_t i = 0; i < cyls.size(); ++i) {
    const Cyl& c = cyls[i];
    // Every face of the same cylinder: together they make a hole when they
    // go all the way round.
    double span = 0;
    for (const Cyl& d : cyls)
      if (std::fabs(d.r - c.r) < 1e-7 && (d.axis.IsCoaxial(c.axis, 1e-7, 1e-7) || d.axis.IsCoaxial(c.axis.Reversed(), 1e-7, 1e-7))) span += d.span;
    const bool hole = c.concave && span >= 2 * M_PI - 1e-6;
    if (hole) {
      if (holeMax > 0 && 2 * c.r <= holeMax + 1e-9) out.push_back(c.face);
    } else if (filletMax > 0 && c.r <= filletMax + 1e-9 && isBlend(c.face)) {
      out.push_back(c.face);
    }
  }
  return out;
}

Body fullRound(FeatureId id, const Body& base, const std::vector<ElementKey>& faces) {
  if (base.isNull() || faces.empty()) return Body();
  try {
    TopTools_IndexedDataMapOfShapeListOfShape ef;
    TopExp::MapShapesAndAncestors(base.shape(), TopAbs_EDGE, TopAbs_FACE, ef);
    std::vector<ElementKey> edges;
    double radius = 1e300;
    for (const auto& fk : faces) {
      Resolved r = base.resolve(fk);
      if (r.conf == Confidence::Lost || r.shapes.empty()) return Body();
      const TopoDS_Face mid = TopoDS::Face(r.one());
      // Its flat neighbours, each with the edge they share with it.
      std::vector<std::pair<TopoDS_Face, TopoDS_Edge>> sides;
      for (TopExp_Explorer e(mid, TopAbs_EDGE); e.More(); e.Next()) {
        const int i = ef.FindIndex(e.Current());
        if (!i) continue;
        for (TopTools_ListIteratorOfListOfShape it(ef(i)); it.More(); it.Next())
          if (!it.Value().IsSame(mid) && BRepAdaptor_Surface(TopoDS::Face(it.Value())).GetType() == GeomAbs_Plane)
            sides.push_back({TopoDS::Face(it.Value()), TopoDS::Edge(e.Current())});
      }
      // The pair that face each other: the walls the round spans. Of several
      // such pairs, the pair nearest together -- a round spans the narrow
      // way. (The first pair found was taken: on the top of a thin wall that
      // could as well be its two ENDS, forty apart, as its two sides, by
      // whichever edge of the top the kernel listed first.) Equally near, the
      // pair whose edges' names come first.
      bool found = false;
      double nearest = 1e300;
      ElementKey ea, eb;
      for (std::size_t a = 0; a < sides.size(); ++a)
        for (std::size_t b2 = a + 1; b2 < sides.size(); ++b2) {
          const gp_Pln pa = BRepAdaptor_Surface(sides[a].first).Plane(), pb = BRepAdaptor_Surface(sides[b2].first).Plane();
          if (!pa.Axis().Direction().IsParallel(pb.Axis().Direction(), 1e-6)) continue;
          const double w = pa.Distance(pb.Location());
          if (w < 1e-6) continue;
          ElementKey ka, kb;
          if (!base.keyOf(sides[a].second, ka) || !base.keyOf(sides[b2].second, kb)) continue;
          if (kb < ka) std::swap(ka, kb);
          const bool same = found && std::fabs(w - nearest) <= 1e-9 * std::max(1.0, nearest);
          if (found && !same && w > nearest) continue;
          if (same && !(ka < ea || (!(ea < ka) && kb < eb))) continue;
          nearest = w;
          ea = ka;
          eb = kb;
          found = true;
        }
      if (!found) return Body();
      edges.push_back(ea);
      edges.push_back(eb);
      // Just under half the width: the round meets itself in a hair-thin
      // strip rather than in a seam OCCT cannot blend.
      radius = std::min(radius, nearest / 2 * 0.999);
    }
    return filletByKeys(id, base, edges, radius, false);
  } catch (const Standard_Failure&) { return Body(); }
}
}  // namespace fc
