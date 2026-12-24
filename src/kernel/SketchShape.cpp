#include <map>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <GCPnts_AbscissaPoint.hxx>
#include <Adaptor3d_Curve.hxx>
#include <BRepFill_CompatibleWires.hxx>
#include <TopTools_SequenceOfShape.hxx>
#include <GeomConvert.hxx>
#include <GeomConvert_ApproxCurve.hxx>
#include <Geom_TrimmedCurve.hxx>
#include <BSplCLib.hxx>
#include <TColgp_Array2OfPnt.hxx>
#include <TColgp_Array1OfVec.hxx>
#include <TColStd_HArray1OfReal.hxx>
#include <TColStd_HArray1OfBoolean.hxx>
#include <Geom_BSplineSurface.hxx>
#include <BRepBuilderAPI_Sewing.hxx>
#include <BRepBuilderAPI_MakeSolid.hxx>
#include <TopoDS_Solid.hxx>
#include <TopoDS_Shell.hxx>
#include <TopTools_IndexedDataMapOfShapeListOfShape.hxx>
#include <GeomAPI_Interpolate.hxx>
#include <GeomAPI_ProjectPointOnSurf.hxx>
#include <GeomAPI_ProjectPointOnCurve.hxx>
#include <TColgp_HArray1OfPnt.hxx>
#include <gp_Trsf.hxx>
#include <gp_Ax1.hxx>
#include <vector>
#include <memory>
#include <algorithm>
#include <TColStd_Array1OfInteger.hxx>
#include <TColStd_Array1OfReal.hxx>
#include <TColgp_Array1OfPnt.hxx>
#include <Geom_BSplineCurve.hxx>
#include <BRepAdaptor_CompCurve.hxx>
#include <BRepLib.hxx>
#include <gp_Pnt2d.hxx>
#include <gp_Dir2d.hxx>
#include <gp_Lin2d.hxx>
#include <GCE2d_MakeSegment.hxx>
#include <Geom2d_TrimmedCurve.hxx>
#include <Geom_ConicalSurface.hxx>
#include <Geom_CylindricalSurface.hxx>
#include <BRepOffsetAPI_MakePipeShell.hxx>
#include <BOPAlgo_Builder.hxx>
#include <BOPAlgo_Tools.hxx>
#include <TopTools_DataMapOfShapeInteger.hxx>
#include <mutex>
#include <cstring>
#include "SketchShape.hpp"
#include "Watch.hpp"
#include <Law_Linear.hxx>
#include <TopoDS_Vertex.hxx>
#include <BRep_Tool.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <GeomLProp_SLProps.hxx>
#include <BRepOffsetAPI_DraftAngle.hxx>
#include <BRepOffsetAPI_MakeOffset.hxx>
#include <gp_Ax3.hxx>
#include <TopoDS_Compound.hxx>
#include <BRep_Builder.hxx>
#include <Font_FontMgr.hxx>
#include <TColStd_SequenceOfHAsciiString.hxx>
#include <TCollection_HAsciiString.hxx>
#include <BRepAdaptor_Curve.hxx>
#include <BRepTools_WireExplorer.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <StdPrs_BRepTextBuilder.hxx>
#include <StdPrs_BRepFont.hxx>
#include "Features.hpp"
#include "Identity.inl"

#include <BRepAlgoAPI_Common.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepPrimAPI_MakeHalfSpace.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepBndLib.hxx>
#include <BRepOffsetAPI_ThruSections.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <BRepPrimAPI_MakeRevol.hxx>
#include <Bnd_Box.hxx>
#include <gp_Lin.hxx>
#include <GC_MakeArcOfCircle.hxx>
#include <ShapeUpgrade_UnifySameDomain.hxx>
#include <BRepTools.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>
#include <BRepClass_FaceClassifier.hxx>
#include <BRepGProp.hxx>
#include <GProp_GProps.hxx>
#include <gp_Circ.hxx>
#include <gp_Elips.hxx>
#include <gp_Pnt.hxx>
#include <gp_Vec.hxx>

#include <cmath>

namespace fc {
namespace {

constexpr double kTol = 1e-7;

gp_Pnt on(const gp_Pln& pl, double u, double v) {
  return pl.Location()
           .Translated(gp_Vec(pl.Position().XDirection()) * u)
           .Translated(gp_Vec(pl.Position().YDirection()) * v);
}

// Is `inner` wholly inside `outer`? Classify one point of `inner` against a
// face built from `outer`; the wires come from a single planar sketch, so
// they cannot partially overlap and one sample settles it.
bool wireInsideWire(const TopoDS_Wire& inner, const TopoDS_Wire& outer,
                    const gp_Pln& plane) {
  try {
    BRepBuilderAPI_MakeFace mf(plane, outer, Standard_True);
    if (!mf.IsDone()) return false;
    TopExp_Explorer ex(inner, TopAbs_VERTEX);
    if (!ex.More()) return false;
    const gp_Pnt p = BRep_Tool::Pnt(TopoDS::Vertex(ex.Current()));
    BRepClass_FaceClassifier fc(mf.Face(), p, 1e-6);
    return fc.State() == TopAbs_IN;
  } catch (...) { return false; }
}

struct Seg {
  sketch::EntityId owner;
  gp_Pnt a, b;
  bool   isArc = false;
  gp_Pnt mid;
};

// The flat face a profile bounds: its outline, less the loops inside it.
// Whichever way round each was drawn, a loop inside is a hole -- the outline
// decides which way the face looks, so a loop turned "against" it by rule
// would be a hole for an outline drawn one way and added area for the other.
TopoDS_Face faceOfProfile(const Profile& p) {
  BRepBuilderAPI_MakeFace mf(p.wire, Standard_True);
  if (!mf.IsDone()) return {};
  if (p.inner.empty()) return mf.Face();
  const Handle(Geom_Surface) surface = BRep_Tool::Surface(mf.Face());
  for (const auto& w : p.inner) {
    // As an outline of its own on that surface it comes back wound as an
    // outline; turned round, it is a hole.
    BRepBuilderAPI_MakeFace solo(surface, w, Standard_True);
    TopoDS_Wire hole = solo.IsDone() ? BRepTools::OuterWire(solo.Face()) : w;
    hole.Reverse();
    mf.Add(hole);
  }
  if (!mf.IsDone()) return {};
  return mf.Face();
}

}  // namespace

// A sketch spline as an OCCT curve on the plane: clamped when open (its ends
// on the end poles), periodic when closed.
Handle(Geom_BSplineCurve) sketchSplineCurve(const sketch::Sketch& s, sketch::EntityId id, const gp_Pln& plane) {
  std::vector<std::pair<double,double>> poles;
  std::vector<double> kv;
  std::vector<int> km;
  if (!s.splinePoles(id, poles) || poles.size() < 2 || !s.splineKnots(id, kv, km)) return nullptr;
  TColgp_Array1OfPnt cp(1, int(poles.size()));
  for (int i = 0; i < int(poles.size()); ++i)
    cp.SetValue(i + 1, on(plane, poles[std::size_t(i)].first, poles[std::size_t(i)].second));
  TColStd_Array1OfReal knots(1, int(kv.size()));
  TColStd_Array1OfInteger mult(1, int(km.size()));
  for (int i = 0; i < int(kv.size()); ++i) { knots.SetValue(i + 1, kv[std::size_t(i)]); mult.SetValue(i + 1, km[std::size_t(i)]); }
  return new Geom_BSplineCurve(cp, knots, mult, s.splineDegree(id), s.splineClosed(id) ? Standard_True : Standard_False);
}

namespace {

// One curve of the sketch as an edge on its plane.
struct Curve {
  TopoDS_Edge      edge;
  sketch::EntityId owner = 0;
  int              order = 0;     // where it comes in the sketch
  bool             loop = false;  // closed on itself: a circle, an ellipse, a closed spline
};

// Does the wire come back to where it started? A curve that closes nothing
// -- a centre mark, a line running in from a side -- comes back from the face
// builder as a wire of its own inside the region it lies in.
bool closes(const TopoDS_Wire& w) {
  TopTools_IndexedDataMapOfShapeListOfShape edgesAt;
  TopExp::MapShapesAndAncestors(w, TopAbs_VERTEX, TopAbs_EDGE, edgesAt);
  if (edgesAt.IsEmpty()) return false;
  for (int i = 1; i <= edgesAt.Extent(); ++i) {
    const TopoDS_Shape& v = edgesAt.FindKey(i);
    int ends = 0;
    for (TopTools_ListOfShape::Iterator it(edgesAt(i)); it.More(); it.Next()) {
      TopoDS_Vertex a, b;
      TopExp::Vertices(TopoDS::Edge(it.Value()), a, b);
      if (!a.IsNull() && a.IsSame(v)) ++ends;
      if (!b.IsNull() && b.IsSame(v)) ++ends;
    }
    if (ends < 2 || ends % 2) return false;
  }
  return true;
}

// The curves that are part of a closed chain: closed in themselves, or
// joined end to end with others all the way round. What is left out is what
// only divides: a line from side to side, a centre mark, a stray arc.
std::vector<Curve> closedChains(const std::vector<Curve>& curves) {
  std::vector<gp_Pnt> nodes;
  auto nodeOf = [&](const gp_Pnt& p) {
    for (std::size_t i = 0; i < nodes.size(); ++i) if (nodes[i].Distance(p) < 1e-6) return int(i);
    nodes.push_back(p);
    return int(nodes.size()) - 1;
  };
  std::vector<std::pair<int, int>> ends(curves.size(), {-1, -1});
  for (std::size_t i = 0; i < curves.size(); ++i) {
    if (curves[i].loop) continue;
    TopoDS_Vertex a, b;
    TopExp::Vertices(curves[i].edge, a, b);
    if (a.IsNull() || b.IsNull()) continue;
    ends[i] = {nodeOf(BRep_Tool::Pnt(a)), nodeOf(BRep_Tool::Pnt(b))};
  }
  std::vector<std::vector<std::pair<int, std::size_t>>> at(nodes.size());   // node -> (the node across, by which curve)
  for (std::size_t i = 0; i < curves.size(); ++i) {
    if (ends[i].first < 0) continue;
    at[std::size_t(ends[i].first)].push_back({ends[i].second, i});
    at[std::size_t(ends[i].second)].push_back({ends[i].first, i});
  }
  std::vector<Curve> out;
  std::vector<int> seen(nodes.size(), -1);
  std::vector<int> queue;
  for (std::size_t i = 0; i < curves.size(); ++i) {
    if (curves[i].loop) { out.push_back(curves[i]); continue; }
    if (ends[i].first < 0) continue;
    if (ends[i].first == ends[i].second) { out.push_back(curves[i]); continue; }
    // Round by some other way from one end to the other?
    queue.assign(1, ends[i].first);
    seen[std::size_t(ends[i].first)] = int(i);
    bool round = false;
    for (std::size_t q = 0; q < queue.size() && !round; ++q)
      for (const auto& [to, by] : at[std::size_t(queue[q])]) {
        if (by == i || seen[std::size_t(to)] == int(i)) continue;
        if (to == ends[i].second) { round = true; break; }
        seen[std::size_t(to)] = int(i);
        queue.push_back(to);
      }
    if (round) out.push_back(curves[i]);
  }
  return out;
}

// The closed regions the curves bound, each with the curves around it.
//
// The curves are cut where they cross or touch and every bounded face of the
// resulting drawing is a region -- so a line across a rectangle makes two,
// two overlapping circles make three, a rectangle with a circle in it is the
// plate with its hole and the disk, and a stray line or a side drawn twice
// changes nothing. Walking end to end from curve to curve, which this
// replaces, lost a loop whenever a third curve touched one of its corners.
//
// `whole` is false for the second look this takes at the closed chains alone
// (see step 3).
std::vector<Profile> regionsOf(const std::vector<Curve>& curves, const gp_Pln& plane, bool whole = true) {
  std::vector<Profile> out;
  if (curves.empty()) return out;
  try {
    // 1. Cut every curve at every other. `ownerOf` says which curve each
    //    piece is a piece of: the earliest drawn, where two lie on each other.
    TopoDS_Shape pieces;
    TopTools_DataMapOfShapeInteger ownerOf;
    auto claim = [&](const TopoDS_Shape& piece, int i) {
      if (!ownerOf.IsBound(piece)) ownerOf.Bind(piece, i);
      else if (curves[std::size_t(i)].order < curves[std::size_t(ownerOf.Find(piece))].order) ownerOf.ChangeFind(piece) = i;
    };
    if (curves.size() == 1) {
      pieces = curves.front().edge;
      claim(curves.front().edge, 0);
    } else {
      BOPAlgo_Builder cutter;
      for (const auto& cv : curves) cutter.AddArgument(cv.edge);
      cutter.SetRunParallel(Standard_False);
      cutter.SetFuzzyValue(1e-6);      // ends within a micron are one point, as they always were
      cutter.Perform();
      if (cutter.HasErrors()) return out;
      pieces = cutter.Shape();
      for (std::size_t i = 0; i < curves.size(); ++i) {
        const TopTools_ListOfShape& made = cutter.Modified(curves[i].edge);
        if (made.IsEmpty()) { if (!cutter.IsDeleted(curves[i].edge)) claim(curves[i].edge, int(i)); }
        else for (TopTools_ListOfShape::Iterator it(made); it.More(); it.Next()) claim(it.Value(), int(i));
      }
    }

    // 2. The faces of that drawing.
    TopoDS_Shape wires, faces;
    if (BOPAlgo_Tools::EdgesToWires(pieces, wires, Standard_True) != 0) return out;
    if (!BOPAlgo_Tools::WiresToFaces(wires, faces) || faces.IsNull()) return out;

    const gp_Vec up(plane.Axis().Direction());
    struct Found {
      Profile p;
      int first = 0;          // the earliest-drawn curve of its outline: what orders the regions
      bool firstLoop = false;
      gp_Pnt inside;          // a point just inside it
      TopoDS_Face filled;     // its outline with nothing taken out
      Bnd_Box box;
    };
    std::vector<Found> found;
    for (TopExp_Explorer fx(faces, TopAbs_FACE); fx.More(); fx.Next()) {
      const TopoDS_Face face = TopoDS::Face(fx.Current().Oriented(TopAbs_FORWARD));
      const TopoDS_Wire outline = BRepTools::OuterWire(face);
      if (outline.IsNull()) continue;
      // Which way the surface of this face looks: its wires keep the face on
      // their left seen from that side.
      BRepAdaptor_Surface surf(face);
      gp_Pnt at;
      gp_Vec du, dv;
      surf.D1(surf.FirstUParameter(), surf.FirstVParameter(), at, du, dv);
      const bool sameWay = du.Crossed(dv).Dot(up) > 0;

      Found f;
      f.p.wire = outline;
      int firstOrder = 1 << 30;
      bool haveInside = false;
      auto take = [&](const TopoDS_Wire& w, std::vector<sketch::EntityId>& owners, bool isOutline) {
        TopTools_IndexedMapOfShape edges;
        TopExp::MapShapes(w, TopAbs_EDGE, edges);
        for (int i = 1; i <= edges.Extent(); ++i) {
          const TopoDS_Edge e = TopoDS::Edge(edges(i));
          const Curve* from = ownerOf.IsBound(e) ? &curves[std::size_t(ownerOf.Find(e))] : nullptr;
          owners.push_back(from ? from->owner : 0);
          if (!from) continue;
          if (isOutline && from->order < firstOrder) { firstOrder = from->order; f.first = from->order; f.firstLoop = from->loop; }
          // The side of the curve this region lies on: left or right of the
          // way the curve itself runs, seen from above the sketch.
          BRepAdaptor_Curve ac(e);
          gp_Pnt mid;
          gp_Vec t;
          ac.D1(0.5 * (ac.FirstParameter() + ac.LastParameter()), mid, t);
          if (t.Magnitude() < 1e-12) continue;
          const bool alongWire = e.Orientation() == TopAbs_FORWARD;
          const bool onLeft = alongWire == sameWay;
          f.p.sides.push_back(std::uint64_t(from->owner) * 2 + (onLeft ? 0 : 1));
          if (!haveInside) {
            gp_Vec in = up.Crossed(t.Normalized());
            if (!onLeft) in.Reverse();
            f.inside = mid.Translated(in * 1e-5);
            haveInside = true;
          }
        }
      };
      take(outline, f.p.edgeOwners, true);
      for (TopExp_Explorer wx(face, TopAbs_WIRE); wx.More(); wx.Next()) {
        if (wx.Current().IsSame(outline)) continue;
        const TopoDS_Wire hole = TopoDS::Wire(wx.Current());
        // A curve lying in the region that closes nothing is no hole in it.
        // Kept, it made a face no solid could be built from: a rectangle
        // with a centre mark in it would not extrude.
        if (!closes(hole)) continue;
        f.p.inner.push_back(hole);
        take(hole, f.p.innerOwners, false);
      }
      if (!haveInside) continue;
      std::sort(f.p.sides.begin(), f.p.sides.end());
      f.p.sides.erase(std::unique(f.p.sides.begin(), f.p.sides.end()), f.p.sides.end());
      BRepBndLib::Add(outline, f.box);
      {
        GProp_GProps g;
        BRepGProp::SurfaceProperties(face, g);
        const gp_Vec c(plane.Location(), g.CentreOfMass());
        f.p.cu = c.Dot(gp_Vec(plane.Position().XDirection()));
        f.p.cv = c.Dot(gp_Vec(plane.Position().YDirection()));
      }
      found.push_back(std::move(f));
    }

    // 3. How deep each sits: the outlines of how many other regions it is inside.
    for (auto& f : found) {
      for (auto& g : found) {
        if (&f == &g || g.box.IsOut(f.inside)) continue;
        if (g.filled.IsNull()) {
          BRepBuilderAPI_MakeFace mf(plane, g.p.wire, Standard_True);
          if (!mf.IsDone()) continue;
          g.filled = mf.Face();
        }
        BRepClass_FaceClassifier where(g.filled, f.inside, 1e-7);
        if (where.State() == TopAbs_IN) ++f.p.depth;
      }
    }
    //    A curve that only divides -- a line across a plate, through its
    //    hole -- leaves no one region whose outline is round the two halves
    //    of the hole, and counted that way alone they came out as material:
    //    drawing the line filled the hole in. So the closed chains are looked
    //    at on their own as well, and a region is as deep as the part of that
    //    plainer drawing it lies in.
    if (whole) {
      const std::vector<Curve> chains = closedChains(curves);
      if (!chains.empty() && chains.size() < curves.size()) {
        const std::vector<Profile> plain = regionsOf(chains, plane, false);
        std::vector<TopoDS_Face> faces(plain.size());
        for (auto& f : found)
          for (std::size_t j = 0; j < plain.size(); ++j) {
            if (plain[j].depth <= f.p.depth) continue;
            if (faces[j].IsNull()) faces[j] = faceOfProfile(plain[j]);
            if (faces[j].IsNull()) continue;
            BRepClass_FaceClassifier where(faces[j], f.inside, 1e-7);
            if (where.State() == TopAbs_IN) f.p.depth = plain[j].depth;
          }
      }
    }

    // 4. In the order they were drawn: outlines made of lines and arcs first,
    //    then circles and other closed curves, each by its earliest curve.
    //    That is the order the walk gave, so a region picked by its place in
    //    a design saved before is still the same region.
    std::stable_sort(found.begin(), found.end(), [](const Found& a, const Found& b) {
      if (a.firstLoop != b.firstLoop) return !a.firstLoop;
      if (a.first != b.first) return a.first < b.first;
      if (a.p.depth != b.p.depth) return a.p.depth < b.p.depth;
      return a.p.sides < b.p.sides;
    });
    for (auto& f : found) out.push_back(std::move(f.p));
  } catch (const Standard_Failure&) { out.clear(); }
  return out;
}

struct Signature {
  std::uint64_t h = 0x50524F46ull;
  void add(std::uint64_t v) { h = hashCombine(h, v); }
  void add(double v) { std::uint64_t u; std::memcpy(&u, &v, sizeof u); h = hashCombine(h, u); }
  void add(const gp_Pnt& p) { add(p.X()); add(p.Y()); add(p.Z()); }
};

}  // namespace

std::vector<Profile> profilesOf(const sketch::Sketch& s, const gp_Pln& plane) {
  std::vector<Curve> curves;
  Signature sig;
  sig.add(plane.Location());
  sig.add(gp_Pnt(plane.Axis().Direction().XYZ()));
  sig.add(gp_Pnt(plane.Position().XDirection().XYZ()));
  const gp_Dir up = plane.Axis().Direction();
  const gp_Dir px = plane.Position().XDirection();

  int order = 0;
  for (const auto& e : s.entities()) {
    ++order;
    if (e.construction || e.centerline) continue;
    Curve cv;
    cv.owner = e.id;
    cv.order = order;
    try {
      if (e.type == sketch::GeomType::Line) {
        double x1,y1,x2,y2;
        if (!s.lineOf(e.id,x1,y1,x2,y2)) continue;
        if (std::hypot(x2-x1, y2-y1) < kTol) continue;
        cv.edge = BRepBuilderAPI_MakeEdge(on(plane,x1,y1), on(plane,x2,y2)).Edge();
        sig.add(std::uint64_t(1)); sig.add(x1); sig.add(y1); sig.add(x2); sig.add(y2);
      } else if (e.type == sketch::GeomType::Arc) {
        double sx,sy,ex,ey,cx,cy,r;
        if (!s.pointAt(e.id,0,sx,sy) || !s.pointAt(e.id,1,ex,ey)) continue;
        if (!s.circleOf(e.id,cx,cy,r)) continue;
        // Midpoint of the arc, used to pin which way round it goes.
        const double a0 = std::atan2(sy-cy, sx-cx);
        double a1 = std::atan2(ey-cy, ex-cx);
        while (a1 < a0) a1 += 2*M_PI;
        const double am = 0.5*(a0+a1);
        GC_MakeArcOfCircle mk(on(plane,sx,sy), on(plane, cx + r*std::cos(am), cy + r*std::sin(am)), on(plane,ex,ey));
        if (!mk.IsDone()) continue;
        cv.edge = BRepBuilderAPI_MakeEdge(mk.Value()).Edge();
        sig.add(std::uint64_t(2)); sig.add(sx); sig.add(sy); sig.add(ex); sig.add(ey); sig.add(cx); sig.add(cy);
      } else if (e.type == sketch::GeomType::Circle) {
        double cx,cy,r;
        if (!s.circleOf(e.id,cx,cy,r) || r < kTol) continue;
        cv.edge = BRepBuilderAPI_MakeEdge(gp_Circ(gp_Ax2(on(plane,cx,cy), up, px), r)).Edge();
        cv.loop = true;
        sig.add(std::uint64_t(3)); sig.add(cx); sig.add(cy); sig.add(r);
      } else if (e.type == sketch::GeomType::BSpline) {
        std::vector<std::pair<double,double>> poles;
        if (!s.splinePoles(e.id, poles) || poles.size() < 2) continue;
        // An open spline is CLAMPED: the first and last poles are interpolated,
        // so the curve's ends are where the user put them. An unclamped spline
        // would start somewhere near its first pole, which makes joining it to
        // a line impossible to reason about.
        Handle(Geom_BSplineCurve) crv = sketchSplineCurve(s, e.id, plane);
        if (crv.IsNull()) continue;
        cv.edge = BRepBuilderAPI_MakeEdge(crv).Edge();
        cv.loop = s.splineClosed(e.id);
        sig.add(std::uint64_t(4)); sig.add(std::uint64_t(cv.loop));
        for (int i = 1; i <= crv->NbPoles(); ++i) sig.add(crv->Pole(i));
        for (int i = 1; i <= crv->NbKnots(); ++i) { sig.add(crv->Knot(i)); sig.add(std::uint64_t(crv->Multiplicity(i))); }
        sig.add(std::uint64_t(crv->Degree()));
      } else if (e.type == sketch::GeomType::Ellipse) {
        double cx, cy, radMaj, radMin, ang;
        if (!s.ellipseOf(e.id, cx, cy, radMaj, radMin, ang)) continue;
        if (radMin < kTol || radMaj < kTol) continue;
        // The major axis lies in the sketch plane, rotated by `ang` from the
        // plane's own X.
        gp_Dir major = px;
        major.Rotate(gp_Ax1(on(plane, cx, cy), up), ang);
        cv.edge = BRepBuilderAPI_MakeEdge(gp_Elips(gp_Ax2(on(plane, cx, cy), up, major), radMaj, radMin)).Edge();
        cv.loop = true;
        sig.add(std::uint64_t(5)); sig.add(cx); sig.add(cy); sig.add(radMaj); sig.add(radMin); sig.add(ang);
      } else {
        continue;
      }
    } catch (...) { continue; }
    if (cv.edge.IsNull()) continue;
    sig.add(std::uint64_t(e.id));
    sig.add(std::uint64_t(order));
    curves.push_back(cv);
  }

  // The same sketch is asked for its regions many times over -- by every
  // feature built on it at every rebuild, and by the canvas -- so the answer
  // is kept for as long as the curves are where they were.
  std::vector<Profile> out;
  {
    static std::mutex guard;
    static std::map<std::uint64_t, std::vector<Profile>> kept;
    std::lock_guard<std::mutex> lock(guard);
    auto it = kept.find(sig.h);
    if (it == kept.end()) {
      if (kept.size() > 256) kept.clear();
      it = kept.emplace(sig.h, regionsOf(curves, plane)).first;
    }
    out = it->second;
  }

  std::vector<Profile> letters;
  // What the whole answer depends on: the loops, and each text as it stands.
  // With that unchanged, the answer below (letters as holes in what they stand
  // in, their middles as regions) is the one given last time, not worked out
  // again -- it is asked for at every frame.
  Signature whole;
  whole.add(sig.h);
  // Text: every letter is a region of its own, holes included. Letters are
  // added after the loops so the loops keep their indices. They do not change
  // how deep a loop is counted, but a letter standing in a region is a hole
  // in it (see the end of this function).
  //
  // Kept, like the loops above, for as long as the text is what and where it
  // was: laying a line of text out in a font and making faces of it is slow,
  // and it was done afresh at every call -- by the canvas at every change,
  // by every feature built on the sketch at every rebuild, and by the arrow
  // of an Extrude each time it was drawn.
  static std::mutex lettersGuard;
  static std::map<std::uint64_t, std::vector<Profile>> lettersKept;
  for (const auto& e : s.entities()) {
    if (e.type != sketch::GeomType::Text || e.construction) continue;
    // What the letters of this text depend on.
    Signature what;
    what.add(sig.h);                                    // the plane (and the curves, which a path is among)
    what.add(std::uint64_t(e.id));
    what.add(std::uint64_t(letters.size()));            // their names count on from the letters before
    what.add(std::uint64_t(std::hash<std::string>{}(e.text + '\x1f' + e.font)));
    what.add(e.textHeight); what.add(e.textAngle);
    what.add(std::uint64_t(e.bold * 2 + e.italic + 4 * e.textAlign + 16 * e.textVAlign + 64 * (e.textFlip ? 1 : 0)));
    what.add(std::uint64_t(e.textPath));
    {
      double ax = 0, ay = 0;
      s.pointAt(e.id, 0, ax, ay);
      what.add(ax); what.add(ay);
      double bx0 = 0, by0 = 0, bx1 = 0, by1 = 0, up = 0;
      if (s.textBoxOf(e.id, bx0, by0, bx1, by1, up)) { what.add(bx0); what.add(by0); what.add(bx1); what.add(by1); what.add(up); }
      // A path that is a guide line is not among the curves hashed above.
      if (e.textPath)
        for (const auto& q : polylineOf(s, e.textPath)) { what.add(q.first); what.add(q.second); }
    }
    whole.add(what.h);
    {
      std::lock_guard<std::mutex> lock(lettersGuard);
      const auto kept = lettersKept.find(what.h);
      if (kept != lettersKept.end()) {
        for (const Profile& pr : kept->second) letters.push_back(pr);
        continue;
      }
    }
    const std::size_t firstOfThis = letters.size();
    const TopoDS_Shape ts = textShape(s, e.id, plane);
    if (ts.IsNull()) continue;
    std::uint64_t nth = 0;         // which letter of this text
    for (TopExp_Explorer f(ts, TopAbs_FACE); f.More(); f.Next()) {
      const TopoDS_Face face = TopoDS::Face(f.Current());
      Profile pr;
      pr.wire = BRepTools::OuterWire(face);
      if (pr.wire.IsNull()) continue;
      TopTools_IndexedMapOfShape edges;
      TopExp::MapShapes(pr.wire, TopAbs_EDGE, edges);
      for (int i = 1; i <= edges.Extent(); ++i)
        pr.edgeOwners.push_back(hashCombine(e.id, std::uint64_t(letters.size() * 1000 + i)));
      // Numbered on through every hole of the letter: a B has two, and
      // numbered from one in each, the walls of the second took the names of
      // the first.
      int holeEdge = 0;
      for (TopExp_Explorer w(face, TopAbs_WIRE); w.More(); w.Next()) {
        if (w.Current().IsSame(pr.wire)) continue;
        TopoDS_Wire hole = TopoDS::Wire(w.Current());
        hole.Reverse();
        pr.inner.push_back(hole);
        TopTools_IndexedMapOfShape he;
        TopExp::MapShapes(hole, TopAbs_EDGE, he);
        for (int i = 1; i <= he.Extent(); ++i)
          pr.innerOwners.push_back(hashCombine(e.id, std::uint64_t(letters.size() * 1000 + 500 + ++holeEdge)));
      }
      pr.textOwner = e.id;
      {
        GProp_GProps g;
        BRepGProp::SurfaceProperties(face, g);
        const gp_Vec c(plane.Location(), g.CentreOfMass());
        pr.cu = c.Dot(gp_Vec(plane.Position().XDirection()));
        pr.cv = c.Dot(gp_Vec(plane.Position().YDirection()));
      }
      pr.sides.push_back(hashCombine(hashCombine(0x4C455454ull, std::uint64_t(e.id)), nth++) * 2);
      letters.push_back(std::move(pr));
    }
    {
      std::lock_guard<std::mutex> lock(lettersGuard);
      if (lettersKept.size() > 128) lettersKept.clear();
      lettersKept[what.h] = std::vector<Profile>(letters.begin() + std::ptrdiff_t(firstOfThis), letters.end());
    }
  }

  static std::mutex wholeGuard;
  static std::map<std::uint64_t, std::vector<Profile>> wholeKept;
  if (!letters.empty()) {
    std::lock_guard<std::mutex> lock(wholeGuard);
    const auto kept = wholeKept.find(whole.h);
    if (kept != wholeKept.end()) return kept->second;
  }

  // A letter drawn inside a region is a hole in that region: a disc with a
  // word on it, extruded by its disc alone, comes out with the word cut
  // through it. (The letter is still a region of its own, and the text whole
  // still a pick: take the disc and the text together for a solid disc.) The
  // region is the innermost one the letter stands in. A letter's own holes --
  // the middle of an O -- are regions of their own (below).
  if (!letters.empty() && !out.empty()) {
    std::vector<TopoDS_Face> filled(out.size());
    for (const Profile& l : letters) {
      gp_Pnt on;
      bool have = false;
      for (TopExp_Explorer v(l.wire, TopAbs_VERTEX); v.More() && !have; v.Next()) {
        on = BRep_Tool::Pnt(TopoDS::Vertex(v.Current()));
        have = true;
      }
      if (!have) continue;
      int best = -1;
      for (std::size_t i = 0; i < out.size(); ++i) {
        if (out[i].textOwner != 0 || out[i].wire.IsNull()) continue;
        if (best >= 0 && out[i].depth <= out[std::size_t(best)].depth) continue;
        try {
          if (filled[i].IsNull()) {
            BRepBuilderAPI_MakeFace mf(plane, out[i].wire, Standard_True);
            if (!mf.IsDone()) continue;
            filled[i] = mf.Face();
          }
          BRepClass_FaceClassifier where(filled[i], on, 1e-7);
          if (where.State() == TopAbs_IN) best = int(i);
        } catch (const Standard_Failure&) {
        }
      }
      if (best < 0) continue;
      Profile& host = out[std::size_t(best)];
      host.inner.push_back(l.wire);
      host.innerOwners.insert(host.innerOwners.end(), l.edgeOwners.begin(), l.edgeOwners.end());
    }
  }

  // The enclosed middle of a letter -- inside an O, the two inside a B -- is a
  // region of its own: not part of the letter, not part of what the letter
  // stands in, and pickable by itself (to keep the middle of an O when a word
  // is cut through a plate, or to raise it). They come after every letter, so
  // no loop and no letter changes its place in the list.
  std::vector<Profile> middles;
  for (const Profile& l : letters) {
    std::size_t owner = 0;                       // where this hole's edges start in innerOwners
    for (std::size_t h = 0; h < l.inner.size(); ++h) {
      TopTools_IndexedMapOfShape edges;
      TopExp::MapShapes(l.inner[h], TopAbs_EDGE, edges);
      const std::size_t count = std::size_t(edges.Extent());
      Profile m;
      m.wire = l.inner[h];
      for (std::size_t i = 0; i < count && owner + i < l.innerOwners.size(); ++i)
        m.edgeOwners.push_back(l.innerOwners[owner + i]);
      owner += count;
      m.depth = l.depth + 1;
      const std::uint64_t letter = l.sides.empty() ? std::uint64_t(l.textOwner) : l.sides.front();
      m.sides.push_back(hashCombine(hashCombine(0x4D49444Cull, letter), std::uint64_t(h)) * 2);
      try {
        BRepBuilderAPI_MakeFace mf(plane, m.wire, Standard_True);
        if (!mf.IsDone()) continue;
        GProp_GProps g;
        BRepGProp::SurfaceProperties(mf.Face(), g);
        const gp_Vec c(plane.Location(), g.CentreOfMass());
        m.cu = c.Dot(gp_Vec(plane.Position().XDirection()));
        m.cv = c.Dot(gp_Vec(plane.Position().YDirection()));
      } catch (const Standard_Failure&) {
        continue;
      }
      middles.push_back(std::move(m));
    }
  }

  const bool lettered = !letters.empty();
  for (auto& l : letters) out.push_back(std::move(l));
  for (auto& m : middles) out.push_back(std::move(m));
  if (lettered) {
    std::lock_guard<std::mutex> lock(wholeGuard);
    if (wholeKept.size() > 64) wholeKept.clear();
    wholeKept[whole.h] = out;
  }
  return out;
}

std::vector<std::pair<double,double>> polylineOf(const sketch::Sketch& s, sketch::EntityId id) {
  std::vector<std::pair<double,double>> out;
  const sketch::Entity* e = s.entity(id);
  if (!e) return out;
  using sketch::GeomType;
  switch (e->type) {
    case GeomType::Line: {
      double a, b, c, d;
      if (s.lineOf(id, a, b, c, d)) out = {{a, b}, {c, d}};
      break;
    }
    case GeomType::Circle: {
      double cx, cy, r;
      if (!s.circleOf(id, cx, cy, r)) break;
      for (int i = 0; i <= 128; ++i)
        out.emplace_back(cx + r * std::cos(2 * M_PI * i / 128), cy + r * std::sin(2 * M_PI * i / 128));
      break;
    }
    case GeomType::Arc: {
      double cx, cy, sx, sy, ex, ey;
      if (!s.pointAt(id, 2, cx, cy) || !s.pointAt(id, 0, sx, sy) || !s.pointAt(id, 1, ex, ey)) break;
      const double r = std::hypot(sx - cx, sy - cy);
      const double a0 = std::atan2(sy - cy, sx - cx);
      double a1 = std::atan2(ey - cy, ex - cx);
      while (a1 <= a0) a1 += 2 * M_PI;
      const int n = std::max(8, int(64 * (a1 - a0) / M_PI));
      for (int i = 0; i <= n; ++i) {
        const double a = a0 + (a1 - a0) * i / n;
        out.emplace_back(cx + r * std::cos(a), cy + r * std::sin(a));
      }
      break;
    }
    case GeomType::Ellipse: {
      double cx, cy, ma, mi, ang;
      if (!s.ellipseOf(id, cx, cy, ma, mi, ang)) break;
      for (int i = 0; i <= 128; ++i) {
        const double t = 2 * M_PI * i / 128;
        out.emplace_back(cx + ma * std::cos(t) * std::cos(ang) - mi * std::sin(t) * std::sin(ang),
                         cy + ma * std::cos(t) * std::sin(ang) + mi * std::sin(t) * std::cos(ang));
      }
      break;
    }
    case GeomType::BSpline: {
      std::vector<std::pair<double,double>> poles;
      if (!s.splinePoles(id, poles) || poles.size() < 2) break;
      for (int si = 0, steps = 24 * int(poles.size()); si <= steps; ++si) {
        double x, y;
        if (s.splinePoint(id, double(si) / steps, x, y)) out.emplace_back(x, y);
      }
      break;
    }
    default: break;
  }
  return out;
}

namespace {

// One at a time through anything that reads a font or the outlines kept of
// one: the canvas asks at every frame, and a rebuild may be on another thread
// asking for the same letters. (A font object draws its glyphs into itself.)
// Taken before any narrower lock below.
std::recursive_mutex& textGuard() {
  static std::recursive_mutex m;
  return m;
}

Handle(StdPrs_BRepFont) fontFor(const sketch::Entity& e) {
  // The same text at the same size is the same font object: FreeType setup is
  // the slow part, and the glyph cache lives in the font.
  struct Key { std::string font; bool bold, italic; double h; };
  static std::vector<std::pair<Key, Handle(StdPrs_BRepFont)>> fonts;
  for (auto& f : fonts)
    if (f.first.font == e.font && f.first.bold == e.bold && f.first.italic == e.italic &&
        std::fabs(f.first.h - e.textHeight) < 1e-12) return f.second;
  Handle(StdPrs_BRepFont) font = new StdPrs_BRepFont();
  const Font_FontAspect aspect = e.bold && e.italic ? Font_FontAspect_BoldItalic
                               : e.bold              ? Font_FontAspect_Bold
                               : e.italic            ? Font_FontAspect_Italic
                                                     : Font_FontAspect_Regular;
  if (!font->FindAndInit(TCollection_AsciiString(e.font.c_str()), aspect, e.textHeight, Font_StrictLevel_Any))
    return Handle(StdPrs_BRepFont)();
  fonts.push_back({{e.font, e.bold, e.italic, e.textHeight}, font});
  if (fonts.size() > 16) fonts.erase(fonts.begin());
  return font;
}

// UTF-8 to code points; malformed bytes are skipped rather than trusted.
std::vector<char32_t> codePoints(const std::string& s) {
  std::vector<char32_t> out;
  for (std::size_t i = 0; i < s.size();) {
    const unsigned char c = static_cast<unsigned char>(s[i]);
    int n = c < 0x80 ? 1 : (c >> 5) == 6 ? 2 : (c >> 4) == 14 ? 3 : (c >> 3) == 30 ? 4 : 0;
    if (!n || i + std::size_t(n) > s.size()) { ++i; continue; }
    char32_t cp = n == 1 ? c : n == 2 ? (c & 0x1F) : n == 3 ? (c & 0x0F) : (c & 0x07);
    for (int k = 1; k < n; ++k) cp = (cp << 6) | (static_cast<unsigned char>(s[i + std::size_t(k)]) & 0x3F);
    out.push_back(cp);
    i += std::size_t(n);
  }
  return out;
}

// How far a text's letters reach, written from the origin along X and not
// turned: what a box has to hold. Kept by what shapes the letters -- the
// canvas asks at every frame.
bool textExtent(const sketch::Entity& e, double& x0, double& y0, double& x1, double& y1) {
  struct Entry { std::string key; double b[4] = {0, 0, 0, 0}; bool ok = false; };
  std::lock_guard<std::recursive_mutex> text(textGuard());
  static std::mutex guard;
  static std::vector<Entry> kept;
  const std::string key = e.text + '\x1f' + e.font + '\x1f' + std::to_string(e.textHeight) +
                          (e.bold ? "b" : "") + (e.italic ? "i" : "");
  std::lock_guard<std::mutex> lock(guard);
  const Entry* found = nullptr;
  for (const auto& k : kept) if (k.key == key) { found = &k; break; }
  if (!found) {
    Entry made;
    made.key = key;
    try {
      Handle(StdPrs_BRepFont) font = fontFor(e);
      if (!font.IsNull()) {
        StdPrs_BRepTextBuilder builder;
        TopoDS_Shape shape = builder.Perform(*font, NCollection_String(e.text.c_str()), gp_Ax3(),
                                             Graphic3d_HTA_LEFT);
        // By points along every outline: sixteen to a curve, the ends of a
        // straight. (The exact bounds of every curve of every letter took
        // the better part of a second for a line of text, and were asked for
        // afresh at each key typed in the Text dialog.)
        double lo[2] = {1e300, 1e300}, hi[2] = {-1e300, -1e300};
        if (!shape.IsNull()) {
          // (As the builder leaves it: an edge found by exploring carries
          // where its letter was put, so nothing has to be copied to read it.)
          for (TopExp_Explorer ex(shape, TopAbs_EDGE); ex.More(); ex.Next()) {
            BRepAdaptor_Curve c(TopoDS::Edge(ex.Current()));
            const double f = c.FirstParameter(), l = c.LastParameter();
            const int steps = c.GetType() == GeomAbs_Line ? 1 : 16;
            for (int i = 0; i <= steps; ++i) {
              const gp_Pnt q = c.Value(f + (l - f) * i / steps);
              lo[0] = std::min(lo[0], q.X()); hi[0] = std::max(hi[0], q.X());
              lo[1] = std::min(lo[1], q.Y()); hi[1] = std::max(hi[1], q.Y());
            }
          }
        }
        if (lo[0] <= hi[0] && lo[1] <= hi[1]) {
          made.b[0] = lo[0]; made.b[1] = lo[1]; made.b[2] = hi[0]; made.b[3] = hi[1];
          made.ok = true;
        }
      }
    } catch (const Standard_Failure&) {}
    if (kept.size() > 64) kept.erase(kept.begin());
    kept.push_back(made);
    found = &kept.back();
  }
  x0 = found->b[0]; y0 = found->b[1]; x1 = found->b[2]; y1 = found->b[3];
  return found->ok;
}

// A text in a box: where its baseline starts and which way it runs, so that
// the letters sit at the side of the box (or in the middle of it) that was
// asked for. False for a text with no box to stand in.
bool boxedPlace(const sketch::Sketch& s, const sketch::Entity& e, double& x, double& y, double& angle) {
  double ax, ay, bx, by, up, x0, y0, x1, y1;
  if (e.textBox.empty() || !s.textBoxOf(e.id, ax, ay, bx, by, up)) return false;
  if (!textExtent(e, x0, y0, x1, y1)) return false;
  const double wide = std::hypot(bx - ax, by - ay);
  const double cx = (bx - ax) / wide, sx = (by - ay) / wide;
  const double across = e.textAlign == 1 ? wide / 2 - (x0 + x1) / 2 : e.textAlign == 2 ? wide - x1 : -x0;
  const double upward = e.textVAlign == 1 ? up / 2 - (y0 + y1) / 2 : e.textVAlign == 2 ? up - y1 : -y0;
  x = ax + across * cx - upward * sx;
  y = ay + across * sx + upward * cx;
  angle = std::atan2(sx, cx);
  return true;
}

}  // namespace

std::vector<std::string> textFonts() {
  std::lock_guard<std::recursive_mutex> text(textGuard());
  std::vector<std::string> out;
  TColStd_SequenceOfHAsciiString names;
  Font_FontMgr::GetInstance()->GetAvailableFontsNames(names);
  for (int i = 1; i <= names.Length(); ++i) out.push_back(names.Value(i)->ToCString());
  return out;
}


bool textPlace(const sketch::Sketch& s, sketch::EntityId id, double& x, double& y, double& angle) {
  const sketch::Entity* e = s.entity(id);
  if (!e || e->type != sketch::GeomType::Text) return false;
  if (boxedPlace(s, *e, x, y, angle)) return true;
  s.pointAt(id, 0, x, y);
  angle = e->textAngle;
  return true;
}

bool textCorners(const sketch::Sketch& s, sketch::EntityId id, double corners[4][2]) {
  const sketch::Entity* e = s.entity(id);
  if (!e || e->type != sketch::GeomType::Text || e->text.empty()) return false;
  double x0, y0, x1, y1, x = 0, y = 0, angle = 0;
  if (!textExtent(*e, x0, y0, x1, y1)) return false;
  const bool boxed = boxedPlace(s, *e, x, y, angle);
  if (!boxed) {
    if (e->textPath && s.entity(e->textPath)) return false;       // on a path it has no one box
    s.pointAt(id, 0, x, y);
    angle = e->textAngle;
    // By its anchor the letters start at it, straddle it or end at it.
    const double shift = e->textAlign == 1 ? -(x0 + x1) / 2 : e->textAlign == 2 ? -x1 : 0;
    x0 += shift; x1 += shift;
  }
  const double ca = std::cos(angle), sa = std::sin(angle);
  const double lx[4] = {x0, x1, x1, x0}, ly[4] = {y0, y0, y1, y1};
  for (int i = 0; i < 4; ++i) {
    corners[i][0] = x + lx[i] * ca - ly[i] * sa;
    corners[i][1] = y + lx[i] * sa + ly[i] * ca;
  }
  return true;
}

bool unboxText(sketch::Sketch& s, sketch::EntityId id) {
  const sketch::Entity* e = s.entity(id);
  double x = 0, y = 0, angle = 0;
  if (!e || e->type != sketch::GeomType::Text || !boxedPlace(s, *e, x, y, angle)) return false;
  const sketch::Entity was = *e;
  // Whatever ties the anchor to the frame would pull it back to the corner.
  std::vector<sketch::ConstraintId> ties;
  for (const auto& c : s.constraints()) {
    if (std::find(c.operands.begin(), c.operands.end(), id) == c.operands.end()) continue;
    for (auto o : c.operands)
      if (std::find(was.textBox.begin(), was.textBox.end(), o) != was.textBox.end()) { ties.push_back(c.id); break; }
  }
  for (auto c : ties) s.removeConstraint(c);
  double ax = 0, ay = 0;
  s.pointAt(id, 0, ax, ay);
  s.setTextBox(id, {});
  s.transformEntities({id}, 0, 0, 0, 1, x - ax, y - ay);
  s.setTextProps(id, was.text, was.font, was.textHeight, angle, was.bold, was.italic);
  s.setTextLayout(id, 0, 0, false);
  return true;
}

TopoDS_Shape textShape(const sketch::Sketch& s, sketch::EntityId id, const gp_Pln& plane) {
  const sketch::Entity* e = s.entity(id);
  if (!e || e->type != sketch::GeomType::Text || e->text.empty()) return TopoDS_Shape();
  std::lock_guard<std::recursive_mutex> text(textGuard());
  double x = 0, y = 0;
  s.pointAt(id, 0, x, y);
  try {
    Handle(StdPrs_BRepFont) font = fontFor(*e);
    if (font.IsNull()) return TopoDS_Shape();
    const gp_Dir n = plane.Axis().Direction();
    auto path = e->textPath ? polylineOf(s, e->textPath) : std::vector<std::pair<double,double>>();
    // In a box the box places it, and a path is not followed.
    double turned = e->textAngle;
    const bool boxed = boxedPlace(s, *e, x, y, turned);
    if (boxed) path.clear();
    if (path.size() < 2) {
      gp_Dir xd = plane.Position().XDirection();
      xd.Rotate(gp_Ax1(on(plane, x, y), n), turned);
      const Graphic3d_HorizontalTextAlignment ha = boxed ? Graphic3d_HTA_LEFT
                                                 : e->textAlign == 1 ? Graphic3d_HTA_CENTER
                                                 : e->textAlign == 2 ? Graphic3d_HTA_RIGHT
                                                                     : Graphic3d_HTA_LEFT;
      StdPrs_BRepTextBuilder builder;
      TopoDS_Shape shape = builder.Perform(*font, NCollection_String(e->text.c_str()),
                                           gp_Ax3(on(plane, x, y), n, xd), ha);
      if (shape.IsNull()) return shape;
      // The builder puts the pen position in the shape's location; bake it in
      // so every consumer gets plain geometry.
      BRepBuilderAPI_Transform bake(shape, shape.Location().Transformation(), Standard_True);
      TopoDS_Shape out = bake.Shape();
      out.Location(TopLoc_Location());
      return out;
    }

    // Text on a path. The anchor is projected onto the curve, and the
    // baseline runs along the curve from there: each letter sits on the curve
    // at its own arc length, turned to the curve's direction at its middle.
    std::vector<double> at(path.size(), 0.0);
    double total = 0, s0 = 0;
    auto measure = [&] {
      at.assign(path.size(), 0.0);
      for (std::size_t i = 1; i < path.size(); ++i)
        at[i] = at[i - 1] + std::hypot(path[i].first - path[i - 1].first, path[i].second - path[i - 1].second);
      total = at.back();
      double best = 1e300;
      for (std::size_t i = 0; i + 1 < path.size(); ++i) {
        const double ax = path[i].first, ay = path[i].second;
        const double dx = path[i + 1].first - ax, dy = path[i + 1].second - ay;
        const double l2 = dx * dx + dy * dy;
        const double t = l2 > 1e-18 ? std::clamp(((x - ax) * dx + (y - ay) * dy) / l2, 0.0, 1.0) : 0.0;
        const double d = std::hypot(x - ax - t * dx, y - ay - t * dy);
        if (d < best) { best = d; s0 = at[i] + t * (at[i + 1] - at[i]); }
      }
    };
    measure();
    if (total < 1e-9) return TopoDS_Shape();
    auto sample = [&](double sArc, double& px, double& py, double& tx, double& ty) {
      sArc = std::clamp(sArc, 0.0, total);
      std::size_t i = std::size_t(std::upper_bound(at.begin(), at.end(), sArc) - at.begin());
      i = std::clamp<std::size_t>(i, 1, path.size() - 1);
      const double seg = at[i] - at[i - 1];
      const double t = seg > 1e-12 ? (sArc - at[i - 1]) / seg : 0.0;
      px = path[i - 1].first + t * (path[i].first - path[i - 1].first);
      py = path[i - 1].second + t * (path[i].second - path[i - 1].second);
      tx = path[i].first - path[i - 1].first; ty = path[i].second - path[i - 1].second;
      const double l = std::hypot(tx, ty);
      if (l > 1e-12) { tx /= l; ty /= l; } else { tx = 1; ty = 0; }
    };
    const auto cps = codePoints(e->text);
    std::vector<double> adv(cps.size());
    double width = 0;
    for (std::size_t i = 0; i < cps.size(); ++i) {
      adv[i] = font->AdvanceX(Standard_Utf32Char(cps[i]), i + 1 < cps.size() ? Standard_Utf32Char(cps[i + 1]) : 0);
      width += adv[i];
    }
    // Text reads left to right: a curve drawn the other way round (an arc is
    // always counter-clockwise, so one over the top runs right to left) is
    // walked backwards, which keeps the letters upright and on its outside.
    // Flip turns that choice over.
    {
      double ax, ay, bx, by, tx, ty;
      const double lead = e->textAlign == 1 ? width / 2 : e->textAlign == 2 ? width : 0;
      sample(s0 - lead, ax, ay, tx, ty);
      sample(s0 - lead + width, bx, by, tx, ty);
      double dx = bx - ax;
      if (std::fabs(dx) < 1e-9 * (1 + width)) dx = tx;     // a short text: the local direction
      if ((dx < 0) != e->textFlip) {
        std::reverse(path.begin(), path.end());
        measure();
      }
    }
    double pen = s0 - (e->textAlign == 1 ? width / 2 : e->textAlign == 2 ? width : 0);
    BRep_Builder bb;
    TopoDS_Compound all;
    bb.MakeCompound(all);
    bool any = false;
    for (std::size_t i = 0; i < cps.size(); ++i) {
      const TopoDS_Shape g = font->RenderGlyph(Standard_Utf32Char(cps[i]));
      if (!g.IsNull()) {
        double px, py, tx, ty, qx, qy;
        sample(pen, px, py, tx, ty);
        sample(pen + adv[i] / 2, qx, qy, tx, ty);   // direction at the letter's middle
        gp_Trsf place;
        // Glyph space -> sketch plane: rotate to the tangent, move to the pen.
        const gp_Pnt o = on(plane, px, py);
        const gp_Vec xd = gp_Vec(plane.Position().XDirection()) * tx + gp_Vec(plane.Position().YDirection()) * ty;
        place.SetTransformation(gp_Ax3(o, n, gp_Dir(xd)), gp_Ax3(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1), gp_Dir(1, 0, 0)));
        BRepBuilderAPI_Transform moved(g, place, Standard_True);
        bb.Add(all, moved.Shape());
        any = true;
      }
      pen += adv[i];
    }
    return any ? TopoDS_Shape(all) : TopoDS_Shape();
  } catch (const Standard_Failure&) {
    return TopoDS_Shape();
  }
}

std::vector<std::vector<std::pair<double,double>>> textOutlines(const sketch::Sketch& s,
                                                                 sketch::EntityId id) {
  using Loops = std::vector<std::vector<std::pair<double,double>>>;
  const sketch::Entity* e = s.entity(id);
  if (!e || e->type != sketch::GeomType::Text || e->text.empty()) return {};
  // The outline at the origin, unrotated, is cached by what shapes it; the
  // anchor and the angle are applied after. The painter asks every frame and
  // a drag moves the anchor every frame, so neither may cost a font render.
  struct Entry { std::string key; Loops loops; };
  std::lock_guard<std::recursive_mutex> text(textGuard());
  static std::vector<Entry> cache;
  double x = 0, y = 0, turned = e->textAngle;
  s.pointAt(id, 0, x, y);
  const bool boxed = boxedPlace(s, *e, x, y, turned);
  if (!boxed && e->textPath && s.entity(e->textPath)) {
    // On a path the shape depends on the path, so it is not cached.
    Loops loops;
    const TopoDS_Shape shape = textShape(s, id, gp_Pln());
    for (TopExp_Explorer w(shape, TopAbs_WIRE); w.More(); w.Next()) {
      std::vector<std::pair<double,double>> poly;
      for (BRepTools_WireExplorer ex(TopoDS::Wire(w.Current())); ex.More(); ex.Next()) {
        BRepAdaptor_Curve c(ex.Current());
        const bool rev = ex.Current().Orientation() == TopAbs_REVERSED;
        const double f = c.FirstParameter(), l = c.LastParameter();
        const int steps = c.GetType() == GeomAbs_Line ? 1 : 8;
        for (int i = 0; i < steps; ++i) {
          const gp_Pnt q = c.Value(rev ? l - (l - f) * i / steps : f + (l - f) * i / steps);
          poly.emplace_back(q.X(), q.Y());
        }
      }
      if (!poly.empty()) { poly.push_back(poly.front()); loops.push_back(std::move(poly)); }
    }
    return loops;
  }
  // In a box the letters are written from the left and the box places them.
  const int align = boxed ? 0 : e->textAlign;
  const std::string key = e->text + '\x1f' + e->font + '\x1f' + std::to_string(e->textHeight) +
                          (e->bold ? "b" : "") + (e->italic ? "i" : "") + char('0' + align);
  const Loops* base = nullptr;
  for (const auto& c : cache) if (c.key == key) { base = &c.loops; break; }
  if (!base) {
    sketch::Sketch probe;
    const auto t = probe.addText(0, 0, e->text, e->font, e->textHeight, 0, e->bold, e->italic);
    probe.setTextLayout(t, align, 0);
    Loops loops;
    const TopoDS_Shape shape = textShape(probe, t, gp_Pln());
    for (TopExp_Explorer w(shape, TopAbs_WIRE); w.More(); w.Next()) {
      std::vector<std::pair<double,double>> poly;
      for (BRepTools_WireExplorer ex(TopoDS::Wire(w.Current())); ex.More(); ex.Next()) {
        BRepAdaptor_Curve c(ex.Current());
        const bool rev = ex.Current().Orientation() == TopAbs_REVERSED;
        const double f = c.FirstParameter(), l = c.LastParameter();
        const int steps = c.GetType() == GeomAbs_Line ? 1 : 8;
        for (int i = 0; i < steps; ++i) {
          const double t2 = rev ? l - (l - f) * i / steps : f + (l - f) * i / steps;
          const gp_Pnt q = c.Value(t2);
          poly.emplace_back(q.X(), q.Y());
        }
      }
      if (!poly.empty()) { poly.push_back(poly.front()); loops.push_back(std::move(poly)); }
    }
    cache.push_back({key, std::move(loops)});
    if (cache.size() > 32) cache.erase(cache.begin());
    base = &cache.back().loops;
  }
  const double ca = std::cos(turned), sa = std::sin(turned);
  Loops out = *base;
  for (auto& loop : out)
    for (auto& q : loop) q = {x + q.first * ca - q.second * sa, y + q.first * sa + q.second * ca};
  return out;
}

Profile profileOfFace(const Body& body, const TopoDS_Face& face) {
  Profile p;
  try {
    const TopoDS_Wire outer = BRepTools::OuterWire(face);
    if (outer.IsNull()) return p;
    auto ownersOf = [&](const TopoDS_Wire& w, std::vector<sketch::EntityId>& out) {
      TopTools_IndexedMapOfShape edges;
      TopExp::MapShapes(w, TopAbs_EDGE, edges);
      for (int i = 1; i <= edges.Extent(); ++i) {
        ElementKey k;
        out.push_back(body.keyOf(edges(i), k) ? k.hash() : hashCombine(0x46414345ull, std::uint64_t(i)));
      }
    };
    p.wire = outer;
    ownersOf(outer, p.edgeOwners);
    for (TopExp_Explorer ex(face, TopAbs_WIRE); ex.More(); ex.Next()) {
      const TopoDS_Wire w = TopoDS::Wire(ex.Current());
      if (w.IsSame(outer)) continue;
      // pad() reverses an inner wire to make it a hole; a face's inner wires
      // already run that way, so they go in as the profile would have them.
      TopoDS_Wire asDrawn = w;
      asDrawn.Reverse();
      p.inner.push_back(asDrawn);
      ownersOf(w, p.innerOwners);
    }
  } catch (const Standard_Failure&) { p = Profile(); }
  return p;
}

Body pad(FeatureId id, const Profile& p, double height, const gp_Dir& dir, const PadOptions* names) {
  if (!p.ok() || std::fabs(height) < kTol) return Body();
  const std::uint64_t salt = names ? names->salt : 0;
  auto salted = [&](sketch::EntityId owner) {
    if (!salt) return false;
    return names->saltWalls || std::find(names->shared.begin(), names->shared.end(), owner) != names->shared.end();
  };
  try {
    // Inner loops are holes in the same face, so the prism comes out as one
    // solid with a bore rather than two solids sitting inside one another.
    const TopoDS_Face profile = faceOfProfile(p);
    if (profile.IsNull()) return Body();

    BRepPrimAPI_MakePrism mk(profile, gp_Vec(dir) * height);
    mk.Build(kernelProgress());
    if (!mk.IsDone()) return Body();

    ShapeUpgrade_UnifySameDomain u;
    TopoDS_Shape shape = unifySafely(mk.Shape(), u);
    if (!BRepCheck_Analyzer(shape).IsValid()) return Body();

    FeatureBuilder b(id);
    b.setShape(shape);
    // A face of the prism as it is once faces in one plane have been joined:
    // the walls two collinear strokes of a letter sweep are one wall, and it
    // is the wall of both. (Left to be named by what it looks like, it took
    // the same name as every wall parallel to it.)
    TopTools_IndexedMapOfShape finished;
    TopExp::MapShapes(shape, TopAbs_FACE, finished);
    auto asJoined = [&](const TopoDS_Shape& s) -> TopoDS_Shape {
      try {
        const Handle(BRepTools_History)& h = u.History();
        if (!h.IsNull() && !s.IsNull()) {
          if (h->IsRemoved(s)) return TopoDS_Shape();
          const TopTools_ListOfShape& m = h->Modified(s);
          if (!m.IsEmpty()) return m.First();
        }
      } catch (const Standard_Failure&) {}
      return s;
    };

    // Side walls: each is Generated by the sketch entity whose edge swept it.
    // That entity id is what survives re-dimensioning, so "the face made by
    // Line3" keeps meaning the same thing when d1 goes from 40 to 400.
    TopTools_IndexedMapOfShape profEdges;
    TopExp::MapShapes(profile, TopAbs_EDGE, profEdges);
    for (int i = 1; i <= profEdges.Extent(); ++i) {
      const TopoDS_Shape& pe = profEdges(i);
      sketch::EntityId owner = 0;
      const int nOuter = int(p.edgeOwners.size());
      if (i - 1 < nOuter) owner = p.edgeOwners[i - 1];
      else if (i - 1 - nOuter < int(p.innerOwners.size()))
        owner = p.innerOwners[i - 1 - nOuter];
      TopTools_ListOfShape gen;
      try {
        const TopTools_ListOfShape& g = mk.Generated(pe);
        for (TopTools_ListOfShape::Iterator it(g); it.More(); it.Next()) gen.Append(it.Value());
      } catch (...) {}
      int n = 0;
      for (TopTools_ListOfShape::Iterator it(gen); it.More(); it.Next(), ++n) {
        if (it.Value().ShapeType() != TopAbs_FACE) continue;
        const TopoDS_Shape wall = asJoined(it.Value());
        if (wall.IsNull() || !finished.Contains(wall)) continue;
        ElementKey k;
        k.feature = id; k.kind = Kind::Face; k.prov = Provenance::Generated;
        k.parent  = owner;
        k.seed    = hashCombine(owner, n == 0 ? 0 : geometricDiscriminator(it.Value()));
        if (salted(owner)) k.seed = hashCombine(k.seed, salt);
        b.bind(k, finished.FindKey(finished.FindIndex(wall)));
      }
    }

    // Caps: named by role, not by position.
    auto bindCap = [&](const TopoDS_Shape& s, std::uint64_t role) {
      if (s.IsNull() || s.ShapeType() != TopAbs_FACE) return;
      const TopoDS_Shape cap = asJoined(s);
      if (cap.IsNull() || !finished.Contains(cap)) return;
      ElementKey k;
      k.feature = id; k.kind = Kind::Face; k.prov = Provenance::Primitive;
      k.seed = salt ? hashCombine(salt, role) : role;
      b.bind(k, finished.FindKey(finished.FindIndex(cap)));
    };
    bindCap(mk.FirstShape(), 1000);   // start cap
    bindCap(mk.LastShape(),  1001);   // end cap

    // Anything the prism did not report: named from what it looks like
    // rather than left anonymous -- an unnamed face is unselectable, which
    // is worse than a weaker name -- and, where two look the same, each
    // from its place among them, so that no two share one.
    TopTools_IndexedMapOfShape all;
    TopExp::MapShapes(shape, TopAbs_FACE, all);
    std::vector<TopoDS_Shape> bare;
    for (int i = 1; i <= all.Extent(); ++i) {
      ElementKey existing;
      if (!b.body().keyOf(all(i), existing)) bare.push_back(all(i));
    }
    if (bare.size() > 1) sortByPlace(bare);
    for (const auto& f : bare) {
      ElementKey k;
      k.feature = id; k.kind = Kind::Face; k.prov = Provenance::Generated;
      k.seed = hashCombine(2000, geometricDiscriminator(f));
      if (salt) k.seed = hashCombine(k.seed, salt);
      for (std::uint64_t again = 1; b.body().resolve(k).conf == Confidence::Exact; ++again) k.seed = hashCombine(k.seed, again);
      b.bind(k, f);
    }

    b.deriveLowerCells();
    return b.take();
  } catch (const Standard_Failure&) { return Body(); }
}

Profile thinWall(const Profile& p, double t, int side) {
  Profile out;
  if (!p.ok() || t <= 0) return out;
  try {
    const TopoDS_Face base = BRepBuilderAPI_MakeFace(p.wire, Standard_True).Face();
    auto offsetFace = [&](double d) -> TopoDS_Face {
      if (std::fabs(d) < 1e-12) return base;
      BRepOffsetAPI_MakeOffset mo(base, GeomAbs_Intersection);
      mo.Perform(d);
      if (!mo.IsDone()) return TopoDS_Face();
      TopoDS_Wire w;
      for (TopExp_Explorer e(mo.Shape(), TopAbs_WIRE); e.More(); e.Next()) { w = TopoDS::Wire(e.Current()); break; }
      if (w.IsNull()) return TopoDS_Face();
      BRepBuilderAPI_MakeFace mf(w, Standard_True);
      return mf.IsDone() ? mf.Face() : TopoDS_Face();
    };
    const double outer = side == 0 ? 0 : side == 1 ? t : t / 2;
    const double inner = side == 0 ? -t : side == 1 ? 0 : -t / 2;
    const TopoDS_Face fo = offsetFace(outer), fi = offsetFace(inner);
    if (fo.IsNull() || fi.IsNull()) return out;
    BRepAlgoAPI_Cut cut(fo, fi, kernelProgress());
    if (!cut.IsDone()) return out;
    TopoDS_Face ring;
    for (TopExp_Explorer e(cut.Shape(), TopAbs_FACE); e.More(); e.Next()) { ring = TopoDS::Face(e.Current()); break; }
    if (ring.IsNull()) return out;
    out.wire = BRepTools::OuterWire(ring);
    // Each edge of the wall is a curve of the outline, where it was or moved
    // in or out by the thickness: it is that curve's, and says which side.
    // (Given the outline's owners in the outline's order and nothing for the
    // inside, every inner face of the wall had the one name "no curve" and
    // all but one of them had none once the wall met anything else.)
    TopTools_IndexedMapOfShape was;
    TopExp::MapShapes(p.wire, TopAbs_EDGE, was);
    auto ownerOf = [&](const TopoDS_Shape& edge, std::uint64_t side) -> sketch::EntityId {
      try {
        BRepAdaptor_Curve c(TopoDS::Edge(edge));
        const TopoDS_Vertex mid = BRepBuilderAPI_MakeVertex(c.Value(0.5 * (c.FirstParameter() + c.LastParameter())));
        int best = 0;
        double bestD = 1e300;
        for (int i = 1; i <= was.Extent(); ++i) {
          BRepExtrema_DistShapeShape gap(mid, was(i));
          if (gap.IsDone() && gap.Value() < bestD) { bestD = gap.Value(); best = i; }
        }
        if (!best || best - 1 >= int(p.edgeOwners.size())) return 0;
        const sketch::EntityId owner = p.edgeOwners[std::size_t(best - 1)];
        return bestD < 1e-6 ? owner : sketch::EntityId(hashCombine(owner, side));
      } catch (const Standard_Failure&) { return 0; }
    };
    auto ownersOf = [&](const TopoDS_Wire& w, std::uint64_t side, std::vector<sketch::EntityId>& owners) {
      TopTools_IndexedMapOfShape edges;
      TopExp::MapShapes(w, TopAbs_EDGE, edges);
      for (int i = 1; i <= edges.Extent(); ++i) owners.push_back(ownerOf(edges(i), side));
    };
    ownersOf(out.wire, 0x4F55544552ull, out.edgeOwners);
    for (TopExp_Explorer w(ring, TopAbs_WIRE); w.More(); w.Next()) {
      if (w.Current().IsSame(out.wire)) continue;
      TopoDS_Wire hole = TopoDS::Wire(w.Current());
      ownersOf(hole, 0x494E4E4552ull, out.innerOwners);
      hole.Reverse();
      out.inner.push_back(hole);
    }
    return out;
  } catch (const Standard_Failure&) { return Profile(); }
}

Body taperSides(FeatureId id, const Body& prism, const gp_Dir& dir, const gp_Pln& neutral, double angle) {
  if (prism.isNull() || std::fabs(angle) < 1e-12) return prism;
  try {
    BRepOffsetAPI_DraftAngle mk(prism.shape());
    int added = 0;
    for (TopExp_Explorer e(prism.shape(), TopAbs_FACE); e.More(); e.Next()) {
      const TopoDS_Face f = TopoDS::Face(e.Current());
      BRepAdaptor_Surface su(f);
      const double u = (su.FirstUParameter() + su.LastUParameter()) / 2;
      const double v = (su.FirstVParameter() + su.LastVParameter()) / 2;
      GeomLProp_SLProps pr(su.Surface().Surface(), u, v, 1, 1e-7);
      if (!pr.IsNormalDefined()) continue;
      // Side walls contain the extrusion direction; the caps face along it.
      if (std::fabs(gp_Vec(pr.Normal()).Dot(gp_Vec(dir))) > 1e-6) continue;
      mk.Add(f, dir, angle, neutral);
      if (!mk.AddDone()) { mk.Remove(f); continue; }
      ++added;
    }
    if (!added) return prism;
    mk.Build(kernelProgress());
    if (!mk.IsDone()) return Body();
    const TopoDS_Shape out = mk.Shape();
    if (out.IsNull() || !BRepCheck_Analyzer(out).IsValid()) return Body();
    FeatureBuilder b(id);
    b.carry(prism, mk, out);
    // Re-bind the prism's own names onto their drafted faces. The draft does
    // not report every face it tilts as "modified": each is asked for by
    // name, and one it will not own to is the nameless face of its kind
    // nearest where it was. (Asked only for what was "modified", a tapered
    // extrude came out with no name on any of its walls.)
    TopTools_IndexedMapOfShape made;
    TopExp::MapShapes(out, TopAbs_FACE, made);
    std::vector<std::pair<TopoDS_Shape, TopoDS_Shape>> went;       // a face as it was and as it is: all its names go there
    for (const auto& k : prism.keys()) {
      if (k.kind != Kind::Face || b.body().resolve(k).conf != Confidence::Lost) continue;
      const Resolved r = prism.resolve(k);
      if (r.conf != Confidence::Exact || r.shapes.empty()) continue;
      try {
        bool known = false;
        for (const auto& [was, is] : went)
          if (was.IsSame(r.one())) { b.bind(k, is); known = true; break; }
        if (known) continue;
        TopoDS_Shape now;
        try { now = mk.ModifiedShape(r.one()); } catch (const Standard_Failure&) { now.Nullify(); }
        ElementKey taken;
        if (now.IsNull() || !made.Contains(now) || b.body().keyOf(now, taken)) {
          now.Nullify();
          const GeomAbs_SurfaceType flat = BRepAdaptor_Surface(TopoDS::Face(r.one())).GetType();
          GProp_GProps g0;
          BRepGProp::SurfaceProperties(r.one(), g0);
          double bestD = 1e300;
          for (int i = 1; i <= made.Extent(); ++i) {
            if (b.body().keyOf(made(i), taken)) continue;
            // A flat wall stays flat; a round one becomes a cone.
            if ((BRepAdaptor_Surface(TopoDS::Face(made(i))).GetType() == GeomAbs_Plane) != (flat == GeomAbs_Plane)) continue;
            GProp_GProps g;
            BRepGProp::SurfaceProperties(made(i), g);
            const double d = g.CentreOfMass().Distance(g0.CentreOfMass());
            if (d < bestD) { bestD = d; now = made(i); }
          }
        } else {
          now = made.FindKey(made.FindIndex(now));
        }
        if (!now.IsNull()) { b.bind(k, now); went.push_back({r.one(), now}); }
      } catch (const Standard_Failure&) {}
    }
    b.deriveLowerCells();
    return b.take();
  } catch (const Standard_Failure&) { return Body(); }
}

Body padEx(FeatureId id, const Profile& p0, double height, const gp_Dir& dir, const PadOptions& o) {
  Profile p = p0;
  gp_Pnt start;
  try {
    if (o.startOffset.Magnitude() > 1e-12) {
      gp_Trsf t;
      t.SetTranslation(o.startOffset);
      p.wire = TopoDS::Wire(BRepBuilderAPI_Transform(p.wire, t, Standard_True).Shape());
      for (auto& w : p.inner) w = TopoDS::Wire(BRepBuilderAPI_Transform(w, t, Standard_True).Shape());
    }
    if (o.thin > 0) { p = thinWall(p, o.thin, o.thinSide); if (!p.ok()) return Body(); }
    TopExp_Explorer v(p.wire, TopAbs_VERTEX);
    if (v.More()) start = BRep_Tool::Pnt(TopoDS::Vertex(v.Current()));
  } catch (const Standard_Failure&) { return Body(); }
  Body b = pad(id, p, height, dir, &o);
  if (b.isNull() || std::fabs(o.taper) < 1e-12) return b;
  return taperSides(id, b, dir, gp_Pln(start, dir), o.taper);
}

Body padOnto(FeatureId id, const Body& base, const Profile& p, double height,
             bool doCut, const gp_Dir& dir) {
  Body tool = pad(id * 1000 + 1, p, height, dir);
  if (tool.isNull()) return Body();
  if (base.isNull()) return doCut ? Body() : tool;
  return doCut ? cut(id, base, tool) : fuse(id, base, tool);
}

// ------------------------------------------------------------------ revolve

namespace {

// Shared tail for prism and revol: unify, validate, then name what the
// algorithm generated from each profile edge. Pulled out because getting the
// naming right once matters more than avoiding a parameter.
template <class Algo>
Body finishSweep(FeatureId id, Algo& mk, const TopoDS_Face& profile,
                 const Profile& p) {
  if (!mk.IsDone()) return Body();

  ShapeUpgrade_UnifySameDomain u;
  TopoDS_Shape shape = unifySafely(mk.Shape(), u);
  if (!BRepCheck_Analyzer(shape).IsValid()) return Body();

  FeatureBuilder b(id);
  b.setShape(shape);

  TopTools_IndexedMapOfShape profEdges;
  TopExp::MapShapes(profile, TopAbs_EDGE, profEdges);
  const int nOuter = int(p.edgeOwners.size());
  for (int i = 1; i <= profEdges.Extent(); ++i) {
    sketch::EntityId owner = 0;
    if (i - 1 < nOuter) owner = p.edgeOwners[i - 1];
    else if (i - 1 - nOuter < int(p.innerOwners.size()))
      owner = p.innerOwners[i - 1 - nOuter];

    TopTools_ListOfShape gen;
    try {
      const TopTools_ListOfShape& g = mk.Generated(profEdges(i));
      for (TopTools_ListOfShape::Iterator it(g); it.More(); it.Next()) gen.Append(it.Value());
    } catch (...) {}
    int n = 0;
    for (TopTools_ListOfShape::Iterator it(gen); it.More(); it.Next(), ++n) {
      if (it.Value().ShapeType() != TopAbs_FACE) continue;
      ElementKey k;
      k.feature = id; k.kind = Kind::Face; k.prov = Provenance::Generated;
      k.parent  = owner;
      k.seed    = hashCombine(owner, n == 0 ? 0 : geometricDiscriminator(it.Value()));
      b.bind(k, it.Value());
    }
  }

  auto bindCap = [&](const TopoDS_Shape& s, std::uint64_t role) {
    if (s.IsNull() || s.ShapeType() != TopAbs_FACE) return;
    ElementKey k;
    k.feature = id; k.kind = Kind::Face; k.prov = Provenance::Primitive;
    k.seed = role;
    b.bind(k, s);
  };
  bindCap(mk.FirstShape(), 1000);
  bindCap(mk.LastShape(),  1001);

  // Anything unification merged, or the algorithm did not report: name it from
  // its own geometry. An unnamed face is unselectable, which is worse than a
  // weaker name.
  TopTools_IndexedMapOfShape all;
  TopExp::MapShapes(shape, TopAbs_FACE, all);
  for (int i = 1; i <= all.Extent(); ++i) {
    ElementKey existing;
    if (b.body().keyOf(all(i), existing)) continue;
    ElementKey k;
    k.feature = id; k.kind = Kind::Face; k.prov = Provenance::Generated;
    k.seed = hashCombine(2000, geometricDiscriminator(all(i)));
    b.bind(k, all(i));
  }

  b.deriveLowerCells();
  return b.take();
}

TopoDS_Face profileFace(const Profile& p, bool& ok) {
  ok = false;
  if (!p.ok()) return {};
  const TopoDS_Face face = faceOfProfile(p);
  ok = !face.IsNull();
  return face;
}

// A profile swept by `along`, which sweeps one loop of it into a solid (null
// when it cannot). The loops inside the profile are swept the same way and
// taken out: a ring swept along a path is a tube, not a rod.
template <class Along>
Body sweptWithBores(FeatureId id, const Profile& p, const TopoDS_Face& face, Along&& along) {
  auto outer = along(p.wire);
  if (!outer) return Body();
  Body body = finishSweep(id, *outer, face, p);
  if (body.isNull() || p.inner.empty()) return body;

  std::vector<std::unique_ptr<BRepOffsetAPI_MakePipeShell>> bores;
  TopTools_ListOfShape args, tools;
  args.Append(body.shape());
  for (const auto& w : p.inner) {
    auto bore = along(w);
    if (!bore) return Body();
    tools.Append(bore->Shape());
    bores.push_back(std::move(bore));
  }
  BRepAlgoAPI_Cut cut;
  cut.SetArguments(args);
  cut.SetTools(tools);
  cut.SetRunParallel(Standard_False);
  cut.Build(kernelProgress());
  if (!cut.IsDone() || cut.HasErrors()) return Body();
  const TopoDS_Shape shape = cut.Shape();
  if (shape.IsNull() || !BRepCheck_Analyzer(shape).IsValid()) return Body();

  FeatureBuilder b(id);
  b.carry(body, cut, shape);
  TopTools_IndexedMapOfShape made;
  TopExp::MapShapes(shape, TopAbs_FACE, made);
  auto nameIt = [&](const TopoDS_Shape& f, sketch::EntityId owner, int& n) {
    ElementKey existing;
    if (!made.Contains(f) || b.body().keyOf(f, existing)) return;
    ElementKey k;
    k.feature = id; k.kind = Kind::Face; k.prov = Provenance::Generated;
    k.parent  = owner;
    k.seed    = hashCombine(owner, n == 0 ? 0 : geometricDiscriminator(f));
    b.bind(k, f);
    ++n;
  };
  // The wall of each bore is named, like the outside, by the sketch curve
  // that swept it.
  std::size_t at = 0;
  for (std::size_t i = 0; i < p.inner.size(); ++i) {
    TopTools_IndexedMapOfShape edges;
    TopExp::MapShapes(p.inner[i], TopAbs_EDGE, edges);
    for (int j = 1; j <= edges.Extent(); ++j, ++at) {
      const sketch::EntityId owner = at < p.innerOwners.size() ? p.innerOwners[at] : 0;
      TopTools_ListOfShape swept;
      try {
        const TopTools_ListOfShape& g = bores[i]->Generated(edges(j));
        for (TopTools_ListOfShape::Iterator it(g); it.More(); it.Next()) swept.Append(it.Value());
      } catch (...) {}
      int n = 0;
      for (TopTools_ListOfShape::Iterator it(swept); it.More(); it.Next()) {
        if (it.Value().ShapeType() != TopAbs_FACE) continue;
        TopTools_ListOfShape now;
        try {
          const TopTools_ListOfShape& m = cut.Modified(it.Value());
          for (TopTools_ListOfShape::Iterator jt(m); jt.More(); jt.Next()) now.Append(jt.Value());
        } catch (...) {}
        if (now.IsEmpty()) now.Append(it.Value());
        for (TopTools_ListOfShape::Iterator jt(now); jt.More(); jt.Next()) nameIt(jt.Value(), owner, n);
      }
    }
  }
  for (int i = 1; i <= made.Extent(); ++i) {
    ElementKey existing;
    if (b.body().keyOf(made(i), existing)) continue;
    ElementKey k;
    k.feature = id; k.kind = Kind::Face; k.prov = Provenance::Generated;
    k.seed = hashCombine(2000, geometricDiscriminator(made(i)));
    b.bind(k, made(i));
  }
  b.deriveLowerCells();
  return b.take();
}

// A face a sweep or a loft made, and a number for what made it.
using SweptFace = std::pair<TopoDS_Shape, std::uint64_t>;

// The faces the algorithm says each edge of `section` swept, numbered by the
// section (`sectionNo`), the sketch curve the edge came from (or its place in
// the outline) and, where one edge made several faces along the way, which.
// Asked of the algorithm's own record, so the numbers do not depend on where
// a face ended up or how large it is.
template <class Maker>
void sweptBy(Maker& mk, const TopoDS_Shape& section, std::uint64_t sectionNo,
             const std::vector<sketch::EntityId>* owners, std::vector<SweptFace>& out) {
  TopTools_IndexedMapOfShape edges;
  TopExp::MapShapes(section, TopAbs_EDGE, edges);
  for (int i = 1; i <= edges.Extent(); ++i) {
    const std::uint64_t who = owners && i - 1 < int(owners->size()) ? std::uint64_t((*owners)[std::size_t(i - 1)]) : std::uint64_t(i);
    TopTools_ListOfShape gen;
    try {
      const TopTools_ListOfShape& g = mk.Generated(edges(i));
      for (TopTools_ListOfShape::Iterator it(g); it.More(); it.Next()) gen.Append(it.Value());
    } catch (...) {}
    std::uint64_t n = 0;
    for (TopTools_ListOfShape::Iterator it(gen); it.More(); it.Next()) {
      if (it.Value().ShapeType() != TopAbs_FACE) continue;
      out.push_back({it.Value(), hashCombine(hashCombine(sectionNo, who), n++)});
    }
  }
}

// Name those faces, where they are in the finished shape and have no name
// yet. `after` follows a face through whatever was done to the shape since.
void bindSwept(FeatureBuilder& b, FeatureId id, std::uint64_t salt, Provenance prov, const TopoDS_Shape& shape,
               const std::vector<SweptFace>& faces,
               const std::function<TopoDS_Shape(const TopoDS_Shape&)>& after = {}) {
  TopTools_IndexedMapOfShape in;
  TopExp::MapShapes(shape, TopAbs_FACE, in);
  for (const auto& [made, role] : faces) {
    if (made.IsNull()) continue;
    const TopoDS_Shape now = after ? after(made) : made;
    if (now.IsNull() || now.ShapeType() != TopAbs_FACE || !in.Contains(now)) continue;
    ElementKey taken;
    if (b.body().keyOf(now, taken)) continue;
    ElementKey k;
    k.feature = id; k.kind = Kind::Face; k.prov = prov;
    k.seed = hashCombine(salt, role);
    b.bind(k, now);
  }
}

// The faces a sweep closed its ends with, if it says which they are.
template <class Maker>
void sweptEnds(Maker& mk, std::vector<SweptFace>& out) {
  try {
    const TopoDS_Shape first = mk.FirstShape(), last = mk.LastShape();
    if (!first.IsNull() && first.ShapeType() == TopAbs_FACE) out.push_back({first, 1000});
    if (!last.IsNull() && last.ShapeType() == TopAbs_FACE) out.push_back({last, 1001});
  } catch (...) {}
}

}  // namespace

Body revolve(FeatureId id, const Profile& p, const gp_Ax1& axis, double angle) {
  if (std::fabs(angle) < 1e-9) return Body();
  try {
    bool ok = false;
    const TopoDS_Face profile = profileFace(p, ok);
    if (!ok) return Body();

    // A profile that straddles its own axis of revolution sweeps through
    // itself. OCCT will sometimes produce a self-intersecting solid that
    // passes IsDone(), so reject it up front rather than validating after.
    Bnd_Box bb;
    BRepBndLib::Add(profile, bb);
    if (!bb.IsVoid()) {
      double x1,y1,z1,x2,y2,z2; bb.Get(x1,y1,z1,x2,y2,z2);
      const gp_Pnt lo(x1,y1,z1), hi(x2,y2,z2);
      const gp_Lin ax(axis.Location(), axis.Direction());
      // If the box spans the axis line, the profile crosses it.
      if (ax.Distance(lo) > kTol && ax.Distance(hi) > kTol) {
        const gp_Pnt mid((x1+x2)/2,(y1+y2)/2,(z1+z2)/2);
        if (ax.Distance(mid) < kTol) return Body();
      }
    }

    BRepPrimAPI_MakeRevol mk(profile, axis, angle);
    mk.Build(kernelProgress());
    return finishSweep(id, mk, profile, p);
  } catch (const Standard_Failure&) { return Body(); }
}

Body revolveOnto(FeatureId id, const Body& base, const Profile& p,
                 const gp_Ax1& axis, double angle, bool doCut) {
  Body tool = revolve(id * 1000 + 2, p, axis, angle);
  if (tool.isNull()) return Body();
  if (base.isNull()) return doCut ? Body() : tool;
  return doCut ? cut(id, base, tool) : fuse(id, base, tool);
}

// --------------------------------------------------------------------- loft

Body loft(FeatureId id, const std::vector<Profile>& profiles, bool solid) {
  if (profiles.size() < 2) return Body();     // one section is not a loft
  try {
    BRepOffsetAPI_ThruSections mk(solid ? Standard_True : Standard_False);
    for (const auto& p : profiles) {
      if (!p.ok()) return Body();
      mk.AddWire(p.wire);
    }
    mk.Build(kernelProgress());
    if (!mk.IsDone()) return Body();

    ShapeUpgrade_UnifySameDomain u;
    TopoDS_Shape shape = unifySafely(mk.Shape(), u);
    if (!BRepCheck_Analyzer(shape).IsValid()) return Body();

    FeatureBuilder b(id);
    b.setShape(shape);
    // A loft's walls come from pairs of section edges, so there is no single
    // owning sketch entity. Name them from the FIRST section's edge where the
    // algorithm reports one, and geometrically otherwise.
    TopTools_IndexedMapOfShape firstEdges;
    TopExp::MapShapes(profiles.front().wire, TopAbs_EDGE, firstEdges);
    for (int i = 1; i <= firstEdges.Extent(); ++i) {
      sketch::EntityId owner = 0;
      if (i - 1 < int(profiles.front().edgeOwners.size()))
        owner = profiles.front().edgeOwners[i - 1];
      TopTools_ListOfShape gen;
      try {
        const TopTools_ListOfShape& g = mk.Generated(firstEdges(i));
        for (TopTools_ListOfShape::Iterator it(g); it.More(); it.Next()) gen.Append(it.Value());
      } catch (...) {}
      int n = 0;
      for (TopTools_ListOfShape::Iterator it(gen); it.More(); it.Next(), ++n) {
        if (it.Value().ShapeType() != TopAbs_FACE) continue;
        ElementKey k;
        k.feature = id; k.kind = Kind::Face; k.prov = Provenance::Generated;
        k.parent  = owner;
        k.seed    = hashCombine(owner, n == 0 ? 0 : geometricDiscriminator(it.Value()));
        b.bind(k, it.Value());
      }
    }
    // Its two ends, by which end they are: named from where they sat, the
    // end a section was moved to was a different face and whatever was built
    // on it was lost.
    {
      std::vector<SweptFace> ends;
      sweptEnds(mk, ends);
      bindSwept(b, id, 3000, Provenance::Generated, shape, ends, [&](const TopoDS_Shape& s) {
        const Handle(BRepTools_History)& h = u.History();
        if (h.IsNull()) return s;
        const TopTools_ListOfShape& m = h->Modified(s);
        return m.IsEmpty() ? s : m.First();
      });
    }
    TopTools_IndexedMapOfShape all;
    TopExp::MapShapes(shape, TopAbs_FACE, all);
    for (int i = 1; i <= all.Extent(); ++i) {
      ElementKey existing;
      if (b.body().keyOf(all(i), existing)) continue;
      ElementKey k;
      k.feature = id; k.kind = Kind::Face; k.prov = Provenance::Generated;
      k.seed = hashCombine(3000, geometricDiscriminator(all(i)));
      b.bind(k, all(i));
    }
    b.deriveLowerCells();
    return b.take();
  } catch (const Standard_Failure&) { return Body(); }
}


// ---------------------------------------------------------------- sweeping

TopoDS_Wire pathOf(const sketch::Sketch& s, const gp_Pln& plane,
                   const std::vector<sketch::EntityId>* only) {
  // profilesOf() returns only CLOSED loops, so an open path comes back empty
  // from it. A sweep path is usually open, which is why this exists.
  std::vector<TopoDS_Edge> edges;
  TopoDS_Edge ring;               // the first circle or ellipse: a path if nothing else is
  for (const auto& e : s.entities()) {
    if (only) { if (std::find(only->begin(), only->end(), e.id) == only->end()) continue; }
    else if (e.construction || e.centerline) continue;
    TopoDS_Edge edge;
    try {
      if (e.type == sketch::GeomType::Line) {
        double x1, y1, x2, y2;
        if (!s.lineOf(e.id, x1, y1, x2, y2)) continue;
        if (std::hypot(x2 - x1, y2 - y1) < Precision::Confusion()) continue;
        edge = BRepBuilderAPI_MakeEdge(on(plane, x1, y1), on(plane, x2, y2)).Edge();
      } else if (e.type == sketch::GeomType::Arc) {
        double cx, cy, sx, sy, ex, ey;
        if (!s.pointAt(e.id, 2, cx, cy)) continue;
        if (!s.pointAt(e.id, 0, sx, sy)) continue;
        if (!s.pointAt(e.id, 1, ex, ey)) continue;
        const double r = std::hypot(sx - cx, sy - cy);
        if (r < Precision::Confusion()) continue;
        double a0 = std::atan2(sy - cy, sx - cx);
        double a1 = std::atan2(ey - cy, ex - cx);
        if (a1 <= a0) a1 += 2 * M_PI;
        edge = BRepBuilderAPI_MakeEdge(
                   gp_Circ(gp_Ax2(on(plane, cx, cy), plane.Axis().Direction(),
                                  plane.XAxis().Direction()), r), a0, a1).Edge();
      } else if (e.type == sketch::GeomType::BSpline) {
        Handle(Geom_BSplineCurve) crv = sketchSplineCurve(s, e.id, plane);
        if (crv.IsNull()) continue;
        edge = BRepBuilderAPI_MakeEdge(crv).Edge();
      } else if (e.type == sketch::GeomType::Circle && ring.IsNull()) {
        double cx, cy, r;
        if (!s.circleOf(e.id, cx, cy, r) || r < Precision::Confusion()) continue;
        ring = BRepBuilderAPI_MakeEdge(gp_Circ(gp_Ax2(on(plane, cx, cy), plane.Axis().Direction(),
                                                      plane.XAxis().Direction()), r)).Edge();
        continue;
      } else if (e.type == sketch::GeomType::Ellipse && ring.IsNull()) {
        double cx, cy, radMaj, radMin, ang;
        if (!s.ellipseOf(e.id, cx, cy, radMaj, radMin, ang) || radMin < Precision::Confusion()) continue;
        gp_Dir major = plane.Position().XDirection();
        major.Rotate(gp_Ax1(on(plane, cx, cy), plane.Axis().Direction()), ang);
        ring = BRepBuilderAPI_MakeEdge(gp_Elips(gp_Ax2(on(plane, cx, cy), plane.Axis().Direction(), major), radMaj, radMin)).Edge();
        continue;
      } else {
        continue;
      }
    } catch (const Standard_Failure&) { continue; }
    if (!edge.IsNull()) edges.push_back(edge);
  }
  try {
    if (edges.empty()) {
      // A circle on its own is a closed path: a ring swept round it.
      if (ring.IsNull()) return TopoDS_Wire();
      BRepBuilderAPI_MakeWire round(ring);
      return round.IsDone() ? round.Wire() : TopoDS_Wire();
    }
    // Joined in whatever order they were drawn: a corner rounded after the
    // lines either side of it comes last in the sketch and second in the
    // path. Each curve is taken as soon as it touches what is joined so far.
    BRepBuilderAPI_MakeWire joined(edges.front());
    std::vector<TopoDS_Edge> rest(edges.begin() + 1, edges.end());
    bool more = true;
    while (more && !rest.empty()) {
      more = false;
      for (std::size_t i = 0; i < rest.size(); ++i) {
        // On a copy: an edge that does not touch leaves the maker in a failed
        // state that the next good one would paper over.
        BRepBuilderAPI_MakeWire trial(joined.Wire());
        trial.Add(rest[i]);
        if (!trial.IsDone() || trial.Error() != BRepBuilderAPI_WireDone) continue;
        joined = trial;
        rest.erase(rest.begin() + std::ptrdiff_t(i));
        more = true;
        break;
      }
    }
    // Curves picked by hand have to be one chain; a whole sketch gives the
    // chain its first curve is part of.
    if (!rest.empty() && only) return TopoDS_Wire();
    if (!joined.IsDone()) return TopoDS_Wire();
    // End to end, in the order the path runs.
    const TopoDS_Wire w = joined.Wire();
    BRepBuilderAPI_MakeWire ordered;
    int n = 0;
    for (BRepTools_WireExplorer x(w); x.More(); x.Next(), ++n) ordered.Add(x.Current());
    TopTools_IndexedMapOfShape all;
    TopExp::MapShapes(w, TopAbs_EDGE, all);
    return (ordered.IsDone() && n == all.Extent()) ? ordered.Wire() : w;
  } catch (const Standard_Failure&) { return TopoDS_Wire(); }
}

Body sweep(FeatureId id, const Profile& p, const TopoDS_Wire& path, bool frenet) {
  if (!p.ok() || path.IsNull()) return Body();
  try {
    bool faceOk = false;
    const TopoDS_Face face = profileFace(p, faceOk);
    if (!faceOk || face.IsNull()) return Body();

    auto along = [&](const TopoDS_Wire& section) {
      auto mk = std::make_unique<BRepOffsetAPI_MakePipeShell>(path);
      // The corrected frame keeps the profile's orientation stable along the
      // path. Frenet follows the path's own frame, which keeps a profile square
      // to a twisting path but spins it -- correct for a spring, wrong for a
      // handle, so it is the caller's choice and not a guess.
      mk->SetMode(frenet ? Standard_True : Standard_False);
      // At a sharp corner of the path the two legs are run on until they
      // meet. Left at the default, the profile is carried past the corner
      // without turning and the second leg comes out flat.
      mk->SetTransitionMode(BRepBuilderAPI_RightCorner);
      mk->Add(section, Standard_False, Standard_True);
      mk->Build(kernelProgress());
      if (!mk->IsDone() || !mk->MakeSolid() || mk->Shape().IsNull()) mk.reset();
      return mk;
    };
    return sweptWithBores(id, p, face, along);
  } catch (const Standard_Failure&) { return Body(); }
}

namespace {
// The part of an edge between two of its parameters, turned the way the edge
// is, with everything the edge knows about itself kept: its curve, and its
// place on the faces it borders. An edge made afresh from the curve alone has
// forgotten those faces, and a sweep along it can no longer be held to them.
TopoDS_Edge partOfEdge(const TopoDS_Edge& e, double a, double b) {
  double f, l;
  Handle(Geom_Curve) c = BRep_Tool::Curve(e, f, l);
  if (c.IsNull() || !(b - a > Precision::PConfusion())) return TopoDS_Edge();
  TopoDS_Edge part = TopoDS::Edge(e.EmptyCopied());
  part.Orientation(TopAbs_FORWARD);
  part.Closed(Standard_False);
  BRep_Builder bb;
  bb.Range(part, a, b);
  bb.Add(part, BRepBuilderAPI_MakeVertex(c->Value(a)).Vertex().Oriented(TopAbs_FORWARD));
  bb.Add(part, BRepBuilderAPI_MakeVertex(c->Value(b)).Vertex().Oriented(TopAbs_REVERSED));
  part.Orientation(e.Orientation());
  return part;
}
}  // namespace

TopoDS_Wire trimWire(const TopoDS_Wire& w, double fraction, bool keepFaces) {
  if (w.IsNull() || fraction >= 1 - 1e-12) return w;
  if (fraction <= 1e-9) return TopoDS_Wire();
  try {
    BRepAdaptor_CompCurve cc(w);
    double left = GCPnts_AbscissaPoint::Length(cc) * fraction;
    BRepBuilderAPI_MakeWire mw;
    for (BRepTools_WireExplorer x(w); x.More() && left > 1e-9; x.Next()) {
      const TopoDS_Edge e = x.Current();
      BRepAdaptor_Curve ac(e);
      const double len = GCPnts_AbscissaPoint::Length(ac);
      if (len <= left + 1e-9) { mw.Add(e); left -= len; continue; }
      // This edge is where the wire stops: keep its first `left` of length,
      // first in the wire's direction, which is backwards on a reversed edge.
      const bool rev = e.Orientation() == TopAbs_REVERSED;
      GCPnts_AbscissaPoint ap(ac, rev ? -left : left, rev ? ac.LastParameter() : ac.FirstParameter());
      if (!ap.IsDone()) break;
      double f, l;
      Handle(Geom_Curve) crv = BRep_Tool::Curve(e, f, l);
      if (crv.IsNull()) break;
      TopoDS_Edge part = keepFaces ? partOfEdge(e, rev ? ap.Parameter() : f, rev ? l : ap.Parameter())
                       : rev ? BRepBuilderAPI_MakeEdge(crv, ap.Parameter(), l).Edge()
                             : BRepBuilderAPI_MakeEdge(crv, f, ap.Parameter()).Edge();
      if (part.IsNull()) break;
      if (rev && !keepFaces) part.Reverse();
      mw.Add(part);
      left = 0;
    }
    return mw.IsDone() ? mw.Wire() : TopoDS_Wire();
  } catch (const Standard_Failure&) { return TopoDS_Wire(); }
}

// ------------------------------------------- a path picked from the body

namespace {
// Edges gathered into one wire: each is taken as soon as it touches an end of
// what is joined so far. Whatever cannot be joined on is left in `edges`.
TopoDS_Wire joinedOnto(std::vector<TopoDS_Edge>& edges) {
  if (edges.empty()) return TopoDS_Wire();
  BRepBuilderAPI_MakeWire joined(edges.front());
  edges.erase(edges.begin());
  for (bool more = true; more && !edges.empty();) {
    more = false;
    for (std::size_t i = 0; i < edges.size(); ++i) {
      // On a copy: an edge that does not touch leaves the maker in a failed
      // state (as in pathOf), and one that touches anywhere but at an end
      // would make a fork of it.
      BRepBuilderAPI_MakeWire trial(joined.Wire());
      trial.Add(edges[i]);
      if (!trial.IsDone() || trial.Error() != BRepBuilderAPI_WireDone) continue;
      joined = trial;
      edges.erase(edges.begin() + std::ptrdiff_t(i));
      more = true;
      break;
    }
  }
  return joined.IsDone() ? joined.Wire() : TopoDS_Wire();
}

// The edges of a wire in the order it runs.
std::vector<TopoDS_Edge> inOrder(const TopoDS_Wire& w) {
  std::vector<TopoDS_Edge> out;
  for (BRepTools_WireExplorer x(w); x.More(); x.Next()) out.push_back(x.Current());
  return out;
}

bool closedWire(const TopoDS_Wire& w) {
  TopoDS_Vertex first, last;
  TopExp::Vertices(w, first, last);
  return !first.IsNull() && first.IsSame(last);
}
}  // namespace

TopoDS_Wire pathOfEdges(const std::vector<TopoDS_Edge>& edges) {
  try {
    std::vector<TopoDS_Edge> rest;
    for (const TopoDS_Edge& e : edges) {
      if (e.IsNull() || BRep_Tool::Degenerated(e)) continue;
      // The same edge twice (picked whole and again as a piece) is one edge.
      if (std::none_of(rest.begin(), rest.end(), [&](const TopoDS_Edge& o) { return o.IsSame(e); })) rest.push_back(e);
    }
    const std::size_t all = rest.size();
    const TopoDS_Wire w = joinedOnto(rest);
    if (w.IsNull() || !rest.empty()) return TopoDS_Wire();
    // End to end, in the order the path runs. A wire that cannot be walked
    // from one end to the other through every edge is not one path.
    const std::vector<TopoDS_Edge> run = inOrder(w);
    if (run.size() != all) return TopoDS_Wire();
    BRepBuilderAPI_MakeWire ordered;
    for (const TopoDS_Edge& e : run) ordered.Add(e);
    return ordered.IsDone() ? ordered.Wire() : TopoDS_Wire();
  } catch (const Standard_Failure&) { return TopoDS_Wire(); }
}

TopoDS_Wire pathRound(const TopoDS_Face& face, const TopoDS_Shape& near) {
  try {
    const TopoDS_Wire outer = BRepTools::OuterWire(face);
    if (outer.IsNull()) return TopoDS_Wire();
    // A face that wraps right round has a seam in its boundary -- up one side
    // of it and back down the same line -- and where it closes to a point (a
    // cone's tip) that point counts as an edge as well. Neither is an edge of
    // the part. Without them what is left is the face's rims.
    std::vector<TopoDS_Edge> rimEdges;
    bool wraps = false;
    for (TopExp_Explorer x(outer, TopAbs_EDGE); x.More(); x.Next()) {
      const TopoDS_Edge e = TopoDS::Edge(x.Current());
      if (BRep_Tool::Degenerated(e) || BRep_Tool::IsClosed(e, face)) { wraps = true; continue; }
      rimEdges.push_back(e);
    }
    // The face's own boundary, as the face has it: the usual case.
    if (!wraps) return outer;
    std::vector<TopoDS_Wire> rims;
    while (!rimEdges.empty()) {
      const TopoDS_Wire rim = joinedOnto(rimEdges);
      if (!rim.IsNull()) rims.push_back(rim);
    }
    if (rims.size() == 1) return rims.front();
    if (rims.empty() || near.IsNull()) return TopoDS_Wire();
    // Two rims (or more): the one the profile was put at.
    TopoDS_Wire best;
    double least = 1e300;
    for (const TopoDS_Wire& rim : rims) {
      BRepExtrema_DistShapeShape d(near, rim);
      if (!d.IsDone() || d.NbSolution() < 1 || d.Value() >= least) continue;
      least = d.Value();
      best = rim;
    }
    return best;
  } catch (const Standard_Failure&) { return TopoDS_Wire(); }
}

namespace {
// The plane a profile is drawn in. False: its outline is not flat.
bool planeOf(const Profile& p, gp_Pln& plane) {
  BRepBuilderAPI_MakeFace flat(p.wire, Standard_True);
  if (!flat.IsDone()) return false;
  BRepAdaptor_Surface s(flat.Face());
  if (s.GetType() != GeomAbs_Plane) return false;
  plane = s.Plane();
  return true;
}

// Which way a path is going where one of its edges starts, or where it ends
// (and `where` that is).
gp_Vec goingAt(const TopoDS_Edge& e, bool atStart, gp_Pnt* where = nullptr) {
  BRepAdaptor_Curve c(e);
  const bool rev = e.Orientation() == TopAbs_REVERSED;
  gp_Pnt at;
  gp_Vec t;
  c.D1(atStart != rev ? c.FirstParameter() : c.LastParameter(), at, t);
  if (where) *where = at;
  if (t.Magnitude() < 1e-12) return gp_Vec();
  return rev ? -t.Normalized() : t.Normalized();
}

// Where a path passes a profile -- through it, or as near as it comes: the
// edge that point is on and the edge's parameter there.
bool whereOn(const TopoDS_Wire& path, const std::vector<TopoDS_Edge>& edges, const Profile& p, std::size_t& on, double& param) {
  TopoDS_Shape section = p.wire;
  if (BRepBuilderAPI_MakeFace flat(p.wire, Standard_True); flat.IsDone()) section = flat.Face();
  BRepExtrema_DistShapeShape nearest(section, path);
  if (!nearest.IsDone() || nearest.NbSolution() < 1) return false;
  const gp_Pnt at = nearest.PointOnShape2(1);
  double best = 1e300;
  for (std::size_t i = 0; i < edges.size(); ++i) {
    double f, l;
    Handle(Geom_Curve) c = BRep_Tool::Curve(edges[i], f, l);
    if (c.IsNull()) continue;
    double d = at.Distance(c->Value(f)), t = f;
    if (const double dl = at.Distance(c->Value(l)); dl < d) { d = dl; t = l; }
    GeomAPI_ProjectPointOnCurve foot(at, c, f, l);
    if (foot.NbPoints() > 0 && foot.LowerDistance() < d) { d = foot.LowerDistance(); t = foot.LowerDistanceParameter(); }
    if (d < best - 1e-9) { best = d; on = i; param = t; }
  }
  return best < 1e299;
}

TopoDS_Wire wireOf(const std::vector<TopoDS_Edge>& run) {
  if (run.empty()) return TopoDS_Wire();
  BRepBuilderAPI_MakeWire mw;
  for (const TopoDS_Edge& e : run) mw.Add(e);
  return mw.IsDone() ? mw.Wire() : TopoDS_Wire();
}

// The same edges, run the other way.
std::vector<TopoDS_Edge> backwards(const std::vector<TopoDS_Edge>& run) {
  std::vector<TopoDS_Edge> out;
  for (std::size_t i = run.size(); i-- > 0;) out.push_back(TopoDS::Edge(run[i].Reversed()));
  return out;
}
}  // namespace

TopoDS_Wire pathFrom(const TopoDS_Wire& path, const Profile& p, bool reseam, bool part, bool flip) {
  if (path.IsNull() || !p.ok()) return path;
  try {
    const std::vector<TopoDS_Edge> edges = inOrder(path);
    if (edges.empty()) return path;
    const bool closed = closedWire(path);
    std::size_t on = 0;
    double param = 0;
    if (!whereOn(path, edges, p, on, param)) return path;
    const TopoDS_Edge& e = edges[on];
    const bool rev = e.Orientation() == TopAbs_REVERSED;
    BRepAdaptor_Curve ac(e);
    const double f = ac.FirstParameter(), l = ac.LastParameter();
    // How far along its edge the point is, the way the path runs.
    const double gone = GCPnts_AbscissaPoint::Length(ac, rev ? param : f, rev ? l : param);
    const double whole = GCPnts_AbscissaPoint::Length(ac);
    const double tol = 1e-7;
    const bool atStart = gone < tol, atEnd = !atStart && whole - gone < tol;
    // The path in two: what is still ahead of the profile, and what is behind
    // it. Where the two meet on the middle of an edge, that edge is cut there.
    auto inTwo = [&](std::vector<TopoDS_Edge>& ahead, std::vector<TopoDS_Edge>& behind) {
      behind.assign(edges.begin(), edges.begin() + std::ptrdiff_t(on));
      if (atStart) ahead.push_back(e);
      else if (atEnd) behind.push_back(e);
      else {
        const TopoDS_Edge start = partOfEdge(e, rev ? f : param, rev ? param : l);
        const TopoDS_Edge finish = partOfEdge(e, rev ? param : f, rev ? l : param);
        if (start.IsNull() || finish.IsNull()) return false;
        ahead.push_back(start);
        behind.push_back(finish);
      }
      ahead.insert(ahead.end(), edges.begin() + std::ptrdiff_t(on) + 1, edges.end());
      return true;
    };
    // With the profile at a corner, two edges meet where it stands and it
    // faces along one of them: that one is the way to set off. (Along the
    // other -- the one lying in the profile's own plane -- the kernel turns
    // the profile a quarter turn to face along it and sweeps it half sunk in
    // the part.) Where neither is the more faced, `otherwise`.
    const bool corner = atStart || atEnd;
    auto setsOffAhead = [&](const TopoDS_Edge& ahead, const TopoDS_Edge& behind, bool otherwise) {
      gp_Pln flat;
      if (!corner || !planeOf(p, flat)) return otherwise;
      const gp_Vec n(flat.Axis().Direction());
      const double leaving = std::fabs(goingAt(ahead, true).Dot(n)), arriving = std::fabs(goingAt(behind, false).Dot(n));
      return std::fabs(leaving - arriving) > 1e-6 ? leaving > arriving : otherwise;
    };
    if (!closed) {
      double before = gone, total = 0;
      for (std::size_t i = 0; i < edges.size(); ++i) {
        const double len = GCPnts_AbscissaPoint::Length(BRepAdaptor_Curve(edges[i]));
        if (i < on) before += len;
        total += len;
      }
      // The further end is the one the sweep makes for.
      const bool onward = before <= total / 2;
      if (part && before > tol && total - before > tol) {
        // Only part of the path, and the profile stands part of the way along
        // it: from the profile, not from an end it is nowhere near. What is
        // behind the profile is left out.
        std::vector<TopoDS_Edge> ahead, behind;
        if (!inTwo(ahead, behind) || ahead.empty() || behind.empty()) return path;
        const bool forward = setsOffAhead(ahead.front(), behind.back(), onward);
        const TopoDS_Wire kept = wireOf(forward != flip ? ahead : backwards(behind));
        return kept.IsNull() ? path : kept;
      }
      if (onward) return path;
      // The profile is at the far end: the same edges, run the other way.
      const TopoDS_Wire back = wireOf(backwards(edges));
      return back.IsNull() ? path : back;
    }
    // Closed: the same loop, begun where the profile stands. At a corner of
    // it no edge has to be cut, and it always is begun there; on the middle
    // of an edge only where the start matters (`reseam`), and that edge
    // becomes the loop's first piece and its last.
    if (!corner && !reseam) return path;
    std::vector<TopoDS_Edge> loop, behind;
    if (!inTwo(loop, behind)) return path;
    loop.insert(loop.end(), behind.begin(), behind.end());
    // Which way round: the way the loop runs. (All the way round it makes no
    // difference to what is swept, and a flip is not asked of it.)
    const bool forward = loop.size() < 2 || setsOffAhead(loop.front(), loop.back(), true);
    const TopoDS_Wire begun = wireOf(forward != (part && flip) ? loop : backwards(loop));
    return begun.IsNull() ? path : begun;
  } catch (const Standard_Failure&) { return path; }
}

bool crossesProfile(const TopoDS_Wire& path, const Profile& p) {
  if (path.IsNull() || !p.ok()) return true;
  try {
    gp_Pln flat;
    if (!planeOf(p, flat)) return true;
    const gp_Vec n(flat.Axis().Direction());
    const std::vector<TopoDS_Edge> edges = inOrder(path);
    std::size_t on = 0;
    double param = 0;
    if (edges.empty() || !whereOn(path, edges, p, on, param)) return true;
    BRepAdaptor_Curve c(edges[on]);
    gp_Pnt at;
    gp_Vec t;
    c.D1(param, at, t);
    // At a corner either of the edges that meet there will do.
    double across = t.Magnitude() > 1e-12 ? std::fabs(t.Normalized().Dot(n)) : 0;
    for (std::size_t i = 0; i < edges.size(); ++i) {
      if (i == on) continue;
      BRepAdaptor_Curve o(edges[i]);
      for (const double u : {o.FirstParameter(), o.LastParameter()}) {
        gp_Pnt q;
        gp_Vec s;
        o.D1(u, q, s);
        if (q.Distance(at) < 1e-7 && s.Magnitude() > 1e-12) across = std::max(across, std::fabs(s.Normalized().Dot(n)));
      }
    }
    // Within a couple of degrees of lying in the profile's plane is along it.
    return across > 0.035;
  } catch (const Standard_Failure&) { return true; }
}

BodyPath pathOnBody(const Body& body, const std::vector<ElementKey>& picks, const Profile* profile) {
  BodyPath out;
  auto fail = [&](const char* why, bool lost = false) {
    out.wire.Nullify();
    out.around.Nullify();
    out.why = why;
    out.lost = lost;
    return out;
  };
  if (picks.empty()) return fail("the sweep has no path");
  if (body.isNull()) return fail("there is no body to take the sweep's path from", true);
  try {
    std::vector<TopoDS_Edge> edges;
    for (const ElementKey& k : picks) {
      const Resolved r = body.resolve(k);
      if (r.conf > out.conf) out.conf = r.conf;
      if (k.kind == Kind::Face) {
        if (picks.size() != 1) return fail("the sweep's path is one face, or edges of the body - not both");
        if (r.conf == Confidence::Lost || r.shapes.empty() || r.one().ShapeType() != TopAbs_FACE)
          return fail("the face the sweep goes round is gone", true);
        out.around = TopoDS::Face(r.one());
        out.wire = pathRound(out.around, profile ? TopoDS_Shape(profile->wire) : TopoDS_Shape());
        if (out.wire.IsNull())
          return fail("that face has no one boundary to go round - pick the edges for the sweep to run along instead");
        return out;
      }
      if (k.kind != Kind::Edge || r.conf == Confidence::Lost || r.shapes.empty())
        return fail("an edge the sweep runs along is gone", true);
      // An edge that has since been cut in pieces is all of its pieces.
      for (const TopoDS_Shape& s : r.shapes)
        if (s.ShapeType() == TopAbs_EDGE) edges.push_back(TopoDS::Edge(s));
    }
    out.wire = pathOfEdges(edges);
    if (out.wire.IsNull()) return fail("the edges picked for the sweep's path do not join end to end into one path");
    return out;
  } catch (const Standard_Failure&) { return fail("the sweep's path could not be taken from the body"); }
}

namespace {
// A curve that runs beside the path and tells the sweep which way the profile
// faces at every point: the path's rotation-minimizing frame turned by the
// twist so far, or the guide surface's normal where the path passes it.
TopoDS_Wire orientingSpine(const TopoDS_Wire& path, double twist, const TopoDS_Face& surface) {
  BRepAdaptor_CompCurve cc(path);
  const double u0 = cc.FirstParameter(), u1 = cc.LastParameter();
  const int n = 96;
  Bnd_Box bb;
  BRepBndLib::Add(path, bb);
  const double reach = std::max(1.0, std::sqrt(bb.SquareExtent()) * 0.25);
  Handle(Geom_Surface) surf;
  if (!surface.IsNull()) surf = BRep_Tool::Surface(surface);
  Handle(TColgp_HArray1OfPnt) pts = new TColgp_HArray1OfPnt(1, n + 1);
  gp_Pnt prevP;
  gp_Vec prevT, r;
  double length = 0;
  std::vector<double> along(std::size_t(n + 1), 0.0);
  for (int i = 0; i <= n; ++i) {
    const double u = u0 + (u1 - u0) * i / n;
    gp_Pnt p;
    gp_Vec t;
    cc.D1(u, p, t);
    if (t.Magnitude() < 1e-12) t = i ? prevT : gp_Vec(0, 0, 1);
    t.Normalize();
    if (i == 0) {
      // Any direction square to the start of the path.
      gp_Vec a = std::fabs(t.Z()) < 0.9 ? gp_Vec(0, 0, 1) : gp_Vec(1, 0, 0);
      r = a - t * a.Dot(t);
      r.Normalize();
    } else {
      // Double reflection (Wang et al. 2008): carry the frame along without spin.
      const gp_Vec v1(prevP, p);
      const double c1 = v1.SquareMagnitude();
      if (c1 > 1e-18) {
        const gp_Vec rl = r - v1 * (2 / c1 * v1.Dot(r));
        const gp_Vec tl = prevT - v1 * (2 / c1 * v1.Dot(prevT));
        const gp_Vec v2 = t - tl;
        const double c2 = v2.SquareMagnitude();
        r = c2 > 1e-18 ? rl - v2 * (2 / c2 * v2.Dot(rl)) : rl;
        r = r - t * r.Dot(t);
        if (r.Magnitude() > 1e-12) r.Normalize();
      }
      length += prevP.Distance(p);
    }
    along[std::size_t(i)] = length;
    gp_Vec side = r;
    if (!surf.IsNull()) {
      GeomAPI_ProjectPointOnSurf pr(p, surf);
      if (pr.NbPoints() > 0) {
        double su, sv;
        pr.LowerDistanceParameters(su, sv);
        GeomLProp_SLProps props(surf, su, sv, 1, 1e-9);
        if (props.IsNormalDefined()) {
          gp_Vec nrm(props.Normal());
          if (surface.Orientation() == TopAbs_REVERSED) nrm.Reverse();
          nrm = nrm - t * nrm.Dot(t);
          if (nrm.Magnitude() > 1e-9) side = nrm.Normalized();
        }
      }
    }
    pts->SetValue(i + 1, p.Translated(side * reach));
    prevP = p;
    prevT = t;
  }
  if (std::fabs(twist) > 1e-12 && surf.IsNull()) {
    // Turn each point about the path by its share of the twist.
    BRepAdaptor_CompCurve again(path);
    for (int i = 0; i <= n; ++i) {
      const double u = u0 + (u1 - u0) * i / n;
      gp_Pnt p;
      gp_Vec t;
      again.D1(u, p, t);
      if (t.Magnitude() < 1e-12) continue;
      gp_Trsf rot;
      rot.SetRotation(gp_Ax1(p, gp_Dir(t)), twist * (length > 0 ? along[std::size_t(i)] / length : double(i) / n));
      pts->SetValue(i + 1, pts->Value(i + 1).Transformed(rot));
    }
  }
  GeomAPI_Interpolate it(pts, Standard_False, 1e-9);
  it.Perform();
  if (!it.IsDone()) return TopoDS_Wire();
  return BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(it.Curve()).Edge()).Wire();
}

// Does the path anywhere run straight along `dir`? (Seen end-on, a direction
// says nothing about which way a profile should face.)
bool runsAlong(const TopoDS_Wire& path, const gp_Dir& dir) {
  for (BRepTools_WireExplorer x(path); x.More(); x.Next()) {
    BRepAdaptor_Curve c(x.Current());
    for (int i = 0; i <= 16; ++i) {
      gp_Pnt at;
      gp_Vec t;
      c.D1(c.FirstParameter() + (c.LastParameter() - c.FirstParameter()) * i / 16, at, t);
      if (t.Magnitude() > 1e-12 && std::fabs(t.Normalized().Dot(gp_Vec(dir))) > 0.999) return true;
    }
  }
  return false;
}

// Is every edge of the path an edge of this face -- one the face itself knows
// the place of? (Its own boundary is; a sketch curve drawn over it is not.)
bool edgesOf(const TopoDS_Wire& path, const TopoDS_Face& face) {
  int n = 0;
  for (BRepTools_WireExplorer x(path); x.More(); x.Next(), ++n) {
    double f, l;
    if (BRep_Tool::CurveOnSurface(x.Current(), face, f, l).IsNull()) return false;
  }
  return n > 0;
}

// Would a profile left to itself keep its attitude to this face anyway? Along
// a straight edge it holds one attitude, and round a circular one it turns
// with the circle. Where the face's normal does the same -- the rim of a
// cylinder or a cone, a straight line along one -- nothing has to hold the
// profile, and unheld the kernel sweeps true planes, cylinders and cones:
// surfaces that lie exactly on the body they are drawn against, so the result
// joins to it or cuts from it cleanly. (Held to the face it sweeps free-form
// surfaces that only very nearly do, and a join along them fails.)
bool holdsItself(const TopoDS_Wire& path, const TopoDS_Face& face) {
  Handle(Geom_Surface) surf = BRep_Tool::Surface(face);
  if (surf.IsNull()) return false;
  int edges = 0;
  for (BRepTools_WireExplorer x(path); x.More(); x.Next(), ++edges) {
    const TopoDS_Edge e = x.Current();
    double f, l;
    Handle(Geom2d_Curve) onFace = BRep_Tool::CurveOnSurface(e, face, f, l);
    if (onFace.IsNull()) return false;
    BRepAdaptor_Curve c(e);
    const bool line = c.GetType() == GeomAbs_Line, circle = c.GetType() == GeomAbs_Circle;
    if (!line && !circle) return false;
    gp_Vec first;
    double out0 = 0, up0 = 0;
    for (int i = 0; i <= 8; ++i) {
      const double u = f + (l - f) * i / 8;
      const gp_Pnt2d uv = onFace->Value(u);
      GeomLProp_SLProps at(surf, uv.X(), uv.Y(), 1, 1e-9);
      if (!at.IsNormalDefined()) return false;
      const gp_Vec n(at.Normal());
      if (line) {
        if (i == 0) first = n;
        else if (!n.IsEqual(first, 1e-6, 1e-6)) return false;
        continue;
      }
      // Round a circle: the same lean outward and the same lean along the
      // circle's axis, all the way.
      const gp_Circ ring = c.Circle();
      const gp_Vec spoke(ring.Location(), c.Value(u));
      if (spoke.Magnitude() < 1e-12) return false;
      const double out = n.Dot(spoke.Normalized()), up = n.Dot(gp_Vec(ring.Axis().Direction()));
      if (i == 0) { out0 = out; up0 = up; }
      else if (std::fabs(out - out0) > 1e-6 || std::fabs(up - up0) > 1e-6) return false;
    }
  }
  return edges > 0;
}

// How a guide surface holds the profile. A flat one is one direction -- its
// normal -- and the kernel holds a profile to a direction exactly, round
// sharp corners and all. A curved one whose own edges the path is made of
// (its boundary, picked as the path) gives its normal all along each of them
// -- unless the profile would keep to it anyway (holdsItself), when it is
// left to. Only a curved face under some other path is followed by a curve
// drawn beside the path through points on it (BySpine), and that curve
// cannot turn a sharp corner: such a sweep fails rather than come out wrong.
enum class Held { BySpine, ByNormal, ByFace, ByItself };
Held heldBy(const TopoDS_Wire& path, const TopoDS_Face& guideSurface, gp_Dir& flatNormal) {
  if (guideSurface.IsNull()) return Held::BySpine;
  gp_Pln flat;
  if (flatPlane(guideSurface, flat)) {
    flatNormal = flat.Axis().Direction();
    return runsAlong(path, flatNormal) ? Held::BySpine : Held::ByNormal;
  }
  if (!edgesOf(path, guideSurface)) return Held::BySpine;
  return holdsItself(path, guideSurface) ? Held::ByItself : Held::ByFace;
}
}  // namespace

Body sweepEx(FeatureId id, const Profile& p, const TopoDS_Wire& path, bool frenet,
             const TopoDS_Wire& guide, double endScale, double twist, const TopoDS_Face& guideSurface,
             bool scaleToRail) {
  const bool turns = guide.IsNull() && (std::fabs(twist) > 1e-12 || !guideSurface.IsNull());
  if (guide.IsNull() && !turns && std::fabs(endScale - 1) < 1e-12) return sweep(id, p, path, frenet);
  if (!p.ok() || path.IsNull()) return Body();
  try {
    bool faceOk = false;
    const TopoDS_Face face = profileFace(p, faceOk);
    if (!faceOk || face.IsNull()) return Body();
    gp_Dir flatNormal;
    const Held held = guide.IsNull() ? heldBy(path, guideSurface, flatNormal) : Held::BySpine;
    TopoDS_Wire aux;
    if (guide.IsNull() && turns && held == Held::BySpine) {
      aux = orientingSpine(path, twist, guideSurface);
      if (aux.IsNull()) return Body();
    }
    auto along = [&](const TopoDS_Wire& section) {
      auto mk = std::make_unique<BRepOffsetAPI_MakePipeShell>(path);
      if (!guide.IsNull()) mk->SetMode(guide, Standard_True, scaleToRail ? BRepFill_ContactOnBorder : BRepFill_NoContact);
      else if (held == Held::ByNormal) mk->SetMode(flatNormal);
      else if (held == Held::ByFace) { if (!mk->SetMode(guideSurface)) { mk.reset(); return mk; } }
      else if (held == Held::ByItself) mk->SetMode(Standard_False);
      else if (turns) mk->SetMode(aux, Standard_True, BRepFill_NoContact);
      else mk->SetMode(frenet ? Standard_True : Standard_False);
      mk->SetTransitionMode(BRepBuilderAPI_RightCorner);
      if (std::fabs(endScale - 1) > 1e-12) {
        BRepAdaptor_CompCurve cc(path);
        Handle(Law_Linear) law = new Law_Linear();
        law->Set(cc.FirstParameter(), 1.0, cc.LastParameter(), endScale);
        mk->SetLaw(section, law, Standard_False, Standard_True);
      } else {
        mk->Add(section, Standard_False, Standard_True);
      }
      mk->Build(kernelProgress());
      if (!mk->IsDone() || !mk->MakeSolid() || mk->Shape().IsNull()) mk.reset();
      return mk;
    };
    return sweptWithBores(id, p, face, along);
  } catch (const Standard_Failure&) { return Body(); }
}

// -------------------------------------------------- a sweep made leg by leg

namespace {
// Two edges of a path that meet at less than this (radians) run on into each
// other; at more, the path turns a corner there.
const double kSharpTurn = 0.01;

bool cornerBetween(const TopoDS_Edge& before, const TopoDS_Edge& after) {
  const gp_Vec in = goingAt(before, false), out = goingAt(after, true);
  return in.Magnitude() > 0.5 && out.Magnitude() > 0.5 && in.Angle(out) > kSharpTurn;
}

double lengthOf(const TopoDS_Wire& w) {
  double total = 0;
  for (TopExp_Explorer x(w, TopAbs_EDGE); x.More(); x.Next())
    total += GCPnts_AbscissaPoint::Length(BRepAdaptor_Curve(TopoDS::Edge(x.Current())));
  return total;
}

TopoDS_Shape joinedTo(const TopoDS_Shape& a, const TopoDS_Shape& b) {
  if (a.IsNull()) return b;
  BRepAlgoAPI_Fuse op(a, b, kernelProgress());
  return op.IsDone() && !op.HasErrors() ? op.Shape() : TopoDS_Shape();
}

// One loop of a profile swept along a path a leg at a time: each run of the
// path between two of its corners by itself, the loop turned at the corner to
// face along the next, and each corner filled the way a mitre is -- both legs
// carried straight on until they meet in the plane that halves the corner.
// Where the legs are straight that is the very solid the kernel's own
// cornered sweep makes. Where one is curved and the profile is on the inside
// of the corner, the kernel has to cut the two legs back to that plane, finds
// they do not match there, and gives up; here they are left to run into each
// other. Null when a leg cannot be swept.
TopoDS_Shape sweptByLegs(const TopoDS_Wire& section, const TopoDS_Wire& path, Held held, const gp_Dir& flatNormal,
                         const TopoDS_Face& guideSurface, bool frenet) {
  const std::vector<TopoDS_Edge> edges = inOrder(path);
  if (edges.empty()) return TopoDS_Shape();
  std::vector<std::vector<TopoDS_Edge>> legs(1);
  for (std::size_t i = 0; i < edges.size(); ++i) {
    if (i && cornerBetween(edges[i - 1], edges[i])) legs.emplace_back();
    legs.back().push_back(edges[i]);
  }
  // A closed path begun at a corner turns one more, where it comes back.
  const bool comesRound = closedWire(path) && cornerBetween(edges.back(), edges.front());
  std::vector<TopoDS_Shape> pieces;
  std::vector<TopoDS_Face> starts, ends;
  TopoDS_Wire loop = section;
  for (std::size_t i = 0; i < legs.size(); ++i) {
    BRepOffsetAPI_MakePipeShell mk(wireOf(legs[i]));
    if (held == Held::ByNormal) mk.SetMode(flatNormal);
    else if (held == Held::ByFace) { if (!mk.SetMode(guideSurface)) return TopoDS_Shape(); }
    else mk.SetMode(held == Held::BySpine && frenet ? Standard_True : Standard_False);
    mk.Add(loop, Standard_False, Standard_True);
    mk.Build(kernelProgress());
    if (!mk.IsDone() || !mk.MakeSolid() || mk.Shape().IsNull()) return TopoDS_Shape();
    // The two ends of the leg, as the faces that close it.
    if (mk.FirstShape().IsNull() || mk.FirstShape().ShapeType() != TopAbs_FACE) return TopoDS_Shape();
    if (mk.LastShape().IsNull() || mk.LastShape().ShapeType() != TopAbs_FACE) return TopoDS_Shape();
    pieces.push_back(mk.Shape());
    starts.push_back(TopoDS::Face(mk.FirstShape()));
    ends.push_back(TopoDS::Face(mk.LastShape()));
    if (i + 1 == legs.size()) break;
    // Round the corner: the loop as this leg left it, turned about the corner
    // from the way this leg was going to the way the next sets off.
    gp_Pnt corner;
    const gp_Vec in = goingAt(legs[i].back(), false, &corner), out = goingAt(legs[i + 1].front(), true);
    const gp_Vec about = in.Crossed(out);
    if (about.Magnitude() < 1e-9) return TopoDS_Shape();          // straight back on itself
    gp_Trsf turn;
    turn.SetRotation(gp_Ax1(corner, gp_Dir(about)), in.AngleWithRef(out, about));
    loop = TopoDS::Wire(BRepBuilderAPI_Transform(BRepTools::OuterWire(ends.back()), turn, Standard_True).Shape());
  }
  const std::size_t corners = legs.size() - 1 + (comesRound ? 1 : 0);
  for (std::size_t k = 0; k < corners; ++k) {
    const std::size_t a = k, b = (k + 1) % legs.size();
    gp_Pnt corner;
    const gp_Vec in = goingAt(legs[a].back(), false, &corner), out = goingAt(legs[b].front(), true);
    const gp_Vec across = in + out;
    if (across.Magnitude() < 1e-6) return TopoDS_Shape();
    // How far the legs have to be carried on to meet: as far as the loop
    // reaches from the corner, and further the sharper the corner is.
    Bnd_Box box;
    BRepBndLib::Add(ends[a], box);
    BRepBndLib::Add(starts[b], box);
    double x0, y0, z0, x1, y1, z1;
    box.Get(x0, y0, z0, x1, y1, z1);
    double reach = 0;
    for (const double x : {x0, x1})
      for (const double y : {y0, y1})
        for (const double z : {z0, z1}) reach = std::max(reach, corner.Distance(gp_Pnt(x, y, z)));
    const double far = reach * (1.5 * std::tan(std::min(in.Angle(out), 170.0 * M_PI / 180) / 2) + 0.1) + 1e-3;
    const TopoDS_Face halving = BRepBuilderAPI_MakeFace(gp_Pln(corner, gp_Dir(across))).Face();
    const TopoDS_Shape onward = BRepPrimAPI_MakePrism(ends[a], in * far).Shape();
    const TopoDS_Shape back = BRepPrimAPI_MakePrism(starts[b], out * -far).Shape();
    BRepAlgoAPI_Common first(onward, BRepPrimAPI_MakeHalfSpace(halving, corner.Translated(-across)).Solid(), kernelProgress());
    BRepAlgoAPI_Common second(back, BRepPrimAPI_MakeHalfSpace(halving, corner.Translated(across)).Solid(), kernelProgress());
    if (!first.IsDone() || first.HasErrors() || !second.IsDone() || second.HasErrors()) return TopoDS_Shape();
    // (On the inside of a corner the legs have nothing to be carried on to.)
    if (TopExp_Explorer(first.Shape(), TopAbs_SOLID).More()) pieces.push_back(first.Shape());
    if (TopExp_Explorer(second.Shape(), TopAbs_SOLID).More()) pieces.push_back(second.Shape());
  }
  TopoDS_Shape all;
  for (const TopoDS_Shape& piece : pieces) {
    all = joinedTo(all, piece);
    if (all.IsNull()) return all;
  }
  return all;
}
}  // namespace

bool turnsSharply(const TopoDS_Wire& path) {
  if (path.IsNull()) return false;
  try {
    const std::vector<TopoDS_Edge> edges = inOrder(path);
    for (std::size_t i = 1; i < edges.size(); ++i)
      if (cornerBetween(edges[i - 1], edges[i])) return true;
    return edges.size() > 1 && closedWire(path) && cornerBetween(edges.back(), edges.front());
  } catch (const Standard_Failure&) { return false; }
}

Body sweepByLegs(FeatureId id, const Profile& p, const TopoDS_Wire& path, bool frenet, const TopoDS_Face& guideSurface) {
  if (!p.ok() || path.IsNull()) return Body();
  try {
    bool faceOk = false;
    if (profileFace(p, faceOk).IsNull() || !faceOk) return Body();
    gp_Dir flatNormal;
    const Held held = heldBy(path, guideSurface, flatNormal);
    // (A curved face under a path that is not its own boundary is followed by
    // one curve drawn beside the whole path, which legs cannot share.)
    if (!guideSurface.IsNull() && held == Held::BySpine) return Body();
    // From where the profile stands: all the way round a closed path; along
    // an open one to its end -- or to both its ends, each by itself, with the
    // profile part of the way along.
    std::vector<TopoDS_Wire> runs;
    if (closedWire(path)) {
      runs.push_back(pathFrom(path, p, true));
    } else {
      runs.push_back(pathFrom(path, p, true, true, false));
      if (lengthOf(runs.front()) < lengthOf(path) - 1e-7) runs.push_back(pathFrom(path, p, true, true, true));
    }
    bool cornered = false;
    for (const TopoDS_Wire& run : runs) {
      if (run.IsNull() || !crossesProfile(run, p)) return Body();
      cornered = cornered || turnsSharply(run);
    }
    // With no corner to turn there is one leg, and nothing here that a sweep
    // in one go would not have done.
    if (!cornered) return Body();
    auto solidOf = [&](const TopoDS_Wire& section) {
      TopoDS_Shape all;
      for (const TopoDS_Wire& run : runs) {
        const TopoDS_Shape one = sweptByLegs(section, run, held, flatNormal, guideSurface, frenet);
        if (one.IsNull()) return TopoDS_Shape();
        all = joinedTo(all, one);
        if (all.IsNull()) break;
      }
      return all;
    };
    TopoDS_Shape shape = solidOf(p.wire);
    if (shape.IsNull()) return Body();
    // Loops inside the profile are swept the same way and taken out.
    for (const TopoDS_Wire& hole : p.inner) {
      const TopoDS_Shape bore = solidOf(hole);
      if (bore.IsNull()) return Body();
      BRepAlgoAPI_Cut cut(shape, bore, kernelProgress());
      if (!cut.IsDone() || cut.HasErrors()) return Body();
      shape = cut.Shape();
    }
    ShapeUpgrade_UnifySameDomain u;
    shape = unifySafely(shape, u);
    // One solid, or it is not the sweep.
    TopExp_Explorer solid(shape, TopAbs_SOLID);
    if (!solid.More()) return Body();
    const TopoDS_Shape only = solid.Current();
    solid.Next();
    if (solid.More() || !BRepCheck_Analyzer(only).IsValid()) return Body();
    FeatureBuilder b(id);
    b.setShape(only);
    // Its faces are joined out of several sweeps' and no one of those can say
    // which curve of the profile each came from: they are named from where
    // they are.
    TopTools_IndexedMapOfShape all;
    TopExp::MapShapes(only, TopAbs_FACE, all);
    for (int i = 1; i <= all.Extent(); ++i) {
      ElementKey k;
      k.feature = id; k.kind = Kind::Face; k.prov = Provenance::Generated;
      k.seed = hashCombine(2100, geometricDiscriminator(all(i)));
      b.bind(k, all(i));
    }
    b.deriveLowerCells();
    return b.take();
  } catch (const Standard_Failure&) { return Body(); }
}

std::string whySweepFailed(const TopoDS_Wire& path, double endScale, double twist) {
  if (path.IsNull()) return {};
  try {
    const bool scaled = std::fabs(endScale - 1) > 1e-12, twisted = std::fabs(twist) > 1e-12;
    if (scaled && closedWire(path))
      return "a sweep all the way round cannot change size on the way - set Scale at End to 1, or stop it short with Distance Along Path";
    if (!turnsSharply(path)) return {};
    if (scaled) return "the profile cannot change size round a sharp corner of the path - set Scale at End to 1, or pick a path that runs on smoothly";
    if (twisted) return "the profile cannot be twisted round a sharp corner of the path - set Twist Angle to 0, or pick a path that runs on smoothly";
    return "the sweep could not be carried round a corner of its path - draw the profile clear of the corner, or pick edges that run on smoothly";
  } catch (const Standard_Failure&) { return {}; }
}

namespace {
// An edge as a non-rational B-spline over [0, 1], in the wire's direction.
Handle(Geom_BSplineCurve) edgeSpline(const TopoDS_Edge& e) {
  double f, l;
  Handle(Geom_Curve) c = BRep_Tool::Curve(e, f, l);
  if (c.IsNull()) return nullptr;
  Handle(Geom_BSplineCurve) bs = GeomConvert::CurveToBSplineCurve(new Geom_TrimmedCurve(c, f, l));
  if (bs.IsNull()) return nullptr;
  if (bs->IsRational()) {
    GeomConvert_ApproxCurve ap(bs, 1e-7, GeomAbs_C2, 64, 8);
    if (!ap.HasResult()) return nullptr;
    bs = ap.Curve();
  }
  if (e.Orientation() == TopAbs_REVERSED) bs->Reverse();
  TColStd_Array1OfReal k(1, bs->NbKnots());
  bs->Knots(k);
  BSplCLib::Reparametrize(0, 1, k);
  bs->SetKnots(k);
  return bs;
}

// Same degree, same knots, so the curves' poles correspond one to one.
bool makeCompatible(std::vector<Handle(Geom_BSplineCurve)>& cs) {
  int deg = 1;
  for (const auto& c : cs) deg = std::max(deg, c->Degree());
  for (auto& c : cs) if (c->Degree() < deg) c->IncreaseDegree(deg);
  for (int pass = 0; pass < 2; ++pass)
    for (auto& a : cs)
      for (const auto& b : cs) {
        if (a == b) continue;
        for (int i = 1; i <= b->NbKnots(); ++i) a->InsertKnot(b->Knot(i), b->Multiplicity(i), 1e-9, Standard_False);
      }
  for (const auto& c : cs) if (c->NbPoles() != cs.front()->NbPoles()) return false;
  return true;
}

gp_Pnt centreOf(const TopoDS_Wire& w) {
  GProp_GProps g;
  BRepGProp::LinearProperties(w, g);
  return g.CentreOfMass();
}

gp_Dir planeNormalOf(const TopoDS_Wire& w) {
  BRepBuilderAPI_MakeFace mf(w, Standard_True);
  if (mf.IsDone()) {
    BRepAdaptor_Surface sa(mf.Face());
    if (sa.GetType() == GeomAbs_Plane) return sa.Plane().Axis().Direction();
  }
  return gp_Dir(0, 0, 1);
}
}  // namespace

Body loftEnds(FeatureId id, const std::vector<Profile>& sections, const LoftEnd& first, const LoftEnd& last,
              const std::vector<TopoDS_Wire>& rails) {
  if (int(sections.size()) + int(first.isPoint) + int(last.isPoint) < 2 || sections.empty()) return Body();
  try {
    // Sections with the same number of edges, matched up.
    TopTools_SequenceOfShape wires;
    for (const auto& q : sections) { if (!q.ok()) return Body(); wires.Append(q.wire); }
    if (wires.Length() > 1) {
      BRepFill_CompatibleWires cw(wires);
      cw.Perform();
      if (!cw.IsDone()) return Body();
      wires = cw.Shape();
    }
    std::vector<std::vector<Handle(Geom_BSplineCurve)>> curves;   // [section][edge]
    for (int k = 1; k <= wires.Length(); ++k) {
      std::vector<Handle(Geom_BSplineCurve)> row;
      for (BRepTools_WireExplorer x(TopoDS::Wire(wires(k))); x.More(); x.Next()) {
        TopoDS_Edge e = x.Current();
        if (BRep_Tool::Degenerated(e)) continue;
        Handle(Geom_BSplineCurve) bs = edgeSpline(e);
        if (bs.IsNull()) return Body();
        row.push_back(bs);
      }
      if (row.empty() || (!curves.empty() && row.size() != curves.front().size())) return Body();
      curves.push_back(row);
    }
    const std::size_t nEdges = curves.front().size();
    for (std::size_t e = 0; e < nEdges; ++e) {
      std::vector<Handle(Geom_BSplineCurve)> col;
      for (auto& row : curves) col.push_back(row[e]);
      if (!makeCompatible(col)) return Body();
      for (std::size_t k = 0; k < curves.size(); ++k) curves[k][e] = col[k];
    }

    // Where each section sits along the loft, by distance between centres.
    std::vector<gp_Pnt> centres;
    std::vector<gp_Dir> normals;
    if (first.isPoint) { centres.push_back(first.point); normals.push_back(gp_Dir(0, 0, 1)); }
    for (int k = 1; k <= wires.Length(); ++k) {
      centres.push_back(centreOf(TopoDS::Wire(wires(k))));
      normals.push_back(planeNormalOf(TopoDS::Wire(wires(k))));
    }
    if (last.isPoint) { centres.push_back(last.point); normals.push_back(gp_Dir(0, 0, 1)); }
    const int nSec = int(centres.size());
    Handle(TColStd_HArray1OfReal) params = new TColStd_HArray1OfReal(1, nSec);
    double run = 0;
    for (int k = 0; k < nSec; ++k) {
      if (k) {
        const double step = centres[std::size_t(k)].Distance(centres[std::size_t(k - 1)]);
        if (step < 1e-7) return Body();
        run += step;
      }
      params->SetValue(k + 1, run);
    }

    // The pole of section s (counting the points), edge e, index j.
    const int off = first.isPoint ? 1 : 0;
    auto pole = [&](int s, std::size_t e, int j) -> gp_Pnt {
      if (first.isPoint && s == 0) return first.point;
      if (last.isPoint && s == nSec - 1) return last.point;
      return curves[std::size_t(s - off)][e]->Pole(j);
    };
    auto onCurve = [&](int s, std::size_t e, int j, gp_Pnt& p, gp_Vec& t) {
      const Handle(Geom_BSplineCurve)& c = curves[std::size_t(s - off)][e];
      // The Greville abscissa: where a pole has the most say.
      double u = 0;
      const int deg = c->Degree();
      TColStd_Array1OfReal flat(1, BSplCLib::KnotSequenceLength(c->Multiplicities(), deg, Standard_False));
      c->KnotSequence(flat);
      for (int i = j + 1; i <= j + deg; ++i) u += flat(i);
      u /= deg;
      c->D1(u, p, t);
    };
    // The face around the loft's end that touches a point, with its normal there.
    auto aroundNormal = [&](const LoftEnd& end, const gp_Pnt& p, gp_Vec& n) {
      if (end.body.IsNull() || end.face.IsNull()) return false;
      TopTools_IndexedDataMapOfShapeListOfShape ef;
      TopExp::MapShapesAndAncestors(end.body, TopAbs_EDGE, TopAbs_FACE, ef);
      double best = 1e-3;
      bool found = false;
      for (TopExp_Explorer x(end.face, TopAbs_EDGE); x.More(); x.Next()) {
        const int i = ef.FindIndex(x.Current());
        if (!i) continue;
        for (TopTools_ListOfShape::Iterator it(ef(i)); it.More(); it.Next()) {
          const TopoDS_Face nb = TopoDS::Face(it.Value());
          if (nb.IsSame(end.face)) continue;
          Handle(Geom_Surface) surf = BRep_Tool::Surface(nb);
          GeomAPI_ProjectPointOnSurf pr(p, surf);
          if (!pr.NbPoints() || pr.LowerDistance() > best) continue;
          double su, sv;
          pr.LowerDistanceParameters(su, sv);
          GeomLProp_SLProps props(surf, su, sv, 1, 1e-9);
          if (!props.IsNormalDefined()) continue;
          n = gp_Vec(props.Normal());
          best = pr.LowerDistance();
          found = true;
        }
      }
      return found;
    };
    // The derivative across the sections at one pole of an end.
    auto endTangent = [&](const LoftEnd& end, int s, int nb, std::size_t e, int j, gp_Vec& out) {
      const gp_Vec along(centres[std::size_t(s < nb ? s : nb)], centres[std::size_t(s < nb ? nb : s)]);
      if (end.isPoint) {
        // A dome: leave the point flat, toward the next section's pole.
        gp_Vec d(pole(s, e, j), pole(nb, e, j));
        const gp_Vec ax = along.Normalized();
        d -= ax * d.Dot(ax);
        out = d.Magnitude() > 1e-9 ? d.Normalized() * end.weight * (s < nb ? 1.0 : -1.0) : gp_Vec(0, 0, 0);
        return true;
      }
      gp_Vec n(normals[std::size_t(s)]);
      if (n.Dot(along) < 0) n.Reverse();
      if (end.type == LoftEnd::Tangent) {
        gp_Pnt p;
        gp_Vec t;
        onCurve(s, e, j, p, t);
        gp_Vec fn;
        if (aroundNormal(end, p, fn) && t.Magnitude() > 1e-12) {
          gp_Vec d = fn.Crossed(t);
          if (d.Magnitude() > 1e-9) {
            d.Normalize();
            if (d.Dot(along) < 0) d.Reverse();
            out = d * end.weight;
            return true;
          }
        }
      }
      gp_Vec m(centres[std::size_t(s)], pole(s, e, j));
      m -= n * m.Dot(n);
      if (m.Magnitude() > 1e-9) m.Normalize();
      out = (n * std::cos(end.angle) + m * std::sin(end.angle)) * end.weight;
      return true;
    };
    const bool tanFirst = first.type != LoftEnd::Free, tanLast = last.type != LoftEnd::Free;
    // The end derivatives, per edge and pole.
    using Grid = std::vector<std::vector<gp_Pnt>>;              // [edge][pole]
    std::vector<std::vector<gp_Vec>> startTan(nEdges), endTan(nEdges);
    std::vector<Grid> grid(static_cast<std::size_t>(nSec), Grid(nEdges));
    for (std::size_t e = 0; e < nEdges; ++e) {
      const int nU = curves.front()[e]->NbPoles();
      for (int j = 1; j <= nU; ++j) {
        gp_Vec t(0, 0, 0);
        if (tanFirst) endTangent(first, 0, 1, e, j, t);
        startTan[e].push_back(t);
        t = gp_Vec(0, 0, 0);
        if (tanLast) endTangent(last, nSec - 1, nSec - 2, e, j, t);
        endTan[e].push_back(t);
        for (int sct = 0; sct < nSec; ++sct) grid[std::size_t(sct)][e].push_back(pole(sct, e, j));
      }
    }
    std::vector<double> vs;
    for (int k = 1; k <= nSec; ++k) vs.push_back(params->Value(k));

    // Each pole of the edges interpolated across the sections: [edge][pole].
    using Rows = std::vector<std::vector<Handle(Geom_BSplineCurve)>>;
    auto interpolate = [&](const std::vector<Grid>& g, const std::vector<double>& v, Rows& rows) {
      const int n = int(g.size());
      Handle(TColStd_HArray1OfReal) pv = new TColStd_HArray1OfReal(1, n);
      for (int k = 0; k < n; ++k) pv->SetValue(k + 1, v[std::size_t(k)]);
      rows.assign(nEdges, {});
      for (std::size_t e = 0; e < nEdges; ++e) {
        const std::size_t nU = g.front()[e].size();
        for (std::size_t j = 0; j < nU; ++j) {
          Handle(TColgp_HArray1OfPnt) pts = new TColgp_HArray1OfPnt(1, n);
          for (int k = 0; k < n; ++k) pts->SetValue(k + 1, g[std::size_t(k)][e][j]);
          GeomAPI_Interpolate in(pts, pv, Standard_False, 1e-9);
          if (tanFirst || tanLast) {
            TColgp_Array1OfVec tans(1, n);
            Handle(TColStd_HArray1OfBoolean) flags = new TColStd_HArray1OfBoolean(1, n);
            for (int k = 1; k <= n; ++k) { tans(k) = gp_Vec(0, 0, 0); flags->SetValue(k, Standard_False); }
            if (tanFirst) { tans(1) = startTan[e][j]; flags->SetValue(1, Standard_True); }
            if (tanLast) { tans(n) = endTan[e][j]; flags->SetValue(n, Standard_True); }
            in.Load(tans, flags, Standard_False);
          }
          in.Perform();
          if (!in.IsDone()) return false;
          rows[e].push_back(in.Curve());
        }
        const Handle(Geom_BSplineCurve)& r0 = rows[e].front();
        for (const auto& r : rows[e])
          if (r->NbPoles() != r0->NbPoles() || r->NbKnots() != r0->NbKnots() || r->Degree() != r0->Degree()) return false;
      }
      return true;
    };
    Rows rows;
    if (!interpolate(grid, vs, rows)) return Body();

    if (!rails.empty()) {
      // Rails pull the loft's sides onto them: sections are added between the
      // real ones, each moved where it passes a rail, the pull fading with
      // distance around the section, and the loft is interpolated again.
      const std::size_t nReal = curves.size();
      auto sectionCurve = [&](const Grid& g, std::size_t e) {
        const Handle(Geom_BSplineCurve)& c0 = curves.front()[e];
        TColgp_Array1OfPnt p(1, int(g[e].size()));
        for (std::size_t j = 0; j < g[e].size(); ++j) p(int(j) + 1) = g[e][j];
        TColStd_Array1OfReal k(1, c0->NbKnots());
        TColStd_Array1OfInteger m(1, c0->NbKnots());
        c0->Knots(k); c0->Multiplicities(m);
        return Handle(Geom_BSplineCurve)(new Geom_BSplineCurve(p, k, m, c0->Degree()));
      };
      struct Rail { std::size_t edge = 0; double u = 0; std::vector<double> t; Handle(Adaptor3d_Curve) curve; };
      std::vector<Rail> rs;
      for (const auto& w : rails) {
        Rail r;
        Handle(BRepAdaptor_CompCurve) rc = new BRepAdaptor_CompCurve(w);
        r.curve = rc;
        const int n = 400;
        std::vector<gp_Pnt> rp;
        std::vector<double> rt;
        for (int i = 0; i <= n; ++i) {
          const double t = rc->FirstParameter() + (rc->LastParameter() - rc->FirstParameter()) * i / n;
          rp.push_back(rc->Value(t));
          rt.push_back(t);
        }
        auto nearest = [&](const gp_Pnt& p, double& d) {
          std::size_t bi = 0;
          d = 1e300;
          for (std::size_t i = 0; i < rp.size(); ++i)
            if (const double q = rp[i].SquareDistance(p); q < d) { d = q; bi = i; }
          d = std::sqrt(d);
          return rt[bi];
        };
        // Where the rail meets the first profile: that spot follows the rail.
        double best = 1e300;
        for (std::size_t e = 0; e < nEdges; ++e)
          for (int i = 0; i <= 80; ++i) {
            const double u = double(i) / 80;
            double d;
            nearest(curves.front()[e]->Value(u), d);
            if (d < best) { best = d; r.edge = e; r.u = u; }
          }
        for (std::size_t k = 0; k < nReal; ++k) {
          double d;
          r.t.push_back(nearest(curves[k][r.edge]->Value(r.u), d));
        }
        rs.push_back(std::move(r));
      }
      std::vector<Grid> g2;
      std::vector<double> v2;
      const int stations = 8;
      for (int sct = 0; sct < nSec; ++sct) {
        g2.push_back(grid[std::size_t(sct)]);
        v2.push_back(vs[std::size_t(sct)]);
        if (sct + 1 >= nSec) break;
        const bool real = !(first.isPoint && sct == 0) && !(last.isPoint && sct + 1 == nSec - 1);
        if (!real) continue;
        const std::size_t k = std::size_t(sct - off);
        for (int i = 1; i <= stations; ++i) {
          const double f = double(i) / (stations + 1);
          const double v = vs[std::size_t(sct)] + (vs[std::size_t(sct) + 1] - vs[std::size_t(sct)]) * f;
          Grid st(nEdges);
          for (std::size_t e = 0; e < nEdges; ++e)
            for (const auto& row : rows[e]) st[e].push_back(row->Value(v));
          for (int pass = 0; pass < 3; ++pass)
            for (const auto& r : rs) {
              const gp_Pnt q = sectionCurve(st, r.edge)->Value(r.u);
              const gp_Pnt target = r.curve->Value(r.t[k] + (r.t[k + 1] - r.t[k]) * f);
              const gp_Vec delta(q, target);
              double reach = 0;
              for (const auto& col : st) for (const auto& p : col) reach = std::max(reach, p.Distance(q));
              if (reach < 1e-9) continue;
              for (auto& col : st)
                for (auto& p : col) {
                  const double x = p.Distance(q) / reach;
                  if (x < 1) p.Translate(delta * ((1 - x) * (1 - x) * (1 + 2 * x)));
                }
            }
          g2.push_back(st);
          v2.push_back(v);
        }
      }
      if (!interpolate(g2, v2, rows)) return Body();
    }

    BRepBuilderAPI_Sewing sew(1e-4);
    std::vector<SweptFace> skin;         // each face as made, and what it is: a wall by its edge, an end
    for (std::size_t e = 0; e < nEdges; ++e) {
      const Handle(Geom_BSplineCurve)& c0 = curves.front()[e];
      const int nU = c0->NbPoles();
      const Handle(Geom_BSplineCurve)& r0 = rows[e].front();
      const int nV = r0->NbPoles();
      TColgp_Array2OfPnt poles(1, nU, 1, nV);
      for (int j = 1; j <= nU; ++j)
        for (int v = 1; v <= nV; ++v) poles(j, v) = rows[e][std::size_t(j - 1)]->Pole(v);
      TColStd_Array1OfReal uk(1, c0->NbKnots()), vk(1, r0->NbKnots());
      TColStd_Array1OfInteger um(1, c0->NbKnots()), vm(1, r0->NbKnots());
      c0->Knots(uk); c0->Multiplicities(um);
      r0->Knots(vk); r0->Multiplicities(vm);
      Handle(Geom_BSplineSurface) surf = new Geom_BSplineSurface(poles, uk, vk, um, vm, c0->Degree(), r0->Degree());
      BRepBuilderAPI_MakeFace mf(surf, 1e-7);
      if (!mf.IsDone()) return Body();
      sew.Add(mf.Face());
      skin.push_back({mf.Face(), hashCombine(1, e)});
    }
    // Caps on the ends that are profiles.
    if (!first.isPoint) {
      BRepBuilderAPI_MakeFace cap(TopoDS::Wire(wires(1)), Standard_True);
      if (cap.IsDone()) { sew.Add(cap.Face()); skin.push_back({cap.Face(), 1000}); }
    }
    if (!last.isPoint) {
      BRepBuilderAPI_MakeFace cap(TopoDS::Wire(wires(wires.Length())), Standard_True);
      if (cap.IsDone()) { sew.Add(cap.Face()); skin.push_back({cap.Face(), 1001}); }
    }
    sew.Perform();
    TopoDS_Shape sewn = sew.SewedShape();
    TopoDS_Shape shape;
    for (TopExp_Explorer x(sewn, TopAbs_SHELL); x.More(); x.Next()) {
      BRepBuilderAPI_MakeSolid ms(TopoDS::Shell(x.Current()));
      if (!ms.IsDone()) continue;
      TopoDS_Solid so = ms.Solid();
      BRepLib::OrientClosedSolid(so);
      shape = so;
      break;
    }
    if (shape.IsNull() || !BRepCheck_Analyzer(shape).IsValid()) return Body();
    FeatureBuilder b(id);
    b.setShape(shape);
    bindSwept(b, id, 3200, Provenance::Generated, shape, skin,
              [&](const TopoDS_Shape& s) { return sew.IsModified(s) ? sew.Modified(s) : s; });
    TopTools_IndexedMapOfShape all;
    TopExp::MapShapes(shape, TopAbs_FACE, all);
    for (int i = 1; i <= all.Extent(); ++i) {
      ElementKey existing;
      if (b.body().keyOf(all(i), existing)) continue;
      ElementKey k;
      k.feature = id; k.kind = Kind::Face; k.prov = Provenance::Generated;
      k.seed = hashCombine(3200, geometricDiscriminator(all(i)));
      b.bind(k, all(i));
    }
    b.deriveLowerCells();
    return b.take();
  } catch (const Standard_Failure&) { return Body(); }
}

Body loftEx(FeatureId id, const std::vector<Profile>& sections, bool solid, bool ruled, bool closed) {
  if (!ruled && !closed) return loft(id, sections, solid);
  if (sections.size() < 2) return Body();
  try {
    BRepOffsetAPI_ThruSections mk(solid ? Standard_True : Standard_False, ruled ? Standard_True : Standard_False);
    for (const auto& q : sections) { if (!q.ok()) return Body(); mk.AddWire(q.wire); }
    if (closed) mk.AddWire(sections.front().wire);
    mk.CheckCompatibility(Standard_True);
    mk.Build(kernelProgress());
    if (!mk.IsDone()) return Body();
    TopoDS_Shape shape = mk.Shape();
    if (!BRepCheck_Analyzer(shape).IsValid()) return Body();
    FeatureBuilder b(id);
    b.setShape(shape);
    // Walls by the section and the curve of it that swept them, ends by
    // which end: the same names wherever the sections are moved to.
    {
      std::vector<SweptFace> made;
      for (std::size_t s = 0; s < sections.size(); ++s) sweptBy(mk, sections[s].wire, s + 1, &sections[s].edgeOwners, made);
      sweptEnds(mk, made);
      bindSwept(b, id, 3000, Provenance::Generated, shape, made);
    }
    TopTools_IndexedMapOfShape all;
    TopExp::MapShapes(shape, TopAbs_FACE, all);
    for (int i = 1; i <= all.Extent(); ++i) {
      ElementKey existing;
      if (b.body().keyOf(all(i), existing)) continue;
      ElementKey k;
      k.feature = id; k.kind = Kind::Face; k.prov = Provenance::Generated;
      k.seed = hashCombine(3000, geometricDiscriminator(all(i)));
      b.bind(k, all(i));
    }
    b.deriveLowerCells();
    return b.take();
  } catch (const Standard_Failure&) { return Body(); }
}

Body loftAlong(FeatureId id, const std::vector<Profile>& sections, const TopoDS_Wire& centerline, const TopoDS_Wire& rail) {
  if (sections.size() < 2 || centerline.IsNull()) return Body();
  try {
    BRepOffsetAPI_MakePipeShell mk(centerline);
    if (!rail.IsNull()) mk.SetMode(rail, Standard_True, BRepFill_NoContact);
    else mk.SetMode(Standard_False);
    for (const auto& q : sections) { if (!q.ok()) return Body(); mk.Add(q.wire, Standard_False, Standard_True); }
    mk.Build(kernelProgress());
    if (!mk.IsDone() || !mk.MakeSolid()) return Body();
    const TopoDS_Shape shape = mk.Shape();
    if (shape.IsNull()) return Body();
    FeatureBuilder b(id);
    b.setShape(shape);
    {
      std::vector<SweptFace> made;
      for (std::size_t s = 0; s < sections.size(); ++s) sweptBy(mk, sections[s].wire, s + 1, &sections[s].edgeOwners, made);
      sweptEnds(mk, made);
      bindSwept(b, id, 3100, Provenance::Generated, shape, made);
    }
    TopTools_IndexedMapOfShape all;
    TopExp::MapShapes(shape, TopAbs_FACE, all);
    for (int i = 1; i <= all.Extent(); ++i) {
      ElementKey existing;
      if (b.body().keyOf(all(i), existing)) continue;
      ElementKey k;
      k.feature = id; k.kind = Kind::Face; k.prov = Provenance::Generated;
      k.seed = hashCombine(3100, geometricDiscriminator(all(i)));
      b.bind(k, all(i));
    }
    b.deriveLowerCells();
    return b.take();
  } catch (const Standard_Failure&) { return Body(); }
}

TopoDS_Wire helix(const gp_Ax2& axisAsGiven, double r, double pitch, double turns,
                  double taperRad, int edgesPerTurn, bool leftHand) {
  if (!std::isfinite(r) || !std::isfinite(pitch) || !std::isfinite(turns)) return TopoDS_Wire();
  if (r < Precision::Confusion() || turns <= 0 ||
      std::fabs(pitch) < Precision::Confusion()) return TopoDS_Wire();
  try {
    // The angle is measured the other way round for a left-hand helix, and
    // nothing else changes: it starts at the same point and rises the same.
    gp_Ax3 axis(axisAsGiven);
    if (leftHand) axis.YReverse();
    // A helix is a straight line in the parameter space of a cylinder, which is
    // how OCCT builds one: make the surface, draw the line on it, then ask for
    // the 3D edge. A taper uses a cone instead, and that is the whole
    // difference between a spring and a conical spring.
    const double height = pitch * turns;
    Handle(Geom_Surface) surf;
    double alongSlant = 1.0;        // how far along the surface one unit of height is
    if (std::fabs(taperRad) > Precision::Confusion()) {
      const double halfAngle = std::atan2(taperRad, height);
      surf = new Geom_ConicalSurface(axis, halfAngle, r);
      // A cone's second parameter runs along its SLANT, not up its axis. The
      // pitch is a rise along the axis: taken as a distance along the slant,
      // a tapered coil came out shorter than its turns times its pitch (by the
      // cosine of the taper) and widened less than its taper says.
      alongSlant = 1.0 / std::cos(halfAngle);
    } else {
      surf = new Geom_CylindricalSurface(axis, r);
    }
    // u is the angle, v the height along the axis.
    //
    // The trim is by ARC LENGTH in parameter space, not by u: gp_Dir2d
    // normalises, so trimming 0..2*pi*turns advances the ANGLE by only
    // cos(theta) of that and the coil comes out with too few turns. It still
    // looks exactly like a coil, which is why the volume test exists.
    const double slope = pitch * alongSlant / (2 * M_PI);
    const gp_Lin2d line(gp_Pnt2d(0, 0), gp_Dir2d(1, slope));
    const double param = 2 * M_PI * turns * std::hypot(1.0, slope);
    if (edgesPerTurn > 0) {
      // In pieces of a turn or less each. One edge winding round twenty
      // times sweeps faces that wind round twenty times, and a boolean
      // against those can return anything.
      const int n = std::max(1, int(std::ceil(turns * edgesPerTurn - 1e-9)));
      BRepBuilderAPI_MakeWire mw;
      for (int i = 0; i < n; ++i) {
        Handle(Geom2d_TrimmedCurve) piece = GCE2d_MakeSegment(line, param * i / n, param * (i + 1) / n).Value();
        TopoDS_Edge e = BRepBuilderAPI_MakeEdge(piece, surf).Edge();
        BRepLib::BuildCurves3d(e);
        mw.Add(e);
      }
      if (!mw.IsDone()) return TopoDS_Wire();
      return mw.Wire();
    }
    Handle(Geom2d_TrimmedCurve) seg = GCE2d_MakeSegment(line, 0.0, param).Value();
    TopoDS_Edge e = BRepBuilderAPI_MakeEdge(seg, surf).Edge();
    BRepLib::BuildCurves3d(e);
    BRepBuilderAPI_MakeWire mw(e);
    if (!mw.IsDone()) return TopoDS_Wire();
    return mw.Wire();
  } catch (const Standard_Failure&) { return TopoDS_Wire(); }
}

Body coilEx(FeatureId id, const gp_Ax2& axis, double r, double pitch, double turns, double wire,
            int section, int position, bool spiral, double taperRad) {
  if (section == 0 && position == 0 && !spiral && std::fabs(taperRad) < 1e-12) return coil(id, axis, r, pitch, turns, wire);
  if (wire < Precision::Confusion() || turns <= 0 || std::fabs(pitch) < Precision::Confusion()) return Body();
  try {
    // The section, in the plane through the axis at the start: rho out from
    // the axis, zeta along it.
    std::vector<std::pair<double, double>> outline;     // empty: a circle
    const double h = std::sqrt(3.0) * wire;              // an equilateral triangle on a 2w base
    if (section == 1) outline = {{-wire, -wire}, {wire, -wire}, {wire, wire}, {-wire, wire}};
    else if (section == 2) outline = {{-h / 3, -wire}, {2 * h / 3, 0}, {-h / 3, wire}};
    else if (section == 3) outline = {{h / 3, -wire}, {h / 3, wire}, {-2 * h / 3, 0}};
    double lo = -wire, hi = wire;
    for (const auto& q : outline) { lo = std::min(lo, q.first); hi = std::max(hi, q.first); }
    if (!outline.empty()) { lo = 1e300; hi = -1e300; for (const auto& q : outline) { lo = std::min(lo, q.first); hi = std::max(hi, q.first); } }
    // On, inside or outside the radius: the section's centre, so its far
    // side (inside) or near side (outside) lies on the radius.
    const double centre = position == 1 ? r - hi : position == 2 ? r - lo : r;
    if (centre + lo < Precision::Confusion()) return Body();
    const gp_Dir out = axis.XDirection(), up = axis.Direction();
    auto at = [&](double rho, double zeta) {
      return axis.Location().Translated(gp_Vec(out) * (centre + rho) + gp_Vec(up) * zeta);
    };
    TopoDS_Wire sec;
    if (outline.empty()) {
      sec = BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(gp_Circ(gp_Ax2(at(0, 0), axis.YDirection(), out), wire)).Edge()).Wire();
    } else {
      BRepBuilderAPI_MakePolygon poly;
      for (const auto& q : outline) poly.Add(at(q.first, q.second));
      poly.Close();
      sec = poly.Wire();
    }
    // The spine: a helix through the section's centre, or a flat spiral.
    TopoDS_Wire spine;
    if (spiral) {
      const int n = std::max(16, int(std::ceil(turns * 48)));
      Handle(TColgp_HArray1OfPnt) pts = new TColgp_HArray1OfPnt(1, n + 1);
      for (int i = 0; i <= n; ++i) {
        const double t = turns * i / n, a = 2 * M_PI * t, rr = centre + pitch * t;
        pts->SetValue(i + 1, axis.Location().Translated(gp_Vec(out) * (rr * std::cos(a)) + gp_Vec(axis.YDirection()) * (rr * std::sin(a))));
      }
      GeomAPI_Interpolate in(pts, Standard_False, 1e-9);
      in.Perform();
      if (!in.IsDone()) return Body();
      spine = BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(in.Curve()).Edge()).Wire();
    } else {
      spine = helix(axis, centre, pitch, turns, taperRad == 0 ? 0 : std::tan(taperRad) * pitch * turns);
    }
    if (spine.IsNull()) return Body();
    BRepOffsetAPI_MakePipeShell mk(spine);
    // Frenet: on a helix (and on a flat spiral) the frame turns with the
    // curve about the axis, so a section drawn through the axis stays in a
    // plane through the axis -- a thread's profile, not a tilted one.
    mk.SetMode(Standard_True);
    mk.Add(sec, Standard_False, Standard_False);
    mk.Build(kernelProgress());
    if (!mk.IsDone() || !mk.MakeSolid()) return Body();
    const TopoDS_Shape shape = mk.Shape();
    if (shape.IsNull()) return Body();
    GProp_GProps g;
    BRepGProp::VolumeProperties(shape, g);
    if (!(std::fabs(g.Mass()) > Precision::Confusion())) return Body();
    FeatureBuilder b(id);
    b.setShape(shape);
    // By the side of the section that swept each face and how far along the
    // coil it is; the two ends by which end. Not by where a face sits, which
    // every change of pitch, radius or turns moves.
    {
      std::vector<SweptFace> made;
      sweptBy(mk, sec, 1, nullptr, made);
      sweptEnds(mk, made);
      bindSwept(b, id, 0x434F494Cull, Provenance::Primitive, shape, made);
    }
    std::uint32_t k = 0;
    for (TopExp_Explorer e(shape, TopAbs_FACE); e.More(); e.Next(), ++k) {
      ElementKey existing;
      if (b.body().keyOf(e.Current(), existing)) continue;
      ElementKey key;
      key.feature = id; key.kind = Kind::Face; key.prov = Provenance::Primitive;
      key.seed = hashCombine(k, geometricDiscriminator(e.Current()));
      b.bind(key, e.Current());
    }
    b.deriveLowerCells();
    return b.take();
  } catch (const Standard_Failure&) { return Body(); }
}

Body coil(FeatureId id, const gp_Ax2& axis, double r, double pitch,
          double turns, double wireRadius) {
  if (wireRadius < Precision::Confusion()) return Body();
  const TopoDS_Wire spine = helix(axis, r, pitch, turns);
  if (spine.IsNull()) return Body();
  try {
    // The section sits at the start of the helix, square to it.
    const gp_Pnt start = axis.Location().Translated(gp_Vec(axis.XDirection()) * r);
    const gp_Ax2 sectionAx(start, axis.XDirection(), axis.Direction());
    BRepBuilderAPI_MakeEdge circ(gp_Circ(sectionAx, wireRadius));
    BRepBuilderAPI_MakeWire sec(circ.Edge());
    if (!sec.IsDone()) return Body();

    BRepOffsetAPI_MakePipeShell mk(spine);
    mk.SetMode(Standard_True);       // Frenet: a coil SHOULD follow the helix
    mk.Add(sec.Wire(), Standard_False, Standard_True);
    mk.Build(kernelProgress());
    if (!mk.IsDone() || !mk.MakeSolid()) return Body();
    const TopoDS_Shape out = mk.Shape();
    if (out.IsNull() || !BRepCheck_Analyzer(out).IsValid()) return Body();

    FeatureBuilder b(id);
    b.setShape(out);
    // Swept faces are named by what swept them and how far along, the ends
    // by which end, so a reference into a coil survives its pitch changing.
    {
      std::vector<SweptFace> made;
      sweptBy(mk, sec.Wire(), 1, nullptr, made);
      sweptEnds(mk, made);
      bindSwept(b, id, 0x434F494Cull, Provenance::Primitive, out, made);
    }
    std::uint32_t n = 0;
    for (TopExp_Explorer e(out, TopAbs_FACE); e.More(); e.Next(), ++n) {
      ElementKey existing;
      if (b.body().keyOf(e.Current(), existing)) continue;
      ElementKey k;
      k.feature = id; k.kind = Kind::Face; k.prov = Provenance::Primitive;
      k.seed = hashCombine(n, geometricDiscriminator(e.Current()));
      b.bind(k, e.Current());
    }
    b.deriveLowerCells();
    return b.take();
  } catch (const Standard_Failure&) { return Body(); }
}

Body pipe(FeatureId id, const TopoDS_Wire& path, double outer, double inner) {
  if (path.IsNull()) return Body();
  if (outer < Precision::Confusion() || inner >= outer) return Body();
  try {
    // The section is placed at the path's start, normal to it -- otherwise the
    // sweep begins with the profile edge-on and OCCT produces a degenerate
    // solid rather than an error.
    BRepAdaptor_CompCurve cc(path);
    gp_Pnt p0;
    gp_Vec t0;
    cc.D1(cc.FirstParameter(), p0, t0);
    if (t0.Magnitude() < Precision::Confusion()) return Body();
    const gp_Ax2 sec(p0, gp_Dir(t0));

    BRepBuilderAPI_MakeWire outerW(BRepBuilderAPI_MakeEdge(gp_Circ(sec, outer)).Edge());
    if (!outerW.IsDone()) return Body();

    BRepOffsetAPI_MakePipeShell mk(path);
    mk.SetMode(Standard_False);
    mk.SetTransitionMode(BRepBuilderAPI_RightCorner);   // legs meet at a sharp corner, as in sweep()
    mk.Add(outerW.Wire(), Standard_False, Standard_True);
    mk.Build(kernelProgress());
    if (!mk.IsDone() || !mk.MakeSolid()) return Body();
    TopoDS_Shape out = mk.Shape();
    // The outside by the leg of the path it runs along, the bore likewise,
    // the ends by which end -- followed through the cut that hollows it.
    std::vector<SweptFace> made;
    sweptBy(mk, outerW.Wire(), 1, nullptr, made);
    sweptEnds(mk, made);
    std::function<TopoDS_Shape(const TopoDS_Shape&)> after;

    std::unique_ptr<BRepAlgoAPI_Cut> bore;
    if (inner > Precision::Confusion()) {
      BRepBuilderAPI_MakeWire innerW(BRepBuilderAPI_MakeEdge(gp_Circ(sec, inner)).Edge());
      BRepOffsetAPI_MakePipeShell hollow(path);
      hollow.SetMode(Standard_False);
      hollow.SetTransitionMode(BRepBuilderAPI_RightCorner);
      hollow.Add(innerW.Wire(), Standard_False, Standard_True);
      hollow.Build(kernelProgress());
      if (hollow.IsDone() && hollow.MakeSolid()) {
        bore = std::make_unique<BRepAlgoAPI_Cut>(out, hollow.Shape(), kernelProgress());
        if (bore->IsDone() && !bore->Shape().IsNull()) {
          out = bore->Shape();
          sweptBy(hollow, innerW.Wire(), 2, nullptr, made);
          after = [&bore](const TopoDS_Shape& s) {
            if (bore->IsDeleted(s)) return TopoDS_Shape();
            const TopTools_ListOfShape& m = bore->Modified(s);
            return m.IsEmpty() ? s : m.First();
          };
        }
      }
    }
    if (out.IsNull()) return Body();

    FeatureBuilder b(id);
    b.setShape(out);
    bindSwept(b, id, 0x50495045ull, Provenance::Primitive, out, made, after);
    std::uint32_t n = 0;
    for (TopExp_Explorer e(out, TopAbs_FACE); e.More(); e.Next(), ++n) {
      ElementKey existing;
      if (b.body().keyOf(e.Current(), existing)) continue;
      ElementKey k;
      k.feature = id; k.kind = Kind::Face; k.prov = Provenance::Primitive;
      k.seed = hashCombine(n, geometricDiscriminator(e.Current()));
      b.bind(k, e.Current());
    }
    b.deriveLowerCells();
    return b.take();
  } catch (const Standard_Failure&) { return Body(); }
}


TopoDS_Face profileToFace(const Profile& p, bool& ok) { return profileFace(p, ok); }

}  // namespace fc
