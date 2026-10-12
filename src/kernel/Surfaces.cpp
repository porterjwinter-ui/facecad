#include "Surfaces.hpp"
#include "Watch.hpp"
#include "Features.hpp"
#include "SketchShape.hpp"
#include "Identity.inl"

#include <BOPAlgo_MakerVolume.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepAlgoAPI_Splitter.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakeSolid.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepBuilderAPI_Sewing.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepClass3d_SolidClassifier.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <BRepFeat_MakePrism.hxx>
#include <BRepFill.hxx>
#include <BRepFill_Filling.hxx>
#include <BRepLib.hxx>
#include <BRepLib_FindSurface.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <ShapeAnalysis_FreeBounds.hxx>
#include <TopTools_HSequenceOfShape.hxx>
#include <functional>
#include <BRepOffsetAPI_MakeOffset.hxx>
#include <BRepOffsetAPI_MakeOffsetShape.hxx>
#include <Precision.hxx>
#include <gp_Cone.hxx>
#include <gp_Cylinder.hxx>
#include <gp_Pln.hxx>
#include <gp_Sphere.hxx>
#include <gp_Torus.hxx>
#include <BRepOffsetAPI_MakePipeShell.hxx>
#include <BRepOffsetAPI_ThruSections.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <BRepPrimAPI_MakeRevol.hxx>
#include <BRepTools.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <GeomLProp_SLProps.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_IndexedDataMapOfShapeListOfShape.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopTools_ListOfShape.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>
#include <gp_Circ.hxx>
#include <gp_Elips.hxx>

#include <BRepAdaptor_Curve.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepGProp.hxx>
#include <GProp_GProps.hxx>
#include <TopoDS_Solid.hxx>
#include <TopoDS_Shell.hxx>
#include <cmath>

namespace fc {

std::vector<TopoDS_Wire> sketchWires(const sketch::Sketch& s, const gp_Pln& plane,
                                     const std::vector<sketch::EntityId>& ids) {
  std::vector<TopoDS_Wire> out;
  std::vector<sketch::EntityId> open;
  auto at = [&](double u, double v) {
    return plane.Location().Translated(gp_Vec(plane.Position().XDirection()) * u + gp_Vec(plane.Position().YDirection()) * v);
  };
  for (auto id : ids) {
    const sketch::Entity* e = s.entity(id);
    if (!e) continue;
    try {
      if (e->type == sketch::GeomType::Circle) {
        double cx, cy, r;
        if (!s.circleOf(id, cx, cy, r)) continue;
        gp_Circ c(gp_Ax2(at(cx, cy), plane.Axis().Direction(), plane.Position().XDirection()), r);
        out.push_back(BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(c).Edge()).Wire());
      } else if (e->type == sketch::GeomType::Ellipse) {
        double cx, cy, ma, mi, ang;
        if (!s.ellipseOf(id, cx, cy, ma, mi, ang)) continue;
        gp_Dir x = plane.Position().XDirection();
        x.Rotate(gp_Ax1(at(cx, cy), plane.Axis().Direction()), ang);
        gp_Elips el(gp_Ax2(at(cx, cy), plane.Axis().Direction(), x), ma, mi);
        out.push_back(BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(el).Edge()).Wire());
      } else if (e->type == sketch::GeomType::Line || e->type == sketch::GeomType::Arc ||
                 e->type == sketch::GeomType::BSpline) {
        open.push_back(id);
      }
    } catch (const Standard_Failure&) {}
  }
  // The rest chain together; disconnected runs become wires of their own.
  while (!open.empty()) {
    std::vector<sketch::EntityId> run{open.front()};
    open.erase(open.begin());
    bool grew = true;
    while (grew && !open.empty()) {
      grew = false;
      for (std::size_t i = 0; i < open.size(); ++i) {
        std::vector<sketch::EntityId> trial = run;
        trial.push_back(open[i]);
        if (!pathOf(s, plane, &trial).IsNull()) {
          run = trial;
          open.erase(open.begin() + std::ptrdiff_t(i));
          grew = true;
          break;
        }
      }
    }
    const TopoDS_Wire w = pathOf(s, plane, &run);
    if (!w.IsNull()) out.push_back(w);
  }
  return out;
}

Body namedSurface(FeatureId id, const TopoDS_Shape& shape, const SurfaceRoles& roles) {
  if (shape.IsNull()) return Body();
  FeatureBuilder b(id);
  b.setShape(shape);
  TopTools_IndexedMapOfShape faces;
  TopExp::MapShapes(shape, TopAbs_FACE, faces);
  // By what made each face, where that is known: a name from where the face
  // sits is a different name as soon as the feature is resized, and whatever
  // was built on the face is lost.
  for (const auto& [face, role] : roles) {
    const int at = face.IsNull() ? 0 : faces.FindIndex(face);
    if (!at) continue;
    ElementKey taken;
    if (b.body().keyOf(faces(at), taken)) continue;
    ElementKey k;
    k.feature = id; k.kind = Kind::Face; k.prov = Provenance::Generated;
    k.seed = hashCombine(0x53555246ull, hashCombine(0x524F4C45ull, role));
    // No two faces under one name, whatever the roles say.
    for (std::uint64_t again = 1; b.body().resolve(k).conf == Confidence::Exact; ++again) k.seed = hashCombine(k.seed, again);
    b.bind(k, faces(at));
  }
  std::vector<TopoDS_Shape> bare;
  for (int i = 1; i <= faces.Extent(); ++i) {
    ElementKey taken;
    if (!b.body().keyOf(faces(i), taken)) bare.push_back(faces(i));
  }
  if (bare.size() > 1) sortByPlace(bare);
  for (const auto& f : bare) {
    ElementKey k;
    k.feature = id; k.kind = Kind::Face; k.prov = Provenance::Generated;
    k.seed = hashCombine(0x53555246ull, geometricDiscriminator(f));
    // What a face looks like is a weak name -- two that look alike have the
    // same one -- so the second such gets one of its own, rather than
    // taking the first's away from it; second in the order of where they
    // are (see sortByPlace).
    for (std::uint64_t again = 1; b.body().resolve(k).conf == Confidence::Exact; ++again) k.seed = hashCombine(k.seed, again);
    b.bind(k, f);
  }
  b.deriveLowerCells();
  return b.take();
}

namespace {
TopoDS_Shape compoundOf(const std::vector<TopoDS_Shape>& parts) {
  if (parts.empty()) return TopoDS_Shape();
  if (parts.size() == 1) return parts.front();
  BRep_Builder bb;
  TopoDS_Compound c;
  bb.MakeCompound(c);
  for (const auto& p : parts) bb.Add(c, p);
  return c;
}

// The faces the algorithm says each edge of `wire` made, numbered by the
// wire (`wireNo`), the edge's place in it and, where one edge made several
// faces, which. `asSwept` is the edge as the algorithm was given it, when
// that is a moved copy of the wire's own.
template <class Maker>
void rolesOf(Maker& mk, const TopoDS_Shape& wire, std::uint64_t wireNo, SurfaceRoles* roles,
             const std::function<TopoDS_Shape(const TopoDS_Shape&)>& asSwept = {}) {
  if (!roles) return;
  TopTools_IndexedMapOfShape edges;
  TopExp::MapShapes(wire, TopAbs_EDGE, edges);
  for (int i = 1; i <= edges.Extent(); ++i) {
    TopTools_ListOfShape gen;
    try {
      const TopTools_ListOfShape& g = mk.Generated(asSwept ? asSwept(edges(i)) : edges(i));
      for (TopTools_ListOfShape::Iterator it(g); it.More(); it.Next()) gen.Append(it.Value());
    } catch (...) {}
    std::uint64_t n = 0;
    for (TopTools_ListOfShape::Iterator it(gen); it.More(); it.Next())
      if (it.Value().ShapeType() == TopAbs_FACE) roles->push_back({it.Value(), hashCombine(hashCombine(wireNo, std::uint64_t(i)), n++)});
  }
}
}  // namespace

TopoDS_Shape surfaceExtrude(const std::vector<TopoDS_Wire>& wires, const gp_Vec& along, bool symmetric, SurfaceRoles* roles) {
  std::vector<TopoDS_Shape> parts;
  try {
    std::uint64_t wireNo = 0;
    for (const auto& w : wires) {
      ++wireNo;
      gp_Trsf t;
      if (symmetric) t.SetTranslation(along * -0.5);
      BRepBuilderAPI_Transform placed(w, t, Standard_True);
      const TopoDS_Shape src = symmetric ? placed.Shape() : TopoDS_Shape(w);
      BRepPrimAPI_MakePrism mk(src, along);
      parts.push_back(mk.Shape());
      if (symmetric) rolesOf(mk, w, wireNo, roles, [&](const TopoDS_Shape& e) { return placed.ModifiedShape(e); });
      else rolesOf(mk, w, wireNo, roles);
    }
  } catch (const Standard_Failure&) { return TopoDS_Shape(); }
  return compoundOf(parts);
}

TopoDS_Shape surfaceRevolve(const std::vector<TopoDS_Wire>& wires, const gp_Ax1& axis, double angle, SurfaceRoles* roles) {
  std::vector<TopoDS_Shape> parts;
  try {
    std::uint64_t wireNo = 0;
    for (const auto& w : wires) {
      BRepPrimAPI_MakeRevol mk(w, axis, angle);
      parts.push_back(mk.Shape());
      rolesOf(mk, w, ++wireNo, roles);
    }
  } catch (const Standard_Failure&) { return TopoDS_Shape(); }
  return compoundOf(parts);
}

TopoDS_Shape surfaceSweep(const TopoDS_Wire& profile, const TopoDS_Wire& path, SurfaceRoles* roles) {
  // Turned to stand square to the path where it starts -- or, when the profile
  // has no plane of its own to turn (one straight line: the plainest ribbon
  // there is, which the kernel refuses to "correct"), swept as it was drawn.
  for (const bool correct : {true, false}) {
    try {
      BRepOffsetAPI_MakePipeShell mk(path);
      mk.SetMode(Standard_False);
      mk.Add(profile, Standard_False, correct ? Standard_True : Standard_False);
      mk.Build(kernelProgress());
      if (!mk.IsDone() || mk.Shape().IsNull()) continue;
      rolesOf(mk, profile, 1, roles);
      return mk.Shape();
    } catch (const Standard_Failure&) {}
  }
  return TopoDS_Shape();
}

TopoDS_Shape surfaceLoft(const std::vector<TopoDS_Wire>& sections, bool ruled, SurfaceRoles* roles) {
  if (sections.size() < 2) return TopoDS_Shape();
  try {
    BRepOffsetAPI_ThruSections mk(Standard_False, ruled ? Standard_True : Standard_False);
    for (const auto& w : sections) mk.AddWire(w);
    mk.CheckCompatibility(Standard_True);
    mk.Build(kernelProgress());
    if (!mk.IsDone()) return TopoDS_Shape();
    for (std::size_t s = 0; s < sections.size(); ++s) rolesOf(mk, sections[s], s + 1, roles);
    return mk.Shape();
  } catch (const Standard_Failure&) { return TopoDS_Shape(); }
}

TopoDS_Shape surfacePatch(const std::vector<TopoDS_Shape>& boundaryEdges, SurfaceRoles* roles) {
  if (boundaryEdges.empty()) return TopoDS_Shape();
  try {
    // The edges as the loops they make. Each closed loop is patched on its
    // own; a boundary that does not close encloses nothing, and is refused
    // (filled anyway, it came back as a face that fails every check -- and of
    // two loops only one was patched, the other dropped without a word).
    Handle(TopTools_HSequenceOfShape) edges = new TopTools_HSequenceOfShape, loops;
    for (const auto& s : boundaryEdges)
      for (TopExp_Explorer e(s, TopAbs_EDGE); e.More(); e.Next()) edges->Append(e.Current());
    ShapeAnalysis_FreeBounds::ConnectEdgesToWires(edges, 1e-6, Standard_False, loops);
    if (loops.IsNull() || loops->IsEmpty()) return TopoDS_Shape();
    std::vector<TopoDS_Shape> patches;
    for (int i = 1; i <= loops->Length(); ++i) {
      const TopoDS_Wire loop = TopoDS::Wire(loops->Value(i));
      if (!BRep_Tool::IsClosed(loop)) return TopoDS_Shape();
      TopoDS_Face face;
      BRepLib_FindSurface fs(loop, 1e-6, Standard_True);
      if (fs.Found()) {
        BRepBuilderAPI_MakeFace mf(loop, Standard_True);
        if (mf.IsDone()) face = mf.Face();
      }
      if (face.IsNull()) {
        // Not flat: a filling surface through the boundary.
        BRepFill_Filling fill;
        for (TopExp_Explorer e(loop, TopAbs_EDGE); e.More(); e.Next()) fill.Add(TopoDS::Edge(e.Current()), GeomAbs_C0);
        fill.Build();
        if (!fill.IsDone()) return TopoDS_Shape();
        face = fill.Face();
      }
      if (face.IsNull() || !BRepCheck_Analyzer(face).IsValid()) return TopoDS_Shape();
      if (roles) roles->push_back({face, std::uint64_t(i)});       // the patch of the n-th loop
      patches.push_back(face);
    }
    return compoundOf(patches);
  } catch (const Standard_Failure&) { return TopoDS_Shape(); }
}

TopoDS_Shape surfaceOffset(const std::vector<TopoDS_Shape>& faces, double distance, SurfaceRoles* roles) {
  std::vector<TopoDS_Shape> parts;
  try {
    std::uint64_t faceNo = 0;
    for (const auto& f : faces) {
      ++faceNo;
      BRepOffsetAPI_MakeOffsetShape mo;
      mo.PerformBySimple(f, distance);
      if (!mo.IsDone()) return TopoDS_Shape();
      parts.push_back(mo.Shape());
      // The offset of the n-th picked face.
      std::uint64_t n = 0;
      if (roles)
        for (TopExp_Explorer x(mo.Shape(), TopAbs_FACE); x.More(); x.Next()) roles->push_back({x.Current(), hashCombine(faceNo, n++)});
    }
  } catch (const Standard_Failure&) { return TopoDS_Shape(); }
  return compoundOf(parts);
}

TopoDS_Shape surfaceRuled(const TopoDS_Shape& body, const std::vector<TopoDS_Shape>& edges, double distance,
                          double angle, bool tangent, SurfaceRoles* roles) {
  std::vector<TopoDS_Shape> parts;
  try {
    TopTools_IndexedDataMapOfShapeListOfShape ef;
    TopExp::MapShapesAndAncestors(body, TopAbs_EDGE, TopAbs_FACE, ef);
    std::uint64_t edgeNo = 0;
    for (const auto& es : edges) {
      ++edgeNo;
      const TopoDS_Edge e = TopoDS::Edge(es);
      const int i = ef.FindIndex(e);
      if (i == 0 || ef(i).IsEmpty()) continue;
      const TopoDS_Face f = TopoDS::Face(ef(i).First());
      // The direction at the edge's middle: the face's normal, or across
      // the face (tangent), turned by the angle about the edge.
      BRepAdaptor_Curve c(e);
      gp_Pnt mid; gp_Vec t;
      c.D1((c.FirstParameter() + c.LastParameter()) / 2, mid, t);
      BRepAdaptor_Surface su(f);
      double u = 0, v = 0, best = 1e300;
      for (int a = 0; a <= 10; ++a)
        for (int b = 0; b <= 10; ++b) {
          const double uu = su.FirstUParameter() + (su.LastUParameter() - su.FirstUParameter()) * a / 10;
          const double vv = su.FirstVParameter() + (su.LastVParameter() - su.FirstVParameter()) * b / 10;
          const double d = su.Value(uu, vv).Distance(mid);
          if (d < best) { best = d; u = uu; v = vv; }
        }
      GeomLProp_SLProps pr(su.Surface().Surface(), u, v, 1, 1e-7);
      if (!pr.IsNormalDefined()) continue;
      gp_Vec n(pr.Normal());
      if (f.Orientation() == TopAbs_REVERSED) n.Reverse();
      gp_Vec dir = n;
      if (tangent) {
        dir = gp_Vec(n).Crossed(t);
        // Away from the face, not into it.
        GProp_GProps g;
        BRepGProp::SurfaceProperties(f, g);
        if (dir.Dot(gp_Vec(g.CentreOfMass(), mid)) < 0) dir.Reverse();
      }
      if (dir.Magnitude() < 1e-12 || t.Magnitude() < 1e-12) continue;
      dir.Normalize();
      dir.Rotate(gp_Ax1(mid, gp_Dir(t)), angle);
      gp_Trsf move;
      move.SetTranslation(dir * distance);
      const TopoDS_Edge far = TopoDS::Edge(BRepBuilderAPI_Transform(e, move, Standard_True).Shape());
      parts.push_back(BRepFill::Face(e, far));
      if (roles) roles->push_back({parts.back(), edgeNo});      // the face ruled from the n-th picked edge
    }
  } catch (const Standard_Failure&) { return TopoDS_Shape(); }
  return compoundOf(parts);
}

TopoDS_Shape stitch(const std::vector<TopoDS_Shape>& parts, double tolerance) {
  try {
    BRepBuilderAPI_Sewing sew(tolerance);
    for (const auto& p : parts) sew.Add(p);
    sew.Perform();
    TopoDS_Shape out = sew.SewedShape();
    // Shells that close up become solids.
    BRep_Builder bb;
    TopoDS_Compound c;
    bb.MakeCompound(c);
    int n = 0;
    for (TopExp_Explorer s(out, TopAbs_SHELL); s.More(); s.Next()) {
      const TopoDS_Shell sh = TopoDS::Shell(s.Current());
      if (BRep_Tool::IsClosed(sh)) {
        BRepBuilderAPI_MakeSolid ms(sh);
        if (ms.IsDone()) {
          TopoDS_Solid so = ms.Solid();
          BRepLib::OrientClosedSolid(so);
          bb.Add(c, so);
          ++n;
          continue;
        }
      }
      bb.Add(c, sh);
      ++n;
    }
    for (TopExp_Explorer f(out, TopAbs_FACE, TopAbs_SHELL); f.More(); f.Next()) { bb.Add(c, f.Current()); ++n; }
    return n ? TopoDS_Shape(c) : out;
  } catch (const Standard_Failure&) { return TopoDS_Shape(); }
}

TopoDS_Shape untrimFace(const TopoDS_Shape& face) {
  try {
    const TopoDS_Face f = TopoDS::Face(face);
    BRepBuilderAPI_MakeFace mf(BRep_Tool::Surface(f), BRepTools::OuterWire(f), Standard_True);
    if (!mf.IsDone()) return TopoDS_Shape();
    TopoDS_Face out = mf.Face();
    BRepLib::BuildCurves3d(out);
    if (f.Orientation() == TopAbs_REVERSED) out.Reverse();
    return out;
  } catch (const Standard_Failure&) { return TopoDS_Shape(); }
}

// A face grown past its edges, keeping the outline it has. (OCCT's own
// BRepLib::ExtendFace builds a new face on the rectangle of the old one's
// parameters: a disc came back a square, a triangle a rectangle, and an arc
// drawn from the surface's zero angle grew at one end only.)
TopoDS_Shape extendFace(const TopoDS_Shape& face, double distance) {
  try {
    if (!(distance > Precision::Confusion())) return TopoDS_Shape();
    const TopoDS_Face f = TopoDS::Face(face);
    const TopoDS_Face fwd = TopoDS::Face(f.Oriented(TopAbs_FORWARD));
    const Handle(Geom_Surface) surf = BRep_Tool::Surface(fwd);
    auto areaOf = [](const TopoDS_Shape& s) { GProp_GProps g; BRepGProp::SurfaceProperties(s, g); return std::fabs(g.Mass()); };
    const double had = areaOf(fwd);
    auto finish = [&](TopoDS_Face out) {
      if (out.IsNull() || !(areaOf(out) > had)) return TopoDS_Shape();
      BRepLib::BuildCurves3d(out);
      if (f.Orientation() == TopAbs_REVERSED) out.Reverse();
      return TopoDS_Shape(out);
    };

    gp_Pln pl;
    if (flatPlane(fwd, pl)) {
      // Flat: the outline moved outward in its plane, corners kept as
      // corners. Holes in the face stay the holes they are.
      const TopoDS_Wire outer = BRepTools::OuterWire(fwd);
      BRepBuilderAPI_MakeFace filled(surf, outer, Standard_True);
      if (!filled.IsDone()) return TopoDS_Shape();
      for (double way : {distance, -distance}) {            // which sign is "out" follows the wire's sense
        BRepOffsetAPI_MakeOffset grow(filled.Face(), GeomAbs_Intersection);
        grow.Perform(way);
        if (!grow.IsDone() || grow.Shape().IsNull()) continue;
        TopExp_Explorer w(grow.Shape(), TopAbs_WIRE);
        if (!w.More()) continue;
        const TopoDS_Wire grown = TopoDS::Wire(w.Current());
        w.Next();
        if (w.More()) continue;                              // the outline fell apart
        BRepBuilderAPI_MakeFace mf(surf, grown, Standard_True);
        if (!mf.IsDone() || !(areaOf(mf.Face()) > areaOf(filled.Face()))) continue;
        for (TopExp_Explorer in(fwd, TopAbs_WIRE); in.More(); in.Next())
          if (!in.Current().IsSame(outer)) mf.Add(TopoDS::Wire(in.Current()));
        return finish(mf.Face());
      }
      return TopoDS_Shape();
    }

    // Curved: only a face that is the whole rectangle of its parameters can
    // be grown without inventing an outline -- the sheet a surface extrude,
    // revolve or loft makes. Anything trimmed is refused rather than squared.
    double u0, u1, v0, v1;
    BRepTools::UVBounds(fwd, u0, u1, v0, v1);
    BRepBuilderAPI_MakeFace whole(surf, u0, u1, v0, v1, 1e-7);
    if (!whole.IsDone() || std::fabs(areaOf(whole.Face()) - had) > 1e-6 * std::max(1.0, had)) return TopoDS_Shape();
    BRepAdaptor_Surface sa(fwd);
    const double vm = 0.5 * (v0 + v1);
    double du = 0, dv = 0;
    bool known = true, vTurns = false;
    switch (sa.GetType()) {
      case GeomAbs_Cylinder: du = distance / sa.Cylinder().Radius(); dv = distance; break;
      case GeomAbs_Cone: {
        const double r = std::fabs(sa.Cone().RefRadius() + vm * std::sin(sa.Cone().SemiAngle()));
        du = distance / std::max(r, 1e-6); dv = distance;
        break;
      }
      case GeomAbs_Sphere:
        du = distance / std::max(sa.Sphere().Radius() * std::cos(vm), 1e-6);
        dv = distance / sa.Sphere().Radius();
        break;
      case GeomAbs_Torus:
        du = distance / std::max(sa.Torus().MajorRadius() + sa.Torus().MinorRadius() * std::cos(vm), 1e-6);
        dv = distance / sa.Torus().MinorRadius();
        vTurns = true;
        break;
      default: known = false; break;
    }
    if (!known) {
      // A free-form sheet: OCCT extends the surface itself, and for a
      // parameter rectangle its answer is the face asked for.
      TopoDS_Face out;
      BRepLib::ExtendFace(fwd, distance, Standard_True, Standard_True, Standard_True, Standard_True, out);
      return finish(out);
    }
    // Never past a whole turn, nor over a sphere's pole.
    du = std::max(0.0, std::min(du, 0.5 * (2 * M_PI - (u1 - u0))));
    if (vTurns) dv = std::max(0.0, std::min(dv, 0.5 * (2 * M_PI - (v1 - v0))));
    double va = v0 - dv, vb = v1 + dv;
    if (sa.GetType() == GeomAbs_Sphere) { va = std::max(va, -M_PI / 2); vb = std::min(vb, M_PI / 2); }
    BRepBuilderAPI_MakeFace grown(surf, u0 - du, u1 + du, va, vb, 1e-7);
    if (!grown.IsDone()) return TopoDS_Shape();
    return finish(grown.Face());
  } catch (const Standard_Failure&) { return TopoDS_Shape(); }
}

TopoDS_Shape trimSurface(const TopoDS_Shape& surface, const TopoDS_Shape& tool, int keep, const gp_Pnt& discardNear) {
  try {
    BRepAlgoAPI_Splitter sp;
    TopTools_ListOfShape args, tools;
    args.Append(surface);
    tools.Append(tool);
    sp.SetArguments(args);
    sp.SetTools(tools);
    sp.Build(kernelProgress());
    if (!sp.IsDone()) return TopoDS_Shape();
    // Throw away the piece nearest the point; keep the rest.
    std::vector<TopoDS_Shape> pieces;
    for (TopExp_Explorer f(sp.Shape(), TopAbs_FACE); f.More(); f.Next()) pieces.push_back(f.Current());
    if (pieces.size() < 2) return TopoDS_Shape();
    auto areaOf = [](const TopoDS_Shape& f) { GProp_GProps g; BRepGProp::SurfaceProperties(f, g); return g.Mass(); };
    if (keep == 0 || keep == 1) {
      // 0: keep the largest piece only; 1: throw the smallest away.
      std::size_t big = 0, small = 0;
      for (std::size_t i = 1; i < pieces.size(); ++i) {
        if (areaOf(pieces[i]) > areaOf(pieces[big])) big = i;
        if (areaOf(pieces[i]) < areaOf(pieces[small])) small = i;
      }
      if (keep == 0) pieces = {pieces[big]};
      else pieces.erase(pieces.begin() + std::ptrdiff_t(small));
    } else {
      std::size_t worst = 0;
      double best = 1e300;
      for (std::size_t i = 0; i < pieces.size(); ++i) {
        BRepExtrema_DistShapeShape d(pieces[i], BRepBuilderAPI_MakeVertex(discardNear).Vertex());
        d.Perform();
        if (d.IsDone() && d.Value() < best) { best = d.Value(); worst = i; }
      }
      pieces.erase(pieces.begin() + std::ptrdiff_t(worst));
    }
    return stitch(pieces, 1e-6);
  } catch (const Standard_Failure&) { return TopoDS_Shape(); }
}

std::vector<TopoDS_Shape> boundaryCells(const std::vector<TopoDS_Shape>& tools) {
  std::vector<TopoDS_Shape> out;
  try {
    BOPAlgo_MakerVolume mv;
    TopTools_ListOfShape args;
    for (const auto& t : tools) args.Append(t);
    mv.SetArguments(args);
    mv.SetIntersect(Standard_True);
    mv.Perform();
    if (mv.HasErrors()) return out;
    for (TopExp_Explorer s(mv.Shape(), TopAbs_SOLID); s.More(); s.Next()) out.push_back(s.Current());
  } catch (const Standard_Failure&) {}
  return out;
}

TopoDS_Shape replaceFace(const TopoDS_Shape& solid, const TopoDS_Shape& face, const TopoDS_Shape& target) {
  try {
    const TopoDS_Face f = TopoDS::Face(face);
    BRepAdaptor_Surface su(f);
    GProp_GProps g;
    BRepGProp::SurfaceProperties(f, g);
    const gp_Pnt c = g.CentreOfMass();
    double u = (su.FirstUParameter() + su.LastUParameter()) / 2, v = (su.FirstVParameter() + su.LastVParameter()) / 2;
    GeomLProp_SLProps pr(su.Surface().Surface(), u, v, 1, 1e-7);
    if (!pr.IsNormalDefined()) return TopoDS_Shape();
    gp_Dir n = pr.Normal();
    if (f.Orientation() == TopAbs_REVERSED) n.Reverse();
    // Which way the target is: grow out to it, or cut back to it.
    BRepExtrema_DistShapeShape d(BRepBuilderAPI_MakeVertex(c).Vertex(), target);
    d.Perform();
    if (!d.IsDone() || d.NbSolution() == 0) return TopoDS_Shape();
    const bool outward = gp_Vec(c, d.PointOnShape2(1)).Dot(gp_Vec(n)) > 0;
    // The target as an unbounded-enough face to stop against.
    TopoDS_Face until;
    for (TopExp_Explorer e(target, TopAbs_FACE); e.More(); e.Next()) { until = TopoDS::Face(e.Current()); break; }
    if (until.IsNull()) return TopoDS_Shape();
    TopoDS_Face big = TopoDS::Face(extendFace(until, 1e3));
    if (big.IsNull()) big = until;
    BRepFeat_MakePrism prism(solid, f, f, outward ? n : n.Reversed(), outward ? 1 : 0, Standard_True);
    prism.Perform(big);
    if (!prism.IsDone()) return TopoDS_Shape();
    return prism.Shape();
  } catch (const Standard_Failure&) { return TopoDS_Shape(); }
}

}  // namespace fc
