// A setup worked out against the model: its work coordinate system by
// definition, its stock, the placements of a pattern, the model as triangles.

#include "Cam.hpp"
#include "CamText.hpp"
#include "Features.hpp"

#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepBndLib.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepGProp.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <Bnd_Box.hxx>
#include <GProp_GProps.hxx>
#include <Poly_Triangulation.hxx>
#include <Standard_Failure.hxx>
#include <TopExp.hxx>
#include <TopLoc_Location.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>
#include <gp_Ax2.hxx>
#include <gp_Circ.hxx>
#include <gp_Cone.hxx>
#include <gp_Cylinder.hxx>
#include <gp_Pln.hxx>
#include <gp_Vec.hxx>

#include <algorithm>
#include <cmath>

namespace fc::cam {

bool shapeOf(const Model& m, const ElementKey& k, TopoDS_Shape& out, std::string* why) {
  if (!m.body) return refuse(why, "No model");
  const Resolved r = m.body->resolve(k);
  if (r.conf == Confidence::Lost || r.shapes.empty()) return refuse(why, "A picked element is gone");
  if (r.conf == Confidence::Ambiguous || r.shapes.size() > 1) return refuse(why, "A picked element is now several");
  out = r.shapes.front();
  return true;
}

bool boxIn(const TopoDS_Shape& s, const gp_Trsf& toFrame, gp_Pnt& lo, gp_Pnt& hi) {
  if (s.IsNull()) return false;
  Bnd_Box box;
  // The shape is placed in the frame, not rebuilt there, and its box taken
  // along the frame's own axes: tight, and without the slack the kernel
  // otherwise adds for its tolerances.
  BRepBndLib::AddOptimal(s.Moved(TopLoc_Location(toFrame)), box, Standard_False, Standard_False);
  if (box.IsVoid()) return false;
  double x0, y0, z0, x1, y1, z1;
  box.Get(x0, y0, z0, x1, y1, z1);
  lo = gp_Pnt(x0, y0, z0);
  hi = gp_Pnt(x1, y1, z1);
  return true;
}

gp_Pnt SetupGeometry::toSetupPoint(const gp_Pnt& model) const { return model.Transformed(toSetup); }
gp_Pnt SetupGeometry::toModelPoint(const gp_Pnt& setup) const { return setup.Transformed(toSetup.Inverted()); }

namespace {

// A direction, and what else the thing it was taken from says: a particular
// line (the axis of a round face), or at least a point (of a flat face).
struct Located {
  gp_Dir dir = gp_Dir(0, 0, 1);
  gp_Pnt on;
  bool   line = false, point = false;
};

bool axisOf(const AxisRef& a, const Model& m, Located& out, std::string* why) {
  Located r;
  switch (a.from) {
    case AxisRef::From::ModelX: r.dir = gp_Dir(1, 0, 0); r.line = r.point = true; break;
    case AxisRef::From::ModelY: r.dir = gp_Dir(0, 1, 0); r.line = r.point = true; break;
    case AxisRef::From::ModelZ: r.dir = gp_Dir(0, 0, 1); r.line = r.point = true; break;
    case AxisRef::From::Typed:
      if (std::hypot(a.x, std::hypot(a.y, a.z)) < 1e-12) return refuse(why, "No direction typed");
      r.dir = gp_Dir(a.x, a.y, a.z);
      break;
    case AxisRef::From::Face: {
      TopoDS_Shape s;
      if (!shapeOf(m, a.key, s, why)) return false;
      if (s.ShapeType() != TopAbs_FACE) return refuse(why, "Not a face");
      const TopoDS_Face f = TopoDS::Face(s);
      gp_Pln pl;
      if (flatPlane(f, pl)) {
        // Out of the part: the plane as it looks, turned for a face that is
        // used the other way round.
        gp_Dir n = asItLooks(pl).Axis().Direction();
        if (f.Orientation() == TopAbs_REVERSED) n.Reverse();
        r.dir = n;
        r.on = pl.Location();
        r.point = true;
      } else {
        const BRepAdaptor_Surface sf(f);
        gp_Ax1 ax;
        if (sf.GetType() == GeomAbs_Cylinder) ax = sf.Cylinder().Axis();
        else if (sf.GetType() == GeomAbs_Cone) ax = sf.Cone().Axis();
        else return refuse(why, "Face is neither flat nor round");
        r.dir = ax.Direction();
        r.on = ax.Location();
        r.line = r.point = true;
      }
      break;
    }
    case AxisRef::From::Edge: {
      TopoDS_Shape s;
      if (!shapeOf(m, a.key, s, why)) return false;
      if (s.ShapeType() != TopAbs_EDGE) return refuse(why, "Not an edge");
      const TopoDS_Edge e = TopoDS::Edge(s);
      const BRepAdaptor_Curve c(e);
      if (c.GetType() == GeomAbs_Line) {
        gp_Pnt p0 = c.Value(c.FirstParameter()), p1 = c.Value(c.LastParameter());
        if (e.Orientation() == TopAbs_REVERSED) std::swap(p0, p1);
        if (p0.Distance(p1) < 1e-12) return refuse(why, "Edge has no length");
        r.dir = gp_Dir(gp_Vec(p0, p1));
        r.on = p0;
      } else if (c.GetType() == GeomAbs_Circle) {
        r.dir = c.Circle().Axis().Direction();
        r.on = c.Circle().Location();
      } else return refuse(why, "Edge is neither straight nor round");
      r.line = r.point = true;
      break;
    }
  }
  if (a.flip) r.dir.Reverse();
  out = r;
  return true;
}

// The part of `other` that is square to `keep`.
bool squared(const gp_Dir& keep, const gp_Dir& other, gp_Dir& out) {
  const gp_Vec v = gp_Vec(other) - gp_Vec(keep) * gp_Vec(other).Dot(gp_Vec(keep));
  if (v.Magnitude() < 1e-9) return false;
  out = gp_Dir(v);
  return true;
}

bool axesOf(const WorkFrame& f, const Model& m, gp_Dir& X, gp_Dir& Y, gp_Dir& Z, gp_Ax1& zLine, bool& zIsLine, std::string* why) {
  zLine = gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1));
  zIsLine = true;
  if (f.orientation == WorkFrame::Orientation::Model) {
    X = gp_Dir(1, 0, 0); Y = gp_Dir(0, 1, 0); Z = gp_Dir(0, 0, 1);
    return true;
  }
  if (f.orientation == WorkFrame::Orientation::Typed) {
    const gp_Vec x(f.tx[0], f.tx[1], f.tx[2]), y(f.ty[0], f.ty[1], f.ty[2]), z(f.tz[0], f.tz[1], f.tz[2]);
    const double eps = 1e-6;
    const bool unit = std::fabs(x.Magnitude() - 1) < eps && std::fabs(y.Magnitude() - 1) < eps && std::fabs(z.Magnitude() - 1) < eps;
    if (!unit || std::fabs(x.Dot(y)) > eps || std::fabs(y.Dot(z)) > eps || x.Crossed(y).Dot(z) < 1 - eps)
      return refuse(why, "Typed axes are not square");
    X = gp_Dir(x); Y = gp_Dir(y); Z = gp_Dir(z);
    zLine = gp_Ax1(gp_Pnt(0, 0, 0), Z);
    return true;
  }
  Located a, b;
  if (!axisOf(f.first, m, a, why) || !axisOf(f.second, m, b, why)) return false;
  // The first axis is taken as it is; the second gives the rest of the
  // frame, and only the part of it square to the first can.
  gp_Dir second;
  if (!squared(a.dir, b.dir, second)) return refuse(why, "The two axes run the same way");
  switch (f.orientation) {
    case WorkFrame::Orientation::ZAndX: Z = a.dir; X = second; Y = Z.Crossed(X); break;
    case WorkFrame::Orientation::ZAndY: Z = a.dir; Y = second; X = Y.Crossed(Z); break;
    default: X = a.dir; Y = second; Z = X.Crossed(Y); break;
  }
  if (f.orientation == WorkFrame::Orientation::XAndY) { zLine = gp_Ax1(gp_Pnt(0, 0, 0), Z); zIsLine = false; }
  else { zLine = gp_Ax1(a.line ? a.on : gp_Pnt(0, 0, 0), Z); zIsLine = a.line; }
  return true;
}

// The boxes a point may be taken from, measured in `axes`.
struct Boxes {
  gp_Ax3 axes;
  gp_Pnt stockLo, stockHi, modelLo, modelHi;
  gp_Ax1 zLine;
};

bool pointOf(const PointRef& p, const Model& m, const Boxes& b, gp_Pnt& out, std::string* why) {
  auto side = [](BoxSide s, double lo, double hi) { return s == BoxSide::Min ? lo : s == BoxSide::Max ? hi : (lo + hi) / 2; };
  auto inModel = [&](double x, double y, double z) {
    return b.axes.Location().Translated(gp_Vec(b.axes.XDirection()) * x + gp_Vec(b.axes.YDirection()) * y + gp_Vec(b.axes.Direction()) * z);
  };
  // Where the Z axis is as high as `z` is in the boxes' own frame.
  auto onAxis = [&](double z) {
    const gp_Vec along(b.axes.Direction());
    const double at = gp_Vec(b.axes.Location(), b.zLine.Location()).Dot(along);
    return b.zLine.Location().Translated(along * (z - at));
  };
  switch (p.from) {
    case PointRef::From::ModelOrigin: out = gp_Pnt(0, 0, 0); return true;
    case PointRef::From::Typed: out = gp_Pnt(p.x, p.y, p.z); return true;
    case PointRef::From::StockBox:
      out = inModel(side(p.bx, b.stockLo.X(), b.stockHi.X()), side(p.by, b.stockLo.Y(), b.stockHi.Y()), side(p.bz, b.stockLo.Z(), b.stockHi.Z()));
      return true;
    case PointRef::From::ModelBox:
      out = inModel(side(p.bx, b.modelLo.X(), b.modelHi.X()), side(p.by, b.modelLo.Y(), b.modelHi.Y()), side(p.bz, b.modelLo.Z(), b.modelHi.Z()));
      return true;
    case PointRef::From::StockFront: out = onAxis(b.stockHi.Z()); return true;
    case PointRef::From::StockBack:  out = onAxis(b.stockLo.Z()); return true;
    case PointRef::From::ModelFront: out = onAxis(b.modelHi.Z()); return true;
    case PointRef::From::ModelBack:  out = onAxis(b.modelLo.Z()); return true;
    case PointRef::From::Picked: {
      TopoDS_Shape s;
      if (!shapeOf(m, p.key, s, why)) return false;
      if (s.ShapeType() == TopAbs_VERTEX) { out = BRep_Tool::Pnt(TopoDS::Vertex(s)); return true; }
      if (s.ShapeType() == TopAbs_EDGE) {
        const BRepAdaptor_Curve c(TopoDS::Edge(s));
        if (c.GetType() == GeomAbs_Line) { out = c.Value((c.FirstParameter() + c.LastParameter()) / 2); return true; }
        if (c.GetType() == GeomAbs_Circle) { out = c.Circle().Location(); return true; }
      }
      return refuse(why, "Pick a corner, a straight edge or a circle");
    }
  }
  return refuse(why, "No such point");
}

TopoDS_Shape together(const std::vector<TopoDS_Shape>& shapes) {
  BRep_Builder build;
  TopoDS_Compound all;
  build.MakeCompound(all);
  for (const TopoDS_Shape& s : shapes) build.Add(all, s);
  return all;
}

const TopoDS_Shape* bodyNamed(const Model& m, FeatureId id) {
  for (const auto& p : m.parts) if (p.first == id) return &p.second;
  return nullptr;
}

bool gatherBodies(const Setup& s, const Model& m, TopoDS_Shape& model, TopoDS_Shape& fixtures, std::string* why) {
  const FeatureId stockBody = s.stock.kind == StockKind::FromSolid ? s.stock.solid : 0;
  if (m.parts.empty()) {
    // The design did not say what its bodies are: there is only "all of it".
    if (!s.bodies.empty() || !s.fixtures.empty() || stockBody) return refuse(why, "The model's bodies are not known");
    model = m.body->shape();
    return true;
  }
  auto listed = [](const std::vector<FeatureId>& ids, FeatureId id) { return std::find(ids.begin(), ids.end(), id) != ids.end(); };
  for (FeatureId id : s.bodies) if (!bodyNamed(m, id)) return refuse(why, "A body of the setup is gone");
  for (FeatureId id : s.fixtures) if (!bodyNamed(m, id)) return refuse(why, "A fixture of the setup is gone");
  std::vector<TopoDS_Shape> mine, holding;
  for (const auto& p : m.parts) {
    if (listed(s.fixtures, p.first)) { holding.push_back(p.second); continue; }
    if (s.bodies.empty() ? p.first != stockBody : listed(s.bodies, p.first)) mine.push_back(p.second);
  }
  if (mine.empty()) return refuse(why, "No body to machine");
  model = together(mine);
  if (!holding.empty()) fixtures = together(holding);
  return true;
}

// How near and how far the model comes to a line parallel to the frame's Z.
// Read off its triangles' corners, which lie on its faces and edges: exact
// for anything flat or turned about that line, and as close as the triangles
// are fine for the rest.
void radialExtent(const TopoDS_Shape& model, const gp_Trsf& toAxes, const gp_Pnt& lo, const gp_Pnt& hi, double cx, double cy,
                  double& nearest, double& farthest) {
  const double fine = std::clamp(lo.Distance(hi) * 1e-3, 1e-4, 0.05);
  BRepMesh_IncrementalMesh mesher(model, fine, Standard_False, 0.5, Standard_True);
  nearest = std::numeric_limits<double>::infinity();
  farthest = 0;
  TopTools_IndexedMapOfShape faces;
  TopExp::MapShapes(model, TopAbs_FACE, faces);
  for (int f = 1; f <= faces.Extent(); ++f) {
    TopLoc_Location where;
    const Handle(Poly_Triangulation) tri = BRep_Tool::Triangulation(TopoDS::Face(faces(f)), where);
    if (tri.IsNull()) continue;
    const gp_Trsf placed = where.Transformation();
    for (int i = 1; i <= tri->NbNodes(); ++i) {
      const gp_Pnt p = tri->Node(i).Transformed(placed).Transformed(toAxes);
      const double d = std::hypot(p.X() - cx, p.Y() - cy);
      nearest = std::min(nearest, d);
      farthest = std::max(farthest, d);
    }
  }
  if (!std::isfinite(nearest)) nearest = 0;
}

// Where fixed stock starts along one axis, from where the model lies along it.
double placed(StockAnchor a, double offset, double modelLo, double modelHi, double size) {
  switch (a) {
    case StockAnchor::Low: return modelLo - offset;
    case StockAnchor::High: return modelHi + offset - size;
    case StockAnchor::Middle: return (modelLo + modelHi) / 2 - offset - size / 2;
    case StockAnchor::Origin: return -offset;
  }
  return modelLo;
}

// The stock, in the axes' own coordinates.
bool stockOf(const Setup& s, const Model& m, const TopoDS_Shape& model, const gp_Trsf& toAxes, const Boxes& b,
             const SetupGeometry* before, StockShape& out, std::string* why) {
  const Stock& k = s.stock;
  const gp_Pnt lo = b.modelLo, hi = b.modelHi;
  auto extra = [&](double size) { return k.roundUp > 0 ? std::ceil(size / k.roundUp - 1e-9) * k.roundUp - size : 0.0; };
  StockShape st;
  const bool round = k.kind == StockKind::RelativeCylinder || k.kind == StockKind::FixedCylinder ||
                     k.kind == StockKind::RelativeTube || k.kind == StockKind::FixedTube;
  if (round) {
    // Round stock stands on the Z axis itself where the part is turned about
    // it, and about the middle of the part otherwise.
    if (s.kind == SetupKind::Turning) {
      const gp_Pnt c = b.zLine.Location().Transformed(toAxes);
      st.cx = c.X(); st.cy = c.Y();
    } else {
      st.cx = (lo.X() + hi.X()) / 2; st.cy = (lo.Y() + hi.Y()) / 2;
    }
    const bool tube = k.kind == StockKind::RelativeTube || k.kind == StockKind::FixedTube;
    const bool fixed = k.kind == StockKind::FixedCylinder || k.kind == StockKind::FixedTube;
    double z0 = 0, z1 = 0;
    if (fixed) {
      if (!(k.diameter > 0 && k.length > 0)) return refuse(why, "Stock has no size");
      st.radius = k.diameter / 2;
      st.innerRadius = tube ? k.innerDiameter / 2 : 0;
      z0 = placed(k.anchorAlong, k.offsetAlong, lo.Z(), hi.Z(), k.length);
      z1 = z0 + k.length;
    } else {
      double nearest = 0, farthest = 0;
      radialExtent(model, toAxes, lo, hi, st.cx, st.cy, nearest, farthest);
      st.radius = farthest + k.radial;
      st.radius += extra(2 * st.radius) / 2;
      st.innerRadius = tube ? std::max(0.0, nearest - k.radial) : 0;
      z0 = lo.Z() - k.back;
      z1 = hi.Z() + k.front;
      z1 += extra(z1 - z0);
    }
    if (tube && st.innerRadius >= st.radius) return refuse(why, "The tube's hole is as wide as the tube");
    if (!(st.radius > 0 && z1 > z0)) return refuse(why, "Stock has no size");
    st.form = tube && st.innerRadius > 0 ? StockShape::Form::Tube : StockShape::Form::Cylinder;
    st.lo = gp_Pnt(st.cx - st.radius, st.cy - st.radius, z0);
    st.hi = gp_Pnt(st.cx + st.radius, st.cy + st.radius, z1);
    out = st;
    return true;
  }
  switch (k.kind) {
    case StockKind::RelativeBox: {
      double x0 = lo.X(), x1 = hi.X(), y0 = lo.Y(), y1 = hi.Y(), z0 = lo.Z(), z1 = hi.Z();
      if (k.offsets == StockOffsets::SidesTopBottom) {
        x0 -= k.side; x1 += k.side; y0 -= k.side; y1 += k.side; z0 -= k.bottom; z1 += k.top;
      } else if (k.offsets == StockOffsets::EachSide) {
        x0 -= k.xLow; x1 += k.xHigh; y0 -= k.yLow; y1 += k.yHigh; z0 -= k.zLow; z1 += k.zHigh;
      }
      // Rounded up to what stock is sold in: the extra shared by the two
      // sides, and all on top, where it will be faced off.
      const double ex = extra(x1 - x0), ey = extra(y1 - y0), ez = extra(z1 - z0);
      x0 -= ex / 2; x1 += ex / 2; y0 -= ey / 2; y1 += ey / 2; z1 += ez;
      if (!(x1 > x0 && y1 > y0 && z1 > z0)) return refuse(why, "Stock has no size");
      st.lo = gp_Pnt(x0, y0, z0);
      st.hi = gp_Pnt(x1, y1, z1);
      break;
    }
    case StockKind::FixedBox: {
      if (!(k.width > 0 && k.depth > 0 && k.height > 0)) return refuse(why, "Stock has no size");
      const double x0 = placed(k.anchorX, k.offsetX, lo.X(), hi.X(), k.width);
      const double y0 = placed(k.anchorY, k.offsetY, lo.Y(), hi.Y(), k.depth);
      const double z0 = placed(k.anchorZ, k.offsetZ, lo.Z(), hi.Z(), k.height);
      st.lo = gp_Pnt(x0, y0, z0);
      st.hi = gp_Pnt(x0 + k.width, y0 + k.depth, z0 + k.height);
      break;
    }
    case StockKind::FromSolid: {
      const TopoDS_Shape* body = bodyNamed(m, k.solid);
      if (!body) return refuse(why, "The stock body is gone");
      if (!BRepCheck_Analyzer(*body).IsValid()) return refuse(why, "The stock body is not sound");
      st.form = StockShape::Form::Solid;
      st.solid = *body;
      if (!boxIn(*body, toAxes, st.lo, st.hi)) return refuse(why, "The stock body is empty");
      break;
    }
    case StockKind::FromPreviousSetup: {
      if (!before) return refuse(why, "No setup before this one");
      // The same raw material, wherever this setup's axes now put it. What
      // the earlier setup cut from it is for the stock model to take off.
      st.form = StockShape::Form::Solid;
      st.solid = stockSolid(*before, why);
      if (st.solid.IsNull()) return refuse(why, "The setup before has no stock");
      if (!boxIn(st.solid, toAxes, st.lo, st.hi)) return refuse(why, "The setup before has no stock");
      break;
    }
    default: break;
  }
  out = st;
  return true;
}

// Corners that are the same place become the same corner, by where they fall
// on a grid far finer than any tolerance in use.
struct Welder {
  std::map<std::array<long long, 3>, int> seen;
  int index(Mesh& mesh, const gp_Pnt& p) {
    const std::array<long long, 3> key{std::llround(p.X() * 1e7), std::llround(p.Y() * 1e7), std::llround(p.Z() * 1e7)};
    const auto it = seen.find(key);
    if (it != seen.end()) return it->second;
    const int made = int(mesh.points.size());
    mesh.points.push_back(p.XYZ());
    seen.emplace(key, made);
    return made;
  }
};

template <class Describe>
void meshInto(const TopoDS_Shape& shape, const gp_Trsf& toSetup, double tolerance, Mesh& mesh, Welder& weld, Describe describe) {
  BRepMesh_IncrementalMesh mesher(shape, tolerance > 0 ? tolerance : 0.01, Standard_False, 0.5, Standard_True);
  // In the order of where they are: the order the kernel lists faces in is
  // not the same from one build of a design to the next.
  TopTools_IndexedMapOfShape found;
  TopExp::MapShapes(shape, TopAbs_FACE, found);
  std::vector<TopoDS_Shape> faces;
  for (int i = 1; i <= found.Extent(); ++i) faces.push_back(found(i));
  sortByPlace(faces);
  for (const TopoDS_Shape& one : faces) {
    const TopoDS_Face face = TopoDS::Face(one);
    TopLoc_Location where;
    const Handle(Poly_Triangulation) tri = BRep_Tool::Triangulation(face, where);
    if (tri.IsNull()) continue;
    const gp_Trsf placedAt = where.Transformation();
    std::vector<int> corner(std::size_t(tri->NbNodes()) + 1, 0);
    for (int i = 1; i <= tri->NbNodes(); ++i)
      corner[std::size_t(i)] = weld.index(mesh, tri->Node(i).Transformed(placedAt).Transformed(toSetup));
    // A face used the other way round, or mirrored into place, has its
    // triangles the other way round from its outside.
    const bool turned = (face.Orientation() == TopAbs_REVERSED) != placedAt.IsNegative();
    const int faceIndex = int(mesh.faces.size());
    mesh.faces.push_back(describe(face));
    for (int i = 1; i <= tri->NbTriangles(); ++i) {
      int a = 0, b = 0, c = 0;
      tri->Triangle(i).Get(a, b, c);
      if (turned) std::swap(b, c);
      const int pa = corner[std::size_t(a)], pb = corner[std::size_t(b)], pc = corner[std::size_t(c)];
      if (pa == pb || pb == pc || pa == pc) continue;        // closed up to nothing where a face comes to a point
      mesh.triangles.push_back({pa, pb, pc});
      mesh.face.push_back(faceIndex);
    }
  }
}

}  // namespace

bool resolveFrame(const WorkFrame& f, const Model& m, const SetupGeometry& within, gp_Ax3& out, std::string* why) {
  try {
    gp_Dir X, Y, Z;
    gp_Ax1 zLine;
    bool zIsLine = false;
    if (!axesOf(f, m, X, Y, Z, zLine, zIsLine, why)) return false;
    // Box points are points of the SETUP's boxes, along the setup's axes.
    Boxes b;
    b.axes = within.frame;
    b.stockLo = within.stock.lo; b.stockHi = within.stock.hi;
    b.modelLo = within.modelLo; b.modelHi = within.modelHi;
    b.zLine = gp_Ax1(within.frame.Location(), within.frame.Direction());
    gp_Pnt origin;
    if (!pointOf(f.origin, m, b, origin, why)) return false;
    out = gp_Ax3(origin, Z, X);
    return true;
  } catch (const Standard_Failure&) {
    return refuse(why, "The model could not be read");
  }
}

bool resolveSetup(const Setup& s, const Model& m, SetupGeometry& out, std::string* why, const SetupGeometry* before) {
  try {
    if (!m.body || m.body->isNull()) return refuse(why, "No model");
    SetupGeometry g;
    if (!gatherBodies(s, m, g.model, g.fixtures, why)) return false;
    gp_Dir X, Y, Z;
    gp_Ax1 zLine;
    bool zIsLine = false;
    if (!axesOf(s.frame, m, X, Y, Z, zLine, zIsLine, why)) return false;
    if (s.kind == SetupKind::Turning && !zIsLine) return refuse(why, "The Z axis needs a round face or an edge");
    // First the axes alone, standing at the model's origin: the stock is
    // sized along them, and the origin may be a point of the stock.
    Boxes b;
    b.axes = gp_Ax3(gp_Pnt(0, 0, 0), Z, X);
    b.zLine = zLine;
    gp_Trsf toAxes;
    toAxes.SetTransformation(b.axes);
    if (!boxIn(g.model, toAxes, b.modelLo, b.modelHi)) return refuse(why, "Nothing to machine");
    StockShape stock;
    if (!stockOf(s, m, g.model, toAxes, b, before, stock, why)) return false;
    b.stockLo = stock.lo; b.stockHi = stock.hi;
    gp_Pnt origin;
    if (!pointOf(s.frame.origin, m, b, origin, why)) return false;
    g.frame = gp_Ax3(origin, Z, X);
    g.toSetup.SetTransformation(g.frame);
    // Everything measured from the model's origin is now measured from the
    // setup's.
    const gp_Pnt o = origin.Transformed(toAxes);
    auto moved = [&](const gp_Pnt& p) { return gp_Pnt(p.X() - o.X(), p.Y() - o.Y(), p.Z() - o.Z()); };
    g.modelLo = moved(b.modelLo); g.modelHi = moved(b.modelHi);
    stock.lo = moved(stock.lo); stock.hi = moved(stock.hi);
    stock.cx -= o.X(); stock.cy -= o.Y();
    g.stock = stock;
    out = g;
    return true;
  } catch (const Standard_Failure&) {
    return refuse(why, "The model could not be read");
  }
}

TopoDS_Shape stockSolid(const SetupGeometry& g, std::string* why) {
  try {
    const StockShape& s = g.stock;
    if (s.form == StockShape::Form::Solid) return s.solid;
    const double dx = s.hi.X() - s.lo.X(), dy = s.hi.Y() - s.lo.Y(), dz = s.hi.Z() - s.lo.Z();
    if (!(dx > 0 && dy > 0 && dz > 0)) { refuse(why, "Stock has no size"); return TopoDS_Shape(); }
    const gp_Dir Z = g.frame.Direction(), X = g.frame.XDirection();
    if (s.form == StockShape::Form::Box) return BRepPrimAPI_MakeBox(gp_Ax2(g.toModelPoint(s.lo), Z, X), dx, dy, dz).Shape();
    const gp_Ax2 base(g.toModelPoint(gp_Pnt(s.cx, s.cy, s.lo.Z())), Z, X);
    const TopoDS_Shape bar = BRepPrimAPI_MakeCylinder(base, s.radius, dz).Shape();
    if (s.form == StockShape::Form::Cylinder || !(s.innerRadius > 0)) return bar;
    // The bore is cut with a cylinder that sticks out of both ends: one that
    // ended flush with the bar would leave the cut to decide which of two
    // faces lying on each other is the end.
    const gp_Ax2 below(g.toModelPoint(gp_Pnt(s.cx, s.cy, s.lo.Z() - 1)), Z, X);
    BRepAlgoAPI_Cut cut(bar, BRepPrimAPI_MakeCylinder(below, s.innerRadius, dz + 2).Shape());
    if (!cut.IsDone() || !BRepCheck_Analyzer(cut.Shape()).IsValid()) { refuse(why, "The tube could not be made"); return TopoDS_Shape(); }
    return cut.Shape();
  } catch (const Standard_Failure&) {
    refuse(why, "The stock could not be made");
    return TopoDS_Shape();
  }
}

bool patternPlacements(const Pattern& p, const Model& m, const SetupGeometry& g, std::vector<gp_Trsf>& out, std::string* why) {
  try {
    std::vector<gp_Trsf> places;
    Boxes b;
    b.axes = g.frame;
    b.stockLo = g.stock.lo; b.stockHi = g.stock.hi; b.modelLo = g.modelLo; b.modelHi = g.modelHi;
    b.zLine = gp_Ax1(g.frame.Location(), g.frame.Direction());
    switch (p.kind) {
      case PatternKind::Linear: {
        Located a, c;
        if (!axisOf(p.direction1, m, a, why)) return false;
        const bool two = p.count2 > 1;
        if (two && !axisOf(p.direction2, m, c, why)) return false;
        const gp_Vec d1 = gp_Vec(a.dir).Transformed(g.toSetup), d2 = two ? gp_Vec(c.dir).Transformed(g.toSetup) : gp_Vec(0, 0, 0);
        for (int j = 0; j < std::max(1, p.count2); ++j)
          for (int i = 0; i < std::max(1, p.count1); ++i) {
            gp_Trsf t;
            t.SetTranslation(d1 * (i * p.spacing1) + d2 * (j * p.spacing2));
            places.push_back(t);
          }
        break;
      }
      case PatternKind::Circular: {
        Located a;
        if (!axisOf(p.axis, m, a, why)) return false;
        gp_Pnt on = a.on;
        if (!a.line && !pointOf(p.through, m, b, on, why)) return false;
        const gp_Ax1 axis(on.Transformed(g.toSetup), gp_Dir(gp_Vec(a.dir).Transformed(g.toSetup)));
        const int n = std::max(1, p.count);
        // A whole turn shared out has no copy on top of the original; a
        // part turn has its last copy at the end of the spread.
        double step = p.angle;
        if (p.equalSpacing) step = std::fabs(p.angle) >= 360 - 1e-9 ? p.angle / n : (n > 1 ? p.angle / (n - 1) : 0);
        for (int i = 0; i < n; ++i) {
          gp_Trsf t;
          if (i > 0) t.SetRotation(axis, i * step * 3.14159265358979323846 / 180.0);
          places.push_back(t);
        }
        break;
      }
      case PatternKind::Mirror: {
        Located a;
        if (!axisOf(p.axis, m, a, why)) return false;
        gp_Pnt on = a.on;
        if (!a.point && !pointOf(p.through, m, b, on, why)) return false;
        gp_Trsf t;
        t.SetMirror(gp_Ax2(on.Transformed(g.toSetup), gp_Dir(gp_Vec(a.dir).Transformed(g.toSetup))));
        places.emplace_back();
        places.push_back(t);
        break;
      }
      case PatternKind::Duplicate: {
        gp_Pnt from;
        if (!pointOf(p.source, m, b, from, why)) return false;
        places.emplace_back();
        for (const PointRef& target : p.targets) {
          gp_Pnt to;
          if (!pointOf(target, m, b, to, why)) return false;
          gp_Trsf t;
          t.SetTranslation(gp_Vec(from.Transformed(g.toSetup), to.Transformed(g.toSetup)));
          places.push_back(t);
        }
        break;
      }
    }
    out = std::move(places);
    return true;
  } catch (const Standard_Failure&) {
    return refuse(why, "The model could not be read");
  }
}

std::uint64_t modelStamp(const Model& m) {
  if (!m.body || m.body->isNull()) return 0;
  try {
    const TopoDS_Shape& shape = m.body->shape();
    TopTools_IndexedMapOfShape faces, edges, corners;
    TopExp::MapShapes(shape, TopAbs_FACE, faces);
    TopExp::MapShapes(shape, TopAbs_EDGE, edges);
    TopExp::MapShapes(shape, TopAbs_VERTEX, corners);
    std::uint64_t h = hashCombine(std::uint64_t(faces.Extent()), std::uint64_t(edges.Extent()));
    // Where every corner is, added up -- so that the order the kernel lists
    // them in, which is not the same twice, does not matter.
    std::uint64_t sum = 0;
    for (int i = 1; i <= corners.Extent(); ++i) {
      const gp_Pnt p = BRep_Tool::Pnt(TopoDS::Vertex(corners(i)));
      const std::uint64_t x = std::uint64_t(std::llround(p.X() * 1e6)), y = std::uint64_t(std::llround(p.Y() * 1e6)),
                          z = std::uint64_t(std::llround(p.Z() * 1e6));
      sum += hashCombine(hashCombine(x, y), z);
    }
    h = hashCombine(h, sum);
    // And how much surface there is, which a corner-less change (a sphere
    // grown, a hole widened between the same corners) still moves.
    GProp_GProps props;
    BRepGProp::SurfaceProperties(shape, props);
    h = hashCombine(h, std::uint64_t(std::llround(props.Mass() * 1e6)));
    std::uint64_t bodies = 0;
    for (const auto& p : m.parts) bodies += hashCombine(p.first, 0x9e3779b97f4a7c15ull);
    return hashCombine(h, bodies);
  } catch (const Standard_Failure&) {
    return 0;
  }
}

bool modelMesh(const Model& m, const SetupGeometry& g, double tolerance, Mesh& out, std::string* why, bool withFixtures) {
  try {
    if (!m.body || g.model.IsNull()) return refuse(why, "No model");
    Mesh mesh;
    Welder weld;
    // Which body each face belongs to, looked up by the face itself.
    std::vector<std::pair<FeatureId, TopTools_IndexedMapOfShape>> owners;
    for (const auto& p : m.parts) {
      owners.emplace_back();
      owners.back().first = p.first;
      TopExp::MapShapes(p.second, TopAbs_FACE, owners.back().second);
    }
    auto describe = [&](const TopoDS_Face& face, bool fixture) {
      MeshFace f;
      f.named = m.body->keyOf(face, f.key);
      f.fixture = fixture;
      for (const auto& o : owners) if (o.second.Contains(face)) { f.body = o.first; break; }
      return f;
    };
    meshInto(g.model, g.toSetup, tolerance, mesh, weld, [&](const TopoDS_Face& f) { return describe(f, false); });
    if (withFixtures && !g.fixtures.IsNull())
      meshInto(g.fixtures, g.toSetup, tolerance, mesh, weld, [&](const TopoDS_Face& f) { return describe(f, true); });
    if (mesh.triangles.empty()) return refuse(why, "Nothing to mesh");
    out = std::move(mesh);
    return true;
  } catch (const Standard_Failure&) {
    return refuse(why, "The model could not be meshed");
  }
}

bool shapeMesh(const TopoDS_Shape& s, const SetupGeometry& g, double tolerance, Mesh& out, std::string* why) {
  try {
    if (s.IsNull()) return refuse(why, "Nothing to mesh");
    Mesh mesh;
    Welder weld;
    meshInto(s, g.toSetup, tolerance, mesh, weld, [](const TopoDS_Face&) { return MeshFace(); });
    if (mesh.triangles.empty()) return refuse(why, "Nothing to mesh");
    out = std::move(mesh);
    return true;
  } catch (const Standard_Failure&) {
    return refuse(why, "The shape could not be meshed");
  }
}

std::vector<SurfaceMark> markSurfaces(const Mesh& mesh, const Model& m, const std::vector<SurfaceGroup>& groups,
                                      double radialStock, double axialStock, double fixtureClearance) {
  std::vector<SurfaceMark> marks(mesh.faces.size());
  for (std::size_t i = 0; i < mesh.faces.size(); ++i) {
    if (mesh.faces[i].fixture) marks[i] = {SurfaceAction::Fixture, fixtureClearance, fixtureClearance};
    else marks[i] = {SurfaceAction::Machine, radialStock, axialStock};
  }
  for (const SurfaceGroup& g : groups) {
    // A group's faces by the names they have NOW: a face picked before an
    // edit upstream may answer to another name since.
    std::vector<ElementKey> now;
    for (const ElementKey& k : g.faces) {
      TopoDS_Shape s;
      ElementKey current;
      if (shapeOf(m, k, s, nullptr) && m.body->keyOf(s, current)) now.push_back(current);
    }
    for (std::size_t i = 0; i < mesh.faces.size(); ++i) {
      const MeshFace& f = mesh.faces[i];
      const bool named = f.named && std::find(now.begin(), now.end(), f.key) != now.end();
      const bool bodied = f.body != 0 && std::find(g.bodies.begin(), g.bodies.end(), f.body) != g.bodies.end();
      if (!named && !bodied) continue;
      switch (g.action) {
        case SurfaceAction::Machine: marks[i] = {g.action, radialStock + g.radial, axialStock + g.axial}; break;
        case SurfaceAction::Avoid: marks[i] = {g.action, g.radial, g.axial}; break;
        case SurfaceAction::Ignore: marks[i] = {g.action, 0, 0}; break;
        case SurfaceAction::Fixture: marks[i] = {g.action, fixtureClearance + g.radial, fixtureClearance + g.axial}; break;
      }
    }
  }
  return marks;
}

}  // namespace fc::cam
