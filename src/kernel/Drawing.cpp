#include "Drawing.hpp"

#include "Numbers.hpp"
#include "SketchProject.hpp"
#include "Watch.hpp"

#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepBndLib.hxx>
#include <BRepBuilderAPI_Copy.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepGProp.hxx>
#include <BRepLib.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRepPrimAPI_MakeHalfSpace.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <Bnd_Box.hxx>
#include <GProp_GProps.hxx>
#include <Geom_BSplineCurve.hxx>
#include <HLRAlgo_Projector.hxx>
#include <HLRBRep_Algo.hxx>
#include <HLRBRep_HLRToShape.hxx>
#include <HLRBRep_PolyAlgo.hxx>
#include <HLRBRep_PolyHLRToShape.hxx>
#include <Precision.hxx>
#include <Standard_ErrorHandler.hxx>
#include <Standard_Failure.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_IndexedDataMapOfShapeListOfShape.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopTools_ListOfShape.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Vertex.hxx>
#include <gp_Ax1.hxx>
#include <gp_Ax2.hxx>
#include <gp_Circ.hxx>
#include <gp_Cone.hxx>
#include <gp_Cylinder.hxx>
#include <gp_Elips.hxx>
#include <gp_Pln.hxx>
#include <gp_Pnt.hxx>
#include <gp_Vec.hxx>

#include <algorithm>
#include <charconv>
#include <cmath>
#include <system_error>
#include <utility>

namespace fc::draw {
namespace {

const double kTol = 1e-6;            // lengths: what counts as the same place
const double kTwoPi = 2 * M_PI;

using Span = std::pair<double, double>;

double turned(double a) {            // into [0, 2 pi)
  a = std::fmod(a, kTwoPi);
  return a < 0 ? a + kTwoPi : a;
}

// The angle a text or a dimension line is written at so that it reads from
// the bottom of the sheet or from its right: into (-90, 90] degrees.
double readable(double a) {
  a = std::fmod(a, kTwoPi);
  if (a > M_PI) a -= kTwoPi;
  if (a <= -M_PI) a += kTwoPi;
  if (a > M_PI / 2 + 1e-9) a -= M_PI;
  else if (a <= -M_PI / 2 + 1e-9) a += M_PI;
  return a;
}

Curve lineOf(double x1, double y1, double x2, double y2) {
  Curve c;
  c.kind = Curve::Kind::Line;
  c.x1 = x1; c.y1 = y1; c.x2 = x2; c.y2 = y2;
  return c;
}

double sweepOf(const Curve& arc) {   // how far round an arc goes: (0, 2 pi]
  const double s = turned(arc.a1 - arc.a0);
  return s < 1e-12 ? kTwoPi : s;
}

// ------------------------------------------------------------ a view's plane

// A view's plane as a place to measure in: X to the right, Y up, N to the eye.
struct Frame {
  gp_Pnt o;
  gp_Vec x, y, n;
  gp_Ax3 ax() const { return gp_Ax3(o, gp_Dir(n), gp_Dir(x)); }
  void to2(const gp_Pnt& p, double& u, double& v) const {
    const gp_Vec d(o, p);
    u = d.Dot(x);
    v = d.Dot(y);
  }
  gp_Pnt at(double u, double v) const { return o.Translated(x * u + y * v); }
};

bool looking(const gp_Vec& toEye, const gp_Vec& up, Frame& f) {
  if (toEye.Magnitude() < 1e-12) return false;
  const gp_Vec n = toEye.Normalized();
  gp_Vec x = up.Crossed(n);
  if (x.Magnitude() < 1e-9) return false;
  x.Normalize();
  f.o = gp_Pnt(0, 0, 0);
  f.n = n;
  f.x = x;
  f.y = n.Crossed(x);
  return true;
}

// A frame folded a quarter turn about a line that lies in it: how the paper
// of one view is turned down to give the view beside it. Unflipped, the eye
// ends up to the left of `d` as the old view shows it; what lay along `d`
// still lies along it.
Frame folded(const Frame& p, const gp_Vec& d, bool flip) {
  const double sign = flip ? 1.0 : -1.0;
  auto turn = [&](const gp_Vec& v) { return d.Crossed(v) * sign + d * d.Dot(v); };
  Frame f;
  f.o = p.o;
  f.x = turn(p.x);
  f.y = turn(p.y);
  f.n = turn(p.n);
  return f;
}

Curve fromSeen(const SeenCurve& s) {
  Curve c;
  switch (s.kind) {
    case SeenCurve::Kind::Line:
      return lineOf(s.x1, s.y1, s.x2, s.y2);
    case SeenCurve::Kind::Circle:
      c.kind = Curve::Kind::Circle;
      c.x1 = s.x1; c.y1 = s.y1; c.r = s.r;
      return c;
    case SeenCurve::Kind::Arc:
      c.kind = Curve::Kind::Arc;
      c.x1 = s.x1; c.y1 = s.y1; c.r = s.r; c.a0 = s.a0; c.a1 = s.a1;
      return c;
    case SeenCurve::Kind::Ellipse: {
      // Kept there by its centre, a focus and its width; here by its centre,
      // its two half sizes and its turn.
      const double focus = std::hypot(s.x2 - s.x1, s.y2 - s.y1);
      c.kind = Curve::Kind::Ellipse;
      c.x1 = s.x1; c.y1 = s.y1;
      c.r = std::sqrt(s.r * s.r + focus * focus);
      c.r2 = s.r;
      c.turn = focus > 1e-12 ? std::atan2(s.y2 - s.y1, s.x2 - s.x1) : 0.0;
      return c;
    }
    case SeenCurve::Kind::Spline:
      c.kind = Curve::Kind::Polyline;
      for (const auto& p : s.points) c.points.push_back({p.first, p.second});
      return c;
  }
  return c;
}

const View* viewIn(const Sheet& s, int id) {
  for (const View& v : s.views)
    if (v.id == id) return &v;
  return nullptr;
}

bool isIso(Facing f) {
  return f == Facing::Iso || f == Facing::IsoFrontLeft || f == Facing::IsoBackRight || f == Facing::IsoBackLeft;
}

// Is the view an isometric one, or taken from one? Nothing in such a view
// lies square to the eye, so nothing in it can be measured off the paper.
bool fromIso(const Sheet& s, const View& v) {
  const View* at = &v;
  for (int depth = 0; at && depth < 16; ++depth) {
    if (at->kind == ViewKind::Base) return isIso(at->facing);
    at = viewIn(s, at->parent);
  }
  return false;
}

bool frameFor(const Sheet& s, const View& v, const Body& model, Frame& f, std::string& why, int depth) {
  if (depth > 16) { why = "Views go in a circle"; return false; }
  if (v.kind == ViewKind::Base) {
    gp_Vec n(0, -1, 0), up(0, 0, 1);
    switch (v.facing) {
      case Facing::Front:  break;
      case Facing::Back:   n = gp_Vec(0, 1, 0); break;
      case Facing::Top:    n = gp_Vec(0, 0, 1); up = gp_Vec(0, 1, 0); break;
      case Facing::Bottom: n = gp_Vec(0, 0, -1); up = gp_Vec(0, -1, 0); break;
      case Facing::Left:   n = gp_Vec(-1, 0, 0); break;
      case Facing::Right:  n = gp_Vec(1, 0, 0); break;
      case Facing::Iso:    n = gp_Vec(1, -1, 1); break;
      case Facing::IsoFrontLeft: n = gp_Vec(-1, -1, 1); break;
      case Facing::IsoBackRight: n = gp_Vec(1, 1, 1); break;
      case Facing::IsoBackLeft:  n = gp_Vec(-1, 1, 1); break;
      case Facing::Custom: n = gp_Vec(v.dx, v.dy, v.dz); up = gp_Vec(v.ux, v.uy, v.uz); break;
    }
    if (!looking(n, up, f)) { why = "Up is along the view"; return false; }
    return true;
  }
  const View* parent = viewIn(s, v.parent);
  if (!parent) { why = "Parent view is gone"; return false; }
  Frame p;
  if (!frameFor(s, *parent, model, p, why, depth + 1)) return false;
  switch (v.kind) {
    case ViewKind::Base:
      break;
    case ViewKind::Detail:
      f = p;
      return true;
    case ViewKind::Projected: {
      // Third angle shows, on a side, the model as seen from that side; first
      // angle what is seen from the other.
      const double way = s.firstAngle ? -1.0 : 1.0;
      f.o = p.o;
      if (v.side == Side::Right || v.side == Side::Left) {
        f.n = p.x * (v.side == Side::Right ? way : -way);
        f.y = p.y;
        f.x = f.y.Crossed(f.n);
      } else {
        f.n = p.y * (v.side == Side::Top ? way : -way);
        f.x = p.x;
        f.y = f.n.Crossed(f.x);
      }
      return true;
    }
    case ViewKind::Section: {
      gp_Vec d = p.x * (v.bx - v.ax) + p.y * (v.by - v.ay);
      if (d.Magnitude() < kTol) { why = "Line too short"; return false; }
      d.Normalize();
      f = folded(p, d, v.flip);
      return true;
    }
    case ViewKind::Auxiliary: {
      const Resolved r = model.resolve(v.edge);
      if ((r.conf != Confidence::Exact && r.conf != Confidence::Matched) || r.shapes.empty() ||
          r.one().ShapeType() != TopAbs_EDGE) {
        why = "Edge is lost";
        return false;
      }
      SeenCurve sc;
      if (!seenEdge(TopoDS::Edge(r.one()), p.ax(), sc) || sc.kind != SeenCurve::Kind::Line) {
        why = "Edge is not straight here";
        return false;
      }
      gp_Vec d = p.x * (sc.x2 - sc.x1) + p.y * (sc.y2 - sc.y1);
      // Whichever way the kernel happens to run the edge, the fold is the same.
      if (sc.x2 - sc.x1 < -kTol || (std::fabs(sc.x2 - sc.x1) <= kTol && sc.y2 < sc.y1)) d.Reverse();
      d.Normalize();
      f = folded(p, d, v.flip);
      return true;
    }
  }
  why = "Parent view is gone";
  return false;
}

double scaleFor(const Sheet& s, const View& v, int depth) {
  if (v.scale > 0) return v.scale;
  if (v.kind != ViewKind::Base && depth < 16)
    if (const View* parent = viewIn(s, v.parent)) return scaleFor(s, *parent, depth + 1);
  return s.scale > 0 ? s.scale : 1.0;
}

// --------------------------------------------- hidden-line results as curves

// Points all on one straight line: the line from the furthest back to the
// furthest forward of them. (A circle seen edge-on comes out of the kernel as
// a curve that runs along a line and back.)
bool straight(const std::vector<Pt>& pts, Curve& out) {
  if (pts.empty()) return false;
  // Of points on one line, the one furthest from any of them is an end of
  // the run, and the one furthest from that is the other end.
  auto furthestFrom = [&](std::size_t from) {
    std::size_t best = from;
    double most = 0;
    for (std::size_t i = 0; i < pts.size(); ++i) {
      const double d = std::hypot(pts[i].x - pts[from].x, pts[i].y - pts[from].y);
      if (d > most) { most = d; best = i; }
    }
    return best;
  };
  const std::size_t ia = furthestFrom(0), ib = furthestFrom(ia);
  const double widest = std::hypot(pts[ib].x - pts[ia].x, pts[ib].y - pts[ia].y);
  if (widest < kTol) return false;
  const double dx = (pts[ib].x - pts[ia].x) / widest, dy = (pts[ib].y - pts[ia].y) / widest;
  for (const Pt& p : pts)
    if (std::fabs((p.x - pts[ia].x) * dy - (p.y - pts[ia].y) * dx) > 1e-7 * std::max(1.0, widest)) return false;
  out = lineOf(pts[ia].x, pts[ia].y, pts[ib].x, pts[ib].y);
  return true;
}

// One edge of a hidden-line result -- which lies flat in the XY plane, X and
// Y being the view's -- as a line, an arc, a circle, an ellipse or a run of
// points. False for one too short to draw.
bool flatCurve(const TopoDS_Edge& e, Curve& out) {
  BRepAdaptor_Curve c(e);
  const double f = c.FirstParameter(), l = c.LastParameter();
  if (!(l > f) || Precision::IsInfinite(f) || Precision::IsInfinite(l)) return false;
  const GeomAbs_CurveType type = c.GetType();
  // Where along itself the curve is read. What the kernel has no exact flat
  // form for -- a circle seen edge-on, for one -- it hands over as straight
  // pieces from point to point. Read at those very points that is exactly
  // what was handed over; read at 32 even steps its corners would be cut,
  // and the far end of an edge-on circle is one of the corners.
  std::vector<double> at;
  if (type == GeomAbs_BSplineCurve && c.Degree() == 1) {
    const Handle(Geom_BSplineCurve) spline = c.BSpline();
    at.push_back(f);
    for (int i = 1; i <= spline->NbKnots(); ++i) {
      const double k = spline->Knot(i);
      if (k > f + 1e-12 && k < l - 1e-12) at.push_back(k);
    }
    at.push_back(l);
  } else {
    // A free curve is read more closely the more pieces it is made of.
    const int n = type == GeomAbs_BSplineCurve ? std::clamp(8 * (c.NbKnots() - 1), 32, 512) : 32;
    for (int i = 0; i <= n; ++i) at.push_back(f + (l - f) * i / n);
  }
  std::vector<Pt> pts(at.size());
  for (std::size_t i = 0; i < at.size(); ++i) {
    const gp_Pnt p = c.Value(at[i]);
    pts[i] = {p.X(), p.Y()};
  }
  const bool whole = std::fabs(l - f - kTwoPi) < 1e-9;
  out = Curve();
  if (type == GeomAbs_Line) {
    out = lineOf(pts.front().x, pts.front().y, pts.back().x, pts.back().y);
    return std::hypot(out.x2 - out.x1, out.y2 - out.y1) >= kTol;
  }
  if (type == GeomAbs_Circle) {
    const gp_Circ k = c.Circle();
    const double z = k.Axis().Direction().Z();
    if (std::fabs(z) > 1 - 1e-9 && k.Radius() >= kTol) {
      out.x1 = k.Location().X(); out.y1 = k.Location().Y(); out.r = k.Radius();
      if (whole) { out.kind = Curve::Kind::Circle; return true; }
      out.kind = Curve::Kind::Arc;
      out.a0 = std::atan2(pts.front().y - out.y1, pts.front().x - out.x1);
      out.a1 = std::atan2(pts.back().y - out.y1, pts.back().x - out.x1);
      // It runs counter-clockwise about its own axis, which may point away
      // from the eye: then the ends change places.
      if (z < 0) std::swap(out.a0, out.a1);
      return sweepOf(out) * out.r >= kTol;
    }
  }
  if (type == GeomAbs_Ellipse && whole) {
    const gp_Elips k = c.Ellipse();
    if (std::fabs(k.Axis().Direction().Z()) > 1 - 1e-9 && k.MinorRadius() >= kTol) {
      out.kind = Curve::Kind::Ellipse;
      out.x1 = k.Location().X(); out.y1 = k.Location().Y();
      out.r = k.MajorRadius(); out.r2 = k.MinorRadius();
      const gp_Dir along = k.XAxis().Direction();
      out.turn = std::atan2(along.Y(), along.X());
      return true;
    }
  }
  if (straight(pts, out)) return true;
  out.kind = Curve::Kind::Polyline;
  for (const Pt& p : pts)
    if (out.points.empty() || std::hypot(p.x - out.points.back().x, p.y - out.points.back().y) > 1e-7) out.points.push_back(p);
  return out.points.size() >= 2;
}

// Two faces that meet at less than this (radians) meet smoothly, as far as a
// drawing goes: a twentieth of a degree is no edge anybody could see.
const double kSmoothAngle = 1e-3;

// Hidden-line removal sorts edges into sharp and smooth by a mark each edge
// carries, not by looking; and the mark is only as good as whatever made the
// edge. A boolean leaves the edges it makes unmarked, which reads as sharp:
// two faces of one plane would have a line drawn between them, and the seam
// of a drilled hole -- where its round face is sewn to itself -- would be a
// line down the hole. So the marks are worked out here, on `own` (a copy:
// the model's own edges are left as they were). Seams of the four plain
// round faces are marked as smooth as can be, which takes them out of the
// line work altogether; the seam of a free-form face is left to its own
// mark, because such a face can truly have a crease where it closes.
void markSmooth(const TopoDS_Shape& own) {
  try {
    BRepLib::EncodeRegularity(own, kSmoothAngle);
  } catch (const Standard_Failure&) {
    // Unmarked edges are drawn as sharp ones: more lines, none missing.
  }
  const BRep_Builder builder;
  TopTools_IndexedMapOfShape faces;
  TopExp::MapShapes(own, TopAbs_FACE, faces);
  for (int i = 1; i <= faces.Extent(); ++i) {
    const TopoDS_Face face = TopoDS::Face(faces(i));
    const GeomAbs_SurfaceType type = BRepAdaptor_Surface(face).GetType();
    if (type != GeomAbs_Cylinder && type != GeomAbs_Cone && type != GeomAbs_Sphere && type != GeomAbs_Torus) continue;
    for (TopExp_Explorer ex(face, TopAbs_EDGE); ex.More(); ex.Next()) {
      const TopoDS_Edge e = TopoDS::Edge(ex.Current());
      if (BRep_Tool::IsClosed(e, face) && BRep_Tool::Continuity(e, face, face) < GeomAbs_CN)
        builder.Continuity(e, face, face, GeomAbs_CN);
    }
  }
}

// The kernel's hidden-line removal, run on `model` as seen in `f`.
void hiddenLines(const TopoDS_Shape& model, const Frame& f, bool polygonal, std::vector<ViewLine>& out) {
  // On a copy of its own: the same curves and surfaces, but edges and faces
  // that may be marked, and given triangles, without the model the rest of
  // the program is looking at changing under it.
  const TopoDS_Shape shape = BRepBuilderAPI_Copy(model, Standard_False, Standard_False).Shape();
  if (shape.IsNull()) return;
  markSmooth(shape);
  const HLRAlgo_Projector projector(f.ax().Ax2());
  auto take = [&](const TopoDS_Shape& compound, LineType type, bool hidden) {
    if (compound.IsNull()) return;
    // The result's edges are curves in a plane and nothing else; they are
    // given curves in space here so that they can be read as any edge is.
    BRepLib::BuildCurves3d(compound);
    for (TopExp_Explorer ex(compound, TopAbs_EDGE); ex.More(); ex.Next()) {
      ViewLine l;
      l.type = type;
      l.hidden = hidden;
      try {
        if (flatCurve(TopoDS::Edge(ex.Current()), l.curve)) out.push_back(std::move(l));
      } catch (const Standard_Failure&) {
        // One piece that cannot be read is left out; the rest of the view stands.
      }
    }
  };
  if (!polygonal) {
    Handle(HLRBRep_Algo) algo = new HLRBRep_Algo();
    algo->Add(shape);
    algo->Projector(projector);
    algo->Update();
    algo->Hide();
    HLRBRep_HLRToShape to(algo);
    take(to.VCompound(), LineType::Sharp, false);
    take(to.OutLineVCompound(), LineType::Outline, false);
    take(to.Rg1LineVCompound(), LineType::Smooth, false);
    take(to.HCompound(), LineType::Sharp, true);
    take(to.OutLineHCompound(), LineType::Outline, true);
    take(to.Rg1LineHCompound(), LineType::Smooth, true);
    return;
  }
  // The polygonal method works on the model's triangles, fine enough that a
  // round reads as one on paper.
  Bnd_Box box;
  BRepBndLib::Add(shape, box);
  double size = 1;
  if (!box.IsVoid()) {
    Standard_Real xm, ym, zm, xM, yM, zM;
    box.Get(xm, ym, zm, xM, yM, zM);
    size = std::max({xM - xm, yM - ym, zM - zm, 1e-3});
  }
  BRepMesh_IncrementalMesh mesh(shape, size * 0.002, Standard_False, 0.35, Standard_True);
  Handle(HLRBRep_PolyAlgo) algo = new HLRBRep_PolyAlgo();
  algo->Load(shape);
  algo->Projector(projector);
  algo->Update();
  HLRBRep_PolyHLRToShape to;
  to.Update(algo);
  take(to.VCompound(), LineType::Sharp, false);
  take(to.OutLineVCompound(), LineType::Outline, false);
  take(to.Rg1LineVCompound(), LineType::Smooth, false);
  take(to.HCompound(), LineType::Sharp, true);
  take(to.OutLineHCompound(), LineType::Outline, true);
  take(to.Rg1LineHCompound(), LineType::Smooth, true);
}

// ----------------------------------------------------- one thing said twice
//
// Hidden-line removal hands an edge over in the pieces it was tested in, and
// hands over everything that lies behind something else as well: the far
// side of a box seen square-on is four hidden lines exactly under the four
// visible ones. A drawing says each line once, as long as it is, and a
// hidden line is the part of it nothing visible lies on.

// Which is said first, and so kept where two coincide: visible before
// hidden, an edge before an outline; smooth edges last of all, since they
// are the ones that may not be shown.
int rankOf(const ViewLine& l) {
  if (l.type == LineType::Smooth) return l.hidden ? 5 : 4;
  return (l.hidden ? 2 : 0) + (l.type == LineType::Outline ? 1 : 0);
}

ViewLine ofRank(int rank, const Curve& c) {
  ViewLine l;
  l.curve = c;
  l.hidden = rank == 2 || rank == 3 || rank == 5;
  l.type = rank >= 4 ? LineType::Smooth : (rank % 2 ? LineType::Outline : LineType::Sharp);
  return l;
}

// Spans put in order and run together where they touch.
void unite(std::vector<Span>& v, double tol) {
  std::sort(v.begin(), v.end());
  std::vector<Span> out;
  for (const Span& s : v) {
    if (!out.empty() && s.first <= out.back().second + tol) out.back().second = std::max(out.back().second, s.second);
    else out.push_back(s);
  }
  v.swap(out);
}

// What of `a` is not under `b` (both united).
std::vector<Span> minus(const std::vector<Span>& a, const std::vector<Span>& b, double tol) {
  std::vector<Span> out;
  for (const Span& s : a) {
    double cur = s.first;
    for (const Span& c : b) {
      if (c.second <= cur) continue;
      if (c.first >= s.second) break;
      if (c.first > cur + tol) out.emplace_back(cur, c.first);
      cur = std::max(cur, c.second);
    }
    if (cur < s.second - tol) out.emplace_back(cur, s.second);
  }
  return out;
}

// Straight lines: sorted by direction, then by which line of that direction
// they lie on, so that a hundred thousand of them (the polygonal method) are
// not each held against every other.
void tidyLines(const std::vector<ViewLine>& in, std::vector<ViewLine>& out) {
  struct Seg { double ang, off, t0, t1; int rank; double x1, y1, x2, y2; };
  std::vector<Seg> segs;
  for (const ViewLine& l : in) {
    const Curve& c = l.curve;
    if (c.kind != Curve::Kind::Line) continue;
    if (std::hypot(c.x2 - c.x1, c.y2 - c.y1) < kTol) continue;
    double ang = std::atan2(c.y2 - c.y1, c.x2 - c.x1);
    if (ang < 0) ang += M_PI;
    if (ang >= M_PI - 1e-9) ang = 0;         // pointing left is pointing right
    segs.push_back({ang, 0, 0, 0, rankOf(l), c.x1, c.y1, c.x2, c.y2});
  }
  std::sort(segs.begin(), segs.end(), [](const Seg& a, const Seg& b) { return a.ang < b.ang; });
  for (std::size_t i = 0; i < segs.size();) {
    std::size_t j = i;
    while (j < segs.size() && segs[j].ang - segs[i].ang < 1e-9) ++j;
    const double ux = std::cos(segs[i].ang), uy = std::sin(segs[i].ang);
    for (std::size_t k = i; k < j; ++k) {
      Seg& s = segs[k];
      s.off = 0.5 * ((-s.x1 * uy + s.y1 * ux) + (-s.x2 * uy + s.y2 * ux));
      const double ta = s.x1 * ux + s.y1 * uy, tb = s.x2 * ux + s.y2 * uy;
      s.t0 = std::min(ta, tb);
      s.t1 = std::max(ta, tb);
    }
    std::sort(segs.begin() + std::ptrdiff_t(i), segs.begin() + std::ptrdiff_t(j),
              [](const Seg& a, const Seg& b) { return a.off < b.off; });
    for (std::size_t a = i; a < j;) {
      std::size_t b = a;
      while (b < j && segs[b].off - segs[a].off < kTol) ++b;
      const double off = segs[a].off;
      // A smooth edge that is seen gives way only to the sharp edges and
      // outlines that are seen (`seen`), not to a hidden line lying under
      // it: with smooth edges shown it is the one on top, and with them not
      // shown the hidden line is still there, whole, to be drawn.
      std::vector<Span> covered, seen;
      for (int rank = 0; rank < 6; ++rank) {
        if (rank == 2) seen = covered;
        std::vector<Span> own;
        for (std::size_t k = a; k < b; ++k)
          if (segs[k].rank == rank) own.emplace_back(segs[k].t0, segs[k].t1);
        if (own.empty()) continue;
        unite(own, kTol);
        for (const Span& s : minus(own, rank == 4 ? seen : covered, kTol))
          out.push_back(ofRank(rank, lineOf(s.first * ux - off * uy, s.first * uy + off * ux,
                                            s.second * ux - off * uy, s.second * uy + off * ux)));
        covered.insert(covered.end(), own.begin(), own.end());
        unite(covered, kTol);
      }
      a = b;
    }
    i = j;
  }
}

bool sameRound(const Curve& a, const Curve& b) {
  return std::hypot(a.x1 - b.x1, a.y1 - b.y1) < kTol && std::fabs(a.r - b.r) < kTol;
}

// Does the round `a` already say everything the round `b` does?
bool roundCovers(const Curve& a, const Curve& b) {
  if (!sameRound(a, b)) return false;
  if (a.kind == Curve::Kind::Circle) return true;
  if (b.kind == Curve::Kind::Circle) return false;
  const double slack = kTol / std::max(a.r, kTol);
  const double from = turned(b.a0 - a.a0);
  const double lead = from > kTwoPi - slack ? 0.0 : from;       // b starting a hair before a's start
  return lead + sweepOf(b) <= sweepOf(a) + slack;
}

bool sameOther(const Curve& a, const Curve& b) {
  if (a.kind != b.kind) return false;
  if (a.kind == Curve::Kind::Ellipse) {
    if (std::hypot(a.x1 - b.x1, a.y1 - b.y1) > kTol || std::fabs(a.r - b.r) > kTol || std::fabs(a.r2 - b.r2) > kTol) return false;
    const double t = std::fabs(std::remainder(a.turn - b.turn, M_PI));
    return t * a.r < kTol || std::fabs(a.r - a.r2) < kTol;
  }
  if (a.points.size() != b.points.size()) return false;
  bool same = true, back = true;
  const std::size_t n = a.points.size();
  for (std::size_t i = 0; i < n; ++i) {
    if (std::hypot(a.points[i].x - b.points[i].x, a.points[i].y - b.points[i].y) > kTol) same = false;
    if (std::hypot(a.points[i].x - b.points[n - 1 - i].x, a.points[i].y - b.points[n - 1 - i].y) > kTol) back = false;
  }
  return same || back;
}

// Arcs and circles: the arcs of one circle run together (a circle comes out
// of the kernel as two halves as often as not), then what a higher rank
// already says is dropped.
void tidyRounds(const std::vector<ViewLine>& in, std::vector<ViewLine>& out) {
  std::vector<ViewLine> rounds;
  for (const ViewLine& l : in)
    if (l.curve.kind == Curve::Kind::Arc || l.curve.kind == Curve::Kind::Circle) rounds.push_back(l);
  std::vector<std::pair<int, Curve>> merged;
  std::vector<char> used(rounds.size(), 0);
  for (std::size_t i = 0; i < rounds.size(); ++i) {
    if (used[i]) continue;
    const Curve& first = rounds[i].curve;
    const int rank = rankOf(rounds[i]);
    const double slack = kTol / std::max(first.r, kTol);
    bool whole = false;
    std::vector<Span> spans;
    for (std::size_t j = i; j < rounds.size(); ++j) {
      if (used[j] || rankOf(rounds[j]) != rank || !sameRound(first, rounds[j].curve)) continue;
      used[j] = 1;
      const Curve& c = rounds[j].curve;
      if (c.kind == Curve::Kind::Circle) { whole = true; continue; }
      // Twice over, a turn apart, so that an arc running through where the
      // angles start again meets the one that carries on from there.
      const double s = turned(c.a0), e = s + sweepOf(c);
      spans.emplace_back(s, e);
      spans.emplace_back(s + kTwoPi, e + kTwoPi);
    }
    unite(spans, slack);
    for (const Span& s : spans) whole = whole || s.second - s.first >= kTwoPi - slack;
    Curve c = first;
    if (whole) {
      c.kind = Curve::Kind::Circle;
      c.a0 = c.a1 = 0;
      merged.emplace_back(rank, c);
      continue;
    }
    for (const Span& s : spans) {
      if (s.first >= kTwoPi) continue;
      // Not the tail of a longer one that began the turn before.
      bool tail = false;
      for (const Span& d : spans)
        if (d.first - kTwoPi <= s.first + slack && s.second <= d.second - kTwoPi + slack &&
            d.second - d.first > s.second - s.first + slack) tail = true;
      if (tail) continue;
      c.kind = Curve::Kind::Arc;
      c.a0 = s.first;
      c.a1 = s.second;
      merged.emplace_back(rank, c);
    }
  }
  std::stable_sort(merged.begin(), merged.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
  std::vector<Curve> kept;
  for (const auto& m : merged) {
    bool said = false;
    for (std::size_t k = 0; k < kept.size() && !said; ++k) said = roundCovers(kept[k], m.second);
    if (said) continue;
    kept.push_back(m.second);
    out.push_back(ofRank(m.first, m.second));
  }
}

void tidy(std::vector<ViewLine>& lines) {
  std::vector<ViewLine> out;
  tidyLines(lines, out);
  tidyRounds(lines, out);
  // Ellipses and free curves: only an exact twin is dropped.
  std::vector<ViewLine> others;
  for (const ViewLine& l : lines)
    if (l.curve.kind == Curve::Kind::Ellipse || l.curve.kind == Curve::Kind::Polyline) others.push_back(l);
  std::stable_sort(others.begin(), others.end(), [](const ViewLine& a, const ViewLine& b) { return rankOf(a) < rankOf(b); });
  const std::size_t from = out.size();
  for (const ViewLine& l : others) {
    bool said = false;
    for (std::size_t k = from; k < out.size() && !said; ++k) said = sameOther(out[k].curve, l.curve);
    if (!said) out.push_back(l);
  }
  lines.swap(out);
}

// ---------------------------------------------------------------- a section

// The model with everything in front of the plane through `on` (facing the
// eye of `f`) taken away, and the flat faces the cut left.
bool cutAway(const TopoDS_Shape& model, const Frame& f, const gp_Pnt& on, TopoDS_Shape& out,
             std::vector<TopoDS_Face>& cutFaces, std::string& why) {
  const gp_Pln plane(on, gp_Dir(f.n));
  BRepBuilderAPI_MakeFace mf(plane);
  if (!mf.IsDone()) { why = "Could not cut"; return false; }
  const TopoDS_Face wall = mf.Face();
  BRepPrimAPI_MakeHalfSpace inFront(wall, on.Translated(f.n));
  BRepAlgoAPI_Cut cut(model, inFront.Solid(), kernelProgress());
  if (!cut.IsDone() || cut.HasErrors()) { why = "Could not cut"; return false; }
  out = cut.Shape();
  if (out.IsNull() || !TopExp_Explorer(out, TopAbs_FACE).More()) { why = "Nothing behind the cut"; return false; }
  if (BRepCheck_Analyzer(out).IsValid() != Standard_True) { why = "Could not cut"; return false; }
  // A solid cut by a plane is a solid still, or the cut went wrong.
  if (TopExp_Explorer(model, TopAbs_SOLID).More() && !TopExp_Explorer(out, TopAbs_SOLID).More()) {
    why = "Could not cut";
    return false;
  }
  // The cut faces: flat, in the cutting plane, looking at the eye. Where the
  // kernel says which of them came of the cutting wall only those are taken
  // (a face of the model that already lay in the plane is no cut); where it
  // names none of them, all that lie there are.
  TopTools_IndexedMapOfShape ofWall;
  for (TopTools_ListOfShape::Iterator it(cut.Modified(wall)); it.More(); it.Next()) ofWall.Add(it.Value());
  std::vector<TopoDS_Face> lying;
  TopTools_IndexedMapOfShape faces;
  TopExp::MapShapes(out, TopAbs_FACE, faces);
  for (int i = 1; i <= faces.Extent(); ++i) {
    const TopoDS_Face face = TopoDS::Face(faces(i));
    BRepAdaptor_Surface s(face);
    if (s.GetType() != GeomAbs_Plane) continue;
    gp_Pnt p;
    gp_Vec du, dv;
    s.D1(s.FirstUParameter(), s.FirstVParameter(), p, du, dv);
    gp_Vec nrm = du.Crossed(dv);
    if (nrm.Magnitude() < 1e-12) continue;
    nrm.Normalize();
    if (face.Orientation() == TopAbs_REVERSED) nrm.Reverse();
    if (nrm.Dot(f.n) < 1 - 1e-7 || std::fabs(gp_Vec(on, p).Dot(f.n)) > kTol) continue;
    lying.push_back(face);
    if (ofWall.Contains(face)) cutFaces.push_back(face);
  }
  if (cutFaces.empty()) cutFaces = lying;
  return true;
}

// Lines at `angle` across each face, `spacing` apart, only where the face
// is: between its outline and its holes. A face's edges are all the borders
// there are, and a line across them is inside after the first, outside after
// the second, and so on -- which needs no telling of outline from hole.
void hatchFaces(const std::vector<TopoDS_Face>& faces, const Frame& f, double spacing, double angle,
                std::vector<Curve>& out) {
  if (spacing < 1e-4 || !std::isfinite(angle)) return;
  const double ca = std::cos(angle), sa = std::sin(angle);
  for (const TopoDS_Face& face : faces) {
    // The face's border as short straight sides, turned so that the hatch
    // lines run along X.
    std::vector<std::pair<Pt, Pt>> sides;
    double lo = 1e300, hi = -1e300;
    for (TopExp_Explorer ex(face, TopAbs_EDGE); ex.More(); ex.Next()) {
      const TopoDS_Edge e = TopoDS::Edge(ex.Current());
      if (BRep_Tool::Degenerated(e)) continue;
      BRepAdaptor_Curve cu(e);
      const double a = cu.FirstParameter(), b = cu.LastParameter();
      if (!(b > a) || Precision::IsInfinite(a) || Precision::IsInfinite(b)) continue;
      const int n = cu.GetType() == GeomAbs_Line ? 1 : 64;
      Pt prev;
      for (int i = 0; i <= n; ++i) {
        double u, v;
        f.to2(cu.Value(a + (b - a) * i / n), u, v);
        const Pt p{u * ca + v * sa, v * ca - u * sa};
        if (i) sides.emplace_back(prev, p);
        prev = p;
        lo = std::min(lo, p.y);
        hi = std::max(hi, p.y);
      }
    }
    if (sides.empty() || (hi - lo) / spacing > 20000) continue;
    const long first = long(std::ceil(lo / spacing - 0.5)), last = long(std::floor(hi / spacing - 0.5));
    std::vector<double> xs;
    for (long k = first; k <= last; ++k) {
      const double y = (double(k) + 0.5) * spacing;
      xs.clear();
      for (const auto& side : sides) {
        const Pt& p = side.first;
        const Pt& q = side.second;
        if ((p.y <= y) == (q.y <= y)) continue;
        xs.push_back(p.x + (y - p.y) * (q.x - p.x) / (q.y - p.y));
      }
      std::sort(xs.begin(), xs.end());
      for (std::size_t i = 0; i + 1 < xs.size(); i += 2) {
        if (xs[i + 1] - xs[i] < kTol) continue;
        // Turned back to the way the view lies.
        out.push_back(lineOf(xs[i] * ca - y * sa, xs[i] * sa + y * ca, xs[i + 1] * ca - y * sa, xs[i + 1] * sa + y * ca));
      }
    }
  }
}

// ------------------------------------------------------------------ a detail

std::vector<Pt> ellipsePoints(const Curve& e, int n) {
  std::vector<Pt> pts;
  const double ct = std::cos(e.turn), st = std::sin(e.turn);
  for (int i = 0; i <= n; ++i) {
    const double t = kTwoPi * i / n;
    const double px = e.r * std::cos(t), py = e.r2 * std::sin(t);
    pts.push_back({e.x1 + px * ct - py * st, e.y1 + px * st + py * ct});
  }
  return pts;
}

// The part of a straight line inside a circle.
bool lineInCircle(Pt a, Pt b, double cx, double cy, double r, Pt& a2, Pt& b2) {
  const double dx = b.x - a.x, dy = b.y - a.y, fx = a.x - cx, fy = a.y - cy;
  const double A = dx * dx + dy * dy, B = 2 * (fx * dx + fy * dy), C = fx * fx + fy * fy - r * r;
  if (A < 1e-24) return false;
  const double disc = B * B - 4 * A * C;
  if (disc <= 0) return false;
  const double root = std::sqrt(disc);
  const double t0 = std::max(0.0, (-B - root) / (2 * A)), t1 = std::min(1.0, (-B + root) / (2 * A));
  if (t1 - t0 <= 0 || (t1 - t0) * std::sqrt(A) < kTol) return false;
  a2 = {a.x + dx * t0, a.y + dy * t0};
  b2 = {a.x + dx * t1, a.y + dy * t1};
  return true;
}

// One curve cut down to what of it is inside a circle.
void clipToCircle(const Curve& c, double cx, double cy, double r, std::vector<Curve>& out) {
  switch (c.kind) {
    case Curve::Kind::Line: {
      Pt a, b;
      if (lineInCircle({c.x1, c.y1}, {c.x2, c.y2}, cx, cy, r, a, b)) out.push_back(lineOf(a.x, a.y, b.x, b.y));
      return;
    }
    case Curve::Kind::Arc:
    case Curve::Kind::Circle: {
      const double D = std::hypot(cx - c.x1, cy - c.y1);
      if (D + c.r <= r) { out.push_back(c); return; }         // all of it inside
      if (D >= r + c.r || D + r <= c.r || D < 1e-12) return;  // none of it
      // The part of its circle that is inside: so far either way round from
      // the direction of the clipping circle's centre.
      const double mid = std::atan2(cy - c.y1, cx - c.x1);
      const double half = std::acos(std::clamp((D * D + c.r * c.r - r * r) / (2 * D * c.r), -1.0, 1.0));
      Curve piece = c;
      piece.kind = Curve::Kind::Arc;
      if (c.kind == Curve::Kind::Circle) {
        piece.a0 = mid - half;
        piece.a1 = mid + half;
        if (2 * half * c.r >= kTol) out.push_back(piece);
        return;
      }
      const double from = c.a0, to = c.a0 + sweepOf(c);
      const double start = c.a0 + turned(mid - half - c.a0);   // the inside part, begun at or after the arc's start
      for (double shift : {0.0, -kTwoPi}) {
        const double lo = std::max(from, start + shift), hi = std::min(to, start + shift + 2 * half);
        if ((hi - lo) * c.r < kTol) continue;
        piece.a0 = lo;
        piece.a1 = hi;
        out.push_back(piece);
      }
      return;
    }
    case Curve::Kind::Ellipse:
    case Curve::Kind::Polyline: {
      const std::vector<Pt> pts = c.kind == Curve::Kind::Ellipse ? ellipsePoints(c, 96) : c.points;
      Curve run;
      run.kind = Curve::Kind::Polyline;
      auto flush = [&] {
        if (run.points.size() >= 2) out.push_back(run);
        run.points.clear();
      };
      for (std::size_t i = 0; i + 1 < pts.size(); ++i) {
        Pt a, b;
        if (!lineInCircle(pts[i], pts[i + 1], cx, cy, r, a, b)) { flush(); continue; }
        if (run.points.empty() || std::hypot(run.points.back().x - a.x, run.points.back().y - a.y) > 1e-9) {
          flush();
          run.points.push_back(a);
        }
        run.points.push_back(b);
      }
      flush();
      return;
    }
  }
}

// ---------------------------------------------------------- centres and names

// The centre line of a round face seen from beside it, or its centre mark
// seen along it; nothing for a face seen at a slant, or one that is not a
// cylinder or a cone. `past` is how far the lines run beyond the face.
bool centreOfFace(const TopoDS_Face& face, const Frame& f, double past, std::vector<Curve>& out) {
  BRepAdaptor_Surface s(face);
  gp_Ax1 axis;
  if (s.GetType() == GeomAbs_Cylinder) axis = s.Cylinder().Axis();
  else if (s.GetType() == GeomAbs_Cone) axis = s.Cone().Axis();
  else return false;
  const gp_Pnt base = axis.Location();
  const gp_Vec dir(axis.Direction());
  // How far along its axis the face reaches, and how far out from it.
  double lo = 1e300, hi = -1e300, wide = 0;
  for (TopExp_Explorer ex(face, TopAbs_EDGE); ex.More(); ex.Next()) {
    const TopoDS_Edge e = TopoDS::Edge(ex.Current());
    if (BRep_Tool::Degenerated(e)) continue;
    BRepAdaptor_Curve cu(e);
    const double a = cu.FirstParameter(), b = cu.LastParameter();
    if (!(b > a) || Precision::IsInfinite(a) || Precision::IsInfinite(b)) continue;
    for (int i = 0; i <= 8; ++i) {
      const gp_Vec to(base, cu.Value(a + (b - a) * i / 8));
      const double t = to.Dot(dir);
      lo = std::min(lo, t);
      hi = std::max(hi, t);
      wide = std::max(wide, (to - dir * t).Magnitude());
    }
  }
  if (lo > hi) return false;
  const double along = dir.Dot(f.n);
  if (std::fabs(along) > 1 - 1e-9) {
    double cu, cv;
    f.to2(base, cu, cv);
    const double reach = wide + past;
    out.push_back(lineOf(cu - reach, cv, cu + reach, cv));
    out.push_back(lineOf(cu, cv - reach, cu, cv + reach));
    return true;
  }
  if (std::fabs(along) > 1e-9) return false;
  double au, av, bu, bv;
  f.to2(base.Translated(dir * lo), au, av);
  f.to2(base.Translated(dir * hi), bu, bv);
  const double len = std::hypot(bu - au, bv - av);
  if (len < kTol) return false;
  const double ex = (bu - au) / len * past, ey = (bv - av) / len * past;
  out.push_back(lineOf(au - ex, av - ey, bu + ex, bv + ey));
  return true;
}

bool sameLine(const Curve& a, const Curve& b) {
  const bool fwd = std::hypot(a.x1 - b.x1, a.y1 - b.y1) < kTol && std::hypot(a.x2 - b.x2, a.y2 - b.y2) < kTol;
  const bool rev = std::hypot(a.x1 - b.x2, a.y1 - b.y2) < kTol && std::hypot(a.x2 - b.x1, a.y2 - b.y1) < kTol;
  return fwd || rev;
}

// Every round face's centre line or mark, each once (a hole a slot has cut
// in two is two faces on one axis).
void centresOf(const TopoDS_Shape& shape, const Frame& f, double past, std::vector<Curve>& out) {
  TopTools_IndexedMapOfShape faces;
  TopExp::MapShapes(shape, TopAbs_FACE, faces);
  for (int i = 1; i <= faces.Extent(); ++i) {
    std::vector<Curve> made;
    try {
      if (!centreOfFace(TopoDS::Face(faces(i)), f, past, made)) continue;
    } catch (const Standard_Failure&) {
      continue;
    }
    for (const Curve& c : made) {
      bool said = false;
      for (const Curve& had : out) said = said || sameLine(had, c);
      if (!said) out.push_back(c);
    }
  }
}

// Each edge and corner of the model that has a name, projected on its own.
void namedOf(const Body& model, const Frame& f, Projection& p) {
  const TopoDS_Shape& shape = model.shape();
  const gp_Ax3 plane = f.ax();
  TopTools_IndexedDataMapOfShapeListOfShape facesOf;
  TopExp::MapShapesAndAncestors(shape, TopAbs_EDGE, TopAbs_FACE, facesOf);
  TopTools_IndexedMapOfShape edges, corners;
  TopExp::MapShapes(shape, TopAbs_EDGE, edges);
  TopExp::MapShapes(shape, TopAbs_VERTEX, corners);
  for (int i = 1; i <= edges.Extent(); ++i) {
    const TopoDS_Edge e = TopoDS::Edge(edges(i));
    // A seam is where a round face is sewn to itself: nothing anybody sees.
    bool seam = false;
    if (facesOf.Contains(e))
      for (TopTools_ListOfShape::Iterator it(facesOf.FindFromKey(e)); it.More(); it.Next())
        if (BRep_Tool::IsClosed(e, TopoDS::Face(it.Value()))) seam = true;
    if (seam) continue;
    NamedEdge ne;
    SeenCurve sc;
    if (!model.keyOf(e, ne.key) || !seenEdge(e, plane, sc)) continue;
    ne.curve = fromSeen(sc);
    // How near the eye it comes, read at a few points of it.
    BRepAdaptor_Curve cu(e);
    const double a = cu.FirstParameter(), b = cu.LastParameter();
    ne.depth = -1e300;
    for (int k = 0; k <= 8; ++k) ne.depth = std::max(ne.depth, gp_Vec(f.o, cu.Value(a + (b - a) * k / 8)).Dot(f.n));
    p.edges.push_back(std::move(ne));
  }
  for (int i = 1; i <= corners.Extent(); ++i) {
    NamedPoint np;
    if (!model.keyOf(corners(i), np.key)) continue;
    const gp_Pnt at = BRep_Tool::Pnt(TopoDS::Vertex(corners(i)));
    f.to2(at, np.x, np.y);
    np.depth = gp_Vec(f.o, at).Dot(f.n);
    p.points.push_back(np);
  }
}

void boxOf(const Curve& c, double& x0, double& y0, double& x1, double& y1) {
  auto add = [&](double x, double y) {
    x0 = std::min(x0, x); x1 = std::max(x1, x);
    y0 = std::min(y0, y); y1 = std::max(y1, y);
  };
  switch (c.kind) {
    case Curve::Kind::Line:
      add(c.x1, c.y1);
      add(c.x2, c.y2);
      break;
    case Curve::Kind::Circle:
      add(c.x1 - c.r, c.y1 - c.r);
      add(c.x1 + c.r, c.y1 + c.r);
      break;
    case Curve::Kind::Arc: {
      // Its two ends, and whichever of the four points furthest right, up,
      // left and down on its circle it passes through: a shallow arc of a
      // big circle is nowhere near as big as the circle.
      const double sweep = sweepOf(c);
      add(c.x1 + c.r * std::cos(c.a0), c.y1 + c.r * std::sin(c.a0));
      add(c.x1 + c.r * std::cos(c.a0 + sweep), c.y1 + c.r * std::sin(c.a0 + sweep));
      for (int q = 0; q < 4; ++q)
        if (turned(q * M_PI / 2 - c.a0) <= sweep) add(c.x1 + c.r * std::cos(q * M_PI / 2), c.y1 + c.r * std::sin(q * M_PI / 2));
      break;
    }
    case Curve::Kind::Ellipse: {
      // Half as wide and half as high as it stands when turned.
      const double ct = std::cos(c.turn), st = std::sin(c.turn);
      const double w = std::hypot(c.r * ct, c.r2 * st), h = std::hypot(c.r * st, c.r2 * ct);
      add(c.x1 - w, c.y1 - h);
      add(c.x1 + w, c.y1 + h);
      break;
    }
    case Curve::Kind::Polyline:
      for (const Pt& p : c.points) add(p.x, p.y);
      break;
  }
}

Projection projectWith(const Drawing& d, const Sheet& s, const View& v, const Body& model,
                       const std::vector<Projection>* done, int depth) {
  Projection p;
  p.view = v.id;
  if (model.isNull()) { p.error = "Nothing to draw"; return p; }
  try {
    // Hidden-line removal is where the kernel is most given to falling over
    // outright; this turns such a fall into a failure that is caught below.
    OCC_CATCH_SIGNALS
    Frame f;
    std::string why;
    if (!frameFor(s, v, model, f, why, 0)) { p.error = why; return p; }
    p.frame = f.ax();
    const double scale = scaleFor(s, v, 0);

    if (v.kind == ViewKind::Detail) {
      if (v.cr < kTol) { p.error = "Circle too small"; return p; }
      const View* parent = viewIn(s, v.parent);
      const Projection* from = nullptr;
      if (done)
        for (const Projection& q : *done)
          if (q.view == v.parent) from = &q;
      Projection made;
      if (!from) {
        if (!parent || depth > 16) { p.error = "Parent view is gone"; return p; }
        made = projectWith(d, s, *parent, model, done, depth + 1);
        from = &made;
      }
      if (!from->ok) { p.error = from->error; return p; }
      for (const ViewLine& l : from->lines) {
        std::vector<Curve> pieces;
        clipToCircle(l.curve, v.cx, v.cy, v.cr, pieces);
        for (Curve& c : pieces) {
          ViewLine piece = l;
          piece.curve = std::move(c);
          p.lines.push_back(std::move(piece));
        }
      }
      for (const Curve& c : from->hatch) clipToCircle(c, v.cx, v.cy, v.cr, p.hatch);
      for (const Curve& c : from->centres) clipToCircle(c, v.cx, v.cy, v.cr, p.centres);
      p.polygonal = from->polygonal;
      p.edges = from->edges;
      p.points = from->points;
      p.x0 = v.cx - v.cr; p.x1 = v.cx + v.cr;
      p.y0 = v.cy - v.cr; p.y1 = v.cy + v.cr;
      p.ok = true;
      return p;
    }

    TopoDS_Shape shape = model.shape();
    if (v.kind == ViewKind::Section) {
      const View* parent = viewIn(s, v.parent);
      Frame pf;
      if (!parent || !frameFor(s, *parent, model, pf, why, 0)) { p.error = "Parent view is gone"; return p; }
      std::vector<TopoDS_Face> cutFaces;
      TopoDS_Shape cut;
      if (!cutAway(shape, f, pf.at(v.ax, v.ay), cut, cutFaces, why)) { p.error = why; return p; }
      shape = cut;
      p.cutFaces = int(cutFaces.size());
      for (const TopoDS_Face& face : cutFaces) {
        GProp_GProps g;
        BRepGProp::SurfaceProperties(face, g);
        p.cutArea += g.Mass();
      }
      hatchFaces(cutFaces, f, v.hatchSpacing / scale, v.hatchAngle, p.hatch);
    }

    TopTools_IndexedMapOfShape faces;
    TopExp::MapShapes(shape, TopAbs_FACE, faces);
    p.polygonal = v.method == Method::Polygonal || (v.method == Method::Auto && faces.Extent() > d.look.polygonalAbove);
    hiddenLines(shape, f, p.polygonal, p.lines);
    tidy(p.lines);
    if (p.lines.empty()) { p.error = "Nothing to see"; return p; }
    namedOf(model, f, p);
    if (v.centres) centresOf(shape, f, 3.0 / scale, p.centres);

    p.x0 = p.y0 = 1e300;
    p.x1 = p.y1 = -1e300;
    for (const ViewLine& l : p.lines) boxOf(l.curve, p.x0, p.y0, p.x1, p.y1);
    p.ok = true;
  } catch (const Standard_Failure&) {
    p = Projection();
    p.view = v.id;
    p.error = "Could not work out the view";
  }
  return p;
}

// ------------------------------------------------------------- on the sheet

Pt operator+(Pt a, Pt b) { return {a.x + b.x, a.y + b.y}; }
Pt operator-(Pt a, Pt b) { return {a.x - b.x, a.y - b.y}; }
Pt operator*(Pt a, double k) { return {a.x * k, a.y * k}; }
double dot(Pt a, Pt b) { return a.x * b.x + a.y * b.y; }
double cross(Pt a, Pt b) { return a.x * b.y - a.y * b.x; }
double norm(Pt a) { return std::hypot(a.x, a.y); }
Pt unit(Pt a, Pt otherwise) {
  const double l = norm(a);
  return l > 1e-9 ? a * (1 / l) : otherwise;
}
Pt turnedBy(Pt p, double a) {
  const double c = std::cos(a), s = std::sin(a);
  return {p.x * c - p.y * s, p.x * s + p.y * c};
}

// Where a view is put: the point (au, av) of its own plane sits at (x, y),
// and it is drawn `s` times its size.
struct Place { double x = 0, y = 0, s = 1, au = 0, av = 0; };

Pt onSheet(const Place& p, double u, double v) { return {p.x + p.s * (u - p.au), p.y + p.s * (v - p.av)}; }

bool placeFor(const Sheet& s, const View& v, Place& p, int depth) {
  if (depth > 16) return false;
  p = Place();
  p.s = scaleFor(s, v, 0);
  p.x = v.x;
  p.y = v.y;
  if (v.kind == ViewKind::Detail) { p.au = v.cx; p.av = v.cy; }
  if (v.kind == ViewKind::Projected) {
    // Held in line with the parent: level with it when beside it, straight
    // above or below it otherwise. Both have the model's origin as their
    // own, so in line means their origins are.
    const View* parent = viewIn(s, v.parent);
    Place pp;
    if (!parent || !placeFor(s, *parent, pp, depth + 1)) return false;
    if (v.side == Side::Right || v.side == Side::Left) p.y = pp.y - pp.s * pp.av;
    else p.x = pp.x - pp.s * pp.au;
  }
  return true;
}

// A number with so many decimals, whatever the locale.
std::string fixedText(double v, int decimals) {
  if (!std::isfinite(v)) return "?";
  char buf[64];
  const auto r = std::to_chars(buf, buf + sizeof buf, v, std::chars_format::fixed, std::clamp(decimals, 0, 9));
  if (r.ec != std::errc()) return "?";
  std::string t(buf, r.ptr);
  // Nothing, rounded from just below it, is not "-0.00".
  if (t.size() > 1 && t[0] == '-' && t.find_first_not_of("-0.") == std::string::npos) t.erase(0, 1);
  return t;
}

// What a dimension says: the number, its sign in front (R, the diameter
// sign), the unit, the tolerance, and whatever was asked for before and after.
std::string valueText(const Look& look, const Dimension& dim, double value, const std::string& lead, bool angle) {
  const std::string unit = angle ? std::string("\xC2\xB0") : (dim.showUnit ? " " + look.unit : std::string());
  std::string t = dim.prefix + (dim.reference ? "(" : "") + lead;
  if (dim.tolerance == Tolerance::Limits) {
    t += fixedText(value + dim.plus, dim.decimals) + unit + " / " + fixedText(value - dim.minus, dim.decimals) + unit;
  } else {
    t += fixedText(value, dim.decimals) + unit;
    if (dim.tolerance == Tolerance::PlusMinus) {
      if (std::fabs(dim.plus - dim.minus) < 1e-12) t += std::string(" \xC2\xB1") + fixedText(dim.plus, dim.decimals);
      else t += " +" + fixedText(dim.plus, dim.decimals) + "/-" + fixedText(dim.minus, dim.decimals);
    }
  }
  return t + (dim.reference ? ")" : "") + dim.suffix;
}

// What a name leads to, as a view sees it.
struct Seen {
  bool   isPoint = true;        // a corner, or an edge seen end-on
  double u = 0, v = 0;          // the point of it that was asked for
  Curve  curve;                 // the edge as seen, when it is one
  TopoDS_Shape shape;           // what the name resolved to
};

// False when the name leads nowhere (`lost`) or to something that is neither
// a corner nor an edge.
bool locate(const Body& model, const Frame& f, const Ref& ref, Seen& out, bool& lost) {
  const Resolved res = model.resolve(ref.key);
  if ((res.conf != Confidence::Exact && res.conf != Confidence::Matched) || res.shapes.empty()) {
    lost = true;
    return false;
  }
  out = Seen();
  out.shape = res.one();
  if (out.shape.ShapeType() == TopAbs_VERTEX) {
    f.to2(BRep_Tool::Pnt(TopoDS::Vertex(out.shape)), out.u, out.v);
    return true;
  }
  if (out.shape.ShapeType() != TopAbs_EDGE) return false;
  const TopoDS_Edge e = TopoDS::Edge(out.shape);
  SeenCurve sc;
  if (!seenEdge(e, f.ax(), sc)) {
    // Seen end-on: every point of it is the one point.
    BRepAdaptor_Curve c(e);
    f.to2(c.Value(c.FirstParameter()), out.u, out.v);
    return true;
  }
  out.isPoint = false;
  out.curve = fromSeen(sc);
  const Curve& c = out.curve;
  switch (c.kind) {
    case Curve::Kind::Line:
      if (ref.part == RefPart::Start) { out.u = c.x1; out.v = c.y1; }
      else if (ref.part == RefPart::End) { out.u = c.x2; out.v = c.y2; }
      else { out.u = 0.5 * (c.x1 + c.x2); out.v = 0.5 * (c.y1 + c.y2); }
      break;
    case Curve::Kind::Arc: {
      out.u = c.x1; out.v = c.y1;
      double a = 0;
      bool onIt = true;
      if (ref.part == RefPart::Start) a = c.a0;
      else if (ref.part == RefPart::End) a = c.a0 + sweepOf(c);
      else if (ref.part == RefPart::Middle) a = c.a0 + 0.5 * sweepOf(c);
      else onIt = false;
      if (onIt) { out.u += c.r * std::cos(a); out.v += c.r * std::sin(a); }
      break;
    }
    case Curve::Kind::Circle:
    case Curve::Kind::Ellipse:
      out.u = c.x1; out.v = c.y1;
      break;
    case Curve::Kind::Polyline: {
      const Pt p = ref.part == RefPart::Start ? c.points.front()
                 : ref.part == RefPart::End ? c.points.back() : c.points[c.points.size() / 2];
      out.u = p.x; out.v = p.y;
      break;
    }
  }
  return true;
}

// A dimension worked out against the model: what it reads, and where on the
// sheet the things it measures are.
struct Solved {
  Measured m;
  Place    place;
  std::vector<Pt> pts;          // the points measured between; Radius, Diameter: the centre; Angle: where the edges meet
  Pt       e{1, 0}, n{0, 1};    // Linear kinds: along the dimension line, and across it
  double   radius = 0;          // Radius, Diameter: of the circle, on the sheet
  Pt       d1, d2;              // Angle: along each edge, away from where they meet
  double   reach1 = 0, reach2 = 0;   // Angle: how far along each its edge goes
};

Solved solve(const Drawing& d, const Sheet& s, const Dimension& dim, const Body& model) {
  Solved r;
  r.m.dim = dim.id;
  auto fail = [&](const std::string& why, bool lost) {
    r.m.ok = false;
    r.m.lost = lost;
    r.m.why = why;
    r.m.values.clear();
  };
  if (model.isNull()) { fail("Lost", true); return r; }
  const View* view = viewIn(s, dim.view);
  Frame f;
  std::string why;
  if (!view || !frameFor(s, *view, model, f, why, 0) || !placeFor(s, *view, r.place, 0)) {
    fail(why.empty() ? "View is gone" : why, false);
    return r;
  }
  if (fromIso(s, *view)) { fail("Not on an isometric view", false); return r; }
  std::vector<Seen> seen(dim.refs.size());
  for (std::size_t i = 0; i < dim.refs.size(); ++i) {
    bool lost = false;
    if (!locate(model, f, dim.refs[i], seen[i], lost)) {
      fail(lost ? "Lost" : "Not a point or an edge", lost);
      return r;
    }
  }
  const double sc = r.place.s;
  auto put = [&](double u, double v) { return onSheet(r.place, u, v); };
  auto isLine = [&](std::size_t i) { return !seen[i].isPoint && seen[i].curve.kind == Curve::Kind::Line; };

  switch (dim.kind) {
    case DimKind::Linear:
    case DimKind::Baseline:
    case DimKind::Chain:
    case DimKind::Ordinate: {
      if (dim.kind == DimKind::Linear && seen.size() == 1 && !seen[0].isPoint) {
        // One edge: from one end of it to the other.
        const Curve& c = seen[0].curve;
        if (c.kind == Curve::Kind::Line) {
          r.pts = {put(c.x1, c.y1), put(c.x2, c.y2)};
        } else if (c.kind == Curve::Kind::Arc) {
          const double a1 = c.a0 + sweepOf(c);
          r.pts = {put(c.x1 + c.r * std::cos(c.a0), c.y1 + c.r * std::sin(c.a0)),
                   put(c.x1 + c.r * std::cos(a1), c.y1 + c.r * std::sin(a1))};
        } else if (c.kind == Curve::Kind::Polyline) {
          r.pts = {put(c.points.front().x, c.points.front().y), put(c.points.back().x, c.points.back().y)};
        } else {
          fail("Has no ends", false);
          return r;
        }
      } else if (dim.kind == DimKind::Linear && seen.size() == 2 && isLine(0) && isLine(1) &&
                 dim.refs[0].part == RefPart::Whole && dim.refs[1].part == RefPart::Whole) {
        // Two edges: from the middle of one straight across to the other.
        const Curve& a = seen[0].curve;
        const Curve& b = seen[1].curve;
        const Pt mid{0.5 * (a.x1 + a.x2), 0.5 * (a.y1 + a.y2)};
        const Pt along = unit(Pt{b.x2 - b.x1, b.y2 - b.y1}, Pt{1, 0});
        // How far apart two edges are is one number only when they run the
        // same way; between two that do not, it would depend on where along
        // them it was taken.
        if (std::fabs(cross(unit(Pt{a.x2 - a.x1, a.y2 - a.y1}, Pt{1, 0}), along)) > 1e-9) {
          fail("Edges are not parallel", false);
          return r;
        }
        const Pt foot = Pt{b.x1, b.y1} + along * dot(mid - Pt{b.x1, b.y1}, along);
        r.pts = {put(mid.x, mid.y), put(foot.x, foot.y)};
      } else {
        for (const Seen& q : seen) r.pts.push_back(put(q.u, q.v));
      }
      if (r.pts.size() < 2 || (dim.kind == DimKind::Linear && r.pts.size() != 2)) {
        fail("Needs two points", false);
        return r;
      }
      if (dim.dir == DimDir::Vertical) r.e = {0, 1};
      else if (dim.dir == DimDir::Aligned && dim.kind != DimKind::Ordinate) r.e = unit(r.pts[1] - r.pts[0], Pt{1, 0});
      else r.e = {1, 0};
      r.n = {-r.e.y, r.e.x};
      auto apart = [&](std::size_t a, std::size_t b) { return std::fabs(dot(r.pts[b] - r.pts[a], r.e)) / sc; };
      if (dim.kind == DimKind::Ordinate) {
        for (std::size_t i = 0; i < r.pts.size(); ++i) r.m.values.push_back(apart(0, i));
      } else {
        for (std::size_t i = 1; i < r.pts.size(); ++i) r.m.values.push_back(apart(dim.kind == DimKind::Chain ? i - 1 : 0, i));
      }
      r.m.text = valueText(d.look, dim, r.m.values.front(), "", false);
      break;
    }
    case DimKind::Radius:
    case DimKind::Diameter: {
      if (seen.size() != 1 || seen[0].isPoint ||
          (seen[0].curve.kind != Curve::Kind::Circle && seen[0].curve.kind != Curve::Kind::Arc)) {
        fail("Not round here", false);
        return r;
      }
      const Curve& c = seen[0].curve;
      r.pts = {put(c.x1, c.y1)};
      r.radius = c.r * sc;
      const bool across = dim.kind == DimKind::Diameter;
      r.m.values.push_back(across ? 2 * c.r : c.r);
      r.m.text = valueText(d.look, dim, r.m.values.front(), across ? "\xC3\x98" : "R", false);
      break;
    }
    case DimKind::Angle: {
      if (seen.size() != 2 || !isLine(0) || !isLine(1)) {
        fail("Needs two straight edges", false);
        return r;
      }
      const Curve& a = seen[0].curve;
      const Curve& b = seen[1].curve;
      const Pt a1 = put(a.x1, a.y1), a2 = put(a.x2, a.y2), b1 = put(b.x1, b.y1), b2 = put(b.x2, b.y2);
      const Pt ua = unit(a2 - a1, Pt{1, 0}), ub = unit(b2 - b1, Pt{1, 0});
      const double x = cross(ua, ub);
      if (std::fabs(x) < 1e-9) { fail("Edges are parallel", false); return r; }
      const Pt meet = a1 + ua * (cross(b1 - a1, ub) / x);
      r.pts = {meet};
      r.d1 = unit((a1 + a2) * 0.5 - meet, ua);
      r.d2 = unit((b1 + b2) * 0.5 - meet, ub);
      if (dim.supplement) r.d2 = r.d2 * -1;
      r.reach1 = std::max(dot(a1 - meet, r.d1), dot(a2 - meet, r.d1));
      r.reach2 = std::max(dot(b1 - meet, r.d2), dot(b2 - meet, r.d2));
      r.m.values.push_back(std::acos(std::clamp(dot(r.d1, r.d2), -1.0, 1.0)) * 180 / M_PI);
      r.m.text = valueText(d.look, dim, r.m.values.front(), "", true);
      break;
    }
  }
  r.m.ok = true;
  return r;
}

// Where primitives go, with whose they are.
struct Out {
  std::vector<Prim>& prims;
  const Look& look;
  Owner owner;

  Prim& add(Prim::Kind kind, Style style) {
    Prim p;
    p.kind = kind;
    p.style = style;
    const Pen pen = penFor(look, style);
    p.pen = pen.width;
    p.dash = pen.dash;
    p.owner = owner;
    prims.push_back(std::move(p));
    return prims.back();
  }
  void line(Style style, Pt a, Pt b) {
    Prim& p = add(Prim::Kind::Line, style);
    p.x1 = a.x; p.y1 = a.y; p.x2 = b.x; p.y2 = b.y;
  }
  void circle(Style style, Pt c, double r) {
    Prim& p = add(Prim::Kind::Circle, style);
    p.x1 = c.x; p.y1 = c.y; p.r = r;
  }
  void arc(Style style, Pt c, double r, double a0, double a1) {
    Prim& p = add(Prim::Kind::Arc, style);
    p.x1 = c.x; p.y1 = c.y; p.r = r; p.a0 = a0; p.a1 = a1;
  }
  void polygon(Style style, std::vector<Pt> pts) {
    Prim& p = add(Prim::Kind::Polygon, style);
    p.points = std::move(pts);
  }
  void text(Pt at, const std::string& t, double height, double angle = 0, Anchor anchor = Anchor::Left) {
    if (t.empty()) return;
    Prim& p = add(Prim::Kind::Text, Style::Text);
    p.x1 = at.x; p.y1 = at.y; p.text = t; p.height = height; p.angle = angle; p.anchor = anchor;
  }
  // Words that may run to several lines, each under the one before.
  void lines(Pt at, const std::string& t, double height, double angle, Anchor anchor) {
    std::size_t from = 0;
    int row = 0;
    while (from <= t.size()) {
      std::size_t to = t.find('\n', from);
      if (to == std::string::npos) to = t.size();
      text(at + turnedBy(Pt{0, -1.6 * height * row}, angle), t.substr(from, to - from), height, angle, anchor);
      from = to + 1;
      ++row;
    }
  }
  // A filled arrowhead, its point at `tip`, pointing along `dir`.
  void arrow(Pt tip, Pt dir) {
    const Pt back = tip - dir * look.arrow, across = Pt{-dir.y, dir.x} * (look.arrow / 6);
    polygon(Style::Dimension, {tip, back + across, back - across});
  }
  // A curve of a view, put where the view is.
  void curve(Style style, const Curve& c, const Place& pl, double pen) {
    Prim::Kind kind = Prim::Kind::Line;
    switch (c.kind) {
      case Curve::Kind::Line:     kind = Prim::Kind::Line; break;
      case Curve::Kind::Arc:      kind = Prim::Kind::Arc; break;
      case Curve::Kind::Circle:   kind = Prim::Kind::Circle; break;
      case Curve::Kind::Ellipse:  kind = Prim::Kind::Ellipse; break;
      case Curve::Kind::Polyline: kind = Prim::Kind::Polyline; break;
    }
    Prim& p = add(kind, style);
    p.pen = pen;
    const Pt a = onSheet(pl, c.x1, c.y1), b = onSheet(pl, c.x2, c.y2);
    p.x1 = a.x; p.y1 = a.y;
    if (c.kind == Curve::Kind::Line) { p.x2 = b.x; p.y2 = b.y; }
    p.r = c.r * pl.s;
    p.r2 = c.r2 * pl.s;
    p.a0 = c.a0;
    p.a1 = c.a1;
    p.angle = c.turn;
    for (const Pt& q : c.points) p.points.push_back(onSheet(pl, q.x, q.y));
  }
};

// One straight dimension: two extension lines, the dimension line `level`
// across from the origin, two arrowheads, and the text above its middle.
void drawLinear(Out& o, Pt a, Pt b, Pt e, Pt n, double level, double along, const std::string& text) {
  const Look& k = o.look;
  const Pt A = a + n * (level - dot(a, n)), B = b + n * (level - dot(b, n));
  auto extension = [&](Pt from, Pt to) {
    const double len = norm(to - from);
    const Pt dir = unit(to - from, n);
    o.line(Style::Dimension, len > k.extGap ? from + dir * k.extGap : from, to + dir * k.extPast);
  };
  extension(a, A);
  extension(b, B);
  const double D = norm(B - A);
  const Pt run = unit(B - A, e);
  if (D >= 2 * k.arrow + 1) {
    o.line(Style::Dimension, A, B);
    o.arrow(A, run * -1);
    o.arrow(B, run);
  } else {
    // No room between the extension lines: the arrows stand outside, pointing in.
    const double past = k.arrow + 2;
    o.line(Style::Dimension, A - run * past, B + run * past);
    o.arrow(A, run);
    o.arrow(B, run * -1);
  }
  const double th = readable(std::atan2(run.y, run.x));
  const Pt t{std::cos(th), std::sin(th)}, up{-std::sin(th), std::cos(th)};
  o.text((A + B) * 0.5 + t * along + up * 1.0, text, k.textHeight, th, Anchor::Centre);
}

void drawDimension(Out& o, const Dimension& dim, const Solved& sv) {
  const Look& k = o.look;
  const double h = k.textHeight;
  switch (dim.kind) {
    case DimKind::Linear:
      drawLinear(o, sv.pts[0], sv.pts[1], sv.e, sv.n, dot(sv.pts[0], sv.n) + dim.offset, dim.along, sv.m.text);
      break;
    case DimKind::Baseline: {
      // Each stands further off than the one before, far enough for its text.
      const double step = (2 * h + 3) * (dim.offset < 0 ? -1 : 1);
      for (std::size_t i = 1; i < sv.pts.size(); ++i)
        drawLinear(o, sv.pts[0], sv.pts[i], sv.e, sv.n, dot(sv.pts[0], sv.n) + dim.offset + double(i - 1) * step, 0,
                   valueText(k, dim, sv.m.values[i - 1], "", false));
      break;
    }
    case DimKind::Chain:
      for (std::size_t i = 1; i < sv.pts.size(); ++i)
        drawLinear(o, sv.pts[i - 1], sv.pts[i], sv.e, sv.n, dot(sv.pts[0], sv.n) + dim.offset, 0,
                   valueText(k, dim, sv.m.values[i - 1], "", false));
      break;
    case DimKind::Ordinate: {
      // A line out from each point to one level, its distance from the
      // datum written at the end of it, along it.
      const double level = dot(sv.pts[0], sv.n) + dim.offset;
      for (std::size_t i = 0; i < sv.pts.size(); ++i) {
        const Pt p = sv.pts[i], q = p + sv.n * (level - dot(p, sv.n));
        const Pt dir = unit(q - p, sv.n);
        o.line(Style::Dimension, norm(q - p) > k.extGap ? p + dir * k.extGap : p, q);
        const double th = readable(std::atan2(dir.y, dir.x));
        const Pt t{std::cos(th), std::sin(th)}, up{-std::sin(th), std::cos(th)};
        o.text(q + dir * 1.0 - up * (0.35 * h), valueText(k, dim, sv.m.values[i], "", false), h, th,
               dot(t, dir) > 0 ? Anchor::Left : Anchor::Right);
      }
      break;
    }
    case DimKind::Radius:
    case DimKind::Diameter: {
      // A line through the centre at the dimension's angle, an arrowhead
      // where it meets the circle, the text on it outside (or, with the
      // offset below nothing, inside).
      const Pt c = sv.pts[0], dir{std::cos(dim.along), std::sin(dim.along)};
      const Pt on = c + dir * sv.radius, far = c - dir * sv.radius;
      const double w = textWidth(sv.m.text, h);
      const bool outside = dim.offset >= 0;
      const Pt from = dim.kind == DimKind::Diameter ? far : c;
      o.line(Style::Dimension, from, outside ? on + dir * (dim.offset + w) : on);
      o.arrow(on, dir);
      if (dim.kind == DimKind::Diameter) o.arrow(far, dir * -1);
      const double th = readable(dim.along);
      const Pt up{-std::sin(th), std::cos(th)};
      o.text(on + dir * (dim.offset + (outside ? 0.5 : -0.5) * w) + up * 1.0, sv.m.text, h, th, Anchor::Centre);
      break;
    }
    case DimKind::Angle: {
      const Pt meet = sv.pts[0];
      const double rho = std::max(std::fabs(dim.offset), 2.0);
      double a1 = std::atan2(sv.d1.y, sv.d1.x), a2 = std::atan2(sv.d2.y, sv.d2.x);
      Pt d1 = sv.d1, d2 = sv.d2;
      double reach1 = sv.reach1, reach2 = sv.reach2;
      if (turned(a2 - a1) > M_PI) {
        std::swap(a1, a2);
        std::swap(d1, d2);
        std::swap(reach1, reach2);
      }
      const double sweep = turned(a2 - a1);
      o.arc(Style::Dimension, meet, rho, a1, a1 + sweep);
      // The arrowheads lie along the arc, pointing at its ends -- from
      // inside it where there is room, from outside where there is not.
      const double way = rho * sweep >= 2 * k.arrow + 1 ? 1.0 : -1.0;
      o.arrow(meet + d1 * rho, Pt{d1.y, -d1.x} * way);
      o.arrow(meet + d2 * rho, Pt{-d2.y, d2.x} * way);
      auto extension = [&](Pt dir, double reach) {
        if (rho <= reach + k.extGap) return;         // the arc meets the edge itself
        o.line(Style::Dimension, meet + dir * (std::max(reach, 0.0) + k.extGap), meet + dir * (rho + k.extPast));
      };
      extension(d1, reach1);
      extension(d2, reach2);
      const double am = a1 + 0.5 * sweep;
      o.text(meet + Pt{std::cos(am), std::sin(am)} * (rho + 1 + 0.6 * h) - Pt{0, 0.35 * h}, sv.m.text, h, 0, Anchor::Centre);
      break;
    }
  }
}

// What a leader points at: the named point when it is tied to one and the
// name still leads somewhere, else the place it was last given.
Pt targetOf(const Sheet& s, const Note& note, const Body& model, bool& lost) {
  const Pt fallback{note.px, note.py};
  if (!note.tied) return fallback;
  const View* view = viewIn(s, note.view);
  Frame f;
  Place pl;
  std::string why;
  Seen seen;
  bool gone = false;
  if (model.isNull() || !view || !frameFor(s, *view, model, f, why, 0) || !placeFor(s, *view, pl, 0) ||
      !locate(model, f, note.at, seen, gone)) {
    lost = true;
    return fallback;
  }
  return onSheet(pl, seen.u, seen.v);
}

void drawNote(Out& o, const Sheet& s, const Note& note, const Body& model, bool& lost) {
  const Look& k = o.look;
  const double h = note.height > 0 ? note.height : k.textHeight;
  const Pt at{note.x, note.y};
  switch (note.kind) {
    case NoteKind::Text:
      o.lines(at, note.text, h, note.angle, Anchor::Left);
      break;
    case NoteKind::Leader: {
      // The words, a short level shoulder beside their first line on the
      // side the point is, and a line from there to an arrowhead on the point.
      const Pt target = targetOf(s, note, model, lost);
      const bool right = note.x >= target.x;          // the words are to the right of what they point at
      o.lines(at, note.text, h, 0, right ? Anchor::Left : Anchor::Right);
      const double side = right ? -1.0 : 1.0;
      const Pt elbow = at + Pt{side * 1.0, 0.35 * h}, knee = elbow + Pt{side * 3.0, 0};
      o.line(Style::Dimension, elbow, knee);
      if (norm(target - knee) > 1e-9) {
        o.line(Style::Dimension, knee, target);
        o.arrow(target, unit(target - knee, Pt{1, 0}));
      }
      break;
    }
    case NoteKind::Balloon: {
      const Pt target = targetOf(s, note, model, lost);
      const double r = std::max(1.3 * h, 0.5 * textWidth(note.text, h) + 1);
      o.circle(Style::Dimension, at, r);
      o.text(at - Pt{0, 0.35 * h}, note.text, h, 0, Anchor::Centre);
      if (norm(target - at) > r + 1e-9) {
        const Pt dir = unit(target - at, Pt{1, 0});
        o.line(Style::Dimension, at + dir * r, target);
        o.arrow(target, dir);
      }
      break;
    }
    case NoteKind::Finish: {
      // The tick: a short leg and a long one at 60 degrees from its point on
      // the surface, a bar from the top of the long one, the finish over it.
      auto to = [&](double x, double y) { return at + turnedBy(Pt{x, y}, note.angle); };
      const double w = textWidth(note.text, h);
      o.line(Style::Dimension, to(0, 0), to(-0.58 * h, h));
      o.line(Style::Dimension, to(0, 0), to(1.27 * h, 2.2 * h));
      if (!note.text.empty()) {
        o.line(Style::Dimension, to(1.27 * h, 2.2 * h), to(1.27 * h + w + 2, 2.2 * h));
        o.text(to(1.27 * h + 1, 2.2 * h + 1), note.text, h, note.angle, Anchor::Left);
      }
      break;
    }
    case NoteKind::Datum: {
      // A filled triangle standing on the surface, a stem, and the letter in
      // a square at the end of it, upright whichever way the stem goes.
      auto to = [&](double x, double y) { return at + turnedBy(Pt{x, y}, note.angle); };
      const double tip = 0.87 * h, stem = tip + 2 * h, box = 2 * h;
      o.polygon(Style::Dimension, {to(-0.5 * h, 0), to(0.5 * h, 0), to(0, tip)});
      o.line(Style::Dimension, to(0, tip), to(0, stem));
      const Pt c = to(0, stem + 0.5 * box);
      const Pt corner[4] = {c + Pt{-box / 2, -box / 2}, c + Pt{box / 2, -box / 2}, c + Pt{box / 2, box / 2}, c + Pt{-box / 2, box / 2}};
      for (int i = 0; i < 4; ++i) o.line(Style::Dimension, corner[i], corner[(i + 1) % 4]);
      o.text(c - Pt{0, 0.35 * h}, note.text, h, 0, Anchor::Centre);
      break;
    }
    case NoteKind::Centre: {
      // The centre mark of a round edge seen square-on, or the centre line
      // (or mark) of a round face.
      const View* view = viewIn(s, note.view);
      Frame f;
      Place pl;
      std::string why;
      if (model.isNull() || !view || !frameFor(s, *view, model, f, why, 0) || !placeFor(s, *view, pl, 0)) { lost = true; break; }
      const Resolved res = model.resolve(note.at.key);
      if ((res.conf != Confidence::Exact && res.conf != Confidence::Matched) || res.shapes.empty()) { lost = true; break; }
      const double past = 3.0 / pl.s;
      std::vector<Curve> marks;
      if (res.one().ShapeType() == TopAbs_FACE) {
        centreOfFace(TopoDS::Face(res.one()), f, past, marks);
      } else if (res.one().ShapeType() == TopAbs_EDGE) {
        SeenCurve sc;
        if (seenEdge(TopoDS::Edge(res.one()), f.ax(), sc) &&
            (sc.kind == SeenCurve::Kind::Circle || sc.kind == SeenCurve::Kind::Arc)) {
          const double reach = sc.r + past;
          marks.push_back(lineOf(sc.x1 - reach, sc.y1, sc.x1 + reach, sc.y1));
          marks.push_back(lineOf(sc.x1, sc.y1 - reach, sc.x1, sc.y1 + reach));
        }
      }
      for (const Curve& c : marks) o.curve(Style::Centre, c, pl, k.thin);
      break;
    }
  }
}

void drawTable(Out& o, const Table& t) {
  const double h = t.height > 0 ? t.height : o.look.textHeight;
  // The heading, where the kind has one, then the rows; a custom table is as
  // many columns wide as its longest row.
  const std::vector<std::string> head = tableHeading(t.kind);
  const std::size_t lead = head.empty() ? 0 : 1;
  std::size_t cols = head.size();
  if (head.empty())
    for (const auto& r : t.rows) cols = std::max(cols, r.size());
  const std::size_t rows = t.rows.size() + lead;
  if (cols == 0 || rows == 0) return;
  const double pad = 0.6 * h, rowH = 2 * h;
  auto cell = [&](std::size_t row, std::size_t col) -> const std::string& {
    static const std::string none;
    if (row < lead) return head[col];
    const auto& r = t.rows[row - lead];
    return col < r.size() ? r[col] : none;
  };
  // Each column as wide as the widest thing in it.
  std::vector<double> left(cols + 1, t.x);
  for (std::size_t c = 0; c < cols; ++c) {
    double w = 2 * h;
    for (std::size_t r = 0; r < rows; ++r) w = std::max(w, textWidth(cell(r, c), h));
    left[c + 1] = left[c] + w + 2 * pad;
  }
  for (std::size_t r = 0; r <= rows; ++r)
    o.line(Style::Border, Pt{t.x, t.y - double(r) * rowH}, Pt{left[cols], t.y - double(r) * rowH});
  for (std::size_t c = 0; c <= cols; ++c)
    o.line(Style::Border, Pt{left[c], t.y}, Pt{left[c], t.y - double(rows) * rowH});
  for (std::size_t r = 0; r < rows; ++r)
    for (std::size_t c = 0; c < cols; ++c)
      o.text(Pt{left[c] + pad, t.y - double(r + 1) * rowH + 0.5 * (rowH - h)}, cell(r, c), h, 0, Anchor::Left);
}

// The border with its zone marks, and the title block in the bottom right
// corner of it.
void drawSheet(Out& o, const Drawing& d, const Sheet& s, std::size_t index) {
  const double W = s.width, H = s.height;
  const double m = std::clamp(s.margin, 0.0, 0.25 * std::min(W, H));
  const Pt corner[4] = {Pt{m, m}, Pt{W - m, m}, Pt{W - m, H - m}, Pt{m, H - m}};
  if (s.border)
    for (int i = 0; i < 4; ++i) o.line(Style::Border, corner[i], corner[(i + 1) % 4]);

  if (s.border && s.zones && m >= 5) {
    // Zones about 50 mm long: numbered along the top and the bottom,
    // lettered down the sides (no I and no O, which read as 1 and 0).
    const int nx = std::max(2, int(std::lround((W - 2 * m) / 50))), ny = std::max(2, int(std::lround((H - 2 * m) / 50)));
    const double tick = std::min(5.0, 0.5 * m), zh = std::min(3.0, 0.4 * m);
    const double dx = (W - 2 * m) / nx, dy = (H - 2 * m) / ny;
    const std::string letters = "ABCDEFGHJKLMNPQRSTUVWXYZ";
    for (int i = 0; i < nx; ++i) {
      const double x = m + dx * i;
      if (i) {
        o.line(Style::Border, Pt{x, m}, Pt{x, m - tick});
        o.line(Style::Border, Pt{x, H - m}, Pt{x, H - m + tick});
      }
      const std::string number = std::to_string(i + 1);
      o.text(Pt{x + 0.5 * dx, 0.5 * (m - zh)}, number, zh, 0, Anchor::Centre);
      o.text(Pt{x + 0.5 * dx, H - 0.5 * (m + zh)}, number, zh, 0, Anchor::Centre);
    }
    for (int j = 0; j < ny; ++j) {
      const double y = H - m - dy * j;
      if (j) {
        o.line(Style::Border, Pt{m, y}, Pt{m - tick, y});
        o.line(Style::Border, Pt{W - m, y}, Pt{W - m + tick, y});
      }
      const std::string letter(1, letters[std::size_t(j) % letters.size()]);
      o.text(Pt{0.5 * m, y - 0.5 * (dy + zh)}, letter, zh, 0, Anchor::Centre);
      o.text(Pt{W - 0.5 * m, y - 0.5 * (dy + zh)}, letter, zh, 0, Anchor::Centre);
    }
  }

  const TitleBlock& t = s.title;
  const double rowH = 8, bw = std::min(180.0, W - 2 * m), bh = 4 * rowH;
  if (!t.shown || bw < 100 || H - 2 * m < bh + 10) return;
  const double x0 = W - m - bw, y0 = m;
  o.line(Style::Border, Pt{x0, y0}, Pt{x0, y0 + bh});
  for (int r = 1; r <= 4; ++r) o.line(Style::Border, Pt{x0, y0 + rowH * r}, Pt{x0 + bw, y0 + rowH * r});
  // A field: what it is, small, in the top corner; what it says under that.
  auto field = [&](int row, double from, const std::string& name, const std::string& value) {
    const double x = x0 + bw * from, y = y0 + rowH * row;
    if (from > 0) o.line(Style::Border, Pt{x, y}, Pt{x, y + rowH});
    o.text(Pt{x + 1, y + rowH - 2.6}, name, 1.8, 0, Anchor::Left);
    o.text(Pt{x + 1.5, y + 1.2}, value, 3.5, 0, Anchor::Left);
  };
  field(3, 0, "Title", t.title);
  field(2, 0, "Part", t.part);
  field(2, 0.6, "Material", t.material);
  field(1, 0, "Drawn by", t.drawnBy);
  field(1, 0.4, "Date", t.date);
  field(1, 0.7, "Mass", t.mass);
  field(0, 0, "Scale", t.scale.empty() ? scaleText(s.scale > 0 ? s.scale : 1.0) : t.scale);
  field(0, 0.2, "Units", t.units);
  field(0, 0.35, "Sheet", std::to_string(index + 1) + " / " + std::to_string(d.sheets.size()));
  field(0, 0.6, "", "");

  // The projection symbol: a cone cut short, from the side and from its
  // small end. Third angle puts the end view on the side it is seen from
  // (the small end's side); first angle on the other.
  const double cy = y0 + 0.5 * rowH, sx = x0 + bw * 0.6;
  const double coneAt = s.firstAngle ? sx + 8 : sx + 20, roundAt = s.firstAngle ? sx + 26 : sx + 10;
  const Pt cone[4] = {Pt{coneAt, cy - 1.5}, Pt{coneAt + 8, cy - 2.6}, Pt{coneAt + 8, cy + 2.6}, Pt{coneAt, cy + 1.5}};
  for (int i = 0; i < 4; ++i) o.line(Style::Border, cone[i], cone[(i + 1) % 4]);
  o.circle(Style::Border, Pt{roundAt, cy}, 1.5);
  o.circle(Style::Border, Pt{roundAt, cy}, 2.6);
  o.line(Style::Centre, Pt{sx + 4, cy}, Pt{sx + 32, cy});
}

// --------------------------------------------------------- what is under a point

double toSegment(double x, double y, double x1, double y1, double x2, double y2) {
  const double dx = x2 - x1, dy = y2 - y1, len2 = dx * dx + dy * dy;
  const double t = len2 > 0 ? std::clamp(((x - x1) * dx + (y - y1) * dy) / len2, 0.0, 1.0) : 0.0;
  return std::hypot(x - (x1 + t * dx), y - (y1 + t * dy));
}

double toRun(const std::vector<Pt>& pts, bool closed, double x, double y) {
  double best = 1e300;
  for (std::size_t i = 0; i + 1 < pts.size(); ++i)
    best = std::min(best, toSegment(x, y, pts[i].x, pts[i].y, pts[i + 1].x, pts[i + 1].y));
  if (closed && pts.size() > 2)
    best = std::min(best, toSegment(x, y, pts.back().x, pts.back().y, pts.front().x, pts.front().y));
  if (pts.size() == 1) best = std::hypot(x - pts[0].x, y - pts[0].y);
  return best;
}

double toRound(double cx, double cy, double r, bool whole, double a0, double a1, double x, double y) {
  const double d = std::hypot(x - cx, y - cy);
  if (whole) return std::fabs(d - r);
  double sweep = turned(a1 - a0);
  if (sweep < 1e-12) sweep = kTwoPi;
  if (turned(std::atan2(y - cy, x - cx) - a0) <= sweep) return std::fabs(d - r);
  return std::min(std::hypot(x - (cx + r * std::cos(a0)), y - (cy + r * std::sin(a0))),
                  std::hypot(x - (cx + r * std::cos(a1)), y - (cy + r * std::sin(a1))));
}

double toCurve(const Curve& c, double x, double y) {
  switch (c.kind) {
    case Curve::Kind::Line:     return toSegment(x, y, c.x1, c.y1, c.x2, c.y2);
    case Curve::Kind::Arc:      return toRound(c.x1, c.y1, c.r, false, c.a0, c.a1, x, y);
    case Curve::Kind::Circle:   return toRound(c.x1, c.y1, c.r, true, 0, 0, x, y);
    case Curve::Kind::Ellipse:  return toRun(ellipsePoints(c, 72), true, x, y);
    case Curve::Kind::Polyline: return toRun(c.points, false, x, y);
  }
  return 1e300;
}

double toPrim(const Prim& p, double x, double y) {
  switch (p.kind) {
    case Prim::Kind::Line:     return toSegment(x, y, p.x1, p.y1, p.x2, p.y2);
    case Prim::Kind::Arc:      return toRound(p.x1, p.y1, p.r, false, p.a0, p.a1, x, y);
    case Prim::Kind::Circle:   return toRound(p.x1, p.y1, p.r, true, 0, 0, x, y);
    case Prim::Kind::Polyline: return toRun(p.points, false, x, y);
    case Prim::Kind::Polygon:  return toRun(p.points, true, x, y);
    case Prim::Kind::Ellipse: {
      Curve e;
      e.kind = Curve::Kind::Ellipse;
      e.x1 = p.x1; e.y1 = p.y1; e.r = p.r; e.r2 = p.r2; e.turn = p.angle;
      return toRun(ellipsePoints(e, 72), true, x, y);
    }
    case Prim::Kind::Text: {
      // The box the words fill, as near as their width can be told here.
      const Pt q = turnedBy(Pt{x - p.x1, y - p.y1}, -p.angle);
      const double w = textWidth(p.text, p.height);
      const double from = p.anchor == Anchor::Left ? 0.0 : (p.anchor == Anchor::Centre ? -0.5 * w : -w);
      const double ox = q.x < from ? from - q.x : (q.x > from + w ? q.x - from - w : 0.0);
      const double oy = q.y < 0 ? -q.y : (q.y > p.height ? q.y - p.height : 0.0);
      return std::hypot(ox, oy);
    }
  }
  return 1e300;
}

}  // namespace

// ------------------------------------------------------- putting it together

std::vector<std::string> sheetSizes() { return {"A4", "A3", "A2", "A1", "A0", "Letter", "B", "C", "D", "E"}; }

bool sheetSize(const std::string& name, double& width, double& height) {
  struct Size { const char* name; double w, h; };
  static const Size sizes[] = {
      {"A4", 297, 210},      {"A3", 420, 297},    {"A2", 594, 420},    {"A1", 841, 594},     {"A0", 1189, 841},
      {"Letter", 279.4, 215.9}, {"B", 431.8, 279.4}, {"C", 558.8, 431.8}, {"D", 863.6, 558.8}, {"E", 1117.6, 863.6},
  };
  for (const Size& s : sizes)
    if (name == s.name) { width = s.w; height = s.h; return true; }
  return false;
}

std::size_t addSheet(Drawing& d, const std::string& size, bool landscape, double customWidth, double customHeight) {
  Sheet s;
  double w = 420, h = 297;
  if (sheetSize(size, w, h)) {
    s.size = size;
  } else {
    s.size = "Custom";
    w = std::max(customWidth, customHeight);
    h = std::min(customWidth, customHeight);
    if (!(h >= 10) || !(w <= 5000)) { w = 420; h = 297; }
  }
  s.landscape = landscape;
  s.width = landscape ? w : h;
  s.height = landscape ? h : w;
  d.sheets.push_back(std::move(s));
  return d.sheets.size() - 1;
}

bool removeSheet(Drawing& d, std::size_t sheet) {
  if (sheet >= d.sheets.size()) return false;
  d.sheets.erase(d.sheets.begin() + std::ptrdiff_t(sheet));
  return true;
}

bool moveSheet(Drawing& d, std::size_t from, std::size_t to) {
  if (from >= d.sheets.size() || to >= d.sheets.size()) return false;
  // The sheets between the two places each move one along to make room.
  if (from < to) std::rotate(d.sheets.begin() + std::ptrdiff_t(from), d.sheets.begin() + std::ptrdiff_t(from) + 1,
                             d.sheets.begin() + std::ptrdiff_t(to) + 1);
  else std::rotate(d.sheets.begin() + std::ptrdiff_t(to), d.sheets.begin() + std::ptrdiff_t(from),
                   d.sheets.begin() + std::ptrdiff_t(from) + 1);
  return true;
}

std::size_t copySheet(Drawing& d, std::size_t sheet) {
  if (sheet >= d.sheets.size()) return d.sheets.size();
  Sheet copy = d.sheets[sheet];
  // Ids are the drawing's, not the sheet's: everything on the copy gets a
  // new one, and what pointed at a view by its id is pointed at the copy of
  // that view.
  std::vector<std::pair<int, int>> renamed;
  for (View& v : copy.views) {
    renamed.emplace_back(v.id, d.nextId);
    v.id = d.nextId++;
  }
  auto now = [&](int was) {
    for (const auto& r : renamed)
      if (r.first == was) return r.second;
    return 0;
  };
  for (View& v : copy.views) v.parent = v.kind == ViewKind::Base ? 0 : now(v.parent);
  for (Dimension& q : copy.dims) { q.id = d.nextId++; q.view = now(q.view); }
  for (Note& q : copy.notes) { q.id = d.nextId++; q.view = now(q.view); }
  for (Table& q : copy.tables) q.id = d.nextId++;
  d.sheets.insert(d.sheets.begin() + std::ptrdiff_t(sheet) + 1, std::move(copy));
  return sheet + 1;
}

namespace {

int putView(Drawing& d, std::size_t sheet, View v) {
  if (sheet >= d.sheets.size()) return 0;
  if (v.kind != ViewKind::Base && !viewIn(d.sheets[sheet], v.parent)) return 0;
  v.id = d.nextId++;
  d.sheets[sheet].views.push_back(std::move(v));
  return d.sheets[sheet].views.back().id;
}

// The first letter no section or detail of the drawing has taken.
std::string freeLetter(const Drawing& d) {
  const std::string letters = "ABCDEFGHJKLMNPQRSTUVWXYZ";
  for (char c : letters) {
    bool taken = false;
    for (const Sheet& s : d.sheets)
      for (const View& v : s.views) taken = taken || v.letter == std::string(1, c);
    if (!taken) return std::string(1, c);
  }
  return "A";
}

}  // namespace

int addBaseView(Drawing& d, std::size_t sheet, Facing facing, double x, double y) {
  View v;
  v.kind = ViewKind::Base;
  v.facing = facing;
  v.x = x;
  v.y = y;
  // Hidden lines crowd a picture view more than they tell.
  if (isIso(facing)) v.hidden = false;
  return putView(d, sheet, v);
}

int addCustomView(Drawing& d, std::size_t sheet, double dx, double dy, double dz, double ux, double uy, double uz,
                  double x, double y) {
  View v;
  v.kind = ViewKind::Base;
  v.facing = Facing::Custom;
  v.dx = dx; v.dy = dy; v.dz = dz;
  v.ux = ux; v.uy = uy; v.uz = uz;
  v.x = x;
  v.y = y;
  return putView(d, sheet, v);
}

int addProjectedView(Drawing& d, std::size_t sheet, int parent, Side side, double distance) {
  if (sheet >= d.sheets.size()) return 0;
  const View* p = viewIn(d.sheets[sheet], parent);
  if (!p) return 0;
  View v;
  v.kind = ViewKind::Projected;
  v.parent = parent;
  v.side = side;
  v.hidden = p->hidden;
  v.x = p->x + (side == Side::Right ? distance : side == Side::Left ? -distance : 0.0);
  v.y = p->y + (side == Side::Top ? distance : side == Side::Bottom ? -distance : 0.0);
  return putView(d, sheet, v);
}

int addSectionView(Drawing& d, std::size_t sheet, int parent, double ax, double ay, double bx, double by,
                   double x, double y) {
  View v;
  v.kind = ViewKind::Section;
  v.parent = parent;
  v.ax = ax; v.ay = ay; v.bx = bx; v.by = by;
  v.x = x;
  v.y = y;
  v.hidden = false;                       // a section shows what the cut shows
  v.letter = freeLetter(d);
  return putView(d, sheet, v);
}

int addDetailView(Drawing& d, std::size_t sheet, int parent, double cx, double cy, double radius,
                  double x, double y, double scale) {
  if (sheet >= d.sheets.size()) return 0;
  const View* p = viewIn(d.sheets[sheet], parent);
  if (!p) return 0;
  View v;
  v.kind = ViewKind::Detail;
  v.parent = parent;
  v.cx = cx; v.cy = cy; v.cr = radius;
  v.x = x;
  v.y = y;
  v.scale = scale > 0 ? scale : 2 * scaleFor(d.sheets[sheet], *p, 0);
  v.hidden = p->hidden;
  v.smooth = p->smooth;
  v.letter = freeLetter(d);
  return putView(d, sheet, v);
}

int addAuxiliaryView(Drawing& d, std::size_t sheet, int parent, const ElementKey& edge, double x, double y) {
  View v;
  v.kind = ViewKind::Auxiliary;
  v.parent = parent;
  v.edge = edge;
  v.x = x;
  v.y = y;
  return putView(d, sheet, v);
}

int addDimension(Drawing& d, std::size_t sheet, const Dimension& dim) {
  if (sheet >= d.sheets.size()) return 0;
  d.sheets[sheet].dims.push_back(dim);
  return d.sheets[sheet].dims.back().id = d.nextId++;
}

int addNote(Drawing& d, std::size_t sheet, const Note& note) {
  if (sheet >= d.sheets.size()) return 0;
  d.sheets[sheet].notes.push_back(note);
  return d.sheets[sheet].notes.back().id = d.nextId++;
}

int addTable(Drawing& d, std::size_t sheet, const Table& table) {
  if (sheet >= d.sheets.size()) return 0;
  d.sheets[sheet].tables.push_back(table);
  return d.sheets[sheet].tables.back().id = d.nextId++;
}

View* findView(Sheet& s, int id) {
  for (View& v : s.views)
    if (v.id == id) return &v;
  return nullptr;
}
const View* findView(const Sheet& s, int id) { return viewIn(s, id); }
Dimension* findDimension(Sheet& s, int id) {
  for (Dimension& q : s.dims)
    if (q.id == id) return &q;
  return nullptr;
}
const Dimension* findDimension(const Sheet& s, int id) {
  for (const Dimension& q : s.dims)
    if (q.id == id) return &q;
  return nullptr;
}
Note* findNote(Sheet& s, int id) {
  for (Note& q : s.notes)
    if (q.id == id) return &q;
  return nullptr;
}
Table* findTable(Sheet& s, int id) {
  for (Table& q : s.tables)
    if (q.id == id) return &q;
  return nullptr;
}

bool removeView(Sheet& s, int id) {
  if (!viewIn(s, id)) return false;
  // It, and every view taken from it, and from those.
  std::vector<int> gone{id};
  for (bool more = true; more;) {
    more = false;
    for (const View& v : s.views) {
      if (v.kind == ViewKind::Base) continue;
      const bool in = std::find(gone.begin(), gone.end(), v.id) != gone.end();
      if (!in && std::find(gone.begin(), gone.end(), v.parent) != gone.end()) { gone.push_back(v.id); more = true; }
    }
  }
  auto isGone = [&](int view) { return std::find(gone.begin(), gone.end(), view) != gone.end(); };
  s.views.erase(std::remove_if(s.views.begin(), s.views.end(), [&](const View& v) { return isGone(v.id); }), s.views.end());
  s.dims.erase(std::remove_if(s.dims.begin(), s.dims.end(), [&](const Dimension& q) { return isGone(q.view); }), s.dims.end());
  s.notes.erase(std::remove_if(s.notes.begin(), s.notes.end(),
                               [&](const Note& q) { return (q.tied || q.kind == NoteKind::Centre) && isGone(q.view); }),
                s.notes.end());
  return true;
}

bool removeDimension(Sheet& s, int id) {
  const auto at = std::find_if(s.dims.begin(), s.dims.end(), [&](const Dimension& q) { return q.id == id; });
  if (at == s.dims.end()) return false;
  s.dims.erase(at);
  return true;
}

bool removeNote(Sheet& s, int id) {
  const auto at = std::find_if(s.notes.begin(), s.notes.end(), [&](const Note& q) { return q.id == id; });
  if (at == s.notes.end()) return false;
  s.notes.erase(at);
  return true;
}

bool removeTable(Sheet& s, int id) {
  const auto at = std::find_if(s.tables.begin(), s.tables.end(), [&](const Table& q) { return q.id == id; });
  if (at == s.tables.end()) return false;
  s.tables.erase(at);
  return true;
}

double scaleOf(const Sheet& s, const View& v) { return scaleFor(s, v, 0); }

std::string scaleText(double scale) {
  if (!(scale > 0) || !std::isfinite(scale)) return "1:1";
  auto plain = [](double v) {
    std::string t = fixedText(v, 3);
    if (t.find('.') != std::string::npos) {
      while (t.back() == '0') t.pop_back();
      if (t.back() == '.') t.pop_back();
    }
    return t;
  };
  return scale >= 1 ? plain(scale) + ":1" : "1:" + plain(1 / scale);
}

bool scaleFromText(const std::string& text, double& scale) {
  // One number, or two with a ':' or a '/' between them; blanks anywhere
  // round them, and nothing else.
  std::size_t at = 0;
  auto blanks = [&] { while (at < text.size() && (text[at] == ' ' || text[at] == '\t')) ++at; };
  auto number = [&](double& v) {
    blanks();
    const std::size_t took = readNumber(text, at, v);
    at += took;
    blanks();
    return took > 0 && std::isfinite(v) && v > 0;
  };
  double a = 0, b = 1;
  if (!number(a)) return false;
  if (at < text.size() && (text[at] == ':' || text[at] == '/')) {
    ++at;
    if (!number(b)) return false;
  }
  if (at != text.size()) return false;
  const double made = a / b;
  if (!std::isfinite(made) || !(made > 0)) return false;
  scale = made;
  return true;
}

std::vector<std::string> tableHeading(TableKind kind) {
  switch (kind) {
    case TableKind::Parts:     return {"No", "Name", "Material", "Qty", "Mass"};
    case TableKind::Revisions: return {"Rev", "Change", "Date", "By"};
    case TableKind::Custom:    break;
  }
  return {};
}

double textWidth(const std::string& text, double height) {
  // Letters, not bytes: a diameter sign is one of the first and two of the second.
  std::size_t letters = 0;
  for (unsigned char c : text)
    if ((c & 0xC0) != 0x80) ++letters;
  return 0.62 * height * double(letters);
}

Pen penFor(const Look& look, Style style) {
  Pen p;
  p.width = look.thin;
  switch (style) {
    case Style::Visible:   p.width = look.thick; break;
    case Style::Border:    p.width = look.thick; break;
    case Style::Hidden:    p.dash = {3, 1.5}; break;
    case Style::Centre:    p.dash = {8, 1.5, 1.5, 1.5}; break;
    case Style::Hatch:     p.width = 0.7 * look.thin; break;
    case Style::Dimension: break;
    case Style::Text:      break;
  }
  if (look.dashScale > 0 && std::isfinite(look.dashScale))
    for (double& dash : p.dash) dash *= look.dashScale;
  return p;
}

// ------------------------------------------------------------- working it out

bool viewFrame(const Sheet& s, const View& v, const Body& model, gp_Ax3& frame, std::string* why) {
  try {
    Frame f;
    std::string reason;
    if (!frameFor(s, v, model, f, reason, 0)) {
      if (why) *why = reason;
      return false;
    }
    frame = f.ax();
    return true;
  } catch (const Standard_Failure&) {
    if (why) *why = "Could not work out the view";
    return false;
  }
}

Projection projectView(const Drawing& d, const Sheet& s, const View& v, const Body& model) {
  return projectWith(d, s, v, model, nullptr, 0);
}

std::vector<Projection> projectSheet(const Drawing& d, std::size_t sheet, const Body& model) {
  std::vector<Projection> out;
  if (sheet >= d.sheets.size()) return out;
  const Sheet& s = d.sheets[sheet];
  out.reserve(s.views.size());
  for (const View& v : s.views) {
    // A detail is cut out of its parent's lines, which are here already
    // when the parent came first on the sheet.
    Projection p = projectWith(d, s, v, model, &out, 0);
    out.push_back(std::move(p));
  }
  return out;
}

Measured measure(const Drawing& d, const Sheet& s, const Dimension& dim, const Body& model) {
  try {
    return solve(d, s, dim, model).m;
  } catch (const Standard_Failure&) {
    Measured m;
    m.dim = dim.id;
    m.why = "Could not measure";
    return m;
  }
}

DisplayList compose(const Drawing& d, std::size_t sheet, const Body& model, const std::vector<Projection>& views) {
  DisplayList list;
  if (sheet >= d.sheets.size()) return list;
  const Sheet& s = d.sheets[sheet];
  const Look& look = d.look;
  const double h = look.textHeight;
  list.width = s.width;
  list.height = s.height;

  Out border{list.prims, look, Owner{Owner::Kind::Sheet, 0}};
  drawSheet(border, d, s, sheet);

  for (const View& v : s.views) {
    Out o{list.prims, look, Owner{Owner::Kind::View, v.id}};
    ViewPlace vp;
    vp.view = v.id;
    const Projection* p = nullptr;
    for (const Projection& q : views)
      if (q.view == v.id) p = &q;
    Place pl;
    const bool placed = placeFor(s, v, pl, 0);
    vp.x = pl.x; vp.y = pl.y; vp.scale = pl.s; vp.ax = pl.au; vp.ay = pl.av;
    vp.x0 = vp.x1 = pl.x;
    vp.y0 = vp.y1 = pl.y;
    if (!p || !p->ok || !placed) {
      // Said where the view would have been, so that it is not just missing.
      o.text(Pt{pl.x, pl.y}, p && !p->error.empty() ? p->error : std::string("Not worked out"), h, 0, Anchor::Centre);
      list.views.push_back(vp);
      continue;
    }
    vp.ok = true;
    const Pt lo = onSheet(pl, p->x0, p->y0), hi = onSheet(pl, p->x1, p->y1);
    vp.x0 = lo.x; vp.y0 = lo.y; vp.x1 = hi.x; vp.y1 = hi.y;

    // Painted from the back: hatching, hidden lines, then what is seen.
    for (const Curve& c : p->hatch) o.curve(Style::Hatch, c, pl, penFor(look, Style::Hatch).width);
    for (int pass = 0; pass < 2; ++pass)
      for (const ViewLine& l : p->lines) {
        if (l.hidden != (pass == 0)) continue;
        if ((l.hidden && !v.hidden) || (l.type == LineType::Smooth && !v.smooth)) continue;
        o.curve(l.hidden ? Style::Hidden : Style::Visible, l.curve, pl,
                l.hidden || l.type == LineType::Smooth ? look.thin : look.thick);
      }
    for (const Curve& c : p->centres) o.curve(Style::Centre, c, pl, look.thin);

    std::string label = v.label;
    const std::string letter = v.letter.empty() ? std::string("A") : v.letter;
    if (v.kind == ViewKind::Detail) {
      o.circle(Style::Dimension, Pt{pl.x, pl.y}, v.cr * pl.s);
      if (label.empty()) label = letter + " (" + scaleText(pl.s) + ")";
    } else if (v.kind == ViewKind::Section && label.empty()) {
      label = letter + "-" + letter;
      // Its scale too, when it is not the sheet's.
      if (std::fabs(pl.s - (s.scale > 0 ? s.scale : 1.0)) > 1e-9) label += " (" + scaleText(pl.s) + ")";
    }
    o.text(Pt{0.5 * (vp.x0 + vp.x1), vp.y0 - 2.5 * h}, label, h, 0, Anchor::Centre);
    list.views.push_back(vp);
  }

  // What a view leaves in the one it was taken from: a section its cutting
  // line, with arrows the way it looks and its letter at each end; a detail
  // its circle and letter.
  for (const View& v : s.views) {
    if (v.kind != ViewKind::Section && v.kind != ViewKind::Detail) continue;
    const View* parent = viewIn(s, v.parent);
    Place pp;
    if (!parent || !placeFor(s, *parent, pp, 0)) continue;
    Out o{list.prims, look, Owner{Owner::Kind::View, v.id}};
    const std::string letter = v.letter.empty() ? std::string("A") : v.letter;
    if (v.kind == ViewKind::Detail) {
      const Pt c = onSheet(pp, v.cx, v.cy);
      const double r = v.cr * pp.s;
      o.circle(Style::Dimension, c, r);
      o.text(c + Pt{std::sqrt(0.5), std::sqrt(0.5)} * (r + h) - Pt{0, 0.35 * h}, letter, h, 0, Anchor::Centre);
      continue;
    }
    const Pt a = onSheet(pp, v.ax, v.ay), b = onSheet(pp, v.bx, v.by);
    if (norm(b - a) < 1e-9) continue;
    const Pt dir = unit(b - a, Pt{1, 0});
    const Pt looks = v.flip ? Pt{-dir.y, dir.x} : Pt{dir.y, -dir.x};
    const double leg = look.arrow + 5;
    o.line(Style::Centre, a, b);
    for (int end = 0; end < 2; ++end) {
      const Pt at = end ? b : a, outward = end ? dir : dir * -1;
      o.line(Style::Visible, at, at - outward * std::min(6.0, 0.25 * norm(b - a)));
      o.line(Style::Dimension, at, at + looks * leg);
      o.arrow(at + looks * leg, looks);
      o.text(at + looks * (0.5 * leg) + outward * (1.2 * h) - Pt{0, 0.35 * h}, letter, h, 0, Anchor::Centre);
    }
  }

  for (const Dimension& dim : s.dims) {
    Measured m;
    m.dim = dim.id;
    try {
      const Solved sv = solve(d, s, dim, model);
      m = sv.m;
      if (m.ok) {
        Out o{list.prims, look, Owner{Owner::Kind::Dimension, dim.id}};
        drawDimension(o, dim, sv);
      }
    } catch (const Standard_Failure&) {
      m.ok = false;
      m.why = "Could not measure";
    }
    list.dims.push_back(std::move(m));
  }

  for (const Note& note : s.notes) {
    bool lost = false;
    try {
      Out o{list.prims, look, Owner{Owner::Kind::Note, note.id}};
      drawNote(o, s, note, model, lost);
    } catch (const Standard_Failure&) {
      lost = true;
    }
    if (lost) list.lostNotes.push_back(note.id);
  }

  for (const Table& t : s.tables) {
    Out o{list.prims, look, Owner{Owner::Kind::Table, t.id}};
    drawTable(o, t);
  }
  return list;
}

DisplayList render(const Drawing& d, std::size_t sheet, const Body& model) {
  return compose(d, sheet, model, projectSheet(d, sheet, model));
}

Pt toView(const ViewPlace& place, double x, double y) {
  const double s = place.scale > 0 ? place.scale : 1.0;
  return {(x - place.x) / s + place.ax, (y - place.y) / s + place.ay};
}

Pt toSheet(const ViewPlace& place, double u, double v) {
  return {place.x + place.scale * (u - place.ax), place.y + place.scale * (v - place.ay)};
}

Owner pick(const DisplayList& list, double x, double y, double tol) {
  // What is written on the sheet before the views it is written over.
  for (int pass = 0; pass < 2; ++pass) {
    Owner best;
    double nearest = tol;
    bool found = false;
    for (const Prim& p : list.prims) {
      if (p.owner.kind == Owner::Kind::Sheet || (p.owner.kind == Owner::Kind::View) != (pass == 1)) continue;
      const double dist = toPrim(p, x, y);
      if (dist <= nearest) { nearest = dist; best = p.owner; found = true; }
    }
    if (found) return best;
  }
  // Inside a view's box: the smallest such, a detail lying over its parent.
  Owner best;
  double least = 1e300;
  for (const ViewPlace& v : list.views) {
    if (x < v.x0 - tol || x > v.x1 + tol || y < v.y0 - tol || y > v.y1 + tol) continue;
    const double area = (v.x1 - v.x0) * (v.y1 - v.y0);
    if (area < least) { least = area; best = Owner{Owner::Kind::View, v.view}; }
  }
  return best;
}

bool pickElement(const Projection& view, const ViewPlace& place, double x, double y, double tol, ElementKey& key) {
  if (!view.ok || !(place.scale > 0)) return false;
  const Pt q = toView(place, x, y);
  const double reach = tol / place.scale;
  // The nearest; and of several as near as each other -- which, lying on one
  // another in the view, they are to a hair -- the one nearest the eye, not
  // whichever the kernel happened to list first.
  bool found = false;
  double nearest = reach, depth = 0;
  auto nearer = [&](double dist, double itsDepth) {
    if (dist > reach) return false;
    if (found && dist > nearest + 1e-7) return false;
    if (found && dist > nearest - 1e-7 && itsDepth <= depth) return false;
    nearest = std::min(dist, found ? nearest : dist);
    depth = itsDepth;
    found = true;
    return true;
  };
  for (const NamedPoint& p : view.points)
    if (nearer(std::hypot(p.x - q.x, p.y - q.y), p.depth)) key = p.key;
  if (found) return true;
  for (const NamedEdge& e : view.edges)
    if (nearer(toCurve(e.curve, q.x, q.y), e.depth)) key = e.key;
  return found;
}

bool placeDimension(const Drawing& d, const Sheet& s, Dimension& dim, const Body& model, double x, double y) {
  try {
    const Solved sv = solve(d, s, dim, model);
    if (!sv.m.ok) return false;
    const Pt at{x, y};
    switch (dim.kind) {
      case DimKind::Linear: {
        dim.offset = dot(at - sv.pts[0], sv.n);
        // Along the line, measured the way its text reads, from its middle.
        const double th = readable(std::atan2(sv.e.y, sv.e.x));
        dim.along = dot(at - (sv.pts[0] + sv.pts[1]) * 0.5, Pt{std::cos(th), std::sin(th)});
        break;
      }
      case DimKind::Baseline:
      case DimKind::Chain:
      case DimKind::Ordinate:
        dim.offset = dot(at - sv.pts[0], sv.n);
        break;
      case DimKind::Radius:
      case DimKind::Diameter: {
        // The text is drawn with its middle half its own width beyond the
        // offset (outside the circle) or short of it (inside): taken off
        // here, so that the middle of the text lands where it was put.
        dim.along = std::atan2(y - sv.pts[0].y, x - sv.pts[0].x);
        const double out = norm(at - sv.pts[0]) - sv.radius;
        const double half = 0.5 * textWidth(sv.m.text, d.look.textHeight);
        dim.offset = out >= half ? out - half : (out <= -half ? out + half : 0.0);
        break;
      }
      case DimKind::Angle:
        dim.offset = std::max(norm(at - sv.pts[0]), 2.0);
        break;
    }
    return true;
  } catch (const Standard_Failure&) {
    return false;
  }
}

}  // namespace fc::draw
