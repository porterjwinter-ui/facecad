// From picks on the model to what a strategy machines: chains of edges, the
// outlines of faces, pockets, holes, the model's shadow, boundaries.
// Everything comes out in the setup's coordinates.

#include "Cam.hpp"
#include "CamText.hpp"
#include "Features.hpp"

#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepTools.hxx>
#include <BRepTools_WireExplorer.hxx>
#include <BRep_Tool.hxx>
#include <GCPnts_TangentialDeflection.hxx>
#include <Geom2d_Curve.hxx>
#include <Standard_Failure.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_IndexedDataMapOfShapeListOfShape.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopTools_ListOfShape.hxx>   // the list and its iterator (OCCT 8 dropped the iterator's own header)
#include <TopoDS.hxx>
#include <gp_Circ.hxx>
#include <gp_Cone.hxx>
#include <gp_Cylinder.hxx>
#include <gp_Pnt2d.hxx>
#include <gp_Vec.hxx>
#include <gp_Vec2d.hxx>

#include <algorithm>
#include <cmath>

namespace fc::cam {
namespace {

const double kPi = 3.14159265358979323846;
const double kTwoPi = 2 * kPi;
const double kJoin = 1e-6;           // lengths: ends this close are the same end

using EdgeFaces = TopTools_IndexedDataMapOfShapeListOfShape;

Span lineOf(const gp_Pnt& a, const gp_Pnt& b) {
  Span s;
  s.from = a; s.to = b;
  return s;
}

std::vector<Span> backward(const std::vector<Span>& spans) {
  Contour c;
  c.spans = spans;
  return reversed(c).spans;
}

// An edge as spans: a straight edge a line, a circle square to the tool
// axis an arc, anything else lines within tolerance of it. `forward`: the way
// the edge's own curve runs; otherwise against it.
void edgeSpans(const TopoDS_Edge& e, const gp_Trsf& toSetup, double tol, bool forward, std::vector<Span>& out) {
  const BRepAdaptor_Curve c(e);
  const double f = c.FirstParameter(), l = c.LastParameter();
  const gp_Pnt a = c.Value(f).Transformed(toSetup), b = c.Value(l).Transformed(toSetup);
  std::vector<Span> mine;
  bool done = false;
  if (c.GetType() == GeomAbs_Line) {
    mine.push_back(lineOf(a, b));
    done = true;
  } else if (c.GetType() == GeomAbs_Circle) {
    const gp_Circ circle = c.Circle();
    const gp_Vec axis = gp_Vec(circle.Axis().Direction()).Transformed(toSetup);
    if (std::fabs(axis.Z()) > 1 - 1e-9) {
      const gp_Pnt centre = circle.Location().Transformed(toSetup);
      Span s;
      s.from = a;
      // A whole circle ends exactly where it starts: that is how a span says
      // "all the way round".
      s.to = std::fabs(l - f - kTwoPi) < 1e-9 ? a : b;
      s.arc = true;
      s.cx = centre.X(); s.cy = centre.Y();
      // A circle runs counter-clockwise about its own axis; seen from +Z it
      // does so when that axis points up.
      s.ccw = axis.Z() > 0;
      mine.push_back(s);
      done = true;
    }
  }
  if (!done) {
    const GCPnts_TangentialDeflection pts(c, f, l, 0.2, std::max(tol, 1e-6));
    gp_Pnt last = a;
    for (int i = 2; i <= pts.NbPoints(); ++i) {
      const gp_Pnt p = i == pts.NbPoints() ? b : pts.Value(i).Transformed(toSetup);
      if (last.Distance(p) > 1e-9) mine.push_back(lineOf(last, p));
      last = p;
    }
    if (mine.empty() && a.Distance(b) > 1e-9) mine.push_back(lineOf(a, b));
  }
  if (!forward) mine = backward(mine);
  out.insert(out.end(), mine.begin(), mine.end());
}

// Spans that run on from one another, and when they were picked.
struct Piece {
  std::vector<Span> spans;
  int order = 0;
};

// Pieces joined end to end into contours. A contour starts with the earliest
// of its pieces and runs the way that piece does.
bool chainPieces(std::vector<Piece> pieces, std::vector<Contour>& out, std::string* why) {
  std::stable_sort(pieces.begin(), pieces.end(), [](const Piece& a, const Piece& b) { return a.order < b.order; });
  std::vector<char> used(pieces.size(), 0);
  // The one unused piece with an end at a point; -1 for none, -2 for several.
  auto nextAt = [&](const gp_Pnt& at, bool& byItsEnd) {
    int found = -1;
    for (std::size_t i = 0; i < pieces.size(); ++i) {
      if (used[i]) continue;
      const bool start = pieces[i].spans.front().from.Distance(at) < kJoin, end = pieces[i].spans.back().to.Distance(at) < kJoin;
      if (!start && !end) continue;
      if (found != -1) return -2;
      found = int(i);
      byItsEnd = !start;
    }
    return found;
  };
  for (std::size_t i = 0; i < pieces.size(); ++i) {
    if (used[i] || pieces[i].spans.empty()) continue;
    used[i] = 1;
    Contour c;
    c.spans = pieces[i].spans;
    auto closedNow = [&]() { return c.spans.front().from.Distance(c.spans.back().to) < kJoin; };
    c.closed = closedNow();
    while (!c.closed) {
      bool byEnd = false;
      const int n = nextAt(c.spans.back().to, byEnd);
      if (n == -2) return refuse(why, "Edges branch");
      if (n < 0) break;
      used[std::size_t(n)] = 1;
      const std::vector<Span> add = byEnd ? backward(pieces[std::size_t(n)].spans) : pieces[std::size_t(n)].spans;
      c.spans.insert(c.spans.end(), add.begin(), add.end());
      c.closed = closedNow();
    }
    while (!c.closed) {
      bool byEnd = false;
      const int n = nextAt(c.spans.front().from, byEnd);
      if (n == -2) return refuse(why, "Edges branch");
      if (n < 0) break;
      used[std::size_t(n)] = 1;
      const std::vector<Span> add = byEnd ? pieces[std::size_t(n)].spans : backward(pieces[std::size_t(n)].spans);
      c.spans.insert(c.spans.begin(), add.begin(), add.end());
      c.closed = closedNow();
    }
    out.push_back(c);
  }
  return true;
}

// Which way a face looks, out of the part, in setup coordinates.
gp_Vec outwardOf(const TopoDS_Face& f, const gp_Trsf& toSetup) {
  const BRepAdaptor_Surface sf(f);
  const double u0 = sf.FirstUParameter(), u1 = sf.LastUParameter(), v0 = sf.FirstVParameter(), v1 = sf.LastVParameter();
  // The middle of the face's patch of surface; elsewhere if the surface
  // comes to a point there.
  for (double at : {0.5, 0.31, 0.73}) {
    gp_Pnt p;
    gp_Vec du, dv;
    sf.D1(u0 + (u1 - u0) * at, v0 + (v1 - v0) * at, p, du, dv);
    gp_Vec n = du.Crossed(dv);
    if (n.Magnitude() < 1e-12) continue;
    n.Normalize();
    if (f.Orientation() == TopAbs_REVERSED) n.Reverse();
    return n.Transformed(toSetup);
  }
  return gp_Vec(0, 0, 0);
}

// Twice-signed area of a loop as a vector: which way round it runs, seen
// from any side.
gp_Vec areaVector(const Contour& c, double tol) {
  const std::vector<gp_Pnt> pts = flatten(c, std::max(tol, 1e-4));
  gp_Vec sum(0, 0, 0);
  if (pts.size() < 3) return sum;
  for (std::size_t i = 1; i + 1 < pts.size(); ++i) sum += gp_Vec(pts[0], pts[i]).Crossed(gp_Vec(pts[0], pts[i + 1]));
  return sum;
}

struct Loop {
  Contour contour;
  std::vector<TopoDS_Edge> edges;    // the edge each span came from
  bool outer = false;
};

// The loops of a face, the outer one first: counter-clockwise seen from
// outside the part, the inner ones clockwise.
std::vector<Loop> loopsOf(const TopoDS_Face& face, const gp_Trsf& toSetup, double tol) {
  std::vector<Loop> loops;
  const TopoDS_Wire outerWire = BRepTools::OuterWire(face);
  const gp_Vec outward = outwardOf(face, toSetup);
  for (TopExp_Explorer w(face, TopAbs_WIRE); w.More(); w.Next()) {
    const TopoDS_Wire wire = TopoDS::Wire(w.Current());
    Loop loop;
    loop.outer = wire.IsSame(outerWire);
    // The edges in the order they join. Which way each is walked is settled
    // by what it has to join, not by the way round the kernel says it is
    // used: its ends are facts, and they are enough.
    std::vector<std::vector<Span>> runs;
    std::vector<TopoDS_Edge> runEdges;
    for (BRepTools_WireExplorer x(wire, face); x.More(); x.Next()) {
      const TopoDS_Edge& e = x.Current();
      if (BRep_Tool::Degenerated(e)) continue;
      std::vector<Span> spans;
      edgeSpans(e, toSetup, tol, x.Orientation() == TopAbs_FORWARD, spans);
      if (spans.empty()) continue;
      runs.push_back(spans);
      runEdges.push_back(e);
    }
    for (std::size_t k = 0; k < runs.size(); ++k) {
      if (k == 0) {
        if (runs.size() < 2) continue;
        const gp_Pnt end = runs[0].back().to;
        if (end.Distance(runs[1].front().from) > kJoin && end.Distance(runs[1].back().to) > kJoin) runs[0] = backward(runs[0]);
      } else if (runs[k - 1].back().to.Distance(runs[k].front().from) > kJoin) {
        runs[k] = backward(runs[k]);
      }
    }
    for (std::size_t k = 0; k < runs.size(); ++k)
      for (const Span& s : runs[k]) { loop.contour.spans.push_back(s); loop.edges.push_back(runEdges[k]); }
    if (loop.contour.spans.empty()) continue;
    loop.contour.closed = true;
    // Turned by what it is, not by how the kernel happens to hold it: the
    // way round a loop runs is read off its own area.
    const bool counter = areaVector(loop.contour, tol).Dot(outward) > 0;
    if (counter != loop.outer) {
      loop.contour = reversed(loop.contour);
      std::reverse(loop.edges.begin(), loop.edges.end());
    }
    loops.push_back(loop);
  }
  // The outer first, the inner ones by where they start: the order the
  // kernel lists wires in is not one to rely on.
  std::stable_sort(loops.begin(), loops.end(), [](const Loop& a, const Loop& b) {
    if (a.outer != b.outer) return a.outer;
    const gp_Pnt p = a.contour.spans.front().from, q = b.contour.spans.front().from;
    if (std::fabs(p.X() - q.X()) > kJoin) return p.X() < q.X();
    if (std::fabs(p.Y() - q.Y()) > kJoin) return p.Y() < q.Y();
    return p.Z() < q.Z() - kJoin;
  });
  return loops;
}

// A point of the face on the other side of an edge, a little way in from the
// middle of the edge. Where the neighbour goes from the edge -- up, down,
// in toward an axis, out from it -- is read off this, which holds for a wall
// that leaves the edge at any angle, and for one that leaves it tangent.
bool stepInto(const TopoDS_Edge& e, const TopoDS_Face& neighbour, gp_Pnt& out) {
  // Taken forward, a face lies to the left of each of its edges in its own
  // surface's coordinates (to the right of an edge it uses reversed).
  const TopoDS_Face face = TopoDS::Face(neighbour.Oriented(TopAbs_FORWARD));
  TopAbs_Orientation way = TopAbs_FORWARD;
  int times = 0;
  for (TopExp_Explorer x(face, TopAbs_EDGE); x.More(); x.Next())
    if (x.Current().IsSame(e)) { way = x.Current().Orientation(); ++times; }
  if (times != 1) return false;        // a seam, used both ways round: it has no one side
  double f = 0, l = 0;
  const Handle(Geom2d_Curve) onSurface = BRep_Tool::CurveOnSurface(TopoDS::Edge(e.Oriented(way)), face, f, l);
  if (onSurface.IsNull()) return false;
  gp_Pnt2d uv;
  gp_Vec2d along;
  onSurface->D1((f + l) / 2, uv, along);
  if (along.Magnitude() < 1e-12) return false;
  gp_Vec2d in(-along.Y(), along.X());
  if (way == TopAbs_REVERSED) in.Reverse();
  in.Normalize();
  double u0 = 0, u1 = 0, v0 = 0, v1 = 0;
  BRepTools::UVBounds(face, u0, u1, v0, v1);
  const double step = 1e-3 * std::max(u1 - u0, v1 - v0);
  if (!(step > 0)) return false;
  const BRepAdaptor_Surface sf(face);
  out = sf.Value(uv.X() + in.X() * step, uv.Y() + in.Y() * step);
  return true;
}

bool sameFace(const std::vector<TopoDS_Face>& list, const TopoDS_Shape& f) {
  for (const TopoDS_Face& have : list) if (have.IsSame(f)) return true;
  return false;
}

// ---------------------------------------------------------------- pockets

struct FoundPocket {
  Pocket pocket;
  TopoDS_Face floor;
};

// Every flat face that looks up the tool axis and has a wall rising from at
// least one edge of its outline.
void pocketFloors(const Model& m, const SetupGeometry& g, double tol, std::vector<FoundPocket>& out) {
  EdgeFaces neighbours;
  TopExp::MapShapesAndAncestors(g.model, TopAbs_EDGE, TopAbs_FACE, neighbours);
  TopTools_IndexedMapOfShape found;
  TopExp::MapShapes(g.model, TopAbs_FACE, found);
  std::vector<TopoDS_Shape> faces;
  for (int i = 1; i <= found.Extent(); ++i) faces.push_back(found(i));
  sortByPlace(faces);
  for (const TopoDS_Shape& one : faces) {
    const TopoDS_Face face = TopoDS::Face(one);
    gp_Pln plane;
    if (!flatPlane(face, plane)) continue;
    if (outwardOf(face, g.toSetup).Z() < 1 - 1e-6) continue;
    const double floorZ = plane.Location().Transformed(g.toSetup).Z();
    // Does what lies across this edge of the floor rise from it? And how high?
    double top = floorZ;
    auto rises = [&](const TopoDS_Edge& e) {
      if (!neighbours.Contains(e)) return false;
      bool up = false;
      for (TopTools_ListIteratorOfListOfShape it(neighbours.FindFromKey(e)); it.More(); it.Next()) {
        if (it.Value().IsSame(face)) continue;
        gp_Pnt p;
        if (!stepInto(e, TopoDS::Face(it.Value()), p)) continue;
        if (p.Transformed(g.toSetup).Z() <= floorZ + 1e-9) continue;
        up = true;
        gp_Pnt lo, hi;
        if (boxIn(it.Value(), g.toSetup, lo, hi)) top = std::max(top, hi.Z());
      }
      return up;
    };
    const std::vector<Loop> loops = loopsOf(face, g.toSetup, tol);
    if (loops.empty() || !loops.front().outer) continue;
    const Loop& rim = loops.front();
    FoundPocket fp;
    Pocket& p = fp.pocket;
    p.outline = rim.contour;
    // One answer for each edge, however many spans it became.
    bool anyWall = false;
    for (std::size_t k = 0; k < rim.edges.size(); ++k) {
      const bool sameAsLast = k > 0 && rim.edges[k].IsSame(rim.edges[k - 1]);
      const bool wall = sameAsLast ? std::find(p.openSpans.begin(), p.openSpans.end(), int(k) - 1) == p.openSpans.end() : rises(rim.edges[k]);
      if (wall) anyWall = true;
      else p.openSpans.push_back(int(k));
    }
    if (!anyWall) continue;              // a top, not a floor
    p.closed = p.openSpans.empty();
    for (std::size_t i = 1; i < loops.size(); ++i)
      if (!loops[i].edges.empty() && rises(loops[i].edges.front())) p.islands.push_back(loops[i].contour);
    p.floor = floorZ;
    p.top = top;
    // The tightest inside corner: the smallest arc that bends the way the
    // outline runs, or nothing at all where two spans meet at an angle
    // turning that way.
    double tightest = std::numeric_limits<double>::infinity();
    const std::size_t n = p.outline.spans.size();
    for (std::size_t k = 0; k < n; ++k) {
      const Span& s = p.outline.spans[k];
      if (s.arc && s.ccw) tightest = std::min(tightest, radiusOf(s));
      double ax = 0, ay = 0, bx = 0, by = 0;
      directionAt(s, 1, ax, ay);
      directionAt(p.outline.spans[(k + 1) % n], 0, bx, by);
      if (n > 1 && ax * by - ay * bx > 1e-6) tightest = 0;
    }
    p.minCornerRadius = std::isfinite(tightest) ? tightest : 0;
    p.named = m.body->keyOf(face, p.floorFace);
    fp.floor = face;
    out.push_back(fp);
  }
}

// Is an outline one circle, however many arcs it is in?
bool isCircle(const Contour& c, double& diameter) {
  if (c.spans.empty()) return false;
  double sweep = 0;
  for (const Span& s : c.spans) {
    if (!s.arc || std::hypot(s.cx - c.spans.front().cx, s.cy - c.spans.front().cy) > kJoin) return false;
    sweep += sweepOf(s);
  }
  diameter = 2 * radiusOf(c.spans.front());
  return std::fabs(sweep - kTwoPi) < 1e-6;
}

// ------------------------------------------------------------- the shadow

struct P2 { double x = 0, y = 0; };

// Points that are the same place given one number: found on a fine grid,
// looking in the cells next door as well so that two a hair apart across a
// grid line are still one.
struct Places {
  std::map<std::pair<long long, long long>, int> cells;
  std::vector<P2> at;
  int of(const P2& p) {
    const long long ix = std::llround(p.x * 1e7), iy = std::llround(p.y * 1e7);
    for (long long dx = -1; dx <= 1; ++dx)
      for (long long dy = -1; dy <= 1; ++dy) {
        const auto it = cells.find({ix + dx, iy + dy});
        if (it != cells.end()) return it->second;
      }
    cells[{ix, iy}] = int(at.size());
    at.push_back(p);
    return int(at.size()) - 1;
  }
};

// The outline of everything a mesh covers seen from +Z: outer outlines
// counter-clockwise, holes clockwise.
//
// What is covered is covered by a triangle that looks up, so the outline is
// made of edges where an up-looking triangle meets one that is not. Those
// edges cross one another wherever one part of the model hangs over another;
// cut at every crossing, each piece is outline exactly when one side of it
// is covered and the other is not.
bool shadowOutline(const Mesh& mesh, double tol, double z, LoopFilter filter, std::vector<Contour>& out, std::string* why) {
  struct Seg { P2 a, b; std::vector<double> cuts; };
  struct Tri { P2 a, b, c; };
  std::vector<Tri> lit;
  std::map<std::pair<int, int>, int> timesLit;
  for (const auto& t : mesh.triangles) {
    const gp_XYZ& a = mesh.points[std::size_t(t[0])];
    const gp_XYZ& b = mesh.points[std::size_t(t[1])];
    const gp_XYZ& c = mesh.points[std::size_t(t[2])];
    const gp_XYZ n = (b - a).Crossed(c - a);
    if (!(n.Z() > 1e-9 * n.Modulus())) continue;
    lit.push_back({{a.X(), a.Y()}, {b.X(), b.Y()}, {c.X(), c.Y()}});
    for (int k = 0; k < 3; ++k) {
      const int i = t[std::size_t(k)], j = t[std::size_t((k + 1) % 3)];
      ++timesLit[{std::min(i, j), std::max(i, j)}];
    }
  }
  if (lit.empty()) return refuse(why, "Nothing to outline");
  std::vector<Seg> segs;
  double lox = std::numeric_limits<double>::infinity(), loy = lox, hix = -lox, hiy = -lox;
  for (const auto& e : timesLit) {
    if (e.second % 2 == 0) continue;           // lit on both sides: inside the shadow
    const gp_XYZ& a = mesh.points[std::size_t(e.first.first)];
    const gp_XYZ& b = mesh.points[std::size_t(e.first.second)];
    if (std::hypot(b.X() - a.X(), b.Y() - a.Y()) < 1e-9) continue;       // seen end-on
    segs.push_back({{a.X(), a.Y()}, {b.X(), b.Y()}, {}});
    lox = std::min({lox, a.X(), b.X()}); hix = std::max({hix, a.X(), b.X()});
    loy = std::min({loy, a.Y(), b.Y()}); hiy = std::max({hiy, a.Y(), b.Y()});
  }
  if (segs.empty()) return refuse(why, "Nothing to outline");

  // A grid to find neighbours by, about as many cells as there are edges.
  const double cell = std::max(1e-6, std::max(hix - lox, hiy - loy) / std::max(1.0, std::sqrt(double(segs.size()))));
  auto cellOf = [&](double v, double lo) { return int(std::floor((v - lo) / cell)); };
  std::map<std::pair<int, int>, std::vector<int>> segCells, triCells;
  for (std::size_t i = 0; i < segs.size(); ++i) {
    const Seg& s = segs[i];
    for (int ix = cellOf(std::min(s.a.x, s.b.x), lox); ix <= cellOf(std::max(s.a.x, s.b.x), lox); ++ix)
      for (int iy = cellOf(std::min(s.a.y, s.b.y), loy); iy <= cellOf(std::max(s.a.y, s.b.y), loy); ++iy)
        segCells[{ix, iy}].push_back(int(i));
  }
  for (std::size_t i = 0; i < lit.size(); ++i) {
    const Tri& t = lit[i];
    for (int ix = cellOf(std::min({t.a.x, t.b.x, t.c.x}), lox); ix <= cellOf(std::max({t.a.x, t.b.x, t.c.x}), lox); ++ix)
      for (int iy = cellOf(std::min({t.a.y, t.b.y, t.c.y}), loy); iy <= cellOf(std::max({t.a.y, t.b.y, t.c.y}), loy); ++iy)
        triCells[{ix, iy}].push_back(int(i));
  }
  auto covered = [&](double x, double y) {
    const auto it = triCells.find({cellOf(x, lox), cellOf(y, loy)});
    if (it == triCells.end()) return false;
    for (int i : it->second) {
      const Tri& t = lit[std::size_t(i)];
      const double d1 = (t.b.x - t.a.x) * (y - t.a.y) - (t.b.y - t.a.y) * (x - t.a.x);
      const double d2 = (t.c.x - t.b.x) * (y - t.b.y) - (t.c.y - t.b.y) * (x - t.b.x);
      const double d3 = (t.a.x - t.c.x) * (y - t.c.y) - (t.a.y - t.c.y) * (x - t.c.x);
      // On an edge counts as in: two triangles side by side leave no crack.
      if (d1 >= -1e-12 && d2 >= -1e-12 && d3 >= -1e-12) return true;
    }
    return false;
  };

  // Where each edge is crossed, touched or overlapped by another.
  auto meet = [&](Seg& A, Seg& B) {
    const double ax = A.b.x - A.a.x, ay = A.b.y - A.a.y, bx = B.b.x - B.a.x, by = B.b.y - B.a.y;
    const double la = std::hypot(ax, ay), lb = std::hypot(bx, by);
    const double qx = B.a.x - A.a.x, qy = B.a.y - A.a.y;
    const double d = ax * by - ay * bx;
    auto cutAt = [](Seg& s, double t, double len) { if (t * len > 1e-9 && (1 - t) * len > 1e-9) s.cuts.push_back(t); };
    if (std::fabs(d) > 1e-12 * la * lb) {
      const double t = (qx * by - qy * bx) / d, u = (qx * ay - qy * ax) / d;
      if (t * la < -1e-9 || (t - 1) * la > 1e-9 || u * lb < -1e-9 || (u - 1) * lb > 1e-9) return;
      cutAt(A, t, la);
      cutAt(B, u, lb);
      return;
    }
    // Side by side. On one line, each is cut where the other's ends fall.
    if (std::fabs(qx * ay - qy * ax) / la > 1e-9) return;
    cutAt(A, (qx * ax + qy * ay) / (la * la), la);
    cutAt(A, ((B.b.x - A.a.x) * ax + (B.b.y - A.a.y) * ay) / (la * la), la);
    cutAt(B, (-qx * bx - qy * by) / (lb * lb), lb);
    cutAt(B, ((A.b.x - B.a.x) * bx + (A.b.y - B.a.y) * by) / (lb * lb), lb);
  };
  std::vector<int> metWith(segs.size(), -1);
  for (std::size_t i = 0; i < segs.size(); ++i) {
    const Seg s = segs[i];
    for (int ix = cellOf(std::min(s.a.x, s.b.x), lox); ix <= cellOf(std::max(s.a.x, s.b.x), lox); ++ix)
      for (int iy = cellOf(std::min(s.a.y, s.b.y), loy); iy <= cellOf(std::max(s.a.y, s.b.y), loy); ++iy)
        for (int j : segCells[{ix, iy}]) {
          if (j <= int(i) || metWith[std::size_t(j)] == int(i)) continue;
          metWith[std::size_t(j)] = int(i);
          meet(segs[i], segs[std::size_t(j)]);
        }
  }

  // The pieces, each once, and of those the ones with shadow on one side only
  // -- set down so the shadow is on their left.
  Places places;
  std::set<std::pair<int, int>> seen;
  struct Dir { int from, to; bool used; };
  std::vector<Dir> outline;
  for (Seg& s : segs) {
    s.cuts.push_back(0);
    s.cuts.push_back(1);
    std::sort(s.cuts.begin(), s.cuts.end());
    for (std::size_t k = 0; k + 1 < s.cuts.size(); ++k) {
      const double t0 = s.cuts[k], t1 = s.cuts[k + 1];
      const int a = places.of({s.a.x + (s.b.x - s.a.x) * t0, s.a.y + (s.b.y - s.a.y) * t0});
      const int b = places.of({s.a.x + (s.b.x - s.a.x) * t1, s.a.y + (s.b.y - s.a.y) * t1});
      if (a == b || !seen.insert({std::min(a, b), std::max(a, b)}).second) continue;
      const P2 p = places.at[std::size_t(a)], q = places.at[std::size_t(b)];
      const double len = std::hypot(q.x - p.x, q.y - p.y);
      const double nx = -(q.y - p.y) / len, ny = (q.x - p.x) / len;         // to the left of p -> q
      const double off = std::min(1e-6, len / 4);
      const double mx = (p.x + q.x) / 2, my = (p.y + q.y) / 2;
      const bool left = covered(mx + nx * off, my + ny * off), right = covered(mx - nx * off, my - ny * off);
      if (left == right) continue;
      outline.push_back(left ? Dir{a, b, false} : Dir{b, a, false});
    }
  }
  std::multimap<int, int> leaving;
  for (std::size_t i = 0; i < outline.size(); ++i) leaving.emplace(outline[i].from, int(i));

  std::vector<Contour> loops;
  for (std::size_t first = 0; first < outline.size(); ++first) {
    if (outline[first].used) continue;
    std::vector<int> ring;
    int at = int(first);
    for (;;) {
      outline[std::size_t(at)].used = true;
      ring.push_back(outline[std::size_t(at)].from);
      const int corner = outline[std::size_t(at)].to;
      if (corner == outline[first].from) break;
      // Onward by the piece that keeps the same shadow on the left: of
      // those leaving this corner, the first met turning clockwise from the
      // way back.
      const P2 here = places.at[std::size_t(corner)], back = places.at[std::size_t(outline[std::size_t(at)].from)];
      const double backAngle = std::atan2(back.y - here.y, back.x - here.x);
      int next = -1;
      double least = std::numeric_limits<double>::infinity();
      const auto range = leaving.equal_range(corner);
      for (auto it = range.first; it != range.second; ++it) {
        if (outline[std::size_t(it->second)].used) continue;
        const P2 to = places.at[std::size_t(outline[std::size_t(it->second)].to)];
        double turn = std::fmod(backAngle - std::atan2(to.y - here.y, to.x - here.x), kTwoPi);
        if (turn <= 1e-12) turn += kTwoPi;
        if (turn < least) { least = turn; next = it->second; }
      }
      if (next < 0) return refuse(why, "The outline does not close");
      at = next;
    }
    // Started at a corner -- the lowest-leftmost -- so that no straight side
    // is begun in its middle.
    const std::size_t n = ring.size();
    std::size_t start = n;
    for (std::size_t k = 0; k < n; ++k) {
      const P2 a = places.at[std::size_t(ring[(k + n - 1) % n])], b = places.at[std::size_t(ring[k])], c = places.at[std::size_t(ring[(k + 1) % n])];
      if (std::fabs((b.x - a.x) * (c.y - b.y) - (b.y - a.y) * (c.x - b.x)) < 1e-12) continue;
      if (start == n) { start = k; continue; }
      const P2 s = places.at[std::size_t(ring[start])];
      if (b.x < s.x - 1e-9 || (std::fabs(b.x - s.x) <= 1e-9 && b.y < s.y)) start = k;
    }
    if (start == n) continue;            // no corner anywhere: it encloses nothing
    std::vector<gp_Pnt> pts;
    for (std::size_t k = 0; k < n; ++k) {
      const P2 p = places.at[std::size_t(ring[(start + k) % n])];
      pts.emplace_back(p.x, p.y, z);
    }
    Contour loop = fitArcs(pts, true, tol);
    if (loop.spans.empty()) continue;
    const double area = signedArea(loop);
    if (filter == LoopFilter::Outer && area < 0) continue;
    if (filter == LoopFilter::Inner && area > 0) continue;
    loops.push_back(loop);
  }
  std::stable_sort(loops.begin(), loops.end(), [](const Contour& a, const Contour& b) {
    const bool outerA = signedArea(a) > 0, outerB = signedArea(b) > 0;
    if (outerA != outerB) return outerA;
    const gp_Pnt p = a.spans.front().from, q = b.spans.front().from;
    return std::fabs(p.X() - q.X()) > 1e-9 ? p.X() < q.X() : p.Y() < q.Y();
  });
  out.insert(out.end(), loops.begin(), loops.end());
  return true;
}

double lowestOf(const Mesh& mesh) {
  double z = std::numeric_limits<double>::infinity();
  for (const gp_XYZ& p : mesh.points) z = std::min(z, p.Z());
  return z;
}

// ------------------------------------------------------------------- holes

struct Wall {                        // one stretch of hole wall: a cylinder, or a cone
  std::vector<TopoDS_Face> faces;
  bool   cone = false;
  double t0 = 0, t1 = 0;             // along the hole's line, t0 below t1
  double r0 = 0, r1 = 0;             // its radius at each
  double cover = 0;                  // how far round the line its faces go
};
struct Line {                        // the line some walls share, and those walls
  gp_Pnt on;
  gp_Vec dir;
  std::vector<Wall> walls;
};

}  // namespace

// ------------------------------------------------------- edges into chains

bool chainEdges(const Model& m, const SetupGeometry& g, const std::vector<ElementKey>& keys, ChainMode mode,
                double tolerance, std::vector<Contour>& out, std::string* why) {
  try {
    if (!m.body) return refuse(why, "No model");
    std::vector<TopoDS_Edge> edges;
    std::vector<int> order;
    if (mode == ChainMode::Tangent) {
      // The kernel's own walk along smoothly joined edges: the one Fillet uses.
      const EdgeSelection sel = selectEdges(*m.body, keys, true);
      if (!sel.ok()) return refuse(why, sel.error.empty() ? "A picked edge is gone" : sel.error);
      for (std::size_t i = 0; i < sel.edges.size(); ++i) {
        edges.push_back(TopoDS::Edge(sel.edges[i]));
        const auto it = i < sel.sources.size() ? std::find(keys.begin(), keys.end(), sel.sources[i]) : keys.end();
        order.push_back(int(it - keys.begin()));
      }
    } else {
      for (std::size_t i = 0; i < keys.size(); ++i) {
        TopoDS_Shape s;
        if (!shapeOf(m, keys[i], s, why)) return false;
        if (s.ShapeType() != TopAbs_EDGE) return refuse(why, "Not an edge");
        edges.push_back(TopoDS::Edge(s));
        order.push_back(int(i));
      }
    }
    if (mode == ChainMode::Level) {
      EdgeFaces atCorner;
      TopExp::MapShapesAndAncestors(m.body->shape(), TopAbs_VERTEX, TopAbs_EDGE, atCorner);
      // Is an edge at one height all along? (Its ends and its middle are.)
      auto level = [&](const TopoDS_Edge& e, double& z) {
        const BRepAdaptor_Curve c(e);
        const double f = c.FirstParameter(), l = c.LastParameter();
        z = c.Value(f).Transformed(g.toSetup).Z();
        return std::fabs(c.Value(l).Transformed(g.toSetup).Z() - z) < kJoin && std::fabs(c.Value((f + l) / 2).Transformed(g.toSetup).Z() - z) < kJoin;
      };
      TopTools_IndexedMapOfShape taken;
      for (const TopoDS_Edge& e : edges) taken.Add(e);
      const std::size_t picked = edges.size();
      for (std::size_t i = 0; i < picked; ++i) {
        double z = 0;
        if (!level(edges[i], z)) continue;
        TopoDS_Vertex ends[2];
        TopExp::Vertices(edges[i], ends[0], ends[1]);
        for (TopoDS_Vertex at : ends) {
          // On from this end while exactly one edge at this height leads on.
          // Where two do, which to follow is not for this to choose.
          for (int guard = 0; guard < atCorner.Extent() && !at.IsNull() && atCorner.Contains(at); ++guard) {
            TopoDS_Edge next;
            int count = 0;
            for (TopTools_ListIteratorOfListOfShape it(atCorner.FindFromKey(at)); it.More(); it.Next()) {
              const TopoDS_Edge cand = TopoDS::Edge(it.Value());
              double zc = 0;
              if (taken.Contains(cand) || BRep_Tool::Degenerated(cand) || !level(cand, zc) || std::fabs(zc - z) > kJoin) continue;
              if (count > 0 && cand.IsSame(next)) continue;
              next = cand;
              ++count;
            }
            if (count != 1) break;
            taken.Add(next);
            edges.push_back(next);
            order.push_back(int(i));
            TopoDS_Vertex a, b;
            TopExp::Vertices(next, a, b);
            at = a.IsSame(at) ? b : a;
          }
        }
      }
    }
    std::vector<Piece> pieces;
    for (std::size_t i = 0; i < edges.size(); ++i) {
      Piece p;
      p.order = order[i];
      edgeSpans(edges[i], g.toSetup, tolerance, edges[i].Orientation() != TopAbs_REVERSED, p.spans);
      if (!p.spans.empty()) pieces.push_back(p);
    }
    std::vector<Contour> made;
    if (!chainPieces(pieces, made, why)) return false;
    out.insert(out.end(), made.begin(), made.end());
    return true;
  } catch (const Standard_Failure&) {
    return refuse(why, "The edges could not be read");
  }
}

bool faceContours(const Model& m, const SetupGeometry& g, const std::vector<ElementKey>& keys, LoopFilter loops,
                  bool samePlane, double tolerance, std::vector<Contour>& out, std::string* why) {
  try {
    if (!m.body) return refuse(why, "No model");
    std::vector<TopoDS_Face> faces;
    for (const ElementKey& k : keys) {
      TopoDS_Shape s;
      if (!shapeOf(m, k, s, why)) return false;
      if (s.ShapeType() != TopAbs_FACE) return refuse(why, "Not a face");
      if (!sameFace(faces, s)) faces.push_back(TopoDS::Face(s));
    }
    if (samePlane) {
      TopTools_IndexedMapOfShape all;
      TopExp::MapShapes(g.model, TopAbs_FACE, all);
      std::vector<TopoDS_Shape> others;
      for (int i = 1; i <= all.Extent(); ++i) others.push_back(all(i));
      sortByPlace(others);
      const std::size_t picked = faces.size();
      for (const TopoDS_Shape& o : others) {
        const TopoDS_Face other = TopoDS::Face(o);
        gp_Pln theirs;
        if (sameFace(faces, other) || !flatPlane(other, theirs)) continue;
        const gp_Vec looks = outwardOf(other, g.toSetup);
        for (std::size_t i = 0; i < picked; ++i) {
          gp_Pln mine;
          if (!flatPlane(faces[i], mine)) continue;
          // On one plane: looking the same way, and neither in front of the other.
          const gp_Vec n = outwardOf(faces[i], g.toSetup);
          if (n.Dot(looks) < 1 - 1e-9) continue;
          const gp_Vec normal(mine.Axis().Direction());
          if (std::fabs(gp_Vec(mine.Location(), theirs.Location()).Dot(normal)) > kJoin) continue;
          faces.push_back(other);
          break;
        }
      }
    }
    for (const TopoDS_Face& f : faces)
      for (const Loop& loop : loopsOf(f, g.toSetup, tolerance)) {
        if (loops == LoopFilter::Outer && !loop.outer) continue;
        if (loops == LoopFilter::Inner && loop.outer) continue;
        out.push_back(loop.contour);
      }
    return true;
  } catch (const Standard_Failure&) {
    return refuse(why, "The faces could not be read");
  }
}

bool shapeContours(const TopoDS_Shape& shape, const SetupGeometry& g, LoopFilter loops, double tolerance,
                   std::vector<Contour>& out, std::string* why) {
  try {
    if (shape.IsNull()) return refuse(why, "Nothing to take contours from");
    TopTools_IndexedMapOfShape found;
    TopExp::MapShapes(shape, TopAbs_EDGE, found);
    std::vector<Piece> pieces;
    for (int i = 1; i <= found.Extent(); ++i) {
      const TopoDS_Edge e = TopoDS::Edge(found(i));
      if (BRep_Tool::Degenerated(e)) continue;
      Piece p;
      edgeSpans(e, g.toSetup, tolerance, e.Orientation() != TopAbs_REVERSED, p.spans);
      if (!p.spans.empty()) pieces.push_back(p);
    }
    // Nothing was picked first here, so "first" is by place: the piece that
    // starts lowest and leftmost.
    std::stable_sort(pieces.begin(), pieces.end(), [](const Piece& a, const Piece& b) {
      const gp_Pnt p = a.spans.front().from, q = b.spans.front().from;
      if (std::fabs(p.X() - q.X()) > kJoin) return p.X() < q.X();
      if (std::fabs(p.Y() - q.Y()) > kJoin) return p.Y() < q.Y();
      return p.Z() < q.Z() - kJoin;
    });
    for (std::size_t i = 0; i < pieces.size(); ++i) pieces[i].order = int(i);
    std::vector<Contour> made;
    if (!chainPieces(pieces, made, why)) return false;
    for (Contour& c : made)
      if (c.closed && signedArea(c) < 0) c = reversed(c);
    // The biggest first; a closed one that starts inside another is an
    // inner one.
    std::stable_sort(made.begin(), made.end(), [](const Contour& a, const Contour& b) {
      if (a.closed != b.closed) return a.closed;
      return a.closed && signedArea(a) > signedArea(b) + 1e-9;
    });
    for (std::size_t i = 0; i < made.size(); ++i) {
      bool inner = false;
      if (made[i].closed)
        for (std::size_t j = 0; j < made.size() && !inner; ++j) {
          if (j == i || !made[j].closed) continue;
          Region r;
          r.loops.push_back(made[j]);
          const gp_Pnt p = made[i].spans.front().from;
          inner = inside(r, p.X(), p.Y());
        }
      if (loops == LoopFilter::Outer && inner) continue;
      if (loops == LoopFilter::Inner && !inner) continue;
      out.push_back(made[i]);
    }
    return true;
  } catch (const Standard_Failure&) {
    return refuse(why, "The curves could not be read");
  }
}

// ------------------------------------------------------------------- pockets

bool findPockets(const Model& m, const SetupGeometry& g, const PocketRule& rule, double tolerance,
                 std::vector<Pocket>& out, std::string* why) {
  try {
    if (!m.body || g.model.IsNull()) return refuse(why, "No model");
    std::vector<FoundPocket> all;
    pocketFloors(m, g, tolerance, all);
    auto deepEnough = [&](double depth) { return depth >= rule.minDepth - 1e-9 && depth <= rule.maxDepth + 1e-9; };
    for (const FoundPocket& fp : all) {
      const Pocket& p = fp.pocket;
      if (!p.closed && !rule.open) continue;
      if (!deepEnough(p.top - p.floor)) continue;
      double diameter = 0;
      if (isCircle(p.outline, diameter)) {
        // A round pocket is a hole, taken only when holes are asked for.
        if (!rule.includeHoles || diameter < rule.minHoleDiameter - 1e-9) continue;
      } else if (p.minCornerRadius < rule.minCornerRadius - 1e-9 || p.minCornerRadius > rule.maxCornerRadius + 1e-9) continue;
      out.push_back(p);
    }
    if (rule.includeHoles) {
      // Holes right through have no floor to be found by: they come from
      // the holes themselves.
      std::vector<Hole> holes;
      if (!findHoles(m, g, tolerance, holes, why)) return false;
      for (const Hole& h : holes) {
        if (!h.through || h.axis.Z() > -1 + 1e-9 || h.diameter < rule.minHoleDiameter - 1e-9 || !deepEnough(h.depth)) continue;
        Pocket p;
        p.floor = h.top.Z() - h.depth;
        p.top = h.top.Z();
        p.through = true;
        p.minCornerRadius = h.diameter / 2;
        Span round;
        round.from = round.to = gp_Pnt(h.top.X() + h.diameter / 2, h.top.Y(), p.floor);
        round.arc = true; round.cx = h.top.X(); round.cy = h.top.Y();
        p.outline.spans.push_back(round);
        p.outline.closed = true;
        out.push_back(p);
      }
    }
    return true;
  } catch (const Standard_Failure&) {
    return refuse(why, "The model could not be read");
  }
}

bool pocketsAt(const Model& m, const SetupGeometry& g, const std::vector<ElementKey>& floors, bool sameLevel,
               double tolerance, std::vector<Pocket>& out, std::string* why) {
  try {
    if (!m.body || g.model.IsNull()) return refuse(why, "No model");
    std::vector<FoundPocket> all;
    pocketFloors(m, g, tolerance, all);
    std::vector<char> take(all.size(), 0);
    for (const ElementKey& k : floors) {
      TopoDS_Shape s;
      if (!shapeOf(m, k, s, why)) return false;
      bool found = false;
      for (std::size_t i = 0; i < all.size(); ++i)
        if (all[i].floor.IsSame(s)) { take[i] = 1; found = true; }
      if (!found) return refuse(why, "Not the floor of a pocket");
    }
    if (sameLevel) {
      const std::vector<char> picked = take;
      for (std::size_t i = 0; i < all.size(); ++i)
        for (std::size_t j = 0; j < all.size(); ++j)
          if (picked[j] && std::fabs(all[i].pocket.floor - all[j].pocket.floor) < kJoin) take[i] = 1;
    }
    for (std::size_t i = 0; i < all.size(); ++i)
      if (take[i]) out.push_back(all[i].pocket);
    return true;
  } catch (const Standard_Failure&) {
    return refuse(why, "The model could not be read");
  }
}

// ---------------------------------------------------------------- silhouette

bool silhouette(const Model& m, const SetupGeometry& g, const std::vector<FeatureId>& bodies, LoopFilter loops,
                double tolerance, std::vector<Contour>& out, std::string* why) {
  try {
    Mesh mesh;
    if (bodies.empty()) {
      if (!shapeMesh(g.model, g, tolerance, mesh, why)) return false;
    } else {
      // Each body's triangles into one mesh: bodies that overlap in plan
      // cast one shadow.
      for (FeatureId id : bodies) {
        const TopoDS_Shape* body = nullptr;
        for (const auto& p : m.parts) if (p.first == id) body = &p.second;
        if (!body) return refuse(why, "A body is gone");
        Mesh one;
        if (!shapeMesh(*body, g, tolerance, one, why)) return false;
        const int base = int(mesh.points.size());
        mesh.points.insert(mesh.points.end(), one.points.begin(), one.points.end());
        for (const auto& t : one.triangles) mesh.triangles.push_back({t[0] + base, t[1] + base, t[2] + base});
      }
    }
    return shadowOutline(mesh, tolerance, lowestOf(mesh), loops, out, why);
  } catch (const Standard_Failure&) {
    return refuse(why, "The model could not be read");
  }
}

// --------------------------------------------------------------------- holes

bool findHoles(const Model& m, const SetupGeometry& g, double tolerance, std::vector<Hole>& out,
               std::string* why, const std::vector<ThreadNote>& threads) {
  (void)tolerance;                   // holes are read off exact faces: nothing here is approximated
  try {
    if (!m.body || g.model.IsNull()) return refuse(why, "No model");
    EdgeFaces neighbours;
    TopExp::MapShapesAndAncestors(g.model, TopAbs_EDGE, TopAbs_FACE, neighbours);
    TopTools_IndexedMapOfShape found;
    TopExp::MapShapes(g.model, TopAbs_FACE, found);
    std::vector<TopoDS_Shape> faces;
    for (int i = 1; i <= found.Extent(); ++i) faces.push_back(found(i));
    sortByPlace(faces);

    // Every round wall that faces its own axis, sorted onto the line it is round.
    std::vector<Line> lines;
    for (const TopoDS_Shape& one : faces) {
      const TopoDS_Face face = TopoDS::Face(one);
      const BRepAdaptor_Surface sf(face);
      const bool cylinder = sf.GetType() == GeomAbs_Cylinder, cone = sf.GetType() == GeomAbs_Cone;
      if (!cylinder && !cone) continue;
      const double u0 = sf.FirstUParameter(), u1 = sf.LastUParameter(), v0 = sf.FirstVParameter(), v1 = sf.LastVParameter();
      const gp_Ax1 axis = cylinder ? sf.Cylinder().Axis() : sf.Cone().Axis();
      const gp_Pnt on = axis.Location().Transformed(g.toSetup);
      const gp_Vec dir = gp_Vec(axis.Direction()).Transformed(g.toSetup);
      Wall w;
      w.faces.push_back(face);
      w.cone = cone;
      w.cover = u1 - u0;
      if (cylinder) {
        w.t0 = v0; w.t1 = v1;
        w.r0 = w.r1 = sf.Cylinder().Radius();
      } else {
        // Along a cone's side v, it has gone v cos(a) along the axis and
        // v sin(a) out from it.
        const gp_Cone k = sf.Cone();
        w.t0 = v0 * std::cos(k.SemiAngle()); w.t1 = v1 * std::cos(k.SemiAngle());
        w.r0 = std::fabs(k.RefRadius() + v0 * std::sin(k.SemiAngle()));
        w.r1 = std::fabs(k.RefRadius() + v1 * std::sin(k.SemiAngle()));
      }
      // A hole's wall looks at its axis; a pin's looks away.
      gp_Pnt p;
      gp_Vec du, dv;
      sf.D1((u0 + u1) / 2, (v0 + v1) / 2, p, du, dv);
      gp_Vec n = du.Crossed(dv);
      if (face.Orientation() == TopAbs_REVERSED) n.Reverse();
      const gp_Vec toAxis = gp_Vec(p, axis.Location()) - gp_Vec(axis.Direction()) * gp_Vec(p, axis.Location()).Dot(gp_Vec(axis.Direction()));
      if (n.Dot(toAxis) <= 0) continue;
      if (w.t0 > w.t1) { std::swap(w.t0, w.t1); std::swap(w.r0, w.r1); }
      Line* line = nullptr;
      for (Line& l : lines) {
        if (std::fabs(l.dir.Dot(dir)) < 1 - 1e-9) continue;
        const gp_Vec across = gp_Vec(l.on, on);
        if ((across - l.dir * across.Dot(l.dir)).Magnitude() > kJoin) continue;
        line = &l;
        break;
      }
      if (!line) {
        lines.push_back({on, dir, {}});
        line = &lines.back();
      }
      // Measured along the line as its first wall has it.
      const double shift = gp_Vec(line->on, on).Dot(line->dir);
      if (line->dir.Dot(dir) > 0) { w.t0 += shift; w.t1 += shift; }
      else {
        const double a = shift - w.t1, b = shift - w.t0;
        w.t0 = a; w.t1 = b;
        std::swap(w.r0, w.r1);
      }
      // A wall in two halves is one wall.
      bool merged = false;
      for (Wall& have : line->walls)
        if (have.cone == w.cone && std::fabs(have.t0 - w.t0) < kJoin && std::fabs(have.t1 - w.t1) < kJoin &&
            std::fabs(have.r0 - w.r0) < kJoin && std::fabs(have.r1 - w.r1) < kJoin) {
          have.cover += w.cover;
          have.faces.push_back(face);
          merged = true;
          break;
        }
      if (!merged) line->walls.push_back(w);
    }

    std::vector<Hole> holes;
    for (Line& line : lines) {
      // Only walls that go all the way round: the rest are rounded corners
      // and the ends of slots.
      std::vector<Wall> round;
      for (const Wall& w : line.walls) if (w.cover >= kTwoPi - 1e-6) round.push_back(w);
      std::sort(round.begin(), round.end(), [](const Wall& a, const Wall& b) { return a.t0 < b.t0; });
      for (std::size_t i = 0; i < round.size();) {
        std::size_t j = i;
        while (j + 1 < round.size() && std::fabs(round[j + 1].t0 - round[j].t1) < kJoin) ++j;
        std::vector<TopoDS_Face> own;
        for (std::size_t k = i; k <= j; ++k) own.insert(own.end(), round[k].faces.begin(), round[k].faces.end());
        // Is an end of the run open? It is unless the face beyond its rim
        // turns in toward the axis (a floor), or the wall comes to a point.
        auto open = [&](const Wall& w, double t, double r) {
          if (r < 1e-7) return false;
          bool anyBeyond = false, closedOff = true;
          for (const TopoDS_Face& f : w.faces)
            for (TopExp_Explorer x(f, TopAbs_EDGE); x.More(); x.Next()) {
              const TopoDS_Edge e = TopoDS::Edge(x.Current());
              if (BRep_Tool::Degenerated(e) || !neighbours.Contains(e)) continue;
              const BRepAdaptor_Curve c(e);
              bool atEnd = true;
              for (double at : {0.0, 0.5, 1.0}) {
                const gp_Pnt q = c.Value(c.FirstParameter() + (c.LastParameter() - c.FirstParameter()) * at).Transformed(g.toSetup);
                if (std::fabs(gp_Vec(line.on, q).Dot(line.dir) - t) > kJoin) atEnd = false;
              }
              if (!atEnd) continue;
              for (TopTools_ListIteratorOfListOfShape it(neighbours.FindFromKey(e)); it.More(); it.Next()) {
                if (sameFace(own, it.Value())) continue;
                gp_Pnt in;
                if (!stepInto(e, TopoDS::Face(it.Value()), in)) continue;
                anyBeyond = true;
                const gp_Vec across = gp_Vec(line.on, in.Transformed(g.toSetup));
                if ((across - line.dir * across.Dot(line.dir)).Magnitude() >= r - 1e-9) closedOff = false;
              }
            }
          return !(anyBeyond && closedOff);
        };
        const bool openLow = open(round[i], round[i].t0, round[i].r0), openHigh = open(round[j], round[j].t1, round[j].r1);
        const double tLow = round[i].t0, tHigh = round[j].t1;
        const gp_Pnt low = line.on.Translated(line.dir * tLow), high = line.on.Translated(line.dir * tHigh);
        if (openLow || openHigh) {
          Hole h;
          h.through = openLow && openHigh;
          // Its top is the open end; of two, the higher, and of two as high
          // as each other the one further along X, then Y.
          bool topIsHigh = openHigh;
          if (h.through) {
            if (std::fabs(high.Z() - low.Z()) > kJoin) topIsHigh = high.Z() > low.Z();
            else if (std::fabs(high.X() - low.X()) > kJoin) topIsHigh = high.X() > low.X();
            else topIsHigh = high.Y() > low.Y();
          }
          h.top = topIsHigh ? high : low;
          h.axis = gp_Dir(topIsHigh ? -line.dir : line.dir);
          h.depth = tHigh - tLow;
          const double tTop = topIsHigh ? tHigh : tLow;
          double narrowest = std::numeric_limits<double>::infinity(), narrowestCone = narrowest;
          for (std::size_t n = 0; n <= j - i; ++n) {
            const Wall& w = round[topIsHigh ? j - n : i + n];
            HoleSegment seg;
            seg.cone = w.cone;
            seg.from = std::fabs(tTop - (topIsHigh ? w.t1 : w.t0));
            seg.to = std::fabs(tTop - (topIsHigh ? w.t0 : w.t1));
            seg.topDiameter = 2 * (topIsHigh ? w.r1 : w.r0);
            seg.bottomDiameter = 2 * (topIsHigh ? w.r0 : w.r1);
            seg.named = m.body->keyOf(w.faces.front(), seg.face);
            if (!w.cone) narrowest = std::min(narrowest, seg.topDiameter);
            else narrowestCone = std::min(narrowestCone, std::max(std::min(seg.topDiameter, seg.bottomDiameter), 0.0));
            h.segments.push_back(seg);
          }
          h.diameter = std::isfinite(narrowest) ? narrowest : narrowestCone;
          const HoleSegment& first = h.segments.front();
          const HoleSegment& last = h.segments.back();
          if (!first.cone && first.topDiameter > h.diameter + kJoin) {
            h.counterboreDiameter = first.topDiameter;
            h.counterboreDepth = first.to;
          }
          if (first.cone && first.topDiameter > first.bottomDiameter + kJoin && first.to > first.from) {
            h.countersinkDiameter = first.topDiameter;
            h.countersinkAngle = 2 * std::atan((first.topDiameter - first.bottomDiameter) / 2 / (first.to - first.from)) * 180 / kPi;
          }
          if (last.cone && last.bottomDiameter < 1e-6 && last.to > last.from)
            h.tipAngle = 2 * std::atan(last.topDiameter / 2 / (last.to - last.from)) * 180 / kPi;
          for (const ThreadNote& note : threads) {
            TopoDS_Shape s;
            if (!shapeOf(m, note.face, s, nullptr) || !sameFace(own, s)) continue;
            h.threaded = true;
            h.threadPitch = note.pitch;
            h.threadDiameter = note.diameter;
            h.rightHand = note.rightHand;
          }
          holes.push_back(h);
        }
        i = j + 1;
      }
    }
    std::stable_sort(holes.begin(), holes.end(), [](const Hole& a, const Hole& b) {
      if (std::fabs(a.top.X() - b.top.X()) > kJoin) return a.top.X() < b.top.X();
      if (std::fabs(a.top.Y() - b.top.Y()) > kJoin) return a.top.Y() < b.top.Y();
      return a.top.Z() < b.top.Z() - kJoin;
    });
    out.insert(out.end(), holes.begin(), holes.end());
    return true;
  } catch (const Standard_Failure&) {
    return refuse(why, "The model could not be read");
  }
}

std::vector<HoleGroup> groupHoles(const std::vector<Hole>& holes, double within, bool sameDepth, bool sameTop) {
  std::vector<HoleGroup> groups;
  std::vector<int> lead;               // a hole of each group, to compare the others with
  for (std::size_t i = 0; i < holes.size(); ++i) {
    const Hole& h = holes[i];
    bool placed = false;
    for (std::size_t k = 0; k < groups.size() && !placed; ++k) {
      const Hole& like = holes[std::size_t(lead[k])];
      if (std::fabs(like.diameter - h.diameter) > within) continue;
      if (sameDepth && (std::fabs(like.depth - h.depth) > within || like.through != h.through)) continue;
      if (sameTop && std::fabs(like.top.Z() - h.top.Z()) > within) continue;
      groups[k].holes.push_back(int(i));
      placed = true;
    }
    if (placed) continue;
    groups.push_back({h.diameter, {int(i)}});
    lead.push_back(int(i));
  }
  std::stable_sort(groups.begin(), groups.end(), [](const HoleGroup& a, const HoleGroup& b) { return a.diameter < b.diameter; });
  return groups;
}

std::vector<int> orderHoles(const std::vector<Hole>& holes, const std::vector<int>& which, HoleOrder order, bool reverse) {
  std::vector<int> ids;
  for (int i : which) if (i >= 0 && i < int(holes.size())) ids.push_back(i);
  auto top = [&](int i) -> const gp_Pnt& { return holes[std::size_t(i)].top; };
  switch (order) {
    case HoleOrder::AsGiven: break;
    case HoleOrder::ByX:
      std::stable_sort(ids.begin(), ids.end(), [&](int a, int b) {
        return std::fabs(top(a).X() - top(b).X()) > kJoin ? top(a).X() < top(b).X() : top(a).Y() < top(b).Y() - kJoin;
      });
      break;
    case HoleOrder::ByY:
      std::stable_sort(ids.begin(), ids.end(), [&](int a, int b) {
        return std::fabs(top(a).Y() - top(b).Y()) > kJoin ? top(a).Y() < top(b).Y() : top(a).X() < top(b).X() - kJoin;
      });
      break;
    case HoleOrder::InsideOut: {
      gp_XYZ middle(0, 0, 0);
      for (int i : ids) middle += top(i).XYZ();
      if (!ids.empty()) middle /= double(ids.size());
      std::stable_sort(ids.begin(), ids.end(), [&](int a, int b) {
        return top(a).Distance(gp_Pnt(middle)) < top(b).Distance(gp_Pnt(middle)) - kJoin;
      });
      break;
    }
    case HoleOrder::Shortest:
      // From the first given, always on to the nearest not yet visited.
      for (std::size_t k = 1; k < ids.size(); ++k) {
        std::size_t best = k;
        double bestD = std::numeric_limits<double>::infinity();
        for (std::size_t c = k; c < ids.size(); ++c) {
          const double d = top(ids[k - 1]).Distance(top(ids[c]));
          if (d < bestD - kJoin) { bestD = d; best = c; }
        }
        std::rotate(ids.begin() + std::ptrdiff_t(k), ids.begin() + std::ptrdiff_t(best), ids.begin() + std::ptrdiff_t(best) + 1);
      }
      break;
  }
  if (reverse) std::reverse(ids.begin(), ids.end());
  return ids;
}

std::vector<int> holesWithin(const std::vector<Hole>& holes, const std::vector<int>& which, const Region& r) {
  std::vector<int> ids;
  for (int i : which)
    if (i >= 0 && i < int(holes.size()) && inside(r, holes[std::size_t(i)].top.X(), holes[std::size_t(i)].top.Y())) ids.push_back(i);
  return ids;
}

// ---------------------------------------------------------------- selections

bool selectionContours(const Selection& s, const Model& m, const SetupGeometry& g, double tolerance,
                       std::vector<Contour>& out, std::string* why, const TopoDS_Shape& sketch) {
  std::vector<Contour> made;
  switch (s.kind) {
    case SelectKind::Chain:
      if (!chainEdges(m, g, s.keys, s.chain, tolerance, made, why)) return false;
      for (Contour& c : made) c = extended(c, s.startExtension, s.endExtension);
      break;
    case SelectKind::FaceContours:
      if (!faceContours(m, g, s.keys, s.loops, s.samePlane, tolerance, made, why)) return false;
      break;
    case SelectKind::Pockets:
    case SelectKind::PocketRecognition: {
      std::vector<Pocket> pockets;
      if (s.kind == SelectKind::Pockets ? !pocketsAt(m, g, s.keys, s.samePlane, tolerance, pockets, why)
                                        : !findPockets(m, g, s.rule, tolerance, pockets, why)) return false;
      for (const Pocket& p : pockets) {
        made.push_back(p.outline);
        made.insert(made.end(), p.islands.begin(), p.islands.end());
      }
      break;
    }
    case SelectKind::Silhouette:
      if (s.setupModel && !silhouette(m, g, {}, s.loops, tolerance, made, why)) return false;
      if (!s.bodies.empty() && !silhouette(m, g, s.bodies, s.loops, tolerance, made, why)) return false;
      break;
    case SelectKind::SketchProfile:
      if (sketch.IsNull()) return refuse(why, "The sketch was not given");
      if (!shapeContours(sketch, g, s.loops, tolerance, made, why)) return false;
      break;
    default:
      return refuse(why, "Not a selection of contours");
  }
  for (Contour& c : made) out.push_back(s.reverse ? reversed(c) : c);
  return true;
}

bool pickedPoints(const std::vector<Selection>& selections, const Model& m, const SetupGeometry& g, std::vector<gp_Pnt>& out,
                  std::string* why) {
  try {
    for (const Selection& s : selections) {
      if (s.kind != SelectKind::Points) return refuse(why, "Not a selection of points");
      for (const ElementKey& k : s.keys) {
        TopoDS_Shape shape;
        if (!shapeOf(m, k, shape, why)) return false;
        if (shape.ShapeType() == TopAbs_VERTEX) { out.push_back(BRep_Tool::Pnt(TopoDS::Vertex(shape)).Transformed(g.toSetup)); continue; }
        if (shape.ShapeType() != TopAbs_EDGE) return refuse(why, "Pick a corner, a straight edge or a circle");
        const BRepAdaptor_Curve c(TopoDS::Edge(shape));
        if (c.GetType() == GeomAbs_Circle) out.push_back(c.Circle().Location().Transformed(g.toSetup));
        else if (c.GetType() == GeomAbs_Line) out.push_back(c.Value((c.FirstParameter() + c.LastParameter()) / 2).Transformed(g.toSetup));
        else return refuse(why, "Pick a corner, a straight edge or a circle");
      }
    }
    return true;
  } catch (const Standard_Failure&) {
    return refuse(why, "The picks could not be read");
  }
}

bool selectionHeights(const std::vector<ElementKey>& picks, const Model& m, const SetupGeometry& g,
                      double& lowest, double& highest, std::string* why) {
  try {
    if (picks.empty()) return refuse(why, "Nothing picked");
    double lo = std::numeric_limits<double>::infinity(), hi = -lo;
    for (const ElementKey& k : picks) {
      TopoDS_Shape s;
      if (!shapeOf(m, k, s, why)) return false;
      if (s.ShapeType() == TopAbs_VERTEX) {
        const double z = BRep_Tool::Pnt(TopoDS::Vertex(s)).Transformed(g.toSetup).Z();
        lo = std::min(lo, z); hi = std::max(hi, z);
        continue;
      }
      gp_Pnt a, b;
      if (!boxIn(s, g.toSetup, a, b)) return refuse(why, "A picked element is empty");
      lo = std::min(lo, a.Z()); hi = std::max(hi, b.Z());
    }
    lowest = lo;
    highest = hi;
    return true;
  } catch (const Standard_Failure&) {
    return refuse(why, "The picks could not be read");
  }
}

bool heightGround(const Operation& op, const Model& m, const SetupGeometry& g, HeightGround& out, std::string* why) {
  HeightGround ground;
  ground.modelTop = g.modelHi.Z(); ground.modelBottom = g.modelLo.Z();
  ground.stockTop = g.stock.hi.Z(); ground.stockBottom = g.stock.lo.Z();
  const char* const names[5] = {"clearancePick", "retractPick", "feedPick", "topPick", "bottomPick"};
  for (int i = 0; i < 5; ++i) {
    const auto it = op.picks.find(names[i]);
    if (it == op.picks.end()) continue;
    std::vector<ElementKey> keys;
    for (const Selection& s : it->second) keys.insert(keys.end(), s.keys.begin(), s.keys.end());
    if (keys.empty()) continue;
    double lo = 0, hi = 0;
    if (!selectionHeights(keys, m, g, lo, hi, why)) return false;
    ground.hasSelection[i] = true;
    // The bottom stands on the lowest point of what was picked, the others
    // on its highest.
    ground.selection[i] = i == 4 ? lo : hi;
  }
  out = ground;
  return true;
}

bool boundaryRegion(BoundaryKind kind, const Model& m, const SetupGeometry& g, const std::vector<Contour>& selection,
                    double tolerance, Region& out, std::string* why) {
  auto rectangle = [](const gp_Pnt& lo, const gp_Pnt& hi) {
    const double z = hi.Z();
    const gp_Pnt a(lo.X(), lo.Y(), z), b(hi.X(), lo.Y(), z), c(hi.X(), hi.Y(), z), d(lo.X(), hi.Y(), z);
    Contour r;
    r.closed = true;
    r.spans = {lineOf(a, b), lineOf(b, c), lineOf(c, d), lineOf(d, a)};
    return r;
  };
  auto circle = [&](double radius, bool ccw) {
    Span s;
    s.from = s.to = gp_Pnt(g.stock.cx + radius, g.stock.cy, g.stock.hi.Z());
    s.arc = true; s.cx = g.stock.cx; s.cy = g.stock.cy; s.ccw = ccw;
    Contour r;
    r.closed = true;
    r.spans.push_back(s);
    return r;
  };
  Region region;
  switch (kind) {
    case BoundaryKind::BoundingBox:
      region.loops.push_back(rectangle(g.modelLo, g.modelHi));
      break;
    case BoundaryKind::Silhouette:
      if (!silhouette(m, g, {}, LoopFilter::All, tolerance, region.loops, why)) return false;
      break;
    case BoundaryKind::Selection:
      for (const Contour& c : selection) {
        if (!c.closed) return refuse(why, "A boundary does not close");
        region.loops.push_back(c);
      }
      if (region.loops.empty()) return refuse(why, "No boundary picked");
      break;
    case BoundaryKind::Stock:
      if (g.stock.form == StockShape::Form::Box) region.loops.push_back(rectangle(g.stock.lo, g.stock.hi));
      else if (g.stock.form == StockShape::Form::Solid) {
        try {
          Mesh mesh;
          if (!shapeMesh(g.stock.solid, g, tolerance, mesh, why)) return false;
          if (!shadowOutline(mesh, tolerance, g.stock.hi.Z(), LoopFilter::All, region.loops, why)) return false;
        } catch (const Standard_Failure&) {
          return refuse(why, "The stock could not be read");
        }
      } else {
        region.loops.push_back(circle(g.stock.radius, true));
        if (g.stock.form == StockShape::Form::Tube) region.loops.push_back(circle(g.stock.innerRadius, false));
      }
      break;
  }
  out = region;
  return true;
}

}  // namespace fc::cam
