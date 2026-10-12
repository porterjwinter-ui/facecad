// A modelled screw thread: that it is the thread that was asked for; that its
// faces are the faces a thread has -- one to a flank and one for the crest,
// however many turns, with no line across either; that what is done to the
// part afterwards still works; and that it does not take for ever to cut.

#include "Document.hpp"
#include "Features.hpp"
#include "Interop.hpp"

#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepAlgoAPI_Common.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepClass3d_SolidClassifier.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <BRepGProp.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepTools.hxx>
#include <BRepTopAdaptor_FClass2d.hxx>
#include <BRep_Tool.hxx>
#include <GProp_GProps.hxx>
#include <Geom_BSplineSurface.hxx>
#include <Poly_PolygonOnTriangulation.hxx>
#include <Poly_Triangulation.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_IndexedDataMapOfShapeListOfShape.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <functional>
#include <iterator>
#include <map>
#include <set>
#include <string>
#include <vector>

using namespace fc;

static int failures = 0;
static bool quiet = false;
static void check(bool ok, const std::string& what) {
  if (!quiet || !ok) std::printf("  %-84s %s\n", what.c_str(), ok ? "ok" : "FAIL");
  if (!ok) failures++;
}
static double volumeOf(const TopoDS_Shape& s) {
  GProp_GProps g;
  BRepGProp::VolumeProperties(s, g);
  return g.Mass();
}
static double seconds(const std::chrono::steady_clock::time_point& since) {
  return std::chrono::duration<double>(std::chrono::steady_clock::now() - since).count();
}
// The cylindrical face of radius `r` (the wall of a bolt, or of a hole).
static ElementKey wallOf(const Document& d, double r) {
  ElementKey wall;
  for (const auto& k : d.body().keys()) {
    if (k.kind != Kind::Face) continue;
    const Resolved res = d.body().resolve(k);
    if (res.shapes.empty()) continue;
    BRepAdaptor_Surface su(TopoDS::Face(res.one()));
    if (su.GetType() == GeomAbs_Cylinder && std::fabs(su.Cylinder().Radius() - r) < 1e-6) wall = k;
  }
  return wall;
}
static int solidsIn(const TopoDS_Shape& s) {
  int n = 0;
  for (TopExp_Explorer e(s, TopAbs_SOLID); e.More(); e.Next()) ++n;
  return n;
}
static int countOf(const TopoDS_Shape& s, TopAbs_ShapeEnum what) {
  TopTools_IndexedMapOfShape m;
  TopExp::MapShapes(s, what, m);
  return m.Extent();
}
// The 60 degree V the kernel cuts: how deep, and how wide where it meets the
// face. And what such a groove holds, exactly: its section, a triangle, taken
// round the axis once for every turn (Pappus).
static double depthOf(double pitch) { return 0.866025 * pitch * 0.625; }
static double mouthOf(double pitch) { return 0.9 * pitch * depthOf(pitch) / (depthOf(pitch) + 0.2 * pitch); }
static double grooveVolume(double R, double pitch, double len, bool internal) {
  const double h = depthOf(pitch);
  return M_PI * mouthOf(pitch) * h * (len / pitch) * (internal ? R + h / 3 : R - h / 3);
}

// The axis of the cylinder a test threads, and where a point is about it.
struct Axis {
  gp_Pnt O;
  gp_Dir D;
};
static double heightAt(const Axis& ax, const gp_Pnt& P) { return gp_Vec(ax.O, P).Dot(gp_Vec(ax.D)); }
static double radiusAt(const Axis& ax, const gp_Pnt& P) {
  gp_Vec d(ax.O, P);
  d -= gp_Vec(ax.D) * d.Dot(gp_Vec(ax.D));
  return d.Magnitude();
}

// What a threaded body has for a thread. A flank is a free-form face that
// goes down to the root; the crest a free-form face that stays at the face's
// radius; a wall a small flat face across the groove. And the edges that go
// from the mouth of the groove to its root: there should be the spirals at
// the two ends of each flank and no others -- any other is a line across a
// flank, unless it is a joint.
//
// One face to a flank and one for the crest, that is, as far as the kernel
// can be trusted with a face that winds round and round: up to twelve turns
// of thread (kTurnsToAFace in ThreadBuilt, which see for why). A longer
// thread has each of the three in the fewest equal stretches that keep
// within that, and where one stretch goes into the next there is a joint: an
// edge straight across the face that is to the part what a seam is -- the
// kernel has it marked as smooth through and through, so it is not drawn,
// and it has no name, so it is not picked. `joints` counts them; `across`
// and `acrossAtEnds` leave them out.
static int stretchesOf(double turns) { return std::max(1, int(std::ceil(turns / 12 - 1e-9))); }
static bool isJoint(const TopoDS_Edge& e, const TopTools_IndexedDataMapOfShapeListOfShape& facesOf) {
  const int at = facesOf.FindIndex(e);
  if (!at || facesOf(at).Extent() != 2) return false;
  const TopoDS_Face f1 = TopoDS::Face(facesOf(at).First()), f2 = TopoDS::Face(facesOf(at).Last());
  // (Smooth through and through between two faces of the thread's own kind:
  // a flat face split in two has such an edge between its halves as well,
  // and that one is an edge of the part, with a name.)
  return !f1.IsSame(f2) && BRep_Tool::HasContinuity(e, f1, f2) && BRep_Tool::Continuity(e, f1, f2) == GeomAbs_CN &&
         BRepAdaptor_Surface(f1).GetType() == GeomAbs_BSplineSurface && BRepAdaptor_Surface(f2).GetType() == GeomAbs_BSplineSurface;
}
struct Anatomy {
  std::vector<TopoDS_Face> flanks, crests, walls;
  int across = 0, joints = 0;
  bool acrossAtEnds = true;
  // The faces a thread of so many turns should have, and the joints between
  // the stretches of each and no others.
  bool asMeant(double turns) const {
    const int s = stretchesOf(turns);
    return int(flanks.size()) == 2 * s && int(crests.size()) == s && joints == 3 * (s - 1);
  }
  std::string counted() const {
    return std::to_string(flanks.size()) + " flank faces and " + std::to_string(crests.size()) + " crest, " + std::to_string(joints) + " joints, " + std::to_string(walls.size()) + " walls";
  }
};
static Anatomy anatomyOf(const TopoDS_Shape& s, const Axis& ax, double R, double Rr, double za, double zb) {
  Anatomy a;
  const double lo = std::min(R, Rr) - 1e-5, hi = std::max(R, Rr) + 1e-5;
  TopTools_IndexedMapOfShape faces, edges;
  TopExp::MapShapes(s, TopAbs_FACE, faces);
  TopExp::MapShapes(s, TopAbs_EDGE, edges);
  TopTools_IndexedDataMapOfShapeListOfShape facesOf;
  TopExp::MapShapesAndAncestors(s, TopAbs_EDGE, TopAbs_FACE, facesOf);
  for (int i = 1; i <= faces.Extent(); ++i) {
    const TopoDS_Face f = TopoDS::Face(faces(i));
    bool root = false, within = true;
    for (TopExp_Explorer v(f, TopAbs_VERTEX); v.More(); v.Next()) {
      const double r = radiusAt(ax, BRep_Tool::Pnt(TopoDS::Vertex(v.Current())));
      root = root || std::fabs(r - Rr) < 1e-5;
      within = within && r > lo && r < hi;
    }
    const GeomAbs_SurfaceType type = BRepAdaptor_Surface(f).GetType();
    if (type == GeomAbs_BSplineSurface && root) a.flanks.push_back(f);
    else if (type == GeomAbs_BSplineSurface && within) a.crests.push_back(f);
    else if (type == GeomAbs_Plane && root && within) {
      // (The flat end a groove runs out through has corners at the root too;
      // but its middle is nowhere near the groove.)
      GProp_GProps g;
      BRepGProp::SurfaceProperties(f, g);
      const double r = radiusAt(ax, g.CentreOfMass());
      if (r > lo && r < hi) a.walls.push_back(f);
    }
  }
  for (int i = 1; i <= edges.Extent(); ++i) {
    if (isJoint(TopoDS::Edge(edges(i)), facesOf)) {
      ++a.joints;
      continue;
    }
    TopoDS_Vertex v1, v2;
    TopExp::Vertices(TopoDS::Edge(edges(i)), v1, v2);
    if (v1.IsNull() || v2.IsNull()) continue;
    const gp_Pnt p1 = BRep_Tool::Pnt(v1), p2 = BRep_Tool::Pnt(v2);
    const double r1 = radiusAt(ax, p1), r2 = radiusAt(ax, p2);
    const bool joins = (std::fabs(r1 - R) < 1e-5 && std::fabs(r2 - Rr) < 1e-5) || (std::fabs(r1 - Rr) < 1e-5 && std::fabs(r2 - R) < 1e-5);
    if (!joins) continue;
    ++a.across;
    const double z1 = heightAt(ax, p1), z2 = heightAt(ax, p2);
    const bool atStart = std::fabs(z1 - za) < 1e-5 && std::fabs(z2 - za) < 1e-5, atFinish = std::fabs(z1 - zb) < 1e-5 && std::fabs(z2 - zb) < 1e-5;
    a.acrossAtEnds = a.acrossAtEnds && (atStart || atFinish);
  }
  return a;
}
// How far along the axis a face reaches: its edges, looked at closely.
static double reachOf(const TopoDS_Face& f, const Axis& ax) {
  double lo = 1e300, hi = -1e300;
  for (TopExp_Explorer e(f, TopAbs_EDGE); e.More(); e.Next()) {
    BRepAdaptor_Curve c(TopoDS::Edge(e.Current()));
    for (int i = 0; i <= 4000; ++i) {
      const double z = heightAt(ax, c.Value(c.FirstParameter() + (c.LastParameter() - c.FirstParameter()) * i / 4000));
      lo = std::min(lo, z); hi = std::max(hi, z);
    }
  }
  return hi - lo;
}
// How far from the radius R the points of a face are at the worst, looked at
// all over it (`sampled`: at how many places).
static double offRadius(const TopoDS_Face& f, const Axis& ax, double R, int& sampled) {
  BRepAdaptor_Surface su(f);
  double u0, u1, v0, v1, worst = 0;
  BRepTools::UVBounds(f, u0, u1, v0, v1);
  BRepTopAdaptor_FClass2d inside(f, 1e-9);
  sampled = 0;
  for (int i = 0; i <= 3000; ++i)
    for (int j = 0; j <= 8; ++j) {
      const gp_Pnt2d uv(u0 + (u1 - u0) * i / 3000, v0 + (v1 - v0) * j / 8);
      if (inside.Perform(uv) == TopAbs_OUT) continue;
      worst = std::max(worst, std::fabs(radiusAt(ax, su.Value(uv.X(), uv.Y())) - R));
      ++sampled;
    }
  return worst;
}
// A body as triangles, the way it is drawn and printed: whether every face
// got some, and how far the triangles' area is from the face's own at the
// worst (a triangle missing, or one flung across the part, shows there).
// How far the area of a face's triangles is from the face's own, as a part
// of it. A flat face is first allowed what the fineness asked for lets its
// outline be out by -- that far, all the way round. The wall at the end of a
// groove is a sliver along an arc; the mesher sets the arc's corners as far
// apart as it was allowed, and the sliver comes out a percent and a half
// short with every triangle where it should be. (While the mesher set the
// corners of the spirals on the sliver's other side too, as far apart, the
// one hid the other. The thread's faces now bring those with them.)
static double areaOut(const TopoDS_Face& f, double area, double deflection) {
  const double is = measuredArea(f).Mass();
  if (is < 1e-9) return 0;
  double out = std::fabs(area - is);
  if (BRepAdaptor_Surface(f).GetType() == GeomAbs_Plane) {
    GProp_GProps round;
    BRepGProp::LinearProperties(f, round);
    out = std::max(0.0, out - deflection * round.Mass());
  }
  return out / is;
}
struct Meshed {
  bool every = true;
  double worst = 0;
  int triangles = 0;
};
static Meshed meshOf(const TopoDS_Shape& s, double deflection) {
  Meshed m;
  BRepMesh_IncrementalMesh mesher(s, deflection, Standard_False, 0.3, Standard_False);
  for (TopExp_Explorer x(s, TopAbs_FACE); x.More(); x.Next()) {
    const TopoDS_Face f = TopoDS::Face(x.Current());
    TopLoc_Location loc;
    const Handle(Poly_Triangulation) t = BRep_Tool::Triangulation(f, loc);
    if (t.IsNull() || t->NbTriangles() == 0) { m.every = false; continue; }
    double area = 0;
    for (int i = 1; i <= t->NbTriangles(); ++i) {
      int n1 = 0, n2 = 0, n3 = 0;
      t->Triangle(i).Get(n1, n2, n3);
      const gp_Pnt a = t->Node(n1), b = t->Node(n2), c = t->Node(n3);
      area += 0.5 * gp_Vec(a, b).Crossed(gp_Vec(a, c)).Magnitude();
    }
    m.triangles += t->NbTriangles();
    m.worst = std::max(m.worst, areaOut(f, area, deflection));
  }
  return m;
}
static double commonVolume(const TopoDS_Shape& a, const TopoDS_Shape& b) {
  BRepAlgoAPI_Common c(a, b);
  return c.IsDone() ? volumeOf(c.Shape()) : -1;
}

// A thing to thread, and the thread to cut on it.
struct Case {
  std::string what;
  std::function<void(Document&)> build;
  double R = 5, pitch = 1.5, length = 0;     // length 0: the whole face
  bool rightHand = true, internal = false;
  int faces = 0;                             // how many faces the result has besides the thread's flanks and crest, where that is worth saying
};

// A thread that is cut again from exactly what it was cut from before, under
// the same feature's number, is not cut: it is remembered (see the last part
// of this test). Every document here starts its numbers from one, so two
// tests that thread the same bolt would have the second handed the first's
// thread -- and its time, and the way it was made. A few features that make
// nothing, put in first, give each thread a number of its own.
static void numbered(Document& d, int n) {
  d.transact("numbers", [&] {
    for (int i = 0; i < n; ++i) d.addConstructionPoint(gp_Pnt(200 + i, 0, 0));
  });
}
// Where the thread on a face will be: it starts at the low end of the face,
// along the face's own axis.
static Axis axisOf(const Document& d, const ElementKey& wall, double& starts, double& extent) {
  const TopoDS_Face f = TopoDS::Face(d.body().resolve(wall).one());
  const gp_Cylinder cyl = BRepAdaptor_Surface(f).Cylinder();
  const Axis ax{cyl.Location(), cyl.Axis().Direction()};
  double lo = 1e300, hi = -1e300;
  for (TopExp_Explorer v(f, TopAbs_VERTEX); v.More(); v.Next()) {
    const double z = heightAt(ax, BRep_Tool::Pnt(TopoDS::Vertex(v.Current())));
    lo = std::min(lo, z); hi = std::max(hi, z);
  }
  starts = lo;
  extent = hi - lo;
  return ax;
}

// The cylinder, with a seam wherever it is wanted: a circle drawn on a plane
// whose x points that way, and padded.
static void padded(Document& d, double r, double h, double seamAt) {
  FeatureId sk = 0;
  d.transact("sketch", [&] {
    sk = d.addSketch();
    d.setSketchPlane(sk, gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1), gp_Dir(std::cos(seamAt), std::sin(seamAt), 0));
    d.sketchOf(sk)->addCircle(0, 0, r);
  });
  d.transact("pad", [&] { d.addPad(sk, h, 0); });
}
// A shank standing on z = 0 with a head on top of it.
static void bolt(Document& d, double r, double shank) {
  d.transact("shank", [&] { d.addCylinderOp(gp_Pnt(), gp_Dir(0, 0, 1), r, shank, 0); });
  d.transact("head", [&] { d.addCylinderOp(gp_Pnt(0, 0, shank), gp_Dir(0, 0, 1), 1.6 * r, 0.7 * r, 1 /* join */); });
}

// How long a thread may take, first time, on a machine that is doing nothing
// else: "about a second". (This one may be building something meanwhile, and
// a test that fails for that tells nobody anything; so the times are printed
// and what is failed is three times that.)
static const double kBudget = 3.0;

// ---------------------------------------------------------------------------
// Awkward things to thread, and awkward things done to a thread afterwards.
// The cases in main() are the ones the thread made outright was written
// against. These were put in by the review of it, to find out whether it is
// still the thread that was asked for on parts it was not written against --
// and, where it declines a part, that the part is no worse off than the
// booleans alone leave it. Run by themselves with "a".

// Where a thread's groove is, worked out here and not taken from the kernel:
// the helix its root follows starts half a pitch below the low end of the
// face, in the direction a frame built on the face's axis points, and winds
// about that axis the way a right-hand screw does (or a left-hand one).
struct Lay {
  Axis ax;
  gp_Vec X, Y, D;                  // Y: a quarter turn on from X, the way the thread winds
  double R = 0, Rr = 0, p = 0, m = 0, za = 0;
};
static Lay layOf(const Axis& ax, double R, double pitch, bool rightHand, bool internal, double starts) {
  Lay l;
  const gp_Ax2 frame(ax.O, ax.D);
  l.ax = ax;
  l.D = gp_Vec(ax.D);
  l.X = gp_Vec(frame.XDirection());
  l.Y = gp_Vec(frame.YDirection()) * (rightHand ? 1.0 : -1.0);
  l.R = R;
  l.Rr = internal ? R + depthOf(pitch) : R - depthOf(pitch);
  l.p = pitch;
  l.m = mouthOf(pitch);
  l.za = starts;
  return l;
}
// The middle of the groove, half way down it, `turns` round from where its
// helix starts. On a thread of the other hand the same place is the middle
// of the land between two turns of the groove: material.
static gp_Pnt inGroove(const Lay& l, double turns) {
  const double r = (l.R + l.Rr) / 2, th = 2 * M_PI * turns;
  return l.ax.O.Translated(l.X * (r * std::cos(th)) + l.Y * (r * std::sin(th)) + l.D * (l.za - l.p / 2 + l.p * turns));
}
// Whether a place is in the material: of any of the solids, or of none.
static TopAbs_State stateAt(const TopoDS_Shape& s, const gp_Pnt& P) {
  bool on = false;
  for (TopExp_Explorer x(s, TopAbs_SOLID); x.More(); x.Next()) {
    BRepClass3d_SolidClassifier where(x.Current(), P, 1e-7);
    if (where.State() == TopAbs_IN) return TopAbs_IN;
    on = on || where.State() == TopAbs_ON;
  }
  return on ? TopAbs_ON : TopAbs_OUT;
}
// How far a flank is from the form at the worst, looked at all over it: a
// straight line from the mouth of the groove to its root in every plane
// through the axis, the root on the helix. (A flank is the one above the
// root or the one below it, and is measured as the one it fits.) A thread
// of the wrong hand, or started at another angle, or out of place along the
// axis, is out by a good part of the pitch.
static double offForm(const TopoDS_Face& f, const Lay& l, int& sampled) {
  BRepAdaptor_Surface su(f);
  double u0, u1, v0, v1, worst[2] = {0, 0};
  BRepTools::UVBounds(f, u0, u1, v0, v1);
  BRepTopAdaptor_FClass2d inside(f, 1e-9);
  sampled = 0;
  for (int i = 0; i <= 2000; ++i)
    for (int j = 0; j <= 6; ++j) {
      const gp_Pnt2d uv(u0 + (u1 - u0) * i / 2000, v0 + (v1 - v0) * j / 6);
      if (inside.Perform(uv) != TopAbs_IN) continue;
      const gp_Vec d(l.ax.O, su.Value(uv.X(), uv.Y()));
      const double x = d.Dot(l.X), y = d.Dot(l.Y), w = (l.R - std::hypot(x, y)) / (l.R - l.Rr);
      const double root = l.za - l.p / 2 + l.p * std::atan2(y, x) / (2 * M_PI);
      for (int below = 0; below < 2; ++below) {
        double e = d.Dot(l.D) - root - (below ? -1 : 1) * (1 - w) * l.m / 2;
        e -= l.p * std::round(e / l.p);
        worst[below] = std::max(worst[below], std::fabs(e));
      }
      ++sampled;
    }
  return std::min(worst[0], worst[1]);
}
// What there is to see, on a face of the thread, where one turn goes into
// the next -- where the booleans leave an edge. `normal`: the most the
// surface's normal turns between a hair before such a place and a hair after
// it, in radians (a hair: a millionth of the surface's own parameter, a few
// millionths of a millimetre). `first` and `second`: the most its first and
// its second derivative along the thread jump there, taken from the one side
// and from the other, as a part of their size.
struct Crease {
  int meetings = 0;
  double normal = 0, first = 0, second = 0;
};
static Crease creaseOf(const TopoDS_Face& f) {
  Crease c;
  const Handle(Geom_BSplineSurface) s = Handle(Geom_BSplineSurface)::DownCast(BRep_Tool::Surface(f));
  if (s.IsNull()) {
    c.normal = c.first = c.second = 1e300;
    return c;
  }
  double u0, u1, v0, v1;
  BRepTools::UVBounds(f, u0, u1, v0, v1);
  for (int k = 2; k < s->NbUKnots(); ++k) {
    const double u = s->UKnot(k);
    if (u < u0 || u > u1) continue;
    ++c.meetings;
    for (int j = 1; j < 4; ++j) {
      const double v = v0 + (v1 - v0) * j / 4;
      gp_Pnt P;
      gp_Vec du, dv, duu, dvv, duv, n[2], d1[2], d2[2];
      for (int after = 0; after < 2; ++after) {
        s->D1(u + (after ? 1e-6 : -1e-6), v, P, du, dv);
        n[after] = du.Crossed(dv);
        s->LocalD2(u, v, k - 1 + after, k + after, 1, s->NbVKnots(), P, du, dv, duu, dvv, duv);
        d1[after] = du;
        d2[after] = duu;
      }
      c.normal = std::max(c.normal, n[0].Angle(n[1]));
      c.first = std::max(c.first, (d1[0] - d1[1]).Magnitude() / d1[0].Magnitude());
      c.second = std::max(c.second, (d2[0] - d2[1]).Magnitude() / d2[0].Magnitude());
    }
  }
  return c;
}
// A body as triangles, at a fineness: as meshOf(), and besides how long it
// took and how far the triangles of the thread's faces stray from the thread
// (`strays`): the middle of each triangle against where the crest is -- at
// the face's radius -- or where the form puts a flank. The fineness asked
// for is how far a triangle may stand off its face; one that is many times
// that off is not lying on the thread but across it.
struct Drawn {
  bool every = true;
  double worst = 0, took = 0, strays = 0;
  int triangles = 0;
};
static Drawn drawnAs(const TopoDS_Shape& s, const Lay& l, double deflection, double angle, bool afresh = false) {
  Drawn m;
  // (`afresh`: with whatever triangles the faces have thrown away first, the
  // ones the thread gave its own faces among them, so that every face is
  // meshed by the kernel. As it is drawn, a part keeps them.)
  if (afresh) BRepTools::Clean(s);
  const auto t0 = std::chrono::steady_clock::now();
  BRepMesh_IncrementalMesh mesher(s, deflection, Standard_False, angle, Standard_True);
  m.took = seconds(t0);
  for (TopExp_Explorer x(s, TopAbs_FACE); x.More(); x.Next()) {
    const TopoDS_Face f = TopoDS::Face(x.Current());
    TopLoc_Location loc;
    const Handle(Poly_Triangulation) t = BRep_Tool::Triangulation(f, loc);
    if (t.IsNull() || t->NbTriangles() == 0) { m.every = false; continue; }
    const GeomAbs_SurfaceType type = BRepAdaptor_Surface(f).GetType();
    // A face of the thread: not flat (nor the wall of a hole drilled across
    // it), and a flank unless every corner of it is at the face's radius.
    bool ofThread = type != GeomAbs_Plane && !(type == GeomAbs_Cylinder && std::fabs(BRepAdaptor_Surface(f).Cylinder().Radius() - l.R) > 1e-6), crest = true;
    for (TopExp_Explorer v(f, TopAbs_VERTEX); v.More(); v.Next()) {
      const double r = radiusAt(l.ax, BRep_Tool::Pnt(TopoDS::Vertex(v.Current())));
      crest = crest && std::fabs(r - l.R) < 1e-5;
      ofThread = ofThread && r > std::min(l.R, l.Rr) - 1e-5 && r < std::max(l.R, l.Rr) + 1e-5;
    }
    double area = 0;
    for (int i = 1; i <= t->NbTriangles(); ++i) {
      int n1 = 0, n2 = 0, n3 = 0;
      t->Triangle(i).Get(n1, n2, n3);
      const gp_Pnt a = t->Node(n1), b = t->Node(n2), c = t->Node(n3);
      area += 0.5 * gp_Vec(a, b).Crossed(gp_Vec(a, c)).Magnitude();
      if (!ofThread) continue;
      const gp_Vec d(l.ax.O, gp_Pnt((a.XYZ() + b.XYZ() + c.XYZ()) / 3));
      const double x0 = d.Dot(l.X), y0 = d.Dot(l.Y), r = std::hypot(x0, y0);
      if (crest) {
        m.strays = std::max(m.strays, std::fabs(r - l.R));
        continue;
      }
      // Along the axis from the nearer flank; and a flank leans thirty
      // degrees from square to the axis.
      const double w = (l.R - r) / (l.R - l.Rr), root = l.za - l.p / 2 + l.p * std::atan2(y0, x0) / (2 * M_PI);
      double off = 1e300;
      for (int below = 0; below < 2; ++below) {
        double e = d.Dot(l.D) - root - (below ? -1 : 1) * (1 - w) * l.m / 2;
        e -= l.p * std::round(e / l.p);
        off = std::min(off, std::fabs(e));
      }
      m.strays = std::max(m.strays, 0.866 * off);
    }
    m.triangles += t->NbTriangles();
    m.worst = std::max(m.worst, areaOut(f, area, deflection));
  }
  return m;
}
// A body meshed as it comes from the thread, whose flanks and crest come
// with triangles of their own: how many faces came with some (`faces`), how
// many of those still have the very same ones once the mesher has been over
// the body (`same`), and at how many edges the faces do not meet corner to
// corner (`cracks`) -- an edge between two faces has the same corners along
// it on the one as on the other, or light shows through.
struct Kept {
  Drawn drawn;
  int faces = 0, same = 0, cracks = 0;
};
static Kept keptBy(const TopoDS_Shape& s, const Lay& l, double deflection, double angle) {
  Kept k;
  std::vector<std::pair<TopoDS_Face, Handle(Poly_Triangulation)>> came;
  for (TopExp_Explorer x(s, TopAbs_FACE); x.More(); x.Next()) {
    TopLoc_Location loc;
    const Handle(Poly_Triangulation) t = BRep_Tool::Triangulation(TopoDS::Face(x.Current()), loc);
    if (!t.IsNull()) came.push_back({TopoDS::Face(x.Current()), t});
  }
  k.faces = int(came.size());
  k.drawn = drawnAs(s, l, deflection, angle);
  for (const auto& [f, t] : came) {
    TopLoc_Location loc;
    if (BRep_Tool::Triangulation(f, loc) == t) ++k.same;
  }
  TopTools_IndexedDataMapOfShapeListOfShape facesOf;
  TopExp::MapShapesAndAncestors(s, TopAbs_EDGE, TopAbs_FACE, facesOf);
  for (int i = 1; i <= facesOf.Extent(); ++i) {
    const TopoDS_Edge e = TopoDS::Edge(facesOf.FindKey(i));
    if (BRep_Tool::Degenerated(e)) continue;
    std::vector<std::vector<gp_Pnt>> lines;
    for (TopTools_ListOfShape::Iterator it(facesOf(i)); it.More(); it.Next()) {
      TopLoc_Location loc;
      const Handle(Poly_Triangulation) t = BRep_Tool::Triangulation(TopoDS::Face(it.Value()), loc);
      std::vector<gp_Pnt> line;
      if (!t.IsNull()) {
        const Handle(Poly_PolygonOnTriangulation) on = BRep_Tool::PolygonOnTriangulation(e, t, loc);
        for (int n = 1; !on.IsNull() && n <= on->NbNodes(); ++n) line.push_back(t->Node(on->Node(n)));
      }
      lines.push_back(line);
    }
    bool crack = false;
    for (const std::vector<gp_Pnt>& line : lines) {
      crack = crack || line.empty() || line.size() != lines.front().size();
      for (std::size_t n = 0; !crack && n < line.size(); ++n) crack = line[n].Distance(lines.front()[n]) > 1e-9;
    }
    if (crack) ++k.cracks;
  }
  return k;
}
// The circular edges of a radius about a centre, by name.
static std::vector<ElementKey> circlesAt(const Document& d, double r, const gp_Pnt& centre) {
  std::vector<ElementKey> out;
  for (const auto& k : d.body().keys()) {
    if (k.kind != Kind::Edge) continue;
    const Resolved res = d.body().resolve(k);
    if (res.conf != Confidence::Exact || res.shapes.empty()) continue;
    BRepAdaptor_Curve c(TopoDS::Edge(res.one()));
    if (c.GetType() == GeomAbs_Circle && std::fabs(c.Circle().Radius() - r) < 1e-6 && c.Circle().Location().Distance(centre) < 1e-6) out.push_back(k);
  }
  return out;
}
// The flat face through a point and square to a direction, by name: the
// biggest, if there are several.
static ElementKey flatAt(const Document& d, const gp_Pnt& on, const gp_Dir& normal) {
  ElementKey best;
  double most = 0;
  for (const auto& k : d.body().keys()) {
    if (k.kind != Kind::Face) continue;
    const Resolved res = d.body().resolve(k);
    if (res.conf != Confidence::Exact || res.shapes.empty()) continue;
    const TopoDS_Face f = TopoDS::Face(res.one());
    BRepAdaptor_Surface su(f);
    if (su.GetType() != GeomAbs_Plane) continue;
    const gp_Pln pl = su.Plane();
    if (pl.Distance(on) > 1e-6 || std::fabs(std::fabs(pl.Axis().Direction().Dot(normal)) - 1) > 1e-9) continue;
    GProp_GProps g;
    BRepGProp::SurfaceProperties(f, g);
    if (g.Mass() > most) { most = g.Mass(); best = k; }
  }
  return best;
}
// The thread's own cells that lie at the face's radius, by name: of faces
// the crest, of edges the two long ones along the sides of the groove's mouth.
static std::vector<ElementKey> atTheMouth(const Document& d, const Axis& ax, double R, Kind kind) {
  std::vector<ElementKey> out;
  TopTools_IndexedMapOfShape seen;
  for (const auto& k : d.body().keys()) {
    if (k.kind != kind) continue;
    const Resolved res = d.body().resolve(k);
    if (res.conf != Confidence::Exact || res.shapes.empty() || seen.Contains(res.one())) continue;
    bool atR = true;
    int corners = 0;
    for (TopExp_Explorer v(res.one(), TopAbs_VERTEX); v.More(); v.Next(), ++corners)
      atR = atR && std::fabs(radiusAt(ax, BRep_Tool::Pnt(TopoDS::Vertex(v.Current()))) - R) < 1e-5;
    if (!atR || !corners) continue;
    const bool mine = kind == Kind::Face ? BRepAdaptor_Surface(TopoDS::Face(res.one())).GetType() == GeomAbs_BSplineSurface
                                         : BRepAdaptor_Curve(TopoDS::Edge(res.one())).GetType() == GeomAbs_BSplineCurve;
    if (!mine) continue;
    seen.Add(res.one());
    out.push_back(k);
  }
  return out;
}
// Every name a body has, and where the cell it leads to is: a face's or an
// edge's middle, a corner's place.
static std::map<std::string, gp_Pnt> placesOf(const Body& b) {
  std::map<std::string, gp_Pnt> out;
  for (const auto& k : b.keys()) {
    const Resolved res = b.resolve(k);
    gp_Pnt at(1e9, 1e9, 1e9);
    if (!res.shapes.empty()) {
      const TopoDS_Shape s = res.one();
      GProp_GProps g;
      if (s.ShapeType() == TopAbs_FACE) BRepGProp::SurfaceProperties(s, g);
      else if (s.ShapeType() == TopAbs_EDGE) BRepGProp::LinearProperties(s, g);
      at = s.ShapeType() == TopAbs_VERTEX ? BRep_Tool::Pnt(TopoDS::Vertex(s)) : g.CentreOfMass();
    }
    out[k.str() + "/" + std::to_string(k.parent)] = at;
  }
  return out;
}
// How many faces, edges and corners of a body have no name, or a name that
// does not lead back to them and to them alone. (A seam is not an edge of
// the part and has none; nor is the point a whole circle starts and ends at
// a corner of it: a corner is where two edges of the part meet.)
static int unnamedIn(const Body& b, std::string* which = nullptr) {
  int n = 0;
  // Which they are, for the reading: what kind of cell, where, and what is
  // wrong with its name.
  auto note = [&](const TopoDS_Shape& cell, const char* wrong) {
    ++n;
    if (!which) return;
    gp_Pnt at;
    if (cell.ShapeType() == TopAbs_VERTEX) at = BRep_Tool::Pnt(TopoDS::Vertex(cell));
    else {
      GProp_GProps g;
      if (cell.ShapeType() == TopAbs_FACE) BRepGProp::SurfaceProperties(cell, g);
      else BRepGProp::LinearProperties(cell, g);
      at = g.CentreOfMass();
    }
    char line[160];
    std::snprintf(line, sizeof line, "%s%s about (%.3f, %.3f, %.3f) %s", which->empty() ? "" : "; ",
                  cell.ShapeType() == TopAbs_FACE ? "a face" : cell.ShapeType() == TopAbs_EDGE ? "an edge" : "a corner", at.X(), at.Y(), at.Z(), wrong);
    *which += line;
  };
  TopTools_IndexedDataMapOfShapeListOfShape facesOf, edgesOf;
  TopExp::MapShapesAndAncestors(b.shape(), TopAbs_EDGE, TopAbs_FACE, facesOf);
  TopExp::MapShapesAndAncestors(b.shape(), TopAbs_VERTEX, TopAbs_EDGE, edgesOf);
  // (Nor is a joint between two stretches of a long thread's flank or crest
  // an edge of the part, nor either end of one a corner: those are to have
  // NO name, and one that has is counted too.)
  auto ofThePart = [&](const TopoDS_Edge& e) {
    bool seam = BRep_Tool::Degenerated(e);
    if (const int at = facesOf.FindIndex(e))
      for (TopTools_ListOfShape::Iterator it(facesOf(at)); it.More() && !seam; it.Next()) seam = BRep_Tool::IsClosed(e, TopoDS::Face(it.Value()));
    return !seam;
  };
  for (TopAbs_ShapeEnum what : {TopAbs_FACE, TopAbs_EDGE, TopAbs_VERTEX}) {
    TopTools_IndexedMapOfShape cells;
    TopExp::MapShapes(b.shape(), what, cells);
    for (int i = 1; i <= cells.Extent(); ++i) {
      if (what == TopAbs_EDGE && !ofThePart(TopoDS::Edge(cells(i)))) continue;
      bool ofJoint = what == TopAbs_EDGE && isJoint(TopoDS::Edge(cells(i)), facesOf);
      if (what == TopAbs_VERTEX) {
        TopTools_IndexedMapOfShape meeting;
        if (const int at = edgesOf.FindIndex(cells(i)))
          for (TopTools_ListOfShape::Iterator it(edgesOf(at)); it.More(); it.Next()) {
            if (ofThePart(TopoDS::Edge(it.Value()))) meeting.Add(it.Value());
            ofJoint = ofJoint || isJoint(TopoDS::Edge(it.Value()), facesOf);
          }
        if (meeting.Extent() < 2) continue;
      }
      if (ofJoint) {
        ElementKey none;
        if (b.keyOf(cells(i), none)) note(cells(i), "is a joint, or the end of one, and has a name");
        continue;
      }
      ElementKey k;
      if (!b.keyOf(cells(i), k)) { note(cells(i), "has no name"); continue; }
      const Resolved res = b.resolve(k);
      if (res.conf != Confidence::Exact || res.shapes.size() != 1) note(cells(i), "has a name that leads to several, or to none");
      else if (!res.one().IsSame(cells(i))) note(cells(i), "has a name that leads to another");
    }
  }
  return n;
}

// A face of a document's body threaded, and how it went. (False when the
// name leads to no cylinder.)
struct Tried {
  bool ok = false, sound = false;
  int route = 0;
  double took = 0, removed = 0, starts = 0, extent = 0;
  Axis axis;
  std::string error;
};
static bool threadIt(Document& d, const ElementKey& wall, double pitch, double length, bool rightHand, Tried& t) {
  const Resolved face = d.body().resolve(wall);
  if (face.shapes.empty() || face.one().ShapeType() != TopAbs_FACE || BRepAdaptor_Surface(TopoDS::Face(face.one())).GetType() != GeomAbs_Cylinder) return false;
  t.axis = axisOf(d, wall, t.starts, t.extent);
  const double before = d.body().volume();
  const int solids = solidsIn(d.body().shape());
  const auto t0 = std::chrono::steady_clock::now();
  const auto rep = d.transact("thread", [&] { d.addThread(wall, pitch, length, rightHand, true, "custom"); });
  t.took = seconds(t0);
  t.ok = rep.ok;
  t.error = rep.error;
  t.route = rep.ok ? threadRouteTaken() : 0;
  t.removed = rep.ok ? before - d.body().volume() : 0;
  t.sound = rep.ok && solidsIn(d.body().shape()) == solids && BRepCheck_Analyzer(d.body().shape()).IsValid();
  return true;
}

struct Awkward {
  std::string what;
  std::function<void(Document&)> build;
  double R = 5, pitch = 1.5, length = 0;     // length 0: the whole face
  bool rightHand = true, internal = false;
  // Whether it is a part the thread has to be made outright on. Where it is
  // not -- the direct way declines it by design, or may -- what the booleans
  // alone make of it is the measure: threaded if they thread it, and less by
  // as much.
  bool outright = true;
};

static void awkward(int& number, bool booleansOnly) {
  const Axis up{gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)};
  const auto rod = [](double r, double h) {
    return [r, h](Document& d) { d.transact("rod", [&] { d.addCylinderOp(gp_Pnt(), gp_Dir(0, 0, 1), r, h, 0); }); };
  };
  const auto through = [](Document& d) {
    d.transact("block", [&] { d.addBox(30, 30, 20, gp_Pnt(-15, -15, 0)); });
    d.transact("hole", [&] { d.addCylinderOp(gp_Pnt(0, 0, -1), gp_Dir(0, 0, 1), 4.25, 22, 2 /* cut */); });
  };
  const auto blind = [](Document& d) {
    d.transact("block", [&] { d.addBox(30, 30, 20, gp_Pnt(-15, -15, 0)); });
    d.transact("hole", [&] { d.addCylinderOp(gp_Pnt(0, 0, 21), gp_Dir(0, 0, -1), 4.25, 15, 2 /* cut */); });
  };
  // A hole made by the Hole command in the top of a block: plain, with a
  // drill point, counterbored or countersunk.
  const auto drilled = [](Document::HoleType type, double dia, double depth, double headDia, double headDepth, double sink, double tip) {
    return [=](Document& d) {
      d.transact("block", [&] { d.addBox(30, 30, 20, gp_Pnt(-15, -15, 0)); });
      const ElementKey top = flatAt(d, gp_Pnt(0, 0, 20), gp_Dir(0, 0, 1));
      d.transact("hole", [&] { d.addHole(top, type, dia, depth, headDia, headDepth, sink, 0.5, 0.5, tip); });
    };
  };
  const double corner = M_PI * (1 - mouthOf(1.5) / 1.5);   // the angle the groove's mouth meets the start of the thread at

  std::vector<Awkward> cases;
  cases.push_back({"a head joined to its shank by a fillet", [](Document& d) {
                     bolt(d, 5, 30);
                     const std::vector<ElementKey> under = circlesAt(d, 5, gp_Pnt(0, 0, 30));
                     d.transact("fillet", [&] { d.addFilletByKeys(under, 1.0, false); });
                   }, 5, 1.5, 0, true, false, true});
  cases.push_back({"a shank with a relief groove under the head", [](Document& d) {
                     d.transact("shank", [&] { d.addCylinderOp(gp_Pnt(), gp_Dir(0, 0, 1), 5, 27, 0); });
                     d.transact("neck", [&] { d.addCylinderOp(gp_Pnt(0, 0, 27), gp_Dir(0, 0, 1), 4, 3, 1 /* join */); });
                     d.transact("head", [&] { d.addCylinderOp(gp_Pnt(0, 0, 30), gp_Dir(0, 0, 1), 8, 3.5, 1 /* join */); });
                   }, 5, 1.5, 0, true, false, true});
  cases.push_back({"a blind hole with a drill point at the bottom", drilled(Document::HoleType::Simple, 8.5, 15, 0, 0, 0, 118 * M_PI / 180), 4.25, 1.5, 0, true, true, true});
  cases.push_back({"the same, threaded part of the way", drilled(Document::HoleType::Simple, 8.5, 15, 0, 0, 0, 118 * M_PI / 180), 4.25, 1.5, 9, true, true, true});
  cases.push_back({"a counterbored through hole", drilled(Document::HoleType::Counterbore, 8.5, 0, 14, 4, 0, 0), 4.25, 1.5, 0, true, true, true});
  cases.push_back({"a countersunk through hole", drilled(Document::HoleType::Countersink, 8.5, 0, 14, 0, M_PI / 2, 0), 4.25, 1.5, 0, true, true, true});
  cases.push_back({"a counterbore a hair wider than the thread's root", drilled(Document::HoleType::Counterbore, 8.5, 0, 10.16, 4, 0, 0), 4.25, 1.5, 0, true, true, false});
  cases.push_back({"a counterbore narrower than the thread's root", drilled(Document::HoleType::Counterbore, 8.5, 0, 9.6, 4, 0, 0), 4.25, 1.5, 0, true, true, false});
  cases.push_back({"a cylinder padded from two arcs (its face in two halves)", [](Document& d) {
                     FeatureId sk = 0;
                     d.transact("sketch", [&] {
                       sk = d.addSketch();
                       d.setSketchPlane(sk, gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1), gp_Dir(1, 0, 0));
                       d.sketchOf(sk)->addArc(0, 0, 5, 0, M_PI);
                       d.sketchOf(sk)->addArc(0, 0, 5, M_PI, 2 * M_PI);
                     });
                     d.transact("pad", [&] { d.addPad(sk, 12, 0); });
                   }, 5, 1.5, 0, true, false, false});
  cases.push_back({"a shank with a cross hole through it already", [](Document& d) {
                     bolt(d, 5, 15);
                     d.transact("cross hole", [&] { d.addCylinderOp(gp_Pnt(-10, 0, 7), gp_Dir(1, 0, 0), 1.5, 20, 2 /* cut */); });
                   }, 5, 1.5, 0, true, false, false});
  cases.push_back({"a shank with a keyway in it already", [](Document& d) {
                     bolt(d, 5, 15);
                     d.transact("keyway", [&] { d.addBoxAt(-1.5, 3.5, 3, 3, 3, 8, 2 /* cut */); });
                   }, 5, 1.5, 0, true, false, false});
  cases.push_back({"a thread asked for longer than the face is", rod(5, 12), 5, 1.5, 100, true, false, true});
  cases.push_back({"a thread one pitch long", rod(5, 12), 5, 1.5, 1.5, true, false, true});
  cases.push_back({"a thread barely over one pitch long", rod(5, 12), 5, 1.5, 1.51, true, false, true});
  cases.push_back({"a thread that leaves half a micron of plain cylinder", rod(5, 12), 5, 1.5, 11.9995, true, false, false});
  cases.push_back({"M6 x 1, 150 long (150 turns)", rod(3, 160), 3, 1.0, 150, true, false, true});
  cases.push_back({"M3 x 0.5, 150 long (300 turns)", rod(1.5, 160), 1.5, 0.5, 150, true, false, true});
  cases.push_back({"a groove three quarters of the way to the axis (a pitch of 6.8 on a radius of 5)", rod(5, 40), 5, 6.8, 0, true, false, false});
  cases.push_back({"M1 x 0.25 (a radius of half a millimetre), 5 long", rod(0.5, 8), 0.5, 0.25, 5, true, false, true});
  cases.push_back({"M400 x 6, twenty metres from the origin on a tilted axis", [](Document& d) {
                     d.transact("drum", [&] { d.addCylinderOp(gp_Pnt(10000, -20000, 5000), gp_Dir(1, 2, 3), 200, 100, 0); });
                   }, 200, 6, 60, true, false, true});
  cases.push_back({"M10 x 1.5, a metre from the origin on a tilted axis", [](Document& d) {
                     d.transact("rod", [&] { d.addCylinderOp(gp_Pnt(1000, -700, 400), gp_Dir(2, -1, 5), 5, 30, 0); });
                   }, 5, 1.5, 20, true, false, true});
  cases.push_back({"a bolt turned about its own axis before it is threaded", [](Document& d) {
                     bolt(d, 5, 30);
                     d.transact("turn", [&] { d.addMoveEx(gp_Vec(), gp_Dir(0, 0, 1), gp_Pnt(), 1.0, false); });
                   }, 5, 1.5, 21, true, false, true});
  cases.push_back({"a bolt tipped over and moved before it is threaded", [](Document& d) {
                     bolt(d, 5, 30);
                     d.transact("tip", [&] { d.addMoveEx(gp_Vec(40, -25, 10), gp_Dir(1, 1, 0), gp_Pnt(), 0.9, false); });
                   }, 5, 1.5, 0, true, false, true});
  cases.push_back({"a mirrored bolt", [](Document& d) {
                     bolt(d, 5, 30);
                     d.transact("mirror", [&] { d.addMirror(gp_Pnt(20, 0, 0), gp_Dir(1, 0, 0)); });
                   }, 5, 1.5, 21, true, false, true});
  cases.push_back({"a shaft turned from a sketch (a revolve)", [](Document& d) {
                     FeatureId sk = 0;
                     d.transact("sketch", [&] {
                       sk = d.addSketch();
                       // (Across the sketch is x, up it is z.)
                       d.setSketchPlane(sk, gp_Pnt(0, 0, 0), gp_Dir(0, -1, 0), gp_Dir(1, 0, 0));
                       auto* s = d.sketchOf(sk);
                       s->addLine(0, 0, 5, 0); s->addLine(5, 0, 5, 30); s->addLine(5, 30, 8, 30);
                       s->addLine(8, 30, 8, 34); s->addLine(8, 34, 0, 34); s->addLine(0, 34, 0, 0);
                     });
                     d.transact("revolve", [&] { d.addRevolve(sk, gp_Pnt(), gp_Dir(0, 0, 1), 2 * M_PI, 0); });
                   }, 5, 1.5, 0, true, false, true});
  cases.push_back({"a hole pocketed from a sketched circle", [](Document& d) {
                     d.transact("block", [&] { d.addBox(30, 30, 20, gp_Pnt(-15, -15, 0)); });
                     FeatureId sk = 0;
                     d.transact("sketch", [&] {
                       sk = d.addSketch();
                       d.setSketchPlane(sk, gp_Pnt(0, 0, 20), gp_Dir(0, 0, -1), gp_Dir(1, 0, 0));
                       d.sketchOf(sk)->addCircle(0, 0, 4.25);
                     });
                     d.transact("pocket", [&] { d.addPad(sk, 22, 2 /* cut */); });
                   }, 4.25, 1.5, 0, true, true, true});
  cases.push_back({"a left-hand thread in a through hole", through, 4.25, 1.5, 0, false, true, true});
  cases.push_back({"a left-hand thread on a bolt, stopping short of the head", [](Document& d) { bolt(d, 5, 30); }, 5, 1.5, 21, false, false, true});
  cases.push_back({"a tube with a wall barely thicker than the thread is deep, threaded inside", [](Document& d) {
                     d.transact("tube", [&] { d.addCylinderOp(gp_Pnt(), gp_Dir(0, 0, 1), 5.1, 12, 0); });
                     d.transact("bore", [&] { d.addCylinderOp(gp_Pnt(0, 0, -1), gp_Dir(0, 0, 1), 4.25, 14, 2 /* cut */); });
                   }, 4.25, 1.5, 0, true, true, false});
  cases.push_back({"a hollow bolt (a bore up the middle of it)", [](Document& d) {
                     d.transact("rod", [&] { d.addCylinderOp(gp_Pnt(), gp_Dir(0, 0, 1), 5, 20, 0); });
                     d.transact("bore", [&] { d.addCylinderOp(gp_Pnt(0, 0, -1), gp_Dir(0, 0, 1), 3, 22, 2 /* cut */); });
                   }, 5, 1.5, 0, true, false, true});
  cases.push_back({"a neck between two shoulders (a wall at each end)", [](Document& d) {
                     d.transact("foot", [&] { d.addCylinderOp(gp_Pnt(), gp_Dir(0, 0, 1), 8, 5, 0); });
                     d.transact("neck", [&] { d.addCylinderOp(gp_Pnt(0, 0, 5), gp_Dir(0, 0, 1), 5, 20, 1 /* join */); });
                     d.transact("head", [&] { d.addCylinderOp(gp_Pnt(0, 0, 25), gp_Dir(0, 0, 1), 8, 5, 1 /* join */); });
                   }, 5, 1.5, 0, true, false, true});
  cases.push_back({"a bolt standing on its head, threaded from the head part of the way up", [](Document& d) {
                     d.transact("head", [&] { d.addCylinderOp(gp_Pnt(0, 0, -5), gp_Dir(0, 0, 1), 8, 5, 0); });
                     d.transact("shank", [&] { d.addCylinderOp(gp_Pnt(), gp_Dir(0, 0, 1), 5, 30, 1 /* join */); });
                   }, 5, 1.5, 20, true, false, true});
  cases.push_back({"a head whose underside is in two halves", [](Document& d) {
                     bolt(d, 5, 30);
                     const ElementKey under = flatAt(d, gp_Pnt(0, 0, 30), gp_Dir(0, 0, 1));
                     d.transact("split", [&] { d.addSplitFaces({under}, ElementKey(), gp_Pnt(0, 0, 0), gp_Dir(0, 1, 0)); });
                   }, 5, 1.5, 0, true, false, true});
  cases.push_back({"a rod with a domed end", [](Document& d) {
                     d.transact("rod", [&] { d.addCylinderOp(gp_Pnt(), gp_Dir(0, 0, 1), 5, 20, 0); });
                     d.transact("dome", [&] { d.addSphere(gp_Pnt(0, 0, 0), 5, 1 /* join */); });
                   }, 5, 1.5, 0, true, false, true});
  cases.push_back({"a rod whose flat tip is in two halves", [](Document& d) {
                     d.transact("rod", [&] { d.addCylinderOp(gp_Pnt(), gp_Dir(0, 0, 1), 5, 12, 0); });
                     const ElementKey tip = flatAt(d, gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1));
                     d.transact("split", [&] { d.addSplitFaces({tip}, ElementKey(), gp_Pnt(0, 0, 0), gp_Dir(0, 1, 0)); });
                   }, 5, 1.5, 0, true, false, false});
  cases.push_back({"a rod whose face has been split in two halves along it", [](Document& d) {
                     d.transact("rod", [&] { d.addCylinderOp(gp_Pnt(), gp_Dir(0, 0, 1), 5, 12, 0); });
                     const ElementKey wall = wallOf(d, 5);
                     d.transact("split", [&] { d.addSplitFaces({wall}, ElementKey(), gp_Pnt(0, 0, 0), gp_Dir(0, 1, 0)); });
                   }, 5, 1.5, 0, true, false, false});
  cases.push_back({"the plain stretch beyond a thread, threaded in its turn", [](Document& d) {
                     d.transact("rod", [&] { d.addCylinderOp(gp_Pnt(), gp_Dir(0, 0, 1), 5, 24, 0); });
                     const ElementKey wall = wallOf(d, 5);
                     d.transact("first thread", [&] { d.addThread(wall, 1.5, 12, true, true, "custom"); });
                   }, 5, 1.5, 0, true, false, false});
  cases.push_back({"the seam exactly where the groove's mouth starts", [corner](Document& d) { padded(d, 5, 12, corner); }, 5, 1.5, 9, true, false, false});
  cases.push_back({"the seam a twentieth of a micron from there", [corner](Document& d) { padded(d, 5, 12, corner + 1e-8); }, 5, 1.5, 9, true, false, false});
  cases.push_back({"the seam fifty microns from there", [corner](Document& d) { padded(d, 5, 12, corner + 1e-5); }, 5, 1.5, 9, true, false, false});
  cases.push_back({"the seam a hundredth of a millimetre from there", [corner](Document& d) { padded(d, 5, 12, corner + 2e-3); }, 5, 1.5, 9, true, false, true});
  cases.push_back({"the seam exactly where the groove's mouth starts, threaded whole", [corner](Document& d) { padded(d, 5, 12, corner); }, 5, 1.5, 0, true, false, false});

  std::printf("\n-- awkward things to thread\n");
  struct Row { std::string what; int route; double took; };
  std::vector<Row> rows;
  for (const Awkward& c : cases) {
    Document d;
    numbered(d, ++number);
    c.build(d);
    Tried t;
    if (!threadIt(d, wallOf(d, c.R), c.pitch, c.length, c.rightHand, t)) {
      check(false, c.what + ": there is a cylinder of that radius to thread");
      continue;
    }
    rows.push_back({c.what, t.route, t.took});
    const TopoDS_Shape& s = d.body().shape();
    const double runs = c.length > 0 ? std::min(c.length, t.extent) : t.extent, want = grooveVolume(c.R, c.pitch, runs, c.internal);
    std::printf("   %s: %.2f s, route %d, %d faces %d edges, %.3f mm3 removed (%.3f is exact)%s\n", c.what.c_str(), t.took, t.route, countOf(s, TopAbs_FACE),
                countOf(s, TopAbs_EDGE), t.removed, want, t.ok ? "" : (" -- " + t.error).c_str());
    if (c.outright) {
      check(t.sound, c.what + ": cut, as many sound solids as before");
      check(t.route == 1, c.what + ": made outright, not cut out");
      check(t.took < kBudget, c.what + ": in " + std::to_string(t.took) + " s");
    } else {
      // The same part with the booleans alone.
      threadByBooleansOnly(true);
      Document o;
      numbered(o, ++number);
      c.build(o);
      Tried b;
      const bool tried = threadIt(o, wallOf(o, c.R), c.pitch, c.length, c.rightHand, b);
      threadByBooleansOnly(booleansOnly);
      std::printf("      (with the booleans alone: %s, %.2f s, %.3f mm3 removed)\n", !tried ? "no face" : b.ok ? (b.sound ? "cut" : "cut, NOT sound") : "refused", b.took, b.removed);
      check(t.ok || !b.ok, c.what + ": threaded, as the booleans alone thread it");
      check(!t.ok || t.sound, c.what + ": as many sound solids as before");
      if (t.ok && b.ok) check(std::fabs(t.removed - b.removed) < 0.01 * b.removed, c.what + ": less by what the booleans alone take out (" + std::to_string(t.removed - b.removed) + " mm3 apart)");
    }
    if (!t.ok) continue;
    // It winds the way that was asked: a place that is the middle of the
    // groove for this hand, and the middle of the land for the other.
    const Lay lay = layOf(t.axis, c.R, c.pitch, c.rightHand, c.internal, t.starts), other = layOf(t.axis, c.R, c.pitch, !c.rightHand, c.internal, t.starts);
    const TopAbs_State groove = stateAt(s, inGroove(lay, 0.75)), land = stateAt(s, inGroove(other, 0.75));
    check(groove == TopAbs_OUT && land == TopAbs_IN,
          c.what + ": the groove is where a " + (c.rightHand ? "right" : "left") + "-hand thread from that end has it" +
          (groove == TopAbs_OUT ? "" : " (the kernel says its groove is material)") + (land == TopAbs_IN ? "" : " (the kernel says its land is not material)"));
    if (t.route != 1) continue;
    const Anatomy a = anatomyOf(s, t.axis, c.R, lay.Rr, t.starts, t.starts + runs);
    const int stretches = stretchesOf(runs / c.pitch);
    check(a.asMeant(runs / c.pitch), c.what + ": two flanks and one crest, each in " + std::to_string(stretches) + " (" + a.counted() + ")");
    check(std::fabs(t.removed - want) < 3e-3 * want, c.what + ": less by what the groove holds, to 0.3% (" + std::to_string(100 * (t.removed / want - 1)) + "% out)");
    check(a.across == 4 && a.acrossAtEnds, c.what + ": nothing crosses a flank but the spiral at each end of it (" + std::to_string(a.across) + " edges from mouth to root)");
    // (The stretches of a flank between them: each joint is in the reach of
    // the stretch either side of it, and goes half the mouth's width along
    // the axis.)
    double reached = 0;
    double form = 0;
    int formAt = 0;
    Crease crease;
    for (const std::vector<TopoDS_Face>* faces : {&a.flanks, &a.crests})
      for (const TopoDS_Face& f : *faces) {
        const Crease one = creaseOf(f);
        crease.meetings = std::max(crease.meetings, one.meetings);
        crease.normal = std::max(crease.normal, one.normal);
        crease.first = std::max(crease.first, one.first);
        crease.second = std::max(crease.second, one.second);
      }
    for (const TopoDS_Face& f : a.flanks) {
      reached += reachOf(f, t.axis);
      int sampled = 0;
      form = std::max(form, offForm(f, lay, sampled));
      formAt += sampled;
    }
    check(!a.flanks.empty() && std::fabs(reached - 2 * runs - (stretches - 1) * mouthOf(c.pitch)) < 2 * c.pitch, c.what + ": each flank reaches the length of the thread");
    check(formAt > 2000 && form < 1e-6, c.what + ": the flanks have the thread's form, where it was asked for (" + std::to_string(form * 1e6) + " micron off at worst, at " + std::to_string(formAt) + " places)");
    check(crease.meetings + 1 >= int(runs / c.pitch / stretches) && crease.normal < 1e-4 && crease.first < 1e-9 && crease.second < 1e-6,
          c.what + ": nothing to see where one turn meets the next (" + std::to_string(crease.meetings) + " places: the normal turns " + std::to_string(crease.normal * 1e6) +
          " millionths of a radian across a hair, the second derivative jumps " + std::to_string(crease.second * 1e9) + " parts in a thousand million)");
    double off = 0;
    int offAt = 0;
    for (const TopoDS_Face& f : a.crests) {
      int sampled = 0;
      off = std::max(off, offRadius(f, t.axis, c.R, sampled));
      offAt += sampled;
    }
    check(offAt > 1000 && off < 1e-6, c.what + ": the crest is on the cylinder (" + std::to_string(off * 1e6) + " micron off at worst, at " + std::to_string(offAt) + " places)");
  }
  std::printf("\n   which way each was made (1 outright, 2 cut out with the booleans, 0 not at all), and how long it took:\n");
  for (const Row& r : rows) std::printf("     route %d  %6.2f s  %s\n", r.route, r.took, r.what.c_str());

  std::printf("\n-- which way it winds, made outright and cut out: a place that is groove for one hand and land for the other\n");
  for (int old = 0; old < 2; ++old)
    for (int left = 0; left < 2; ++left)
      for (int hole = 0; hole < 2; ++hole) {
        threadByBooleansOnly(old == 1);
        Document d;
        numbered(d, ++number);
        if (hole) through(d);
        else rod(5, 12)(d);
        const double R = hole ? 4.25 : 5;
        Tried t;
        const bool tried = threadIt(d, wallOf(d, R), 1.5, 9, !left, t);
        threadByBooleansOnly(booleansOnly);
        const std::string what = std::string(left ? "left" : "right") + "-hand " + (hole ? "in a hole" : "on a rod") + (old ? ", cut out" : ", made outright");
        if (!tried || !t.ok) {
          check(false, what + ": threaded");
          continue;
        }
        const TopoDS_Shape& s = d.body().shape();
        const Lay lay = layOf(t.axis, R, 1.5, !left, hole, t.starts), other = layOf(t.axis, R, 1.5, left, hole, t.starts);
        // The flanks, whichever way they were made: the faces that are
        // neither flat nor round.
        double form = 0;
        for (TopExp_Explorer x(s, TopAbs_FACE); x.More(); x.Next()) {
          const TopoDS_Face f = TopoDS::Face(x.Current());
          const GeomAbs_SurfaceType type = BRepAdaptor_Surface(f).GetType();
          if (type == GeomAbs_Plane || type == GeomAbs_Cylinder) continue;
          bool root = false;
          for (TopExp_Explorer v(f, TopAbs_VERTEX); v.More(); v.Next()) root = root || std::fabs(radiusAt(t.axis, BRep_Tool::Pnt(TopoDS::Vertex(v.Current()))) - lay.Rr) < 1e-4;
          if (!root) continue;
          int sampled = 0;
          form = std::max(form, offForm(f, lay, sampled));
        }
        std::printf("   %s: route %d, its flanks within %.6f mm of the form\n", what.c_str(), t.route, form);
        check(t.route == (old ? 2 : 1) && stateAt(s, inGroove(lay, 0.75)) == TopAbs_OUT && stateAt(s, inGroove(other, 0.75)) == TopAbs_IN,
              what + ": the groove is where a thread of that hand has it, and the land where the other hand's groove would be");
        check(form < (old ? 2e-3 : 1e-6), what + ": and its flanks have the form");
      }

  std::printf("\n-- whether a place is material, asked of a part with a long thread\n");
  {
    // The kernel's booleans go by asking a solid whether a place is inside
    // it, and so does the thread itself when the part has a thread already.
    // Asked here all along a long thread: the middle of the groove (it is
    // not) and the middle of the land beside it (it is).
    // (`old`: the same thread cut out with the booleans, a face to the turn,
    // for what the kernel made of these questions before.)
    // (`every`: at every how many turns along. The answers are slow in
    // coming on any long thread, however it was made -- slower on the one cut
    // out -- so the time is printed and not held against either.)
    struct Long { const char* what; double r, pitch, length; bool old; int every; };
    for (const Long& c : {Long{"M10 x 1.5, 40 turns", 5, 1.5, 60, false, 1}, Long{"M10 x 1.5, 40 turns cut out with the booleans", 5, 1.5, 60, true, 2},
                          Long{"M6 x 1, 150 turns", 3, 1.0, 150, false, 10}, Long{"M3 x 0.5, 300 turns", 1.5, 0.5, 150, false, 20}}) {
      threadByBooleansOnly(c.old);
      Document d;
      numbered(d, ++number);
      rod(c.r, c.length + 10)(d);
      Tried t;
      const bool tried = threadIt(d, wallOf(d, c.r), c.pitch, c.length, true, t);
      threadByBooleansOnly(booleansOnly);
      if (!tried || !t.ok) {
        check(false, std::string(c.what) + ": threaded");
        continue;
      }
      const TopoDS_Shape& s = d.body().shape();
      const Lay lay = layOf(t.axis, c.r, c.pitch, true, false, t.starts);
      const int turns = int(c.length / c.pitch);
      int wrong = 0, asked = 0;
      std::string which;
      const auto t0 = std::chrono::steady_clock::now();
      for (int k = 0; k + 1 < turns; k += c.every) {
        const gp_Pnt groove = inGroove(lay, k + 0.75), land = groove.Translated(lay.D * (lay.p / 2));
        if (stateAt(s, groove) != TopAbs_OUT) { ++wrong; which += " the groove of turn " + std::to_string(k) + " taken for material;"; }
        if (stateAt(s, land) != TopAbs_IN) { ++wrong; which += " the land of turn " + std::to_string(k) + " taken for none;"; }
        asked += 2;
      }
      const double each = seconds(t0) / asked;
      std::printf("   %s (made by route %d): %d of %d places wrongly placed, %.3f s a place%s%s\n", c.what, t.route, wrong, asked, each, which.empty() ? "" : ":", which.c_str());
      check(wrong == 0, std::string(c.what) + ": the kernel knows groove from land all along it (" + std::to_string(wrong) + " of " + std::to_string(asked) + " places wrong)");
    }
  }

  std::printf("\n-- awkward things done to a thread afterwards\n");
  {
    const double R = 5;
    // A rod threaded from its tip: 30 long with 20 of thread (thirteen
    // turns, and a plain end), with 6 (four turns) or with the whole of it
    // threaded; or 70 long with 60 of thread (forty turns). Each under a
    // number of its own, so that it is cut once and after that remembered.
    std::map<double, int> numbers;
    const auto heightFor = [](double length) { return length > 25 ? 70.0 : 30.0; };
    auto threadedRod = [&](Document& d, double length) {
      if (!numbers.count(length)) numbers[length] = ++number;
      numbered(d, numbers[length]);
      d.transact("rod", [&] { d.addCylinderOp(gp_Pnt(), gp_Dir(0, 0, 1), R, heightFor(length), 0); });
      const ElementKey wall = wallOf(d, R);
      return d.transact("thread", [&] { d.addThread(wall, 1.5, length, true, true, "custom"); }).ok;
    };
    struct Then {
      std::string what;
      double length;
      std::function<void(Document&)> act;
      int solids;                                           // how many it leaves; 0: one or two
      std::function<bool(double, double)> right;            // whether the volume it added is right, given what there was
      bool mayRefuse;                                       // a clean "no" is an answer; a broken part never is
    };
    const auto topOf = [](Document& d, double height) { return flatAt(d, gp_Pnt(0, 0, height), gp_Dir(0, 0, 1)); };
    const auto between = [](double lo, double hi) { return [lo, hi](double change, double) { return change > lo && change < hi; }; };
    const auto twice = [](double change, double before) { return std::fabs(change - before) < 0.5; };
    const std::vector<Then> thens = {
      {"a round on the edge of the plain end", 20, [&](Document& d) { d.addFilletByKeys(circlesAt(d, R, gp_Pnt(0, 0, 30)), 0.5, false); }, 1, between(-2.0, -1.3), false},
      {"a hole drilled into the plain end", 20, [&](Document& d) { d.addHole(topOf(d, 30), Document::HoleType::Simple, 4, 5, 0, 0, 0, 0.5, 0.5, 0); }, 1,
       between(-M_PI * 20 - 0.1, -M_PI * 20 + 0.1), false},
      {"the threaded rod cut in two across the thread", 0, [](Document& d) { d.addSplitBody(gp_Pnt(0, 0, 14.3), gp_Dir(0, 0, 1), true); }, 2, between(-0.05, 0.05), false},
      {"the threaded rod cut off across the thread", 20, [](Document& d) { d.addSplitBody(gp_Pnt(0, 0, 14.3), gp_Dir(0, 0, 1), false); }, 1,
       [](double change, double before) { return change > -0.8 * before && change < -0.2 * before; }, false},
      {"two of it in a row", 20, [](Document& d) { d.addLinearPattern(gp_Dir(1, 0, 0), 20, 2); }, 2, twice, false},
      {"it mirrored", 20, [](Document& d) { d.addMirror(gp_Pnt(20, 0, 0), gp_Dir(1, 0, 0)); }, 0,
       [](double change, double before) { return std::fabs(change) < 0.5 || std::fabs(change - before) < 0.5; }, false},
      {"it made twice the size", 20, [](Document& d) { d.addScale(2, 2, 2); }, 1, [](double change, double before) { return std::fabs(change - 7 * before) < 1.0; }, false},
      {"it tipped over and moved", 20, [](Document& d) { d.addMoveEx(gp_Vec(10, 5, 3), gp_Dir(1, 1, 0), gp_Pnt(), 0.7, false); }, 1, between(-1e-3, 1e-3), false},
      {"the crest pulled in by 0.2 (four turns)", 6, [&](Document& d) { d.addOffsetFace(atTheMouth(d, up, R, Kind::Face).front(), -0.2); }, 1, between(-40, -2), true},
      {"a round of 0.1 along the sides of the groove's mouth (four turns)", 6, [&](Document& d) { d.addFilletByKeys(atTheMouth(d, up, R, Kind::Edge), 0.1, false); }, 1,
       between(-2, -0.001), true},
      // The same on forty turns: what the kernel's quick measure of a volume
      // makes of a long thread's faces is no measure (see ThreadBuilt), and
      // the features that check their work by it are these.
      {"forty turns: a hole drilled into the plain end", 60, [&](Document& d) { d.addHole(topOf(d, 70), Document::HoleType::Simple, 4, 5, 0, 0, 0, 0.5, 0.5, 0); }, 1,
       between(-M_PI * 20 - 0.1, -M_PI * 20 + 0.1), false},
      {"forty turns: the threaded rod cut in two across the thread", 60, [](Document& d) { d.addSplitBody(gp_Pnt(0, 0, 30.3), gp_Dir(0, 0, 1), true); }, 2, between(-0.05, 0.05), false},
      {"forty turns: two of it in a row", 60, [](Document& d) { d.addLinearPattern(gp_Dir(1, 0, 0), 20, 2); }, 2, twice, false},
      {"forty turns: a round on the edge of the plain end", 60, [&](Document& d) { d.addFilletByKeys(circlesAt(d, R, gp_Pnt(0, 0, 70)), 0.5, false); }, 1, between(-2.0, -1.3), false},
    };
    for (const Then& th : thens) {
      Document d;
      const bool threaded = threadedRod(d, th.length);
      const double before = d.body().volume();
      if (!threaded || atTheMouth(d, up, R, Kind::Face).empty()) {
        check(false, th.what + ": there is a thread to do it to");
        continue;
      }
      std::printf("   %s ...", th.what.c_str());
      const auto t0 = std::chrono::steady_clock::now();
      const auto rep = d.transact(th.what, [&] { th.act(d); });
      const double took = seconds(t0);
      const TopoDS_Shape& s = d.body().shape();
      const double change = d.body().volume() - before;
      std::printf(" %.2f s, %s, %.3f mm3 %s%s\n", took, rep.ok ? "done" : "refused", std::fabs(change), change < 0 ? "less" : "more", rep.ok ? "" : (" -- " + rep.error).c_str());
      if (!rep.ok) {
        check(th.mayRefuse && std::fabs(change) < 1e-9, th.what + ": " + (th.mayRefuse ? "refused, and the part left as it was" : "done (it was refused)"));
        continue;
      }
      check((th.solids ? solidsIn(s) == th.solids : solidsIn(s) == 1 || solidsIn(s) == 2) && BRepCheck_Analyzer(s).IsValid(),
            th.what + ": sound, and as many solids as it should leave (" + std::to_string(solidsIn(s)) + ")");
      check(th.right(change, before), th.what + ": of the volume it should have");
    }

    // Done to a thread made outright and to the same thread cut out with the
    // booleans, the one beside the other: whatever the kernel makes of the
    // one, it may not make worse of the other, nor take many times as long
    // over it. (Worse: a solid that is not what was asked for, handed back
    // as done; or a "no" where the other was done.)
    struct Both {
      std::string what;
      double length;
      std::function<void(Document&)> act;
      double least, most;                    // what it takes off the part, done right: between these
      bool timed = true;                     // whether how long it takes is held against it
    };
    const std::vector<Both> both = {
      // (An edge taken off takes material off: some, and no more than off a
      // rod with no thread on it.)
      {"a chamfer on the edge of the end the thread runs out of", 20, [&](Document& d) { d.addChamfer(circlesAt(d, R, gp_Pnt(0, 0, 0)), 0.5, false); }, 0.1, 3.8},
      {"a round on the edge of the end the thread runs out of", 20, [&](Document& d) { d.addFilletByKeys(circlesAt(d, R, gp_Pnt(0, 0, 0)), 0.5, false); }, 0.05, 2.0},
      // (Not timed. Neither thread can be hollowed: the kernel's offset
      // refuses both. On the thread cut out it gives up in ten or fifteen
      // seconds; on the one made outright -- four turns, so one face to a
      // flank whatever is done about long threads -- it runs until the
      // watchdog stops it at a minute. Making that refusal come sooner is a
      // matter for the shell, which could decline a part with a thread's
      // faces before it starts; nothing in the thread changes it. The times
      // are printed.)
      {"the rod hollowed from its plain end, a wall of 1 (four turns of thread)", 6, [&](Document& d) { d.addShell({topOf(d, 30)}, -1.0); }, 400, 2200, false},
      {"a box cut through forty turns of thread", 60, [](Document& d) { d.addBoxAt(-10, 2, 20, 20, 10, 10, 2 /* cut */); }, 114.5, 198.3},
    };
    for (const Both& b : both) {
      bool done[2] = {false, false}, wrong[2] = {false, false};
      double took[2] = {0, 0};
      for (int old = 0; old < 2; ++old) {
        threadByBooleansOnly(old == 1);
        Document d;
        numbered(d, ++number);
        d.transact("rod", [&] { d.addCylinderOp(gp_Pnt(), gp_Dir(0, 0, 1), R, heightFor(b.length), 0); });
        const ElementKey wall = wallOf(d, R);
        d.transact("thread", [&] { d.addThread(wall, 1.5, b.length, true, true, "custom"); });
        threadByBooleansOnly(booleansOnly);
        const double before = d.body().volume();
        std::printf("   %s, the thread %s ...", b.what.c_str(), old ? "cut out" : "made outright");
        const auto t0 = std::chrono::steady_clock::now();
        const auto rep = d.transact(b.what, [&] { b.act(d); });
        took[old] = seconds(t0);
        const double less = before - d.body().volume();
        done[old] = rep.ok;
        wrong[old] = rep.ok && !(less > b.least && less < b.most && solidsIn(d.body().shape()) == 1 && BRepCheck_Analyzer(d.body().shape()).IsValid());
        std::printf(" %s in %.2f s, %.3f mm3 less%s\n", rep.ok ? (wrong[old] ? "done, WRONG" : "done") : "refused", took[old], less, rep.ok ? "" : (" -- " + rep.error).c_str());
      }
      check(!wrong[0], b.what + ": on the thread made outright it is done right or not at all");
      check((done[0] && !wrong[0]) || !done[1] || wrong[1], b.what + ": done wherever it is done on the thread cut out");
      if (b.timed) check(took[0] < std::max(kBudget, 3 * took[1]), b.what + ": and in no more than three times as long (" + std::to_string(took[0]) + " s against " + std::to_string(took[1]) + ")");
    }

    // Cross holes drilled through forty turns of thread, here and there along
    // it and round it: each takes out more than it would of a rod turned
    // down to the thread's root, and less than of the bare rod.
    {
      const TopoDS_Shape bare = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(), gp_Dir(0, 0, 1)), R, 70).Shape();
      const TopoDS_Shape core = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(), gp_Dir(0, 0, 1)), R - depthOf(1.5), 70).Shape();
      int bad = 0;
      for (double z : {7.3, 21.9, 44.6, 55.2}) {
        Document d;
        threadedRod(d, 60);
        const double before = d.body().volume();
        const gp_Dir across(std::cos(z), std::sin(z), 0);
        const gp_Pnt from = gp_Pnt(0, 0, z).Translated(gp_Vec(across) * -10);
        const TopoDS_Shape tool = BRepPrimAPI_MakeCylinder(gp_Ax2(from, across), 1.5, 20).Shape();
        const auto t0 = std::chrono::steady_clock::now();
        const auto rep = d.transact("cross hole", [&] { d.addCylinderOp(from, across, 1.5, 20, 2 /* cut */); });
        const double took = seconds(t0), less = before - d.body().volume(), least = commonVolume(tool, core), most = commonVolume(tool, bare);
        const bool right = rep.ok && solidsIn(d.body().shape()) == 1 && BRepCheck_Analyzer(d.body().shape()).IsValid() && less > least - 1e-3 && less < most + 1e-3;
        std::printf("   a cross hole through forty turns, %.1f up: %s in %.2f s, %.3f mm3 less (between %.3f and %.3f is right)\n", z, rep.ok ? "done" : "refused", took, less, least, most);
        if (!right) ++bad;
      }
      check(bad == 0, "cross holes all along forty turns of thread: each one sound solid of the volume it should have (" + std::to_string(bad) + " of 4 not)");
    }

    // A second thread on a part that has a long one already: a stud with a
    // spigot, threaded the one first and then the other. The first thread's
    // faces are in the body the second is made in.
    for (int order = 0; order < 2; ++order) {
      Document d;
      numbered(d, ++number);
      d.transact("stud", [&] { d.addCylinderOp(gp_Pnt(), gp_Dir(0, 0, 1), 5, 60, 0); });
      d.transact("spigot", [&] { d.addCylinderOp(gp_Pnt(0, 0, 60), gp_Dir(0, 0, 1), 4, 12, 1 /* join */); });
      const double radii[2] = {order ? 4.0 : 5.0, order ? 5.0 : 4.0}, pitches[2] = {order ? 1.25 : 1.5, order ? 1.5 : 1.25};
      const double before = d.body().volume();
      double took[2] = {0, 0};
      int routes[2] = {0, 0};
      for (int i = 0; i < 2; ++i) {
        if (i == 1 && order == 0) {
          // What the thread made outright asks of the body it is given
          // before it makes anything (see beyond() and clear() in
          // ThreadBuilt), asked here of the stud with its forty turns: is
          // this place material, a dozen times; and how far is each of the
          // thread's three faces from a ring round the spigot.
          const TopoDS_Shape& stud = d.body().shape();
          auto t0 = std::chrono::steady_clock::now();
          for (int q = 0; q < 12; ++q) stateAt(stud, gp_Pnt(3.6 * std::cos(q), 3.6 * std::sin(q), 59.998));
          const double asking = seconds(t0);
          const TopoDS_Shape ring = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0, 0, 60.002), gp_Dir(0, 0, 1)), 4.26, 11.99).Shape();
          t0 = std::chrono::steady_clock::now();
          for (TopExp_Explorer x(stud, TopAbs_FACE); x.More(); x.Next())
            if (BRepAdaptor_Surface(TopoDS::Face(x.Current())).GetType() == GeomAbs_BSplineSurface) BRepExtrema_DistShapeShape apart(x.Current(), ring);
          std::printf("      (asked of the stud once it has its forty turns: whether twelve places are material, %.2f s; how far its thread's three faces are from a ring round the spigot, %.2f s)\n",
                      asking, seconds(t0));
        }
        Tried t;
        if (threadIt(d, wallOf(d, radii[i]), pitches[i], 0, true, t)) { took[i] = t.took; routes[i] = t.route; }
      }
      const TopoDS_Shape& s = d.body().shape();
      const double removed = before - d.body().volume(), want = grooveVolume(5, 1.5, 60, false) + grooveVolume(4, 1.25, 12, false);
      const std::string what = order ? "a stud's spigot threaded, then the stud (40 turns)" : "a stud threaded (40 turns), then its spigot";
      std::printf("   %s: routes %d and %d, %.2f s and %.2f s, %.3f mm3 removed (%.3f is exact)\n", what.c_str(), routes[0], routes[1], took[0], took[1], removed, want);
      check(routes[0] == 1 && routes[1] == 1, what + ": both made outright");
      check(solidsIn(s) == 1 && BRepCheck_Analyzer(s).IsValid() && std::fabs(removed - want) < 3e-3 * want, what + ": one sound solid, less by what the two grooves hold");
      // (The later of the two is slow for what it is: before it makes anything
      // the builder asks the kernel where the body is, and the kernel is slow
      // to say of a body that already carries forty turns of thread. It is
      // held to what cutting it out with the booleans costs, not to a second;
      // not asking at all is still to be done.)
      check(took[0] < kBudget && took[1] < 6.0, what + ": the first in about a second, the other in a few (" + std::to_string(took[0]) + " and " + std::to_string(took[1]) + " s)");
      if (order) continue;
      // The same stud and spigot with the booleans alone, for what the
      // second thread cost when every thread was cut out.
      threadByBooleansOnly(true);
      Document o;
      numbered(o, ++number);
      o.transact("stud", [&] { o.addCylinderOp(gp_Pnt(), gp_Dir(0, 0, 1), 5, 60, 0); });
      o.transact("spigot", [&] { o.addCylinderOp(gp_Pnt(0, 0, 60), gp_Dir(0, 0, 1), 4, 12, 1 /* join */); });
      Tried first, second;
      threadIt(o, wallOf(o, 5), 1.5, 0, true, first);
      threadIt(o, wallOf(o, 4), 1.25, 0, true, second);
      threadByBooleansOnly(booleansOnly);
      std::printf("      (with the booleans alone: %s and %s, %.2f s and %.2f s)\n", first.ok ? "cut" : "refused", second.ok ? "cut" : "refused", first.took, second.took);
      check(!second.ok || took[1] < std::max(kBudget, 3 * second.took),
            what + ": the spigot's thread in no more than three times what it took cut out (" + std::to_string(took[1]) + " s against " + std::to_string(second.took) + ")");
    }
  }

  std::printf("\n-- long threads as triangles\n");
  {
    // At the fineness the viewport draws at (0.02 and 0.08, as Viewport.cpp
    // has them) and at the fineness meshOf() uses. A thread is drawn the
    // moment it is made and again whenever the design is built: how long the
    // triangles take is how long the person waits.
    // (`old`: the thread cut out with the booleans, a face to the turn, to
    // set beside the one made outright: what the same thread cost to draw
    // before, and how true its triangles were.)
    struct Fineness { const char* what; double r, pitch, length, deflection, angle; bool old; };
    const Fineness all[] = {
      {"M10 x 1.5, 13 turns, as fine as it is drawn", 5, 1.5, 20, 0.02, 0.08, false},
      {"M10 x 1.5, 20 turns, as fine as it is drawn", 5, 1.5, 30, 0.02, 0.08, false},
      {"M10 x 1.5, 40 turns, as fine as it is drawn", 5, 1.5, 60, 0.02, 0.08, false},
      {"M10 x 1.5, 40 turns cut out with the booleans, as fine as it is drawn", 5, 1.5, 60, 0.02, 0.08, true},
      {"M6 x 1, 100 turns, as fine as this test meshes", 3, 1.0, 100, 0.02, 0.3, false},
      {"M6 x 1, 100 turns, as fine as it is drawn", 3, 1.0, 100, 0.02, 0.08, false},
      {"M10 x 1.5, 40 turns, finer than it is drawn", 5, 1.5, 60, 0.01, 0.05, false},
    };
    for (const Fineness& f : all) {
      threadByBooleansOnly(f.old);
      Document d;
      numbered(d, ++number);
      d.transact("rod", [&] { d.addCylinderOp(gp_Pnt(), gp_Dir(0, 0, 1), f.r, f.length + 10, 0); });
      const ElementKey wall = wallOf(d, f.r);
      const bool ok = d.transact("thread", [&] { d.addThread(wall, f.pitch, f.length, true, true, "custom"); }).ok;
      const int route = threadRouteTaken();
      threadByBooleansOnly(booleansOnly);
      std::printf("   %s ...", f.what);
      const Kept kept = keptBy(d.body().shape(), layOf(up, f.r, f.pitch, true, false, 0), f.deflection, f.angle);
      const Drawn& m = kept.drawn;
      std::printf(" %d triangles in %.2f s, their area within %.3f%% of each face's, the furthest of them %.4f mm off the thread; %d of %d faces keep the triangles they came with, %d edges not corner to corner\n",
                  m.triangles, m.took, 100 * m.worst, m.strays, kept.same, kept.faces, kept.cracks);
      check(ok && route == (f.old ? 2 : 1) && m.every, std::string(f.what) + ": every face is given triangles");
      // The thread made outright comes with the triangles of its flanks and
      // its crest, in all their stretches: the mesher is to keep those very
      // ones, make the rest to meet them corner to corner, and so be done in
      // well under a second; and they are to lie on the thread.
      if (!f.old) {
        const int stretches = stretchesOf(f.length / f.pitch);
        check(kept.faces == 3 * stretches && kept.same == kept.faces, std::string(f.what) + ": the flanks and the crest keep the triangles they were made with (" +
                                                                      std::to_string(kept.same) + " of " + std::to_string(kept.faces) + " faces)");
        check(kept.cracks == 0, std::string(f.what) + ": every edge has the same corners on both the faces it lies between (" + std::to_string(kept.cracks) + " have not)");
        check(m.took < 1.0 && m.worst < 0.002 && m.strays < 0.01, std::string(f.what) + ": in under a second, the triangles' area within 0.2% of each face's and none 0.01 mm off the thread");
      }
      check(m.worst < 0.01, std::string(f.what) + ": on no face is their area a percent from the face's own (" + std::to_string(100 * m.worst) + "% at worst)");
      check(m.strays < 3 * f.deflection, std::string(f.what) + ": no triangle stands off the thread by three times the fineness asked (" + std::to_string(m.strays) + " mm at worst, " +
                                         std::to_string(f.deflection) + " asked)");
      check(m.took < kBudget, std::string(f.what) + ": drawn without a wait (" + std::to_string(m.took) + " s)");
    }
    // And how it goes with the length of the thread, as fine as it is drawn:
    // which lengths come out true is not something a person can know before
    // threading a bolt.
    {
      std::string untrue;
      for (int turns : {10, 16, 19, 21, 25, 30}) {
        Document d;
        numbered(d, ++number);
        d.transact("rod", [&] { d.addCylinderOp(gp_Pnt(), gp_Dir(0, 0, 1), 5, 1.5 * turns + 10, 0); });
        const ElementKey wall = wallOf(d, 5);
        d.transact("thread", [&] { d.addThread(wall, 1.5, 1.5 * turns, true, true, "custom"); });
        const Drawn m = drawnAs(d.body().shape(), layOf(up, 5, 1.5, true, false, 0), 0.02, 0.08);
        std::printf("   M10 x 1.5, %d turns: %d triangles in %.2f s, their area within %.3f%% of each face's, the furthest of them %.3f mm off the thread\n", turns, m.triangles, m.took,
                    100 * m.worst, m.strays);
        // (Five times the fineness asked, here: at three, lengths that are
        // only a little out would be counted with the ones that are not the
        // thread at all.)
        if (!m.every || m.worst >= 0.01 || m.strays >= 0.1) untrue += std::to_string(turns) + " ";
      }
      check(untrue.empty(), "M10 x 1.5 of 10, 16, 19, 21, 25 and 30 turns: drawn true at every length (not at " + untrue + "turns)");
    }
  }

  std::printf("\n-- names, on more than a plain bolt\n");
  {
    struct Named {
      std::string what;
      std::function<void(Document&)> build;
      double R, length, another;                 // the thread, and another length to cut between the two builds of it
      bool rightHand;
    };
    const std::vector<Named> all = {
      {"a bolt with a head, threaded whole", [](Document& d) { bolt(d, 5, 30); }, 5, 0, 18, true},
      {"a through hole", through, 4.25, 0, 12, true},
      {"a blind hole threaded part of the way, left-hand", blind, 4.25, 9, 6, false},
      {"a padded cylinder with its seam 2.9 round, threaded in part", [](Document& d) { padded(d, 5, 30, 2.9); }, 5, 20, 24, true},
      {"a padded cylinder with its seam 0.4 round, threaded whole", [](Document& d) { padded(d, 5, 30, 0.4); }, 5, 0, 15, true},
    };
    for (const Named& c : all) {
      const int same = ++number;
      Body base;
      ElementKey wall;
      auto made = [&](Document& d, double length, bool keep) {
        numbered(d, same);
        c.build(d);
        if (keep) base = d.body();
        wall = wallOf(d, c.R);
        return d.transact("thread", [&] { d.addThread(wall, 1.5, length, c.rightHand, true, "custom"); }).ok;
      };
      // The same thread twice, with another cut between under the same
      // feature's number so that the second is made and not remembered.
      Document one, other, two;
      const bool ok = made(one, c.length, true);
      const int route = threadRouteTaken();
      made(other, c.another, false);
      const bool again = made(two, c.length, false);
      const auto a = placesOf(one.body()), b = placesOf(two.body());
      int moved = 0;
      for (const auto& [name, at] : a) {
        const auto it = b.find(name);
        if (it == b.end() || it->second.Distance(at) > 1e-6) ++moved;
      }
      check(ok && again && route == 1 && a.size() == b.size() && moved == 0,
            c.what + ": built twice, every name is there both times and leads to the same face, edge or corner (" + std::to_string(a.size()) + " names, " + std::to_string(moved) + " astray)");
      std::string which;
      const int unnamed = unnamedIn(one.body(), &which);
      // (And how the part stood before it was threaded, and stands threaded
      // with the booleans alone: the thread made outright is to leave no
      // more cells without a name than there were, or than they leave.)
      threadByBooleansOnly(true);
      Document cut;
      numbered(cut, ++number);
      c.build(cut);
      const ElementKey cutWall = wallOf(cut, c.R);
      const bool cutOk = cut.transact("thread", [&] { cut.addThread(cutWall, 1.5, c.length, c.rightHand, true, "custom"); }).ok;
      threadByBooleansOnly(booleansOnly);
      std::printf("   %s: without a name of their own, %d cells before the thread, %d after it made outright, %d after it cut out%s%s\n", c.what.c_str(), unnamedIn(base), unnamed,
                  cutOk ? unnamedIn(cut.body()) : -1, which.empty() ? "" : ": ", which.c_str());
      check(ok && unnamed == 0, c.what + ": every face, edge and corner has a name that leads to it alone (" + std::to_string(unnamed) + " have not)");
      // The faces the thread did not make keep the names they had: each name
      // of the part before leads, after, to a face of the same kind in the
      // same place (a flat end the groove runs out through is the same
      // plane still, with another outline).
      int lost = 0, faces = 0;
      for (const auto& k : base.keys()) {
        if (k.kind != Kind::Face || k == wall) continue;
        const Resolved was = base.resolve(k);
        if (was.conf != Confidence::Exact || was.shapes.empty()) continue;
        ++faces;
        const Resolved is = one.body().resolve(k);
        if (is.conf != Confidence::Exact || is.shapes.size() != 1) { ++lost; continue; }
        BRepAdaptor_Surface before(TopoDS::Face(was.one())), after(TopoDS::Face(is.one()));
        if (before.GetType() != after.GetType()) { ++lost; continue; }
        if (before.GetType() == GeomAbs_Plane) {
          if (after.Plane().Distance(before.Plane().Location()) > 1e-7 || !after.Plane().Axis().IsParallel(before.Plane().Axis(), 1e-9)) ++lost;
        } else {
          GProp_GProps g0, g1;
          BRepGProp::SurfaceProperties(was.one(), g0);
          BRepGProp::SurfaceProperties(is.one(), g1);
          if (g0.CentreOfMass().Distance(g1.CentreOfMass()) > 1e-6) ++lost;
        }
      }
      check(ok && faces > 0 && lost == 0, c.what + ": the faces it had keep their names (" + std::to_string(lost) + " of " + std::to_string(faces) + " do not)");
    }
  }

  std::printf("\n-- undone, done again and changed\n");
  {
    Document d;
    numbered(d, ++number);
    d.transact("rod", [&] { d.addCylinderOp(gp_Pnt(), gp_Dir(0, 0, 1), 5, 30, 0); });
    const ElementKey wall = wallOf(d, 5);
    const double bare = d.body().volume();
    FeatureId thread = 0;
    d.transact("thread", [&] { thread = d.addThread(wall, 1.5, 20, true, true, "custom"); });
    const double threaded = d.body().volume();
    // (Whether it has the two flanks a thread of that pitch and length has:
    // in as many stretches each as it should.)
    const auto flanksNow = [&](double pitch, double length) {
      return int(anatomyOf(d.body().shape(), up, 5, 5 - depthOf(pitch), 0, length).flanks.size()) == 2 * stretchesOf(length / pitch) ? 2 : 0;
    };
    const auto grooveIs = [&](double pitch, bool rightHand) {
      const Lay lay = layOf(up, 5, pitch, rightHand, false, 0), other = layOf(up, 5, pitch, !rightHand, false, 0);
      return stateAt(d.body().shape(), inGroove(lay, 0.75)) == TopAbs_OUT && stateAt(d.body().shape(), inGroove(other, 0.75)) == TopAbs_IN;
    };
    d.undo();
    check(std::fabs(d.body().volume() - bare) < 1e-6 && countOf(d.body().shape(), TopAbs_FACE) == 3, "undone, the rod is the bare rod");
    d.redo();
    check(std::fabs(d.body().volume() - threaded) < 1e-6 && flanksNow(1.5, 20) == 2 && grooveIs(1.5, true), "done again, it is the thread it was");
    // Each change to the thread itself is another thread, and has to be cut:
    // the one remembered is not it.
    auto rep = d.transact("finer", [&] { d.feature(thread)->setP("pitch", 1.0); });
    double removed = bare - d.body().volume(), want = grooveVolume(5, 1.0, 20, false);
    check(rep.ok && threadRouteTaken() == 1 && std::fabs(removed - want) < 3e-3 * want && flanksNow(1.0, 20) == 2, "a finer pitch: the thread of that pitch (" + std::to_string(removed) + " mm3 removed, " + std::to_string(want) + " is exact)");
    rep = d.transact("left-hand", [&] { d.feature(thread)->setP("right", 0); });
    check(rep.ok && grooveIs(1.0, false) && std::fabs(bare - d.body().volume() - want) < 3e-3 * want, "made left-hand: the groove is where a left-hand thread has it");
    rep = d.transact("shorter", [&] { d.feature(thread)->setP("length", 9); });
    removed = bare - d.body().volume();
    want = grooveVolume(5, 1.0, 9, false);
    check(rep.ok && std::fabs(removed - want) < 3e-3 * want && flanksNow(1.0, 9) == 2, "made shorter: the thread of that length (" + std::to_string(removed) + " mm3 removed, " + std::to_string(want) + " is exact)");
    d.undo();
    d.undo();
    d.undo();
    check(std::fabs(d.body().volume() - threaded) < 1e-6 && flanksNow(1.5, 20) == 2 && grooveIs(1.5, true), "the three changes undone: the first thread again, right-hand");
  }
}

// What the kernel makes of a threaded rod as its thread gets longer: whether
// it knows groove from land (asked at 96 places spread along the thread and
// round it), how long it takes to say, how long a box cut, a block joined on
// and a cross hole take and whether each comes out sound and of a volume
// that can be right, and what the kernel's own mesher makes of the part once
// the cross hole is through it -- a face that a later feature has cut has
// lost whatever triangles it was given, and is meshed by the kernel. Run by
// itself with "m". As things stand it shows what a thread in stretches
// comes to. With the number of turns the thread puts in one face
// (kTurnsToAFace in ThreadBuilt) set out of the way, it is the measurement
// that number was chosen by -- one face of 8, 12, 16, 20, 30 and 40 turns --
// and what to run again before the number is changed.
static void measured(int& number) {
  const Axis up{gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)};
  const double R = 5, pitch = 1.5;
  std::printf("\n-- what the kernel makes of a thread, by its length\n");
  for (int turns : {8, 12, 13, 20, 40, 100}) {
    const double length = pitch * turns;
    const int same = ++number;
    auto threaded = [&](Document& d) {
      numbered(d, same);
      d.transact("rod", [&] { d.addCylinderOp(gp_Pnt(), gp_Dir(0, 0, 1), R, length + 10, 0); });
      const ElementKey wall = wallOf(d, R);
      return d.transact("thread", [&] { d.addThread(wall, pitch, length, true, true, "custom"); }).ok && threadRouteTaken() == 1;
    };
    const Lay lay = layOf(up, R, pitch, true, false, 0);
    Document d;
    if (!threaded(d)) {
      check(false, std::to_string(turns) + " turns: made outright");
      continue;
    }
    const Anatomy a = anatomyOf(d.body().shape(), up, R, lay.Rr, 0, length);
    // As it is drawn: the thread's faces come with their triangles, and the
    // mesher has the rest to do.
    const Kept kept = keptBy(d.body().shape(), lay, 0.02, 0.08);
    std::printf("   %3d turns as it is drawn: %d triangles in %.3f s, their area within %.3f%% of each face's, the furthest %.4f mm off the thread; %d of the thread's %d faces keep the triangles they came with, %d edges do not meet corner to corner\n",
                turns, kept.drawn.triangles, kept.drawn.took, 100 * kept.drawn.worst, kept.drawn.strays, kept.same, kept.faces, kept.cracks);
    check(kept.drawn.every && kept.same == kept.faces && kept.faces == int(a.flanks.size() + a.crests.size()) && kept.cracks == 0,
          std::to_string(turns) + " turns: the mesher keeps the triangles the thread's faces came with, and the faces meet corner to corner");
    check(kept.drawn.took < 1.0 && kept.drawn.worst < 0.002 && kept.drawn.strays < 0.01,
          std::to_string(turns) + " turns: drawn in under a second, the triangles' area within 0.2% of each face's and none 0.01 mm off the thread");
    int wrong = 0, asked = 0;
    auto t0 = std::chrono::steady_clock::now();
    for (int i = 0; i < 48; ++i) {
      const gp_Pnt groove = inGroove(lay, 0.6 + (turns - 1.2) * i / 47.0), land = groove.Translated(lay.D * (lay.p / 2));
      if (stateAt(d.body().shape(), groove) != TopAbs_OUT) ++wrong;
      if (stateAt(d.body().shape(), land) != TopAbs_IN) ++wrong;
      asked += 2;
    }
    const double each = seconds(t0) / asked;
    std::printf("   %3d turns (%zu flank faces, %zu crest): %d of %d places wrongly placed, %.3f s a place\n", turns, a.flanks.size(), a.crests.size(), wrong, asked, each);
    check(wrong == 0, std::to_string(turns) + " turns: the kernel knows groove from land all along it (" + std::to_string(wrong) + " of " + std::to_string(asked) + " places wrong)");
    const TopoDS_Shape bare = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(), gp_Dir(0, 0, 1)), R, length + 10).Shape();
    const TopoDS_Shape core = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(), gp_Dir(0, 0, 1)), lay.Rr, length + 10).Shape();
    const double mid = length / 2;
    struct After {
      const char* what;
      TopoDS_Shape tool;
      bool adds;
      std::function<void(Document&)> act;
    };
    const After afters[] = {
      {"a box cut", BRepPrimAPI_MakeBox(gp_Pnt(-10, 2, mid - 3), 20, 10, 6).Shape(), false, [&](Document& x) { x.addBoxAt(-10, 2, mid - 3, 20, 10, 6, 2 /* cut */); }},
      {"a block joined on", BRepPrimAPI_MakeBox(gp_Pnt(2, -4, mid - 3), 10, 8, 6).Shape(), true, [&](Document& x) { x.addBoxAt(2, -4, mid - 3, 10, 8, 6, 1 /* join */); }},
      {"a cross hole", BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(-10, 0, mid), gp_Dir(1, 0, 0)), 1.5, 20).Shape(), false,
       [&](Document& x) { x.addCylinderOp(gp_Pnt(-10, 0, mid), gp_Dir(1, 0, 0), 1.5, 20, 2 /* cut */); }},
    };
    for (const After& af : afters) {
      Document x;
      threaded(x);
      const double before = x.body().volume();
      t0 = std::chrono::steady_clock::now();
      const auto rep = x.transact(af.what, [&] { af.act(x); });
      const double took = seconds(t0), change = rep.ok ? std::fabs(x.body().volume() - before) : 0;
      const double most = commonVolume(af.tool, bare), least = commonVolume(af.tool, core), tool = volumeOf(af.tool);
      const double lo = af.adds ? tool - most : least, hi = af.adds ? tool - least : most;
      const bool right = rep.ok && solidsIn(x.body().shape()) == 1 && BRepCheck_Analyzer(x.body().shape()).IsValid() && change > lo - 1e-3 && change < hi + 1e-3;
      std::printf("      %s: %.2f s, %s\n", af.what, took, right ? "sound and of a volume that can be right" : rep.ok ? "WRONG" : "refused");
      check(right, std::to_string(turns) + " turns, " + af.what + ": one sound solid of the volume it should have");
      if (rep.ok && !std::strcmp(af.what, "a cross hole")) {
        // The faces the hole went through have no triangles now but the
        // kernel's own.
        const Drawn m = drawnAs(x.body().shape(), lay, 0.02, 0.08, true);
        std::printf("      and the part with the cross hole, meshed by the kernel: %d triangles in %.2f s, their area within %.3f%% of each face's, the furthest %.3f mm off the thread\n",
                    m.triangles, m.took, 100 * m.worst, m.strays);
        check(m.every && m.worst < 0.01 && m.strays < 0.06, std::to_string(turns) + " turns with a cross hole: the kernel's own triangles are true");
      }
    }
  }
}

int main(int argc, char** argv) {
  // "b": every thread cut the old way, to look at the one beside the other.
  if (argc > 1 && !std::strcmp(argv[1], "b")) threadByBooleansOnly(true);
  setvbuf(stdout, nullptr, _IONBF, 0);
  std::printf("screw threads\n");
  quiet = argc > 1 && !std::strcmp(argv[1], "q");
  // "a": the awkward cases by themselves (see awkward()).
  if (argc > 1 && !std::strcmp(argv[1], "a")) {
    int from = 100;
    awkward(from, false);
    std::printf("\n%s (%d failure%s)\n", failures ? "FAILED" : "PASSED", failures, failures == 1 ? "" : "s");
    return failures ? 1 : 0;
  }
  // "m": the measurements by the thread's length, by themselves (see measured()).
  if (argc > 1 && !std::strcmp(argv[1], "m")) {
    int from = 500;
    measured(from);
    std::printf("\n%s (%d failure%s)\n", failures ? "FAILED" : "PASSED", failures, failures == 1 ? "" : "s");
    return failures ? 1 : 0;
  }
  const Axis up{gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)};
  std::vector<Case> cases;
  cases.push_back({"M10 x 1.5, the whole of a 12 long cylinder (8 turns)", [](Document& d) { padded(d, 5, 12, 0); }, 5, 1.5, 0, true, false, 2});
  cases.push_back({"M10 x 1.5, 9 long on a 20 long cylinder (6 turns)", [](Document& d) { padded(d, 5, 20, 0); }, 5, 1.5, 9, true, false, 4});
  cases.push_back({"a padded cylinder, threaded whole", [](Document& d) { padded(d, 5, 30, 0); }, 5, 1.5, 0, true, false, 2});
  cases.push_back({"a padded cylinder, threaded in part", [](Document& d) { padded(d, 5, 30, 0); }, 5, 1.5, 20, true, false, 4});
  cases.push_back({"a shank from a flat tip to a head, whole", [](Document& d) { bolt(d, 5, 30); }, 5, 1.5, 0});
  cases.push_back({"a shank from a flat tip, stopping short of the head", [](Document& d) { bolt(d, 5, 30); }, 5, 1.5, 21});
  cases.push_back({"the same, a fraction of a turn longer", [](Document& d) { bolt(d, 5, 30); }, 5, 1.5, 21.4});
  cases.push_back({"a bolt with a chamfered tip", [](Document& d) {
                     bolt(d, 5, 30);
                     // The edge round the tip: the one circle of the shank's radius at z = 0.
                     std::vector<ElementKey> tip;
                     for (const auto& k : d.body().keys()) {
                       if (k.kind != Kind::Edge) continue;
                       const Resolved res = d.body().resolve(k);
                       if (res.shapes.empty()) continue;
                       BRepAdaptor_Curve c(TopoDS::Edge(res.one()));
                       if (c.GetType() == GeomAbs_Circle && std::fabs(c.Circle().Radius() - 5) < 1e-6 && std::fabs(c.Circle().Location().Z()) < 1e-6) tip.push_back(k);
                     }
                     d.transact("chamfer", [&] { d.addChamfer(tip, 1.0, false); });
                   }, 5, 1.5, 0});
  cases.push_back({"a through hole", [](Document& d) {
                     d.transact("block", [&] { d.addBox(30, 30, 20, gp_Pnt(-15, -15, 0)); });
                     d.transact("hole", [&] { d.addCylinderOp(gp_Pnt(0, 0, -1), gp_Dir(0, 0, 1), 4.25, 22, 2 /* cut */); });
                   }, 4.25, 1.5, 0, true, true});
  // (Drilled downwards, so the thread starts at the mouth of the hole.)
  const auto blind = [](Document& d) {
    d.transact("block", [&] { d.addBox(30, 30, 20, gp_Pnt(-15, -15, 0)); });
    d.transact("hole", [&] { d.addCylinderOp(gp_Pnt(0, 0, 21), gp_Dir(0, 0, -1), 4.25, 15, 2 /* cut */); });
  };
  cases.push_back({"a blind hole, to the bottom", blind, 4.25, 1.5, 0, true, true});
  cases.push_back({"a blind hole, part of the way down", blind, 4.25, 1.5, 9, true, true});
  cases.push_back({"a left-hand thread, whole", [](Document& d) { padded(d, 5, 30, 0); }, 5, 1.5, 0, false, false, 2});
  cases.push_back({"a left-hand thread, in part", [](Document& d) { padded(d, 5, 30, 0); }, 5, 1.5, 20, false, false, 4});
  cases.push_back({"a left-hand thread in a blind hole", blind, 4.25, 1.5, 9, false, true});
  for (double seam : {0.4, 1.3, 2.9, 4.4, 5.9}) {
    char name[80];
    std::snprintf(name, sizeof name, "the seam %.1f round, threaded in part", seam);
    cases.push_back({name, [seam](Document& d) { padded(d, 5, 30, seam); }, 5, 1.5, 20, true, false, 4});
    std::snprintf(name, sizeof name, "the seam %.1f round, threaded whole", seam);
    cases.push_back({name, [seam](Document& d) { padded(d, 5, 30, seam); }, 5, 1.5, 0, true, false, 2});
  }
  cases.push_back({"M10 x 1.5, 60 long (40 turns)", [](Document& d) { d.transact("bolt", [&] { d.addCylinderOp(gp_Pnt(), gp_Dir(0, 0, 1), 5, 70, 0); }); },
                   5, 1.5, 60, true, false, 4});
  cases.push_back({"M6 x 1, 50 long (50 turns)", [](Document& d) { d.transact("bolt", [&] { d.addCylinderOp(gp_Pnt(), gp_Dir(0, 0, 1), 3, 60, 0); }); },
                   3, 1.0, 50, true, false, 4});
  cases.push_back({"M30 x 3.5, the whole of a 40 long stud (11 turns)", [](Document& d) { d.transact("stud", [&] { d.addCylinderOp(gp_Pnt(), gp_Dir(0, 0, 1), 15, 40, 0); }); },
                   15, 3.5, 0, true, false, 2});
  cases.push_back({"M10 x 1.5, one turn and a bit", [](Document& d) { d.transact("bolt", [&] { d.addCylinderOp(gp_Pnt(), gp_Dir(0, 0, 1), 5, 10, 0); }); },
                   5, 1.5, 1.7, true, false, 4});

  std::printf("\n-- the thread that was asked for, made outright\n");
  struct Row { std::string what; int route; double took; };
  std::vector<Row> rows;
  int number = 0;
  for (const Case& c : cases) {
    Document d;
    numbered(d, ++number);
    c.build(d);
    const double before = d.body().volume();
    const int solids = solidsIn(d.body().shape());
    const ElementKey wall = wallOf(d, c.R);
    double starts = 0, extent = 0;
    const Axis axis = axisOf(d, wall, starts, extent);
    const double runs = c.length > 0 ? std::min(c.length, extent) : extent;
    const auto t0 = std::chrono::steady_clock::now();
    const auto rep = d.transact("thread", [&] { d.addThread(wall, c.pitch, c.length, c.rightHand, true, "custom"); });
    const double took = seconds(t0);
    const int route = threadRouteTaken();
    rows.push_back({c.what, route, took});
    const TopoDS_Shape& s = d.body().shape();
    const double removed = rep.ok ? before - d.body().volume() : 0, want = grooveVolume(c.R, c.pitch, runs, c.internal);
    const double Rr = c.internal ? c.R + depthOf(c.pitch) : c.R - depthOf(c.pitch);
    const Anatomy a = anatomyOf(s, axis, c.R, Rr, starts, starts + runs);
    std::printf("   %s: %.2f s, route %d, %d faces %d edges, %.3f mm3 removed (%.3f is exact)\n", c.what.c_str(), took, route,
                countOf(s, TopAbs_FACE), countOf(s, TopAbs_EDGE), removed, want);
    check(rep.ok && solidsIn(s) == solids && BRepCheck_Analyzer(s).IsValid(), c.what + ": cut, as many sound solids as before" + (rep.ok ? "" : " (" + rep.error + ")"));
    check(rep.ok && std::fabs(removed - want) < 3e-3 * want, c.what + ": less by what the groove holds, to 0.3% (" + std::to_string(100 * (removed / want - 1)) + "% out)");
    check(route == 1, c.what + ": made outright, not cut out");
    check(took < kBudget, c.what + ": in " + std::to_string(took) + " s");
    if (route != 1) continue;
    // (A thread of more than twelve turns has each flank and the crest in
    // stretches, with a joint that is no edge of the part between one and
    // the next: see Anatomy.)
    const int stretches = stretchesOf(runs / c.pitch);
    check(a.asMeant(runs / c.pitch), c.what + ": two flanks and one crest, each in " + std::to_string(stretches) + " (" + a.counted() + ")");
    if (c.faces) {
      const int others = countOf(s, TopAbs_FACE) - int(a.flanks.size() + a.crests.size());
      check(others == c.faces, c.what + ": and " + std::to_string(c.faces) + " other faces (" + std::to_string(others) + ": " + std::to_string(countOf(s, TopAbs_FACE)) + " in all)");
    }
    // (A flank in one piece has four sides. The stretches of one between
    // them reach the length of the thread, each joint being in the reach of
    // the stretch either side of it: half the mouth's width along the axis.)
    bool fourSided = true;
    double reached = 0;
    std::string reaches;
    for (const TopoDS_Face& f : a.flanks) {
      const double r = reachOf(f, axis);
      reached += r;
      fourSided = fourSided && (stretches > 1 || countOf(f, TopAbs_EDGE) == 4);
      reaches += (reaches.empty() ? "" : ", ") + std::to_string(r);
    }
    check(!a.flanks.empty() && std::fabs(reached - 2 * runs - (stretches - 1) * mouthOf(c.pitch)) < 2 * c.pitch,
          c.what + ": each flank reaches the length of the thread, " + std::to_string(runs) + " (" + reaches + ")");
    // Where one turn goes into the next -- where the booleans leave an edge --
    // each of the three surfaces goes on with its direction and its bend
    // unbroken: twice differentiable in its own parameters, with turns in it
    // to be so across.
    bool smooth = true;
    int meetings = 0;
    for (const std::vector<TopoDS_Face>* faces : {&a.flanks, &a.crests})
      for (const TopoDS_Face& f : *faces) {
        const Handle(Geom_BSplineSurface) surface = Handle(Geom_BSplineSurface)::DownCast(BRep_Tool::Surface(f));
        smooth = smooth && !surface.IsNull() && surface->IsCNu(2) && surface->IsCNv(2);
        if (!surface.IsNull()) meetings = std::max(meetings, std::max(surface->NbUKnots(), surface->NbVKnots()) - 2);
      }
    check(smooth && meetings + 1 >= int(runs / c.pitch / stretches), c.what + ": the flanks and the crest are C2 across all " + std::to_string(meetings) + " places one turn meets the next");
    check(fourSided && a.across == 4 && a.acrossAtEnds,
          c.what + ": nothing crosses a flank but the spiral at each end of it (" + std::to_string(a.across) + " edges from mouth to root)");
    // (The crest's stretches between them run the length of the thread, each
    // joint -- straight up the axis from one side of the mouth to the other,
    // which is what the groove leaves of the pitch -- being in two of them.)
    double off = 0, ran = 0;
    int offAt = 0;
    for (const TopoDS_Face& f : a.crests) {
      int sampled = 0;
      off = std::max(off, offRadius(f, axis, c.R, sampled));
      offAt += sampled;
      ran += reachOf(f, axis);
    }
    check(offAt > 1000 && off < 1e-6, c.what + ": the crest is on the cylinder (" + std::to_string(off * 1e6) + " micron off at worst, at " + std::to_string(offAt) + " places)");
    check(std::fabs(ran - runs - (stretches - 1) * (c.pitch - mouthOf(c.pitch))) < 1e-6, c.what + ": and runs the length of the thread");
  }
  std::printf("\n   which way each was made (1 outright, 2 cut out with the booleans), and how long it took:\n");
  for (const Row& r : rows) std::printf("     route %d  %6.2f s  %s\n", r.route, r.took, r.what.c_str());

  std::printf("\n-- faces by the stretch, not by the turn\n");
  {
    // Seven faces up to twelve turns: two flanks, the crest, the wall, the
    // plain stretch and the two flat ends. Beyond that the flanks and the
    // crest are in stretches (see Anatomy), three faces more for each
    // stretch more: forty turns are four stretches of ten and forty-eight
    // four of twelve, with the same faces, edges and corners -- which is to
    // say none for a turn, as the booleans leave one.
    int faces[4] = {0, 0, 0, 0}, edges[4] = {0, 0, 0, 0}, verts[4] = {0, 0, 0, 0}, i = 0;
    for (double length : {7.5, 18.0, 60.0, 72.0}) {
      Document d;
      numbered(d, ++number);
      d.transact("bolt", [&] { d.addCylinderOp(gp_Pnt(), gp_Dir(0, 0, 1), 5, 80, 0); });
      const ElementKey wall = wallOf(d, 5);
      d.transact("thread", [&] { d.addThread(wall, 1.5, length, true, true, "custom"); });
      faces[i] = countOf(d.body().shape(), TopAbs_FACE);
      edges[i] = countOf(d.body().shape(), TopAbs_EDGE);
      verts[i] = countOf(d.body().shape(), TopAbs_VERTEX);
      ++i;
    }
    std::printf("   5 turns: %d faces, %d edges, %d corners; 12 turns: %d, %d, %d; 40 turns: %d, %d, %d; 48 turns: %d, %d, %d\n", faces[0], edges[0], verts[0], faces[1], edges[1], verts[1],
                faces[2], edges[2], verts[2], faces[3], edges[3], verts[3]);
    check(faces[0] == 7 && faces[1] == 7 && edges[0] == edges[1] && verts[0] == verts[1], "up to twelve turns, the same seven faces whatever the number of turns, and the same edges and corners");
    check(faces[2] == 7 + 3 * 3 && faces[3] == faces[2] && edges[2] == edges[3] && verts[2] == verts[3],
          "forty turns and forty-eight are both in four stretches: sixteen faces, and the same edges and corners");
  }

  std::printf("\n-- made outright against cut out with the booleans\n");
  {
    GProp_GProps vol[2], area[2];
    double took[2] = {0, 0};
    int faces[2] = {0, 0}, routes[2] = {0, 0};
    for (int old = 0; old < 2; ++old) {
      threadByBooleansOnly(old == 1);
      Document d;
      numbered(d, ++number);
      d.transact("bolt", [&] { d.addCylinderOp(gp_Pnt(), gp_Dir(0, 0, 1), 5, 30, 0); });
      const ElementKey wall = wallOf(d, 5);
      const auto t0 = std::chrono::steady_clock::now();
      d.transact("thread", [&] { d.addThread(wall, 1.5, 20, true, true, "custom"); });
      took[old] = seconds(t0);
      routes[old] = threadRouteTaken();
      vol[old] = measuredVolume(d.body().shape());
      area[old] = measuredArea(d.body().shape());
      faces[old] = countOf(d.body().shape(), TopAbs_FACE);
    }
    threadByBooleansOnly(argc > 1 && !std::strcmp(argv[1], "b"));
    const double moved = vol[0].CentreOfMass().Distance(vol[1].CentreOfMass());
    std::printf("   M10 x 1.5, 20 long. Outright: %.2f s, %d faces, %.4f mm3, %.4f mm2.  Cut out: %.2f s, %d faces, %.4f mm3, %.4f mm2.\n",
                took[0], faces[0], vol[0].Mass(), area[0].Mass(), took[1], faces[1], vol[1].Mass(), area[1].Mass());
    check(routes[0] == 1 && routes[1] == 2, "the one made outright, the other cut out");
    check(std::fabs(vol[0].Mass() - vol[1].Mass()) < 1e-3 * vol[1].Mass(), "the same volume (" + std::to_string(vol[0].Mass() - vol[1].Mass()) + " mm3 apart)");
    check(std::fabs(area[0].Mass() - area[1].Mass()) < 1e-2 * area[1].Mass(), "the same area to a percent (" + std::to_string(100 * (area[0].Mass() / area[1].Mass() - 1)) + "% apart)");
    check(moved < 1e-2, "the same centre of mass (" + std::to_string(moved) + " mm apart)");
  }

  std::printf("\n-- a thread is cut once, not at every edit\n");
  {
    // The whole design is built again at every edit and every preview. A
    // thread that would be cut from exactly what it was cut from before is
    // not cut again: with one in the timeline, an edit that has nothing to do
    // with it costs what it cost without one.
    Document d;
    numbered(d, ++number);
    FeatureId bolt = 0;
    d.transact("bolt", [&] { bolt = d.addCylinderOp(gp_Pnt(), gp_Dir(0, 0, 1), 5, 70, 0); });
    const ElementKey wall = wallOf(d, 5);
    auto t0 = std::chrono::steady_clock::now();
    auto rep = d.transact("thread", [&] { d.addThread(wall, 1.5, 60, true, true, "custom"); });
    const double first = seconds(t0);
    // (Volumes here are the body's own careful measure: the kernel's quick
    // integration is a percent out on a face that winds through forty turns.)
    const auto volumeNow = [&] { return d.body().volume(); };
    const double threaded = volumeNow();
    // Something made after it, somewhere else: the thread's turn comes round
    // again with the same bolt in front of it.
    t0 = std::chrono::steady_clock::now();
    rep = d.transact("a block beside it", [&] { d.addBoxAt(40, 0, 0, 10, 10, 10, 0); });
    const double again = seconds(t0);
    std::printf("      cut in %.2f s; built again with a block added beside it in %.3f s\n", first, again);
    check(rep.ok && again < 0.5 * first && again < 1.5,
          "an edit after the thread does not cut it again (" + std::to_string(again) + " s against " + std::to_string(first) + ")");
    check(rep.ok && std::fabs(volumeNow() - threaded - 1000) < 1e-2 && solidsIn(d.body().shape()) == 2 &&
          BRepCheck_Analyzer(d.body().shape()).IsValid(),
          "and the bolt is the threaded bolt it was, with the block beside it (" + std::to_string(volumeNow() - threaded) +
          " mm3 more, " + std::to_string(solidsIn(d.body().shape())) + " solids" + (rep.ok ? "" : ", " + rep.error) + ")");
    // Its names are what they were: every face of the thread still resolves,
    // the two flanks and the crest among them.
    int flanks = 0, crests = 0, named = 0;
    for (const auto& k : d.body().keys()) {
      if (k.kind != Kind::Face) continue;
      const Resolved res = d.body().resolve(k);
      if (res.conf != Confidence::Exact || res.shapes.empty()) continue;
      ++named;
      const TopoDS_Face f = TopoDS::Face(res.one());
      if (BRepAdaptor_Surface(f).GetType() != GeomAbs_BSplineSurface) continue;
      bool root = false;
      for (TopExp_Explorer v(f, TopAbs_VERTEX); v.More(); v.Next())
        root = root || std::fabs(radiusAt(up, BRep_Tool::Pnt(TopoDS::Vertex(v.Current()))) - (5 - depthOf(1.5))) < 1e-5;
      ++(root ? flanks : crests);
    }
    check(flanks == 2 * stretchesOf(40) && crests == stretchesOf(40) && named == countOf(d.body().shape(), TopAbs_FACE),
          "every face of both bodies is there under a name, the stretches of the thread's two flanks and of its crest among them (" + std::to_string(flanks) +
          " of flanks, " + std::to_string(crests) + " of crest, " + std::to_string(named) + " named of " + std::to_string(countOf(d.body().shape(), TopAbs_FACE)) + ")");
    // Undo and redo are the same thread too.
    t0 = std::chrono::steady_clock::now();
    d.undo();
    d.redo();
    const double undone = seconds(t0);
    check(undone < first && std::fabs(volumeNow() - threaded - 1000) < 1e-2,
          "undo and redo do not cut it again either (" + std::to_string(undone) + " s)");
    // The bolt made longer: now it IS a different thread, and it is cut.
    t0 = std::chrono::steady_clock::now();
    rep = d.transact("a longer bolt", [&] { d.feature(bolt)->setP("h", 80); });
    const double recut = seconds(t0);
    const double longer = volumeNow();
    std::printf("      the bolt made longer: %.2f s\n", recut);
    check(rep.ok && std::fabs((longer - threaded) - (M_PI * 25 * 10 + 1000)) < 1.0,
          "a change before the thread cuts it afresh: the bolt is longer, and still threaded (" +
          std::to_string(longer - threaded - 1000) + " mm3 more)");
  }

  std::printf("\n-- what is done to the part afterwards\n");
  {
    // A bolt with forty turns of thread and a plain stretch beyond, and each
    // thing done to a fresh one.
    const double R = 5, Rr = 5 - depthOf(1.5);
    const int same = ++number;
    auto threaded = [&](Document& d) {
      numbered(d, same);
      d.transact("bolt", [&] { d.addCylinderOp(gp_Pnt(), gp_Dir(0, 0, 1), R, 70, 0); });
      const ElementKey wall = wallOf(d, R);
      d.transact("thread", [&] { d.addThread(wall, 1.5, 60, true, true, "custom"); });
      return threadRouteTaken();
    };
    // As triangles. The thread's own faces come with theirs (see ThreadBuilt:
    // the kernel's mesher is slow on a long flank and, past some twenty
    // turns, wrong), and the mesher keeps them and does the other faces.
    for (double length : {20.0, 60.0}) {
      Document d;
      numbered(d, same);
      d.transact("bolt", [&] { d.addCylinderOp(gp_Pnt(), gp_Dir(0, 0, 1), R, 70, 0); });
      const ElementKey wall = wallOf(d, R);
      d.transact("thread", [&] { d.addThread(wall, 1.5, length, true, true, "custom"); });
      const int route = threadRouteTaken();
      const std::string turns = std::to_string(int(length / 1.5)) + " turns";
      const auto t0 = std::chrono::steady_clock::now();
      const Meshed m = meshOf(d.body().shape(), 0.02);
      std::printf("   %s as triangles: %d of them in %.2f s, their area within %.3f%% of each face's\n", turns.c_str(), m.triangles, seconds(t0), 100 * m.worst);
      check(route == 1 && m.every, turns + ": every face of the threaded bolt is given triangles");
      check(m.worst < 0.01, turns + ": and they cover it: on no face is their area a percent from the face's own (" + std::to_string(100 * m.worst) + "% at worst)");
    }
    {
      Document d;
      threaded(d);
      // Telling the two flanks apart by measuring them: what leaving their
      // names to be found, not given, would cost.
      const Anatomy a = anatomyOf(d.body().shape(), up, R, Rr, 0, 60);
      std::vector<TopoDS_Shape> flanks(a.flanks.begin(), a.flanks.end());
      const auto t1 = std::chrono::steady_clock::now();
      sortByPlace(flanks);
      std::printf("   (measuring the two flanks to put them in order of place would take %.3f s)\n", seconds(t1));
    }
    // What a tool takes out of a threaded shank lies between what it takes
    // out of the bare shank and what it takes out of one turned down to the
    // root of the thread.
    const TopoDS_Shape bare = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(), gp_Dir(0, 0, 1)), R, 70).Shape();
    const TopoDS_Shape core = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(), gp_Dir(0, 0, 1)), Rr, 70).Shape();
    struct After {
      const char* what;
      TopoDS_Shape tool;
      bool adds;
      std::function<void(Document&)> act;
    };
    const After afters[] = {
      {"a box cut through the thread", BRepPrimAPI_MakeBox(gp_Pnt(-10, 2, 20), 20, 10, 10).Shape(), false,
       [](Document& d) { d.addBoxAt(-10, 2, 20, 20, 10, 10, 2 /* cut */); }},
      {"a block joined on to the thread", BRepPrimAPI_MakeBox(gp_Pnt(2, -4, 40), 10, 8, 6).Shape(), true,
       [](Document& d) { d.addBoxAt(2, -4, 40, 10, 8, 6, 1 /* join */); }},
      {"a cross hole drilled through the threaded shank", BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(-10, 0, 33), gp_Dir(1, 0, 0)), 1.5, 20).Shape(), false,
       [](Document& d) { d.addCylinderOp(gp_Pnt(-10, 0, 33), gp_Dir(1, 0, 0), 1.5, 20, 2 /* cut */); }},
    };
    for (const After& a : afters) {
      Document d;
      const int route = threaded(d);
      const double before = d.body().volume();
      const auto t0 = std::chrono::steady_clock::now();
      const auto rep = d.transact(a.what, [&] { a.act(d); });
      const double took = seconds(t0);
      const double change = rep.ok ? std::fabs(d.body().volume() - before) : 0;
      const double most = commonVolume(a.tool, bare), least = commonVolume(a.tool, core), tool = volumeOf(a.tool);
      const double lo = a.adds ? tool - most : least, hi = a.adds ? tool - least : most;
      std::printf("   %s: %.2f s, %.3f mm3 %s (between %.3f and %.3f is right)\n", a.what, took, change, a.adds ? "more" : "less", lo, hi);
      check(route == 1 && rep.ok && solidsIn(d.body().shape()) == 1 && BRepCheck_Analyzer(d.body().shape()).IsValid(),
            std::string(a.what) + ": one sound solid" + (rep.ok ? "" : " (" + rep.error + ")"));
      check(rep.ok && change > lo - 1e-3 && change < hi + 1e-3, std::string(a.what) + ": of the volume it should have");
    }
    // A chamfer: on the plain end, and on the end the thread runs out of.
    for (int tip = 0; tip < 2; ++tip) {
      Document d;
      const int route = threaded(d);
      const double before = d.body().volume();
      std::vector<ElementKey> picks;
      for (const auto& k : d.body().keys()) {
        if (k.kind != Kind::Edge) continue;
        const Resolved res = d.body().resolve(k);
        if (res.conf != Confidence::Exact || res.shapes.empty()) continue;
        BRepAdaptor_Curve c(TopoDS::Edge(res.one()));
        if (c.GetType() == GeomAbs_Circle && std::fabs(c.Circle().Radius() - R) < 1e-6 && std::fabs(c.Circle().Location().Z() - (tip ? 0 : 70)) < 1e-6) picks.push_back(k);
      }
      const auto t0 = std::chrono::steady_clock::now();
      const auto rep = d.transact("chamfer", [&] { d.addChamfer(picks, 0.5, false); });
      const double took = seconds(t0);
      const double less = rep.ok ? before - d.body().volume() : 0, ring = M_PI * 0.25 * (R - 0.5 / 3);
      const char* what = tip ? "a chamfer round the end the thread runs out of" : "a chamfer round the plain end";
      std::printf("   %s (%zu edge%s picked): %.2f s, %.3f mm3 less (a whole ring is %.3f)%s\n", what, picks.size(), picks.size() == 1 ? "" : "s", took, less, ring,
                  rep.ok ? "" : (" -- " + rep.error).c_str());
      // (On the end the thread runs out of, the kernel's chamfer has to stop
      // against the flanks, and may say it cannot. What it may not do is
      // hand back a solid that is not the bolt with its edge taken off. The
      // kernel's chamfer does make one here, sound to its checker and bigger
      // than the bolt it was cut from; every blend's result is now held to
      // what a blend can change (blendBelievable() in Features.cpp), and
      // that one is refused.)
      if (tip && !rep.ok) {
        check(route == 1, std::string(what) + ": refused, the bolt left as it was");
        continue;
      }
      check(route == 1 && rep.ok && solidsIn(d.body().shape()) == 1 && BRepCheck_Analyzer(d.body().shape()).IsValid(), std::string(what) + ": one sound solid");
      check(rep.ok && (tip ? less > 0.2 * ring && less < ring + 1e-3 : std::fabs(less - ring) < 1e-2), std::string(what) + ": of the volume it should have");
    }
    // Out to a STEP file and back.
    {
      Document d;
      const int route = threaded(d);
      const std::string path = (std::filesystem::temp_directory_path() / "facecad_test_thread.step").string();
      const bool wrote = exportSTEP(path, d.body());
      TopoDS_Shape back;
      const ImportReport rep = wrote ? readHealed(path, back) : ImportReport();
      std::error_code gone;
      std::filesystem::remove(path, gone);
      const bool sound = rep.ok && !back.IsNull() && solidsIn(back) == 1 && BRepCheck_Analyzer(back).IsValid();
      const double was = d.body().volume(), is = sound ? measuredVolume(back).Mass() : 0;
      std::printf("   written as STEP and read back: %d faces (%d written), %.4f mm3 (%.4f written)\n", sound ? countOf(back, TopAbs_FACE) : 0,
                  countOf(d.body().shape(), TopAbs_FACE), is, was);
      check(route == 1 && wrote && sound, std::string("written as STEP and read back, it is one sound solid") + (rep.ok ? "" : " (" + rep.error + ")"));
      check(sound && std::fabs(is - was) < 1e-4 * was, "of the same volume");
    }
  }

  std::printf("\n-- names\n");
  // On a bolt 15 long, whose thread is ten turns at the most and has each
  // flank and the crest in one face; and on one 30 long, where they are in
  // two stretches each.
  for (double height : {15.0, 30.0}) {
    const int same = ++number;
    auto build = [&](Document& d, double length, ElementKey& wall) {
      numbered(d, same);
      d.transact("bolt", [&] { d.addCylinderOp(gp_Pnt(), gp_Dir(0, 0, 1), 5, height, 0); });
      wall = wallOf(d, 5);
      FeatureId id = 0;
      d.transact("thread", [&] { id = d.addThread(wall, 1.5, length, true, true, "custom"); });
      return id;
    };
    // Every name the body has, and for a face where the face is.
    auto names = [](const Document& d) {
      std::map<std::string, gp_Pnt> out;
      for (const auto& k : d.body().keys()) {
        const Resolved res = d.body().resolve(k);
        gp_Pnt at;
        if (k.kind == Kind::Face && !res.shapes.empty()) {
          GProp_GProps g;
          BRepGProp::SurfaceProperties(res.one(), g);
          at = g.CentreOfMass();
        }
        out[k.str() + "/" + std::to_string(k.parent)] = at;
      }
      return out;
    };
    auto newFaces = [](const Document& d, FeatureId id) {
      std::set<std::string> out;
      for (const auto& k : d.body().keys())
        if (k.kind == Kind::Face && k.feature == id && k.prov == Provenance::Generated) out.insert(k.str());
      return out;
    };
    for (double length : {0.0, height > 20 ? 20.0 : 9.0}) {
      // (The other thread: stopping short, and where this one stops short
      // too, in as many stretches as this one.)
      const double another = length > 0 ? (height > 20 ? 24.0 : 12.0) : (height > 20 ? 15.0 : 9.0);
      const int stretches = stretchesOf((length > 0 ? length : height) / 1.5), stretchesOther = stretchesOf(another / 1.5);
      const std::string which = std::string(length > 0 ? "threaded in part" : "threaded whole") + " (" + std::to_string(stretches) + (stretches == 1 ? " face" : " stretches") + " to a flank)";
      // The same thread twice, with another cut between under the same
      // feature's number so that the second is made and not remembered.
      Document one, other, two;
      ElementKey wall, wallOther, wallAgain;
      const FeatureId id = build(one, length, wall);
      const FeatureId idOther = build(other, another, wallOther);
      build(two, length, wallAgain);
      const auto a = names(one), b = names(two);
      bool same = a.size() == b.size();
      for (const auto& [name, at] : a) {
        const auto it = b.find(name);
        same = same && it != b.end() && it->second.Distance(at) < 1e-6;
      }
      check(same, which + ": built twice, every face, edge and corner has the same name both times, and each face's name is the same face (" +
                  std::to_string(a.size()) + " names)");
      // The cylinder that was picked: the crest is what is left of it, and
      // the plain stretch when there is one.
      const Resolved res = one.body().resolve(wall);
      std::printf("   %s: the cylinder's own name now leads to %zu face%s (%s); the thread's new faces are %zu\n", which.c_str(), res.shapes.size(),
                  res.shapes.size() == 1 ? "" : "s", res.conf == Confidence::Exact ? "exactly" : res.conf == Confidence::Ambiguous ? "a choice" : "not exactly",
                  newFaces(one, id).size());
      // (A crest in stretches is the cylinder's face in that many pieces: its
      // name leads to all of them, as a choice.)
      int ofCrest = 0;
      for (const TopoDS_Shape& f : res.shapes) ofCrest += BRepAdaptor_Surface(TopoDS::Face(f)).GetType() == GeomAbs_BSplineSurface;
      if (length > 0) check(res.conf == Confidence::Ambiguous && int(res.shapes.size()) == stretches + 1 && ofCrest == stretches,
                            which + ": the cylinder's name leads to the faces it became, the crest and the plain stretch");
      else check(res.conf == (stretches == 1 ? Confidence::Exact : Confidence::Ambiguous) && int(res.shapes.size()) == stretches && ofCrest == stretches,
                 which + ": the cylinder's name is the crest's");
      // The flanks and the walls are named for what they are, so a thread
      // made longer or shorter has them under the names it had them under:
      // every one of them while it is in as many stretches, and the first
      // stretch of each flank whatever the number.
      const std::set<std::string> mine = newFaces(one, id), others = newFaces(other, idOther);
      std::vector<std::string> shared;
      std::set_intersection(mine.begin(), mine.end(), others.begin(), others.end(), std::back_inserter(shared));
      if (length > 0) check(id == idOther && stretches == stretchesOther && mine == others && int(mine.size()) == 2 * stretches + 1,
                            which + ": the flanks and the wall keep their names when the thread is made longer");
      else check(id == idOther && int(mine.size()) == 2 * stretches && int(others.size()) == 2 * stretchesOther + 1 && int(shared.size()) == 2 * std::min(stretches, stretchesOther),
                 which + ": the flanks are the faces it adds, under the names they have on a thread that stops short (" + std::to_string(shared.size()) + " names in common)");
    }
  }

  awkward(number, argc > 1 && !std::strcmp(argv[1], "b"));

  std::printf("\n%s (%d failure%s)\n", failures ? "FAILED" : "PASSED", failures, failures == 1 ? "" : "s");
  return failures ? 1 : 0;
}
