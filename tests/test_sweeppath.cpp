// A sweep whose path is picked from the body: along its edges, or round one
// of its faces.
//
// Every check is something a person would see -- how much was added or taken
// away, where it is, whether the part is still one sound solid -- because a
// sweep can "succeed" and be the wrong sweep: run from the wrong end, turned
// over at a corner, or leaning away from the face it was meant to follow.
#include "Document.hpp"
#include "Serialize.hpp"
#include "SketchShape.hpp"

#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepBndLib.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepClass3d_SolidClassifier.hxx>
#include <BRepGProp.hxx>
#include <Bnd_Box.hxx>
#include <GProp_GProps.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <functional>
#include <string>
#include <vector>

using namespace fc;
using fc::sketch::ConstraintType;

static int failures = 0;
static void check(bool ok, const std::string& w) {
  std::printf("  %-84s %s\n", w.c_str(), ok ? "ok" : "FAIL");
  if (!ok) failures++;
}
static std::string num(double v) { char b[48]; std::snprintf(b, sizeof b, "%.3f", v); return b; }
static double vol(const Document& d) {
  if (d.body().isNull()) return 0;
  GProp_GProps g; BRepGProp::VolumeProperties(d.body().shape(), g); return g.Mass();
}
static int solids(const Document& d) {
  int n = 0;
  if (d.body().isNull()) return 0;
  for (TopExp_Explorer e(d.body().shape(), TopAbs_SOLID); e.More(); e.Next()) n++;
  return n;
}
static bool sound(const Document& d) {
  return !d.body().isNull() && BRepCheck_Analyzer(d.body().shape()).IsValid();
}
// One sound solid of this volume.
static bool isPart(const Document& d, double want, double tol = 1e-3) {
  return sound(d) && solids(d) == 1 && std::fabs(vol(d) - want) < tol;
}
static std::string said(const Document& d, double want) {
  return num(vol(d)) + " vs " + num(want) + ", " + std::to_string(solids(d)) + " solid" + (solids(d) == 1 ? "" : "s") +
         (sound(d) ? "" : ", UNSOUND");
}
static bool inside(const Document& d, const gp_Pnt& p) {
  BRepClass3d_SolidClassifier cl(d.body().shape(), p, 1e-7);
  return cl.State() == TopAbs_IN;
}
static void bounds(const Document& d, double& x0, double& y0, double& z0, double& x1, double& y1, double& z1) {
  Bnd_Box b; BRepBndLib::Add(d.body().shape(), b);
  b.Get(x0, y0, z0, x1, y1, z1);
}
// The key of the face, or the edge, whose middle is at `c`.
static ElementKey faceAt(const Document& d, const gp_Pnt& c, double tol = 1e-6) {
  for (const auto& k : d.body().keys()) {
    if (k.kind != Kind::Face) continue;
    Resolved r = d.body().resolve(k);
    if (r.conf != Confidence::Exact || r.shapes.empty()) continue;
    GProp_GProps g;
    BRepGProp::SurfaceProperties(r.one(), g);
    if (g.CentreOfMass().Distance(c) < tol) return k;
  }
  return ElementKey();
}
static ElementKey edgeAt(const Document& d, const gp_Pnt& c, double tol = 1e-6) {
  for (const auto& k : d.body().keys()) {
    if (k.kind != Kind::Edge) continue;
    Resolved r = d.body().resolve(k);
    if (r.conf != Confidence::Exact || r.shapes.empty()) continue;
    GProp_GProps g;
    BRepGProp::LinearProperties(r.one(), g);
    if (g.CentreOfMass().Distance(c) < tol) return k;
  }
  return ElementKey();
}
static ElementKey roundFace(const Document& d) {
  for (const auto& k : d.body().keys()) {
    if (k.kind != Kind::Face) continue;
    Resolved r = d.body().resolve(k);
    if (r.conf != Confidence::Exact || r.shapes.empty()) continue;
    if (BRepAdaptor_Surface(TopoDS::Face(r.one())).GetType() == GeomAbs_Cylinder) return k;
  }
  return ElementKey();
}
static ElementKey edgeOfType(const Document& d, GeomAbs_CurveType t) {
  for (const auto& k : d.body().keys()) {
    if (k.kind != Kind::Edge) continue;
    Resolved r = d.body().resolve(k);
    if (r.conf != Confidence::Exact || r.shapes.empty()) continue;
    if (BRepAdaptor_Curve(TopoDS::Edge(r.one())).GetType() == t) return k;
  }
  return ElementKey();
}
static bool named(const ElementKey& k) { return k.feature != 0 || k.seed != 0; }

// A w x h rectangle with one corner at (x, y).
static void square(sketch::Sketch& s, double x, double y, double w, double h) {
  const auto a = s.addLine(x, y, x + w, y), b = s.addLine(x + w, y, x + w, y + h);
  const auto c = s.addLine(x + w, y + h, x, y + h), e = s.addLine(x, y + h, x, y);
  s.constrain(ConstraintType::Coincident, {a, b}, {1, 0});
  s.constrain(ConstraintType::Coincident, {b, c}, {1, 0});
  s.constrain(ConstraintType::Coincident, {c, e}, {1, 0});
  s.constrain(ConstraintType::Coincident, {e, a}, {1, 0});
}
// A rectangle in a sketch, given by two opposite corners in the MODEL: drawn
// wherever the sketch's own plane puts them.
static void rectangleAt(Document& d, FeatureId sk, const gp_Pnt& a, const gp_Pnt& b) {
  const gp_Pln pl = d.sketchPlane(sk);
  auto on = [&](const gp_Pnt& p, double& u, double& v) {
    const gp_Vec to(pl.Location(), p);
    u = to.Dot(gp_Vec(pl.Position().XDirection()));
    v = to.Dot(gp_Vec(pl.Position().YDirection()));
  };
  double u1, v1, u2, v2;
  on(a, u1, v1);
  on(b, u2, v2);
  square(*d.sketchOf(sk), std::min(u1, u2), std::min(v1, v2), std::fabs(u2 - u1), std::fabs(v2 - v1));
}
// A sketch on a plane through `at`, with a rectangle between two model corners.
static FeatureId profileOn(Document& d, const gp_Pnt& at, const gp_Dir& normal, const gp_Dir& xdir,
                           const gp_Pnt& a, const gp_Pnt& b) {
  FeatureId sk = 0;
  d.transact("profile", [&] { sk = d.addSketch(); d.setSketchPlane(sk, at, normal, xdir); rectangleAt(d, sk, a, b); });
  return sk;
}
static FeatureId boxOf(Document& d, double dx, double dy, double dz) {
  FeatureId box = 0;
  d.transact("box", [&] { box = d.addBox(dx, dy, dz); });
  return box;
}

int main() {
  std::printf("a sweep along edges of a body, and round a face of it\n");
  const double kBox = 40.0 * 30 * 20;

  // ------------------------------------------------------------------ one edge
  std::printf("\n-- one straight edge of a box, the profile drawn on the face at its end\n");
  {
    Document d;
    const FeatureId box = boxOf(d, 40, 30, 20);
    const ElementKey edge = edgeAt(d, gp_Pnt(20, 0, 20));        // along the top, at the front
    const ElementKey left = faceAt(d, gp_Pnt(0, 15, 10));
    check(named(edge) && named(left), "the box has a top front edge and a left face to name");
    // A 6 x 6 square on the left face, centred on the corner the edge starts
    // from: a quarter of it is inside the box and three quarters outside.
    FeatureId prof = 0;
    d.transact("sketch on the face", [&] { prof = d.addSketch(); d.setSketchPlaneOnFace(prof, left); });
    d.transact("square", [&] { rectangleAt(d, prof, gp_Pnt(0, -3, 17), gp_Pnt(0, 3, 23)); });
    FeatureId sw = 0;
    const auto joined = d.transact("sweep", [&] { sw = d.addSweepAlong(prof, {edge}, false, 1); });
    check(joined.ok && isPart(d, kBox + 0.75 * 36 * 40), "joined, it adds the three quarters of the bar that are outside the box (" +
                                                             said(d, kBox + 0.75 * 36 * 40) + " " + joined.error + ")");
    const Feature* f = d.feature(sw);
    check(f && f->profiles.size() == 2 && f->profiles[1] == 0 && f->refs.size() == 1 && f->refs[0] == edge &&
              f->props.count("pathRefs") && f->props.at("pathRefs") == "1",
          "the path is kept as the edge's name, with no path sketch");
    const std::vector<FeatureId> on = d.usedBy(sw);
    check(std::find(on.begin(), on.end(), box) != on.end() && std::find(on.begin(), on.end(), prof) != on.end(),
          "and the sweep is known to be built on the box and on its profile's sketch");
    const auto cut = d.transact("cut", [&] { d.feature(sw)->setP("op", 2); });
    check(cut.ok && isPart(d, kBox - 0.25 * 36 * 40), "cut, it takes the quarter that is inside out of the box's edge (" +
                                                          said(d, kBox - 0.25 * 36 * 40) + " " + cut.error + ")");
    const auto apart = d.transact("new body", [&] { d.feature(sw)->setP("op", 0); });
    check(apart.ok && sound(d) && solids(d) == 2 && std::fabs(vol(d) - (kBox + 36 * 40)) < 1e-3,
          "as a new body, it is the whole bar beside the box (" + said(d, kBox + 36 * 40) + ")");

    // The box made longer: the edge is longer, and so is the sweep.
    d.transact("join again", [&] { d.feature(sw)->setP("op", 1); });
    const auto longer = d.transact("longer box", [&] { d.feature(box)->setP("dx", 60); });
    check(longer.ok && isPart(d, 60.0 * 30 * 20 + 0.75 * 36 * 60), "the box made 60 long, the sweep runs the 60 (" +
                                                                       said(d, 60.0 * 30 * 20 + 0.75 * 36 * 60) + " " + longer.error + ")");
    d.transact("back", [&] { d.feature(box)->setP("dx", 40); });

    // Part of the way, from the profile.
    const auto half = d.transact("half way", [&] { d.feature(sw)->setP("extent", 0.5); });
    check(half.ok && isPart(d, kBox + 0.75 * 36 * 20) && inside(d, gp_Pnt(10, -2, 21)) && !inside(d, gp_Pnt(30, -2, 21)),
          "stopped half way along, it is the half next to the profile (" + said(d, kBox + 0.75 * 36 * 20) + " " + half.error + ")");
    // Tapered to half its size at the far end: three quarters of a frustum.
    const double frustum = 40.0 / 3 * (36 + 9 + 18);
    const auto taper = d.transact("taper", [&] { d.feature(sw)->setP("extent", 1); d.feature(sw)->setP("scale", 0.5); });
    check(taper.ok && isPart(d, kBox + 0.75 * frustum, 0.05) && inside(d, gp_Pnt(2, -2.5, 21)) && !inside(d, gp_Pnt(38, -2.5, 21)),
          "scaled to half at the end, the small end is the one away from the profile (" + said(d, kBox + 0.75 * frustum) + " " + taper.error + ")");
    // Turned a quarter turn on the way: the same bar, twisted, as a body of its own.
    const auto twist = d.transact("twist", [&] { d.feature(sw)->setP("scale", 1); d.feature(sw)->setP("twist", M_PI / 2); d.feature(sw)->setP("op", 0); });
    check(twist.ok && sound(d) && solids(d) == 2 && std::fabs(vol(d) - (kBox + 36 * 40)) < 15,
          "twisted a quarter turn along the edge, it is still the bar (" + said(d, kBox + 36 * 40) + " " + twist.error + ")");
  }
  {
    // The same edge, the profile at its OTHER end: the sweep starts there.
    Document d;
    boxOf(d, 40, 30, 20);
    const ElementKey edge = edgeAt(d, gp_Pnt(20, 0, 20));
    const FeatureId prof = profileOn(d, gp_Pnt(40, 0, 20), gp_Dir(1, 0, 0), gp_Dir(0, 1, 0), gp_Pnt(40, -3, 17), gp_Pnt(40, 3, 23));
    FeatureId sw = 0;
    const auto r = d.transact("sweep", [&] { sw = d.addSweepAlong(prof, {edge}, false, 1); d.feature(sw)->setP("extent", 0.5); });
    check(r.ok && isPart(d, kBox + 0.75 * 36 * 20) && inside(d, gp_Pnt(30, -2, 21)) && !inside(d, gp_Pnt(10, -2, 21)),
          "with the profile at the edge's other end, half way is measured from there (" + said(d, kBox + 0.75 * 36 * 20) + " " + r.error + ")");
    // A profile in the middle of the edge is carried both ways along it.
    Document m;
    boxOf(m, 40, 30, 20);
    const FeatureId mid = profileOn(m, gp_Pnt(20, 0, 20), gp_Dir(1, 0, 0), gp_Dir(0, 1, 0), gp_Pnt(20, -3, 17), gp_Pnt(20, 3, 23));
    const auto whole = m.transact("sweep", [&] { m.addSweepAlong(mid, {edgeAt(m, gp_Pnt(20, 0, 20))}, false, 1); });
    check(whole.ok && isPart(m, kBox + 0.75 * 36 * 40), "a profile half way along the edge is swept the whole edge, both ways (" +
                                                            said(m, kBox + 0.75 * 36 * 40) + " " + whole.error + ")");
    // Stopped short with the profile part of the way along -- 10 from one end
    // and 30 from the other: what is kept starts at the profile and makes for
    // the further end, or, flipped, for the nearer one.
    Document q;
    boxOf(q, 40, 30, 20);
    const FeatureId at10 = profileOn(q, gp_Pnt(10, 0, 20), gp_Dir(1, 0, 0), gp_Dir(0, 1, 0), gp_Pnt(10, -3, 17), gp_Pnt(10, 3, 23));
    FeatureId qs = 0;
    const auto onward = q.transact("sweep", [&] { qs = q.addSweepAlong(at10, {edgeAt(q, gp_Pnt(20, 0, 20))}, false, 1); q.feature(qs)->setP("extent", 0.5); });
    check(onward.ok && isPart(q, kBox + 0.75 * 36 * 15) && inside(q, gp_Pnt(20, -2, 21)) && !inside(q, gp_Pnt(30, -2, 21)) && !inside(q, gp_Pnt(5, -2, 21)),
          "a profile 10 along the edge, stopped half way: from the profile, half of the 30 ahead of it (" + said(q, kBox + 0.75 * 36 * 15) + " " + onward.error + ")");
    const auto flipped = q.transact("flip", [&] { q.feature(qs)->setP("flip", 1); });
    check(flipped.ok && isPart(q, kBox + 0.75 * 36 * 5) && inside(q, gp_Pnt(7, -2, 21)) && !inside(q, gp_Pnt(3, -2, 21)) && !inside(q, gp_Pnt(15, -2, 21)),
          "flipped, it is half of the 10 behind the profile instead (" + said(q, kBox + 0.75 * 36 * 5) + " " + flipped.error + ")");
    // With the profile at an end there is one way to go, and a flip changes nothing.
    const auto oneWay = d.transact("flip at an end", [&] { d.feature(sw)->setP("flip", 1); });
    check(oneWay.ok && isPart(d, kBox + 0.75 * 36 * 20) && inside(d, gp_Pnt(30, -2, 21)) && !inside(d, gp_Pnt(10, -2, 21)),
          "with the profile at an end of the edge a flip changes nothing (" + said(d, kBox + 0.75 * 36 * 20) + " " + oneWay.error + ")");
  }

  // ------------------------------------------------------- edges round a corner
  std::printf("\n-- edges that join end to end, round corners\n");
  {
    Document d;
    boxOf(d, 40, 30, 20);
    const ElementKey front = edgeAt(d, gp_Pnt(20, 0, 20)), right = edgeAt(d, gp_Pnt(40, 15, 20));
    const ElementKey back = edgeAt(d, gp_Pnt(20, 30, 20)), down = edgeAt(d, gp_Pnt(40, 0, 10));
    // 3 out from the front and 4 down, drawn in the plane of the left face.
    const FeatureId prof = profileOn(d, gp_Pnt(0, 0, 20), gp_Dir(1, 0, 0), gp_Dir(0, 1, 0), gp_Pnt(0, -3, 16), gp_Pnt(0, 0, 20));
    FeatureId sw = 0;
    const double ell = 12 * (40 + 1.5) + 12 * (30 + 1.5);       // each leg as long as its middle runs
    const auto r = d.transact("sweep", [&] { sw = d.addSweepAlong(prof, {front, right}, false, 1); });
    check(r.ok && isPart(d, kBox + ell), "two edges of the top, round the corner between them: a mitred ledge on two sides (" +
                                             said(d, kBox + ell) + " " + r.error + ")");
    check(inside(d, gp_Pnt(41.5, 15, 18)) && inside(d, gp_Pnt(41.5, -1.5, 18)) && !inside(d, gp_Pnt(41.5, 15, 14)),
          "the ledge keeps its 3 out and 4 down on the second side, and fills the corner");
    const auto swapped = d.transact("other order", [&] { d.feature(sw)->refs = {right, front}; });
    check(swapped.ok && isPart(d, kBox + ell), "picked in the other order it is the same sweep (" + said(d, kBox + ell) + " " + swapped.error + ")");
    // Three sides of the top.
    const double three = 12 * (40 + 1.5) + 12 * (30 + 3) + 12 * (40 + 1.5);
    const auto u = d.transact("three", [&] { d.feature(sw)->refs = {back, front, right}; d.feature(sw)->props["pathRefs"] = "3"; });
    check(u.ok && isPart(d, kBox + three), "three edges picked out of order make one path round two corners (" + said(d, kBox + three) + " " + u.error + ")");
    // Along the top and then down the upright edge: a corner that is not in the top's plane.
    const double over = 12 * (40 - 2) + 12 * (20 - 2);
    const auto o = d.transact("down", [&] { d.feature(sw)->refs = {front, down}; d.feature(sw)->props["pathRefs"] = "2"; d.feature(sw)->setP("op", 0); });
    check(o.ok && sound(d) && solids(d) == 2 && std::fabs(vol(d) - (kBox + over)) < 1e-3,
          "along the top and down the upright edge, the profile is carried over the corner (" + said(d, kBox + over) + " " + o.error + ")");
    // Two edges that do not touch are not a path.
    const auto apart = d.transact("apart", [&] { d.feature(sw)->refs = {front, back}; });
    check(!apart.ok && apart.error.find("do not join") != std::string::npos, "two edges that do not touch are refused in plain words (\"" + apart.error + "\")");
    // Nor are three that meet at one corner.
    const ElementKey leftEdge = edgeAt(d, gp_Pnt(0, 15, 20)), upright = edgeAt(d, gp_Pnt(0, 0, 10));
    const auto fork = d.transact("fork", [&] { d.feature(sw)->refs = {front, leftEdge, upright}; d.feature(sw)->props["pathRefs"] = "3"; });
    check(!fork.ok && fork.error.find("do not join") != std::string::npos, "and so are three that meet at one corner (\"" + fork.error + "\")");
    check(sound(d) && solids(d) == 2, "the refused edits left the model as it was");
  }

  // -------------------------------------------------------------- round a face
  std::printf("\n-- one face: its outer boundary, all the way round\n");
  {
    Document d;
    const FeatureId box = boxOf(d, 40, 30, 20);
    const ElementKey top = faceAt(d, gp_Pnt(20, 15, 20));
    // On a plane across the middle of the box, where it crosses the top's
    // front edge: 3 out from the box and 4 down.
    const FeatureId prof = profileOn(d, gp_Pnt(20, 0, 20), gp_Dir(1, 0, 0), gp_Dir(0, 1, 0), gp_Pnt(20, -3, 16), gp_Pnt(20, 0, 20));
    const double frame = (46.0 * 36 - 40 * 30) * 4;
    FeatureId sw = 0;
    const auto r = d.transact("sweep", [&] { sw = d.addSweepAlong(prof, {top}, false, 1); });
    check(r.ok && isPart(d, kBox + frame), "joined, a 3 x 4 ledge all round the top, mitred at its four corners (" + said(d, kBox + frame) + " " + r.error + ")");
    check(inside(d, gp_Pnt(-1.5, 15, 18)) && inside(d, gp_Pnt(41.5, 15, 18)) && inside(d, gp_Pnt(20, 31.5, 18)) &&
              inside(d, gp_Pnt(42, -2, 18)) && !inside(d, gp_Pnt(20, 31.5, 14)) && !inside(d, gp_Pnt(-1.5, 15, 22)),
          "on every side it is 3 out and 4 down: the profile kept its attitude to the face");
    const Feature* f = d.feature(sw);
    check(f && f->refs.size() == 1 && f->refs[0] == top && f->refs[0].kind == Kind::Face && f->profiles[1] == 0,
          "the path is kept as the face's name");

    // The box made larger both ways: the ledge goes round the larger top.
    const auto wider = d.transact("60 x 50", [&] { d.feature(box)->setP("dx", 60); d.feature(box)->setP("dy", 50); });
    const double bigger = 60.0 * 50 * 20 + (66.0 * 56 - 60 * 50) * 4;
    check(wider.ok && isPart(d, bigger), "the box made 60 by 50, the ledge goes round the larger top (" + said(d, bigger) + " " + wider.error + ")");
    d.transact("back", [&] { d.feature(box)->setP("dx", 40); d.feature(box)->setP("dy", 30); });

    // Half way round, from the profile.
    const auto half = d.transact("half", [&] { d.feature(sw)->setP("extent", 0.5); });
    check(half.ok && isPart(d, kBox + frame / 2), "stopped half way round, it is half the ledge, from the profile (" + said(d, kBox + frame / 2) + " " + half.error + ")");
    {
      double x0, y0, z0, x1, y1, z1;
      bounds(d, x0, y0, z0, x1, y1, z1);
      check((std::fabs(x1 - 43) < 1e-6 && std::fabs(x0) < 1e-6) || (std::fabs(x0 + 3) < 1e-6 && std::fabs(x1 - 40) < 1e-6),
            "and it runs from the profile's plane round one end of the box (x " + num(x0) + " to " + num(x1) + ")");
    }
    // Flipped, it is the other half: round the other end of the box.
    const bool wasRight = [&] { double x0, y0, z0, x1, y1, z1; bounds(d, x0, y0, z0, x1, y1, z1); return x1 > 41; }();
    const auto other = d.transact("flip", [&] { d.feature(sw)->setP("flip", 1); });
    {
      double x0, y0, z0, x1, y1, z1;
      bounds(d, x0, y0, z0, x1, y1, z1);
      const bool nowRight = std::fabs(x1 - 43) < 1e-6 && std::fabs(x0) < 1e-6, nowLeft = std::fabs(x0 + 3) < 1e-6 && std::fabs(x1 - 40) < 1e-6;
      check(other.ok && isPart(d, kBox + frame / 2) && (wasRight ? nowLeft : nowRight),
            "flipped, it is the other half, round the other end of the box (x " + num(x0) + " to " + num(x1) + " " + other.error + ")");
    }
    d.transact("all", [&] { d.feature(sw)->setP("extent", 1); d.feature(sw)->setP("flip", 0); });

    // A hole through the top: the path is still the outside of it.
    Document h;
    boxOf(h, 40, 30, 20);
    h.transact("hole", [&] { h.addCylinderOp(gp_Pnt(20, 15, -1), gp_Dir(0, 0, 1), 5, 30, 2); });
    const double bore = M_PI * 25 * 20;
    const ElementKey holedTop = faceAt(h, gp_Pnt(20, 15, 20));
    const FeatureId hp = profileOn(h, gp_Pnt(20, 0, 20), gp_Dir(1, 0, 0), gp_Dir(0, 1, 0), gp_Pnt(20, -3, 16), gp_Pnt(20, 0, 20));
    const auto holed = h.transact("sweep", [&] { h.addSweepAlong(hp, {holedTop}, false, 1); });
    check(named(holedTop) && holed.ok && isPart(h, kBox - bore + frame, 0.01),
          "a face with a hole in it is followed round its outside only (" + said(h, kBox - bore + frame) + " " + holed.error + ")");
  }
  {
    // The profile where a person would most often draw it: on a side face,
    // at a corner of the face to go round.
    Document d;
    boxOf(d, 40, 30, 20);
    const ElementKey top = faceAt(d, gp_Pnt(20, 15, 20));
    const FeatureId prof = profileOn(d, gp_Pnt(0, 0, 20), gp_Dir(0, -1, 0), gp_Dir(1, 0, 0), gp_Pnt(-3, 0, 16), gp_Pnt(0, 0, 20));
    const double frame = (46.0 * 36 - 40 * 30) * 4;
    FeatureId sw = 0;
    const auto r = d.transact("sweep", [&] { sw = d.addSweepAlong(prof, {top}, false, 1); });
    check(r.ok && isPart(d, kBox + frame), "with the profile at a corner of the face it is the same ledge (" + said(d, kBox + frame) + " " + r.error + ")");
    // Half way round from that corner. Two edges of the top leave it: the
    // left one, which the profile faces along, and the front one, which lies
    // in the profile's own plane. It sets off along the left edge -- 30 of
    // it, round the corner and the 40 of the back -- 3 out and 4 down.
    const double half = 12 * (30 + 1.5) + 12 * (40 + 1.5);
    const auto h = d.transact("half", [&] { d.feature(sw)->setP("extent", 0.5); });
    {
      double x0 = 0, y0 = 0, z0 = 0, x1 = 0, y1 = 0, z1 = 0;
      if (!d.body().isNull()) bounds(d, x0, y0, z0, x1, y1, z1);
      check(h.ok && isPart(d, kBox + half) && std::fabs(x0 + 3) < 1e-6 && std::fabs(x1 - 40) < 1e-6 && std::fabs(y0) < 1e-6 && std::fabs(y1 - 33) < 1e-6 &&
                inside(d, gp_Pnt(-1.5, 15, 18)) && inside(d, gp_Pnt(20, 31.5, 18)) && !inside(d, gp_Pnt(20, -1.5, 18)) && !inside(d, gp_Pnt(-1.5, 15, 14)),
            "half way round from a corner sets off along the edge the profile faces: the left side and the back (" + said(d, kBox + half) +
                ", x " + num(x0) + " to " + num(x1) + ", y " + num(y0) + " to " + num(y1) + " " + h.error + ")");
    }
    // The same corner, the profile on the OTHER face that meets there (the
    // left one): it faces along the front edge, and that is the way it goes.
    {
      Document o;
      boxOf(o, 40, 30, 20);
      const FeatureId onLeft = profileOn(o, gp_Pnt(0, 0, 20), gp_Dir(1, 0, 0), gp_Dir(0, 1, 0), gp_Pnt(0, -3, 16), gp_Pnt(0, 0, 20));
      FeatureId os = 0;
      const auto ho = o.transact("sweep", [&] { os = o.addSweepAlong(onLeft, {faceAt(o, gp_Pnt(20, 15, 20))}, false, 1); o.feature(os)->setP("extent", 0.5); });
      double x0 = 0, y0 = 0, z0 = 0, x1 = 0, y1 = 0, z1 = 0;
      if (!o.body().isNull()) bounds(o, x0, y0, z0, x1, y1, z1);
      check(ho.ok && isPart(o, kBox + half) && std::fabs(x0) < 1e-6 && std::fabs(x1 - 43) < 1e-6 && std::fabs(y0 + 3) < 1e-6 && std::fabs(y1 - 30) < 1e-6 &&
                inside(o, gp_Pnt(20, -1.5, 18)) && inside(o, gp_Pnt(41.5, 15, 18)) && !inside(o, gp_Pnt(-1.5, 15, 18)) && !inside(o, gp_Pnt(20, -1.5, 14)),
            "drawn on the other face at that corner it sets off along the front instead: the front and the right side (" + said(o, kBox + half) +
                ", x " + num(x0) + " to " + num(x1) + ", y " + num(y0) + " to " + num(y1) + " " + ho.error + ")");
      // A quarter of the way: 35 of the 140, which stops on the middle of the second edge.
      const auto quarter = o.transact("quarter", [&] { o.feature(os)->setP("extent", 0.25); });
      check(quarter.ok && isPart(o, kBox + 12 * 35.0), "and a quarter of the way round is the first 35 of it (" + said(o, kBox + 12 * 35.0) + " " + quarter.error + ")");
    }
    d.transact("all", [&] { d.feature(sw)->setP("extent", 1); });
    // Inside the box instead, and cut: a rebate all round the top.
    Document c;
    boxOf(c, 40, 30, 20);
    const FeatureId in = profileOn(c, gp_Pnt(20, 0, 20), gp_Dir(1, 0, 0), gp_Dir(0, 1, 0), gp_Pnt(20, 0, 16), gp_Pnt(20, 3, 20));
    const double rebate = (40.0 * 30 - 34 * 24) * 4;
    const auto cut = c.transact("sweep", [&] { c.addSweepAlong(in, {faceAt(c, gp_Pnt(20, 15, 20))}, false, 2); });
    check(cut.ok && isPart(c, kBox - rebate), "cut, with the profile inside the box, it is a rebate all round the top (" + said(c, kBox - rebate) + " " + cut.error + ")");
    // A face and an edge together are not a path.
    const auto both = d.transact("both", [&] { d.feature(sw)->refs = {top, edgeAt(d, gp_Pnt(20, 0, 0))}; d.feature(sw)->props["pathRefs"] = "2"; });
    check(!both.ok && both.error.find("not both") != std::string::npos, "a face and an edge together are refused (\"" + both.error + "\")");
  }
  {
    // The same profile, given other faces to follow. Round the FRONT of the
    // box it stands 3 off the face and reaches 4 in from its edge: a frame
    // raised on the front, not a ledge round the top.
    Document d;
    boxOf(d, 40, 30, 20);
    const FeatureId prof = profileOn(d, gp_Pnt(20, 0, 20), gp_Dir(1, 0, 0), gp_Dir(0, 1, 0), gp_Pnt(20, -3, 16), gp_Pnt(20, 0, 20));
    const double raised = (40.0 * 20 - 32 * 12) * 3;
    const auto r = d.transact("sweep", [&] { d.addSweepAlong(prof, {faceAt(d, gp_Pnt(20, 0, 10))}, false, 1); });
    check(r.ok && isPart(d, kBox + raised) && inside(d, gp_Pnt(20, -1.5, 2)) && inside(d, gp_Pnt(2, -1.5, 10)) && !inside(d, gp_Pnt(20, -1.5, 10)),
          "round the front face instead, the same profile is a frame raised on the front (" + said(d, kBox + raised) + " " + r.error + ")");
    // Round the bottom, whose boundary the kernel keeps the other way about.
    Document b;
    boxOf(b, 40, 30, 20);
    const FeatureId low = profileOn(b, gp_Pnt(20, 0, 0), gp_Dir(1, 0, 0), gp_Dir(0, 1, 0), gp_Pnt(20, -3, 0), gp_Pnt(20, 0, 4));
    const double frame = (46.0 * 36 - 40 * 30) * 4;
    FeatureId sw = 0;
    const auto rb = b.transact("sweep", [&] { sw = b.addSweepAlong(low, {faceAt(b, gp_Pnt(20, 15, 0))}, false, 1); });
    check(rb.ok && isPart(b, kBox + frame), "round the bottom face: a ledge round the bottom (" + said(b, kBox + frame) + " " + rb.error + ")");
    if (rb.ok) {
      const auto half = b.transact("half", [&] { b.feature(sw)->setP("extent", 0.5); });
      check(half.ok && isPart(b, kBox + frame / 2), "and half of it, from the profile (" + said(b, kBox + frame / 2) + " " + half.error + ")");
    }
  }

  // -------------------------------------------------- a face that is not flat
  std::printf("\n-- a round face: the sweep is held to it\n");
  {
    // A cylinder: its side wraps right round and has a rim at each end. The
    // rim the profile is at is the one followed.
    Document d;
    d.transact("cylinder", [&] { d.addCylinderOp(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1), 30, 40, 0); });
    const double cyl = M_PI * 900 * 40, ring = M_PI * (33.0 * 33 - 900) * 4;
    const ElementKey side = roundFace(d);
    const FeatureId prof = profileOn(d, gp_Pnt(30, 0, 40), gp_Dir(0, -1, 0), gp_Dir(1, 0, 0), gp_Pnt(30, 0, 36), gp_Pnt(33, 0, 40));
    const auto r = d.transact("sweep", [&] { d.addSweepAlong(prof, {side}, false, 1); });
    check(r.ok && isPart(d, cyl + ring, 0.5) && inside(d, gp_Pnt(0, 31.5, 38)) && !inside(d, gp_Pnt(0, 31.5, 2)),
          "the side of a cylinder, the profile at its top rim: a collar round the top (" + said(d, cyl + ring) + " " + r.error + ")");
    Document b;
    b.transact("cylinder", [&] { b.addCylinderOp(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1), 30, 40, 0); });
    const FeatureId low = profileOn(b, gp_Pnt(30, 0, 0), gp_Dir(0, -1, 0), gp_Dir(1, 0, 0), gp_Pnt(30, 0, 0), gp_Pnt(33, 0, 4));
    const auto rb = b.transact("sweep", [&] { b.addSweepAlong(low, {roundFace(b)}, false, 1); });
    check(rb.ok && isPart(b, cyl + ring, 0.5) && inside(b, gp_Pnt(0, 31.5, 2)) && !inside(b, gp_Pnt(0, 31.5, 38)),
          "the profile at its bottom rim: the collar is round the bottom (" + said(b, cyl + ring) + " " + rb.error + ")");
    // A ball has no boundary at all.
    Document s;
    s.transact("ball", [&] { s.addSphere(gp_Pnt(0, 0, 0), 20, 0); });
    ElementKey skin;
    for (const auto& k : s.body().keys()) if (k.kind == Kind::Face) skin = k;
    const FeatureId sp = profileOn(s, gp_Pnt(20, 0, 0), gp_Dir(0, -1, 0), gp_Dir(1, 0, 0), gp_Pnt(20, 0, -2), gp_Pnt(23, 0, 2));
    const auto rs = s.transact("sweep", [&] { s.addSweepAlong(sp, {skin}, false, 1); });
    check(!rs.ok && rs.error.find("no one boundary") != std::string::npos, "a ball's face has no boundary to go round, and says so (\"" + rs.error + "\")");
  }
  {
    // A cylinder cut off on a slant. Its top rim is an ellipse, tilted; the
    // wall under it is upright. A collar that follows the FACE stays 3 thick
    // against the wall all the way round. (Left to itself the profile would
    // keep its attitude to the tilted rim instead and lean in and out of the
    // wall as it went.)
    auto build = [](Document& d, FeatureId& prof, ElementKey& side, ElementKey& rim) {
      d.transact("cylinder", [&] { d.addCylinderOp(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1), 30, 80, 0); });
      d.transact("slant", [&] { d.addSplitBody(gp_Pnt(0, 0, 40), gp_Dir(gp_Vec(-0.8, 0, 1)), false); });
      double x0, y0, z0, x1, y1, z1;
      bounds(d, x0, y0, z0, x1, y1, z1);
      const bool lower = z0 < 1;                       // which half was kept
      side = roundFace(d);
      rim = edgeOfType(d, GeomAbs_Ellipse);
      // Square to the rim where it passes (0, 30, 40): out from the wall by
      // 3, and 4 along the wall into the part. It starts 1 inside the wall
      // and 1 past the rim, the way a profile meant to join is drawn: a flat
      // profile cannot lie flush against a round wall, and one whose corner
      // is exactly on the rim leaves the kernel a join it may not manage.
      const gp_Vec t = gp_Vec(-30, 0, -24).Normalized();
      const gp_Vec out(0, 1, 0), along = t.Crossed(out) * (lower ? 1.0 : -1.0);   // along the wall, into the part
      const gp_Pnt at(0, 30, 40);
      prof = profileOn(d, at, gp_Dir(t), gp_Dir(out), at.Translated(out * -1 + along * -1), at.Translated(out * 3 + along * 4));
      return lower;
    };
    // Round the rim: is there material 2.5 out from the wall, and none 3.5 out?
    auto hugsWall = [](const TopoDS_Shape& s, bool lower, std::string& where) {
      bool ok = true;
      for (double th : {0.1, 0.8, 1.5, 2.4, 3.1, 4.0, 4.7, 5.5}) {
        const double x = std::cos(th), y = std::sin(th), z = 40 + 24 * x + (lower ? -1.5 : 1.5);
        const bool in = BRepClass3d_SolidClassifier(s, gp_Pnt(32.5 * x, 32.5 * y, z), 1e-7).State() == TopAbs_IN;
        const bool past = BRepClass3d_SolidClassifier(s, gp_Pnt(33.5 * x, 33.5 * y, z), 1e-7).State() == TopAbs_IN;
        if (!in || past) { ok = false; where += " " + num(th); }
      }
      return ok;
    };
    // The smaller of a model's bodies: the sweep, when it is a body of its own.
    auto smaller = [](const Document& d) {
      TopoDS_Shape least;
      double v = 1e300;
      for (TopExp_Explorer e(d.body().shape(), TopAbs_SOLID); e.More(); e.Next()) {
        GProp_GProps g;
        BRepGProp::VolumeProperties(e.Current(), g);
        if (g.Mass() < v) { v = g.Mass(); least = e.Current(); }
      }
      return least;
    };
    Document d;
    FeatureId prof = 0;
    ElementKey side, rim;
    const bool lower = build(d, prof, side, rim);
    const double before = vol(d);
    check(named(side) && named(rim) && std::fabs(before - M_PI * 900 * 40) < 1, "a cylinder cut on a slant has a round side and an elliptical rim");
    FeatureId sw = 0;
    const auto r = d.transact("sweep", [&] { sw = d.addSweepAlong(prof, {side}, false, 1); });
    std::string where;
    const double collar = vol(d) - before;
    // What is added: the 4 x 5 section less the 1 x 4 of it inside the wall,
    // each round the ellipse its middle runs along (about 31 x 39.7, and
    // 29.5 x 37.8, in radius).
    const double about = 20 * 223.0 - 4 * 212.0;
    check(r.ok && sound(d) && solids(d) == 1 && std::fabs(collar - about) < about * 0.04,
          "its side picked as the path: a collar round the slanted rim (" + num(collar) + " added, about " + num(about) + ", " +
              std::to_string(solids(d)) + " solid " + r.error + ")");
    const bool hugs = r.ok && hugsWall(d.body().shape(), lower, where);
    check(hugs, "the collar is 3 thick against the wall all the way round: it follows the face" +
                    (where.empty() ? std::string() : " (not at" + where + ")"));
    if (r.ok) {
      // The rim picked as an EDGE, and the side picked as the guide surface: the same.
      const auto guided = d.transact("edge and guide", [&] { d.feature(sw)->refs = {rim, side}; d.feature(sw)->props["pathRefs"] = "1"; });
      where.clear();
      check(guided.ok && sound(d) && solids(d) == 1 && std::fabs(vol(d) - before - collar) < 1 && hugsWall(d.body().shape(), lower, where),
            "the rim picked as an edge with the side as its guide surface is the same collar (" + num(vol(d) - before) + " " + guided.error + ")");
      // The rim as an edge with NO guide: the profile keeps to the tilted
      // rim instead, and the collar leans through the wall.
      const auto alone = d.transact("edge alone", [&] { d.feature(sw)->refs = {rim}; d.feature(sw)->setP("op", 0); });
      where.clear();
      const bool leans = alone.ok && solids(d) == 2 && !hugsWall(smaller(d), lower, where);
      check(leans, "the rim as an edge with no guide leans away from the wall: the face is what held it (off it at" + where + ")");
      // Half way round, still held to the wall.
      const auto half = d.transact("half", [&] { d.feature(sw)->refs = {side}; d.feature(sw)->setP("op", 1); d.feature(sw)->setP("extent", 0.5); });
      check(half.ok && sound(d) && solids(d) == 1 && vol(d) - before > collar * 0.3 && vol(d) - before < collar * 0.7,
            "and stopped half way round it is about half of it (" + num(vol(d) - before) + ", " + std::to_string(solids(d)) +
                " solid" + (sound(d) ? " " : ", UNSOUND ") + half.error + ")");
    }
  }

  // ---------------------------------------------- faces with round boundaries
  std::printf("\n-- flat faces with round boundaries\n");
  {
    // The flat end of a cylinder: one circle, no corner, and a flat face to
    // hold the profile. The same collar its side gives.
    Document d;
    d.transact("cylinder", [&] { d.addCylinderOp(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1), 30, 40, 0); });
    const double cyl = M_PI * 900 * 40, ring = M_PI * (33.0 * 33 - 900) * 4;
    const ElementKey end = faceAt(d, gp_Pnt(0, 0, 40));
    const FeatureId prof = profileOn(d, gp_Pnt(30, 0, 40), gp_Dir(0, -1, 0), gp_Dir(1, 0, 0), gp_Pnt(30, 0, 36), gp_Pnt(33, 0, 40));
    FeatureId sw = 0;
    const auto r = d.transact("sweep", [&] { sw = d.addSweepAlong(prof, {end}, false, 1); });
    check(named(end) && r.ok && isPart(d, cyl + ring, 0.5) && inside(d, gp_Pnt(0, 31.5, 38)) && !inside(d, gp_Pnt(0, 31.5, 34)),
          "the flat end of a cylinder: a collar round its rim (" + said(d, cyl + ring) + " " + r.error + ")");
    if (r.ok) {
      const auto half = d.transact("half", [&] { d.feature(sw)->setP("extent", 0.5); });
      check(half.ok && isPart(d, cyl + ring / 2, 0.5), "and half way round it, half the collar (" + said(d, cyl + ring / 2) + " " + half.error + ")");
    }

    // A box with its four upright edges rounded: the top is a rectangle with
    // round corners, and its boundary runs on smoothly all the way.
    Document b;
    boxOf(b, 40, 30, 20);
    b.transact("round the uprights", [&] {
      b.addFilletByKeys({edgeAt(b, gp_Pnt(0, 0, 10)), edgeAt(b, gp_Pnt(40, 0, 10)), edgeAt(b, gp_Pnt(40, 30, 10)), edgeAt(b, gp_Pnt(0, 30, 10))}, 5, false);
    });
    const double before = vol(b);
    const FeatureId bp = profileOn(b, gp_Pnt(20, 0, 20), gp_Dir(1, 0, 0), gp_Dir(0, 1, 0), gp_Pnt(20, -3, 16), gp_Pnt(20, 0, 20));
    // 3 out and 4 down: along the straight sides, and round each corner from 5 in radius to 8.
    const double band = 12 * (2 * 30.0 + 2 * 20.0) + M_PI * (64 - 25) * 4;
    FeatureId bs = 0;
    const auto rb = b.transact("sweep", [&] { bs = b.addSweepAlong(bp, {faceAt(b, gp_Pnt(20, 15, 20))}, false, 1); });
    check(std::fabs(before - (kBox - (4 - M_PI) * 25 * 20)) < 0.01 && rb.ok && isPart(b, before + band, 0.5) &&
              inside(b, gp_Pnt(41.5, 15, 18)) && inside(b, gp_Pnt(40 - 5 + 6.5 * M_SQRT1_2, 5 - 6.5 * M_SQRT1_2, 18)) && !inside(b, gp_Pnt(42, -2, 18)),
          "a rectangle with round corners: a ledge that goes round the corners with it (" + said(b, before + band) + " " + rb.error + ")");
    if (rb.ok) {
      const auto half = b.transact("half", [&] { b.feature(bs)->setP("extent", 0.5); });
      check(half.ok && isPart(b, before + band / 2, 0.5), "and half way round it, half the ledge (" + said(b, before + band / 2) + " " + half.error + ")");
    }
  }

  // ---------------------------------------------- a curved face with corners
  std::printf("\n-- a curved face with corners: the face a rounded edge leaves\n");
  {
    // The top front edge of the box rounded off, 8 in radius. What is left
    // where it was is a quarter of a cylinder: a straight edge along each
    // side of it and an arc at each end, meeting at four square corners.
    auto build = [](Document& d, ElementKey& patch) {
      boxOf(d, 40, 30, 20);
      d.transact("round", [&] { d.addFilletByKeys({edgeAt(d, gp_Pnt(20, 0, 20))}, 8, false); });
      patch = roundFace(d);
    };
    // The smaller of a model's bodies: the sweep, when it is a body of its own.
    auto smaller = [](const Document& d) {
      TopoDS_Shape least;
      double v = 1e300;
      for (TopExp_Explorer e(d.body().shape(), TopAbs_SOLID); e.More(); e.Next()) {
        GProp_GProps g;
        BRepGProp::VolumeProperties(e.Current(), g);
        if (g.Mass() < v) { v = g.Mass(); least = e.Current(); }
      }
      return least;
    };
    auto volumeOf = [](const TopoDS_Shape& s) { if (s.IsNull()) return 0.0; GProp_GProps g; BRepGProp::VolumeProperties(s, g); return g.Mass(); };
    auto in = [](const TopoDS_Shape& s, const gp_Pnt& p) { return !s.IsNull() && BRepClass3d_SolidClassifier(s, p, 1e-7).State() == TopAbs_IN; };
    Document d;
    ElementKey patch;
    build(d, patch);
    const double before = vol(d);
    check(named(patch) && std::fabs(before - (kBox - (4 - M_PI) * 16 * 40)) < 0.01, "a box with one edge rounded has a quarter-round face");
    // Half way along the face's lower edge and square to it: 2 out from the
    // face and 1 into the part, 2 onto the face and 1 past its edge.
    const FeatureId prof = profileOn(d, gp_Pnt(20, 0, 12), gp_Dir(1, 0, 0), gp_Dir(0, 1, 0), gp_Pnt(20, -2, 11), gp_Pnt(20, 1, 14));
    FeatureId sw = 0;
    const auto own = d.transact("sweep", [&] { sw = d.addSweepAlong(prof, {patch}, false, 0); });
    // A 3 x 3 bead: along each straight side (39, between the middles of the
    // two end runs) and a quarter turn at 8.5 at each end, less the 1 that the
    // mitres take off the ends of each arc.
    const double about = 9 * (2 * 39.0 + 2 * (8.5 * M_PI / 2 - 1));
    const TopoDS_Shape bead = own.ok && solids(d) == 2 ? smaller(d) : TopoDS_Shape();
    check(own.ok && sound(d) && solids(d) == 2 && std::fabs(volumeOf(bead) - about) < about * 0.03,
          "round its boundary, as a body of its own: a bead round all four sides (" + num(volumeOf(bead)) + ", about " + num(about) + ", " +
              std::to_string(solids(d)) + " solids " + own.error + ")");
    // On each side it stands 2 off the face, and the middle of the face is bare.
    const double s45 = M_SQRT1_2;
    check(in(bead, gp_Pnt(10, -1, 12.5)) && in(bead, gp_Pnt(39, 8 - 9 * s45, 12 + 9 * s45)) && in(bead, gp_Pnt(10, 7.5, 21)) &&
              in(bead, gp_Pnt(1, 8 - 9 * s45, 12 + 9 * s45)) && !in(bead, gp_Pnt(20, 8 - 9 * s45, 12 + 9 * s45)) &&
              in(bead, gp_Pnt(40.5, -1, 11.5)) && !in(bead, gp_Pnt(39, 8 - 10.5 * s45, 12 + 10.5 * s45)),
          "it follows the face: along both straight edges and round both arcs, 2 off the face, with its corners filled");
    const auto joined = d.transact("join", [&] { d.feature(sw)->setP("op", 1); });
    check(joined.ok && sound(d) && solids(d) == 1 && vol(d) - before > 0.55 * about && vol(d) - before < 0.85 * about,
          "joined, it is one part with the bead raised on it (" + num(vol(d) - before) + " added of " + num(about) + ", " +
              std::to_string(solids(d)) + " solid " + joined.error + ")");
    const auto cut = d.transact("cut", [&] { d.feature(sw)->setP("op", 2); });
    check(cut.ok && sound(d) && solids(d) == 1 && before - vol(d) > 0.15 * about && before - vol(d) < 0.45 * about,
          "cut, it is a groove round the face's edge (" + num(before - vol(d)) + " taken of " + num(about) + " " + cut.error + ")");
    // Half way round, from the profile.
    const auto half = d.transact("half", [&] { d.feature(sw)->setP("op", 0); d.feature(sw)->setP("extent", 0.5); });
    const TopoDS_Shape halfBead = half.ok && solids(d) == 2 ? smaller(d) : TopoDS_Shape();
    check(half.ok && sound(d) && solids(d) == 2 && std::fabs(volumeOf(halfBead) - about / 2) < about * 0.05,
          "and half way round it is about half the bead (" + num(volumeOf(halfBead)) + " of " + num(about) + " " + half.error + ")");

    // The profile at a CORNER of that face, on the box's end.
    Document c;
    ElementKey cp;
    build(c, cp);
    const FeatureId atCorner = profileOn(c, gp_Pnt(0, 0, 12), gp_Dir(1, 0, 0), gp_Dir(0, 1, 0), gp_Pnt(0, -2, 11), gp_Pnt(0, 1, 14));
    FeatureId cs = 0;
    const auto rc = c.transact("sweep", [&] { cs = c.addSweepAlong(atCorner, {cp}, false, 0); });
    const TopoDS_Shape cornerBead = rc.ok && solids(c) == 2 ? smaller(c) : TopoDS_Shape();
    check(rc.ok && sound(c) && solids(c) == 2 && std::fabs(volumeOf(cornerBead) - about) < about * 0.03,
          "with the profile at a corner of the face it is the same bead (" + num(volumeOf(cornerBead)) + ", about " + num(about) + " " + rc.error + ")");
  }
  {
    // A join that joins nothing is said, not left as two bodies that look
    // like one: a bar outside the box that only touches it along an edge.
    Document d;
    boxOf(d, 40, 30, 20);
    const FeatureId clear = profileOn(d, gp_Pnt(0, 0, 20), gp_Dir(1, 0, 0), gp_Dir(0, 1, 0), gp_Pnt(0, -3, 20), gp_Pnt(0, 0, 23));
    const auto touching = d.transact("sweep", [&] { d.addSweepAlong(clear, {edgeAt(d, gp_Pnt(20, 0, 20))}, false, 1); });
    check(!touching.ok && touching.error.find("does not join") != std::string::npos && isPart(d, kBox),
          "a sweep that only touches the body along an edge is not called joined (\"" + touching.error + "\")");
  }

  // ------------------------------------------------------------- a lost edge
  std::printf("\n-- an edge that is no longer there\n");
  {
    Document d;
    boxOf(d, 40, 30, 20);
    const ElementKey edge = edgeAt(d, gp_Pnt(20, 0, 20));
    const FeatureId prof = profileOn(d, gp_Pnt(0, 0, 20), gp_Dir(1, 0, 0), gp_Dir(0, 1, 0), gp_Pnt(0, -3, 17), gp_Pnt(0, 3, 23));
    FeatureId sw = 0;
    d.transact("sweep", [&] { sw = d.addSweepAlong(prof, {edge}, false, 1); });
    const double had = vol(d);
    // The edge rounded off BEFORE the sweep in the timeline: at the sweep's
    // place there is a round face where the edge was.
    const auto gone = d.transact("round it first", [&] {
      const FeatureId fl = d.addFilletByKeys({edge}, 2, false);
      d.moveFeature(fl, d.indexOf(sw));
    });
    check(!gone.ok && gone.error.find("gone") != std::string::npos, "the edge rounded away upstream: the sweep says its edge is gone (\"" + gone.error + "\")");
    check(gone.lostRefs > 0, "and it is counted as a lost reference");
    check(isPart(d, had), "the edit is refused and the model is as it was (" + said(d, had) + ")");
    // A name that never named anything.
    ElementKey never = edge;
    never.seed ^= 0x5A5A5A5Aull;
    const auto bad = d.transact("no such edge", [&] { d.feature(sw)->refs = {never}; });
    check(!bad.ok && bad.error.find("gone") != std::string::npos && isPart(d, had), "an edge name that names nothing is an error, not a crash (\"" + bad.error + "\")");
    // And a face name that names nothing on the body.
    Document e;
    boxOf(e, 40, 30, 20);
    ElementKey top = faceAt(e, gp_Pnt(20, 15, 20));
    const FeatureId p2 = profileOn(e, gp_Pnt(20, 0, 20), gp_Dir(1, 0, 0), gp_Dir(0, 1, 0), gp_Pnt(20, -3, 16), gp_Pnt(20, 0, 20));
    top.seed ^= 0x5A5A5A5Aull;
    const auto noFace = e.transact("no such face", [&] { e.addSweepAlong(p2, {top}, false, 1); });
    check(!noFace.ok && noFace.error.find("face") != std::string::npos && noFace.error.find("gone") != std::string::npos,
          "a face that is not there is said to be gone too (\"" + noFace.error + "\")");
  }

  // --------------------------------------------------------------- with a rail
  std::printf("\n-- with a guide rail, and beside a path that is a sketch\n");
  {
    Document d;
    boxOf(d, 40, 30, 20);
    const ElementKey edge = edgeAt(d, gp_Pnt(20, 0, 20));
    FeatureId prof = 0, rail = 0, sw = 0;
    d.transact("profile", [&] { prof = d.addSketch(); d.setSketchPlane(prof, gp_Pnt(0, 0, 20), gp_Dir(1, 0, 0), gp_Dir(0, 1, 0)); d.sketchOf(prof)->addCircle(0, 0, 3); });
    // In the plane of the top: from the profile's edge, 3 out, to 6 out at the far end.
    d.transact("rail", [&] { rail = d.addSketch(); d.setSketchPlane(rail, gp_Pnt(0, 0, 20), gp_Dir(0, 0, 1), gp_Dir(1, 0, 0)); d.sketchOf(rail)->addLine(0, -3, 40, -6); });
    const auto r = d.transact("sweep", [&] {
      sw = d.addSweepAlong(prof, {edge}, false, 0);
      d.feature(sw)->profiles.push_back(rail);
      d.feature(sw)->setP("railScale", 1);
    });
    const double cone = M_PI / 3 * 40 * (9 + 36 + 18);
    check(r.ok && sound(d) && solids(d) == 2 && std::fabs(vol(d) - (kBox + cone)) < cone * 2e-3,
          "an edge as the path and a sketch line as the rail: the profile grows to the rail (" + said(d, kBox + cone) + " " + r.error + ")");
    check(d.feature(sw)->profiles.size() == 3 && d.feature(sw)->profiles[1] == 0 && d.feature(sw)->profiles[2] == rail,
          "the rail's sketch keeps its place after the empty path sketch");
  }
  {
    // A sketch path is what it always was.
    Document d;
    FeatureId prof = 0, path = 0;
    d.transact("profile", [&] { prof = d.addSketch(); square(*d.sketchOf(prof), -10, -2, 20, 4); });
    d.transact("path", [&] { path = d.addSketch(); d.setSketchPlane(path, gp_Pnt(), gp_Dir(0, -1, 0), gp_Dir(1, 0, 0)); d.sketchOf(path)->addLine(0, 0, 0, 50); });
    FeatureId sw = 0;
    const auto r = d.transact("sweep", [&] { sw = d.addSweep(prof, path, false, 0); });
    check(r.ok && isPart(d, 4000) && d.feature(sw)->refs.empty() && !d.feature(sw)->props.count("pathRefs"),
          "a sweep along a sketch is as before, and carries nothing new (" + said(d, 4000) + ")");
  }

  // ------------------------------------------------------ awkward combinations
  std::printf("\n-- awkward combinations: a sound part, or a refusal in words\n");
  {
    // What each of these comes to is the kernel's to say; what is promised is
    // that it is never a part that does not hold together.
    auto outcome = [](const Document& d, const RecomputeReport& r) {
      return r.ok ? "built, " + num(vol(d)) + (sound(d) ? "" : " UNSOUND") : "refused: \"" + r.error + "\"";
    };
    Document d;
    boxOf(d, 40, 30, 20);
    const ElementKey front = edgeAt(d, gp_Pnt(20, 0, 20));
    // A profile that does not touch its path is not moved onto it: it is
    // carried along beside the edge, as far off as it was drawn.
    const FeatureId off = profileOn(d, gp_Pnt(0, 0, 20), gp_Dir(1, 0, 0), gp_Dir(0, 1, 0), gp_Pnt(0, -8, 16), gp_Pnt(0, -5, 20));
    FeatureId sw = 0;
    const auto away = d.transact("beside", [&] { sw = d.addSweepAlong(off, {front}, false, 0); });
    check(away.ok && sound(d) && solids(d) == 2 && std::fabs(vol(d) - (kBox + 12 * 40)) < 1e-3,
          "a profile drawn 5 off the edge is swept 5 off the edge, not pulled onto it (" + said(d, kBox + 12 * 40) + " " + away.error + ")");
    {
      double x0, y0, z0, x1, y1, z1;
      bounds(d, x0, y0, z0, x1, y1, z1);
      check(std::fabs(y0 + 8) < 1e-6 && std::fabs(x0) < 1e-6 && std::fabs(x1 - 40) < 1e-6, "it runs the edge's length, 5 to 8 out from it");
    }

    // The rest on a profile that is on its path: 3 out and 4 down at the
    // start of the top front edge, swept along that edge as a body of its own.
    Document e;
    boxOf(e, 40, 30, 20);
    const ElementKey eFront = edgeAt(e, gp_Pnt(20, 0, 20)), eRight = edgeAt(e, gp_Pnt(40, 15, 20));
    const ElementKey eTop = faceAt(e, gp_Pnt(20, 15, 20));
    const FeatureId prof = profileOn(e, gp_Pnt(0, 0, 20), gp_Dir(1, 0, 0), gp_Dir(0, 1, 0), gp_Pnt(0, -3, 16), gp_Pnt(0, 0, 20));
    FeatureId es = 0;
    e.transact("sweep", [&] { es = e.addSweepAlong(prof, {eFront}, false, 0); });
    auto tried = [&](const char* what, const std::function<void(Feature&)>& edit) {
      const auto r = e.transact(what, [&] { edit(*e.feature(es)); });
      check(!r.ok || sound(e), std::string(what) + ": " + outcome(e, r));
      // Back to the plain sweep along the one edge.
      e.transact("back", [&] {
        Feature& f = *e.feature(es);
        f.refs = {eFront}; f.props["pathRefs"] = "1";
        f.setP("twist", 0); f.setP("scale", 1); f.setP("extent", 1);
      });
    };
    tried("twisted a quarter turn round a corner", [&](Feature& f) { f.refs = {eFront, eRight}; f.props["pathRefs"] = "2"; f.setP("twist", M_PI / 2); });
    tried("scaled to half round a corner", [&](Feature& f) { f.refs = {eFront, eRight}; f.props["pathRefs"] = "2"; f.setP("scale", 0.5); });
    tried("scaled to half all the way round a face", [&](Feature& f) { f.refs = {eTop}; f.setP("scale", 0.5); });
    tried("half way round a face and scaled to half", [&](Feature& f) { f.refs = {eTop}; f.setP("scale", 0.5); f.setP("extent", 0.5); });
    // Round a face a twist is not applied: the face holds the profile.
    const double frame = (46.0 * 36 - 40 * 30) * 4;
    const auto held = e.transact("twist round a face", [&] { e.feature(es)->refs = {eTop}; e.feature(es)->setP("twist", M_PI / 2); });
    check(held.ok && sound(e) && solids(e) == 2 && std::fabs(vol(e) - (kBox + frame)) < 1e-3,
          "a twist asked for round a face is not applied - the face holds the profile: the plain ledge (" + said(e, kBox + frame) + " " + held.error + ")");
  }

  // ------------------------------------------------------------ save and load
  std::printf("\n-- through a file\n");
  {
    const std::string dir = std::filesystem::temp_directory_path().string();
    Document d;
    const FeatureId box = boxOf(d, 40, 30, 20);
    const ElementKey edge = edgeAt(d, gp_Pnt(20, 0, 20)), right = edgeAt(d, gp_Pnt(40, 15, 20));
    const FeatureId prof = profileOn(d, gp_Pnt(0, 0, 20), gp_Dir(1, 0, 0), gp_Dir(0, 1, 0), gp_Pnt(0, -3, 16), gp_Pnt(0, 0, 20));
    FeatureId sw = 0;
    d.transact("sweep", [&] { sw = d.addSweepAlong(prof, {edge, right}, false, 1); });
    const double had = vol(d);
    const std::string file = dir + "/facecad_sweeppath_edges.fcad";
    const IoResult saved = saveDocument(d, file);
    Document back;
    const IoResult loaded = saved.ok ? loadDocument(file, back) : saved;
    check(saved.ok && loaded.ok, "a sweep along two edges saves and loads (" + saved.error + loaded.error + ")");
    const Feature* f = back.feature(sw);
    check(f && f->kind == FeatureKind::Sweep && f->refs == d.feature(sw)->refs && f->profiles == d.feature(sw)->profiles &&
              f->props.count("pathRefs") && f->props.at("pathRefs") == "2",
          "it comes back with its edges' names, its profile and no path sketch");
    check(isPart(back, had), "and builds the same part (" + said(back, had) + ")");
    const auto longer = back.transact("longer", [&] { back.feature(box)->setP("dx", 60); });
    check(longer.ok && isPart(back, 60.0 * 30 * 20 + 12 * (60 + 1.5) + 12 * (30 + 1.5)),
          "the loaded sweep still follows the box when the box changes (" + said(back, 60.0 * 30 * 20 + 12 * (60 + 1.5) + 12 * (30 + 1.5)) + " " + longer.error + ")");

    // Round a face, with a guide surface picked as well: both kinds of reference in one feature.
    Document g;
    boxOf(g, 40, 30, 20);
    const ElementKey top = faceAt(g, gp_Pnt(20, 15, 20));
    const FeatureId gp = profileOn(g, gp_Pnt(20, 0, 20), gp_Dir(1, 0, 0), gp_Dir(0, 1, 0), gp_Pnt(20, -3, 16), gp_Pnt(20, 0, 20));
    FeatureId gs = 0;
    const auto gr = g.transact("sweep", [&] { gs = g.addSweepAlong(gp, {top}, false, 1); g.feature(gs)->refs.push_back(top); });
    const double frame = (46.0 * 36 - 40 * 30) * 4;
    check(gr.ok && isPart(g, kBox + frame), "a face as the path with a guide surface picked too (" + said(g, kBox + frame) + " " + gr.error + ")");
    const std::string file2 = dir + "/facecad_sweeppath_face.fcad";
    Document g2;
    const IoResult s2 = saveDocument(g, file2);
    const IoResult l2 = s2.ok ? loadDocument(file2, g2) : s2;
    check(s2.ok && l2.ok && isPart(g2, kBox + frame) && g2.feature(gs) && g2.feature(gs)->refs.size() == 2,
          "saves and loads as the same part, path and guide both (" + said(g2, kBox + frame) + " " + s2.error + l2.error + ")");
    std::filesystem::remove(file);
    std::filesystem::remove(file2);
  }

  std::printf("\n%s (%d failure%s)\n", failures ? "FAILED" : "all sweep-path checks passed", failures, failures == 1 ? "" : "s");
  return failures ? 1 : 0;
}
