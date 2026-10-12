// What Project brings into a sketch: a model as it is seen looking straight
// at the sketch's plane. A circle seen edge-on is a line; a cylinder seen from
// beside it is a rectangle, two of whose sides are no edge of the model.

#include "SketchProject.hpp"
#include "Document.hpp"

#include <BRepFilletAPI_MakeFillet.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCone.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakeSphere.hxx>
#include <BRepPrimAPI_MakeTorus.hxx>
#include <BRepAdaptor_Curve.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <gp_Ax3.hxx>

#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

using fc::SeenCurve;
using K = SeenCurve::Kind;

static int failures = 0;
static void check(bool ok, const std::string& what) {
  std::printf("  %-76s %s\n", what.c_str(), ok ? "ok" : "FAIL");
  if (!ok) failures++;
}

struct Tally { int lines = 0, circles = 0, arcs = 0, ellipses = 0, splines = 0, outlines = 0, inPlane = 0; };
static Tally tally(const std::vector<SeenCurve>& v) {
  Tally t;
  for (const auto& c : v) {
    t.lines += c.kind == K::Line; t.circles += c.kind == K::Circle; t.arcs += c.kind == K::Arc;
    t.ellipses += c.kind == K::Ellipse; t.splines += c.kind == K::Spline;
    t.outlines += !c.outline.empty(); t.inPlane += c.inPlane;
  }
  return t;
}
static std::string said(const Tally& t) {
  return std::to_string(t.lines) + " lines, " + std::to_string(t.circles) + " circles, " + std::to_string(t.arcs) + " arcs, " +
         std::to_string(t.ellipses) + " ellipses, " + std::to_string(t.splines) + " splines";
}
static bool hasLine(const std::vector<SeenCurve>& v, double x1, double y1, double x2, double y2) {
  for (const auto& c : v) {
    if (c.kind != K::Line) continue;
    const bool fwd = std::hypot(c.x1 - x1, c.y1 - y1) < 1e-6 && std::hypot(c.x2 - x2, c.y2 - y2) < 1e-6;
    const bool rev = std::hypot(c.x1 - x2, c.y1 - y2) < 1e-6 && std::hypot(c.x2 - x1, c.y2 - y1) < 1e-6;
    if (fwd || rev) return true;
  }
  return false;
}
static bool hasCircle(const std::vector<SeenCurve>& v, double cx, double cy, double r) {
  for (const auto& c : v)
    if (c.kind == K::Circle && std::hypot(c.x1 - cx, c.y1 - cy) < 1e-6 && std::fabs(c.r - r) < 1e-6) return true;
  return false;
}
static bool rectangle(const std::vector<SeenCurve>& v, double x0, double y0, double x1, double y1) {
  return hasLine(v, x0, y0, x1, y0) && hasLine(v, x0, y1, x1, y1) && hasLine(v, x0, y0, x0, y1) && hasLine(v, x1, y0, x1, y1);
}

int main() {
  std::printf("a model as it is seen from a sketch plane\n");

  // The three planes a sketch is most often put on, each with the X and Y a
  // sketch on it has.
  const gp_Ax3 top(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1), gp_Dir(1, 0, 0));       // X across, Y up
  const gp_Ax3 front(gp_Pnt(0, 0, 0), gp_Dir(0, -1, 0), gp_Dir(1, 0, 0));    // X across, Z up
  const gp_Ax3 side(gp_Pnt(0, 0, 0), gp_Dir(1, 0, 0), gp_Dir(0, 1, 0));      // Y across, Z up

  std::printf("\n-- a cylinder, 10 in radius and 30 tall\n");
  {
    const TopoDS_Shape cyl = BRepPrimAPI_MakeCylinder(10, 30).Shape();
    const auto f = fc::seenFrom(cyl, front);
    const Tally tf = tally(f);
    check(tf.circles == 0 && tf.arcs == 0 && tf.ellipses == 0 && tf.splines == 0,
          "from the front there is not a circle in it: its round ends are seen edge-on (" + said(tf) + ")");
    check(tf.lines == 4 && rectangle(f, -10, 0, 10, 30), "it is a rectangle, 20 wide and 30 tall: four lines and no more");
    check(tf.outlines >= 1, "at least one of its upright sides is an outline, not an edge of the model");
    const auto s = fc::seenFrom(cyl, side);
    const Tally ts = tally(s);
    check(ts.lines == 4 && rectangle(s, -10, 0, 10, 30) && ts.circles + ts.arcs + ts.ellipses + ts.splines == 0,
          "from the side the same rectangle (" + said(ts) + ")");
    check(!hasLine(s, 0, 0, 0, 30), "with no line down the middle of it: the seam of its face is not an edge");
    const auto t = fc::seenFrom(cyl, top);
    const Tally tt = tally(t);
    check(tt.circles == 1 && tt.lines + tt.arcs + tt.ellipses + tt.splines == 0 && hasCircle(t, 0, 0, 10),
          "from above it is one circle: the top and the bottom are the same circle from there (" + said(tt) + ")");
    check(tt.inPlane == 1, "and that circle is the one that lies in the plane");
    // At a slant: the ends are ellipses, as wide as the cylinder and as tall
    // as the slant leaves them, and the sides are still two straight lines.
    const double tilt = M_PI / 6;
    const gp_Ax3 slant(gp_Pnt(0, 0, 0), gp_Dir(0, -std::sin(tilt), std::cos(tilt)), gp_Dir(1, 0, 0));
    const auto o = fc::seenFrom(cyl, slant);
    const Tally to = tally(o);
    bool flat = to.ellipses == 2;
    for (const auto& c : o)
      if (c.kind == K::Ellipse) flat = flat && std::fabs(c.r - 10 * std::cos(tilt)) < 1e-6 &&
                                       std::fabs(std::hypot(c.x2 - c.x1, c.y2 - c.y1) - 10 * std::sin(tilt)) < 1e-6;
    check(flat && to.lines == 2 && to.circles + to.arcs + to.splines == 0,
          "at a slant: two ellipses, 20 wide and 17.32 tall, and its two sides (" + said(to) + ")");
  }

  std::printf("\n-- a box\n");
  {
    const TopoDS_Shape box = BRepPrimAPI_MakeBox(40, 30, 20).Shape();
    const auto f = fc::seenFrom(box, front);
    const Tally tf = tally(f);
    check(tf.lines == 4 && rectangle(f, 0, 0, 40, 20) && tf.outlines == 0,
          "from the front: four lines, the back of it lying exactly behind the front (" + said(tf) + ")");
    const auto t = fc::seenFrom(box, top);
    const Tally tt = tally(t);
    check(tt.lines == 4 && rectangle(t, 0, 0, 40, 30) && tt.inPlane == 4,
          "from above: four lines, and they are the four that lie in the plane");
  }

  std::printf("\n-- round things\n");
  {
    const auto sph = fc::seenFrom(BRepPrimAPI_MakeSphere(5).Shape(), front);
    const Tally ts = tally(sph);
    check(ts.circles == 1 && hasCircle(sph, 0, 0, 5) && ts.lines + ts.arcs + ts.ellipses + ts.splines == 0,
          "a sphere is a circle from anywhere, and nothing else (" + said(ts) + ")");

    const auto cone = fc::seenFrom(BRepPrimAPI_MakeCone(10, 4, 20).Shape(), front);
    const Tally tc = tally(cone);
    check(tc.lines == 4 && hasLine(cone, -10, 0, 10, 0) && hasLine(cone, -4, 20, 4, 20) &&
          hasLine(cone, 10, 0, 4, 20) && hasLine(cone, -10, 0, -4, 20) && tc.circles + tc.arcs + tc.ellipses + tc.splines == 0,
          "a cone cut off at the top is a trapezium from the side (" + said(tc) + ")");

    const TopoDS_Shape torus = BRepPrimAPI_MakeTorus(20, 5).Shape();
    const auto ta = fc::seenFrom(torus, top);
    const Tally tta = tally(ta);
    check(tta.circles == 2 && hasCircle(ta, 0, 0, 25) && hasCircle(ta, 0, 0, 15) && tta.lines + tta.arcs + tta.ellipses + tta.splines == 0,
          "a ring from above: its outside and its hole (" + said(tta) + ")");
    const auto tf = fc::seenFrom(torus, front);
    const Tally ttf = tally(tf);
    check(ttf.circles == 2 && hasCircle(tf, 20, 0, 5) && hasCircle(tf, -20, 0, 5) && ttf.lines == 2 &&
          hasLine(tf, -20, 5, 20, 5) && hasLine(tf, -20, -5, 20, -5) && ttf.arcs + ttf.ellipses + ttf.splines == 0,
          "a ring from the side: the round of its tube at either end, joined along the top and the bottom (" + said(ttf) + ")");
  }

  std::printf("\n-- faces that are only part of a round\n");
  {
    // Half a cylinder, the half on the +Y side of a flat cut through its axis.
    const TopoDS_Shape half = BRepPrimAPI_MakeCylinder(10, 30, M_PI).Shape();
    const auto f = fc::seenFrom(half, front);
    const Tally tf = tally(f);
    // Its flat side is two faces that meet along the axis, so the rectangle's
    // top and bottom are each two edges end to end, with the axis between
    // them: seven lines that lie in the plane, and the round ends -- seen
    // edge-on, lying along those -- not said a second time.
    check(tf.lines == 7 && tf.inPlane == 7 && hasLine(f, -10, 0, -10, 30) && hasLine(f, 10, 0, 10, 30) && hasLine(f, 0, 0, 0, 30) &&
          !hasLine(f, -10, 0, 10, 0) && !hasLine(f, -10, 30, 10, 30) && tf.circles + tf.arcs + tf.ellipses + tf.splines == 0,
          "half a cylinder, seen facing its flat side: the edges of that side, and nothing drawn twice (" + said(tf) + ")");
    const auto s = fc::seenFrom(half, side);
    const Tally ts = tally(s);
    check(ts.lines == 4 && rectangle(s, 0, 0, 10, 30) && ts.circles + ts.arcs + ts.ellipses + ts.splines == 0,
          "seen along its flat side: half as wide, with ONE outline, where the round is furthest out (" + said(ts) + ")");

    // A box with its four upright edges rounded.
    TopoDS_Shape box = BRepPrimAPI_MakeBox(40, 30, 20).Shape();
    BRepFilletAPI_MakeFillet round(box);
    for (TopExp_Explorer ex(box, TopAbs_EDGE); ex.More(); ex.Next()) {
      BRepAdaptor_Curve c(TopoDS::Edge(ex.Current()));
      const gp_Pnt a = c.Value(c.FirstParameter()), b = c.Value(c.LastParameter());
      if (std::fabs(a.X() - b.X()) < 1e-9 && std::fabs(a.Y() - b.Y()) < 1e-9) round.Add(5, TopoDS::Edge(ex.Current()));
    }
    const TopoDS_Shape rounded = round.Shape();
    const auto t = fc::seenFrom(rounded, top);
    const Tally tt = tally(t);
    check(tt.lines == 4 && tt.arcs == 4 && tt.circles + tt.ellipses + tt.splines == 0 && hasLine(t, 5, 0, 35, 0),
          "a box with rounded corners, from above: four sides and four rounds (" + said(tt) + ")");
    const auto f2 = fc::seenFrom(rounded, front);
    const Tally tf2 = tally(f2);
    check(tf2.circles + tf2.arcs + tf2.ellipses + tf2.splines == 0 && hasLine(f2, 0, 0, 0, 20) && hasLine(f2, 40, 0, 40, 20),
          "from the front: straight lines only, and it is as wide as the box was - the rounds reach the sides (" + said(tf2) + ")");
  }

  std::printf("\n-- one edge at a time\n");
  {
    // The edge that started this: a whole circle standing square to the
    // plane, two of its points lying in the plane.
    const TopoDS_Shape cyl = BRepPrimAPI_MakeCylinder(10, 30).Shape();
    int circles = 0, asLines = 0, inPlane = 0;
    for (TopExp_Explorer ex(cyl, TopAbs_EDGE); ex.More(); ex.Next()) {
      BRepAdaptor_Curve c(TopoDS::Edge(ex.Current()));
      if (c.GetType() != GeomAbs_Circle) continue;
      ++circles;
      SeenCurve sc;
      if (fc::seenEdge(TopoDS::Edge(ex.Current()), front, sc)) {
        asLines += sc.kind == K::Line && std::fabs(std::hypot(sc.x2 - sc.x1, sc.y2 - sc.y1) - 20) < 1e-6;
        inPlane += sc.inPlane;
      }
    }
    check(circles >= 2 && asLines == circles, "each round end of a cylinder, seen edge-on, is a line as long as it is wide");
    check(inPlane == 0, "and is not taken to lie in the plane because two points of it do");
  }

  std::printf("\n-- brought into a sketch, it follows the model\n");
  {
    using namespace fc;
    // A cylinder from a dimensioned circle; a sketch standing on the plane
    // through its axis; the cylinder brought into that sketch as the app
    // brings it, each line linked to what it is.
    Document d;
    const FeatureId base = d.addSketch();
    sketch::Sketch* s = d.sketchOf(base);
    const sketch::EntityId circle = s->addCircle(0, 0, 10);
    s->constrain(sketch::ConstraintType::CoordinateX, {circle}, {2}, 0);
    s->constrain(sketch::ConstraintType::CoordinateY, {circle}, {2}, 0);
    const sketch::ConstraintId across = s->constrain(sketch::ConstraintType::Diameter, {circle}, {0}, 20);
    d.addPad(base, 30.0, 0);
    auto r = d.transact("cylinder", [] {});
    check(r.ok, std::string("a cylinder is made from a circle") + (r.ok ? "" : ": " + r.error));

    const gp_Ax3 plane(gp_Pnt(0, 0, 0), gp_Dir(0, -1, 0), gp_Dir(1, 0, 0));
    const FeatureId sideSketch = d.addSketch();
    d.setSketchPlane(sideSketch, plane.Location(), plane.Direction(), plane.XDirection());
    sketch::Sketch* q = d.sketchOf(sideSketch);
    int linked = 0, outlines = 0;
    std::vector<sketch::EntityId> lines;
    for (const SeenCurve& c : seenFrom(d.body().shape(), plane)) {
      if (c.kind != K::Line) continue;
      const sketch::EntityId id = q->addLine(c.x1, c.y1, c.x2, c.y2);
      q->setConstruction(id, true);
      ElementKey key;
      if (!c.edge.IsNull() && d.body().keyOf(c.edge, key)) { q->setProjected(id, encodeKeys({key})); ++linked; }
      else if (!c.face.IsNull() && d.body().keyOf(c.face, key)) {
        q->setProjected(id, encodeKeys({key}) + ";o" + c.outline);
        ++linked; ++outlines;
      }
      lines.push_back(id);
    }
    r = d.transact("brought in", [] {});
    check(r.ok && lines.size() == 4 && linked == 4 && outlines >= 1,
          "its four lines come into the side sketch, every one linked - the outlines to the face they are the outline of (" +
          std::to_string(linked) + " linked, " + std::to_string(outlines) + " outlines)");
    auto extent = [&](double& x0, double& y0, double& x1, double& y1) {
      x0 = y0 = 1e300; x1 = y1 = -1e300;
      for (sketch::EntityId id : lines) {
        double a, b, c, e;
        if (!d.sketchOf(sideSketch)->lineOf(id, a, b, c, e)) continue;
        x0 = std::min({x0, a, c}); x1 = std::max({x1, a, c});
        y0 = std::min({y0, b, e}); y1 = std::max({y1, b, e});
      }
    };
    double x0, y0, x1, y1;
    extent(x0, y0, x1, y1);
    check(std::fabs(x0 + 10) < 1e-6 && std::fabs(x1 - 10) < 1e-6 && std::fabs(y0) < 1e-6 && std::fabs(y1 - 30) < 1e-6,
          "a rectangle 20 wide and 30 tall, after a rebuild as before it");
    // The circle made wider: the rectangle in the other sketch follows, its
    // round ends (lines there, 36 long now) and its outlines (the two
    // uprights, each 18 from the middle and still 30 tall) alike.
    r = d.transact("wider", [&] { d.sketchOf(base)->setValue(across, 36); });
    extent(x0, y0, x1, y1);
    int ends = 0, sides = 0;
    bool left = false, right = false;
    for (sketch::EntityId id : lines) {
      double a, b, c, e;
      const sketch::Sketch* now = d.sketchOf(sideSketch);
      if (!now->lineOf(id, a, b, c, e)) continue;
      const bool outline = now->entity(id)->projected.find(";o") != std::string::npos;
      if (!outline) ends += std::fabs(std::hypot(c - a, e - b) - 36) < 1e-6 && std::fabs(b - e) < 1e-9;
      else {
        sides += std::fabs(std::fabs(e - b) - 30) < 1e-6 && std::fabs(a - c) < 1e-9;
        left = left || std::fabs(a + 18) < 1e-6;
        right = right || std::fabs(a - 18) < 1e-6;
      }
    }
    check(r.ok && std::fabs(x0 + 18) < 1e-6 && std::fabs(x1 - 18) < 1e-6 && std::fabs(y1 - 30) < 1e-6 && ends == 2,
          "the circle made 36 across: the round ends in the side sketch are 36 long (" + std::to_string(x0) + " to " + std::to_string(x1) + ")");
    check(sides == 2 && left && right, "and the two outlines have gone out to 18 either side, each still its own side and 30 tall");
  }

  std::printf("\n-- an outline that is no longer there is lost, not swapped for another\n");
  {
    using namespace fc;
    // A cylinder with a hole drilled right through it from side to side, seen
    // from where the hole crosses both outlines: each side of the cylinder is
    // two pieces. Then the hole is made to stop half way: one side is whole
    // again. The two lines that followed its pieces have nothing of their own
    // name to follow -- and must stay put and say so, not take up with the
    // pieces of the OTHER side.
    Document d;
    d.transact("cylinder", [&] { d.addCylinderOp(gp_Pnt(), gp_Dir(0, 0, 1), 10, 40, 0); });
    d.transact("hole", [&] { d.addCylinderOp(gp_Pnt(-15, 0, 20), gp_Dir(1, 0, 0), 3, 30, 2); });
    const gp_Ax3 plane(gp_Pnt(0, 0, 0), gp_Dir(0, -1, 0), gp_Dir(1, 0, 0));
    const FeatureId sideSketch = d.addSketch();
    d.setSketchPlane(sideSketch, plane.Location(), plane.Direction(), plane.XDirection());
    sketch::Sketch* q = d.sketchOf(sideSketch);
    std::vector<sketch::EntityId> leftSide, rightSide;
    for (const SeenCurve& c : seenFrom(d.body().shape(), plane)) {
      ElementKey key;
      if (c.kind != K::Line || c.face.IsNull() || !d.body().keyOf(c.face, key)) continue;
      if (std::fabs(c.x1 - c.x2) > 1e-9 || std::fabs(std::fabs(c.x1) - 10) > 1e-6) continue;       // the cylinder's own sides
      const sketch::EntityId id = q->addLine(c.x1, c.y1, c.x2, c.y2);
      q->setProjected(id, encodeKeys({key}) + ";o" + c.outline);
      (c.x1 < 0 ? leftSide : rightSide).push_back(id);
    }
    auto r = d.transact("brought in", [] {});
    check(r.ok && leftSide.size() == 2 && rightSide.size() == 2,
          "a hole through both sides: each side is two pieces (" + std::to_string(leftSide.size()) + " and " + std::to_string(rightSide.size()) + ")");
    FeatureId drill = 0;
    for (const auto& f : d.features()) if (f.kind == FeatureKind::Cylinder && std::fabs(f.p("r") - 3) < 1e-9) drill = f.id;
    r = d.transact("the hole stops half way", [&] { d.feature(drill)->setP("h", 12); });
    int stayed = 0, followed = 0;
    for (sketch::EntityId id : rightSide) {
      double a, b, c, e;
      stayed += d.sketchOf(sideSketch)->lineOf(id, a, b, c, e) && std::fabs(a - 10) < 1e-9 && std::fabs(c - 10) < 1e-9;
    }
    for (sketch::EntityId id : leftSide) {
      double a, b, c, e;
      followed += d.sketchOf(sideSketch)->lineOf(id, a, b, c, e) && std::fabs(a + 10) < 1e-9 && std::fabs(c + 10) < 1e-9;
    }
    check(stayed == 2 && followed == 2 && r.lostRefs >= 2,
          "the side made whole again: its two lines stay where they were and are counted lost (" + std::to_string(r.lostRefs) +
          " lost), and no line has changed sides");
  }

  std::printf("\n-- extruded, not turned: an ellipse pulled straight up\n");
  {
    using namespace fc;
    Document d;
    const FeatureId base = d.addSketch();
    d.sketchOf(base)->addEllipse(0, 0, std::sqrt(300.0), 0, 10);       // 40 across, 20 deep
    d.addPad(base, 30.0, 0);
    const auto r = d.transact("an oval post", [] {});
    check(r.ok, std::string("an ellipse is padded") + (r.ok ? "" : ": " + r.error));
    const gp_Ax3 front(gp_Pnt(0, 0, 0), gp_Dir(0, -1, 0), gp_Dir(1, 0, 0));
    const gp_Ax3 side(gp_Pnt(0, 0, 0), gp_Dir(1, 0, 0), gp_Dir(0, 1, 0));
    const auto f = seenFrom(d.body().shape(), front);
    const Tally tf = tally(f);
    check(tf.lines == 4 && rectangle(f, -20, 0, 20, 30) && tf.outlines == 2 && tf.circles + tf.arcs + tf.ellipses + tf.splines == 0,
          "from the front it is a rectangle 40 by 30, its sides being outlines as a cylinder's are (" + said(tf) + ")");
    const auto s = seenFrom(d.body().shape(), side);
    const Tally ts = tally(s);
    check(ts.lines == 4 && rectangle(s, -10, 0, 10, 30) && ts.circles + ts.arcs + ts.ellipses + ts.splines == 0,
          "and from the side one 20 by 30 (" + said(ts) + ")");
  }

  std::printf("\n%s (%d failure%s)\n", failures ? "FAILED" : "PASSED", failures, failures == 1 ? "" : "s");
  return failures ? 1 : 0;
}
