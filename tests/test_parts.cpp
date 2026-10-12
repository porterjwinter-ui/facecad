// Parts put together: frames taken from geometry, joints and what follows
// from them (where everything stands, how it moves, what runs into what,
// what it weighs, how it comes apart), and the standard fasteners.

#include "Fasteners.hpp"
#include "Features.hpp"
#include "Parts.hpp"

#include <BRepAdaptor_Surface.hxx>
#include <BRepBndLib.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepGProp.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakeSphere.hxx>
#include <Bnd_Box.hxx>
#include <GProp_GProps.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <gp_Ax1.hxx>
#include <gp_Cylinder.hxx>
#include <gp_Pln.hxx>
#include <gp_Trsf.hxx>

#include <cmath>
#include <cstdio>
#include <map>
#include <string>
#include <vector>

using namespace fc::parts;

static int failures = 0;
static void check(bool ok, const std::string& what) {
  std::printf("  %-76s %s\n", what.c_str(), ok ? "ok" : "FAIL");
  if (!ok) failures++;
}

static bool about(double a, double b, double tol = 1e-6) { return std::fabs(a - b) <= tol; }
static bool isAt(const gp_Pnt& p, double x, double y, double z, double tol = 1e-6) {
  return p.Distance(gp_Pnt(x, y, z)) <= tol;
}
static bool points(const gp_Dir& d, double x, double y, double z) {
  return about(d.X(), x) && about(d.Y(), y) && about(d.Z(), z);
}
static std::string said(const gp_Pnt& p) {
  return "(" + std::to_string(p.X()) + ", " + std::to_string(p.Y()) + ", " + std::to_string(p.Z()) + ")";
}
static gp_Trsf moved(double x, double y, double z) {
  gp_Trsf t;
  t.SetTranslation(gp_Vec(x, y, z));
  return t;
}
static gp_Trsf turned(const gp_Dir& axis, double angle) {
  gp_Trsf t;
  t.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), axis), angle);
  return t;
}
static bool same(const gp_Trsf& p, const gp_Trsf& q, double tol = 1e-9) {
  for (int r = 1; r <= 3; ++r)
    for (int c = 1; c <= 4; ++c)
      if (std::fabs(p.Value(r, c) - q.Value(r, c)) > tol) return false;
  return true;
}
static gp_Trsf placementOf(const Placements& at, PartId id) {
  const auto it = at.find(id);
  return it == at.end() ? gp_Trsf() : it->second;
}
// Where a point of a part is, in the world.
static gp_Pnt through(const Placements& at, PartId id, double x, double y, double z) {
  return gp_Pnt(x, y, z).Transformed(placementOf(at, id));
}
static Frame frameAtPoint(double x, double y, double z) {
  Frame f;
  f.origin = gp_Pnt(x, y, z);
  return f;
}
// The middle of the flat face of a solid that looks a given way.
static bool faceFrame(const TopoDS_Shape& solid, const gp_Dir& looking, Frame& out) {
  for (TopExp_Explorer ex(solid, TopAbs_FACE); ex.More(); ex.Next())
    for (const Frame& f : framesOf(ex.Current()))
      if (f.from == Frame::From::FaceMiddle && f.z.Dot(looking) > 0.999) {
        out = f;
        return true;
      }
  return false;
}

static void extent(const TopoDS_Shape& s, double lo[3], double hi[3]) {
  Bnd_Box box;
  BRepBndLib::AddOptimal(s, box, Standard_False, Standard_False);
  box.Get(lo[0], lo[1], lo[2], hi[0], hi[1], hi[2]);
}
static bool hasCylinder(const TopoDS_Shape& s, double radius) {
  for (TopExp_Explorer ex(s, TopAbs_FACE); ex.More(); ex.Next()) {
    BRepAdaptor_Surface su(TopoDS::Face(ex.Current()));
    if (su.GetType() == GeomAbs_Cylinder && about(su.Cylinder().Radius(), radius)) return true;
  }
  return false;
}
// The name a body gives its one round face of a radius, and its one flat
// face across Z at a height; false when there is none, or more than one.
static bool roundFaceKey(const fc::Body& body, double radius, fc::ElementKey& out) {
  int found = 0;
  for (TopExp_Explorer ex(body.shape(), TopAbs_FACE); ex.More(); ex.Next()) {
    BRepAdaptor_Surface su(TopoDS::Face(ex.Current()));
    if (su.GetType() == GeomAbs_Cylinder && about(su.Cylinder().Radius(), radius) && body.keyOf(ex.Current(), out)) ++found;
  }
  return found == 1;
}
static bool flatFaceKey(const fc::Body& body, double z, fc::ElementKey& out) {
  int found = 0;
  for (TopExp_Explorer ex(body.shape(), TopAbs_FACE); ex.More(); ex.Next())
    for (const Frame& f : framesOf(ex.Current()))
      if (f.from == Frame::From::FaceMiddle && std::fabs(f.z.Z()) > 0.9 && about(f.origin.Z(), z) &&
          body.keyOf(ex.Current(), out))
        ++found;
  return found == 1;
}
static int solidsIn(const TopoDS_Shape& s) {
  int n = 0;
  for (TopExp_Explorer ex(s, TopAbs_SOLID); ex.More(); ex.Next()) ++n;
  return n;
}
static double volumeOf(const TopoDS_Shape& s) {
  GProp_GProps g;
  BRepGProp::VolumeProperties(s, g);
  return g.Mass();
}

static bool sameFrame(const Frame& a, const Frame& b) {
  return a.origin.Distance(b.origin) < 1e-9 && a.z.Dot(b.z) > 1 - 1e-12 && a.x.Dot(b.x) > 1 - 1e-12 &&
         a.from == b.from && a.keyed == b.keyed && (!a.keyed || a.key == b.key);
}
static bool sameAssembly(const Assembly& a, const Assembly& b) {
  if (a.lastId != b.lastId || a.parts.size() != b.parts.size() || a.joints.size() != b.joints.size() ||
      a.links.size() != b.links.size() || a.groups.size() != b.groups.size() || a.studies.size() != b.studies.size())
    return false;
  for (std::size_t i = 0; i < a.parts.size(); ++i) {
    const Part& p = a.parts[i];
    const Part& q = b.parts[i];
    if (p.id != q.id || p.name != q.name || p.parent != q.parent || p.bodies != q.bodies ||
        !same(p.placement, q.placement) || p.grounded != q.grounded || p.visible != q.visible ||
        p.colour != q.colour || p.copyOf != q.copyOf || p.copyNumber != q.copyNumber || p.mirrored != q.mirrored ||
        (p.pulled - q.pulled).Magnitude() > 1e-12 || p.number != q.number || p.description != q.description)
      return false;
  }
  for (std::size_t i = 0; i < a.joints.size(); ++i) {
    const Joint& p = a.joints[i];
    const Joint& q = b.joints[i];
    if (p.id != q.id || p.name != q.name || p.kind != q.kind || p.a != q.a || p.b != q.b ||
        !sameFrame(p.frameA, q.frameA) || !sameFrame(p.frameB, q.frameB) || p.axis != q.axis || p.slot != q.slot ||
        (p.offset - q.offset).Magnitude() > 1e-12 || p.angle != q.angle || p.flip != q.flip ||
        p.locked != q.locked || p.suppressed != q.suppressed)
      return false;
    for (int k = 0; k < 3; ++k) {
      const Freedom& f = p.freedom[k];
      const Freedom& g = q.freedom[k];
      if (f.value != g.value || f.hasMin != g.hasMin || f.min != g.min || f.hasMax != g.hasMax || f.max != g.max ||
          f.hasRest != g.hasRest || f.rest != g.rest || f.home != g.home)
        return false;
    }
  }
  for (std::size_t i = 0; i < a.links.size(); ++i) {
    const Link& p = a.links[i];
    const Link& q = b.links[i];
    if (p.id != q.id || p.name != q.name || p.driver != q.driver || p.driverFreedom != q.driverFreedom ||
        p.driven != q.driven || p.drivenFreedom != q.drivenFreedom || p.ratio != q.ratio || p.offset != q.offset ||
        p.reversed != q.reversed)
      return false;
  }
  for (std::size_t i = 0; i < a.groups.size(); ++i)
    if (a.groups[i].id != b.groups[i].id || a.groups[i].name != b.groups[i].name ||
        a.groups[i].parts != b.groups[i].parts)
      return false;
  for (std::size_t i = 0; i < a.studies.size(); ++i) {
    const Study& p = a.studies[i];
    const Study& q = b.studies[i];
    if (p.id != q.id || p.name != q.name || p.length != q.length || p.driven.size() != q.driven.size()) return false;
    for (std::size_t k = 0; k < p.driven.size(); ++k)
      if (p.driven[k].joint != q.driven[k].joint || p.driven[k].freedom != q.driven[k].freedom ||
          p.driven[k].from != q.driven[k].from || p.driven[k].to != q.driven[k].to ||
          p.driven[k].start != q.driven[k].start || p.driven[k].end != q.driven[k].end)
        return false;
  }
  return true;
}

int main() {
  std::printf("parts put together, and standard fasteners\n");
  const TopoDS_Shape cube = BRepPrimAPI_MakeBox(10, 10, 10).Shape();

  std::printf("\n-- a place to join by, taken from the geometry\n");
  {
    const TopoDS_Shape box = BRepPrimAPI_MakeBox(40, 30, 20).Shape();
    int faces = 0, outward = 0;
    for (TopExp_Explorer ex(box, TopAbs_FACE); ex.More(); ex.Next()) {
      ++faces;
      const std::vector<Frame> f = framesOf(ex.Current());
      if (f.size() != 1 || f[0].from != Frame::From::FaceMiddle) continue;
      // From the middle of the box to the middle of a face is straight out
      // through that face.
      const gp_Vec out(gp_Pnt(20, 15, 10), f[0].origin);
      outward += out.Dot(gp_Vec(f[0].z)) > 1 && out.Crossed(gp_Vec(f[0].z)).Magnitude() < 1e-9;
    }
    check(faces == 6 && outward == 6, "each face of a box offers its middle, looking out of the box (" +
                                          std::to_string(outward) + " of " + std::to_string(faces) + ")");
    Frame top;
    const bool got = faceFrame(box, gp_Dir(0, 0, 1), top);
    check(got && isAt(top.origin, 20, 15, 20) && points(top.z, 0, 0, 1) && points(top.x, 1, 0, 0),
          "the top face: its middle at (20, 15, 20), Z up, X the model's X");

    const TopoDS_Shape cyl = BRepPrimAPI_MakeCylinder(10, 30).Shape();
    int rounds = 0, low = 0, high = 0, upright = 0;
    for (TopExp_Explorer ex(cyl, TopAbs_EDGE); ex.More(); ex.Next())
      for (const Frame& f : framesOf(ex.Current())) {
        if (f.from != Frame::From::CircleCentre) continue;
        ++rounds;
        low += isAt(f.origin, 0, 0, 0);
        high += isAt(f.origin, 0, 0, 30);
        upright += points(f.z, 0, 0, 1);
      }
    check(rounds >= 2 && low >= 1 && high >= 1 && low + high == rounds && upright == rounds,
          "a round edge offers its centre and the circle's axis (" + std::to_string(rounds) + " found)");

    bool side = false, nearEnd = false, nearMiddle = false;
    for (TopExp_Explorer ex(cyl, TopAbs_FACE); ex.More(); ex.Next()) {
      const std::vector<Frame> f = framesOf(ex.Current());
      if (f.size() != 3 || f[0].from != Frame::From::CylinderMiddle) continue;
      side = isAt(f[0].origin, 0, 0, 15) && f[1].from == Frame::From::CylinderStart && isAt(f[1].origin, 0, 0, 0) &&
             f[2].from == Frame::From::CylinderEnd && isAt(f[2].origin, 0, 0, 30) && points(f[0].z, 0, 0, 1) &&
             points(f[1].z, 0, 0, 1) && points(f[2].z, 0, 0, 1);
      Frame picked;
      nearEnd = frameAt(ex.Current(), gp_Pnt(10, 0, 28), picked) && picked.from == Frame::From::CylinderEnd;
      nearMiddle = frameAt(ex.Current(), gp_Pnt(10, 0, 13), picked) && picked.from == Frame::From::CylinderMiddle;
    }
    check(side, "a round face offers the middle and both ends of its axis, with the axis");
    check(nearEnd && nearMiddle, "and a click on it takes the nearest of them");

    bool edge = false;
    for (TopExp_Explorer ex(box, TopAbs_EDGE); ex.More(); ex.Next()) {
      const std::vector<Frame> f = framesOf(ex.Current());
      if (f.size() != 3 || !isAt(f[0].origin, 20, 0, 0)) continue;
      edge = f[0].from == Frame::From::EdgeMiddle && points(f[0].z, 1, 0, 0) && isAt(f[1].origin, 0, 0, 0) &&
             f[1].from == Frame::From::EdgeStart && isAt(f[2].origin, 40, 0, 0) && f[2].from == Frame::From::EdgeEnd;
    }
    check(edge, "a straight edge offers its middle and both ends, with its direction");

    int corners = 0, cornerFrames = 0;
    for (TopExp_Explorer ex(box, TopAbs_VERTEX); ex.More(); ex.Next()) {
      ++corners;
      const std::vector<Frame> f = framesOf(ex.Current());
      cornerFrames += f.size() == 1 && f[0].from == Frame::From::Vertex && points(f[0].z, 0, 0, 1);
    }
    check(corners > 0 && cornerFrames == corners, "a corner offers itself");
    bool ball = false;
    const TopoDS_Shape sphere = BRepPrimAPI_MakeSphere(gp_Pnt(1, 2, 3), 5).Shape();
    for (TopExp_Explorer ex(sphere, TopAbs_FACE); ex.More(); ex.Next()) {
      const std::vector<Frame> f = framesOf(ex.Current());
      ball = f.size() == 1 && f[0].from == Frame::From::SphereCentre && isAt(f[0].origin, 1, 2, 3);
    }
    check(ball, "a ball offers its centre");

    // A frame on a body remembers the face it came from, and is found again
    // when the body has been rebuilt at another size.
    const fc::Body body = fc::makeBox(1, 40, 30, 20);
    Frame kept;
    bool keyed = false;
    for (TopExp_Explorer ex(body.shape(), TopAbs_FACE); ex.More(); ex.Next()) {
      Frame f;
      if (frameAt(body, ex.Current(), gp_Pnt(20, 15, 20), f) && f.z.Z() > 0.9) {
        kept = f;
        keyed = f.keyed;
      }
    }
    check(keyed && isAt(kept.origin, 20, 15, 20), "a frame on a body remembers which face it is from");
    const fc::Body wider = fc::makeBox(1, 60, 30, 26);
    Frame followed = kept;
    const bool found = followFrame(wider, followed);
    check(found && isAt(followed.origin, 30, 15, 26) && points(followed.z, 0, 0, 1) &&
              followed.from == Frame::From::FaceMiddle,
          "the box made wider and taller: the frame is in the middle of its top again " + said(followed.origin));
    Frame loose = frameAtPoint(1, 2, 3);
    check(!followFrame(wider, loose) && isAt(loose.origin, 1, 2, 3), "a frame that came from nothing follows nothing");
  }

  std::printf("\n-- what each kind of joint leaves free\n");
  {
    check(freedomCount(JointKind::Rigid) == 0 && freedomCount(JointKind::Revolute) == 1 &&
              freedomCount(JointKind::Slider) == 1 && freedomCount(JointKind::Cylindrical) == 2 &&
              freedomCount(JointKind::PinSlot) == 2 && freedomCount(JointKind::Planar) == 3 &&
              freedomCount(JointKind::Ball) == 3,
          "none, one, one, two, two, three and three ways to move");
    Joint j;
    j.kind = JointKind::Cylindrical;
    check(isAt(gp_Pnt(1, 0, 0).Transformed(jointMovement(j, {M_PI / 2, 7, 0})), 0, 1, 7),
          "turn and slide: a quarter turn about Z and 7 along it");
    j.kind = JointKind::PinSlot;
    j.slot = Axis::X;
    check(isAt(gp_Pnt(1, 0, 0).Transformed(jointMovement(j, {M_PI / 2, 6, 0})), 6, 1, 0),
          "pin in slot: a quarter turn about Z, 6 along the slot");
    j.kind = JointKind::Planar;
    check(isAt(gp_Pnt(1, 0, 0).Transformed(jointMovement(j, {3, 4, M_PI / 2})), 3, 5, 0),
          "flat: 3 and 4 across the plane and a quarter turn in it");
    j.kind = JointKind::Ball;
    check(isAt(gp_Pnt(1, 0, 0).Transformed(jointMovement(j, {0, M_PI / 2, 0})), 0, 1, 0) &&
              isAt(gp_Pnt(1, 0, 0).Transformed(jointMovement(j, {M_PI / 2, 0, 0})), 0, 0, -1) &&
              isAt(gp_Pnt(0, 1, 0).Transformed(jointMovement(j, {0, 0, M_PI / 2})), 0, 0, 1),
          "ball: yaw about Z, pitch about Y, roll about X");
  }

  std::printf("\n-- a hinge between two boxes\n");
  {
    Assembly a;
    const PartId base = a.addPart("Base");
    a.part(base)->grounded = true;
    const PartId arm = a.addPart("Arm");
    Frame onBase, onArm;
    const bool got = faceFrame(cube, gp_Dir(0, 0, 1), onBase) && faceFrame(cube, gp_Dir(0, 0, -1), onArm);
    // Top of the base to the underside of the arm, face to face.
    const JointId hinge = a.addJoint(JointKind::Revolute, base, onBase, arm, onArm, "Hinge");
    check(got && hinge != 0, "a hinge from the top of one box to the underside of another");
    a.joint(hinge)->flip = true;
    Solved s = solve(a);
    check(s.ok && s.free.empty() && s.freedoms == 1, "it solves, nothing is loose, and one way to move is left");
    check(isAt(through(s.placements, arm, 10, 10, 0), 10, 10, 10) && isAt(through(s.placements, arm, 0, 0, 10), 0, 0, 20),
          "the arm stands on the base, face to face " + said(through(s.placements, arm, 10, 10, 0)));
    a.setValue(hinge, 0, M_PI / 2);
    s = solve(a);
    check(s.ok && isAt(through(s.placements, arm, 10, 10, 0), 0, 10, 10),
          "turned 90 degrees, the corner at (10, 10, 10) goes to (0, 10, 10) " + said(through(s.placements, arm, 10, 10, 0)));
    check(isAt(through(s.placements, arm, 5, 5, 0), 5, 5, 10) && isAt(through(s.placements, arm, 5, 5, 10), 5, 5, 20),
          "and nothing else has moved: the axis is where it was, the arm no higher or lower");
    check(same(placementOf(s.placements, base), gp_Trsf()), "the base, fixed, has not moved at all");
    // Without the flip the two frames coincide, and the arm hangs upside
    // down inside the base.
    a.joint(hinge)->flip = false;
    a.setValue(hinge, 0, 0);
    s = solve(a);
    check(isAt(through(s.placements, arm, 5, 5, 10), 5, 5, 0), "not flipped, frame lies on frame: the arm is inside the base");
  }

  std::printf("\n-- a slide, and its limit\n");
  {
    Assembly a;
    const PartId rail = a.addPart("Rail");
    a.part(rail)->grounded = true;
    const PartId block = a.addPart("Block");
    const JointId slide = a.addJoint(JointKind::Slider, rail, Frame(), block, Frame(), "Slide");
    a.joint(slide)->axis = Axis::X;
    a.joint(slide)->freedom[0].hasMax = true;
    a.joint(slide)->freedom[0].max = 15;
    a.setValue(slide, 0, 10);
    Solved s = solve(a);
    check(s.ok && same(placementOf(s.placements, block), moved(10, 0, 0)) && s.held.empty(),
          "slid 10 along X: moved 10 along X, not turned, not moved any other way");
    a.setValue(slide, 0, 25);
    s = solve(a);
    check(s.ok && same(placementOf(s.placements, block), moved(15, 0, 0)), "asked for 25 with a limit of 15: it stops at 15");
    check(s.held.size() == 1 && s.held[0].joint == slide && s.held[0].freedom == 0 && about(s.held[0].asked, 25) &&
              about(s.held[0].held, 15),
          "and says so: asked 25, held at 15");
    const Solved kept = settle(a);
    check(kept.ok && about(a.joint(slide)->freedom[0].value, 15) && same(a.part(block)->placement, moved(15, 0, 0)),
          "settled, the assembly holds the value and the placement as solved");
    a.joint(slide)->freedom[0].hasRest = true;
    a.joint(slide)->freedom[0].rest = 2;
    a.toRest();
    check(about(a.joint(slide)->freedom[0].value, 2), "sent to rest, it is at its rest value");
  }

  std::printf("\n-- fixed: no freedom left\n");
  {
    Assembly a;
    const PartId base = a.addPart("Base");
    a.part(base)->grounded = true;
    const PartId lid = a.addPart("Lid");
    a.addJoint(JointKind::Rigid, base, frameAtPoint(0, 0, 10), lid, Frame(), "Lid on");
    const Solved s = solve(a);
    check(s.ok && s.freedoms == 0 && s.free.empty() && same(placementOf(s.placements, lid), moved(0, 0, 10)),
          "a part fixed to a fixed part: no way to move, and it is where the frames put it");
    Assembly none;
    none.addPart("Alone");
    const Solved t = solve(none);
    check(t.ok && t.freedoms == 6 && t.free.size() == 1, "a part joined to nothing is free: six ways to move");
  }

  std::printf("\n-- a chain of three\n");
  {
    Assembly a;
    const PartId one = a.addPart("One"), two = a.addPart("Two"), three = a.addPart("Three");
    // The world to the first by a hinge; the first to the second by a hinge
    // 20 along it, the second gripped 5 back from its own origin; the second
    // to the third by a slide 15 along it.
    const JointId j1 = a.addJoint(JointKind::Revolute, 0, Frame(), one, Frame(), "Shoulder");
    const JointId j2 = a.addJoint(JointKind::Revolute, one, frameAtPoint(20, 0, 0), two, frameAtPoint(-5, 0, 0), "Elbow");
    const JointId j3 = a.addJoint(JointKind::Slider, two, frameAtPoint(15, 0, 0), three, Frame(), "Reach");
    a.joint(j3)->axis = Axis::X;
    const double a1 = 30 * M_PI / 180, a2 = 45 * M_PI / 180;
    a.setValue(j1, 0, a1);
    a.setValue(j2, 0, a2);
    a.setValue(j3, 0, 5);
    const Solved s = solve(a);
    const gp_Trsf product = turned(gp_Dir(0, 0, 1), a1) * moved(20, 0, 0) * turned(gp_Dir(0, 0, 1), a2) *
                            moved(5, 0, 0) * moved(15, 0, 0) * moved(5, 0, 0);
    check(s.ok && s.free.empty() && s.freedoms == 3 && same(placementOf(s.placements, three), product),
          "the third part stands where the three joints, one after another, put it");
    // And by trigonometry, with no transforms in it: an arm 20 long at 30
    // degrees, then one 25 long a further 45 round.
    const double x = 20 * std::cos(a1) + 25 * std::cos(a1 + a2), y = 20 * std::sin(a1) + 25 * std::sin(a1 + a2);
    check(isAt(through(s.placements, three, 0, 0, 0), x, y, 0),
          "which is where a 20 arm at 30 degrees and a 25 arm 45 further round end " + said(through(s.placements, three, 0, 0, 0)));
  }

  std::printf("\n-- loops\n");
  {
    Assembly a;
    const PartId bed = a.addPart("Bed");
    a.part(bed)->grounded = true;
    const PartId across = a.addPart("Across"), up = a.addPart("Up");
    const JointId jx = a.addJoint(JointKind::Slider, bed, Frame(), across, Frame(), "Across");
    a.joint(jx)->axis = Axis::X;
    const JointId jy = a.addJoint(JointKind::Slider, bed, Frame(), up, Frame(), "Up");
    a.joint(jy)->axis = Axis::Y;
    a.setValue(jx, 0, 10);
    a.setValue(jy, 0, 5);
    // A bar from one to the other, which they can only both hold where they
    // now are: (0, 5, 0) seen from the part that is at (10, 0, 0).
    const JointId bar = a.addJoint(JointKind::Rigid, across, frameAtPoint(-10, 5, 0), up, Frame(), "Bar");
    Solved s = solve(a);
    check(s.ok && s.misfits.empty(), "a loop that closes is accepted");
    a.joint(bar)->frameA.origin = gp_Pnt(-10, 6, 0);
    s = solve(a);
    check(!s.ok && s.misfits.size() == 1 && s.misfits[0] == bar && s.error.find("Bar") != std::string::npos,
          "one that cannot close is reported, by the joint's name: " + s.error);
    const Solved left = settle(a);
    check(!left.ok && about(a.joint(jx)->freedom[0].value, 10) && same(a.part(up)->placement, gp_Trsf()),
          "and nothing is written into an assembly that does not solve");
  }

  std::printf("\n-- as built, and locked together\n");
  {
    Assembly a;
    const gp_Trsf whereOne = moved(3, 4, 5) * turned(gp_Dir(0, 0, 1), 0.35);
    const gp_Trsf whereTwo = moved(30, -4, 2) * turned(gp_Dir(1, 0, 0), 0.7);
    const PartId one = a.addPart("One", {}, 0, whereOne);
    a.part(one)->grounded = true;
    const PartId two = a.addPart("Two", {}, 0, whereTwo);
    const JointId pin = a.addJointAsBuilt(JointKind::Revolute, one, two, frameAtPoint(10, 10, 10), 0, "Pin");
    Solved s = settle(a);
    check(pin != 0 && s.ok && s.free.empty() && same(a.part(one)->placement, whereOne) &&
              same(a.part(two)->placement, whereTwo),
          "a joint made as built leaves both parts exactly where they were");
    a.setValue(pin, 0, M_PI);
    s = solve(a);
    // Half a turn about the vertical through (10, 10, .): the second part's
    // origin goes from (30, -4, 2) to (-10, 24, 2).
    check(s.ok && isAt(through(s.placements, two, 0, 0, 0), -10, 24, 2),
          "and then turns about the frame it was given " + said(through(s.placements, two, 0, 0, 0)));

    Assembly g;
    const PartId p = g.addPart("P", {}, 0, moved(1, 0, 0));
    const PartId q = g.addPart("Q", {}, 0, moved(1, 8, 0));
    const PartId w = g.addPart("W");
    g.part(w)->grounded = true;
    const JointId lift = g.addJoint(JointKind::Slider, w, Frame(), p, Frame(), "Lift");
    check(g.addGroup({p, q}, "Pair") != 0 && g.addGroup({p}, "One") == 0, "two parts can be locked as one; one alone cannot");
    g.setValue(lift, 0, 4);
    const Solved t = solve(g);
    check(t.ok && t.free.empty() && same(placementOf(t.placements, p), moved(0, 0, 4)) &&
              same(placementOf(t.placements, q), moved(0, 8, 4)),
          "locked together: where one is taken, the other goes, as far from it as it was");
  }

  std::printf("\n-- one joint following another\n");
  {
    Assembly a;
    const PartId box = a.addPart("Box");
    a.part(box)->grounded = true;
    const PartId small = a.addPart("Small"), large = a.addPart("Large");
    const JointId j1 = a.addJoint(JointKind::Revolute, box, Frame(), small, Frame(), "Small");
    const JointId j2 = a.addJoint(JointKind::Revolute, box, frameAtPoint(30, 0, 0), large, Frame(), "Large");
    check(a.addGear(j1, j2, 2.0, true) != 0, "gears between two hinges");
    a.setValue(j1, 0, 0.3);
    const Solved s = solve(a);
    check(s.ok && about(s.values.at(j2)[0], -0.6) &&
              isAt(through(s.placements, large, 1, 0, 0), 30 + std::cos(-0.6), std::sin(-0.6), 0),
          "the second turns at the ratio, the other way: 0.3 gives -0.6");
    check(s.freedoms == 1, "and the pair have one way to move between them, not two");

    Assembly b;
    const PartId frame = b.addPart("Frame");
    b.part(frame)->grounded = true;
    const PartId screw = b.addPart("Screw"), nut = b.addPart("Nut");
    const JointId turn = b.addJoint(JointKind::Revolute, frame, Frame(), screw, Frame(), "Turn");
    const JointId travel = b.addJoint(JointKind::Slider, frame, Frame(), nut, Frame(), "Travel");
    check(b.addScrew(turn, travel, 1.25) != 0, "a screw between a hinge and a slide");
    b.setValue(turn, 0, 3 * 2 * M_PI);
    const Solved t = solve(b);
    check(t.ok && about(t.values.at(travel)[0], 3.75) && same(placementOf(t.placements, nut), moved(0, 0, 3.75), 1e-9),
          "three turns at a pitch of 1.25 slide the nut 3.75");
    check(b.addScrew(travel, turn, 1.25) == 0 && b.links.size() == 1,
          "a slide is not what turns a screw, nor a hinge what it moves: refused");

    // A train of three, the middle one stopped by a limit: the last follows
    // the middle where it stopped, whichever link is first in the list.
    for (int order = 0; order < 2; ++order) {
      Assembly c;
      const PartId stand = c.addPart("Stand");
      c.part(stand)->grounded = true;
      const PartId p1 = c.addPart("First"), p2 = c.addPart("Middle"), p3 = c.addPart("Last");
      const JointId first = c.addJoint(JointKind::Revolute, stand, Frame(), p1, Frame(), "First");
      const JointId middle = c.addJoint(JointKind::Revolute, stand, frameAtPoint(10, 0, 0), p2, Frame(), "Middle");
      const JointId last = c.addJoint(JointKind::Revolute, stand, frameAtPoint(20, 0, 0), p3, Frame(), "Last");
      c.joint(middle)->freedom[0].hasMax = true;
      c.joint(middle)->freedom[0].max = 0.5;
      if (order == 0) {
        c.addGear(first, middle, 1.0);
        c.addGear(middle, last, 2.0);
      } else {
        c.addGear(middle, last, 2.0);
        c.addGear(first, middle, 1.0);
      }
      c.setValue(first, 0, 0.8);
      const Solved u = solve(c);
      check(u.ok && about(u.values.at(middle)[0], 0.5) && about(u.values.at(last)[0], 1.0) && u.held.size() == 1 &&
                u.held[0].joint == middle && about(u.held[0].asked, 0.8) && about(u.held[0].held, 0.5),
            std::string("a train stopped in the middle: the last follows the middle where it stopped (links ") +
                (order == 0 ? "in order)" : "the other way round)"));
    }

    // Two links that ask for different things of each other never agree,
    // and that is said rather than settled by whichever came last.
    Assembly d;
    const PartId ground = d.addPart("Ground");
    d.part(ground)->grounded = true;
    const PartId q1 = d.addPart("One"), q2 = d.addPart("Two");
    const JointId h1 = d.addJoint(JointKind::Revolute, ground, Frame(), q1, Frame(), "One");
    const JointId h2 = d.addJoint(JointKind::Revolute, ground, frameAtPoint(10, 0, 0), q2, Frame(), "Two");
    d.addGear(h1, h2, 2.0);
    d.addGear(h2, h1, 2.0);
    d.setValue(h1, 0, 0.1);
    const Solved v = solve(d);
    check(!v.ok && v.error.find("Links") != std::string::npos, "links that drive each other and do not agree: " + v.error);
    check(!d.setValue(h1, 0, std::nan("")) && about(d.joint(h1)->freedom[0].value, 0.1),
          "a value that is not a number is not taken");
  }

  std::printf("\n-- a joint locked, switched off, sent home\n");
  {
    Assembly a;
    const PartId base = a.addPart("Base");
    a.part(base)->grounded = true;
    const PartId arm = a.addPart("Arm", {}, 0, moved(0, 0, 50));
    const JointId hinge = a.addJoint(JointKind::Revolute, base, Frame(), arm, Frame(), "Hinge");
    a.setValue(hinge, 0, 0.7);
    check(a.setHome(hinge) && a.setValue(hinge, 0, 0.2) && a.toHome(hinge) && about(a.joint(hinge)->freedom[0].value, 0.7),
          "where a joint stands is made its home, and it is sent back there");
    a.joint(hinge)->locked = true;
    Solved s = solve(a);
    check(!a.setValue(hinge, 0, 1.0) && !a.toHome(hinge) && drive(a, hinge, 0, 0, 1, 4).empty() &&
              about(a.joint(hinge)->freedom[0].value, 0.7),
          "locked, it is not moved: not by a value, not home, not driven");
    check(s.ok && s.freedoms == 0 && s.free.empty() && same(placementOf(s.placements, arm), turned(gp_Dir(0, 0, 1), 0.7)),
          "it still holds its part where it stands, and leaves it no way to move");
    const PartId wheel = a.addPart("Wheel");
    const JointId axle = a.addJoint(JointKind::Revolute, base, Frame(), wheel, Frame(), "Axle");
    a.addGear(axle, hinge, 2.0);
    a.setValue(axle, 0, 0.5);
    s = solve(a);
    check(s.ok && about(s.values.at(hinge)[0], 0.7) && s.held.size() == 1 && s.held[0].joint == hinge &&
              about(s.held[0].asked, 1.0) && about(s.held[0].held, 0.7) && s.freedoms == 1,
          "gears do not turn a locked joint, and it is said: asked 1, held at 0.7");
    a.joint(hinge)->locked = false;
    a.joint(hinge)->suppressed = true;
    s = solve(a);
    check(s.ok && s.free.size() == 1 && s.free[0] == arm && same(placementOf(s.placements, arm), moved(0, 0, 50)) &&
              s.held.empty() && s.freedoms == 7,
          "switched off, it is as good as not there: its part is free, where it was put");
  }

  std::printf("\n-- motion\n");
  {
    Assembly a;
    const PartId base = a.addPart("Base");
    a.part(base)->grounded = true;
    const PartId arm = a.addPart("Arm"), block = a.addPart("Block");
    const JointId hinge = a.addJoint(JointKind::Revolute, base, Frame(), arm, Frame(), "Hinge");
    const JointId slide = a.addJoint(JointKind::Slider, base, Frame(), block, Frame(), "Slide");
    const std::vector<Step> steps = drive(a, hinge, 0, 0, M_PI, 4);
    bool right = steps.size() == 5;
    for (std::size_t i = 0; right && i < steps.size(); ++i)
      right = steps[i].ok && about(steps[i].at, M_PI * double(i) / 4) &&
              same(placementOf(steps[i].placements, arm), turned(gp_Dir(0, 0, 1), M_PI * double(i) / 4));
    check(right, "a joint driven in 4 steps gives 5 placements, each where its value puts it");
    check(about(a.joint(hinge)->freedom[0].value, 0), "and the assembly itself is left as it was");

    Study study;
    study.length = 4;
    study.driven.push_back({hinge, 0, 0.0, 1.0, 0.0, 2.0});
    study.driven.push_back({slide, 0, 0.0, 8.0, 2.0, 4.0});
    // The first joint again, part of the way back over the last quarter: at
    // time 1 that stretch is still to come and must not be what counts.
    study.driven.push_back({hinge, 0, 1.0, 0.5, 3.0, 4.0});
    const std::vector<Step> frames = play(a, study, 4);
    check(frames.size() == 5 && about(frames[1].at, 1) &&
              same(placementOf(frames[1].placements, arm), turned(gp_Dir(0, 0, 1), 0.5)) &&
              same(placementOf(frames[1].placements, block), gp_Trsf()) &&
              same(placementOf(frames[3].placements, arm), turned(gp_Dir(0, 0, 1), 1.0)) &&
              same(placementOf(frames[3].placements, block), moved(0, 0, 4)) &&
              same(placementOf(frames[4].placements, block), moved(0, 0, 8)),
          "a study: one joint over the first half of the time, another over the second");
    check(frames.size() == 5 && same(placementOf(frames[2].placements, arm), turned(gp_Dir(0, 0, 1), 1.0)) &&
              same(placementOf(frames[4].placements, arm), turned(gp_Dir(0, 0, 1), 0.5)),
          "and the first again over the last quarter: each stretch counts from when it begins");
  }

  std::printf("\n-- overlaps, distance, contact\n");
  {
    Shapes shapes;
    shapes[1] = cube;
    shapes[2] = cube;
    Placements at;
    at[1] = gp_Trsf();
    at[2] = moved(6, 0, 0);
    std::string why;
    std::vector<Overlap> over = overlaps(shapes, at, &why);
    check(over.size() == 1 && over[0].a == 1 && over[0].b == 2 && about(over[0].volume, 400, 1e-6),
          "two boxes pushed 4 into each other overlap by 400" +
              (over.empty() ? std::string(" (none found) ") + why : " (" + std::to_string(over[0].volume) + ")"));
    check(overlapText(over.size()) == "1 pair overlaps" && overlapText(0) == "Nothing overlaps" &&
              overlapText(3) == "3 pairs overlap",
          "said in a few words");
    at[2] = moved(15, 0, 0);
    over = overlaps(shapes, at, &why);
    check(over.empty() && why.empty(), "apart, they do not overlap");
    at[2] = moved(10, 0, 0);
    over = overlaps(shapes, at, &why);
    check(over.empty(), "face against face is touching, not overlapping");

    at[2] = moved(15, 0, 0);
    double gap = -1;
    gp_Pnt onA, onB;
    const bool measured = leastDistance(shapes, at, 1, 2, gap, &onA, &onB);
    check(measured && about(gap, 5) && about(onA.X(), 10) && about(onB.X(), 15),
          "the least distance between boxes 5 apart is 5 (" + std::to_string(gap) + ")");
    at[2] = moved(6, 0, 0);
    check(leastDistance(shapes, at, 1, 2, gap) && about(gap, 0), "and nothing between boxes that run into each other");

    Assembly a;
    const PartId wall = a.addPart("Wall");
    a.part(wall)->grounded = true;
    const PartId ram = a.addPart("Ram");
    const JointId slide = a.addJoint(JointKind::Slider, wall, Frame(), ram, Frame(), "Ram");
    a.joint(slide)->axis = Axis::X;
    Shapes solids;
    solids[wall] = cube;
    solids[ram] = cube;
    const Contact c = driveUntilContact(a, solids, slide, 0, 25, 0, wall, ram, 20, 1e-4);
    check(c.found && std::fabs(c.value - 10) < 1e-3 && c.gap <= 1e-4 && c.gap >= 0,
          "driven from 25 towards 0, the ram stops as it touches the wall, at 10 (" + std::to_string(c.value) + ")" +
              (c.error.empty() ? "" : ": " + c.error));
    const Contact away = driveUntilContact(a, solids, slide, 0, 25, 60, wall, ram, 20, 1e-4);
    check(!away.found && away.error == "No contact", "driven away from it, there is no contact to find");
  }

  std::printf("\n-- weight\n");
  {
    Shapes shapes;
    shapes[1] = cube;
    shapes[2] = cube;
    Placements at;
    at[2] = moved(30, 0, 0);
    Weights w = weigh(shapes, at);
    check(w.whole.ok && about(w.parts[1].volume, 1000) && about(w.parts[1].mass, 1000) && isAt(w.parts[1].centre, 5, 5, 5) &&
              isAt(w.parts[2].centre, 35, 5, 5),
          "one box: a volume of 1000, its centre in its middle, where it stands");
    check(about(w.whole.mass, 2000) && about(w.whole.volume, 2000) && isAt(w.whole.centre, 20, 5, 5),
          "two equal boxes weigh twice one, about a point half way between them");
    check(isAt(w.whole.boxMin, 0, 0, 0, 1e-5) && isAt(w.whole.boxMax, 40, 10, 10, 1e-5) &&
              isAt(w.parts[2].boxMin, 30, 0, 0, 1e-5),
          "and reach from (0, 0, 0) to (40, 10, 10)");
    std::map<PartId, double> density;
    density[2] = 3;
    w = weigh(shapes, at, density, 1.0);
    check(about(w.whole.mass, 4000) && isAt(w.whole.centre, 27.5, 5, 5),
          "one of them three times as dense: 4000 in all, the centre three quarters of the way to it");
  }

  std::printf("\n-- pulled apart\n");
  {
    Assembly a;
    const PartId p = a.addPart("P");
    const PartId q = a.addPart("Q", {}, 0, moved(30, 0, 0));
    const PartId r = a.addPart("R", {}, 0, moved(0, 30, 0));
    Shapes shapes;
    shapes[p] = cube;
    shapes[q] = cube;
    shapes[r] = cube;
    const Solved s = solve(a);
    check(s.ok && s.free.size() == 3 && same(placementOf(s.placements, q), moved(30, 0, 0)),
          "parts no joint reaches keep the placement they were given, and are listed as free");
    const Placements together = exploded(a, shapes, s.placements, 0);
    check(same(placementOf(together, p), gp_Trsf()) && same(placementOf(together, q), moved(30, 0, 0)) &&
              same(placementOf(together, r), moved(0, 30, 0)),
          "at 0 nothing has moved");
    // The whole reaches from (0, 0, 0) to (40, 40, 10): its middle is
    // (20, 20, 5), and each box is 15 from it along X and along Y.
    const Placements apart = exploded(a, shapes, s.placements, 1);
    int outward = 0;
    const PartId ids[3] = {p, q, r};
    for (PartId id : ids) {
      const gp_Pnt before = through(s.placements, id, 5, 5, 5), after = through(apart, id, 5, 5, 5);
      outward += gp_Vec(before, after).Dot(gp_Vec(gp_Pnt(20, 20, 5), before)) > 1 &&
                 after.Distance(gp_Pnt(20, 20, 5)) > before.Distance(gp_Pnt(20, 20, 5)) + 1;
    }
    check(outward == 3 && same(placementOf(apart, p), moved(-15, -15, 0), 1e-6) &&
              same(placementOf(apart, q), moved(45, -15, 0), 1e-6),
          "at 1 every part has moved outward from the middle of the whole, as far again as it was from it");
    const gp_Dir alongX(1, 0, 0);
    const Placements inLine = exploded(a, shapes, s.placements, 1, &alongX);
    check(same(placementOf(inLine, p), moved(-15, 0, 0), 1e-6) && same(placementOf(inLine, r), moved(-15, 30, 0), 1e-6),
          "along a given axis they move along that and no other way");
    a.part(p)->pulled = gp_Vec(0, 0, 7);
    const Placements byHand = exploded(a, shapes, s.placements, 1);
    check(same(placementOf(byHand, p), moved(-15, -15, 7), 1e-6) && same(placementOf(exploded(a, shapes, s.placements, 0), p), gp_Trsf()),
          "a part pulled by hand is moved that much more - and at 0 not at all");

    // Parts inside a part go with it, and out from its middle as well.
    Assembly n;
    const PartId holder = n.addPart("Holder");
    const PartId left = n.addPart("Left", {}, holder);
    const PartId right = n.addPart("Right", {}, holder, moved(20, 0, 0));
    const PartId far = n.addPart("Far", {}, 0, moved(0, 50, 0));
    Shapes inside;
    inside[left] = cube;
    inside[right] = cube;
    inside[far] = cube;
    const Solved ns = solve(n);
    const Placements levels = exploded(n, inside, ns.placements, 1);
    check(same(placementOf(levels, holder), moved(0, -25, 0), 1e-6) && same(placementOf(levels, left), moved(-10, -25, 0), 1e-6) &&
              same(placementOf(levels, right), moved(30, -25, 0), 1e-6) && same(placementOf(levels, far), moved(-10, 75, 0), 1e-6),
          "parts inside a part move with it, and apart from each other, level by level");
  }

  std::printf("\n-- copies\n");
  {
    Assembly a;
    const PartId post = a.addPart("Post", {4, 5}, 0, moved(10, 0, 0));
    const PartId cap = a.addPart("Cap", {6}, post, moved(0, 0, 10));
    const std::vector<PartId> row = copyAlong(a, post, gp_Vec(0, 20, 0), 3);
    check(row.size() == 2 && a.parts.size() == 6 && same(a.worldPlacement(row[0]), moved(10, 20, 0)) &&
              same(a.worldPlacement(row[1]), moved(10, 40, 0)),
          "three in a row: two new parts, 20 and 40 along, each with a copy of what is inside it");
    const Part* second = a.part(row[1]);
    check(second && second->copyOf == post && second->copyNumber == 2 && second->bodies == a.part(post)->bodies &&
              a.children(row[1]).size() == 1 && a.part(a.children(row[1])[0])->copyOf == cap,
          "a copy holds the same bodies, under its own copy number");
    const std::vector<PartId> ring = copyAround(a, post, gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), 4, 2 * M_PI);
    check(ring.size() == 3 && isAt(gp_Pnt(0, 0, 0).Transformed(a.worldPlacement(ring[0])), 0, 10, 0) &&
              isAt(gp_Pnt(0, 0, 0).Transformed(a.worldPlacement(ring[1])), -10, 0, 0) &&
              isAt(gp_Pnt(0, 0, 0).Transformed(a.worldPlacement(ring[2])), 0, -10, 0) && a.part(ring[2])->copyNumber == 5,
          "four round an axis: three new parts, a quarter turn apart");
    const PartId twin = copyMirrored(a, post, gp_Pln(gp_Pnt(0, 0, 0), gp_Dir(1, 0, 0)));
    // The copy is shown as its own mirror image in its XY plane (z to -z)
    // and then placed: between them that must be the mirror asked for.
    const gp_Pnt shown = gp_Pnt(1, 2, -3).Transformed(a.worldPlacement(twin));
    check(twin != 0 && a.part(twin)->mirrored && !a.part(twin)->placement.IsNegative() && isAt(shown, -11, 2, 3),
          "mirrored: a part marked as a mirror image, standing where the mirror puts it " + said(shown));
    const PartId twinCap = a.children(twin).empty() ? 0 : a.children(twin)[0];
    const gp_Pnt capShown = gp_Pnt(1, 2, -3).Transformed(a.worldPlacement(twinCap));
    check(twinCap != 0 && a.part(twinCap)->mirrored && isAt(capShown, -11, 2, 13),
          "and what is inside it likewise " + said(capShown));
    const std::size_t before = a.parts.size();
    check(a.removePart(twin) && a.parts.size() == before - 2 && !a.part(twinCap), "a part goes with what is inside it");

    // A part put inside another stays where it stands; none goes inside
    // itself, however far down.
    Assembly t;
    const PartId outer = t.addPart("Outer", {}, 0, moved(10, 0, 0) * turned(gp_Dir(0, 0, 1), M_PI / 2));
    const PartId loose = t.addPart("Loose", {}, 0, moved(0, 7, 0));
    const PartId deep = t.addPart("Deep", {}, outer);
    check(t.setParent(loose, outer) && t.part(loose)->parent == outer && same(t.worldPlacement(loose), moved(0, 7, 0)) &&
              !same(t.part(loose)->placement, moved(0, 7, 0)) && !t.setParent(outer, deep) && !t.setParent(outer, outer) &&
              !t.setParent(loose, 99) && t.setParent(loose, 0) && same(t.part(loose)->placement, moved(0, 7, 0)),
          "a part put inside another stands where it stood, and none can be put inside itself");

    // A part with a hinged pair and a pair of gears inside it, stood on the
    // world: the copy has the hinges and the gears, and not the stand.
    Assembly j;
    const PartId holder = j.addPart("Holder");
    const PartId inner = j.addPart("Inner", {20}, holder);
    const PartId swing = j.addPart("Swing", {21}, holder);
    const PartId follower = j.addPart("Follower", {22}, holder);
    j.addJoint(JointKind::Rigid, 0, frameAtPoint(5, 0, 0), holder, Frame(), "Stand");
    const JointId pivot = j.addJoint(JointKind::Revolute, inner, frameAtPoint(0, 0, 3), swing, Frame(), "Pivot");
    const JointId geared = j.addJoint(JointKind::Revolute, inner, frameAtPoint(0, 9, 0), follower, Frame(), "Second");
    j.addGear(pivot, geared, 2.0, false, "Pair");
    j.setValue(pivot, 0, 0.5);
    // (Settled first: a copy is set down beside where the part stands, and
    // until then the holder still has the placement it was made with.)
    const bool stood = settle(j).ok;
    const std::vector<PartId> more = copyAlong(j, holder, gp_Vec(0, 40, 0), 2);
    const std::vector<PartId> within = more.empty() ? std::vector<PartId>() : j.children(more[0]);
    const bool copied = stood && more.size() == 1 && within.size() == 3 && j.joints.size() == 5 && j.links.size() == 2;
    check(copied && j.joints[3].a == within[0] && j.joints[3].b == within[1] && j.joints[3].name == "Pivot (2)" &&
              about(j.joints[3].freedom[0].value, 0.5) && j.joints[4].b == within[2] &&
              j.links[1].driver == j.joints[3].id && j.links[1].driven == j.joints[4].id && about(j.links[1].ratio, 2),
          "a copy takes the joints and links inside it, and not the one that stands it on the world");
    if (copied) {
      Solved s = solve(j);
      check(s.ok && s.free.size() == 1 && s.free[0] == more[0] && s.freedoms == 8 &&
                same(placementOf(s.placements, swing), moved(5, 0, 3) * turned(gp_Dir(0, 0, 1), 0.5)) &&
                same(placementOf(s.placements, within[1]), moved(5, 40, 3) * turned(gp_Dir(0, 0, 1), 0.5)) &&
                same(placementOf(s.placements, within[2]), moved(5, 49, 0) * turned(gp_Dir(0, 0, 1), 1.0)),
            "the copy stands as the original does, 40 along, its gears turning as the original's do");
      j.setValue(j.joints[3].id, 0, 1.0);
      s = solve(j);
      check(s.ok && same(placementOf(s.placements, swing), moved(5, 0, 3) * turned(gp_Dir(0, 0, 1), 0.5)) &&
                same(placementOf(s.placements, within[1]), moved(5, 40, 3) * turned(gp_Dir(0, 0, 1), 1.0)),
            "and its hinge turns without the original's turning");
    }
  }

  std::printf("\n-- saved and loaded\n");
  {
    Assembly a;
    const fc::Body body = fc::makeBox(1, 40, 30, 20);
    Frame onTop;
    for (TopExp_Explorer ex(body.shape(), TopAbs_FACE); ex.More(); ex.Next()) {
      Frame f;
      if (frameAt(body, ex.Current(), gp_Pnt(20, 15, 20), f) && f.z.Z() > 0.9) onTop = f;
    }
    const PartId frame = a.addPart("Frame \"A\" \\ one\nand a second line", {7, 9});
    a.part(frame)->grounded = true;
    a.part(frame)->colour = 0x336699;
    const PartId arm = a.addPart("Arm", {11}, 0, moved(10, 20, 30) * turned(gp_Dir(0.6, 0.8, 0), 0.7));
    const PartId pin = a.addPart("", {12}, arm, moved(1, 2, 3));
    a.part(pin)->visible = false;
    a.part(pin)->pulled = gp_Vec(0, 0, 5);
    copyMirrored(a, pin, gp_Pln(gp_Pnt(0, 0, 0), gp_Dir(0, 1, 0)));
    const JointId hinge = a.addJoint(JointKind::Revolute, frame, onTop, arm, frameAtPoint(1, 2, 3), "Hinge");
    Joint* h = a.joint(hinge);
    h->flip = true;
    h->angle = 0.25;
    h->offset = gp_Vec(0, 0, 1.5);
    h->axis = Axis::Y;
    h->freedom[0].value = 0.4;
    h->freedom[0].hasMin = true;
    h->freedom[0].min = -1;
    h->freedom[0].hasMax = true;
    h->freedom[0].max = 2;
    h->freedom[0].hasRest = true;
    h->freedom[0].rest = 0.1;
    const JointId slot = a.addJoint(JointKind::PinSlot, arm, Frame(), pin, frameAtPoint(0.1, 0.2, 0.3), "Slot");
    a.joint(slot)->slot = Axis::Y;
    a.joint(slot)->freedom[1].value = 1.0 / 3.0;
    const LinkId rack = a.addGear(hinge, slot, 0.5, true, "Rack");
    a.links.back().offset = 0.125;
    a.addGroup({frame, arm}, "Pair");
    Study study;
    study.name = "Open";
    study.length = 4;
    study.driven.push_back({hinge, 0, 0.0, 1.5, 0.5, 3.5});
    a.addStudy(study);
    a.part(frame)->number = "P-100";
    a.part(frame)->description = "the frame as \"drawn\"";
    a.joint(hinge)->freedom[0].home = 0.3;
    a.joint(hinge)->locked = true;
    a.joint(slot)->suppressed = true;

    const std::string text = save(a);
    Assembly b;
    std::string why;
    const bool read = load(text, b, &why);
    check(onTop.keyed && rack != 0 && read, std::string("an assembly is saved and read back") + (read ? "" : ": " + why));
    check(read && sameAssembly(a, b), "and is the same assembly: every part, frame, joint, link, group and study");
    check(read && b.parts[0].name == "Frame \"A\" \\ one\nand a second line" && b.joints[0].frameA.keyed &&
              b.joints[0].frameA.key == onTop.key,
          "a name with quotes and a new line in it comes back as it was, and a frame still knows its face");
    check(read && b.parts[0].number == "P-100" && b.parts[0].description == "the frame as \"drawn\"" &&
              b.joints[0].locked && about(b.joints[0].freedom[0].home, 0.3) && b.joints[1].suppressed && !b.joints[1].locked,
          "a part's number and description, and a joint locked or switched off, come back too");
    // A line as it was written before there was anything after the name.
    Assembly old;
    const std::string before = std::string("facecad-parts 1\n") + "part 1 0 0 1 0 11845820 0 0" + " 0 0 0 0 0 0 1" +
                               " 0 0 0" + " 0" + " \"Old\"\n" + "end\n";
    check(load(before, old, &why) && old.parts.size() == 1 && old.parts[0].name == "Old" && old.parts[0].number.empty() &&
              old.parts[0].visible && same(old.parts[0].placement, gp_Trsf()),
          "a line that stops at the name is still a whole line");
    const Solved sa = solve(a), sb = solve(b);
    bool sameSolve = read && sa.ok == sb.ok && sa.placements.size() == sb.placements.size();
    for (const auto& entry : sa.placements) sameSolve = sameSolve && same(entry.second, placementOf(sb.placements, entry.first));
    check(sameSolve, "and solves to the same placements");
    check(text.find(',') == std::string::npos, "no number in the text is written with a comma");
    Assembly c;
    check(!load("not this", c, &why) && !why.empty() && !load(text.substr(0, text.size() / 2), c, &why),
          "what is not a parts file, or half of one, is refused: " + why);
  }

  std::printf("\n-- fasteners\n");
  {
    FastenerSpec spec;
    spec.kind = FastenerKind::SocketCap;
    spec.size = 6;
    spec.length = 20;
    const Fastener screw = makeFastener(spec);
    check(screw.ok() && screw.name == "M6 x 20 socket cap screw", "an M6 x 20 socket cap screw is made, and named: " +
                                                                      (screw.ok() ? screw.name : screw.error));
    if (screw.ok()) {
      double lo[3], hi[3];
      extent(screw.shape, lo, hi);
      check(about(lo[0], -5, 1e-4) && about(hi[0], 5, 1e-4) && about(hi[2], 6, 1e-4) && hasCylinder(screw.shape, 5),
            "its head is 10 across and 6 high");
      check(hasCylinder(screw.shape, 3) && about(lo[2], -20, 1e-4), "its shank 6 across and 20 long, below the head");
      const double cylinders = M_PI * 25 * 6 + M_PI * 9 * 20, socket = std::sqrt(3.0) / 2 * 25 * 3;
      const double volume = volumeOf(screw.shape);
      check(BRepCheck_Analyzer(screw.shape).IsValid() && solidsIn(screw.shape) == 1 &&
                std::fabs(volume - (cylinders - socket)) < 0.03 * (cylinders - socket) && volume < cylinders - socket,
            "a valid solid, a little under its two cylinders less the socket: " + std::to_string(volume) + " to " +
                std::to_string(cylinders - socket));
      check(about(screw.pitch, 1) && about(screw.threaded, 20), "with a thread of pitch 1 noted, all the way along");
    }
    spec.notePitch = true;
    check(fastenerName(spec) == "M6 x 20 socket cap screw, pitch 1", "the pitch goes in the name when asked: " + fastenerName(spec));

    FastenerSpec nutSpec;
    nutSpec.kind = FastenerKind::HexNut;
    nutSpec.size = 8;
    const Fastener nut = makeFastener(nutSpec);
    check(nut.ok() && nut.name == "M8 nut", "an M8 nut: " + (nut.ok() ? nut.name : nut.error));
    if (nut.ok()) {
      double lo[3], hi[3];
      extent(nut.shape, lo, hi);
      check(about(lo[0], -6.5, 1e-4) && about(hi[0], 6.5, 1e-4) && about(hi[1], 13 / std::sqrt(3.0), 1e-4),
            "13 across its flats, and 15.01 across its corners");
      check(about(lo[2], 0, 1e-4) && about(hi[2], 6.8, 1e-4), "6.8 high, standing on Z = 0");
      check(hasCylinder(nut.shape, 4), "its hole 8 across: the thread's nominal diameter, not its minor one");
    }

    FastenerSize size;
    check(fastenerSize(FastenerKind::SocketCap, 6, size) && about(size.headDiameter, 10) && about(size.headHeight, 6) &&
              about(size.socket, 5) && about(size.pitch, 1),
          "the standard's own numbers can be asked for");
    HoleSizes hole;
    check(holeFor(6, hole) && about(hole.close, 6.4) && about(hole.normal, 6.6) && about(hole.loose, 7) &&
              about(hole.tapDrill, 5) && about(hole.counterbore, 11) && about(hole.countersink, 13.71) &&
              hole.counterboreDepth > 6,
          "for an M6 hole: 6.4, 6.6 or 7 clear, 5 to tap, 11 to sink a cap screw's head");
    check(!holeFor(7, hole), "and nothing for a size there is not");

    // Every kind at every size its standard has, at the shortest and the
    // longest of its usual lengths; and a refusal for every size it has not.
    const double sizes[] = {2, 2.5, 3, 4, 5, 6, 8, 10, 12, 16, 20, 24};
    int exist = 0, absent = 0, refused = 0, made = 0, sound = 0;
    std::string firstBad;
    for (FastenerKind kind : fastenerKinds())
      for (double each : sizes) {
        FastenerSpec one;
        one.kind = kind;
        one.size = each;
        if (!fastenerExists(kind, each)) {
          ++absent;
          const Fastener none = makeFastener(one);
          refused += !none.ok() && none.error == "No such size";
          continue;
        }
        ++exist;
        std::vector<double> lengths = usualLengths(kind, each);
        if (lengths.size() > 1) lengths = {lengths.front(), lengths.back()};
        if (!fastenerHasLength(kind)) lengths = {0};
        if (lengths.empty() && firstBad.empty()) firstBad = fastenerName(one) + ": no usual length";
        for (double length : lengths) {
          one.length = length;
          ++made;
          const Fastener f = makeFastener(one);
          const bool good = f.ok() && BRepCheck_Analyzer(f.shape).IsValid() && solidsIn(f.shape) == 1 &&
                            volumeOf(f.shape) > 0 && f.name == fastenerName(one);
          sound += good;
          if (!good && firstBad.empty()) firstBad = fastenerName(one) + (f.error.empty() ? "" : ": " + f.error);
        }
      }
    check(exist == 134 && made > exist && sound == made && firstBad.empty(),
          "every kind at every size builds a valid solid: " + std::to_string(sound) + " of " + std::to_string(made) +
              (firstBad.empty() ? "" : ", first to fail " + firstBad));
    check(absent == 10 && refused == absent, "and the " + std::to_string(absent) + " sizes the standards do not have are refused");

    std::string why;
    const fc::Body named = fastenerBody(42, spec, &why);
    int faces = 0, known = 0;
    if (!named.isNull())
      for (TopExp_Explorer ex(named.shape(), TopAbs_FACE); ex.More(); ex.Next()) {
        ++faces;
        fc::ElementKey key;
        known += named.keyOf(ex.Current(), key);
      }
    int faceNames = 0;
    for (const fc::ElementKey& k : named.keys()) faceNames += k.kind == fc::Kind::Face;
    check(!named.isNull() && faces > 0 && known == faces && faceNames == faces,
          "as a body for the design, every face of a fastener has a name of its own (" + std::to_string(known) +
              " of " + std::to_string(faces) + ")" + (why.empty() ? "" : ": " + why));
    // A set screw 4 long has the middle of its side above the floor of its
    // socket, one 30 long far below it: the names must not go by that.
    FastenerSpec grub;
    grub.kind = FastenerKind::SetScrew;
    grub.size = 6;
    grub.length = 4;
    const fc::Body stubby = fastenerBody(7, grub);
    grub.length = 30;
    const fc::Body lanky = fastenerBody(7, grub);
    fc::ElementKey side1, side2, floor1, floor2;
    check(roundFaceKey(stubby, 3, side1) && roundFaceKey(lanky, 3, side2) && side1 == side2 &&
              flatFaceKey(stubby, -2, floor1) && flatFaceKey(lanky, -2, floor2) && floor1 == floor2 && !(side1 == floor1),
          "made longer, a fastener's side is still its side and its socket's floor still the floor");
    FastenerSpec stub = spec;
    stub.length = 0.5;
    check(!makeFastener(stub).ok() && makeFastener(stub).error == "Too short", "a screw too short to be one is refused");
  }

  std::printf("\n%s (%d failure%s)\n", failures ? "FAILED" : "PASSED", failures, failures == 1 ? "" : "s");
  return failures ? 1 : 0;
}
