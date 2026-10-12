#include "Parts.hpp"

#include "Features.hpp"
#include "Numbers.hpp"
#include "Watch.hpp"

#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepAlgoAPI_Common.hxx>
#include <BRepBndLib.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <BRepGProp.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <Bnd_Box.hxx>
#include <GProp_GProps.hxx>
#include <Precision.hxx>
#include <Standard_Failure.hxx>
#include <TopExp_Explorer.hxx>
#include <TopLoc_Location.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Vertex.hxx>
#include <gp_Ax3.hxx>
#include <gp_Circ.hxx>
#include <gp_Cylinder.hxx>
#include <gp_Quaternion.hxx>
#include <gp_Sphere.hxx>

#include <algorithm>
#include <charconv>
#include <cmath>
#include <set>
#include <system_error>
#include <utility>

namespace fc::parts {
namespace {

const double kTwoPi = 2 * M_PI;

gp_Trsf movedBy(const gp_Vec& v) {
  gp_Trsf t;
  t.SetTranslation(v);
  return t;
}

gp_Trsf turnedAbout(const gp_Dir& axis, double angle) {
  gp_Trsf t;
  t.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), axis), angle);
  return t;
}

gp_Dir dirOf(Axis a) {
  return a == Axis::X ? gp_Dir(1, 0, 0) : a == Axis::Y ? gp_Dir(0, 1, 0) : gp_Dir(0, 0, 1);
}

Axis after(Axis a) { return a == Axis::X ? Axis::Y : a == Axis::Y ? Axis::Z : Axis::X; }

// What takes the world's own frame onto the one at `o` with these axes: a
// turn and a move and nothing else, whatever went into working the axes out.
gp_Trsf standingAt(const gp_Pnt& o, const gp_Dir& z, const gp_Dir& x) {
  gp_Trsf t;
  t.SetDisplacement(gp_Ax3(), gp_Ax3(o, z, x));
  return t;
}

// An axis pointing the way its largest component is positive (and, between
// components as large as each other, Z before Y before X). Which of its two
// ways the kernel has an axis pointing follows from how the face or edge
// happened to be made, and is not the same from one rebuild to the next.
gp_Dir settled(const gp_Dir& d) {
  const double c[3] = {d.Z(), d.Y(), d.X()};
  int most = 0;
  for (int i = 1; i < 3; ++i)
    if (std::fabs(c[i]) > std::fabs(c[most]) + 1e-9) most = i;
  return c[most] < 0 ? d.Reversed() : d;
}

// The X that goes with a Z: one that depends on the Z and on nothing else,
// as a sketch plane's does.
gp_Dir steadyX(const gp_Dir& z) { return steadyFrame(z, gp_Pnt(0, 0, 0)).XDirection(); }

Frame made(const gp_Pnt& o, const gp_Dir& z, Frame::From from) {
  Frame f;
  f.origin = o;
  f.z = z;
  f.x = steadyX(z);
  f.from = from;
  return f;
}

// A point that has no direction of its own: the part's Z and X.
Frame madeUnturned(const gp_Pnt& o, Frame::From from) {
  Frame f;
  f.origin = o;
  f.from = from;
  return f;
}

gp_Pnt between(const gp_Pnt& a, const gp_Pnt& b) {
  return gp_Pnt(0.5 * (a.X() + b.X()), 0.5 * (a.Y() + b.Y()), 0.5 * (a.Z() + b.Z()));
}

// The three frames along an axis from p0 to p1: the middle first, so that a
// click as near to it as to an end takes the middle.
void alongAxis(std::vector<Frame>& out, gp_Pnt p0, gp_Pnt p1, const gp_Dir& kernelWay,
               Frame::From middle, Frame::From start, Frame::From end) {
  const gp_Dir way = settled(kernelWay);
  if (way.Dot(kernelWay) < 0) std::swap(p0, p1);
  out.push_back(made(between(p0, p1), way, middle));
  out.push_back(made(p0, way, start));
  out.push_back(made(p1, way, end));
}

template <class Things>
std::string freshName(const char* base, const Things& things) {
  for (std::size_t n = things.size() + 1;; ++n) {
    const std::string name = std::string(base) + " " + std::to_string(n);
    bool taken = false;
    for (const auto& t : things) taken = taken || t.name == name;
    if (!taken) return name;
  }
}

}  // namespace

// ------------------------------------------------------------------ frames

gp_Dir Frame::y() const {
  try {
    return z.Crossed(x);
  } catch (const Standard_Failure&) {
    return gp_Dir(0, 1, 0);           // X along Z: no frame at all
  }
}

gp_Trsf Frame::placement() const {
  try {
    return standingAt(origin, z, x);
  } catch (const Standard_Failure&) {
    // X along Z says nothing about how the frame is turned; where it is, it
    // still says.
    return movedBy(gp_Vec(gp_Pnt(0, 0, 0), origin));
  }
}

Frame frameOf(const gp_Trsf& placement) {
  Frame f;
  f.origin = gp_Pnt(0, 0, 0).Transformed(placement);
  f.z = gp_Dir(0, 0, 1).Transformed(placement);
  f.x = gp_Dir(1, 0, 0).Transformed(placement);
  return f;
}

const char* frameLabel(Frame::From from) {
  switch (from) {
    case Frame::From::Given:          return "Given";
    case Frame::From::FaceMiddle:     return "Face middle";
    case Frame::From::CircleCentre:   return "Circle centre";
    case Frame::From::CylinderMiddle: return "Axis middle";
    case Frame::From::CylinderStart:  return "Axis start";
    case Frame::From::CylinderEnd:    return "Axis end";
    case Frame::From::EdgeMiddle:     return "Edge middle";
    case Frame::From::EdgeStart:      return "Edge start";
    case Frame::From::EdgeEnd:        return "Edge end";
    case Frame::From::Vertex:         return "Corner";
    case Frame::From::SphereCentre:   return "Ball centre";
  }
  return "";
}

std::vector<Frame> framesOf(const TopoDS_Shape& sub) {
  std::vector<Frame> out;
  if (sub.IsNull()) return out;
  try {
    if (sub.ShapeType() == TopAbs_VERTEX) {
      out.push_back(madeUnturned(BRep_Tool::Pnt(TopoDS::Vertex(sub)), Frame::From::Vertex));
    } else if (sub.ShapeType() == TopAbs_EDGE) {
      const TopoDS_Edge edge = TopoDS::Edge(sub);
      if (BRep_Tool::Degenerated(edge)) return out;
      BRepAdaptor_Curve c(edge);
      const double f = c.FirstParameter(), l = c.LastParameter();
      if (!(l > f) || Precision::IsInfinite(f) || Precision::IsInfinite(l)) return out;
      if (c.GetType() == GeomAbs_Line) {
        const gp_Pnt p0 = c.Value(f), p1 = c.Value(l);
        if (p0.Distance(p1) < Precision::Confusion()) return out;
        alongAxis(out, p0, p1, gp_Dir(gp_Vec(p0, p1)), Frame::From::EdgeMiddle, Frame::From::EdgeStart,
                  Frame::From::EdgeEnd);
      } else if (c.GetType() == GeomAbs_Circle) {
        // An arc as much as a whole circle: its centre is where the pin goes.
        const gp_Circ k = c.Circle();
        out.push_back(made(k.Location(), settled(k.Axis().Direction()), Frame::From::CircleCentre));
      }
    } else if (sub.ShapeType() == TopAbs_FACE) {
      const TopoDS_Face face = TopoDS::Face(sub);
      BRepAdaptor_Surface s(face);
      gp_Pln flat;
      if (s.GetType() == GeomAbs_Cylinder) {
        // As long as the face is, which is not as long as the surface under
        // it: that goes on for ever.
        const gp_Cylinder cyl = s.Cylinder();
        const double v0 = s.FirstVParameter(), v1 = s.LastVParameter();
        if (Precision::IsInfinite(v0) || Precision::IsInfinite(v1)) return out;
        const gp_Dir axis = cyl.Axis().Direction();
        alongAxis(out, cyl.Location().Translated(gp_Vec(axis) * v0), cyl.Location().Translated(gp_Vec(axis) * v1),
                  axis, Frame::From::CylinderMiddle, Frame::From::CylinderStart, Frame::From::CylinderEnd);
      } else if (s.GetType() == GeomAbs_Sphere) {
        out.push_back(madeUnturned(s.Sphere().Location(), Frame::From::SphereCentre));
      } else if (flatPlane(face, flat)) {
        // The plane looks the way its surface does; the face may be the
        // other side of it.
        gp_Dir outward = flat.Axis().Direction();
        if (face.Orientation() == TopAbs_REVERSED) outward.Reverse();
        GProp_GProps g;
        BRepGProp::SurfaceProperties(face, g);
        if (!(g.Mass() > 0)) return out;
        out.push_back(made(g.CentreOfMass(), outward, Frame::From::FaceMiddle));
      }
    }
  } catch (const Standard_Failure&) {
    out.clear();                      // geometry the kernel cannot be asked about offers nothing
  }
  return out;
}

bool frameAt(const TopoDS_Shape& sub, const gp_Pnt& clicked, Frame& out) {
  const std::vector<Frame> all = framesOf(sub);
  if (all.empty()) return false;
  std::size_t best = 0;
  for (std::size_t i = 1; i < all.size(); ++i)
    if (all[i].origin.Distance(clicked) < all[best].origin.Distance(clicked) - 1e-9) best = i;
  out = all[best];
  return true;
}

std::vector<Frame> framesOf(const Body& body, const TopoDS_Shape& sub) {
  std::vector<Frame> all = framesOf(sub);
  ElementKey key;
  if (!all.empty() && body.keyOf(sub, key))
    for (Frame& f : all) {
      f.keyed = true;
      f.key = key;
    }
  return all;
}

bool frameAt(const Body& body, const TopoDS_Shape& sub, const gp_Pnt& clicked, Frame& out) {
  if (!frameAt(sub, clicked, out)) return false;
  ElementKey key;
  if (body.keyOf(sub, key)) {
    out.keyed = true;
    out.key = key;
  }
  return true;
}

bool followFrame(const Body& body, Frame& frame) {
  using F = Frame::From;
  if (!frame.keyed || frame.from == F::Given) return false;
  const Resolved r = body.resolve(frame.key);
  // One thing or nothing: of several look-alikes none is "the" one.
  if (r.conf == Confidence::Lost || r.conf == Confidence::Ambiguous || r.shapes.size() != 1) return false;
  const std::vector<Frame> now = framesOf(r.shapes.front());
  if (now.empty()) return false;

  // An axis that now comes out pointing the other way is the same axis: it
  // is taken the way it pointed, and its start is then what is now its end.
  const bool axial = frame.from != F::FaceMiddle && frame.from != F::Vertex && frame.from != F::SphereCentre;
  const bool turned = axial && now.front().z.Dot(frame.z) < 0;
  F want = frame.from;
  if (turned) {
    if (want == F::CylinderStart) want = F::CylinderEnd;
    else if (want == F::CylinderEnd) want = F::CylinderStart;
    else if (want == F::EdgeStart) want = F::EdgeEnd;
    else if (want == F::EdgeEnd) want = F::EdgeStart;
  }
  for (const Frame& f : now) {
    if (f.from != want) continue;
    Frame found = f;
    found.from = frame.from;
    if (turned) {
      found.z = f.z.Reversed();
      found.x = steadyX(found.z);
    }
    found.keyed = true;
    found.key = frame.key;
    frame = found;
    return true;
  }
  return false;
}

// ------------------------------------------------------------------ joints

int freedomCount(JointKind kind) {
  switch (kind) {
    case JointKind::Rigid:       return 0;
    case JointKind::Revolute:    return 1;
    case JointKind::Slider:      return 1;
    case JointKind::Cylindrical: return 2;
    case JointKind::PinSlot:     return 2;
    case JointKind::Planar:      return 3;
    case JointKind::Ball:        return 3;
  }
  return 0;
}

bool freedomTurns(JointKind kind, int freedom) {
  switch (kind) {
    case JointKind::Rigid:       return false;
    case JointKind::Revolute:    return freedom == 0;
    case JointKind::Slider:      return false;
    case JointKind::Cylindrical: return freedom == 0;
    case JointKind::PinSlot:     return freedom == 0;
    case JointKind::Planar:      return freedom == 2;
    case JointKind::Ball:        return freedom >= 0 && freedom < 3;
  }
  return false;
}

const char* freedomLabel(JointKind kind, int freedom) {
  if (freedom < 0 || freedom >= freedomCount(kind)) return "";
  switch (kind) {
    case JointKind::Rigid:       return "";
    case JointKind::Revolute:    return "Turn";
    case JointKind::Slider:      return "Slide";
    case JointKind::Cylindrical: return freedom == 0 ? "Turn" : "Slide";
    case JointKind::PinSlot:     return freedom == 0 ? "Turn" : "Slide";
    case JointKind::Planar:      return freedom == 0 ? "Slide 1" : freedom == 1 ? "Slide 2" : "Turn";
    case JointKind::Ball:        return freedom == 0 ? "Pitch" : freedom == 1 ? "Yaw" : "Roll";
  }
  return "";
}

const char* jointLabel(JointKind kind) {
  switch (kind) {
    case JointKind::Rigid:       return "Fixed";
    case JointKind::Revolute:    return "Hinge";
    case JointKind::Slider:      return "Slide";
    case JointKind::Cylindrical: return "Turn and slide";
    case JointKind::PinSlot:     return "Pin in slot";
    case JointKind::Planar:      return "Flat";
    case JointKind::Ball:        return "Ball";
  }
  return "";
}

gp_Trsf jointSetting(const Joint& j) {
  gp_Trsf t = movedBy(j.offset);
  t.Multiply(turnedAbout(gp_Dir(0, 0, 1), j.angle));
  if (j.flip) t.Multiply(turnedAbout(gp_Dir(1, 0, 0), M_PI));
  return t;
}

gp_Trsf jointMovement(const Joint& j, const std::array<double, 3>& v) {
  const gp_Dir axis = dirOf(j.axis);
  switch (j.kind) {
    case JointKind::Rigid:
      break;
    case JointKind::Revolute:
      return turnedAbout(axis, v[0]);
    case JointKind::Slider:
      return movedBy(gp_Vec(axis) * v[0]);
    case JointKind::Cylindrical:
      return movedBy(gp_Vec(axis) * v[1]) * turnedAbout(axis, v[0]);
    case JointKind::PinSlot:
      // Along the slot as part A has it, and turned there.
      return movedBy(gp_Vec(dirOf(j.slot)) * v[1]) * turnedAbout(axis, v[0]);
    case JointKind::Planar: {
      const Axis first = after(j.axis), second = after(first);
      return movedBy(gp_Vec(dirOf(first)) * v[0] + gp_Vec(dirOf(second)) * v[1]) * turnedAbout(axis, v[2]);
    }
    case JointKind::Ball:
      return turnedAbout(gp_Dir(0, 0, 1), v[1]) * turnedAbout(gp_Dir(0, 1, 0), v[0]) *
             turnedAbout(gp_Dir(1, 0, 0), v[2]);
  }
  return gp_Trsf();
}

gp_Trsf jointBetween(const Joint& j) {
  // Set first, then moved: the movement is on the left, so it is in frame
  // A's axes whatever the setting has done to part b -- a hinge turns the
  // same way about A's Z whether or not b has been turned over to face it.
  return jointMovement(j, {j.freedom[0].value, j.freedom[1].value, j.freedom[2].value}) * jointSetting(j);
}

// ---------------------------------------------------------------- assembly

Part* Assembly::part(PartId id) {
  for (Part& p : parts)
    if (p.id == id) return &p;
  return nullptr;
}

const Part* Assembly::part(PartId id) const {
  for (const Part& p : parts)
    if (p.id == id) return &p;
  return nullptr;
}

Joint* Assembly::joint(JointId id) {
  for (Joint& j : joints)
    if (j.id == id) return &j;
  return nullptr;
}

const Joint* Assembly::joint(JointId id) const {
  for (const Joint& j : joints)
    if (j.id == id) return &j;
  return nullptr;
}

std::vector<PartId> Assembly::children(PartId id) const {
  std::vector<PartId> out;
  for (const Part& p : parts)
    if (p.parent == id) out.push_back(p.id);
  return out;
}

PartId Assembly::addPart(const std::string& name, const std::vector<FeatureId>& bodies, PartId parent,
                         const gp_Trsf& placement) {
  Part p;
  p.id = ++lastId;
  p.name = name.empty() ? freshName("Part", parts) : name;
  p.parent = part(parent) ? parent : 0;
  p.bodies = bodies;
  p.placement = placement;
  parts.push_back(p);
  return p.id;
}

JointId Assembly::addJoint(JointKind kind, PartId a, const Frame& onA, PartId b, const Frame& onB,
                           const std::string& name) {
  if (a == b || (a != 0 && !part(a)) || (b != 0 && !part(b))) return 0;
  Joint j;
  j.id = ++lastId;
  j.name = name.empty() ? freshName(jointLabel(kind), joints) : name;
  j.kind = kind;
  j.a = a;
  j.b = b;
  j.frameA = onA;
  j.frameB = onB;
  joints.push_back(j);
  return j.id;
}

JointId Assembly::addJointAsBuilt(JointKind kind, PartId a, PartId b, const Frame& at, PartId atOf,
                                  const std::string& name) {
  if (a == b || (a != 0 && !part(a)) || (b != 0 && !part(b))) return 0;
  if (atOf != 0 && atOf != a && atOf != b) return 0;
  // The one frame, in the world; then as each part sees it from where it
  // stands. Both parts' frames are then one frame, and a joint that has not
  // moved leaves them so.
  const gp_Trsf inWorld = worldPlacement(atOf) * at.placement();
  Frame onA = frameOf(worldPlacement(a).Inverted() * inWorld);
  Frame onB = frameOf(worldPlacement(b).Inverted() * inWorld);
  if (atOf == a) onA = at;
  if (atOf == b) onB = at;
  return addJoint(kind, a, onA, b, onB, name);
}

LinkId Assembly::addGear(JointId driver, JointId driven, double ratio, bool reversed, const std::string& name) {
  Link l;
  l.name = name.empty() ? freshName("Gears", links) : name;
  l.driver = driver;
  l.driven = driven;
  l.ratio = ratio;
  l.reversed = reversed;
  return addLink(l);
}

LinkId Assembly::addScrew(JointId turning, JointId sliding, double perTurn, bool reversed, const std::string& name) {
  // The turn is kept in radians, so "per turn" is per two pi of it. Which
  // freedom of each joint is meant follows from what the joint is: a hinge
  // has only its turn, a joint that turns and slides is driven by its slide.
  const Joint* from = joint(turning);
  const Joint* to = joint(sliding);
  if (!from || !to) return 0;
  int turn = -1, slide = -1;
  for (int i = 0; i < freedomCount(from->kind) && turn < 0; ++i)
    if (freedomTurns(from->kind, i)) turn = i;
  for (int i = 0; i < freedomCount(to->kind) && slide < 0; ++i)
    if (!freedomTurns(to->kind, i)) slide = i;
  // A slide for the turning joint, or a hinge for the sliding one, has
  // nothing a screw could be: "per turn" of a length means nothing.
  if (turn < 0 || slide < 0) return 0;
  Link l;
  l.name = name.empty() ? freshName("Screw", links) : name;
  l.driver = turning;
  l.driven = sliding;
  l.driverFreedom = turn;
  l.drivenFreedom = slide;
  l.ratio = perTurn / kTwoPi;
  l.reversed = reversed;
  return addLink(l);
}

LinkId Assembly::addLink(Link link) {
  const Joint* from = joint(link.driver);
  const Joint* to = joint(link.driven);
  if (!from || !to) return 0;
  if (link.driverFreedom < 0 || link.driverFreedom >= freedomCount(from->kind)) return 0;
  if (link.drivenFreedom < 0 || link.drivenFreedom >= freedomCount(to->kind)) return 0;
  if (link.driver == link.driven && link.driverFreedom == link.drivenFreedom) return 0;
  if (link.name.empty()) link.name = freshName("Link", links);
  link.id = ++lastId;
  links.push_back(link);
  return link.id;
}

GroupId Assembly::addGroup(const std::vector<PartId>& members, const std::string& name) {
  Group g;
  for (PartId id : members)
    if (part(id) && std::find(g.parts.begin(), g.parts.end(), id) == g.parts.end()) g.parts.push_back(id);
  if (g.parts.size() < 2) return 0;   // one part is locked to nothing
  g.id = ++lastId;
  g.name = name.empty() ? freshName("Group", groups) : name;
  groups.push_back(g);
  return g.id;
}

StudyId Assembly::addStudy(Study study) {
  if (study.name.empty()) study.name = freshName("Study", studies);
  study.id = ++lastId;
  studies.push_back(study);
  return study.id;
}

bool Assembly::removeJoint(JointId id) {
  const auto at = std::find_if(joints.begin(), joints.end(), [&](const Joint& j) { return j.id == id; });
  if (at == joints.end()) return false;
  joints.erase(at);
  links.erase(std::remove_if(links.begin(), links.end(),
                             [&](const Link& l) { return l.driver == id || l.driven == id; }),
              links.end());
  for (Study& s : studies)
    s.driven.erase(std::remove_if(s.driven.begin(), s.driven.end(), [&](const Driven& d) { return d.joint == id; }),
                   s.driven.end());
  return true;
}

bool Assembly::removePart(PartId id) {
  if (!part(id)) return false;
  // It and all that is inside it, however deep.
  std::set<PartId> going = {id};
  for (bool more = true; more;) {
    more = false;
    for (const Part& p : parts)
      if (going.count(p.parent) && going.insert(p.id).second) more = true;
  }
  std::vector<JointId> loose;
  for (const Joint& j : joints)
    if (going.count(j.a) || going.count(j.b)) loose.push_back(j.id);
  for (JointId j : loose) removeJoint(j);
  for (Group& g : groups)
    g.parts.erase(std::remove_if(g.parts.begin(), g.parts.end(), [&](PartId p) { return going.count(p) != 0; }),
                  g.parts.end());
  groups.erase(std::remove_if(groups.begin(), groups.end(), [](const Group& g) { return g.parts.size() < 2; }),
               groups.end());
  parts.erase(std::remove_if(parts.begin(), parts.end(), [&](const Part& p) { return going.count(p.id) != 0; }),
              parts.end());
  return true;
}

gp_Trsf Assembly::worldPlacement(PartId id) const {
  gp_Trsf world;
  // (Counted, so that parts wrongly set inside each other end somewhere.)
  std::size_t up = 0;
  for (const Part* p = part(id); p && up <= parts.size(); p = part(p->parent), ++up) world.PreMultiply(p->placement);
  return world;
}

void Assembly::setWorldPlacement(PartId id, const gp_Trsf& world) {
  Part* p = part(id);
  if (!p) return;
  p->placement = worldPlacement(p->parent).Inverted() * world;
}

bool Assembly::setParent(PartId id, PartId parent) {
  Part* p = part(id);
  if (!p || (parent != 0 && !part(parent))) return false;
  // Up from the new parent to the top: the part itself must not be met.
  std::size_t up = 0;
  for (const Part* q = part(parent); q && up <= parts.size(); q = part(q->parent), ++up)
    if (q->id == id) return false;
  const gp_Trsf world = worldPlacement(id);
  p->parent = parent;
  setWorldPlacement(id, world);
  return true;
}

bool Assembly::setValue(JointId id, int freedom, double value) {
  Joint* j = joint(id);
  if (!j || j->locked || freedom < 0 || freedom >= freedomCount(j->kind) || !std::isfinite(value)) return false;
  j->freedom[freedom].value = value;
  return true;
}

void Assembly::toRest() {
  for (Joint& j : joints) {
    if (j.locked) continue;
    for (int i = 0; i < freedomCount(j.kind); ++i)
      if (j.freedom[i].hasRest) j.freedom[i].value = j.freedom[i].rest;
  }
}

bool Assembly::setHome(JointId id) {
  Joint* j = joint(id);
  if (!j) return false;
  for (Freedom& f : j->freedom) f.home = f.value;
  return true;
}

bool Assembly::toHome(JointId id) {
  Joint* j = joint(id);
  if (!j || j->locked) return false;
  for (Freedom& f : j->freedom) f.value = f.home;
  return true;
}

// ---------------------------------------------------------------- solving

namespace {

bool sameTrsf(const gp_Trsf& p, const gp_Trsf& q, double tol) {
  if ((gp_Vec(p.TranslationPart()) - gp_Vec(q.TranslationPart())).Magnitude() > tol) return false;
  for (int r = 1; r <= 3; ++r)
    for (int c = 1; c <= 3; ++c)
      if (std::fabs(p.Value(r, c) - q.Value(r, c)) > tol) return false;
  return true;
}

bool finiteTrsf(const gp_Trsf& t) {
  for (int r = 1; r <= 3; ++r)
    for (int c = 1; c <= 4; ++c)
      if (!std::isfinite(t.Value(r, c))) return false;
  return true;
}

gp_Trsf whereOf(const Placements& at, PartId id) {
  const auto it = at.find(id);
  return it == at.end() ? gp_Trsf() : it->second;
}

}  // namespace

Solved solve(const Assembly& a, double tolerance) {
  Solved out;
  const double tol = tolerance > 0 ? tolerance : 1e-6;
  auto wrong = [&](const std::string& what) {
    if (out.error.empty()) out.error = what;
  };

  // The values first: as set, then as the links make them, then as the
  // limits allow.
  for (const Joint& j : a.joints) out.values[j.id] = {j.freedom[0].value, j.freedom[1].value, j.freedom[2].value};
  // A value that was not to be had, noted once: what was first asked, and
  // where it has ended up.
  auto hold = [&](JointId joint, int freedom, double asked, double held) {
    for (Held& h : out.held)
      if (h.joint == joint && h.freedom == freedom) {
        h.held = held;
        return;
      }
    out.held.push_back({joint, freedom, asked, held});
  };
  auto within = [](const Freedom& f, double v) {
    if (f.hasMin && v < f.min) v = f.min;
    if (f.hasMax && v > f.max) v = f.max;
    return v;
  };
  // The links that count: both joints there and switched on, both freedoms
  // ones the joints have, and not a freedom following itself.
  auto counts = [&](const Link& l, const Joint*& from, const Joint*& to) {
    from = a.joint(l.driver);
    to = a.joint(l.driven);
    if (!from || !to || from->suppressed || to->suppressed) return false;
    if (l.driverFreedom < 0 || l.driverFreedom >= freedomCount(from->kind)) return false;
    if (l.drivenFreedom < 0 || l.drivenFreedom >= freedomCount(to->kind)) return false;
    return !(l.driver == l.driven && l.driverFreedom == l.drivenFreedom);
  };
  // What a link sets. The value such a freedom was left at is not asked for
  // by anyone: it is not held to its limits and reported, the link's is.
  std::set<std::pair<JointId, int>> linked;
  for (const Link& l : a.links) {
    const Joint *from = nullptr, *to = nullptr;
    if (counts(l, from, to) && !to->locked) linked.insert({l.driven, l.drivenFreedom});
  }
  for (const Joint& j : a.joints) {
    // A locked joint stays where it is, even outside limits set since.
    if (j.locked) continue;
    std::array<double, 3>& v = out.values[j.id];
    for (int i = 0; i < freedomCount(j.kind); ++i) {
      if (linked.count({j.id, i})) continue;
      const std::size_t k = std::size_t(i);
      const double to = within(j.freedom[i], v[k]);
      if (to == v[k]) continue;
      hold(j.id, i, v[k], to);
      v[k] = to;
    }
  }
  // A link may follow a joint that itself follows another, in any order in
  // the list: gone over until nothing changes, and no more often than there
  // are links (two links that drive each other need never agree). What is
  // driven is held to its limits as it is set, so that whatever follows IT
  // follows where it really is, whichever of the two links comes first.
  auto follow = [&]() {
    bool changed = false;
    for (const Link& l : a.links) {
      const Joint *from = nullptr, *to = nullptr;
      if (!counts(l, from, to)) continue;
      const double v = (l.reversed ? -l.ratio : l.ratio) * out.values[l.driver][std::size_t(l.driverFreedom)] + l.offset;
      double& now = out.values[l.driven][std::size_t(l.drivenFreedom)];
      if (to->locked) {
        // Asked to follow, and held where it is.
        if (now != v) hold(l.driven, l.drivenFreedom, v, now);
        continue;
      }
      const double got = within(to->freedom[l.drivenFreedom], v);
      if (got != v) hold(l.driven, l.drivenFreedom, v, got);
      if (now != got) {
        now = got;
        changed = true;
      }
    }
    return changed;
  };
  bool agreed = a.links.empty();
  for (std::size_t pass = 0; pass <= a.links.size() && !agreed; ++pass) agreed = !follow();
  if (!agreed) wrong("Links drive each other");

  // Where everything was put, in the world.
  std::map<PartId, gp_Trsf> given;
  for (const Part& p : a.parts) given[p.id] = a.worldPlacement(p.id);

  Placements& at = out.placements;
  std::vector<PartId> reachedInOrder;  // the world (0) and each part, as it is placed
  std::set<JointId> usedJoints;
  std::set<GroupId> usedGroups;
  auto reached = [&](PartId id) { return id == 0 || at.count(id) != 0; };
  auto place = [&](PartId id, const gp_Trsf& t) {
    at[id] = t;
    reachedInOrder.push_back(id);
  };

  // Everything that hangs on a part just placed (or on the world).
  auto outwardFrom = [&](PartId from) {
    for (const Joint& j : a.joints) {
      if (j.suppressed || (j.a != from && j.b != from) || usedJoints.count(j.id)) continue;
      usedJoints.insert(j.id);
      if (j.a == j.b || (j.a != 0 && !a.part(j.a)) || (j.b != 0 && !a.part(j.b))) {
        out.misfits.push_back(j.id);
        wrong("'" + j.name + "' has lost a part");
        continue;
      }
      const gp_Trsf asItStands = jointMovement(j, out.values[j.id]) * jointSetting(j);
      const gp_Trsf onA = j.frameA.placement(), onB = j.frameB.placement();
      const bool forward = j.a == from;
      const PartId other = forward ? j.b : j.a;
      const gp_Trsf there = forward ? whereOf(at, j.a) * onA * asItStands * onB.Inverted()
                                    : whereOf(at, j.b) * onB * asItStands.Inverted() * onA.Inverted();
      if (!finiteTrsf(there)) {
        // A value, an offset or a frame that is not a number: nothing is put
        // anywhere by it (and "not a number" compares as fitting anything).
        out.misfits.push_back(j.id);
        wrong("'" + j.name + "' has a value that is not a number");
        continue;
      }
      if (!reached(other)) {
        place(other, there);
        for (int i = 0; i < freedomCount(j.kind); ++i)
          if (!j.locked && !linked.count({j.id, i})) ++out.freedoms;
      } else if (!sameTrsf(whereOf(at, other), there, tol)) {
        // A loop, and this joint is the one that does not close it.
        out.misfits.push_back(j.id);
        wrong("'" + j.name + "' does not fit");
      }
    }
    for (const Group& g : a.groups) {
      if (usedGroups.count(g.id) || std::find(g.parts.begin(), g.parts.end(), from) == g.parts.end()) continue;
      usedGroups.insert(g.id);
      bool holds = true;
      for (PartId q : g.parts) {
        if (q == from || !a.part(q)) continue;
        // As far from this one, and turned to it, as it was given.
        const gp_Trsf there = whereOf(at, from) * given[from].Inverted() * given[q];
        if (!reached(q)) place(q, there);
        else if (!sameTrsf(whereOf(at, q), there, tol)) holds = false;
      }
      if (!holds) {
        out.misfitGroups.push_back(g.id);
        wrong("'" + g.name + "' does not hold");
      }
    }
  };

  std::size_t done = 0;
  reachedInOrder.push_back(0);
  for (const Part& p : a.parts)
    if (p.grounded) place(p.id, given[p.id]);
  for (;;) {
    while (done < reachedInOrder.size()) outwardFrom(reachedInOrder[done++]);
    // A part inside a part that has been placed, and that no joint has
    // reached, goes with the part it is inside.
    const Part* next = nullptr;
    for (const Part& p : a.parts)
      if (!reached(p.id) && p.parent != 0 && at.count(p.parent)) {
        next = &p;
        break;
      }
    if (next) {
      place(next->id, at[next->parent] * next->placement);
      continue;
    }
    // What is left hangs on nothing fixed. The outermost of it stays where
    // it was put and is free; what is joined to it is then placed from it.
    for (const Part& p : a.parts)
      if (!reached(p.id) && (p.parent == 0 || !a.part(p.parent))) {
        next = &p;
        break;
      }
    if (!next)
      for (const Part& p : a.parts)
        if (!reached(p.id)) {         // parts set inside each other, in a ring
          next = &p;
          break;
        }
    if (!next) break;
    place(next->id, given[next->id]);
    out.free.push_back(next->id);
    out.freedoms += 6;
  }

  out.ok = out.error.empty();
  return out;
}

Solved settle(Assembly& a, double tolerance) {
  Solved s = solve(a, tolerance);
  if (!s.ok) return s;                // nothing half done: the assembly is as it was
  for (Joint& j : a.joints) {
    const auto v = s.values.find(j.id);
    if (v == s.values.end()) continue;
    for (std::size_t i = 0; i < 3; ++i) j.freedom[i].value = v->second[i];
  }
  // A part's placement is seen from its parent, and the parent's has to be
  // the solved one: all worked out before any is written.
  std::map<PartId, gp_Trsf> fromParent;
  for (const Part& p : a.parts) {
    const auto me = s.placements.find(p.id);
    if (me == s.placements.end()) continue;
    fromParent[p.id] = whereOf(s.placements, p.parent).Inverted() * me->second;
  }
  for (Part& p : a.parts) {
    const auto it = fromParent.find(p.id);
    if (it != fromParent.end()) p.placement = it->second;
  }
  return s;
}

// ----------------------------------------------------------------- motion

std::vector<Step> drive(const Assembly& a, JointId joint, int freedom, double from, double to, int steps) {
  std::vector<Step> out;
  Assembly work = a;
  if (!work.setValue(joint, freedom, from)) return out;
  const int n = std::max(1, steps);
  for (int i = 0; i <= n; ++i) {
    Step step;
    step.at = from + (to - from) * i / n;
    work.setValue(joint, freedom, step.at);
    Solved s = solve(work);
    step.ok = s.ok;
    step.placements = std::move(s.placements);
    step.held = std::move(s.held);
    out.push_back(std::move(step));
  }
  return out;
}

std::vector<Step> play(const Assembly& a, const Study& study, int samples) {
  std::vector<Step> out;
  Assembly work = a;
  const int n = std::max(1, samples);
  const double length = study.length > 0 ? study.length : 1;
  for (int i = 0; i <= n; ++i) {
    Step step;
    step.at = length * i / n;
    // One joint may be driven over several stretches of the time line, one
    // after another. The stretch that counts at a time is the last to have
    // begun by then; before any has, the one that begins first. (Each taken
    // on its own, a stretch still to come would put the joint at its `from`
    // while an earlier one was half way through moving it.)
    std::map<std::pair<JointId, int>, const Driven*> counts;
    for (const Driven& d : study.driven) {
      const Driven*& now = counts[{d.joint, d.freedom}];
      if (!now) {
        now = &d;
        continue;
      }
      const bool begun = d.start <= step.at, nowBegun = now->start <= step.at;
      if (begun ? (!nowBegun || d.start >= now->start) : (!nowBegun && d.start < now->start)) now = &d;
    }
    for (const auto& entry : counts) {
      const Driven& d = *entry.second;
      double part = step.at >= d.end ? 1.0 : 0.0;
      if (d.end > d.start) part = std::clamp((step.at - d.start) / (d.end - d.start), 0.0, 1.0);
      work.setValue(d.joint, d.freedom, d.from + (d.to - d.from) * part);
    }
    Solved s = solve(work);
    step.ok = s.ok;
    step.placements = std::move(s.placements);
    step.held = std::move(s.held);
    out.push_back(std::move(step));
  }
  return out;
}

// ------------------------------------------------------ contact and clashes

namespace {

// A shape where its part stands. The shape is not copied: it is the same
// geometry seen from somewhere else.
TopoDS_Shape placed(const TopoDS_Shape& s, const gp_Trsf& t) { return s.Moved(TopLoc_Location(t)); }

// The box of a shape as it is, not of the triangles it was last drawn with
// (those lie inside a round face, and two parts that just overlap there
// would be passed over). Void for a shape with no size or no end.
Bnd_Box boxOf(const TopoDS_Shape& s) {
  Bnd_Box box;
  BRepBndLib::AddOptimal(s, box, Standard_False, Standard_False);
  if (!box.IsVoid() && box.IsOpen()) return Bnd_Box();
  return box;
}

gp_Pnt middleOf(const Bnd_Box& box) { return between(box.CornerMin(), box.CornerMax()); }

// A part as the pieces a distance is taken between: each of its solids by
// itself, and whatever is in no solid together as one more. Asked about a
// solid, the kernel also looks whether the other shape is inside it; asked
// about several solids held as one shape it does not, and a pin lying wholly
// inside a block would be given the distance to the block's skin, not 0.
std::vector<TopoDS_Shape> piecesOf(const TopoDS_Shape& s) {
  std::vector<TopoDS_Shape> out;
  for (TopExp_Explorer e(s, TopAbs_SOLID); e.More(); e.Next()) out.push_back(e.Current());
  BRep_Builder build;
  TopoDS_Compound loose;
  build.MakeCompound(loose);
  bool any = false;
  // Faces in no solid, edges in no face, corners on no edge.
  const TopAbs_ShapeEnum find[3] = {TopAbs_FACE, TopAbs_EDGE, TopAbs_VERTEX};
  const TopAbs_ShapeEnum avoid[3] = {TopAbs_SOLID, TopAbs_FACE, TopAbs_EDGE};
  for (int k = 0; k < 3; ++k)
    for (TopExp_Explorer e(s, find[k], avoid[k]); e.More(); e.Next()) {
      build.Add(loose, e.Current());
      any = true;
    }
  if (any) out.push_back(loose);
  return out;
}

// The least distance between two shapes where they are, piece by piece, and
// the two points it is between. False when the kernel cannot say for some
// pair of pieces: a least distance with a pair left out is not one.
bool gapBetween(const TopoDS_Shape& a, const TopoDS_Shape& b, double& distance, gp_Pnt* onA, gp_Pnt* onB) {
  const std::vector<TopoDS_Shape> as = piecesOf(a), bs = piecesOf(b);
  if (as.empty() || bs.empty()) return false;
  bool first = true;
  for (const TopoDS_Shape& pa : as)
    for (const TopoDS_Shape& pb : bs) {
      BRepExtrema_DistShapeShape gap;
      gap.LoadS1(pa);
      gap.LoadS2(pb);
      if (!gap.Perform(kernelProgress()) || gap.NbSolution() < 1) return false;
      if (!first && gap.Value() >= distance) continue;
      first = false;
      distance = gap.Value();
      if (onA) *onA = gap.PointOnShape1(1);
      if (onB) *onB = gap.PointOnShape2(1);
      if (distance <= 0) return true;   // nothing is nearer than touching
    }
  return true;
}

}  // namespace

std::vector<Overlap> overlaps(const Shapes& shapes, const Placements& at, std::string* why) {
  std::vector<Overlap> out;
  if (why) why->clear();
  auto say = [&](const char* what) {
    if (why && why->empty()) *why = what;
  };
  struct Standing {
    PartId       id = 0;
    TopoDS_Shape shape;
    Bnd_Box      box;
  };
  std::vector<Standing> all;
  for (const auto& entry : shapes) {
    if (entry.second.IsNull()) continue;
    try {
      Standing s;
      s.id = entry.first;
      s.shape = placed(entry.second, whereOf(at, entry.first));
      s.box = boxOf(s.shape);
      if (!s.box.IsVoid()) all.push_back(s);
    } catch (const Standard_Failure&) {
      say("A part could not be measured");
    }
  }
  for (std::size_t i = 0; i < all.size(); ++i)
    for (std::size_t j = i + 1; j < all.size(); ++j) {
      // Boxes first: most pairs in a design are nowhere near each other, and
      // the kernel takes its time over each pair it is asked about.
      if (all[i].box.IsOut(all[j].box)) continue;
      try {
        BRepAlgoAPI_Common both(all[i].shape, all[j].shape, kernelProgress());
        if (!both.IsDone() || both.HasErrors()) {
          say("Two parts could not be compared");
          continue;
        }
        const TopoDS_Shape shared = both.Shape();
        // Parts that only touch share a face or an edge, and no solid.
        if (shared.IsNull() || !TopExp_Explorer(shared, TopAbs_SOLID).More()) continue;
        if (!BRepCheck_Analyzer(shared).IsValid()) {
          say("Two parts could not be compared");
          continue;
        }
        GProp_GProps g;
        BRepGProp::VolumeProperties(shared, g);
        if (g.Mass() > 1e-9) out.push_back({all[i].id, all[j].id, g.Mass()});
      } catch (const Standard_Failure&) {
        say("Two parts could not be compared");
      }
    }
  return out;
}

std::string overlapText(std::size_t count) {
  if (count == 0) return "Nothing overlaps";
  if (count == 1) return "1 pair overlaps";
  return std::to_string(count) + " pairs overlap";
}

bool leastDistance(const Shapes& shapes, const Placements& at, PartId a, PartId b, double& distance, gp_Pnt* onA,
                   gp_Pnt* onB) {
  const auto sa = shapes.find(a), sb = shapes.find(b);
  if (sa == shapes.end() || sb == shapes.end() || sa->second.IsNull() || sb->second.IsNull()) return false;
  try {
    // (Into values of its own first: what was handed in stays untouched
    // when the answer is "cannot be worked out".)
    double least = 0;
    gp_Pnt pa, pb;
    if (!gapBetween(placed(sa->second, whereOf(at, a)), placed(sb->second, whereOf(at, b)), least, &pa, &pb))
      return false;
    distance = least;
    if (onA) *onA = pa;
    if (onB) *onB = pb;
    return true;
  } catch (const Standard_Failure&) {
    return false;
  }
}

Contact driveUntilContact(const Assembly& a, const Shapes& shapes, JointId joint, int freedom, double from,
                          double to, PartId partA, PartId partB, int steps, double tolerance) {
  Contact out;
  const auto sa = shapes.find(partA), sb = shapes.find(partB);
  if (sa == shapes.end() || sb == shapes.end() || sa->second.IsNull() || sb->second.IsNull()) {
    out.error = "No shape";
    return out;
  }
  Assembly work = a;
  if (const Joint* driven = work.joint(joint); driven && driven->locked) {
    out.error = "Joint is locked";
    return out;
  }
  if (!work.setValue(joint, freedom, from)) {
    out.error = "No such joint";
    return out;
  }
  const double tol = tolerance > 0 ? tolerance : 1e-4;
  try {
    // Each part's box once, where it was built; moved with the part at every
    // step. A moved box is no smaller than the part, so boxes further apart
    // than the tolerance say the parts are too -- without asking the kernel.
    const Bnd_Box boxA = boxOf(sa->second), boxB = boxOf(sb->second);
    if (boxA.IsVoid() || boxB.IsVoid()) {
      out.error = "No shape";
      return out;
    }
    bool failed = false;
    auto gapAt = [&](double value) {
      work.setValue(joint, freedom, value);
      const Solved s = solve(work);
      const gp_Trsf ta = whereOf(s.placements, partA), tb = whereOf(s.placements, partB);
      const double boxes = boxA.Transformed(ta).Distance(boxB.Transformed(tb));
      if (boxes > tol) return boxes;
      double least = 0;
      if (!gapBetween(placed(sa->second, ta), placed(sb->second, tb), least, nullptr, nullptr)) {
        failed = true;
        return 0.0;
      }
      return least;
    };

    double apart = from, touching = from, gap = gapAt(from);
    bool met = gap <= tol;
    const int n = std::max(1, steps);
    for (int i = 1; i <= n && !met && !failed; ++i) {
      const double value = from + (to - from) * i / n;
      gap = gapAt(value);
      if (gap <= tol) {
        touching = value;
        met = true;
      } else {
        apart = value;
      }
    }
    if (failed) {
      out.error = "Distance not found";
      return out;
    }
    if (!met) {
      out.error = "No contact";
      return out;
    }
    // Between the last value at which they were apart and the first at
    // which they were not, by halving.
    for (int k = 0; k < 60 && !failed; ++k) {
      if (std::fabs(touching - apart) <= 1e-12 * std::max(1.0, std::fabs(touching))) break;
      const double middle = 0.5 * (apart + touching);
      const double g = gapAt(middle);
      if (g <= tol) {
        touching = middle;
        gap = g;
      } else {
        apart = middle;
      }
    }
    if (failed) {
      out.error = "Distance not found";
      return out;
    }
    out.found = true;
    out.value = touching;
    out.gap = gap;
  } catch (const Standard_Failure&) {
    out = Contact();
    out.error = "Distance not found";
  }
  return out;
}

// ------------------------------------------------------------------ weight

Weights weigh(const Shapes& shapes, const Placements& at, const std::map<PartId, double>& density, double otherwise) {
  Weights out;
  Bnd_Box all;
  double byMass[3] = {0, 0, 0}, byVolume[3] = {0, 0, 0};
  for (const auto& entry : shapes) {
    Weight w;
    if (!entry.second.IsNull()) {
      try {
        const TopoDS_Shape s = placed(entry.second, whereOf(at, entry.first));
        const GProp_GProps g = measuredVolume(s);
        const Bnd_Box box = boxOf(s);
        if (g.Mass() > 0 && !box.IsVoid()) {
          const auto d = density.find(entry.first);
          w.ok = true;
          w.volume = g.Mass();
          w.mass = w.volume * (d == density.end() ? otherwise : d->second);
          w.centre = g.CentreOfMass();
          w.boxMin = box.CornerMin();
          w.boxMax = box.CornerMax();
          all.Add(box);
          const double c[3] = {w.centre.X(), w.centre.Y(), w.centre.Z()};
          for (int k = 0; k < 3; ++k) {
            byMass[k] += c[k] * w.mass;
            byVolume[k] += c[k] * w.volume;
          }
          out.whole.volume += w.volume;
          out.whole.mass += w.mass;
        }
      } catch (const Standard_Failure&) {
        w = Weight();
      }
    }
    out.parts[entry.first] = w;
  }
  if (out.whole.volume > 0 && !all.IsVoid()) {
    out.whole.ok = true;
    // By mass; and where nothing has any (a density of nothing), by volume,
    // so that there is still a middle to speak of.
    const bool heavy = out.whole.mass > 0;
    const double* sum = heavy ? byMass : byVolume;
    const double over = heavy ? out.whole.mass : out.whole.volume;
    out.whole.centre = gp_Pnt(sum[0] / over, sum[1] / over, sum[2] / over);
    out.whole.boxMin = all.CornerMin();
    out.whole.boxMax = all.CornerMax();
  }
  return out;
}

// ------------------------------------------------------------ pulled apart

Placements exploded(const Assembly& a, const Shapes& shapes, const Placements& at, double factor, const gp_Dir* along,
                    double spread) {
  Placements out;
  std::map<PartId, gp_Trsf> where;
  for (const Part& p : a.parts) {
    const auto it = at.find(p.id);
    where[p.id] = it != at.end() ? it->second : a.worldPlacement(p.id);
  }

  // How deep each part is inside others, so that what is inside can be
  // folded into what holds it, and what holds it moved before what is inside.
  std::map<PartId, int> depth;
  for (const Part& p : a.parts) {
    int d = 0;
    for (const Part* up = a.part(p.parent); up && d <= int(a.parts.size()); up = a.part(up->parent)) ++d;
    depth[p.id] = d;
  }
  std::vector<const Part*> outermostFirst;
  for (const Part& p : a.parts) outermostFirst.push_back(&p);
  std::stable_sort(outermostFirst.begin(), outermostFirst.end(),
                   [&](const Part* l, const Part* r) { return depth[l->id] < depth[r->id]; });

  // The box of each part with everything inside it, and of the whole.
  std::map<PartId, Bnd_Box> box;
  for (const Part& p : a.parts) {
    Bnd_Box own;
    const auto it = shapes.find(p.id);
    if (it != shapes.end() && !it->second.IsNull()) {
      try {
        own = boxOf(placed(it->second, where[p.id]));
      } catch (const Standard_Failure&) {
        own = Bnd_Box();
      }
    }
    box[p.id] = own;
  }
  Bnd_Box whole;
  for (auto it = outermostFirst.rbegin(); it != outermostFirst.rend(); ++it) {
    const Part& p = **it;
    if (box[p.id].IsVoid()) continue;
    if (p.parent != 0 && a.part(p.parent)) box[p.parent].Add(box[p.id]);
    else whole.Add(box[p.id]);
  }

  std::map<PartId, gp_Vec> shift;
  for (const Part* p : outermostFirst) {
    const bool inside = p->parent != 0 && a.part(p->parent);
    gp_Vec s = inside ? shift[p->parent] : gp_Vec();
    const Bnd_Box& around = inside ? box[p->parent] : whole;
    if (!box[p->id].IsVoid() && !around.IsVoid()) {
      gp_Vec outward(middleOf(around), middleOf(box[p->id]));
      if (along) outward = gp_Vec(*along) * outward.Dot(gp_Vec(*along));
      s += outward * (factor * spread);
    }
    s += p->pulled * factor;
    shift[p->id] = s;
    out[p->id] = movedBy(s) * where[p->id];
  }
  return out;
}

// ------------------------------------------------------------------ copies

namespace {

// A placement as it is for a part shown as its own mirror image in its XY
// plane, inside a part shown the same way: what was at z is at -z, and what
// pointed along z still does.
gp_Trsf mirroredInside(const gp_Trsf& t) {
  const gp_Pnt o = gp_Pnt(0, 0, 0).Transformed(t);
  const gp_Vec x = gp_Vec(1, 0, 0).Transformed(t), z = gp_Vec(0, 0, 1).Transformed(t);
  return standingAt(gp_Pnt(o.X(), o.Y(), -o.Z()), gp_Dir(-z.X(), -z.Y(), z.Z()), gp_Dir(x.X(), x.Y(), -x.Z()));
}

// One part copied, with everything inside it, to stand at `placement` in
// `parent`. The copy of a copy is a copy of the first original, so that a
// body and a copy number between them still say which solid is meant.
// `made`, when given, gets which new part stands for which old one.
PartId copyOne(Assembly& a, PartId source, PartId parent, const gp_Trsf& placement, bool mirror, int depth,
               std::map<PartId, PartId>* made = nullptr) {
  const Part* from = a.part(source);
  if (!from || depth > 64) return 0;  // (parts wrongly set inside each other end here)
  Part p = *from;
  const PartId origin = from->copyOf ? from->copyOf : from->id;
  int most = 0;
  for (const Part& q : a.parts)
    if (q.copyOf == origin) most = std::max(most, q.copyNumber);
  p.id = ++a.lastId;
  p.parent = parent;
  p.placement = placement;
  p.copyOf = origin;
  p.copyNumber = most + 1;
  p.pulled = gp_Vec();
  if (mirror) p.mirrored = !p.mirrored;
  p.name = from->name + " (" + std::to_string(p.copyNumber + 1) + ")";
  // What is inside it, noted before the list grows: the copies made below
  // are inside the copy, not the original.
  std::vector<std::pair<PartId, gp_Trsf>> inside;
  for (const Part& q : a.parts)
    if (q.parent == source) inside.emplace_back(q.id, q.placement);
  const PartId id = p.id;
  a.parts.push_back(p);
  if (made) (*made)[source] = id;
  for (const auto& in : inside)
    copyOne(a, in.first, id, mirror ? mirroredInside(in.second) : in.second, mirror, depth + 1, made);
  return id;
}

// The joints that lie wholly among the parts just copied, made again among
// the copies, and the links that lie wholly among those joints. A frame is in
// its part's own coordinates and names a face of the part's own body, and a
// copy has the same of both: the joint is right for it as it stands. Each
// copy is told from the original by `mark`, as the part it belongs to is.
void copyJoints(Assembly& a, const std::map<PartId, PartId>& made, const std::string& mark) {
  std::map<JointId, JointId> again;
  const std::size_t joints = a.joints.size();     // (the list grows as it is gone over)
  for (std::size_t i = 0; i < joints; ++i) {
    const auto onA = made.find(a.joints[i].a), onB = made.find(a.joints[i].b);
    if (onA == made.end() || onB == made.end()) continue;
    Joint j = a.joints[i];
    j.id = ++a.lastId;
    j.name += mark;
    j.a = onA->second;
    j.b = onB->second;
    again[a.joints[i].id] = j.id;
    a.joints.push_back(j);
  }
  const std::size_t links = a.links.size();
  for (std::size_t i = 0; i < links; ++i) {
    const auto driver = again.find(a.links[i].driver), driven = again.find(a.links[i].driven);
    if (driver == again.end() || driven == again.end()) continue;
    Link l = a.links[i];
    l.id = ++a.lastId;
    l.name += mark;
    l.driver = driver->second;
    l.driven = driven->second;
    a.links.push_back(l);
  }
}

// A part copied to stand at `placement` in `parent`, with the joints and
// links inside it.
PartId copyWithJoints(Assembly& a, PartId source, PartId parent, const gp_Trsf& placement) {
  std::map<PartId, PartId> made;
  const PartId id = copyOne(a, source, parent, placement, false, 0, &made);
  if (const Part* copy = a.part(id)) copyJoints(a, made, " (" + std::to_string(copy->copyNumber + 1) + ")");
  return id;
}

}  // namespace

std::vector<PartId> copyAlong(Assembly& a, PartId part, const gp_Vec& step, int count) {
  std::vector<PartId> out;
  const Part* source = a.part(part);
  if (!source || count < 2) return out;
  const PartId parent = source->parent;
  const gp_Trsf world = a.worldPlacement(part), fromWorld = a.worldPlacement(parent).Inverted();
  for (int i = 1; i < count; ++i) {
    const PartId id = copyWithJoints(a, part, parent, fromWorld * movedBy(step * double(i)) * world);
    if (id) out.push_back(id);
  }
  return out;
}

std::vector<PartId> copyAround(Assembly& a, PartId part, const gp_Ax1& axis, int count, double span) {
  std::vector<PartId> out;
  const Part* source = a.part(part);
  if (!source || count < 2) return out;
  const PartId parent = source->parent;
  const gp_Trsf world = a.worldPlacement(part), fromWorld = a.worldPlacement(parent).Inverted();
  // A whole turn is shared out among all of them -- the last must not land
  // on the first; less than a turn runs from the first to the far end.
  const bool wholeTurn = std::fabs(span) >= kTwoPi - 1e-9;
  const double each = span / (wholeTurn ? count : count - 1);
  for (int i = 1; i < count; ++i) {
    gp_Trsf turn;
    turn.SetRotation(axis, each * i);
    const PartId id = copyWithJoints(a, part, parent, fromWorld * turn * world);
    if (id) out.push_back(id);
  }
  return out;
}

PartId copyMirrored(Assembly& a, PartId part, const gp_Pln& plane) {
  const Part* source = a.part(part);
  if (!source) return 0;
  const PartId parent = source->parent;
  const gp_Trsf world = a.worldPlacement(part), fromWorld = a.worldPlacement(parent).Inverted();
  try {
    // A mirror image is not a placement: no turning and moving makes a left
    // hand of a right one. So the copy is marked as shown mirrored in its own
    // XY plane, and stands where that mirror and the one asked for together
    // put it -- two mirrors, which between them are a turn and a move. Its
    // origin and its X go over the plane; its Z goes over and is turned back.
    const gp_Pnt on = plane.Location();
    const gp_Vec n(plane.Axis().Direction());
    auto over = [&](const gp_Vec& v) { return v - n * (2 * v.Dot(n)); };
    const gp_Pnt o = gp_Pnt(0, 0, 0).Transformed(world);
    const gp_Pnt oOver = o.Translated(n * (-2 * gp_Vec(on, o).Dot(n)));
    const gp_Vec xOver = over(gp_Vec(1, 0, 0).Transformed(world));
    const gp_Vec zOver = over(gp_Vec(0, 0, 1).Transformed(world)) * -1.0;
    return copyOne(a, part, parent, fromWorld * standingAt(oOver, gp_Dir(zOver), gp_Dir(xOver)), true, 0);
  } catch (const Standard_Failure&) {
    return 0;
  }
}

// -------------------------------------------------------------------- text

namespace {

void put(std::string& s, double v) {
  s += ' ';
  s += numberText(v);
}

void putWhole(std::string& s, long long v) {
  s += ' ';
  s += std::to_string(v);
}

// A name, in quotes, on one line whatever is in it.
void putText(std::string& s, const std::string& text) {
  s += " \"";
  for (char c : text) {
    if (c == '\\') s += "\\\\";
    else if (c == '"') s += "\\\"";
    else if (c == '\n') s += "\\n";
    else if (c == '\r') s += "\\r";
    else if (c == '\t') s += "\\t";
    else s += c;
  }
  s += '"';
}

// A placement as a move and a turn (a quaternion): seven numbers that can
// only ever read back as a turn and a move, which twelve of a matrix, each
// rounded on its own, need not.
void putPlacement(std::string& s, const gp_Trsf& t) {
  const gp_XYZ& v = t.TranslationPart();
  const gp_Quaternion q = t.GetRotation();
  put(s, v.X()); put(s, v.Y()); put(s, v.Z());
  put(s, q.X()); put(s, q.Y()); put(s, q.Z()); put(s, q.W());
}

void putFrame(std::string& s, const Frame& f) {
  put(s, f.origin.X()); put(s, f.origin.Y()); put(s, f.origin.Z());
  put(s, f.z.X()); put(s, f.z.Y()); put(s, f.z.Z());
  put(s, f.x.X()); put(s, f.x.Y()); put(s, f.x.Z());
  putWhole(s, int(f.from));
  putWhole(s, f.keyed ? 1 : 0);
  putText(s, f.keyed ? encodeKeys({f.key}) : std::string());
}

// One line of the text, read from the left.
struct Reader {
  const std::string& line;
  std::size_t at = 0;
  bool ok = true;

  explicit Reader(const std::string& l) : line(l) {}

  void blanks() {
    while (at < line.size() && (line[at] == ' ' || line[at] == '\t' || line[at] == '\r')) ++at;
  }
  bool atEnd() {
    blanks();
    return at >= line.size();
  }
  std::string word() {
    blanks();
    const std::size_t from = at;
    while (at < line.size() && line[at] != ' ' && line[at] != '\t' && line[at] != '\r') ++at;
    if (at == from) ok = false;
    return line.substr(from, at - from);
  }
  double number() {
    blanks();
    double v = 0;
    const std::size_t n = readNumber(line, at, v);
    if (n == 0) ok = false;
    at += n;
    return v;
  }
  long long whole() {
    blanks();
    long long v = 0;
    const char* b = line.data() + at;
    const char* e = line.data() + line.size();
    const auto r = std::from_chars(b, e, v);
    if (r.ec != std::errc()) {
      ok = false;
      return 0;
    }
    at += std::size_t(r.ptr - b);
    return v;
  }
  // A whole number that has to lie in [0, most].
  std::uint32_t upTo(long long most) {
    const long long v = whole();
    if (v < 0 || v > most) {
      ok = false;
      return 0;
    }
    return std::uint32_t(v);
  }
  std::uint32_t id() { return upTo(0xFFFFFFFFLL); }
  bool flag() { return upTo(1) != 0; }
  std::string text() {
    blanks();
    std::string out;
    if (at >= line.size() || line[at] != '"') {
      ok = false;
      return out;
    }
    ++at;
    while (at < line.size() && line[at] != '"') {
      char c = line[at++];
      if (c == '\\' && at < line.size()) {
        const char n = line[at++];
        c = n == 'n' ? '\n' : n == 'r' ? '\r' : n == 't' ? '\t' : n;
      }
      out += c;
    }
    if (at >= line.size()) ok = false;      // no closing quote
    else ++at;
    return out;
  }
  gp_Trsf placement() {
    const double tx = number(), ty = number(), tz = number();
    const double qx = number(), qy = number(), qz = number(), qw = number();
    gp_Trsf t;
    if (!ok) return t;
    const double norm = std::sqrt(qx * qx + qy * qy + qz * qz + qw * qw);
    if (!(norm > 1e-9) || !std::isfinite(norm)) {
      ok = false;
      return t;
    }
    t.SetTransformation(gp_Quaternion(qx / norm, qy / norm, qz / norm, qw / norm), gp_Vec(tx, ty, tz));
    return t;
  }
  Frame frame() {
    Frame f;
    const double ox = number(), oy = number(), oz = number();
    const double zx = number(), zy = number(), zz = number();
    const double xx = number(), xy = number(), xz = number();
    const std::uint32_t from = upTo(int(Frame::From::SphereCentre));
    const bool keyed = flag();
    const std::string key = text();
    if (!ok) return f;
    if (std::hypot(zx, zy, zz) < 1e-9 || std::hypot(xx, xy, xz) < 1e-9) {
      ok = false;
      return f;
    }
    f.origin = gp_Pnt(ox, oy, oz);
    f.z = gp_Dir(zx, zy, zz);
    f.x = gp_Dir(xx, xy, xz);
    f.from = Frame::From(from);
    if (keyed) {
      const std::vector<ElementKey> keys = decodeKeys(key);
      if (keys.size() == 1) {
        f.keyed = true;
        f.key = keys.front();
      }
    }
    return f;
  }
};

}  // namespace

std::string save(const Assembly& a) {
  std::string s = "facecad-parts 1\n";
  s += "last";
  putWhole(s, a.lastId);
  s += '\n';
  for (const Part& p : a.parts) {
    s += "part";
    putWhole(s, p.id); putWhole(s, p.parent);
    putWhole(s, p.grounded ? 1 : 0); putWhole(s, p.visible ? 1 : 0); putWhole(s, p.mirrored ? 1 : 0);
    putWhole(s, p.colour); putWhole(s, p.copyOf); putWhole(s, p.copyNumber);
    putPlacement(s, p.placement);
    put(s, p.pulled.X()); put(s, p.pulled.Y()); put(s, p.pulled.Z());
    putWhole(s, static_cast<long long>(p.bodies.size()));
    for (FeatureId b : p.bodies) putWhole(s, b);
    putText(s, p.name);
    putText(s, p.number);
    putText(s, p.description);
    s += '\n';
  }
  for (const Joint& j : a.joints) {
    s += "joint";
    putWhole(s, j.id); putWhole(s, int(j.kind)); putWhole(s, j.a); putWhole(s, j.b);
    putWhole(s, int(j.axis)); putWhole(s, int(j.slot)); putWhole(s, j.flip ? 1 : 0);
    put(s, j.offset.X()); put(s, j.offset.Y()); put(s, j.offset.Z()); put(s, j.angle);
    for (const Freedom& f : j.freedom) {
      put(s, f.value);
      putWhole(s, f.hasMin ? 1 : 0); put(s, f.min);
      putWhole(s, f.hasMax ? 1 : 0); put(s, f.max);
      putWhole(s, f.hasRest ? 1 : 0); put(s, f.rest);
    }
    putFrame(s, j.frameA);
    putFrame(s, j.frameB);
    putText(s, j.name);
    putWhole(s, j.locked ? 1 : 0); putWhole(s, j.suppressed ? 1 : 0);
    for (const Freedom& f : j.freedom) put(s, f.home);
    s += '\n';
  }
  for (const Link& l : a.links) {
    s += "link";
    putWhole(s, l.id); putWhole(s, l.driver); putWhole(s, l.driverFreedom);
    putWhole(s, l.driven); putWhole(s, l.drivenFreedom);
    put(s, l.ratio); put(s, l.offset); putWhole(s, l.reversed ? 1 : 0);
    putText(s, l.name);
    s += '\n';
  }
  for (const Group& g : a.groups) {
    s += "group";
    putWhole(s, g.id);
    putWhole(s, static_cast<long long>(g.parts.size()));
    for (PartId p : g.parts) putWhole(s, p);
    putText(s, g.name);
    s += '\n';
  }
  for (const Study& st : a.studies) {
    s += "study";
    putWhole(s, st.id); put(s, st.length);
    putWhole(s, static_cast<long long>(st.driven.size()));
    for (const Driven& d : st.driven) {
      putWhole(s, d.joint); putWhole(s, d.freedom);
      put(s, d.from); put(s, d.to); put(s, d.start); put(s, d.end);
    }
    putText(s, st.name);
    s += '\n';
  }
  s += "end\n";
  return s;
}

bool load(const std::string& text, Assembly& out, std::string* why) {
  Assembly a;
  std::size_t lineNo = 0;
  auto fail = [&](const char* what) {
    if (why) *why = std::string(what) + ", line " + std::to_string(lineNo);
    return false;
  };
  bool headed = false, ended = false;
  std::uint32_t highest = 0;
  auto seen = [&](std::uint32_t id) {
    highest = std::max(highest, id);
    return id;
  };
  try {
    for (std::size_t pos = 0; pos < text.size() && !ended;) {
      std::size_t end = text.find('\n', pos);
      if (end == std::string::npos) end = text.size();
      const std::string line = text.substr(pos, end - pos);
      pos = end + 1;
      ++lineNo;
      Reader r(line);
      if (r.atEnd()) continue;
      const std::string what = r.word();
      if (!headed) {
        if (what != "facecad-parts") return fail("Not a parts file");
        const long long version = r.whole();
        if (!r.ok) return fail("Not a parts file");
        if (version != 1) return fail("From a newer version");
        headed = true;
        continue;
      }
      if (what == "last") {
        a.lastId = r.id();
      } else if (what == "part") {
        Part p;
        p.id = seen(r.id());
        p.parent = r.id();
        p.grounded = r.flag();
        p.visible = r.flag();
        p.mirrored = r.flag();
        p.colour = r.id();
        p.copyOf = r.id();
        p.copyNumber = int(r.upTo(0x7FFFFFFF));
        p.placement = r.placement();
        const double px = r.number(), py = r.number(), pz = r.number();
        p.pulled = gp_Vec(px, py, pz);
        const std::uint32_t bodies = r.id();
        for (std::uint32_t i = 0; i < bodies && r.ok; ++i) p.bodies.push_back(r.id());
        p.name = r.text();
        // (What follows a name was added after the first files were written:
        // a line that stops at the name is a whole line.)
        if (r.ok && !r.atEnd()) {
          p.number = r.text();
          p.description = r.text();
        }
        if (r.ok && p.id != 0) a.parts.push_back(p);
        else r.ok = false;
      } else if (what == "joint") {
        Joint j;
        j.id = seen(r.id());
        j.kind = JointKind(r.upTo(int(JointKind::Ball)));
        j.a = r.id();
        j.b = r.id();
        j.axis = Axis(r.upTo(int(Axis::Z)));
        j.slot = Axis(r.upTo(int(Axis::Z)));
        j.flip = r.flag();
        const double ox = r.number(), oy = r.number(), oz = r.number();
        j.offset = gp_Vec(ox, oy, oz);
        j.angle = r.number();
        for (Freedom& f : j.freedom) {
          f.value = r.number();
          f.hasMin = r.flag();
          f.min = r.number();
          f.hasMax = r.flag();
          f.max = r.number();
          f.hasRest = r.flag();
          f.rest = r.number();
        }
        j.frameA = r.frame();
        j.frameB = r.frame();
        j.name = r.text();
        if (r.ok && !r.atEnd()) {
          j.locked = r.flag();
          j.suppressed = r.flag();
          for (Freedom& f : j.freedom) f.home = r.number();
        }
        if (r.ok && j.id != 0) a.joints.push_back(j);
        else r.ok = false;
      } else if (what == "link") {
        Link l;
        l.id = seen(r.id());
        l.driver = r.id();
        l.driverFreedom = int(r.upTo(2));
        l.driven = r.id();
        l.drivenFreedom = int(r.upTo(2));
        l.ratio = r.number();
        l.offset = r.number();
        l.reversed = r.flag();
        l.name = r.text();
        if (r.ok) a.links.push_back(l);
      } else if (what == "group") {
        Group g;
        g.id = seen(r.id());
        const std::uint32_t members = r.id();
        for (std::uint32_t i = 0; i < members && r.ok; ++i) g.parts.push_back(r.id());
        g.name = r.text();
        if (r.ok) a.groups.push_back(g);
      } else if (what == "study") {
        Study st;
        st.id = seen(r.id());
        st.length = r.number();
        const std::uint32_t driven = r.id();
        for (std::uint32_t i = 0; i < driven && r.ok; ++i) {
          Driven d;
          d.joint = r.id();
          d.freedom = int(r.upTo(2));
          d.from = r.number();
          d.to = r.number();
          d.start = r.number();
          d.end = r.number();
          st.driven.push_back(d);
        }
        st.name = r.text();
        if (r.ok) a.studies.push_back(st);
      } else if (what == "end") {
        ended = true;
      }
      // (A line that begins with a word not known here is one a later
      // version added, and is passed over.)
      if (!r.ok) return fail("Unreadable");
    }
  } catch (const Standard_Failure&) {
    return fail("Unreadable");
  }
  if (!headed) return fail("Not a parts file");
  // The last line says the text is all there: half an assembly read without
  // a word would be parts missing with nothing to say they ever were.
  if (!ended) return fail("Cut short");
  // No id is ever given twice, whatever the file says was the last.
  a.lastId = std::max(a.lastId, highest);
  out = std::move(a);
  return true;
}

}  // namespace fc::parts
