// Parts put together.
//
// A design is bodies in one space, and nothing in it says "these bodies are
// one part, and it turns about that pin". This does: the parts, the joints
// between them, and what follows from the joints -- where everything stands,
// how it moves, what runs into what, what it weighs.
//
// It is plain data and functions over it. It does not know the Document: a
// part names its bodies by their ids, and whoever owns the bodies applies the
// placement worked out here to them. Shapes, where a function needs them
// (clashes, weight, the exploded view), are handed in per part, each in the
// part's own coordinates -- as built, before any placement.
//
// Placements are rigid: a turn and a move, never a scale and never a mirror
// image. A mirrored copy is therefore a part marked `mirrored`, whose bodies
// are to be shown as their own mirror image, standing at a placement that is
// still a turn and a move.
#pragma once

#include "Identity.hpp"

#include <TopoDS_Shape.hxx>
#include <gp_Ax1.hxx>
#include <gp_Dir.hxx>
#include <gp_Pln.hxx>
#include <gp_Pnt.hxx>
#include <gp_Trsf.hxx>
#include <gp_Vec.hxx>

#include <array>
#include <cstdint>
#include <map>
#include <string>
#include <vector>

namespace fc::parts {

using PartId  = std::uint32_t;      // 0 is the world: what stands still
using JointId = std::uint32_t;
using LinkId  = std::uint32_t;
using GroupId = std::uint32_t;
using StudyId = std::uint32_t;

// ------------------------------------------------------------------ a part

struct Part {
  PartId      id = 0;
  std::string name;
  PartId      parent = 0;             // the part it is inside; 0 for none
  std::vector<FeatureId> bodies;      // the bodies it holds, by their ids
  gp_Trsf     placement;              // where it stands, seen from its parent
  bool        grounded = false;       // fixed in place: nothing moves it
  bool        visible = true;
  std::uint32_t colour = 0xB4B8BC;    // 0xRRGGBB
  // A copy shares the bodies of the part it copies: the same ids, told apart
  // by which copy this is (1, 2, ...). 0 for a part that is not a copy.
  PartId      copyOf = 0;
  int         copyNumber = 0;
  // Its bodies are to be taken as their mirror image in the part's own XY
  // plane (z becomes -z) before the placement is applied.
  bool        mirrored = false;
  // Moved by hand in the exploded view, on top of what the view works out.
  gp_Vec      pulled;
  // For a parts list: what it is ordered or drawn under, and a line about it.
  // Neither is used here.
  std::string number;
  std::string description;
};

// ----------------------------------------------------- a place to join by

// A point with a Z and an X, in the part's own coordinates. Joints bring one
// of these on one part onto one on another.
struct Frame {
  // What of the geometry it is, so that it can be found again when the
  // model has been rebuilt.
  enum class From : std::uint8_t {
    Given,            // typed in, or worked out; follows nothing
    FaceMiddle,       // a flat face: its middle, Z out of the face
    CircleCentre,     // a round edge: its centre, Z along its axis
    CylinderMiddle,   // a round face: half way along its axis,
    CylinderStart,    //   or at the end the axis comes from,
    CylinderEnd,      //   or at the end it goes to
    EdgeMiddle,       // a straight edge: half way along, Z along it,
    EdgeStart,        //   or at the end it comes from,
    EdgeEnd,          //   or at the end it goes to
    Vertex,           // a corner; Z and X are the part's own
    SphereCentre,     // a ball's centre; Z and X are the part's own
  };
  gp_Pnt origin;
  gp_Dir z = gp_Dir(0, 0, 1);
  gp_Dir x = gp_Dir(1, 0, 0);
  From   from = From::Given;
  bool   keyed = false;               // `key` names the face, edge or corner it came from
  ElementKey key;

  gp_Dir  y() const;
  // What takes coordinates in the frame to coordinates in the part.
  gp_Trsf placement() const;
};

// The frame that stands where `placement` puts the origin and the axes.
Frame frameOf(const gp_Trsf& placement);
// A few plain words for what a frame is taken from ("Face middle").
const char* frameLabel(Frame::From from);

// Every frame a face, an edge or a corner offers: the middle of a flat face
// with its outward normal; the centre of a round edge (a whole circle or an
// arc) with the circle's axis; the middle and both ends of a cylinder's axis;
// the middle and both ends of a straight edge; a corner; the centre of a
// ball. Nothing for anything else. `sub` is in the part's own coordinates.
//
// An axis has two ways it could point and the kernel's choice between them
// is not to be relied on from one rebuild to the next, so an axis is always
// given pointing the way its largest component is positive; "start" and
// "end" are then the ends it comes from and goes to.
std::vector<Frame> framesOf(const TopoDS_Shape& sub);
// The one of those nearest to where `sub` was clicked. False when it offers
// none.
bool frameAt(const TopoDS_Shape& sub, const gp_Pnt& clicked, Frame& out);

// The same, for a face, edge or corner of a body: each frame also remembers
// the name of what it came from.
std::vector<Frame> framesOf(const Body& body, const TopoDS_Shape& sub);
bool frameAt(const Body& body, const TopoDS_Shape& sub, const gp_Pnt& clicked, Frame& out);

// A remembered frame found again on the body as it is now. False -- and the
// frame left as it was -- when what it came from is gone, is no longer one
// thing, or no longer offers a frame of that kind. An axis is taken pointing
// the way it pointed before, whichever way the rule above would now turn it.
bool followFrame(const Body& body, Frame& frame);

// ----------------------------------------------------------------- joints

enum class JointKind : std::uint8_t {
  Rigid,        // nothing moves
  Revolute,     // turns about one axis
  Slider,       // slides along one axis
  Cylindrical,  // turns about and slides along one axis
  PinSlot,      // turns about one axis, slides along another
  Planar,       // slides in a plane and turns about its normal
  Ball,         // turns any way
};
enum class Axis : std::uint8_t { X, Y, Z };

// One way a joint can move, and how far.
struct Freedom {
  double value = 0;                   // radians for a turn, a length for a slide
  bool   hasMin = false;  double min = 0;
  bool   hasMax = false;  double max = 0;
  bool   hasRest = false; double rest = 0;    // where it comes back to
  double home = 0;                    // where it was when made, or was last said to belong
};

// Frame B (on part b) is brought onto frame A (on part a) and set against
// it: set off by `offset`, turned by `angle` about Z, turned over if `flip`.
// Then part b, as set, is moved as the kind allows:
//
//   Revolute     freedom 0: the turn about `axis`
//   Slider       freedom 0: the slide along `axis`
//   Cylindrical  freedom 0: the turn about `axis`; 1: the slide along it
//   PinSlot      freedom 0: the turn about `axis`; 1: the slide along `slot`
//   Planar       freedoms 0, 1: slides along the two axes after `axis`
//                (X: Y and Z; Y: Z and X; Z: X and Y); 2: the turn about `axis`
//   Ball         freedom 0: pitch, about Y; 1: yaw, about Z; 2: roll, about X
//                -- yaw first, then pitch, then roll, as for an aeroplane
//
// The movement is in frame A's own axes: a hinge turns the same way about
// A's Z whether or not part b has been turned over. What is set goes round
// with part b as it moves. So part b stands at
//
//   part a's placement x frame A x movement x setting x frame B undone
//
// With nothing set, the two frames coincide: Z on Z. Two faces joined by
// their middles then lie INSIDE each other, each frame's Z being out of its
// own face; `flip` (half a turn about X) is what lays them face to face.
//
// A locked joint stays at the values it has: nothing moves it -- not
// setValue, not a link, not a study -- and it leaves nothing free. It still
// places its part. A suppressed joint is as good as not there: it places
// nothing, closes no loop, and no link runs to or from it.
struct Joint {
  JointId     id = 0;
  std::string name;
  JointKind   kind = JointKind::Rigid;
  PartId      a = 0;                  // 0: the world
  PartId      b = 0;
  Frame       frameA, frameB;
  Axis        axis = Axis::Z;
  Axis        slot = Axis::X;         // PinSlot only
  gp_Vec      offset;
  double      angle = 0;
  bool        flip = false;
  Freedom     freedom[3];
  bool        locked = false;
  bool        suppressed = false;
};

int         freedomCount(JointKind kind);
bool        freedomTurns(JointKind kind, int freedom);     // an angle, not a length
const char* freedomLabel(JointKind kind, int freedom);     // "Turn", "Slide", ...
const char* jointLabel(JointKind kind);                    // "Hinge", "Slide", ...

// Frame A to frame B: how the joint is set (offset, angle, flip), how it has
// moved at these values, and the two together as the joint now stands
// (movement x setting).
gp_Trsf jointSetting(const Joint& j);
gp_Trsf jointMovement(const Joint& j, const std::array<double, 3>& values);
gp_Trsf jointBetween(const Joint& j);

// One joint following another: driven = ratio x driver + offset, the other
// way round when `reversed`. Between two turns that is a pair of gears;
// from a turn to a slide it is a screw (see addScrew for its ratio).
struct Link {
  LinkId      id = 0;
  std::string name;
  JointId     driver = 0;  int driverFreedom = 0;
  JointId     driven = 0;  int drivenFreedom = 0;
  double      ratio = 1;
  double      offset = 0;
  bool        reversed = false;
};

// Several parts locked as one: they keep the places they have to each other.
struct Group {
  GroupId     id = 0;
  std::string name;
  std::vector<PartId> parts;
};

// One joint driven from one value to another over part of a time line.
struct Driven {
  JointId joint = 0;
  int     freedom = 0;
  double  from = 0, to = 0;
  double  start = 0, end = 1;         // when, on the study's time line
};
struct Study {
  StudyId     id = 0;
  std::string name;
  double      length = 1;             // of the time line
  std::vector<Driven> driven;
};

// ------------------------------------------------------------ all of them

struct Assembly {
  std::vector<Part>  parts;
  std::vector<Joint> joints;
  std::vector<Link>  links;
  std::vector<Group> groups;
  std::vector<Study> studies;
  std::uint32_t      lastId = 0;      // ids are never given twice, whatever is deleted

  Part*        part(PartId id);
  const Part*  part(PartId id) const;
  Joint*       joint(JointId id);
  const Joint* joint(JointId id) const;
  std::vector<PartId> children(PartId id) const;

  // Each returns the new id. A name left empty is made up ("Part 3").
  PartId  addPart(const std::string& name = {}, const std::vector<FeatureId>& bodies = {},
                  PartId parent = 0, const gp_Trsf& placement = gp_Trsf());
  // 0 when a part does not exist, or a and b are the same.
  JointId addJoint(JointKind kind, PartId a, const Frame& onA, PartId b, const Frame& onB,
                   const std::string& name = {});
  // A joint between two parts where they already stand: `at` is one frame,
  // given in the coordinates of part `atOf` (0: the world, otherwise a or b),
  // and the frame on each part is worked out from it so that nothing moves.
  // The frame on `atOf` keeps what it remembers of the geometry.
  JointId addJointAsBuilt(JointKind kind, PartId a, PartId b, const Frame& at, PartId atOf = 0,
                          const std::string& name = {});
  // Gears: `driven` turns `ratio` times for each turn of `driver`.
  LinkId  addGear(JointId driver, JointId driven, double ratio, bool reversed = false,
                  const std::string& name = {});
  // A screw: `sliding` moves `perTurn` for each whole turn of `turning`. The
  // two may be one joint that both turns and slides. 0 when `turning` has no
  // turn or `sliding` no slide.
  LinkId  addScrew(JointId turning, JointId sliding, double perTurn, bool reversed = false,
                   const std::string& name = {});
  LinkId  addLink(Link link);
  GroupId addGroup(const std::vector<PartId>& parts, const std::string& name = {});
  StudyId addStudy(Study study);

  // A part goes with the parts inside it, its joints, and its place in any
  // group; a joint with the links and study entries that mention it.
  bool removePart(PartId id);
  bool removeJoint(JointId id);

  // Where a part stands in the world: its own placement after its parents'.
  gp_Trsf worldPlacement(PartId id) const;
  void    setWorldPlacement(PartId id, const gp_Trsf& world);
  // A part put inside another (0: inside none), left standing where it
  // stands. False when either does not exist, or the part would end up
  // inside itself.
  bool    setParent(PartId id, PartId parent);

  // False when there is no such joint or freedom, the joint is locked, or
  // the value is not a number.
  bool setValue(JointId id, int freedom, double value);
  // Every freedom that has a rest value, put there (locked joints stay).
  void toRest();
  // A joint's home: where it stands now is made its home, or it is sent back
  // to the home it has. False when there is no such joint; and a locked
  // joint is not sent anywhere.
  bool setHome(JointId id);
  bool toHome(JointId id);
};

// ---------------------------------------------------------------- solving

using Placements = std::map<PartId, gp_Trsf>;      // in the world

// A value that was asked for and could not be had.
struct Held {
  JointId joint = 0;
  int     freedom = 0;
  double  asked = 0, held = 0;
};

struct Solved {
  bool        ok = false;             // every loop closes
  std::string error;                  // the first thing wrong, in a few words
  Placements  placements;             // every part
  std::vector<PartId>  free;          // parts no joint reaches: left where they were
  std::vector<JointId> misfits;       // joints that close a loop and do not fit
  std::vector<GroupId> misfitGroups;  // groups whose parts the joints pull apart
  std::vector<Held>    held;          // values stopped at a limit
  std::map<JointId, std::array<double, 3>> values;   // the values used, after links and limits
  int         freedoms = 0;           // ways the whole can still move
};

// Works outward from what is fixed -- the world and every grounded part --
// along the joints and groups: a part's placement is its neighbour's, then
// frame A, then the joint as it stands, then frame B undone. A part reached
// a second time (a loop) is checked against where it already is: within
// `tolerance` (a length; as an angle, radians) it is fine, otherwise that
// joint is named. A part inside another that no joint reaches goes with the
// part it is inside. A part nothing reaches keeps its placement and is
// listed as free, and joints from it are still followed.
//
// Links are applied first, then limits; a value a limit stops is in `held`,
// and so is one a link asks of a locked joint and does not get. What follows
// a joint a limit has stopped follows it where it stopped. Links that drive
// each other and do not agree are an error ("Links drive each other"), and
// so is a joint whose values, offset or frames are not numbers: it is listed
// in `misfits` and places nothing.
//
// `freedoms` counts what the joints that place parts leave free, less one
// for each value a link sets and all of a locked joint's, plus six for each
// free part. A loop is checked as it stands, not solved for: the joint that
// closes it adds nothing to the count and takes nothing away.
Solved solve(const Assembly& a, double tolerance = 1e-6);
// The same, and when it is ok the assembly is left as solved: the values as
// used, and each part's placement as worked out.
Solved settle(Assembly& a, double tolerance = 1e-6);

// ----------------------------------------------------------------- motion

struct Step {
  double     at = 0;                  // the value driven to, or the time
  bool       ok = false;
  Placements placements;
  std::vector<Held> held;
};

// One joint driven from `from` to `to` in `steps` equal steps: steps + 1
// entries, every part's placement at each. The assembly is not changed.
std::vector<Step> drive(const Assembly& a, JointId joint, int freedom, double from, double to, int steps);
// A study played: `samples` + 1 entries from the start of its time line to
// the end. Before its own start a driven joint is at `from`, after its end
// at `to`. A joint driven over several stretches goes by the last of them
// to have begun; before any has, by the one that begins first.
std::vector<Step> play(const Assembly& a, const Study& study, int samples);

// ------------------------------------------------------ contact and clashes

using Shapes = std::map<PartId, TopoDS_Shape>;     // each in its part's own coordinates

struct Overlap {
  PartId a = 0, b = 0;
  double volume = 0;
};
// Which pairs of parts run into each other where they stand, and by how
// much. Only pairs whose boxes meet are tried. A pair that only touches is
// not an overlap. `why` gets a few words when a pair could not be worked
// out; that pair is then left out.
std::vector<Overlap> overlaps(const Shapes& shapes, const Placements& at, std::string* why = nullptr);
// "3 pairs overlap", "Nothing overlaps".
std::string overlapText(std::size_t count);

// The least distance between two parts where they stand (0 when they touch
// or run into each other), and the two points it is between. False when it
// cannot be worked out.
bool leastDistance(const Shapes& shapes, const Placements& at, PartId a, PartId b, double& distance,
                   gp_Pnt* onA = nullptr, gp_Pnt* onB = nullptr);

struct Contact {
  bool        found = false;
  double      value = 0;              // the joint's value at which they first touch
  double      gap = 0;                // what is left between them there
  std::string error;
};
// Drives a joint from `from` towards `to` and stops where parts a and b
// first come within `tolerance` of each other: stepped in `steps`, then
// closed in on by halving. Not found when they never do.
Contact driveUntilContact(const Assembly& a, const Shapes& shapes, JointId joint, int freedom,
                          double from, double to, PartId partA, PartId partB, int steps = 40,
                          double tolerance = 1e-4);

// ------------------------------------------------------------------ weight

struct Weight {
  bool   ok = false;                  // there was a shape, and it has a volume
  double volume = 0;
  double mass = 0;                    // volume x density, in whatever units the density is in
  gp_Pnt centre;                      // of mass
  gp_Pnt boxMin, boxMax;
};
struct Weights {
  Weight whole;
  std::map<PartId, Weight> parts;
};
// Each part where it stands, and all of them together. A part not in
// `density` has the density `otherwise`.
Weights weigh(const Shapes& shapes, const Placements& at, const std::map<PartId, double>& density = {},
              double otherwise = 1.0);

// ------------------------------------------------------------ pulled apart

// Placements for an exploded view. Each part moves out from the middle of
// the whole, along the line from that middle to its own -- or, with `along`,
// only along that direction -- by `factor` x `spread` times how far from the
// middle it already is: at factor 0 nothing has moved. Parts inside a part
// move with it, and out from ITS middle as well, level by level. What a part
// has been pulled by hand is added, scaled by the factor too.
Placements exploded(const Assembly& a, const Shapes& shapes, const Placements& at, double factor,
                    const gp_Dir* along = nullptr, double spread = 1.0);

// ------------------------------------------------------------------ copies

// Each copy is a new part (with copies of the parts inside it) holding the
// same bodies under the next copy number. The ids of the new parts are
// returned, the copies only -- not the parts inside them.
//
// A joint between two of the parts that are copied -- the part and what is
// inside it -- is copied with them, at the values it has, and so is a link
// between two such joints: a copy of a hinged pair is a hinged pair, which
// moves on its own. A joint from one of them to anything else is not: the
// copy is free there until it is joined. A mirror image takes no joints at
// all (its turns would run the other way round).
//
// `count` is how many there are to be in all, the original among them.
std::vector<PartId> copyAlong(Assembly& a, PartId part, const gp_Vec& step, int count);
// Round an axis, spread over `span` radians: a whole turn is shared out
// evenly, anything less runs from the original to the end of the span.
std::vector<PartId> copyAround(Assembly& a, PartId part, const gp_Ax1& axis, int count, double span);
// The mirror image in a plane: one new part, marked `mirrored`. 0 if the
// part does not exist.
PartId copyMirrored(Assembly& a, PartId part, const gp_Pln& plane);

// -------------------------------------------------------------------- text

// The whole assembly as text, one thing to a line, and back. The text is the
// same on every machine. `why`, when loading fails, says where.
std::string save(const Assembly& a);
bool        load(const std::string& text, Assembly& out, std::string* why = nullptr);

}  // namespace fc::parts
