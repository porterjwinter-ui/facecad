// Standard fasteners: the common metric screws, nuts, washers and pins as
// solids, built from the dimensions their standards give.
//
// Each stands on the Z axis. A screw with a head has the bearing face of the
// head -- the face that comes down on the work -- at Z = 0, the head above
// and the shank running towards -Z, as long as asked. What has no head to
// bear on is laid out the way it is measured:
//
//   a countersunk screw   the flat top at Z = 0 (flush with the work), the
//                         length taken from there, head included
//   a set screw, a rod,   one end at Z = 0, the rest towards -Z
//   a pin
//   a nut, a washer       standing on Z = 0 and rising to +Z
//
// The hexagon is modelled, with its chamfer; so are the socket and the
// chamfered ends. A thread is plain: a cylinder at the nominal diameter (a
// nut's hole likewise), with its pitch and length reported beside the solid
// rather than cut into it -- a cut thread on every screw of a design is
// thousands of faces that say nothing a drawing needs.
#pragma once

#include "Identity.hpp"

#include <TopoDS_Shape.hxx>

#include <cstdint>
#include <string>
#include <vector>

namespace fc::parts {

enum class FastenerKind : std::uint8_t {
  HexBolt,       // ISO 4014: hexagon head, threaded part of the way
  HexScrew,      // ISO 4017: hexagon head, threaded all the way
  SocketCap,     // ISO 4762
  ButtonHead,    // ISO 7380
  Countersunk,   // ISO 10642
  SetScrew,      // ISO 4026: socket set screw, flat point
  HexNut,        // ISO 4032
  ThinNut,       // ISO 4035
  Washer,        // ISO 7089
  LargeWasher,   // ISO 7093
  Rod,           // threaded rod, DIN 976
  Pin,           // ISO 2338: parallel pin
};

struct FastenerSpec {
  FastenerKind kind = FastenerKind::SocketCap;
  double size = 6;             // the M number: 2, 2.5, 3 ... 24 (a pin's diameter)
  double length = 20;          // not used by nuts and washers
  bool   notePitch = false;    // say the thread's pitch in the name
};

struct Fastener {
  TopoDS_Shape shape;          // one solid, or null
  std::string  name;           // "M6 x 20 socket cap screw"
  std::string  error;          // a few words, when there is no shape
  double       pitch = 0;      // of its thread (coarse); 0 for what has none
  double       threaded = 0;   // how much of its length is thread
  bool ok() const { return !shape.IsNull(); }
};

// The solid. No shape, and why, when the standard has no such size ("No such
// size") or the length cannot be made ("Too short").
Fastener makeFastener(const FastenerSpec& spec);

// The same as a body for the design, every face named. The names go by what
// each face is -- an end, a flat of the hexagon, the round side, a chamfer --
// and its turn among those of its sort from the top down, so a face keeps
// its name when the fastener is built again, and when it is made longer.
Body fastenerBody(FeatureId id, const FastenerSpec& spec, std::string* why = nullptr);

// "M6 x 20 socket cap screw", "M8 nut", "6 x 24 pin"; with notePitch,
// "M6 x 20 socket cap screw, pitch 1". Empty for a size that does not exist.
std::string fastenerName(const FastenerSpec& spec);
const char* fastenerKindName(FastenerKind kind);      // "socket cap screw"
const char* fastenerStandard(FastenerKind kind);      // "ISO 4762"

// What exists: the kinds; the sizes a kind comes in (not every standard
// covers M2 to M24); whether a kind has a length, and the usual ones.
std::vector<FastenerKind> fastenerKinds();
std::vector<double>       fastenerSizes(FastenerKind kind);
bool                      fastenerExists(FastenerKind kind, double size);
bool                      fastenerHasLength(FastenerKind kind);
// Preferred lengths (ISO 888) over the range a kind is usually stocked in at
// that size. The range is by rule of thumb, not the table of each standard.
std::vector<double>       usualLengths(FastenerKind kind, double size);

// The standard's dimensions for one kind at one size; whatever does not
// apply is 0.
struct FastenerSize {
  double diameter = 0;         // of the thread, nominal; of a pin
  double pitch = 0;            // coarse thread
  double headDiameter = 0;     // a round head
  double headHeight = 0;       // a head; a nut's height; a washer's thickness
  double acrossFlats = 0;      // a hexagon head or nut
  double socket = 0;           // the hexagon socket, across its flats
  double socketDepth = 0;
  double inner = 0, outer = 0; // a washer
};
bool fastenerSize(FastenerKind kind, double size, FastenerSize& out);

// For a hole that takes a screw of a size.
struct HoleSizes {
  double close = 0, normal = 0, loose = 0;   // clearance hole, ISO 273 fine / medium / coarse
  double tapDrill = 0;                       // for a tapped hole, ISO 2306
  double counterbore = 0;                    // for a socket cap screw's head, DIN 974-1
  double counterboreDepth = 0;               //   deep enough to sink the head
  double countersink = 0;                    // for a countersunk screw, DIN 74 F; 0 if there is none
  double countersinkAngle = 0;               //   the whole angle, radians (90 degrees)
};
bool holeFor(double size, HoleSizes& out);

}  // namespace fc::parts
