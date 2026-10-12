#include "Fasteners.hpp"

#include "Watch.hpp"

#include <BRepAdaptor_Surface.hxx>
#include <BRepAlgoAPI_Common.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepGProp.hxx>
#include <BRepLib.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <BRepPrimAPI_MakeRevol.hxx>
#include <GC_MakeArcOfCircle.hxx>
#include <GProp_GProps.hxx>
#include <Geom_Curve.hxx>
#include <Geom_TrimmedCurve.hxx>
#include <Standard_Failure.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Solid.hxx>
#include <gp_Ax1.hxx>
#include <gp_Cylinder.hxx>
#include <gp_Pln.hxx>
#include <gp_Pnt.hxx>
#include <gp_Vec.hxx>

#include <algorithm>
#include <charconv>
#include <cmath>
#include <system_error>

namespace fc::parts {
namespace {

// The dimensions, in millimetres, one row to a size. Each column is from the
// standard named over it; a 0 is a size that standard does not have.
//
//   pitch                 ISO 261, coarse series
//   hexS, hexK            ISO 4014 / ISO 4017: across flats, head height
//                         (ISO 4032 and ISO 4035 nuts have the same flats)
//   capDk, capS, capT     ISO 4762: head diameter, socket across flats,
//                         socket depth; the head is as high as the thread
//                         is wide
//   btnDk, btnK, btnS,    ISO 7380-1: head diameter and height, socket and
//   btnT                  its depth
//   cskDk, cskS, cskT     ISO 10642: head diameter (the sharp-edged one the
//                         standard calls theoretical), socket and its
//                         depth; the head is a 90 degree cone, so its height
//                         follows
//   setS, setT, setDp     ISO 4026: socket, its depth (the short screws'),
//                         diameter of the flat point
//   nutM, thinM           ISO 4032, ISO 4035: height
//   washD1, washD2, washH ISO 7089: hole, outside, thickness
//   bigD2, bigH           ISO 7093-1: outside, thickness (the hole is ISO
//                         7089's)
//   pinC                  ISO 2338: length of the lead-in at each end
//   close, normal, loose  ISO 273: clearance hole, fine / medium / coarse
//   tap                   ISO 2306: tapping drill
//   bore                  DIN 974-1, series 1: counterbore for ISO 4762
//   sink                  DIN 74 form F: countersink for ISO 10642
struct Row {
  double d, pitch;
  double hexS, hexK;
  double capDk, capS, capT;
  double btnDk, btnK, btnS, btnT;
  double cskDk, cskS, cskT;
  double setS, setT, setDp;
  double nutM, thinM;
  double washD1, washD2, washH;
  double bigD2, bigH;
  double pinC;
  double close, normal, loose, tap, bore, sink;
};

const Row kRows[] = {
  //  d   pitch  hexS  hexK  capDk capS capT  btnDk btnK  btnS btnT   cskDk  cskS cskT  setS setT setDp  nutM  thinM washD1 D2  H     bigD2 bigH pinC   close normal loose tap   bore sink
  {2,    0.4,   4,    1.4,  3.8,  1.5, 1.0,  0,    0,    0,   0,     0,     0,   0,    0.9, 0.8, 1.0,   1.6,  1.2,  2.2,   5,  0.3,  0,    0,   0.35,  2.2,  2.4,   2.6,  1.6,  4.4, 0},
  {2.5,  0.45,  5,    1.7,  4.5,  2,   1.1,  0,    0,    0,   0,     0,     0,   0,    1.3, 1.2, 1.5,   2.0,  1.6,  2.7,   6,  0.5,  0,    0,   0.4,   2.7,  2.9,   3.1,  2.05, 5.5, 0},
  {3,    0.5,   5.5,  2,    5.5,  2.5, 1.3,  5.7,  1.65, 2,   1.04,  6.72,  2,   1.1,  1.5, 1.2, 2.0,   2.4,  1.8,  3.2,   7,  0.5,  9,    0.8, 0.5,   3.2,  3.4,   3.6,  2.5,  6.5, 6.94},
  {4,    0.7,   7,    2.8,  7,    3,   2,    7.6,  2.2,  2.5, 1.3,   8.96,  2.5, 1.5,  2,   1.5, 2.5,   3.2,  2.2,  4.3,   9,  0.8,  12,   1,   0.63,  4.3,  4.5,   4.8,  3.3,  8,   9.18},
  {5,    0.8,   8,    3.5,  8.5,  4,   2.5,  9.5,  2.75, 3,   1.56,  11.2,  3,   1.9,  2.5, 2,   3.5,   4.7,  2.7,  5.3,   10, 1,    15,   1,   0.8,   5.3,  5.5,   5.8,  4.2,  10,  11.47},
  {6,    1,     10,   4,    10,   5,   3,    10.5, 3.3,  4,   2.08,  13.44, 4,   2.2,  3,   2,   4,     5.2,  3.2,  6.4,   12, 1.6,  18,   1.6, 1.2,   6.4,  6.6,   7,    5,    11,  13.71},
  {8,    1.25,  13,   5.3,  13,   6,   4,    14,   4.4,  5,   2.6,   17.92, 5,   3,    4,   3,   5.5,   6.8,  4,    8.4,   16, 1.6,  24,   2,   1.6,   8.4,  9,     10,   6.8,  15,  18.25},
  {10,   1.5,   16,   6.4,  16,   8,   5,    17.5, 5.5,  6,   3.12,  22.4,  6,   3.6,  5,   4,   7,     8.4,  5,    10.5,  20, 2,    30,   2.5, 2,     10.5, 11,    12,   8.5,  18,  22.73},
  {12,   1.75,  18,   7.5,  18,   10,  6,    21,   6.6,  8,   4.16,  26.88, 8,   4.3,  6,   4.8, 8.5,   10.8, 6,    13,    24, 2.5,  37,   3,   2.5,   13,   13.5,  14.5, 10.2, 20,  27.21},
  {16,   2,     24,   10,   24,   14,  8,    28,   8.8,  10,  5.2,   33.6,  10,  4.8,  8,   6.4, 12,    14.8, 8,    17,    30, 3,    50,   3,   3,     17,   17.5,  18.5, 14,   26,  33.99},
  {20,   2.5,   30,   12.5, 30,   17,  10,   0,    0,    0,   0,     40.32, 12,  5.6,  10,  8,   15,    18,   10,   21,    37, 3,    60,   4,   3.5,   21,   22,    24,   17.5, 33,  40.71},
  {24,   3,     36,   15,   36,   19,  12,   0,    0,    0,   0,     0,     0,   0,    12,  10,  18,    21.5, 12,   25,    44, 4,    72,   5,   0,     25,   26,    28,   21,   40,  0},
};

const double kRoot3 = 1.7320508075688772;

const Row* rowOf(double size) {
  for (const Row& r : kRows)
    if (std::fabs(r.d - size) < 1e-6) return &r;
  return nullptr;
}

bool has(FastenerKind kind, const Row& r) {
  switch (kind) {
    case FastenerKind::ButtonHead:  return r.btnDk > 0;
    case FastenerKind::Countersunk: return r.cskDk > 0;
    case FastenerKind::LargeWasher: return r.bigD2 > 0;
    case FastenerKind::Pin:         return r.pinC > 0;
    case FastenerKind::HexBolt:
    case FastenerKind::HexScrew:
    case FastenerKind::SocketCap:
    case FastenerKind::SetScrew:
    case FastenerKind::HexNut:
    case FastenerKind::ThinNut:
    case FastenerKind::Washer:
    case FastenerKind::Rod:         return true;
  }
  return false;
}

// A number as a person writes it: 20, 2.5 -- never 2e+01.
std::string plain(double v) {
  char buf[64];
  const auto r = std::to_chars(buf, buf + sizeof buf, v, std::chars_format::fixed);
  return r.ec == std::errc() ? std::string(buf, r.ptr) : std::string("0");
}

// How deep a 60 degree thread is cut on the screw, for each unit of pitch:
// the chamfer at the end of a thread goes in as far as that.
const double kThreadDepth = 0.61343;

// --- building ---------------------------------------------------------------

// The one solid in what an operation has made, the right way out. Null when
// there is none or more than one: a fastener is one piece.
TopoDS_Shape oneSolid(const TopoDS_Shape& made) {
  if (made.IsNull()) return TopoDS_Shape();
  TopoDS_Solid found;
  int count = 0;
  for (TopExp_Explorer e(made, TopAbs_SOLID); e.More(); e.Next()) {
    found = TopoDS::Solid(e.Current());
    ++count;
  }
  if (count != 1) return TopoDS_Shape();
  // (A profile turned about the axis comes out with its material inside or
  // outside according to which way round the profile was drawn.)
  if (!BRepLib::OrientClosedSolid(found)) return TopoDS_Shape();
  return found;
}

// A point of an outline in the plane through the axis: r out from it, z
// along it. `round` joins it to the point before by an arc through `via`
// rather than a straight line.
struct At {
  double r, z;
  bool   round;
  double viaR, viaZ;
  At(double r_, double z_) : r(r_), z(z_), round(false), viaR(0), viaZ(0) {}
  At(double r_, double z_, double viaR_, double viaZ_) : r(r_), z(z_), round(true), viaR(viaR_), viaZ(viaZ_) {}
};

// A closed outline turned once round the Z axis. A stretch of it that lies
// on the axis makes no face: the solid is closed there by turning alone.
TopoDS_Shape turnedSolid(const std::vector<At>& outline) {
  BRepBuilderAPI_MakeWire wire;
  const std::size_t n = outline.size();
  for (std::size_t i = 0; i < n; ++i) {
    const At& a = outline[i];
    const At& b = outline[(i + 1) % n];
    const gp_Pnt pa(a.r, 0, a.z), pb(b.r, 0, b.z);
    if (pa.Distance(pb) < 1e-9) continue;
    if (b.round) {
      GC_MakeArcOfCircle arc(pa, gp_Pnt(b.viaR, 0, b.viaZ), pb);
      if (!arc.IsDone()) return TopoDS_Shape();
      const Handle(Geom_Curve) curve = arc.Value();
      wire.Add(BRepBuilderAPI_MakeEdge(curve).Edge());
    } else {
      wire.Add(BRepBuilderAPI_MakeEdge(pa, pb).Edge());
    }
  }
  if (!wire.IsDone()) return TopoDS_Shape();
  BRepBuilderAPI_MakeFace flat(wire.Wire(), Standard_True);
  if (!flat.IsDone()) return TopoDS_Shape();
  BRepPrimAPI_MakeRevol turn(flat.Face(), gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)));
  turn.Build(kernelProgress());
  if (!turn.IsDone()) return TopoDS_Shape();
  return oneSolid(turn.Shape());
}

// A hexagon, `acrossFlats` wide, from z0 up to z1. Two of its flats face
// along X, so it measures its width along X and its corners along Y. (Its
// corners are kept off the X axis on purpose: that is where every turned
// face has its seam, and a corner running down a seam is the one place the
// booleans are unsure of themselves.)
TopoDS_Shape hexPrism(double acrossFlats, double z0, double z1) {
  const double corner = acrossFlats / kRoot3;
  BRepBuilderAPI_MakePolygon hex;
  for (int i = 0; i < 6; ++i) {
    const double a = M_PI / 6 + i * M_PI / 3;
    hex.Add(gp_Pnt(corner * std::cos(a), corner * std::sin(a), z0));
  }
  hex.Close();
  if (!hex.IsDone()) return TopoDS_Shape();
  BRepBuilderAPI_MakeFace flat(hex.Wire(), Standard_True);
  if (!flat.IsDone()) return TopoDS_Shape();
  BRepPrimAPI_MakePrism prism(flat.Face(), gp_Vec(0, 0, z1 - z0));
  prism.Build(kernelProgress());
  if (!prism.IsDone()) return TopoDS_Shape();
  return oneSolid(prism.Shape());
}

// What two solids share, and one with the other taken out of it.
TopoDS_Shape shared(const TopoDS_Shape& a, const TopoDS_Shape& b) {
  if (a.IsNull() || b.IsNull()) return TopoDS_Shape();
  BRepAlgoAPI_Common op(a, b, kernelProgress());
  if (!op.IsDone() || op.HasErrors()) return TopoDS_Shape();
  return oneSolid(op.Shape());
}

TopoDS_Shape without(const TopoDS_Shape& a, const TopoDS_Shape& b) {
  if (a.IsNull() || b.IsNull()) return TopoDS_Shape();
  BRepAlgoAPI_Cut op(a, b, kernelProgress());
  if (!op.IsDone() || op.HasErrors()) return TopoDS_Shape();
  return oneSolid(op.Shape());
}

// The outline of a hexagon's chamfer: how far out the turned blank goes
// (past the corners, so that its side is cut away entirely and only the
// chamfer is left of it), where the chamfer meets the end face, and how far
// it has dropped by the time it is out at the blank's side. 30 degrees, as
// the standards draw it.
struct HexBlank {
  double outside, top, drop;
  explicit HexBlank(double acrossFlats)
      : outside(1.05 * acrossFlats / kRoot3), top(0.47 * acrossFlats), drop((outside - top) / kRoot3) {}
};

double threadedLength(FastenerKind kind, const Row& r, double length) {
  switch (kind) {
    case FastenerKind::HexBolt:
      // ISO 4014: twice the diameter and a little, more of it on long bolts.
      return std::min(length, 2 * r.d + (length <= 125 ? 6 : length <= 200 ? 12 : 25));
    case FastenerKind::SocketCap:
    case FastenerKind::ButtonHead:
    case FastenerKind::Countersunk:
      return std::min(length, 2 * r.d + 12);
    case FastenerKind::HexScrew:
    case FastenerKind::SetScrew:
    case FastenerKind::Rod:
      return length;
    case FastenerKind::HexNut:
      return r.nutM;
    case FastenerKind::ThinNut:
      return r.thinM;
    case FastenerKind::Washer:
    case FastenerKind::LargeWasher:
    case FastenerKind::Pin:
      return 0;
  }
  return 0;
}

}  // namespace

// ------------------------------------------------------------- what exists

const char* fastenerKindName(FastenerKind kind) {
  switch (kind) {
    case FastenerKind::HexBolt:     return "hex bolt";
    case FastenerKind::HexScrew:    return "hex screw";
    case FastenerKind::SocketCap:   return "socket cap screw";
    case FastenerKind::ButtonHead:  return "button head screw";
    case FastenerKind::Countersunk: return "countersunk screw";
    case FastenerKind::SetScrew:    return "set screw";
    case FastenerKind::HexNut:      return "nut";
    case FastenerKind::ThinNut:     return "thin nut";
    case FastenerKind::Washer:      return "washer";
    case FastenerKind::LargeWasher: return "large washer";
    case FastenerKind::Rod:         return "threaded rod";
    case FastenerKind::Pin:         return "pin";
  }
  return "";
}

const char* fastenerStandard(FastenerKind kind) {
  switch (kind) {
    case FastenerKind::HexBolt:     return "ISO 4014";
    case FastenerKind::HexScrew:    return "ISO 4017";
    case FastenerKind::SocketCap:   return "ISO 4762";
    case FastenerKind::ButtonHead:  return "ISO 7380";
    case FastenerKind::Countersunk: return "ISO 10642";
    case FastenerKind::SetScrew:    return "ISO 4026";
    case FastenerKind::HexNut:      return "ISO 4032";
    case FastenerKind::ThinNut:     return "ISO 4035";
    case FastenerKind::Washer:      return "ISO 7089";
    case FastenerKind::LargeWasher: return "ISO 7093";
    case FastenerKind::Rod:         return "DIN 976";
    case FastenerKind::Pin:         return "ISO 2338";
  }
  return "";
}

std::vector<FastenerKind> fastenerKinds() {
  return {FastenerKind::HexBolt,  FastenerKind::HexScrew,    FastenerKind::SocketCap, FastenerKind::ButtonHead,
          FastenerKind::Countersunk, FastenerKind::SetScrew, FastenerKind::HexNut,    FastenerKind::ThinNut,
          FastenerKind::Washer,   FastenerKind::LargeWasher, FastenerKind::Rod,       FastenerKind::Pin};
}

std::vector<double> fastenerSizes(FastenerKind kind) {
  std::vector<double> out;
  for (const Row& r : kRows)
    if (has(kind, r)) out.push_back(r.d);
  return out;
}

bool fastenerExists(FastenerKind kind, double size) {
  const Row* r = rowOf(size);
  return r && has(kind, *r);
}

bool fastenerHasLength(FastenerKind kind) {
  return kind != FastenerKind::HexNut && kind != FastenerKind::ThinNut && kind != FastenerKind::Washer &&
         kind != FastenerKind::LargeWasher;
}

std::vector<double> usualLengths(FastenerKind kind, double size) {
  std::vector<double> out;
  const Row* r = rowOf(size);
  if (!r || !has(kind, *r) || !fastenerHasLength(kind)) return out;
  // Rod is sold by the metre and cut.
  if (kind == FastenerKind::Rod) return {1000, 2000, 3000};
  // How many diameters long the shortest and the longest usually stocked
  // are: near enough to each standard's own table to choose from, and every
  // one of them long enough to be made.
  double shortest = 2, longest = 10;
  switch (kind) {
    case FastenerKind::HexBolt:     shortest = 5;   longest = 10; break;
    case FastenerKind::HexScrew:    shortest = 2;   longest = 10; break;
    case FastenerKind::SocketCap:   shortest = 1.5; longest = 10; break;
    case FastenerKind::ButtonHead:  shortest = 1.5; longest = 8;  break;
    case FastenerKind::Countersunk: shortest = 2.5; longest = 10; break;
    case FastenerKind::SetScrew:    shortest = 1;   longest = 5;  break;
    case FastenerKind::Pin:         shortest = 2;   longest = 10; break;
    case FastenerKind::HexNut:
    case FastenerKind::ThinNut:
    case FastenerKind::Washer:
    case FastenerKind::LargeWasher:
    case FastenerKind::Rod:         break;
  }
  // ISO 888.
  static const double preferred[] = {2,  2.5, 3,  4,  5,  6,   8,   10,  12,  16,  20,  25,  30,
                                     35, 40,  45, 50, 55, 60,  65,  70,  80,  90,  100, 110, 120,
                                     130, 140, 150, 160, 180, 200, 220, 240, 260, 280, 300};
  for (double l : preferred)
    if (l >= shortest * r->d - 1e-9 && l <= longest * r->d + 1e-9) out.push_back(l);
  return out;
}

bool fastenerSize(FastenerKind kind, double size, FastenerSize& out) {
  out = FastenerSize();
  const Row* r = rowOf(size);
  if (!r || !has(kind, *r)) return false;
  out.diameter = r->d;
  out.pitch = r->pitch;
  switch (kind) {
    case FastenerKind::HexBolt:
    case FastenerKind::HexScrew:
      out.acrossFlats = r->hexS;
      out.headHeight = r->hexK;
      break;
    case FastenerKind::SocketCap:
      out.headDiameter = r->capDk;
      out.headHeight = r->d;
      out.socket = r->capS;
      out.socketDepth = r->capT;
      break;
    case FastenerKind::ButtonHead:
      out.headDiameter = r->btnDk;
      out.headHeight = r->btnK;
      out.socket = r->btnS;
      out.socketDepth = r->btnT;
      break;
    case FastenerKind::Countersunk:
      out.headDiameter = r->cskDk;
      out.headHeight = 0.5 * (r->cskDk - r->d);
      out.socket = r->cskS;
      out.socketDepth = r->cskT;
      break;
    case FastenerKind::SetScrew:
      out.socket = r->setS;
      out.socketDepth = r->setT;
      break;
    case FastenerKind::HexNut:
      out.acrossFlats = r->hexS;
      out.headHeight = r->nutM;
      break;
    case FastenerKind::ThinNut:
      out.acrossFlats = r->hexS;
      out.headHeight = r->thinM;
      break;
    case FastenerKind::Washer:
      out.pitch = 0;
      out.inner = r->washD1;
      out.outer = r->washD2;
      out.headHeight = r->washH;
      break;
    case FastenerKind::LargeWasher:
      out.pitch = 0;
      out.inner = r->washD1;
      out.outer = r->bigD2;
      out.headHeight = r->bigH;
      break;
    case FastenerKind::Rod:
      break;
    case FastenerKind::Pin:
      out.pitch = 0;
      break;
  }
  return true;
}

std::string fastenerName(const FastenerSpec& spec) {
  const Row* r = rowOf(spec.size);
  if (!r || !has(spec.kind, *r)) return {};
  // A pin is not a thread, and is not called M anything.
  std::string name = (spec.kind == FastenerKind::Pin ? "" : "M") + plain(r->d);
  if (fastenerHasLength(spec.kind)) name += " x " + plain(spec.length);
  name += std::string(" ") + fastenerKindName(spec.kind);
  const bool threaded = spec.kind != FastenerKind::Pin && spec.kind != FastenerKind::Washer &&
                        spec.kind != FastenerKind::LargeWasher;
  if (spec.notePitch && threaded) name += ", pitch " + plain(r->pitch);
  return name;
}

bool holeFor(double size, HoleSizes& out) {
  out = HoleSizes();
  const Row* r = rowOf(size);
  if (!r) return false;
  out.close = r->close;
  out.normal = r->normal;
  out.loose = r->loose;
  out.tapDrill = r->tap;
  out.counterbore = r->bore;
  // The head's height and a little over, so that it ends up below the
  // surface and not level with it (DIN 974-1's allowance).
  out.counterboreDepth = r->d + (r->d <= 6 ? 0.4 : r->d <= 20 ? 0.6 : 0.8);
  out.countersink = r->sink;
  out.countersinkAngle = r->sink > 0 ? M_PI / 2 : 0;
  return true;
}

// -------------------------------------------------------------- the solids

Fastener makeFastener(const FastenerSpec& spec) {
  Fastener out;
  const Row* row = rowOf(spec.size);
  if (!row || !has(spec.kind, *row)) {
    out.error = "No such size";
    return out;
  }
  const double L = spec.length;
  if (fastenerHasLength(spec.kind) && !(std::isfinite(L) && L > 0)) {
    out.error = "Needs a length";
    return out;
  }
  const double d = row->d, r = 0.5 * d;
  // The chamfer at the end of a thread: down to the bottom of the thread.
  const double c = kThreadDepth * row->pitch;
  bool tooShort = false;
  try {
    TopoDS_Shape shape;
    switch (spec.kind) {
      case FastenerKind::HexBolt:
      case FastenerKind::HexScrew: {
        if (L <= 2 * c) { tooShort = true; break; }
        // Head and shank turned as one blank, the head left round and wider
        // than the hexagon; the hexagon then cuts its six flats, and where
        // the blank's chamfer runs out past them, the curved ends the
        // corners of a real bolt head have. The shank is narrower than the
        // hexagon everywhere and passes through it untouched.
        const HexBlank hex(row->hexS);
        const double k = row->hexK;
        const TopoDS_Shape blank = turnedSolid({{0, -L}, {r - c, -L}, {r, -L + c}, {r, 0}, {hex.outside, 0},
                                                {hex.outside, k - hex.drop}, {hex.top, k}, {0, k}});
        shape = shared(blank, hexPrism(row->hexS, -L - 1, k + 1));
        break;
      }
      case FastenerKind::SocketCap: {
        if (L <= 2 * c) { tooShort = true; break; }
        const double rk = 0.5 * row->capDk, k = d, edge = 0.08 * row->capDk;
        const TopoDS_Shape blank = turnedSolid({{0, -L}, {r - c, -L}, {r, -L + c}, {r, 0}, {rk, 0},
                                                {rk, k - edge}, {rk - edge, k}, {0, k}});
        // (The socket's cutter stands proud of the head, so that its end is
        // not a face lying in the head's own top.)
        shape = without(blank, hexPrism(row->capS, k - row->capT, k + 1));
        break;
      }
      case FastenerKind::ButtonHead: {
        if (L <= 2 * c) { tooShort = true; break; }
        // A low dome: a short upright edge, then one arc -- its centre on
        // the axis -- up to a flat just wider than the socket.
        const double rk = 0.5 * row->btnDk, k = row->btnK, edge = 0.15 * k, land = 1.15 * row->btnS / kRoot3;
        const double zc = (land * land + k * k - rk * rk - edge * edge) / (2 * (k - edge));
        const double radius = std::hypot(land, k - zc);
        const double half = 0.5 * (std::atan2(edge - zc, rk) + std::atan2(k - zc, land));
        const TopoDS_Shape blank = turnedSolid({{0, -L}, {r - c, -L}, {r, -L + c}, {r, 0}, {rk, 0}, {rk, edge},
                                                At(land, k, radius * std::cos(half), zc + radius * std::sin(half)),
                                                {0, k}});
        shape = without(blank, hexPrism(row->btnS, k - row->btnT, k + 1));
        break;
      }
      case FastenerKind::Countersunk: {
        // The head is a cone of 90 degrees: as high as it is wider than the
        // shank, each side. Its top is at Z = 0 and the length runs from there.
        const double rk = 0.5 * row->cskDk, k = rk - r;
        if (L <= k + 2 * c) { tooShort = true; break; }
        const TopoDS_Shape blank = turnedSolid({{0, -L}, {r - c, -L}, {r, -L + c}, {r, -k}, {rk, 0}, {0, 0}});
        shape = without(blank, hexPrism(row->cskS, -row->cskT, 1));
        break;
      }
      case FastenerKind::SetScrew: {
        // Chamfered at 45 degrees down to its flat point; the socket in the
        // other end, no deeper than leaves the screw a bottom.
        const double point = r - 0.5 * row->setDp;
        if (L <= point + c + 0.1 * d) { tooShort = true; break; }
        const TopoDS_Shape blank = turnedSolid({{0, -L}, {0.5 * row->setDp, -L}, {r, -L + point}, {r, -c},
                                                {r - c, 0}, {0, 0}});
        shape = without(blank, hexPrism(row->setS, -std::min(row->setT, 0.6 * L), 1));
        break;
      }
      case FastenerKind::HexNut:
      case FastenerKind::ThinNut: {
        // A ring with both faces chamfered and the hole's edges broken,
        // cut to a hexagon. The hole is the nominal diameter: a plain
        // thread, like the screw that goes in it.
        const HexBlank hex(row->hexS);
        const double m = spec.kind == FastenerKind::HexNut ? row->nutM : row->thinM, lead = 0.05 * d;
        const TopoDS_Shape blank = turnedSolid({{r + lead, 0}, {hex.top, 0}, {hex.outside, hex.drop},
                                                {hex.outside, m - hex.drop}, {hex.top, m}, {r + lead, m},
                                                {r, m - lead}, {r, lead}});
        shape = shared(blank, hexPrism(row->hexS, -1, m + 1));
        break;
      }
      case FastenerKind::Washer:
      case FastenerKind::LargeWasher: {
        const double outside = 0.5 * (spec.kind == FastenerKind::Washer ? row->washD2 : row->bigD2);
        const double h = spec.kind == FastenerKind::Washer ? row->washH : row->bigH;
        shape = turnedSolid({{0.5 * row->washD1, 0}, {outside, 0}, {outside, h}, {0.5 * row->washD1, h}});
        break;
      }
      case FastenerKind::Rod: {
        if (L <= 2 * c) { tooShort = true; break; }
        shape = turnedSolid({{0, -L}, {r - c, -L}, {r, -L + c}, {r, -c}, {r - c, 0}, {0, 0}});
        break;
      }
      case FastenerKind::Pin: {
        // The lead-in at each end is long and shallow (15 degrees), to
        // start the pin in its hole -- not the 45 degrees of a thread's end.
        const double lead = row->pinC, in = lead * std::tan(M_PI / 12);
        if (L <= 2 * lead) { tooShort = true; break; }
        shape = turnedSolid({{0, -L}, {r - in, -L}, {r, -L + lead}, {r, -lead}, {r - in, 0}, {0, 0}});
        break;
      }
    }
    if (tooShort) {
      out.error = "Too short";
      return out;
    }
    if (shape.IsNull()) {
      out.error = "Could not be built";
      return out;
    }
    // Not taken on trust: valid, and with something inside it.
    GProp_GProps g;
    BRepGProp::VolumeProperties(shape, g);
    if (!BRepCheck_Analyzer(shape).IsValid() || !(g.Mass() > 0)) {
      out.error = "Could not be built";
      return out;
    }
    out.shape = shape;
  } catch (const Standard_Failure&) {
    out.shape = TopoDS_Shape();
    out.error = "Could not be built";
    return out;
  }
  out.name = fastenerName(spec);
  const bool threaded = spec.kind != FastenerKind::Pin && spec.kind != FastenerKind::Washer &&
                        spec.kind != FastenerKind::LargeWasher;
  out.pitch = threaded ? row->pitch : 0;
  out.threaded = threadedLength(spec.kind, *row, L);
  return out;
}

Body fastenerBody(FeatureId id, const FastenerSpec& spec, std::string* why) {
  const Fastener made = makeFastener(spec);
  if (!made.ok()) {
    if (why) *why = made.error;
    return Body();
  }
  try {
    // Named by what each face is and its turn among those of its sort. A
    // name that went by where the face lies among all the others would pass
    // to another face when the screw was made longer -- the side of a short
    // set screw has its middle above the floor of the socket, that of a long
    // one below it -- and a joint on "the side" would be on the floor.
    //
    //   sort 0  flat across the axis (the ends, the bearing face, the floor
    //           of a socket), from the top down
    //   sort 1  a flat of the hexagon, by which way round the axis it faces:
    //           0 along X, then every sixth of a turn towards Y
    //   sort 2  round about the axis, the widest first
    //   sort 3  a cone (a chamfer, a countersunk head), from the top down
    //   sort 4  a dome
    //   sort 5  anything else
    //
    // Of two faces these leave level -- there should be none -- the order of
    // where they lie decides, which is why the faces are put in that first.
    TopTools_IndexedMapOfShape all;
    TopExp::MapShapes(made.shape, TopAbs_FACE, all);
    std::vector<TopoDS_Shape> faces;
    for (int i = 1; i <= all.Extent(); ++i) faces.push_back(all(i));
    sortByPlace(faces);
    struct Sorted {
      TopoDS_Shape face;
      int          sort = 5;
      double       first = 0, second = 0;
    };
    std::vector<Sorted> sorted;
    for (const TopoDS_Shape& f : faces) {
      Sorted s;
      s.face = f;
      const TopoDS_Face face = TopoDS::Face(f);
      BRepAdaptor_Surface su(face);
      GProp_GProps g;
      BRepGProp::SurfaceProperties(face, g);
      const gp_Pnt middle = g.CentreOfMass();
      s.first = -middle.Z();
      switch (su.GetType()) {
        case GeomAbs_Plane:
          if (std::fabs(su.Plane().Axis().Direction().Z()) > 0.5) {
            s.sort = 0;
          } else {
            s.sort = 1;
            const long turn = std::lround(std::atan2(middle.Y(), middle.X()) / (M_PI / 3));
            s.first = double(((turn % 6) + 6) % 6);
          }
          break;
        case GeomAbs_Cylinder:
          s.sort = 2;
          s.first = -su.Cylinder().Radius();
          s.second = -middle.Z();
          break;
        case GeomAbs_Cone:
          s.sort = 3;
          break;
        case GeomAbs_Sphere:
          s.sort = 4;
          break;
        default:
          break;
      }
      sorted.push_back(s);
    }
    std::stable_sort(sorted.begin(), sorted.end(), [](const Sorted& l, const Sorted& r) {
      if (l.sort != r.sort) return l.sort < r.sort;
      if (l.first != r.first) return l.first < r.first;
      return l.second < r.second;
    });
    FeatureBuilder b(id);
    b.setShape(made.shape);
    int turn = 0;
    for (std::size_t i = 0; i < sorted.size(); ++i) {
      turn = i > 0 && sorted[i].sort == sorted[i - 1].sort ? turn + 1 : 0;
      ElementKey key;
      key.feature = id;
      key.kind = Kind::Face;
      key.prov = Provenance::Primitive;
      key.seed = hashCombine(hashCombine(static_cast<std::uint64_t>(spec.kind) + 1,
                                         static_cast<std::uint64_t>(sorted[i].sort) + 1),
                             static_cast<std::uint64_t>(turn) + 1);
      b.bind(key, sorted[i].face);
    }
    b.deriveLowerCells();
    return b.take();
  } catch (const Standard_Failure&) {
    if (why) *why = "Could not be named";
    return Body();
  }
}

}  // namespace fc::parts
