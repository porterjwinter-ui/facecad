// Cutting tools: what each kind is, its exact outline about its axis, its
// cutting data, and the library tools are kept in.

#include "Cam.hpp"
#include "CamText.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <iterator>

namespace fc::cam {
namespace {

const double kPi = 3.14159265358979323846;
const double kDeg = kPi / 180.0;
const double kTiny = 1e-9;           // lengths: what counts as no length at all

struct KindName { ToolKind kind; const char* name; ToolFamily family; };
// The names are what files hold and what formulas compare tool_type with, so
// they stay as they are once a design has been saved with them.
const KindName kKinds[] = {
  {ToolKind::FlatMill, "flat mill", ToolFamily::Milling},
  {ToolKind::BallMill, "ball mill", ToolFamily::Milling},
  {ToolKind::BullNoseMill, "bull nose mill", ToolFamily::Milling},
  {ToolKind::ChamferMill, "chamfer mill", ToolFamily::Milling},
  {ToolKind::TaperedMill, "tapered mill", ToolFamily::Milling},
  {ToolKind::LollipopMill, "lollipop mill", ToolFamily::Milling},
  {ToolKind::FaceMill, "face mill", ToolFamily::Milling},
  {ToolKind::SlotMill, "slot mill", ToolFamily::Milling},
  {ToolKind::DovetailMill, "dovetail mill", ToolFamily::Milling},
  {ToolKind::RadiusMill, "radius mill", ToolFamily::Milling},
  {ToolKind::ThreadMill, "thread mill", ToolFamily::Milling},
  {ToolKind::FormMill, "form mill", ToolFamily::Milling},
  {ToolKind::Drill, "drill", ToolFamily::HoleMaking},
  {ToolKind::SpotDrill, "spot drill", ToolFamily::HoleMaking},
  {ToolKind::CenterDrill, "center drill", ToolFamily::HoleMaking},
  {ToolKind::Reamer, "reamer", ToolFamily::HoleMaking},
  {ToolKind::TapRight, "tap right hand", ToolFamily::HoleMaking},
  {ToolKind::TapLeft, "tap left hand", ToolFamily::HoleMaking},
  {ToolKind::BoringBar, "boring bar", ToolFamily::HoleMaking},
  {ToolKind::Counterbore, "counter bore", ToolFamily::HoleMaking},
  {ToolKind::Countersink, "counter sink", ToolFamily::HoleMaking},
  {ToolKind::TurnGeneral, "turning general", ToolFamily::Turning},
  {ToolKind::TurnBoring, "turning boring", ToolFamily::Turning},
  {ToolKind::TurnGrooving, "turning grooving", ToolFamily::Turning},
  {ToolKind::TurnThreading, "turning threading", ToolFamily::Turning},
  {ToolKind::Laser, "laser cutter", ToolFamily::Cutting},
  {ToolKind::Plasma, "plasma cutter", ToolFamily::Cutting},
  {ToolKind::Waterjet, "waterjet", ToolFamily::Cutting},
  {ToolKind::Probe, "probe", ToolFamily::Probe},
  {ToolKind::Holder, "holder", ToolFamily::Holder},
};

const char* const kCoolants[] = {"off", "flood", "mist", "through tool", "air", "air through tool",
                                 "suction", "flood and mist", "flood and through tool"};
const char* const kMaterials[] = {"unspecified", "hss", "ti coated", "carbide", "ceramic"};

// The numeric fields of a tool, by name. One table serves formulas (as
// tool_<name>), files, and toolField / setToolField, so the three cannot
// drift apart. `plain`: an angle or a count, which an inch design does not
// rescale.
struct Field { const char* name; double Tool::* real; int Tool::* whole; bool plain; };
const Field kFields[] = {
  {"diameter", &Tool::diameter, nullptr, false},
  {"shaftDiameter", &Tool::shaftDiameter, nullptr, false},
  {"overallLength", &Tool::overallLength, nullptr, false},
  {"lengthBelowHolder", &Tool::lengthBelowHolder, nullptr, false},
  {"shoulderLength", &Tool::shoulderLength, nullptr, false},
  {"fluteLength", &Tool::fluteLength, nullptr, false},
  {"cornerRadius", &Tool::cornerRadius, nullptr, false},
  {"tipAngle", &Tool::tipAngle, nullptr, true},
  {"tipDiameter", &Tool::tipDiameter, nullptr, false},
  {"tipLength", &Tool::tipLength, nullptr, false},
  {"taperAngle", &Tool::taperAngle, nullptr, true},
  {"threadPitch", &Tool::threadPitch, nullptr, false},
  {"threadProfileAngle", &Tool::threadProfileAngle, nullptr, true},
  {"tipOffset", &Tool::tipOffset, nullptr, false},
  {"orientation", &Tool::orientation, nullptr, true},
  {"numberOfFlutes", nullptr, &Tool::flutes, true},
  {"numberOfTeeth", nullptr, &Tool::teeth, true},
  {"number", nullptr, &Tool::number, true},
  {"lengthOffset", nullptr, &Tool::lengthOffset, true},
  {"diameterOffset", nullptr, &Tool::diameterOffset, true},
  {"turret", nullptr, &Tool::turret, true},
};
struct CutField { const char* name; double CuttingData::* real; bool plain; };
const CutField kCutFields[] = {
  {"spindleSpeed", &CuttingData::spindleSpeed, true},
  {"rampSpindleSpeed", &CuttingData::rampSpindleSpeed, true},
  {"feedCutting", &CuttingData::feedCutting, false},
  {"feedLeadIn", &CuttingData::feedLeadIn, false},
  {"feedLeadOut", &CuttingData::feedLeadOut, false},
  {"feedRamp", &CuttingData::feedRamp, false},
  {"feedPlunge", &CuttingData::feedPlunge, false},
  {"feedTransition", &CuttingData::feedTransition, false},
  {"stepdown", &CuttingData::stepdown, false},
  {"stepover", &CuttingData::stepover, false},
  {"surfaceSpeed", &CuttingData::surfaceSpeed, true},
};

const Field* fieldNamed(const std::string& name) {
  for (const Field& f : kFields) if (name == f.name) return &f;
  return nullptr;
}
const CutField* cutFieldNamed(const std::string& name) {
  for (const CutField& f : kCutFields) if (name == f.name) return &f;
  return nullptr;
}

std::string lowered(std::string s) {
  for (char& ch : s) ch = char(std::tolower(static_cast<unsigned char>(ch)));
  return s;
}

// ---------------------------------------------------------------- outline

// Draws an outline piece by piece from where the last one ended.
struct Pen {
  ToolOutline out;
  double r = 0, z = 0;
  OutlinePiece::Part part = OutlinePiece::Part::Cutting;

  void start(double r0, double z0) { r = r0; z = z0; }
  void lineTo(double r1, double z1) {
    if (std::hypot(r1 - r, z1 - z) < kTiny) return;
    OutlinePiece p;
    p.part = part;
    p.r0 = r; p.z0 = z; p.r1 = r1; p.z1 = z1;
    out.pieces.push_back(p);
    r = r1; z = z1;
  }
  void arcTo(double r1, double z1, double cr, double cz, bool ccw) {
    OutlinePiece p;
    p.part = part;
    p.arc = true;
    p.r0 = r; p.z0 = z; p.r1 = r1; p.z1 = z1;
    p.cr = cr; p.cz = cz;
    p.radius = std::hypot(r - cr, z - cz);
    if (p.radius < kTiny) { lineTo(r1, z1); return; }
    p.a0 = std::atan2(z - cz, r - cr);
    double sweep = std::atan2(z1 - cz, r1 - cr) - p.a0;
    if (ccw) { while (sweep <= 0) sweep += 2 * kPi; }
    else     { while (sweep >= 0) sweep -= 2 * kPi; }
    p.sweep = sweep;
    out.pieces.push_back(p);
    r = r1; z = z1;
  }
};

// Is the angle on the arc that starts at a0 and goes `sweep` round?
bool onArc(double angle, double a0, double sweep) {
  const double slack = 1e-10;
  double d = std::fmod(angle - a0, 2 * kPi);
  if (sweep >= 0) {
    if (d < 0) d += 2 * kPi;
    return d <= sweep + slack || d >= 2 * kPi - slack;
  }
  if (d > 0) d -= 2 * kPi;
  return d >= sweep - slack || d <= -2 * kPi + slack;
}

// What sits above the cutter: the shoulder (cutter diameter, no edge), the
// shaft, the holder.
void drawAbove(Pen& pen, const Tool& t, bool shoulder, bool withHolder) {
  pen.out.cuttingHeight = pen.z;
  pen.part = OutlinePiece::Part::Body;
  if (shoulder && t.shoulderLength > pen.z) pen.lineTo(pen.r, t.shoulderLength);
  pen.part = OutlinePiece::Part::Shaft;
  if (!t.shaft.empty()) {
    for (const StackSegment& s : t.shaft) {
      pen.lineTo(s.lowerDiameter / 2, pen.z);
      pen.lineTo(s.upperDiameter / 2, pen.z + s.height);
    }
  } else {
    const double top = t.lengthBelowHolder > 0 ? t.lengthBelowHolder : t.overallLength;
    if (top > pen.z && t.shaftDiameter > 0) {
      pen.lineTo(t.shaftDiameter / 2, pen.z);
      pen.lineTo(t.shaftDiameter / 2, top);
    }
  }
  if (withHolder && t.hasHolder) {
    pen.part = OutlinePiece::Part::Holder;
    for (const StackSegment& s : t.holder.segments) {
      pen.lineTo(s.lowerDiameter / 2, pen.z);
      pen.lineTo(s.upperDiameter / 2, pen.z + s.height);
    }
  }
}

// A flat end of radius R with a corner of radius c, its side leaning out by
// `taper` degrees, up to the flute length: flat, bull-nose, tapered and face
// mills are all this.
void drawCornered(Pen& pen, double R, double c, double taper, double flute) {
  pen.start(0, 0);
  pen.lineTo(R - c, 0);
  const double a = taper * kDeg;
  if (c > kTiny) pen.arcTo(R - c + c * std::cos(a), c - c * std::sin(a), R - c, c, true);
  if (flute > pen.z) pen.lineTo(pen.r + (flute - pen.z) * std::tan(a), flute);
}

}  // namespace

// ------------------------------------------------------------ kinds, names

ToolFamily familyOf(ToolKind k) {
  for (const KindName& n : kKinds) if (n.kind == k) return n.family;
  return ToolFamily::Milling;
}
const char* toolKindName(ToolKind k) {
  for (const KindName& n : kKinds) if (n.kind == k) return n.name;
  return "";
}
bool toolKindFromName(const std::string& name, ToolKind& out) {
  const std::string l = lowered(name);
  for (const KindName& n : kKinds) if (l == n.name) { out = n.kind; return true; }
  return false;
}
const char* coolantName(Coolant c) {
  const int i = int(c);
  return i >= 0 && i < int(std::size(kCoolants)) ? kCoolants[i] : "off";
}
bool coolantFromName(const std::string& name, Coolant& out) {
  const std::string l = lowered(name);
  for (std::size_t i = 0; i < std::size(kCoolants); ++i)
    if (l == kCoolants[i]) { out = Coolant(int(i)); return true; }
  return false;
}

double gaugeLengthOf(const Holder& h) {
  if (h.gaugeLength > 0) return h.gaugeLength;
  double sum = 0;
  for (const StackSegment& s : h.segments) if (!s.aboveGauge) sum += s.height;
  return sum;
}

// -------------------------------------------------------- speeds and feeds

double surfaceSpeedOf(double diameter, double spindleSpeed) { return kPi * diameter * spindleSpeed / 1000.0; }
double spindleSpeedFor(double diameter, double surfaceSpeed) {
  return diameter > 0 ? surfaceSpeed * 1000.0 / (kPi * diameter) : 0;
}
double feedPerToothOf(double feed, double spindleSpeed, int flutes) {
  return spindleSpeed > 0 && flutes > 0 ? feed / (spindleSpeed * flutes) : 0;
}
double feedForTooth(double perTooth, double spindleSpeed, int flutes) { return perTooth * spindleSpeed * flutes; }
double feedPerTurnOf(double feed, double spindleSpeed) { return spindleSpeed > 0 ? feed / spindleSpeed : 0; }
double feedForTurn(double perTurn, double spindleSpeed) { return perTurn * spindleSpeed; }

// ----------------------------------------------------------------- inserts

namespace {

// The corner angles of an insert shape, going round: the cutting corner
// first. Empty for a shape with no inscribed circle.
std::vector<double> cornerAngles(char shape) {
  auto rhomb = [](double a) { return std::vector<double>{a, 180 - a, a, 180 - a}; };
  switch (shape) {
    case 'C': return rhomb(80);
    case 'D': return rhomb(55);
    case 'E': return rhomb(75);
    case 'M': return rhomb(86);
    case 'V': return rhomb(35);
    case 'S': return {90, 90, 90, 90};
    case 'T': return {60, 60, 60};
    case 'W': return {80, 160, 80, 160, 80, 160};
    case 'H': return std::vector<double>(6, 120.0);
    case 'O': return std::vector<double>(8, 135.0);
    case 'P': return std::vector<double>(5, 108.0);
    default:  return {};
  }
}

// Every side of such a shape touches the inscribed circle, so a side between
// corners of angles A and B is r (cot A/2 + cot B/2) long.
double sideLength(const std::vector<double>& angles, std::size_t i, double inscribed) {
  const double a = angles[i] * kDeg / 2, b = angles[(i + 1) % angles.size()] * kDeg / 2;
  return inscribed / 2 * (1 / std::tan(a) + 1 / std::tan(b));
}

}  // namespace

bool insertFromCode(const std::string& codeIn, TurningInsert& out, std::string* why) {
  std::string code;
  for (char ch : codeIn) if (!std::isspace(static_cast<unsigned char>(ch))) code += char(std::toupper(static_cast<unsigned char>(ch)));
  if (code.size() < 10) return refuse(why, "Code too short");
  TurningInsert in;
  in.shape = code[0];
  const std::vector<double> angles = cornerAngles(in.shape);
  if (angles.empty() && in.shape != 'R') return refuse(why, "Shape not known");
  switch (code[1]) {
    case 'N': in.reliefAngle = 0; break;
    case 'A': in.reliefAngle = 3; break;
    case 'B': in.reliefAngle = 5; break;
    case 'C': in.reliefAngle = 7; break;
    case 'P': in.reliefAngle = 11; break;
    case 'D': in.reliefAngle = 15; break;
    case 'E': in.reliefAngle = 20; break;
    case 'F': in.reliefAngle = 25; break;
    case 'G': in.reliefAngle = 30; break;
    default: return refuse(why, "Relief angle not known");
  }
  in.tolerance = code[2];
  in.crossSection = code[3];
  if (!std::isdigit(static_cast<unsigned char>(code[4])) || !std::isdigit(static_cast<unsigned char>(code[5])))
    return refuse(why, "Size not readable");
  const int size = (code[4] - '0') * 10 + (code[5] - '0');
  if (in.shape == 'R') {
    in.inscribedCircle = size;           // a round insert's size IS its diameter
  } else {
    // The digits are the cutting edge's length with its decimals dropped;
    // the inscribed circle is the standard one that gives an edge of that
    // length. (A hundredth is allowed for: the standard calls a 21.997 mm
    // edge 22.)
    const double standard[] = {3.97, 4.76, 5.56, 6.35, 7.94, 9.525, 12.7, 15.875, 19.05, 25.4, 31.75};
    bool found = false;
    for (double ic : standard)
      if (int(std::floor(sideLength(angles, 0, ic) + 0.01)) == size) { in.inscribedCircle = ic; found = true; break; }
    if (!found) return refuse(why, "Size not standard");
  }
  struct Thick { const char* code; double mm; };
  const Thick thick[] = {{"01", 1.59}, {"T1", 1.98}, {"02", 2.38}, {"T2", 2.78}, {"03", 3.18}, {"T3", 3.97},
                         {"04", 4.76}, {"05", 5.56}, {"06", 6.35}, {"07", 7.94}, {"09", 9.52}, {"12", 12.7}};
  bool gotThick = false;
  for (const Thick& t : thick)
    if (code.compare(6, 2, t.code) == 0) { in.thickness = t.mm; gotThick = true; break; }
  if (!gotThick) return refuse(why, "Thickness not known");
  if (in.shape == 'R') in.cornerRadius = in.inscribedCircle / 2;
  else {
    if (!std::isdigit(static_cast<unsigned char>(code[8])) || !std::isdigit(static_cast<unsigned char>(code[9])))
      return refuse(why, "Corner radius not readable");
    in.cornerRadius = ((code[8] - '0') * 10 + (code[9] - '0')) / 10.0;
  }
  out = in;
  return true;
}

std::vector<std::pair<double, double>> insertOutline(const TurningInsert& ins, double orientation, bool flipped) {
  std::vector<std::pair<double, double>> pts;
  if (ins.inscribedCircle <= 0) return pts;
  if (ins.shape == 'R') {
    const double r = ins.inscribedCircle / 2;
    for (int k = 0; k < 72; ++k) {
      const double a = 2 * kPi * k / 72;
      pts.emplace_back(-r + r * std::cos(a), r * std::sin(a));
    }
  } else {
    const std::vector<double> angles = cornerAngles(ins.shape);
    if (angles.empty()) return pts;
    // Round the insert with its body on the left: from the cutting corner up
    // its first edge, turning left at each corner by what the corner lacks
    // of a straight line.
    double x = 0, y = 0, heading = 180 - angles[0] / 2;
    for (std::size_t i = 0; i < angles.size(); ++i) {
      pts.emplace_back(x, y);
      const double len = sideLength(angles, i, ins.inscribedCircle);
      x += len * std::cos(heading * kDeg);
      y += len * std::sin(heading * kDeg);
      heading += 180 - angles[(i + 1) % angles.size()];
    }
  }
  const double c = std::cos(orientation * kDeg), s = std::sin(orientation * kDeg);
  for (auto& p : pts) {
    const double px = p.first, py = flipped ? -p.second : p.second;
    p.first = px * c - py * s;
    p.second = px * s + py * c;
  }
  return pts;
}

// -------------------------------------------------------------------- tools

Tool newTool(ToolKind kind, double d) {
  Tool t;
  t.kind = kind;
  t.diameter = d;
  t.name = toolKindName(kind);
  t.presets.emplace_back();
  const ToolFamily fam = familyOf(kind);
  if (fam == ToolFamily::Turning || fam == ToolFamily::Holder) return t;
  // The shaft follows the diameter until somebody says otherwise: the one
  // link every new tool starts with.
  t.shaftDiameter = d;
  t.expressions["shaftDiameter"] = "tool_diameter";
  t.fluteLength = 2.5 * d;
  t.shoulderLength = 3 * d;
  t.lengthBelowHolder = 4 * d;
  t.overallLength = 7 * d;
  switch (kind) {
    case ToolKind::BallMill:
      t.cornerRadius = d / 2;
      t.expressions["cornerRadius"] = "tool_diameter / 2";
      break;
    case ToolKind::BullNoseMill: t.cornerRadius = d / 10; break;
    case ToolKind::ChamferMill: t.taperAngle = 45; t.fluteLength = d / 2; break;
    case ToolKind::TaperedMill: t.taperAngle = 3; break;
    case ToolKind::FaceMill: t.taperAngle = 0; t.fluteLength = d / 5; t.flutes = 5; break;
    case ToolKind::LollipopMill:
    case ToolKind::Probe:
      t.shaftDiameter = d / 2;
      t.expressions["shaftDiameter"] = "tool_diameter / 2";
      t.fluteLength = d;
      break;
    case ToolKind::SlotMill:
      t.shaftDiameter = d / 3;
      t.expressions["shaftDiameter"] = "tool_diameter / 3";
      t.fluteLength = d / 5;
      break;
    case ToolKind::DovetailMill:
      t.taperAngle = 30;
      t.shaftDiameter = d / 3;
      t.expressions["shaftDiameter"] = "tool_diameter / 3";
      t.fluteLength = d / 4;
      break;
    case ToolKind::RadiusMill: t.cornerRadius = d / 5; t.tipDiameter = d / 5; break;
    case ToolKind::ThreadMill: t.threadPitch = d / 8; t.teeth = 1; t.fluteLength = d / 8; break;
    case ToolKind::Drill: t.tipAngle = 118; t.fluteLength = 5 * d; t.shoulderLength = 5 * d; t.lengthBelowHolder = 6 * d; break;
    case ToolKind::SpotDrill: t.tipAngle = 90; break;
    case ToolKind::CenterDrill: t.tipAngle = 118; t.taperAngle = 30; t.tipDiameter = d * 0.4; t.tipLength = d * 0.5; break;
    case ToolKind::Countersink: t.tipAngle = 90; break;
    case ToolKind::Laser:
    case ToolKind::Plasma:
    case ToolKind::Waterjet:
      t.fluteLength = 0; t.shoulderLength = 0; t.flutes = 0;
      break;
    default: break;
  }
  return t;
}

std::string toolProblem(const Tool& t) {
  const ToolFamily fam = familyOf(t.kind);
  if (fam == ToolFamily::Holder) return t.holder.segments.empty() ? "No holder shape" : "";
  if (fam == ToolFamily::Turning) {
    if (t.insert.inscribedCircle <= 0 && t.insert.width <= 0) return "No insert size";
    if (t.insert.cornerRadius < 0) return "Corner radius below zero";
    return "";
  }
  if (!(t.diameter > 0)) return "No diameter";
  const double R = t.diameter / 2;
  if (fam != ToolFamily::Cutting && t.kind != ToolKind::FormMill && !(t.fluteLength > 0)) return "No flute length";
  if (t.cornerRadius < 0) return "Corner radius below zero";
  if (t.taperAngle < 0 || t.taperAngle >= 90) return "Taper angle out of range";
  switch (t.kind) {
    case ToolKind::BullNoseMill:
    case ToolKind::TaperedMill:
    case ToolKind::FaceMill:
      if (t.cornerRadius > R + kTiny) return "Corner radius too large";
      break;
    case ToolKind::ChamferMill:
      if (!(t.taperAngle > 0)) return "No taper angle";
      if (t.tipDiameter < 0 || t.tipDiameter >= t.diameter) return "Tip diameter too large";
      break;
    case ToolKind::LollipopMill:
    case ToolKind::Probe:
      if (!(t.shaftDiameter > 0) || t.shaftDiameter >= t.diameter) return "Shaft must be thinner than the ball";
      break;
    case ToolKind::SlotMill:
      if (!(t.shaftDiameter > 0) || t.shaftDiameter >= t.diameter) return "Shaft must be thinner than the cutter";
      break;
    case ToolKind::DovetailMill:
      if (!(t.taperAngle > 0)) return "No taper angle";
      if (R - t.fluteLength * std::tan(t.taperAngle * kDeg) < 0) return "Flute too long for the angle";
      break;
    case ToolKind::RadiusMill:
      if (!(t.cornerRadius > 0)) return "No corner radius";
      if (t.tipDiameter / 2 + t.cornerRadius > R + kTiny) return "Corner radius too large";
      break;
    case ToolKind::ThreadMill: {
      if (!(t.threadPitch > 0)) return "No thread pitch";
      if (t.threadProfileAngle <= 0 || t.threadProfileAngle >= 180) return "Thread angle out of range";
      if (t.teeth < 1) return "No teeth";
      if (R - t.threadPitch / 2 / std::tan(t.threadProfileAngle * kDeg / 2) < 0) return "Pitch too coarse for the diameter";
      break;
    }
    case ToolKind::FormMill:
      if (t.profile.size() < 2) return "No profile";
      for (const ProfilePoint& p : t.profile) if (p.r < 0) return "Profile crosses the axis";
      break;
    case ToolKind::Drill:
    case ToolKind::SpotDrill:
    case ToolKind::Countersink:
      if (t.tipAngle <= 0 || t.tipAngle > 180) return "Tip angle out of range";
      if (t.kind == ToolKind::Countersink && (t.tipDiameter < 0 || t.tipDiameter >= t.diameter)) return "Tip diameter too large";
      break;
    case ToolKind::CenterDrill:
      if (t.tipAngle <= 0 || t.tipAngle > 180) return "Tip angle out of range";
      if (!(t.tipDiameter > 0) || t.tipDiameter >= t.diameter) return "Pilot must be thinner than the body";
      if (!(t.tipLength > 0)) return "No pilot length";
      if (!(t.taperAngle > 0)) return "No taper angle";
      break;
    default: break;
  }
  return "";
}

std::vector<std::string> toolFieldNames() {
  std::vector<std::string> out;
  for (const Field& f : kFields) out.emplace_back(f.name);
  return out;
}
bool toolField(const Tool& t, const std::string& name, double& out) {
  const Field* f = fieldNamed(name);
  if (!f) return false;
  out = f->real ? t.*(f->real) : double(t.*(f->whole));
  return true;
}
bool setToolField(Tool& t, const std::string& name, double value) {
  const Field* f = fieldNamed(name);
  if (!f) return false;
  if (f->real) t.*(f->real) = value;
  else t.*(f->whole) = int(std::lround(value));
  return true;
}

const CuttingData* presetOf(const Tool& t, const std::string& name) {
  if (t.presets.empty()) return nullptr;
  if (name.empty()) return &t.presets.front();
  for (const CuttingData& c : t.presets) if (c.name == name) return &c;
  return nullptr;
}

Names toolNames(const Tool& t, const std::string& preset) {
  Names n;
  for (const Field& f : kFields) {
    const std::string name = std::string("tool_") + f.name;
    n.numbers[name] = f.real ? t.*(f.real) : double(t.*(f.whole));
    if (f.plain) n.plain.insert(name);
  }
  n.texts["tool_type"] = toolKindName(t.kind);
  n.texts["tool_material"] = kMaterials[int(t.material)];
  n.texts["tool_description"] = t.name;
  n.texts["tool_comment"] = t.comment;
  n.texts["tool_vendor"] = t.vendor;
  n.numbers["tool_clockwise"] = t.clockwise ? 1 : 0;
  n.plain.insert("tool_clockwise");
  // A tool with no cutting data still has to be nameable, or every default
  // that mentions a feed would fail on it with "unknown name": its feeds are
  // 0, which the operation then reports as having no feed.
  const CuttingData none;
  const CuttingData* c = presetOf(t, preset);
  if (!c) c = &none;
  for (const CutField& f : kCutFields) {
    const std::string name = std::string("tool_") + f.name;
    n.numbers[name] = c->*(f.real);
    if (f.plain) n.plain.insert(name);
  }
  n.numbers["tool_useStepdown"] = c->useStepdown ? 1 : 0;
  n.numbers["tool_useStepover"] = c->useStepover ? 1 : 0;
  n.plain.insert("tool_useStepdown");
  n.plain.insert("tool_useStepover");
  n.texts["tool_coolant"] = coolantName(c->coolant);
  n.texts["tool_preset"] = c->name;
  return n;
}

bool applyExpressions(Tool& t, std::string* why) {
  std::vector<std::string> pending;
  for (const auto& e : t.expressions) {
    if (!fieldNamed(e.first) && !cutFieldNamed(e.first)) return refuse(why, "No field called " + e.first);
    pending.push_back(e.first);
  }
  // A formula is worked out once nothing it names is itself still waiting.
  // When a whole round passes with nothing ready, what is left refers to
  // itself in a ring.
  while (!pending.empty()) {
    bool progressed = false;
    for (std::size_t i = 0; i < pending.size();) {
      const std::string key = pending[i];
      const std::string& expr = t.expressions[key];
      bool waits = false;
      for (const std::string& used : namesUsed(expr))
        for (const std::string& p : pending)
          if (used == "tool_" + p) waits = true;
      if (waits) { ++i; continue; }
      std::string err;
      if (const Field* f = fieldNamed(key)) {
        double v = 0;
        if (!evaluate(expr, toolNames(t), v, &err, !f->plain)) return refuse(why, key + ": " + err);
        setToolField(t, key, v);
      } else {
        const CutField* c = cutFieldNamed(key);
        for (CuttingData& preset : t.presets) {
          double v = 0;
          if (!evaluate(expr, toolNames(t, preset.name), v, &err, !c->plain)) return refuse(why, key + ": " + err);
          preset.*(c->real) = v;
        }
      }
      pending.erase(pending.begin() + std::ptrdiff_t(i));
      progressed = true;
    }
    if (!progressed) return refuse(why, "Formulas refer to one another: " + pending.front());
  }
  return true;
}

bool sameCuttingShape(const Tool& a, const Tool& b) {
  auto same = [](double x, double y) { return std::fabs(x - y) < 1e-9; };
  if (a.kind != b.kind) return false;
  if (!same(a.diameter, b.diameter) || !same(a.cornerRadius, b.cornerRadius) || !same(a.tipAngle, b.tipAngle) ||
      !same(a.tipDiameter, b.tipDiameter) || !same(a.tipLength, b.tipLength) || !same(a.taperAngle, b.taperAngle) ||
      !same(a.threadPitch, b.threadPitch) || !same(a.threadProfileAngle, b.threadProfileAngle) || a.teeth != b.teeth)
    return false;
  if (a.profile.size() != b.profile.size()) return false;
  for (std::size_t i = 0; i < a.profile.size(); ++i)
    if (!same(a.profile[i].r, b.profile[i].r) || !same(a.profile[i].z, b.profile[i].z)) return false;
  return true;
}

ToolOutline toolOutline(const Tool& t, bool withHolder) {
  ToolOutline bad;
  bad.error = toolProblem(t);
  if (!bad.error.empty()) return bad;
  const ToolFamily fam = familyOf(t.kind);
  if (fam == ToolFamily::Turning) {
    bad.error = "A turning tool does not spin";
    return bad;
  }
  Pen pen;
  const double R = t.diameter / 2, fl = t.fluteLength;
  bool shoulder = true;
  switch (t.kind) {
    case ToolKind::Holder:
      pen.part = OutlinePiece::Part::Holder;
      pen.start(0, 0);
      for (const StackSegment& s : t.holder.segments) {
        pen.lineTo(s.lowerDiameter / 2, pen.z);
        pen.lineTo(s.upperDiameter / 2, pen.z + s.height);
      }
      break;
    case ToolKind::BallMill:
      pen.start(0, 0);
      pen.arcTo(R, R, 0, R, true);
      pen.lineTo(R, std::max(fl, R));
      break;
    case ToolKind::BullNoseMill: drawCornered(pen, R, t.cornerRadius, 0, fl); break;
    case ToolKind::TaperedMill:
    case ToolKind::FaceMill:
      drawCornered(pen, R, t.cornerRadius, t.taperAngle, fl);
      break;
    case ToolKind::ChamferMill: {
      const double tip = t.tipDiameter / 2, rise = (R - tip) / std::tan(t.taperAngle * kDeg);
      pen.start(0, 0);
      pen.lineTo(tip, 0);
      pen.lineTo(R, rise);
      pen.lineTo(R, std::max(fl, rise));
      break;
    }
    case ToolKind::LollipopMill:
    case ToolKind::Probe: {
      // The ball, from its lowest point round its widest and back in to
      // where the neck leaves it.
      const double neck = t.shaftDiameter / 2;
      pen.start(0, 0);
      pen.arcTo(neck, R + std::sqrt(R * R - neck * neck), 0, R, true);
      shoulder = false;
      break;
    }
    case ToolKind::SlotMill:
      pen.start(0, 0);
      pen.lineTo(R, 0);
      pen.lineTo(R, fl);
      shoulder = false;
      break;
    case ToolKind::DovetailMill:
      pen.start(0, 0);
      pen.lineTo(R, 0);
      pen.lineTo(R - fl * std::tan(t.taperAngle * kDeg), fl);
      shoulder = false;
      break;
    case ToolKind::RadiusMill: {
      // A corner-rounding cutter: its edge is hollow, a quarter circle that
      // opens outward and downward.
      const double tip = t.tipDiameter / 2, c = t.cornerRadius;
      pen.start(0, 0);
      pen.lineTo(tip, 0);
      pen.arcTo(tip + c, c, tip + c, 0, false);
      pen.lineTo(R, c);
      pen.lineTo(R, std::max(fl, c));
      break;
    }
    case ToolKind::ThreadMill: {
      const double depth = t.threadPitch / 2 / std::tan(t.threadProfileAngle * kDeg / 2), root = R - depth;
      pen.start(0, 0);
      pen.lineTo(root, 0);
      for (int k = 0; k < t.teeth; ++k) {
        pen.lineTo(R, (k + 0.5) * t.threadPitch);
        pen.lineTo(root, (k + 1) * t.threadPitch);
      }
      shoulder = false;
      break;
    }
    case ToolKind::FormMill:
      // The profile is drawn from the cutter's own lowest point; the tip
      // offset says how far above that the programmed point is.
      pen.start(0, t.profile.front().z - t.tipOffset);
      for (const ProfilePoint& p : t.profile) pen.lineTo(p.r, p.z - t.tipOffset);
      shoulder = false;
      break;
    case ToolKind::Drill:
    case ToolKind::SpotDrill: {
      const double point = t.tipAngle >= 180 ? 0 : R / std::tan(t.tipAngle * kDeg / 2);
      pen.start(0, 0);
      pen.lineTo(R, point);
      pen.lineTo(R, std::max(fl, point));
      break;
    }
    case ToolKind::CenterDrill: {
      const double tip = t.tipDiameter / 2;
      const double point = t.tipAngle >= 180 ? 0 : tip / std::tan(t.tipAngle * kDeg / 2);
      const double cone = (R - tip) / std::tan(t.taperAngle * kDeg);
      pen.start(0, 0);
      pen.lineTo(tip, point);
      pen.lineTo(tip, std::max(t.tipLength, point));
      pen.lineTo(R, pen.z + cone);
      pen.lineTo(R, std::max(fl, pen.z));
      break;
    }
    case ToolKind::Countersink: {
      const double tip = t.tipDiameter / 2;
      const double rise = t.tipAngle >= 180 ? 0 : (R - tip) / std::tan(t.tipAngle * kDeg / 2);
      pen.start(0, 0);
      pen.lineTo(tip, 0);
      pen.lineTo(R, rise);
      pen.lineTo(R, std::max(fl, rise));
      break;
    }
    case ToolKind::Laser:
    case ToolKind::Plasma:
    case ToolKind::Waterjet:
      // What cuts is the beam or jet: a cylinder as wide as the kerf.
      pen.start(0, 0);
      pen.lineTo(R, 0);
      pen.lineTo(R, fl > 0 ? fl : t.overallLength);
      shoulder = false;
      break;
    default:      // flat mill, reamer, taps, boring bar, counterbore: a plain cylinder
      pen.start(0, 0);
      pen.lineTo(R, 0);
      pen.lineTo(R, fl);
      break;
  }
  if (t.kind != ToolKind::Holder) drawAbove(pen, t, shoulder, withHolder);
  ToolOutline o = pen.out;
  o.height = pen.z;
  for (const OutlinePiece& p : o.pieces) {
    double far = std::max(p.r0, p.r1);
    if (p.arc && onArc(0, p.a0, p.sweep)) far = std::max(far, p.cr + p.radius);
    o.widest = std::max(o.widest, far);
    if (p.part == OutlinePiece::Part::Cutting) o.cuttingRadius = std::max(o.cuttingRadius, far);
  }
  return o;
}

double radiusAt(const ToolOutline& o, double z, bool cuttingOnly) {
  double best = 0;
  for (const OutlinePiece& p : o.pieces) {
    if (cuttingOnly && p.part != OutlinePiece::Part::Cutting) continue;
    if (p.arc) {
      const double s = (z - p.cz) / p.radius;
      if (s < -1 - 1e-12 || s > 1 + 1e-12) continue;
      const double a = std::asin(std::clamp(s, -1.0, 1.0));
      for (double angle : {a, kPi - a})
        if (onArc(angle, p.a0, p.sweep)) best = std::max(best, p.cr + p.radius * std::cos(angle));
    } else {
      const double lo = std::min(p.z0, p.z1), hi = std::max(p.z0, p.z1);
      if (z < lo - 1e-12 || z > hi + 1e-12) continue;
      if (hi - lo < 1e-12) best = std::max(best, std::max(p.r0, p.r1));
      else best = std::max(best, p.r0 + (p.r1 - p.r0) * (z - p.z0) / (p.z1 - p.z0));
    }
  }
  return best;
}

double heightAt(const ToolOutline& o, double rIn, bool cuttingOnly) {
  const double r = std::fabs(rIn);
  double best = std::numeric_limits<double>::infinity();
  for (const OutlinePiece& p : o.pieces) {
    if (cuttingOnly && p.part != OutlinePiece::Part::Cutting) continue;
    if (p.arc) {
      const double c = (r - p.cr) / p.radius;
      if (c < -1 - 1e-12 || c > 1 + 1e-12) continue;
      const double a = std::acos(std::clamp(c, -1.0, 1.0));
      for (double angle : {a, -a})
        if (onArc(angle, p.a0, p.sweep)) best = std::min(best, p.cz + p.radius * std::sin(angle));
    } else {
      const double lo = std::min(p.r0, p.r1), hi = std::max(p.r0, p.r1);
      if (r < lo - 1e-12 || r > hi + 1e-12) continue;
      if (hi - lo < 1e-12) best = std::min(best, std::min(p.z0, p.z1));
      else best = std::min(best, p.z0 + (p.z1 - p.z0) * (r - p.r0) / (p.r1 - p.r0));
    }
  }
  return best;
}

std::vector<ProfilePoint> outlinePoints(const ToolOutline& o, double tolerance) {
  std::vector<ProfilePoint> pts;
  if (o.pieces.empty()) return pts;
  pts.push_back({o.pieces.front().r0, o.pieces.front().z0});
  for (const OutlinePiece& p : o.pieces) {
    if (p.arc) {
      // A chord across an angle t strays r (1 - cos t/2) from its arc.
      const double tol = std::clamp(tolerance, 1e-6, p.radius);
      const double step = 2 * std::acos(1 - tol / p.radius);
      const int n = std::max(1, int(std::ceil(std::fabs(p.sweep) / step)));
      for (int k = 1; k < n; ++k) {
        const double a = p.a0 + p.sweep * k / n;
        pts.push_back({p.cr + p.radius * std::cos(a), p.cz + p.radius * std::sin(a)});
      }
    }
    pts.push_back({p.r1, p.z1});
  }
  return pts;
}

double stepoverForCusp(const Tool& t, double cusp) {
  double round = 0;
  if (t.kind == ToolKind::BallMill || t.kind == ToolKind::LollipopMill) round = t.diameter / 2;
  else if (t.kind == ToolKind::BullNoseMill) round = t.cornerRadius;
  if (round <= 0 || cusp <= 0) return t.diameter - 2 * round;
  const double c = std::min(cusp, round);
  // Two round ends a distance s apart leave a ridge c high where
  // (s/2)^2 + (r - c)^2 = r^2; the flat between a bull-nose's corners adds
  // its own width.
  return (t.diameter - 2 * round) + 2 * std::sqrt(c * (2 * round - c));
}

// ------------------------------------------------------------------ library

int nextFreeNumber(const ToolLibrary& lib) {
  int n = 1;
  for (bool taken = true; taken;) {
    taken = false;
    for (const Tool& t : lib.tools) if (t.number == n) { taken = true; ++n; break; }
  }
  return n;
}

int addTool(ToolLibrary& lib, Tool t) {
  // Ids only ever go up, so an operation that still names a deleted tool
  // finds nothing rather than some other tool that took its id.
  for (const Tool& have : lib.tools) lib.nextId = std::max(lib.nextId, have.id + 1);
  t.id = lib.nextId++;
  if (t.number == 0) t.number = nextFreeNumber(lib);
  lib.tools.push_back(std::move(t));
  return lib.tools.back().id;
}
const Tool* findTool(const ToolLibrary& lib, int id) {
  for (const Tool& t : lib.tools) if (t.id == id) return &t;
  return nullptr;
}
Tool* findTool(ToolLibrary& lib, int id) {
  for (Tool& t : lib.tools) if (t.id == id) return &t;
  return nullptr;
}
bool removeTool(ToolLibrary& lib, int id) {
  for (std::size_t i = 0; i < lib.tools.size(); ++i)
    if (lib.tools[i].id == id) { lib.tools.erase(lib.tools.begin() + std::ptrdiff_t(i)); return true; }
  return false;
}
int duplicateTool(ToolLibrary& lib, int id) {
  const Tool* t = findTool(lib, id);
  if (!t) return 0;
  Tool copy = *t;
  copy.number = 0;                 // a copy sharing its original's number would be two tools in one pocket
  return addTool(lib, std::move(copy));
}
int copyTool(const ToolLibrary& from, int id, ToolLibrary& to) {
  const Tool* t = findTool(from, id);
  if (!t) return 0;
  Tool copy = *t;
  if (!toolsNumbered(to, copy.number).empty()) copy.number = 0;
  return addTool(to, std::move(copy));
}
std::vector<int> toolsNumbered(const ToolLibrary& lib, int number) {
  std::vector<int> ids;
  for (const Tool& t : lib.tools) if (t.number == number) ids.push_back(t.id);
  return ids;
}
void renumberTools(ToolLibrary& lib, const std::vector<int>& ids, int start, int step) {
  int n = start;
  for (int id : ids)
    if (Tool* t = findTool(lib, id)) { t->number = n; n += step; }
}
int extractHolder(ToolLibrary& lib, int toolId) {
  const Tool* t = findTool(lib, toolId);
  if (!t || !t->hasHolder) return -1;
  lib.holders.push_back(t->holder);
  return int(lib.holders.size()) - 1;
}
std::vector<int> searchTools(const ToolLibrary& lib, const ToolFilter& f) {
  std::vector<int> ids;
  const std::string want = lowered(f.text);
  for (const Tool& t : lib.tools) {
    if (!want.empty() && lowered(t.name).find(want) == std::string::npos) continue;
    if (!f.kinds.empty() && std::find(f.kinds.begin(), f.kinds.end(), t.kind) == f.kinds.end()) continue;
    if (f.minDiameter > 0 && t.diameter < f.minDiameter) continue;
    if (f.maxDiameter > 0 && t.diameter > f.maxDiameter) continue;
    if (f.minFluteLength > 0 && t.fluteLength < f.minFluteLength) continue;
    ids.push_back(t.id);
  }
  return ids;
}

// --------------------------------------------------------------------- text

namespace {

void putSegments(text::Block& b, const char* tag, const std::vector<StackSegment>& segs) {
  for (const StackSegment& s : segs) {
    text::Block& c = b.add(tag);
    c.set("height", s.height);
    c.set("lower", s.lowerDiameter);
    c.set("upper", s.upperDiameter);
    c.set("aboveGauge", s.aboveGauge);
  }
}
void getSegments(const text::Block& b, const char* tag, std::vector<StackSegment>& segs) {
  for (const text::Block& c : b.blocks) {
    if (c.tag != tag) continue;
    StackSegment s;
    s.height = c.num("height");
    s.lowerDiameter = c.num("lower");
    s.upperDiameter = c.num("upper");
    s.aboveGauge = c.flag("aboveGauge");
    segs.push_back(s);
  }
}
void putHolder(text::Block& b, const Holder& h) {
  b.set("name", h.name);
  b.set("vendor", h.vendor);
  b.set("productId", h.productId);
  b.set("productLink", h.productLink);
  b.set("gaugeLength", h.gaugeLength);
  putSegments(b, "segment", h.segments);
}
void getHolder(const text::Block& b, Holder& h) {
  h.name = b.str("name");
  h.vendor = b.str("vendor");
  h.productId = b.str("productId");
  h.productLink = b.str("productLink");
  h.gaugeLength = b.num("gaugeLength");
  getSegments(b, "segment", h.segments);
}

}  // namespace

void putTool(text::Block& b, const Tool& t) {
  b.set("id", t.id);
  b.set("kind", toolKindName(t.kind));
  b.set("name", t.name);
  b.set("vendor", t.vendor);
  b.set("productId", t.productId);
  b.set("productLink", t.productLink);
  b.set("comment", t.comment);
  b.set("inch", t.inch);
  b.set("material", int(t.material));
  b.set("clockwise", t.clockwise);
  for (const Field& f : kFields) {
    if (f.real) b.set(f.name, t.*(f.real));
    else b.set(f.name, t.*(f.whole));
  }
  b.set("flipped", t.flipped);
  b.set("compensation", int(t.compensation));
  b.set("manualChange", t.manualChange);
  b.set("liveTool", t.liveTool);
  b.set("breakControl", t.breakControl);
  if (!t.profile.empty()) {
    std::vector<double> flat;
    for (const ProfilePoint& p : t.profile) { flat.push_back(p.r); flat.push_back(p.z); }
    b.set("profile", flat);
  }
  putSegments(b, "shaft", t.shaft);
  if (t.hasHolder) putHolder(b.add("holder"), t.holder);
  if (familyOf(t.kind) == ToolFamily::Turning) {
    text::Block& i = b.add("insert");
    i.set("shape", std::string(1, t.insert.shape));
    i.set("reliefAngle", t.insert.reliefAngle);
    i.set("tolerance", std::string(1, t.insert.tolerance));
    i.set("crossSection", std::string(1, t.insert.crossSection));
    i.set("inscribedCircle", t.insert.inscribedCircle);
    i.set("thickness", t.insert.thickness);
    i.set("cornerRadius", t.insert.cornerRadius);
    i.set("width", t.insert.width);
    i.set("grooveWidth", t.insert.grooveWidth);
    i.set("length", t.insert.length);
    i.set("minPitch", t.insert.minPitch);
    i.set("maxPitch", t.insert.maxPitch);
    i.set("threadProfileAngle", t.insert.threadProfileAngle);
    i.set("internalThread", t.insert.internalThread);
    i.set("tipType", t.insert.tipType);
    i.set("tipSize", t.insert.tipSize);
    text::Block& h = b.add("turnHolder");
    h.set("style", t.turnHolder.style);
    h.set("clamping", t.turnHolder.clamping);
    h.set("rightHand", t.turnHolder.rightHand);
    h.set("roundShank", t.turnHolder.roundShank);
    h.set("cuttingWidth", t.turnHolder.cuttingWidth);
    h.set("headLength", t.turnHolder.headLength);
    h.set("overallLength", t.turnHolder.overallLength);
    h.set("shankWidth", t.turnHolder.shankWidth);
    h.set("shankHeight", t.turnHolder.shankHeight);
  }
  for (const CuttingData& c : t.presets) {
    text::Block& p = b.add("preset");
    p.set("name", c.name);
    p.set("material", c.material);
    for (const CutField& f : kCutFields) p.set(f.name, c.*(f.real));
    p.set("coolant", coolantName(c.coolant));
    p.set("useStepdown", c.useStepdown);
    p.set("useStepover", c.useStepover);
    p.set("constantSurfaceSpeed", c.constantSurfaceSpeed);
    p.set("feedPerRevolution", c.feedPerRevolution);
    p.set("byQuality", c.byQuality);
    p.set("quality", c.quality);
  }
  if (!t.expressions.empty()) {
    text::Block& e = b.add("formulas");
    for (const auto& x : t.expressions) e.set(x.first, x.second);
  }
}

bool getTool(const text::Block& b, Tool& t, std::string* why) {
  Tool r;
  if (!toolKindFromName(b.str("kind"), r.kind)) return refuse(why, "Tool kind not known: " + b.str("kind"));
  r.id = b.whole("id");
  r.name = b.str("name");
  r.vendor = b.str("vendor");
  r.productId = b.str("productId");
  r.productLink = b.str("productLink");
  r.comment = b.str("comment");
  r.inch = b.flag("inch");
  const int material = b.whole("material");
  r.material = material >= 0 && material <= int(ToolMaterial::Ceramic) ? ToolMaterial(material) : ToolMaterial::Unspecified;
  r.clockwise = b.flag("clockwise", true);
  for (const Field& f : kFields) {
    if (f.real) r.*(f.real) = b.num(f.name, r.*(f.real));
    else r.*(f.whole) = b.whole(f.name, r.*(f.whole));
  }
  r.flipped = b.flag("flipped");
  const int comp = b.whole("compensation");
  r.compensation = comp >= 0 && comp <= int(CompensationPoint::InsertCentre) ? CompensationPoint(comp) : CompensationPoint::TipTangent;
  r.manualChange = b.flag("manualChange");
  r.liveTool = b.flag("liveTool");
  r.breakControl = b.flag("breakControl");
  const std::vector<double> flat = b.nums("profile");
  for (std::size_t i = 0; i + 1 < flat.size(); i += 2) r.profile.push_back({flat[i], flat[i + 1]});
  getSegments(b, "shaft", r.shaft);
  if (const text::Block* h = b.child("holder")) { r.hasHolder = true; getHolder(*h, r.holder); }
  if (const text::Block* i = b.child("insert")) {
    const std::string shape = i->str("shape"), tol = i->str("tolerance"), cross = i->str("crossSection");
    if (!shape.empty()) r.insert.shape = shape[0];
    if (!tol.empty()) r.insert.tolerance = tol[0];
    if (!cross.empty()) r.insert.crossSection = cross[0];
    r.insert.reliefAngle = i->num("reliefAngle");
    r.insert.inscribedCircle = i->num("inscribedCircle");
    r.insert.thickness = i->num("thickness");
    r.insert.cornerRadius = i->num("cornerRadius");
    r.insert.width = i->num("width");
    r.insert.grooveWidth = i->num("grooveWidth");
    r.insert.length = i->num("length");
    r.insert.minPitch = i->num("minPitch");
    r.insert.maxPitch = i->num("maxPitch");
    r.insert.threadProfileAngle = i->num("threadProfileAngle", 60);
    r.insert.internalThread = i->flag("internalThread");
    r.insert.tipType = i->whole("tipType");
    r.insert.tipSize = i->num("tipSize");
  }
  if (const text::Block* h = b.child("turnHolder")) {
    r.turnHolder.style = h->str("style");
    r.turnHolder.clamping = h->str("clamping");
    r.turnHolder.rightHand = h->flag("rightHand", true);
    r.turnHolder.roundShank = h->flag("roundShank");
    r.turnHolder.cuttingWidth = h->num("cuttingWidth");
    r.turnHolder.headLength = h->num("headLength");
    r.turnHolder.overallLength = h->num("overallLength");
    r.turnHolder.shankWidth = h->num("shankWidth");
    r.turnHolder.shankHeight = h->num("shankHeight");
  }
  for (const text::Block& p : b.blocks) {
    if (p.tag != "preset") continue;
    CuttingData c;
    c.name = p.str("name");
    c.material = p.str("material");
    for (const CutField& f : kCutFields) c.*(f.real) = p.num(f.name);
    if (!coolantFromName(p.str("coolant"), c.coolant)) return refuse(why, "Coolant not known: " + p.str("coolant"));
    c.useStepdown = p.flag("useStepdown");
    c.useStepover = p.flag("useStepover");
    c.constantSurfaceSpeed = p.flag("constantSurfaceSpeed");
    c.feedPerRevolution = p.flag("feedPerRevolution");
    c.byQuality = p.flag("byQuality");
    c.quality = p.whole("quality");
    r.presets.push_back(c);
  }
  if (const text::Block* e = b.child("formulas"))
    for (const auto& f : e->fields) r.expressions[f.first] = f.second;
  t = std::move(r);
  return true;
}

void putLibrary(text::Block& b, const ToolLibrary& lib) {
  b.set("name", lib.name);
  b.set("readOnly", lib.readOnly);
  b.set("nextId", lib.nextId);
  for (const Tool& t : lib.tools) putTool(b.add("tool"), t);
  for (const Holder& h : lib.holders) putHolder(b.add("holder"), h);
}
bool getLibrary(const text::Block& b, ToolLibrary& lib, std::string* why) {
  ToolLibrary r;
  r.name = b.str("name");
  r.readOnly = b.flag("readOnly");
  r.nextId = b.whole("nextId", 1);
  for (const text::Block& c : b.blocks) {
    if (c.tag == "tool") {
      Tool t;
      if (!getTool(c, t, why)) return false;
      r.tools.push_back(std::move(t));
    } else if (c.tag == "holder") {
      Holder h;
      getHolder(c, h);
      r.holders.push_back(std::move(h));
    }
  }
  lib = std::move(r);
  return true;
}

std::string writeTool(const Tool& t) {
  text::Block b;
  b.tag = "tool";
  putTool(b, t);
  return text::write(b);
}
bool readTool(const std::string& textIn, Tool& out, std::string* why) {
  text::Block b;
  if (!text::read(textIn, b, why)) return false;
  if (b.tag != "tool") return refuse(why, "Not a tool");
  return getTool(b, out, why);
}
std::string writeLibrary(const ToolLibrary& lib) {
  text::Block b;
  b.tag = "tools";
  putLibrary(b, lib);
  return text::write(b);
}
bool readLibrary(const std::string& textIn, ToolLibrary& out, std::string* why) {
  text::Block b;
  if (!text::read(textIn, b, why)) return false;
  if (b.tag != "tools") return refuse(why, "Not a tool library");
  return getLibrary(b, out, why);
}

}  // namespace fc::cam
