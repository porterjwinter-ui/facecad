// Round features: milling them (spiral bore, circle mill, thread mill),
// drilling them with every kind of cycle, and finding the kinds of hole a
// model has together with the operations a set of rules would make for each.

#include "CamMill2D.hpp"
#include "CamMill2DParts.hpp"

#include "Numbers.hpp"

#include <BRepAdaptor_Surface.hxx>
#include <Standard_Failure.hxx>
#include <TopAbs_Orientation.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Face.hxx>
#include <gp_Cylinder.hxx>
#include <gp_Vec.hxx>

#include <algorithm>
#include <cmath>
#include <limits>

namespace fc::cam {

using namespace m2d;

namespace {

const double kInf = std::numeric_limits<double>::infinity();
const double kSame = 1e-4;           // sizes this close are one size

Span lineSpan(const gp_Pnt& a, const gp_Pnt& b) {
  Span s;
  s.from = a; s.to = b;
  return s;
}

RoundFeature featureOf(const Hole& h, int place) {
  RoundFeature f;
  f.top = h.top;
  f.diameter = h.diameter;
  f.depth = h.depth;
  f.through = h.through;
  f.hole = place;
  return f;
}

}  // namespace

// ============================================================ round features

bool findBosses(const Model& m, const SetupGeometry& g, std::vector<RoundFeature>& out, std::string* why) {
  try {
    if (!m.body || g.model.IsNull()) { if (why) *why = "No model"; return false; }
    struct Wall { double x, y, radius, low, high, cover; RoundFeature f; };
    std::vector<Wall> walls;
    for (TopExp_Explorer x(g.model, TopAbs_FACE); x.More(); x.Next()) {
      const TopoDS_Face face = TopoDS::Face(x.Current());
      const BRepAdaptor_Surface sf(face);
      if (sf.GetType() != GeomAbs_Cylinder) continue;
      const gp_Cylinder cyl = sf.Cylinder();
      const gp_Vec dir = gp_Vec(cyl.Axis().Direction()).Transformed(g.toSetup);
      if (std::fabs(dir.Z()) < 1 - 1e-9) continue;           // only pins standing along the tool
      const double u0 = sf.FirstUParameter(), u1 = sf.LastUParameter(), v0 = sf.FirstVParameter(), v1 = sf.LastVParameter();
      // A pin's wall looks away from its axis; a hole's looks at it.
      gp_Pnt p;
      gp_Vec du, dv;
      sf.D1((u0 + u1) / 2, (v0 + v1) / 2, p, du, dv);
      gp_Vec n = du.Crossed(dv);
      if (face.Orientation() == TopAbs_REVERSED) n.Reverse();
      const gp_Vec toAxis = gp_Vec(p, cyl.Location()) - gp_Vec(cyl.Axis().Direction()) * gp_Vec(p, cyl.Location()).Dot(gp_Vec(cyl.Axis().Direction()));
      if (n.Dot(toAxis) >= 0) continue;
      const gp_Pnt a = cyl.Location().Translated(gp_Vec(cyl.Axis().Direction()) * v0).Transformed(g.toSetup);
      const gp_Pnt b = cyl.Location().Translated(gp_Vec(cyl.Axis().Direction()) * v1).Transformed(g.toSetup);
      Wall w{a.X(), a.Y(), cyl.Radius(), std::min(a.Z(), b.Z()), std::max(a.Z(), b.Z()), u1 - u0, RoundFeature()};
      w.f.named = m.body->keyOf(face, w.f.face);
      // A wall in two halves is one wall.
      bool merged = false;
      for (Wall& have : walls)
        if (std::hypot(have.x - w.x, have.y - w.y) < kSame && std::fabs(have.radius - w.radius) < kSame &&
            std::fabs(have.low - w.low) < kSame && std::fabs(have.high - w.high) < kSame) {
          have.cover += w.cover;
          merged = true;
          break;
        }
      if (!merged) walls.push_back(w);
    }
    std::vector<RoundFeature> found;
    for (Wall& w : walls) {
      if (w.cover < kTwoPi - 1e-6) continue;                  // a rounded corner, not a pin
      w.f.top = gp_Pnt(w.x, w.y, w.high);
      w.f.diameter = 2 * w.radius;
      w.f.depth = w.high - w.low;
      w.f.boss = true;
      found.push_back(w.f);
    }
    std::stable_sort(found.begin(), found.end(), [](const RoundFeature& a, const RoundFeature& b) {
      return std::fabs(a.top.X() - b.top.X()) > kSame ? a.top.X() < b.top.X() : a.top.Y() < b.top.Y() - kSame;
    });
    out.insert(out.end(), found.begin(), found.end());
    return true;
  } catch (const Standard_Failure&) {
    if (why) *why = "The model could not be read";
    return false;
  }
}

std::vector<RoundFeature> orderRound(const std::vector<RoundFeature>& f, HoleOrder order, bool reverse) {
  // The core orders holes; these are put to it as holes.
  std::vector<Hole> as(f.size());
  std::vector<int> which;
  for (std::size_t i = 0; i < f.size(); ++i) { as[i].top = f[i].top; which.push_back(int(i)); }
  std::vector<RoundFeature> out;
  for (int i : orderHoles(as, which, order, reverse)) out.push_back(f[std::size_t(i)]);
  return out;
}

double travelOf(const std::vector<RoundFeature>& f) {
  double sum = 0;
  for (std::size_t i = 0; i + 1 < f.size(); ++i) sum += f[i].top.Distance(f[i + 1].top);
  return sum;
}

bool chooseRound(const RoundSelection& s, const std::vector<Hole>& holes, const std::vector<RoundFeature>& bosses,
                 std::vector<RoundFeature>& out, std::string* why) {
  std::vector<RoundFeature> all, chosen;
  if (s.holes)
    for (std::size_t i = 0; i < holes.size(); ++i)
      if (!s.alongToolOnly || holes[i].axis.Z() < -1 + 1e-6) all.push_back(featureOf(holes[i], int(i)));
  if (s.bosses) all.insert(all.end(), bosses.begin(), bosses.end());
  std::vector<bool> taken(all.size(), false);
  auto take = [&](std::size_t i) {
    if (taken[i]) return;
    taken[i] = true;
    chosen.push_back(all[i]);
  };
  switch (s.by) {
    case RoundSelection::By::Faces: {
      // In the order picked: each wall names the feature it is a wall of.
      for (const ElementKey& key : s.faces)
        for (std::size_t i = 0; i < all.size(); ++i) {
          bool mine = all[i].boss && all[i].named && all[i].face == key;
          if (!all[i].boss)
            for (const HoleSegment& seg : holes[std::size_t(all[i].hole)].segments) mine = mine || (seg.named && seg.face == key);
          if (mine) take(i);
        }
      if (s.sameDiameter) {
        const std::vector<RoundFeature> picked = chosen;
        for (const RoundFeature& like : picked)
          for (std::size_t i = 0; i < all.size(); ++i) {
            if (all[i].boss != like.boss || std::fabs(all[i].diameter - like.diameter) > kSame) continue;
            if (s.sameDepth && (std::fabs(all[i].depth - like.depth) > kSame || all[i].through != like.through)) continue;
            if (s.sameTop && std::fabs(all[i].top.Z() - like.top.Z()) > kSame) continue;
            take(i);
          }
      }
      break;
    }
    case RoundSelection::By::DiameterRange:
      for (std::size_t i = 0; i < all.size(); ++i)
        if (all[i].diameter >= s.minimumDiameter - kSame && (s.maximumDiameter <= 0 || all[i].diameter <= s.maximumDiameter + kSame)) take(i);
      break;
    case RoundSelection::By::Points:
      for (const gp_Pnt& p : s.points) {
        RoundFeature f;
        f.top = p;
        chosen.push_back(f);
      }
      break;
  }
  if (!s.within.loops.empty()) {
    std::vector<RoundFeature> kept;
    for (const RoundFeature& f : chosen) if (inside(s.within, f.top.X(), f.top.Y())) kept.push_back(f);
    chosen = kept;
  }
  chosen = orderRound(chosen, s.order, s.reverse);
  if (s.byDepth != 0)
    std::stable_sort(chosen.begin(), chosen.end(), [&](const RoundFeature& a, const RoundFeature& b) {
      return s.byDepth > 0 ? a.top.Z() > b.top.Z() + kSame : a.top.Z() < b.top.Z() - kSame;
    });
  if (chosen.empty()) { if (why) *why = "No holes"; return false; }
  out.insert(out.end(), chosen.begin(), chosen.end());
  return true;
}

namespace m2d {

void declareRound(Declare& d, bool withBosses, bool withPoints) {
  using T = ParamType;
  d.at(ParamGroup::Geometry, "Holes");
  d.choice("selectBy", "Chosen by", withPoints ? std::vector<std::string>{"faces", "diameter range", "points"}
                                               : std::vector<std::string>{"faces", "diameter range"}, "'faces'");
  d.picks("holes", "Walls", "selectBy == 'faces'", withBosses ? "The round wall of each hole or pin" : "The wall of each hole");
  d.add("sameDiameter", "All of that diameter", T::Flag, "0", "selectBy == 'faces'", "Every hole the size of a picked one, now and later");
  d.add("sameDepth", "Same depth only", T::Flag, "0", "selectBy == 'faces' && sameDiameter");
  d.add("sameTop", "Same top only", T::Flag, "0", "selectBy == 'faces' && sameDiameter");
  d.add("minimumDiameter", "From diameter", T::Length, "0 mm", "selectBy == 'diameter range'").least = 0;
  d.add("maximumDiameter", "To diameter", T::Length, "tool_diameter * 4", "selectBy == 'diameter range'").least = 0;
  if (withBosses) d.choice("featureKind", "Take", {"holes", "pins", "both"}, "'holes'");
  if (withPoints) d.picks("points", "Points", "selectBy == 'points'", "Corners, or the centres of circles");
  d.picks("inside", "Only inside", "", "Loops that keep to the holes inside them");
  d.choice("order", "Order", {"as picked", "shortest", "inside out", "by x", "by y"}, "'shortest'");
  d.add("reverseOrder", "Reverse", T::Flag, "0");
}

bool pickedRound(const GenerateInput& in, bool withBosses, std::vector<RoundFeature>& out, std::vector<Hole>* holesOut, std::string& why) {
  const Values& v = *in.values;
  RoundSelection s;
  const std::string by = v.text("selectBy");
  s.by = by == "diameter range" ? RoundSelection::By::DiameterRange : by == "points" ? RoundSelection::By::Points : RoundSelection::By::Faces;
  const std::string kind = v.text("featureKind");
  s.holes = !withBosses || kind != "pins";
  s.bosses = withBosses && (kind == "pins" || kind == "both");
  std::vector<Hole> holes;
  std::vector<RoundFeature> bosses;
  if (s.by != RoundSelection::By::Points) {
    if (s.holes && !findHoles(*in.model, *in.geometry, v.number("tolerance", 0.01), holes, &why)) return false;
    if (s.bosses && !findBosses(*in.model, *in.geometry, bosses, &why)) return false;
  }
  for (const Selection& sel : selectionsOf(*in.job, *in.operation, "holes")) s.faces.insert(s.faces.end(), sel.keys.begin(), sel.keys.end());
  if (s.by == RoundSelection::By::Points && !pickedPlaces(in, "points", s.points, why)) return false;
  s.sameDiameter = v.flag("sameDiameter");
  s.sameDepth = v.flag("sameDepth");
  s.sameTop = v.flag("sameTop");
  s.minimumDiameter = v.number("minimumDiameter");
  s.maximumDiameter = v.number("maximumDiameter");
  if (hasPicks(in, "inside")) {
    std::vector<Contour> loops;
    if (!pickedContours(in, "inside", v.number("tolerance", 0.01), loops, why)) return false;
    for (const Contour& c : loops) if (c.closed) s.within.loops.push_back(c);
  }
  const std::string order = v.text("order");
  s.order = order == "shortest" ? HoleOrder::Shortest : order == "inside out" ? HoleOrder::InsideOut
          : order == "by x" ? HoleOrder::ByX : order == "by y" ? HoleOrder::ByY : HoleOrder::AsGiven;
  s.reverse = v.flag("reverseOrder");
  const std::string depth = v.text("depthFirst");
  s.byDepth = depth == "highest first" ? 1 : depth == "lowest first" ? -1 : 0;
  if (!chooseRound(s, holes, bosses, out, &why)) return false;
  if (holesOut) *holesOut = holes;
  return true;
}

void featureHeights(const Work& w, const RoundFeature& f, double& top, double& bottom) {
  const Values& v = *w.v;
  const bool ownTop = v.text("topFrom") == "selection" && !hasPicks(*w.in, "topPick");
  const bool ownBottom = v.text("bottomFrom") == "selection" && !hasPicks(*w.in, "bottomPick") && f.depth > 0;
  top = ownTop ? f.top.Z() + v.number("topOffset") : w.h.top;
  bottom = ownBottom ? f.top.Z() - f.depth + v.number("bottomOffset") : w.h.bottom;
}

}  // namespace m2d

// ------------------------------------------------- milling a round feature

namespace {

// What bore, circle and thread share: the circle the tool's centre runs on,
// drawn as if it ran counter-clockwise from angle 0 and then put where it
// belongs -- turned by `turn`, and mirrored when it runs clockwise.
struct Orbit {
  double cx = 0, cy = 0;
  bool   ccw = true;
  double turn = 0;
  gp_Pnt at(double x, double y, double z) const {
    const double my = ccw ? y : -y, c = std::cos(turn), s = std::sin(turn);
    return gp_Pnt(cx + x * c - my * s, cy + x * s + my * c, z);
  }
  Span arc(double x0, double y0, double z0, double x1, double y1, double z1, double ax, double ay, bool drawnCcw) const {
    Span s;
    s.from = at(x0, y0, z0); s.to = at(x1, y1, z1);
    const gp_Pnt c = at(ax, ay, 0);
    s.arc = true; s.cx = c.X(); s.cy = c.Y();
    s.ccw = drawnCcw == ccw;
    return s;
  }
};

// The radii of the passes sideways, the last at size, and whether each is a
// finishing one.
struct Sideways { double radius; bool sizing; };
std::vector<Sideways> sidewaysOf(const RoundFeature& f, const RoundSettings& s, double atSize) {
  std::vector<Sideways> out;
  std::vector<SidePass> sides = sidePasses(std::max(1, s.stepovers), s.stepover, s.finishingPasses, s.finishingStepover, s.repeat);
  for (const SidePass& p : sides) {
    const double radius = f.boss ? atSize + p.offset : atSize - p.offset;
    if (radius > 1e-6) out.push_back({radius, p.offset <= 1e-12});
  }
  return out;
}

// The way off a circle at (radius, 0), and the way onto it: an arc that
// meets it tangent, on the side away from the wall, with a straight beyond
// it for a control to switch its compensation on.
void leads(const RoundFeature& f, const RoundSettings& s, double radius, double& lead, bool& toCentre) {
  toCentre = !f.boss && s.leadToCentre;
  lead = toCentre ? radius / 2 : std::max(1e-3, f.boss ? std::max(s.leadRadius, s.toolRadius / 2) : std::min(s.leadRadius > 0 ? s.leadRadius : radius / 2, radius / 2));
}
Contour leadIn(const Orbit& o, const RoundFeature& f, const RoundSettings& s, double radius, double z, double zFrom) {
  double lead = 0;
  bool toCentre = false;
  leads(f, s, radius, lead, toCentre);
  Contour c;
  const double ax = f.boss ? radius + lead : radius - lead;
  if (toCentre) {
    c.spans.push_back(o.arc(0, 0, zFrom, radius, 0, z, ax, 0, true));
    return c;
  }
  // A hole's lead turns the way the tool goes round; a pin's the other way.
  if (s.leadLinear > 1e-9) {
    const double back = f.boss ? s.leadLinear : -s.leadLinear;
    c.spans.push_back(lineSpan(o.at(ax + back, -lead, zFrom), o.at(ax, -lead, zFrom)));
  }
  c.spans.push_back(o.arc(ax, -lead, zFrom, radius, 0, z, ax, 0, !f.boss));
  return c;
}
Contour leadOut(const Orbit& o, const RoundFeature& f, const RoundSettings& s, double radius, double z, double zTo) {
  double lead = 0;
  bool toCentre = false;
  leads(f, s, radius, lead, toCentre);
  Contour c;
  const double ax = f.boss ? radius + lead : radius - lead;
  if (toCentre) {
    c.spans.push_back(o.arc(radius, 0, z, 0, 0, zTo, ax, 0, true));
    return c;
  }
  c.spans.push_back(o.arc(radius, 0, z, ax, lead, zTo, ax, 0, !f.boss));
  if (s.leadLinear > 1e-9) {
    const double on = f.boss ? s.leadLinear : -s.leadLinear;
    c.spans.push_back(lineSpan(o.at(ax, lead, zTo), o.at(ax + on, lead, zTo)));
  }
  return c;
}

Stretch stretchOf(const Contour& path, Move::Kind kind, int compensation = 0, bool hop = false) {
  Stretch st;
  st.path = path;
  st.kind = kind;
  st.compensation = compensation;
  st.hop = hop;
  return st;
}

// A helix round an orbit from angle 0 at one height to angle 0 `turns` on at
// another, in pieces of a turn or less.
Contour helixOn(const Orbit& o, double radius, double zFrom, double zTo, double turns) {
  Contour c;
  const int n = std::max(1, int(std::ceil(turns - 1e-9)));
  for (int k = 0; k < n; ++k) {
    const double a0 = kTwoPi * turns * k / n, a1 = kTwoPi * turns * (k + 1) / n;
    c.spans.push_back(o.arc(radius * std::cos(a0), radius * std::sin(a0), zFrom + (zTo - zFrom) * k / n,
                            radius * std::cos(a1), radius * std::sin(a1), zFrom + (zTo - zFrom) * (k + 1) / n, 0, 0, true));
  }
  return c;
}

bool wallOnRight(const RoundSettings& s) { return materialOnRight(s.direction, s.clockwiseSpindle); }
// Going counter-clockwise the outside of the circle is on the right: the
// wall of a hole, and not of a pin.
bool orbitCcw(const RoundFeature& f, const RoundSettings& s) { return wallOnRight(s) != f.boss; }

int markOf(const RoundSettings& s, bool sizing) {
  return sizing ? compensationMark(s.compensation, wallOnRight(s)) : 0;
}

}  // namespace

std::vector<Stretch> boreStretches(const RoundFeature& f, const BoreSettings& s) {
  std::vector<Stretch> out;
  const double atSize = f.boss ? f.diameter / 2 + s.toolRadius + s.radialStock : f.diameter / 2 - s.toolRadius - s.radialStock;
  if (atSize <= 1e-6 || s.top - s.bottom <= 1e-9) return out;
  Orbit o;
  o.cx = f.top.X(); o.cy = f.top.Y();
  o.ccw = orbitCcw(f, s);
  for (const Sideways& side : sidewaysOf(f, s, atSize)) {
    const double pitch = s.byAngle ? kTwoPi * side.radius * std::tan(std::clamp(s.angle, 0.01, 89.0) * kDeg) : s.pitch;
    if (pitch <= 1e-9) return {};
    // Whole turns and a part, ending at angle 0 on the bottom; then once
    // round on the level, to take off the slope the helix left.
    const double turns = (s.top - s.bottom) / pitch;
    o.turn = -(o.ccw ? 1 : -1) * kTwoPi * (turns - std::floor(turns));
    Contour down = helixOn(o, side.radius, s.top, s.bottom, turns);
    const gp_Pnt bottomAt = down.spans.back().to;
    const Orbit level{o.cx, o.cy, o.ccw, std::atan2(bottomAt.Y() - o.cy, bottomAt.X() - o.cx)};
    const int mark = markOf(s, side.sizing);
    if (!f.boss && s.leadToCentre)
      out.push_back(stretchOf(Contour{{lineSpan(gp_Pnt(o.cx, o.cy, s.top), down.spans.front().from)}, false}, Move::Kind::LeadIn, mark, true));
    out.push_back(stretchOf(down, Move::Kind::Cut, mark, f.boss || !s.leadToCentre));
    out.push_back(stretchOf(helixOn(level, side.radius, s.bottom, s.bottom, 1), Move::Kind::Cut, mark));
    out.push_back(stretchOf(leadOut(level, f, s, side.radius, s.bottom, s.bottom), Move::Kind::LeadOut, mark));
  }
  return out;
}

std::vector<Stretch> circleStretches(const RoundFeature& f, const CircleSettings& s) {
  std::vector<Stretch> out;
  const double atSize = f.boss ? f.diameter / 2 + s.toolRadius + s.radialStock : f.diameter / 2 - s.toolRadius - s.radialStock;
  if (atSize <= 1e-6) return out;
  Orbit o;
  o.cx = f.top.X(); o.cy = f.top.Y();
  o.ccw = orbitCcw(f, s);
  std::vector<double> levels = s.levels;
  if (levels.empty()) levels.push_back(s.bottom);
  for (double z : levels)
    for (const Sideways& side : sidewaysOf(f, s, atSize)) {
      const int mark = markOf(s, side.sizing);
      out.push_back(stretchOf(leadIn(o, f, s, side.radius, z, z), Move::Kind::LeadIn, mark, true));
      out.push_back(stretchOf(helixOn(o, side.radius, z, z, 1), Move::Kind::Cut, mark));
      out.push_back(stretchOf(leadOut(o, f, s, side.radius, z, z), Move::Kind::LeadOut, mark));
    }
  return out;
}

std::vector<Stretch> threadStretches(const RoundFeature& f, const ThreadSettings& s) {
  std::vector<Stretch> out;
  if (s.pitch <= 1e-9 || s.top - s.bottom <= 1e-9) return out;
  // A hole is modelled at the thread's small diameter and cut out to its
  // large one; a pin the other way about.
  const double atSize = f.boss ? (f.diameter - s.threadDepth) / 2 + s.toolRadius + s.radialStock
                               : (f.diameter + s.threadDepth) / 2 - s.toolRadius - s.radialStock;
  if (atSize <= 1e-6) return out;
  Orbit o;
  o.cx = f.top.X(); o.cy = f.top.Y();
  o.ccw = orbitCcw(f, s);
  // A right-hand thread climbs as it goes round counter-clockwise, seen from
  // above: which way the tool goes round settles whether it works up or down.
  const bool up = o.ccw == s.rightHand;
  const int starts = std::max(1, s.starts), teeth = std::max(1, s.teeth);
  const double lead = starts * s.pitch, length = s.top - s.bottom;
  // A single point cuts the whole length in one run of turns. A cutter with
  // rows of teeth cuts as many threads at once as it has rows, so one turn
  // does that much of the length, and it is moved on by that much.
  const double reach = teeth * s.pitch;
  const int runs = teeth == 1 ? 1 : std::max(1, int(std::ceil(length / reach - 1e-9)));
  const double turns = teeth == 1 ? length / lead : 1;
  for (const Sideways& side : sidewaysOf(f, s, atSize)) {
    const int mark = markOf(s, side.sizing);
    for (int start = 0; start < starts; ++start) {
      o.turn = s.startAngle * kDeg + kTwoPi * start / starts;
      bool begun = false;
      for (int run = 0; run < runs; ++run) {
        const double from = up ? s.bottom + run * reach : s.top - run * reach;
        const double to = from + (up ? 1 : -1) * turns * lead;
        // The leads climb at the thread's own rate, half a turn's worth or
        // a quarter's, so that the tool is already moving with the thread
        // when it meets the wall.
        const double part = (!f.boss && s.leadToCentre ? 0.5 : 0.25) * lead * (up ? 1 : -1);
        const double before = s.helicalLeads ? from - part : from, after = s.helicalLeads ? to + part : to;
        const Contour in = leadIn(o, f, s, side.radius, from, before);
        // Between runs a hole's leads meet at its centre: straight up or
        // down there, without leaving the hole.
        if (begun && !f.boss && s.leadToCentre)
          out.push_back(stretchOf(Contour{{lineSpan(out.back().path.spans.back().to, in.spans.front().from)}, false}, Move::Kind::Link));
        out.push_back(stretchOf(in, Move::Kind::LeadIn, mark, !begun || f.boss || !s.leadToCentre));
        out.push_back(stretchOf(helixOn(o, side.radius, from, to, turns), Move::Kind::Cut, mark));
        // The helix ends where it began only after whole turns.
        Orbit end = o;
        end.turn = o.turn + (o.ccw ? 1 : -1) * kTwoPi * (turns - std::floor(turns));
        out.push_back(stretchOf(leadOut(end, f, s, side.radius, to, after), Move::Kind::LeadOut, mark));
        begun = true;
      }
    }
  }
  return out;
}

namespace m2d {

namespace {

void declareRoundPasses(Declare& d, const char* stepoverDefault) {
  using T = ParamType;
  d.at(ParamGroup::Passes, "Sideways passes");
  d.add("stepovers", "Passes", T::Count, "1", "", "Sideways, the last at size").least = 1;
  d.add("stepover", "Stepover", T::Length, stepoverDefault, "stepovers > 1").least = 0;
  d.add("repeatPass", "Repeat last pass", T::Flag, "0");
  d.choice("compensation", "Radius offset", {"in computer", "in control", "wear", "inverse wear"}, "'in computer'");
  d.at(ParamGroup::Linking, "Leads");
  d.add("leadToCentre", "Through the middle", T::Flag, "0", "", "Holes: in from the middle and out to it");
  d.add("leadRadius", "Lead radius", T::Length, "tool_diameter * 0.25", "!leadToCentre").least = 0;
  d.add("leadLinear", "Lead straight", T::Length, "0 mm", "!leadToCentre").least = 0;
}

void roundSettingsOf(const Work& w, RoundSettings& s) {
  const Values& v = *w.v;
  s.toolRadius = w.radius;
  s.direction = w.direction == CutDirection::BothWays ? CutDirection::Climb : w.direction;
  s.clockwiseSpindle = w.tool->clockwise;
  s.radialStock = w.v->flag("stockToLeave") ? v.number("radialStock") : 0;
  s.stepovers = int(v.number("stepovers", 1));
  s.stepover = v.number("stepover");
  s.finishingPasses = int(v.number("finishingPasses"));
  s.finishingStepover = v.number("finishingStepover");
  s.repeat = v.flag("repeatPass");
  s.compensation = compensationOf(v);
  s.leadToCentre = v.flag("leadToCentre");
  s.leadRadius = v.number("leadRadius");
  s.leadLinear = v.number("leadLinear");
}

// The features of a round-feature operation, and its heights standing on
// them.
bool beginRound(const GenerateInput& in, bool withBosses, Work& w, std::vector<RoundFeature>& features, std::vector<Hole>* holes, std::string& why) {
  if (!pickedRound(in, withBosses, features, holes, why)) return false;
  double lowest = kInf, highest = -kInf;
  for (const RoundFeature& f : features) {
    lowest = std::min(lowest, f.top.Z() - f.depth);
    highest = std::max(highest, f.top.Z());
  }
  return begin(in, w, &lowest, &highest, why);
}

unsigned roundShared() {
  return SharedTool | SharedOrientation | SharedHeights | SharedTolerance | SharedDirection | SharedStockToLeave | SharedRetracts;
}

void startRoundHeights(Declare& d) {
  d.start("topFrom", "'selection'");
  d.start("bottomFrom", "'selection'");
  d.start("retractFrom", "'top'");
  d.without({"axialStock"});
}

}  // namespace

StrategyDecl boreDecl() {
  using T = ParamType;
  Declare d("spiral bore", "Spiral bore", roundShared());
  startRoundHeights(d);
  declareRound(d, true, false);
  d.at(ParamGroup::Passes, "Spiral");
  d.add("byAngle", "By ramp angle", T::Flag, "0", "", "Give the slope instead of the drop per turn");
  d.add("pitch", "Drop per turn", T::Length, "tool_diameter * 0.2", "!byAngle").least = 0;
  d.add("boreAngle", "Ramp angle", T::Angle, "2", "byAngle").least = 0.01;
  declareRoundPasses(d, "tool_diameter * 0.4");
  d.at(ParamGroup::Passes, "Sideways passes");
  d.add("finishingPasses", "Finishing passes", T::Count, "0").least = 0;
  d.add("finishingStepover", "Finishing stepover", T::Length, "0.2 mm", "finishingPasses > 0").least = 0;
  return d.decl;
}

bool boreStrategy(const GenerateInput& in, Toolpath& out, std::string& why) {
  Work w;
  std::vector<RoundFeature> features;
  if (!beginRound(in, true, w, features, nullptr, why)) return false;
  BoreSettings s;
  roundSettingsOf(w, s);
  s.pitch = in.values->number("pitch");
  s.byAngle = in.values->flag("byAngle");
  s.angle = in.values->number("boreAngle", 2);
  std::vector<Stretch> all;
  for (const RoundFeature& f : features) {
    featureHeights(w, f, s.top, s.bottom);
    const std::vector<Stretch> made = boreStretches(f, s);
    if (made.empty()) return no(why, f.boss ? "Nothing to bore" : "Tool wider than hole");
    all.insert(all.end(), made.begin(), made.end());
  }
  return finish(w, all, out, why);
}

StrategyDecl circleDecl() {
  Declare d("circle mill", "Circle mill", roundShared() | SharedDepths);
  startRoundHeights(d);
  d.without({"wallTaperAngle", "depthOrder"});
  declareRound(d, true, false);
  declareRoundPasses(d, "tool_diameter * 0.95");
  return d.decl;
}

bool circleStrategy(const GenerateInput& in, Toolpath& out, std::string& why) {
  Work w;
  std::vector<RoundFeature> features;
  if (!beginRound(in, true, w, features, nullptr, why)) return false;
  CircleSettings s;
  roundSettingsOf(w, s);
  std::vector<Stretch> all;
  for (const RoundFeature& f : features) {
    featureHeights(w, f, s.top, s.bottom);
    if (s.bottom > s.top + 1e-9) return no(why, "Top below bottom");
    s.levels = depthLevels(s.top, s.bottom, w.depths);
    const std::vector<Stretch> made = circleStretches(f, s);
    if (made.empty()) return no(why, "Tool wider than hole");
    all.insert(all.end(), made.begin(), made.end());
  }
  return finish(w, all, out, why);
}

StrategyDecl threadDecl() {
  using T = ParamType;
  Declare d("thread mill", "Mill thread", roundShared());
  startRoundHeights(d);
  declareRound(d, true, false);
  d.at(ParamGroup::Passes, "Thread");
  d.choice("threadFrom", "Thread", {"typed", "design"}, "'typed'", "", "Typed here, or as the design's thread on the hole says");
  d.add("threadPitch", "Pitch", T::Length, "tool_threadPitch", "threadFrom == 'typed'").least = 0;
  d.choice("threadHand", "Hand", {"right", "left"}, "'right'", "threadFrom == 'typed'");
  d.add("threadDepth", "Thread depth on diameter", T::Length, "threadPitch * 1.0825", "",
        "Large less small diameter: for a hole drawn at its small size, a pin at its large").least = 0;
  d.add("threadStarts", "Starts", T::Count, "1", "", "Separate threads side by side").least = 1;
  d.add("startAngle", "Start angle", T::Angle, "0");
  d.add("helicalLeads", "Leads climb with the thread", T::Flag, "1");
  declareRoundPasses(d, "threadPitch * 0.2");
  d.start("leadToCentre", "1");
  return d.decl;
}

bool threadStrategy(const GenerateInput& in, Toolpath& out, std::string& why) {
  Work w;
  std::vector<RoundFeature> features;
  std::vector<Hole> holes;
  if (!beginRound(in, true, w, features, &holes, why)) return false;
  const Values& v = *in.values;
  ThreadSettings s;
  roundSettingsOf(w, s);
  s.threadDepth = v.number("threadDepth");
  s.starts = int(v.number("threadStarts", 1));
  s.startAngle = v.number("startAngle");
  s.teeth = std::max(1, in.tool->teeth);
  s.helicalLeads = v.flag("helicalLeads");
  std::vector<Stretch> all;
  for (const RoundFeature& f : features) {
    s.pitch = v.number("threadPitch");
    s.rightHand = v.text("threadHand") != "left";
    if (v.text("threadFrom") == "design") {
      // What the design recorded on this hole's wall.
      if (f.hole < 0 || !holes[std::size_t(f.hole)].threaded) return no(why, "No thread on the hole");
      s.pitch = holes[std::size_t(f.hole)].threadPitch;
      s.rightHand = holes[std::size_t(f.hole)].rightHand;
    }
    if (s.pitch <= 0) return no(why, "No pitch");
    featureHeights(w, f, s.top, s.bottom);
    const std::vector<Stretch> made = threadStretches(f, s);
    if (made.empty()) return no(why, "Tool wider than hole");
    all.insert(all.end(), made.begin(), made.end());
  }
  return finish(w, all, out, why);
}

}  // namespace m2d

// ================================================================== drilling

namespace {

struct CycleName { DrillCycle cycle; const char* name; };
const CycleName kCycles[] = {
  {DrillCycle::Drill, "drill"},                {DrillCycle::CounterboreDwell, "counterbore"},
  {DrillCycle::ChipBreak, "chip break"},       {DrillCycle::DeepPeck, "deep peck"},
  {DrillCycle::BreakThrough, "break through"}, {DrillCycle::GuidedDeep, "guided deep"},
  {DrillCycle::Tap, "tap"},                    {DrillCycle::TapLeft, "tap left"},
  {DrillCycle::TapRight, "tap right"},         {DrillCycle::TapChipBreak, "tap chip break"},
  {DrillCycle::Ream, "ream"},                  {DrillCycle::BoreDwell, "bore"},
  {DrillCycle::StopBore, "stop bore"},         {DrillCycle::FineBore, "fine bore"},
  {DrillCycle::BackBore, "back bore"},         {DrillCycle::CirclePocket, "circle pocket"},
  {DrillCycle::BoreMill, "bore mill"},         {DrillCycle::ThreadMill, "thread mill"},
  {DrillCycle::Custom, "custom"},
};

bool pecks(DrillCycle c) {
  return c == DrillCycle::ChipBreak || c == DrillCycle::DeepPeck || c == DrillCycle::TapChipBreak;
}
bool milled(DrillCycle c) {
  return c == DrillCycle::CirclePocket || c == DrillCycle::BoreMill || c == DrillCycle::ThreadMill || c == DrillCycle::Custom;
}

void put(std::string& text, const char* key, double value) {
  text += " ";
  text += key;
  text += "=";
  text += fc::numberText(value);
}

Move moveTo(Move::Kind kind, double x, double y, double z, double feed = 0) {
  Move m;
  m.kind = kind;
  m.to = gp_Pnt(x, y, z);
  m.feed = feed;
  return m;
}

}  // namespace

const char* drillCycleName(DrillCycle c) {
  for (const CycleName& n : kCycles) if (n.cycle == c) return n.name;
  return "drill";
}
bool drillCycleFromName(const std::string& name, DrillCycle& out) {
  for (const CycleName& n : kCycles) if (name == n.name) { out = n.cycle; return true; }
  return false;
}

std::vector<double> peckDepths(double depth, double peck, double reduction, double least) {
  std::vector<double> bites;
  if (depth <= 1e-9) return bites;
  if (peck <= 1e-9) { bites.push_back(depth); return bites; }
  double left = depth, bite = peck;
  const double floor = least > 1e-9 ? least : peck * 0.1;      // a bite never shrinks to nothing
  while (left > 1e-9) {
    const double take = std::min(bite, left);
    bites.push_back(take);
    left -= take;
    bite = std::max(floor, bite - std::max(0.0, reduction));
  }
  return bites;
}

bool drillCycles(const std::vector<RoundFeature>& holes, const DrillSettings& s, std::vector<HoleCycle>& out, std::string* why) {
  auto refuse = [&](const char* reason) { if (why) *why = reason; return false; };
  for (const RoundFeature& f : holes) {
    HoleCycle c;
    c.cycle = s.cycle == DrillCycle::Tap ? (s.toolRightHand ? DrillCycle::TapRight : DrillCycle::TapLeft) : s.cycle;
    c.top = f.top.Z();
    c.at = gp_Pnt(f.top.X(), f.top.Y(), c.top + std::max(0.0, s.feedAbove));
    c.bottom = s.depthFromHole && f.depth > 0 ? c.top - f.depth : s.bottom;
    // To the drill's full diameter, not its point, and on through.
    if (s.tipThrough) c.bottom -= s.tipLength + s.breakThrough;
    if (c.bottom >= c.top - 1e-9) return refuse("Top below bottom");
    c.clearance = s.clearance; c.retract = std::max(s.retract, c.at.Z());
    c.feed = s.feed; c.retractFeed = s.retractFeed;
    c.speed = s.spindleSpeed;
    const bool taps = c.cycle == DrillCycle::TapLeft || c.cycle == DrillCycle::TapRight || c.cycle == DrillCycle::TapChipBreak;
    if (taps) {
      if (s.pitch <= 0) return refuse("No pitch");
      c.pitch = s.pitch;
      c.leftHand = c.cycle == DrillCycle::TapLeft || (c.cycle == DrillCycle::TapChipBreak && !s.toolRightHand);
      // A tap is fed at its pitch for every turn, whatever feed was typed.
      if (s.spindleSpeed > 0) c.feed = s.pitch * s.spindleSpeed;
    }
    const bool dwells = c.cycle == DrillCycle::CounterboreDwell || c.cycle == DrillCycle::BoreDwell || c.cycle == DrillCycle::ChipBreak ||
                        c.cycle == DrillCycle::DeepPeck || c.cycle == DrillCycle::FineBore || c.cycle == DrillCycle::GuidedDeep ||
                        c.cycle == DrillCycle::BackBore || c.cycle == DrillCycle::StopBore;
    c.dwell = dwells ? std::max(0.0, s.dwell) : 0;
    const double depth = c.at.Z() - c.bottom;
    if (pecks(c.cycle)) {
      double z = c.at.Z(), since = 0;
      const std::vector<double> bites = peckDepths(depth, s.peck, s.peckReduction, s.minimumPeck);
      for (std::size_t i = 0; i < bites.size(); ++i) {
        z = i + 1 == bites.size() ? c.bottom : z - bites[i];
        c.bites.push_back(z);
        if (i + 1 == bites.size()) break;
        since += bites[i];
        // Deep pecking comes right out every time; chip breaking only once
        // it has gone the accumulated depth since it last did.
        bool full = c.cycle == DrillCycle::DeepPeck;
        if (c.cycle == DrillCycle::ChipBreak && s.accumulated > 0 && since >= s.accumulated - 1e-9) full = true;
        if (full) since = 0;
        c.fullRetract.push_back(full);
      }
      c.chipBreak = s.chipBreak;
    } else {
      c.bites.push_back(c.bottom);
    }
    if (c.cycle == DrillCycle::BreakThrough) {
      c.slowFrom = std::min(c.at.Z(), c.bottom + std::max(0.0, s.breakDistance));
      c.slowFeed = s.breakFeed > 0 ? s.breakFeed : s.feed;
      c.slowSpeed = s.breakSpeed;
    }
    if (c.cycle == DrillCycle::GuidedDeep) {
      c.pilotTo = std::max(c.bottom, c.top - std::max(0.0, s.pilotDepth));
      c.positionFeed = s.positionFeed > 0 ? s.positionFeed : s.feed;
      c.positionSpeed = s.positionSpeed;
      c.stopSpindleEntering = s.stopSpindleEntering;
    }
    c.shift = c.cycle == DrillCycle::FineBore || c.cycle == DrillCycle::BackBore ? s.shift : 0;
    if (c.cycle == DrillCycle::BackBore) c.backTo = std::min(c.top, c.bottom + std::max(0.0, s.backDepth));
    // Does one of the core's cycles say all of it? A pecking cycle does
    // only while its bites are all one size and none is singled out.
    bool evenBites = true;
    for (std::size_t i = 0; i + 2 < c.bites.size(); ++i)
      evenBites = evenBites && std::fabs((c.bites[i] - c.bites[i + 1]) - (c.at.Z() - c.bites[0])) < 1e-9;
    bool anyFull = false;
    for (bool b : c.fullRetract) anyFull = anyFull || b;
    switch (c.cycle) {
      case DrillCycle::Drill: case DrillCycle::CounterboreDwell: case DrillCycle::TapLeft: case DrillCycle::TapRight:
      case DrillCycle::Ream: case DrillCycle::BoreDwell: case DrillCycle::FineBore: c.canned = true; break;
      case DrillCycle::ChipBreak: c.canned = evenBites && !anyFull; break;
      case DrillCycle::DeepPeck: c.canned = evenBites; break;
      default: c.canned = false; break;
    }
    // All of it in words, for a post that has the cycle.
    c.text = std::string("cycle ") + drillCycleName(c.cycle);
    put(c.text, "x", c.at.X()); put(c.text, "y", c.at.Y()); put(c.text, "from", c.at.Z());
    put(c.text, "top", c.top); put(c.text, "bottom", c.bottom); put(c.text, "retract", c.retract);
    put(c.text, "feed", c.feed);
    if (c.retractFeed > 0) put(c.text, "retractFeed", c.retractFeed);
    if (c.dwell > 0) put(c.text, "dwell", c.dwell);
    if (pecks(c.cycle)) {
      put(c.text, "peck", s.peck);
      if (s.peckReduction > 0) put(c.text, "peckReduction", s.peckReduction);
      if (s.minimumPeck > 0) put(c.text, "minimumPeck", s.minimumPeck);
      if (s.accumulated > 0) put(c.text, "accumulated", s.accumulated);
      put(c.text, "chipBreak", c.chipBreak);
      put(c.text, "bites", double(c.bites.size()));
    }
    if (c.cycle == DrillCycle::BreakThrough) { put(c.text, "slowFrom", c.slowFrom); put(c.text, "slowFeed", c.slowFeed); put(c.text, "slowSpeed", c.slowSpeed); }
    if (c.cycle == DrillCycle::GuidedDeep) {
      put(c.text, "pilotTo", c.pilotTo); put(c.text, "positionFeed", c.positionFeed); put(c.text, "positionSpeed", c.positionSpeed);
      put(c.text, "stopSpindle", c.stopSpindleEntering ? 1 : 0); put(c.text, "dwellDepth", s.dwellDepth);
    }
    if (taps) { put(c.text, "pitch", c.pitch); c.text += c.leftHand ? " hand=left" : " hand=right"; }
    if (c.shift != 0) put(c.text, "shift", c.shift);
    if (c.cycle == DrillCycle::BackBore) put(c.text, "backTo", c.backTo);
    if (c.cycle == DrillCycle::CirclePocket || c.cycle == DrillCycle::BoreMill || c.cycle == DrillCycle::ThreadMill) {
      put(c.text, "diameter", s.cycleDiameter > 0 ? s.cycleDiameter : f.diameter);
      if (c.cycle != DrillCycle::ThreadMill) {
        put(c.text, "stepover", s.cycleStepover); put(c.text, "step", s.cycleStep); put(c.text, "stock", s.cycleStock);
        put(c.text, "repeat", s.cycleRepeat ? 1 : 0);
      }
      if (c.cycle != DrillCycle::CirclePocket) put(c.text, "pitch", s.cyclePitch);
      c.text += s.cycleClimb ? " direction=climb" : " direction=conventional";
      if (c.cycle == DrillCycle::ThreadMill) c.text += s.threadRightHand ? " hand=right" : " hand=left";
    }
    if (c.cycle == DrillCycle::Custom && !s.custom.empty()) c.text += " " + s.custom;
    out.push_back(c);
  }
  return true;
}

Toolpath drillPath(const std::vector<HoleCycle>& cycles) {
  Toolpath path;
  if (cycles.empty()) return path;
  auto marker = [&](const std::string& text, const gp_Pnt& at) {
    Move m;
    m.kind = Move::Kind::Marker;
    m.to = at;
    m.text = text;
    path.moves.push_back(m);
  };
  auto spindle = [&](double speed, const gp_Pnt& at) {
    Move m;
    m.kind = Move::Kind::Spindle;
    m.to = at;
    m.value = speed;
    path.moves.push_back(m);
  };
  path.moves.push_back(moveTo(Move::Kind::Rapid, cycles.front().at.X(), cycles.front().at.Y(), cycles.front().clearance));
  for (const HoleCycle& c : cycles) {
    const double x = c.at.X(), y = c.at.Y(), start = c.at.Z();
    const double turning = c.leftHand ? -c.speed : c.speed;
    auto go = [&](Move::Kind kind, double z, double feed = 0, double dx = 0) { path.moves.push_back(moveTo(kind, x + dx, y, z, feed)); };
    auto wait = [&]() {
      if (c.dwell <= 0) return;
      Move m = moveTo(Move::Kind::Dwell, x, y, c.bottom);
      m.value = c.dwell;
      path.moves.push_back(m);
    };
    marker(c.text, c.at);
    if (c.canned) {
      Cycle k;
      switch (c.cycle) {
        case DrillCycle::CounterboreDwell: k.kind = Cycle::Kind::DrillDwell; break;
        case DrillCycle::ChipBreak: k.kind = Cycle::Kind::ChipBreak; break;
        case DrillCycle::DeepPeck: k.kind = Cycle::Kind::DeepPeck; break;
        case DrillCycle::TapLeft: case DrillCycle::TapRight: k.kind = Cycle::Kind::Tap; break;
        case DrillCycle::Ream: k.kind = Cycle::Kind::Ream; break;
        case DrillCycle::BoreDwell: k.kind = Cycle::Kind::BoreDwell; break;
        case DrillCycle::FineBore: k.kind = Cycle::Kind::FineBore; break;
        default: k.kind = Cycle::Kind::Drill; break;
      }
      k.at = c.at;
      k.clearance = c.retract;
      k.bottom = c.bottom;
      k.feed = c.feed; k.retractFeed = c.retractFeed;
      k.peck = c.bites.size() > 1 ? start - c.bites.front() : 0;
      k.chipBreak = c.chipBreak;
      k.dwell = c.dwell;
      k.pitch = c.pitch;
      k.shift = c.shift;
      Move m = moveTo(Move::Kind::Cycle, x, y, start);
      m.cycle = int(path.cycles.size());
      path.cycles.push_back(k);
      path.moves.push_back(m);
      continue;
    }
    go(Move::Kind::Rapid, c.retract);
    if (milled(c.cycle)) {
      // The control does the milling: it is told where, and the marker has
      // told it what.
      go(Move::Kind::Rapid, start);
      marker("cycle end", c.at);
      continue;
    }
    const double out = c.retractFeed > 0 ? c.retractFeed : 0;      // 0: at rapid
    auto leave = [&](double from) {
      if (out > 0) go(Move::Kind::Plunge, start, out); else go(Move::Kind::Rapid, start);
      (void)from;
    };
    switch (c.cycle) {
      case DrillCycle::BreakThrough:
        go(Move::Kind::Rapid, start);
        go(Move::Kind::Plunge, c.slowFrom, c.feed);
        if (c.slowSpeed > 0) spindle(c.slowSpeed, gp_Pnt(x, y, c.slowFrom));
        go(Move::Kind::Plunge, c.bottom, c.slowFeed);
        leave(c.bottom);
        if (c.slowSpeed > 0) spindle(c.speed, c.at);
        break;
      case DrillCycle::GuidedDeep:
        // Into the pilot hole slowly, turning slowly or not at all, so the
        // long drill does not whip; up to speed once it is guided.
        go(Move::Kind::Rapid, start);
        spindle(c.stopSpindleEntering ? 0 : c.positionSpeed, c.at);
        go(Move::Kind::Plunge, c.pilotTo, c.positionFeed);
        spindle(c.speed, gp_Pnt(x, y, c.pilotTo));
        go(Move::Kind::Plunge, c.bottom, c.feed);
        wait();
        spindle(c.stopSpindleEntering ? 0 : c.positionSpeed, gp_Pnt(x, y, c.bottom));
        go(Move::Kind::Plunge, start, c.positionFeed);
        spindle(c.speed, c.at);
        break;
      case DrillCycle::StopBore:
        go(Move::Kind::Rapid, start);
        go(Move::Kind::Plunge, c.bottom, c.feed);
        wait();
        spindle(0, gp_Pnt(x, y, c.bottom));
        go(Move::Kind::Rapid, start);
        spindle(c.speed, c.at);
        break;
      case DrillCycle::BackBore:
        // Stopped and stepped aside to pass down the hole, back on centre
        // beyond it, and cutting on the way up.
        spindle(0, c.at);
        go(Move::Kind::Rapid, start, 0, c.shift);
        go(Move::Kind::Rapid, c.bottom, 0, c.shift);
        go(Move::Kind::Rapid, c.bottom);
        spindle(c.speed, gp_Pnt(x, y, c.bottom));
        go(Move::Kind::Plunge, c.backTo, c.feed);
        wait();
        go(Move::Kind::Plunge, c.bottom, c.feed);
        spindle(0, gp_Pnt(x, y, c.bottom));
        go(Move::Kind::Rapid, c.bottom, 0, c.shift);
        go(Move::Kind::Rapid, start, 0, c.shift);
        go(Move::Kind::Rapid, start);
        spindle(c.speed, c.at);
        break;
      case DrillCycle::TapChipBreak: {
        // In a bite, back a little with the spindle reversed, in again.
        go(Move::Kind::Rapid, start);
        for (std::size_t i = 0; i < c.bites.size(); ++i) {
          go(Move::Kind::Plunge, c.bites[i], c.feed);
          if (i + 1 == c.bites.size()) break;
          spindle(-turning, gp_Pnt(x, y, c.bites[i]));
          go(Move::Kind::Plunge, std::min(start, c.bites[i] + c.chipBreak), c.feed);
          spindle(turning, gp_Pnt(x, y, c.bites[i]));
        }
        spindle(-turning, gp_Pnt(x, y, c.bottom));
        go(Move::Kind::Plunge, start, c.feed);
        spindle(turning, c.at);
        break;
      }
      default: {
        // Pecking the core's cycles cannot say: bites that shrink, or some
        // of them right out and others not.
        go(Move::Kind::Rapid, start);
        for (std::size_t i = 0; i < c.bites.size(); ++i) {
          go(Move::Kind::Plunge, c.bites[i], c.feed);
          if (i + 1 == c.bites.size()) break;
          if (c.fullRetract[i]) {
            go(Move::Kind::Rapid, start);
            go(Move::Kind::Rapid, std::min(start, c.bites[i] + c.chipBreak));
          } else if (c.chipBreak > 0) {
            go(Move::Kind::Rapid, std::min(start, c.bites[i] + c.chipBreak));
          }
        }
        wait();
        leave(c.bottom);
        break;
      }
    }
    go(Move::Kind::Rapid, c.retract);
    marker("cycle end", c.at);
  }
  path.moves.push_back(moveTo(Move::Kind::Rapid, cycles.back().at.X(), cycles.back().at.Y(), cycles.back().clearance));
  return path;
}

namespace m2d {

StrategyDecl drillDecl() {
  using T = ParamType;
  Declare d("drill", "Drill", SharedTool | SharedOrientation | SharedHeights | SharedRetracts);
  d.without({"keepToolDown", "maxStayDown", "liftHeight", "allowRapidRetract", "retraction", "preserveOrder",
             "feedLeadIn", "feedLeadOut", "feedRamp", "feedTransition", "rampSpindleSpeed"});
  d.start("topFrom", "'selection'");
  d.start("bottomFrom", "'selection'");
  d.start("retractFrom", "'top'");
  d.start("feedOffset", "2 mm");
  d.at(ParamGroup::Tool, "Speeds and feeds");
  d.add("retractFeed", "Retract feed", T::Feed, "0 mm", "", "0: at rapid").least = 0;
  d.add("feedPerTurn", "Feeds per turn", T::Flag, "0", "", "Feeds are typed as distance a turn");
  declareRound(d, false, true);
  d.choice("depthFirst", "By height", {"none", "highest first", "lowest first"}, "'none'");
  d.at(ParamGroup::Heights, "Bottom");
  d.add("tipThrough", "Depth to full diameter", T::Flag, "0", "", "Measure the depth to where the drill is its full size, not to its point");
  d.add("breakThrough", "And beyond by", T::Length, "0 mm", "tipThrough").least = 0;
  d.at(ParamGroup::Passes, "Cycle");
  std::vector<std::string> names;
  for (const CycleName& n : kCycles) names.emplace_back(n.name);
  d.choice("cycle", "Cycle", names, "tool_type == 'tap right hand' || tool_type == 'tap left hand' ? 'tap' : tool_type == 'reamer' ? 'ream' : tool_type == 'boring bar' ? 'bore' : 'drill'",
           "", "What the tool does in each hole");
  const char* pecking = "cycle == 'chip break' || cycle == 'deep peck' || cycle == 'tap chip break'";
  const char* drilling = "cycle == 'chip break' || cycle == 'deep peck'";
  d.add("dwell", "Dwell", T::Time, "0",
        "cycle == 'counterbore' || cycle == 'bore' || cycle == 'chip break' || cycle == 'deep peck' || cycle == 'fine bore' || cycle == 'guided deep' || cycle == 'back bore' || cycle == 'stop bore'",
        "Seconds at the bottom").least = 0;
  d.add("peck", "Bite", T::Length, "tool_diameter", pecking, "Depth of each bite").least = 0;
  d.add("peckReduction", "Less each bite", T::Length, "0 mm", drilling).least = 0;
  d.add("minimumPeck", "Smallest bite", T::Length, "tool_diameter * 0.25", "(cycle == 'chip break' || cycle == 'deep peck') && peckReduction > 0").least = 0;
  d.add("accumulatedPeck", "Right out after", T::Length, "0 mm", "cycle == 'chip break'", "Depth drilled before a full retract; 0: never").least = 0;
  d.add("chipBreak", "Back off", T::Length, "0.5 mm", pecking).least = 0;
  d.add("breakDistance", "Slow for the last", T::Length, "1 mm", "cycle == 'break through'").least = 0;
  d.add("breakFeed", "Slow feed", T::Feed, "feedPlunge / 2", "cycle == 'break through'").least = 0;
  d.add("breakSpeed", "Slow speed", T::Speed, "0", "cycle == 'break through'", "0: unchanged").least = 0;
  d.add("pilotDepth", "Pilot hole depth", T::Length, "tool_diameter * 2", "cycle == 'guided deep'").least = 0;
  d.add("positionFeed", "Entering feed", T::Feed, "feedPlunge / 2", "cycle == 'guided deep'").least = 0;
  d.add("positionSpeed", "Entering speed", T::Speed, "spindleSpeed / 4", "cycle == 'guided deep'").least = 0;
  d.add("stopSpindleEntering", "Enter stopped", T::Flag, "0", "cycle == 'guided deep'");
  d.add("dwellDepth", "Dwell below top by", T::Length, "0 mm", "cycle == 'guided deep'").least = 0;
  d.add("threadPitch", "Pitch", T::Length, "tool_threadPitch", "cycle == 'tap' || cycle == 'tap left' || cycle == 'tap right' || cycle == 'tap chip break'").least = 0;
  d.add("shift", "Step off wall", T::Length, "0.2 mm", "cycle == 'fine bore' || cycle == 'back bore'").least = 0;
  d.add("backDepth", "Cut up by", T::Length, "2 mm", "cycle == 'back bore'").least = 0;
  const char* mills = "cycle == 'circle pocket' || cycle == 'bore mill' || cycle == 'thread mill'";
  d.add("cycleDiameter", "Diameter", T::Length, "0 mm", mills, "0: the hole's own").least = 0;
  d.add("cycleStepover", "Stepover", T::Length, "tool_diameter * 0.5", "cycle == 'circle pocket' || cycle == 'bore mill'").least = 0;
  d.add("cycleStep", "Depth per step", T::Length, "tool_diameter", "cycle == 'circle pocket' || cycle == 'bore mill'").least = 0;
  d.add("cyclePitch", "Pitch", T::Length, "1 mm", "cycle == 'bore mill' || cycle == 'thread mill'").least = 0;
  d.add("cycleStock", "Leave on wall", T::Length, "0 mm", "cycle == 'circle pocket' || cycle == 'bore mill'");
  d.add("cycleRepeat", "Repeat pass", T::Flag, "0", "cycle == 'circle pocket' || cycle == 'bore mill'");
  d.choice("cycleDirection", "Direction", {"climb", "conventional"}, "'climb'", mills);
  d.choice("cycleHand", "Hand", {"right", "left"}, "'right'", "cycle == 'thread mill'");
  d.add("customText", "Passed on", T::Text, "", "cycle == 'custom'", "Handed to the machine's own cycle as it stands");
  return d.decl;
}

bool drillStrategy(const GenerateInput& in, Toolpath& out, std::string& why) {
  Work w;
  std::vector<RoundFeature> features;
  if (!beginRound(in, false, w, features, nullptr, why)) return false;
  const Values& v = *in.values;
  DrillSettings s;
  if (!drillCycleFromName(v.text("cycle"), s.cycle)) return no(why, "No such cycle");
  s.clearance = w.h.clearance;
  s.retract = w.h.retract;
  s.feedAbove = w.h.feedOff ? 0 : std::max(0.0, w.h.feed - w.h.top);
  s.depthFromHole = true;
  s.tipThrough = v.flag("tipThrough");
  s.breakThrough = v.number("breakThrough");
  s.tipLength = heightForRadius(w.outline, w.radius);        // how far up its point a drill reaches its size
  s.spindleSpeed = v.number("spindleSpeed");
  // Typed a turn, feeds are worth that times the speed.
  const double perTurn = v.flag("feedPerTurn") ? s.spindleSpeed : 1;
  s.feed = v.number("feedPlunge") * perTurn;
  s.retractFeed = v.number("retractFeed") * perTurn;
  s.dwell = v.number("dwell");
  s.peck = v.number("peck");
  s.peckReduction = v.number("peckReduction");
  s.minimumPeck = v.number("minimumPeck");
  s.accumulated = v.number("accumulatedPeck");
  s.chipBreak = v.number("chipBreak");
  s.breakDistance = v.number("breakDistance");
  s.breakFeed = v.number("breakFeed");
  s.breakSpeed = v.number("breakSpeed");
  s.pilotDepth = v.number("pilotDepth");
  s.positionFeed = v.number("positionFeed");
  s.positionSpeed = v.number("positionSpeed");
  s.stopSpindleEntering = v.flag("stopSpindleEntering");
  s.dwellDepth = v.number("dwellDepth");
  s.pitch = v.number("threadPitch");
  s.toolRightHand = in.tool->kind != ToolKind::TapLeft && in.tool->clockwise;
  s.shift = v.number("shift");
  s.backDepth = v.number("backDepth");
  s.cycleDiameter = v.number("cycleDiameter");
  s.cycleStepover = v.number("cycleStepover");
  s.cyclePitch = v.number("cyclePitch");
  s.cycleStock = v.number("cycleStock");
  s.cycleStep = v.number("cycleStep");
  s.cycleClimb = v.text("cycleDirection") != "conventional";
  s.cycleRepeat = v.flag("cycleRepeat");
  s.threadRightHand = v.text("cycleHand") != "left";
  s.custom = v.text("customText");
  // Each hole between its own top and bottom, where the heights stand on
  // the holes themselves.
  std::vector<RoundFeature> placed;
  for (RoundFeature f : features) {
    double top = 0, bottom = 0;
    featureHeights(w, f, top, bottom);
    if (bottom > top - 1e-9) return no(why, "Top below bottom");
    f.top.SetZ(top);
    f.depth = top - bottom;
    placed.push_back(f);
  }
  std::vector<HoleCycle> cycles;
  if (!drillCycles(placed, s, cycles, &why)) return false;
  out = drillPath(cycles);
  polish(w, out);
  return true;
}

}  // namespace m2d

// ============================================================ hole recognition

namespace {

// What a hole's steps make of it, read off the steps again: after a step has
// been taken away or the hole turned over, the rest must agree with them.
void describe(Hole& h) {
  h.counterboreDiameter = h.counterboreDepth = h.countersinkDiameter = h.countersinkAngle = h.tipAngle = 0;
  double narrow = kInf, narrowCone = kInf;
  for (const HoleSegment& s : h.segments) {
    if (!s.cone) narrow = std::min(narrow, s.topDiameter);
    else narrowCone = std::min(narrowCone, std::max(0.0, std::min(s.topDiameter, s.bottomDiameter)));
  }
  h.diameter = std::isfinite(narrow) ? narrow : std::isfinite(narrowCone) ? narrowCone : 0;
  if (h.segments.empty()) return;
  const HoleSegment& first = h.segments.front();
  const HoleSegment& last = h.segments.back();
  if (!first.cone && first.topDiameter > h.diameter + kSame) { h.counterboreDiameter = first.topDiameter; h.counterboreDepth = first.to; }
  if (first.cone && first.topDiameter > first.bottomDiameter + kSame && first.to > first.from) {
    h.countersinkDiameter = first.topDiameter;
    h.countersinkAngle = 2 * std::atan((first.topDiameter - first.bottomDiameter) / 2 / (first.to - first.from)) / kDeg;
  }
  if (last.cone && last.bottomDiameter < 1e-6 && last.to > last.from)
    h.tipAngle = 2 * std::atan(last.topDiameter / 2 / (last.to - last.from)) / kDeg;
}

bool sameSteps(const Hole& a, const Hole& b, double within) {
  if (a.segments.size() != b.segments.size() || a.through != b.through || a.threaded != b.threaded) return false;
  if (std::fabs(a.depth - b.depth) > within || std::fabs(a.tipAngle - b.tipAngle) > 0.01) return false;
  if (a.threaded && (std::fabs(a.threadPitch - b.threadPitch) > within || std::fabs(a.threadDiameter - b.threadDiameter) > within || a.rightHand != b.rightHand)) return false;
  for (std::size_t i = 0; i < a.segments.size(); ++i) {
    const HoleSegment& s = a.segments[i];
    const HoleSegment& t = b.segments[i];
    if (s.cone != t.cone || std::fabs(s.topDiameter - t.topDiameter) > within || std::fabs(s.bottomDiameter - t.bottomDiameter) > within ||
        std::fabs(s.from - t.from) > within || std::fabs(s.to - t.to) > within) return false;
  }
  return true;
}

// A hole cut down to the steps between two depths, measured from its top.
Hole between(const Hole& h, double from, double to) {
  Hole out = h;
  out.segments.clear();
  for (HoleSegment s : h.segments) {
    const double a = std::max(s.from, from), b = std::min(s.to, to);
    if (b - a <= 1e-9) continue;
    // A cone cut short is a shorter cone, its ends where the cut falls.
    const double span = s.to - s.from;
    const double topD = s.topDiameter + (s.bottomDiameter - s.topDiameter) * (a - s.from) / span;
    const double bottomD = s.topDiameter + (s.bottomDiameter - s.topDiameter) * (b - s.from) / span;
    s.topDiameter = topD; s.bottomDiameter = bottomD;
    s.from = a - from; s.to = b - from;
    out.segments.push_back(s);
  }
  out.top = h.top.Translated(gp_Vec(h.axis) * from);
  out.depth = to - from;
  describe(out);
  return out;
}

int stageOf(HoleAction a) {
  switch (a) {
    case HoleAction::Spot: return 0;
    case HoleAction::Drill: return 1;
    case HoleAction::Counterbore: return 2;
    case HoleAction::Bore: return 3;
    case HoleAction::Ream: return 4;
    case HoleAction::Countersink: return 5;
    case HoleAction::Tap: return 6;
  }
  return 7;
}

}  // namespace

std::vector<HoleKind> recogniseHoles(const std::vector<Hole>& holes, const RecogniseSettings& s) {
  std::vector<HoleKind> kinds;
  for (std::size_t i = 0; i < holes.size(); ++i) {
    const Hole& h = holes[i];
    if (s.maximumDiameter > 0 && h.diameter > s.maximumDiameter + s.within) continue;
    // How far the hole leans from the tool: an axis pointing straight down
    // into the work is 0.
    const double lean = std::acos(std::clamp(-h.axis.Z(), -1.0, 1.0)) / kDeg;
    if (!s.anyDirection) {
      const bool ranged = s.minimumAngle > 0 || s.maximumAngle > 0;
      if (ranged ? (lean < s.minimumAngle - 1e-6 || lean > s.maximumAngle + 1e-6) : lean > 1e-3) continue;
    }
    bool placed = false;
    for (HoleKind& k : kinds)
      if (sameSteps(holes[std::size_t(k.holes.front())], h, s.within)) { k.holes.push_back(int(i)); placed = true; break; }
    if (placed) continue;
    HoleKind k;
    k.segments = h.segments;
    k.diameter = h.diameter; k.depth = h.depth;
    k.through = h.through; k.tipAngle = h.tipAngle;
    k.threaded = h.threaded; k.threadPitch = h.threadPitch; k.threadDiameter = h.threadDiameter; k.rightHand = h.rightHand;
    k.holes.push_back(int(i));
    kinds.push_back(k);
  }
  std::stable_sort(kinds.begin(), kinds.end(), [](const HoleKind& a, const HoleKind& b) {
    return std::fabs(a.diameter - b.diameter) > kSame ? a.diameter < b.diameter : a.depth < b.depth - kSame;
  });
  return kinds;
}

Hole flipped(const Hole& h) {
  Hole out = h;
  out.top = h.top.Translated(gp_Vec(h.axis) * h.depth);
  out.axis = h.axis.Reversed();
  out.segments.clear();
  for (auto it = h.segments.rbegin(); it != h.segments.rend(); ++it) {
    HoleSegment s = *it;
    std::swap(s.topDiameter, s.bottomDiameter);
    s.from = h.depth - it->to;
    s.to = h.depth - it->from;
    out.segments.push_back(s);
  }
  describe(out);
  return out;
}

std::vector<Hole> split(const Hole& h) {
  if (!h.through) return {h};
  return {between(h, 0, h.depth / 2), between(flipped(h), 0, h.depth / 2)};
}

Hole withoutTop(const Hole& h) {
  if (h.segments.size() < 2) return h;
  return between(h, h.segments.front().to, h.depth);
}

Hole withoutBottom(const Hole& h) {
  if (h.segments.size() < 2) return h;
  Hole out = between(h, 0, h.segments.back().from);
  out.through = false;               // what is left ends on the step that was taken away
  return out;
}

std::vector<Hole> exploded(const Hole& h) {
  std::vector<Hole> out;
  for (const HoleSegment& s : h.segments) {
    Hole one = between(h, s.from, s.to);
    one.through = h.through && &s == &h.segments.back();
    out.push_back(one);
  }
  return out;
}

const char* holeActionName(HoleAction a) {
  switch (a) {
    case HoleAction::Spot: return "spot";
    case HoleAction::Drill: return "drill";
    case HoleAction::Counterbore: return "counterbore";
    case HoleAction::Bore: return "bore";
    case HoleAction::Tap: return "tap";
    case HoleAction::Ream: return "ream";
    case HoleAction::Countersink: return "countersink";
  }
  return "";
}

std::vector<HoleRule> standardHoleRules() {
  auto step = [](HoleAction action, DrillCycle cycle, std::vector<ToolKind> kinds, ToolSearch::Size size) {
    HoleStep s;
    s.action = action;
    s.cycle = cycle;
    s.tool.kinds = std::move(kinds);
    s.tool.size = size;
    return s;
  };
  // A spot drill of any size starts every hole; what is done after it
  // depends on what the hole is.
  HoleStep spot = step(HoleAction::Spot, DrillCycle::Drill, {ToolKind::SpotDrill, ToolKind::CenterDrill}, ToolSearch::Size::Range);
  spot.values["bottomFrom"] = "'top'";
  spot.values["bottomOffset"] = "-tool_diameter * 0.25";
  const HoleStep drill = step(HoleAction::Drill, DrillCycle::Drill, {ToolKind::Drill}, ToolSearch::Size::Hole);
  HoleRule tapped;
  tapped.name = "Tapped";
  tapped.priority = 30;
  tapped.threaded = 1;
  tapped.steps = {spot, step(HoleAction::Drill, DrillCycle::Drill, {ToolKind::Drill}, ToolSearch::Size::TapDrill),
                  step(HoleAction::Tap, DrillCycle::Tap, {ToolKind::TapRight, ToolKind::TapLeft}, ToolSearch::Size::Thread)};
  tapped.steps.back().tool.nextSmaller = false;       // a tap is the thread's size or it is the wrong tap
  HoleRule counterbored;
  counterbored.name = "Counterbored";
  counterbored.priority = 20;
  counterbored.counterbored = 1;
  counterbored.threaded = 0;
  HoleStep open = step(HoleAction::Counterbore, DrillCycle::CounterboreDwell, {ToolKind::FlatMill, ToolKind::Counterbore}, ToolSearch::Size::Counterbore);
  open.values["dwell"] = "0.5";
  counterbored.steps = {spot, drill, open};
  HoleRule countersunk;
  countersunk.name = "Countersunk";
  countersunk.priority = 20;
  countersunk.countersunk = 1;
  countersunk.threaded = 0;
  countersunk.steps = {spot, drill, step(HoleAction::Countersink, DrillCycle::CounterboreDwell,
                                         {ToolKind::Countersink, ToolKind::ChamferMill, ToolKind::SpotDrill}, ToolSearch::Size::Range)};
  HoleRule plain;
  plain.name = "Plain";
  plain.priority = 0;
  plain.steps = {spot, drill};
  return {tapped, counterbored, countersunk, plain};
}

bool fits(const HoleRule& r, const HoleKind& k) {
  auto agrees = [](int want, bool is) { return want < 0 || (want != 0) == is; };
  const bool counterbored = !k.segments.empty() && !k.segments.front().cone && k.segments.front().topDiameter > k.diameter + kSame;
  const bool countersunk = !k.segments.empty() && k.segments.front().cone && k.segments.front().topDiameter > k.segments.front().bottomDiameter + kSame;
  if (!agrees(r.through, k.through) || !agrees(r.threaded, k.threaded) || !agrees(r.counterbored, counterbored) ||
      !agrees(r.countersunk, countersunk)) return false;
  if (k.diameter < r.minimumDiameter - r.within || (r.maximumDiameter > 0 && k.diameter > r.maximumDiameter + r.within)) return false;
  if (k.depth < r.minimumDepth - r.within || (r.maximumDepth > 0 && k.depth > r.maximumDepth + r.within)) return false;
  return true;
}

int findToolFor(const ToolSearch& t, const HoleKind& k, const ToolLibrary& tools, double* wanted) {
  double size = k.diameter;
  switch (t.size) {
    case ToolSearch::Size::Hole: break;
    case ToolSearch::Size::Counterbore: if (!k.segments.empty()) size = k.segments.front().topDiameter; break;
    // The hole a tap needs is its thread less one pitch.
    case ToolSearch::Size::TapDrill: if (k.threaded) size = k.threadDiameter - k.threadPitch; break;
    case ToolSearch::Size::Thread: if (k.threaded) size = k.threadDiameter; break;
    case ToolSearch::Size::Ratio: size = k.diameter * t.value; break;
    case ToolSearch::Size::Exact: size = t.value; break;
    case ToolSearch::Size::Range: size = 0; break;
  }
  if (wanted) *wanted = size;
  int best = 0;
  double bestSize = -kInf;
  for (const Tool& tool : tools.tools) {
    if (!t.kinds.empty() && std::find(t.kinds.begin(), t.kinds.end(), tool.kind) == t.kinds.end()) continue;
    if (t.tipAngle > 0 && std::fabs(tool.tipAngle - t.tipAngle) > 0.5) continue;
    if (t.minimumLength > 0 && tool.lengthBelowHolder < t.minimumLength - kSame) continue;
    // The criteria sift, they do not rank: of several that pass, the first
    // in the library.
    if (t.size == ToolSearch::Size::Range) {
      if (tool.diameter >= t.value - kSame && (t.most <= 0 || tool.diameter <= t.most + kSame)) return tool.id;
      continue;
    }
    if (std::fabs(tool.diameter - size) <= kSame) return tool.id;
    if (t.nextSmaller && tool.diameter < size && tool.diameter > bestSize + kSame) { bestSize = tool.diameter; best = tool.id; }
  }
  return best;
}

std::vector<PlannedDrill> planHoles(const std::vector<HoleKind>& kinds, const std::vector<HoleRule>& rules,
                                    const ToolLibrary& tools, const HolePlanSettings& s) {
  std::vector<PlannedDrill> plan;
  int spotTool = 0;
  for (std::size_t ki = 0; ki < kinds.size(); ++ki) {
    const HoleKind& k = kinds[ki];
    const HoleRule* rule = nullptr;
    for (const HoleRule& r : rules) if (fits(r, k) && (!rule || r.priority > rule->priority)) rule = &r;
    if (!rule) continue;
    for (const HoleStep& step : rule->steps) {
      PlannedDrill p;
      p.kind = int(ki);
      p.rule = rule->name;
      p.action = step.action;
      p.cycle = step.cycle;
      p.values = step.values;
      p.tool = findToolFor(step.tool, k, tools, &p.toolDiameter);
      if (step.action == HoleAction::Spot && s.oneSpotDrill) {
        if (spotTool == 0) spotTool = p.tool;
        p.tool = spotTool;
      }
      // A plain drilling of a deep hole is pecked, right out each time.
      if (step.action == HoleAction::Drill && step.cycle == DrillCycle::Drill && k.depth > 4 * std::max(p.toolDiameter, 1e-6)) {
        p.cycle = DrillCycle::DeepPeck;
        p.values["peck"] = "tool_diameter";
      }
      p.values["cycle"] = std::string("'") + drillCycleName(p.cycle) + "'";
      if (step.action == HoleAction::Tap && k.threaded) p.values["threadPitch"] = fc::numberText(k.threadPitch) + " mm";
      plan.push_back(p);
    }
  }
  if (s.fewestToolChanges)
    // Every hole's spotting, then every hole's drilling ... and within a
    // stage the holes that share a tool one after another.
    std::stable_sort(plan.begin(), plan.end(), [](const PlannedDrill& a, const PlannedDrill& b) {
      return stageOf(a.action) != stageOf(b.action) ? stageOf(a.action) < stageOf(b.action) : a.tool < b.tool;
    });
  return plan;
}

std::vector<int> applyHolePlan(Job& j, Setup& s, const std::vector<PlannedDrill>& plan, const std::vector<HoleKind>& kinds,
                               const std::vector<Hole>& holes, int into) {
  std::vector<int> made;
  for (const PlannedDrill& p : plan) {
    if (p.kind < 0 || p.kind >= int(kinds.size())) continue;
    const int id = addOperation(j, s, "drill", p.tool, into);
    Operation* op = id ? findOperation(j, id) : nullptr;
    if (!op) continue;
    op->name = p.rule + " " + holeActionName(p.action);
    op->values = p.values;
    op->values["selectBy"] = "'faces'";
    // Each hole by a wall of its own: the step the action works on where
    // that has a name, any named step otherwise.
    Selection picks;
    picks.kind = SelectKind::Faces;
    for (int h : kinds[std::size_t(p.kind)].holes) {
      if (h < 0 || h >= int(holes.size())) continue;
      const Hole& hole = holes[std::size_t(h)];
      const HoleSegment* wall = nullptr;
      for (const HoleSegment& seg : hole.segments) {
        if (!seg.named) continue;
        const bool wanted = p.action == HoleAction::Counterbore ? &seg == &hole.segments.front()
                                                                 : !seg.cone && std::fabs(seg.topDiameter - hole.diameter) <= kSame;
        if (!wall || wanted) wall = &seg;
        if (wanted) break;
      }
      if (wall) picks.keys.push_back(wall->face);
    }
    op->picks["holes"].push_back(picks);
    made.push_back(id);
  }
  return made;
}

}  // namespace fc::cam
