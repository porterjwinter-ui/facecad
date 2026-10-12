// The flat milling strategies that follow lines: facing, outlines, slots,
// curves, V-carving and edge breaking -- and what all the 2D strategies
// share. Pockets and steady-load clearing are in CamPocket.cpp, round
// features and drilling in CamDrill.cpp.

#include "CamMill2D.hpp"
#include "CamMill2DParts.hpp"

#include <gp_Trsf.hxx>
#include <gp_Vec.hxx>

#include <algorithm>
#include <cmath>
#include <limits>

namespace fc::cam {

using namespace m2d;

namespace {

const double kInf = std::numeric_limits<double>::infinity();

Span lineSpan(const gp_Pnt& a, const gp_Pnt& b) {
  Span s;
  s.from = a; s.to = b;
  return s;
}

Span arcSpan(const gp_Pnt& a, const gp_Pnt& b, double cx, double cy, bool ccw) {
  Span s;
  s.from = a; s.to = b;
  s.arc = true; s.cx = cx; s.cy = cy; s.ccw = ccw;
  return s;
}

void append(Contour& to, const Contour& more) { to.spans.insert(to.spans.end(), more.spans.begin(), more.spans.end()); }

// A stretch of a pass with its height changing evenly from one end to the
// other: the side of a tab, a slope.
Contour sloped(Contour part, double zFrom, double zTo) {
  const double total = lengthOf(part);
  double done = 0;
  for (Span& s : part.spans) {
    const double len = lengthOf(s);
    s.from.SetZ(zFrom + (zTo - zFrom) * (total > 0 ? done / total : 0));
    done += len;
    s.to.SetZ(zFrom + (zTo - zFrom) * (total > 0 ? done / total : 1));
  }
  return part;
}

}  // namespace

// ============================================================ shared by passes

bool linkStretches(const std::vector<Stretch>& stretches, const LinkSettings& s, Toolpath& out, std::string* why) {
  std::vector<Pass> passes;
  for (const Stretch& st : stretches) {
    if (st.path.empty()) continue;
    Pass p;
    p.path = st.path;
    p.path.closed = false;           // a stretch starts where it starts: nothing may begin it elsewhere
    p.feed = st.feed;
    p.leads = false;
    p.compensation = st.compensation;
    passes.push_back(p);
  }
  if (passes.empty()) { if (why) *why = "Nothing to cut"; return false; }
  // The stretches bring their own ways down and their own order. What is
  // asked of link() is the way to the first, the hops, and the way out: a
  // stretch that begins where the last ended is reached by a hop of no
  // length, which writes nothing.
  LinkSettings own = s;
  own.leadIn.on = own.leadOut.on = false;
  own.ramp = RampKind::Plunge;
  own.keepDown = true;
  own.maxStayDown = 1e-6;
  own.liftHeight = 0;
  own.order = PassOrder::AsGiven;
  own.nearestNext = false;
  own.bothWays = false;
  own.entry.clear();
  Toolpath made;
  if (!link(passes, own, made, why)) return false;
  std::vector<Move::Kind> kinds;
  for (const Stretch& st : stretches) if (!st.path.empty()) kinds.push_back(st.kind);
  for (Move& m : made.moves)
    if (m.kind == Move::Kind::Cut && m.pass >= 0 && m.pass < int(kinds.size())) m.kind = kinds[std::size_t(m.pass)];
  out = std::move(made);
  return true;
}

void appendPath(Toolpath& to, const Toolpath& more) {
  const int passes = int(to.passes.size()), cycles = int(to.cycles.size());
  for (Move m : more.moves) {
    if (m.pass >= 0) m.pass += passes;
    if (m.cycle >= 0) m.cycle += cycles;
    to.moves.push_back(m);
  }
  to.passes.insert(to.passes.end(), more.passes.begin(), more.passes.end());
  to.cycles.insert(to.cycles.end(), more.cycles.begin(), more.cycles.end());
  to.warnings.insert(to.warnings.end(), more.warnings.begin(), more.warnings.end());
}

Contour helixDown(double cx, double cy, double radius, double zFrom, double zTo, double angle, double maxPerTurn,
                  bool ccw, double endAngle) {
  Contour c;
  const double drop = zFrom - zTo;
  auto on = [&](double a, double z) { return gp_Pnt(cx + radius * std::cos(a), cy + radius * std::sin(a), z); };
  if (drop <= 1e-9) return c;
  if (radius <= 1e-9) { c.spans.push_back(lineSpan(gp_Pnt(cx, cy, zFrom), gp_Pnt(cx, cy, zTo))); return c; }
  double perRadian = radius * std::tan(std::clamp(angle, 0.01, 89.0) * kDeg);
  if (maxPerTurn > 0) perRadian = std::min(perRadian, maxPerTurn / kTwoPi);
  const double total = drop / perRadian, way = ccw ? 1 : -1;
  int turns = int(std::floor(total / kTwoPi + 1e-9));
  double part = total - turns * kTwoPi;
  // A part turn too short to be an arc of its own is shared out over the
  // whole turns instead.
  if (part * radius < 1e-4) { part = 0; if (turns == 0) turns = 1; }
  const double perTurn = turns > 0 ? (drop - part * perRadian) / turns : 0;
  double a = endAngle - way * part, z = zFrom;
  if (part > 0) {
    const double zNext = turns > 0 ? z - part * perRadian : zTo;
    c.spans.push_back(arcSpan(on(a, z), on(endAngle, zNext), cx, cy, ccw));
    z = zNext;
  }
  for (int t = 0; t < turns; ++t) {
    const double zNext = t + 1 == turns ? zTo : z - perTurn;
    c.spans.push_back(arcSpan(on(endAngle, z), on(endAngle, zNext), cx, cy, ccw));
    z = zNext;
  }
  return c;
}

double heightForRadius(const ToolOutline& o, double radius) {
  if (radiusAt(o, 0, true) >= radius) return 0;
  if (radius >= o.cuttingRadius) return o.cuttingHeight;
  // A cutter gets no narrower going up its cutting edge: halve down onto
  // the height where it first is this wide.
  double lo = 0, hi = o.cuttingHeight;
  for (int i = 0; i < 60; ++i) {
    const double mid = (lo + hi) / 2;
    if (radiusAt(o, mid, true) >= radius) hi = mid; else lo = mid;
  }
  return hi;
}

void chamferPlace(const ToolOutline& tool, const ChamferSettings& s, double& out, double& below) {
  // The cone touches the wall at the chamfer's lower edge, `tipOffset` above
  // the tip: that is how far out the centre is. The tip is as far below the
  // picked edge as the cutter is high where it is `width` wider than that.
  out = radiusAt(tool, std::max(0.0, s.tipOffset), true);
  below = heightForRadius(tool, out + std::max(0.0, s.width));
}

namespace m2d {

// ------------------------------------------------------- picks into geometry

bool hasPicks(const GenerateInput& in, const std::string& param) {
  const auto it = in.operation->picks.find(param);
  return it != in.operation->picks.end() && !it->second.empty();
}

bool pickedContours(const GenerateInput& in, const std::string& param, double tolerance, std::vector<Contour>& out, std::string& why) {
  for (const Selection& s : selectionsOf(*in.job, *in.operation, param))
    if (!selectionContours(s, *in.model, *in.geometry, tolerance, out, &why)) return false;
  return true;
}

bool pickedPlaces(const GenerateInput& in, const std::string& param, std::vector<gp_Pnt>& out, std::string& why) {
  return pickedPoints(selectionsOf(*in.job, *in.operation, param), *in.model, *in.geometry, out, &why);
}

void spanOfHeights(const std::vector<Contour>& contours, double& lowest, double& highest) {
  lowest = kInf; highest = -kInf;
  for (const Contour& c : contours)
    for (const Span& s : c.spans) {
      lowest = std::min(lowest, std::min(s.from.Z(), s.to.Z()));
      highest = std::max(highest, std::max(s.from.Z(), s.to.Z()));
    }
  if (lowest > highest) lowest = highest = 0;
}

bool pickedAreas(const GenerateInput& in, const std::string& param, double tolerance, std::vector<Area>& out, std::string& why) {
  for (const Selection& s : selectionsOf(*in.job, *in.operation, param)) {
    if (s.kind == SelectKind::Pockets || s.kind == SelectKind::PocketRecognition) {
      std::vector<Pocket> pockets;
      if (s.kind == SelectKind::Pockets ? !pocketsAt(*in.model, *in.geometry, s.keys, s.samePlane, tolerance, pockets, &why)
                                        : !findPockets(*in.model, *in.geometry, s.rule, tolerance, pockets, &why)) return false;
      for (const Pocket& p : pockets) {
        Area a;
        a.region.loops.push_back(p.outline);
        a.region.loops.insert(a.region.loops.end(), p.islands.begin(), p.islands.end());
        a.openSpans = p.openSpans;
        a.top = p.top; a.floor = p.floor;
        a.ownHeights = true;
        out.push_back(a);
      }
      continue;
    }
    std::vector<Contour> contours;
    if (!selectionContours(s, *in.model, *in.geometry, tolerance, contours, &why)) return false;
    for (const Contour& c : contours) if (!c.closed) return no(why, "Not closed");
    for (const Region& r : regionsOf(contours)) {
      Area a;
      a.region = r;
      a.floor = a.top = r.loops.front().spans.front().from.Z();
      out.push_back(a);
    }
  }
  return true;
}

bool stockRegion(const GenerateInput& in, const std::string& param, double tolerance, Region& out, std::string& why) {
  if (!hasPicks(in, param)) return boundaryRegion(BoundaryKind::Stock, *in.model, *in.geometry, {}, tolerance, out, &why);
  std::vector<Contour> contours;
  if (!pickedContours(in, param, tolerance, contours, why)) return false;
  for (const Contour& c : contours) if (!c.closed) return no(why, "Not closed");
  out = regionOf(contours);
  return !out.loops.empty() || no(why, "Nothing picked");
}

Compensation compensationOf(const Values& v) {
  const std::string c = v.text("compensation");
  return c == "in control" ? Compensation::InControl : c == "wear" ? Compensation::Wear
       : c == "inverse wear" ? Compensation::InverseWear : c == "off" ? Compensation::Off : Compensation::InComputer;
}

int compensationMark(Compensation c, bool materialRight) {
  if (c == Compensation::InComputer || c == Compensation::Off) return 0;
  // With the material on its right the tool is on the left of the wall it
  // follows: compensation left.
  const int side = materialRight ? -1 : 1;
  return c == Compensation::InverseWear ? -side : side;
}

Contour raisedTo(const Contour& c, double z) {
  Contour out;
  out.closed = c.closed;
  for (const Span& s : c.spans) {
    const double a = s.from.Z(), b = s.to.Z();
    if (a >= z && b >= z) { out.spans.push_back(s); continue; }
    Span flat = s;
    if (a < z && b < z) {
      flat.from.SetZ(z); flat.to.SetZ(z);
      out.spans.push_back(flat);
      continue;
    }
    // Part above and part below: cut where it passes the height, and level
    // the part below.
    const double t = (z - a) / (b - a);
    const gp_Pnt mid = pointAt(s, t);
    Span first = s, second = s;
    first.to = mid; second.from = mid;
    if (a < z) first.from.SetZ(z); else second.to.SetZ(z);
    first.to.SetZ(z); second.from.SetZ(z);
    out.spans.push_back(first);
    out.spans.push_back(second);
  }
  return out;
}

// ------------------------------------------------------------ begin and finish

bool begin(const GenerateInput& in, Work& w, const double* lowest, const double* highest, std::string& why) {
  w.in = &in; w.v = in.values; w.tool = in.tool;
  const Values& v = *in.values;
  w.outline = toolOutline(*in.tool);
  if (!w.outline.error.empty()) return no(why, "Tool: " + w.outline.error);
  w.radius = in.tool->diameter / 2;
  w.tolerance = v.number("tolerance", 0.01);
  w.direction = directionFrom(v);
  w.materialRight = materialOnRight(w.direction, in.tool->clockwise);
  if (v.flag("stockToLeave")) {
    w.radialStock = v.number("radialStock");
    w.axialStock = v.number("axialStock");
  }
  HeightGround ground;
  if (!heightGround(*in.operation, *in.model, *in.geometry, ground, &why)) return false;
  // "From selection" with nothing picked for the height itself means the
  // geometry the operation cuts.
  if (highest && !ground.hasSelection[3]) { ground.hasSelection[3] = true; ground.selection[3] = *highest; }
  if (lowest && !ground.hasSelection[4]) { ground.hasSelection[4] = true; ground.selection[4] = *lowest; }
  if (!resolveHeights(heightsFrom(v), ground, w.h, &why)) return false;
  w.depths = depthsFrom(v);
  w.link = linkFrom(v, w.h);
  if (hasPicks(in, "entry") && !pickedPlaces(in, "entry", w.link.entry, why)) return false;
  if (w.link.ramp == RampKind::Predrill && !pickedPlaces(in, "predrill", w.link.predrill, why)) return false;
  return true;
}

void polish(Work& w, Toolpath& path) {
  const std::string mode = w.v->text("highFeedMode");
  const HighFeedMode m = mode == "axial and radial" ? HighFeedMode::AxialAndRadial : mode == "axial" ? HighFeedMode::Axial
                       : mode == "radial" ? HighFeedMode::Radial : mode == "single axis" ? HighFeedMode::SingleAxis
                       : mode == "never rapid" ? HighFeedMode::Never : HighFeedMode::Rapids;
  if (m != HighFeedMode::Rapids && w.v->number("highFeed") > 0) path = withHighFeed(path, m, w.v->number("highFeed"));
  if (w.v->flag("feedSlowing")) path = slowedAtCorners(path, feedSlowingFrom(*w.v));
  path.warnings.insert(path.warnings.end(), w.warnings.begin(), w.warnings.end());
}

bool finish(Work& w, std::vector<Pass> passes, Toolpath& out, std::string& why) {
  if (passes.empty()) return no(why, "Nothing to cut");
  if (w.v->flag("smoothing"))
    for (Pass& p : passes) p.path = smoothed(p.path, w.v->number("smoothingTolerance", 0.01));
  if (!link(passes, w.link, out, &why)) return false;
  polish(w, out);
  return true;
}

bool finish(Work& w, const std::vector<Stretch>& stretches, Toolpath& out, std::string& why) {
  if (!linkStretches(stretches, w.link, out, &why)) return false;
  polish(w, out);
  return true;
}

}  // namespace m2d

// ====================================================================== face

std::vector<Pass> facePasses(const Region& areaIn, double z, const FaceSettings& s, std::string* why) {
  std::vector<Pass> passes;
  Region area = regionOf(areaIn.loops);
  if (std::fabs(s.offset) > 1e-9) {
    std::vector<Contour> grown;
    offsetRegion(area, -s.offset, CornerStyle::Round, s.tolerance, grown);
    area.loops = grown;
  }
  if (area.loops.empty() || s.stepover <= 0 || s.toolDiameter <= 0) {
    if (why) *why = area.loops.empty() ? "No area" : "No stepover";
    return passes;
  }
  // Along the passes, and across them.
  const double ux = std::cos(s.angle * kDeg), uy = std::sin(s.angle * kDeg), nx = -uy, ny = ux;
  double lo = kInf, hi = -kInf;
  for (const Contour& c : area.loops)
    for (const gp_Pnt& p : flatten(c, std::max(s.tolerance, 1e-6))) {
      const double t = p.X() * nx + p.Y() * ny;
      lo = std::min(lo, t); hi = std::max(hi, t);
    }
  // The outermost passes half a step inside the edge, the rest shared out
  // evenly between them, never further apart than the step.
  const double step = std::min(s.stepover, s.toolDiameter), width = hi - lo;
  std::vector<double> across;
  if (width <= step) across.push_back((lo + hi) / 2);
  else {
    const int n = int(std::ceil((width - step) / step - 1e-9)) + 1;
    for (int k = 0; k < n; ++k) across.push_back(lo + step / 2 + (width - step) * k / (n - 1));
  }
  if (s.fromOtherSide) std::reverse(across.begin(), across.end());
  // What is still to cut lies the way the passes advance. Climbing, it must
  // be on the tool's right: with the passes advancing to the left of +u the
  // tool travels along -u.
  const double advance = s.fromOtherSide ? -1 : 1;
  const bool right = materialOnRight(s.direction == CutDirection::Conventional ? CutDirection::Conventional : CutDirection::Climb, s.clockwiseSpindle);
  double way = right ? -advance : advance;
  struct Line { gp_Pnt from, to; };
  std::vector<Line> lines;
  for (double t : across) {
    const double ox = nx * t, oy = ny * t;
    const std::vector<double> c = crossings(area, ox, oy, ux, uy);
    double a = kInf, b = -kInf;
    for (std::size_t i = 0; i + 1 < c.size(); ++i) {
      const double mid = (c[i] + c[i + 1]) / 2;
      if (!inside(area, ox + ux * mid, oy + uy * mid)) continue;
      a = std::min(a, c[i]); b = std::max(b, c[i + 1]);
    }
    if (a > b) continue;
    a -= s.extension; b += s.extension;
    const gp_Pnt A(ox + ux * a, oy + uy * a, z), B(ox + ux * b, oy + uy * b, z);
    lines.push_back(way > 0 ? Line{A, B} : Line{B, A});
    if (s.direction == CutDirection::BothWays) way = -way;
  }
  if (lines.empty()) { if (why) *why = "No area"; return passes; }
  if (s.runOff) {
    Line& last = lines.back();
    const gp_Vec d = gp_Vec(last.from, last.to).Normalized() * (s.toolDiameter / 2);
    last.to.Translate(d);
  }
  const bool joined = s.direction == CutDirection::BothWays && s.turn != FaceSettings::Turn::Lift;
  Pass whole;
  whole.leadsOnLeft = right;
  for (std::size_t i = 0; i < lines.size(); ++i) {
    if (!joined) {
      Pass p;
      p.path.spans.push_back(lineSpan(lines[i].from, lines[i].to));
      p.leadsOnLeft = right;
      p.retract = int(RetractPolicy::Full);
      passes.push_back(p);
      continue;
    }
    if (i > 0) {
      const gp_Pnt E = lines[i - 1].to, S = lines[i].from;
      const gp_Vec d = gp_Vec(lines[i - 1].from, E).Normalized();
      if (s.turn == FaceSettings::Turn::Straight) {
        whole.path.spans.push_back(lineSpan(E, S));
      } else {
        // Half a circle from one line to the next, begun where the further
        // of the two ends is, so that it stays clear of both.
        const double e = gp_Vec(E.XYZ()).Dot(d), st = gp_Vec(S.XYZ()).Dot(d), far = std::max(e, st);
        const gp_Pnt E2 = E.Translated(d * (far - e)), S2 = S.Translated(d * (far - st));
        if (E.Distance(E2) > 1e-9) whole.path.spans.push_back(lineSpan(E, E2));
        if (E2.Distance(S2) > 1e-9) {
          const bool ccw = d.X() * (S2.Y() - E2.Y()) - d.Y() * (S2.X() - E2.X()) > 0;
          whole.path.spans.push_back(arcSpan(E2, S2, (E2.X() + S2.X()) / 2, (E2.Y() + S2.Y()) / 2, ccw));
        }
        if (S.Distance(S2) > 1e-9) whole.path.spans.push_back(lineSpan(S2, S));
      }
    }
    whole.path.spans.push_back(lineSpan(lines[i].from, lines[i].to));
  }
  if (joined) passes.push_back(whole);
  return passes;
}

namespace m2d {

StrategyDecl faceDecl() {
  using T = ParamType;
  Declare d("face", "Face off", SharedTool | SharedOrientation | SharedHeights | SharedTolerance | SharedDepths | SharedRetracts);
  d.without({"wallTaperAngle", "depthOrder"});
  d.start("bottomFrom", "'model top'");
  d.at(ParamGroup::Geometry, "Area");
  d.picks("area", "Area", "", "Empty: the whole stock");
  d.add("areaOffset", "Grow by", T::Length, "0 mm", "", "The area made larger all round");
  d.at(ParamGroup::Passes, "Passes");
  d.add("passAngle", "Angle", T::Angle, "0", "", "Of the passes, from X");
  d.add("passExtension", "Run past", T::Length, "0 mm", "", "How far each pass runs beyond the area").least = 0;
  d.add("stepover", "Stepover", T::Length, "tool_diameter * 0.95").least = 0;
  d.choice("direction", "Direction", {"both ways", "climb", "conventional"}, "'both ways'");
  d.add("fromOtherSide", "From other side", T::Flag, "0");
  d.add("alternateSides", "Swap sides each depth", T::Flag, "0", "multipleDepths");
  d.choice("turn", "Turns", {"arc", "straight", "lift"}, "'arc'", "direction == 'both ways'", "How one pass leads into the next");
  d.add("runOff", "Run off before lifting", T::Flag, "0");
  d.add("rollIn", "Roll into the cut", T::Flag, "0", "", "Enter each cut along an arc");
  d.add("floorStock", "Leave on top", T::Length, "0 mm");
  d.add("finishFeed", "Finishing feed", T::Feed, "feedCutting", "multipleDepths && finishingStepdowns > 0").least = 0;
  d.at(ParamGroup::Linking, "Leads");
  d.add("leadInVertical", "Curve down", T::Length, "0 mm", "", "Radius of a curve down onto each pass").least = 0;
  d.add("leadOutVertical", "Curve up", T::Length, "0 mm", "", "Radius of a curve up off each pass").least = 0;
  return d.decl;
}

bool faceStrategy(const GenerateInput& in, Toolpath& out, std::string& why) {
  Work w;
  if (!begin(in, w, nullptr, nullptr, why)) return false;
  const Values& v = *in.values;
  Region stock;
  if (!stockRegion(in, "area", w.tolerance, stock, why)) return false;
  FaceSettings s;
  s.toolDiameter = in.tool->diameter;
  s.stepover = v.number("stepover");
  s.angle = v.number("passAngle");
  s.extension = v.number("passExtension");
  s.offset = v.number("areaOffset");
  s.direction = w.direction;
  s.clockwiseSpindle = in.tool->clockwise;
  s.fromOtherSide = v.flag("fromOtherSide");
  const std::string turn = v.text("turn");
  s.turn = turn == "straight" ? FaceSettings::Turn::Straight : turn == "lift" ? FaceSettings::Turn::Lift : FaceSettings::Turn::Arc;
  s.runOff = v.flag("runOff");
  s.tolerance = w.tolerance;
  const double bottom = w.h.bottom + v.number("floorStock");
  if (bottom > w.h.top + 1e-9) return no(why, "Top below bottom");
  const std::vector<double> levels = depthLevels(w.h.top, bottom, w.depths);
  const std::size_t finishing = std::min(levels.size(), std::size_t(std::max(0, w.depths.finishingSteps)));
  std::vector<Pass> passes;
  for (std::size_t li = 0; li < levels.size(); ++li) {
    FaceSettings level = s;
    if (v.flag("alternateSides") && li % 2 == 1) level.fromOtherSide = !s.fromOtherSide;
    std::vector<Pass> made = facePasses(stock, levels[li], level, &why);
    if (made.empty()) return false;
    for (Pass& p : made) {
      if (li + finishing >= levels.size() && finishing > 0) p.feed = v.number("finishFeed");
      passes.push_back(p);
    }
  }
  // The passes are already turned the way they are to run, and in order.
  w.link.bothWays = false;
  w.link.order = PassOrder::AsGiven;
  w.link.nearestNext = false;
  w.link.ramp = RampKind::Plunge;
  w.link.leadIn = Lead();
  w.link.leadIn.on = v.flag("rollIn") || v.number("leadInVertical") > 0;
  w.link.leadIn.radius = v.flag("rollIn") ? w.radius : 0;
  w.link.leadIn.verticalRadius = v.number("leadInVertical");
  w.link.leadOut = Lead();
  w.link.leadOut.on = v.number("leadOutVertical") > 0;
  w.link.leadOut.verticalRadius = v.number("leadOutVertical");
  return finish(w, passes, out, why);
}

}  // namespace m2d

// ==================================================================== contour

std::vector<double> tabPlaces(const Contour& pass, const TabSettings& t) {
  std::vector<double> places;
  const double length = lengthOf(pass);
  if (!t.on || length <= 0) return places;
  int spread = 0;
  if (t.place == TabSettings::Place::ByDistance && t.distance > 0) spread = int(std::floor(length / t.distance + 1e-9));
  if (t.place == TabSettings::Place::ByCount) spread = std::max(0, t.count);
  // Half a spacing in from the start, so that none sits where the pass
  // begins and ends.
  for (int k = 0; k < spread; ++k) places.push_back(length * (k + 0.5) / spread);
  if (t.place == TabSettings::Place::AtPoints || t.alsoPoints)
    for (const gp_Pnt& p : t.points) places.push_back(nearestAlong(pass, p.X(), p.Y()));
  std::sort(places.begin(), places.end());
  return places;
}

Contour withTabs(const Contour& pass, const std::vector<double>& places, double width, double toolDiameter,
                 double bottom, double height, bool triangular) {
  if (pass.spans.empty() || places.empty() || height <= 0) return pass;
  const double z = pass.spans.front().from.Z(), top = bottom + height;
  if (z >= top - 1e-9) return pass;        // this pass is above the tabs
  // The tool has to be up for the tab's width and its own, or it would cut
  // the tab's ends away.
  const double length = lengthOf(pass), reach = (width + toolDiameter) / 2;
  std::vector<std::pair<double, double>> lifts;
  for (double p : places) {
    const double a = std::max(0.0, p - reach), b = std::min(length, p + reach);
    if (b - a <= 1e-9) continue;
    if (!lifts.empty() && a <= lifts.back().second) lifts.back().second = std::max(lifts.back().second, b);
    else lifts.emplace_back(a, b);
  }
  Contour out;
  out.closed = pass.closed;
  double from = 0;
  for (const auto& lift : lifts) {
    if (lift.first > from + 1e-9) append(out, partOf(pass, from, lift.first));
    const gp_Pnt A = pointAlong(pass, lift.first), B = pointAlong(pass, lift.second);
    if (triangular) {
      const double mid = (lift.first + lift.second) / 2;
      append(out, sloped(partOf(pass, lift.first, mid), z, top));
      append(out, sloped(partOf(pass, mid, lift.second), top, z));
    } else {
      out.spans.push_back(lineSpan(gp_Pnt(A.X(), A.Y(), z), gp_Pnt(A.X(), A.Y(), top)));
      append(out, atHeight(partOf(pass, lift.first, lift.second), top));
      out.spans.push_back(lineSpan(gp_Pnt(B.X(), B.Y(), top), gp_Pnt(B.X(), B.Y(), z)));
    }
    from = lift.second;
  }
  if (from < length - 1e-9) append(out, partOf(pass, from, length));
  return out;
}

namespace {

// A loop out and back at every corner that sticks out toward the material:
// the tool runs on past the corner, turns right round away from the part,
// and comes back onto the next side already going its way.
Contour withCornerLoops(const Contour& c, double radius, bool materialRight) {
  if (radius <= 1e-9 || c.spans.size() < 2) return c;
  Contour out;
  out.closed = c.closed;
  const std::size_t n = c.spans.size();
  for (std::size_t i = 0; i < n; ++i) {
    out.spans.push_back(c.spans[i]);
    if (i + 1 == n && !c.closed) break;
    const Span& next = c.spans[(i + 1) % n];
    double ax = 0, ay = 0, bx = 0, by = 0;
    directionAt(c.spans[i], 1, ax, ay);
    directionAt(next, 0, bx, by);
    const double cross = ax * by - ay * bx, dot = ax * bx + ay * by;
    const bool outer = materialRight ? cross < -0.087 : cross > 0.087;       // more than five degrees
    const double turn = std::atan2(std::fabs(cross), dot);
    if (!outer || turn > 170 * kDeg) continue;
    const gp_Pnt M = c.spans[i].to;
    const double e = radius * std::tan(turn / 2);
    const gp_Pnt P1(M.X() + ax * e, M.Y() + ay * e, M.Z()), P2(M.X() - bx * e, M.Y() - by * e, M.Z());
    const double side = materialRight ? 1 : -1;        // the loop's centre is on the side away from the material
    out.spans.push_back(lineSpan(M, P1));
    out.spans.push_back(arcSpan(P1, P2, P1.X() - ay * radius * side, P1.Y() + ax * radius * side, materialRight));
    out.spans.push_back(lineSpan(P2, M));
  }
  return out;
}

}  // namespace

std::vector<Pass> contourPasses(const std::vector<Contour>& contours, const std::vector<double>& levels,
                                const ContourSettings& s, std::vector<std::string>* warnings) {
  std::vector<Pass> passes;
  const bool materialRight = materialOnRight(s.direction, s.clockwiseSpindle);
  const double side = s.onLeft ? 1 : -1;
  // The tool keeps to its side of the contour whichever way it runs; which
  // way that is, is what puts the wall on the side the direction asks for.
  const bool alongArrow = s.onLeft == materialRight;
  std::vector<SidePass> sides = sidePasses(s.roughingPasses, s.roughingStepover, s.finishingPasses, s.finishingStepover, s.repeatFinish);
  if (sides.empty()) sides.push_back({0, true, false});
  const bool marked = s.compensation == Compensation::InControl || s.compensation == Compensation::Wear ||
                      s.compensation == Compensation::InverseWear;
  bool fell = false;
  for (std::size_t ci = 0; ci < contours.size(); ++ci) {
    const Contour& c = contours[ci];
    if (c.spans.empty()) continue;
    const Contour flat = atHeight(c, c.spans.front().from.Z());
    // Tabs are placed on the contour itself, so that every pass at every
    // depth lifts over the same places.
    std::vector<gp_Pnt> tabAt;
    for (double place : tabPlaces(flat, s.tabs)) tabAt.push_back(pointAlong(flat, place));
    for (std::size_t li = 0; li < levels.size(); ++li) {
      const double z = levels[li];
      const bool finalLevel = li + 1 == levels.size();
      for (std::size_t si = 0; si < sides.size(); ++si) {
        const SidePass& sp = sides[si];
        if (sp.finishing && s.finishOnlyAtFinalDepth && !finalLevel) continue;
        // The control's own compensation is for the pass that makes the
        // size: the last one sideways.
        const bool sizing = sp.offset <= 1e-12;
        const bool onGeometry = s.compensation == Compensation::Off || (sizing && s.compensation == Compensation::InControl);
        const double d = (onGeometry ? 0 : s.toolRadius) + s.radialStock + sp.offset + taperOffset(s.top, z, s.taperAngle);
        const double round = std::max(s.minimumRadius, sizing && s.compensation == Compensation::InControl ? s.radiusAllowance : 0.0);
        const CornerStyle style = s.corners == CornerMode::Roll ? CornerStyle::Round : CornerStyle::Sharp;
        std::vector<Contour> paths;
        bool f = false;
        if (round > 1e-9) {
          // Further out and back again: the way back puts an arc of that
          // radius into every inside corner.
          for (const Contour& far : offsetContour(flat, side * (d + round), style, s.tolerance, &f)) {
            const std::vector<Contour> back = offsetContour(far, -side * round, CornerStyle::Round, s.tolerance, &f);
            paths.insert(paths.end(), back.begin(), back.end());
          }
        } else if (std::fabs(d) > 1e-9) {
          paths = offsetContour(flat, side * d, style, s.tolerance, &f);
        } else {
          paths.push_back(flat);
        }
        fell = fell || f;
        for (Contour q : paths) {
          q = atHeight(q, z);
          if (!alongArrow) q = reversed(q);
          if (!q.closed) q = extended(q, s.extendStart, s.extendEnd);
          if (s.corners == CornerMode::SharpWithLoop) q = withCornerLoops(q, s.loopRadius, materialRight);
          if (q.closed && !s.entry.empty()) {
            gp_Pnt best = s.entry.front();
            double bestD = kInf;
            for (const gp_Pnt& e : s.entry) {
              double dist = 0;
              nearestAlong(q, e.X(), e.Y(), &dist);
              if (dist < bestD) { bestD = dist; best = e; }
            }
            q = startedAt(q, best);
          }
          if (s.tabs.on && !tabAt.empty()) {
            std::vector<double> places;
            for (const gp_Pnt& t : tabAt) places.push_back(nearestAlong(q, t.X(), t.Y()));
            std::sort(places.begin(), places.end());
            q = withTabs(q, places, s.tabs.width, 2 * s.toolRadius, levels.back(), s.tabs.height, s.tabs.triangular);
          }
          if (q.closed && sp.finishing && s.overlap > 1e-9) {
            // On past where it came in, so that no mark is left there.
            append(q, partOf(q, 0, std::min(s.overlap, lengthOf(q))));
            q.closed = false;
          }
          Pass p;
          p.path = q;
          p.area = int(ci);
          p.leadsOnLeft = materialRight;
          p.feed = sp.finishing ? s.finishFeed : 0;
          const bool lastSideways = si + 1 == sides.size();
          p.leads = !sp.finishing || s.leadsOnAllFinishing || lastSideways;
          if (marked && sizing) p.compensation = compensationMark(s.compensation, materialRight);
          passes.push_back(p);
        }
      }
    }
  }
  if (fell && warnings) warnings->push_back("Offset worked out approximately");
  return passes;
}

namespace m2d {

namespace {

// The settings of the strategies that follow a contour at the tool's radius.
ContourSettings contourSettingsOf(const Work& w) {
  const Values& v = *w.v;
  ContourSettings s;
  s.toolRadius = w.radius;
  s.onLeft = v.text("side") != "right";
  s.direction = w.direction == CutDirection::BothWays ? CutDirection::Climb : w.direction;
  s.clockwiseSpindle = w.tool->clockwise;
  s.radialStock = w.radialStock;
  s.compensation = compensationOf(v);
  s.radiusAllowance = v.applies("radiusAllowance") ? v.number("radiusAllowance") : 0;
  const std::string corners = v.text("corners");
  s.corners = corners == "sharp" ? CornerMode::Sharp : corners == "sharp with loop" ? CornerMode::SharpWithLoop : CornerMode::Roll;
  s.loopRadius = v.number("cornerLoopRadius");
  s.roughingPasses = int(v.number("roughingPasses", 1));
  s.roughingStepover = v.number("stepover");
  s.finishingPasses = int(v.number("finishingPasses"));
  s.finishingStepover = v.number("finishingStepover");
  s.finishFeed = v.number("finishFeed");
  s.repeatFinish = v.flag("repeatFinishingPass");
  s.leadsOnAllFinishing = v.number("leadsOnAllFinishing", 1) != 0;
  s.finishOnlyAtFinalDepth = v.flag("finishAtFinalDepthOnly");
  s.overlap = v.number("overlap");
  s.extendStart = v.number("extendStart");
  s.extendEnd = v.flag("extendEndOwn") ? v.number("extendEnd") : s.extendStart;
  s.taperAngle = v.flag("multipleDepths") ? v.number("wallTaperAngle") : 0;
  s.top = w.h.top;
  s.minimumRadius = v.number("minimumCuttingRadius");
  s.entry = w.link.entry;
  s.tolerance = w.tolerance;
  return s;
}

void declareContourSide(Declare& d) {
  using T = ParamType;
  d.at(ParamGroup::Passes, "Side");
  d.choice("side", "Side", {"left", "right"}, "'left'", "", "Of the contour, as its arrow runs");
  d.choice("compensation", "Radius offset", {"in computer", "in control", "wear", "inverse wear", "off"}, "'in computer'", "",
           "Where the cutter's radius is allowed for");
  d.choice("corners", "Outside corners", {"roll", "sharp", "sharp with loop"}, "'roll'", "compensation != 'in control' && compensation != 'off'");
  d.add("cornerLoopRadius", "Loop radius", T::Length, "tool_diameter * 0.25", "corners == 'sharp with loop'").least = 0;
  d.add("overlap", "Run past start", T::Length, "0 mm", "", "Closed finishing passes go this far past where they came in").least = 0;
  d.add("extendStart", "Extend", T::Length, "0 mm", "", "Open paths carried on straight at their ends").least = 0;
  d.add("extendEndOwn", "Other length at end", T::Flag, "0");
  d.add("extendEnd", "Extend end", T::Length, "0 mm", "extendEndOwn").least = 0;
}

// The edge-breaking settings a tapered cutter brings with it.
void declareChamfer(Declare& d, const char* when) {
  using T = ParamType;
  d.at(ParamGroup::Passes, "Chamfer");
  d.add("chamferWidth", "Chamfer width", T::Length, "0.5 mm", when, "On a sharp edge; extra, on the lower edge of a modelled chamfer").least = 0;
  d.add("chamferTipOffset", "Tip below", T::Length, "0.1 mm", when, "How far the tip runs below the chamfer").least = 0;
}

}  // namespace

StrategyDecl outlineDecl() {
  using T = ParamType;
  Declare d("outline", "Outline", SharedTool | SharedOrientation | SharedHeights | SharedTolerance | SharedDirection | SharedSidePasses |
            SharedDepths | SharedStockToLeave | SharedSmoothing | SharedFeedSlowing | SharedRetracts | SharedLeads | SharedRamp);
  d.start("bottomFrom", "'selection'");
  d.at(ParamGroup::Geometry, "Contours");
  d.picks("contours", "Contours", "", "Edges, a face's outline, or a sketch");
  declareContourSide(d);
  d.add("radiusAllowance", "Larger cutter by", T::Length, "0 mm", "compensation == 'in control'",
        "Inside corners are rounded so that a cutter this much larger still fits").least = 0;
  d.at(ParamGroup::Passes, "Sideways passes");
  d.add("leadsOnAllFinishing", "Leads on every finishing pass", T::Flag, "1", "finishingPasses > 1");
  d.add("finishAtFinalDepthOnly", "Finish at full depth only", T::Flag, "0", "finishingPasses > 0 && multipleDepths");
  d.at(ParamGroup::Passes, "Tabs");
  d.add("tabs", "Tabs", T::Flag, "0", "", "Bridges left to hold the part");
  d.choice("tabPlacing", "Placed", {"by distance", "by number", "at points"}, "'by distance'", "tabs");
  d.add("tabDistance", "Apart", T::Length, "50 mm", "tabs && tabPlacing == 'by distance'").least = 0;
  d.add("tabCount", "Number", T::Count, "4", "tabs && tabPlacing == 'by number'").least = 0;
  d.add("tabPointsToo", "Picked ones as well", T::Flag, "0", "tabs && tabPlacing != 'at points'");
  d.picks("tabPoints", "Tab points", "tabs && (tabPlacing == 'at points' || tabPointsToo)");
  d.add("tabWidth", "Tab width", T::Length, "tool_diameter", "tabs").least = 0;
  d.add("tabHeight", "Tab height", T::Length, "2 mm", "tabs").least = 0;
  d.choice("tabShape", "Tab shape", {"square", "triangle"}, "'square'", "tabs");
  d.add("chamfer", "Break the edge", T::Flag, "tool_type == 'chamfer mill'", "", "Run a tapered or round-ended cutter along the edge");
  declareChamfer(d, "chamfer");
  return d.decl;
}

bool outlineStrategy(const GenerateInput& in, Toolpath& out, std::string& why) {
  const Values& v = *in.values;
  std::vector<Contour> contours;
  if (!pickedContours(in, "contours", v.number("tolerance", 0.01), contours, why)) return false;
  if (contours.empty()) return no(why, "Pick a contour");
  double lowest = 0, highest = 0;
  spanOfHeights(contours, lowest, highest);
  Work w;
  ChamferSettings chamfer;
  double below = 0;
  const bool edge = v.flag("chamfer");
  if (edge) {
    chamfer.width = v.number("chamferWidth");
    chamfer.tipOffset = v.number("chamferTipOffset");
    double away = 0;
    chamferPlace(toolOutline(*in.tool), chamfer, away, below);
    lowest -= below;
  }
  if (!begin(in, w, &lowest, nullptr, why)) return false;
  ContourSettings s = contourSettingsOf(w);
  if (edge) chamferPlace(w.outline, chamfer, s.toolRadius, below);
  s.tabs.on = v.flag("tabs");
  const std::string placing = v.text("tabPlacing");
  s.tabs.place = placing == "by number" ? TabSettings::Place::ByCount : placing == "at points" ? TabSettings::Place::AtPoints
                                                                                               : TabSettings::Place::ByDistance;
  s.tabs.distance = v.number("tabDistance");
  s.tabs.count = int(v.number("tabCount"));
  s.tabs.alsoPoints = v.flag("tabPointsToo");
  s.tabs.width = v.number("tabWidth");
  s.tabs.height = v.number("tabHeight");
  s.tabs.triangular = v.text("tabShape") == "triangle";
  if (s.tabs.on && hasPicks(in, "tabPoints") && !pickedPlaces(in, "tabPoints", s.tabs.points, why)) return false;
  if (s.compensation == Compensation::InControl && w.link.leadIn.on && w.link.leadIn.linear <= 0)
    w.warnings.push_back("No straight lead for the control to offset on");
  // With the bottom on the picked geometry and nothing picked for the bottom
  // itself, each contour is cut down to its own height.
  const bool eachOwn = v.text("bottomFrom") == "selection" && !hasPicks(in, "bottomPick");
  std::vector<Pass> passes;
  for (std::size_t i = 0; i < contours.size(); ++i) {
    const double own = contours[i].spans.front().from.Z() - below + v.number("bottomOffset");
    const double bottom = (eachOwn ? own : w.h.bottom) + w.axialStock;
    if (bottom > w.h.top + 1e-9) return no(why, "Top below bottom");
    std::vector<Pass> made = contourPasses({contours[i]}, depthLevels(w.h.top, bottom, w.depths), s, &w.warnings);
    for (Pass& p : made) { p.area = int(i); passes.push_back(p); }
  }
  return finish(w, passes, out, why);
}

}  // namespace m2d

// ====================================================================== slot

bool slotCentre(const Region& outline, double tolerance, Contour& centre, double& width, std::string* why) {
  auto refuse = [&](const char* reason) { if (why) *why = reason; return false; };
  const Region r = regionOf(outline.loops);
  if (r.loops.empty()) return refuse("No slot");
  const double half = inradiusOf(r, 1e-5);
  if (half <= 1e-4) return refuse("No slot");
  width = 2 * half;
  // Drawn in to just short of closing up, a slot is a thin loop round its
  // middle line: one long side of that loop, moved over the last little
  // bit, is the middle line itself.
  const double e = std::max(half * 0.01, 2e-4);
  std::vector<Contour> thin;
  offsetRegion(r, half - e, CornerStyle::Round, tolerance, thin);
  const Contour* loop = nullptr;
  for (const Contour& c : thin) if (signedArea(c) > 0 && (!loop || lengthOf(c) > lengthOf(*loop))) loop = &c;
  if (!loop) return refuse("No slot");
  const std::size_t n = loop->spans.size();
  // The ends of the thin loop are tiny arcs; what lies between two of them
  // is a side.
  auto cap = [&](std::size_t i) { return lengthOf(loop->spans[i % n]) < 4 * e; };
  Contour sideLine;
  std::size_t start = n;
  for (std::size_t i = 0; i < n; ++i) if (cap(i) && !cap(i + 1)) { start = i + 1; break; }
  if (start == n) {
    sideLine = *loop;                // no ends: a slot that goes right round
  } else {
    for (std::size_t k = 0; k < n && !cap(start + k); ++k) sideLine.spans.push_back(loop->spans[(start + k) % n]);
  }
  const std::vector<Contour> middle = offsetContour(sideLine, e, CornerStyle::Round, tolerance);
  if (middle.empty()) return refuse("No slot");
  centre = middle.front();
  // One width all along: no part of the outline is further from the middle
  // line than half the width.
  for (const Contour& c : r.loops)
    for (const gp_Pnt& p : flatten(c, std::max(tolerance, 1e-4))) {
      double dist = 0;
      nearestAlong(centre, p.X(), p.Y(), &dist);
      if (dist > half * 1.02 + 2 * tolerance) return refuse("Not one width");
    }
  return true;
}

std::vector<Pass> slotPasses(const std::vector<Contour>& centres, const std::vector<double>& levels, const SlotSettings& s) {
  std::vector<Pass> passes;
  for (std::size_t ci = 0; ci < centres.size(); ++ci) {
    Contour c = centres[ci];
    if (c.spans.empty()) continue;
    if (!c.closed) {
      c = extended(c, s.extension, s.extension);
      // Started at whichever end is nearer a hint.
      double atStart = kInf, atEnd = kInf;
      for (const gp_Pnt& h : s.hints) {
        atStart = std::min(atStart, std::hypot(h.X() - c.spans.front().from.X(), h.Y() - c.spans.front().from.Y()));
        atEnd = std::min(atEnd, std::hypot(h.X() - c.spans.back().to.X(), h.Y() - c.spans.back().to.Y()));
      }
      if (atEnd < atStart) c = reversed(c);
    } else if (!s.hints.empty()) {
      gp_Pnt best = s.hints.front();
      double bestD = kInf;
      for (const gp_Pnt& h : s.hints) {
        double dist = 0;
        nearestAlong(c, h.X(), h.Y(), &dist);
        if (dist < bestD) { bestD = dist; best = h; }
      }
      c = startedAt(c, best);
    }
    for (double z : levels) {
      Pass p;
      p.path = atHeight(c, z);
      p.area = int(ci);
      p.leads = false;
      const double length = lengthOf(p.path);
      if (s.repeat) {
        // Back along the slot and through it once more, for what the
        // cutter's bending left on the first run.
        if (!c.closed) append(p.path, reversed(p.path));
        else append(p.path, atHeight(c, z));
      }
      if (s.backoff > 1e-9 && !c.closed) {
        const Contour last = partOf(atHeight(c, z), s.repeat ? 0 : length, s.repeat ? std::min(s.backoff, length) : std::max(0.0, length - s.backoff));
        append(p.path, last);
      }
      p.path.closed = c.closed && !s.repeat;
      passes.push_back(p);
    }
  }
  return passes;
}

namespace m2d {

StrategyDecl slotDecl() {
  using T = ParamType;
  Declare d("slot", "Slot", SharedTool | SharedOrientation | SharedHeights | SharedTolerance | SharedDepths | SharedRetracts | SharedRamp);
  d.without({"wallTaperAngle"});
  d.start("bottomFrom", "'selection'");
  d.start("rampType", "'profile'");
  d.at(ParamGroup::Geometry, "Slots");
  d.picks("slots", "Slots", "", "Each slot's floor or outline; or its middle line");
  d.at(ParamGroup::Passes, "Passes");
  d.add("backoff", "Back off", T::Length, "0 mm", "", "Step back from the end wall before lifting").least = 0;
  d.add("repeatPass", "Run twice", T::Flag, "0", "", "Once more, for what the cutter's bending left");
  d.add("slotExtension", "Extend", T::Length, "0 mm", "", "Open slots carried on at both ends").least = 0;
  d.add("floorStock", "Leave on floor", T::Length, "0 mm");
  return d.decl;
}

bool slotStrategy(const GenerateInput& in, Toolpath& out, std::string& why) {
  const Values& v = *in.values;
  const double tol = v.number("tolerance", 0.01);
  // A closed pick is a slot's outline; an open one is taken as its middle
  // line already.
  std::vector<Contour> centres, closed;
  for (const Selection& sel : selectionsOf(*in.job, *in.operation, "slots")) {
    std::vector<Contour> contours;
    if (sel.kind == SelectKind::Pockets || sel.kind == SelectKind::PocketRecognition) {
      std::vector<Area> areas;
      // One selection at a time, so that areas come from this one only.
      GenerateInput one = in;
      Operation op = *in.operation;
      op.picks.clear();
      op.picks["slots"].push_back(sel);
      one.operation = &op;
      if (!pickedAreas(one, "slots", tol, areas, why)) return false;
      for (const Area& a : areas) closed.insert(closed.end(), a.region.loops.begin(), a.region.loops.end());
      continue;
    }
    if (!selectionContours(sel, *in.model, *in.geometry, tol, contours, &why)) return false;
    for (const Contour& c : contours) (c.closed ? closed : centres).push_back(c);
  }
  for (const Region& r : regionsOf(closed)) {
    Contour centre;
    double width = 0;
    if (!slotCentre(r, tol, centre, width, &why)) return false;
    if (in.tool->diameter > width + 1e-6) return no(why, "Tool wider than slot");
    centres.push_back(centre);
  }
  if (centres.empty()) return no(why, "Pick a slot");
  double lowest = 0, highest = 0;
  spanOfHeights(centres, lowest, highest);
  Work w;
  if (!begin(in, w, &lowest, nullptr, why)) return false;
  SlotSettings s;
  s.toolDiameter = in.tool->diameter;
  s.backoff = v.number("backoff");
  s.repeat = v.flag("repeatPass");
  s.extension = v.number("slotExtension");
  s.hints = w.link.entry;
  s.tolerance = tol;
  const bool eachOwn = v.text("bottomFrom") == "selection" && !hasPicks(in, "bottomPick");
  std::vector<Pass> passes;
  for (std::size_t i = 0; i < centres.size(); ++i) {
    const double bottom = (eachOwn ? centres[i].spans.front().from.Z() + v.number("bottomOffset") : w.h.bottom) + v.number("floorStock");
    if (bottom > w.h.top + 1e-9) return no(why, "Top below bottom");
    for (Pass& p : slotPasses({centres[i]}, depthLevels(w.h.top, bottom, w.depths), s)) { p.area = int(i); passes.push_back(p); }
  }
  // The hints have chosen the ends; link() must not move the start of a
  // closed slot again, nor run every second one backwards.
  w.link.bothWays = false;
  return finish(w, passes, out, why);
}

}  // namespace m2d

// ===================================================================== trace

std::vector<Pass> tracePasses(const std::vector<Contour>& curves, const TraceSettings& s) {
  std::vector<Pass> passes;
  const double tol = std::max(s.tolerance, 1e-6);
  for (std::size_t ci = 0; ci < curves.size(); ++ci) {
    const Contour& c = curves[ci];
    if (c.spans.empty()) continue;
    double lowest = kInf, highest = -kInf;
    for (const Span& sp : c.spans) {
      lowest = std::min(lowest, std::min(sp.from.Z(), sp.to.Z()));
      highest = std::max(highest, std::max(sp.from.Z(), sp.to.Z()));
    }
    const bool level = highest - lowest < 1e-9;
    std::vector<Contour> paths;
    if (std::fabs(s.side) < 1e-9) paths.push_back(c);
    else {
      // Sideways in plan; each point then takes the height of the curve
      // beside it.
      for (const Contour& o : offsetContour(atHeight(c, 0), s.side, CornerStyle::Round, tol)) {
        if (level) { paths.push_back(atHeight(o, lowest)); continue; }
        std::vector<gp_Pnt> pts = flatten(o, tol);
        for (gp_Pnt& p : pts) p.SetZ(pointAlong(c, nearestAlong(c, p.X(), p.Y())).Z());
        Contour lifted;
        lifted.closed = o.closed;
        for (std::size_t i = 0; i + 1 < pts.size(); ++i)
          if (pts[i].Distance(pts[i + 1]) > 1e-9) lifted.spans.push_back(lineSpan(pts[i], pts[i + 1]));
        if (!lifted.spans.empty()) paths.push_back(lifted);
      }
    }
    for (Contour path : paths) {
      if (!path.closed && s.extension > 0) path = extended(path, s.extension, s.extension);
      // Stretches too steep are left out, which may part the path.
      std::vector<Contour> kept;
      if (s.maxAngle >= 90 - 1e-9) kept.push_back(path);
      else {
        const double limit = std::tan(s.maxAngle * kDeg);
        Contour run;
        for (const Span& sp : path.spans) {
          const double rise = std::fabs(sp.to.Z() - sp.from.Z());
          const double flat = std::sqrt(std::max(0.0, lengthOf(sp) * lengthOf(sp) - rise * rise));
          if (rise <= limit * flat + 1e-12) { run.spans.push_back(sp); continue; }
          if (!run.spans.empty()) kept.push_back(run);
          run.spans.clear();
        }
        if (!run.spans.empty()) kept.push_back(run);
        if (kept.size() == 1 && kept[0].spans.size() == path.spans.size()) kept[0].closed = path.closed;
      }
      // Only ever down, or only ever up: the path is parted wherever it
      // changes between the two, and the parts going the wrong way are run
      // from their other end.
      std::vector<Contour> runs;
      if (s.upDown == TraceSettings::UpDown::Both) runs = kept;
      else {
        for (const Contour& k : kept) {
          Contour run;
          int going = 0;
          auto flush = [&]() {
            if (run.spans.empty()) return;
            const bool wrong = s.upDown == TraceSettings::UpDown::Down ? going > 0 : going < 0;
            runs.push_back(wrong ? reversed(run) : run);
            run.spans.clear();
            going = 0;
          };
          for (const Span& sp : k.spans) {
            const double dz = sp.to.Z() - sp.from.Z();
            const int way = dz > 1e-9 ? 1 : dz < -1e-9 ? -1 : 0;
            if (way != 0 && going != 0 && way != going) flush();
            if (way != 0) going = way;
            run.spans.push_back(sp);
          }
          flush();
        }
      }
      for (const Contour& r : runs) {
        const int steps = std::max(1, s.stepdowns);
        for (int k = steps - 1; k >= 0; --k)
          for (int again = 0; again <= std::max(0, s.repeats); ++again) {
            // The higher passes first, each a step above the one after it.
            if (again > 0 && k > 0) continue;
            Pass p;
            p.path = r;
            for (Span& sp : p.path.spans) {
              sp.from.SetZ(sp.from.Z() + s.axialOffset + k * s.stepdown);
              sp.to.SetZ(sp.to.Z() + s.axialOffset + k * s.stepdown);
            }
            p.area = int(ci);
            p.leads = false;
            passes.push_back(p);
          }
      }
    }
  }
  return passes;
}

namespace m2d {

StrategyDecl followDecl() {
  using T = ParamType;
  Declare d("follow", "Follow curve", SharedTool | SharedOrientation | SharedHeights | SharedTolerance | SharedDirection | SharedRetracts);
  d.start("topFrom", "'selection'");
  d.start("bottomFrom", "'selection'");
  d.start("retractFrom", "'top'");
  d.at(ParamGroup::Geometry, "Curves");
  d.picks("curves", "Curves", "", "Edges or sketch curves, flat or not");
  d.at(ParamGroup::Passes, "Passes");
  d.choice("side", "Side", {"centre", "left", "right"}, "'centre'", "", "Of the curve, as its arrow runs");
  d.add("sideOffset", "Sideways by", T::Length, "tool_diameter / 2", "side != 'centre'").least = 0;
  d.add("axialOffset", "Up or down by", T::Length, "0 mm", "", "Negative cuts below the curve");
  d.add("curveExtension", "Extend", T::Length, "0 mm").least = 0;
  d.add("maxAngle", "Steepest", T::Angle, "90", "", "Steeper stretches are left out").most = 90;
  d.add("stepdowns", "Depths", T::Count, "1").least = 1;
  d.add("stepdown", "Depth per pass", T::Length, "1 mm", "stepdowns > 1").least = 0;
  d.choice("upDown", "Up and down", {"both", "down", "up"}, "'both'");
  d.add("repeatPasses", "Repeats", T::Count, "0", "", "The last pass again, this many times").least = 0;
  d.add("chamfer", "Break the edge", T::Flag, "0", "", "Run a tapered cutter along an edge");
  declareChamfer(d, "chamfer");
  return d.decl;
}

bool followStrategy(const GenerateInput& in, Toolpath& out, std::string& why) {
  const Values& v = *in.values;
  std::vector<Contour> curves;
  if (!pickedContours(in, "curves", v.number("tolerance", 0.01), curves, why)) return false;
  if (curves.empty()) return no(why, "Pick a curve");
  TraceSettings s;
  const std::string side = v.text("side");
  s.side = side == "left" ? v.number("sideOffset") : side == "right" ? -v.number("sideOffset") : 0;
  s.axialOffset = v.number("axialOffset");
  if (v.flag("chamfer")) {
    // The cutter's cone in place of its radius: out by where the cone meets
    // the wall, down by what makes the chamfer's width.
    ChamferSettings chamfer;
    chamfer.width = v.number("chamferWidth");
    chamfer.tipOffset = v.number("chamferTipOffset");
    double away = 0, below = 0;
    chamferPlace(toolOutline(*in.tool), chamfer, away, below);
    s.side = side == "right" ? -away : away;
    s.axialOffset -= below;
  }
  s.extension = v.number("curveExtension");
  s.maxAngle = v.number("maxAngle", 90);
  s.stepdowns = int(v.number("stepdowns", 1));
  s.stepdown = v.number("stepdown");
  const std::string ud = v.text("upDown");
  s.upDown = ud == "down" ? TraceSettings::UpDown::Down : ud == "up" ? TraceSettings::UpDown::Up : TraceSettings::UpDown::Both;
  s.repeats = int(v.number("repeatPasses"));
  s.tolerance = v.number("tolerance", 0.01);
  std::vector<Pass> passes = tracePasses(curves, s);
  if (passes.empty()) return no(why, "Nothing to follow");
  std::vector<Contour> paths;
  for (const Pass& p : passes) paths.push_back(p.path);
  double lowest = 0, highest = 0;
  spanOfHeights(paths, lowest, highest);
  Work w;
  if (!begin(in, w, &lowest, &highest, why)) return false;
  // Run against their arrows for a conventional cut; both ways is link()'s
  // own doing.
  if (w.direction == CutDirection::Conventional && s.upDown == TraceSettings::UpDown::Both)
    for (Pass& p : passes) p.path = reversed(p.path);
  w.link.ramp = RampKind::Plunge;
  w.link.order = PassOrder::AsGiven;
  return finish(w, passes, out, why);
}

}  // namespace m2d

// =================================================================== engrave

std::vector<Pass> engravePasses(const std::vector<Region>& regions, const ToolOutline& tool, const EngraveSettings& s) {
  std::vector<Pass> passes;
  const double tol = std::max(s.tolerance, 1e-6);
  int area = 0;
  for (const Region& given : regions) {
    const Region r = regionOf(given.loops);
    if (r.loops.empty()) continue;
    // How far from the sides the tool can ever be: half the widest part, or
    // as wide as the cutter is at the deepest it may go.
    const double widest = inradiusOf(r, tol);
    double reach = std::min(widest, tool.cuttingRadius);
    if (s.maxDepth > 0) reach = std::min(reach, radiusAt(tool, s.maxDepth, true));
    if (reach <= tol) continue;
    const double step = s.step > 0 ? s.step : std::max(reach / 40, 5 * tol);
    std::vector<double> at;            // the distances in from the sides that are worked out
    for (int j = 0; j * step < reach - 1e-9; ++j) at.push_back(j * step);
    if (reach < widest - 1e-9) at.push_back(reach);
    auto zAt = [&](double d) { return s.top - heightForRadius(tool, d); };

    // A corner of the region drawn in by a distance is a point as far from
    // one side as from the next: a point of the middle line, at that depth.
    struct Corner { double x, y, d, angle; int parent; bool child; };
    std::vector<std::vector<Corner>> corners(at.size());
    std::vector<std::vector<Contour>> rings(at.size());
    for (std::size_t j = 0; j < at.size(); ++j) {
      if (j == 0) rings[j] = r.loops;
      else offsetRegion(r, at[j], CornerStyle::Round, tol, rings[j]);
      for (const Contour& c : rings[j]) {
        const std::size_t n = c.spans.size();
        for (std::size_t i = 0; i < n && n > 1; ++i) {
          double ax = 0, ay = 0, bx = 0, by = 0;
          directionAt(c.spans[i], 1, ax, ay);
          directionAt(c.spans[(i + 1) % n], 0, bx, by);
          const double cross = ax * by - ay * bx, dot = ax * bx + ay * by;
          if (cross < 0.02) continue;          // only corners that turn inward have a middle line running into them
          corners[j].push_back({c.spans[i].to.X(), c.spans[i].to.Y(), at[j], 180 - std::atan2(cross, dot) / kDeg, -1, false});
        }
      }
    }
    // Each corner is joined to the one it came from a step further out.
    for (std::size_t j = 1; j < at.size(); ++j)
      for (Corner& c : corners[j]) {
        double best = 8 * (at[j] - at[j - 1]);
        for (std::size_t k = 0; k < corners[j - 1].size(); ++k) {
          const double dist = std::hypot(c.x - corners[j - 1][k].x, c.y - corners[j - 1][k].y);
          if (dist < best) { best = dist; c.parent = int(k); }
        }
        if (c.parent >= 0) corners[j - 1][std::size_t(c.parent)].child = true;
      }
    // From each deepest corner back out to the corner of the outline it
    // grew from: the tool runs up to nothing there, which leaves it sharp.
    for (std::size_t j = at.size(); j-- > 1;)
      for (const Corner& leaf : corners[j]) {
        if (leaf.child) continue;
        std::vector<gp_Pnt> line;
        const Corner* c = &leaf;
        std::size_t level = j;
        for (;;) {
          line.push_back(gp_Pnt(c->x, c->y, zAt(c->d)));
          if (c->parent < 0 || level == 0) break;
          c = &corners[level - 1][std::size_t(c->parent)];
          --level;
        }
        // A corner too open gets no run-up; a line that never reached the
        // outline is a stretch of middle line all the same.
        if (level == 0 && c->angle > s.sharpCornerAngle) continue;
        if (line.size() < 2) continue;
        Pass p;
        for (std::size_t i = line.size() - 1; i > 0; --i) p.path.spans.push_back(lineSpan(line[i], line[i - 1]));
        p.area = area;
        p.leads = false;
        passes.push_back(p);
      }
    // Where a ring has nothing inside it a step further in, the region is
    // closing up there: the ring itself lies along the middle line.
    for (std::size_t j = 1; j < at.size(); ++j) {
      const bool last = j + 1 == at.size();
      const double gap = last ? step : at[j + 1] - at[j];
      Region inner;
      if (!last) inner.loops = rings[j + 1];
      std::vector<Contour> thin;
      for (const Contour& c : rings[j]) {
        if (last || inner.loops.empty()) { thin.push_back(c); continue; }
        const std::vector<Contour> parts = clipped(c, [&](const gp_Pnt& p) { return distanceTo(inner, p.X(), p.Y()) > 2.5 * gap; },
                                                   std::max(gap, 4 * tol), tol);
        thin.insert(thin.end(), parts.begin(), parts.end());
      }
      // Both sides of a thin part come out; the second to be met is the
      // first again, the other way.
      std::vector<Contour> once;
      for (const Contour& t : thin) {
        const gp_Pnt mid = pointAlong(t, lengthOf(t) / 2);
        bool twin = false;
        if (!last)
          for (const Contour& have : once) {
            double dist = 0;
            nearestAlong(have, mid.X(), mid.Y(), &dist);
            if (dist < 2.5 * gap) twin = true;
          }
        if (!twin) once.push_back(t);
      }
      for (const Contour& t : once) {
        Pass p;
        p.path = atHeight(t, zAt(at[j]));
        p.area = area;
        p.leads = false;
        passes.push_back(p);
      }
    }
    ++area;
  }
  return passes;
}

namespace m2d {

StrategyDecl carveDecl() {
  using T = ParamType;
  Declare d("v-carve", "V-carve", SharedTool | SharedOrientation | SharedHeights | SharedTolerance | SharedDepths | SharedRetracts);
  d.without({"wallTaperAngle", "evenStepdowns", "finishingStepdowns", "finishingStepdown"});
  d.start("topFrom", "'selection'");
  d.start("bottomFrom", "'top'");
  d.start("bottomOffset", "-tool_diameter");
  d.start("retractFrom", "'top'");
  d.at(ParamGroup::Geometry, "Outlines");
  d.picks("regions", "Outlines", "", "Closed outlines: letters, faces, sketch profiles");
  d.picks("entry", "Enter near");
  d.at(ParamGroup::Passes, "Passes");
  d.add("sharpCornerAngle", "Sharp up to", T::Angle, "175", "", "Corners more open than this are left rounded").most = 180;
  d.add("carveStep", "Fineness", T::Length, "0 mm", "", "How closely the middle lines are followed; 0: chosen").least = 0;
  return d.decl;
}

bool carveStrategy(const GenerateInput& in, Toolpath& out, std::string& why) {
  const Values& v = *in.values;
  const double tol = v.number("tolerance", 0.01);
  std::vector<Area> areas;
  if (!pickedAreas(in, "regions", tol, areas, why)) return false;
  if (areas.empty()) return no(why, "Pick an outline");
  std::vector<Region> regions;
  double highest = -kInf;
  for (const Area& a : areas) {
    regions.push_back(a.region);
    highest = std::max(highest, a.region.loops.front().spans.front().from.Z());
  }
  Work w;
  if (!begin(in, w, nullptr, &highest, why)) return false;
  EngraveSettings s;
  s.top = w.h.top;
  s.maxDepth = w.h.top - w.h.bottom;
  s.sharpCornerAngle = v.number("sharpCornerAngle", 175);
  s.step = v.number("carveStep");
  s.tolerance = tol;
  const std::vector<Pass> full = engravePasses(regions, w.outline, s);
  if (full.empty()) return no(why, "Nothing to carve");
  double deepest = w.h.top;
  for (const Pass& p : full)
    for (const Span& sp : p.path.spans) deepest = std::min(deepest, std::min(sp.from.Z(), sp.to.Z()));
  // Several depths: the whole carving at each, with everything below the
  // depth raised to it. A pass an earlier depth already cut in full is not
  // cut again.
  std::vector<Pass> passes;
  double above = kInf;
  for (double level : depthLevels(w.h.top, deepest, w.depths)) {
    for (const Pass& p : full) {
      double low = kInf;
      for (const Span& sp : p.path.spans) low = std::min(low, std::min(sp.from.Z(), sp.to.Z()));
      if (low >= above - 1e-9) continue;
      Pass q = p;
      q.path = raisedTo(p.path, level);
      passes.push_back(q);
    }
    above = level;
  }
  w.link.ramp = RampKind::Plunge;
  w.link.bothWays = false;
  return finish(w, passes, out, why);
}

// ================================================================ edge break

StrategyDecl edgeBreakDecl() {
  using T = ParamType;
  Declare d("edge break", "Edge break", SharedTool | SharedOrientation | SharedHeights | SharedTolerance | SharedDirection |
            SharedRetracts | SharedLeads);
  d.start("topFrom", "'selection'");
  d.start("bottomFrom", "'selection'");
  d.start("retractFrom", "'top'");
  d.at(ParamGroup::Geometry, "Edges");
  d.picks("edges", "Edges", "", "The sharp edge; or the lower edge of a chamfer already in the model");
  d.picks("entry", "Enter near");
  declareContourSide(d);
  d.without({"compensation"});
  d.at(ParamGroup::Passes, "Side");
  d.choice("compensation", "Radius offset", {"in computer", "wear", "inverse wear"}, "'in computer'");
  declareChamfer(d, "");
  d.add("chamferClearance", "Keep clear by", T::Length, "0 mm", "", "Of the other picked edges").least = 0;
  return d.decl;
}

bool edgeBreakStrategy(const GenerateInput& in, Toolpath& out, std::string& why) {
  const Values& v = *in.values;
  const double tol = v.number("tolerance", 0.01);
  std::vector<Contour> edges;
  if (!pickedContours(in, "edges", tol, edges, why)) return false;
  if (edges.empty()) return no(why, "Pick an edge");
  ChamferSettings chamfer;
  chamfer.width = v.number("chamferWidth");
  chamfer.tipOffset = v.number("chamferTipOffset");
  chamfer.clearance = v.number("chamferClearance");
  const ToolOutline outline = toolOutline(*in.tool);
  double away = 0, below = 0;
  chamferPlace(outline, chamfer, away, below);
  if (away + chamfer.width > outline.cuttingRadius + 1e-9) return no(why, "Chamfer wider than the cutter");
  double lowest = 0, highest = 0;
  spanOfHeights(edges, lowest, highest);
  lowest -= below;
  Work w;
  if (!begin(in, w, &lowest, &highest, why)) return false;
  ContourSettings s = contourSettingsOf(w);
  s.toolRadius = away;
  s.roughingPasses = 1;
  s.finishingPasses = 0;
  std::vector<Pass> passes;
  for (std::size_t i = 0; i < edges.size(); ++i) {
    const double z = edges[i].spans.front().from.Z() - below;
    for (Pass& p : contourPasses({edges[i]}, {z}, s, &w.warnings)) {
      p.area = int(i);
      if (chamfer.clearance <= 0 || edges.size() < 2) { passes.push_back(p); continue; }
      // Left out where the cutter, as wide as it is at the edge, would come
      // nearer another picked edge than the clearance.
      const double keepOff = away + chamfer.width + chamfer.clearance;
      for (const Contour& part : clipped(p.path, [&](const gp_Pnt& q) {
             for (std::size_t k = 0; k < edges.size(); ++k) {
               if (k == i) continue;
               double dist = 0;
               nearestAlong(edges[k], q.X(), q.Y(), &dist);
               if (dist < keepOff - 1e-9) return false;
             }
             return true;
           }, std::max(0.5, 10 * tol), tol)) {
        Pass kept = p;
        kept.path = part;
        passes.push_back(kept);
      }
    }
  }
  w.link.ramp = RampKind::Plunge;
  return finish(w, passes, out, why);
}

}  // namespace m2d

// =============================================================== registering

namespace {

// A strategy made to work in an operation's own tool direction: it is given
// the setup as that direction sees it, and what it makes is turned back into
// the setup's coordinates, the tool axis with it.
StrategyFn oriented(bool (*fn)(const GenerateInput&, Toolpath&, std::string&)) {
  return [fn](const GenerateInput& in, Toolpath& out, std::string& why) {
    if (!in.values->flag("toolOrientation")) return fn(in, out, why);
    gp_Ax3 frame;
    if (!operationFrame(*in.values, *in.operation, *in.model, *in.geometry, frame, &why)) return false;
    SetupGeometry own = *in.geometry;
    gp_Trsf toOwn;
    toOwn.SetTransformation(frame);                // model coordinates into the operation's
    const gp_Trsf across = toOwn * in.geometry->toSetup.Inverted();        // the setup's into the operation's
    own.frame = frame;
    own.toSetup = toOwn;
    // The boxes are boxes in the setup's directions; turned, the boxes of
    // their corners are what is known of them.
    auto rebox = [&](gp_Pnt& lo, gp_Pnt& hi) {
      const gp_Pnt a = lo, b = hi;
      double l[3] = {kInf, kInf, kInf}, h[3] = {-kInf, -kInf, -kInf};
      for (int k = 0; k < 8; ++k) {
        const gp_Pnt p = gp_Pnt(k & 1 ? b.X() : a.X(), k & 2 ? b.Y() : a.Y(), k & 4 ? b.Z() : a.Z()).Transformed(across);
        const double c[3] = {p.X(), p.Y(), p.Z()};
        for (int i = 0; i < 3; ++i) { l[i] = std::min(l[i], c[i]); h[i] = std::max(h[i], c[i]); }
      }
      lo = gp_Pnt(l[0], l[1], l[2]);
      hi = gp_Pnt(h[0], h[1], h[2]);
    };
    rebox(own.modelLo, own.modelHi);
    rebox(own.stock.lo, own.stock.hi);
    own.stock.cx = (own.stock.lo.X() + own.stock.hi.X()) / 2;
    own.stock.cy = (own.stock.lo.Y() + own.stock.hi.Y()) / 2;
    GenerateInput turned = in;
    turned.geometry = &own;
    Toolpath made;
    if (!fn(turned, made, why)) return false;
    out = transformed(made, across.Inverted());
    return true;
  };
}

struct Listed { StrategyDecl (*decl)(); bool (*fn)(const GenerateInput&, Toolpath&, std::string&); };
const Listed kStrategies[] = {
  {faceDecl, faceStrategy},         {outlineDecl, outlineStrategy},     {pocketDecl, pocketStrategy},
  {clearDecl, clearStrategy},       {slotDecl, slotStrategy},           {followDecl, followStrategy},
  {carveDecl, carveStrategy},       {edgeBreakDecl, edgeBreakStrategy}, {threadDecl, threadStrategy},
  {boreDecl, boreStrategy},         {circleDecl, circleStrategy},       {drillDecl, drillStrategy},
};

}  // namespace

std::vector<StrategyDecl> mill2DStrategies() {
  std::vector<StrategyDecl> all;
  for (const Listed& l : kStrategies) all.push_back(l.decl());
  return all;
}

void registerMill2D() {
  for (const Listed& l : kStrategies) registerStrategy(l.decl(), oriented(l.fn));
}

}  // namespace fc::cam
