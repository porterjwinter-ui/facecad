// The manufacturing core: tools and their outlines, a setup worked out
// against a model, heights, what is read off the model, linking, time,
// formulas, and everything saved and read back.

#include "Cam.hpp"
#include "Features.hpp"

#include <BRepBndLib.hxx>
#include <Bnd_Box.hxx>
#include <TopoDS_Shape.hxx>
#include <gp_Ax2.hxx>

#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

using namespace fc::cam;

static int failures = 0;
static void check(bool ok, const std::string& what) {
  std::printf("  %-76s %s\n", what.c_str(), ok ? "ok" : "FAIL");
  if (!ok) failures++;
}
static bool near(double a, double b, double within = 1e-6) { return std::fabs(a - b) <= within; }
static std::string num(double v) {
  char buf[32];
  std::snprintf(buf, sizeof buf, "%.4f", v);       // shown to a person only; nothing reads it back
  return buf;
}

// The name of the flat face of a body that lies level at a height.
static bool levelFaceAt(const fc::Body& body, double z, fc::ElementKey& out) {
  for (const fc::ElementKey& k : body.keys()) {
    if (k.kind != fc::Kind::Face) continue;
    const TopoDS_Shape s = body.resolve(k).one();
    if (s.IsNull()) continue;
    Bnd_Box box;
    BRepBndLib::Add(s, box);
    double x0, y0, z0, x1, y1, z1;
    box.Get(x0, y0, z0, x1, y1, z1);
    if (std::fabs(z0 - z) < 1e-3 && std::fabs(z1 - z) < 1e-3) { out = k; return true; }
  }
  return false;
}

// A square pass, 20 on a side, started in the middle of its near side and
// run counter-clockwise: five straight spans.
static Pass squarePass(double z) {
  const gp_Pnt p[6] = {gp_Pnt(10, 0, z), gp_Pnt(20, 0, z), gp_Pnt(20, 20, z), gp_Pnt(0, 20, z), gp_Pnt(0, 0, z), gp_Pnt(10, 0, z)};
  Pass pass;
  for (int i = 0; i < 5; ++i) {
    Span s;
    s.from = p[i]; s.to = p[i + 1];
    pass.path.spans.push_back(s);
  }
  pass.path.closed = true;
  return pass;
}

// A strategy to generate with: the square at each depth, linked.
static bool squareStrategy(const GenerateInput& in, Toolpath& out, std::string& why) {
  HeightGround ground;
  if (!heightGround(*in.operation, *in.model, *in.geometry, ground, &why)) return false;
  HeightValues h;
  if (!resolveHeights(heightsFrom(*in.values), ground, h, &why)) return false;
  std::vector<Pass> passes;
  for (double z : depthLevels(h.top, h.bottom, depthsFrom(*in.values))) passes.push_back(squarePass(z));
  return link(passes, linkFrom(*in.values, h), out, &why);
}

int main() {
  std::printf("the manufacturing core\n");

  std::printf("\n-- tools\n");
  ToolLibrary library;
  library.name = "Shop";
  int flatId = 0;
  {
    const Tool flat = newTool(ToolKind::FlatMill, 10);
    const ToolOutline o = toolOutline(flat);
    check(o.error.empty() && near(radiusAt(o, 0), 5) && near(radiusAt(o, 12), 5) && near(heightAt(o, 3), 0) && near(heightAt(o, 5), 0),
          "a 10 mm flat end mill is 5 in radius from its tip up, and flat underneath");
    check(std::isinf(heightAt(o, 5.5)) && near(radiusAt(o, 41), 0), "there is none of it beyond its radius, nor above its top");
    check(near(o.cuttingHeight, flat.fluteLength) && near(o.height, flat.lengthBelowHolder) && near(o.widest, 5),
          "its cutting part is its flute length and it stands as long as it sticks out (" + num(o.height) + ")");

    Tool bull = newTool(ToolKind::BullNoseMill, 10);
    bull.cornerRadius = 2;
    const ToolOutline b = toolOutline(bull);
    check(near(radiusAt(b, 0), 3) && near(radiusAt(b, 2), 5) && near(radiusAt(b, 1), 3 + std::sqrt(3.0)),
          "a bull-nose, corner 2: radius 3 at the tip, 4.732 at height 1, 5 at height 2 (" + num(radiusAt(b, 1)) + ")");
    check(near(heightAt(b, 4), 2 - std::sqrt(3.0)) && near(heightAt(b, 2), 0), "and its corner is 0.268 up at radius 4");

    const Tool ball = newTool(ToolKind::BallMill, 10);
    const ToolOutline s = toolOutline(ball);
    check(near(radiusAt(s, 2), 4) && near(radiusAt(s, 5), 5) && near(radiusAt(s, 8), 5) && near(heightAt(s, 3), 1),
          "a ball: radius 4 at height 2, 5 from height 5 up; 1 up at radius 3 (" + num(radiusAt(s, 2)) + ")");

    Tool drill = newTool(ToolKind::Drill, 6);
    const ToolOutline d = toolOutline(drill);
    check(near(heightAt(d, 3), 3 / std::tan(59 * M_PI / 180)), "a 118 degree drill's point is 1.803 long (" + num(heightAt(d, 3)) + ")");
    check(near(stepoverForCusp(ball, 0.01), 2 * std::sqrt(0.01 * (10 - 0.01))), "a ball leaves a 0.01 ridge at a stepover of 0.632");
    Tool wrong = flat;
    wrong.diameter = 0;
    check(toolProblem(wrong) == "No diameter" && toolOutline(wrong).pieces.empty(), "a tool with no diameter says so and has no outline");

    TurningInsert insert;
    std::string why;
    check(insertFromCode("CNMG120408", insert, &why) && insert.shape == 'C' && near(insert.inscribedCircle, 12.7) &&
          near(insert.thickness, 4.76) && near(insert.cornerRadius, 0.8),
          "CNMG120408 is an 80 degree rhomb on a 12.7 circle, 4.76 thick, corner 0.8 " + why);
    const auto corners = insertOutline(insert);
    check(corners.size() == 4 && near(std::hypot(corners[1].first, corners[1].second), 12.7 / 2 * (1 / std::tan(40 * M_PI / 180) + 1 / std::tan(50 * M_PI / 180)), 1e-9),
          "its outline has four corners, each side 12.896 long");

    Tool mill = flat;
    mill.name = "10 flat";
    mill.presets.front().name = "Aluminium";
    mill.presets.front().spindleSpeed = 12000;
    mill.presets.front().feedCutting = 1200;
    mill.presets.front().feedPlunge = 300;
    mill.comment = "ends in a brace {";
    flatId = addTool(library, mill);
    bull.hasHolder = true;
    bull.holder.name = "ER32";
    bull.holder.segments.push_back({30, 40, 50, false});
    bull.profile.clear();
    const int bullId = addTool(library, bull);
    const int drillId = addTool(library, drill);
    check(findTool(library, flatId)->number == 1 && findTool(library, bullId)->number == 2 && findTool(library, drillId)->number == 3,
          "tools taken into a library are numbered 1, 2, 3");
    renumberTools(library, {drillId, bullId}, 10, 5);
    check(findTool(library, drillId)->number == 10 && findTool(library, bullId)->number == 15 && toolsNumbered(library, 10).size() == 1,
          "and renumbered from 10 in fives");
    ToolFilter filter;
    filter.text = "FLAT";
    check(searchTools(library, filter) == std::vector<int>{flatId}, "found by part of a name, in any case");

    const std::string saved = writeLibrary(library);
    ToolLibrary back;
    const bool read = readLibrary(saved, back, &why);
    check(read && writeLibrary(back) == saved, "a library saved and loaded is the same library " + why);
    check(read && back.tools.size() == 3 && back.tools[0].comment == mill.comment && back.tools[0].presets.front().feedCutting == 1200 &&
          back.tools[1].hasHolder && back.tools[1].holder.segments.size() == 1 && back.tools[1].cornerRadius == 2,
          "with its tools, their cutting data and their holders");
  }

  std::printf("\n-- formulas\n");
  {
    const Tool& flat = *findTool(library, flatId);
    const Names names = toolNames(flat);
    double v = 0;
    std::string why, word;
    check(evaluate("tool_diameter * 0.4", names, v, &why) && near(v, 4), "tool_diameter * 0.4 is 4 for a 10 mm tool " + why);
    check(evaluate("tool_type == 'face mill' ? tool_diameter * 0.95 : tool_diameter * 0.4", names, v, &why) && near(v, 4),
          "a condition on the kind of tool takes the right branch " + why);
    check(evaluate("tool_diameter * (tool_numberOfFlutes > 1 && tool_diameter >= 10 ? 0.5 : 1)", names, v, &why) && near(v, 5),
          "a condition inside a product is a factor, not a length " + why);
    check(evaluate("roundto(tool_diameter / 3; 0.01)", names, v, &why) && near(v, 3.33, 1e-9), "roundto(10 / 3; 0.01) is 3.33 " + why);
    check(evaluate("Math.sin(Math.PI / 2) * 2 + sin(90)", names, v, &why, false) && near(v, 3), "Math.sin is in radians, sin in degrees " + why);
    check(evaluateText("tool_diameter > 8 ? 'helix' : 'plunge'", names, word, &why) && word == "helix", "a formula can come to a word " + why);
    check(!evaluate("tool_diameter * nothing", names, v, &why) && !why.empty(), "an unknown name is refused: " + why);
    const std::vector<std::string> used = namesUsed("tool_type == 'face mill' ? stepover : Math.max(tolerance; 1)");
    check(used == std::vector<std::string>({"tool_type", "stepover", "tolerance"}), "the names a formula uses, without its words and functions");
  }

  std::printf("\n-- a setup on a 60 x 40 x 20 block\n");
  const fc::Body block = fc::makeBox(1, 60, 40, 20);
  Model model;
  model.body = &block;
  Setup setup;
  setup.frame.origin.from = PointRef::From::StockBox;
  setup.frame.origin.bx = BoxSide::Min; setup.frame.origin.by = BoxSide::Min; setup.frame.origin.bz = BoxSide::Max;
  setup.stock.kind = StockKind::RelativeBox;
  setup.stock.offsets = StockOffsets::SidesTopBottom;
  setup.stock.side = 1; setup.stock.top = 1; setup.stock.bottom = 1;
  SetupGeometry g;
  {
    std::string why;
    const bool ok = !block.isNull() && resolveSetup(setup, model, g, &why);
    check(ok, "the setup works out " + why);
    check(ok && near(g.stock.hi.X() - g.stock.lo.X(), 62, 1e-5) && near(g.stock.hi.Y() - g.stock.lo.Y(), 42, 1e-5) &&
          near(g.stock.hi.Z() - g.stock.lo.Z(), 22, 1e-5), "stock 1 bigger all round is 62 x 42 x 22");
    const gp_Pnt origin = g.frame.Location();
    check(ok && near(origin.X(), -1, 1e-5) && near(origin.Y(), -1, 1e-5) && near(origin.Z(), 21, 1e-5),
          "the origin, defined as the stock's low-X low-Y top corner, is at (-1, -1, 21) in the model");
    check(ok && near(g.stock.lo.X(), 0, 1e-5) && near(g.stock.lo.Y(), 0, 1e-5) && near(g.stock.hi.Z(), 0, 1e-5) &&
          near(g.modelLo.X(), 1, 1e-5) && near(g.modelHi.Z(), -1, 1e-5) && near(g.modelLo.Z(), -21, 1e-5),
          "so the stock's top is Z 0 and the model lies from Z -21 to -1");
    check(ok && near(g.toSetupPoint(gp_Pnt(0, 0, 0)).Z(), -21, 1e-5) && near(g.toModelPoint(gp_Pnt(0, 0, 0)).Z(), 21, 1e-5),
          "points go to setup coordinates and back");

    Heights h;
    h.clearance = {HeightFrom::Retract, 10};
    h.retract = {HeightFrom::StockTop, 5};
    h.feed = {HeightFrom::Top, 2};
    h.top = {HeightFrom::StockTop, 0};
    h.bottom = {HeightFrom::ModelBottom, -1};
    HeightGround ground;
    ground.modelTop = g.modelHi.Z(); ground.modelBottom = g.modelLo.Z();
    ground.stockTop = g.stock.hi.Z(); ground.stockBottom = g.stock.lo.Z();
    HeightValues hv;
    why.clear();
    const bool heights = resolveHeights(h, ground, hv, &why);
    check(heights && near(hv.retract, 5, 1e-5) && near(hv.clearance, 15, 1e-5) && near(hv.feed, 2, 1e-5) && near(hv.top, 0, 1e-5) &&
          near(hv.bottom, -22, 1e-5), "retract 5 above the stock top is 5; bottom 1 below the model bottom is -22 " + why);
    h.top = {HeightFrom::Bottom, 5};
    h.bottom = {HeightFrom::Top, -5};
    why.clear();
    check(!resolveHeights(h, ground, hv, &why) && !why.empty(), "heights that stand on each other are refused: " + why);

    fc::ElementKey top;
    std::vector<Contour> contours;
    why.clear();
    const bool found = levelFaceAt(block, 20, top) && faceContours(model, g, {top}, LoopFilter::All, false, 0.01, contours, &why);
    bool lines = found && contours.size() == 1 && contours[0].closed && contours[0].spans.size() == 4;
    if (lines) for (const Span& s : contours[0].spans) lines = lines && !s.arc && near(s.from.Z(), -1, 1e-5);
    check(lines, "the top face's outline is one closed chain of four lines, at Z -1 " + why);
    check(lines && near(signedArea(contours[0]), 2400, 1e-3) && near(lengthOf(contours[0]), 200, 1e-4),
          "running counter-clockwise seen from above: its area is +2400");

    std::vector<Contour> shadow;
    why.clear();
    const bool cast = silhouette(model, g, {}, LoopFilter::All, 0.05, shadow, &why);
    check(cast && shadow.size() == 1 && shadow[0].spans.size() == 4 && near(signedArea(shadow[0]), 2400, 1e-3),
          "the block's shadow down the tool is the same rectangle " + why);
    Region around;
    why.clear();
    const bool bounded = boundaryRegion(BoundaryKind::BoundingBox, model, g, {}, 0.05, around, &why);
    check(bounded && allows(around, 31, 21, 5, Containment::Inside) && !allows(around, 4, 21, 5, Containment::Inside) &&
          allows(around, 4, 21, 5, Containment::Centre) && allows(around, -3, 21, 5, Containment::Outside) &&
          !allows(around, -5, 21, 5, Containment::Outside), "a tool is held inside, on, or just outside the model's box " + why);
  }

  std::printf("\n-- pockets and holes\n");
  {
    const fc::Body pocketed = fc::cut(3, block, fc::makeBox(2, 20, 10, 10, gp_Pnt(20, 15, 15)));
    Model pm;
    pm.body = &pocketed;
    SetupGeometry pg;
    std::string why;
    std::vector<Pocket> pockets;
    const bool ok = !pocketed.isNull() && resolveSetup(setup, pm, pg, &why) && findPockets(pm, pg, PocketRule(), 0.01, pockets, &why);
    check(ok && pockets.size() == 1, "a block with one pocket has one pocket " + why);
    if (ok && pockets.size() == 1) {
      const Pocket& p = pockets[0];
      check(p.closed && p.openSpans.empty() && p.outline.spans.size() == 4 && near(signedArea(p.outline), 200, 1e-3),
            "it is closed, and its outline is 20 x 10");
      check(near(p.floor, -6, 1e-5) && near(p.top, -1, 1e-5) && near(p.minCornerRadius, 0),
            "its floor is 5 below its top (" + num(p.floor) + " to " + num(p.top) + "), its corners sharp");
      fc::ElementKey floor;
      std::vector<Pocket> picked;
      check(levelFaceAt(pocketed, 15, floor) && p.named && pocketed.resolve(p.floorFace).one().IsSame(pocketed.resolve(floor).one()) &&
            pocketsAt(pm, pg, {floor}, false, 0.01, picked, &why) && picked.size() == 1, "and it is the pocket its floor face names " + why);
      PocketRule shallow;
      shallow.maxDepth = 4;
      std::vector<Pocket> none;
      check(findPockets(pm, pg, shallow, 0.01, none, &why) && none.empty(), "a rule for pockets up to 4 deep leaves it out");
    }

    fc::Body drilled = block;
    const double at[3][3] = {{10, 10, 3}, {50, 30, 3}, {30, 20, 4}};
    for (int i = 0; i < 3; ++i)
      drilled = fc::cut(fc::FeatureId(20 + i), drilled, fc::makeCylinder(fc::FeatureId(10 + i), gp_Ax2(gp_Pnt(at[i][0], at[i][1], -5), gp_Dir(0, 0, 1)), at[i][2], 30));
    Model dm;
    dm.body = &drilled;
    SetupGeometry dg;
    std::vector<Hole> holes;
    why.clear();
    const bool drilledOk = !drilled.isNull() && resolveSetup(setup, dm, dg, &why) && findHoles(dm, dg, 0.01, holes, &why);
    check(drilledOk && holes.size() == 3, "a block with three holes has three holes " + why);
    if (drilledOk && holes.size() == 3) {
      bool all = true;
      for (const Hole& h : holes) all = all && h.through && near(h.depth, 20, 1e-5) && near(h.top.Z(), -1, 1e-5) && h.axis.Z() < -0.999999;
      check(all, "each right through, 20 deep, opening at the top face, pointing down");
      check(near(holes[0].top.X(), 11, 1e-5) && near(holes[0].top.Y(), 11, 1e-5) && near(holes[0].diameter, 6, 1e-6),
            "the first, by place, is the 6 mm one at (11, 11)");
      const std::vector<HoleGroup> groups = groupHoles(holes);
      check(groups.size() == 2 && near(groups[0].diameter, 6, 1e-6) && groups[0].holes.size() == 2 && near(groups[1].diameter, 8, 1e-6) &&
            groups[1].holes.size() == 1, "grouped by diameter: two of 6, one of 8");
      check(orderHoles(holes, {0, 1, 2}, HoleOrder::ByX, true) == std::vector<int>({2, 1, 0}), "ordered along X, and backwards");
    }
  }

  std::printf("\n-- linking\n");
  {
    LinkSettings s;
    s.heights.clearance = 15; s.heights.retract = 5; s.heights.feed = 2; s.heights.top = 0; s.heights.bottom = -4;
    s.leadIn.on = true; s.leadIn.radius = 2; s.leadIn.sweep = 90;
    s.leadOut = s.leadIn;
    s.ramp = RampKind::Plunge;
    s.retract = RetractPolicy::Full;
    const std::vector<Pass> passes = {squarePass(-2), squarePass(-4)};
    Toolpath path;
    std::string why;
    const bool ok = link(passes, s, path, &why);
    // For each pass: over, down to the feed height, plunge, lead-in, five
    // cuts, lead-out, up -- one move fewer for the second, which is already
    // up -- and at the end up to the clearance height.
    check(ok && path.moves.size() == 23, "a square at two depths, arcs in and out, full retracts: 23 moves (" + std::to_string(path.moves.size()) + ") " + why);
    int cuts = 0, arcs = 0, rapids = 0;
    for (const Move& m : path.moves) {
      cuts += m.kind == Move::Kind::Cut;
      arcs += (m.kind == Move::Kind::LeadIn || m.kind == Move::Kind::LeadOut) && m.arc;
      rapids += m.kind == Move::Kind::Rapid;
    }
    check(cuts == 10 && arcs == 4 && rapids == 7, "ten cuts, four lead arcs, seven rapids");
    FeedRates f;
    const PathMeasure pm = measure(path, f);
    // By hand. Feed: plunges 4 and 6, four quarter arcs of radius 2, two
    // squares of 80. Rapid: 13 down, 7 up, 4 across, 3 down, 9 up, 10 up.
    const double feedByHand = 4 + 6 + 4 * (M_PI * 2 / 2) + 160, rapidByHand = 13 + 7 + 4 + 3 + 9 + 10;
    check(ok && near(pm.feedLength, feedByHand, 1e-6) && near(pm.rapidLength, rapidByHand, 1e-6),
          "feed length " + num(pm.feedLength) + " (by hand " + num(feedByHand) + "), rapid " + num(pm.rapidLength) + " (" + num(rapidByHand) + ")");
    check(ok && pm.any && near(pm.lo.Z(), -4) && near(pm.hi.Z(), 15) && near(pm.lo.X(), 0) && near(pm.hi.X(), 20),
          "it stays between Z -4 and 15, X 0 and 20");

    const std::string saved = writeToolpath(path);
    Toolpath back;
    check(readToolpath(saved, back, &why) && writeToolpath(back) == saved && back.moves.size() == path.moves.size() && back.passes.size() == 2,
          "a toolpath saved and loaded is the same toolpath " + why);

    const std::vector<Pass> again = passesOf(path);
    check(again.size() == 2 && again[0].path.closed && again[0].path.spans.size() == 5 && near(lengthOf(again[1].path), 80),
          "taken apart again it is the two passes it was made from");
    Toolpath fewer, turned;
    check(deletePasses(path, {0}, s, fewer, &why) && passesOf(fewer).size() == 1 && fewer.moves.size() == 12,
          "with the first pass deleted, one pass is left, linked afresh: 12 moves");
    check(reverseDirection(path, s, turned, &why) && passesOf(turned).size() == 2 && signedArea(passesOf(turned)[0].path) < 0,
          "reversed, it runs clockwise");
    Region half;
    {
      Contour r;
      r.closed = true;
      const gp_Pnt c[5] = {gp_Pnt(-10, -10, 0), gp_Pnt(10, -10, 0), gp_Pnt(10, 30, 0), gp_Pnt(-10, 30, 0), gp_Pnt(-10, -10, 0)};
      for (int i = 0; i < 4; ++i) { Span sp; sp.from = c[i]; sp.to = c[i + 1]; r.spans.push_back(sp); }
      half.loops.push_back(r);
    }
    Toolpath trimmed;
    const bool cut = trimToRegion(path, half, Keep::Inside, s, trimmed, &why);
    const std::vector<Pass> left = cut ? passesOf(trimmed) : std::vector<Pass>();
    check(cut && left.size() == 2 && !left[0].path.closed && near(lengthOf(left[0].path), 40),
          "trimmed to the half left of X 10, each pass is the open 40 that lies there " + why);

    // A helix: down 7 from the feed height at 3 degrees, round a circle of 8.
    LinkSettings hs = s;
    hs.leadIn.on = hs.leadOut.on = false;
    hs.ramp = RampKind::Helix;
    hs.rampAngle = 3;
    hs.rampDiameter = 8;
    hs.rampClearance = 2;
    Toolpath spiral;
    const bool helix = link({squarePass(-5)}, hs, spiral, &why);
    double along = 0, lastZ = 0, firstZ = 0;
    gp_Pnt pos, end;
    bool placed = false, begun = false;
    int turns = 0;
    for (const Move& m : spiral.moves) {
      if (m.kind == Move::Kind::Ramp && placed) {
        if (!begun) { firstZ = pos.Z(); begun = true; }
        // The way round, flat: an arc's length less what it climbs.
        Toolpath one;
        Move from; from.kind = Move::Kind::Rapid; from.to = pos;
        one.moves = {from, m};
        const double len = measure(one, f).feedLength, dz = m.to.Z() - pos.Z();
        along += std::sqrt(std::max(0.0, len * len - dz * dz));
        lastZ = m.to.Z();
        end = m.to;
        ++turns;
      }
      if (isMotion(m.kind)) { pos = m.to; placed = true; }
    }
    check(helix && turns > 0 && near(firstZ, 2) && near(lastZ, -5) && near(end.X(), 10, 1e-6) && near(end.Y(), 0, 1e-6),
          "a helix ramp starts at the feed height and reaches the depth where the pass starts " + why);
    check(helix && along > 0 && near(std::atan(7 / along) * 180 / M_PI, 3, 1e-6),
          "at the angle given: " + num(along > 0 ? std::atan(7 / along) * 180 / M_PI : 0) + " degrees over " + std::to_string(turns) + " arcs");
    hs.rampDiameter = 0;
    check(!link({squarePass(-5)}, hs, spiral, &why), "a helix with no diameter is refused");
  }

  std::printf("\n-- passes\n");
  {
    std::vector<gp_Pnt> ring;
    for (int i = 0; i < 64; ++i) ring.emplace_back(10 * std::cos(2 * M_PI * i / 64), 10 * std::sin(2 * M_PI * i / 64), 0);
    const Contour fitted = fitArcs(ring, true, 0.02);
    bool two = fitted.closed && fitted.spans.size() == 2;
    if (two) for (const Span& s : fitted.spans) two = two && s.arc && s.ccw && near(radiusOf(s), 10, 1e-9) && near(s.cx, 0, 1e-9) && near(s.cy, 0, 1e-9) && near(sweepOf(s), M_PI, 1e-9);
    check(two, "a 64-sided polygon of a circle is fitted back as two half-turn arcs (" + std::to_string(fitted.spans.size()) + " spans)");
    check(fitArcs(ring, true, 0.001).spans.size() == 64, "but not within a tolerance tighter than its chords stray");
    const std::vector<gp_Pnt> square = {gp_Pnt(0, 0, 0), gp_Pnt(5, 0, 0), gp_Pnt(10, 0, 0), gp_Pnt(10, 10, 0), gp_Pnt(0, 10, 0)};
    const Contour sq = fitArcs(square, true, 0.02);
    bool straight = sq.spans.size() == 4;
    for (const Span& s : sq.spans) straight = straight && !s.arc;
    check(straight, "a square stays four lines, the point in the middle of a side gone");

    DepthSettings d;
    d.maxStepdown = 10;
    check(depthLevels(0, -23, d) == std::vector<double>({-10, -20, -23}), "23 deep at 10 a pass: -10, -20, -23");
    d.even = true;
    const std::vector<double> even = depthLevels(0, -23, d);
    check(even.size() == 3 && near(even[0], -23.0 / 3) && near(even[2], -23), "shared out evenly: three of 7.667");
    d.even = false; d.finishingSteps = 2; d.finishingStepdown = 0.5;
    check(depthLevels(0, -23, d) == std::vector<double>({-10, -20, -22, -22.5, -23}), "with two finishing depths of 0.5: -10, -20, -22, -22.5, -23");
    const std::vector<SidePass> sides = sidePasses(2, 4, 2, 0.5, true);
    check(sides.size() == 5 && near(sides[0].offset, 5) && near(sides[1].offset, 1) && near(sides[2].offset, 0.5) && sides[3].finishing &&
          near(sides[3].offset, 0) && sides[4].repeat, "two roughing passes, two finishing passes and a repeat, outermost first");
    check(materialOnRight(CutDirection::Climb, true) && !materialOnRight(CutDirection::Conventional, true) &&
          signedArea(directed(squarePass(0).path, true, true)) < 0, "climbing round a boss with a right-hand cutter goes clockwise");

    // Time: 100 at 500 a minute, a rapid of 50 at 5000, a plunge of 10 at 100, a dwell of 2 seconds.
    Toolpath p;
    auto go = [&](Move::Kind k, double x, double y, double z) { Move m; m.kind = k; m.to = gp_Pnt(x, y, z); p.moves.push_back(m); };
    go(Move::Kind::Rapid, 0, 0, 10);
    go(Move::Kind::Cut, 100, 0, 10);
    go(Move::Kind::Rapid, 100, 50, 10);
    go(Move::Kind::Plunge, 100, 50, 0);
    Move wait; wait.kind = Move::Kind::Dwell; wait.value = 2;
    p.moves.push_back(wait);
    FeedRates f;
    f.cutting = 500; f.plunge = 100; f.rapid = 5000;
    const PathMeasure pm = measure(p, f);
    check(near(pm.feedTime, 18) && near(pm.rapidTime, 0.6) && near(pm.dwellTime, 2) && near(pm.time(), 20.6),
          "12 s of cutting, 6 of plunging, 0.6 of rapid and a 2 s dwell: 20.6 s (" + num(pm.time()) + ")");
    f.scale = 2;
    check(near(measure(p, f).feedTime, 9), "at twice the feeds, half the feed time");
    Cycle peck;
    peck.kind = Cycle::Kind::DeepPeck;
    peck.at = gp_Pnt(0, 0, 2); peck.clearance = 10; peck.bottom = -10; peck.peck = 5; peck.feed = 100;
    int bites = 0;
    for (const Move& m : expandCycle(peck)) bites += m.kind == Move::Kind::Plunge;
    check(bites == 3, "a 12 deep hole pecked 5 at a time takes three bites");
  }

  std::printf("\n-- in-process stock\n");
  {
    Mesh mesh;
    std::string why;
    const bool meshed = shapeMesh(stockSolid(g, &why), g, 0.1, mesh, &why);
    StockModel stock = meshed ? stockFromMesh(mesh, 1.0) : StockModel();
    check(meshed && stock.nx == 62 && stock.ny == 42 && near(stockVolume(stock), 62.0 * 42 * 22, 1e-6), "the stock on a 1 mm grid holds 62 x 42 x 22 " + why);
    Toolpath slot;
    auto go = [&](Move::Kind k, double x, double y, double z) { Move m; m.kind = k; m.to = gp_Pnt(x, y, z); slot.moves.push_back(m); };
    go(Move::Kind::Rapid, 10, 21, 5);
    go(Move::Kind::Plunge, 10, 21, -2);
    go(Move::Kind::Cut, 50, 21, -2);
    const ToolOutline flat = toolOutline(*findTool(library, flatId));
    const CutResult cut = cutStock(stock, slot, flat);
    const double byHand = (40 * 10 + M_PI * 25) * 2;
    check(meshed && std::fabs(cut.volume - byHand) < 0.05 * byHand && cut.skipped == 0 && cut.rapidsInStock == 0,
          "a 10 wide slot 40 long and 2 deep takes " + num(cut.volume) + " out of it (by hand " + num(byHand) + ")");
    check(meshed && near(dropTool(stock, flat, 30, 21), -2) && near(dropTool(stock, flat, 30, 6), 0) && near(highestAlong(stock, gp_Pnt(12, 21, 0), gp_Pnt(48, 21, 0), 2), -2),
          "the tool now comes down to -2 in the slot and to 0 beside it");
  }

  std::printf("\n-- operations, generating, and a job saved and loaded\n");
  {
    StrategyDecl decl;
    decl.name = "test square";
    decl.label = "Square";
    decl.params = sharedMilling2D();
    ParamDecl stepover;
    stepover.name = "stepover"; stepover.label = "Stepover"; stepover.def = "tool_diameter * 0.4";
    decl.params.push_back(stepover);
    registerStrategy(decl, squareStrategy);

    Job job;
    job.tools = library;
    Machine mill;
    mill.id = newId(job);
    mill.name = "Three axis";
    const char letters[3] = {'X', 'Y', 'Z'};
    mill.items.push_back({});
    for (int i = 0; i < 3; ++i) {
      MachineItem axis;
      axis.kind = MachineItem::Kind::LinearAxis;
      axis.coordinate = letters[i];
      axis.dx = i == 0; axis.dy = i == 1; axis.dz = i == 2;
      axis.least = -200; axis.most = 200; axis.rapidFeed = 8000 + 1000 * i;
      axis.parent = i == 2 ? 0 : i;            // X on the bed, Y on X, Z on the column
      mill.items.push_back(axis);
    }
    MachineItem head; head.kind = MachineItem::Kind::Head; head.parent = 3;
    MachineItem table; table.kind = MachineItem::Kind::Table; table.parent = 2;
    mill.items.push_back(head);
    mill.items.push_back(table);
    job.machines.push_back(mill);
    check(machineProblem(mill).empty() && toolChain(mill) == std::vector<int>{3} && workChain(mill) == std::vector<int>({1, 2}) &&
          near(rapidOf(mill), 8000) && beyondTravel(mill, {{'Y', 250}}) == 'Y',
          "a machine: Z carries the head, X and Y the table; its rapid is its slowest axis's " + machineProblem(mill));
    const gp_Pnt tip = gp_Pnt(0, 0, 0).Transformed(toolPlacement(mill, {{'X', 10}, {'Z', -5}}));
    check(near(tip.X(), -10) && near(tip.Z(), -5), "the table moved 10 along X puts the tool 10 back along X on the work");

    Setup& s = addSetup(job, SetupKind::Milling, "Top side");
    s.frame = setup.frame;
    s.stock = setup.stock;
    s.machine = mill.id;
    s.program = "1001";
    s.workOffset = 1;
    const int folder = addFolder(job, s, "Roughing");
    const int opId = addOperation(job, s, "test square", flatId, folder);
    const int manual = addManual(job, s, {ManualKind::OptionalStop, "check the part", 0});
    Pattern rows;
    rows.kind = PatternKind::Linear;
    rows.direction1.from = AxisRef::From::ModelX;
    rows.spacing1 = 25; rows.count1 = 3;
    const int pattern = addPattern(job, s, "Three along X", rows);
    const int second = addOperation(job, s, "test square", flatId, pattern);
    Operation* op = findOperation(job, opId);
    op->preset = "Aluminium";
    op->values["multipleDepths"] = "1";
    op->values["maximumStepdown"] = "tool_diameter";
    op->values["bottomFrom"] = "stock top";
    op->values["bottomOffset"] = "-25 mm";
    op->notes = "first cut";
    fc::ElementKey top;
    Selection picked;
    picked.kind = SelectKind::FaceContours;
    if (levelFaceAt(block, 20, top)) picked.keys.push_back(top);
    op->picks["contours"].push_back(picked);

    Values values;
    std::string why;
    const bool resolved = resolveParams(decl, *op, *findTool(job.tools, flatId), nullptr, values, &why);
    check(resolved && near(values.number("stepover"), 4) && near(values.number("feedCutting"), 1200) && near(values.number("feedLeadIn"), 1200) &&
          near(values.number("feedPlunge"), 300) && values.text("coolant") == "flood" && near(values.number("maximumStepdown"), 10),
          "an operation's settings work out from the tool: stepover 4, feed 1200, plunge 300 " + why);
    check(resolved && !values.applies("leadOutRadius") && values.applies("maximumStepdown") && !values.applies("finishingStepdown") &&
          !values.applies("bottomPick"), "and each setting knows whether it applies");
    Defaults mine;
    mine.user["test square"]["stepover"] = "tool_diameter * 0.25";
    Values own;
    check(resolveParams(decl, *op, *findTool(job.tools, flatId), &mine, own, &why) && near(own.number("stepover"), 2.5),
          "a person's own default wins over the strategy's");
    Operation bad = *op;
    bad.values["stepover"] = "stepover * 2";
    why.clear();
    check(!resolveParams(decl, bad, *findTool(job.tools, flatId), nullptr, values, &why) && !why.empty(), "a setting that names itself is refused: " + why);

    why.clear();
    const bool made = generate(job, opId, model, nullptr, &why) && generate(job, second, model, nullptr, &why);
    op = findOperation(job, opId);
    check(made && op->state == OperationState::Valid && passesOf(op->path).size() == 3,
          "generated: valid, with a pass at each of -10, -20 and -25 " + why);
    check(markOutOfDate(job, model) == 0, "nothing has changed, so nothing is out of date");
    op->values["tolerance"] = "0.02 mm";
    check(markOutOfDate(job, model) == 1 && op->state == OperationState::OutOfDate && worstState(*findNode(s, folder)) == OperationState::OutOfDate,
          "a setting changed puts it, and its folder, out of date");
    check(generate(job, opId, model, nullptr, &why) && op->state == OperationState::Valid, "generating again makes it valid");
    const fc::Body taller = fc::makeBox(1, 60, 40, 30);
    Model changed;
    changed.body = &taller;
    findOperation(job, second)->locked = true;
    check(markOutOfDate(job, changed) == 1 && op->state == OperationState::OutOfDate && findOperation(job, second)->state == OperationState::Valid,
          "the model changed puts it out of date, and leaves a protected one alone");
    generate(job, opId, model, nullptr, &why);

    TimeSettings t;
    const MachiningTime time = machiningTime(job, operationIds(s), t);
    FeedRates f;
    operationFeeds(job, *op, nullptr, f);
    f.rapid = t.rapidFeed;
    check(time.toolChanges == 1 && near(f.cutting, 1200) && time.feedDistance > 240 && near(time.feedTime + time.rapidTime,
          measure(op->path, f).time() + measure(findOperation(job, second)->path, f).time(), 1e-6),
          "machining time is the two operations' time, and one tool change (" + num(time.total()) + " s)");
    const SetupSheet sheet = setupSheet(job, s, g, t);
    check(sheet.operations.size() == 2 && sheet.tools.size() == 1 && sheet.tools[0].operations == 2 && near(sheet.stockSize[0], 62, 1e-5) &&
          near(sheet.partSize[2], 20, 1e-5) && near(sheet.lowestZ, -25, 1e-5) && near(sheet.operations[0].spindleSpeed, 12000),
          "the setup sheet lists two operations, one tool, the stock and part sizes, the lowest Z");

    NcProgram program;
    program.id = newId(job);
    program.name = "1001";
    program.operations = {opId, manual, second};
    job.programs.push_back(program);
    std::vector<ProgramStep> steps;
    why.clear();
    const bool stepped = programSteps(job, program, model, steps, &why);
    check(stepped && steps.size() == 5 && steps[0].node == opId && steps[0].toolChange && steps[1].manual && steps[2].copy == 0 &&
          steps[4].copy == 2 && !steps[2].toolChange && steps[0].workOffset == 1,
          "a program's steps: the operation, the stop, then the pattern's three copies, one tool change " + why);
    check(stepped && steps.size() == 5 && near(gp_Pnt(0, 0, 0).Transformed(steps[4].placement).X(), 50), "the third copy 50 along X");

    const std::string saved = writeJob(job);
    Job back;
    why.clear();
    const bool read = readJob(saved, back, &why);
    check(read && writeJob(back) == saved, "a job saved and loaded is the same job " + why);
    const Operation* same = read ? findOperation(back, opId) : nullptr;
    check(same && same->values == op->values && same->preset == "Aluminium" && same->notes == "first cut" && same->state == OperationState::Valid &&
          same->stamp == op->stamp && same->path.moves.size() == op->path.moves.size() && same->picks.count("contours") == 1 &&
          same->picks.at("contours")[0].keys == picked.keys,
          "its operation has its settings, its picks, its state and its toolpath");
    check(read && back.tools.tools.size() == 3 && back.machines.size() == 1 && back.machines[0].items.size() == 6 && back.setups.size() == 1 &&
          back.setups[0].items.size() == 3 && back.programs.size() == 1 && back.programs[0].operations == program.operations &&
          back.nextId == job.nextId && markOutOfDate(back, model) == 0, "and its tools, machine, setup tree and program; nothing in it is out of date");

    const Template kept = makeTemplate(job, {opId}, "Square rough", "three depths");
    Template again;
    const std::vector<int> used = readTemplate(writeTemplate(kept), again, &why) ? useTemplate(job, s, again) : std::vector<int>();
    check(used.size() == 1 && findOperation(job, used[0])->values == findOperation(job, opId)->values && findOperation(job, used[0])->tool == flatId &&
          findOperation(job, used[0])->picks.empty(), "an operation kept as a template comes back with its settings and tool, without its picks " + why);
    Defaults readBack;
    check(readDefaults(writeDefaults(mine), readBack, &why) && readBack.user == mine.user, "a person's defaults save and load");
  }

  std::printf("\n%s\n", failures ? "FAILED" : "all ok");
  return failures ? 1 : 0;
}
