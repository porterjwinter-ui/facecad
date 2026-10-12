// The flat milling strategies and drilling: offsets of contours and regions,
// each strategy's passes on typed geometry, drilling cycles, the kinds of
// hole a model has, and a few operations generated whole through the core.

#include "Cam.hpp"
#include "CamMill2D.hpp"
#include "Features.hpp"

#include <BRepBndLib.hxx>
#include <Bnd_Box.hxx>
#include <TopoDS_Shape.hxx>
#include <gp_Ax2.hxx>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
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

static Span line(double x0, double y0, double x1, double y1, double z = 0) {
  Span s;
  s.from = gp_Pnt(x0, y0, z); s.to = gp_Pnt(x1, y1, z);
  return s;
}
// A closed outline through corners, counter-clockwise as given.
static Contour polygon(const std::vector<std::pair<double, double>>& p, double z = 0) {
  Contour c;
  c.closed = true;
  for (std::size_t i = 0; i < p.size(); ++i) {
    const auto& a = p[i];
    const auto& b = p[(i + 1) % p.size()];
    c.spans.push_back(line(a.first, a.second, b.first, b.second, z));
  }
  return c;
}
static Contour rect(double x0, double y0, double x1, double y1, double z = 0) {
  return polygon({{x0, y0}, {x1, y0}, {x1, y1}, {x0, y1}}, z);
}
static Region regionWith(const std::vector<Contour>& loops) {
  Region r;
  r.loops = loops;
  return r;
}
static int arcsIn(const Contour& c) {
  int n = 0;
  for (const Span& s : c.spans) n += s.arc;
  return n;
}

// Paths as short straight pieces, to measure distances to.
struct Piece { double x0, y0, x1, y1; };
static void addPieces(const Contour& c, std::vector<Piece>& out, double tol = 0.01) {
  const std::vector<gp_Pnt> p = flatten(c, tol);
  for (std::size_t i = 0; i + 1 < p.size(); ++i) out.push_back({p[i].X(), p[i].Y(), p[i + 1].X(), p[i + 1].Y()});
}
static double distanceTo(const std::vector<Piece>& pieces, double x, double y) {
  double best = std::numeric_limits<double>::infinity();
  for (const Piece& s : pieces) {
    const double dx = s.x1 - s.x0, dy = s.y1 - s.y0, len2 = dx * dx + dy * dy;
    const double t = len2 > 0 ? std::clamp(((x - s.x0) * dx + (y - s.y0) * dy) / len2, 0.0, 1.0) : 0.0;
    best = std::min(best, std::hypot(x - (s.x0 + t * dx), y - (s.y0 + t * dy)));
  }
  return best;
}
// How far inside a region a point is; negative outside it.
static double depthIn(const Region& r, double x, double y) {
  const double d = distanceTo(r, x, y);
  return inside(r, x, y) ? d : -d;
}
// The height of a path at its point nearest (x, y).
static double heightAt(const Contour& c, double x, double y) {
  double best = std::numeric_limits<double>::infinity(), z = 0;
  for (const Span& s : c.spans)
    for (int k = 0; k <= 200; ++k) {
      const gp_Pnt p = pointAt(s, k / 200.0);
      const double d = std::hypot(p.X() - x, p.Y() - y);
      if (d < best) { best = d; z = p.Z(); }
    }
  return z;
}
static double lowestOf(const Contour& c) {
  double z = std::numeric_limits<double>::infinity();
  for (const Span& s : c.spans) z = std::min(z, std::min(s.from.Z(), s.to.Z()));
  return z;
}

int main() {
  std::printf("flat milling and drilling\n");

  std::printf("\n-- offsets\n");
  {
    bool fell = true;
    std::vector<Contour> in, out, sharp;
    const Region box = regionWith({rect(0, 0, 40, 20)});
    offsetRegion(box, 3, CornerStyle::Round, 0.01, in, &fell);
    check(in.size() == 1 && in[0].closed && in[0].spans.size() == 4 && arcsIn(in[0]) == 0 && near(signedArea(in[0]), 34 * 14, 1e-6) && !fell,
          "a 40 x 20 rectangle drawn in by 3 is a 34 x 14 rectangle, worked out exactly");
    offsetRegion(box, -3, CornerStyle::Round, 0.01, out, &fell);
    check(out.size() == 1 && out[0].spans.size() == 8 && arcsIn(out[0]) == 4 && near(signedArea(out[0]), 800 + 360 + 9 * M_PI, 1e-6) && !fell,
          "grown by 3 with round corners: four sides and four arcs, area 1188.27 (" + num(out.empty() ? 0 : signedArea(out[0])) + ")");
    offsetRegion(box, -3, CornerStyle::Sharp, 0.01, sharp, &fell);
    check(sharp.size() == 1 && sharp[0].spans.size() == 4 && near(signedArea(sharp[0]), 46 * 26, 1e-6),
          "grown by 3 with sharp corners: a 46 x 26 rectangle");

    std::vector<Contour> ell;
    offsetRegion(regionWith({polygon({{0, 0}, {40, 0}, {40, 20}, {20, 20}, {20, 40}, {0, 40}})}), 3, CornerStyle::Round, 0.01, ell, &fell);
    check(ell.size() == 1 && ell[0].spans.size() == 7 && arcsIn(ell[0]) == 1 && near(signedArea(ell[0]), 756 + 9 - 9 * M_PI / 4, 1e-6) && !fell,
          "an L drawn in by 3: six sides and an arc round its inside corner, area 757.93 (" + num(ell.empty() ? 0 : signedArea(ell[0])) + ")");

    std::vector<Contour> island;
    offsetRegion(regionWith({rect(0, 0, 30, 20), circleContour(15, 10, 2, 0, true)}), 3, CornerStyle::Round, 0.01, island, &fell);
    bool two = island.size() == 2;
    double outer = 0, hole = 0;
    for (const Contour& c : island) (signedArea(c) > 0 ? outer : hole) = signedArea(c);
    check(two && near(outer, 24 * 14, 1e-6) && near(hole, -25 * M_PI, 1e-6) && !fell,
          "a rectangle with a round island: the wall in by 3, and a circle of radius 5 the other way round the island");

    // Two 20 x 20 squares joined by a neck 4 wide: too narrow for an offset of 3.
    const Region bell = regionWith({polygon({{0, 0}, {20, 0}, {20, 8}, {30, 8}, {30, 0}, {50, 0}, {50, 20}, {30, 20}, {30, 12}, {20, 12}, {20, 20}, {0, 20}})});
    std::vector<Contour> parts, none;
    offsetRegion(bell, 3, CornerStyle::Round, 0.01, parts, &fell);
    const double lobe = 196 + 2 * (6 - (std::sqrt(5.0) + 4.5 * std::asin(2.0 / 3)));
    check(parts.size() == 2 && near(signedArea(parts[0]), lobe, 1e-6) && near(signedArea(parts[1]), lobe, 1e-6) && parts[0].spans.size() == 7 && !fell,
          "two squares joined by a narrow neck part in two, each 196.96 with a nick where the neck was (" +
          num(parts.empty() ? 0 : signedArea(parts[0])) + ")");
    offsetRegion(bell, 12, CornerStyle::Round, 0.01, none, &fell);
    check(none.empty(), "and drawn in by 12 nothing is left");

    Contour open;
    open.spans = {line(0, 0, 20, 0), line(20, 0, 20, 10)};
    const std::vector<Contour> left = offsetContour(open, 2, CornerStyle::Round, 0.01, &fell);
    const std::vector<Contour> right = offsetContour(open, -2, CornerStyle::Round, 0.01);
    check(left.size() == 1 && left[0].spans.size() == 2 && near(lengthOf(left[0]), 26, 1e-6) && near(left[0].spans[0].from.Y(), 2) && !fell,
          "an open corner moved to its inside is two shorter lines");
    check(right.size() == 1 && right[0].spans.size() == 3 && arcsIn(right[0]) == 1 && near(lengthOf(right[0]), 30 + M_PI, 1e-6),
          "and to its outside two lines with an arc round the corner");

    const Region left6 = unreachedBy(regionWith({rect(0, 0, 30, 20)}), 6, 0.01);
    double leftArea = 0;
    for (const Contour& c : left6.loops) leftArea += signedArea(c);
    check(left6.loops.size() == 4 && near(leftArea, 4 * (9 - 9 * M_PI / 4), 1e-4),
          "a 6 mm tool cannot reach the four corners of a rectangle: 1.93 each (" + num(leftArea) + ")");

    const std::vector<Ring> rings = clearingRings(regionWith({rect(0, 0, 30, 20)}), 3, 2.4, 3, 0.01);
    check(rings.size() == 3 && rings[1].parent == 0 && rings[2].parent == 1 && near(signedArea(rings[2].path), 14.4 * 4.4, 1e-6) &&
          insideOut(rings) == std::vector<int>({2, 1, 0}),
          "the rings of a 30 x 20 pocket, 2.4 apart from 3 in: three, cut from the innermost out");
    check(near(inradiusOf(regionWith({rect(0, 0, 30, 20)}), 0.01), 10, 0.02), "the largest circle in it has radius 10");
  }

  std::printf("\n-- face\n");
  {
    const Region stock = regionWith({rect(0, 0, 60, 40)});
    FaceSettings s;
    s.toolDiameter = 10; s.stepover = 8; s.extension = 5;
    s.direction = CutDirection::BothWays;
    s.turn = FaceSettings::Turn::Straight;
    std::string why;
    const std::vector<Pass> zig = facePasses(stock, 0, s, &why);
    check(zig.size() == 1 && zig[0].path.spans.size() == 9, "a 60 x 40 stock, 10 mm tool, 8 apart, both ways: one pass of five lines and four turns " + why);
    std::vector<Piece> pieces;
    for (const Pass& p : zig) addPieces(p.path, pieces);
    bool covered = true, within = true;
    for (double x = 0.5; x < 60; x += 1)
      for (double y = 0.5; y < 40; y += 1) covered = covered && distanceTo(pieces, x, y) <= 5 + 1e-9;
    for (const Pass& p : zig)
      for (const gp_Pnt& q : flatten(p.path, 0.01)) within = within && depthIn(stock, q.X(), q.Y()) >= -5 - 1e-9;
    check(covered, "every cell of the stock's top lies within the tool's radius of the pass");
    check(within, "and the pass nowhere leaves the stock by more than its extension of 5");

    s.direction = CutDirection::Climb;
    const std::vector<Pass> one = facePasses(stock, 0, s);
    check(one.size() == 5 && near(one[0].path.spans[0].from.X(), 65) && near(one[0].path.spans[0].to.X(), -5) && near(one[0].path.spans[0].from.Y(), 4) &&
          near(one[1].path.spans[0].from.X(), 65) && near(one[1].path.spans[0].from.Y(), 12) && near(one[4].path.spans[0].from.Y(), 36),
          "one way, climbing: five passes at Y 4, 12 ... 36, each run toward -X with the uncut stock on its right");
    s.fromOtherSide = true;
    const std::vector<Pass> other = facePasses(stock, 0, s);
    check(other.size() == 5 && near(other[0].path.spans[0].from.Y(), 36) && near(other[0].path.spans[0].from.X(), -5),
          "from the other side: begun at Y 36 and run the other way");
    s.fromOtherSide = false;
    s.direction = CutDirection::BothWays;
    s.turn = FaceSettings::Turn::Arc;
    const std::vector<Pass> arcs = facePasses(stock, 0, s);
    bool arcWithin = !arcs.empty();
    for (const Pass& p : arcs)
      for (const gp_Pnt& q : flatten(p.path, 0.01)) arcWithin = arcWithin && depthIn(stock, q.X(), q.Y()) >= -9 - 1e-6;
    check(arcs.size() == 1 && arcsIn(arcs[0].path) == 4 && arcWithin, "with arc turns: four half circles, which go half a spacing further out");
  }

  std::printf("\n-- contour\n");
  {
    const Contour boss = rect(0, 0, 40, 20);
    const Region wall = regionWith({boss});
    ContourSettings s;
    s.toolRadius = 3;
    s.radialStock = 0.5;
    s.onLeft = false;                // the outline runs counter-clockwise: outside it is on its right
    s.roughingPasses = 1; s.finishingPasses = 0;
    const std::vector<Pass> climb = contourPasses({boss}, {-5}, s);
    bool at35 = climb.size() == 1;
    if (at35) for (const gp_Pnt& q : flatten(climb[0].path, 0.001)) at35 = at35 && near(depthIn(wall, q.X(), q.Y()), -3.5, 1e-3) && near(q.Z(), -5);
    check(at35 && climb[0].path.spans.size() == 8, "round a 40 x 20 boss with a 6 mm tool, 0.5 left on: the centre 3.5 from the wall everywhere");
    check(at35 && signedArea(climb[0].path) < 0 && climb[0].leadsOnLeft, "climbing, it goes clockwise round the boss, and leads in from its left");
    s.direction = CutDirection::Conventional;
    const std::vector<Pass> conv = contourPasses({boss}, {-5}, s);
    check(conv.size() == 1 && signedArea(conv[0].path) > 0 && !conv[0].leadsOnLeft, "conventional, counter-clockwise, leading in from its right");
    s.direction = CutDirection::Climb;

    s.corners = CornerMode::Sharp;
    const std::vector<Pass> sharp = contourPasses({boss}, {-5}, s);
    s.corners = CornerMode::SharpWithLoop;
    s.loopRadius = 1.5;
    const std::vector<Pass> loops = contourPasses({boss}, {-5}, s);
    check(sharp.size() == 1 && sharp[0].path.spans.size() == 4 && loops.size() == 1 && loops[0].path.spans.size() == 16 && arcsIn(loops[0].path) == 4,
          "sharp corners: four lines; with loops, a loop out and back at each corner");
    s.corners = CornerMode::Roll;

    s.roughingPasses = 2; s.roughingStepover = 2; s.finishingPasses = 1; s.finishingStepover = 0.5; s.finishFeed = 400;
    const std::vector<Pass> sides = contourPasses({boss}, {-2.5, -5}, s);
    check(sides.size() == 6 && near(depthIn(wall, sides[0].path.spans[0].from.X(), sides[0].path.spans[0].from.Y()), -6, 1e-6) &&
          near(depthIn(wall, sides[2].path.spans[0].from.X(), sides[2].path.spans[0].from.Y()), -3.5, 1e-6) && near(sides[2].feed, 400) &&
          near(sides[0].feed, 0) && near(sides[3].path.spans[0].from.Z(), -5),
          "two roughing passes and a finishing one at two depths: six passes, at 6, 4 and 3.5 from the wall");
    s.compensation = Compensation::InControl;
    const std::vector<Pass> control = contourPasses({boss}, {-5}, s);
    check(control.size() == 3 && control[2].compensation == -1 && control[0].compensation == 0 &&
          near(depthIn(wall, control[2].path.spans[0].from.X(), control[2].path.spans[0].from.Y()), -0.5, 1e-6),
          "offset in the control: the finishing pass lies on the wall and its stock, marked left; roughing is offset here");
    s.compensation = Compensation::InComputer;
    s.roughingPasses = 1; s.finishingPasses = 0;

    s.tabs.on = true;
    s.tabs.place = TabSettings::Place::ByCount;
    s.tabs.count = 4;
    s.tabs.width = 4; s.tabs.height = 1.5;
    const std::vector<Pass> tabbed = contourPasses({boss}, {-2.5, -5}, s);
    check(tabbed.size() == 2 && near(lowestOf(tabbed[0].path), -2.5) && tabbed[0].path.spans.size() == 8,
          "tabs 1.5 high on a cut 5 deep: the pass at -2.5 is above them and is not lifted");
    check(tabbed.size() == 2 && near(heightAt(tabbed[1].path, 15, -3.5), -3.5) && near(heightAt(tabbed[1].path, 43.5, 5), -3.5) &&
          near(heightAt(tabbed[1].path, 25, 23.5), -3.5) && near(heightAt(tabbed[1].path, -3.5, 15), -3.5),
          "the pass at -5 rises to -3.5 at four places, a quarter of the way round from one another");
    check(tabbed.size() == 2 && near(heightAt(tabbed[1].path, 19.5, -3.5), -3.5) && near(heightAt(tabbed[1].path, 21, -3.5), -5) &&
          near(heightAt(tabbed[1].path, 30, -3.5), -5),
          "it is up for the tab's 4 and the tool's 6, and down at -5 between tabs");
    s.tabs.triangular = true;
    const std::vector<Pass> ramped = contourPasses({boss}, {-5}, s);
    check(ramped.size() == 1 && near(heightAt(ramped[0].path, 15, -3.5), -3.5, 1e-6) && near(heightAt(ramped[0].path, 12.5, -3.5), -4.25, 0.02),
          "triangular tabs slope up to the same height and down again");
  }

  std::printf("\n-- pocket\n");
  const Region pocket = regionOf({rect(0, 0, 30, 20), circleContour(15, 10, 2, 0, true)});
  std::vector<Contour> centreLoops;
  offsetRegion(pocket, 3, CornerStyle::Round, 0.01, centreLoops);
  const Region centre = regionWith(centreLoops);
  // Is a cell of the pocket one a 6 mm tool can get at? And is it within the
  // tool's radius of a path?
  auto gridCheck = [&](const std::vector<Piece>& pieces, int& reachable) {
    bool all = true;
    reachable = 0;
    for (double x = 0.25; x < 30; x += 0.5)
      for (double y = 0.25; y < 20; y += 0.5) {
        if (!inside(pocket, x, y) || depthIn(centre, x, y) < -(3 - 0.2)) continue;
        ++reachable;
        all = all && distanceTo(pieces, x, y) <= 3 + 0.05;
      }
    return all;
  };
  {
    PocketSettings s;
    s.toolRadius = 3; s.stepover = 2.4; s.spiral = true;
    PocketPasses made;
    std::string why;
    const bool ok = pocketPasses(pocket, -5, s, made, &why);
    std::vector<Piece> pieces;
    bool inPocket = true, clearOfIsland = true;
    for (const Pass& p : made.roughing) {
      addPieces(p.path, pieces);
      for (const gp_Pnt& q : flatten(p.path, 0.01)) {
        inPocket = inPocket && depthIn(centre, q.X(), q.Y()) >= -1e-6 && near(q.Z(), -5);
        clearOfIsland = clearOfIsland && std::hypot(q.X() - 15, q.Y() - 10) >= 5 - 1e-6;
      }
    }
    int reachable = 0;
    const bool cleared = gridCheck(pieces, reachable);
    check(ok && !made.roughing.empty() && made.finishing.empty() && !made.fellBack, "a 30 x 20 pocket with a round island, 6 mm tool: clearing passes " + why);
    check(cleared && reachable > 1500, "nothing the tool can reach is left: " + std::to_string(reachable) + " cells, each within its radius of a pass");
    check(inPocket && clearOfIsland, "every pass keeps the tool inside the pocket and 3 clear of the island");
    check(!made.roughing.empty() && signedArea(atHeight(made.roughing[0].path, 0)) != 0 && !made.roughing[0].leads,
          "the clearing passes take no leads: they are ramped into");

    s.finishingPasses = 1; s.finishingStepover = 0.5; s.finishFeed = 500;
    PocketPasses fine;
    pocketPasses(pocket, -5, s, fine, &why);
    bool atWall = fine.finishing.size() == 2;
    for (const Pass& p : fine.finishing) for (const gp_Pnt& q : flatten(p.path, 0.01)) atWall = atWall && near(depthIn(pocket, q.X(), q.Y()), 3, 1e-3);
    bool rough35 = !fine.roughing.empty();
    for (const Pass& p : fine.roughing) for (const gp_Pnt& q : flatten(p.path, 0.01)) rough35 = rough35 && depthIn(pocket, q.X(), q.Y()) >= 3.5 - 1e-3;
    check(atWall && rough35 && near(fine.finishing[0].feed, 500), "with a finishing pass: clearing stays 0.5 off, then once round the wall and once round the island");

    s.finishingPasses = 0;
    s.rest = true; s.restDiameter = 12;
    PocketPasses rest;
    pocketPasses(pocket, -5, s, rest, &why);
    const Region left = unreachedBy(pocket, 12, 0.01);
    bool onlyRest = !rest.roughing.empty() && !left.loops.empty();
    for (const Pass& p : rest.roughing)
      for (const gp_Pnt& q : flatten(p.path, 0.05)) onlyRest = onlyRest && (inside(left, q.X(), q.Y()) || distanceTo(left, q.X(), q.Y()) < 3 + 0.02);
    check(onlyRest, "rest machining after a 12 mm tool cuts only where the 6 mm one touches what that left");
  }

  std::printf("\n-- steady-load clearing\n");
  {
    ClearSettings s;
    s.toolRadius = 3; s.load = 1.2;
    s.rampFrom = 2.5; s.rampAngle = 2; s.lift = 0.2;
    std::vector<Stretch> made;
    ClearReport report;
    std::string why;
    const bool ok = clearingStretches(pocket, pocket, -5, s, made, &report, &why);
    std::vector<Piece> pieces;
    bool inPocket = true, clearOfIsland = true;
    for (const Stretch& st : made) {
      if (st.kind == Move::Kind::Link) continue;
      addPieces(st.path, pieces, 0.02);
      for (const gp_Pnt& q : flatten(st.path, 0.02)) {
        inPocket = inPocket && depthIn(centre, q.X(), q.Y()) >= -1e-4;
        clearOfIsland = clearOfIsland && std::hypot(q.X() - 15, q.Y() - 10) >= 5 - 1e-4;
      }
    }
    int reachable = 0;
    const bool cleared = ok && gridCheck(pieces, reachable);
    check(ok && !made.empty(), "the same pocket cleared at a steady load of 1.2 " + why);
    check(cleared, "nothing the tool can reach is left (" + std::to_string(reachable) + " cells)");
    check(inPocket && clearOfIsland, "the tool stays inside the pocket and clear of the island");
    const double limit = contactAngle(1.2, 3);
    const Engagement e = engagementAlong(made, pocket, 3, limit, 0.075);
    const Engagement loose = engagementAlong(made, pocket, 3, limit + 6, 0.075);
    std::printf("     limit %.1f deg; measured worst %.1f, mean %.1f; %.1f%% of %.0f mm cut at or under the limit, %.1f%% within 6 deg of it\n",
                limit, e.worst, e.mean, 100 * e.within, e.cutLength, 100 * loose.within);
    std::printf("     %d ways down, %d stages; %.0f mm cutting (%.0f in circles, %.0f at full width), %.0f mm crossing\n",
                report.entries, report.stages, report.cutLength, report.circleLength, report.fullWidthLength, report.linkLength);
    check(near(limit, 53.1301, 1e-3), "a straight cut 1.2 wide with a 6 mm tool is 53.13 degrees of contact");
    check(e.cutLength > 0 && loose.within >= 0.9, "the tool's contact, measured along the path on a stock model, is within 6 degrees of that for 90% of the cut");
    check(report.fullWidthLength < 1e-9 && report.entries >= 1, "no part of it is cut at full width; it goes down by helix");
  }

  std::printf("\n-- slot, trace\n");
  {
    Contour outline;
    outline.closed = true;
    Span a = line(0, -4, 30, -4), b = line(30, 4, 0, 4), right, left;
    right.from = gp_Pnt(30, -4, 0); right.to = gp_Pnt(30, 4, 0); right.arc = true; right.cx = 30; right.cy = 0; right.ccw = true;
    left.from = gp_Pnt(0, 4, 0); left.to = gp_Pnt(0, -4, 0); left.arc = true; left.cx = 0; left.cy = 0; left.ccw = true;
    outline.spans = {a, right, b, left};
    Contour middle;
    double width = 0;
    std::string why;
    const bool ok = slotCentre(regionWith({outline}), 0.01, middle, width, &why);
    const bool ends = ok && !middle.spans.empty() &&
                      near(std::min(middle.spans.front().from.X(), middle.spans.back().to.X()), 0, 1e-3) &&
                      near(std::max(middle.spans.front().from.X(), middle.spans.back().to.X()), 30, 1e-3);
    check(ok && near(width, 8, 1e-3) && near(lengthOf(middle), 30, 1e-3) && ends && near(middle.spans.front().from.Y(), 0, 1e-3),
          "a slot 8 wide and 30 between centres: its middle line runs from (0, 0) to (30, 0) " + why);
    check(!slotCentre(regionWith({polygon({{0, 0}, {30, -4}, {30, 4}})}), 0.01, middle, width, &why), "a wedge is not a slot: " + why);
    Contour centre;
    centre.spans = {line(0, 0, 30, 0)};
    SlotSettings s;
    s.toolDiameter = 8; s.backoff = 2;
    s.hints = {gp_Pnt(31, 1, 0)};
    const std::vector<Pass> passes = slotPasses({centre}, {-2, -4}, s);
    check(passes.size() == 2 && near(passes[0].path.spans.front().from.X(), 30) && near(passes[1].path.spans.back().to.X(), 2) &&
          near(passes[1].path.spans.front().from.Z(), -4) && !passes[0].leads,
          "cut at two depths from the end nearer the hint, backing 2 off the far end before lifting");

    Contour slope;
    slope.spans = {line(0, 0, 10, 0)};
    slope.spans[0].to.SetZ(-2);
    TraceSettings t;
    t.stepdowns = 2; t.stepdown = 1;
    const std::vector<Pass> traced = tracePasses({slope}, t);
    check(traced.size() == 2 && near(traced[0].path.spans[0].from.Z(), 1) && near(traced[1].path.spans[0].to.Z(), -2),
          "a sloping curve followed at two depths: first 1 above it, then on it");
    t.stepdowns = 1;
    t.upDown = TraceSettings::UpDown::Up;
    t.side = 2;
    const std::vector<Pass> up = tracePasses({slope}, t);
    check(up.size() == 1 && near(up[0].path.spans.front().from.Z(), -2, 1e-6) && near(up[0].path.spans.front().from.Y(), 2, 1e-6) &&
          near(up[0].path.spans.back().to.Z(), 0, 1e-6),
          "to its left by 2 and uphill only: run from its low end, keeping the curve's own heights");
  }

  std::printf("\n-- engrave, chamfer\n");
  {
    const Tool vee = newTool(ToolKind::ChamferMill, 12);
    const ToolOutline o = toolOutline(vee);
    check(o.error.empty() && near(heightForRadius(o, 1), 1, 1e-9) && near(heightForRadius(o, 2.5), 2.5, 1e-9),
          "a 90 degree pointed cutter is as wide, each side, as it is deep " + o.error);
    EngraveSettings s;
    s.top = 0; s.step = 0.125;
    const std::vector<Pass> carved = engravePasses({regionWith({rect(0, 0, 10, 10)})}, o, s);
    // The run-up into the corner at the origin: through (1, 1) at depth 1.
    bool corner = false, tip = false;
    double deepest = 0;
    for (const Pass& p : carved)
      for (const Span& sp : p.path.spans) {
        deepest = std::min(deepest, std::min(sp.from.Z(), sp.to.Z()));
        for (const gp_Pnt& q : {sp.from, sp.to}) {
          if (near(q.X(), 1, 1e-6) && near(q.Y(), 1, 1e-6) && near(q.Z(), -1, 1e-6)) corner = true;
          if (near(q.X(), 0, 1e-6) && near(q.Y(), 0, 1e-6) && near(q.Z(), 0, 1e-6)) tip = true;
        }
      }
    check(carved.size() == 5, "a 10 x 10 square carved: a line up into each corner and a turn round its middle (" + std::to_string(carved.size()) + " passes)");
    check(corner && tip, "1 in from both sides of a corner the tool is 1 deep, and it rises to nothing at the corner itself");
    check(near(deepest, -4.875, 1e-6), "in the middle it is as deep as half the square's width allows (" + num(deepest) + ")");
    s.sharpCornerAngle = 80;
    check(engravePasses({regionWith({rect(0, 0, 10, 10)})}, o, s).size() == 1, "with corners over 80 degrees left round, only the turn round the middle is cut");

    ChamferSettings c;
    c.width = 1; c.tipOffset = 0.5;
    double away = 0, below = 0;
    chamferPlace(o, c, away, below);
    check(near(away, 0.5, 1e-9) && near(below, 1.5, 1e-9) && near(radiusAt(o, below, true) - away, 1, 1e-9),
          "a chamfer 1 wide with the tip 0.5 below it: the centre 0.5 off the wall, the tip 1.5 below the edge");
    ContourSettings cs;
    cs.toolRadius = away;
    cs.onLeft = false;
    cs.roughingPasses = 1; cs.finishingPasses = 0;
    const std::vector<Pass> edge = contourPasses({rect(0, 0, 40, 20)}, {0 - below}, cs);
    bool placed = edge.size() == 1;
    if (placed) for (const gp_Pnt& q : flatten(edge[0].path, 0.001)) placed = placed && near(depthIn(regionWith({rect(0, 0, 40, 20)}), q.X(), q.Y()), -0.5, 1e-3) && near(q.Z(), -1.5);
    check(placed, "run round an edge so, the cone is 1.5 wide at the edge's height: 1 into the top face");
  }

  std::printf("\n-- bore, circle, thread\n");
  {
    RoundFeature hole;
    hole.top = gp_Pnt(0, 0, 0);
    hole.diameter = 20; hole.depth = 10;
    BoreSettings b;
    b.toolRadius = 5; b.pitch = 2; b.top = 0; b.bottom = -10;
    const std::vector<Stretch> bored = boreStretches(hole, b);
    bool helix = bored.size() == 3 && bored[0].path.spans.size() == 5;
    if (helix)
      for (const Span& sp : bored[0].path.spans)
        helix = helix && sp.arc && sp.ccw && near(radiusOf(sp), 5, 1e-9) && near(sp.from.Z() - sp.to.Z(), 2, 1e-9) && near(sweepOf(sp), 2 * M_PI, 1e-9);
    check(helix && near(bored[0].path.spans.front().from.Z(), 0) && near(bored[0].path.spans.back().to.Z(), -10),
          "a 20 mm hole bored 10 deep with a 10 mm tool at 2 a turn: five turns of radius 5, each dropping 2");
    check(bored.size() == 3 && bored[1].path.spans.size() == 1 && near(bored[1].path.spans[0].from.Z(), -10) && near(bored[1].path.spans[0].to.Z(), -10) &&
          bored[2].kind == Move::Kind::LeadOut, "then once round on the bottom, and off along an arc");
    b.byAngle = true; b.angle = 2;
    const std::vector<Stretch> sloped = boreStretches(hole, b);
    const double perTurn = 2 * M_PI * 5 * std::tan(2 * M_PI / 180);
    // 9.1 turns, cut into ten equal arcs: each drops a tenth of the depth.
    check(!sloped.empty() && sloped[0].path.spans.size() == 10 &&
          near(sloped[0].path.spans.back().from.Z() - sloped[0].path.spans.back().to.Z(), 1, 1e-9) && near(sloped[0].path.spans.back().to.Z(), -10),
          "by a ramp angle of 2 degrees instead: " + num(perTurn) + " a turn, 9.1 turns");

    CircleSettings c;
    c.toolRadius = 5; c.top = 0; c.bottom = -10;
    c.levels = {-5, -10};
    c.leadToCentre = true;
    const std::vector<Stretch> circles = circleStretches(hole, c);
    check(circles.size() == 6 && circles[0].kind == Move::Kind::LeadIn && near(circles[0].path.spans.front().from.X(), 0, 1e-9) &&
          circles[1].kind == Move::Kind::Cut && near(radiusOf(circles[1].path.spans[0]), 5, 1e-9) && near(circles[1].path.spans[0].from.Z(), -5) &&
          near(circles[5].path.spans.back().to.Y(), 0, 1e-9) && near(circles[4].path.spans[0].from.Z(), -10),
          "the same hole in flat circles at two depths, each led in from the middle and out to it");
    RoundFeature pin = hole;
    pin.boss = true;
    c.leadToCentre = false; c.leadRadius = 2;
    const std::vector<Stretch> round = circleStretches(pin, c);
    check(round.size() == 6 && near(radiusOf(round[1].path.spans[0]), 15, 1e-9) && !round[1].path.spans[0].ccw,
          "round a 20 mm pin the centre is at radius 15, and climbing goes clockwise");

    RoundFeature tapped;
    tapped.top = gp_Pnt(0, 0, 0);
    tapped.diameter = 8.376; tapped.depth = 9;
    ThreadSettings t;
    t.toolRadius = 4; t.pitch = 1.5; t.threadDepth = 1.624;
    t.top = 0; t.bottom = -9;
    t.leadToCentre = true; t.helicalLeads = true;
    const std::vector<Stretch> thread = threadStretches(tapped, t);
    bool rises = thread.size() == 3 && thread[1].path.spans.size() == 6;
    if (rises)
      for (const Span& sp : thread[1].path.spans) rises = rises && near(radiusOf(sp), 1, 1e-9) && sp.ccw && near(sp.to.Z() - sp.from.Z(), 1.5, 1e-9);
    check(rises && near(thread[1].path.spans.front().from.Z(), -9) && near(thread[0].path.spans.front().from.Z(), -9.75, 1e-9),
          "an M10 x 1.5 hole thread milled, right hand, climbing: six turns upward of radius 1, the lead in climbing with it");
    t.rightHand = false;
    const std::vector<Stretch> lefty = threadStretches(tapped, t);
    check(lefty.size() == 3 && near(lefty[1].path.spans.front().from.Z(), 0) && near(lefty[1].path.spans.back().to.Z(), -9), "left hand, the same way round goes downward");
    t.rightHand = true;
    t.teeth = 4;
    const std::vector<Stretch> comb = threadStretches(tapped, t);
    int cuts = 0;
    for (const Stretch& st : comb) cuts += st.kind == Move::Kind::Cut;
    check(cuts == 2, "a cutter with four rows of teeth does it in two single turns, 6 apart");
  }

  std::printf("\n-- drilling cycles\n");
  {
    RoundFeature hole;
    hole.top = gp_Pnt(10, 10, 0);
    hole.diameter = 6; hole.depth = 20;
    DrillSettings s;
    s.clearance = 15; s.retract = 5; s.feedAbove = 2;
    s.feed = 200; s.spindleSpeed = 500;
    std::string why;
    auto one = [&](const DrillSettings& with) {
      std::vector<HoleCycle> c;
      why.clear();
      if (!drillCycles({hole}, with, c, &why) || c.size() != 1) return HoleCycle();
      return c[0];
    };
    HoleCycle c = one(s);
    Toolpath path = drillPath({c});
    check(c.canned && c.bites == std::vector<double>({-20}) && near(c.at.Z(), 2) && path.cycles.size() == 1 && path.moves.size() == 4 &&
          path.cycles[0].kind == Cycle::Kind::Drill && near(path.cycles[0].bottom, -20) && near(path.cycles[0].clearance, 5),
          "drilling: one feed from 2 above the top to -20; a canned cycle " + why);
    check(path.moves[1].kind == Move::Kind::Marker && path.moves[1].text.rfind("cycle drill x=10 y=10 from=2 top=0 bottom=-20", 0) == 0,
          "with the cycle in words before it: " + path.moves[1].text);

    s.cycle = DrillCycle::CounterboreDwell; s.dwell = 0.5;
    c = one(s);
    path = drillPath({c});
    check(c.canned && near(c.dwell, 0.5) && path.cycles[0].kind == Cycle::Kind::DrillDwell && near(path.cycles[0].dwell, 0.5), "counterboring: the same with a dwell of 0.5 s");

    s.cycle = DrillCycle::ChipBreak; s.dwell = 0; s.peck = 5; s.chipBreak = 0.5;
    c = one(s);
    path = drillPath({c});
    int plunges = 0;
    for (const Move& m : expandCycle(path.cycles.empty() ? Cycle() : path.cycles[0])) plunges += m.kind == Move::Kind::Plunge;
    check(c.canned && c.bites == std::vector<double>({-3, -8, -13, -18, -20}) && c.fullRetract == std::vector<bool>({false, false, false, false}) &&
          path.cycles.size() == 1 && path.cycles[0].kind == Cycle::Kind::ChipBreak && near(path.cycles[0].peck, 5) && plunges == 5,
          "chip breaking, 5 a bite over 22: five bites, to -3, -8, -13, -18 and -20, none right out");
    s.accumulated = 10;
    c = one(s);
    path = drillPath({c});
    int rapidsOut = 0;
    for (const Move& m : path.moves) rapidsOut += m.kind == Move::Kind::Rapid && near(m.to.Z(), 2);
    check(!c.canned && c.fullRetract == std::vector<bool>({false, true, false, true}) && path.cycles.empty() && rapidsOut == 4 &&
          path.moves.back().kind == Move::Kind::Rapid && path.moves[path.moves.size() - 2].text == "cycle end",
          "right out after every 10: after the second and fourth bites; written out as plain moves, marked at both ends");
    s.accumulated = 0;

    s.cycle = DrillCycle::DeepPeck; s.peck = 6; s.peckReduction = 1; s.minimumPeck = 3;
    c = one(s);
    check(peckDepths(22, 6, 1, 3) == std::vector<double>({6, 5, 4, 3, 3, 1}) && c.bites.size() == 6 && near(c.bites[1], -9) && !c.canned &&
          c.fullRetract == std::vector<bool>({true, true, true, true, true}),
          "deep pecking with bites of 6 shrinking by 1 to no less than 3: 6, 5, 4, 3, 3 and the last 1, right out each time");
    s.peckReduction = 0; s.peck = 11;
    c = one(s);
    check(c.canned && c.bites.size() == 2 && drillPath({c}).cycles[0].kind == Cycle::Kind::DeepPeck, "with even bites it is a canned cycle again");

    s.cycle = DrillCycle::BreakThrough; s.breakDistance = 2; s.breakFeed = 80; s.breakSpeed = 300;
    s.tipThrough = true; s.tipLength = 1.8; s.breakThrough = 1;
    c = one(s);
    path = drillPath({c});
    bool slowed = false;
    for (const Move& m : path.moves) slowed = slowed || (m.kind == Move::Kind::Plunge && near(m.to.Z(), -22.8) && near(m.feed, 80));
    check(near(c.bottom, -22.8) && near(c.slowFrom, -20.8) && near(c.slowFeed, 80) && !c.canned && slowed,
          "break through: to the drill's full diameter and 1 beyond is -22.8, the last 2 at the slow feed");
    s.tipThrough = false;

    s.cycle = DrillCycle::GuidedDeep; s.pilotDepth = 10; s.positionFeed = 50; s.positionSpeed = 100; s.stopSpindleEntering = true;
    c = one(s);
    path = drillPath({c});
    int stops = 0;
    for (const Move& m : path.moves) stops += m.kind == Move::Kind::Spindle && m.value == 0;
    check(near(c.pilotTo, -10) && near(c.positionFeed, 50) && c.stopSpindleEntering && stops == 2,
          "guided deep drilling: into the pilot hole to -10 at 50 with the spindle stopped, and out the same way");

    s.cycle = DrillCycle::Tap; s.pitch = 1.5; s.toolRightHand = true;
    c = one(s);
    path = drillPath({c});
    check(c.cycle == DrillCycle::TapRight && c.canned && near(c.feed, 750) && !c.leftHand && path.cycles[0].kind == Cycle::Kind::Tap &&
          near(path.cycles[0].pitch, 1.5), "tapping with a right-hand tap at 500 rpm, pitch 1.5: fed at 750");
    s.toolRightHand = false;
    c = one(s);
    check(c.cycle == DrillCycle::TapLeft && c.leftHand && c.text.find("hand=left") != std::string::npos, "the hand is the tap's: a left-hand one taps left");
    s.cycle = DrillCycle::TapRight;
    check(one(s).cycle == DrillCycle::TapRight && !one(s).leftHand, "unless right tapping is asked for outright");
    s.cycle = DrillCycle::TapChipBreak; s.peck = 8; s.toolRightHand = true;
    c = one(s);
    path = drillPath({c});
    int reversals = 0;
    for (const Move& m : path.moves) reversals += m.kind == Move::Kind::Spindle && m.value < 0;
    check(c.bites.size() == 3 && !c.canned && reversals == 3, "tapping with chip breaking: in three stages, the spindle reversed after each");

    s.cycle = DrillCycle::Ream;
    c = one(s);
    check(c.canned && drillPath({c}).cycles[0].kind == Cycle::Kind::Ream, "reaming: feed in, feed out");
    s.cycle = DrillCycle::BoreDwell; s.dwell = 1;
    c = one(s);
    check(c.canned && drillPath({c}).cycles[0].kind == Cycle::Kind::BoreDwell && near(c.dwell, 1), "boring: feed in, dwell 1 s, feed out");
    s.cycle = DrillCycle::StopBore;
    c = one(s);
    path = drillPath({c});
    stops = 0;
    for (const Move& m : path.moves) stops += m.kind == Move::Kind::Spindle && m.value == 0;
    check(!c.canned && stops == 1, "stop boring: the spindle stopped at the bottom, then out at rapid");
    s.cycle = DrillCycle::FineBore; s.shift = 0.2;
    c = one(s);
    check(c.canned && near(c.shift, 0.2) && near(drillPath({c}).cycles[0].shift, 0.2), "fine boring: stepped 0.2 off the wall before coming out");
    s.cycle = DrillCycle::BackBore; s.backDepth = 2;
    c = one(s);
    path = drillPath({c});
    bool upward = false;
    for (std::size_t i = 1; i < path.moves.size(); ++i)
      upward = upward || (path.moves[i].kind == Move::Kind::Plunge && near(path.moves[i].to.Z(), -18) && near(path.moves[i - 2].to.Z(), -20));
    check(!c.canned && near(c.backTo, -18) && upward, "back boring: down the hole stepped aside, then cutting upward from -20 to -18");
    s.cycle = DrillCycle::CirclePocket; s.cycleStepover = 3; s.cycleStep = 5;
    c = one(s);
    path = drillPath({c});
    int feeds = 0;
    for (const Move& m : path.moves) feeds += m.kind == Move::Kind::Plunge;
    check(!c.canned && c.text.find("cycle circle pocket") == 0 && c.text.find("diameter=6") != std::string::npos && c.text.find("stepover=3") != std::string::npos && feeds == 0,
          "circular pocket milling by the control: told what and where, nothing drawn");
    s.cycle = DrillCycle::ThreadMill; s.cyclePitch = 1; s.threadRightHand = false;
    c = one(s);
    check(c.text.find("cycle thread mill") == 0 && c.text.find("pitch=1") != std::string::npos && c.text.find("hand=left") != std::string::npos,
          "thread milling by the control: its pitch and hand");
    DrillCycle named = DrillCycle::Drill;
    check(drillCycleFromName("deep peck", named) && named == DrillCycle::DeepPeck && std::string(drillCycleName(DrillCycle::BackBore)) == "back bore",
          "cycles have names");

    std::vector<RoundFeature> picked;
    for (double x : {0.0, 50.0, 5.0, 45.0, 10.0}) {
      RoundFeature f;
      f.top = gp_Pnt(x, 0, 0);
      picked.push_back(f);
    }
    const std::vector<RoundFeature> shortest = orderRound(picked, HoleOrder::Shortest, false);
    check(near(travelOf(picked), 170) && near(travelOf(shortest), 50) && travelOf(shortest) <= travelOf(picked),
          "five holes as picked travel 170 between them; in shortest order, 50");
    const std::vector<RoundFeature> outward = orderRound(picked, HoleOrder::InsideOut, false);
    check(outward.size() == 5 && (near(outward[0].top.X(), 10) || near(outward[0].top.X(), 45)), "from the inside out, one nearest the middle comes first");
  }

  std::printf("\n-- hole recognition\n");
  const fc::Body block = fc::makeBox(1, 60, 40, 20);
  Setup setup;
  setup.frame.origin.from = PointRef::From::StockBox;
  setup.frame.origin.bx = BoxSide::Min; setup.frame.origin.by = BoxSide::Min; setup.frame.origin.bz = BoxSide::Max;
  setup.stock.kind = StockKind::RelativeBox;
  setup.stock.offsets = StockOffsets::SidesTopBottom;
  setup.stock.side = 1; setup.stock.top = 1; setup.stock.bottom = 1;
  ToolLibrary library;
  auto withFeeds = [](Tool t, const char* name) {
    t.name = name;
    t.presets.front().spindleSpeed = 3000;
    t.presets.front().feedCutting = 600;
    t.presets.front().feedPlunge = 150;
    return t;
  };
  const int spotId = addTool(library, withFeeds(newTool(ToolKind::SpotDrill, 8), "spot"));
  const int drill6 = addTool(library, withFeeds(newTool(ToolKind::Drill, 6), "6 drill"));
  const int drill85 = addTool(library, withFeeds(newTool(ToolKind::Drill, 8.5), "8.5 drill"));
  Tool tap = newTool(ToolKind::TapRight, 10);
  tap.threadPitch = 1.5;
  const int tapId = addTool(library, withFeeds(tap, "M10 tap"));
  const int flat11 = addTool(library, withFeeds(newTool(ToolKind::FlatMill, 11), "11 flat"));
  const int flat10 = addTool(library, withFeeds(newTool(ToolKind::FlatMill, 10), "10 flat"));
  const int flat6 = addTool(library, withFeeds(newTool(ToolKind::FlatMill, 6), "6 flat"));
  registerMill2D();
  {
    // Two plain 6 mm holes, one 6 mm hole counterbored 11 x 6, one 8.5 mm
    // hole to be tapped M10.
    fc::Body drilled = block;
    const double at[4][3] = {{10, 10, 3}, {50, 10, 3}, {10, 30, 3}, {50, 30, 4.25}};
    for (int i = 0; i < 4; ++i)
      drilled = fc::cut(fc::FeatureId(20 + i), drilled, fc::makeCylinder(fc::FeatureId(10 + i), gp_Ax2(gp_Pnt(at[i][0], at[i][1], -5), gp_Dir(0, 0, 1)), at[i][2], 30));
    drilled = fc::cut(30, drilled, fc::makeCylinder(31, gp_Ax2(gp_Pnt(10, 30, 14), gp_Dir(0, 0, 1)), 5.5, 10));
    Model model;
    model.body = &drilled;
    SetupGeometry g;
    std::string why;
    std::vector<Hole> plainly, holes;
    const bool found = !drilled.isNull() && resolveSetup(setup, model, g, &why) && findHoles(model, g, 0.01, plainly, &why);
    // The design's thread note, on the wall of the 8.5 hole.
    std::vector<ThreadNote> notes;
    for (const Hole& h : plainly)
      if (near(h.diameter, 8.5, 1e-6) && !h.segments.empty() && h.segments[0].named) notes.push_back({h.segments[0].face, 1.5, 10, true});
    const bool again = found && findHoles(model, g, 0.01, holes, &why, notes);
    const std::vector<HoleKind> kinds = recogniseHoles(holes);
    check(again && holes.size() == 4 && notes.size() == 1 && kinds.size() == 3, "a block with four holes has three kinds of hole (" + std::to_string(kinds.size()) + ") " + why);
    const HoleKind* plain = nullptr;
    const HoleKind* bored = nullptr;
    const HoleKind* threaded = nullptr;
    for (const HoleKind& k : kinds) {
      if (k.threaded) threaded = &k;
      else if (k.segments.size() == 2) bored = &k;
      else plain = &k;
    }
    check(plain && plain->holes.size() == 2 && plain->segments.size() == 1 && plain->through && near(plain->diameter, 6, 1e-6) &&
          near(plain->segments[0].to - plain->segments[0].from, 20, 1e-5) && !plain->segments[0].cone,
          "two plain ones: 6 mm, right through, one straight step 20 long");
    check(bored && bored->holes.size() == 1 && bored->through && near(bored->diameter, 6, 1e-6) && near(bored->segments[0].topDiameter, 11, 1e-6) &&
          near(bored->segments[0].to, 6, 1e-5) && near(bored->segments[1].topDiameter, 6, 1e-6) && near(bored->segments[1].from, 6, 1e-5) &&
          near(bored->segments[1].to, 20, 1e-5), "one counterbored: 11 mm for the first 6, then 6 mm to 20");
    check(threaded && threaded->holes.size() == 1 && near(threaded->diameter, 8.5, 1e-6) && near(threaded->threadPitch, 1.5) &&
          near(threaded->threadDiameter, 10) && threaded->rightHand, "one tapped: 8.5 mm, threaded M10 x 1.5 right hand");
    if (bored && !holes.empty()) {
      const Hole& stepped = holes[std::size_t(bored->holes[0])];
      const Hole turned = flipped(stepped);
      const std::vector<Hole> halves = split(stepped);
      check(near(turned.top.Z(), stepped.top.Z() - 20, 1e-5) && turned.axis.Z() > 0.999 && near(turned.segments[0].topDiameter, 6, 1e-6) &&
            near(turned.segments[1].from, 14, 1e-5) && near(turned.counterboreDiameter, 0),
            "turned over, it is drilled from below: 6 mm for 14, then the counterbore");
      check(halves.size() == 2 && near(halves[0].depth, 10, 1e-5) && halves[0].segments.size() == 2 && halves[1].segments.size() == 1 &&
            near(withoutTop(stepped).depth, 14, 1e-5) && near(withoutTop(stepped).counterboreDiameter, 0) && exploded(stepped).size() == 2,
            "split in two halves, without its top step, and as two separate steps");
    }

    const std::vector<HoleRule> rules = standardHoleRules();
    const std::vector<PlannedDrill> plan = planHoles(kinds, rules, library);
    int spots = 0, taps = 0, bores = 0;
    bool oneSpot = true, rightTools = true;
    for (const PlannedDrill& p : plan) {
      spots += p.action == HoleAction::Spot;
      taps += p.action == HoleAction::Tap;
      bores += p.action == HoleAction::Counterbore;
      if (p.action == HoleAction::Spot) oneSpot = oneSpot && p.tool == spotId;
      if (p.action == HoleAction::Tap) rightTools = rightTools && p.tool == tapId && p.cycle == DrillCycle::Tap && p.values.at("cycle") == "'tap'";
      if (p.action == HoleAction::Counterbore) rightTools = rightTools && p.tool == flat11 && p.cycle == DrillCycle::CounterboreDwell;
      if (p.action == HoleAction::Drill) rightTools = rightTools && p.tool == (kinds[std::size_t(p.kind)].threaded ? drill85 : drill6);
    }
    check(plan.size() == 8 && spots == 3 && taps == 1 && bores == 1 && oneSpot && plan[0].action == HoleAction::Spot && plan[2].action == HoleAction::Spot &&
          plan.back().action == HoleAction::Tap,
          "the standard rules plan eight operations: three spottings with one spot drill first, the tapping last");
    check(rightTools, "6 mm drills for the 6 mm holes, 8.5 for the tap drill of M10 x 1.5, the 11 mm flat cutter for the counterbore, the M10 tap");

    Job job;
    job.tools = library;
    Setup& s = addSetup(job, SetupKind::Milling, "Top");
    s.frame = setup.frame;
    s.stock = setup.stock;
    const std::vector<int> made = applyHolePlan(job, s, plan, kinds, holes);
    check(made.size() == 8 && findOperation(job, made[0])->strategy == "drill" && findOperation(job, made[0])->picks.count("holes") == 1,
          "and put into the setup they are eight drill operations, each picking its holes' own walls");
    // The plain holes' drilling, generated through the core.
    int drilling = 0;
    for (std::size_t i = 0; i < plan.size() && i < made.size(); ++i)
      if (plan[i].action == HoleAction::Drill && plain && &kinds[std::size_t(plan[i].kind)] == plain) drilling = made[i];
    why.clear();
    const bool generated = drilling != 0 && generate(job, drilling, model, nullptr, &why);
    const Operation* op = drilling ? findOperation(job, drilling) : nullptr;
    check(generated && op && op->state == OperationState::Valid && op->path.cycles.size() == 2 && near(op->path.cycles[0].bottom, -21, 1e-5) &&
          near(op->path.cycles[0].at.Z(), 1, 1e-5) && near(op->path.cycles[0].feed, 150),
          "the drilling of the two plain holes generates: two cycles from 2 above their tops to -21 " + why);
  }

  std::printf("\n-- operations generated through the core\n");
  {
    Model model;
    model.body = &block;
    Job job;
    job.tools = library;
    Setup& s = addSetup(job, SetupKind::Milling, "Top");
    s.frame = setup.frame;
    s.stock = setup.stock;
    std::string why;
    check(mill2DStrategies().size() == 12 && strategyNamed("steady clear") && strategyNamed("edge break") && strategyNamed("v-carve"),
          "twelve strategies are registered, each with its settings declared");

    const int face = addOperation(job, s, "face", flat10);
    const bool faced = generate(job, face, model, nullptr, &why);
    const Operation* op = findOperation(job, face);
    FeedRates feeds;
    const PathMeasure faceSize = measure(op->path, feeds);
    check(faced && op->state == OperationState::Valid && passesOf(op->path).size() == 1 && near(faceSize.lo.Z(), -1, 1e-6),
          "face, nothing picked: the whole stock's top brought down to the model's, in one pass both ways " + why);

    const int outline = addOperation(job, s, "outline", flat10);
    Operation* around = findOperation(job, outline);
    fc::ElementKey top;
    Selection picked;
    picked.kind = SelectKind::FaceContours;
    if (levelFaceAt(block, 20, top)) picked.keys.push_back(top);
    around->picks["contours"].push_back(picked);
    around->values["side"] = "'right'";
    around->values["bottomFrom"] = "'model bottom'";
    around->values["multipleDepths"] = "1";
    around->values["maximumStepdown"] = "10 mm";
    why.clear();
    const bool outlined = generate(job, outline, model, nullptr, &why);
    around = findOperation(job, outline);
    const Region part = regionWith({rect(1, 1, 61, 41)});
    bool clear = outlined;
    int cutMoves = 0;
    for (const Move& m : around->path.moves) {
      if (m.kind != Move::Kind::Cut) continue;
      ++cutMoves;
      clear = clear && near(depthIn(part, m.to.X(), m.to.Y()), -5, 1e-6);
    }
    check(outlined && around->state == OperationState::Valid && passesOf(around->path).size() == 3 && cutMoves == 24 && clear,
          "outline round the block's top face, to its right, at three depths: every cut 5 from the wall " + why);

    const fc::Body pocketed = fc::cut(3, block, fc::makeBox(2, 20, 10, 10, gp_Pnt(20, 15, 15)));
    Model hollow;
    hollow.body = &pocketed;
    Job second;
    second.tools = library;
    Setup& s2 = addSetup(second, SetupKind::Milling, "Top");
    s2.frame = setup.frame;
    s2.stock = setup.stock;
    fc::ElementKey floor;
    Selection floorPick;
    floorPick.kind = SelectKind::Pockets;
    if (levelFaceAt(pocketed, 15, floor)) floorPick.keys.push_back(floor);
    for (const char* strategy : {"pocket", "steady clear"}) {
      const int id = addOperation(second, s2, strategy, flat6);
      findOperation(second, id)->picks["pockets"].push_back(floorPick);
      why.clear();
      const bool made = generate(second, id, hollow, nullptr, &why);
      const Operation* cut = findOperation(second, id);
      bool inside = made;
      double lowest = 0;
      for (const Move& m : cut->path.moves) {
        if (m.kind != Move::Kind::Cut && m.kind != Move::Kind::Ramp) continue;
        inside = inside && m.to.X() >= 24 - 1e-4 && m.to.X() <= 38 + 1e-4 && m.to.Y() >= 19 - 1e-4 && m.to.Y() <= 23 + 1e-4;
        lowest = std::min(lowest, m.to.Z());
      }
      check(made && cut->state == OperationState::Valid && inside && near(lowest, -6, 1e-6),
            std::string(strategy) + " on a 20 x 10 pocket 5 deep, 6 mm tool: down to its floor at -6, the centre kept 3 from its walls " + why);
    }
  }

  std::printf("\n%s\n", failures ? "FAILED" : "all ok");
  return failures ? 1 : 0;
}
