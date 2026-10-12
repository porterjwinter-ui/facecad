// Manufacturing: the flat milling strategies and drilling.
//
// Three layers, each usable without the one above it:
//
//   1. Offsetting. A contour or a region of lines and arcs moved sideways by
//      a distance, exactly -- the one thing every strategy here stands on,
//      and which Cam.hpp leaves to this file.
//   2. Passes. For each strategy a plain settings struct and a function that
//      turns geometry into cutting passes. Nothing in them touches the model
//      or the job, so they can be called, and tested, with typed geometry.
//   3. Strategies. Each registered with the core under a name, with its
//      settings declared as data: it reads the operation's picks off the
//      model, calls layer 2, and hands the passes to the core's link().
//
// Conventions, on top of Cam.hpp's: a region's inside is on the LEFT of each
// of its loops (outlines counter-clockwise, holes clockwise) -- regionOf()
// turns any loops that way. An offset "inward" shrinks a region; a contour is
// offset to its left by a positive distance and to its right by a negative.
#pragma once

#include "Cam.hpp"

#include <functional>
#include <string>
#include <vector>

namespace fc::cam {

// =================================================================== offsets

enum class CornerStyle {
  Round,                           // the true offset: an arc round every corner that sticks out
  Sharp,                           // those arcs run on to a point instead, where the point is no further than twice the offset
};

// Closed loops as a region: each turned so that the region is on its left,
// whatever way it was drawn (a loop inside an odd number of others is a hole).
Region regionOf(const std::vector<Contour>& closedLoops);
// The same loops parted into the separate areas they make: each outline with
// the holes directly inside it. An island's own inner pocket is an area again.
std::vector<Region> regionsOf(const std::vector<Contour>& closedLoops);

// A region drawn in by `inward` (grown, when it is negative). The result is
// whole loops, inside on the left, at the height of the region's first span:
// none when nothing is left, several when the offset parts the region. Exact:
// offset lines stay lines and offset arcs arcs.
//
// How: every span is offset on its own, an arc is added round every corner
// that opens, all of it is cut where it crosses, and the pieces that are the
// full distance from the region's edge are kept and joined. Where that does
// not come out as whole loops -- spans lying on top of one another, an
// outline that crosses itself, curves that touch without crossing -- the
// answer is taken instead from the distance to the edge sampled over a grid,
// each point pulled onto the true offset and arcs fitted back within
// `tolerance`; `fellBack` says that happened.
bool offsetRegion(const Region& r, double inward, CornerStyle corners, double tolerance,
                  std::vector<Contour>& out, bool* fellBack = nullptr);
// One contour moved to its left. A closed one gives whole loops running the
// way it ran. An open one gives the stretches that stay the full distance
// from all of it, in order along it, each running its way; where the exact
// way fails it is done again on the contour as straight chords within
// `tolerance` (`fellBack`).
std::vector<Contour> offsetContour(const Contour& c, double left, CornerStyle corners, double tolerance,
                                   bool* fellBack = nullptr);
// The region with every inside corner tighter than `radius` rounded to it:
// what a tool centre confined to the region can follow without turning on
// the spot.
bool roundedRegion(const Region& r, double radius, double tolerance, std::vector<Contour>& out);

// The largest circle that fits in a region, within `tolerance`: its radius,
// and a point near its centre. 0 for no region.
double inradiusOf(const Region& r, double tolerance, gp_Pnt* deepest = nullptr);

// One loop of a clearing: an offset of the region, `level` steps in from the
// first.
struct Ring {
  Contour path;
  int  level = 0;
  int  parent = -1;                // the ring one step out that it lies against (a place in the list); -1 for the first level
  bool extra = false;              // put in between two steps so that nothing is left where the region closes up
};
// The successive offsets of a region until nothing is left: at `first`, then
// every `stepover` further in. `reach` is the radius of the tool: where a
// part of the region closes up between two steps and would leave a strip the
// tool does not reach, a ring is put in between.
std::vector<Ring> clearingRings(const Region& r, double first, double stepover, double reach, double tolerance,
                                bool* fellBack = nullptr);
// The rings in the order to cut them from the inside out: every ring after
// all the rings inside it, so that none is cut at the tool's full width
// except the innermost of each part.
std::vector<int> insideOut(const std::vector<Ring>& rings);

// What a tool of a diameter cannot reach of a region: its corners tighter
// than the tool, and its necks narrower. As a region again (inside on the
// left), empty when the tool reaches everything.
Region unreachedBy(const Region& r, double diameter, double tolerance);

// The stretches of a contour that `keep` holds for, found by trying points
// no further apart than `step` and closing in on each change to within
// `tolerance`.
std::vector<Contour> clipped(const Contour& c, const std::function<bool(const gp_Pnt&)>& keep, double step, double tolerance);
// The distance along a contour of its point nearest (x, y) in plan.
double nearestAlong(const Contour& c, double x, double y, double* distance = nullptr);
// Where the straight line through (x, y) in the direction (dx, dy) crosses a
// region's edge, as distances along the line, in order.
std::vector<double> crossings(const Region& r, double x, double y, double dx, double dy);
// A whole circle as a contour of one span, started at angle 0.
Contour circleContour(double cx, double cy, double radius, double z, bool ccw);
// A contour at one height.
Contour atHeight(const Contour& c, double z);

// How an open pocket is carried out past its open sides.
enum class OpenEnds { Tangent, Closest, Parallel };
// A pocket's outline with every run of open spans pushed out by `beyond`, so
// that a tool confined to the result runs out over the open sides: the walls
// at either end of the run carried on straight (Tangent), or both ends moved
// square to the open side (Closest, Parallel). False when the carried-on
// walls cross before they get there.
bool openedOutline(const Contour& outline, const std::vector<int>& openSpans, double beyond, OpenEnds how,
                   Contour& out, std::string* why = nullptr);

// ============================================================ shared by passes

enum class Compensation {
  InComputer,                      // the path is already offset by the radius
  InControl,                       // the path lies on the geometry; the control offsets it
  Wear,                            // offset here, and the control takes off a small typed wear as well
  InverseWear,                     // the same, the wear entered with the other sign
  Off,                             // the tool centre on the geometry
};
enum class CornerMode { Roll, Sharp, SharpWithLoop };

// A stretch of path and what kind of move it is to be.
struct Stretch {
  Contour    path;
  Move::Kind kind = Move::Kind::Cut;
  double     feed = 0;             // 0: the feed its kind has
  bool       hop = false;          // the tool comes to it over the top, by the retract the link settings give
  int        compensation = 0;
};
// Stretches into a toolpath: the core's link() for the way to the first, the
// hops and the way out, each stretch as moves of its own kind. Stretches that
// follow one another without `hop` must begin where the last ended.
bool linkStretches(const std::vector<Stretch>& stretches, const LinkSettings& s, Toolpath& out, std::string* why = nullptr);
// One toolpath after another as one.
void appendPath(Toolpath& to, const Toolpath& more);

// A helix down a circle: whole and part turns as arcs, ending at `endAngle`
// (radians) at the height `zTo`, no steeper than `angle` degrees from flat
// and dropping no more than `maxPerTurn` a turn (0: no limit).
Contour helixDown(double cx, double cy, double radius, double zFrom, double zTo, double angle, double maxPerTurn,
                  bool ccw, double endAngle);

// ====================================================================== face

struct FaceSettings {
  double toolDiameter = 0;
  double stepover = 0;
  double angle = 0;                // of the passes, from +X
  double extension = 0;            // how far each pass runs beyond the area
  double offset = 0;               // the area grown by this first
  CutDirection direction = CutDirection::BothWays;
  bool   clockwiseSpindle = true;
  bool   fromOtherSide = false;
  enum class Turn { Arc, Straight, Lift } turn = Turn::Arc;      // how one pass leads into the next when cutting both ways
  bool   runOff = false;           // a tool radius further at the end of the last pass, before lifting
  double tolerance = 0.01;
};
// Straight passes across an area at one height. Both ways with Arc or
// Straight turns: one pass, each line led into the next. Otherwise one pass a
// line.
std::vector<Pass> facePasses(const Region& area, double z, const FaceSettings& s, std::string* why = nullptr);

// ==================================================================== contour

struct TabSettings {
  bool   on = false;
  enum class Place { ByDistance, ByCount, AtPoints } place = Place::ByDistance;
  double distance = 0;             // between tabs, along the contour
  int    count = 0;
  bool   alsoPoints = false;       // picked points as well as the spread ones
  std::vector<gp_Pnt> points;
  double width = 0, height = 0;
  bool   triangular = false;
};
struct ContourSettings {
  double toolRadius = 0;
  bool   onLeft = true;            // the side of the contour, as it is drawn, that the tool keeps to
  CutDirection direction = CutDirection::Climb;
  bool   clockwiseSpindle = true;
  double radialStock = 0;
  Compensation compensation = Compensation::InComputer;
  double radiusAllowance = 0;      // InControl: inside corners rounded so that a cutter this much larger still fits
  CornerMode corners = CornerMode::Roll;
  double loopRadius = 0;           // SharpWithLoop
  int    roughingPasses = 0;
  double roughingStepover = 0;
  int    finishingPasses = 1;
  double finishingStepover = 0;
  double finishFeed = 0;
  bool   repeatFinish = false;
  bool   leadsOnAllFinishing = true;
  bool   finishOnlyAtFinalDepth = false;
  double overlap = 0;              // closed finishing passes run this far past where they began
  double extendStart = 0, extendEnd = 0;      // open paths carried on straight, after offsetting
  double taperAngle = 0;           // walls leaning out by this, from `top` down
  double top = 0;
  double minimumRadius = 0;        // inside corners of the path no tighter than this
  TabSettings tabs;
  std::vector<gp_Pnt> entry;       // closed passes start at their point nearest one of these
  double tolerance = 0.01;
};
// The passes of contours at each of `levels` (heights, from the top down):
// roughing passes from the outside in toward the wall, then the finishing
// ones. Each contour is an area of its own for ordering.
std::vector<Pass> contourPasses(const std::vector<Contour>& contours, const std::vector<double>& levels,
                                const ContourSettings& s, std::vector<std::string>* warnings = nullptr);
// A pass lifted over tabs: `bottom` is the lowest the cut goes, and material
// `height` high is left standing on it at each place (distances along the
// pass), `width` wide once the tool has passed on both sides.
Contour withTabs(const Contour& pass, const std::vector<double>& places, double width, double toolDiameter,
                 double bottom, double height, bool triangular);
// Where the tabs of a pass go, as distances along it.
std::vector<double> tabPlaces(const Contour& pass, const TabSettings& t);

// ==================================================================== pocket

struct PocketSettings {
  double toolRadius = 0;
  double stepover = 0;
  CutDirection direction = CutDirection::Climb;
  bool   clockwiseSpindle = true;
  double radialStock = 0;
  bool   rest = false;             // only what a cutter of restDiameter left
  double restDiameter = 0;
  int    finishingPasses = 0;      // along the walls, after the clearing
  double finishingStepover = 0;
  double finishFeed = 0;
  bool   repeatFinish = false;
  double overlap = 0;
  bool   spiral = false;           // each ring led into the next along a short straight, as one pass
  double minimumRadius = 0;
  double smoothing = 0;            // how far roughing passes may be rounded off at corners
  double tolerance = 0.01;
};
struct PocketPasses {
  std::vector<Pass> roughing;      // inside out; the first of each run is the one to ramp into
  std::vector<Pass> finishing;     // along the walls, leads on
  bool fellBack = false;
};
// One level of one pocket. `area` is where the tool's edge may go: the
// pocket's outline with its islands (an open pocket already carried out past
// its open sides).
bool pocketPasses(const Region& area, double z, const PocketSettings& s, PocketPasses& out, std::string* why = nullptr);

// ========================================================== steady-load clearing

struct ClearSettings {
  double toolRadius = 0;
  double load = 0;                 // the widest bite to take, as a straight cut's width
  double radialStock = 0;
  CutDirection direction = CutDirection::Climb;
  bool   clockwiseSpindle = true;
  double minimumRadius = 0;        // inside corners of the path no tighter than this
  double slotWidth = 0;            // of the slot opened where the tool starts buried: the circles' diameter plus the tool's. 0: one and a half tools
  double helixDiameter = 0;        // of the way down into closed material. 0: as the slot's circles
  double rampAngle = 2, maxRampStepdown = 0;
  double rampFrom = 0;             // the height ramps start at
  double lift = 0;                 // how far the tool is raised to cross cleared ground
  double linkFeed = 0;             // the feed for that crossing
  double slotFeed = 0;             // the feed where a channel is too narrow for anything but a full-width cut
  double tolerance = 0.01;
};
struct ClearReport {
  double cutLength = 0;            // cutting within the load
  double circleLength = 0;         // of that, in slot-clearing circles
  double fullWidthLength = 0;      // cut at the tool's full width, where no circle fits
  double linkLength = 0;
  int    entries = 0;              // ways down into closed material
  int    stages = 0;
};
// A clearing path for one level that never takes more than `load`: the
// widest part of the area is opened first -- down a helix where it is closed
// in, then along its middle in circles -- and from there the cleared ground
// is grown a ring at a time, each ring only as far out as keeps the tool's
// arc of contact no wider than a straight cut of `load` gives, into wider
// and wider corners, and last along the walls. `area` is where the tool's
// edge may go; `stock` is where there is material to begin with (the area
// itself for a closed pocket; smaller when the tool may start out over air).
bool clearingStretches(const Region& area, const Region& stock, double z, const ClearSettings& s,
                       std::vector<Stretch>& out, ClearReport* report = nullptr, std::string* why = nullptr);

// The angle of a tool's edge that is in material, along a path through a
// stock: for seeing how a clearing path loads the cutter. The stock is cut
// away as the path goes, on a grid of `cell`.
struct Engagement {
  double worst = 0;                // degrees, the largest over the cutting moves
  double mean = 0;                 // degrees, over the cutting length
  double within = 0;               // the share of cutting length at or under `limit`
  double cutLength = 0;
};
Engagement engagementAlong(const std::vector<Stretch>& stretches, const Region& stock, double toolRadius,
                           double limit, double cell);
// The arc of contact, in degrees, of a straight cut `load` wide.
double contactAngle(double load, double toolRadius);

// ============================================================ slot and trace

struct SlotSettings {
  double toolDiameter = 0;
  double backoff = 0;              // back along the slot before lifting out
  bool   repeat = false;
  double extension = 0;            // open slots carried on at both ends
  std::vector<gp_Pnt> hints;       // each slot starts at whichever end is nearer one of these
  double tolerance = 0.01;
};
// The line down the middle of a slot's outline, and how wide the slot is.
// False for an outline that is not one width all along.
bool slotCentre(const Region& outline, double tolerance, Contour& centre, double& width, std::string* why = nullptr);
std::vector<Pass> slotPasses(const std::vector<Contour>& centres, const std::vector<double>& levels, const SlotSettings& s);

struct TraceSettings {
  double side = 0;                 // sideways: positive to the left of the curve as drawn
  double axialOffset = 0;
  double extension = 0;
  double maxAngle = 90;            // stretches steeper than this, from flat, are left out
  int    stepdowns = 1;
  double stepdown = 0;
  enum class UpDown { Both, Down, Up } upDown = UpDown::Both;
  int    repeats = 0;
  double tolerance = 0.01;
};
// Passes along curves that keep their own heights.
std::vector<Pass> tracePasses(const std::vector<Contour>& curves, const TraceSettings& s);

// ========================================================= engrave and chamfer

// The height above a tool's tip at which it is `radius` wide: how deep a
// pointed cutter goes to cut that far out. The tip's own height when the tip
// is already that wide.
double heightForRadius(const ToolOutline& o, double radius);

struct EngraveSettings {
  double top = 0;                  // the surface engraved into
  double maxDepth = 0;             // 0: as deep as the tool's cutting edge goes
  double sharpCornerAngle = 175;   // corners more open than this get no run-up
  double step = 0;                 // how finely the middle lines are followed. 0: chosen from the width
  double tolerance = 0.01;
};
// V-carving of closed regions: the tool down the middle between the sides,
// as deep as makes it touch both, rising to nothing in each corner.
std::vector<Pass> engravePasses(const std::vector<Region>& regions, const ToolOutline& tool, const EngraveSettings& s);

struct ChamferSettings {
  double width = 0;                // the finished width on a sharp edge; extra, on the lower edge of a modelled one
  double tipOffset = 0;            // how far below the chamfer's lower edge the tip runs
  double clearance = 0;            // kept between the cutter and the other picked edges
};
// Where a tapered cutter runs to cut a chamfer on an edge at height 0 with a
// wall straight below it: how far out from the wall its centre is, and how
// far below the edge its tip.
void chamferPlace(const ToolOutline& tool, const ChamferSettings& s, double& out, double& below);

// ============================================================ round features

struct RoundFeature {
  gp_Pnt top;                      // on the axis, at the feature's top
  double diameter = 0;
  double depth = 0;
  bool   boss = false;             // a pin standing up, not a hole
  bool   through = false;
  int    hole = -1;                // its place among the holes it came from
  ElementKey face;                 // a pin's wall; valid when `named`
  bool   named = false;
};
// Pins: round walls the whole way round that look away from their axis,
// standing along the tool. What findHoles is for holes.
bool findBosses(const Model& m, const SetupGeometry& g, std::vector<RoundFeature>& out, std::string* why = nullptr);

struct RoundSettings {
  double toolRadius = 0;
  CutDirection direction = CutDirection::Climb;
  bool   clockwiseSpindle = true;
  double radialStock = 0;
  int    stepovers = 1;            // passes sideways, the last at size
  double stepover = 0;
  int    finishingPasses = 0;
  double finishingStepover = 0;
  bool   repeat = false;
  Compensation compensation = Compensation::InComputer;
  bool   leadToCentre = false;     // holes: in from the middle and out to it
  double leadRadius = 0, leadLinear = 0;
  double top = 0, bottom = 0;      // heights
};
struct BoreSettings : RoundSettings {
  double pitch = 0;                // down a turn
  bool   byAngle = false;
  double angle = 2;                // the helix's slope instead of a pitch
};
struct CircleSettings : RoundSettings {
  std::vector<double> levels;      // heights, from the top down; empty: one pass at `bottom`
};
struct ThreadSettings : RoundSettings {
  double pitch = 0;
  bool   rightHand = true;
  double threadDepth = 0;          // major less minor diameter: added to a hole modelled at its minor size, taken off a pin modelled at its major
  int    starts = 1;
  double startAngle = 0;
  int    teeth = 1;                // rows of teeth on the cutter: 1 a single point
  bool   helicalLeads = false;
};
// Each gives stretches for one feature: leads, cuts, and the hop to it.
std::vector<Stretch> boreStretches(const RoundFeature& f, const BoreSettings& s);
std::vector<Stretch> circleStretches(const RoundFeature& f, const CircleSettings& s);
std::vector<Stretch> threadStretches(const RoundFeature& f, const ThreadSettings& s);

// ================================================================== drilling

enum class DrillCycle {
  Drill,                           // feed down, rapid out
  CounterboreDwell,                // feed down, wait, rapid out
  ChipBreak,                       // in bites, backing off a little between them
  DeepPeck,                        // in bites, right out between them
  BreakThrough,                    // slower for the last stretch through the far side
  GuidedDeep,                      // a long drill entered slowly into a pilot hole
  Tap, TapLeft, TapRight,          // Tap: the hand of the tool
  TapChipBreak,
  Ream,                            // feed down, feed out
  BoreDwell,                       // feed down, wait, feed out
  StopBore,                        // feed down, stop the spindle, rapid out
  FineBore,                        // feed down, stop, step off the wall, rapid out
  BackBore,                        // through, step out, cut upward from the far side
  CirclePocket, BoreMill, ThreadMill,      // milled by the control's own cycle: nothing is drawn
  Custom,
};
const char* drillCycleName(DrillCycle c);
bool drillCycleFromName(const std::string& name, DrillCycle& out);

struct DrillSettings {
  DrillCycle cycle = DrillCycle::Drill;
  double clearance = 0, retract = 0;     // heights
  double feedAbove = 0;            // how far above each hole's top the feed starts
  bool   depthFromHole = true;     // off: every hole to `bottom`
  double bottom = 0;
  bool   tipThrough = false;       // depth measured to the full diameter, not the point
  double breakThrough = 0;         // and this much further
  double tipLength = 0;            // of the tool's point
  double feed = 0, retractFeed = 0;
  double dwell = 0;
  double peck = 0, peckReduction = 0, minimumPeck = 0;
  double accumulated = 0;          // ChipBreak: right out after this much depth; 0: never
  double chipBreak = 0;            // how far it backs off
  double breakDistance = 0, breakFeed = 0, breakSpeed = 0;        // BreakThrough
  double pilotDepth = 0, positionFeed = 0, positionSpeed = 0;     // GuidedDeep
  bool   stopSpindleEntering = false;
  double dwellDepth = 0;
  double pitch = 0;                // taps
  bool   toolRightHand = true;
  double shift = 0;                // FineBore, BackBore
  double backDepth = 0;            // BackBore: how far up from the far side it cuts
  double spindleSpeed = 0;
  // the control's milling cycles
  double cycleDiameter = 0, cycleStepover = 0, cyclePitch = 0, cycleStock = 0, cycleStep = 0;
  bool   cycleClimb = true, cycleRepeat = false, threadRightHand = true;
  std::string custom;              // Custom: what is passed on
};
// One hole's cycle, worked out.
struct HoleCycle {
  DrillCycle cycle = DrillCycle::Drill;
  gp_Pnt at;                       // at the height the feed starts from
  double top = 0, bottom = 0;      // the hole's top; how deep the tool goes (heights)
  double clearance = 0, retract = 0;
  double feed = 0, retractFeed = 0, dwell = 0;
  std::vector<double> bites;       // the heights it feeds to in turn; the last is `bottom`
  std::vector<bool>   fullRetract; // after each bite but the last: right out, or only back by chipBreak
  double chipBreak = 0;
  double slowFrom = 0, slowFeed = 0, slowSpeed = 0;       // BreakThrough: from this height at this feed and speed
  double pilotTo = 0, positionFeed = 0, positionSpeed = 0;
  bool   stopSpindleEntering = false;
  double pitch = 0;
  bool   leftHand = false;
  double shift = 0, backTo = 0;
  double speed = 0;
  bool   canned = false;           // the core has a cycle that says all of it
  std::string text;                // the whole of it as words, for a post
};
// The bites of a pecking cycle: the first `peck` deep, each after it less by
// `reduction` but never less than `least`, the last whatever is left.
std::vector<double> peckDepths(double depth, double peck, double reduction, double least);
// The cycle of each feature, in the order given.
bool drillCycles(const std::vector<RoundFeature>& holes, const DrillSettings& s, std::vector<HoleCycle>& out, std::string* why = nullptr);
// Cycles as a toolpath. A hole whose cycle the core knows is one Cycle move;
// any other is written out as its plain moves. Before each comes a Marker
// carrying the cycle in full ("cycle chip-break ..."), and after a
// written-out one a Marker "cycle end", so a post with the cycle can put it
// back.
Toolpath drillPath(const std::vector<HoleCycle>& cycles);

// How the features of an operation are chosen and ordered.
struct RoundSelection {
  enum class By { Faces, Points, DiameterRange } by = By::Faces;
  std::vector<ElementKey> faces;   // hole walls, pin walls
  std::vector<gp_Pnt> points;      // Points: where, and the height the hole opens at
  bool   sameDiameter = false, sameDepth = false, sameTop = false;
  double minimumDiameter = 0, maximumDiameter = 0;
  bool   holes = true, bosses = false;
  Region within;                   // loops that keep to the holes inside them; none: no limit
  HoleOrder order = HoleOrder::AsGiven;
  bool   reverse = false;
  int    byDepth = 0;              // 1 highest tops first, -1 lowest first
  bool   alongToolOnly = true;
};
// The features a selection takes, in the order to work them.
bool chooseRound(const RoundSelection& s, const std::vector<Hole>& holes, const std::vector<RoundFeature>& bosses,
                 std::vector<RoundFeature>& out, std::string* why = nullptr);
// The same list, reordered.
std::vector<RoundFeature> orderRound(const std::vector<RoundFeature>& f, HoleOrder order, bool reverse);
// How far the tool travels between the tops, in the order given.
double travelOf(const std::vector<RoundFeature>& f);

// ============================================================ hole recognition

// Holes that are alike: the same steps of the same sizes, through or blind,
// the same point, the same thread.
struct HoleKind {
  std::vector<HoleSegment> segments;       // of the first of them, top to bottom
  double diameter = 0, depth = 0;
  bool   through = false;
  double tipAngle = 0;
  bool   threaded = false;
  double threadPitch = 0, threadDiameter = 0;
  bool   rightHand = true;
  std::vector<int> holes;          // places in the list given
};
struct RecogniseSettings {
  double within = 1e-4;            // sizes this close are the same
  double maximumDiameter = 0;      // 0: any
  double minimumAngle = 0, maximumAngle = 0;       // of the axis from the tool, degrees; both 0: along the tool only
  bool   anyDirection = false;
};
// The kinds of hole among `holes`, by diameter and then by depth.
std::vector<HoleKind> recogniseHoles(const std::vector<Hole>& holes, const RecogniseSettings& s = {});
// A hole turned over, to be drilled from its other end; and the two halves
// of a through hole, each drilled from its own side.
Hole flipped(const Hole& h);
std::vector<Hole> split(const Hole& h);
// A hole without its top or its bottom step.
Hole withoutTop(const Hole& h);
Hole withoutBottom(const Hole& h);
// Each step of a hole as a hole of its own.
std::vector<Hole> exploded(const Hole& h);

enum class HoleAction { Spot, Drill, Counterbore, Bore, Tap, Ream, Countersink };
const char* holeActionName(HoleAction a);
// How a step's tool is looked for.
struct ToolSearch {
  std::vector<ToolKind> kinds;
  enum class Size { Hole, Counterbore, TapDrill, Thread, Ratio, Range, Exact } size = Size::Hole;
  double value = 0, most = 0;      // Ratio: of the hole's diameter. Range: least and most. Exact: the diameter
  bool   nextSmaller = true;       // none of the size: the largest smaller one
  double tipAngle = 0;             // 0: any
  double minimumLength = 0;        // sticking out of the holder
  std::string preset;
};
struct HoleStep {
  HoleAction action = HoleAction::Drill;
  DrillCycle cycle = DrillCycle::Drill;
  ToolSearch tool;
  std::map<std::string, std::string> values;       // settings of the drill operation it makes, as formulas
};
// A rule: what a hole must be like, and what is done to one that is.
struct HoleRule {
  std::string name;
  int    priority = 0;             // of several that fit, the highest
  double within = 0.01;            // how near a size must be to fit
  // -1 either, 0 no, 1 yes
  int    through = -1, threaded = -1, counterbored = -1, countersunk = -1;
  double minimumDiameter = 0, maximumDiameter = 0; // 0: no limit
  double minimumDepth = 0, maximumDepth = 0;
  std::vector<HoleStep> steps;
};
// The rules to begin from: plain holes spotted and drilled (pecked when deep),
// counterbored ones opened with a flat cutter after, tapped ones drilled to
// tap size and tapped.
std::vector<HoleRule> standardHoleRules();
bool fits(const HoleRule& r, const HoleKind& k);
// One operation a rule would make for a kind of hole.
struct PlannedDrill {
  int        kind = 0;             // which of the kinds
  std::string rule;
  HoleAction action = HoleAction::Drill;
  DrillCycle cycle = DrillCycle::Drill;
  int        tool = 0;             // an id in the library; 0: none fits, to be chosen
  double     toolDiameter = 0;     // what was looked for
  std::map<std::string, std::string> values;
};
struct HolePlanSettings {
  bool fewestToolChanges = true;   // off: every operation of a hole size together
  bool oneSpotDrill = true;        // one spot drill for every size
};
// The operations the best-fitting rule makes for each kind, in the order to
// run them.
std::vector<PlannedDrill> planHoles(const std::vector<HoleKind>& kinds, const std::vector<HoleRule>& rules,
                                    const ToolLibrary& tools, const HolePlanSettings& s = {});
// The tool a search finds in a library for a kind of hole: its id, 0 for none.
int findToolFor(const ToolSearch& t, const HoleKind& k, const ToolLibrary& tools, double* wanted = nullptr);
// The plan put into a setup as drill operations picking the holes' own
// walls. Returns the new operations' ids.
std::vector<int> applyHolePlan(Job& j, Setup& s, const std::vector<PlannedDrill>& plan, const std::vector<HoleKind>& kinds,
                               const std::vector<Hole>& holes, int into = 0);

// =============================================================== registering

// The names the strategies here are registered under.
//   "face"  "outline"  "pocket"  "steady clear"  "slot"  "follow"
//   "v-carve"  "edge break"  "thread mill"  "spiral bore"  "circle mill"
//   "drill"
std::vector<StrategyDecl> mill2DStrategies();
// Registers them all with the core. To be called once as the program starts.
void registerMill2D();

}  // namespace fc::cam
