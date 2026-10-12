// Manufacturing: what every machining strategy, the simulation and the NC
// output stand on.
//
// A JOB holds the tools a design uses, its machines, and its SETUPS -- one
// holding of the part on a machine each: a work coordinate system, the model,
// fixtures, stock. A setup holds OPERATIONS: a strategy by name, a tool, and
// the strategy's settings as named parameters that may be formulas. A strategy
// turns an operation into cutting PASSES; link() turns passes into a TOOLPATH,
// the moves a machine makes. Everything else here is what those steps need:
// the exact outline of a cutter, contours and pockets and holes read off the
// model, heights, in-process stock, time, and the text all of it is saved as.
//
// Units, everywhere: lengths in millimetres, angles in degrees, feeds in
// millimetres a minute, spindle speeds in turns a minute, times in seconds.
// Positions in a toolpath, a contour, a mesh or a stock model are in the
// SETUP's coordinates (Z along the tool, pointing away from the work), never
// the model's, unless a name says otherwise.
//
// Nothing here guesses. A reference is a named piece of the model (an
// ElementKey) or a typed value; where several things would answer a question
// the function says so instead of taking the first. A function that can fail
// returns false (or an empty result) and a reason of a few words.
//
// What is NOT here, so nobody looks for it: the strategies themselves, the
// offsetting of a contour by a cutter's radius (the 2D strategies own it),
// the writing of NC code, the moving machine, and anything on screen.
#pragma once

#include "Identity.hpp"

#include <TopoDS_Shape.hxx>
#include <gp_Ax1.hxx>
#include <gp_Ax3.hxx>
#include <gp_Dir.hxx>
#include <gp_Pnt.hxx>
#include <gp_Trsf.hxx>
#include <gp_XYZ.hxx>

#include <array>
#include <cstdint>
#include <functional>
#include <limits>
#include <map>
#include <set>
#include <string>
#include <utility>
#include <vector>

namespace fc::cam {

// ===================================================================== tools

enum class ToolKind {
  // milling
  FlatMill, BallMill, BullNoseMill, ChamferMill, TaperedMill, LollipopMill, FaceMill, SlotMill,
  DovetailMill, RadiusMill, ThreadMill, FormMill,
  // hole making
  Drill, SpotDrill, CenterDrill, Reamer, TapRight, TapLeft, BoringBar, Counterbore, Countersink,
  // turning
  TurnGeneral, TurnBoring, TurnGrooving, TurnThreading,
  // cutting: the "diameter" of these is the width of the cut they leave (the kerf)
  Laser, Plasma, Waterjet,
  Probe,
  Holder,        // a holder kept in a library as an entry of its own
};
enum class ToolFamily { Milling, HoleMaking, Turning, Cutting, Probe, Holder };
ToolFamily familyOf(ToolKind k);
// The words a formula compares tool_type with, and a file holds: "flat mill",
// "ball mill", "drill", "tap right hand" ...
const char* toolKindName(ToolKind k);
bool toolKindFromName(const std::string& name, ToolKind& out);

enum class ToolMaterial { Unspecified, HSS, TiCoated, Carbide, Ceramic };
enum class Coolant { Off, Flood, Mist, ThroughTool, Air, AirThroughTool, Suction, FloodMist, FloodThroughTool };
const char* coolantName(Coolant c);                       // "off", "flood", "through tool" ...
bool coolantFromName(const std::string& name, Coolant& out);

// One slice of a shaft or a holder: a cone or a cylinder, the stack counted
// upward from the cutter.
struct StackSegment {
  double height = 0, lowerDiameter = 0, upperDiameter = 0;
  bool   aboveGauge = false;       // holders: this slice sits above the line where holder meets spindle
};

struct Holder {
  std::string name, vendor, productId, productLink;
  std::vector<StackSegment> segments;
  double gaugeLength = 0;          // 0: worked out from the segments
};
// The typed gauge length, or the height of the slices below the gauge line.
double gaugeLengthOf(const Holder& h);

// One named set of cutting data: a tool keeps several, per material or per
// kind of cut.
struct CuttingData {
  std::string name = "Default";
  std::string material;
  double spindleSpeed = 0, rampSpindleSpeed = 0;
  double feedCutting = 0, feedLeadIn = 0, feedLeadOut = 0, feedRamp = 0, feedPlunge = 0, feedTransition = 0;
  Coolant coolant = Coolant::Flood;
  bool   useStepdown = false, useStepover = false;
  double stepdown = 0, stepover = 0;
  // turning
  bool   constantSurfaceSpeed = false;
  double surfaceSpeed = 0;         // metres a minute
  bool   feedPerRevolution = false;   // the feeds above are then millimetres a turn
  // laser, plasma, water jet: the machine works from a quality number instead of feeds
  bool   byQuality = false;
  int    quality = 0;
};

// The two views of one speed, and of one feed.
double surfaceSpeedOf(double diameter, double spindleSpeed);          // metres a minute
double spindleSpeedFor(double diameter, double surfaceSpeed);
double feedPerToothOf(double feed, double spindleSpeed, int flutes);
double feedForTooth(double perTooth, double spindleSpeed, int flutes);
double feedPerTurnOf(double feed, double spindleSpeed);
double feedForTurn(double perTurn, double spindleSpeed);

struct ProfilePoint { double r = 0, z = 0; };             // radius at a height above the tip

// A turning insert. Shapes are the makers' letters; those with an inscribed
// circle are outlined exactly (C D E M V 80 55 75 86 35 degree rhombs, S
// square, T triangle, W trigon, H hexagon, O octagon, P pentagon, R round).
struct TurningInsert {
  char   shape = 'C';
  double reliefAngle = 0;
  char   tolerance = 'M', crossSection = 'G';
  double inscribedCircle = 12.7, thickness = 4.76, cornerRadius = 0.8;
  // grooving and threading inserts
  double width = 0, grooveWidth = 0, length = 0;
  double minPitch = 0, maxPitch = 0, threadProfileAngle = 60;
  bool   internalThread = false;
  int    tipType = 0;               // 0 flat, 1 point, 2 round
  double tipSize = 0;               // the flat's width, or the round's radius
};
struct TurningHolder {
  std::string style, clamping;
  bool   rightHand = true, roundShank = false;
  double cuttingWidth = 0, headLength = 0, overallLength = 0, shankWidth = 0, shankHeight = 0;
};
enum class CompensationPoint { TipTangent, Tip, TipCentre, InsertCentre };

// A metric ISO code ("CNMG120408") read into an insert: shape, relief, the
// inscribed circle that the edge-length digits stand for, thickness, corner
// radius. False, with a reason, for a code it cannot read whole.
bool insertFromCode(const std::string& code, TurningInsert& out, std::string* why = nullptr);
// The corners of an insert, sharp, in its own plane: the cutting corner at
// the origin, the insert lying back along -X before it is turned by
// `orientation` (degrees, counter-clockwise) and, with `flipped`, turned over.
// Empty for a shape that has no inscribed circle.
std::vector<std::pair<double, double>> insertOutline(const TurningInsert& i, double orientation = 0, bool flipped = false);

// A tool of any kind. One description: each kind reads the fields that mean
// something for it (toolProblem says which are missing), and ignores the rest.
struct Tool {
  int      id = 0;                 // what operations hold; given by the library, never reused in it
  ToolKind kind = ToolKind::FlatMill;
  std::string name, vendor, productId, productLink, comment;
  bool     inch = false;           // the unit it is SHOWN in; every length below is millimetres
  ToolMaterial material = ToolMaterial::Unspecified;
  bool     clockwise = true;       // spindle direction; off for left-hand tools
  int      flutes = 2;
  int      teeth = 1;              // thread mill: how many teeth up the cutter

  // Geometry. `diameter` is the cutting diameter: of a tapered or face mill
  // the diameter at the tip, of a dovetail or slot mill the widest, of a
  // lollipop or probe the ball, of a chamfer mill, countersink or centre
  // drill the body, of a laser the kerf.
  double diameter = 0, shaftDiameter = 0;
  double overallLength = 0, lengthBelowHolder = 0, shoulderLength = 0, fluteLength = 0;
  double cornerRadius = 0;
  double tipAngle = 0;             // the whole angle of a point: 118 for a drill, 90 for a spot drill or countersink
  double tipDiameter = 0, tipLength = 0;   // the flat of a chamfer mill; the pilot of a centre drill
  double taperAngle = 0;           // one side's angle from the axis
  double threadPitch = 0, threadProfileAngle = 60;
  double tipOffset = 0;            // form mill: how far its profile is shifted up the axis
  std::vector<ProfilePoint> profile;       // form mill: half its outline, from the tip up
  std::vector<StackSegment> shaft;         // between cutter and holder; empty: a plain shaft
  bool   hasHolder = false;
  Holder holder;

  // Turning
  TurningInsert insert;
  TurningHolder turnHolder;
  double orientation = 0;          // in the turret, degrees
  bool   flipped = false;
  CompensationPoint compensation = CompensationPoint::TipTangent;

  // What the machine is told
  int  number = 0, lengthOffset = 0, diameterOffset = 0, turret = 0;
  bool manualChange = false, liveTool = false, breakControl = false;

  std::vector<CuttingData> presets;
  // Fields driven by a formula on other fields of this tool: "shaftDiameter"
  // -> "tool_diameter". A cutting-data field ("stepover") is driven in every
  // preset. applyExpressions() works them out.
  std::map<std::string, std::string> expressions;
};

// A tool of a kind and size with the starting values a new one has: the shaft
// tied to the diameter, lengths in proportion, a drill's 118 degrees, one
// preset. Meant to be edited.
Tool newTool(ToolKind kind, double diameter);
// What stops a tool being used, in a few words, or nothing.
std::string toolProblem(const Tool& t);
// The numeric fields of a tool by the name a formula and a file know them by
// (without the tool_ prefix): "diameter", "fluteLength", "cornerRadius" ...
std::vector<std::string> toolFieldNames();
bool toolField(const Tool& t, const std::string& name, double& out);
bool setToolField(Tool& t, const std::string& name, double value);
// Every formula in `expressions` worked out and written to its field, in the
// order they depend on one another.
bool applyExpressions(Tool& t, std::string* why = nullptr);
// The preset of that name; the first when the name is empty; null when there
// is none.
const CuttingData* presetOf(const Tool& t, const std::string& name = "");
// The same cutting shape, whatever the lengths: what Replace Tool needs.
bool sameCuttingShape(const Tool& a, const Tool& b);

// The outline of a tool about its axis, exact: straight pieces and circular
// arcs in the (radius, height) half-plane, from the tip (height 0) upward --
// cutter, shoulder, shaft, holder.
struct OutlinePiece {
  enum class Part { Cutting, Body, Shaft, Holder };
  Part   part = Part::Cutting;
  bool   arc = false;
  double r0 = 0, z0 = 0, r1 = 0, z1 = 0;       // from and to
  double cr = 0, cz = 0, radius = 0;           // arc: its centre and radius
  double a0 = 0, sweep = 0;                    // arc: angle at (r0, z0) from the +r direction, and how far round (radians, + counter-clockwise)
};
struct ToolOutline {
  std::vector<OutlinePiece> pieces;
  std::string error;               // why there are none
  double height = 0;               // tip to the top of the last piece
  double cuttingHeight = 0;        // tip to the top of the cutting part
  double widest = 0;               // the largest radius anywhere
  double cuttingRadius = 0;        // the largest radius of the cutting part
};
ToolOutline toolOutline(const Tool& t, bool withHolder = true);
// The radius of the tool at a height above its tip: the widest, where the
// outline passes a height more than once. 0 off either end.
double radiusAt(const ToolOutline& o, double z, bool cuttingOnly = false);
// The lowest point of the tool at a distance from its axis: what decides how
// far a tool can come down over a point. +infinity beyond its widest.
double heightAt(const ToolOutline& o, double r, bool cuttingOnly = false);
// The outline as points, no chord further than `tolerance` from an arc: to be
// drawn, or spun into a solid.
std::vector<ProfilePoint> outlinePoints(const ToolOutline& o, double tolerance = 0.01);
// The spacing of passes that leaves a ridge of this height on a flat, for a
// cutter with a round end or corner. The flat diameter for a cutter without.
double stepoverForCusp(const Tool& t, double cusp);

struct ToolLibrary {
  std::string name;
  bool readOnly = false;
  std::vector<Tool>   tools;
  std::vector<Holder> holders;     // holders kept on their own
  int nextId = 1;
};
// Takes the tool in and returns the id it was given. A number of 0 becomes the
// next free number.
int addTool(ToolLibrary& lib, Tool t);
const Tool* findTool(const ToolLibrary& lib, int id);
Tool*       findTool(ToolLibrary& lib, int id);
bool removeTool(ToolLibrary& lib, int id);
int  duplicateTool(ToolLibrary& lib, int id);                    // 0 when there is no such tool
// A tool of another library copied into this one: how a design's own library
// takes in what it uses. Returns the new id, 0 when there is no such tool.
int  copyTool(const ToolLibrary& from, int id, ToolLibrary& to);
// The ids of the tools carrying a number: none, one, or -- a library allows
// it -- several.
std::vector<int> toolsNumbered(const ToolLibrary& lib, int number);
int  nextFreeNumber(const ToolLibrary& lib);
void renumberTools(ToolLibrary& lib, const std::vector<int>& ids, int start, int step);
// A tool's holder put among the library's holders. Returns its place there,
// -1 when the tool has none.
int  extractHolder(ToolLibrary& lib, int toolId);
struct ToolFilter {
  std::string text;                          // part of the name, any case
  std::vector<ToolKind> kinds;               // empty: any
  double minDiameter = 0, maxDiameter = 0;   // 0: no limit
  double minFluteLength = 0;
};
std::vector<int> searchTools(const ToolLibrary& lib, const ToolFilter& f);   // ids, in the library's order

std::string writeTool(const Tool& t);
bool readTool(const std::string& text, Tool& out, std::string* why = nullptr);
std::string writeLibrary(const ToolLibrary& lib);
bool readLibrary(const std::string& text, ToolLibrary& out, std::string* why = nullptr);

// =============================================================== expressions

// Everything a formula may name. `numbers` are held the way the design holds
// them (lengths and feeds in millimetres); the names in `plain` are counts,
// angles, speeds and yes/no values, which an inch design does not rescale.
// `texts` are names that stand for a word: tool_type, a choice parameter.
struct Names {
  std::map<std::string, double>      numbers;
  std::set<std::string>              plain;
  std::map<std::string, std::string> texts;
};
// A tool's figures under the names formulas use: tool_diameter,
// tool_fluteLength, tool_cornerRadius, tool_numberOfFlutes, tool_type ... and
// one preset's cutting data: tool_spindleSpeed, tool_feedCutting,
// tool_feedPlunge, tool_stepover, tool_coolant ...
Names toolNames(const Tool& t, const std::string& preset = "");

// The design's one expression evaluator (fc::sketch::evalExpression) with what
// manufacturing formulas add: a condition `test ? a : b`, nested as deep as
// wanted; comparisons == != < > <= >= joined by && and ||, negated by !;
// words in single quotes to compare a text name with (tool_type == 'face
// mill'); floorto, ceilto and roundto (value; step); normalizeAngleDegrees;
// isnan; arguments parted by ';' as well as ','; and the `Math.` spelling,
// under which the trigonometric functions work in radians as they do there
// (bare sin, cos ... are in degrees, as everywhere in the design).
// `wantLength`: the result is a length or a feed, so a bare number is in the
// design's unit.
bool evaluate(const std::string& expr, const Names& names, double& out, std::string* why = nullptr, bool wantLength = true);
bool evaluateCondition(const std::string& expr, const Names& names, bool& out, std::string* why = nullptr);
// A formula whose answer is a word: a quoted word, a text name, a condition
// choosing between them, or bare text taken as it stands.
bool evaluateText(const std::string& expr, const Names& names, std::string& out, std::string* why = nullptr);
// The names a formula refers to (not the words in quotes, not functions).
std::vector<std::string> namesUsed(const std::string& expr);

// ================================================================== contours

// A straight line, or an arc of a circle about a line parallel to Z -- its
// height changing evenly from one end to the other, so a helix is an arc too.
// An arc whose ends are the same place in X and Y is one whole turn.
struct Span {
  gp_Pnt from, to;
  bool   arc = false;
  double cx = 0, cy = 0;           // arc: its centre
  bool   ccw = true;               // arc: counter-clockwise seen from +Z
};
// Spans end to end. Closed: the last ends where the first begins.
struct Contour {
  std::vector<Span> spans;
  bool closed = false;
  bool empty() const { return spans.empty(); }
};
double radiusOf(const Span& s);                      // 0 for a line
double sweepOf(const Span& s);                       // radians, always positive; 0 for a line
double lengthOf(const Span& s);
double lengthOf(const Contour& c);
gp_Pnt pointAt(const Span& s, double t);             // t from 0 to 1
void   directionAt(const Span& s, double t, double& dx, double& dy);   // unit, in X and Y
gp_Pnt pointAlong(const Contour& c, double distance);                  // measured from its start
Contour reversed(const Contour& c);
// The area a closed contour goes round, seen from +Z: positive when it goes
// counter-clockwise. Arcs counted as arcs.
double signedArea(const Contour& c);
// The part of a contour between two distances along it, in the order given:
// backwards when `to` is less than `from`.
Contour partOf(const Contour& c, double from, double to);
// A closed contour started somewhere else: at the point of it nearest `near`.
Contour startedAt(const Contour& c, const gp_Pnt& near);
// An open contour carried on straight at its ends, tangent to how it arrives.
Contour extended(const Contour& c, double atStart, double atEnd);
// Its spans as points, no chord further than `tolerance` from its arc. The
// last point of a closed contour is its first again.
std::vector<gp_Pnt> flatten(const Contour& c, double tolerance);
// Points as the fewest lines and arcs that stay within `tolerance` of the
// straight runs between them: runs along a line become one line, runs round a
// circle one arc (never more than a half turn, so that every arc has one
// meaning). An arc is only read where the points turn gently enough that the
// arc stays within tolerance of the chords -- the corners of a square lie on a
// circle too, and are not one. `closed`: the last point joins the first.
Contour fitArcs(const std::vector<gp_Pnt>& points, bool closed, double tolerance);
// The straight spans of a contour refitted the same way; its arcs kept.
Contour smoothed(const Contour& c, double tolerance);

// A flat region: loops, each inside the last turning material to space and
// back (the outline of a face, then its holes, then islands in the holes).
struct Region { std::vector<Contour> loops; };
bool   inside(const Region& r, double x, double y);
double distanceTo(const Region& r, double x, double y);     // to its nearest edge, never negative
enum class Containment { Inside, Centre, Outside };
// May a tool of this radius stand with its centre here? Inside: the whole
// tool within the region, drawn in further by `offset`. Centre: its centre
// within, the region grown by `offset`. Outside: its edge may reach `offset`
// beyond.
bool allows(const Region& r, double x, double y, double toolRadius, Containment c, double offset = 0);

// ================================================================== toolpath

enum class ArcPlane { XY, XZ, YZ };

// One canned cycle at one hole, as a machine with such cycles is told it.
struct Cycle {
  enum class Kind { Drill, DrillDwell, ChipBreak, DeepPeck, Tap, Ream, Bore, BoreDwell, FineBore };
  Kind   kind = Kind::Drill;
  gp_Pnt at;                       // the hole, at the height the feed starts from
  double clearance = 0;            // where the tool travels between holes
  double bottom = 0;               // how deep it goes (a height, not a depth)
  double feed = 0, retractFeed = 0;    // retractFeed 0: at the feed (reaming, boring) or at rapid, by the kind
  double peck = 0;                 // depth of each bite
  double chipBreak = 0;            // ChipBreak: how far it backs off between bites
  double dwell = 0;                // seconds at the bottom
  double pitch = 0;                // Tap: millimetres a turn, the feed being pitch x speed
  double shift = 0;                // FineBore: how far it steps off the wall before coming out
};

struct Move {
  enum class Kind {
    Rapid,                         // at the machine's own speed
    Cut, LeadIn, LeadOut, Ramp, Plunge,
    Link,                          // at feed between cuts, without leaving the work
    Dwell,                         // `value` seconds
    Spindle,                       // `value` turns a minute, negative counter-clockwise, 0 stopped
    Coolant,                       // `value` a Coolant
    Cycle,                         // `cycle` names one of the toolpath's cycles
    Comment, Marker,               // `text`; a marker is for programs, a comment for people
  };
  Kind   kind = Kind::Rapid;
  gp_Pnt to;                       // where the tool tip ends
  bool   arc = false;              // from where the last move ended, round `centre`, to `to`
  gp_Pnt centre;
  ArcPlane plane = ArcPlane::XY;
  bool   ccw = true;               // seen from the + side of the axis the plane is square to
  gp_XYZ axis = gp_XYZ(0, 0, 1);   // the tool's axis, pointing from tip to spindle
  double feed = 0;                 // 0: the feed its kind has; otherwise this one
  double value = 0;
  int    cycle = -1;
  int    pass = -1;                // which cutting pass it belongs to: -1 none
  int    compensation = 0;         // radius compensation in the control: -1 left, +1 right
  std::string text;
};
bool isMotion(Move::Kind k);                          // Rapid .. Link
const char* moveKindName(Move::Kind k);

// What link() knew of a pass and its moves cannot say: kept with the
// toolpath so that it can be taken apart into passes again and linked afresh.
struct PassNote {
  int  area = 0;
  bool leadsOnLeft = true, leads = true, closed = false;
};
struct Toolpath {
  std::vector<Move>     moves;
  std::vector<Cycle>    cycles;
  std::vector<PassNote> passes;    // Move::pass is a place in this list
  std::vector<std::string> warnings;
  bool empty() const { return moves.empty(); }
};

// The plain moves a cycle stands for: down in bites, a dwell, out again.
// What a machine without the cycle is sent, and what time and stock are
// worked out from.
std::vector<Move> expandCycle(const Cycle& c);

// The feeds a toolpath is run at. Moves that carry no feed of their own run
// at the one their kind has.
struct FeedRates {
  double cutting = 1000, leadIn = 1000, leadOut = 1000, ramp = 300, plunge = 300, link = 1000;
  double rapid = 5000;             // the machine's fastest travel
  double scale = 1;                // every feed but the rapid multiplied by this
};
double feedOf(const Move& m, const FeedRates& f);

struct PathMeasure {
  double feedLength = 0, rapidLength = 0;
  double feedTime = 0, rapidTime = 0, dwellTime = 0;      // seconds
  std::map<Move::Kind, double> lengthBy, timeBy;
  gp_Pnt lo, hi;                   // the box the tool tip stays in
  bool   any = false;              // false: no motion, lo and hi mean nothing
  double time() const { return feedTime + rapidTime + dwellTime; }
};
// Length and time. The first motion has nowhere to come from and counts for
// nothing unless `start` says where the tool was.
PathMeasure measure(const Toolpath& p, const FeedRates& f, const gp_Pnt* start = nullptr);

// A toolpath under a rigid move or a mirror (which turns its arcs the other
// way): how a pattern repeats one.
Toolpath transformed(const Toolpath& p, const gp_Trsf& by);

std::string writeToolpath(const Toolpath& p);
bool readToolpath(const std::string& text, Toolpath& out, std::string* why = nullptr);

// =================================================================== heights

enum class HeightFrom {
  Clearance, Retract, Feed, Top, Bottom,     // one of the other four
  ModelTop, ModelBottom, StockTop, StockBottom,
  Selection,                                 // picked geometry: its highest point, or for Bottom its lowest
  Origin,                                    // the setup's own Z = 0
  Off,                                       // Feed only: no feed height, the tool comes straight down to the lead-in
};
const char* heightFromName(HeightFrom f);
bool heightFromFromName(const std::string& name, HeightFrom& out);
struct Height { HeightFrom from = HeightFrom::Origin; double offset = 0; };
struct Heights { Height clearance, retract, feed, top, bottom; };
// What the references stand on, in setup coordinates.
struct HeightGround {
  double modelTop = 0, modelBottom = 0, stockTop = 0, stockBottom = 0;
  bool   hasSelection[5] = {false, false, false, false, false};    // clearance, retract, feed, top, bottom
  double selection[5] = {0, 0, 0, 0, 0};
};
struct HeightValues {
  double clearance = 0, retract = 0, feed = 0, top = 0, bottom = 0;
  bool   feedOff = false;
};
// The five heights as numbers. Refuses heights that refer to one another in a
// ring, a Selection with nothing picked, and heights out of order (clearance
// below retract, retract below top, top below bottom).
bool resolveHeights(const Heights& h, const HeightGround& g, HeightValues& out, std::string* why = nullptr);

// ==================================================================== passes

struct DepthSettings {
  double maxStepdown = 0;          // 0: one level, at the bottom
  bool   even = false;             // the depth shared out equally instead of a short last level
  int    finishingSteps = 0;
  double finishingStepdown = 0;
};
// The levels to cut at, from the top down, the last one `bottom`.
std::vector<double> depthLevels(double top, double bottom, const DepthSettings& s);
// How far a wall leaning at `angle` has moved outward at a level below its top.
double taperOffset(double top, double z, double angle);
// Material to leave on a face that leans `slope` degrees from flat (0 a
// floor, 90 a wall): axial on a floor, radial on a wall, and between them
// radial x sin^2 + axial x cos^2 of the slope.
double stockOnSlope(double radial, double axial, double slope);

struct SidePass { double offset = 0; bool finishing = false; bool repeat = false; };
// The sideways passes of a wall cut, outermost first, as distances from the
// finished wall: roughing steps, then finishing steps of their own width,
// then -- with `repeat` -- the last one once more.
std::vector<SidePass> sidePasses(int roughing, double roughStepover, int finishing, double finishStepover, bool repeat);

enum class CutDirection { Climb, Conventional, BothWays };
// Does the material lie to the right of the way the tool travels? It does in
// a climb cut with a clockwise spindle.
bool materialOnRight(CutDirection d, bool clockwiseSpindle);
// A closed contour turned the way that puts material on the asked side:
// `around` an island or boss (material inside it), or within a pocket.
Contour directed(const Contour& closed, bool around, bool materialRight);

// One cutting pass: where the tool tip goes while it cuts.
struct Pass {
  Contour path;
  double  feed = 0;                // 0: the cutting feed
  int     area = 0;                // which pocket or region it belongs to, for ordering
  bool    leadsOnLeft = true;      // the side leads come in from: the side away from the material
  bool    leads = true;            // false: no lead-in or lead-out on this one
  int     compensation = 0;        // -1 left, +1 right: radius compensation left to the control
  int     retract = -1;            // how the tool comes to this pass: -1 as the settings say, else a RetractPolicy
};

struct Lead {
  bool   on = false;
  double radius = 0;               // of the flat arc that meets the cut tangent
  double sweep = 90;               // how far round that arc goes
  double linear = 0;               // a straight before the arc (after it, on the way out)
  bool   perpendicular = false;    // the straight square to the arc's end instead of tangent
  double verticalRadius = 0;       // a quarter turn down onto the lead (up off it)
};
enum class RampKind { Plunge, Helix, ZigZag, Profile, Predrill };
enum class RetractPolicy { Full, Minimum, Shortest };
enum class PassOrder { AsGiven, ByDepth, ByArea };
enum class HighFeedMode { Rapids, AxialAndRadial, Axial, Radial, SingleAxis, Never };

struct LinkSettings {
  HeightValues heights;            // clearance, retract and feed heights; top is where ramps start from
  Lead   leadIn, leadOut;
  RampKind ramp = RampKind::Plunge;
  double rampAngle = 2;            // from flat
  double rampDiameter = 0;         // Helix: its diameter. ZigZag: the length of each leg
  double maxRampStepdown = 0;      // Helix: the most it may drop in a turn. 0: no limit
  double rampClearance = 2;        // how far above `heights.top`, or above the last level cut there, ramps begin
  std::vector<gp_Pnt> predrill;    // Predrill: where holes already are
  std::vector<gp_Pnt> entry;       // closed passes start at their point nearest one of these
  RetractPolicy retract = RetractPolicy::Full;
  bool   rapidRetract = true;      // false: retracts at the lead-out feed
  double safeDistance = 2;
  bool   keepDown = false;         // hops no longer than maxStayDown are made without retracting,
  double maxStayDown = 0;
  double liftHeight = 0;           // lifted by this much
  PassOrder order = PassOrder::AsGiven;
  bool   nearestNext = false;      // among passes the order leaves equal, the nearest next
  bool   bothWays = false;         // every second open pass run backwards
  double tolerance = 0.01;         // for arcs that have to be written as lines
  // The highest the work stands along a straight hop, for Minimum retracts.
  // Without it a Minimum retract clears `heights.top`.
  std::function<double(const gp_Pnt&, const gp_Pnt&)> highest;
};
// Passes into a whole toolpath: for each pass the way down (a ramp of the
// chosen kind from the feed height), the lead-in, the cut, the lead-out, and
// the hop to the next -- then up to the clearance height. Every move made for
// a pass carries its number: its place in the order they are cut, which is
// its place in the toolpath's own `passes`. Refuses settings that cannot be
// met (a helix with no diameter, a predrill ramp with no holes).
bool link(const std::vector<Pass>& passes, const LinkSettings& s, Toolpath& out, std::string* why = nullptr);

// Rapids rewritten as feed moves at `highFeed`, for machines whose rapids do
// not travel straight: all of them, or those the mode does not let stand.
Toolpath withHighFeed(const Toolpath& p, HighFeedMode mode, double highFeed);

struct FeedOptimisation {
  double maxDirectionChange = 25;  // a corner turning more than this is slowed for
  double reducedRadius = 0;        // arcs tighter than this are cut slowed
  double reducedDistance = 0;      // how far before the corner the slowing starts
  double reducedFeed = 0;
  bool   innerOnly = false;        // only corners that turn away from the material
  bool   materialRight = true;
};
// Cutting moves split and slowed before sharp corners and on tight arcs.
Toolpath slowedAtCorners(const Toolpath& p, const FeedOptimisation& f);

// ---------------------------------------------- changing a finished toolpath
//
// Each takes a toolpath and gives a new one. They work on its cutting passes
// and link what is left afresh with `s`, so new leads and links obey the same
// heights and ramps as the old.

// The cutting passes of a toolpath, in order: each run of Cut moves that
// carries one pass number.
std::vector<Pass> passesOf(const Toolpath& p);
enum class Keep { Inside, Outside };
bool trimToRegion(const Toolpath& p, const Region& r, Keep keep, const LinkSettings& s, Toolpath& out, std::string* why = nullptr);
// What lies on the side of a plane its normal points to is kept.
bool trimToPlane(const Toolpath& p, const gp_Pnt& on, const gp_Dir& normal, const LinkSettings& s, Toolpath& out, std::string* why = nullptr);
bool deletePasses(const Toolpath& p, const std::vector<int>& passes, const LinkSettings& s, Toolpath& out, std::string* why = nullptr);
// Moves `first` to `last` (places in p.moves) taken out; a pass cut in two by
// it becomes two.
bool deleteMoves(const Toolpath& p, int first, int last, const LinkSettings& s, Toolpath& out, std::string* why = nullptr);
// Closed passes the line from `a` to `b` crosses start where it crosses them
// (at the crossing nearest `a`).
bool moveEntries(const Toolpath& p, const gp_Pnt& a, const gp_Pnt& b, const LinkSettings& s, Toolpath& out, std::string* why = nullptr);
// The hop that brings the tool to pass `before` made another way.
bool replaceLink(const Toolpath& p, int before, RetractPolicy with, const LinkSettings& s, Toolpath& out, std::string* why = nullptr);
bool reverseDirection(const Toolpath& p, const LinkSettings& s, Toolpath& out, std::string* why = nullptr);

// ==================================================================== setups

enum class SetupKind { Milling, Turning, Cutting, Additive, Inspection };
const char* setupKindName(SetupKind k);

// What the design hands over: the whole model with its names, and its
// separate bodies under the ids the design knows them by
// (Document::bodyParts). The body must outlive the Model.
struct Model {
  const Body* body = nullptr;
  std::vector<std::pair<FeatureId, TopoDS_Shape>> parts;
};

// A direction taken from the model, or typed.
struct AxisRef {
  enum class From { ModelX, ModelY, ModelZ, Face, Edge, Typed };
  From       from = From::ModelZ;
  ElementKey key;                  // Face: a flat face (its outward normal) or a round one (its axis). Edge: a straight edge (along it) or a circle (its axis)
  double     x = 0, y = 0, z = 1;  // Typed
  bool       flip = false;
};
enum class BoxSide { Min, Mid, Max };
// A point taken from the model, or typed.
struct PointRef {
  enum class From {
    ModelOrigin,
    Picked,                        // a corner; the middle of a straight edge; the centre of a circle
    StockBox, ModelBox,            // one of the 27 points of the box: a side, the middle or the other side along each axis of the setup
    StockFront, StockBack, ModelFront, ModelBack,    // turning: on the Z axis, where the stock or the model ends
    Typed,
  };
  From       from = From::ModelOrigin;
  ElementKey key;
  BoxSide    bx = BoxSide::Mid, by = BoxSide::Mid, bz = BoxSide::Max;
  double     x = 0, y = 0, z = 0;
};
// A work coordinate system by definition.
struct WorkFrame {
  enum class Orientation { Model, ZAndX, ZAndY, XAndY, Typed };
  Orientation orientation = Orientation::Model;
  AxisRef  first, second;          // the two axes the orientation names, in its order
  PointRef origin;
  // Typed: the three axes outright (X, then Y, then Z), as a user coordinate
  // system gives them.
  double tx[3] = {1, 0, 0}, ty[3] = {0, 1, 0}, tz[3] = {0, 0, 1};
};

enum class StockKind { RelativeBox, FixedBox, RelativeCylinder, FixedCylinder, RelativeTube, FixedTube, FromSolid, FromPreviousSetup };
enum class StockOffsets { None, SidesTopBottom, EachSide };
enum class StockAnchor { Low, Middle, High, Origin };   // where the model sits in fixed stock along an axis
struct Stock {
  StockKind kind = StockKind::RelativeBox;
  // Relative box
  StockOffsets offsets = StockOffsets::SidesTopBottom;
  double side = 1, top = 1, bottom = 0;
  double xLow = 0, xHigh = 0, yLow = 0, yHigh = 0, zLow = 0, zHigh = 0;    // EachSide
  double roundUp = 0;              // the size rounded up to a multiple of this; the extra shared between the two sides, on top along Z
  // Fixed box
  double width = 0, depth = 0, height = 0;
  StockAnchor anchorX = StockAnchor::Middle, anchorY = StockAnchor::Middle, anchorZ = StockAnchor::High;
  double offsetX = 0, offsetY = 0, offsetZ = 0;    // from the anchor: Low and Origin measure up from the stock's low side, High down from its high side
  // Cylinders and tubes stand along the setup's Z: on the Z axis itself in a
  // turning setup, through the middle of the model's box otherwise.
  double diameter = 0, innerDiameter = 0, length = 0;
  double radial = 0, front = 0, back = 0;          // relative: beyond the model
  StockAnchor anchorAlong = StockAnchor::High;     // fixed: High the model at the front
  double offsetAlong = 0;
  FeatureId solid = 0;             // FromSolid: a body of the design
};

struct StockShape {
  enum class Form { Box, Cylinder, Tube, Solid };
  Form   form = Form::Box;
  gp_Pnt lo, hi;                   // the box it fits in, setup coordinates
  double cx = 0, cy = 0, radius = 0, innerRadius = 0;     // cylinder, tube
  TopoDS_Shape solid;              // Solid: the body, in MODEL coordinates
};

struct Setup;
// A setup worked out against the model as it stands now.
struct SetupGeometry {
  gp_Ax3  frame;                   // the work coordinate system, in model coordinates
  gp_Trsf toSetup;                 // model coordinates to setup coordinates
  TopoDS_Shape model;              // the bodies to machine, model coordinates
  TopoDS_Shape fixtures;           // null when there are none
  gp_Pnt  modelLo, modelHi;        // the model's box, setup coordinates
  StockShape stock;
  gp_Pnt  toSetupPoint(const gp_Pnt& model) const;
  gp_Pnt  toModelPoint(const gp_Pnt& setup) const;
};
// `before`: the geometry of the setup before this one, which a setup whose
// stock is "from the previous setup" takes its raw material from.
bool resolveSetup(const Setup& s, const Model& m, SetupGeometry& out, std::string* why = nullptr,
                  const SetupGeometry* before = nullptr);
// A frame alone, the stock already known: an operation's own tool direction.
bool resolveFrame(const WorkFrame& f, const Model& m, const SetupGeometry& within, gp_Ax3& out, std::string* why = nullptr);
// The raw material as a solid in model coordinates: to be drawn, and to be
// meshed for the stock model.
TopoDS_Shape stockSolid(const SetupGeometry& g, std::string* why = nullptr);

// ================================================================ parameters

enum class ParamGroup { Tool, Geometry, Heights, Passes, Linking, MultiAxis };
const char* paramGroupName(ParamGroup g);
enum class ParamType {
  Length, Angle, Feed, Speed, Time,
  Number,                          // a ratio or factor
  Count,                           // a whole number
  Flag,                            // yes or no
  Choice,                          // one of `choices`
  Text,
  Picks,                           // geometry: kept in Operation::picks, not as a value
};
const char* unitOf(ParamType t);   // "mm", "deg", "mm/min", "rpm", "s", ""

// One setting of a strategy, as data: enough to build its row in a dialog, to
// work it out, and to save it.
struct ParamDecl {
  std::string name;                // what formulas and files call it: "stepover"
  std::string label;               // what a person reads: "Stepover"
  ParamGroup  group = ParamGroup::Passes;
  std::string section;             // the heading it sits under in its tab
  ParamType   type = ParamType::Length;
  std::string def;                 // its starting value, a formula: "tool_diameter * 0.4"
  std::string when;                // a condition on other parameters; it applies while this holds. Empty: always
  std::vector<std::string> choices;
  std::string hint;                // what hovering the row says
  double least = -std::numeric_limits<double>::infinity();
  double most  =  std::numeric_limits<double>::infinity();
};
struct StrategyDecl {
  std::string name;                // "2d contour"
  std::string label;
  SetupKind   kind = SetupKind::Milling;
  std::vector<ParamDecl> params;
  const ParamDecl* find(const std::string& param) const;
};

// The settings that recur from one milling dialog to the next, declared once.
// A strategy's declaration is these, by the groups it wants, plus its own.
enum Shared : unsigned {
  SharedTool         = 1u << 0,    // coolant, speeds and feeds, shaft and holder checking
  SharedOrientation  = 1u << 1,    // a tool direction of the operation's own
  SharedHeights      = 1u << 2,    // the five heights
  SharedTolerance    = 1u << 3,
  SharedDirection    = 1u << 4,    // climb, conventional, both ways
  SharedDepths       = 1u << 5,    // several depths, finishing steps, leaning walls, order
  SharedStockToLeave = 1u << 6,
  SharedSmoothing    = 1u << 7,
  SharedFeedSlowing  = 1u << 8,    // slower at corners
  SharedSidePasses   = 1u << 9,    // roughing and finishing passes sideways, a repeat pass
  SharedRetracts     = 1u << 10,   // high feed, retraction, safe distance, staying down, lift
  SharedLeads        = 1u << 11,
  SharedRamp         = 1u << 12,   // ramp kinds, predrilled and entry positions
  SharedContours2D   = 1u << 13,   // stock contours, open-pocket extension, rest by an earlier tool
  SharedBoundary3D   = 1u << 14,   // boundary, containment, contact, slope limits
  SharedRest3D       = 1u << 15,
  SharedModel3D      = 1u << 16,   // model surfaces of the operation's own
  SharedFinish3D     = 1u << 17,   // cusp height, fillets, up and down milling
  SharedMultiAxis    = 1u << 18,
};
std::vector<ParamDecl> sharedParams(unsigned which);
std::vector<ParamDecl> sharedMilling2D();      // what every 2D milling dialog has
std::vector<ParamDecl> sharedMilling3D();      // what every 3D milling dialog has

// ----------------------------------------------------- geometry selections

enum class SelectKind {
  Chain,                           // edges, joined into runs
  FaceContours,                    // faces: their outlines
  Pockets,                         // faces that are pocket floors: each pocket whole
  PocketRecognition,               // pockets found by rule; nothing picked
  Silhouette,                      // bodies: their outline seen down the tool
  SketchProfile,                   // a sketch: every curve in it
  Faces,                           // faces as they are (hole walls, surfaces to machine or avoid)
  Points,                          // corners, and the centres of circles
};
enum class ChainMode {
  AsPicked,                        // the picked edges and no more
  Tangent,                         // each carried on along the edges that leave it smoothly
  Level,                           // each carried on along the edges at its own height, while only one leads on
};
enum class LoopFilter { All, Outer, Inner };
struct PocketRule {
  double minCornerRadius = 0, maxCornerRadius = std::numeric_limits<double>::infinity();
  double minDepth = 0, maxDepth = std::numeric_limits<double>::infinity();
  bool   includeHoles = false;
  double minHoleDiameter = 0;
  bool   open = false;             // open pockets too
};
// One entry in an operation's list of geometry selections.
struct Selection {
  SelectKind kind = SelectKind::Chain;
  std::vector<ElementKey> keys;    // edges, faces or corners, by kind
  std::vector<FeatureId>  bodies;  // Silhouette: these bodies; empty with `setupModel` off means none
  FeatureId  sketch = 0;           // SketchProfile: which sketch
  ChainMode  chain = ChainMode::AsPicked;
  LoopFilter loops = LoopFilter::All;
  bool   reverse = false;          // the contours turned round: the other side is cut
  bool   samePlane = false;        // FaceContours, Pockets: every other face on that plane too
  bool   setupModel = true;        // Silhouette: the setup's model
  double startExtension = 0, endExtension = 0;      // open chains carried on straight
  PocketRule rule;                 // PocketRecognition
  int    reuse = 0;                // the id of an operation whose selection of the same parameter stands in for this one
};

// ================================================================ operations

enum class OperationState { NotGenerated, Valid, OutOfDate, Failed };
const char* operationStateName(OperationState s);

enum class SurfaceAction { Machine, Avoid, Ignore, Fixture };
// A group of surfaces an operation treats in its own way. Later groups win
// where two name one face.
struct SurfaceGroup {
  SurfaceAction action = SurfaceAction::Avoid;
  std::vector<ElementKey> faces;
  std::vector<FeatureId>  bodies;
  double radial = 0, axial = 0;    // Machine: stock to leave, added to the operation's. Avoid, Fixture: clearance
};

struct Operation {
  int id = 0;
  std::string name;
  std::string strategy;            // a StrategyDecl's name
  int tool = 0;                    // a tool's id in the job's library
  std::string preset;              // which of the tool's cutting data; empty: its first
  // What was typed, by parameter name: a number, a formula, a choice, text.
  // A parameter that is not here has its default.
  std::map<std::string, std::string> values;
  std::map<std::string, std::vector<Selection>> picks;
  std::vector<SurfaceGroup> surfaces;
  // Operations whose results this one starts from (rest machining): it goes
  // out of date when one of them does, or is generated afresh.
  std::vector<int> after;
  bool suppressed = false;         // left out of generating, simulating and programs
  bool locked = false;             // protected: changes to the model no longer put it out of date
  bool optional = false;           // the program may let the machinist skip it
  std::string notes;
  // What generating left
  OperationState state = OperationState::NotGenerated;
  std::string message;             // why it failed
  std::uint64_t stamp = 0;         // what it was generated from: see inputStamp
  Toolpath path;
};

// A person's own starting values, which win over a strategy's: strategy name,
// then parameter name, then the formula.
struct Defaults { std::map<std::string, std::map<std::string, std::string>> user; };
std::string writeDefaults(const Defaults& d);
bool readDefaults(const std::string& text, Defaults& out, std::string* why = nullptr);

// An operation's parameters worked out.
struct Values {
  std::map<std::string, double>      numbers;     // flags as 1 and 0
  std::map<std::string, std::string> texts;       // choices and text
  std::set<std::string>              off;         // parameters whose `when` does not hold
  double number(const std::string& name, double otherwise = 0) const;
  bool   flag(const std::string& name) const;
  std::string text(const std::string& name) const;
  bool   applies(const std::string& name) const { return !off.count(name); }
};
// Every parameter of the strategy as a value: what was typed, else the
// person's default, else the strategy's -- each a formula on the tool's
// figures and on the other parameters, worked out in the order they depend on
// one another. Refuses an unknown name, parameters that refer to one another
// in a ring, a choice that is not among the choices, a value outside its
// limits; the reason names the parameter by its label.
bool resolveParams(const StrategyDecl& d, const Operation& op, const Tool& tool, const Defaults* defaults,
                   Values& out, std::string* why = nullptr);

// The shared parameters, read into the settings the functions above take.
Heights      heightsFrom(const Values& v);
FeedRates    feedsFrom(const Values& v);
DepthSettings depthsFrom(const Values& v);
LinkSettings linkFrom(const Values& v, const HeightValues& h);
FeedOptimisation feedSlowingFrom(const Values& v);
CutDirection directionFrom(const Values& v);
// The operation's own tool direction (the SharedOrientation parameters and
// their picks), or the setup's when it has none.
bool operationFrame(const Values& v, const Operation& op, const Model& m, const SetupGeometry& g, gp_Ax3& out, std::string* why = nullptr);

// ------------------------------------------------- the tree under a setup

enum class ManualKind {
  Comment, Stop, OptionalStop, Dwell, ToolBreakControl, MeasureTool, StartChipTransport, StopChipTransport,
  OpenDoor, CloseDoor, Calibrate, Verify, Clean, Action, PrintMessage, DisplayMessage, Alarm, Alert,
  PassThrough, ForceToolChange, CallProgram,
};
const char* manualKindName(ManualKind k);
// A step that is not a toolpath: an instruction for whoever writes the program.
struct ManualNc {
  ManualKind kind = ManualKind::Comment;
  std::string text;
  double value = 0;                // Dwell: seconds
};

enum class PatternKind { Linear, Circular, Mirror, Duplicate };
enum class RepeatOrder { ByCopy, ByOperation, ByTool };
// Operations repeated without being worked out again.
struct Pattern {
  PatternKind kind = PatternKind::Linear;
  AxisRef direction1, direction2;  // Linear
  double  spacing1 = 0, spacing2 = 0;
  int     count1 = 1, count2 = 1;
  AxisRef axis;                    // Circular: the axis of a round face or a circular edge; Mirror: the normal of a flat face
  PointRef through;                // Circular and Mirror with a typed or model axis: a point the axis or plane passes through
  double  angle = 360;
  bool    equalSpacing = true;     // `angle` is the whole spread; off: the step
  int     count = 1;
  PointRef source;                 // Duplicate: from this point ...
  std::vector<PointRef> targets;   // ... to each of these
  RepeatOrder order = RepeatOrder::ByCopy;
  int     workOffset = 0;          // 0: the setup's; otherwise this for every toolpath in the pattern
};
// The placements of a pattern in setup coordinates; the first is the original.
bool patternPlacements(const Pattern& p, const Model& m, const SetupGeometry& g, std::vector<gp_Trsf>& out, std::string* why = nullptr);

struct Node {
  enum class Kind { Operation, Folder, Pattern, Manual };
  Kind kind = Kind::Operation;
  int  id = 0;
  std::string name;                // folders and patterns; an operation's name is its own
  Operation op;
  Pattern   pattern;
  ManualNc  manual;
  std::vector<Node> children;      // folders and patterns
};

struct Setup {
  int id = 0;
  std::string name;
  SetupKind kind = SetupKind::Milling;
  int  machine = 0;                // a machine's id in the job; 0: none
  bool subSpindle = false;
  WorkFrame frame;
  std::vector<FeatureId> bodies;   // the model: these bodies; empty: all of them but the fixtures and the stock body
  std::vector<FeatureId> fixtures;
  Stock stock;
  // What the program is told
  std::string program;             // its name or number
  std::string comment;
  int  workOffset = 0;             // 1 the control's first work offset
  int  instances = 1;              // the whole setup repeated for this many workpieces,
  int  offsetStep = 1;             // each on a work offset this much further on,
  RepeatOrder instanceOrder = RepeatOrder::ByCopy;
  // Turning
  int    safeZFrom = 0;            // 0 the origin, 1 stock front, 2 stock back
  double safeZOffset = 0;
  bool   spunProfile = false;
  double spunTolerance = 0.01, spunSmoothing = 0;
  int    chuckFrom = 0;            // 0 stock front, 1 model face, 2 model back
  double chuckOffset = 0;
  std::vector<Node> items;         // top to bottom: the order of the program
};

// ================================================================== machines

struct MachineItem {
  enum class Kind { Static, LinearAxis, RotaryAxis, Head, Turret, Table, MainSpindle, SubSpindle };
  Kind kind = Kind::Static;
  std::string name;
  int  parent = -1;                // the item this one rides on: its place in Machine::items; -1 the floor
  // Axes
  char   coordinate = 'X';         // X Y Z, or A B C
  double dx = 1, dy = 0, dz = 0;   // the way it moves, or the line it turns about
  double ox = 0, oy = 0, oz = 0;   // rotary: a point on that line
  double home = 0, least = 0, most = 0;
  bool   limited = true;           // off: a rotary axis that turns for ever
  double rapidFeed = 0, maxFeed = 0;
  int    preference = 0;           // rotary: 0 no preferred way round, 1 positive, -1 negative
  bool   tcp = false;              // tool centre point control
  double resolution = 0;           // 0: moves smoothly; otherwise in steps of this
  // Head, turret, spindles
  bool   spindle = true;           // Head: a turning cutter (off: a fixed turning tool). Turret: live tooling
  double minSpeed = 0, maxSpeed = 0;
  double maxToolLength = 0, maxToolDiameter = 0;
  int    stations = 0;             // Turret
  double power = 0, peakTorque = 0, torqueSpeed = 0;      // spindles
  bool   reverseZ = false;         // a sub spindle facing the main one
};
struct Machine {
  int id = 0;
  std::string name, vendor, model, description;
  bool milling = true, turning = false, cutting = false, additive = false;
  bool toolChanger = true;
  int  toolCount = 0;
  double toolChangeTime = 0;       // seconds
  std::vector<MachineItem> items;  // the kinematics, each item on its parent
  std::string post;                // the post processor it uses, by name or file
  std::string modelFile;
  // Four axes and more
  bool   retractAndReconfigure = false;
  int    feedMethod = 0;           // 0 as programmed, 1 inverse time, 2 degrees a minute
  double feedTolerance = 0;
};
// What is wrong with a machine's kinematics, in a few words, or nothing: it
// must hold a head or a turret and a table or a spindle, every item's parent
// must exist and come before it, and no coordinate may be used twice.
std::string machineProblem(const Machine& m);
// The axes between the floor and the tool (the head or turret), nearest the
// floor first; and between the floor and the work (the table or spindle).
std::vector<int> toolChain(const Machine& m);
std::vector<int> workChain(const Machine& m);
// Where the tool stands as the work sees it, for a value of every axis by its
// coordinate letter (an axis not named is at home).
gp_Trsf toolPlacement(const Machine& m, const std::map<char, double>& at);
// The first axis that value puts beyond its travel, by its coordinate; 0 when
// all are within.
char   beyondTravel(const Machine& m, const std::map<char, double>& at);
// The slowest rapid of its linear axes: what a diagonal rapid travels at. 0
// when none says.
double rapidOf(const Machine& m);
std::string writeMachine(const Machine& m);
bool readMachine(const std::string& text, Machine& out, std::string* why = nullptr);

// =================================================================== the job

// What is to be made into one program file. Data only: which operations, in
// what order, with what settings. Writing the file is the post's work.
struct NcProgram {
  int id = 0;
  std::string name;                // its name or number
  std::string fileName, comment, folder, extension;
  std::string post;                // by name or file
  bool useMachinePost = true;      // take the post from the setup's machine
  std::string cascadePost;         // a second post run after the first
  int  unit = 0;                   // 0 the design's, 1 millimetres, 2 inches
  bool reorderByTool = false;      // across its setups, every operation of one tool before the next tool
  bool openInEditor = false;
  std::vector<int> operations;     // ids of the operations and manual steps ticked
  std::set<int>    firstOnly;      // ids of pattern folders of which only the original is written
  std::map<std::string, std::string> properties;      // the post's own switches
};
// One thing a program does, in the order it does it.
struct ProgramStep {
  int  setup = 0;                  // ids
  int  node = 0;                   // the operation or manual step
  bool manual = false;
  int  tool = 0;
  bool toolChange = false;         // the tool differs from the step before
  int  workOffset = 0;
  int  instance = 0;               // which repeat of the setup
  int  copy = 0;                   // which copy of a pattern: 0 the original
  gp_Trsf placement;               // where that copy is, in setup coordinates
};

struct Job {
  ToolLibrary tools;               // the design's own library: tools are copied into it to be used
  std::vector<Machine> machines;
  std::vector<Setup>   setups;     // in order
  std::vector<NcProgram> programs;
  int nextId = 1;                  // setups, nodes, machines and programs share one run of ids
};
int newId(Job& j);
Setup&     addSetup(Job& j, SetupKind kind, const std::string& name);
// New nodes go at the end of `into` (a folder or pattern of the setup), or at
// the end of the setup. Each returns the id of what it made, 0 when `into`
// is not a folder of that setup.
int addOperation(Job& j, Setup& s, const std::string& strategy, int tool, int into = 0);
int addFolder(Job& j, Setup& s, const std::string& name, int into = 0);
int addPattern(Job& j, Setup& s, const std::string& name, const Pattern& p, int into = 0);
int addManual(Job& j, Setup& s, const ManualNc& m, int into = 0);
// A node moved to stand before `before` (0: at the end) in `into` (0: the
// setup itself). False when it would be put inside itself.
bool moveNode(Setup& s, int node, int into, int before);
bool removeNode(Setup& s, int node);
int  duplicateOperation(Job& j, int operation);           // beside the original; 0 when there is none
Node*            findNode(Setup& s, int id);
const Node*      findNode(const Setup& s, int id);
Operation*       findOperation(Job& j, int id);
const Operation* findOperation(const Job& j, int id);
Setup*           setupOf(Job& j, int node);
const Setup*     setupOf(const Job& j, int node);
// The operations of a setup top to bottom, folders opened.
std::vector<const Operation*> operationsOf(const Setup& s);
// The worst state among a node and what is under it: failed, then out of
// date, then not generated, then valid. Suppressed operations do not count.
OperationState worstState(const Node& n);

// Operations kept for reuse: their settings as formulas, no geometry.
struct Template {
  std::string name, description;
  std::vector<Operation> operations;
};
Template makeTemplate(const Job& j, const std::vector<int>& operations, const std::string& name, const std::string& description);
// A template's operations added to a setup (into a folder, or 0). Each asks
// for the tool numbered as the one it was stored with, when the job has
// exactly one such; otherwise it is left without a tool. Returns the new ids.
std::vector<int> useTemplate(Job& j, Setup& s, const Template& t, int into = 0);
std::string writeTemplate(const Template& t);
bool readTemplate(const std::string& text, Template& out, std::string* why = nullptr);

// The steps of a program: its ticked operations and manual steps in the order
// of the tree, suppressed ones left out, patterns and repeated setups opened
// into their copies in the order each asks for, and with reorderByTool the
// whole gathered tool by tool. `m` is needed only when a pattern takes its
// directions from the model.
bool programSteps(const Job& j, const NcProgram& p, const Model& m, std::vector<ProgramStep>& out, std::string* why = nullptr);

// An operation's selections for one parameter, with each that reuses another
// operation's replaced by what that one holds -- followed as far as it leads;
// one that leads back to itself, or to an operation that is gone, gives
// nothing.
std::vector<Selection> selectionsOf(const Job& j, const Operation& op, const std::string& param);

// A setup of a job worked out against the model: resolveSetup, with the
// setups before it worked out first when its stock comes from them.
bool setupGeometry(const Job& j, const Setup& s, const Model& m, SetupGeometry& out, std::string* why = nullptr);

std::string writeJob(const Job& j, bool withToolpaths = true);
bool readJob(const std::string& text, Job& out, std::string* why = nullptr);

// ================================================================ generating

// Everything a strategy is given.
struct GenerateInput {
  const Job*           job = nullptr;
  const Setup*         setup = nullptr;
  const Operation*     operation = nullptr;
  const Tool*          tool = nullptr;
  const Model*         model = nullptr;
  const SetupGeometry* geometry = nullptr;
  const Values*        values = nullptr;
  std::function<bool(double)> progress;      // call with 0..1; false back means stop
};
// A strategy: its declaration and the function that turns an operation into a
// toolpath (false and a reason when it cannot).
using StrategyFn = std::function<bool(const GenerateInput&, Toolpath&, std::string&)>;
void registerStrategy(const StrategyDecl& d, StrategyFn fn);
const StrategyDecl* strategyNamed(const std::string& name);
std::vector<std::string> strategyNames();

// A number that changes when the model does.
std::uint64_t modelStamp(const Model& m);
// A number that changes when anything an operation's toolpath depends on
// does: its own settings and picks, its tool, its setup, the model.
std::uint64_t inputStamp(const Job& j, const Setup& s, const Operation& op, std::uint64_t model);
// Works one operation out: resolves its setup and its parameters, runs its
// strategy, keeps the toolpath, and leaves the state Valid or Failed with a
// reason. A suppressed operation is cleared and left NotGenerated.
bool generate(Job& j, int operation, const Model& m, const Defaults* defaults = nullptr, std::string* why = nullptr,
              const std::function<bool(double)>& progress = {});
// Marks OutOfDate every valid operation whose inputs have changed since it
// was generated; locked ones stay as they are. Returns how many it marked.
int markOutOfDate(Job& j, const Model& m);

// ====================================================== geometry of the model
//
// From picks to what a strategy machines. All results are in setup
// coordinates. A straight edge is a line; a circle or arc square to the tool
// axis is an arc; anything else is points along it no further than
// `tolerance` from the curve.

// Edges joined into ordered runs. A run starts with the first of its edges to
// be picked and goes the way that edge is drawn. Refuses edges that meet
// three at a point: which way to go there is not for this to choose.
bool chainEdges(const Model& m, const SetupGeometry& g, const std::vector<ElementKey>& edges, ChainMode mode,
                double tolerance, std::vector<Contour>& out, std::string* why = nullptr);
// The outlines of faces: the outer loop counter-clockwise and the inner ones
// clockwise as the face is seen from outside the part (for a face that looks
// up the tool axis, as seen from +Z).
bool faceContours(const Model& m, const SetupGeometry& g, const std::vector<ElementKey>& faces, LoopFilter loops,
                  bool samePlane, double tolerance, std::vector<Contour>& out, std::string* why = nullptr);
// The edges of any shape (a sketch's profile, a wire) joined into contours,
// closed ones counter-clockwise seen from +Z, the outermost first. Inner: a
// closed contour that lies inside another.
bool shapeContours(const TopoDS_Shape& edges, const SetupGeometry& g, LoopFilter loops, double tolerance,
                   std::vector<Contour>& out, std::string* why = nullptr);

struct Pocket {
  Contour outline;                 // the floor's edge, counter-clockwise, at the floor's height
  std::vector<Contour> islands;    // what stands up out of the floor, clockwise
  std::vector<int> openSpans;      // spans of the outline with no wall: where the pocket is open
  double floor = 0, top = 0;       // heights; top is the highest its walls reach
  bool   closed = true;            // walls all the way round
  bool   through = false;          // a round hole with no floor (found only when holes are asked for)
  double minCornerRadius = 0;      // the tightest inside corner of the outline; 0 for a sharp one
  ElementKey floorFace;            // the face that is its floor; valid when `named`
  bool   named = false;
};
// Every pocket a rule admits: a flat floor square to the tool with walls
// rising from its edge, ordered by where they are.
bool findPockets(const Model& m, const SetupGeometry& g, const PocketRule& rule, double tolerance,
                 std::vector<Pocket>& out, std::string* why = nullptr);
// The pockets whose floors these faces are; with `sameLevel`, every other
// pocket with its floor at one of those heights as well.
bool pocketsAt(const Model& m, const SetupGeometry& g, const std::vector<ElementKey>& floors, bool sameLevel,
               double tolerance, std::vector<Pocket>& out, std::string* why = nullptr);

// The shadow of bodies seen down the tool axis, as closed contours: outer
// outlines counter-clockwise, the outlines of holes through the shadow
// clockwise. Worked out from the bodies' triangles, so it is right to
// `tolerance` and takes mesh bodies as they are; straight runs and arcs are
// read back out of it. The contours lie at the height of the bodies' lowest
// point. `bodies` empty: the setup's model.
bool silhouette(const Model& m, const SetupGeometry& g, const std::vector<FeatureId>& bodies, LoopFilter loops,
                double tolerance, std::vector<Contour>& out, std::string* why = nullptr);

struct HoleSegment {
  bool   cone = false;
  double topDiameter = 0, bottomDiameter = 0;
  double from = 0, to = 0;         // depths below the hole's top, along its axis
  ElementKey face;                 // its wall; valid when `named`
  bool   named = false;
};
struct Hole {
  gp_Pnt top;                      // on the axis, where the hole opens
  gp_Dir axis = gp_Dir(0, 0, -1);  // pointing INTO the hole
  double diameter = 0;             // of its narrowest straight part
  double depth = 0;                // top to the far end (to the point, when it ends in one)
  bool   through = false;
  std::vector<HoleSegment> segments;       // top to bottom
  double counterboreDiameter = 0, counterboreDepth = 0;   // a wider straight part at the top
  double countersinkDiameter = 0, countersinkAngle = 0;   // a cone at the top (its whole angle)
  double tipAngle = 0;             // a blind hole ending in a point: the point's whole angle
  bool   threaded = false;
  double threadPitch = 0, threadDiameter = 0;
  bool   rightHand = true;
};
// A thread the design records on a hole's wall (its Thread and Hole features
// know; the shape alone does not).
struct ThreadNote {
  ElementKey face;
  double pitch = 0, diameter = 0;
  bool   rightHand = true;
};
// Every round hole of the setup's model: walls that go the whole way round an
// axis, straight and conical parts on one axis counted as one hole. The axis
// of a through hole points away from whichever end stands higher up the tool
// axis. Ordered by where they are.
bool findHoles(const Model& m, const SetupGeometry& g, double tolerance, std::vector<Hole>& out,
               std::string* why = nullptr, const std::vector<ThreadNote>& threads = {});
struct HoleGroup { double diameter = 0; std::vector<int> holes; };     // places in the list given
// Holes of one diameter together, the groups from the narrowest up. With
// sameDepth and sameTop a group is also of one depth, and one top height.
std::vector<HoleGroup> groupHoles(const std::vector<Hole>& holes, double within = 1e-4, bool sameDepth = false, bool sameTop = false);
enum class HoleOrder { AsGiven, Shortest, InsideOut, ByX, ByY };
std::vector<int> orderHoles(const std::vector<Hole>& holes, const std::vector<int>& which, HoleOrder order, bool reverse = false);
// Those of `which` whose tops lie within a region.
std::vector<int> holesWithin(const std::vector<Hole>& holes, const std::vector<int>& which, const Region& r);

// One selection as contours, whatever its kind: chains, face outlines,
// pocket outlines (islands after their pocket), silhouettes, a sketch's
// profile (`sketch`: that sketch's curves as a shape, which the caller has
// and this has not). Extensions and `reverse` applied.
bool selectionContours(const Selection& s, const Model& m, const SetupGeometry& g, double tolerance,
                       std::vector<Contour>& out, std::string* why = nullptr, const TopoDS_Shape& sketch = TopoDS_Shape());
// The points of Points selections, in the order picked: a corner as it is, a
// circle or arc as its centre, a straight edge as its middle.
bool pickedPoints(const std::vector<Selection>& s, const Model& m, const SetupGeometry& g, std::vector<gp_Pnt>& out,
                  std::string* why = nullptr);
// The highest and lowest points of picked corners, edges and faces, in setup
// coordinates: what a height "from selection" stands on.
bool selectionHeights(const std::vector<ElementKey>& picks, const Model& m, const SetupGeometry& g,
                      double& lowest, double& highest, std::string* why = nullptr);
// What heights stand on for an operation: the model's and the stock's top
// and bottom, and what was picked for each height that is "from selection"
// (the picks of the parameters clearancePick, retractPick, feedPick, topPick,
// bottomPick).
bool heightGround(const Operation& op, const Model& m, const SetupGeometry& g, HeightGround& out, std::string* why = nullptr);

enum class BoundaryKind { Stock, BoundingBox, Silhouette, Selection };
// Where a toolpath is confined in plan: the stock's outline, the box of the
// model, its shadow, or picked contours.
bool boundaryRegion(BoundaryKind kind, const Model& m, const SetupGeometry& g, const std::vector<Contour>& selection,
                    double tolerance, Region& out, std::string* why = nullptr);

// The model as triangles, in setup coordinates, corners shared between
// neighbours.
struct MeshFace {
  ElementKey key;                  // the face of the model; valid when `named`
  bool       named = false;
  FeatureId  body = 0;
  bool       fixture = false;
};
struct Mesh {
  std::vector<gp_XYZ>             points;
  std::vector<std::array<int, 3>> triangles;       // counter-clockwise seen from outside
  std::vector<int>                face;            // for each triangle, its place in `faces`
  std::vector<MeshFace>           faces;
  bool empty() const { return triangles.empty(); }
};
bool modelMesh(const Model& m, const SetupGeometry& g, double tolerance, Mesh& out, std::string* why = nullptr,
               bool withFixtures = false);
// Any shape given in model coordinates, the same way (faces unnamed).
bool shapeMesh(const TopoDS_Shape& s, const SetupGeometry& g, double tolerance, Mesh& out, std::string* why = nullptr);

// How each face of a mesh is to be treated by one operation.
struct SurfaceMark {
  SurfaceAction action = SurfaceAction::Machine;
  double radial = 0, axial = 0;    // Machine: stock to leave in all. Avoid, Fixture: clearance in all
};
// One mark for each of mesh.faces: the operation's stock to leave everywhere,
// fixtures at the fixture clearance, then each group in turn over the faces
// and bodies it names.
std::vector<SurfaceMark> markSurfaces(const Mesh& mesh, const Model& m, const std::vector<SurfaceGroup>& groups,
                                      double radialStock, double axialStock, double fixtureClearance = 0);

// ========================================================== in-process stock

// The stock as it stands: over a grid in X and Y, how high the material
// reaches and how low. A cell with top below bottom holds nothing. It takes
// cuts from above and from below (the part turned over), not undercuts: a
// slot or lollipop cutter's overhang is not recorded.
struct StockModel {
  double x0 = 0, y0 = 0, cell = 1;         // the corner of cell (0, 0), and the size of a cell
  int    nx = 0, ny = 0;
  std::vector<double> top, bottom;         // nx * ny, row by row along X
  bool   empty() const { return nx == 0 || ny == 0; }
  int    index(int ix, int iy) const { return iy * nx + ix; }
  bool   holds(int ix, int iy) const { return top[std::size_t(index(ix, iy))] > bottom[std::size_t(index(ix, iy))]; }
};
// The top and bottom of a closed mesh over a grid: the stock to start from,
// or -- of the model's mesh -- what the stock is to be cut down to.
StockModel stockFromMesh(const Mesh& mesh, double cell);
double stockVolume(const StockModel& s);
struct CutResult {
  double volume = 0;               // material removed
  int    skipped = 0;              // moves whose tool axis is not along the grid's Z, left out
  int    rapidsInStock = 0;        // rapid moves that passed through material
};
// A toolpath run through the stock. `place` takes the toolpath's coordinates
// to the grid's (another setup's toolpath: place = this setup's toSetup x
// that setup's toSetup inverted); null when they are the same.
CutResult cutStock(StockModel& s, const Toolpath& p, const ToolOutline& tool, const gp_Trsf* place = nullptr);
// How low a tool's tip can come over a point before it touches what the
// model holds: for rest machining, and for dropping a cutter onto the model's
// own grid. -infinity over nothing.
double dropTool(const StockModel& s, const ToolOutline& tool, double x, double y);
// The highest the material stands within `radius` of the straight line from
// a to b. -infinity over nothing.
double highestAlong(const StockModel& s, const gp_Pnt& a, const gp_Pnt& b, double radius);
// What is left above the finished part, cell by cell: stock top less model
// top, never below 0. Both must be on one grid.
std::vector<double> remaining(const StockModel& stock, const StockModel& model);
// The stock's upper and lower skins and its sides as triangles, to be drawn.
Mesh stockMesh(const StockModel& s);

// ============================================================ time and sheet

struct TimeSettings {
  double feedScale = 1;            // every feed multiplied by this
  double rapidFeed = 5000;
  double toolChangeTime = 0;       // seconds each
};
struct MachiningTime {
  double feedTime = 0, rapidTime = 0, dwellTime = 0, toolChangeTime = 0;
  double feedDistance = 0, rapidDistance = 0;
  int    toolChanges = 0;
  double total() const { return feedTime + rapidTime + dwellTime + toolChangeTime; }
};
// The feeds an operation runs at, from its parameters: the person's own
// values where typed, the tool's preset otherwise. False when the operation's
// strategy or tool is unknown.
bool operationFeeds(const Job& j, const Operation& op, const Defaults* defaults, FeedRates& out, std::string* why = nullptr);
// Time and distance of operations in the order given; a tool change is
// counted wherever the tool differs from the one before (and for the first).
MachiningTime machiningTime(const Job& j, const std::vector<int>& operations, const TimeSettings& t, const Defaults* defaults = nullptr);
// The operations of a setup (opened, suppressed left out), or of a program.
std::vector<int> operationIds(const Setup& s);

// What a setup sheet lists.
struct SheetOperation {
  int id = 0;
  std::string name, strategy, notes, toolName, coolant;
  int    toolNumber = 0;
  double spindleSpeed = 0, feedCutting = 0;
  double feedDistance = 0, rapidDistance = 0, time = 0;
  double lowestZ = 0, highestZ = 0;
  double radialStock = 0, axialStock = 0;
  OperationState state = OperationState::NotGenerated;
};
struct SheetTool {
  int id = 0, number = 0;
  std::string name, type, holder, comment;
  double diameter = 0, cornerRadius = 0, fluteLength = 0, lengthBelowHolder = 0;
  int    flutes = 0, operations = 0;
  double feedDistance = 0, time = 0, lowestZ = 0;
};
struct SetupSheet {
  std::string setup, program, comment;
  int    workOffset = 0;
  gp_Ax3 frame;                    // the work coordinate system, in model coordinates
  double stockSize[3] = {0, 0, 0}, partSize[3] = {0, 0, 0};       // along the setup's X, Y, Z
  gp_Pnt stockLo, stockHi, partLo, partHi;                        // setup coordinates
  std::vector<SheetOperation> operations;
  std::vector<SheetTool>      tools;       // in the order first used
  MachiningTime time;
  double lowestZ = 0;              // the furthest the tool travels down
};
SetupSheet setupSheet(const Job& j, const Setup& s, const SetupGeometry& g, const TimeSettings& t, const Defaults* defaults = nullptr);

}  // namespace fc::cam
