// The sketch: geometry, constraints, and a bridge onto planegcs.
//
// planegcs is adopted as the NUMERICAL layer only. Its diagnosis layer is
// deliberately not used: `int diagnose(Algorithm alg = DogLeg)` makes the
// answer to "is this sketch well-constrained?" depend on which line search
// ran, which is why FreeCAD #5861 ("LM reports Sketch to be fully
// constrained which it isn't") has been open since 2019 and closed as not
// planned. Diagnosis is rebuilt above, structurally.
//
// THREE DECISIONS HERE ARE IRREVERSIBLE once files exist, so they are made
// at commit one even though nothing consumes them yet:
//
//  1. BRANCH / ALIGNMENT FLAGS. Every constraint that admits more than one
//     solution branch carries `alignment`, and every signed dimension
//     carries `halfSpace`. They are captured from the geometry AS DRAWN and
//     are NEVER mutated by the solver. This is what D-Cubed ships and what
//     every open solver lacks; it is why commercial sketches do not flip and
//     FreeCAD's do. Adding the field later means migrating every file anyone
//     has made.
//
//  2. STABLE IDS AND NAMES AT BIRTH. Every entity and constraint gets an id
//     that is never reused and a display name assigned immediately --
//     `Line3`, `d1`. FreeCAD's Constraint::Name is optional and empty by
//     default, which is why almost nobody uses its expression engine even
//     though it is more capable than Fusion's: there is nothing for `d12` to
//     refer to.
//
//  3. TRANSACTIONS. Snapshot the flat parameter vector, apply, solve,
//     commit or restore. A failed solve is a no-op, so "the sketch is
//     unchanged" is a true statement rather than a hope.

#pragma once

#include <cstdint>
#include <deque>
#include <map>
#include <set>
#include <optional>
#include <string>
#include <vector>

namespace fc::sketch {

using EntityId     = std::uint64_t;
using ConstraintId = std::uint64_t;

// APPEND ONLY -- the serialiser writes these by ordinal.
//
// Ellipse comes straight from planegcs, which already models it as a centre, a
// focus and a minor radius. Writing a conic solver by hand when the one we
// already link against has one would be work done twice and worse.
enum class GeomType : std::uint8_t { Point, Line, Circle, Arc, Ellipse, BSpline,
                                     // A line of text, anchored at the start of its
                                     // baseline. The anchor is a solver point, so the
                                     // text can be dimensioned and constrained; the
                                     // letters are its outline, rendered from a font.
                                     Text };

enum class ConstraintType : std::uint8_t {
  Coincident, PointOnObject,
  Horizontal, Vertical, Parallel, Perpendicular, Tangent, Equal,
  Distance, DistanceX, DistanceY, Radius, Diameter, Angle,
  // Pin a point to an absolute coordinate. Fusion calls this Fix; it is what
  // anchors a sketch to its origin so dimensions control shape rather than
  // sliding the whole profile around.
  CoordinateX, CoordinateY,
  // APPEND ONLY below this line. The serialiser maps these to names by
  // ordinal, so inserting a value renames every constraint in every saved
  // file. Symmetric takes two points plus a line or a third point; Midpoint
  // puts one line's midpoint on another line.
  Symmetric, Midpoint,
  // Curvature continuity (G2, Fusion's Curvature and Smooth) between the end
  // of a fit point spline and the curve it meets there: the spline leaves
  // the meeting point in the other curve's direction and with its curvature.
  // (Tangent between a spline end and a curve is the same without the
  // curvature.) Not an equation for the solver: the spline's end is set from
  // the other curve after each solve -- the spline follows, the other curve
  // is not pulled.
  Curvature,
  // Curves that are an offset of others, all by the one value: what the
  // Offset tool leaves behind, so the copy keeps its distance when the
  // original moves and the distance is one number to change. The operands
  // are PAIRS -- source, copy, source, copy... -- lines with lines, circles
  // and arcs with circles and arcs. A line is held parallel to its source and
  // `value` away from it; a circle or arc is held concentric with its source
  // and `value` larger or smaller. The operand part of each COPY is a set of
  // flags (see kOffset*); the side and the direction among them are read from
  // the geometry as drawn, once, like every other branch.
  Offset,
};

// The flags in the operand part of each copy in an Offset constraint.
inline constexpr int kOffsetInward   = 1;   // line: right of its source; circle/arc: the smaller one
inline constexpr int kOffsetStart    = 2;   // the copy's start stays level with its source's
inline constexpr int kOffsetEnd      = 4;   // ... and its end
inline constexpr int kOffsetReversed = 8;   // a line that runs the other way to its source
// They are kept below -16, so that to everything that asks "which point of
// this curve?" the operand reads as it should: the whole curve, no point.
int offsetFlags(int part);
int offsetPart(int flags);

// Which of the two solution branches the user drew. Never changed by solving.
enum class Alignment : std::uint8_t { Unset, Aligned, AntiAligned };

enum class SolveStatus : std::uint8_t { Ok, Failed, Redundant, Conflicting };

struct Entity {
  EntityId    id = 0;
  GeomType    type = GeomType::Point;
  std::string name;                // "Line3", assigned at birth
  bool        construction = false;
  bool        centerline = false;     // drawn dash-dot; construction for profiles
  // Flat parameter slots owned by the sketch: point x,y / line x1,y1,x2,y2 /
  // circle cx,cy,r / arc cx,cy,r,a0,a1.
  std::vector<int> params;
  // Text only.
  std::string text;
  std::string font = "DejaVu Sans";
  double      textHeight = 10;     // cap height in sketch units
  double      textAngle = 0;       // radians, about the anchor
  bool        bold = false, italic = false;
  int         textAlign = 0;       // 0 left, 1 centre, 2 right of the anchor
  EntityId    textPath = 0;        // a curve the baseline follows, or 0 for straight
  bool        textFlip = false;    // on a path: the other side, the other way
  // A text in a box: the four lines of its frame, in order round it -- the
  // edge the letters stand on, a side, the edge opposite, the other side.
  // Empty for a text placed by its anchor alone. The frame is ordinary
  // (construction) geometry, so it is dimensioned and constrained like any
  // other, and the text goes where it goes: textAlign is then left, centre
  // or right ACROSS the box, textVAlign bottom, middle or top UP it, and the
  // letters run along the first edge whichever way it is turned.
  std::vector<EntityId> textBox;
  int         textVAlign = 1;      // 0 bottom, 1 middle, 2 top of the box
  // Spline only: the degree asked for (0: cubic), never more than the poles
  // allow, and whether the curve closes on itself (periodic).
  int         splineDeg = 0;
  bool        periodic = false;
  // A fit point spline: `params` are the points the curve passes through, and
  // its poles are derived. Per fit point, a handle (tx, ty) fixing the
  // tangent there, or (0, 0) for a free one.
  bool        fit = false;
  std::vector<std::pair<double,double>> fitTangents;
  // Per fit point, the curvature the spline is held to there (signed: turning
  // left along the spline is positive), NaN where it is free. Only ever set
  // at an end, by a Curvature constraint, and worked out afresh at each solve.
  std::vector<double> fitCurvature;
  // Projected from the model: the source edge's key (as text). Such an
  // entity is fixed for the solver and the document moves it, on every
  // recompute, to where its edge now projects.
  std::string projected;
};

struct Constraint {
  ConstraintId   id = 0;
  ConstraintType type = ConstraintType::Coincident;
  std::string    name;             // "d1" for dimensions; empty otherwise
  std::vector<EntityId> operands;
  // For a point operand of a line/arc: which end (0 = start, 1 = end,
  // 2 = centre). Parallel to `operands`.
  std::vector<int> operandPart;
  double         value = 0;
  bool           driving = true;   // false == reference/driven
  Alignment      alignment = Alignment::Unset;   // (1) irreversible
  int            halfSpace = 0;                  // (1) irreversible
  std::string    expression;
  // Where the user put a dimension's text, in sketch coordinates. A dimension
  // whose label lands wherever a formula says is one you cannot move out of
  // the way of the geometry it is sitting on.
  double         labelU = 0, labelV = 0;
  bool           hasLabel = false;
  bool isDimension() const;
};

struct Diagnosis {
  // Non-empty when an expression could not be evaluated -- an unknown name,
  // a parse error, or a cycle. Named separately from solver status because
  // it is a document error, not a geometric one.
  std::string expressionError;
  int         dof = 0;             // == structuralDof; see Diagnosis.hpp
  SolveStatus status = SolveStatus::Ok;
  std::vector<ConstraintId> conflicting;
  // The dependent constraints, flattened out of dependencyGroups. Never one
  // blamed member: dependency is a property of a set.
  std::vector<ConstraintId> redundant;
  bool fullyConstrained() const { return dof == 0 && status == SolveStatus::Ok; }

  // --- structural layer (src/sketch/Diagnosis.{hpp,cpp}) ------------------
  // Counted off the bipartite incidence graph, so it is the same integer at
  // every scale by construction. This is the authority.
  int structuralDof = 0;
  // planegcs' own answer, kept beside ours as a cross-check rather than as a
  // verdict. It comes from a nonlinear solve against an ABSOLUTE pivot
  // threshold, so it moves when the units do (FreeCAD #8509) and when the
  // line search does (#5861).
  int numericalDof = 0;
  // Rank-based DOF at a generic point of the same solution set. Structure
  // cannot see that horizontal + vertical already implies a 90-degree angle;
  // this can, and the gap between the two is that kind of dependency.
  int genericDof = 0;
  std::vector<ConstraintId> numericalRedundant;   // planegcs' list, for the diff
  // Constraints sitting in a structurally over-determined Dulmage-Mendelsohn
  // block. Coarse by construction -- the block is the honest unit.
  std::vector<ConstraintId> overDetermined;
  // Each entry is a set of constraints that are jointly dependent and
  // minimal: drop any one member and the rest become independent.
  std::vector<std::vector<ConstraintId>> dependencyGroups;
  // The sketch is fine, but the geometry currently sits somewhere special --
  // two lines that happen to be parallel right now, a line of zero length --
  // so the Jacobian is rank-deficient HERE and nowhere else. FreeCAD reports
  // these as redundant constraints, which is wrong; this says so separately.
  bool positionallyDegenerate = false;

  // The entities that can still move: any of whose parameters sits in the
  // under-determined block. Fusion colours a fully constrained curve BLACK and
  // an under-constrained one BLUE, so the canvas IS the DOF readout -- you can
  // see which curve is still loose without reading a number. That only works
  // if the verdict is per-entity, which is what this is.
  std::vector<EntityId> underConstrained;
  bool entityFullyConstrained(EntityId id) const {
    for (EntityId u : underConstrained) if (u == id) return false;
    return true;
  }
};

// The one expression evaluator. Lengths in millimetres, angles in degrees;
// + - * / ^, parentheses, the usual functions, and units after a number
// ("2 in", "45 deg"). `vars` supplies every name the text may use.
// The design's length unit in mm per unit (1 for mm, 25.4 for inches). A
// bare number given for a length is in this unit; everything is stored in mm.
void   setLengthUnit(double mmPerUnit);
double lengthUnit();
// `wantLength`: the result is a length, so a bare number is in design units.
// `angles`: names whose values are angles (degrees), not lengths.
bool evalExpression(const std::string& expr, const std::map<std::string, double>& vars,
                    double& out, std::string* error = nullptr, bool wantLength = true,
                    const std::set<std::string>* angles = nullptr);
// The names an expression refers to, for building a dependency order.
std::vector<std::string> expressionNames(const std::string& expr);
// A word expressions already give a meaning to -- a unit (m, in, rad), a
// function (min, round), pi -- and which therefore cannot name anything.
bool isReservedName(const std::string& name);
// True when the text is just a number, i.e. NOT something to store as an
// expression.
bool isPlainNumber(const std::string& text, double& out);

class Sketch {
public:
  Sketch();
  ~Sketch();
  Sketch(const Sketch&) = delete;
  Sketch& operator=(const Sketch&) = delete;

  // --- geometry ----------------------------------------------------------
  EntityId addPoint (double x, double y);
  EntityId addLine  (double x1, double y1, double x2, double y2);
  EntityId addCircle(double cx, double cy, double r);
  EntityId addArc   (double cx, double cy, double r, double a0, double a1);
  // An ellipse, in planegcs' own parameterisation: a centre, ONE FOCUS and the
  // minor radius. The major radius is then determined, which is why there are
  // five parameters and not six -- a sixth would be a constraint in disguise
  // and the solver would have to keep discovering it.
  EntityId addEllipse(double cx, double cy, double f1x, double f1y, double radMin);

  // A control-point B-spline. The poles ARE sketch parameters, so each one is
  // draggable and constrainable like any other point -- which is how splines
  // are actually controlled in practice: you pin the ends and the tangents,
  // not the curve's interior.
  //
  // Degree is derived from the pole count rather than stored: a spline with
  // three poles cannot be cubic, and carrying a degree that contradicts the
  // poles is a state that has to be validated everywhere instead of being
  // unrepresentable.
  EntityId addSpline(const std::vector<std::pair<double,double>>& poles);
  // A line of text, its baseline starting at (x, y).
  EntityId addText(double x, double y, const std::string& text, const std::string& font = "DejaVu Sans",
                   double height = 10, double angle = 0, bool bold = false, bool italic = false);
  bool setTextProps(EntityId id, const std::string& text, const std::string& font,
                    double height, double angle, bool bold, bool italic);
  // Alignment about the anchor, and the curve the text runs along (0: none).
  // On a path the anchor slides along the curve and the text starts there.
  bool setTextLayout(EntityId id, int align, EntityId path, bool flip = false);
  // Put a text in a box (four lines, in order round it, the first the edge
  // the letters stand on), or with an empty list take it out of one.
  bool setTextBox(EntityId id, const std::vector<EntityId>& frame, int vAlign = 1);
  // The box of a text as the text reads it: (ax, ay) the bottom left corner,
  // (bx, by) the bottom right, and how far up the top edge is. The letters
  // are never mirrored: with the top edge to the right of the first edge as
  // it was drawn, the text reads along that edge the other way. False for a
  // text with no box, or whose box has lost a line or has no size.
  bool textBoxOf(EntityId id, double& ax, double& ay, double& bx, double& by, double& up) const;
  // The text whose frame this line is part of, or 0.
  EntityId textOfFrame(EntityId line) const;
  int  splineDegree(EntityId id) const;
  // Degree (1..5, 0 for cubic) and open/closed. A closed spline is periodic:
  // smooth all the way round, its poles a loop.
  bool setSplineForm(EntityId id, int degree, bool periodic);
  bool splineClosed(EntityId id) const;
  // The point at `s` in [0, 1] along a spline.
  bool splinePoint(EntityId id, double s, double& x, double& y) const;
  // Its knot vector, clamped (open) or uniform and periodic (closed), with
  // the multiplicities OCCT's Geom_BSplineCurve wants.
  bool splineKnots(EntityId id, std::vector<double>& knots, std::vector<int>& mults) const;
  // A spline through `points` (cubic, chord-length), whose points are what
  // the solver and the user move; its control poles follow.
  EntityId addFitSpline(const std::vector<std::pair<double,double>>& points);
  bool isFitSpline(EntityId id) const;
  // The points that define a spline: its poles, or its fit points.
  bool splineDefPoints(EntityId id, std::vector<std::pair<double,double>>& out) const;
  // A fit point's tangent handle: the vector from the point to the handle's
  // end. setFitTangent with (0, 0) frees it. fitHandle gives the handle as it
  // stands, set or (for a free point) the curve's own.
  bool setFitTangent(EntityId id, int point, double tx, double ty);
  // Link an entity to the model edge it was projected from (empty unlinks).
  bool setProjected(EntityId id, const std::string& source);
  // Put a line, circle or arc where given, directly (no solve): how a
  // projection is refreshed. An arc takes centre, radius, start and end angle.
  bool placeLine(EntityId id, double x1, double y1, double x2, double y2);
  bool placeCircle(EntityId id, double cx, double cy, double r);
  bool placeArc(EntityId id, double cx, double cy, double r, double a0, double a1);
  bool fitHandle(EntityId id, int point, double& tx, double& ty, bool& set) const;
  // Where a spline starts or ends: the point, its direction of travel there
  // and its signed curvature.
  bool splineEnd(EntityId id, bool atEnd, double& x, double& y, double& dx, double& dy, double& curvature) const;
  // Move, turn and scale entities about (cx, cy): rotate by `angle`, scale
  // by `scale`, then translate by (dx, dy). Constraints are not consulted;
  // solve afterwards.
  void transformEntities(const std::vector<EntityId>& ids, double cx, double cy, double angle, double scale,
                         double dx, double dy);
  bool splinePoles(EntityId id, std::vector<std::pair<double,double>>& out) const;
  // centre, major radius, minor radius, and the major axis's angle.
  bool ellipseOf(EntityId id, double& cx, double& cy,
                 double& radMaj, double& radMin, double& angle) const;

  const Entity* entity(EntityId id) const;

  // Construction geometry participates in solving but not in profiles.
  bool setConstruction(EntityId id, bool on);
  bool setEntityName(EntityId id, const std::string& name);
  const std::vector<Entity>& entities() const { return myEntities; }

  // Read back current geometry.
  bool pointAt (EntityId id, int part, double& x, double& y) const;
  bool lineOf  (EntityId id, double& x1,double& y1,double& x2,double& y2) const;
  bool circleOf(EntityId id, double& cx,double& cy,double& r) const;

  // --- constraints -------------------------------------------------------
  // Alignment and halfSpace are captured from the geometry as drawn.
  ConstraintId constrain(ConstraintType t,
                         const std::vector<EntityId>& ops,
                         const std::vector<int>& parts = {},
                         double value = 0,
                         bool driving = true);
  bool removeConstraint(ConstraintId id);
  // An end of a curve that an Offset holds square across from its original's
  // end is let go of there -- it is about to be trimmed, extended or cut, and
  // would otherwise be pulled straight back. The curve stays in the offset:
  // still beside its original, at the distance. True if there was a hold.
  bool releaseOffsetEnd(EntityId copy, int end);
  // Whether anything holds the constraint to what it says. constrain() gives
  // an id to whatever it is handed; for some pairings (a point on an ellipse,
  // two splines made equal) the solver has no form, and the constraint would
  // sit in the list holding nothing. A tool that makes one asks, and takes it
  // back out if not.
  bool enforced(ConstraintId id);

  // Delete geometry, and every constraint that referenced it.
  //
  // The parameter array is COMPACTED and every entity's indices renumbered,
  // rather than leaving holes. A hole would keep counting as a free degree of
  // freedom forever, so a sketch would drift further from "fully constrained"
  // every time something was deleted -- and the DOF readout is the one number
  // this whole layer exists to get right.
  //
  // Returns the constraints that went with it, so the caller can report what
  // it cost rather than silently discarding the user's work.
  std::vector<ConstraintId> removeEntity(EntityId id);
  // Changing a driving dimension is NOT a single solve.
  //
  // Autodesk's own support article tells Fusion users whose sketch breaks on
  // a parameter change to "achieve the desired value by making smaller
  // incremental changes". That is the vendor documenting the defect and
  // handing the workaround to the user. setValue records the target and
  // solve() then walks the parameter there in warm-started steps, which is
  // the same thing done properly and in about three hundred lines.
  bool setValue(ConstraintId id, double v);

  // Bind a dimension to an expression over other dimensions' names:
  // "d4", "d4/2", "(d1 + d2) * 0.5". Evaluated in dependency order at the
  // start of every solve, so the value tracks what it references instead of
  // being a number that was once computed from one.
  //
  // An empty string unbinds and leaves the current literal value in place.
  bool setExpression(ConstraintId id, const std::string& expr);
  const std::string& expressionOf(ConstraintId id) const;
  // Names an expression may use besides this sketch's own dimensions: the
  // document's user parameters and the dimensions of other sketches. A local
  // dimension of the same name wins.
  void setVariables(const std::map<std::string, double>& vars,
                    const std::set<std::string>& angles = {}) { myVars = vars; myAngleVars = angles; }
  const std::map<std::string, double>& variables() const { return myVars; }
  // Would this text evaluate, and to what? Used by the value field to show
  // the number an expression stands for before it is committed. `self` is the
  // dimension being edited, which the expression may not refer to.
  bool evaluate(const std::string& expr, double& out, std::string* error = nullptr,
                ConstraintId self = 0) const;
  // Rename a dimension. Refused when the name is taken, is not an identifier,
  // or would leave an expression somewhere pointing at nothing.
  bool setConstraintName(ConstraintId id, const std::string& name);
  bool setLabel(ConstraintId id, double u, double v);
  // A dimension's value as a person reads and types it: millimetres, or
  // degrees for an angle.
  static double toUser(const Constraint& c);
  static double fromUser(const Constraint& c, double v);
  bool setDriving(ConstraintId id, bool driving);
  // Flip the branch the user meant. This is the affordance every CAD forum
  // thread about flipping tangents asks for, and no open solver offers.
  bool flipAlignment(ConstraintId id);

  const std::vector<Constraint>& constraints() const { return myConstraints; }
  const Constraint* constraint(ConstraintId id) const;

  // --- solving -----------------------------------------------------------
  Diagnosis solve();
  const Diagnosis& lastDiagnosis() const { return myDiag; }

  // Drag `part` of `entity` toward (x,y).
  //
  // Sub-stepped, alignment-frozen and orientation-guarded. Each frame is one
  // continuation step warm-started from the previous solution, because a
  // drag IS a homotopy; taking one large uncontinued step per mouse sample
  // is what makes FreeCAD's geometry flip. A solution that would flip an
  // alignment or invert an orientation is treated as a FAILED solve, and the
  // caller sees the entity stop rather than flicker.
  bool beginDrag(EntityId id, int part);
  // Drag a WHOLE entity, grabbed at (grabX, grabY). Every defining point is
  // pulled, each keeping its offset from the grab point, so the entity
  // translates as rigidly as its constraints allow instead of one end being
  // dragged while the other stays put.
  //
  // Being able to move a line by grabbing the middle of it is not a
  // convenience -- it is how you lay out a sketch at all. Offering only
  // endpoint dragging means every reposition is two drags and a constraint
  // violation in between.
  bool beginDragWhole(EntityId id, double grabX, double grabY);
  // Several entities at once, moved rigidly with the cursor: what dragging a
  // selection does.
  bool beginDragMany(const std::vector<EntityId>& ids, double grabX, double grabY);
  bool dragTo(double x, double y);
  void endDrag();
  bool dragging() const { return myDragging; }

  // --- diagnosis probes --------------------------------------------------
  // These exist for src/sketch/Diagnosis.cpp and for tests. All of them are
  // questions, not edits: probe() puts the geometry back exactly, and
  // captureParams()/restoreParams() are a save/restore pair kept separate
  // from snapshot()/restore() so a probe can never clobber a transaction
  // that is already in flight.

  // Is this subset of the constraints satisfiable? Solves it in isolation and
  // restores the sketch bit-for-bit. This is the oracle QuickXplain drives.
  bool probe(const std::vector<ConstraintId>& active);

  // Smallest set of the OTHER constraints that `candidate` cannot coexist
  // with: remove any single member and the candidate is admitted, remove none
  // and it is not. Empty when there is no conflict.
  //
  // Autodesk on the same problem, verbatim: "by the time the overconstrained
  // state is recognized, there is no way to trace it back to exactly which
  // constraints contributed to that state... in general, this information is
  // not available to Fusion." It is available here; it costs O(k log(n/k))
  // solves.
  std::vector<ConstraintId> minimalConflict(ConstraintId candidate);

  // Kick the geometry deterministically and re-solve, landing on a DIFFERENT
  // point of the same solution set. The only way to tell a dependency that
  // holds everywhere from one that holds only where the geometry happens to
  // sit is to go and look somewhere else.
  bool reseat(std::uint32_t seed);

  std::vector<double> captureParams() const;
  void restoreParams(const std::vector<double>& p);

  // --- undo ---------------------------------------------------------------
  // The WHOLE sketch, cheap to copy and complete enough to restore exactly.
  //
  // snapshot()/restore() below are a different thing: they save only the
  // parameter vector, for rolling back a failed solve. They cannot undo an
  // edit, because an edit changes which entities and constraints EXIST.
  struct State {
    std::vector<double>     params;
    std::vector<Entity>     entities;
    std::vector<Constraint> constraints;
    EntityId     nextEntity = 1;
    ConstraintId nextConstraint = 1;
    int          dimCounter = 0;
    // The names its expressions are worked out against, as they stood: a
    // sketch put back after a refused edit must not go on solving with the
    // values that were refused. (Absent in a state built by hand.)
    bool                          hasVars = false;
    std::map<std::string, double> vars;
    std::set<std::string>         angleVars;
  };
  State captureState() const;
  void  restoreState(const State& st);

  // --- loading -----------------------------------------------------------
  // A file names every entity and constraint by id, and ids have gaps wherever
  // something was deleted. The loader says which id the next add takes rather
  // than replaying deletions to reproduce the gap.
  void setNextEntityId(EntityId id) { if (id > myNextEntity) myNextEntity = id; }
  void setNextConstraintId(ConstraintId id) { if (id > myNextConstraint) myNextConstraint = id; }
  void setDimensionCounter(int n) { if (n > myDimCounter) myDimCounter = n; }

  // --- transactions ------------------------------------------------------
  void snapshot();
  void restore();

  std::size_t paramCount() const { return myParams.size(); }
  double paramValue(int i) const { return i >= 0 && std::size_t(i) < myParams.size() ? myParams[std::size_t(i)] : 0.0; }
  // One raw parameter slot. The serialiser writes an ellipse's five solver
  // parameters verbatim rather than a friendlier derived form, because the
  // round trip through a major radius computed from a focal distance is not
  // exact and a file that does not reload bit-for-bit is not a file format.
  double paramAt(int slot) const {
    return (slot >= 0 && slot < int(myParams.size())) ? myParams[std::size_t(slot)] : 0.0;
  }

private:
  // Spline ends that a Tangent or Curvature constraint ties to another curve
  // take that curve's direction (and curvature) as it now stands.
  void followSplineEnds();
  bool splineFlat(const Entity& e, std::vector<std::pair<double,double>>& poles, std::vector<double>& flat,
                  int& deg) const;
  bool fitSolve(const Entity& e, std::vector<std::pair<double,double>>& poles, std::vector<double>& flat,
                int& deg) const;
  struct Impl;
  Impl* myImpl;

  // A deque, NOT a vector. planegcs holds raw double* into these slots, so
  // the addresses must stay valid as geometry is added. A vector reallocates
  // and dangles every pointer the solver holds -- a crash that only appears
  // once a sketch grows past the initial capacity.
  std::deque<double>      myParams;
  std::vector<double>     mySaved;
  std::vector<Entity>     myEntities;
  std::vector<Constraint> myConstraints;
  Diagnosis               myDiag;

  EntityId     myNextEntity = 1;
  ConstraintId myNextConstraint = 1;
  int          myDimCounter = 0;     // for d1, d2, ...

  // Pending driving-value changes, as (constraint, value before the edit).
  // Consumed by the next solve() as a continuation path.
  std::vector<std::pair<ConstraintId,double>> myPending;

  bool     myDragging = false;
  EntityId myDragEntity = 0;
  int      myDragPart = 0;
  std::map<std::string, double> myVars;
  std::set<std::string>         myAngleVars;
  void unbindFrom(const std::string& name);
  void armDrag();

  int  alloc(double v);
  void kick(std::uint32_t seed);
  void captureBranch(Constraint& c) const;
  // Curves an Offset has stopped holding, joined at their ends to whichever
  // of `among` they meet: see removeConstraint.
  void joinLooseEnds(const std::vector<EntityId>& freed, const std::vector<EntityId>& among);
  bool rebuildSolver(bool initialise = true);
  bool solveInternal(bool freezeAlignments);
  // Topologically evaluate every bound expression. Returns an error string,
  // empty on success.
  std::string evaluateExpressions();
  bool solveWithContinuation();
  std::vector<double> orientationSignature() const;
};

}  // namespace fc::sketch
