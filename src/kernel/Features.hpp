// Feature operations.
//
// Every one of these produces a Body with a complete identity map. There is
// no other way to make a Body -- the raw-TopoDS_Shape path is private. That
// single chokepoint is the whole mechanism behind "built in, not added on".
//
// Every boolean result passes through ShapeUpgrade_UnifySameDomain before it
// is published. E1 measured why: an un-unified fused L-bracket had 14 faces
// where it should have 8, and 12 of those 14 could not be push-pulled at
// all, because moving half of a split coplanar face is impossible while its
// twin stays put. Unifying took it from 7.1% to 100%. FreeCAD ships this as
// an optional "Refine" checkbox; here it is mandatory.

#pragma once
#include <TopoDS_Face.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Wire.hxx>
#include <gp_Trsf.hxx>
#include <gp_Pnt.hxx>

#include "Identity.hpp"
#include <gp_Ax2.hxx>
#include <gp_Ax1.hxx>
#include <gp_Pln.hxx>
#include <gp_Pnt.hxx>
#include <vector>
#include <gp_Dir.hxx>

namespace fc {

// Canonical roles a primitive assigns to its own faces. Stable by
// construction: they come from the primitive's API, not from iteration order.
//
// The numbers are what designs on disk hold, so they stay as they are; the
// names say which face each one has always been. (They used to read XMin,
// XMax, YMin, YMax in this order, which named the y = 0, y = max, x = max
// and x = 0 faces: the kernel's "left" and "right" are across Y, its "front"
// and "back" along X.)
enum class BoxFace  : std::uint32_t { YMin=0, YMax, XMax, XMin, ZMin, ZMax };
enum class CylFace  : std::uint32_t { Lateral=0, Bottom, Top };

Body makeBox(FeatureId id, double dx, double dy, double dz,
             const gp_Pnt& at = gp_Pnt(0, 0, 0), const gp_Dir& up = gp_Dir(0, 0, 1),
             const gp_Dir& xdir = gp_Dir(1, 0, 0));

Body makeCylinder(FeatureId id, const gp_Ax2& ax, double r, double h);

// Boolean cut/fuse. Identity of surviving base faces carries through the
// algorithm's Modified map; faces contributed by the tool are Generated and
// named from the tool's own keys, so they are stable across rebuilds too.
Body cut (FeatureId id, const Body& base, const Body& tool);
Body fuse(FeatureId id, const Body& base, const Body& tool);

// Fillet every edge matching a predicate. Each generated fillet face is
// named from the KEY OF THE EDGE it came from -- and that edge key is itself
// derived from its two bounding faces -- so the fillet survives upstream
// dimension changes.
//
// Useful for tests and for "round everything"; useless for a user, who picks
// particular edges. filletByKeys() below is the one a UI calls.
Body filletEdges(FeatureId id, const Body& base, double radius,
                 bool (*pred)(const TopoDS_Shape& edge));

// What resolving a keyed fillet/chamfer's picks produced.
//
// A null Body cannot say WHY it is null, and the contract here is that a
// Lost reference is reported rather than silently skipped and an Ambiguous
// one is surfaced rather than guessed at. Both need somewhere to say so.
struct EdgeSelection {
  Confidence                conf = Confidence::Exact;  // worst over all picks
  std::vector<TopoDS_Shape> edges;      // what to hand the blend algorithm
  std::vector<ElementKey>   sources;    // edges[i] came from the pick sources[i]
  std::vector<ElementKey>   ambiguous;  // picks that resolved to several cells
  std::vector<ElementKey>   lost;       // picks that resolved to nothing usable
  std::string               error;
  bool ok() const { return conf == Confidence::Exact || conf == Confidence::Matched; }
};

// Expand durable picks into the edges to blend, at recompute time.
//
// A pick is an EDGE key or a FACE key, and an edge key is itself Derived from
// its two bounding faces, so either way the reference bottoms out in faces. A
// face pick expands to every edge bounding that face. The expansion happens
// HERE and is thrown away afterwards; what the document stores stays the face
// or the edge the user actually picked. That is the inverse of FreeCAD's
// getContinuousEdges(), which resolves a face selection once and then persists
// the ordinals "Edge7","Edge8" -- which is precisely what stops meaning
// anything after the next rebuild.
//
// With `tangentChain`, each picked edge also pulls in the tangentially
// continuous chain it belongs to: adjacent face normals agreeing to within
// `angleTolDeg` where the two edges meet. Fusion defaults this on and it is
// most of why its fillet tool feels good.
//
// Reports Matched -- not Exact -- for a Derived pick recovered by its seed
// after an upstream feature restamped it. See restampedAlias().
EdgeSelection selectEdges(const Body& base, const std::vector<ElementKey>& picks,
                          bool tangentChain = true, double angleTolDeg = 5.0);

// Fillet / chamfer the edges named by `picks`. `report`, when given, receives
// the resolve outcome so the caller can flag a degraded reference; a Lost or
// Ambiguous pick returns a null Body rather than blending a guess.
Body filletByKeys (FeatureId id, const Body& base,
                   const std::vector<ElementKey>& picks, double radius,
                   bool tangentChain = true, EdgeSelection* report = nullptr);
// Several selection sets in one blend: `sizes` runs parallel to `picks`, and
// each edge takes the size of the pick that brought it in (a later pick wins).
Body blendSets(FeatureId id, const Body& base, const std::vector<ElementKey>& picks,
               const std::vector<double>& sizes, bool fillet, bool tangentChain = true,
               EdgeSelection* report = nullptr);
Body chamferByKeys(FeatureId id, const Body& base,
                   const std::vector<ElementKey>& picks, double distance,
                   bool tangentChain = true, EdgeSelection* report = nullptr);

// What a drilled hole is.
struct HoleSpec {
  int    type = 0;            // 0 simple, 1 counterbore, 2 countersink, 3 counterdrill
  double diameter = 6;
  double depth = 0;           // 0 is through all
  double headDiameter = 11, headDepth = 4;
  double sinkAngle = 0;       // radians; 0 is 90 degrees
  double tipAngle = 0;        // radians, the drill point (118 degrees typical); 0 is flat
};
// Holes at points, drilled along `into`. `ids` says which point each is (its
// sketch entity): a hole's faces are named by that and by the part of the
// hole they are, so they keep their names when the hole is resized or moved.
Body holesAt(FeatureId id, const Body& base, const std::vector<gp_Pnt>& points, const gp_Dir& into,
             const HoleSpec& spec, const std::vector<std::uint64_t>& ids = {});
// The profiles (faces, in model space) raised from or sunk into a face by
// `depth`, following the face when it is curved. Projected along `along`.
Body embossFaces(FeatureId id, const Body& base, const std::vector<TopoDS_Face>& profiles,
                 const gp_Dir& along, const ElementKey& onFace, double depth, bool deboss);
// A rib: the open wire in `plane` grown into a wall of `thickness` until it
// meets the body (OCCT's linear form). side 0 symmetric, 1 one way, 2 the other.
Body ribFrom(FeatureId id, const Body& base, const TopoDS_Wire& wire, const gp_Pln& plane,
             double thickness, int side);
// A modelled screw thread on a cylindrical face: a 60 degree V of `pitch`
// along `length` (0 is the face's length); internal when the face is a hole.
Body threadOn(FeatureId id, const Body& base, const ElementKey& cylFace, double pitch,
              double length, bool rightHand);
// How the last thread that had to be cut (not one remembered) was cut: 1 its
// faces made outright, 2 cut out with the kernel's booleans, 0 not at all.
// And, for tests that set the two side by side, a switch that leaves only
// the booleans.
int threadRouteTaken();
void threadByBooleansOnly(bool only);

// What features added (fused) and removed (cut), applied again under each
// transform: how a pattern or mirror of FEATURES works. `named` gives faces
// of `added` / `removed` the names they have in the original: a copy's face
// is then named by the face it copies and which copy it is, and keeps that
// name when the spacing or the original changes.
Body applyDeltas(FeatureId id, const Body& base, const TopoDS_Shape& added, const TopoDS_Shape& removed,
                 const std::vector<gp_Trsf>& transforms,
                 const std::vector<std::pair<TopoDS_Shape, ElementKey>>& named = {});
// Copies of `bodies` under each transform, as new bodies beside `base`.
Body copyBodies(FeatureId id, const Body& base, const Body& bodies, const std::vector<gp_Trsf>& transforms);

// Draft from a parting plane: the faces are split where the plane crosses
// them and each side leans away from it, so a moulded part parts both ways.
Body draftParting(FeatureId id, const Body& base, const std::vector<ElementKey>& faces, double angle,
                  const gp_Dir& pull, const gp_Pln& parting, double angleBelow = -1);
// Silhouette split: every curved face cut where it turns edge-on to `dir`,
// the line its outline makes seen from that direction (the parting line of
// a mould pulled along it).
Body silhouetteSplit(FeatureId id, const Body& base, const gp_Dir& dir, bool intoBodies = false);
// The silhouette curves of one face, as edges lying on its surface.
std::vector<TopoDS_Edge> silhouetteEdges(const TopoDS_Face& face, const gp_Dir& dir);
// Small features to simplify away: blend faces (cylinders, tori, spheres
// tangent to the faces either side) up to `filletMax` radius, and holes
// (concave cylinders closing the full circle) up to `holeMax` diameter.
// Zero leaves that kind alone.
std::vector<TopoDS_Shape> smallFeatureFaces(const TopoDS_Shape& shape, double filletMax, double holeMax);
// Full round: each face replaced by a round tangent to the two parallel
// faces either side of it.
Body fullRound(FeatureId id, const Body& base, const std::vector<ElementKey>& faces);

// Fillet whose radius runs from r1 to r2 along each edge.
Body filletVariable(FeatureId id, const Body& base, const std::vector<ElementKey>& picks,
                    double r1, double r2, bool tangentChain = true, EdgeSelection* report = nullptr);
// Fillet sized by the chord across it rather than its radius.
Body filletChord(FeatureId id, const Body& base, const std::vector<ElementKey>& picks,
                 double chord, bool tangentChain = true, EdgeSelection* report = nullptr);
// type 0: equal distance d1; 1: two distances d1, d2; 2: distance d1 and
// angle (radians). `flip` swaps which face the first distance is on.
Body chamferEx(FeatureId id, const Body& base, const std::vector<ElementKey>& picks,
               int type, double d1, double d2OrAngle, bool flip, bool tangentChain = true,
               EdgeSelection* report = nullptr);
// The part of `b` that is these solids, with their names.
Body subsetOf(const Body& b, const std::vector<TopoDS_Shape>& parts);
// Remove faces and let the neighbours grow over the gap (OCCT defeaturing).
Body deleteFaces(FeatureId id, const Body& base, const std::vector<ElementKey>& faces);
// Any rigid transform; with keepOriginal the moved copy is a new body.
Body transformBody(FeatureId id, const Body& base, const gp_Trsf& t, bool keepOriginal);
// Split the named faces along where `tool` crosses them.
Body splitFacesBy(FeatureId id, const Body& base, const std::vector<ElementKey>& faces,
                  const TopoDS_Shape& tool);
// Split the solids by a tool shape (a face, a plane's face, a body). Without
// keepBoth only the pieces containing `keepSide` stay.
Body splitByShape(FeatureId id, const Body& base, const TopoDS_Shape& tool, bool keepBoth,
                  const gp_Pnt& keepSide);

// Local face push-pull. Rung 1 prism, rung 2 offset, as measured in E1.
// Returns a null Body on failure -- never a half-built one.
Body offsetFace(FeatureId id, const Body& base, const ElementKey& face, double dist, std::string* why = nullptr);

// The plane a face lies in, when it is flat -- whether the kernel stores it
// as a plane or, after an uneven scale, as a free-form surface that is one.
// The plane looks the way the face's surface does (not yet turned for a
// reversed face).
bool flatPlane(const TopoDS_Face& f, gp_Pln& pl);

// What is wrong with a body the kernel has handed back as done and valid, or
// nothing: it can be inside out (it measures as less than nothing, and the
// next cut into it adds where it should take away), or have a face that goes
// on for ever. Bodies that are in `before` as they stand are not looked at
// again.
std::string notABody(const TopoDS_Shape& before, const TopoDS_Shape& now);

// A plane with its main direction the way its surface looks. A plane that
// has been mirrored keeps a left-handed frame, whose main direction is the
// opposite of that -- so does every flat face of a mirrored body, and now and
// then the face of a chamfer. Read as the face's normal, "out of the face"
// then came out as into it: a hole on such a face was drilled away from the
// part, a sketch on it looked from behind. Whatever turns a plane's axis for
// a reversed face takes the plane through this first.
gp_Pln asItLooks(const gp_Pln& pl);

// The frame of a plane looking along `outward`, through `on`, that depends
// on the plane and on nothing else: its origin is the model's origin dropped
// onto it, and its X is the model's X for a face that looks up or down and
// level for one that looks sideways (so Y is up, and the front reads left to
// right). The frame the kernel keeps for a face's surface is none of that: it
// sits wherever the outline that made the face began, and a sketch or a hole
// placed in it moved when that outline was drawn in.
gp_Ax3 steadyFrame(const gp_Dir& outward, const gp_Pnt& on);

// --- transforms and patterns ---------------------------------------------
//
// Every one of these fuses its copies, so every one unifies. They also all
// name the produced faces from the SOURCE face's key, so a mirrored or
// patterned face is traceable back to the face it came from and survives an
// upstream edit.

// Mirror `base` about a plane and fuse. `planeFace`, if it resolves, supplies
// the plane; otherwise the explicit plane is used.
Body mirrorBody(FeatureId id, const Body& base, const gp_Pln& plane);

// N total instances (including the original) spaced `step` along `dir`.
Body linearPattern(FeatureId id, const Body& base, const gp_Dir& dir,
                   double step, int count);

// N total instances about `axis`, spread over `angleSpan` radians.
Body circularPattern(FeatureId id, const Body& base, const gp_Ax1& axis,
                     int count, double angleSpan);

// --- primitives ------------------------------------------------------------
// Each names its faces generatively like every other feature, so a fillet on a
// sphere survives the sphere's radius changing.
Body makeSphere(FeatureId id, const gp_Pnt& centre, double r);
Body makeTorus(FeatureId id, const gp_Pnt& centre, double ring, double tube,
               const gp_Dir& axis = gp_Dir(0, 0, 1));
Body makeCone(FeatureId id, const gp_Ax2& ax, double r1, double r2, double h);
Body makeWedge(FeatureId id, double dx, double dy, double dz, double topX);

// Taper the given faces by `angle` about the plane through the body, pulling
// along `pullDir`. The classic moulding operation.
// `why`, when given, says what stopped it where that is known.
Body draftFaces(FeatureId id, const Body& base,
                const std::vector<ElementKey>& faces,
                double angle, const gp_Dir& pullDir, const gp_Pln* neutral = nullptr, std::string* why = nullptr);

// Scale, uniform or per-axis. Per-axis needs a GTransform rather than a Trsf,
// which is why this cannot just be Move with a different matrix.
Body scaleBody(FeatureId id, const Body& base, double sx, double sy, double sz, const gp_Pnt& about = gp_Pnt(0, 0, 0));

// Cut with a plane. `keepBoth` leaves both halves as one compound; otherwise
// only the half on the plane's negative side survives.
Body splitBody(FeatureId id, const Body& base, const gp_Pln& plane, bool keepBoth);

// Offset every face outward by `t`, giving a thicker solid.
Body thickenBody(FeatureId id, const Body& base, double t);

// Boolean intersection.
Body common(FeatureId id, const Body& a, const Body& b);

// Two bodies side by side, NOT fused: what "New Body" means when a body is
// already there. Every cell keeps the name it had, so references into either
// one still resolve.
Body together(const Body& a, const Body& b);

// `now`, with no face in two bodies. An operation run on several bodies at
// once can hand back one face for two that lie on each other -- the two
// halves of a split touch like that -- in both bodies; they are then not two
// things any more, and a name on that face is a name on both. Each body
// after the first gets faces of its own, and each name stays with the body
// it was on in `prev` (the model before the operation `id`). `now` itself
// when nothing is shared, which is nearly always.
Body independentBodies(FeatureId id, const Body& prev, const Body& now);

// Drill a hole into `base` on the face named by `face`.
//
// Built as ONE operation: the drill, and the counterbore or countersink if
// asked for, are fused into a single cutting tool and removed in one boolean.
// Doing it as several features would make "widen that hole" several edits and
// would let the timeline sit in a state where half a hole exists.
//
// `u`,`v` are 0..1 across the face, so the placement survives the face
// changing size: across its extent in the plane's own frame (steadyFrame)
// when `steady`, and across the parameter box of its surface otherwise --
// which is how a design saved before the two were told apart has them.
// `tipAngle` is the drill point of a blind hole (the cone a 118-degree drill
// leaves below the depth asked for); 0 is flat.
Body drillHole(FeatureId id, const Body& base, const ElementKey& face,
               int type, double diameter, double depth,
               double headDiameter, double headDepth, double sinkAngle,
               double u, double v, double tipAngle = 0, bool steady = false);

// Translate a body. `keepOriginal` fuses the moved copy with where it was, so
// Move/Copy is one feature rather than a copy command plus a move command.
Body moveBody(FeatureId id, const Body& base, const gp_Vec& delta,
              bool keepOriginal);

// Hollow a solid, opening the given faces. Thickness is signed: negative
// hollows inward, which is what a user means by "shell to 2mm".
Body shellBody(FeatureId id, const Body& base,
               const std::vector<ElementKey>& openFaces, double thickness, bool rounded = false);

}  // namespace fc
