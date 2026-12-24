// Turning a solved 2D sketch into 3D geometry, with identity intact.
//
// The naming rule that makes a pad's faces durable: every face a pad
// produces is Generated FROM A SKETCH ENTITY ID. A side wall is named after
// the sketch line that swept it; the caps are named after the profile as a
// whole. Sketch entity ids are stable across re-solves and re-dimensioning,
// so "the face made by Line3" survives changing d1 from 40 to 400 -- which
// is exactly the reference that breaks in FreeCAD when the sketch changes.

#pragma once

#include "Identity.hpp"
#include "Sketch.hpp"

#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Wire.hxx>
#include <gp_Dir.hxx>
#include <gp_Ax1.hxx>
#include <gp_Pln.hxx>

#include <map>
#include <vector>

namespace fc {

// One closed loop of the sketch, in creation order, with the sketch entity
// that produced each edge recorded alongside.
struct Profile {
  TopoDS_Wire                      wire;
  std::vector<sketch::EntityId>    edgeOwners;   // parallel to the wire's edges
  // Wires lying inside `wire`: holes, not separate profiles.
  std::vector<TopoDS_Wire>         inner;
  std::vector<sketch::EntityId>    innerOwners;
  // How many loops this one sits inside. A plate is 0, a hole in it is 1, an
  // island in the hole is 2. Even depths are material by default; odd ones
  // are what is left empty unless they are picked explicitly.
  int                              depth = 0;
  // The text entity this profile is a letter of, or 0. A letter can be picked
  // by itself, or the text whole (see withWholeTexts in Document.cpp).
  sketch::EntityId                 textOwner = 0;
  // What the region IS, whatever its place in the list: each curve around it
  // with the side of that curve the region lies on (curve id * 2, + 1 when
  // it is to the right of the way the curve runs), sorted. A circle's inside
  // is its left. Two regions are never the same set, and the set does not
  // change when the sketch is resized or something is drawn elsewhere in it.
  std::vector<std::uint64_t>       sides;
  // Where it is: its centre, in the sketch's own coordinates. Not what it is
  // -- that is `sides` -- but what tells apart two regions with the same
  // curves on the same sides (the two tips of an ellipse laid across a
  // circle).
  double                           cu = 0, cv = 0;
  bool ok() const { return !wire.IsNull(); }
};

// Build closed profiles from a solved sketch. Non-construction geometry only.
//
// Every closed REGION is a profile: a rectangle with a circle in it is two,
// the plate with its hole and the disk the hole leaves; a line across a
// rectangle makes two of it; two overlapping circles are three -- exactly as
// Fusion offers them. Indices follow the order the outlines were drawn in
// (lines and arcs before circles); what identifies a region for good is
// Profile::sides.
std::vector<Profile> profilesOf(const sketch::Sketch& s,
                                const gp_Pln& plane = gp_Pln());

// The letters of a text entity as planar faces, in model space on `plane`.
// Rendered from a system font through FreeType, so the outline is the real
// glyph shape, holes and all.
TopoDS_Shape textShape(const sketch::Sketch& s, sketch::EntityId text,
                       const gp_Pln& plane = gp_Pln());
// Where a text's baseline starts and which way it runs (radians): by its
// anchor and angle, or, for a text in a box, wherever sets the letters at the
// side of the box (or in the middle of it) that its alignment asks for.
// The fonts a text can be drawn in, by the names they are asked for by. (A
// name that is not one of these is drawn in a stand-in.)
std::vector<std::string> textFonts();
bool textPlace(const sketch::Sketch& s, sketch::EntityId text, double& x, double& y, double& angle);
// The rectangle the letters fill, corner by corner (bottom left, bottom
// right, top right, top left as the text reads), in sketch coordinates.
// False for a text on a path, which has no one rectangle.
bool textCorners(const sketch::Sketch& s, sketch::EntityId text, double corners[4][2]);
// Take a text out of its box and leave it standing exactly where it is: its
// anchor goes to the start of its baseline and what tied it to the frame is
// let go. False when it is in no box.
bool unboxText(sketch::Sketch& s, sketch::EntityId text);
// A sketch curve as a polyline in sketch coordinates, start to end.
std::vector<std::pair<double,double>> polylineOf(const sketch::Sketch& s, sketch::EntityId id);
// The same outlines as polylines in sketch coordinates, for drawing.
std::vector<std::vector<std::pair<double,double>>> textOutlines(const sketch::Sketch& s,
                                                                 sketch::EntityId text);

// What an extrusion does beyond straight up: start away from the sketch
// plane, make only a wall of the profile's outline, lean its sides.
struct PadOptions {
  gp_Vec startOffset;      // moves the profile before extruding
  double thin = 0;         // wall thickness; 0 is a solid extrude
  int    thinSide = 0;     // 0 inside the outline, 1 outside, 2 centred on it
  double taper = 0;        // radians; positive narrows as it goes
  // One feature can be several prisms: a region each, or a leg each way from
  // the plane. The first has the plain names an extrude always had; in every
  // other, the ends -- and the walls swept from a curve an earlier prism has
  // swept as well (`shared`), or all of them (`saltWalls`) -- are named with
  // `salt` mixed in, so that no two faces of the feature answer to one name.
  std::uint64_t salt = 0;
  bool saltWalls = false;
  std::vector<sketch::EntityId> shared;
};
Body padEx(FeatureId id, const Profile& p, double height, const gp_Dir& dir, const PadOptions& o);
// The profile as a planar face, holes and all.
TopoDS_Face profileToFace(const Profile& p, bool& ok);
// The profile as a wall of thickness t along its outline.
Profile thinWall(const Profile& p, double t, int side);
// Lean every side face of a prism by `angle` about the plane it starts on.
Body taperSides(FeatureId id, const Body& prism, const gp_Dir& dir, const gp_Pln& neutral, double angle);

// A planar face of a body as a profile, so it can be extruded like a sketch
// region: its outer boundary and its holes. Side faces are named after the
// body edges they were swept from, so a reference into the result survives a
// rebuild the way a sketch-based one does.
Profile profileOfFace(const Body& body, const TopoDS_Face& face);

// Extrude a profile. `id` is the feature; face keys are Generated from the
// sketch entity ids carried by the profile.
Body pad(FeatureId id, const Profile& p, double height, const gp_Dir& dir = gp_Dir(0,0,1),
         const PadOptions* names = nullptr);

// Extrude and fuse onto / cut out of an existing body.
Body padOnto(FeatureId id, const Body& base, const Profile& p, double height,
             bool cut, const gp_Dir& dir = gp_Dir(0,0,1));

// Revolve a profile about an axis. `angle` in radians; 2*pi is a full turn.
// Side faces are named from the sketch entity that swept them, exactly as pad
// does, so a reference into a revolve survives re-dimensioning of the sketch.
Body revolve(FeatureId id, const Profile& p, const gp_Ax1& axis, double angle);

Body revolveOnto(FeatureId id, const Body& base, const Profile& p,
                 const gp_Ax1& axis, double angle, bool cut);

// Loft through two or more profiles, in the order given.
Body loft(FeatureId id, const std::vector<Profile>& profiles, bool solid = true);

// Sweep a profile along a path.
//
// The path is an OPEN wire, usually from a second sketch. `frenet` follows the
// path's own frame -- which keeps a profile square to a twisting path but can
// spin it -- while the default corrected frame keeps the profile's orientation
// stable, which is what a user drawing a handle or a tube actually wants.
Body sweep(FeatureId id, const Profile& p, const TopoDS_Wire& path,
           bool frenet = false);

// Every non-construction curve of a sketch as ONE wire, open or closed. This
// is what a sweep path or a pipe centreline needs: profilesOf() only returns
// CLOSED loops, so an open path comes back empty from it.
TopoDS_Wire pathOf(const sketch::Sketch& s, const gp_Pln& plane = gp_Pln(),
                   const std::vector<sketch::EntityId>* only = nullptr);
// The first `fraction` (0..1) of a wire, by length. `keepFaces`: the edge it
// stops on stays an edge of the faces it borders (a path picked from the
// body), so a sweep along it can still be held to them.
TopoDS_Wire trimWire(const TopoDS_Wire& w, double fraction, bool keepFaces = false);

// --- a path picked from the body instead of drawn -------------------------
//
// Edges of a body as ONE wire, open or closed: joined end to end in whatever
// order they were picked, round corners as well as along tangents. Null when
// they do not make one chain -- two apart, or three meeting at a corner.
TopoDS_Wire pathOfEdges(const std::vector<TopoDS_Edge>& edges);
// The outer boundary of a face, all the way round: a closed path. Holes in
// the face are not part of it. A face that wraps right round (the side of a
// cylinder) has a rim at each end and no one boundary; of those, the rim
// nearest `near` -- the profile -- is the path, and without `near` none is.
TopoDS_Wire pathRound(const TopoDS_Face& face, const TopoDS_Shape& near = TopoDS_Shape());
// The same path, begun where the profile stands: an open one turned to start
// at whichever end the profile is nearer, so that "half way along" and "the
// scale at the end" are measured from the profile. A closed one has no end.
// With the profile at a corner of it, it is begun there, along whichever of
// the two edges the profile faces; with `reseam`, at the point of it the
// profile is on wherever that is.
//
// `part`: only some of the path is going to be kept (trimWire). Then an open
// path with the profile part of the way along it is begun at the profile too,
// making for its further end, and a closed one runs the way its loop does --
// or, with `flip`, each the other way.
TopoDS_Wire pathFrom(const TopoDS_Wire& path, const Profile& p, bool reseam, bool part = false, bool flip = false);
// Does the path cross the profile's plane where it passes the profile? A
// profile whose own plane the path runs along there has nothing to sweep.
bool crossesProfile(const TopoDS_Wire& path, const Profile& p);
// What a sweep's path picks come to on a body as it now is: its edges as one
// wire, or -- one face picked -- the boundary of that face, with the face in
// `around` for the sweep to be guided by. A null wire says `why`; `lost` is
// set when that is because a pick no longer names anything on the body.
struct BodyPath {
  TopoDS_Wire wire;
  TopoDS_Face around;
  Confidence  conf = Confidence::Exact;
  bool        lost = false;
  std::string why;
};
BodyPath pathOnBody(const Body& body, const std::vector<ElementKey>& picks, const Profile* profile = nullptr);
// Sweep with a guide rail (the profile is steered to keep touching it) and a
// scale at the end of the path (a taper along it). Null guide: none.
//
// Without a guide rail the profile can instead turn `twist` radians along the
// path, or keep its orientation to a guide surface's normal (non-null face).
// With a guide rail, `scaleToRail` grows and shrinks the profile so its edge
// follows the rail (Fusion's Scale); otherwise the rail only turns it.
Body sweepEx(FeatureId id, const Profile& p, const TopoDS_Wire& path, bool frenet,
             const TopoDS_Wire& guide, double endScale, double twist = 0,
             const TopoDS_Face& guideSurface = TopoDS_Face(), bool scaleToRail = false);
// Does the path turn a sharp corner anywhere along it (or where it closes)?
bool turnsSharply(const TopoDS_Wire& path);
// The same sweep made a leg at a time, for a path with sharp corners that the
// kernel cannot turn in one go (a curved leg meeting a straight one, with the
// profile on the inside of the corner): each run between corners swept by
// itself, mitred to the next and joined. Along straight legs it is the solid
// sweepEx makes. No rail, scale or twist; a guide surface as in sweepEx. Its
// faces are named from where they are, not from the profile's curves, so a
// reference to one may not outlive a change of size. Null when the path has
// no corner (sweepEx is the one to ask) or a leg fails.
Body sweepByLegs(FeatureId id, const Profile& p, const TopoDS_Wire& path, bool frenet,
                 const TopoDS_Face& guideSurface = TopoDS_Face());
// What about its path may have made a sweep fail, in words for the feature's
// error; empty when the path does not say.
std::string whySweepFailed(const TopoDS_Wire& path, double endScale, double twist);
// Loft through sections in order: ruled (straight between sections) or
// smooth, and closed back to the first section.
Body loftEx(FeatureId id, const std::vector<Profile>& sections, bool solid, bool ruled, bool closed);
// How a loft leaves its first section or arrives at its last.
struct LoftEnd {
  enum Type { Free = 0, Direction = 1, Tangent = 2 };
  int    type = Free;
  double angle = 0;      // Direction: tilt away from square to the section, outward
  double weight = 1;     // how far the condition reaches into the loft
  // Tangent: the body a face section belongs to and that face; the loft then
  // carries on the faces around it.
  TopoDS_Shape body;
  TopoDS_Face  face;
  // A point instead of a profile: the loft closes to it, sharp when Free,
  // domed when Direction or Tangent.
  bool         isPoint = false;
  gp_Pnt       point;
};
// A smooth loft whose ends meet conditions: square to (or at an angle from)
// the end sections, tangent to the faces around a face section, or closing to
// a point. Built from interpolated B-spline surfaces, one per section edge.
// Rails (curves touching every profile) pull the sides of the loft onto them.
Body loftEnds(FeatureId id, const std::vector<Profile>& sections, const LoftEnd& first, const LoftEnd& last,
              const std::vector<TopoDS_Wire>& rails = {});

// A loft that follows a centerline, optionally held to a rail: the sections
// placed where they are along the path, blended between.
Body loftAlong(FeatureId id, const std::vector<Profile>& sections, const TopoDS_Wire& centerline, const TopoDS_Wire& rail);

// A helix: `turns` revolutions of radius `r` rising `pitch` per turn, about
// `axis`. The curve every coil and thread is swept along. `leftHand` winds
// it the other way as it rises.
TopoDS_Wire helix(const gp_Ax2& axis, double r, double pitch, double turns,
                  double taperRad = 0, int edgesPerTurn = 0, bool leftHand = false);

// A coil: a circular section of radius `wire` swept along a helix.
Body coil(FeatureId id, const gp_Ax2& axis, double r, double pitch,
          double turns, double wireRadius);
// A coil with a choice of section (0 circle, 1 square, 2 triangle pointing
// out, 3 triangle pointing in; `wire` is half its size), the section on (0),
// inside (1) or outside (2) the coil radius, a flat spiral instead of a helix
// (the pitch then grows the radius each turn), and a taper.
Body coilEx(FeatureId id, const gp_Ax2& axis, double r, double pitch, double turns, double wire,
            int section, int position, bool spiral, double taperRad);

// A pipe: a circular section swept along a path, optionally hollow.
Body pipe(FeatureId id, const TopoDS_Wire& path, double outer, double inner);

}  // namespace fc
