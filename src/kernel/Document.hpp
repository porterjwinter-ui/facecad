// The document: an ordered feature graph that rebuilds the model from
// parameters, plus a transactional undo stack.
//
// Two rules the gates forced, both non-negotiable:
//
// 1. Recompute REBUILDS from parameters. E4 measured why: a TopoDS_Shape
//    carries no identity across a rebuild, so there is no such thing as
//    "patching" the existing shape. Every recompute re-runs the feature
//    chain, and face references survive because they are generative names
//    grounded in the feature graph, not shape pointers.
//
// 2. One gesture = one transaction = one undo entry = one timeline node.
//    A transaction either commits a fully valid model or restores the
//    previous one. There is no partial state and no second, looser write
//    path -- FreeCAD's tryAutoRecompute()/closeAndRecompute() fork on a
//    user PREFERENCE, which is why its bug reports are irreproducible.

#pragma once

#include "Features.hpp"
#include "Parts.hpp"
#include "SketchShape.hpp"
#include <memory>
#include <gp_Dir.hxx>
#include <gp_Pln.hxx>
#include <gp_Pnt.hxx>

#include <functional>
#include <map>
#include <set>
#include <memory>
#include <gp_Dir.hxx>
#include <gp_Pln.hxx>
#include <gp_Pnt.hxx>
#include <string>
#include <vector>

namespace fc {

// New kinds are appended: the value is what a saved file carries, so
// renumbering the existing ones would silently reinterpret old documents.
// APPEND ONLY -- the numeric value is what a saved file carries, so inserting
// a kind silently reinterprets every document already written.
enum class FeatureKind { Box, Cylinder, Cut, Fuse, Fillet, OffsetFace, Sketch, Pad,
                         FilletEdges, Chamfer,
                         Revolve, Loft, Mirror, LinearPattern, CircularPattern,
                         Shell,
                         // APPEND ONLY. The serialiser writes these as names by
                         // ordinal; inserting a value silently renames every
                         // feature in every saved file.
                         Move,
                         // Real primitives. A modeller without them is unusable
                         // before its sketcher is finished, and "sketch a
                         // circle and revolve it" is not a sphere -- it is a
                         // sphere-shaped apology with four extra features in
                         // the timeline.
                         Sphere, Torus, Cone, Wedge,
                         Draft, Scale, SplitBody, Thicken, Intersect,
                         Sweep, Coil, Pipe,
                         // Construction geometry: datums that exist to be
                         // referenced, never to be manufactured. They carry no
                         // solid, so recompute passes the body straight
                         // through them.
                         ConstructionPlane, ConstructionAxis, ConstructionPoint,
                         // A hole is ONE feature, not a cylinder plus a cut
                         // plus a counterbore plus another cut. Editing "make
                         // that hole 2mm wider" must be one edit, and it must
                         // not be possible to roll the timeline to a state
                         // where half a hole exists.
                         Hole,
                         // A body read from a STEP/IGES/BREP/STL file. Its
                         // healed geometry is kept IN the design (props
                         // "brep"), so the design never depends on the
                         // original file still being where it was.
                         Import,
                         // A reference picture on a plane (props "image",
                         // base64). Construction: no solid, never exported.
                         Canvas,
                         // Booleans between chosen bodies (props "target",
                         // "tools"); removing a body; deleting faces and
                         // healing over them; splitting faces along a tool.
                         Combine, RemoveBody, DeleteFace, SplitFace,
                         // Holes drilled at the points of a sketch; text or
                         // profiles raised from or sunk into a face; a rib or
                         // web grown from sketch curves; a screw thread.
                         PointHole, Emboss, Rib, Thread,
                         // One pattern for everything: rectangular (two
                         // directions), circular, along a path, or a mirror;
                         // of bodies or of features.
                         Pattern,
                         // Surface modelling: making surface bodies, and the
                         // edits that only make sense on them.
                         Surface, SurfaceEdit,
                         // A form body: a subdivision cage (props "cage"),
                         // smoothed into a solid or surface.
                         Form,
                         // Placement as a layer over the model, not history.
                         // A Part names a set of bodies (props "bodies"); a
                         // Fit relates two parts by picked references. Neither
                         // changes geometry: the rebuild passes the body
                         // straight through them, and the fits that are on, up
                         // to the marker, are worked out afterwards to give
                         // each part's placement (Document::placements).
                         Part, Fit,
                         // A step on bodies of triangles (props "op"): one
                         // made from a file or from an exact body, changed,
                         // or turned into an exact body. A mesh made from a
                         // file is kept IN the design (props "mesh"), as an
                         // import's geometry is. All of it is in MeshSteps.cpp.
                         Mesh };

// A datum the user built to hang other geometry off. Construction geometry is
// not a body: it has no volume, it never appears in an export, and a Shell or a
// Fillet must not see it. Keeping it in the same feature list as solids is what
// makes it editable, rollable and undoable like everything else.
struct Datum {
  FeatureId id = 0;
  enum class Kind { Plane, Axis, Point } kind = Kind::Plane;
  std::string name;
  gp_Pnt origin {0, 0, 0};
  gp_Dir normal {0, 0, 1};   // plane normal, or axis direction
  gp_Dir xdir   {1, 0, 0};   // the plane's own X, so a sketch on it is stable
};

// A named, editable scalar. Dimensions are addressable objects from birth --
// FreeCAD's Constraint::Name is optional and empty by default, which is why
// almost nobody uses its expression engine even though it is more capable
// than Fusion's.
struct Parameter {
  std::string name;      // "d1", "width"
  double      value = 0;
  std::string expression;   // empty == literal value
  // The value is stored in radians and typed in degrees. An expression is
  // evaluated in the units a person types, so it has to know which this is.
  bool        isAngle = false;
  // A bare number: a count, a ratio. An expression for it is not a length,
  // so "3/2" is one and a half in an inch design too, not 38.1.
  bool        plain = false;
};

struct Feature {
  FeatureId               id = 0;
  FeatureKind             kind = FeatureKind::Box;
  std::string             name;
  bool                    suppressed = false;
  std::vector<Parameter>  params;
  // Free-form string properties: text, a font, a colour, a file path, a mesh
  // payload -- anything a feature needs that is not a number. Serialised
  // generically, so a feature kind that only needs params and props needs no
  // serialiser change at all.
  std::map<std::string, std::string> props;
  // Face references this feature consumes, as durable generative names.
  std::vector<ElementKey> refs;
  // Set after a recompute so the UI can flag a reference that degraded.
  Confidence              lastResolve = Confidence::Exact;
  // The features whose faces this one's references came to rest on at the
  // last rebuild -- for an edge, the makers of the faces it lies between.
  // Worked out, not saved: it is what "built on" means when one is deleted
  // or moved in the timeline.
  std::vector<FeatureId>  uses;
  std::string             error;

  // Sketch features own their 2D geometry. The solid features that consume
  // it refer to the sketch BY FEATURE ID, so editing a dimension and
  // recomputing rebuilds the pad from the new profile automatically.
  std::shared_ptr<sketch::Sketch> sketch;
  FeatureId                       profileOf = 0;   // Pad -> its Sketch feature

  // Where a Sketch feature lives in space. Stored on the FEATURE, not implied
  // at pad time: recompute used to call profilesOf() with a default gp_Pln(),
  // so a sketch drawn on any other plane solved and rendered correctly and
  // then built its solid on global XY anyway.
  //
  // `planeFace`, when it resolves, wins over the stored numbers: the sketch
  // then follows the face it was drawn on when the model changes, which is
  // the whole point of the identity layer. A Lost reference is reported, not
  // silently replaced by XY.
  // Axis or direction a transform feature works along. Reused by Revolve,
  // Mirror and both patterns rather than one set of names each.
  gp_Pnt   axisOrigin {0, 0, 0};
  gp_Dir   axisDir    {0, 0, 1};
  // Sketch features a Loft consumes, in order.
  std::vector<FeatureId> profiles;

  gp_Pnt   planeOrigin {0, 0, 0};
  gp_Dir   planeNormal {0, 0, 1};
  gp_Dir   planeXDir   {1, 0, 0};
  ElementKey planeFace;
  bool       hasPlaneFace = false;

  double p(const std::string& n, double dflt = 0) const;
  void   setP(const std::string& n, double v);
};

struct RecomputeReport {
  bool        ok = false;
  std::size_t rebuiltFrom = 0;      // index of the first feature re-run
  std::string error;
  FeatureId   failedAt = 0;
  int         ambiguousRefs = 0;
  int         lostRefs = 0;
};

class Document {
public:
  Document();
  // A copy is a design of its own. Its sketches are copies of the drawings,
  // not the same drawings held twice: shared, drawing or undoing in one
  // document changed the other. (Every data member is copied by hand in
  // Document.cpp: a member added here has to be added there.)
  Document(const Document& other);
  Document& operator=(const Document& other);
  Document(Document&&) = default;
  Document& operator=(Document&&) = default;

  // --- feature graph -----------------------------------------------------
  FeatureId addBox(double dx, double dy, double dz,
                   const gp_Pnt& at = gp_Pnt(0, 0, 0));
  FeatureId addCylinder(double x, double y, double z, double r, double h);
  // A cylinder along an arbitrary axis, which is what a hole on a side face
  // needs. Same FeatureKind: the direction lives in the feature's axisDir, so
  // no new kind and no file-format change.
  FeatureId addCylinderAlong(const gp_Pnt& base, const gp_Dir& along,
                             double r, double h);
  FeatureId addCut(FeatureId tool);
  FeatureId addFuse(FeatureId tool);
  FeatureId addFillet(double radius);

  // Fillet / chamfer the cells the user picked, by durable name.
  //
  // `picks` are EDGE keys or FACE keys and are stored as given: a face pick
  // stays a face pick, and is expanded into that face's edges at recompute
  // time against whatever the body looks like then. Nothing here ever writes
  // an ordinal into the document.
  //
  // `tangentChain` pulls in the tangentially continuous chain each picked
  // edge belongs to. Default on, as in Fusion.
  FeatureId addFilletByKeys(const std::vector<ElementKey>& picks, double radius,
                            bool tangentChain = true);
  FeatureId addChamfer(const std::vector<ElementKey>& picks, double distance,
                       bool tangentChain = true);

  FeatureId addOffsetFace(const ElementKey& face, double dist);

  // A sketch feature. The returned pointer stays valid for the document's
  // lifetime; edit it, then recompute.
  FeatureId addSketch();
  sketch::Sketch* sketchOf(FeatureId id);

  // Place a sketch on an explicit plane, or on a face of the current body.
  bool setSketchPlane(FeatureId sketchFeature, const gp_Pnt& origin,
                      const gp_Dir& normal, const gp_Dir& xdir);
  bool setSketchPlaneOnFace(FeatureId sketchFeature, const ElementKey& face);
  gp_Pln sketchPlane(FeatureId sketchFeature) const;

  // Extrude a sketch feature's profile. op: 0 = new body, 1 = fuse, 2 = cut.
  FeatureId addPad(FeatureId sketchFeature, double height, int op = 1);
  // Extrude with Fusion's extent options: 0 distance, 1 symmetric, 2 two
  // sides (with `second` the other way), 3 all. `profileIndex` < 0 means every
  // closed profile in the sketch, which is what a user with two loops means.
  // Extrude FACES of the body along their own normals: Fusion's Extrude with
  // a face picked instead of a sketch profile.
  FeatureId addFaceExtrude(const std::vector<ElementKey>& faces, double height, int op,
                           int extent = 0, double second = 0);
  FeatureId addPadEx(FeatureId sketchFeature, double height, int op,
                     int extent, double second = 0, int profileIndex = -1);

  // Revolve a sketch profile about an axis through `origin` along `dir`.
  FeatureId addRevolve(FeatureId sketchFeature, const gp_Pnt& origin,
                       const gp_Dir& dir, double angle, int op = 1);
  // Loft through the profiles of several sketch features, in order.
  FeatureId addLoft(const std::vector<FeatureId>& sketchFeatures);
  // Mirror the current body about a plane, or about a picked planar face.
  FeatureId addMirror(const gp_Pnt& origin, const gp_Dir& normal);
  FeatureId addMirrorOnFace(const ElementKey& face);
  FeatureId addLinearPattern(const gp_Dir& dir, double step, int count);
  FeatureId addCircularPattern(const gp_Pnt& origin, const gp_Dir& axis,
                               int count, double angleSpan);
  FeatureId addShell(const std::vector<ElementKey>& openFaces, double thickness);

  // Translate the body. A history feature rather than an edit to the shape, so
  // it can be rolled back, reordered and re-dimensioned like anything else --
  // and so the faces it produces stay named after the faces they came from.
  // `keepOriginal` fuses the moved copy back with the original, which is
  // Fusion's Move/Copy with Create Copy ticked.
  FeatureId addMove(double dx, double dy, double dz, bool keepOriginal = false);

  // --- primitives ---------------------------------------------------------
  //
  // Each takes an `op`: 0 new body, 1 join, 2 cut, 3 intersect. When it is not
  // "new body" the primitive is added AND a boolean against what came before,
  // as two features -- which is what makes both of them editable afterwards.
  FeatureId addBoxAt(double x, double y, double z,
                     double dx, double dy, double dz, int op = 0);
  FeatureId addCylinderOp(const gp_Pnt& base, const gp_Dir& axis,
                          double r, double h, int op = 0);
  FeatureId addSphere(const gp_Pnt& centre, double r, int op = 0);
  FeatureId addTorus(const gp_Pnt& centre, double ring, double tube, int op = 0);
  FeatureId addCone(const gp_Pnt& base, double r1, double r2, double h, int op = 0);
  FeatureId addWedge(double dx, double dy, double dz, double topX, int op = 0);

  // --- more modify operations ---------------------------------------------
  // Draft tapers the picked faces about a neutral plane -- the operation every
  // moulded part needs and no amount of sketching substitutes for.
  FeatureId addDraft(const std::vector<ElementKey>& faces, double angleRad,
                     const gp_Dir& pullDir);
  // Uniform or per-axis scaling. Non-uniform is a GTransform, which is why it
  // is a different call from Move.
  FeatureId addScale(double sx, double sy, double sz);
  // Cut the body with a plane and keep one side, or both as separate bodies.
  FeatureId addSplitBody(const gp_Pnt& on, const gp_Dir& normal, bool keepBoth);
  // Offset every face outward, giving a thicker solid.
  FeatureId addThicken(double thickness);
  // Boolean intersection with a tool feature.
  FeatureId addIntersect(FeatureId tool);

  // --- swept features -----------------------------------------------------
  // Sweep takes a profile sketch and a PATH sketch; the path may be open,
  // which is why it comes from pathOf() rather than from profilesOf().
  FeatureId addSweep(FeatureId profileSketch, FeatureId pathSketch,
                     bool frenet = false, int op = 1);
  // The same along a path picked from the BODY: edges of it that join end to
  // end, or ONE face, whose outer boundary is then the path -- all the way
  // round -- and which guides the sweep, so the profile keeps its attitude to
  // the face. Kept as element keys: the first props "pathRefs" of the refs
  // (a guide surface, when one is picked as well, is the ref after them),
  // with no path sketch -- profiles[1] is 0. So the sweep follows the body
  // when the body changes, and says so when an edge of its path is gone.
  FeatureId addSweepAlong(FeatureId profileSketch, const std::vector<ElementKey>& path,
                          bool frenet = false, int op = 1);
  FeatureId addCoil(const gp_Pnt& centre, const gp_Dir& axis, double r,
                    double pitch, double turns, double wireRadius, int op = 0);
  FeatureId addPipe(FeatureId pathSketch, double outer, double inner, int op = 1);

  // --- construction geometry ----------------------------------------------
  //
  // An offset plane is the single most-used datum in CAD: it is how you sketch
  // somewhere that is not already a face. `fromFace` anchors the offset to a
  // face by durable key, so the plane follows the model instead of floating at
  // a fixed height once the model changes.
  FeatureId addOffsetPlane(const ElementKey& fromFace, double distance);
  FeatureId addOffsetPlaneAt(const gp_Pnt& origin, const gp_Dir& normal,
                             double distance);
  FeatureId addAnglePlane(const gp_Pnt& origin, const gp_Dir& edgeDir,
                          const gp_Dir& refNormal, double angleRad);
  FeatureId addMidplane(const gp_Pnt& a, const gp_Pnt& b, const gp_Dir& normal);
  FeatureId addConstructionAxis(const gp_Pnt& origin, const gp_Dir& dir);
  FeatureId addConstructionPoint(const gp_Pnt& at);

  // Every datum currently in the document, resolved against the live body.
  std::vector<Datum> datums() const;

  // --- holes ---------------------------------------------------------------
  // Placed on a planar face, drilled along its inward normal. `type` is
  // 0 simple, 1 counterbore, 2 countersink. `depth` <= 0 means through-all.
  enum class HoleType { Simple = 0, Counterbore = 1, Countersink = 2, Counterdrill = 3 };
  // --- body-level modelling ------------------------------------------------
  // Bodies are named by the feature that made them (BodyInfo::id). A feature
  // with props "bodies" set to such ids acts on those bodies only: Move,
  // Scale, Mirror, the patterns and Thicken. Empty means every body.
  static std::vector<FeatureId> idList(const std::string& csv);
  static std::string idList(const std::vector<FeatureId>& ids);
  void setTargetBodies(FeatureId feature, const std::vector<FeatureId>& bodies);
  // op 0 join, 1 cut, 2 intersect. With keepTools the tool bodies stay.
  FeatureId addCombine(FeatureId target, const std::vector<FeatureId>& tools, int op, bool keepTools);
  FeatureId addRemoveBodies(const std::vector<FeatureId>& bodies);
  FeatureId addDeleteFaces(const std::vector<ElementKey>& faces);
  // Split `faces` where the tool crosses them: a face (toolFace), or a plane.
  FeatureId addSplitFaces(const std::vector<ElementKey>& faces, const ElementKey& toolFace,
                          const gp_Pnt& planeAt = gp_Pnt(), const gp_Dir& planeNormal = gp_Dir(0, 0, 1));
  // type 0 constant r, 1 chord length r, 2 variable r -> r2.
  FeatureId addFilletEx(const std::vector<ElementKey>& picks, int type, double r, double r2, bool chain);
  // type 0 equal distance, 1 two distances (d, d2), 2 distance and angle.
  FeatureId addChamferEx(const std::vector<ElementKey>& picks, int type, double d, double d2,
                         double angleRad, bool flip, bool chain);
  // Translate, then rotate by `angleRad` about `axis` through `pivot`.
  FeatureId addMoveEx(const gp_Vec& delta, const gp_Dir& axis, const gp_Pnt& pivot, double angleRad,
                      bool copy, const std::vector<FeatureId>& bodies = {});
  // Split bodies by a face of the model (toolFace) instead of a plane.
  FeatureId addSplitBodyByFace(const ElementKey& toolFace, bool keepBoth);
  // Which body (BodyInfo::id) each solid of `b` belongs to.
  std::vector<std::pair<FeatureId, TopoDS_Shape>> bodyParts(const Body& b) const;

  // Holes at sketch points. `spec` as Features' HoleSpec; flip drills along
  // the sketch normal instead of against it.
  FeatureId addPointHoles(FeatureId sketch, const std::vector<std::uint64_t>& points, int type, double dia,
                          double depth, double headDia, double headDepth, double sinkRad, double tipRad, bool flip);
  FeatureId addEmboss(FeatureId sketch, const std::vector<int>& profiles, const ElementKey& face, double depth,
                      bool deboss);
  // `separate`: each curve is its own wall (Web) rather than one chain (Rib).
  FeatureId addRib(FeatureId sketch, const std::vector<std::uint64_t>& curves, double thickness, int side,
                   bool separate);
  FeatureId addThread(const ElementKey& cylFace, double pitch, double length, bool rightHand, bool modeled,
                      const std::string& designation);

  // type 0 rectangular, 1 circular, 2 along a path, 3 mirror. Sources: the
  // features (mode 1) or bodies (mode 0; empty = all) to repeat. Rectangular
  // uses dir1/dir2 with count/step each (symmetric centres them); circular
  // turns about (origin, dir1) through `angle` in `count`; a path is the
  // sketch curves `pathCurves` of `pathSketch`, with spacing `step` (or the
  // whole length when `fit`), aligned to the path when `align`; a mirror
  // reflects about the plane (origin, dir1).
  struct PatternSpec {
    int type = 0, mode = 0;
    std::vector<FeatureId> sources;
    gp_Pnt origin;
    gp_Dir dir1 {1, 0, 0}, dir2 {0, 1, 0};
    int count = 3, count2 = 1;
    double step = 20, step2 = 20, angle = 2 * M_PI;
    bool symmetric = false, fit = false, align = false;
    FeatureId pathSketch = 0;
    std::vector<std::uint64_t> pathCurves;
    std::vector<int> suppressed;     // copies left out, counted from 1 in layout order
    std::vector<ElementKey> faces;   // mode 2: the faces patterned as they are
  };
  FeatureId addPattern(const PatternSpec& spec);

  // Surface bodies. type: 0 extrude, 1 revolve, 2 sweep, 3 loft, 4 patch,
  // 5 offset, 6 ruled, 7 boundary fill. What they are made from is in
  // `spec`: sketch curves, model faces/edges (refs) or bodies.
  struct SurfaceSpec {
    int type = 0;
    FeatureId sketch = 0;                    // extrude / revolve / patch / sweep profile
    std::vector<std::uint64_t> curves;
    FeatureId pathSketch = 0;                // sweep path
    std::vector<std::uint64_t> pathCurves;
    std::vector<std::pair<FeatureId, std::vector<std::uint64_t>>> sections;   // loft
    std::vector<ElementKey> refs;            // offset faces, patch/ruled edges, fill tools
    std::vector<FeatureId> bodies;           // boundary fill tools
    double distance = 10, angle = 0;         // extrude/offset/ruled distance, revolve/ruled angle
    bool symmetric = false, ruled = false, tangent = false;
    gp_Pnt origin; gp_Dir axis {0, 0, 1};    // revolve axis
    int op = 0;                              // boundary fill: 0 new body, 1 join, 2 cut, 3 intersect
  };
  FeatureId addSurface(const SurfaceSpec& spec);
  // type: 0 thicken, 1 stitch, 2 unstitch, 3 reverse normal, 4 trim (refs:
  // the face, then the tool; `at` is the side thrown away), 5 untrim,
  // 6 extend, 7 delete faces (no healing), 8 merge faces, 9 replace face
  // (refs: the solid's face, then the target).
  FeatureId addSurfaceEdit(int type, const std::vector<FeatureId>& bodies, const std::vector<ElementKey>& refs,
                           double value = 0, const gp_Pnt& at = gp_Pnt());

  // A form body from a cage (cageToText); `level` is its smoothness (2-4).
  FeatureId addForm(const std::string& cage, int level = 3);

  // `brep` is shapeToText() of the healed import; `source` names the file.
  FeatureId addImport(const std::string& brep, const std::string& source);
  // A step on mesh bodies. `op` says which (MeshSteps.hpp lists them, with
  // the props and values each reads); the mesh bodies it acts on are named by
  // BodyInfo::id in props "target" and "tools", an exact body in props "of".
  FeatureId addMesh(const std::string& op, const std::map<std::string, std::string>& props = {},
                    const std::vector<std::pair<std::string, double>>& values = {});
  // `plane`: 0 XY, 1 XZ, 2 YZ. The picture is `w` wide, its height from
  // `aspect` (height / width), its lower-left corner at (x, y) on the plane.
  FeatureId addCanvas(const std::string& imageBase64, double aspect, int plane,
                      double x, double y, double w, double angleRad, double opacity);
  // `tipAngleRad`: the drill point at the bottom of a blind hole (0 is flat).
  FeatureId addHole(const ElementKey& face, HoleType type, double diameter,
                    double depth, double headDiameter, double headDepth,
                    double sinkAngleRad, double u = 0.5, double v = 0.5, double tipAngleRad = 0);

  // Append a feature built by hand, keeping its id when it has one. The file
  // loader uses this: a document whose features were deleted or reordered has
  // ids that are not 1..n, and replaying it through the add*() calls would
  // renumber every feature and break every reference in the file.
  FeatureId addFeature(Feature f);

  // --- bodies -------------------------------------------------------------
  // The separate solids (and closed or open shells) the model is made of,
  // each named after the feature that first made it. That feature id is the
  // body's identity: it survives rebuilds, so visibility and names stick.
  struct BodyInfo {
    FeatureId   id = 0;          // the feature that made it
    std::string name;
    TopoDS_Shape shape;
    bool        solid = true;
    // A body of triangles (Body::meshes): `shape` is then the one face it is
    // drawn by, good for showing, picking and measuring and for nothing else.
    bool        mesh = false;
  };
  std::vector<BodyInfo> bodies() const;
  void setBodyName(FeatureId id, const std::string& name) { setProp("body." + std::to_string(id), name); }

  // --- parts and fits ------------------------------------------------------
  //
  // Placement is a layer, not history. A PART is a timeline step that names
  // a set of bodies; a FIT is a timeline step that relates two parts by
  // picked references, with a typed offset and angle and the motion it
  // allows. Neither changes geometry: every modelling step goes on referring
  // to the bodies where they were modelled, and body() is always as modelled.
  // After each rebuild the parts and fits that are on, up to the marker, are
  // worked out on top (Parts.hpp's solve) to give each part's placement.
  // Being steps, both can be switched off (Feature::suppressed), rolled back
  // before, reordered and edited like any other. (Implemented in Fits.cpp.)
  //
  // A part is known by its step's id, a fit by its step's id; part 0 is the
  // world: every body that is in no part, which never moves. Of two parts
  // joined to nothing else, the one earlier in the timeline stays.
  enum class FitMotion { Fixed, Slide, Turn, Both };
  struct PartInfo {
    FeatureId   id = 0;
    std::string name;
    std::vector<FeatureId> bodies;     // BodyInfo::id of each; a body is in one part only
    bool        on = false;            // not switched off, and before the marker
    std::string note;                  // a few words when something is not as asked
  };
  struct FitInfo {
    FeatureId   id = 0;
    std::string name;
    FeatureId   a = 0, b = 0;          // parts; 0 is the world. b is set against a
    FitMotion   motion = FitMotion::Fixed;
    bool        flip = false;          // face to face: b turned over onto a
    double      offset = 0;            // mm, along the reference on a
    double      angle = 0;             // radians, about it
    // [0]: the turn (radians) of Turn and Both, the slide (mm) of Slide.
    // [1]: the slide (mm) of Both.
    double      value[2] = {0, 0};     // as typed
    double      used[2] = {0, 0};      // as placed: after the limits
    bool        held[2] = {false, false};      // stopped at a limit
    bool        hasMin[2] = {false, false}, hasMax[2] = {false, false};
    double      min[2] = {0, 0}, max[2] = {0, 0};
    parts::Frame onA, onB;             // the picked references, as they are now
    bool        on = false;            // not switched off, and before the marker
    bool        placed = false;        // took part in the last rebuild's placements
    std::string note;                  // "Reference lost", "Does not fit", ...
  };
  // Nothing is rebuilt by these two; the caller wraps them in transact(), as
  // for every add*(). addPart returns 0, with the reason, when a body is not
  // there or is already in another part. addFit returns 0 when a and b are
  // the same or one of them is not a part (0, the world, is allowed for
  // either). The frames come from parts::frameAt(body(), sub, clicked, out).
  FeatureId addPart(const std::string& name, const std::vector<FeatureId>& bodies, std::string* why = nullptr);
  FeatureId addFit(FeatureId a, const parts::Frame& onA, FeatureId b, const parts::Frame& onB,
                   FitMotion motion, bool flip = false, double offset = 0, double angleRad = 0);
  // Every part and fit step in timeline order, on or not.
  std::vector<PartInfo> parts() const;
  std::vector<FitInfo>  fits() const;
  // Where each part stands, by part id, as of the last rebuild: with the fits
  // (`assembled`), or as modelled -- an empty map, every part where it was
  // built. A part not in the map has not moved.
  const parts::Placements& placements(bool assembled) const;
  const parts::Placements& placements() const { return placements(assembled()); }
  // The part a body is in (0: none, the world), among the parts that are on.
  FeatureId partOf(FeatureId body) const;
  // What to move a body's shape by to show it: its part's placement.
  gp_Trsf bodyPlacement(FeatureId body, bool assembled) const;
  // The one "Assembled / As modelled" switch (prop "assembled"; assembled
  // unless said otherwise). A note, so nothing is rebuilt; one step for Undo.
  bool assembled() const { return prop("assembled", "1") != "0"; }
  void setAssembled(bool on);
  // A fit's motion typed as a number: `which` 0 or 1 as FitInfo::value, in
  // radians or mm. One undo step; no modelling step is rebuilt. (While
  // dragging, call it inside beginPreview() and commit once at the end.)
  RecomputeReport setFitValue(FeatureId fit, int which, double value);
  RecomputeReport setFitLimits(FeatureId fit, int which, bool hasMin, double min, bool hasMax, double max);
  RecomputeReport setFitMotion(FeatureId fit, FitMotion motion);
  // Which parts run into each other where they stand, and by how much; the
  // bodies in no part count as part 0.
  std::vector<parts::Overlap> clashes(bool assembled = true, std::string* why = nullptr) const;
  // Whether the fits as a whole could be placed, and the first thing wrong.
  bool fitsOk() const { return myFits.error.empty(); }
  const std::string& fitsError() const { return myFits.error; }
  // Give a feature another name. A sketch's dimensions are known to later
  // features as <its name>_<dimension> (and, whatever it is called, as
  // Sketch<its number>_<dimension>): expressions written with the old name
  // are rewritten to the new one.
  void renameFeature(FeatureId id, const std::string& name);

  // --- user parameters ----------------------------------------------------
  //
  // Named values the whole document can use: "thickness = 3", then a sketch
  // dimension of "thickness * 2" and an extrude distance of "thickness".
  // Change the one number and everything that mentions it follows.
  const std::vector<Parameter>& userParameters() const { return myUserParams; }
  // Create or change. `expression` is a number or an expression over the
  // OTHER user parameters. Returns what is wrong with it, or empty.
  std::string setUserParameter(const std::string& name, const std::string& expression);
  bool removeUserParameter(const std::string& name);
  // Bind a feature's parameter to an expression; an empty one unbinds it and
  // leaves the current number. Returns what is wrong, or empty.
  std::string setParamExpression(FeatureId id, const std::string& param,
                                 const std::string& expression);
  // Every name an expression may use, as of the last rebuild: the user
  // parameters, and each sketch dimension as <SketchName>_<dimension>.
  const std::map<std::string, double>& variables() const { return myVars; }
  // The names among variables() that are angles (degrees), not lengths.
  const std::set<std::string>& angleVariables() const { return myAngleVars; }
  // The design's length unit: "mm", "cm", "m", "in" or "ft" (prop "units").
  // Everything is stored in mm; this is what a bare typed number means and
  // what values are shown in.
  std::string units() const { return prop("units", "mm"); }
  static double unitScale(const std::string& unit);

  // --- timeline editing ---------------------------------------------------
  // The features that consume this one: a pad its sketch, a boolean its tool,
  // a fillet a face this feature made.
  std::vector<FeatureId> dependents(FeatureId id) const;
  // Remove a feature, and with `cascade` everything that depends on it.
  // Without it, a feature that others depend on is refused.
  bool removeFeature(FeatureId id, bool cascade = true);
  // Everything built on a feature, directly or through something else that
  // is: what goes with it when it is deleted.
  std::vector<FeatureId> builtOn(FeatureId id) const;
  // What a cascading delete of `id` takes with it: what is built on it, and
  // whatever would then have no body left to act on (a Mirror of the part,
  // once the part is gone).
  std::vector<FeatureId> removedWith(FeatureId id) const;
  // Move a feature to another position in the timeline.
  // False, with the reason, when the move would put it before something it
  // is built on or after something built on it.
  bool moveFeature(FeatureId id, std::size_t toIndex, std::string* why = nullptr);
  // The features this one is built on: its sketch, its tool, the makers of
  // the faces and edges it refers to.
  std::vector<FeatureId> usedBy(FeatureId id) const;
  std::size_t indexOf(FeatureId id) const;

  // --- live preview -------------------------------------------------------
  // Apply `edit` and rebuild so the canvas can show the result, without
  // touching the undo stack. endPreview() puts the document back exactly --
  // features, sketches, ids and body. A preview that became an undo entry
  // would cost the user one Ctrl+Z per keystroke they typed.
  RecomputeReport beginPreview(const std::function<void()>& edit);
  void endPreview();
  bool previewing() const { return myInPreview; }

  // For the file loader only: the id the next feature takes, exactly.
  void setNextIdForLoad(FeatureId n) { myNextId = n; }
  // The loader's: the parameters as the file has them, worked out at the
  // rebuild that follows rather than one at a time as they are read.
  void setUserParametersForLoad(std::vector<Parameter> v) { myUserParams = std::move(v); }

  // Document-level string properties: units, named views, user parameters,
  // the sheet metal rule, body names and visibility. Part of every snapshot,
  // so they undo, and written to the file generically.
  std::map<std::string, std::string>&       props()       { return myProps; }
  const std::map<std::string, std::string>& props() const { return myProps; }
  std::string prop(const std::string& key, const std::string& dflt = {}) const;
  void setProp(const std::string& key, const std::string& value);

private:
  // Shared tail of every primitive: add the boolean, unless the caller asked
  // for a separate body.
  FeatureId finishPrimitive(FeatureId prim, int op);

public:

  Feature*       feature(FeatureId id);
  const Feature* feature(FeatureId id) const;
  // The feature that made a cell of the body: a face's own maker; for an
  // edge or vertex, the latest of the features whose faces meet there (the
  // fillet, for the edge of a fillet). 0 when it cannot be told.
  FeatureId makerOf(const ElementKey& k) const;
  const std::vector<Feature>& features() const { return myFeatures; }

  // The timeline marker. Features after it are excluded from the build.
  std::size_t marker() const { return myMarker; }
  void        setMarker(std::size_t i);

  // Drop every feature from `count` onward. Used by the UI to discard a live
  // preview without touching the undo stack -- a preview must never become an
  // undo entry, or the user presses Ctrl+Z once per keystroke they typed.
  void truncateFeatures(std::size_t count);
  // Throw the whole document away, for New Design. Keeps the id counter so a
  // stale ElementKey from the old document can never resolve against the new
  // one by coincidence.
  void clear();

  // The id the next feature will take. A file has to carry this: every
  // ElementKey names its feature by id, so an id that came back round after
  // a save/load would let a stale reference bind to a different feature.
  // Setting it only ever moves it forward, for the same reason.
  FeatureId nextId() const { return myNextId; }
  void      setNextId(FeatureId n) { if (n > myNextId) myNextId = n; }

  // --- result ------------------------------------------------------------
  const Body& body() const { return myBody; }

  // --- transactions ------------------------------------------------------
  //
  // Every mutation goes through this. `edit` may change parameters and the
  // feature list freely; if the resulting recompute fails, the document is
  // restored exactly as it was and the error is reported.
  RecomputeReport transact(const std::string& label,
                           const std::function<void()>& edit);
  // An edit to what the design NOTES and nothing else -- how a body or a
  // face looks, a material -- through setProp(). The model is as it was, so
  // nothing is rebuilt: not now, and not when the step is undone or redone.
  // (As a transact() a colour cost a rebuild of the whole design at every
  // click.) `edit` must change props only; one step for Undo.
  void transactNotes(const std::string& label, const std::function<void()>& edit);
  // Called after every edit that is committed, on any document, with its
  // label: for tests that look every result over (is every face named?) and
  // for nothing else. Empty to stop.
  static void watchEdits(std::function<void(const Document&, const std::string&)> each);

  // The first entry is the design as it began: there is nothing before it.
  bool canUndo() const { return myUndoAt > 1; }
  bool canRedo() const { return myUndoAt < myUndo.size(); }
  std::string undoLabel() const;
  std::string redoLabel() const;
  void undo();
  void redo();

  // --- recompute ---------------------------------------------------------
  // `rebaseline` false for a passing state that is not the document's --
  // the model rolled back while one of its sketches is open: undo must come
  // back to the document as it was, not to that.
  RecomputeReport recompute(bool rebaseline = true);
  // Bumped by every rebuild: a cheap way to tell that something changed.
  std::uint64_t revision() const { return myRevision; }

  // --- a rebuild as it runs ------------------------------------------------
  //
  // Two hooks, for an application that keeps its window alive while a long
  // rebuild runs. Neither is needed: with nothing set a rebuild runs where it
  // is asked for and says nothing, as it always did. Both are the process's,
  // not one document's (as watchEdits is): a copy of a design is built the
  // same way as the design.
  //
  // What a rebuild says of itself as it goes. Begin and End come on the
  // thread that asked for the rebuild, before the first step and after the
  // last; StepBegin and StepEnd on the thread the steps are built on, which
  // with a runner is not the same one. So what is done with them has to be
  // safe from any thread, and quick: it is called for every step of every
  // preview. It must not touch the document.
  struct BuildEvent {
    enum Kind { Begin, StepBegin, StepEnd, End };
    Kind            kind = Begin;
    const Document* doc = nullptr;
    // Begin: the first step that is built (those before it are kept from the
    // last rebuild). StepBegin, StepEnd: the step. End: where it stopped --
    // `upTo` when every step was built.
    std::size_t     index = 0;
    std::size_t     upTo = 0;       // one past the last step to build (the marker)
    FeatureId       id = 0;         // the step's; 0 for Begin and End
    bool            viaRunner = false;
  };
  static void watchBuild(std::function<void(const BuildEvent&)> each);
  // What the steps of a rebuild are run through: handed the job, it returns
  // when the job has been run to its end, on whatever thread it likes. (An
  // application runs it on a worker and keeps its window painted meanwhile.)
  // Used only for a rebuild expected to be slow: the steps about to be built
  // took `slowMs` or more between them the last time each was built, or it
  // is not known how long many of them take; a quick one -- a preview is
  // rebuilt many times a second -- is run where it is asked for. A `slowMs`
  // of 0 or less sends every rebuild through it. An empty runner: none.
  // Whatever the job throws is thrown from recompute() on the caller's
  // thread, as if it had run there.
  using BuildRunner = std::function<void(const std::function<void()>& job)>;
  static void setBuildRunner(BuildRunner runner, double slowMs = 60.0);
  // A rebuild is running, on this thread or another. While it is, nothing
  // else may read or change any document: recompute(), transact(),
  // transactNotes(), beginPreview(), endPreview(), undo() and redo() refuse
  // (and say so on stderr) rather than start a second one inside the first.
  static bool building();
  // How long a step took the last time it was built, in milliseconds; less
  // than 0 when it has not been built in this session.
  double stepBuildMs(FeatureId id) const;
  // Whether the last rebuild of this document went through the runner.
  bool lastBuildViaRunner() const { return myViaRunner; }
  // For tests: every step built sleeps this long first (also the environment's
  // FACECAD_TEST_SLOW_STEP_MS), so a rebuild takes a known, long time.
  static void setSlowStepForTests(int ms);

private:
  static std::function<void(const Document&, const std::string&)> gAfterEdit;
  struct Snapshot {
    std::string           label;
    std::vector<Feature>  features;
    std::size_t           marker;
    FeatureId             nextId;
    std::map<std::string, std::string> props;
    std::vector<Parameter> userParams;
    // What each sketch CONTAINED. A Feature holds its sketch by pointer, so
    // copying the feature list copies the pointer and not the drawing -- and
    // an undo that restores the list would restore nothing.
    std::vector<std::pair<FeatureId, sketch::Sketch::State>> sketches;
    // The names and their values as the last rebuild left them: a preview or
    // a refused edit must not leave its own behind.
    std::map<std::string, double> vars;
    std::set<std::string>         angleVars;
    // This state differs from the one before it in its notes (props) alone:
    // stepping between the two needs nothing rebuilt (transactNotes).
    bool                          notesOnly = false;
  };

  Snapshot capture(const std::string& label) const;
  void     restore(const Snapshot& s);

  std::vector<Feature> myFeatures;
  Body                 myBody;
  std::size_t          myMarker = 0;   // 0 == end (all features active)
  FeatureId            myNextId = 1;
  std::map<std::string, std::string> myProps;
  std::set<std::string> myAngleVars;
  std::uint64_t myRevision = 0;
  std::vector<Parameter> myUserParams;
  std::map<std::string, double> myVars;
  bool                 myInPreview = false;
  // --- what the last rebuild worked out, step by step ----------------------
  //
  // A rebuild used to start at the first step every time, so a preview of
  // one new step at the end of a long timeline built every thread and every
  // letter before it again -- at every pause of the cursor. Now each step's
  // INPUTS are fingerprinted (BuildCache::sig), and the state of the rebuild
  // just before each step is kept (BuildCache::before); a rebuild starts at
  // the first step whose fingerprint -- or that of any step before it -- is
  // not what it was, from the state kept for that point. Everything from
  // there on is built as it always was. FACECAD_NO_BUILD_CACHE=1 turns this
  // off; FACECAD_CHECK_BUILD_CACHE=1 builds every design both ways and says
  // (on stderr) when they differ.
  struct StepState {
    Body cur;
    std::vector<std::pair<FeatureId, Body>> pool;
    std::map<std::string, double> vars;
    std::set<std::string> sketchNames;
    std::set<std::string> angleVars;
  };
  struct BuildCache {
    std::size_t              global = 0;     // of what every step reads: units, the user's parameters
    std::vector<std::size_t> sig;            // per step built
    std::vector<StepState>   before;         // before[i]: the state step i starts from; one more at the end
    std::map<FeatureId, Body> stateBefore, stateAfter;
  };
  BuildCache           myCache;
  // How long each step took the last time it was built (ms), by its id.
  // Beside the cache, not in it: it outlives the cache being thrown away,
  // and is what says whether the next rebuild is worth a runner.
  std::map<FeatureId, double> myStepMs;
  bool                 myViaRunner = false;
  bool wantsRunner(std::size_t from, std::size_t upTo) const;
  // One step being built: it says so as it starts and ends, and times it.
  friend struct BuildStep;
  // What the parts and fits come to, worked out after every rebuild from the
  // steps up to the marker and the body as it then is. Beside the body, not
  // part of any step's state: a fit changes nothing a later step is built
  // from.
  struct FitState {
    parts::Placements placements;                                    // by part id
    std::vector<std::pair<FeatureId, std::vector<FeatureId>>> parts; // the parts that are on, and their bodies
    std::map<FeatureId, std::string> notes;                          // by part or fit id
    std::map<FeatureId, std::array<double, 2>> used;                 // by fit id: values after limits
    std::set<std::pair<FeatureId, int>> held;
    std::set<FeatureId> placed;                                      // the fits that took part
    std::map<FeatureId, std::pair<parts::Frame, parts::Frame>> frames;   // as followed
    std::string error;
  };
  FitState             myFits;
  void evaluateFits();
  std::size_t          myRebuiltFrom = 0;
  RecomputeReport recomputeFrom(bool rebaseline);
public:
  // The index of the first step the last rebuild actually ran.
  std::size_t lastRebuiltFrom() const { return myRebuiltFrom; }
private:
  Snapshot             myPreviewBase;
  Body                 myPreviewBody;
  // Evaluate the user parameters into `vars`. Returns an error, or empty.
  std::string evaluateUserParameters(std::map<std::string, double>& vars);

  std::vector<Snapshot> myUndo;
  std::size_t           myUndoAt = 0;
  // Set while transact() is running, so a successful recompute triggered
  // from OUTSIDE a transaction can re-baseline the undo stack instead of
  // leaving it pointing at a state that no longer exists.
  bool                  myInTransaction = false;
};

}  // namespace fc
