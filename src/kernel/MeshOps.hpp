// Triangle meshes: what a scanned part, a downloaded STL or a sculpt is before
// it is an exact body, and everything done to one while it is still triangles.
//
// A mesh here is the plainest thing that can hold one -- points, and triangles
// that name three of them -- and every operation is a plain function on it.
// Nothing in this file keeps state, and nothing but the conversions to and
// from exact shapes touches the kernel: the rest is arithmetic, so it cannot
// throw a kernel failure and has no tolerance but the ones it is given.
//
// Most operations need to know which triangles are neighbours, and triangles
// are neighbours only when they name the SAME points. A file that repeats a
// point for every triangle that uses it (every STL does) is read with its
// points already joined; anything else that may repeat points wants weld()
// first, and says nothing useful about closedness until it has had it.
#pragma once

#include "Identity.hpp"

#include <TopoDS_Shape.hxx>
#include <gp_Pln.hxx>
#include <gp_Trsf.hxx>
#include <gp_XYZ.hxx>

#include <array>
#include <cstdint>
#include <string>
#include <utility>
#include <vector>

namespace fc::mesh {

struct TriMesh {
  std::vector<gp_XYZ>             v;       // the points
  std::vector<std::array<int, 3>> t;       // each triangle: three points, counter-clockwise seen from outside
  std::vector<int>                group;   // which face each triangle belongs to: empty, or one for every triangle
  bool empty() const { return t.empty(); }
  bool grouped() const { return !t.empty() && group.size() == t.size(); }
};

// ---------------------------------------------------------- exact shapes

// A shape as one mesh. `linear` is how far a triangle may stand off the true
// surface, `angular` how far (radians) its edge may turn from it. The points
// along an edge two faces share are joined, so a solid comes out closed; the
// triangles of each face are one group, the faces numbered by where they are.
// Empty, with a reason, when the shape cannot be meshed.
TriMesh fromShape(const TopoDS_Shape& shape, double linear = 0.1, double angular = 0.5, std::string* why = nullptr);

enum class ShapeKind {
  Faceted,       // every triangle a flat face
  FlatMerged,    // every group that lies flat ONE face, with its true outline and holes; the rest triangles
  DisplayOnly,   // one face that carries the triangles and has no surface: to be looked at, not worked on
};

struct ShapeResult {
  TopoDS_Shape shape;            // null when it could not be made: `error` says why
  int          faces = 0;
  bool         solid = false;    // every piece closed, and made a solid
  bool         sound = false;    // the kernel's own checker has no complaint
  std::string  error;
};

// A mesh as a shape. Neighbouring faces share their edges from the start --
// they are built that way, not found again by nearness -- so a closed mesh is
// a solid exactly when its triangles say so. `flatTol` is how far a group may
// stray from a plane and still be one flat face, as a fraction of the mesh's
// size. A mesh without groups is grouped by flatness first.
ShapeResult toShape(const TriMesh& m, ShapeKind kind, double flatTol = 1e-6);

// The same as a body for the design, every face named: a merged face after
// its group, a triangle after its place in the mesh. Null, with a reason,
// when the result is not sound.
Body meshBody(FeatureId id, const TriMesh& m, bool mergeFlat = true, std::string* why = nullptr);

// ------------------------------------------------------------------ files

enum class Format { Unknown, STL, STLText, OBJ, PLY, PLYText, ThreeMF, OFF, GLB, USDA };

// By the file's ending. (STL and PLY mean the binary kind when writing and
// either kind when reading.)
Format formatOf(const std::string& path);

// A file's bytes as a mesh, in millimetres. GLB and USDA are written only.
bool readBytes(const std::string& bytes, Format f, TriMesh& out, std::string* why = nullptr);
bool writeBytes(const TriMesh& m, Format f, std::string& out, std::string* why = nullptr);
bool readFile(const std::string& path, TriMesh& out, std::string* why = nullptr);
bool writeFile(const std::string& path, const TriMesh& m, Format f = Format::Unknown, std::string* why = nullptr);

// A file's numbers are taken as millimetres, and written as them. For a file
// in another unit, this is the factor to give scale() after reading it -- or
// one over it, before writing. (A 3MF says its own unit and is read by it.)
enum class Unit { Millimetre, Centimetre, Metre, Inch, Foot };
double millimetresPer(Unit u);

// The two pieces of the zip container a 3MF is, for whoever else needs them:
// the checksum every entry carries, and the unpacking of a deflated entry.
std::uint32_t crc32(const std::string& bytes);
bool inflate(const std::string& packed, std::string& out);

// ---------------------------------------------------------------- measure

struct Measure {
  int    vertices = 0, triangles = 0;
  int    pieces = 0;               // parts not joined to one another by any edge
  int    openEdges = 0;            // edges with a triangle on one side only
  int    crowdedEdges = 0;         // edges more than two triangles meet at
  int    degenerate = 0;           // triangles with no area
  int    duplicateVertices = 0;    // points that sit where an earlier point sits
  int    groups = 0;               // face groups (none when the triangles are not grouped)
  bool   closed = false;           // no open edge and no crowded one
  bool   consistent = false;       // every pair of neighbours wound the same way round
  double area = 0;
  double volume = 0;               // signed: negative says the mesh is inside out
  gp_XYZ lo, hi;                   // the box it fits in
};
Measure measure(const TriMesh& m, double sameWithin = 0);

// ----------------------------------------------------------------- repair

// Each returns how many it dealt with.
int weld(TriMesh& m, double within);          // points closer than `within` become one
int dropDegenerate(TriMesh& m);               // triangles with no area
int dropDuplicates(TriMesh& m);               // triangles on the same three points as an earlier one
// Every piece wound one way, and that way outward (a closed piece inside
// another is a hollow, and is wound to face into it). Returns triangles turned.
int windOutward(TriMesh& m);
// Each hole -- a closed run of open edges -- covered with triangles. A hole
// wider than `widest` is left (0: none is). `left`, when given, receives how
// many were.
int fillHoles(TriMesh& m, double widest = 0, int* left = nullptr);
int removeSmall(TriMesh& m, double smallerThan);   // pieces whose box is smaller than this across

struct RepairOptions {
  double weldWithin = 1e-6;
  bool   fill = true;
  double widestHole = 0;           // 0: fill them all
  double smallestPiece = 0;        // 0: keep them all
};
struct RepairReport {
  int  welded = 0, degenerate = 0, duplicate = 0, turned = 0;
  int  holesFilled = 0, holesLeft = 0, piecesRemoved = 0;
  bool closed = false;
};
// All of the above, in the order that lets each help the next.
RepairReport repair(TriMesh& m, const RepairOptions& o = RepairOptions());

// ----------------------------------------------------------------- change

struct ReduceOptions {
  int    triangles = 0;       // stop at this many ...
  double ratio = 0;           // ... or at this fraction of what there are ...
  double deviation = 0;       // ... or before the surface moves by more than this
  double creaseDeg = 30;      // an edge its two faces bend at by more than this is kept sharp
};
// Fewer triangles for the same shape: edges are folded up, the cheapest first,
// where "cheap" is how far the fold moves the surface. Open edges and sharp
// creases stay where they are. Returns the number of triangles left.
int reduce(TriMesh& m, const ReduceOptions& o);

// Noise taken off without the shrinking plain averaging brings: each pass is
// a step in and a slightly larger step back out (Taubin). `out` is negative
// and a little larger than `in`. With `onlyGroups`, only points wholly inside
// those face groups move: the rest of the mesh, and the border of the groups,
// stay where they are.
void smooth(TriMesh& m, int passes = 10, double in = 0.5, double out = -0.53, bool holdOpenEdges = true,
            const std::vector<int>& onlyGroups = std::vector<int>());

void subdivideMidpoint(TriMesh& m, int times = 1);   // each triangle four, the shape unchanged
void subdivideLoop(TriMesh& m, int times = 1);       // each triangle four, the shape rounded (Loop)
// No edge longer than `longest`: every one that is, is halved, and its halves
// again, the shape unchanged. Returns the number of triangles there are then.
int splitLong(TriMesh& m, double longest);

// Triangles of one size: edges longer than `edge` by a third are split, those
// shorter by a fifth folded up, edges swapped where that evens out how many
// meet at a point, and points eased along the surface. Open edges and edges
// that bend by more than `sharpDeg` are kept.
void remesh(TriMesh& m, double edge, int passes = 5, double sharpDeg = 30);

void transform(TriMesh& m, const gp_Trsf& by);
void scale(TriMesh& m, double sx, double sy, double sz, const gp_XYZ& about = gp_XYZ(0, 0, 0));
void reverse(TriMesh& m);                            // inside out
// The triangles named, turned to face the other way. Returns how many.
int reverseTriangles(TriMesh& m, const std::vector<int>& triangles);

// The move that lays one face group of a mesh on a plane: the mesh is turned
// about the middle of that face, the shortest way, until the face looks
// against the plane's normal -- the mesh then stands on the plane, on the side
// its normal points to -- and is slid along the normal until the middle of
// the face is in the plane. With `flip` the face looks along the normal, and
// the mesh hangs behind the plane. (A face that already looks straight the
// wrong way is turned over about the plane's own X.) A group that is not
// flat goes by the mean of its triangles. Give `by` to transform().
bool alignTo(const TriMesh& m, int group, const gp_Pln& onto, bool flip, gp_Trsf& by, std::string* why = nullptr);

TriMesh join(const std::vector<TriMesh>& parts);     // several as one; their groups stay apart
std::vector<TriMesh> separate(const TriMesh& m);     // its pieces, in the order of where they are
std::vector<TriMesh> separateGroups(const TriMesh& m);   // its face groups, in the order of their numbers

// What lies BEHIND the plane -- the side its normal points away from -- with
// the cut left open or closed by a flat cap. Turn the plane over for the
// other side.
TriMesh cutByPlane(const TriMesh& m, const gp_Pln& plane, bool cap = true);
// Both sides at once.
void splitByPlane(const TriMesh& m, const gp_Pln& plane, bool cap, TriMesh& behind, TriMesh& inFront);
// Neither side taken away: the triangles the plane goes through are cut along
// it, so that the line of the cut is edges of the mesh, and it stays one mesh.
TriMesh scoreByPlane(const TriMesh& m, const gp_Pln& plane);

// A skin given thickness: a second skin `thickness` inside the first (outside
// it for a negative thickness), facing the other way, and the open edges of
// the two joined by a rim.
TriMesh thicken(const TriMesh& m, double thickness);

// Faces found by flatness: a group grows across every edge its two triangles
// bend at by less than `deg`. Returns how many groups there are.
int groupByAngle(TriMesh& m, double deg = 20);
// The triangles of one group taken out, and with `fill` the hole they leave
// covered over. Returns how many were taken out.
int deleteGroup(TriMesh& m, int group, bool fill = false);
// The same for any triangles, named by their place in the mesh.
int deleteTriangles(TriMesh& m, const std::vector<int>& triangles, bool fill = false);
// The triangles named made a group of their own, whether they hang together
// or not. Returns the new group's number, or -1 when none was named.
int makeGroup(TriMesh& m, const std::vector<int>& triangles);
// Several groups made one, under the lowest of their numbers -- when each of
// them shares an edge with another of them, so that the one group hangs
// together. Returns that number, or -1 (and changes nothing) when they do not.
int combineGroups(TriMesh& m, const std::vector<int>& groups);

// Picking triangles: each takes and gives their places in the mesh, in order.
std::vector<int> trianglesOf(const TriMesh& m, int group);
// Every triangle joined to a picked one by any run of shared edges.
std::vector<int> connectedTo(const TriMesh& m, const std::vector<int>& picked);
// The picked ones and every triangle that shares an edge with one of them.
std::vector<int> grown(const TriMesh& m, const std::vector<int>& picked);
// The picked ones less those that share an edge with a triangle not picked.
std::vector<int> shrunk(const TriMesh& m, const std::vector<int>& picked);

// ---------------------------------------------------------------- section

// One run of the line a plane cuts a mesh along.
struct Outline {
  bool closed = false;                              // comes back to its start (which is not said twice)
  std::vector<gp_XYZ> points;                       // in space
  std::vector<std::pair<double, double>> flat;      // the same, in the plane's own X and Y
};
// Round material the runs go counter-clockwise seen from the plane's normal,
// round a hole clockwise -- when the mesh is wound outward.
std::vector<Outline> section(const TriMesh& m, const gp_Pln& plane);

// A piece of an outline as a sketch would draw it.
struct FitPiece {
  enum class Kind { Line, Arc, Circle };
  Kind   kind = Kind::Line;
  double x1 = 0, y1 = 0, x2 = 0, y2 = 0;   // Line, Arc: where it starts and ends, in the order of the outline
  double cx = 0, cy = 0, r = 0;            // Arc, Circle
  double a0 = 0, a1 = 0;                   // Arc: from a0 round to a1, counter-clockwise, in radians from X
  bool   ccw = true;                       // Arc: whether the outline runs along it that way
};
// An outline as straight lines and circular arcs, none further than `within`
// from the points it stands for. A run of points is an arc only when it turns
// gently from one to the next: the four corners of a square lie on a circle
// too, and are not one.
std::vector<FitPiece> fit(const Outline& o, double within);

// ---------------------------------------------------------------- boolean

enum class BoolOp { Join, Cut, Common };
// Two closed meshes joined, one cut from the other, or what they share. Done
// as exact solids -- each mesh with its flat faces merged, the kernel's own
// operation, the result meshed again -- which is right when both convert and
// is refused, with a reason, when either does not.
TriMesh combine(const TriMesh& a, const TriMesh& b, BoolOp op, std::string* why = nullptr,
                double linear = 0.1, double angular = 0.5);

}  // namespace fc::mesh
