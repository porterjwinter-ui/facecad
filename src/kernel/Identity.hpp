// Persistent element identity.
//
// E4 established the constraint this design exists to satisfy: a TopoDS_Shape
// carries no identity across a rebuild. Two builds with IDENTICAL parameters
// share no TShape, so IsSame() is false and BRepTools_History -- which is
// keyed on shape identity -- returns nothing. Composing Modified/Generated
// forward works only WITHIN one build.
//
// Therefore identity must be GENERATIVE: a face is named by HOW IT WAS MADE
// (which feature, from which input, in which role), never by which shape
// object happens to represent it. The feature graph is stable across
// rebuilds even though the geometry is not, so a name derived from the graph
// is stable too.
//
// Faces are primary. Edges and vertices are DERIVED from the faces that
// bound them (Kripac): edge = sorted{FaceA,FaceB}, vertex = sorted{FaceA,
// FaceB,FaceC}. This is the inverse of FreeCAD's getContinuousEdges(), and
// it is what makes face selection the primitive rather than the emulation.

#pragma once

#include <TopoDS_Shape.hxx>
#include <GProp_GProps.hxx>
#include <TopoDS_Face.hxx>
#include <TopTools_IndexedMapOfShape.hxx>

#include <cstdint>
#include <map>
#include <memory>
#include <string>
#include <vector>

namespace fc {

using FeatureId = std::uint32_t;

namespace mesh { struct TriMesh; }

// A body of triangles: what a scan or a downloaded model is until it has been
// turned into an exact one. It has no faces, edges or corners to name -- it is
// picked, shown, hidden and named whole -- so it is kept beside the exact
// shape rather than in it, where every feature that fillets, cuts or offsets
// "the body" would trip over it.
struct MeshPart {
  std::shared_ptr<const mesh::TriMesh> mesh;   // shared: a step that does not touch it copies nothing
  // What the canvas draws and the cursor finds, made once with the mesh:
  // faces that carry the triangles and have no surface under them -- one for
  // each face group (`groups` says which group each is, in order), or one for
  // the whole mesh when it has no groups or too many to be worth a face each.
  // Nothing but drawing, picking and measuring may use it.
  TopoDS_Shape     shown;
  std::vector<int> groups;
  // What the last step to act on it came to, in a few words ("2 holes
  // filled"), and which step that was: for the status line.
  std::string      said;
  FeatureId        saidBy = 0;
};
// By the id of the feature that first made each, as exact bodies are.
using MeshParts = std::map<FeatureId, MeshPart>;

enum class Kind : std::uint8_t { Face, Edge, Vertex };

enum class Provenance : std::uint8_t {
  Primitive,  // created ex nihilo by this feature (a box face, a cylinder wall)
  Generated,  // brought into being from a lower-dim input (a fillet face from an edge)
  Modified,   // an input face that survived, possibly reshaped
  Derived,    // named by the cells that bound it (edges, vertices)
};

// How confident the resolver is. This ships in the signature from commit one
// even while it can only return Exact -- every call site's error handling
// depends on it, and it cannot be retrofitted later.
enum class Confidence : std::uint8_t { Exact, Matched, Ambiguous, Lost };

// The durable name. Structured, never a parsed string: it is encoded only at
// the file boundary. FreeCAD's runtime rfind(";:H") on an encoded name is
// where its bugs live.
struct ElementKey {
  FeatureId  feature = 0;
  Kind       kind    = Kind::Face;
  Provenance prov    = Provenance::Primitive;
  // Role within the feature. For a primitive: the canonical face ordinal the
  // feature's own API defines (box top/bottom/left/...). For Generated: the
  // ElementKey hash of the input that produced it. For Derived: a hash of the
  // sorted bounding-face keys.
  std::uint64_t seed = 0;

  // For a cell produced by a 1->N split, the hash of the key it split from.
  // Keeping it lets the resolver degrade a failed exact match into
  // "here are the N candidates" (Ambiguous) instead of "gone" (Lost).
  // Ambiguous is recoverable in one click; Lost is not.
  std::uint64_t parent = 0;

  bool operator<(const ElementKey& o) const {
    if (feature != o.feature) return feature < o.feature;
    if (kind    != o.kind)    return kind    < o.kind;
    if (prov    != o.prov)    return prov    < o.prov;
    if (seed    != o.seed)    return seed    < o.seed;
    return parent < o.parent;
  }
  bool operator==(const ElementKey& o) const {
    return feature==o.feature && kind==o.kind && prov==o.prov
        && seed==o.seed && parent==o.parent;
  }

  std::uint64_t hash() const;
  std::string   str() const;   // for files and debugging only
};

// Result of resolving a stored name against a rebuilt body.
struct Resolved {
  Confidence               conf = Confidence::Lost;
  std::vector<TopoDS_Shape> shapes;    // >1 only when Ambiguous
  TopoDS_Shape one() const { return shapes.empty() ? TopoDS_Shape() : shapes.front(); }
};

// A solid plus the identity map for its cells.
//
// There is deliberately no public constructor taking a bare TopoDS_Shape.
// Every shape-producing operation must go through a Feature, which assigns
// identity as it builds. That single chokepoint is what "built in, not added
// on" means concretely -- FreeCAD's ~30 hand-written makeElement* variants,
// each of which can silently drop the map, are the consequence of not having
// one.
class Body {
public:
  Body() = default;

  const TopoDS_Shape& shape() const { return myShape; }
  bool isNull() const { return myShape.IsNull(); }

  Resolved resolve(const ElementKey& k) const;
  bool     keyOf(const TopoDS_Shape& s, ElementKey& out) const;

  std::size_t faceCount() const;
  // Convenience for tests and status readouts.
  double      volume() const;
  std::vector<ElementKey> keys() const;

  // Human-readable dump of the map, for tests and debugging.
  std::string dump() const;

  // The mesh bodies that stand beside the exact shape at this point in the
  // timeline. They ride on the Body so that everything that keeps, restores
  // or hands on "the model as it was" -- undo, a preview, the state before a
  // step -- carries them without being told. A body made by a kernel
  // operation starts with none: the rebuild puts them back after each step.
  const MeshParts& meshes() const { return myMeshes; }
  void setMeshes(MeshParts m) { myMeshes = std::move(m); }

private:
  friend class FeatureBuilder;
  MeshParts                        myMeshes;
  TopoDS_Shape                     myShape;
  std::map<ElementKey, TopoDS_Shape> myByKey;
  std::vector<std::pair<TopoDS_Shape, ElementKey>> myByShape;  // IsSame lookup
};

// Builds a Body, assigning identity as it goes. Features use this; nothing
// else may construct a Body.
class FeatureBuilder {
public:
  explicit FeatureBuilder(FeatureId f) : myFeature(f) {}

  void setShape(const TopoDS_Shape& s) { myBody.myShape = s; }
  void bind(const ElementKey& k, const TopoDS_Shape& s);

  // Carry every cell of `prev` that survived into the new shape, using the
  // algorithm's own Modified()/IsDeleted() maps. Valid only within one build.
  template <class Algo>
  void carry(const Body& prev, Algo& algo, const TopoDS_Shape& result);

  // Assign Derived keys to every edge and vertex from the faces that bound
  // them, so edge selection falls out of face selection for free.
  void deriveLowerCells();

  const Body& body() const { return myBody; }
  // Hand over the finished body. A closed shell is turned into the solid it
  // bounds on the way out: several OCCT algorithms (local face moves among
  // them) hand back a closed SHELL, which has a volume but is not a solid, and
  // every boolean after it then treats the part as a skin.
  Body take();

private:
  FeatureId myFeature;
  Body      myBody;
};

std::uint64_t hashCombine(std::uint64_t a, std::uint64_t b);

// Volume and area as a person reading them expects: right. The kernel's
// plain integration is exact on planes, cylinders, cones, spheres and tori
// and up to one part in a hundred out on a free-form face (a loft, a sweep,
// a form, a stretched or imported part); where a shape has such faces the
// adaptive integration is used instead, which is right to a few parts in a
// million. For readouts -- not for the kernel's own "did anything change"
// checks, which need speed and not digits.
GProp_GProps measuredVolume(const TopoDS_Shape& s);
GProp_GProps measuredArea(const TopoDS_Shape& s);

// Keys as text ("feature.kind.prov.seed.parent", ';' between keys): how a
// key is kept in a string property and read back.
std::string encodeKeys(const std::vector<ElementKey>& keys);
std::vector<ElementKey> decodeKeys(const std::string& s);

// A quantized, scale-relative fingerprint of a face's geometry: surface type
// plus canonical parameters (normal direction, radius, axis) snapped to a
// grid so it is stable under small parameter changes.
//
// Used ONLY to tell apart the N pieces of a 1->N split. Never kernel
// iteration order -- that is precisely what the persistent-naming literature
// (Kripac 1997; Capoyleas/Chen/Hoffmann 1996) disqualifies, and what
// FreeCAD's ;:G0/;:G1 tiebreak actually uses.
std::uint64_t geometricDiscriminator(const TopoDS_Shape& face);

// Faces put in the order of where they are (and, in one place, of how big).
// For the last resort only: telling apart faces that nothing else tells
// apart. The order the kernel hands such faces over in is no order at all --
// it follows where they happen to sit in memory, and is different the next
// time the same design is built -- so "the first of them" has to mean
// something that does not change from one build to the next.
void sortByPlace(std::vector<TopoDS_Shape>& faces);

// The same shape -- the very same faces, edges and corners -- with the faces
// of each of its skins set down in the order of where they are. What a kernel
// algorithm makes of a shape can hang on the order its faces come in (which
// of several faces on one surface it joins first, and so which it can still
// join after), and the order a boolean leaves them in is no order at all.
TopoDS_Shape setInOrder(const TopoDS_Shape& s);

}  // namespace fc
