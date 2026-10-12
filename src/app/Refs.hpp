// Things that can be selected and are not cells of the body: a closed profile
// of a sketch, a whole sketch, an origin or construction plane.
//
// Commands take their picks as fc::ElementKey, which names a face, edge or
// vertex of the body. Rather than give every command a second kind of
// argument, the other selectable things are written into the same key with a
// tag in `parent` that no real cell ever has. That is the whole trick, and it
// is confined to this header.
#pragma once

#include "Identity.hpp"
#include <utility>

namespace refs {

inline constexpr std::uint64_t kProfileTag = 0x50524F46494C4521ull;  // "PROFILE!"
inline constexpr std::uint64_t kSketchTag  = 0x534B455443482121ull;  // "SKETCH!!"
inline constexpr std::uint64_t kPlaneTag   = 0x504C414E45212121ull;  // "PLANE!!!"

// Closed profile `index` of the sketch feature `sketch`.
inline fc::ElementKey profile(fc::FeatureId sketch, int index) {
  fc::ElementKey k;
  k.feature = sketch; k.kind = fc::Kind::Face; k.prov = fc::Provenance::Generated;
  k.seed = std::uint64_t(index); k.parent = kProfileTag;
  return k;
}
inline bool isProfile(const fc::ElementKey& k) { return k.parent == kProfileTag; }
inline int  profileIndex(const fc::ElementKey& k) { return int(k.seed); }

inline constexpr std::uint64_t kTextTag = 0x5445585421212121ull;     // "TEXT!!!!"
// A whole text of a sketch, named by the text itself (its entity id) and not
// by its letters: every letter it has, however many that comes to be once
// the word has been changed. One letter is a profile like any other.
inline fc::ElementKey text(fc::FeatureId sketch, std::uint64_t entity) {
  fc::ElementKey k;
  k.feature = sketch; k.kind = fc::Kind::Face; k.prov = fc::Provenance::Generated;
  k.seed = entity; k.parent = kTextTag;
  return k;
}
inline bool isText(const fc::ElementKey& k) { return k.parent == kTextTag; }
inline std::uint64_t textEntity(const fc::ElementKey& k) { return k.seed; }

// The whole sketch: its open curves as a path, or simply "this sketch".
inline fc::ElementKey sketch(fc::FeatureId id) {
  fc::ElementKey k;
  k.feature = id; k.kind = fc::Kind::Edge; k.prov = fc::Provenance::Generated;
  k.seed = 0; k.parent = kSketchTag;
  return k;
}
inline bool isSketch(const fc::ElementKey& k) { return k.parent == kSketchTag; }

// A plane that is not a face. feature == 0 is an origin plane, with seed
// 0 = XY, 1 = XZ, 2 = YZ; otherwise it is the construction plane made by that
// feature.
inline fc::ElementKey plane(fc::FeatureId datum, int origin = 0) {
  fc::ElementKey k;
  k.feature = datum; k.kind = fc::Kind::Face; k.prov = fc::Provenance::Primitive;
  k.seed = std::uint64_t(origin); k.parent = kPlaneTag;
  return k;
}
inline bool isPlane(const fc::ElementKey& k) { return k.parent == kPlaneTag; }

inline constexpr std::uint64_t kBodyTag = 0x424F445921212121ull;     // "BODY!!!!"
// A whole body, named by the feature that made it.
inline fc::ElementKey body(fc::FeatureId made) {
  fc::ElementKey k;
  k.feature = made; k.kind = fc::Kind::Face; k.prov = fc::Provenance::Primitive;
  k.seed = 0; k.parent = kBodyTag;
  return k;
}
inline bool isBody(const fc::ElementKey& k) { return k.parent == kBodyTag; }

inline constexpr std::uint64_t kCurveTag = 0x4355525645212121ull;     // "CURVE!!!"
// One curve of a finished sketch: a revolve axis, a sweep path, a rib.
inline fc::ElementKey curve(fc::FeatureId sketch, std::uint64_t entity) {
  fc::ElementKey k;
  k.feature = sketch; k.kind = fc::Kind::Edge; k.prov = fc::Provenance::Generated;
  k.seed = entity; k.parent = kCurveTag;
  return k;
}
inline bool isCurve(const fc::ElementKey& k) { return k.parent == kCurveTag; }

inline constexpr std::uint64_t kAxisTag = 0x4158495321212121ull;      // "AXIS!!!!"
// An axis that is not an edge: feature 0 is an origin axis (seed 0 X, 1 Y,
// 2 Z); otherwise the construction axis made by that feature.
inline fc::ElementKey axis(fc::FeatureId datum, int origin = 0) {
  fc::ElementKey k;
  k.feature = datum; k.kind = fc::Kind::Edge; k.prov = fc::Provenance::Primitive;
  k.seed = std::uint64_t(origin); k.parent = kAxisTag;
  return k;
}
inline bool isAxis(const fc::ElementKey& k) { return k.parent == kAxisTag; }

inline constexpr std::uint64_t kPointTag = 0x504F494E54212121ull;     // "POINT!!!"
// A construction point (feature 0: the origin).
inline fc::ElementKey point(fc::FeatureId datum) {
  fc::ElementKey k;
  k.feature = datum; k.kind = fc::Kind::Vertex; k.prov = fc::Provenance::Primitive;
  k.seed = 0; k.parent = kPointTag;
  return k;
}
inline bool isPoint(const fc::ElementKey& k) { return k.parent == kPointTag; }

inline constexpr std::uint64_t kFormTag = 0x464F524D21212121ull;      // "FORM!!!!"
// Elements of a form's cage: a vertex (seed = index), an edge (seed = the
// two vertex indices) or a face (seed = index), told apart by kind.
inline fc::ElementKey formVertex(fc::FeatureId form, int i) {
  fc::ElementKey k; k.feature = form; k.kind = fc::Kind::Vertex; k.prov = fc::Provenance::Primitive;
  k.seed = std::uint64_t(i); k.parent = kFormTag; return k;
}
inline fc::ElementKey formEdge(fc::FeatureId form, int a, int b) {
  if (a > b) std::swap(a, b);
  fc::ElementKey k; k.feature = form; k.kind = fc::Kind::Edge; k.prov = fc::Provenance::Primitive;
  k.seed = (std::uint64_t(std::uint32_t(a)) << 32) | std::uint32_t(b); k.parent = kFormTag; return k;
}
inline fc::ElementKey formFace(fc::FeatureId form, int i) {
  fc::ElementKey k; k.feature = form; k.kind = fc::Kind::Face; k.prov = fc::Provenance::Primitive;
  k.seed = std::uint64_t(i); k.parent = kFormTag; return k;
}
inline bool isForm(const fc::ElementKey& k) { return k.parent == kFormTag; }
inline int formEdgeA(const fc::ElementKey& k) { return int(k.seed >> 32); }
inline int formEdgeB(const fc::ElementKey& k) { return int(k.seed & 0xffffffffu); }

inline constexpr std::uint64_t kMeshTag = 0x4D45534821212121ull;      // "MESH!!!!"
// One face group of a mesh body: the body by the feature that made it, the
// group by its number in the mesh. (The mesh whole is a body like any other.)
inline fc::ElementKey meshGroup(fc::FeatureId body, int group) {
  fc::ElementKey k; k.feature = body; k.kind = fc::Kind::Face; k.prov = fc::Provenance::Primitive;
  k.seed = std::uint64_t(std::uint32_t(group)); k.parent = kMeshTag; return k;
}
inline bool isMeshGroup(const fc::ElementKey& k) { return k.parent == kMeshTag; }
inline int meshGroupOf(const fc::ElementKey& k) { return int(std::uint32_t(k.seed)); }

// A real cell of the body.
inline bool isCell(const fc::ElementKey& k) {
  return !isProfile(k) && !isText(k) && !isSketch(k) && !isPlane(k) && !isBody(k) && !isCurve(k) && !isAxis(k) &&
         !isPoint(k) && !isForm(k) && !isMeshGroup(k);
}

}  // namespace refs
