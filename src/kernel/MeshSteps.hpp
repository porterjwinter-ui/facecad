// Mesh bodies in the design: what a FeatureKind::Mesh step does at a rebuild.
//
// A mesh body is a mesh::TriMesh kept beside the exact shape (Body::meshes),
// under the id of the step that first made it. Every step on one is the same
// kind of feature and says which in props "op":
//
//   file        the mesh in props "mesh" (meshToText), read from props
//               "source". Values: unit (mm for each of the file's units),
//               flip (the file's Y is up), centre, ground.
//   tessellate  the exact body in props "bodies" as triangles. Values:
//               deviation (mm), angle (radians), longest (edge, 0: any),
//               keep (the exact body stays).
//
// and, on the mesh body in props "target":
//
//   repair      join (mm), fill, widest (hole, 0: all), smallest (piece, 0: all)
//   reduce      mode (0 count, 1 share, 2 tolerance), count, share,
//               tolerance (mm), crease (radians)
//   remesh      edge (mm), passes, sharp (radians)
//   smooth      passes; props "groups": only inside those face groups
//   cut         the feature's planeOrigin and planeNormal, moved by offset;
//               keep (0 behind the plane, 1 in front, 2 both, 3 all of it,
//               scored along the plane), cap
//   shell       thickness (mm; inward, outward when negative)
//   combine     props "tools"; how (0 join, 1 cut, 2 common, 3 merge), keep
//   separate    by (0 pieces, 1 face groups)
//   reverse     props "groups": those only, else the whole mesh
//   scale       sx, sy, sz about ox, oy, oz
//   move        dx, dy, dz, then angle about the feature's axisDir through
//               ox, oy, oz; copy
//   groups      angle (radians): face groups found by how sharply it bends
//   erase       props "groups" taken out; fill
//   solid       an exact body from it: merge (flat groups one face each),
//               keep (the mesh stays)
//
// A step that makes a second body (the far side of a cut, a copy, the pieces
// after the first) names it by its own id, as an exact feature would.
#pragma once

#include "Document.hpp"
#include "MeshOps.hpp"

#include <functional>
#include <string>

namespace fc {

// What a step needs of the rebuild it runs in, and hands back to it.
struct MeshStepIO {
  // The exact body of that id as it stands; null when there is none.
  std::function<TopoDS_Shape(FeatureId)> exactBody;
  Body      made;         // out: the exact body a mesh was turned into
  FeatureId taken = 0;    // out: the exact body that became a mesh and is not kept
};

// One step run on the mesh bodies as they stand at its place in the timeline.
// Returns what is wrong in a few words, or nothing.
std::string runMeshStep(const Feature& f, MeshParts& meshes, MeshStepIO& io);

// A mesh with the faces it is drawn by.
MeshPart meshPart(mesh::TriMesh m);

// A mesh as the text a design keeps it in, and back: every point to the last
// digit, and the face groups.
std::string meshToText(const mesh::TriMesh& m);
bool meshFromText(const std::string& text, mesh::TriMesh& out);

// "1,204": a count as it is said in the status line.
std::string countText(long long n);

}  // namespace fc
