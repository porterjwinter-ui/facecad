// Form modelling: a quad control cage, smoothed by Catmull-Clark
// subdivision, its patches fitted as B-spline surfaces and sewn into a
// solid (or a surface, when the cage is open).
#pragma once

#include <TopoDS_Shape.hxx>
#include <gp_Pln.hxx>
#include <gp_Ax1.hxx>
#include <gp_Pnt.hxx>
#include <gp_Trsf.hxx>

#include <set>
#include <string>
#include <utility>
#include <vector>

namespace fc {

struct Cage {
  std::vector<gp_Pnt> v;
  std::vector<std::vector<int>> f;          // counter-clockwise from outside
  std::set<std::pair<int, int>> creases;    // (low, high) vertex index pairs
  std::set<int> frozen;                      // vertices no edit may move

  static std::pair<int, int> edge(int a, int b) { return a < b ? std::make_pair(a, b) : std::make_pair(b, a); }
  bool creased(int a, int b) const { return creases.count(edge(a, b)) != 0; }
  // Edges with one face only: the cage's open boundary.
  std::vector<std::pair<int, int>> boundary() const;
  bool closed() const { return boundary().empty(); }
};

std::string cageToText(const Cage& c);
bool        cageFromText(const std::string& text, Cage& out);

// Primitives, centred on `at` with Z up, divided `n` times along each side.
Cage formBox(const gp_Pnt& at, double dx, double dy, double dz, int n = 1);
Cage formPlane(const gp_Pnt& at, double dx, double dy, int n = 2);
Cage formCylinder(const gp_Pnt& at, double r, double h, int around = 8, int up = 2);
Cage formQuadball(const gp_Pnt& at, double r);
Cage formSphere(const gp_Pnt& at, double r, int around = 8, int up = 4);
Cage formTorus(const gp_Pnt& at, double ring, double tube, int around = 8, int tubeAround = 6);

// --- edits ---------------------------------------------------------------
void moveVertices(Cage& c, const std::vector<int>& verts, const gp_Trsf& t);
// The vertices a set of elements moves: verts, edge ends and face corners.
std::vector<int> verticesOf(const Cage& c, const std::vector<int>& verts,
                            const std::vector<std::pair<int, int>>& edges, const std::vector<int>& faces);
bool extrudeFaces(Cage& c, const std::vector<int>& faces, double distance);
// A new edge loop across the ring of quads that edge (a, b) belongs to, at
// fraction t along the edges it crosses.
bool insertEdgeLoop(Cage& c, int a, int b, double t = 0.5);
bool subdivideFaces(Cage& c, const std::vector<int>& faces);
bool bridgeFaces(Cage& c, int f1, int f2);
// Close the open boundary loop that edge (a, b) lies on with one face.
bool fillHole(Cage& c, int a, int b);
void setCreases(Cage& c, const std::vector<std::pair<int, int>>& edges, bool on);
bool deleteFaces(Cage& c, const std::vector<int>& faces);
// The vertices onto the plane that fits them best.
bool flatten(Cage& c, const std::vector<int>& verts);
bool weld(Cage& c, int keep, int drop);
// Mirror the cage about the plane, welding what lies on it.
bool mirrorCage(Cage& c, const gp_Pln& plane);
// Symmetry round an axis: `count` copies in all, joined where they meet.
bool circularCage(Cage& c, const gp_Ax1& axis, int count);
// A point on edge (a, b) at t: the faces either side gain a corner.
bool insertPoint(Cage& c, int a, int b, double t = 0.5);
// Each edge given support loops a fraction `t` across its faces, and laid
// between them: a bevel the smoothing keeps.
bool bevelEdges(Cage& c, const std::vector<std::pair<int, int>>& edges, double t = 0.2);
// The vertices put on the line through the two farthest apart.
bool straighten(Cage& c, const std::vector<int>& verts);
void setFrozen(Cage& c, const std::vector<int>& verts, bool on);
// Slide a chain of edges across the faces beside it: `s` from -1 to 1 is how
// far towards the next vertices on one side (+) or the other (-).
bool slideEdges(Cage& c, const std::vector<std::pair<int, int>>& edges, double s);
// Cut the cage along a chain of edges that divides it: the faces on one side
// get vertices of their own there, so the form opens.
bool unweldEdges(Cage& c, const std::vector<std::pair<int, int>>& edges);
// Move the cage so the smooth surface passes through where its vertices are
// now (frozen ones stay).
bool interpolateCage(Cage& c, int iterations = 10);
// The cage itself as a shape, each face cut into a quad per corner (as the
// smooth form is), flat: Box display.
//
// Both shapes: a closed cage gives a watertight solid for each of its pieces,
// or nothing at all (a null shape) when the patches do not close up. With
// `patches`, each face of the result and the patch it is: cage face * 64 +
// which of that face's corners.
TopoDS_Shape cageBoxShape(const Cage& c, std::vector<std::pair<TopoDS_Shape, int>>* patches = nullptr);

// The smooth shape: `level` subdivisions (2-5), each patch fitted and sewn.
TopoDS_Shape formShape(const Cage& c, int level = 3, std::vector<std::pair<TopoDS_Shape, int>>* patches = nullptr);
// The cage face each face of formShape() came from, in the same order the
// shape's faces were made.
std::vector<int> formPatchFaces(const Cage& c);

}  // namespace fc
