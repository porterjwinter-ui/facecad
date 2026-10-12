// A model as it is seen looking straight at a sketch plane: what Project
// brings into a sketch.
//
// Every edge of the model, flattened onto the plane the way the eye flattens
// it -- a circle seen edge-on is a straight line, seen at a slant an ellipse,
// seen square-on a circle -- and the OUTLINE of every round face: the two
// sides of a cylinder seen from beside it are not edges of the model at all,
// they are where its face turns away, and without them a cylinder from the
// side is two loose lines instead of a rectangle.
#pragma once

#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Shape.hxx>
#include <gp_Ax3.hxx>

#include <string>
#include <utility>
#include <vector>

namespace fc {

struct SeenCurve {
  enum class Kind { Line, Circle, Arc, Ellipse, Spline };
  Kind   kind = Kind::Line;
  double x1 = 0, y1 = 0;        // Line: one end.  Circle, Arc, Ellipse: the centre.
  double x2 = 0, y2 = 0;        // Line: the other end.  Ellipse: a focus.
  double r = 0;                 // Circle, Arc: the radius.  Ellipse: the minor radius.
  double a0 = 0, a1 = 0;        // Arc: from a0 round to a1, counter-clockwise.
  std::vector<std::pair<double, double>> points;   // Spline: points the curve goes through, in order.
  bool   inPlane = false;       // it lies IN the plane, not merely in front of or behind it
  TopoDS_Edge edge;             // the edge of the model it is -- or, for an outline, null,
  TopoDS_Face face;             // the round face it is the outline of,
  // and which of that face's outlines, by a name that says what it is and of
  // how many: "g0/2p1/2" is the first of the face's two sides as seen, the
  // second of the two pieces of it. A sketch line that follows an outline
  // keeps this name, and when the face no longer has an outline of that name
  // -- a hole now cuts the side in two, the view has turned -- the line is
  // lost and says so, instead of quietly taking up with a different outline.
  // Empty for an edge.
  std::string outline;
};

// One edge as it is seen on the plane (its X and Y are the sketch's). False
// for an edge seen end-on, which is a point.
bool seenEdge(const TopoDS_Edge& edge, const gp_Ax3& plane, SeenCurve& out);

// The outlines of one face: where it turns away from the eye. A flat face has
// none; a cylinder, a cone or anything extruded (an ellipse or a spline pulled
// straight up) seen from beside it has its sides; a sphere its circle; a torus
// seen along its axis or square across it its rounds. (A torus at a slant and
// a free-form face have outlines too, which are not curves a sketch has, and
// are left out.)
std::vector<SeenCurve> seenOutlines(const TopoDS_Face& face, const gp_Ax3& plane);

// All of it: every edge and every outline of the shape, what coincides given
// once (the far side of a box lies exactly behind the near side), and the
// seams of round faces left out -- a seam is where a face's surface is sewn
// to itself, not an edge anybody sees.
std::vector<SeenCurve> seenFrom(const TopoDS_Shape& shape, const gp_Ax3& plane);

}  // namespace fc
