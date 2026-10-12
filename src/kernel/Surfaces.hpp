// Surface modelling: bodies that are open shells or faces rather than
// solids, and the tools that make and edit them.
#pragma once

#include "Identity.hpp"
#include "Sketch.hpp"

#include <TopoDS_Shape.hxx>
#include <TopoDS_Wire.hxx>
#include <gp_Ax1.hxx>
#include <gp_Pln.hxx>
#include <gp_Vec.hxx>
#include <vector>

namespace fc {

// The chosen curves of a sketch as wires in model space: chains of lines,
// arcs and splines, and each circle (or ellipse) a wire of its own.
std::vector<TopoDS_Wire> sketchWires(const sketch::Sketch& s, const gp_Pln& plane,
                                     const std::vector<sketch::EntityId>& ids);

// A face a surface feature made and a number for what made it: which curve
// of which wire it was swept from, which picked face it is an offset of.
using SurfaceRoles = std::vector<std::pair<TopoDS_Shape, std::uint64_t>>;

// The faces named by those numbers -- which hold when the feature is resized
// or moved -- and, for any face without one, from its own geometry.
Body namedSurface(FeatureId id, const TopoDS_Shape& shape, const SurfaceRoles& roles = {});

// Each of these fills `roles`, when given, for the faces it makes.
TopoDS_Shape surfaceExtrude(const std::vector<TopoDS_Wire>& wires, const gp_Vec& along, bool symmetric, SurfaceRoles* roles = nullptr);
TopoDS_Shape surfaceRevolve(const std::vector<TopoDS_Wire>& wires, const gp_Ax1& axis, double angle, SurfaceRoles* roles = nullptr);
TopoDS_Shape surfaceSweep(const TopoDS_Wire& profile, const TopoDS_Wire& path, SurfaceRoles* roles = nullptr);
TopoDS_Shape surfaceLoft(const std::vector<TopoDS_Wire>& sections, bool ruled, SurfaceRoles* roles = nullptr);
// A face spanning a closed boundary: flat when it is planar, a filling
// surface through it otherwise.
TopoDS_Shape surfacePatch(const std::vector<TopoDS_Shape>& boundaryEdges, SurfaceRoles* roles = nullptr);
// Faces offset as a surface (not a solid) by `distance`.
TopoDS_Shape surfaceOffset(const std::vector<TopoDS_Shape>& faces, double distance, SurfaceRoles* roles = nullptr);
// Ruled faces from edges, along the adjacent face's normal (or its tangent
// when `tangent`), `distance` long, tilted by `angle`.
TopoDS_Shape surfaceRuled(const TopoDS_Shape& body, const std::vector<TopoDS_Shape>& edges, double distance,
                          double angle, bool tangent, SurfaceRoles* roles = nullptr);
// Sew faces into shells, and shells that close into solids.
TopoDS_Shape stitch(const std::vector<TopoDS_Shape>& parts, double tolerance);
// A face with its holes removed (Untrim).
TopoDS_Shape untrimFace(const TopoDS_Shape& face);
// A face grown past its edges by `distance` (in every direction).
TopoDS_Shape extendFace(const TopoDS_Shape& face, double distance);
// A surface split by `tool`: the largest piece kept (or the smallest
// thrown away), or, given a point, the piece nearest it thrown away.
TopoDS_Shape trimSurface(const TopoDS_Shape& surface, const TopoDS_Shape& tool, int keep, const gp_Pnt& discardNear = gp_Pnt());
// The closed cells the tools enclose, as solids (Boundary Fill).
std::vector<TopoDS_Shape> boundaryCells(const std::vector<TopoDS_Shape>& tools);
// A face of a solid pushed or pulled until it lies on `target` (Replace Face).
TopoDS_Shape replaceFace(const TopoDS_Shape& solid, const TopoDS_Shape& face, const TopoDS_Shape& target);

}  // namespace fc
