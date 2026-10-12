// The plane a sketch is drawn on, and the 2D <-> 3D map between sketch
// parameters and model space.
//
// fc::sketch::Sketch is purely 2D and carries no placement, so the placement
// lives here, in the app. The kernel's Document::recompute calls
// profilesOf(sketch) with the DEFAULT gp_Pln, i.e. the global XY plane, so a
// pad built through Document::addPad always lands on XY no matter which
// plane was sketched on. isGlobalXY() exists so the UI can say that out loud
// instead of quietly producing a solid in the wrong place.

#pragma once

#include <TopoDS_Face.hxx>
#include <gp_Dir.hxx>
#include <gp_Pln.hxx>
#include <gp_Pnt.hxx>

#include <string>

struct SketchPlane {
  gp_Pnt      origin{0, 0, 0};
  gp_Dir      normal{0, 0, 1};
  gp_Dir      xdir{1, 0, 0};
  std::string label = "XY";

  gp_Dir ydir() const { return normal.Crossed(xdir); }
  gp_Pnt to3d(double u, double v) const;
  void   to2d(const gp_Pnt& p, double& u, double& v) const;
  gp_Pln pln() const;

  // True when this plane is the global XY plane to within tolerance, which
  // is the only case where a pad lands where it was drawn.
  bool isGlobalXY() const;

  static SketchPlane XY();
  static SketchPlane XZ();
  static SketchPlane YZ();

  // A planar face gives its own plane; anything else is refused rather than
  // approximated, because sketching on a guessed plane is worse than not
  // sketching at all.
  static bool fromFace(const TopoDS_Face& f, SketchPlane& out);
};
