#include "SketchPlane.hpp"

#include "Features.hpp"

#include <BRepAdaptor_Surface.hxx>
#include <BRep_Tool.hxx>
#include <gp_Ax3.hxx>
#include <gp_Vec.hxx>

#include <cmath>

gp_Pnt SketchPlane::to3d(double u, double v) const {
  return origin.Translated(gp_Vec(xdir) * u + gp_Vec(ydir()) * v);
}

void SketchPlane::to2d(const gp_Pnt& p, double& u, double& v) const {
  const gp_Vec d(origin, p);
  u = d.Dot(gp_Vec(xdir));
  v = d.Dot(gp_Vec(ydir()));
}

gp_Pln SketchPlane::pln() const { return gp_Pln(gp_Ax3(origin, normal, xdir)); }

bool SketchPlane::isGlobalXY() const {
  return normal.IsParallel(gp_Dir(0, 0, 1), 1e-7)
      && std::fabs(origin.Z()) < 1e-9
      && xdir.IsParallel(gp_Dir(1, 0, 0), 1e-7);
}

SketchPlane SketchPlane::XY() { return SketchPlane{{0,0,0},{0,0,1},{1,0,0},"XY"}; }
SketchPlane SketchPlane::XZ() { return SketchPlane{{0,0,0},{0,-1,0},{1,0,0},"XZ"}; }
SketchPlane SketchPlane::YZ() { return SketchPlane{{0,0,0},{1,0,0},{0,1,0},"YZ"}; }

bool SketchPlane::fromFace(const TopoDS_Face& f, SketchPlane& out) {
  if (f.IsNull()) return false;
  // (A face a mesh body is drawn by has no surface to be flat or not.)
  TopLoc_Location where;
  if (BRep_Tool::Surface(f, where).IsNull()) return false;
  BRepAdaptor_Surface s(f, Standard_False);
  if (s.GetType() != GeomAbs_Plane) return false;
  const gp_Pln pl = fc::asItLooks(s.Plane());
  gp_Dir normal = pl.Axis().Direction();
  // A face's own orientation decides which way is "out"; sketching on the
  // back of a face is never what the user meant.
  if (f.Orientation() == TopAbs_REVERSED) normal.Reverse();
  // The plane's own frame, as the document gives a sketch on a face: not the
  // one the face's surface happens to have.
  const gp_Ax3 frame = fc::steadyFrame(normal, pl.Location());
  out.origin = frame.Location();
  out.normal = frame.Direction();
  out.xdir   = frame.XDirection();
  out.label = "face";
  return true;
}
