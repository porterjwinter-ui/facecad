#include "Measure.hpp"
#include "Identity.hpp"
#include "Units.hpp"

#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <BRepGProp.hxx>
#include <BRep_Tool.hxx>
#include <GProp_GProps.hxx>
#include <TopoDS.hxx>

#include <cmath>

namespace {

QString mm(double v)  { return units::len(v); }
QString mm2(double v) { return units::area(v); }
QString deg(double r) { return QString::number(r * 180.0 / M_PI, 'f', 3) + "°"; }

const char* surfaceWord(GeomAbs_SurfaceType t) {
  switch (t) {
    case GeomAbs_Plane:    return "plane";
    case GeomAbs_Cylinder: return "cylinder";
    case GeomAbs_Cone:     return "cone";
    case GeomAbs_Sphere:   return "sphere";
    case GeomAbs_Torus:    return "torus";
    default:               return "surface";
  }
}

Measurement oneShape(const TopoDS_Shape& s) {
  Measurement m;
  try {
    if (s.ShapeType() == TopAbs_FACE) {
      BRepAdaptor_Surface sa(TopoDS::Face(s));
      const GProp_GProps g = fc::measuredArea(s);
      switch (sa.GetType()) {
        case GeomAbs_Cylinder: {
          const double r = sa.Cylinder().Radius();
          m.kind = "Cylindrical face";
          m.text = QString("radius %1, diameter %2, area %3")
                     .arg(mm(r), mm(2 * r), mm2(g.Mass()));
          m.value = r;
          break;
        }
        case GeomAbs_Sphere: {
          const double r = sa.Sphere().Radius();
          m.kind = "Spherical face";
          m.text = QString("radius %1, area %2").arg(mm(r), mm2(g.Mass()));
          m.value = r;
          break;
        }
        default:
          m.kind = QString("Face (%1)").arg(surfaceWord(sa.GetType()));
          m.text = QString("area %1").arg(mm2(g.Mass()));
          m.value = g.Mass();
          break;
      }
      m.ok = true;
      return m;
    }
    if (s.ShapeType() == TopAbs_EDGE) {
      BRepAdaptor_Curve ca(TopoDS::Edge(s));
      GProp_GProps g;
      BRepGProp::LinearProperties(s, g);
      if (ca.GetType() == GeomAbs_Circle) {
        const double r = ca.Circle().Radius();
        m.kind = "Circular edge";
        m.text = QString("radius %1, diameter %2, length %3")
                   .arg(mm(r), mm(2 * r), mm(g.Mass()));
        m.value = r;
      } else {
        m.kind = "Edge";
        m.text = QString("length %1").arg(mm(g.Mass()));
        m.value = g.Mass();
      }
      m.ok = true;
      return m;
    }
    if (s.ShapeType() == TopAbs_VERTEX) {
      const gp_Pnt p = BRep_Tool::Pnt(TopoDS::Vertex(s));
      m.kind = "Vertex";
      m.text = QString("(%1, %2, %3)")
                 .arg(p.X(), 0, 'f', 3).arg(p.Y(), 0, 'f', 3).arg(p.Z(), 0, 'f', 3);
      m.ok = true;
      return m;
    }
    const GProp_GProps g = fc::measuredVolume(s);
    m.kind = "Body";
    m.text = QString("volume %1").arg(units::volume(g.Mass()));
    m.value = g.Mass();
    m.ok = true;
  } catch (const Standard_Failure&) {}
  return m;
}

// Direction of a planar face's normal, or a linear edge's tangent. Used only
// for the angle case, where both shapes must have one.
bool directionOf(const TopoDS_Shape& s, gp_Dir& d, QString& word) {
  try {
    if (s.ShapeType() == TopAbs_FACE) {
      BRepAdaptor_Surface sa(TopoDS::Face(s));
      if (sa.GetType() != GeomAbs_Plane) return false;
      d = sa.Plane().Axis().Direction();
      word = "plane";
      return true;
    }
    if (s.ShapeType() == TopAbs_EDGE) {
      BRepAdaptor_Curve ca(TopoDS::Edge(s));
      if (ca.GetType() != GeomAbs_Line) return false;
      d = ca.Line().Direction();
      word = "line";
      return true;
    }
  } catch (const Standard_Failure&) {}
  return false;
}

}  // namespace

Measurement measureShapes(const std::vector<TopoDS_Shape>& shapes) {
  Measurement m;
  if (shapes.empty()) { m.kind = "Nothing selected"; return m; }
  if (shapes.size() == 1) return oneShape(shapes.front());

  const TopoDS_Shape& a = shapes[0];
  const TopoDS_Shape& b = shapes[1];

  try {
    // Report the angle as well as the distance when both shapes have a
    // direction: for two planes the distance alone is misleading unless they
    // are parallel, and saying so is more useful than hiding it.
    gp_Dir da, db;
    QString wa, wb;
    const bool haveDirs = directionOf(a, da, wa) && directionOf(b, db, wb);

    BRepExtrema_DistShapeShape dist(a, b);
    dist.Perform();
    if (!dist.IsDone()) { m.kind = "Distance"; m.text = "could not be computed"; return m; }
    const double d = dist.Value();
    if (dist.NbSolution() > 0) {
      const gp_Pnt pa = dist.PointOnShape1(1), pb = dist.PointOnShape2(1);
      m.hasLine = true;
      m.ax = pa.X(); m.ay = pa.Y(); m.az = pa.Z();
      m.bx = pb.X(); m.by = pb.Y(); m.bz = pb.Z();
    }

    if (haveDirs) {
      double ang = da.Angle(db);
      if (ang > M_PI / 2) ang = M_PI - ang;    // report the acute angle
      const bool parallel = ang < 1e-7;
      m.kind = QString("%1 (%2 to %3)")
                 .arg(parallel ? "Distance" : "Distance and angle", wa, wb);
      m.text = parallel ? mm(d)
                        : QString("%1 apart at closest point, %2 between them")
                            .arg(mm(d), deg(ang));
      m.value = parallel ? d : ang;
      m.ok = true;
      return m;
    }

    m.kind = "Distance";
    m.text = mm(d);
    m.value = d;
    m.ok = true;
  } catch (const Standard_Failure&) {
    m.kind = "Distance";
    m.text = "could not be computed";
  }
  return m;
}
