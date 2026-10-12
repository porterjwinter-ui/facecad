// SOLID/CONSTRUCT: the datums you hang other geometry off.
//
// Construction geometry is not a body. It has no volume, never appears in an
// export, and a Shell or a Fillet must not see it. Keeping it in the same
// feature list as solids is what makes it editable, rollable and undoable like
// everything else -- the recompute simply passes the body straight through.
#include "../CommandRegistry.hpp"
#include "CommandInputs.hpp"
#include "Frames.hpp"
#include "../Icons.hpp"
#include "../IconKit.hpp"

#include <QPainter>
#include <QPainterPath>
#include <QPolygonF>

#include "Document.hpp"

#include <gp_Dir.hxx>
#include <BRep_Tool.hxx>
#include <GeomAPI_ProjectPointOnSurf.hxx>
#include <gp_Cylinder.hxx>
#include <gp_Lin.hxx>
#include <Extrema_POnCurv.hxx>
#include <Extrema_ExtElC.hxx>
#include <IntAna_Int3Pln.hxx>
#include <IntAna_QuadQuadGeo.hxx>
#include <TopoDS.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <gp_Pnt.hxx>

#include <algorithm>

namespace cmd {
namespace {

const gp_Dir kAxis[3] = {gp_Dir(1, 0, 0), gp_Dir(0, 1, 0), gp_Dir(0, 0, 1)};
gp_Dir axisOf(const Args& a, const QString& id) {
  return kAxis[std::clamp(a.choice(id), 0, 2)];
}

}  // namespace

void registerConstructCommands() {
  // The single most-used datum in CAD: it is how you sketch somewhere that is
  // not already a face.
  {
    Def d{
      "construct.offsetplane", "Offset Plane", "Offset Plane", "",
      "A plane parallel to a face or an origin plane, at a distance.",
      {"SOLID", "CONSTRUCT", "", true},
      {sel("face", "From", Accepts::PlanarFace | Accepts::Plane, 0, 1),
       dist("d", "Offset", 20),
       when(choice("base", "Base", {"XY", "XZ", "YZ"}, "XY"), [](const Args& a) { return !a.hasPick("face"); })},
      [](BuildCtx& c) {
        // Anchored to a FACE when one was picked, so the plane follows the
        // model. An offset plane that stays put when the face it was measured
        // from moves is a plane in the wrong place.
        if (c.args.hasPick("face")) {
          const auto& k = c.args.pick("face");
          if (refs::isCell(k)) { c.doc.addOffsetPlane(k, c.args.number("d")); return true; }
          gp_Pln pl;
          if (!frames::planeOf(c.doc, c.body(), k, pl)) { c.why = "That plane cannot be used."; return false; }
          c.doc.addOffsetPlaneAt(pl.Location(), pl.Axis().Direction(), c.args.number("d"));
          return true;
        }
        static const gp_Dir kN[3] = {gp_Dir(0, 0, 1), gp_Dir(0, 1, 0), gp_Dir(1, 0, 0)};
        c.doc.addOffsetPlaneAt(gp_Pnt(0, 0, 0),
                               kN[std::clamp(c.args.choice("base"), 0, 2)],
                               c.args.number("d"));
        return true;
      },
      {},
  };
    // The distance, as an arrow off the face or plane it is measured from.
    Manipulator m;
    m.input = "d";
    m.frame = [](const fc::Document&, const fc::Body& base, const Args& a, Frame& f) {
      if (a.hasPick("face") && frames::faceFrame(base, a.pick("face"), f.origin, f.dir)) return true;
      static const gp_Dir kN[3] = {gp_Dir(0, 0, 1), gp_Dir(0, 1, 0), gp_Dir(1, 0, 0)};
      f.origin = gp_Pnt(0, 0, 0);
      f.dir = kN[std::clamp(a.choice("base"), 0, 2)];
      return true;
    };
    d.manips = {m};
    reg(std::move(d));
  }

  reg({
      "construct.angleplane", "Plane at Angle", "Plane at Angle", "",
      "A plane through an edge or axis, tilted from a plane.",
      {"SOLID", "CONSTRUCT", "", false},
      {sel("edge", "About", Accepts::Edge | Accepts::Axis | Accepts::SketchCurve, 0, 1),
       choice("about", "Axis", {"X", "Y", "Z"}, "X"),
       sel("from", "From", Accepts::PlanarFace | Accepts::Plane, 0, 1),
       choice("fromAxis", "Base", {"XY", "XZ", "YZ"}, "XY"),
       ang("angle", "Angle", 45)},
      [](BuildCtx& c) {
        static const gp_Dir kN[3] = {gp_Dir(0, 0, 1), gp_Dir(0, 1, 0), gp_Dir(1, 0, 0)};
        gp_Pnt o(0, 0, 0);
        gp_Dir about = axisOf(c.args, "about");
        if (c.args.hasPick("edge")) {
          gp_Ax1 ax;
          if (!frames::axisOf(c.doc, c.body(), c.args.pick("edge"), ax)) { c.why = "That is not a straight edge or axis."; return false; }
          o = ax.Location(); about = ax.Direction();
        }
        gp_Dir from = kN[std::clamp(c.args.choice("fromAxis"), 0, 2)];
        if (c.args.hasPick("from")) {
          gp_Pln pl;
          if (!frames::planeOf(c.doc, c.body(), c.args.pick("from"), pl)) { c.why = "That plane cannot be used."; return false; }
          from = pl.Axis().Direction();
        }
        c.doc.addAnglePlane(o, about, from, c.args.number("angle"));
        return true;
      },
      {},
  });

  reg({
      "construct.midplane", "Midplane", "Midplane", "",
      "A plane halfway between two faces or planes (or two positions).",
      {"SOLID", "CONSTRUCT", "", false},
      {sel("faces", "Faces", Accepts::PlanarFace | Accepts::Plane, 0, 2),
       choice("normal", "Normal", {"X", "Y", "Z"}, "Z"),
       pos("a", "First", 0), pos("b", "Second", 40)},
      [](BuildCtx& c) {
        const auto& picks = c.args.picks("faces");
        if (picks.size() == 2) {
          gp_Pln p1, p2;
          if (!frames::planeOf(c.doc, c.body(), picks[0], p1) || !frames::planeOf(c.doc, c.body(), picks[1], p2)) {
            c.why = "Those cannot be used as planes."; return false;
          }
          c.doc.addMidplane(p1.Location(), p2.Location(), p1.Axis().Direction());
          return true;
        }
        const gp_Dir n = axisOf(c.args, "normal");
        const double a = c.args.number("a"), b = c.args.number("b");
        c.doc.addMidplane(gp_Pnt(n.X() * a, n.Y() * a, n.Z() * a),
                          gp_Pnt(n.X() * b, n.Y() * b, n.Z() * b), n);
        return true;
      },
      {},
  });

  reg({
      "construct.tangentplane", "Tangent Plane", "Tangent Plane", "",
      "A plane touching a cylinder or cone, at an angle round it or through a point.",
      {"SOLID", "CONSTRUCT", "", false},
      {sel("face", "Face", Accepts::Face, 1, 1),
       sel("through", "Through", Accepts::Vertex | Accepts::Point | Accepts::SketchCurve, 0, 1),
       ang("angle", "Angle", 0)},
      [](BuildCtx& c) {
        const fc::Resolved r = c.body().resolve(c.args.pick("face"));
        if (r.conf == fc::Confidence::Lost || r.shapes.empty()) { c.why = "Pick a cylindrical face."; return false; }
        BRepAdaptor_Surface su(TopoDS::Face(r.one()));
        if (su.GetType() != GeomAbs_Cylinder) { c.why = "That face is not a cylinder."; return false; }
        const gp_Cylinder cy = su.Cylinder();
        gp_Vec radial(cy.Position().XDirection());
        if (c.args.hasPick("through")) {
          gp_Pnt q;
          if (!frames::pointOf(c.doc, c.body(), c.args.pick("through"), q)) { c.why = "That is not a point."; return false; }
          gp_Vec v(cy.Location(), q);
          v -= gp_Vec(cy.Axis().Direction()) * v.Dot(gp_Vec(cy.Axis().Direction()));
          if (v.Magnitude() < 1e-9) { c.why = "The point is on the axis."; return false; }
          radial = v;
        }
        radial.Rotate(cy.Axis(), c.args.number("angle"));
        const gp_Dir n(radial);
        c.doc.addOffsetPlaneAt(cy.Location().Translated(gp_Vec(n) * cy.Radius()), n, 0);
        return true;
      },
      {},
  });

  reg({
      "construct.planetangentpoint", "Plane Tangent to Face at Point", "Plane Tangent to Face at Point", "",
      "A plane touching any face at a point on it.",
      {"SOLID", "CONSTRUCT", "", false},
      {sel("face", "Face", Accepts::Face, 1, 1),
       sel("point", "Point", Accepts::Vertex | Accepts::Point | Accepts::SketchCurve, 1, 1)},
      [](BuildCtx& c) {
        gp_Pnt q;
        if (!frames::pointOf(c.doc, c.body(), c.args.pick("point"), q)) { c.why = "Pick a point."; return false; }
        const fc::Resolved r = c.body().resolve(c.args.pick("face"));
        if (r.conf == fc::Confidence::Lost || r.shapes.empty()) { c.why = "Pick a face."; return false; }
        const TopoDS_Face f = TopoDS::Face(r.one());
        // Onto the face first, so the plane touches it exactly there.
        GeomAPI_ProjectPointOnSurf pr(q, BRep_Tool::Surface(f));
        if (pr.NbPoints() > 0) q = pr.NearestPoint();
        gp_Dir n;
        if (!frames::normalAt(f, q, n)) { c.why = "No normal there."; return false; }
        c.doc.addOffsetPlaneAt(q, n, 0);
        return true;
      },
      {},
  });

  reg({
      "construct.plane3points", "Plane Through Three Points", "Plane Through Three Points", "",
      "A plane through three vertices or points.",
      {"SOLID", "CONSTRUCT", "", false},
      {sel("points", "Points", Accepts::Vertex | Accepts::Point | Accepts::SketchCurve, 3, 3)},
      [](BuildCtx& c) {
        const auto& picks = c.args.picks("points");
        if (picks.size() != 3) { c.why = "Pick three points."; return false; }
        gp_Pnt q[3];
        for (int i = 0; i < 3; ++i)
          if (!frames::pointOf(c.doc, c.body(), picks[std::size_t(i)], q[i])) { c.why = "One of those is not a point."; return false; }
        const gp_Vec n = gp_Vec(q[0], q[1]).Crossed(gp_Vec(q[0], q[2]));
        if (n.Magnitude() < 1e-9) { c.why = "The three points are in a line."; return false; }
        c.doc.addOffsetPlaneAt(q[0], gp_Dir(n), 0);
        return true;
      },
      {},
  });

  reg({
      "construct.plane2edges", "Plane Through Two Edges", "Plane Through Two Edges", "",
      "A plane containing two straight edges or lines.",
      {"SOLID", "CONSTRUCT", "", false},
      {sel("edges", "Edges", Accepts::Edge | Accepts::Axis | Accepts::SketchCurve, 2, 2)},
      [](BuildCtx& c) {
        const auto& picks = c.args.picks("edges");
        gp_Ax1 a1, a2;
        if (picks.size() != 2 || !frames::axisOf(c.doc, c.body(), picks[0], a1) ||
            !frames::axisOf(c.doc, c.body(), picks[1], a2)) { c.why = "Pick two straight edges."; return false; }
        gp_Vec n = gp_Vec(a1.Direction()).Crossed(gp_Vec(a1.Location(), a2.Location()));
        if (n.Magnitude() < 1e-9) n = gp_Vec(a1.Direction()).Crossed(gp_Vec(a2.Direction()));
        if (n.Magnitude() < 1e-9) { c.why = "Those edges do not define a plane."; return false; }
        c.doc.addOffsetPlaneAt(a1.Location(), gp_Dir(n), 0);
        return true;
      },
      {},
  });

  reg({
      "construct.planealongpath", "Plane Along Path", "Plane Along Path", "",
      "A plane across a curve or edge, part of the way along it.",
      {"SOLID", "CONSTRUCT", "", false},
      {sel("path", "Path", Accepts::Edge | Accepts::SketchCurve, 1, 1),
       ratio("at", "Along", 0.5)},
      [](BuildCtx& c) {
        gp_Pnt at; gp_Dir t;
        if (!frames::alongCurve(c.doc, c.body(), c.args.pick("path"), c.args.number("at"), at, t)) {
          c.why = "That cannot be used as a path."; return false;
        }
        c.doc.addOffsetPlaneAt(at, t, 0);
        return true;
      },
      {},
  });

  reg({
      "construct.axis", "Construction Axis", "Axis Through Two Points", "",
      "A datum axis through two points (or a position along a direction).",
      {"SOLID", "CONSTRUCT", "", false},
      {sel("points", "Points", Accepts::Vertex | Accepts::Point | Accepts::SketchCurve, 0, 2),
       pos("x", "X", 0), pos("y", "Y", 0), pos("z", "Z", 0),
       choice("dir", "Direction", {"X", "Y", "Z"}, "Z")},
      [](BuildCtx& c) {
        const auto& picks = c.args.picks("points");
        if (picks.size() == 2) {
          gp_Pnt a, b;
          if (!frames::pointOf(c.doc, c.body(), picks[0], a) || !frames::pointOf(c.doc, c.body(), picks[1], b) ||
              a.Distance(b) < 1e-9) { c.why = "Pick two different points."; return false; }
          c.doc.addConstructionAxis(a, gp_Dir(gp_Vec(a, b)));
          return true;
        }
        c.doc.addConstructionAxis(gp_Pnt(c.args.number("x"), c.args.number("y"), c.args.number("z")),
                                  axisOf(c.args, "dir"));
        return true;
      },
      {},
  });

  reg({
      "construct.axiscylinder", "Axis Through Cylinder/Cone/Torus", "Axis Through Cylinder/Cone/Torus", "",
      "The axis of a round face, or of a circular edge.",
      {"SOLID", "CONSTRUCT", "", false},
      {sel("face", "Face", Accepts::Face | Accepts::Edge, 1, 1)},
      [](BuildCtx& c) {
        const fc::Resolved r = c.body().resolve(c.args.pick("face"));
        if (r.conf == fc::Confidence::Lost || r.shapes.empty()) { c.why = "Pick a round face."; return false; }
        try {
          if (r.one().ShapeType() == TopAbs_FACE) {
            BRepAdaptor_Surface su(TopoDS::Face(r.one()));
            gp_Ax1 ax;
            switch (su.GetType()) {
              case GeomAbs_Cylinder: ax = su.Cylinder().Axis(); break;
              case GeomAbs_Cone: ax = su.Cone().Axis(); break;
              case GeomAbs_Torus: ax = su.Torus().Axis(); break;
              case GeomAbs_Sphere: ax = su.Sphere().Position().Axis(); break;
              default: c.why = "That face is not round."; return false;
            }
            c.doc.addConstructionAxis(ax.Location(), ax.Direction());
            return true;
          }
          gp_Ax1 ax;
          if (!frames::axisOf(c.doc, c.body(), c.args.pick("face"), ax)) { c.why = "That edge is not circular."; return false; }
          c.doc.addConstructionAxis(ax.Location(), ax.Direction());
          return true;
        } catch (const Standard_Failure&) { c.why = "That face is not round."; return false; }
      },
      {},
  });

  reg({
      "construct.axisedge", "Axis Through Edge", "Axis Through Edge", "",
      "An axis along a straight edge or sketch line.",
      {"SOLID", "CONSTRUCT", "", false},
      {sel("edge", "Edge", Accepts::Edge | Accepts::SketchCurve, 1, 1)},
      [](BuildCtx& c) {
        gp_Ax1 ax;
        if (!frames::axisOf(c.doc, c.body(), c.args.pick("edge"), ax)) { c.why = "Pick a straight edge."; return false; }
        c.doc.addConstructionAxis(ax.Location(), ax.Direction());
        return true;
      },
      {},
  });

  reg({
      "construct.axis2planes", "Axis Through Two Planes", "Axis Through Two Planes", "",
      "The line where two planes meet.",
      {"SOLID", "CONSTRUCT", "", false},
      {sel("planes", "Planes", Accepts::PlanarFace | Accepts::Plane, 2, 2)},
      [](BuildCtx& c) {
        const auto& picks = c.args.picks("planes");
        gp_Pln p1, p2;
        if (picks.size() != 2 || !frames::planeOf(c.doc, c.body(), picks[0], p1) ||
            !frames::planeOf(c.doc, c.body(), picks[1], p2)) { c.why = "Pick two planes."; return false; }
        IntAna_QuadQuadGeo inter(p1, p2, 1e-9, 1e-9);
        if (!inter.IsDone() || inter.TypeInter() != IntAna_Line) { c.why = "Those planes are parallel."; return false; }
        const gp_Lin l = inter.Line(1);
        c.doc.addConstructionAxis(l.Location(), l.Direction());
        return true;
      },
      {},
  });

  reg({
      "construct.axisperp", "Axis Perpendicular to Face at Point", "Axis Perpendicular to Face at Point", "",
      "An axis square to a face, through a point on it.",
      {"SOLID", "CONSTRUCT", "", false},
      {sel("face", "Face", Accepts::Face, 1, 1),
       sel("point", "Point", Accepts::Vertex | Accepts::Point | Accepts::SketchCurve, 1, 1)},
      [](BuildCtx& c) {
        gp_Pnt q;
        if (!frames::pointOf(c.doc, c.body(), c.args.pick("point"), q)) { c.why = "Pick a point."; return false; }
        const fc::Resolved r = c.body().resolve(c.args.pick("face"));
        if (r.conf == fc::Confidence::Lost || r.shapes.empty()) { c.why = "Pick a face."; return false; }
        gp_Dir n;
        if (!frames::normalAt(TopoDS::Face(r.one()), q, n)) { c.why = "No normal there."; return false; }
        c.doc.addConstructionAxis(q, n);
        return true;
      },
      {},
  });

  reg({
      "construct.point", "Construction Point", "Point at Vertex", "",
      "A datum point at a vertex, a sketch point, a circle's or sphere's centre (or a position).",
      {"SOLID", "CONSTRUCT", "", false},
      {sel("at", "At", Accepts::Vertex | Accepts::Point | Accepts::SketchCurve | Accepts::Edge | Accepts::Face, 0, 1),
       when(pos("x", "X", 0), [](const Args& a) { return !a.hasPick("at"); }), when(pos("y", "Y", 0), [](const Args& a) { return !a.hasPick("at"); }), when(pos("z", "Z", 0), [](const Args& a) { return !a.hasPick("at"); })},
      [](BuildCtx& c) {
        if (c.args.hasPick("at")) {
          gp_Pnt q;
          if (!frames::pointOf(c.doc, c.body(), c.args.pick("at"), q)) { c.why = "No point there."; return false; }
          c.doc.addConstructionPoint(q);
          return true;
        }
        c.doc.addConstructionPoint(gp_Pnt(c.args.number("x"), c.args.number("y"), c.args.number("z")));
        return true;
      },
      {},
  });

  reg({
      "construct.ucs", "User Coordinate System", "Coordinate System", "",
      "A coordinate system of your own: an origin, three axes and three planes to sketch and measure from.",
      {"SOLID", "CONSTRUCT", "", false},
      {sel("at", "Origin", Accepts::Vertex | Accepts::Point | Accepts::SketchCurve | Accepts::Edge | Accepts::Face, 0, 1),
       when(pos("x", "X", 0), [](const Args& a) { return !a.hasPick("at"); }), when(pos("y", "Y", 0), [](const Args& a) { return !a.hasPick("at"); }), when(pos("z", "Z", 0), [](const Args& a) { return !a.hasPick("at"); }),
       sel("zpick", "Z Direction", Accepts::PlanarFace | Accepts::Plane | Accepts::Edge | Accepts::Axis | Accepts::SketchCurve, 0, 1),
       when(choice("zaxis", "Z Along", {"Z", "X", "Y"}, "Z"), [](const Args& a) { return !a.hasPick("zpick"); }),
       sel("xpick", "X Direction", Accepts::Edge | Accepts::Axis | Accepts::SketchCurve, 0, 1),
       when(ang("turn", "Turn", 0), [](const Args& a) { return !a.hasPick("xpick"); })},
      [](BuildCtx& c) {
        gp_Pnt o(c.args.number("x"), c.args.number("y"), c.args.number("z"));
        if (c.args.hasPick("at") && !frames::pointOf(c.doc, c.body(), c.args.pick("at"), o)) { c.why = "No point there."; return false; }
        static const gp_Dir kZ[3] = {gp_Dir(0, 0, 1), gp_Dir(1, 0, 0), gp_Dir(0, 1, 0)};
        gp_Dir z = kZ[std::clamp(c.args.choice("zaxis"), 0, 2)];
        if (c.args.hasPick("zpick")) {
          gp_Pln pl;
          gp_Ax1 ax;
          if (frames::planeOf(c.doc, c.body(), c.args.pick("zpick"), pl)) z = pl.Axis().Direction();
          else if (frames::axisOf(c.doc, c.body(), c.args.pick("zpick"), ax)) z = ax.Direction();
          else { c.why = "That cannot give a direction for Z."; return false; }
        }
        // X: picked, or the usual X (Y when Z is along X), square to Z, then turned.
        gp_Vec x = std::fabs(z.Dot(gp_Dir(1, 0, 0))) > 0.9 ? gp_Vec(0, 1, 0) : gp_Vec(1, 0, 0);
        if (c.args.hasPick("xpick")) {
          gp_Ax1 ax;
          if (!frames::axisOf(c.doc, c.body(), c.args.pick("xpick"), ax)) { c.why = "That cannot give a direction for X."; return false; }
          x = gp_Vec(ax.Direction());
        }
        x -= gp_Vec(z) * x.Dot(gp_Vec(z));
        if (x.Magnitude() < 1e-9) { c.why = "X cannot run along Z."; return false; }
        gp_Dir xd(x);
        xd.Rotate(gp_Ax1(o, z), c.args.number("turn"));
        const gp_Dir yd = z.Crossed(xd);
        int n = 1;
        for (const auto& d : c.doc.datums()) if (d.name.rfind("UCS", 0) == 0) n = std::max(n, std::atoi(d.name.c_str() + 3) + 1);
        const std::string tag = "UCS" + std::to_string(n);
        auto name = [&](fc::FeatureId id, const std::string& what) { if (fc::Feature* f = c.doc.feature(id)) f->name = tag + " " + what; };
        name(c.doc.addConstructionPoint(o), "Origin");
        name(c.doc.addConstructionAxis(o, xd), "X");
        name(c.doc.addConstructionAxis(o, yd), "Y");
        name(c.doc.addConstructionAxis(o, z), "Z");
        auto plane = [&](const gp_Dir& normal, const gp_Dir& planeX, const char* what) {
          const fc::FeatureId id = c.doc.addOffsetPlaneAt(o, normal, 0);
          fc::Feature* f = c.doc.feature(id);
          f->setP("ucs", 1);
          f->planeXDir = planeX;
          name(id, what);
        };
        plane(z, xd, "XY");
        plane(yd.Reversed(), xd, "XZ");
        plane(xd, yd, "YZ");
        return true;
      },
      {},
  });

  reg({
      "construct.point2edges", "Point Through Two Edges", "Point Through Two Edges", "",
      "Where two straight edges or lines meet (or come closest).",
      {"SOLID", "CONSTRUCT", "", false},
      {sel("edges", "Edges", Accepts::Edge | Accepts::Axis | Accepts::SketchCurve, 2, 2)},
      [](BuildCtx& c) {
        const auto& picks = c.args.picks("edges");
        gp_Ax1 a1, a2;
        if (picks.size() != 2 || !frames::axisOf(c.doc, c.body(), picks[0], a1) ||
            !frames::axisOf(c.doc, c.body(), picks[1], a2)) { c.why = "Pick two straight edges."; return false; }
        Extrema_ExtElC ext(gp_Lin(a1), gp_Lin(a2), 1e-9);
        if (!ext.IsDone() || ext.IsParallel() || ext.NbExt() < 1) { c.why = "Those edges are parallel."; return false; }
        Extrema_POnCurv q1, q2;
        ext.Points(1, q1, q2);
        const gp_Pnt m((q1.Value().XYZ() + q2.Value().XYZ()) / 2);
        c.doc.addConstructionPoint(m);
        return true;
      },
      {},
  });

  reg({
      "construct.point3planes", "Point Through Three Planes", "Point Through Three Planes", "",
      "Where three planes meet.",
      {"SOLID", "CONSTRUCT", "", false},
      {sel("planes", "Planes", Accepts::PlanarFace | Accepts::Plane, 3, 3)},
      [](BuildCtx& c) {
        const auto& picks = c.args.picks("planes");
        gp_Pln p[3];
        if (picks.size() != 3) { c.why = "Pick three planes."; return false; }
        for (int i = 0; i < 3; ++i)
          if (!frames::planeOf(c.doc, c.body(), picks[std::size_t(i)], p[i])) { c.why = "One of those is not a plane."; return false; }
        IntAna_Int3Pln inter(p[0], p[1], p[2]);
        if (!inter.IsDone() || inter.IsEmpty()) { c.why = "Those planes do not meet at one point."; return false; }
        c.doc.addConstructionPoint(inter.Value());
        return true;
      },
      {},
  });

  reg({
      "construct.pointedgeplane", "Point at Edge and Plane", "Point at Edge and Plane", "",
      "Where a straight edge crosses a plane.",
      {"SOLID", "CONSTRUCT", "", false},
      {sel("edge", "Edge", Accepts::Edge | Accepts::Axis | Accepts::SketchCurve, 1, 1),
       sel("plane", "Plane", Accepts::PlanarFace | Accepts::Plane, 1, 1)},
      [](BuildCtx& c) {
        gp_Ax1 ax; gp_Pln pl;
        if (!frames::axisOf(c.doc, c.body(), c.args.pick("edge"), ax) ||
            !frames::planeOf(c.doc, c.body(), c.args.pick("plane"), pl)) { c.why = "Pick a straight edge and a plane."; return false; }
        const double den = gp_Vec(ax.Direction()).Dot(gp_Vec(pl.Axis().Direction()));
        if (std::fabs(den) < 1e-12) { c.why = "The edge is parallel to the plane."; return false; }
        const double t = gp_Vec(ax.Location(), pl.Location()).Dot(gp_Vec(pl.Axis().Direction())) / den;
        c.doc.addConstructionPoint(ax.Location().Translated(gp_Vec(ax.Direction()) * t));
        return true;
      },
      {},
  });

  reg({
      "construct.pointalongpath", "Point Along Path", "Point Along Path", "",
      "A point part of the way along a curve or edge.",
      {"SOLID", "CONSTRUCT", "", false},
      {sel("path", "Path", Accepts::Edge | Accepts::SketchCurve, 1, 1),
       ratio("at", "Along", 0.5)},
      [](BuildCtx& c) {
        gp_Pnt at; gp_Dir t;
        if (!frames::alongCurve(c.doc, c.body(), c.args.pick("path"), c.args.number("at"), at, t)) {
          c.why = "That cannot be used as a path."; return false;
        }
        c.doc.addConstructionPoint(at);
        return true;
      },
      {},
  });
}

}  // namespace cmd
