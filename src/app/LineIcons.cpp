// The line icons: thin, round-ended strokes in one ink, on a 24-unit grid.
//
// This is the icon style of the app. Each icon is a few strokes written as
// path data, drawn by one small routine, so they all share one weight, one
// corner and one colour, and adding one is a line of text. They are
// registered as drawers (icons::registerDrawer), which Icons.cpp asks before
// its own older drawings; a name that is not here still gets the older one.
//
// An icon is elements separated by '|'. An element is path data:
//   M L H V C S Q Z   as in SVG, upper case absolute, lower case relative
//   O cx cy rx ry     an ellipse
//   R x y w h r       a rectangle with corner radius r
// and may begin with a mark:
//   ~  dashed        #  filled (a dot, an arrow head)
#include "Icons.hpp"
#include "Theme.hpp"

#include <QPainter>
#include <QPainterPath>
#include <QString>

#include <algorithm>
#include <cctype>
#include <cstdlib>

namespace {

struct Reader {
  const char* p;
  void skip() { while (*p == ' ' || *p == ',') ++p; }
  bool number(double& v) {
    skip();
    const char* start = p;
    if (*p == '-' || *p == '+') ++p;
    bool any = false;
    while (std::isdigit(static_cast<unsigned char>(*p))) { ++p; any = true; }
    if (*p == '.') { ++p; while (std::isdigit(static_cast<unsigned char>(*p))) { ++p; any = true; } }
    if (!any) { p = start; return false; }
    v = std::strtod(std::string(start, p).c_str(), nullptr);
    return true;
  }
};

QPainterPath pathOf(const QByteArray& d) {
  QPainterPath path;
  Reader r{d.constData()};
  char cmd = 0;
  QPointF at(0, 0), start(0, 0), lastCtl(0, 0);
  bool haveCtl = false;
  for (;;) {
    r.skip();
    if (!*r.p) break;
    if (std::isalpha(static_cast<unsigned char>(*r.p))) cmd = *r.p++;
    const bool rel = std::islower(static_cast<unsigned char>(cmd)) != 0;
    const QPointF base = rel ? at : QPointF(0, 0);
    double a[6];
    auto take = [&](int n) { for (int i = 0; i < n; ++i) if (!r.number(a[i])) return false; return true; };
    bool ctlNow = false;
    switch (std::toupper(static_cast<unsigned char>(cmd))) {
      case 'M':
        if (!take(2)) return path;
        at = base + QPointF(a[0], a[1]); start = at; path.moveTo(at);
        cmd = rel ? 'l' : 'L';            // further pairs are lines
        break;
      case 'L': if (!take(2)) return path; at = base + QPointF(a[0], a[1]); path.lineTo(at); break;
      case 'H': if (!take(1)) return path; at.setX((rel ? at.x() : 0) + a[0]); path.lineTo(at); break;
      case 'V': if (!take(1)) return path; at.setY((rel ? at.y() : 0) + a[0]); path.lineTo(at); break;
      case 'C': {
        if (!take(6)) return path;
        const QPointF c1 = base + QPointF(a[0], a[1]), c2 = base + QPointF(a[2], a[3]);
        at = base + QPointF(a[4], a[5]);
        path.cubicTo(c1, c2, at); lastCtl = c2; ctlNow = true;
        break;
      }
      case 'S': {
        if (!take(4)) return path;
        const QPointF c1 = haveCtl ? at * 2 - lastCtl : at;
        const QPointF c2 = base + QPointF(a[0], a[1]);
        at = base + QPointF(a[2], a[3]);
        path.cubicTo(c1, c2, at); lastCtl = c2; ctlNow = true;
        break;
      }
      case 'Q': {
        if (!take(4)) return path;
        const QPointF c = base + QPointF(a[0], a[1]);
        at = base + QPointF(a[2], a[3]);
        path.quadTo(c, at);
        break;
      }
      case 'O': if (!take(4)) return path; path.addEllipse(QPointF(a[0], a[1]), a[2], a[3]); break;
      case 'R': if (!take(5)) return path; path.addRoundedRect(QRectF(a[0], a[1], a[2], a[3]), a[4], a[4]); break;
      case 'Z': path.closeSubpath(); at = start; break;
      default: return path;
    }
    haveCtl = ctlNow;
  }
  return path;
}

void drawSpec(QPainter& g, const char* spec, int s) {
  const double k = s / 24.0;
  g.save();
  g.setRenderHint(QPainter::Antialiasing, true);
  g.scale(k, k);
  // One weight everywhere: a pixel and a half at the size it is shown on the
  // bar, never under a pixel and a bit on the small ones.
  const double w = std::max(1.15, 1.5 * k) / k;
  const QColor ink(theme::kStroke);
  for (const QByteArray& raw : QByteArray(spec).split('|')) {
    QByteArray el = raw.trimmed();
    if (el.isEmpty()) continue;
    bool dash = false, fill = false;
    while (!el.isEmpty() && (el[0] == '~' || el[0] == '#')) {
      dash = dash || el[0] == '~';
      fill = fill || el[0] == '#';
      el.remove(0, 1);
    }
    QPen pen(ink, w, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin);
    if (dash) pen.setDashPattern({2.2 / w, 2.4 / w});
    g.setPen(pen);
    g.setBrush(fill ? QBrush(ink) : QBrush(Qt::NoBrush));
    g.drawPath(pathOf(el));
  }
  g.restore();
}

struct Icon { const char* names; const char* spec; };   // names: ';' between them

// Shapes used by more than one icon.
#define FC_PENCIL "M4 20l3-8 9-9 4 4-9 9z|M14 5l4 4"
#define FC_BOX    "M12 3l8 4.5v9L12 21l-8-4.5v-9z|M4 7.5l8 4.5 8-4.5|M12 12v9"
#define FC_EYE    "M2 12c3-5 6-7 10-7s7 2 10 7c-3 5-6 7-10 7s-7-2-10-7z|O12 12 3 3"
#define FC_DOTS   "#O6 12 1.3 1.3|#O12 12 1.3 1.3|#O18 12 1.3 1.3"

const Icon kIcons[] = {
    // --- shape ---------------------------------------------------------------
    {"Create Sketch;Sketch;browser-sketch", FC_PENCIL},
    {"Box;browser-body;browser-body-solid", FC_BOX},
    {"Cylinder", "O12 6 7 3|M5 6v12c0 1.7 3 3 7 3s7-1.3 7-3V6"},
    {"Sphere", "O12 12 9 9|O12 12 9 3.5"},
    {"Torus", "O12 12 9 5.5|O12 11.5 3.5 1.6"},
    {"Coil", "M5 6q7-4 14 0q-7 4-14 4.5q7 0.5 14 4.5q-7 4-14 4.5"},
    {"Extrude;Extrude Thin", "M4 17l8-3.5 8 3.5-8 3.5z|M12 13V3|M8.5 6.5L12 3l3.5 3.5"},
    {"Revolve", "~M12 3v18|M15 5c5 2 5 12 0 14|M18 16l-3 3 4 1"},
    {"Sweep", "M4 19c7 0 5-13 12-13h4|O5 19 2 2.6"},
    {"Loft", "O12 6 4 2|O12 18 8 2.5|M8 6L4 18|M16 6l4 12"},
    {"Pipe", "M4.5 16.5l11-11|M7.5 19.5l11-11|O6 18 2.1 2.1|O17 7 2.1 2.1"},
    {"Hole", "O12 8 7 3|M5 8v8c0 1.7 3 3 7 3s7-1.3 7-3V8"},
    {"Thread", "M8 3v18|M16 3v18|M8 6l8 3|M8 11l8 3|M8 16l8 3"},
    {"Rib", "M4 4v16h16|M4 8l12 12"},
    {"Web", "R4 4 16 16 1.5|M12 4v16|M4 12h16"},
    {"Emboss", "M3 17h5l2-9h4l2 9h5"},
    {"Mirror", "~M12 3v18|M9 7L4 17h5z|M15 7l5 10h-5z"},
    {"Rectangular Pattern;Rectangular;Arrange", "R4 4 6 6 1|R14 4 6 6 1|R4 14 6 6 1|R14 14 6 6 1"},
    {"Circular Pattern;Circular", "~O12 12 8 8|#O12 4 2 2|#O19 16 2 2|#O5 16 2 2"},
    {"Pattern on Path", "M3 18c5-12 13 0 18-12|#O7 13.5 1.8 1.8|#O12 11.8 1.8 1.8|#O17 9 1.8 1.8"},
    {"Patch", "M4 9l8-4 8 4-8 4z|~M4 15l8 4 8-4"},
    {"browser-body-surface", "M4 9l8-4 8 4-8 4z"},
    // --- refine --------------------------------------------------------------
    {"Press Pull;Push/Pull", "R4 11 16 9 1.5|M12 11V3|M8.5 6.5L12 3l3.5 3.5"},
    {"Fillet;Sketch Fillet;Rule Fillet", "M4 20v-8c0-4.4 3.6-8 8-8h8"},
    {"Chamfer;Bevel Edge", "M4 20v-8l8-8h8"},
    {"Shell", "R4 4 16 16 2|M8 20V8h8v12"},
    {"Draft", "M6 20L9 4h6l3 16z|~M12 2v20"},
    {"Scale;Sketch Scale", "R4 10 10 10 1.5|M11 13L20 4|M14 4h6v6"},
    {"Combine;Merge", "O9 12 6 6|O15 12 6 6"},
    {"Split Body", "R4 4 16 16 2|~M2 12h20"},
    {"Split Face;Silhouette Split", "M4 9l8-4 8 4-8 4z|~M8 7l8 4"},
    {"Offset Face", "M4 16l8-3.5 8 3.5-8 3.5z|~M4 9l8-3.5 8 3.5-8 3.5z|M12 12.5V9"},
    {"Thicken", "M4 15l8-3 8 3-8 3z|M4 10l8-3 8 3-8 3z|M4 10v5|M20 10v5"},
    {"Move/Copy;Move;Move Faces", "M12 3v18|M3 12h18|M9 6l3-3 3 3|M9 18l3 3 3-3|M6 9l-3 3 3 3|M18 9l3 3-3 3"},
    {"Align", "M4 3v18|R8 6 11 4 1|R8 14 7 4 1"},
    {"Delete;Remove;Discard Sketch;Remove Faces", "M6 6l12 12|M18 6L6 18"},
    {"Replace Face", "M4 9l8-4 8 4-8 4z|M12 13v7|M9 17l3 3 3-3"},
    {"Boundary Fill", "R4 4 16 16 2|#R9 9 6 6 1"},
    {"Simplify;Remove Features", "M12 3l8 4.5v9L12 21l-8-4.5v-9z|M9 12h6"},
    // --- reference -----------------------------------------------------------
    {"Offset Plane", "M3 21l6-6h12l-6 6z|~M3 13l6-6h12l-6 6z|M12 15v-4"},
    {"Midplane", "M3 9l6-5h12l-6 5z|M3 21l6-5h12l-6 5z|~M3 15l6-5h12l-6 5z"},
    {"Tangent Plane", "O9 15 5.5 5.5|M5 4l16 8"},
    {"Coordinate System", "M5 19V5|M5 19h14|M5 19l9-7|M2.5 7.5L5 5l2.5 2.5|M16.5 16.500L19 19l-2.5 2.5"},
    // --- check ---------------------------------------------------------------
    {"Measure", "M3 14L14 3l7 7L10 21z|M7 12l2 2|M10 9l2 2|M13 6l2 2"},
    {"Section Analysis", "R4 5 16 14 2|~M12 2v20"},
    {"Interference", "R4 4 11 11 1.5|R9 9 11 11 1.5"},
    {"Center of Mass", "O12 12 8 8|M12 2v20|M2 12h20"},
    {"Zebra Analysis", "M3 17q9-13 18 0|M6 13.300v-3|M10 10.500v-3|M14 10.500v-3|M18 13.300v-3"},
    {"Curvature Map;Curvature Comb;Draft Analysis;Accessibility Analysis;Minimum Radius Analysis;Isocurve Analysis",
     "M3 17q9-13 18 0|~M3 21q9-13 18 0"},
    {"Parameters;Change Parameters", "M4 7h16|M4 12h16|M4 17h16|#O9 7 2 2|#O15 12 2 2|#O8 17 2 2"},
    // --- sketch: draw --------------------------------------------------------
    {"Select;Window Selection", "M6 3l12 10-6 1 3 6-2 1-3-6-4 4z"},
    {"Line;Polyline;Midpoint Line", "M5 19L19 5|#O5 19 1.6 1.6|#O19 5 1.6 1.6"},
    {"2-Point Rectangle", "R4 7 16 10 1"},
    {"Center Rectangle", "R4 7 16 10 1|#O12 12 1.4 1.4"},
    {"3-Point Rectangle", "M4 14l9-9 7 7-9 9z"},
    {"Center Diameter Circle;2-Point Circle;3-Point Circle;2-Tangent Circle;3-Tangent Circle", "O12 12 8 8|#O12 12 1.3 1.3"},
    {"3-Point Arc;Center Point Arc;Tangent Arc", "M4 18c2-9 8-12 16-10|#O4 18 1.5 1.5|#O20 8 1.5 1.5"},
    {"Ellipse", "O12 12 9 5.5"},
    {"Fit Point Spline;Control Point Spline;Blend Curve;Conic Curve", "M3 15c4-12 7 6 10-2s4-7 8-5"},
    {"Point", "#O12 12 2 2|M12 4v4|M12 16v4|M4 12h4|M16 12h4"},
    {"Text;Text on Path", "M5 6h14|M12 6v13|M9 19h6"},
    {"Polygon Inscribed;Polygon Circumscribed;Edge Polygon", "M12 3l8 5v8l-8 5-8-5V8z"},
    {"Slot Center to Center;Slot Overall;Center Point Slot", "M8 8h8c5.3 0 5.3 8 0 8H8c-5.3 0-5.3-8 0-8z"},
    // --- sketch: modify ------------------------------------------------------
    {"Trim", "M4 20L20 4|M4 4l6 6|~M14 14l6 6"},
    {"Extend", "M4 12h10|~M14 12h6|M20 5v14"},
    {"Offset;Sketch Offset", "M4 17c4-10 12-10 16 0|~M4 12c4-9 12-9 16 0"},
    {"Break", "M3 12h7|M14 12h7|M10 16l4-8"},
    {"Centerline", "~M3 12h18|M12 9v6"},
    {"Project;Project/Include;Include 3D Geometry;Intersect;Intersection Curve",
     "M12 3l7 4v6l-7 4-7-4V7z|~M5 21h14"},
    {"Dimension;Sketch Dimension", "M4 6v12|M20 6v12|M4 12h16|M7 9l-3 3 3 3|M17 9l3 3-3 3"},
    {"Construction;Construction Geometry", "~M5 19L19 5"},
    {"Finish Sketch;Finish with AutoConstrain", "M5 12.5l5 5 9-11"},
    // --- sketch: constrain ---------------------------------------------------
    {"Coincident", "M4 19l8-7 8 7|#O12 12 2.2 2.2"},
    {"Horizontal/Vertical", "M4 18h15|M6 20V5"},
    {"Parallel", "M5 19L13 5|M11 19l8-14"},
    {"Perpendicular", "M4 19h16|M12 19V5"},
    {"Tangent", "O12 9 5.5 5.5|M3 14.5h18"},
    {"Equal", "M5 9h14|M5 15h14"},
    {"Midpoint", "M4 17h16|M12 17l-4-8h8z"},
    {"Concentric", "O12 12 8 8|O12 12 3.5 3.5"},
    {"Collinear", "M3 15l7-3|M14 10.300l7-3|~M10 12l4-1.700"},
    {"Symmetry", "~M12 3v18|M9 8l-5 4 5 4|M15 8l5 4-5 4"},
    {"Fix/UnFix;Fix", "R6 11 12 9 2|M9 11V8c0-4 6-4 6 0v3"},
    // --- more reference geometry --------------------------------------------
    {"Plane at Angle;Plane Through Three Points;Plane Through Two Edges;Plane Along Path",
     "M3 20h12|M3 20L14 6h7L10 20"},
    {"Construction Axis;Axis Through Two Points;Axis Through Cylinder/Cone/Torus;Axis Through Edge;"
     "Axis Through Two Planes;Axis Perpendicular to Face at Point",
     "~M4 20L20 4|#O8 16 1.6 1.6|#O16 8 1.6 1.6"},
    {"Construction Point;Point at Vertex;Point Through Two Edges;Point Through Three Planes;"
     "Point at Edge and Plane;Point Along Path",
     "#O12 12 2.2 2.2|O12 12 6 6"},
    // --- more checks ---------------------------------------------------------
    {"Environment Map Analysis", "O12 12 9 9|M3 12h18|M12 3c-4 3-4 15 0 18"},
    {"Component Color Cycling", "O9 9 5 5|O15 9 5 5|O12 15 5 5"},
    // --- skins and sculpting -------------------------------------------------
    {"Replace with Primitives", "O8 12 4.5 6|R14 8 7 8 1"},
    {"Ruled", "M4 18L14 4|M10 20L20 6|M6 15l8 3|M9.5 10.5l8 3"},
    {"Stitch", "R3 7 8 10 1|R13 7 8 10 1|~M9 12h6"},
    {"Unstitch", "R3 7 7 10 1|R14 7 7 10 1"},
    {"Reverse Normal", "M4 16q8-6 16 0|M12 13V4|M9 7l3-3 3 3|~M12 14v6"},
    {"Untrim", "~R4 5 16 14 2|O12 12 3.5 3.5"},
    {"Insert Edge", "M5 6l14-2v14L5 20z|M12 5v14"},
    {"Subdivide", "M5 6l14-2v14L5 20z|M12 5v14|M5 13l14-2"},
    {"Bridge", "R3 4 6 6 1|R15 14 6 6 1|M9 8l6 8"},
    {"Fill Hole", "M12 3l8 5v8l-8 5-8-5V8z|#O12 12 3 3"},
    {"Crease", "M4 16l8-9 8 9|M12 7v13"},
    {"UnCrease", "M4 15q8-12 16 0"},
    {"Flatten", "M3 18h18|M12 5v9|M9 11l3 3 3-3"},
    {"Weld Vertices", "#O6 12 2 2|#O18 12 2 2|M9 12h6|M12.5 9.5L15 12l-2.5 2.5"},
    {"UnWeld", "#O6 12 2 2|#O18 12 2 2|~M9 12h6"},
    {"Insert Point", "M4 18L20 6|#O12 12 2.2 2.2"},
    {"Freeze", "M12 3v18|M4.2 7.5l15.6 9|M19.8 7.5l-15.6 9"},
    {"UnFreeze", "M12 3v18|M4.2 7.5l15.6 9|M19.8 7.5l-15.6 9|~O12 12 10 10"},
    {"Straighten", "M3 8c3-4 6 4 9 0s6-4 9 0|M3 17h18"},
    {"Slide Edge", "M5 6l14-2v14L5 20z|M9 5.5v14|M12 12h5|M15 10l2 2-2 2"},
    {"Interpolate", "M3 18l5-12 5 12 5-12 3 6"},
    {"Display Mode", "R4 4 10 10 1.5|R10 10 10 10 1.5"},
    {"Smoothness", "M12 3l8 5v8l-8 5-8-5V8z|O12 12 4 4"},
    // --- meshes --------------------------------------------------------------
    {"Mesh", "M12 3l8 5v8l-8 5-8-5V8z|M12 3v18|M4 8l16 8|M20 8L4 16"},
    {"Body to Mesh", FC_BOX "|M4 7.5L12 21|M20 7.5L12 21"},
    {"Repair", "M4 19l8-14 8 14z|M12 11v5|M9.5 13.5h5"},
    {"Reduce", "M4 19l8-14 8 14z|~M8 12l4 7 4-7z"},
    {"Remesh", "M4 19l8-14 8 14z|M8 12l4 7 4-7z"},
    {"Plane Cut", "M12 3l8 5v8l-8 5-8-5V8z|~M2 12h20"},
    {"Mesh Smooth", "M3 9l3-3 3 3 3-3 3 3 3-3 3 3|M3 18q9-6 18 0"},
    {"Mesh Shell", "M12 3l8 5v8l-8 5-8-5V8z|M12 7.5l4 2.5v4l-4 2.5-4-2.5v-4z"},
    {"Mesh Combine", "M3 18l6-11 6 11z|M9 18l6-11 6 11z"},
    {"Separate", "M2 18l4.5-9 4.5 9z|M13 18l4.5-9 4.5 9z"},
    {"Face Groups", "M12 3l8 5v8l-8 5-8-5V8z|M12 12L4 8|M12 12v9|#M12 12l8-4v8l-8 5z"},
    {"Erase", "M12 3l8 5v8l-8 5-8-5V8z|M9 9l6 6|M15 9l-6 6"},
    {"Mesh to Solid", "M2 18l4-8 4 8z|R14 10 8 8 1|M10.5 14h2.5"},
    {"Mesh Section", "~M12 3l8 5v8l-8 5-8-5V8z|M5 12c3-4 11-4 14 0c-3 4-11 4-14 0z"},
    // --- menus ---------------------------------------------------------------
    {"Select All", "~R4 4 16 16 2|#R9 9 6 6 1"},
    {"Invert Selection", "R4 4 16 16 2|#M4 20L20 4v16z"},
    {"Insert DXF;Insert SVG;Insert Canvas;Insert Derive;Insert Mesh", "M12 4v11|M8 11l4 4 4-4|M5 19h14"},
    {"Appearance;Physical Material;Manage Materials", "O12 12 9 9|#M12 3c5 0 9 4 9 9s-4 9-9 9z"},
    {"Isolate", "O12 12 4 4|~O12 12 9 9"},
    // --- parts and fits --------------------------------------------------------
    // A part: bodies held as one. A fit: two parts set face to face. Assembled:
    // one standing on the other. A clash: two that overlap, the overlap filled.
    {"Part", "~R3 3 18 18 3|R6.5 6.5 6 6 1|R11.5 11.5 6 6 1"},
    {"Part Fit", "R3 7 7 10 1.5|R14 7 7 10 1.5|M10 12h4|#O10 12 1.2 1.2|#O14 12 1.2 1.2"},
    {"Assembled", "R4 12 16 8 1.5|R8 4 8 8 1.5"},
    {"Clash", "R3 3 12 12 1.5|R9 9 12 12 1.5|#R9 9 6 6 0.5"},
    {"Insert Part", "~R3 3 18 18 3|M12 7v8|M8.5 11.5l3.5 3.5 3.5-3.5"},
    // A limit put where the part stands now: the stop, and the arrow up to it. No limits: free both ways.
    {"Fit Min", "M5 4v16|M20 12H9|M13 8l-4 4 4 4"},
    {"Fit Max", "M19 4v16|M4 12h11|M11 8l4 4-4 4"},
    {"Fit Free", "M4 12h16|M8 8l-4 4 4 4|M16 8l4 4-4 4"},
    // --- the window's own ----------------------------------------------------
    {"tl-begin", "M6 5v14|M19 6l-8 6 8 6z"},
    {"tl-prev", "M15 6l-7 6 7 6"},
    {"tl-next", "M9 6l7 6-7 6"},
    {"tl-end", "M18 5v14|M5 6l8 6-8 6z"},
    {"tl-options", FC_DOTS},
    {"browser-eye;browser-eye-dim;nav-lookat;Look At", FC_EYE},
    {"browser-eye-off", FC_EYE "|M4 20L20 4"},
    {"browser-folder", "M3 7c0-1.100 0.900-2 2-2h4l2 2h8c1.100 0 2 0.900 2 2v8c0 1.100-0.900 2-2 2H5c-1.100 0-2-0.900-2-2z"},
    {"nav-fit;Fit", "M4 9V4h5|M20 9V4h-5|M4 15v5h5|M20 15v5h-5|R9 9 6 6 1"},
    {"appbar-home;nav-home;Home View", "M4 11l8-7 8 7v8c0 0.600-0.400 1-1 1h-4v-6H9v6H5c-0.600 0-1-0.400-1-1z"},
    {"nav-viewports", "R4 4 16 16 2|M12 4v16|M4 12h16"},
    {"appbar-undo", "M9 7l-5 5 5 5|M4 12h10c3.300 0 6 2.200 6 5"},
    {"appbar-redo", "M15 7l5 5-5 5|M20 12H10c-3.300 0-6 2.200-6 5"},
    {"appbar-save", "R4 4 16 16 2|M8 4v6h8V4|M8 20v-6h8v6"},
    {"appbar-file", "M6 3h8l4 4v14H6z|M14 3v4h4"},
    {"appbar-plus", "M12 5v14|M5 12h14"},
    {"Constraints", "O12 12 2.5 2.5|O12 4.5 2 2|O19 9.5 2 2|O16.5 18.5 2 2|O7.5 18.5 2 2|O5 9.5 2 2"},
    {"AI", "M4 5h16v11h-9l-4 4v-4H4z"},
    {"Voice;ai-mic", "R9 3 6 11 3|M5 11.5c0 3.9 3.1 6.5 7 6.5s7-2.6 7-6.5|M12 18v3.5"},
    {"ai-open", "M9 6l6 6-6 6"},
    {"ai-shut", "M6 9l6 6 6-6"},
    {"ai-send", "M12 20V5|M6 11l6-6 6 6"},
    {"ai-stop", "#R6 6 12 12 2"},
    {"ai-attach", "M19 11l-7.5 7.5c-1.8 1.8-4.6 1.8-6.4 0s-1.8-4.6 0-6.4l7.4-7.4c1.2-1.2 3.1-1.2 4.3 0s1.2 3.1 0 4.3l-7.3 7.3c-0.6 0.6-1.5 0.6-2.1 0s-0.6-1.5 0-2.1L14 7.5"},
    {"appbar-data", "M12 15V4|M8 8l4-4 4 4|M5 15v4h14v-4"},
};

}  // namespace

void registerLineIcons() {
  for (const Icon& ic : kIcons) {
    const char* spec = ic.spec;
    for (const QString& name : QString::fromLatin1(ic.names).split(';', Qt::SkipEmptyParts))
      icons::registerDrawer(name, [spec](QPainter& g, int s) { drawSpec(g, spec, s); });
  }
}
