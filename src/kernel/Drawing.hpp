// Drawings: the design on paper.
//
// A drawing is sheets; a sheet is views of the model, and what is written
// round them -- dimensions, notes, tables, a border and a title block. This
// module turns that into flat line work (a display list of lines, arcs,
// circles, ellipses, polylines, filled polygons and text, in millimetres on
// the sheet), which the app paints and which is written out as SVG and DXF.
// There is no window code here.
//
// Two things are kept apart on purpose:
//
//  * what a view LOOKS like -- its visible and hidden lines -- comes from the
//    kernel's hidden-line removal, which cuts edges into the pieces that are
//    seen and the pieces that are not and keeps no record of which edge a
//    piece was;
//
//  * WHERE THINGS ARE -- each edge and corner of the model, projected on its
//    own under its own name (ElementKey). A click in a view is answered with
//    a name, and a dimension keeps names, not places on the paper: where it
//    is drawn and what it reads are worked out from the model every time, so
//    it follows the model, and says "Lost" when what it measured is gone.
//
// A sheet's coordinates are millimetres from its bottom left corner, Y up.
// A view's own coordinates are model millimetres in the view's plane, X to
// the right and Y up as the view is seen, before its scale.
#pragma once

#include "Identity.hpp"

#include <gp_Ax3.hxx>

#include <cstdint>
#include <string>
#include <vector>

namespace fc::draw {

struct Pt { double x = 0, y = 0; };

// ------------------------------------------------------------- what is drawn

// One piece of flat line work.
struct Curve {
  enum class Kind : std::uint8_t { Line, Arc, Circle, Ellipse, Polyline };
  Kind   kind = Kind::Line;
  double x1 = 0, y1 = 0;        // Line: one end.  Arc, Circle, Ellipse: the centre.
  double x2 = 0, y2 = 0;        // Line: the other end.
  double r = 0;                 // Arc, Circle: the radius.  Ellipse: half its length.
  double r2 = 0;                // Ellipse: half its width.
  double a0 = 0, a1 = 0;        // Arc: from a0 round to a1, counter-clockwise (radians).
  double turn = 0;              // Ellipse: the angle of its long axis.
  std::vector<Pt> points;       // Polyline: the points it runs through, in order.
};

// What a line of a view is: an edge where two faces meet at an angle, the
// outline of a round face (where it turns away from the eye), or an edge two
// faces run smoothly through.
enum class LineType : std::uint8_t { Sharp, Outline, Smooth };

struct ViewLine {
  Curve    curve;
  LineType type = LineType::Sharp;
  bool     hidden = false;
};

// An edge or a corner of the model as it lies in a view, under its name.
// `depth` is how far towards the eye it is (for an edge, its nearest point):
// the front and the back corner of a box seen square-on lie on one another
// in the view, and a click there means the one that is seen.
struct NamedEdge  { ElementKey key; Curve curve; double depth = 0; };
struct NamedPoint { ElementKey key; double x = 0, y = 0; double depth = 0; };

// How a line is drawn. Each has a pen width and a dash pattern (penFor).
enum class Style : std::uint8_t { Visible, Hidden, Centre, Dimension, Hatch, Border, Text };

struct Pen {
  double width = 0.25;          // millimetres
  std::vector<double> dash;     // drawn, gap, drawn, gap ... in millimetres; empty is unbroken
};

// What a primitive of the display list belongs to: what the app picks and
// moves when the primitive is clicked.
struct Owner {
  enum class Kind : std::uint8_t { Sheet, View, Dimension, Note, Table };
  Kind kind = Kind::Sheet;
  int  id = 0;
  bool operator==(const Owner& o) const { return kind == o.kind && id == o.id; }
};

enum class Anchor : std::uint8_t { Left, Centre, Right };   // which point of a text's baseline its position is

// One thing to paint.
struct Prim {
  enum class Kind : std::uint8_t { Line, Arc, Circle, Ellipse, Polyline, Polygon, Text };
  Kind   kind = Kind::Line;
  Style  style = Style::Visible;
  double pen = 0.25;            // pen width, millimetres
  std::vector<double> dash;     // as Pen::dash
  double x1 = 0, y1 = 0;        // Line: one end.  Arc, Circle, Ellipse: the centre.  Text: its anchor.
  double x2 = 0, y2 = 0;        // Line: the other end.
  double r = 0, r2 = 0;         // as Curve
  double a0 = 0, a1 = 0;        // Arc, as Curve
  double angle = 0;             // Ellipse: its turn.  Text: the angle of its baseline.
  std::vector<Pt> points;       // Polyline: its run.  Polygon: its corners (closed, filled).
  std::string text;             // Text
  double height = 0;            // Text: the height of a capital, millimetres
  Anchor anchor = Anchor::Left;
  Owner  owner;
};

// ----------------------------------------------------------- what is described

enum class ViewKind : std::uint8_t { Base, Projected, Section, Detail, Auxiliary };
// Iso is the picture view from the front, the right and above; the other
// three are from the other top corners. (They come after Custom because a
// saved drawing keeps the number.)
enum class Facing   : std::uint8_t { Front, Back, Top, Bottom, Left, Right, Iso, Custom,
                                     IsoFrontLeft, IsoBackRight, IsoBackLeft };
// (Top and Bottom, not Above and Below, and Off below, not None: X11's
// headers make macros of those words, and the app sees both.)
enum class Side     : std::uint8_t { Right, Left, Top, Bottom };
// Exact cuts the model's own curves and is slow on a big model; Polygonal
// works on its triangles and gives short straight lines. Auto picks by size.
enum class Method   : std::uint8_t { Auto, Exact, Polygonal };

struct View {
  int         id = 0;
  ViewKind    kind = ViewKind::Base;
  int         parent = 0;                 // every kind but Base: the view it is taken from
  std::string label;                      // written under it; empty for the usual one ("A-A", "A (2:1)")

  // Base. Front looks along +Y at the XZ plane with Z up, as a sketch on the
  // front plane does. Custom: `dx dy dz` points from the model to the eye,
  // `ux uy uz` is what should be up.
  Facing facing = Facing::Front;
  double dx = 0, dy = -1, dz = 0;
  double ux = 0, uy = 0, uz = 1;

  // Projected: which side of the parent it stands on. Whether that shows the
  // model from that side (third angle) or from the other (first angle) is
  // the sheet's to say.
  Side side = Side::Right;

  // Section: the cutting line, drawn in the parent, from (ax, ay) to (bx, by)
  // in the parent's own millimetres. The arrows point to the right of that
  // direction; `flip` turns them round. What is in front of the cut is taken
  // away and the cut faces are hatched. The view is the parent folded about
  // the line, as a projected view is the parent folded about its side.
  double ax = 0, ay = 0, bx = 0, by = 0;
  bool   flip = false;                    // Section and Auxiliary
  double hatchSpacing = 3;                // millimetres on the sheet
  double hatchAngle = 0.78539816339744831;   // of the hatch lines, radians from the view's X (45 degrees)

  // Detail: a circle in the parent, in the parent's own millimetres.
  double cx = 0, cy = 0, cr = 0;

  // Auxiliary: a straight edge of the model. The view is the parent folded
  // about that edge as the parent shows it, so that a face the parent sees
  // edge-on along it is seen square-on.
  ElementKey edge;

  std::string letter;                     // Section and Detail: "A"

  double scale = 0;                       // 0: the parent's, or the sheet's
  double x = 0, y = 0;                    // where on the sheet the view's own origin is put
  bool   hidden = true;                   // hidden lines shown
  bool   smooth = false;                  // smooth (tangent) edges shown
  bool   centres = false;                 // centre lines and marks on every round face
  Method method = Method::Auto;
};

// What a dimension or a leader is tied to: a corner, or an edge and which
// point of it.
enum class RefPart : std::uint8_t { Whole, Start, End, Middle, Centre };
struct Ref {
  ElementKey key;
  RefPart    part = RefPart::Whole;
};

enum class DimKind : std::uint8_t {
  Linear,       // two points, or one edge (its length), or two parallel edges (how far apart)
  Radius,       // one round edge
  Diameter,     // one round edge
  Angle,        // two straight edges
  Ordinate,     // a datum, then points: each reads its distance from the datum
  Baseline,     // points: each measured from the first, stacked
  Chain,        // points: each measured from the one before, in one line
};
enum class DimDir    : std::uint8_t { Horizontal, Vertical, Aligned };
enum class Tolerance : std::uint8_t { Off, PlusMinus, Limits };

struct Dimension {
  int      id = 0;
  int      view = 0;
  DimKind  kind = DimKind::Linear;
  DimDir   dir = DimDir::Aligned;
  std::vector<Ref> refs;
  // Where it is drawn, relative to what it measures (so it follows it).
  // Linear, Baseline, Chain, Ordinate: how far the dimension line stands off
  // the first point, across the line, in sheet millimetres. Radius, Diameter:
  // how far the text stands outside the circle. Angle: the radius of the arc.
  double   offset = 10;
  // Linear: the text moved this far along the line from its middle. Radius,
  // Diameter: the angle of the line through the centre.
  double   along = 0;
  bool     supplement = false;            // Angle: the other angle the two edges make
  bool     reference = false;             // for information only: written in brackets, "(40.00)"
  int      decimals = 2;
  bool     showUnit = false;
  std::string prefix, suffix;
  Tolerance tolerance = Tolerance::Off;
  double   plus = 0, minus = 0;           // both given as sizes: 0.1 and 0.05 read "+0.10/-0.05"
};

enum class NoteKind : std::uint8_t {
  Text,         // words at a place
  Leader,       // words with an arrow to a point
  Balloon,      // a number in a circle with a leader
  Finish,       // surface-finish tick, its point on the surface at (x, y)
  Datum,        // datum triangle and boxed letter, its foot on the surface at (x, y)
  Centre,       // centre mark of a round edge, or centre line of a round face
};

struct Note {
  int         id = 0;
  NoteKind    kind = NoteKind::Text;
  std::string text;
  double      x = 0, y = 0;               // on the sheet
  double      height = 0;                 // 0: the drawing's text height
  double      angle = 0;                  // Text, Finish, Datum: turned by this
  // What the leader points at (or, for Centre, what is marked): a named
  // point of a view when `tied`, else the place (px, py) on the sheet -- which
  // is also where a tied leader points once its name is lost.
  bool        tied = false;
  int         view = 0;
  Ref         at;
  double      px = 0, py = 0;
};

enum class TableKind : std::uint8_t { Parts, Revisions, Custom };

// A table, its top left corner at (x, y). Parts rows are number, name,
// material, quantity, mass; revision rows are revision, change, date, by,
// and the heading row of those two is the module's (tableHeading). A custom
// table is its rows and nothing else, as many columns as its longest row.
struct Table {
  int       id = 0;
  TableKind kind = TableKind::Parts;
  double    x = 0, y = 0;
  double    height = 0;                   // 0: the drawing's text height
  std::vector<std::vector<std::string>> rows;
};

struct TitleBlock {
  bool        shown = true;
  std::string title, part, drawnBy, date, material, mass;
  std::string units = "mm";
  std::string scale;                      // empty: written from the sheet's scale
};

struct Sheet {
  std::string name;                       // what the user calls it; empty for "Sheet 2"
  std::string size = "A3";                // a name sheetSize() knows, or "Custom"
  double      width = 420, height = 297;  // as it lies: already turned for portrait
  bool        landscape = true;
  double      margin = 10;                // from the paper's edge to the border
  bool        border = true;              // the border drawn (and its zone marks with it)
  bool        zones = true;               // zone marks round the border
  bool        firstAngle = false;         // projection: third angle unless set
  double      scale = 1;                  // of views that give none
  TitleBlock  title;
  std::vector<View>      views;
  std::vector<Dimension> dims;
  std::vector<Note>      notes;
  std::vector<Table>     tables;
};

// Sizes that hold for the whole drawing, all in millimetres on the sheet.
struct Look {
  double textHeight = 3.5;
  double arrow = 3;                       // length of an arrowhead; a third as wide
  double extGap = 1;                      // from the model to where an extension line starts
  double extPast = 1.5;                   // how far it runs past the dimension line
  double thick = 0.5;                     // pen of visible lines
  double thin = 0.25;                     // pen of everything else
  double dashScale = 1;                   // every dash and gap of a broken line is this many times as long
  std::string unit = "mm";                // written after a number when a dimension shows its unit
  int    polygonalAbove = 400;            // Method::Auto: more faces than this, and the polygonal method is used
};

struct Drawing {
  std::vector<Sheet> sheets;
  Look look;
  int  nextId = 1;                        // ids are unique through the whole drawing
};

// ------------------------------------------------------------ putting it together

// The standard sizes by name: "A4" "A3" "A2" "A1" "A0", "Letter" (ANSI A),
// "B" "C" "D" "E". Width and height as the sheet lies in landscape.
std::vector<std::string> sheetSizes();
bool sheetSize(const std::string& name, double& width, double& height);

// A new sheet at the end of the drawing; returns its index. A size that is
// not known gives a "Custom" sheet of customWidth x customHeight (each from
// 10 to 5000 mm; anything else gives an A3).
std::size_t addSheet(Drawing& d, const std::string& size, bool landscape = true,
                     double customWidth = 420, double customHeight = 297);
// A sheet taken out; a sheet moved to stand at another place in the order; a
// sheet copied, with everything on it under new ids, to stand right after
// the one it was copied from (returns the copy's index). False, or the
// number of sheets, when there is no such sheet.
bool removeSheet(Drawing& d, std::size_t sheet);
bool moveSheet(Drawing& d, std::size_t from, std::size_t to);
std::size_t copySheet(Drawing& d, std::size_t sheet);

// New views. Each returns the view's id, or 0 when the sheet or the parent
// is not there. (x, y) is where on the sheet the view is put.
int addBaseView(Drawing& d, std::size_t sheet, Facing facing, double x, double y);
int addCustomView(Drawing& d, std::size_t sheet, double dx, double dy, double dz,
                  double ux, double uy, double uz, double x, double y);
// `distance` from the parent's place to this one's, along the side it is on.
// It stays in line with the parent whatever is done to either.
int addProjectedView(Drawing& d, std::size_t sheet, int parent, Side side, double distance);
int addSectionView(Drawing& d, std::size_t sheet, int parent, double ax, double ay, double bx, double by,
                   double x, double y);
int addDetailView(Drawing& d, std::size_t sheet, int parent, double cx, double cy, double radius,
                  double x, double y, double scale);
int addAuxiliaryView(Drawing& d, std::size_t sheet, int parent, const ElementKey& edge, double x, double y);

// A dimension, note or table put on a sheet under a new id (the id in what
// is passed is ignored). 0 when the sheet is not there.
int addDimension(Drawing& d, std::size_t sheet, const Dimension& dim);
int addNote(Drawing& d, std::size_t sheet, const Note& note);
int addTable(Drawing& d, std::size_t sheet, const Table& table);

View*            findView(Sheet& s, int id);
const View*      findView(const Sheet& s, int id);
Dimension*       findDimension(Sheet& s, int id);
const Dimension* findDimension(const Sheet& s, int id);
Note*            findNote(Sheet& s, int id);
Table*           findTable(Sheet& s, int id);
// Takes a view off the sheet with every view taken from it and every
// dimension and note in them. False when it is not there.
bool removeView(Sheet& s, int id);
// One dimension, note or table taken off the sheet. False when it is not there.
bool removeDimension(Sheet& s, int id);
bool removeNote(Sheet& s, int id);
bool removeTable(Sheet& s, int id);

// The scale a view is drawn at: its own, else its parent's, else the sheet's.
double scaleOf(const Sheet& s, const View& v);
// "1:2", "2:1", "1:1".
std::string scaleText(double scale);
// A typed scale read: a ratio "1:2", a fraction "1/48" or a plain number
// "0.25". False, and `scale` left alone, for anything else or for nothing.
bool scaleFromText(const std::string& text, double& scale);
// The heading row a table of this kind is given; none for a custom one.
std::vector<std::string> tableHeading(TableKind kind);
// How wide a text comes out, near enough to lay tables and labels out by.
double textWidth(const std::string& text, double height);
Pen penFor(const Look& look, Style style);

// ------------------------------------------------------------------ working it out

// A view as worked out from the model: the slow part, to be kept by the app
// until the model or the view changes.
struct Projection {
  int         view = 0;
  bool        ok = false;
  std::string error;            // a few words, when not ok
  gp_Ax3      frame;            // the view's plane in the model: X right, Y up, its main direction to the eye
  bool        polygonal = false;
  std::vector<ViewLine> lines;  // the line work, in the view's own millimetres
  std::vector<Curve>    hatch;  // Section: the lines across the cut faces
  std::vector<Curve>    centres;// centre lines and marks, when the view asks for them
  int         cutFaces = 0;     // Section: how many faces the cut made,
  double      cutArea = 0;      // and their area together
  std::vector<NamedEdge>  edges;  // every named edge of the model, as it lies in the view
  std::vector<NamedPoint> points; // and every named corner
  double      x0 = 0, y0 = 0, x1 = 0, y1 = 0;   // the box round the line work
};

// The plane a view looks at. False, with a few words in `why`, when it
// cannot be had (its parent is gone, its edge is lost or is not straight).
bool viewFrame(const Sheet& s, const View& v, const Body& model, gp_Ax3& frame, std::string* why = nullptr);

// One view worked out; all the views of a sheet, in the sheet's order.
Projection projectView(const Drawing& d, const Sheet& s, const View& v, const Body& model);
std::vector<Projection> projectSheet(const Drawing& d, std::size_t sheet, const Body& model);

// Where a view has been put, and how big.
struct ViewPlace {
  int    view = 0;
  bool   ok = false;
  double x = 0, y = 0;          // the sheet point its anchor is on
  double scale = 1;
  double ax = 0, ay = 0;        // the anchor: the point of the view's own plane that sits at (x, y)
  double x0 = 0, y0 = 0, x1 = 0, y1 = 0;   // its box on the sheet
};

// What a dimension reads.
struct Measured {
  int         dim = 0;
  bool        ok = false;
  bool        lost = false;     // a name it holds no longer leads anywhere
  std::string why;              // "Lost", "Not round here", ... when not ok
  std::vector<double> values;   // one, or one per step of an ordinate, baseline or chained set
  std::string text;             // the first of them, as written
};

struct DisplayList {
  double width = 0, height = 0;           // the sheet
  std::vector<Prim>      prims;
  std::vector<ViewPlace> views;
  std::vector<Measured>  dims;
  std::vector<int>       lostNotes;       // notes whose leader has lost what it pointed at
};

// What a dimension reads, without drawing anything. A dimension reads what
// lies in its view's plane; in an isometric view every length is seen
// shortened, so there it reads nothing ("Not on an isometric view").
Measured measure(const Drawing& d, const Sheet& s, const Dimension& dim, const Body& model);

// Everything on a sheet as primitives, from projections worked out before
// (quick: no hidden-line removal), or from nothing (slow).
DisplayList compose(const Drawing& d, std::size_t sheet, const Body& model, const std::vector<Projection>& views);
DisplayList render(const Drawing& d, std::size_t sheet, const Body& model);

// A sheet point in a view's own millimetres, and back.
Pt toView(const ViewPlace& place, double x, double y);
Pt toSheet(const ViewPlace& place, double u, double v);

// What is at a sheet point, within `tol`: a dimension, note or table before
// a view's lines, those before a view's box, the sheet when nothing is.
Owner pick(const DisplayList& list, double x, double y, double tol);
// The named corner or edge of a view under a sheet point (a corner before an
// edge). False when nothing is within `tol` millimetres on the sheet.
bool pickElement(const Projection& view, const ViewPlace& place, double x, double y, double tol, ElementKey& key);

// A dimension dragged: sets its offset and along from the sheet point its
// text has been put at. False when the dimension cannot be worked out.
bool placeDimension(const Drawing& d, const Sheet& s, Dimension& dim, const Body& model, double x, double y);

// ------------------------------------------------------------------------- out

// The display list as an SVG document in millimetres: one group per view,
// dimension, note and table, dashes as dashes, text as text.
std::string toSVG(const DisplayList& list);
// And as DXF (R12): LINE, CIRCLE, ARC, POLYLINE, SOLID (arrowheads) and TEXT
// on layers VISIBLE, HIDDEN, CENTER, DIMENSION, HATCH, BORDER and TEXT, each
// with its linetype.
std::string toDXF(const DisplayList& list);
// A table as comma-separated text, its heading row first: one line to a
// row, a cell in quotes when it holds a comma, a quote or a new line.
std::string tableToCSV(const Table& table);
bool writeSVG(const std::string& path, const DisplayList& list, std::string* error = nullptr);
bool writeDXF(const std::string& path, const DisplayList& list, std::string* error = nullptr);

// The whole drawing as text, to live inside the design file, and back.
// Loading leaves `out` untouched when the text is not a drawing.
std::string drawingToText(const Drawing& d);
bool drawingFromText(const std::string& text, Drawing& out, std::string* error = nullptr);

}  // namespace fc::draw
