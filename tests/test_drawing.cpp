// Drawings: views of the model as flat line work, dimensions that hold on to
// what they measure by name, and the sheet written out as SVG, DXF and text.

#include "Drawing.hpp"
#include "Features.hpp"

#include <gp_Ax2.hxx>
#include <gp_Ax3.hxx>
#include <gp_Dir.hxx>
#include <gp_Pnt.hxx>

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <utility>
#include <vector>

using namespace fc::draw;
using CK = Curve::Kind;
using PK = Prim::Kind;

static int failures = 0;
static void check(bool ok, const std::string& what) {
  std::printf("  %-76s %s\n", what.c_str(), ok ? "ok" : "FAIL");
  if (!ok) failures++;
}

// What a view's line work is made of, the smooth edges left out: seen or
// hidden, by kind.
struct Tally { int lines = 0, circles = 0, arcs = 0, ellipses = 0, polylines = 0; };
static Tally tally(const Projection& p, bool hidden) {
  Tally t;
  for (const ViewLine& l : p.lines) {
    if (l.hidden != hidden || l.type == LineType::Smooth) continue;
    t.lines += l.curve.kind == CK::Line; t.circles += l.curve.kind == CK::Circle; t.arcs += l.curve.kind == CK::Arc;
    t.ellipses += l.curve.kind == CK::Ellipse; t.polylines += l.curve.kind == CK::Polyline;
  }
  return t;
}
static std::string said(const Tally& t) {
  return std::to_string(t.lines) + " lines, " + std::to_string(t.circles) + " circles, " + std::to_string(t.arcs) + " arcs, " +
         std::to_string(t.ellipses) + " ellipses, " + std::to_string(t.polylines) + " polylines";
}
static bool only(const Tally& t, int lines, int circles) {
  return t.lines == lines && t.circles == circles && t.arcs + t.ellipses + t.polylines == 0;
}
static bool hasLine(const Projection& p, bool hidden, double x1, double y1, double x2, double y2) {
  for (const ViewLine& l : p.lines) {
    const Curve& c = l.curve;
    if (l.hidden != hidden || l.type == LineType::Smooth || c.kind != CK::Line) continue;
    const bool fwd = std::hypot(c.x1 - x1, c.y1 - y1) < 1e-6 && std::hypot(c.x2 - x2, c.y2 - y2) < 1e-6;
    const bool rev = std::hypot(c.x1 - x2, c.y1 - y2) < 1e-6 && std::hypot(c.x2 - x1, c.y2 - y1) < 1e-6;
    if (fwd || rev) return true;
  }
  return false;
}
static bool hasCircle(const Projection& p, bool hidden, double cx, double cy, double r) {
  for (const ViewLine& l : p.lines)
    if (l.hidden == hidden && l.curve.kind == CK::Circle && std::hypot(l.curve.x1 - cx, l.curve.y1 - cy) < 1e-6 &&
        std::fabs(l.curve.r - r) < 1e-6) return true;
  return false;
}
static bool rectangle(const Projection& p, double x0, double y0, double x1, double y1) {
  return hasLine(p, false, x0, y0, x1, y0) && hasLine(p, false, x0, y1, x1, y1) && hasLine(p, false, x0, y0, x0, y1) &&
         hasLine(p, false, x1, y0, x1, y1);
}
static Projection project(const Drawing& d, int view, const fc::Body& model) {
  const Sheet& s = d.sheets.front();
  const View* v = findView(s, view);
  return v ? projectView(d, s, *v, model) : Projection();
}
static const ViewPlace* placeOf(const DisplayList& list, int view) {
  for (const ViewPlace& v : list.views)
    if (v.view == view) return &v;
  return nullptr;
}
// The name of a corner of a view, by where it is: of two that lie on one
// another there (the front and the back corner of a box), the one in front.
static bool cornerAt(const Projection& p, double x, double y, fc::ElementKey& key) {
  bool found = false;
  double depth = 0;
  for (const NamedPoint& q : p.points)
    if (std::hypot(q.x - x, q.y - y) < 1e-6 && (!found || q.depth > depth)) { key = q.key; depth = q.depth; found = true; }
  return found;
}
static int count(const std::string& in, const std::string& what) {
  int n = 0;
  for (std::size_t at = in.find(what); at != std::string::npos; at = in.find(what, at + what.size())) ++n;
  return n;
}
// A DXF file as its pairs of a code and a value.
static std::vector<std::pair<int, std::string>> pairsOf(const std::string& dxf) {
  std::vector<std::pair<int, std::string>> out;
  std::size_t at = 0;
  auto line = [&](std::string& l) {
    if (at >= dxf.size()) return false;
    std::size_t end = dxf.find('\n', at);
    if (end == std::string::npos) end = dxf.size();
    l = dxf.substr(at, end - at);
    at = end + 1;
    return true;
  };
  std::string a, b;
  while (line(a) && line(b)) out.emplace_back(std::atoi(a.c_str()), b);
  return out;
}

int main() {
  std::printf("the design on paper\n");

  const fc::Body box = fc::makeBox(1, 40, 20, 10);
  const fc::Body drill = fc::makeCylinder(2, gp_Ax2(gp_Pnt(20, -5, 5), gp_Dir(0, 1, 0)), 3, 30);
  const fc::Body holed = fc::cut(3, box, drill);
  const fc::Body post = fc::makeCylinder(4, gp_Ax2(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), 10, 30);
  check(!box.isNull() && !holed.isNull() && !post.isNull(), "a box, the box with a hole through it from the front, and a post");

  std::printf("\n-- a box, 40 x 20 x 10\n");
  Drawing a;
  addSheet(a, "A3");
  const int aFront = addBaseView(a, 0, Facing::Front, 100, 150);
  const int aTop = addProjectedView(a, 0, aFront, Side::Top, 60);
  const int aRight = addProjectedView(a, 0, aFront, Side::Right, 80);
  const int aIso = addBaseView(a, 0, Facing::Iso, 300, 200);
  {
    const Projection f = project(a, aFront, box);
    const Tally seen = tally(f, false), under = tally(f, true);
    check(f.ok && only(seen, 4, 0) && rectangle(f, 0, 0, 40, 10),
          "from the front: a rectangle 40 by 10, four lines (" + said(seen) + ")" + (f.ok ? "" : " - " + f.error));
    check(only(under, 0, 0), "and no hidden line under them: the back lies exactly behind the front (" + said(under) + ")");
    const Projection t = project(a, aTop, box);
    const Tally ts = tally(t, false);
    check(t.ok && only(ts, 4, 0) && rectangle(t, 0, 0, 40, 20), "from above: 40 by 20 (" + said(ts) + ")");
    const Projection i = project(a, aIso, box);
    const Tally is = tally(i, false), ih = tally(i, true);
    check(i.ok && only(is, 9, 0) && only(ih, 3, 0),
          "the isometric: nine edges seen and three hidden (" + said(is) + "; hidden " + said(ih) + ")");
    check(f.points.size() == 8 && f.edges.size() == 8,
          "every corner has its name in the view, and every edge not seen end-on (" + std::to_string(f.points.size()) +
          " corners, " + std::to_string(f.edges.size()) + " edges)");

    // The other way of working it out, on triangles, draws a box the same.
    findView(a.sheets[0], aFront)->method = Method::Polygonal;
    const Projection poly = project(a, aFront, box);
    findView(a.sheets[0], aFront)->method = Method::Auto;
    const Tally ps = tally(poly, false);
    check(poly.ok && poly.polygonal && only(ps, 4, 0) && rectangle(poly, 0, 0, 40, 10),
          "the polygonal method gives the same four lines (" + said(ps) + ")" + (poly.ok ? "" : " - " + poly.error));
  }

  std::printf("\n-- projected views\n");
  {
    const DisplayList list = render(a, 0, box);
    const ViewPlace* f = placeOf(list, aFront);
    const ViewPlace* t = placeOf(list, aTop);
    const ViewPlace* r = placeOf(list, aRight);
    const bool all = f && t && r && f->ok && t->ok && r->ok;
    check(all && std::fabs(r->y0 - f->y0) < 1e-9 && std::fabs(r->y1 - f->y1) < 1e-9 && std::fabs(f->y0 - 150) < 1e-9 &&
          std::fabs(f->y1 - 160) < 1e-9, "the view beside the front one is level with it");
    check(all && std::fabs(t->x0 - f->x0) < 1e-9 && std::fabs(t->x1 - f->x1) < 1e-9 && std::fabs(t->y0 - 210) < 1e-9,
          "the view above it is straight above it");
    check(all && std::fabs((r->x1 - r->x0) - 20) < 1e-9 && std::fabs((t->y1 - t->y0) - 20) < 1e-9,
          "and each is as deep as the box is");
    // Moving the parent takes them with it, each on its own line.
    Drawing moved = a;
    findView(moved.sheets[0], aFront)->y = 100;
    const DisplayList again = compose(moved, 0, box, projectSheet(moved, 0, box));
    const ViewPlace* r2 = placeOf(again, aRight);
    check(r2 && std::fabs(r2->y0 - 100) < 1e-9, "the front view moved down: the one beside it comes down with it");

    gp_Ax3 third, first;
    const bool gotThird = viewFrame(a.sheets[0], *findView(a.sheets[0], aRight), box, third);
    Drawing other = a;
    other.sheets[0].firstAngle = true;
    const bool gotFirst = viewFrame(other.sheets[0], *findView(other.sheets[0], aRight), box, first);
    check(gotThird && gotFirst && third.Direction().X() > 0.999 && first.Direction().X() < -0.999,
          "to the right is the view from the right in third angle and from the left in first");
    gp_Ax3 above;
    check(viewFrame(a.sheets[0], *findView(a.sheets[0], aTop), box, above) && above.Direction().Z() > 0.999 &&
          above.YDirection().Y() > 0.999, "above, in third angle, is the view from above with the back of the box at the top");
  }

  std::printf("\n-- a hole through the box\n");
  Drawing b;
  addSheet(b, "A3");
  const int bFront = addBaseView(b, 0, Facing::Front, 100, 120);
  const int bTop = addBaseView(b, 0, Facing::Top, 100, 200);
  const int bCut = addSectionView(b, 0, bTop, -5, 10, 45, 10, 250, 120);
  findView(b.sheets[0], bCut)->flip = true;                 // looked at from the front
  const int bDetail = addDetailView(b, 0, bFront, 20, 5, 6, 300, 220, 2);
  fc::ElementKey rim;
  bool haveRim = false;
  {
    const Projection f = project(b, bFront, holed);
    const Tally fs = tally(f, false);
    check(f.ok && only(fs, 4, 1) && hasCircle(f, false, 20, 5, 3),
          "from the front the hole is a circle, 6 across, in the middle (" + said(fs) + ")");
    const Projection t = project(b, bTop, holed);
    const Tally ts = tally(t, false), th = tally(t, true);
    check(t.ok && only(ts, 4, 0) && only(th, 2, 0) && hasLine(t, true, 17, 0, 17, 20) && hasLine(t, true, 23, 0, 23, 20),
          "from above it is its two sides, hidden, from front to back (" + said(ts) + "; hidden " + said(th) + ")");
    // (The hole has a rim at the front and one at the back, one behind the
    // other here: the one in front is taken.)
    double rimDepth = 0;
    for (const NamedEdge& e : f.edges)
      if (e.curve.kind == CK::Circle && std::fabs(e.curve.r - 3) < 1e-6 && (!haveRim || e.depth > rimDepth)) {
        rim = e.key; rimDepth = e.depth; haveRim = true;
      }
    check(haveRim && std::fabs(rimDepth) < 1e-9, "its rim has a name in the front view");
  }

  std::printf("\n-- a section through the hole\n");
  {
    const Projection s = project(b, bCut, holed);
    check(s.ok, std::string("the box is cut along a line drawn across the view from above") + (s.ok ? "" : " - " + s.error));
    check(s.cutFaces == 1 && std::fabs(s.cutArea - (400 - 9 * M_PI)) < 1e-4,
          "the cut face is the 40 by 10 of the box less the hole: " + std::to_string(s.cutArea) + " of " +
          std::to_string(400 - 9 * M_PI));
    bool inside = !s.hatch.empty();
    double length = 0;
    for (const Curve& c : s.hatch) {
      const double mx = 0.5 * (c.x1 + c.x2), my = 0.5 * (c.y1 + c.y2);
      inside = inside && c.kind == CK::Line && mx > 0 && mx < 40 && my > 0 && my < 10 && std::hypot(mx - 20, my - 5) > 3 - 1e-6 &&
               std::fabs(std::fabs(c.x2 - c.x1) - std::fabs(c.y2 - c.y1)) < 1e-6;
      length += std::hypot(c.x2 - c.x1, c.y2 - c.y1);
    }
    check(inside && s.hatch.size() > 5, "it is hatched at 45 degrees, on the face only and not across the hole (" +
          std::to_string(s.hatch.size()) + " lines)");
    // Lines 3 apart covering an area are about a third of it long, all told.
    check(std::fabs(length * 3 - s.cutArea) < 0.15 * s.cutArea, "and the hatching covers the face: " + std::to_string(length * 3) +
          " by its lines");
    const Tally ss = tally(s, false);
    check(rectangle(s, 0, 0, 40, 10) && hasCircle(s, false, 20, 5, 3), "the section shows the cut face upright (" + said(ss) + ")");

    const DisplayList list = render(b, 0, holed);
    int letters = 0, labels = 0, hatches = 0;
    for (const Prim& p : list.prims) {
      if (!(p.owner == Owner{Owner::Kind::View, bCut})) continue;
      letters += p.kind == PK::Text && p.text == "A";
      labels += p.kind == PK::Text && p.text == "A-A";
      hatches += p.style == Style::Hatch;
    }
    check(letters == 2 && labels == 1 && hatches == int(s.hatch.size()),
          "the cutting line carries A at each end, and the section is labelled A-A");
  }

  std::printf("\n-- a detail at twice the size\n");
  {
    const Projection p = project(b, bDetail, holed);
    const double chord = 2 * std::sqrt(11.0);      // of a circle of 6 about the hole, where the top of the box crosses it
    bool top = false, hole = hasCircle(p, false, 20, 5, 3);
    for (const ViewLine& l : p.lines)
      top = top || (l.curve.kind == CK::Line && std::fabs(l.curve.y1 - 10) < 1e-6 && std::fabs(l.curve.y2 - 10) < 1e-6 &&
                    std::fabs(std::fabs(l.curve.x2 - l.curve.x1) - chord) < 1e-6);
    check(p.ok && top && hole, std::string("a circle of the front view: the hole, and the box's edges only inside the circle") +
          (p.ok ? "" : " - " + p.error));
    const DisplayList list = render(b, 0, holed);
    bool top2 = false, hole2 = false, ring = false, label = false;
    for (const Prim& q : list.prims) {
      if (!(q.owner == Owner{Owner::Kind::View, bDetail})) continue;
      top2 = top2 || (q.kind == PK::Line && std::fabs(std::hypot(q.x2 - q.x1, q.y2 - q.y1) - 2 * chord) < 1e-6);
      hole2 = hole2 || (q.kind == PK::Circle && std::fabs(q.r - 6) < 1e-6 && std::hypot(q.x1 - 300, q.y1 - 220) < 1e-6);
      ring = ring || (q.kind == PK::Circle && std::fabs(q.r - 12) < 1e-6 && std::hypot(q.x1 - 300, q.y1 - 220) < 1e-6);
      label = label || (q.kind == PK::Text && q.text == "B (2:1)");
    }
    check(top2 && hole2, "on the sheet every length of it is twice what it is in the front view");
    check(ring && label, "it is ringed, and labelled with its letter and its scale");
  }

  std::printf("\n-- a post, from the side\n");
  {
    Drawing c;
    addSheet(c, "A4", false);
    const int side = addBaseView(c, 0, Facing::Right, 100, 100);
    const int front = addBaseView(c, 0, Facing::Front, 100, 200);
    findView(c.sheets[0], side)->centres = true;
    const Projection s = project(c, side, post);
    const Tally ss = tally(s, false);
    check(s.ok && only(ss, 4, 0) && rectangle(s, -10, 0, 10, 30),
          "a rectangle 20 by 30: its round ends edge-on and its two sides (" + said(ss) + ")" + (s.ok ? "" : " - " + s.error));
    check(s.centres.size() == 1 && s.centres[0].kind == CK::Line && std::fabs(s.centres[0].x1) < 1e-9 &&
          std::fabs(s.centres[0].x2) < 1e-9 && std::fabs(std::fabs(s.centres[0].y2 - s.centres[0].y1) - 36) < 1e-9,
          "with a centre line down the middle when asked for, a little longer than the post");
    const Projection f = project(c, front, post);
    const Tally fs = tally(f, false);
    check(f.ok && only(fs, 4, 0) && rectangle(f, -10, 0, 10, 30) && f.centres.empty(),
          "the same from the front, where the seam of its face is one of the sides (" + said(fs) + ")");
    const DisplayList list = render(c, 0, post);
    int chain = 0;
    for (const Prim& p : list.prims) chain += p.style == Style::Centre && p.owner.kind == Owner::Kind::View && !p.dash.empty();
    check(chain == 1 && std::fabs(list.width - 210) < 1e-9 && std::fabs(list.height - 297) < 1e-9,
          "the centre line is drawn broken, on an A4 sheet standing up");
  }

  std::printf("\n-- dimensions hold on to what they measure\n");
  int length = 0;
  {
    const Projection f = project(a, aFront, box);
    fc::ElementKey left, right;
    const bool named = cornerAt(f, 0, 0, left) && cornerAt(f, 40, 0, right);
    check(named, "the two bottom corners of the front view have names");
    Dimension dim;
    dim.view = aFront;
    dim.kind = DimKind::Linear;
    dim.dir = DimDir::Horizontal;
    dim.refs = {Ref{left, RefPart::Whole}, Ref{right, RefPart::Whole}};
    dim.offset = -12;
    length = addDimension(a, 0, dim);
    const Dimension& kept = *findDimension(a.sheets[0], length);
    Measured m = measure(a, a.sheets[0], kept, box);
    check(m.ok && m.values.size() == 1 && std::fabs(m.values[0] - 40) < 1e-9 && m.text == "40.00",
          "between them it reads 40.00 (" + m.text + m.why + ")");
    const fc::Body longer = fc::makeBox(1, 50, 20, 10);
    m = measure(a, a.sheets[0], kept, longer);
    check(m.ok && m.text == "50.00", "the box made 50 long: it reads 50.00 (" + m.text + m.why + ")");
    m = measure(a, a.sheets[0], kept, post);
    check(!m.ok && m.lost && m.why == "Lost", "a model with no such corner: it says Lost, and reads nothing");

    const DisplayList list = render(a, 0, box);
    int lines = 0, heads = 0, texts = 0, others = 0;
    std::string reads;
    for (const Prim& p : list.prims) {
      if (!(p.owner == Owner{Owner::Kind::Dimension, length})) continue;
      if (p.kind == PK::Line) ++lines;
      else if (p.kind == PK::Polygon && p.points.size() == 3) ++heads;
      else if (p.kind == PK::Text) { ++texts; reads = p.text; }
      else ++others;
    }
    check(lines == 3 && heads == 2 && texts == 1 && others == 0 && reads == "40.00",
          "drawn, it is two extension lines, a dimension line, two arrowheads and its text (" + std::to_string(lines) +
          " lines, " + std::to_string(heads) + " heads, " + std::to_string(texts) + " texts)");
    bool level = false;
    for (const Prim& p : list.prims)
      level = level || (p.owner == Owner{Owner::Kind::Dimension, length} && p.kind == PK::Line &&
                        std::fabs(p.y1 - 138) < 1e-9 && std::fabs(p.y2 - 138) < 1e-9 && std::fabs(std::fabs(p.x2 - p.x1) - 40) < 1e-9);
    check(level, "the dimension line is 40 long on the sheet, 12 below the corners");
    check(list.dims.size() == 1 && list.dims[0].ok && list.dims[0].dim == length, "the sheet's list says what each dimension reads");
    const Owner hit = pick(list, 120, 138, 0.5);
    check(hit.kind == Owner::Kind::Dimension && hit.id == length, "a click on the dimension line picks the dimension");
    fc::ElementKey under;
    const ViewPlace* place = placeOf(list, aFront);
    const std::vector<Projection> views = projectSheet(a, 0, box);
    bool atCorner = false;
    if (place && !views.empty() && pickElement(views.front(), *place, 140, 150, 0.5, under))
      for (const NamedPoint& q : views.front().points)
        if (q.key == under) atCorner = std::hypot(q.x - 40, q.y) < 1e-6 && std::fabs(q.depth) < 1e-9;
    check(atCorner, "a click on a corner of the view is answered with that corner's name: the front one of the two there");
    // Dragged: it goes where it is put and still reads the same.
    Dimension dragged = kept;
    check(placeDimension(a, a.sheets[0], dragged, box, 125, 175) && std::fabs(dragged.offset - 25) < 1e-9 &&
          std::fabs(dragged.along - 5) < 1e-9, "dragged above the view, it stands 25 off and its text 5 along");
    Dimension noted = kept;
    noted.reference = true;
    m = measure(a, a.sheets[0], noted, box);
    check(m.ok && m.text == "(40.00)", "marked as for information only, it is written in brackets: " + m.text + m.why);
    // In the picture view every length is seen shortened: nothing is read there.
    Dimension slanted = kept;
    slanted.view = aIso;
    m = measure(a, a.sheets[0], slanted, box);
    check(!m.ok && !m.lost && m.why == "Not on an isometric view" && m.values.empty(),
          "the same dimension put on the isometric view reads nothing, and says why (" + m.why + ")");

    // A sheet copied: everything on the copy under new ids, and tied to the
    // copy's own views.
    Drawing two = a;
    const int before = two.nextId;
    const std::size_t copy = copySheet(two, 0);
    const bool copied = copy == 1 && two.sheets.size() == 2 && two.sheets[1].views.size() == 4 && two.sheets[1].dims.size() == 1;
    check(copied && two.nextId == before + 5 && two.sheets[1].views[0].id == before &&
          two.sheets[1].views[1].parent == before && two.sheets[1].dims[0].view == before &&
          two.sheets[1].dims[0].id == before + 4 && two.sheets[0].dims[0].id == length,
          "a copied sheet has its views and its dimension under new numbers, the dimension on the copied view");
    m = copied ? measure(two, two.sheets[1], two.sheets[1].dims[0], box) : Measured();
    check(m.ok && m.text == "40.00", "and the copy's dimension reads the same: " + m.text + m.why);
    check(copied && moveSheet(two, 1, 0) && two.sheets[0].views[0].id == before && two.sheets[1].views[0].id == aFront &&
          !moveSheet(two, 0, 2), "the copy moved to the front of the drawing is the first sheet");
    check(copied && removeDimension(two.sheets[0], before + 4) && two.sheets[0].dims.empty() &&
          !removeDimension(two.sheets[0], before + 4) && removeSheet(two, 0) && two.sheets.size() == 1 &&
          two.sheets[0].views[0].id == aFront && !removeSheet(two, 1),
          "its dimension taken off, then the sheet itself: the first one is left as it was");

    Dimension across;
    across.view = bFront;
    across.kind = DimKind::Diameter;
    across.refs = {Ref{rim, RefPart::Whole}};
    across.along = M_PI / 4;
    const int hole = addDimension(b, 0, across);
    const Measured d = measure(b, b.sheets[0], *findDimension(b.sheets[0], hole), holed);
    check(haveRim && d.ok && std::fabs(d.values[0] - 6) < 1e-9 && d.text == "\xC3\x98" "6.00",
          "a diameter on the hole's rim reads the hole's: " + d.text + d.why);
    Dimension toleranced = across;
    toleranced.kind = DimKind::Radius;
    toleranced.tolerance = Tolerance::PlusMinus;
    toleranced.plus = toleranced.minus = 0.1;
    toleranced.decimals = 1;
    toleranced.suffix = " TYP";
    const Measured r = measure(b, b.sheets[0], toleranced, holed);
    check(r.ok && r.text == "R3.0 \xC2\xB1" "0.1 TYP", "a radius with a tolerance and a word after it: " + r.text + r.why);
  }

  std::printf("\n-- notes and tables\n");
  {
    Note leader;
    leader.kind = NoteKind::Leader;
    leader.text = "Drill through";
    leader.x = 140; leader.y = 90;
    leader.tied = true;
    leader.view = bFront;
    leader.at = Ref{rim, RefPart::Centre};
    const int note = addNote(b, 0, leader);
    Note balloon;
    balloon.kind = NoteKind::Balloon;
    balloon.text = "1";
    balloon.x = 60; balloon.y = 150;
    balloon.px = 100; balloon.py = 125;
    const int bubble = addNote(b, 0, balloon);
    Table parts;
    parts.kind = TableKind::Parts;
    parts.x = 20; parts.y = 280;
    parts.rows = {{"1", "Block", "Steel", "1", "0.06 kg"}};
    const int table = addTable(b, 0, parts);
    const DisplayList list = render(b, 0, holed);
    bool points = false, ringed = false;
    int cells = 0;
    for (const Prim& p : list.prims) {
      // The leader's arrowhead has its point on the middle of the hole.
      if (p.owner == Owner{Owner::Kind::Note, note} && p.kind == PK::Polygon)
        points = points || std::hypot(p.points[0].x - 120, p.points[0].y - 125) < 1e-6;
      if (p.owner == Owner{Owner::Kind::Note, bubble} && p.kind == PK::Circle) ringed = true;
      if (p.owner == Owner{Owner::Kind::Table, table} && p.kind == PK::Text) ++cells;
    }
    check(points && list.lostNotes.empty(), "a note's leader points at the middle of the hole it is tied to");
    check(ringed && cells == 10, "a balloon is a number in a ring; a parts table is its heading and its rows");
    const DisplayList without = render(b, 0, box);
    bool lost = false;
    for (int id : without.lostNotes) lost = lost || id == note;
    check(lost, "the hole gone, the leader is counted lost");

    parts.rows.push_back({"2", "Bolt, \"M6\"", "Steel", "4"});
    check(tableToCSV(parts) == "No,Name,Material,Qty,Mass\n1,Block,Steel,1,0.06 kg\n2,\"Bolt, \"\"M6\"\"\",Steel,4,\n",
          "the parts table as comma-separated text, a cell with a comma or a quote in it in quotes");
    // A table of one's own has no heading and is as wide as its longest row.
    Drawing plain;
    addSheet(plain, "A4");
    Table own;
    own.kind = TableKind::Custom;
    own.x = 20; own.y = 100;
    own.rows = {{"a", "b", "c"}, {"d"}};
    const int mine = addTable(plain, 0, own);
    int words = 0, rules = 0;
    const DisplayList drawn = render(plain, 0, box);
    for (const Prim& p : drawn.prims) {
      if (!(p.owner == Owner{Owner::Kind::Table, mine})) continue;
      words += p.kind == PK::Text;
      rules += p.kind == PK::Line;
    }
    check(words == 4 && rules == 7 && tableToCSV(own) == "a,b,c\nd,,\n",
          "a custom table: its four cells and a grid of two rows by three columns (" + std::to_string(words) + " texts, " +
          std::to_string(rules) + " lines)");
    check(removeTable(plain.sheets[0], mine) && plain.sheets[0].tables.empty() && !removeNote(plain.sheets[0], mine),
          "and it can be taken off the sheet again");
  }

  std::printf("\n-- scales and the other picture views\n");
  {
    double s = 7;
    check(scaleFromText("1:2", s) && std::fabs(s - 0.5) < 1e-12 && scaleFromText(" 2 : 1 ", s) && std::fabs(s - 2) < 1e-12 &&
          scaleFromText("1/48", s) && std::fabs(s - 1.0 / 48) < 1e-15 && scaleFromText("0.25", s) && std::fabs(s - 0.25) < 1e-12,
          "a typed scale is read as a ratio, a fraction or a plain number");
    s = 7;
    check(!scaleFromText("", s) && !scaleFromText("1:0", s) && !scaleFromText("1:2x", s) && !scaleFromText("-2", s) &&
          !scaleFromText("big", s) && s == 7, "and anything else is turned down, the scale left as it was");
    check(scaleText(0.5) == "1:2" && scaleText(2) == "2:1" && scaleText(1) == "1:1", "a scale is written 1:2, 2:1, 1:1");
    Drawing c;
    addSheet(c, "A3");
    const int corner = addBaseView(c, 0, Facing::IsoBackLeft, 100, 100);
    gp_Ax3 seen;
    const double third = 1 / std::sqrt(3.0);
    check(viewFrame(c.sheets[0], *findView(c.sheets[0], corner), box, seen) && std::fabs(seen.Direction().X() + third) < 1e-12 &&
          std::fabs(seen.Direction().Y() - third) < 1e-12 && std::fabs(seen.Direction().Z() - third) < 1e-12 &&
          std::fabs(seen.YDirection().Z() - std::sqrt(2.0 / 3)) < 1e-12 && !findView(c.sheets[0], corner)->hidden,
          "the picture view from the back, the left and above looks from there, upright, with no hidden lines");
  }

  std::printf("\n-- written out\n");
  {
    const DisplayList list = render(b, 0, holed);
    // (Arrowheads go out as filled triangles, and any curve DXF has no entity
    // for as a polyline.)
    int lines = 0, circles = 0, texts = 0, hiddenLines = 0, heads = 0, runs = 0;
    for (const Prim& p : list.prims) {
      lines += p.kind == PK::Line; circles += p.kind == PK::Circle; texts += p.kind == PK::Text;
      heads += p.kind == PK::Polygon;
      runs += p.kind == PK::Polyline || p.kind == PK::Ellipse;
      hiddenLines += p.kind == PK::Line && p.style == Style::Hidden;
    }
    check(hiddenLines == 2, "the sheet has the hole's two hidden lines on it (" + std::to_string(hiddenLines) + ")");

    const std::string svg = toSVG(list);
    check(count(svg, "<line ") == lines && count(svg, "<circle ") == circles && count(svg, "<text ") == texts &&
          count(svg, "<polygon ") == heads,
          "SVG: every line, circle, arrowhead and text is there (" + std::to_string(count(svg, "<line ")) + " of " +
          std::to_string(lines) + " lines)");
    check(count(svg, "<g ") == count(svg, "</g>") && count(svg, "<g id=\"view-") == 4 && count(svg, "</svg>") == 1 &&
          svg.find("width=\"420mm\"") != std::string::npos && svg.find("viewBox=\"0 0 420 297\"") != std::string::npos,
          "in millimetres, a group for each of the four views");
    const std::size_t dashed = svg.find("<line class=\"hidden\"");
    const std::size_t close = dashed == std::string::npos ? dashed : svg.find("/>", dashed);
    check(dashed != std::string::npos && svg.substr(dashed, close - dashed).find("stroke-dasharray=\"3 1.5\"") != std::string::npos &&
          count(svg, "<line class=\"hidden\"") == 2, "its hidden lines are dashed");
    check(svg.find(">\xC3\x98" "6.00</text>") != std::string::npos, "and its text is text");

    const std::string dxf = toDXF(list);
    const auto pairs = pairsOf(dxf);
    int dLines = 0, dCircles = 0, dTexts = 0, dHidden = 0, dPolys = 0, dSolids = 0, dashes = 0;
    bool entities = false, hiddenLayer = false, inHiddenType = false, eof = false;
    for (std::size_t i = 0; i < pairs.size(); ++i) {
      const auto& [code, value] = pairs[i];
      if (code == 2 && i > 0 && pairs[i - 1].second == "SECTION") entities = value == "ENTITIES";
      if (code == 0) {
        inHiddenType = value == "LTYPE" && i + 1 < pairs.size() && pairs[i + 1].second == "HIDDEN";
        if (value == "LAYER" && i + 4 < pairs.size() && pairs[i + 1].second == "HIDDEN")
          hiddenLayer = pairs[i + 4].first == 6 && pairs[i + 4].second == "HIDDEN";
        eof = value == "EOF";
      }
      if (inHiddenType && code == 49) ++dashes;
      if (!entities || code != 0) continue;
      const std::string layer = i + 1 < pairs.size() && pairs[i + 1].first == 8 ? pairs[i + 1].second : std::string();
      dLines += value == "LINE"; dCircles += value == "CIRCLE"; dTexts += value == "TEXT"; dPolys += value == "POLYLINE";
      dHidden += value == "LINE" && layer == "HIDDEN";
      dSolids += value == "SOLID";
    }
    check(dLines == lines && dCircles == circles && dTexts == texts && dSolids == heads && dPolys == runs && eof,
          "DXF: read back, it has as many lines, circles, texts and arrowheads (" + std::to_string(dLines) + " of " +
          std::to_string(lines) + " lines)");
    check(dHidden == 2 && hiddenLayer && dashes == 2,
          "its hidden lines are on the layer HIDDEN, whose line type is dashes");
    check(dxf.find("%%c6.00") != std::string::npos, "and the diameter sign is written the way DXF writes it");
  }

  std::printf("\n-- saved and loaded\n");
  {
    Note words;
    words.text = "He said \"10 \\ 5\"\nand a second line";
    words.x = 30; words.y = 40.125;
    addNote(b, 0, words);
    b.sheets[0].title.title = "Block, drilled";
    b.sheets[0].title.drawnBy = "P. W.";
    addSheet(b, "Custom", true, 500, 300.5);
    addAuxiliaryView(b, 1, addBaseView(b, 1, Facing::Top, 100, 100), rim, 200, 100);
    b.look.unit = "in";
    b.look.dashScale = 0.5;
    b.sheets[0].dims[0].showUnit = true;
    b.sheets[1].name = "Spare \"B\"";
    b.sheets[1].border = false;
    b.sheets[0].views[2].hatchAngle = 1.25;
    const std::string text = drawingToText(b);
    Drawing loaded;
    std::string why;
    const bool ok = drawingFromText(text, loaded, &why);
    check(ok, "a drawing of two sheets is read back from its text" + (ok ? std::string() : ": " + why));
    check(ok && drawingToText(loaded) == text, "and is the same drawing: written again it is the same text");
    check(ok && loaded.sheets.size() == 2 && loaded.sheets[0].views.size() == 4 && loaded.sheets[0].dims.size() == 1 &&
          loaded.sheets[0].notes.size() == 3 && loaded.sheets[0].tables.size() == 1 && loaded.nextId == b.nextId &&
          std::fabs(loaded.sheets[1].height - 300.5) < 1e-12 && loaded.look.unit == "in",
          "sheets, views, dimensions, notes and tables are all there");
    check(ok && loaded.sheets[0].notes.back().text == words.text && loaded.sheets[0].title.title == "Block, drilled",
          "words with quotes, a backslash and a new line in them come back as they were");
    check(ok && loaded.sheets[1].name == "Spare \"B\"" && !loaded.sheets[1].border && loaded.sheets[0].border &&
          loaded.look.dashScale == 0.5 && loaded.sheets[0].views[2].hatchAngle == 1.25,
          "a sheet's name, its border switched off, the dash scale and a hatch angle come back too");
    // A drawing saved before those were added has shorter lines, and opens.
    Drawing older;
    check(drawingFromText("drawing 1 2\nlook 3.5 3 1 1.5 0.5 0.25 \"mm\" 400\nsheet \"A4\" 297 210 1 10 1 0 1\nend\n", older, &why) &&
          older.sheets.size() == 1 && older.sheets[0].border && older.sheets[0].name.empty() && older.look.dashScale == 1 &&
          older.nextId == 2, "a drawing saved without them opens with each as it is by default");
    check(!drawingFromText("drawing 1 2\nsheet \"Custom\" inf 210 1 10 1 0 1\nend\n", older, &why) && older.sheets.size() == 1,
          "a sheet of no width that can be is turned down (" + why + ")");
    check(ok && loaded.sheets[0].dims[0].refs.size() == 1 && loaded.sheets[0].dims[0].refs[0].key == rim &&
          loaded.sheets[1].views.back().edge == rim && loaded.sheets[0].views[2].flip,
          "and what a dimension measures comes back by the same name");
    const Measured m = ok ? measure(loaded, loaded.sheets[0], loaded.sheets[0].dims[0], holed) : Measured();
    check(m.ok && m.text == "\xC3\x98" "6.00 in" , "the loaded dimension still reads the hole: " + m.text + m.why);

    Drawing untouched = a;
    check(!drawingFromText("drawing 1 5\nsheet \"A3\" 420\nend\n", untouched, &why) && untouched.sheets.size() == a.sheets.size() &&
          !why.empty(), "text that is not a whole drawing is turned down (" + why + "), and nothing is changed");
  }

  std::printf("\n%s (%d failure%s)\n", failures ? "FAILED" : "PASSED", failures, failures == 1 ? "" : "s");
  return failures ? 1 : 0;
}
