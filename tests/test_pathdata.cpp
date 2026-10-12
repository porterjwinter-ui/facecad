// SVG path data -> QPainterPath. Checked against geometry that can be worked
// out by hand: bounding boxes, areas via containment sampling, endpoints.
#include "PathData.hpp"

#include <QRectF>

#include <cmath>
#include <cstdio>
#include <string>

static int failures = 0;
static void check(bool ok, const std::string& w) {
  std::printf("  %-64s %s\n", w.c_str(), ok ? "ok" : "FAIL");
  if (!ok) failures++;
}
static bool near(double a, double b, double tol = 1e-6) { return std::fabs(a - b) < tol; }
static bool rectNear(const QRectF& r, double x, double y, double w, double h, double tol = 1e-3) {
  return near(r.x(), x, tol) && near(r.y(), y, tol) && near(r.width(), w, tol) && near(r.height(), h, tol);
}
// Area of a closed path by sampling containment on a fine grid.
static double area(const QPainterPath& p, double step = 0.02) {
  const QRectF b = p.boundingRect();
  long n = 0;
  for (double y = b.top() + step / 2; y < b.bottom(); y += step)
    for (double x = b.left() + step / 2; x < b.right(); x += step)
      if (p.contains(QPointF(x, y))) n++;
  return n * step * step;
}

int main() {
  std::printf("svg path data\n");
  bool ok = false;

  QPainterPath sq = pathdata::parse("M2 2 H10 V10 H2 Z", &ok);
  check(ok, "absolute M H V Z parses");
  check(rectNear(sq.boundingRect(), 2, 2, 8, 8), "and is the 8x8 square it describes");
  check(near(area(sq), 64, 0.5), "with an area of 64");

  QPainterPath rel = pathdata::parse("m2 2 h8 v8 h-8 z", &ok);
  check(ok && rectNear(rel.boundingRect(), 2, 2, 8, 8), "the relative form gives the same square");

  QPainterPath poly = pathdata::parse("M0 0 10 0 10 5 0 5z", &ok);
  check(ok && rectNear(poly.boundingRect(), 0, 0, 10, 5),
        "coordinate pairs after M are implicit lines");

  // Numbers that abut, as real exporters write them.
  QPainterPath tight = pathdata::parse("M.5.5l1-1 1.5.5", &ok);
  check(ok, "abutting numbers ('.5.5', '1-1') parse");
  check(near(tight.currentPosition().x(), 3.0) && near(tight.currentPosition().y(), 0.0),
        "and land where the grammar says: (3, 0)");

  // A full circle from two half-turn arcs: radius 5 about (12, 12).
  QPainterPath circle = pathdata::parse("M7 12a5 5 0 1 0 10 0a5 5 0 1 0-10 0z", &ok);
  check(ok, "arcs parse, with flags and coordinates run together");
  check(rectNear(circle.boundingRect(), 7, 7, 10, 10, 0.02), "two half arcs bound a 10x10 circle");
  check(near(area(circle), M_PI * 25, 0.6), "whose area is pi r^2");

  // Packed arc flags: "011 1" is large=0 sweep=1 then x=1.
  QPainterPath packed = pathdata::parse("M0 0a1 1 0 011 1", &ok);
  check(ok && near(packed.currentPosition().x(), 1) && near(packed.currentPosition().y(), 1),
        "packed arc flags are single characters");

  // A rotated ellipse arc must respect its rotation: a 4x1 ellipse turned 90
  // degrees is tall, not wide.
  QPainterPath tall = pathdata::parse("M0 -4 A4 1 90 1 1 0 4 A4 1 90 1 1 0 -4 Z", &ok);
  check(ok && rectNear(tall.boundingRect(), -1, -4, 2, 8, 0.05),
        "x-axis-rotation turns the ellipse");

  // Radii too small to reach are scaled up, per the SVG rules, not dropped.
  QPainterPath stretched = pathdata::parse("M0 0 A1 1 0 0 1 10 0", &ok);
  check(ok && near(stretched.currentPosition().x(), 10) &&
        near(stretched.boundingRect().height(), 5, 0.05),
        "an arc with radii too small becomes a semicircle spanning the chord");

  // Smooth curves reflect the previous control point.
  QPainterPath wave = pathdata::parse("M0 0 C0 10 10 10 10 0 S20 -10 20 0", &ok);
  check(ok && near(wave.currentPosition().x(), 20), "C then S parses to its end point");
  check(wave.boundingRect().top() < -5 && wave.boundingRect().bottom() > 5,
        "and S reflects the control point, so the wave swings both ways");

  QPainterPath quad = pathdata::parse("M0 0 Q5 10 10 0 T20 0", &ok);
  check(ok && near(quad.currentPosition().x(), 20) && quad.boundingRect().top() < -2,
        "Q then T reflects likewise");

  pathdata::parse("M0 0 L10", &ok);
  check(!ok, "a truncated path reports failure");
  pathdata::parse("M0 0 X5 5", &ok);
  check(!ok, "an unknown command reports failure");
  pathdata::parse("", &ok);
  check(ok, "an empty string is an empty path, not an error");

  std::printf("%s (%d failure%s)\n", failures ? "FAILED" : "PASSED", failures,
              failures == 1 ? "" : "s");
  return failures ? 1 : 0;
}
