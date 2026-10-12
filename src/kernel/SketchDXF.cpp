#include "SketchDXF.hpp"
#include "Numbers.hpp"
#include "SketchShape.hpp"

#include <array>
#include <functional>
#include <tuple>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <map>
#include <sstream>

namespace fc {

using sketch::EntityId;
using sketch::GeomType;

namespace {

// Ends of an entity as (part, x, y). A circle has none.
std::vector<std::tuple<int, double, double>> endsOf(const sketch::Sketch& s, const sketch::Entity& e) {
  std::vector<std::tuple<int, double, double>> out;
  double x, y;
  switch (e.type) {
    case GeomType::Line:
    case GeomType::Arc:
      for (int part : {0, 1}) if (s.pointAt(e.id, part, x, y)) out.emplace_back(part, x, y);
      break;
    case GeomType::BSpline: {
      std::vector<std::pair<double, double>> poles;
      if (s.splinePoles(e.id, poles) && poles.size() >= 2) {
        // A clamped spline starts and ends on its end poles, and a spline's
        // parts are its poles.
        out.emplace_back(0, poles.front().first, poles.front().second);
        out.emplace_back(int(poles.size()) - 1, poles.back().first, poles.back().second);
      }
      break;
    }
    default: break;
  }
  return out;
}

}  // namespace

int joinEnds(sketch::Sketch& s, const std::vector<EntityId>& added, double tol) {
  // Bucket every end on a grid of the tolerance; ends in the same or a
  // neighbouring bucket within tol are the same point.
  struct End { EntityId id; int part; double x, y; };
  std::vector<End> ends;
  for (const auto& e : s.entities())
    for (auto [part, x, y] : endsOf(s, e)) ends.push_back({e.id, part, x, y});
  std::map<std::pair<long long, long long>, std::vector<std::size_t>> grid;
  auto cell = [&](double v) { return (long long)std::floor(v / tol); };
  for (std::size_t i = 0; i < ends.size(); ++i) grid[{cell(ends[i].x), cell(ends[i].y)}].push_back(i);
  std::vector<bool> isNew(ends.size(), false);
  for (std::size_t i = 0; i < ends.size(); ++i)
    isNew[i] = std::find(added.begin(), added.end(), ends[i].id) != added.end();
  // Union-find, so each cluster of meeting ends is chained once, not n^2 times.
  std::vector<std::size_t> parent(ends.size());
  for (std::size_t i = 0; i < parent.size(); ++i) parent[i] = i;
  std::function<std::size_t(std::size_t)> root = [&](std::size_t i) {
    return parent[i] == i ? i : parent[i] = root(parent[i]);
  };
  int made = 0;
  for (std::size_t i = 0; i < ends.size(); ++i) {
    if (!isNew[i]) continue;
    const long long cx = cell(ends[i].x), cy = cell(ends[i].y);
    for (long long gx = cx - 1; gx <= cx + 1; ++gx)
      for (long long gy = cy - 1; gy <= cy + 1; ++gy) {
        auto it = grid.find({gx, gy});
        if (it == grid.end()) continue;
        for (std::size_t j : it->second) {
          if (j == i || ends[j].id == ends[i].id) continue;
          if (std::hypot(ends[i].x - ends[j].x, ends[i].y - ends[j].y) > tol) continue;
          const std::size_t a = root(i), b = root(j);
          if (a == b) continue;
          parent[a] = b;
          s.constrain(sketch::ConstraintType::Coincident, {ends[i].id, ends[j].id}, {ends[i].part, ends[j].part});
          ++made;
        }
      }
  }
  return made;
}

bool exportSketchDXF(const sketch::Sketch& s, const std::string& path, std::string* error) {
  std::ofstream o(path);
  if (!o) { if (error) *error = "cannot write " + path; return false; }
  o.precision(12);
  auto g = [&](int code, const auto& v) { o << code << "\n" << v << "\n"; };
  g(0, "SECTION"); g(2, "HEADER"); g(9, "$INSUNITS"); g(70, 4); g(0, "ENDSEC");
  g(0, "SECTION"); g(2, "TABLES");
  g(0, "TABLE"); g(2, "LAYER"); g(70, 2);
  g(0, "LAYER"); g(2, "0"); g(70, 0); g(62, 7); g(6, "CONTINUOUS");
  g(0, "LAYER"); g(2, "CONSTRUCTION"); g(70, 0); g(62, 3); g(6, "CONTINUOUS");
  g(0, "ENDTAB"); g(0, "ENDSEC");
  g(0, "SECTION"); g(2, "ENTITIES");
  auto line = [&](const char* layer, double x1, double y1, double x2, double y2) {
    g(0, "LINE"); g(8, layer); g(10, x1); g(20, y1); g(30, 0.0); g(11, x2); g(21, y2); g(31, 0.0);
  };
  for (const auto& e : s.entities()) {
    // The sketch's origin, where it has been made a point to constrain to,
    // is not part of the drawing.
    if (e.projected == "origin") continue;
    const char* layer = e.construction ? "CONSTRUCTION" : "0";
    switch (e.type) {
      case GeomType::Point: {
        double x, y;
        if (s.pointAt(e.id, 0, x, y)) { g(0, "POINT"); g(8, layer); g(10, x); g(20, y); g(30, 0.0); }
        break;
      }
      case GeomType::Line: {
        double a, b, c, d;
        if (s.lineOf(e.id, a, b, c, d)) line(layer, a, b, c, d);
        break;
      }
      case GeomType::Circle: {
        double cx, cy, r;
        if (s.circleOf(e.id, cx, cy, r)) { g(0, "CIRCLE"); g(8, layer); g(10, cx); g(20, cy); g(30, 0.0); g(40, r); }
        break;
      }
      case GeomType::Arc: {
        double cx, cy, sx, sy, ex, ey;
        if (!s.pointAt(e.id, 2, cx, cy) || !s.pointAt(e.id, 0, sx, sy) || !s.pointAt(e.id, 1, ex, ey)) break;
        g(0, "ARC"); g(8, layer); g(10, cx); g(20, cy); g(30, 0.0); g(40, std::hypot(sx - cx, sy - cy));
        g(50, std::atan2(sy - cy, sx - cx) * 180 / M_PI); g(51, std::atan2(ey - cy, ex - cx) * 180 / M_PI);
        break;
      }
      case GeomType::Text: {
        double x, y, turned = e.textAngle;
        if (!s.pointAt(e.id, 0, x, y)) break;
        // In a box, where the box puts it: the start of its baseline.
        if (!e.textBox.empty()) textPlace(s, e.id, x, y, turned);
        g(0, "TEXT"); g(8, layer); g(10, x); g(20, y); g(30, 0.0); g(40, e.textHeight);
        g(1, e.text); g(50, turned * 180 / M_PI);
        break;
      }
      default: {
        // Ellipses and splines: as a run of lines, close enough to cut from.
        const auto pts = polylineOf(s, e.id);
        for (std::size_t i = 0; i + 1 < pts.size(); ++i)
          line(layer, pts[i].first, pts[i].second, pts[i + 1].first, pts[i + 1].second);
        break;
      }
    }
  }
  g(0, "ENDSEC"); g(0, "EOF");
  return bool(o);
}

DrawingImport importDXF(sketch::Sketch& s, const std::string& path, double dx, double dy) {
  DrawingImport rep;
  std::ifstream in(path);
  if (!in) { rep.error = "cannot open " + path; return rep; }
  // The file as (code, value) pairs.
  std::vector<std::pair<int, std::string>> pairs;
  std::string a, b;
  while (std::getline(in, a) && std::getline(in, b)) {
    auto trim = [](std::string& t) {
      while (!t.empty() && (t.back() == '\r' || t.back() == ' ' || t.back() == '\t')) t.pop_back();
      std::size_t i = 0;
      while (i < t.size() && (t[i] == ' ' || t[i] == '\t')) ++i;
      t = t.substr(i);
    };
    trim(a); trim(b);
    // A byte-order mark in front of the first line, as some editors write.
    if (pairs.empty() && a.size() >= 3 && a.compare(0, 3, "\xEF\xBB\xBF") == 0) { a = a.substr(3); trim(a); }
    // Blank lines after the last pair are the end of the file, not a fault.
    if (a.empty() && b.empty()) continue;
    try { pairs.emplace_back(std::stoi(a), b); } catch (...) { rep.error = "not a DXF file"; return rep; }
  }
  if (pairs.empty()) { rep.error = "empty file"; return rep; }

  // Units from the header: $INSUNITS, every one the format lists (anything
  // left out here was read as millimetres: a micron drawing a thousand times
  // too big).
  double k = 1.0;
  for (std::size_t i = 0; i + 1 < pairs.size(); ++i)
    if (pairs[i].first == 9 && pairs[i].second == "$INSUNITS" && pairs[i + 1].first == 70) {
      switch (std::atoi(pairs[i + 1].second.c_str())) {
        case 1: k = 25.4; break;            // inches
        case 2: k = 304.8; break;           // feet
        case 3: k = 1609344; break;         // miles
        case 5: k = 10; break;              // centimetres
        case 6: k = 1000; break;            // metres
        case 7: k = 1e6; break;             // kilometres
        case 8: k = 2.54e-5; break;         // microinches
        case 9: k = 0.0254; break;          // mils
        case 10: k = 914.4; break;          // yards
        case 11: k = 1e-7; break;           // angstroms
        case 12: k = 1e-6; break;           // nanometres
        case 13: k = 1e-3; break;           // microns
        case 14: k = 100; break;            // decimetres
        case 15: k = 1e4; break;            // decametres
        case 16: k = 1e5; break;            // hectometres
        default: k = 1; break;              // millimetres, or none declared
      }
    }
  auto X = [&](double v) { return v * k + dx; };
  auto Y = [&](double v) { return v * k + dy; };

  std::vector<EntityId> added;
  auto arcThrough = [&](double x1, double y1, double x2, double y2, double bulge) {
    // A polyline bulge: tan(quarter of the included angle), positive CCW.
    const double theta = 4 * std::atan(std::fabs(bulge));
    const double chord = std::hypot(x2 - x1, y2 - y1);
    if (chord < 1e-12) return;
    const double r = chord / (2 * std::sin(theta / 2));
    const double mx = (x1 + x2) / 2, my = (y1 + y2) / 2;
    const double h = r * std::cos(theta / 2);
    // The centre is to the left of the chord for a CCW arc.
    double nx = -(y2 - y1) / chord, ny = (x2 - x1) / chord;
    if (bulge < 0) { nx = -nx; ny = -ny; }
    // Past half a turn h is negative of its own accord, which puts the centre
    // on the far side of the chord where it belongs.
    const double cx = mx + nx * h, cy = my + ny * h;
    double a0 = std::atan2(y1 - cy, x1 - cx), a1 = std::atan2(y2 - cy, x2 - cx);
    if (bulge < 0) std::swap(a0, a1);
    while (a1 <= a0) a1 += 2 * M_PI;
    added.push_back(s.addArc(cx, cy, std::fabs(r), a0, a1));
  };

  // Walk the ENTITIES section only: BLOCKS hold definitions, not drawing.
  bool inEntities = false;
  for (std::size_t i = 0; i < pairs.size(); ++i) {
    if (pairs[i].first == 2 && i > 0 && pairs[i - 1].second == "SECTION") { inEntities = pairs[i].second == "ENTITIES"; continue; }
    if (!inEntities || pairs[i].first != 0) continue;
    const std::string type = pairs[i].second;
    if (type == "ENDSEC" || type == "SEQEND" || type == "VERTEX") continue;
    // The entity's group codes, up to the next 0.
    std::size_t j = i + 1;
    std::multimap<int, std::string> gc;
    std::vector<std::pair<int, std::string>> seq;
    for (; j < pairs.size() && pairs[j].first != 0; ++j) { gc.emplace(pairs[j].first, pairs[j].second); seq.push_back(pairs[j]); }
    auto num = [&](int code, double dflt = 0) {
      auto it = gc.find(code);
      return it == gc.end() ? dflt : numberOr(it->second);
    };
    bool construction = false;
    if (auto it = gc.find(8); it != gc.end()) construction = it->second == "CONSTRUCTION";
    const std::size_t before = added.size();
    // Circles, arcs, polylines and text are stored in the entity's own
    // coordinates, looked at along its extrusion direction. Along -Z -- what
    // a CAD program writes for anything that has been mirrored -- their X
    // runs the other way and so do their angles and bulges. Taken as world
    // coordinates, a mirrored arc landed on the wrong side of the drawing.
    const bool mirrored = num(230, 1) < -0.5 && std::fabs(num(210)) < 1e-6 && std::fabs(num(220)) < 1e-6;
    auto OX = [&](double v) { return X(mirrored ? -v : v); };
    if (type == "LINE") {
      added.push_back(s.addLine(X(num(10)), Y(num(20)), X(num(11)), Y(num(21))));
    } else if (type == "CIRCLE") {
      added.push_back(s.addCircle(OX(num(10)), Y(num(20)), num(40) * k));
    } else if (type == "ARC") {
      double a0 = num(50) * M_PI / 180, a1 = num(51) * M_PI / 180;
      if (mirrored) { const double was0 = a0; a0 = M_PI - a1; a1 = M_PI - was0; }
      while (a1 <= a0) a1 += 2 * M_PI;
      added.push_back(s.addArc(OX(num(10)), Y(num(20)), num(40) * k, a0, a1));
    } else if (type == "POINT") {
      added.push_back(s.addPoint(X(num(10)), Y(num(20))));
    } else if (type == "TEXT" || type == "MTEXT") {
      std::string t = gc.count(1) ? gc.find(1)->second : std::string();
      if (type == "MTEXT") {
        // Drop formatting codes; keep the first line.
        if (const auto p = t.find("\\P"); p != std::string::npos) t = t.substr(0, p);
        if (const auto semi = t.rfind(';'); t.rfind('\\', 0) == 0 && semi != std::string::npos) t = t.substr(semi + 1);
      }
      if (!t.empty())
        added.push_back(s.addText(OX(num(10)), Y(num(20)), t, "DejaVu Sans", std::max(0.01, num(40, 2.5) * k),
                                  num(50) * M_PI / 180));
    } else if (type == "LWPOLYLINE") {
      std::vector<std::array<double, 3>> v;   // x, y, bulge
      for (const auto& [c, val] : seq) {
        if (c == 10) v.push_back({OX(numberOr(val)), 0, 0});
        else if (c == 20 && !v.empty()) v.back()[1] = Y(numberOr(val));
        else if (c == 42 && !v.empty()) v.back()[2] = mirrored ? -numberOr(val) : numberOr(val);
      }
      const bool closed = (int(num(70)) & 1) != 0;
      for (std::size_t q = 0; q + (closed ? 0 : 1) < v.size(); ++q) {
        const auto& p0 = v[q];
        const auto& p1 = v[(q + 1) % v.size()];
        // A closed outline that also repeats its first corner has a side of
        // no length: not a line.
        if (std::hypot(p1[0] - p0[0], p1[1] - p0[1]) < 1e-9) continue;
        if (std::fabs(p0[2]) < 1e-12) added.push_back(s.addLine(p0[0], p0[1], p1[0], p1[1]));
        else arcThrough(p0[0], p0[1], p1[0], p1[1], p0[2]);
      }
    } else if (type == "POLYLINE") {
      // Old-style: VERTEX entities follow until SEQEND.
      const bool closed = (int(num(70)) & 1) != 0;
      std::vector<std::array<double, 3>> v;
      std::size_t q = j;
      while (q < pairs.size() && !(pairs[q].first == 0 && pairs[q].second == "SEQEND")) {
        if (pairs[q].first == 0 && pairs[q].second == "VERTEX") v.push_back({0, 0, 0});
        else if (!v.empty() && pairs[q].first == 10) v.back()[0] = OX(numberOr(pairs[q].second));
        else if (!v.empty() && pairs[q].first == 20) v.back()[1] = Y(numberOr(pairs[q].second));
        else if (!v.empty() && pairs[q].first == 42) v.back()[2] = mirrored ? -numberOr(pairs[q].second) : numberOr(pairs[q].second);
        ++q;
      }
      for (std::size_t m = 0; m + (closed ? 0 : 1) < v.size(); ++m) {
        const auto& p0 = v[m];
        const auto& p1 = v[(m + 1) % v.size()];
        if (std::hypot(p1[0] - p0[0], p1[1] - p0[1]) < 1e-9) continue;
        if (std::fabs(p0[2]) < 1e-12) added.push_back(s.addLine(p0[0], p0[1], p1[0], p1[1]));
        else arcThrough(p0[0], p0[1], p1[0], p1[1], p0[2]);
      }
      j = q;
    } else if (type == "ELLIPSE") {
      const double cx = X(num(10)), cy = Y(num(20));
      const double mx = num(11) * k, my = num(21) * k, ratio = num(40, 1);
      // An ellipse is in world coordinates, but seen along -Z its parameter
      // runs clockwise: the same arc, described from the other end.
      const double t0 = mirrored ? -num(42, 2 * M_PI) : num(41, 0), t1 = mirrored ? -num(41, 0) : num(42, 2 * M_PI);
      const double a = std::hypot(mx, my), bmin = a * ratio, ang = std::atan2(my, mx);
      if (std::fabs(t1 - t0 - 2 * M_PI) < 1e-6 || (std::fabs(t0) < 1e-9 && std::fabs(t1) < 1e-9)) {
        const double c = std::sqrt(std::max(0.0, a * a - bmin * bmin));
        added.push_back(s.addEllipse(cx, cy, cx + c * std::cos(ang), cy + c * std::sin(ang), bmin));
      } else {
        double e1 = t1;
        while (e1 <= t0) e1 += 2 * M_PI;
        const int n = std::max(8, int(32 * (e1 - t0) / M_PI));
        double px = 0, py = 0;
        for (int m = 0; m <= n; ++m) {
          const double t = t0 + (e1 - t0) * m / n;
          const double x = cx + a * std::cos(t) * std::cos(ang) - bmin * std::sin(t) * std::sin(ang);
          const double y = cy + a * std::cos(t) * std::sin(ang) + bmin * std::sin(t) * std::cos(ang);
          if (m) added.push_back(s.addLine(px, py, x, y));
          px = x; py = y;
        }
      }
    } else if (type == "SPLINE") {
      std::vector<std::pair<double, double>> poles, fits;
      std::vector<double> knots, weights;
      for (const auto& [c, val] : seq) {
        if (c == 10) poles.push_back({X(numberOr(val)), 0});
        else if (c == 20 && !poles.empty()) poles.back().second = Y(numberOr(val));
        else if (c == 11) fits.push_back({X(numberOr(val)), 0});
        else if (c == 21 && !fits.empty()) fits.back().second = Y(numberOr(val));
        else if (c == 40) knots.push_back(numberOr(val));
        else if (c == 41) weights.push_back(numberOr(val, 1));
      }
      const int deg = int(num(71, 3));
      // A weighted (rational) spline -- how a file holds an exact arc or
      // ellipse as a spline -- is not the curve its poles alone describe.
      bool weighted = false;
      if (weights.size() == poles.size())
        for (double w : weights) if (std::fabs(w - 1) > 1e-9) weighted = true;
      if (!weighted) weights.assign(poles.size(), 1.0);
      // Our splines are clamped with uniform inner knots; a file spline that
      // is too is taken as it stands, anything else becomes a line run along
      // the real curve.
      bool uniform = !weighted && poles.size() >= 2 && deg == std::min(3, int(poles.size()) - 1) &&
                     knots.size() == poles.size() + std::size_t(deg) + 1;
      if (uniform) {
        const double k0 = knots[std::size_t(deg)], k1 = knots[knots.size() - std::size_t(deg) - 1];
        const int inner = int(poles.size()) - deg;
        for (int m = 0; m <= inner && uniform; ++m) {
          const double want = k0 + (k1 - k0) * m / inner;
          if (std::fabs(knots[std::size_t(deg + m)] - want) > 1e-6 * std::max(1.0, std::fabs(k1 - k0))) uniform = false;
        }
      }
      if (uniform) added.push_back(s.addSpline(poles));
      else if (poles.size() >= 2 && knots.size() == poles.size() + std::size_t(deg) + 1) {
        // De Boor on the file's own knots.
        const double k0 = knots[std::size_t(deg)], k1 = knots[poles.size()];
        const int n = 24 * int(poles.size());
        double px = 0, py = 0;
        for (int m = 0; m <= n; ++m) {
          const double t = std::min(k0 + (k1 - k0) * m / n, k1 - 1e-12);
          std::size_t span = std::size_t(deg);
          while (span + 1 < poles.size() && t >= knots[span + 1]) ++span;
          // In homogeneous coordinates (x w, y w, w), so weights count.
          std::vector<std::array<double, 3>> d(std::size_t(deg + 1));
          for (int r = 0; r <= deg; ++r) {
            const std::size_t at = span - std::size_t(deg) + std::size_t(r);
            d[std::size_t(r)] = {poles[at].first * weights[at], poles[at].second * weights[at], weights[at]};
          }
          for (int r = 1; r <= deg; ++r)
            for (int q = deg; q >= r; --q) {
              const std::size_t i0 = span - std::size_t(deg) + std::size_t(q);
              const double lo = knots[i0], hi = knots[i0 + std::size_t(deg) + 1 - std::size_t(r)];
              const double al = hi > lo ? (t - lo) / (hi - lo) : 0;
              for (int c = 0; c < 3; ++c)
                d[std::size_t(q)][std::size_t(c)] = d[std::size_t(q - 1)][std::size_t(c)] * (1 - al) + d[std::size_t(q)][std::size_t(c)] * al;
            }
          const double w = std::fabs(d[std::size_t(deg)][2]) > 1e-300 ? d[std::size_t(deg)][2] : 1.0;
          const std::pair<double, double> pt{d[std::size_t(deg)][0] / w, d[std::size_t(deg)][1] / w};
          if (m) added.push_back(s.addLine(px, py, pt.first, pt.second));
          px = pt.first; py = pt.second;
        }
      } else if (fits.size() >= 2) {
        // Only the points it passes through: a smooth curve through them, as
        // the program that wrote the file drew it -- not the chords between.
        if (fits.size() >= 3) added.push_back(s.addFitSpline(fits));
        else added.push_back(s.addLine(fits[0].first, fits[0].second, fits[1].first, fits[1].second));
      } else {
        rep.skipped++;
      }
    } else if (type != "ENDBLK" && type != "BLOCK" && type != "EOF" && type != "SECTION") {
      rep.skipped++;
    }
    if (construction)
      for (std::size_t m = before; m < added.size(); ++m) s.setConstruction(added[m], true);
    i = j - 1;
  }
  rep.entities = int(added.size());
  // A tolerance relative to the drawing, so a 0.001 mm gap in a 1 m drawing
  // still closes and a 0.1 mm detail is not merged away.
  double ext = 1;
  for (const auto& e : s.entities())
    for (const auto& p : polylineOf(s, e.id)) ext = std::max({ext, std::fabs(p.first), std::fabs(p.second)});
  rep.joined = joinEnds(s, added, std::max(1e-6, ext * 1e-7));
  rep.ok = rep.entities > 0;
  if (!rep.ok && rep.error.empty()) rep.error = "no drawing found in the file";
  return rep;
}

}  // namespace fc
