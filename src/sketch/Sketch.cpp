#include "Sketch.hpp"
#include <limits>
#include "Numbers.hpp"

#include "Diagnosis.hpp"
#include "GCS.h"

#include <algorithm>
#include <cctype>
#include <functional>
#include <map>
#include <string>
#include <initializer_list>
#include <cmath>
#include <random>
#include <set>

namespace fc::sketch {

bool Constraint::isDimension() const {
  switch (type) {
    case ConstraintType::Distance:  case ConstraintType::DistanceX:
    case ConstraintType::DistanceY: case ConstraintType::Radius:
    case ConstraintType::Diameter:  case ConstraintType::Angle:
    case ConstraintType::Offset:
      return true;
    case ConstraintType::CoordinateX: case ConstraintType::CoordinateY:
      return true;
    default: return false;
  }
}

int offsetFlags(int part) { return part <= -16 ? -part - 16 : 0; }
int offsetPart(int flags) { return -(16 + flags); }

struct Sketch::Impl {
  GCS::System sys;
  // Geometry handed to the solver, holding raw pointers into Sketch::myParams.
  std::map<EntityId, GCS::Point>  points;
  std::map<EntityId, GCS::Line>   lines;
  std::map<EntityId, GCS::Circle> circles;
  std::map<EntityId, GCS::Arc>    arcs;
  std::map<EntityId, GCS::Ellipse> ellipses;
  // Endpoints of lines and arcs, addressable as points for coincidence.
  std::map<std::pair<EntityId,int>, GCS::Point> parts;

  // --- drag -------------------------------------------------------------
  // The points being pulled, and where each should go. planegcs holds raw
  // double* into `dragTargets`, so it is a deque: a vector would reallocate
  // and dangle every one as points are added.
  std::vector<std::pair<EntityId,int>> dragParts;
  std::deque<double> dragTargets;
  // Each target's offset from the point the user grabbed, so several points
  // keep their arrangement as they move.
  std::vector<std::pair<double,double>> dragOffsets;
  // A circle grabbed by its rim: the cursor is a point ON the circle, so the
  // radius follows it when the radius is free and the centre does when it is
  // not.
  EntityId dragRim = 0;
  // Where the cursor was when the solver's reference pose was last taken, and
  // how far the first frame moved. planegcs solves every frame from that
  // reference, which is what makes a drag repeatable; once the cursor is far
  // from it the reference is retaken, as FreeCAD's sketcher does.
  double dragInitX = 0, dragInitY = 0, dragFirstStep = 0;
  // The pose after the last frame that solved. A frame that does not solve
  // leaves the geometry HERE, not back where the gesture began.
  std::vector<double> dragGood;
  // The target angle for each tangent-via-point constraint. Same reason: the
  // solver keeps a raw double* into this, so it has to outlive the solve. A
  // std::map is used rather than a vector because the addresses must not move
  // when another entry is added.
  std::map<ConstraintId, double> viaAngle;
  // Set by probe() so rebuildSolver can register a SUBSET of the constraints
  // without touching myConstraints. Erasing from that vector instead would
  // dangle the `&c.value` pointers the solver already holds.
  std::set<ConstraintId> active;
  bool filtered = false;
};

Sketch::Sketch() : myImpl(new Impl) {}
Sketch::~Sketch() { delete myImpl; }

int Sketch::alloc(double v) { myParams.push_back(v); return int(myParams.size()) - 1; }

// ---------------------------------------------------------------- geometry

EntityId Sketch::addPoint(double x, double y) {
  Entity e;
  e.id = myNextEntity++;
  e.type = GeomType::Point;
  e.name = "Point" + std::to_string(e.id);
  e.params = { alloc(x), alloc(y) };
  myEntities.push_back(e);
  return e.id;
}

EntityId Sketch::addText(double x, double y, const std::string& text, const std::string& font,
                         double height, double angle, bool bold, bool italic) {
  Entity e;
  e.id = myNextEntity++;
  e.type = GeomType::Text;
  e.name = "Text" + std::to_string(e.id);
  e.params = { alloc(x), alloc(y) };
  e.text = text; e.font = font; e.textHeight = height; e.textAngle = angle;
  e.bold = bold; e.italic = italic;
  myEntities.push_back(e);
  return e.id;
}

bool Sketch::setTextProps(EntityId id, const std::string& text, const std::string& font,
                          double height, double angle, bool bold, bool italic) {
  for (auto& e : myEntities)
    if (e.id == id && e.type == GeomType::Text) {
      e.text = text; e.font = font; e.textHeight = height; e.textAngle = angle;
      e.bold = bold; e.italic = italic;
      return true;
    }
  return false;
}

void Sketch::transformEntities(const std::vector<EntityId>& ids, double cx, double cy, double angle, double scale,
                               double dx, double dy) {
  const double ca = std::cos(angle), sa = std::sin(angle);
  auto map = [&](int ix, int iy) {
    double& x = myParams[std::size_t(ix)];
    double& y = myParams[std::size_t(iy)];
    const double ux = (x - cx) * scale, uy = (y - cy) * scale;
    x = cx + ux * ca - uy * sa + dx;
    y = cy + ux * sa + uy * ca + dy;
  };
  for (auto& e : myEntities) {
    if (std::find(ids.begin(), ids.end(), e.id) == ids.end()) continue;
    const auto& p = e.params;
    switch (e.type) {
      case GeomType::Point: map(p[0], p[1]); break;
      case GeomType::Text: map(p[0], p[1]); e.textAngle += angle; e.textHeight *= scale; break;
      case GeomType::Line: map(p[0], p[1]); map(p[2], p[3]); break;
      case GeomType::Circle: map(p[0], p[1]); myParams[std::size_t(p[2])] *= scale; break;
      case GeomType::Arc:
        map(p[0], p[1]);
        myParams[std::size_t(p[2])] *= scale;
        myParams[std::size_t(p[3])] += angle;
        myParams[std::size_t(p[4])] += angle;
        map(p[5], p[6]); map(p[7], p[8]);
        break;
      case GeomType::Ellipse: map(p[0], p[1]); map(p[2], p[3]); myParams[std::size_t(p[4])] *= scale; break;
      case GeomType::BSpline:
        for (std::size_t i = 0; i + 1 < p.size(); i += 2) map(p[i], p[i + 1]);
        for (auto& t : e.fitTangents)
          t = {(t.first * ca - t.second * sa) * scale, (t.first * sa + t.second * ca) * scale};
        break;
    }
  }
}

bool Sketch::setTextLayout(EntityId id, int align, EntityId path, bool flip) {
  for (auto& e : myEntities)
    if (e.id == id && e.type == GeomType::Text) {
      e.textFlip = flip;
      e.textAlign = std::clamp(align, 0, 2);
      e.textPath = path == id ? 0 : path;
      return true;
    }
  return false;
}

bool Sketch::setTextBox(EntityId id, const std::vector<EntityId>& frame, int vAlign) {
  if (!frame.empty() && frame.size() != 4) return false;
  for (auto& e : myEntities)
    if (e.id == id && e.type == GeomType::Text) {
      e.textBox = frame;
      e.textVAlign = std::clamp(vAlign, 0, 2);
      return true;
    }
  return false;
}

bool Sketch::textBoxOf(EntityId id, double& ax, double& ay, double& bx, double& by, double& up) const {
  const Entity* t = entity(id);
  if (!t || t->type != GeomType::Text || t->textBox.size() != 4) return false;
  double x1, y1, x2, y2, u1, v1, u2, v2;
  if (!lineOf(t->textBox[0], x1, y1, x2, y2) || !lineOf(t->textBox[2], u1, v1, u2, v2)) return false;
  const double dx = x2 - x1, dy = y2 - y1, len = std::hypot(dx, dy);
  if (!(len > 1e-9)) return false;
  // How far the middle of the opposite edge is to the left of the first.
  const double h = ((0.5 * (u1 + u2) - x1) * -dy + (0.5 * (v1 + v2) - y1) * dx) / len;
  if (!(std::fabs(h) > 1e-9)) return false;
  if (h > 0) { ax = x1; ay = y1; bx = x2; by = y2; }
  else       { ax = x2; ay = y2; bx = x1; by = y1; }
  up = std::fabs(h);
  return true;
}

EntityId Sketch::textOfFrame(EntityId line) const {
  for (const auto& e : myEntities)
    if (e.type == GeomType::Text && std::find(e.textBox.begin(), e.textBox.end(), line) != e.textBox.end()) return e.id;
  return 0;
}

EntityId Sketch::addLine(double x1,double y1,double x2,double y2) {
  Entity e;
  e.id = myNextEntity++;
  e.type = GeomType::Line;
  e.name = "Line" + std::to_string(e.id);
  e.params = { alloc(x1), alloc(y1), alloc(x2), alloc(y2) };
  myEntities.push_back(e);
  return e.id;
}

EntityId Sketch::addCircle(double cx,double cy,double r) {
  Entity e;
  e.id = myNextEntity++;
  e.type = GeomType::Circle;
  e.name = "Circle" + std::to_string(e.id);
  e.params = { alloc(cx), alloc(cy), alloc(r) };
  myEntities.push_back(e);
  return e.id;
}

EntityId Sketch::addArc(double cx,double cy,double r,double a0,double a1) {
  Entity e;
  e.id = myNextEntity++;
  e.type = GeomType::Arc;
  e.name = "Arc" + std::to_string(e.id);
  e.params = { alloc(cx), alloc(cy), alloc(r), alloc(a0), alloc(a1),
               alloc(cx + r*std::cos(a0)), alloc(cy + r*std::sin(a0)),
               alloc(cx + r*std::cos(a1)), alloc(cy + r*std::sin(a1)) };
  myEntities.push_back(e);
  return e.id;
}

bool Sketch::setConstruction(EntityId id, bool on) {
  for (auto& e : myEntities)
    if (e.id == id) { e.construction = on; return true; }
  return false;
}

bool Sketch::setEntityName(EntityId id, const std::string& name) {
  if (name.empty()) return false;
  for (auto& e : myEntities)
    if (e.id == id) { e.name = name; return true; }
  return false;
}

EntityId Sketch::addEllipse(double cx, double cy, double f1x, double f1y,
                            double radMin) {
  Entity e;
  e.id = myNextEntity++;
  e.type = GeomType::Ellipse;
  e.name = "Ellipse" + std::to_string(e.id);
  e.params = {alloc(cx), alloc(cy), alloc(f1x), alloc(f1y), alloc(radMin)};
  myEntities.push_back(e);
  return e.id;
}

bool Sketch::ellipseOf(EntityId id, double& cx, double& cy,
                       double& radMaj, double& radMin, double& angle) const {
  const Entity* e = entity(id);
  if (!e || e->type != GeomType::Ellipse || e->params.size() < 5) return false;
  cx = myParams[std::size_t(e->params[0])];
  cy = myParams[std::size_t(e->params[1])];
  const double fx = myParams[std::size_t(e->params[2])];
  const double fy = myParams[std::size_t(e->params[3])];
  radMin = myParams[std::size_t(e->params[4])];
  // The focal distance determines the major radius: c^2 = a^2 - b^2.
  const double c = std::hypot(fx - cx, fy - cy);
  radMaj = std::sqrt(radMin * radMin + c * c);
  // With the focus ON the centre the ellipse is a circle and the major axis is
  // undefined; X is as good an answer as any and keeps the caller from having
  // to special-case it.
  angle = c < 1e-12 ? 0.0 : std::atan2(fy - cy, fx - cx);
  return true;
}

EntityId Sketch::addSpline(const std::vector<std::pair<double,double>>& poles) {
  if (poles.size() < 2) return 0;
  Entity e;
  e.id = myNextEntity++;
  e.type = GeomType::BSpline;
  e.name = "Spline" + std::to_string(e.id);
  for (const auto& p : poles) { e.params.push_back(alloc(p.first));
                                e.params.push_back(alloc(p.second)); }
  myEntities.push_back(e);
  return e.id;
}

int Sketch::splineDegree(EntityId id) const {
  const Entity* e = entity(id);
  if (!e || e->type != GeomType::BSpline) return 0;
  int n = int(e->params.size() / 2);
  if (e->fit) {
    n = 0;
    for (std::size_t i = 0; i < e->params.size() / 2; ++i)
      n += 1 + (i < e->fitTangents.size() && (e->fitTangents[i].first != 0 || e->fitTangents[i].second != 0));
    return std::min(3, std::max(1, n - 1));
  }
  // Cubic unless asked otherwise, and never higher than the poles allow.
  return std::min(e->splineDeg > 0 ? e->splineDeg : 3, std::max(1, n - 1));
}

bool Sketch::setSplineForm(EntityId id, int degree, bool periodic) {
  for (auto& e : myEntities)
    if (e.id == id && e.type == GeomType::BSpline) {
      if (periodic && e.params.size() < 6) return false;    // a loop needs three poles
      if (e.fit) return false;                              // a fit spline is cubic and open
      e.splineDeg = std::clamp(degree, 0, 5);
      e.periodic = periodic;
      return true;
    }
  return false;
}

bool Sketch::splineClosed(EntityId id) const {
  const Entity* e = entity(id);
  return e && e->type == GeomType::BSpline && e->periodic;
}

bool Sketch::splineKnots(EntityId id, std::vector<double>& knots, std::vector<int>& mults) const {
  const Entity* e = entity(id);
  if (!e || e->type != GeomType::BSpline) return false;
  knots.clear();
  mults.clear();
  if (e->periodic) {
    const int n = int(e->params.size() / 2);
    for (int i = 0; i <= n; ++i) { knots.push_back(double(i)); mults.push_back(1); }
    return true;
  }
  std::vector<std::pair<double,double>> poles;
  std::vector<double> flat;
  int deg = 0;
  if (!splineFlat(*e, poles, flat, deg)) return false;
  for (double k : flat) {
    if (!knots.empty() && std::fabs(k - knots.back()) < 1e-12) ++mults.back();
    else { knots.push_back(k); mults.push_back(1); }
  }
  return true;
}

// The spline as poles on a flat knot vector, ready for de Boor. A closed
// spline is the open, unclamped one with its first `deg` poles repeated.
bool Sketch::splineFlat(const Entity& e, std::vector<std::pair<double,double>>& poles, std::vector<double>& flat,
                        int& deg) const {
  flat.clear();
  if (e.fit) return fitSolve(e, poles, flat, deg);
  poles.clear();
  for (std::size_t i = 0; i + 1 < e.params.size(); i += 2)
    poles.emplace_back(myParams[std::size_t(e.params[i])], myParams[std::size_t(e.params[i + 1])]);
  if (poles.size() < 2) return false;
  deg = splineDegree(e.id);
  const int n = int(poles.size());
  if (e.periodic) {
    for (int i = 0; i < deg; ++i) poles.push_back(poles[std::size_t(i)]);
    for (int i = 0; i <= int(poles.size()) + deg; ++i) flat.push_back(double(i));
    return true;
  }
  for (int i = 0; i <= deg; ++i) flat.push_back(0.0);
  for (int i = 1; i < n - deg; ++i) flat.push_back(double(i));
  for (int i = 0; i <= deg; ++i) flat.push_back(double(n - deg));
  return true;
}

namespace {
// Every B-spline basis function of degree p (and, from degree p - 1, their
// derivatives) at u on the flat knot vector U. The last span is closed on the
// right, so u at the end of the curve has its last function at 1.
void basisAt(const std::vector<double>& U, int p, double u, std::vector<double>& N, std::vector<double>* dN,
             std::vector<double>* d2N = nullptr) {
  const int m = int(U.size()) - 1;
  const int nb = m - p;        // number of functions of degree p
  std::vector<double> b(std::size_t(m), 0.0);
  int last = -1;
  for (int k = 0; k < m; ++k) if (U[std::size_t(k + 1)] > U[std::size_t(k)]) last = k;
  for (int k = 0; k < m; ++k)
    b[std::size_t(k)] = (U[std::size_t(k)] <= u && u < U[std::size_t(k + 1)]) || (k == last && u >= U[std::size_t(k + 1)]) ? 1.0 : 0.0;
  std::vector<double> prev, prev2;      // the functions one and two degrees down
  for (int d = 1; d <= p; ++d) {
    prev2 = prev;
    prev = b;
    for (int k = 0; k < m - d; ++k) {
      const double a0 = U[std::size_t(k + d)] - U[std::size_t(k)], a1 = U[std::size_t(k + d + 1)] - U[std::size_t(k + 1)];
      b[std::size_t(k)] = (a0 > 0 ? (u - U[std::size_t(k)]) / a0 * prev[std::size_t(k)] : 0.0) +
                          (a1 > 0 ? (U[std::size_t(k + d + 1)] - u) / a1 * prev[std::size_t(k + 1)] : 0.0);
    }
  }
  N.assign(b.begin(), b.begin() + nb);
  if (dN) {
    dN->assign(std::size_t(nb), 0.0);
    if (p == 0) return;
    for (int k = 0; k < nb; ++k) {
      const double a0 = U[std::size_t(k + p)] - U[std::size_t(k)], a1 = U[std::size_t(k + p + 1)] - U[std::size_t(k + 1)];
      (*dN)[std::size_t(k)] = (a0 > 0 ? p / a0 * prev[std::size_t(k)] : 0.0) - (a1 > 0 ? p / a1 * prev[std::size_t(k + 1)] : 0.0);
    }
  }
  if (d2N) {
    d2N->assign(std::size_t(nb), 0.0);
    if (p < 2) return;
    // The derivative of the functions one degree down, then once more.
    std::vector<double> d1(std::size_t(nb + 1), 0.0);
    for (int k = 0; k <= nb; ++k) {
      const double a0 = U[std::size_t(k + p - 1)] - U[std::size_t(k)], a1 = U[std::size_t(k + p)] - U[std::size_t(k + 1)];
      d1[std::size_t(k)] = (a0 > 0 ? (p - 1) / a0 * prev2[std::size_t(k)] : 0.0) - (a1 > 0 ? (p - 1) / a1 * prev2[std::size_t(k + 1)] : 0.0);
    }
    for (int k = 0; k < nb; ++k) {
      const double a0 = U[std::size_t(k + p)] - U[std::size_t(k)], a1 = U[std::size_t(k + p + 1)] - U[std::size_t(k + 1)];
      (*d2N)[std::size_t(k)] = (a0 > 0 ? p / a0 * d1[std::size_t(k)] : 0.0) - (a1 > 0 ? p / a1 * d1[std::size_t(k + 1)] : 0.0);
    }
  }
}

// Solve A x = b (dense, partial pivoting), two right-hand sides at once.
bool solveDense(std::vector<std::vector<double>> A, std::vector<std::pair<double,double>>& rhs) {
  const std::size_t n = A.size();
  for (std::size_t c = 0; c < n; ++c) {
    std::size_t piv = c;
    for (std::size_t r = c + 1; r < n; ++r) if (std::fabs(A[r][c]) > std::fabs(A[piv][c])) piv = r;
    if (std::fabs(A[piv][c]) < 1e-14) return false;
    std::swap(A[piv], A[c]);
    std::swap(rhs[piv], rhs[c]);
    for (std::size_t r = 0; r < n; ++r) {
      if (r == c) continue;
      const double f = A[r][c] / A[c][c];
      if (f == 0) continue;
      for (std::size_t k = c; k < n; ++k) A[r][k] -= f * A[c][k];
      rhs[r].first -= f * rhs[c].first;
      rhs[r].second -= f * rhs[c].second;
    }
  }
  for (std::size_t r = 0; r < n; ++r) { rhs[r].first /= A[r][r]; rhs[r].second /= A[r][r]; }
  return true;
}
}  // namespace

// Global cubic interpolation through the fit points (chord-length
// parameters, averaged knots), with a derivative row for every fit point that
// has a handle. A handle is read like a Bezier handle: a third of the
// derivative across the fit point's own share of the curve.
bool Sketch::fitSolve(const Entity& e, std::vector<std::pair<double,double>>& poles, std::vector<double>& flat,
                      int& deg) const {
  std::vector<std::pair<double,double>> q;
  for (std::size_t i = 0; i + 1 < e.params.size(); i += 2)
    q.emplace_back(myParams[std::size_t(e.params[i])], myParams[std::size_t(e.params[i + 1])]);
  const int n = int(q.size());
  if (n < 2) return false;
  std::vector<double> u(std::size_t(n), 0.0);
  for (int i = 1; i < n; ++i)
    u[std::size_t(i)] = u[std::size_t(i - 1)] + std::hypot(q[std::size_t(i)].first - q[std::size_t(i - 1)].first,
                                                         q[std::size_t(i)].second - q[std::size_t(i - 1)].second);
  const double L = u.back();
  if (L < 1e-12) return false;
  for (double& x : u) x /= L;
  auto tangentAt = [&](int i, double& tx, double& ty) {
    if (std::size_t(i) >= e.fitTangents.size()) return false;
    tx = e.fitTangents[std::size_t(i)].first;
    ty = e.fitTangents[std::size_t(i)].second;
    return tx != 0 || ty != 0;
  };
  // Held to a curvature as well: only where the tangent is held, at an end.
  auto curvatureAt = [&](int i, double& k) {
    double tx, ty;
    if ((i != 0 && i != n - 1) || std::size_t(i) >= e.fitCurvature.size() || !tangentAt(i, tx, ty)) return false;
    k = e.fitCurvature[std::size_t(i)];
    return std::isfinite(k);
  };
  std::vector<double> ext;
  for (int i = 0; i < n; ++i) {
    double tx, ty, k;
    ext.push_back(u[std::size_t(i)]);
    if (tangentAt(i, tx, ty)) ext.push_back(u[std::size_t(i)]);
    if (curvatureAt(i, k)) ext.push_back(u[std::size_t(i)]);
  }
  const int N = int(ext.size());
  deg = std::min(3, N - 1);
  flat.clear();
  for (int i = 0; i <= deg; ++i) flat.push_back(0.0);
  for (int j = 1; j <= N - deg - 1; ++j) {
    double s = 0;
    for (int m = j; m < j + deg; ++m) s += ext[std::size_t(m)];
    flat.push_back(s / deg);
  }
  for (int i = 0; i <= deg; ++i) flat.push_back(1.0);
  std::vector<std::vector<double>> A;
  std::vector<std::pair<double,double>> rhs;
  for (int i = 0; i < n; ++i) {
    std::vector<double> Nb, dN, d2N;
    basisAt(flat, deg, u[std::size_t(i)], Nb, &dN, &d2N);
    A.push_back(Nb);
    rhs.push_back(q[std::size_t(i)]);
    double tx, ty;
    if (tangentAt(i, tx, ty)) {
      // The fit point's share: half of each chord either side.
      const double before = i > 0 ? u[std::size_t(i)] - u[std::size_t(i - 1)] : u[1] - u[0];
      const double after = i + 1 < n ? u[std::size_t(i + 1)] - u[std::size_t(i)] : before;
      const double share = std::max(1e-9, 0.5 * (before + after));
      A.push_back(dN);
      rhs.emplace_back(3 * tx / share, 3 * ty / share);
      double k;
      if (curvatureAt(i, k)) {
        // Curvature k with velocity D: the second derivative is k |D|^2
        // along the left normal (and nothing along the curve).
        const double dx = 3 * tx / share, dy = 3 * ty / share;
        const double speed = std::hypot(dx, dy);
        A.push_back(d2N);
        rhs.emplace_back(-k * speed * dy, k * speed * dx);
      }
    }
  }
  if (!solveDense(A, rhs)) return false;
  poles = rhs;
  return true;
}

EntityId Sketch::addFitSpline(const std::vector<std::pair<double,double>>& points) {
  const EntityId id = addSpline(points);
  for (auto& e : myEntities)
    if (e.id == id) { e.fit = true; e.fitTangents.assign(points.size(), {0.0, 0.0}); }
  return id;
}

bool Sketch::isFitSpline(EntityId id) const {
  const Entity* e = entity(id);
  return e && e->type == GeomType::BSpline && e->fit;
}

bool Sketch::splineDefPoints(EntityId id, std::vector<std::pair<double,double>>& out) const {
  const Entity* e = entity(id);
  if (!e || e->type != GeomType::BSpline) return false;
  out.clear();
  for (std::size_t i = 0; i + 1 < e->params.size(); i += 2)
    out.emplace_back(myParams[std::size_t(e->params[i])], myParams[std::size_t(e->params[i + 1])]);
  return true;
}

bool Sketch::setFitTangent(EntityId id, int point, double tx, double ty) {
  for (auto& e : myEntities)
    if (e.id == id && e.type == GeomType::BSpline && e.fit) {
      if (point < 0 || std::size_t(point) >= e.params.size() / 2) return false;
      e.fitTangents.resize(e.params.size() / 2, {0.0, 0.0});
      e.fitTangents[std::size_t(point)] = {tx, ty};
      return true;
    }
  return false;
}

bool Sketch::fitHandle(EntityId id, int point, double& tx, double& ty, bool& set) const {
  const Entity* e = entity(id);
  if (!e || e->type != GeomType::BSpline || !e->fit) return false;
  const int n = int(e->params.size() / 2);
  if (point < 0 || point >= n) return false;
  if (std::size_t(point) < e->fitTangents.size() &&
      (e->fitTangents[std::size_t(point)].first != 0 || e->fitTangents[std::size_t(point)].second != 0)) {
    tx = e->fitTangents[std::size_t(point)].first;
    ty = e->fitTangents[std::size_t(point)].second;
    set = true;
    return true;
  }
  set = false;
  // The curve's own tangent there, read back the same way a handle is set.
  std::vector<std::pair<double,double>> poles;
  std::vector<double> flat;
  int deg = 0;
  if (!fitSolve(*e, poles, flat, deg)) return false;
  std::vector<std::pair<double,double>> q;
  splineDefPoints(id, q);
  std::vector<double> u(std::size_t(n), 0.0);
  for (int i = 1; i < n; ++i)
    u[std::size_t(i)] = u[std::size_t(i - 1)] + std::hypot(q[std::size_t(i)].first - q[std::size_t(i - 1)].first,
                                                         q[std::size_t(i)].second - q[std::size_t(i - 1)].second);
  for (double& x : u) x /= u.back();
  std::vector<double> Nb, dN;
  basisAt(flat, deg, u[std::size_t(point)], Nb, &dN);
  double dx = 0, dy = 0;
  for (std::size_t k = 0; k < poles.size() && k < dN.size(); ++k) { dx += dN[k] * poles[k].first; dy += dN[k] * poles[k].second; }
  const double before = point > 0 ? u[std::size_t(point)] - u[std::size_t(point - 1)] : u[1] - u[0];
  const double after = point + 1 < n ? u[std::size_t(point + 1)] - u[std::size_t(point)] : before;
  const double share = 0.5 * (before + after);
  tx = dx * share / 3;
  ty = dy * share / 3;
  return true;
}

bool Sketch::setProjected(EntityId id, const std::string& source) {
  for (auto& e : myEntities)
    if (e.id == id) { e.projected = source; return true; }
  return false;
}

bool Sketch::placeLine(EntityId id, double x1, double y1, double x2, double y2) {
  const Entity* e = entity(id);
  if (!e || e->type != GeomType::Line) return false;
  const double v[4] = {x1, y1, x2, y2};
  for (int i = 0; i < 4; ++i) myParams[std::size_t(e->params[std::size_t(i)])] = v[i];
  return true;
}

bool Sketch::placeCircle(EntityId id, double cx, double cy, double r) {
  const Entity* e = entity(id);
  if (!e || e->type != GeomType::Circle) return false;
  myParams[std::size_t(e->params[0])] = cx;
  myParams[std::size_t(e->params[1])] = cy;
  myParams[std::size_t(e->params[2])] = r;
  return true;
}

bool Sketch::placeArc(EntityId id, double cx, double cy, double r, double a0, double a1) {
  const Entity* e = entity(id);
  if (!e || e->type != GeomType::Arc || e->params.size() < 9) return false;
  while (a1 <= a0) a1 += 2 * M_PI;
  const double v[9] = {cx, cy, r, a0, a1, cx + r * std::cos(a0), cy + r * std::sin(a0),
                       cx + r * std::cos(a1), cy + r * std::sin(a1)};
  for (int i = 0; i < 9; ++i) myParams[std::size_t(e->params[std::size_t(i)])] = v[i];
  return true;
}

bool Sketch::splinePoint(EntityId id, double s, double& x, double& y) const {
  const Entity* e = entity(id);
  if (!e || e->type != GeomType::BSpline) return false;
  std::vector<std::pair<double,double>> poles;
  std::vector<double> flat;
  int deg = 0;
  if (!splineFlat(*e, poles, flat, deg) || poles.size() < 2) return false;
  const int m = int(poles.size());
  const double lo = flat[std::size_t(deg)], hi = flat[std::size_t(m)];
  const double t = lo + std::clamp(s, 0.0, 1.0) * (hi - lo);
  int k = deg;
  while (k < m - 1 && t >= flat[std::size_t(k + 1)]) ++k;
  std::vector<std::pair<double,double>> d;
  for (int j = 0; j <= deg; ++j) d.push_back(poles[std::size_t(j + k - deg)]);
  for (int r = 1; r <= deg; ++r)
    for (int j = deg; j >= r; --j) {
      const int i = j + k - deg;
      const double a0 = flat[std::size_t(i)], a1 = flat[std::size_t(i + deg - r + 1)];
      const double a = a1 > a0 ? (t - a0) / (a1 - a0) : 0.0;
      d[std::size_t(j)] = {(1 - a) * d[std::size_t(j - 1)].first + a * d[std::size_t(j)].first,
                           (1 - a) * d[std::size_t(j - 1)].second + a * d[std::size_t(j)].second};
    }
  x = d[std::size_t(deg)].first;
  y = d[std::size_t(deg)].second;
  return true;
}

bool Sketch::splinePoles(EntityId id,
                         std::vector<std::pair<double,double>>& out) const {
  const Entity* e = entity(id);
  if (!e || e->type != GeomType::BSpline) return false;
  if (e->fit) {
    std::vector<double> flat;
    int deg = 0;
    return fitSolve(*e, out, flat, deg);
  }
  out.clear();
  for (std::size_t i = 0; i + 1 < e->params.size(); i += 2)
    out.emplace_back(myParams[std::size_t(e->params[i])],
                     myParams[std::size_t(e->params[i + 1])]);
  return true;
}

bool Sketch::splineEnd(EntityId id, bool atEnd, double& x, double& y, double& dx, double& dy, double& curvature) const {
  const Entity* e = entity(id);
  if (!e || e->type != GeomType::BSpline || e->periodic) return false;
  std::vector<std::pair<double,double>> poles;
  std::vector<double> flat;
  int deg = 0;
  if (!splineFlat(*e, poles, flat, deg) || flat.empty()) return false;
  std::vector<double> N, dN, d2N;
  basisAt(flat, deg, atEnd ? flat.back() : flat.front(), N, &dN, &d2N);
  double ax = 0, ay = 0;
  x = y = dx = dy = 0;
  for (std::size_t k = 0; k < poles.size() && k < N.size(); ++k) {
    x += N[k] * poles[k].first;    y += N[k] * poles[k].second;
    dx += dN[k] * poles[k].first;  dy += dN[k] * poles[k].second;
    ax += d2N[k] * poles[k].first; ay += d2N[k] * poles[k].second;
  }
  const double speed = std::hypot(dx, dy);
  if (speed < 1e-12) return false;
  curvature = (dx * ay - dy * ax) / (speed * speed * speed);
  dx /= speed;
  dy /= speed;
  return true;
}

void Sketch::followSplineEnds() {
  // The curvatures are only ever what the constraints say now.
  for (auto& e : myEntities) e.fitCurvature.clear();

  struct End { double x, y, dx, dy, k; bool start; };
  auto endsOf = [&](EntityId id) {
    std::vector<End> out;
    const Entity* e = entity(id);
    if (!e) return out;
    double x1, y1, x2, y2;
    if (e->type == GeomType::Line && lineOf(id, x1, y1, x2, y2)) {
      const double len = std::hypot(x2 - x1, y2 - y1);
      if (len < 1e-12) return out;
      out.push_back({x1, y1, (x2 - x1) / len, (y2 - y1) / len, 0.0, true});
      out.push_back({x2, y2, (x2 - x1) / len, (y2 - y1) / len, 0.0, false});
    } else if (e->type == GeomType::Arc) {
      double cx, cy, r;
      if (!circleOf(id, cx, cy, r) || r < 1e-12) return out;
      for (int part = 0; part < 2; ++part) {
        double px, py;
        if (!pointAt(id, part, px, py)) continue;
        // Counter-clockwise about its centre: turning left, at 1/r.
        out.push_back({px, py, -(py - cy) / r, (px - cx) / r, 1.0 / r, part == 0});
      }
    } else if (e->type == GeomType::BSpline) {
      for (int part = 0; part < 2; ++part) {
        End en{};
        en.start = part == 0;
        if (splineEnd(id, part == 1, en.x, en.y, en.dx, en.dy, en.k)) out.push_back(en);
      }
    }
    return out;
  };

  for (const auto& c : myConstraints) {
    if (c.type != ConstraintType::Tangent && c.type != ConstraintType::Curvature) continue;
    if (c.operands.size() < 2) continue;
    // The spline that follows: the second curve picked if it is one, else the first.
    for (int which : {1, 0}) {
      const EntityId sid = c.operands[std::size_t(which)], oid = c.operands[std::size_t(1 - which)];
      Entity* sp = nullptr;
      for (auto& e : myEntities) if (e.id == sid) sp = &e;
      if (!sp || sp->type != GeomType::BSpline || !sp->fit || sp->periodic || sid == oid) continue;
      const int n = int(sp->params.size() / 2);
      if (n < 2) continue;
      const auto theirs = endsOf(oid);
      bool tied = false;
      for (int at : {0, n - 1}) {
        const double sx = myParams[std::size_t(sp->params[std::size_t(2 * at)])];
        const double sy = myParams[std::size_t(sp->params[std::size_t(2 * at + 1)])];
        for (const auto& o : theirs) {
          if (std::hypot(o.x - sx, o.y - sy) > 1e-6) continue;
          // Running on through the meeting point: one curve arrives where
          // the other leaves, or both run the same way seen from there.
          const bool sStart = at == 0;
          const double sign = sStart != o.start ? 1.0 : -1.0;
          double hx = 0, hy = 0;
          bool set = false;
          double reach = 0;
          if (fitHandle(sid, at, hx, hy, set)) reach = std::hypot(hx, hy);
          if (reach < 1e-9) {
            const int nb = sStart ? 1 : n - 2;
            reach = std::hypot(myParams[std::size_t(sp->params[std::size_t(2 * nb)])] - sx,
                               myParams[std::size_t(sp->params[std::size_t(2 * nb + 1)])] - sy) / 3;
          }
          sp->fitTangents.resize(std::size_t(n), {0.0, 0.0});
          sp->fitTangents[std::size_t(at)] = {sign * o.dx * reach, sign * o.dy * reach};
          if (c.type == ConstraintType::Curvature) {
            sp->fitCurvature.resize(std::size_t(n), std::numeric_limits<double>::quiet_NaN());
            sp->fitCurvature[std::size_t(at)] = sign * o.k;
          }
          tied = true;
          break;
        }
        if (tied) break;
      }
      if (tied) break;
    }
  }
}

const Entity* Sketch::entity(EntityId id) const {
  for (const auto& e : myEntities) if (e.id == id) return &e;
  return nullptr;
}

bool Sketch::pointAt(EntityId id, int part, double& x, double& y) const {
  const Entity* e = entity(id);
  if (!e) return false;
  switch (e->type) {
    case GeomType::Point:
    case GeomType::Text:
      x = myParams[e->params[0]]; y = myParams[e->params[1]]; return true;
    case GeomType::Line:
      if (part == 1) { x = myParams[e->params[2]]; y = myParams[e->params[3]]; }
      else           { x = myParams[e->params[0]]; y = myParams[e->params[1]]; }
      return true;
    case GeomType::Circle:
      x = myParams[e->params[0]]; y = myParams[e->params[1]]; return true;
    case GeomType::Arc:
      if (part == 0)      { x = myParams[e->params[5]]; y = myParams[e->params[6]]; }
      else if (part == 1) { x = myParams[e->params[7]]; y = myParams[e->params[8]]; }
      else                { x = myParams[e->params[0]]; y = myParams[e->params[1]]; }
      return true;
    case GeomType::Ellipse:
      // 2 is the centre, 3 the focus -- the two points the solver holds.
      if (part == 3) { x = myParams[e->params[2]]; y = myParams[e->params[3]]; }
      else           { x = myParams[e->params[0]]; y = myParams[e->params[1]]; }
      return true;
    case GeomType::BSpline: {
      // `part` is the pole index. Returning false for an out-of-range pole
      // rather than clamping: a caller asking for a pole that does not exist
      // has a bug, and silently handing back pole 0 hides it.
      const std::size_t i = std::size_t(part) * 2;
      if (part < 0 || i + 1 >= e->params.size()) return false;
      x = myParams[std::size_t(e->params[i])];
      y = myParams[std::size_t(e->params[i + 1])];
      return true;
    }
  }
  return false;
}

bool Sketch::lineOf(EntityId id,double& x1,double& y1,double& x2,double& y2) const {
  const Entity* e = entity(id);
  if (!e || e->type != GeomType::Line) return false;
  x1 = myParams[e->params[0]]; y1 = myParams[e->params[1]];
  x2 = myParams[e->params[2]]; y2 = myParams[e->params[3]];
  return true;
}

bool Sketch::circleOf(EntityId id,double& cx,double& cy,double& r) const {
  const Entity* e = entity(id);
  if (!e || (e->type != GeomType::Circle && e->type != GeomType::Arc)) return false;
  cx = myParams[e->params[0]]; cy = myParams[e->params[1]]; r = myParams[e->params[2]];
  return true;
}

// ------------------------------------------------------------- constraints

// Capture which solution branch the user actually drew. Done ONCE, at
// creation, from the geometry as it stands. The solver never writes this back.
void Sketch::captureBranch(Constraint& c) const {
  switch (c.type) {
    case ConstraintType::Tangent: {
      // Sign of the cross product between the line direction and the vector
      // from the line's start to the circle centre decides which side the
      // circle sits on -- i.e. which of the two tangent solutions is meant.
      if (c.operands.size() < 2) return;

      // If the two curves already meet at a coincident point, the branch is
      // which WAY they run through it -- same direction or opposed. That is
      // what the solver's via-point form needs, and it is a different question
      // from which side of a line a free circle sits on.
      {
        double px = 0, py = 0;
        bool haveShared = false;
        for (const auto& k : myConstraints) {
          if (k.type != ConstraintType::Coincident || k.operands.size() < 2) continue;
          const bool same = (k.operands[0] == c.operands[0] && k.operands[1] == c.operands[1]);
          const bool swap = (k.operands[0] == c.operands[1] && k.operands[1] == c.operands[0]);
          if (!same && !swap) continue;
          if (k.operandPart.size() < 2) continue;
          if (pointAt(k.operands[0], k.operandPart[0], px, py)) { haveShared = true; break; }
        }
        if (haveShared) {
          // Tangent direction of each curve at the shared point, taken in the
          // curve's own parameter direction.
          auto dirAt = [&](EntityId id, double& dx, double& dy) {
            double a, b, e, f;
            if (lineOf(id, a, b, e, f)) { dx = e - a; dy = f - b; return true; }
            double ccx, ccy, rr;
            if (circleOf(id, ccx, ccy, rr)) {
              dx = -(py - ccy); dy = (px - ccx);   // perpendicular to the radius
              return true;
            }
            return false;
          };
          double d1x, d1y, d2x, d2y;
          if (dirAt(c.operands[0], d1x, d1y) && dirAt(c.operands[1], d2x, d2y)) {
            const double dot = d1x * d2x + d1y * d2y;
            c.alignment = dot >= 0 ? Alignment::Aligned : Alignment::AntiAligned;
            break;
          }
        }
      }

      // Otherwise: which side of the line the circle sits on, i.e. which of the
      // two tangent solutions was drawn. Either operand order -- capturing from
      // only one meant a circle-first Tangent got Alignment::Unset and the
      // solver then picked a side for the user, which is the exact flipping the
      // branch flags exist to prevent.
      double x1,y1,x2,y2,cx,cy,r;
      if (!lineOf(c.operands[0],x1,y1,x2,y2) || !circleOf(c.operands[1],cx,cy,r)) {
        if (!lineOf(c.operands[1],x1,y1,x2,y2) || !circleOf(c.operands[0],cx,cy,r))
          return;
      }
      const double cross = (x2-x1)*(cy-y1) - (y2-y1)*(cx-x1);
      c.alignment = cross >= 0 ? Alignment::Aligned : Alignment::AntiAligned;
      break;
    }
    case ConstraintType::Parallel: {
      if (c.operands.size() < 2) return;
      double ax1,ay1,ax2,ay2,bx1,by1,bx2,by2;
      if (!lineOf(c.operands[0],ax1,ay1,ax2,ay2)) return;
      if (!lineOf(c.operands[1],bx1,by1,bx2,by2)) return;
      const double dot = (ax2-ax1)*(bx2-bx1) + (ay2-ay1)*(by2-by1);
      c.alignment = dot >= 0 ? Alignment::Aligned : Alignment::AntiAligned;
      break;
    }
    case ConstraintType::DistanceX: case ConstraintType::DistanceY:
    case ConstraintType::Distance: {
      // Signed dimensions get a half-space, so a negative value solves on
      // the side the user drew rather than flipping the geometry.
      c.halfSpace = c.value >= 0 ? 1 : -1;
      // Point to line: which side of the line the point is on, as drawn.
      if (c.type == ConstraintType::Distance && c.operands.size() >= 2 &&
          c.operandPart.size() >= 2 && c.operandPart[1] < 0) {
        double px, py, x1, y1, x2, y2;
        if (pointAt(c.operands[0], c.operandPart[0], px, py) &&
            lineOf(c.operands[1], x1, y1, x2, y2)) {
          const double side = (x2 - x1) * (py - y1) - (y2 - y1) * (px - x1);
          c.alignment = side >= 0 ? Alignment::Aligned : Alignment::AntiAligned;
        }
      }
      break;
    }
    case ConstraintType::Offset: {
      // Pair by pair: which side of its source each copy was put on, and for
      // a line which way it runs. Which of its ends are tied is the caller's
      // to say, and is kept.
      c.operandPart.resize(c.operands.size(), -1);
      for (std::size_t i = 0; i + 1 < c.operands.size(); i += 2) {
        int flags = offsetFlags(c.operandPart[i + 1]) & (kOffsetStart | kOffsetEnd);
        double x1, y1, x2, y2, a1, b1, a2, b2, cx, cy, r, nx, ny, nr;
        if (lineOf(c.operands[i], x1, y1, x2, y2) && lineOf(c.operands[i + 1], a1, b1, a2, b2)) {
          if ((x2 - x1) * (b1 - y1) - (y2 - y1) * (a1 - x1) < 0) flags |= kOffsetInward;
          if ((x2 - x1) * (a2 - a1) + (y2 - y1) * (b2 - b1) < 0) flags |= kOffsetReversed;
        } else if (circleOf(c.operands[i], cx, cy, r) && circleOf(c.operands[i + 1], nx, ny, nr)) {
          if (nr < r) flags |= kOffsetInward;
        }
        c.operandPart[i] = -1;
        c.operandPart[i + 1] = offsetPart(flags);
      }
      break;
    }
    default: break;
  }
}

ConstraintId Sketch::constrain(ConstraintType t,
                               const std::vector<EntityId>& ops,
                               const std::vector<int>& parts,
                               double value, bool driving) {
  Constraint c;
  c.id = myNextConstraint++;
  c.type = t;
  c.operands = ops;
  c.operandPart = parts;
  c.operandPart.resize(ops.size(), 0);
  c.value = value;
  c.driving = driving;
  // A name to refer to it by -- for the dimensions a person sets. The pair of
  // coordinates behind a Fix are values too, but nobody writes "d2 / 2"
  // meaning "half the Y this point is pinned at", and numbering them pushed
  // the first real dimension of every sketch to d3.
  if (c.isDimension() && t != ConstraintType::CoordinateX && t != ConstraintType::CoordinateY)
    c.name = "d" + std::to_string(++myDimCounter);
  captureBranch(c);
  myConstraints.push_back(c);
  // A Tangent between two arcs or circles made BEFORE the Coincident that
  // joins them had no shared point to read its branch from, and was left
  // without one -- which the joined form then takes to mean "running the same
  // way", folding an S-curve onto itself. The shared point exists now: read
  // it, still once, still from the geometry as drawn.
  if (t == ConstraintType::Coincident && ops.size() >= 2)
    for (auto& k : myConstraints) {
      if (k.type != ConstraintType::Tangent || k.alignment != Alignment::Unset || k.operands.size() < 2) continue;
      const bool same = k.operands[0] == ops[0] && k.operands[1] == ops[1];
      const bool swap = k.operands[0] == ops[1] && k.operands[1] == ops[0];
      if (same || swap) captureBranch(k);
    }
  return c.id;
}

const Constraint* Sketch::constraint(ConstraintId id) const {
  for (const auto& c : myConstraints) if (c.id == id) return &c;
  return nullptr;
}

bool Sketch::enforced(ConstraintId id) {
  const Constraint* c = constraint(id);
  if (!c) return false;
  // Two that are kept by the spline following along, not by the solver.
  if (c->type == ConstraintType::Curvature) return true;
  if (c->type == ConstraintType::Tangent)
    for (EntityId op : c->operands)
      if (const Entity* e = entity(op); e && e->type == GeomType::BSpline && e->fit && !e->periodic) return true;
  rebuildSolver();
  return !std::isnan(myImpl->sys.calculateConstraintErrorByTag(int(id)));
}

bool Sketch::removeConstraint(ConstraintId id) {
  auto it = std::find_if(myConstraints.begin(), myConstraints.end(),
                         [&](const Constraint& c){ return c.id == id; });
  if (it == myConstraints.end()) return false;
  const std::string name = it->name;
  // The copies an offset was holding, to be joined once it is gone -- and
  // its circles, which it held about their originals' centres: they are left
  // concentric, as an offset circle always was.
  std::vector<EntityId> copies;
  std::vector<std::pair<EntityId, EntityId>> rings;
  if (it->type == ConstraintType::Offset)
    for (std::size_t i = 1; i < it->operands.size(); i += 2) {
      copies.push_back(it->operands[i]);
      const Entity *o = entity(it->operands[i - 1]), *n = entity(it->operands[i]);
      if (o && n && n->type == GeomType::Circle && (o->type == GeomType::Circle || o->type == GeomType::Arc))
        rings.emplace_back(it->operands[i - 1], it->operands[i]);
    }
  myConstraints.erase(it);
  unbindFrom(name);
  joinLooseEnds(copies, copies);
  for (const auto& [original, copy] : rings) {
    bool held = false;
    for (const auto& c : myConstraints)
      if (c.type == ConstraintType::Coincident && c.operands.size() == 2 && c.operandPart.size() == 2 &&
          c.operandPart[0] == 2 && c.operandPart[1] == 2 &&
          ((c.operands[0] == original && c.operands[1] == copy) || (c.operands[0] == copy && c.operands[1] == original))) held = true;
    if (!held) constrain(ConstraintType::Coincident, {original, copy}, {2, 2});
  }
  return true;
}

bool Sketch::releaseOffsetEnd(EntityId copy, int end) {
  if (end != 0 && end != 1) return false;
  const int bit = end == 0 ? kOffsetStart : kOffsetEnd;
  bool any = false;
  for (auto& c : myConstraints) {
    if (c.type != ConstraintType::Offset) continue;
    for (std::size_t i = 1; i < c.operands.size() && i < c.operandPart.size(); i += 2) {
      const int flags = offsetFlags(c.operandPart[i]);
      if (c.operands[i] != copy || !(flags & bit)) continue;
      c.operandPart[i] = offsetPart(flags & ~bit);
      any = true;
    }
  }
  return any;
}

void Sketch::joinLooseEnds(const std::vector<EntityId>& freed, const std::vector<EntityId>& among) {
  // The copies of an offset are held to what they were offset from, not to
  // each other: where two of them meet smoothly -- a line running into the
  // arc of a rounded corner -- nothing joins them, because a join there
  // would only say again what the offset says. When the offset lets go of
  // one, it is joined to its neighbours, so the chain does not fall apart at
  // exactly those places.
  auto endOf = [&](EntityId id, int part, double& x, double& y) {
    const Entity* e = entity(id);
    return e && (e->type == GeomType::Line || e->type == GeomType::Arc) && pointAt(id, part, x, y);
  };
  auto joined = [&](EntityId a, int pa, EntityId b, int pb) {
    for (const auto& c : myConstraints) {
      if (c.type != ConstraintType::Coincident || c.operands.size() < 2 || c.operandPart.size() < 2) continue;
      if (c.operands[0] == a && c.operandPart[0] == pa && c.operands[1] == b && c.operandPart[1] == pb) return true;
      if (c.operands[0] == b && c.operandPart[0] == pb && c.operands[1] == a && c.operandPart[1] == pa) return true;
    }
    return false;
  };
  for (EntityId a : freed)
    for (int pa = 0; pa < 2; ++pa) {
      double ax, ay;
      if (!endOf(a, pa, ax, ay)) continue;
      for (EntityId b : among) {
        if (b == a) continue;
        for (int pb = 0; pb < 2; ++pb) {
          double bx, by;
          if (!endOf(b, pb, bx, by) || std::hypot(ax - bx, ay - by) > 1e-6) continue;
          if (!joined(a, pa, b, pb)) constrain(ConstraintType::Coincident, {a, b}, {pa, pb});
        }
      }
    }
}

std::vector<ConstraintId> Sketch::removeEntity(EntityId id) {
  std::vector<ConstraintId> dropped;
  auto ent = std::find_if(myEntities.begin(), myEntities.end(),
                          [&](const Entity& e) { return e.id == id; });
  if (ent == myEntities.end()) return dropped;

  // Any constraint that names this entity goes with it. Leaving one behind
  // would hand the solver an operand that no longer exists.
  std::vector<std::string> gone;
  std::vector<EntityId> freed, held;      // copies an offset has let go of, and all it held
  for (auto it = myConstraints.begin(); it != myConstraints.end();) {
    if (it->type == ConstraintType::Offset) {
      // An offset holds pairs. The pair that has lost a curve goes; the rest
      // of the offset stands, and it goes only with its last pair.
      it->operandPart.resize(it->operands.size(), -1);
      for (std::size_t i = 1; i < it->operands.size(); i += 2) held.push_back(it->operands[i]);
      for (std::size_t i = 0; i + 1 < it->operands.size();) {
        if (it->operands[i] != id && it->operands[i + 1] != id) { i += 2; continue; }
        // A copy that has lost its source is on its own from here.
        if (it->operands[i + 1] != id) freed.push_back(it->operands[i + 1]);
        it->operands.erase(it->operands.begin() + std::ptrdiff_t(i), it->operands.begin() + std::ptrdiff_t(i + 2));
        it->operandPart.erase(it->operandPart.begin() + std::ptrdiff_t(i), it->operandPart.begin() + std::ptrdiff_t(i + 2));
      }
      if (it->operands.size() >= 2) { ++it; continue; }
      dropped.push_back(it->id); gone.push_back(it->name); it = myConstraints.erase(it);
      continue;
    }
    const bool touches =
        std::find(it->operands.begin(), it->operands.end(), id) != it->operands.end();
    if (touches) { dropped.push_back(it->id); gone.push_back(it->name); it = myConstraints.erase(it); }
    else         { ++it; }
  }
  for (const auto& name : gone) unbindFrom(name);

  // Compact the parameter array. Removed slots are taken out and every
  // surviving index is renumbered through an explicit old->new map, so there
  // is no arithmetic to get subtly wrong.
  std::vector<int> doomed = ent->params;
  std::sort(doomed.begin(), doomed.end());
  std::vector<int> remap(myParams.size(), -1);
  std::size_t d = 0;
  int next = 0;
  for (std::size_t i = 0; i < myParams.size(); ++i) {
    if (d < doomed.size() && int(i) == doomed[d]) { ++d; continue; }
    remap[i] = next++;
  }
  for (auto it = doomed.rbegin(); it != doomed.rend(); ++it)
    myParams.erase(myParams.begin() + *it);

  myEntities.erase(ent);
  for (auto& e : myEntities)
    for (int& p : e.params)
      if (p >= 0 && p < int(remap.size())) p = remap[std::size_t(p)];
  // A box that has lost a line is not a box: its text stands by its anchor.
  for (auto& e : myEntities)
    if (std::find(e.textBox.begin(), e.textBox.end(), id) != e.textBox.end()) e.textBox.clear();

  // A snapshot taken before the deletion no longer matches the parameter
  // vector, so it is dropped rather than restored onto a different shape.
  mySaved.clear();
  myDragging = false;
  joinLooseEnds(freed, held);
  return dropped;
}

bool Sketch::setValue(ConstraintId id, double v) {
  if (!std::isfinite(v)) return false;       // not a size anything can be given
  for (auto& c : myConstraints) {
    if (c.id != id) continue;
    if (c.driving && c.value != v) myPending.emplace_back(id, c.value);
    c.value = v;
    return true;
  }
  return false;
}

bool Sketch::setDriving(ConstraintId id, bool driving) {
  for (auto& c : myConstraints)
    if (c.id == id) { c.driving = driving; return true; }
  return false;
}

bool Sketch::flipAlignment(ConstraintId id) {
  for (auto& c : myConstraints) {
    if (c.id != id) continue;
    if (c.alignment == Alignment::Aligned)      c.alignment = Alignment::AntiAligned;
    else if (c.alignment == Alignment::AntiAligned) c.alignment = Alignment::Aligned;
    else if (c.halfSpace != 0)                  c.halfSpace = -c.halfSpace;
    else return false;
    return true;
  }
  return false;
}


// ------------------------------------------------------------- expressions
//
// A dimension bound to an expression must track what it references. The app
// had a one-shot evaluator, so `d2 = d1 * 2` computed a number once and then
// went stale the moment d1 changed -- which is worse than no binding at all,
// because the UI implied a relationship that did not hold.

namespace {

// Words the grammar owns. They are not dimension names, so they are neither
// looked up nor reported as unknown.
bool reservedWord(const std::string& n) {
  static const char* const k[] = {"mm", "cm", "m", "in", "ft", "deg", "rad", "pi", "PI",
                                  "sqrt", "abs", "sin", "cos", "tan", "asin", "acos", "atan",
                                  "min", "max", "floor", "ceil", "round", "pow", "exp", "ln", "log",
                                  "sign", "sinh", "cosh", "tanh", "asinh", "acosh", "atanh", "atan2", "um"};
  for (const char* w : k) if (n == w) return true;
  return false;
}

double gLengthUnit = 1.0;   // mm per design unit

// Recursive descent over:
//   number [unit] | name | function(args) | ( ) | unary - | ^ | * / | + -
//
// Lengths are millimetres and angles are DEGREES. A unit after a number
// converts it: "2 in" is 50.8. Every value carries its power of length, so
// the design's unit applies only where a bare number IS a length: in
// "10 + d1" the 10 is ten design units, in "d1 * 2" the 2 is just two, and a
// bare "10" typed for a length is ten design units.
struct ExprParser {
  struct Q { double v = 0; double d = 0; };   // value, power of length
  const std::string& src;
  std::size_t i = 0;
  const std::map<std::string, double>& vars;
  const std::set<std::string>* angles;
  std::string err;

  ExprParser(const std::string& s, const std::map<std::string, double>& v,
             const std::set<std::string>* a = nullptr)
    : src(s), vars(v), angles(a) {}

  void ws() { while (i < src.size() && std::isspace((unsigned char)src[i])) ++i; }
  bool eat(char ch) { ws(); if (i < src.size() && src[i] == ch) { ++i; return true; } return false; }

  std::string word() {
    const std::size_t b = i;
    while (i < src.size() && (std::isalnum((unsigned char)src[i]) || src[i] == '_')) ++i;
    return src.substr(b, i - b);
  }

  // A unit directly after a number. Anything else is put back.
  Q unitFactor() {
    const std::size_t save = i;
    ws();
    if (i < src.size() && std::isalpha((unsigned char)src[i])) {
      const std::string u = word();
      if (u == "mm")  return {1.0, 1};
      if (u == "um")  return {0.001, 1};
      if (u == "cm")  return {10.0, 1};
      if (u == "m")   return {1000.0, 1};
      if (u == "in")  return {25.4, 1};
      if (u == "ft")  return {304.8, 1};
      if (u == "deg") return {1.0, 0};
      if (u == "rad") return {180.0 / M_PI, 0};
    }
    i = save;
    return {1.0, 0};
  }

  // Adding a bare number to a length: the number is in the design's unit.
  void unify(Q& a, Q& b) {
    if (a.d == 0 && b.d != 0) { a.v *= std::pow(gLengthUnit, b.d); a.d = b.d; }
    else if (b.d == 0 && a.d != 0) { b.v *= std::pow(gLengthUnit, a.d); b.d = a.d; }
  }

  Q call(const std::string& fn) {
    std::vector<Q> a;
    if (!eat(')')) {
      for (;;) {
        a.push_back(sum());
        if (!err.empty()) return {};
        if (eat(')')) break;
        if (!eat(',')) { err = "missing ')' after " + fn; return {}; }
      }
    }
    auto need = [&](std::size_t n) {
      if (a.size() == n) return true;
      err = fn + " takes " + std::to_string(n) + (n == 1 ? " value" : " values");
      return false;
    };
    const double d2r = M_PI / 180.0;
    if (fn == "sqrt")  { if (!need(1)) return {}; if (a[0].v < 0) { err = "sqrt of a negative number"; return {}; } return {std::sqrt(a[0].v), a[0].d / 2}; }
    if (fn == "abs")   { return need(1) ? Q{std::fabs(a[0].v), a[0].d} : Q{}; }
    if (fn == "sin")   { return need(1) ? Q{std::sin(a[0].v * d2r), 0} : Q{}; }
    if (fn == "cos")   { return need(1) ? Q{std::cos(a[0].v * d2r), 0} : Q{}; }
    if (fn == "tan")   { return need(1) ? Q{std::tan(a[0].v * d2r), 0} : Q{}; }
    if (fn == "asin")  { return need(1) ? Q{std::asin(a[0].v) / d2r, 0} : Q{}; }
    if (fn == "acos")  { return need(1) ? Q{std::acos(a[0].v) / d2r, 0} : Q{}; }
    if (fn == "atan")  { return need(1) ? Q{std::atan(a[0].v) / d2r, 0} : Q{}; }
    // Rounding a length rounds it in the design's unit.
    auto rounded = [&](double (*f)(double)) {
      const double k = a[0].d != 0 ? std::pow(gLengthUnit, a[0].d) : 1.0;
      return Q{f(a[0].v / k) * k, a[0].d};
    };
    if (fn == "floor") { return need(1) ? rounded(std::floor) : Q{}; }
    if (fn == "ceil")  { return need(1) ? rounded(std::ceil) : Q{}; }
    if (fn == "round") { return need(1) ? rounded(std::round) : Q{}; }
    if (fn == "pow")   { return need(2) ? Q{std::pow(a[0].v, a[1].v), a[0].d * a[1].v} : Q{}; }
    if (fn == "exp")   { return need(1) ? Q{std::exp(a[0].v), 0} : Q{}; }
    if (fn == "ln" || fn == "log") {
      if (!need(1)) return {};
      if (a[0].v <= 0) { err = fn + " of a number that is not positive"; return {}; }
      return {fn == "ln" ? std::log(a[0].v) : std::log10(a[0].v), 0};
    }
    if (fn == "sign")  { return need(1) ? Q{double((a[0].v > 0) - (a[0].v < 0)), 0} : Q{}; }
    if (fn == "sinh")  { return need(1) ? Q{std::sinh(a[0].v), 0} : Q{}; }
    if (fn == "cosh")  { return need(1) ? Q{std::cosh(a[0].v), 0} : Q{}; }
    if (fn == "tanh")  { return need(1) ? Q{std::tanh(a[0].v), 0} : Q{}; }
    if (fn == "asinh") { return need(1) ? Q{std::asinh(a[0].v), 0} : Q{}; }
    if (fn == "acosh") { return need(1) ? Q{std::acosh(a[0].v), 0} : Q{}; }
    if (fn == "atanh") { return need(1) ? Q{std::atanh(a[0].v), 0} : Q{}; }
    if (fn == "atan2") {
      // The angle of (x, y), from two lengths or two numbers alike.
      if (!need(2)) return {};
      unify(a[0], a[1]);
      return {std::atan2(a[0].v, a[1].v) / d2r, 0};
    }
    if (fn == "min" || fn == "max") {
      if (a.empty()) { err = fn + " needs at least one value"; return {}; }
      Q v = a[0];
      for (Q x : a) { unify(v, x); v.v = fn == "min" ? std::min(v.v, x.v) : std::max(v.v, x.v); }
      return v;
    }
    err = "unknown function '" + fn + "'";
    return {};
  }

  Q primary() {
    ws();
    if (i >= src.size()) { err = "unexpected end of expression"; return {}; }
    if (eat('(')) {
      const Q v = sum();
      if (!eat(')')) { if (err.empty()) err = "missing ')'"; }
      return v;
    }
    if (eat('-')) { Q q = power(); q.v = -q.v; return q; }
    if (eat('+')) return power();
    if (std::isdigit((unsigned char)src[i]) || src[i] == '.') {
      double v = 0;
      const std::size_t used = readNumber(src, i, v);
      if (!used) { err = "bad number"; return {}; }
      i += used;
      const Q u = unitFactor();
      return {v * u.v, u.d};
    }
    if (std::isalpha((unsigned char)src[i]) || src[i] == '_') {
      const std::string name = word();
      if (eat('(')) return call(name);
      if (name == "pi" || name == "PI") return {M_PI, 0};
      auto it = vars.find(name);
      if (it == vars.end()) { err = "unknown name '" + name + "'"; return {}; }
      return {it->second, angles && angles->count(name) ? 0.0 : 1.0};
    }
    err = std::string("unexpected '") + src[i] + "'";
    return {};
  }

  Q power() {
    Q base = primary();
    if (!err.empty()) return {};
    if (eat('^')) {   // right associative
      const Q e = power();
      return {std::pow(base.v, e.v), base.d * e.v};
    }
    return base;
  }

  Q product() {
    Q v = power();
    for (;;) {
      if (!err.empty()) return {};
      ws();
      if (eat('*')) { const Q b = power(); v.v *= b.v; v.d += b.d; }
      else if (eat('/')) {
        const Q d = power();
        if (!err.empty()) return {};
        if (std::fabs(d.v) < 1e-300) { err = "division by zero"; return {}; }
        v.v /= d.v; v.d -= d.d;
      } else return v;
    }
  }

  Q sum() {
    Q v = product();
    for (;;) {
      if (!err.empty()) return {};
      ws();
      if (eat('+'))      { Q b = product(); unify(v, b); v.v += b.v; }
      else if (eat('-')) { Q b = product(); unify(v, b); v.v -= b.v; }
      else return v;
    }
  }

  // The value: in mm when `wantLength`, a bare number otherwise (a count, a
  // ratio, degrees).
  //
  // What the expression came to has a dimension -- a bare number, a length,
  // a length times a length -- and is held in mm to that power. It is turned
  // into what was asked for through the design's own unit: a bare 4 wanted
  // as a length is 4 design units; a parameter n = 4 (held as a length, like
  // every parameter) wanted as a count is 4, not 101.6 in an inch design;
  // len * k with both typed as plain numbers is that many design units.
  double run(bool wantLength = true) {
    Q v = sum();
    ws();
    if (err.empty() && i != src.size()) err = std::string("unexpected '") + src[i] + "'";
    if (err.empty() && !std::isfinite(v.v)) err = "the result is not a number";
    const double want = wantLength ? 1.0 : 0.0;
    if (v.d != want && gLengthUnit != 1.0) {
      v.v *= std::pow(gLengthUnit, want - v.d);
      // 4 in is held as 101.6 mm, and 101.6 / 25.4 is 3.9999999999999996: a
      // count read from that is three. What comes back within rounding of a
      // whole number is that number.
      if (!wantLength) {
        const double whole = std::round(v.v);
        if (std::fabs(v.v - whole) <= 1e-9 * std::max(1.0, std::fabs(whole))) v.v = whole;
      }
    }
    return v.v;
  }
};

// Names an expression refers to, so the dependency graph can be built without
// evaluating anything.
std::vector<std::string> namesIn(const std::string& e) {
  std::vector<std::string> out;
  for (std::size_t i = 0; i < e.size();) {
    if (std::isalpha((unsigned char)e[i]) || e[i] == '_') {
      const std::size_t b = i;
      while (i < e.size() && (std::isalnum((unsigned char)e[i]) || e[i] == '_')) ++i;
      const std::string n = e.substr(b, i - b);
      if (!reservedWord(n)) out.push_back(n);
    } else if (std::isdigit((unsigned char)e[i]) || e[i] == '.') {
      // Skip a whole number, so the 'e' of 1e3 is not read as a name.
      double skipped = 0;
      const std::size_t used = readNumber(e, i, skipped);
      i += used ? used : 1;
    } else ++i;
  }
  return out;
}

}  // namespace

void   setLengthUnit(double mmPerUnit) { gLengthUnit = mmPerUnit > 0 ? mmPerUnit : 1.0; }
double lengthUnit() { return gLengthUnit; }

bool evalExpression(const std::string& expr, const std::map<std::string, double>& vars,
                    double& out, std::string* error, bool wantLength,
                    const std::set<std::string>* angles) {
  ExprParser p(expr, vars, angles);
  const double v = p.run(wantLength);
  if (!p.err.empty()) { if (error) *error = p.err; return false; }
  out = v;
  return true;
}

std::vector<std::string> expressionNames(const std::string& expr) { return namesIn(expr); }

bool isPlainNumber(const std::string& text, double& out) {
  std::size_t i = 0;
  while (i < text.size() && std::isspace((unsigned char)text[i])) ++i;
  if (i >= text.size()) return false;
  const std::size_t used = readNumber(text, i, out);
  if (!used) return false;
  // "nan" and "inf" read as numbers, and are not ones anybody can model with.
  if (!std::isfinite(out)) return false;
  i += used;
  while (i < text.size() && std::isspace((unsigned char)text[i])) ++i;
  return i == text.size();
}

bool Sketch::setExpression(ConstraintId id, const std::string& expr) {
  for (auto& c : myConstraints)
    if (c.id == id) { c.expression = expr; return true; }
  return false;
}

const std::string& Sketch::expressionOf(ConstraintId id) const {
  static const std::string empty;
  for (const auto& c : myConstraints) if (c.id == id) return c.expression;
  return empty;
}

bool Sketch::evaluate(const std::string& expr, double& out, std::string* error,
                      ConstraintId self) const {
  std::map<std::string, double> vars = myVars;
  for (const auto& c : myConstraints)
    if (!c.name.empty() && c.id != self) vars[c.name] = toUser(c);
  // Referring to yourself, or to something that depends on you, is a cycle.
  if (self) {
    const Constraint* me = constraint(self);
    if (me && !me->name.empty()) {
      vars.erase(me->name);
      std::set<std::string> banned{me->name};
      bool grew = true;
      while (grew) {
        grew = false;
        for (const auto& c : myConstraints) {
          if (c.name.empty() || c.expression.empty() || banned.count(c.name)) continue;
          for (const auto& n : namesIn(c.expression))
            if (banned.count(n)) { banned.insert(c.name); grew = true; break; }
        }
      }
      for (const auto& n : namesIn(expr))
        if (banned.count(n)) {
          if (error) *error = n == me->name ? "a dimension cannot refer to itself"
                                            : "'" + n + "' already depends on " + me->name;
          return false;
        }
    }
  }
  std::set<std::string> angles = myAngleVars;
  for (const auto& c : myConstraints)
    if (!c.name.empty() && c.type == ConstraintType::Angle) angles.insert(c.name);
  bool wantLength = true;
  if (const Constraint* me = self ? constraint(self) : nullptr; me && me->type == ConstraintType::Angle)
    wantLength = false;
  ExprParser p(expr, vars, &angles);
  const double v = p.run(wantLength);
  if (!p.err.empty()) { if (error) *error = p.err; return false; }
  out = v;
  return true;
}

bool isReservedName(const std::string& name) { return reservedWord(name); }

// A dimension that is gone can no longer be referred to. What was written in
// terms of it keeps the value it has, as a plain number: left as it was, the
// expression named something unknown and every solve of the sketch failed
// from then on.
void Sketch::unbindFrom(const std::string& name) {
  if (name.empty()) return;
  for (const auto& c : myConstraints) if (c.name == name) return;      // another by that name still exists
  for (auto& c : myConstraints) {
    if (c.expression.empty()) continue;
    for (const auto& used : namesIn(c.expression))
      if (used == name) { c.expression.clear(); break; }
  }
}

bool Sketch::setConstraintName(ConstraintId id, const std::string& name) {
  if (name.empty() || !(std::isalpha((unsigned char)name[0]) || name[0] == '_')) return false;
  for (char ch : name)
    if (!(std::isalnum((unsigned char)ch) || ch == '_')) return false;
  // A unit or a function: an expression would read it as that, never as this.
  if (reservedWord(name)) return false;
  Constraint* me = nullptr;
  for (auto& c : myConstraints) {
    if (c.id == id) me = &c;
    else if (c.name == name) return false;
  }
  if (!me) return false;
  const std::string was = me->name;
  if (was == name) return true;
  // Everything that referred to the old name follows the rename.
  if (!was.empty())
    for (auto& c : myConstraints) {
      if (c.expression.empty()) continue;
      std::string out;
      const std::string& e = c.expression;
      for (std::size_t i = 0; i < e.size();) {
        if (std::isalpha((unsigned char)e[i]) || e[i] == '_') {
          const std::size_t b = i;
          while (i < e.size() && (std::isalnum((unsigned char)e[i]) || e[i] == '_')) ++i;
          const std::string tok = e.substr(b, i - b);
          out += (tok == was) ? name : tok;
        } else out += e[i++];
      }
      c.expression = out;
    }
  me->name = name;
  return true;
}

bool Sketch::setLabel(ConstraintId id, double u, double v) {
  for (auto& c : myConstraints)
    if (c.id == id) { c.labelU = u; c.labelV = v; c.hasLabel = true; return true; }
  return false;
}

// An angle is stored in radians, because that is what the solver wants, and
// spoken in degrees, because that is what a person types. Every value that
// crosses between an expression and a constraint goes through these two.
double Sketch::toUser(const Constraint& c) {
  return c.type == ConstraintType::Angle ? c.value * 180.0 / M_PI : c.value;
}
double Sketch::fromUser(const Constraint& c, double v) {
  return c.type == ConstraintType::Angle ? v * M_PI / 180.0 : v;
}

std::string Sketch::evaluateExpressions() {
  // name -> constraint index, for every NAMED dimension.
  std::map<std::string, std::size_t> byName;
  for (std::size_t i = 0; i < myConstraints.size(); ++i)
    if (!myConstraints[i].name.empty()) byName[myConstraints[i].name] = i;

  // Depth-first evaluation with an explicit colour mark, so a cycle is
  // reported by name rather than recursing until the stack gives out.
  enum Mark : std::uint8_t { White, Grey, Black };
  std::vector<Mark> mark(myConstraints.size(), White);
  std::map<std::string, double> value;
  std::string error;
  std::set<std::string> angles = myAngleVars;
  for (const auto& c : myConstraints)
    if (!c.name.empty() && c.type == ConstraintType::Angle) angles.insert(c.name);

  std::function<void(std::size_t)> visit = [&](std::size_t idx) {
    if (!error.empty() || mark[idx] == Black) return;
    Constraint& c = myConstraints[idx];
    if (mark[idx] == Grey) {
      error = "expression cycle through '" + c.name + "'";
      return;
    }
    mark[idx] = Grey;
    if (!c.expression.empty()) {
      for (const auto& n : namesIn(c.expression)) {
        auto it = byName.find(n);
        if (it == byName.end()) {
          if (myVars.count(n)) continue;          // an outside name
          error = "unknown name '" + n + "'";
          break;
        }
        visit(it->second);
        if (!error.empty()) break;
      }
      if (error.empty()) {
        // As the value field's preview works it out (evaluate()): an angle
        // is an angle, whatever unit lengths are in. Without this an angle
        // typed as "90 / 3" in an inch design was taken for a length and
        // solved at 762 degrees.
        ExprParser p(c.expression, value, &angles);
        const double v = p.run(c.type != ConstraintType::Angle);
        if (!p.err.empty()) error = "in '" + c.name + "': " + p.err;
        else {
          // A value that arrives through an expression is an edit like any
          // other, and is walked to in steps like any other: a plate halved
          // through a document parameter is the same move as one halved by
          // typing.
          const double nv = fromUser(c, v);
          if (c.driving && nv != c.value) {
            bool have = false;
            for (const auto& q : myPending) if (q.first == c.id) have = true;
            if (!have) myPending.emplace_back(c.id, c.value);
          }
          c.value = nv;
        }
      }
    }
    mark[idx] = Black;
    if (!c.name.empty()) value[c.name] = toUser(c);
  };

  // Outside names first, so a local dimension of the same name shadows them.
  for (const auto& kv : myVars) value[kv.first] = kv.second;
  // Seed literals so an expression can reference a plain dimension that has
  // not been visited yet.
  for (const auto& c : myConstraints)
    if (!c.name.empty() && c.expression.empty()) value[c.name] = toUser(c);

  for (std::size_t i = 0; i < myConstraints.size() && error.empty(); ++i) visit(i);
  return error;
}

// ------------------------------------------------------------------ solver

bool Sketch::rebuildSolver(bool initialise) {
  Impl& im = *myImpl;
  im.sys.clear();
  im.points.clear(); im.lines.clear(); im.circles.clear(); im.arcs.clear();
  im.ellipses.clear();
  im.parts.clear();

  auto P = [&](int ix, int iy) {
    GCS::Point p; p.x = &myParams[ix]; p.y = &myParams[iy]; return p;
  };

  for (const auto& e : myEntities) {
    switch (e.type) {
      case GeomType::Point:
      case GeomType::Text: {
        GCS::Point p = P(e.params[0], e.params[1]);
        im.points[e.id] = p;
        im.parts[{e.id,0}] = p;
        break;
      }
      case GeomType::Line: {
        GCS::Line l;
        l.p1 = P(e.params[0], e.params[1]);
        l.p2 = P(e.params[2], e.params[3]);
        im.lines[e.id] = l;
        im.parts[{e.id,0}] = l.p1;
        im.parts[{e.id,1}] = l.p2;
        break;
      }
      case GeomType::Circle: {
        GCS::Circle c;
        c.center = P(e.params[0], e.params[1]);
        c.rad = &myParams[e.params[2]];
        im.circles[e.id] = c;
        im.parts[{e.id,2}] = c.center;
        break;
      }
      case GeomType::BSpline: {
        // The curve is NOT handed to planegcs. Its poles are, as ordinary
        // points -- which is how a spline is really controlled: you pin the
        // ends and the tangents, not the curve's interior. The poles then
        // carry exactly the degrees of freedom the spline has, so the DOF
        // readout stays honest without a spline-shaped special case in it.
        for (std::size_t i = 0; i + 1 < e.params.size(); i += 2)
          im.parts[{e.id, int(i / 2)}] = P(e.params[i], e.params[i + 1]);
        break;
      }
      case GeomType::Ellipse: {
        GCS::Ellipse el;
        el.center = P(e.params[0], e.params[1]);
        el.focus1 = P(e.params[2], e.params[3]);
        el.radmin = &myParams[e.params[4]];
        im.ellipses[e.id] = el;
        im.parts[{e.id, 2}] = el.center;
        // The focus is addressable too, so a constraint can be put on it --
        // which is how you dimension an ellipse's eccentricity.
        im.parts[{e.id, 3}] = el.focus1;
        break;
      }
      case GeomType::Arc: {
        GCS::Arc a;
        a.center = P(e.params[0], e.params[1]);
        a.rad = &myParams[e.params[2]];
        a.startAngle = &myParams[e.params[3]];
        a.endAngle   = &myParams[e.params[4]];
        a.start = P(e.params[5], e.params[6]);
        a.end   = P(e.params[7], e.params[8]);
        im.arcs[e.id] = a;
        im.parts[{e.id,0}] = a.start;
        im.parts[{e.id,1}] = a.end;
        im.parts[{e.id,2}] = a.center;
        // An arc's endpoints must stay on the arc; planegcs models this with
        // explicit rules rather than implying it.
        im.sys.addConstraintArcRules(a, 0);
        break;
      }
    }
  }

  for (auto& c : myConstraints) {
    if (im.filtered && !im.active.count(c.id)) continue;
    const int tag = int(c.id);
    auto part = [&](std::size_t i) -> GCS::Point* {
      if (i >= c.operands.size()) return nullptr;
      auto it = im.parts.find({c.operands[i], c.operandPart[i]});
      return it == im.parts.end() ? nullptr : &it->second;
    };
    auto line = [&](std::size_t i) -> GCS::Line* {
      if (i >= c.operands.size()) return nullptr;
      auto it = im.lines.find(c.operands[i]);
      return it == im.lines.end() ? nullptr : &it->second;
    };
    auto circ = [&](std::size_t i) -> GCS::Circle* {
      if (i >= c.operands.size()) return nullptr;
      auto it = im.circles.find(c.operands[i]);
      return it == im.circles.end() ? nullptr : &it->second;
    };
    auto arc = [&](std::size_t i) -> GCS::Arc* {
      if (i >= c.operands.size()) return nullptr;
      auto it = im.arcs.find(c.operands[i]);
      return it == im.arcs.end() ? nullptr : &it->second;
    };

    switch (c.type) {
      case ConstraintType::Coincident: {
        auto *a = part(0), *b = part(1);
        if (a && b) im.sys.addConstraintP2PCoincident(*a, *b, tag, c.driving);
        break;
      }
      case ConstraintType::PointOnObject: {
        auto* p = part(0);
        if (!p) break;
        if (auto* l = line(1))       im.sys.addConstraintPointOnLine(*p, *l, tag, c.driving);
        else if (auto* a = arc(1))   im.sys.addConstraintPointOnArc(*p, *a, tag, c.driving);
        else if (auto* k = circ(1))  im.sys.addConstraintPointOnCircle(*p, *k, tag, c.driving);
        break;
      }
      // A line, or two points: "these two points are level" is how a hole
      // centre is lined up with a corner, and it needs no line between them.
      case ConstraintType::Horizontal:
        if (auto *a = part(0), *b = part(1); a && b && c.operands.size() >= 2)
          im.sys.addConstraintHorizontal(*a, *b, tag, c.driving);
        else if (auto* l = line(0)) im.sys.addConstraintHorizontal(*l, tag, c.driving);
        break;
      case ConstraintType::Vertical:
        if (auto *a = part(0), *b = part(1); a && b && c.operands.size() >= 2)
          im.sys.addConstraintVertical(*a, *b, tag, c.driving);
        else if (auto* l = line(0)) im.sys.addConstraintVertical(*l, tag, c.driving);
        break;
      case ConstraintType::Parallel:
        if (auto *a = line(0), *b = line(1); a && b)
          im.sys.addConstraintParallel(*a, *b, tag, c.driving);
        break;
      case ConstraintType::Perpendicular:
        if (auto *a = line(0), *b = line(1); a && b)
          im.sys.addConstraintPerpendicular(*a, *b, tag, c.driving);
        break;
      case ConstraintType::Tangent: {
        // ENDPOINT TANGENCY FIRST, and this is the one that matters.
        //
        // When the two curves already meet at a coincident endpoint -- which is
        // every slot, every tangent arc, every rounded corner, i.e. almost all
        // real tangency -- the plain "distance from centre to line equals the
        // radius" form is numerically degenerate there. planegcs reported four
        // of the slot's constraints as dependent, and once it decides part of
        // the system is degenerate it stops enforcing constraints ELSEWHERE in
        // the sketch: a Parallel between two unrelated lines silently did
        // nothing as long as a slot existed anywhere on the canvas.
        //
        // FreeCAD solves this with tangent-via-point, and so does this now:
        // constrain the ANGLE between the two curves at the shared point to
        // zero (or pi), which is well conditioned exactly where the other form
        // is not.
        if (c.operands.size() >= 2) {
          GCS::Point* shared = nullptr;
          for (const auto& k : myConstraints) {
            if (k.type != ConstraintType::Coincident || k.operands.size() < 2) continue;
            const bool same = (k.operands[0] == c.operands[0] && k.operands[1] == c.operands[1]);
            const bool swap = (k.operands[0] == c.operands[1] && k.operands[1] == c.operands[0]);
            if (!same && !swap) continue;
            if (k.operandPart.size() < 2) continue;
            auto it = im.parts.find({k.operands[0], k.operandPart[0]});
            if (it != im.parts.end()) { shared = &it->second; break; }
          }
          if (shared) {
            auto curveOf = [&](std::size_t i) -> GCS::Curve* {
              if (auto* l = line(i)) return l;
              if (auto* a = arc(i))  return a;
              if (auto* k = circ(i)) return k;
              return nullptr;
            };
            GCS::Curve* ca = curveOf(0);
            GCS::Curve* cb = curveOf(1);
            if (ca && cb) {
              // Aligned means the two tangent directions agree at the shared
              // point; anti-aligned means they oppose. Captured when the
              // constraint was made and never touched by the solver, which is
              // what stops a tangency flipping to the other branch.
              double& target = im.viaAngle[c.id];
              target = (c.alignment == Alignment::AntiAligned) ? M_PI : 0.0;
              im.sys.addConstraintAngleViaPoint(*ca, *cb, *shared, &target,
                                                tag, c.driving);
              break;
            }
          }
        }

        // Otherwise the ordinary forms: every combination planegcs offers, in
        // EITHER operand order.
        //
        // This used to require line(0) and circ(1) exactly, and im.arcs was
        // written and never read, so tangency between a line and an ARC -- the
        // thing every slot and every tangent arc is made of -- added nothing
        // to the solver at all. constrain() still returned a live id, so the
        // constraint appeared in the list, the DOF readout did not move, and
        // the geometry was held together by coincidence alone.
        const bool ccw = c.alignment != Alignment::AntiAligned;
        auto *l0 = line(0), *l1 = line(1);
        auto *a0 = arc(0),  *a1 = arc(1);
        auto *c0 = circ(0), *c1 = circ(1);
        if (l0 && a1)       im.sys.addConstraintTangent(*l0, *a1, ccw, tag, c.driving);
        else if (l1 && a0)  im.sys.addConstraintTangent(*l1, *a0, ccw, tag, c.driving);
        else if (l0 && c1)  im.sys.addConstraintTangent(*l0, *c1, ccw, tag, c.driving);
        else if (l1 && c0)  im.sys.addConstraintTangent(*l1, *c0, ccw, tag, c.driving);
        else if (a0 && a1)  im.sys.addConstraintTangent(*a0, *a1, tag, c.driving);
        else if (c0 && a1)  im.sys.addConstraintTangent(*c0, *a1, tag, c.driving);
        else if (a0 && c1)  im.sys.addConstraintTangent(*c1, *a0, tag, c.driving);
        else if (c0 && c1)  im.sys.addConstraintTangent(*c0, *c1, tag, c.driving);
        break;
      }
      case ConstraintType::Equal: {
        // Lines compare length; circles and arcs compare radius, in any mix.
        auto *la = line(0), *lb = line(1);
        auto *aa = arc(0),  *ab = arc(1);
        auto *ca = circ(0), *cb = circ(1);
        if (la && lb)      im.sys.addConstraintEqualLength(*la, *lb, tag, c.driving);
        else if (aa && ab) im.sys.addConstraintEqualRadius(*aa, *ab, tag, c.driving);
        else if (ca && ab) im.sys.addConstraintEqualRadius(*ca, *ab, tag, c.driving);
        else if (aa && cb) im.sys.addConstraintEqualRadius(*cb, *aa, tag, c.driving);
        else if (ca && cb) im.sys.addConstraintEqualRadius(*ca, *cb, tag, c.driving);
        break;
      }
      case ConstraintType::Distance:
        // Point to point, or point to LINE when the second operand names a
        // whole line (part -1). The second form is what the distance between
        // two parallel edges, or from a hole to an edge, is made of.
        if (auto *a = part(0), *b = part(1); a && b)
          im.sys.addConstraintP2PDistance(*a, *b, &c.value, tag, c.driving);
        else if (auto *q = part(0); q)
          if (auto* l = line(1))
            // The side the point was on when the dimension was made, so the
            // solver cannot satisfy "10 from this edge" on the far side of it.
            im.sys.addConstraintP2LDistance(*q, *l, &c.value,
                                            c.alignment != Alignment::AntiAligned,
                                            tag, c.driving);
        break;
      case ConstraintType::DistanceX:
        if (auto *a = part(0), *b = part(1); a && b)
          im.sys.addConstraintDifference(a->x, b->x, &c.value, tag, c.driving);
        break;
      case ConstraintType::DistanceY:
        if (auto *a = part(0), *b = part(1); a && b)
          im.sys.addConstraintDifference(a->y, b->y, &c.value, tag, c.driving);
        break;
      case ConstraintType::Radius:
        if (auto* a = arc(0))        im.sys.addConstraintArcRadius(*a, &c.value, tag, c.driving);
        else if (auto* ci = circ(0)) im.sys.addConstraintCircleRadius(*ci, &c.value, tag, c.driving);
        break;
      case ConstraintType::Diameter:
        if (auto* a = arc(0))        im.sys.addConstraintArcDiameter(*a, &c.value, tag, c.driving);
        else if (auto* ci = circ(0)) im.sys.addConstraintCircleDiameter(*ci, &c.value, tag, c.driving);
        break;
      case ConstraintType::Angle:
        if (auto *a = line(0), *b = line(1); a && b) {
          // Between two RAYS: each line the way it runs, or (part 1) turned
          // round. Two lines make four corners, and which of them a
          // dimension measures is which pair of rays it was put between.
          GCS::Line la = *a, lb = *b;
          if (c.operandPart.size() > 0 && c.operandPart[0] == 1) std::swap(la.p1, la.p2);
          if (c.operandPart.size() > 1 && c.operandPart[1] == 1) std::swap(lb.p1, lb.p2);
          im.sys.addConstraintL2LAngle(la, lb, &c.value, tag, c.driving);
        }
        break;
      case ConstraintType::CoordinateX:
        if (auto* p = part(0)) im.sys.addConstraintCoordinateX(*p, &c.value, tag, c.driving);
        break;
      case ConstraintType::CoordinateY:
        if (auto* p = part(0)) im.sys.addConstraintCoordinateY(*p, &c.value, tag, c.driving);
        break;
      case ConstraintType::Symmetric:
        // Two points symmetric about a line, or about a third point. Both
        // forms exist because a mirror line is not always drawn.
        if (auto *a = part(0), *b = part(1); a && b) {
          if (auto* l = line(2)) im.sys.addConstraintP2PSymmetric(*a, *b, *l, tag, c.driving);
          else if (auto* p = part(2)) im.sys.addConstraintP2PSymmetric(*a, *b, *p, tag, c.driving);
        }
        break;
      case ConstraintType::Midpoint:
        if (auto *a = line(0), *b = line(1); a && b)
          im.sys.addConstraintMidpointOnLine(*a, *b, tag, c.driving);
        else {
          // A point at the middle of a line, picked in either order: on the
          // line's perpendicular bisector AND on the line (the bisector alone
          // leaves it free to slide away from the line).
          GCS::Line* l = line(1);
          GCS::Point* p = l ? part(0) : nullptr;
          if (!l) { l = line(0); p = l ? part(1) : nullptr; }
          if (l && p) im.sys.addConstraintP2PSymmetric(l->p1, l->p2, *p, tag, c.driving);
        }
        break;
      case ConstraintType::Curvature:
        break;      // followSplineEnds(): the spline follows, nothing is solved for
      case ConstraintType::Offset:
        // Pair by pair, every copy held to its own source and to nothing
        // else: a copy is then exactly as fixed as what it was offset from,
        // and no two of these equations say the same thing twice -- which the
        // obvious way (join the copies end to end, then hold each one's
        // distance) does wherever two of them meet tangent, a line running
        // into the arc of a rounded corner.
        for (std::size_t i = 0; i + 1 < c.operands.size(); i += 2) {
          const int flags = offsetFlags(c.operandPart[i + 1]);
          const bool inward = flags & kOffsetInward;
          if (auto *s = line(i), *n = line(i + 1); s && n) {
            im.sys.addConstraintParallel(*s, *n, tag, c.driving);
            im.sys.addConstraintP2LDistance(n->p1, *s, &c.value, !inward, tag, c.driving);
            // An end that is tied stays square across from its source's: the
            // copy is as long as the original, moved over.
            const bool rev = flags & kOffsetReversed;
            if (flags & kOffsetStart)
              im.sys.addConstraintPerpendicular(s->p1, s->p2, rev ? s->p2 : s->p1, n->p1, tag, c.driving);
            if (flags & kOffsetEnd)
              im.sys.addConstraintPerpendicular(s->p1, s->p2, rev ? s->p1 : s->p2, n->p2, tag, c.driving);
            continue;
          }
          // Circles and arcs, in any mix: one centre, radii `value` apart.
          GCS::Circle* s = arc(i) ? static_cast<GCS::Circle*>(arc(i)) : circ(i);
          GCS::Circle* n = arc(i + 1) ? static_cast<GCS::Circle*>(arc(i + 1)) : circ(i + 1);
          if (!s || !n) continue;
          im.sys.addConstraintP2PCoincident(s->center, n->center, tag, c.driving);
          if (inward) im.sys.addConstraintDifference(n->rad, s->rad, &c.value, tag, c.driving);
          else        im.sys.addConstraintDifference(s->rad, n->rad, &c.value, tag, c.driving);
          // A tied end of an arc opens at the angle its source's does.
          if (auto *sa = arc(i), *na = arc(i + 1); sa && na) {
            const bool atStart = flags & kOffsetStart, atEnd = flags & kOffsetEnd;
            if (atStart || atEnd) {
              // An arc's angles are known only up to whole turns, and the two
              // may have been written a turn apart -- one as atan2 gave it,
              // the other lifted so that it ends after it starts. Equal means
              // equal numbers, so the copy is put on its original's turn
              // first: the solver would otherwise be asked to wind it all the
              // way round, which a large arc does not survive.
              auto turns = [](double from, double to) { return 2 * M_PI * std::round((to - from) / (2 * M_PI)); };
              const double k0 = turns(*na->startAngle, *sa->startAngle), k1 = turns(*na->endAngle, *sa->endAngle);
              *na->startAngle += atStart ? k0 : k1;
              *na->endAngle   += atEnd ? k1 : k0;
            }
            if (atStart) im.sys.addConstraintEqual(na->startAngle, sa->startAngle, tag, c.driving);
            if (atEnd)   im.sys.addConstraintEqual(na->endAngle, sa->endAngle, tag, c.driving);
          }
        }
        break;
    }
  }

  // A projected entity is where the model puts it: its params are constants,
  // so what is constrained to it follows it rather than moving it.
  std::vector<char> locked(myParams.size(), 0);
  for (const auto& e : myEntities)
    if (!e.projected.empty())
      for (int p : e.params) if (p >= 0 && std::size_t(p) < locked.size()) locked[std::size_t(p)] = 1;
  GCS::VEC_pD unknowns;
  unknowns.reserve(myParams.size());
  for (std::size_t i = 0; i < myParams.size(); ++i) if (!locked[i]) unknowns.push_back(&myParams[i]);
  im.sys.declareUnknowns(unknowns);
  if (initialise) im.sys.initSolution();
  return true;
}

// Signed area per closed loop and per-line direction, sampled before a solve
// and compared after. Any sign change means the solution flipped the sketch
// inside out, which is rejected rather than shown.
std::vector<double> Sketch::orientationSignature() const {
  std::vector<double> sig;
  sig.reserve(myEntities.size());
  for (const auto& e : myEntities) {
    if (e.type == GeomType::Line) {
      sig.push_back(myParams[e.params[2]] - myParams[e.params[0]]);
      sig.push_back(myParams[e.params[3]] - myParams[e.params[1]]);
    } else if (e.type == GeomType::Arc) {
      sig.push_back(myParams[e.params[4]] - myParams[e.params[3]]);
    }
  }
  return sig;
}

bool Sketch::solveInternal(bool) {
  Impl& im = *myImpl;
  // DogLeg first, then the two fallbacks FreeCAD's sketcher uses. A single
  // DogLeg attempt gives up on sketches Levenberg-Marquardt solves without
  // trouble, and "the sketch does not solve" is then a lie about the sketch.
  static const GCS::Algorithm kOrder[] = {GCS::DogLeg, GCS::LevenbergMarquardt, GCS::BFGS};
  for (GCS::Algorithm alg : kOrder) {
    if (im.sys.solve(alg) == GCS::SolveStatus::Success) { im.sys.applySolution(); return true; }
    im.sys.undoSolution();
  }
  return false;
}

// Walk every pending driving value from where it was to where it now is, in
// warm-started steps. Each step is a small perturbation of an already-solved
// system, which is what keeps the solver on the branch the user is looking at
// and is why an 800x jump lands in one user-visible edit.
bool Sketch::solveWithContinuation() {
  if (myPending.empty()) return solveInternal(false);

  // Step count from the largest relative change among the pending edits.
  double worst = 1.0;
  for (const auto& p : myPending) {
    const Constraint* c = constraint(p.first);
    if (!c) continue;
    const double from = p.second, to = c->value;
    const double scale = std::max({std::fabs(from), std::fabs(to), 1e-9});
    worst = std::max(worst, std::fabs(to - from) / scale);
  }
  const int steps = std::clamp(int(std::ceil(worst * 4.0)), 1, 64);

  std::vector<std::pair<ConstraintId,double>> pending;
  pending.swap(myPending);

  std::vector<double> targets;
  targets.reserve(pending.size());
  for (const auto& p : pending) {
    const Constraint* c = constraint(p.first);
    targets.push_back(c ? c->value : p.second);
  }

  // Walk t from 0 to 1. A step that does not solve is halved and tried again
  // from the last pose that did, rather than given up on: a wide plate with
  // small rounded corners cannot be halved in one move, and can in three.
  bool ok = true;
  {
    std::vector<double> good(myParams.begin(), myParams.end());
    double t = 0.0, dt = 1.0 / steps;
    int halvings = 0;
    while (t < 1.0 - 1e-12) {
      const double tn = std::min(1.0, t + dt);
      for (std::size_t i = 0; i < pending.size(); ++i)
        for (auto& c : myConstraints)
          if (c.id == pending[i].first)
            c.value = pending[i].second + (targets[i] - pending[i].second) * tn;
      rebuildSolver();
      bool stepOk = solveInternal(false);
      if (stepOk) for (double v : myParams) if (!std::isfinite(v)) { stepOk = false; break; }
      if (stepOk) { t = tn; good.assign(myParams.begin(), myParams.end()); }
      else {
        std::copy(good.begin(), good.end(), myParams.begin());
        dt *= 0.5;
        if (++halvings > 10) { ok = false; break; }
      }
    }
  }

  // Land exactly on the target regardless of stepping arithmetic.
  for (std::size_t i = 0; i < pending.size(); ++i)
    for (auto& c : myConstraints)
      if (c.id == pending[i].first) c.value = targets[i];
  rebuildSolver();
  // The last solve is the answer. A step on the way that did not converge
  // does not make a sketch that sits exactly on its values a failed one.
  (void)ok;
  return solveInternal(false);
}

Diagnosis Sketch::solve() {
  // Expressions first: the solver must see the values the bindings imply,
  // not the values they had last time something referenced them.
  std::string exprErr = evaluateExpressions();

  rebuildSolver();
  Diagnosis d;
  const std::vector<double> before(myParams.begin(), myParams.end());
  // How long each line is going in. A line the solve shrinks to nothing is
  // not a solution: the solver cannot work with a line of no length at all
  // -- its direction, and every distance, angle and tangency on it, is
  // undefined -- so a sketch that accepted one could never be solved again,
  // whatever was typed afterwards.
  const double tiny = 1e-7;
  auto lengths = [&] {
    std::vector<std::pair<EntityId, double>> out;
    for (const auto& e : myEntities) {
      if (e.type != GeomType::Line) continue;
      double x1, y1, x2, y2;
      if (lineOf(e.id, x1, y1, x2, y2)) out.push_back({e.id, std::hypot(x2 - x1, y2 - y1)});
    }
    return out;
  };
  const auto was = lengths();
  // The same for a radius. A circle solved down to nothing -- or to less than
  // nothing -- is not a solution either, and the solver cannot step away from
  // one: a tangent circle that reached its line could never be dragged again.
  auto radii = [&] {
    std::vector<double> out;
    for (const auto& e : myEntities)
      if (e.type == GeomType::Circle || e.type == GeomType::Arc) out.push_back(myParams[e.params[2]]);
    return out;
  };
  const auto wasR = radii();
  // And which way each copy of an offset runs beside its original. A copy
  // that has turned round has been pushed through itself -- an offset taken
  // inward past where the shape closes up -- and that is an inside-out
  // shape, not a solution.
  auto runs = [&] {
    std::vector<int> out;
    for (const auto& c : myConstraints) {
      if (c.type != ConstraintType::Offset || !c.driving) continue;
      for (std::size_t i = 0; i + 1 < c.operands.size(); i += 2) {
        double x1, y1, x2, y2, a1, b1, a2, b2;
        if (!lineOf(c.operands[i], x1, y1, x2, y2) || !lineOf(c.operands[i + 1], a1, b1, a2, b2)) { out.push_back(0); continue; }
        out.push_back((x2 - x1) * (a2 - a1) + (y2 - y1) * (b2 - b1) >= 0 ? 1 : -1);
      }
    }
    return out;
  };
  const auto ranWas = runs();
  auto sound = [&] {
    for (double v : myParams) if (!std::isfinite(v)) return false;       // a degenerate constraint can "solve" to NaN
    const auto ranNow = runs();
    for (std::size_t i = 0; i < ranNow.size() && i < ranWas.size(); ++i)
      if (ranWas[i] && ranNow[i] && ranWas[i] != ranNow[i]) return false;  // a copy would turn inside out
    // An offset of nothing, or of less than nothing, is not an offset: the
    // copy would lie on its original, or cross to the other side of it --
    // and the side is the one thing an offset is never to change.
    for (const auto& c : myConstraints)
      if (c.driving && c.type == ConstraintType::Offset && !(c.value > tiny)) return false;
    const auto nowR = radii();
    for (std::size_t i = 0; i < nowR.size() && i < wasR.size(); ++i)
      if (wasR[i] > tiny && nowR[i] < tiny) return false;                // a circle would vanish or turn inside out
    const auto now = lengths();
    for (std::size_t i = 0; i < now.size() && i < was.size(); ++i)
      if (was[i].second > tiny && now[i].second < tiny) return false;    // a line would vanish
    return true;
  };
  bool ok = solveWithContinuation();
  // A reference (driven) dimension is only measured by the solve, so an
  // expression that reads one has the LAST solve's number. Work the
  // expressions out again and solve again until nothing bound to one moves
  // (a bounded number of times: a reference can feed back on itself).
  for (int pass = 0; ok && exprErr.empty() && pass < 8; ++pass) {
    std::vector<double> had;
    had.reserve(myConstraints.size());
    for (const auto& c : myConstraints) had.push_back(c.value);
    exprErr = evaluateExpressions();
    bool moved = false;
    for (std::size_t i = 0; i < myConstraints.size(); ++i) {
      const Constraint& c = myConstraints[i];
      if (c.driving && !c.expression.empty() &&
          std::fabs(c.value - had[i]) > 1e-10 * std::max(1.0, std::fabs(had[i]))) moved = true;
    }
    if (!moved) break;
    rebuildSolver();
    ok = solveWithContinuation();
  }
  if (!sound()) {
    std::copy(before.begin(), before.end(), myParams.begin());
    rebuildSolver();
    ok = false;
  }
  // A sketch that already holds a line of no length (drawn so, or saved by
  // an older version): its end is moved a hair off its start, the way its
  // own constraints say it runs, and the solve tried once more from there.
  if (!ok) {
    bool nudged = false;
    for (const auto& [id, len] : was) {
      if (len >= tiny) continue;
      double x1, y1, x2, y2;
      if (!lineOf(id, x1, y1, x2, y2)) continue;
      bool upright = false;
      for (const auto& c : myConstraints)
        if (c.type == ConstraintType::Vertical && std::find(c.operands.begin(), c.operands.end(), id) != c.operands.end()) upright = true;
      placeLine(id, x1, y1, x1 + (upright ? 0 : 1e-3), y1 + (upright ? 1e-3 : 0));
      nudged = true;
    }
    if (nudged) {
      rebuildSolver();
      ok = solveInternal(false);
      bool finite = true;
      for (double v : myParams) if (!std::isfinite(v)) finite = false;
      if (!ok || !finite) {
        std::copy(before.begin(), before.end(), myParams.begin());
        rebuildSolver();
        ok = false;
      }
    } else {
      // A solve that failed leaves the sketch as it found it, not at whichever
      // step of the way there the solver stopped on.
      std::copy(before.begin(), before.end(), myParams.begin());
      rebuildSolver();
    }
  }

  // planegcs' numbers are read first and then kept only as a CROSS-CHECK.
  // diagnose() taking an Algorithm is the defect -- the answer to "is this
  // sketch fully constrained?" should not depend on which line search ran --
  // so nothing downstream is allowed to depend on these.
  {
    // With an implied constraint in the sketch, diagnose() runs a trial solve
    // and then puts every parameter back to the pose the solver was last
    // initialised at -- the one from BEFORE this solve. Keep what was solved,
    // or one extra Parallel on a rectangle freezes it against every later
    // dimension, constraint and parameter while still reporting success.
    const std::vector<double> solved(myParams.begin(), myParams.end());
    myImpl->sys.diagnose();
    std::copy(solved.begin(), solved.end(), myParams.begin());
  }
  d.numericalDof = myImpl->sys.dofsNumber();

  GCS::VEC_I conf, red;
  myImpl->sys.getConflicting(conf);
  myImpl->sys.getRedundant(red);
  for (int t : conf) d.conflicting.push_back(ConstraintId(t));
  for (int t : red)  d.numericalRedundant.push_back(ConstraintId(t));

  // Layer S sets dof, the dependency groups and positionallyDegenerate, and
  // it is the authority on all three.
  fc::sketch::diagnose(*this, d);

  // Redundancy is now OUR verdict, not planegcs'. A sketch that is merely
  // sitting in a degenerate pose is not redundantly constrained, and saying
  // so is the whole point; planegcs' list stays visible in numericalRedundant
  // for anyone who wants to see the two disagree.
  if (!ok)                         d.status = SolveStatus::Failed;
  else if (!d.conflicting.empty()) d.status = SolveStatus::Conflicting;
  else if (!d.redundant.empty())   d.status = SolveStatus::Redundant;
  else                             d.status = SolveStatus::Ok;

  d.expressionError = exprErr;
  if (!exprErr.empty()) d.status = SolveStatus::Failed;
  // Spline ends tied to other curves take their direction and curvature
  // from where those curves have come to rest.
  followSplineEnds();
  myDiag = d;
  return d;
}

// -------------------------------------------------------- diagnosis probes

std::vector<double> Sketch::captureParams() const {
  return std::vector<double>(myParams.begin(), myParams.end());
}

void Sketch::restoreParams(const std::vector<double>& p) {
  if (p.size() != myParams.size()) return;
  std::copy(p.begin(), p.end(), myParams.begin());
  rebuildSolver();
}

bool Sketch::probe(const std::vector<ConstraintId>& active) {
  Impl& im = *myImpl;
  const std::vector<double> home = captureParams();

  im.active.clear();
  im.active.insert(active.begin(), active.end());
  im.filtered = true;
  rebuildSolver();
  bool ok = solveInternal(false);

  // A solve that converges PROVES the subset is satisfiable. A solve that
  // fails proves only that this starting point did not work, and the drawn
  // pose is often exactly the bad one: two lines already parallel, asked to
  // become perpendicular, have no first-order rotation available at all, so
  // the residual is stationary and the solver sits there. Retrying from
  // kicked starts is what keeps the oracle from calling a satisfiable set
  // unsatisfiable, which would make QuickXplain name the wrong constraints.
  // The oracle stays deliberately one-sided: "yes" is proof, "no" is not.
  for (std::uint32_t seed = 1; !ok && seed <= 3; ++seed) {
    std::copy(home.begin(), home.end(), myParams.begin());
    kick(seed);
    rebuildSolver();
    ok = solveInternal(false);
  }

  im.filtered = false;
  im.active.clear();

  // Every probe starts from the same geometry, which is what makes the oracle
  // a function of the constraint subset alone. A probe that left the geometry
  // where its own solve landed would make QuickXplain's answer depend on the
  // order it happened to ask its questions.
  restoreParams(home);
  return ok;
}

// Relative to the sketch's own extent, so the kick means the same thing at 1x
// and at 1000x. Arc angles are dimensionless and get a radian kick instead;
// scaling a radian by a length is meaningless.
void Sketch::kick(std::uint32_t seed) {
  double extent = 1.0;
  for (const auto& e : myEntities)
    for (std::size_t k = 0; k < e.params.size(); ++k) {
      if (e.type == GeomType::Arc && (k == 3 || k == 4)) continue;
      extent = std::max(extent, std::fabs(myParams[e.params[k]]));
    }

  std::mt19937 rng(seed);
  std::uniform_real_distribution<double> jitter(-0.3, 0.3);
  for (const auto& e : myEntities)
    for (std::size_t k = 0; k < e.params.size(); ++k) {
      const bool angle = e.type == GeomType::Arc && (k == 3 || k == 4);
      myParams[e.params[k]] += jitter(rng) * (angle ? 1.0 : extent);
    }
}

bool Sketch::reseat(std::uint32_t seed) {
  kick(seed);
  rebuildSolver();
  return solveInternal(false);
}

std::vector<ConstraintId> Sketch::minimalConflict(ConstraintId candidate) {
  if (!constraint(candidate)) return {};
  std::vector<ConstraintId> others;
  for (const auto& c : myConstraints)
    if (c.id != candidate && c.driving) others.push_back(c.id);

  const std::vector<ConstraintId> background { candidate };
  return quickXplain(background, others,
                     [&](const std::vector<ConstraintId>& set) { return probe(set); });
}

// ------------------------------------------------------------------- drag

// ------------------------------------------------------------------ drag
//
// This is FreeCAD's scheme (Sketcher/App/Sketch.cpp, initMove / movePoint),
// and the reasons it is shaped this way are all things that went wrong here
// before:
//
//  * The cursor pulls through TEMPORARY constraints. A negative tag routes a
//    constraint into planegcs' auxiliary subsystem, which is minimised subject
//    to the real constraints rather than required -- so the point goes as far
//    toward the cursor as the sketch allows and no further.
//  * Every frame is solved from one REFERENCE pose, the one initSolution()
//    captured, not from the previous frame. That is what makes a drag
//    repeatable: sweep out and back and the sketch returns to where it was.
//    The reference is retaken once the cursor is far from it.
//  * A frame that does not solve leaves the geometry at the last frame that
//    did, and the NEXT frame tries again. It does not snap back to where the
//    gesture started and it does not end the drag.

void Sketch::armDrag() {
  Impl& im = *myImpl;
  rebuildSolver(/*initialise=*/false);
  im.dragTargets.clear();
  if (im.dragRim) {
    auto ci = im.circles.find(im.dragRim);
    auto ai = im.arcs.find(im.dragRim);
    GCS::Point centre;
    if (ci != im.circles.end()) centre = ci->second.center;
    else if (ai != im.arcs.end()) centre = ai->second.center;
    // [0,1] the cursor, a point held ON the rim; [2,3] where the centre is
    // now, so the circle grows rather than slides when it is free to do both.
    im.dragTargets.push_back(im.dragInitX);
    im.dragTargets.push_back(im.dragInitY);
    im.dragTargets.push_back(*centre.x);
    im.dragTargets.push_back(*centre.y);
    GCS::Point cursor; cursor.x = &im.dragTargets[0]; cursor.y = &im.dragTargets[1];
    if (ci != im.circles.end())
      im.sys.addConstraintPointOnCircle(cursor, ci->second, GCS::DefaultTemporaryConstraint);
    else if (ai != im.arcs.end())
      im.sys.addConstraintPointOnArc(cursor, ai->second, GCS::DefaultTemporaryConstraint);
    im.sys.addConstraintCoordinateX(centre, &im.dragTargets[2], GCS::DefaultTemporaryConstraint);
    im.sys.addConstraintCoordinateY(centre, &im.dragTargets[3], GCS::DefaultTemporaryConstraint);
  } else {
    for (const auto& key : im.dragParts) {
      auto it = im.parts.find(key);
      if (it == im.parts.end()) { im.dragTargets.push_back(0); im.dragTargets.push_back(0); continue; }
      im.dragTargets.push_back(*it->second.x);
      im.dragTargets.push_back(*it->second.y);
    }
    for (std::size_t i = 0; i < im.dragParts.size(); ++i) {
      auto it = im.parts.find(im.dragParts[i]);
      if (it == im.parts.end()) continue;
      im.sys.addConstraintCoordinateX(it->second, &im.dragTargets[i * 2],
                                      GCS::DefaultTemporaryConstraint);
      im.sys.addConstraintCoordinateY(it->second, &im.dragTargets[i * 2 + 1],
                                      GCS::DefaultTemporaryConstraint);
    }
  }
  im.sys.initSolution();
}

namespace {
// The points that define an entity, i.e. the ones that must all move for the
// entity to translate rather than deform.
std::vector<int> definingParts(const Entity& e) {
  switch (e.type) {
    case GeomType::Point:
    case GeomType::Text:    return {0};
    case GeomType::Line:    return {0, 1};
    case GeomType::Circle:  return {2};
    case GeomType::Arc:     return {0, 1, 2};
    case GeomType::Ellipse: return {2, 3};
    case GeomType::BSpline: {
      std::vector<int> out;
      for (int i = 0; i < int(e.params.size() / 2); ++i) out.push_back(i);
      return out;
    }
  }
  return {};
}
}  // namespace

bool Sketch::beginDrag(EntityId id, int part) {
  if (!entity(id)) return false;
  Impl& im = *myImpl;
  rebuildSolver(false);
  auto it = im.parts.find({id, part});
  if (it == im.parts.end()) { rebuildSolver(); return false; }

  im.dragRim = 0;
  im.dragParts = {{id, part}};
  im.dragOffsets = {{0.0, 0.0}};
  im.dragInitX = *it->second.x;
  im.dragInitY = *it->second.y;
  im.dragFirstStep = 0;
  armDrag();
  im.dragGood.assign(myParams.begin(), myParams.end());
  snapshot();
  myDragging = true; myDragEntity = id; myDragPart = part;
  return true;
}

bool Sketch::beginDragWhole(EntityId id, double grabX, double grabY) {
  const Entity* e = entity(id);
  if (!e) return false;
  // A circle or an arc grabbed by its curve is being RESIZED: the cursor
  // stays on the rim. With the radius dimensioned the same pull moves the
  // centre instead, because that is the only thing left that can give.
  bool radiusHeld = false;
  for (const auto& c : myConstraints) {
    if (!c.driving) continue;
    const bool onIt = std::find(c.operands.begin(), c.operands.end(), id) != c.operands.end();
    if (onIt && (c.type == ConstraintType::Radius || c.type == ConstraintType::Diameter ||
                 c.type == ConstraintType::Equal || c.type == ConstraintType::Offset))
      radiusHeld = true;
  }
  if (e->type == GeomType::Circle && !radiusHeld) {
    Impl& im = *myImpl;
    im.dragRim = id;
    im.dragParts.clear();
    im.dragOffsets.clear();
    im.dragInitX = grabX;
    im.dragInitY = grabY;
    im.dragFirstStep = 0;
    armDrag();
    im.dragGood.assign(myParams.begin(), myParams.end());
    snapshot();
    myDragging = true; myDragEntity = id; myDragPart = -1;
    return true;
  }
  return beginDragMany({id}, grabX, grabY);
}

bool Sketch::beginDragMany(const std::vector<EntityId>& ids, double grabX, double grabY) {
  Impl& im = *myImpl;
  rebuildSolver(false);
  im.dragRim = 0;
  im.dragParts.clear();
  im.dragOffsets.clear();
  for (EntityId id : ids) {
    const Entity* e = entity(id);
    if (!e) continue;
    for (int p : definingParts(*e)) {
      auto it = im.parts.find({id, p});
      if (it == im.parts.end()) continue;
      im.dragParts.push_back({id, p});
      im.dragOffsets.emplace_back(*it->second.x - grabX, *it->second.y - grabY);
    }
  }
  if (im.dragParts.empty()) { rebuildSolver(); return false; }
  im.dragInitX = grabX;
  im.dragInitY = grabY;
  im.dragFirstStep = 0;
  armDrag();
  im.dragGood.assign(myParams.begin(), myParams.end());
  snapshot();
  myDragging = true;
  myDragEntity = ids.empty() ? 0 : ids.front();
  myDragPart = -1;
  return true;
}

bool Sketch::dragTo(double tx, double ty) {
  if (!myDragging) return false;
  Impl& im = *myImpl;

  // Retake the reference once the cursor has travelled well away from it.
  const double far = std::hypot(tx - im.dragInitX, ty - im.dragInitY);
  if (im.dragFirstStep <= 0) {
    if (far > 1e-9) im.dragFirstStep = far;
  } else if (far > 20.0 * im.dragFirstStep) {
    // Targets are rebuilt from the CURRENT pose, so the offsets a whole-entity
    // drag carries are still the ones measured at the grab.
    im.dragInitX = tx;
    im.dragInitY = ty;
    armDrag();
  }

  if (im.dragRim) {
    if (im.dragTargets.size() < 2) return false;
    im.dragTargets[0] = tx;
    im.dragTargets[1] = ty;
  } else {
    for (std::size_t i = 0; i < im.dragOffsets.size() && i * 2 + 1 < im.dragTargets.size(); ++i) {
      im.dragTargets[i * 2]     = tx + im.dragOffsets[i].first;
      im.dragTargets[i * 2 + 1] = ty + im.dragOffsets[i].second;
    }
  }

  // DogLeg only while dragging, as FreeCAD does: the fallbacks are slower and
  // a frame that fails is retried on the very next mouse move anyway.
  if (im.sys.solve(GCS::DogLeg) == GCS::SolveStatus::Success) {
    im.sys.applySolution();
    // A solve that leaves a NaN behind is not a solution.
    bool finite = true;
    for (double v : myParams) if (!std::isfinite(v)) { finite = false; break; }
    // Nor is one that takes a radius to nothing: the frame is not shown, and
    // the circle stops just short instead of collapsing for good.
    if (finite && im.dragGood.size() == myParams.size())
      for (const auto& e : myEntities)
        if ((e.type == GeomType::Circle || e.type == GeomType::Arc) &&
            im.dragGood[std::size_t(e.params[2])] > 1e-7 && myParams[e.params[2]] < 1e-7) { finite = false; break; }
    if (finite) {
      im.dragGood.assign(myParams.begin(), myParams.end());
      return true;
    }
  }
  // Hold the last pose that solved. The geometry stops; it does not jump.
  if (im.dragGood.size() == myParams.size())
    std::copy(im.dragGood.begin(), im.dragGood.end(), myParams.begin());
  return false;
}

void Sketch::endDrag() {
  myDragging = false;
  Impl& im = *myImpl;
  im.dragParts.clear();
  im.dragTargets.clear();
  im.dragOffsets.clear();
  im.dragRim = 0;
  im.dragGood.clear();
  // Drop the temporary constraints: they exist only for the gesture.
  rebuildSolver();
}

// ------------------------------------------------------------ transactions

Sketch::State Sketch::captureState() const {
  State st;
  st.params.assign(myParams.begin(), myParams.end());
  st.entities = myEntities;
  st.constraints = myConstraints;
  st.nextEntity = myNextEntity;
  st.nextConstraint = myNextConstraint;
  st.dimCounter = myDimCounter;
  st.hasVars = true;
  st.vars = myVars;
  st.angleVars = myAngleVars;
  return st;
}

void Sketch::restoreState(const State& st) {
  myParams.assign(st.params.begin(), st.params.end());
  myEntities = st.entities;
  myConstraints = st.constraints;
  myNextEntity = st.nextEntity;
  myNextConstraint = st.nextConstraint;
  myDimCounter = st.dimCounter;
  if (st.hasVars) { myVars = st.vars; myAngleVars = st.angleVars; }
  // The solver holds raw pointers into myParams, all of which have just been
  // replaced, and a half-finished drag refers to geometry that may no longer
  // exist. Both are dropped rather than left pointing at the old arrangement.
  mySaved.clear();
  myDragging = false;
  myPending.clear();
  rebuildSolver();
}

void Sketch::snapshot() { mySaved.assign(myParams.begin(), myParams.end()); }

void Sketch::restore() {
  if (mySaved.size() != myParams.size()) return;
  std::copy(mySaved.begin(), mySaved.end(), myParams.begin());
}

}  // namespace fc::sketch
