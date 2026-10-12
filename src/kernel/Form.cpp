#include "Form.hpp"
#include <gp_Lin.hxx>

#include <Approx_ParametrizationType.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakeSolid.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepBuilderAPI_Sewing.hxx>
#include <BRepLib.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <GeomAPI_PointsToBSplineSurface.hxx>
#include <Geom_BSplineSurface.hxx>
#include <TColgp_Array2OfPnt.hxx>
#include <TColStd_Array1OfInteger.hxx>
#include <TColStd_Array1OfReal.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Shell.hxx>
#include <TopoDS_Solid.hxx>

#include <algorithm>
#include <cmath>
#include <map>
#include <sstream>
#include <tuple>

namespace fc {

std::vector<std::pair<int, int>> Cage::boundary() const {
  std::map<std::pair<int, int>, int> count;
  for (const auto& face : f)
    for (std::size_t i = 0; i < face.size(); ++i) count[edge(face[i], face[(i + 1) % face.size()])]++;
  std::vector<std::pair<int, int>> out;
  for (const auto& [e, n] : count) if (n == 1) out.push_back(e);
  return out;
}

std::string cageToText(const Cage& c) {
  std::ostringstream o;
  o.precision(17);
  for (const auto& p : c.v) o << "v " << p.X() << ' ' << p.Y() << ' ' << p.Z() << '\n';
  for (const auto& face : c.f) { o << 'f'; for (int i : face) o << ' ' << i; o << '\n'; }
  for (const auto& e : c.creases) o << "c " << e.first << ' ' << e.second << '\n';
  for (int i : c.frozen) o << "z " << i << '\n';
  return o.str();
}

bool cageFromText(const std::string& text, Cage& out) {
  out = Cage();
  std::istringstream in(text);
  std::string line;
  while (std::getline(in, line)) {
    std::istringstream l(line);
    char tag = 0;
    l >> tag;
    if (tag == 'v') { double x, y, z; if (!(l >> x >> y >> z)) return false; out.v.emplace_back(x, y, z); }
    else if (tag == 'f') {
      std::vector<int> face;
      int i;
      while (l >> i) { if (i < 0) return false; face.push_back(i); }
      if (face.size() < 3) return false;
      out.f.push_back(face);
    } else if (tag == 'c') { int a, b; if (!(l >> a >> b)) return false; out.creases.insert(Cage::edge(a, b)); }
    else if (tag == 'z') { int i; if (!(l >> i)) return false; out.frozen.insert(i); }
  }
  for (const auto& face : out.f) for (int i : face) if (i >= int(out.v.size())) return false;
  return !out.v.empty() && !out.f.empty();
}

namespace {
// Where each cage vertex ends up on the smooth surface (after `level`
// subdivisions: old vertices keep their index).
std::vector<gp_Pnt> smoothPositions(const Cage& c, int level);
// Push a cage out until its smooth surface is the shape asked for: each
// vertex scaled about `centre` (along `axis` only when given) so the point
// it becomes lands at the target distance.
void fitOutward(Cage& c, const gp_Pnt& centre, double target, const gp_Dir* axis) {
  for (int round = 0; round < 4; ++round) {
    const auto sm = smoothPositions(c, 3);
    for (std::size_t i = 0; i < c.v.size(); ++i) {
      auto radial = [&](const gp_Pnt& p) {
        gp_Vec d(centre, p);
        if (axis) d -= gp_Vec(*axis) * d.Dot(gp_Vec(*axis));
        return d;
      };
      const double now = radial(sm[i]).Magnitude();
      if (now < 1e-9) continue;
      const gp_Vec d = radial(c.v[i]);
      c.v[i].Translate(d * (target / now - 1));
    }
  }
}
}  // namespace

// --- primitives --------------------------------------------------------------

Cage formBox(const gp_Pnt& at, double dx, double dy, double dz, int n) {
  // A cube of n x n quads a side, built as a grid on each face and welded.
  Cage c;
  n = std::max(1, n);
  std::map<std::tuple<long, long, long>, int> index;
  auto vert = [&](double x, double y, double z) {
    const auto key = std::make_tuple(std::lround(x * 1e6), std::lround(y * 1e6), std::lround(z * 1e6));
    auto it = index.find(key);
    if (it != index.end()) return it->second;
    c.v.emplace_back(at.X() + (x - 0.5) * dx, at.Y() + (y - 0.5) * dy, at.Z() + (z - 0.5) * dz);
    return index[key] = int(c.v.size()) - 1;
  };
  // Each face: an origin and two in-face directions, ordered so the normal
  // points out.
  struct F { double o[3], u[3], w[3]; };
  const F faces[6] = {{{0, 0, 0}, {0, 1, 0}, {1, 0, 0}}, {{0, 0, 1}, {1, 0, 0}, {0, 1, 0}},
                      {{0, 0, 0}, {1, 0, 0}, {0, 0, 1}}, {{0, 1, 0}, {0, 0, 1}, {1, 0, 0}},
                      {{0, 0, 0}, {0, 0, 1}, {0, 1, 0}}, {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}};
  for (const F& fc : faces)
    for (int i = 0; i < n; ++i)
      for (int j = 0; j < n; ++j) {
        auto P = [&](int a, int b) {
          double p[3];
          for (int k = 0; k < 3; ++k) p[k] = fc.o[k] + fc.u[k] * a / double(n) + fc.w[k] * b / double(n);
          return vert(p[0], p[1], p[2]);
        };
        c.f.push_back({P(i, j), P(i + 1, j), P(i + 1, j + 1), P(i, j + 1)});
      }
  return c;
}

Cage formPlane(const gp_Pnt& at, double dx, double dy, int n) {
  Cage c;
  n = std::max(1, n);
  for (int j = 0; j <= n; ++j)
    for (int i = 0; i <= n; ++i)
      c.v.emplace_back(at.X() + (i / double(n) - 0.5) * dx, at.Y() + (j / double(n) - 0.5) * dy, at.Z());
  for (int j = 0; j < n; ++j)
    for (int i = 0; i < n; ++i) {
      const int a = j * (n + 1) + i;
      c.f.push_back({a, a + 1, a + n + 2, a + n + 1});
    }
  return c;
}

Cage formCylinder(const gp_Pnt& at, double r, double h, int around, int up) {
  Cage c;
  around = std::max(3, around); up = std::max(1, up);
  for (int k = 0; k <= up; ++k)
    for (int i = 0; i < around; ++i) {
      const double a = 2 * M_PI * i / around;
      c.v.emplace_back(at.X() + r * std::cos(a), at.Y() + r * std::sin(a), at.Z() + h * k / up);
    }
  for (int k = 0; k < up; ++k)
    for (int i = 0; i < around; ++i) {
      const int a = k * around + i, b = k * around + (i + 1) % around;
      c.f.push_back({a, b, b + around, a + around});
    }
  // Caps: an n-gon each, so the ends round off into domes.
  std::vector<int> bottom, top;
  for (int i = around - 1; i >= 0; --i) bottom.push_back(i);
  for (int i = 0; i < around; ++i) top.push_back(up * around + i);
  c.f.push_back(bottom);
  c.f.push_back(top);
  // The side, not the domed ends, is the cylinder's radius.
  const gp_Dir z(0, 0, 1);
  Cage side = c;
  fitOutward(side, at, r, &z);
  for (int k = 1; k < up; ++k)
    for (int i = 0; i < around; ++i) c.v[std::size_t(k * around + i)] = side.v[std::size_t(k * around + i)];
  for (int k : {0, up})
    for (int i = 0; i < around; ++i) {
      gp_Pnt& p = c.v[std::size_t(k * around + i)];
      const gp_Pnt& q = side.v[std::size_t(around + i)];
      p.SetX(q.X()); p.SetY(q.Y());
    }
  // That is the cage's shape; its size is set on the cage as it now is. (The
  // fit above was made on a cage whose end rings then moved, and the smooth
  // cylinder came out at 8.55 for a radius of 10.) The whole cage is widened
  // about its axis until the smooth surface is the radius asked for at mid
  // height, where it is widest.
  for (int round = 0; round < 5; ++round) {
    const auto sm = smoothPositions(c, 3);
    double now = 0;
    const int mid = up / 2;
    for (int i = 0; i < around; ++i) {
      const gp_Pnt& p = sm[std::size_t(mid * around + i)];
      now += std::hypot(p.X() - at.X(), p.Y() - at.Y());
    }
    now /= around;
    if (now < 1e-9) break;
    const double grow = r / now;
    for (auto& p : c.v) {
      p.SetX(at.X() + (p.X() - at.X()) * grow);
      p.SetY(at.Y() + (p.Y() - at.Y()) * grow);
    }
  }
  return c;
}

Cage formQuadball(const gp_Pnt& at, double r) {
  // A cube of 2 x 2 a side, pushed out onto the sphere: no poles.
  Cage c = formBox(gp_Pnt(0, 0, 0), 2, 2, 2, 2);
  for (auto& p : c.v) {
    gp_Vec d(p.X(), p.Y(), p.Z());
    if (d.Magnitude() > 1e-12) d.Normalize();
    p = gp_Pnt(at.X() + d.X() * r, at.Y() + d.Y() * r, at.Z() + d.Z() * r);
  }
  fitOutward(c, at, r, nullptr);
  return c;
}

Cage formSphere(const gp_Pnt& at, double r, int around, int up) {
  Cage c;
  around = std::max(3, around); up = std::max(2, up);
  c.v.emplace_back(at.X(), at.Y(), at.Z() - r);   // south pole: 0
  for (int k = 1; k < up; ++k) {
    const double phi = -M_PI / 2 + M_PI * k / up;
    for (int i = 0; i < around; ++i) {
      const double a = 2 * M_PI * i / around;
      c.v.emplace_back(at.X() + r * std::cos(phi) * std::cos(a), at.Y() + r * std::cos(phi) * std::sin(a), at.Z() + r * std::sin(phi));
    }
  }
  c.v.emplace_back(at.X(), at.Y(), at.Z() + r);   // north pole
  const int north = int(c.v.size()) - 1;
  auto ring = [&](int k, int i) { return 1 + (k - 1) * around + (i % around); };
  for (int i = 0; i < around; ++i) c.f.push_back({0, ring(1, i + 1), ring(1, i)});
  for (int k = 1; k < up - 1; ++k)
    for (int i = 0; i < around; ++i) c.f.push_back({ring(k, i), ring(k, i + 1), ring(k + 1, i + 1), ring(k + 1, i)});
  for (int i = 0; i < around; ++i) c.f.push_back({ring(up - 1, i), ring(up - 1, i + 1), north});
  fitOutward(c, at, r, nullptr);
  return c;
}

Cage formTorus(const gp_Pnt& at, double ring, double tube, int around, int tubeAround) {
  Cage c;
  around = std::max(3, around); tubeAround = std::max(3, tubeAround);
  for (int i = 0; i < around; ++i) {
    const double a = 2 * M_PI * i / around;
    for (int j = 0; j < tubeAround; ++j) {
      const double b = 2 * M_PI * j / tubeAround;
      const double rr = ring + tube * std::cos(b);
      c.v.emplace_back(at.X() + rr * std::cos(a), at.Y() + rr * std::sin(a), at.Z() + tube * std::sin(b));
    }
  }
  auto id = [&](int i, int j) { return (i % around) * tubeAround + (j % tubeAround); };
  for (int i = 0; i < around; ++i)
    for (int j = 0; j < tubeAround; ++j) c.f.push_back({id(i, j), id(i + 1, j), id(i + 1, j + 1), id(i, j + 1)});
  // Smoothing pulls a cage inward: left as drawn, a torus asked for at 20 and
  // 5 came out at about 17.7 and 4.2. The cage is moved out until the smooth
  // surface passes through the torus it was drawn on, as the ball's is.
  interpolateCage(c);
  return c;
}

// --- edits -------------------------------------------------------------------

void moveVertices(Cage& c, const std::vector<int>& verts, const gp_Trsf& t) {
  for (int i : verts) if (i >= 0 && i < int(c.v.size()) && !c.frozen.count(i)) c.v[std::size_t(i)].Transform(t);
}

std::vector<int> verticesOf(const Cage& c, const std::vector<int>& verts, const std::vector<std::pair<int, int>>& edges,
                            const std::vector<int>& faces) {
  std::set<int> s(verts.begin(), verts.end());
  for (const auto& e : edges) { s.insert(e.first); s.insert(e.second); }
  for (int fi : faces) if (fi >= 0 && fi < int(c.f.size())) for (int i : c.f[std::size_t(fi)]) s.insert(i);
  return {s.begin(), s.end()};
}

namespace {
gp_Vec faceNormal(const Cage& c, const std::vector<int>& face) {
  gp_Vec n(0, 0, 0);
  for (std::size_t i = 0; i < face.size(); ++i) {
    const gp_Pnt& a = c.v[std::size_t(face[i])];
    const gp_Pnt& b = c.v[std::size_t(face[(i + 1) % face.size()])];
    n += gp_Vec((a.Y() - b.Y()) * (a.Z() + b.Z()), (a.Z() - b.Z()) * (a.X() + b.X()), (a.X() - b.X()) * (a.Y() + b.Y()));
  }
  return n;
}
}  // namespace

bool extrudeFaces(Cage& c, const std::vector<int>& faces, double distance) {
  if (faces.empty()) return false;
  std::set<int> chosen(faces.begin(), faces.end());
  // The region's border: edges of chosen faces used by only one chosen face.
  std::map<std::pair<int, int>, int> uses;
  for (int fi : chosen) {
    const auto& f = c.f[std::size_t(fi)];
    for (std::size_t i = 0; i < f.size(); ++i) uses[Cage::edge(f[i], f[(i + 1) % f.size()])]++;
  }
  // Each vertex of the region moves out along the average normal of the
  // chosen faces around it: a new copy, the old one stays as the base.
  std::map<int, gp_Vec> push;
  for (int fi : chosen) {
    gp_Vec n = faceNormal(c, c.f[std::size_t(fi)]);
    if (n.Magnitude() < 1e-12) continue;
    n.Normalize();
    for (int i : c.f[std::size_t(fi)]) push[i] += n;
  }
  std::map<int, int> copy;
  for (auto& [i, n] : push) {
    if (n.Magnitude() > 1e-12) n.Normalize();
    c.v.push_back(c.v[std::size_t(i)].Translated(n * distance));
    copy[i] = int(c.v.size()) - 1;
  }
  std::vector<std::vector<int>> sides;
  for (int fi : chosen) {
    auto& f = c.f[std::size_t(fi)];
    const auto old = f;
    for (int& i : f) i = copy[i];
    for (std::size_t k = 0; k < old.size(); ++k) {
      const int a = old[k], b = old[(k + 1) % old.size()];
      if (uses[Cage::edge(a, b)] == 1) sides.push_back({a, b, copy[b], copy[a]});
    }
  }
  for (auto& s : sides) c.f.push_back(s);
  return true;
}

bool insertEdgeLoop(Cage& c, int a, int b, double t) {
  // Walk the ring of quads across edge (a, b) in both directions, splitting
  // each quad between the edge it was entered by and the opposite one.
  auto facesOf = [&](int x, int y) {
    std::vector<int> out;
    for (std::size_t fi = 0; fi < c.f.size(); ++fi) {
      const auto& f = c.f[fi];
      for (std::size_t i = 0; i < f.size(); ++i)
        if (Cage::edge(f[i], f[(i + 1) % f.size()]) == Cage::edge(x, y)) { out.push_back(int(fi)); break; }
    }
    return out;
  };
  std::map<std::pair<int, int>, int> split;     // edge -> new vertex
  auto mid = [&](int x, int y) {
    const auto e = Cage::edge(x, y);
    auto it = split.find(e);
    if (it != split.end()) return it->second;
    const gp_Pnt& p = c.v[std::size_t(x)];
    const gp_Pnt& q = c.v[std::size_t(y)];
    const double tt = x < y ? t : 1 - t;
    c.v.emplace_back(p.X() + (q.X() - p.X()) * tt, p.Y() + (q.Y() - p.Y()) * tt, p.Z() + (q.Z() - p.Z()) * tt);
    return split[e] = int(c.v.size()) - 1;
  };
  std::set<int> done;
  std::vector<std::pair<int, std::pair<int, int>>> work;   // face, entry edge
  for (int fi : facesOf(a, b)) work.push_back({fi, {a, b}});
  std::vector<std::vector<int>> added;
  std::vector<int> removed;
  while (!work.empty()) {
    auto [fi, e] = work.back();
    work.pop_back();
    if (done.count(fi)) continue;
    const auto& f = c.f[std::size_t(fi)];
    if (f.size() != 4) continue;        // the loop stops at a non-quad
    done.insert(fi);
    int k = 0;
    for (; k < 4; ++k) if (Cage::edge(f[std::size_t(k)], f[std::size_t((k + 1) % 4)]) == Cage::edge(e.first, e.second)) break;
    if (k == 4) continue;
    const int p0 = f[std::size_t(k)], p1 = f[std::size_t((k + 1) % 4)], p2 = f[std::size_t((k + 2) % 4)], p3 = f[std::size_t((k + 3) % 4)];
    const int m01 = mid(p0, p1), m23 = mid(p2, p3);
    added.push_back({p0, m01, m23, p3});
    added.push_back({m01, p1, p2, m23});
    removed.push_back(fi);
    for (int g : facesOf(p2, p3)) if (!done.count(g)) work.push_back({g, {p2, p3}});
  }
  if (removed.empty()) return false;
  // Crease edges that were split stay creased in both halves.
  for (const auto& [e, m] : split)
    if (c.creases.count(e)) { c.creases.erase(e); c.creases.insert(Cage::edge(e.first, m)); c.creases.insert(Cage::edge(m, e.second)); }
  std::sort(removed.rbegin(), removed.rend());
  for (int fi : removed) c.f.erase(c.f.begin() + fi);
  for (auto& f : added) c.f.push_back(f);
  // Faces outside the ring that shared a split edge get the new vertex too.
  for (auto& f : c.f)
    for (std::size_t i = 0; i < f.size(); ++i) {
      const auto e = Cage::edge(f[i], f[(i + 1) % f.size()]);
      auto it = split.find(e);
      if (it != split.end()) { f.insert(f.begin() + std::ptrdiff_t(i) + 1, it->second); ++i; }
    }
  return true;
}

bool subdivideFaces(Cage& c, const std::vector<int>& faces) {
  if (faces.empty()) return false;
  std::map<std::pair<int, int>, int> mids;
  auto mid = [&](int x, int y) {
    const auto e = Cage::edge(x, y);
    auto it = mids.find(e);
    if (it != mids.end()) return it->second;
    const gp_Pnt& p = c.v[std::size_t(x)];
    const gp_Pnt& q = c.v[std::size_t(y)];
    c.v.emplace_back((p.XYZ() + q.XYZ()) / 2);
    return mids[e] = int(c.v.size()) - 1;
  };
  std::set<int> chosen(faces.begin(), faces.end());
  std::vector<std::vector<int>> keep, add;
  for (std::size_t fi = 0; fi < c.f.size(); ++fi) {
    if (!chosen.count(int(fi))) continue;
    const auto& f = c.f[fi];
    gp_XYZ ctr(0, 0, 0);
    for (int i : f) ctr += c.v[std::size_t(i)].XYZ();
    c.v.emplace_back(ctr / double(f.size()));
    const int center = int(c.v.size()) - 1;
    for (std::size_t i = 0; i < f.size(); ++i) {
      const int prev = f[(i + f.size() - 1) % f.size()], cur = f[i], next = f[(i + 1) % f.size()];
      add.push_back({cur, mid(cur, next), center, mid(prev, cur)});
    }
  }
  for (std::size_t fi = 0; fi < c.f.size(); ++fi) if (!chosen.count(int(fi))) keep.push_back(c.f[fi]);
  // Neighbours of subdivided faces take the edge midpoints so the cage
  // stays watertight.
  for (auto& f : keep)
    for (std::size_t i = 0; i < f.size(); ++i) {
      auto it = mids.find(Cage::edge(f[i], f[(i + 1) % f.size()]));
      if (it != mids.end()) { f.insert(f.begin() + std::ptrdiff_t(i) + 1, it->second); ++i; }
    }
  c.f = keep;
  for (auto& f : add) c.f.push_back(f);
  return true;
}

bool bridgeFaces(Cage& c, int f1, int f2) {
  if (f1 == f2 || f1 < 0 || f2 < 0 || f1 >= int(c.f.size()) || f2 >= int(c.f.size())) return false;
  const auto A = c.f[std::size_t(f1)];
  auto B = c.f[std::size_t(f2)];
  if (A.size() != B.size()) return false;
  // Facing each other, B runs the other way; line its start up with A's
  // nearest vertex.
  std::reverse(B.begin(), B.end());
  std::size_t shift = 0;
  double best = 1e300;
  for (std::size_t s = 0; s < B.size(); ++s) {
    double d = 0;
    for (std::size_t i = 0; i < A.size(); ++i) d += c.v[std::size_t(A[i])].Distance(c.v[std::size_t(B[(i + s) % B.size()])]);
    if (d < best) { best = d; shift = s; }
  }
  std::vector<std::vector<int>> sides;
  for (std::size_t i = 0; i < A.size(); ++i) {
    const int a0 = A[i], a1 = A[(i + 1) % A.size()];
    const int b0 = B[(i + shift) % B.size()], b1 = B[(i + 1 + shift) % B.size()];
    // Each side runs along A's edge the way A did (the face beside it runs
    // the other way), and along B's the way B did: outward, like every other
    // face of the cage. Wound the other way round, the bridge was inside out
    // and extruding one of its sides went into the form.
    sides.push_back({a0, a1, b1, b0});
  }
  c.f.erase(c.f.begin() + std::max(f1, f2));
  c.f.erase(c.f.begin() + std::min(f1, f2));
  for (auto& s : sides) c.f.push_back(s);
  return true;
}

bool fillHole(Cage& c, int a, int b) {
  // The boundary loop through edge (a, b), followed the way the boundary
  // runs (opposite to the face that owns it).
  std::map<int, int> nextOf;
  for (const auto& face : c.f)
    for (std::size_t i = 0; i < face.size(); ++i) {
      const int x = face[i], y = face[(i + 1) % face.size()];
      bool shared = false;
      for (const auto& g : c.f) {
        if (&g == &face) continue;
        for (std::size_t j = 0; j < g.size(); ++j) if (g[j] == y && g[(j + 1) % g.size()] == x) shared = true;
      }
      if (!shared) nextOf[y] = x;    // boundary runs y -> x for the hole face
    }
  int start = nextOf.count(a) ? a : b;
  if (!nextOf.count(start)) return false;
  std::vector<int> loop{start};
  int cur = nextOf[start];
  while (cur != start && loop.size() <= c.v.size()) {
    loop.push_back(cur);
    if (!nextOf.count(cur)) return false;
    cur = nextOf[cur];
  }
  if (cur != start || loop.size() < 3) return false;
  c.f.push_back(loop);
  return true;
}

void setCreases(Cage& c, const std::vector<std::pair<int, int>>& edges, bool on) {
  for (const auto& e : edges) {
    if (on) c.creases.insert(Cage::edge(e.first, e.second));
    else c.creases.erase(Cage::edge(e.first, e.second));
  }
}

bool deleteFaces(Cage& c, const std::vector<int>& faces) {
  std::vector<int> s(faces);
  std::sort(s.rbegin(), s.rend());
  s.erase(std::unique(s.begin(), s.end()), s.end());
  for (int fi : s) if (fi >= 0 && fi < int(c.f.size())) c.f.erase(c.f.begin() + fi);
  return !c.f.empty();
}

bool flatten(Cage& c, const std::vector<int>& verts) {
  if (verts.size() < 3) return false;
  gp_XYZ ctr(0, 0, 0);
  for (int i : verts) ctr += c.v[std::size_t(i)].XYZ();
  ctr /= double(verts.size());
  // The normal of best fit: the smallest-variance direction, by Newell's
  // method over the points in order around their centre.
  gp_Vec n(0, 0, 0);
  for (std::size_t k = 0; k < verts.size(); ++k) {
    const gp_XYZ a = c.v[std::size_t(verts[k])].XYZ() - ctr, b = c.v[std::size_t(verts[(k + 1) % verts.size()])].XYZ() - ctr;
    n += gp_Vec(a.Crossed(b));
  }
  if (n.Magnitude() < 1e-12) n = gp_Vec(0, 0, 1);
  n.Normalize();
  for (int i : verts) {
    if (c.frozen.count(i)) continue;
    gp_Pnt& p = c.v[std::size_t(i)];
    const double d = gp_Vec(gp_Pnt(ctr), p).Dot(n);
    p.Translate(n * -d);
  }
  return true;
}

bool weld(Cage& c, int keep, int drop) {
  if (keep == drop || keep < 0 || drop < 0 || keep >= int(c.v.size()) || drop >= int(c.v.size())) return false;
  for (auto& f : c.f) {
    for (int& i : f) if (i == drop) i = keep;
    f.erase(std::unique(f.begin(), f.end()), f.end());
    if (f.size() > 1 && f.front() == f.back()) f.pop_back();
  }
  c.f.erase(std::remove_if(c.f.begin(), c.f.end(), [](const auto& f) { return f.size() < 3; }), c.f.end());
  std::set<std::pair<int, int>> cr;
  for (auto e : c.creases) {
    if (e.first == drop) e.first = keep;
    if (e.second == drop) e.second = keep;
    if (e.first != e.second) cr.insert(Cage::edge(e.first, e.second));
  }
  c.creases = cr;
  return true;
}

bool mirrorCage(Cage& c, const gp_Pln& plane) {
  gp_Trsf m;
  m.SetMirror(gp_Ax2(plane.Location(), plane.Axis().Direction()));
  const int n = int(c.v.size());
  auto twin = std::vector<int>(std::size_t(n));
  const double tol = 1e-6;
  for (int i = 0; i < n; ++i) {
    if (plane.Distance(c.v[std::size_t(i)]) < tol) { twin[std::size_t(i)] = i; continue; }   // on the plane: shared
    c.v.push_back(c.v[std::size_t(i)].Transformed(m));
    twin[std::size_t(i)] = int(c.v.size()) - 1;
  }
  const std::size_t nf = c.f.size();
  for (std::size_t fi = 0; fi < nf; ++fi) {
    std::vector<int> g;
    for (auto it = c.f[fi].rbegin(); it != c.f[fi].rend(); ++it) g.push_back(twin[std::size_t(*it)]);
    c.f.push_back(g);
  }
  const auto cr = c.creases;
  for (const auto& e : cr) c.creases.insert(Cage::edge(twin[std::size_t(e.first)], twin[std::size_t(e.second)]));
  return true;
}

bool circularCage(Cage& c, const gp_Ax1& axis, int count) {
  if (count < 2 || c.v.empty()) return false;
  const Cage one = c;
  const double tol = 1e-6;
  for (int k = 1; k < count; ++k) {
    gp_Trsf r;
    r.SetRotation(axis, 2 * M_PI * k / count);
    std::vector<int> map(one.v.size());
    for (std::size_t i = 0; i < one.v.size(); ++i) {
      const gp_Pnt p = one.v[i].Transformed(r);
      int found = -1;
      for (std::size_t j = 0; j < c.v.size() && found < 0; ++j) if (c.v[j].Distance(p) < tol) found = int(j);
      if (found < 0) { c.v.push_back(p); found = int(c.v.size()) - 1; }
      map[i] = found;
    }
    for (const auto& f : one.f) {
      std::vector<int> g;
      for (int i : f) g.push_back(map[std::size_t(i)]);
      c.f.push_back(g);
    }
    for (const auto& e : one.creases) c.creases.insert(Cage::edge(map[std::size_t(e.first)], map[std::size_t(e.second)]));
  }
  return true;
}

bool insertPoint(Cage& c, int a, int b, double t) {
  if (a == b || a < 0 || b < 0 || a >= int(c.v.size()) || b >= int(c.v.size())) return false;
  const gp_Pnt& p = c.v[std::size_t(a)];
  const gp_Pnt& q = c.v[std::size_t(b)];
  bool any = false;
  int m = -1;
  for (auto& f : c.f)
    for (std::size_t i = 0; i < f.size(); ++i) {
      const int x = f[i], y = f[(i + 1) % f.size()];
      if (Cage::edge(x, y) != Cage::edge(a, b)) continue;
      if (m < 0) {
        c.v.emplace_back(p.X() + (q.X() - p.X()) * t, p.Y() + (q.Y() - p.Y()) * t, p.Z() + (q.Z() - p.Z()) * t);
        m = int(c.v.size()) - 1;
      }
      f.insert(f.begin() + std::ptrdiff_t(i) + 1, m);
      any = true;
      break;
    }
  if (any && c.creases.count(Cage::edge(a, b))) {
    c.creases.erase(Cage::edge(a, b));
    c.creases.insert(Cage::edge(a, m));
    c.creases.insert(Cage::edge(m, b));
  }
  return any;
}

bool bevelEdges(Cage& c, const std::vector<std::pair<int, int>>& edges, double t) {
  if (edges.empty() || !(t > 0 && t < 0.5)) return false;
  bool any = false;
  for (const auto& e : edges) {
    const int a = e.first, b = e.second;
    const int before = int(c.v.size());
    // The quads either side: a loop across each, close to this edge.
    std::vector<std::pair<int, int>> across;
    for (const auto& f : c.f) {
      if (f.size() != 4) continue;
      for (int k = 0; k < 4; ++k) {
        const int p0 = f[std::size_t(k)], p1 = f[std::size_t((k + 1) % 4)];
        if (Cage::edge(p0, p1) != Cage::edge(a, b)) continue;
        across.push_back({p1, f[std::size_t((k + 2) % 4)]});     // runs away from the edge at p1
      }
    }
    for (const auto& [from, to] : across)
      if (insertEdgeLoop(c, from, to, from < to ? t : 1 - t)) any = true;
    // Lay each of the edge's ends between the two new vertices beside it.
    for (int v : {a, b}) {
      if (c.frozen.count(v)) continue;
      std::set<int> fresh;
      for (const auto& f : c.f)
        for (std::size_t i = 0; i < f.size(); ++i) {
          if (f[i] != v) continue;
          for (int nb : {f[(i + 1) % f.size()], f[(i + f.size() - 1) % f.size()]})
            if (nb >= before) fresh.insert(nb);
        }
      if (fresh.size() != 2) continue;
      const gp_Pnt& p = c.v[std::size_t(*fresh.begin())];
      const gp_Pnt& q = c.v[std::size_t(*fresh.rbegin())];
      c.v[std::size_t(v)] = gp_Pnt((p.XYZ() + q.XYZ()) / 2);
    }
  }
  return any;
}

bool straighten(Cage& c, const std::vector<int>& verts) {
  if (verts.size() < 3) return false;
  int ia = verts[0], ib = verts[1];
  double best = -1;
  for (int i : verts)
    for (int j : verts)
      if (const double d = c.v[std::size_t(i)].SquareDistance(c.v[std::size_t(j)]); d > best) { best = d; ia = i; ib = j; }
  if (best < 1e-18) return false;
  const gp_Lin line(c.v[std::size_t(ia)], gp_Dir(gp_Vec(c.v[std::size_t(ia)], c.v[std::size_t(ib)])));
  for (int i : verts) {
    if (i == ia || i == ib || c.frozen.count(i)) continue;
    const gp_Pnt& p = c.v[std::size_t(i)];
    const double s = gp_Vec(line.Location(), p).Dot(gp_Vec(line.Direction()));
    c.v[std::size_t(i)] = line.Location().Translated(gp_Vec(line.Direction()) * s);
  }
  return true;
}

void setFrozen(Cage& c, const std::vector<int>& verts, bool on) {
  for (int i : verts) { if (on) c.frozen.insert(i); else c.frozen.erase(i); }
}

bool slideEdges(Cage& c, const std::vector<std::pair<int, int>>& edges, double s) {
  if (edges.empty() || std::fabs(s) < 1e-12 || std::fabs(s) >= 1) return false;
  // Order the edges into a chain, so "this side" means the same side all along.
  std::vector<std::pair<int, int>> left(edges.begin(), edges.end());
  std::vector<std::pair<int, int>> chain{left.front()};
  left.erase(left.begin());
  for (bool grew = true; grew && !left.empty();) {
    grew = false;
    for (std::size_t i = 0; i < left.size(); ++i) {
      auto e = left[i];
      if (e.first == chain.back().second) { chain.push_back(e); }
      else if (e.second == chain.back().second) { chain.push_back({e.second, e.first}); }
      else if (e.second == chain.front().first) { chain.insert(chain.begin(), e); }
      else if (e.first == chain.front().first) { chain.insert(chain.begin(), {e.second, e.first}); }
      else continue;
      left.erase(left.begin() + std::ptrdiff_t(i));
      grew = true;
      break;
    }
  }
  if (!left.empty()) return false;
  // For each edge u->w, the face that runs u->w is on the + side: its vertex
  // before u and after w are the rails there; the other face's are the - side.
  std::map<int, std::vector<int>> plus, minus;
  for (const auto& [u, w] : chain)
    for (const auto& f : c.f) {
      const std::size_t n = f.size();
      for (std::size_t i = 0; i < n; ++i) {
        const int a = f[i], b = f[(i + 1) % n];
        if (a == u && b == w) { plus[u].push_back(f[(i + n - 1) % n]); plus[w].push_back(f[(i + 2) % n]); }
        else if (a == w && b == u) { minus[w].push_back(f[(i + n - 1) % n]); minus[u].push_back(f[(i + 2) % n]); }
      }
    }
  const std::vector<gp_Pnt> was = c.v;
  bool moved = false;
  for (const auto& [v, rails] : s > 0 ? plus : minus) {
    if (c.frozen.count(v) || rails.empty()) continue;
    gp_XYZ to(0, 0, 0);
    for (int r : rails) to += was[std::size_t(r)].XYZ();
    to /= double(rails.size());
    c.v[std::size_t(v)] = gp_Pnt(was[std::size_t(v)].XYZ() + (to - was[std::size_t(v)].XYZ()) * std::fabs(s));
    moved = true;
  }
  return moved;
}

bool unweldEdges(Cage& c, const std::vector<std::pair<int, int>>& edges) {
  if (edges.empty()) return false;
  std::set<std::pair<int, int>> cut;
  std::set<int> cutVerts;
  for (const auto& e : edges) { cut.insert(Cage::edge(e.first, e.second)); cutVerts.insert(e.first); cutVerts.insert(e.second); }
  // Faces next to each other across edges that are not cut, from one face
  // on the cut: that is side A. The cut must separate it from the rest of
  // the faces along it.
  std::map<std::pair<int, int>, std::vector<int>> ef;
  for (std::size_t fi = 0; fi < c.f.size(); ++fi)
    for (std::size_t i = 0; i < c.f[fi].size(); ++i) ef[Cage::edge(c.f[fi][i], c.f[fi][(i + 1) % c.f[fi].size()])].push_back(int(fi));
  const auto first = ef.find(*cut.begin());
  if (first == ef.end() || first->second.size() != 2) return false;
  std::vector<char> sideA(c.f.size(), 0);
  std::vector<int> todo{first->second[0]};
  sideA[std::size_t(first->second[0])] = 1;
  while (!todo.empty()) {
    const int fi = todo.back();
    todo.pop_back();
    const auto& f = c.f[std::size_t(fi)];
    for (std::size_t i = 0; i < f.size(); ++i) {
      const auto e = Cage::edge(f[i], f[(i + 1) % f.size()]);
      if (cut.count(e)) continue;
      for (int g : ef[e]) if (!sideA[std::size_t(g)]) { sideA[std::size_t(g)] = 1; todo.push_back(g); }
    }
  }
  if (sideA[std::size_t(first->second[1])]) return false;     // the cut does not divide the cage
  // Side A keeps the vertices; the faces of side B on the cut get copies.
  std::map<int, int> copy;
  for (int v : cutVerts) { c.v.push_back(c.v[std::size_t(v)]); copy[v] = int(c.v.size()) - 1; }
  for (std::size_t fi = 0; fi < c.f.size(); ++fi) {
    if (sideA[fi]) continue;
    for (int& i : c.f[fi]) if (copy.count(i)) i = copy[i];
  }
  return true;
}

bool interpolateCage(Cage& c, int iterations) {
  if (c.v.empty()) return false;
  const std::vector<gp_Pnt> target = c.v;
  for (int it = 0; it < iterations; ++it) {
    const std::vector<gp_Pnt> limit = smoothPositions(c, 5);
    double worst = 0;
    for (std::size_t i = 0; i < c.v.size(); ++i) {
      if (c.frozen.count(int(i))) continue;
      const gp_Vec d(limit[i], target[i]);
      worst = std::max(worst, d.Magnitude());
      c.v[i].Translate(d);
    }
    if (worst < 1e-6) break;
  }
  return true;
}

namespace {

// The sewn patches as a body, and which face of it each patch became. A
// closed cage must come out watertight: a solid for EVERY shell (a cage in
// two pieces is two bodies), every shell closed, the whole thing valid --
// or nothing, so that what cannot be closed is refused rather than handed on
// as a leaky "solid" (the first shell used to be wrapped up unchecked and
// the rest dropped).
TopoDS_Shape sewnBody(BRepBuilderAPI_Sewing& sew, bool closed, const std::vector<std::pair<TopoDS_Shape, int>>& made,
                      std::vector<std::pair<TopoDS_Shape, int>>* patches) {
  sew.Perform();
  const TopoDS_Shape out = sew.SewedShape();
  if (out.IsNull()) return out;
  if (patches)
    for (const auto& [face, id] : made) patches->push_back({sew.IsModified(face) ? sew.Modified(face) : face, id});
  if (!closed) return out;
  if (TopExp_Explorer(out, TopAbs_FACE, TopAbs_SHELL).More()) return TopoDS_Shape();     // a patch joined to nothing
  BRep_Builder bb;
  TopoDS_Compound all;
  bb.MakeCompound(all);
  TopoDS_Shape one;
  int n = 0;
  for (TopExp_Explorer s(out, TopAbs_SHELL); s.More(); s.Next(), ++n) {
    const TopoDS_Shell sh = TopoDS::Shell(s.Current());
    if (!BRep_Tool::IsClosed(sh)) return TopoDS_Shape();
    BRepBuilderAPI_MakeSolid ms(sh);
    if (!ms.IsDone()) return TopoDS_Shape();
    TopoDS_Solid so = ms.Solid();
    BRepLib::OrientClosedSolid(so);
    bb.Add(all, so);
    one = so;
  }
  if (n == 0) return TopoDS_Shape();
  const TopoDS_Shape body = n == 1 ? one : TopoDS_Shape(all);
  return BRepCheck_Analyzer(body).IsValid() ? body : TopoDS_Shape();
}

}  // namespace

TopoDS_Shape cageBoxShape(const Cage& cage, std::vector<std::pair<TopoDS_Shape, int>>* patches) {
  if (cage.v.empty() || cage.f.empty()) return TopoDS_Shape();
  try {
    BRepBuilderAPI_Sewing sew(1e-4);
    std::vector<std::pair<TopoDS_Shape, int>> made;
    int fi = -1;
    for (const auto& f : cage.f) {
      ++fi;
      gp_XYZ ctr(0, 0, 0);
      for (int i : f) ctr += cage.v[std::size_t(i)].XYZ();
      ctr /= double(f.size());
      const std::size_t n = f.size();
      for (std::size_t i = 0; i < n; ++i) {
        const gp_XYZ cur = cage.v[std::size_t(f[i])].XYZ();
        const gp_XYZ next = (cur + cage.v[std::size_t(f[(i + 1) % n])].XYZ()) / 2;
        const gp_XYZ prev = (cur + cage.v[std::size_t(f[(i + n - 1) % n])].XYZ()) / 2;
        // A bilinear quad: corner, next edge's middle, centre, previous edge's middle.
        TColgp_Array2OfPnt pts(1, 2, 1, 2);
        pts.SetValue(1, 1, gp_Pnt(cur));
        pts.SetValue(2, 1, gp_Pnt(next));
        pts.SetValue(2, 2, gp_Pnt(ctr));
        pts.SetValue(1, 2, gp_Pnt(prev));
        GeomAPI_PointsToBSplineSurface fit;
        fit.Interpolate(pts, Approx_IsoParametric);
        if (!fit.IsDone()) return TopoDS_Shape();
        BRepBuilderAPI_MakeFace mf(fit.Surface(), 1e-7);
        if (!mf.IsDone()) return TopoDS_Shape();
        sew.Add(mf.Face());
        made.push_back({mf.Face(), fi * 64 + int(i)});
      }
    }
    return sewnBody(sew, cage.closed(), made, patches);
  } catch (const Standard_Failure&) { return TopoDS_Shape(); }
}

// --- subdivision -------------------------------------------------------------

namespace {

struct SubFace {
  std::vector<int> v;      // 4 corners after the first step
  int patch = -1;
  double u[4] = {0, 1, 1, 0}, w[4] = {0, 0, 1, 1};
};

struct Mesh {
  std::vector<gp_Pnt> v;
  std::vector<SubFace> f;
  std::set<std::pair<int, int>> creases;
};

Mesh catmullClark(const Mesh& in, bool first) {
  Mesh out;
  const int nv = int(in.v.size());
  std::map<std::pair<int, int>, std::vector<int>> edgeFaces;
  for (std::size_t fi = 0; fi < in.f.size(); ++fi) {
    const auto& f = in.f[fi].v;
    for (std::size_t i = 0; i < f.size(); ++i) edgeFaces[Cage::edge(f[i], f[(i + 1) % f.size()])].push_back(int(fi));
  }
  auto sharp = [&](const std::pair<int, int>& e) {
    auto it = edgeFaces.find(e);
    return in.creases.count(e) || it == edgeFaces.end() || it->second.size() != 2;
  };
  // Face points.
  std::vector<gp_XYZ> fp(in.f.size());
  for (std::size_t fi = 0; fi < in.f.size(); ++fi) {
    gp_XYZ s(0, 0, 0);
    for (int i : in.f[fi].v) s += in.v[std::size_t(i)].XYZ();
    fp[fi] = s / double(in.f[fi].v.size());
  }
  // New vertices: old (moved), then face points, then edge points.
  out.v.resize(std::size_t(nv));
  auto vFaces = std::vector<std::vector<int>>(std::size_t(nv));
  auto vEdges = std::vector<std::vector<std::pair<int, int>>>(std::size_t(nv));
  for (std::size_t fi = 0; fi < in.f.size(); ++fi) for (int i : in.f[fi].v) vFaces[std::size_t(i)].push_back(int(fi));
  for (const auto& [e, fs] : edgeFaces) { vEdges[std::size_t(e.first)].push_back(e); vEdges[std::size_t(e.second)].push_back(e); }
  for (int i = 0; i < nv; ++i) {
    const gp_XYZ p = in.v[std::size_t(i)].XYZ();
    std::vector<int> sharpNbr;
    for (const auto& e : vEdges[std::size_t(i)]) if (sharp(e)) sharpNbr.push_back(e.first == i ? e.second : e.first);
    if (sharpNbr.size() == 2) {
      out.v[std::size_t(i)] = gp_Pnt((in.v[std::size_t(sharpNbr[0])].XYZ() + p * 6 + in.v[std::size_t(sharpNbr[1])].XYZ()) / 8);
    } else if (sharpNbr.size() > 2 || vFaces[std::size_t(i)].empty()) {
      out.v[std::size_t(i)] = gp_Pnt(p);       // a corner stays put
    } else {
      const double n = double(vEdges[std::size_t(i)].size());
      gp_XYZ Q(0, 0, 0), R(0, 0, 0);
      for (int fi : vFaces[std::size_t(i)]) Q += fp[std::size_t(fi)];
      Q /= double(vFaces[std::size_t(i)].size());
      for (const auto& e : vEdges[std::size_t(i)]) R += (in.v[std::size_t(e.first)].XYZ() + in.v[std::size_t(e.second)].XYZ()) / 2;
      R /= n;
      out.v[std::size_t(i)] = gp_Pnt((Q + R * 2 + p * (n - 3)) / n);
    }
  }
  std::vector<int> fIndex(in.f.size());
  for (std::size_t fi = 0; fi < in.f.size(); ++fi) { out.v.emplace_back(fp[fi]); fIndex[fi] = int(out.v.size()) - 1; }
  std::map<std::pair<int, int>, int> eIndex;
  for (const auto& [e, fs] : edgeFaces) {
    const gp_XYZ a = in.v[std::size_t(e.first)].XYZ(), b = in.v[std::size_t(e.second)].XYZ();
    gp_XYZ q = (a + b) / 2;
    if (!sharp(e)) q = (a + b + fp[std::size_t(fs[0])] + fp[std::size_t(fs[1])]) / 4;
    out.v.emplace_back(q);
    eIndex[e] = int(out.v.size()) - 1;
    if (in.creases.count(e)) {
      out.creases.insert(Cage::edge(e.first, eIndex[e]));
      out.creases.insert(Cage::edge(eIndex[e], e.second));
    }
  }
  // Children: one quad per corner.
  for (std::size_t fi = 0; fi < in.f.size(); ++fi) {
    const SubFace& F = in.f[fi];
    const auto& f = F.v;
    const std::size_t n = f.size();
    for (std::size_t i = 0; i < n; ++i) {
      const int prev = f[(i + n - 1) % n], cur = f[i], next = f[(i + 1) % n];
      SubFace c;
      c.v = {cur, eIndex[Cage::edge(cur, next)], fIndex[fi], eIndex[Cage::edge(prev, cur)]};
      if (first) {
        // Each corner of a cage face is a patch of its own.
        c.patch = int(fi * 64 + i);
      } else {
        // The quad's corners in its patch: children take the corner, the
        // edge middles and the centre of the parent's rectangle.
        c.patch = F.patch;
        const double um = (F.u[0] + F.u[2]) / 2, wm = (F.w[0] + F.w[2]) / 2;
        const double cu = F.u[i], cw = F.w[i];
        const double nu = (F.u[i] + F.u[(i + 1) % 4]) / 2, nw = (F.w[i] + F.w[(i + 1) % 4]) / 2;
        const double pu = (F.u[(i + 3) % 4] + F.u[i]) / 2, pw = (F.w[(i + 3) % 4] + F.w[i]) / 2;
        c.u[0] = cu; c.w[0] = cw; c.u[1] = nu; c.w[1] = nw; c.u[2] = um; c.w[2] = wm; c.u[3] = pu; c.w[3] = pw;
      }
      out.f.push_back(c);
    }
  }
  return out;
}

Mesh subdivided(const Cage& cage, int level) {
  Mesh m;
  m.v = cage.v;
  m.creases = cage.creases;
  for (const auto& f : cage.f) { SubFace s; s.v = f; m.f.push_back(s); }
  m = catmullClark(m, true);
  for (int k = 1; k < level; ++k) m = catmullClark(m, false);
  return m;
}

std::vector<gp_Pnt> smoothPositions(const Cage& c, int level) {
  const Mesh m = subdivided(c, level);
  return std::vector<gp_Pnt>(m.v.begin(), m.v.begin() + std::ptrdiff_t(c.v.size()));
}

}  // namespace

std::vector<int> formPatchFaces(const Cage& c) {
  std::vector<int> out;
  for (std::size_t fi = 0; fi < c.f.size(); ++fi)
    for (std::size_t i = 0; i < c.f[fi].size(); ++i) out.push_back(int(fi));
  return out;
}

namespace {

// The smooth surface through a patch's grid of points.
//
// A C2 cubic through each row at evenly spaced parameters, its end slopes
// those of the parabola through the three points at that end; then the same
// across the rows. Everything about the curve along a border comes from that
// border's own points, so the two patches that share a border get the very
// same curve and the skin closes. (OCCT's fitter works its parameters -- and,
// on a 3 x 3 grid, its knots -- out from the whole grid: neighbours disagreed
// along their shared border by up to millimetres.)
class PatchFit {
public:
  explicit PatchFit(int n) : myN(n), myM(n + 3) {
    // Clamped knots 0,0,0,0, 1/n ... (n-1)/n, 1,1,1,1: n + 3 poles.
    for (int k = 0; k < 4; ++k) myKnots.push_back(0.0);
    for (int k = 1; k < n; ++k) myKnots.push_back(double(k) / n);
    for (int k = 0; k < 4; ++k) myKnots.push_back(1.0);
    std::vector<double> a(std::size_t(myM * myM), 0.0);
    for (int r = 0; r <= n; ++r)
      for (int j = 0; j < myM; ++j) a[std::size_t(r * myM + j)] = basis(j, 3, r == n ? 1.0 : double(r) / n);
    a[std::size_t((n + 1) * myM + 0)] = -1; a[std::size_t((n + 1) * myM + 1)] = 1;                  // the slope at the start
    a[std::size_t((n + 2) * myM + myM - 2)] = -1; a[std::size_t((n + 2) * myM + myM - 1)] = 1;      // and at the end
    myInverse = inverted(a, myM);
  }
  bool ok() const { return !myInverse.empty(); }

  // The poles of the curve through `pts` (n + 1 of them).
  std::vector<gp_XYZ> through(const std::vector<gp_XYZ>& pts) const {
    const int n = myN;
    std::vector<gp_XYZ> rhs(pts.begin(), pts.end());
    rhs.push_back((pts[0] * -3 + pts[1] * 4 - pts[2]) / 6);
    rhs.push_back((pts[std::size_t(n)] * 3 - pts[std::size_t(n - 1)] * 4 + pts[std::size_t(n - 2)]) / 6);
    std::vector<gp_XYZ> out(std::size_t(myM), gp_XYZ(0, 0, 0));
    for (int i = 0; i < myM; ++i)
      for (int j = 0; j < myM; ++j) out[std::size_t(i)] += rhs[std::size_t(j)] * myInverse[std::size_t(i * myM + j)];
    return out;
  }

  Handle(Geom_BSplineSurface) surface(const std::vector<std::vector<gp_Pnt>>& grid) const {
    const int n = myN;
    std::vector<std::vector<gp_XYZ>> rows;
    for (int i = 0; i <= n; ++i) {
      std::vector<gp_XYZ> row;
      for (int j = 0; j <= n; ++j) row.push_back(grid[std::size_t(i)][std::size_t(j)].XYZ());
      rows.push_back(through(row));
    }
    TColgp_Array2OfPnt poles(1, myM, 1, myM);
    for (int q = 0; q < myM; ++q) {
      std::vector<gp_XYZ> column;
      for (int i = 0; i <= n; ++i) column.push_back(rows[std::size_t(i)][std::size_t(q)]);
      const std::vector<gp_XYZ> c = through(column);
      for (int k = 0; k < myM; ++k) poles.SetValue(k + 1, q + 1, gp_Pnt(c[std::size_t(k)]));
    }
    TColStd_Array1OfReal knots(1, n + 1);
    TColStd_Array1OfInteger mults(1, n + 1);
    for (int k = 0; k <= n; ++k) { knots.SetValue(k + 1, double(k) / n); mults.SetValue(k + 1, k == 0 || k == n ? 4 : 1); }
    return new Geom_BSplineSurface(poles, knots, knots, mults, mults, 3, 3);
  }

private:
  double basis(int i, int p, double t) const {
    const auto& u = myKnots;
    if (p == 0) {
      if (u[std::size_t(i)] <= t && t < u[std::size_t(i + 1)]) return 1;
      return t >= 1.0 && u[std::size_t(i)] < 1.0 && u[std::size_t(i + 1)] >= 1.0 ? 1 : 0;    // the last span takes its end
    }
    double v = 0;
    const double d1 = u[std::size_t(i + p)] - u[std::size_t(i)], d2 = u[std::size_t(i + p + 1)] - u[std::size_t(i + 1)];
    if (d1 > 0) v += (t - u[std::size_t(i)]) / d1 * basis(i, p - 1, t);
    if (d2 > 0) v += (u[std::size_t(i + p + 1)] - t) / d2 * basis(i + 1, p - 1, t);
    return v;
  }
  static std::vector<double> inverted(std::vector<double> a, int m) {
    std::vector<double> inv(std::size_t(m * m), 0.0);
    for (int i = 0; i < m; ++i) inv[std::size_t(i * m + i)] = 1;
    for (int c = 0; c < m; ++c) {
      int best = c;
      for (int r = c + 1; r < m; ++r)
        if (std::fabs(a[std::size_t(r * m + c)]) > std::fabs(a[std::size_t(best * m + c)])) best = r;
      if (std::fabs(a[std::size_t(best * m + c)]) < 1e-12) return {};
      if (best != c)
        for (int k = 0; k < m; ++k) {
          std::swap(a[std::size_t(c * m + k)], a[std::size_t(best * m + k)]);
          std::swap(inv[std::size_t(c * m + k)], inv[std::size_t(best * m + k)]);
        }
      const double d = a[std::size_t(c * m + c)];
      for (int k = 0; k < m; ++k) { a[std::size_t(c * m + k)] /= d; inv[std::size_t(c * m + k)] /= d; }
      for (int r = 0; r < m; ++r) {
        if (r == c) continue;
        const double fct = a[std::size_t(r * m + c)];
        if (fct == 0) continue;
        for (int k = 0; k < m; ++k) {
          a[std::size_t(r * m + k)] -= fct * a[std::size_t(c * m + k)];
          inv[std::size_t(r * m + k)] -= fct * inv[std::size_t(c * m + k)];
        }
      }
    }
    return inv;
  }

  int myN, myM;
  std::vector<double> myKnots, myInverse;
};

}  // namespace

TopoDS_Shape formShape(const Cage& cage, int level, std::vector<std::pair<TopoDS_Shape, int>>* patches) {
  if (cage.v.empty() || cage.f.empty()) return TopoDS_Shape();
  level = std::clamp(level, 2, 5);
  try {
    const Mesh m = subdivided(cage, level);
    const int N = 1 << (level - 1);   // quads per patch side
    // Each patch's points on an (N+1) x (N+1) grid.
    std::map<int, std::vector<std::vector<gp_Pnt>>> grids;
    std::map<int, std::vector<std::vector<bool>>> seen;
    for (const auto& f : m.f) {
      auto& g = grids[f.patch];
      auto& s = seen[f.patch];
      if (g.empty()) { g.assign(std::size_t(N + 1), std::vector<gp_Pnt>(std::size_t(N + 1))); s.assign(std::size_t(N + 1), std::vector<bool>(std::size_t(N + 1), false)); }
      for (int k = 0; k < 4; ++k) {
        const int i = int(std::lround(f.u[k] * N)), j = int(std::lround(f.w[k] * N));
        g[std::size_t(i)][std::size_t(j)] = m.v[std::size_t(f.v[std::size_t(k)])];
        s[std::size_t(i)][std::size_t(j)] = true;
      }
    }
    BRepBuilderAPI_Sewing sew(1e-3);
    double size = 0;
    for (const auto& p : cage.v) size = std::max({size, std::fabs(p.X()), std::fabs(p.Y()), std::fabs(p.Z())});
    sew.SetTolerance(std::max(1e-4, size * 2e-4));
    // In the cage's face order, so face n of the result is patch n.
    std::vector<int> order;
    for (std::size_t fi = 0; fi < cage.f.size(); ++fi)
      for (std::size_t i = 0; i < cage.f[fi].size(); ++i) order.push_back(int(fi * 64 + i));
    std::vector<std::pair<TopoDS_Shape, int>> made;
    const PatchFit fit(N);
    if (!fit.ok()) return TopoDS_Shape();
    for (int patch : order) {
      auto it = grids.find(patch);
      if (it == grids.end()) continue;
      BRepBuilderAPI_MakeFace mf(fit.surface(it->second), 1e-7);
      if (!mf.IsDone()) return TopoDS_Shape();
      sew.Add(mf.Face());
      made.push_back({mf.Face(), patch});
    }
    return sewnBody(sew, cage.closed(), made, patches);
  } catch (const Standard_Failure&) { return TopoDS_Shape(); }
}

}  // namespace fc
