#include "MeshOps.hpp"
#include "Watch.hpp"

#include <BRepAlgoAPI_Common.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <IMeshTools_Parameters.hxx>
#include <Poly_Triangle.hxx>
#include <Poly_Triangulation.hxx>
#include <Standard_Failure.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopLoc_Location.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Shell.hxx>
#include <TopoDS_Solid.hxx>
#include <TopoDS_Vertex.hxx>
#include <TopoDS_Wire.hxx>
#include <gp_Ax1.hxx>
#include <gp_Ax3.hxx>
#include <gp_Dir.hxx>
#include <gp_Pnt.hxx>
#include <gp_Vec.hxx>

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <queue>
#include <unordered_map>
#include <unordered_set>

namespace fc::mesh {
namespace {

using Tri = std::array<int, 3>;
using EdgeKey = std::uint64_t;
using P2 = std::array<double, 2>;

void say(std::string* why, const char* what) {
  if (why) *why = what;
}

// An edge, whichever way round it is named.
EdgeKey keyOf(int a, int b) {
  const auto lo = std::uint64_t(std::min(a, b)), hi = std::uint64_t(std::max(a, b));
  return (lo << 32) | hi;
}
int lowOf(EdgeKey k) { return int(k >> 32); }
int highOf(EdgeKey k) { return int(k & 0xFFFFFFFFu); }

// The sides of the triangles are numbered 3 t + k: side k of triangle t runs
// from its point k to the next one round.
int nextIn(int h) { return h - h % 3 + (h + 1) % 3; }
int fromOf(const TriMesh& m, int h) { return m.t[h / 3][h % 3]; }
int toOf(const TriMesh& m, int h) { return m.t[h / 3][(h % 3 + 1) % 3]; }

bool collapsed(const Tri& t) { return t[0] == t[1] || t[1] == t[2] || t[0] == t[2]; }

gp_XYZ crossOf(const std::vector<gp_XYZ>& v, const Tri& t) {
  return (v[t[1]] - v[t[0]]).Crossed(v[t[2]] - v[t[0]]);
}

// No area: two corners the same, or the three in a line.
bool flatless(const std::vector<gp_XYZ>& v, const Tri& t) {
  if (collapsed(t)) return true;
  const double longest = std::max({(v[t[1]] - v[t[0]]).SquareModulus(), (v[t[2]] - v[t[1]]).SquareModulus(),
                                   (v[t[0]] - v[t[2]]).SquareModulus()});
  return crossOf(v, t).Modulus() <= 1e-12 * longest;
}

gp_XYZ unit(const gp_XYZ& a) {
  const double l = a.Modulus();
  return l > 0 ? a / l : gp_XYZ(0, 0, 0);
}

void boxOf(const std::vector<gp_XYZ>& v, gp_XYZ& lo, gp_XYZ& hi) {
  lo = hi = v.empty() ? gp_XYZ(0, 0, 0) : v[0];
  for (const gp_XYZ& p : v) {
    lo.SetCoord(std::min(lo.X(), p.X()), std::min(lo.Y(), p.Y()), std::min(lo.Z(), p.Z()));
    hi.SetCoord(std::max(hi.X(), p.X()), std::max(hi.Y(), p.Y()), std::max(hi.Z(), p.Z()));
  }
}

double sizeOf(const TriMesh& m) {
  gp_XYZ lo, hi;
  boxOf(m.v, lo, hi);
  return (hi - lo).Modulus();
}

// Which triangles are neighbours. Everything that walks a mesh starts here.
struct Sides {
  std::vector<int>  across;   // for each side: the side of the one other triangle on that edge, or -1
  std::vector<char> lone;     // the side has no triangle against it at all
  std::vector<int>  piece;    // which piece each triangle is of (-1 for one with two corners the same)
  int  pieces = 0, open = 0, crowded = 0;
  bool consistent = true;
};

Sides sidesOf(const TriMesh& m) {
  const int n = int(m.t.size());
  Sides s;
  s.across.assign(std::size_t(n) * 3, -1);
  s.lone.assign(std::size_t(n) * 3, 0);
  s.piece.assign(std::size_t(n), -1);
  std::vector<std::pair<EdgeKey, int>> all;
  all.reserve(std::size_t(n) * 3);
  for (int i = 0; i < n; ++i) {
    if (collapsed(m.t[i])) continue;
    for (int k = 0; k < 3; ++k) all.emplace_back(keyOf(m.t[i][k], m.t[i][(k + 1) % 3]), 3 * i + k);
  }
  std::sort(all.begin(), all.end());
  // Triangles that share an edge are of one piece, however many share it.
  std::vector<int> root(std::size_t(n), 0);
  std::iota(root.begin(), root.end(), 0);
  auto find = [&](int x) {
    while (root[x] != x) {
      root[x] = root[root[x]];
      x = root[x];
    }
    return x;
  };
  for (std::size_t i = 0; i < all.size();) {
    std::size_t j = i + 1;
    while (j < all.size() && all[j].first == all[i].first) ++j;
    if (j - i == 1) {
      ++s.open;
      s.lone[all[i].second] = 1;
    } else if (j - i == 2) {
      const int a = all[i].second, b = all[i + 1].second;
      s.across[a] = b;
      s.across[b] = a;
      // Neighbours wound the same way round run along their edge in
      // opposite directions.
      if (fromOf(m, a) == fromOf(m, b)) s.consistent = false;
    } else {
      ++s.crowded;
    }
    for (std::size_t k = i + 1; k < j; ++k) {
      const int ra = find(all[i].second / 3), rb = find(all[k].second / 3);
      if (ra != rb) root[std::max(ra, rb)] = std::min(ra, rb);
    }
    i = j;
  }
  // Numbered in the order of each piece's first triangle: the root of a piece
  // is its lowest triangle, so it is met before any other of the piece.
  std::vector<int> number(std::size_t(n), -1);
  for (int i = 0; i < n; ++i) {
    if (collapsed(m.t[i])) continue;
    const int r = find(i);
    if (number[r] < 0) number[r] = s.pieces++;
    s.piece[i] = number[r];
  }
  return s;
}

// Two neighbours that agree about which way is out.
bool agree(const TriMesh& m, const Sides& s, int h) {
  return s.across[h] >= 0 && fromOf(m, h) != fromOf(m, s.across[h]);
}

void keepOnly(TriMesh& m, const std::vector<char>& keep) {
  const bool g = m.grouped();
  std::size_t to = 0;
  for (std::size_t i = 0; i < m.t.size(); ++i) {
    if (!keep[i]) continue;
    m.t[to] = m.t[i];
    if (g) m.group[to] = m.group[i];
    ++to;
  }
  m.t.resize(to);
  if (g) m.group.resize(to);
  else m.group.clear();
}

// A list of triangles as a yes or no for every triangle of the mesh. A number
// that names no triangle is passed over, and one given twice counts once.
std::vector<char> marked(const TriMesh& m, const std::vector<int>& triangles) {
  std::vector<char> in(m.t.size(), 0);
  for (int i : triangles)
    if (i >= 0 && i < int(m.t.size())) in[i] = 1;
  return in;
}

std::vector<int> listed(const std::vector<char>& in) {
  std::vector<int> out;
  for (std::size_t i = 0; i < in.size(); ++i)
    if (in[i]) out.push_back(int(i));
  return out;
}

void dropUnused(TriMesh& m) {
  std::vector<int> to(m.v.size(), -1);
  for (const Tri& t : m.t)
    for (int p : t) to[p] = 0;
  int n = 0;
  for (std::size_t i = 0; i < m.v.size(); ++i)
    if (to[i] == 0) {
      m.v[n] = m.v[i];
      to[i] = n++;
    }
  m.v.resize(std::size_t(n));
  for (Tri& t : m.t)
    for (int& p : t) p = to[p];
}

// For every point, the first point that sits where it does (itself, mostly).
// Points are dropped into a grid of cells as wide as `within`, so that only
// the points of the cells around one need be looked at.
std::vector<int> sameAs(const std::vector<gp_XYZ>& v, double within) {
  const int n = int(v.size());
  std::vector<int> rep(std::size_t(n), 0);
  if (n == 0) return rep;
  gp_XYZ lo, hi;
  boxOf(v, lo, hi);
  const double cell = std::max({within, (hi - lo).Modulus() * 1e-9, 1e-12});
  const double reach = within > 0 ? within * within : 0.0;
  auto slot = [](long long x, long long y, long long z) {
    return std::uint64_t(x) * 73856093u ^ std::uint64_t(y) * 19349663u ^ std::uint64_t(z) * 83492791u;
  };
  std::unordered_map<std::uint64_t, std::vector<int>> grid;
  grid.reserve(std::size_t(n));
  for (int i = 0; i < n; ++i) {
    const auto cx = static_cast<long long>(std::floor((v[i].X() - lo.X()) / cell));
    const auto cy = static_cast<long long>(std::floor((v[i].Y() - lo.Y()) / cell));
    const auto cz = static_cast<long long>(std::floor((v[i].Z() - lo.Z()) / cell));
    int found = -1;
    for (long long dx = -1; dx <= 1 && found < 0; ++dx)
      for (long long dy = -1; dy <= 1 && found < 0; ++dy)
        for (long long dz = -1; dz <= 1 && found < 0; ++dz) {
          const auto it = grid.find(slot(cx + dx, cy + dy, cz + dz));
          if (it == grid.end()) continue;
          for (int j : it->second)
            if ((v[j] - v[i]).SquareModulus() <= reach) {
              found = j;
              break;
            }
        }
    rep[i] = found < 0 ? i : found;
    if (found < 0) grid[slot(cx, cy, cz)].push_back(i);
  }
  return rep;
}

// A plane as a place to measure in.
struct Flat {
  gp_XYZ o, x, y, n;
  P2 to2(const gp_XYZ& p) const {
    const gp_XYZ d = p - o;
    return {d.Dot(x), d.Dot(y)};
  }
};

// Any X and Y square to the normal, Y to the left of X seen from its tip.
Flat flatAbout(const gp_XYZ& o, const gp_XYZ& normal) {
  Flat f;
  f.o = o;
  f.n = unit(normal);
  const gp_XYZ pick = std::fabs(f.n.X()) < 0.6 ? gp_XYZ(1, 0, 0) : gp_XYZ(0, 1, 0);
  f.x = unit(pick.Crossed(f.n));
  f.y = f.n.Crossed(f.x);
  return f;
}

// ------------------------------------------------- an outline as triangles

// Twice the area a corner a-b-c sweeps: positive when it turns left.
double turn(const P2& a, const P2& b, const P2& c) {
  return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
}

double twiceArea(const std::vector<P2>& p, const std::vector<int>& ring) {
  double a = 0;
  for (std::size_t i = 0; i < ring.size(); ++i) {
    const P2& u = p[ring[i]];
    const P2& w = p[ring[(i + 1) % ring.size()]];
    a += u[0] * w[1] - w[0] * u[1];
  }
  return a;
}

// Do a-b and c-d cross -- properly, not merely touch?
bool crosses(const P2& a, const P2& b, const P2& c, const P2& d) {
  const double d1 = turn(a, b, c), d2 = turn(a, b, d), d3 = turn(c, d, a), d4 = turn(c, d, b);
  return ((d1 > 0 && d2 < 0) || (d1 < 0 && d2 > 0)) && ((d3 > 0 && d4 < 0) || (d3 < 0 && d4 > 0));
}

bool inRing(const std::vector<P2>& p, const std::vector<int>& ring, const P2& q) {
  bool in = false;
  for (std::size_t i = 0, j = ring.size() - 1; i < ring.size(); j = i++) {
    const P2& a = p[ring[i]];
    const P2& b = p[ring[j]];
    if ((a[1] > q[1]) != (b[1] > q[1]) && q[0] < (b[0] - a[0]) * (q[1] - a[1]) / (b[1] - a[1]) + a[0]) in = !in;
  }
  return in;
}

// A counter-clockwise outline cut into triangles, an ear at a time: a corner
// that turns left and has no other point of the outline inside it is cut off,
// and what is left is an outline one corner shorter. The outline may name a
// point twice (where a hole has been joined to it, below).
void clipEars(const std::vector<P2>& p, const std::vector<int>& ring, std::vector<Tri>& out) {
  const int n = int(ring.size());
  if (n < 3) return;
  std::vector<int> prev(std::size_t(n), 0), next(std::size_t(n), 0);
  double x0 = p[ring[0]][0], x1 = x0, y0 = p[ring[0]][1], y1 = y0;
  for (int i = 0; i < n; ++i) {
    prev[i] = (i + n - 1) % n;
    next[i] = (i + 1) % n;
    x0 = std::min(x0, p[ring[i]][0]); x1 = std::max(x1, p[ring[i]][0]);
    y0 = std::min(y0, p[ring[i]][1]); y1 = std::max(y1, p[ring[i]][1]);
  }
  const double tiny = 1e-14 * ((x1 - x0) * (x1 - x0) + (y1 - y0) * (y1 - y0));
  auto isEar = [&](int i) {
    const int ia = ring[prev[i]], ib = ring[i], ic = ring[next[i]];
    const P2& a = p[ia];
    const P2& b = p[ib];
    const P2& c = p[ic];
    if (turn(a, b, c) <= tiny) return false;
    for (int j = next[next[i]]; j != prev[i]; j = next[j]) {
      const int id = ring[j];
      if (id == ia || id == ib || id == ic) continue;      // the same point, named again
      const P2& q = p[id];
      if (turn(a, b, q) >= -tiny && turn(b, c, q) >= -tiny && turn(c, a, q) >= -tiny) return false;
    }
    return true;
  };
  auto cut = [&](int i) {
    const Tri t{ring[prev[i]], ring[i], ring[next[i]]};
    if (!collapsed(t)) out.push_back(t);
    next[prev[i]] = next[i];
    prev[next[i]] = prev[i];
  };
  int left = n, i = 0, idle = 0;
  while (left > 3) {
    if (isEar(i)) {
      cut(i);
      --left;
      i = prev[i];
      idle = 0;
      continue;
    }
    i = next[i];
    if (++idle < left) continue;
    // Not one ear in a whole turn: the outline crosses itself or doubles
    // back. The squarest corner left is cut off anyway -- a cover with one
    // poor triangle in it is better than a hole left half covered.
    int best = i;
    double most = -std::numeric_limits<double>::max();
    for (int k = 0, j = i; k < left; ++k, j = next[j]) {
      const double w = turn(p[ring[prev[j]]], p[ring[j]], p[ring[next[j]]]);
      if (w > most) {
        most = w;
        best = j;
      }
    }
    cut(best);
    --left;
    i = prev[best];
    idle = 0;
  }
  const Tri last{ring[prev[i]], ring[i], ring[next[i]]};
  if (!collapsed(last)) out.push_back(last);
}

// A hole made part of the outline round it: the outline is cut open at a
// point that can see the hole's rightmost point, runs in along that cut,
// round the hole, and back out along it.
void bridge(const std::vector<P2>& p, std::vector<int>& ring, const std::vector<int>& hole,
            const std::vector<std::vector<int>>& holes) {
  std::size_t hs = 0;
  for (std::size_t k = 1; k < hole.size(); ++k)
    if (p[hole[k]][0] > p[hole[hs]][0]) hs = k;
  const P2& h = p[hole[hs]];
  auto blocked = [&](const P2& q) {
    for (std::size_t i = 0; i < ring.size(); ++i)
      if (crosses(h, q, p[ring[i]], p[ring[(i + 1) % ring.size()]])) return true;
    for (const auto& other : holes)
      for (std::size_t i = 0; i < other.size(); ++i)
        if (crosses(h, q, p[other[i]], p[other[(i + 1) % other.size()]])) return true;
    return false;
  };
  // A point of the outline can see into the area only between its own two
  // edges: where the outline passes a point twice, that says which of the
  // two passes the cut belongs to.
  auto faces = [&](std::size_t j) {
    const P2& a = p[ring[(j + ring.size() - 1) % ring.size()]];
    const P2& b = p[ring[j]];
    const P2& c = p[ring[(j + 1) % ring.size()]];
    if (turn(a, b, c) >= 0) return turn(a, b, h) >= 0 && turn(b, c, h) >= 0;
    return turn(a, b, h) >= 0 || turn(b, c, h) >= 0;
  };
  std::vector<std::pair<double, std::size_t>> nearest;
  for (std::size_t j = 0; j < ring.size(); ++j) {
    const double dx = p[ring[j]][0] - h[0], dy = p[ring[j]][1] - h[1];
    nearest.emplace_back(dx * dx + dy * dy, j);
  }
  std::sort(nearest.begin(), nearest.end());
  std::size_t at = nearest.front().second;
  for (const auto& candidate : nearest)
    if (faces(candidate.second) && !blocked(p[ring[candidate.second]])) {
      at = candidate.second;
      break;
    }
  std::vector<int> joined(ring.begin(), ring.begin() + std::ptrdiff_t(at) + 1);
  for (std::size_t k = 0; k <= hole.size(); ++k) joined.push_back(hole[(hs + k) % hole.size()]);
  joined.insert(joined.end(), ring.begin() + std::ptrdiff_t(at), ring.end());
  ring.swap(joined);
}

// An area as triangles: its outline counter-clockwise, its holes clockwise,
// all as indexes into `p`.
void triangulate(const std::vector<P2>& p, const std::vector<int>& outer, std::vector<std::vector<int>> holes,
                 std::vector<Tri>& out) {
  std::vector<int> ring = outer;
  // The hole furthest right first: its cut to the outline cannot then be
  // crossed by a hole not yet joined.
  auto rightmost = [&](const std::vector<int>& hole) {
    double x = p[hole[0]][0];
    for (int i : hole) x = std::max(x, p[i][0]);
    return x;
  };
  std::sort(holes.begin(), holes.end(),
            [&](const std::vector<int>& a, const std::vector<int>& b) { return rightmost(a) > rightmost(b); });
  for (std::size_t k = 0; k < holes.size(); ++k) {
    const std::vector<std::vector<int>> later(holes.begin() + std::ptrdiff_t(k), holes.end());
    bridge(p, ring, holes[k], later);
  }
  clipEars(p, ring, out);
}

// A run of open edges, closed, covered with triangles. `loop` names the points
// round it in the direction the triangles beside it run; the cover runs the
// other way, and so faces the way they do.
bool cover(TriMesh& m, std::vector<int> loop, int group) {
  const bool g = m.grouped();
  std::reverse(loop.begin(), loop.end());
  const std::size_t n = loop.size();
  gp_XYZ c(0, 0, 0), normal(0, 0, 0);
  for (int i : loop) c += m.v[i];
  c /= double(n);
  double round = 0;
  for (std::size_t i = 0; i < n; ++i) {
    const gp_XYZ a = m.v[loop[i]] - c, b = m.v[loop[(i + 1) % n]] - c;
    normal += a.Crossed(b);
    round += (b - a).Modulus();
  }
  // The plane the hole most nearly lies in is the one its outline encloses
  // most area on. An outline that encloses none is a slit, not a hole.
  if (normal.Modulus() <= 1e-12 * round * round) return false;
  const Flat f = flatAbout(c, normal);
  std::vector<P2> p(n);
  std::vector<int> ring(n, 0);
  for (std::size_t i = 0; i < n; ++i) {
    p[i] = f.to2(m.v[loop[i]]);
    ring[i] = int(i);
  }
  std::vector<Tri> made;
  triangulate(p, ring, {}, made);
  for (const Tri& t : made) {
    m.t.push_back({loop[t[0]], loop[t[1]], loop[t[2]]});
    if (g) m.group.push_back(group);
  }
  return !made.empty();
}

// The closed runs of open edges, each as the points it passes. From one open
// side the next is found by turning about the point it ends at, triangle by
// triangle, until the next side with nothing against it: so two holes that
// touch at a point stay two holes.
std::vector<std::vector<int>> openLoops(const TriMesh& m, const Sides& s) {
  std::vector<std::vector<int>> loops;
  const int sides = int(s.across.size());
  std::vector<char> used(std::size_t(sides), 0);
  for (int h = 0; h < sides; ++h) {
    if (!s.lone[h] || used[h]) continue;
    std::vector<int> loop;
    bool whole = false;
    int cur = h;
    for (int guard = 0; guard <= sides; ++guard) {
      used[cur] = 1;
      loop.push_back(fromOf(m, cur));
      const int pivot = toOf(m, cur);
      int nx = nextIn(cur);
      bool lost = false;
      for (int turns = 0; s.across[nx] >= 0; ++turns) {
        nx = nextIn(s.across[nx]);
        // Neighbours wound against each other lead away from the point
        // instead of round it: this is no hole that can be walked.
        if (fromOf(m, nx) != pivot || turns > sides) {
          lost = true;
          break;
        }
      }
      if (lost || !s.lone[nx]) break;
      if (nx == h) {
        whole = true;
        break;
      }
      if (used[nx]) break;
      cur = nx;
    }
    if (whole && loop.size() >= 3) loops.push_back(std::move(loop));
  }
  return loops;
}

// Holes covered. With `notThese`, a hole every edge of which is in that set
// is left alone and not counted: it was there before, and is not the one
// being asked about.
int fillWhere(TriMesh& m, double widest, int* left, const std::unordered_set<EdgeKey>* notThese) {
  const Sides s = sidesOf(m);
  int group = 0;
  if (m.grouped()) group = 1 + *std::max_element(m.group.begin(), m.group.end());
  int filled = 0, kept = 0;
  for (const std::vector<int>& loop : openLoops(m, s)) {
    if (notThese) {
      bool old = true;
      for (std::size_t i = 0; i < loop.size() && old; ++i)
        old = notThese->count(keyOf(loop[i], loop[(i + 1) % loop.size()])) != 0;
      if (old) continue;
    }
    if (widest > 0) {
      std::vector<gp_XYZ> pts;
      for (int i : loop) pts.push_back(m.v[i]);
      gp_XYZ lo, hi;
      boxOf(pts, lo, hi);
      if ((hi - lo).Modulus() > widest) {
        ++kept;
        continue;
      }
    }
    if (cover(m, loop, group)) {
      ++filled;
      ++group;
    } else {
      ++kept;
    }
  }
  if (left) *left = kept;
  return filled;
}

// Is `p` inside the closed skin these triangles make? A ray from it is
// counted through them: an odd number of crossings is inside.
bool insidePiece(const TriMesh& m, const std::vector<int>& tris, const gp_XYZ& p) {
  const gp_XYZ dir(0.5773, 0.2113, 0.7887);       // along nothing a part is likely to be square to
  int hits = 0;
  for (int i : tris) {
    const Tri& t = m.t[i];
    const gp_XYZ e1 = m.v[t[1]] - m.v[t[0]], e2 = m.v[t[2]] - m.v[t[0]];
    const gp_XYZ h = dir.Crossed(e2);
    const double det = e1.Dot(h);
    if (std::fabs(det) < 1e-300) continue;
    const gp_XYZ sv = p - m.v[t[0]];
    const double u = sv.Dot(h) / det;
    if (u < 0 || u > 1) continue;
    const gp_XYZ q = sv.Crossed(e1);
    const double w = dir.Dot(q) / det;
    if (w < 0 || u + w > 1) continue;
    if (e2.Dot(q) / det > 0) ++hits;
  }
  return hits % 2 == 1;
}

// Six times the volume a set of triangles encloses, measured from `about`.
double sixVolumes(const TriMesh& m, const std::vector<int>& tris, const gp_XYZ& about) {
  double six = 0;
  for (int i : tris) {
    const Tri& t = m.t[i];
    six += (m.v[t[0]] - about).Dot((m.v[t[1]] - about).Crossed(m.v[t[2]] - about));
  }
  return six;
}

}  // namespace

// ---------------------------------------------------------------- measure

Measure measure(const TriMesh& m, double sameWithin) {
  Measure r;
  r.vertices = int(m.v.size());
  r.triangles = int(m.t.size());
  boxOf(m.v, r.lo, r.hi);
  // Measured from a corner of its own box: a small part a long way from the
  // origin otherwise loses its volume in the rounding of large numbers.
  double twice = 0, six = 0;
  for (const Tri& t : m.t) {
    const gp_XYZ c = crossOf(m.v, t);
    twice += c.Modulus();
    six += (m.v[t[0]] - r.lo).Dot(c);
    if (flatless(m.v, t)) ++r.degenerate;
  }
  r.area = twice / 2;
  r.volume = six / 6;
  const Sides s = sidesOf(m);
  r.pieces = s.pieces;
  r.openEdges = s.open;
  r.crowdedEdges = s.crowded;
  r.consistent = s.consistent;
  r.closed = !m.t.empty() && s.open == 0 && s.crowded == 0;
  const std::vector<int> rep = sameAs(m.v, sameWithin);
  for (std::size_t i = 0; i < rep.size(); ++i)
    if (rep[i] != int(i)) ++r.duplicateVertices;
  if (m.grouped()) {
    std::vector<int> numbers = m.group;
    std::sort(numbers.begin(), numbers.end());
    r.groups = int(std::unique(numbers.begin(), numbers.end()) - numbers.begin());
  }
  return r;
}

// ----------------------------------------------------------------- repair

int weld(TriMesh& m, double within) {
  const std::vector<int> rep = sameAs(m.v, within);
  int merged = 0;
  for (std::size_t i = 0; i < rep.size(); ++i)
    if (rep[i] != int(i)) ++merged;
  for (Tri& t : m.t)
    for (int& p : t) p = rep[p];
  dropUnused(m);
  return merged;
}

int dropDegenerate(TriMesh& m) {
  std::vector<char> keep(m.t.size(), 1);
  int gone = 0;
  for (std::size_t i = 0; i < m.t.size(); ++i)
    if (flatless(m.v, m.t[i])) {
      keep[i] = 0;
      ++gone;
    }
  if (gone) keepOnly(m, keep);
  return gone;
}

int dropDuplicates(TriMesh& m) {
  // Two triangles on the same three points are one triangle said twice,
  // whichever way round each is said.
  std::vector<std::pair<Tri, int>> all;
  all.reserve(m.t.size());
  for (std::size_t i = 0; i < m.t.size(); ++i) {
    Tri s = m.t[i];
    std::sort(s.begin(), s.end());
    all.emplace_back(s, int(i));
  }
  std::sort(all.begin(), all.end());
  std::vector<char> keep(m.t.size(), 1);
  int gone = 0;
  for (std::size_t i = 1; i < all.size(); ++i)
    if (all[i].first == all[i - 1].first) {
      keep[all[i].second] = 0;
      ++gone;
    }
  if (gone) keepOnly(m, keep);
  return gone;
}

int windOutward(TriMesh& m) {
  const int n = int(m.t.size());
  if (n == 0) return 0;
  const Sides s = sidesOf(m);
  // Each skin -- triangles joined across edges that exactly two of them share
  // -- is walked from one triangle, and every triangle met is turned to agree
  // with the one it was reached from.
  std::vector<char> turned(std::size_t(n), 0);
  std::vector<int> skin(std::size_t(n), -1);
  std::vector<std::vector<int>> trisOf;
  std::vector<char> closed;
  for (int seed = 0; seed < n; ++seed) {
    if (skin[seed] >= 0 || collapsed(m.t[seed])) continue;
    const int id = int(trisOf.size());
    trisOf.emplace_back();
    closed.push_back(1);
    std::vector<int> todo{seed};
    skin[seed] = id;
    while (!todo.empty()) {
      const int t = todo.back();
      todo.pop_back();
      trisOf[id].push_back(t);
      for (int k = 0; k < 3; ++k) {
        const int h = 3 * t + k, o = s.across[h];
        if (o < 0) {
          closed[id] = 0;
          continue;
        }
        const int u = o / 3;
        if (skin[u] >= 0) continue;
        skin[u] = id;
        turned[u] = char(turned[t] ^ (fromOf(m, h) == fromOf(m, o) ? 1 : 0));
        todo.push_back(u);
      }
    }
  }
  // Then each skin as a whole. A closed one faces outward when its volume is
  // positive -- unless it lies inside another, which makes it a hollow that
  // has to face into itself. An open one has no volume to go by, and is left
  // facing the way most of its triangles already did.
  const int skins = int(trisOf.size());
  std::vector<gp_XYZ> lo(std::size_t(skins), gp_XYZ(0, 0, 0)), hi(std::size_t(skins), gp_XYZ(0, 0, 0));
  int closedOnes = 0;
  for (int c = 0; c < skins; ++c) {
    std::vector<gp_XYZ> pts;
    for (int t : trisOf[c])
      for (int p : m.t[t]) pts.push_back(m.v[p]);
    boxOf(pts, lo[c], hi[c]);
    closedOnes += closed[c];
  }
  std::vector<char> flip(std::size_t(skins), 0);
  for (int c = 0; c < skins; ++c) {
    double six = 0;
    std::size_t turnedHere = 0;
    const gp_XYZ about = (lo[c] + hi[c]) / 2;
    for (int t : trisOf[c]) {
      const Tri& tr = m.t[t];
      const double v = (m.v[tr[0]] - about).Dot((m.v[tr[1]] - about).Crossed(m.v[tr[2]] - about));
      six += turned[t] ? -v : v;
      if (turned[t]) ++turnedHere;
    }
    if (!closed[c]) {
      flip[c] = char(turnedHere * 2 > trisOf[c].size() ? 1 : 0);
      continue;
    }
    bool hollow = false;
    if (closedOnes > 1) {
      const gp_XYZ p = m.v[m.t[trisOf[c].front()][0]];
      int depth = 0;
      for (int d = 0; d < skins; ++d) {
        if (d == c || !closed[d]) continue;
        if (p.X() < lo[d].X() || p.X() > hi[d].X() || p.Y() < lo[d].Y() || p.Y() > hi[d].Y() || p.Z() < lo[d].Z() ||
            p.Z() > hi[d].Z())
          continue;
        if (insidePiece(m, trisOf[d], p)) ++depth;
      }
      hollow = depth % 2 == 1;
    }
    flip[c] = char((six < 0) != hollow ? 1 : 0);
  }
  int count = 0;
  for (int t = 0; t < n; ++t) {
    if (skin[t] < 0) continue;
    if (turned[t] ^ flip[skin[t]]) {
      std::swap(m.t[t][1], m.t[t][2]);
      ++count;
    }
  }
  return count;
}

int fillHoles(TriMesh& m, double widest, int* left) { return fillWhere(m, widest, left, nullptr); }

int removeSmall(TriMesh& m, double smallerThan) {
  if (m.t.empty() || smallerThan <= 0) return 0;
  const Sides s = sidesOf(m);
  const double big = std::numeric_limits<double>::max();
  std::vector<gp_XYZ> lo(std::size_t(s.pieces), gp_XYZ(big, big, big)), hi(std::size_t(s.pieces), gp_XYZ(-big, -big, -big));
  for (std::size_t i = 0; i < m.t.size(); ++i) {
    const int c = s.piece[i];
    if (c < 0) continue;
    for (int p : m.t[i]) {
      const gp_XYZ& q = m.v[p];
      lo[c].SetCoord(std::min(lo[c].X(), q.X()), std::min(lo[c].Y(), q.Y()), std::min(lo[c].Z(), q.Z()));
      hi[c].SetCoord(std::max(hi[c].X(), q.X()), std::max(hi[c].Y(), q.Y()), std::max(hi[c].Z(), q.Z()));
    }
  }
  std::vector<char> small(std::size_t(s.pieces), 0);
  int gone = 0;
  for (int c = 0; c < s.pieces; ++c)
    if ((hi[c] - lo[c]).Modulus() < smallerThan) {
      small[c] = 1;
      ++gone;
    }
  if (!gone) return 0;
  std::vector<char> keep(m.t.size(), 1);
  for (std::size_t i = 0; i < m.t.size(); ++i)
    if (s.piece[i] >= 0 && small[s.piece[i]]) keep[i] = 0;
  keepOnly(m, keep);
  dropUnused(m);
  return gone;
}

RepairReport repair(TriMesh& m, const RepairOptions& o) {
  RepairReport r;
  // Joined first, because nothing else can tell what is a neighbour of what
  // until it is; then what is not a triangle goes, which joining may have
  // made more of; then the winding, which filling needs to walk a hole; and
  // the winding once more after filling, because which way is out can only be
  // said for certain of a skin that is closed.
  r.welded = weld(m, o.weldWithin);
  r.degenerate = dropDegenerate(m);
  r.duplicate = dropDuplicates(m);
  r.turned = windOutward(m);
  if (o.fill) {
    r.holesFilled = fillHoles(m, o.widestHole, &r.holesLeft);
    if (r.holesFilled) r.turned += windOutward(m);
  }
  if (o.smallestPiece > 0) r.piecesRemoved = removeSmall(m, o.smallestPiece);
  const Sides s = sidesOf(m);
  r.closed = !m.t.empty() && s.open == 0 && s.crowded == 0;
  return r;
}

// ----------------------------------------------------------------- change

namespace {

// A mesh while it is being reworked. Triangles come and go, so every point
// keeps a list of the triangles at it, and a triangle that has gone is marked
// rather than taken out until the work is done.
struct Work {
  std::vector<gp_XYZ>           v;
  std::vector<Tri>              t;
  std::vector<int>              g;
  std::vector<char>             live;
  std::vector<std::vector<int>> at;         // the live triangles at each point
  std::unordered_set<EdgeKey>   sharp;      // edges that stay where they are
  bool grouped = false;
  int  count = 0;                           // live triangles
  double bend = 0;                          // the cosine of the angle that makes an edge sharp

  // Sharp is every edge that is not plainly the inside of one smooth face:
  // an open edge, one too many triangles meet at, one whose triangles
  // disagree about which way is out, the border between two groups, and one
  // the surface bends at by more than `sharpDeg`.
  Work(const TriMesh& m, double sharpDeg) : v(m.v), t(m.t), grouped(m.grouped()), bend(std::cos(sharpDeg * M_PI / 180)) {
    if (grouped) g = m.group;
    live.assign(t.size(), 1);
    at.resize(v.size());
    for (std::size_t i = 0; i < t.size(); ++i) {
      if (collapsed(t[i])) {
        live[i] = 0;
        continue;
      }
      ++count;
      for (int p : t[i]) at[p].push_back(int(i));
    }
    const Sides s = sidesOf(m);
    for (int h = 0; h < int(s.across.size()); ++h) {
      if (!live[h / 3]) continue;
      const int o = s.across[h];
      bool keep = !agree(m, s, h);
      if (!keep) {
        if (grouped && g[h / 3] != g[o / 3]) keep = true;
        else keep = unit(crossOf(v, t[h / 3])).Dot(unit(crossOf(v, t[o / 3]))) < bend;
      }
      if (keep) sharp.insert(keyOf(fromOf(m, h), toOf(m, h)));
    }
  }

  void into(TriMesh& m) const {
    m.v = v;
    m.t.clear();
    m.group.clear();
    for (std::size_t i = 0; i < t.size(); ++i) {
      if (!live[i]) continue;
      m.t.push_back(t[i]);
      if (grouped) m.group.push_back(g[i]);
    }
    dropUnused(m);
  }

  static void drop(std::vector<int>& list, int i) { list.erase(std::remove(list.begin(), list.end(), i), list.end()); }
  bool has(int tri, int p) const { return t[tri][0] == p || t[tri][1] == p || t[tri][2] == p; }
  bool runs(int tri, int from, int to) const {
    for (int k = 0; k < 3; ++k)
      if (t[tri][k] == from && t[tri][(k + 1) % 3] == to) return true;
    return false;
  }
  int thirdOf(int tri, int a, int b) const {
    for (int p : t[tri])
      if (p != a && p != b) return p;
    return -1;
  }
  bool isSharp(int a, int b) const { return sharp.count(keyOf(a, b)) != 0; }

  // The triangles on the edge a-b.
  void on(int a, int b, std::vector<int>& out) const {
    out.clear();
    for (int i : at[a])
      if (has(i, b)) out.push_back(i);
  }
  // The points joined to p by an edge, in order.
  void around(int p, std::vector<int>& out) const {
    out.clear();
    for (int i : at[p])
      for (int q : t[i])
        if (q != p) out.push_back(q);
    std::sort(out.begin(), out.end());
    out.erase(std::unique(out.begin(), out.end()), out.end());
  }
  gp_XYZ normalAt(int p) const {
    gp_XYZ n(0, 0, 0);
    for (int i : at[p]) n += crossOf(v, t[i]);
    return n;
  }

  // How free a point is.  0: it may go anywhere on the surface.  1: it is on
  // a sharp line, and may only slide along it.  2: it is a corner -- where a
  // sharp line ends, several meet, or one turns by more than the angle that
  // makes an edge sharp -- and stays. (Without the last, the four corners of
  // an open square, each with just two open edges at it, would count as
  // points on a line and be folded away along it.)
  int rank(int p) const {
    int seen[2] = {-1, -1}, n = 0;
    for (int i : at[p])
      for (int q : t[i]) {
        if (q == p || q == seen[0] || q == seen[1] || !isSharp(p, q)) continue;
        if (n == 2) return 2;
        seen[n++] = q;
      }
    if (n != 2) return n == 0 ? 0 : 2;
    // Going straight on, the two edges point opposite ways from here.
    return unit(v[seen[0]] - v[p]).Dot(unit(v[seen[1]] - v[p])) < -bend ? 1 : 2;
  }

  // May the edge a-b be folded up into one point at all -- and if so, which
  // end stays? `freely` says the place of that point is the caller's to
  // choose; otherwise it is where `keep` already is, because `keep` is on a
  // sharp line or a corner and `gone` is not.
  bool plan(int a, int b, int& keep, int& gone, bool& freely) const {
    const int ra = rank(a), rb = rank(b);
    if (ra == 2 && rb == 2) return false;
    // Two points each on a sharp line, joined by an edge that is not one: to
    // fold it would pinch the two lines together.
    if (ra > 0 && rb > 0 && !isSharp(a, b)) return false;
    freely = ra == rb;
    keep = rb > ra ? b : a;
    gone = rb > ra ? a : b;
    return true;
  }

  // Would folding `gone` into `keep`, at `place`, leave a sound skin? It
  // must not join what was not joined (the two points may have in common
  // only the points across the triangles on their edge), and must not turn
  // any triangle over or flatten it to nothing.
  bool canFold(int keep, int gone, const gp_XYZ& place) const {
    std::vector<int> shared, na, nb;
    on(keep, gone, shared);
    if (shared.empty() || shared.size() > 2) return false;
    around(keep, na);
    around(gone, nb);
    std::size_t common = 0;
    for (std::size_t i = 0, j = 0; i < na.size() && j < nb.size();) {
      if (na[i] < nb[j]) ++i;
      else if (nb[j] < na[i]) ++j;
      else {
        ++common;
        ++i;
        ++j;
      }
    }
    if (common != shared.size()) return false;
    for (int end : {keep, gone})
      for (int i : at[end]) {
        if (has(i, keep) && has(i, gone)) continue;
        gp_XYZ q[3];
        for (int k = 0; k < 3; ++k) q[k] = (t[i][k] == keep || t[i][k] == gone) ? place : v[t[i][k]];
        const gp_XYZ before = crossOf(v, t[i]), after = (q[1] - q[0]).Crossed(q[2] - q[0]);
        const double longest = std::max({(q[1] - q[0]).SquareModulus(), (q[2] - q[1]).SquareModulus(),
                                         (q[0] - q[2]).SquareModulus()});
        if (after.Modulus() <= 1e-10 * longest) return false;
        if (after.Dot(before) < 0.2 * after.Modulus() * before.Modulus()) return false;
      }
    return true;
  }

  void fold(int keep, int gone, const gp_XYZ& place) {
    // A sharp edge that ran to `gone` now runs to `keep`.
    std::vector<int> nb;
    around(gone, nb);
    for (int q : nb) {
      if (sharp.erase(keyOf(gone, q)) == 0) continue;
      if (q != keep) sharp.insert(keyOf(keep, q));
    }
    const std::vector<int> moving = at[gone];
    for (int i : moving) {
      if (has(i, keep)) {
        live[i] = 0;
        --count;
        for (int p : t[i])
          if (p != gone) drop(at[p], i);
      } else {
        for (int& p : t[i])
          if (p == gone) p = keep;
        at[keep].push_back(i);
      }
    }
    at[gone].clear();
    v[keep] = place;
  }

  // A point put at the middle of a-b, and each triangle on that edge made two.
  int split(int a, int b) {
    std::vector<int> shared;
    on(a, b, shared);
    const int mid = int(v.size());
    v.push_back((v[a] + v[b]) / 2);
    at.emplace_back();
    for (int i : shared) {
      Tri other = t[i];
      for (int& p : t[i])
        if (p == b) p = mid;
      for (int& p : other)
        if (p == a) p = mid;
      const int made = int(t.size());
      const int apex = thirdOf(i, a, mid);
      t.push_back(other);
      live.push_back(1);
      if (grouped) {
        const int group = g[i];
        g.push_back(group);
      }
      ++count;
      drop(at[b], i);
      at[mid].push_back(i);
      at[mid].push_back(made);
      at[b].push_back(made);
      if (apex >= 0) at[apex].push_back(made);
    }
    if (sharp.erase(keyOf(a, b)) != 0) {
      sharp.insert(keyOf(a, mid));
      sharp.insert(keyOf(mid, b));
    }
    return mid;
  }

  // The edge a-b, between two triangles, taken out and put back between the
  // two points that were across it. Refused where that would fold the surface
  // over, bend it more sharply than it bends now, or make an edge that is
  // already there.
  bool swapEdge(int a, int b) {
    if (isSharp(a, b)) return false;
    std::vector<int> shared, there;
    on(a, b, shared);
    if (shared.size() != 2) return false;
    int t1 = shared[0], t2 = shared[1];
    if (!runs(t1, a, b)) std::swap(t1, t2);
    if (!runs(t1, a, b) || !runs(t2, b, a)) return false;
    const int c = thirdOf(t1, a, b), d = thirdOf(t2, a, b);
    if (c < 0 || d < 0 || c == d) return false;
    on(c, d, there);
    if (!there.empty()) return false;
    const Tri u1{a, d, c}, u2{d, b, c};
    if (flatless(v, u1) || flatless(v, u2)) return false;
    const gp_XYZ n1 = unit(crossOf(v, t[t1])), n2 = unit(crossOf(v, t[t2]));
    const gp_XYZ m1 = unit(crossOf(v, u1)), m2 = unit(crossOf(v, u2));
    const gp_XYZ was = n1 + n2;
    if (m1.Dot(was) <= 0 || m2.Dot(was) <= 0) return false;
    if (m1.Dot(m2) < n1.Dot(n2) - 0.05) return false;
    t[t1] = u1;
    t[t2] = u2;
    drop(at[b], t1);
    at[d].push_back(t1);
    drop(at[a], t2);
    at[c].push_back(t2);
    return true;
  }

  // Every edge there is, once.
  void edges(std::vector<EdgeKey>& out) const {
    out.clear();
    for (std::size_t i = 0; i < t.size(); ++i) {
      if (!live[i]) continue;
      for (int k = 0; k < 3; ++k) out.push_back(keyOf(t[i][k], t[i][(k + 1) % 3]));
    }
    std::sort(out.begin(), out.end());
    out.erase(std::unique(out.begin(), out.end()), out.end());
  }
};

// How far a point is from a set of planes, all at once: the sum of the
// squares of its distances from them is a quadratic in the point, and the
// quadratics of two sets add (Garland and Heckbert).
struct Quadric {
  double a2 = 0, ab = 0, ac = 0, ad = 0, b2 = 0, bc = 0, bd = 0, c2 = 0, cd = 0, d2 = 0;
  void plane(const gp_XYZ& n, double d, double w) {
    a2 += w * n.X() * n.X(); ab += w * n.X() * n.Y(); ac += w * n.X() * n.Z(); ad += w * n.X() * d;
    b2 += w * n.Y() * n.Y(); bc += w * n.Y() * n.Z(); bd += w * n.Y() * d;
    c2 += w * n.Z() * n.Z(); cd += w * n.Z() * d;
    d2 += w * d * d;
  }
  void add(const Quadric& o) {
    a2 += o.a2; ab += o.ab; ac += o.ac; ad += o.ad; b2 += o.b2;
    bc += o.bc; bd += o.bd; c2 += o.c2; cd += o.cd; d2 += o.d2;
  }
  double at(const gp_XYZ& p) const {
    const double x = p.X(), y = p.Y(), z = p.Z();
    return a2 * x * x + 2 * ab * x * y + 2 * ac * x * z + 2 * ad * x + b2 * y * y + 2 * bc * y * z + 2 * bd * y +
           c2 * z * z + 2 * cd * z + d2;
  }
  // The point nearest all the planes -- when they pin one down. On a flat
  // stretch, or along a straight crease, they do not.
  bool lowest(gp_XYZ& p) const {
    const double det = a2 * (b2 * c2 - bc * bc) - ab * (ab * c2 - bc * ac) + ac * (ab * bc - b2 * ac);
    const double size = a2 + b2 + c2;
    if (std::fabs(det) <= 1e-9 * size * size * size) return false;
    const double rx = -ad, ry = -bd, rz = -cd;
    p.SetCoord((rx * (b2 * c2 - bc * bc) - ab * (ry * c2 - bc * rz) + ac * (ry * bc - b2 * rz)) / det,
               (a2 * (ry * c2 - bc * rz) - rx * (ab * c2 - bc * ac) + ac * (ab * rz - ry * ac)) / det,
               (a2 * (b2 * rz - ry * bc) - ab * (ab * rz - ry * ac) + rx * (ab * bc - b2 * ac)) / det);
    return true;
  }
};

// A point for the middle of every edge, and every triangle made four. The
// map says which point each edge got, for a caller that means to move them.
std::unordered_map<EdgeKey, int> quarter(TriMesh& m) {
  const bool g = m.grouped();
  std::unordered_map<EdgeKey, int> mid;
  mid.reserve(m.t.size() * 2);
  auto midOf = [&](int a, int b) {
    const auto made = mid.try_emplace(keyOf(a, b), int(m.v.size()));
    if (made.second) m.v.push_back((m.v[a] + m.v[b]) / 2);
    return made.first->second;
  };
  std::vector<Tri> t;
  std::vector<int> group;
  t.reserve(m.t.size() * 4);
  for (std::size_t i = 0; i < m.t.size(); ++i) {
    const Tri s = m.t[i];
    if (collapsed(s)) continue;
    const int ab = midOf(s[0], s[1]), bc = midOf(s[1], s[2]), ca = midOf(s[2], s[0]);
    t.push_back({s[0], ab, ca});
    t.push_back({ab, s[1], bc});
    t.push_back({ca, bc, s[2]});
    t.push_back({ab, bc, ca});
    if (g) group.insert(group.end(), 4, m.group[i]);
  }
  m.t.swap(t);
  m.group.swap(group);
  return mid;
}

}  // namespace

int reduce(TriMesh& m, const ReduceOptions& o) {
  const int start = int(m.t.size());
  const bool counted = o.triangles > 0 || o.ratio > 0;
  if (start == 0 || (!counted && o.deviation <= 0)) return start;
  const int target = o.triangles > 0 ? o.triangles : (o.ratio > 0 ? int(std::ceil(o.ratio * start)) : 0);
  if (counted && target >= start) return start;

  // Worked about its own middle: the quadratics hold squares of coordinates,
  // and a part far from the origin would lose its shape in their rounding.
  gp_XYZ lo, hi;
  boxOf(m.v, lo, hi);
  const gp_XYZ middle = (lo + hi) / 2;
  Work w(m, o.creaseDeg);
  for (gp_XYZ& p : w.v) p -= middle;

  std::vector<Quadric> q(w.v.size());
  for (std::size_t i = 0; i < w.t.size(); ++i) {
    if (!w.live[i]) continue;
    const gp_XYZ n = unit(crossOf(w.v, w.t[i]));
    if (n.SquareModulus() == 0) continue;
    for (int p : w.t[i]) q[p].plane(n, -n.Dot(w.v[p]), 1);
  }
  // A sharp edge is fenced: a plane through it, square to each triangle
  // beside it, and weighted so that leaving the fence costs far more than
  // moving along it.
  std::vector<EdgeKey> fenced(w.sharp.begin(), w.sharp.end());
  std::sort(fenced.begin(), fenced.end());
  std::vector<int> shared;
  for (EdgeKey k : fenced) {
    const int a = lowOf(k), b = highOf(k);
    w.on(a, b, shared);
    for (int i : shared) {
      const gp_XYZ fence = unit((w.v[b] - w.v[a]).Crossed(crossOf(w.v, w.t[i])));
      if (fence.SquareModulus() == 0) continue;
      q[a].plane(fence, -fence.Dot(w.v[a]), 100);
      q[b].plane(fence, -fence.Dot(w.v[a]), 100);
    }
  }

  struct Fold {
    double   cost;
    int      a, b;
    unsigned sa, sb;      // what a and b were when this was worked out
    bool operator>(const Fold& other) const { return cost > other.cost; }
  };
  std::priority_queue<Fold, std::vector<Fold>, std::greater<Fold>> cheapest;
  std::vector<unsigned> stamp(w.v.size(), 0);
  auto weigh = [&](int a, int b, int& keep, int& gone, gp_XYZ& place, double& cost) {
    bool freely = false;
    if (!w.plan(a, b, keep, gone, freely)) return false;
    Quadric both = q[a];
    both.add(q[b]);
    place = w.v[keep];
    if (freely) {
      const gp_XYZ half = (w.v[a] + w.v[b]) / 2;
      gp_XYZ best;
      if (both.lowest(best) && (best - half).Modulus() <= 2 * (w.v[a] - w.v[b]).Modulus()) {
        place = best;
      } else {
        place = half;
        if (both.at(w.v[a]) < both.at(place)) place = w.v[a];
        if (both.at(w.v[b]) < both.at(place)) place = w.v[b];
      }
    }
    cost = std::max(0.0, both.at(place));
    return true;
  };
  auto offer = [&](int a, int b) {
    int keep = 0, gone = 0;
    gp_XYZ place;
    double cost = 0;
    if (weigh(a, b, keep, gone, place, cost)) cheapest.push({cost, a, b, stamp[a], stamp[b]});
  };
  std::vector<EdgeKey> all;
  w.edges(all);
  for (EdgeKey k : all) offer(lowOf(k), highOf(k));

  // The cost of a fold is a sum of squared distances, so its root is no less
  // than the furthest the surface moves.
  const double limit = o.deviation > 0 ? o.deviation * o.deviation : -1;
  std::vector<int> nb;
  while (!cheapest.empty() && w.count > target) {
    const Fold f = cheapest.top();
    cheapest.pop();
    // Either end has changed since: this fold was weighed for a different edge.
    if (stamp[f.a] != f.sa || stamp[f.b] != f.sb || w.at[f.a].empty() || w.at[f.b].empty()) continue;
    if (limit >= 0 && f.cost > limit) break;
    int keep = 0, gone = 0;
    gp_XYZ place;
    double cost = 0;
    if (!weigh(f.a, f.b, keep, gone, place, cost) || !w.canFold(keep, gone, place)) continue;
    w.fold(keep, gone, place);
    q[keep].add(q[gone]);
    ++stamp[keep];
    ++stamp[gone];
    w.around(keep, nb);
    for (int x : nb) offer(keep, x);
  }

  for (gp_XYZ& p : w.v) p += middle;
  w.into(m);
  return int(m.t.size());
}

void smooth(TriMesh& m, int passes, double in, double out, bool holdOpenEdges, const std::vector<int>& onlyGroups) {
  const int n = int(m.v.size());
  if (n == 0 || m.t.empty() || passes <= 0) return;
  // The neighbours of every point, laid end to end.
  std::vector<EdgeKey> edges;
  edges.reserve(m.t.size() * 3);
  for (const Tri& t : m.t) {
    if (collapsed(t)) continue;
    for (int k = 0; k < 3; ++k) edges.push_back(keyOf(t[k], t[(k + 1) % 3]));
  }
  std::sort(edges.begin(), edges.end());
  edges.erase(std::unique(edges.begin(), edges.end()), edges.end());
  std::vector<int> first(std::size_t(n) + 1, 0);
  for (EdgeKey k : edges) {
    ++first[lowOf(k) + 1];
    ++first[highOf(k) + 1];
  }
  for (int i = 0; i < n; ++i) first[i + 1] += first[i];
  std::vector<int> fill(first.begin(), first.end() - 1), nb(edges.size() * 2, 0);
  for (EdgeKey k : edges) {
    nb[fill[lowOf(k)]++] = highOf(k);
    nb[fill[highOf(k)]++] = lowOf(k);
  }
  std::vector<char> held(std::size_t(n), 0);
  if (holdOpenEdges) {
    const Sides s = sidesOf(m);
    for (int h = 0; h < int(s.across.size()); ++h)
      if (s.across[h] < 0 && !collapsed(m.t[h / 3])) held[fromOf(m, h)] = held[toOf(m, h)] = 1;
  }
  // Asked for some face groups only: every point of a triangle outside them
  // is held, which holds the border of the groups with it.
  if (!onlyGroups.empty() && m.grouped()) {
    for (std::size_t i = 0; i < m.t.size(); ++i) {
      if (std::find(onlyGroups.begin(), onlyGroups.end(), m.group[i]) != onlyGroups.end()) continue;
      for (int p : m.t[i]) held[p] = 1;
    }
  }
  std::vector<gp_XYZ> move(std::size_t(n), gp_XYZ(0, 0, 0));
  auto step = [&](double by) {
    for (int i = 0; i < n; ++i) {
      move[i].SetCoord(0, 0, 0);
      if (held[i] || first[i] == first[i + 1]) continue;
      gp_XYZ sum(0, 0, 0);
      for (int k = first[i]; k < first[i + 1]; ++k) sum += m.v[nb[k]];
      move[i] = sum / double(first[i + 1] - first[i]) - m.v[i];
    }
    for (int i = 0; i < n; ++i) m.v[i] += move[i] * by;
  };
  // Towards the middle of its neighbours, which smooths and shrinks; then
  // away from it by a little more, which undoes the shrinking and little of
  // the smoothing.
  for (int p = 0; p < passes; ++p) {
    step(in);
    step(out);
  }
}

void subdivideMidpoint(TriMesh& m, int times) {
  for (int i = 0; i < times; ++i) quarter(m);
}

void subdivideLoop(TriMesh& m, int times) {
  for (int round = 0; round < times; ++round) {
    const int n = int(m.v.size());
    // Every edge with the point across it in each triangle it is an edge of.
    std::vector<std::pair<EdgeKey, int>> all;
    all.reserve(m.t.size() * 3);
    for (const Tri& t : m.t) {
      if (collapsed(t)) continue;
      for (int k = 0; k < 3; ++k) all.emplace_back(keyOf(t[k], t[(k + 1) % 3]), t[(k + 2) % 3]);
    }
    std::sort(all.begin(), all.end());
    std::vector<gp_XYZ> ring(std::size_t(n), gp_XYZ(0, 0, 0)), rim(std::size_t(n), gp_XYZ(0, 0, 0));
    std::vector<int> ringCount(std::size_t(n), 0), rimCount(std::size_t(n), 0);
    std::vector<std::pair<EdgeKey, gp_XYZ>> edgePoint;
    for (std::size_t i = 0; i < all.size();) {
      std::size_t j = i + 1;
      while (j < all.size() && all[j].first == all[i].first) ++j;
      const int a = lowOf(all[i].first), b = highOf(all[i].first);
      ring[a] += m.v[b]; ++ringCount[a];
      ring[b] += m.v[a]; ++ringCount[b];
      if (j - i == 2) {
        // Inside the surface: mostly its own two ends, a little the two
        // points across it.
        edgePoint.emplace_back(all[i].first, (m.v[a] + m.v[b]) * 0.375 +
                                                 (m.v[all[i].second] + m.v[all[i + 1].second]) * 0.125);
      } else {
        // On an open edge (or one too many triangles share): its middle,
        // and its ends are rounded only along the edge.
        rim[a] += m.v[b]; ++rimCount[a];
        rim[b] += m.v[a]; ++rimCount[b];
      }
      i = j;
    }
    std::vector<gp_XYZ> moved(m.v);
    for (int i = 0; i < n; ++i) {
      if (rimCount[i] == 2) moved[i] = m.v[i] * 0.75 + rim[i] * 0.125;
      else if (rimCount[i] == 0 && ringCount[i] > 2) {
        const double beta = ringCount[i] == 3 ? 3.0 / 16 : 3.0 / (8.0 * ringCount[i]);
        moved[i] = m.v[i] * (1 - ringCount[i] * beta) + ring[i] * beta;
      }
    }
    const std::unordered_map<EdgeKey, int> mid = quarter(m);
    for (const auto& e : edgePoint) {
      const auto it = mid.find(e.first);
      if (it != mid.end()) m.v[it->second] = e.second;
    }
    for (int i = 0; i < n; ++i) m.v[i] = moved[i];
  }
}

int splitLong(TriMesh& m, double longest) {
  if (m.t.empty() || longest <= 0) return int(m.t.size());
  // (No edge is treated as sharp here: halving an edge moves nothing.)
  Work w(m, 180);
  std::vector<EdgeKey> edges;
  // Each round halves every edge still too long, so twenty rounds deal with
  // an edge a million times the length asked for; the count is there only so
  // that numbers gone wrong cannot keep this going for ever.
  for (int round = 0; round < 20; ++round) {
    bool any = false;
    w.edges(edges);
    for (EdgeKey k : edges)
      if ((w.v[lowOf(k)] - w.v[highOf(k)]).Modulus() > longest) {
        w.split(lowOf(k), highOf(k));
        any = true;
      }
    if (!any) break;
  }
  w.into(m);
  return int(m.t.size());
}

void remesh(TriMesh& m, double edge, int passes, double sharpDeg) {
  if (m.t.empty() || edge <= 0) return;
  Work w(m, sharpDeg);
  const double longest = edge * 4 / 3, shortest = edge * 4 / 5;
  std::vector<EdgeKey> edges;
  std::vector<int> nb, shared;
  auto apart = [&](int a, int b) { return (w.v[a] - w.v[b]).Modulus(); };
  for (int pass = 0; pass < passes; ++pass) {
    // Long edges halved, and the halves halved, until none is long.
    for (int round = 0; round < 12; ++round) {
      bool any = false;
      w.edges(edges);
      for (EdgeKey k : edges)
        if (apart(lowOf(k), highOf(k)) > longest) {
          w.split(lowOf(k), highOf(k));
          any = true;
        }
      if (!any) break;
    }
    // Short edges folded up -- unless that would make a long one.
    w.edges(edges);
    for (EdgeKey k : edges) {
      const int a = lowOf(k), b = highOf(k);
      if (w.at[a].empty() || w.at[b].empty()) continue;
      w.on(a, b, shared);
      if (shared.empty() || apart(a, b) >= shortest) continue;
      int keep = 0, gone = 0;
      bool freely = false;
      if (!w.plan(a, b, keep, gone, freely)) continue;
      const gp_XYZ place = freely ? (w.v[a] + w.v[b]) / 2 : w.v[keep];
      bool stretched = false;
      for (int end : {keep, gone}) {
        w.around(end, nb);
        for (int x : nb)
          if (x != keep && x != gone && (w.v[x] - place).Modulus() > longest) stretched = true;
      }
      if (stretched || !w.canFold(keep, gone, place)) continue;
      w.fold(keep, gone, place);
    }
    // Edges swapped where that brings the number of edges at the four points
    // round one nearer to six (four on an open edge), which is what triangles
    // of one size have.
    w.edges(edges);
    for (EdgeKey k : edges) {
      const int a = lowOf(k), b = highOf(k);
      if (w.isSharp(a, b)) continue;
      w.on(a, b, shared);
      if (shared.size() != 2) continue;
      const int c = w.thirdOf(shared[0], a, b), d = w.thirdOf(shared[1], a, b);
      if (c < 0 || d < 0 || c == d) continue;
      auto off = [&](int p, int change) {
        w.around(p, nb);
        const int have = int(nb.size());
        const int want = have != int(w.at[p].size()) ? 4 : 6;
        return std::abs(have + change - want);
      };
      const int before = off(a, 0) + off(b, 0) + off(c, 0) + off(d, 0);
      const int after = off(a, -1) + off(b, -1) + off(c, 1) + off(d, 1);
      if (after < before) w.swapEdge(a, b);
    }
    // Each free point eased to the middle of its neighbours, and put back on
    // the flat it was on: it moves along the surface and not off it.
    for (int p = 0; p < int(w.v.size()); ++p) {
      if (w.at[p].empty() || w.rank(p) != 0) continue;
      w.around(p, nb);
      gp_XYZ c(0, 0, 0);
      for (int x : nb) c += w.v[x];
      c /= double(nb.size());
      const gp_XYZ n = unit(w.normalAt(p));
      const gp_XYZ place = c + n * (w.v[p] - c).Dot(n);
      bool sound = true;
      for (int i : w.at[p]) {
        gp_XYZ q[3];
        for (int k = 0; k < 3; ++k) q[k] = w.t[i][k] == p ? place : w.v[w.t[i][k]];
        if ((q[1] - q[0]).Crossed(q[2] - q[0]).Dot(crossOf(w.v, w.t[i])) <= 0) sound = false;
      }
      if (sound) w.v[p] = place;
    }
  }
  w.into(m);
}

void transform(TriMesh& m, const gp_Trsf& by) {
  for (gp_XYZ& p : m.v) by.Transforms(p);
  // A mirror turns every triangle to face inward.
  if (by.IsNegative()) reverse(m);
}

void scale(TriMesh& m, double sx, double sy, double sz, const gp_XYZ& about) {
  for (gp_XYZ& p : m.v)
    p.SetCoord(about.X() + (p.X() - about.X()) * sx, about.Y() + (p.Y() - about.Y()) * sy,
               about.Z() + (p.Z() - about.Z()) * sz);
  if (sx * sy * sz < 0) reverse(m);
}

void reverse(TriMesh& m) {
  for (Tri& t : m.t) std::swap(t[1], t[2]);
}

int reverseTriangles(TriMesh& m, const std::vector<int>& triangles) {
  const std::vector<char> in = marked(m, triangles);
  int turned = 0;
  for (std::size_t i = 0; i < m.t.size(); ++i)
    if (in[i]) {
      std::swap(m.t[i][1], m.t[i][2]);
      ++turned;
    }
  return turned;
}

bool alignTo(const TriMesh& m, int group, const gp_Pln& onto, bool flip, gp_Trsf& by, std::string* why) {
  by = gp_Trsf();
  // Where the face is and which way it looks: its triangles' middles and
  // normals, each counted by its area.
  gp_XYZ sum(0, 0, 0), middle(0, 0, 0);
  double weight = 0;
  for (int i : trianglesOf(m, group)) {
    const gp_XYZ c = crossOf(m.v, m.t[i]);
    const double w = c.Modulus();
    sum += c;
    middle += (m.v[m.t[i][0]] + m.v[m.t[i][1]] + m.v[m.t[i][2]]) * (w / 3);
    weight += w;
  }
  if (weight <= 0) {
    say(why, "No such face");
    return false;
  }
  // A group that closes on itself looks every way at once, and no way.
  if (sum.Modulus() <= 1e-9 * weight) {
    say(why, "Face has no direction");
    return false;
  }
  middle /= weight;
  const gp_Ax3& ax = onto.Position();
  const gp_XYZ n = ax.Direction().XYZ(), from = unit(sum), to = flip ? n : n.Reversed();
  const gp_XYZ axis = from.Crossed(to);
  gp_Trsf spin;
  if (axis.Modulus() > 1e-12) {
    // About the line square to both, by the angle between them: the shortest
    // turn there is from the one to the other.
    spin.SetRotation(gp_Ax1(gp_Pnt(middle), gp_Dir(axis)), std::atan2(axis.Modulus(), from.Dot(to)));
  } else if (from.Dot(to) < 0) {
    // Straight the wrong way: every line in the plane would do as the one to
    // turn about, so it is the plane's own X, which the caller chose.
    spin.SetRotation(gp_Ax1(gp_Pnt(middle), ax.XDirection()), M_PI);
  }
  // The middle of the face has not moved in the turning. Along the normal it
  // is this far in front of the plane, and goes back by that.
  gp_Trsf slide;
  slide.SetTranslation(gp_Vec(n * -(middle - ax.Location().XYZ()).Dot(n)));
  by = slide * spin;
  return true;
}

TriMesh join(const std::vector<TriMesh>& parts) {
  TriMesh out;
  bool groups = false;
  for (const TriMesh& p : parts) groups = groups || p.grouped();
  int next = 0;
  for (const TriMesh& p : parts) {
    const int base = int(out.v.size());
    out.v.insert(out.v.end(), p.v.begin(), p.v.end());
    for (const Tri& t : p.t) out.t.push_back({t[0] + base, t[1] + base, t[2] + base});
    if (!groups || p.t.empty()) continue;
    // Each part's groups after the last part's, so that no two parts share one.
    if (p.grouped()) {
      const auto ends = std::minmax_element(p.group.begin(), p.group.end());
      for (int g : p.group) out.group.push_back(next + g - *ends.first);
      next += *ends.second - *ends.first + 1;
    } else {
      out.group.insert(out.group.end(), p.t.size(), next);
      ++next;
    }
  }
  return out;
}

std::vector<TriMesh> separate(const TriMesh& m) {
  std::vector<TriMesh> out;
  if (m.t.empty()) return out;
  const Sides s = sidesOf(m);
  const bool g = m.grouped();
  out.resize(std::size_t(s.pieces));
  for (std::size_t i = 0; i < m.t.size(); ++i) {
    if (s.piece[i] < 0) continue;
    TriMesh& part = out[s.piece[i]];
    part.t.push_back(m.t[i]);
    if (g) part.group.push_back(m.group[i]);
  }
  struct Placed {
    gp_XYZ  lo;
    TriMesh mesh;
  };
  std::vector<Placed> placed;
  // Each piece takes its own points with it. (Two pieces that touch at a
  // point both get it: `owner` says which piece a point was last numbered for.)
  std::vector<int> owner(m.v.size(), -1), number(m.v.size(), 0);
  for (std::size_t c = 0; c < out.size(); ++c) {
    TriMesh& part = out[c];
    for (Tri& t : part.t)
      for (int& p : t) {
        if (owner[p] != int(c)) {
          owner[p] = int(c);
          number[p] = int(part.v.size());
          part.v.push_back(m.v[p]);
        }
        p = number[p];
      }
    gp_XYZ lo, hi;
    boxOf(part.v, lo, hi);
    placed.push_back({lo, std::move(part)});
  }
  // In the order of where they are, not of which triangle the file happened
  // to list first.
  std::stable_sort(placed.begin(), placed.end(), [](const Placed& a, const Placed& b) {
    if (a.lo.X() != b.lo.X()) return a.lo.X() < b.lo.X();
    if (a.lo.Y() != b.lo.Y()) return a.lo.Y() < b.lo.Y();
    return a.lo.Z() < b.lo.Z();
  });
  out.clear();
  for (Placed& p : placed) out.push_back(std::move(p.mesh));
  return out;
}

std::vector<TriMesh> separateGroups(const TriMesh& m) {
  std::vector<TriMesh> out;
  if (m.t.empty()) return out;
  if (!m.grouped()) {
    out.push_back(m);
    return out;
  }
  // By number, lowest first: the numbers are the caller's own names for the
  // groups, and the one order that is the same every time.
  std::vector<int> numbers = m.group;
  std::sort(numbers.begin(), numbers.end());
  numbers.erase(std::unique(numbers.begin(), numbers.end()), numbers.end());
  for (int number : numbers) {
    TriMesh part;
    for (std::size_t i = 0; i < m.t.size(); ++i) {
      if (m.group[i] != number) continue;
      part.t.push_back(m.t[i]);
      part.group.push_back(number);
    }
    // All the points to begin with, and then only those it uses.
    part.v = m.v;
    dropUnused(part);
    out.push_back(std::move(part));
  }
  return out;
}

namespace {

// What of `m` lies behind the plane through `o` whose normal is `n` (`x` is
// any direction in the plane), the cut covered or not.
TriMesh behindPlane(const TriMesh& m, const gp_XYZ& o, const gp_XYZ& n, const gp_XYZ& x, bool cap) {
  TriMesh out;
  const bool g = m.grouped();
  const int nv = int(m.v.size());
  // A point this near the plane is on it. Without that, a plane through a
  // row of points cuts slivers off some and not others.
  const double eps = 1e-9 * std::max(sizeOf(m), 1e-30);
  std::vector<double> d(std::size_t(nv), 0);
  std::vector<signed char> side(std::size_t(nv), 0);
  std::vector<char> onPlane(std::size_t(nv), 0);
  for (int i = 0; i < nv; ++i) {
    d[i] = (m.v[i] - o).Dot(n);
    side[i] = d[i] > eps ? 1 : (d[i] < -eps ? -1 : 0);
    onPlane[i] = side[i] == 0;
  }
  out.v = m.v;
  // Where an edge goes through the plane: one point for the edge, whichever
  // of its triangles asks, so that the cut has no gaps in it.
  std::unordered_map<EdgeKey, int> cutAt;
  auto cutOf = [&](int a, int b) {
    const auto made = cutAt.try_emplace(keyOf(a, b), int(out.v.size()));
    if (made.second) {
      const int p = std::min(a, b), q = std::max(a, b);
      out.v.push_back(m.v[p] + (m.v[q] - m.v[p]) * (d[p] / (d[p] - d[q])));
      onPlane.push_back(1);
    }
    return made.first->second;
  };
  auto add = [&](const Tri& t, std::size_t from) {
    if (collapsed(t)) return;
    out.t.push_back(t);
    if (g) out.group.push_back(m.group[from]);
  };
  for (std::size_t i = 0; i < m.t.size(); ++i) {
    const Tri& t = m.t[i];
    if (collapsed(t)) continue;
    const bool front = side[t[0]] > 0 || side[t[1]] > 0 || side[t[2]] > 0;
    const bool back = side[t[0]] < 0 || side[t[1]] < 0 || side[t[2]] < 0;
    if (!front) {
      // Wholly behind -- or lying in the plane, and then it is kept only if
      // it faces forward: that makes it the top of what is behind, where one
      // facing backward is the bottom of what is in front.
      if (back || crossOf(m.v, t).Dot(n) > 0) add(t, i);
      continue;
    }
    if (!back) continue;
    int corner[4], count = 0;
    for (int k = 0; k < 3; ++k) {
      const int a = t[k], b = t[(k + 1) % 3];
      if (side[a] <= 0) corner[count++] = a;
      if (side[a] * side[b] < 0) corner[count++] = cutOf(a, b);
    }
    for (int k = 1; k + 1 < count; ++k) add({corner[0], corner[k], corner[k + 1]}, i);
  }

  if (cap && !out.t.empty()) {
    // The cut is the edges lying in the plane with a triangle on one side
    // only -- other than those that were open before any cutting.
    std::unordered_set<EdgeKey> wasOpen;
    {
      const Sides s = sidesOf(m);
      for (int h = 0; h < int(s.lone.size()); ++h)
        if (s.lone[h] && side[fromOf(m, h)] == 0 && side[toOf(m, h)] == 0) wasOpen.insert(keyOf(fromOf(m, h), toOf(m, h)));
    }
    std::unordered_map<EdgeKey, int> uses;
    for (const Tri& t : out.t)
      for (int k = 0; k < 3; ++k)
        if (onPlane[t[k]] && onPlane[t[(k + 1) % 3]]) ++uses[keyOf(t[k], t[(k + 1) % 3])];
    std::vector<std::pair<int, int>> segs;
    std::unordered_map<int, std::vector<std::size_t>> leaving;
    for (const Tri& t : out.t)
      for (int k = 0; k < 3; ++k) {
        const int a = t[k], b = t[(k + 1) % 3];
        if (!onPlane[a] || !onPlane[b]) continue;
        const EdgeKey key = keyOf(a, b);
        if (uses[key] != 1 || wasOpen.count(key)) continue;
        leaving[a].push_back(segs.size());
        segs.emplace_back(a, b);
      }
    // Followed round into closed runs. A run that comes back to a point it
    // has already passed has closed a loop there: that loop is taken off and
    // the run goes on, so that two outlines touching at a point stay two.
    std::vector<std::vector<int>> loops;
    std::vector<char> used(segs.size(), 0);
    for (std::size_t first = 0; first < segs.size(); ++first) {
      if (used[first]) continue;
      std::vector<int> path{segs[first].first};
      std::unordered_map<int, int> place{{segs[first].first, 0}};
      std::size_t cur = first;
      for (;;) {
        used[cur] = 1;
        const int q = segs[cur].second;
        const auto seen = place.find(q);
        if (seen != place.end()) {
          const std::size_t k = std::size_t(seen->second);
          loops.emplace_back(path.begin() + std::ptrdiff_t(k), path.end());
          for (std::size_t j = k + 1; j < path.size(); ++j) place.erase(path[j]);
          path.resize(k + 1);
        } else {
          place[q] = int(path.size());
          path.push_back(q);
        }
        bool more = false;
        const auto onward = leaving.find(q);
        if (onward != leaving.end())
          for (std::size_t s : onward->second)
            if (!used[s]) {
              cur = s;
              more = true;
              break;
            }
        if (!more) break;
      }
    }
    // The cover runs the other way round from the triangles it closes, which
    // seen from the normal's side is counter-clockwise round material and
    // clockwise round a hole through it.
    const gp_XYZ y = n.Crossed(x);
    std::vector<P2> p(out.v.size(), P2{0, 0});
    double x0 = 0, x1 = 0, y0 = 0, y1 = 0;
    bool any = false;
    for (std::vector<int>& loop : loops) {
      std::reverse(loop.begin(), loop.end());
      for (int i : loop) {
        p[i] = {(out.v[i] - o).Dot(x), (out.v[i] - o).Dot(y)};
        x0 = any ? std::min(x0, p[i][0]) : p[i][0];
        x1 = any ? std::max(x1, p[i][0]) : p[i][0];
        y0 = any ? std::min(y0, p[i][1]) : p[i][1];
        y1 = any ? std::max(y1, p[i][1]) : p[i][1];
        any = true;
      }
    }
    const double tiny = 1e-12 * ((x1 - x0) * (x1 - x0) + (y1 - y0) * (y1 - y0));
    std::vector<std::size_t> outers, holes;
    std::vector<double> area(loops.size(), 0);
    for (std::size_t i = 0; i < loops.size(); ++i) {
      if (loops[i].size() < 3) continue;
      area[i] = twiceArea(p, loops[i]);
      if (area[i] > tiny) outers.push_back(i);
      else if (area[i] < -tiny) holes.push_back(i);
    }
    std::vector<std::vector<std::vector<int>>> holesOf(loops.size());
    std::vector<std::size_t> strays;
    for (std::size_t h : holes) {
      // A hole belongs to the smallest outline it is inside.
      std::size_t host = loops.size();
      for (std::size_t c : outers)
        if (inRing(p, loops[c], p[loops[h][0]]) && (host == loops.size() || area[c] < area[host])) host = c;
      if (host == loops.size()) strays.push_back(h);
      else holesOf[host].push_back(loops[h]);
    }
    int group = 0;
    if (g) group = 1 + *std::max_element(m.group.begin(), m.group.end());
    std::vector<Tri> made;
    for (std::size_t c : outers) {
      made.clear();
      triangulate(p, loops[c], holesOf[c], made);
      for (const Tri& t : made) {
        out.t.push_back(t);
        if (g) out.group.push_back(group);
      }
    }
    // A clockwise outline inside nothing: the mesh is inside out there. It
    // is covered all the same, facing the way its neighbours do.
    for (std::size_t h : strays) {
      std::vector<int> turned(loops[h].rbegin(), loops[h].rend());
      made.clear();
      triangulate(p, turned, {}, made);
      for (const Tri& t : made) {
        out.t.push_back({t[0], t[2], t[1]});
        if (g) out.group.push_back(group);
      }
    }
  }
  dropUnused(out);
  return out;
}

struct Circle2 {
  double cx = 0, cy = 0, r = 0;
};

// The circle that goes best through points i to j: the least squares of
// x^2 + y^2 + D x + E y + F over them, which is three plain equations.
bool circleThrough(const std::vector<P2>& q, std::size_t i, std::size_t j, Circle2& c) {
  const double ox = q[i][0], oy = q[i][1], n = double(j - i + 1);
  double sx = 0, sy = 0, sxx = 0, syy = 0, sxy = 0, sxz = 0, syz = 0, sz = 0;
  for (std::size_t k = i; k <= j; ++k) {
    const double x = q[k][0] - ox, y = q[k][1] - oy, z = x * x + y * y;
    sx += x; sy += y; sxx += x * x; syy += y * y; sxy += x * y;
    sxz += x * z; syz += y * z; sz += z;
  }
  const double det = sxx * (syy * n - sy * sy) - sxy * (sxy * n - sy * sx) + sx * (sxy * sy - syy * sx);
  if (std::fabs(det) <= 1e-12 * (sxx + syy) * (sxx + syy) * n) return false;      // the points are in a line
  const double rx = -sxz, ry = -syz, rz = -sz;
  const double D = (rx * (syy * n - sy * sy) - sxy * (ry * n - sy * rz) + sx * (ry * sy - syy * rz)) / det;
  const double E = (sxx * (ry * n - sy * rz) - rx * (sxy * n - sy * sx) + sx * (sxy * rz - ry * sx)) / det;
  const double F = (sxx * (syy * rz - ry * sy) - sxy * (sxy * rz - ry * sx) + rx * (sxy * sy - syy * sx)) / det;
  const double r2 = D * D / 4 + E * E / 4 - F;
  if (r2 <= 0) return false;
  c.cx = ox - D / 2;
  c.cy = oy - E / 2;
  c.r = std::sqrt(r2);
  return true;
}

// Do points i to j lie on the circle, and go round it steadily -- all one
// way, in steps of under forty degrees? Corners far apart on a circle are
// corners, not a curve. `sweep` receives how far round they go in all.
bool steady(const std::vector<P2>& q, std::size_t i, std::size_t j, const Circle2& c, double within, double& sweep) {
  sweep = 0;
  for (std::size_t k = i; k <= j; ++k)
    if (std::fabs(std::hypot(q[k][0] - c.cx, q[k][1] - c.cy) - c.r) > within) return false;
  for (std::size_t k = i; k < j; ++k) {
    const double ax = q[k][0] - c.cx, ay = q[k][1] - c.cy, bx = q[k + 1][0] - c.cx, by = q[k + 1][1] - c.cy;
    const double step = std::atan2(ax * by - ay * bx, ax * bx + ay * by);
    if (step == 0) continue;
    if (std::fabs(step) > 40 * M_PI / 180) return false;
    if (sweep != 0 && (step > 0) != (sweep > 0)) return false;
    sweep += step;
  }
  return true;
}

// An arc over points i to j that starts and ends exactly on the two end
// points: the best circle's centre, moved onto the line of points as far
// from one end as from the other.
bool arcOver(const std::vector<P2>& q, std::size_t i, std::size_t j, double within, Circle2& c, double& sweep) {
  Circle2 loose;
  if (j < i + 3 || !circleThrough(q, i, j, loose)) return false;
  const double mx = (q[i][0] + q[j][0]) / 2, my = (q[i][1] + q[j][1]) / 2;
  const double dx = q[j][0] - q[i][0], dy = q[j][1] - q[i][1], chord = std::hypot(dx, dy);
  if (chord <= within) return false;
  const double px = -dy / chord, py = dx / chord;
  const double along = (loose.cx - mx) * px + (loose.cy - my) * py;
  c.cx = mx + along * px;
  c.cy = my + along * py;
  c.r = std::hypot(q[i][0] - c.cx, q[i][1] - c.cy);
  if (c.r <= within || !steady(q, i, j, c, within, sweep)) return false;
  return std::fabs(sweep) < 2 * M_PI * 0.98;
}

bool lineOver(const std::vector<P2>& q, std::size_t i, std::size_t j, double within) {
  const double dx = q[j][0] - q[i][0], dy = q[j][1] - q[i][1], len = std::hypot(dx, dy);
  for (std::size_t k = i + 1; k < j; ++k) {
    const double ex = q[k][0] - q[i][0], ey = q[k][1] - q[i][1];
    if ((len > 0 ? std::fabs(ex * dy - ey * dx) / len : std::hypot(ex, ey)) > within) return false;
  }
  return true;
}

}  // namespace

TriMesh cutByPlane(const TriMesh& m, const gp_Pln& plane, bool cap) {
  const gp_Ax3& ax = plane.Position();
  return behindPlane(m, ax.Location().XYZ(), ax.Direction().XYZ(), ax.XDirection().XYZ(), cap);
}

void splitByPlane(const TriMesh& m, const gp_Pln& plane, bool cap, TriMesh& behind, TriMesh& inFront) {
  const gp_Ax3& ax = plane.Position();
  const gp_XYZ o = ax.Location().XYZ(), n = ax.Direction().XYZ(), x = ax.XDirection().XYZ();
  behind = behindPlane(m, o, n, x, cap);
  inFront = behindPlane(m, o, n.Reversed(), x, cap);
}

TriMesh scoreByPlane(const TriMesh& m, const gp_Pln& plane) {
  const gp_Ax3& ax = plane.Position();
  const gp_XYZ o = ax.Location().XYZ(), n = ax.Direction().XYZ();
  TriMesh out;
  out.v = m.v;
  const bool g = m.grouped();
  const int nv = int(m.v.size());
  // The same "on the plane" as the cut that takes a side away, so that the
  // two put their points in the same places.
  const double eps = 1e-9 * std::max(sizeOf(m), 1e-30);
  std::vector<double> d(std::size_t(nv), 0);
  std::vector<signed char> side(std::size_t(nv), 0);
  for (int i = 0; i < nv; ++i) {
    d[i] = (m.v[i] - o).Dot(n);
    side[i] = d[i] > eps ? 1 : (d[i] < -eps ? -1 : 0);
  }
  // One point for an edge, whichever of its triangles asks: the triangles
  // either side of it stay neighbours after both are cut.
  std::unordered_map<EdgeKey, int> cutAt;
  auto cutOf = [&](int a, int b) {
    const auto made = cutAt.try_emplace(keyOf(a, b), int(out.v.size()));
    if (made.second) {
      const int p = std::min(a, b), q = std::max(a, b);
      out.v.push_back(m.v[p] + (m.v[q] - m.v[p]) * (d[p] / (d[p] - d[q])));
    }
    return made.first->second;
  };
  for (std::size_t i = 0; i < m.t.size(); ++i) {
    const Tri& t = m.t[i];
    const bool front = side[t[0]] > 0 || side[t[1]] > 0 || side[t[2]] > 0;
    const bool back = side[t[0]] < 0 || side[t[1]] < 0 || side[t[2]] < 0;
    if (!front || !back) {
      out.t.push_back(t);
      if (g) out.group.push_back(m.group[i]);
      continue;
    }
    // Round the triangle once: the corners behind the plane with the points
    // of the cut are one outline, those in front with the same points the
    // other, and each keeps the way round the triangle had.
    int behind[4], ahead[4], nb = 0, na = 0;
    for (int k = 0; k < 3; ++k) {
      const int a = t[k], b = t[(k + 1) % 3];
      if (side[a] <= 0) behind[nb++] = a;
      if (side[a] >= 0) ahead[na++] = a;
      if (side[a] * side[b] < 0) {
        const int c = cutOf(a, b);
        behind[nb++] = c;
        ahead[na++] = c;
      }
    }
    for (int k = 1; k + 1 < nb; ++k) {
      out.t.push_back({behind[0], behind[k], behind[k + 1]});
      if (g) out.group.push_back(m.group[i]);
    }
    for (int k = 1; k + 1 < na; ++k) {
      out.t.push_back({ahead[0], ahead[k], ahead[k + 1]});
      if (g) out.group.push_back(m.group[i]);
    }
  }
  return out;
}

TriMesh thicken(const TriMesh& m, double thickness) {
  if (m.t.empty() || thickness == 0) return m;
  const int nv = int(m.v.size());
  const bool g = m.grouped();
  // The way each point goes: the mean of the normals of the triangles at it,
  // each counted by the angle it has there -- so that a face cut into two
  // triangles at a corner counts once, like its neighbours, not twice.
  std::vector<gp_XYZ> way(std::size_t(nv), gp_XYZ(0, 0, 0));
  for (const Tri& t : m.t) {
    if (flatless(m.v, t)) continue;
    const gp_XYZ n = unit(crossOf(m.v, t));
    for (int k = 0; k < 3; ++k) {
      const gp_XYZ a = unit(m.v[t[(k + 1) % 3]] - m.v[t[k]]), b = unit(m.v[t[(k + 2) % 3]] - m.v[t[k]]);
      way[t[k]] += n * std::acos(std::clamp(a.Dot(b), -1.0, 1.0));
    }
  }
  for (gp_XYZ& w : way) w = unit(w);
  // At a corner the mean leans away from every face, and a step of
  // `thickness` along it would leave the skin thinner than asked: the step
  // is lengthened by as much as it leans (within reason, at a knife edge).
  std::vector<double> lean(std::size_t(nv), 0);
  std::vector<int> faces(std::size_t(nv), 0);
  for (const Tri& t : m.t) {
    if (flatless(m.v, t)) continue;
    const gp_XYZ n = unit(crossOf(m.v, t));
    for (int p : t) {
      lean[p] += n.Dot(way[p]);
      ++faces[p];
    }
  }
  TriMesh out;
  out.v = m.v;
  out.v.reserve(std::size_t(nv) * 2);
  for (int i = 0; i < nv; ++i) {
    const double upright = faces[i] ? std::max(lean[i] / faces[i], 0.25) : 1.0;
    out.v.push_back(m.v[i] - way[i] * (thickness / upright));
  }
  // The skin further out keeps its winding; the one further in is turned to
  // face inward. A positive thickness puts the new skin inside the old.
  const int outer = thickness > 0 ? 0 : nv, inner = thickness > 0 ? nv : 0;
  int top = 0;
  if (g) top = 1 + *std::max_element(m.group.begin(), m.group.end());
  for (std::size_t i = 0; i < m.t.size(); ++i) {
    const Tri& t = m.t[i];
    out.t.push_back({t[0] + outer, t[1] + outer, t[2] + outer});
    out.t.push_back({t[0] + inner, t[2] + inner, t[1] + inner});
    if (g) {
      out.group.push_back(m.group[i]);
      out.group.push_back(m.group[i] + top);
    }
  }
  // Along every open edge the two skins are joined by a strip.
  const Sides s = sidesOf(m);
  for (int h = 0; h < int(s.lone.size()); ++h) {
    if (!s.lone[h]) continue;
    const int a = fromOf(m, h), b = toOf(m, h);
    out.t.push_back({b + outer, a + outer, a + inner});
    out.t.push_back({b + outer, a + inner, b + inner});
    if (g) out.group.insert(out.group.end(), 2, 2 * top);
  }
  return out;
}

int groupByAngle(TriMesh& m, double deg) {
  const int n = int(m.t.size());
  m.group.assign(std::size_t(n), -1);
  if (n == 0) return 0;
  const Sides s = sidesOf(m);
  const double flat = std::cos(deg * M_PI / 180);
  std::vector<gp_XYZ> normal(std::size_t(n), gp_XYZ(0, 0, 0));
  for (int i = 0; i < n; ++i) normal[i] = unit(crossOf(m.v, m.t[i]));
  int groups = 0;
  std::vector<int> todo;
  for (int seed = 0; seed < n; ++seed) {
    if (m.group[seed] >= 0) continue;
    m.group[seed] = groups;
    todo.assign(1, seed);
    while (!todo.empty()) {
      const int t = todo.back();
      todo.pop_back();
      for (int k = 0; k < 3; ++k) {
        const int h = 3 * t + k;
        if (!agree(m, s, h)) continue;
        const int u = s.across[h] / 3;
        if (m.group[u] >= 0 || normal[t].Dot(normal[u]) < flat) continue;
        m.group[u] = groups;
        todo.push_back(u);
      }
    }
    ++groups;
  }
  return groups;
}

int deleteGroup(TriMesh& m, int group, bool fill) { return deleteTriangles(m, trianglesOf(m, group), fill); }

int deleteTriangles(TriMesh& m, const std::vector<int>& triangles, bool fill) {
  std::vector<char> keep = marked(m, triangles);
  int gone = 0;
  for (char& k : keep) {
    gone += k;
    k = !k;
  }
  if (!gone) return 0;
  // The edges open before anything is taken out: a hole they bound is not
  // the hole this leaves.
  std::unordered_set<EdgeKey> wasOpen;
  if (fill) {
    const Sides s = sidesOf(m);
    for (int h = 0; h < int(s.lone.size()); ++h)
      if (s.lone[h]) wasOpen.insert(keyOf(fromOf(m, h), toOf(m, h)));
  }
  keepOnly(m, keep);
  if (fill) fillWhere(m, 0, nullptr, &wasOpen);
  dropUnused(m);
  return gone;
}

int makeGroup(TriMesh& m, const std::vector<int>& triangles) {
  const std::vector<char> in = marked(m, triangles);
  if (std::find(in.begin(), in.end(), char(1)) == in.end()) return -1;
  // A mesh with no groups yet is all one group, and the new one the second.
  if (!m.grouped()) m.group.assign(m.t.size(), 0);
  const int number = 1 + *std::max_element(m.group.begin(), m.group.end());
  for (std::size_t i = 0; i < m.t.size(); ++i)
    if (in[i]) m.group[i] = number;
  return number;
}

int combineGroups(TriMesh& m, const std::vector<int>& groups) {
  if (!m.grouped()) return -1;
  // The groups asked for that the mesh has, each once, lowest first.
  std::vector<int> want;
  for (int number : groups)
    if (std::find(m.group.begin(), m.group.end(), number) != m.group.end()) want.push_back(number);
  std::sort(want.begin(), want.end());
  want.erase(std::unique(want.begin(), want.end()), want.end());
  if (want.size() < 2) return -1;
  auto placeOf = [&](int number) {
    const auto it = std::lower_bound(want.begin(), want.end(), number);
    return it != want.end() && *it == number ? int(it - want.begin()) : -1;
  };
  // Two of them are joined when a triangle of the one has a triangle of the
  // other across an edge; all of them have to be joined, through one another
  // if not directly.
  std::vector<int> root(want.size(), 0);
  std::iota(root.begin(), root.end(), 0);
  auto find = [&](int x) {
    while (root[x] != x) x = root[x] = root[root[x]];
    return x;
  };
  const Sides s = sidesOf(m);
  for (int h = 0; h < int(s.across.size()); ++h) {
    if (s.across[h] < 0) continue;
    const int a = placeOf(m.group[h / 3]), b = placeOf(m.group[s.across[h] / 3]);
    if (a < 0 || b < 0 || a == b) continue;
    const int ra = find(a), rb = find(b);
    if (ra != rb) root[std::max(ra, rb)] = std::min(ra, rb);
  }
  for (std::size_t i = 0; i < want.size(); ++i)
    if (find(int(i)) != 0) return -1;
  for (int& number : m.group)
    if (placeOf(number) >= 0) number = want.front();
  return want.front();
}

std::vector<int> trianglesOf(const TriMesh& m, int group) {
  std::vector<int> out;
  if (!m.grouped()) return out;
  for (std::size_t i = 0; i < m.t.size(); ++i)
    if (m.group[i] == group) out.push_back(int(i));
  return out;
}

std::vector<int> connectedTo(const TriMesh& m, const std::vector<int>& picked) {
  std::vector<char> in = marked(m, picked);
  const Sides s = sidesOf(m);
  // Triangles that share edges are of one piece, so it is every triangle of
  // every piece that has a picked one in it.
  std::vector<char> whole(std::size_t(s.pieces), 0);
  for (std::size_t i = 0; i < in.size(); ++i)
    if (in[i] && s.piece[i] >= 0) whole[s.piece[i]] = 1;
  for (std::size_t i = 0; i < in.size(); ++i)
    if (s.piece[i] >= 0 && whole[s.piece[i]]) in[i] = 1;
  return listed(in);
}

std::vector<int> grown(const TriMesh& m, const std::vector<int>& picked) {
  const std::vector<char> in = marked(m, picked);
  std::vector<char> out = in;
  const Sides s = sidesOf(m);
  for (int h = 0; h < int(s.across.size()); ++h)
    if (in[h / 3] && s.across[h] >= 0) out[s.across[h] / 3] = 1;
  return listed(out);
}

std::vector<int> shrunk(const TriMesh& m, const std::vector<int>& picked) {
  const std::vector<char> in = marked(m, picked);
  std::vector<char> out = in;
  const Sides s = sidesOf(m);
  // An open edge of the mesh is not an edge of what is picked: only a
  // neighbour that is there and not picked takes a triangle off.
  for (int h = 0; h < int(s.across.size()); ++h)
    if (in[h / 3] && s.across[h] >= 0 && !in[s.across[h] / 3]) out[h / 3] = 0;
  return listed(out);
}

// ---------------------------------------------------------------- section

std::vector<Outline> section(const TriMesh& m, const gp_Pln& plane) {
  std::vector<Outline> out;
  if (m.t.empty()) return out;
  const gp_Ax3& ax = plane.Position();
  Flat f;
  f.o = ax.Location().XYZ();
  f.x = ax.XDirection().XYZ();
  f.y = ax.YDirection().XYZ();
  f.n = ax.Direction().XYZ();
  const int nv = int(m.v.size());
  const double eps = 1e-9 * std::max(sizeOf(m), 1e-30);
  std::vector<double> d(std::size_t(nv), 0);
  std::vector<signed char> side(std::size_t(nv), 0);
  for (int i = 0; i < nv; ++i) {
    d[i] = (m.v[i] - f.o).Dot(f.n);
    side[i] = d[i] > eps ? 1 : (d[i] < -eps ? -1 : 0);
  }
  // The points of the cut, each known by what it is -- a point of the mesh
  // that lies in the plane, or where an edge goes through it -- so that two
  // triangles meeting there are given the very same point, and the pieces of
  // the cut join up by name and not by nearness.
  std::vector<gp_XYZ> pts;
  std::vector<int> atPoint(std::size_t(nv), -1);
  std::unordered_map<EdgeKey, int> atEdge;
  auto ofPoint = [&](int p) {
    if (atPoint[p] < 0) {
      atPoint[p] = int(pts.size());
      pts.push_back(m.v[p]);
    }
    return atPoint[p];
  };
  auto ofEdge = [&](int a, int b) {
    const auto made = atEdge.try_emplace(keyOf(a, b), int(pts.size()));
    if (made.second) {
      const int p = std::min(a, b), q = std::max(a, b);
      pts.push_back(m.v[p] + (m.v[q] - m.v[p]) * (d[p] / (d[p] - d[q])));
    }
    return made.first->second;
  };
  std::vector<std::pair<int, int>> segs;
  std::unordered_set<EdgeKey> said;
  for (const Tri& t : m.t) {
    if (collapsed(t)) continue;
    int found[3], count = 0, inPlane = 0, above = 0;
    for (int k = 0; k < 3; ++k) {
      const int a = t[k], b = t[(k + 1) % 3];
      if (side[a] == 0) {
        found[count++] = ofPoint(a);
        ++inPlane;
      }
      if (side[a] > 0) ++above;
      if (side[a] * side[b] < 0) found[count++] = ofEdge(a, b);
    }
    if (count != 2 || found[0] == found[1]) continue;
    // An edge lying in the plane is said by the triangle below it, not by
    // the one above as well.
    if (inPlane == 2 && above == 1) continue;
    // Set to run with the material on its left, seen from the normal's side.
    int a = found[0], b = found[1];
    if ((pts[b] - pts[a]).Dot(f.n.Crossed(crossOf(m.v, t))) < 0) std::swap(a, b);
    if (!said.insert(keyOf(a, b)).second) continue;
    segs.emplace_back(a, b);
  }
  // Joined end to end. Runs with a loose end first, from that end; what is
  // left after those is closed.
  std::vector<std::vector<std::size_t>> at(pts.size());
  for (std::size_t i = 0; i < segs.size(); ++i) {
    at[segs[i].first].push_back(i);
    at[segs[i].second].push_back(i);
  }
  std::vector<char> used(segs.size(), 0);
  auto walk = [&](int start) {
    std::vector<int> path{start};
    int cur = start, vote = 0;
    bool closed = false;
    for (;;) {
      std::size_t next = segs.size();
      for (std::size_t s : at[cur])
        if (!used[s]) {
          next = s;
          break;
        }
      if (next == segs.size()) break;
      used[next] = 1;
      const bool forward = segs[next].first == cur;
      vote += forward ? 1 : -1;
      cur = forward ? segs[next].second : segs[next].first;
      if (cur == start) {
        closed = true;
        break;
      }
      path.push_back(cur);
    }
    if (path.size() < 2) return;
    if (vote < 0) std::reverse(path.begin(), path.end());
    Outline o;
    o.closed = closed;
    for (int p : path) {
      o.points.push_back(pts[p]);
      const P2 q = f.to2(pts[p]);
      o.flat.emplace_back(q[0], q[1]);
    }
    out.push_back(std::move(o));
  };
  for (std::size_t p = 0; p < pts.size(); ++p)
    if (at[p].size() == 1 && !used[at[p][0]]) walk(int(p));
  for (std::size_t i = 0; i < segs.size(); ++i)
    if (!used[i]) walk(segs[i].first);
  return out;
}

std::vector<FitPiece> fit(const Outline& o, double within) {
  std::vector<FitPiece> out;
  std::vector<P2> q;
  for (const auto& p : o.flat) q.push_back({p.first, p.second});
  if (q.size() < 2) return out;
  const double tol = std::max(within, 1e-12);
  if (o.closed && q.size() >= 3) {
    const std::size_t n = q.size();
    // All of it one circle?
    Circle2 c;
    double sweep = 0;
    std::vector<P2> round = q;
    round.push_back(q.front());
    if (n >= 8 && circleThrough(q, 0, n - 1, c) && steady(round, 0, n, c, tol, sweep) &&
        std::fabs(std::fabs(sweep) - 2 * M_PI) < 0.01) {
      FitPiece piece;
      piece.kind = FitPiece::Kind::Circle;
      piece.cx = c.cx;
      piece.cy = c.cy;
      piece.r = c.r;
      piece.ccw = sweep > 0;
      out.push_back(piece);
      return out;
    }
    // Otherwise it is cut open at its sharpest corner, so that no line or
    // arc is broken in two by where the counting happens to begin.
    std::size_t start = 0;
    double sharpest = -1;
    for (std::size_t i = 0; i < n; ++i) {
      const P2& a = q[(i + n - 1) % n];
      const P2& b = q[i];
      const P2& e = q[(i + 1) % n];
      const double ux = b[0] - a[0], uy = b[1] - a[1], vx = e[0] - b[0], vy = e[1] - b[1];
      const double bend = std::fabs(std::atan2(ux * vy - uy * vx, ux * vx + uy * vy));
      if (bend > sharpest) {
        sharpest = bend;
        start = i;
      }
    }
    std::rotate(q.begin(), q.begin() + std::ptrdiff_t(start), q.end());
    q.push_back(q.front());
  }
  const std::size_t last = q.size() - 1;
  for (std::size_t i = 0; i < last;) {
    // As far as one straight line will go from here, and as far as one arc
    // will: whichever goes further is the piece.
    std::size_t line = i + 1, arc = i;
    while (line < last && lineOver(q, i, line + 1, tol)) ++line;
    Circle2 c, further;
    double sweep = 0, furtherSweep = 0;
    if (i + 3 <= last && arcOver(q, i, i + 3, tol, c, sweep)) {
      arc = i + 3;
      while (arc < last && arcOver(q, i, arc + 1, tol, further, furtherSweep)) {
        ++arc;
        c = further;
        sweep = furtherSweep;
      }
    }
    FitPiece piece;
    piece.x1 = q[i][0];
    piece.y1 = q[i][1];
    const std::size_t end = arc > line ? arc : line;
    piece.x2 = q[end][0];
    piece.y2 = q[end][1];
    if (arc > line) {
      piece.kind = FitPiece::Kind::Arc;
      piece.cx = c.cx;
      piece.cy = c.cy;
      piece.r = c.r;
      piece.ccw = sweep > 0;
      const double from = std::atan2(piece.y1 - c.cy, piece.x1 - c.cx), to = std::atan2(piece.y2 - c.cy, piece.x2 - c.cx);
      piece.a0 = piece.ccw ? from : to;
      piece.a1 = piece.ccw ? to : from;
    }
    out.push_back(piece);
    i = end;
  }
  return out;
}

// ---------------------------------------------------------- exact shapes

TriMesh fromShape(const TopoDS_Shape& shape, double linear, double angular, std::string* why) {
  TriMesh out;
  if (shape.IsNull()) {
    say(why, "Nothing to mesh");
    return out;
  }
  try {
    IMeshTools_Parameters how;
    how.Deflection = linear > 0 ? linear : 0.1;
    how.Angle = angular > 0 ? angular : 0.5;
    how.InParallel = Standard_True;
    BRepMesh_IncrementalMesh mesher(shape, how, kernelProgress());
    // Told to stop part of the way, the mesher leaves some faces with
    // triangles and some without: half a mesh, which is not to be handed
    // back as if it were the whole of one.
    if (gKernelStop) {
      say(why, "Stopped");
      return out;
    }

    // The faces in the order of where they are: the order the kernel lists
    // them in is not the same from one build of a design to the next, and
    // the groups are numbered by it.
    TopTools_IndexedMapOfShape found;
    TopExp::MapShapes(shape, TopAbs_FACE, found);
    std::vector<TopoDS_Shape> faces;
    for (int i = 1; i <= found.Extent(); ++i) faces.push_back(found(i));
    sortByPlace(faces);

    for (std::size_t f = 0; f < faces.size(); ++f) {
      const TopoDS_Face face = TopoDS::Face(faces[f]);
      TopLoc_Location where;
      const Handle(Poly_Triangulation) tri = BRep_Tool::Triangulation(face, where);
      if (tri.IsNull()) continue;
      const gp_Trsf placed = where.Transformation();
      const int base = int(out.v.size());
      for (int i = 1; i <= tri->NbNodes(); ++i) out.v.push_back(tri->Node(i).Transformed(placed).XYZ());
      // A face used the other way round, or mirrored into place, has its
      // triangles the other way round from its outside.
      const bool turned = (face.Orientation() == TopAbs_REVERSED) != placed.IsNegative();
      for (int i = 1; i <= tri->NbTriangles(); ++i) {
        int a = 0, b = 0, c = 0;
        tri->Triangle(i).Get(a, b, c);
        if (turned) std::swap(b, c);
        out.t.push_back({base + a - 1, base + b - 1, base + c - 1});
        out.group.push_back(int(f));
      }
    }
    if (out.t.empty()) {
      say(why, "Nothing to mesh");
      return TriMesh();
    }
    // Each face brings its own points, those along a shared edge being the
    // same points twice: joined, the faces are neighbours. Where a face
    // comes to a point (the pole of a sphere) joining leaves triangles with
    // two corners the same, which go.
    weld(out, std::min(1e-7, how.Deflection * 1e-3));
    std::vector<char> keep(out.t.size(), 1);
    for (std::size_t i = 0; i < out.t.size(); ++i) keep[i] = !collapsed(out.t[i]);
    keepOnly(out, keep);
    dropUnused(out);
  } catch (const Standard_Failure&) {
    say(why, "Could not be meshed");
    return TriMesh();
  }
  return out;
}

namespace {

struct Named {
  TopoDS_Shape  face;
  std::uint64_t seed;
};

// A group, or the part of one that hangs together, found to lie flat.
struct Plate {
  gp_XYZ o, n;
  int    group = 0, nth = 0;      // which group, and which part of it
  bool   dead = false;            // it could not be made one face after all
};

ShapeResult build(const TriMesh& in, ShapeKind kind, double flatTol, std::vector<Named>* names) {
  ShapeResult r;
  if (in.t.empty()) {
    r.error = "No triangles";
    return r;
  }
  BRep_Builder bb;
  if (kind == ShapeKind::DisplayOnly) {
    // The triangles as they are, hung on a face that has no surface under
    // them. The viewer draws it; nothing else can use it.
    Handle(Poly_Triangulation) tri = new Poly_Triangulation(int(in.v.size()), int(in.t.size()), Standard_False);
    for (std::size_t i = 0; i < in.v.size(); ++i) tri->SetNode(int(i) + 1, gp_Pnt(in.v[i]));
    for (std::size_t i = 0; i < in.t.size(); ++i)
      tri->SetTriangle(int(i) + 1, Poly_Triangle(in.t[i][0] + 1, in.t[i][1] + 1, in.t[i][2] + 1));
    TopoDS_Face face;
    bb.MakeFace(face, tri);
    r.shape = face;
    r.faces = 1;
    return r;
  }

  TriMesh m = in;
  dropDegenerate(m);                     // a triangle with no area is no face
  if (m.t.empty()) {
    r.error = "No triangles";
    return r;
  }
  if (kind == ShapeKind::FlatMerged && !m.grouped()) groupByAngle(m, 0.1);
  const int nt = int(m.t.size()), nv = int(m.v.size());
  const Sides s = sidesOf(m);
  const double size = sizeOf(m);
  const double reach = std::max(flatTol, 0.0) * size;

  // Which triangles make one flat face together: those of one group, joined
  // across edges, all facing one way and all in one plane. -1: not yet
  // looked at.  -2: a face on its own.
  std::vector<int> plateOf(std::size_t(nt), kind == ShapeKind::FlatMerged ? -1 : -2);
  std::vector<Plate> plates;
  if (kind == ShapeKind::FlatMerged) {
    std::unordered_map<int, int> partsOf;
    std::vector<int> part, todo;
    for (int seed = 0; seed < nt; ++seed) {
      if (plateOf[seed] != -1) continue;
      const int id = int(plates.size());
      part.clear();
      todo.assign(1, seed);
      plateOf[seed] = id;
      while (!todo.empty()) {
        const int t = todo.back();
        todo.pop_back();
        part.push_back(t);
        for (int k = 0; k < 3; ++k) {
          const int h = 3 * t + k;
          if (!agree(m, s, h)) continue;
          const int u = s.across[h] / 3;
          if (plateOf[u] != -1 || m.group[u] != m.group[seed]) continue;
          plateOf[u] = id;
          todo.push_back(u);
        }
      }
      Plate plate;
      plate.group = m.group[seed];
      plate.nth = partsOf[plate.group]++;
      gp_XYZ sum(0, 0, 0), middle(0, 0, 0);
      double weight = 0;
      for (int t : part) {
        const gp_XYZ c = crossOf(m.v, m.t[t]);
        const double w = c.Modulus();
        sum += c;
        middle += (m.v[m.t[t][0]] + m.v[m.t[t][1]] + m.v[m.t[t][2]]) * (w / 3);
        weight += w;
      }
      bool flat = part.size() > 1 && sum.Modulus() > 0 && weight > 0;
      if (flat) {
        plate.n = unit(sum);
        plate.o = middle / weight;
        for (int t : part) {
          if (crossOf(m.v, m.t[t]).Dot(plate.n) <= 0) flat = false;
          for (int p : m.t[t])
            if (std::fabs((m.v[p] - plate.o).Dot(plate.n)) > reach) flat = false;
        }
      }
      if (flat) plates.push_back(plate);
      else
        for (int t : part) plateOf[t] = -2;
    }
  }

  // An edge is inside a face when the two triangles on it are of one plate.
  auto inside = [&](int h) {
    return plateOf[h / 3] >= 0 && agree(m, s, h) && plateOf[s.across[h] / 3] == plateOf[h / 3];
  };
  auto abandon = [&](int id) {
    plates[id].dead = true;
    for (int t = 0; t < nt; ++t)
      if (plateOf[t] == id) plateOf[t] = -2;
  };

  // The outline of every plate, and which points are corners. Tried again
  // with less merged whenever a plate turns out not to have one clean
  // outline: it goes back to being triangles.
  std::vector<std::vector<std::vector<int>>> ringsOf;
  std::vector<char> stays;
  bool straighten = true;
  for (;;) {
    bool again = false;
    // A point on the border between faces is dropped when it stands in the
    // middle of a straight run of that border and nothing else comes to it:
    // a side of a flat face is then one edge, however many triangles lined
    // it. Every face that passes the point sees the same two edges there,
    // so all of them drop it or none does.
    stays.assign(std::size_t(nv), 1);
    if (straighten) {
      std::vector<EdgeKey> border;
      for (int h = 0; h < 3 * nt; ++h)
        if (!inside(h)) border.push_back(keyOf(fromOf(m, h), toOf(m, h)));
      std::sort(border.begin(), border.end());
      border.erase(std::unique(border.begin(), border.end()), border.end());
      std::vector<int> count(std::size_t(nv), 0);
      std::vector<std::array<int, 2>> ends(std::size_t(nv), std::array<int, 2>{-1, -1});
      for (EdgeKey k : border)
        for (int end = 0; end < 2; ++end) {
          const int p = end ? highOf(k) : lowOf(k), q = end ? lowOf(k) : highOf(k);
          if (count[p] < 2) ends[p][count[p]] = q;
          ++count[p];
        }
      const double line = std::max(reach, 1e-12 * size);
      for (int p = 0; p < nv; ++p) {
        if (count[p] != 2) continue;
        const gp_XYZ& a = m.v[ends[p][0]];
        const gp_XYZ& b = m.v[ends[p][1]];
        const gp_XYZ along = b - a;
        const double len = along.Modulus();
        if (len <= 0) continue;
        if ((m.v[p] - a).Crossed(along).Modulus() / len <= line && (m.v[p] - a).Dot(along) > 0 &&
            (b - m.v[p]).Dot(along) > 0)
          stays[p] = 0;
      }
    }

    ringsOf.assign(plates.size(), std::vector<std::vector<int>>());
    std::vector<char> walked(std::size_t(nt) * 3, 0);
    for (int h = 0; h < 3 * nt && !again; ++h) {
      const int id = plateOf[h / 3];
      if (id < 0 || walked[h] || inside(h)) continue;
      // Round the plate's border from this side: at the end of each side,
      // turn about that point through the plate's own triangles to the next
      // side that is border.
      std::vector<int> ring;
      int cur = h;
      bool whole = false;
      for (int guard = 0; guard <= 3 * nt; ++guard) {
        walked[cur] = 1;
        if (stays[fromOf(m, cur)]) ring.push_back(fromOf(m, cur));
        int nx = nextIn(cur);
        for (int turns = 0; inside(nx) && turns <= 3 * nt; ++turns) nx = nextIn(s.across[nx]);
        cur = nx;
        if (cur == h) {
          whole = true;
          break;
        }
      }
      if (!whole || ring.size() < 3) {
        abandon(id);
        again = true;
      } else {
        ringsOf[id].push_back(std::move(ring));
      }
    }
    // One outline goes counter-clockwise round the plate's normal -- its
    // outside -- and the rest clockwise, which are its holes.
    for (int id = 0; id < int(plates.size()) && !again; ++id) {
      if (plates[id].dead) continue;
      auto& rings = ringsOf[id];
      int outers = 0;
      std::size_t outer = 0;
      for (std::size_t k = 0; k < rings.size(); ++k) {
        gp_XYZ sum(0, 0, 0);
        for (std::size_t i = 0; i < rings[k].size(); ++i)
          sum += (m.v[rings[k][i]] - plates[id].o).Crossed(m.v[rings[k][(i + 1) % rings[k].size()]] - plates[id].o);
        if (sum.Dot(plates[id].n) > 0) {
          ++outers;
          outer = k;
        }
      }
      if (outers != 1) {
        abandon(id);
        again = true;
      } else {
        std::swap(rings[0], rings[outer]);
      }
    }
    // A triangle on its own needs all three of its corners. If straightening
    // has taken one, the triangle is a sliver lying along a straight border,
    // and straightening is given up for the whole mesh.
    for (int t = 0; t < nt && !again && straighten; ++t)
      if (plateOf[t] < 0 && (!stays[m.t[t][0]] || !stays[m.t[t][1]] || !stays[m.t[t][2]])) {
        straighten = false;
        again = true;
      }
    if (!again) break;
  }

  // The shape. One corner for every point that stays, one edge for every
  // straight run between two of them, each made once and used by every face
  // that comes to it: neighbours are joined because they hold the same edge,
  // not because their edges were found to coincide.
  std::vector<TopoDS_Vertex> corner;
  corner.resize(std::size_t(nv));
  std::unordered_map<EdgeKey, TopoDS_Edge> edgeOf;
  bool failed = false;
  auto cornerOf = [&](int p) -> const TopoDS_Vertex& {
    if (corner[p].IsNull()) corner[p] = BRepBuilderAPI_MakeVertex(gp_Pnt(m.v[p])).Vertex();
    return corner[p];
  };
  auto wireOf = [&](const std::vector<int>& ring) {
    TopoDS_Wire wire;
    bb.MakeWire(wire);
    for (std::size_t i = 0; i < ring.size() && !failed; ++i) {
      const int a = ring[i], b = ring[(i + 1) % ring.size()];
      auto it = edgeOf.find(keyOf(a, b));
      if (it == edgeOf.end()) {
        // From the lower-numbered corner to the higher, always: the edge
        // then has one direction whichever face asks for it first.
        BRepBuilderAPI_MakeEdge make(cornerOf(std::min(a, b)), cornerOf(std::max(a, b)));
        if (!make.IsDone()) {
          failed = true;
          break;
        }
        it = edgeOf.emplace(keyOf(a, b), make.Edge()).first;
      }
      bb.Add(wire, it->second.Oriented(a < b ? TopAbs_FORWARD : TopAbs_REVERSED));
    }
    wire.Closed(Standard_True);
    return wire;
  };

  std::vector<TopoDS_Face> faces;
  std::vector<int> pieceOfFace;
  std::vector<std::uint64_t> seedOfFace;
  std::vector<int> firstOf(plates.size(), -1);
  for (int t = nt - 1; t >= 0; --t)
    if (plateOf[t] >= 0) firstOf[plateOf[t]] = t;
  for (std::size_t id = 0; id < plates.size() && !failed; ++id) {
    const Plate& plate = plates[id];
    if (plate.dead) continue;
    const auto& rings = ringsOf[id];
    BRepBuilderAPI_MakeFace make(gp_Pln(gp_Pnt(plate.o), gp_Dir(plate.n)), wireOf(rings[0]), Standard_True);
    for (std::size_t k = 1; k < rings.size() && !failed; ++k) make.Add(wireOf(rings[k]));
    if (failed || !make.IsDone()) {
      failed = true;
      break;
    }
    const TopoDS_Face face = make.Face();
    // The points of a group that is flat only to within a tolerance are not
    // exactly in its plane, and the face, its edges and its corners have to
    // be told how far out they may be.
    double off = 0;
    for (const auto& ring : rings)
      for (int p : ring) off = std::max(off, std::fabs((m.v[p] - plate.o).Dot(plate.n)));
    if (off > 1e-7) {
      const double loose = off * 2;
      bb.UpdateFace(face, loose);
      for (const auto& ring : rings)
        for (std::size_t i = 0; i < ring.size(); ++i) {
          bb.UpdateEdge(edgeOf.at(keyOf(ring[i], ring[(i + 1) % ring.size()])), loose);
          bb.UpdateVertex(corner[ring[i]], loose);
        }
    }
    faces.push_back(face);
    pieceOfFace.push_back(s.piece[firstOf[id]]);
    seedOfFace.push_back(hashCombine(1, hashCombine(std::uint64_t(plate.group) + 1, std::uint64_t(plate.nth) + 1)));
  }
  for (int t = 0; t < nt && !failed; ++t) {
    if (plateOf[t] >= 0) continue;
    const Tri& tri = m.t[t];
    const gp_XYZ middle = (m.v[tri[0]] + m.v[tri[1]] + m.v[tri[2]]) / 3;
    // Its corners are in the order that goes counter-clockwise round its
    // normal, so the wire needs no checking against the plane.
    BRepBuilderAPI_MakeFace make(gp_Pln(gp_Pnt(middle), gp_Dir(crossOf(m.v, tri))),
                                 wireOf(std::vector<int>{tri[0], tri[1], tri[2]}), Standard_False);
    if (failed || !make.IsDone()) {
      failed = true;
      break;
    }
    faces.push_back(make.Face());
    pieceOfFace.push_back(s.piece[t]);
    seedOfFace.push_back(hashCombine(2, std::uint64_t(t) + 1));
  }
  if (failed || faces.empty()) {
    r.error = "Mesh does not convert";
    return r;
  }

  // Each piece a skin of its own; a skin that closes, a solid.
  std::vector<TopoDS_Shell> shell(std::size_t(s.pieces));
  for (TopoDS_Shell& sh : shell) bb.MakeShell(sh);
  for (std::size_t i = 0; i < faces.size(); ++i) bb.Add(shell[pieceOfFace[i]], faces[i]);
  std::vector<char> closed(std::size_t(s.pieces), 1);
  std::vector<std::vector<int>> trisOf(std::size_t(s.pieces));
  for (int t = 0; t < nt; ++t) {
    trisOf[s.piece[t]].push_back(t);
    for (int k = 0; k < 3; ++k)
      if (!agree(m, s, 3 * t + k)) closed[s.piece[t]] = 0;
  }
  std::vector<double> six(std::size_t(s.pieces), 0);
  std::vector<TopoDS_Solid> solid(std::size_t(s.pieces));
  std::vector<char> lodged(std::size_t(s.pieces), 0);
  r.solid = true;
  for (int c = 0; c < s.pieces; ++c) {
    if (!closed[c]) {
      r.solid = false;
      continue;
    }
    shell[c].Closed(Standard_True);
    six[c] = sixVolumes(m, trisOf[c], m.v[m.t[trisOf[c].front()][0]]);
    if (six[c] > 0) {
      bb.MakeSolid(solid[c]);
      bb.Add(solid[c], shell[c]);
    }
  }
  // A closed skin that faces inward is a hollow: it goes into the smallest
  // solid it lies inside, as that solid's inner skin. With nothing round it,
  // it is simply inside out, and is turned.
  for (int c = 0; c < s.pieces; ++c) {
    if (!closed[c] || six[c] > 0) continue;
    const gp_XYZ probe = m.v[m.t[trisOf[c].front()][0]];
    int host = -1;
    for (int d = 0; d < s.pieces; ++d)
      if (d != c && closed[d] && six[d] > 0 && (host < 0 || six[d] < six[host]) && insidePiece(m, trisOf[d], probe)) host = d;
    if (host >= 0) {
      bb.Add(solid[host], shell[c]);
      lodged[c] = 1;
    } else {
      bb.MakeSolid(solid[c]);
      bb.Add(solid[c], shell[c].Reversed());
    }
  }
  std::vector<TopoDS_Shape> parts;
  for (int c = 0; c < s.pieces; ++c) {
    if (lodged[c]) continue;
    if (solid[c].IsNull()) parts.push_back(shell[c]);
    else parts.push_back(solid[c]);
  }
  if (parts.size() == 1) {
    r.shape = parts.front();
  } else {
    TopoDS_Compound all;
    bb.MakeCompound(all);
    for (const TopoDS_Shape& p : parts) bb.Add(all, p);
    r.shape = all;
  }
  r.faces = int(faces.size());
  r.sound = BRepCheck_Analyzer(r.shape).IsValid() == Standard_True;
  if (names)
    for (std::size_t i = 0; i < faces.size(); ++i) names->push_back({faces[i], seedOfFace[i]});
  return r;
}

}  // namespace

ShapeResult toShape(const TriMesh& m, ShapeKind kind, double flatTol) {
  try {
    return build(m, kind, flatTol, nullptr);
  } catch (const Standard_Failure&) {
    ShapeResult r;
    r.error = "Mesh does not convert";
    return r;
  }
}

Body meshBody(FeatureId id, const TriMesh& m, bool mergeFlat, std::string* why) {
  try {
    std::vector<Named> names;
    const ShapeResult r = build(m, mergeFlat ? ShapeKind::FlatMerged : ShapeKind::Faceted, 1e-6, &names);
    if (r.shape.IsNull()) {
      if (why) *why = r.error;
      return Body();
    }
    if (!r.sound) {
      say(why, "Mesh does not convert");
      return Body();
    }
    FeatureBuilder b(id);
    b.setShape(r.shape);
    for (const Named& n : names) {
      ElementKey key;
      key.feature = id;
      key.kind = Kind::Face;
      key.prov = Provenance::Primitive;
      key.seed = n.seed;
      b.bind(key, n.face);
    }
    b.deriveLowerCells();
    return b.take();
  } catch (const Standard_Failure&) {
    say(why, "Mesh does not convert");
    return Body();
  }
}

// ---------------------------------------------------------------- boolean

TriMesh combine(const TriMesh& a, const TriMesh& b, BoolOp op, std::string* why, double linear, double angular) {
  try {
    const ShapeResult sa = build(a, ShapeKind::FlatMerged, 1e-6, nullptr);
    const ShapeResult sb = build(b, ShapeKind::FlatMerged, 1e-6, nullptr);
    if (sa.shape.IsNull() || sb.shape.IsNull()) {
      say(why, "Mesh does not convert");
      return TriMesh();
    }
    if (!sa.solid || !sb.solid) {
      say(why, "Not closed");
      return TriMesh();
    }
    if (!sa.sound || !sb.sound) {
      say(why, "Mesh does not convert");
      return TriMesh();
    }
    // (Made with both shapes, each of these has already been worked out.)
    TopoDS_Shape made;
    if (op == BoolOp::Join) {
      BRepAlgoAPI_Fuse fused(sa.shape, sb.shape, kernelProgress());
      if (fused.IsDone() && !fused.HasErrors()) made = fused.Shape();
    } else if (op == BoolOp::Cut) {
      BRepAlgoAPI_Cut cut(sa.shape, sb.shape, kernelProgress());
      if (cut.IsDone() && !cut.HasErrors()) made = cut.Shape();
    } else {
      BRepAlgoAPI_Common common(sa.shape, sb.shape, kernelProgress());
      if (common.IsDone() && !common.HasErrors()) made = common.Shape();
    }
    if (made.IsNull() || !(BRepCheck_Analyzer(made).IsValid() == Standard_True)) {
      say(why, "Could not be combined");
      return TriMesh();
    }
    if (!TopExp_Explorer(made, TopAbs_SOLID).More()) {
      say(why, "Nothing left");
      return TriMesh();
    }
    return fromShape(made, linear, angular, why);
  } catch (const Standard_Failure&) {
    say(why, "Could not be combined");
    return TriMesh();
  }
}

}  // namespace fc::mesh
