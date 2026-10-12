#include "Identity.hpp"
#include <cstdio>
#include <string>
#include <Standard_Failure.hxx>
#include <TopoDS_Solid.hxx>
#include <TopoDS_Iterator.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Shell.hxx>
#include <BRep_Tool.hxx>
#include <BRep_Builder.hxx>
#include <BRepLib.hxx>
#include <BRepBuilderAPI_MakeSolid.hxx>

#include <BRepAdaptor_Surface.hxx>
#include <BRepAdaptor_Curve.hxx>
#include <BRepTools_WireExplorer.hxx>
#include <TopoDS_Vertex.hxx>
#include <TopoDS_Edge.hxx>
#include <gp_Pnt.hxx>
#include <map>
#include <vector>
#include <BRepGProp.hxx>
#include <GProp_GProps.hxx>
#include <cmath>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_IndexedDataMapOfShapeListOfShape.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>

#include <algorithm>
#include <functional>
#include <sstream>

namespace fc {

std::string encodeKeys(const std::vector<ElementKey>& keys) {
  std::string out;
  char buf[128];
  for (const auto& k : keys) {
    std::snprintf(buf, sizeof buf, "%llx.%x.%x.%llx.%llx", (unsigned long long)k.feature, unsigned(k.kind),
                  unsigned(k.prov), (unsigned long long)k.seed, (unsigned long long)k.parent);
    out += (out.empty() ? "" : ";") + std::string(buf);
  }
  return out;
}

std::vector<ElementKey> decodeKeys(const std::string& s) {
  std::vector<ElementKey> out;
  std::size_t at = 0;
  while (at < s.size()) {
    std::size_t end = s.find(';', at);
    if (end == std::string::npos) end = s.size();
    unsigned long long f = 0, seed = 0, parent = 0;
    unsigned kind = 0, prov = 0;
    if (std::sscanf(s.substr(at, end - at).c_str(), "%llx.%x.%x.%llx.%llx", &f, &kind, &prov, &seed, &parent) == 5) {
      ElementKey k;
      k.feature = FeatureId(f); k.kind = Kind(kind); k.prov = Provenance(prov);
      k.seed = seed; k.parent = parent;
      out.push_back(k);
    }
    at = end + 1;
  }
  return out;
}

std::uint64_t hashCombine(std::uint64_t a, std::uint64_t b) {
  // splitmix64 finalizer over a cheap mix -- deterministic across runs and
  // platforms, which matters because these values land in saved files.
  std::uint64_t x = a * 0x9E3779B97F4A7C15ull + (b + 0x165667B19E3779F9ull);
  x ^= x >> 30; x *= 0xBF58476D1CE4E5B9ull;
  x ^= x >> 27; x *= 0x94D049BB133111EBull;
  x ^= x >> 31;
  return x;
}

std::uint64_t ElementKey::hash() const {
  std::uint64_t h = hashCombine(feature, static_cast<std::uint64_t>(kind));
  h = hashCombine(h, static_cast<std::uint64_t>(prov));
  return hashCombine(h, seed);
}

std::string ElementKey::str() const {
  static const char* K[] = {"F","E","V"};
  static const char* P[] = {"prim","gen","mod","der"};
  std::ostringstream o;
  o << "f" << feature << ':' << K[static_cast<int>(kind)]
    << ':' << P[static_cast<int>(prov)] << ':' << std::hex << seed;
  return o.str();
}

std::uint64_t geometricDiscriminator(const TopoDS_Shape& s) {
  if (s.IsNull() || s.ShapeType() != TopAbs_FACE) return 0;
  const TopoDS_Face& f = TopoDS::Face(s);
  std::uint64_t h = 0;
  try {
    BRepAdaptor_Surface sa(f);
    h = hashCombine(h, static_cast<std::uint64_t>(sa.GetType()));

    // Quantize to 1e-4 of the face's own size so the fingerprint survives
    // ordinary parameter edits but still separates distinct pieces.
    auto q = [](double v, double scale) -> std::uint64_t {
      if (scale <= 0) scale = 1.0;
      double g = v / (scale * 1e-4);
      long long i = static_cast<long long>(g < 0 ? g - 0.5 : g + 0.5);
      return static_cast<std::uint64_t>(i);
    };

    GProp_GProps gp;
    BRepGProp::SurfaceProperties(f, gp);
    const double area = gp.Mass();
    const double scale = area > 0 ? std::sqrt(area) : 1.0;
    const gp_Pnt c = gp.CentreOfMass();

    h = hashCombine(h, q(c.X(), scale));
    h = hashCombine(h, q(c.Y(), scale));
    h = hashCombine(h, q(c.Z(), scale));

    switch (sa.GetType()) {
      case GeomAbs_Plane: {
        const gp_Dir n = sa.Plane().Axis().Direction();
        h = hashCombine(h, q(n.X(), 1.0));
        h = hashCombine(h, q(n.Y(), 1.0));
        h = hashCombine(h, q(n.Z(), 1.0));
        break;
      }
      case GeomAbs_Cylinder:
        h = hashCombine(h, q(sa.Cylinder().Radius(), scale));
        break;
      case GeomAbs_Sphere:
        h = hashCombine(h, q(sa.Sphere().Radius(), scale));
        break;
      case GeomAbs_Cone:
        h = hashCombine(h, q(sa.Cone().SemiAngle(), 1.0));
        break;
      case GeomAbs_Torus:
        h = hashCombine(h, q(sa.Torus().MinorRadius(), scale));
        break;
      default:
        break;
    }
  } catch (...) {}
  return h;
}

// ------------------------------------------------------------------- Body

void sortByPlace(std::vector<TopoDS_Shape>& faces) {
  struct Placed { double c[4]; TopoDS_Shape s; };
  std::vector<Placed> placed;
  placed.reserve(faces.size());
  for (const auto& f : faces) {
    Placed p{{0, 0, 0, 0}, f};
    try {
      GProp_GProps g;
      BRepGProp::SurfaceProperties(f, g);
      const gp_Pnt c = g.CentreOfMass();
      p.c[0] = c.X(); p.c[1] = c.Y(); p.c[2] = c.Z(); p.c[3] = g.Mass();
    } catch (const Standard_Failure&) {}
    placed.push_back(p);
  }
  // By x, then y, then z, then size -- and two values count as the same when
  // they are closer than the same face built twice can differ by. (Where the
  // kernel trims an offset surface comes out a hundred-thousandth of a
  // millimetre apart from one build to the next. Rounded to that, two faces
  // side by side at one x fell either side of a rounding step in one build
  // and not in the next, and changed places: the names given in this order
  // changed with them.) Values are gathered into runs with no gap wider than
  // a tenth of a micron; a run is put in order by the next thing down.
  static const double kSame[4] = {1e-4, 1e-4, 1e-4, 1e-3};
  std::vector<std::size_t> order(placed.size());
  for (std::size_t i = 0; i < order.size(); ++i) order[i] = i;
  std::function<void(std::size_t, std::size_t, int)> arrange = [&](std::size_t from, std::size_t to, int by) {
    if (to - from < 2 || by > 3) return;
    std::stable_sort(order.begin() + std::ptrdiff_t(from), order.begin() + std::ptrdiff_t(to),
                     [&](std::size_t l, std::size_t r) { return placed[l].c[by] < placed[r].c[by]; });
    std::size_t start = from;
    for (std::size_t i = from + 1; i <= to; ++i)
      if (i == to || placed[order[i]].c[by] - placed[order[i - 1]].c[by] > kSame[by]) {
        arrange(start, i, by + 1);
        start = i;
      }
  };
  arrange(0, order.size(), 0);
  for (std::size_t i = 0; i < faces.size(); ++i) faces[i] = placed[order[i]].s;
}

TopoDS_Shape setInOrder(const TopoDS_Shape& s) {
  if (s.IsNull()) return s;
  try {
    BRep_Builder bb;
    switch (s.ShapeType()) {
      case TopAbs_COMPOUND: {
        // (Walking a shape hands each part over already turned and placed as
        // the shape has it, so the new holder starts plain.)
        TopoDS_Compound c;
        bb.MakeCompound(c);
        for (TopoDS_Iterator it(s); it.More(); it.Next()) bb.Add(c, setInOrder(it.Value()));
        return c;
      }
      case TopAbs_SOLID: {
        TopoDS_Solid so;
        bb.MakeSolid(so);
        for (TopoDS_Iterator it(s); it.More(); it.Next()) bb.Add(so, setInOrder(it.Value()));
        return so;
      }
      case TopAbs_SHELL: {
        std::vector<TopoDS_Shape> faces, rest;
        for (TopoDS_Iterator it(s); it.More(); it.Next())
          (it.Value().ShapeType() == TopAbs_FACE ? faces : rest).push_back(it.Value());
        if (faces.size() > 1) sortByPlace(faces);
        TopoDS_Shell sh;
        bb.MakeShell(sh);
        for (const auto& f : faces) bb.Add(sh, f);
        for (const auto& r : rest) bb.Add(sh, r);
        sh.Closed(s.Closed());
        return sh;
      }
      default:
        return s;
    }
  } catch (const Standard_Failure&) { return s; }
}

std::size_t Body::faceCount() const {
  if (myShape.IsNull()) return 0;
  TopTools_IndexedMapOfShape m;
  TopExp::MapShapes(myShape, TopAbs_FACE, m);
  return static_cast<std::size_t>(m.Extent());
}

namespace {
bool hasFreeForm(const TopoDS_Shape& s) {
  for (TopExp_Explorer f(s, TopAbs_FACE); f.More(); f.Next()) {
    try {
      switch (BRepAdaptor_Surface(TopoDS::Face(f.Current())).GetType()) {
        case GeomAbs_Plane: case GeomAbs_Cylinder: case GeomAbs_Cone: case GeomAbs_Sphere: case GeomAbs_Torus: break;
        default: return true;
      }
    } catch (const Standard_Failure&) { return true; }
  }
  return false;
}
// A mesh body's drawn face is among them: triangles, and no surface under
// them to integrate over. Such a shape is measured by its triangles.
bool hasBareTriangles(const TopoDS_Shape& s) {
  for (TopExp_Explorer f(s, TopAbs_FACE); f.More(); f.Next()) {
    TopLoc_Location where;
    if (BRep_Tool::Surface(TopoDS::Face(f.Current()), where).IsNull()) return true;
  }
  return false;
}
}  // namespace

GProp_GProps measuredVolume(const TopoDS_Shape& s) {
  GProp_GProps g;
  if (s.IsNull()) return g;
  try {
    if (hasBareTriangles(s)) BRepGProp::VolumeProperties(s, g, Standard_False, Standard_False, Standard_True);
    else if (hasFreeForm(s)) BRepGProp::VolumeProperties(s, g, 1e-7);
    else BRepGProp::VolumeProperties(s, g);
  } catch (const Standard_Failure&) {
    // The plain integration instead; and if the shape defeats that too, a
    // readout of nothing rather than an exception out of a measurement.
    g = GProp_GProps();
    try { BRepGProp::VolumeProperties(s, g); } catch (const Standard_Failure&) { g = GProp_GProps(); }
  }
  return g;
}

GProp_GProps measuredArea(const TopoDS_Shape& s) {
  GProp_GProps g;
  if (s.IsNull()) return g;
  try {
    if (hasBareTriangles(s)) BRepGProp::SurfaceProperties(s, g, Standard_False, Standard_True);
    else if (hasFreeForm(s)) BRepGProp::SurfaceProperties(s, g, 1e-7);
    else BRepGProp::SurfaceProperties(s, g);
  } catch (const Standard_Failure&) {
    g = GProp_GProps();
    try { BRepGProp::SurfaceProperties(s, g); } catch (const Standard_Failure&) { g = GProp_GProps(); }
  }
  return g;
}

double Body::volume() const {
  if (myShape.IsNull()) return 0.0;
  return measuredVolume(myShape).Mass();
}

namespace {
// What the cells that share one set of bounding faces have in common: the
// parent each is bound under. It leaves out which feature built the body
// last, so a name taken before the edge was split still leads to the pieces.
std::uint64_t sharedName(Kind kind, std::uint64_t seed) {
  return hashCombine(hashCombine(0x53484152ull, static_cast<std::uint64_t>(kind)), seed);
}
}  // namespace

Resolved Body::resolve(const ElementKey& k) const {
  Resolved r;

  // 1. exact name match
  auto it = myByKey.find(k);
  if (it == myByKey.end() && k.prov == Provenance::Derived && k.feature != 0) {
    // A name taken when edges and vertices still carried the feature that had
    // last rebuilt the body: the same cell, under the name without it.
    ElementKey plain = k;
    plain.feature = 0;
    it = myByKey.find(plain);
  }
  if (it != myByKey.end()) {
    r.conf = Confidence::Exact;
    r.shapes.push_back(it->second);
    return r;
  }

  // 2. the cell was split and the geometric discriminator moved. Every piece
  //    that shares this cell's lineage is a candidate. Report them all and
  //    let the user choose -- never pick one silently. This is the single
  //    largest behavioural difference from FreeCAD, which raises
  //    "Shape index N out of bound" and reds out the tree.
  //    The same goes for an edge or a vertex named by the faces around it,
  //    once a second one has come to lie between the same faces.
  const std::uint64_t lineage = k.parent ? k.parent : k.hash();
  const std::uint64_t shared = (k.prov == Provenance::Derived && !k.parent) ? sharedName(k.kind, k.seed) : 0;
  for (const auto& kv : myByKey) {
    const ElementKey& c = kv.first;
    if (c.kind != k.kind) continue;
    if (c.parent && (c.parent == lineage || c.parent == shared)) r.shapes.push_back(kv.second);
  }
  if (!r.shapes.empty()) { r.conf = Confidence::Ambiguous; return r; }

  // 3. it was one piece of a face that is whole again -- the slot that cut
  //    the top in two no longer reaches it. The piece is part of that face
  //    still; Matched says it is not quite what was named.
  if (k.parent && k.prov == Provenance::Modified)
    for (const auto& kv : myByKey)
      if (kv.first.kind == k.kind && kv.first.hash() == k.parent) {
        r.conf = Confidence::Matched;
        r.shapes.push_back(kv.second);
        return r;
      }

  // 4. genuinely gone
  r.conf = Confidence::Lost;
  return r;
}

bool Body::keyOf(const TopoDS_Shape& s, ElementKey& out) const {
  for (const auto& kv : myByShape)
    if (kv.first.IsSame(s)) { out = kv.second; return true; }
  return false;
}

std::vector<ElementKey> Body::keys() const {
  std::vector<ElementKey> v;
  v.reserve(myByKey.size());
  for (const auto& kv : myByKey) v.push_back(kv.first);
  return v;
}

std::string Body::dump() const {
  std::ostringstream o;
  for (const auto& kv : myByKey) o << kv.first.str() << '\n';
  return o.str();
}

// ---------------------------------------------------------- FeatureBuilder

namespace {
TopoDS_Shape solidOfShell(const TopoDS_Shape& sh) {
  if (sh.ShapeType() != TopAbs_SHELL || !BRep_Tool::IsClosed(sh)) return sh;
  try {
    BRepBuilderAPI_MakeSolid ms(TopoDS::Shell(sh));
    if (!ms.IsDone()) return sh;
    TopoDS_Solid so = ms.Solid();
    BRepLib::OrientClosedSolid(so);
    return so;
  } catch (const Standard_Failure&) { return sh; }
}
}  // namespace

Body FeatureBuilder::take() {
  TopoDS_Shape& s = myBody.myShape;
  if (!s.IsNull()) {
    if (s.ShapeType() == TopAbs_SHELL) {
      s = solidOfShell(s);
    } else if (s.ShapeType() == TopAbs_COMPOUND) {
      bool changed = false;
      BRep_Builder bb;
      TopoDS_Compound out;
      bb.MakeCompound(out);
      for (TopoDS_Iterator it(s); it.More(); it.Next()) {
        const TopoDS_Shape c = solidOfShell(it.Value());
        if (!c.IsSame(it.Value())) changed = true;
        bb.Add(out, c);
      }
      if (changed) s = out;
    }
    // Each named face as it sits in the finished shape. What an algorithm
    // hands back for "the face this one became" can face the other way from
    // the copy in the solid, and the copy in the solid is the one that says
    // which side the material is on.
    // A name is the name of something in the body. One left on a face that
    // an operation has since replaced would answer "here it is" with a face
    // that is not there, and whatever was then done to it would be done to
    // nothing.
    {
      TopTools_IndexedMapOfShape here;
      TopExp::MapShapes(s, here);
      for (auto it = myBody.myByKey.begin(); it != myBody.myByKey.end();)
        it = here.Contains(it->second) ? std::next(it) : myBody.myByKey.erase(it);
      auto& byShape = myBody.myByShape;
      byShape.erase(std::remove_if(byShape.begin(), byShape.end(),
                                   [&](const std::pair<TopoDS_Shape, ElementKey>& e) { return !here.Contains(e.first); }),
                    byShape.end());
    }
    TopTools_IndexedMapOfShape faces;
    TopExp::MapShapes(s, TopAbs_FACE, faces);
    for (auto& kv : myBody.myByKey) {
      if (kv.second.ShapeType() != TopAbs_FACE) continue;
      const int at = faces.FindIndex(kv.second);
      if (at) kv.second = faces(at);
    }
    // Seams marked as the smooth joins they are, so that nothing draws them
    // as edges.
    BRep_Builder bb;
    for (int i = 1; i <= faces.Extent(); ++i) {
      const TopoDS_Face f = TopoDS::Face(faces(i));
      for (TopExp_Explorer x(f, TopAbs_EDGE); x.More(); x.Next()) {
        const TopoDS_Edge e = TopoDS::Edge(x.Current());
        if (BRep_Tool::Degenerated(e) || !BRep_Tool::IsClosed(e, f)) continue;
        if (BRep_Tool::HasContinuity(e, f, f) && BRep_Tool::Continuity(e, f, f) == GeomAbs_CN) continue;
        try { bb.Continuity(e, f, f, GeomAbs_CN); } catch (const Standard_Failure&) {}
      }
    }
  }
  return std::move(myBody);
}

void FeatureBuilder::bind(const ElementKey& k, const TopoDS_Shape& s) {
  if (s.IsNull()) return;
  myBody.myByKey[k] = s;
  myBody.myByShape.emplace_back(s, k);
}

void FeatureBuilder::deriveLowerCells() {
  if (myBody.myShape.IsNull()) return;

  TopTools_IndexedDataMapOfShapeListOfShape edgeFaces, vertFaces;
  TopExp::MapShapesAndAncestors(myBody.myShape, TopAbs_EDGE, TopAbs_FACE, edgeFaces);
  TopExp::MapShapesAndAncestors(myBody.myShape, TopAbs_VERTEX, TopAbs_FACE, vertFaces);

  // A cell is named by the faces around it: the sorted set of their keys
  // (order-independent, per Kripac). Zero when none of them has a name.
  auto seedOf = [&](const TopTools_ListOfShape& fs) -> std::uint64_t {
    std::vector<std::uint64_t> h;
    for (TopTools_ListOfShape::Iterator it(fs); it.More(); it.Next()) {
      ElementKey fk;
      if (myBody.keyOf(it.Value(), fk)) h.push_back(fk.hash());
    }
    if (h.empty()) return 0;
    std::sort(h.begin(), h.end());
    std::uint64_t seed = h.front();
    for (std::size_t j = 1; j < h.size(); ++j) seed = hashCombine(seed, h[j]);
    return seed;
  };
  auto placeOf = [](const gp_Pnt& p) {
    auto q = [](double x) { return static_cast<std::uint64_t>(std::llround(x * 1e4)); };
    return hashCombine(hashCombine(q(p.X()), q(p.Y())), q(p.Z()));
  };
  // Cells that share a seed are bound under it with something to tell them
  // apart, and with the shared name as their parent: asked for by that name
  // alone, they come back as the candidates they are, never one for another.
  auto bindAll = [&](Kind kind, std::map<std::uint64_t, std::vector<std::pair<TopoDS_Shape, std::uint64_t>>>& groups) {
    for (auto& [seed, cells] : groups) {
      ElementKey k;
      // No feature: an edge is the edge between those faces whichever
      // feature rebuilt the body last. Stamped with that feature, as these
      // once were, its name -- and the name of every fillet made on it --
      // changed whenever anything was added or suppressed upstream.
      k.feature = 0;
      k.kind    = kind;
      k.prov    = Provenance::Derived;
      k.seed    = seed;
      if (cells.size() == 1) { bind(k, cells.front().first); continue; }
      const std::uint64_t shared = sharedName(kind, seed);
      for (const auto& [cell, mark] : cells) {
        ElementKey one = k;
        one.parent = shared;
        one.seed   = hashCombine(seed, mark);
        bind(one, cell);
      }
    }
  };

  // edge = the faces that bound it.
  TopTools_IndexedMapOfShape real;          // the edges that are edges of the part
  std::map<std::uint64_t, std::vector<std::pair<TopoDS_Shape, std::uint64_t>>> edges;
  for (int i = 1; i <= edgeFaces.Extent(); ++i) {
    const TopoDS_Edge e = TopoDS::Edge(edgeFaces.FindKey(i));
    const TopTools_ListOfShape& fs = edgeFaces(i);

    // A seam -- where a cylinder, a sphere, a ring closes on itself -- is how
    // the kernel stores a closed face, not an edge of the part: nothing can
    // be rounded, measured along or sketched from there. Nor the point a
    // sphere's pole is stored as.
    if (BRep_Tool::Degenerated(e)) continue;
    bool seam = false;
    for (TopTools_ListOfShape::Iterator it(fs); it.More() && !seam; it.Next())
      seam = BRep_Tool::IsClosed(e, TopoDS::Face(it.Value()));
    if (seam) continue;
    real.Add(e);

    const std::uint64_t seed = seedOf(fs);
    if (seed) edges[seed].push_back({e, 0});
  }
  // Two faces can meet along more than one edge: a wall and a top with a
  // notch cut through their corner meet either side of it. Those are told
  // apart by what else meets at their ends. If that is the same too -- the
  // two straight edges of a half-round bar, the two halves of a split hole --
  // by which way round the face they come: going round the flat of the bar,
  // one edge comes after the bottom and before the top, the other after the
  // top and before the bottom. Only when that fails as well are they told
  // apart by where they are, which is no name at all once the part changes
  // size: a round on either straight edge of the bar was lost when the bar
  // was made longer. (That name is still given, second, so that a design
  // saved with it opens.)
  auto turnOf = [&](const TopoDS_Edge& e) -> std::uint64_t {
    try {
      const int at = edgeFaces.FindIndex(e);
      if (!at) return 0;
      TopoDS_Face face;                     // the one of its faces with the lesser name
      std::uint64_t least = 0;
      for (TopTools_ListOfShape::Iterator it(edgeFaces(at)); it.More(); it.Next()) {
        ElementKey fk;
        if (!myBody.keyOf(it.Value(), fk)) continue;
        if (face.IsNull() || fk.hash() < least) { least = fk.hash(); face = TopoDS::Face(it.Value()); }
      }
      if (face.IsNull()) return 0;
      auto across = [&](const TopoDS_Edge& g) -> std::uint64_t {
        const int gi = edgeFaces.FindIndex(g);
        if (!gi) return 0;
        for (TopTools_ListOfShape::Iterator it(edgeFaces(gi)); it.More(); it.Next()) {
          if (it.Value().IsSame(face)) continue;
          ElementKey fk;
          return myBody.keyOf(it.Value(), fk) ? fk.hash() : 0;
        }
        return 0;
      };
      for (TopExp_Explorer wx(face, TopAbs_WIRE); wx.More(); wx.Next()) {
        std::vector<TopoDS_Edge> round;
        for (BRepTools_WireExplorer x(TopoDS::Wire(wx.Current()), face); x.More(); x.Next()) round.push_back(x.Current());
        for (std::size_t j = 0; j < round.size(); ++j) {
          if (!round[j].IsSame(e)) continue;
          if (round.size() < 3) return 0;
          std::size_t before = (j + round.size() - 1) % round.size(), after = (j + 1) % round.size();
          if (face.Orientation() == TopAbs_REVERSED) std::swap(before, after);
          return hashCombine(hashCombine(0x5455524Eull, across(round[before])), across(round[after]));
        }
      }
    } catch (const Standard_Failure&) {}
    return 0;
  };
  std::map<std::uint64_t, std::vector<std::pair<TopoDS_Shape, std::uint64_t>>> edgesByPlace;
  for (auto& [seed, cells] : edges) {
    if (cells.size() < 2) continue;
    for (auto& [cell, mark] : cells) {
      TopoDS_Vertex v1, v2;
      TopExp::Vertices(TopoDS::Edge(cell), v1, v2);
      std::uint64_t a = 0, b = 0;
      if (!v1.IsNull() && vertFaces.Contains(v1)) a = seedOf(vertFaces.FindFromKey(v1));
      if (!v2.IsNull() && vertFaces.Contains(v2)) b = seedOf(vertFaces.FindFromKey(v2));
      if (a > b) std::swap(a, b);
      mark = hashCombine(a, b);
    }
    auto tied = [&](const std::vector<std::pair<TopoDS_Shape, std::uint64_t>>& c) {
      for (std::size_t i = 0; i < c.size(); ++i)
        for (std::size_t j = i + 1; j < c.size(); ++j) if (c[j].second == c[i].second) return true;
      return false;
    };
    if (!tied(cells)) continue;
    auto byPlace = cells;
    for (auto& [cell, mark] : byPlace) {
      try {
        BRepAdaptor_Curve c(TopoDS::Edge(cell));
        mark = hashCombine(mark, placeOf(c.Value(0.5 * (c.FirstParameter() + c.LastParameter()))));
      } catch (const Standard_Failure&) {}
    }
    auto byTurn = cells;
    for (auto& [cell, mark] : byTurn) mark = hashCombine(mark, turnOf(TopoDS::Edge(cell)));
    if (tied(byTurn)) { cells = byPlace; continue; }
    cells = byTurn;
    edgesByPlace[seed] = byPlace;
  }
  bindAll(Kind::Edge, edges);
  bindAll(Kind::Edge, edgesByPlace);

  // vertex = the faces that meet at it.
  std::map<std::uint64_t, std::vector<std::pair<TopoDS_Shape, std::uint64_t>>> verts;
  TopTools_IndexedDataMapOfShapeListOfShape vertEdges;
  TopExp::MapShapesAndAncestors(myBody.myShape, TopAbs_VERTEX, TopAbs_EDGE, vertEdges);
  for (int i = 1; i <= vertFaces.Extent(); ++i) {
    const TopoDS_Shape& v = vertFaces.FindKey(i);
    // A corner is where edges meet. The point a circle starts and ends at,
    // and the pole of a ball, are the kernel's bookkeeping.
    TopTools_IndexedMapOfShape meeting;
    if (vertEdges.Contains(v))
      for (TopTools_ListOfShape::Iterator it(vertEdges.FindFromKey(v)); it.More(); it.Next())
        if (real.Contains(it.Value())) meeting.Add(it.Value());
    if (meeting.Extent() < 2) continue;
    const std::uint64_t seed = seedOf(vertFaces(i));
    if (seed) verts[seed].push_back({v, placeOf(BRep_Tool::Pnt(TopoDS::Vertex(v)))});
  }
  // Corners where the same faces meet -- the two top corners of the flat of a
  // half-round bar -- are told apart by the edges that meet there, which by
  // now have names of their own; by where they are only if those are the
  // same, and second in any case, for designs saved with that name.
  std::map<std::uint64_t, std::vector<std::pair<TopoDS_Shape, std::uint64_t>>> vertsByPlace;
  for (auto& [seed, cells] : verts) {
    if (cells.size() < 2) continue;
    auto byEdges = cells;
    for (auto& [cell, mark] : byEdges) {
      std::vector<std::uint64_t> h;
      if (vertEdges.Contains(cell))
        for (TopTools_ListOfShape::Iterator it(vertEdges.FindFromKey(cell)); it.More(); it.Next()) {
          ElementKey ek;
          if (real.Contains(it.Value()) && myBody.keyOf(it.Value(), ek)) h.push_back(ek.hash());
        }
      std::sort(h.begin(), h.end());
      h.erase(std::unique(h.begin(), h.end()), h.end());
      mark = 0x434F524Eull;
      for (auto x : h) mark = hashCombine(mark, x);
    }
    bool tied = false;
    for (std::size_t i = 0; i < byEdges.size() && !tied; ++i)
      for (std::size_t j = i + 1; j < byEdges.size() && !tied; ++j) tied = byEdges[j].second == byEdges[i].second;
    if (tied) continue;
    vertsByPlace[seed] = cells;
    cells = byEdges;
  }
  bindAll(Kind::Vertex, verts);
  bindAll(Kind::Vertex, vertsByPlace);
}

}  // namespace fc
