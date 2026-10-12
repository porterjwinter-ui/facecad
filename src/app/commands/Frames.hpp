// Where to put a command's handle: the middle of what was picked, and which
// way its value grows. Shared by every command that has an arrow to drag.
#pragma once

#include "../CommandRegistry.hpp"
#include "../Refs.hpp"

#include "Document.hpp"
#include "SketchShape.hpp"

#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepBndLib.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <Bnd_Box.hxx>
#include <BRepGProp.hxx>
#include <BRepTools.hxx>
#include <BRep_Tool.hxx>
#include <GProp_GProps.hxx>
#include <GeomAPI_ProjectPointOnSurf.hxx>
#include <GeomLProp_SLProps.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_IndexedDataMapOfShapeListOfShape.hxx>
#include <TopoDS.hxx>
#include <gp_Ax3.hxx>
#include <gp_Pln.hxx>

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

namespace cmd::frames {

// The outward normal of a face at a point on it.
inline bool normalAt(const TopoDS_Face& f, const gp_Pnt& near, gp_Dir& n) {
  try {
    Handle(Geom_Surface) s = BRep_Tool::Surface(f);
    GeomAPI_ProjectPointOnSurf pr(near, s);
    if (pr.NbPoints() == 0) return false;
    double u, v;
    pr.LowerDistanceParameters(u, v);
    GeomLProp_SLProps props(s, u, v, 1, 1e-7);
    if (!props.IsNormalDefined()) return false;
    n = props.Normal();
    if (f.Orientation() == TopAbs_REVERSED) n.Reverse();
    return true;
  } catch (...) { return false; }
}

// The middle of a picked face of `base`, and its outward normal.
inline bool faceFrame(const fc::Body& base, const fc::ElementKey& k, gp_Pnt& at, gp_Dir& n) {
  if (!refs::isCell(k) || k.kind != fc::Kind::Face) return false;
  const fc::Resolved r = base.resolve(k);
  if (r.conf == fc::Confidence::Lost || r.shapes.empty() || r.one().ShapeType() != TopAbs_FACE)
    return false;
  const TopoDS_Face f = TopoDS::Face(r.one());
  GProp_GProps g;
  BRepGProp::SurfaceProperties(f, g);
  at = g.CentreOfMass();
  if (!normalAt(f, at, n)) return false;
  // The centre of mass of a ring is in its hole; put the handle ON the face.
  try {
    Handle(Geom_Surface) s = BRep_Tool::Surface(f);
    GeomAPI_ProjectPointOnSurf pr(at, s);
    if (pr.NbPoints() > 0) at = pr.NearestPoint();
  } catch (...) {}
  return true;
}

// The sketch regions among some picks, as a feature keeps them: the places
// of the regions picked one by one (letters among them), and the texts
// picked whole, by the text's own id. All of one sketch -- the first one
// picked from.
struct Regions {
  fc::FeatureId sketch = 0;
  std::string   profiles, texts;
  std::vector<int> places;           // the same places, as numbers
  bool any() const { return sketch != 0 && (!profiles.empty() || !texts.empty()); }
};
inline Regions regionsOf(const std::vector<fc::ElementKey>& picks) {
  Regions r;
  for (const auto& k : picks) {
    if (!refs::isProfile(k) && !refs::isText(k)) continue;
    if (!r.sketch) r.sketch = k.feature;
    if (k.feature != r.sketch) continue;
    if (refs::isText(k)) r.texts += (r.texts.empty() ? "" : ",") + std::to_string(refs::textEntity(k));
    else {
      r.profiles += (r.profiles.empty() ? "" : ",") + std::to_string(refs::profileIndex(k));
      r.places.push_back(refs::profileIndex(k));
    }
  }
  return r;
}
// Written on the feature made from them. "letters" says the letters are as
// picked: a design from before letters could be picked one by one has no
// such note, and there one letter stands for its whole text.
inline void keepRegions(fc::Feature& f, const Regions& r) {
  f.props["profiles"] = r.profiles;
  if (r.texts.empty()) f.props.erase("texts"); else f.props["texts"] = r.texts;
  f.props["letters"] = "1";
  // With only whole texts picked there is no one region to fall back on.
  if (r.profiles.empty())
    for (auto& q : f.params) if (q.name == "profile") q.value = -1;
}

// The middle of a picked sketch profile, and the normal of its sketch.
inline bool profileFrame(const fc::Document& doc, const fc::ElementKey& k, gp_Pnt& at, gp_Dir& n) {
  if (!refs::isProfile(k) && !refs::isText(k)) return false;
  const fc::Feature* f = doc.feature(k.feature);
  if (!f || !f->sketch) return false;
  const gp_Pln pl = doc.sketchPlane(k.feature);
  const auto profs = fc::profilesOf(*f->sketch, pl);
  int i = refs::isProfile(k) ? refs::profileIndex(k) : -1;
  // A whole text: on its first letter.
  if (refs::isText(k))
    for (int j = 0; j < int(profs.size()) && i < 0; ++j)
      if (profs[std::size_t(j)].textOwner == fc::sketch::EntityId(refs::textEntity(k))) i = j;
  if (i < 0 || i >= int(profs.size())) return false;
  try {
    BRepBuilderAPI_MakeFace mf(profs[std::size_t(i)].wire, Standard_True);
    for (const auto& w : profs[std::size_t(i)].inner) { TopoDS_Wire h = w; h.Reverse(); mf.Add(h); }
    if (!mf.IsDone()) return false;
    GProp_GProps g;
    BRepGProp::SurfaceProperties(mf.Face(), g);
    at = g.CentreOfMass();
  } catch (...) { return false; }
  n = pl.Axis().Direction();
  return true;
}

// What was picked, as faces: a sketch profile filled in, a face of the model
// as it is. For a draft of what a command will make of them.
inline std::vector<TopoDS_Face> pickedFaces(const fc::Document& doc, const fc::Body& base,
                                            const std::vector<fc::ElementKey>& picks) {
  std::vector<TopoDS_Face> out;
  for (const auto& k : picks) {
    try {
      if (refs::isProfile(k)) {
        const fc::Feature* f = doc.feature(k.feature);
        if (!f || !f->sketch) continue;
        const auto profs = fc::profilesOf(*f->sketch, doc.sketchPlane(k.feature));
        const int i = refs::profileIndex(k);
        if (i < 0 || i >= int(profs.size())) continue;
        BRepBuilderAPI_MakeFace mf(profs[std::size_t(i)].wire, Standard_True);
        for (const auto& w : profs[std::size_t(i)].inner) { TopoDS_Wire h = w; h.Reverse(); mf.Add(h); }
        if (mf.IsDone()) out.push_back(mf.Face());
      } else if (refs::isCell(k) && k.kind == fc::Kind::Face && !base.isNull()) {
        const fc::Resolved r = base.resolve(k);
        if (r.conf != fc::Confidence::Lost && !r.shapes.empty() && r.one().ShapeType() == TopAbs_FACE)
          out.push_back(TopoDS::Face(r.one()));
      }
    } catch (...) {
    }
  }
  return out;
}

// The first pick that is a profile or a face, whichever it is.
inline bool pickFrame(const fc::Document& doc, const fc::Body& base,
                      const std::vector<fc::ElementKey>& picks, gp_Pnt& at, gp_Dir& n) {
  for (const auto& k : picks) {
    if (profileFrame(doc, k, at, n)) return true;
    if (faceFrame(base, k, at, n)) return true;
  }
  return false;
}

// The middle of a picked edge, and the direction INTO the material from it:
// the way a fillet or chamfer grows.
inline bool edgeFrame(const fc::Body& base, const fc::ElementKey& k, gp_Pnt& at, gp_Dir& in) {
  if (!refs::isCell(k) || k.kind != fc::Kind::Edge || base.isNull()) return false;
  const fc::Resolved r = base.resolve(k);
  if (r.conf == fc::Confidence::Lost || r.shapes.empty() || r.one().ShapeType() != TopAbs_EDGE)
    return false;
  try {
    const TopoDS_Edge e = TopoDS::Edge(r.one());
    BRepAdaptor_Curve c(e);
    at = c.Value(0.5 * (c.FirstParameter() + c.LastParameter()));
    TopTools_IndexedDataMapOfShapeListOfShape ef;
    TopExp::MapShapesAndAncestors(base.shape(), TopAbs_EDGE, TopAbs_FACE, ef);
    const int ix = ef.FindIndex(e);
    if (ix == 0) return false;
    gp_Vec sum(0, 0, 0);
    for (TopTools_ListOfShape::Iterator it(ef(ix)); it.More(); it.Next()) {
      gp_Dir n;
      if (normalAt(TopoDS::Face(it.Value()), at, n)) sum += gp_Vec(n);
    }
    if (sum.Magnitude() < 1e-9) return false;
    in = gp_Dir(-sum);
    return true;
  } catch (...) { return false; }
}

// The edges a round or a bevel is asked for: the edges picked, and for a
// picked face every edge round it.
inline std::vector<TopoDS_Edge> blendEdges(const fc::Body& base, const std::vector<fc::ElementKey>& picks) {
  std::vector<TopoDS_Edge> out;
  if (base.isNull()) return out;
  for (const auto& k : picks) {
    if (!refs::isCell(k)) continue;
    const fc::Resolved r = base.resolve(k);
    if (r.conf == fc::Confidence::Lost) continue;
    try {
      for (const TopoDS_Shape& s : r.shapes)
        for (TopExp_Explorer e(s, TopAbs_EDGE); e.More(); e.Next()) {
          const TopoDS_Edge edge = TopoDS::Edge(e.Current());
          if (BRep_Tool::Degenerated(edge)) continue;
          bool have = false;
          for (const auto& o : out) if (o.IsSame(edge)) { have = true; break; }
          if (!have) out.push_back(edge);
        }
    } catch (const Standard_Failure&) {}
  }
  return out;
}

// Where the arrow of a round or a bevel goes: on the first edge picked, or
// for a picked face on the longest edge round it -- a face is as good a pick
// as an edge, and there was no arrow for one.
inline bool blendFrame(const fc::Body& base, const std::vector<fc::ElementKey>& picks, gp_Pnt& at, gp_Dir& in) {
  for (const auto& k : picks)
    if (edgeFrame(base, k, at, in)) return true;
  // The longest first, and the first of those that will take an arrow: one
  // look at the body, not one for every edge of the face.
  std::vector<std::pair<double, TopoDS_Edge>> byLength;
  for (const TopoDS_Edge& e : blendEdges(base, picks)) {
    GProp_GProps g;
    BRepGProp::LinearProperties(e, g);
    byLength.emplace_back(g.Mass(), e);
  }
  std::stable_sort(byLength.begin(), byLength.end(), [](const auto& a, const auto& b) { return a.first > b.first + 1e-9; });
  for (const auto& [length, e] : byLength) {
    fc::ElementKey k;
    if (!base.keyOf(e, k)) continue;                 // a seam is no edge of the part
    if (edgeFrame(base, k, at, in)) return true;
  }
  return false;
}

// A round number no bigger than `mm`: 1, 2 or 5 times a power of ten in the
// unit the design is drawn in -- what a person would have typed.
inline double roundNumber(double mm) {
  const double k = fc::sketch::lengthUnit();
  const double shown = mm / k;
  if (!(shown > 0) || !std::isfinite(shown)) return mm;
  // (A hair is added so that exactly 0.1 is not taken for a little under it.)
  const double mag = std::pow(10.0, std::floor(std::log10(shown) + 1e-9));
  double best = mag;
  for (double step : {1.0, 2.0, 5.0})
    if (step * mag <= shown * (1 + 1e-9)) best = step * mag;
  return best * k;
}

// How much room there is at the edges a round or bevel is asked for: the
// shortest of each edge, the edges that run into its ends, and the faces
// either side of it (as the side of a square of the same area). A blend a
// tenth of that is one that can be seen and fits; one near half of it is
// about as big as will go. 0 when nothing picked can be measured.
inline double roomAtEdges(const fc::Body& base, const std::vector<fc::ElementKey>& picks) {
  const std::vector<TopoDS_Edge> edges = blendEdges(base, picks);
  if (edges.empty()) return 0;
  double room = 1e300;
  try {
    TopTools_IndexedDataMapOfShapeListOfShape ef, ve;
    TopExp::MapShapesAndAncestors(base.shape(), TopAbs_EDGE, TopAbs_FACE, ef);
    TopExp::MapShapesAndAncestors(base.shape(), TopAbs_VERTEX, TopAbs_EDGE, ve);
    auto lengthOf = [](const TopoDS_Shape& e) {
      GProp_GProps g;
      BRepGProp::LinearProperties(e, g);
      return g.Mass();
    };
    // Which way an edge runs at one of its ends.
    auto runsAt = [](const TopoDS_Edge& edge, const TopoDS_Vertex& v, gp_Vec& way) {
      try {
        BRepAdaptor_Curve c(edge);
        gp_Pnt at;
        c.D1(BRep_Tool::Parameter(v, edge), at, way);
        return way.Magnitude() > 1e-12;
      } catch (const Standard_Failure&) { return false; }
    };
    for (const TopoDS_Edge& e : edges) {
      // An arc is as roomy as it is wide, not as it is long: the quarter
      // turn of a round already there is a short edge, and measured by its
      // length the next round beside it started at a tenth of the first.
      double own = lengthOf(e);
      try {
        BRepAdaptor_Curve c(e);
        if (c.GetType() == GeomAbs_Circle) own = 2 * c.Circle().Radius();
      } catch (const Standard_Failure&) {}
      if (own > 1e-9) room = std::min(room, own);
      const int fi = ef.FindIndex(e);
      if (fi == 0) continue;
      for (TopTools_ListOfShape::Iterator f(ef(fi)); f.More(); f.Next()) {
        GProp_GProps g;
        BRepGProp::SurfaceProperties(f.Value(), g);
        if (g.Mass() > 1e-12) room = std::min(room, std::sqrt(g.Mass()));
        // The edges of this face that run into an end of the picked one.
        for (TopExp_Explorer v(e, TopAbs_VERTEX); v.More(); v.Next()) {
          const int vi = ve.FindIndex(v.Current());
          if (vi == 0) continue;
          for (TopTools_ListOfShape::Iterator o(ve(vi)); o.More(); o.Next()) {
            const TopoDS_Edge other = TopoDS::Edge(o.Value());
            if (other.IsSame(e) || BRep_Tool::Degenerated(other)) continue;
            if (BRep_Tool::IsClosed(other, TopoDS::Face(f.Value()))) continue;     // a seam
            bool onFace = false;
            for (TopExp_Explorer fe(f.Value(), TopAbs_EDGE); fe.More() && !onFace; fe.Next()) onFace = fe.Current().IsSame(other);
            if (!onFace) continue;
            // One that carries straight on from the picked edge (the arc of
            // a round it runs into, the next edge of a tangent chain) is not
            // across its way and takes no room from it.
            gp_Vec mine, its;
            if (runsAt(e, TopoDS::Vertex(v.Current()), mine) && runsAt(other, TopoDS::Vertex(v.Current()), its) &&
                std::fabs(mine.Dot(its)) > 0.985 * mine.Magnitude() * its.Magnitude())
              continue;
            const double l = lengthOf(other);
            if (l > 1e-9) room = std::min(room, l);
          }
        }
      }
    }
  } catch (const Standard_Failure&) { return 0; }
  return room < 1e299 ? room : 0;
}

// The size a round or bevel starts at for these picks.
inline bool blendSize(const fc::Body& base, const std::vector<fc::ElementKey>& picks, double& out) {
  const double room = roomAtEdges(base, picks);
  if (!(room > 0)) return false;
  out = roundNumber(room / 10);
  return out > 0;
}

// The smallest way across a body, by its bounds: what a wall thickness has
// to be small beside.
inline double leastExtent(const TopoDS_Shape& s) {
  if (s.IsNull()) return 0;
  Bnd_Box box;
  BRepBndLib::Add(s, box);
  if (box.IsVoid()) return 0;
  double x0, y0, z0, x1, y1, z1;
  box.Get(x0, y0, z0, x1, y1, z1);
  return std::min({x1 - x0, y1 - y0, z1 - z0});
}

// The plane a pick names: an origin plane, a construction plane, or a flat
// face of the model.
inline bool planeOf(const fc::Document& doc, const fc::Body& base, const fc::ElementKey& k, gp_Pln& out) {
  if (refs::isPlane(k)) {
    if (k.feature == 0) {
      static const gp_Ax3 o[3] = {gp_Ax3(gp_Pnt(), gp_Dir(0, 0, 1), gp_Dir(1, 0, 0)),
                                  gp_Ax3(gp_Pnt(), gp_Dir(0, -1, 0), gp_Dir(1, 0, 0)),
                                  gp_Ax3(gp_Pnt(), gp_Dir(1, 0, 0), gp_Dir(0, 1, 0))};
      out = gp_Pln(o[std::min<std::uint64_t>(k.seed, 2)]);
      return true;
    }
    for (const auto& d : doc.datums())
      if (d.id == k.feature && d.kind == fc::Datum::Kind::Plane) { out = gp_Pln(gp_Ax3(d.origin, d.normal, d.xdir)); return true; }
    return false;
  }
  gp_Pnt at; gp_Dir n;
  if (!faceFrame(base, k, at, n)) return false;
  try {
    const fc::Resolved r = base.resolve(k);
    if (r.shapes.empty() || BRepAdaptor_Surface(TopoDS::Face(r.one())).GetType() != GeomAbs_Plane) return false;
  } catch (const Standard_Failure&) { return false; }
  out = gp_Pln(at, n);
  return true;
}

// Body ids from body picks.
inline std::vector<fc::FeatureId> bodyIds(const std::vector<fc::ElementKey>& picks) {
  std::vector<fc::FeatureId> out;
  for (const auto& k : picks) if (refs::isBody(k)) out.push_back(k.feature);
  return out;
}

// The line a pick names: an origin or construction axis, a straight sketch
// line, or a straight (or circular: its axis) edge of the model.
inline bool axisOf(const fc::Document& doc, const fc::Body& base, const fc::ElementKey& k, gp_Ax1& out) {
  if (refs::isAxis(k)) {
    if (k.feature == 0) {
      static const gp_Dir d[3] = {gp_Dir(1, 0, 0), gp_Dir(0, 1, 0), gp_Dir(0, 0, 1)};
      out = gp_Ax1(gp_Pnt(), d[std::min<std::uint64_t>(k.seed, 2)]);
      return true;
    }
    for (const auto& d : doc.datums())
      if (d.id == k.feature && d.kind == fc::Datum::Kind::Axis) { out = gp_Ax1(d.origin, d.normal); return true; }
    return false;
  }
  if (refs::isCurve(k)) {
    const fc::Feature* f = doc.feature(k.feature);
    if (!f || !f->sketch) return false;
    double x1, y1, x2, y2;
    if (!f->sketch->lineOf(fc::sketch::EntityId(k.seed), x1, y1, x2, y2)) return false;
    const gp_Pln pl = doc.sketchPlane(k.feature);
    auto at = [&](double u, double v) {
      return pl.Location().Translated(gp_Vec(pl.Position().XDirection()) * u + gp_Vec(pl.Position().YDirection()) * v);
    };
    const gp_Pnt a = at(x1, y1), b = at(x2, y2);
    if (a.Distance(b) < 1e-9) return false;
    out = gp_Ax1(a, gp_Dir(gp_Vec(a, b)));
    return true;
  }
  if (!refs::isCell(k) || k.kind != fc::Kind::Edge || base.isNull()) return false;
  const fc::Resolved r = base.resolve(k);
  if (r.conf == fc::Confidence::Lost || r.shapes.empty()) return false;
  try {
    BRepAdaptor_Curve c(TopoDS::Edge(r.one()));
    if (c.GetType() == GeomAbs_Line) { out = c.Line().Position(); return true; }
    if (c.GetType() == GeomAbs_Circle) { out = c.Circle().Axis(); return true; }
  } catch (const Standard_Failure&) {}
  return false;
}

// The point a pick names: a vertex, a construction point or the origin, a
// sketch point, the centre of a circular edge or a sphere, or the middle of
// a straight edge.
inline bool pointOf(const fc::Document& doc, const fc::Body& base, const fc::ElementKey& k, gp_Pnt& out) {
  if (refs::isPoint(k)) {
    if (k.feature == 0) { out = gp_Pnt(); return true; }
    for (const auto& d : doc.datums())
      if (d.id == k.feature && d.kind == fc::Datum::Kind::Point) { out = d.origin; return true; }
    return false;
  }
  if (refs::isCurve(k)) {
    const fc::Feature* f = doc.feature(k.feature);
    if (!f || !f->sketch) return false;
    const auto* e = f->sketch->entity(fc::sketch::EntityId(k.seed));
    if (!e) return false;
    double u, v;
    const int part = (e->type == fc::sketch::GeomType::Circle || e->type == fc::sketch::GeomType::Arc) ? 2 : 0;
    if (!f->sketch->pointAt(e->id, part, u, v)) return false;
    const gp_Pln pl = doc.sketchPlane(k.feature);
    out = pl.Location().Translated(gp_Vec(pl.Position().XDirection()) * u + gp_Vec(pl.Position().YDirection()) * v);
    return true;
  }
  if (!refs::isCell(k) || base.isNull()) return false;
  const fc::Resolved r = base.resolve(k);
  if (r.conf == fc::Confidence::Lost || r.shapes.empty()) return false;
  try {
    const TopoDS_Shape& sh = r.one();
    if (sh.ShapeType() == TopAbs_VERTEX) { out = BRep_Tool::Pnt(TopoDS::Vertex(sh)); return true; }
    if (sh.ShapeType() == TopAbs_EDGE) {
      BRepAdaptor_Curve c(TopoDS::Edge(sh));
      if (c.GetType() == GeomAbs_Circle) { out = c.Circle().Location(); return true; }
      if (c.GetType() == GeomAbs_Ellipse) { out = c.Ellipse().Location(); return true; }
      out = c.Value((c.FirstParameter() + c.LastParameter()) / 2);
      return true;
    }
    if (sh.ShapeType() == TopAbs_FACE) {
      BRepAdaptor_Surface su(TopoDS::Face(sh));
      if (su.GetType() == GeomAbs_Sphere) { out = su.Sphere().Location(); return true; }
      GProp_GProps g;
      BRepGProp::SurfaceProperties(sh, g);
      out = g.CentreOfMass();
      return true;
    }
  } catch (const Standard_Failure&) {}
  return false;
}

// A point and the tangent at fraction t (0..1) along a picked curve: a
// sketch curve or a model edge.
inline bool alongCurve(const fc::Document& doc, const fc::Body& base, const fc::ElementKey& k, double t,
                       gp_Pnt& at, gp_Dir& tangent) {
  TopoDS_Edge edge;
  try {
    if (refs::isCurve(k)) {
      const fc::Feature* f = doc.feature(k.feature);
      if (!f || !f->sketch) return false;
      std::vector<fc::sketch::EntityId> one{fc::sketch::EntityId(k.seed)};
      const TopoDS_Wire w = fc::pathOf(*f->sketch, doc.sketchPlane(k.feature), &one);
      if (w.IsNull()) return false;
      TopExp_Explorer e(w, TopAbs_EDGE);
      if (!e.More()) return false;
      edge = TopoDS::Edge(e.Current());
    } else if (refs::isCell(k) && k.kind == fc::Kind::Edge) {
      const fc::Resolved r = base.resolve(k);
      if (r.conf == fc::Confidence::Lost || r.shapes.empty()) return false;
      edge = TopoDS::Edge(r.one());
    } else return false;
    BRepAdaptor_Curve c(edge);
    gp_Vec d;
    c.D1(c.FirstParameter() + (c.LastParameter() - c.FirstParameter()) * std::clamp(t, 0.0, 1.0), at, d);
    if (d.Magnitude() < 1e-12) return false;
    tangent = gp_Dir(d);
    return true;
  } catch (const Standard_Failure&) { return false; }
}

}  // namespace cmd::frames
