// Mesh bodies in the design (MeshSteps.hpp): the steps, the faces a mesh is
// drawn by, and the text it is kept in.
#include "MeshSteps.hpp"

#include <BRepBuilderAPI_Copy.hxx>
#include <BRep_Builder.hxx>
#include <Poly_Triangulation.hxx>
#include <Standard_Failure.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Face.hxx>
#include <gp_Ax1.hxx>
#include <gp_Pln.hxx>
#include <gp_Trsf.hxx>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <map>

namespace fc {

using mesh::TriMesh;

namespace {

// A mesh with more face groups than this is drawn as one face: a face each
// would be thousands of things for the canvas to keep, and nobody picks the
// ten-thousandth group of a scan by hand.
constexpr int kMostFaces = 4096;
// Round a corner shared by more triangles than this, each is shaded flat:
// looking through them all for each of them is the square of their number.
constexpr int kMostRound = 256;
// Triangles that bend from one another by more than this are shaded as a
// crease, not as a curve.
constexpr double kCrease = 40.0 * M_PI / 180.0;

std::string textOf(const Feature& f, const char* key) {
  const auto it = f.props.find(key);
  return it == f.props.end() ? std::string() : it->second;
}

FeatureId idOf(const std::string& s) { return FeatureId(std::strtoull(s.c_str(), nullptr, 10)); }

std::vector<int> numbersOf(const std::string& csv) {
  std::vector<int> out;
  for (FeatureId n : Document::idList(csv)) out.push_back(int(n));
  return out;
}

std::string faces(const TriMesh& m) {
  return countText(static_cast<long long>(m.t.size())) + (m.t.size() == 1 ? " face" : " faces");
}

std::string counted(long long n, const char* one, const char* many) { return countText(n) + " " + (n == 1 ? one : many); }

// The triangles of one drawn face as a triangulation of its own. Every
// triangle has its own three points, so that each corner can be shaded the
// way its triangle faces: smoothly where the mesh curves, sharply at a crease.
TopoDS_Face faceOf(const TriMesh& m, const std::vector<int>& triangles, const std::vector<gp_XYZ>& normal,
                   const std::vector<int>& first, const std::vector<int>& around, const std::vector<int>& faceOfTriangle) {
  const int n = int(triangles.size());
  Handle(Poly_Triangulation) tri = new Poly_Triangulation(3 * n, n, Standard_False, Standard_True);
  const double bend = std::cos(kCrease);
  for (int i = 0; i < n; ++i) {
    const int t = triangles[std::size_t(i)];
    const gp_XYZ& mine = normal[std::size_t(t)];
    const double own = mine.Modulus();
    for (int c = 0; c < 3; ++c) {
      const int v = m.t[std::size_t(t)][std::size_t(c)];
      tri->SetNode(3 * i + c + 1, gp_Pnt(m.v[std::size_t(v)]));
      // The mean of the triangles round this corner that belong to the same
      // face and do not bend away from this one: each weighs in by its area,
      // which is what the length of its cross product is.
      gp_XYZ sum = mine;
      const int from = first[std::size_t(v)], to = first[std::size_t(v) + 1];
      if (own > 0 && to - from <= kMostRound)
        for (int a = from; a < to; ++a) {
          const int u = around[std::size_t(a)];
          if (u == t || faceOfTriangle[std::size_t(u)] != faceOfTriangle[std::size_t(t)]) continue;
          const gp_XYZ& theirs = normal[std::size_t(u)];
          const double len = theirs.Modulus();
          if (len > 0 && theirs.Dot(mine) > bend * len * own) sum += theirs;
        }
      const double len = sum.Modulus();
      tri->SetNormal(3 * i + c + 1, len > 0 ? gp_Dir(sum) : gp_Dir(0, 0, 1));
    }
    tri->SetTriangle(i + 1, Poly_Triangle(3 * i + 1, 3 * i + 2, 3 * i + 3));
  }
  TopoDS_Face face;
  BRep_Builder().MakeFace(face, tri);
  return face;
}

void box(const TriMesh& m, gp_XYZ& lo, gp_XYZ& hi) {
  lo = hi = m.v.empty() ? gp_XYZ() : m.v.front();
  for (const gp_XYZ& p : m.v) {
    lo.SetCoord(std::min(lo.X(), p.X()), std::min(lo.Y(), p.Y()), std::min(lo.Z(), p.Z()));
    hi.SetCoord(std::max(hi.X(), p.X()), std::max(hi.Y(), p.Y()), std::max(hi.Z(), p.Z()));
  }
}

}  // namespace

std::string countText(long long n) {
  std::string digits = std::to_string(n < 0 ? -n : n), out;
  for (std::size_t i = 0; i < digits.size(); ++i) {
    if (i && (digits.size() - i) % 3 == 0) out += ',';
    out += digits[i];
  }
  return n < 0 ? "-" + out : out;
}

std::string meshToText(const TriMesh& m) {
  std::string out;
  return mesh::writeBytes(m, mesh::Format::PLYText, out) ? out : std::string();
}

bool meshFromText(const std::string& text, TriMesh& out) {
  return mesh::readBytes(text, mesh::Format::PLYText, out) && !out.empty();
}

MeshPart meshPart(TriMesh m) {
  MeshPart part;
  const int nt = int(m.t.size()), nv = int(m.v.size());

  // Which drawn face each triangle is on: its group's, or the one face.
  std::vector<int> faceOfTriangle(std::size_t(nt), 0);
  if (m.grouped()) {
    std::map<int, int> faceOfGroup;
    for (int g : m.group) faceOfGroup.emplace(g, 0);
    if (int(faceOfGroup.size()) <= kMostFaces) {
      for (auto& [group, face] : faceOfGroup) {
        face = int(part.groups.size());
        part.groups.push_back(group);
      }
      for (int t = 0; t < nt; ++t) faceOfTriangle[std::size_t(t)] = faceOfGroup[m.group[std::size_t(t)]];
    }
  }
  const int nf = std::max<int>(1, int(part.groups.size()));

  // Each triangle's normal, as long as twice its area; and for each point,
  // the triangles that meet there.
  std::vector<gp_XYZ> normal(std::size_t(nt), gp_XYZ(0, 0, 0));
  std::vector<int> first(std::size_t(nv) + 1, 0);
  for (int t = 0; t < nt; ++t) {
    const auto& c = m.t[std::size_t(t)];
    normal[std::size_t(t)] = (m.v[std::size_t(c[1])] - m.v[std::size_t(c[0])]).Crossed(m.v[std::size_t(c[2])] - m.v[std::size_t(c[0])]);
    for (int v : c) ++first[std::size_t(v) + 1];
  }
  for (int v = 0; v < nv; ++v) first[std::size_t(v) + 1] += first[std::size_t(v)];
  std::vector<int> around(std::size_t(3 * nt), 0), next(first.begin(), first.end() - 1);
  for (int t = 0; t < nt; ++t)
    for (int v : m.t[std::size_t(t)]) around[std::size_t(next[std::size_t(v)]++)] = t;

  std::vector<std::vector<int>> trianglesOf(static_cast<std::size_t>(nf));
  for (int t = 0; t < nt; ++t) trianglesOf[std::size_t(faceOfTriangle[std::size_t(t)])].push_back(t);
  BRep_Builder bb;
  TopoDS_Compound all;
  bb.MakeCompound(all);
  for (const auto& triangles : trianglesOf)
    if (!triangles.empty()) bb.Add(all, faceOf(m, triangles, normal, first, around, faceOfTriangle));
  part.shown = all;
  part.mesh = std::make_shared<const TriMesh>(std::move(m));
  return part;
}

std::string runMeshStep(const Feature& f, MeshParts& meshes, MeshStepIO& io) {
  const std::string op = textOf(f, "op");
  auto put = [&](FeatureId id, TriMesh m, const std::string& said) {
    MeshPart part = meshPart(std::move(m));
    part.said = said;
    part.saidBy = f.id;
    meshes[id] = std::move(part);
  };

  try {
    if (op == "file") {
      TriMesh m;
      if (!meshFromText(textOf(f, "mesh"), m)) return "Mesh is unreadable";
      // The file's numbers in millimetres, then stood up, then put in place.
      const double unit = f.p("unit", 1);
      if (!(unit > 0)) return "Unit is not above 0";
      if (unit != 1) mesh::scale(m, unit, unit, unit);
      if (f.p("flip") != 0) {
        gp_Trsf up;
        up.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(1, 0, 0)), M_PI / 2);
        mesh::transform(m, up);
      }
      if (f.p("centre") != 0 || f.p("ground") != 0) {
        gp_XYZ lo, hi;
        box(m, lo, hi);
        gp_XYZ by(0, 0, 0);
        if (f.p("centre") != 0) by = (lo + hi) * -0.5;
        if (f.p("ground") != 0) by.SetZ(-lo.Z());
        gp_Trsf move;
        move.SetTranslation(gp_Vec(by));
        mesh::transform(m, move);
      }
      put(f.id, std::move(m), "");
      meshes[f.id].said = faces(*meshes[f.id].mesh);
      return {};
    }

    if (op == "tessellate") {
      const FeatureId of = idOf(textOf(f, "bodies"));
      const TopoDS_Shape exact = io.exactBody ? io.exactBody(of) : TopoDS_Shape();
      if (exact.IsNull()) return meshes.count(of) ? "Already a mesh" : "Body is gone";
      // A copy is meshed: the mesher leaves its triangles on the shape it is
      // given, and the body would then be drawn by them, however coarse.
      const TopoDS_Shape copy = BRepBuilderAPI_Copy(exact, Standard_False, Standard_False).Shape();
      std::string why;
      TriMesh m = mesh::fromShape(copy, f.p("deviation", 0.1), f.p("angle", 0.5), &why);
      if (m.empty()) return why.empty() ? "Could not be meshed" : why;
      if (f.p("longest") > 0) mesh::splitLong(m, f.p("longest"));
      if (f.p("keep", 1) == 0) io.taken = of;
      const std::string said = faces(m);
      put(f.id, std::move(m), said);
      return {};
    }

    // Everything else acts on a mesh body that is there.
    const FeatureId target = idOf(textOf(f, "target"));
    const auto at = meshes.find(target);
    if (at == meshes.end() || !at->second.mesh) {
      if (io.exactBody && !io.exactBody(target).IsNull()) return "Not a mesh";
      return "Mesh is gone";
    }
    TriMesh m = *at->second.mesh;

    if (op == "repair") {
      mesh::RepairOptions o;
      o.weldWithin = std::max(f.p("join", 1e-6), 0.0);
      o.fill = f.p("fill", 1) != 0;
      o.widestHole = std::max(f.p("widest"), 0.0);
      o.smallestPiece = std::max(f.p("smallest"), 0.0);
      const mesh::RepairReport r = mesh::repair(m, o);
      if (m.empty()) return "Nothing left";
      // The two things it did most worth saying, the holes first.
      std::vector<std::string> did;
      if (r.holesFilled) did.push_back(counted(r.holesFilled, "hole filled", "holes filled"));
      if (r.holesLeft) did.push_back(counted(r.holesLeft, "hole left", "holes left"));
      if (r.piecesRemoved) did.push_back(counted(r.piecesRemoved, "piece removed", "pieces removed"));
      if (r.turned) did.push_back(counted(r.turned, "face turned", "faces turned"));
      if (r.degenerate + r.duplicate) did.push_back(counted(r.degenerate + r.duplicate, "face dropped", "faces dropped"));
      if (r.welded) did.push_back(counted(r.welded, "point joined", "points joined"));
      std::string said = did.empty() ? "Nothing to repair" : did.front();
      if (did.size() > 1) said += ", " + did[1];
      if (!r.closed && !r.holesLeft) said += ", not closed";
      put(target, std::move(m), said);
    } else if (op == "reduce") {
      mesh::ReduceOptions o;
      const int mode = int(f.p("mode"));
      // What was typed is what is done, or it is refused: a count below the
      // four faces a closed mesh needs, or a share outside 0 to 1, was
      // quietly taken for the nearest value that could be used.
      if (mode == 0) {
        if (f.p("count") < 4) return "Faces: 4 or more";
        o.triangles = int(std::lround(f.p("count")));
      } else if (mode == 1) {
        if (!(f.p("share") > 0 && f.p("share") <= 1)) return "Share: above 0, to 1";
        o.ratio = f.p("share");
      } else {
        if (!(f.p("tolerance") > 0)) return "Tolerance is not above 0";
        o.deviation = f.p("tolerance");
      }
      o.creaseDeg = f.p("crease", 30 * M_PI / 180) * 180 / M_PI;
      mesh::reduce(m, o);
      if (m.empty()) return "Nothing left";
      const std::string said = faces(m);
      put(target, std::move(m), said);
    } else if (op == "remesh") {
      if (!(f.p("edge") > 0)) return "Edge is not above 0";
      mesh::remesh(m, f.p("edge"), std::max(1, int(std::lround(f.p("passes", 5)))), f.p("sharp", 30 * M_PI / 180) * 180 / M_PI);
      if (m.empty()) return "Nothing left";
      const std::string said = faces(m);
      put(target, std::move(m), said);
    } else if (op == "smooth") {
      const int passes = std::max(1, int(std::lround(f.p("passes", 10))));
      mesh::smooth(m, passes, 0.5, -0.53, true, numbersOf(textOf(f, "groups")));
      put(target, std::move(m), counted(passes, "pass", "passes"));
    } else if (op == "cut") {
      const gp_Pnt on(f.planeOrigin.XYZ() + f.planeNormal.XYZ() * f.p("offset"));
      const int keep = int(f.p("keep"));
      const bool cap = f.p("cap", 1) != 0;
      if (keep == 2) {
        TriMesh behind, front;
        mesh::splitByPlane(m, gp_Pln(on, f.planeNormal), cap, behind, front);
        if (behind.empty() || front.empty()) return "Plane misses the mesh";
        put(target, std::move(behind), "2 bodies");
        put(f.id, std::move(front), "2 bodies");
      } else {
        TriMesh cut = keep == 3 ? mesh::scoreByPlane(m, gp_Pln(on, f.planeNormal))
                                : mesh::cutByPlane(m, gp_Pln(on, keep == 1 ? f.planeNormal.Reversed() : f.planeNormal), cap);
        if (cut.empty()) return "Nothing left";
        const std::string said = faces(cut);
        put(target, std::move(cut), said);
      }
    } else if (op == "shell") {
      if (f.p("thickness") == 0) return "Thickness is 0";
      TriMesh walled = mesh::thicken(m, f.p("thickness"));
      if (walled.empty()) return "Could not be shelled";
      const std::string said = faces(walled);
      put(target, std::move(walled), said);
    } else if (op == "combine") {
      const auto tools = Document::idList(textOf(f, "tools"));
      if (tools.empty()) return "No tool";
      const int how = int(f.p("how"));
      std::vector<TriMesh> all{m};
      for (FeatureId id : tools) {
        const auto tool = meshes.find(id);
        if (id == target || tool == meshes.end() || !tool->second.mesh)
          return io.exactBody && !io.exactBody(id).IsNull() ? "Not a mesh" : "Tool is gone";
        all.push_back(*tool->second.mesh);
      }
      TriMesh made;
      if (how == 3) made = mesh::join(all);
      else {
        // Each wound outward first: turned the other way, a closed mesh is
        // taken for an open one.
        for (TriMesh& part : all) mesh::windOutward(part);
        made = all.front();
        for (std::size_t i = 1; i < all.size(); ++i) {
          std::string why;
          made = mesh::combine(made, all[i], how == 1 ? mesh::BoolOp::Cut : how == 2 ? mesh::BoolOp::Common : mesh::BoolOp::Join, &why);
          if (made.empty()) return why.empty() ? "Could not be combined" : why;
        }
      }
      if (made.empty()) return "Nothing left";
      if (f.p("keep") == 0) for (FeatureId id : tools) meshes.erase(id);
      const std::string said = faces(made);
      put(target, std::move(made), said);
    } else if (op == "separate") {
      std::vector<TriMesh> parts = f.p("by") != 0 ? mesh::separateGroups(m) : mesh::separate(m);
      if (parts.size() < 2) return f.p("by") != 0 ? "One face group only" : "One piece only";
      const std::string said = counted(static_cast<long long>(parts.size()), "body", "bodies");
      // The first keeps the body's name; the rest are this step's, told
      // apart the way the pieces of a split exact body are.
      for (std::size_t i = 0; i < parts.size(); ++i)
        put(i == 0 ? target : f.id + FeatureId(i - 1) * (FeatureId(1) << 20), std::move(parts[i]), said);
    } else if (op == "reverse") {
      const auto groups = numbersOf(textOf(f, "groups"));
      long long turned = 0;
      if (groups.empty()) {
        mesh::reverse(m);
        turned = static_cast<long long>(m.t.size());
      } else {
        for (int g : groups) turned += mesh::reverseTriangles(m, mesh::trianglesOf(m, g));
        if (!turned) return "Face group is gone";
      }
      put(target, std::move(m), counted(turned, "face turned", "faces turned"));
    } else if (op == "scale") {
      const double sx = f.p("sx", 1), sy = f.p("sy", 1), sz = f.p("sz", 1);
      if (sx == 0 || sy == 0 || sz == 0) return "Factor is 0";
      // (An odd number of negative factors turns a mesh inside out, and
      // mesh::scale puts that right itself: turned again here, a mesh
      // mirrored by a factor of -1 came out facing inward.)
      mesh::scale(m, sx, sy, sz, gp_XYZ(f.p("ox"), f.p("oy"), f.p("oz")));
      put(target, std::move(m), "Scaled");
    } else if (op == "move") {
      gp_Trsf by;
      by.SetTranslation(gp_Vec(f.p("dx"), f.p("dy"), f.p("dz")));
      if (std::fabs(f.p("angle")) > 1e-12) {
        gp_Trsf turn;
        turn.SetRotation(gp_Ax1(gp_Pnt(f.p("ox"), f.p("oy"), f.p("oz")), f.axisDir), f.p("angle"));
        by = by * turn;                  // turned about the point, then moved
      }
      mesh::transform(m, by);
      if (f.p("copy") != 0) put(f.id, std::move(m), "Copied");
      else put(target, std::move(m), "Moved");
    } else if (op == "groups") {
      const int n = mesh::groupByAngle(m, f.p("angle", 20 * M_PI / 180) * 180 / M_PI);
      put(target, std::move(m), counted(n, "face group", "face groups"));
    } else if (op == "erase") {
      const auto groups = numbersOf(textOf(f, "groups"));
      if (groups.empty()) return "No face group";
      long long gone = 0;
      for (int g : groups) gone += mesh::deleteGroup(m, g, f.p("fill") != 0);
      if (!gone) return "Face group is gone";
      if (m.empty()) return "Nothing left";
      put(target, std::move(m), counted(gone, "face removed", "faces removed"));
    } else if (op == "solid") {
      std::string why;
      io.made = mesh::meshBody(f.id, m, f.p("merge", 1) != 0, &why);
      if (io.made.isNull()) return why.empty() ? "Mesh does not convert" : why;
      if (f.p("keep") == 0) meshes.erase(target);
    } else {
      return "Unknown mesh step";
    }
  } catch (const Standard_Failure&) {
    return "Mesh step failed";
  }
  return {};
}

FeatureId Document::addMesh(const std::string& op, const std::map<std::string, std::string>& props,
                            const std::vector<std::pair<std::string, double>>& values) {
  static const std::map<std::string, std::string> kNames = {
      {"file", "Mesh"}, {"tessellate", "Tessellate"}, {"repair", "Repair"}, {"reduce", "Reduce"},
      {"remesh", "Remesh"}, {"smooth", "Smooth"}, {"cut", "PlaneCut"}, {"shell", "MeshShell"},
      {"combine", "MeshCombine"}, {"separate", "Separate"}, {"reverse", "Reverse"}, {"scale", "MeshScale"},
      {"move", "MeshMove"}, {"groups", "FaceGroups"}, {"erase", "Erase"}, {"solid", "ToSolid"}};
  Feature f;
  f.id = myNextId++;
  f.kind = FeatureKind::Mesh;
  const auto named = kNames.find(op);
  f.name = (named == kNames.end() ? std::string("Mesh") : named->second) + std::to_string(f.id);
  f.props = props;
  f.props["op"] = op;
  for (const auto& [name, value] : values) f.params.push_back({name, value, {}});
  myFeatures.push_back(f);
  return f.id;
}

}  // namespace fc
