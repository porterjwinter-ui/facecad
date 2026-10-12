#include "Interop.hpp"
#include "MeshOps.hpp"
#include "Watch.hpp"

#include <BRepAdaptor_Surface.hxx>
#include <BRepBuilderAPI_Sewing.hxx>
#include <BRepBuilderAPI_MakeSolid.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepCheck_Shell.hxx>
#include <BRepLib.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRepTools.hxx>
#include <BRep_Builder.hxx>
#include <IGESControl_Reader.hxx>
#include <IGESControl_Writer.hxx>
#include <BRep_Tool.hxx>
#include <Poly_Triangulation.hxx>
#include <StlAPI_Reader.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Face.hxx>
#include "Features.hpp"
#include <cstdint>
#include <fstream>
#include <sstream>
#include <STEPControl_Reader.hxx>
#include <STEPControl_Writer.hxx>
#include <StlAPI_Writer.hxx>
#include <ShapeFix_Shape.hxx>
#include <ShapeUpgrade_UnifySameDomain.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopoDS.hxx>

#include <algorithm>
#include <array>
#include <cctype>

namespace fc {
namespace {

std::string lowerExt(const std::string& p) {
  auto dot = p.find_last_of('.');
  if (dot == std::string::npos) return {};
  std::string e = p.substr(dot);
  std::transform(e.begin(), e.end(), e.begin(),
                 [](unsigned char c){ return std::tolower(c); });
  return e;
}

bool readAny(const std::string& path, TopoDS_Shape& out, std::string& err) {
  const std::string e = lowerExt(path);
  try {
    if (e == ".brep") {
      BRep_Builder b;
      if (!BRepTools::Read(out, path.c_str(), b)) { err = "cannot read BREP"; return false; }
      return true;
    }
    if (e == ".step" || e == ".stp") {
      STEPControl_Reader r;
      if (r.ReadFile(path.c_str()) != IFSelect_RetDone) { err = "cannot read STEP"; return false; }
      r.TransferRoots();
      out = r.OneShape();
      if (out.IsNull()) { err = "STEP contained no shape"; return false; }
      return true;
    }
    if (e == ".stl") {
      // A mesh: every triangle a face, sewn into a closed shell and then a
      // solid when it closes. Fine for a reference body; not for editing.
      StlAPI_Reader r;
      TopoDS_Shape mesh;
      if (!r.Read(mesh, path.c_str())) { err = "cannot read STL"; return false; }
      BRepBuilderAPI_Sewing sew(1e-6);
      sew.Add(mesh);
      sew.Perform();
      out = sew.SewedShape();
      if (out.IsNull()) return false;
      // Each closed skin is a solid, however many the file holds: with more
      // than one they all stayed surfaces. One that does not close stays the
      // surface it is.
      std::vector<TopoDS_Shape> parts;
      for (TopExp_Explorer x(out, TopAbs_SHELL); x.More(); x.Next()) {
        const TopoDS_Shell sh = TopoDS::Shell(x.Current());
        TopoDS_Shape part = sh;
        if (BRepCheck_Shell(sh).Closed() == BRepCheck_NoError) {
          BRepBuilderAPI_MakeSolid ms(sh);
          if (ms.IsDone()) {
            TopoDS_Solid solid = ms.Solid();
            BRepLib::OrientClosedSolid(solid);
            part = solid;
          }
        }
        parts.push_back(part);
      }
      for (TopExp_Explorer x(out, TopAbs_FACE, TopAbs_SHELL); x.More(); x.Next()) parts.push_back(x.Current());
      if (parts.size() == 1) out = parts.front();
      else if (parts.size() > 1) {
        BRep_Builder bb;
        TopoDS_Compound all;
        bb.MakeCompound(all);
        for (const auto& p : parts) bb.Add(all, p);
        out = all;
      }
      return !out.IsNull();
    }
    if (e == ".iges" || e == ".igs") {
      IGESControl_Reader r;
      if (r.ReadFile(path.c_str()) != IFSelect_RetDone) { err = "cannot read IGES"; return false; }
      r.TransferRoots();
      out = r.OneShape();
      if (out.IsNull()) { err = "IGES contained no shape"; return false; }
      return true;
    }
  } catch (const Standard_Failure& f) {
    err = f.GetMessageString() ? f.GetMessageString() : "kernel error while reading";
    return false;
  }
  err = "unsupported file type: " + e;
  return false;
}

// Heal, then unify. Both are required and the order matters: ShapeFix repairs
// tolerance and orientation damage, UnifySameDomain then merges the coplanar
// splits that block push-pull.
TopoDS_Shape healSolid(const TopoDS_Shape& in, bool& wasHealed, bool& wasUnified,
                       bool& stillInvalid) {
  TopoDS_Shape s = in;
  wasHealed = wasUnified = stillInvalid = false;

  bool validBefore = false;
  try { validBefore = BRepCheck_Analyzer(s).IsValid() == Standard_True; } catch (...) {}

  if (!validBefore) {
    try {
      Handle(ShapeFix_Shape) fix = new ShapeFix_Shape(s);
      fix->Perform();
      TopoDS_Shape f = fix->Shape();
      if (!f.IsNull()) { s = f; wasHealed = true; }
    } catch (...) {}
  }

  const std::size_t before = [&]{
    TopTools_IndexedMapOfShape m; TopExp::MapShapes(s, TopAbs_FACE, m); return (std::size_t)m.Extent();
  }();
  try {
    ShapeUpgrade_UnifySameDomain u;
    TopoDS_Shape r = unifySafely(s, u);
    if (!r.IsNull()) {
      TopTools_IndexedMapOfShape m; TopExp::MapShapes(r, TopAbs_FACE, m);
      if ((std::size_t)m.Extent() < before) wasUnified = true;
      s = r;
    }
  } catch (...) {}

  try { stillInvalid = !(BRepCheck_Analyzer(s).IsValid() == Standard_True); }
  catch (...) { stillInvalid = true; }
  return s;
}

}  // namespace

namespace {
// The bodies in what a file held: every solid, every shell that is not part
// of a solid, and the loose faces, sewn into as few skins as they make. A
// file with a part and a surface beside it is both, not the part alone.
std::vector<TopoDS_Shape> bodiesIn(const TopoDS_Shape& raw, int& solids, int& surfaces) {
  std::vector<TopoDS_Shape> out;
  solids = surfaces = 0;
  if (raw.IsNull()) return out;
  for (TopExp_Explorer e(raw, TopAbs_SOLID); e.More(); e.Next()) { out.push_back(e.Current()); ++solids; }
  for (TopExp_Explorer e(raw, TopAbs_SHELL, TopAbs_SOLID); e.More(); e.Next()) { out.push_back(e.Current()); ++surfaces; }
  std::vector<TopoDS_Shape> loose;
  for (TopExp_Explorer e(raw, TopAbs_FACE, TopAbs_SHELL); e.More(); e.Next()) loose.push_back(e.Current());
  if (loose.size() == 1) { out.push_back(loose.front()); ++surfaces; }
  else if (loose.size() > 1) {
    TopoDS_Shape sewn;
    try {
      BRepBuilderAPI_Sewing sew(1e-6);
      for (const auto& f : loose) sew.Add(f);
      sew.Perform();
      sewn = sew.SewedShape();
    } catch (const Standard_Failure&) { sewn.Nullify(); }
    if (sewn.IsNull()) {
      for (const auto& f : loose) { out.push_back(f); ++surfaces; }
    } else if (sewn.ShapeType() == TopAbs_SHELL || sewn.ShapeType() == TopAbs_FACE) {
      out.push_back(sewn); ++surfaces;
    } else {
      for (TopExp_Explorer e(sewn, TopAbs_SHELL); e.More(); e.Next()) { out.push_back(e.Current()); ++surfaces; }
      for (TopExp_Explorer e(sewn, TopAbs_FACE, TopAbs_SHELL); e.More(); e.Next()) { out.push_back(e.Current()); ++surfaces; }
    }
  }
  return out;
}
}  // namespace

ImportReport importFile(const std::string& path, FeatureId id,
                        std::vector<Body>& out) {
  ImportReport rep;
  TopoDS_Shape raw;
  if (!readAny(path, raw, rep.error)) return rep;

  int nSolids = 0, nSurfaces = 0;
  const std::vector<TopoDS_Shape> solids = bodiesIn(raw, nSolids, nSurfaces);
  nSolids = 0;

  for (std::size_t i = 0; i < solids.size(); ++i) {
    bool healed=false, unified=false, invalid=false;
    TopoDS_Shape s = healSolid(solids[i], healed, unified, invalid);
    if (healed)  rep.healed++;
    if (unified) rep.unified++;
    if (invalid) rep.stillInvalid++;
    // Counted as what it is now: a closed skin of a mesh file comes out of
    // the healing a solid, and was reported as a surface.
    if (TopExp_Explorer(s, TopAbs_SOLID).More()) ++nSolids;

    // Name every face. An imported body has no feature graph to regenerate
    // from, so its names are anchored to the import itself: stable for the
    // life of the import, and honestly no longer than that.
    FeatureBuilder b(id);
    b.setShape(s);
    TopTools_IndexedMapOfShape faces;
    TopExp::MapShapes(s, TopAbs_FACE, faces);
    for (int k = 1; k <= faces.Extent(); ++k) {
      ElementKey key;
      key.feature = id;
      key.kind    = Kind::Face;
      key.prov    = Provenance::Primitive;
      // Seeded on geometry, not on position in the map, so re-importing the
      // same file yields the same names even if OCCT's iteration changes.
      key.seed = hashCombine(static_cast<std::uint64_t>(i) + 1,
                             geometricDiscriminator(faces(k)));
      b.bind(key, faces(k));
    }
    b.deriveLowerCells();
    out.push_back(b.take());
  }
  rep.solids = nSolids;
  rep.surfaces = static_cast<int>(solids.size()) - nSolids;

  rep.ok = !solids.empty();
  if (!rep.ok && rep.error.empty()) rep.error = "the file holds no solids or surfaces";
  return rep;
}

ImportReport readHealed(const std::string& path, TopoDS_Shape& out) {
  ImportReport rep;
  TopoDS_Shape raw;
  if (!readAny(path, raw, rep.error)) return rep;
  int nSolids = 0, nSurfaces = 0;
  const std::vector<TopoDS_Shape> solids = bodiesIn(raw, nSolids, nSurfaces);
  nSolids = 0;
  BRep_Builder bb;
  TopoDS_Compound c;
  bb.MakeCompound(c);
  for (const auto& sol : solids) {
    bool healed = false, unified = false, invalid = false;
    const TopoDS_Shape h = healSolid(sol, healed, unified, invalid);
    if (healed) rep.healed++;
    if (unified) rep.unified++;
    if (invalid) rep.stillInvalid++;
    if (TopExp_Explorer(h, TopAbs_SOLID).More()) ++nSolids;
    bb.Add(c, h);
  }
  out = c;
  rep.solids = nSolids;
  rep.surfaces = static_cast<int>(solids.size()) - nSolids;
  rep.ok = !solids.empty();
  if (!rep.ok && rep.error.empty()) rep.error = "the file holds no solids or surfaces";
  return rep;
}

Body nameImported(FeatureId id, const TopoDS_Shape& compound) {
  // Loose faces were sewn when the file was read; what is loose now is a
  // surface of one face, and stays one.
  std::vector<TopoDS_Shape> solids;
  for (TopExp_Explorer e(compound, TopAbs_SOLID); e.More(); e.Next()) solids.push_back(e.Current());
  for (TopExp_Explorer e(compound, TopAbs_SHELL, TopAbs_SOLID); e.More(); e.Next()) solids.push_back(e.Current());
  for (TopExp_Explorer e(compound, TopAbs_FACE, TopAbs_SHELL); e.More(); e.Next()) solids.push_back(e.Current());
  if (solids.empty()) return Body();
  // All of them in one body from the start. (Named one at a time and joined
  // to the rest one at a time, an import of several hundred solids took
  // seconds, and took them again at every rebuild.)
  TopoDS_Shape whole = solids.front();
  if (solids.size() > 1) {
    BRep_Builder bb;
    TopoDS_Compound c;
    bb.MakeCompound(c);
    for (const auto& s : solids) bb.Add(c, s);
    whole = c;
  }
  FeatureBuilder b(id);
  b.setShape(whole);
  for (std::size_t i = 0; i < solids.size(); ++i) {
    TopTools_IndexedMapOfShape faces;
    TopExp::MapShapes(solids[i], TopAbs_FACE, faces);
    for (int k = 1; k <= faces.Extent(); ++k) {
      ElementKey key;
      key.feature = id;
      key.kind    = Kind::Face;
      key.prov    = Provenance::Primitive;
      key.seed = hashCombine(static_cast<std::uint64_t>(i) + 1, geometricDiscriminator(faces(k)));
      b.bind(key, faces(k));
    }
  }
  b.deriveLowerCells();
  return b.take();
}

std::string shapeToText(const TopoDS_Shape& s) {
  std::ostringstream os;
  BRepTools::Write(s, os);
  return os.str();
}

bool shapeFromText(const std::string& text, TopoDS_Shape& out) {
  try {
    std::istringstream is(text);
    BRep_Builder b;
    BRepTools::Read(out, is, b);
    return !out.IsNull();
  } catch (const Standard_Failure&) { return false; }
}

bool exportIGES(const std::string& path, const Body& b) {
  if (b.isNull()) return false;
  try {
    IGESControl_Writer w("MM", 1);
    if (!w.AddShape(b.shape())) return false;
    w.ComputeModel();
    return w.Write(path.c_str()) == Standard_True;
  } catch (const Standard_Failure&) { return false; }
}

bool exportBREP(const std::string& path, const Body& b) {
  if (b.isNull()) return false;
  try { return BRepTools::Write(b.shape(), path.c_str()) == Standard_True; }
  catch (const Standard_Failure&) { return false; }
}

namespace {

// Triangles of a shape in model space, per solid (or one group for a shell).
struct Mesh { std::vector<gp_Pnt> v; std::vector<std::array<int, 3>> t; };

std::vector<Mesh> meshOf(const TopoDS_Shape& s, double deflection) {
  BRepMesh_IncrementalMesh(s, deflection, Standard_False, 0.35, Standard_True);
  // Every body: the solids, and the surface bodies beside them (a shell that
  // belongs to no solid, a face that belongs to no shell). Solids alone, a
  // design with a solid and a surface was exported without its surface.
  std::vector<TopoDS_Shape> parts;
  for (TopExp_Explorer e(s, TopAbs_SOLID); e.More(); e.Next()) parts.push_back(e.Current());
  for (TopExp_Explorer e(s, TopAbs_SHELL, TopAbs_SOLID); e.More(); e.Next()) parts.push_back(e.Current());
  for (TopExp_Explorer e(s, TopAbs_FACE, TopAbs_SHELL); e.More(); e.Next()) parts.push_back(e.Current());
  if (parts.empty()) parts.push_back(s);
  std::vector<Mesh> out;
  for (const auto& part : parts) {
    Mesh m;
    for (TopExp_Explorer f(part, TopAbs_FACE); f.More(); f.Next()) {
      const TopoDS_Face face = TopoDS::Face(f.Current());
      TopLoc_Location loc;
      Handle(Poly_Triangulation) tri = BRep_Tool::Triangulation(face, loc);
      if (tri.IsNull()) continue;
      const int base = int(m.v.size());
      for (int i = 1; i <= tri->NbNodes(); ++i) m.v.push_back(tri->Node(i).Transformed(loc.Transformation()));
      const bool rev = face.Orientation() == TopAbs_REVERSED;
      for (int i = 1; i <= tri->NbTriangles(); ++i) {
        int a, b, c;
        tri->Triangle(i).Get(a, b, c);
        if (rev) std::swap(b, c);
        m.t.push_back({base + a - 1, base + b - 1, base + c - 1});
      }
    }
    // Each face brought its own points, those along a shared edge twice
    // over: left so, the OBJ or 3MF of a solid was open along every edge --
    // not watertight to a slicer, and "Not closed" when it was read back.
    // Joined as MeshOps joins them, and the triangles a joined pole leaves
    // with two corners the same dropped.
    if (!m.t.empty()) {
      mesh::TriMesh joined;
      for (const gp_Pnt& p : m.v) joined.v.push_back(p.XYZ());
      for (const auto& t : m.t) joined.t.push_back(t);
      mesh::weld(joined, 1e-7);
      m.v.clear();
      m.t.clear();
      for (const gp_XYZ& p : joined.v) m.v.emplace_back(p);
      for (const auto& t : joined.t)
        if (t[0] != t[1] && t[1] != t[2] && t[0] != t[2]) m.t.push_back(t);
    }
    if (!m.t.empty()) out.push_back(std::move(m));
  }
  return out;
}

std::uint32_t crc32(const std::string& d) {
  static std::uint32_t table[256];
  static bool init = false;
  if (!init) {
    for (std::uint32_t i = 0; i < 256; ++i) {
      std::uint32_t c = i;
      for (int k = 0; k < 8; ++k) c = c & 1 ? 0xEDB88320u ^ (c >> 1) : c >> 1;
      table[i] = c;
    }
    init = true;
  }
  std::uint32_t c = 0xFFFFFFFFu;
  for (unsigned char ch : d) c = table[(c ^ ch) & 0xFF] ^ (c >> 8);
  return c ^ 0xFFFFFFFFu;
}

// A zip with STORED (uncompressed) entries: all a 3MF reader requires.
bool writeZip(const std::string& path, const std::vector<std::pair<std::string, std::string>>& files) {
  std::ofstream o(path, std::ios::binary);
  if (!o) return false;
  auto u16 = [&](std::uint16_t v) { o.put(char(v & 0xFF)); o.put(char(v >> 8)); };
  auto u32 = [&](std::uint32_t v) { for (int i = 0; i < 4; ++i) o.put(char((v >> (8 * i)) & 0xFF)); };
  struct Entry { std::string name; std::uint32_t crc, size, offset; };
  std::vector<Entry> entries;
  for (const auto& [name, data] : files) {
    Entry e{name, crc32(data), std::uint32_t(data.size()), std::uint32_t(o.tellp())};
    u32(0x04034b50); u16(20); u16(0); u16(0); u16(0); u16(0x21);
    u32(e.crc); u32(e.size); u32(e.size); u16(std::uint16_t(name.size())); u16(0);
    o << name << data;
    entries.push_back(e);
  }
  const std::uint32_t cd = std::uint32_t(o.tellp());
  for (const auto& e : entries) {
    u32(0x02014b50); u16(20); u16(20); u16(0); u16(0); u16(0); u16(0x21);
    u32(e.crc); u32(e.size); u32(e.size); u16(std::uint16_t(e.name.size()));
    u16(0); u16(0); u16(0); u16(0); u32(0); u32(e.offset);
    o << e.name;
  }
  const std::uint32_t cdSize = std::uint32_t(o.tellp()) - cd;
  u32(0x06054b50); u16(0); u16(0); u16(std::uint16_t(entries.size())); u16(std::uint16_t(entries.size()));
  u32(cdSize); u32(cd); u16(0);
  return bool(o);
}

}  // namespace

bool exportOBJ(const std::string& path, const Body& b, double deflection) {
  if (b.isNull()) return false;
  try {
    std::ofstream o(path);
    if (!o) return false;
    o << "# facecad\n";
    o.precision(9);
    int base = 1, n = 0;
    for (const Mesh& m : meshOf(b.shape(), deflection)) {
      o << "o body" << ++n << "\n";
      for (const gp_Pnt& p : m.v) o << "v " << p.X() << ' ' << p.Y() << ' ' << p.Z() << "\n";
      for (const auto& t : m.t) o << "f " << t[0] + base << ' ' << t[1] + base << ' ' << t[2] + base << "\n";
      base += int(m.v.size());
    }
    return bool(o);
  } catch (const Standard_Failure&) { return false; }
}

bool export3MF(const std::string& path, const Body& b, double deflection) {
  if (b.isNull()) return false;
  try {
    std::ostringstream model;
    model.precision(9);
    model << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n"
             "<model unit=\"millimeter\" xml:lang=\"en-US\" "
             "xmlns=\"http://schemas.microsoft.com/3dmanufacturing/core/2015/02\">\n<resources>\n";
    int id = 0;
    const auto meshes = meshOf(b.shape(), deflection);
    for (const Mesh& m : meshes) {
      model << "<object id=\"" << ++id << "\" type=\"model\"><mesh><vertices>\n";
      for (const gp_Pnt& p : m.v) model << "<vertex x=\"" << p.X() << "\" y=\"" << p.Y() << "\" z=\"" << p.Z() << "\"/>\n";
      model << "</vertices><triangles>\n";
      for (const auto& t : m.t) model << "<triangle v1=\"" << t[0] << "\" v2=\"" << t[1] << "\" v3=\"" << t[2] << "\"/>\n";
      model << "</triangles></mesh></object>\n";
    }
    model << "</resources>\n<build>\n";
    for (int i = 1; i <= id; ++i) model << "<item objectid=\"" << i << "\"/>\n";
    model << "</build>\n</model>\n";
    const std::string types =
        "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n"
        "<Types xmlns=\"http://schemas.openxmlformats.org/package/2006/content-types\">"
        "<Default Extension=\"rels\" ContentType=\"application/vnd.openxmlformats-package.relationships+xml\"/>"
        "<Default Extension=\"model\" ContentType=\"application/vnd.ms-package.3dmanufacturing-3dmodel+xml\"/>"
        "</Types>";
    const std::string rels =
        "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n"
        "<Relationships xmlns=\"http://schemas.openxmlformats.org/package/2006/relationships\">"
        "<Relationship Target=\"/3D/3dmodel.model\" Id=\"rel0\" "
        "Type=\"http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel\"/></Relationships>";
    return id > 0 && writeZip(path, {{"[Content_Types].xml", types}, {"_rels/.rels", rels},
                                     {"3D/3dmodel.model", model.str()}});
  } catch (const Standard_Failure&) { return false; }
}

bool exportSTEP(const std::string& path, const Body& b) {
  if (b.isNull()) return false;
  try {
    STEPControl_Writer w;
    if (w.Transfer(b.shape(), STEPControl_AsIs) != IFSelect_RetDone) return false;
    return w.Write(path.c_str()) == IFSelect_RetDone;
  } catch (const Standard_Failure&) { return false; }
}

bool exportSTL(const std::string& path, const Body& b, double deflection) {
  if (b.isNull()) return false;
  try {
    BRepMesh_IncrementalMesh mesh(b.shape(), deflection, Standard_False, 0.5, Standard_True);
    StlAPI_Writer w;
    return w.Write(b.shape(), path.c_str()) == Standard_True;
  } catch (const Standard_Failure&) { return false; }
}

}  // namespace fc
