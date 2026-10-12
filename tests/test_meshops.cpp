// Triangle meshes: to and from exact shapes, in and out of files, measured,
// mended, reworked, cut and combined. Every check is against something known
// some other way -- the exact shape the mesh was made from, the bytes a file
// format lays down, a volume worked out by hand.

#include "MeshOps.hpp"
#include "Numbers.hpp"

#include <BRepGProp.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakeSphere.hxx>
#include <GProp_GProps.hxx>
#include <TopExp_Explorer.hxx>
#include <gp_Ax3.hxx>
#include <gp_Pln.hxx>
#include <gp_Trsf.hxx>
#include <gp_Vec.hxx>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <set>
#include <string>
#include <vector>

namespace fm = fc::mesh;
using fm::TriMesh;

static int failures = 0;
static void check(bool ok, const std::string& what) {
  std::printf("  %-76s %s\n", what.c_str(), ok ? "ok" : "FAIL");
  if (!ok) failures++;
}

static std::string num(double v) { return fc::numberText(std::round(v * 1e6) / 1e6); }
static std::string count(std::size_t n) { return std::to_string(n); }

static double exactVolume(const TopoDS_Shape& s) {
  GProp_GProps g;
  BRepGProp::VolumeProperties(s, g);
  return g.Mass();
}
static double exactArea(const TopoDS_Shape& s) {
  GProp_GProps g;
  BRepGProp::SurfaceProperties(s, g);
  return g.Mass();
}
static int facesIn(const TopoDS_Shape& s) {
  int n = 0;
  for (TopExp_Explorer e(s, TopAbs_FACE); e.More(); e.Next()) ++n;
  return n;
}

// The same triangles in the same order, each with its corners in the same
// places in the same order. (Not the same numbering of points: an STL has
// none to keep.)
static bool sameTriangles(const TriMesh& a, const TriMesh& b, double within) {
  if (a.t.size() != b.t.size()) return false;
  for (std::size_t i = 0; i < a.t.size(); ++i)
    for (std::size_t k = 0; k < 3; ++k)
      if ((a.v[a.t[i][k]] - b.v[b.t[i][k]]).Modulus() > within) return false;
  return true;
}

static std::string unhex(const char* h) {
  auto digit = [](char c) { return c <= '9' ? c - '0' : c - 'a' + 10; };
  std::string out;
  for (std::size_t i = 0; h[i] && h[i + 1]; i += 2) out.push_back(char(digit(h[i]) * 16 + digit(h[i + 1])));
  return out;
}
static std::uint32_t u16(const std::string& s, std::size_t at) {
  return std::uint32_t(static_cast<unsigned char>(s[at])) | (std::uint32_t(static_cast<unsigned char>(s[at + 1])) << 8);
}
static std::uint32_t u32(const std::string& s, std::size_t at) { return u16(s, at) | (u16(s, at + 2) << 16); }
static float f32(const std::string& s, std::size_t at) {
  const std::uint32_t u = u32(s, at);
  float f = 0;
  std::memcpy(&f, &u, 4);
  return f;
}
static bool holds(const std::string& text, const std::string& part) { return text.find(part) != std::string::npos; }

// The group of the face of a grouped mesh that looks along `way`.
static int groupFacing(const TriMesh& m, const gp_XYZ& way) {
  for (std::size_t i = 0; i < m.t.size(); ++i) {
    const gp_XYZ n = (m.v[m.t[i][1]] - m.v[m.t[i][0]]).Crossed(m.v[m.t[i][2]] - m.v[m.t[i][0]]);
    if (n.Modulus() > 0 && n.Dot(way) > 0.999 * n.Modulus()) return m.group[i];
  }
  return -1;
}
static bool boxIs(const fm::Measure& m, const gp_XYZ& lo, const gp_XYZ& hi) {
  return (m.lo - lo).Modulus() < 1e-9 && (m.hi - hi).Modulus() < 1e-9;
}

// A zip as its format lays it down: the first entry at the very start, a
// list of entries at the end that says where each one is, how long, and what
// its bytes add up to -- and every one of those true.
static bool zipIsSound(const std::string& z, int& entries, std::string& modelText) {
  if (z.size() < 22 || u32(z, 0) != 0x04034b50u) return false;
  const std::size_t end = z.size() - 22;
  if (u32(z, end) != 0x06054b50u) return false;
  entries = int(u16(z, end + 10));
  std::size_t at = u32(z, end + 16);
  if (at + u32(z, end + 12) != end) return false;
  for (int i = 0; i < entries; ++i) {
    if (at + 46 > z.size() || u32(z, at) != 0x02014b50u) return false;
    const std::uint32_t crc = u32(z, at + 16), size = u32(z, at + 24), local = u32(z, at + 42);
    const std::uint32_t nameLen = u16(z, at + 28);
    const std::string name = z.substr(at + 46, nameLen);
    if (u16(z, at + 10) != 0 || u32(z, at + 20) != size) return false;        // stored: as long packed as not
    if (local + 30 > z.size() || u32(z, local) != 0x04034b50u || u32(z, local + 14) != crc || u16(z, local + 26) != nameLen)
      return false;
    const std::string data = z.substr(local + 30 + nameLen + u16(z, local + 28), size);
    if (data.size() != size || fm::crc32(data) != crc) return false;
    if (name == "3D/3dmodel.model") modelText = data;
    at += 46 + nameLen + u16(z, at + 30) + u16(z, at + 32);
  }
  return at == end;
}

// A 3MF from another hand: its entries deflated, its unit centimetres, and
// its one object -- a corner cut off a unit cube -- moved by (1, 2, 3).
static const char* otherHands3MF =
    "504b030414000000080000002100223e494dc40000003e010000130000005b436f6e74656e745f54797065735d2e786d6c85"
    "d0d14ac4301085e17b9f22e47669535d1091b67be1ea13ac0f3024d336ec641292e912df5eb6ab0822787ff83f38fda10652"
    "17ccc5471ef47ddb69856ca3f33c0ffafdf4d63ce9c378d79f3e121655037119f422929e8d2976c100a58d09b9069a620e20"
    "a58d793609ec1966340f5df7686c64419646ae0d3df6479c602551af55906f6e462a5abddc86576bd09012790be2239b0bbb"
    "5f4af325b41969db94c5a7b2ab81b4f95308d121fd43849fecde05e075022b6bf63c377bb705be01b3fd317e02504b030414"
    "000000080000002100f78620cfb5000000030100000b0000005f72656c732f2e72656c7365cfc16ac3301004d07bbf42ecbd"
    "5a3986108a655f4aa1d7e27c8090d7b288a4159252dcbf2f2d04127299dbbc6186698f417c53a99e93864e2a10942c2f3e39"
    "0de7f9e3f504d3f8327c5130cd73aa9bcf55ec31a4aa616b2dbf2156bb51345572a6b4c7b07289a655c9c56136f6621ce141"
    "a923967b03c60753cca6386a1ab07fc77e89bc5090ff09e273d150282810f34fa6a7d9e86de1ca6b9396e35fd7a4eb6a6cbb"
    "169f1c1e54d7a3ea6e26e038e0c399f117504b0304140000000800000021005f0e3c2d20010000550200001000000033442f"
    "33646d6f64656c2e6d6f64656c7d914d6ec3201085f73ec568f631c656a52a0267d70bb43980832709958108b0e5f4f495a1"
    "6e1ab58d908611ef9b1f3dc46e36034ce4837656222f2b04b2caf5da9e24eedf5e36cfb86b0b615c4f038c5647898a6cd486"
    "227984d90cdba15b58b29bfd6b7ab041e239c6cb96b1a0ce64ba501aadbc0bee184be50c6b7ad3d9f1d8a9387a6d4f4c394f"
    "acaef813ab6a6c0be129b8d12b0a6d21dce19d5404dd4be408f17a218969196c85a1706ec5443eea0c2f29cd304bac10ae29"
    "7e2c91dd69fc8196ebf8032dd7f1a4b1efd9227addd9d390d658739878e2a75a628d30356bdd5f00cf40f32fd064a0fe0df0"
    "bb11b903bb2d2458368a652f17f1a7c387510f7d5b081dc9404656b77d67c3d17923914395ceede650c3d7a8b5034b1fd316"
    "9f504b0102140314000000080000002100223e494dc40000003e0100001300000000000000000000008001000000005b436f"
    "6e74656e745f54797065735d2e786d6c504b0102140314000000080000002100f78620cfb5000000030100000b0000000000"
    "0000000000008001f50000005f72656c732f2e72656c73504b01021403140000000800000021005f0e3c2d20010000550200"
    "001000000000000000000000008001d301000033442f33646d6f64656c2e6d6f64656c504b05060000000003000300b80000"
    "00210300000000";

int main() {
  std::printf("triangle meshes\n");
  std::string why;

  const TopoDS_Shape box = BRepPrimAPI_MakeBox(10, 10, 10).Shape();
  const TopoDS_Shape sphere = BRepPrimAPI_MakeSphere(10).Shape();
  const TriMesh cube = fm::fromShape(box, 0.1, 0.5, &why);
  const TriMesh ball = fm::fromShape(sphere, 0.01, 0.2, &why);
  const gp_Pln middle(gp_Ax3(gp_Pnt(0, 0, 5), gp_Dir(0, 0, 1), gp_Dir(1, 0, 0)));

  std::printf("\n-- a cube and a sphere as triangles\n");
  {
    const fm::Measure c = fm::measure(cube);
    check(c.triangles == 12 && c.vertices == 8, "a cube is twelve triangles on eight points (" + count(cube.t.size()) +
                                                    " on " + count(cube.v.size()) + ")");
    check(c.closed && c.consistent && c.pieces == 1 && c.openEdges == 0 && c.crowdedEdges == 0,
          "closed, in one piece, every triangle facing the same way as its neighbours");
    check(c.degenerate == 0 && c.duplicateVertices == 0, "no triangle without area, no point said twice");
    check(std::fabs(c.volume - 1000) < 1e-6 && std::fabs(c.area - 600) < 1e-6,
          "its volume and area are the cube's (" + num(c.volume) + ", " + num(c.area) + ")");
    check((c.lo - gp_XYZ(0, 0, 0)).Modulus() < 1e-9 && (c.hi - gp_XYZ(10, 10, 10)).Modulus() < 1e-9, "and so is the box it fits in");
    check(cube.grouped() && std::set<int>(cube.group.begin(), cube.group.end()).size() == 6,
          "its triangles are in six groups, one for each face it came from");

    const fm::Measure b = fm::measure(ball);
    const double volume = exactVolume(sphere), area = exactArea(sphere);
    check(b.closed && b.consistent && b.pieces == 1, "a sphere closes too: its seam and its poles are joined (" +
                                                         count(ball.t.size()) + " triangles)");
    check(b.volume < volume && b.volume > volume * 0.99, "its volume is the sphere's, less what the flats cut off (" +
                                                             num(b.volume) + " of " + num(volume) + ")");
    check(b.area < area && b.area > area * 0.99, "and its area likewise (" + num(b.area) + " of " + num(area) + ")");
    TriMesh inside = ball;
    fm::reverse(inside);
    check(fm::measure(inside).volume < 0, "turned inside out, its volume is negative: the sign says which way it faces");
  }

  std::printf("\n-- every kind of file, there and back\n");
  {
    struct Kind {
      fm::Format  format;
      const char* name;
      double      within;        // an STL of the binary kind keeps seven digits
      bool        groups;
    };
    const Kind kinds[] = {{fm::Format::STL, "STL", 1e-5, false},    {fm::Format::STLText, "STL as text", 1e-12, false},
                          {fm::Format::OBJ, "OBJ", 1e-12, true},     {fm::Format::PLY, "PLY", 1e-12, true},
                          {fm::Format::PLYText, "PLY as text", 1e-12, true}, {fm::Format::ThreeMF, "3MF", 1e-12, false},
                          {fm::Format::OFF, "OFF", 1e-12, false}};
    for (const Kind& k : kinds) {
      bool same = true;
      std::size_t length = 0;
      for (const TriMesh* m : {&cube, &ball}) {
        std::string bytes;
        TriMesh back;
        same = same && fm::writeBytes(*m, k.format, bytes, &why) && fm::readBytes(bytes, k.format, back, &why);
        same = same && back.v.size() == m->v.size() && sameTriangles(*m, back, k.within);
        if (k.groups) same = same && back.group == m->group;
        length += bytes.size();
      }
      check(same, std::string(k.name) + ": a cube and a sphere come back as they went (" + count(length) + " bytes)");
    }

    const std::string path = (std::filesystem::temp_directory_path() / "facecad_test_meshops.3mf").string();
    TriMesh back;
    const bool wrote = fm::writeFile(path, ball, fm::Format::Unknown, &why);
    const bool read = wrote && fm::readFile(path, back, &why);
    std::error_code ignored;
    std::filesystem::remove(path, ignored);
    check(read && sameTriangles(ball, back, 1e-12), "through a file on disk, its kind taken from its name");
    check(!fm::readFile("/nowhere/at/all.stl", back, &why) && why == "Cannot open file" && back.empty(),
          "a file that is not there is refused, in a few words (" + why + ")");

    // What other writers put in these files.
    TriMesh obj;
    const bool objRead = fm::readBytes("# a square, three ways\nv 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\nvn 0 0 1\nvt 0 0\n"
                                       "f 1/1/1 2/1/1 3/1/1 4/1/1\nf -4//1 -3//1 -2//1\nf 1/1 2/1 3/1\n",
                                       fm::Format::OBJ, obj, &why);
    check(objRead && obj.v.size() == 4 && obj.t.size() == 4 && obj.t[2] == obj.t[0] && obj.t[3] == obj.t[0],
          "OBJ: corners with textures and normals, corners counted from the end, a four-sided face made two");
    TriMesh ply;
    const bool plyRead = fm::readBytes("ply\nformat ascii 1.0\ncomment a square\nelement vertex 4\nproperty float x\n"
                                       "property float y\nproperty float z\nproperty uchar red\nelement face 1\n"
                                       "property list uchar uint vertex_indices\nend_header\n"
                                       "0 0 0 255\n1 0 0 255\n1 1 0 255\n0 1 0 255\n4 0 1 2 3\n",
                                       fm::Format::PLY, ply, &why);
    check(plyRead && ply.v.size() == 4 && ply.t.size() == 2 && std::fabs(fm::measure(ply).area - 1) < 1e-12,
          "PLY: properties it has no use for are passed over, a four-sided face made two");
    TriMesh off;
    const bool offRead = fm::readBytes("OFF\n# a square\n4 1 0\n0 0 0\n1 0 0\n1 1 0\n0 1 0\n4 0 1 2 3 255 0 0\n", fm::Format::OFF, off, &why);
    check(offRead && off.v.size() == 4 && off.t.size() == 2, "OFF: a comment, and a colour after a face's corners");
    TriMesh bad;
    check(!fm::readBytes("OFF\n3 1 0\n0 0 0\n1 0 0\n0 1 0\n3 0 1 7\n", fm::Format::OFF, bad, &why) && bad.empty() &&
              why == "File is damaged",
          "a triangle naming a point the file does not hold is refused (" + why + ")");
  }

  std::printf("\n-- the bytes of a 3MF, a GLB and a USDA\n");
  {
    check(fm::crc32("123456789") == 0xCBF43926u, "the checksum of 123456789 is the one every zip agrees on");
    const std::string text = "a mesh is points and triangles; a mesh is points and triangles";
    std::string out;
    check(fm::inflate(unhex("4b54c84d2dce50c82c5628c8cfcc2b295648cc4b512829ca4ccc4bcf492db65648c42b0f00"), out) && out == text,
          "a deflated run of bytes unpacks (the code every deflater knows)");
    check(fm::inflate(unhex("013e00c1ff61206d65736820697320706f696e747320616e6420747269616e676c65733b2061206d6573682069732070"
                            "6f696e747320616e6420747269616e676c6573"), out) && out == text,
          "and so does one that was stored as it was");
    check(!fm::inflate(unhex("4b54c84d2dce50c82c5628c8cfcc2b29"), out), "one cut short is refused, not half unpacked");

    std::string zip, model;
    int entries = 0;
    const bool wrote = fm::writeBytes(cube, fm::Format::ThreeMF, zip, &why);
    check(wrote && zipIsSound(zip, entries, model) && entries == 3,
          "3MF: a zip of three entries, each where the list says and with the checksum it says");
    check(holds(model, "unit=\"millimeter\"") && holds(model, "<vertex x=\"10\" y=\"10\" z=\"10\"/>") && holds(model, "<item objectid=\"1\"/>"),
          "its model is in millimetres, holds the cube's corners, and is listed to be built");

    TriMesh corner;
    const bool read = fm::readBytes(unhex(otherHands3MF), fm::Format::ThreeMF, corner, &why);
    const fm::Measure mc = fm::measure(corner);
    check(read && mc.vertices == 4 && mc.triangles == 4 && mc.closed, "a 3MF from another writer, its entries deflated, is read" +
                                                                         std::string(read ? "" : ": " + why));
    check(read && std::fabs(mc.volume - 1000.0 / 6) < 1e-9 && (mc.lo - gp_XYZ(10, 20, 30)).Modulus() < 1e-9,
          "its centimetres are millimetres here, and it is where its build item moved it (" + num(mc.volume) + ")");

    std::string glb;
    const bool wroteGlb = fm::writeBytes(cube, fm::Format::GLB, glb, &why);
    bool laidOut = wroteGlb && glb.size() > 28 && glb.size() % 4 == 0 && u32(glb, 0) == 0x46546C67u && u32(glb, 4) == 2 &&
                   u32(glb, 8) == glb.size() && u32(glb, 16) == 0x4E4F534Au && u32(glb, 12) % 4 == 0;
    std::string json;
    std::size_t bin = 0, binLength = 0;
    if (laidOut) {
      json = glb.substr(20, u32(glb, 12));
      bin = 20 + u32(glb, 12);
      laidOut = bin + 8 <= glb.size() && u32(glb, bin + 4) == 0x004E4942u;
      if (laidOut) binLength = u32(glb, bin);
      laidOut = laidOut && binLength % 4 == 0 && bin + 8 + binLength == glb.size();
    }
    check(laidOut, "GLB: its magic, its version, its own length, and two chunks that fill it exactly, each a multiple of four long");
    // A cube's faces meet at sharp edges, so each face has its own four
    // points: twenty-four, with a normal each, and thirty-six corners.
    check(laidOut && binLength == 24 * 12 * 2 + 36 * 4 && holds(json, "\"count\":24") && holds(json, "\"count\":36") &&
              holds(json, "\"byteLength\":" + count(binLength)),
          "its buffer is as long as its points, normals and corners make it (" + count(binLength) + " bytes)");
    bool inBox = laidOut;
    for (std::size_t i = 0; inBox && i < 24 * 3; ++i) {
      const float v = f32(glb, bin + 8 + i * 4);
      inBox = v >= 0.0f && v <= 10.0f;
    }
    bool unitNormals = laidOut;
    for (std::size_t i = 0; unitNormals && i < 24; ++i) {
      const std::size_t at = bin + 8 + 24 * 12 + i * 12;
      const double l = std::sqrt(double(f32(glb, at)) * f32(glb, at) + double(f32(glb, at + 4)) * f32(glb, at + 4) +
                                 double(f32(glb, at + 8)) * f32(glb, at + 8));
      unitNormals = std::fabs(l - 1) < 1e-6;
    }
    check(inBox && unitNormals && holds(json, "\"min\":[") && holds(json, "\"max\":[10,10,10]"),
          "its points are the cube's, its normals of length one, and the bounds it states are theirs");

    std::string usda;
    const bool wroteUsda = fm::writeBytes(cube, fm::Format::USDA, usda, &why);
    check(wroteUsda && usda.compare(0, 9, "#usda 1.0") == 0 && holds(usda, "metersPerUnit = 0.001") && holds(usda, "upAxis = \"Z\"") &&
              holds(usda, "def Mesh \"Mesh\""),
          "USDA: a text that says what it is, that a unit is a millimetre and that Z is up");
    check(holds(usda, "int[] faceVertexCounts = [3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3, 3]\n") &&
              std::count(usda.begin(), usda.end(), '(') == 1 + 8 && holds(usda, "(10, 10, 10)"),
          "with one mesh in it: twelve faces of three corners, on eight points");
  }

  std::printf("\n-- a damaged cube, mended\n");
  {
    // One triangle taken out, two turned to face inward, and every triangle
    // given three points of its own, as a careless writer leaves them.
    TriMesh hurt;
    for (std::size_t i = 0; i < cube.t.size(); ++i) {
      if (i == 5) continue;
      std::array<int, 3> t = cube.t[i];
      if (i == 0 || i == 8) std::swap(t[1], t[2]);
      const int base = int(hurt.v.size());
      for (int p : t) hurt.v.push_back(cube.v[p]);
      hurt.t.push_back({base, base + 1, base + 2});
    }
    const fm::Measure before = fm::measure(hurt);
    check(!before.closed && before.duplicateVertices == 33 - 8 && before.pieces == 11,
          "before: eleven loose triangles, twenty-five points said more than once");
    const fm::RepairReport r = fm::repair(hurt);
    const fm::Measure after = fm::measure(hurt);
    check(r.welded == 25 && r.turned == 2 && r.holesFilled == 1 && r.holesLeft == 0 && r.closed,
          "mended: " + count(std::size_t(r.welded)) + " points joined, " + count(std::size_t(r.turned)) + " triangles turned, " +
              count(std::size_t(r.holesFilled)) + " hole covered");
    check(after.closed && after.consistent && after.triangles == 12 && after.vertices == 8 && std::fabs(after.volume - 1000) < 1e-6,
          "it is the cube again: closed, facing outward, 1000 in volume (" + num(after.volume) + ")");

    TriMesh twice = cube;
    twice.t.push_back(twice.t[3]);
    twice.group.push_back(twice.group[3]);
    check(fm::dropDuplicates(twice) == 1 && twice.t.size() == 12, "a triangle said twice is said once");
    TriMesh inward = cube;
    fm::reverse(inward);
    check(fm::windOutward(inward) == 12 && std::fabs(fm::measure(inward).volume - 1000) < 1e-6,
          "a cube that is whole but inside out is turned, all twelve triangles of it");

    // A cube with a hollow in it: the hollow's skin faces into the hollow,
    // and that is right.
    TriMesh hollowSkin = cube;
    fm::scale(hollowSkin, 0.2, 0.2, 0.2, gp_XYZ(5, 5, 5));
    fm::reverse(hollowSkin);
    TriMesh hollow = fm::join({cube, hollowSkin});
    check(fm::measure(hollow).pieces == 2 && fm::windOutward(hollow) == 0 && std::fabs(fm::measure(hollow).volume - 992) < 1e-6,
          "a hollow inside a cube is left facing into itself (" + num(fm::measure(hollow).volume) + ")");
    const fm::ShapeResult hollowSolid = fm::toShape(hollow, fm::ShapeKind::FlatMerged);
    check(hollowSolid.solid && hollowSolid.sound && hollowSolid.faces == 12 && std::fabs(exactVolume(hollowSolid.shape) - 992) < 1e-6,
          "and as an exact shape is one solid with a hollow, twelve faces, 992 in volume");

    TriMesh speck = cube;
    fm::scale(speck, 0.01, 0.01, 0.01, gp_XYZ(50, 50, 50));
    TriMesh withSpeck = fm::join({cube, speck});
    check(fm::removeSmall(withSpeck, 1.0) == 1 && fm::measure(withSpeck).pieces == 1 && withSpeck.v.size() == 8,
          "a speck beside the cube is taken away, and its points with it");
  }

  std::printf("\n-- fewer triangles, and smoother ones\n");
  {
    TriMesh few = ball;
    fm::ReduceOptions o;
    o.ratio = 0.1;
    const int left = fm::reduce(few, o);
    const fm::Measure m = fm::measure(few);
    double worst = 0;
    for (const gp_XYZ& p : few.v) worst = std::max(worst, std::fabs(p.Modulus() - 10));
    check(left == m.triangles && left * 10 <= int(ball.t.size()) + 10 && left * 20 >= int(ball.t.size()),
          "a sphere reduced to a tenth of its triangles (" + count(ball.t.size()) + " to " + count(few.t.size()) + ")");
    check(m.closed && m.consistent && m.pieces == 1, "is still one closed skin");
    check(worst < 0.3 && m.volume > exactVolume(sphere) * 0.93,
          "and still the sphere: no point more than 3% of the radius off it (" + num(worst) + "), volume " + num(m.volume));

    fm::ReduceOptions none;
    none.ratio = 0.1;
    TriMesh sharp = cube;
    check(fm::reduce(sharp, none) == 12 && std::fabs(fm::measure(sharp).volume - 1000) < 1e-9,
          "a cube has nothing to give: every point of it is a corner");

    // Noise: every point moved in or out by up to half a percent -- and each
    // by an amount that has nothing to do with its neighbour's. (The sine of
    // the point's number alone would be a slow wave along each row of the
    // mesh, which is a shape, not noise, and which smoothing rightly keeps.)
    TriMesh rough = ball;
    for (std::size_t i = 0; i < rough.v.size(); ++i) {
      const double wave = std::sin(double(i) * 12.9898) * 43758.5453;
      rough.v[i] *= 1 + 0.005 * (2 * (wave - std::floor(wave)) - 1);
    }
    auto spread = [](const TriMesh& m, double& mean) {
      mean = 0;
      for (const gp_XYZ& p : m.v) mean += p.Modulus();
      mean /= double(m.v.size());
      double sum = 0;
      for (const gp_XYZ& p : m.v) sum += (p.Modulus() - mean) * (p.Modulus() - mean);
      return std::sqrt(sum / double(m.v.size()));
    };
    double meanBefore = 0, meanAfter = 0;
    const double roughBefore = spread(rough, meanBefore);
    fm::smooth(rough, 10);
    const double roughAfter = spread(rough, meanAfter);
    const double kept = fm::measure(rough).volume / fm::measure(ball).volume;
    check(roughAfter < roughBefore * 0.6, "smoothing takes the noise off a sphere (" + num(roughBefore) + " to " + num(roughAfter) + ")");
    check(std::fabs(meanAfter - 10) < 0.1 && std::fabs(kept - 1) < 0.01,
          "without shrinking it: its radius is " + num(meanAfter) + ", its volume " + num(kept * 100) + "% of what it was");

    TriMesh four = cube;
    fm::subdivideMidpoint(four);
    const fm::Measure mf = fm::measure(four);
    check(mf.triangles == 48 && mf.closed && std::fabs(mf.volume - 1000) < 1e-9, "each triangle made four: 48, and the cube unchanged");
    TriMesh round = cube;
    fm::subdivideLoop(round, 2);
    const fm::Measure mr = fm::measure(round);
    check(mr.triangles == 192 && mr.closed && mr.consistent && mr.volume < 900 && mr.volume > 300,
          "made four and rounded, twice: 192, closed, and smaller than the cube (" + num(mr.volume) + ")");

    TriMesh even = cube;
    fm::remesh(even, 2.5, 5);
    const fm::Measure me = fm::measure(even);
    double sum = 0;
    int edges = 0;
    for (const auto& t : even.t)
      for (int k = 0; k < 3; ++k) {
        sum += (even.v[t[k]] - even.v[t[(k + 1) % 3]]).Modulus();
        ++edges;
      }
    const double mean = edges ? sum / edges : 0;
    check(me.closed && me.consistent && me.triangles > 100 && std::fabs(me.volume - 1000) < 1e-6,
          "a cube remeshed to edges of 2.5 is the same cube, its sharp edges where they were (" + count(even.t.size()) + " triangles)");
    check(mean > 2.5 * 0.6 && mean < 2.5 * 1.4, "and its edges are about that long (" + num(mean) + " on average)");
    // One face of the cube on its own: an open square. Each corner of it has
    // just two open edges, and is a corner all the same.
    const std::vector<TriMesh> squares = fm::separateGroups(cube);
    TriMesh sheet = squares.empty() ? TriMesh() : squares[0];
    fm::remesh(sheet, 2.5, 5);
    const fm::Measure msq = fm::measure(sheet);
    check(msq.triangles > 16 && msq.pieces == 1 && msq.consistent && std::fabs(msq.area - 100) < 1e-6 &&
              std::fabs((msq.hi - msq.lo).Modulus() - 10 * std::sqrt(2.0)) < 1e-9,
          "an open square remeshed is the same square: its four corners are not folded away (" + num(msq.area) + ")");
  }

  std::printf("\n-- cut by a plane\n");
  {
    TriMesh below, above;
    fm::splitByPlane(cube, middle, true, below, above);
    const fm::Measure mb = fm::measure(below), ma = fm::measure(above);
    check(mb.closed && mb.consistent && std::fabs(mb.volume - 500) < 1e-6 && std::fabs(mb.hi.Z() - 5) < 1e-9,
          "a cube cut through the middle: the half behind the plane is closed, 500 in volume (" + num(mb.volume) + ")");
    check(ma.closed && ma.consistent && std::fabs(ma.volume - 500) < 1e-6 && std::fabs(ma.lo.Z() - 5) < 1e-9,
          "and so is the half in front (" + num(ma.volume) + ")");
    const TriMesh open = fm::cutByPlane(cube, middle, false);
    const fm::Measure mo = fm::measure(open);
    check(!mo.closed && mo.openEdges == 8 && std::fabs(mo.area - 300) < 1e-6,
          "left open, the cut is an edge all the way round and the skin is a bottom and four half sides");

    // The open half given a wall 1 thick: an inner skin 8 by 8 by 4, and a
    // rim round the top joining the two.
    const TriMesh walled = fm::thicken(open, 1);
    const fm::Measure mw = fm::measure(walled);
    check(mw.closed && mw.consistent && std::fabs(mw.volume - (500 - 8 * 8 * 4)) < 1e-6,
          "that open half thickened by 1 is a closed tray, 244 in volume (" + num(mw.volume) + ")");

    TriMesh moved = cube;
    gp_Trsf shift;
    shift.SetTranslation(gp_Vec(20, 0, 0));
    fm::transform(moved, shift);
    const std::vector<TriMesh> parts = fm::separate(fm::join({moved, cube}));
    check(parts.size() == 2 && std::fabs(fm::measure(parts[0]).lo.X()) < 1e-9 && std::fabs(fm::measure(parts[1]).lo.X() - 20) < 1e-9 &&
              std::fabs(fm::measure(parts[1]).volume - 1000) < 1e-6,
          "two cubes joined into one mesh come apart again as two, in the order of where they are");
    TriMesh wide = cube;
    fm::scale(wide, 2, 1, 1);
    TriMesh flipped = cube;
    fm::scale(flipped, -1, 1, 1);
    check(std::fabs(fm::measure(wide).volume - 2000) < 1e-6 && std::fabs(fm::measure(flipped).volume - 1000) < 1e-6,
          "stretched to twice as wide it is 2000; mirrored it still faces outward");
  }

  std::printf("\n-- the line a plane cuts\n");
  {
    const TopoDS_Shape post = BRepPrimAPI_MakeCylinder(10, 30).Shape();
    const TriMesh cyl = fm::fromShape(post, 0.01, 0.2, &why);
    const gp_Pln across(gp_Ax3(gp_Pnt(0, 0, 15), gp_Dir(0, 0, 1), gp_Dir(1, 0, 0)));
    const std::vector<fm::Outline> cut = fm::section(cyl, across);
    bool round = cut.size() == 1 && cut[0].closed && cut[0].points.size() == cut[0].flat.size() && cut[0].points.size() >= 8;
    double nearest = 1e9, furthest = 0;
    if (round)
      for (std::size_t i = 0; i < cut[0].points.size(); ++i) {
        const double r = std::hypot(cut[0].flat[i].first, cut[0].flat[i].second);
        nearest = std::min(nearest, r);
        furthest = std::max(furthest, r);
        round = round && std::fabs(cut[0].points[i].Z() - 15) < 1e-9;
      }
    check(round && furthest < 10 + 1e-9 && nearest > 10 - 0.011,
          "a cylinder cut across: one closed line, on the plane, within the meshing of its radius (" + num(nearest) + " to " + num(furthest) + ")");
    const std::vector<fm::FitPiece> fitted = round ? fm::fit(cut[0], 0.02) : std::vector<fm::FitPiece>();
    check(fitted.size() == 1 && fitted[0].kind == fm::FitPiece::Kind::Circle && std::fabs(fitted[0].r - 10) < 0.02 &&
              std::hypot(fitted[0].cx, fitted[0].cy) < 0.02 && fitted[0].ccw,
          "fitted, it is one circle of radius 10 about the axis, going counter-clockwise round the material" +
              std::string(fitted.size() == 1 ? " (" + num(fitted[0].r) + ")" : ""));

    // Half the cylinder, and its cut: a half round and a straight side.
    const TriMesh half = fm::cutByPlane(cyl, gp_Pln(gp_Ax3(gp_Pnt(0, 0, 0), gp_Dir(0, 1, 0), gp_Dir(1, 0, 0))), true);
    const std::vector<fm::Outline> dee = fm::section(half, across);
    std::vector<fm::FitPiece> pieces;
    if (dee.size() == 1) pieces = fm::fit(dee[0], 0.02);
    int arcs = 0, lines = 0;
    double sweep = 0, radius = 0;
    for (const fm::FitPiece& p : pieces) {
      if (p.kind == fm::FitPiece::Kind::Arc) {
        ++arcs;
        double s = p.a1 - p.a0;
        while (s < 0) s += 2 * M_PI;
        sweep += s;
        radius = p.r;
      } else if (p.kind == fm::FitPiece::Kind::Line) {
        ++lines;
      }
    }
    check(fm::measure(half).closed && dee.size() == 1 && dee[0].closed && lines == 1 && arcs >= 1 && std::fabs(sweep - M_PI) < 0.05 &&
              std::fabs(radius - 10) < 0.05,
          "half a cylinder cut across: a straight side and half a turn of arc (" + count(std::size_t(lines)) + " line, " +
              count(std::size_t(arcs)) + " arc, " + num(sweep * 180 / M_PI) + " degrees)");

    const std::vector<fm::Outline> square = fm::section(cube, middle);
    const std::vector<fm::FitPiece> sides = square.size() == 1 ? fm::fit(square[0], 0.01) : std::vector<fm::FitPiece>();
    bool straight = sides.size() == 4;
    for (const fm::FitPiece& p : sides) straight = straight && p.kind == fm::FitPiece::Kind::Line && std::fabs(std::hypot(p.x2 - p.x1, p.y2 - p.y1) - 10) < 1e-9;
    check(square.size() == 1 && square[0].closed && straight,
          "a cube cut across is four lines of 10 -- its corners lie on a circle too, and are not one");
  }

  std::printf("\n-- faces, found and taken out\n");
  {
    TriMesh plain = cube;
    plain.group.clear();
    check(fm::groupByAngle(plain, 20) == 6, "a cube with its groups forgotten has six again, found by flatness");
    TriMesh post = fm::fromShape(BRepPrimAPI_MakeCylinder(10, 30).Shape(), 0.01, 0.2, &why);
    post.group.clear();
    check(fm::groupByAngle(post, 20) == 3, "a cylinder has three: its side and its two ends");
    TriMesh lidless = plain;
    check(fm::deleteGroup(lidless, lidless.group[0], false) == 2 && fm::measure(lidless).openEdges == 4,
          "one face of the cube taken out: two triangles gone, four edges left open");
    TriMesh healed = plain;
    const bool refilled = fm::deleteGroup(healed, healed.group[0], true) == 2;
    const fm::Measure mh = fm::measure(healed);
    check(refilled && mh.closed && mh.consistent && std::fabs(mh.volume - 1000) < 1e-6, "taken out and filled, it is whole again");
  }

  std::printf("\n-- triangles picked, groups made and joined\n");
  {
    const int right = groupFacing(cube, gp_XYZ(1, 0, 0)), left = groupFacing(cube, gp_XYZ(-1, 0, 0)), top = groupFacing(cube, gp_XYZ(0, 0, 1));
    check(fm::measure(cube).groups == 6 && right >= 0 && left >= 0 && top >= 0 && fm::trianglesOf(cube, top).size() == 2,
          "a cube's six groups are counted, and the two triangles of one found");
    // A triangle has three neighbours; of the four, only the first has all
    // its neighbours among them.
    const std::vector<int> more = fm::grown(cube, {0});
    const std::vector<int> fewer = fm::shrunk(cube, more);
    check(more.size() == 4 && fewer.size() == 1 && fewer[0] == 0, "one triangle grown is four, and those four shrunk are the one again");
    gp_Trsf shift;
    shift.SetTranslation(gp_Vec(20, 0, 0));
    TriMesh moved = cube;
    fm::transform(moved, shift);
    const TriMesh pair = fm::join({cube, moved});
    check(fm::connectedTo(pair, {0}).size() == 12 && fm::connectedTo(pair, {0, 23}).size() == 24,
          "everything joined to one triangle of two cubes is the cube it is of");

    // Triangles 0 and 5 are of two different faces, each of which keeps its
    // other triangle: six groups and a seventh.
    TriMesh own = cube;
    check(fm::makeGroup(own, {0, 5}) == 6 && fm::measure(own).groups == 7 && fm::trianglesOf(own, 6).size() == 2,
          "two triangles made a group of their own: the seventh, numbered after the last");
    check(fm::makeGroup(own, {}) == -1 && fm::makeGroup(own, {99}) == -1, "none named, or one that is not there: no group");
    TriMesh apart = cube;
    check(fm::combineGroups(apart, {right, left}) == -1 && apart.group == cube.group,
          "two faces that share no edge are not made one, and nothing is changed");
    TriMesh one = cube;
    check(fm::combineGroups(one, {right, top}) == std::min(right, top) && fm::measure(one).groups == 5 &&
              fm::trianglesOf(one, std::min(right, top)).size() == 4,
          "two that meet at an edge are, under the lower of their numbers");
    TriMesh three = cube;
    check(fm::combineGroups(three, {left, right, top}) == std::min({left, right, top}) && fm::measure(three).groups == 4,
          "and two that do not meet are joined through a third that meets both");
    check(fm::separateGroups(cube).size() == 6 && fm::separateGroups(cube)[0].v.size() == 4 &&
              std::fabs(fm::measure(fm::separateGroups(cube)[0]).area - 100) < 1e-9,
          "taken apart by group, a cube is six squares, each with its own four points");

    TriMesh turned = cube;
    const bool wrong = fm::reverseTriangles(turned, fm::trianglesOf(turned, top)) == 2 && !fm::measure(turned).consistent;
    const bool righted = fm::reverseTriangles(turned, fm::trianglesOf(turned, top)) == 2 && fm::measure(turned).consistent;
    check(wrong && righted && std::fabs(fm::measure(turned).volume - 1000) < 1e-6, "one face turned over disagrees with its neighbours; turned back, it agrees");
    TriMesh holed = cube;
    check(fm::deleteTriangles(holed, {0}) == 1 && fm::measure(holed).openEdges == 3, "one triangle taken out leaves three edges open");
    TriMesh mended = cube;
    const bool took = fm::deleteTriangles(mended, {0}, true) == 1;
    const fm::Measure mm = fm::measure(mended);
    check(took && mm.closed && mm.consistent && mm.triangles == 12 && std::fabs(mm.volume - 1000) < 1e-6, "taken out and filled, the cube is whole");

    // Each side face is two triangles the plane goes through: one is cut
    // into a triangle and a four-sided piece, which is two more; so three
    // from each, six a side, and the top and bottom as they were.
    const TriMesh scored = fm::scoreByPlane(cube, middle);
    const fm::Measure ms = fm::measure(scored);
    check(ms.triangles == 4 * 6 + 4 && ms.vertices == 16 && ms.closed && ms.consistent && ms.groups == 6,
          "a cube scored through the middle: 28 triangles on 16 points, still one closed mesh of six groups (" + count(scored.t.size()) + ")");
    check(std::fabs(ms.volume - 1000) < 1e-6 && std::fabs(ms.area - 600) < 1e-6 && fm::section(scored, middle).size() == 1,
          "the same cube, with the line of the cut now edges of it");

    TriMesh finer = cube;
    const int after = fm::splitLong(finer, 6);
    double longest = 0;
    for (const auto& t : finer.t)
      for (int k = 0; k < 3; ++k) longest = std::max(longest, (finer.v[t[k]] - finer.v[t[(k + 1) % 3]]).Modulus());
    const fm::Measure ml = fm::measure(finer);
    check(after == ml.triangles && after > 48 && longest <= 6 && ml.closed && ml.consistent && std::fabs(ml.volume - 1000) < 1e-6,
          "no edge left longer than 6: " + count(finer.t.size()) + " triangles, the longest edge " + num(longest));

    // The face at x = 10 laid on the ground: the cube is turned a quarter
    // about the line through (10, 5, 5) along Y and let down by 5.
    const gp_Pln ground(gp_Ax3(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1), gp_Dir(1, 0, 0)));
    gp_Trsf by;
    TriMesh stood = cube, hung = cube, over = cube;
    const bool laid = fm::alignTo(cube, right, ground, false, by, &why);
    fm::transform(stood, by);
    check(laid && boxIs(fm::measure(stood), gp_XYZ(5, 0, 0), gp_XYZ(15, 10, 10)) && std::fabs(fm::measure(stood).volume - 1000) < 1e-6,
          "a cube laid on the ground by one face stands on it, turned the shortest way");
    const bool flipped = fm::alignTo(cube, right, ground, true, by, &why);
    fm::transform(hung, by);
    check(flipped && boxIs(fm::measure(hung), gp_XYZ(5, 0, -10), gp_XYZ(15, 10, 0)), "flipped, it hangs under it");
    // Its top looks straight up, away from the ground: turned over about the
    // ground's X through (5, 5, 10), then let down by 10.
    const bool turnedOver = fm::alignTo(cube, top, ground, false, by, &why);
    fm::transform(over, by);
    check(turnedOver && boxIs(fm::measure(over), gp_XYZ(0, 0, 0), gp_XYZ(10, 10, 10)) &&
              groupFacing(over, gp_XYZ(0, 0, -1)) == top && std::fabs(fm::measure(over).volume - 1000) < 1e-6,
          "laid on its top, it is turned right over and its top is underneath");
    why.clear();
    check(!fm::alignTo(cube, 99, ground, false, by, &why) && why == "No such face", "a face that is not there is refused (" + why + ")");

    // Smoothing kept to one face: a point pulled out of the top comes back
    // towards it, and one pulled out of the side is left exactly where it is.
    TriMesh bumpy = cube;
    fm::subdivideMidpoint(bumpy, 2);
    int onTop = -1, onSide = -1;
    for (std::size_t i = 0; i < bumpy.v.size(); ++i) {
      const gp_XYZ& p = bumpy.v[i];
      if (onTop < 0 && p.Z() == 10 && p.X() == 5 && p.Y() == 5) onTop = int(i);
      if (onSide < 0 && p.X() == 10 && p.Y() == 5 && p.Z() == 5) onSide = int(i);
    }
    if (onTop >= 0 && onSide >= 0) {
      bumpy.v[onTop].SetZ(11);
      bumpy.v[onSide].SetX(11);
      fm::smooth(bumpy, 10, 0.5, -0.53, true, {groupFacing(cube, gp_XYZ(0, 0, 1))});
    }
    check(onTop >= 0 && onSide >= 0 && std::fabs(bumpy.v[onTop].Z() - 10) < 0.8 && bumpy.v[onSide].X() == 11,
          "smoothing one face group only: a bump on it is eased, one beside it untouched" +
              std::string(onTop >= 0 ? " (" + num(bumpy.v[onTop].Z() - 10) + " left of 1)" : ""));
    check(fm::millimetresPer(fm::Unit::Inch) == 25.4 && fm::millimetresPer(fm::Unit::Foot) == 304.8 && fm::millimetresPer(fm::Unit::Metre) == 1000,
          "an inch is 25.4 millimetres, a foot 304.8, a metre 1000");
  }

  std::printf("\n-- back to an exact shape\n");
  {
    const fm::ShapeResult merged = fm::toShape(cube, fm::ShapeKind::FlatMerged);
    check(!merged.shape.IsNull() && merged.solid && merged.sound && merged.faces == 6 && facesIn(merged.shape) == 6,
          "the cube with its flat faces merged is a sound solid of six faces" + std::string(merged.error.empty() ? "" : ": " + merged.error));
    check(!merged.shape.IsNull() && std::fabs(exactVolume(merged.shape) - 1000) < 1e-6 && std::fabs(exactArea(merged.shape) - 600) < 1e-6,
          "of the cube's volume and area");
    const fm::ShapeResult faceted = fm::toShape(cube, fm::ShapeKind::Faceted);
    check(faceted.solid && faceted.sound && faceted.faces == 12 && std::fabs(exactVolume(faceted.shape) - 1000) < 1e-6,
          "faceted, it is a sound solid of twelve triangles and the same volume");
    // A finer cube: every side of every face is several triangles long, and
    // must still come out as one edge.
    TriMesh fine = cube;
    fm::subdivideMidpoint(fine, 2);
    const fm::ShapeResult fineSolid = fm::toShape(fine, fm::ShapeKind::FlatMerged);
    int edges = 0;
    for (TopExp_Explorer e(fineSolid.shape, TopAbs_EDGE); e.More(); e.Next()) ++edges;
    check(fineSolid.solid && fineSolid.sound && fineSolid.faces == 6 && edges == 24 && std::fabs(exactVolume(fineSolid.shape) - 1000) < 1e-6,
          "a cube of 192 triangles merges to the same six faces, each with four edges (" + count(std::size_t(edges)) + " in all, each seen twice)");
    TriMesh few = ball;
    fm::ReduceOptions o;
    o.triangles = 400;
    fm::reduce(few, o);
    const fm::ShapeResult round = fm::toShape(few, fm::ShapeKind::FlatMerged);
    check(round.solid && round.sound && round.faces == int(few.t.size()) &&
              std::fabs(exactVolume(round.shape) - fm::measure(few).volume) < 1e-6 * fm::measure(few).volume,
          "a sphere has no flat faces to merge: every triangle stays a face, and the solid has the mesh's volume");
    const fm::ShapeResult shown = fm::toShape(ball, fm::ShapeKind::DisplayOnly);
    check(!shown.shape.IsNull() && shown.faces == 1 && facesIn(shown.shape) == 1 && !shown.solid,
          "for display only, the whole sphere is one face that carries its triangles");
    const fm::ShapeResult torn = fm::toShape(fm::cutByPlane(cube, middle, false), fm::ShapeKind::FlatMerged);
    check(!torn.shape.IsNull() && !torn.solid && torn.faces == 5, "an open mesh is a skin of five faces, not a solid");

    const fc::Body body = fm::meshBody(7, cube, true, &why);
    check(!body.isNull() && body.faceCount() == 6 && std::fabs(body.volume() - 1000) < 1e-6 && body.keys().size() == 6 + 12 + 8,
          "as a body for the design it has a name for every face, edge and corner (" + count(body.keys().size()) + ")");
    const fc::Body again = fm::meshBody(7, cube, true, &why);
    std::vector<fc::ElementKey> first = body.keys(), second = again.keys();
    std::sort(first.begin(), first.end());
    std::sort(second.begin(), second.end());
    check(!first.empty() && first == second, "and made a second time, the same names");
  }

  std::printf("\n-- one mesh and another\n");
  {
    TriMesh other = cube;
    gp_Trsf shift;
    shift.SetTranslation(gp_Vec(5, 5, 5));
    fm::transform(other, shift);
    const TriMesh joined = fm::combine(cube, other, fm::BoolOp::Join, &why);
    const fm::Measure mj = fm::measure(joined);
    check(mj.closed && std::fabs(mj.volume - 1875) < 1e-6, "two cubes that overlap by an eighth, joined: 1875 (" + num(mj.volume) + ")");
    const TriMesh cutAway = fm::combine(cube, other, fm::BoolOp::Cut, &why);
    const fm::Measure mc = fm::measure(cutAway);
    check(mc.closed && std::fabs(mc.volume - 875) < 1e-6, "one cut from the other: 875 (" + num(mc.volume) + ")");
    const TriMesh shared = fm::combine(cube, other, fm::BoolOp::Common, &why);
    const fm::Measure ms = fm::measure(shared);
    check(ms.closed && std::fabs(ms.volume - 125) < 1e-6, "what they share: 125 (" + num(ms.volume) + ")");
    why.clear();
    const TriMesh refused = fm::combine(fm::cutByPlane(cube, middle, false), other, fm::BoolOp::Join, &why);
    check(refused.empty() && why == "Not closed", "a mesh that is not closed is refused, and told why (" + why + ")");
    TriMesh apart = cube;
    gp_Trsf away;
    away.SetTranslation(gp_Vec(50, 0, 0));
    fm::transform(apart, away);
    why.clear();
    check(fm::combine(cube, apart, fm::BoolOp::Common, &why).empty() && why == "Nothing left",
          "and two that do not touch share nothing (" + why + ")");
  }

  std::printf("\n%s (%d failure%s)\n", failures ? "FAILED" : "PASSED", failures, failures == 1 ? "" : "s");
  return failures ? 1 : 0;
}
