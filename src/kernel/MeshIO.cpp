// Mesh files: reading STL, OBJ, PLY, 3MF and OFF, and writing those and GLB
// and USDA.
//
// Every number that is text goes through Numbers.hpp, and every number that
// is bytes is put together byte by byte, low byte first: a file written here
// is the same file whatever the machine's locale or byte order, and reads
// back the same.

#include "MeshOps.hpp"
#include "Numbers.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <charconv>
#include <cmath>
#include <cstring>
#include <fstream>
#include <iterator>
#include <map>
#include <unordered_map>

namespace fc::mesh {
namespace {

using Tri = std::array<int, 3>;

bool fail(std::string* why, const char* what) {
  if (why) *why = what;
  return false;
}

// ----------------------------------------------------------------- bytes

void put16(std::string& o, std::uint32_t v) {
  o.push_back(char(v & 0xFF));
  o.push_back(char((v >> 8) & 0xFF));
}
void put32(std::string& o, std::uint32_t v) {
  for (int i = 0; i < 4; ++i) o.push_back(char((v >> (8 * i)) & 0xFF));
}
void putFloat(std::string& o, float f) {
  std::uint32_t u = 0;
  std::memcpy(&u, &f, 4);
  put32(o, u);
}
void putDouble(std::string& o, double d) {
  std::uint64_t u = 0;
  std::memcpy(&u, &d, 8);
  for (int i = 0; i < 8; ++i) o.push_back(char((u >> (8 * i)) & 0xFF));
}
// (The caller has checked that the bytes are there.)
std::uint32_t get8(const std::string& s, std::size_t at) { return static_cast<unsigned char>(s[at]); }
std::uint32_t get16(const std::string& s, std::size_t at) { return get8(s, at) | (get8(s, at + 1) << 8); }
std::uint32_t get32(const std::string& s, std::size_t at) { return get16(s, at) | (get16(s, at + 2) << 16); }
float getFloat(const std::string& s, std::size_t at) {
  const std::uint32_t u = get32(s, at);
  float f = 0;
  std::memcpy(&f, &u, 4);
  return f;
}
double getDouble(const std::string& s, std::size_t at) {
  const std::uint64_t u = std::uint64_t(get32(s, at)) | (std::uint64_t(get32(s, at + 4)) << 32);
  double d = 0;
  std::memcpy(&d, &u, 8);
  return d;
}

bool blank(char c) { return c == ' ' || c == '\t' || c == '\r' || c == '\n'; }

// A place in a text, and the next thing from it.
struct Text {
  const std::string& s;
  std::size_t at = 0;
  explicit Text(const std::string& text) : s(text) {}
  bool end() const { return at >= s.size(); }
  void blanks() {
    while (at < s.size() && blank(s[at])) ++at;
  }
  bool number(double& v) {
    blanks();
    const std::size_t n = readNumber(s, at, v);
    at += n;
    return n != 0;
  }
  bool whole(long long& v) {
    blanks();
    if (at >= s.size()) return false;
    const char* b = s.data() + at + (s[at] == '+' ? 1 : 0);
    const char* e = s.data() + s.size();
    const auto r = std::from_chars(b, e, v);
    if (r.ec != std::errc()) return false;
    at = std::size_t(r.ptr - s.data());
    return true;
  }
  std::string word() {
    blanks();
    const std::size_t from = at;
    while (at < s.size() && !blank(s[at])) ++at;
    return s.substr(from, at - from);
  }
  // The rest of the line, and on to the next.
  std::string line() {
    const std::size_t from = at;
    while (at < s.size() && s[at] != '\n') ++at;
    std::string l = s.substr(from, at - from);
    if (at < s.size()) ++at;
    while (!l.empty() && blank(l.back())) l.pop_back();
    return l;
  }
};

std::string lowered(std::string s) {
  std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) { return char(std::tolower(c)); });
  return s;
}

// A face of any number of corners as triangles, fanned from its first.
void fan(const std::vector<int>& face, int group, TriMesh& out, std::vector<int>& groups) {
  for (std::size_t k = 1; k + 1 < face.size(); ++k) {
    out.t.push_back({face[0], face[k], face[k + 1]});
    groups.push_back(group);
  }
}

gp_XYZ normalOf(const TriMesh& m, const Tri& t) {
  const gp_XYZ c = (m.v[t[1]] - m.v[t[0]]).Crossed(m.v[t[2]] - m.v[t[0]]);
  const double l = c.Modulus();
  return l > 0 ? c / l : gp_XYZ(0, 0, 0);
}

// ------------------------------------------------------------------- STL

bool readSTL(const std::string& b, TriMesh& out, std::string* why) {
  // The binary kind says how many triangles it holds, and is exactly as long
  // as that makes it. (It may begin with the word the text kind begins with,
  // so that word settles nothing.)
  std::uint64_t count = 0;
  if (b.size() >= 84) count = get32(b, 80);
  bool binary = b.size() >= 84 && b.size() == 84 + count * 50;
  if (!binary && b.find("vertex") == std::string::npos) binary = count > 0 && b.size() >= 84 + count * 50;
  if (binary) {
    out.v.reserve(std::size_t(count) * 3);
    for (std::size_t i = 0; i < count; ++i) {
      const std::size_t at = 84 + i * 50 + 12;        // past the normal, which the corners say better
      for (std::size_t k = 0; k < 3; ++k)
        out.v.emplace_back(getFloat(b, at + k * 12), getFloat(b, at + k * 12 + 4), getFloat(b, at + k * 12 + 8));
    }
  } else {
    Text t(b);
    for (;;) {
      const std::size_t next = b.find("vertex", t.at);
      if (next == std::string::npos) break;
      t.at = next + 6;
      double x = 0, y = 0, z = 0;
      if (t.number(x) && t.number(y) && t.number(z)) out.v.emplace_back(x, y, z);
    }
  }
  if (out.v.empty() || out.v.size() % 3 != 0) return fail(why, "Not an STL file");
  for (std::size_t i = 0; i < out.v.size(); i += 3) out.t.push_back({int(i), int(i + 1), int(i + 2)});
  // Every triangle of an STL brings its own three corners. The ones that are
  // the very same place are one point: joined, the triangles are neighbours.
  weld(out, 0);
  return true;
}

void writeSTL(const TriMesh& m, bool text, std::string& o) {
  if (text) {
    o += "solid mesh\n";
    for (const Tri& t : m.t) {
      const gp_XYZ n = normalOf(m, t);
      o += "facet normal " + numberText(n.X()) + " " + numberText(n.Y()) + " " + numberText(n.Z()) + "\n outer loop\n";
      for (int p : t)
        o += "  vertex " + numberText(m.v[p].X()) + " " + numberText(m.v[p].Y()) + " " + numberText(m.v[p].Z()) + "\n";
      o += " endloop\nendfacet\n";
    }
    o += "endsolid mesh\n";
    return;
  }
  std::string head = "facecad mesh";
  head.resize(80, '\0');
  o += head;
  put32(o, std::uint32_t(m.t.size()));
  for (const Tri& t : m.t) {
    const gp_XYZ n = normalOf(m, t);
    putFloat(o, float(n.X())); putFloat(o, float(n.Y())); putFloat(o, float(n.Z()));
    for (int p : t) {
      putFloat(o, float(m.v[p].X())); putFloat(o, float(m.v[p].Y())); putFloat(o, float(m.v[p].Z()));
    }
    put16(o, 0);
  }
}

// ------------------------------------------------------------------- OBJ

bool readOBJ(const std::string& b, TriMesh& out, std::string* why) {
  Text t(b);
  std::unordered_map<std::string, int> groupOf;
  std::vector<int> groups, face;
  int group = -1, top = -1;
  bool named = false;
  // A group this module wrote is called g and its number, and gets that
  // number back; any other name gets the next number free.
  auto numbered = [&](const std::string& name) {
    const auto had = groupOf.find(name);
    if (had != groupOf.end()) return had->second;
    int id = -1;
    if (name.size() > 1 && name[0] == 'g' && std::all_of(name.begin() + 1, name.end(), [](unsigned char c) { return std::isdigit(c) != 0; })) {
      const auto r = std::from_chars(name.data() + 1, name.data() + name.size(), id);
      if (r.ec != std::errc()) id = -1;
    }
    if (id < 0) id = top + 1;
    top = std::max(top, id);
    groupOf.emplace(name, id);
    return id;
  };
  while (!t.end()) {
    const std::string text = t.line();
    Text l(text);
    const std::string key = l.word();
    if (key == "v") {
      double x = 0, y = 0, z = 0;
      if (!l.number(x) || !l.number(y) || !l.number(z)) return fail(why, "File is damaged");
      out.v.emplace_back(x, y, z);
    } else if (key == "f") {
      face.clear();
      const long long have = static_cast<long long>(out.v.size());
      for (long long i = 0; l.whole(i);) {
        // "7", "7/2", "7/2/5" and "7//5" all begin with the point; the rest
        // of the corner is its texture and normal, which a mesh here has not.
        while (l.at < text.size() && !blank(text[l.at])) ++l.at;
        // A negative number counts back from the last point read so far.
        const long long p = i > 0 ? i - 1 : have + i;
        if (p < 0 || p >= have) return fail(why, "File is damaged");
        face.push_back(int(p));
      }
      if (group < 0) group = numbered("");
      fan(face, group, out, groups);
    } else if (key == "g" || key == "o") {
      l.blanks();
      group = numbered(text.substr(std::min(l.at, text.size())));
      named = true;
    }
  }
  if (out.t.empty()) return fail(why, "No triangles");
  if (named) out.group = groups;
  return true;
}

void writeOBJ(const TriMesh& m, std::string& o) {
  o += "# facecad\n";
  for (const gp_XYZ& p : m.v) o += "v " + numberText(p.X()) + " " + numberText(p.Y()) + " " + numberText(p.Z()) + "\n";
  const bool g = m.grouped();
  for (std::size_t i = 0; i < m.t.size(); ++i) {
    if (g && (i == 0 || m.group[i] != m.group[i - 1])) o += "g g" + std::to_string(m.group[i]) + "\n";
    o += "f " + std::to_string(m.t[i][0] + 1) + " " + std::to_string(m.t[i][1] + 1) + " " + std::to_string(m.t[i][2] + 1) + "\n";
  }
}

// ------------------------------------------------------------------- PLY

struct PlyProperty {
  std::string name;
  int  type = 0;          // 1..8, below
  bool list = false;
  int  countType = 0;
};
struct PlyElement {
  std::string name;
  long long   count = 0;
  std::vector<PlyProperty> properties;
};

// 1 char, 2 uchar, 3 short, 4 ushort, 5 int, 6 uint, 7 float, 8 double.
int plyType(const std::string& w) {
  if (w == "char" || w == "int8") return 1;
  if (w == "uchar" || w == "uint8") return 2;
  if (w == "short" || w == "int16") return 3;
  if (w == "ushort" || w == "uint16") return 4;
  if (w == "int" || w == "int32") return 5;
  if (w == "uint" || w == "uint32") return 6;
  if (w == "float" || w == "float32") return 7;
  if (w == "double" || w == "float64") return 8;
  return 0;
}

bool readPLY(const std::string& b, TriMesh& out, std::string* why) {
  Text t(b);
  if (t.line() != "ply") return fail(why, "Not a PLY file");
  bool binary = false, ended = false;
  std::vector<PlyElement> elements;
  while (!t.end() && !ended) {
    const std::string text = t.line();
    Text l(text);
    const std::string key = l.word();
    if (key == "format") {
      const std::string kind = l.word();
      if (kind == "binary_little_endian") binary = true;
      else if (kind != "ascii") return fail(why, "PLY kind not read");
    } else if (key == "element") {
      PlyElement e;
      e.name = l.word();
      if (!l.whole(e.count) || e.count < 0) return fail(why, "File is damaged");
      elements.push_back(e);
    } else if (key == "property") {
      if (elements.empty()) return fail(why, "File is damaged");
      PlyProperty p;
      std::string type = l.word();
      if (type == "list") {
        p.list = true;
        p.countType = plyType(l.word());
        type = l.word();
      }
      p.type = plyType(type);
      p.name = l.word();
      if (p.type == 0 || (p.list && p.countType == 0)) return fail(why, "File is damaged");
      elements.back().properties.push_back(p);
    } else if (key == "end_header") {
      ended = true;
    }
  }
  if (!ended) return fail(why, "Not a PLY file");

  // One value of one kind, from text or from bytes.
  auto value = [&](int type, double& v) {
    if (!binary) return t.number(v);
    static const std::size_t width[9] = {0, 1, 1, 2, 2, 4, 4, 4, 8};
    const std::size_t n = width[type];
    if (t.at + n > b.size()) return false;
    switch (type) {
      case 1: v = static_cast<signed char>(b[t.at]); break;
      case 2: v = get8(b, t.at); break;
      case 3: v = static_cast<std::int16_t>(get16(b, t.at)); break;
      case 4: v = get16(b, t.at); break;
      case 5: v = static_cast<std::int32_t>(get32(b, t.at)); break;
      case 6: v = get32(b, t.at); break;
      case 7: v = getFloat(b, t.at); break;
      default: v = getDouble(b, t.at); break;
    }
    t.at += n;
    return true;
  };
  std::vector<int> groups, face;
  bool grouped = false;
  for (const PlyElement& e : elements) {
    const bool points = e.name == "vertex", faces = e.name == "face";
    for (long long i = 0; i < e.count; ++i) {
      double xyz[3] = {0, 0, 0}, v = 0;
      int group = 0;
      face.clear();
      for (const PlyProperty& p : e.properties) {
        if (!p.list) {
          if (!value(p.type, v)) return fail(why, "File is damaged");
          if (points && p.name == "x") xyz[0] = v;
          else if (points && p.name == "y") xyz[1] = v;
          else if (points && p.name == "z") xyz[2] = v;
          else if (faces && p.name == "group") {
            group = int(v);
            grouped = true;
          }
          continue;
        }
        double n = 0;
        if (!value(p.countType, n) || n < 0 || n > 1e6) return fail(why, "File is damaged");
        const bool corners = faces && (p.name == "vertex_indices" || p.name == "vertex_index");
        for (int k = 0; k < int(n); ++k) {
          if (!value(p.type, v)) return fail(why, "File is damaged");
          if (corners) face.push_back(int(v));
        }
      }
      if (points) out.v.emplace_back(xyz[0], xyz[1], xyz[2]);
      if (faces) fan(face, group, out, groups);
    }
  }
  if (out.t.empty()) return fail(why, "No triangles");
  if (grouped) out.group = groups;
  return true;
}

void writePLY(const TriMesh& m, bool text, std::string& o) {
  const bool g = m.grouped();
  o += "ply\nformat ";
  o += text ? "ascii" : "binary_little_endian";
  o += " 1.0\ncomment facecad\nelement vertex " + std::to_string(m.v.size()) +
       "\nproperty double x\nproperty double y\nproperty double z\nelement face " + std::to_string(m.t.size()) +
       "\nproperty list uchar int vertex_indices\n";
  if (g) o += "property int group\n";
  o += "end_header\n";
  for (const gp_XYZ& p : m.v) {
    if (text) o += numberText(p.X()) + " " + numberText(p.Y()) + " " + numberText(p.Z()) + "\n";
    else {
      putDouble(o, p.X()); putDouble(o, p.Y()); putDouble(o, p.Z());
    }
  }
  for (std::size_t i = 0; i < m.t.size(); ++i) {
    const Tri& t = m.t[i];
    if (text) {
      o += "3 " + std::to_string(t[0]) + " " + std::to_string(t[1]) + " " + std::to_string(t[2]);
      if (g) o += " " + std::to_string(m.group[i]);
      o += "\n";
    } else {
      o.push_back(char(3));
      for (int p : t) put32(o, std::uint32_t(p));
      if (g) put32(o, std::uint32_t(m.group[i]));
    }
  }
}

// ------------------------------------------------------------------- OFF

bool readOFF(const std::string& b, TriMesh& out, std::string* why) {
  // Comments run from a # to the end of their line, and may stand anywhere.
  std::string clean = b;
  for (std::size_t i = 0; i < clean.size(); ++i)
    if (clean[i] == '#')
      for (; i < clean.size() && clean[i] != '\n'; ++i) clean[i] = ' ';
  Text t(clean);
  t.blanks();
  if (clean.compare(t.at, 3, "OFF") != 0) return fail(why, "Not an OFF file");
  t.at += 3;
  long long points = 0, faces = 0, edges = 0;
  if (!t.whole(points) || !t.whole(faces) || !t.whole(edges) || points < 0 || faces < 0) return fail(why, "File is damaged");
  for (long long i = 0; i < points; ++i) {
    double x = 0, y = 0, z = 0;
    if (!t.number(x) || !t.number(y) || !t.number(z)) return fail(why, "File is damaged");
    out.v.emplace_back(x, y, z);
  }
  std::vector<int> groups, face;
  for (long long i = 0; i < faces; ++i) {
    long long n = 0;
    if (!t.whole(n) || n < 0 || n > 1000000) return fail(why, "File is damaged");
    face.clear();
    for (long long k = 0; k < n; ++k) {
      long long p = 0;
      if (!t.whole(p)) return fail(why, "File is damaged");
      face.push_back(int(p));
    }
    t.line();                       // a colour may follow the corners
    fan(face, 0, out, groups);
  }
  if (out.t.empty()) return fail(why, "No triangles");
  return true;
}

void writeOFF(const TriMesh& m, std::string& o) {
  o += "OFF\n" + std::to_string(m.v.size()) + " " + std::to_string(m.t.size()) + " 0\n";
  for (const gp_XYZ& p : m.v) o += numberText(p.X()) + " " + numberText(p.Y()) + " " + numberText(p.Z()) + "\n";
  for (const Tri& t : m.t) o += "3 " + std::to_string(t[0]) + " " + std::to_string(t[1]) + " " + std::to_string(t[2]) + "\n";
}

// ------------------------------------------------------------------- zip

struct ZipEntry {
  std::string   name;
  std::uint32_t method = 0, crc = 0, packed = 0, size = 0, offset = 0;
};

// What a zip holds, from the list at its end.
bool zipEntries(const std::string& z, std::vector<ZipEntry>& out) {
  if (z.size() < 22) return false;
  std::size_t end = std::string::npos;
  for (std::size_t i = z.size() - 22;; --i) {
    if (get32(z, i) == 0x06054b50u) {
      end = i;
      break;
    }
    if (i == 0 || z.size() - i > 22 + 65535) break;       // further back than a closing note can reach
  }
  if (end == std::string::npos) return false;
  const std::uint32_t count = get16(z, end + 10);
  std::size_t at = get32(z, end + 16);
  for (std::uint32_t i = 0; i < count; ++i) {
    if (at + 46 > z.size() || get32(z, at) != 0x02014b50u) return false;
    ZipEntry e;
    e.method = get16(z, at + 10);
    e.crc = get32(z, at + 16);
    e.packed = get32(z, at + 20);
    e.size = get32(z, at + 24);
    e.offset = get32(z, at + 42);
    const std::size_t nameLen = get16(z, at + 28), extraLen = get16(z, at + 30), noteLen = get16(z, at + 32);
    if (at + 46 + nameLen > z.size()) return false;
    e.name = z.substr(at + 46, nameLen);
    out.push_back(e);
    at += 46 + nameLen + extraLen + noteLen;
  }
  return true;
}

// One entry's contents, unpacked and checked against the checksum it carries.
bool zipRead(const std::string& z, const ZipEntry& e, std::string& out) {
  const std::size_t head = e.offset;
  if (head + 30 > z.size() || get32(z, head) != 0x04034b50u) return false;
  const std::size_t data = head + 30 + get16(z, head + 26) + get16(z, head + 28);
  if (data + e.packed > z.size()) return false;
  if (e.method == 0) out = z.substr(data, e.packed);
  else if (e.method == 8) {
    if (!inflate(z.substr(data, e.packed), out)) return false;
  } else {
    return false;
  }
  return out.size() == e.size && crc32(out) == e.crc;
}

// A zip of entries stored as they are: all a 3MF needs to be.
void zipStored(const std::vector<std::pair<std::string, std::string>>& files, std::string& o) {
  struct Placed {
    std::uint32_t crc, size, offset;
  };
  std::vector<Placed> placed;
  for (const auto& [name, data] : files) {
    const Placed e{crc32(data), std::uint32_t(data.size()), std::uint32_t(o.size())};
    put32(o, 0x04034b50u); put16(o, 20); put16(o, 0); put16(o, 0); put16(o, 0); put16(o, 0x21);
    put32(o, e.crc); put32(o, e.size); put32(o, e.size); put16(o, std::uint32_t(name.size())); put16(o, 0);
    o += name;
    o += data;
    placed.push_back(e);
  }
  const std::uint32_t list = std::uint32_t(o.size());
  for (std::size_t i = 0; i < files.size(); ++i) {
    const Placed& e = placed[i];
    put32(o, 0x02014b50u); put16(o, 20); put16(o, 20); put16(o, 0); put16(o, 0); put16(o, 0); put16(o, 0x21);
    put32(o, e.crc); put32(o, e.size); put32(o, e.size); put16(o, std::uint32_t(files[i].first.size()));
    put16(o, 0); put16(o, 0); put16(o, 0); put16(o, 0); put32(o, 0); put32(o, e.offset);
    o += files[i].first;
  }
  const std::uint32_t listSize = std::uint32_t(o.size()) - list;
  put32(o, 0x06054b50u); put16(o, 0); put16(o, 0);
  put16(o, std::uint32_t(files.size())); put16(o, std::uint32_t(files.size()));
  put32(o, listSize); put32(o, list); put16(o, 0);
}

// --------------------------------------------------------------- inflate

// The packed bytes as a run of bits, low bit of each byte first.
struct Bits {
  const std::string& in;
  std::size_t   at = 0;
  std::uint32_t hold = 0;
  int           count = 0;
  bool          starved = false;       // more bits were asked for than there are
  explicit Bits(const std::string& packed) : in(packed) {}
  int get(int need) {
    std::uint32_t v = hold;
    while (count < need) {
      if (at >= in.size()) {
        starved = true;
        return 0;
      }
      v |= get8(in, at++) << count;
      count += 8;
    }
    hold = v >> need;
    count -= need;
    return int(v & ((1u << need) - 1));
  }
};

// A prefix code, as how many codes there are of each length and the symbols
// in the order of their codes: all that is needed to read one a bit at a time.
struct Code {
  std::array<int, 16> count{};
  std::vector<int>    symbol;
};

bool makeCode(Code& c, const int* length, int n) {
  c.count.fill(0);
  for (int i = 0; i < n; ++i) ++c.count[length[i]];
  c.symbol.assign(std::size_t(n), 0);
  int left = 1;
  for (int len = 1; len <= 15; ++len) {
    left = left * 2 - c.count[len];
    if (left < 0) return false;             // more codes of this length than there is room for
  }
  std::array<int, 16> first{};
  for (int len = 1; len < 15; ++len) first[len + 1] = first[len] + c.count[len];
  for (int i = 0; i < n; ++i)
    if (length[i] != 0) c.symbol[first[length[i]]++] = i;
  return true;
}

int decode(Bits& b, const Code& c) {
  int code = 0, first = 0, index = 0;
  for (int len = 1; len <= 15; ++len) {
    code |= b.get(1);
    if (b.starved) return -1;
    const int count = c.count[len];
    if (code - count < first) return c.symbol[index + (code - first)];
    index += count;
    first = (first + count) * 2;
    code *= 2;
  }
  return -1;
}

// One block's worth: bytes as they are, and "the same as so many bytes, so
// far back".
bool unpack(Bits& b, std::string& out, const Code& lit, const Code& dist) {
  static const int lengthBase[29] = {3, 4, 5, 6, 7, 8, 9, 10, 11, 13, 15, 17, 19, 23, 27,
                                     31, 35, 43, 51, 59, 67, 83, 99, 115, 131, 163, 195, 227, 258};
  static const int lengthMore[29] = {0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 2, 3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 0};
  static const int backBase[30] = {1, 2, 3, 4, 5, 7, 9, 13, 17, 25, 33, 49, 65, 97, 129,
                                   193, 257, 385, 513, 769, 1025, 1537, 2049, 3073, 4097, 6145, 8193, 12289, 16385, 24577};
  static const int backMore[30] = {0, 0, 0, 0, 1, 1, 2, 2, 3, 3, 4, 4, 5, 5, 6, 6, 7, 7, 8, 8, 9, 9, 10, 10, 11, 11, 12, 12, 13, 13};
  for (;;) {
    int sym = decode(b, lit);
    if (sym < 0) return false;
    if (sym < 256) {
      out.push_back(char(sym));
      continue;
    }
    if (sym == 256) return true;
    sym -= 257;
    if (sym >= 29) return false;
    const int len = lengthBase[sym] + b.get(lengthMore[sym]);
    const int reach = decode(b, dist);
    if (reach < 0 || reach >= 30) return false;
    const std::size_t back = std::size_t(backBase[reach] + b.get(backMore[reach]));
    if (b.starved || back > out.size()) return false;
    for (int i = 0; i < len; ++i) out.push_back(out[out.size() - back]);
  }
}

// ------------------------------------------------------------------- 3MF

struct Tag {
  std::string name;                 // without any prefix
  bool closing = false;
  std::size_t from = 0, to = 0;     // where its attributes are
};

// The next tag of an XML text at or after `at`. Comments and declarations
// are passed over; text between tags is of no interest to a 3MF.
bool nextTag(const std::string& x, std::size_t& at, Tag& tag) {
  for (;;) {
    const std::size_t lt = x.find('<', at);
    if (lt == std::string::npos || lt + 1 >= x.size()) return false;
    if (x.compare(lt, 4, "<!--") == 0) {
      const std::size_t e = x.find("-->", lt);
      if (e == std::string::npos) return false;
      at = e + 3;
      continue;
    }
    std::size_t gt = lt + 1;
    char quote = 0;
    for (; gt < x.size(); ++gt) {
      const char c = x[gt];
      if (quote) {
        if (c == quote) quote = 0;
      } else if (c == '"' || c == '\'') {
        quote = c;
      } else if (c == '>') {
        break;
      }
    }
    if (gt >= x.size()) return false;
    at = gt + 1;
    if (x[lt + 1] == '?' || x[lt + 1] == '!') continue;
    tag.closing = x[lt + 1] == '/';
    std::size_t n0 = lt + 1 + (tag.closing ? 1 : 0), n1 = n0;
    while (n1 < gt && !blank(x[n1]) && x[n1] != '/') ++n1;
    tag.name = x.substr(n0, n1 - n0);
    const std::size_t colon = tag.name.find(':');
    if (colon != std::string::npos) tag.name.erase(0, colon + 1);
    tag.from = n1;
    tag.to = gt;
    return true;
  }
}

bool attribute(const std::string& x, const Tag& tag, const char* name, std::string& value) {
  const std::size_t len = std::strlen(name);
  std::size_t i = tag.from;
  while (i < tag.to) {
    while (i < tag.to && (blank(x[i]) || x[i] == '/')) ++i;
    const std::size_t k0 = i;
    while (i < tag.to && x[i] != '=' && !blank(x[i])) ++i;
    const bool mine = i - k0 == len && x.compare(k0, len, name) == 0;
    while (i < tag.to && x[i] != '"' && x[i] != '\'') ++i;
    if (i >= tag.to) break;
    const char quote = x[i++];
    const std::size_t v0 = i;
    while (i < tag.to && x[i] != quote) ++i;
    if (mine) {
      value = x.substr(v0, i - v0);
      return true;
    }
    ++i;
  }
  return false;
}

using Placing = std::array<double, 12>;       // a 3MF transform: three rows of turning, one of moving

Placing placingOf(const std::string& text) {
  Placing p{1, 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0};
  Text t(text);
  Placing read{};
  for (std::size_t i = 0; i < 12; ++i)
    if (!t.number(read[i])) return p;
  return read;
}

gp_XYZ placed(const Placing& p, const gp_XYZ& v) {
  return gp_XYZ(v.X() * p[0] + v.Y() * p[3] + v.Z() * p[6] + p[9], v.X() * p[1] + v.Y() * p[4] + v.Z() * p[7] + p[10],
                v.X() * p[2] + v.Y() * p[5] + v.Z() * p[8] + p[11]);
}

double handOf(const Placing& p) {
  return p[0] * (p[4] * p[8] - p[5] * p[7]) - p[1] * (p[3] * p[8] - p[5] * p[6]) + p[2] * (p[3] * p[7] - p[4] * p[6]);
}

struct Part {
  std::vector<gp_XYZ> v;
  std::vector<Tri>    t;
  std::vector<std::pair<int, Placing>> uses;      // other objects it is made of, each placed
};

// One object set down where the placings above it put it -- the innermost
// first -- and after it the objects it is made of.
void lay(const std::map<int, Part>& parts, int id, std::vector<Placing>& chain, double unit, int depth, TriMesh& out,
         std::vector<int>& groups, int& laid) {
  const auto it = parts.find(id);
  if (it == parts.end() || depth > 16) return;
  const Part& part = it->second;
  if (!part.t.empty()) {
    const int base = int(out.v.size()), have = int(part.v.size());
    double hand = 1;
    for (const Placing& p : chain) hand *= handOf(p);
    for (gp_XYZ v : part.v) {
      for (std::size_t k = chain.size(); k-- > 0;) v = placed(chain[k], v);
      out.v.push_back(v * unit);
    }
    for (const Tri& t : part.t) {
      if (t[0] < 0 || t[1] < 0 || t[2] < 0 || t[0] >= have || t[1] >= have || t[2] >= have) continue;
      // A placing that mirrors turns the triangles inside out.
      if (hand < 0) out.t.push_back({base + t[0], base + t[2], base + t[1]});
      else out.t.push_back({base + t[0], base + t[1], base + t[2]});
      groups.push_back(laid);
    }
    ++laid;
  }
  for (const auto& use : part.uses) {
    chain.push_back(use.second);
    lay(parts, use.first, chain, unit, depth + 1, out, groups, laid);
    chain.pop_back();
  }
}

bool read3MF(const std::string& bytes, TriMesh& out, std::string* why) {
  std::vector<ZipEntry> entries;
  if (!zipEntries(bytes, entries)) return fail(why, "Not a 3MF file");
  // Which entry is the model is said by the package's list of relationships;
  // a package without one that can be read is taken at its file names.
  std::string target, text, value;
  Tag tag;
  for (const ZipEntry& e : entries) {
    if (e.name != "_rels/.rels" || !zipRead(bytes, e, text)) continue;
    for (std::size_t at = 0; nextTag(text, at, tag);) {
      if (tag.closing || tag.name != "Relationship" || !attribute(text, tag, "Type", value)) continue;
      if (value.size() >= 7 && value.compare(value.size() - 7, 7, "3dmodel") == 0 && attribute(text, tag, "Target", value))
        target = value;
    }
  }
  if (!target.empty() && target[0] == '/') target.erase(0, 1);
  const ZipEntry* model = nullptr;
  for (const ZipEntry& e : entries)
    if (!target.empty() && e.name == target) model = &e;
  for (const ZipEntry& e : entries) {
    const std::string name = lowered(e.name);
    if (!model && name.size() > 6 && name.compare(name.size() - 6, 6, ".model") == 0) model = &e;
  }
  if (!model) return fail(why, "Not a 3MF file");
  if (!zipRead(bytes, *model, text)) return fail(why, "3MF is damaged");

  double unit = 1;
  std::map<int, Part> parts;
  std::vector<std::pair<int, Placing>> items;
  Part* part = nullptr;
  auto numberIn = [&](const char* name) { return attribute(text, tag, name, value) ? numberOr(value, 0) : 0.0; };
  for (std::size_t at = 0; nextTag(text, at, tag);) {
    if (tag.closing) {
      if (tag.name == "object") part = nullptr;
      continue;
    }
    if (tag.name == "model") {
      if (attribute(text, tag, "unit", value)) {
        if (value == "micron") unit = 0.001;
        else if (value == "centimeter") unit = 10;
        else if (value == "inch") unit = 25.4;
        else if (value == "foot") unit = 304.8;
        else if (value == "meter") unit = 1000;
      }
    } else if (tag.name == "object") {
      part = &parts[int(numberIn("id"))];
    } else if (tag.name == "vertex" && part) {
      const double x = numberIn("x"), y = numberIn("y"), z = numberIn("z");
      part->v.emplace_back(x, y, z);
    } else if (tag.name == "triangle" && part) {
      const int a = int(numberIn("v1")), b = int(numberIn("v2")), c = int(numberIn("v3"));
      part->t.push_back({a, b, c});
    } else if (tag.name == "component" || tag.name == "item") {
      const int id = int(numberIn("objectid"));
      const Placing where = placingOf(attribute(text, tag, "transform", value) ? value : std::string());
      if (tag.name == "item") items.emplace_back(id, where);
      else if (part) part->uses.emplace_back(id, where);
    }
  }
  // With no list of what to build, everything that is not a piece of
  // something else is built.
  if (items.empty()) {
    std::vector<int> used;
    for (const auto& p : parts)
      for (const auto& use : p.second.uses) used.push_back(use.first);
    for (const auto& p : parts)
      if (std::find(used.begin(), used.end(), p.first) == used.end()) items.emplace_back(p.first, placingOf(std::string()));
  }
  std::vector<int> groups;
  std::vector<Placing> chain;
  int laid = 0;
  for (const auto& item : items) {
    chain.assign(1, item.second);
    lay(parts, item.first, chain, unit, 0, out, groups, laid);
  }
  if (out.t.empty()) return fail(why, "No triangles");
  if (laid > 1) out.group = groups;
  return true;
}

void write3MF(const TriMesh& m, std::string& o) {
  std::string model = "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n"
                      "<model unit=\"millimeter\" xml:lang=\"en-US\" "
                      "xmlns=\"http://schemas.microsoft.com/3dmanufacturing/core/2015/02\">\n"
                      "<resources>\n<object id=\"1\" type=\"model\"><mesh><vertices>\n";
  for (const gp_XYZ& p : m.v)
    model += "<vertex x=\"" + numberText(p.X()) + "\" y=\"" + numberText(p.Y()) + "\" z=\"" + numberText(p.Z()) + "\"/>\n";
  model += "</vertices><triangles>\n";
  for (const Tri& t : m.t)
    model += "<triangle v1=\"" + std::to_string(t[0]) + "\" v2=\"" + std::to_string(t[1]) + "\" v3=\"" +
             std::to_string(t[2]) + "\"/>\n";
  model += "</triangles></mesh></object>\n</resources>\n<build>\n<item objectid=\"1\"/>\n</build>\n</model>\n";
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
  zipStored({{"[Content_Types].xml", types}, {"_rels/.rels", rels}, {"3D/3dmodel.model", model}}, o);
}

// ------------------------------------------------------------------- GLB

void writeGLB(const TriMesh& m, std::string& o) {
  // A point is written once for every group that meets at it, with the
  // normal of that group there: so a face shades smoothly across itself and
  // keeps a crisp edge against its neighbours, which one normal for the
  // point could not do.
  const bool g = m.grouped();
  std::unordered_map<std::uint64_t, std::uint32_t> slot;
  std::vector<int> from;
  std::vector<gp_XYZ> normal;
  std::vector<std::uint32_t> index;
  for (std::size_t i = 0; i < m.t.size(); ++i) {
    const Tri& t = m.t[i];
    const gp_XYZ c = (m.v[t[1]] - m.v[t[0]]).Crossed(m.v[t[2]] - m.v[t[0]]);
    const std::uint64_t group = g ? std::uint64_t(std::uint32_t(m.group[i])) : 0;
    for (int p : t) {
      const auto made = slot.try_emplace((group << 32) | std::uint32_t(p), std::uint32_t(from.size()));
      if (made.second) {
        from.push_back(p);
        normal.emplace_back(0, 0, 0);
      }
      normal[made.first->second] += c;
      index.push_back(made.first->second);
    }
  }
  std::string bin;
  float lo[3] = {0, 0, 0}, hi[3] = {0, 0, 0};
  for (std::size_t i = 0; i < from.size(); ++i) {
    const gp_XYZ& p = m.v[from[i]];
    const float xyz[3] = {float(p.X()), float(p.Y()), float(p.Z())};
    for (int k = 0; k < 3; ++k) {
      putFloat(bin, xyz[k]);
      // The smallest and largest of the numbers as written, which is what a
      // reader checks them against.
      lo[k] = i == 0 ? xyz[k] : std::min(lo[k], xyz[k]);
      hi[k] = i == 0 ? xyz[k] : std::max(hi[k], xyz[k]);
    }
  }
  for (const gp_XYZ& n : normal) {
    const double l = n.Modulus();
    putFloat(bin, l > 0 ? float(n.X() / l) : 0.0f);
    putFloat(bin, l > 0 ? float(n.Y() / l) : 0.0f);
    putFloat(bin, l > 0 ? float(n.Z() / l) : 1.0f);
  }
  for (std::uint32_t i : index) put32(bin, i);
  while (bin.size() % 4) bin.push_back('\0');

  const std::size_t points = from.size() * 12, corners = index.size() * 4;
  auto triple = [](const float* v) {
    return "[" + numberText(double(v[0])) + "," + numberText(double(v[1])) + "," + numberText(double(v[2])) + "]";
  };
  // glTF is in metres with Y up; the mesh is in millimetres with Z up. The
  // node turns and scales it, so the numbers themselves stay as they are.
  std::string json =
      "{\"asset\":{\"version\":\"2.0\",\"generator\":\"facecad\"},\"scene\":0,\"scenes\":[{\"nodes\":[0]}],"
      "\"nodes\":[{\"mesh\":0,\"matrix\":[0.001,0,0,0,0,0,-0.001,0,0,0.001,0,0,0,0,0,1]}],"
      "\"meshes\":[{\"primitives\":[{\"attributes\":{\"POSITION\":0,\"NORMAL\":1},\"indices\":2,\"mode\":4}]}],"
      "\"buffers\":[{\"byteLength\":" + std::to_string(bin.size()) + "}],"
      "\"bufferViews\":[{\"buffer\":0,\"byteOffset\":0,\"byteLength\":" + std::to_string(points) + ",\"target\":34962},"
      "{\"buffer\":0,\"byteOffset\":" + std::to_string(points) + ",\"byteLength\":" + std::to_string(points) + ",\"target\":34962},"
      "{\"buffer\":0,\"byteOffset\":" + std::to_string(2 * points) + ",\"byteLength\":" + std::to_string(corners) + ",\"target\":34963}],"
      "\"accessors\":[{\"bufferView\":0,\"componentType\":5126,\"count\":" + std::to_string(from.size()) +
      ",\"type\":\"VEC3\",\"min\":" + triple(lo) + ",\"max\":" + triple(hi) + "},"
      "{\"bufferView\":1,\"componentType\":5126,\"count\":" + std::to_string(from.size()) + ",\"type\":\"VEC3\"},"
      "{\"bufferView\":2,\"componentType\":5125,\"count\":" + std::to_string(index.size()) + ",\"type\":\"SCALAR\"}]}";
  while (json.size() % 4) json.push_back(' ');

  put32(o, 0x46546C67u);                                   // "glTF"
  put32(o, 2);
  put32(o, std::uint32_t(12 + 8 + json.size() + 8 + bin.size()));
  put32(o, std::uint32_t(json.size()));
  put32(o, 0x4E4F534Au);                                   // "JSON"
  o += json;
  put32(o, std::uint32_t(bin.size()));
  put32(o, 0x004E4942u);                                   // "BIN"
  o += bin;
}

// ------------------------------------------------------------------ USDA

void writeUSDA(const TriMesh& m, std::string& o) {
  o += "#usda 1.0\n(\n    defaultPrim = \"Mesh\"\n    metersPerUnit = 0.001\n    upAxis = \"Z\"\n)\n\n"
       "def Mesh \"Mesh\"\n{\n    int[] faceVertexCounts = [";
  for (std::size_t i = 0; i < m.t.size(); ++i) o += i ? ", 3" : "3";
  o += "]\n    int[] faceVertexIndices = [";
  for (std::size_t i = 0; i < m.t.size(); ++i) {
    if (i) o += ", ";
    o += std::to_string(m.t[i][0]) + ", " + std::to_string(m.t[i][1]) + ", " + std::to_string(m.t[i][2]);
  }
  o += "]\n    point3f[] points = [";
  for (std::size_t i = 0; i < m.v.size(); ++i) {
    if (i) o += ", ";
    o += "(" + numberText(m.v[i].X()) + ", " + numberText(m.v[i].Y()) + ", " + numberText(m.v[i].Z()) + ")";
  }
  o += "]\n    uniform token subdivisionScheme = \"none\"\n}\n";
}

}  // namespace

// -------------------------------------------------------------- the zip's

std::uint32_t crc32(const std::string& bytes) {
  // Worked out once, by the first caller. (As a local static it is also made
  // once when two threads ask at the same moment, which a flag would not be.)
  static const std::array<std::uint32_t, 256> table = [] {
    std::array<std::uint32_t, 256> t{};
    for (std::uint32_t i = 0; i < 256; ++i) {
      std::uint32_t c = i;
      for (int k = 0; k < 8; ++k) c = c & 1 ? 0xEDB88320u ^ (c >> 1) : c >> 1;
      t[i] = c;
    }
    return t;
  }();
  std::uint32_t c = 0xFFFFFFFFu;
  for (unsigned char ch : bytes) c = table[(c ^ ch) & 0xFF] ^ (c >> 8);
  return c ^ 0xFFFFFFFFu;
}

bool inflate(const std::string& packed, std::string& out) {
  out.clear();
  Bits b(packed);
  for (;;) {
    const int last = b.get(1), kind = b.get(2);
    if (b.starved) return false;
    if (kind == 0) {
      // Bytes as they are, starting at the next whole byte: how many, and
      // the same number with every bit turned as a check.
      b.hold = 0;
      b.count = 0;
      if (b.at + 4 > packed.size()) return false;
      const std::uint32_t len = get16(packed, b.at), check = get16(packed, b.at + 2);
      if ((len ^ 0xFFFFu) != check || b.at + 4 + len > packed.size()) return false;
      out.append(packed, b.at + 4, len);
      b.at += 4 + len;
    } else if (kind == 1) {
      // The code every deflater knows without being told.
      int length[288 + 30];
      for (int i = 0; i < 288; ++i) length[i] = i < 144 ? 8 : (i < 256 ? 9 : (i < 280 ? 7 : 8));
      for (int i = 0; i < 30; ++i) length[288 + i] = 5;
      Code lit, dist;
      if (!makeCode(lit, length, 288) || !makeCode(dist, length + 288, 30)) return false;
      if (!unpack(b, out, lit, dist)) return false;
    } else if (kind == 2) {
      // A code made for this block, itself sent packed: first the code its
      // own lengths are written in, then the lengths.
      const int lits = b.get(5) + 257, dists = b.get(5) + 1, heads = b.get(4) + 4;
      if (b.starved || lits > 286 || dists > 30) return false;
      static const int order[19] = {16, 17, 18, 0, 8, 7, 9, 6, 10, 5, 11, 4, 12, 3, 13, 2, 14, 1, 15};
      int head[19] = {0};
      for (int i = 0; i < heads; ++i) head[order[i]] = b.get(3);
      Code lengths;
      if (b.starved || !makeCode(lengths, head, 19)) return false;
      int length[286 + 30] = {0};
      for (int i = 0; i < lits + dists;) {
        const int sym = decode(b, lengths);
        if (sym < 0) return false;
        if (sym < 16) {
          length[i++] = sym;
          continue;
        }
        int same = 0, times = 0;
        if (sym == 16) {
          if (i == 0) return false;
          same = length[i - 1];
          times = 3 + b.get(2);
        } else if (sym == 17) {
          times = 3 + b.get(3);
        } else {
          times = 11 + b.get(7);
        }
        if (b.starved || i + times > lits + dists) return false;
        while (times-- > 0) length[i++] = same;
      }
      if (length[256] == 0) return false;        // a block with no way to end
      Code lit, dist;
      if (!makeCode(lit, length, lits) || !makeCode(dist, length + lits, dists)) return false;
      if (!unpack(b, out, lit, dist)) return false;
    } else {
      return false;
    }
    if (last) break;
  }
  return true;
}

// ------------------------------------------------------------ in and out

Format formatOf(const std::string& path) {
  const std::size_t dot = path.find_last_of('.');
  if (dot == std::string::npos) return Format::Unknown;
  const std::string e = lowered(path.substr(dot));
  if (e == ".stl") return Format::STL;
  if (e == ".obj") return Format::OBJ;
  if (e == ".ply") return Format::PLY;
  if (e == ".3mf") return Format::ThreeMF;
  if (e == ".off") return Format::OFF;
  if (e == ".glb") return Format::GLB;
  if (e == ".usda") return Format::USDA;
  return Format::Unknown;
}

double millimetresPer(Unit u) {
  switch (u) {
    case Unit::Millimetre: return 1;
    case Unit::Centimetre: return 10;
    case Unit::Metre: return 1000;
    case Unit::Inch: return 25.4;
    case Unit::Foot: return 304.8;
  }
  return 1;
}

bool readBytes(const std::string& bytes, Format f, TriMesh& out, std::string* why) {
  out = TriMesh();
  bool ok = false;
  switch (f) {
    case Format::STL:
    case Format::STLText: ok = readSTL(bytes, out, why); break;
    case Format::OBJ: ok = readOBJ(bytes, out, why); break;
    case Format::PLY:
    case Format::PLYText: ok = readPLY(bytes, out, why); break;
    case Format::ThreeMF: ok = read3MF(bytes, out, why); break;
    case Format::OFF: ok = readOFF(bytes, out, why); break;
    case Format::GLB:
    case Format::USDA: ok = fail(why, "Written only"); break;
    case Format::Unknown: ok = fail(why, "Unknown file type"); break;
  }
  // A triangle that names a point the file does not hold: nothing after it
  // can be trusted either.
  const int have = int(out.v.size());
  for (std::size_t i = 0; ok && i < out.t.size(); ++i)
    for (int p : out.t[i])
      if (p < 0 || p >= have) ok = fail(why, "File is damaged");
  if (!ok) out = TriMesh();
  return ok;
}

bool writeBytes(const TriMesh& m, Format f, std::string& out, std::string* why) {
  out.clear();
  if (m.t.empty()) return fail(why, "No triangles");
  switch (f) {
    case Format::STL: writeSTL(m, false, out); return true;
    case Format::STLText: writeSTL(m, true, out); return true;
    case Format::OBJ: writeOBJ(m, out); return true;
    case Format::PLY: writePLY(m, false, out); return true;
    case Format::PLYText: writePLY(m, true, out); return true;
    case Format::ThreeMF: write3MF(m, out); return true;
    case Format::OFF: writeOFF(m, out); return true;
    case Format::GLB: writeGLB(m, out); return true;
    case Format::USDA: writeUSDA(m, out); return true;
    case Format::Unknown: break;
  }
  return fail(why, "Unknown file type");
}

bool readFile(const std::string& path, TriMesh& out, std::string* why) {
  // Whatever `out` held goes first: a file that cannot be opened must not
  // leave the last mesh standing in for it.
  out = TriMesh();
  const Format f = formatOf(path);
  if (f == Format::Unknown) return fail(why, "Unknown file type");
  std::ifstream in(path, std::ios::binary);
  if (!in) return fail(why, "Cannot open file");
  const std::string bytes((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
  return readBytes(bytes, f, out, why);
}

bool writeFile(const std::string& path, const TriMesh& m, Format f, std::string* why) {
  if (f == Format::Unknown) f = formatOf(path);
  std::string bytes;
  if (!writeBytes(m, f, bytes, why)) return false;
  std::ofstream o(path, std::ios::binary);
  if (!o) return fail(why, "Cannot write file");
  o.write(bytes.data(), std::streamsize(bytes.size()));
  o.flush();
  return o ? true : fail(why, "Cannot write file");
}

}  // namespace fc::mesh
