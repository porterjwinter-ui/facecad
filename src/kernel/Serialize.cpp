#include "Serialize.hpp"
#include "Numbers.hpp"
#include <Standard_Failure.hxx>

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <sstream>
#include <map>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace fc {
namespace {

// ============================================================ enum tables
//
// Enums go to disk as names. An integer would be smaller and would also make
// inserting an enumerator silently reinterpret every existing file; a name
// fails loudly instead. The static_asserts pin the last enumerator of each
// enum, so reordering or inserting one breaks the build here rather than
// breaking files in the field.

const char* const kFeatureKindName[] = {
  "Box", "Cylinder", "Cut", "Fuse", "Fillet", "OffsetFace", "Sketch", "Pad",
  "FilletEdges", "Chamfer", "Revolve", "Loft", "Mirror", "LinearPattern",
  "CircularPattern", "Shell", "Move",
  "Sphere", "Torus", "Cone", "Wedge",
  "Draft", "Scale", "SplitBody", "Thicken", "Intersect",
  "Sweep", "Coil", "Pipe",
  "ConstructionPlane", "ConstructionAxis", "ConstructionPoint", "Hole",
  "Import", "Canvas", "Combine", "RemoveBody", "DeleteFace", "SplitFace",
  "PointHole", "Emboss", "Rib", "Thread", "Pattern", "Surface", "SurfaceEdit", "Form",
  "Part", "Fit", "Mesh" };
// The tripwire pins the LAST enumerator, so appending a kind without adding
// its name here breaks the build rather than writing a file that reads back as
// something else.
static_assert(static_cast<int>(FeatureKind::Mesh) == 49, "FeatureKind changed; the file format must change with it");

const char* const kKindName[] = { "Face", "Edge", "Vertex" };
static_assert(static_cast<int>(Kind::Vertex) == 2, "Kind changed; the file format must change with it");

const char* const kProvenanceName[] = { "Primitive", "Generated", "Modified", "Derived" };
static_assert(static_cast<int>(Provenance::Derived) == 3, "Provenance changed; the file format must change with it");

const char* const kGeomTypeName[] = { "Point", "Line", "Circle", "Arc", "Ellipse", "BSpline", "Text" };
static_assert(static_cast<int>(sketch::GeomType::Text) == 6, "GeomType changed; the file format must change with it");

const char* const kConstraintTypeName[] = {
  "Coincident", "PointOnObject", "Horizontal", "Vertical", "Parallel",
  "Perpendicular", "Tangent", "Equal", "Distance", "DistanceX", "DistanceY",
  "Radius", "Diameter", "Angle", "CoordinateX", "CoordinateY",
  "Symmetric", "Midpoint", "Curvature", "Offset" };
static_assert(static_cast<int>(sketch::ConstraintType::Offset) == 19, "ConstraintType changed; the file format must change with it");

const char* const kAlignmentName[] = { "Unset", "Aligned", "AntiAligned" };
static_assert(static_cast<int>(sketch::Alignment::AntiAligned) == 2, "Alignment changed; the file format must change with it");

template <class E, std::size_t N>
const char* enumName(E e, const char* const (&tbl)[N]) {
  const auto i = static_cast<std::size_t>(e);
  return i < N ? tbl[i] : "?";
}
template <class E, std::size_t N>
bool enumValue(const std::string& s, const char* const (&tbl)[N], E& out) {
  for (std::size_t i = 0; i < N; ++i)
    if (s == tbl[i]) { out = static_cast<E>(i); return true; }
  return false;
}

// =================================================================== JSON

struct Json {
  enum class T { Null, Bool, Num, Str, Arr, Obj };
  T           t = T::Null;
  bool        b = false;
  double      num = 0;
  std::string str;
  std::vector<Json>                         arr;
  std::vector<std::pair<std::string, Json>> obj;   // insertion order, for diffs

  const Json* member(std::string_view k) const {
    if (t != T::Obj) return nullptr;
    for (const auto& kv : obj) if (kv.first == k) return &kv.second;
    return nullptr;
  }
};

class JsonParser {
public:
  explicit JsonParser(const std::string& s) : mySrc(s) {}

  bool run(Json& out) {
    skip();
    if (!value(out, 0)) return false;
    skip();
    if (myAt != mySrc.size()) return fail("trailing content after the document");
    return true;
  }
  const std::string& error() const { return myErr; }

private:
  // Depth is bounded so a pathological file is an error rather than a stack
  // overflow. Real documents nest four deep.
  static constexpr int kMaxDepth = 64;

  bool fail(const std::string& what) {
    if (!myErr.empty()) return false;          // keep the innermost message
    std::size_t line = 1, col = 1;
    for (std::size_t i = 0; i < myAt && i < mySrc.size(); ++i) {
      if (mySrc[i] == '\n') { ++line; col = 1; } else ++col;
    }
    myErr = "line " + std::to_string(line) + " column " + std::to_string(col) + ": " + what;
    return false;
  }

  void skip() {
    while (myAt < mySrc.size()) {
      const char c = mySrc[myAt];
      if (c == ' ' || c == '\t' || c == '\n' || c == '\r') ++myAt; else break;
    }
  }
  bool eat(char c) { skip(); if (myAt < mySrc.size() && mySrc[myAt] == c) { ++myAt; return true; } return false; }
  // Says what was found as well as what was wanted: a file that fails to
  // load is usually being read by someone with the file open beside them.
  std::string found() const {
    if (myAt >= mySrc.size()) return "the file ends here";
    return std::string("found '") + mySrc[myAt] + "'";
  }
  bool expect(char c) {
    if (eat(c)) return true;
    return fail(std::string("expected '") + c + "', " + found());
  }
  bool literal(const char* lit) {
    const std::size_t n = std::strlen(lit);
    if (mySrc.compare(myAt, n, lit) != 0) return false;
    myAt += n;
    return true;
  }

  bool value(Json& out, int depth) {
    if (depth > kMaxDepth) return fail("nesting is too deep");
    skip();
    if (myAt >= mySrc.size()) return fail("unexpected end of file");
    switch (mySrc[myAt]) {
      case '{': return object(out, depth);
      case '[': return array(out, depth);
      case '"': out.t = Json::T::Str; return string(out.str);
      case 't': if (literal("true"))  { out.t = Json::T::Bool; out.b = true;  return true; } return fail("bad literal");
      case 'f': if (literal("false")) { out.t = Json::T::Bool; out.b = false; return true; } return fail("bad literal");
      case 'n': if (literal("null"))  { out.t = Json::T::Null; return true; } return fail("bad literal");
      default:  return number(out);
    }
  }

  bool object(Json& out, int depth) {
    out.t = Json::T::Obj;
    if (!expect('{')) return false;
    if (eat('}')) return true;
    for (;;) {
      skip();
      std::string key;
      if (myAt >= mySrc.size() || mySrc[myAt] != '"') return fail("expected a member name, " + found());
      if (!string(key)) return false;
      if (!expect(':')) return false;
      Json v;
      if (!value(v, depth + 1)) return false;
      out.obj.emplace_back(std::move(key), std::move(v));
      if (eat(',')) continue;
      return expect('}');
    }
  }

  bool array(Json& out, int depth) {
    out.t = Json::T::Arr;
    if (!expect('[')) return false;
    if (eat(']')) return true;
    for (;;) {
      Json v;
      if (!value(v, depth + 1)) return false;
      out.arr.push_back(std::move(v));
      if (eat(',')) continue;
      return expect(']');
    }
  }

  static void utf8(std::string& s, unsigned cp) {
    if (cp < 0x80)        { s += char(cp); }
    else if (cp < 0x800)  { s += char(0xC0 | (cp >> 6)); s += char(0x80 | (cp & 0x3F)); }
    else if (cp < 0x10000){ s += char(0xE0 | (cp >> 12)); s += char(0x80 | ((cp >> 6) & 0x3F)); s += char(0x80 | (cp & 0x3F)); }
    else                  { s += char(0xF0 | (cp >> 18)); s += char(0x80 | ((cp >> 12) & 0x3F));
                            s += char(0x80 | ((cp >> 6) & 0x3F)); s += char(0x80 | (cp & 0x3F)); }
  }

  bool hex4(unsigned& cp) {
    if (myAt + 4 > mySrc.size()) return fail("truncated \\u escape");
    cp = 0;
    for (int i = 0; i < 4; ++i) {
      const char c = mySrc[myAt + i];
      cp <<= 4;
      if      (c >= '0' && c <= '9') cp |= unsigned(c - '0');
      else if (c >= 'a' && c <= 'f') cp |= unsigned(c - 'a' + 10);
      else if (c >= 'A' && c <= 'F') cp |= unsigned(c - 'A' + 10);
      else return fail("bad \\u escape");
    }
    myAt += 4;
    return true;
  }

  bool string(std::string& out) {
    if (!expect('"')) return false;
    out.clear();
    for (;;) {
      if (myAt >= mySrc.size()) return fail("unterminated string");
      const char c = mySrc[myAt++];
      if (c == '"') return true;
      if (c != '\\') {
        if (static_cast<unsigned char>(c) < 0x20) return fail("raw control character in a string");
        out += c;
        continue;
      }
      if (myAt >= mySrc.size()) return fail("unterminated escape");
      switch (mySrc[myAt++]) {
        case '"':  out += '"';  break;
        case '\\': out += '\\'; break;
        case '/':  out += '/';  break;
        case 'b':  out += '\b'; break;
        case 'f':  out += '\f'; break;
        case 'n':  out += '\n'; break;
        case 'r':  out += '\r'; break;
        case 't':  out += '\t'; break;
        case 'u': {
          unsigned cp = 0;
          if (!hex4(cp)) return false;
          if (cp >= 0xD800 && cp <= 0xDBFF) {          // leading surrogate
            unsigned lo = 0;
            if (myAt + 1 < mySrc.size() && mySrc[myAt] == '\\' && mySrc[myAt + 1] == 'u') {
              myAt += 2;
              if (!hex4(lo)) return false;
              if (lo >= 0xDC00 && lo <= 0xDFFF)
                cp = 0x10000 + ((cp - 0xD800) << 10) + (lo - 0xDC00);
              else return fail("unpaired surrogate escape");
            } else return fail("unpaired surrogate escape");
          }
          utf8(out, cp);
          break;
        }
        default: return fail("unknown escape");
      }
    }
  }

  bool number(Json& out) {
    const std::size_t start = myAt;
    while (myAt < mySrc.size() && std::strchr("+-0123456789.eE", mySrc[myAt])) ++myAt;
    if (myAt == start) return fail("expected a value");
    const std::string tok = mySrc.substr(start, myAt - start);
    double v = 0;
    if (readNumber(tok, 0, v) != tok.size()) return fail("malformed number '" + tok + "'");
    if (!std::isfinite(v)) return fail("non-finite number '" + tok + "'");
    out.t = Json::T::Num;
    out.num = v;
    return true;
  }

  const std::string& mySrc;
  std::size_t        myAt = 0;
  std::string        myErr;
};

// ================================================================= output

// Shortest representation that reads back bit-identical. Plain %.17g would
// also round-trip but turns 0.1 into 0.10000000000000001 in every diff.
std::string numText(double v) { return numberText(v); }

std::string quote(const std::string& s) {
  std::string o = "\"";
  for (const char c : s) {
    switch (c) {
      case '"':  o += "\\\""; break;
      case '\\': o += "\\\\"; break;
      case '\b': o += "\\b";  break;
      case '\f': o += "\\f";  break;
      case '\n': o += "\\n";  break;
      case '\r': o += "\\r";  break;
      case '\t': o += "\\t";  break;
      default:
        if (static_cast<unsigned char>(c) < 0x20) {
          char e[8];
          std::snprintf(e, sizeof e, "\\u%04x", static_cast<unsigned char>(c));
          o += e;
        } else o += c;   // UTF-8 passes through, so names stay readable
    }
  }
  return o + "\"";
}

// A uint64 goes out as a quoted decimal string. JSON numbers are doubles and
// silently lose the low bits of a seed above 2^53, and a seed that changed by
// one bit is a reference that no longer resolves.
std::string u64Text(std::uint64_t v) { return "\"" + std::to_string(v) + "\""; }

struct Writer {
  std::ostringstream out;
  bool               ok = true;
  std::string        error;

  void num(double v) {
    if (!std::isfinite(v)) {
      ok = false;
      if (error.empty()) error = "a parameter is not a finite number; refusing to write a file that cannot be read back";
      out << '0';
      return;
    }
    out << numText(v);
  }
};

void writeElementKey(Writer& w, const ElementKey& k) {
  w.out << "{\"feature\": " << k.feature
        << ", \"kind\": "   << quote(enumName(k.kind, kKindName))
        << ", \"prov\": "   << quote(enumName(k.prov, kProvenanceName))
        << ", \"seed\": "   << u64Text(k.seed)
        << ", \"parent\": " << u64Text(k.parent) << "}";
}

void writeSketch(Writer& w, const sketch::Sketch& s) {
  w.out << "      \"sketch\": {\n        \"entities\": [";
  bool first = true;
  for (const auto& e : s.entities()) {
    w.out << (first ? "\n          " : ",\n          ");
    first = false;
    // The entity's geometry by value. The solver's slot INDICES are not
    // written: they are an implementation detail of one live sketch's flat
    // parameter store and mean nothing outside it.
    std::vector<double> v;
    switch (e.type) {
      case sketch::GeomType::Point:
      case sketch::GeomType::Text: {
        double x, y;
        s.pointAt(e.id, 0, x, y);
        v = {x, y};
        break;
      }
      case sketch::GeomType::Line: {
        double x1, y1, x2, y2;
        s.lineOf(e.id, x1, y1, x2, y2);
        v = {x1, y1, x2, y2};
        break;
      }
      case sketch::GeomType::Circle: {
        double cx, cy, r;
        s.circleOf(e.id, cx, cy, r);
        v = {cx, cy, r};
        break;
      }
      case sketch::GeomType::BSpline: {
        // The poles, in order. Degree is DERIVED from their count rather than
        // written, so a file can never claim a degree its poles cannot carry.
        std::vector<std::pair<double,double>> poles;
        s.splineDefPoints(e.id, poles);     // a fit spline's fit points
        for (const auto& pt : poles) { v.push_back(pt.first); v.push_back(pt.second); }
        break;
      }
      case sketch::GeomType::Ellipse: {
        // The SOLVER's own five parameters -- centre, focus, minor radius --
        // written straight out. Writing the friendlier (centre, major, minor,
        // angle) form instead would mean converting back on load, and the
        // round trip through a major radius derived from a focal distance is
        // not exact.
        const sketch::Entity* ent = s.entity(e.id);
        if (ent && ent->params.size() >= 5)
          for (int i = 0; i < 5; ++i) v.push_back(s.paramAt(ent->params[std::size_t(i)]));
        break;
      }
      case sketch::GeomType::Arc: {
        // Centre, radius, the two angles, then the endpoints. The angles are
        // recovered from the endpoints rather than read out of the solver's
        // slots, then wound so the sweep is the positive one -- which is the
        // convention profilesOf() already uses to decide which way round an
        // arc goes. Taking atan2's principal value on its own would turn any
        // sweep wider than pi into its complement: a different arc, and so a
        // different profile.
        double cx, cy, r, sx, sy, ex, ey;
        s.circleOf(e.id, cx, cy, r);
        s.pointAt(e.id, 0, sx, sy);
        s.pointAt(e.id, 1, ex, ey);
        const double a0 = std::atan2(sy - cy, sx - cx);
        double a1 = std::atan2(ey - cy, ex - cx);
        while (a1 < a0) a1 += 2 * M_PI;
        v = {cx, cy, r, a0, a1, sx, sy, ex, ey};
        break;
      }
    }

    w.out << "{\"id\": " << e.id
          << ", \"type\": " << quote(enumName(e.type, kGeomTypeName))
          << ", \"name\": " << quote(e.name)
          << ", \"construction\": " << (e.construction ? "true" : "false")
          << (e.centerline ? ", \"centerline\": true" : "")
          << (e.type == sketch::GeomType::BSpline && e.splineDeg ? ", \"degree\": " + std::to_string(e.splineDeg) : std::string())
          << (e.type == sketch::GeomType::BSpline && e.periodic ? ", \"closed\": true" : "")
          << (e.type == sketch::GeomType::BSpline && e.fit ? ", \"fit\": true" : "")
          << (e.projected.empty() ? std::string() : ", \"projected\": " + quote(e.projected))
          << ", \"values\": [";
    for (std::size_t i = 0; i < v.size(); ++i) { if (i) w.out << ", "; w.num(v[i]); }
    w.out << "]";
    if (e.type == sketch::GeomType::BSpline && e.fit) {
      w.out << ", \"tangents\": [";
      for (std::size_t i = 0; i < e.fitTangents.size(); ++i) {
        if (i) w.out << ", ";
        w.num(e.fitTangents[i].first); w.out << ", "; w.num(e.fitTangents[i].second);
      }
      w.out << "]";
    }
    if (e.type == sketch::GeomType::Text) {
      w.out << ", \"text\": " << quote(e.text) << ", \"font\": " << quote(e.font) << ", \"height\": ";
      w.num(e.textHeight);
      w.out << ", \"angle\": ";
      w.num(e.textAngle);
      w.out << ", \"bold\": " << (e.bold ? "true" : "false")
            << ", \"italic\": " << (e.italic ? "true" : "false");
      if (e.textAlign) w.out << ", \"align\": " << e.textAlign;
      if (e.textPath) w.out << ", \"path\": " << e.textPath;
      if (e.textFlip) w.out << ", \"flip\": true";
      if (e.textBox.size() == 4) {
        w.out << ", \"box\": [" << e.textBox[0] << ", " << e.textBox[1] << ", " << e.textBox[2] << ", "
              << e.textBox[3] << "], \"valign\": " << e.textVAlign;
      }
    }
    w.out << "}";
  }
  w.out << (first ? "" : "\n        ") << "],\n        \"constraints\": [";

  first = true;
  for (const auto& c : s.constraints()) {
    w.out << (first ? "\n          " : ",\n          ");
    first = false;
    w.out << "{\"id\": " << c.id
          << ", \"type\": " << quote(enumName(c.type, kConstraintTypeName))
          << ", \"name\": " << quote(c.name)
          << ", \"operands\": [";
    for (std::size_t i = 0; i < c.operands.size(); ++i) { if (i) w.out << ", "; w.out << c.operands[i]; }
    w.out << "], \"parts\": [";
    for (std::size_t i = 0; i < c.operandPart.size(); ++i) { if (i) w.out << ", "; w.out << c.operandPart[i]; }
    w.out << "], \"value\": ";
    w.num(c.value);
    // alignment and halfSpace are the reason this file exists at version 1.
    w.out << ", \"driving\": "   << (c.driving ? "true" : "false")
          << ", \"alignment\": " << quote(enumName(c.alignment, kAlignmentName))
          << ", \"halfSpace\": " << c.halfSpace
          << ", \"expression\": " << quote(c.expression);
    if (c.hasLabel) {
      w.out << ", \"label\": [";
      w.num(c.labelU); w.out << ", "; w.num(c.labelV);
      w.out << "]";
    }
    w.out << "}";
  }
  w.out << (first ? "" : "\n        ") << "]\n      }";
}

// A flat string->string object. Keys are written sorted (std::map order) so a
// saved file diffs cleanly between sessions.
void writeProps(Writer& w, const std::map<std::string, std::string>& props,
                const char* indent) {
  w.out << "{";
  bool first = true;
  for (const auto& kv : props) {
    w.out << (first ? "\n" : ",\n") << indent << "  " << quote(kv.first) << ": " << quote(kv.second);
    first = false;
  }
  w.out << (first ? "" : std::string("\n") + indent) << "}";
}

void writeFeature(Writer& w, const Feature& f) {
  w.out << "    {\n"
        << "      \"id\": " << f.id << ",\n"
        << "      \"kind\": " << quote(enumName(f.kind, kFeatureKindName)) << ",\n"
        << "      \"name\": " << quote(f.name) << ",\n"
        << "      \"suppressed\": " << (f.suppressed ? "true" : "false") << ",\n";
  if (f.profileOf) w.out << "      \"profileOf\": " << f.profileOf << ",\n";

  // Axis/direction for Revolve, Mirror and both patterns; the sketch plane for
  // a Sketch. These are geometry the feature cannot be rebuilt without, and
  // leaving them out is how a saved revolve comes back on the wrong axis.
  w.out << "      \"axisOrigin\": [";
  w.num(f.axisOrigin.X()); w.out << ", "; w.num(f.axisOrigin.Y());
  w.out << ", "; w.num(f.axisOrigin.Z()); w.out << "],\n";
  w.out << "      \"axisDir\": [";
  w.num(f.axisDir.X()); w.out << ", "; w.num(f.axisDir.Y());
  w.out << ", "; w.num(f.axisDir.Z()); w.out << "],\n";
  w.out << "      \"planeOrigin\": [";
  w.num(f.planeOrigin.X()); w.out << ", "; w.num(f.planeOrigin.Y());
  w.out << ", "; w.num(f.planeOrigin.Z()); w.out << "],\n";
  w.out << "      \"planeNormal\": [";
  w.num(f.planeNormal.X()); w.out << ", "; w.num(f.planeNormal.Y());
  w.out << ", "; w.num(f.planeNormal.Z()); w.out << "],\n";
  w.out << "      \"planeXDir\": [";
  w.num(f.planeXDir.X()); w.out << ", "; w.num(f.planeXDir.Y());
  w.out << ", "; w.num(f.planeXDir.Z()); w.out << "],\n";
  w.out << "      \"hasPlaneFace\": " << (f.hasPlaneFace ? "true" : "false") << ",\n";
  if (f.hasPlaneFace) {
    w.out << "      \"planeFace\": ";
    writeElementKey(w, f.planeFace);
    w.out << ",\n";
  }
  w.out << "      \"profiles\": [";
  for (std::size_t i = 0; i < f.profiles.size(); ++i)
    w.out << (i ? ", " : "") << f.profiles[i];
  w.out << "],\n";
  if (!f.props.empty()) {
    w.out << "      \"props\": ";
    writeProps(w, f.props, "      ");
    w.out << ",\n";
  }

  w.out << "      \"params\": [";
  for (std::size_t i = 0; i < f.params.size(); ++i) {
    w.out << (i ? ",\n        " : "\n        ");
    w.out << "{\"name\": " << quote(f.params[i].name) << ", \"value\": ";
    w.num(f.params[i].value);
    w.out << ", \"expression\": " << quote(f.params[i].expression);
    if (f.params[i].isAngle) w.out << ", \"angle\": true";
    if (f.params[i].plain) w.out << ", \"plain\": true";
    w.out << "}";
  }
  w.out << (f.params.empty() ? "" : "\n      ") << "],\n";

  w.out << "      \"refs\": [";
  for (std::size_t i = 0; i < f.refs.size(); ++i) {
    w.out << (i ? ",\n        " : "\n        ");
    writeElementKey(w, f.refs[i]);
  }
  w.out << (f.refs.empty() ? "" : "\n      ") << "]";

  if (f.sketch) { w.out << ",\n"; writeSketch(w, *f.sketch); }
  w.out << "\n    }";
}

// ================================================================== input

// Typed member access with a message that names the offending member rather
// than just its type. A file that fails to load has to say why.
struct Reader {
  std::string error;

  bool fail(const std::string& where, const std::string& what) {
    if (error.empty()) error = where + ": " + what;
    return false;
  }
  const Json* need(const Json& o, const char* key, Json::T t, const std::string& where) {
    const Json* m = o.member(key);
    if (!m) { fail(where, std::string("missing \"") + key + "\""); return nullptr; }
    if (m->t != t) { fail(where, std::string("\"") + key + "\" has the wrong type"); return nullptr; }
    return m;
  }
  bool str(const Json& o, const char* key, const std::string& where, std::string& out) {
    const Json* m = need(o, key, Json::T::Str, where);
    if (!m) return false;
    out = m->str;
    return true;
  }
  bool boolean(const Json& o, const char* key, const std::string& where, bool& out) {
    const Json* m = need(o, key, Json::T::Bool, where);
    if (!m) return false;
    out = m->b;
    return true;
  }
  bool real(const Json& o, const char* key, const std::string& where, double& out) {
    const Json* m = need(o, key, Json::T::Num, where);
    if (!m) return false;
    out = m->num;
    return true;
  }
  // Integers arrive as JSON numbers and must be exactly integral: a feature
  // id of 3.5 is a corrupt file, not a rounding opportunity.
  bool integer(const Json& o, const char* key, const std::string& where,
               double lo, double hi, long long& out) {
    double v = 0;
    if (!real(o, key, where, v)) return false;
    if (v != std::floor(v) || v < lo || v > hi)
      return fail(where, std::string("\"") + key + "\" is not a whole number in range");
    out = static_cast<long long>(v);
    return true;
  }
  bool u64(const Json& o, const char* key, const std::string& where, std::uint64_t& out) {
    std::string s;
    if (!str(o, key, where, s)) return false;
    if (s.empty() || s.find_first_not_of("0123456789") != std::string::npos)
      return fail(where, std::string("\"") + key + "\" is not a decimal integer");
    errno = 0;
    char* end = nullptr;
    const unsigned long long v = std::strtoull(s.c_str(), &end, 10);
    if (errno == ERANGE || end != s.c_str() + s.size())
      return fail(where, std::string("\"") + key + "\" does not fit in 64 bits");
    out = static_cast<std::uint64_t>(v);
    return true;
  }
  template <class E, std::size_t N>
  bool enumeration(const Json& o, const char* key, const char* const (&tbl)[N],
                   const std::string& where, E& out) {
    std::string s;
    if (!str(o, key, where, s)) return false;
    if (!enumValue(s, tbl, out))
      return fail(where, std::string("\"") + key + "\": unknown value \"" + s + "\"");
    return true;
  }
};

// Sketch publishes its entities and constraints read-only, and that is on
// purpose: the branch flags are captured from the geometry AS DRAWN and
// nothing in the editing path may rewrite them. A loader is the one caller
// that must, because for a saved sketch the record of what was drawn is the
// FILE -- which is the whole reason alignment and halfSpace are stored.
// Keeping the exception in one named function keeps it visible instead of
// widening Sketch's writable surface for every caller.
template <class T>
T& asWritten(const T& v) { return const_cast<T&>(v); }

// A flat string->string object, as writeProps() writes it. Absent is fine
// (older file, or nothing to say); present with a non-string value is not.
bool readProps(Reader& rd, const Json& o, const char* key, const std::string& where,
               std::map<std::string, std::string>& out) {
  const Json* jp = o.member(key);
  if (!jp) return true;
  if (jp->t != Json::T::Obj) { rd.error = where + ": " + key + " must be an object"; return false; }
  for (const auto& kv : jp->obj) {
    if (kv.second.t != Json::T::Str) {
      rd.error = where + ": " + key + "." + kv.first + " must be a string"; return false;
    }
    out[kv.first] = kv.second.str;
  }
  return true;
}

bool readElementKey(Reader& rd, const Json& j, const std::string& where, ElementKey& out) {
  if (j.t != Json::T::Obj) return rd.fail(where, "reference is not an object");
  long long feat = 0;
  if (!rd.integer(j, "feature", where, 0, 4294967295.0, feat)) return false;
  out.feature = static_cast<FeatureId>(feat);
  if (!rd.enumeration(j, "kind", kKindName, where, out.kind)) return false;
  if (!rd.enumeration(j, "prov", kProvenanceName, where, out.prov)) return false;
  if (!rd.u64(j, "seed", where, out.seed)) return false;
  if (!rd.u64(j, "parent", where, out.parent)) return false;
  return true;
}

// A hostile or corrupt file must not be able to make the loader spin. Real
// sketches never leave gaps anywhere near this size.
constexpr std::uint64_t kMaxIdGap = 100000;

bool readSketch(Reader& rd, const Json& j, const std::string& where, sketch::Sketch& s) {
  const Json* ents = rd.need(j, "entities", Json::T::Arr, where);
  if (!ents) return false;
  const Json* cons = rd.need(j, "constraints", Json::T::Arr, where);
  if (!cons) return false;

  // --- entities ---------------------------------------------------------
  // Entities are never removed, so their ids are the contiguous sequence the
  // authoring API hands out. Rebuilding through that API therefore lands on
  // the same ids; anything else in the file is corruption, and renumbering
  // would break every pad wall named after a sketch entity.
  for (const Json& e : ents->arr) {
    if (e.t != Json::T::Obj) return rd.fail(where, "entity is not an object");
    long long id = 0;
    if (!rd.integer(e, "id", where, 1, 4294967295.0, id)) return false;
    const std::string ewhere = where + " entity " + std::to_string(id);

    sketch::GeomType type{};
    if (!rd.enumeration(e, "type", kGeomTypeName, ewhere, type)) return false;
    std::string name;
    if (!rd.str(e, "name", ewhere, name)) return false;
    bool construction = false;
    if (!rd.boolean(e, "construction", ewhere, construction)) return false;

    const Json* vals = rd.need(e, "values", Json::T::Arr, ewhere);
    if (!vals) return false;
    std::vector<double> v;
    for (const Json& x : vals->arr) {
      if (x.t != Json::T::Num) return rd.fail(ewhere, "\"values\" holds something that is not a number");
      v.push_back(x.num);
    }

    // Written as an explicit table rather than a chain ending in "or 9": the
    // fallthrough silently claimed an ellipse's five values should be nine.
    // A spline has as many values as it has poles, so it is checked for
    // plausibility rather than against a fixed count.
    if (type == sketch::GeomType::BSpline) {
      if (v.size() < 4 || v.size() % 2 != 0)
        return rd.fail(ewhere, "a spline needs an even number of at least four values");
    }
    const std::size_t want = type == sketch::GeomType::Point   ? 2
                           : type == sketch::GeomType::Text    ? 2
                           : type == sketch::GeomType::Line    ? 4
                           : type == sketch::GeomType::Circle  ? 3
                           : type == sketch::GeomType::Ellipse ? 5
                           : 9;   // Arc: centre, radius, two angles, two endpoints
    if (type != sketch::GeomType::BSpline && v.size() != want)
      return rd.fail(ewhere, "expected " + std::to_string(want) + " values, found " + std::to_string(v.size()));

    // Deleting geometry leaves gaps in the ids, by design: an id is never
    // reused. The file says which id this entity has and the sketch is told,
    // rather than the loader insisting on 1..n and refusing every sketch
    // anything was ever trimmed or deleted in.
    s.setNextEntityId(static_cast<sketch::EntityId>(id));
    sketch::EntityId got = 0;
    switch (type) {
      case sketch::GeomType::Point:  got = s.addPoint(v[0], v[1]); break;
      case sketch::GeomType::Text: {
        std::string text, font = "DejaVu Sans";
        double height = 10, angle = 0;
        bool bold = false, italic = false;
        if (!rd.str(e, "text", ewhere, text)) return false;
        if (e.member("font") && !rd.str(e, "font", ewhere, font)) return false;
        if (e.member("height") && !rd.real(e, "height", ewhere, height)) return false;
        if (e.member("angle") && !rd.real(e, "angle", ewhere, angle)) return false;
        if (e.member("bold") && !rd.boolean(e, "bold", ewhere, bold)) return false;
        if (e.member("italic") && !rd.boolean(e, "italic", ewhere, italic)) return false;
        got = s.addText(v[0], v[1], text, font, height, angle, bold, italic);
        long long align = 0, path = 0;
        if (e.member("align") && !rd.integer(e, "align", ewhere, 0, 2, align)) return false;
        if (e.member("path") && !rd.integer(e, "path", ewhere, 0, 1e9, path)) return false;
        bool flip = false;
        if (e.member("flip") && !rd.boolean(e, "flip", ewhere, flip)) return false;
        s.setTextLayout(got, int(align), sketch::EntityId(path), flip);
        if (e.member("box")) {
          // The four lines of its frame, which may come later in the file.
          const Json* ba = rd.need(e, "box", Json::T::Arr, ewhere);
          if (!ba) return false;
          std::vector<sketch::EntityId> frame;
          for (const Json& x : ba->arr) {
            if (x.t != Json::T::Num || !(x.num >= 1) || x.num > 1e9)
              return rd.fail(ewhere, "\"box\" holds something that is not the id of a line");
            frame.push_back(sketch::EntityId(x.num));
          }
          if (frame.size() != 4) return rd.fail(ewhere, "\"box\" needs the four lines of the frame");
          long long valign = 1;
          if (e.member("valign") && !rd.integer(e, "valign", ewhere, 0, 2, valign)) return false;
          s.setTextBox(got, frame, int(valign));
        }
        break;
      }
      case sketch::GeomType::Line:   got = s.addLine(v[0], v[1], v[2], v[3]); break;
      case sketch::GeomType::Circle: got = s.addCircle(v[0], v[1], v[2]); break;
      // The endpoint slots that follow are re-derived here exactly as
      // addArc derives them, which is what the arc rules constrain them to.
      case sketch::GeomType::Arc:    got = s.addArc(v[0], v[1], v[2], v[3], v[4]); break;
      case sketch::GeomType::Ellipse:
        if (v.size() < 5) return rd.fail(ewhere, "an ellipse needs five parameters");
        got = s.addEllipse(v[0], v[1], v[2], v[3], v[4]);
        break;
      case sketch::GeomType::BSpline: {
        std::vector<std::pair<double,double>> poles;
        for (std::size_t i = 0; i + 1 < v.size(); i += 2)
          poles.emplace_back(v[i], v[i + 1]);
        got = s.addSpline(poles);
        break;
      }
    }
    if (got != static_cast<sketch::EntityId>(id))
      return rd.fail(ewhere, "entity ids are out of order or repeated");

    const sketch::Entity* stored = s.entity(got);
    if (!stored) return rd.fail(ewhere, "entity did not survive construction");
    asWritten(*stored).name = name;
    asWritten(*stored).construction = construction;
    bool centerline = false;
    if (e.member("centerline") && !rd.boolean(e, "centerline", ewhere, centerline)) return false;
    asWritten(*stored).centerline = centerline;
    if (e.member("projected")) {
      std::string src;
      if (!rd.str(e, "projected", ewhere, src)) return false;
      s.setProjected(got, src);
    }
    if (type == sketch::GeomType::BSpline) {
      double deg = 0;
      bool closed = false;
      if (e.member("degree") && !rd.real(e, "degree", ewhere, deg)) return false;
      if (e.member("closed") && !rd.boolean(e, "closed", ewhere, closed)) return false;
      bool fit = false;
      if (e.member("fit") && !rd.boolean(e, "fit", ewhere, fit)) return false;
      if (fit) {
        asWritten(*stored).fit = true;
        asWritten(*stored).fitTangents.assign(stored->params.size() / 2, {0.0, 0.0});
        std::vector<double> tv;
        if (e.member("tangents")) {
          const Json* ta = rd.need(e, "tangents", Json::T::Arr, ewhere);
          if (!ta) return false;
          for (const Json& x : ta->arr) {
            if (x.t != Json::T::Num) return rd.fail(ewhere, "\"tangents\" holds something that is not a number");
            tv.push_back(x.num);
          }
        }
        for (std::size_t i = 0; i + 1 < tv.size() && i / 2 < stored->params.size() / 2; i += 2)
          s.setFitTangent(got, int(i / 2), tv[i], tv[i + 1]);
      } else {
        s.setSplineForm(got, int(deg), closed);
      }
    }
  }

  // --- constraints ------------------------------------------------------
  std::uint64_t counter = 1;   // the id the next constrain() will hand out
  int dimCalls = 0;            // dimension names issued, == the sketch's own counter
  long long maxDimName = 0;

  for (const Json& c : cons->arr) {
    if (c.t != Json::T::Obj) return rd.fail(where, "constraint is not an object");
    long long id = 0;
    if (!rd.integer(c, "id", where, 1, 1e18, id)) return false;
    const std::string cwhere = where + " constraint " + std::to_string(id);
    if (static_cast<std::uint64_t>(id) < counter)
      return rd.fail(cwhere, "constraint ids are out of order or repeated");
    if (static_cast<std::uint64_t>(id) - counter > kMaxIdGap)
      return rd.fail(cwhere, "constraint id gap is implausibly large");

    sketch::ConstraintType type{};
    if (!rd.enumeration(c, "type", kConstraintTypeName, cwhere, type)) return false;
    std::string name, expression;
    if (!rd.str(c, "name", cwhere, name)) return false;
    if (!rd.str(c, "expression", cwhere, expression)) return false;
    double value = 0;
    if (!rd.real(c, "value", cwhere, value)) return false;
    bool driving = true;
    if (!rd.boolean(c, "driving", cwhere, driving)) return false;
    sketch::Alignment alignment{};
    if (!rd.enumeration(c, "alignment", kAlignmentName, cwhere, alignment)) return false;
    long long halfSpace = 0;
    if (!rd.integer(c, "halfSpace", cwhere, -1, 1, halfSpace)) return false;

    const Json* ops = rd.need(c, "operands", Json::T::Arr, cwhere);
    if (!ops) return false;
    const Json* parts = rd.need(c, "parts", Json::T::Arr, cwhere);
    if (!parts) return false;

    // Ranges are checked BEFORE the cast, not after: converting an
    // out-of-range double to an integer type is undefined, so a file could
    // otherwise decide what happens next.
    std::vector<sketch::EntityId> operands;
    for (const Json& x : ops->arr) {
      if (x.t != Json::T::Num || x.num != std::floor(x.num) || x.num < 1 || x.num > 4294967295.0)
        return rd.fail(cwhere, "\"operands\" holds something that is not an entity id");
      const auto eid = static_cast<sketch::EntityId>(x.num);
      if (!s.entity(eid)) return rd.fail(cwhere, "refers to entity " + std::to_string(eid) + ", which the file does not define");
      operands.push_back(eid);
    }
    std::vector<int> operandPart;
    for (const Json& x : parts->arr) {
      if (x.t != Json::T::Num || x.num != std::floor(x.num) || std::fabs(x.num) > 1e9)
        return rd.fail(cwhere, "\"parts\" holds something that is not a whole number");
      operandPart.push_back(static_cast<int>(x.num));
    }
    if (!operandPart.empty() && operandPart.size() != operands.size())
      return rd.fail(cwhere, "\"parts\" and \"operands\" have different lengths");

    // Walk the sketch's id counter forward over the gaps a removeConstraint
    // left behind, so every restored constraint lands on the id it had. A
    // reused id would let a stored expression bind to the wrong dimension.
    s.setNextConstraintId(static_cast<sketch::ConstraintId>(id));
    counter = static_cast<std::uint64_t>(id);

    const auto got = s.constrain(type, operands, operandPart, value, driving);
    ++counter;
    if (got != static_cast<sketch::ConstraintId>(id))
      return rd.fail(cwhere, "constraint did not take the id the file gives it");

    const sketch::Constraint* stored = s.constraint(got);
    if (!stored) return rd.fail(cwhere, "constraint did not survive construction");
    // The branch the user drew comes from the FILE, not from re-reading the
    // geometry. Those agree until the moment someone flips one, and that
    // moment is exactly what these two fields exist to survive.
    asWritten(*stored).name       = name;
    asWritten(*stored).alignment  = alignment;
    asWritten(*stored).halfSpace  = static_cast<int>(halfSpace);
    asWritten(*stored).expression = expression;
    // An offset keeps its branch pair by pair, in the parts.
    if (type == sketch::ConstraintType::Offset && operandPart.size() == operands.size())
      asWritten(*stored).operandPart = operandPart;
    if (const Json* lab = c.member("label")) {
      if (lab->t != Json::T::Arr || lab->arr.size() != 2 ||
          lab->arr[0].t != Json::T::Num || lab->arr[1].t != Json::T::Num)
        return rd.fail(cwhere, "\"label\" must be two numbers");
      asWritten(*stored).labelU = lab->arr[0].num;
      asWritten(*stored).labelV = lab->arr[1].num;
      asWritten(*stored).hasLabel = true;
    }

    if (stored->isDimension()) {
      ++dimCalls;
      if (name.size() > 1 && name[0] == 'd' &&
          name.find_first_not_of("0123456789", 1) == std::string::npos)
        maxDimName = std::max(maxDimName, std::strtoll(name.c_str() + 1, nullptr, 10));
    }
  }

  // Dimension names come off the same counter. If the file's highest d-name
  // is ahead of it -- a removed dimension leaves d1, d3 -- push it past, or
  // the next dimension the user adds is called d3 as well. Bounded like the
  // id walk above, and best-effort: a file claiming a six-figure dimension
  // name gets a duplicate name rather than a refusal, because a name is not
  // load-bearing for the geometry the way an id is.
  if (maxDimName > dimCalls && maxDimName < static_cast<long long>(kMaxIdGap) * 1000)
    s.setDimensionCounter(static_cast<int>(maxDimName));
  return true;
}

double paramValue(const std::vector<Parameter>& ps, const std::string& n, double dflt = 0) {
  for (const auto& p : ps) if (p.name == n) return p.value;
  return dflt;
}

// Three parameters are integers wearing a double's clothing: a feature id, an
// op code, a profile index. They all reach an integer conversion downstream,
// and converting an out-of-range double is undefined, so the file is checked
// here rather than trusted there.
bool checkIntegralParams(Reader& rd, const std::string& where,
                         const std::vector<Parameter>& ps) {
  static const struct { const char* name; double lo, hi; } kInts[] = {
    // op 3 is Intersect; profile -1 means "every closed profile in the sketch".
    {"tool", 0, 4294967295.0}, {"op", 0, 3}, {"profile", -1, 1e6},
  };
  for (const auto& p : ps)
    for (const auto& k : kInts)
      if (p.name == k.name &&
          (p.value != std::floor(p.value) || p.value < k.lo || p.value > k.hi))
        return rd.fail(where, std::string("parameter \"") + k.name +
                              "\" is not a whole number in range");
  return true;
}

}  // namespace

// ================================================================== save

namespace {
bool writeDocument(Writer& w, const Document& d);
}

std::string documentText(const Document& d, std::string* error) {
  Writer w;
  if (!writeDocument(w, d)) { if (error) *error = w.error; return {}; }
  return w.out.str();
}

IoResult saveDocument(const Document& d, const std::string& path) {
  IoResult r;
  r.version = kFileVersion;

  Writer w;
  if (!writeDocument(w, d)) { r.error = w.error; return r; }

  // Write beside the target and rename over it. A save that fails halfway
  // must not be able to replace a good file with a truncated one -- which is
  // precisely the failure the truncation tests exercise on the read side.
  std::error_code ec;
  const std::filesystem::path target(path);
  std::filesystem::path tmp = target;
  tmp += ".part";
  {
    std::ofstream f(tmp, std::ios::binary | std::ios::trunc);
    if (!f) { r.error = "cannot open " + tmp.string() + " for writing"; return r; }
    const std::string text = w.out.str();
    f.write(text.data(), static_cast<std::streamsize>(text.size()));
    f.flush();
    if (!f) {
      f.close();
      std::filesystem::remove(tmp, ec);
      r.error = "failed while writing " + tmp.string();
      return r;
    }
  }
  std::filesystem::rename(tmp, target, ec);
  if (ec) {
    std::filesystem::remove(tmp, ec);
    r.error = "cannot replace " + path + ": " + ec.message();
    return r;
  }

  r.ok = true;
  return r;
}

namespace {
bool writeDocument(Writer& w, const Document& d) {
  w.out << "{\n"
        << "  \"format\": \"facecad\",\n"
        << "  \"version\": " << kFileVersion << ",\n"
        << "  \"marker\": " << d.marker() << ",\n"
        << "  \"nextId\": " << d.nextId() << ",\n";
  if (!d.props().empty()) {
    w.out << "  \"props\": ";
    writeProps(w, d.props(), "  ");
    w.out << ",\n";
  }
  if (!d.userParameters().empty()) {
    w.out << "  \"parameters\": [";
    const auto& ups = d.userParameters();
    for (std::size_t i = 0; i < ups.size(); ++i) {
      w.out << (i ? ",\n    " : "\n    ")
            << "{\"name\": " << quote(ups[i].name) << ", \"value\": ";
      w.num(ups[i].value);
      w.out << ", \"expression\": " << quote(ups[i].expression) << "}";
    }
    w.out << "\n  ],\n";
  }
  w.out << "  \"features\": [";
  const auto& fs = d.features();
  for (std::size_t i = 0; i < fs.size(); ++i) {
    w.out << (i ? ",\n" : "\n");
    writeFeature(w, fs[i]);
  }
  w.out << (fs.empty() ? "" : "\n  ") << "]\n}\n";
  return w.ok;
}
}  // namespace

// ================================================================== load

namespace {
IoResult loadUnguarded(const std::string& path, Document& into);
}

// Nothing the kernel throws while reading or rebuilding a file gets past
// here: a damaged file is a file that could not be opened, with the reason.
IoResult loadDocument(const std::string& path, Document& into) {
  try {
    return loadUnguarded(path, into);
  } catch (const Standard_Failure& e) {
    IoResult r;
    const char* m = e.GetMessageString();
    r.error = path + ": " + (m && *m ? m : "the file holds geometry the kernel cannot make");
    return r;
  } catch (const std::exception& e) {
    IoResult r;
    r.error = path + ": " + e.what();
    return r;
  }
}

namespace {
IoResult loadUnguarded(const std::string& path, Document& into) {
  IoResult r;

  std::string text;
  {
    std::ifstream f(path, std::ios::binary);
    if (!f) { r.error = "cannot open " + path; return r; }
    text.assign(std::istreambuf_iterator<char>(f), std::istreambuf_iterator<char>());
    if (f.bad()) { r.error = "failed while reading " + path; return r; }
  }

  Json root;
  {
    JsonParser p(text);
    if (!p.run(root)) { r.error = path + ": " + p.error(); return r; }
  }
  if (root.t != Json::T::Obj) { r.error = path + ": the document is not a JSON object"; return r; }

  Reader rd;
  std::string format;
  if (!rd.str(root, "format", "document", format)) { r.error = path + ": " + rd.error; return r; }
  if (format != "facecad") {
    r.error = path + ": not a facecad document (\"format\" says \"" + format + "\")";
    return r;
  }

  // Version before structure: a newer file may look well-formed and still
  // mean something else. Refusing is the only honest answer -- a silent
  // partial read would drop on the next save whatever this build cannot see.
  long long ver = 0;
  if (!rd.integer(root, "version", "document", -1e9, 1e9, ver)) { r.error = path + ": " + rd.error; return r; }
  r.version = static_cast<int>(ver);
  if (ver < 1) { r.error = path + ": invalid format version " + std::to_string(ver); return r; }
  if (ver > kFileVersion) {
    r.error = path + ": format version " + std::to_string(ver) +
              " was written by a newer facecad; this build reads up to version " +
              std::to_string(kFileVersion) + ". Refusing to guess at its contents.";
    return r;
  }

  long long marker = 0, nextId = 1;
  if (!rd.integer(root, "marker", "document", 0, 1e9, marker)) { r.error = path + ": " + rd.error; return r; }
  if (!rd.integer(root, "nextId", "document", 1, 4294967295.0, nextId)) { r.error = path + ": " + rd.error; return r; }
  const Json* feats = rd.need(root, "features", Json::T::Arr, "document");
  if (!feats) { r.error = path + ": " + rd.error; return r; }

  // Everything is built into a document of our own. `into` is assigned only
  // once the whole file has parsed AND the model has rebuilt, so a failure
  // anywhere leaves the caller's document untouched -- the same guarantee
  // transact() makes, for the same reason.
  Document tmp;

  for (const Json& jf : feats->arr) {
    if (jf.t != Json::T::Obj) { r.error = path + ": a feature is not an object"; return r; }
    long long id = 0;
    if (!rd.integer(jf, "id", "a feature", 1, 4294967295.0, id)) { r.error = path + ": " + rd.error; return r; }
    const std::string where = "feature " + std::to_string(id);

    FeatureKind kind{};
    if (!rd.enumeration(jf, "kind", kFeatureKindName, where, kind)) { r.error = path + ": " + rd.error; return r; }
    std::string name;
    if (!rd.str(jf, "name", where, name)) { r.error = path + ": " + rd.error; return r; }
    bool suppressed = false;
    if (!rd.boolean(jf, "suppressed", where, suppressed)) { r.error = path + ": " + rd.error; return r; }

    // A three-number array, for the axis and plane vectors.
    auto triple = [&](const char* key, double& a, double& b, double& c) -> bool {
      if (!jf.member(key)) return true;                 // older file: keep the default
      const Json* arr = rd.need(jf, key, Json::T::Arr, where);
      if (!arr || arr->arr.size() != 3) { rd.error = std::string(where) + ": " + key +
            " must be three numbers"; return false; }
      double v[3];
      for (int i = 0; i < 3; ++i) {
        if (arr->arr[i].t != Json::T::Num) { rd.error = std::string(where) + ": " +
              key + " must be three numbers"; return false; }
        v[i] = arr->arr[i].num;
      }
      a = v[0]; b = v[1]; c = v[2];
      return true;
    };

    long long profileOf = 0;
    if (jf.member("profileOf") &&
        !rd.integer(jf, "profileOf", where, 0, 4294967295.0, profileOf)) { r.error = path + ": " + rd.error; return r; }

    // params
    const Json* jps = rd.need(jf, "params", Json::T::Arr, where);
    if (!jps) { r.error = path + ": " + rd.error; return r; }
    std::vector<Parameter> params;
    for (const Json& jp : jps->arr) {
      if (jp.t != Json::T::Obj) { r.error = path + ": " + where + ": a parameter is not an object"; return r; }
      Parameter p;
      if (!rd.str(jp, "name", where, p.name) ||
          !rd.real(jp, "value", where, p.value) ||
          !rd.str(jp, "expression", where, p.expression)) { r.error = path + ": " + rd.error; return r; }
      if (jp.member("angle") && !rd.boolean(jp, "angle", where, p.isAngle)) { r.error = path + ": " + rd.error; return r; }
      if (jp.member("plain") && !rd.boolean(jp, "plain", where, p.plain)) { r.error = path + ": " + rd.error; return r; }
      params.push_back(std::move(p));
    }
    if (!checkIntegralParams(rd, where, params)) { r.error = path + ": " + rd.error; return r; }

    // refs
    const Json* jrs = rd.need(jf, "refs", Json::T::Arr, where);
    if (!jrs) { r.error = path + ": " + rd.error; return r; }
    std::vector<ElementKey> refs;
    for (const Json& jr : jrs->arr) {
      ElementKey k;
      if (!readElementKey(rd, jr, where, k)) { r.error = path + ": " + rd.error; return r; }
      refs.push_back(k);
    }

    // Construct through the ordinary authoring path, which is what assigns
    // the id. Every ElementKey in the file names a feature by that id, so a
    // loader that renumbered would invalidate every reference it just read.
    FeatureId got = 0;
    double ax[3] = {0,0,0}, ad[3] = {0,0,1};
    double po[3] = {0,0,0}, pn[3] = {0,0,1}, px[3] = {1,0,0};
    if (!triple("axisOrigin",  ax[0], ax[1], ax[2]) ||
        !triple("axisDir",     ad[0], ad[1], ad[2]) ||
        !triple("planeOrigin", po[0], po[1], po[2]) ||
        !triple("planeNormal", pn[0], pn[1], pn[2]) ||
        !triple("planeXDir",   px[0], px[1], px[2])) {
      r.error = path + ": " + rd.error; return r;
    }
    // A direction has a length; three zeros would be thrown back by the
    // kernel from deep inside whatever used them.
    for (const auto& [key, v] : {std::pair<const char*, const double*>{"axisDir", ad}, {"planeNormal", pn}, {"planeXDir", px}})
      if (std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]) < 1e-9) {
        r.error = path + ": " + where + ": \"" + key + "\" is not a direction (it has no length)";
        return r;
      }
    bool hasPlaneFaceFlag = false;
    if (jf.member("hasPlaneFace") &&
        !rd.boolean(jf, "hasPlaneFace", where, hasPlaneFaceFlag)) {
      r.error = path + ": " + rd.error; return r;
    }
    std::vector<FeatureId> profileIds;
    if (jf.member("profiles")) {
      const Json* arr = rd.need(jf, "profiles", Json::T::Arr, where);
      if (!arr) { r.error = path + ": " + rd.error; return r; }
      for (const auto& it : arr->arr) {
        if (it.t != Json::T::Num) {
          r.error = path + ": " + where + ": profiles must be feature ids"; return r; }
        profileIds.push_back(static_cast<FeatureId>(it.num));
      }
    }

    // The id comes from the file. Features get deleted and reordered, and a
    // preview burns ids without keeping them, so a real document's ids are
    // never the neat run 1..n that replaying add*() would produce.
    tmp.setNextIdForLoad(static_cast<FeatureId>(id));
    switch (kind) {
      case FeatureKind::Box:
        got = tmp.addBox(paramValue(params, "dx"), paramValue(params, "dy"), paramValue(params, "dz"));
        break;
      case FeatureKind::Cylinder:
        got = tmp.addCylinder(paramValue(params, "x"), paramValue(params, "y"), paramValue(params, "z"),
                              paramValue(params, "r"), paramValue(params, "h"));
        break;
      case FeatureKind::Cut:
        got = tmp.addCut(static_cast<FeatureId>(paramValue(params, "tool")));
        break;
      case FeatureKind::Fuse:
        got = tmp.addFuse(static_cast<FeatureId>(paramValue(params, "tool")));
        break;
      case FeatureKind::Fillet:
        got = tmp.addFillet(paramValue(params, "r"));
        break;
      case FeatureKind::OffsetFace:
        if (refs.empty()) { r.error = path + ": " + where + ": a face operation with no face reference"; return r; }
        got = tmp.addOffsetFace(refs.front(), paramValue(params, "d"));
        break;
      case FeatureKind::Sketch:
        got = tmp.addSketch();
        break;
      case FeatureKind::Pad:
        got = tmp.addPad(static_cast<FeatureId>(profileOf), paramValue(params, "h"),
                         static_cast<int>(paramValue(params, "op", 1)));
        break;
      case FeatureKind::FilletEdges:
        if (refs.empty()) { r.error = path + ": " + where + ": a fillet with no edge reference"; return r; }
        got = tmp.addFilletByKeys(refs, paramValue(params, "r"),
                                  paramValue(params, "chain", 1) != 0);
        break;
      case FeatureKind::Chamfer:
        if (refs.empty()) { r.error = path + ": " + where + ": a chamfer with no edge reference"; return r; }
        got = tmp.addChamfer(refs, paramValue(params, "d"),
                             paramValue(params, "chain", 1) != 0);
        break;
      case FeatureKind::Revolve:
        got = tmp.addRevolve(static_cast<FeatureId>(profileOf),
                             gp_Pnt(ax[0], ax[1], ax[2]),
                             gp_Dir(ad[0], ad[1], ad[2]),
                             paramValue(params, "angle"),
                             static_cast<int>(paramValue(params, "op", 1)));
        break;
      case FeatureKind::Loft:
        got = tmp.addLoft(profileIds);
        break;
      case FeatureKind::Mirror:
        if (hasPlaneFaceFlag && !refs.empty()) got = tmp.addMirrorOnFace(refs.front());
        else got = tmp.addMirror(gp_Pnt(ax[0], ax[1], ax[2]), gp_Dir(ad[0], ad[1], ad[2]));
        break;
      case FeatureKind::LinearPattern:
        got = tmp.addLinearPattern(gp_Dir(ad[0], ad[1], ad[2]),
                                   paramValue(params, "step"),
                                   static_cast<int>(paramValue(params, "count", 1)));
        break;
      case FeatureKind::CircularPattern:
        got = tmp.addCircularPattern(gp_Pnt(ax[0], ax[1], ax[2]),
                                     gp_Dir(ad[0], ad[1], ad[2]),
                                     static_cast<int>(paramValue(params, "count", 1)),
                                     paramValue(params, "span", 6.283185307179586));
        break;
      case FeatureKind::Shell:
        if (refs.empty()) { r.error = path + ": " + where + ": a shell with no face reference"; return r; }
        got = tmp.addShell(refs, paramValue(params, "t"));
        break;
      case FeatureKind::Move:
        got = tmp.addMove(paramValue(params, "dx"), paramValue(params, "dy"),
                          paramValue(params, "dz"),
                          paramValue(params, "copy") != 0.0);
        break;
      // Primitives are rebuilt WITHOUT their boolean: the file records the
      // boolean as its own feature, so re-running it here would apply it twice.
      case FeatureKind::Sphere:
        got = tmp.addSphere(gp_Pnt(paramValue(params, "x"), paramValue(params, "y"),
                                   paramValue(params, "z")),
                            paramValue(params, "r"), 0);
        break;
      case FeatureKind::Torus:
        got = tmp.addTorus(gp_Pnt(paramValue(params, "x"), paramValue(params, "y"),
                                  paramValue(params, "z")),
                           paramValue(params, "R"), paramValue(params, "r"), 0);
        break;
      case FeatureKind::Cone:
        got = tmp.addCone(gp_Pnt(paramValue(params, "x"), paramValue(params, "y"),
                                 paramValue(params, "z")),
                          paramValue(params, "r1"), paramValue(params, "r2"),
                          paramValue(params, "h"), 0);
        break;
      case FeatureKind::Wedge:
        got = tmp.addWedge(paramValue(params, "dx"), paramValue(params, "dy"),
                           paramValue(params, "dz"), paramValue(params, "tx"), 0);
        break;
      case FeatureKind::Draft:
        if (refs.empty()) { r.error = path + ": " + where + ": a draft with no face reference"; return r; }
        got = tmp.addDraft(refs, paramValue(params, "angle"),
                           gp_Dir(ad[0], ad[1], ad[2]));
        break;
      case FeatureKind::Scale:
        got = tmp.addScale(paramValue(params, "sx", 1), paramValue(params, "sy", 1),
                           paramValue(params, "sz", 1));
        break;
      case FeatureKind::SplitBody:
        got = tmp.addSplitBody(gp_Pnt(ax[0], ax[1], ax[2]),
                               gp_Dir(ad[0], ad[1], ad[2]),
                               paramValue(params, "both") != 0.0);
        break;
      case FeatureKind::Thicken:
        got = tmp.addThicken(paramValue(params, "t"));
        break;
      case FeatureKind::Intersect:
        got = tmp.addIntersect(FeatureId(paramValue(params, "tool")));
        break;
      case FeatureKind::Sweep:
        if (profileIds.size() < 2) { r.error = path + ": " + where + ": a sweep without a profile and a path"; return r; }
        got = tmp.addSweep(profileIds[0], profileIds[1],
                           paramValue(params, "frenet") != 0.0,
                           static_cast<int>(paramValue(params, "op", 1)));
        break;
      case FeatureKind::Coil:
        got = tmp.addCoil(gp_Pnt(ax[0], ax[1], ax[2]), gp_Dir(ad[0], ad[1], ad[2]),
                          paramValue(params, "r"), paramValue(params, "pitch"),
                          paramValue(params, "turns"), paramValue(params, "wire"), 0);
        break;
      case FeatureKind::Pipe:
        if (profileIds.empty()) { r.error = path + ": " + where + ": a pipe without a path"; return r; }
        got = tmp.addPipe(profileIds[0], paramValue(params, "outer"),
                          paramValue(params, "inner"),
                          static_cast<int>(paramValue(params, "op", 1)));
        break;
      case FeatureKind::ConstructionPlane:
        // Anchored to a face when there is one, free-standing otherwise. The
        // two are different features on disk only by whether refs is empty.
        if (hasPlaneFaceFlag && !refs.empty())
          got = tmp.addOffsetPlane(refs.front(), paramValue(params, "d"));
        else
          got = tmp.addOffsetPlaneAt(gp_Pnt(po[0], po[1], po[2]),
                                     gp_Dir(pn[0], pn[1], pn[2]),
                                     paramValue(params, "d"));
        break;
      case FeatureKind::ConstructionAxis:
        got = tmp.addConstructionAxis(gp_Pnt(ax[0], ax[1], ax[2]),
                                      gp_Dir(ad[0], ad[1], ad[2]));
        break;
      case FeatureKind::ConstructionPoint:
        got = tmp.addConstructionPoint(gp_Pnt(ax[0], ax[1], ax[2]));
        break;
      case FeatureKind::Hole:
        if (refs.empty()) { r.error = path + ": " + where + ": a hole with no face reference"; return r; }
        got = tmp.addHole(refs.front(),
                          Document::HoleType(int(paramValue(params, "type"))),
                          paramValue(params, "dia"), paramValue(params, "depth"),
                          paramValue(params, "headDia"), paramValue(params, "headDepth"),
                          paramValue(params, "sink"),
                          paramValue(params, "u", 0.5), paramValue(params, "v", 0.5),
                          paramValue(params, "tip", 0.0));
        break;
      // Their content is in props, which are read onto the feature below.
      case FeatureKind::Import:
        got = tmp.addImport({}, {});
        break;
      case FeatureKind::Canvas:
        got = tmp.addCanvas({}, 1, 0, 0, 0, 100, 0, 0.5);
        break;
      case FeatureKind::Combine:
        got = tmp.addCombine(0, {}, 0, false);
        break;
      case FeatureKind::RemoveBody:
        got = tmp.addRemoveBodies({});
        break;
      case FeatureKind::DeleteFace:
        got = tmp.addDeleteFaces({});
        break;
      case FeatureKind::SplitFace:
        got = tmp.addSplitFaces({}, ElementKey());
        break;
      case FeatureKind::PointHole:
        got = tmp.addPointHoles(0, {}, 0, 1, 0, 0, 0, 0, 0, false);
        break;
      case FeatureKind::Emboss:
        got = tmp.addEmboss(0, {}, ElementKey(), 1, false);
        break;
      case FeatureKind::Rib:
        got = tmp.addRib(0, {}, 1, 0, false);
        break;
      case FeatureKind::Thread:
        got = tmp.addThread(ElementKey(), 1, 0, true, false, "");
        break;
      case FeatureKind::Pattern:
        got = tmp.addPattern(Document::PatternSpec());
        break;
      case FeatureKind::Surface:
        got = tmp.addSurface(Document::SurfaceSpec());
        break;
      case FeatureKind::SurfaceEdit:
        got = tmp.addSurfaceEdit(0, {}, {});
        break;
      case FeatureKind::Form:
        got = tmp.addForm(std::string(), 3);
        break;
      // A part and a fit are all in their props, params and refs, which are
      // read onto the step below: made bare here. (addPart and addFit check
      // what they are given against the design, which is not all read yet.)
      // (A mesh step likewise: which step, on what, and the mesh a file gave.)
      case FeatureKind::Part:
      case FeatureKind::Fit:
      case FeatureKind::Mesh: {
        Feature bare;
        bare.kind = kind;
        got = tmp.addFeature(bare);
        break;
      }
    }
    if (got != static_cast<FeatureId>(id)) {
      r.error = path + ": " + where + ": the feature did not take the id the file gives it"
                " (rebuilding gave " + std::to_string(got) + ")";
      return r;
    }

    Feature* f = tmp.feature(got);
    if (!f) { r.error = path + ": " + where + ": feature did not survive construction"; return r; }
    f->name       = name;
    f->suppressed = suppressed;
    f->params     = std::move(params);   // wholesale, so order and expressions survive
    f->refs       = std::move(refs);
    f->profileOf  = static_cast<FeatureId>(profileOf);
    // Which frame a thing on a face is placed in is the file's to say: a
    // design from before the frame was taken from the plane alone keeps the
    // one its numbers were written in.
    f->props.erase("frame");
    if (!readProps(rd, jf, "props", where, f->props)) { r.error = path + ": " + rd.error; return r; }
    f->axisOrigin = gp_Pnt(ax[0], ax[1], ax[2]);
    f->axisDir    = gp_Dir(ad[0], ad[1], ad[2]);
    f->profiles   = std::move(profileIds);
    // The sketch plane comes from the FILE, not from re-deriving it: a sketch
    // anchored to a face must come back on that face, and one placed by hand
    // must come back where it was put.
    f->planeOrigin = gp_Pnt(po[0], po[1], po[2]);
    f->planeNormal = gp_Dir(pn[0], pn[1], pn[2]);
    f->planeXDir   = gp_Dir(px[0], px[1], px[2]);
    f->hasPlaneFace = hasPlaneFaceFlag;
    if (hasPlaneFaceFlag && jf.member("planeFace")) {
      const Json* jk = rd.need(jf, "planeFace", Json::T::Obj, where);
      ElementKey pk;
      if (!jk || !readElementKey(rd, *jk, where, pk)) { r.error = path + ": " + rd.error; return r; }
      f->planeFace = pk;
    }

    if (kind == FeatureKind::Sketch) {
      const Json* js = rd.need(jf, "sketch", Json::T::Obj, where);
      if (!js) { r.error = path + ": " + rd.error; return r; }
      if (!f->sketch) { r.error = path + ": " + where + ": sketch feature has no sketch"; return r; }
      if (!readSketch(rd, *js, where, *f->sketch)) { r.error = path + ": " + rd.error; return r; }
    } else if (jf.member("sketch")) {
      r.error = path + ": " + where + ": only a Sketch feature may carry sketch geometry";
      return r;
    }
  }

  {
    // Past every id in use, whatever the file claims, so a stale reference
    // can never bind to a feature made later.
    FeatureId top = static_cast<FeatureId>(nextId);
    for (const auto& f : tmp.features()) top = std::max(top, f.id + 1);
    tmp.setNextIdForLoad(top);
  }
  tmp.setMarker(static_cast<std::size_t>(marker));
  // The document's own settings first: the unit decides what a bare number
  // in a parameter means.
  if (!readProps(rd, root, "props", "document", tmp.props())) { r.error = path + ": " + rd.error; return r; }
  if (const Json* ups = root.member("parameters")) {
    if (ups->t != Json::T::Arr) { r.error = path + ": \"parameters\" must be a list"; return r; }
    // Taken as they stand, all at once. Set one by one they were each worked
    // out against the ones before only, so a parameter that refers to one
    // further down the list -- which the Parameters dialog allows -- made a
    // design that saved and could not be opened. The rebuild below works them
    // out in whatever order they depend on each other.
    std::vector<Parameter> params;
    for (const Json& ju : ups->arr) {
      if (ju.t != Json::T::Obj) { r.error = path + ": a parameter is not an object"; return r; }
      std::string name, expression; double value = 0;
      if (!rd.str(ju, "name", "parameter", name) || !rd.real(ju, "value", "parameter", value) ||
          !rd.str(ju, "expression", "parameter", expression)) { r.error = path + ": " + rd.error; return r; }
      bool good = !name.empty() && (std::isalpha(static_cast<unsigned char>(name[0])) || name[0] == '_');
      for (char ch : name) good = good && (std::isalnum(static_cast<unsigned char>(ch)) || ch == '_');
      if (!good) { r.error = path + ": \"" + name + "\" is not a parameter name"; return r; }
      for (const auto& have : params)
        if (have.name == name) { r.error = path + ": the parameter \"" + name + "\" is there twice"; return r; }
      Parameter q;
      q.name = name;
      q.value = value;
      q.expression = expression;
      params.push_back(q);
    }
    tmp.setUserParametersForLoad(std::move(params));
  }

  // A design saved while rolled back: the whole timeline is built once
  // first, so that each feature past the marker knows what it stands on.
  // Without it, deleting a feature did not take along the fillet on its
  // edges, and was refused because the fillet then had nothing under it.
  // Whether those later features build is not this file's concern.
  if (tmp.marker()) {
    const auto props = tmp.props();
    tmp.setMarker(0);
    tmp.recompute(false);
    tmp.setMarker(static_cast<std::size_t>(marker));
    tmp.props() = props;        // nothing the look ahead named is the file's
  }

  // Rebuild. A document that parses but does not reconstruct is not a
  // document we can hand back, and saying so is better than handing over
  // something that draws nothing.
  const RecomputeReport rep = tmp.recompute();
  if (!rep.ok) {
    r.error = path + ": the document does not rebuild: " + rep.error;
    return r;
  }

  into = std::move(tmp);
  r.ok = true;
  return r;
}
}  // namespace

}  // namespace fc
