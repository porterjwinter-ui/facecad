// How the manufacturing side is written to text and read back. Not part of
// its interface: Cam.hpp is. This is shared by the files that implement it.
//
// A file is a tree of named blocks, each holding `key value` lines and more
// blocks:
//
//   tool {
//     kind flat mill
//     diameter 10
//     preset {
//       name Aluminium
//     }
//   }
//
// A value runs to the end of its line, so it may hold anything but a line
// break, which is written \n (and a backslash \\). Numbers go through
// Numbers.hpp: the shortest text that reads back exactly, with '.' whatever
// the user's locale -- which is what lets "saved and loaded" mean "the same".
#pragma once

#include "Cam.hpp"
#include "Numbers.hpp"

#include <string>
#include <utility>
#include <vector>

namespace fc::cam::text {

struct Block {
  std::string tag;
  std::vector<std::pair<std::string, std::string>> fields;
  std::vector<Block> blocks;

  void set(const std::string& key, const std::string& v) { fields.emplace_back(key, v); }
  void set(const std::string& key, const char* v) { fields.emplace_back(key, std::string(v)); }
  void set(const std::string& key, double v) { fields.emplace_back(key, numberText(v)); }
  void set(const std::string& key, int v) { fields.emplace_back(key, std::to_string(v)); }
  void set(const std::string& key, bool v) { fields.emplace_back(key, std::string(v ? "1" : "0")); }
  void set(const std::string& key, const std::vector<double>& v) {
    std::string s;
    for (std::size_t i = 0; i < v.size(); ++i) { if (i) s += ' '; s += numberText(v[i]); }
    fields.emplace_back(key, s);
  }
  // Written only when it is not what a reader would assume anyway: keeps
  // files short, and a field added later reads as its default from old files.
  void setIf(const std::string& key, const std::string& v) { if (!v.empty()) set(key, v); }
  void setIf(const std::string& key, double v, double unless = 0) { if (v != unless) set(key, v); }
  void setIf(const std::string& key, int v, int unless = 0) { if (v != unless) set(key, v); }
  void setIf(const std::string& key, bool v, bool unless = false) { if (v != unless) set(key, v); }

  const std::string* find(const std::string& key) const {
    for (const auto& f : fields) if (f.first == key) return &f.second;
    return nullptr;
  }
  bool has(const std::string& key) const { return find(key) != nullptr; }
  std::string str(const std::string& key, const std::string& otherwise = std::string()) const {
    const std::string* v = find(key);
    return v ? *v : otherwise;
  }
  double num(const std::string& key, double otherwise = 0) const {
    const std::string* v = find(key);
    return v ? numberOr(*v, otherwise) : otherwise;
  }
  int whole(const std::string& key, int otherwise = 0) const {
    const std::string* v = find(key);
    return v ? int(numberOr(*v, otherwise)) : otherwise;
  }
  bool flag(const std::string& key, bool otherwise = false) const {
    const std::string* v = find(key);
    return v ? *v == "1" : otherwise;
  }
  std::vector<double> nums(const std::string& key) const {
    std::vector<double> out;
    const std::string* v = find(key);
    if (!v) return out;
    for (std::size_t i = 0; i < v->size();) {
      if ((*v)[i] == ' ') { ++i; continue; }
      double d = 0;
      const std::size_t used = readNumber(*v, i, d);
      if (!used) break;
      out.push_back(d);
      i += used;
    }
    return out;
  }

  Block& add(const std::string& t) { blocks.emplace_back(); blocks.back().tag = t; return blocks.back(); }
  const Block* child(const std::string& t) const {
    for (const auto& b : blocks) if (b.tag == t) return &b;
    return nullptr;
  }
};

inline std::string escaped(const std::string& s) {
  std::string o;
  for (char ch : s) {
    if (ch == '\\') o += "\\\\";
    // A value ending in " {" would read back as the start of a block.
    else if (ch == '{') o += "\\{";
    else if (ch == '\n') o += "\\n";
    else if (ch == '\r') o += "\\r";
    else o += ch;
  }
  return o;
}
inline std::string unescaped(const std::string& s) {
  std::string o;
  for (std::size_t i = 0; i < s.size(); ++i) {
    if (s[i] == '\\' && i + 1 < s.size()) {
      ++i;
      o += s[i] == 'n' ? '\n' : s[i] == 'r' ? '\r' : s[i];
    } else o += s[i];
  }
  return o;
}

inline void writeInto(const Block& b, int depth, std::string& out) {
  const std::string pad(std::size_t(depth) * 2, ' ');
  out += pad + b.tag + " {\n";
  for (const auto& f : b.fields) out += pad + "  " + f.first + (f.second.empty() ? "" : " " + escaped(f.second)) + "\n";
  for (const auto& c : b.blocks) writeInto(c, depth + 1, out);
  out += pad + "}\n";
}
inline std::string write(const Block& b) {
  std::string out;
  writeInto(b, 0, out);
  return out;
}

// The one block a text holds. False, with the line it went wrong at, for
// text that is not a block.
inline bool read(const std::string& textIn, Block& out, std::string* why = nullptr) {
  std::vector<Block*> open;
  Block root;
  bool begun = false, ended = false;
  int line = 0;
  auto fail = [&](const char* what) {
    if (why) *why = std::string(what) + " at line " + std::to_string(line);
    return false;
  };
  for (std::size_t at = 0; at < textIn.size();) {
    std::size_t end = textIn.find('\n', at);
    if (end == std::string::npos) end = textIn.size();
    std::string l = textIn.substr(at, end - at);
    at = end + 1;
    ++line;
    std::size_t b = 0;
    while (b < l.size() && (l[b] == ' ' || l[b] == '\t')) ++b;
    std::size_t e = l.size();
    while (e > b && (l[e - 1] == '\r')) --e;
    l = l.substr(b, e - b);
    if (l.empty()) continue;
    if (ended) return fail("Text after the end");
    if (l == "}") {
      if (open.empty()) return fail("Unmatched }");
      open.pop_back();
      if (open.empty()) ended = true;
      continue;
    }
    if (l.size() >= 2 && l.compare(l.size() - 2, 2, " {") == 0) {
      const std::string tag = l.substr(0, l.size() - 2);
      if (!begun) { root.tag = tag; open.push_back(&root); begun = true; }
      else if (open.empty()) return fail("Text after the end");
      else {
        // Taking the address of the new block is safe: nothing is added to
        // its parent again until it has been closed.
        Block& made = open.back()->add(tag);
        open.push_back(&made);
      }
      continue;
    }
    if (open.empty()) return fail("A value outside any block");
    const std::size_t sp = l.find(' ');
    if (sp == std::string::npos) open.back()->fields.emplace_back(l, std::string());
    else open.back()->fields.emplace_back(l.substr(0, sp), unescaped(l.substr(sp + 1)));
  }
  if (!begun) { if (why) *why = "Nothing to read"; return false; }
  if (!ended) { if (why) *why = "The text stops before its end"; return false; }
  out = std::move(root);
  return true;
}

// Element names as one field, and back (Identity.hpp's own encoding).
inline void setKeys(Block& b, const std::string& key, const std::vector<ElementKey>& keys) {
  if (!keys.empty()) b.set(key, encodeKeys(keys));
}
inline std::vector<ElementKey> keysOf(const Block& b, const std::string& key) {
  const std::string* v = b.find(key);
  return v ? decodeKeys(*v) : std::vector<ElementKey>();
}

}  // namespace fc::cam::text

// The pieces each file writes and reads for the others.
namespace fc::cam {
void putTool(text::Block& b, const Tool& t);
bool getTool(const text::Block& b, Tool& t, std::string* why);
void putLibrary(text::Block& b, const ToolLibrary& lib);
bool getLibrary(const text::Block& b, ToolLibrary& lib, std::string* why);
void putToolpath(text::Block& b, const Toolpath& p);
bool getToolpath(const text::Block& b, Toolpath& p, std::string* why);
// A setup without what is under it, and an operation without what generating
// left: what each is DEFINED by, which is also what its stamp is taken from.
void putSetupDefinition(text::Block& b, const Setup& s);
void putOperationSettings(text::Block& b, const Operation& op);
// A move measured and walked along, given where the move before it ended.
double moveLength(const gp_Pnt& from, const Move& m);
gp_Pnt moveAt(const gp_Pnt& from, const Move& m, double t);
// A picked name as the one shape it stands for now. Refuses a name whose
// shape is gone, and one that several shapes answer to: which of them was
// meant is for whoever picked it to say.
bool shapeOf(const Model& m, const ElementKey& k, TopoDS_Shape& out, std::string* why);
// The box a shape given in model coordinates fits in, in another frame's
// coordinates. False for a shape with nothing in it.
bool boxIn(const TopoDS_Shape& s, const gp_Trsf& toFrame, gp_Pnt& lo, gp_Pnt& hi);
// A reason set once: the first thing that went wrong is the one worth saying.
inline bool refuse(std::string* why, const std::string& reason) {
  if (why && why->empty()) *why = reason;
  return false;
}
}  // namespace fc::cam
