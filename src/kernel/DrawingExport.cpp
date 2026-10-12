// A sheet's display list written out as SVG and DXF, and a whole drawing as
// text and back. Nothing here asks the kernel anything: it is all strings.

#include "Drawing.hpp"

#include "Numbers.hpp"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <fstream>
#include <system_error>

namespace fc::draw {
namespace {

const double kTwoPi = 2 * M_PI;

double turned(double a) {            // into [0, 2 pi)
  a = std::fmod(a, kTwoPi);
  return a < 0 ? a + kTwoPi : a;
}

// A coordinate as a file wants it: no more than six decimals, no tail of
// noughts, a point whatever the locale.
std::string num(double v) {
  if (!std::isfinite(v)) return "0";
  char buf[64];
  const auto r = std::to_chars(buf, buf + sizeof buf, v, std::chars_format::fixed, 6);
  if (r.ec != std::errc()) return numberText(v);
  std::string t(buf, r.ptr);
  while (t.back() == '0') t.pop_back();
  if (t.back() == '.') t.pop_back();
  if (t == "-0") t = "0";
  return t;
}

const char* styleName(Style s) {
  switch (s) {
    case Style::Visible:   return "visible";
    case Style::Hidden:    return "hidden";
    case Style::Centre:    return "centre";
    case Style::Dimension: return "dimension";
    case Style::Hatch:     return "hatch";
    case Style::Border:    return "border";
    case Style::Text:      return "text";
  }
  return "visible";
}

const char* layerName(Style s) {
  switch (s) {
    case Style::Visible:   return "VISIBLE";
    case Style::Hidden:    return "HIDDEN";
    case Style::Centre:    return "CENTER";
    case Style::Dimension: return "DIMENSION";
    case Style::Hatch:     return "HATCH";
    case Style::Border:    return "BORDER";
    case Style::Text:      return "TEXT";
  }
  return "VISIBLE";
}

const char* ownerName(Owner::Kind k) {
  switch (k) {
    case Owner::Kind::Sheet:     return "sheet";
    case Owner::Kind::View:      return "view";
    case Owner::Kind::Dimension: return "dimension";
    case Owner::Kind::Note:      return "note";
    case Owner::Kind::Table:     return "table";
  }
  return "sheet";
}

std::string xml(const std::string& s) {
  std::string out;
  for (char c : s) {
    switch (c) {
      case '&': out += "&amp;"; break;
      case '<': out += "&lt;"; break;
      case '>': out += "&gt;"; break;
      case '"': out += "&quot;"; break;
      default:  out += c; break;
    }
  }
  return out;
}

std::string pointList(const std::vector<Pt>& pts, double height) {
  std::string out;
  for (const Pt& p : pts) {
    if (!out.empty()) out += ' ';
    out += num(p.x) + "," + num(height - p.y);
  }
  return out;
}

// An ellipse as the corners of a many-sided figure, for a format that has
// no ellipse.
std::vector<Pt> ellipseCorners(const Prim& p, int n) {
  std::vector<Pt> pts;
  const double ct = std::cos(p.angle), st = std::sin(p.angle);
  for (int i = 0; i < n; ++i) {
    const double t = kTwoPi * i / n;
    const double x = p.r * std::cos(t), y = p.r2 * std::sin(t);
    pts.push_back({p.x1 + x * ct - y * st, p.y1 + x * st + y * ct});
  }
  return pts;
}

// DXF of this age knows its own codes for the signs a drawing uses and
// nothing of how they are otherwise written.
std::string dxfText(const std::string& s) {
  std::string out;
  for (std::size_t i = 0; i < s.size(); ++i) {
    const unsigned char c = static_cast<unsigned char>(s[i]);
    const unsigned char d = i + 1 < s.size() ? static_cast<unsigned char>(s[i + 1]) : 0;
    if (c == 0xC3 && d == 0x98) { out += "%%c"; ++i; }           // diameter
    else if (c == 0xC2 && d == 0xB1) { out += "%%p"; ++i; }      // plus or minus
    else if (c == 0xC2 && d == 0xB0) { out += "%%d"; ++i; }      // degrees
    else if (c == '\n' || c == '\r') out += ' ';
    else out += s[i];
  }
  return out;
}

}  // namespace

// ------------------------------------------------------------------------ SVG

std::string toSVG(const DisplayList& list) {
  const double W = list.width, H = list.height;
  std::string o;
  o += "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n";
  o += "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"" + num(W) + "mm\" height=\"" + num(H) +
       "mm\" viewBox=\"0 0 " + num(W) + " " + num(H) + "\">\n";

  // One group for each thing on the sheet, in the order they were drawn.
  std::vector<Owner> owners;
  for (const Prim& p : list.prims)
    if (std::find(owners.begin(), owners.end(), p.owner) == owners.end()) owners.push_back(p.owner);

  for (const Owner& owner : owners) {
    o += std::string("<g id=\"") + ownerName(owner.kind);
    if (owner.kind != Owner::Kind::Sheet) o += "-" + std::to_string(owner.id);
    o += "\">\n";
    for (const Prim& p : list.prims) {
      if (!(p.owner == owner)) continue;
      // The sheet's Y runs up and a file's runs down: every Y is taken from
      // the sheet's height, and what turned one way turns the other.
      // (Round ends on an unbroken line, so that corners close; square ones
      // on a broken line, where a round end would make every dash longer by
      // the width of the pen and every gap shorter.)
      std::string pen = std::string(" class=\"") + styleName(p.style) + "\" fill=\"none\" stroke=\"#000\" stroke-width=\"" +
                        num(p.pen) + "\" stroke-linecap=\"" + (p.dash.empty() ? "round" : "butt") + "\"";
      if (!p.dash.empty()) {
        pen += " stroke-dasharray=\"";
        for (std::size_t i = 0; i < p.dash.size(); ++i) pen += (i ? " " : "") + num(p.dash[i]);
        pen += "\"";
      }
      switch (p.kind) {
        case Prim::Kind::Line:
          o += "<line" + pen + " x1=\"" + num(p.x1) + "\" y1=\"" + num(H - p.y1) + "\" x2=\"" + num(p.x2) + "\" y2=\"" +
               num(H - p.y2) + "\"/>\n";
          break;
        case Prim::Kind::Circle:
          o += "<circle" + pen + " cx=\"" + num(p.x1) + "\" cy=\"" + num(H - p.y1) + "\" r=\"" + num(p.r) + "\"/>\n";
          break;
        case Prim::Kind::Arc: {
          const double sweep = turned(p.a1 - p.a0);
          if (sweep < 1e-12) {
            o += "<circle" + pen + " cx=\"" + num(p.x1) + "\" cy=\"" + num(H - p.y1) + "\" r=\"" + num(p.r) + "\"/>\n";
            break;
          }
          const double sx = p.x1 + p.r * std::cos(p.a0), sy = p.y1 + p.r * std::sin(p.a0);
          const double ex = p.x1 + p.r * std::cos(p.a1), ey = p.y1 + p.r * std::sin(p.a1);
          o += "<path" + pen + " d=\"M " + num(sx) + " " + num(H - sy) + " A " + num(p.r) + " " + num(p.r) + " 0 " +
               (sweep > M_PI ? "1" : "0") + " 0 " + num(ex) + " " + num(H - ey) + "\"/>\n";
          break;
        }
        case Prim::Kind::Ellipse:
          o += "<ellipse" + pen + " cx=\"" + num(p.x1) + "\" cy=\"" + num(H - p.y1) + "\" rx=\"" + num(p.r) + "\" ry=\"" +
               num(p.r2) + "\" transform=\"rotate(" + num(-p.angle * 180 / M_PI) + " " + num(p.x1) + " " + num(H - p.y1) +
               ")\"/>\n";
          break;
        case Prim::Kind::Polyline:
          o += "<polyline" + pen + " points=\"" + pointList(p.points, H) + "\"/>\n";
          break;
        case Prim::Kind::Polygon:
          o += std::string("<polygon class=\"") + styleName(p.style) + "\" fill=\"#000\" stroke=\"none\" points=\"" +
               pointList(p.points, H) + "\"/>\n";
          break;
        case Prim::Kind::Text: {
          const char* anchor = p.anchor == Anchor::Left ? "start" : (p.anchor == Anchor::Centre ? "middle" : "end");
          // The height kept is a capital's; a font's size is that and its
          // descenders.
          o += std::string("<text class=\"text\" x=\"") + num(p.x1) + "\" y=\"" + num(H - p.y1) + "\" font-family=\"sans-serif\" font-size=\"" +
               num(p.height / 0.72) + "\" text-anchor=\"" + anchor + "\" fill=\"#000\"";
          if (std::fabs(p.angle) > 1e-12)
            o += " transform=\"rotate(" + num(-p.angle * 180 / M_PI) + " " + num(p.x1) + " " + num(H - p.y1) + ")\"";
          o += ">" + xml(p.text) + "</text>\n";
          break;
        }
      }
    }
    o += "</g>\n";
  }
  o += "</svg>\n";
  return o;
}

// ------------------------------------------------------------------------ DXF

std::string toDXF(const DisplayList& list) {
  std::string o;
  auto g = [&](int code, const std::string& value) {
    o += std::to_string(code);
    o += '\n';
    o += value;
    o += '\n';
  };
  auto gn = [&](int code, double value) { g(code, num(value)); };

  g(0, "SECTION"); g(2, "HEADER");
  g(9, "$ACADVER"); g(1, "AC1009");
  g(9, "$INSUNITS"); g(70, "4");
  g(9, "$EXTMIN"); gn(10, 0); gn(20, 0);
  g(9, "$EXTMAX"); gn(10, list.width); gn(20, list.height);
  g(0, "ENDSEC");

  // The dashes of the two broken line kinds, as the display list has them.
  std::vector<double> hidden{3, 1.5}, centre{8, 1.5, 1.5, 1.5};
  for (const Prim& p : list.prims) {
    if (p.dash.empty()) continue;
    if (p.style == Style::Hidden) hidden = p.dash;
    if (p.style == Style::Centre) centre = p.dash;
  }
  auto linetype = [&](const char* name, const char* says, const std::vector<double>& dash) {
    double whole = 0;
    for (double v : dash) whole += std::fabs(v);
    g(0, "LTYPE"); g(2, name); g(70, "0"); g(3, says); g(72, "65"); g(73, std::to_string(dash.size())); gn(40, whole);
    // Drawn lengths are written as they are, gaps as less than nothing.
    for (std::size_t i = 0; i < dash.size(); ++i) gn(49, i % 2 ? -std::fabs(dash[i]) : std::fabs(dash[i]));
  };
  g(0, "SECTION"); g(2, "TABLES");
  g(0, "TABLE"); g(2, "LTYPE"); g(70, "3");
  linetype("CONTINUOUS", "Solid line", {});
  linetype("HIDDEN", "Hidden", hidden);
  linetype("CENTER", "Centre", centre);
  g(0, "ENDTAB");
  g(0, "TABLE"); g(2, "LAYER"); g(70, "7");
  for (Style s : {Style::Visible, Style::Hidden, Style::Centre, Style::Dimension, Style::Hatch, Style::Border, Style::Text}) {
    g(0, "LAYER"); g(2, layerName(s)); g(70, "0"); g(62, "7");
    g(6, s == Style::Hidden ? "HIDDEN" : (s == Style::Centre ? "CENTER" : "CONTINUOUS"));
  }
  g(0, "ENDTAB");
  g(0, "ENDSEC");

  g(0, "SECTION"); g(2, "ENTITIES");
  auto polyline = [&](const char* layer, const std::vector<Pt>& pts, bool closed) {
    if (pts.size() < 2) return;
    g(0, "POLYLINE"); g(8, layer); g(66, "1"); g(70, closed ? "1" : "0"); gn(10, 0); gn(20, 0); gn(30, 0);
    for (const Pt& q : pts) { g(0, "VERTEX"); g(8, layer); gn(10, q.x); gn(20, q.y); gn(30, 0); }
    g(0, "SEQEND"); g(8, layer);
  };
  for (const Prim& p : list.prims) {
    const char* layer = layerName(p.style);
    switch (p.kind) {
      case Prim::Kind::Line:
        g(0, "LINE"); g(8, layer); gn(10, p.x1); gn(20, p.y1); gn(30, 0); gn(11, p.x2); gn(21, p.y2); gn(31, 0);
        break;
      case Prim::Kind::Circle:
        g(0, "CIRCLE"); g(8, layer); gn(10, p.x1); gn(20, p.y1); gn(30, 0); gn(40, p.r);
        break;
      case Prim::Kind::Arc:
        if (turned(p.a1 - p.a0) < 1e-12) {
          g(0, "CIRCLE"); g(8, layer); gn(10, p.x1); gn(20, p.y1); gn(30, 0); gn(40, p.r);
        } else {
          g(0, "ARC"); g(8, layer); gn(10, p.x1); gn(20, p.y1); gn(30, 0); gn(40, p.r);
          gn(50, turned(p.a0) * 180 / M_PI); gn(51, turned(p.a1) * 180 / M_PI);
        }
        break;
      case Prim::Kind::Ellipse:
        polyline(layer, ellipseCorners(p, 96), true);
        break;
      case Prim::Kind::Polyline:
        polyline(layer, p.points, false);
        break;
      case Prim::Kind::Polygon:
        // Filled, where the format can fill: its SOLID has three corners or
        // four, the fourth given before the third (it is two triangles side
        // by side), or the third given twice.
        if (p.points.size() == 3 || p.points.size() == 4) {
          const Pt& third = p.points.size() == 4 ? p.points[3] : p.points[2];
          g(0, "SOLID"); g(8, layer);
          gn(10, p.points[0].x); gn(20, p.points[0].y); gn(30, 0);
          gn(11, p.points[1].x); gn(21, p.points[1].y); gn(31, 0);
          gn(12, third.x); gn(22, third.y); gn(32, 0);
          gn(13, p.points[2].x); gn(23, p.points[2].y); gn(33, 0);
        } else {
          polyline(layer, p.points, true);
        }
        break;
      case Prim::Kind::Text:
        g(0, "TEXT"); g(8, layer); gn(10, p.x1); gn(20, p.y1); gn(30, 0); gn(40, p.height); g(1, dxfText(p.text));
        gn(50, p.angle * 180 / M_PI);
        if (p.anchor != Anchor::Left) {
          // Centred or ending on its point: the point is given a second time
          // as what the text is set against.
          g(72, p.anchor == Anchor::Centre ? "1" : "2"); gn(11, p.x1); gn(21, p.y1); gn(31, 0);
        }
        break;
    }
  }
  g(0, "ENDSEC");
  g(0, "EOF");
  return o;
}

namespace {

bool writeText(const std::string& path, const std::string& text, std::string* error) {
  std::ofstream out(path, std::ios::binary);
  if (out) out.write(text.data(), std::streamsize(text.size()));
  if (!out) {
    if (error) *error = "Could not write " + path;
    return false;
  }
  return true;
}

std::string csvCell(const std::string& s) {
  if (s.find_first_of(",\"\r\n") == std::string::npos) return s;
  std::string out = "\"";
  for (char c : s) {
    if (c == '"') out += '"';             // a quote inside quotes is written twice
    out += c;
  }
  return out + "\"";
}

}  // namespace

std::string tableToCSV(const Table& table) {
  std::string out;
  auto row = [&](const std::vector<std::string>& cells, std::size_t wide) {
    for (std::size_t i = 0; i < wide; ++i) {
      if (i) out += ',';
      if (i < cells.size()) out += csvCell(cells[i]);
    }
    out += '\n';
  };
  // Every line as many cells wide as the table is, as it is drawn.
  const std::vector<std::string> head = tableHeading(table.kind);
  std::size_t wide = head.size();
  if (head.empty())
    for (const auto& r : table.rows) wide = std::max(wide, r.size());
  if (!head.empty()) row(head, wide);
  for (const auto& r : table.rows) row(r, wide);
  return out;
}

bool writeSVG(const std::string& path, const DisplayList& list, std::string* error) {
  return writeText(path, toSVG(list), error);
}

bool writeDXF(const std::string& path, const DisplayList& list, std::string* error) {
  return writeText(path, toDXF(list), error);
}

// ----------------------------------------------------------- a drawing as text
//
// One thing to a line: a word saying what it is, then its values in a fixed
// order. Numbers are written so that they read back as exactly the same
// number; words a person typed are in quotes with \" \\ and \n for what
// would otherwise end them. A sheet's views, dimensions, notes and tables
// follow its line. A line that starts with a word this does not know is
// passed over, so that a drawing saved by a later version still opens.

namespace {

std::string quoted(const std::string& s) {
  std::string out = "\"";
  for (char c : s) {
    switch (c) {
      case '"':  out += "\\\""; break;
      case '\\': out += "\\\\"; break;
      case '\n': out += "\\n"; break;
      case '\r': out += "\\r"; break;
      case '\t': out += "\\t"; break;
      default:   out += c; break;
    }
  }
  return out + "\"";
}

struct Writer {
  std::string out;
  bool fresh = true;
  void word(const std::string& w) {
    if (!fresh) out += ' ';
    out += w;
    fresh = false;
  }
  void n(double v) { word(numberText(v)); }
  void i(long long v) { word(std::to_string(v)); }
  void b(bool v) { word(v ? "1" : "0"); }
  void s(const std::string& v) { word(quoted(v)); }
  void key(const ElementKey& k) { word(quoted(encodeKeys({k}))); }
  void end() {
    out += '\n';
    fresh = true;
  }
};

// One line of the text as its words, read off from the front.
struct Reader {
  std::vector<std::string> words;
  std::size_t at = 0;
  bool bad = false;

  std::string s() {
    if (at >= words.size()) { bad = true; return std::string(); }
    return words[at++];
  }
  double n() {
    const std::string w = s();
    double v = 0;
    if (bad) return 0;
    // (Not "inf" or "nan" either, which read as numbers: a sheet that wide
    // would be laid out for ever.)
    if (w.empty() || readNumber(w, 0, v) != w.size() || !std::isfinite(v)) { bad = true; return 0; }
    return v;
  }
  // Is there more on the line? What a later version added to the end of a
  // line is not there in a drawing saved by an earlier one.
  bool more() const { return at < words.size(); }
  long long i() {
    const double v = n();
    if (bad || !(std::fabs(v) < 1e15)) { bad = true; return 0; }
    return std::llround(v);
  }
  bool b() { return i() != 0; }
  // A choice among `count`, kept as its number.
  template <class E> E pick(int count) {
    const long long v = i();
    if (v < 0 || v >= count) { bad = true; return E(0); }
    return E(v);
  }
  ElementKey key() {
    const std::vector<ElementKey> keys = decodeKeys(s());
    if (keys.size() != 1) { bad = true; return ElementKey(); }
    return keys.front();
  }
};

// The text as lines of words. False for a quote that is never closed.
bool wordsOf(const std::string& text, std::vector<Reader>& lines) {
  Reader line;
  std::size_t i = 0;
  auto endLine = [&] {
    if (!line.words.empty()) lines.push_back(line);
    line = Reader();
  };
  while (i < text.size()) {
    const char c = text[i];
    if (c == '\n') { endLine(); ++i; continue; }
    if (c == ' ' || c == '\t' || c == '\r') { ++i; continue; }
    std::string word;
    if (c == '"') {
      ++i;
      bool closed = false;
      while (i < text.size()) {
        const char q = text[i++];
        if (q == '"') { closed = true; break; }
        if (q != '\\') { word += q; continue; }
        if (i >= text.size()) return false;
        const char esc = text[i++];
        word += esc == 'n' ? '\n' : esc == 'r' ? '\r' : esc == 't' ? '\t' : esc;
      }
      if (!closed) return false;
    } else {
      while (i < text.size() && text[i] != ' ' && text[i] != '\t' && text[i] != '\r' && text[i] != '\n') word += text[i++];
    }
    line.words.push_back(std::move(word));
  }
  endLine();
  return true;
}

}  // namespace

std::string drawingToText(const Drawing& d) {
  Writer w;
  w.word("drawing"); w.i(1); w.i(d.nextId); w.end();
  const Look& k = d.look;
  w.word("look"); w.n(k.textHeight); w.n(k.arrow); w.n(k.extGap); w.n(k.extPast); w.n(k.thick); w.n(k.thin);
  w.s(k.unit); w.i(k.polygonalAbove); w.n(k.dashScale); w.end();
  for (const Sheet& s : d.sheets) {
    w.word("sheet"); w.s(s.size); w.n(s.width); w.n(s.height); w.b(s.landscape); w.n(s.margin); w.b(s.zones);
    w.b(s.firstAngle); w.n(s.scale); w.b(s.border); w.s(s.name); w.end();
    const TitleBlock& t = s.title;
    w.word("title"); w.b(t.shown); w.s(t.title); w.s(t.part); w.s(t.drawnBy); w.s(t.date); w.s(t.material); w.s(t.mass);
    w.s(t.units); w.s(t.scale); w.end();
    for (const View& v : s.views) {
      w.word("view"); w.i(v.id); w.i(int(v.kind)); w.i(v.parent); w.s(v.label); w.i(int(v.facing));
      w.n(v.dx); w.n(v.dy); w.n(v.dz); w.n(v.ux); w.n(v.uy); w.n(v.uz); w.i(int(v.side));
      w.n(v.ax); w.n(v.ay); w.n(v.bx); w.n(v.by); w.b(v.flip); w.n(v.hatchSpacing);
      w.n(v.cx); w.n(v.cy); w.n(v.cr); w.key(v.edge); w.s(v.letter);
      w.n(v.scale); w.n(v.x); w.n(v.y); w.b(v.hidden); w.b(v.smooth); w.b(v.centres); w.i(int(v.method));
      w.n(v.hatchAngle); w.end();
    }
    for (const Dimension& q : s.dims) {
      w.word("dim"); w.i(q.id); w.i(q.view); w.i(int(q.kind)); w.i(int(q.dir)); w.n(q.offset); w.n(q.along);
      w.b(q.supplement); w.i(q.decimals); w.b(q.showUnit); w.s(q.prefix); w.s(q.suffix); w.i(int(q.tolerance));
      w.n(q.plus); w.n(q.minus); w.i(static_cast<long long>(q.refs.size()));
      for (const Ref& r : q.refs) { w.key(r.key); w.i(int(r.part)); }
      w.b(q.reference); w.end();
    }
    for (const Note& q : s.notes) {
      w.word("note"); w.i(q.id); w.i(int(q.kind)); w.s(q.text); w.n(q.x); w.n(q.y); w.n(q.height); w.n(q.angle);
      w.b(q.tied); w.i(q.view); w.key(q.at.key); w.i(int(q.at.part)); w.n(q.px); w.n(q.py); w.end();
    }
    for (const Table& q : s.tables) {
      w.word("table"); w.i(q.id); w.i(int(q.kind)); w.n(q.x); w.n(q.y); w.n(q.height);
      w.i(static_cast<long long>(q.rows.size()));
      for (const auto& row : q.rows) {
        w.i(static_cast<long long>(row.size()));
        for (const std::string& cell : row) w.s(cell);
      }
      w.end();
    }
  }
  w.word("end"); w.end();
  return w.out;
}

bool drawingFromText(const std::string& text, Drawing& out, std::string* error) {
  auto fail = [&](const char* why) {
    if (error) *error = why;
    return false;
  };
  std::vector<Reader> lines;
  if (!wordsOf(text, lines) || lines.empty()) return fail("Not a drawing");
  Reader& head = lines.front();
  if (head.s() != "drawing" || head.i() != 1) return fail("Not a drawing");
  Drawing d;
  d.nextId = int(head.i());
  if (head.bad || d.nextId < 1) return fail("Not a drawing");
  bool ended = false;
  for (std::size_t at = 1; at < lines.size() && !ended; ++at) {
    Reader& r = lines[at];
    const std::string what = r.s();
    Sheet* sheet = d.sheets.empty() ? nullptr : &d.sheets.back();
    if (what == "end") {
      ended = true;
    } else if (what == "look") {
      Look& k = d.look;
      k.textHeight = r.n(); k.arrow = r.n(); k.extGap = r.n(); k.extPast = r.n(); k.thick = r.n(); k.thin = r.n();
      k.unit = r.s(); k.polygonalAbove = int(r.i());
      if (r.more()) k.dashScale = r.n();
    } else if (what == "sheet") {
      Sheet s;
      s.size = r.s(); s.width = r.n(); s.height = r.n(); s.landscape = r.b(); s.margin = r.n(); s.zones = r.b();
      s.firstAngle = r.b(); s.scale = r.n();
      if (r.more()) s.border = r.b();
      if (r.more()) s.name = r.s();
      // No paper is smaller or bigger than addSheet() would make it.
      if (!(s.width >= 10 && s.width <= 5000 && s.height >= 10 && s.height <= 5000)) r.bad = true;
      d.sheets.push_back(std::move(s));
    } else if (what == "title") {
      if (!sheet) return fail("Drawing text is damaged");
      TitleBlock& t = sheet->title;
      t.shown = r.b(); t.title = r.s(); t.part = r.s(); t.drawnBy = r.s(); t.date = r.s(); t.material = r.s();
      t.mass = r.s(); t.units = r.s(); t.scale = r.s();
    } else if (what == "view") {
      if (!sheet) return fail("Drawing text is damaged");
      View v;
      v.id = int(r.i()); v.kind = r.pick<ViewKind>(5); v.parent = int(r.i()); v.label = r.s(); v.facing = r.pick<Facing>(11);
      v.dx = r.n(); v.dy = r.n(); v.dz = r.n(); v.ux = r.n(); v.uy = r.n(); v.uz = r.n(); v.side = r.pick<Side>(4);
      v.ax = r.n(); v.ay = r.n(); v.bx = r.n(); v.by = r.n(); v.flip = r.b(); v.hatchSpacing = r.n();
      v.cx = r.n(); v.cy = r.n(); v.cr = r.n(); v.edge = r.key(); v.letter = r.s();
      v.scale = r.n(); v.x = r.n(); v.y = r.n(); v.hidden = r.b(); v.smooth = r.b(); v.centres = r.b();
      v.method = r.pick<Method>(3);
      if (r.more()) v.hatchAngle = r.n();
      sheet->views.push_back(std::move(v));
    } else if (what == "dim") {
      if (!sheet) return fail("Drawing text is damaged");
      Dimension q;
      q.id = int(r.i()); q.view = int(r.i()); q.kind = r.pick<DimKind>(7); q.dir = r.pick<DimDir>(3); q.offset = r.n();
      q.along = r.n(); q.supplement = r.b(); q.decimals = int(r.i()); q.showUnit = r.b(); q.prefix = r.s(); q.suffix = r.s();
      q.tolerance = r.pick<Tolerance>(3); q.plus = r.n(); q.minus = r.n();
      const long long count = r.i();
      for (long long c = 0; c < count && !r.bad; ++c) {
        Ref ref;
        ref.key = r.key();
        ref.part = r.pick<RefPart>(5);
        q.refs.push_back(ref);
      }
      if (r.more()) q.reference = r.b();
      sheet->dims.push_back(std::move(q));
    } else if (what == "note") {
      if (!sheet) return fail("Drawing text is damaged");
      Note q;
      q.id = int(r.i()); q.kind = r.pick<NoteKind>(6); q.text = r.s(); q.x = r.n(); q.y = r.n(); q.height = r.n();
      q.angle = r.n(); q.tied = r.b(); q.view = int(r.i()); q.at.key = r.key(); q.at.part = r.pick<RefPart>(5);
      q.px = r.n(); q.py = r.n();
      sheet->notes.push_back(std::move(q));
    } else if (what == "table") {
      if (!sheet) return fail("Drawing text is damaged");
      Table q;
      q.id = int(r.i()); q.kind = r.pick<TableKind>(3); q.x = r.n(); q.y = r.n(); q.height = r.n();
      const long long rows = r.i();
      for (long long a = 0; a < rows && !r.bad; ++a) {
        std::vector<std::string> row;
        const long long cells = r.i();
        for (long long c = 0; c < cells && !r.bad; ++c) row.push_back(r.s());
        q.rows.push_back(std::move(row));
      }
      sheet->tables.push_back(std::move(q));
    }
    if (r.bad) return fail("Drawing text is damaged");
  }
  if (!ended) return fail("Drawing text is cut short");
  // The next id handed out must be one nothing has: a text put together by
  // hand, or damaged in its first line only, could say otherwise.
  for (const Sheet& s : d.sheets) {
    for (const View& v : s.views) d.nextId = std::max(d.nextId, v.id + 1);
    for (const Dimension& q : s.dims) d.nextId = std::max(d.nextId, q.id + 1);
    for (const Note& q : s.notes) d.nextId = std::max(d.nextId, q.id + 1);
    for (const Table& q : s.tables) d.nextId = std::max(d.nextId, q.id + 1);
  }
  out = std::move(d);
  return true;
}

}  // namespace fc::draw
