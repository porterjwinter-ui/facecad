// Manufacturing: formulas, parameters declared as data, heights, the tree of
// setups and operations, generating and going out of date, programs, time and
// the setup sheet. Tools are in CamTools.cpp, moves in CamPath.cpp, everything
// read off the model in CamGeometry.cpp, text and machines in CamFiles.cpp.

#include "Cam.hpp"
#include "CamText.hpp"
#include "Sketch.hpp"

#include <Standard_Failure.hxx>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <exception>
#include <iterator>

namespace fc::cam {
namespace {

std::string trimmed(const std::string& s) {
  std::size_t b = 0, e = s.size();
  while (b < e && std::isspace(static_cast<unsigned char>(s[b]))) ++b;
  while (e > b && std::isspace(static_cast<unsigned char>(s[e - 1]))) --e;
  return s.substr(b, e - b);
}
bool wordChar(char c) { return std::isalnum(static_cast<unsigned char>(c)) || c == '_'; }

// ------------------------------------------------------------ expressions
//
// The design's evaluator does the arithmetic and knows about units. What
// manufacturing formulas add -- conditions, words, a few functions, another
// spelling -- is taken off first: a formula is rewritten into one the
// design's evaluator reads, choosing the branch of each condition on the way.
// Rewriting the TEXT, rather than working the pieces out and putting numbers
// back, is what keeps units right: "tool_diameter * (finishing ? 0.5 : 1)"
// reaches the evaluator as "tool_diameter * (0.5)", and it knows that 0.5 is
// a factor and not half an inch.

// For each character: is it outside every bracket and every quoted word?
// False for text whose brackets or quotes do not pair up.
bool topLevel(const std::string& s, std::vector<char>& top) {
  top.assign(s.size(), 0);
  int depth = 0;
  bool quoted = false;
  for (std::size_t i = 0; i < s.size(); ++i) {
    if (quoted) { if (s[i] == '\'') quoted = false; continue; }
    if (s[i] == '\'') { quoted = true; continue; }
    if (s[i] == '(') { ++depth; continue; }
    if (s[i] == ')') { if (--depth < 0) return false; continue; }
    top[i] = depth == 0;
  }
  return depth == 0 && !quoted;
}

std::size_t closeOf(const std::string& s, std::size_t open) {
  int depth = 0;
  bool quoted = false;
  for (std::size_t i = open; i < s.size(); ++i) {
    if (quoted) { if (s[i] == '\'') quoted = false; continue; }
    if (s[i] == '\'') quoted = true;
    else if (s[i] == '(') ++depth;
    else if (s[i] == ')' && --depth == 0) return i;
  }
  return std::string::npos;
}

std::vector<std::string> splitTop(const std::string& s, const std::vector<char>& top, const std::string& at) {
  std::vector<std::string> parts;
  std::size_t from = 0;
  for (std::size_t i = 0; i + at.size() <= s.size(); ++i) {
    if (!top[i] || s.compare(i, at.size(), at) != 0) continue;
    parts.push_back(s.substr(from, i - from));
    from = i + at.size();
    i += at.size() - 1;
  }
  parts.push_back(s.substr(from));
  return parts;
}

struct Formula {
  const Names& names;
  std::string err;
  explicit Formula(const Names& n) : names(n) {}

  bool isWord(const std::string& side) const {
    const std::string t = trimmed(side);
    return (!t.empty() && t[0] == '\'') || names.texts.count(t) > 0;
  }

  // The word a text formula comes to.
  bool word(const std::string& expr, std::string& out, int depth = 0) {
    if (depth > 64) { err = "Too deeply nested"; return false; }
    std::vector<char> top;
    if (!topLevel(expr, top)) { err = "Brackets or quotes do not pair up"; return false; }
    std::size_t q = std::string::npos, colon = std::string::npos;
    if (!condition(expr, top, q, colon)) return false;
    if (q != std::string::npos) {
      bool yes = false;
      if (!truth(expr.substr(0, q), yes, depth + 1)) return false;
      return word(yes ? expr.substr(q + 1, colon - q - 1) : expr.substr(colon + 1), out, depth + 1);
    }
    const std::string t = trimmed(expr);
    if (t.size() >= 2 && t.front() == '\'' && t.back() == '\'') { out = t.substr(1, t.size() - 2); return true; }
    const auto it = names.texts.find(t);
    out = it != names.texts.end() ? it->second : t;
    return true;
  }

  // Where the outermost `test ? a : b` of a text has its ? and its : .
  bool condition(const std::string& s, const std::vector<char>& top, std::size_t& q, std::size_t& colon) {
    q = colon = std::string::npos;
    for (std::size_t i = 0; i < s.size(); ++i)
      if (top[i] && s[i] == '?') { q = i; break; }
    if (q == std::string::npos) return true;
    int inner = 0;
    for (std::size_t i = q + 1; i < s.size(); ++i) {
      if (!top[i]) continue;
      if (s[i] == '?') ++inner;
      else if (s[i] == ':') { if (inner == 0) { colon = i; return true; } --inner; }
    }
    err = "A ? without its :";
    return false;
  }

  bool number(const std::string& expr, double& out, bool wantLength, int depth) {
    const std::string plainText = lower(expr, depth);
    if (!err.empty()) return false;
    std::string why;
    if (!sketch::evalExpression(plainText, names.numbers, out, &why, wantLength, &names.plain)) { err = why; return false; }
    return true;
  }

  bool truth(const std::string& expr, bool& out, int depth = 0) {
    if (depth > 64) { err = "Too deeply nested"; return false; }
    std::vector<char> top;
    if (!topLevel(expr, top)) { err = "Brackets or quotes do not pair up"; return false; }
    std::size_t q = std::string::npos, colon = std::string::npos;
    if (!condition(expr, top, q, colon)) return false;
    if (q == std::string::npos) {
      // "or" binds loosest, then "and", then "not", then a comparison.
      std::vector<std::string> parts = splitTop(expr, top, "||");
      if (parts.size() > 1) {
        out = false;
        for (const std::string& p : parts) { bool v = false; if (!truth(p, v, depth + 1)) return false; out = out || v; }
        return true;
      }
      parts = splitTop(expr, top, "&&");
      if (parts.size() > 1) {
        out = true;
        for (const std::string& p : parts) { bool v = false; if (!truth(p, v, depth + 1)) return false; out = out && v; }
        return true;
      }
      const std::string t = trimmed(expr);
      if (t.empty()) { err = "Something is missing"; return false; }
      if (t[0] == '!' && (t.size() < 2 || t[1] != '=')) {
        bool v = false;
        if (!truth(t.substr(1), v, depth + 1)) return false;
        out = !v;
        return true;
      }
      if (t[0] == '(' && closeOf(t, 0) == t.size() - 1) return truth(t.substr(1, t.size() - 2), out, depth + 1);
      for (std::size_t i = 0; i < expr.size(); ++i) {
        if (!top[i]) continue;
        const char c = expr[i], n = i + 1 < expr.size() ? expr[i + 1] : '\0';
        int len = 0;
        if ((c == '=' || c == '!' || c == '<' || c == '>') && n == '=') len = 2;
        else if (c == '<' || c == '>') len = 1;
        else if (c == '=') { err = "A single = compares nothing: use =="; return false; }
        if (!len) continue;
        const std::string left = expr.substr(0, i), right = expr.substr(i + std::size_t(len));
        if (isWord(left) || isWord(right)) {
          if (c != '=' && c != '!') { err = "Words can only be compared with == and !="; return false; }
          std::string a, b;
          if (!word(left, a, depth + 1) || !word(right, b, depth + 1)) return false;
          out = (a == b) == (c == '=');
          return true;
        }
        double a = 0, b = 0;
        if (!number(left, a, true, depth + 1) || !number(right, b, true, depth + 1)) return false;
        // Two lengths worked out by different routes are "equal" when they
        // agree to what a double can hold of them.
        const bool same = std::fabs(a - b) <= 1e-9 * std::max(1.0, std::max(std::fabs(a), std::fabs(b)));
        if (len == 2) out = c == '=' ? same : c == '!' ? !same : c == '<' ? (a < b || same) : (a > b || same);
        else out = c == '<' ? (a < b && !same) : (a > b && !same);
        return true;
      }
      // Nothing above made sense of it; a stray & | or ! never will.
      for (std::size_t i = 0; i < expr.size(); ++i)
        if (top[i] && (expr[i] == '&' || expr[i] == '|' || expr[i] == '!')) { err = "Not a condition: use && || !"; return false; }
    }
    double v = 0;
    if (!number(expr, v, false, depth + 1)) return false;
    out = std::fabs(v) > 1e-12;
    return true;
  }

  std::string call(const std::string& fn, bool math, const std::vector<std::string>& a) {
    auto need = [&](std::size_t n) {
      if (a.size() == n) return true;
      err = fn + " takes " + std::to_string(n) + (n == 1 ? " value" : " values");
      return false;
    };
    if (fn == "floorto" || fn == "ceilto" || fn == "roundto") {
      if (!need(2)) return "";
      // To a step: the design's own floor, ceil and round work in the
      // design's unit, so dividing by the step first rounds to that step.
      const std::string whole = fn.substr(0, fn.size() - 2);
      return "(" + whole + "((" + a[0] + ")/(" + a[1] + "))*(" + a[1] + "))";
    }
    if (fn == "normalizeAngleDegrees") {
      if (!need(1)) return "";
      return "((" + a[0] + ")-floor((" + a[0] + ")/360)*360)";
    }
    if (math && (fn == "sin" || fn == "cos" || fn == "tan")) {
      if (!need(1)) return "";
      return fn + "((" + a[0] + ")*(180/pi))";
    }
    if (math && (fn == "asin" || fn == "acos" || fn == "atan")) {
      if (!need(1)) return "";
      return "(" + fn + "(" + a[0] + ")*(pi/180))";
    }
    if (math && fn == "atan2") {
      if (!need(2)) return "";
      return "(atan2(" + a[0] + "," + a[1] + ")*(pi/180))";
    }
    std::string out = fn + "(";
    for (std::size_t i = 0; i < a.size(); ++i) out += (i ? "," : "") + a[i];
    return out + ")";
  }

  // The formula as the design's evaluator reads it.
  std::string lower(const std::string& s, int depth = 0) {
    if (depth > 64) { err = "Too deeply nested"; return ""; }
    std::vector<char> top;
    if (!topLevel(s, top)) { err = "Brackets or quotes do not pair up"; return ""; }
    std::size_t q = std::string::npos, colon = std::string::npos;
    if (!condition(s, top, q, colon)) return "";
    if (q != std::string::npos) {
      bool yes = false;
      if (!truth(s.substr(0, q), yes, depth + 1)) return "";
      return lower(yes ? s.substr(q + 1, colon - q - 1) : s.substr(colon + 1), depth + 1);
    }
    // A comparison where a number is wanted counts as 1 or 0.
    for (std::size_t i = 0; i < s.size(); ++i) {
      if (!top[i]) continue;
      const char c = s[i];
      if (c == '<' || c == '>' || c == '!' || c == '&' || c == '|' || c == '=') {
        bool yes = false;
        if (!truth(s, yes, depth + 1)) return "";
        return yes ? "1" : "0";
      }
    }
    std::string out;
    for (std::size_t i = 0; i < s.size();) {
      const char c = s[i];
      if (c == '\'') { err = "A word where a number belongs"; return ""; }
      if (std::isdigit(static_cast<unsigned char>(c)) || c == '.') {
        // The whole number at once, so the e of 1e3 is not read as a name.
        double skipped = 0;
        const std::size_t used = readNumber(s, i, skipped);
        const std::size_t n = used ? used : 1;
        out += s.substr(i, n);
        i += n;
        continue;
      }
      if (std::isalpha(static_cast<unsigned char>(c)) || c == '_') {
        std::size_t e = i;
        while (e < s.size() && wordChar(s[e])) ++e;
        std::string name = s.substr(i, e - i);
        bool math = false;
        if (name == "Math" && e < s.size() && s[e] == '.') {
          math = true;
          std::size_t b = ++e;
          while (e < s.size() && wordChar(s[e])) ++e;
          name = s.substr(b, e - b);
        }
        std::size_t after = e;
        while (after < s.size() && std::isspace(static_cast<unsigned char>(s[after]))) ++after;
        if (after < s.size() && s[after] == '(') {
          const std::size_t close = closeOf(s, after);
          const std::string inside = s.substr(after + 1, close - after - 1);
          std::vector<char> insideTop;
          topLevel(inside, insideTop);
          std::vector<std::string> args;
          if (!trimmed(inside).empty()) {
            std::size_t from = 0;
            for (std::size_t k = 0; k < inside.size(); ++k)
              if (insideTop[k] && (inside[k] == ';' || inside[k] == ',')) { args.push_back(inside.substr(from, k - from)); from = k + 1; }
            args.push_back(inside.substr(from));
          }
          if (name == "isnan") {
            // Not "is this the value NaN" -- nothing here ever is -- but
            // "does this fail to come to a number": an unknown name, a
            // division by nothing.
            if (args.size() != 1) { err = "isnan takes 1 value"; return ""; }
            Formula probe(names);
            double v = 0;
            out += probe.number(args[0], v, false, depth + 1) && std::isfinite(v) ? "0" : "1";
          } else {
            for (std::string& a : args) { a = lower(a, depth + 1); if (!err.empty()) return ""; }
            out += call(name, math, args);
            if (!err.empty()) return "";
          }
          i = close + 1;
          continue;
        }
        if (names.texts.count(name)) { err = "'" + name + "' is a word, not a number"; return ""; }
        if (math && name == "PI") name = "pi";
        else if (math && name == "E") name = "exp(1)";
        out += name;
        i = e;
        continue;
      }
      if (c == '(') {
        const std::size_t close = closeOf(s, i);
        out += "(" + lower(s.substr(i + 1, close - i - 1), depth + 1) + ")";
        if (!err.empty()) return "";
        i = close + 1;
        continue;
      }
      out += c;
      ++i;
    }
    return out;
  }
};

std::uint64_t textHash(const std::string& s) {
  std::uint64_t h = 1469598103934665603ull;            // FNV-1a
  for (unsigned char ch : s) { h ^= ch; h *= 1099511628211ull; }
  return h;
}

}  // namespace

bool evaluate(const std::string& expr, const Names& names, double& out, std::string* why, bool wantLength) {
  Formula f(names);
  double v = 0;
  if (!f.number(expr, v, wantLength, 0)) return refuse(why, f.err.empty() ? "Not a number" : f.err);
  out = v;
  return true;
}
bool evaluateCondition(const std::string& expr, const Names& names, bool& out, std::string* why) {
  Formula f(names);
  bool v = false;
  if (!f.truth(expr, v)) return refuse(why, f.err.empty() ? "Not a condition" : f.err);
  out = v;
  return true;
}
bool evaluateText(const std::string& expr, const Names& names, std::string& out, std::string* why) {
  Formula f(names);
  std::string v;
  if (!f.word(expr, v)) return refuse(why, f.err.empty() ? "Not a word" : f.err);
  out = v;
  return true;
}
std::vector<std::string> namesUsed(const std::string& expr) {
  // Without the quoted words, which are not names, and without the Math.
  // prefix, which would otherwise count as one.
  std::string bare;
  bool quoted = false;
  for (std::size_t i = 0; i < expr.size(); ++i) {
    if (expr[i] == '\'') { quoted = !quoted; bare += ' '; continue; }
    if (quoted) continue;
    if (expr.compare(i, 5, "Math.") == 0 && (i == 0 || !wordChar(expr[i - 1]))) { i += 4; continue; }
    bare += expr[i];
  }
  static const char* const added[] = {"floorto", "ceilto", "roundto", "normalizeAngleDegrees", "isnan", "PI", "E", "true", "false"};
  std::vector<std::string> out;
  for (const std::string& n : sketch::expressionNames(bare)) {
    bool skip = false;
    for (const char* a : added) if (n == a) skip = true;
    if (!skip && std::find(out.begin(), out.end(), n) == out.end()) out.push_back(n);
  }
  return out;
}

// ---------------------------------------------------------------- parameters

const char* paramGroupName(ParamGroup g) {
  switch (g) {
    case ParamGroup::Tool: return "Tool";
    case ParamGroup::Geometry: return "Geometry";
    case ParamGroup::Heights: return "Heights";
    case ParamGroup::Passes: return "Passes";
    case ParamGroup::Linking: return "Linking";
    case ParamGroup::MultiAxis: return "Multi-axis";
  }
  return "";
}
const char* unitOf(ParamType t) {
  switch (t) {
    case ParamType::Length: return "mm";
    case ParamType::Angle: return "deg";
    case ParamType::Feed: return "mm/min";
    case ParamType::Speed: return "rpm";
    case ParamType::Time: return "s";
    default: return "";
  }
}
const ParamDecl* StrategyDecl::find(const std::string& param) const {
  for (const ParamDecl& p : params) if (p.name == param) return &p;
  return nullptr;
}

const char* setupKindName(SetupKind k) {
  switch (k) {
    case SetupKind::Milling: return "milling";
    case SetupKind::Turning: return "turning";
    case SetupKind::Cutting: return "cutting";
    case SetupKind::Additive: return "additive";
    case SetupKind::Inspection: return "inspection";
  }
  return "";
}
const char* operationStateName(OperationState s) {
  switch (s) {
    case OperationState::NotGenerated: return "not generated";
    case OperationState::Valid: return "valid";
    case OperationState::OutOfDate: return "out of date";
    case OperationState::Failed: return "failed";
  }
  return "";
}
const char* manualKindName(ManualKind k) {
  static const char* const names[] = {
    "comment", "stop", "optional stop", "dwell", "tool break check", "measure tool", "start chip transport",
    "stop chip transport", "open door", "close door", "calibrate", "verify", "clean", "action", "print message",
    "display message", "alarm", "alert", "pass through", "force tool change", "call program"};
  const int i = int(k);
  return i >= 0 && i < int(std::size(names)) ? names[i] : "";
}

namespace {

const char* const kHeightNames[] = {"clearance", "retract", "feed", "top", "bottom", "model top", "model bottom",
                                    "stock top", "stock bottom", "selection", "origin", "off"};
const char* const kHeightKeys[] = {"clearance", "retract", "feed", "top", "bottom"};
const char* const kHeightLabels[] = {"Clearance", "Retract", "Feed height", "Top", "Bottom"};

// Builds a list of declarations, one line each.
struct Declare {
  std::vector<ParamDecl> list;
  ParamGroup group = ParamGroup::Passes;
  std::string section;
  ParamDecl& add(const char* name, const char* label, ParamType type, const char* def, const char* when = "",
                 const char* hint = "") {
    ParamDecl p;
    p.name = name; p.label = label; p.group = group; p.section = section; p.type = type;
    p.def = def; p.when = when; p.hint = hint;
    list.push_back(p);
    return list.back();
  }
  ParamDecl& choice(const char* name, const char* label, std::vector<std::string> choices, const char* def,
                    const char* when = "", const char* hint = "") {
    ParamDecl& p = add(name, label, ParamType::Choice, def, when, hint);
    p.choices = std::move(choices);
    return p;
  }
  void lead(const std::string& key, const char* title, const std::string& when) {
    section = title;
    const std::string radius = key + "Radius", sweep = key + "Sweep", linear = key + "Linear",
                      square = key + "Perpendicular", vertical = key + "Vertical";
    add(radius.c_str(), "Radius", ParamType::Length, "tool_diameter * 0.25", when.c_str(), "Of the arc that meets the cut").least = 0;
    add(sweep.c_str(), "Sweep", ParamType::Angle, "90", when.c_str(), "How far round the arc goes").least = 0;
    add(linear.c_str(), "Straight", ParamType::Length, "0 mm", when.c_str(), "A straight run before the arc").least = 0;
    add(square.c_str(), "Square on", ParamType::Flag, "0", when.c_str(), "The straight at right angles to the arc");
    add(vertical.c_str(), "Vertical radius", ParamType::Length, "0 mm", when.c_str(), "A curve down onto the lead").least = 0;
  }
};

}  // namespace

std::vector<ParamDecl> sharedParams(unsigned which) {
  using T = ParamType;
  Declare d;
  if (which & SharedTool) {
    d.group = ParamGroup::Tool;
    d.section = "Tool";
    d.choice("coolant", "Coolant",
             {"off", "flood", "mist", "through tool", "air", "air through tool", "suction", "flood and mist", "flood and through tool"},
             "tool_coolant");
    d.section = "Speeds and feeds";
    d.add("spindleSpeed", "Spindle speed", T::Speed, "tool_spindleSpeed").least = 0;
    d.add("rampSpindleSpeed", "Ramp spindle speed", T::Speed, "tool_rampSpindleSpeed > 0 ? tool_rampSpindleSpeed : spindleSpeed").least = 0;
    d.add("feedCutting", "Cutting feed", T::Feed, "tool_feedCutting").least = 0;
    // A tool that gives no feed of its own for a kind of move runs it at the
    // cutting feed, which is what a machinist would do with it.
    d.add("feedLeadIn", "Lead-in feed", T::Feed, "tool_feedLeadIn > 0 ? tool_feedLeadIn : feedCutting").least = 0;
    d.add("feedLeadOut", "Lead-out feed", T::Feed, "tool_feedLeadOut > 0 ? tool_feedLeadOut : feedCutting").least = 0;
    d.add("feedRamp", "Ramp feed", T::Feed, "tool_feedRamp > 0 ? tool_feedRamp : feedCutting").least = 0;
    d.add("feedPlunge", "Plunge feed", T::Feed, "tool_feedPlunge > 0 ? tool_feedPlunge : feedCutting").least = 0;
    d.add("feedTransition", "Link feed", T::Feed, "tool_feedTransition > 0 ? tool_feedTransition : feedCutting").least = 0;
    d.section = "Shaft and holder";
    d.choice("collision", "On a collision", {"off", "pull away", "trim", "find tool length", "stop"}, "'off'", "",
             "What to do where the shaft or holder would touch the part");
    d.add("shaftClearance", "Shaft clearance", T::Length, "1 mm", "collision != 'off'").least = 0;
    d.add("holderClearance", "Holder clearance", T::Length, "2 mm", "collision != 'off'").least = 0;
  }
  if (which & SharedOrientation) {
    d.group = ParamGroup::Geometry;
    d.section = "Tool direction";
    d.add("toolOrientation", "Own tool direction", T::Flag, "0", "", "Cut from a direction other than the setup's");
    d.choice("orientation", "Direction from", {"setup", "model", "z and x", "z and y", "x and y"}, "'z and x'", "toolOrientation");
    const char* picked = "toolOrientation && orientation != 'setup' && orientation != 'model'";
    d.add("orientFirst", "First axis", T::Picks, "", picked, "A face it is square to, or an edge it runs along");
    d.add("orientFirstFlip", "Flip first axis", T::Flag, "0", picked);
    d.add("orientSecond", "Second axis", T::Picks, "", picked);
    d.add("orientSecondFlip", "Flip second axis", T::Flag, "0", picked);
    d.choice("orientOrigin", "Origin", {"setup", "model", "point", "stock point", "model point"}, "'setup'", "toolOrientation");
    d.add("orientPoint", "Origin point", T::Picks, "", "toolOrientation && orientOrigin == 'point'");
    const char* boxed = "toolOrientation && (orientOrigin == 'stock point' || orientOrigin == 'model point')";
    d.choice("orientBoxX", "Along X", {"min", "mid", "max"}, "'mid'", boxed);
    d.choice("orientBoxY", "Along Y", {"min", "mid", "max"}, "'mid'", boxed);
    d.choice("orientBoxZ", "Along Z", {"min", "mid", "max"}, "'max'", boxed);
  }
  if (which & SharedHeights) {
    d.group = ParamGroup::Heights;
    const char* froms[] = {"'retract'", "'stock top'", "'top'", "'stock top'", "'model bottom'"};
    const char* offsets[] = {"10 mm", "5 mm", "5 mm", "0 mm", "0 mm"};
    for (int i = 0; i < 5; ++i) {
      d.section = kHeightLabels[i];
      const std::string key = kHeightKeys[i], from = key + "From", offset = key + "Offset", pick = key + "Pick";
      std::vector<std::string> choices;
      for (int k = 0; k < 12; ++k) {
        if (k == i) continue;                       // not from itself
        if (k == 11 && i != 2) continue;            // only the feed height can be off
        choices.emplace_back(kHeightNames[k]);
      }
      d.choice(from.c_str(), "From", choices, froms[i]);
      d.add(offset.c_str(), "Offset", T::Length, offsets[i]);
      const std::string when = from + " == 'selection'";
      d.add(pick.c_str(), "Picked", T::Picks, "", when.c_str(), "A corner, edge or face of the model");
    }
  }
  d.group = ParamGroup::Passes;
  d.section = "";
  if (which & SharedTolerance)
    d.add("tolerance", "Tolerance", T::Length, "0.01 mm", "", "How far the path may stray from the true shape").least = 1e-6;
  if (which & SharedDirection)
    d.choice("direction", "Direction", {"climb", "conventional", "both ways"}, "'climb'");
  if (which & SharedSidePasses) {
    d.section = "Sideways passes";
    d.add("stepover", "Stepover", T::Length, "tool_useStepover ? tool_stepover : tool_diameter * 0.4").least = 0;
    d.add("roughingPasses", "Roughing passes", T::Count, "1").least = 0;
    d.add("finishingPasses", "Finishing passes", T::Count, "0").least = 0;
    d.add("finishingStepover", "Finishing stepover", T::Length, "0.5 mm", "finishingPasses > 0").least = 0;
    d.add("finishFeed", "Finishing feed", T::Feed, "feedCutting", "finishingPasses > 0").least = 0;
    d.add("repeatFinishingPass", "Repeat last pass", T::Flag, "0", "finishingPasses > 0", "Once more at the same place, for what the cutter's bending left");
  }
  if (which & SharedDepths) {
    d.section = "Depths";
    d.add("multipleDepths", "Several depths", T::Flag, "0");
    d.add("maximumStepdown", "Depth per pass", T::Length, "tool_useStepdown ? tool_stepdown : tool_diameter", "multipleDepths").least = 0;
    d.add("evenStepdowns", "Even depths", T::Flag, "0", "multipleDepths", "Share the depth out equally");
    d.add("finishingStepdowns", "Finishing depths", T::Count, "0", "multipleDepths").least = 0;
    d.add("finishingStepdown", "Finishing depth", T::Length, "0.2 mm", "multipleDepths && finishingStepdowns > 0").least = 0;
    d.add("wallTaperAngle", "Wall angle", T::Angle, "0", "multipleDepths", "Walls leaning outward by this much");
    d.choice("depthOrder", "Order", {"by depth", "by area"}, "'by area'", "multipleDepths");
  }
  if (which & SharedStockToLeave) {
    d.section = "Stock to leave";
    d.add("stockToLeave", "Leave stock", T::Flag, "0");
    d.add("radialStock", "On walls", T::Length, "0.5 mm", "stockToLeave");
    // The floor amount follows the wall amount until it is typed itself.
    d.add("axialStock", "On floors", T::Length, "radialStock", "stockToLeave");
  }
  if (which & SharedSmoothing) {
    d.section = "Smoothing";
    d.add("smoothing", "Fit arcs", T::Flag, "0", "", "Short moves refitted as lines and arcs");
    d.add("smoothingTolerance", "Fit within", T::Length, "0.01 mm", "smoothing").least = 0;
    d.add("minimumCuttingRadius", "Smallest path radius", T::Length, "0 mm", "", "Inside corners of the path are rounded to this").least = 0;
  }
  if (which & SharedFeedSlowing) {
    d.section = "Slow at corners";
    d.add("feedSlowing", "Slow at corners", T::Flag, "0");
    d.add("maxDirectionChange", "Corner sharper than", T::Angle, "25", "feedSlowing").least = 0;
    d.add("reducedFeedRadius", "Arcs tighter than", T::Length, "1 mm", "feedSlowing").least = 0;
    d.add("reducedFeedDistance", "Slow for", T::Length, "1 mm", "feedSlowing", "How far before the corner").least = 0;
    d.add("reducedFeed", "Slow feed", T::Feed, "feedCutting / 2", "feedSlowing").least = 0;
    d.add("innerCornersOnly", "Inside corners only", T::Flag, "0", "feedSlowing");
  }
  if (which & SharedFinish3D) {
    d.section = "Finish";
    d.add("useCusp", "Stepover from ridge", T::Flag, "0", "", "Give the height of ridge to leave instead of the stepover");
    d.add("cuspHeight", "Ridge height", T::Length, "0.01 mm", "useCusp").least = 0;
    d.add("fillets", "Round inside corners", T::Flag, "0");
    d.add("filletRadius", "Corner radius", T::Length, "tool_diameter * 0.1", "fillets").least = 0;
    d.choice("upDown", "Up and down", {"both", "down", "up"}, "'both'");
    d.add("upDownShallowAngle", "Both below", T::Angle, "0", "upDown != 'both'", "Flatter than this is cut both ways").least = 0;
  }
  d.group = ParamGroup::Geometry;
  if (which & SharedContours2D) {
    d.section = "Stock";
    d.add("stockContours", "Cut in from the stock", T::Flag, "0", "", "Work between the picked outline and the edge of the stock");
    d.add("stockContour", "Stock outline", T::Picks, "", "stockContours", "Empty: the setup's stock");
    d.choice("extension", "Open ends", {"tangent", "closest", "parallel"}, "'tangent'", "", "How open pockets are carried out to the stock");
    d.section = "Rest";
    d.add("restMachining", "Rest machining", T::Flag, "0", "", "Only what a larger cutter left");
    d.add("restDiameter", "Earlier diameter", T::Length, "tool_diameter * 2", "restMachining").least = 0;
    d.add("restCornerRadius", "Earlier corner radius", T::Length, "0 mm", "restMachining").least = 0;
  }
  if (which & SharedBoundary3D) {
    d.section = "Boundary";
    d.choice("boundary", "Boundary", {"none", "box", "silhouette", "selection"}, "'none'", "", "Where the path is confined, seen from above");
    d.add("boundaryPick", "Outline", T::Picks, "", "boundary == 'selection'");
    d.choice("containment", "Tool", {"inside", "centre", "outside"}, "'centre'");
    d.add("boundaryOffset", "Offset", T::Length, "0 mm");
    d.add("contactBoundary", "Limit where it touches", T::Flag, "0", "", "The boundary limits where the tool touches, not where its centre is");
    d.add("contactOnly", "Only where it touches", T::Flag, "1");
    d.add("slope", "Limit slope", T::Flag, "0");
    d.add("slopeFrom", "From", T::Angle, "0", "slope").least = 0;
    d.add("slopeTo", "To", T::Angle, "90", "slope").most = 90;
  }
  if (which & SharedRest3D) {
    d.section = "Rest";
    d.add("restMachining", "Rest machining", T::Flag, "0", "", "Only what earlier work left");
    d.choice("restSource", "Left by", {"previous operations", "chosen operations", "tool", "file", "bodies", "setup stock"},
             "'previous operations'", "restMachining");
    const char* byTool = "restMachining && restSource == 'tool'";
    d.add("restDiameter", "Earlier diameter", T::Length, "tool_diameter * 2", byTool).least = 0;
    d.add("restCornerRadius", "Earlier corner radius", T::Length, "0 mm", byTool).least = 0;
    d.add("restTaperAngle", "Earlier taper", T::Angle, "0", byTool);
    d.add("restShoulderLength", "Earlier shoulder", T::Length, "0 mm", byTool).least = 0;
    d.add("restFile", "Stock file", T::Text, "", "restMachining && restSource == 'file'");
    d.add("restBodies", "Stock bodies", T::Picks, "", "restMachining && restSource == 'bodies'");
    d.add("restIgnore", "Ignore less than", T::Length, "0 mm", "restMachining").least = 0;
  }
  if (which & SharedModel3D) {
    d.section = "Model";
    d.add("modelOverride", "Own surfaces", T::Flag, "0");
    d.add("modelSurfaces", "Surfaces", T::Picks, "", "modelOverride");
    d.add("includeSetupModel", "With the setup's model", T::Flag, "1", "modelOverride");
  }
  d.group = ParamGroup::Linking;
  if (which & SharedRetracts) {
    d.section = "Retracts";
    d.choice("highFeedMode", "Rapids", {"rapids", "axial and radial", "axial", "radial", "single axis", "never rapid"}, "'rapids'", "",
             "Which rapid moves stay rapids; the rest become fast feed moves");
    d.add("highFeed", "Fast feed", T::Feed, "5000 mm", "highFeedMode != 'rapids'").least = 0;
    d.add("allowRapidRetract", "Rapid retract", T::Flag, "1");
    d.choice("retraction", "Retract", {"full", "minimum", "shortest"}, "'full'");
    d.add("safeDistance", "Safe distance", T::Length, "2 mm").least = 0;
    d.add("keepToolDown", "Stay down", T::Flag, "0", "", "Short hops are made without retracting");
    d.add("maxStayDown", "Hops up to", T::Length, "50 mm", "keepToolDown").least = 0;
    d.add("liftHeight", "Lift", T::Length, "0 mm", "keepToolDown").least = 0;
    d.add("preserveOrder", "Keep picked order", T::Flag, "0");
  }
  if (which & SharedLeads) {
    d.section = "Lead-in";
    d.add("leadIn", "Lead in", T::Flag, "1");
    d.lead("leadIn", "Lead-in", "leadIn");
    d.section = "Lead-out";
    d.add("leadOut", "Lead out", T::Flag, "1");
    d.add("leadOutSame", "Same as lead-in", T::Flag, "1", "leadOut");
    d.lead("leadOut", "Lead-out", "leadOut && !leadOutSame");
  }
  if (which & SharedRamp) {
    d.section = "Ramp";
    d.choice("rampType", "Ramp", {"plunge", "helix", "zig-zag", "profile", "predrill"}, "'plunge'", "", "How the cutter gets down to each level");
    const char* sloped = "rampType == 'helix' || rampType == 'zig-zag' || rampType == 'profile'";
    d.add("rampAngle", "Ramp angle", T::Angle, "2", sloped).least = 0.01;
    d.add("helixDiameter", "Ramp diameter", T::Length, "tool_diameter * 0.95", "rampType == 'helix' || rampType == 'zig-zag'").least = 0;
    d.add("minimumRampDiameter", "Smallest ramp diameter", T::Length, "tool_diameter * 0.5", "rampType == 'helix'").least = 0;
    d.add("maxRampStepdown", "Drop per turn", T::Length, "0 mm", "rampType == 'helix'", "0: as the angle gives").least = 0;
    d.add("rampClearance", "Start above", T::Length, "2.5 mm", sloped).least = 0;
    d.add("predrill", "Predrilled at", T::Picks, "", "rampType == 'predrill'");
    d.add("entry", "Enter near", T::Picks, "");
  }
  if (which & SharedMultiAxis) {
    d.group = ParamGroup::MultiAxis;
    d.section = "Machining";
    d.choice("machiningType", "Machining", {"3 axis", "4 axis", "5 axis", "wrap", "polar"}, "'3 axis'");
    d.choice("rotaryAxis", "Rotary axis", {"setup x", "setup y", "setup z"}, "'setup x'", "machiningType == '4 axis' || machiningType == 'wrap'");
    d.section = "Tool axis";
    const char* five = "machiningType == '5 axis'";
    d.choice("toolAxis", "Tool axis", {"vertical", "lead and lean", "from point", "to point", "from curve", "to curve"}, "'vertical'", five);
    d.add("leadAngle", "Lead", T::Angle, "0", "machiningType == '5 axis' && toolAxis == 'lead and lean'");
    d.add("leanAngle", "Lean", T::Angle, "0", "machiningType == '5 axis' && toolAxis == 'lead and lean'");
    d.add("axisGuide", "Guide", T::Picks, "", "machiningType == '5 axis' && toolAxis != 'vertical' && toolAxis != 'lead and lean'");
    d.add("tiltOverride", "Hold one tilt", T::Flag, "0", "machiningType == '5 axis' && toolAxis != 'vertical'");
    d.add("tiltAngle", "Tilt", T::Angle, "0", "machiningType == '5 axis' && toolAxis != 'vertical' && tiltOverride");
    d.add("axisSmoothingDistance", "Smooth over", T::Length, "0 mm", five).least = 0;
    d.add("axisSmoothingAngle", "Stray up to", T::Angle, "0", five).least = 0;
    d.add("tiltLimits", "Limit tilt", T::Flag, "0", five);
    d.add("minimumTilt", "Least tilt", T::Angle, "0", "machiningType == '5 axis' && tiltLimits");
    d.add("maximumTilt", "Most tilt", T::Angle, "90", "machiningType == '5 axis' && tiltLimits");
    d.choice("beyondTilt", "Beyond the limit", {"trim", "at limit"}, "'trim'", "machiningType == '5 axis' && tiltLimits");
    d.section = "Collisions";
    const char* tilting = "machiningType == '4 axis' || machiningType == '5 axis'";
    d.choice("avoidance", "Lean away", {"off", "automatic", "from point", "to point", "from curve", "to curve"}, "'off'", tilting);
    d.add("avoidanceGuide", "Guide", T::Picks, "", "(machiningType == '4 axis' || machiningType == '5 axis') && avoidance != 'off' && avoidance != 'automatic'");
    d.add("avoidanceSmoothing", "Smooth over", T::Length, "0 mm", "(machiningType == '4 axis' || machiningType == '5 axis') && avoidance != 'off'").least = 0;
    d.section = "Polar";
    d.choice("polarMode", "Worked out", {"in control", "in computer"}, "'in control'", "machiningType == 'polar'");
    d.add("polarLineAngle", "Line angle", T::Angle, "0", "machiningType == 'polar'");
  }
  return d.list;
}

std::vector<ParamDecl> sharedMilling2D() {
  return sharedParams(SharedTool | SharedOrientation | SharedHeights | SharedTolerance | SharedDirection | SharedDepths |
                      SharedStockToLeave | SharedSmoothing | SharedFeedSlowing | SharedRetracts | SharedLeads | SharedRamp |
                      SharedContours2D);
}
std::vector<ParamDecl> sharedMilling3D() {
  return sharedParams(SharedTool | SharedOrientation | SharedHeights | SharedTolerance | SharedDirection | SharedDepths |
                      SharedStockToLeave | SharedSmoothing | SharedFeedSlowing | SharedFinish3D | SharedRetracts | SharedLeads |
                      SharedRamp | SharedBoundary3D | SharedRest3D | SharedModel3D);
}

double Values::number(const std::string& name, double otherwise) const {
  const auto it = numbers.find(name);
  return it != numbers.end() ? it->second : otherwise;
}
bool Values::flag(const std::string& name) const { return number(name) != 0 && applies(name); }
std::string Values::text(const std::string& name) const {
  const auto it = texts.find(name);
  return it != texts.end() ? it->second : std::string();
}

bool resolveParams(const StrategyDecl& d, const Operation& op, const Tool& tool, const Defaults* defaults,
                   Values& out, std::string* why) {
  Values v;
  Names names = toolNames(tool, op.preset);
  names.numbers["true"] = 1;
  names.numbers["false"] = 0;
  names.plain.insert("true");
  names.plain.insert("false");
  const std::map<std::string, std::string>* own = nullptr;
  if (defaults) {
    const auto it = defaults->user.find(d.name);
    if (it != defaults->user.end()) own = &it->second;
  }
  struct Waiting { const ParamDecl* p; std::string expr; bool typed; };
  std::vector<Waiting> waiting;
  for (const ParamDecl& p : d.params) {
    if (p.type == ParamType::Picks) continue;
    Waiting w{&p, p.def, false};
    const auto typed = op.values.find(p.name);
    if (typed != op.values.end()) { w.expr = typed->second; w.typed = true; }
    else if (own) {
      const auto mine = own->find(p.name);
      if (mine != own->end()) w.expr = mine->second;
    }
    waiting.push_back(w);
  }
  for (const auto& typed : op.values)
    if (!d.find(typed.first)) return refuse(why, "No setting called " + typed.first);

  auto isWaiting = [&](const std::string& name) {
    for (const Waiting& w : waiting) if (w.p->name == name) return true;
    return false;
  };
  while (!waiting.empty()) {
    bool progressed = false;
    for (std::size_t i = 0; i < waiting.size();) {
      const Waiting w = waiting[i];
      const ParamDecl& p = *w.p;
      const bool wordy = p.type == ParamType::Text && w.typed;       // typed text is text, not a formula
      bool blocked = false;
      for (const std::string& n : namesUsed(p.when)) if (isWaiting(n)) blocked = true;
      if (!wordy) for (const std::string& n : namesUsed(w.expr)) if (isWaiting(n)) blocked = true;
      if (blocked) { ++i; continue; }
      std::string err;
      if (!p.when.empty()) {
        bool on = true;
        if (!evaluateCondition(p.when, names, on, &err)) return refuse(why, p.label + ": " + err);
        if (!on) v.off.insert(p.name);
      }
      if (p.type == ParamType::Choice || p.type == ParamType::Text) {
        std::string word = w.expr;
        if (!wordy && !evaluateText(w.expr, names, word, &err)) return refuse(why, p.label + ": " + err);
        if (p.type == ParamType::Choice && std::find(p.choices.begin(), p.choices.end(), word) == p.choices.end())
          return refuse(why, p.label + ": no such choice as " + word);
        v.texts[p.name] = word;
        names.texts[p.name] = word;
      } else {
        double value = 0;
        if (p.type == ParamType::Flag) {
          bool on = false;
          if (!trimmed(w.expr).empty() && !evaluateCondition(w.expr, names, on, &err)) return refuse(why, p.label + ": " + err);
          value = on ? 1 : 0;
        } else if (!trimmed(w.expr).empty()) {
          const bool length = p.type == ParamType::Length || p.type == ParamType::Feed;
          if (!evaluate(w.expr, names, value, &err, length)) return refuse(why, p.label + ": " + err);
          if (p.type == ParamType::Count) {
            if (std::fabs(value - std::round(value)) > 1e-9) return refuse(why, p.label + ": not a whole number");
            value = std::round(value);
          }
          if (value < p.least) return refuse(why, p.label + ": too small");
          if (value > p.most) return refuse(why, p.label + ": too large");
        }
        v.numbers[p.name] = value;
        names.numbers[p.name] = value;
        if (p.type != ParamType::Length && p.type != ParamType::Feed) names.plain.insert(p.name);
      }
      waiting.erase(waiting.begin() + std::ptrdiff_t(i));
      progressed = true;
    }
    if (!progressed) return refuse(why, "Settings refer to one another: " + waiting.front().p->label);
  }
  // Picks have no value, but they do have a condition.
  for (const ParamDecl& p : d.params) {
    if (p.type != ParamType::Picks || p.when.empty()) continue;
    bool on = true;
    std::string err;
    if (!evaluateCondition(p.when, names, on, &err)) return refuse(why, p.label + ": " + err);
    if (!on) v.off.insert(p.name);
  }
  out = std::move(v);
  return true;
}

// ------------------------------------------------------------------- heights

const char* heightFromName(HeightFrom f) {
  const int i = int(f);
  return i >= 0 && i < int(std::size(kHeightNames)) ? kHeightNames[i] : "origin";
}
bool heightFromFromName(const std::string& name, HeightFrom& out) {
  for (std::size_t i = 0; i < std::size(kHeightNames); ++i)
    if (name == kHeightNames[i]) { out = HeightFrom(int(i)); return true; }
  return false;
}

bool resolveHeights(const Heights& h, const HeightGround& g, HeightValues& out, std::string* why) {
  const Height* in[5] = {&h.clearance, &h.retract, &h.feed, &h.top, &h.bottom};
  double value[5] = {0, 0, 0, 0, 0};
  bool done[5] = {false, false, false, false, false};
  bool feedOff = false;
  // A height may stand on another, and that on a third: each pass settles
  // the ones whose footing is known, and five passes settle any chain that
  // is not a ring.
  for (int pass = 0; pass < 5; ++pass) {
    for (int i = 0; i < 5; ++i) {
      if (done[i]) continue;
      const Height& one = *in[i];
      double base = 0;
      bool known = true;
      switch (one.from) {
        case HeightFrom::Clearance: case HeightFrom::Retract: case HeightFrom::Feed:
        case HeightFrom::Top: case HeightFrom::Bottom: {
          const int other = int(one.from);
          if (other == i) return refuse(why, std::string(kHeightLabels[i]) + " stands on itself");
          known = done[other];
          base = value[other];
          break;
        }
        case HeightFrom::ModelTop: base = g.modelTop; break;
        case HeightFrom::ModelBottom: base = g.modelBottom; break;
        case HeightFrom::StockTop: base = g.stockTop; break;
        case HeightFrom::StockBottom: base = g.stockBottom; break;
        case HeightFrom::Selection:
          if (!g.hasSelection[i]) return refuse(why, std::string(kHeightLabels[i]) + ": nothing picked");
          base = g.selection[i];
          break;
        case HeightFrom::Origin: base = 0; break;
        case HeightFrom::Off:
          if (i != 2) return refuse(why, std::string(kHeightLabels[i]) + " cannot be off");
          // No feed height: the tool feeds from where the cut's top is.
          known = done[3];
          base = value[3];
          feedOff = true;
          break;
      }
      if (!known) continue;
      value[i] = base + (one.from == HeightFrom::Off ? 0 : one.offset);
      done[i] = true;
    }
  }
  for (int i = 0; i < 5; ++i)
    if (!done[i]) return refuse(why, "Heights stand on one another");
  const double eps = 1e-9;
  if (value[0] < value[1] - eps) return refuse(why, "Clearance below retract");
  if (value[1] < value[3] - eps) return refuse(why, "Retract below top");
  if (value[3] < value[4] - eps) return refuse(why, "Top below bottom");
  if (!feedOff && value[2] < value[3] - eps) return refuse(why, "Feed height below top");
  if (!feedOff && value[2] > value[1] + eps) return refuse(why, "Feed height above retract");
  out.clearance = value[0]; out.retract = value[1]; out.feed = value[2]; out.top = value[3]; out.bottom = value[4];
  out.feedOff = feedOff;
  return true;
}

// ----------------------------------------- shared parameters into settings

Heights heightsFrom(const Values& v) {
  Heights h;
  Height* each[5] = {&h.clearance, &h.retract, &h.feed, &h.top, &h.bottom};
  for (int i = 0; i < 5; ++i) {
    const std::string key = kHeightKeys[i];
    if (!heightFromFromName(v.text(key + "From"), each[i]->from)) each[i]->from = HeightFrom::Origin;
    each[i]->offset = v.number(key + "Offset");
  }
  return h;
}
FeedRates feedsFrom(const Values& v) {
  FeedRates f;
  f.cutting = v.number("feedCutting");
  f.leadIn = v.number("feedLeadIn", f.cutting);
  f.leadOut = v.number("feedLeadOut", f.cutting);
  f.ramp = v.number("feedRamp", f.cutting);
  f.plunge = v.number("feedPlunge", f.cutting);
  f.link = v.number("feedTransition", f.cutting);
  return f;
}
DepthSettings depthsFrom(const Values& v) {
  DepthSettings d;
  if (!v.flag("multipleDepths")) return d;
  d.maxStepdown = v.number("maximumStepdown");
  d.even = v.flag("evenStepdowns");
  d.finishingSteps = int(v.number("finishingStepdowns"));
  d.finishingStepdown = v.number("finishingStepdown");
  return d;
}
CutDirection directionFrom(const Values& v) {
  const std::string d = v.text("direction");
  return d == "conventional" ? CutDirection::Conventional : d == "both ways" ? CutDirection::BothWays : CutDirection::Climb;
}
LinkSettings linkFrom(const Values& v, const HeightValues& h) {
  LinkSettings s;
  s.heights = h;
  auto lead = [&](const std::string& key) {
    Lead l;
    l.radius = v.number(key + "Radius");
    l.sweep = v.number(key + "Sweep", 90);
    l.linear = v.number(key + "Linear");
    l.perpendicular = v.number(key + "Perpendicular") != 0;
    l.verticalRadius = v.number(key + "Vertical");
    return l;
  };
  s.leadIn = lead("leadIn");
  s.leadIn.on = v.flag("leadIn");
  s.leadOut = v.number("leadOutSame") != 0 ? s.leadIn : lead("leadOut");
  s.leadOut.on = v.flag("leadOut");
  const std::string ramp = v.text("rampType");
  s.ramp = ramp == "helix" ? RampKind::Helix : ramp == "zig-zag" ? RampKind::ZigZag : ramp == "profile" ? RampKind::Profile
         : ramp == "predrill" ? RampKind::Predrill : RampKind::Plunge;
  s.rampAngle = v.number("rampAngle", 2);
  s.rampDiameter = v.number("helixDiameter");
  s.maxRampStepdown = v.number("maxRampStepdown");
  s.rampClearance = v.number("rampClearance", 2);
  const std::string retract = v.text("retraction");
  s.retract = retract == "minimum" ? RetractPolicy::Minimum : retract == "shortest" ? RetractPolicy::Shortest : RetractPolicy::Full;
  s.rapidRetract = v.number("allowRapidRetract", 1) != 0;
  s.safeDistance = v.number("safeDistance", 2);
  s.keepDown = v.flag("keepToolDown");
  s.maxStayDown = v.number("maxStayDown");
  s.liftHeight = v.number("liftHeight");
  const std::string order = v.text("depthOrder");
  s.order = !v.flag("multipleDepths") ? PassOrder::AsGiven : order == "by depth" ? PassOrder::ByDepth : PassOrder::ByArea;
  s.nearestNext = v.numbers.count("preserveOrder") > 0 && v.number("preserveOrder") == 0;
  s.bothWays = v.text("direction") == "both ways";
  s.tolerance = v.number("tolerance", 0.01);
  return s;
}
FeedOptimisation feedSlowingFrom(const Values& v) {
  FeedOptimisation f;
  f.maxDirectionChange = v.number("maxDirectionChange", 25);
  f.reducedRadius = v.number("reducedFeedRadius");
  f.reducedDistance = v.number("reducedFeedDistance");
  f.reducedFeed = v.flag("feedSlowing") ? v.number("reducedFeed") : 0;
  f.innerOnly = v.number("innerCornersOnly") != 0;
  // For a right-hand cutter. Whoever cuts with a left-hand one turns it over.
  f.materialRight = materialOnRight(directionFrom(v), true);
  return f;
}

bool operationFrame(const Values& v, const Operation& op, const Model& m, const SetupGeometry& g, gp_Ax3& out, std::string* why) {
  if (!v.flag("toolOrientation")) { out = g.frame; return true; }
  auto axisFrom = [&](const char* pick, const char* flip, AxisRef& a) {
    const auto it = op.picks.find(pick);
    if (it == op.picks.end() || it->second.empty() || it->second.front().keys.empty()) return false;
    a.key = it->second.front().keys.front();
    a.from = a.key.kind == Kind::Face ? AxisRef::From::Face : AxisRef::From::Edge;
    a.flip = v.number(flip) != 0;
    return true;
  };
  auto side = [&](const char* name) {
    const std::string s = v.text(name);
    return s == "min" ? BoxSide::Min : s == "max" ? BoxSide::Max : BoxSide::Mid;
  };
  WorkFrame f;
  const std::string how = v.text("orientation");
  if (how == "setup") {
    f.orientation = WorkFrame::Orientation::Typed;
    const gp_Dir x = g.frame.XDirection(), y = g.frame.YDirection(), z = g.frame.Direction();
    f.tx[0] = x.X(); f.tx[1] = x.Y(); f.tx[2] = x.Z();
    f.ty[0] = y.X(); f.ty[1] = y.Y(); f.ty[2] = y.Z();
    f.tz[0] = z.X(); f.tz[1] = z.Y(); f.tz[2] = z.Z();
  } else if (how == "model") {
    f.orientation = WorkFrame::Orientation::Model;
  } else {
    f.orientation = how == "z and y" ? WorkFrame::Orientation::ZAndY : how == "x and y" ? WorkFrame::Orientation::XAndY
                                                                                         : WorkFrame::Orientation::ZAndX;
    if (!axisFrom("orientFirst", "orientFirstFlip", f.first)) return refuse(why, "Tool direction: first axis not picked");
    if (!axisFrom("orientSecond", "orientSecondFlip", f.second)) return refuse(why, "Tool direction: second axis not picked");
  }
  const std::string origin = v.text("orientOrigin");
  if (origin == "model") f.origin.from = PointRef::From::ModelOrigin;
  else if (origin == "point") {
    const auto it = op.picks.find("orientPoint");
    if (it == op.picks.end() || it->second.empty() || it->second.front().keys.empty()) return refuse(why, "Tool direction: origin not picked");
    f.origin.from = PointRef::From::Picked;
    f.origin.key = it->second.front().keys.front();
  } else if (origin == "stock point" || origin == "model point") {
    f.origin.from = origin == "stock point" ? PointRef::From::StockBox : PointRef::From::ModelBox;
    f.origin.bx = side("orientBoxX"); f.origin.by = side("orientBoxY"); f.origin.bz = side("orientBoxZ");
  } else {
    f.origin.from = PointRef::From::Typed;
    const gp_Pnt o = g.frame.Location();
    f.origin.x = o.X(); f.origin.y = o.Y(); f.origin.z = o.Z();
  }
  return resolveFrame(f, m, g, out, why);
}

// ------------------------------------------------------------------ the tree

namespace {

Node* nodeIn(std::vector<Node>& list, int id) {
  for (Node& n : list) {
    if (n.id == id) return &n;
    if (Node* deeper = nodeIn(n.children, id)) return deeper;
  }
  return nullptr;
}
const Node* nodeIn(const std::vector<Node>& list, int id) {
  for (const Node& n : list) {
    if (n.id == id) return &n;
    if (const Node* deeper = nodeIn(n.children, id)) return deeper;
  }
  return nullptr;
}
// The list a node sits in, and its place there.
bool placeOf(std::vector<Node>& list, int id, std::vector<Node>*& in, std::size_t& at) {
  for (std::size_t i = 0; i < list.size(); ++i) {
    if (list[i].id == id) { in = &list; at = i; return true; }
    if (placeOf(list[i].children, id, in, at)) return true;
  }
  return false;
}
// Where new things go: the setup itself, or one of its folders or patterns.
std::vector<Node>* containerOf(Setup& s, int into) {
  if (into == 0) return &s.items;
  Node* n = nodeIn(s.items, into);
  if (!n || (n->kind != Node::Kind::Folder && n->kind != Node::Kind::Pattern)) return nullptr;
  return &n->children;
}
void operationsIn(const std::vector<Node>& list, std::vector<const Operation*>& out) {
  for (const Node& n : list) {
    if (n.kind == Node::Kind::Operation) out.push_back(&n.op);
    else operationsIn(n.children, out);
  }
}
void operationsIn(std::vector<Node>& list, std::vector<Operation*>& out) {
  for (Node& n : list) {
    if (n.kind == Node::Kind::Operation) out.push_back(&n.op);
    else operationsIn(n.children, out);
  }
}
int rank(OperationState s) {
  switch (s) {
    case OperationState::Failed: return 3;
    case OperationState::OutOfDate: return 2;
    case OperationState::NotGenerated: return 1;
    case OperationState::Valid: return 0;
  }
  return 0;
}
// Every node under a copy gets an id of its own: two nodes with one id would
// both answer to it.
void renumber(Job& j, Node& n) {
  n.id = newId(j);
  if (n.kind == Node::Kind::Operation) n.op.id = n.id;
  for (Node& c : n.children) renumber(j, c);
}

}  // namespace

int newId(Job& j) { return j.nextId++; }

Setup& addSetup(Job& j, SetupKind kind, const std::string& name) {
  Setup s;
  s.id = newId(j);
  s.kind = kind;
  s.name = name;
  j.setups.push_back(std::move(s));
  return j.setups.back();
}
int addOperation(Job& j, Setup& s, const std::string& strategy, int tool, int into) {
  std::vector<Node>* where = containerOf(s, into);
  if (!where) return 0;
  Node n;
  n.kind = Node::Kind::Operation;
  n.id = newId(j);
  n.op.id = n.id;
  n.op.strategy = strategy;
  n.op.tool = tool;
  const StrategyDecl* d = strategyNamed(strategy);
  n.op.name = d && !d->label.empty() ? d->label : strategy;
  where->push_back(std::move(n));
  return where->back().id;
}
int addFolder(Job& j, Setup& s, const std::string& name, int into) {
  std::vector<Node>* where = containerOf(s, into);
  if (!where) return 0;
  Node n;
  n.kind = Node::Kind::Folder;
  n.id = newId(j);
  n.name = name;
  where->push_back(std::move(n));
  return where->back().id;
}
int addPattern(Job& j, Setup& s, const std::string& name, const Pattern& p, int into) {
  std::vector<Node>* where = containerOf(s, into);
  if (!where) return 0;
  Node n;
  n.kind = Node::Kind::Pattern;
  n.id = newId(j);
  n.name = name;
  n.pattern = p;
  where->push_back(std::move(n));
  return where->back().id;
}
int addManual(Job& j, Setup& s, const ManualNc& m, int into) {
  std::vector<Node>* where = containerOf(s, into);
  if (!where) return 0;
  Node n;
  n.kind = Node::Kind::Manual;
  n.id = newId(j);
  n.name = manualKindName(m.kind);
  n.manual = m;
  where->push_back(std::move(n));
  return where->back().id;
}

bool moveNode(Setup& s, int node, int into, int before) {
  std::vector<Node>* from = nullptr;
  std::size_t at = 0;
  if (!placeOf(s.items, node, from, at)) return false;
  if (into == node || (into != 0 && nodeIn((*from)[at].children, into))) return false;      // into itself
  if (into != 0 && !containerOf(s, into)) return false;
  Node moved = std::move((*from)[at]);
  from->erase(from->begin() + std::ptrdiff_t(at));
  // Looked up again now: taking the node out may have moved its neighbours.
  std::vector<Node>* to = containerOf(s, into);
  std::size_t place = to->size();
  for (std::size_t i = 0; i < to->size(); ++i)
    if (before != 0 && (*to)[i].id == before) { place = i; break; }
  to->insert(to->begin() + std::ptrdiff_t(place), std::move(moved));
  return true;
}
bool removeNode(Setup& s, int node) {
  std::vector<Node>* from = nullptr;
  std::size_t at = 0;
  if (!placeOf(s.items, node, from, at)) return false;
  from->erase(from->begin() + std::ptrdiff_t(at));
  return true;
}
int duplicateOperation(Job& j, int operation) {
  for (Setup& s : j.setups) {
    std::vector<Node>* in = nullptr;
    std::size_t at = 0;
    if (!placeOf(s.items, operation, in, at) || (*in)[at].kind != Node::Kind::Operation) continue;
    Node copy = (*in)[at];
    renumber(j, copy);
    copy.op.name += " copy";
    const int id = copy.id;
    in->insert(in->begin() + std::ptrdiff_t(at) + 1, std::move(copy));
    return id;
  }
  return 0;
}
Node* findNode(Setup& s, int id) { return nodeIn(s.items, id); }
const Node* findNode(const Setup& s, int id) { return nodeIn(s.items, id); }
Operation* findOperation(Job& j, int id) {
  for (Setup& s : j.setups)
    if (Node* n = nodeIn(s.items, id)) return n->kind == Node::Kind::Operation ? &n->op : nullptr;
  return nullptr;
}
const Operation* findOperation(const Job& j, int id) {
  for (const Setup& s : j.setups)
    if (const Node* n = nodeIn(s.items, id)) return n->kind == Node::Kind::Operation ? &n->op : nullptr;
  return nullptr;
}
Setup* setupOf(Job& j, int node) {
  for (Setup& s : j.setups) if (nodeIn(s.items, node)) return &s;
  return nullptr;
}
const Setup* setupOf(const Job& j, int node) {
  for (const Setup& s : j.setups) if (nodeIn(s.items, node)) return &s;
  return nullptr;
}
std::vector<const Operation*> operationsOf(const Setup& s) {
  std::vector<const Operation*> out;
  operationsIn(s.items, out);
  return out;
}
std::vector<int> operationIds(const Setup& s) {
  std::vector<int> ids;
  for (const Operation* op : operationsOf(s)) if (!op->suppressed) ids.push_back(op->id);
  return ids;
}
OperationState worstState(const Node& n) {
  if (n.kind == Node::Kind::Operation) return n.op.suppressed ? OperationState::Valid : n.op.state;
  OperationState worst = OperationState::Valid;
  for (const Node& c : n.children) {
    const OperationState s = worstState(c);
    if (rank(s) > rank(worst)) worst = s;
  }
  return worst;
}

// ----------------------------------------------------------------- templates

Template makeTemplate(const Job& j, const std::vector<int>& operations, const std::string& name, const std::string& description) {
  Template t;
  t.name = name;
  t.description = description;
  for (int id : operations) {
    const Operation* op = findOperation(j, id);
    if (!op) continue;
    Operation kept;
    kept.name = op->name;
    kept.strategy = op->strategy;
    kept.preset = op->preset;
    kept.values = op->values;
    kept.notes = op->notes;
    kept.optional = op->optional;
    // A template travels to other designs, where this job's ids mean nothing:
    // what it keeps of the tool is its NUMBER.
    const Tool* tool = findTool(j.tools, op->tool);
    kept.tool = tool ? tool->number : 0;
    t.operations.push_back(std::move(kept));
  }
  return t;
}
std::vector<int> useTemplate(Job& j, Setup& s, const Template& t, int into) {
  std::vector<int> made;
  for (const Operation& kept : t.operations) {
    const std::vector<int> numbered = toolsNumbered(j.tools, kept.tool);
    const int id = addOperation(j, s, kept.strategy, numbered.size() == 1 ? numbered.front() : 0, into);
    if (!id) break;
    Operation* op = findOperation(j, id);
    op->name = kept.name;
    op->preset = kept.preset;
    op->values = kept.values;
    op->notes = kept.notes;
    op->optional = kept.optional;
    made.push_back(id);
  }
  return made;
}

// ---------------------------------------------------------------- generating

namespace {

struct Registered { StrategyDecl decl; StrategyFn fn; };
std::map<std::string, Registered>& registry() {
  static std::map<std::string, Registered> all;
  return all;
}

}  // namespace

void registerStrategy(const StrategyDecl& d, StrategyFn fn) { registry()[d.name] = Registered{d, std::move(fn)}; }
const StrategyDecl* strategyNamed(const std::string& name) {
  const auto it = registry().find(name);
  return it != registry().end() ? &it->second.decl : nullptr;
}
std::vector<std::string> strategyNames() {
  std::vector<std::string> names;
  for (const auto& r : registry()) names.push_back(r.first);
  return names;
}

std::vector<Selection> selectionsOf(const Job& j, const Operation& op, const std::string& param) {
  std::vector<Selection> out;
  const auto mine = op.picks.find(param);
  if (mine == op.picks.end()) return out;
  // Borrowed: from the lender, and if the lender borrowed too, from whom it
  // borrowed. `through` is the operations passed on the way, which catches a
  // ring.
  std::function<void(const Selection&, std::vector<int>)> take = [&](const Selection& s, std::vector<int> through) {
    if (s.reuse == 0) { out.push_back(s); return; }
    if (std::find(through.begin(), through.end(), s.reuse) != through.end()) return;
    const Operation* lender = findOperation(j, s.reuse);
    if (!lender) return;
    const auto theirs = lender->picks.find(param);
    if (theirs == lender->picks.end()) return;
    through.push_back(s.reuse);
    for (const Selection& t : theirs->second) take(t, through);
  };
  for (const Selection& s : mine->second) take(s, std::vector<int>{op.id});
  return out;
}

bool setupGeometry(const Job& j, const Setup& s, const Model& m, SetupGeometry& out, std::string* why) {
  // Stock "from the previous setup" needs that setup worked out, and that
  // one may need the one before it: back to the first that brings its own.
  std::size_t at = j.setups.size();
  for (std::size_t i = 0; i < j.setups.size(); ++i) if (j.setups[i].id == s.id) at = i;
  if (at == j.setups.size() || s.stock.kind != StockKind::FromPreviousSetup) return resolveSetup(s, m, out, why);
  if (at == 0) return refuse(why, "No setup before this one");
  SetupGeometry before;
  if (!setupGeometry(j, j.setups[at - 1], m, before, why)) return false;
  return resolveSetup(s, m, out, why, &before);
}

std::uint64_t inputStamp(const Job& j, const Setup& s, const Operation& op, std::uint64_t model) {
  text::Block settings;
  settings.tag = "operation";
  putOperationSettings(settings, op);
  std::uint64_t h = hashCombine(model, textHash(text::write(settings)));
  if (const Tool* tool = findTool(j.tools, op.tool)) h = hashCombine(h, textHash(writeTool(*tool)));
  // Its own setup, and -- when the stock is handed down -- every setup the
  // stock came through.
  for (const Setup& each : j.setups) {
    const bool mine = each.id == s.id;
    if (mine || s.stock.kind == StockKind::FromPreviousSetup) {
      text::Block def;
      def.tag = "setup";
      putSetupDefinition(def, each);
      h = hashCombine(h, textHash(text::write(def)));
    }
    if (mine) break;
  }
  for (int id : op.after) {
    const Operation* earlier = findOperation(j, id);
    h = hashCombine(h, earlier && earlier->state == OperationState::Valid ? earlier->stamp : 0);
  }
  return h;
}

bool generate(Job& j, int operation, const Model& m, const Defaults* defaults, std::string* why,
              const std::function<bool(double)>& progress) {
  Operation* op = findOperation(j, operation);
  Setup* s = setupOf(j, operation);
  if (!op || !s) return refuse(why, "No such operation");
  if (op->suppressed) {
    op->path = Toolpath();
    op->state = OperationState::NotGenerated;
    op->message.clear();
    return true;
  }
  auto fail = [&](const std::string& reason) {
    op->path = Toolpath();
    op->state = OperationState::Failed;
    op->message = reason;
    return refuse(why, reason);
  };
  const auto found = registry().find(op->strategy);
  if (found == registry().end()) return fail("Strategy not known: " + op->strategy);
  const Tool* tool = findTool(j.tools, op->tool);
  if (!tool) return fail("No tool");
  const std::string wrong = toolProblem(*tool);
  if (!wrong.empty()) return fail("Tool: " + wrong);
  SetupGeometry geometry;
  std::string reason;
  if (!setupGeometry(j, *s, m, geometry, &reason)) return fail(reason);
  Values values;
  if (!resolveParams(found->second.decl, *op, *tool, defaults, values, &reason)) return fail(reason);
  GenerateInput in;
  in.job = &j; in.setup = s; in.operation = op; in.tool = tool; in.model = &m;
  in.geometry = &geometry; in.values = &values; in.progress = progress;
  Toolpath path;
  bool ok = false;
  // A strategy is other people's code working on other people's models: one
  // that throws fails its own operation and nothing else.
  try {
    ok = found->second.fn(in, path, reason);
  } catch (const Standard_Failure&) {
    return fail("The model could not be worked on");
  } catch (const std::exception&) {
    return fail("The strategy stopped");
  }
  if (!ok) return fail(reason.empty() ? "Nothing generated" : reason);
  op->path = std::move(path);
  op->state = OperationState::Valid;
  op->message.clear();
  op->stamp = inputStamp(j, *s, *op, modelStamp(m));
  return true;
}

int markOutOfDate(Job& j, const Model& m) {
  const std::uint64_t model = modelStamp(m);
  int marked = 0;
  for (Setup& s : j.setups) {
    std::vector<Operation*> ops;
    operationsIn(s.items, ops);
    // Top to bottom, so an operation that starts from an earlier one sees
    // that one already marked.
    for (Operation* op : ops) {
      if (op->state != OperationState::Valid || op->locked || op->suppressed) continue;
      if (inputStamp(j, s, *op, model) == op->stamp) continue;
      op->state = OperationState::OutOfDate;
      ++marked;
    }
  }
  return marked;
}

// ------------------------------------------------------------------ programs

namespace {

struct Item {
  int  node = 0;
  bool manual = false;
  int  tool = 0;
  int  copy = 0;
  int  workOffset = 0;             // 0: the setup's
  gp_Trsf placement;
};

// Gathered tool by tool, the tools in the order they first appear, and
// within a tool in the order given. A manual step has no tool of its own: it
// stays behind the step it followed.
template <class T, class ToolOf, class IsManual>
std::vector<T> byTool(const std::vector<T>& in, ToolOf toolOf, IsManual isManual) {
  std::vector<int> owner(in.size(), 0);
  int last = 0;
  bool any = false;
  for (std::size_t i = 0; i < in.size(); ++i) {
    if (!isManual(in[i])) { last = toolOf(in[i]); any = true; }
    owner[i] = last;
  }
  // Manual steps before the first operation go with that first operation.
  if (any) {
    int first = 0;
    for (std::size_t i = 0; i < in.size(); ++i) if (!isManual(in[i])) { first = toolOf(in[i]); break; }
    for (std::size_t i = 0; i < in.size() && isManual(in[i]); ++i) owner[i] = first;
  }
  std::vector<int> tools;
  for (int t : owner) if (std::find(tools.begin(), tools.end(), t) == tools.end()) tools.push_back(t);
  std::vector<T> out;
  for (int t : tools)
    for (std::size_t i = 0; i < in.size(); ++i) if (owner[i] == t) out.push_back(in[i]);
  return out;
}

struct Gather {
  const Job& job;
  const NcProgram& program;
  const Model& model;
  const Setup& setup;
  SetupGeometry geometry;
  bool resolved = false;
  std::string err;

  bool ticked(int id) const { return std::find(program.operations.begin(), program.operations.end(), id) != program.operations.end(); }

  std::vector<Item> walk(const std::vector<Node>& list) {
    std::vector<Item> out;
    for (const Node& n : list) {
      if (!err.empty()) break;
      if (n.kind == Node::Kind::Operation) {
        if (!ticked(n.id) || n.op.suppressed) continue;
        Item it;
        it.node = n.id; it.tool = n.op.tool;
        out.push_back(it);
      } else if (n.kind == Node::Kind::Manual) {
        if (!ticked(n.id)) continue;
        Item it;
        it.node = n.id; it.manual = true;
        out.push_back(it);
      } else if (n.kind == Node::Kind::Folder) {
        const std::vector<Item> inner = walk(n.children);
        out.insert(out.end(), inner.begin(), inner.end());
      } else {
        std::vector<Item> inner = walk(n.children);
        if (inner.empty()) continue;
        std::vector<gp_Trsf> places(1);
        if (!program.firstOnly.count(n.id)) {
          if (!resolved) {
            if (!setupGeometry(job, setup, model, geometry, &err)) break;
            resolved = true;
          }
          if (!patternPlacements(n.pattern, model, geometry, places, &err)) break;
        }
        if (n.pattern.workOffset != 0) for (Item& it : inner) it.workOffset = n.pattern.workOffset;
        const int count = int(places.size());
        auto copyOf = [&](const Item& it, int c) {
          Item made = it;
          // A copy of a copy (a pattern inside a pattern): the inner one is
          // placed first, then the outer.
          made.placement = places[std::size_t(c)].Multiplied(it.placement);
          made.copy = it.copy * count + c;
          return made;
        };
        std::vector<Item> opened;
        if (n.pattern.order == RepeatOrder::ByOperation) {
          for (const Item& it : inner) for (int c = 0; c < count; ++c) opened.push_back(copyOf(it, c));
        } else {
          for (int c = 0; c < count; ++c) for (const Item& it : inner) opened.push_back(copyOf(it, c));
          if (n.pattern.order == RepeatOrder::ByTool)
            opened = byTool(opened, [](const Item& it) { return it.tool; }, [](const Item& it) { return it.manual; });
        }
        out.insert(out.end(), opened.begin(), opened.end());
      }
    }
    return out;
  }
};

}  // namespace

bool programSteps(const Job& j, const NcProgram& p, const Model& m, std::vector<ProgramStep>& out, std::string* why) {
  std::vector<ProgramStep> steps;
  for (const Setup& s : j.setups) {
    Gather g{j, p, m, s, SetupGeometry(), false, std::string()};
    const std::vector<Item> items = g.walk(s.items);
    if (!g.err.empty()) return refuse(why, g.err);
    if (items.empty()) continue;
    const int instances = std::max(1, s.instances);
    auto stepOf = [&](const Item& it, int instance) {
      ProgramStep st;
      st.setup = s.id; st.node = it.node; st.manual = it.manual; st.tool = it.tool;
      st.instance = instance; st.copy = it.copy; st.placement = it.placement;
      st.workOffset = it.workOffset != 0 ? it.workOffset : s.workOffset + instance * s.offsetStep;
      return st;
    };
    std::vector<ProgramStep> mine;
    if (s.instanceOrder == RepeatOrder::ByOperation) {
      for (const Item& it : items) for (int i = 0; i < instances; ++i) mine.push_back(stepOf(it, i));
    } else {
      for (int i = 0; i < instances; ++i) for (const Item& it : items) mine.push_back(stepOf(it, i));
      if (s.instanceOrder == RepeatOrder::ByTool)
        mine = byTool(mine, [](const ProgramStep& st) { return st.tool; }, [](const ProgramStep& st) { return st.manual; });
    }
    steps.insert(steps.end(), mine.begin(), mine.end());
  }
  if (p.reorderByTool)
    steps = byTool(steps, [](const ProgramStep& st) { return st.tool; }, [](const ProgramStep& st) { return st.manual; });
  int tool = 0;
  bool first = true;
  for (ProgramStep& st : steps) {
    if (st.manual) continue;
    st.toolChange = first || st.tool != tool;
    tool = st.tool;
    first = false;
  }
  out = std::move(steps);
  return true;
}

// ------------------------------------------------------------ time and sheet

bool operationFeeds(const Job& j, const Operation& op, const Defaults* defaults, FeedRates& out, std::string* why) {
  const Tool* tool = findTool(j.tools, op.tool);
  if (!tool) return refuse(why, "No tool");
  FeedRates f;
  const CuttingData* preset = presetOf(*tool, op.preset);
  const CuttingData none;
  if (!preset) preset = &none;
  // What the tool says, for an operation whose strategy declares no feeds or
  // whose settings cannot be worked out just now.
  f.cutting = preset->feedCutting;
  f.leadIn = preset->feedLeadIn > 0 ? preset->feedLeadIn : f.cutting;
  f.leadOut = preset->feedLeadOut > 0 ? preset->feedLeadOut : f.cutting;
  f.ramp = preset->feedRamp > 0 ? preset->feedRamp : f.cutting;
  f.plunge = preset->feedPlunge > 0 ? preset->feedPlunge : f.cutting;
  f.link = preset->feedTransition > 0 ? preset->feedTransition : f.cutting;
  const StrategyDecl* d = strategyNamed(op.strategy);
  Values v;
  if (d && d->find("feedCutting") && resolveParams(*d, op, *tool, defaults, v, nullptr)) {
    const FeedRates typed = feedsFrom(v);
    f.cutting = typed.cutting; f.leadIn = typed.leadIn; f.leadOut = typed.leadOut;
    f.ramp = typed.ramp; f.plunge = typed.plunge; f.link = typed.link;
  }
  out = f;
  return true;
}

MachiningTime machiningTime(const Job& j, const std::vector<int>& operations, const TimeSettings& t, const Defaults* defaults) {
  MachiningTime total;
  int tool = 0;
  bool first = true;
  for (int id : operations) {
    const Operation* op = findOperation(j, id);
    if (!op || op->suppressed || op->path.empty()) continue;
    FeedRates f;
    if (!operationFeeds(j, *op, defaults, f)) continue;
    f.rapid = t.rapidFeed;
    f.scale = t.feedScale;
    const PathMeasure pm = measure(op->path, f);
    total.feedTime += pm.feedTime;
    total.rapidTime += pm.rapidTime;
    total.dwellTime += pm.dwellTime;
    total.feedDistance += pm.feedLength;
    total.rapidDistance += pm.rapidLength;
    if (first || op->tool != tool) { ++total.toolChanges; total.toolChangeTime += t.toolChangeTime; }
    tool = op->tool;
    first = false;
  }
  return total;
}

SetupSheet setupSheet(const Job& j, const Setup& s, const SetupGeometry& g, const TimeSettings& t, const Defaults* defaults) {
  SetupSheet sheet;
  sheet.setup = s.name;
  sheet.program = s.program;
  sheet.comment = s.comment;
  sheet.workOffset = s.workOffset;
  sheet.frame = g.frame;
  sheet.stockLo = g.stock.lo; sheet.stockHi = g.stock.hi;
  sheet.partLo = g.modelLo; sheet.partHi = g.modelHi;
  sheet.stockSize[0] = g.stock.hi.X() - g.stock.lo.X();
  sheet.stockSize[1] = g.stock.hi.Y() - g.stock.lo.Y();
  sheet.stockSize[2] = g.stock.hi.Z() - g.stock.lo.Z();
  sheet.partSize[0] = g.modelHi.X() - g.modelLo.X();
  sheet.partSize[1] = g.modelHi.Y() - g.modelLo.Y();
  sheet.partSize[2] = g.modelHi.Z() - g.modelLo.Z();
  bool anyMotion = false;
  for (const Operation* op : operationsOf(s)) {
    if (op->suppressed) continue;
    SheetOperation row;
    row.id = op->id;
    row.name = op->name;
    row.strategy = op->strategy;
    row.notes = op->notes;
    row.state = op->state;
    const Tool* tool = findTool(j.tools, op->tool);
    FeedRates f;
    PathMeasure pm;
    if (tool) {
      row.toolName = tool->name;
      row.toolNumber = tool->number;
      const CuttingData* preset = presetOf(*tool, op->preset);
      if (preset) { row.spindleSpeed = preset->spindleSpeed; row.coolant = coolantName(preset->coolant); }
      // Where the operation has its own speed, feed, coolant and stock to
      // leave, those are what the sheet shows.
      const StrategyDecl* d = strategyNamed(op->strategy);
      Values v;
      if (d && resolveParams(*d, *op, *tool, defaults, v, nullptr)) {
        if (v.numbers.count("spindleSpeed")) row.spindleSpeed = v.number("spindleSpeed");
        if (v.texts.count("coolant")) row.coolant = v.text("coolant");
        if (v.flag("stockToLeave")) { row.radialStock = v.number("radialStock"); row.axialStock = v.number("axialStock"); }
      }
      if (operationFeeds(j, *op, defaults, f)) {
        row.feedCutting = f.cutting;
        f.rapid = t.rapidFeed;
        f.scale = t.feedScale;
        pm = measure(op->path, f);
      }
    }
    row.feedDistance = pm.feedLength;
    row.rapidDistance = pm.rapidLength;
    row.time = pm.time();
    if (pm.any) {
      row.lowestZ = pm.lo.Z();
      row.highestZ = pm.hi.Z();
      sheet.lowestZ = anyMotion ? std::min(sheet.lowestZ, row.lowestZ) : row.lowestZ;
      anyMotion = true;
    }
    sheet.operations.push_back(row);
    if (!tool) continue;
    SheetTool* line = nullptr;
    for (SheetTool& have : sheet.tools) if (have.id == tool->id) line = &have;
    if (!line) {
      SheetTool made;
      made.id = tool->id;
      made.number = tool->number;
      made.name = tool->name;
      made.type = toolKindName(tool->kind);
      made.holder = tool->hasHolder ? tool->holder.name : std::string();
      made.comment = tool->comment;
      made.diameter = tool->diameter;
      made.cornerRadius = tool->cornerRadius;
      made.fluteLength = tool->fluteLength;
      made.lengthBelowHolder = tool->lengthBelowHolder;
      made.flutes = tool->flutes;
      sheet.tools.push_back(made);
      line = &sheet.tools.back();
    }
    // The lowest of the operations that moved at all: one that has not been
    // generated is not "at height 0".
    if (pm.any) line->lowestZ = line->feedDistance + line->time > 0 ? std::min(line->lowestZ, pm.lo.Z()) : pm.lo.Z();
    ++line->operations;
    line->feedDistance += pm.feedLength;
    line->time += pm.time();
  }
  sheet.time = machiningTime(j, operationIds(s), t, defaults);
  return sheet;
}

}  // namespace fc::cam
