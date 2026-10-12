// The command line: what is typed into the search card (Space).
//
//     <command> [value | option] ...
//
//     box 40 30 20        chamfer2 3 1        extrude 12 cut
//     fillet 3            hole 5 10           extrude to face sym cut
//
// A COMMAND is one word: what it is called, in small letters with no spaces
// ("deleteface"). Where one operation has several forms, the plain word is
// the first and a digit picks the others -- "chamfer", "chamfer2", "chamfer3"
// -- and so with the separate commands that are forms of one thing: "arc",
// "arc2", "plane", "plane2" ... The list under the line shows each with two
// words at most on which form it is, and the names of its values.
//
// The VALUES are numbers separated by spaces. They fill the command's number
// fields in the order its card lists them, each as it is reached (a field
// that shows only for some choice counts only once that choice is made), and
// under the line each is shown by name, with the next one that a number would
// go to shown waiting. A known name ("thickness") will do for any number, and
// ties the value to it. An OPTION is a choice of one of the command's lists,
// by its name or the start of it, and may come anywhere among the values.
//
// Nothing is guessed: a word that is none of those, or a number more than the
// command has fields for, is shown in the error colour and the line does not
// run. Enter runs the command on what is selected through its card -- which
// stays open, asking, when something is still missing. A sketch tool takes
// clicks, not numbers: typed while a sketch is open, it is armed.
//
// All of it is read off the commands' own declarations (cmd::Def): a command
// added there can be typed here with no more said.
#include "MainWindow.hpp"

#include "Assist.hpp"
#include "CommandPanel.hpp"
#include "Names.hpp"
#include "SketchSession.hpp"
#include "Units.hpp"
#include "Viewport.hpp"

#include <QAction>
#include <QHash>
#include <QRegularExpression>
#include <QSet>

#include <cmath>

namespace {

bool numeric(cmd::Kind k) {
  return k == cmd::Kind::Position || k == cmd::Kind::Distance || k == cmd::Kind::Length ||
         k == cmd::Kind::Angle || k == cmd::Kind::Count || k == cmd::Kind::Ratio;
}
bool isLength(cmd::Kind k) {
  return k == cmd::Kind::Position || k == cmd::Kind::Distance || k == cmd::Kind::Length;
}

// A name as it is typed: its letters and digits, small, run together.
QString squeezed(const QString& name) {
  QString out;
  for (const QChar c : name) if (c.isLetterOrNumber()) out += c.toLower();
  return out;
}

// A number as a field shows it.
QString plain(double v) { return QString::number(v, 'g', 10); }

// A command's inputs as its card opens on them.
cmd::Args opening(const cmd::Def& d) {
  cmd::Args a;
  for (const cmd::Input& in : d.inputs) {
    if (in.kind == cmd::Kind::Enum) a.setChoice(in.id, in.text.isEmpty() ? 0 : std::max(0, int(in.options.indexOf(in.text))));
    else if (in.kind == cmd::Kind::Bool) a.setFlag(in.id, in.flag);
    else if (numeric(in.kind)) a.setNumber(in.id, in.kind == cmd::Kind::Angle ? in.number * M_PI / 180.0 : in.number);
  }
  return a;
}

// The list of a command that says which FORM of it is made: the one its card
// calls "Type". Null when it has one form.
const cmd::Input* formsOf(const cmd::Def& d) {
  for (const cmd::Input& in : d.inputs)
    if (in.kind == cmd::Kind::Enum && !in.hidden && in.label == "Type" && in.options.size() > 1) return &in;
  return nullptr;
}

// Two words at most on a form: said here for the ones whose own name is
// longer, and otherwise the first two words of that name.
QString briefOf(const cmd::Def& d, const cmd::Input& forms, int index) {
  static const QHash<QString, QStringList> said = {
      {"modify.chamfer", {"equal", "two lengths", "length angle"}},
      {"modify.fillet", {"constant", "chord", "variable", "full round"}},
      {"modify.move", {"free", "translate", "rotate", "point point"}},
  };
  if (const auto it = said.find(d.id); it != said.end() && index < it->size()) return it->at(index);
  return forms.options.value(index).toLower().split(' ', Qt::SkipEmptyParts).mid(0, 2).join(' ');
}

// Separate commands that are forms of one thing, in the order their digits
// go: "arc", "arc2", "arc3". By the names the commands are known by; a place
// keeps its digit whether or not the others are there.
struct Family {
  const char* word;
  bool sketch;                                        // tools of an open sketch
  std::vector<std::pair<const char*, const char*>> of;     // the command, and two words on it
};
const std::vector<Family>& families() {
  static const std::vector<Family> all = {
      {"line", true, {{"Line", "2 points"}, {"Midpoint Line", "midpoint"}}},
      {"rectangle", true, {{"2-Point Rectangle", "2 points"}, {"Center Rectangle", "centre"}, {"3-Point Rectangle", "3 points"}}},
      {"circle", true, {{"Center Diameter Circle", "centre"}, {"2-Point Circle", "2 points"}, {"3-Point Circle", "3 points"},
                        {"2-Tangent Circle", "2 tangents"}, {"3-Tangent Circle", "3 tangents"}}},
      {"arc", true, {{"3-Point Arc", "3 points"}, {"Center Point Arc", "centre"}, {"Tangent Arc", "tangent"}}},
      {"polygon", true, {{"Polygon Inscribed", "inscribed"}, {"Polygon Circumscribed", "circumscribed"}, {"Edge Polygon", "edge"}}},
      {"slot", true, {{"Slot Center to Center", "centres"}, {"Slot Overall", "overall"}, {"Center Point Slot", "centre point"},
                      {"3-Point Arc Slot", "arc"}, {"Center Point Arc Slot", "centre arc"}}},
      {"spline", true, {{"Fit Point Spline", "fit points"}, {"Control Point Spline", "control points"}}},
      {"chamfer", true, {{"Sketch Chamfer", "equal"}, {"Chamfer: Two Distances", "two lengths"},
                         {"Chamfer: Distance and Angle...", "length angle"}}},
      {"plane", false, {{"Offset Plane", "offset"}, {"Plane at Angle", "angle"}, {"Midplane", "middle"}, {"Tangent Plane", "tangent"},
                        {"Plane Tangent to Face at Point", "tangent point"}, {"Plane Through Three Points", "3 points"},
                        {"Plane Through Two Edges", "2 edges"}, {"Plane Along Path", "path"}}},
      {"axis", false, {{"Construction Axis", "2 points"}, {"Axis Through Cylinder/Cone/Torus", "cylinder"},
                       {"Axis Through Edge", "edge"}, {"Axis Through Two Planes", "2 planes"},
                       {"Axis Perpendicular to Face at Point", "normal"}}},
      {"point", false, {{"Construction Point", "vertex"}, {"Point Through Two Edges", "2 edges"},
                        {"Point Through Three Planes", "3 planes"}, {"Point at Edge and Plane", "edge plane"},
                        {"Point Along Path", "path"}}},
      {"pattern", false, {{"Rectangular Pattern", "grid"}, {"Circular Pattern", "circular"}, {"Pattern on Path", "path"}}},
  };
  return all;
}

// Other words for a command: what it used to be called, and the short ones.
QString aliasOf(const QString& word) {
  static const QHash<QString, QString> other = {
      {"round", "fillet"}, {"bevel", "chamfer"}, {"hollow", "shell"}, {"rect", "rectangle"}, {"cyl", "cylinder"},
      {"dim", "dimension"}, {"grid", "pattern"},
  };
  // (A digit after an old word goes with it: "bevel2" is "chamfer2".)
  int digits = 0;
  while (digits < word.size() && word[word.size() - 1 - digits].isDigit()) ++digits;
  const QString base = word.left(word.size() - digits);
  const auto it = other.find(base);
  return it == other.end() ? QString() : it.value() + word.right(digits);
}

// Something that can be typed: a command, or one form of one.
struct Entry {
  QString word, brief;
  QAction* action = nullptr;
  const cmd::Def* def = nullptr;     // run through its card; null: the action is simply triggered
  QString formId;                    // the list that says which form, and
  int     form = -1;                 // the place in it this word stands for
  bool    numbered = false;          // not the first of its forms
};

// Everything that can be typed now, in a steady order.
std::vector<Entry> entries(const std::vector<QAction*>& actions, const QSet<QAction*>& tools, bool sketching,
                           const QString& workspace) {
  // The command an action runs, when it is one with a card.
  // (Of two actions of one name -- a command, and a sketch tool called the
  // same -- the first made is the command's.)
  QHash<QString, const QAction*> firstNamed;
  for (const QAction* a : actions) if (a && !firstNamed.contains(a->objectName())) firstNamed.insert(a->objectName(), a);
  auto defOf = [&](const QAction* a) {
    const cmd::Def* best = nullptr;
    if (firstNamed.value(a->objectName()) != a) return best;
    for (const cmd::Def& d : cmd::Registry::instance().all()) {
      if (d.name != a->objectName() || !d.build) continue;
      if (!best || d.where.tab == workspace) best = &d;
    }
    return best;
  };
  // (What belongs to a sketch, by the families: not offered outside one.)
  QSet<QString> sketchOnly;
  for (const Family& f : families())
    if (f.sketch) for (const auto& m : f.of) sketchOnly.insert(QString::fromLatin1(m.first));
  struct Have { QAction* action; const cmd::Def* def; };
  std::vector<std::pair<QString, Have>> named;        // by word, the one that answers to it
  auto usable = [&](QAction* a, const cmd::Def* d) {
    if (!a || !a->isEnabled() || a->text().isEmpty() || a->objectName() == "Find Command") return false;
    // A command with a card cannot be run in a sketch; a sketch tool only there.
    if (sketching && d) return false;
    if (!sketching && (tools.contains(a) || (!d && sketchOnly.contains(a->objectName())))) return false;
    return true;
  };
  for (QAction* a : actions) {
    const cmd::Def* d = a ? defOf(a) : nullptr;
    if (!usable(a, d)) continue;
    const QString word = squeezed(a->text());
    if (word.isEmpty()) continue;
    auto it = std::find_if(named.begin(), named.end(), [&](const auto& n) { return n.first == word; });
    if (it == named.end()) named.push_back({word, {a, d}});
    // Two commands of one name: the one of the workspace that is up.
    else if (d && d->where.tab == workspace && !(it->second.def && it->second.def->where.tab == workspace)) it->second = {a, d};
  }
  std::vector<Entry> out;
  QSet<QString> taken;
  // The families first: their words are theirs.
  for (const Family& f : families()) {
    if (f.sketch != sketching) continue;
    int place = 0;
    for (const auto& [name, brief] : f.of) {
      ++place;
      QAction* found = nullptr;
      const cmd::Def* d = nullptr;
      for (QAction* a : actions)
        if (a && a->objectName() == QLatin1String(name) && usable(a, defOf(a))) { found = a; d = defOf(a); break; }
      if (!found) continue;
      Entry e;
      e.word = QString::fromLatin1(f.word) + (place > 1 ? QString::number(place) : QString());
      e.brief = QString::fromLatin1(brief);
      e.action = found;
      e.def = d;
      e.numbered = place > 1;
      taken.insert(e.word);
      out.push_back(e);
    }
  }
  for (const auto& [word, have] : named) {
    const cmd::Input* forms = have.def ? formsOf(*have.def) : nullptr;
    const int n = forms ? int(forms->options.size()) : 1;
    for (int i = 0; i < n; ++i) {
      Entry e;
      e.word = word + (i > 0 ? QString::number(i + 1) : QString());
      if (taken.contains(e.word)) continue;
      e.action = have.action;
      e.def = have.def;
      if (forms) { e.formId = forms->id; e.form = i; e.brief = briefOf(*have.def, *forms, i); }
      e.numbered = i > 0;
      taken.insert(e.word);
      out.push_back(e);
    }
  }
  return out;
}

// The values of a command with this entry's form chosen.
cmd::Args argsOf(const Entry& e) {
  cmd::Args a = opening(*e.def);
  if (e.form >= 0) {
    a.setChoice(e.formId, e.form);
    if (e.def->sync) e.def->sync(a, e.formId);
  }
  return a;
}

// The names of a command's numbers, in the order they are typed.
QString valueNames(const Entry& e) {
  if (!e.def) return QString();
  const cmd::Args a = argsOf(e);
  QStringList names;
  for (const cmd::Input& in : e.def->inputs)
    if (numeric(in.kind) && !in.hidden && (!in.when || in.when(a))) names << in.label.toLower();
  return names.join("   ");
}

// The entries a few letters find, best first: the word itself, words that
// start with them, then names with them in.
std::vector<const Entry*> found(const std::vector<Entry>& all, const QString& typed) {
  const QString t = typed.trimmed(), q = squeezed(t);
  const QString other = aliasOf(q);
  std::vector<std::pair<int, const Entry*>> hits;
  for (const Entry& e : all) {
    int rank = -1;
    const QString name = e.action->text();
    if (t.isEmpty()) rank = !e.numbered && !e.action->shortcut().isEmpty() ? 0 : -1;    // nothing typed: the ones with a key
    else if (q.isEmpty()) rank = -1;
    else if (e.word == q || e.word == other) rank = 0;
    else if (e.word.startsWith(q)) rank = 1;
    else if (e.numbered) rank = -1;
    else if (name.contains(" " + t, Qt::CaseInsensitive) || name.contains("-" + t, Qt::CaseInsensitive)) rank = 2;
    else if (name.contains(t, Qt::CaseInsensitive)) rank = 3;
    if (rank >= 0) hits.emplace_back(rank, &e);
  }
  // Letters from the middle of a word only when nothing starts with them.
  if (std::any_of(hits.begin(), hits.end(), [](const auto& h) { return h.first < 3; }))
    hits.erase(std::remove_if(hits.begin(), hits.end(), [](const auto& h) { return h.first == 3; }), hits.end());
  std::stable_sort(hits.begin(), hits.end(), [](const auto& x, const auto& y) {
    if (x.first != y.first) return x.first < y.first;
    return x.second->word.size() < y.second->word.size();
  });
  std::vector<const Entry*> out;
  for (const auto& [rank, e] : hits) {
    // (One command under two words -- "arc" and "3pointarc" -- is listed once.)
    const bool twice = std::any_of(out.begin(), out.end(), [&](const Entry* o) { return o->action == e->action && o->form == e->form; });
    if (!twice) out.push_back(e);
  }
  return out;
}

struct Parsed {
  Entry entry;
  // What the words after the command came to, in the order typed.
  struct Op {
    enum Kind { Value, Choice, Flag, Unknown } kind = Unknown;
    QString id, label, text, shown;      // the input; a value as it goes in the field, and as it is said
    int     index = 0;                   // a choice
  };
  std::vector<Op> ops;
  bool words = false;                    // there were any
  cmd::Args args;                        // the card's values with all of that applied
  QSet<QString> filled;                  // the numbers given
  bool ok() const {
    for (const Op& o : ops) if (o.kind == Op::Unknown) return false;
    return true;
  }
};

// The next number field a value would go to: the first on the card, as the
// values stand, that has not been given one.
const cmd::Input* nextNumber(const Parsed& p) {
  if (!p.entry.def) return nullptr;
  for (const cmd::Input& in : p.entry.def->inputs)
    if (numeric(in.kind) && !in.hidden && !p.filled.contains(in.id) && (!in.when || in.when(p.args))) return &in;
  return nullptr;
}

QString unitOf(const cmd::Input& in) {
  return in.kind == cmd::Kind::Angle ? QString::fromUtf8("°") : isLength(in.kind) ? units::suffix() : QString();
}

bool parse(const std::vector<Entry>& all, const fc::Document& doc, const QString& text, Parsed& p) {
  const QStringList words = text.simplified().split(' ', Qt::SkipEmptyParts);
  if (words.isEmpty()) return false;
  // The command: its word, another word for it, or the first that the
  // letters find (what Enter on them alone would run).
  const std::vector<const Entry*> hits = found(all, words[0]);
  if (hits.empty()) return false;
  p.entry = *hits.front();
  p.words = words.size() > 1;
  if (!p.entry.def) {
    // Not a command with values: whatever follows it is not understood.
    for (int i = 1; i < words.size(); ++i) p.ops.push_back({Parsed::Op::Unknown, QString(), words[i], QString(), "?", 0});
    return true;
  }
  p.args = argsOf(p.entry);
  static const QRegularExpression number(QStringLiteral("^([-+]?(?:\\d+\\.?\\d*|\\.\\d+))(mm|cm|m|in|ft|deg|°)?$"),
                                         QRegularExpression::CaseInsensitiveOption);
  QStringList chosen;
  if (!p.entry.formId.isEmpty()) chosen << p.entry.formId;
  for (int i = 1; i < words.size();) {
    const auto m = number.match(words[i]);
    const auto known = doc.variables().find(words[i].toStdString());
    if (m.hasMatch() || known != doc.variables().end()) {
      // A value: for the next number field.
      const cmd::Input* in = nextNumber(p);
      const QString unit = m.hasMatch() ? m.captured(2).toLower() : QString();
      const bool degrees = unit == "deg" || unit == QString::fromUtf8("°");
      Parsed::Op op;
      op.text = words[i];
      if (!in) {
        op.label = words[i];
        op.shown = "extra";
      } else if (!unit.isEmpty() && (degrees != (in->kind == cmd::Kind::Angle) || (!degrees && !isLength(in->kind)))) {
        op.label = in->label;
        op.shown = words[i] + " ?";
      } else {
        op.kind = Parsed::Op::Value;
        op.id = in->id;
        op.label = in->label;
        double v = m.hasMatch() ? m.captured(1).toDouble() : known->second;
        if (m.hasMatch()) {
          op.text = m.captured(1);
          // A length with its unit said is that length, whatever the design is drawn in.
          if (!unit.isEmpty() && !degrees) {
            v *= fc::Document::unitScale(unit.toStdString());
            op.text = plain(units::show(v));
          } else if (isLength(in->kind)) {
            v = units::take(v);
          }
          op.shown = op.text + unitOf(*in);
        } else {
          op.shown = words[i];
        }
        p.args.setNumber(in->id, in->kind == cmd::Kind::Angle && m.hasMatch() ? v * M_PI / 180.0 : v);
        p.filled.insert(in->id);
      }
      p.ops.push_back(op);
      ++i;
      continue;
    }
    // An option: the longest run of words that is a choice of a list not yet
    // given one (its whole name, or the start of it), or a tick box.
    bool took = false;
    for (int n = std::min(4, int(words.size()) - i); n >= 1 && !took; --n) {
      const QString phrase = words.mid(i, n).join(' ');
      for (int pass = 0; pass < 2 && !took; ++pass) {          // the whole name first, then its start
        auto fits = [&](const QString& name) {
          return pass == 0 ? name.compare(phrase, Qt::CaseInsensitive) == 0
                           : phrase.size() >= 3 && name.startsWith(phrase, Qt::CaseInsensitive);
        };
        for (const cmd::Input& in : p.entry.def->inputs) {
          if (took || in.hidden || chosen.contains(in.id)) continue;
          Parsed::Op op;
          op.id = in.id;
          if (in.kind == cmd::Kind::Bool && fits(in.label)) {
            op.kind = Parsed::Op::Flag;
            op.label = in.label;
            op.shown = "on";
            p.args.setFlag(in.id, true);
          } else if (in.kind == cmd::Kind::Enum) {
            int index = -1;
            for (int o = 0; o < in.options.size() && index < 0; ++o) if (fits(in.options[o])) index = o;
            for (const QString& other : in.also)
              if (index < 0 && fits(other.section('=', 0, 0))) index = int(in.options.indexOf(other.section('=', 1)));
            if (index < 0) continue;
            op.kind = Parsed::Op::Choice;
            op.label = in.label == "Operation" ? QString("Result") : in.label;
            op.shown = in.options[index];
            op.index = index;
            p.args.setChoice(in.id, index);
            if (p.entry.def->sync) p.entry.def->sync(p.args, in.id);
          } else {
            continue;
          }
          p.ops.push_back(op);
          chosen << in.id;
          took = true;
          i += n;
        }
      }
    }
    if (!took) { p.ops.push_back({Parsed::Op::Unknown, QString(), words[i], QString(), "?", 0}); ++i; }
  }
  return true;
}

}  // namespace

static std::vector<Entry> entriesNow(const std::vector<QAction*>& actions,
                                     const std::vector<std::pair<SketchTool, QAction*>>& tools, bool sketching,
                                     const QString& workspace) {
  QSet<QAction*> set;
  for (const auto& t : tools) set.insert(t.second);
  return entries(actions, set, sketching, workspace);
}

std::vector<CommandSearch::Hit> MainWindow::findLine(const QString& typed) const {
  const std::vector<Entry> all = entriesNow(myActions, myToolActions, mySketch->active(), workspace());
  std::vector<CommandSearch::Hit> out;
  for (const Entry* e : found(all, typed)) {
    if (out.size() >= 8) break;
    CommandSearch::Hit h;
    h.word = e->word;
    h.brief = e->brief;
    h.args = valueNames(*e);
    // (Nothing typed: the ones with a key, and the key.)
    if (typed.trimmed().isEmpty()) h.args = e->action->shortcut().toString(QKeySequence::NativeText);
    h.name = e->action->text();
    h.action = e->action;
    out.push_back(h);
  }
  return out;
}

CommandSearch::Line MainWindow::readLine(const QString& text) const {
  CommandSearch::Line line;
  // (One word is a search: the list of what it finds.)
  if (text.simplified().count(' ') < 1) return line;
  const std::vector<Entry> all = entriesNow(myActions, myToolActions, mySketch->active(), workspace());
  Parsed p;
  if (!parse(all, myDoc, text, p)) {
    line.rows.push_back({text.simplified().section(' ', 0, 0), "?", true, false});
    return line;
  }
  line.rows.push_back({"Command", p.entry.action->text(), false, false});
  if (!p.entry.brief.isEmpty()) line.rows.push_back({"Type", p.entry.brief, false, false});
  for (const Parsed::Op& o : p.ops)
    line.rows.push_back({o.kind == Parsed::Op::Unknown && o.label.isEmpty() ? o.text : o.label, o.shown, o.kind == Parsed::Op::Unknown, false});
  // The number field the next value would go to, waiting: its name, and
  // what it stands at.
  if (const cmd::Input* next = nextNumber(p))
    line.rows.push_back({next->label, plain(isLength(next->kind) ? units::show(next->number) : next->number) + unitOf(*next), false, true});

  // What it would be run on: what is selected, in the rows that take it --
  // and what it needs that is not there.
  if (const cmd::Def* def = p.entry.def) {
    const cmd::Args first = opening(*def);
    std::vector<int> have(def->inputs.size(), 0);
    for (const auto& k : myViewport->selectionKeys())
      for (std::size_t i = 0; i < def->inputs.size(); ++i) {
        const cmd::Input& in = def->inputs[i];
        if (in.kind != cmd::Kind::Selection || (in.when && !in.when(first)) || !myPanel->takes(in, k)) continue;
        if (in.maxCount > 0 && have[i] >= in.maxCount) continue;
        ++have[i];
        break;
      }
    for (std::size_t i = 0; i < def->inputs.size(); ++i) {
      const cmd::Input& in = def->inputs[i];
      if (in.kind != cmd::Kind::Selection || in.hidden) continue;
      if (in.when && !in.when(p.args)) continue;
      // Needed: by its own count, or because a word of the line called for it.
      const int need = in.minCount >= 1 && !in.optional ? in.minCount : (in.when && !in.when(first)) ? 1 : 0;
      if (have[i] < need) line.rows.push_back({in.label, "pick it", true, false});
      else if (have[i] > 0) line.rows.push_back({in.label, QString("%1 picked").arg(have[i]), false, false});
    }
  }
  line.ok = p.ok();
  return line;
}

bool MainWindow::runLine(const QString& text) {
  const std::vector<Entry> all = entriesNow(myActions, myToolActions, mySketch->active(), workspace());
  Parsed p;
  if (!parse(all, myDoc, text, p) || !p.ok()) return false;
  // A sketch tool is armed, anything else without a card simply done.
  if (!p.entry.def) { p.entry.action->trigger(); return true; }
  runCommand(p.entry.def->id);
  if (!myPanel->running()) return false;
  if (p.entry.form >= 0) myPanel->setChoice(p.entry.formId, p.entry.form);
  for (const Parsed::Op& o : p.ops) {
    if (o.kind == Parsed::Op::Flag) myPanel->setFlag(o.id, true);
    else if (o.kind == Parsed::Op::Choice) myPanel->setChoice(o.id, o.index);
    else if (o.kind == Parsed::Op::Value) myPanel->setText(o.id, o.text);
  }
  myPanel->flush();
  // The word alone opens the card, as it always did. With values, and
  // everything it needs there, it is done; otherwise the card stays, asking.
  if (p.words && myPanel->previewOk()) myPanel->accept();
  return true;
}
