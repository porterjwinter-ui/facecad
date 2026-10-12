// Shorthand for declaring a command's inputs.
//
// Without these every Def would carry six lines of struct initialisation per
// field and the command tables would be unreadable -- which matters, because
// the tables ARE the specification of what the app can do.
#pragma once

#include <algorithm>
#include <functional>
#include <vector>

#include "../CommandRegistry.hpp"

namespace cmd {

// A coordinate. Zero is valid.
inline Input pos(const QString& id, const QString& label, double d) {
  Input i; i.id = id; i.label = label; i.kind = Kind::Position; i.number = d;
  return i;
}
// A displacement. Zero means nothing would happen, and is refused.
inline Input dist(const QString& id, const QString& label, double d) {
  Input i; i.id = id; i.label = label; i.kind = Kind::Distance; i.number = d;
  return i;
}
inline Input len(const QString& id, const QString& label, double d) {
  Input i; i.id = id; i.label = label; i.kind = Kind::Length; i.number = d;
  return i;
}
// Degrees in the dialog, radians in the kernel. Declared once, here, so no
// command has to remember which side of that line it is on.
inline Input ang(const QString& id, const QString& label, double deg) {
  Input i; i.id = id; i.label = label; i.kind = Kind::Angle; i.number = deg;
  return i;
}
inline Input num(const QString& id, const QString& label, int n) {
  Input i; i.id = id; i.label = label; i.kind = Kind::Count; i.number = n;
  return i;
}
// A plain number with no unit: a scale factor.
inline Input ratio(const QString& id, const QString& label, double d) {
  Input i; i.id = id; i.label = label; i.kind = Kind::Ratio; i.number = d;
  return i;
}
inline Input yesno(const QString& id, const QString& label, bool on) {
  Input i; i.id = id; i.label = label; i.kind = Kind::Bool; i.flag = on;
  return i;
}
inline Input choice(const QString& id, const QString& label, QStringList opts,
                    const QString& dflt = {}) {
  Input i; i.id = id; i.label = label; i.kind = Kind::Enum;
  i.options = std::move(opts); i.text = dflt;
  return i;
}
inline Input sel(const QString& id, const QString& label, Accepts a,
                 int minN = 1, int maxN = 1) {
  Input i; i.id = id; i.label = label; i.kind = Kind::Selection;
  i.accepts = a; i.minCount = minN; i.maxCount = maxN;
  return i;
}
inline Input text(const QString& id, const QString& label, const QString& d = {}) {
  Input i; i.id = id; i.label = label; i.kind = Kind::Text; i.text = d;
  return i;
}

// An input that starts at a value worked out from the picks (Input::suggest).
inline Input fitted(Input i, std::function<bool(const fc::Document&, const fc::Body&, const Args&, double&)> f) {
  i.suggest = std::move(f);
  return i;
}
// An input shown only while `f` holds for the rest of the inputs.
inline Input when(Input i, std::function<bool(const Args&)> f) { i.when = std::move(f); return i; }
// Kept, and never shown (Input::hidden).
inline Input hidden(Input i) { i.hidden = true; i.when = [](const Args&) { return false; }; return i; }
// Always on the card (Input::main).
inline Input shown(Input i) { i.main = true; return i; }
// Shown while the choice `id` is one of `options` (indices).
inline std::function<bool(const Args&)> choiceIs(const QString& id, std::initializer_list<int> options) {
  std::vector<int> o(options);
  return [id, o](const Args& a) { return std::find(o.begin(), o.end(), a.choice(id)) != o.end(); };
}
inline std::function<bool(const Args&)> flagIs(const QString& id, bool on = true) {
  return [id, on](const Args& a) { return a.flag(id) == on; };
}

// The boolean every solid-producing command offers. The option order matches
// Document's `op` argument exactly, so no command ever translates between them
// -- which is where an off-by-one turns Join into Cut.
inline Input operation() {
  return choice("op", "Operation", {"New Body", "Join", "Cut", "Intersect"}, "Join");
}

inline void reg(Def d) { Registry::instance().add(std::move(d)); }

}  // namespace cmd
