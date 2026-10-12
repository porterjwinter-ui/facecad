// Appearances: what a body or a face looks like. A colour, plain or as glass.
//
// An appearance is a look and nothing else -- it has no weight (that is the
// physical material's business, Materials.hpp) and it is not a step in the
// history. It is kept in the design as a property: "color.<body>" for a
// body, "facecolor.<key hash>" for one face, which wins over its body's. The
// value is the colour ("#d64545"), with "glass:" before it for glass; a
// design from before glass holds plain colours and reads as it did.
#pragma once

#include <QColor>
#include <QString>

#include <string>
#include <vector>

struct Appearance {
  QString name;            // "Red", "Glass Red"; empty for a colour of the user's own
  QColor  colour;          // invalid: none (the body's own look)
  bool    glass = false;   // see-through and glossy, tinted with the colour

  bool valid() const { return colour.isValid(); }

  // As it is kept in the design.
  std::string text() const {
    if (!colour.isValid()) return {};
    return (glass ? std::string("glass:") : std::string()) + colour.name().toStdString();
  }
  static Appearance from(const std::string& text) {
    Appearance a;
    QString t = QString::fromStdString(text).trimmed();
    if (t.startsWith("glass:")) { a.glass = true; t = t.mid(6); }
    a.colour = QColor(t);
    if (!a.colour.isValid()) a.glass = false;
    return a;
  }
  bool operator==(const Appearance& o) const {
    return glass == o.glass && colour.isValid() == o.colour.isValid() && (!colour.isValid() || colour.rgb() == o.colour.rgb());
  }

  // How much of what is behind shows through (0 none, 1 all): clear glass a
  // good deal, dark glass less.
  double transparency() const {
    if (!glass || !colour.isValid()) return 0.0;
    return 0.42 + 0.26 * colour.lightnessF();
  }
};

// The tints: the same ten as plain colours and as glass, in this order.
struct Tint { const char* name; const char* glassName; const char* hex; };
inline const std::vector<Tint>& tints() {
  static const std::vector<Tint> t = {
      {"White", "Clear Glass", "#f2f3f5"},   {"Grey", "Smoked Glass", "#8b95a3"},  {"Black", "Dark Glass", "#2b2d31"},
      {"Red", "Red Glass", "#d64545"},       {"Orange", "Orange Glass", "#e8853a"}, {"Yellow", "Yellow Glass", "#e6c229"},
      {"Green", "Green Glass", "#4caf6a"},   {"Teal", "Teal Glass", "#2fa6a0"},     {"Blue", "Blue Glass", "#3d7fe0"},
      {"Purple", "Purple Glass", "#8b5fd6"},
  };
  return t;
}

// Every appearance on offer: the plain colours, then the glasses.
inline const std::vector<Appearance>& appearances() {
  static const std::vector<Appearance> all = [] {
    std::vector<Appearance> v;
    for (const Tint& t : tints()) v.push_back({t.name, QColor(t.hex), false});
    for (const Tint& t : tints()) v.push_back({t.glassName, QColor(t.hex), true});
    return v;
  }();
  return all;
}

inline const Appearance* appearanceNamed(const QString& name) {
  for (const Appearance& a : appearances()) if (a.name == name) return &a;
  return nullptr;
}

// What to call an appearance that is in a design: its name if it is one of
// the ones on offer, else what it is.
inline QString appearanceLabel(const Appearance& a) {
  if (!a.valid()) return "None";
  for (const Appearance& known : appearances()) if (known == a) return known.name;
  return (a.glass ? QString("Glass ") : QString("Colour ")) + a.colour.name();
}
