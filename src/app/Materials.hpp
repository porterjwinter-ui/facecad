// Physical materials: a density for mass properties and a colour for the
// body's appearance when it has no colour of its own.
#pragma once

#include <QColor>
#include <QString>
#include <vector>

struct Material {
  QString name;
  double  density;       // g/cm^3
  QColor  colour;
};

inline const std::vector<Material>& materials() {
  static const std::vector<Material> m = {
      {"Steel", 7.85, QColor("#8a9099")},          {"Stainless Steel", 8.00, QColor("#b4b9c0")},
      {"Aluminum", 2.70, QColor("#c9cdd3")},       {"Copper", 8.96, QColor("#b87333")},
      {"Brass", 8.50, QColor("#c9a227")},          {"Bronze", 8.80, QColor("#a97142")},
      {"Titanium", 4.51, QColor("#9a9a96")},       {"Cast Iron", 7.20, QColor("#5d6166")},
      {"ABS Plastic", 1.05, QColor("#ece8dc")},    {"PLA", 1.24, QColor("#f2f2f2")},
      {"PETG", 1.27, QColor("#cfe3f0")},           {"Nylon", 1.14, QColor("#efe9d6")},
      {"Polycarbonate", 1.20, QColor("#d9e6ef")},  {"Acrylic", 1.18, QColor("#d6eef5")},
      {"Rubber", 1.10, QColor("#2b2b2b")},         {"Oak", 0.75, QColor("#a0763d")},
      {"Pine", 0.50, QColor("#d8b47a")},           {"Glass", 2.50, QColor("#bfe0e6")},
      {"Concrete", 2.40, QColor("#a7a49b")},       {"Gold", 19.30, QColor("#d4af37")},
  };
  return m;
}

inline const Material* materialNamed(const QString& n) {
  for (const auto& m : materials()) if (m.name == n) return &m;
  return nullptr;
}
