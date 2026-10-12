// ISO metric coarse threads and the holes that go with them: tap drills
// (ISO 2306), clearance holes (ISO 273, close / normal / loose), socket head
// counterbores (ISO 4762) and countersunk head seats (ISO 10642, 90 degrees).
#pragma once

#include <QString>
#include <QStringList>
#include <array>

namespace iso {

struct Size {
  const char* name;
  double d, pitch, tap, close, normal, loose, cboreD, cboreDepth, csinkD;
};

inline const std::array<Size, 12>& sizes() {
  static const std::array<Size, 12> s = {{
      {"M2", 2, 0.4, 1.6, 2.2, 2.4, 2.6, 4.3, 2.0, 4.4},
      {"M2.5", 2.5, 0.45, 2.05, 2.7, 2.9, 3.1, 5.0, 2.5, 5.5},
      {"M3", 3, 0.5, 2.5, 3.2, 3.4, 3.6, 6.5, 3.0, 6.7},
      {"M4", 4, 0.7, 3.3, 4.3, 4.5, 4.8, 8.0, 4.0, 9.0},
      {"M5", 5, 0.8, 4.2, 5.3, 5.5, 5.8, 9.5, 5.0, 11.2},
      {"M6", 6, 1.0, 5.0, 6.4, 6.6, 7.0, 11.0, 6.0, 13.4},
      {"M8", 8, 1.25, 6.8, 8.4, 9.0, 10.0, 14.5, 8.0, 17.9},
      {"M10", 10, 1.5, 8.5, 10.5, 11.0, 12.0, 17.5, 10.0, 22.4},
      {"M12", 12, 1.75, 10.2, 13.0, 13.5, 14.5, 19.5, 12.0, 26.9},
      {"M16", 16, 2.0, 14.0, 17.0, 17.5, 18.5, 25.5, 16.0, 33.6},
      {"M20", 20, 2.5, 17.5, 21.0, 22.0, 24.0, 31.5, 20.0, 40.3},
      {"M24", 24, 3.0, 21.0, 25.0, 26.0, 28.0, 37.5, 24.0, 47.0},
  }};
  return s;
}

inline QStringList names(const QString& first) {
  QStringList out{first};
  for (const auto& s : sizes()) out << s.name;
  return out;
}

// The size whose nominal diameter (external) or tap drill (internal) is
// nearest `d`.
inline const Size& nearest(double d, bool internal) {
  const Size* best = &sizes()[0];
  for (const auto& s : sizes())
    if (std::abs((internal ? s.tap : s.d) - d) < std::abs((internal ? best->tap : best->d) - d)) best = &s;
  return *best;
}

}  // namespace iso
