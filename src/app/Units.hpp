// The design's length unit, as the UI shows it. Everything is stored in mm;
// a value is converted only on its way to or from a person.
#pragma once
#include "Sketch.hpp"

#include <QString>

namespace units {

inline double scale() { return fc::sketch::lengthUnit(); }
inline QString name() {
  const double k = scale();
  if (k == 10.0) return "cm";
  if (k == 1000.0) return "m";
  if (k == 25.4) return "in";
  if (k == 304.8) return "ft";
  return "mm";
}
inline QString suffix() { return " " + name(); }
// mm -> design units, and back.
inline double show(double mm) { return mm / scale(); }
inline double take(double v) { return v * scale(); }
// Decimal places worth showing: a hundredth of a mm, a thousandth of an inch.
inline int places() { const double k = scale(); return k >= 25 ? 4 : k >= 10 ? 3 : 2; }
inline QString len(double mm, int decimals = -1) {
  return QString::number(show(mm), 'f', decimals < 0 ? places() : decimals) + suffix();
}
inline QString area(double mm2) { return QString::number(mm2 / (scale() * scale()), 'f', places()) + suffix() + QChar(0x00B2); }
inline QString volume(double mm3) {
  const double k = scale();
  return QString::number(mm3 / (k * k * k), 'f', places()) + suffix() + QChar(0x00B3);
}

}  // namespace units
