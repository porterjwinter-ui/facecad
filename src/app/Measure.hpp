// Contextual measurement.
//
// The tool reports WHAT IT DECIDED TO MEASURE alongside the number --
// "Distance (plane to plane): 40.000 mm" rather than a bare 40. A measurement
// whose interpretation is invisible is one the user cannot check, and picking
// two faces can reasonably mean several things.
#pragma once

#include <QString>
#include <TopoDS_Shape.hxx>
#include <vector>

struct Measurement {
  QString kind;          // what was measured
  QString text;          // formatted result, units included
  double  value = 0;     // primary number, for tests
  bool    ok = false;
  // Between two shapes: the closest points, for the line drawn on the canvas.
  bool    hasLine = false;
  double  ax = 0, ay = 0, az = 0, bx = 0, by = 0, bz = 0;
};

// Measure whatever the given shapes imply. One shape reports its own property
// (area, length, radius); two report a relationship (distance, angle).
Measurement measureShapes(const std::vector<TopoDS_Shape>& shapes);
