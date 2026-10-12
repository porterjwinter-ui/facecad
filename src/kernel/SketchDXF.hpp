// Sketches to and from DXF, and the joining every imported drawing needs.
#pragma once

#include "Sketch.hpp"

#include <string>
#include <vector>

namespace fc {

// R12 DXF of a sketch, in mm. Construction geometry goes on its own layer;
// curves the format has no plain entity for are written as line runs.
bool exportSketchDXF(const sketch::Sketch& s, const std::string& path, std::string* error = nullptr);

struct DrawingImport {
  bool        ok = false;
  std::string error;
  int         entities = 0;
  int         joined = 0;       // coincidences added where ends met
  int         skipped = 0;      // entities of kinds that were not understood
};

// Adds a DXF's drawing to the sketch, scaled to mm from the file's units and
// moved by (dx, dy). Ends that meet are made coincident, so closed shapes in
// the file are closed profiles in the sketch.
DrawingImport importDXF(sketch::Sketch& s, const std::string& path, double dx = 0, double dy = 0);

// Coincident constraints between the ends of `added` that lie on each other
// (and on existing ends of the sketch). Returns how many were made.
int joinEnds(sketch::Sketch& s, const std::vector<sketch::EntityId>& added, double tol);

}  // namespace fc
