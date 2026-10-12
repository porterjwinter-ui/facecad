#pragma once
#include "SketchDXF.hpp"
#include "SketchShape.hpp"

#include <QString>

// An SVG's outlines into a sketch: paths (lines, Beziers, arcs), rects,
// circles, ellipses, lines, polylines and polygons, through their
// transforms, at the drawing's real size (96 px to the inch unless the file
// gives mm), y up. Ends that meet are joined.
fc::DrawingImport importSVG(fc::sketch::Sketch& s, const QString& path, double dx = 0, double dy = 0);
