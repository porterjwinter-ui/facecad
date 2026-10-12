// SVG path data, parsed into a QPainterPath.
//
// The Qt this app builds against has no QtSvg, so an icon cannot simply be an
// .svg file on disk. What an icon needs from SVG is small, though: the path
// mini-language of the `d` attribute. Parsing that -- and nothing else of SVG
// -- lets icons be authored as data on a pixel grid in any vector editor and
// rendered here, crisp at any size and any device pixel ratio, instead of
// being written as imperative QPainter code one icon at a time.
#pragma once

#include <QPainterPath>
#include <QString>

namespace pathdata {

// Parse the `d` attribute of an SVG <path>. Supports every command of the
// path grammar -- M L H V C S Q T A Z, absolute and relative, with implicit
// repetition and the compact number forms real exporters emit ("1.5.5",
// "-1-2", arc flags run together). `ok`, when given, reports whether the whole
// string parsed; a malformed string yields the path up to the error.
QPainterPath parse(const QString& d, bool* ok = nullptr);

}  // namespace pathdata
