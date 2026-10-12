// The drawing kit the icons are built from, for icons declared outside
// Icons.cpp.
//
// Fusion's icons are one semantic language -- grey is what already exists,
// cyan-blue is what the command makes, green is an input, orange is
// construction output, red is a constraint -- and an icon drawn with its own
// private colours breaks that language even when it is pretty. So the palette
// and the primitives (an isometric box, a cylinder, a plane, an arrow) are
// shared: a command file registers its icon through icons::registerDrawer()
// and draws it with these, and it reads as a sibling of the ones in
// Icons.cpp rather than as a visitor.
//
// Sizes: `s` is the icon's pixel size, 16 or 32. Line weight is 2px at 32 and
// 1px at 16 -- lw(s) -- and NOT scaled in between; detail(s) says whether
// there is room for inner detail at all.
#pragma once

#include "Theme.hpp"

#include <QColor>
#include <QPainter>
#include <QPointF>
#include <QRectF>

namespace icons::kit {

// --- the semantic palette (docs/fusion-spec/chrome.md 2.2) ----------------

// --- the semantic palette (spec 2.2) --------------------------------------
// Existing, unaffected geometry.
//
// The icons are LINE drawings: ink outlines on the card they sit on, with the
// thing the command makes outlined in the accent over a pale wash of it. So
// "existing geometry" is the card's own colour with one face a shade deeper,
// and the primitives below always draw their outline.
// The washes are deep enough that an icon drawn from fills alone (a torus, a
// swept surface) still shows its shape.
inline QColor gTop()   { return QColor(theme::kSurface); }
inline QColor gFront() { return QColor(theme::kPressed); }
inline QColor gSide()  { return QColor(theme::kNodeDim); }
// The thing this command makes.
inline QColor bTop()   { return QColor(theme::dark() ? "#27407a" : "#c5d3f7"); }
inline QColor bFront() { return QColor(theme::dark() ? "#3a5cb8" : "#8fa9ee"); }
inline QColor bSide()  { return QColor(theme::kAccentDim); }
inline QColor bDeep()  { return QColor(theme::kAccent); }
inline QColor bBright(){ return QColor(theme::kAccent); }
// Whether a fill is one of the "what the command makes" washes: its outline
// is then the accent, not ink.
inline bool   made(const QColor& c) { return c == bTop() || c == bFront() || c == bSide() || c == bDeep(); }
inline QColor outlineFor(const QColor& fill) { return made(fill) ? QColor(theme::kAccent) : QColor(theme::kStroke); }
// Strokes and glyphs, from the theme so they follow the ground they sit on.
//
// Fusion's outline is #666 on a white toolbar. On a dark chrome that is nearly
// invisible, and every "existing geometry" icon loses its silhouette -- the
// grey block shapes survive but the lines defining them do not. The SEMANTIC
// system is unchanged (grey is what exists, cyan-blue is what the command
// makes); only the two neutral values lift.
inline QColor stroke() { return QColor(theme::kStroke); }
inline QColor stroke2(){ return QColor(theme::kStroke).darker(120); }
inline QColor glyph()  { return QColor(theme::kGlyph); }
// Roles.
inline QColor green()  { return QColor(0x5A, 0xC7, 0x7E); }
inline QColor greenHi(){ return QColor(0x00, 0xCA, 0x76); }
inline QColor orange() { return QColor(0xE6, 0x99, 0x63); }
inline QColor orangeHi(){return QColor(0xE8, 0x87, 0x3C); }
inline QColor red()    { return QColor(0xEA, 0x4C, 0x4F); }
inline QColor amber()  { return QColor(0xFF, 0xAA, 0x00); }
inline QColor purple() { return QColor(0xA9, 0x7E, 0xE6); }
inline QColor tan_()   { return QColor(0xF7, 0xB6, 0x88); }
inline QColor gold()   { return QColor(0xD9, 0xBE, 0x6C); }

// Line weight: 2px at 32, 1px at 16, and NOT scaled in between -- Autodesk's
// rule is that the weight stays constant while detail drops out.
inline double lw(int s)    { return s >= 24 ? 1.6 : 1.0; }
inline double thin(int s)  { return s >= 24 ? 1.3 : 1.0; }
inline bool   detail(int s){ return s >= 24; }

// --- primitives -----------------------------------------------------------
// Signatures match the definitions in Icons.cpp; the comments there say what
// each one draws.
void setStroke(QPainter& g, QColor c, double w);
void isoBox(QPainter& g, QRectF r, QColor top, QColor front, QColor side, bool outline, double w = 0.0);
void isoSlab(QPainter& g, QRectF r, QColor top, QColor front, QColor side, bool outline);
void arrowV(QPainter& g, double x, double yTail, double yTip, int s, QColor c = QColor());
void arrowH(QPainter& g, double y, double xTail, double xTip, int s, QColor c = QColor());
void arcArrow(QPainter& g, QRectF box, int startDeg, int spanDeg, int s, QColor c = QColor());
void frame(QPainter& g, QRectF r, int s, QColor c = QColor());
void dashFrame(QPainter& g, QRectF r, int s, QColor c);
void cylinder(QPainter& g, QRectF r, QColor top, QColor body, QColor shade, bool outline);
void filletCrescent(QPainter& g, QRectF r, int s);
void handle(QPainter& g, QPointF at, int s);
void dot(QPainter& g, QPointF at, double r, QColor c);
void plus(QPainter& g, QPointF c, double arm, double w, QColor col);
void planeQuad(QPainter& g, QRectF r, QColor c, int s);

}  // namespace icons::kit
