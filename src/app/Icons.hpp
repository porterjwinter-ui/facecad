// Command icons, drawn as vector paths rather than shipped as bitmaps.
//
// Fusion's icons are a consistent SEMANTIC language, not decoration, and the
// rules below come from measuring Autodesk's own shipped 16x16 PNGs across 594
// files (docs/fusion-spec/chrome.md section 2.2):
//
//   grey            = geometry that already exists and is unaffected
//   cyan-blue       = THE THING THIS COMMAND MAKES  (top #89CBFA, front
//                     #67B1E6, right/shadow #178FE6)
//   near-black      = arrows, direction, pure glyphs
//   green #5AC77E   = create / add / a selection or reference INPUT
//   orange #E69963  = construction geometry this command OUTPUTS
//   red #EA4C4F     = sketch constraints
//   outline #666666 = every stroke. NOT black.
//
// "grey = what already exists; cyan-blue = what this command makes" is the
// whole system. Every solid-modelling icon is that pair. Draw an Extrude all
// in blue and it stops reading as "a new solid rising off an existing plane".
//
// Two sizes, and they are separate drawings: 16x16 in dropdowns, the browser
// and the timeline; 32x32 on ribbon buttons. Autodesk is explicit that these
// are not interchangeable -- the line weight stays constant while inner detail
// is dropped at 16.
#pragma once

#include <QIcon>
#include <QString>
#include <QStringList>
#include <functional>

class QPainter;
class QRect;

namespace icons {

// The icon for a command name as used by Ribbon::addCommand, or for one of the
// chrome glyph names ("appbar-home", "nav-orbit", "tl-play", ...).
//
// An unknown name yields a deliberately visible placeholder rather than a null
// icon, so a missing entry shows up as a gap instead of silently degrading to
// a text-only button.
//
// The icon follows the theme by itself: it is drawn in the colours of the
// moment each time something paints it, so whoever holds one has nothing to
// do when the mode changes. (A pixmap taken OUT of it -- icon.pixmap() put on
// a label -- is a picture and does not; set it through theme::follow().)
QIcon get(const QString& command, int px = 32);

// Draw a glyph straight into an existing painter, for widgets that paint
// themselves (the document tab's cube, the timeline's playback controls).
void paintGlyph(QPainter& g, const QString& name, const QRect& into);
// The app's own icon: its mark on a tile, with `margin` of the side left clear.
QPixmap appMark(int px, double margin = 0);

// Every name this module draws deliberately. The self-test asserts that no
// ribbon command falls through to the placeholder.
QStringList known();
bool has(const QString& name);

// Icons declared elsewhere. A command file registers the drawing for its own
// command name at startup, built from IconKit.hpp so it shares the language,
// and the ribbon, the dropdowns, the timeline and the self-test all find it
// through the same get()/has() as the built-in ones.
using Drawer = std::function<void(QPainter&, int size)>;
void registerDrawer(const QString& name, Drawer fn);
const Drawer* drawerFor(const QString& name);

}  // namespace icons
