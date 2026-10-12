// Cursors that say what the pointer is about to do.
//
// A CAD app that shows an arrow no matter what is holding is telling you
// nothing: you cannot see which tool is armed without looking away at the
// toolbar, and you cannot see whether the thing under the cursor is pickable
// until you click it and find out.
//
// They are the desktop's own cursor shapes -- crosshair while drawing, arrow
// while selecting, hands over and during a drag, the no-entry sign over what
// cannot be used -- so they are the size the desktop makes cursors and click
// where they point. (They were once drawn here with a badge; see Cursors.cpp
// for why not.) The `badge` arguments are kept for the callers and only
// "forbidden" changes the shape.
#pragma once

#include <QCursor>
#include <QString>

namespace cursors {

// `badge` names the glyph drawn at the lower right of the crosshair. Any name
// Icons can draw works; a few extra badge-only names are defined here:
//   "" (none), "add", "move", "rotate", "pick", "forbidden", "snap"
QCursor crosshair(const QString& badge = QString());

// A pointer with a badge, for selection modes rather than drawing.
QCursor arrow(const QString& badge = QString());

// The four-way move cursor, for dragging geometry.
QCursor move();
// Over a draggable handle, before the drag starts.
QCursor grab();
// During a drag.
QCursor grabbing();
// Over something the current command cannot use.
QCursor forbidden();

// Every badge name this module draws, for the self-test.
QStringList badges();

}  // namespace cursors
