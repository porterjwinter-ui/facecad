#include "Cursors.hpp"

namespace cursors {

// These are the desktop's own cursors, not drawn ones. Drawn cursors came out
// at the wrong size with the click point away from the tip on a real display:
// the desktop scales a cursor image its own way, and a pointer that does not
// point where it clicks is worse than one without a badge. What the pointer
// is about to do is said by the highlight under it and the hint line instead.

QCursor crosshair(const QString& badge) {
  return QCursor(badge == "forbidden" ? Qt::ForbiddenCursor : Qt::CrossCursor);
}

QCursor arrow(const QString&) { return QCursor(Qt::ArrowCursor); }
QCursor move()                { return QCursor(Qt::SizeAllCursor); }
QCursor grab()                { return QCursor(Qt::OpenHandCursor); }
QCursor grabbing()            { return QCursor(Qt::ClosedHandCursor); }
QCursor forbidden()           { return QCursor(Qt::ForbiddenCursor); }

QStringList badges() {
  return {"", "add", "move", "rotate", "pick", "snap", "forbidden"};
}

}  // namespace cursors
