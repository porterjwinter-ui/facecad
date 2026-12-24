#include "Radial.hpp"

#include "Theme.hpp"

#include <QAction>
#include <QKeyEvent>
#include <QMouseEvent>
#include <QPainter>
#include <QPainterPath>

#include <algorithm>
#include <cmath>

namespace {
constexpr double kInner = 46;       // the hole in the middle: nothing is pointed at from there
constexpr double kOuter = 168;
constexpr double kNames = 120;      // how far out the icons and names are
constexpr double kGap = 3;          // between one slice and the next, in pixels all the way out
constexpr double kReach = 7;        // how much further the one pointed at comes out
constexpr int    kHoldMs = 260;     // longer than this down is a hold, not a tap
}  // namespace

Radial::Radial(QWidget* canvas) : QWidget(canvas) {
  setMouseTracking(true);
  setFocusPolicy(Qt::StrongFocus);
  setAttribute(Qt::WA_NoMousePropagation, true);
  hide();
}

void Radial::open(const QPointF& at, const QList<Item>& items, int key) {
  if (items.isEmpty()) return;
  myItems = items;
  myHot = -1;
  myKey = key;
  myPressed = false;
  setGeometry(parentWidget()->rect());

  // Moved in from the edge, if it must be, to be all on the canvas.
  const double r = kOuter + kReach + 6;
  myAt = QPointF(std::clamp(at.x(), r, std::max(r, width() - r)), std::clamp(at.y(), r, std::max(r, height() - r)));
  mySince.start();
  show();
  raise();
  setFocus(Qt::ShortcutFocusReason);
}

double Radial::middleOf(int item) const { return 360.0 * item / std::max<qsizetype>(1, myItems.size()); }

QRectF Radial::boxOf(int item) const {
  if (item < 0 || item >= myItems.size()) return {};
  const double a = middleOf(item) * M_PI / 180;
  return QRectF(myAt.x() + kNames * std::sin(a) - 22, myAt.y() - kNames * std::cos(a) - 17, 44, 34);
}

int Radial::itemAt(const QPointF& p) const {
  const QPointF d = p - myAt;
  if (myItems.isEmpty() || std::hypot(d.x(), d.y()) < kInner) return -1;
  const double turn = std::fmod(std::atan2(d.x(), -d.y()) * 180 / M_PI + 360, 360), each = 360.0 / double(myItems.size());
  return int(std::floor(turn / each + 0.5)) % int(myItems.size());
}

void Radial::close() {
  hide();
  parentWidget()->setFocus();
}

void Radial::cancel() { if (isVisible()) close(); }

void Radial::choose(int item) {
  QAction* a = item >= 0 && item < myItems.size() ? myItems[item].action : nullptr;
  close();
  if (a) a->trigger();
}

void Radial::mouseMoveEvent(QMouseEvent* e) {
  const int hot = itemAt(e->position());
  if (hot != myHot) { myHot = hot; update(); }
}

void Radial::mousePressEvent(QMouseEvent* e) {
  myPressed = true;
  myHot = itemAt(e->position());
  update();
}

// On the release, not the press: with the ring gone in between, the canvas
// would be handed a release it never saw the press of.
void Radial::mouseReleaseEvent(QMouseEvent* e) {
  if (!myPressed) return;
  choose(e->button() == Qt::LeftButton ? itemAt(e->position()) : -1);
}

void Radial::keyPressEvent(QKeyEvent* e) {
  if (e->isAutoRepeat()) return;
  if (e->key() == Qt::Key_Escape) { close(); return; }
  if ((e->key() == Qt::Key_Return || e->key() == Qt::Key_Enter) && myHot >= 0) { choose(myHot); return; }
  QWidget::keyPressEvent(e);
}

void Radial::keyReleaseEvent(QKeyEvent* e) {
  if (e->isAutoRepeat() || !myKey || e->key() != myKey) return;
  if (myHot >= 0) choose(myHot);
  else if (mySince.elapsed() > kHoldMs) close();     // held, and let go in the middle: never mind
  // A tap: it stays, for a click.
}

void Radial::focusOutEvent(QFocusEvent*) { if (isVisible()) hide(); }

void Radial::paintEvent(QPaintEvent*) {
  QPainter p(this);
  p.setRenderHint(QPainter::Antialiasing);
  QFont f = font();
  f.setPixelSize(11);
  const double half = 180.0 / double(myItems.size());
  // A slice: out along one side, round, back along the other. Its sides are
  // pulled in by the same few pixels at both ends, so the gaps are straight.
  auto slice = [&](double middle, double out) {
    const auto in = [&](double r) { return half - (kGap / 2) / r * 180 / M_PI; };
    const QRectF o(myAt.x() - out, myAt.y() - out, 2 * out, 2 * out), i(myAt.x() - kInner, myAt.y() - kInner, 2 * kInner, 2 * kInner);
    const double top = 90 - middle;                 // Qt counts from three o'clock, the other way
    QPainterPath s;
    s.arcMoveTo(o, top + in(out));
    s.arcTo(o, top + in(out), -2 * in(out));
    s.arcTo(i, top - in(kInner), 2 * in(kInner));
    s.closeSubpath();
    return s;
  };
  for (int i = 0; i < myItems.size(); ++i) {
    const bool hot = i == myHot;
    p.setPen(QPen(QColor(hot ? theme::kAccent : theme::kLine), hot ? 1.6 : 1, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
    p.setBrush(QColor(hot ? theme::kActive : theme::kSurface));
    p.drawPath(slice(middleOf(i), kOuter + (hot ? kReach : 0)));
  }
  // The names over all of them: a long one may lean into the gap beside it.
  for (int i = 0; i < myItems.size(); ++i) {
    const bool hot = i == myHot;
    p.setOpacity(myItems[i].suits || hot ? 1.0 : 0.35);
    const double a = middleOf(i) * M_PI / 180, r = kNames + (hot ? kReach / 2 : 0);
    const QPointF at(myAt.x() + r * std::sin(a), myAt.y() - r * std::cos(a));
    const QAction* act = myItems[i].action;
    p.drawPixmap(QPointF(at.x() - 11, at.y() - 19), act->icon().pixmap(QSize(22, 22), devicePixelRatioF()));
    f.setWeight(hot ? QFont::DemiBold : QFont::Normal);
    p.setFont(f);
    p.setPen(QColor(theme::kText));
    p.drawText(QRectF(at.x() - 50, at.y() + 5, 100, 15), Qt::AlignCenter, act->text());
    p.setOpacity(1.0);
  }
}
