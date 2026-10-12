#include "Toolbar.hpp"

#include "Icons.hpp"
#include "Names.hpp"
#include "Theme.hpp"

#include <QAction>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QContextMenuEvent>
#include <QMenu>
#include <QMouseEvent>
#include <QPainter>
#include <QQuickItem>
#include <QScrollArea>
#include <QTimer>
#include <QVBoxLayout>
#include <QVariantAnimation>

#include <algorithm>

namespace {
constexpr int kIcon = 26;
constexpr int kBtnH = 62;
constexpr int kBarH = 90;
constexpr int kTabH = 24;
constexpr int kSlimH = 26;
}  // namespace

BarButton::BarButton(QWidget* parent) : QToolButton(parent) {
  setFocusPolicy(Qt::NoFocus);
  setCursor(Qt::PointingHandCursor);
  setIconSize(QSize(kIcon, kIcon));
  myAnim = new QVariantAnimation(this);
  myAnim->setDuration(280);
  myAnim->setStartValue(1.0);
  myAnim->setEndValue(0.0);
  myAnim->setEasingCurve(QEasingCurve::OutCubic);
  connect(myAnim, &QVariantAnimation::valueChanged, this, [this](const QVariant& v) {
    myFlash = v.toDouble();
    update();
  });
  connect(this, &QToolButton::toggled, this, &BarButton::changed);
}

void BarButton::setCompact(bool on) { myCompact = on; updateGeometry(); update(); }
void BarButton::setSlim(bool on)    { mySlim = on; updateGeometry(); update(); }

QString BarButton::label() const { return myLabel.isEmpty() ? text() : myLabel; }

QSize BarButton::sizeHint() const {
  const QFontMetrics fm(font());
  if (myPill) return QSize(fm.horizontalAdvance(label()) + 34, myPill == 1 ? 28 : 24);
  if (mySlim && myCompact) return QSize(30, kSlimH);
  if (mySlim) return QSize(fm.horizontalAdvance(label()) + (menu() ? 28 : myOutlined ? 26 : 18), kSlimH);
  if (myCompact) return QSize(34, 28);
  // Wide enough for the longest word of the label, since it wraps to two lines.
  int w = 0;
  for (const QString& word : label().split(' ')) w = std::max(w, fm.horizontalAdvance(word));
  const int whole = fm.horizontalAdvance(label());
  if (whole < 64) w = whole;
  return QSize(std::max(54, w + 14), kBtnH);
}

void BarButton::acknowledge() {
  myAnim->stop();
  // Lit at once, on this frame, not whenever the animation's first tick
  // arrives -- under load that can be long enough to look like nothing.
  myFlash = 1.0;
  update();
  myAnim->start();
  emit acknowledged();
}

bool BarButton::event(QEvent* e) {
  const bool done = QToolButton::event(e);
  // Whatever a drawing of the button would show differently. (A button asks
  // to be painted whenever it is pressed, let go, ticked or given a new
  // icon, so Paint covers what the others do not.)
  if (myFaced) switch (e->type()) {
    case QEvent::Paint:
      emit painted();
      break;
    case QEvent::Enter: case QEvent::Leave:
    case QEvent::MouseButtonPress: case QEvent::MouseButtonRelease:
    case QEvent::Move: case QEvent::Resize: case QEvent::Show: case QEvent::Hide:
    case QEvent::EnabledChange: case QEvent::ActionChanged:
      emit changed();
      break;
    default: break;
  }
  return done;
}

int BarButton::standing() const {
  return (myHover ? 1 : 0) | (isDown() ? 2 : 0) | (isChecked() ? 4 : 0) | (isEnabled() ? 8 : 0);
}

QString BarButton::picture(bool armed, int size) const {
  const int mode = (theme::dark() ? 1 : 0) + 2 * size;
  if (myPictureOf != icon().cacheKey() || myPictureMode != mode) {
    myPicture[0].clear();
    myPicture[1].clear();
    myPictureOf = icon().cacheKey();
    myPictureMode = mode;
  }
  QString& have = myPicture[armed ? 1 : 0];
  if (have.isEmpty()) {
    QPixmap pm = icon().pixmap(QSize(size, size), devicePixelRatioF());
    if (armed && !pm.isNull()) {
      // The armed tool's icon is drawn in the accent, like its outline.
      QPainter t(&pm);
      t.setCompositionMode(QPainter::CompositionMode_SourceIn);
      t.fillRect(pm.rect(), QColor(theme::kAccent));
    }
    const QAction* a = defaultAction();
    const QString id = !a ? text() : a->objectName().isEmpty() ? a->text() : a->objectName();
    have = qml::keepPixmap(QString("bar%1x%2%3").arg(qHash(id)).arg(size).arg(armed ? "a" : ""), pm);
  }
  return have;
}

void BarButton::describe(QVariantMap& m) const {
  m["kind"] = myPill == 1 ? "fill" : myPill == 2 ? "quiet" : myCompact ? "compact" : "button";
  m["text"] = label();
  m["colour"] = myAccent;
  m["icon"] = QString();
  m["iconOn"] = QString();
  m["key"] = QString();
  if (myPill) return;
  const int size = myCompact ? 20 : kIcon;
  m["icon"] = picture(false, size);
  m["iconOn"] = isCheckable() && !myCompact ? picture(true, size) : m["icon"];
  if (!myCompact && defaultAction() && !menu()) {
    const QString key = defaultAction()->shortcut().toString(QKeySequence::NativeText);
    if (key.size() == 1) m["key"] = key;
  }
}

void BarButton::enterEvent(QEnterEvent* e) { myHover = true; update(); QToolButton::enterEvent(e); }
void BarButton::leaveEvent(QEvent* e)      { myHover = false; update(); QToolButton::leaveEvent(e); }

void BarButton::mouseReleaseEvent(QMouseEvent* e) {
  if (e->button() == Qt::LeftButton && rect().contains(e->pos()) && isEnabled()) acknowledge();
  QToolButton::mouseReleaseEvent(e);
}

void BarButton::contextMenuEvent(QContextMenuEvent* e) {
  emit contextRequested(e->globalPos());
  e->accept();
}

void BarButton::paintEvent(QPaintEvent*) {
  if (myFaced) return;               // drawn by the scene over the bar
  QPainter g(this);
  g.setRenderHint(QPainter::Antialiasing, true);
  const QRectF r = QRectF(rect()).adjusted(1, 1, -1, -1);
  const bool on = isChecked();
  const bool down = isDown();
  const int radius = mySlim ? theme::kRadiusSm : theme::kRadiusSm + 3;

  // Four states you can tell apart: rest, hover, pressed (it SINKS), and on.
  // A tool that is on is filled with the accent: it is the one thing on the
  // bar that says what a click on the canvas will do.
  // A tool that is on (armed) is a pale accent wash with an accent outline:
  // its icon and name stay as they are, readable, inside a clear frame.
  QColor fill = Qt::transparent;
  if (myHover)   fill = QColor(theme::kHover);
  if (on)        fill = QColor(myHover ? theme::kActiveHi : theme::kActive);
  if (down)      fill = QColor(theme::kPressed);
  if (!myAccent.isEmpty() && !down) {
    fill = QColor(myAccent);
    if (!myHover) fill.setAlpha(225);
  }
  if (myPill == 2) fill = myHover && !down ? QColor(theme::kHover) : down ? QColor(theme::kPressed) : QColor(Qt::transparent);
  if (mySlim && myOnAccent) fill = Qt::transparent;      // drawn below, for the strip
  const bool filled = !myAccent.isEmpty() && !down;
  g.setPen(on && !down ? QPen(QColor(theme::kAccent), 1.5) : QPen(Qt::NoPen));
  g.setBrush(fill);
  g.drawRoundedRect(r, radius, radius);

  // The acknowledgement: an accent wash that fades after the click.
  if (myFlash > 0.001) {
    QColor wash(theme::kAccent);
    wash.setAlphaF(0.40 * myFlash);
    g.setPen(Qt::NoPen);
    g.setBrush(wash);
    g.drawRoundedRect(r, radius, radius);
  }

  g.setOpacity(isEnabled() ? 1.0 : 0.38);
  const int nudge = down ? 1 : 0;
  const QColor ink = filled ? QColor(theme::kTextOnAcc) : QColor(theme::kText);

  if (myPill) {
    // A text button: Finish (filled, the way out that keeps the work) with
    // Discard, quiet, under it.
    QFont f = font();
    f.setPixelSize(12);
    if (myPill == 1) f.setWeight(QFont::DemiBold);
    g.setFont(f);
    g.setPen(myPill == 1 ? QColor(theme::kTextOnAcc) : QColor(myHover ? theme::kText : theme::kTextDim));
    g.drawText(rect().adjusted(0, nudge, 0, nudge), Qt::AlignCenter, label());
    return;
  }
  if (mySlim) {
    // On the strip along the top. It is the accent colour while a sketch is
    // open, and what is on it is then white.
    if (myOnAccent && (myCompact || myHover)) {
      g.setPen(Qt::NoPen);
      g.setBrush(myCompact ? QColor(theme::kSurface) : QColor(255, 255, 255, 50));
      g.drawRoundedRect(r, radius, radius);
    }
    if (myOutlined) {
      g.setPen(QPen(QColor(myOnAccent ? theme::kTextOnAcc : theme::kBorder), 1));
      g.setBrush(Qt::NoBrush);
      g.drawRoundedRect(r.adjusted(0.5, 0.5, -0.5, -0.5), radius, radius);
    }
    if (myCompact) {
      const QRect ir((width() - 18) / 2, (height() - 18) / 2 + nudge, 18, 18);
      icon().paint(&g, ir);
      return;
    }
    g.setPen(myOnAccent ? QColor(theme::kTextOnAcc)
             : myOutlined || myHover || on ? QColor(theme::kText) : QColor(theme::kTextDim));
    const QRect tr(0, nudge, width() - (menu() ? 12 : 0), height());
    g.drawText(tr, Qt::AlignCenter, label());
    if (menu()) {
      g.setPen(QPen(QColor(myOnAccent ? theme::kTextOnAcc : theme::kTextDim), 1.3));
      const QPointF c(width() - 11, height() / 2.0 + nudge);
      g.drawLine(c + QPointF(-3, -1.5), c + QPointF(0, 1.5));
      g.drawLine(c + QPointF(0, 1.5), c + QPointF(3, -1.5));
    }
    return;
  }
  if (myCompact) {
    const QRect ir((width() - 20) / 2, (height() - 20) / 2 + nudge, 20, 20);
    icon().paint(&g, ir);
    return;
  }
  const QRect ir((width() - kIcon) / 2, 4 + nudge, kIcon, kIcon);
  if (on && !filled) {
    // The armed tool's icon is drawn in the accent, like its outline.
    const qreal dpr = devicePixelRatioF();
    QPixmap pm = icon().pixmap(QSize(kIcon, kIcon), dpr);
    QPainter t(&pm);
    t.setCompositionMode(QPainter::CompositionMode_SourceIn);
    t.fillRect(pm.rect(), QColor(theme::kAccent));
    t.end();
    g.drawPixmap(ir, pm);
  } else {
    icon().paint(&g, ir);
  }
  QFont f = font();
  f.setPixelSize(11);
  if (filled) f.setWeight(QFont::DemiBold);
  g.setFont(f);
  g.setPen(ink);
  const QRect tr(1, 4 + kIcon + nudge, width() - 2, height() - kIcon - 5);
  g.drawText(tr, Qt::AlignHCenter | Qt::AlignTop | Qt::TextWordWrap, label());
  // Its key, small in the corner, for a command that has a one-key shortcut:
  // seen every time the button is, it is learnt without being looked up.
  if (defaultAction() && !menu()) {
    const QString key = defaultAction()->shortcut().toString(QKeySequence::NativeText);
    if (key.size() == 1) {
      QFont kf = font();
      kf.setPixelSize(9);
      kf.setWeight(QFont::DemiBold);
      g.setFont(kf);
      g.setPen(QColor(filled ? theme::kTextOnAcc : theme::kTextFaint));
      g.drawText(QRect(width() - 16, 3 + nudge, 12, 12), Qt::AlignCenter, key);
    }
  }
  // (A button that opens a list is three dots and the word More: no chevron.)
}

// ---------------------------------------------------------------------------

Toolbar::Toolbar(QWidget* parent) : QWidget(parent) {
  auto* col = new QVBoxLayout(this);
  col->setContentsMargins(0, 0, 0, 0);
  col->setSpacing(0);
  myTabRow = new QWidget(this);
  myTabRow->setFixedHeight(kTabH + 4);
  myTabs = new QHBoxLayout(myTabRow);
  myTabs->setContentsMargins(6, 2, 6, 2);
  myTabs->setSpacing(2);
  myTabs->addStretch(1);
  myTabs->addStretch(1);
  myTabRow->hide();
  col->addWidget(myTabRow, 0);
  myRow = new QHBoxLayout();
  myRow->setContentsMargins(10, 4, 10, 4);
  myRow->setSpacing(14);
  col->addLayout(myRow, 1);
  setMode(Mode::Row);
}

void Toolbar::setMode(Mode m) {
  myMode = m;
  myTabRow->setVisible(m == Mode::Paged);
  if (m == Mode::Slim) {
    myRow->setContentsMargins(0, 0, 0, 0);
    myRow->setSpacing(2);
    setFixedHeight(kSlimH);
  } else if (m == Mode::Paged) {
    myRow->setContentsMargins(6, 0, 6, 2);
    myRow->setSpacing(10);
    setFixedHeight(kTabH + 4 + kBtnH + 4);
  } else {
    myRow->setContentsMargins(10, 4, 10, 4);
    myRow->setSpacing(14);
    setFixedHeight(kBarH);
  }
}

void Toolbar::beginGroup(const QString& caption, int perRow) {
  auto* box = new QWidget(this);
  // A group has no ground of its own: the bar's shows through (which is the
  // accent colour on the strip while a sketch is open).
  box->setStyleSheet("background: transparent;");
  auto* col = new QVBoxLayout(box);
  col->setContentsMargins(0, 0, 0, 0);
  col->setSpacing(1);
  myGroup = nullptr;
  myGrid = nullptr;
  myBuilding = -1;
  // On the strip a dense group (the view buttons) is a row of icons held
  // together by one outline.
  const bool framed = myMode == Mode::Slim && perRow > 0;
  if (framed) {
    box->setObjectName("framed");
    box->setAttribute(Qt::WA_StyledBackground, true);
    theme::sheet(box, [] {
      return QString("#framed { background:transparent; border:1px solid %1; border-radius:9px; }").arg(theme::kBorder);
    });
    col->setContentsMargins(3, 2, 3, 2);
  }
  if (myMode == Mode::Slim) perRow = 0;
  myPerRow = perRow;
  myGridCount = 0;
  if (perRow > 0) {
    myGrid = new QGridLayout();
    myGrid->setContentsMargins(0, 0, 0, 0);
    myGrid->setSpacing(1);
    col->addLayout(myGrid, 1);
  } else {
    myGroup = new QHBoxLayout();
    myGroup->setContentsMargins(0, 0, 0, 0);
    myGroup->setSpacing(2);
    col->addLayout(myGroup, 1);
  }
  if (myMode == Mode::Row) {
    auto* cap = new QLabel(caption.toUpper(), box);
    cap->setAlignment(Qt::AlignHCenter);
    theme::sheet(cap, [] { return QString("color:%1; font-size:9px; letter-spacing:1px;").arg(theme::kTextDim); });
    col->addWidget(cap, 0);
  }
  // A group that is on every page stands apart from the page's own buttons:
  // a hairline between them. (Two such groups side by side share one.)
  const bool everyPage = myMode == Mode::Paged && (caption.isEmpty() || myPinned.contains(caption));
  auto rule = [this] {
    auto* line = new QFrame(this);
    line->installEventFilter(this);
    myRules.push_back(line);
    line->setFixedSize(1, 40);
    theme::sheet(line, [] { return QString("background:%1;").arg(theme::kLine); });
    myRow->addWidget(line, 0, Qt::AlignVCenter);
  };
  const bool first = myRow->count() == 0;
  if (myMode == Mode::Paged && !first && (everyPage != myLastEveryPage) && !myRuleOwed) rule();
  if (myRuleOwed) { rule(); myRuleOwed = false; }
  myRow->addWidget(box, 0, myMode == Mode::Paged ? Qt::AlignVCenter : Qt::Alignment());
  if (myMode == Mode::Paged && first && everyPage) myRuleOwed = true;     // after the first, before what follows
  myLastEveryPage = everyPage;

  if (myMode != Mode::Paged || caption.isEmpty() || myPinned.contains(caption)) return;
  // A page: a tab above the buttons, and the group shown only on its page.
  auto* tab = new QToolButton(myTabRow);
  tab->setText(caption);
  tab->setCheckable(true);
  tab->setFocusPolicy(Qt::NoFocus);
  tab->setCursor(Qt::PointingHandCursor);
  tab->setFixedHeight(kTabH);
  tab->installEventFilter(this);
  // Through theme::sheet(): written from the theme's values, and written
  // again when the mode changes.
  theme::sheet(tab, [] {
    return QString(
        "QToolButton { background:transparent; color:%1; border:none; border-radius:%5px; padding:0 12px; font-size:12px; }"
        "QToolButton:hover { background:%2; color:%3; }"
        "QToolButton:checked { background:%3; color:%4; font-weight:600; }")
        .arg(theme::kTextDim, theme::kHover, theme::kText, theme::kSurface).arg(kTabH / 2);
  });
  myTabs->insertWidget(myTabs->count() - 1, tab);
  const int index = int(myPages.size());
  connect(tab, &QToolButton::clicked, this, [this, index] { showPage(index); });
  Page pg;
  pg.caption = caption; pg.box = box; pg.tab = tab; pg.row = myGroup;
  myPages.push_back(pg);
  myBuilding = index;
  if (myPage < 0) myPage = 0;
  box->setVisible(index == myPage);
  tab->setChecked(index == myPage);
}

QStringList Toolbar::pages() const {
  QStringList out;
  for (const Page& p : myPages) out << p.caption;
  return out;
}

void Toolbar::showPage(int i) {
  if (i < 0 || i >= int(myPages.size())) return;
  myPage = i;
  for (int k = 0; k < int(myPages.size()); ++k) {
    myPages[std::size_t(k)].box->setVisible(k == i);
    myPages[std::size_t(k)].tab->setChecked(k == i);
  }
  adjustSize();
  emit faceChanged();
  emit pageChanged();
}

void Toolbar::showPage(const QString& caption) {
  for (int k = 0; k < int(myPages.size()); ++k)
    if (myPages[std::size_t(k)].caption == caption) { showPage(k); return; }
}

bool Toolbar::pageCustomisable(int page) const {
  if (page < 0 || page >= int(myPages.size())) return false;
  const Page& p = myPages[std::size_t(page)];
  return p.row && p.menu && p.menu->menu();
}

QList<QAction*> Toolbar::pageActions(int page) const {
  QList<QAction*> out;
  if (page < 0 || page >= int(myPages.size())) return out;
  for (BarButton* b : myPages[std::size_t(page)].buttons)
    if (b->defaultAction()) out << b->defaultAction();
  return out;
}

QMenu* Toolbar::pageMenu(int page) const {
  return pageCustomisable(page) ? myPages[std::size_t(page)].menu->menu() : nullptr;
}

void Toolbar::setPageActions(int page, const QList<QAction*>& actions) {
  if (!pageCustomisable(page)) return;
  Page& p = myPages[std::size_t(page)];
  for (BarButton* b : p.buttons) {
    myButtons.erase(std::remove(myButtons.begin(), myButtons.end(), b), myButtons.end());
    p.row->removeWidget(b);
    b->hide();
    b->deleteLater();
  }
  p.buttons.clear();
  int at = std::max(0, p.row->indexOf(p.menu));
  for (QAction* a : actions) {
    BarButton* b = makeButton(a, false);
    p.row->insertWidget(at++, b, 0, Qt::AlignTop);
    b->setVisible(true);
    p.buttons.push_back(b);
  }
  adjustSize();
  emit faceChanged();
  emit pageChanged();
}

BarButton* Toolbar::addAction(QAction* a, bool compact) {
  if (!myGroup && !myGrid) beginGroup(QString());
  BarButton* b = makeButton(a, compact || myGrid);
  if (myGrid) { myGrid->addWidget(b, myGridCount / myPerRow, myGridCount % myPerRow); ++myGridCount; }
  else myGroup->addWidget(b, 0, myMode == Mode::Slim ? Qt::AlignVCenter : Qt::AlignTop);
  if (myBuilding >= 0 && !myGrid) myPages[std::size_t(myBuilding)].buttons.push_back(b);
  return b;
}

BarButton* Toolbar::makeButton(QAction* a, bool compact) {
  auto* b = new BarButton(this);
  connect(b, &BarButton::contextRequested, this, [this, a](QPoint at) { emit buttonContext(a, at); });
  b->setDefaultAction(a);
  // On the strip a compact button is its icon alone; any other is its name.
  if (myMode == Mode::Slim) { b->setSlim(true); b->setOnAccent(myOnAccent); }
  b->setCompact(compact);
  // The icon goes by the action's own name, which is not always what it is
  // called on screen (Names.hpp).
  const QString id = a->objectName().isEmpty() ? a->text() : a->objectName();
  if (a->icon().isNull()) {
    if (!icons::has(id)) myPlaceholders << id;
    a->setIcon(icons::get(id, 32));
  }
  b->setIcon(a->icon());
  // A short label when the action has one: "Rectangle" on the button, the
  // full "2-Point Rectangle" in menus and tooltips.
  if (!a->iconText().isEmpty() && a->iconText() != a->text()) b->setLabel(shownName(a->iconText()));
  const QString tip = a->toolTip().isEmpty() ? a->text() : a->toolTip();
  b->setToolTip(a->shortcut().isEmpty() ? tip
                    : QString("%1   (%2)").arg(tip, a->shortcut().toString()));
  myButtons.push_back(b);
  watch(b);
  return b;
}

void Toolbar::watch(BarButton* b) {
  b->setFaced(myFaced);
  connect(b, &BarButton::changed, this, &Toolbar::faceChanged);
  connect(b, &BarButton::painted, this, &Toolbar::facePainted);
  connect(b, &BarButton::acknowledged, this, [this, b] { emit flashed(b); });
}

void Toolbar::setFaced(bool on) {
  myFaced = on;
  for (BarButton* b : myButtons) b->setFaced(on);
}

void Toolbar::moveEvent(QMoveEvent* e)     { QWidget::moveEvent(e); emit faceChanged(); }
void Toolbar::resizeEvent(QResizeEvent* e) { QWidget::resizeEvent(e); emit faceChanged(); }

// The tabs and the rules, which are plain widgets.
bool Toolbar::eventFilter(QObject* o, QEvent* e) {
  switch (e->type()) {
    case QEvent::Move: case QEvent::Resize: case QEvent::Show: case QEvent::Hide:
    case QEvent::Enter: case QEvent::Leave:
      emit faceChanged();
      break;
    default: break;
  }
  return QWidget::eventFilter(o, e);
}

void Toolbar::describe(const QWidget* within, QVariantList& items, QVariantList& states,
                       QList<BarButton*>& order) const {
  auto add = [&](const QWidget* w, QVariantMap m, int standing, BarButton* b) {
    if (!w->isVisibleTo(this)) return;
    const QPoint at = w->mapTo(within, QPoint(0, 0));
    m["x"] = at.x(); m["y"] = at.y(); m["w"] = w->width(); m["h"] = w->height();
    items << m;
    states << standing;
    order << b;
  };
  const QVariantMap blank{{"kind", "rule"}, {"text", QString()}, {"colour", QString()},
                          {"icon", QString()}, {"iconOn", QString()}, {"key", QString()}};
  if (myTabRow->isVisibleTo(this))
    for (const Page& p : myPages) {
      QVariantMap m = blank;
      m["kind"] = "tab";
      m["text"] = p.caption;
      add(p.tab, m, (p.tab->underMouse() ? 1 : 0) | (p.tab->isChecked() ? 4 : 0) | 8, nullptr);
    }
  for (const QWidget* r : myRules) add(r, blank, 8, nullptr);
  for (BarButton* b : myButtons) {
    QVariantMap m;
    b->describe(m);
    add(b, m, b->standing(), b);
  }
}

QStringList Toolbar::withoutIcons() const { return myPlaceholders; }

BarButton* Toolbar::addMenu(const QString& label, const QString& icon, QMenu* menu) {
  if (!myGroup && !myGrid) beginGroup(QString());
  auto* b = new BarButton(this);
  b->setText(label);
  b->setIcon(icons::get(icon, 32));
  b->setMenu(menu);
  b->setPopupMode(QToolButton::InstantPopup);
  b->setToolTip(label);
  if (myMode == Mode::Slim) b->setSlim(true);
  // In a dense group the menu is one more of its small buttons, not a group
  // of its own beside it.
  if (myGrid) {
    b->setCompact(true);
    myGrid->addWidget(b, myGridCount / myPerRow, myGridCount % myPerRow);
    ++myGridCount;
  } else {
    myGroup->addWidget(b, 0, myMode == Mode::Slim ? Qt::AlignVCenter : Qt::AlignTop);
    if (myBuilding >= 0) myPages[std::size_t(myBuilding)].menu = b;
  }
  myButtons.push_back(b);
  watch(b);
  return b;
}

void Toolbar::addStretch() {
  // The floating bar is as wide as what is on it: nothing to push apart.
  if (myMode != Mode::Paged) myRow->addStretch(1);
  myGroup = nullptr;
  myGrid = nullptr;
}

BarButton* Toolbar::button(const QString& label) const {
  for (BarButton* b : myButtons) {
    if (b->text() == label || b->label() == label) return b;
    if (b->defaultAction() && b->defaultAction()->objectName() == label) return b;
  }
  return nullptr;
}

QStringList Toolbar::labels() const {
  QStringList out;
  for (BarButton* b : myButtons) out << b->label();
  return out;
}

void Toolbar::setOnAccent(bool on) {
  myOnAccent = on;
  for (BarButton* b : myButtons) b->setOnAccent(on);
  update();
}

BarButton* Toolbar::addPill(QAction* a, bool filled, const QString& colour) {
  if (!myGroup && !myGrid) beginGroup(QString());
  BarButton* b = makeButton(a, false);
  b->setPill(filled ? 1 : 2);
  if (filled) b->setAccent(colour);
  if (myGrid) { myGrid->addWidget(b, myGridCount / myPerRow, myGridCount % myPerRow); ++myGridCount; }
  else myGroup->addWidget(b, 0, Qt::AlignVCenter);
  return b;
}

void Toolbar::paintEvent(QPaintEvent*) {
  QPainter g(this);
  g.fillRect(rect(), QColor(myOnAccent ? theme::kAccentDim : theme::kSurface));
  if (myMode != Mode::Row) return;
  g.setPen(QColor(theme::kLine));
  g.drawLine(0, height() - 1, width(), height() - 1);
}

// ---------------------------------------------------------------------------

DockFace::DockFace(QWidget* dock) : QmlCard("DockBar.qml", dock->parentWidget()), myDock(dock) {
  // Looked at, not touched: every press, hover and wheel turn goes to the
  // widgets underneath.
  setAttribute(Qt::WA_TransparentForMouseEvents, true);
  myTimer = new QTimer(this);
  myTimer->setSingleShot(true);
  myTimer->setInterval(0);
  connect(myTimer, &QTimer::timeout, this, [this] { refresh(); });
  myDock->installEventFilter(this);
  // Colours the scenes' common theme does not carry, and the pictures, which
  // are made in the colours of the moment.
  theme::follow(this, [this] {
    set("activeHi", QString(theme::kActiveHi));
    set("onAccent", QString(theme::kTextOnAcc));
    later();
  });
}

bool DockFace::eventFilter(QObject* o, QEvent* e) {
  switch (e->type()) {
    case QEvent::Move: case QEvent::Resize: case QEvent::Show: case QEvent::Hide:
      if (o == myDock) place();
      later();
      break;
    case QEvent::Enter: case QEvent::Leave: case QEvent::LayoutRequest:
      later();
      break;
    case QEvent::ZOrderChange:
      if (o == myDock) raise();
      break;
    default: break;
  }
  return QmlCard::eventFilter(o, e);
}

void DockFace::later() {
  myStale = true;
  if (myTimer && !myTimer->isActive()) myTimer->start();
}

// The widgets are being painted. If the drawing is known to be behind, it
// catches up now, so a picture taken of the window this moment shows the bar
// as it is; otherwise it is looked over on the next turn (a button asks to be
// painted when it is pressed, let go or given a new icon).
void DockFace::painted() {
  if (myStale) refresh(false);
  else if (!myTimer->isActive()) myTimer->start();
}

// Over the dock: the sheet exactly on it, the shadow's margin round it.
void DockFace::place() {
  if (!rootObject()) return;
  const int pad = get("pad").toInt();
  set("sheetWidth", myDock->width());
  set("sheetHeight", myDock->height());
  move(myDock->x() - pad, myDock->y() - (pad - 4));
  setVisible(!myDock->isHidden());
}

void DockFace::refresh(bool placing) {
  if (!rootObject()) return;         // the scene did not load: the widgets draw themselves
  myStale = false;
  Toolbar* bar = nullptr;
  for (Toolbar* t : myDock->findChildren<Toolbar*>()) {
    if (!myKnown.contains(t)) {
      myKnown.insert(t);
      t->setFaced(true);
      connect(t, &Toolbar::faceChanged, this, &DockFace::later);
      connect(t, &Toolbar::facePainted, this, &DockFace::painted);
      connect(t, &Toolbar::flashed, this, &DockFace::flash);
      connect(t, &QObject::destroyed, this, [this](QObject* gone) { myKnown.remove(gone); });
    }
    if (!bar && t->isVisibleTo(myDock)) bar = t;
  }
  if (placing) place();

  QVariantList items, states, edges;
  QList<BarButton*> order;
  QRect clip(QPoint(0, 0), myDock->size());
  if (bar) {
    // The bar is in a scroll area (it scrolls sideways in a narrow window):
    // what shows of it is what is inside that, and the chevrons beside it.
    QWidget* port = bar->parentWidget();
    QWidget* within = port && myDock->isAncestorOf(port) ? port : myDock;
    if (within != myDock) clip = QRect(within->mapTo(myDock, QPoint(0, 0)), within->size());
    bar->describe(within, items, states, order);
    auto* scroll = port ? qobject_cast<QScrollArea*>(port->parentWidget()) : nullptr;
    QWidget* box = scroll ? scroll->parentWidget() : nullptr;
    if (box && myDock->isAncestorOf(box))
      for (QToolButton* c : box->findChildren<QToolButton*>(QString(), Qt::FindDirectChildrenOnly)) {
        if (!myWatched.contains(c)) {
          myWatched.insert(c);
          c->installEventFilter(this);
          connect(c, &QObject::destroyed, this, [this](QObject* gone) { myWatched.remove(gone); });
        }
        if (!c->isVisibleTo(myDock)) continue;
        const QPoint at = c->mapTo(myDock, QPoint(0, 0));
        edges << QVariantMap{{"x", at.x()}, {"y", at.y()}, {"w", c->width()}, {"h", c->height()},
                             {"text", c->text()}, {"hover", c->underMouse()}};
      }
  }
  if (clip != myClip) {
    myClip = clip;
    set("clipX", clip.x()); set("clipY", clip.y());
    set("clipW", clip.width()); set("clipH", clip.height());
  }
  myOrder.clear();
  for (BarButton* b : order) myOrder << b;
  // The states first: a row made for a new item reads its own at once.
  if (states != myStates) { myStates = states; set("states", states); }
  if (items != myItems)   { myItems = items; set("items", items); }
  if (edges != myEdges)   { myEdges = edges; set("edges", edges); }
}

void DockFace::flash(BarButton* b) {
  if (!rootObject()) return;
  if (myTimer->isActive()) { myTimer->stop(); refresh(); }
  const int at = myOrder.indexOf(b);
  if (at >= 0) QMetaObject::invokeMethod(rootObject(), "flash", Q_ARG(QVariant, at));
}
