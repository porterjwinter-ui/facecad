#include "Timeline.hpp"
#include "Icons.hpp"
#include "Theme.hpp"

#include <QMouseEvent>
#include <QPainter>
#include <QTimer>
#include <QToolButton>
#include <QToolTip>

namespace {
constexpr int kHeight = 66;      // the steps, and under them the lane the groups' bars lie in
constexpr int kNode   = 32;
constexpr int kGap    = 10;      // wide enough for the slider to sit between two nodes
constexpr int kStep   = 28;      // pitch of the four step buttons
constexpr int kLeft   = 12 + kStep * 4 + 16;
constexpr int kBar    = 6;       // the slider's width
constexpr int kNodeY  = 8;
constexpr int kLaneY  = kNodeY + kNode + 6;     // the groups' lane
constexpr int kLaneH  = 14;
constexpr int kGrip   = 7;       // how near an end of a bar counts as its end

// The four step buttons are one joined control: a single outline, divided.
QRect stepRect(int i) { return QRect(12 + i * kStep, kNodeY, kStep, kNode); }
}  // namespace

const char* Timeline::iconFor(fc::FeatureKind k) {
  using K = fc::FeatureKind;
  switch (k) {
    case K::Box:             return "Box";
    case K::Cylinder:        return "Cylinder";
    case K::Sphere:          return "Sphere";
    case K::Torus:           return "Torus";
    case K::Cone:            return "Cylinder";
    case K::Wedge:           return "Box";
    case K::Cut:             return "operation-cut";
    case K::Fuse:            return "operation-join";
    case K::Intersect:       return "operation-intersect";
    case K::Fillet:
    case K::FilletEdges:     return "Fillet";
    case K::Chamfer:         return "Chamfer";
    case K::OffsetFace:      return "Press Pull";
    case K::Sketch:          return "Create Sketch";
    case K::Pad:             return "Extrude";
    case K::Revolve:         return "Revolve";
    case K::Loft:            return "Loft";
    case K::Sweep:           return "Sweep";
    case K::Coil:            return "Coil";
    case K::Pipe:            return "Pipe";
    case K::Mirror:          return "Mirror";
    case K::LinearPattern:   return "Rectangular Pattern";
    case K::CircularPattern: return "Circular Pattern";
    case K::Shell:           return "Shell";
    case K::Move:            return "Move/Copy";
    case K::Draft:           return "Draft";
    case K::Scale:           return "Scale";
    case K::SplitBody:       return "Split Body";
    case K::Thicken:         return "Thicken";
    case K::Hole:            return "Hole";
    case K::Import:          return "Insert Derive";
    case K::Canvas:          return "Canvas";
    case K::Combine:         return "Combine";
    case K::RemoveBody:      return "Remove";
    case K::DeleteFace:      return "Delete Face";
    case K::SplitFace:       return "Split Face";
    case K::PointHole:       return "Hole";
    case K::Emboss:          return "Emboss";
    case K::Rib:             return "Rib";
    case K::Thread:          return "Thread";
    case K::Pattern:         return "Rectangular Pattern";
    case K::Surface:         return "Patch";
    case K::SurfaceEdit:     return "Stitch";
    case K::Form:            return "Sphere";
    case K::Mesh:            return "Mesh";
    case K::Part:            return "Part";
    case K::Fit:             return "Part Fit";
    case K::ConstructionPlane: return "Offset Plane";
    case K::ConstructionAxis:  return "Axis Through Two Points";
    case K::ConstructionPoint: return "Point at Vertex";
  }
  return "Box";
}

Timeline::Timeline(fc::Document& doc, QWidget* parent) : QWidget(parent), myDoc(doc) {
  setMouseTracking(true);
  setFixedHeight(kHeight);
  myPlay = new QToolButton(this);
  myPlay->setText(QString::fromUtf8("\u25B6"));
  myPlay->setToolTip("Play the build");
  myPlay->setCursor(Qt::PointingHandCursor);
  myPlay->setFocusPolicy(Qt::NoFocus);
  myPlay->setFixedSize(30, 30);
  theme::sheet(myPlay, [] {
    return QString("QToolButton { background:%1; color:%2; border:1px solid %3; border-radius:9px; font-size:11px; }"
                   "QToolButton:hover { background:%4; }")
        .arg(theme::kSurface, theme::kText, theme::kNodeLine, theme::kHover);
  });
  connect(myPlay, &QToolButton::clicked, this, [this] { emit playRequested(); });
  myPlay->installEventFilter(this);
  // The pictures a scene shows are made in the colours of the moment.
  theme::follow(this, [this] { myPictures.clear(); update(); });
  // A rebuild in the background is shown once it has gone on this long.
  myBuildTimer = new QTimer(this);
  myBuildTimer->setSingleShot(true);
  myBuildTimer->setInterval(150);
  connect(myBuildTimer, &QTimer::timeout, this, [this] {
    if (myBuildFirst < 0) return;
    myBuildShown = true;
    update();
  });
  refresh();
}

void Timeline::resizeEvent(QResizeEvent*) {
  if (myPlay) myPlay->move(width() - 14 - myPlay->width(), kNodeY + (kNode - myPlay->height()) / 2);
}

// The play button: how it stands is part of what a scene draws.
bool Timeline::eventFilter(QObject* o, QEvent* e) {
  if (myFaced && o == myPlay) switch (e->type()) {
    case QEvent::Enter: case QEvent::Leave: case QEvent::Move:
    case QEvent::MouseButtonPress: case QEvent::MouseButtonRelease:
      update();
      break;
    default: break;
  }
  return QWidget::eventFilter(o, e);
}

QString Timeline::picture(const QString& name, int size) const {
  const QString key = QString("tl%1x%2").arg(qHash(name)).arg(size);
  QString& have = myPictures[key];
  if (have.isEmpty())
    have = qml::keepPixmap(key, icons::get(name, size).pixmap(QSize(size, size), devicePixelRatioF()));
  return have;
}

// Everything the strip shows, by the names qml/TimelineBar.qml knows it by.
// The same things paintEvent() draws, from the same numbers.
void Timeline::describe(QVariantMap& m) const {
  static const char* kStepIcon[4] = {"tl-begin", "tl-prev", "tl-next", "tl-end"};
  QVariantList steps;
  for (int i = 0; i < 4; ++i) steps << picture(kStepIcon[i], 16);
  m["steps"] = steps;
  m["stepX"] = stepRect(0).x();
  m["stepW"] = kStep;
  m["nodeY"] = kNodeY;
  m["nodeH"] = kNode;
  m["laneY"] = kLaneY;
  m["stepHover"] = myHoverStep;

  // (As they were when the design could last be looked at: this is asked for
  // at every paint, a rebuild in the background or not.)
  const std::size_t marker = markerNow();
  const std::size_t count = countNow();
  QString said;
  int saidRight = 0;
  if (count > 0) {
    const QString words = marker >= count
        ? QString("%1 step%2").arg(count).arg(count == 1 ? "" : "s")
        : QString("%1 / %2").arg(marker).arg(count);
    QFont f = font(); f.setPixelSize(12);
    const int w = QFontMetrics(f).horizontalAdvance(words);
    const int nodesEnd = kLeft + int(myNodes.size()) * (kNode + kGap) + 12;
    const int right = width() - 14 - (myPlay ? myPlay->width() + 10 : 0);
    if (right - w > nodesEnd) { said = words; saidRight = right; }
  }
  m["said"] = said;
  m["saidRight"] = saidRight;
  m["hint"] = myNodes.empty() ? QString("No steps yet") : QString();
  m["hintX"] = kLeft;

  QVariantList nodes, states;
  for (std::size_t i = 0; i < myNodes.size(); ++i) {
    const Node& n = myNodes[i];
    nodes << QVariantMap{{"x", n.rect.x()}, {"y", n.rect.y()}, {"w", n.rect.width()}, {"h", n.rect.height()},
                         {"icon", picture(n.icon, n.rect.width() - 10)}, {"stack", n.group >= 0},
                         {"badge", n.badge == Badge::Error ? 1 : n.badge == Badge::Warning ? 2
                                   : n.badge == Badge::Suppressed ? 3 : 0}};
    // 1 under the mouse, 2 selected, 4 not built (to the right of the slider);
    // while a rebuild runs in the background: 8 still to be built, 16 being built
    states << ((int(i) == myHover ? 1 : 0) | (n.id == mySelected ? 2 : 0) | (n.first >= marker ? 4 : 0) |
               buildStateOf(n));
  }
  m["nodes"] = nodes;
  m["states"] = states;

  QVariantList bars, barStates;
  for (std::size_t bi = 0; bi < myBrackets.size(); ++bi) {
    const Bracket& b = myBrackets[bi];
    const bool dragged = int(bi) == myDragBracket && myDragA >= 0 && myDragB >= myDragA;
    const QRect r = laneRect(dragged ? myDragA : b.firstNode, dragged ? myDragB : b.lastNode);
    bars << QVariantMap{{"x", r.x()}, {"y", r.y()}, {"w", r.width()}, {"h", r.height()}, {"name", b.name}};
    barStates << (int(bi) == myHoverBracket || dragged ? 1 : 0);
  }
  m["bars"] = bars;
  m["barStates"] = barStates;
  // A group being drawn: the steps it would take.
  QRect drawn;
  if (myNewFrom >= 0 && myDragA >= 0 && myDragB >= myDragA) drawn = laneRect(myDragA, myDragB);
  m["drawX"] = drawn.isValid() ? drawn.x() : -1;
  m["drawW"] = drawn.isValid() ? drawn.width() : 0;
  m["laneH"] = kLaneH;
  // Where a dragged feature would land, and the slider.
  m["dropX"] = myDraggingNode >= 0 && myDropSlot >= 0 ? slotX(visualSlot(std::size_t(myDropSlot))) : -1;
  m["markerX"] = slotX(visualSlot(marker));
  m["markerW"] = kBar;

  if (myPlay && !myPlay->isHidden()) {
    m["play"] = QVariantMap{{"x", myPlay->x()}, {"y", myPlay->y()}, {"w", myPlay->width()},
                            {"h", myPlay->height()}, {"text", myPlay->text()}};
    m["playState"] = (myPlay->underMouse() ? 1 : 0) | (myPlay->isDown() ? 2 : 0);
  } else {
    m["play"] = QVariantMap{{"x", 0}, {"y", 0}, {"w", 0}, {"h", 0}, {"text", QString()}};
    m["playState"] = 0;
  }
}

// ---------------------------------------------- a rebuild in the background

std::size_t Timeline::markerNow() const {
  if (!fc::Document::building()) {
    myCountSeen = myDoc.features().size();
    myMarkerSeen = myDoc.marker() ? myDoc.marker() : myCountSeen;
  }
  return myMarkerSeen;
}

std::size_t Timeline::countNow() const {
  markerNow();
  return myCountSeen;
}

int Timeline::buildStateOf(const Node& n) const {
  if (!myBuildShown || myBuildFirst < 0) return 0;
  const int first = int(n.first), last = int(n.last);
  if (last < myBuildFirst || first >= myBuildUpTo) return 0;      // kept as it was, or past the slider
  if (myBuildAt >= first && myBuildAt <= last) return 16;
  return first > myBuildAt ? 8 : 0;                               // still to come; or done
}

void Timeline::setBuild(int first, int at, int upTo, fc::FeatureId id) {
  const bool was = myBuildFirst >= 0, now = first >= 0;
  myBuildFirst = first;
  myBuildAt = at;
  myBuildUpTo = upTo;
  myBuildId = id;
  if (now && !was) {
    // Shown only if it goes on: a rebuild over in a moment would flicker.
    myBuildShown = false;
    myBuildTimer->start();
  } else if (!now) {
    myBuildTimer->stop();
    if (!myBuildShown) return;        // nothing was shown of it: nothing to take down
    myBuildShown = false;
    update();
    return;
  }
  if (myBuildShown) update();
}

void Timeline::showBuildNow() {
  myBuildTimer->stop();
  if (myBuildFirst < 0 || myBuildShown) return;
  myBuildShown = true;
  update();
}

QSize Timeline::sizeHint() const {
  return QSize(kLeft + int(myNodes.size() + 1) * (kNode + kGap), kHeight);
}

std::vector<Timeline::Group> Timeline::groupsOf(const fc::Document& doc) {
  std::vector<Group> out;
  const QStringList items = QString::fromStdString(doc.prop("timeline.groups")).split(';', Qt::SkipEmptyParts);
  for (const QString& it : items) {
    const QStringList f = it.split(',');
    if (f.size() < 4) continue;
    Group g;
    g.first = fc::FeatureId(f[0].toULongLong());
    g.last = fc::FeatureId(f[1].toULongLong());
    g.collapsed = f[2] == "1";
    g.name = QByteArray::fromPercentEncoding(f[3].toUtf8());
    out.push_back(g);
  }
  return out;
}

void Timeline::setGroups(fc::Document& doc, const std::vector<Group>& groups) {
  QStringList items;
  for (const auto& g : groups)
    items << QString("%1,%2,%3,%4").arg(g.first).arg(g.last).arg(g.collapsed ? 1 : 0)
                 .arg(QString::fromUtf8(g.name.toUtf8().toPercentEncoding()));
  doc.setProp("timeline.groups", items.join(';').toStdString());
}

std::size_t Timeline::visualSlot(std::size_t featureSlot) const {
  for (std::size_t k = 0; k < myNodes.size(); ++k) {
    if (featureSlot <= myNodes[k].first) return k;
    if (featureSlot <= myNodes[k].last) return k + 1;   // inside a collapsed group: after it
  }
  return myNodes.size();
}

void Timeline::refresh() {
  // The steps are read off the design: not while it is being rebuilt on
  // another thread. (Whoever asks is held until it is over: Build.hpp.)
  if (fc::Document::building()) return;
  myNodes.clear();
  myBrackets.clear();
  int x = kLeft;
  const int y = kNodeY;
  const auto groups = groupsOf(myDoc);
  const auto& feats = myDoc.features();
  for (std::size_t fi = 0; fi < feats.size(); ++fi) {
    const auto& f = feats[fi];
    // A collapsed group starting here is one node for all of it.
    int gi = -1;
    for (std::size_t g = 0; g < groups.size(); ++g)
      if (groups[g].first == f.id && groups[g].collapsed) gi = int(g);
    if (gi >= 0) {
      std::size_t last = fi;
      for (std::size_t j = fi; j < feats.size(); ++j) if (feats[j].id == groups[std::size_t(gi)].last) last = j;
      Node n;
      n.id = f.id;
      n.label = groups[std::size_t(gi)].name;
      n.icon = "browser-folder";
      n.rect = QRect(x, y, kNode, kNode);
      n.badge = Badge::None;
      for (std::size_t j = fi; j <= last; ++j)
        if (!feats[j].error.empty()) n.badge = Badge::Error;
      n.tip = QString("%1  (%2)\nDouble-click: open").arg(n.label).arg(last - fi + 1);
      n.first = fi; n.last = last; n.group = gi;
      myNodes.push_back(n);
      x += kNode + kGap;
      fi = last;
      continue;
    }
    Node n;
    n.first = n.last = fi;
    n.id = f.id;
    n.label = QString::fromStdString(f.name);
    n.icon = iconFor(f.kind);
    n.rect = QRect(x, y, kNode, kNode);
    n.badge = !f.error.empty()                          ? Badge::Error
            : f.lastResolve == fc::Confidence::Ambiguous ||
              f.lastResolve == fc::Confidence::Lost      ? Badge::Warning
            : f.suppressed                               ? Badge::Suppressed
                                                         : Badge::None;
    n.tip = n.label;
    if (!f.error.empty()) n.tip += "\n" + QString::fromStdString(f.error);
    else if (f.lastResolve == fc::Confidence::Lost)
      n.tip += "\nReference lost\nDouble-click: pick it again";
    else if (f.lastResolve == fc::Confidence::Ambiguous)
      n.tip += "\nReference unclear\nDouble-click: pick it again";
    else if (f.suppressed) n.tip += "\nTurned off";
    else n.tip += "\nDouble-click: edit";
    myNodes.push_back(n);
    x += kNode + kGap;
  }
  // Open groups: a bracket under their nodes.
  for (std::size_t g = 0; g < groups.size(); ++g) {
    if (groups[g].collapsed) continue;
    int a = -1, b = -1;
    for (std::size_t k = 0; k < myNodes.size(); ++k) {
      if (myNodes[k].group >= 0) continue;
      if (myNodes[k].id == groups[g].first) a = int(k);
      if (myNodes[k].id == groups[g].last) b = int(k);
    }
    if (a >= 0 && b >= a) myBrackets.push_back({a, b, groups[g].name, int(g)});
  }
  bool still = false;
  for (const Node& n : myNodes) if (n.id == mySelected) still = true;
  if (!still) mySelected = 0;
  updateGeometry();
  update();
}

void Timeline::setSelected(fc::FeatureId id) {
  if (mySelected == id) return;
  mySelected = id;
  update();
}

QRect Timeline::nodeRect(fc::FeatureId id) const {
  for (const Node& n : myNodes) if (n.id == id) return n.rect;
  return QRect();
}

int Timeline::slotX(std::size_t slot) const {
  return kLeft + int(slot) * (kNode + kGap) - kGap / 2;
}

int Timeline::markerX() const {
  return slotX(visualSlot(myDoc.marker() ? myDoc.marker() : myDoc.features().size()));
}

// The FEATURE slot (0..number of features) at x.
std::size_t Timeline::slotAt(int x) const {
  if (x <= kLeft) return 0;
  const std::size_t v = std::min<std::size_t>(std::size_t((x - kLeft + (kNode + kGap) / 2) / (kNode + kGap)), myNodes.size());
  return v < myNodes.size() ? myNodes[v].first : myDoc.features().size();
}

int Timeline::nodeIndexAt(const QPoint& p) const {
  for (std::size_t i = 0; i < myNodes.size(); ++i)
    if (myNodes[i].rect.contains(p)) return int(i);
  return -1;
}

bool Timeline::onMarker(const QPoint& p) const {
  // The slider is its own thing to grab: a bar BETWEEN two nodes, never on one.
  return std::abs(p.x() - markerX()) <= kBar;
}

int Timeline::stepButtonAt(const QPoint& p) const {
  for (int i = 0; i < 4; ++i)
    if (stepRect(i).contains(p)) return i;
  return -1;
}

void Timeline::paintEvent(QPaintEvent*) {
  if (myFaced) {
    // Drawn by the scene over the strip: only the ground it stands on here.
    {
      QPainter g(this);
      g.fillRect(rect(), QColor(theme::kSurface));
      g.setPen(QColor(theme::kLine));
      g.drawLine(0, 0, width(), 0);
    }
    emit painted();
    return;
  }
  QPainter g(this);
  g.setRenderHint(QPainter::Antialiasing, true);
  g.fillRect(rect(), QColor(theme::kSurface));
  g.setPen(QColor(theme::kLine));
  g.drawLine(0, 0, width(), 0);

  const int radius = 9;
  static const char* kStepIcon[4] = {"tl-begin", "tl-prev", "tl-next", "tl-end"};
  {
    const QRectF all = QRectF(stepRect(0).united(stepRect(3))).adjusted(0.5, 0.5, -0.5, -0.5);
    g.setPen(QPen(QColor(theme::kNodeLine), 1));
    g.setBrush(QColor(theme::kSurface));
    g.drawRoundedRect(all, radius, radius);
    g.setPen(QPen(QColor(theme::kLine), 1));
    for (int i = 1; i < 4; ++i)
      g.drawLine(QPointF(stepRect(i).left() + 0.5, all.top() + 1), QPointF(stepRect(i).left() + 0.5, all.bottom() - 1));
    for (int i = 0; i < 4; ++i) {
      const QPoint c = stepRect(i).center();
      icons::paintGlyph(g, kStepIcon[i], QRect(c.x() - 7, c.y() - 7, 16, 16));
    }
  }

  const std::size_t marker = markerNow();
  const std::size_t count = countNow();
  // How far the model is built, in words, at the far end of the strip.
  if (count > 0) {
    const QString said = marker >= count
        ? QString("%1 step%2").arg(count).arg(count == 1 ? "" : "s")
        : QString("%1 / %2").arg(marker).arg(count);
    QFont f = font(); f.setPixelSize(12); g.setFont(f);
    const int w = QFontMetrics(f).horizontalAdvance(said);
    const int nodesEnd = kLeft + int(myNodes.size()) * (kNode + kGap) + 12;
    // Left of the play button, which is at the very end.
    const int right = width() - 14 - (myPlay ? myPlay->width() + 10 : 0);
    if (right - w > nodesEnd) {
      g.setPen(QColor(theme::kTextDim));
      g.drawText(QRect(right - w, 0, w, kLaneY), Qt::AlignVCenter | Qt::AlignLeft, said);
    }
  }
  if (myNodes.empty()) {
    g.setPen(QColor(theme::kTextDim));
    QFont f = font(); f.setPixelSize(12); g.setFont(f);
    g.drawText(QRect(kLeft, 0, width() - kLeft, kLaneY), Qt::AlignVCenter | Qt::AlignLeft,
               "No steps yet");
  }

  for (std::size_t i = 0; i < myNodes.size(); ++i) {
    const Node& n = myNodes[i];
    const bool rolledOut = n.first >= marker;      // not built: to the right of the slider
    const bool hot = int(i) == myHover;
    const bool sel = n.id == mySelected;
    const bool off = n.badge == Badge::Suppressed;
    const QRectF r = QRectF(n.rect).adjusted(0.5, 0.5, -0.5, -0.5);

    // A collapsed group is a stack: a second sheet shows behind it.
    if (n.group >= 0) {
      g.setPen(QPen(QColor(rolledOut ? theme::kNodeDim : theme::kNodeLine), 1));
      g.setBrush(QColor(theme::kSurface));
      g.drawRoundedRect(r.translated(3, -3), radius, radius);
    }

    // Every node is an outlined box in both themes; what is not built yet is
    // the same box, greyed.
    QPen line(QColor(n.badge == Badge::Error   ? theme::kError
                   : n.badge == Badge::Warning ? theme::kWarn
                   : sel                       ? theme::kAccent
                   : rolledOut                 ? theme::kNodeDim
                   : off                       ? theme::kTextDim
                                               : theme::kNodeLine),
              sel || n.badge == Badge::Error || n.badge == Badge::Warning ? 2 : 1);
    if (off) line.setStyle(Qt::DashLine);
    g.setPen(line);
    g.setBrush(off ? QBrush(Qt::NoBrush)
                   : QBrush(QColor(sel ? theme::kActive : hot ? theme::kHover
                                 : rolledOut ? theme::kSunken
                                 : n.group >= 0 ? theme::kBase : theme::kSurface)));
    g.drawRoundedRect(r, radius, radius);

    g.setOpacity(rolledOut ? 0.35 : (off ? 0.55 : 1.0));
    icons::paintGlyph(g, n.icon, n.rect.adjusted(5, 5, -5, -5));
    g.setOpacity(1.0);
    if (off) {
      g.setPen(QPen(QColor(theme::kTextDim), 1.4));
      g.drawLine(n.rect.bottomLeft() + QPoint(4, -4), n.rect.topRight() + QPoint(-4, 4));
    }
    if (n.badge == Badge::Error || n.badge == Badge::Warning) {
      g.setBrush(QColor(n.badge == Badge::Error ? theme::kError : theme::kWarn));
      g.setPen(QPen(QColor(theme::kSurface), 1.5));
      g.drawEllipse(QPoint(n.rect.right() - 2, n.rect.top() + 2), 4, 4);
    }
  }

  // Open groups: a bar under their run of steps, with the name. Its ends are
  // handles: drag one along the steps to take more in or let some out. The
  // arrow at its start folds the group to one box; the x at its end takes the
  // group away (the steps stay).
  QFont small = font();
  small.setPixelSize(10);
  for (std::size_t bi = 0; bi < myBrackets.size(); ++bi) {
    const Bracket& b = myBrackets[bi];
    const bool dragged = int(bi) == myDragBracket && myDragA >= 0 && myDragB >= myDragA;
    const QRect r = laneRect(dragged ? myDragA : b.firstNode, dragged ? myDragB : b.lastNode);
    const bool hot = int(bi) == myHoverBracket || dragged;
    QColor fill(theme::kAccent);
    fill.setAlpha(hot ? 60 : 34);
    g.setPen(QPen(QColor(theme::kAccent), hot ? 1.6 : 1.1));
    g.setBrush(fill);
    g.drawRoundedRect(QRectF(r).adjusted(0.5, 0.5, -0.5, -0.5), 5, 5);
    // The handles at its ends.
    g.setPen(Qt::NoPen);
    g.setBrush(QColor(theme::kAccent));
    g.drawRoundedRect(QRectF(r.left() + 2, r.top() + 3, 2.5, r.height() - 6), 1.2, 1.2);
    g.drawRoundedRect(QRectF(r.right() - 4, r.top() + 3, 2.5, r.height() - 6), 1.2, 1.2);
    g.setFont(small);
    g.setPen(QColor(theme::kAccentHi));
    const bool roomy = r.width() >= 70;
    const QRect text = r.adjusted(9, 0, roomy ? -22 : -8, 0);
    g.drawText(text, Qt::AlignVCenter | Qt::AlignLeft,
               QFontMetrics(small).elidedText(QString::fromUtf8("\u25BE ") + b.name, Qt::ElideRight, text.width()));
    if (roomy && hot) g.drawText(QRect(r.right() - 20, r.top(), 14, r.height()), Qt::AlignCenter, QString::fromUtf8("\u00D7"));
  }
  // A group being drawn: the steps it would take.
  if (myNewFrom >= 0 && myDragA >= 0 && myDragB >= myDragA) {
    const QRect r = laneRect(myDragA, myDragB);
    g.setPen(QPen(QColor(theme::kAccent), 1.4, Qt::DashLine));
    g.setBrush(Qt::NoBrush);
    g.drawRoundedRect(QRectF(r).adjusted(0.5, 0.5, -0.5, -0.5), 5, 5);
  }
  g.setFont(font());

  // Where a dragged feature would land.
  if (myDraggingNode >= 0 && myDropSlot >= 0) {
    const int x = slotX(visualSlot(std::size_t(myDropSlot)));
    g.setPen(QPen(QColor(theme::kCreate), 2));
    g.drawLine(x, 4, x, kLaneY - 2);
  }

  // The slider: a solid bar standing between the last built node and the
  // first one that is not, taller than the nodes and with a grip, so it reads
  // as a different kind of thing from the boxes either side of it.
  const int mx = slotX(visualSlot(marker));
  g.setPen(Qt::NoPen);
  g.setBrush(QColor(theme::kAccentDim));
  g.drawRoundedRect(QRectF(mx - kBar / 2.0, 3, kBar, kLaneY - 6), 3, 3);
  g.setPen(QPen(QColor(theme::kTextOnAcc), 1));
  for (int k = -1; k <= 1; ++k)
    g.drawLine(QPointF(mx - 1.5, kLaneY / 2.0 + k * 4), QPointF(mx + 1.5, kLaneY / 2.0 + k * 4));
}

// The bar of a group: under its steps, from the first to the last.
QRect Timeline::laneRect(int firstNode, int lastNode) const {
  const QRect a = myNodes[std::size_t(firstNode)].rect, b = myNodes[std::size_t(lastNode)].rect;
  return QRect(a.left() - 3, kLaneY, b.right() - a.left() + 7, kLaneH);
}

// The step whose column x is in (or is nearest), counting only single steps.
int Timeline::nodeNear(int x) const {
  int best = -1, far = 1 << 30;
  for (std::size_t k = 0; k < myNodes.size(); ++k) {
    if (myNodes[k].group >= 0) continue;
    const int d = std::abs(myNodes[k].rect.center().x() - x);
    if (d < far) { far = d; best = int(k); }
  }
  return best;
}

// Which bar is at p, and which part of it: 1 its start, 2 its end, 3 the
// fold arrow, 4 the x, 0 the rest.
int Timeline::bracketAt(const QPoint& p, int& part) const {
  if (p.y() < kLaneY - 2 || p.y() > kLaneY + kLaneH + 2) return -1;
  for (std::size_t bi = 0; bi < myBrackets.size(); ++bi) {
    const QRect r = laneRect(myBrackets[bi].firstNode, myBrackets[bi].lastNode);
    if (p.x() < r.left() - kGrip || p.x() > r.right() + kGrip) continue;
    part = p.x() <= r.left() + kGrip - 2 ? 1
         : p.x() >= r.right() - kGrip + 2 ? 2
         : p.x() <= r.left() + 22 ? 3
         : r.width() >= 70 && p.x() >= r.right() - 22 ? 4 : 0;
    return int(bi);
  }
  return -1;
}

void Timeline::mousePressEvent(QMouseEvent* e) {
  myPress = e->pos();
  if (e->button() == Qt::LeftButton && e->pos().y() >= kLaneY - 2) {
    // In the groups' lane: an end of a bar is dragged, its arrow folds it,
    // its x removes it; under steps that are in no group, a drag draws one.
    int part = 0;
    const int bi = bracketAt(e->pos(), part);
    if (bi >= 0) {
      const Bracket& b = myBrackets[std::size_t(bi)];
      if (part == 1 || part == 2) { myDragBracket = bi; myDragEnd = part; myDragA = b.firstNode; myDragB = b.lastNode; }
      else if (part == 3) emit groupToggled(b.group);
      else if (part == 4) emit groupRemoveRequested(b.group);
      update();
      return;
    }
    const int k = nodeNear(e->pos().x());
    if (k >= 0 && std::abs(myNodes[std::size_t(k)].rect.center().x() - e->pos().x()) <= (kNode + kGap) / 2) {
      myNewFrom = k;
      myDragA = myDragB = k;
      update();
    }
    return;
  }
  const int step = stepButtonAt(e->pos());
  if (e->button() == Qt::LeftButton && step >= 0) {
    const std::size_t n = myDoc.features().size();
    const std::size_t cur = myDoc.marker() ? myDoc.marker() : n;
    std::size_t to = cur;
    if (step == 0) to = n ? 1 : 0;
    else if (step == 1) to = cur > 1 ? cur - 1 : cur;
    else if (step == 2) to = std::min(cur + 1, n);
    else to = n;
    emit markerMoved(to);
    return;
  }
  const int i = nodeIndexAt(e->pos());
  if (e->button() == Qt::RightButton) {
    if (i >= 0 && myNodes[std::size_t(i)].group >= 0) {
      emit groupMenuRequested(myNodes[std::size_t(i)].group, e->globalPosition().toPoint());
      return;
    }
    if (i >= 0) {
      setSelected(myNodes[std::size_t(i)].id);
      emit featureActivated(myNodes[std::size_t(i)].id);
      emit featureMenuRequested(myNodes[std::size_t(i)].id, e->globalPosition().toPoint());
    }
    return;
  }
  if (e->button() != Qt::LeftButton) return;
  if (i < 0 && onMarker(e->pos())) { myDraggingMarker = true; return; }  if (i >= 0) {
    // A collapsed group is not dragged as one feature.
    myDraggingNode = myNodes[std::size_t(i)].group >= 0 ? -1 : i;
    myDropSlot = -1;
    setSelected(myNodes[std::size_t(i)].id);
    emit featureActivated(myNodes[std::size_t(i)].id);
  } else {
    setSelected(0);
  }
}

void Timeline::mouseMoveEvent(QMouseEvent* e) {
  {
    const int step = e->buttons() == Qt::NoButton ? stepButtonAt(e->pos()) : -1;
    if (step != myHoverStep) { myHoverStep = step; update(); }
  }
  if ((myDragBracket >= 0 || myNewFrom >= 0) && (e->buttons() & Qt::LeftButton)) {
    const int k = nodeNear(e->pos().x());
    if (k >= 0) {
      if (myNewFrom >= 0) { myDragA = std::min(myNewFrom, k); myDragB = std::max(myNewFrom, k); }
      else if (myDragEnd == 1) myDragA = std::min(k, myDragB);
      else myDragB = std::max(k, myDragA);
      update();
    }
    return;
  }
  {
    // Over the lane: which bar, and what the cursor would do to it.
    int part = 0;
    const int bi = bracketAt(e->pos(), part);
    if (bi != myHoverBracket) { myHoverBracket = bi; update(); }
    if (bi >= 0) {
      setCursor(part == 1 || part == 2 ? Qt::SizeHorCursor : part == 0 ? Qt::ArrowCursor : Qt::PointingHandCursor);
      QToolTip::showText(e->globalPosition().toPoint(),
                         part == 1 || part == 2 ? QString("Drag to take steps in or out")
                         : part == 3 ? QString("Fold") : part == 4 ? QString("Ungroup") : QString("Double-click to rename"), this);
      if (myHover >= 0) { myHover = -1; emit featureHovered(0, QRect()); }
      return;
    }
    if (e->pos().y() >= kLaneY - 2 && !myNodes.empty()) {
      setCursor(Qt::CrossCursor);
      QToolTip::showText(e->globalPosition().toPoint(), "Drag under the steps to group them", this);
      if (myHover >= 0) { myHover = -1; emit featureHovered(0, QRect()); update(); }
      return;
    }
  }
  if (myDraggingMarker) {
    // At least one feature stays built: rolling back to before everything is
    // an empty canvas with nothing to click.
    emit markerMoved(std::max<std::size_t>(slotAt(e->pos().x()), myDoc.features().empty() ? 0 : 1));
    return;
  }
  if (myDraggingNode >= 0 && (e->buttons() & Qt::LeftButton)) {
    if (std::abs(e->pos().x() - myPress.x()) > kNode / 2) {
      myDropSlot = int(slotAt(e->pos().x()));
      update();
    }
    return;
  }
  const int i = nodeIndexAt(e->pos());
  if (i != myHover) {
    myHover = i;
    update();
    // A step says what it is on a card above it; a group keeps its tip.
    const bool step = i >= 0 && myNodes[std::size_t(i)].group < 0;
    const QRect box = step ? myNodes[std::size_t(i)].rect : QRect();
    emit featureHovered(step ? myNodes[std::size_t(i)].id : 0,
                        step ? QRect(mapToGlobal(box.topLeft()), box.size()) : QRect());
  }
  setCursor(i >= 0 || stepButtonAt(e->pos()) >= 0 ? Qt::PointingHandCursor
            : onMarker(e->pos()) ? Qt::SizeHorCursor : Qt::ArrowCursor);
  if (i >= 0 && myNodes[std::size_t(i)].group >= 0) QToolTip::showText(e->globalPosition().toPoint(), myNodes[std::size_t(i)].tip, this);
  else if (stepButtonAt(e->pos()) >= 0) {
    static const char* tips[4] = {"Roll back to the first feature", "Step back one feature",
                                  "Step forward one feature", "Roll to the end"};
    QToolTip::showText(e->globalPosition().toPoint(), tips[stepButtonAt(e->pos())], this);
  }
}

void Timeline::mouseReleaseEvent(QMouseEvent*) {
  if (myDragBracket >= 0) {
    const Bracket b = myBrackets[std::size_t(myDragBracket)];
    const int a = myDragA, z = myDragB;
    myDragBracket = -1;
    myDragA = myDragB = -1;
    if (a >= 0 && z >= a && (a != b.firstNode || z != b.lastNode))
      emit groupRangeChanged(b.group, myNodes[std::size_t(a)].id, myNodes[std::size_t(z)].id);
    update();
    return;
  }
  if (myNewFrom >= 0) {
    const int a = myDragA, z = myDragB;
    myNewFrom = -1;
    myDragA = myDragB = -1;
    if (a >= 0 && z > a) emit groupRequested(myNodes[std::size_t(a)].id, myNodes[std::size_t(z)].id);
    update();
    return;
  }
  if (myDraggingMarker) { myDraggingMarker = false; return; }
  if (myDraggingNode >= 0) {
    if (myDropSlot >= 0) {
      // A slot is BETWEEN nodes; convert to the index the feature ends up at.
      std::size_t to = std::size_t(myDropSlot);
      const std::size_t from = myNodes[std::size_t(myDraggingNode)].first;
      if (to > from) --to;
      if (to != from)
        emit featureReordered(myNodes[std::size_t(myDraggingNode)].id, to);
    }
    myDraggingNode = -1;
    myDropSlot = -1;
    update();
  }
}

void Timeline::leaveEvent(QEvent*) {
  if (myHover >= 0) emit featureHovered(0, QRect());
  myHover = -1;
  myHoverStep = -1;
  update();
}

void Timeline::mouseDoubleClickEvent(QMouseEvent* e) {
  {
    int part = 0;
    const int bi = bracketAt(e->pos(), part);
    if (bi >= 0) {
      myDragBracket = -1;
      if (part == 0) emit groupRenameRequested(myBrackets[std::size_t(bi)].group);
      return;
    }
    if (e->pos().y() >= kLaneY - 2) return;
  }
  const int i = nodeIndexAt(e->pos());
  if (i >= 0) {
    myDraggingNode = -1;
    myDraggingMarker = false;
    if (myNodes[std::size_t(i)].group >= 0) { emit groupToggled(myNodes[std::size_t(i)].group); return; }
    emit featureEditRequested(myNodes[std::size_t(i)].id);
  }
}

// ---------------------------------------------------------------------------

TimelineFace::TimelineFace(Timeline* timeline)
    : QmlCard("TimelineBar.qml", timeline->parentWidget()), myTimeline(timeline) {
  // Looked at, not touched: every press, drag and hover goes to the widget
  // underneath.
  setAttribute(Qt::WA_TransparentForMouseEvents, true);
  if (!rootObject()) return;         // the scene did not load: the widget draws itself
  timeline->installEventFilter(this);
  connect(timeline, &Timeline::painted, this, &TimelineFace::refresh);
  // Colours the scenes' common theme does not carry.
  theme::follow(this, [this] {
    set("nodeLine", QString(theme::kNodeLine));
    set("nodeDim", QString(theme::kNodeDim));
    set("warn", QString(theme::kWarn));
    set("accentDim", QString(theme::kAccentDim));
    set("onAccent", QString(theme::kTextOnAcc));
  });
  timeline->setFaced(true);
  place();
  refresh();
}

bool TimelineFace::eventFilter(QObject* o, QEvent* e) {
  if (o == myTimeline) switch (e->type()) {
    case QEvent::Move: case QEvent::Resize: case QEvent::Show: case QEvent::Hide:
      place();
      break;
    default: break;
  }
  return QmlCard::eventFilter(o, e);
}

// Exactly over the widget.
void TimelineFace::place() {
  if (!rootObject() || !myTimeline) return;
  set("stripWidth", myTimeline->width());
  set("stripHeight", myTimeline->height());
  move(myTimeline->pos());
  setVisible(!myTimeline->isHidden());
}

// The widget is being painted: whatever it would have drawn differently is
// handed to the scene now, so a picture taken of the window this moment shows
// the strip as it is.
void TimelineFace::refresh() {
  if (!rootObject() || !myTimeline) return;
  QVariantMap now;
  myTimeline->describe(now);
  // The states before the rows they belong to: a row made for a new item
  // reads its own at once.
  for (const char* first : {"states", "barStates"})
    if (now.value(first) != myShown.value(first)) set(first, now.value(first));
  for (auto it = now.constBegin(); it != now.constEnd(); ++it)
    if (!myShown.contains(it.key()) || myShown.value(it.key()) != it.value())
      set(it.key().toLatin1().constData(), it.value());
  myShown = now;
}
