#include "AppearancePanel.hpp"
#include "Build.hpp"

#include "Preferences.hpp"
#include "Refs.hpp"
#include "Theme.hpp"
#include "Viewport.hpp"

#include <QAbstractButton>
#include <QButtonGroup>
#include <QColorDialog>
#include <QEvent>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QKeyEvent>
#include <QLabel>
#include <QPainter>
#include <QPainterPath>
#include <QPushButton>
#include <QShortcut>
#include <QTimer>
#include <QVBoxLayout>

#include <algorithm>

namespace {

// One look, as a tile to click. A plain colour is a flat tile; glass is the
// same tint with what is behind it showing through and a bright streak
// across it, so the two rows read apart at a glance. "None" is an empty tile
// with a stroke through it.
class Swatch : public QAbstractButton {
public:
  Swatch(const Appearance& a, QWidget* parent) : QAbstractButton(parent), myLook(a) {
    setCheckable(true);
    setCursor(Qt::PointingHandCursor);
    setFixedSize(40, 34);
    setToolTip(a.valid() ? a.name : QString("None: take the appearance off"));
  }
  const Appearance& look() const { return myLook; }

protected:
  void enterEvent(QEnterEvent*) override { myHover = true; update(); }
  void leaveEvent(QEvent*) override { myHover = false; update(); }
  void paintEvent(QPaintEvent*) override {
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing, true);
    const QRectF r = QRectF(rect()).adjusted(3.5, 3.5, -3.5, -3.5);
    QPainterPath tile;
    tile.addRoundedRect(r, 7, 7);
    if (!myLook.valid()) {
      p.fillPath(tile, QColor(theme::kField));
      p.setPen(QPen(QColor(theme::kTextDim), 1.6, Qt::SolidLine, Qt::RoundCap));
      p.drawLine(r.bottomLeft() + QPointF(6, -5), r.topRight() + QPointF(-6, 5));
    } else if (myLook.glass) {
      // What is behind it: a light and a dark half, seen through the tint.
      p.save();
      p.setClipPath(tile);
      p.fillRect(r, QColor("#f4f6f8"));
      p.fillRect(QRectF(r.center().x(), r.top(), r.width() / 2, r.height()), QColor("#59616b"));
      QColor tint = myLook.colour;
      tint.setAlphaF(1.0 - myLook.transparency());
      p.fillRect(r, tint);
      // The gloss: a soft bright band from the top left.
      QLinearGradient shine(r.topLeft(), r.bottomRight());
      shine.setColorAt(0.00, QColor(255, 255, 255, 190));
      shine.setColorAt(0.28, QColor(255, 255, 255, 40));
      shine.setColorAt(0.50, QColor(255, 255, 255, 0));
      p.fillRect(r, shine);
      p.restore();
    } else {
      p.fillPath(tile, myLook.colour);
    }
    // Its edge; the look in hand has the accent round it.
    const bool on = isChecked();
    p.setBrush(Qt::NoBrush);
    p.setPen(QPen(QColor(on ? theme::kAccent : myHover ? theme::kAccentHi : theme::kLine), on ? 2.4 : 1.2));
    p.drawPath(tile);
    if (on) {
      p.setPen(QPen(QColor(theme::kAccent), 1.2));
      p.drawRoundedRect(QRectF(rect()).adjusted(0.8, 0.8, -0.8, -0.8), 9.5, 9.5);
    }
  }

private:
  Appearance myLook;
  bool myHover = false;
};

}  // namespace

AppearancePanel::AppearancePanel(Viewport* vp, QWidget* parent) : QFrame(parent), myVp(vp) {
  setObjectName("appearancePanel");
  setAttribute(Qt::WA_NoMousePropagation, true);
  setFixedWidth(262);
  // Through theme::sheet(), so the card changes with the mode while it is up.
  theme::sheet(this, [] {
    return QString(
        "#appearancePanel { background:%1; border:1px solid %2; border-radius:14px; }"
        "QLabel { color:%3; }"
        "QPushButton#applyTo { padding:6px 10px; border-radius:8px; border:1px solid %4; background:%5; color:%6; }"
        "QPushButton#applyTo:checked { border:2px solid %7; background:%8; color:%6; }")
        .arg(theme::kSurface, theme::kLine, theme::kTextDim, theme::kBorder, theme::kField, theme::kText,
             theme::kAccent, theme::kActive);
  });

  auto* col = new QVBoxLayout(this);
  col->setContentsMargins(14, 12, 14, 12);
  col->setSpacing(9);

  auto* head = new QHBoxLayout;
  auto* title = new QLabel("Appearance", this);
  theme::sheet(title, [] { return QString("color:%1; font-size:15px; font-weight:600;").arg(theme::kText); });
  auto* done = new QPushButton("Done", this);
  done->setToolTip("Close (Esc)");
  head->addWidget(title, 1);
  head->addWidget(done);
  col->addLayout(head);
  connect(done, &QPushButton::clicked, this, [this] { end(); });

  // Bodies or faces: what a click on the model puts the look on.
  auto* applyTo = new QHBoxLayout;
  applyTo->setSpacing(6);
  auto* bodies = new QPushButton("Bodies", this);
  auto* faces = new QPushButton("Faces", this);
  for (QPushButton* b : {bodies, faces}) {
    b->setObjectName("applyTo");
    b->setCheckable(true);
    b->setCursor(Qt::PointingHandCursor);
    applyTo->addWidget(b, 1);
  }
  bodies->setToolTip("A click on the model paints the whole body it is on");
  faces->setToolTip("A click on the model paints that one face");
  bodies->setChecked(true);
  auto* group = new QButtonGroup(this);
  group->setExclusive(true);
  group->addButton(bodies);
  group->addButton(faces);
  myBodiesBtn = bodies;
  myFacesBtn = faces;
  col->addLayout(applyTo);
  connect(bodies, &QPushButton::clicked, this, [this] { setFaces(false); });
  connect(faces, &QPushButton::clicked, this, [this] { setFaces(true); });

  auto addRow = [&](const QString& caption, bool glass) {
    col->addWidget(new QLabel(caption, this));
    auto* grid = new QGridLayout;
    grid->setContentsMargins(0, 0, 0, 0);
    grid->setSpacing(6);
    int i = 0;
    for (const Appearance& a : appearances()) {
      if (a.glass != glass) continue;
      auto* s = new Swatch(a, this);
      grid->addWidget(s, i / 5, i % 5);
      ++i;
      mySwatches.emplace_back(s, a);
      connect(s, &QAbstractButton::clicked, this, [this, a] { choose(a); });
    }
    col->addLayout(grid);
  };
  addRow("Colour", false);
  addRow("Glass", true);

  // Off again, and a colour of your own.
  auto* foot = new QHBoxLayout;
  foot->setSpacing(8);
  auto* none = new Swatch(Appearance(), this);
  mySwatches.emplace_back(none, Appearance());
  connect(none, &QAbstractButton::clicked, this, [this] { choose(Appearance()); });
  auto* noneText = new QLabel("None", this);
  auto* other = new QPushButton("Other…", this);
  other->setToolTip("A plain colour of your own choosing");
  foot->addWidget(none);
  foot->addWidget(noneText);
  foot->addStretch(1);
  foot->addWidget(other);
  col->addLayout(foot);
  connect(other, &QPushButton::clicked, this, [this] {
    const QColor c = QColorDialog::getColor(myBrush.valid() ? myBrush.colour : QColor("#9aa4b1"), window(),
                                            "Appearance", QColorDialog::DontUseNativeDialog);
    if (c.isValid()) choose(Appearance{QString(), c, false});
  });

  myHint = new QLabel(this);
  myHint->hide();

  // Esc closes it, with the keyboard in the card or on the canvas.
  auto* esc = new QShortcut(QKeySequence(Qt::Key_Escape), this);
  esc->setContext(Qt::WidgetWithChildrenShortcut);
  connect(esc, &QShortcut::activated, this, [this] { end(); });
  if (myVp) myVp->installEventFilter(this);
  hide();
}

bool AppearancePanel::eventFilter(QObject* o, QEvent* e) {
  if (o == myVp && myOpen) {
    if (e->type() == QEvent::Resize) place();
    else if (e->type() == QEvent::KeyPress && static_cast<QKeyEvent*>(e)->key() == Qt::Key_Escape) { end(); return true; }
  }
  return QFrame::eventFilter(o, e);
}

void AppearancePanel::place() {
  if (!parentWidget()) return;
  adjustSize();
  // Top right, under the view cube (and its arrows) when that is shown.
  const int m = 12;
  move(parentWidget()->width() - width() - m, prefs().viewCube ? 160 : m);
  raise();
}

void AppearancePanel::open() {
  if (myOpen || !myVp) { if (myOpen) raise(); return; }
  myOpen = true;
  myLast.clear();
  // What is selected says what is meant: faces picked, it opens on Faces.
  bool anyFace = false, anyBody = false;
  for (const auto& k : myVp->selectionKeys()) {
    anyFace |= refs::isCell(k) && k.kind == fc::Kind::Face;
    anyBody |= refs::isBody(k);
  }
  if (anyFace && !anyBody) myFaces = true;
  else if (anyBody) myFaces = false;
  myVp->setPickHandler([this](bool hit, const fc::ElementKey& k, Qt::KeyboardModifiers) { onPick(hit, k); });
  retarget();
  restyle();
  show();
  place();
}

void AppearancePanel::end() {
  if (!myOpen) return;
  myOpen = false;
  myArmed = false;
  myBrush = Appearance();
  myLast.clear();
  myPending.clear();
  if (myVp) {
    myVp->setPickHandler({});
    myVp->setAccepts(cmd::Accepts::Any);
    myVp->setHint(QString());
  }
  hide();
  emit closed();
}

void AppearancePanel::setFaces(bool faces) {
  myFaces = faces;
  myLast.clear();
  myPending.clear();
  if (myOpen) retarget();
  restyle();
}

// What the cursor finds, and the line on the canvas saying what a click does.
void AppearancePanel::retarget() {
  if (!myVp) return;
  myVp->setAccepts(myFaces ? cmd::Accepts::Face : cmd::Accepts::Body);
  const QString what = myFaces ? "a face" : "a body";
  const QString look = !myArmed ? QString() : myBrush.valid() ? appearanceLabel(myBrush) : QString("None");
  const QString dot = QString::fromUtf8("  ·  ");
  myVp->setHint(myArmed ? QString("%1: %2").arg(look, what) + dot + "hold: behind"
                        : QString("Pick a look"));
  // The card itself says nothing more: the line on the canvas has it.
  if (myHint) myHint->hide();
}

void AppearancePanel::restyle() {
  if (myBodiesBtn) myBodiesBtn->setChecked(!myFaces);
  if (myFacesBtn) myFacesBtn->setChecked(myFaces);
  for (auto& [button, look] : mySwatches) button->setChecked(myArmed && look == myBrush);
}

QAbstractButton* AppearancePanel::swatch(const QString& name) const {
  for (const auto& [button, look] : mySwatches)
    if ((name == "None" && !look.valid()) || (look.valid() && look.name == name)) return button;
  return nullptr;
}

// The bodies or faces among what is selected on the canvas.
std::vector<fc::ElementKey> AppearancePanel::selectedTargets() const {
  std::vector<fc::ElementKey> out;
  if (!myVp) return out;
  for (const auto& k : myVp->selectionKeys()) {
    fc::ElementKey target;
    if (myFaces) {
      if (!refs::isCell(k) || k.kind != fc::Kind::Face) continue;
      target = k;
    } else if (refs::isBody(k)) {
      target = k;
    } else if (!myVp->bodyOf(k, target)) {
      continue;
    }
    if (std::find(out.begin(), out.end(), target) == out.end()) out.push_back(target);
  }
  return out;
}

void AppearancePanel::choose(const Appearance& a) {
  if (!myOpen) open();
  myBrush = a;
  myArmed = true;
  // What is selected wears it at once. Failing that, what the last look
  // went on: trying one colour after another on the same faces is one click
  // each, not a pick and a click.
  std::vector<fc::ElementKey> targets = selectedTargets();
  if (targets.empty() && myLastFaces == myFaces) targets = myLast;
  if (!targets.empty() && myPaint) {
    myPaint(myBrush, targets, myFaces);
    myLast = targets;
    myLastFaces = myFaces;
    if (myVp) myVp->clearSelection();          // so the look can be seen, not the selection over it
  }
  retarget();
  restyle();
}

void AppearancePanel::onPick(bool hit, const fc::ElementKey& k) {
  if (!hit || !myOpen) return;
  if (!myArmed) {
    if (myHint) myHint->setText("Click a colour or a glass first, then what is to wear it.");
    return;
  }
  // Painted when this turn of events is over, all that it brought together:
  // a box dragged over six faces hands them over one by one, and is one
  // change to undo, not six.
  if (std::find(myPending.begin(), myPending.end(), k) == myPending.end()) myPending.push_back(k);
  if (myFlushQueued) return;
  myFlushQueued = true;
  QTimer::singleShot(0, this, [this] { build::whenIdle(this, [this] {
    myFlushQueued = false;
    const std::vector<fc::ElementKey> what = std::move(myPending);
    myPending.clear();
    if (!myOpen || !myArmed || what.empty()) return;
    if (myPaint) myPaint(myBrush, what, myFaces);
    // What was clicked is done with: the next look chosen is for the next
    // thing clicked, and must not go back over this one. (Only what was
    // painted by way of the selection is kept for trying looks on.)
    myLast.clear();
  }); });
}
