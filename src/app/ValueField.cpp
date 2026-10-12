#include "ValueField.hpp"

#include "Theme.hpp"

#include <QEvent>
#include <QHBoxLayout>
#include <QIcon>
#include <QKeyEvent>
#include <QLabel>
#include <QPainter>
#include <QPainterPath>
#include <QPixmap>
#include <QToolButton>

namespace {

// Drawn rather than taken from a font: an emoji padlock renders as a blank
// box on a machine without a colour emoji font, and a lock that is invisible
// is the exact failure this widget exists to fix.
QIcon padlockIcon(bool closed) {
  QPixmap pm(16, 16);
  pm.fill(Qt::transparent);
  QPainter p(&pm);
  p.setRenderHint(QPainter::Antialiasing, true);
  const QColor c = closed ? QColor(theme::kText) : QColor(theme::kTextFaint);
  QPen pen(c);
  pen.setWidthF(1.6);
  p.setPen(pen);
  p.setBrush(Qt::NoBrush);
  // Shackle: closed sits centred, open is hinged off to the right.
  const QRectF arc = closed ? QRectF(4.5, 2.0, 7.0, 7.0) : QRectF(7.0, 1.5, 7.0, 7.0);
  p.drawArc(arc, 0 * 16, 180 * 16);
  p.drawLine(QPointF(arc.left(), arc.center().y()),
             QPointF(arc.left(), closed ? 7.0 : 5.0));
  p.drawLine(QPointF(arc.right(), arc.center().y()), QPointF(arc.right(), 7.0));
  p.setBrush(c);
  p.drawRoundedRect(QRectF(3.0, 7.0, 10.0, 7.5), 1.5, 1.5);
  p.end();
  return QIcon(pm);
}

}  // namespace

void ValueLine::keyPressEvent(QKeyEvent* e) {
  switch (e->key()) {
    case Qt::Key_Tab:       emit tabPressed();      e->accept(); return;
    case Qt::Key_Backtab:   emit backTabPressed();  e->accept(); return;
    case Qt::Key_Return:
    case Qt::Key_Enter:     emit enterPressed();    e->accept(); return;
    case Qt::Key_Escape:    emit escapePressed();   e->accept(); return;
    default: break;
  }
  QLineEdit::keyPressEvent(e);
}

ValueField::ValueField(QWidget* parent) : QWidget(parent) {
  setAttribute(Qt::WA_StyledBackground, true);
  auto* lay = new QHBoxLayout(this);
  lay->setContentsMargins(6, 3, 4, 3);
  lay->setSpacing(4);

  myName = new QLabel(this);
  myLine = new ValueLine(this);
  myLock = new QToolButton(this);

  myLine->setFixedWidth(84);
  myLine->setAlignment(Qt::AlignRight);
  // May be typed into while a rebuild runs in the background (Build.hpp):
  // what is typed is tried on the sketch a moment later (ValueEditor), which
  // waits for the rebuild.
  myLine->setProperty("buildTyping", true);
  myLock->setAutoRaise(true);
  myLock->setFixedSize(20, 20);
  myLock->setToolTip("locked - click to release this value");

  lay->addWidget(myName);
  lay->addWidget(myLine);
  lay->addWidget(myLock);

  connect(myLine, &QLineEdit::textEdited, this, &ValueField::edited);
  connect(myLine, &ValueLine::tabPressed,     this, &ValueField::tabPressed);
  connect(myLine, &ValueLine::backTabPressed, this, &ValueField::backTabPressed);
  connect(myLine, &ValueLine::enterPressed,   this, &ValueField::enterPressed);
  connect(myLine, &ValueLine::escapePressed,  this, &ValueField::escapePressed);
  connect(myLock, &QToolButton::clicked, this, [this]{
    if (myLocked) { setLocked(false); emit unlockClicked(); }
  });

  // Now, and again when the mode changes: the outline, the ground and the
  // padlock are all made from the theme's values.
  theme::follow(this, [this] { restyle(); });
}

void ValueField::setLabel(const QString& t) { myName->setText(t); }
QString ValueField::label() const { return myName->text(); }
QString ValueField::text() const { return myLine->text(); }

void ValueField::typeText(const QString& t) {
  myLine->setText(t);
  emit edited(t);
}

void ValueField::setTextSelected(const QString& t) {
  myLine->setText(t);
  myLine->selectAll();
}

void ValueField::setLocked(bool on) {
  myLocked = on;
  myLine->setReadOnly(on);
  restyle();
}

void ValueField::setExpressionMode(bool on) { myExpression = on; restyle(); }
void ValueField::setInvalid(bool on)        { myInvalid = on;    restyle(); }

void ValueField::insertToken(const QString& name) {
  if (myLocked) return;
  myLine->insert(name);
  setExpressionMode(true);
  emit edited(myLine->text());
}

void ValueField::focusField() {
  myLine->setFocus(Qt::OtherFocusReason);
  myLine->selectAll();
  emit gotFocus();
}

bool ValueField::hasFocusHere() const { return myLine->hasFocus(); }

void ValueField::restyle() {
  myLock->setIcon(padlockIcon(myLocked));
  myLock->setVisible(true);
  myLock->setEnabled(myLocked);

  // Being typed: the accent, and a heavier outline. Locked: ink, on a sunken
  // ground, with the padlock closed. Not solvable: the error colour.
  const char* border = myInvalid ? theme::kError : (myLocked ? theme::kText : theme::kAccent);
  setStyleSheet(QString(
      "ValueField { background:%4; border:%5px solid %1; border-radius:8px; }"
      "QLabel { color:%6; }"
      "QLineEdit { background:%4; color:%2; border:none; padding:1px 3px; %3 }")
      .arg(border)
      .arg(theme::kText)
      .arg(myExpression ? "font-style:italic;" : "")
      .arg(myLocked ? theme::kSunken : theme::kField)
      .arg(myLocked ? 1 : 2)
      .arg(theme::kTextDim));
  myName->setToolTip(myExpression ? "expression" : "value");
}
