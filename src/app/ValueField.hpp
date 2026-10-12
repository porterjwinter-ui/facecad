// One numeric field of the in-canvas value input.
//
// The lock is the point of this widget. FreeCAD already has the
// focus-passing machinery -- Tab moves you to the next field -- but nothing
// on screen says whether the number you just typed is now fixed or is still
// free to be dragged out from under you by the next mouse move. So the lock
// is drawn, and it is clickable to release: state the user can see and
// undo, rather than state the user has to infer.

#pragma once

#include <QLineEdit>
#include <QWidget>

class QLabel;
class QToolButton;

// The line edit is subclassed rather than event-filtered because Tab must
// NOT reach Qt's focus machinery: the value editor owns field order, and
// Qt's tab order does not know about the lock.
class ValueLine : public QLineEdit {
  Q_OBJECT
public:
  explicit ValueLine(QWidget* parent = nullptr) : QLineEdit(parent) {}
signals:
  void tabPressed();
  void backTabPressed();
  void enterPressed();
  void escapePressed();
protected:
  void keyPressEvent(QKeyEvent* e) override;
};

class ValueField : public QWidget {
  Q_OBJECT
public:
  explicit ValueField(QWidget* parent = nullptr);

  void    setLabel(const QString& t);
  QString label() const;

  QString text() const;
  // Programmatic edit that behaves exactly like typing, so the self-test
  // drives the same path a keystroke does.
  void    typeText(const QString& t);
  void    setTextSelected(const QString& t);

  bool locked() const { return myLocked; }
  void setLocked(bool on);

  bool expressionMode() const { return myExpression; }
  void setExpressionMode(bool on);

  void setInvalid(bool on);
  bool invalid() const { return myInvalid; }

  // Insert a dimension name at the caret and switch to expression mode.
  void insertToken(const QString& name);

  void focusField();
  bool hasFocusHere() const;

  ValueLine* line() const { return myLine; }

signals:
  void edited(const QString& text);
  void tabPressed();
  void backTabPressed();
  void enterPressed();
  void escapePressed();
  void unlockClicked();
  void gotFocus();

private:
  void restyle();

  QLabel*      myName = nullptr;
  ValueLine*   myLine = nullptr;
  QToolButton* myLock = nullptr;
  bool myLocked = false;
  bool myExpression = false;
  bool myInvalid = false;
};
