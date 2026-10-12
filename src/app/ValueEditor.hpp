// The in-canvas value input.
//
// This is a subsystem, not a feature of the line tool. Anything with a
// number -- a dimension born under the line tool, a dimension double-clicked
// later, a circle's radius -- opens the SAME editor by handing it a list of
// FieldSpec. That is the whole reason it is a separate class: the moment
// in-canvas input is implemented inside one tool, every other tool grows its
// own half of it, and they disagree about Tab.
//
// Four rules it enforces, all of them things a user can see:
//   Tab    commits the field, LOCKS it (visibly), and advances.
//   Enter  commits the operation.
//   Escape cancels the operation; the owner restores the geometry.
//   Typing previews live, debounced, and a value that will not solve leaves
//          the geometry in its last solvable pose and turns the border red.
//          No dialog, and nothing the user typed is thrown away.

#pragma once

#include <QObject>
#include <QString>
#include <gp_Pnt.hxx>

#include <functional>
#include <vector>

#include "Sketch.hpp"

class QTimer;
class QWidget;
class ValueField;

struct FieldSpec {
  fc::sketch::ConstraintId dim = 0;    // the dimension this field drives
  QString                  label;      // "dx", "r"
  double                   initial = 0;
  gp_Pnt                   anchor;     // where in model space the field sits
  // What the field shows to begin with, when that is not just the number --
  // a dimension bound to an expression opens showing the expression.
  QString                  text;
};

class ValueEditor : public QObject {
  Q_OBJECT
public:
  explicit ValueEditor(QWidget* canvas, QObject* parent = nullptr);
  ~ValueEditor() override;

  // `focus` puts the caret in the first field. Fields offered after drawing
  // something do NOT take it: the canvas keeps the keyboard, so L or C still
  // switch tools, and typing a digit moves into the field.
  void open(const std::vector<FieldSpec>& specs, bool focus = true);
  // A number key pressed on the canvas while fields are showing: start typing
  // into the first one that is not locked.
  bool beginTyping(const QString& text);
  // Whether the user typed in or locked this field. A field they never
  // touched does not become a dimension.
  bool touched(int i) const {
    return i >= 0 && i < int(myTouched.size()) && myTouched[std::size_t(i)];
  }
  QString fieldText(int i) const;
  void close();
  bool isOpen() const { return !myFields.empty(); }

  int              count() const { return int(myFields.size()); }
  ValueField*      field(int i) const;
  const FieldSpec& spec(int i) const { return mySpecs[std::size_t(i)]; }
  int              focusIndex() const { return myFocus; }

  // Key entry points. The viewport forwards real keystrokes here and the
  // self-test calls them directly, so both drive identical code.
  void pressTab();
  void pressBackTab();
  void pressEnter();
  void pressEscape();

  // Run the debounced preview now instead of waiting out the timer.
  void flushPreview();

  // Turns a field's text into a number. Supplied by the sketch session, which
  // knows the dimension names and the document's parameters.
  using Evaluator = std::function<bool(int index, const QString& text, double& out)>;
  void setEvaluator(Evaluator e) { myEval = std::move(e); }
  bool valueOf(int i, double& v) const;
  QString expressionOf(int i) const;
  bool    isExpression(int i) const;

  // A field is armed whenever the editor has a current field: that is when a
  // click on another dimension means "insert its name here" rather than
  // "select it".
  bool armed() const { return isOpen() && myFocus >= 0; }
  void insertReference(const QString& name);

  void setFieldInvalid(int i, bool on);

  using Projector = std::function<bool(const gp_Pnt&, int&, int&)>;
  void setProjector(Projector p) { myProject = std::move(p); }
  void reposition();

signals:
  // A field's text was accepted (Tab or Enter): store it, expression and all.
  void fieldAccepted(int index, QString text);
  void preview(int index, double value);
  void parseError(int index);
  void fieldLocked(int index, double value);
  void committed();
  void cancelled();

private:
  void onEdited(int i, const QString& text);
  bool commitField(int i);      // false when the text does not parse
  int  nextUnlocked(int from, int dir) const;
  void focusOn(int i);

  QWidget*                 myCanvas = nullptr;
  std::vector<ValueField*> myFields;
  std::vector<FieldSpec>   mySpecs;
  int                      myFocus = -1;
  QTimer*                  myDebounce = nullptr;
  int                      myPending = -1;
  Evaluator                myEval;
  std::vector<bool>        myTouched;
  Projector                myProject;
};
