// Small cards that put the next thing to do where the eye already is:
//
//   ActionPill     a row of commands beside what is selected (model or sketch)
//   StepCard       a timeline step pointed at: what it is, and what to do to it
//   CommandSearch  Space: type a few letters, Enter runs the command
//   FreeCard       in a sketch: what can still move
//
// Each is a child of the canvas, placed by the window. None of them owns any
// state of the design: they show what the window tells them and say what was
// pressed.
#pragma once

#include "Qml.hpp"

#include <QFrame>
#include <QList>
#include <QString>
#include <QStringList>

#include <cstdint>
#include <functional>
#include <utility>
#include <vector>

class QAction;
class QBoxLayout;
class QLabel;
class QLineEdit;
class QTimer;
class QToolButton;
class QTreeWidget;
class QVBoxLayout;

class ActionPill : public QmlCard {
  Q_OBJECT
public:
  explicit ActionPill(QWidget* parent);
  // `first` is the likeliest one: it is drawn armed, and Enter runs it.
  void setActions(const QList<QAction*>& actions, QAction* first = nullptr, const QString& note = QString());
  const QList<QAction*>& actions() const { return myActions; }
  QAction* first() const { return myFirst; }
  QString  note() const { return myNote; }

signals:
  void pointedAt(int index);      // -1: at none

private slots:
  void pressed(int index);

private:
  QList<QAction*> myActions;
  QAction*        myFirst = nullptr;
  QString         myNote;
};

class StepCard : public QFrame {
  Q_OBJECT
public:
  struct Info {
    std::uint64_t id = 0;
    QString name, icon, sub, error;
    std::vector<std::pair<QString, QString>> rows;
    bool off = false;
  };
  explicit StepCard(QWidget* parent);
  void setInfo(const Info& info);
  std::uint64_t feature() const { return myInfo.id; }
  const Info& info() const { return myInfo; }
  // Goes a moment after the cursor leaves the step, unless it is on the card.
  void leaveSoon();
  void stay();

signals:
  void edit(std::uint64_t id);
  void rollHere(std::uint64_t id);
  void toggle(std::uint64_t id);

protected:
  void enterEvent(QEnterEvent*) override;
  void leaveEvent(QEvent*) override;

private:
  Info         myInfo;
  QLabel*      myIcon = nullptr;
  QLabel*      myName = nullptr;
  QLabel*      mySub = nullptr;
  QLabel*      myRows = nullptr;
  QLabel*      myError = nullptr;
  QToolButton* myToggle = nullptr;
  QTimer*      myHide = nullptr;
};

class CommandSearch : public QFrame {
  Q_OBJECT
public:
  // A line that is more than a name: a command and its values, by a strict
  // grammar -- <command words> [number[unit]] [option words] -- as the window
  // read it. Each row is something understood ("Distance", "12 mm"), or
  // something the command still needs ("Edges", "pick it", missing).
  struct Line {
    // (dim: not given yet -- the value the next number typed would go to.)
    struct Row { QString label, value; bool missing = false; bool dim = false; };
    std::vector<Row> rows;      // none: not such a line -- the name is searched for
    bool ok = false;            // every word was understood: Enter runs it
  };
  // A command the letters typed find, or one form of one: the one word it is
  // typed as ("chamfer2"), two words at most on which form it is ("two
  // lengths"), and the names of its values in the order they are typed.
  struct Hit {
    QString word, brief, args;
    QString name;               // what the command is called
    QAction* action = nullptr;
  };
  // Who finds them (the window, which knows the commands).
  void setFinder(std::function<std::vector<Hit>(const QString&)> find) { myFind = std::move(find); }
  // The words of what was found, in order.
  QStringList words() const;
  // One row as the list shows it: "chamfer2  two lengths  distance   distance 2".
  QString shown(int row) const;
  explicit CommandSearch(QWidget* parent);
  void open(const QList<QAction*>& commands);
  void setText(const QString& text);
  QString text() const;
  QStringList results() const;
  // Run the one that is marked -- or, for a line with values, the line.
  // False when there is none, or the line was not understood.
  bool run();
  // The commands a few letters find, best first.
  QList<QAction*> find(const QString& typed) const;
  // Who reads a line (the window, which knows the commands' inputs).
  void setReader(std::function<Line(const QString&)> read) { myRead = std::move(read); }
  // What was understood of the line as it stands: "Label  value" a row, a
  // missing one ending in " !". Empty for a plain search.
  QStringList understood() const;
  // The lines run before, the last first (20 are kept); and as Up / Down on
  // an empty line: the one `step` further back (or forward again).
  const QStringList& history() const { return myHistory; }
  void recall(int step);

signals:
  void pinRequested(QAction* a, QPoint globalPos);
  void closed();
  // Enter on a line with values.
  void lineEntered(QString text);

protected:
  bool eventFilter(QObject* o, QEvent* e) override;

private:
  void fill(const QString& text);
  std::function<Line(const QString&)> myRead;
  std::function<std::vector<Hit>(const QString&)> myFind;
  std::vector<Hit> myHits;              // what the list shows, when it is a search
  Line            myUnderstood;         // the line as read, when it has values
  QStringList     myHistory;
  int             myRecalled = -1;      // which of them is on the line; -1 none
  QList<QAction*> myAll;
  QLineEdit*      myLine = nullptr;
  QLabel*         myFoot = nullptr;
  QTreeWidget*    myList = nullptr;
};

// One size of what is selected, on the model where it applies: the number,
// and under it where the number lives ("Sketch1 · d2"). Click it and type;
// Enter changes the model, Esc leaves it.
class SizeChip : public QFrame {
  Q_OBJECT
public:
  explicit SizeChip(QWidget* parent);
  void setSize(const QString& prefix, const QString& value, const QString& unit, const QString& tag);
  QString value() const;
  QString tag() const;
  bool editing() const;
  // A number that may be nothing or less (where a fit has been moved to): the
  // drag goes through zero instead of stopping above it.
  void setSigned(bool on) { mySigned = on; }
  // Outlined in the error colour: the number was asked for and not had (a
  // fit stopped at its limit).
  void setWarn(bool on);
  bool warned() const { return myWarn; }
  // As if typed and Enter pressed.
  void type(const QString& text);
  // As if pressed and dragged `pixels` sideways and let go (for tests).
  void drag(int pixels);
  // As if its name were typed and Enter pressed.
  void name(const QString& text) { if (!text.trimmed().isEmpty()) emit named(text.trimmed()); }

signals:
  void edited(QString text);
  void pointedAt(bool on);
  void pressed();                    // the mouse went down on it
  // While it is dragged: the figure under the cursor now; and the drag over.
  void scrubbed(QString text);
  void scrubDone(bool changed);
  // A name typed for it (double-click the line under the number).
  void named(QString name);

protected:
  bool eventFilter(QObject* o, QEvent* e) override;
  void enterEvent(QEnterEvent*) override;
  void leaveEvent(QEvent*) override;
  void mousePressEvent(QMouseEvent* e) override;
  void mouseMoveEvent(QMouseEvent* e) override;
  void mouseReleaseEvent(QMouseEvent* e) override;
  void mouseDoubleClickEvent(QMouseEvent* e) override;

private:
  // The drag, wherever on the chip it is made. True when the event was its.
  bool scrub(QEvent* e);
  // A press that moves is a drag of the number; one that does not, a click
  // to type.
  bool       myPressed = false, myScrubbing = false;
  bool       mySigned = false, myWarn = false, myCanScrub = true;
  int        myPressX = 0;
  double     myScrubFrom = 0;
  QLabel*    myPrefix = nullptr;
  QLineEdit* myLine = nullptr;
  QLabel*    myUnit = nullptr;
  QLabel*    myTag = nullptr;
  QLineEdit* myName = nullptr;      // where its name is typed
  QString    myValue;
};

// Conditions, listed: "Guards · 1 broken", and a row each; or "Constraints · 4",
// the ones on the curve that is selected. A click on a row selects what it is
// about; the × at its end removes it.
class GuardCard : public QFrame {
  Q_OBJECT
public:
  struct Row {
    QString text; bool held = true;
    bool operator==(const Row& o) const { return text == o.text && held == o.held; }
  };
  // `tone`: the colour of what holds.
  explicit GuardCard(QWidget* parent, const QString& title = QStringLiteral("Guards"), int width = 168,
                     std::function<const char*()> tone = {});
  void setRows(const std::vector<Row>& rows);
  int  rowCount() const { return int(myRows.size()); }
  QString heading() const;
  QString rowText(int i) const { return i >= 0 && i < int(myRows.size()) ? myRows[std::size_t(i)].text : QString(); }
  int  wantedHeight() const;

signals:
  void picked(int row);
  void removed(int row);
  void pointedAt(int row);        // -1: at none

protected:
  bool eventFilter(QObject* o, QEvent* e) override;

private:
  QString myTitle, myDrawnIn;
  std::function<const char*()> myTone;
  QLabel*      myHead = nullptr;
  QTreeWidget* myList = nullptr;
  std::vector<Row> myRows;
};

class FreeCard : public QFrame {
  Q_OBJECT
public:
  explicit FreeCard(QWidget* parent);
  // What can still move: (entity, its name). `dof` is the count in the heading.
  void setRows(int dof, const std::vector<std::pair<std::uint64_t, QString>>& rows);
  int  rowCount() const { return int(myIds.size()); }
  bool folded() const { return myFolded; }
  void setFolded(bool on);
  int  wantedHeight() const;

signals:
  void pointedAt(std::uint64_t entity);     // 0: at none
  void picked(std::uint64_t entity);
  void resized();

protected:
  bool eventFilter(QObject* o, QEvent* e) override;

private:
  QToolButton*  myHead = nullptr;
  QTreeWidget*  myList = nullptr;
  std::vector<std::uint64_t> myIds;
  int           myDof = 0;
  bool          myFolded = false;
};
