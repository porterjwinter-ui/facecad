// The tool bar: commands, each an icon WITH ITS NAME under it.
//
// An icon you have to hover to identify is a guessing game, and a tab of
// disabled buttons is a promise the app does not keep. So every button says
// what it is, related commands sit together in a group, the less-used ones
// are one click away in a labelled "More" menu, and nothing is shown that
// does not work.
//
// A bar is laid out one of three ways:
//
//   Paged  the floating bar over the canvas. Each group is a page with a tab
//          above the buttons, one page shown at a time, so the bar stays
//          small; a group named in setPinned() is on every page (Finish
//          Sketch must never be a tab away).
//   Slim   one thin row of text buttons, for the strip along the top.
//   Row    every group side by side under its caption.
//
// A button also acknowledges a click. A :pressed state lasts only while the
// mouse is down -- often less than a frame you would register -- so a press
// plays a short wash of the accent colour that outlives it.
//
// The floating bar is DRAWN with Qt Quick (DockFace, qml/DockBar.qml). The
// buttons, tabs and rules stay the widgets they were -- laid out, clicked,
// hovered, asked for their menus and tool tips exactly as before -- and paint
// nothing; the scene lies over the card, lets every mouse event through, and
// shows each of them where it is and in the state it is in.
#pragma once

#include "Qml.hpp"

#include <QList>
#include <QPointer>
#include <QSet>
#include <QString>
#include <QStringList>
#include <QToolButton>
#include <QVariant>
#include <QWidget>

#include <vector>

class QAction;
class QHBoxLayout;
class QMenu;
class QTimer;
class QVariantAnimation;

class BarButton : public QToolButton {
  Q_OBJECT
public:
  explicit BarButton(QWidget* parent = nullptr);
  void setCompact(bool on);          // icon only, for dense groups
  void setSlim(bool on);             // text only, one line high
  void setOnAccent(bool on) { myOnAccent = on; update(); }   // on the strip while it is blue
  void setOutlined(bool on) { myOutlined = on; updateGeometry(); update(); }
  void setPill(int kind) { myPill = kind; updateGeometry(); update(); }   // 1 filled, 2 quiet text
  // The label shown under the icon, when it differs from the action's name.
  void setLabel(const QString& l) { myLabel = l; updateGeometry(); update(); }
  QString label() const;
  void setAccent(const QString& hex) { myAccent = hex; update(); }
  double flash() const { return myFlash; }
  void acknowledge();
  QSize sizeHint() const override;

  // For the scene that draws the bar: it paints nothing itself while one
  // does, and says what it is (kind, text, pictures, key) and how it stands.
  void setFaced(bool on) { myFaced = on; update(); }
  void describe(QVariantMap& into) const;
  int  standing() const;             // 1 under the mouse, 2 down, 4 on, 8 enabled

signals:
  void contextRequested(QPoint globalPos);
  void changed();                    // something a drawing of it would show
  void painted();                    // it was asked to paint: perhaps something else
  void acknowledged();

protected:
  bool event(QEvent*) override;
  void contextMenuEvent(QContextMenuEvent*) override;
  void paintEvent(QPaintEvent*) override;
  void enterEvent(QEnterEvent*) override;
  void leaveEvent(QEvent*) override;
  void mouseReleaseEvent(QMouseEvent*) override;

private:
  QVariantAnimation* myAnim = nullptr;
  double  myFlash = 0.0;
  bool    myHover = false;
  bool    myCompact = false;
  bool    mySlim = false;
  bool    myOnAccent = false;
  bool    myOutlined = false;
  int     myPill = 0;
  QString myAccent;
  QString myLabel;
  bool    myFaced = false;
  // Its icon as pictures a scene can show, made again when the icon or the
  // mode changes.
  QString picture(bool armed, int size) const;
  mutable QString myPicture[2];
  mutable qint64  myPictureOf = -1;
  mutable int     myPictureMode = -1;
};

class Toolbar : public QWidget {
  Q_OBJECT
public:
  enum class Mode { Row, Paged, Slim };

  explicit Toolbar(QWidget* parent = nullptr);

  // Both are set before anything is added.
  void setMode(Mode m);
  void setPinned(const QStringList& captions) { myPinned = captions; }

  // Start a captioned group. Everything added after it goes in that group.
  // `perRow` > 0 lays compact buttons out in rows of that many, for a dense
  // set like the constraints.
  void beginGroup(const QString& caption, int perRow = 0);
  // A command button. The action's text is the label and names the icon.
  BarButton* addAction(QAction* a, bool compact = false);
  // A button that opens a menu of further commands.
  BarButton* addMenu(const QString& label, const QString& icon, QMenu* menu);
  void addStretch();
  // A text button (Finish, Discard): filled in `colour`, or quiet.
  BarButton* addPill(QAction* a, bool filled, const QString& colour = QString());
  // The strip this bar is on has turned the accent colour (a sketch is open).
  void setOnAccent(bool on);

  BarButton* button(const QString& label) const;
  QStringList labels() const;
  // Buttons whose icon is the placeholder: none should be.
  QStringList withoutIcons() const;

  // Paged: the pages by caption, and which one is shown.
  QStringList pages() const;
  int  page() const { return myPage; }
  void showPage(int i);
  void showPage(const QString& caption);

  // What is on a page can be chosen by the person using it. A page that is a
  // row of command buttons ending in a menu button can be changed; its
  // buttons are replaced as a set, in the order given, and the menu keeps
  // whatever is not on the bar.
  bool            pageCustomisable(int page) const;
  QList<QAction*> pageActions(int page) const;
  QMenu*          pageMenu(int page) const;
  void            setPageActions(int page, const QList<QAction*>& actions);

  // For the scene that draws the bar (DockFace). Everything on show, placed
  // as seen from `within`: one row of `items` each, how it stands in
  // `states`, and the button it is (or null) in `order`.
  void setFaced(bool on);
  void describe(const QWidget* within, QVariantList& items, QVariantList& states,
                QList<BarButton*>& order) const;

signals:
  void pageChanged();
  // A command button was right-clicked.
  void buttonContext(QAction* action, QPoint globalPos);
  void faceChanged();                // a drawing of the bar is out of date
  void facePainted();                // a button was asked to paint
  void flashed(BarButton* button);   // a button was clicked

protected:
  void paintEvent(QPaintEvent*) override;
  void moveEvent(QMoveEvent*) override;
  void resizeEvent(QResizeEvent*) override;
  bool eventFilter(QObject*, QEvent*) override;

private:
  struct Page {
    QString caption; QWidget* box = nullptr; QToolButton* tab = nullptr;
    QHBoxLayout* row = nullptr;             // null: a grid, not changeable
    std::vector<BarButton*> buttons;        // its command buttons, in order
    BarButton* menu = nullptr;              // its More button
  };
  BarButton* makeButton(QAction* a, bool compact);
  void watch(BarButton* b);
  bool myFaced = false;
  std::vector<QWidget*> myRules;
  int myBuilding = -1;                      // the page being added to
  bool myLastEveryPage = false, myRuleOwed = false;

  Mode myMode = Mode::Row;
  bool myOnAccent = false;
  QStringList myPinned;
  QWidget*     myTabRow = nullptr;
  QHBoxLayout* myTabs = nullptr;
  QHBoxLayout* myRow = nullptr;
  QHBoxLayout* myGroup = nullptr;
  class QGridLayout* myGrid = nullptr;
  int myPerRow = 0, myGridCount = 0;
  int myPage = -1;
  std::vector<Page> myPages;
  std::vector<BarButton*> myButtons;
  QStringList myPlaceholders;
};

// The floating bar's card, drawn with Qt Quick over the widget card `dock`:
// the sheet and its shadow, the tabs, the buttons of the bar now shown and
// the chevrons at its ends. It follows the dock wherever that is put and
// takes no mouse events: those go to the widgets under it.
class DockFace : public QmlCard {
  Q_OBJECT
public:
  explicit DockFace(QWidget* dock);

protected:
  bool eventFilter(QObject*, QEvent*) override;

private:
  void place();
  void later();
  void painted();
  void refresh(bool placing = true);
  bool myStale = false;
  void flash(BarButton* b);
  QWidget* myDock = nullptr;
  QTimer*  myTimer = nullptr;
  QSet<QObject*> myKnown, myWatched;
  QVariantList myItems, myStates, myEdges;
  QRect myClip;
  QList<QPointer<BarButton>> myOrder;
};
