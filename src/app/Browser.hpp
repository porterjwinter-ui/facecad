// The browser: what the design is made of, with an eye on each thing.
//
//   Origin         the three origin planes, hidden until you want them
//   Bodies         each solid, named after the feature that made it
//   Sketches       each sketch; double-click to edit, eye to show or hide
//   Construction   planes, axes and points you made to build on
//
// Clicking a body selects it in the canvas; right-click renames or hides.
//
// It is a card floating over the canvas, as tall as what it lists. The row at
// its top names the design; clicking that folds the whole tree away to that
// one row, and each folder folds on its own arrow.
//
// The card is DRAWN with Qt Quick (BrowserFace, qml/ContentsTree.qml). The
// top row and the tree stay the widgets they were -- clicked, hovered,
// scrolled, asked for their menus and tool tips exactly as before -- and paint
// nothing; the scene lies over the card, lets every mouse event through, and
// shows each row where the tree says it is and in the state it is in.
#pragma once

#include "Qml.hpp"

#include <QHash>
#include <QPointer>
#include <QVariant>
#include <QWidget>

#include "Document.hpp"

class QTreeWidget;
class QTreeWidgetItem;
class Viewport;

class Browser : public QWidget {
  Q_OBJECT
public:
  Browser(fc::Document& doc, Viewport* vp, QWidget* parent = nullptr);
  void refresh();

  // The design's name, shown on the top row.
  void setTitle(const QString& name);
  void setCollapsed(bool on);
  bool collapsed() const { return myCollapsed; }
  // How tall the card wants to be: its rows, no more.
  int  wantedHeight() const;

  // For tests: the row showing `text`, and clicking its eye.
  QTreeWidgetItem* item(const QString& text) const;
  bool rowVisible(const QString& text) const;
  void clickEye(const QString& text);
  int  bodyCount() const;

  // For the scene that draws the card: the top row and the tree paint nothing
  // while one does, and this says everything on show, by the scene's names.
  void setFaced(bool on);
  void describe(QVariantMap& into) const;

signals:
  void painted();          // the row at the top or the tree was asked to paint
  void editSketch(fc::FeatureId id);
  void editStep(fc::FeatureId id);       // a part or a fit, double-clicked
  void partPicked(fc::FeatureId id);     // a part's row, clicked
  void fitPicked(fc::FeatureId id);      // a fit's row, clicked
  void bodyPicked(fc::FeatureId id);
  void message(QString text);
  void resized();          // rows came or went, or something was folded
  void renamed();          // a body, sketch, plane, axis or point was given another name
  void renameDesignRequested();

protected:
  bool eventFilter(QObject*, QEvent*) override;

private:
  bool myFaced = false;
  // Icons as pictures a scene can show, made again when the mode changes.
  QString picture(const QIcon& icon) const;
  mutable QHash<qint64, QString> myPictures;
  void onClicked(QTreeWidgetItem* it, int column);
  void onMenu(const QPoint& at);
  void toggle(QTreeWidgetItem* it);
  void rename(QTreeWidgetItem* it);
  // Folders the person made, kept in the design (props "tree.folders", and
  // "tree.in.b<body>" / "tree.in.s<sketch>" for what was moved into one).
  QStringList folders() const;
  void setFolders(const QStringList& names);
  QString newFolder();
  QTreeWidgetItem* group(const QString& name, const QString& icon);

  fc::Document& myDoc;
  Viewport*     myVp;
  QTreeWidget*  myTree = nullptr;
  class QPushButton* myHead = nullptr;
  QString       myTitle = "Untitled";
  bool          myCollapsed = false;
};

// The card, drawn with Qt Quick over the widget card `browser`: the sheet and
// its shadow, the top row and every row of the tree. It follows the card
// wherever that is put and takes no mouse events: those go to the widgets
// under it.
class BrowserFace : public QmlCard {
  Q_OBJECT
public:
  explicit BrowserFace(Browser* browser);

protected:
  bool eventFilter(QObject*, QEvent*) override;

private:
  void place();
  void later();
  void refresh();
  QPointer<Browser> myBrowser;
  class QTimer* myTimer = nullptr;
  QVariantMap myShown;
};
