// The timeline: every feature in the order it was made, and the marker that
// says how far the model is built.
//
// This is what makes the model editable after the fact. Double-click a node to
// change that feature; drag the marker back to see the model as it was and to
// add a feature at that point in history; right-click for suppress, delete and
// rename.
//
// Nodes are icons only, each an outlined box; the ones after the marker are
// the same boxes greyed. The marker is a slider standing BETWEEN two nodes: a
// solid bar, taller than they are. Scrubbing and reordering are still two
// gestures on two things -- the bar only scrubs, a box only reorders -- so a
// feature is not moved by accident while rolling the history back.
//
// The strip is DRAWN with Qt Quick (TimelineFace, qml/TimelineBar.qml). This
// widget stays what it was -- it holds the steps, takes every press, drag and
// hover, and answers where things are -- and paints only its ground; the
// scene lies over it, lets every mouse event through, and shows each box, bar
// and the slider where the widget says they are.
#pragma once

#include "Qml.hpp"

#include <QHash>
#include <QPointer>
#include <QVariant>
#include <QWidget>
#include <vector>
#include "Document.hpp"

class Timeline : public QWidget {
  Q_OBJECT
public:
  explicit Timeline(fc::Document& doc, QWidget* parent = nullptr);

  void refresh();
  QSize sizeHint() const override;
  void setSelected(fc::FeatureId id);
  fc::FeatureId selected() const { return mySelected; }

  // For tests: where a node is, and how many there are.
  int   nodeCount() const { return int(myNodes.size()); }
  QRect nodeRect(fc::FeatureId id) const;
  int   markerX() const;

  static const char* iconFor(fc::FeatureKind k);

  // Groups of consecutive features, kept in the design (prop
  // "timeline.groups"): a collapsed group is one node.
  struct Group { fc::FeatureId first = 0, last = 0; bool collapsed = false; QString name; };
  static std::vector<Group> groupsOf(const fc::Document& doc);
  static void setGroups(fc::Document& doc, const std::vector<Group>& groups);
  int  visibleNodes() const { return int(myNodes.size()); }

  // For the scene that draws the strip: this paints only its ground while one
  // does, and says everything that is on it, by the scene's property names.
  void setFaced(bool on) { myFaced = on; update(); }
  void describe(QVariantMap& into) const;

signals:
  void painted();                    // it was asked to paint: something on it may have changed

  void markerMoved(std::size_t position);
  void featureActivated(fc::FeatureId id);
  void featureEditRequested(fc::FeatureId id);
  void featureReordered(fc::FeatureId id, std::size_t toIndex);
  void featureMenuRequested(fc::FeatureId id, QPoint globalPos);
  // The cursor came to rest over a step (its box, in global coordinates), or
  // left them all (0).
  void featureHovered(fc::FeatureId id, QRect globalBox);
  // The play button at the far end: watch the part being built, step by step.
  void playRequested();
  void groupMenuRequested(int group, QPoint globalPos);
  void groupToggled(int group);
  // From the groups' lane under the steps: a new group drawn over a run of
  // steps; an end of a group's bar dragged, so it now runs from `first` to
  // `last`; its x; a double-click on its name.
  void groupRequested(fc::FeatureId first, fc::FeatureId last);
  void groupRangeChanged(int group, fc::FeatureId first, fc::FeatureId last);
  void groupRemoveRequested(int group);
  void groupRenameRequested(int group);

protected:
  void paintEvent(QPaintEvent*) override;
  void mousePressEvent(QMouseEvent*) override;
  void mouseDoubleClickEvent(QMouseEvent*) override;
  void mouseMoveEvent(QMouseEvent*) override;
  void mouseReleaseEvent(QMouseEvent*) override;
  void leaveEvent(QEvent*) override;
  void resizeEvent(QResizeEvent*) override;
  bool eventFilter(QObject*, QEvent*) override;

private:
  enum class Badge { None, Error, Warning, Suppressed };
  struct Node {
    fc::FeatureId id; QString label; QString icon; QRect rect; Badge badge; QString tip;
    std::size_t first = 0, last = 0;   // the features it stands for
    int group = -1;                    // a collapsed group's index
  };
  struct Bracket { int firstNode, lastNode; QString name; int group; };
  std::vector<Bracket> myBrackets;
  std::size_t visualSlot(std::size_t featureSlot) const;

  int  nodeIndexAt(const QPoint& p) const;
  bool onMarker(const QPoint& p) const;
  std::size_t slotAt(int x) const;
  int  slotX(std::size_t slot) const;
  int  stepButtonAt(const QPoint& p) const;
  QRect laneRect(int firstNode, int lastNode) const;
  int  nodeNear(int x) const;
  int  bracketAt(const QPoint& p, int& part) const;
  int  myDragBracket = -1, myDragEnd = 0;     // a bar's end being dragged: 1 its start, 2 its end
  int  myDragA = -1, myDragB = -1;            // the steps it runs over while dragged
  int  myNewFrom = -1;                        // a new group being drawn, from this step
  int  myHoverBracket = -1;
public:
  // For tests: where a group's bar is.
  QRect groupBar(int group) const {
    for (const Bracket& b : myBrackets) if (b.group == group) return laneRect(b.firstNode, b.lastNode);
    return QRect();
  }
private:

  class QToolButton* myPlay = nullptr;
  fc::Document&      myDoc;
  std::vector<Node>  myNodes;
  fc::FeatureId      mySelected = 0;
  int                myHover = -1;
  int                myHoverStep = -1;        // the step button under the cursor
  bool               myFaced = false;
  // Icons as pictures a scene can show, made again when the mode changes.
  QString picture(const QString& name, int size) const;
  mutable QHash<QString, QString> myPictures;
  bool               myDraggingMarker = false;
  int                myDraggingNode = -1;
  int                myDropSlot = -1;
  QPoint             myPress;
};

// The strip, drawn with Qt Quick over the widget `timeline`. It follows the
// widget wherever the layout puts it and takes no mouse events: those go to
// the widget under it.
class TimelineFace : public QmlCard {
  Q_OBJECT
public:
  explicit TimelineFace(Timeline* timeline);

protected:
  bool eventFilter(QObject*, QEvent*) override;

private:
  void place();
  void refresh();
  QPointer<Timeline> myTimeline;
  QVariantMap myShown;
};
