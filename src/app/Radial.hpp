// Commands in a wheel round the cursor: an equal slice each, and only the
// direction counts, however far the cursor goes.
//
// Tap the key and it stays open for a click; hold it, point, and let go, and
// the one pointed at runs -- so the same key is slow and certain at first and
// a flick once the places are known. The places never change, whatever is
// selected: a ring that rearranges itself cannot be learnt.
#pragma once

#include <QElapsedTimer>
#include <QList>
#include <QPointF>
#include <QRectF>
#include <QWidget>

class QAction;

class Radial : public QWidget {
  Q_OBJECT
public:
  struct Item {
    QAction* action = nullptr;
    bool     suits = true;      // drawn full; the others are faint, and still work
  };
  // Lies over all of `canvas` while it is open, so a click anywhere is its own.
  explicit Radial(QWidget* canvas);
  // `at` in canvas coordinates; moved in from the edge if it must be to fit.
  // `key` is the one that opened it (0: none), for letting go of.
  void open(const QPointF& at, const QList<Item>& items, int key);
  void cancel();
  // Which one is pointed at; -1 for none.
  int  pointed() const { return myHot; }
  const QList<Item>& items() const { return myItems; }
  // Where its icon and name are.
  QRectF boxOf(int item) const;

protected:
  void paintEvent(QPaintEvent*) override;
  void mouseMoveEvent(QMouseEvent* e) override;
  void mousePressEvent(QMouseEvent* e) override;
  void mouseReleaseEvent(QMouseEvent* e) override;
  void keyPressEvent(QKeyEvent* e) override;
  void keyReleaseEvent(QKeyEvent* e) override;
  void focusOutEvent(QFocusEvent* e) override;

private:
  int  itemAt(const QPointF& p) const;
  double middleOf(int item) const;      // the way it lies, in degrees clockwise from the top
  void choose(int item);
  void close();
  QList<Item>   myItems;
  QPointF       myAt;
  int           myHot = -1, myKey = 0;
  bool          myPressed = false;
  QElapsedTimer mySince;
};
