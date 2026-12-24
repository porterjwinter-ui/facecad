// What a conversation is made of on screen: what the AI says, what it did, what
// it asks leave for, and the sound of someone speaking.
#pragma once

#include "Agent.hpp"

#include <QFrame>
#include <QList>
#include <QTextBrowser>

class QLabel;
class QToolButton;

namespace ai {

// An answer: Markdown, laid out as reading matter and as tall as it is.
class Words : public QTextBrowser {
  Q_OBJECT
public:
  explicit Words(QWidget* parent = nullptr);
  void setWords(const QString& markdown);

protected:
  void resizeEvent(QResizeEvent* e) override;
  void wheelEvent(QWheelEvent* e) override;                       // the conversation scrolls, not this
  QVariant loadResource(int, const QUrl&) override { return {}; }  // no picture of its own choosing

private:
  void fit();
  QString myWords;
};

// What it did between two passages: one quiet line, which opens to show each
// thing with its detail.
class Doings : public QFrame {
  Q_OBJECT
public:
  explicit Doings(QWidget* parent = nullptr);
  void add(const QString& what, const QString& detail);
  // Over: no longer the thing being done now.
  void settle();
  int     count() const { return int(myDone.size()); }
  QString line() const;

protected:
  void resizeEvent(QResizeEvent* e) override;

private:
  void show();
  struct Done { QString what, detail; };
  QList<Done>  myDone;
  bool         mySettled = false;
  QToolButton* myHead = nullptr;
  QLabel*      myAll = nullptr;
};

// Something it wants to do, and the person's answer.
class Asking : public QFrame {
  Q_OBJECT
public:
  explicit Asking(const Question& q, QWidget* parent = nullptr);
  void answer(Answer a);

signals:
  void answered();

private:
  Question myQuestion;
};

// How loud it has been, as bars moving along.
class Meter : public QWidget {
  Q_OBJECT
public:
  explicit Meter(QWidget* parent = nullptr);
  void clear() { myLevels.clear(); update(); }
  void add(double level);

protected:
  void paintEvent(QPaintEvent*) override;

private:
  QList<double> myLevels;
};

}  // namespace ai
