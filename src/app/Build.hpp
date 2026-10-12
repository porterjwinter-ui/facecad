// Building in the background.
//
// A rebuild that is expected to be slow -- a thread, lettering, a long
// timeline changed near its start -- is run on a worker thread, and the
// window is kept alive meanwhile: it repaints, the timeline shows which step
// is being built, and the view can be turned, moved and zoomed.
//
// The call that asked for the rebuild (transact, beginPreview, recompute --
// about a hundred places, all of which use the answer at once) does not
// return until the rebuild is done, exactly as before. What is different is
// what the main thread does while it waits: instead of standing still it
// turns a small event loop of its own, in which
//
//   * painting, timers, resizing and queued calls go on as usual;
//   * the canvas takes the camera's mouse events (BuildRunner lets them
//     through, and Viewport::setBuilding() has it do nothing else with them);
//   * typing goes into a text field that already has the cursor in it;
//   * every other click and key is swallowed ("Building" in the status line)
//     -- except in the first moment of the rebuild, before anything of it
//     has been seen: those are kept, in order, and delivered when it is over,
//     as a window standing still used to take them when it came back;
//   * what must not be lost in any case -- the release of a button that went
//     down before the rebuild, focus moving, the cursor leaving a card, the
//     window being closed -- is kept likewise, and delivered once the rebuild
//     has ended and the code that asked for it has returned.
//
// The design belongs to the worker for that time. Nothing on the main thread
// may read or change it: every timer and queued call that would have is held
// (build::busy(), build::whenIdle()).
//
// FACECAD_SYNC_BUILD=1 turns all of it off; FACECAD_BUILD_ALWAYS_THREADED=1
// sends every rebuild through the worker, however quick (for the tests).
#pragma once

#include "Document.hpp"

#include <QElapsedTimer>
#include <QEvent>
#include <QObject>
#include <QPointer>
#include <QSet>

#include <atomic>
#include <deque>
#include <functional>

class QEventLoop;
class Timeline;
class Viewport;

namespace build {

// A rebuild is running: the design is not to be read or changed.
inline bool busy() { return fc::Document::building(); }
// Run `fn` when no rebuild is running: now, or -- when one is -- once it has
// ended and whatever asked for it has returned to the event loop. Not at all
// if `context` has gone by then. This is what a timer's slot or a queued call
// that reads the design is wrapped in.
void whenIdle(QObject* context, std::function<void()> fn);

}  // namespace build

class BuildRunner : public QObject {
  Q_OBJECT
public:
  BuildRunner(const fc::Document& doc, Viewport* viewport, Timeline* timeline, QObject* parent);
  ~BuildRunner() override;

  // Whether rebuilds may go to the worker at all (Settings > Background
  // Build). The environment's FACECAD_SYNC_BUILD=1 keeps it off whatever
  // this says.
  void setEnabled(bool on);
  bool enabled() const { return myEnabled; }

  // The main thread is waiting on the worker now.
  bool waiting() const { return myWaiting; }
  // For tests: how many rebuilds have gone to the worker, how many of those
  // turned the event loop while they waited, and how many clicks and keys the
  // last of them swallowed.
  int  builds() const { return myBuilds; }
  int  waits() const { return myWaits; }
  int  swallowed() const { return mySwallowed; }

  // (build::whenIdle)
  void later(QObject* context, std::function<void()> fn);

signals:
  // The wait began / is over (on the main thread; the design is still the
  // worker's during started()).
  void started();
  void finished();
  // A click or a key was swallowed.
  void held();

protected:
  bool eventFilter(QObject* o, QEvent* e) override;

private:
  class Worker;
  void run(const std::function<void()>& job);
  void onBuild(const fc::Document::BuildEvent& ev);
  void showProgress();
  void flush();
  void keep(QObject* to, QEvent* e);
  void keepMove(QObject* to, QEvent* e);
  bool typing(QObject* o, QEvent* e) const;

  const fc::Document* myDoc = nullptr;
  QPointer<Viewport>  myViewport;
  QPointer<Timeline>  myTimeline;
  Worker*             myWorker = nullptr;
  bool                myEnabled = true;
  bool                myWaiting = false;
  bool                myFlushing = false, myFlushPosted = false;
  QEventLoop*         myLoop = nullptr;
  int                 myBuilds = 0, myWaits = 0, mySwallowed = 0;

  // What the rebuild in hand has said of itself. Written on the worker,
  // read on the main thread.
  std::atomic<bool>   myShown{false};        // it is this window's design that is being built
  std::atomic<int>    myFirst{-1}, myAt{-1}, myUpTo{-1};
  std::atomic<quint64> myAtId{0};
  std::atomic<bool>   myProgressPosted{false};

  // Presses swallowed while waiting: their releases are swallowed too,
  // whenever they come.
  Qt::MouseButtons    mySwallowedButtons;
  QSet<int>           mySwallowedKeys;
  // Presses kept in the first moment of this wait (their drags and releases
  // are kept with them), and when the wait began.
  Qt::MouseButtons    myKeptButtons;
  QElapsedTimer       mySince;
  // Kept for after the rebuild, in the order they came: an event for an
  // object, or something to run.
  struct Kept {
    QPointer<QObject> to;
    QEvent* event = nullptr;
    bool close = false;
    std::function<void()> fn;
  };
  std::deque<Kept>    myKept;
};
