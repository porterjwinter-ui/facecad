#include "Build.hpp"

#include "Timeline.hpp"
#include "Viewport.hpp"
#include "Watch.hpp"

#include <QCoreApplication>
#include <QEventLoop>
#include <QKeyEvent>
#include <QLineEdit>
#include <QMouseEvent>
#include <QMutex>
#include <QThread>

#include <cstdlib>
#include <QTimer>
#include <QWaitCondition>
#include <QWidget>

namespace {
// The one that rebuilds go through: the window's.
BuildRunner* gRunner = nullptr;

// A rebuild that turns out to take no longer than this is simply waited for:
// no event is handled meanwhile, and nothing on screen changes.
constexpr int kQuietMs = 8;
// For this long after a rebuild begins, what is clicked or pressed is kept
// for when it ends rather than swallowed: until it has been on show long
// enough to have been seen (the timeline shows it after 150 ms).
constexpr int kGraceMs = 400;
// A rebuild that has run this long can be walked away from: the window's
// close asked a second time ends the program where it stands.
constexpr int kStuckMs = 3000;
int gClosesAsked = 0;
}  // namespace

namespace build {

void whenIdle(QObject* context, std::function<void()> fn) {
  if (!busy()) { fn(); return; }
  if (gRunner) { gRunner->later(context, std::move(fn)); return; }
  // (No window's runner to keep it: asked again in a moment.)
  if (context) QTimer::singleShot(10, context, [context, fn = std::move(fn)] { whenIdle(context, fn); });
}

}  // namespace build

// --------------------------------------------------------------- the worker
//
// One thread, kept for as long as the window is: the kernel's time limit is
// a timer aimed at the thread that builds (Document.cpp), made once for each
// such thread and never taken down, so the thread it is aimed at has to stay.
// It runs one job at a time and nothing else; it has no event loop and touches
// no object of Qt's but its own lock.
class BuildRunner::Worker : public QThread {
public:
  explicit Worker(std::function<void()> done) : myNotify(std::move(done)) {
    setObjectName("facecad-build");
    // The kernel goes deep (a boolean of two bodies with many faces): as much
    // room as the first thread has by default, eight times over.
    setStackSize(64u * 1024u * 1024u);
  }
  // `job` has to stay alive until done() says it has been run.
  void post(const std::function<void()>* job) {
    QMutexLocker lock(&myLock);
    myJob = job;
    myDone = false;
    myWake.wakeAll();
  }
  bool done() {
    QMutexLocker lock(&myLock);
    return myDone;
  }
  // Wait up to `ms` for the job in hand; whether it is done.
  bool waitDone(int ms) {
    QMutexLocker lock(&myLock);
    if (!myDone) myFinished.wait(&myLock, ms);
    return myDone;
  }
  void stop() {
    {
      QMutexLocker lock(&myLock);
      myQuit = true;
      myWake.wakeAll();
    }
    wait();
  }

protected:
  void run() override {
    fc::prepareKernelThread();
    for (;;) {
      const std::function<void()>* job = nullptr;
      {
        QMutexLocker lock(&myLock);
        while (!myJob && !myQuit) myWake.wait(&myLock);
        if (myQuit) return;
        job = myJob;
      }
      // (It does not throw: Document carries what the steps throw back to
      // the thread that asked, itself.)
      try { (*job)(); } catch (...) {}
      {
        QMutexLocker lock(&myLock);
        myJob = nullptr;
        myDone = true;
        myFinished.wakeAll();
      }
      myNotify();
    }
  }

private:
  QMutex myLock;
  QWaitCondition myWake, myFinished;
  const std::function<void()>* myJob = nullptr;
  bool myDone = true, myQuit = false;
  std::function<void()> myNotify;
};

// --------------------------------------------------------------- the runner

BuildRunner::BuildRunner(const fc::Document& doc, Viewport* viewport, Timeline* timeline, QObject* parent)
    : QObject(parent), myDoc(&doc), myViewport(viewport), myTimeline(timeline) {
  gRunner = this;
  // Always in place, and nearly always doing nothing: it has work while the
  // main thread waits on the worker, and for the release of a press it
  // swallowed then.
  qApp->installEventFilter(this);
  fc::Document::watchBuild([this](const fc::Document::BuildEvent& ev) { onBuild(ev); });
  setEnabled(true);
}

BuildRunner::~BuildRunner() {
  if (gRunner == this) {
    fc::Document::setBuildRunner({});
    fc::Document::watchBuild({});
    gRunner = nullptr;
  }
  if (myWorker) { myWorker->stop(); delete myWorker; }
  for (Kept& k : myKept) delete k.event;
}

void BuildRunner::setEnabled(bool on) {
  myEnabled = on;
  if (gRunner != this) return;
  const bool never = qEnvironmentVariableIntValue("FACECAD_SYNC_BUILD") == 1;
  if (!on || never) { fc::Document::setBuildRunner({}); return; }
  if (!myWorker) {
    myWorker = new Worker([this] {
      // From the worker: the wait on the main thread is to look up.
      QMetaObject::invokeMethod(this, [this] { if (myLoop) myLoop->quit(); }, Qt::QueuedConnection);
    });
    myWorker->start();
  }
  // Only what is expected to take a while goes to the worker -- going there
  // and back costs something, and a preview is rebuilt many times a second --
  // unless every rebuild is asked to (for the tests).
  const bool always = qEnvironmentVariableIntValue("FACECAD_BUILD_ALWAYS_THREADED") == 1;
  fc::Document::setBuildRunner([this](const std::function<void()>& job) { run(job); }, always ? 0.0 : 60.0);
}

// The job is run on the worker, and this returns when it has been. Meanwhile
// the window is kept alive.
void BuildRunner::run(const std::function<void()>& job) {
  // Not from the main thread, or from inside the wait itself (which Document
  // refuses before it gets here): run where it was asked for.
  if (QThread::currentThread() != thread() || myWaiting || !myWorker) { job(); return; }
  ++myBuilds;
  myWaiting = true;
  mySwallowed = 0;
  myKeptButtons = Qt::NoButton;
  gClosesAsked = 0;
  mySince.start();
  if (myViewport) myViewport->setBuilding(true);
  myWorker->post(&job);
  if (!myWorker->waitDone(kQuietMs)) {
    ++myWaits;
    emit started();
    QEventLoop loop;
    myLoop = &loop;
    // (A wake-up left over from the rebuild before this one ends the loop
    // early: it is turned again until this one's job is done.)
    // (And should the loop not turn at all -- the application told to quit
    // makes every loop return at once -- the worker is waited for a few
    // milliseconds at a time, not spun on.)
    while (!myWorker->done()) {
      loop.exec();
      if (!myWorker->done()) myWorker->waitDone(5);
    }
    myLoop = nullptr;
    emit finished();
  }
  if (myViewport) myViewport->setBuilding(false);
  myWaiting = false;
  // What was kept is delivered once whoever asked for the rebuild is done
  // with its answer.
  if (!myKept.empty() && !myFlushPosted) {
    myFlushPosted = true;
    QMetaObject::invokeMethod(this, [this] { flush(); }, Qt::QueuedConnection);
  }
}

void BuildRunner::later(QObject* context, std::function<void()> fn) {
  Kept k;
  k.to = context;
  k.fn = std::move(fn);
  myKept.push_back(std::move(k));
  // (Asked for while a rebuild runs that this is not waiting on: looked at
  // again shortly.)
  if (!myWaiting && !myFlushPosted) {
    myFlushPosted = true;
    QTimer::singleShot(5, this, [this] { flush(); });
  }
}

void BuildRunner::keep(QObject* to, QEvent* e) {
  Kept k;
  k.to = to;
  k.event = e->clone();
  myKept.push_back(std::move(k));
}

// A move of the cursor: only where it had got to, not every place on the way.
void BuildRunner::keepMove(QObject* to, QEvent* e) {
  if (!myKept.empty()) {
    Kept& last = myKept.back();
    if (last.event && last.event->type() == QEvent::MouseMove && last.to == to) {
      delete last.event;
      last.event = e->clone();
      return;
    }
  }
  keep(to, e);
}

void BuildRunner::flush() {
  myFlushPosted = false;
  if (myFlushing) return;
  if (myWaiting) return;                   // the end of that wait asks again
  if (build::busy()) {
    myFlushPosted = true;
    QTimer::singleShot(5, this, [this] { flush(); });
    return;
  }
  myFlushing = true;
  // (One of these may start a rebuild of its own, and more may be kept while
  // that runs: they are at the end of this same line.)
  while (!myKept.empty()) {
    Kept k = std::move(myKept.front());
    myKept.pop_front();
    if (k.event) {
      if (k.to) QCoreApplication::sendEvent(k.to, k.event);
      delete k.event;
    } else if (k.close) {
      if (auto* w = qobject_cast<QWidget*>(k.to.data())) w->close();
    } else if (k.fn && k.to) {
      k.fn();
    }
  }
  myFlushing = false;
}

// --------------------------------------------------- what the rebuild says

void BuildRunner::onBuild(const fc::Document::BuildEvent& ev) {
  // A rebuild run where it was asked for says nothing here: nothing could be
  // shown of it, and a preview has one of these for each of its steps.
  if (!ev.viaRunner) return;
  using E = fc::Document::BuildEvent;
  switch (ev.kind) {
    case E::Begin:                         // on the main thread
      myShown.store(ev.doc == myDoc);
      myFirst.store(int(ev.index));
      myUpTo.store(int(ev.upTo));
      myAt.store(-1);
      myAtId.store(0);
      showProgress();
      break;
    case E::StepBegin:                     // on the worker
      myAt.store(int(ev.index));
      myAtId.store(quint64(ev.id));
      if (myShown.load() && !myProgressPosted.exchange(true))
        QMetaObject::invokeMethod(this, [this] { myProgressPosted.store(false); showProgress(); }, Qt::QueuedConnection);
      break;
    case E::StepEnd:
      break;
    case E::End:                           // on the main thread
      myFirst.store(-1);
      myAt.store(-1);
      myUpTo.store(-1);
      myAtId.store(0);
      showProgress();
      myShown.store(false);
      break;
  }
}

void BuildRunner::showProgress() {
  if (!myTimeline) return;
  if (!myShown.load() || myFirst.load() < 0) { myTimeline->setBuild(-1, -1, -1, 0); return; }
  myTimeline->setBuild(myFirst.load(), myAt.load(), myUpTo.load(), fc::FeatureId(myAtId.load()));
}

// --------------------------------------------------------- what gets through

// Typing into a field that already has the cursor, and is one of those known
// to do nothing with the design as it is typed into (they are marked
// "buildTyping"): letters, figures, the keys that move and rub out. Not Enter,
// Escape or Tab, which do something.
bool BuildRunner::typing(QObject* o, QEvent* e) const {
  auto* line = qobject_cast<QLineEdit*>(o);
  if (!line || !line->hasFocus() || line->isReadOnly() || !line->property("buildTyping").toBool()) return false;
  if (e->type() == QEvent::InputMethod) return true;
  auto* k = static_cast<QKeyEvent*>(e);
  if (k->modifiers() & (Qt::ControlModifier | Qt::AltModifier | Qt::MetaModifier)) return false;
  switch (k->key()) {
    case Qt::Key_Return: case Qt::Key_Enter: case Qt::Key_Escape: case Qt::Key_Tab: case Qt::Key_Backtab:
    case Qt::Key_Up: case Qt::Key_Down: case Qt::Key_PageUp: case Qt::Key_PageDown:
      return false;
    default:
      return true;
  }
}

bool BuildRunner::eventFilter(QObject* o, QEvent* e) {
  const QEvent::Type t = e->type();
  // (Waiting, and the worker still at it. Should something have opened a menu
  // or a dialog from inside the wait -- nothing is meant to -- the wait cannot
  // end until that closes: once the worker is done, clicks get through to
  // close it, and the design is the main thread's to read again by then.)
  if (!myWaiting || !myWorker || myWorker->done()) {
    // Nothing to do but for one thing: a press that was swallowed while a
    // rebuild ran has its release swallowed too, or the release would be a
    // click on its own.
    if (mySwallowedButtons && o->isWidgetType()) {
      if (t == QEvent::MouseButtonRelease) {
        const Qt::MouseButton b = static_cast<QMouseEvent*>(e)->button();
        if (mySwallowedButtons & b) {
          mySwallowedButtons &= ~Qt::MouseButtons(b);
          e->accept();
          return true;
        }
      } else if (t == QEvent::MouseButtonPress) {
        // (Pressed again: whatever became of the release, this is a new click.)
        mySwallowedButtons &= ~Qt::MouseButtons(static_cast<QMouseEvent*>(e)->button());
      }
    }
    if (!mySwallowedKeys.isEmpty() && o->isWidgetType()) {
      if (t == QEvent::KeyRelease) {
        auto* k = static_cast<QKeyEvent*>(e);
        if (!k->isAutoRepeat() && mySwallowedKeys.remove(k->key())) { e->accept(); return true; }
      } else if (t == QEvent::KeyPress) {
        mySwallowedKeys.remove(static_cast<QKeyEvent*>(e)->key());
      }
    }
    return false;
  }

  // --- waiting on the worker: the design is not the main thread's ---------
  //
  // What is clicked or pressed in the first moment of a rebuild was not done
  // in answer to anything seen of it -- Enter on a value whose preview has
  // just begun to build, the next click of a line being drawn. Standing
  // still, the window used to take those when it came back; so they are kept
  // now, in order, and delivered when the rebuild is over. After that moment
  // the rebuild is on show, and a click or a key is swallowed and answered
  // with "Building".
  const bool early = mySince.elapsed() < kGraceMs;
  // A shortcut is a command, whoever it is sent to.
  if (t == QEvent::Shortcut) {
    if (early) keep(o, e);
    return true;
  }
  // The rest is told apart at the widget it is for. (The same click or key
  // comes by first for the window it is in: that is let on its way here.)
  if (!o->isWidgetType()) return false;
  const bool canvas = o == myViewport.data();
  const Qt::MouseButtons camera = Qt::MiddleButton | Qt::RightButton;
  switch (t) {
    case QEvent::MouseButtonPress:
    case QEvent::MouseButtonDblClick: {
      const Qt::MouseButton b = static_cast<QMouseEvent*>(e)->button();
      // The view is turned, moved and zoomed with the middle and the right
      // button: those are the canvas's, which does nothing else with them now.
      if (canvas && t == QEvent::MouseButtonPress && (camera & b)) return false;
      if (early) {
        myKeptButtons |= b;
        keep(o, e);
      } else {
        mySwallowedButtons |= b;
        myKeptButtons &= ~Qt::MouseButtons(b);
        ++mySwallowed;
        emit held();
      }
      e->accept();
      return true;
    }
    case QEvent::MouseMove: {
      const Qt::MouseButtons down = static_cast<QMouseEvent*>(e)->buttons();
      if (canvas && (down & camera & ~mySwallowedButtons & ~myKeptButtons)) return false;
      // (With a kept press: the drag it began. Otherwise where the cursor
      // had got to, once, for whatever is clicked next.)
      if ((down & myKeptButtons) || (early && !(down & mySwallowedButtons))) keepMove(o, e);
      e->accept();
      return true;
    }
    case QEvent::MouseButtonRelease: {
      const Qt::MouseButton b = static_cast<QMouseEvent*>(e)->button();
      if (mySwallowedButtons & b) {
        mySwallowedButtons &= ~Qt::MouseButtons(b);
        e->accept();
        return true;
      }
      if (canvas && (camera & b) && !(myKeptButtons & b)) return false;
      // Of a press that was kept; or of one from before the rebuild began, on
      // something that is waiting for it to come up. Told when it is over.
      myKeptButtons &= ~Qt::MouseButtons(b);
      keep(o, e);
      e->accept();
      return true;
    }
    case QEvent::Wheel:
      if (canvas) return false;
      if (early) keep(o, e);
      e->accept();
      return true;
    case QEvent::ShortcutOverride:
      if (typing(o, e)) return false;
      // (Early: left to say whether it is a shortcut -- which is then kept,
      // above, as the key itself would be. Later: taken, so that no shortcut
      // is looked for, and the key itself comes next and is swallowed.)
      if (early) return false;
      e->accept();
      return true;
    case QEvent::KeyPress: {
      if (typing(o, e)) return false;
      auto* k = static_cast<QKeyEvent*>(e);
      if (early) {
        keep(o, e);
      } else if (!k->isAutoRepeat()) {
        mySwallowedKeys.insert(k->key());
        ++mySwallowed;
        emit held();
      }
      e->accept();
      return true;
    }
    case QEvent::KeyRelease: {
      auto* k = static_cast<QKeyEvent*>(e);
      if (!k->isAutoRepeat() && mySwallowedKeys.remove(k->key())) { e->accept(); return true; }
      if (typing(o, e)) return false;
      // Of a key that was kept, or one down since before the rebuild.
      if (!k->isAutoRepeat()) keep(o, e);
      e->accept();
      return true;
    }
    case QEvent::InputMethod:
      if (typing(o, e)) return false;
      e->accept();
      return true;
    // Moving on and off things, and the cursor going from one field to
    // another: nothing is done about them now, and none is lost.
    case QEvent::Enter: case QEvent::Leave:
    case QEvent::HoverEnter: case QEvent::HoverLeave:
    case QEvent::FocusIn: case QEvent::FocusOut:
      keep(o, e);
      return true;
    case QEvent::Close: {
      // Closed when the rebuild is over (and asked then whether to save).
      // Asked again of one that is not getting there: nothing can be saved
      // of a design the worker has, and the window must always close.
      if (++gClosesAsked > 1 && mySince.elapsed() > kStuckMs) std::_Exit(1);
      if (gClosesAsked > 1) { e->ignore(); return true; }
      Kept k;
      k.to = o;
      k.close = true;
      myKept.push_back(std::move(k));
      e->ignore();
      return true;
    }
    case QEvent::DragEnter: case QEvent::DragMove: case QEvent::Drop:
      e->ignore();
      return true;
    case QEvent::ContextMenu: case QEvent::ToolTip: case QEvent::WhatsThis: case QEvent::HoverMove:
    case QEvent::TabletPress: case QEvent::TabletMove: case QEvent::TabletRelease:
    case QEvent::TouchBegin: case QEvent::TouchUpdate: case QEvent::TouchEnd: case QEvent::TouchCancel:
    case QEvent::NativeGesture: case QEvent::StatusTip:
      e->accept();
      return true;
    default:
      return false;
  }
}
