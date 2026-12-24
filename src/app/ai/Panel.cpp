#include "Panel.hpp"

#include "ConnectionsDialog.hpp"
#include "Icons.hpp"
#include "Project.hpp"
#include "Theme.hpp"

#include <QAction>
#include <QClipboard>
#include <QDateTime>
#include <QDragEnterEvent>
#include <QFile>
#include <QFileDialog>
#include <QGuiApplication>
#include <QHBoxLayout>
#include <QJsonDocument>
#include <QKeyEvent>
#include <QLabel>
#include <QMenu>
#include <QMimeData>
#include <QMouseEvent>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QSaveFile>
#include <QScrollArea>
#include <QScrollBar>
#include <QTimer>
#include <QToolButton>
#include <QUrl>
#include <QVBoxLayout>

#include <algorithm>
#include <utility>

namespace ai {
namespace {

constexpr int kNarrowest = 320;
constexpr int kMostAttached = 10;
constexpr int kMostTold = 40000;       // letters of what was said before
constexpr int kMostShown = 120;        // passages put up again
const char* kKept = "/conversation.json";

QToolButton* iconButton(const char* icon, const QString& tip, QWidget* parent) {
  auto* b = new QToolButton(parent);
  theme::follow(b, [b, icon] { b->setIcon(icons::get(icon, 32)); });
  b->setIconSize(QSize(18, 18));
  b->setFixedSize(30, 30);
  b->setToolTip(tip);
  b->setAccessibleName(tip);
  b->setCursor(Qt::PointingHandCursor);
  return b;
}

}  // namespace

Panel::Panel(Tools& tools, McpServer& mcp, std::function<QString(bool)> folder, QWidget* parent)
    : QFrame(parent), myTools(tools), myMcp(mcp), myFolder(std::move(folder)) {
  setObjectName("aiPanel");
  setFixedWidth(columnWidth());
  setMouseTracking(true);
  setAcceptDrops(true);
  theme::sheet(this, [] {
    return QString(
        "#aiPanel { background:%1; border:none; border-left:1px solid %2; }"
        "QScrollArea, #aiTalk { background:%1; border:none; }"
        "QToolButton { background:transparent; border:none; border-radius:8px; color:%3; font-size:13px; padding:0; }"
        "QToolButton:hover { background:%4; } QToolButton:pressed { background:%5; }"
        "QToolButton:disabled { color:%6; }"
        "#aiName { font-weight:600; padding:6px 10px; } #aiName::menu-indicator { image:none; width:0; }"
        "#aiMine { background:%4; border-radius:10px; padding:8px 11px; color:%3; font-size:13px; }"
        "#aiSaid { background:transparent; border:none; padding:0; color:%3; font-size:13px; }"
        "#aiDoing { color:%7; font-size:12px; padding:2px 4px 2px 0; } #aiDoing:hover { background:transparent; color:%3; }"
        "#aiDoing:checked { background:transparent; } #aiDone { color:%7; font-size:12px; }"
        "#aiAsk { background:%1; border:1px solid %11; border-radius:12px; } #aiAskTitle { color:%3; font-size:13px; font-weight:600; }"
        "#aiAskWhat { color:%3; font-size:12px; font-family:'IBM Plex Mono',monospace; background:%4; border-radius:8px; padding:7px 9px; }"
        "#aiAsk QPushButton { font-size:12px; padding:5px 11px; min-width:0; min-height:0; }"
        "#aiAllow { background:%12; color:%13; border:1px solid %12; }"
        "#aiModel { color:%7; font-size:12px; }"
        "#aiWrong { color:%8; font-size:13px; }"
        "#aiBox { background:%9; border:1px solid %2; border-radius:12px; }"
        "#aiBox QPlainTextEdit { background:transparent; border:none; padding:0; min-height:0; color:%3; font-size:13px; }"
        "#aiChip { background:%4; border-radius:8px; font-size:12px; padding:4px 8px; }")
        .arg(theme::kSurface, theme::kLine, theme::kText, theme::kHover, theme::kPressed, theme::kTextFaint, theme::kTextDim,
             theme::kError, theme::kField)
        .arg(theme::kAccent, theme::kAccentDim, theme::kTextOnAcc);
  });
  auto* col = new QVBoxLayout(this);
  col->setContentsMargins(13, 8, 12, 12);
  col->setSpacing(8);

  auto* head = new QHBoxLayout;
  head->setSpacing(2);
  myName = new QToolButton(this);
  myName->setObjectName("aiName");
  myName->setToolButtonStyle(Qt::ToolButtonTextOnly);
  myName->setPopupMode(QToolButton::InstantPopup);
  myName->setCursor(Qt::PointingHandCursor);
  auto* menu = new QMenu(myName);
  myName->setMenu(menu);
  connect(menu, &QMenu::aboutToShow, this, [this, menu] {
    menu->clear();
    for (const Connection& c : connections()) {
      if (!c.ready()) continue;
      QAction* a = menu->addAction(c.model.isEmpty() ? c.name : c.name + "  " + c.model, this, [this, id = c.id] { use(id); });
      a->setCheckable(true);
      a->setChecked(c.id == myConnection.id);
    }
    if (!menu->isEmpty()) menu->addSeparator();
    menu->addAction("Connections", this, [this] { openConnections(); });
  });
  head->addWidget(myName);
  myModel = new QLabel(this);
  myModel->setObjectName("aiModel");
  head->addWidget(myModel);
  head->addStretch(1);
  auto* fresh = iconButton("appbar-plus", "New conversation", this);
  connect(fresh, &QToolButton::clicked, this, [this] { newConversation(); focusLine(); });
  head->addWidget(fresh);
  auto* close = iconButton("Delete", "Close", this);
  connect(close, &QToolButton::clicked, this, &Panel::closed);
  head->addWidget(close);
  col->addLayout(head);

  myScroll = new QScrollArea(this);
  myScroll->setWidgetResizable(true);
  myScroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
  myScroll->setFocusPolicy(Qt::NoFocus);
  auto* talk = new QWidget;
  talk->setObjectName("aiTalk");
  myTalk = new QVBoxLayout(talk);
  myTalk->setContentsMargins(2, 4, 8, 4);
  myTalk->setSpacing(12);
  myTalk->addStretch(1);
  myScroll->setWidget(talk);
  col->addWidget(myScroll, 1);
  // Kept at the end while it is at the end; left alone once it is scrolled up.
  QScrollBar* bar = myScroll->verticalScrollBar();
  connect(bar, &QScrollBar::rangeChanged, this, [this, bar] { if (myAtEnd) bar->setValue(bar->maximum()); });
  connect(bar, &QScrollBar::valueChanged, this, [this, bar](int v) { myAtEnd = v >= bar->maximum() - 24; });

  myConnect = new QPushButton("Connect an AI", this);
  myConnect->setCursor(Qt::PointingHandCursor);
  connect(myConnect, &QPushButton::clicked, this, [this] { openConnections(); });
  col->addWidget(myConnect, 0, Qt::AlignLeft);

  auto* box = new QFrame(this);
  box->setObjectName("aiBox");
  auto* in = new QVBoxLayout(box);
  in->setContentsMargins(8, 6, 6, 6);
  in->setSpacing(4);
  myAttachRow = new QWidget(box);
  myAttachments = new QHBoxLayout(myAttachRow);
  myAttachments->setContentsMargins(0, 2, 0, 0);
  myAttachments->setSpacing(4);
  myAttachRow->hide();
  in->addWidget(myAttachRow);
  myLine = new QPlainTextEdit(box);
  myLine->setPlaceholderText("Message");
  myLine->setAccessibleName("Message");
  myLine->setTabChangesFocus(true);
  myLine->setAcceptDrops(false);       // a file dropped on it is attached, not written out
  myLine->installEventFilter(this);
  auto grow = [this] {
    const int all = std::max(1, int(myLine->document()->size().height())), lines = std::min(all, 7);
    myLine->setVerticalScrollBarPolicy(all > lines ? Qt::ScrollBarAsNeeded : Qt::ScrollBarAlwaysOff);
    myLine->setFixedHeight(lines * myLine->fontMetrics().lineSpacing() + 2 * int(myLine->document()->documentMargin()) + 4);
  };
  connect(myLine, &QPlainTextEdit::textChanged, this, grow);
  in->addWidget(myLine);
  myMeter = new Meter(box);
  myMeter->hide();
  in->addWidget(myMeter);
  auto* row = new QHBoxLayout;
  row->setSpacing(2);
  auto* clip = iconButton("ai-attach", "Attach a picture or video", box);
  connect(clip, &QToolButton::clicked, this, [this] { attach(QFileDialog::getOpenFileNames(this, "Attach", QString(), fileFilter())); });
  row->addWidget(clip);
  row->addStretch(1);
  myTalkButton = iconButton("ai-mic", "Speak", box);
  connect(myTalkButton, &QToolButton::clicked, this, [this] { this->talk(); });
  row->addWidget(myTalkButton);
  mySend = iconButton("ai-send", "Send", box);
  connect(mySend, &QToolButton::clicked, this, [this] {
    // Sent while still speaking: what was said goes with it.
    if (myVoice->listening()) { mySendHeard = true; myVoice->stop(); }
    else if (myBusy) stop();
    else send(myLine->toPlainText());
  });
  row->addWidget(mySend);
  in->addLayout(row);
  col->addWidget(box);
  grow();

  myVoice = new Voice(this);
  connect(myVoice, &Voice::level, myMeter, &Meter::add);
  connect(myVoice, &Voice::changed, this, [this] { showVoice(); });
  connect(myVoice, &Voice::heard, this, [this](const QString& w) { heard(w, std::exchange(mySendHeard, false)); });
  connect(myVoice, &Voice::failed, this, [this](const QString& why) { mySendHeard = false; wrong(why, false); });

  myDraw = new QTimer(this);
  myDraw->setSingleShot(true);
  myDraw->setInterval(60);
  connect(myDraw, &QTimer::timeout, this, [this] { if (myAnswer) myAnswer->setWords(mySaid); });
  // What it does to the design, said as it happens, on one line between its words.
  connect(&myTools, &Tools::called, this, [this](const QString& what) { did(what, {}); });
  use(chosenConnection());
}

void Panel::focusLine() { myLine->setFocus(); }

void Panel::did(const QString& what, const QString& detail) {
  if (!myBusy) return;
  settle();
  if (!myDoing) { myDoing = new Doings; add(myDoing); }
  myDoing->add(what, detail);
  note({{"who", "did"}, {"what", what}, {"detail", detail.left(300)}});
}

// ------------------------------------------------------------------------ voice

QString Panel::typed() const { return myLine->toPlainText(); }
void Panel::clearLine() { myLine->clear(); }

void Panel::talk() {
  if (myVoice->listening()) myVoice->stop();
  else if (!myVoice->writing()) { myMeter->clear(); myVoice->start(); }
}

void Panel::heard(const QString& words, bool now) {
  QTextCursor c = myLine->textCursor();
  c.movePosition(QTextCursor::End);
  const QString before = myLine->toPlainText();
  c.insertText(before.isEmpty() || before.back().isSpace() ? words : " " + words);
  myLine->setTextCursor(c);
  focusLine();
  if (now) send(myLine->toPlainText());
}

void Panel::showVoice() {
  const bool on = myVoice->listening(), writing = myVoice->writing();
  myMeter->setVisible(on);
  myLine->setVisible(!on);
  myLine->setPlaceholderText(writing ? "Writing it down" : "Message");
  myTalkButton->setIcon(icons::get(on ? "ai-stop" : "ai-mic", 32));
  myTalkButton->setToolTip(on ? "Stop listening" : "Speak");
  myTalkButton->setAccessibleName(myTalkButton->toolTip());
  myTalkButton->setEnabled(!writing);
  if (on) setFocus();            // for Enter and Escape: there is no line to type in
}

void Panel::keyPressEvent(QKeyEvent* e) {
  if (myVoice->listening()) {
    if (e->key() == Qt::Key_Escape) { myVoice->cancel(); focusLine(); return; }
    if (e->key() == Qt::Key_Return || e->key() == Qt::Key_Enter) { mySendHeard = true; myVoice->stop(); return; }
  }
  QFrame::keyPressEvent(e);
}

// ----------------------------------------------------------------- how wide it is

void Panel::mousePressEvent(QMouseEvent* e) { if (e->position().x() < 6) myGrab = int(e->position().x()); }
void Panel::mouseMoveEvent(QMouseEvent* e) {
  if (myGrab < 0) { setCursor(e->position().x() < 6 ? Qt::SizeHorCursor : Qt::ArrowCursor); return; }
  const int right = mapToGlobal(QPoint(width(), 0)).x();
  setFixedWidth(std::clamp(right - int(e->globalPosition().x()) + myGrab, kNarrowest, std::max(kNarrowest, parentWidget()->width() / 2)));
}
void Panel::mouseReleaseEvent(QMouseEvent*) { if (myGrab >= 0) { myGrab = -1; keepColumnWidth(width()); } }

void Panel::openConnections() {
  const QString id = editConnections(this, myTools, myMcp, myConnection.id);
  if (!id.isEmpty()) use(id);
  refresh();
}

void Panel::use(const QString& id) {
  Connection c;
  for (const Connection& k : connections()) if (k.id == id && k.ready()) c = k;
  if (c == myConnection) { refresh(); return; }
  // The conversation stays: the one turned to is told it.
  if (myBusy) over();
  letGo();
  myConnection = c;
  if (!c.id.isEmpty()) chooseConnection(c.id);
  refresh();
}

void Panel::refresh() {
  const bool any = !myConnection.id.isEmpty();
  myName->setText(any ? myConnection.name : QString("AI"));
  myModel->setText(myConnection.model);
  myConnect->setVisible(!any);
  mySend->setEnabled(any);
}

void Panel::setBusy(bool on) {
  myBusy = on;
  const char* icon = on ? "ai-stop" : "ai-send";
  mySend->setIcon(icons::get(icon, 32));
  mySend->setToolTip(on ? "Stop" : "Send");
  mySend->setAccessibleName(on ? "Stop" : "Send");
}

void Panel::add(QWidget* w) {
  myTalk->insertWidget(myTalk->count() - 1, w);        // above the stretch
  w->show();
}

QLabel* Panel::passage(const QString& name) {
  auto* l = new QLabel;
  l->setObjectName(name);
  l->setWordWrap(true);
  l->setTextFormat(Qt::PlainText);
  l->setTextInteractionFlags(Qt::TextSelectableByMouse);
  l->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Minimum);
  add(l);
  return l;
}

void Panel::toEnd() {
  myAtEnd = true;
  QScrollBar* b = myScroll->verticalScrollBar();
  b->setValue(b->maximum());
}

// The words so far are a passage: what comes next is another.
void Panel::settle() {
  myDraw->stop();
  if (myAnswer) { myAnswer->setWords(mySaid); note({{"who", "ai"}, {"text", mySaid}}); }
  myAnswer = nullptr;
}

void Panel::setAgent(Agent* a) {
  letGo();
  myAgent = a;
  if (myConnection.id.isEmpty()) { myConnection.id = "given"; myConnection.name = "AI"; }
  mySessions.remove(myConnection.id);
  refresh();
  wire();
}

void Panel::wire() {
  connect(myAgent, &Agent::said, this, [this](const QString& more) {
    if (!myBusy || more.isEmpty()) return;
    if (!myAnswer) {
      mySaid.clear();
      if (myDoing) { myDoing->settle(); myDoing = nullptr; }
      myAnswer = new Words;
      add(myAnswer);
    }
    mySaid += more;
    if (!myDraw->isActive()) myDraw->start();
  });
  connect(myAgent, &Agent::paused, this, [this] { settle(); });
  connect(myAgent, &Agent::did, this, [this](const QString& what, const QString& detail) { did(what, detail); });
  connect(myAgent, &Agent::asks, this, [this](const Question& q) { myQuestions << q; ask(); });
  connect(myAgent, &Agent::finished, this, [this] { over(); });
  connect(myAgent, &Agent::failed, this, [this](const QString& why, bool signIn) {
    over(false);
    wrong(why, signIn);
  });
  connect(myAgent, &Agent::signedIn, this, [this] {
    // The question that found it signed out is asked again.
    if (!myBusy && !myAsked.isEmpty()) { myMedia = myAskedMedia; send(myAsked); }
  });
}

// One at a time, in the order they were asked.
void Panel::ask() {
  if (myAsking || myQuestions.isEmpty()) return;
  settle();
  const Question q = myQuestions.takeFirst();
  myAsking = new Asking(q);
  add(myAsking);
  toEnd();
  connect(myAsking, &Asking::answered, this, [this] { myAsking = nullptr; ask(); }, Qt::QueuedConnection);
}

void Panel::over(bool heard) {
  settle();
  if (myDoing) { myDoing->settle(); myDoing = nullptr; }
  myQuestions.clear();
  if (myAsking) { myAsking->disconnect(this); myAsking->hide(); myAsking->deleteLater(); myAsking = nullptr; }
  if (myBusy) {
    // (One that failed may not have heard the last of it: it is told again.)
    QJsonObject s = mySessions[myConnection.id].toObject();
    if (myAgent) s["session"] = myAgent->session();
    if (heard) s["knows"] = myPast.size();
    mySessions[myConnection.id] = s;
    keep();
  }
  setBusy(false);
  if (std::exchange(mySwitched, false)) {
    // It opened or began another design itself. One with a conversation of its
    // own has that; otherwise this one goes on there.
    const QString there = myFolder(false);
    if (QFile::exists(there + kKept)) opened(); else moved(true);
  }
  emit rested();
}

// ------------------------------------------------------------------- what is kept

void Panel::note(QJsonObject what) { myPast << what; keep(); }

void Panel::keep() {
  if (myHome.isEmpty() || myPast.isEmpty() || !project::prepare(myHome)) return;
  QSaveFile f(myHome + kKept);
  if (!f.open(QIODevice::WriteOnly)) return;
  f.write(QJsonDocument(QJsonObject{{"passages", myPast}, {"sessions", mySessions}}).toJson(QJsonDocument::Indented));
  f.commit();
}

void Panel::opened() {
  if (myBusy) { mySwitched = true; return; }
  clear();
  myHome = myFolder(false);
  QFile f(myHome + kKept);
  if (!f.open(QIODevice::ReadOnly)) return;
  const QJsonObject o = QJsonDocument::fromJson(f.readAll()).object();
  myPast = o["passages"].toArray();
  mySessions = o["sessions"].toObject();
  showPast();
}

void Panel::moved(bool copy) {
  letGo();
  myHome = myFolder(false);
  if (copy) mySessions = {};
  keep();
}

void Panel::letGo() {
  if (myAgent) { myAgent->disconnect(this); myAgent->deleteLater(); myAgent = nullptr; }
}

void Panel::showPast() {
  QPointer<Doings> doing;
  for (qsizetype i = std::max<qsizetype>(0, myPast.size() - kMostShown); i < myPast.size(); ++i) {
    const QJsonObject o = myPast[i].toObject();
    const QString who = o["who"].toString();
    if (who == "did") {
      if (!doing) { doing = new Doings; add(doing); }
      doing->add(o["what"].toString(), o["detail"].toString());
      continue;
    }
    if (doing) { doing->settle(); doing = nullptr; }
    if (who == "you") passage("aiMine")->setText(o["text"].toString());
    else { auto* w = new Words; add(w); w->setWords(mySaid = o["text"].toString()); }
  }
  if (doing) doing->settle();
  toEnd();
}

// `text`, after whatever was said that the one it is for does not know.
QString Panel::missed(const QString& text) const {
  QString before;
  for (qsizetype i = myPast.size(), knows = mySessions[myConnection.id].toObject()["knows"].toInteger(); i-- > std::max<qsizetype>(0, knows);) {
    const QJsonObject o = myPast[i].toObject();
    const QString who = o["who"].toString();
    const QString one = who == "did" ? QString("(%1 %2)").arg(o["what"].toString(), o["detail"].toString()).simplified()
                                     : (who == "you" ? "Owner: " : "AI: ") + o["text"].toString();
    if (before.size() + one.size() > kMostTold) break;
    before = one + "\n\n" + before;
  }
  if (before.isEmpty()) return text;
  return "What was said before in this conversation, as kept with the design. It is a record and not a new request:\n\n" + before +
         "The owner now says:\n\n" + text;
}

void Panel::wrong(const QString& why, bool signIn) {
  passage("aiWrong")->setText(why);
  if (signIn && myAgent && myAgent->canSignIn()) {
    auto* b = new QPushButton("Sign in");
    b->setCursor(Qt::PointingHandCursor);
    b->setSizePolicy(QSizePolicy::Fixed, QSizePolicy::Fixed);
    connect(b, &QPushButton::clicked, this, [this, b] {
      b->setText("Waiting for the browser");
      if (myAgent) myAgent->signIn();
    });
    add(b);
  }
  toEnd();
}

void Panel::newConversation() {
  letGo();
  mySwitched = false;
  over();
  // The one before stays in the folder, under its date.
  if (!myPast.isEmpty())
    QFile::rename(myHome + kKept, myHome + QDateTime::currentDateTime().toString("'/conversation 'yyyy-MM-dd HHmmss'.json'"));
  clear();
}

void Panel::clear() {
  letGo();
  myAnswer = nullptr;
  myDoing = nullptr;
  myPast = {};
  mySessions = {};
  myAsked.clear();
  myAskedMedia.clear();
  mySaid.clear();
  while (myTalk->count() > 1) {
    QLayoutItem* i = myTalk->takeAt(0);
    if (i->widget()) { i->widget()->hide(); i->widget()->deleteLater(); }
    delete i;
  }
}

void Panel::send(const QString& typed) {
  const QString text = typed.trimmed();
  if (myBusy || myConnection.id.isEmpty() || (text.isEmpty() && myMedia.isEmpty())) return;
  myHome = myFolder(true);
  if (!myAgent) {
    QString session = mySessions[myConnection.id].toObject()["session"].toString();
    if (!canResume(myConnection, session)) { session.clear(); mySessions.remove(myConnection.id); }
    myAgent = makeAgent(myConnection, myTools, myMcp, myHome, this, session);
    wire();
  }
  QStringList names;
  for (const Media& m : std::as_const(myMedia)) names << m.name;
  const QString shown = names.isEmpty() ? text : text.isEmpty() ? names.join(", ") : text + "\n\n" + names.join(", ");
  passage("aiMine")->setText(shown);
  const QString whole = missed(text.isEmpty() ? QString("Look at what is attached.") : text);
  note({{"who", "you"}, {"text", shown}});
  myAsked = text;
  myAskedMedia = myMedia;
  const QList<Media> media = myMedia;
  myMedia.clear();
  showAttached();
  myLine->clear();
  mySaid.clear();
  setBusy(true);
  toEnd();
  myAgent->send(whole, media);
}

void Panel::stop() { if (myBusy && myAgent) myAgent->stop(); }

// ------------------------------------------------------------------ attachments

void Panel::attach(const QStringList& paths) {
  for (const QString& p : paths) {
    if (myMedia.size() >= kMostAttached) { wrong(QString("%1 files at most in one message").arg(kMostAttached), false); break; }
    QString why;
    const Media m = Media::file(p, &why);
    if (m.isNull()) wrong(why, false);
    else myMedia << m;
  }
  showAttached();
  focusLine();
}

void Panel::showAttached() {
  while (QLayoutItem* i = myAttachments->takeAt(0)) { if (i->widget()) i->widget()->deleteLater(); delete i; }
  for (int i = 0; i < myMedia.size() && i < 3; ++i) {
    auto* b = new QToolButton;
    b->setObjectName("aiChip");
    b->setText(QFontMetrics(b->font()).elidedText(myMedia[i].name, Qt::ElideMiddle, 72) + QString::fromUtf8("  \u00D7"));
    b->setToolTip("Remove " + myMedia[i].name);
    connect(b, &QToolButton::clicked, this, [this, i] { if (i < myMedia.size()) myMedia.removeAt(i); showAttached(); });
    myAttachments->addWidget(b);
  }
  if (myMedia.size() > 3) myAttachments->addWidget(new QLabel(QString("+%1").arg(myMedia.size() - 3)));
  myAttachments->addStretch(1);
  myAttachRow->setVisible(!myMedia.isEmpty());
}

bool Panel::eventFilter(QObject* o, QEvent* e) {
  if (o == myLine && e->type() == QEvent::KeyPress) {
    auto* k = static_cast<QKeyEvent*>(e);
    if ((k->key() == Qt::Key_Return || k->key() == Qt::Key_Enter) && !(k->modifiers() & Qt::ShiftModifier)) {
      send(myLine->toPlainText());
      return true;
    }
    if (k->key() == Qt::Key_Escape && myBusy) { stop(); return true; }
    if (k->matches(QKeySequence::Paste)) {
      const QMimeData* d = QGuiApplication::clipboard()->mimeData();
      if (d->hasImage() && !d->hasText()) {
        myMedia << Media::picture(qvariant_cast<QImage>(d->imageData()), "Pasted picture");
        showAttached();
        return true;
      }
    }
  }
  return QFrame::eventFilter(o, e);
}

void Panel::dragEnterEvent(QDragEnterEvent* e) {
  for (const QUrl& u : e->mimeData()->urls()) if (u.isLocalFile() && canAttach(u.toLocalFile())) { e->acceptProposedAction(); return; }
}

void Panel::dropEvent(QDropEvent* e) {
  QStringList paths;
  for (const QUrl& u : e->mimeData()->urls()) if (u.isLocalFile()) paths << u.toLocalFile();
  attach(paths);
  e->acceptProposedAction();
}

}  // namespace ai
