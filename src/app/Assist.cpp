#include "Assist.hpp"
#include "Build.hpp"

#include "Icons.hpp"
#include "Theme.hpp"

#include <QAction>
#include <QEvent>
#include <QFileInfo>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QKeyEvent>
#include <QLabel>
#include <QLineEdit>
#include <QMouseEvent>
#include <QPushButton>
#include <QQuickItem>
#include <QTimer>
#include <QToolButton>
#include <QTreeWidget>
#include <QVBoxLayout>

#include <algorithm>
#include <cmath>

namespace {

// The ground every one of these cards stands on.
QString cardSheet(const char* name, int radius) {
  return QString("#%1 { background:%2; border:1px solid %3; border-radius:%4px; }")
      .arg(name, theme::kSurface, theme::kLine).arg(radius);
}

QString listSheet() {
  return QString(
      "QTreeWidget { background:transparent; border:none; outline:none; color:%1; font-size:13px; }"
      "QTreeWidget::item { height:30px; border-radius:0; padding:0 6px; }"
      // A row is one rounded bar, however many columns it has.
      "QTreeWidget::item:first { border-top-left-radius:8px; border-bottom-left-radius:8px; }"
      "QTreeWidget::item:last { border-top-right-radius:8px; border-bottom-right-radius:8px; }"
      "QTreeWidget::item:only-one { border-radius:8px; }"
      "QTreeWidget::item:hover { background:%2; }"
      "QTreeWidget::item:selected { background:%3; color:%1; }")
      .arg(theme::kText, theme::kHover, theme::kActive);
}

QTreeWidget* plainList(QWidget* parent, int columns) {
  auto* t = new QTreeWidget(parent);
  t->setColumnCount(columns);
  t->setHeaderHidden(true);
  t->setRootIsDecorated(false);
  t->setIndentation(0);
  t->setFrameShape(QFrame::NoFrame);
  t->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
  t->setIconSize(QSize(18, 18));
  t->setFocusPolicy(Qt::NoFocus);
  theme::sheet(t, [] { return listSheet(); });
  return t;
}

}  // namespace

// ----------------------------------------------------------------- ActionPill

// (Drawn with Qt Quick: qml/ActionPill.qml.)
ActionPill::ActionPill(QWidget* parent) : QmlCard("ActionPill.qml", parent) {
  if (QQuickItem* r = rootObject()) {
    connect(r, SIGNAL(triggered(int)), this, SLOT(pressed(int)), Qt::QueuedConnection);
    connect(r, SIGNAL(pointed(int)), this, SIGNAL(pointedAt(int)), Qt::QueuedConnection);
  }
}

void ActionPill::pressed(int index) {
  // (Told a turn after the press: if a rebuild is running in the background
  // by then, the command waits until it is over.)
  build::whenIdle(this, [this, index] {
    if (index >= 0 && index < myActions.size() && myActions[index]) myActions[index]->trigger();
  });
}

void ActionPill::setActions(const QList<QAction*>& actions, QAction* first, const QString& note) {
  if (actions == myActions && first == myFirst && note == myNote) return;
  myActions = actions;
  myFirst = first;
  myNote = note;
  QVariantList rows;
  int i = 0;
  for (QAction* a : actions) {
    QVariantMap row;
    row["text"] = a->text();
    row["tip"] = a->toolTip();
    row["first"] = a == first;
    // The action's own picture, in the colours of the moment.
    const QPixmap picture = a->icon().isNull() ? QPixmap() : a->icon().pixmap(QSize(20, 20), devicePixelRatioF());
    row["icon"] = picture.isNull() ? QString()
                                   : qml::keepPixmap(QString("pill%1-%2").arg(quintptr(this)).arg(i), picture);
    rows << row;
    ++i;
  }
  set("actions", rows);
  set("note", note);
}

// ------------------------------------------------------------------- StepCard

StepCard::StepCard(QWidget* parent) : QFrame(parent) {
  setObjectName("stepCard");
  setAttribute(Qt::WA_NoMousePropagation, true);
  setFixedWidth(250);
  theme::sheet(this, [] {
    return cardSheet("stepCard", 14) + QString(
        "QLabel#stepName { color:%1; font-size:13px; font-weight:600; }"
        "QLabel#stepSub { color:%2; font-size:11px; }"
        "QLabel#stepRows { color:%1; font-size:12px; }"
        "QLabel#stepError { color:%3; font-size:12px; }"
        "QLabel#stepIcon { background:%4; border-radius:9px; }"
        "QToolButton { background:%5; color:%1; border:1px solid %6; border-radius:8px; font-size:12px; padding:5px 4px; }"
        "QToolButton:hover { background:%7; }"
        "QToolButton[first=\"true\"] { background:%8; border:1px solid %8; color:white; font-weight:600; }")
        .arg(theme::kText, theme::kTextDim, theme::kError, theme::kActive, theme::kField, theme::kBorder,
             theme::kHover, theme::kAccentDim);
  });
  auto* col = new QVBoxLayout(this);
  col->setContentsMargins(12, 10, 12, 10);
  col->setSpacing(8);
  auto* head = new QHBoxLayout();
  head->setSpacing(10);
  myIcon = new QLabel(this);
  myIcon->setObjectName("stepIcon");
  myIcon->setFixedSize(30, 30);
  myIcon->setAlignment(Qt::AlignCenter);
  auto* names = new QVBoxLayout();
  names->setSpacing(0);
  myName = new QLabel(this);
  myName->setObjectName("stepName");
  mySub = new QLabel(this);
  mySub->setObjectName("stepSub");
  names->addWidget(myName);
  names->addWidget(mySub);
  head->addWidget(myIcon);
  head->addLayout(names, 1);
  col->addLayout(head);
  myRows = new QLabel(this);
  myRows->setObjectName("stepRows");
  myRows->setTextFormat(Qt::RichText);
  col->addWidget(myRows);
  myError = new QLabel(this);
  myError->setObjectName("stepError");
  myError->setWordWrap(true);
  col->addWidget(myError);

  auto* foot = new QHBoxLayout();
  foot->setSpacing(4);
  auto button = [&](const QString& text, bool first) {
    auto* b = new QToolButton(this);
    b->setText(text);
    b->setCursor(Qt::PointingHandCursor);
    b->setFocusPolicy(Qt::NoFocus);
    b->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
    b->setProperty("first", first);
    foot->addWidget(b, 1);
    return b;
  };
  QToolButton* edit = button("Edit", true);
  QToolButton* roll = button("Roll here", false);
  myToggle = button("Off", false);
  col->addLayout(foot);
  // Each closes the card first: what it does rebuilds the timeline under it.
  // (And each comes a turn after its click: if a rebuild is running in the
  // background by then, when that is over.)
  connect(edit, &QToolButton::clicked, this, [this] {
    build::whenIdle(this, [this] { const auto id = myInfo.id; hide(); emit this->edit(id); });
  }, Qt::QueuedConnection);
  connect(roll, &QToolButton::clicked, this, [this] {
    build::whenIdle(this, [this] { const auto id = myInfo.id; hide(); emit rollHere(id); });
  }, Qt::QueuedConnection);
  connect(myToggle, &QToolButton::clicked, this, [this] {
    build::whenIdle(this, [this] { const auto id = myInfo.id; hide(); emit toggle(id); });
  }, Qt::QueuedConnection);

  myHide = new QTimer(this);
  myHide->setSingleShot(true);
  myHide->setInterval(260);
  connect(myHide, &QTimer::timeout, this, [this] { if (!underMouse()) hide(); });
  // Drawn with Qt Quick, by a face that lies over it (Qml.hpp): the step's
  // icon on a soft tile of the accent, the rest as its widgets say.
  new SheetFace(this, 14, [this](QWidget* w, face::Paint& p) {
    if (w != myIcon) return false;
    p.box(p.of(myIcon), 9, theme::kActive);
    p.label(myIcon);
    return true;
  });
  hide();
}

void StepCard::setInfo(const Info& info) {
  myInfo = info;
  myIcon->setPixmap(icons::get(info.icon, 32).pixmap(18, 18));
  myName->setText(info.name);
  mySub->setText(info.sub);
  QString rows;
  for (const auto& [label, value] : info.rows)
    rows += QString("<tr><td style='color:%1; padding-right:14px'>%2</td><td>%3</td></tr>")
                .arg(theme::kTextDim, label.toHtmlEscaped(), value.toHtmlEscaped());
  myRows->setText(rows.isEmpty() ? QString() : "<table cellspacing='0' cellpadding='1'>" + rows + "</table>");
  myRows->setVisible(!rows.isEmpty());
  myError->setText(info.error);
  myError->setVisible(!info.error.isEmpty());
  myToggle->setText(info.off ? "On" : "Off");
  layout()->invalidate();
  setFixedHeight(std::max(sizeHint().height(), layout()->totalHeightForWidth(width())));
}

void StepCard::leaveSoon() { myHide->start(); }
void StepCard::stay() { myHide->stop(); }
void StepCard::enterEvent(QEnterEvent*) { myHide->stop(); }
void StepCard::leaveEvent(QEvent*) { myHide->start(); }

// -------------------------------------------------------------- CommandSearch

CommandSearch::CommandSearch(QWidget* parent) : QFrame(parent) {
  setObjectName("commandSearch");
  setAttribute(Qt::WA_NoMousePropagation, true);
  setFixedWidth(420);
  theme::sheet(this, [] {
    return cardSheet("commandSearch", theme::kRadiusLg) + QString(
        "QLineEdit { background:transparent; color:%1; border:none; border-bottom:1px solid %2; font-size:16px;"
        " padding:12px 14px; }"
        "QLabel { color:%3; font-size:11px; padding:6px 14px 8px 14px; }")
        .arg(theme::kText, theme::kLine, theme::kTextDim);
  });
  auto* col = new QVBoxLayout(this);
  col->setContentsMargins(1, 1, 1, 1);
  col->setSpacing(0);
  myLine = new QLineEdit(this);
  myLine->setPlaceholderText("Command");
  myLine->installEventFilter(this);
  col->addWidget(myLine);
  myList = plainList(this, 2);
  myList->header()->setStretchLastSection(false);
  myList->header()->setSectionResizeMode(0, QHeaderView::Stretch);
  myList->header()->setSectionResizeMode(1, QHeaderView::ResizeToContents);
  auto* box = new QVBoxLayout();
  box->setContentsMargins(6, 6, 6, 0);
  box->addWidget(myList);
  col->addLayout(box);
  myFoot = new QLabel("Enter  run      Ctrl+P  pin      Esc", this);
  col->addWidget(myFoot);
  connect(myLine, &QLineEdit::textChanged, this, [this](const QString& t) { fill(t); });
  connect(myList, &QTreeWidget::itemClicked, this, [this](QTreeWidgetItem* it) {
    myList->setCurrentItem(it);
    run();
  });
  // Drawn with Qt Quick, by a face that lies over it (Qml.hpp). What is
  // typed into is the real field, seen through a hole in the sheet; the
  // commands found are drawn a row each.
  new SheetFace(this, theme::kRadiusLg, [this](QWidget* w, face::Paint& p) {
    if (w == myLine) {
      const QRect at = p.of(myLine);
      p.hole(at);
      p.box(QRectF(1, at.bottom(), width() - 2, 1), 0, theme::kLine);
      return true;
    }
    if (w == myList) {
      if (myHits.empty()) { p.rows(myList); return true; }
      // The commands found: the word, which form it is in the accent, and
      // the names of its values, quietly, at the right.
      const QWidget* port = myList->viewport();
      const QRect within = p.of(port);
      const QTreeWidgetItem* hot = port->underMouse() ? myList->itemAt(port->mapFromGlobal(QCursor::pos())) : nullptr;
      const QFontMetrics fm(myList->font());
      const int px = QFontInfo(myList->font()).pixelSize();
      for (int i = 0; i < myList->topLevelItemCount() && i < int(myHits.size()); ++i) {
        const QTreeWidgetItem* it = myList->topLevelItem(i);
        const Hit& h = myHits[std::size_t(i)];
        const QRect r = myList->visualItemRect(it).translated(within.topLeft());
        if (!r.isValid() || !within.contains(r.center())) continue;
        if (it == myList->currentItem()) p.box(r, 8, theme::kActive);
        else if (it == hot) p.box(r, 8, theme::kHover);
        int x = r.x() + 8;
        if (!h.action->icon().isNull()) p.image(QRectF(x, r.y() + (r.height() - 18) / 2, 18, 18), p.picture(h.action->icon(), 18));
        x += 26;
        const QString word = h.word.isEmpty() ? h.name : h.word;
        p.text(QRectF(x, r.y(), r.right() - 8 - x, r.height()), word, theme::kText, px, 600);
        x += fm.horizontalAdvance(word) + 16;
        if (!h.brief.isEmpty()) {
          p.text(QRectF(x, r.y(), r.right() - 8 - x, r.height()), h.brief, theme::kAccentHi, px - 1);
          x += fm.horizontalAdvance(h.brief) + 14;
        }
        if (!h.args.isEmpty() && r.right() - 8 - x > 30)
          p.text(QRectF(x, r.y(), r.right() - 8 - x, r.height()), h.args, theme::kTextDim, px - 1, 400,
                 Qt::AlignRight | Qt::AlignVCenter, face::Elide);
      }
      return true;
    }
    return false;
  });
  hide();
}

void CommandSearch::open(const QList<QAction*>& commands) {
  myAll = commands;
  myLine->clear();
  fill(QString());
  show();
  raise();
  myLine->setFocus();
}

void CommandSearch::setText(const QString& text) { myLine->setText(text); }
QString CommandSearch::text() const { return myLine->text(); }

QStringList CommandSearch::results() const {
  QStringList out;
  if (!myUnderstood.rows.empty()) return out;
  for (const Hit& h : myHits) out << h.name;
  return out;
}

QStringList CommandSearch::words() const {
  QStringList out;
  if (!myUnderstood.rows.empty()) return out;
  for (const Hit& h : myHits) out << h.word;
  return out;
}

QString CommandSearch::shown(int row) const {
  if (!myUnderstood.rows.empty() || row < 0 || row >= int(myHits.size())) return QString();
  const Hit& h = myHits[std::size_t(row)];
  return h.word + (h.brief.isEmpty() ? QString() : "  " + h.brief) + (h.args.isEmpty() ? QString() : "  " + h.args);
}

QStringList CommandSearch::understood() const {
  QStringList out;
  for (const Line::Row& r : myUnderstood.rows)
    out << r.label + "  " + r.value + (r.missing ? " !" : r.dim ? QString::fromUtf8(" …") : QString());
  return out;
}

void CommandSearch::recall(int step) {
  if (myHistory.isEmpty()) return;
  myRecalled = std::clamp(myRecalled + step, -1, int(myHistory.size()) - 1);
  const int at = myRecalled;
  myLine->setText(at < 0 ? QString() : myHistory[at]);     // (typing in it lets go of the place)
  myRecalled = at;
}

// Best first: the name starts with what was typed, then a word of it does,
// then it is anywhere in it.
QList<QAction*> CommandSearch::find(const QString& typed) const {
  const QString t = typed.trimmed();
  std::vector<std::pair<int, QAction*>> found;
  for (QAction* a : myAll) {
    if (!a || !a->isEnabled() || a->text().isEmpty()) continue;
    const QString name = a->text();
    int rank = -1;
    if (t.isEmpty()) rank = a->shortcut().isEmpty() ? -1 : 0;      // nothing typed: the ones with a key
    else if (name.startsWith(t, Qt::CaseInsensitive)) rank = 0;
    else if (name.contains(" " + t, Qt::CaseInsensitive) || name.contains("-" + t, Qt::CaseInsensitive)) rank = 1;
    else if (name.contains(t, Qt::CaseInsensitive)) rank = 2;
    if (rank >= 0) found.emplace_back(rank, a);
  }
  // Letters from the middle of a word ("rou" in Ground) only when nothing
  // starts with them.
  if (std::any_of(found.begin(), found.end(), [](const auto& f) { return f.first < 2; }))
    found.erase(std::remove_if(found.begin(), found.end(), [](const auto& f) { return f.first == 2; }), found.end());
  std::stable_sort(found.begin(), found.end(), [](const auto& x, const auto& y) {
    if (x.first != y.first) return x.first < y.first;
    return x.second->text().size() < y.second->text().size();
  });
  QList<QAction*> out;
  QStringList seen;
  for (const auto& [rank, a] : found) {
    if (out.size() >= 8) break;
    if (seen.contains(a->text())) continue;        // one command, two buttons
    seen << a->text();
    out << a;
  }
  return out;
}

void CommandSearch::fill(const QString& typed) {
  myRecalled = -1;
  myUnderstood = myRead ? myRead(typed) : Line();
  myList->clear();
  if (!myUnderstood.rows.empty()) {
    // A command and its values: what was understood, a row each -- what it
    // is on the left, what it was given on the right; what is still wanted
    // in the error colour.
    for (const Line::Row& r : myUnderstood.rows) {
      auto* it = new QTreeWidgetItem(myList);
      it->setText(0, r.label);
      it->setText(1, r.value);
      it->setForeground(0, QColor(theme::kTextDim));
      it->setForeground(1, QColor(r.missing ? theme::kError : r.dim ? theme::kTextFaint : theme::kText));
      it->setTextAlignment(1, Qt::AlignRight | Qt::AlignVCenter);
      it->setFlags(Qt::ItemIsEnabled);
    }
    myList->setCurrentItem(nullptr);
    myHits.clear();
    myFoot->setText(myUnderstood.ok ? "Enter  run      Esc" : "Esc");
  } else {
    // A search: each command found, as the one word it is typed as, which
    // form of it that is, and the names of its values.
    myHits.clear();
    if (myFind) myHits = myFind(typed);
    else
      for (QAction* a : find(typed)) myHits.push_back({QString(), QString(), QString(), a->text(), a});
    for (const Hit& h : myHits) {
      auto* it = new QTreeWidgetItem(myList);
      it->setIcon(0, h.action->icon());
      it->setText(0, h.word.isEmpty() ? h.name : h.word);
      it->setText(1, h.args);
      it->setForeground(1, QColor(theme::kTextDim));
      it->setTextAlignment(1, Qt::AlignRight | Qt::AlignVCenter);
      it->setData(0, Qt::UserRole, QVariant::fromValue(static_cast<QObject*>(h.action)));
    }
    if (myList->topLevelItemCount() > 0) myList->setCurrentItem(myList->topLevelItem(0));
    myFoot->setText(QString::fromUtf8("Enter  run      Ctrl+P  pin      ↑  last      Esc"));
  }
  // As tall as its parts: the field, the rows found, the line of keys. (Its
  // own size hint is a step behind the list's new height.)
  const int rows = std::max(1, myList->topLevelItemCount()) * 30 + 4;
  myList->setFixedHeight(rows);
  setFixedHeight(2 + myLine->sizeHint().height() + 6 + rows + myFoot->sizeHint().height());
}

bool CommandSearch::run() {
  const QString line = myLine->text().trimmed();
  auto remember = [&] {
    if (line.isEmpty()) return;
    myHistory.removeAll(line);
    myHistory.prepend(line);
    while (myHistory.size() > 20) myHistory.removeLast();
  };
  if (!myUnderstood.rows.empty()) {
    // A word that was not understood: nothing runs, and the line stays to be put right.
    if (!myUnderstood.ok) return false;
    remember();
    hide();
    emit closed();
    QTimer::singleShot(0, this, [this, line] { build::whenIdle(this, [this, line] { emit lineEntered(line); }); });
    return true;
  }
  QTreeWidgetItem* it = myList->currentItem();
  auto* a = it ? qobject_cast<QAction*>(it->data(0, Qt::UserRole).value<QObject*>()) : nullptr;
  if (!a) return false;
  remember();
  hide();
  emit closed();
  // The one marked, by the word it is typed as (which may be a form of a
  // command: "chamfer2").
  const int row = myList->indexOfTopLevelItem(it);
  if (row >= 0 && row < int(myHits.size()) && !myHits[std::size_t(row)].word.isEmpty()) {
    const QString word = myHits[std::size_t(row)].word;
    QTimer::singleShot(0, this, [this, word] { build::whenIdle(this, [this, word] { emit lineEntered(word); }); });
    return true;
  }
  // After the card has gone: the command may want the canvas at once.
  QTimer::singleShot(0, a, [a] { build::whenIdle(a, [a] { a->trigger(); }); });
  return true;
}

bool CommandSearch::eventFilter(QObject* o, QEvent* e) {
  if (o == myLine && e->type() == QEvent::KeyPress) {
    auto* k = static_cast<QKeyEvent*>(e);
    const int n = myList->topLevelItemCount();
    const int at = myList->indexOfTopLevelItem(myList->currentItem());
    switch (k->key()) {
      case Qt::Key_Escape: hide(); emit closed(); return true;
      case Qt::Key_Return:
      case Qt::Key_Enter:  run(); return true;
      // On an empty line -- or one that was called back -- Up and Down go
      // through the lines run before.
      case Qt::Key_Down:
        if (myRecalled >= 0) recall(-1);
        else if (n && myUnderstood.rows.empty()) myList->setCurrentItem(myList->topLevelItem((at + 1) % n));
        return true;
      case Qt::Key_Up:
        if (myRecalled >= 0 || (myLine->text().isEmpty() && !myHistory.isEmpty())) recall(1);
        else if (n && myUnderstood.rows.empty()) myList->setCurrentItem(myList->topLevelItem((at + n - 1) % n));
        return true;
      case Qt::Key_P:
        if (k->modifiers() & Qt::ControlModifier) {
          QTreeWidgetItem* it = myList->currentItem();
          if (auto* a = it ? qobject_cast<QAction*>(it->data(0, Qt::UserRole).value<QObject*>()) : nullptr)
            emit pinRequested(a, myList->viewport()->mapToGlobal(myList->visualItemRect(it).bottomLeft()));
          return true;
        }
        break;
      default: break;
    }
  }
  if (o == myLine && e->type() == QEvent::FocusOut && isVisible()) {
    // Clicked away: it goes, unless a menu of its own took the focus.
    if (static_cast<QFocusEvent*>(e)->reason() != Qt::PopupFocusReason) { hide(); emit closed(); }
  }
  return QFrame::eventFilter(o, e);
}

// ------------------------------------------------------------------- SizeChip

SizeChip::SizeChip(QWidget* parent) : QFrame(parent) {
  setObjectName("sizeChip");
  setAttribute(Qt::WA_NoMousePropagation, true);
  theme::sheet(this, [] {
    return QString(
        "#sizeChip { background:%1; border:1px solid %2; border-radius:10px; }"
        "#sizeChip[editing=\"true\"] { border:2px solid %2; }"
        "#sizeChip[warn=\"true\"] { border:2px solid %7; }"
        "QLineEdit { background:transparent; border:none; color:%3; font-family:'IBM Plex Mono','DejaVu Sans Mono',monospace;"
        " font-size:13px; padding:0; selection-background-color:%4; selection-color:%3; }"
        "QLabel { color:%5; font-size:11px; }"
        "QLabel#sizePrefix { color:%6; font-size:13px; }")
        .arg(theme::kSurface, theme::kAccent, theme::kText, theme::kActiveHi, theme::kTextDim, theme::kAccentHi, theme::kError);
  });
  auto* col = new QVBoxLayout(this);
  col->setContentsMargins(9, 4, 9, 4);
  col->setSpacing(0);
  auto* row = new QHBoxLayout();
  row->setSpacing(4);
  myPrefix = new QLabel(this);
  myPrefix->setObjectName("sizePrefix");
  myLine = new QLineEdit(this);
  myLine->setAlignment(Qt::AlignRight);
  myLine->setCursor(Qt::SizeHorCursor);
  // The keyboard goes to it only on a click that was not a drag (scrub()):
  // by its own policy it would take it at the press, and no drag would start.
  myLine->setFocusPolicy(Qt::NoFocus);
  setCursor(Qt::SizeHorCursor);
  myLine->installEventFilter(this);
  myUnit = new QLabel(this);
  row->addWidget(myPrefix);
  row->addWidget(myLine, 1);
  row->addWidget(myUnit);
  col->addLayout(row);
  myTag = new QLabel(this);
  myTag->setToolTip("Double-click to name this size");
  col->addWidget(myTag);
  myName = new QLineEdit(this);
  myName->setPlaceholderText("name");
  myName->setFixedHeight(20);
  myName->setStyleSheet("font-family:'IBM Plex Sans','DejaVu Sans',sans-serif; font-size:11px;");
  myName->installEventFilter(this);
  myName->hide();
  col->addWidget(myName);
  connect(myName, &QLineEdit::returnPressed, this, [this] {
    const QString n = myName->text().trimmed();
    myName->hide();
    myTag->show();
    adjustSize();
    if (!n.isEmpty()) emit named(n);
  });
  connect(myLine, &QLineEdit::returnPressed, this, [this] {
    const QString text = myLine->text().trimmed();
    myLine->clearFocus();
    if (!text.isEmpty() && text != myValue) emit edited(text);
    else myLine->setText(myValue);
  });
  // Drawn with Qt Quick, by a face that lies over it (Qml.hpp): an accent
  // outline, heavier while the number is being typed. The number is drawn
  // until then; the field it is typed into (and the one its name is typed
  // into) is the real one, seen through a hole in the sheet.
  new SheetFace(this, 10, [this](QWidget* w, face::Paint& p) {
    if (w != this) return true;
    const bool typing = myLine->hasFocus();
    p.sheet["line"] = QString(myWarn ? theme::kError : theme::kAccent);
    p.sheet["lineWidth"] = typing || myWarn ? 2 : 1;
    if (!myPrefix->isHidden()) p.label(myPrefix);
    if (typing) p.hole(p.of(myLine));
    else p.text(p.of(myLine), myLine->text(), theme::kText, 13, 400, Qt::AlignRight | Qt::AlignVCenter, face::Mono);
    p.label(myUnit);
    if (!myTag->isHidden()) p.label(myTag);
    if (!myName->isHidden()) p.hole(p.of(myName));
    return true;
  });
  hide();
}

void SizeChip::setSize(const QString& prefix, const QString& value, const QString& unit, const QString& tag) {
  myValue = value;
  myPrefix->setText(prefix);
  myPrefix->setVisible(!prefix.isEmpty());
  if (!myLine->hasFocus()) myLine->setText(value);
  myUnit->setText(unit);
  myTag->setText(tag);
  // As wide as what it says, with room to type a little more.
  myLine->ensurePolished();
  const int field = std::max(34, myLine->fontMetrics().horizontalAdvance(value) + 18);
  myLine->setFixedWidth(field);
  adjustSize();
}

void SizeChip::setWarn(bool on) {
  if (myWarn == on) return;
  myWarn = on;
  setProperty("warn", on);
  style()->unpolish(this);
  style()->polish(this);
  update();
}

QString SizeChip::value() const { return myValue; }
QString SizeChip::tag() const { return myTag->text(); }
bool SizeChip::editing() const { return myLine->hasFocus(); }

void SizeChip::type(const QString& text) {
  if (!text.trimmed().isEmpty() && text.trimmed() != myValue) emit edited(text.trimmed());
}

void SizeChip::enterEvent(QEnterEvent*) { emit pointedAt(true); }
void SizeChip::leaveEvent(QEvent*) { emit pointedAt(false); }

void SizeChip::mouseDoubleClickEvent(QMouseEvent* e) {
  if (!myTag->geometry().contains(e->position().toPoint())) return;
  // Its name, typed where the size is.
  myPressed = false;
  myTag->hide();
  myName->clear();
  myName->setFixedWidth(std::max(70, myTag->width()));
  myName->show();
  adjustSize();
  myName->setFocus(Qt::MouseFocusReason);
}

void SizeChip::mousePressEvent(QMouseEvent* e) { scrub(e); }
void SizeChip::mouseMoveEvent(QMouseEvent* e) { scrub(e); }
void SizeChip::mouseReleaseEvent(QMouseEvent* e) { scrub(e); }

void SizeChip::drag(int pixels) {
  bool ok = false;
  const double from = myValue.toDouble(&ok);
  if (!ok) return;
  const double moved = std::round(from) + std::trunc(pixels / 6.0);
  const double v = mySigned ? moved : std::max(1.0, moved);
  const QString t = QString::number(v, 'f', 0);
  if (t != myValue) emit edited(t);
}

// Drag the number sideways to change it: a step every few pixels, finer with
// Shift, coarser with Ctrl, and round numbers all the way. Let go and the
// model follows. A press that does not move is a click to type.
bool SizeChip::scrub(QEvent* e) {
  if (myLine->hasFocus()) return false;
  if (e->type() == QEvent::MouseButtonPress && static_cast<QMouseEvent*>(e)->button() == Qt::LeftButton) {
    bool ok = false;
    myScrubFrom = myValue.toDouble(&ok);
    // (What is not a number -- a limit not set, shown as a dash -- cannot be
    // dragged; a click on it still opens it to be typed.)
    myCanScrub = ok;
    myPressed = ok || mySigned;
    myScrubbing = false;
    myPressX = int(static_cast<QMouseEvent*>(e)->globalPosition().x());
    emit pressed();
    return myPressed;
  }
  if (e->type() == QEvent::MouseMove && myPressed) {
    if (!myCanScrub) return true;
    auto* m = static_cast<QMouseEvent*>(e);
    const int dx = int(m->globalPosition().x()) - myPressX;
    if (!myScrubbing && std::abs(dx) < 4) return true;
    myScrubbing = true;
    const double step = (m->modifiers() & Qt::ShiftModifier) ? 0.1 : (m->modifiers() & Qt::ControlModifier) ? 5.0 : 1.0;
    // From the nearest whole step, so the figures passed are round ones.
    const double to = std::round(myScrubFrom / step) * step + std::trunc(dx / 6.0) * step;
    const double v = mySigned ? to : std::max(step, to);
    const QString t = QString::number(v, 'f', step < 1 ? 1 : 0);
    if (t != myLine->text()) { myLine->setText(t); emit scrubbed(t); }
    return true;
  }
  if (e->type() == QEvent::MouseButtonRelease && myPressed) {
    myPressed = false;
    if (myScrubbing) {
      myScrubbing = false;
      const QString t = myLine->text();
      emit scrubDone(t != myValue);
      if (t != myValue) emit edited(t);
    } else {
      myLine->setFocus(Qt::MouseFocusReason);
    }
    return true;
  }
  return false;
}

bool SizeChip::eventFilter(QObject* o, QEvent* e) {
  if (o == myName && (e->type() == QEvent::FocusOut ||
                      (e->type() == QEvent::KeyPress && static_cast<QKeyEvent*>(e)->key() == Qt::Key_Escape))) {
    myName->hide();
    myTag->show();
    adjustSize();
    if (e->type() == QEvent::KeyPress) { if (parentWidget()) parentWidget()->setFocus(); return true; }
  }
  if (o == myLine && scrub(e)) return true;
  if (o == myLine) {
    if (e->type() == QEvent::FocusIn) {
      setProperty("editing", true);
      style()->unpolish(this);
      style()->polish(this);
      QTimer::singleShot(0, myLine, [this] { myLine->selectAll(); });
    } else if (e->type() == QEvent::FocusOut) {
      setProperty("editing", false);
      style()->unpolish(this);
      style()->polish(this);
      myLine->setText(myValue);
    } else if (e->type() == QEvent::KeyPress && static_cast<QKeyEvent*>(e)->key() == Qt::Key_Escape) {
      myLine->setText(myValue);
      myLine->clearFocus();
      if (parentWidget()) parentWidget()->setFocus();
      return true;
    }
  }
  return QFrame::eventFilter(o, e);
}

// ------------------------------------------------------------------ GuardCard

GuardCard::GuardCard(QWidget* parent, const QString& title, int width, std::function<const char*()> tone)
    : QFrame(parent), myTitle(title), myTone(tone ? std::move(tone) : [] { return theme::kCreate; }) {
  setObjectName("guardCard");
  setAttribute(Qt::WA_NoMousePropagation, true);
  setFixedWidth(width);
  theme::sheet(this, [] {
    return cardSheet("guardCard", 14) + QString("QLabel { font-size:13px; font-weight:600; padding:8px 10px; }");
  });
  auto* col = new QVBoxLayout(this);
  col->setContentsMargins(4, 2, 4, 4);
  col->setSpacing(0);
  myHead = new QLabel(this);
  col->addWidget(myHead);
  myList = plainList(this, 2);
  myList->header()->setStretchLastSection(false);
  myList->header()->setSectionResizeMode(0, QHeaderView::Stretch);
  myList->header()->setSectionResizeMode(1, QHeaderView::ResizeToContents);
  myList->setMouseTracking(true);
  myList->viewport()->installEventFilter(this);
  connect(myList, &QTreeWidget::itemEntered, this, [this](QTreeWidgetItem* it) { emit pointedAt(myList->indexOfTopLevelItem(it)); });
  col->addWidget(myList);
  // (After the click has been dealt with: what it asks for fills the list again.)
  connect(myList, &QTreeWidget::itemClicked, this, [this](QTreeWidgetItem* it, int column) {
    const int row = myList->indexOfTopLevelItem(it);
    if (row < 0) return;
    build::whenIdle(this, [this, row, column] { if (column == 1) emit removed(row); else emit picked(row); });
  }, Qt::QueuedConnection);
  // Drawn with Qt Quick, by a face that lies over it (Qml.hpp): the heading
  // in the colour of how the guards stand, and a row for each.
  new SheetFace(this, 14, [this](QWidget* w, face::Paint& p) {
    if (w == myHead) {
      bool broken = false;
      for (const Row& r : myRows) if (!r.held) broken = true;
      p.text(p.of(myHead).adjusted(10, 0, -10, 0), myHead->text(), broken ? theme::kError : myTone(), 13, 600);
      return true;
    }
    if (w == myList) { p.rows(myList); return true; }
    return false;
  });
  hide();
}

QString GuardCard::heading() const { return myHead->text(); }

bool GuardCard::eventFilter(QObject* o, QEvent* e) {
  if (o == myList->viewport() && e->type() == QEvent::Leave) emit pointedAt(-1);
  return QFrame::eventFilter(o, e);
}

void GuardCard::setRows(const std::vector<Row>& rows) {
  // (Asked at every move of the mouse: a list made again under the cursor
  // would lose the row being pressed.)
  if (rows == myRows && myDrawnIn == myTone()) return;
  myDrawnIn = myTone();
  myRows = rows;
  int broken = 0;
  for (const Row& r : rows) if (!r.held) ++broken;
  myHead->setText(myTitle + (broken ? QString::fromUtf8("  ·  %1 broken").arg(broken)
                                    : QString::fromUtf8("  ·  %1").arg(rows.size())));
  myHead->setStyleSheet(QString("color:%1;").arg(broken ? theme::kError : myTone()));
  myList->clear();
  for (const Row& r : rows) {
    auto* it = new QTreeWidgetItem(myList);
    it->setText(0, r.text);
    it->setText(1, QString::fromUtf8("×"));
    it->setForeground(0, QColor(r.held ? myTone() : theme::kError));
    it->setForeground(1, QColor(theme::kTextDim));
    it->setTextAlignment(1, Qt::AlignRight | Qt::AlignVCenter);
    it->setToolTip(1, "Remove");
    it->setFlags(Qt::ItemIsEnabled);
  }
  myList->setCurrentItem(nullptr);
  myList->setFixedHeight(std::min(6, myList->topLevelItemCount()) * 30 + 2);
}

int GuardCard::wantedHeight() const { return 2 + myHead->sizeHint().height() + myList->height() + 4; }

// ------------------------------------------------------------------- FreeCard

FreeCard::FreeCard(QWidget* parent) : QFrame(parent) {
  setObjectName("freeCard");
  setAttribute(Qt::WA_NoMousePropagation, true);
  setFixedWidth(168);
  theme::sheet(this, [] {
    return cardSheet("freeCard", 14) + QString(
        "QToolButton { background:transparent; color:%1; border:none; font-size:13px; font-weight:600;"
        " text-align:left; padding:8px 10px; }")
        .arg(theme::kAccentHi);
  });
  auto* col = new QVBoxLayout(this);
  col->setContentsMargins(4, 2, 4, 4);
  col->setSpacing(0);
  myHead = new QToolButton(this);
  myHead->setCursor(Qt::PointingHandCursor);
  myHead->setFocusPolicy(Qt::NoFocus);
  myHead->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
  col->addWidget(myHead);
  myList = plainList(this, 1);
  myList->setMouseTracking(true);
  myList->viewport()->installEventFilter(this);
  col->addWidget(myList);
  connect(myHead, &QToolButton::clicked, this, [this] { setFolded(!myFolded); });
  connect(myList, &QTreeWidget::itemEntered, this, [this](QTreeWidgetItem* it) {
    emit pointedAt(it ? it->data(0, Qt::UserRole).toULongLong() : 0);
  });
  connect(myList, &QTreeWidget::itemClicked, this, [this](QTreeWidgetItem* it) {
    if (it && it->data(0, Qt::UserRole).toULongLong()) emit picked(it->data(0, Qt::UserRole).toULongLong());
  });
  // Drawn with Qt Quick, by a face that lies over it (Qml.hpp): the count
  // that folds it, and a row for each thing that can still move.
  new SheetFace(this, 14, [this](QWidget* w, face::Paint& p) {
    if (w == myHead) {
      p.text(p.of(myHead).adjusted(10, 0, -10, 0), myHead->text(), theme::kAccentHi, 13, 600);
      return true;
    }
    if (w == myList) { p.rows(myList); return true; }
    return false;
  });
  hide();
}

void FreeCard::setRows(int dof, const std::vector<std::pair<std::uint64_t, QString>>& rows) {
  std::vector<std::uint64_t> ids;
  for (const auto& r : rows) ids.push_back(r.first);
  const bool same = ids == myIds && dof == myDof;
  myDof = dof;
  if (!same) {
    myIds = ids;
    myList->clear();
    const std::size_t most = 6;
    for (std::size_t i = 0; i < rows.size() && i < most; ++i) {
      auto* it = new QTreeWidgetItem(myList);
      it->setText(0, rows[i].second);
      it->setData(0, Qt::UserRole, qulonglong(rows[i].first));
    }
    if (rows.size() > most) {
      auto* it = new QTreeWidgetItem(myList);
      it->setText(0, QString("+%1").arg(rows.size() - most));
      it->setForeground(0, QColor(theme::kTextDim));
    }
    myList->setFixedHeight(myList->topLevelItemCount() * 30 + 2);
  }
  setFolded(myFolded);
}

void FreeCard::setFolded(bool on) {
  const bool was = myFolded;
  myFolded = on;
  myList->setVisible(!on);
  myHead->setText(QString("%1 free  %2").arg(myDof).arg(QString::fromUtf8(on ? "▸" : "▾")));
  if (was != on) emit resized();
}

int FreeCard::wantedHeight() const {
  return 2 + myHead->sizeHint().height() + (myFolded ? 0 : myList->height() + 4);
}

bool FreeCard::eventFilter(QObject* o, QEvent* e) {
  if (o == myList->viewport() && e->type() == QEvent::Leave) emit pointedAt(0);
  return QFrame::eventFilter(o, e);
}
