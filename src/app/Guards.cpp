// Guards: rules pinned to the model.
//
// A guard is the distance between two PICKED things and the limit it has to
// keep, typed: ">= 2" (a wall no thinner than 2), "<= 30" (a part no longer
// than 30). It is made from what is already on the screen -- one thing
// selected, Alt held over another, and a click on the figure shown; or Guard
// with two things selected -- and a tiny field takes the limit.
//
// Guards are part of the design (Document prop "guards": for each, the two
// element keys, the comparison and the limit in mm), so they are saved with
// it and undone with it. Each is shown on the model as a small pill at the
// middle of its measure line -- what it measures now and its limit, green
// while it holds and the error colour when it is broken -- and all of them in
// a small card under the contents tree. They are looked at again after every
// rebuild and during every preview (a command's, a size being dragged), so a
// limit is seen to break BEFORE the change that breaks it is accepted.
//
// A guard changes nothing and refuses nothing: it says. One whose things are
// no longer in the model says "lost" -- it is not quietly dropped, and not
// moved to something else.
#include "MainWindow.hpp"
#include "Build.hpp"

#include "CommandPanel.hpp"
#include "Qml.hpp"
#include "Refs.hpp"
#include "SketchSession.hpp"
#include "Theme.hpp"
#include "Units.hpp"
#include "Viewport.hpp"

#include <BRepExtrema_DistShapeShape.hxx>
#include <Standard_Failure.hxx>

#include <QAction>
#include <QEvent>
#include <QFrame>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QPushButton>
#include <QRegularExpression>

#include <cmath>
#include <cstdio>

namespace {

// ">= 2", "<= 30": the comparison and the limit, in mm.
bool readLimit(const QString& typed, bool& atLeast, double& mm) {
  static const QRegularExpression limit(
      QStringLiteral("^\\s*(>=|<=|≥|≤)\\s*(\\d+\\.?\\d*|\\.\\d+)\\s*(mm|cm|m|in|ft)?\\s*$"),
      QRegularExpression::CaseInsensitiveOption);
  const auto m = limit.match(typed);
  if (!m.hasMatch()) return false;
  atLeast = m.captured(1) == ">=" || m.captured(1) == QString::fromUtf8("≥");
  const double v = m.captured(2).toDouble();
  const QString unit = m.captured(3).toLower();
  mm = unit.isEmpty() ? units::take(v) : v * fc::Document::unitScale(unit.toStdString());
  return std::isfinite(mm);
}

std::string written(const std::vector<MainWindow::Guard>& guards) {
  std::string out;
  for (const auto& g : guards) {
    char limit[64];
    std::snprintf(limit, sizeof limit, "%.17g", g.limit);
    out += (out.empty() ? "" : ",") + fc::encodeKeys({g.a, g.b}) + "|" + (g.atLeast ? ">=" : "<=") + "|" + limit;
  }
  return out;
}

std::vector<MainWindow::Guard> readGuards(const fc::Document& doc) {
  std::vector<MainWindow::Guard> out;
  const QStringList records = QString::fromStdString(doc.prop("guards")).split(',', Qt::SkipEmptyParts);
  for (const QString& r : records) {
    const QStringList parts = r.split('|');
    if (parts.size() != 3) continue;
    const auto keys = fc::decodeKeys(parts[0].toStdString());
    if (keys.size() != 2) continue;
    MainWindow::Guard g;
    g.a = keys[0];
    g.b = keys[1];
    g.atLeast = parts[1] != "<=";
    g.limit = parts[2].toDouble();
    out.push_back(g);
  }
  return out;
}

// A length as a pill says it: in the design's unit, to two places, no more
// of them than it needs.
QString figure(double mm) {
  QString t = QString::number(units::show(mm), 'f', 2);
  while (t.contains('.') && (t.endsWith('0') || t.endsWith('.'))) {
    const bool dot = t.endsWith('.');
    t.chop(1);
    if (dot) break;
  }
  return t;
}

}  // namespace

void MainWindow::buildGuards() {
  myGuardCard = new GuardCard(myViewport);
  connect(myGuardCard, &GuardCard::picked, this, [this](int row) { selectGuard(std::size_t(row)); });
  connect(myGuardCard, &GuardCard::removed, this, [this](int row) { removeGuard(std::size_t(row)); });

  // The tiny field: the distance as it is, and the limit typed after it.
  myGuardField = new QFrame(myViewport);
  myGuardField->setObjectName("guardField");
  myGuardField->setAttribute(Qt::WA_NoMousePropagation, true);
  theme::sheet(myGuardField, [] {
    return QString("#guardField { background:%1; border:2px solid %2; border-radius:10px; }"
                   "QLabel { color:%3; font-size:12px; }"
                   "QLineEdit { background:transparent; border:none; color:%4; font-family:'IBM Plex Mono','DejaVu Sans Mono',monospace;"
                   " font-size:13px; padding:0; selection-background-color:%5; selection-color:%4; }")
        .arg(theme::kSurface, theme::kAccent, theme::kTextDim, theme::kText, theme::kActiveHi);
  });
  auto* row = new QHBoxLayout(myGuardField);
  row->setContentsMargins(9, 5, 9, 5);
  row->setSpacing(7);
  myGuardNow = new QLabel(myGuardField);
  myGuardLine = new QLineEdit(myGuardField);
  myGuardLine->setPlaceholderText(">= 2");
  myGuardLine->setFixedWidth(78);
  myGuardLine->setToolTip(">= 2   <= 30");
  myGuardLine->setProperty("buildTyping", true);     // typed into while a rebuild runs, too (Build.hpp)
  row->addWidget(myGuardNow);
  row->addWidget(myGuardLine);
  myGuardLine->installEventFilter(this);
  connect(myGuardLine, &QLineEdit::returnPressed, this, [this] { typeGuard(myGuardLine->text()); });
  connect(myGuardLine, &QLineEdit::textEdited, this, [this] {
    if (myGuardField->property("bad").toBool()) { myGuardField->setProperty("bad", false); myGuardField->update(); }
  });
  // Drawn with Qt Quick, by a face that lies over it (Qml.hpp): outlined in
  // the accent, or the error colour when what was typed is not a limit.
  new SheetFace(myGuardField, 10, [this](QWidget* w, face::Paint& p) {
    if (w != myGuardField) return false;
    p.sheet["line"] = QString(myGuardField->property("bad").toBool() ? theme::kError : theme::kAccent);
    p.sheet["lineWidth"] = 2;
    return false;
  });
  myGuardField->hide();

  makeAction("Guard", "", [this] {
    const auto& keys = myViewport->selectionKeys();
    if (keys.size() != 2 || !beginGuard(keys[0], keys[1])) status("Guard: pick two");
  }, "Pin a distance");
  // The colours of the rows are the mode's.
  theme::follow(myGuardCard, [this] { updateGuards(); });
}

int MainWindow::guardsBroken() const {
  int n = 0;
  for (const Guard& g : myGuards) if (!g.held) ++n;
  return n;
}

QString MainWindow::guardText(std::size_t i) const {
  if (i >= myGuards.size()) return QString();
  const Guard& g = myGuards[i];
  const QString limit = QString::fromUtf8(g.atLeast ? "≥ " : "≤ ") + figure(g.limit);
  return (g.lost ? QString("lost") : figure(g.value)) + " " + limit;
}

// The distance between the two things as `body` has them. False (and the
// guard lost) when either is no longer there.
bool MainWindow::measureGuard(Guard& g, const fc::Body& body) const {
  g.lost = true;
  g.held = false;
  if (body.isNull()) return false;
  try {
    const fc::Resolved a = body.resolve(g.a), b = body.resolve(g.b);
    if (a.conf == fc::Confidence::Lost || b.conf == fc::Confidence::Lost || a.shapes.empty() || b.shapes.empty()) return false;
    // (Between parts where they stand: a part the fits have moved is
    // measured where it is shown, not where it was modelled.)
    BRepExtrema_DistShapeShape dist(placedCell(body, a.one()), placedCell(body, b.one()));
    dist.Perform();
    if (!dist.IsDone() || dist.NbSolution() < 1) return false;
    g.value = dist.Value();
    g.pa = dist.PointOnShape1(1);
    g.pb = dist.PointOnShape2(1);
  } catch (const Standard_Failure&) { return false; }
  g.lost = false;
  g.held = g.atLeast ? g.value >= g.limit - 1e-7 : g.value <= g.limit + 1e-7;
  return true;
}

void MainWindow::updateGuards() {
  if (!myGuardCard) return;
  // (Measured on the model: once the rebuild in the background is over.)
  if (held("updateGuards", [this] { updateGuards(); })) return;
  myGuards = readGuards(myDoc);
  // Against the model as the document has it NOW: while a command previews,
  // or a size is being dragged, that is the model as it would become.
  for (Guard& g : myGuards) measureGuard(g, myDoc.body());
  const bool show = !mySketch->active() && !myGuards.empty();

  while (myGuardChips.size() < myGuards.size()) {
    auto* b = new QPushButton(myViewport);
    b->setCursor(Qt::PointingHandCursor);
    b->setFocusPolicy(Qt::NoFocus);
    b->setStyleSheet("QPushButton { border:none; padding:3px 9px; font-size:12px; font-weight:600; }");
    // Drawn with Qt Quick, by a face that lies over it (Qml.hpp): outlined in
    // the colour of how it stands, and filled with it under the mouse.
    new SheetFace(b, 10, [b](QWidget*, face::Paint& p) {
      const QString ink = b->property("held").toBool() ? theme::kCreate : theme::kError;
      const bool hot = b->underMouse();
      p.sheet["fill"] = QString(hot ? ink : QString(theme::kSurface));
      p.sheet["line"] = ink;
      p.text(p.of(b), b->text(), hot ? QString("#ffffff") : ink, 12, 600, Qt::AlignCenter);
      return true;
    });
    liftCard(b);
    const std::size_t i = myGuardChips.size();
    connect(b, &QPushButton::clicked, this, [this, i] { build::whenIdle(this, [this, i] { selectGuard(i); }); },
            Qt::QueuedConnection);
    myGuardChips.push_back(b);
  }
  std::vector<Viewport::GuardLine> lines;
  std::vector<GuardCard::Row> rows;
  for (std::size_t i = 0; i < myGuardChips.size(); ++i) {
    QPushButton* chip = myGuardChips[i];
    const bool on = show && i < myGuards.size() && !myGuards[i].lost;
    if (i < myGuards.size()) rows.push_back({guardText(i), myGuards[i].held});
    if (on) {
      const Guard& g = myGuards[i];
      if (chip->text() != guardText(i) || chip->property("held").toBool() != g.held) {
        chip->setProperty("held", g.held);
        chip->setText(guardText(i));
        chip->adjustSize();
      }
      lines.push_back({g.pa, g.pb, g.held});
    }
    chip->setVisible(on);
  }
  myViewport->setGuardLines(std::move(lines));
  const bool was = myGuardCard->isVisibleTo(myViewport);
  const int height = myGuardCard->wantedHeight();
  myGuardCard->setRows(rows);
  myGuardCard->setVisible(show);
  if (was != show || height != myGuardCard->wantedHeight()) placeFloating();
  else placeGuards();
}

void MainWindow::placeGuards() {
  if (!myGuardCard) return;
  const QSize v = myViewport->size();
  for (std::size_t i = 0; i < myGuardChips.size() && i < myGuards.size(); ++i) {
    QPushButton* chip = myGuardChips[i];
    if (chip->isHidden()) continue;
    const Guard& g = myGuards[i];
    const QPointF mid = (myViewport->toScreen(g.pa) + myViewport->toScreen(g.pb)) / 2;
    chip->move(std::clamp(int(mid.x()) - chip->width() / 2, 4, std::max(4, v.width() - chip->width() - 4)),
               std::clamp(int(mid.y()) - chip->height() / 2, 4, std::max(4, v.height() - chip->height() - 4)));
    chip->raise();
  }
  if (myGuardField && !myGuardField->isHidden()) myGuardField->raise();
}

bool MainWindow::addGuard(const fc::ElementKey& a, const fc::ElementKey& b, const QString& limit) {
  if (mySketch->active() || myPanel->running() || myDoc.previewing()) return false;
  Guard g;
  g.a = a;
  g.b = b;
  if (a == b || !refs::isCell(a) || !refs::isCell(b) || !readLimit(limit, g.atLeast, g.limit)) return false;
  // Between two things that are there to be measured: nothing is pinned to a guess.
  if (!measureGuard(g, myDoc.body())) return false;
  std::vector<Guard> all = readGuards(myDoc);
  all.push_back(g);
  myDoc.transactNotes("Guard", [&] { myDoc.setProp("guards", written(all)); });
  refreshAll();
  status(QString("Guard %1").arg(guardText(myGuards.size() - 1)));
  return true;
}

void MainWindow::removeGuard(std::size_t i) {
  std::vector<Guard> all = readGuards(myDoc);
  if (i >= all.size() || myDoc.previewing()) return;
  all.erase(all.begin() + std::ptrdiff_t(i));
  myDoc.transactNotes("Remove Guard", [&] { myDoc.setProp("guards", written(all)); });
  refreshAll();
  status("Guard removed");
}

void MainWindow::selectGuard(std::size_t i) {
  if (i >= myGuards.size() || mySketch->active() || myPanel->running()) return;
  // (Whichever of its two things is still there.)
  std::vector<fc::ElementKey> keys;
  for (const fc::ElementKey& k : {myGuards[i].a, myGuards[i].b})
    if (!myDoc.body().isNull() && myDoc.body().resolve(k).conf != fc::Confidence::Lost) keys.push_back(k);
  myViewport->setSelection(keys);
  myViewport->setFocus();
}

bool MainWindow::guardFieldOpen() const { return myGuardField && !myGuardField->isHidden(); }

bool MainWindow::beginGuard(const fc::ElementKey& a, const fc::ElementKey& b) {
  if (!myGuardField || mySketch->active() || myPanel->running() || myDoc.previewing()) return false;
  Guard g;
  g.a = a;
  g.b = b;
  if (a == b || !refs::isCell(a) || !refs::isCell(b) || !measureGuard(g, myDoc.body())) return false;
  myGuardA = a;
  myGuardB = b;
  myGuardNow->setText(figure(g.value));
  myGuardLine->setText(">= ");
  myGuardField->setProperty("bad", false);
  myGuardField->adjustSize();
  const QPointF mid = (myViewport->toScreen(g.pa) + myViewport->toScreen(g.pb)) / 2;
  const QSize v = myViewport->size();
  myGuardField->move(std::clamp(int(mid.x()) - myGuardField->width() / 2, 8, std::max(8, v.width() - myGuardField->width() - 8)),
                     std::clamp(int(mid.y()) - myGuardField->height() / 2, 8, std::max(8, v.height() - myGuardField->height() - 8)));
  myGuardField->show();
  myGuardField->raise();
  myGuardLine->setFocus();
  myGuardLine->setCursorPosition(myGuardLine->text().size());
  return true;
}

void MainWindow::typeGuard(const QString& text) {
  if (!guardFieldOpen()) return;
  if (addGuard(myGuardA, myGuardB, text)) {
    myGuardField->hide();
    myViewport->setFocus();
    return;
  }
  // Not a limit: the field stays, marked, to be put right.
  myGuardLine->setText(text);
  myGuardField->setProperty("bad", true);
  myGuardField->update();
}
