#include "ValueEditor.hpp"
#include "ValueField.hpp"
#include "Document.hpp"

#include <QTimer>
#include <QWidget>

namespace {
// Long enough that a fast typist does not re-solve on every character,
// short enough that the geometry reads as following the keyboard rather
// than lagging it.
constexpr int kDebounceMs = 90;
}  // namespace

ValueEditor::ValueEditor(QWidget* canvas, QObject* parent)
  : QObject(parent), myCanvas(canvas) {
  myDebounce = new QTimer(this);
  myDebounce->setSingleShot(true);
  myDebounce->setInterval(kDebounceMs);
  connect(myDebounce, &QTimer::timeout, this, &ValueEditor::flushPreview);
}

ValueEditor::~ValueEditor() { close(); }

ValueField* ValueEditor::field(int i) const {
  return (i >= 0 && i < int(myFields.size())) ? myFields[std::size_t(i)] : nullptr;
}

void ValueEditor::open(const std::vector<FieldSpec>& specs, bool focus) {
  close();
  mySpecs = specs;
  myTouched.assign(specs.size(), false);
  for (int i = 0; i < int(specs.size()); ++i) {
    auto* f = new ValueField(myCanvas);
    f->setLabel(specs[std::size_t(i)].label);
    const FieldSpec& sp = specs[std::size_t(i)];
    f->setTextSelected(sp.text.isEmpty() ? QString::number(sp.initial, 'f', 3) : sp.text);
    if (!sp.text.isEmpty()) f->setExpressionMode(true);
    connect(f, &ValueField::edited,        this, [this, i](const QString& t){ onEdited(i, t); });
    connect(f, &ValueField::tabPressed,    this, &ValueEditor::pressTab);
    connect(f, &ValueField::backTabPressed,this, &ValueEditor::pressBackTab);
    connect(f, &ValueField::enterPressed,  this, &ValueEditor::pressEnter);
    connect(f, &ValueField::escapePressed, this, &ValueEditor::pressEscape);
    connect(f, &ValueField::unlockClicked, this, [this, i]{ focusOn(i); });
    connect(f, &ValueField::gotFocus,      this, [this, i]{ myFocus = i; });
    f->adjustSize();
    f->show();
    f->raise();
    myFields.push_back(f);
  }
  reposition();
  if (focus && !myFields.empty()) focusOn(0);
}

bool ValueEditor::beginTyping(const QString& text) {
  if (myFields.empty()) return false;
  // The first key replaces what was offered; the ones after it carry on.
  const bool carryOn = myFocus >= 0;
  const int i = carryOn ? myFocus : nextUnlocked(-1, +1);
  if (i < 0) return false;
  ValueField* f = myFields[std::size_t(i)];
  if (carryOn) {
    f->typeText(f->text() + text);
  } else {
    focusOn(i);
    f->typeText(text);
  }
  f->line()->deselect();
  f->line()->end(false);
  return true;
}

QString ValueEditor::fieldText(int i) const {
  ValueField* f = field(i);
  return f ? f->text() : QString();
}

void ValueEditor::close() {
  myDebounce->stop();
  myPending = -1;
  for (ValueField* f : myFields) { f->hide(); f->deleteLater(); }
  myFields.clear();
  mySpecs.clear();
  myTouched.clear();
  myFocus = -1;
}

void ValueEditor::reposition() {
  if (!myProject) return;
  for (int i = 0; i < int(myFields.size()); ++i) {
    int x = 0, y = 0;
    if (!myProject(mySpecs[std::size_t(i)].anchor, x, y)) continue;
    // Stack downward from the anchor so two fields on the same dimension do
    // not sit on top of each other.
    ValueField* f = myFields[std::size_t(i)];
    // Centred where the dimension's text would be, so the field reads as the
    // dimension being typed into, not as a box floating near it.
    const QSize sz = f->sizeHint();
    f->move(x - sz.width() / 2, y - sz.height() / 2);
    f->raise();
  }
}

void ValueEditor::onEdited(int i, const QString&) {
  myPending = i;
  myFocus = i;
  if (i >= 0 && i < int(myTouched.size())) myTouched[std::size_t(i)] = true;
  myDebounce->start();
}

void ValueEditor::flushPreview() {
  // (What is typed is tried on the sketch, which is the worker's while the
  // design is being rebuilt in the background: when that is over.)
  if (fc::Document::building()) { myDebounce->start(); return; }
  myDebounce->stop();
  const int i = myPending;
  myPending = -1;
  if (i < 0 || i >= int(myFields.size())) return;
  double v = 0;
  if (!valueOf(i, v)) {
    myFields[std::size_t(i)]->setInvalid(true);
    emit parseError(i);
    return;
  }
  emit preview(i, v);
}

bool ValueEditor::valueOf(int i, double& v) const {
  ValueField* f = field(i);
  if (!f) return false;
  if (myEval) return myEval(i, f->text(), v);
  bool ok = false;
  v = f->text().toDouble(&ok);
  return ok;
}

QString ValueEditor::expressionOf(int i) const {
  ValueField* f = field(i);
  return f ? f->text() : QString();
}

bool ValueEditor::isExpression(int i) const {
  ValueField* f = field(i);
  return f && f->expressionMode();
}

void ValueEditor::setFieldInvalid(int i, bool on) {
  if (ValueField* f = field(i)) f->setInvalid(on);
}

bool ValueEditor::commitField(int i) {
  ValueField* f = field(i);
  if (!f) return false;
  double v = 0;
  if (!valueOf(i, v)) { f->setInvalid(true); return false; }
  // Commit means: preview it for real, then freeze it. The preview runs
  // synchronously here so a Tab pressed inside the debounce window still
  // commits what the user typed rather than what the timer last saw.
  myDebounce->stop();
  myPending = -1;
  if (i < int(myTouched.size())) myTouched[std::size_t(i)] = true;
  emit preview(i, v);
  emit fieldAccepted(i, f->text());
  f->setLocked(true);
  emit fieldLocked(i, v);
  return true;
}

int ValueEditor::nextUnlocked(int from, int dir) const {
  const int n = int(myFields.size());
  if (n == 0) return -1;
  for (int k = 1; k <= n; ++k) {
    const int i = ((from + dir * k) % n + n) % n;
    if (!myFields[std::size_t(i)]->locked()) return i;
  }
  return -1;
}

void ValueEditor::focusOn(int i) {
  if (i < 0 || i >= int(myFields.size())) return;
  myFocus = i;
  myFields[std::size_t(i)]->focusField();
}

void ValueEditor::pressTab() {
  if (myFocus < 0) return;
  if (!commitField(myFocus)) return;     // stays put, border red, text intact
  const int next = nextUnlocked(myFocus, +1);
  if (next < 0) { emit committed(); return; }
  focusOn(next);
}

void ValueEditor::pressBackTab() {
  if (myFocus < 0) return;
  const int prev = nextUnlocked(myFocus, -1);
  if (prev >= 0) focusOn(prev);
}

void ValueEditor::pressEnter() {
  // A key pressed while no editor is up is not an event: emitting committed
  // or cancelled anyway would put a status message on screen for something
  // the user never did.
  if (!isOpen()) return;
  if (myFocus >= 0 && !myFields[std::size_t(myFocus)]->locked())
    if (!commitField(myFocus)) return;
  emit committed();
}

void ValueEditor::pressEscape() {
  if (!isOpen()) return;
  emit cancelled();
}

void ValueEditor::insertReference(const QString& name) {
  if (myFocus < 0) return;
  ValueField* f = myFields[std::size_t(myFocus)];
  if (f->locked()) return;
  f->insertToken(name);
}
