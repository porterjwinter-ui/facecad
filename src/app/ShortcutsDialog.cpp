#include "ShortcutsDialog.hpp"
#include "Preferences.hpp"

#include <QAction>
#include <QDialog>
#include <QDialogButtonBox>
#include <QHeaderView>
#include <QKeySequenceEdit>
#include <QLabel>
#include <QLineEdit>
#include <QPushButton>
#include <QTableWidget>
#include <QVBoxLayout>

namespace {

void setKey(QWidget* window, QAction* a, const QKeySequence& k) {
  a->setShortcut(k);
  a->setShortcutContext(Qt::WindowShortcut);
  // A shortcut only fires for an action the window holds.
  if (!k.isEmpty() && !window->actions().contains(a)) window->addAction(a);
}

}  // namespace

void applySavedShortcuts(QWidget* window, const std::vector<QAction*>& actions) {
  for (QAction* a : actions) {
    if (!a->property("defaultKey").isValid()) a->setProperty("defaultKey", a->shortcut().toString());
    auto it = prefs().shortcuts.find(a->objectName());
    if (it != prefs().shortcuts.end()) setKey(window, a, QKeySequence(it.value()));
  }
}

void editShortcuts(QWidget* window, const std::vector<QAction*>& actions) {
  QDialog dlg(window);
  dlg.setWindowTitle("Shortcuts");
  dlg.resize(520, 600);
  auto* lay = new QVBoxLayout(&dlg);
  auto* filter = new QLineEdit;
  filter->setPlaceholderText("Filter");
  lay->addWidget(filter);
  auto* table = new QTableWidget(int(actions.size()), 2);
  table->setHorizontalHeaderLabels({"Command", "Shortcut"});
  table->horizontalHeader()->setSectionResizeMode(0, QHeaderView::Stretch);
  table->verticalHeader()->hide();
  table->setEditTriggers(QAbstractItemView::NoEditTriggers);
  table->setSelectionBehavior(QAbstractItemView::SelectRows);
  for (int i = 0; i < int(actions.size()); ++i) {
    QAction* a = actions[std::size_t(i)];
    if (!a->property("defaultKey").isValid()) a->setProperty("defaultKey", a->shortcut().toString());
    table->setItem(i, 0, new QTableWidgetItem(a->icon(), a->objectName()));
    table->setItem(i, 1, new QTableWidgetItem(a->shortcut().toString(QKeySequence::NativeText)));
  }
  table->sortItems(0);
  lay->addWidget(table, 1);
  auto* editor = new QKeySequenceEdit;
  editor->setMaximumSequenceLength(1);
  auto* note = new QLabel("Double-click, then press a key");
  lay->addWidget(note);
  lay->addWidget(editor);
  auto* box = new QDialogButtonBox(QDialogButtonBox::Close);
  auto* reset = box->addButton("Reset", QDialogButtonBox::ResetRole);
  lay->addWidget(box);

  auto find = [&](const QString& name) -> QAction* {
    for (QAction* a : actions) if (a->objectName() == name) return a;
    return nullptr;
  };
  QAction* editing = nullptr;
  int editingRow = -1;
  QObject::connect(table, &QTableWidget::cellDoubleClicked, &dlg, [&](int r, int) {
    editing = find(table->item(r, 0)->text());
    editingRow = r;
    editor->clear();
    editor->setFocus();
    note->setText(table->item(r, 0)->text() + ":");
  });
  QObject::connect(editor, &QKeySequenceEdit::editingFinished, &dlg, [&] {
    if (!editing) return;
    const QKeySequence k = editor->keySequence();
    // A key already in use moves: two commands on one key would both be dead.
    for (QAction* other : actions)
      if (other != editing && !k.isEmpty() && other->shortcut() == k) {
        other->setShortcut(QKeySequence());
        prefs().shortcuts[other->objectName()] = QString();
        for (int i = 0; i < table->rowCount(); ++i)
          if (table->item(i, 0)->text() == other->objectName()) table->item(i, 1)->setText(QString());
      }
    setKey(window, editing, k);
    prefs().shortcuts[editing->objectName()] = k.toString();
    table->item(editingRow, 1)->setText(k.toString(QKeySequence::NativeText));
    prefs().save();
    note->setText("Double-click, then press a key");
    editing = nullptr;
  });
  QObject::connect(filter, &QLineEdit::textChanged, &dlg, [&](const QString& t) {
    for (int i = 0; i < table->rowCount(); ++i)
      table->setRowHidden(i, !t.isEmpty() && !table->item(i, 0)->text().contains(t, Qt::CaseInsensitive) &&
                                 !table->item(i, 1)->text().contains(t, Qt::CaseInsensitive));
  });
  QObject::connect(reset, &QPushButton::clicked, &dlg, [&] {
    prefs().shortcuts.clear();
    prefs().save();
    for (QAction* a : actions) setKey(window, a, QKeySequence(a->property("defaultKey").toString()));
    for (int i = 0; i < table->rowCount(); ++i)
      if (QAction* a = find(table->item(i, 0)->text()))
        table->item(i, 1)->setText(a->shortcut().toString(QKeySequence::NativeText));
  });
  QObject::connect(box, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
  dlg.exec();
}
