#include "PluginDialog.hpp"

#include <QCheckBox>
#include <QComboBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QLabel>
#include <QLineEdit>
#include <QPushButton>

#include <algorithm>
#include <functional>
#include <vector>

std::function<bool(const plugins::Plugin&, QJsonObject&)> gPluginDialogOverride;

bool askPluginValues(QWidget* parent, const plugins::Plugin& p, QJsonObject& values) {
  if (gPluginDialogOverride) return gPluginDialogOverride(p, values);
  using plugins::Arg;
  QDialog dlg(parent);
  dlg.setWindowTitle(p.name);
  auto* form = new QFormLayout(&dlg);
  if (!p.description.isEmpty()) {
    auto* about = new QLabel(p.description);
    about->setWordWrap(true);
    form->addRow(about);
  }
  // Each field knows how to put its value back and how to show a value; the
  // second is what Defaults uses.
  std::vector<std::function<void(QJsonObject&)>> readers;
  std::vector<std::function<void(const QJsonValue&)>> writers;
  for (const Arg& a : p.args) {
    const QJsonValue v = values.value(a.name);
    QWidget* field = nullptr;
    switch (a.type) {
      case Arg::Type::Choice: {
        auto* box = new QComboBox;
        for (const auto& c : a.choices) box->addItem(c.label, c.value);
        auto show = [box](const QJsonValue& x) { box->setCurrentIndex(std::max(0, box->findData(x.toString()))); };
        show(v);
        readers.push_back([box, a](QJsonObject& o) { o.insert(a.name, box->currentData().toString()); });
        writers.push_back(show);
        field = box;
        break;
      }
      case Arg::Type::Bool: {
        auto* box = new QCheckBox;
        box->setChecked(v.toBool());
        readers.push_back([box, a](QJsonObject& o) { o.insert(a.name, box->isChecked()); });
        writers.push_back([box](const QJsonValue& x) { box->setChecked(x.toBool()); });
        field = box;
        break;
      }
      case Arg::Type::Number:
      case Arg::Type::Length: {
        // Plugins take lengths in millimetres, whatever the design shows.
        auto* box = new QDoubleSpinBox;
        box->setRange(a.min, a.max);
        box->setDecimals(a.decimals);
        box->setSingleStep(a.step);
        if (a.type == Arg::Type::Length) box->setSuffix(" mm");
        box->setValue(v.toDouble());
        readers.push_back([box, a](QJsonObject& o) { o.insert(a.name, box->value()); });
        writers.push_back([box](const QJsonValue& x) { box->setValue(x.toDouble()); });
        field = box;
        break;
      }
      case Arg::Type::Text: {
        auto* line = new QLineEdit(v.toString());
        readers.push_back([line, a](QJsonObject& o) { o.insert(a.name, line->text()); });
        writers.push_back([line](const QJsonValue& x) { line->setText(x.toString()); });
        field = line;
        break;
      }
    }
    if (!a.tip.isEmpty()) field->setToolTip(a.tip);
    form->addRow(a.label, field);
  }
  auto* box = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel |
                                   QDialogButtonBox::RestoreDefaults);
  box->button(QDialogButtonBox::Ok)->setText("Run");
  form->addRow(box);
  QObject::connect(box, &QDialogButtonBox::accepted, &dlg, &QDialog::accept);
  QObject::connect(box, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
  QObject::connect(box->button(QDialogButtonBox::RestoreDefaults), &QPushButton::clicked, &dlg, [&] {
    const QJsonObject d = plugins::startingValues(p, QJsonObject());
    for (std::size_t i = 0; i < p.args.size(); ++i) writers[i](d.value(p.args[i].name));
  });
  if (dlg.exec() != QDialog::Accepted) return false;
  for (const auto& read : readers) read(values);
  return true;
}
