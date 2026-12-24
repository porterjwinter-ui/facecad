#include "TextDialog.hpp"
#include "SketchShape.hpp"
#include "Units.hpp"

#include <QCheckBox>
#include <QComboBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFontComboBox>
#include <QSet>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QPlainTextEdit>

#include <algorithm>

std::function<bool(TextSpec&)> gTextDialogOverride;

bool askText(QWidget* parent, TextSpec& spec, const std::function<void(const TextSpec&)>& preview) {
  if (gTextDialogOverride) return gTextDialogOverride(spec) && !spec.text.trimmed().isEmpty();
  QDialog dlg(parent);
  dlg.setWindowTitle("Text");
  auto* form = new QFormLayout(&dlg);
  auto* text = new QPlainTextEdit(spec.text);
  text->setFixedHeight(54);
  text->setTabChangesFocus(true);
  auto* font = new QFontComboBox;
  font->setFontFilters(QFontComboBox::ScalableFonts);
  // A list to choose from, not a line to type in: letters typed with the
  // cursor here became part of the font's name. And only the fonts a text can
  // be drawn in -- the others came out in a stand-in.
  font->setEditable(false);
  {
    QSet<QString> known;
    for (const std::string& n : fc::textFonts()) known.insert(QString::fromStdString(n).toLower());
    if (!known.isEmpty())
      for (int i = font->count() - 1; i >= 0; --i)
        if (!known.contains(font->itemText(i).toLower())) font->removeItem(i);
  }
  font->setCurrentFont(QFont(spec.font));
  auto* height = new QDoubleSpinBox;
  height->setRange(0.0001, 1e5); height->setDecimals(units::places()); height->setSuffix(units::suffix());
  height->setValue(units::show(spec.height));
  auto* angle = new QDoubleSpinBox;
  angle->setRange(-360, 360); angle->setDecimals(1); angle->setSuffix(QString::fromUtf8(" \u00B0"));
  angle->setValue(spec.angleDeg);
  auto* bold = new QCheckBox("Bold");
  bold->setChecked(spec.bold);
  auto* italic = new QCheckBox("Italic");
  italic->setChecked(spec.italic);
  auto* align = new QComboBox;
  align->addItems({"Left", "Center", "Right"});
  align->setCurrentIndex(spec.align);
  // In a box: where up the box, beside where across it. The box turns the
  // text, so there is no angle to give; and it follows no path.
  auto* valign = new QComboBox;
  valign->addItems({"Bottom", "Middle", "Top"});
  valign->setCurrentIndex(std::clamp(spec.valign, 0, 2));
  auto* flip = new QCheckBox("Flip");
  flip->setChecked(spec.flip);
  auto* style = new QHBoxLayout;
  style->addWidget(bold); style->addWidget(italic); style->addStretch();
  form->addRow("Text", text);
  form->addRow("Font", font);
  form->addRow("Height", height);
  form->addRow("Style", style);
  if (spec.boxed) {
    auto* where = new QHBoxLayout;
    where->addWidget(align, 1); where->addWidget(valign, 1);
    form->addRow("Align", where);
    align->setToolTip("The box is guide lines in the sketch: the text goes with it");
    angle->hide(); flip->hide();
    angle->setParent(&dlg); flip->setParent(&dlg);
  } else {
    form->addRow("Angle", angle);
    form->addRow("Align", align);
    form->addRow("", flip);
    valign->hide();
    valign->setParent(&dlg);
  }
  auto* box = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
  form->addRow(box);
  QObject::connect(box, &QDialogButtonBox::accepted, &dlg, &QDialog::accept);
  QObject::connect(box, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);

  auto current = [&] {
    TextSpec t;
    t.text = text->toPlainText().split('\n').value(0);   // one line per text
    t.font = font->currentFont().family();
    t.height = units::take(height->value());
    t.angleDeg = angle->value();
    t.bold = bold->isChecked();
    t.italic = italic->isChecked();
    t.align = align->currentIndex();
    t.flip = flip->isChecked();
    t.boxed = spec.boxed;
    t.valign = valign->currentIndex();
    return t;
  };
  auto live = [&] { if (preview) { const TextSpec t = current(); if (!t.text.trimmed().isEmpty()) preview(t); } };
  QObject::connect(text, &QPlainTextEdit::textChanged, &dlg, live);
  QObject::connect(font, &QFontComboBox::currentFontChanged, &dlg, live);
  QObject::connect(height, &QDoubleSpinBox::valueChanged, &dlg, live);
  QObject::connect(angle, &QDoubleSpinBox::valueChanged, &dlg, live);
  QObject::connect(bold, &QCheckBox::toggled, &dlg, live);
  QObject::connect(italic, &QCheckBox::toggled, &dlg, live);
  QObject::connect(align, &QComboBox::currentIndexChanged, &dlg, live);
  QObject::connect(valign, &QComboBox::currentIndexChanged, &dlg, live);
  QObject::connect(flip, &QCheckBox::toggled, &dlg, live);
  text->selectAll();
  text->setFocus();
  if (dlg.exec() != QDialog::Accepted) return false;
  spec = current();
  return !spec.text.trimmed().isEmpty();
}
