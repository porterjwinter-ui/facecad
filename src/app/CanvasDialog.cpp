#include "CanvasDialog.hpp"
#include "Units.hpp"

#include <QBuffer>
#include <QComboBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFileDialog>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QImage>
#include <QLabel>
#include <QPushButton>
#include <QSlider>

bool askCanvas(QWidget* parent, CanvasSpec& spec, bool requireImage) {
  QDialog dlg(parent);
  dlg.setWindowTitle("Canvas");
  auto* form = new QFormLayout(&dlg);
  auto* pick = new QPushButton(spec.png.isEmpty() ? "Choose a picture..." : "Replace the picture...");
  auto* info = new QLabel;
  auto showInfo = [&] {
    QImage img;
    img.loadFromData(spec.png);
    info->setText(img.isNull() ? QString("No picture") : QString("%1 x %2 px").arg(img.width()).arg(img.height()));
  };
  showInfo();
  auto* row = new QHBoxLayout;
  row->addWidget(pick);
  row->addWidget(info, 1);
  form->addRow("Picture", row);
  auto* plane = new QComboBox;
  plane->addItems({"XY", "XZ", "YZ"});
  plane->setCurrentIndex(spec.plane);
  form->addRow("Plane", plane);
  auto spin = [&](double v, double lo, double hi, const QString& suffix, int dec) {
    auto* s = new QDoubleSpinBox;
    s->setRange(lo, hi); s->setDecimals(dec); s->setSuffix(suffix); s->setValue(v);
    return s;
  };
  auto* x = spin(units::show(spec.x), -1e6, 1e6, units::suffix(), units::places());
  auto* y = spin(units::show(spec.y), -1e6, 1e6, units::suffix(), units::places());
  auto* w = spin(units::show(spec.width), 0.001, 1e6, units::suffix(), units::places());
  auto* a = spin(spec.angleDeg, -360, 360, QString::fromUtf8(" °"), 2);
  form->addRow("Left", x);
  form->addRow("Bottom", y);
  form->addRow("Width", w);
  form->addRow("Rotation", a);
  auto* op = new QSlider(Qt::Horizontal);
  op->setRange(5, 100);
  op->setValue(int(spec.opacity * 100));
  form->addRow("Opacity", op);
  QObject::connect(pick, &QPushButton::clicked, &dlg, [&] {
    const QString f = QFileDialog::getOpenFileName(&dlg, "Picture", QString(),
                                                   "Images (*.png *.jpg *.jpeg *.bmp *.gif *.webp)", nullptr,
                                                   QFileDialog::DontUseNativeDialog);
    if (f.isEmpty()) return;
    QImage img(f);
    if (img.isNull()) { info->setText("That is not a picture this can read."); return; }
    // Kept as PNG inside the design, no larger than it needs to be to trace.
    if (img.width() > 4096 || img.height() > 4096) img = img.scaled(4096, 4096, Qt::KeepAspectRatio, Qt::SmoothTransformation);
    QBuffer buf(&spec.png);
    buf.open(QIODevice::WriteOnly);
    img.save(&buf, "PNG");
    spec.aspect = double(img.height()) / img.width();
    showInfo();
  });
  auto* box = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
  form->addRow(box);
  QObject::connect(box, &QDialogButtonBox::accepted, &dlg, [&] {
    if (requireImage && spec.png.isEmpty()) { info->setText("Choose a picture first."); return; }
    dlg.accept();
  });
  QObject::connect(box, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
  if (dlg.exec() != QDialog::Accepted) return false;
  spec.plane = plane->currentIndex();
  spec.x = units::take(x->value());
  spec.y = units::take(y->value());
  spec.width = units::take(w->value());
  spec.angleDeg = a->value();
  spec.opacity = op->value() / 100.0;
  return true;
}
