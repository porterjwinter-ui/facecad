#include "CanvasDialog.hpp"
#include "Theme.hpp"
#include "Units.hpp"

#include <QBuffer>
#include <QCheckBox>
#include <QComboBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFileDialog>
#include <QFormLayout>
#include <QGraphicsPathItem>
#include <QGraphicsPixmapItem>
#include <QGraphicsScene>
#include <QGraphicsView>
#include <QHBoxLayout>
#include <QImage>
#include <QLabel>
#include <QMouseEvent>
#include <QPainterPath>
#include <QPushButton>
#include <QScrollBar>
#include <QSlider>
#include <QTimer>
#include <QVBoxLayout>
#include <QWheelEvent>

#include <algorithm>
#include <cmath>
#include <functional>
#include <optional>

namespace {

// Pixel p in the canvas's own frame (mm from its lower-left corner, before
// it is turned): the picture's rows run top-down, the plane's v up.
QPointF local(const CanvasSpec& s, QSize px, QPointF p) {
  const double k = s.width / std::max(1, px.width());
  return {k * p.x(), k * (px.height() - p.y())};
}

QPointF turned(QPointF v, double deg) {
  const double a = deg * M_PI / 180, c = std::cos(a), sn = std::sin(a);
  return {c * v.x() - sn * v.y(), sn * v.x() + c * v.y()};
}

// The picture, zoomed by the wheel, moved by the middle button; a left click
// places a point (the first, the second, then the first again).
class PickView : public QGraphicsView {
public:
  std::function<void(QPointF)> picked;
  explicit PickView(QGraphicsScene* s) : QGraphicsView(s) {
    setTransformationAnchor(AnchorUnderMouse);
    setRenderHint(QPainter::SmoothPixmapTransform);
    setDragMode(NoDrag);
    setCursor(Qt::CrossCursor);
  }
protected:
  void wheelEvent(QWheelEvent* e) override {
    const double f = std::pow(1.0015, e->angleDelta().y());
    const double now = transform().m11();
    if ((f > 1 && now > 64) || (f < 1 && now < 0.01)) return;
    scale(f, f);
  }
  void mousePressEvent(QMouseEvent* e) override {
    if (e->button() == Qt::MiddleButton) { myPan = e->position(); setCursor(Qt::ClosedHandCursor); return; }
    if (e->button() == Qt::LeftButton && picked) picked(mapToScene(e->position().toPoint()));
  }
  void mouseMoveEvent(QMouseEvent* e) override {
    if (!myPan) return;
    const QPointF d = e->position() - *myPan;
    myPan = e->position();
    horizontalScrollBar()->setValue(horizontalScrollBar()->value() - int(d.x()));
    verticalScrollBar()->setValue(verticalScrollBar()->value() - int(d.y()));
  }
  void mouseReleaseEvent(QMouseEvent* e) override {
    if (e->button() == Qt::MiddleButton) { myPan.reset(); setCursor(Qt::CrossCursor); }
  }
private:
  std::optional<QPointF> myPan;
};

QGraphicsPathItem* marker(QGraphicsScene& scene, const QString& label) {
  QPainterPath p;
  p.moveTo(-9, 0); p.lineTo(-3, 0); p.moveTo(3, 0); p.lineTo(9, 0);
  p.moveTo(0, -9); p.lineTo(0, -3); p.moveTo(0, 3); p.lineTo(0, 9);
  p.addText(8, -6, QFont(), label);
  auto* m = scene.addPath(p, QPen(QColor(theme::kConstruct), 2));
  m->setFlag(QGraphicsItem::ItemIgnoresTransformations);
  m->setZValue(2);
  m->hide();
  return m;
}

// Two points on the picture and the distance between them.
bool askCalibration(QWidget* parent, const QImage& img, const CanvasSpec& spec, CanvasSpec& out) {
  QDialog dlg(parent);
  dlg.setWindowTitle("Calibrate");
  auto* lay = new QVBoxLayout(&dlg);
  QGraphicsScene scene;
  scene.addPixmap(QPixmap::fromImage(img));
  scene.setSceneRect(QRectF(QPointF(0, 0), QSizeF(img.size())).adjusted(-40, -40, 40, 40));
  auto* view = new PickView(&scene);
  view->setMinimumSize(720, 480);
  lay->addWidget(view, 1);
  auto* line = scene.addLine(QLineF(), QPen(QColor(theme::kConstruct), 0, Qt::DashLine));
  line->setZValue(1);
  line->hide();
  QGraphicsPathItem* m[2] = {marker(scene, "1"), marker(scene, "2")};

  auto* form = new QFormLayout;
  auto* got = new QLabel("Pick 2 points");
  form->addRow("Line", got);
  auto* dist = new QDoubleSpinBox;
  dist->setRange(0.001, 1e6); dist->setDecimals(units::places()); dist->setSuffix(units::suffix());
  dist->setValue(units::show(100));
  form->addRow("Distance", dist);
  auto* level = new QCheckBox("Along X");
  form->addRow("Level", level);
  auto* origin = new QCheckBox("Point 1");
  form->addRow("At origin", origin);
  lay->addLayout(form);
  auto* box = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
  lay->addWidget(box);
  QPushButton* ok = box->button(QDialogButtonBox::Ok);
  ok->setEnabled(false);

  QPointF pts[2];
  int count = 0;
  auto length = [&] { return QLineF(pts[0], pts[1]).length(); };
  view->picked = [&](QPointF p) {
    p.setX(std::clamp(p.x(), 0.0, double(img.width())));
    p.setY(std::clamp(p.y(), 0.0, double(img.height())));
    const int i = count == 1 ? 1 : 0;
    pts[i] = p;
    count = i + 1;
    m[i]->setPos(p); m[i]->show();
    if (i == 0) { m[1]->hide(); line->hide(); got->setText("Pick point 2"); ok->setEnabled(false); return; }
    line->setLine(QLineF(pts[0], pts[1])); line->show();
    const bool usable = length() >= 1;
    got->setText(usable ? QString::number(length(), 'f', 1) + " px" : QString("Too short"));
    ok->setEnabled(usable);
    // Starts at what the line measures now; the real distance is typed over it.
    const double now = QLineF(local(spec, img.size(), pts[0]), local(spec, img.size(), pts[1])).length();
    if (usable && now > 0) dist->setValue(units::show(now));
    dist->setFocus();
    dist->selectAll();
  };
  QObject::connect(box, &QDialogButtonBox::accepted, &dlg, &QDialog::accept);
  QObject::connect(box, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
  dlg.resize(960, 760);
  QTimer::singleShot(0, &dlg, [&] { view->fitInView(QRectF(QPointF(0, 0), QSizeF(img.size())), Qt::KeepAspectRatio); });
  if (dlg.exec() != QDialog::Accepted || count < 2) return false;
  out = calibrated(spec, img.size(), pts[0], pts[1], units::take(dist->value()), level->isChecked(),
                   origin->isChecked());
  return true;
}

} // namespace

QPointF canvasPoint(const CanvasSpec& spec, QSize px, QPointF p) {
  return QPointF(spec.x, spec.y) + turned(local(spec, px, p), spec.angleDeg);
}

CanvasSpec calibrated(const CanvasSpec& spec, QSize px, QPointF p1, QPointF p2, double distance,
                      bool level, bool atOrigin) {
  const double pixels = QLineF(p1, p2).length();
  if (pixels <= 0 || distance <= 0 || px.isEmpty()) return spec;
  CanvasSpec s = spec;
  const QPointF anchor = atOrigin ? QPointF(0, 0) : canvasPoint(spec, px, p1);
  s.width = distance / pixels * px.width();
  if (level) {
    // The line's direction on the canvas (rows run down); turned the least
    // way that lays it along X, so the picture stays the right way up.
    double phi = std::atan2(-(p2.y() - p1.y()), p2.x() - p1.x());
    if (phi > M_PI / 2) phi -= M_PI;
    if (phi <= -M_PI / 2) phi += M_PI;
    s.angleDeg = -phi * 180 / M_PI;
  }
  const QPointF corner = anchor - turned(local(s, px, p1), s.angleDeg);
  s.x = corner.x();
  s.y = corner.y();
  return s;
}

bool askCanvas(QWidget* parent, CanvasSpec& spec, bool requireImage, bool calibrate) {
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
  auto* cal = new QPushButton("Calibrate...");
  form->addRow("Scale", cal);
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
    spec.png.clear();
    QBuffer buf(&spec.png);
    buf.open(QIODevice::WriteOnly);
    img.save(&buf, "PNG");
    spec.aspect = double(img.height()) / img.width();
    showInfo();
  });
  QObject::connect(cal, &QPushButton::clicked, &dlg, [&] {
    QImage img;
    img.loadFromData(spec.png);
    if (img.isNull()) { info->setText("Choose a picture first."); return; }
    CanvasSpec now = spec;
    now.x = units::take(x->value());
    now.y = units::take(y->value());
    now.width = units::take(w->value());
    now.angleDeg = a->value();
    CanvasSpec out;
    if (!askCalibration(&dlg, img, now, out)) return;
    x->setValue(units::show(out.x));
    y->setValue(units::show(out.y));
    w->setValue(units::show(out.width));
    a->setValue(out.angleDeg);
  });
  auto* box = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
  form->addRow(box);
  QObject::connect(box, &QDialogButtonBox::accepted, &dlg, [&] {
    if (requireImage && spec.png.isEmpty()) { info->setText("Choose a picture first."); return; }
    dlg.accept();
  });
  QObject::connect(box, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
  if (calibrate) QTimer::singleShot(0, cal, &QPushButton::click);
  if (dlg.exec() != QDialog::Accepted) return false;
  spec.plane = plane->currentIndex();
  spec.x = units::take(x->value());
  spec.y = units::take(y->value());
  spec.width = units::take(w->value());
  spec.angleDeg = a->value();
  spec.opacity = op->value() / 100.0;
  return true;
}
