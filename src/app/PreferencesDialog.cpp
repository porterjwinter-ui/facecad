#include "PreferencesDialog.hpp"

#include "Standards.hpp"
#include "Theme.hpp"

#include <QCheckBox>
#include <QComboBox>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDesktopServices>
#include <QDoubleSpinBox>
#include <QFileDialog>
#include <QHBoxLayout>
#include <QLineEdit>
#include <QPushButton>
#include <QUrl>
#include <QFormLayout>
#include <QLabel>
#include <QSignalBlocker>
#include <QSpinBox>
#include <QTabWidget>
#include <QVBoxLayout>

namespace {
const QStringList kUnits = {"mm", "cm", "m", "in", "ft"};
}

bool editPreferences(QWidget* parent, Preferences& p, QString& designUnits,
                     const std::function<void(const Preferences&, const QString&)>& apply,
                     const std::function<void(bool)>& setDark) {
  QDialog dlg(parent);
  dlg.setWindowTitle("Preferences");
  dlg.setMinimumWidth(460);
  auto* lay = new QVBoxLayout(&dlg);
  auto* tabs = new QTabWidget;
  lay->addWidget(tabs);
  std::function<void()> changed = [] {};
  auto page = [&](const QString& name) {
    auto* w = new QWidget;
    auto* f = new QFormLayout(w);
    f->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);
    tabs->addTab(w, name);
    return f;
  };
  auto combo = [&](QFormLayout* f, const QString& label, const QStringList& items, int& value) {
    auto* c = new QComboBox;
    c->addItems(items);
    c->setCurrentIndex(value);
    QObject::connect(c, &QComboBox::currentIndexChanged, &dlg, [&value, &changed](int i) { value = i; changed(); });
    f->addRow(label, c);
    return c;
  };
  auto check = [&](QFormLayout* f, const QString& label, bool& value) {
    auto* c = new QCheckBox(label);
    c->setChecked(value);
    QObject::connect(c, &QCheckBox::toggled, &dlg, [&value, &changed](bool b) { value = b; changed(); });
    f->addRow("", c);
    return c;
  };

  // --- General
  QFormLayout* g = page("General");
  int defUnit = std::max(0, int(kUnits.indexOf(p.defaultUnits)));
  auto* defUnits = combo(g, "Units for new designs", kUnits, defUnit);
  QObject::connect(defUnits, &QComboBox::currentIndexChanged, &dlg, [&](int i) { p.defaultUnits = kUnits[i]; });
  auto* autosave = new QSpinBox;
  autosave->setRange(0, 120);
  autosave->setSuffix(" min");
  autosave->setSpecialValueText("Off");
  autosave->setValue(p.autosaveMinutes);
  QObject::connect(autosave, &QSpinBox::valueChanged, &dlg, [&](int v) { p.autosaveMinutes = v; changed(); });
  g->addRow("Autosave", autosave);
  auto* recent = new QSpinBox;
  recent->setRange(1, 30);
  recent->setValue(p.recentMax);
  QObject::connect(recent, &QSpinBox::valueChanged, &dlg, [&](int v) { p.recentMax = v; });
  g->addRow("Recent files", recent);
  {
    // The standard sizes a size field offers come from a file: shown here,
    // opened to edit, replaced with another, or put back to the starting set.
    auto* row = new QWidget;
    auto* h = new QHBoxLayout(row);
    h->setContentsMargins(0, 0, 0, 0);
    auto* file = new QLineEdit(standards::path());
    file->setReadOnly(true);
    auto* choose = new QPushButton("Choose…");
    auto* open = new QPushButton("Edit");
    auto* reset = new QPushButton("Default");
    h->addWidget(file, 1);
    h->addWidget(choose);
    h->addWidget(open);
    h->addWidget(reset);
    g->addRow("Standard sizes", row);
    auto* note = new QLabel;
    g->addRow("", note);
    auto say = [note] {
      const QString bad = standards::problem();
      note->setText(bad.isEmpty() ? QString("%1 groups: %2").arg(standards::groups().size()).arg(standards::groups().join(", "))
                                  : "Not read: " + bad);
    };
    say();
    QObject::connect(choose, &QPushButton::clicked, &dlg, [&p, &dlg, file, say] {
      const QString f = QFileDialog::getOpenFileName(&dlg, "Standard sizes", file->text(), "JSON (*.json)");
      if (f.isEmpty()) return;
      p.standardsFile = f;
      prefs().standardsFile = f;        // read from at once: the list below says what is in it
      file->setText(standards::path());
      say();
    });
    QObject::connect(open, &QPushButton::clicked, &dlg, [file] { QDesktopServices::openUrl(QUrl::fromLocalFile(file->text())); });
    QObject::connect(reset, &QPushButton::clicked, &dlg, [&p, file, say] {
      p.standardsFile.clear();
      prefs().standardsFile.clear();
      standards::writeDefaults(standards::defaultPath());
      file->setText(standards::path());
      say();
    });
  }

  // --- Design
  QFormLayout* d = page("Design");
  int unit = std::max(0, int(kUnits.indexOf(designUnits)));
  auto* units = combo(d, "Units", kUnits, unit);
  QObject::connect(units, &QComboBox::currentIndexChanged, &dlg, [&](int i) { designUnits = kUnits[i]; changed(); });
  units->setToolTip("Values keep their size; they are shown and typed in the new unit");
  int up = p.yUp ? 1 : 0;
  auto* orient = combo(d, "Up", {"Z up", "Y up"}, up);
  QObject::connect(orient, &QComboBox::currentIndexChanged, &dlg, [&](int i) { p.yUp = i == 1; changed(); });

  // --- Sketch
  QFormLayout* s = page("Sketch");
  auto* grid = new QDoubleSpinBox;
  grid->setRange(0, 1000);
  grid->setDecimals(3);
  grid->setSuffix(" mm");
  grid->setSpecialValueText("Adaptive");
  grid->setValue(p.gridSpacing);
  QObject::connect(grid, &QDoubleSpinBox::valueChanged, &dlg, [&](double v) { p.gridSpacing = v; changed(); });
  s->addRow("Grid", grid);
  check(s, "Sketch grid", p.showSketchGrid);
  check(s, "Snap to grid", p.snapToGrid);
  check(s, "Constraints", p.showConstraints);
  check(s, "Dimensions", p.showDimensions);
  check(s, "Points", p.showPoints);
  check(s, "Shade profiles", p.showProfiles);

  // --- Graphics
  QFormLayout* gr = page("Graphics");
  combo(gr, "Visual style", {"Shaded", "Shaded with visible edges", "Shaded with hidden edges",
                             "Wireframe", "Wireframe with hidden edges", "Visible edges only"}, p.visualStyle);
  int proj = p.perspective ? 1 : 0;
  auto* pc = combo(gr, "Camera", {"Orthographic", "Perspective"}, proj);
  QObject::connect(pc, &QComboBox::currentIndexChanged, &dlg, [&](int i) { p.perspective = i == 1; changed(); });
  {
    // Light or dark is not one more value edited here and applied with the
    // rest: the tick IS the mode on screen. It shows what the window shows
    // (which FACECAD_DARK can make other than what is saved), a click changes
    // the whole app at once -- this dialog with it -- through the window's one
    // way of changing it, and if the mode is changed from anywhere else while
    // this is open, the tick follows.
    auto* dark = new QCheckBox("Dark mode");
    gr->addRow("", dark);
    theme::follow(dark, [dark] {
      const QSignalBlocker quiet(dark);
      dark->setChecked(theme::dark());
    });
    QObject::connect(dark, &QCheckBox::toggled, &dlg, [&p, &setDark](bool on) {
      if (setDark) setDark(on);
      else p.darkMode = on;          // nobody to change it now: kept, for the next start
    });
  }
  combo(gr, "Background", {"Theme", "Light", "White", "Dark"}, p.background);
  check(gr, "Ground grid", p.groundGrid);
  check(gr, "View cube", p.viewCube);

  // --- Navigation
  QFormLayout* n = page("Navigation");
  combo(n, "Mouse", {"Fusion 360",
                     "SolidWorks",
                     "Blender"}, p.navPreset)
      ->setToolTip("Fusion 360: middle pans, Shift+middle orbits\nSolidWorks: middle orbits, Ctrl pans, Shift zooms\nBlender: middle orbits, Shift pans, Ctrl zooms\nA right-button drag orbits in each");
  check(n, "Reverse zoom", p.invertZoom);
  check(n, "Zoom to cursor", p.zoomToCursor);
  auto* move = new QDoubleSpinBox;
  move->setRange(0, 1000);
  move->setDecimals(3);
  move->setSuffix(" mm");
  move->setSpecialValueText("Auto");
  move->setValue(p.moveIncrement);
  QObject::connect(move, &QDoubleSpinBox::valueChanged, &dlg, [&](double v) { p.moveIncrement = v; changed(); });
  n->addRow("Move snap", move);
  auto* turn = new QDoubleSpinBox;
  turn->setRange(0.01, 90);
  turn->setDecimals(2);
  turn->setSuffix(QString::fromUtf8(" °"));
  turn->setValue(p.angleIncrement);
  QObject::connect(turn, &QDoubleSpinBox::valueChanged, &dlg, [&](double v) { p.angleIncrement = v; changed(); });
  n->addRow("Turn snap", turn);

  auto* box = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
  lay->addWidget(box);
  QObject::connect(box, &QDialogButtonBox::accepted, &dlg, &QDialog::accept);
  QObject::connect(box, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
  changed = [&] { if (apply) apply(p, designUnits); };
  return dlg.exec() == QDialog::Accepted;
}
