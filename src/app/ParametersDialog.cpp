#include "ParametersDialog.hpp"
#include "Units.hpp"
#include "Theme.hpp"

#include <QCheckBox>
#include <QFile>
#include <QFileDialog>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QLineEdit>
#include <QRegularExpression>
#include <QTextStream>
#include <QLabel>
#include <QPushButton>
#include <QTableWidget>
#include <QVBoxLayout>
#include <set>
#include <cmath>

ParametersDialog::ParametersDialog(fc::Document& doc, QWidget* parent)
    : QDialog(parent), myDoc(doc) {
  setWindowTitle("Parameters");
  resize(820, 820);
  auto* col = new QVBoxLayout(this);
  col->setContentsMargins(16, 14, 16, 14);
  col->setSpacing(10);

  // Headings and notes are coloured from the theme, through theme::sheet(),
  // so they change with the mode even while this is open.
  auto heading = [] { return QString("color:%1; font-size:14px; font-weight:600;").arg(theme::kText); };
  auto* h1 = new QLabel("Parameters", this);
  theme::sheet(h1, heading);
  col->addWidget(h1);
  h1->setToolTip("Name a value once; use the name wherever a number goes");

  auto* searchRow = new QHBoxLayout();
  auto* search = new QLineEdit(this);
  search->setPlaceholderText("Search");
  search->setClearButtonEnabled(true);
  auto* favOnly = new QCheckBox("Favourites", this);
  searchRow->addWidget(search, 1);
  searchRow->addWidget(favOnly);
  col->addLayout(searchRow);

  // Name, expression, value, comment, favourite, and what uses it.
  myUser = new QTableWidget(0, 6, this);
  myUser->setHorizontalHeaderLabels({"Name", "Expression", "Value", "Comment", QString(QChar(0x2605)), "Used by"});
  myUser->horizontalHeader()->setSectionResizeMode(0, QHeaderView::Stretch);
  myUser->horizontalHeader()->setSectionResizeMode(1, QHeaderView::Stretch);
  myUser->horizontalHeader()->setSectionResizeMode(2, QHeaderView::ResizeToContents);
  myUser->horizontalHeader()->setSectionResizeMode(3, QHeaderView::Stretch);
  myUser->horizontalHeader()->setSectionResizeMode(4, QHeaderView::ResizeToContents);
  myUser->horizontalHeader()->setSectionResizeMode(5, QHeaderView::ResizeToContents);
  myUser->verticalHeader()->hide();
  myUser->setMinimumHeight(170);
  col->addWidget(myUser, 3);

  auto* row = new QHBoxLayout();
  auto* add = new QPushButton("Add", this);
  auto* del = new QPushButton("Remove", this);
  auto* exp = new QPushButton("Export…", this);
  auto* imp = new QPushButton("Import…", this);
  row->addWidget(add);
  row->addWidget(del);
  row->addStretch(1);
  row->addWidget(exp);
  row->addWidget(imp);
  col->addLayout(row);
  connect(search, &QLineEdit::textChanged, this, [this, favOnly](const QString& t) { setFilter(t, favOnly->isChecked()); });
  connect(favOnly, &QCheckBox::toggled, this, [this, search](bool on) { setFilter(search->text(), on); });
  connect(exp, &QPushButton::clicked, this, [this] {
    const QString p = QFileDialog::getSaveFileName(this, "Export Parameters", "parameters.csv", "CSV (*.csv)", nullptr,
                                                   QFileDialog::DontUseNativeDialog);
    if (!p.isEmpty()) myError->setText(exportCsv(p) ? QString() : "Could not write " + p);
  });
  connect(imp, &QPushButton::clicked, this, [this] {
    const QString p = QFileDialog::getOpenFileName(this, "Import Parameters", QString(), "CSV (*.csv)", nullptr,
                                                   QFileDialog::DontUseNativeDialog);
    if (p.isEmpty()) return;
    QString err;
    const int n = importCsv(p, &err);
    myError->setText(err.isEmpty() ? QString("%1 parameters imported.").arg(n) : err);
  });

  myError = new QLabel(this);
  myError->setWordWrap(true);
  theme::sheet(myError, [] { return QString("color:%1;").arg(theme::kWarn); });
  col->addWidget(myError);

  auto* h2 = new QLabel("Dimensions", this);
  theme::sheet(h2, heading);
  col->addWidget(h2);
  myDims = new QTableWidget(0, 3, this);
  myDims->setHorizontalHeaderLabels({"Name", "Expression", "Value"});
  myDims->horizontalHeader()->setSectionResizeMode(0, QHeaderView::Stretch);
  myDims->horizontalHeader()->setSectionResizeMode(1, QHeaderView::Stretch);
  myDims->horizontalHeader()->setSectionResizeMode(2, QHeaderView::ResizeToContents);
  myDims->verticalHeader()->hide();
  myDims->setEditTriggers(QAbstractItemView::NoEditTriggers);
  myDims->setMinimumHeight(120);
  col->addWidget(myDims, 2);

  auto* h3 = new QLabel("Model", this);
  theme::sheet(h3, heading);
  col->addWidget(h3);
  myModel = new QTableWidget(0, 3, this);
  myModel->setHorizontalHeaderLabels({"Feature", "Expression", "Value"});
  myModel->horizontalHeader()->setSectionResizeMode(0, QHeaderView::Stretch);
  myModel->horizontalHeader()->setSectionResizeMode(1, QHeaderView::Stretch);
  myModel->horizontalHeader()->setSectionResizeMode(2, QHeaderView::ResizeToContents);
  myModel->verticalHeader()->hide();
  myModel->setMinimumHeight(140);
  col->addWidget(myModel, 2);
  connect(myModel, &QTableWidget::cellChanged, this, [this](int r, int c) {
    if (myLoading || c != 1 || r < 0 || r >= int(myModelRows.size())) return;
    const QString text = myModel->item(r, c) ? myModel->item(r, c)->text().trimmed() : QString();
    myError->setText(setModelParameter(myModelRows[std::size_t(r)].first, myModelRows[std::size_t(r)].second, text));
  });

  auto* foot = new QHBoxLayout();
  foot->addStretch(1);
  auto* done = new QPushButton("Done", this);
  done->setDefault(true);
  foot->addWidget(done);
  col->addLayout(foot);

  connect(done, &QPushButton::clicked, this, &QDialog::accept);
  connect(add, &QPushButton::clicked, this, [this] {
    // A name nobody has used yet.
    QString name;
    for (int i = 1; i < 1000; ++i) {
      name = QString("p%1").arg(i);
      bool taken = false;
      for (const auto& u : myDoc.userParameters()) if (u.name == name.toStdString()) taken = true;
      if (!taken) break;
    }
    myError->setText(setParameter(name, "10"));
  });
  connect(del, &QPushButton::clicked, this, [this] {
    const int r = myUser->currentRow();
    if (r < 0 || r >= int(myDoc.userParameters().size())) return;
    const std::string name = myDoc.userParameters()[std::size_t(r)].name;
    const auto rep = myDoc.transact("remove parameter", [&] { myDoc.removeUserParameter(name); });
    myError->setText(rep.ok ? QString()
                            : QString("%1 is still used: %2").arg(QString::fromStdString(name),
                                                                  QString::fromStdString(rep.error)));
    reload();
    emit documentChanged();
  });
  connect(myUser, &QTableWidget::cellChanged, this, [this](int r, int c) {
    if (myLoading || r < 0 || r >= int(myDoc.userParameters().size())) return;
    const fc::Parameter was = myDoc.userParameters()[std::size_t(r)];
    const QString text = myUser->item(r, c) ? myUser->item(r, c)->text().trimmed() : QString();
    if (c == 3) {
      myDoc.setProp("param.comment." + was.name, text.toStdString());
      return;
    }
    if (c == 4) {
      const bool on = myUser->item(r, c) && myUser->item(r, c)->checkState() == Qt::Checked;
      myDoc.setProp("param.fav." + was.name, on ? "1" : "");
      applyFilter();
      return;
    }
    if (c == 1) {
      myError->setText(setParameter(QString::fromStdString(was.name), text));
    } else if (c == 0 && text != QString::fromStdString(was.name)) {
      // A rename: make the new one, drop the old. Refused if something still
      // refers to the old name.
      const QString expr = was.expression.empty() ? QString::number(was.isAngle ? was.value : units::show(was.value), 'g', 12)
                                                  : QString::fromStdString(was.expression);
      std::string err;
      const auto rep = myDoc.transact("rename parameter", [&] {
        err = myDoc.setUserParameter(text.toStdString(), expr.toStdString());
        if (err.empty()) myDoc.removeUserParameter(was.name);
      });
      if (err.empty() && rep.ok) {
        // The comment and the star go with the name.
        for (const char* k : {"param.comment.", "param.fav."}) {
          myDoc.setProp(k + text.toStdString(), myDoc.prop(k + was.name));
          myDoc.setProp(k + was.name, "");
        }
      }
      myError->setText(!err.empty() ? QString::fromStdString(err)
                       : rep.ok ? QString()
                       : QString("%1 is still used by the model, so it cannot be renamed.")
                             .arg(QString::fromStdString(was.name)));
      reload();
      emit documentChanged();
    }
  });
  reload();
}

int ParametersDialog::userRowCount() const { return myUser->rowCount(); }

QString ParametersDialog::setParameter(const QString& name, const QString& expression) {
  std::string err;
  const auto rep = myDoc.transact("change parameter", [&] {
    err = myDoc.setUserParameter(name.toStdString(), expression.toStdString());
  });
  reload();
  emit documentChanged();
  if (!err.empty()) return QString::fromStdString(err);
  if (!rep.ok) return QString("%1 = %2 does not rebuild: %3")
                          .arg(name, expression, QString::fromStdString(rep.error));
  return {};
}

void ParametersDialog::reload() {
  myLoading = true;
  const auto& ups = myDoc.userParameters();
  myUser->setRowCount(int(ups.size()));
  for (int i = 0; i < int(ups.size()); ++i) {
    const auto& u = ups[std::size_t(i)];
    myUser->setItem(i, 0, new QTableWidgetItem(QString::fromStdString(u.name)));
    myUser->setItem(i, 1, new QTableWidgetItem(u.expression.empty()
                                                   ? QString::number(u.isAngle ? u.value : units::show(u.value), 'g', 10)
                                                   : QString::fromStdString(u.expression)));
    auto* v = new QTableWidgetItem(u.isAngle ? QString::number(u.value, 'f', 3) + QChar(0x00B0)
                                             : units::len(u.value));
    v->setFlags(v->flags() & ~Qt::ItemIsEditable);
    myUser->setItem(i, 2, v);
    myUser->setItem(i, 3, new QTableWidgetItem(QString::fromStdString(myDoc.prop("param.comment." + u.name))));
    auto* fav = new QTableWidgetItem();
    fav->setFlags((fav->flags() | Qt::ItemIsUserCheckable) & ~Qt::ItemIsEditable);
    fav->setCheckState(myDoc.prop("param.fav." + u.name) == "1" ? Qt::Checked : Qt::Unchecked);
    myUser->setItem(i, 4, fav);
    const QStringList users = usedBy(QString::fromStdString(u.name));
    auto* used = new QTableWidgetItem(users.isEmpty() ? QString("-") : QString::number(users.size()));
    used->setToolTip(users.join("\n"));
    used->setFlags(used->flags() & ~Qt::ItemIsEditable);
    myUser->setItem(i, 5, used);
  }
  int rows = 0;
  for (const auto& f : myDoc.features())
    if (f.sketch) for (const auto& c : f.sketch->constraints()) if (c.isDimension() && !c.name.empty()) rows++;
  myDims->setRowCount(rows);
  int r = 0;
  for (const auto& f : myDoc.features()) {
    if (!f.sketch) continue;
    for (const auto& c : f.sketch->constraints()) {
      if (!c.isDimension() || c.name.empty()) continue;
      myDims->setItem(r, 0, new QTableWidgetItem(QString::fromStdString(f.name + "_" + c.name)));
      myDims->setItem(r, 1, new QTableWidgetItem(c.expression.empty() ? QString("-")
                                                     : QString::fromStdString(c.expression)));
      myDims->setItem(r, 2, new QTableWidgetItem(
          c.type == fc::sketch::ConstraintType::Angle
              ? QString::number(std::fabs(fc::sketch::Sketch::toUser(c)), 'f', 3) + QChar(0x00B0)
              : units::len(std::fabs(fc::sketch::Sketch::toUser(c)))));
      ++r;
    }
  }
  // Every length and angle a feature is built from.
  static const std::set<std::string> kNotMeasures = {
      "type", "op", "mode", "count", "count2", "chain", "flip", "symmetric", "fit", "align", "solid", "ruled",
      "closed", "fixed", "parting", "ucs", "rounded", "display", "level", "section", "position", "spiral", "thin",
      "thinSide", "measure", "side", "start", "end", "profile", "frenet", "extent", "scale", "turns", "startWeight",
      "endWeight", "s", "sx", "sy", "sz", "u", "v", "wire", "fit"};
  myModelRows.clear();
  for (const auto& f : myDoc.features()) {
    if (f.kind == fc::FeatureKind::Sketch) continue;
    for (const auto& q : f.params) if (!kNotMeasures.count(q.name)) myModelRows.push_back({f.id, q.name});
  }
  myModel->setRowCount(int(myModelRows.size()));
  for (int i = 0; i < int(myModelRows.size()); ++i) {
    const fc::Feature* f = myDoc.feature(myModelRows[std::size_t(i)].first);
    const fc::Parameter* q = nullptr;
    for (const auto& p : f->params) if (p.name == myModelRows[std::size_t(i)].second) q = &p;
    if (!q) continue;
    auto* name = new QTableWidgetItem(QString::fromStdString(f->name + " " + q->name));
    name->setFlags(name->flags() & ~Qt::ItemIsEditable);
    myModel->setItem(i, 0, name);
    myModel->setItem(i, 1, new QTableWidgetItem(q->expression.empty()
        ? QString::number(q->isAngle ? q->value * 180 / M_PI : units::show(q->value), 'g', 10)
        : QString::fromStdString(q->expression)));
    auto* v = new QTableWidgetItem(q->isAngle ? QString::number(q->value * 180 / M_PI, 'f', 3) + QChar(0x00B0) : units::len(q->value));
    v->setFlags(v->flags() & ~Qt::ItemIsEditable);
    myModel->setItem(i, 2, v);
  }
  myLoading = false;
  applyFilter();
}

int ParametersDialog::modelRowCount() const { return myModel->rowCount(); }

QString ParametersDialog::setModelParameter(fc::FeatureId id, const std::string& param, const QString& expression) {
  std::string err;
  const auto rep = myDoc.transact("change " + param, [&] {
    err = myDoc.setParamExpression(id, param, expression.toStdString());
    // A copy of this input kept from when its command ran (a design made
    // before such copies were dropped) would be put back by the next edit.
    if (err.empty()) if (fc::Feature* f = myDoc.feature(id)) f->props.erase("arg." + param);
  });
  reload();
  emit documentChanged();
  if (!err.empty()) return QString::fromStdString(err);
  if (!rep.ok) return QString("%1 = %2 does not rebuild: %3")
                          .arg(QString::fromStdString(param), expression, QString::fromStdString(rep.error));
  return {};
}

QStringList ParametersDialog::usedBy(const QString& name) const {
  QStringList out;
  const QRegularExpression word("(?<![A-Za-z0-9_])" + QRegularExpression::escape(name) + "(?![A-Za-z0-9_])");
  auto uses = [&](const std::string& expr) { return !expr.empty() && word.match(QString::fromStdString(expr)).hasMatch(); };
  for (const auto& u : myDoc.userParameters())
    if (QString::fromStdString(u.name) != name && uses(u.expression)) out << "parameter " + QString::fromStdString(u.name);
  for (const auto& f : myDoc.features()) {
    for (const auto& q : f.params)
      if (uses(q.expression)) out << QString::fromStdString(f.name + " " + q.name);
    if (f.sketch)
      for (const auto& c : f.sketch->constraints())
        if (uses(c.expression)) out << QString::fromStdString(f.name + "_" + c.name);
  }
  return out;
}

void ParametersDialog::setFilter(const QString& text, bool favouritesOnly) {
  myFilter = text.trimmed();
  myFavOnly = favouritesOnly;
  reload();      // what the document says now, filtered
}

void ParametersDialog::applyFilter() {
  for (int r = 0; r < myUser->rowCount(); ++r) {
    bool show = true;
    if (!myFilter.isEmpty()) {
      show = false;
      for (int c : {0, 1, 3})
        if (myUser->item(r, c) && myUser->item(r, c)->text().contains(myFilter, Qt::CaseInsensitive)) show = true;
    }
    if (myFavOnly && !(myUser->item(r, 4) && myUser->item(r, 4)->checkState() == Qt::Checked)) show = false;
    myUser->setRowHidden(r, !show);
  }
  for (int r = 0; r < myDims->rowCount(); ++r) {
    bool show = true;
    if (!myFilter.isEmpty()) {
      show = false;
      for (int c : {0, 1})
        if (myDims->item(r, c) && myDims->item(r, c)->text().contains(myFilter, Qt::CaseInsensitive)) show = true;
    }
    if (myFavOnly) show = false;
    myDims->setRowHidden(r, !show);
  }
}

int ParametersDialog::visibleUserRows() const {
  int n = 0;
  for (int r = 0; r < myUser->rowCount(); ++r) if (!myUser->isRowHidden(r)) ++n;
  return n;
}

namespace {
QString csvField(QString s) {
  if (s.contains(',') || s.contains('"') || s.contains('\n')) s = '"' + s.replace("\"", "\"\"") + '"';
  return s;
}
QStringList csvSplit(const QString& line) {
  QStringList out;
  QString cur;
  bool quoted = false;
  for (int i = 0; i < line.size(); ++i) {
    const QChar ch = line[i];
    if (quoted) {
      if (ch == '"' && i + 1 < line.size() && line[i + 1] == '"') { cur += '"'; ++i; }
      else if (ch == '"') quoted = false;
      else cur += ch;
    } else if (ch == '"') quoted = true;
    else if (ch == ',') { out << cur; cur.clear(); }
    else cur += ch;
  }
  out << cur;
  return out;
}
}  // namespace

bool ParametersDialog::exportCsv(const QString& path) const {
  QFile f(path);
  if (!f.open(QIODevice::WriteOnly | QIODevice::Text)) return false;
  QTextStream ts(&f);
  ts << "Name,Expression,Value,Unit,Comment,Favourite\n";
  for (const auto& u : myDoc.userParameters()) {
    const QString expr = u.expression.empty() ? QString::number(u.isAngle ? u.value : units::show(u.value), 'g', 12)
                                              : QString::fromStdString(u.expression);
    ts << csvField(QString::fromStdString(u.name)) << ',' << csvField(expr) << ','
       << QString::number(u.isAngle ? u.value : units::show(u.value), 'g', 12) << ','
       << (u.isAngle ? "deg" : QString::fromStdString(myDoc.units())) << ','
       << csvField(QString::fromStdString(myDoc.prop("param.comment." + u.name))) << ','
       << (myDoc.prop("param.fav." + u.name) == "1" ? "1" : "0") << '\n';
  }
  return true;
}

int ParametersDialog::importCsv(const QString& path, QString* error) {
  QFile f(path);
  if (!f.open(QIODevice::ReadOnly | QIODevice::Text)) { if (error) *error = "Could not read " + path; return 0; }
  QTextStream ts(&f);
  int n = 0;
  bool header = true;
  QStringList problems;
  while (!ts.atEnd()) {
    const QString line = ts.readLine();
    if (line.trimmed().isEmpty()) continue;
    const QStringList c = csvSplit(line);
    if (header) { header = false; if (c.value(0).trimmed().compare("Name", Qt::CaseInsensitive) == 0) continue; }
    const QString name = c.value(0).trimmed(), expr = c.value(1).trimmed();
    if (name.isEmpty() || expr.isEmpty()) continue;
    const QString err = setParameter(name, expr);
    if (!err.isEmpty()) { problems << name + ": " + err; continue; }
    myDoc.setProp("param.comment." + name.toStdString(), c.value(4).toStdString());
    myDoc.setProp("param.fav." + name.toStdString(), c.value(5).trimmed() == "1" ? "1" : "");
    ++n;
  }
  reload();
  if (error) *error = problems.join("; ");
  return n;
}
