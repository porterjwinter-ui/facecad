#include "Browser.hpp"

#include "Icons.hpp"
#include "Theme.hpp"
#include "Viewport.hpp"

#include <QHeaderView>
#include <QInputDialog>
#include <QLabel>
#include <QMenu>
#include <QPushButton>
#include <QPainter>
#include <QPixmap>
#include <QShortcut>
#include <QHash>
#include <QHoverEvent>
#include <QMouseEvent>
#include <QScrollBar>
#include <QTimer>
#include <QTreeWidget>

#include <functional>
#include <QVBoxLayout>

namespace {
enum Role { kType = Qt::UserRole, kId = Qt::UserRole + 1, kChip = Qt::UserRole + 2 };
enum Type { Group = 0, Origin, Body, Sketch, Datums, Datum, Folder, Part, Fit };

// The tree draws its own fold arrows: a small chevron beside every row that
// has rows under it, pointing right when folded and down when open. (Styled
// by a style sheet, the platform's arrows are not drawn at all, and a tree
// with nothing to click to fold it does not look like one.)
class FoldTree : public QTreeWidget {
public:
  using QTreeWidget::QTreeWidget;

  // For the scene that draws the tree: it paints nothing itself while one
  // does, says when it was asked to, and knows where the cursor is over it.
  bool faced = false;
  std::function<void()> painted;
  bool hovering = false;
  QPoint hoverAt;
  QRect cell(const QTreeWidgetItem* it, int column) const { return visualRect(indexFromItem(it, column)); }

protected:
  void paintEvent(QPaintEvent* e) override {
    if (faced) { if (painted) painted(); return; }
    QTreeWidget::paintEvent(e);
  }
  bool viewportEvent(QEvent* e) override {
    bool over = hovering;
    QPoint at = hoverAt;
    switch (e->type()) {
      case QEvent::HoverEnter: case QEvent::HoverMove:
        over = true; at = static_cast<QHoverEvent*>(e)->position().toPoint(); break;
      case QEvent::MouseMove:
        over = true; at = static_cast<QMouseEvent*>(e)->position().toPoint(); break;
      case QEvent::HoverLeave: case QEvent::Leave:
        over = false; break;
      default: break;
    }
    const QModelIndex was = hovering ? indexAt(hoverAt) : QModelIndex();
    const QModelIndex now = over ? indexAt(at) : QModelIndex();
    hovering = over;
    hoverAt = at;
    if (faced && was != now) viewport()->update();
    return QTreeWidget::viewportEvent(e);
  }
  void drawBranches(QPainter* p, const QRect& rect, const QModelIndex& index) const override {
    const QTreeWidgetItem* it = itemFromIndex(index);
    if (!it || it->childCount() == 0) return;
    const QPointF c(rect.right() - indentation() / 2.0, rect.center().y() + 0.5);
    p->save();
    p->setRenderHint(QPainter::Antialiasing, true);
    p->setPen(QPen(QColor(theme::kTextDim), 1.6, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
    QPolygonF v;
    if (it->isExpanded()) v << c + QPointF(-3.5, -1.8) << c + QPointF(0, 1.8) << c + QPointF(3.5, -1.8);
    else                  v << c + QPointF(-1.8, -3.5) << c + QPointF(1.8, 0) << c + QPointF(-1.8, 3.5);
    p->drawPolyline(v);
    p->restore();
  }
};
}  // namespace

Browser::Browser(fc::Document& doc, Viewport* vp, QWidget* parent)
    : QWidget(parent), myDoc(doc), myVp(vp) {
  setFixedWidth(230);
  setAttribute(Qt::WA_StyledBackground, true);
  setObjectName("browser");
  // Style sheets written from the theme's values are set through
  // theme::sheet(), which sets them again when the mode changes.
  theme::sheet(this, [] {
    return QString("#browser { background:%1; border:1px solid %2; border-radius:%3px; }")
        .arg(theme::kSurface, theme::kLine).arg(theme::kRadiusMd);
  });
  auto* col = new QVBoxLayout(this);
  col->setContentsMargins(5, 5, 5, 5);
  col->setSpacing(0);
  // The top row: the design's name. Clicking it folds the tree away.
  myHead = new QPushButton(this);
  myHead->setFlat(true);
  myHead->setFixedHeight(28);
  myHead->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
  myHead->setFocusPolicy(Qt::NoFocus);
  myHead->setCursor(Qt::PointingHandCursor);
  myHead->setToolTip("Fold");
  theme::sheet(myHead, [] {
    return QString(
        "QPushButton { background:transparent; color:%1; border:none; border-radius:%3px; padding:0 6px;"
        " font-weight:600; text-align:left; min-width:0; }"
        "QPushButton:hover { background:%2; }")
        .arg(theme::kText, theme::kHover).arg(theme::kRadiusSm);
  });
  connect(myHead, &QPushButton::clicked, this, [this] { setCollapsed(!myCollapsed); });
  col->addWidget(myHead);

  auto* tree = new FoldTree(this);
  tree->painted = [this] { emit painted(); };
  myTree = tree;
  myTree->viewport()->setAttribute(Qt::WA_Hover, true);
  myHead->installEventFilter(this);
  // The pictures a scene shows are made in the colours of the moment.
  theme::follow(this, [this] { myPictures.clear(); myTree->viewport()->update(); });
  myTree->setColumnCount(2);
  myTree->setHeaderHidden(true);
  myTree->setRootIsDecorated(true);
  myTree->setIndentation(16);
  myTree->setExpandsOnDoubleClick(false);     // a double-click renames or edits
  myTree->setIconSize(QSize(16, 16));
  myTree->header()->setStretchLastSection(false);
  myTree->header()->setSectionResizeMode(0, QHeaderView::Stretch);
  myTree->header()->setSectionResizeMode(1, QHeaderView::Fixed);
  myTree->header()->resizeSection(1, 26);
  // A row reads arrow, folder or thing, name -- and the eye at its far end.
  myTree->setContextMenuPolicy(Qt::CustomContextMenu);
  myTree->setVerticalScrollBarPolicy(Qt::ScrollBarAsNeeded);
  connect(myTree, &QTreeWidget::itemExpanded, this, [this] { emit resized(); });
  connect(myTree, &QTreeWidget::itemCollapsed, this, [this] { emit resized(); });
  setTitle(myTitle);
  theme::sheet(myTree, [] {
    return QString(
        "QTreeWidget { background:%1; color:%2; border:none; outline:0; }"
        "QTreeWidget::item { height:24px; border-radius:7px; }"      // a row is this and its padding: 30
        "QTreeWidget::item:hover { background:%3; }"
        "QTreeWidget::item:selected { background:%4; color:%2; }")
        .arg(theme::kSurface, theme::kText, theme::kHover, theme::kActive);
  });
  col->addWidget(myTree, 1);

  connect(myTree, &QTreeWidget::itemClicked, this, &Browser::onClicked);
  connect(myTree, &QTreeWidget::itemDoubleClicked, this, [this](QTreeWidgetItem* it, int) {
    const int type = it->data(0, kType).toInt();
    if (type == Sketch) emit editSketch(fc::FeatureId(it->data(0, kId).toULongLong()));
    else if (type == Part || type == Fit) emit editStep(fc::FeatureId(it->data(0, kId).toULongLong()));
    else if (type == Body || type == Datum || type == Folder) rename(it);
  });
  // F2 renames the row that is selected, as it does everywhere.
  auto* f2 = new QShortcut(QKeySequence(Qt::Key_F2), myTree);
  f2->setContext(Qt::WidgetWithChildrenShortcut);
  connect(f2, &QShortcut::activated, this, [this] { rename(myTree->currentItem()); });
  // The design itself is renamed from its row at the top (right-click).
  myHead->setContextMenuPolicy(Qt::CustomContextMenu);
  connect(myHead, &QPushButton::customContextMenuRequested, this, [this](const QPoint& at) {
    QMenu menu(this);
    menu.addAction("Rename Design...", this, [this] { emit renameDesignRequested(); });
    menu.exec(myHead->mapToGlobal(at));
  });
  connect(myTree, &QTreeWidget::customContextMenuRequested, this, &Browser::onMenu);
  refresh();
}

void Browser::setTitle(const QString& name) {
  myTitle = name;
  myHead->setText(QString::fromUtf8(myCollapsed ? "▸  " : "▾  ") + myTitle);
}

void Browser::setCollapsed(bool on) {
  if (myCollapsed == on) return;
  myCollapsed = on;
  myTree->setVisible(!on);
  setTitle(myTitle);
  emit resized();
}

int Browser::wantedHeight() const {
  const int head = 5 + 28 + 5;
  if (myCollapsed) return head;
  // Every row that is showing, folders that are open counted through.
  int rows = 0;
  std::function<void(QTreeWidgetItem*)> count = [&](QTreeWidgetItem* it) {
    ++rows;
    if (it->isExpanded())
      for (int i = 0; i < it->childCount(); ++i) count(it->child(i));
  };
  for (int i = 0; i < myTree->topLevelItemCount(); ++i) count(myTree->topLevelItem(i));
  const int rowH = myTree->topLevelItemCount() ? std::max(24, myTree->sizeHintForRow(0)) : 24;
  return head + rows * rowH + 6;
}

QTreeWidgetItem* Browser::group(const QString& name, const QString& icon) {
  auto* g = new QTreeWidgetItem(myTree, QStringList{name});
  g->setIcon(0, icons::get(icon, 16));
  g->setData(0, kType, Group);
  g->setExpanded(true);
  QFont f = g->font(0);
  f.setWeight(QFont::DemiBold);
  g->setFont(0, f);
  return g;
}

void Browser::refresh() {
  // Keep which groups were open.
  QStringList closed;
  for (int i = 0; i < myTree->topLevelItemCount(); ++i)
    if (!myTree->topLevelItem(i)->isExpanded()) closed << myTree->topLevelItem(i)->text(0);
  myTree->clear();
  auto eye = [](QTreeWidgetItem* it, bool on) {
    it->setIcon(1, icons::get(on ? "browser-eye" : "browser-eye-off", 16));
    it->setToolTip(1, on ? "Hide" : "Show");
  };

  auto* origin = new QTreeWidgetItem(myTree, QStringList{"Origin"});
  origin->setIcon(0, icons::get("browser-folder", 16));
  origin->setData(0, kType, Origin);
  eye(origin, myVp->originVisible());

  // The folders the person made: each holds whatever was moved into it.
  QHash<QString, QTreeWidgetItem*> folderOf;
  for (const QString& name : folders()) {
    QTreeWidgetItem* g = group(name, "browser-folder");
    g->setData(0, kType, Folder);
    g->setToolTip(0, "Folder");
    folderOf[name] = g;
  }
  // Where a thing goes: the folder it was moved into, else its own kind's.
  auto home = [&](const QString& key, QTreeWidgetItem* usual) {
    return folderOf.value(QString::fromStdString(myDoc.prop(("tree.in." + key).toStdString())), usual);
  };
  // A body's chip: a small square of its own colour.
  auto chip = [&](fc::FeatureId id) {
    QColor c(QString::fromStdString(myDoc.prop("color." + std::to_string(id))));
    if (!c.isValid()) c = theme::shape();
    QPixmap pm(16, 16);
    pm.fill(Qt::transparent);
    QPainter g(&pm);
    g.setRenderHint(QPainter::Antialiasing, true);
    g.setPen(QPen(QColor(theme::kBorderHi), 1));
    g.setBrush(c);
    g.drawRoundedRect(QRectF(2.5, 2.5, 11, 11), 3, 3);
    return QIcon(pm);
  };

  const auto bodies = myDoc.bodies();
  if (!bodies.empty()) {
    QTreeWidgetItem* g = group(QString("Bodies (%1)").arg(bodies.size()), "browser-folder");
    for (const auto& b : bodies) {
      auto* it = new QTreeWidgetItem(home(QString("b%1").arg(b.id), g), QStringList{QString::fromStdString(b.name)});
      it->setIcon(0, chip(b.id));
      {
        // The same colour, for a scene that draws the chip itself.
        QColor c(QString::fromStdString(myDoc.prop("color." + std::to_string(b.id))));
        it->setData(0, kChip, (c.isValid() ? c : theme::shape()).name());
      }
      it->setData(0, kType, Body);
      it->setData(0, kId, qulonglong(b.id));
      it->setToolTip(0, "Double-click to rename");
      eye(it, myVp->bodyVisible(b.id));
    }
  }

  // Parts, each with its bodies under it, and the fits between them: what is
  // off, and what a fit has to say ("lost"), beside its name.
  {
    const QString dot = QString::fromUtf8(" · ");
    auto said = [](const std::string& note) {
      return note == "Reference lost" ? QString("lost") : note == "Part is off" ? QString("part off")
           : note == "Does not fit" ? QString("no fit") : note == "A body is gone" ? QString("body gone")
           : QString::fromStdString(note).toLower();
    };
    const auto parts = myDoc.parts();
    if (!parts.empty()) {
      QTreeWidgetItem* g = group(QString("Parts (%1)").arg(parts.size()), "browser-folder");
      for (const auto& p : parts) {
        const QString state = !p.on ? dot + "off" : !p.note.empty() ? dot + said(p.note) : QString();
        auto* it = new QTreeWidgetItem(g, QStringList{QString::fromStdString(p.name) + state});
        it->setIcon(0, icons::get("Part", 16));
        it->setData(0, kType, Part);
        it->setData(0, kId, qulonglong(p.id));
        it->setToolTip(0, "Double-click: edit");
        for (fc::FeatureId b : p.bodies)
          for (const auto& body : bodies) {
            if (body.id != b) continue;
            auto* child = new QTreeWidgetItem(it, QStringList{QString::fromStdString(body.name)});
            child->setIcon(0, chip(b));
            QColor c(QString::fromStdString(myDoc.prop("color." + std::to_string(b))));
            child->setData(0, kChip, (c.isValid() ? c : theme::shape()).name());
            child->setData(0, kType, Body);
            child->setData(0, kId, qulonglong(b));
            eye(child, myVp->bodyVisible(b));
          }
        it->setExpanded(true);
      }
    }
    const auto fits = myDoc.fits();
    if (!fits.empty()) {
      QTreeWidgetItem* g = group(QString("Fits (%1)").arg(fits.size()), "browser-folder");
      for (const auto& f : fits) {
        const QString state = !f.on ? dot + "off" : !f.note.empty() ? dot + said(f.note) : QString();
        auto* it = new QTreeWidgetItem(g, QStringList{QString::fromStdString(f.name) + state});
        it->setIcon(0, icons::get("Part Fit", 16));
        it->setData(0, kType, Fit);
        it->setData(0, kId, qulonglong(f.id));
        it->setToolTip(0, "Double-click: edit");
      }
    }
  }

  QTreeWidgetItem* sketches = nullptr;
  for (const auto& f : myDoc.features()) {
    if (f.kind != fc::FeatureKind::Sketch) continue;
    if (!sketches) sketches = group("Sketches", "browser-folder");
    auto* it = new QTreeWidgetItem(home(QString("s%1").arg(f.id), sketches), QStringList{QString::fromStdString(f.name)});
    it->setIcon(0, icons::get("browser-sketch", 16));
    it->setData(0, kType, Sketch);
    it->setData(0, kId, qulonglong(f.id));
    it->setToolTip(0, "Double-click: edit\nF2: rename");
    eye(it, myVp->sketchVisible(f.id));
  }

  if (!myDoc.datums().empty()) {
    QTreeWidgetItem* g = group("Construction", "browser-folder");
    g->setData(0, kType, Datums);
    eye(g, myVp->datumsVisible());
    for (const auto& d : myDoc.datums()) {
      auto* it = new QTreeWidgetItem(g, QStringList{QString::fromStdString(d.name)});
      it->setIcon(0, icons::get(d.kind == fc::Datum::Kind::Plane ? "Offset Plane"
                                : d.kind == fc::Datum::Kind::Axis ? "Axis Through Two Points"
                                                                   : "Point at Vertex", 16));
      it->setData(0, kType, Datum);
      it->setData(0, kId, qulonglong(d.id));
      it->setToolTip(0, "Double-click to rename");
    }
  }
  for (int i = 0; i < myTree->topLevelItemCount(); ++i)
    if (closed.contains(myTree->topLevelItem(i)->text(0))) myTree->topLevelItem(i)->setExpanded(false);
  emit resized();
}

void Browser::toggle(QTreeWidgetItem* it) {
  const int type = it->data(0, kType).toInt();
  const fc::FeatureId id = fc::FeatureId(it->data(0, kId).toULongLong());
  switch (type) {
    case Origin: myVp->setOriginVisible(!myVp->originVisible()); break;
    case Body:   myVp->setBodyVisible(id, !myVp->bodyVisible(id)); break;
    case Sketch: myVp->setSketchVisible(id, !myVp->sketchVisible(id)); break;
    case Datums: myVp->setDatumsVisible(!myVp->datumsVisible()); break;
    default: return;
  }
  refresh();
}

void Browser::onClicked(QTreeWidgetItem* it, int column) {
  if (!it) return;
  if (column == 1) { toggle(it); return; }
  if (it->data(0, kType).toInt() == Body) emit bodyPicked(fc::FeatureId(it->data(0, kId).toULongLong()));
  else if (it->data(0, kType).toInt() == Part) emit partPicked(fc::FeatureId(it->data(0, kId).toULongLong()));
  else if (it->data(0, kType).toInt() == Fit) emit fitPicked(fc::FeatureId(it->data(0, kId).toULongLong()));
}

QStringList Browser::folders() const {
  QStringList out;
  for (const QString& f : QString::fromStdString(myDoc.prop("tree.folders")).split(';', Qt::SkipEmptyParts))
    out << QString::fromUtf8(QByteArray::fromPercentEncoding(f.toUtf8()));
  return out;
}

void Browser::setFolders(const QStringList& names) {
  QStringList enc;
  for (const QString& n : names) enc << QString::fromUtf8(n.toUtf8().toPercentEncoding());
  myDoc.setProp("tree.folders", enc.join(';').toStdString());
}

QString Browser::newFolder() {
  bool ok = false;
  const QString n = QInputDialog::getText(this, "New folder", "Name:", QLineEdit::Normal, "Folder", &ok).trimmed();
  if (!ok || n.isEmpty()) return QString();
  QStringList all = folders();
  if (all.contains(n) || n.startsWith("Bodies") || n == "Sketches" || n == "Construction" || n == "Origin") {
    emit message("There is already something called " + n + " in the tree.");
    return QString();
  }
  all << n;
  myDoc.transact("new folder", [&] { setFolders(all); });
  refresh();
  return n;
}

// Give the thing on this row another name: a body, a sketch, a plane, axis
// or point, or a folder.
void Browser::rename(QTreeWidgetItem* it) {
  if (!it) return;
  const int type = it->data(0, kType).toInt();
  const fc::FeatureId id = fc::FeatureId(it->data(0, kId).toULongLong());
  if (type != Body && type != Sketch && type != Datum && type != Folder) return;
  const QString was = it->text(0);
  bool ok = false;
  const QString n = QInputDialog::getText(this, "Rename", "Name:", QLineEdit::Normal, was, &ok).trimmed();
  if (!ok || n.isEmpty() || n == was) return;
  if (type == Folder) {
    QStringList all = folders();
    if (all.contains(n)) { emit message("There is already a folder called " + n + "."); return; }
    all.replace(all.indexOf(was), n);
    myDoc.transact("rename folder", [&] {
      setFolders(all);
      for (const auto& b : myDoc.bodies()) {
        const std::string k = "tree.in.b" + std::to_string(b.id);
        if (myDoc.prop(k) == was.toStdString()) myDoc.setProp(k, n.toStdString());
      }
      for (const auto& f : myDoc.features()) {
        const std::string k = "tree.in.s" + std::to_string(f.id);
        if (myDoc.prop(k) == was.toStdString()) myDoc.setProp(k, n.toStdString());
      }
    });
  } else if (type == Body) {
    myDoc.transact("rename body", [&] { myDoc.setBodyName(id, n.toStdString()); });
  } else {
    myDoc.transact("rename", [&] { myDoc.renameFeature(id, n.toStdString()); });
  }
  emit renamed();
  refresh();
}

void Browser::onMenu(const QPoint& at) {
  QTreeWidgetItem* it = myTree->itemAt(at);
  if (!it) {
    // On the empty part of the card: a folder can still be made.
    QMenu menu(this);
    menu.addAction("New Folder...", this, [this] { newFolder(); });
    menu.exec(myTree->viewport()->mapToGlobal(at));
    return;
  }
  const int type = it->data(0, kType).toInt();
  const fc::FeatureId id = fc::FeatureId(it->data(0, kId).toULongLong());
  QMenu menu(this);
  if (type == Sketch) menu.addAction("Edit Sketch", this, [this, id] { emit editSketch(id); });
  // Everything that has a name of its own can be given another.
  if (type == Body || type == Sketch || type == Datum || type == Folder)
    menu.addAction("Rename...", this, [this, it] { rename(it); });
  if (type == Body || type == Sketch) {
    // Into one of the folders, or back out to where its kind lives.
    const QString key = QString(type == Body ? "b%1" : "s%1").arg(id);
    const QString in = QString::fromStdString(myDoc.prop(("tree.in." + key).toStdString()));
    auto* move = menu.addMenu("Move to");
    auto put = [this, key](const QString& folder) {
      myDoc.transact("move in the tree", [&] { myDoc.setProp(("tree.in." + key).toStdString(), folder.toStdString()); });
      refresh();
    };
    for (const QString& f : folders())
      if (f != in) move->addAction(f, this, [put, f] { put(f); });
    if (!in.isEmpty()) move->addAction(type == Body ? "Bodies" : "Sketches", this, [put] { put(QString()); });
    move->addSeparator();
    move->addAction("New Folder...", this, [this, put] {
      const QString made = newFolder();
      if (!made.isEmpty()) put(made);
    });
  }
  if (type == Folder)
    menu.addAction("Remove Folder", this, [this, it] {
      // What is in it goes back to where its kind lives; nothing is deleted.
      const QString name = it->text(0);
      QStringList all = folders();
      all.removeAll(name);
      myDoc.transact("remove folder", [&] {
        setFolders(all);
        for (const auto& b : myDoc.bodies()) {
          const std::string k = "tree.in.b" + std::to_string(b.id);
          if (myDoc.prop(k) == name.toStdString()) myDoc.setProp(k, "");
        }
        for (const auto& f : myDoc.features()) {
          const std::string k = "tree.in.s" + std::to_string(f.id);
          if (myDoc.prop(k) == name.toStdString()) myDoc.setProp(k, "");
        }
      });
      refresh();
    });
  menu.addAction("New Folder...", this, [this] { newFolder(); });
  if (type == Origin || type == Body || type == Sketch || type == Datums)
    menu.addAction(it->icon(1).cacheKey() == icons::get("browser-eye", 16).cacheKey() ? "Hide" : "Show",
                   this, [this, it] { toggle(it); });
  if (!menu.isEmpty()) menu.exec(myTree->viewport()->mapToGlobal(at));
}

QTreeWidgetItem* Browser::item(const QString& text) const {
  const auto found = myTree->findItems(text, Qt::MatchExactly | Qt::MatchRecursive, 0);
  return found.isEmpty() ? nullptr : found.front();
}

bool Browser::rowVisible(const QString& text) const {
  QTreeWidgetItem* it = item(text);
  if (!it) return false;
  const int type = it->data(0, kType).toInt();
  const fc::FeatureId id = fc::FeatureId(it->data(0, kId).toULongLong());
  if (type == Origin) return myVp->originVisible();
  if (type == Body) return myVp->bodyVisible(id);
  if (type == Sketch) return myVp->sketchVisible(id);
  return true;
}

void Browser::clickEye(const QString& text) {
  if (QTreeWidgetItem* it = item(text)) toggle(it);
}

int Browser::bodyCount() const { return int(myDoc.bodies().size()); }

// ---------------------------------------------------------------------------

void Browser::setFaced(bool on) {
  myFaced = on;
  static_cast<FoldTree*>(myTree)->faced = on;
  myHead->update();
  myTree->viewport()->update();
}

// The row at the top is a plain button: while a scene draws the card it is
// not painted, and being asked to paint is the news that it changed (its
// text, the cursor coming over it, a press).
bool Browser::eventFilter(QObject* o, QEvent* e) {
  if (myFaced && o == myHead) switch (e->type()) {
    case QEvent::Paint:
      emit painted();
      return true;
    case QEvent::Enter: case QEvent::Leave:
      myHead->update();
      break;
    default: break;
  }
  return QWidget::eventFilter(o, e);
}

QString Browser::picture(const QIcon& icon) const {
  if (icon.isNull()) return QString();
  QString& have = myPictures[icon.cacheKey()];
  if (have.isEmpty())
    have = qml::keepPixmap(QString("tree%1").arg(icon.cacheKey()), icon.pixmap(QSize(16, 16), devicePixelRatioF()));
  return have;
}

// Everything the card shows, by the names qml/ContentsTree.qml knows it by:
// the top row, and each row of the tree that is on show, placed as the tree
// has it (rows within the tree's viewport, the viewport within the card).
void Browser::describe(QVariantMap& m) const {
  const auto* tree = static_cast<const FoldTree*>(myTree);
  m["head"] = QVariantMap{{"x", myHead->x()}, {"y", myHead->y()}, {"w", myHead->width()},
                          {"h", myHead->height()}, {"text", myTitle}};
  // 1 under the mouse, 2 down, 4 folded away
  m["headState"] = (myHead->underMouse() ? 1 : 0) | (myHead->isDown() ? 2 : 0) | (myCollapsed ? 4 : 0);
  m["fontPx"] = QFontInfo(myTree->font()).pixelSize();     // the size the tree's own text is

  QVariantList rows, states;
  QRect clip;
  QVariantMap scroll{{"x", 0}, {"y", 0}, {"w", 0}, {"h", 0}, {"at", 0}, {"len", 0}};
  if (!myCollapsed && !myTree->isHidden()) {
    const QWidget* port = myTree->viewport();
    clip = QRect(port->mapTo(this, QPoint(0, 0)), port->size());
    const QTreeWidgetItem* hot = tree->hovering ? myTree->itemAt(tree->hoverAt) : nullptr;
    std::function<void(QTreeWidgetItem*)> add = [&](QTreeWidgetItem* it) {
      const QRect name = tree->cell(it, 0), eye = tree->cell(it, 1);
      if (name.bottom() >= 0 && name.top() < port->height()) {
        const QString chip = it->data(0, kChip).toString();
        rows << QVariantMap{{"y", name.y()}, {"h", name.height()}, {"w", port->width()},
                            {"at", name.x()}, {"eyeX", eye.x()}, {"eyeW", eye.width()},
                            {"text", it->text(0)}, {"bold", it->font(0).weight() >= QFont::DemiBold},
                            {"chip", chip}, {"icon", chip.isEmpty() ? picture(it->icon(0)) : QString()},
                            {"eye", picture(it->icon(1))},
                            {"fold", it->childCount() == 0 ? 0 : it->isExpanded() ? 2 : 1}};
        states << ((it == hot ? 1 : 0) | (it->isSelected() ? 2 : 0));
      }
      if (it->isExpanded())
        for (int i = 0; i < it->childCount(); ++i) add(it->child(i));
    };
    for (int i = 0; i < myTree->topLevelItemCount(); ++i) add(myTree->topLevelItem(i));

    // The tree scrolls when the window is too short for it.
    const QScrollBar* bar = myTree->verticalScrollBar();
    const int span = bar->maximum() - bar->minimum() + bar->pageStep();
    if (bar->isVisibleTo(this) && bar->maximum() > bar->minimum() && span > 0) {
      const QPoint at = bar->mapTo(this, QPoint(0, 0));
      const int len = std::max(18, bar->height() * bar->pageStep() / span);
      scroll = QVariantMap{{"x", at.x()}, {"y", at.y()}, {"w", bar->width()}, {"h", bar->height()},
                           {"at", (bar->height() - len) * (bar->value() - bar->minimum()) / (bar->maximum() - bar->minimum())},
                           {"len", len}};
    }
  }
  m["clipX"] = clip.x(); m["clipY"] = clip.y();
  m["clipW"] = clip.width(); m["clipH"] = clip.height();
  m["rows"] = rows;
  m["states"] = states;
  m["scroll"] = scroll;
}

BrowserFace::BrowserFace(Browser* browser)
    : QmlCard("ContentsTree.qml", browser->parentWidget()), myBrowser(browser) {
  // Looked at, not touched: every press, hover and wheel turn goes to the
  // widgets underneath.
  setAttribute(Qt::WA_TransparentForMouseEvents, true);
  if (!rootObject()) return;         // the scene did not load: the widgets draw themselves
  myTimer = new QTimer(this);
  myTimer->setSingleShot(true);
  myTimer->setInterval(0);
  connect(myTimer, &QTimer::timeout, this, [this] { place(); refresh(); });
  browser->installEventFilter(this);
  connect(browser, &Browser::painted, this, &BrowserFace::refresh);
  // A colour the scenes' common theme does not carry.
  theme::follow(this, [this] { set("borderHi", QString(theme::kBorderHi)); });
  // The scene casts the card's shadow: the widget's own would lie under it.
  browser->setGraphicsEffect(nullptr);
  browser->setFaced(true);
  place();
  refresh();
}

bool BrowserFace::eventFilter(QObject* o, QEvent* e) {
  if (o == myBrowser) switch (e->type()) {
    case QEvent::Move: case QEvent::Resize: case QEvent::Show: case QEvent::Hide:
      place();
      later();
      break;
    case QEvent::LayoutRequest:
      later();
      break;
    default: break;
  }
  return QmlCard::eventFilter(o, e);
}

void BrowserFace::later() {
  if (myTimer && !myTimer->isActive()) myTimer->start();
}

// Over the card: the sheet exactly on it, the shadow's margin round it.
void BrowserFace::place() {
  if (!rootObject() || !myBrowser) return;
  const int pad = get("pad").toInt();
  set("sheetWidth", myBrowser->width());
  set("sheetHeight", myBrowser->height());
  move(myBrowser->x() - pad, myBrowser->y() - (pad - 4));
  setVisible(!myBrowser->isHidden());
}

// A widget of the card is being painted: whatever it would have drawn
// differently is handed to the scene now, so a picture taken of the window
// this moment shows the card as it is.
void BrowserFace::refresh() {
  if (!rootObject() || !myBrowser) return;
  QVariantMap now;
  myBrowser->describe(now);
  // The states before the rows they belong to: a row made for a new item
  // reads its own at once.
  if (now.value("states") != myShown.value("states")) set("states", now.value("states"));
  for (auto it = now.constBegin(); it != now.constEnd(); ++it)
    if (!myShown.contains(it.key()) || myShown.value(it.key()) != it.value())
      set(it.key().toLatin1().constData(), it.value());
  myShown = now;
}
