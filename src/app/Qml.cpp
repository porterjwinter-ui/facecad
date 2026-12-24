#include "Qml.hpp"

#include "Theme.hpp"

#include <QAbstractButton>
#include <QAbstractScrollArea>
#include <QAbstractSlider>
#include <QAbstractSpinBox>
#include <QCheckBox>
#include <QComboBox>
#include <QCoreApplication>
#include <QCursor>
#include <QEvent>
#include <QFontInfo>
#include <QGuiApplication>
#include <QHash>
#include <QLabel>
#include <QLineEdit>
#include <QPainter>
#include <QPushButton>
#include <QRadioButton>
#include <QTextDocument>
#include <QTreeWidget>
#include <QQmlContext>
#include <QQmlEngine>
#include <QQmlPropertyMap>
#include <QQuickImageProvider>
#include <QSurfaceFormat>
#include <QQuickItem>
#include <QQuickWindow>

#include <algorithm>
#include <cmath>

namespace {

QHash<QString, QPixmap>& pictures() { static QHash<QString, QPixmap> p; return p; }

// What a sheet casts on the canvas: soft, a little below it, and nothing under
// the sheet itself -- a face's sheet has holes, and a shadow under it would
// show through them. For a sheet `inset` each way from its corners and 8 more
// across, with `pad` round it, standing 4 higher than the middle as the
// scenes' cards do; the scene keeps the corners and stretches the sides
// (qml/Shadow.qml). Painted, not blurred by the scene: it is there in the
// first frame, and costs nothing after it. On the dark canvas a shadow has
// little to darken, so there it is black, heavier and a little wider.
QPixmap castShadow(int pad, int radius, int inset, bool dark) {
  const int core = 2 * inset + 8;
  const int side = core + 2 * pad;
  QImage img(side, side, QImage::Format_ARGB32_Premultiplied);
  img.fill(Qt::transparent);
  const double drop = dark ? 7 : 6, soft = dark ? 11 : 9, most = dark ? 0.66 : 0.20;
  const QRectF sheet(pad, pad - 4, core, core);
  const QRectF cast = sheet.translated(0, drop);
  QPainter p(&img);
  p.setRenderHint(QPainter::Antialiasing, true);
  p.setPen(Qt::NoPen);
  // From the outside in, each ring over the last: as dark as a blurred edge
  // is at that distance from it.
  p.setCompositionMode(QPainter::CompositionMode_Source);
  for (int d = pad + 12; d >= -8; --d) {
    QColor ink = dark ? QColor(0, 0, 0) : QColor(0x16, 0x20, 0x2b);
    ink.setAlphaF(float(most * 0.5 * std::erfc(d / (soft * M_SQRT2))));
    p.setBrush(ink);
    const double r = std::max(0.0, radius + double(d));
    p.drawRoundedRect(cast.adjusted(-d, -d, d, d), r, r);
  }
  p.setCompositionMode(QPainter::CompositionMode_Clear);
  p.setBrush(Qt::black);
  p.drawRoundedRect(sheet.adjusted(0.5, 0.5, -0.5, -0.5), radius, radius);
  p.end();
  // It ends in nothing at the edge of its room, however heavy it is: the last
  // few pixels fade out, so no edge of the picture is ever seen on the canvas.
  const int fade = 6;
  for (int y = 0; y < side; ++y) {
    QRgb* row = reinterpret_cast<QRgb*>(img.scanLine(y));
    for (int x = 0; x < side; ++x) {
      const int edge = std::min({x, y, side - 1 - x, side - 1 - y});
      if (edge >= fade) continue;
      const int k = edge * 255 / fade;
      const QRgb c = row[x];
      row[x] = qRgba(qRed(c) * k / 255, qGreen(c) * k / 255, qBlue(c) * k / 255, qAlpha(c) * k / 255);
    }
  }
  return QPixmap::fromImage(img);
}

class Pictures : public QQuickImageProvider {
public:
  Pictures() : QQuickImageProvider(QQuickImageProvider::Pixmap) {}
  QPixmap requestPixmap(const QString& id, QSize* size, const QSize&) override {
    const QString key = id.section('?', 0, 0);
    if (key.startsWith("shadow-") && !pictures().contains(key)) {
      const QStringList part = key.split('-');
      if (part.size() == 5)
        pictures().insert(key, castShadow(std::clamp(part[1].toInt(), 0, 64), std::clamp(part[2].toInt(), 0, 64),
                                          std::clamp(part[3].toInt(), 1, 64), part[4] == "d"));
    }
    const QPixmap p = pictures().value(key);
    if (size) *size = p.size();
    return p;
  }
};

void fillTheme(QQmlPropertyMap* t) {
  t->insert("surface", QString(theme::kSurface));
  t->insert("base", QString(theme::kBase));
  t->insert("field", QString(theme::kField));
  t->insert("sunken", QString(theme::kSunken));
  t->insert("line", QString(theme::kLine));
  t->insert("border", QString(theme::kBorder));
  t->insert("hover", QString(theme::kHover));
  t->insert("pressed", QString(theme::kPressed));
  t->insert("active", QString(theme::kActive));
  t->insert("text", QString(theme::kText));
  t->insert("textDim", QString(theme::kTextDim));
  t->insert("textFaint", QString(theme::kTextFaint));
  t->insert("accent", QString(theme::kAccent));
  t->insert("accentHi", QString(theme::kAccentHi));
  t->insert("create", QString(theme::kCreate));
  t->insert("error", QString(theme::kError));
  t->insert("dark", theme::dark());
}

}  // namespace

namespace qml {

void prepare() {
  QCoreApplication::setAttribute(Qt::AA_ShareOpenGLContexts, true);
  QQuickWindow::setGraphicsApi(QSGRendererInterface::OpenGL);
}

QQmlEngine* engine() {
  static QQmlEngine* e = nullptr;
  if (!e) {
    e = new QQmlEngine(qApp);
    e->addImageProvider("icons", new Pictures);
    auto* t = new QQmlPropertyMap(e);
    fillTheme(t);
    // The colours of the moment: written again when the mode changes.
    theme::follow(t, [t] { fillTheme(t); });
    e->rootContext()->setContextProperty("theme", t);
  }
  return e;
}

QString keepPixmap(const QString& key, const QPixmap& pixmap) {
  static int rev = 0;
  pictures().insert(key, pixmap);
  // A new source each time, so a scene asks again for a picture that changed.
  return QString("image://icons/%1?%2").arg(key).arg(++rev);
}

}  // namespace qml

QmlCard::QmlCard(const QString& file, QWidget* parent) : QQuickWidget(qml::engine(), parent) {
  QSurfaceFormat smooth = format();
  smooth.setSamples(4);
  setFormat(smooth);
  // See-through outside its sheet, over the canvas (which is OpenGL too).
  setAttribute(Qt::WA_AlwaysStackOnTop, true);
  setAttribute(Qt::WA_TranslucentBackground, true);
  setClearColor(Qt::transparent);
  setResizeMode(QQuickWidget::SizeViewToRootObject);
  setFocusPolicy(Qt::NoFocus);
  setSource(QUrl("qrc:/qml/" + file));
  if (status() == QQuickWidget::Error)
    for (const auto& err : errors()) qWarning("%s", qPrintable(err.toString()));
  hide();
}

void QmlCard::set(const char* property, const QVariant& value) {
  if (QQuickItem* r = rootObject()) r->setProperty(property, value);
}

QVariant QmlCard::get(const char* property) const {
  const QQuickItem* r = rootObject();
  return r ? r->property(property) : QVariant();
}

// ----------------------------------------------------------------- face::Paint

namespace face {

QRect Paint::of(const QWidget* w) const {
  return w == card ? QRect(QPoint(0, 0), w->size()) : QRect(w->mapTo(card, QPoint(0, 0)), w->size());
}

void Paint::box(const QRectF& r, double radius, const QString& fill, const QString& line, double lineWidth,
                double opacity) {
  boxes << QVariantMap{{"x", r.x()}, {"y", r.y()}, {"w", r.width()}, {"h", r.height()}, {"r", radius},
                       {"fill", fill.isEmpty() ? QString("transparent") : fill},
                       {"line", line.isEmpty() ? QString("transparent") : line},
                       {"lw", line.isEmpty() ? 0.0 : lineWidth}, {"o", opacity}};
}

void Paint::text(const QRectF& r, const QString& text, const QString& ink, int px, int weight,
                 Qt::Alignment align, int flags, const QString& family) {
  if (text.isEmpty()) return;
  texts << QVariantMap{{"x", r.x()}, {"y", r.y()}, {"w", r.width()}, {"h", r.height()},
                       {"text", text}, {"ink", ink}, {"px", px}, {"weight", weight},
                       {"ha", (align & Qt::AlignHCenter) ? 1 : (align & Qt::AlignRight) ? 2 : 0},
                       {"va", (align & Qt::AlignTop) ? 0 : (align & Qt::AlignBottom) ? 2 : 1},
                       {"wrap", (flags & Wrap) != 0}, {"rich", (flags & Rich) != 0},
                       {"elide", (flags & Elide) != 0},
                       {"family", !family.isEmpty() ? family
                                  : (flags & Mono) ? QString("IBM Plex Mono") : QGuiApplication::font().family()}};
}

void Paint::image(const QRectF& r, const QString& source, double opacity) {
  if (source.isEmpty()) return;
  images << QVariantMap{{"x", r.x()}, {"y", r.y()}, {"w", r.width()}, {"h", r.height()},
                        {"source", source}, {"o", opacity}};
}

void Paint::hole(const QRect& r) {
  holes << QVariantMap{{"x", r.x()}, {"y", r.y()}, {"w", r.width()}, {"h", r.height()}};
}

QString Paint::picture(const QObject* owner, const QPixmap& pixmap) {
  if (pixmap.isNull()) return QString();
  struct Kept { qint64 of = -1; QString source; };
  static QHash<const QObject*, Kept> kept;
  Kept& k = kept[owner];
  if (k.of != pixmap.cacheKey()) {
    if (k.of == -1) QObject::connect(owner, &QObject::destroyed, qApp, [owner] { kept.remove(owner); });
    k.of = pixmap.cacheKey();
    k.source = qml::keepPixmap(QString("face%1").arg(quintptr(owner)), pixmap);
  }
  return k.source;
}

QString Paint::picture(const QIcon& icon, int size, const QString& tint) {
  if (icon.isNull()) return QString();
  static QHash<QString, QString> kept;
  const QString key = QString("icon%1x%2%3%4").arg(icon.cacheKey()).arg(size).arg(QString(theme::dark() ? "d" : "l"), tint);
  QString& have = kept[key];
  if (have.isEmpty()) {
    QPixmap pm = icon.pixmap(QSize(size, size), card ? card->devicePixelRatioF() : 1.0);
    if (!tint.isEmpty() && !pm.isNull()) {
      QPainter t(&pm);
      t.setCompositionMode(QPainter::CompositionMode_SourceIn);
      t.fillRect(pm.rect(), QColor(tint));
    }
    have = qml::keepPixmap(QString(key).remove('#'), pm);
  }
  return have;
}

void Paint::label(const QLabel* l) {
  const QRect at = of(l);
  const QRect in = l->contentsRect().translated(at.topLeft()).adjusted(l->margin(), l->margin(), -l->margin(), -l->margin());
  const QPixmap pm = l->pixmap();
  if (!pm.isNull()) {
    const QSizeF s = pm.deviceIndependentSize();
    image(QRectF(in.x() + std::round((in.width() - s.width()) / 2), in.y() + std::round((in.height() - s.height()) / 2),
                 s.width(), s.height()),
          picture(l, pm));
    return;
  }
  const QString t = l->text();
  if (t.isEmpty()) return;
  const QFont f = l->font();
  const bool rich = l->textFormat() == Qt::RichText || (l->textFormat() == Qt::AutoText && Qt::mightBeRichText(t));
  // One too long for the room it has ends in dots, as the widget would cut it.
  const bool cut = !rich && !l->wordWrap() && l->width() < l->sizeHint().width() - 2;
  text(in, t, l->palette().color(l->foregroundRole()).name(), QFontInfo(f).pixelSize(), int(f.weight()),
       l->alignment(), (l->wordWrap() ? Wrap : 0) | (rich ? Rich : 0) | (cut ? Elide : 0), QFontInfo(f).family());
}

// A button of a card: outlined on the sheet, washed under the mouse, sunk
// while down; the one Enter presses is filled with the accent; one that is on
// is a pale wash inside an accent outline; a flat one is its words alone.
void Paint::button(const QAbstractButton* b) {
  const QRect at = of(b);
  const auto* push = qobject_cast<const QPushButton*>(b);
  const bool able = b->isEnabled();
  const bool hovered = able && b->underMouse(), down = b->isDown(), on = b->isChecked();
  const bool first = (push && push->isDefault()) || b->property("first").toBool();
  const QFont f = b->font();
  QString ink = able ? theme::kText : theme::kTextFaint;
  int weight = int(f.weight());
  if (push && push->isFlat()) {
    ink = hovered ? theme::kText : theme::kTextDim;
  } else if (first && able) {
    const QColor fill(theme::kAccentDim);
    box(at, 10, (down ? fill.darker(125) : hovered ? fill.lighter(112) : fill).name());
    ink = theme::kTextOnAcc;
    weight = 600;
  } else {
    box(at, 10, down ? theme::kPressed : on ? theme::kActive : hovered ? theme::kHover : theme::kSurface,
        on ? theme::kAccent : theme::kBorder, on ? 2 : 1);
  }
  const QString words = QString(b->text()).remove('&');
  if (words.isEmpty() && !b->icon().isNull())
    image(QRectF(at.x() + (at.width() - 18) / 2, at.y() + (at.height() - 18) / 2, 18, 18), picture(b->icon(), 18));
  else
    text(at, words, ink, QFontInfo(f).pixelSize(), weight, Qt::AlignCenter);
}

// A plain list: each row a rounded bar, washed under the mouse and a pale
// accent when it is the one marked; its picture, its name, and whatever its
// second column says at the right.
void Paint::rows(const QTreeWidget* list) {
  const QWidget* port = list->viewport();
  const QRect within = of(port);
  const QTreeWidgetItem* hot = port->underMouse() ? list->itemAt(port->mapFromGlobal(QCursor::pos())) : nullptr;
  const int px = QFontInfo(list->font()).pixelSize();
  for (int i = 0; i < list->topLevelItemCount(); ++i) {
    const QTreeWidgetItem* it = list->topLevelItem(i);
    const QRect r = list->visualItemRect(it).translated(within.topLeft());
    if (!r.isValid() || !within.contains(r.center())) continue;
    if (it == list->currentItem()) box(r, 8, theme::kActive);
    else if (it == hot) box(r, 8, theme::kHover);
    int x = r.x() + 8;
    if (!it->icon(0).isNull()) {
      image(QRectF(x, r.y() + (r.height() - 18) / 2, 18, 18), picture(it->icon(0), 18));
      x += 26;
    }
    auto ink = [&](int column) {
      const QBrush b = it->foreground(column);
      return b.style() == Qt::NoBrush ? QString(theme::kText) : b.color().name();
    };
    text(QRectF(x, r.y(), r.right() - 8 - x, r.height()), it->text(0), ink(0), px, 400,
         Qt::AlignLeft | Qt::AlignVCenter, Elide);
    if (list->columnCount() > 1)
      text(QRectF(x, r.y(), r.right() - 8 - x, r.height()), it->text(1), ink(1), px, 400,
           Qt::AlignRight | Qt::AlignVCenter);
  }
}

}  // namespace face

// ------------------------------------------------------------------- SheetFace

SheetFace::SheetFace(QWidget* card, int radius, Draw draw, bool flat)
    : QmlCard("Face.qml", card->parentWidget()), myCard(card), myDraw(std::move(draw)), myRadius(radius), myFlat(flat) {
  // Looked at, not touched: every press, hover and wheel turn goes to the
  // widgets underneath.
  setAttribute(Qt::WA_TransparentForMouseEvents, true);
  if (!rootObject()) return;         // the scene did not load: the widgets draw themselves
  myLoaded = true;
  set("flat", flat);
  // The scene casts the card's shadow: one of the widget's own would lie
  // under it. (And says so, for whoever would give it one.)
  card->setProperty("faced", true);
  card->setGraphicsEffect(nullptr);
  card->installEventFilter(this);
  connect(card, &QObject::destroyed, this, &QObject::deleteLater);
  // The colours are handed to the scene as they are now.
  theme::follow(this, [this] { later(); });
  place();
  refresh();
}

bool SheetFace::eventFilter(QObject* o, QEvent* e) {
  switch (e->type()) {
    case QEvent::Move: case QEvent::Resize: case QEvent::Show: case QEvent::Hide:
      if (o == myCard) place();
      later();
      break;
    case QEvent::Enter: case QEvent::Leave: case QEvent::LayoutRequest: case QEvent::ChildAdded:
    case QEvent::MouseButtonPress: case QEvent::MouseButtonRelease:
    case QEvent::FocusIn: case QEvent::FocusOut: case QEvent::EnabledChange:
      later();
      break;
    case QEvent::ZOrderChange:
      if (o == myCard) raise();
      break;
    case QEvent::Paint:
      // A widget of the card is being painted: whatever it would have drawn
      // differently is handed to the scene now, so a picture taken of the
      // window this moment shows the card as it is.
      refresh(false);
      break;
    default: break;
  }
  return QmlCard::eventFilter(o, e);
}

// Looked over once the events already waiting have been dealt with.
void SheetFace::later() {
  if (!myLoaded || myPending) return;
  myPending = true;
  QMetaObject::invokeMethod(this, [this] { myPending = false; settle(); }, Qt::QueuedConnection);
}

void SheetFace::settle() {
  if (!myCard) return;
  refresh();
  place();
  // A card that has just been shown gets its face here and not as it is
  // shown: by now it has been placed and laid out and the scene told all of
  // it. (For the moment between, the widgets are seen, drawing themselves.)
  if (!myCard->isHidden() && isHidden()) { show(); raise(); }
}

// Over the card: the sheet exactly on it, the shadow's margin round it.
void SheetFace::place() {
  if (!myLoaded || !myCard) return;
  const int pad = get("pad").toInt();
  set("sheetWidth", myCard->width());
  set("sheetHeight", myCard->height());
  move(myCard->x() - pad, myCard->y() - (myFlat ? 0 : pad - 4));
  // The view takes the scene's size by itself, a turn later; taking it now
  // has the scene drawn at that size now.
  resize(myCard->width() + 2 * pad, myCard->height() + 2 * pad);
  if (myCard->isHidden()) hide();
}

void SheetFace::walk(QWidget* within, face::Paint& paint) {
  for (QObject* o : within->children()) {
    auto* w = qobject_cast<QWidget*>(o);
    if (!w || w->isHidden() || w->isWindow()) continue;
    if (myDraw && myDraw(w, paint)) continue;
    if (auto* l = qobject_cast<QLabel*>(w)) {
      // Words that can be selected stay the widget's: the selection is its.
      if (l->textInteractionFlags() & (Qt::TextSelectableByMouse | Qt::TextSelectableByKeyboard | Qt::TextEditable))
        paint.hole(paint.of(l));
      else paint.label(l);
    } else if (qobject_cast<QCheckBox*>(w) || qobject_cast<QRadioButton*>(w)) {
      paint.hole(paint.of(w));
    } else if (auto* b = qobject_cast<QAbstractButton*>(w)) {
      paint.button(b);
    } else if (qobject_cast<QLineEdit*>(w) || qobject_cast<QComboBox*>(w) || qobject_cast<QAbstractSpinBox*>(w) ||
               qobject_cast<QAbstractSlider*>(w) || qobject_cast<QAbstractScrollArea*>(w)) {
      paint.hole(paint.of(w));
    } else {
      walk(w, paint);
    }
  }
}

void SheetFace::refresh(bool looking) {
  if (!myLoaded || !myCard || myCard->isHidden()) return;
  // What is on a card comes and goes: every widget of it is watched, for the
  // mouse over it, a press, and being painted. (Watching one twice is
  // watching it once.)
  if (looking)
    for (QWidget* w : myCard->findChildren<QWidget*>()) w->installEventFilter(this);
  face::Paint paint;
  paint.card = myCard;
  paint.sheet = QVariantMap{{"radius", myRadius}, {"fill", QString(theme::kSurface)},
                            {"line", QString(theme::kLine)}, {"lineWidth", myFlat ? 0 : 1}};
  if (!(myDraw && myDraw(myCard, paint))) walk(myCard, paint);
  QVariantMap now = paint.sheet;
  now["boxes"] = paint.boxes;
  now["images"] = paint.images;
  now["texts"] = paint.texts;
  now["holes"] = paint.holes;
  bool changed = false;
  for (auto it = now.constBegin(); it != now.constEnd(); ++it)
    if (!myShown.contains(it.key()) || myShown.value(it.key()) != it.value()) {
      set(it.key().toLatin1().constData(), it.value());
      changed = true;
    }
  myShown = now;
  // Drawn now, not when the view gets round to it (it puts that off behind
  // everything else that is waiting): the widgets underneath are on screen
  // as they are this moment, and so must their face be -- a field seen
  // through a hole that has not moved with it is cut in half.
  if (changed && isVisible()) grabFramebuffer();
}
