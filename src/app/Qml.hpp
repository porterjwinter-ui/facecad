// The pieces of the window that are drawn with Qt Quick.
//
// The chrome is moving from widgets and style sheets to QML, one piece at a
// time, because QML draws what the design calls for -- soft shadows, clean
// rounded corners, even spacing, movement -- and style sheets only
// approximate it. A piece that has moved is a QmlCard: a small Qt Quick scene
// in a widget, placed over the canvas exactly as the widget cards are, so the
// window that places and fills it does not change. What a scene shows comes
// from C++ as plain properties; what is pressed comes back as a signal.
//
// Every scene sees `theme` (the colours of the moment, changing with the
// mode) and can show an icon as "image://icons/<key>".
#pragma once

#include <QIcon>
#include <QPixmap>
#include <QPointer>
#include <QQuickWidget>
#include <QString>
#include <QVariant>

#include <functional>

class QAbstractButton;
class QLabel;
class QQmlEngine;
class QTreeWidget;

namespace qml {

// One engine for every card: the theme and the icons are set on it once.
QQmlEngine* engine();
// Put a picture where a scene can show it; the source to give its Image.
QString keepPixmap(const QString& key, const QPixmap& pixmap);
// Before the application is made: Qt Quick is to draw with OpenGL, as the
// canvas does, so the two can share a window.
void prepare();

}  // namespace qml

class QmlCard : public QQuickWidget {
  Q_OBJECT
public:
  // `file` is a scene under qrc:/qml/, without the path.
  QmlCard(const QString& file, QWidget* parent);
  void set(const char* property, const QVariant& value);
  QVariant get(const char* property) const;
};

// Every card's shadow is one picture, painted once for each size of corner
// and each mode and shown by qml/Shadow.qml with its corners kept and its
// sides stretched: "image://icons/shadow-<pad>-<radius>-<inset>-<l|d>". It
// is what a sheet casts on the canvas round it and nothing under the sheet.

namespace face {

enum Flag { Mono = 1, Wrap = 2, Rich = 4, Elide = 8 };

// What a face shows of a card, written down a piece at a time: rounded boxes
// under pictures under words, each placed as seen from the card, and the
// holes left over the widgets that are to show through (what is typed into).
struct Paint {
  QWidget*     card = nullptr;
  QVariantList boxes, images, texts, holes;
  QVariantMap  sheet;               // radius, fill, line, lineWidth: the ground itself

  QRect of(const QWidget* w) const;       // where a widget of the card is, on the card
  void box(const QRectF& r, double radius, const QString& fill, const QString& line = QString(),
           double lineWidth = 1, double opacity = 1);
  void text(const QRectF& r, const QString& text, const QString& ink, int px, int weight = 400,
            Qt::Alignment align = Qt::AlignLeft | Qt::AlignVCenter, int flags = 0,
            const QString& family = QString());
  void image(const QRectF& r, const QString& source, double opacity = 1);
  void hole(const QRect& r);
  // As the widget itself would be drawn, in the design's terms.
  void label(const QLabel* l);
  void button(const QAbstractButton* b);
  void rows(const QTreeWidget* list);
  // A picture where the scene can show it: one kept for each owner, made
  // again only when it has changed; an icon's, in the colours of the moment.
  QString picture(const QObject* owner, const QPixmap& pixmap);
  QString picture(const QIcon& icon, int size, const QString& tint = QString());
};

}  // namespace face

// A card drawn with Qt Quick over the widget card it is the face of. The
// widgets stay what they were -- laid out, hovered, clicked, typed into --
// and the scene (qml/Face.qml) lies exactly over them, takes no mouse events,
// and shows the sheet, its shadow and every label and button where it is and
// in the state it is in. What is typed into shows through a hole in the
// sheet. Were the scene not to load, there is no face and the widgets are
// seen drawing themselves.
//
// What is shown is read off the widgets: a label is its words, a button a
// button, a field a hole. `draw` is asked first for the card itself and then
// for each widget on show, and returns true when it has put down whatever
// that one (and all it holds) is to look like.
class SheetFace : public QmlCard {
  Q_OBJECT
public:
  using Draw = std::function<bool(QWidget* widget, face::Paint& paint)>;
  // `flat`: a strip of the window, not a card over the canvas: square, no
  // shadow, no outline.
  SheetFace(QWidget* card, int radius, Draw draw = {}, bool flat = false);
  // Something a drawing of the card would show has changed.
  void later();

protected:
  bool eventFilter(QObject*, QEvent*) override;

private:
  void place();
  void settle();
  void refresh(bool looking = true);
  void walk(QWidget* within, face::Paint& paint);
  QPointer<QWidget> myCard;
  Draw        myDraw;
  int         myRadius = 14;
  bool        myFlat = false;
  bool        myLoaded = false, myPending = false;
  QVariantMap myShown;
};
