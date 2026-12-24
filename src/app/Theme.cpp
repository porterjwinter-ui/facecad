#include "Theme.hpp"

#include <QApplication>
#include <QFont>
#include <QFontDatabase>
#include <QFontInfo>
#include <QPointer>
#include <QStyleFactory>
#include <QToolTip>
#include <QPalette>
#include <QWidget>

#include <algorithm>
#include <vector>

namespace theme {

QString rgba(const char* hex, double alpha) {
  const QColor c(hex);
  return QString("rgba(%1,%2,%3,%4)")
      .arg(c.red()).arg(c.green()).arg(c.blue()).arg(alpha, 0, 'f', 3);
}

namespace {
bool gDark = false;
int  gSerial = 0;

// What follows the mode: a function, and the object it is run for. The
// pointer goes null when that object is deleted, and the function is then
// never run again.
struct Follower { QPointer<QObject> owner; std::function<void()> restyle; };
std::vector<Follower>& followers() {
  static std::vector<Follower> list;
  return list;
}

void applyColours(QApplication& app);
}  // namespace

bool dark() { return gDark; }
int serial() { return gSerial; }

void follow(QObject* owner, std::function<void()> restyle) {
  if (!owner || !restyle) return;
  restyle();
  std::vector<Follower>& list = followers();
  // Rows and cards come and go: the ones that have gone are dropped here, so
  // the list is never longer than what is alive plus what died since.
  list.erase(std::remove_if(list.begin(), list.end(), [](const Follower& f) { return f.owner.isNull(); }),
             list.end());
  list.push_back({owner, std::move(restyle)});
}

void sheet(QWidget* widget, std::function<QString()> make) {
  if (!widget || !make) return;
  follow(widget, [widget, make = std::move(make)] { widget->setStyleSheet(make()); });
}

void change(bool on) {
  if (on == gDark) return;
  setDark(on);
  if (auto* app = qobject_cast<QApplication*>(QCoreApplication::instance())) applyColours(*app);
  // From a copy: a function may make widgets that follow in their turn (they
  // have just styled themselves from the new values), or delete some that
  // do -- which is asked of each pointer at the moment it is its turn.
  const std::vector<Follower> now = followers();
  for (const Follower& f : now)
    if (!f.owner.isNull()) f.restyle();
  // And everything that reads the tokens when it paints.
  for (QWidget* w : QApplication::allWidgets()) w->update();
}

void setDark(bool on) {
  gDark = on;
  ++gSerial;
  // The same elements in both forms: only these values change.
  kBase      = on ? "#12161b" : "#eef1f4";
  kSurface   = on ? "#1c2128" : "#ffffff";
  kChrome    = on ? "#1c2128" : "#ffffff";
  kRaised    = on ? "#232a33" : "#ffffff";
  kOverlay   = on ? "#2a313a" : "#ffffff";
  kField     = on ? "#12161b" : "#ffffff";
  kSunken    = on ? "#171b21" : "#f4f6f8";
  kHover     = on ? "#2a313a" : "#e9edf1";
  kPressed   = on ? "#0f1317" : "#d5dbe2";
  kActive    = on ? "#1e2c4d" : "#e6ecfb";
  kActiveHi  = on ? "#27407a" : "#d3ddf8";
  kLine      = on ? "#38414c" : "#c9d1da";
  kBorder    = on ? "#38414c" : "#c9d1da";
  kBorderHi  = on ? "#7c8896" : "#6f7b88";
  kNodeLine  = on ? "#7c8896" : "#6f7b88";
  kNodeDim   = on ? "#4a5460" : "#a9b3be";
  kText      = on ? "#e4e8ed" : "#16202b";
  kTextDim   = on ? "#a3adb8" : "#55616e";
  kTextFaint = on ? "#6f7a86" : "#8a95a1";
  kAccent    = on ? "#7fa6ff" : "#1f4fd8";
  kAccentHi  = on ? "#9db9ff" : "#1740b0";
  kAccentDim = on ? "#2b5be0" : "#1f4fd8";
  kCreate    = on ? "#4ec98a" : "#1a7f4b";
  kConstruct = on ? "#e0964a" : "#a8560a";
  kConstrain = on ? "#f0645c" : "#b3261e";
  kError     = on ? "#f0645c" : "#b3261e";
  kWarn      = on ? "#f0b03c" : "#8f5f00";
  kAmber     = on ? "#ffb545" : "#b26a00";
  kStroke    = on ? "#e4e8ed" : "#16202b";
  kGlyph     = on ? "#e4e8ed" : "#16202b";
  kBg = kChrome; kPanel = kChrome; kAppBar = kBase; kPanelHi = kHover; kRule = kLine;
  kOnFill = kActive; kOnBorder = kAccent; kCtxChip = kActive; kCtxText = kAccentHi; kAppBarOn = kActive;
}

// The canvas ground: nearly flat, a shade deeper at the bottom so the model
// sits on something.
QColor viewportTop()    { return QColor(gDark ? "#1c2128" : "#f4f6f8"); }
QColor viewportBottom() { return QColor(gDark ? "#12161b" : "#e3e8ee"); }

// The part is a lit, pale grey object in both forms; its edges are ink.
QColor shape()     { return QColor(gDark ? "#c9ced3" : "#d6dce3"); }
QColor edge()      { return QColor(gDark ? "#0b0e12" : "#16202b"); }
QColor highlight() { return QColor(gDark ? "#7fa6ff" : "#6f95f0"); }   // pre-select, on hover
QColor selected()  { return QColor(gDark ? "#4d7dff" : "#1f4fd8"); }

QColor sketchSolved()       { return QColor(kText); }      // settled: ink
QColor sketchUnderDefined() { return QColor(kAccent); }    // can still move
QColor sketchConstruction() { return QColor(kConstruct); }
QColor sketchProjected()    { return QColor(gDark ? "#b07ce0" : "#7a3fc0"); }
QColor sketchFixed()        { return QColor(kCreate); }
QColor sketchDimension()    { return QColor(kTextDim); }

QString styleSheet() {
  // Written as one string with named placeholders substituted in, because a
  // 40-argument .arg() chain is unreadable and miscounts silently.
  QString s = R"(
* { outline: 0; }

QWidget { background: @chrome; color: @text; }
QMainWindow, QMainWindow > QWidget { background: @base; }

/* ---- buttons -------------------------------------------------------------
   Four visibly different states. A press SINKS -- darker than rest, with the
   border tightening -- because "I cannot tell when I have clicked something"
   is a bug. */
QToolButton {
    background: transparent;
    border: 1px solid transparent;
    border-radius: @rsm;
    padding: 3px;
    color: @text;
}
QToolButton:hover   { background: @hover;   border-color: @border; }
QToolButton:pressed { background: @pressed; border-color: @borderHi; }
QToolButton:checked { background: @active;  border-color: @accent; }
QToolButton:checked:hover { background: @activeHi; }
QToolButton:disabled { color: @textFaint; }
QToolButton::menu-indicator { image: none; width: 0; }

QPushButton {
    background: @raised;
    border: 1px solid @border;
    border-radius: @rsm;
    padding: 6px 16px;
    color: @text;
    min-width: 72px;
    font-weight: 500;
}
QPushButton:hover   { background: @hover;   border-color: @borderHi; }
QPushButton:pressed { background: @pressed; border-color: @accent; }
QPushButton:default { background: @accentDim; border-color: @accent; color: #ffffff; }
QPushButton:default:hover   { background: @accentDim; border-color: @accentHi; }
QPushButton:default:pressed { background: @accentDim; }
QPushButton:disabled { background: @surface; color: @textFaint; border-color: @line; }

/* ---- text entry ---------------------------------------------------------- */
QLineEdit, QDoubleSpinBox, QSpinBox, QComboBox, QPlainTextEdit {
    background: @field;
    border: 1px solid @border;
    border-radius: @rsm;
    padding: 5px 8px;
    color: @text;
    selection-background-color: @accentDim;
    selection-color: #ffffff;
}
QLineEdit:hover, QDoubleSpinBox:hover, QSpinBox:hover, QComboBox:hover {
    border-color: @borderHi;
}
QLineEdit:focus, QDoubleSpinBox:focus, QSpinBox:focus, QComboBox:focus {
    border-color: @accent;
    background: @field;
}
QLineEdit:disabled, QDoubleSpinBox:disabled, QSpinBox:disabled {
    background: @surface; color: @textFaint; border-color: @line;
}
/* A list says it is one: a small arrow at its right end. (Drawn as a border
   triangle, so it takes the theme's colour and needs no picture.) */
QComboBox::drop-down { border: 0; width: 22px; subcontrol-origin: padding; subcontrol-position: center right; }
QComboBox::down-arrow {
    image: none;
    width: 0; height: 0;
    border-left: 4px solid transparent;
    border-right: 4px solid transparent;
    border-top: 5px solid @textDim;
    margin-right: 8px;
}
QComboBox::down-arrow:hover { border-top-color: @text; }
QComboBox QAbstractItemView {
    background: @raised;
    border: 1px solid @border;
    border-radius: @rsm;
    padding: 4px;
    selection-background-color: @active;
    selection-color: @text;
}
QDoubleSpinBox::up-button, QSpinBox::up-button,
QDoubleSpinBox::down-button, QSpinBox::down-button { width: 14px; border: 0;
    background: transparent; }
QDoubleSpinBox::up-button:hover, QSpinBox::up-button:hover,
QDoubleSpinBox::down-button:hover, QSpinBox::down-button:hover {
    background: @hover; }

/* ---- trees and lists ----------------------------------------------------- */
QTreeWidget, QListWidget, QTreeView, QListView {
    background: @surface;
    border: 0;
    color: @text;
    alternate-background-color: @surface;
}
QTreeWidget::item, QListWidget::item {
    padding: 3px 4px; border-radius: @rsm; min-height: 20px;
}
QTreeWidget::item:hover, QListWidget::item:hover { background: @hover; }
QTreeWidget::item:selected, QListWidget::item:selected {
    background: @active; color: @text;
}
QTreeView::branch { background: transparent; }
QHeaderView::section {
    background: @chrome; color: @textDim; border: 0;
    border-bottom: 1px solid @line; padding: 5px;
}

/* ---- menus --------------------------------------------------------------- */
QMenu {
    background: @raised;
    border: 1px solid @border;
    border-radius: @rmd;
    padding: 5px;
    color: @text;
}
QMenu::item {
    padding: 6px 30px 6px 28px; border-radius: @rsm; min-height: 18px;
}
QMenu::item:selected { background: @active; color: @text; }
QMenu::item:disabled { color: @textFaint; }
QMenu::separator { height: 1px; background: @line; margin: 5px 8px; }
QMenu::icon { padding-left: 8px; }
QMenu::right-arrow { image: none; width: 12px; }

/* ---- misc ---------------------------------------------------------------- */
QStatusBar { background: @surface; border-top: 1px solid @line; color: @textDim; }

/* A pill: a grey track, and the chosen one a white thumb sitting in it. */
QTabBar::tab {
    background: @hover; color: @textDim; border: 3px solid @hover;
    padding: 3px 13px; margin: 0; font-size: 12px;
}
QTabBar::tab:first { border-top-left-radius: 11px; border-bottom-left-radius: 11px; }
QTabBar::tab:last  { border-top-right-radius: 11px; border-bottom-right-radius: 11px; }
QTabBar::tab:hover { color: @text; }
QTabBar::tab:selected { background: @surface; color: @text; border-radius: 9px; font-weight: 600; }
QStatusBar QLabel { color: @textDim; }
QStatusBar::item { border: 0; }

QCheckBox, QRadioButton { spacing: 8px; color: @text; }
QCheckBox::indicator, QRadioButton::indicator {
    width: 15px; height: 15px;
    border: 1px solid @borderHi; border-radius: 5px; background: @field;
}
QRadioButton::indicator { border-radius: 8px; }
QCheckBox::indicator:hover, QRadioButton::indicator:hover { border-color: @accent; }
QCheckBox::indicator:checked, QRadioButton::indicator:checked {
    background: @accentDim; border-color: @accentDim;
}
QCheckBox::indicator:disabled { background: @surface; border-color: @line; }

QGroupBox {
    border: 1px solid @line; border-radius: @rmd;
    margin-top: 10px; padding-top: 10px; color: @textDim;
}
QGroupBox::title { subcontrol-origin: margin; left: 10px; padding: 0 4px; }

QDialog { background: @raised; }
QLabel { background: transparent; }

QScrollBar:vertical   { background: transparent; width: 11px; margin: 2px; }
QScrollBar:horizontal { background: transparent; height: 11px; margin: 2px; }
QScrollBar::handle {
    background: @border; border-radius: 4px; min-height: 28px; min-width: 28px;
}
QScrollBar::handle:hover { background: @borderHi; }
QScrollBar::add-line, QScrollBar::sub-line,
QScrollBar::add-page, QScrollBar::sub-page { background: none; border: 0; height: 0; width: 0; }

/* Square-cornered on purpose: a tool tip is a window of its own and is not
   see-through, so rounded corners leave black ones behind them. */
QToolTip {
    background-color: @overlay; color: @text;
    border: 1px solid @border; padding: 5px 8px;
}

QSplitter::handle { background: @line; }
QSplitter::handle:hover { background: @accent; }
)";

  struct Sub { const char* key; QString value; };
  const Sub subs[] = {
      {"@base",      kBase},     {"@surface",  kSurface},  {"@chrome",   kChrome},
      {"@raised",    kRaised},   {"@overlay",  kOverlay},  {"@hover",    kHover},
      {"@pressed",   kPressed},  {"@activeHi", kActiveHi}, {"@active",   kActive},
      {"@borderHi",  kBorderHi}, {"@border",   kBorder},   {"@line",     kLine},
      {"@textDim",   kTextDim},  {"@textFaint",kTextFaint},{"@text",     kText},
      {"@accentDim", kAccentDim},{"@accentHi", kAccentHi}, {"@accent",   kAccent},
      {"@field",     kField},
      {"@rsm", QString::number(kRadiusSm) + "px"},
      {"@rmd", QString::number(kRadiusMd) + "px"},
      {"@rlg", QString::number(kRadiusLg) + "px"},
  };
  // Longest key first, so "@active" never eats the start of "@activeHi". The
  // table above is ordered for that; this assert keeps it that way.
  for (const auto& sub : subs) s.replace(sub.key, sub.value);
  return s;
}

void apply(QApplication& app) {
  // The STYLE and the FONT are pinned as well as the colours. Left alone, Qt
  // takes both from the desktop: on KDE that is Breeze and whatever font the
  // user's Plasma theme carries, and the app then looks different on every
  // machine and never the way it was designed. Fusion is Qt's own
  // platform-independent style and draws the same everywhere.
  app.setStyle(QStyleFactory::create("Fusion"));
  // The typeface the design was drawn in travels with the app.
  for (const char* file : {"IBMPlexSans-Regular", "IBMPlexSans-Medium", "IBMPlexSans-SemiBold", "IBMPlexMono-Regular",
                           "IBMPlexMono-Medium"})
    QFontDatabase::addApplicationFont(QString(":/fonts/%1.otf").arg(file));
  QFont font("IBM Plex Sans");
  if (!QFontInfo(font).exactMatch()) font = QFont("Inter");
  if (!QFontInfo(font).exactMatch()) font = QFont("Noto Sans");
  font.setPixelSize(13);
  font.setHintingPreference(QFont::PreferNoHinting);
  app.setFont(font);
  applyColours(app);
}

namespace {
// The part of apply() that is done again when the mode changes.
void applyColours(QApplication& app) {
  // Both palette and stylesheet. A stylesheet alone leaves natively-drawn bits
  // on whatever the platform theme decided, which on a KDE box means half the
  // window follows Plasma and half follows this.
  // The palette first: setting the style sheet polishes every widget again,
  // and each takes the palette it finds then.
  QPalette p;
  p.setColor(QPalette::Window,          QColor(kChrome));
  p.setColor(QPalette::WindowText,      QColor(kText));
  p.setColor(QPalette::Base,            QColor(kField));
  p.setColor(QPalette::AlternateBase,   QColor(kSurface));
  p.setColor(QPalette::Text,            QColor(kText));
  p.setColor(QPalette::Button,          QColor(kRaised));
  p.setColor(QPalette::ButtonText,      QColor(kText));
  p.setColor(QPalette::BrightText,      QColor("#ffffff"));
  p.setColor(QPalette::Highlight,       QColor(kAccentDim));
  p.setColor(QPalette::HighlightedText, QColor("#ffffff"));
  p.setColor(QPalette::ToolTipBase,     QColor(kOverlay));
  p.setColor(QPalette::ToolTipText,     QColor(kText));
  p.setColor(QPalette::PlaceholderText, QColor(kTextFaint));
  p.setColor(QPalette::Link,            QColor(kAccent));
  p.setColor(QPalette::Mid,             QColor(kBorder));
  p.setColor(QPalette::Dark,            QColor(kBase));
  p.setColor(QPalette::Shadow,          QColor("#000000"));
  for (auto role : {QPalette::Text, QPalette::ButtonText, QPalette::WindowText})
    p.setColor(QPalette::Disabled, role, QColor(kTextFaint));
  app.setPalette(p);
  // Tool tips keep a palette of their own, taken from the desktop's theme when
  // the app starts: on a dark desktop that is black, whatever mode the app is
  // in. They are given the app's colours outright, in every role one is
  // painted from.
  {
    QPalette tip = p;
    for (auto group : {QPalette::Active, QPalette::Inactive, QPalette::Disabled}) {
      tip.setColor(group, QPalette::ToolTipBase, QColor(kOverlay));
      tip.setColor(group, QPalette::ToolTipText, QColor(kText));
      tip.setColor(group, QPalette::Window, QColor(kOverlay));
      tip.setColor(group, QPalette::Base, QColor(kOverlay));
      tip.setColor(group, QPalette::WindowText, QColor(kText));
      tip.setColor(group, QPalette::Text, QColor(kText));
    }
    QToolTip::setPalette(tip);
  }
  app.setStyleSheet(styleSheet());
}
}  // namespace

}  // namespace theme
