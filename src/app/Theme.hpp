// The design system.
//
// A drafting-sheet look: white panels on a pale blue-grey canvas, dark ink for
// text and outlines, and one blue. It comes in a light and a dark form, which
// are the same elements with the values swapped. Four decisions carry it:
//
//  1. THE CANVAS IS THE WINDOW. The tool bar, the command panel and the
//     contents tree are cards floating over it, not strips taken out of it.
//
//  2. INK, NOT GREY. Text, icons and node outlines are near-black on white
//     (near-white on dark), so nothing depends on a faint line to be seen.
//
//  3. ONE ACCENT, used only for what is selected, focused, running, or about
//     to be made (the dashed preview). A UI that accents everything accents
//     nothing.
//
//  4. EVERY INTERACTIVE SURFACE HAS FOUR STATES -- rest, hover, press, active --
//     and they are visibly different. "I cannot tell when I have clicked
//     something" is a bug, not a preference.
//
// Tokens, not hexes at call sites. A value used twice is a token. The tokens
// are variables: setDark() gives them their values before the window is
// built, and change() gives them the other ones while it is open.
#pragma once

#include <QColor>
#include <QString>

#include <functional>

class QApplication;
class QObject;
class QWidget;

namespace theme {

// Which form the tokens hold. setDark() only sets the values: enough before
// apply() and before any widget, which is where main() calls it. With a
// window open the mode is changed with change(), below.
void setDark(bool on);
bool dark();

// --- changing the mode while the app runs ------------------------------------
// A widget reads the tokens while it is made, and what it makes of them then
// -- a style sheet, a pixmap, a colour handed to the 3-D scene -- stays as it
// is when the tokens change. So everything of that kind is set through
// follow(): the function runs at once, and again after every change of mode,
// for as long as `owner` lives. A card made later, or a dialog, joins in the
// same way when it is made. What reads the tokens each time it paints needs
// nothing: change() repaints every widget.
void follow(QObject* owner, std::function<void()> restyle);
// The usual case: a widget's own style sheet, written from tokens.
void sheet(QWidget* widget, std::function<QString()> make);
// Light or dark, now: the tokens, the application's palette and style sheet,
// everything that follows, and a repaint of it all.
void change(bool dark);
// How many times the tokens have been given their values. What keeps
// something drawn from them (the icons) is stale when this has moved on.
int serial();

// --- surfaces ----------------------------------------------------------------
inline const char* kBase     = "#eef1f4";  // the floor: canvas ground, window
inline const char* kSurface  = "#ffffff";  // cards and strips
inline const char* kChrome   = "#ffffff";  // default widget ground
inline const char* kRaised   = "#ffffff";  // dialogs, menus
inline const char* kOverlay  = "#ffffff";  // tooltips
inline const char* kField    = "#ffffff";  // text fields, pick rows
inline const char* kSunken   = "#f4f6f8";  // what is not built, disabled

// --- interaction states ------------------------------------------------------
// Each is a real step, not a 2% nudge. A press must be visible.
inline const char* kHover    = "#e9edf1";
inline const char* kPressed  = "#d5dbe2";
inline const char* kActive   = "#e6ecfb";  // selected row, accent-tinted
inline const char* kActiveHi = "#d3ddf8";

// --- lines -------------------------------------------------------------------
inline const char* kLine     = "#c9d1da";  // hairline between regions
inline const char* kBorder   = "#c9d1da";  // control outlines
inline const char* kBorderHi = "#6f7b88";  // hovered control outline
inline const char* kNodeLine = "#6f7b88";  // timeline nodes: must read on white
inline const char* kNodeDim  = "#a9b3be";  // ... and the ones not built

// --- text --------------------------------------------------------------------
inline const char* kText     = "#16202b";
inline const char* kTextDim  = "#55616e";
inline const char* kTextFaint= "#8a95a1";
inline const char* kTextOnAcc= "#ffffff";

// --- accent and semantics ----------------------------------------------------
inline const char* kAccent   = "#1f4fd8";  // lines, text, outlines
inline const char* kAccentHi = "#1740b0";  // accent text that must be readable
inline const char* kAccentDim= "#1f4fd8";  // fills that carry white text
inline const char* kCreate   = "#1a7f4b";  // create / add / fully constrained
inline const char* kConstruct= "#a8560a";  // guide (construction) geometry
inline const char* kConstrain= "#b3261e";  // constraints, error
inline const char* kWarn     = "#8f5f00";
inline const char* kError    = "#b3261e";
inline const char* kAmber    = "#b26a00";

// --- icons -------------------------------------------------------------------
inline const char* kStroke   = "#16202b";  // outlines
inline const char* kGlyph    = "#16202b";  // arrows, pure glyphs

// --- geometry ----------------------------------------------------------------
// Soft corners throughout: controls, then cards, then the floating bar.
inline constexpr int kRadiusSm = 7;
inline constexpr int kRadiusMd = 12;
inline constexpr int kRadiusLg = 16;

// --- motion ------------------------------------------------------------------
// Short enough to feel instant, long enough to be seen. A press is faster than
// a hover because it is a confirmation, not an invitation.
inline constexpr int kHoverMs = 110;
inline constexpr int kPressMs = 60;

// Older names, kept so their call sites keep compiling.
inline const char* kBg       = kChrome;
inline const char* kPanel    = kChrome;
inline const char* kAppBar   = kBase;
inline const char* kPanelHi  = kHover;
inline const char* kRule     = kLine;
inline const char* kOnFill   = kActive;
inline const char* kOnBorder = kAccent;
inline const char* kCtxChip  = kActive;
inline const char* kCtxText  = kAccentHi;
inline const char* kAppBarOn = kActive;

// --- canvas ------------------------------------------------------------------
QColor viewportTop();
QColor viewportBottom();

// --- model and selection -----------------------------------------------------
QColor shape();
QColor edge();
QColor highlight();   // pre-select, on hover
QColor selected();

// --- sketch entities ---------------------------------------------------------
// The colour IS the DOF readout: a curve that cannot move any more is ink,
// one that still can is the accent.
QColor sketchSolved();
QColor sketchUnderDefined();
QColor sketchConstruction();
QColor sketchProjected();
QColor sketchFixed();
QColor sketchDimension();

// Composites used in several places.
QString rgba(const char* hex, double alpha);

void apply(QApplication& app);
QString styleSheet();

}  // namespace theme
