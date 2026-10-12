// The shadow of a card: the one every card and every face casts. A picture
// (Qml.cpp paints it) of what a sheet casts on the canvas round it, and
// nothing under the sheet; its corners are kept and its sides stretched, so
// one picture serves a sheet of any size. It fills an item `pad` bigger than
// the sheet on every side, the sheet standing 4 above the middle.
//
// In dark mode the picture is another one: black, heavier and a little
// wider, so the card still stands off a canvas that is nearly black itself.
import QtQuick

BorderImage {
    id: root
    property int pad: 18
    property int radius: 14
    property int sheetWidth: 0
    property int sheetHeight: 0
    // How far in from its corners the picture's sheet runs: less for a sheet
    // too small to hold the usual corners.
    readonly property int inset: Math.max(2, Math.min(18, Math.floor(Math.min(sheetWidth, sheetHeight) / 2)))
    width: sheetWidth + 2 * pad
    height: sheetHeight + 2 * pad
    visible: sheetWidth > 0 && sheetHeight > 0
    source: "image://icons/shadow-" + pad + "-" + Math.min(radius, inset) + "-" + inset + "-" + (theme.dark ? "d" : "l")
    border { left: pad + inset; right: pad + inset; top: pad - 4 + inset; bottom: pad + 4 + inset }
}
