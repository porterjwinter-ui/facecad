// The contents tree: a card at the top left of the canvas. The row at its top
// names the design; under it a row for every folder and every thing in one,
// each with its icon, its name and an eye at its far end. Everything on it is
// a widget underneath (Browser.hpp) that is hovered, clicked and scrolled
// there; this draws each row where the tree has it and in the state it is in,
// and takes no mouse events itself.
import QtQuick
import QtQuick.Shapes

Card {
    id: root
    radius: 12
    property var head: ({ x: 0, y: 0, w: 0, h: 0, text: "" })
    property int headState: 0       // 1 under the mouse, 2 down, 4 folded away
    property var rows: []           // [{ y, h, w, at, eyeX, eyeW, text, bold, icon, chip, eye, fold }]
    property var states: []         // one each: 1 under the mouse, 2 selected
    property int clipX: 0           // the tree's viewport, within the card
    property int clipY: 0
    property int clipW: 0
    property int clipH: 0
    property var scroll: ({ x: 0, y: 0, w: 0, h: 0, at: 0, len: 0 })
    property color borderHi: theme.border
    property int fontPx: 13
    readonly property color hoverInk: theme.hover
    readonly property color clear: Qt.rgba(hoverInk.r, hoverInk.g, hoverInk.b, 0)

    // The fold arrow: down when open, turned to the right when folded.
    component Chevron: Shape {
        id: chevron
        property bool open: true
        width: 10; height: 10
        rotation: open ? 0 : -90
        Behavior on rotation { NumberAnimation { duration: 110; easing.type: Easing.OutCubic } }
        preferredRendererType: Shape.CurveRenderer
        ShapePath {
            strokeColor: theme.textDim
            strokeWidth: 1.6
            fillColor: "transparent"
            capStyle: ShapePath.RoundCap
            joinStyle: ShapePath.RoundJoin
            startX: 1.5; startY: 3.2
            PathLine { x: 5; y: 6.8 }
            PathLine { x: 8.5; y: 3.2 }
        }
    }

    // The top row: the design's name. A click folds the tree away.
    Item {
        x: root.head.x; y: root.head.y; width: root.head.w; height: root.head.h
        Rectangle {
            anchors.fill: parent
            radius: 7
            color: (root.headState & 2) ? theme.pressed : theme.hover
            opacity: (root.headState & 3) ? 1 : 0
            Behavior on opacity { NumberAnimation { duration: 110 } }
        }
        Chevron {
            open: (root.headState & 4) === 0
            x: 3; y: Math.round((parent.height - height) / 2)
        }
        Text {
            x: 22
            width: parent.width - x - 6
            height: parent.height
            verticalAlignment: Text.AlignVCenter
            elide: Text.ElideRight
            text: root.head.text
            color: theme.text
            font.pixelSize: root.fontPx
            font.weight: Font.DemiBold
        }
    }

    Item {
        x: root.clipX; y: root.clipY; width: root.clipW; height: root.clipH
        clip: true

        Repeater {
            model: root.rows
            delegate: Item {
                id: row
                required property var modelData
                required property int index
                readonly property int standing: root.states[index] === undefined ? 0 : root.states[index]
                readonly property bool hot: (standing & 1) !== 0
                readonly property bool sel: (standing & 2) !== 0
                readonly property int at: modelData.at
                y: modelData.y; width: modelData.w; height: modelData.h

                // Selected is there at once; only the hover eases in and out.
                Rectangle {
                    anchors.fill: parent
                    anchors.topMargin: 1
                    anchors.bottomMargin: 1
                    radius: 7
                    color: row.sel ? theme.active : root.clear
                    Rectangle {
                        anchors.fill: parent
                        radius: parent.radius
                        color: theme.hover
                        opacity: row.hot && !row.sel ? 1 : 0
                        Behavior on opacity { NumberAnimation { duration: 110 } }
                    }
                }
                Chevron {
                    visible: row.modelData.fold !== 0
                    open: row.modelData.fold !== 1
                    x: row.at - 13; y: Math.round((row.height - height) / 2)
                }
                Image {
                    visible: row.modelData.icon !== ""
                    x: row.at + 7; y: Math.round((row.height - height) / 2)
                    width: 16; height: 16
                    source: row.modelData.icon
                }
                // A body's chip: a small square of its own colour.
                Rectangle {
                    visible: row.modelData.chip !== ""
                    x: row.at + 9; y: Math.round((row.height - height) / 2)
                    width: 12; height: 12
                    radius: 3
                    color: row.modelData.chip !== "" ? row.modelData.chip : "transparent"
                    border.width: 1
                    border.color: root.borderHi
                }
                Text {
                    x: row.at + 29
                    width: row.modelData.eyeX - x - 4
                    height: row.height
                    verticalAlignment: Text.AlignVCenter
                    elide: Text.ElideRight
                    text: row.modelData.text
                    color: theme.text
                    font.pixelSize: root.fontPx
                    font.weight: row.modelData.bold ? Font.DemiBold : Font.Normal
                }
                Image {
                    visible: row.modelData.eye !== ""
                    x: row.modelData.eyeX + Math.round((row.modelData.eyeW - width) / 2)
                    y: Math.round((row.height - height) / 2)
                    width: 16; height: 16
                    source: row.modelData.eye
                }
            }
        }
    }

    // Too short a window for every row: where the tree is scrolled to.
    Rectangle {
        visible: root.scroll.h > 0
        x: root.scroll.x + root.scroll.w - 7; y: root.scroll.y + root.scroll.at
        width: 4; height: root.scroll.len
        radius: 2
        color: theme.textFaint
        opacity: 0.7
    }
}
