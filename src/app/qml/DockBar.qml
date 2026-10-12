// The floating tool bar: tabs above one page of commands, each command an
// icon with its name under it. Everything on it is a widget underneath
// (Toolbar.hpp) that is laid out, hovered and clicked there; this draws each
// where it is and in the state it is in, and takes no mouse events itself.
import QtQuick

Card {
    id: root
    radius: 16
    property var items: []      // [{ kind, x, y, w, h, text, icon, iconOn, key, colour }]
    property var states: []     // one each: 1 under the mouse, 2 down, 4 on, 8 enabled
    property var edges: []      // the chevrons of a bar too wide for the window
    property int clipX: 0
    property int clipY: 0
    property int clipW: 0
    property int clipH: 0
    property color activeHi: theme.active
    property color onAccent: "#ffffff"
    readonly property color hoverInk: theme.hover
    readonly property color clear: Qt.rgba(hoverInk.r, hoverInk.g, hoverInk.b, 0)

    // A click was taken: a wash of the accent that outlives the press.
    function flash(index) {
        var cell = cells.itemAt(index)
        if (cell) cell.flash()
    }

    Item {
        x: root.clipX; y: root.clipY; width: root.clipW; height: root.clipH
        clip: true

        Repeater {
            id: cells
            model: root.items
            delegate: Item {
                id: cell
                required property var modelData
                required property int index
                readonly property int standing: root.states[index] === undefined ? 8 : root.states[index]
                readonly property bool hovered: (standing & 1) !== 0
                readonly property bool down: (standing & 2) !== 0
                readonly property bool on: (standing & 4) !== 0
                readonly property bool able: (standing & 8) !== 0
                readonly property string kind: modelData.kind
                readonly property bool command: kind === "button" || kind === "compact"
                readonly property int nudge: down ? 1 : 0
                x: modelData.x; y: modelData.y; width: modelData.w; height: modelData.h

                function flash() { fade.stop(); wash.opacity = 0.40; fade.start() }

                // A hairline between what is on every page and the page's own.
                Rectangle {
                    visible: cell.kind === "rule"
                    anchors.fill: parent
                    color: theme.line
                }

                // A page's tab: the one shown is a dark pill.
                Rectangle {
                    visible: cell.kind === "tab"
                    anchors.fill: parent
                    radius: height / 2
                    color: cell.on ? theme.text : cell.hovered ? theme.hover : root.clear
                    Text {
                        anchors.centerIn: parent
                        text: cell.modelData.text
                        color: cell.on ? theme.surface : cell.hovered ? theme.text : theme.textDim
                        font.pixelSize: 12
                        font.weight: cell.on ? Font.DemiBold : Font.Normal
                    }
                }

                // A button's ground. Rest, hover, pressed, and on: a tool that
                // is on is a pale accent wash inside an accent outline. Pressed
                // and on are there at once; only the hover eases in and out.
                Rectangle {
                    id: ground
                    visible: cell.kind !== "rule" && cell.kind !== "tab"
                    anchors.fill: parent
                    anchors.margins: 1
                    radius: cell.kind === "fill" ? height / 2 : 10
                    readonly property color tint: cell.kind === "fill" ? cell.modelData.colour : "#000000"
                    color: {
                        if (cell.kind === "fill")
                            return cell.down ? Qt.darker(tint, 1.25) : Qt.rgba(tint.r, tint.g, tint.b, 0.88)
                        if (cell.down) return theme.pressed
                        if (cell.on && cell.command) return theme.active
                        return root.clear
                    }
                    Rectangle {
                        anchors.fill: parent
                        radius: parent.radius
                        color: cell.kind === "fill" ? ground.tint : cell.on && cell.command ? root.activeHi : theme.hover
                        opacity: cell.hovered && !cell.down ? 1 : 0
                        Behavior on opacity { NumberAnimation { duration: 110 } }
                    }
                    Rectangle {
                        visible: cell.on && cell.command && !cell.down
                        anchors.fill: parent
                        radius: parent.radius
                        color: "transparent"
                        border.width: 1.5
                        border.color: theme.accent
                    }
                }
                Rectangle {
                    id: wash
                    visible: ground.visible && opacity > 0
                    anchors.fill: ground
                    radius: ground.radius
                    color: theme.accent
                    opacity: 0
                    NumberAnimation { id: fade; target: wash; property: "opacity"; to: 0; duration: 280; easing.type: Easing.OutCubic }
                }

                Item {
                    anchors.fill: parent
                    opacity: cell.able ? 1.0 : 0.38

                    // A command: its icon over its name, its key in the corner.
                    Image {
                        visible: cell.kind === "button"
                        x: Math.round((cell.width - width) / 2); y: 4 + cell.nudge
                        width: 26; height: 26
                        source: cell.kind === "button" ? (cell.on ? cell.modelData.iconOn : cell.modelData.icon) : ""
                    }
                    Text {
                        visible: cell.kind === "button"
                        x: 1; y: 30 + cell.nudge
                        width: cell.width - 2
                        horizontalAlignment: Text.AlignHCenter
                        wrapMode: Text.WordWrap
                        text: cell.modelData.text
                        color: theme.text
                        font.pixelSize: 11
                    }
                    Text {
                        visible: cell.kind === "button" && cell.modelData.key !== ""
                        x: cell.width - 16; y: 3 + cell.nudge
                        width: 12; height: 12
                        horizontalAlignment: Text.AlignHCenter
                        verticalAlignment: Text.AlignVCenter
                        text: cell.modelData.key
                        color: theme.textFaint
                        font.pixelSize: 9
                        font.weight: Font.DemiBold
                    }

                    // One of a dense set: its icon alone.
                    Image {
                        visible: cell.kind === "compact"
                        x: Math.round((cell.width - width) / 2)
                        y: Math.round((cell.height - height) / 2) + cell.nudge
                        width: 20; height: 20
                        source: cell.kind === "compact" ? cell.modelData.icon : ""
                    }

                    // A text button: Finish, filled; Discard, quiet.
                    Text {
                        visible: cell.kind === "fill" || cell.kind === "quiet"
                        anchors.centerIn: parent
                        anchors.verticalCenterOffset: cell.nudge
                        text: cell.modelData.text
                        color: cell.kind === "fill" ? root.onAccent : cell.hovered ? theme.text : theme.textDim
                        font.pixelSize: 12
                        font.weight: cell.kind === "fill" ? Font.DemiBold : Font.Normal
                    }
                }
            }
        }
    }

    // More that way.
    Repeater {
        model: root.edges
        delegate: Rectangle {
            required property var modelData
            x: modelData.x; y: modelData.y; width: modelData.w; height: modelData.h
            radius: 7
            color: modelData.hover ? theme.hover : theme.surface
            Text {
                anchors.centerIn: parent
                text: parent.modelData.text
                color: theme.text
                font.pixelSize: 16
            }
        }
    }
}
