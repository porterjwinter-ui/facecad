// The command panel: a card at the right of the canvas while a command runs.
// Its heading, hint, labels, pick rows, Result buttons, fold line, message and
// Cancel / OK are widgets underneath (CommandPanel.hpp) that are laid out,
// hovered and clicked there; this draws each where it is and in the state it
// is in, and takes no mouse events itself.
//
// What is typed into stays a real widget ON SHOW: a scene like this one is
// always drawn over the widgets it lies on, so the sheet has a hole over every
// field, list and tick box (`holes`), and nothing here is drawn inside one.
import QtQuick

Item {
    id: root
    property int pad: 18
    property int radius: 14
    property int sheetWidth: 0
    property int sheetHeight: 0
    implicitWidth: sheetWidth + 2 * pad
    implicitHeight: sheetHeight + 2 * pad

    property var icon: ({ x: 0, y: 0, w: 0, h: 0, source: "" })
    property var title: ({ x: 0, y: 0, w: 0, h: 0, text: "" })
    property var error: ({ x: 0, y: 0, w: 0, h: 0, text: "" })
    property var more: ({ x: 0, y: 0, w: 0, h: 0, text: "", count: 0, state: 0 })
    property var cancel: ({ x: 0, y: 0, w: 0, h: 0, text: "", state: 8 })
    property var ok: ({ x: 0, y: 0, w: 0, h: 0, text: "", state: 8 })
    property var port: ({ x: 0, y: 0, w: 0, h: 0 })   // the rows' viewport, within the card
    property var labels: []     // [{ x, y, w, h, text }]
    property var picks: []      // [{ x, y, w, h, text, on, has, state, clearX, clearW, clearState }]
    property var ops: []        // [{ x, y, w, h, colour, source, first, last, state }]
    property var drops: []      // [{ x, y, w, h, text, state }]
    property var holes: []      // [{ x, y, w, h }]: the real fields, left clear
    // A state: 1 under the mouse, 2 down, 4 on, 8 enabled, 16 holding the keyboard.
    property color warn: theme.error
    property color borderHi: theme.border
    property color accentFill: theme.accent
    property color onAccent: "#ffffff"

    // The shadow is the one every card casts (Shadow.qml): a picture of what
    // a sheet casts on the canvas round it and nothing under the sheet, where
    // it would show through the holes.
    Shadow {
        pad: root.pad; radius: root.radius
        sheetWidth: root.sheetWidth; sheetHeight: root.sheetHeight
    }

    // The sheet is drawn in two parts. Its RIM -- the rounded edge and the
    // hairline, `rim` wide on every side, where no field ever is -- is the
    // whole rounded sheet seen through four bands. Its MIDDLE is plain
    // rectangles: the middle less the holes, cut into strips.
    readonly property int rim: 10
    component RimBand: Item {
        id: band
        property int sheetW: 0
        property int sheetH: 0
        property int round: 14
        clip: true
        Rectangle {
            x: -band.x; y: -band.y; width: band.sheetW; height: band.sheetH
            radius: band.round
            color: theme.surface
            border.width: 1
            border.color: theme.line
        }
    }
    readonly property var fills: {
        var x0 = rim, x1 = sheetWidth - rim, y0 = rim, y1 = sheetHeight - rim
        var out = []
        if (x1 <= x0 || y1 <= y0) return out
        var i, o, ys = [y0, y1]
        for (i = 0; i < holes.length; ++i) {
            o = holes[i]
            ys.push(Math.min(Math.max(o.y, y0), y1))
            ys.push(Math.min(Math.max(o.y + o.h, y0), y1))
        }
        ys.sort(function(a, b) { return a - b })
        for (var k = 0; k + 1 < ys.length; ++k) {
            var a = ys[k], b = ys[k + 1]
            if (b <= a) continue
            var spans = []
            for (i = 0; i < holes.length; ++i) {
                o = holes[i]
                if (o.y <= a && o.y + o.h >= b) spans.push([Math.max(o.x, x0), Math.min(o.x + o.w, x1)])
            }
            spans.sort(function(p, q) { return p[0] - q[0] })
            var x = x0
            for (i = 0; i < spans.length; ++i) {
                if (spans[i][0] > x) out.push({ x: x, y: a, w: spans[i][0] - x, h: b - a })
                x = Math.max(x, spans[i][1])
            }
            if (x < x1) out.push({ x: x, y: a, w: x1 - x, h: b - a })
        }
        return out
    }

    Item {
        id: sheet
        x: root.pad; y: root.pad - 4
        width: root.sheetWidth; height: root.sheetHeight

        RimBand {
            sheetW: sheet.width; sheetH: sheet.height; round: root.radius
            x: 0; y: 0; width: sheet.width; height: root.rim
        }
        RimBand {
            sheetW: sheet.width; sheetH: sheet.height; round: root.radius
            x: 0; y: sheet.height - root.rim; width: sheet.width; height: root.rim
        }
        RimBand {
            sheetW: sheet.width; sheetH: sheet.height; round: root.radius
            x: 0; y: root.rim; width: root.rim; height: sheet.height - 2 * root.rim
        }
        RimBand {
            sheetW: sheet.width; sheetH: sheet.height; round: root.radius
            x: sheet.width - root.rim; y: root.rim; width: root.rim; height: sheet.height - 2 * root.rim
        }
        Repeater {
            model: root.fills
            delegate: Rectangle {
                required property var modelData
                x: modelData.x; y: modelData.y; width: modelData.w; height: modelData.h
                color: theme.surface
            }
        }

        // The command's icon on a soft tile of the accent, its name, and one
        // line on where it stands in the design.
        Rectangle {
            x: root.icon.x; y: root.icon.y; width: root.icon.w; height: root.icon.h
            radius: 8
            color: theme.active
            Image {
                anchors.centerIn: parent
                width: 18; height: 18
                source: root.icon.source
            }
        }
        Text {
            x: root.title.x; y: root.title.y; width: root.title.w; height: root.title.h
            verticalAlignment: Text.AlignVCenter
            elide: Text.ElideRight
            text: root.title.text
            color: theme.text
            font.pixelSize: 15
            font.weight: Font.DemiBold
        }

        Item {
            x: root.port.x; y: root.port.y; width: root.port.w; height: root.port.h
            clip: true

            Repeater {
                model: root.labels
                delegate: Text {
                    required property var modelData
                    x: modelData.x - root.port.x; y: modelData.y - root.port.y
                    height: modelData.h         // as wide as its words: never cut short
                    verticalAlignment: Text.AlignVCenter
                    text: modelData.text
                    color: theme.textDim
                    font.pixelSize: 13
                }
            }

            // A pick row: what it holds, and an x that empties it. The one
            // taking the clicks on the canvas is a pale accent wash inside an
            // accent outline.
            Repeater {
                model: root.picks
                delegate: Rectangle {
                    id: pick
                    required property var modelData
                    readonly property bool hovered: (modelData.state & 1) !== 0
                    readonly property bool clearHovered: (modelData.clearState & 1) !== 0
                    x: modelData.x - root.port.x; y: modelData.y - root.port.y
                    width: modelData.w; height: modelData.h
                    radius: 8
                    color: modelData.on ? theme.active : theme.field
                    border.width: modelData.on ? 2 : 1
                    border.color: modelData.on ? theme.accent : hovered ? theme.accentHi : theme.border
                    Text {
                        x: 11
                        width: pick.modelData.clearX - x - 2
                        height: pick.height
                        verticalAlignment: Text.AlignVCenter
                        elide: Text.ElideRight
                        text: pick.modelData.text
                        color: pick.modelData.has ? theme.text : theme.textDim
                        font.pixelSize: 13
                    }
                    Text {
                        x: pick.modelData.clearX; width: pick.modelData.clearW
                        height: pick.height
                        horizontalAlignment: Text.AlignHCenter
                        verticalAlignment: Text.AlignVCenter
                        text: "×"
                        color: pick.clearHovered ? theme.text : theme.textDim
                        font.pixelSize: 16
                    }
                }
            }

            // What the command does to the model: one slim control of four
            // segments, each a small picture. Only the chosen one is filled,
            // with a pale wash of the colour its preview is drawn in, and
            // outlined in that colour; the others are quiet.
            Rectangle {
                id: track
                readonly property int n: root.ops.length
                visible: n > 0
                x: n ? root.ops[0].x - root.port.x : 0
                y: n ? root.ops[0].y - root.port.y : 0
                width: n ? root.ops[n - 1].x + root.ops[n - 1].w - root.ops[0].x : 0
                height: n ? root.ops[0].h : 0
                radius: 8
                color: theme.field
                border.width: 1
                border.color: theme.border
            }
            Repeater {
                model: root.ops
                delegate: Item {
                    id: op
                    required property var modelData
                    readonly property bool hovered: (modelData.state & 1) !== 0
                    readonly property bool down: (modelData.state & 2) !== 0
                    readonly property bool on: (modelData.state & 4) !== 0
                    readonly property color ink: modelData.colour
                    x: modelData.x - root.port.x; y: modelData.y - root.port.y
                    width: modelData.w; height: modelData.h
                    // The line between two quiet segments.
                    Rectangle {
                        visible: !op.modelData.first && !op.on
                        x: 0; y: 7; width: 1; height: op.height - 14
                        color: theme.border
                    }
                    Rectangle {
                        visible: op.on || op.hovered || op.down
                        x: op.on ? 0 : 3; y: op.on ? 0 : 3
                        width: op.width - 2 * x; height: op.height - 2 * y
                        radius: op.on ? 8 : 5
                        color: op.on ? Qt.rgba(op.ink.r, op.ink.g, op.ink.b, 0.14)
                                     : op.down ? theme.pressed : theme.hover
                        border.width: op.on ? 1.5 : 0
                        border.color: op.ink
                    }
                    Image {
                        anchors.centerIn: parent
                        width: 18; height: 18
                        source: op.modelData.source
                    }
                }
            }

            // The standard sizes a length could be, beside its field.
            Repeater {
                model: root.drops
                delegate: Rectangle {
                    id: drop
                    required property var modelData
                    readonly property bool hovered: (modelData.state & 1) !== 0
                    readonly property bool down: (modelData.state & 2) !== 0
                    x: modelData.x - root.port.x; y: modelData.y - root.port.y
                    width: modelData.w; height: modelData.h
                    radius: 8
                    color: down ? theme.pressed : theme.field
                    border.width: 1
                    border.color: hovered ? root.borderHi : theme.border
                    Text {
                        anchors.centerIn: parent
                        text: drop.modelData.text
                        color: drop.hovered ? theme.text : theme.textDim
                        font.pixelSize: 13
                    }
                }
            }
        }

        // The rows a command seldom needs: one quiet word, and how many
        // there are as a small dim figure.
        Row {
            visible: root.more.text !== ""
            x: root.more.x + 2; y: root.more.y; height: root.more.h
            spacing: 6
            Text {
                id: moreWord
                height: parent.height
                verticalAlignment: Text.AlignVCenter
                text: root.more.text
                color: (root.more.state & 1) ? theme.text : theme.textDim
                font.pixelSize: 12
                font.weight: Font.Medium
            }
            Text {
                visible: root.more.count > 0
                anchors.baseline: moreWord.baseline
                text: root.more.count
                color: theme.textFaint
                font.pixelSize: 11
            }
        }

        Text {
            x: root.error.x; y: root.error.y; width: root.error.w; height: root.error.h
            verticalAlignment: Text.AlignVCenter
            wrapMode: Text.WordWrap
            text: root.error.text
            color: root.warn
            font.pixelSize: 12
        }

        // Cancel and OK.
        component FootButton: Item {
            id: foot
            property var what: ({ x: 0, y: 0, w: 0, h: 0, text: "", state: 8 })
            property bool filled: false
            property color fill: theme.accent
            property color fillInk: "#ffffff"
            readonly property bool hovered: (what.state & 1) !== 0
            readonly property bool down: (what.state & 2) !== 0
            readonly property bool able: (what.state & 8) !== 0
            readonly property bool keyed: (what.state & 16) !== 0
            readonly property bool accented: filled && able
            x: what.x; y: what.y; width: what.w; height: what.h
            Rectangle {
                visible: foot.keyed
                anchors.fill: parent
                anchors.margins: -3
                radius: 11
                color: "transparent"
                border.width: 2
                border.color: theme.accent
                opacity: 0.35
            }
            Rectangle {
                anchors.fill: parent
                radius: 8
                color: foot.accented ? (foot.down ? Qt.darker(foot.fill, 1.25) : foot.hovered ? Qt.lighter(foot.fill, 1.12) : foot.fill)
                                     : !foot.able ? theme.surface : foot.down ? theme.pressed : foot.hovered ? theme.hover : theme.surface
                border.width: 1
                border.color: foot.accented ? color : theme.border
            }
            Text {
                anchors.centerIn: parent
                text: foot.what.text
                color: foot.accented ? foot.fillInk : foot.able ? theme.text : theme.textFaint
                font.pixelSize: 13
                font.weight: foot.filled ? Font.DemiBold : Font.Normal
            }
        }
        FootButton { what: root.cancel }
        FootButton { what: root.ok; filled: true; fill: root.accentFill; fillInk: root.onAccent }
    }
}
