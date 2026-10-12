// The face of a widget card (SheetFace, Qml.hpp): the sheet, its shadow, and
// whatever the card says -- rounded boxes under pictures under words -- each
// where the widget it stands for is and in the state that is in. The widgets
// are underneath, laid out, hovered and clicked there; this takes no mouse
// events itself.
//
// What is typed into stays a real widget ON SHOW: a scene like this one is
// always drawn over the widgets it lies on, so the sheet has a hole over
// every field (`holes`), and nothing here is drawn inside one.
//
// `flat` is a strip of the window rather than a card over the canvas: square,
// with no shadow and no outline.
import QtQuick

Item {
    id: root
    property bool flat: false
    readonly property int pad: flat ? 0 : 18
    property int radius: 14
    property int sheetWidth: 0
    property int sheetHeight: 0
    property color fill: theme.surface
    property color line: theme.line
    property int lineWidth: 1
    implicitWidth: sheetWidth + 2 * pad
    implicitHeight: sheetHeight + 2 * pad

    property var boxes: []      // [{ x, y, w, h, r, fill, line, lw, o }]
    property var images: []     // [{ x, y, w, h, source, o }]
    property var texts: []      // [{ x, y, w, h, text, ink, px, weight, ha, va, wrap, rich, elide, family }]
    property var holes: []      // [{ x, y, w, h }]: the real fields, left clear

    Shadow {
        visible: !root.flat && root.sheetWidth > 0 && root.sheetHeight > 0
        pad: root.pad; radius: root.radius
        sheetWidth: root.sheetWidth; sheetHeight: root.sheetHeight
    }

    // The sheet is drawn in two parts. Its RIM -- the rounded edge and the
    // hairline, `rim` wide on every side -- is the whole rounded sheet seen
    // through four bands. Its MIDDLE is plain rectangles: the middle less the
    // holes, cut into strips. (The rim is as narrow as a corner allows, so a
    // field may come close to the edge of a small card.)
    readonly property int round: Math.min(radius, Math.floor(Math.min(sheetWidth, sheetHeight) / 2))
    readonly property int rim: flat ? 0 : Math.max(lineWidth, Math.min(Math.ceil(round * 0.3) + 1, Math.floor(Math.min(sheetWidth, sheetHeight) / 2)))
    component RimBand: Item {
        id: band
        clip: true
        Rectangle {
            x: -band.x; y: -band.y; width: root.sheetWidth; height: root.sheetHeight
            radius: root.round
            color: root.fill
            border.width: root.lineWidth
            border.color: root.line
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
        x: root.pad; y: root.flat ? 0 : root.pad - 4
        width: root.sheetWidth; height: root.sheetHeight

        RimBand { x: 0; y: 0; width: sheet.width; height: root.rim }
        RimBand { x: 0; y: sheet.height - root.rim; width: sheet.width; height: root.rim }
        RimBand { x: 0; y: root.rim; width: root.rim; height: sheet.height - 2 * root.rim }
        RimBand { x: sheet.width - root.rim; y: root.rim; width: root.rim; height: sheet.height - 2 * root.rim }
        Repeater {
            model: root.fills
            delegate: Rectangle {
                required property var modelData
                x: modelData.x; y: modelData.y; width: modelData.w; height: modelData.h
                color: root.fill
            }
        }

        Repeater {
            model: root.boxes
            delegate: Rectangle {
                required property var modelData
                x: modelData.x; y: modelData.y; width: modelData.w; height: modelData.h
                radius: Math.min(modelData.r, Math.min(width, height) / 2)
                color: modelData.fill
                border.width: modelData.lw
                border.color: modelData.line
                opacity: modelData.o
            }
        }
        Repeater {
            model: root.images
            delegate: Image {
                required property var modelData
                x: modelData.x; y: modelData.y; width: modelData.w; height: modelData.h
                source: modelData.source
                opacity: modelData.o
            }
        }
        Repeater {
            model: root.texts
            delegate: Text {
                required property var modelData
                x: modelData.x; y: modelData.y; width: modelData.w; height: modelData.h
                text: modelData.text
                color: modelData.ink
                font.family: modelData.family
                font.pixelSize: modelData.px
                font.weight: modelData.weight
                horizontalAlignment: modelData.ha === 1 ? Text.AlignHCenter : modelData.ha === 2 ? Text.AlignRight : Text.AlignLeft
                verticalAlignment: modelData.va === 0 ? Text.AlignTop : modelData.va === 2 ? Text.AlignBottom : Text.AlignVCenter
                wrapMode: modelData.wrap ? Text.WordWrap : Text.NoWrap
                textFormat: modelData.rich ? Text.RichText : Text.PlainText
                elide: modelData.elide ? Text.ElideRight : Text.ElideNone
            }
        }
    }
}
