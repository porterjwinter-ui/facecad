// The timeline: the strip under the canvas. Four joined step buttons, a box
// for every step, the slider standing between two of them, the groups' bars
// in the lane under the boxes, how far the model is built in words, and the
// play button. Everything on it is the widget's underneath (Timeline.hpp),
// which is hovered, pressed and dragged there; this draws each thing where
// that says it is, and takes no mouse events itself.
//
// Not a card: a white strip, edge to edge, with a hairline along its top.
import QtQuick
import QtQuick.Shapes

Item {
    id: root
    property int stripWidth: 0
    property int stripHeight: 66
    width: stripWidth
    height: stripHeight

    property var steps: []          // the four step buttons' pictures
    property int stepX: 12
    property int stepW: 28
    property int stepHover: -1
    property int nodeY: 8
    property int nodeH: 32
    property int laneY: 46
    property int laneH: 14
    property var nodes: []          // [{ x, y, w, h, icon, stack, badge }]  badge: 1 error, 2 warning, 3 off
    property var states: []         // one each: 1 under the mouse, 2 selected, 4 not built
    property var bars: []           // the open groups: [{ x, y, w, h, name }]
    property var barStates: []      // one each: 1 under the mouse or being dragged
    property int drawX: -1          // a group being drawn
    property int drawW: 0
    property int dropX: -1          // where a dragged step would land
    property int markerX: 0
    property int markerW: 6
    property string said: ""
    property int saidRight: 0
    property string hint: ""
    property int hintX: 0
    property var play: ({ x: 0, y: 0, w: 0, h: 0, text: "" })
    property int playState: 0       // 1 under the mouse, 2 down
    property color nodeLine: theme.border
    property color nodeDim: theme.line
    property color warn: theme.error
    property color accentDim: theme.accent
    property color onAccent: "#ffffff"
    readonly property int corner: 9
    readonly property color hoverInk: theme.hover
    readonly property color accentInk: theme.accent
    readonly property color clear: Qt.rgba(hoverInk.r, hoverInk.g, hoverInk.b, 0)

    // A rounded outline in dashes: a step that is turned off, a group being drawn.
    component Dashes: Shape {
        id: dashes
        property color ink: "#000000"
        property real line: 1
        property real corner: 9
        preferredRendererType: Shape.CurveRenderer
        ShapePath {
            strokeColor: dashes.ink
            strokeWidth: dashes.line
            fillColor: "transparent"
            strokeStyle: ShapePath.DashLine
            dashPattern: [3, 2]
            PathRectangle {
                x: dashes.line / 2; y: dashes.line / 2
                width: dashes.width - dashes.line; height: dashes.height - dashes.line
                radius: dashes.corner
            }
        }
    }

    // The ground, and the hairline along its top.
    Rectangle { anchors.fill: parent; color: theme.surface }
    Rectangle { width: parent.width; height: 1; color: theme.line }

    // The four step buttons: one outline, divided.
    Rectangle {
        id: stepper
        x: root.stepX; y: root.nodeY
        width: root.stepW * 4; height: root.nodeH
        radius: root.corner
        color: theme.surface
        border.width: 1
        border.color: root.nodeLine
        Repeater {
            model: root.steps
            delegate: Item {
                id: step
                required property var modelData
                required property int index
                x: index * root.stepW
                width: root.stepW; height: stepper.height
                Rectangle {
                    anchors.fill: parent
                    anchors.margins: 3
                    radius: root.corner - 3
                    color: theme.hover
                    opacity: root.stepHover === step.index ? 1 : 0
                    Behavior on opacity { NumberAnimation { duration: 110 } }
                }
                Rectangle {
                    visible: step.index > 0
                    y: 1; width: 1; height: parent.height - 2
                    color: theme.line
                }
                Image {
                    x: Math.floor((step.width - 1) / 2) - 7
                    y: Math.floor((step.height - 1) / 2) - 7
                    width: 16; height: 16
                    source: step.modelData
                }
            }
        }
    }

    Text {
        visible: root.hint !== ""
        x: root.hintX
        height: root.laneY
        verticalAlignment: Text.AlignVCenter
        text: root.hint
        color: theme.textDim
        font.pixelSize: 12
    }
    Text {
        visible: root.said !== ""
        x: root.saidRight - width
        height: root.laneY
        verticalAlignment: Text.AlignVCenter
        text: root.said
        color: theme.textDim
        font.pixelSize: 12
    }

    // The steps. Each is an outlined box; what is not built yet is the same
    // box, greyed. Selected and not built are there at once; only the hover
    // eases in and out.
    Repeater {
        model: root.nodes
        delegate: Item {
            id: node
            required property var modelData
            required property int index
            readonly property int standing: root.states[index] === undefined ? 0 : root.states[index]
            readonly property bool hot: (standing & 1) !== 0
            readonly property bool sel: (standing & 2) !== 0
            readonly property bool out: (standing & 4) !== 0
            // A rebuild in the background: this step is still to be built
            // again (the whole box is faint), or is the one being built (its
            // icon makes way for the turning arc drawn over it, below).
            readonly property bool waiting: (standing & 8) !== 0
            readonly property bool building: (standing & 16) !== 0
            opacity: waiting ? 0.45 : 1.0
            readonly property int badge: modelData.badge
            readonly property bool off: badge === 3
            readonly property bool flagged: badge === 1 || badge === 2
            readonly property int weight: sel || flagged ? 2 : 1
            readonly property color ink: badge === 1 ? theme.error : badge === 2 ? root.warn
                                         : sel ? theme.accent : out ? root.nodeDim
                                         : off ? theme.textDim : root.nodeLine
            x: modelData.x; y: modelData.y; width: modelData.w; height: modelData.h

            // A collapsed group is a stack: a second sheet shows behind it.
            Rectangle {
                visible: node.modelData.stack
                x: 3; y: -3; width: node.width; height: node.height
                radius: root.corner
                color: theme.surface
                border.width: 1
                border.color: node.out ? root.nodeDim : root.nodeLine
            }
            Rectangle {
                visible: !node.off
                anchors.fill: parent
                radius: root.corner
                color: node.sel ? theme.active : node.out ? theme.sunken
                       : node.modelData.stack ? theme.base : theme.surface
                border.width: node.weight
                border.color: node.ink
                Rectangle {
                    anchors.fill: parent
                    anchors.margins: node.weight
                    radius: root.corner - node.weight
                    color: theme.hover
                    opacity: node.hot && !node.sel ? 1 : 0
                    Behavior on opacity { NumberAnimation { duration: 110 } }
                }
            }
            Dashes {
                visible: node.off
                anchors.fill: parent
                ink: node.ink
                line: node.weight
                corner: root.corner
            }
            Image {
                x: 5; y: 5
                width: node.width - 10; height: node.height - 10
                source: node.modelData.icon
                opacity: node.building ? 0.25 : node.out ? 0.35 : node.off ? 0.55 : 1.0
            }
            // Turned off: struck through.
            Shape {
                visible: node.off
                anchors.fill: parent
                preferredRendererType: Shape.CurveRenderer
                ShapePath {
                    strokeColor: theme.textDim
                    strokeWidth: 1.4
                    fillColor: "transparent"
                    startX: 4; startY: node.height - 5
                    PathLine { x: node.width - 5; y: 4 }
                }
            }
            // Something is wrong with it: a dot at its corner.
            Rectangle {
                visible: node.flagged
                x: node.width - 3 - width / 2; y: 2 - height / 2
                width: 9.5; height: 9.5
                radius: width / 2
                color: node.badge === 1 ? theme.error : root.warn
                border.width: 1.5
                border.color: theme.surface
            }
        }
    }

    // A rebuild in the background, over the steps it is rebuilding: a small
    // hollow ring on each that is still to come, and on the one being built
    // an arc that turns for as long as it takes. Made only for those steps,
    // and only while it runs.
    Repeater {
        model: root.nodes
        delegate: Item {
            id: busy
            required property var modelData
            required property int index
            readonly property int standing: root.states[index] === undefined ? 0 : root.states[index]
            readonly property bool waiting: (standing & 8) !== 0
            readonly property bool building: (standing & 16) !== 0
            x: modelData.x; y: modelData.y; width: modelData.w; height: modelData.h
            visible: waiting || building
            Rectangle {
                visible: busy.waiting
                x: busy.width - width - 4; y: busy.height - height - 4
                width: 8; height: 8
                radius: 4
                color: theme.surface
                border.width: 1.5
                border.color: root.nodeLine
            }
            Loader {
                active: busy.building
                anchors.centerIn: parent
                width: 20; height: 20
                sourceComponent: Item {
                    // The whole turn, faintly, and the arc going round it.
                    Rectangle {
                        anchors.fill: parent
                        anchors.margins: 1
                        radius: width / 2
                        color: "transparent"
                        border.width: 2
                        border.color: Qt.rgba(root.accentInk.r, root.accentInk.g, root.accentInk.b, 0.22)
                    }
                    Shape {
                        anchors.fill: parent
                        preferredRendererType: Shape.CurveRenderer
                        ShapePath {
                            strokeColor: theme.accent
                            strokeWidth: 2
                            capStyle: ShapePath.RoundCap
                            fillColor: "transparent"
                            PathAngleArc {
                                centerX: 10; centerY: 10
                                radiusX: 8; radiusY: 8
                                startAngle: -90; sweepAngle: 110
                            }
                        }
                        RotationAnimator on rotation {
                            from: 0; to: 360
                            duration: 900
                            loops: Animation.Infinite
                            running: true
                        }
                    }
                }
            }
        }
    }

    // Open groups: a bar under their run of steps, with the name. Its ends
    // are handles; the arrow at its start folds it, the x at its end takes
    // the group away.
    Repeater {
        model: root.bars
        delegate: Rectangle {
            id: bar
            required property var modelData
            required property int index
            readonly property bool hot: root.barStates[index] === 1
            readonly property bool roomy: width >= 70
            x: modelData.x; y: modelData.y; width: modelData.w; height: modelData.h
            radius: 5
            color: Qt.rgba(border.color.r, border.color.g, border.color.b, hot ? 0.235 : 0.133)
            Behavior on color { ColorAnimation { duration: 110 } }
            border.width: 1
            border.color: theme.accent
            Rectangle { x: 2; y: 3; width: 2; height: bar.height - 6; radius: 1; color: theme.accent }
            Rectangle { x: bar.width - 4; y: 3; width: 2; height: bar.height - 6; radius: 1; color: theme.accent }
            Text {
                x: 9
                width: bar.width - 9 - (bar.roomy ? 22 : 8)
                height: bar.height
                verticalAlignment: Text.AlignVCenter
                elide: Text.ElideRight
                text: "▾ " + bar.modelData.name
                color: theme.accentHi
                font.pixelSize: 10
            }
            Text {
                visible: bar.roomy && bar.hot
                x: bar.width - 21
                width: 14; height: bar.height
                horizontalAlignment: Text.AlignHCenter
                verticalAlignment: Text.AlignVCenter
                text: "×"
                color: theme.accentHi
                font.pixelSize: 10
            }
        }
    }
    Dashes {
        visible: root.drawX >= 0 && root.drawW > 0
        x: root.drawX; y: root.laneY
        width: root.drawW; height: root.laneH
        ink: theme.accent
        line: 1.4
        corner: 5
    }

    // Where a dragged step would land.
    Rectangle {
        visible: root.dropX >= 0
        x: root.dropX - 1; y: 4
        width: 2; height: root.laneY - 6
        color: theme.create
    }

    // The slider: a solid bar standing between the last built step and the
    // first that is not, taller than the boxes and with a grip.
    Rectangle {
        x: root.markerX - root.markerW / 2; y: 3
        width: root.markerW; height: root.laneY - 6
        radius: 3
        color: root.accentDim
        Repeater {
            model: 3
            delegate: Rectangle {
                required property int index
                x: 2; y: Math.round(parent.height / 2) - 1 + (index - 1) * 4
                width: parent.width - 4; height: 1
                color: root.onAccent
            }
        }
    }

    // Play the build.
    Rectangle {
        visible: root.play.w > 0
        x: root.play.x; y: root.play.y; width: root.play.w; height: root.play.h
        radius: root.corner
        color: (root.playState & 2) ? theme.pressed : theme.surface
        border.width: 1
        border.color: root.nodeLine
        Rectangle {
            anchors.fill: parent
            anchors.margins: 1
            radius: root.corner - 1
            color: theme.hover
            opacity: root.playState === 1 ? 1 : 0
            Behavior on opacity { NumberAnimation { duration: 110 } }
        }
        Text {
            anchors.centerIn: parent
            text: root.play.text
            color: theme.text
            font.pixelSize: 11
        }
    }
}
