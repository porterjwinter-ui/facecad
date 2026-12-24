// A row of commands beside what is selected: each an icon with its name under
// it. The likeliest one is outlined; a short note can sit under the row.
import QtQuick

Card {
    id: root
    property var actions: []        // [{ text, icon, first, tip }]
    property string note: ""
    signal triggered(int index)
    signal pointed(int index)      // -1: at none

    sheetWidth: col.implicitWidth + 12
    sheetHeight: col.implicitHeight + 12

    Column {
        id: col
        x: 6; y: 6
        spacing: 2
        Row {
            spacing: 2
            Repeater {
                model: root.actions
                delegate: Rectangle {
                    id: cell
                    required property var modelData
                    required property int index
                    width: Math.max(46, label.implicitWidth + 16)
                    height: 46
                    radius: 9
                    color: modelData.first ? theme.active : (area.containsMouse ? theme.hover : "transparent")
                    border.width: modelData.first ? 1 : 0
                    border.color: theme.accent
                    Behavior on color { ColorAnimation { duration: 90 } }
                    Image {
                        anchors.horizontalCenter: parent.horizontalCenter
                        y: 6
                        width: 20; height: 20
                        smooth: true
                        source: cell.modelData.icon
                        visible: cell.modelData.icon !== ""
                    }
                    Text {
                        id: label
                        anchors.horizontalCenter: parent.horizontalCenter
                        y: cell.modelData.icon !== "" ? 28 : 15
                        text: cell.modelData.text
                        color: theme.text
                        font.pixelSize: 11
                        font.weight: cell.modelData.first ? Font.DemiBold : Font.Normal
                    }
                    MouseArea {
                        id: area
                        anchors.fill: parent
                        hoverEnabled: true
                        cursorShape: Qt.PointingHandCursor
                        onContainsMouseChanged: root.pointed(containsMouse ? cell.index : -1)
                        onClicked: root.triggered(cell.index)
                    }
                }
            }
        }
        Text {
            visible: root.note !== ""
            leftPadding: 6; bottomPadding: 2
            text: root.note
            color: theme.textDim
            font.pixelSize: 11
        }
    }
}
