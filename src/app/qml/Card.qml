// The ground every floating card stands on: a rounded white sheet with a
// hairline and a soft shadow. The shadow needs room round the sheet, so the
// item is `pad` bigger than the sheet on every side; clicks in that margin
// fall through to the canvas, clicks on the sheet do not.
import QtQuick

Item {
    id: root
    default property alias content: sheet.data
    property int pad: 18
    property int radius: 14
    property alias sheetWidth: sheet.width
    property alias sheetHeight: sheet.height
    implicitWidth: sheet.width + 2 * pad
    implicitHeight: sheet.height + 2 * pad

    // The one shadow every card casts (Shadow.qml), in light and in dark.
    Shadow {
        pad: root.pad; radius: root.radius
        sheetWidth: sheet.width; sheetHeight: sheet.height
    }
    Rectangle {
        id: sheet
        x: root.pad; y: root.pad - 4
        radius: root.radius
        color: theme.surface
        border.width: 1
        border.color: theme.line
        // A click on the card is a click on the card.
        MouseArea { anchors.fill: parent; acceptedButtons: Qt.AllButtons; hoverEnabled: true }
    }
}
