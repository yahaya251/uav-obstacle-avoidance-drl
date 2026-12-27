import QtQuick 2.12

Item {
    id: root
    anchors.fill: parent
    property var hud: ({})
    readonly property bool ready: hud.cycle !== undefined
    readonly property real u: Math.max(0.38, Math.min(width / 1680, height / 930))
    readonly property bool small: width < 1080
    readonly property color blue: "#31e0e6"
    readonly property color pink: "#ff77b5"
    readonly property color green: "#57e9a4"
    readonly property color ink: "#f0f7ff"
    readonly property color quiet: "#b7c8d9"
    readonly property string face: "DejaVu Sans"

    Rectangle {
        id: header
        y: Math.max(47, 52*root.u)
        width: root.width
        height: 65*root.u
        color: "#f20a1726"
        Text {
            anchors.left: parent.left
            anchors.leftMargin: 32*root.u
            anchors.verticalCenter: parent.verticalCenter
            text: root.small ? "PX4 REPLAY   /   Qingyun-2" : "PX4 REPLAY   /   Qingyun-2 + Mid-360"
            font.family: root.face
            font.pixelSize: 21*root.u
            font.bold: true
            color: root.ink
        }
        Text {
            anchors.centerIn: parent
            text: root.ready ? root.hud.scene : "Preparing recorded trajectories"
            font.family: root.face
            font.pixelSize: 24*root.u
            font.bold: true
            color: root.ink
        }
        Text {
            anchors.right: parent.right
            anchors.rightMargin: 32*root.u
            anchors.verticalCenter: parent.verticalCenter
            text: root.ready ? root.hud.mode + "     " + root.hud.number + " / " + root.hud.count + "      #" + root.hud.cycle +
                    "      " + root.hud.clock.toFixed(1) + " s" : ""
            font.family: root.face
            font.pixelSize: 20*root.u
            color: root.quiet
        }
        Rectangle {
            anchors.bottom: parent.bottom
            width: parent.width
            height: 3*root.u
            color: "#314458"
            Rectangle {
                color: root.green
                height: parent.height
                width: parent.width * (root.ready ? root.hud.progress : 0)
            }
        }
    }
    Repeater {
        model: 2
        Rectangle {
            readonly property string key: index ? "right" : "left"
            readonly property color tint: index ? root.blue : root.pink
            readonly property bool done: root.ready && root.hud[key + "Done"]
            x: index * root.width / 2 + (index ? 1 : 0)
            y: root.height - height
            width: root.width / 2 - 1
            height: 82*root.u
            color: "#f20a1726"
            Rectangle {
                width: parent.width
                height: 4*root.u
                color: parent.tint
            }
            Row {
                anchors.centerIn: parent
                spacing: 20*root.u
                Text {
                    text: index ? "PPO  /  76D" : "APF"
                    font.family: root.face
                    font.pixelSize: 24*root.u
                    font.bold: true
                    color: parent.parent.tint
                }
                Text {
                    text: root.ready ? (parent.parent.done ? root.hud[parent.parent.key+"Outcome"].toUpperCase() : "FLYING") : ""
                    font.family: root.face
                    font.pixelSize: 24*root.u
                    font.bold: true
                    color: parent.parent.done ? (text === "SUCCESS" ? root.green : "#ffc86f") : root.ink
                }
                Text {
                    text: root.ready ? root.hud[parent.parent.key+"Time"].toFixed(1) + " s    Gap  " +
                                      root.hud[parent.parent.key+"Gap"].toFixed(2) + " m    Height  " +
                                      root.hud[parent.parent.key+"Z"].toFixed(2) + " m" : ""
                    font.family: root.face
                    font.pixelSize: 21*root.u
                    color: root.quiet
                }
            }
        }
    }
}
