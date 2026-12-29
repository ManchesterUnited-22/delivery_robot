import QtQuick 2.12
import QtQuick.Controls 2.12
import QtQuick.Layouts 1.12

Rectangle {
    id: root

    color: "#172330"

    implicitWidth: 360
    implicitHeight: 310

    Layout.minimumWidth: 240
    Layout.minimumHeight: 250

    property var backend:
        typeof deliveryOrbit !== "undefined"
        ? deliveryOrbit
        : (
            typeof _DeliveryDualView !== "undefined"
            ? _DeliveryDualView
            : null
        )

    ColumnLayout {
        anchors.fill: parent
        anchors.margins: 8

        spacing: 7


        // =============================================
        // CAMERA TITLE
        // =============================================

        RowLayout {
            Layout.fillWidth: true

            Label {
                Layout.fillWidth: true

                text: backend && backend.mainMap
                      ? "Camera theo xe"
                      : "Bản đồ tổng thể"

                color: "#ffffff"

                font.bold: true

                font.pixelSize: 14
            }

            Label {
                text: "480×270"

                color: "#94a3b8"

                font.pixelSize: 11
            }
        }


        // =============================================
        // PREVIEW
        // =============================================

        Rectangle {
            Layout.fillWidth: true
            Layout.fillHeight: true

            Layout.minimumHeight: 130

            color: "#0d1722"

            radius: 6

            clip: true

            Image {
                anchors.fill: parent

                fillMode: Image.PreserveAspectFit

                asynchronous: false

                cache: false

                source:
                    backend && backend.frameNumber > 0
                    ? "image://deliverypreview/frame/"
                      + backend.frameNumber
                    : ""
            }

            Label {
                anchors.centerIn: parent

                visible:
                    !backend || backend.frameNumber === 0

                text: "Đang nhận hình ảnh..."

                color: "#cbd5e1"
            }

            MouseArea {
                anchors.fill: parent

                cursorShape: Qt.PointingHandCursor

                onClicked: {
                    if (backend)
                        backend.Swap()
                }
            }
        }


        // =============================================
        // CAMERA CONTROLS
        // =============================================

        RowLayout {
            Layout.fillWidth: true

            Button {
                text: "↶"

                Layout.fillWidth: true

                onClicked: {
                    if (backend)
                        backend.Rotate(-30, 0)
                }
            }

            Button {
                text: "↷"

                Layout.fillWidth: true

                onClicked: {
                    if (backend)
                        backend.Rotate(30, 0)
                }
            }

            Button {
                text: "↑"

                onClicked: {
                    if (backend)
                        backend.Rotate(0, 10)
                }
            }

            Button {
                text: "↓"

                onClicked: {
                    if (backend)
                        backend.Rotate(0, -10)
                }
            }

            Button {
                text: "+"

                onClicked: {
                    if (backend)
                        backend.Zoom(0.85)
                }
            }

            Button {
                text: "−"

                onClicked: {
                    if (backend)
                        backend.Zoom(1.15)
                }
            }
        }


        // =============================================
        // SWITCH AND RESET
        // =============================================

        RowLayout {
            Layout.fillWidth: true

            Button {
                text: "Đổi góc nhìn"

                Layout.fillWidth: true

                onClicked: {
                    if (backend)
                        backend.Swap()
                }
            }

            Button {
                text: "Reset camera"

                Layout.fillWidth: true

                onClicked: {
                    if (backend)
                        backend.ResetView()
                }
            }
        }


        Label {
            Layout.fillWidth: true

            text: backend
                  ? backend.status
                  : "Đang kết nối plugin"

            color: "#88d4af"

            font.pixelSize: 11

            wrapMode: Text.WordWrap
        }
    }
}