import QtQuick
import QtQuick.Controls.Basic
import QtQuick.Layouts
import QtQuick.Dialogs
import "Theme.js" as Theme

// PROJE / PARCA YONETIMI (v2.3)
// Kalip birden fazla parcadan olusabilir: proje = ad + parca listesi. Parca STL'i proje
// klasorune KOPYALANIR (USB bellek cikarilinca proje bozulmaz). Parca secmek = model
// yuklemek (backend atomik yukleme; islem surerken / yuklenirken kapali).
//
// Sayfa ustu panel (MainPage icinde): durum seridi ve sonuc/ARIZA pencereleri GORUNUR
// kalir (pencere katmani bunun ustundedir). Ekran klavyesi (TextPad) panelin ustundedir.
// Hicbir hareket baslatmaz.
Item {
    id: root
    anchors.fill: parent
    visible: false
    z: 1900

    property Item textPad: null
    property string view: "parts"            // "parts" | "usb"
    property string note: ""                 // son eylemin reddedilme sebebi

    function open() {
        app.refreshProjects()
        root.view = "parts"
        root.note = ""
        root.visible = true
    }
    function close() {
        // K41: uygulamanin bagladigi bellek panel kapanirken cikarilir (salt okunur; zararsiz)
        if (app.usbState === "ready" || app.usbState === "empty" || app.usbState === "error")
            app.usbEject()
        root.visible = false
    }
    function askPartNo(path, fname) {
        root.note = ""
        root.textPad.open("Parça no — " + fname, app.suggestPartNo(), "Projeye ekle",
                          function(t) { return app.checkPartNo(t) }, true, 16,
                          function(no) { root.note = app.addPart(path, no) })
    }

    Rectangle {
        anchors.fill: parent
        color: "#cc000000"
        MouseArea { anchors.fill: parent }
    }

    FileDialog {
        id: fileDialog
        title: "Projeye eklenecek STL dosyası"
        nameFilters: ["STL dosyaları (*.stl *.STL)"]
        onAccepted: {
            var u = selectedFile.toString()
            root.askPartNo(u, decodeURIComponent(u.substring(u.lastIndexOf("/") + 1)))
        }
    }

    AppDialog {
        id: removeConfirm
        objectName: "removeConfirm"
        property string no: ""
        onAccepted: root.note = app.removePart(no)
    }

    Rectangle {
        id: box
        objectName: "projectBox"
        anchors.fill: parent
        anchors.margins: 12
        radius: Theme.radius
        color: Theme.panel
        border.color: Theme.border
        border.width: 2

        ColumnLayout {
            anchors.fill: parent
            anchors.margins: 16
            spacing: 12

            // ---- baslik + durum + kapat ----
            RowLayout {
                Layout.fillWidth: true
                spacing: Theme.gapMin
                Text { text: "PROJELER"; color: Theme.text; font.bold: true
                    font.pixelSize: Theme.fsTitle; font.letterSpacing: 1 }
                Text {
                    objectName: "projectNote"
                    Layout.fillWidth: true
                    text: root.note.length ? root.note : app.projectMessage
                    color: (root.note.length || app.projectMessageIsError) ? Theme.warn : Theme.textDim
                    font.pixelSize: Theme.fsBody
                    elide: Text.ElideRight
                }
                TouchButton {
                    objectName: "projectClose"
                    text: "Kapat"
                    color: Theme.actionNeutral
                    onClicked: root.close()
                }
            }

            RowLayout {
                Layout.fillWidth: true
                Layout.fillHeight: true
                spacing: 16

                // ---------- SOL: proje listesi ----------
                Rectangle {
                    Layout.preferredWidth: 560
                    Layout.minimumWidth: 560
                    Layout.maximumWidth: 560
                    Layout.fillHeight: true
                    radius: Theme.radius
                    color: Theme.bg2
                    border.color: Theme.border
                    ColumnLayout {
                        anchors.fill: parent
                        anchors.margins: 12
                        spacing: 10
                        Text { text: "Projeler"; color: Theme.textDim; font.bold: true
                            font.pixelSize: Theme.fsBody }
                        Item {
                            Layout.fillWidth: true
                            Layout.fillHeight: true
                        ListView {
                            id: projList
                            anchors.fill: parent
                            objectName: "projectList"
                            clip: true
                            spacing: 8
                            model: app.projects
                            delegate: Rectangle {
                                required property var modelData
                                required property int index
                                objectName: "projectRow_" + index
                                width: projList.width
                                height: Theme.touchMin
                                radius: Theme.radiusSm
                                color: modelData.id === app.projectId ? Theme.selection : Theme.panelHi
                                border.color: modelData.error ? Theme.warn : Theme.border
                                Column {
                                    anchors.verticalCenter: parent.verticalCenter
                                    anchors.left: parent.left; anchors.right: parent.right
                                    anchors.leftMargin: 14; anchors.rightMargin: 14
                                    spacing: 2
                                    Text {
                                        width: parent.width
                                        text: modelData.name
                                        color: Theme.text; font.bold: true; font.pixelSize: Theme.fsButton
                                        elide: Text.ElideRight
                                    }
                                    Text {
                                        width: parent.width
                                        text: modelData.error ? modelData.error : (modelData.parts + " parça")
                                        color: modelData.error ? Theme.warn : Theme.textDim
                                        font.pixelSize: Theme.fsSmall
                                        elide: Text.ElideRight
                                    }
                                }
                                MouseArea {
                                    anchors.fill: parent
                                    onClicked: {
                                        root.view = "parts"
                                        root.note = app.openProject(modelData.id)
                                    }
                                }
                            }
                        }
                            Text {
                                anchors.centerIn: parent
                                visible: projList.count === 0
                                width: parent.width - 20
                                text: "Henüz proje yok. 'Yeni proje' ile oluşturun."
                                color: Theme.textFaint; font.pixelSize: Theme.fsBody
                                horizontalAlignment: Text.AlignHCenter
                                wrapMode: Text.WordWrap
                            }
                        }
                        TouchButton {
                            objectName: "projectNew"
                            Layout.fillWidth: true
                            text: "Yeni proje"
                            color: Theme.actionPrimary
                            enabled: app.modelBlockReason === ""
                            disabledReason: app.modelBlockReason
                            onClicked: {
                                root.note = ""
                                root.textPad.open("Yeni proje adı", "", "Oluştur",
                                                  function(t) { return app.checkProjectName(t) }, true, 40,
                                                  function(t) { root.view = "parts"; root.note = app.createProject(t) })
                            }
                        }
                    }
                }

                // ---------- SAG: parcalar veya USB ----------
                Rectangle {
                    Layout.fillWidth: true
                    Layout.fillHeight: true
                    radius: Theme.radius
                    color: Theme.bg2
                    border.color: Theme.border

                    // ===== parcalar =====
                    ColumnLayout {
                        visible: root.view === "parts"
                        anchors.fill: parent
                        anchors.margins: 12
                        spacing: 10
                        Text {
                            Layout.fillWidth: true
                            text: app.projectName.length ? ("Parçalar — " + app.projectName)
                                                         : "Soldan bir proje seçin veya yeni proje oluşturun."
                            color: app.projectName.length ? Theme.textDim : Theme.textFaint
                            font.bold: app.projectName.length > 0
                            font.pixelSize: Theme.fsBody
                            elide: Text.ElideRight
                        }
                        Item {
                            Layout.fillWidth: true
                            Layout.fillHeight: true
                        ListView {
                            id: partList
                            anchors.fill: parent
                            objectName: "partList"
                            clip: true
                            spacing: 8
                            model: app.projectParts
                            delegate: Rectangle {
                                required property var modelData
                                required property int index
                                objectName: "partRow_" + index
                                width: partList.width
                                height: Theme.touchMin
                                radius: Theme.radiusSm
                                color: app.partNo === modelData.no ? Theme.selection : Theme.panelHi
                                border.color: modelData.exists ? Theme.border : Theme.warn
                                RowLayout {
                                    anchors.fill: parent
                                    anchors.leftMargin: 14; anchors.rightMargin: 8
                                    spacing: Theme.gapMin
                                    Text {
                                        Layout.preferredWidth: 170
                                        text: modelData.no
                                        color: Theme.text; font.bold: true
                                        font.pixelSize: Theme.fsButton; font.family: Theme.fontMono
                                        elide: Text.ElideRight
                                    }
                                    Column {
                                        Layout.fillWidth: true
                                        Text {
                                            width: parent.width
                                            text: modelData.name
                                            color: Theme.text; font.pixelSize: Theme.fsBody
                                            elide: Text.ElideRight
                                        }
                                        Text {
                                            width: parent.width
                                            text: modelData.exists ? modelData.file
                                                                   : ("Dosya yok: " + modelData.file)
                                            color: modelData.exists ? Theme.textFaint : Theme.warn
                                            font.pixelSize: Theme.fsSmall
                                            elide: Text.ElideMiddle
                                        }
                                    }
                                    TouchButton {
                                        objectName: "partUse_" + index
                                        dense: true
                                        text: app.partNo === modelData.no ? "Yüklü" : "Bu parçayı yükle"
                                        color: Theme.actionPrimary
                                        enabled: app.partNo !== modelData.no && modelData.exists &&
                                                 app.modelBlockReason === ""
                                        onClicked: {
                                            root.note = app.selectPart(modelData.no)
                                            if (!root.note.length) root.visible = false
                                        }
                                    }
                                    TouchButton {
                                        objectName: "partRemove_" + index
                                        dense: true
                                        text: "Kaldır"
                                        color: Theme.actionNeutral
                                        onClicked: {
                                            removeConfirm.no = modelData.no
                                            removeConfirm.show("Parçayı kaldır",
                                                "Proje: " + app.projectName + "\nParça: " + modelData.no +
                                                " (" + modelData.file + ")\n\nParça projeden ve proje " +
                                                "klasöründeki kopyası diskten silinir. USB bellekteki " +
                                                "veya başka yerdeki asıl dosyaya dokunulmaz.",
                                                "Kaldır", "Vazgeç", Theme.warn)
                                        }
                                    }
                                }
                            }
                        }
                            Text {
                                anchors.centerIn: parent
                                visible: app.projectName.length > 0 && partList.count === 0
                                width: parent.width - 20
                                text: "Bu projede parça yok. Aşağıdan USB'den veya dosyadan ekleyin."
                                color: Theme.textFaint; font.pixelSize: Theme.fsBody
                                horizontalAlignment: Text.AlignHCenter
                                wrapMode: Text.WordWrap
                            }
                        }
                        RowLayout {
                            Layout.fillWidth: true
                            spacing: Theme.gapMin
                            TouchButton {
                                objectName: "addFromUsb"
                                Layout.fillWidth: true
                                text: "USB'den parça ekle"
                                color: Theme.actionPrimary
                                enabled: app.projectName.length > 0 && !app.projectBusy
                                disabledReason: app.projectBusy ? "kopyalanıyor" : "önce proje açın"
                                onClicked: { root.note = ""; root.view = "usb"; app.usbScan() }
                            }
                            TouchButton {
                                objectName: "addFromFile"
                                Layout.fillWidth: true
                                text: "Dosyadan parça ekle"
                                color: Theme.actionNeutral
                                enabled: app.projectName.length > 0 && !app.projectBusy
                                disabledReason: app.projectBusy ? "kopyalanıyor" : "önce proje açın"
                                onClicked: fileDialog.open()
                            }
                        }
                    }

                    // ===== USB =====
                    ColumnLayout {
                        visible: root.view === "usb"
                        anchors.fill: parent
                        anchors.margins: 12
                        spacing: 10
                        RowLayout {
                            Layout.fillWidth: true
                            Text { text: "USB bellek"; color: Theme.textDim; font.bold: true
                                font.pixelSize: Theme.fsBody }
                            Text {
                                objectName: "usbMessage"
                                Layout.fillWidth: true
                                text: app.usbMessage
                                color: app.usbState === "error" || app.usbState === "empty"
                                       ? Theme.warn : Theme.textDim
                                font.pixelSize: Theme.fsBody
                                wrapMode: Text.WordWrap
                                maximumLineCount: 2
                                elide: Text.ElideRight
                            }
                        }
                        ListView {
                            id: usbList
                            objectName: "usbList"
                            Layout.fillWidth: true
                            Layout.fillHeight: true
                            clip: true
                            spacing: 8
                            model: app.usbFiles
                            delegate: Rectangle {
                                required property var modelData
                                required property int index
                                objectName: "usbRow_" + index
                                width: usbList.width
                                height: Theme.touchMin
                                radius: Theme.radiusSm
                                color: Theme.panelHi
                                border.color: Theme.border
                                RowLayout {
                                    anchors.fill: parent
                                    anchors.leftMargin: 14; anchors.rightMargin: 8
                                    spacing: Theme.gapMin
                                    Column {
                                        Layout.fillWidth: true
                                        Text {
                                            width: parent.width
                                            text: modelData.name
                                            color: Theme.text; font.bold: true; font.pixelSize: Theme.fsBody
                                            elide: Text.ElideMiddle
                                        }
                                        Text {
                                            width: parent.width
                                            text: (modelData.device ? modelData.device : "USB") +
                                                  (modelData.rel ? (" / " + modelData.rel) : "") + " · " +
                                                  (modelData.size >= 1048576
                                                   ? (modelData.size / 1048576).toFixed(1) + " MB"
                                                   : Math.max(1, Math.round(modelData.size / 1024)) + " KB")
                                            color: Theme.textFaint; font.pixelSize: Theme.fsSmall
                                            elide: Text.ElideMiddle
                                        }
                                    }
                                    TouchButton {
                                        objectName: "usbAdd_" + index
                                        dense: true
                                        text: "Projeye ekle"
                                        color: Theme.actionPrimary
                                        enabled: !app.projectBusy
                                        onClicked: root.askPartNo(modelData.path, modelData.name)
                                    }
                                }
                            }
                        }
                        RowLayout {
                            Layout.fillWidth: true
                            spacing: Theme.gapMin
                            TouchButton {
                                objectName: "usbRescan"
                                Layout.fillWidth: true
                                text: "Yeniden tara"
                                color: Theme.actionNeutral
                                enabled: app.usbState !== "scanning" && app.usbState !== "ejecting"
                                onClicked: app.usbScan()
                            }
                            TouchButton {
                                objectName: "usbEject"
                                Layout.fillWidth: true
                                text: "USB'yi çıkar"
                                color: Theme.actionPrimary
                                enabled: app.usbState !== "scanning" && app.usbState !== "ejecting"
                                         && !app.projectBusy
                                onClicked: app.usbEject()
                            }
                            TouchButton {
                                objectName: "usbBack"
                                Layout.fillWidth: true
                                text: "Parçalara dön"
                                color: Theme.actionNeutral
                                onClicked: root.view = "parts"
                            }
                        }
                    }
                }
            }
        }
    }
}
