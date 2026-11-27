import QtQuick
import QtQuick.Controls.Basic
import QtQuick.Layouts
import "Theme.js" as Theme

// TERMİNAL: haberlesme kaydi + ham komut girisi (Seviye-4 bilgi).
// v2.2: terminal de AYNI hareket yetkisinden gecer (backend sendRaw): PING/STAT/GETPOS/GETID
// serbest, ARR/ALL/MOV/HOME yetki kontrollu, SETID kilitli, taninmayan fiil reddedilir.
// Reddedilen komutun sebebi girisin altinda gosterilir.
// v2.3: ad "TERMİNAL"; ana sayfada dar-uzun sutun (narrow); Pi panelinde fiziksel klavye
// olmadigi icin "Klavye" butonu ekran klavyesini (TextPad) acar.
Rectangle {
    id: root
    property var logModel
    property bool showInput: true
    property bool dense: false          // Bakim ekrani: butonlar giris satirinda
    property bool narrow: false         // Ana sayfa: dar sutun, butonlar alt alta
    property Item textPad: null         // ekran klavyesi (sahibi sayfa)
    property string rejectText: ""      // son reddedilen komutun sebebi
    color: "#050a14"
    radius: Theme.radius
    border.color: Theme.border

    function submit() {
        if (!cmdField.text.length) return
        var r = app.sendRaw(cmdField.text)
        root.rejectText = r
        if (r === "") cmdField.text = ""
    }
    function openPad() {
        if (!root.textPad) return
        root.textPad.open("Terminal komutu", cmdField.text, "Gönder", null, true, 64,
                          function(t) { cmdField.text = t; root.submit() })
    }

    ColumnLayout {
        anchors.fill: parent
        anchors.margins: 8
        spacing: 6

        RowLayout {
            Layout.fillWidth: true
            spacing: Theme.gapMin
            Rectangle { width: 8; height: 8; radius: 4; color: Theme.textFaint }
            Text { text: "TERMİNAL"; color: Theme.textDim; font.bold: true
                font.pixelSize: Theme.fsSmall; font.letterSpacing: 1 }
            Item { Layout.fillWidth: true }
            TouchButton {
                visible: !root.dense && !root.narrow
                text: "Günlüğü temizle"
                color: Theme.panelHi
                onClicked: root.logModel.clear()
            }
        }

        ListView {
            id: list
            Layout.fillWidth: true
            Layout.fillHeight: true
            clip: true
            model: root.logModel
            spacing: 1
            delegate: Text {
                width: list.width
                text: line
                wrapMode: Text.WrapAnywhere
                font.family: "monospace"
                font.pixelSize: Theme.fsSmall
                color: line.indexOf("ALARM") >= 0 ? Theme.alarm
                     : (line.indexOf("HATA") >= 0 || line.indexOf("REDDEDİLDİ") >= 0
                        || line.indexOf("UYARI") >= 0) ? Theme.warn
                     : line.indexOf("→") >= 0 ? Theme.text
                     : Theme.textDim
            }
            onCountChanged: positionViewAtEnd()
            ScrollBar.vertical: ScrollBar { width: 16 }
        }

        // giris satiri (Bakim: tek satirda; ana sayfa: alan tam genislik, butonlar altta)
        RowLayout {
            visible: root.showInput
            Layout.fillWidth: true
            spacing: Theme.gapMin
            TextField {
                id: cmdField
                objectName: "terminalInput"
                Layout.fillWidth: true
                Layout.preferredHeight: (root.dense || root.narrow) ? Theme.touchDense : Theme.inputHeight
                placeholderText: "Komut (ör. STAT:01, PING:01)"
                color: Theme.text
                font.family: "monospace"
                font.pixelSize: Theme.fsButton
                background: Rectangle { radius: Theme.radiusSm; color: "#0b1322"; border.color: Theme.border }
                onAccepted: root.submit()
            }
            TouchButton {
                visible: !root.narrow && root.textPad !== null
                text: "Klavye"
                dense: root.dense
                color: Theme.actionNeutral
                onClicked: root.openPad()
            }
            TouchButton {
                visible: !root.narrow
                text: "Gönder"
                dense: root.dense
                color: Theme.actionPrimary
                onClicked: root.submit()
            }
            TouchButton {
                visible: root.dense
                dense: true
                text: "Günlüğü temizle"
                color: Theme.panelHi
                onClicked: root.logModel.clear()
            }
        }
        RowLayout {
            visible: root.showInput && root.narrow
            Layout.fillWidth: true
            spacing: 8
            TouchButton {
                objectName: "terminalKeyboard"
                Layout.fillWidth: true
                visible: root.textPad !== null
                dense: true
                text: "Klavye"
                color: Theme.actionNeutral
                onClicked: root.openPad()
            }
            TouchButton {
                objectName: "terminalSend"
                Layout.fillWidth: true
                dense: true
                text: "Gönder"
                color: Theme.actionPrimary
                onClicked: root.submit()
            }
        }
        TouchButton {
            visible: root.narrow
            Layout.fillWidth: true
            dense: true
            text: "Günlüğü temizle"
            color: Theme.panelHi
            onClicked: root.logModel.clear()
        }
        Text {
            Layout.fillWidth: true
            visible: root.showInput && root.rejectText.length > 0
            text: "Gönderilmedi: " + root.rejectText
            color: Theme.warn
            font.pixelSize: Theme.fsSmall
            wrapMode: Text.WordWrap
            maximumLineCount: 3
            elide: Text.ElideRight
        }
    }
}
