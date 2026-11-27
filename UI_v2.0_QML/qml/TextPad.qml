import QtQuick
import QtQuick.Controls.Basic
import QtQuick.Layouts
import "Theme.js" as Theme

// EKRAN KLAVYESI (v2.3): Pi kiosk'ta fiziksel klavye yok. Proje adi, parca no ve
// terminal komutu icin Turkce harfli alfanumerik tus takimi. K13 korunur: Qt
// VirtualKeyboard eklenmez (yeni bagimlilik yok; cage/Wayland altinda giris yontemi
// riski yok). NumPad ile ayni gorunum ve ayni kural: "Vazgeç" yalniz kapatir.
//
// Kullanim: open(baslik, ilkMetin, kabulMetni, dogrulayici, buyukHarf, enUzun, geriCagri)
//   dogrulayici(text) -> "" (gecerli) veya sebep; null = dogrulama yok.
//   geriCagri(text) kabul edilince cagrilir (pencere once kapanir).
// Turkce buyuk/kucuk: I <-> ı, İ <-> i (Latin kurali degil).
Item {
    id: root
    anchors.fill: parent
    visible: false
    z: 1980

    property string title: ""
    property string entry: ""
    property string acceptText: "Kaydet"
    property bool upper: true
    property int maxLen: 40
    property var validator: null
    property var _cb: null
    readonly property string err: (root.validator && root.entry.length) ? root.validator(root.entry) : ""

    function open(t, initial, accept, validatorFn, upperCase, maxLength, cb) {
        root.title = t || ""
        root.entry = initial || ""
        root.acceptText = accept || "Kaydet"
        root.validator = validatorFn || null
        root.upper = upperCase === undefined ? true : !!upperCase
        root.maxLen = maxLength || 40
        root._cb = cb || null
        root.visible = true
    }
    function close() { root.visible = false; root._cb = null }
    function key(k) { if (root.entry.length < root.maxLen) root.entry += k }
    function back() { root.entry = root.entry.substring(0, root.entry.length - 1) }
    function shown(k) {                      // tus uzerinde gorunen (gecerli kip)
        if (root.upper || k.length !== 1) return k
        if (k === "I") return "ı"
        if (k === "İ") return "i"
        return k.toLowerCase()
    }
    function accept() {
        var cb = root._cb, t = root.entry.trim()
        root.visible = false
        root._cb = null
        if (cb) cb(t)
    }

    readonly property var rows: [
        ["1", "2", "3", "4", "5", "6", "7", "8", "9", "0", "-", "_"],
        ["Q", "W", "E", "R", "T", "Y", "U", "I", "O", "P", "Ğ", "Ü"],
        ["A", "S", "D", "F", "G", "H", "J", "K", "L", "Ş", "İ", ":"],
        ["Z", "X", "C", "V", "B", "N", "M", "Ö", "Ç", ".", ",", "/"]
    ]

    Rectangle {
        anchors.fill: parent
        color: "#cc000000"
        MouseArea { anchors.fill: parent }
    }

    Rectangle {
        id: box
        objectName: "textBox"
        anchors.centerIn: parent
        width: Math.min(parent.width - 32, 1500)
        height: Math.min(parent.height - 16, body.implicitHeight + 32)
        radius: Theme.radius
        color: Theme.panel
        border.color: Theme.border
        border.width: 2

        ColumnLayout {
            id: body
            anchors.fill: parent
            anchors.margins: 16
            spacing: 10

            RowLayout {
                Layout.fillWidth: true
                spacing: Theme.gapMin
                Text {
                    Layout.preferredWidth: 360
                    text: root.title
                    color: Theme.text; font.bold: true; font.pixelSize: Theme.fsTitle
                    elide: Text.ElideRight
                }
                Rectangle {
                    Layout.fillWidth: true
                    Layout.preferredHeight: Theme.touchDense
                    radius: Theme.radiusSm
                    color: Theme.panelHi
                    border.color: root.err.length ? Theme.warn : Theme.border
                    border.width: 2
                    Text {
                        objectName: "textEntry"
                        anchors.fill: parent
                        anchors.leftMargin: 14; anchors.rightMargin: 14
                        verticalAlignment: Text.AlignVCenter
                        text: root.entry + "▏"
                        color: Theme.text; font.bold: true
                        font.pixelSize: Theme.fsTitle; font.family: Theme.fontMono
                        elide: Text.ElideLeft
                    }
                }
            }
            Text {
                Layout.fillWidth: true
                text: root.err.length ? root.err : (root.entry.length + " / " + root.maxLen + " karakter")
                color: root.err.length ? Theme.warn : Theme.textDim
                font.pixelSize: Theme.fsSmall
                elide: Text.ElideRight
            }

            Repeater {
                model: root.rows
                delegate: RowLayout {
                    required property var modelData
                    Layout.fillWidth: true
                    spacing: 8
                    Repeater {
                        model: modelData
                        delegate: TouchButton {
                            required property string modelData
                            objectName: "textKey_" + modelData
                            Layout.fillWidth: true
                            Layout.preferredWidth: 100
                            dense: true
                            text: root.shown(modelData)
                            color: Theme.panelHi
                            onClicked: root.key(root.shown(modelData))
                        }
                    }
                }
            }

            RowLayout {
                Layout.fillWidth: true
                spacing: 8
                TouchButton {
                    objectName: "textCase"
                    Layout.preferredWidth: 170
                    dense: true
                    text: root.upper ? "abc" : "ABC"
                    color: Theme.actionNeutral
                    onClicked: root.upper = !root.upper
                }
                TouchButton {
                    objectName: "textSpace"
                    Layout.fillWidth: true
                    dense: true
                    text: "Boşluk"
                    color: Theme.panelHi
                    onClicked: root.key(" ")
                }
                TouchButton {
                    objectName: "textBack"
                    Layout.preferredWidth: 130
                    dense: true
                    text: "Sil"
                    color: Theme.actionNeutral
                    onClicked: root.back()
                }
                TouchButton {
                    objectName: "textClear"
                    Layout.preferredWidth: 150
                    dense: true
                    text: "Temizle"
                    color: Theme.actionNeutral
                    onClicked: root.entry = ""
                }
                TouchButton {
                    objectName: "textCancel"
                    Layout.preferredWidth: 150
                    dense: true
                    text: "Vazgeç"
                    color: Theme.actionNeutral
                    onClicked: root.close()
                }
                TouchButton {
                    objectName: "textAccept"
                    Layout.preferredWidth: 260
                    dense: true
                    text: root.acceptText
                    color: Theme.actionPrimary
                    enabled: root.entry.trim().length > 0 && root.err.length === 0
                    disabledReason: root.err.length ? "geçersiz" : ""
                    onClicked: root.accept()
                }
            }
        }
    }
}
