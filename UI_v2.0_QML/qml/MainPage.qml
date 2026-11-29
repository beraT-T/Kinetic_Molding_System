import QtQuick
import QtQuick.Controls.Basic
import QtQuick.Layouts
import "Theme.js" as Theme

// ANA SAYFA (v2.3)
// Yerlesim: SOLDA dar-uzun TERMİNAL sutunu (tam yukseklik) | sagda PROJE karti + 3D
// onizleme + buyuk MODEL HEDEFLERİ haritasi; en altta AKSIYON CUBUGU (Referans al, BAŞLA).
// "Seçili modüle uygula" kaldirildi (v2.3, kullanici karari): bir modulu tek basina
// uygulamak Bakim ekraninin isidir; ana sayfada yalniz uretim akisi kalir.
// Model artik PROJE icindeki bir PARCA'dan gelir (ProjectPanel); tek dosya secici yok.
Item {
    id: page
    property var logModel
    readonly property int termWidth: 380          // sol terminal sutunu (Main.qml de kullanir)
    property string cardNote: ""                  // parca secimi reddedilirse sebep

    function modList(a) { return (a && a.length) ? a.join(", ") : "—" }

    Connections {
        target: app
        function onActiveSlavesChanged() { page.recheck() }
        function onModelChanged() { page.cardNote = ""; page.recheck() }
        function onSessionChanged() { page.recheck() }
    }

    // Haritadan modul ayrintisi (hucreler < 80 px -> buyuk hucreli ayrinti penceresi)
    ModuleDetail { id: moduleDetail; objectName: "moduleDetail" }

    // Hareket baslatmadan once onay (fiziksel makine hareket edecek).
    // Onay metni: proje/parca, modul listesi, motor sayisi. "Vazgeç" yalniz pencereyi
    // kapatir; hicbir hareketi iptal etmez (bu arayuzden hareket durdurulamaz).
    // K32: pencerede GOSTERILEN baglam (modul listesi, model, baglanti oturumu) acilista
    // saklanir; degisirse pencere kapatilir ve backend de onaylanan baglamla calistirir.
    function sameList(a, b) {
        if (!a || !b || a.length !== b.length) return false
        for (var i = 0; i < a.length; i++) if (a[i] !== b[i]) return false
        return true
    }
    function contextChange() {
        var d = confirmDialog
        if (d.session !== app.sessionId) return "bağlantı değişti"
        if (!page.sameList(d.mods, app.activeSlaves)) return "bulunan modül listesi değişti"
        if (d.action === "production" && d.modelId !== app.modelId) return "yüklü model değişti"
        return ""
    }
    function recheck() {
        if (!confirmDialog.visible) return
        var why = page.contextChange()
        if (why.length) {
            confirmDialog.visible = false
            app.logUi("Onay penceresi kapatıldı: " + why + " (komut gönderilmedi)")
        }
    }
    onVisibleChanged: if (!visible && confirmDialog.visible) {
        confirmDialog.visible = false
        app.logUi("Onay penceresi kapatıldı: STL Kontrol ekranından çıkıldı (komut gönderilmedi)")
    }

    AppDialog {
        id: confirmDialog
        objectName: "mainConfirm"
        property string action: ""
        property var mods: []
        property int modelId: 0
        property int session: -1
        property bool plane: false            // referans: duzlemle indirme kipi (v2.3.2)
        function ask(what) {
            confirmDialog.action = what
            var p = app.productionPlan
            confirmDialog.mods = p.modules ? p.modules.slice() : []
            confirmDialog.modelId = app.modelId
            confirmDialog.session = app.sessionId
            var mods = "Modüller: " + page.modList(p.modules) + " (" + p.motors + " motor)"
            var exp = p.expectedConfigured
                      ? ("Beklenen modüller (machine.json): " + page.modList(p.expected) + ".")
                      : ("Beklenen modül listesi YAPILANDIRILMADI: yalnız taramada bulunan modüller " +
                         "hareket eder. Takılı bütün modüllerin listede olduğunu kontrol edin.")
            var what2 = p.partNo ? ("Proje: " + p.project + "\nParça: " + p.model) : ("Model: " + p.model)
            var stop = "\nBu arayüzden hareket durdurulamıyor. Kalıp alanını boşaltın."
            if (what === "production") {
                if (p.needHome && p.needHome.length > 0)
                    show("Üretimi başlat: önce referans",
                         what2 + "\n" + mods + "\n" + exp + "\n\n" +
                         "Referansı olmayan modül var (" + page.modList(p.needHome) + "). Önce bütün " +
                         "listelenen modüllerde referans alınacak, ardından parça şekli uygulanacak " +
                         "(toplam ~5 dk'ya kadar)." + stop,
                         "Referans al ve başla", "Vazgeç", Theme.warn)
                else
                    show("Üretimi başlat",
                         what2 + "\n" + mods + "\n" + exp + "\n\n" +
                         "Bütün modüllerde referans alma tamamlandı (firmware bildirimi); doğrudan " +
                         "parça şekli uygulanacak (~150 sn'ye kadar)." + stop,
                         "Başla", "Vazgeç", Theme.actionStart)
            }
            else {
                var ph = p.planeHome
                confirmDialog.plane = !!(ph && ph.enabled)
                if (confirmDialog.plane)
                    show("Referans al: düzlemle indirme",
                         mods + "\nYukarıdan inen bir düzlem gibi: önce en yüksek motorlar iner, " +
                         "alttakiler düzlem kendilerine gelene kadar bekler (" + ph.stages +
                         " aşama, " + ph.step + " mm adım, en yüksek " + ph.top + " mm). " +
                         "Düzlem en alta inince referans alınır. Tahmini süre ~" +
                         Math.max(1, Math.ceil(ph.estimateS / 60)) + " dk." + stop,
                         "Referans al", "Vazgeç", Theme.warn)
                else
                    show("Referans al",
                         mods + "\nBütün motorlar geri çekilip referans alacak (~150 sn'ye kadar)." + stop,
                         "Referans al", "Vazgeç", Theme.warn)
            }
        }
        onAccepted: {
            var why = page.contextChange()
            if (why.length) {
                app.logUi("Onay bağlamı değişti (" + why + "); komut gönderilmedi")
                return
            }
            if (action === "production") app.startProductionConfirmed(mods, modelId)
            else app.startHomeAllConfirmedMode(mods, plane)
        }
    }

    RowLayout {
        anchors.fill: parent
        anchors.margins: 16
        spacing: 16

        // ---------- SOL: TERMİNAL (dar, tam yukseklik; Seviye-4 bilgi) ----------
        // NOT: RowLayout icinde sabit genislik icin min=max (yalniz preferredWidth tutmaz).
        Terminal {
            objectName: "mainTerminal"
            Layout.preferredWidth: page.termWidth
            Layout.minimumWidth: page.termWidth
            Layout.maximumWidth: page.termWidth
            Layout.fillHeight: true
            narrow: true
            logModel: page.logModel
            textPad: textPad
        }

        ColumnLayout {
            Layout.fillWidth: true
            Layout.fillHeight: true
            spacing: 14

            RowLayout {
                Layout.fillWidth: true
                Layout.fillHeight: true
                spacing: 16

                // ---------- PROJE karti + 3D onizleme ----------
                ColumnLayout {
                    Layout.fillWidth: true
                    Layout.minimumWidth: 520
                    Layout.fillHeight: true
                    spacing: 14

                    Rectangle {
                        objectName: "projectCard"
                        Layout.fillWidth: true
                        Layout.preferredHeight: Theme.touchMin + 28 + infoLine.implicitHeight + 6
                        radius: Theme.radius
                        color: Theme.panel
                        border.color: app.modelState === "error" ? Theme.warn : Theme.border
                        ColumnLayout {
                            anchors.fill: parent
                            anchors.margins: 14
                            spacing: 6
                            RowLayout {
                                Layout.fillWidth: true
                                spacing: Theme.gapMin
                                Column {
                                    Layout.preferredWidth: 230
                                    Layout.maximumWidth: 230
                                    spacing: 4
                                    Text { text: "PROJE"; color: Theme.textDim; font.bold: true
                                        font.pixelSize: Theme.fsSmall; font.letterSpacing: 1 }
                                    Text {
                                        objectName: "projectTitle"
                                        width: 230
                                        text: app.projectName.length ? app.projectName : "Proje açılmadı"
                                        color: app.projectName.length ? Theme.text : Theme.warn
                                        font.bold: true; font.pixelSize: Theme.fsBody
                                        elide: Text.ElideRight
                                    }
                                }
                                // parca secimi: her parca >= 80 px dokunma hedefi
                                Item {
                                    Layout.fillWidth: true
                                    Layout.preferredHeight: Theme.touchMin
                                ListView {
                                    id: chips
                                    objectName: "partChips"
                                    anchors.fill: parent
                                    orientation: ListView.Horizontal
                                    spacing: 10
                                    clip: true
                                    model: app.projectParts
                                    delegate: Rectangle {
                                        required property var modelData
                                        required property int index
                                        objectName: "partChip_" + index
                                        readonly property bool loaded: app.partNo === modelData.no
                                        readonly property bool loading: app.loadingPartNo === modelData.no
                                        width: Math.max(130, chipCol.implicitWidth + 36)
                                        height: Theme.touchMin
                                        radius: Theme.radiusSm
                                        color: loaded ? Theme.selection : Theme.panelHi
                                        border.color: loading ? Theme.warn
                                                     : !modelData.exists ? Theme.warn : Theme.border
                                        border.width: loading ? 2 : 1
                                        opacity: app.modelBlockReason === "" || loaded ? 1.0 : 0.6
                                        Column {
                                            id: chipCol
                                            anchors.centerIn: parent
                                            spacing: 2
                                            Text {
                                                anchors.horizontalCenter: parent.horizontalCenter
                                                text: modelData.no
                                                color: "#ffffff"; font.bold: true
                                                font.pixelSize: Theme.fsButton; font.family: Theme.fontMono
                                            }
                                            Text {
                                                anchors.horizontalCenter: parent.horizontalCenter
                                                text: loading ? "hesaplanıyor…"
                                                      : !modelData.exists ? "dosya yok" : modelData.name
                                                color: (loading || !modelData.exists) ? Theme.warn : Theme.textDim
                                                font.pixelSize: Theme.fsSmall
                                                width: Math.min(implicitWidth, 160)
                                                elide: Text.ElideRight
                                            }
                                        }
                                        MouseArea {
                                            anchors.fill: parent
                                            onClicked: {
                                                if (parent.loaded) return
                                                page.cardNote = app.selectPart(modelData.no)
                                            }
                                        }
                                    }
                                }
                                Text {
                                    objectName: "partsEmpty"
                                    anchors.fill: parent
                                    verticalAlignment: Text.AlignVCenter
                                    visible: chips.count === 0
                                    text: app.projectName.length
                                          ? "Parça yok — 'Projeler' içinden USB'den veya dosyadan parça ekleyin."
                                          : "'Projeler' ile bir proje açın veya yeni proje oluşturun."
                                    color: Theme.textFaint; font.pixelSize: Theme.fsBody
                                    wrapMode: Text.WordWrap
                                    maximumLineCount: 2
                                    elide: Text.ElideRight
                                }
                                }
                                TouchButton {
                                    objectName: "btnProjects"
                                    text: "Projeler"
                                    color: Theme.actionPrimary
                                    onClicked: projectPanel.open()
                                }
                            }
                            // model durumu + donusum seffafligi (3b) / parca secimi sebebi
                            Text {
                                id: infoLine
                                objectName: "modelInfoLine"
                                Layout.fillWidth: true
                                wrapMode: Text.WordWrap
                                maximumLineCount: 2
                                elide: Text.ElideRight
                                font.pixelSize: Theme.fsSmall
                                readonly property var mi: app.modelInfo
                                readonly property int clipped: (mi.clipped_low || 0) + (mi.clipped_high || 0)
                                color: page.cardNote.length || app.modelState === "error" ||
                                       (app.modelState === "ready" && (mi.filled > 0 || clipped > 0))
                                       ? Theme.warn : Theme.textDim
                                text: page.cardNote.length ? ("Parça seçilemedi: " + page.cardNote)
                                    : app.modelState === "loading" ? ("Hesaplanıyor: " + app.loadingName + " …")
                                    : app.modelState === "error"
                                      ? ("Yüklenemedi: " + app.loadingName + " — dosya STL olarak okunamadı " +
                                         "veya hesaplanamadı; yüklü model yok. " + app.modelError)
                                    : app.modelState === "ready"
                                      ? ("Yüklü: " + app.modelName + "  ·  " +
                                         ((mi.filled > 0 || clipped > 0) ? "⚠ " : "") +
                                         "model dışında en yüksek değerle doldurulan: " + (mi.filled || 0) +
                                         " hücre · " + app.safeMinMm + "–" + app.safeMaxMm +
                                         " mm sınırına kırpılan: " + clipped + " hücre · en büyük komşu farkı: " +
                                         (mi.max_neighbor || 0) + " mm (membran sınırı tanımlı değil)")
                                    : "Parça seçilmedi"
                            }
                        }
                    }

                    // 3D onizleme
                    Rectangle {
                        Layout.fillWidth: true
                        Layout.fillHeight: true
                        radius: Theme.radius
                        color: Theme.panel
                        border.color: Theme.border
                        clip: true
                        ColumnLayout {
                            anchors.fill: parent
                            anchors.margins: 10
                            spacing: 6
                            RowLayout {
                                Layout.fillWidth: true
                                Text { text: "3D ÖNİZLEME — model hedefleri"
                                    Layout.fillWidth: true
                                    elide: Text.ElideRight
                                    color: Theme.textDim; font.bold: true
                                    font.pixelSize: Theme.fsSmall; font.letterSpacing: 1 }
                                // model istatistikleri (monospace - sutun hizasi)
                                Text {
                                    objectName: "modelStats"
                                    visible: app.stats && app.stats.min !== undefined
                                    text: visible ? ("MİN " + app.stats.min + " · MAKS " + app.stats.max +
                                                     " · ORT " + app.stats.mean + " mm") : ""
                                    color: Theme.text; font.bold: true
                                    font.pixelSize: Theme.fsBody; font.family: Theme.fontMono
                                }
                            }
                            Surface3D {
                                Layout.fillWidth: true
                                Layout.fillHeight: true
                            }
                        }
                    }
                }

                // ---------- SAG: model hedef haritasi (KARE; genislik yukseklikten) ----------
                Rectangle {
                    id: mapPanel
                    objectName: "mapPanel"
                    readonly property int side: Math.max(240, height - 28 - mapHead.implicitHeight - 10)
                    Layout.fillHeight: true
                    Layout.preferredWidth: side + 112
                    Layout.minimumWidth: side + 112
                    Layout.maximumWidth: side + 112
                    radius: Theme.radius
                    color: Theme.panel
                    border.color: Theme.border
                    ColumnLayout {
                        anchors.fill: parent
                        anchors.margins: 14
                        spacing: 10
                        Column {
                            id: mapHead
                            Layout.fillWidth: true
                            spacing: 4
                            Text {
                                width: parent.width
                                text: "MODEL HEDEFLERİ — ölçülen konum değildir"
                                color: Theme.textDim; font.bold: true
                                font.pixelSize: Theme.fsSmall; font.letterSpacing: 1
                                elide: Text.ElideRight
                            }
                            Text {
                                width: parent.width
                                text: "Modül ayrıntısı (hedef ve son ölçüm) için haritaya dokunun"
                                color: Theme.textFaint; font.pixelSize: Theme.fsSmall
                                elide: Text.ElideRight
                            }
                        }
                        // Harita KARE (12x12) + yaninda renk olcegi (legend)
                        Item {
                            id: mapArea
                            Layout.fillWidth: true
                            Layout.fillHeight: true
                            Row {
                                anchors.centerIn: parent
                                spacing: Theme.gapMin
                                Heatmap {
                                    id: hm
                                    objectName: "heatmap"
                                    onModuleTapped: function(s) { moduleDetail.open(s) }
                                    width: Math.max(120, Math.min(mapArea.width - 84, mapArea.height))
                                    height: width
                                }
                                // renk olcegi: renk tek basina sayi okutmaz -> etiketli rampa
                                Item {
                                    width: 68
                                    height: hm.height
                                    Rectangle {
                                        id: ramp
                                        width: 26; height: parent.height
                                        anchors.left: parent.left
                                        border.color: Theme.border; border.width: 1
                                        gradient: Gradient {
                                            GradientStop { position: 0.0;  color: Theme.heat(600, 600) }
                                            GradientStop { position: 0.25; color: Theme.heat(450, 600) }
                                            GradientStop { position: 0.5;  color: Theme.heat(300, 600) }
                                            GradientStop { position: 0.75; color: Theme.heat(150, 600) }
                                            GradientStop { position: 1.0;  color: Theme.heat(0, 600) }
                                        }
                                    }
                                    Repeater {
                                        model: [600, 450, 300, 150, 0]
                                        delegate: Text {
                                            required property int modelData
                                            required property int index
                                            x: ramp.width + 6
                                            y: (index / 4) * (ramp.height - font.pixelSize)
                                            text: modelData
                                            color: Theme.textDim
                                            font.pixelSize: Theme.fsSmall
                                            font.family: Theme.fontMono
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
            }

            // ---------- AKSIYON CUBUGU (en altta, sabit yer) ----------
            // Yukseklik hareket bandi (BusyOverlay) kadar: bant bu cubugun ustune biner,
            // harita ve 3D gorunur kalir.
            Rectangle {
                Layout.fillWidth: true
                Layout.preferredHeight: Math.max(Theme.btnHeightXl + 28, 190)
                radius: Theme.radius
                color: Theme.panel
                border.color: Theme.border
                RowLayout {
                    anchors.fill: parent
                    anchors.margins: 14
                    spacing: Theme.gapMin

                    Text {
                        objectName: "moduleSummary"
                        Layout.fillWidth: true
                        Layout.fillHeight: true
                        verticalAlignment: Text.AlignVCenter
                        wrapMode: Text.WordWrap
                        maximumLineCount: 4
                        elide: Text.ElideRight
                        text: "Bulunan modüller: " + page.modList(app.activeSlaves) +
                              (app.lostModules.length
                               ? ("\nCEVAP VERMEYEN (bu oturumda görülmüş): " + page.modList(app.lostModules))
                               : "") +
                              (app.expectedModules.length
                               ? ("\nBeklenen: " + page.modList(app.expectedModules))
                               : "\nBeklenen liste yapılandırılmadı")
                        color: app.lostModules.length ? Theme.warn : Theme.textDim
                        font.bold: app.lostModules.length > 0
                        font.pixelSize: Theme.fsSmall
                        font.family: Theme.fontMono
                    }
                    // Sadece referans alma
                    ActionButton {
                        objectName: "btnHomeAll"
                        Layout.fillWidth: false
                        Layout.preferredWidth: 330
                        text: "Referans al"; subText: "bulunan bütün modüller"
                        color: Theme.actionWarn
                        enabled: app.homeAllBlockReason === ""
                        disabledReason: app.homeAllBlockReason
                        onClicked: confirmDialog.ask("home")
                    }
                    // Ana uretim akisi. IEC 60204-1: start AKTUATORU yesil olabilir.
                    // Tehlikeli hareketi baslatan tek kontrol -> en buyuk hedef (~25 mm).
                    ActionButton {
                        objectName: "btnStart"
                        Layout.fillWidth: false
                        Layout.preferredWidth: 460
                        text: "BAŞLA"; subText: "referans + parça şeklini uygula"
                        color: Theme.actionStart
                        implicitHeight: Theme.btnHeightXl
                        enabled: app.productionBlockReason === ""
                        disabledReason: app.productionBlockReason
                        onClicked: confirmDialog.ask("production")
                    }
                }
            }
        }
    }

    // Proje / parca yonetimi (sayfa ustu; durum seridi ve sonuc pencereleri gorunur kalir)
    ProjectPanel { id: projectPanel; objectName: "projectPanel"; textPad: textPad }
    // Ekran klavyesi (proje adi, parca no, terminal komutu)
    TextPad { id: textPad; objectName: "textPad" }
}
