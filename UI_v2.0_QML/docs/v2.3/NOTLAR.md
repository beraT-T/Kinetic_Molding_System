# UI v2.3 — proje/parça, USB içe aktarma, ana sayfa yerleşimi

> Kaynak: kullanıcının 2026-11-27 panel (`--demo`) geri bildirimi. Dal: `ui_v2.3`
> (`claude/ui-v2.2-bulgu-duzeltme` + Master port commit'i `a066943` üzerine). v2.2'nin hareket,
> gözetim, alarm ve onay kurallarına **dokunulmadı**; bu tur sunum + model kaynağı.

## Ne değişti

| İstek | Yapılan |
|---|---|
| USB'deki STL'ler görünmüyor (acil) | Sebep: Pi OS Lite'ta USB otomatik bağlanmıyor. `backend/usb_media.py`: `lsblk` → `udisksctl mount -o ro` (salt okunur) → `.stl` tara (macOS `._` dosyaları ve sistem klasörleri atlanır, derinlik 4) → kopyala → `udisksctl unmount`. Bellekte hiçbir dosya değişmez. |
| STL seçince yalnız o model yer alıyor; çok parçalı kalıp için proje + parça no | `backend/projects.py`: proje = ad + parça listesi; parça no serbest metin (`P-01`, `A3`), proje içinde benzersiz (Türkçe büyük/küçük duyarsız). STL proje klasörüne **kopyalanır** (bellek çıkarılınca proje bozulmaz). `proje.json` atomik yazılır (geçici dosya + fsync + replace). Son açılan proje açılışta açılır; parça **yüklenmez** (operatör seçer). |
| "Seçili modüle uygula" saçma | Ana sayfadan kaldırıldı (hedef modül seçicisiyle birlikte). Tek modülü uygulamak Bakım ekranının işi. Backend yolu (`startSendSelected`) ve yetkisi duruyor. |
| 3D önizleme güzel; model hedefleri büyüsün | Harita karesi yüksekliğe göre boyutlanır; aksiyon çubuğu tek satıra indi → 1080p'de harita ≈ 470 px (v2.2: ≈ 340 px). 3D'nin üstünde MİN/MAKS/ORT. |
| "Haberleşme günlüğü" amatör → "Terminal"; en solda ince-uzun | `TERMİNAL`, ana sayfada solda 380 px tam yükseklik sütun. Hareket bandı (BusyOverlay) ana sayfada terminali örtmez. |
| (Gerekli) Ekranda harf yazmak | `qml/TextPad.qml`: Türkçe harfli ekran klavyesi (I↔ı, İ↔i). Proje adı, parça no, terminal komutu ("Klavye" butonu; Bakım terminalinde de). Qt VirtualKeyboard eklenmedi (K13). |

## Kararlar (v2.3) — ONAY BEKLİYOR

| # | Konu | Seçilen | Gerekçe / alternatif |
|---|---|---|---|
| K36 | Model kaynağı | Ana sayfada tek dosya seçici yok; model yalnız projedeki parçadan. Dosya seçici "Dosyadan parça ekle" içinde. | Tek kavram (proje). Alternatif: "Tek dosya aç" ayrıca kalsın. |
| K37 | Parça no | Serbest metin, 1–16 karakter, harf/rakam/`.`/`-`/`_`, boşluk yok; proje içinde benzersiz (Türkçe büyük/küçük duyarsız). Öneri: sıradaki boş `P-NN`. | Kullanıcı seçimi (serbest metin). |
| K38 | Dosya kopyalama | STL proje klasörüne kopyalanır; ≤ 200 MB; kopya boyut doğrulanır. Proje kaydı yazılamazsa kopya silinir. | USB çıkarılınca proje bozulmasın. |
| K39 | Proje/parça değiştirme kilidi | İşlem sürerken veya model hesaplanırken proje açma/oluşturma, parça seçme ve **yüklü** parçayı kaldırma kapalı. Başka proje açılınca yüklü model boşaltılır. | Haritadaki ile uygulanan şekil ayrışmasın (K24'ün devamı). |
| K40 | Parça kaldırma | Onaylı; projeden ve proje klasöründeki kopyadan silinir; USB'deki asıl dosyaya dokunulmaz. Yüklü parça kaldırılırsa model boşalır. | — |
| K41 | USB bağlama | Yalnız **salt okunur**; yalnız uygulamanın bağladıklarını çıkarır; panel kapatılırken tarama sonucu açık kalan bellek çıkarılır. | Bellekte değişiklik olmasın; operatör belleği güvenle çeker. |
| K42 | Son açılan proje | Açılışta açılır, parça yüklenmez. | Yanlış parçayla BAŞLA riski olmasın. |
| K43 | Ekran klavyesi tuşu | 64 px (`touchDense`) — 12 tuş/satır 1080p'ye sığsın diye. | Bakım ekranındaki bilinçli sapmanın aynısı. Alternatif: 80 px, satır başına daha az tuş. |
| K44 | Ana sayfa yerleşimi | Solda 380 px TERMİNAL (tam yükseklik); aksiyon çubuğu 190 px (hareket bandı kadar). | Kullanıcı seçimi ("en solda dar dikey sütun"). |

## STL → 12×12 dönüşümü (sorulan; DEĞİŞMEDİ)

`stl_interpolator.py` (Web_UI'dan beri aynı): XY sınır kutusu 12×12'ye **gerilir** (gerçek mm ölçeği
yok); her noktada STL'in **bütün** köşe noktalarından doğrusal interpolasyon (alt yüzey dahil); izdüşüm
dışı en yüksek Z ile dolar; ortalama **300 mm**'ye kaydırılır; 10–590'a kırpılır. 70 mm kamber →
motorlar arası ~70 mm fark korunur, ama mutlak seviye 300 civarına taşınır. Mutlak seviye / gerçek XY
ölçeği / yalnız üst yüzey seçenekleri kullanıcı kararını bekliyor (ayrı tur).

## Testler (donanımsız)

`cd UI_v2.0_QML && QT_QPA_PLATFORM=offscreen venv/bin/python3 -m unittest discover -s tests -v`
- Yeni: `test_projects.py` (25: depo, USB sahte komut çalıştırıcı, Controller entegrasyonu).
- `qmlui_tests.py` (16): v2.3 yerleşim 1920×1080 (SİMÜLASYON bandı dahil/değil), dokunarak proje
  oluşturma + parça seçme, aynı adlı proje reddi, klavye Türkçe küçük harf + terminalden `PING:01`.
  `ZzNoQmlWarningsTest` artık gerçekten en sonda koşar (önceden ortadaydı).
- Testler kullanıcının gerçek `~/kalip_projeler` klasörüne dokunmaz (`tests/support.py`).
- Sandbox'ta PySide6 6.8.0.2 ile koşuldu (Mac/Pi 6.11.1); Mac'te tekrar koşulmalı.

## PANELDE TEST (Pi, `--demo` yeterli — USB ve proje gerçek dosya sistemi kullanır)

1. Ana sayfa: solda TERMİNAL tam yükseklik; harita belirgin büyük; BAŞLA/Referans al tek satırda.
2. Projeler → Yeni proje → klavyeyle ad → Oluştur. Klavye tuşlarına eldivenle isabet (64 px).
3. USB belleği tak → USB'den parça ekle → `AyTaCHe` içindeki `kamber_orta_70mm.stl` listede →
   Projeye ekle → parça no (öneri P-01) → eklendi. Bağlama izni hatası çıkarsa çıktıyı ilet
   (kiosk tty1 aktif oturum olmalı; SSH'tan çalıştırılan uygulamada beklenen hata).
4. USB'yi çıkar → "USB belleği çıkarabilirsiniz" → belleği çek → parça hâlâ projede, seçilebiliyor.
5. Ana sayfada parça çipine dokun → hesaplanıyor → yüklü; 3D ve harita doluyor; satırda "Yüklü: P-01 · …".
6. Terminal → Klavye → `STAT:01` → Gönder (gerçek bağlantıda). Bakım terminalinde de Klavye var.
7. Hareket sırasında (yalnız `--demo`): parça çipleri ve Projeler içindeki "Bu parçayı yükle" kapalı;
   hareket bandı terminali örtmüyor.

## Panel bulguları ve düzeltmeler (2026-11-28)

| Bulgu (panelde) | Sebep | Düzeltme |
|---|---|---|
| 3D sürükleyince dönmüyor (1) | `OrbitCameraController` View3D'nin içinde 0×0 kalıyordu; olay almıyordu. | View3D'nin üstüne, aynı boyutta (`0b25f31`). |
| 3D hâlâ dönmüyor (2) | Kamera, döndürülen `originNode`'un **kardeşiydi**; denetleyici origin'i döndürüyor ama kamera yerinde kalıyordu. İlk test yalnız origin dönüşüne baktığı için kaçırdı. | Kamera origin'in çocuğu (aynı başlangıç bakışı). Test artık **kameranın sahne konumunu** ölçüyor; eski düzende kırmızı olduğu doğrulandı. |
| Harita "Satır 0 · Sütun 0" | İç indeks gösteriliyordu. | Operatöre 1'den. |
| USB takılı değilken 2 dosya bulundu; "USB'yi çıkar" listeyi sildi | Pi'nin SD kartı lsblk'da HOTPLUG=1; "hotplug = USB" varsayımı SD kartın kökünü (`/`) taradı → `~/stl/kamber_orta_70mm.stl` ve repo içindeki `surface_2.stl`. Çıkar hiçbir şeyi çıkarmadı/silmedi (yalnız uygulamanın bağladıklarını çıkarır), yalnız liste temizlendi. | Yalnız `TRAN=usb` disk; mmcblk/nvme/zram/loop hariç; sistem bağlama noktası (`/`, `/boot*`, …) taşıyan disk tümden hariç; mevcut bağlama yalnız `/media`, `/run/media`, `/mnt` altındaysa kullanılır. 4 yeni test. |

## v2.3.1 — gerçek donanım ilk bağlantı sonrası (2026-11-28, kullanıcı kararı)

İlk bağlantıda kutular test cihazından kalma `F` durumları taşıyordu; K15/K16 yüzünden tek bir
arızalı motor (Modül 11 / Motor 8) bütün makineyi kilitledi, kurtarma için enerji kesmek gerekti.
Kullanıcı test aşamasında bu kilitlerin kaldırılmasını istedi; kapsamlı biçimde gevşetildi:

| # | Karar | Önceki | Yeni |
|---|---|---|---|
| K45 | Arıza (F) kilidinin kapsamı (K16'nın F kısmı) | Herhangi bir modülde F → BÜTÜN hareket kilitli | F yalnız **kendi modülünü** kilitler. Kapsamında arızalı modül olan işlem (BAŞLA dahil) yine kapalı. Başka modülde hareket sürüyorsa genel hareket kilidi (`_motion_issue`) aynen geçerli. U2/COMM/SYNC/LINK/DATA uyarıları global kalır. |
| K46 | Arızadan kurtarma (K15) | F varken referans dahil her şey kilitli; enerji kesmek gerekir | Arıza "Uyarıyı gördüm" ile **onaylandıysa** o modüle (veya bütün modüllere) **referans alma** serbest. Firmware HOME komutuyla ARIZA'dan çıkar. Not: motoru/encoder'ı çalışmayan sokette referans "tamamlandı" görünebilir (encoder durdu = dipte; Bulgu 12) — sonraki hareket yine arızaya düşer. |
| K47 | Bütün modüller aynı hedefe | Yok (yalnız tek modül 300 mm) | Bakım → "Bütün modülleri hedefe götür": tuş takımı (10–590) → onay → **tek işlem**, modüller birlikte (her modülde 1 sn kademeli). Aktif arızası olan modüller **hariç** ve onayda listelenir. Modülün tamamına referans şart. Onay bağlamı (modül listesi, oturum) K32 gibi. |

Testler: `tests/test_maintenance_v231.py` (7), `qmlui_tests.AllModulesUiTest`.
Bakım kılavuz metni kısaltıldı (yeni buton 1080p'ye sığsın; aralık tuş takımında yazıyor).

## v2.3.2 — düzlemle indirme (2026-11-29, kullanıcı isteği; firmware değişmedi)

| # | Karar |
|---|---|
| K48 | Bilinen ve doğrulanmış bir şekilden "Referans al" → **düzlemle indirme**: yukarıdan `PLANE_STEP_MM` (75) adımlarla inen bir düzlem; her aşamada yalnız düzlemin ÜSTÜNDEKİ motorların modüllerine `ARR` gider (hedef = min(şekil, düzlem)); düzlemin altındaki motorlar **kendi son hedeflerini aynen** alır → firmware hatası STOP_BAND içinde, hareket yok. Düzlem en alta inince normal `HOME`. Koşul: her modül referanslı, son hedefler biliniyor (10–590), son durum tam ve her motor hedefinde; arıza (F) varsa düz `HOME`. Onay penceresi hangi kipi gösterdiyse o çalışır (`startHomeAllConfirmedMode`, K32). Süre: 2 modül/590 mm'den sahte saatte 215 sn (düz HOME ~160 sn); 16 modülde aşama başına ~16 sn ek doğrulama. `hmi_config.PLANE_HOME_ENABLED` ile kapatılabilir. |

Neden: firmware her modülde motorları 1 sn arayla kaldırıyor; düz HOME'da alçak motorlar hemen,
yüksek komşuları 8 sn'ye kadar sonra iniyor → membranda geçici ek gerilme. Düzlemle indirmede alçak
motor, düzlem kendisine gelene kadar bekler; komşu farkları hiçbir anda başlangıçtakini adım boyundan
fazla aşamaz. Testler: `tests/test_plane_home.py` (5), `qmlui_tests.PlaneHomeUiTest`.

## Bilinen sınırlar / açık

- 3D'de ham STL görünümü yok (ertelendi, v2.2'den).
- Proje silme ve yeniden adlandırma yok (dokunmatikte kazara silme riski; gerekirse sonraki tur).
- K19 (eksi STAT konumu "bilinmiyor") hâlâ açık — gerçek donanımda modül yeniden başladıktan sonra
  referans alma sırasında yanlış uyarı üretebilir; donanım testinden önce düzeltilmeli.
- `config/machine.json` hâlâ `null` → KE-1 açık.
