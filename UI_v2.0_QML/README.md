# UI v2.3 — PySide6 + QML (Raspberry Pi optimize)

Tek Python süreci: QML arayüz + seri port + STL interpolasyonu. Flask/tarayıcı yok →
Pi 5'te akıcı (Qt Quick scene-graph'ı GPU ile çizer). Protokol **v5.1** (firmware v5 / v5f411).

> **v2.2 ana fikir:** arayüz bilmediği bir şeyi bildiğini iddia etmez. Ayrıntı ve gerekçeler:
> `docs/v2.2/` (GOREV, INCELEME, KARARLAR, ILERLEME, PROTOKOL_ONERI_v5.2, GUVENLIK_ACIK_KONULAR).
> **Bu arayüzden hareket durdurulamaz** (protokolde STOP yok; kullanıcının bildirdiğine göre mevcut
> makinede fiziksel E-stop yok).

## Özellikler

- Bağlan / port seç / modül tara (PING 01–16)
- **v2.3 Proje / parça:** çok parçalı kalıp için proje = ad + parça listesi (parça no serbest metin,
  ör. P-01, A3). Parçalar USB bellekten veya dosyadan eklenir; STL proje klasörüne kopyalanır
  (`~/kalip_projeler`). Ana sayfada parçaya dokununca o parça yüklenir. Ekran klavyesi (TextPad)
  proje adı, parça no ve terminal komutu için. Ayrıntı: `docs/v2.3/NOTLAR.md`.
- STL yükle → 12×12 grid (algoritma v2.0 ile aynı; doldurulan/kırpılan hücre ve en büyük komşu
  farkı gösterilir) — yükleme **atomik**: dosya adı ve hedefler yalnız başarılı hesaplamada birlikte
- Model hedef haritası + 3D önizleme (**model hedefleri — ölçülen konum değildir**), haritaya
  dokununca modül ayrıntısı (hedef + son ölçüm)
- Üretim (BAŞLA: gerekirse önce referans, sonra şekil), Referans al (v2.3: "Seçili modüle uygula" kaldırıldı)
- Bakım / Motor testi: Ölçülen ≠ Hedef, veri yaşı ("Son bilinen" = güncel doğrulanmamış), motora
  dokununca motor paneli (tuş takımı + "Motor X'e referans al" + kapalı eylemin tam sebebi), onaylı
  hareket; panel/onay açılıştaki modül ve oturuma bağlıdır, bağlam değişirse kapanır
- Kalıcı alarm listesi ("Uyarıyı gördüm" kaydı silmez), durum şeridinde veri yaşı
- TERMİNAL (ana sayfada solda dar-uzun sütun; aynı hareket yetkisinden geçer; SETID kilitli)

## Mimari (backend/)

| Dosya | Görev |
|---|---|
| `controller.py` | QML köprüsü. **Tek hareket yetkisi** (`_authorize_motion`), işlem (op) ve bağlantı nesli, katı tamamlanma, sürekli gözetim (öncelikli; operatör sorgusu ≤4), zaman aşımı sonrası cevap sırası (PING/PONG çiti), oturumda görülen modül hafızası, alarm modeli, model durumu |
| `link.py` | **Tek seri işlem yöneticisi**: hatta tek bekleyen istek, yazma dahil süre gözetimi (yazma 1,5 sn'de bitmezse bağlantı düşer), istek başına zaman aşımı, sınırlı kuyruk, gözetim isteği kuyruğun önüne girer, yazma sıra numarası, hareket komutlarında kör tekrar yok |
| `protocol.py` | Saf fonksiyonlar: katı STAT şeması (`^[IMHSF]\d+$`, 9 token, `U2ERR`), ACK eşleme, terminal fiilleri, hedef doğrulama (10–590 mm) |
| `serial_manager.py` | pyserial; yazma ayrı thread'de (`write_timeout`), okuma tamponu sınırlı, kopma bildirilir |
| `hmi_config.py` | Bütün sabitler (tolerans, zaman aşımları, veri yaşı, alarm gecikmesi) + `config/machine.json` yükleyici |
| `sim_bridge.py` | Donanımsız U3 simülatörü (`--demo` ve testler; hata enjeksiyonu) |
| `timers.py` | Enjekte edilebilir saat (gerçek: QTimer; test: elle ilerletilen sahte saat) |
| `stl_interpolator.py` | STL → 12×12 (trimesh + scipy), 10–590 mm güvenlik marjı |
| `projects.py` | v2.3 proje/parça deposu (atomik `proje.json`, STL kopyası, Türkçe büyük/küçük duyarsız parça no) |
| `usb_media.py` | v2.3 USB içe aktarma: lsblk + `udisksctl mount -o ro` / `unmount` (enjekte edilebilir komut çalıştırıcı) |

`config/machine.json`: `expected_modules` (takılı modüller) ve `firmware_variant` (`"v5.1"` /
`"v5f411"`). `null` = yapılandırılmadı → arayüz varsayım yapmaz (BAŞLA onayında bulunan modüller
tek tek listelenir; `U2ERR`'de motor numarası belirlenmez). Bkz. `docs/v2.2/KARARLAR.md` K3/K4.
**Kabul engeli KE-1:** `expected_modules` boşken uygulama yeniden başlatılırsa, önceki oturumda görülüp
artık cevap vermeyen modül tespit edilemez ve hareket bulunan modüllerle sürebilir. Gerçek donanımla
kabulden önce listeyi kullanıcı gerçek kurulumdan yazmalıdır (`docs/v2.2/DUZELTME_TURU.md` §13).

## Çalıştırma

```bash
python3 main.py                 # pencere
python3 main.py --fullscreen    # tam ekran (kiosk)
python3 main.py --demo          # donanımsız SİMÜLASYON
```

Pi'de kiosk `cage` (Wayland) altında çalışır; `QT_QPA_PLATFORM` elle **ayarlanmaz**, eglfs pip
wheel'inde yok. Kurulum/dağıtım: kök `CLAUDE.md` → "Raspberry Pi dağıtımı".

## Testler (donanım gerekmez)

```bash
cd UI_v2.0_QML
QT_QPA_PLATFORM=offscreen venv/bin/python3 -m unittest discover -s tests -v
```

Yalnız bu klasörde çalıştırın; **repo kökünde kör test keşfi yapmayın** (`Web_UI/test_mov.py`
gibi araçlar gerçek seri porta komut yazar; artık `--donanim` bayrağı olmadan çalışmazlar).

- `test_acceptance.py` — INCELEME kabul matrisinin otomatikleştirilebilen satırları
- `test_motion_authority.py`, `test_supervision.py`, `test_model.py` — faz testleri
- `test_review_regressions.py` — 2026-10-19 bağımsız inceleme bulguları 2–6 (önce kırmızı yazıldı):
  yazma takılması, zaman aşımı sonrası eski cevap, sorgu yükü altında gözetim (1/4/16 modül, dolu
  kuyruk, çift dokunma, 2 saatlik sahte saat), kayıp modül, tek motor referansı, alarm dalgalanması
- `test_qml_interaction.py` → `qmlui_tests.py` (ayrı süreç) — **gerçek QML etkileşimi**: 1920×1080
  pencereye QTest fare olayları; onay penceresi bağlamı, Bakım ekranı geometrisi (SİMÜLASYON bandı
  dahil, yazı tipi payı), devre dışı sebebi, "Son bilinen", sonuç penceresi kuyruğu
- `test_deploy_script.py` — `deploy_pi.sh` sahte ssh ile (uzak komut yerel kabukta, sahte git/python/
  sudo); başarısız doğrulamada restart yok
- `test_repo_safety.py` — test adlı dosyalar içe aktarmada seri işlem yapmaz; paket gerçek port açmaz
- `test_protocol.py`, `test_link.py` — birim testleri (bilinen sınır: geç cevap eşleşmesi)
- `test_texts.py` — operatör metinleri (eski metin/jargon yok, doğrulanmamış iddia yok, Türkçe karakter)
- `test_qml_load.py` — `Main.qml` ayrı süreçte offscreen yüklenir; beklenmeyen QML/Qt uyarısı
  testi kırar ("Qt Quick 3D is not functional" offscreen'de beklenir ve filtrelenir)

Ekran görüntüleri (offscreen 1920×1080, demo; 3D alan boş çıkar):

```bash
QT_QPA_PLATFORM=offscreen venv/bin/python3 tests/qml_load_check.py --shots docs/v2.2/ekran_duzeltme
```

Testler sahte köprü + sahte saatle çalışır: gerçek RS485 zamanlaması, USB kopması, motor hareketi,
panel okunabilirliği ve dokunma isabeti **burada doğrulanmaz** (PANELDE / DONANIMDA TEST).
**Testlerin yeşil olması makinenin güvenli olduğu anlamına gelmez** (`docs/v2.2/GUVENLIK_ACIK_KONULAR.md` §11).

### Gözetim gecikmesi (arıza görünme süresi) — varsayımlar

`backend/hmi_config.py`: yalnız gözetim trafiği varken en kötü `worst_alarm_latency_s(N)` =
N×2,8 + 2,5 sn (1/4/16 modül: 5,3/13,7/47,3 sn); terminal/Bakım sorgusu, tarama veya hareket
dağıtımı da varken `worst_alarm_latency_loaded_s(N)` (1/4/16 modül: 5,32/22,24/89,92 sn).
Varsayımlar: gözetim isteği kuyruğun önüne girer ve en fazla bir yazılmış isteği bekler; modülün
cevap sırası belirsiz değildir (değilse önce PING: +1 tur); her istek zaman aşımına uğrar (en kötü);
seri yazma takılmaz (takılırsa bağlantı düşer). Gerçek RS-485 hattında ölçülmedi.

## Dağıtım (Pi)

```bash
PI_HOST=berat@192.168.88.244 DEPLOY_BRANCH=ui_v2.3 ./deploy_pi.sh
```

Pi'deki dal `DEPLOY_BRANCH` değilse, izlenen dosyalarda değişiklik varsa, Pi HEAD beklenen commit
(`DEPLOY_COMMIT` veya yerel `origin/<dal>`) değilse ya da offscreen QML kontrolü
(`tests/qml_load_check.py`) başarısızsa script **durur ve kiosk'u yeniden başlatmaz**.

## `--demo` sınırları

- Demo, gerçek protokol yolunu (seri kuyruk, ACK, STAT, alarm, yetki) **simülasyon köprüsü** ile
  çalıştırır: 4 modül, ~60 mm/sn (gerçek ~4 mm/sn), firmware'e benzer durum harfleri.
- Ekranda kalıcı **SİMÜLASYON** bandı vardır; sonuçlar gerçek makine hakkında hiçbir şey söylemez.
- Simülatör firmware'in birebir kopyası değildir: RS485 elektriksel zamanlaması, U2 haberleşmesi,
  encoder gürültüsü, stall/HOME algılaması, güç davranışı yaklaşık modellenir veya hiç modellenmez.
- Demo, kabul testi matrisinin yerine geçmez; hata senaryoları `tests/` altındadır.
