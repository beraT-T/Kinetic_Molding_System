# Adaptif Kalıp için STL hazırlama rehberi

> Bu belge, makineye demo/üretim STL'i hazırlayan kişi veya ajan içindir. Makinenin bir STL'i
> **nasıl** hedefe çevirdiğini ve hangi STL'lerin makineye zarar verebileceğini anlatır.
> Kontrol aracı: `UI_v2.0_QML/tools/stl_kontrol.py` (arayüzle **aynı** algoritma).

## 1. Makine

- 12 × 12 = 144 lineer aktüatör, eşit aralıklı kare ızgara. Her aktüatör 0–600 mm strok;
  güvenlik marjı nedeniyle hedefler **10–590 mm**'ye kırpılır.
- Aktüatörlerin üstünde **tek parça silikon membran** var; uçlar membrana plastik ara parçalarla
  bağlı. Komşu iki aktüatör arasındaki yükseklik farkı büyüdükçe membran gerilir ve bağlantı
  parçaları eğilir. **surface_2 ile bu parçalar koptu** (bkz. §4).
- Aktüatör aralığı (pitch): **≈ 250 mm varsayıldı** (9 m² / 12). Doğrulanmadı; gerçek değer
  ölçülünce `--pitch` ile verilmeli.
- Hız ~4 mm/s (tam strok ≈ 150 sn).

## 2. Makine STL'i nasıl okuyor (algoritma — `backend/stl_interpolator.py`)

1. STL'in **bütün köşe noktaları** (üst ve alt yüzey ayırt edilmez) okunur.
2. XY sınır kutusu (min X..maks X, min Y..maks Y) **12 × 12 eşit aralıklı noktaya bölünür**;
   kenarlar dahil. Yani STL hangi boyutta olursa olsun makinenin tamamına **gerilir**;
   gerçek mm ölçeği XY'de korunmaz.
3. Her noktada yükseklik, köşe noktalarından **doğrusal interpolasyonla** (Delaunay üçgenleme)
   bulunur. Modelin izdüşümünün (dışbükey zarf) dışında kalan noktalar modelin **en yüksek Z**
   değeriyle doldurulur.
4. 144 değerin **ortalaması 300 mm olacak şekilde** hepsine aynı sabit eklenir. STL'deki mutlak
   Z seviyesi önemsizdir; yalnız **göreli şekil** korunur.
5. Sonuç 10–590 mm'ye kırpılır, tam sayıya yuvarlanır.

Eşleme: grid satırı 0 = STL'in **en küçük Y**'si, sütun 0 = **en küçük X**'i. `[0,0]` = Modül 1 /
Motor 1. Bu bölgenin makinede hangi köşeye denk geldiği kullanıcıca doğrulanmalı.

## 3. Bu algoritmadan çıkan kurallar

| # | Kural | Neden |
|---|---|---|
| 1 | **Tek değerli yükseklik yüzeyi** (her XY için tek Z) üret; açık yüzey ağı tercih et. Kapalı katı (alt yüzü olan) model **verme**. | 1. adım alt yüzey noktalarını da kullanır; aynı XY'de iki farklı Z interpolasyonu bozar. |
| 2 | Yüzey **kare bir alanı tamamen** kaplasın (delik, eksik köşe yok). | Dışarıda kalan hücreler en yüksek Z ile dolar → ani duvar. |
| 3 | XY ölçüsünü makineyle aynı yap: kenar = 11 × pitch (250 mm'de **2750 mm**), birim mm, +Z yukarı. Kare olsun. | 2. adım geriyor; boyut doğruysa STL'deki eğim makinedekiyle aynı olur, kare değilse şekil bozulur. |
| 4 | Örneklenen 144 noktada: **maks − ortalama ≤ 290 mm** ve **ortalama − min ≤ 290 mm**. Pratikte toplam yükseklik aralığını **≤ 400 mm** tut. | 4–5. adım: ortalama 300'e kayar; dışına taşan kısım **kırpılır** → düz plato + kenarında kırılma. |
| 5 | **Komşu farkı ≤ 75 mm** (yatay/dikey; 250 mm pitch'te ~17°). Çapraz da benzer. | §4: 149 mm (~31°) bağlantı kopardı. 75 mm **doğrulanmamış başlangıç sınırıdır**; makinede denenerek ayarlanmalı. |
| 6 | Şekil **yumuşak** olsun; ~3 pitch'ten (≈750 mm) küçük ayrıntı koyma. | 12 nokta küçük ayrıntıyı göremez ya da yanlış yere düşürür; yalnız 144 nokta önemli. |
| 7 | Teslimden önce `stl_kontrol.py` **UYGUN** demeli. | Arayüzle aynı hesap; ne uygulanacağını birebir gösterir. |

## 4. Örnek: surface_2 neden zarar verdi

`tools/stl_kontrol.py surface_2.stl` (2026-11-29):

- STL: 2000 × 2000 mm, Z 0–600. Ortalamaya kaydırma **+78 mm** → üst köşeler 600 + 78'e çıktı,
  **12 hücre 590'a kırpıldı** (dört köşede düz plato ve plato kenarında ani kırılma).
- En büyük komşu farkı **149 mm** (yatay/dikey; ~31°), çaprazda 176 mm. Komşu farklarının %10'u
  97 mm'nin üstünde.
- Sonuç: plastik ara bağlantılar koptu. Kural 4 ve 5'in ikisi de ihlal edilmiş.

## 5. Hızlı üretim şablonu (Python, trimesh)

```python
import numpy as np, trimesh
PITCH = 250.0; L = 11 * PITCH            # makine kenarı (mm)
n = 89                                    # ince örnekleme (12'den çok daha sık)
x = np.linspace(0, L, n); X, Y = np.meshgrid(x, x)
u, v = X / L - 0.5, Y / L - 0.5          # -0.5..0.5
Z = 120 * np.cos(np.pi * u) * np.cos(np.pi * v)   # örnek: yumuşak kubbe, yükseklik aralığı ~120 mm
verts = np.c_[X.ravel(), Y.ravel(), Z.ravel()]
f = []
for i in range(n - 1):
    for j in range(n - 1):
        a = i * n + j
        f += [[a, a + 1, a + n], [a + 1, a + n + 1, a + n]]
trimesh.Trimesh(vertices=verts, faces=f).export("kubbe.stl")
```

Sonra: `venv/bin/python3 tools/stl_kontrol.py kubbe.stl` → UYGUN olmalı.

## 6. Açık bilgiler (kullanıcıdan)

- Gerçek aktüatör aralığı (pitch) ve membranın makinedeki kenar ölçüsü.
- Plastik ara bağlantının dayandığı en büyük açı → kural 5'teki sınır buna göre güncellenmeli.
- Grid `[0,0]` köşesinin makinede hangi fiziksel köşe olduğu.
