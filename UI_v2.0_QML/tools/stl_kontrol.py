#!/usr/bin/env python3
"""
STL KONTROL - bir STL'in makinede NASIL uygulanacagini, arayuzle AYNI algoritmayla gosterir.

Kullanim (UI_v2.0_QML klasorunden):
    venv/bin/python3 tools/stl_kontrol.py model.stl
    venv/bin/python3 tools/stl_kontrol.py model.stl --pitch 250 --max-komsu 75

Cikti: 12x12 hedef grid (mm), ortalama kaydirmasi, kirpilan/doldurulan hucre, komsu farklari
(yatay/dikey/capraz), egim (derece, aktuator araligina gore) ve UYGUN / UYGUN DEGIL.
Cikis kodu: 0 = uygun, 1 = sinir asildi / kirpma / doldurma var, 2 = dosya okunamadi.

Algoritma backend/stl_interpolator.py ile birebir aynidir (import edilir). Sinirlar
(--max-komsu, --max-egim) MAKINEDE DOGRULANMADI; surface_2 olayindan turetilmis baslangic
degerleridir (docs/STL_HAZIRLAMA.md).
"""
import argparse
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(HERE), "backend"))

import numpy as np  # noqa: E402
from stl_interpolator import interpolate_stl_to_grid_info, SAFE_MIN_MM, SAFE_MAX_MM  # noqa: E402


def analyze(path, pitch_mm):
    grid, mesh, info = interpolate_stl_to_grid_info(path)
    g = np.asarray(grid, dtype=int).reshape(12, 12)
    v = np.asarray(mesh.vertices)
    dh = np.abs(np.diff(g, axis=1))
    dv = np.abs(np.diff(g, axis=0))
    dd = np.maximum(np.abs(g[1:, 1:] - g[:-1, :-1]), np.abs(g[1:, :-1] - g[:-1, 1:]))
    hv = int(max(dh.max(), dv.max()))
    dg = int(dd.max())
    return {
        "grid": g, "info": info,
        "bbox_min": v.min(axis=0), "bbox_max": v.max(axis=0), "verts": len(v),
        "max_hv": hv, "max_diag": dg,
        "slope_hv": math.degrees(math.atan(hv / pitch_mm)),
        "slope_diag": math.degrees(math.atan(dg / (pitch_mm * math.sqrt(2)))),
        "worst": np.unravel_index(int(np.argmax(np.maximum(
            np.pad(dh, ((0, 0), (0, 1))), np.pad(dv, ((0, 1), (0, 0)))))), (12, 12)),
    }


def main():
    ap = argparse.ArgumentParser(description="STL -> 12x12 makine hedefi kontrolu")
    ap.add_argument("stl")
    ap.add_argument("--pitch", type=float, default=250.0,
                    help="komsu aktuatorler arasi mesafe, mm (varsayilan 250 = 3 m / 12)")
    ap.add_argument("--max-komsu", type=int, default=75,
                    help="izin verilen en buyuk yatay/dikey komsu farki, mm (varsayilan 75)")
    args = ap.parse_args()

    try:
        r = analyze(args.stl, args.pitch)
    except Exception as e:
        print(f"HATA: {os.path.basename(args.stl)} okunamadi/hesaplanamadi: {e}")
        return 2

    info, g = r["info"], r["grid"]
    print(f"Dosya       : {os.path.basename(args.stl)}  ({r['verts']} nokta)")
    print(f"STL siniri  : X {r['bbox_min'][0]:.0f}..{r['bbox_max'][0]:.0f}  "
          f"Y {r['bbox_min'][1]:.0f}..{r['bbox_max'][1]:.0f}  "
          f"Z {r['bbox_min'][2]:.0f}..{r['bbox_max'][2]:.0f}")
    print(f"Kaydirma    : {info['offset_mm']:+.1f} mm (ortalama 300 mm'ye)")
    print(f"Grid (mm), satir 0 = STL'in en kucuk Y'si, sutun 0 = en kucuk X'i; "
          f"[0,0] = Modul 1 / Motor 1:")
    for row in g:
        print("   " + " ".join(f"{int(x):4d}" for x in row))
    print(f"Min/Maks    : {int(g.min())} / {int(g.max())} mm   (guvenli aralik "
          f"{SAFE_MIN_MM}-{SAFE_MAX_MM})")
    print(f"Komsu farki : yatay/dikey en cok {r['max_hv']} mm "
          f"(~{r['slope_hv']:.0f} derece @ {args.pitch:.0f} mm), capraz {r['max_diag']} mm "
          f"(~{r['slope_diag']:.0f} derece); en kotu hucre satir {r['worst'][0] + 1}, "
          f"sutun {r['worst'][1] + 1}")

    problems = []
    clipped = info["clipped_low"] + info["clipped_high"]
    if clipped:
        problems.append(f"{clipped} hucre {SAFE_MIN_MM}-{SAFE_MAX_MM} sinirina KIRPILDI "
                        "(sekil duzlesir, kenarda kirilma olusur)")
    if info["filled"]:
        problems.append(f"{info['filled']} hucre model disinda kaldi, en yuksek Z ile "
                        "DOLDURULDU (ani duvar)")
    if r["max_hv"] > args.max_komsu:
        problems.append(f"komsu farki {r['max_hv']} mm > sinir {args.max_komsu} mm")
    if problems:
        print("SONUC       : UYGUN DEGIL")
        for p in problems:
            print("  - " + p)
        return 1
    print("SONUC       : UYGUN (sinirlar makinede dogrulanmadi; ilk denemede izleyin)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
