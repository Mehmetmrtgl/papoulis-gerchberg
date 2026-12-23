#!/usr/bin/env python3
"""Canlı LVI-SAM koşularının zamanlama denetimi: her iki taramadan biri işlenir (mappingProcessInterval 0.15 s); atlanan işleme ve gecikme.
Koşu 'yük altında' sayılır: iki poz arası > 0.35 s olan yer varsa (en az bir işleme atlanmış) ya da gecikmenin %95'i > 200 ms.
Bu koşular sonuc/lv_yuk/ altına taşınır (--tasi) ve yeniden koşulur; ıraksayan koşulara bu yüzden dokunulmaz: ölçüt yalnız zamanlama."""
import glob, json, os, shutil, sys
import numpy as np
V = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
for d in sorted(glob.glob(f"{V}/sonuc/lv/*_f[0-9]*")):
    if not os.path.exists(f"{d}/olcu.json") or not os.path.getsize(f"{d}/tum.txt"):
        continue
    e = np.loadtxt(f"{d}/tum.txt").reshape(-1, 8); g = json.load(open(f"{d}/gecikme.json")); o = json.load(open(f"{d}/olcu.json"))
    b = np.diff(e[:, 0]); n = int((b > 0.35).sum()); kotu = n > 0 or g["gecikme_ms_p95"] > 200
    print(f"{os.path.basename(d):18s} poz {len(e):5d}  atlama {n:3d}  gecikme ortanca {g['gecikme_ms_medyan']:4.0f} %95 {g['gecikme_ms_p95']:4.0f} ms  yatay {o.get('ape_yatay') or -1:7.3f}  {'YÜK' if kotu else ''}")
    if kotu and "--tasi" in sys.argv:
        os.makedirs(f"{V}/sonuc/lv_yuk", exist_ok=True)
        h = f"{V}/sonuc/lv_yuk/{os.path.basename(d)}"
        k = 1
        while os.path.exists(f"{h}_{k}"): k += 1
        shutil.move(d, f"{h}_{k}")
