#!/usr/bin/env python3
"""Sonuç tabloları (markdown): ozet.py <fl|lv> <dizi,dizi> <kol=etiket;kol=etiket;...>
Hücre: yatay APE ortalaması [en küçük–en büyük] (koşu sayısı); ıraksayan / başarısız koşular ayrıca sayılır ve ortalamaya girmez."""
import glob, json, os, re, sys
import numpy as np
V = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
alt, dz, kl = sys.argv[1], sys.argv[2].split(","), [x.split("=", 1) for x in sys.argv[3].split(";")]
olc = sys.argv[4] if len(sys.argv) > 4 else "ape_yatay"
print("| girdi | " + " | ".join(dz) + " |\n|---|" + "---|" * len(dz))
for k, ad in kl:
    h = []
    for d in dz:
        v, kotu = [], 0
        for p in sorted(glob.glob(f"{V}/sonuc/{alt}/{k}_{d}_f[0-9]*/olcu.json")):
            o = json.load(open(p))
            if o["basarisiz"] or o["iraksadi"] or o.get(olc) is None: kotu += 1
            else: v.append(o[olc])
        s = "–" if not v else f"{np.mean(v):.2f}" + (f" [{min(v):.2f}–{max(v):.2f}] ({len(v)})" if len(v) > 1 else " (1)")
        h.append(s + (f", {kotu} ıraksadı" if kotu else ""))
    print(f"| {ad} | " + " | ".join(h) + " |")
