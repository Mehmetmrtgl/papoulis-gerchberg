#!/usr/bin/env python3
"""OXTS jiroskop sapması ve gürültüsü, duruş aralıklarından (CitrusFarm'daki microstrain_sapma.json'un eşi).
Duruş: yatay hız √(vn² + ve²) < 0.05 m/s en az 2 s (20 eşzamanlı örnek). Dizi başına bütün duruş örneklerinin wx, wy, wz
ortalaması = sapma, standart sapması = gürültü. Duruşu olmayan dizi aynı günün duruşlu dizilerinin ortancasını alır;
o gün hiç duruş yoksa bütün günlerinkini (kaynak alanında yazılı). Kullanım: k_oxts_sapma.py [--json /home/mehmet/veri/kitti/oxts_sapma.json]"""
import argparse
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import k_ortak as ko  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--json", default=f"{ko.CIKTI}/oxts_sapma.json")
    a = ap.parse_args()
    out = {}
    for d in ko.ESLEME:
        D = ko.Dizi(d)
        o = D.oxts()
        v = np.hypot(o[:, 6], o[:, 7])
        dur = v < 0.05
        sec = np.zeros(len(o), bool)
        i = 0
        while i < len(dur):
            if dur[i]:
                j = i
                while j < len(dur) and dur[j]:
                    j += 1
                if j - i >= 20:
                    sec[i:j] = True
                i = j
            else:
                i += 1
        w = o[sec][:, 17:20]
        out[d] = dict(tarih=D.surus[:10], duran_ornek=int(sec.sum()), duran_sure_s=float(sec.sum() * 0.1),
                      sapma=w.mean(axis=0).tolist() if len(w) else None,
                      gurultu=w.std(axis=0).tolist() if len(w) > 1 else None, kaynak="kendi duruşu" if len(w) else None)
    for d, r in out.items():
        if r["sapma"] is None:
            es = [k for k, x in out.items() if x["tarih"] == r["tarih"] and x["kaynak"] == "kendi duruşu"]
            ad = "aynı günün"
            if not es:
                es = [k for k, x in out.items() if x["kaynak"] == "kendi duruşu"]
                ad = "bütün günlerin"
            r["sapma"] = np.median([out[k]["sapma"] for k in es], axis=0).tolist()
            r["gurultu"] = np.median([out[k]["gurultu"] for k in es], axis=0).tolist()
            r["kaynak"] = f"{ad} duruşlu dizileri (ortanca): " + ",".join(es)
    for d, r in out.items():
        print(d, r["tarih"], f"duruş {r['duran_sure_s']:.1f} s; sapma (°/s) " +
              " ".join(f"{np.degrees(x):+.4f}" for x in r["sapma"]) + "; gürültü (rad/s) " +
              " ".join(f"{x:.5f}" for x in r["gurultu"]) + f"; {r['kaynak']}")
    json.dump(out, open(a.json, "w"), indent=1)


if __name__ == "__main__":
    main()
