#!/usr/bin/env python3
"""KITTI odometri koşusunda kare kaybı ve iz denetimi. Kol başına: yayınlanan poz sayısı / bag'deki kare sayısı (iz kaybında
da poz yayınlanır, publish_null_when_lost), geçerli (boş olmayan) poz payı, kayıp bölümü sayısı.
Ölçüt: her kol ≥ %98 kare. --karar: ölçüt tutarsa --hiz değerini, tutmazsa "yok" yazar (stdout); ayrıntı stderr'e.
Kullanım: k_kare_denetim.py <ad> [--karar] [--hiz 1.0]"""
import argparse
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import k_ortak as ko  # noqa: E402

ESIK = 0.98


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("ad")
    ap.add_argument("--karar", action="store_true")
    ap.add_argument("--hiz", default="1.0")
    a = ap.parse_args()
    O = f"{ko.CIKTI}/odom/{a.ad}"
    dizi = a.ad.replace("kuru", "").split("_")[0].lstrip("k")
    n = ko.n_kare(dizi)
    gecti = True
    for f in sorted(os.listdir(O)):
        if not f.endswith(".tum"):
            continue
        e = np.loadtxt(os.path.join(O, f), ndmin=2)
        bos = np.all(e[:, 1:4] == 0, axis=1) if len(e) else np.zeros(0, bool)
        kayip = int(np.sum(np.diff(np.r_[0, bos.astype(int)]) == 1)) if len(e) else 0
        oran = len(e) / n
        ok = oran >= ESIK
        gecti &= ok
        print(f"  {a.ad} {f[:-4]:14s} poz {len(e):5d}/{n} (%{100 * oran:.1f}) geçerli %{100 * (1 - bos.mean()) if len(e) else 0:.1f} "
              f"kayıp bölümü {kayip} {'' if ok else '<- kare kaybı'}", file=sys.stderr)
    yuk = f"{ko.CIKTI}/odom/{a.ad}.yuk.log"
    if os.path.exists(yuk):
        y = np.array([float(s.split()[2]) for s in open(yuk) if len(s.split()) > 2])
        print(f"  yük ortalaması (1 dk) ortanca {np.median(y):.1f}, en çok {y.max():.1f}", file=sys.stderr)
    if a.karar:
        print(a.hiz if gecti else "yok")


if __name__ == "__main__":
    main()
