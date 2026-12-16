#!/usr/bin/env python3
"""KITTI odometri koşusunda kare kaybı ve iz denetimi. Kol başına: yayınlanan poz sayısı / bag'deki kare sayısı (iz kaybında
da poz yayınlanır, publish_null_when_lost), geçerli (boş olmayan) poz payı, kayıp bölümü sayısı.
Ölçüt: her kol ≥ %98 kare; ya da eksik kareleri iz kaybı sonrası sıfırlamalarla açıklanıyor (eksik ≤ sıfırlama sayısı +
%1·kare): rgbd_odometry her otomatik sıfırlamada odom → base_link TF'ini wait_for_transform = 0.1 s bekler ve 10 Hz'de bir
kare kaçırır. Bu yükten değil iz kaybından gelir; CitrusFarm'daki seyrek 1 tarama kolu da böyleydi (%68 kare, 2551 sıfırlama). --karar: ölçüt tutarsa --hiz değerini, tutmazsa "yok" yazar (stdout); ayrıntı stderr'e.
--iki <ad_1.0> <ad_0.5>: iki kuru başlatmayı karşılaştırır. Hız yarıya inince kare oranı 2 puandan az artan kol yükle değil,
kendi işleme hızıyla sınırlı sayılır (CitrusFarm'da seyrek 1 tarama kolu her koşuda karelerin ~%68'ini işledi) ve kararı
etkilemez. Yazar: 1.0, yükle sınırlı kol yoksa; 0.5, yükle sınırlı kollar 0.5'te ≥ %98 ise; yoksa "yok". Herhangi bir kol
eksikse ya da iki hızda da karelerin %30'undan azını işliyorsa (bozuk düğüm) "yok".
Kullanım: k_kare_denetim.py <ad> [--karar] [--hiz 1.0] | k_kare_denetim.py --iki <ad_1.0> <ad_0.5>"""
import argparse
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import k_ortak as ko  # noqa: E402

ESIK = 0.98


def sifirlama(O, kol):
    f = os.path.join(O, f"{kol}.odom.log")
    return sum("automatically reset" in ln for ln in open(f, errors="replace")) if os.path.exists(f) else 0


def oranlar(ad):
    O = f"{ko.CIKTI}/odom/{ad}"
    n = ko.n_kare(ad.replace("kuru", "").split("_")[0].lstrip("k"))
    out = {}
    for f in sorted(os.listdir(O)):
        if f.endswith(".tum"):
            out[f[:-4]] = len(np.loadtxt(os.path.join(O, f), ndmin=2)) / n
    return out


KOLLAR = os.environ.get("KOLLAR", "stereo seyrek_16_1 seyrek_32_1 seyrek_64_1 seyrek_16_10 pg_16_1 pg_16_10 pg_32_1 "
                                   "pg_64_1").split()
EN_AZ = 0.3          # bundan az kare işleyen kol bozuk sayılır (düğüm çökmesi vb.); karar "yok"


def iki(a1, a2):
    r1, r2 = oranlar(a1), oranlar(a2)
    bozuk = [k for k in KOLLAR if min(r1.get(k, 0), r2.get(k, 0)) < EN_AZ]
    if bozuk:
        print(f"  bozuk ya da eksik kol (< %{100 * EN_AZ:.0f} kare): {bozuk}", file=sys.stderr)
        return "yok"
    yuk_sinirli, kendi = [], []
    for k in sorted(r1):
        if r1[k] >= ESIK:
            continue
        if r2.get(k, 0) - r1[k] < 0.02:
            kendi.append(k)
        else:
            yuk_sinirli.append(k)
        print(f"  {k:14s} 1.0: %{100 * r1[k]:.1f}  0.5: %{100 * r2.get(k, 0):.1f}  -> "
              f"{'kendi hızıyla sınırlı' if k in kendi else 'yükle sınırlı'}", file=sys.stderr)
    if not yuk_sinirli:
        return "1.0"
    if all(r2.get(k, 0) >= ESIK for k in yuk_sinirli):
        return "0.5"
    return "yok"


def main():
    if len(sys.argv) == 4 and sys.argv[1] == "--iki":
        print(iki(sys.argv[2], sys.argv[3]))
        return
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
        sf = sifirlama(O, f[:-4])
        ok = oran >= ESIK or (n - len(e)) <= sf + 0.01 * n
        if ok and oran < ESIK:
            print(f"  {a.ad} {f[:-4]:14s} eksik {n - len(e)} kare, {sf} sıfırlama: eksik kareler sıfırlamalardan", file=sys.stderr)
        gecti &= ok
        print(f"  {a.ad} {f[:-4]:14s} poz {len(e):5d}/{n} (%{100 * oran:.1f}) geçerli %{100 * (1 - bos.mean()) if len(e) else 0:.1f} "
              f"kayıp bölümü {kayip} {'' if ok else '<- kare kaybı'}", file=sys.stderr)
    eksik = [k for k in KOLLAR if not os.path.exists(os.path.join(O, f"{k}.tum"))]
    if eksik:
        print(f"  eksik kol: {eksik}", file=sys.stderr)
        gecti = False
    yuk = f"{ko.CIKTI}/odom/{a.ad}.yuk.log"
    if os.path.exists(yuk):
        y = np.array([float(s.split()[2]) for s in open(yuk) if len(s.split()) > 2])
        print(f"  yük ortalaması (1 dk) ortanca {np.median(y):.1f}, en çok {y.max():.1f}", file=sys.stderr)
    if a.karar:
        print(a.hiz if gecti else "yok")


if __name__ == "__main__":
    main()
