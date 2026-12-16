#!/usr/bin/env python3
"""TartanGround'da derinlik doğrulaması: PG (pg_son ayarı) farklı halka sayılarında, GT derinliğe karşı. Container'da
(sfitc/pg.py'yi scripts/pg_harness/pg_harness.py üstünden aynen çağırır); GPU önerilir (HARNESS_GPU=1).

Her değerlendirme karesinde (ön sol kamera, 640x640):
- GT: depth_lcam_front (simülatörün piksel başına düzlemsel derinliği), 0 < GT <= --gt_max.
- sgbm: lcam_front–rcam_front stereo (taban 0.25 m), OpenCV StereoSGBM (MODE_SGBM_3WAY, numDisparities 128, blockSize 5,
  P1 = 8·5², P2 = 32·5², uniquenessRatio 10, disp12MaxDiff 1, speckleWindowSize 100, speckleRange 2); Z = f·B / d.
  PG'de ZED'in yerini alır.
- LiDAR: tg_veri.DESENLER'deki her desen derinlik küpünden üretilir (gürültüsüz; --gurultu ile menzile Gauss gürültüsü).
  son: yalnız bu karenin taraması; birikim: son --H tarama GT pozlarla bu kareye taşınır (CitrusFarm'daki LU = 10'un
  pozu kusursuz eşi). LU_MAX_NOKTA sınırı uygulanmaz (CitrusFarm'a özgü yük sınırı; r128'i keserdi).
- Kollar: sgbm; en_yakin (LiDAR pikselleri en yakın komşuyla, LiDAR'ın düştüğü dikdörtgende); pg (yayın: düğümün
  yayınladığı derinlik); pg_ic (PG'nin silmeden önceki iç sonucu, LiDAR dikdörtgeninde). PG ayarı pg_son'unki:
  harness "B" bağlamı, hole_fill lidar, PG_LPF_MASKELI true, PG_ZED_AGIRLIK 0.25, PG_ITER 5, NCUT 0.16, gaussian.
- Piksel kümeleri: tum (kolun geçerli olduğu ve GT'nin geçerli olduğu her piksel); lidarsiz (girdi LiDAR pikseline 1 px'ten
  uzak olanlar: LiDAR'ın kendisini ölçmeyen, tutulmuş pikseller); orb (RTAB-Map gibi seçilen ORB noktaları, derinlik
  util2d::getDepth gibi; VO'nun kullandığı derinlik).
- Uzaklık kutuları GT'ye göre: 0–5, 5–10, 10–20, 20–40 m (--gt_max 40).
Çıktı: kol x desen x kip x küme x kutu için toplamlar (n, Σ|e|, Σe², Σ|e|/GT, δ<1.05, δ<1.25 sayısı) ve kapsam payları,
CSV olarak; tg_ozet.py tabloya döker.
Kullanım: tg_pg.py <yörünge dizini> <çıktı.csv> [--adim 5] [--H 10] [--desen r4,r8,...] [--kare_sayisi N]
"""
import argparse
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "pg_harness"))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import pg_harness as h  # noqa: E402  (os.nice(19), cupy/numpy seçimi)
import tg_veri as tg  # noqa: E402
import numpy as np  # noqa: E402
import cv2  # noqa: E402
from types import SimpleNamespace  # noqa: E402

xp, pgm = h.xp, h.pgm
CI = SimpleNamespace(k=[tg.F, 0.0, tg.C, 0.0, tg.F, tg.C, 0.0, 0.0, 1.0])
T_OPT = (xp.asarray(tg.R_NED_OPT), xp.zeros(3, dtype=xp.float32))
KUTULAR = [(0, 5), (5, 10), (10, 20), (20, 40)]
SGBM = cv2.StereoSGBM_create(minDisparity=0, numDisparities=128, blockSize=5, P1=8 * 25, P2=32 * 25, disp12MaxDiff=1,
                             uniquenessRatio=10, speckleWindowSize=100, speckleRange=2, mode=cv2.STEREO_SGBM_MODE_SGBM_3WAY)
PG_AYAR = dict(maskeli=True, zed_agirlik=0.25, iterasyon=5)


def sgbm(sol, sag):
    d = SGBM.compute(sol, sag).astype(np.float32) / 16.0
    return np.where(d > 0, tg.F * tg.TABAN / np.maximum(d, 1e-6), np.nan).astype(np.float32)


class Toplam:
    def __init__(self, gt_max):
        self.t = {}
        self.gt_max = gt_max

    def ekle(self, anahtar, D, G, kume):
        """D: kolun derinliği, G: GT (aynı biçim, düz diziler de olur); kume: değerlendirilecek piksellerin maskesi."""
        ok = kume & np.isfinite(D) & (D > 0)
        for a, b in KUTULAR + [(0, self.gt_max)]:
            m = ok & (G > a) & (G <= b)
            d, g = D[m].astype(np.float64), G[m].astype(np.float64)
            e = d - g
            o = np.maximum(d / g, g / d)
            k = anahtar + (f"{a:g}-{b:g}",)
            s = self.t.setdefault(k, np.zeros(8))
            s += [len(e), np.abs(e).sum(), (e * e).sum(), (np.abs(e) / g).sum(), (o < 1.05).sum(), (o < 1.25).sum(),
                  e.sum(), ((kume & (G > a) & (G <= b)).sum())]

    def yaz(self, yol, ek):
        with open(yol, "w") as f:
            f.write("kol,desen,kip,kume,kutu,n,top_mutlak,top_kare,top_goreli,d105,d125,top_isaretli,kume_n\n")
            for k, s in sorted(self.t.items()):
                f.write(",".join(k) + "," + ",".join(f"{x:.6g}" for x in s) + "\n")
        with open(yol + ".bilgi", "w") as f:
            f.write(ek)


def orb_hatasi(gri, D, G):
    """RTAB-Map gibi: maske = D geçerli; ORB noktaları; derinlik getDepth ile. Dönüş: (nokta derinliği, GT, nokta sayısı)."""
    Dn = np.where(np.isfinite(D), D, 0).astype(np.float32)
    x, y, _ = h.orb(gri, Dn)
    if len(x) == 0:
        return np.zeros(0), np.zeros(0), 0
    d, u, v = h.get_depth(Dn, x, y)
    return d, G[v, u], len(x)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("yol")
    p.add_argument("cikti")
    p.add_argument("--adim", type=int, default=5)
    p.add_argument("--H", type=int, default=10)
    p.add_argument("--desen", default=",".join(tg.DESENLER))
    p.add_argument("--kip", default="son,birikim")
    p.add_argument("--gt_max", type=float, default=40.0)
    p.add_argument("--gurultu", type=float, default=0.0)
    p.add_argument("--kare_sayisi", type=int, default=0, help="0: hepsi; yoksa ilk N değerlendirme karesi (deneme)")
    a = p.parse_args()

    y = tg.Yorunge(a.yol)
    desenler = a.desen.split(",")
    kipler = a.kip.split(",")
    isin = {d: tg.Isinlar(tg.DESENLER[d], y.kam_R) for d in desenler}
    rng = np.random.default_rng(0)
    top = Toplam(a.gt_max)
    gecmis = []        # (kare, {desen: noktalar (gövde)}, R, t)
    sure, no = {}, 0
    t_bas = time.time()
    print(f"{'GPU' if h.GPU else 'CPU'}; {a.yol}; {y.n} kare, adım {a.adim}, H {a.H}; desenler {desenler}; kipler {kipler}",
          flush=True)
    ilk = a.H - 1 if "birikim" in kipler else 0
    for i in range(y.n):
        degerlendir = i >= ilk and (i - ilk) % a.adim == 0
        yakin = any(i <= j <= i + a.H - 1 and j >= ilk and (j - ilk) % a.adim == 0 for j in range(i, i + a.H))
        if not (degerlendir or ("birikim" in kipler and yakin)):
            continue
        t0 = time.time()
        kup = y.kup(i)
        R, t = y.T(i)
        gecmis.append((i, {d: isin[d].tara(kup, gurultu=a.gurultu, rng=rng)[0] for d in desenler}, R, t))
        gecmis = [g for g in gecmis if g[0] > i - a.H]
        sure["sentez"] = sure.get("sentez", 0) + time.time() - t0
        if not degerlendir:
            continue
        G = kup[0]
        Ggec = np.isfinite(G) & (G > 0) & (G <= a.gt_max)
        t0 = time.time()
        sol = y.gri("lcam_front", i)
        S = sgbm(sol, y.gri("rcam_front", i))
        sure["sgbm"] = sure.get("sgbm", 0) + time.time() - t0
        S_x = xp.asarray(S)
        S_pre = pgm.zed_preproc(S_x.copy(), h.ZED_MAX)
        orb_sgbm = orb_hatasi(sol, S, G)
        for d in desenler:
            for kip in kipler:
                t0 = time.time()
                if kip == "son":
                    pts = gecmis[-1][1][d]
                else:
                    parca = [((g[1][d] @ g[2].T + g[3]) - t) @ R for g in gecmis]   # R_n^T (R_j p + t_j - t_n)
                    pts = np.concatenate(parca).astype(np.float32)
                vlp = pgm.cart_pts_to_depth_image(xp.asarray(pts), CI, (tg.H, tg.W), T_cam_lidar=T_OPT, nearest=True)
                yay, _, ic, crop = h.pg_calistir(S_x.copy(), S_pre.copy(), vlp.copy(), "B", "lidar", **PG_AYAR)
                V = h.np_(vlp)
                Vm = np.isfinite(V)
                tt, bb, ll, rr = crop
                bant = np.zeros_like(Vm)
                bant[tt:tg.H - bb, ll:tg.W - rr] = True
                ey = h.np_(pgm.nearest_fill(vlp)) if Vm.any() else np.full_like(V, np.nan)
                ey = np.where(bant, ey, np.nan)
                sure["pg"] = sure.get("pg", 0) + time.time() - t0
                t0 = time.time()
                lidarsiz = Ggec & ~cv2.dilate(Vm.astype(np.uint8), np.ones((3, 3), np.uint8)).astype(bool)
                kollar = {"sgbm": S, "en_yakin": ey, "pg": yay, "pg_ic": ic}
                for kol, D in kollar.items():
                    top.ekle((kol, d, kip, "tum"), D, G, Ggec)
                    top.ekle((kol, d, kip, "lidarsiz"), D, G, lidarsiz)
                    if kol in ("sgbm", "pg"):
                        od, og, nk = orb_sgbm if kol == "sgbm" else orb_hatasi(sol, D, G)
                        m = (og > 0) & (og <= a.gt_max)
                        top.ekle((kol, d, kip, "orb"), od[m], og[m], np.ones(m.sum(), bool))
                        top.t.setdefault((kol, d, kip, "orb_sayi", "-"), np.zeros(8))[:2] += [1, nk]
                # LiDAR girdisinin kendisi (birikimde taşıma doğruluğunun denetimi): LiDAR piksellerinde GT'ye fark
                top.ekle(("lidar_girdi", d, kip, "lidar_pikseli"), V, G, Ggec & Vm)
                sure["olcum"] = sure.get("olcum", 0) + time.time() - t0
        no += 1
        if no % 20 == 0:
            print(f"  {no} kare (kare {i}), {time.time() - t_bas:.0f} s; " +
                  ", ".join(f"{k} {v / no:.2f} s/kare" for k, v in sure.items()), flush=True)
        if a.kare_sayisi and no >= a.kare_sayisi:
            break
    ek = (f"yol {a.yol}\nkare {no}, adım {a.adim}, H {a.H}, gt_max {a.gt_max}, gürültü {a.gurultu}\n"
          f"desenler {desenler}\nkipler {kipler}\nsüre {time.time() - t_bas:.0f} s; " +
          ", ".join(f"{k} {v / max(no, 1):.2f} s/kare" for k, v in sure.items()) + "\n")
    top.yaz(a.cikti, ek)
    print(ek, flush=True)


if __name__ == "__main__":
    main()
