#!/usr/bin/env python3
"""TartanGround'da derinlik doğrulaması: SGBM, PG (pg_son ayarı) ve ham LiDAR, farklı halka sayılarında, GT derinliğe karşı.
Container'da, GPU ile (HARNESS_GPU=1; görünürlük denetimi cupyx.scatter_max istiyor): sfitc/pg.py'yi
scripts/pg_harness/pg_harness.py üstünden aynen çağırır.

Her değerlendirme karesinde (ön sol kamera, 640x640, fx = fy = 320, cx = cy = 319.5):
- GT: depth_lcam_front (simülatörün piksel başına düzlemsel derinliği); geçerli: 0 < GT <= --gt_max (40 m).
- sgbm: lcam_front–rcam_front stereo (taban 0.25 m), OpenCV StereoSGBM: MODE_SGBM_3WAY, minDisparity 0,
  numDisparities 128, blockSize 5, P1 = 8·5² = 200, P2 = 32·5² = 800, disp12MaxDiff 1, uniquenessRatio 10,
  speckleWindowSize 100, speckleRange 2, gri görüntü; Z = f·B / d (d > 0). PG'de ZED'in yerini alır.
- LiDAR: tg_veri.DESENLER'deki desenler derinlik küpünden üretilir (gürültüsüz, ≤ 100 m, azimut adımı 0.1°).
  Kipler: son (yalnız bu karenin taraması); birikim (son --H tarama GT pozlarla bu kareye taşınır: CitrusFarm'daki
  LU = 10'un pozu kusursuz eşi); birikim_gor (birikim + PG düğümünün görünürlük denetimi sfitc/pg.py visible_mask,
  tau 0.2, en yeni tarama başvuru: önünde en yeni taramanın ölçtüğü yüzey olan eski noktalar atılır).
  LU_MAX_NOKTA sınırı uygulanmaz (CitrusFarm'a özgü yük sınırı).
- Kollar: sgbm; lidar (ham LiDAR: derinlik yalnız LiDAR piksellerinde, z-tamponuyla en yakın nokta); en_yakin (LiDAR
  pikselleri en yakın komşuyla doldurulmuş, LiDAR'ın düştüğü dikdörtgende; başvuru); pg (düğümün yayınladığı derinlik);
  pg_ic (PG'nin silmeden önceki iç sonucu, LiDAR dikdörtgeninde). PG ayarı pg_son: harness "B" bağlamı (extrinsic,
  nearest, auto_crop, final_force, keep_lidar, lpf_pad 32), hole_fill lidar, PG_LPF_MASKELI true, PG_ZED_AGIRLIK 0.25,
  PG_ITER 5, PG_NCUTOFF 0.16, gaussian, PG_DIFF_MAX 50, zed_max 20.
- Piksel kümeleri: tum (GT'si geçerli her piksel); lidarsiz (üstüne girdi LiDAR noktası düşmeyen pikseller); orb
  (RTAB-Map gibi: ORB 2000 nokta, maske = kolun geçerli derinliği; derinlik util2d::getDepth gibi). Kapsam: kolun
  geçerli olduğu küme payı; orb'da GT derinliği maske yapılınca (kusursuz derinlik) seçilen nokta sayısına oran.
- Erim: en yakın LiDAR pikseline öklid uzaklığı (px) kutuları 0 (LiDAR pikseli), 0–1, 1–2, 2–3, 3–5, 5–10, 10–20, >20;
  ortak küme (GT ve SGBM geçerli) üstünde, her kol aynı piksellerde.
Saklanan (anahtar başına): n, Σ|e|, Σe, küme büyüklüğü, |e|/GT'nin log-ızgara histogramı (medyan için; 1e-5…10, 600
bölme, bölme genişliği ~%2.3). tg_ozet.py tabloya döker.
Kullanım: tg_pg.py <yörünge dizini> <çıktı.npz> [--adim 5] [--H 10] [--kare_sayisi N]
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
ndi_x = pgm.cupyx.scipy.ndimage
CI = SimpleNamespace(k=[tg.F, 0.0, tg.C, 0.0, tg.F, tg.C, 0.0, 0.0, 1.0])
T_OPT = (xp.asarray(tg.R_NED_OPT), xp.zeros(3, dtype=xp.float32))
FLU = np.array([1, -1, -1], np.float32)          # NED -> (x ileri, y sol, z yukarı): visible_mask'in çerçevesi
GT_KUTU = [(0, 10), (10, 20), (20, 40), (0, 40)]
UZ_KUTU = [("0", -1, 0), ("0-1", 0, 1), ("1-2", 1, 2), ("2-3", 2, 3), ("3-5", 3, 5), ("5-10", 5, 10), ("10-20", 10, 20),
           (">20", 20, 1e9)]
KENAR = np.logspace(-5, 1, 601)
NV = 4 + len(KENAR) + 1
SGBM = cv2.StereoSGBM_create(minDisparity=0, numDisparities=128, blockSize=5, P1=8 * 25, P2=32 * 25, disp12MaxDiff=1,
                             uniquenessRatio=10, speckleWindowSize=100, speckleRange=2, mode=cv2.STEREO_SGBM_MODE_SGBM_3WAY)
PG_AYAR = dict(maskeli=True, zed_agirlik=0.25, iterasyon=5)
VIS_TAU = 0.2


def sgbm(sol, sag):
    d = SGBM.compute(sol, sag).astype(np.float32) / 16.0
    return np.where(d > 0, tg.F * tg.TABAN / np.maximum(d, 1e-6), np.nan).astype(np.float32)


class Toplam:
    def __init__(self):
        self.t = {}

    def ekle(self, k, D, G, kume, kume_n=None):
        ok = kume & np.isfinite(D) & (D > 0)
        d, g = D[ok].astype(np.float64), G[ok].astype(np.float64)
        e = d - g
        v = self.t.setdefault(k, np.zeros(NV))
        v[0] += len(e)
        v[1] += np.abs(e).sum()
        v[2] += e.sum()
        v[3] += kume.sum() if kume_n is None else kume_n
        v[4:] += np.bincount(np.searchsorted(KENAR, np.abs(e) / g), minlength=len(KENAR) + 1)

    def ekle_gt(self, k, D, G, kume):
        for a, b in GT_KUTU:
            self.ekle(k + (f"{a}-{b}",), D, G, kume & (G > a) & (G <= b))

    def yaz(self, yol, ek):
        anahtar = sorted(self.t)
        np.savez_compressed(yol, anahtar=np.array(["|".join(k) for k in anahtar]),
                            deger=np.stack([self.t[k] for k in anahtar]), kenar=KENAR, bilgi=np.array(ek))


def orb_hatasi(gri, D, G):
    """RTAB-Map gibi: maske = D geçerli; ORB noktaları; derinlik getDepth ile. Dönüş: (nokta derinliği, nokta GT'si)."""
    Dn = np.where(np.isfinite(D), D, 0).astype(np.float32)
    if not (Dn > 0).any():
        return np.zeros(0), np.zeros(0)
    x, y, _ = h.orb(gri, Dn)
    if len(x) == 0:
        return np.zeros(0), np.zeros(0)
    d, u, v = h.get_depth(Dn, x, y)
    return d, G[v, u].astype(np.float64)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("yol")
    p.add_argument("cikti")
    p.add_argument("--adim", type=int, default=5)
    p.add_argument("--H", type=int, default=10)
    p.add_argument("--desen", default="r16,r32,r64,r128")
    p.add_argument("--pg_desen", default="r16,r32,r64")
    p.add_argument("--kip", default="son,birikim,birikim_gor")
    p.add_argument("--gt_max", type=float, default=40.0)
    p.add_argument("--kare_sayisi", type=int, default=0, help="0: hepsi; yoksa ilk N değerlendirme karesi (deneme)")
    a = p.parse_args()
    assert h.GPU, "HARNESS_GPU=1 gerekli (görünürlük denetimi cupyx.scatter_max kullanıyor)"

    y = tg.Yorunge(a.yol)
    desenler, pg_desen, kipler = a.desen.split(","), set(a.pg_desen.split(",")), a.kip.split(",")
    isin = {d: tg.Isinlar(tg.DESENLER[d], y.kam_R) for d in desenler}
    top = Toplam()
    gecmis = []        # (kare, {desen: (noktalar (gövde, NED), halka)}, R, t)
    sure, no = {}, 0
    t_bas = time.time()
    print(f"{a.yol}: {y.n} kare, adım {a.adim}, H {a.H}; desenler {desenler}, PG {sorted(pg_desen)}; kipler {kipler}",
          flush=True)
    birikim = any(k.startswith("birikim") for k in kipler)
    ilk = a.H - 1 if birikim else 0
    for i in range(y.n):
        degerlendir = i >= ilk and (i - ilk) % a.adim == 0
        gerekli = degerlendir or (birikim and any(j >= ilk and (j - ilk) % a.adim == 0 for j in range(i, i + a.H)))
        if not gerekli:
            continue
        t0 = time.time()
        kup = y.kup(i)
        R, t = y.T(i)
        gecmis.append((i, {d: isin[d].tara(kup) for d in desenler}, R, t))
        gecmis = [g for g in gecmis if g[0] > i - a.H]
        sure["sentez"] = sure.get("sentez", 0) + time.time() - t0
        if not degerlendir:
            continue
        G = kup[0]
        Ggec = np.isfinite(G) & (G > 0) & (G <= a.gt_max)
        t0 = time.time()
        sol = y.gri("lcam_front", i)
        S = sgbm(sol, y.gri("rcam_front", i))
        Sgec = np.isfinite(S)
        ortak = Ggec & Sgec
        S_x = xp.asarray(S)
        S_pre = pgm.zed_preproc(S_x.copy(), h.ZED_MAX)
        _, og_ref = orb_hatasi(sol, np.where(Ggec, G, np.nan), G)   # kusursuz derinlikle ORB: kapsamın paydası
        orb_ref = int(((og_ref > 0) & (og_ref <= a.gt_max)).sum())
        top.ekle_gt(("sgbm", "-", "-", "tum"), S, G, Ggec)
        od, og = orb_hatasi(sol, S, G)
        top.ekle_gt(("sgbm", "-", "-", "orb"), od, og, (og > 0) & (og <= a.gt_max))
        top.t.setdefault(("orb_ref", "-", "-", "-", "-"), np.zeros(NV))[:2] += [1, orb_ref]
        sure["sgbm"] = sure.get("sgbm", 0) + time.time() - t0
        for d in desenler:
            p_son, h_son = gecmis[-1][1][d]
            for kip in kipler:
                t0 = time.time()
                if kip == "son":
                    pts = p_son
                else:
                    pts = np.concatenate([((g[1][d][0] @ g[2].T + g[3]) - t) @ R for g in gecmis]).astype(np.float32)
                pts_x = xp.asarray(pts)
                if kip == "birikim_gor":
                    gor = pgm.visible_mask(pts_x * xp.asarray(FLU), xp.asarray(p_son * FLU), xp.asarray(h_son), VIS_TAU)
                    top.t.setdefault(("gorunurluk", d, kip, "-", "-"), np.zeros(NV))[:2] += [len(pts), int(gor.sum())]
                    pts_x = pts_x[gor]
                vlp = pgm.cart_pts_to_depth_image(pts_x, CI, (tg.H, tg.W), T_cam_lidar=T_OPT, nearest=True)
                V = h.np_(vlp)
                Vm = np.isfinite(V)
                kollar = {"lidar": V}
                if Vm.any():
                    crop = pgm.lidar_crop(vlp, h.KIRP_720P)
                    tt, bb, ll, rr = crop
                    bant = np.zeros_like(Vm)
                    bant[tt:tg.H - bb, ll:tg.W - rr] = True
                    kollar["en_yakin"] = np.where(bant, h.np_(pgm.nearest_fill(vlp)), np.nan)
                    uz = h.np_(ndi_x.distance_transform_edt(xp.asarray(~Vm)))
                else:
                    uz = np.full(Vm.shape, 1e9)
                if d in pg_desen:
                    yay, _, ic, _ = h.pg_calistir(S_x.copy(), S_pre.copy(), vlp.copy(), "B", "lidar", **PG_AYAR)
                    kollar["pg"], kollar["pg_ic"] = yay, ic
                sure["pg"] = sure.get("pg", 0) + time.time() - t0
                t0 = time.time()
                for kol, D in kollar.items():
                    top.ekle_gt((kol, d, kip, "tum"), D, G, Ggec)
                    if kol != "lidar":
                        top.ekle_gt((kol, d, kip, "lidarsiz"), D, G, Ggec & ~Vm)
                    od, og = orb_hatasi(sol, D, G)
                    top.ekle_gt((kol, d, kip, "orb"), od, og, (og > 0) & (og <= a.gt_max))
                top.ekle_gt(("sgbm", d, kip, "lidarsiz"), S, G, Ggec & ~Vm)
                for ad, lo, hi in UZ_KUTU:
                    m = ortak & (uz > lo) & (uz <= hi)
                    for kol, D in [("sgbm", S)] + [(k, kollar[k]) for k in ("en_yakin", "pg", "pg_ic") if k in kollar]:
                        top.ekle((kol, d, kip, "uzak_" + ad, "0-40"), D, G, m)
                top.t.setdefault(("lidar_piksel", d, kip, "-", "-"), np.zeros(NV))[:2] += [1, int(Vm.sum())]
                sure["olcum"] = sure.get("olcum", 0) + time.time() - t0
        no += 1
        if no % 20 == 0:
            print(f"  {no} kare (kare {i}), {time.time() - t_bas:.0f} s; " +
                  ", ".join(f"{k} {v / no:.2f} s/kare" for k, v in sure.items()), flush=True)
        if a.kare_sayisi and no >= a.kare_sayisi:
            break
    ek = (f"yol {a.yol}\nkare {no}, adım {a.adim}, H {a.H}, gt_max {a.gt_max}\ndesenler {desenler}, PG {sorted(pg_desen)}\n"
          f"kipler {kipler}\nsüre {time.time() - t_bas:.0f} s; " +
          ", ".join(f"{k} {v / max(no, 1):.2f} s/kare" for k, v in sure.items()) + "\n")
    top.yaz(a.cikti, ek)
    print(ek, flush=True)


if __name__ == "__main__":
    main()
