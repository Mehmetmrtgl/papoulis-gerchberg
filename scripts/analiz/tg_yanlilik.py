#!/usr/bin/env python3
"""TartanGround: birikimin getirdiği pozitif derinlik yanlılığının kaynağı (r16, GT pozları, gürültüsüz LiDAR).

tg_pg.py ile aynı veri, aynı PG ayarı ve aynı görünürlük denetimi; ek olarak nokta düzeyinde sınıflama:
- Birikmiş LiDAR pikseli (z-tamponunu kazanan nokta) için e = z − GT; sınıf: arkada (e > tol: önündeki yüzeyin
  arkasında kalan eski nokta, "görünmemesi gereken"), önde (e < −tol), doğru; tol = max(0.3 m, 0.05·GT).
- Boyutlar: taramanın yaşı k (0 = en yeni), GT uzaklığı, GT derinlik kenarına uzaklık (3x3 komşulukta en büyük / en
  küçük GT > 1.15 olan piksel kenar; gökyüzü 1e4 m).
- Görünürlük denetimi (kip birikim_gor): sınıf başına atılan pay (z-tamponundan önce, bütün noktalar).
- PG düzeyi: PG çıktısının yanlılığı LiDAR pikselinde ve LiDAR'sız piksellerde "arkada" LiDAR pikseline uzaklığa göre.
- ORB noktalarında işaretli göreli hata (e/GT) histogramı: VO'nun ölçeğine giden yanlılık.
Kullanım (container, HARNESS_GPU=1): tg_yanlilik.py <yörünge dizini> [...] --cikti çıktı.json [--adim 25] [--H 10]
"""
import argparse
import json
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "pg_harness"))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "tartanground"))
import pg_harness as h  # noqa: E402
import tg_veri as tg  # noqa: E402
import tg_pg  # noqa: E402
import numpy as np  # noqa: E402

xp, pgm = h.xp, h.pgm
_ndx = pgm.cupyx.scipy.ndimage


class ndi:  # container'da scipy yok: cupyx (GPU) ile aynı işlemler, numpy döner
    @staticmethod
    def maximum_filter(a, s):
        return h.np_(_ndx.maximum_filter(xp.asarray(a), s))

    @staticmethod
    def minimum_filter(a, s):
        return h.np_(_ndx.minimum_filter(xp.asarray(a), s))

    @staticmethod
    def distance_transform_edt(m):
        return h.np_(_ndx.distance_transform_edt(xp.asarray(m)))
YAS = [("0", 0, 0), ("1-3", 1, 3), ("4-6", 4, 6), ("7-9", 7, 9)]
GTK = [("0-10", 0, 10), ("10-20", 10, 20), ("20-40", 20, 40)]
KEN = [("0-1", -1, 1), ("1-3", 1, 3), ("3-6", 3, 6), (">6", 6, 1e9)]
ARK = [("1-2", 0, 2), ("2-5", 2, 5), ("5-10", 5, 10), (">10", 10, 1e9)]
REL_KENAR = np.linspace(-1, 1, 801)


class Say:
    def __init__(self):
        self.t = {}

    def ekle(self, k, e):
        v = self.t.setdefault(k, [0, 0.0, 0.0])
        v[0] += int(e.size)
        v[1] += float(e.sum())
        v[2] += float(np.abs(e).sum())


def sinif(e, g):
    tol = np.maximum(0.3, 0.05 * g)
    return np.where(e > tol, "arkada", np.where(e < -tol, "onde", "dogru"))


def izdusum(pts):
    cam = pts @ tg.R_NED_OPT.T
    Z = cam[:, 2]
    with np.errstate(divide="ignore", invalid="ignore"):
        u = np.round(cam[:, 0] * tg.F / Z + tg.C).astype(np.int64)
        v = np.round(cam[:, 1] * tg.F / Z + tg.C).astype(np.int64)
    ok = (Z > 0) & np.isfinite(Z) & (u >= 0) & (u < tg.W) & (v >= 0) & (v < tg.H)
    return ok, v * tg.W + u, Z


def main():
    p = argparse.ArgumentParser()
    p.add_argument("yollar", nargs="+")
    p.add_argument("--cikti", required=True)
    p.add_argument("--adim", type=int, default=25)
    p.add_argument("--H", type=int, default=10)
    p.add_argument("--gt_max", type=float, default=40.0)
    a = p.parse_args()
    assert h.GPU
    S_ = Say()
    rel_hist = {}
    gor_say = {}
    t_bas, no = time.time(), 0
    for yol in a.yollar:
        y = tg.Yorunge(yol)
        isin = tg.Isinlar(tg.DESENLER["r16"], y.kam_R)
        for i in range(a.H - 1, y.n, a.adim):
            gec = []
            for j in range(i - a.H + 1, i + 1):
                pts_j, h_j = isin.tara(y.kup(j))
                R_j, t_j = y.T(j)
                gec.append((pts_j, h_j, R_j, t_j, i - j))
            R, t = gec[-1][2], gec[-1][3]
            kup = y.kup(i)
            G = kup[0]
            Ggec = np.isfinite(G) & (G > 0) & (G <= a.gt_max)
            G2 = np.where(np.isfinite(G) & (G > 0), G, 1e4)
            kenar = (ndi.maximum_filter(G2, 3) / np.maximum(ndi.minimum_filter(G2, 3), 1e-3)) > 1.15
            ken_uz = ndi.distance_transform_edt(~kenar)
            sol = y.gri("lcam_front", i)
            S = tg_pg.sgbm(sol, y.gri("rcam_front", i))
            S_x = xp.asarray(S)
            S_pre = pgm.zed_preproc(S_x.copy(), h.ZED_MAX)
            od, og = tg_pg.orb_hatasi(sol, S, G)
            m = (og > 0) & (og <= a.gt_max)
            rel_hist.setdefault("sgbm", np.zeros(len(REL_KENAR) + 1))[:] += np.bincount(
                np.searchsorted(REL_KENAR, (od[m] - og[m]) / og[m]), minlength=len(REL_KENAR) + 1)
            p_son, h_son = gec[-1][0], gec[-1][1]
            tum = np.concatenate([((g[0] @ g[2].T + g[3]) - t) @ R for g in gec]).astype(np.float32)
            yas = np.concatenate([np.full(len(g[0]), g[4]) for g in gec])
            for kip in ("son", "birikim", "birikim_gor"):
                if kip == "son":
                    pts, ya = p_son.astype(np.float32), np.zeros(len(p_son), int)
                else:
                    pts, ya = tum, yas
                if kip == "birikim_gor":
                    gor = h.np_(pgm.visible_mask(xp.asarray(pts * tg_pg.FLU), xp.asarray(p_son * tg_pg.FLU),
                                                 xp.asarray(h_son), tg_pg.VIS_TAU)).astype(bool)
                    ok, flat, Z = izdusum(pts)
                    okg = ok.copy()
                    okg[ok] = Ggec.flat[flat[ok]]
                    e_all = Z[okg] - G.flat[flat[okg]]
                    c_all = sinif(e_all, G.flat[flat[okg]])
                    for c in ("arkada", "onde", "dogru"):
                        for yk, lo, hi in YAS:
                            mm = (c_all == c) & (ya[okg] >= lo) & (ya[okg] <= hi)
                            v = gor_say.setdefault(f"{c}|{yk}", [0, 0])
                            v[0] += int(mm.sum())
                            v[1] += int((mm & ~gor[okg]).sum())
                    pts, ya = pts[gor], ya[gor]
                ok, flat, Z = izdusum(pts)
                flat, Z, yk_ = flat[ok], Z[ok], ya[ok]
                o = np.lexsort((Z, flat))
                flat, Z, yk_ = flat[o], Z[o], yk_[o]
                ilk = np.r_[True, flat[1:] != flat[:-1]]
                flat, Z, yk_ = flat[ilk], Z[ilk], yk_[ilk]
                gm = Ggec.flat[flat]
                fw, Zw, aw = flat[gm], Z[gm], yk_[gm]
                gw = G.flat[fw].astype(np.float64)
                e = Zw - gw
                cl = sinif(e, gw)
                kw = ken_uz.flat[fw]
                S_.ekle((kip, "lidar", "hepsi"), e)
                for c in ("arkada", "onde", "dogru"):
                    S_.ekle((kip, "lidar", "sinif", c), e[cl == c])
                    for ad, lo, hi in KEN:
                        S_.ekle((kip, "lidar", "sinif×kenar", c, ad), e[(cl == c) & (kw > lo) & (kw <= hi)])
                    for ad, lo, hi in YAS:
                        S_.ekle((kip, "lidar", "sinif×yas", c, ad), e[(cl == c) & (aw >= lo) & (aw <= hi)])
                    for ad, lo, hi in GTK:
                        S_.ekle((kip, "lidar", "sinif×gt", c, ad), e[(cl == c) & (gw > lo) & (gw <= hi)])
                # PG (tg_pg ile aynı giriş: pgm izdüşümü)
                vlp = pgm.cart_pts_to_depth_image(xp.asarray(pts), tg_pg.CI, (tg.H, tg.W), T_cam_lidar=tg_pg.T_OPT,
                                                  nearest=True)
                V = h.np_(vlp)
                Vm = np.isfinite(V)
                arkada = np.zeros(G.shape, bool)
                arkada.flat[fw[cl == "arkada"]] = True
                ark_uz = ndi.distance_transform_edt(~arkada) if arkada.any() else np.full(G.shape, 1e9)
                yay, _, _, _ = h.pg_calistir(S_x.copy(), S_pre.copy(), vlp.copy(), "B", "lidar", **tg_pg.PG_AYAR)
                P = h.np_(yay) if not isinstance(yay, np.ndarray) else yay
                pv = Ggec & np.isfinite(P) & (P > 0)
                ep = (P - G)[pv].astype(np.float64)
                S_.ekle((kip, "pg", "hepsi"), ep)
                S_.ekle((kip, "pg", "lidar_pikseli"), (P - G)[pv & Vm].astype(np.float64))
                S_.ekle((kip, "pg", "arkada_lidar_pikseli"), (P - G)[pv & arkada].astype(np.float64))
                for ad, lo, hi in ARK:
                    mm = pv & ~Vm & (ark_uz > lo) & (ark_uz <= hi)
                    S_.ekle((kip, "pg", "lidarsiz×arkaya_uzaklik", ad), (P - G)[mm].astype(np.float64))
                for ad, lo, hi in KEN:
                    mm = pv & ~Vm & (ken_uz > lo) & (ken_uz <= hi)
                    S_.ekle((kip, "pg", "lidarsiz×kenar", ad), (P - G)[mm].astype(np.float64))
                od, og = tg_pg.orb_hatasi(sol, P, G)
                m = (og > 0) & (og <= a.gt_max)
                rel_hist.setdefault(f"pg|{kip}", np.zeros(len(REL_KENAR) + 1))[:] += np.bincount(
                    np.searchsorted(REL_KENAR, (od[m] - og[m]) / og[m]), minlength=len(REL_KENAR) + 1)
                S_.ekle((kip, "pg_orb", "hepsi"), (od[m] - og[m]).astype(np.float64))
            no += 1
            if no % 10 == 0:
                print(f"  {no} kare ({os.path.basename(yol)} {i}), {time.time() - t_bas:.0f} s", flush=True)
    json.dump({"kare": no, "adim": a.adim, "H": a.H, "say": {"|".join(k): v for k, v in S_.t.items()},
               "gor": gor_say, "rel_kenar": REL_KENAR.tolist(), "rel_hist": {k: v.tolist() for k, v in rel_hist.items()}},
              open(a.cikti, "w"))
    print(f"bitti: {no} kare, {time.time() - t_bas:.0f} s -> {a.cikti}", flush=True)


if __name__ == "__main__":
    main()
