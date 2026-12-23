"""10 tarama birikimi, etiketli (container, GPU): şimdiki taramanın 16 kanalı ham (K3 bag'iyle aynı) + önceki 9 taramanın
16 kanal noktaları işaretli (görüntü anı − 0.5 ms'deki velo çerçevesinde; tarama başına üç noktadan biri).
  birikim.py <D> <parça> <parça sayısı> --poz ekf|gt|<tum yolu, IMU çerçevesi> --ek <ad>    -> veri/bag/<D>/<ad><parça>.bag
  --eski_bicim: eski z16x10 biçimi (hepsi işaretsiz, seyreltmesiz, time = 0, başlık = tetik)
İşaretli nokta: intensity = −1000 − 100·0.02; ring = yaş << 8 | bayrak (1: görünürlük denetiminden geçti)."""
import argparse
import json
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import pgd  # noqa: E402
from pgd import h, ko, np, pgm, xp  # noqa: E402
sys.path.insert(0, f"{pgd.KOK}/lvio/onhesap")
import ortak as o  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("dizi"); ap.add_argument("parca", type=int); ap.add_argument("n", type=int)
    ap.add_argument("--poz", default="ekf"); ap.add_argument("--poz_cerceve", default="imu", choices=["imu", "velo"]); ap.add_argument("--ek", required=True); ap.add_argument("--eski_bicim", action="store_true")
    ap.add_argument("--tarama", type=int, default=10, help="biriktirilen tarama sayısı (1: yalnız şimdiki tarama, hareketi düzeltilmiş)")
    ap.add_argument("--lvisam_ele", action="store_true", help="eski biçimde yalnız LVI-SAM'ın menzil görüntüsünde kalacak nokta (hücre başına ilk; 16 x 1800, >= 1 m)")
    a = ap.parse_args()
    N = a.tarama
    D = ko.Dizi(a.dizi)
    BAZ = 1317340800.0 if D.surus.startswith("2011_09_30") else 1317600000.0
    Tiv = np.linalg.inv(D.kal["T_velo_imu"])
    if a.poz == "ekf":
        poz = ko.PozTablosu.tum(f"{ko.CIKTI}/ekf/{a.dizi}.tum", T_ek=Tiv)
    elif a.poz == "gt":
        poz = ko.PozTablosu.matrislerden(D.t_tetik, D.gt())
    else:
        q = np.loadtxt(a.poz).reshape(-1, 8)
        poz = ko.PozTablosu(q[:, 0] - BAZ, q[:, 1:4], q[:, 4:8], T_ek=Tiv if a.poz_cerceve == "imu" else None)
    b0, b1 = D.n * a.parca // a.n, D.n * (a.parca + 1) // a.n
    yol = f"{pgd.KOK}/veri/bag/{a.dizi}/{a.ek}{a.parca}.bag"
    if os.path.exists(yol):
        os.remove(yol)
    w = o.Bag1(yol)
    gec, say, t0 = [], dict(kare=0, eski=0, atilan=0), time.time()
    for i in range(max(0, b0 - N + 1), b1):
        p4 = np.fromfile(f"{D.kok}/velodyne_points/data/{D.bas + i:010d}.bin", np.float32).reshape(-1, 4)
        p = p4[:, :3].astype(np.float64)
        r = ko.halkalar(p)
        if r is None:
            continue
        m = np.flatnonzero(r % 4 == 0)
        tn = ko.nokta_zamani(p[m], D.t_bas[i], D.t_son[i])
        rk = ((63 - r[m]) // 4).astype(np.uint16)
        gec.append((i, ko.dunyaya(p[m], tn, poz), rk, p4[m, 3]))
        gec[:] = [x for x in gec if x[0] > i - N]
        if i < b0:
            continue
        tr = D.t_tetik[i] if a.eski_bicim else D.t_kam[i] - 0.0005
        L = [ko.sensore(x[1], poz, tr) for x in reversed(gec)]                       # en yeni önde
        yas = np.concatenate([np.full(len(x[2]), i - x[0]) for x in reversed(gec)])
        hr, it = np.concatenate([x[2] for x in reversed(gec)]), np.concatenate([x[3] for x in reversed(gec)])
        n0 = len(L[0])
        X = np.concatenate(L)
        gor = h.np_(pgm.visible_mask(xp.asarray(X.astype(np.float32)), xp.asarray(L[0].astype(np.float32)), xp.asarray(rk.astype(np.int32)),
                                     0.2, az_bins=2008))
        if a.eski_bicim:
            k = np.flatnonzero(gor)
            if a.lvisam_ele:                                                         # imageProjection.cpp projectPointCloud ile aynı hücre
                q = X[k].astype(np.float32)
                y = (np.degrees(np.arctan2(q[:, 0], q[:, 1])) - 90.0) / 0.2
                sut = -(np.sign(y) * np.floor(np.abs(y) + 0.5)).astype(np.int64) + 900
                sut[sut >= 1800] -= 1800
                iyi = (np.linalg.norm(q, axis=1) >= 1.0) & (sut >= 0) & (sut < 1800)
                huc = hr[k].astype(np.int64) * 1800 + sut
                k, huc = k[iyi], huc[iyi]
                _, ilk = np.unique(huc, return_index=True)                           # return_index: ilk görülen (sıra: en yeni tarama önde)
                k = k[np.sort(ilk)]
            msg = o.bulut_msg(tr + BAZ, "velodyne", X[k].astype(np.float32), it[k], hr[k], np.zeros(len(k), np.float32), i)
        else:
            k = np.arange(n0, len(X))[i % 3::3]                                      # eski noktaların üçte biri
            T = np.concatenate([tn - D.t_bas[i], np.full(len(k), tr - D.t_bas[i])])
            so = np.argsort(T, kind="stable")
            msg = o.bulut_msg(D.t_bas[i] + BAZ, "velodyne", np.concatenate([p4[m, :3], X[k].astype(np.float32)])[so],
                              np.concatenate([p4[m, 3], np.full(len(k), -1002.0, np.float32)])[so],
                              np.concatenate([rk, (yas[k] << 8 | gor[k]).astype(np.uint16)])[so], T[so], i)
            say["eski"] += len(k)
        say["atilan"] += int((~gor).sum())
        w.yaz("/points_raw", msg, int(round((D.t_son[i] + BAZ) * 1e9)))
        say["kare"] += 1
    w.kapat()
    print(a.dizi, a.ek, a.parca, json.dumps(say), f"{time.time() - t0:.0f} s", flush=True)


if __name__ == "__main__":
    main()
