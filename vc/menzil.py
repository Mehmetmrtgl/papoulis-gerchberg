"""LiDAR uzaklık görüntüsünde PG bulutları (container, GPU; yöntem: menzil_ortak.py).
  menzil.py <D> <parça> <parça sayısı> [--poz <tum, IMU çerçevesi>] [--yalniz_ozet]    -> veri/bag/<D>/m<parça>.bag, ima<parça>.bag, imb<parça>.bag
  ... --poz ekf                                                                         -> e<parça>.bag, iea<parça>.bag, ieb<parça>.bag: hareket düzeltmesi ve birikim EKF ile
                                                                                           (OXTS ileri hızı + jiroskop, docs/kitti_kanal.md §2e; hız GPS destekli)
  ... --poz ekf --ekf_tum <tum> --ek ed                                                 -> ed<parça>.bag, ieda, iedb: başka (ör. eğimi düzeltilmiş) EKF yörüngesiyle
  ... --ters                                                                            -> n<parça>.bag, ina<parça>.bag, inb<parça>.bag: süzgeç 1/uzaklık üzerinde, kaynak 10 ve 11
Her yinelemede ölçümler geri konur, kamera yalnız başlangıçta girer. Ölçümler: 16 kanal ("t": yalnız şimdiki tarama; "o": buna ek önceki 9 taramadan,
şimdiki taramanın girmediği her 0.5 m hücreye en yeni ölçüm). Hareket düzeltmesi ve birikim --poz ile (varsayılan: düz 16 FAST-LIVO2'nin
kendi pozu). Başvuru anı: görüntü anı − 0.5 ms. PG noktası: ölçümsüz ve kamera başlangıcı olan hücre, hücre merkezinin yönünde.
m bag'i (FAST-LIVO2): gerçek 16 (ham) + eski taramalar (birikim.py ile aynı: ring = yaş << 8 | görünür) + PG (ring = kaynak << 8 | bayrak; bayrak 1:
  her üçüncü nokta, bayrak süzgeci açıkken seçilir). PG kaynakları: AYAR.
ima / imb (LVI-SAM): gerçek 16 + PG (kaynak 10 / 11), halka 63 - r, intensity -1000."""
import argparse
import json
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import menzil_ortak as mo  # noqa: E402
import pgd  # noqa: E402
from pgd import h, ko, np, pgm, xp  # noqa: E402
sys.path.insert(0, f"{pgd.KOK}/lvio/onhesap")
import ortak as o  # noqa: E402

AYAR = {0: ("t", 0.16), 10: ("o", 0.16), 11: ("o", 0.48), 12: ("t", 0.48)}            # kaynak: (ölçüm girdisi, düşey σ); yatay σ 0.16
LV = {"ima": 10, "imb": 11}
AYAR_TERS, LV_TERS = {k: AYAR[k] for k in (10, 11)}, {"ina": 10, "inb": 11}
YIN, N = 5, 10


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("dizi"); ap.add_argument("parca", type=int); ap.add_argument("n", type=int)
    ap.add_argument("--poz", default=""); ap.add_argument("--yalniz_ozet", action="store_true", help="bag yazmaz; pay ve gizli halka denetimi (her 20. kare)")
    ap.add_argument("--ters", action="store_true", help="süzgeç 1/uzaklık üzerinde")
    ap.add_argument("--ekf_tum", default="", help="--poz ekf için başka bir EKF yörüngesi (vc/ekf_duzelt.py)"); ap.add_argument("--ek", default="e", help="--poz ekf bag'lerinin adı")
    a = ap.parse_args()
    AY, LVB, ANA = (AYAR_TERS, LV_TERS, "n") if a.ters else (AYAR, LV, "m")
    if a.poz == "ekf":
        assert not a.ters
        AY, LVB, ANA = AYAR_TERS, {f"i{a.ek}a": 10, f"i{a.ek}b": 11}, a.ek
    D = ko.Dizi(a.dizi); kal = D.kal
    BAZ = 1317340800.0 if D.surus.startswith("2011_09_30") else 1317600000.0
    if a.poz == "ekf":
        poz = ko.PozTablosu.tum(a.ekf_tum or f"{ko.CIKTI}/ekf/{a.dizi}.tum", T_ek=np.linalg.inv(kal["T_velo_imu"]))
    else:
        q = np.loadtxt(a.poz or f"{pgd.KOK}/sonuc/fl/k16_{a.dizi}_f0/fastlivo2_poz.txt").reshape(-1, 8)
        q = q[np.argsort(q[:, 0], kind="stable")]
        poz = ko.PozTablosu(q[:, 0] - BAZ, q[:, 1:4], q[:, 4:8], T_ek=np.linalg.inv(kal["T_velo_imu"]))
    P = pgd.PG(D, poz)
    M = {k: xp.asarray(mo.maske(sv)) for k, (_, sv) in AY.items()}
    b0, b1 = D.n * a.parca // a.n, D.n * (a.parca + 1) // a.n
    W = {}
    if not a.yalniz_ozet:
        for ad in (ANA, *LVB):
            y = f"{pgd.KOK}/veri/bag/{a.dizi}/{ad}{a.parca}.bag"
            if os.path.exists(y):
                os.remove(y)
            W[ad] = o.Bag1(y)
    gec, say, t0 = [], dict(kare=0, eski=0, girdi_t=0, girdi_o=0, pg={k: 0 for k in AY}), time.time()
    pay, hata = {k: [] for k in AY}, {k: [] for k in AY}
    for i in range(max(0, b0 - N + 1), b1):
        p4 = np.fromfile(f"{D.kok}/velodyne_points/data/{D.bas + i:010d}.bin", np.float32).reshape(-1, 4)
        p = p4[:, :3].astype(np.float64)
        r = ko.halkalar(p)
        if r is None:
            continue
        m = np.flatnonzero(r % 4 == 0)
        tn = ko.nokta_zamani(p, D.t_bas[i], D.t_son[i])
        rk = ((63 - r[m]) // 4).astype(np.uint16)
        gec.append((i, ko.dunyaya(p[m], tn[m], poz), rk))
        gec[:] = [x for x in gec if x[0] > i - N]
        den = (i % 20 == 10)
        if i < b0 or (a.yalniz_ozet and not den):
            continue
        tr = D.t_kam[i] - 0.0005
        L = [ko.sensore(x[1], poz, tr) for x in reversed(gec)]                       # en yeni önde
        yas = np.concatenate([np.full(len(x[2]), i - x[0]) for x in reversed(gec)])
        n0, X = len(L[0]), np.concatenate(L)
        gor = h.np_(pgm.visible_mask(xp.asarray(X.astype(np.float32)), xp.asarray(L[0].astype(np.float32)), xp.asarray(rk.astype(np.int32)), 0.2, az_bins=2008))
        e = X[n0:][gor[n0:]]
        Y = np.concatenate([L[0], e])
        S = P.stereo(i).astype(np.float64)
        S[S > 80] = np.nan
        G = {"t": mo.Kare(L[0], S, kal), "o": mo.Kare(np.concatenate([L[0], Y[mo.bos_voxel(Y, n0)]]), S, kal)}
        say["girdi_t"] += int(G["t"].olc.sum()); say["girdi_o"] += int(G["o"].olc.sum())
        C = {k: G[g].coz(M[k], YIN, xp, a.ters) for k, (g, _) in AY.items()}
        if den:                                                                       # teşhis: girdilerin payı; gizli halkaların aynı hücredeki uzaklığı
            gz, _, _ = mo.izgara(ko.sensore(ko.dunyaya(p[r % 4 != 0], tn[r % 4 != 0], poz), poz, tr))
            for k, (g, _) in AY.items():
                x, s, _ = C[k]
                pay[k].append(np.stack([w[s] for w in G[g].paylar(M[k], YIN, xp)]))
                f = s & np.isfinite(gz)
                hata[k].append(np.abs(x - gz)[f])
        if a.yalniz_ozet:
            say["kare"] += 1
            continue
        k = np.arange(n0, len(X))[i % 3::3]                                          # eski noktaların üçte biri (birikim.py ile aynı)
        say["eski"] += len(k)
        XX = [p4[m, :3], X[k].astype(np.float32)]
        II = [p4[m, 3], np.full(len(k), -1002.0, np.float32)]
        RR = [rk, (yas[k] << 8 | gor[k]).astype(np.uint16)]
        TT = [tn[m] - D.t_bas[i], np.full(len(k), tr - D.t_bas[i])]
        PGN = {}
        for kay, (_, _, x) in C.items():
            x = PGN[kay] = x[mo.araligi(x)].astype(np.float32)
            sg = np.clip(0.03 + 0.5 * np.linalg.norm(x, axis=1) ** 2 / P.fB, 0.02, 60.0)
            XX.append(x); II.append((-1000.0 - 100.0 * sg).astype(np.float32))
            RR.append((kay << 8 | (np.arange(len(x)) % 3 == 0)).astype(np.uint16)); TT.append(np.full(len(x), tr - D.t_bas[i]))
            say["pg"][kay] += len(x)
        t = int(round((D.t_son[i] + BAZ) * 1e9))
        XX, II, RR, TT = (np.concatenate(z) for z in (XX, II, RR, TT))
        so = np.argsort(TT, kind="stable")
        W[ANA].yaz("/points_raw", o.bulut_msg(D.t_bas[i] + BAZ, "velodyne", XX[so], II[so], RR[so], TT[so], i), t)
        for ad, kay in LVB.items():
            x, s, _ = C[kay]
            hal = np.nonzero(s)[0][mo.araligi(C[kay][2])]
            X1 = np.concatenate([p4[m, :3], PGN[kay]]); I1 = np.concatenate([p4[m, 3], np.full(len(hal), -1000.0, np.float32)])
            R1 = (63 - np.concatenate([r[m], hal])).astype(np.uint16); T1 = np.concatenate([tn[m] - D.t_bas[i], np.full(len(hal), tr - D.t_bas[i])])
            so = np.argsort(T1, kind="stable")
            W[ad].yaz("/points_raw", o.bulut_msg(D.t_bas[i] + BAZ, "velodyne", X1[so], I1[so], R1[so], T1[so], i), t)
        say["kare"] += 1
    for w in W.values():
        w.kapat()
    n = max(say["kare"], 1)
    say.update(eski=say["eski"] // n, girdi_t=say["girdi_t"] // n, girdi_o=say["girdi_o"] // n, pg={k: v // n for k, v in say["pg"].items()}, sure_s=round(time.time() - t0, 1))
    if any(pay.values()):
        say["pay_kamera_olcum_dolgu"] = {k: [round(float(z), 3) for z in np.concatenate(v, 1).mean(1)] for k, v in pay.items()}
        say["gizli_halka_ortanca_m"] = {k: round(float(np.median(np.concatenate(v))), 3) for k, v in hata.items()}
    print(a.dizi, a.parca, json.dumps(say), flush=True)


if __name__ == "__main__":
    main()
