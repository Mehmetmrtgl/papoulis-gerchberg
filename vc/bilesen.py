"""Etiketli bileşen bulutları (container, GPU): gerçek 16 kanal (K3 bag'iyle aynı noktalar, zamanlar) + işaretli sanal noktalar.
  bilesen.py <D> <parça> <parça sayısı> [--poz <tum, IMU çerçevesi>]   -> veri/bag/<D>/s<parça>.bag  (/points_raw)
Sanal nokta: intensity = −1000 − 100·σ(m); ring = kaynak << 8 | bayrak; time = başvuru anı − başlık.
Kaynaklar: 0 gerçek dönüş yönlerinde final PG (eski pg64), 1 aynı yönlerde gerçek uzaklık (üst sınır denetimi)  [tetik anında]
           2 sabit desende final PG, 3 sabit desende fark PG'si, 4 sabit desende halka ara değeri (kamera alanı),
           5 halka ara değeri, kamera alanı dışı (azimutta 1/3)                                       [görüntü anı − 0.5 ms]
Bayraklar: 1 |ara − stereo| < 1 px, 2 < 2 px, 4 iki halkanın uzaklıkları arasında, 8 ≤ 20 m, 16 ≤ 40 m, 32 |kaynak − ara| < 1 px,
           64 |ara − stereo| < 0.5 px.  Sabit desen: 64 kanalın nerede dönüş verdiği bilgisi kullanılmaz."""
import argparse
import json
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import pgd  # noqa: E402
from pgd import ko, np  # noqa: E402
sys.path.insert(0, f"{pgd.KOK}/lvio/onhesap")
import ortak as o  # noqa: E402

KL = np.array([k for k in range(64) if k % 4 and k < 60])          # iki gerçek halka arasında kalan gizli halkalar
NAZ = 2008


def isinlar():
    rr = np.repeat(KL, NAZ)
    kol = np.tile(np.arange(NAZ), len(KL))
    az = (kol + 0.5) * 360.0 / NAZ - 180.0
    th, ar = np.radians(ko.KACIK_THETA[rr]), np.radians(az)
    d = np.stack([np.cos(th) * np.cos(ar), np.cos(th) * np.sin(ar), np.sin(th)], 1)
    return rr, kol, az, d, np.radians(ko.KACIK_C[rr])


def isin_kaynak(P, Z, d, oz, t0, dongu=4):
    """Kameradan bakan derinlik görüntüsünde ışının (köken (0,0,oz)) uzaklığı; piksel yinelemeyle."""
    t = np.where(np.isfinite(t0), t0, 20.0)
    say = np.einsum("ni,i->n", d, P.Rc[2])
    ofs = oz * P.Rc[2, 2] + P.tc[2]
    for _ in range(dongu):
        X = d * t[:, None]
        X[:, 2] += oz
        u, v, ic = P.piksel(X)
        z = np.where(ic, Z[v, u], np.nan).astype(np.float64)
        with np.errstate(divide="ignore", invalid="ignore"):
            tt = (z - ofs) / say
        ok = ic & np.isfinite(tt) & (tt > 0)
        t = np.where(ok, tt, t)
    return np.where(ok, t, np.nan)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("dizi"); ap.add_argument("parca", type=int); ap.add_argument("n", type=int)
    ap.add_argument("--poz", default=""); ap.add_argument("--ek", default="s")
    ap.add_argument("--pg_tarama", type=int, default=1, help="PG'nin LiDAR girdisi: son N taramanın 16 kanalı (--poz ile biriktirilir, görünürlük denetimli); çıktı yalnız kaynak 0")
    ap.add_argument("--lvisam", action="store_true", help="LVI-SAM biçimi (eski pg64 + işaret): yalnız kaynak 0; halka 63 - r (gizli halkanın kendisi), intensity -1000")
    ap.add_argument("--ham_stereo", action="store_true", help="--lvisam ile: uzaklık PG yerine ham stereodan (aynı yönler)")
    ap.add_argument("--kontrol", action="store_true", help="eski pg64 noktalarının aynısı, üç uzaklık kaynağı: 0 final PG, 1 ham stereo (SGBM), 2 LiDAR'sız PG (aynı süzgeç, yalnız stereo)")
    ap.add_argument("--pg_ayar", default="", help="'a:n' listesi (virgülle): kameranın yineleme başına ağırlığı a, yineleme sayısı n. a = 0: kamera yalnız başlangıçta. "
                    "Çıktıda j. ayar için kaynak 2j (gerçek dönüş yönleri) ve 2j + 1 (sabit desen); --lvisam ile yalnız ilk ayar, gerçek dönüş yönleri")
    a = ap.parse_args()
    AY = [dict(zed_agirlik=float(x.split(":")[0]), iterasyon=int(x.split(":")[1])) for x in a.pg_ayar.split(",") if x]
    D = ko.Dizi(a.dizi)
    BAZ = 1317340800.0 if D.surus.startswith("2011_09_30") else 1317600000.0          # 2011-09-30 / 2011-10-03 00:00 UTC
    poz = None
    if a.poz:
        q = np.loadtxt(a.poz).reshape(-1, 8)
        poz = ko.PozTablosu(q[:, 0] - BAZ, q[:, 1:4], q[:, 4:8], T_ek=np.linalg.inv(D.kal["T_velo_imu"]))
    P = pgd.PG(D, poz)
    b0, b1 = D.n * a.parca // a.n, D.n * (a.parca + 1) // a.n
    yol = f"{pgd.KOK}/veri/bag/{a.dizi}/{a.ek}{a.parca}.bag"
    if os.path.exists(yol):
        os.remove(yol)
    w = o.Bag1(yol)
    rr, kol, az, d, oz = isinlar()
    fB = P.fB
    ist = dict(kare=0, atlanan=[], n={k: 0 for k in range(max(6, 2 * len(AY)))}, dogrulanan1=0, stereo=0)
    t0 = time.time()
    gec = []                                                                          # --pg_tarama: önceki taramaların 16 kanalı, dünyada
    for i in range(max(0, b0 - a.pg_tarama + 1), b1):
        p4 = np.fromfile(f"{D.kok}/velodyne_points/data/{D.bas + i:010d}.bin", np.float32).reshape(-1, 4)
        p = p4[:, :3].astype(np.float64)
        r = ko.halkalar(p)
        if a.pg_tarama > 1 and r is not None:
            m = r % 4 == 0
            gec.append((i, ko.dunyaya(p[m], ko.nokta_zamani(p, D.t_bas[i], D.t_son[i])[m], P.poz)))
            gec[:] = [x for x in gec if x[0] > i - a.pg_tarama]
        if i < b0:
            continue
        if r is None:
            ist["atlanan"].append(i)
            r = np.full(len(p), -1)
            continue
        tn = ko.nokta_zamani(p, D.t_bas[i], D.t_son[i])
        tk, tr = D.t_tetik[i], D.t_kam[i] - 0.0005
        dw = ko.dunyaya(p, tn, P.poz)
        m = r % 4 == 0
        S = P.stereo(i)
        X_, I_, R_, T_ = [p4[m, :3]], [p4[m, 3]], [((63 - r[m]) // 4).astype(np.uint16)], [tn[m] - D.t_bas[i]]

        def ekle(kay, X, s, ara, st, gu, gl, t, sig=None):
            """X: sanal noktalar; s: ışın uzaklığı; ara / st: aynı ışında ara değer / stereo."""
            with np.errstate(divide="ignore", invalid="ignore"):
                f1 = np.abs(1 / ara - 1 / st) * fB
                f2 = np.abs(1 / ara - 1 / s) * fB
                by = ((f1 < 1) * 1 + (f1 < 2) * 2 + ((s >= np.minimum(gu, gl)) & (s <= np.maximum(gu, gl))) * 4 + (s <= 20) * 8 + (s <= 40) * 16
                      + (f2 < 1) * 32 + (f1 < 0.5) * 64)
            sg = np.clip(0.03 + 0.5 * s ** 2 / fB if sig is None else sig, 0.02, 60.0)
            X_.append(X.astype(np.float32)); I_.append((-1000.0 - 100.0 * sg).astype(np.float32))
            R_.append((kay << 8 | by.astype(np.int64)).astype(np.uint16)); T_.append(np.full(len(X), t - D.t_bas[i]))
            ist["n"][kay] += len(X)

        # --- 0, 1: gerçek dönüş yönleri, tetik anı (eski pg64 ile aynı tanım)
        L = ko.sensore(dw, P.poz, tk)
        if a.pg_tarama > 1:                                                           # k_derinlik.py pg_16_10 ile aynı: görünürlük (tau 0.2), en yakın kazanır
            Lb = np.concatenate([ko.sensore(x[1], P.poz, tk) for x in gec])
            gor = pgd.h.np_(pgd.pgm.visible_mask(pgd.xp.asarray(Lb.astype(np.float32)), pgd.xp.asarray(L[m].astype(np.float32)),
                                                 pgd.xp.asarray(r[m].astype(np.int32)), 0.2, az_bins=2008))
            V = P.lidar(Lb[gor])
        else:
            V = P.lidar(L[m])
        Zp = P.pg(S, V, **(AY[0] if AY else {}))
        hid = np.flatnonzero(~m)
        u, v, ic = P.piksel(L[hid])
        hid, u, v = hid[ic], u[ic], v[ic]
        g = np.linalg.norm(L[hid], axis=1)
        dh = L[hid] / g[:, None]
        iz = pgd.halka_iz(L[m], r[m])
        G16 = np.linalg.norm(L[m], axis=1)
        ta, ok, iu, il = pgd.ara_deger(L[m], iz, dh, np.zeros(len(dh)), r[hid], ko.azimut(L[hid]))
        gu, gl = np.where(iu >= 0, G16[np.maximum(iu, 0)], np.nan), np.where(il >= 0, G16[np.maximum(il, 0)], np.nan)
        s, st = P.menzil(Zp, u, v, dh), P.menzil(S, u, v, dh)
        k = np.isfinite(s)
        if a.lvisam:
            if a.ham_stereo:
                k &= np.isfinite(st)
                s = st
            X = np.concatenate([p4[m, :3], (dh[k] * s[k, None]).astype(np.float32)])
            I = np.concatenate([p4[m, 3], np.full(k.sum(), -1000.0, np.float32)])
            R = (63 - np.concatenate([r[m], r[hid][k]])).astype(np.uint16)
            T = np.concatenate([tn[m], np.full(k.sum(), tk)]) - D.t_bas[i]
            so = np.argsort(T, kind="stable")
            w.yaz("/points_raw", o.bulut_msg(D.t_bas[i] + BAZ, "velodyne", X[so], I[so], R[so], T[so], i), int(round((D.t_son[i] + BAZ) * 1e9)))
            ist["kare"] += 1; ist["n"][0] += int(k.sum())
            continue
        if a.kontrol:
            sz = P.menzil(P.suz(S, V), u, v, dh)
            k = np.isfinite(s) & np.isfinite(st) & np.isfinite(sz)                    # üç kaynakta da geçerli: aynı noktalar
            for kay, q_ in ((0, s), (1, st), (2, sz)):
                ekle(kay, dh[k] * q_[k, None], q_[k], ta[k], st[k], gu[k], gl[k], tk)
            X, I, R, T = (np.concatenate(z) for z in (X_, I_, R_, T_))
            so = np.argsort(T, kind="stable")
            w.yaz("/points_raw", o.bulut_msg(D.t_bas[i] + BAZ, "velodyne", X[so], I[so], R[so], T[so], i), int(round((D.t_son[i] + BAZ) * 1e9)))
            ist["kare"] += 1
            continue
        if AY:                                                                        # --pg_ayar: yalnız istenen PG ayarları, iki yön kümesinde
            for j, ay in enumerate(AY):
                s = P.menzil(P.pg(S, V, **ay), u, v, dh)
                k = np.isfinite(s)
                ekle(2 * j, dh[k] * s[k, None], s[k], ta[k], st[k], gu[k], gl[k], tk)
            L = ko.sensore(dw[m], P.poz, tr)
            V = P.lidar(L)
            iz = pgd.halka_iz(L, r[m])
            G16 = np.linalg.norm(L, axis=1)
            ta, ok, iu, il = pgd.ara_deger(L, iz, d, oz, rr, az)
            gu, gl = np.where(iu >= 0, G16[np.maximum(iu, 0)], np.nan), np.where(il >= 0, G16[np.maximum(il, 0)], np.nan)
            q = np.flatnonzero(np.abs(az) < 60)
            st = np.full(len(d), np.nan)
            st[q] = isin_kaynak(P, S, d[q], oz[q], ta[q])
            for j, ay in enumerate(AY):
                s = isin_kaynak(P, P.pg(S, V, **ay), d[q], oz[q], ta[q])
                k = np.isfinite(s)
                X = d[q][k] * s[k, None]
                X[:, 2] += oz[q][k]
                ekle(2 * j + 1, X, s[k], ta[q][k], st[q][k], gu[q][k], gl[q][k], tr)
            X, I, R, T = (np.concatenate(z) for z in (X_, I_, R_, T_))
            so = np.argsort(T, kind="stable")
            w.yaz("/points_raw", o.bulut_msg(D.t_bas[i] + BAZ, "velodyne", X[so], I[so], R[so], T[so], i), int(round((D.t_son[i] + BAZ) * 1e9)))
            ist["kare"] += 1
            continue
        ekle(0, dh[k] * s[k, None], s[k], ta[k], st[k], gu[k], gl[k], tk)
        if a.pg_tarama > 1:
            ist["pg_lidar_piksel"] = ist.get("pg_lidar_piksel", 0) + int(np.isfinite(pgd.h.np_(V)).sum())
            X, I, R, T = (np.concatenate(z) for z in (X_, I_, R_, T_))
            so = np.argsort(T, kind="stable")
            w.yaz("/points_raw", o.bulut_msg(D.t_bas[i] + BAZ, "velodyne", X[so], I[so], R[so], T[so], i), int(round((D.t_son[i] + BAZ) * 1e9)))
            ist["kare"] += 1
            continue
        ekle(1, L[hid][k], g[k], ta[k], st[k], gu[k], gl[k], tk, np.full(k.sum(), 0.02))
        # --- 2–5: sabit desen, görüntü anı
        L = ko.sensore(dw[m], P.poz, tr)
        V = P.lidar(L)
        Zp, Zf = P.pg(S, V), P.pgf(S, V, 9.0, 5.0, 0, stereo_suz=1.5)
        iz = pgd.halka_iz(L, r[m])
        G16 = np.linalg.norm(L, axis=1)
        ta, ok, iu, il = pgd.ara_deger(L, iz, d, oz, rr, az)
        gu, gl = np.where(iu >= 0, G16[np.maximum(iu, 0)], np.nan), np.where(il >= 0, G16[np.maximum(il, 0)], np.nan)
        on = np.abs(az) < 60
        q = np.flatnonzero(on)
        st = np.full(len(d), np.nan)
        st[q] = isin_kaynak(P, S, d[q], oz[q], ta[q])
        for kay, Z in ((2, Zp), (3, Zf)):
            s = isin_kaynak(P, Z, d[q], oz[q], ta[q])
            k = np.isfinite(s)
            X = d[q][k] * s[k, None]
            X[:, 2] += oz[q][k]
            ekle(kay, X, s[k], ta[q][k], st[q][k], gu[q][k], gl[q][k], tr)
        X = d * np.where(ok, ta, 1.0)[:, None]
        X[:, 2] += oz
        _, _, ic = P.piksel(X)
        k = np.flatnonzero(ok & ic)
        ekle(4, X[k], ta[k], ta[k], st[k], gu[k], gl[k], tr)
        k1 = np.isfinite(st[k])
        ist["stereo"] += int(k1.sum())
        ist["dogrulanan1"] += int((np.abs(1 / ta[k][k1] - 1 / st[k][k1]) * fB < 1).sum())
        k = np.flatnonzero(ok & ~ic & (kol % 3 == rr % 3))
        ekle(5, X[k], ta[k], ta[k], st[k], gu[k], gl[k], tr, 0.03 + 0.05 * np.abs(gu[k] - gl[k]))
        X, I, R, T = (np.concatenate(z) for z in (X_, I_, R_, T_))
        so = np.argsort(T, kind="stable")
        w.yaz("/points_raw", o.bulut_msg(D.t_bas[i] + BAZ, "velodyne", X[so], I[so], R[so], T[so], i), int(round((D.t_son[i] + BAZ) * 1e9)))
        ist["kare"] += 1
    w.kapat()
    n = max(ist["kare"], 1)
    ist["n"] = {k: round(v / n) for k, v in ist["n"].items()}
    ist["sure_s"] = round(time.time() - t0, 1)
    print(a.dizi, a.parca, json.dumps(ist), flush=True)


if __name__ == "__main__":
    main()
