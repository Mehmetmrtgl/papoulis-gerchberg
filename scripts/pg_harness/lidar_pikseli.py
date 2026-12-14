#!/usr/bin/env python3
"""Girdi LiDAR piksellerinde (PG'nin yeniden koyduğu pikseller) ZED ile LiDAR'ın farkı ve yayınlanan PG'nin LiDAR'a eşitliği.

faz1.py'nin kare döngüsünü kullanır (faz1.kare_isle yerine buradaki işlev çağrılır; faz1.py değişmez). Halka saklanmaz:
her girdinin gerçek LiDAR görüntüsü (LU = 1 / 10, canlı / sınırsız). Her LiDAR pikseli için kaydedilir: LiDAR değeri, ham ZED,
her değişkenin yayınladığı PG değeri.
Kullanım (container, pg_harness içinde): lidar_pikseli.py <çıktı.npz> --varyant M_a25_i5,V0 --girdi H1s,H10 [--bas --son --adim]
Özet: lidar_pikseli.py --ozet '<glob>'"""
import glob
import sys

import numpy as np

if "--ozet" in sys.argv:
    from h8_ozet import bolum_turu

    dos = sorted(f for f in glob.glob(sys.argv[sys.argv.index("--ozet") + 1]) if not f.endswith("_kare.npz"))
    d = {}
    for i, f in enumerate(dos):
        z = np.load(f)
        for k in z.files:
            if k != "girdi_adlari":
                d.setdefault(k, []).append(z[k] + (100000 * i if k == "kare" else 0))
    d = {k: np.concatenate(v) for k, v in d.items()}
    adlar = [str(x) for x in np.load(dos[0])["girdi_adlari"]] if "girdi_adlari" in np.load(dos[0]).files else None
    tur = bolum_turu(d["t"])
    yari = 643.45
    pgler = [k for k in d if k.startswith("pg_")]
    for gk in np.unique(d["girdi"]):
        for etiket, m0 in (("hepsi", np.ones(len(d["t"]), bool)), ("düz", tur == "duz"), ("dönüş", tur == "donus"),
                           ("ilk yarı", d["t"] < yari), ("ikinci yarı", d["t"] >= yari)):
            m = m0 & (d["girdi"] == gk)
            L, Z = d["lidar"][m], d["zed"][m]
            zg = np.isfinite(Z) & (Z > 0)
            rl = np.abs(Z[zg] - L[zg]) / L[zg]
            rz = np.abs(Z[zg] - L[zg]) / Z[zg]
            sat = (f"{adlar[gk] if adlar else gk:4s} {etiket:12s} kare {len(np.unique(d['kare'][m])):4d} | LiDAR pikseli "
                   f"{m.sum() / max(len(np.unique(d['kare'][m])), 1):6.0f}/kare, ZED-geçerli %{100 * zg.mean():.1f} | "
                   f"|ZED − LiDAR|/LiDAR medyan %{100 * np.median(rl):.2f} (p90 %{100 * np.percentile(rl, 90):.1f}), "
                   f"/ZED medyan %{100 * np.median(rz):.2f}; işaretli (ZED − LiDAR)/LiDAR medyan "
                   f"%{100 * np.median((Z[zg] - L[zg]) / L[zg]):+.2f}")
            for k in pgler:
                P = d[k][m]
                es = P == L
                # eşit olmayanların kaçında |ZED − LiDAR| > PG_DIFF_MAX (50 m): tezin tutarlılık eşiği LiDAR noktasını atar
                esik = np.abs(Z[~es] - L[~es]) > 50.0
                sat += (f" | {k[3:]}: PG = LiDAR %{100 * es.mean():.3f}, en büyük |PG − LiDAR| {np.nanmax(np.abs(P - L)):.1f} m; "
                        f"eşit olmayanların %{100 * esik.mean():.1f}'inde |ZED − LiDAR| > 50 m")
            print(sat)
    sys.exit(0)

import faz1  # noqa: E402  (faz1, pg_harness'ı yükler)

h, xp = faz1.h, faz1.xp
GIRDILER = None


def kare_isle(no, s, zed_raw, g, tarama, lu_c, lu_s, odom_c, odom_s, girdiler, varyantlar, F):
    global GIRDILER
    GIRDILER = girdiler
    zed_raw_x = xp.asarray(zed_raw)
    zed_pre = faz1.pgm.zed_preproc(zed_raw_x, h.ZED_MAX)
    gri_x = xp.asarray(g, dtype=xp.float32) / 255.0
    kayit = []
    for gk, gi in enumerate(girdiler):
        H, lu_ad = faz1.GIRDI_TANIM[gi]
        pts, _, _ = (lu_c if lu_ad == "canli" else lu_s).bulut(H)
        vB = h.lidar_goruntu(pts, faz1.CI, faz1.HW, "B")
        vBn = h.np_(vB)
        v, u = np.nonzero(np.isfinite(vBn))
        r = dict(kare=np.full(v.size, no, np.int32), t=np.full(v.size, s, np.float64), girdi=np.full(v.size, gk, np.int8),
                 lidar=vBn[v, u].astype(np.float32), zed=zed_raw[v, u].astype(np.float32))
        for va, kw in varyantlar.items():
            yay, _, _, _ = faz1.pg_kos(zed_raw_x, zed_pre, vB, gri_x, kw)
            r[f"pg_{va}"] = h.np_(yay)[v, u].astype(np.float32)
        kayit.append(r)
    F.append(dict(kare=no, t=s))
    return kayit


faz1.kare_isle = kare_isle
faz1.main()
cikti = sys.argv[1]
z = dict(np.load(cikti))
z["girdi_adlari"] = np.array(GIRDILER or [])
np.savez_compressed(cikti, **z)
