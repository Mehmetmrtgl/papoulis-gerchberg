#!/usr/bin/env python3
"""h1_mekanizma.py kaydının özeti (H1 mekanizması). Derinlik GT'si yok: burada yalnız iki başlangıcın (lidar / tez) ve ZED'in
birbirinden FARKI ölçülür; hangisinin doğru olduğu değil. Yol oranları bisection koşularından (GPS-RTK'ya göre).
B = varsayılan bağlam (1, 2, 4–8 açık), A = tez bağlamı (hepsi kapalı); ikisinde de yalnız PG_HOLE_FILL değişir.
dL / dT: pg kolunun yayınladığı derinlik, PG_HOLE_FILL=lidar / inpaint (tez); dZ: ZED'in o pikseldeki derinliği
(piksel ZED-geçersizse en yakın geçerli ZED pikselininki). Noktalar: lidar başlangıcının maskesiyle çıkan ORB noktaları
(varsayılan pg kolunun noktaları); dT aynı piksellerde okunur.
Kullanım: ozet.py [kayit.npz]
"""
import os
import sys

import numpy as np

d = np.load(sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))), "results", "mekanizma", "kayit.npz"))
YOL = {"B": dict(zed=1.0127, L=1.0373, T=0.9757, kaynak="zed: bisection koşuları; L: imu_govde_1/2; T: bis_d1245678"),
       "A": dict(zed=1.0122, L=1.0244, T=1.0064, kaynak="zed ve T: bis_A; L: bis_d3")}


def q(a):
    a = np.asarray(a, float)
    a = a[np.isfinite(a)]
    if a.size == 0:
        return "   yok"
    p25, p50, p75 = np.percentile(a, [25, 50, 75])
    return f"{p50:+7.3f} [{p25:+.3f}, {p75:+.3f}]"


def qy(a):
    a = np.asarray(a, float)
    a = a[np.isfinite(a)]
    if a.size == 0:
        return "   yok"
    p25, p50, p75 = np.percentile(a, [25, 50, 75])
    return f"{100 * p50:+6.1f}% [{100 * p25:+.1f}, {100 * p75:+.1f}]"


def pay(m, n=None):
    m = np.asarray(m)
    return f"%{100 * m.sum() / (m.size if n is None else n):.1f}"


nk = len(d["f_damga"])
print(f"{nk} kare; LU–ZED damga farkı medyan {np.median(np.abs(d['f_lu_dt'])) * 1000:.0f} ms; LU bulutu medyan "
      f"{np.median(d['f_lu_nokta']):.0f} nokta")
print(f"zed kolu (ZED maskesi): kare başına {np.mean(d['f_zed_kp']):.0f} nokta; ZED boşluğuna <= 2 px olan "
      f"%{100 * d['f_zed_kp_2px'].sum() / d['f_zed_kp'].sum():.1f}")

for ad in ("B", "A"):
    k = {a[len(f'kp_{ad}_'):]: d[a] for a in d.files if a.startswith(f"kp_{ad}_")}
    bant = d[f"f_{ad}_bant"]
    print(f"\n==================== {ad} bağlamı ({'varsayılan' if ad == 'B' else 'tez'}) ====================")
    print(f"bant: piksel medyan {np.median(d[f'f_{ad}_bant_piksel']):.0f} / 921600; bandın ZED-geçersiz payı medyan "
          f"%{100 * np.median(d[f'f_{ad}_bant_bosluk'] / d[f'f_{ad}_bant_piksel']):.1f}; üst kırpma medyan "
          f"{np.median(bant[:, 0]):.0f} px, alt {np.median(bant[:, 1]):.0f} px")
    print(f"iki başlangıçta derinlik maskesi aynı olan kare: {int(d[f'f_{ad}_maske_ayni'].sum())}/{nk}")
    yay, zy = d[f"f_{ad}_yayin"].sum(), d[f"f_{ad}_yayin_zedyok"].sum()
    print(f"yayın: ZED-geçersiz yayın pikselleri yayının %{100 * zy / yay:.2f}'i; bunların LiDAR pikseli olan payı "
          f"%{100 * d[f'f_{ad}_yayin_zedyok_lidar'].sum() / max(zy, 1):.1f}; LiDAR'ı 3 px içinde olmayan "
          f"(istenen seçeneğin r=3 ile sileceği) {int(d[f'f_{ad}_yayin_zedyok_lidar3disi'].sum())} piksel "
          f"(yayının %{100 * d[f'f_{ad}_yayin_zedyok_lidar3disi'].sum() / yay:.3f}'i)")
    print(f"halka (ZED-geçerli, boşluğa <= 3 px, LiDAR'ı 3 px içinde yok): yayının %{100 * d[f'f_{ad}_halka3'].sum() / yay:.1f}'i")

    sec = k["bantta"] if ad == "A" else np.ones(len(k["x"]), bool)
    n = sec.sum()
    zg, db, dl = k["zed_gecerli"][sec], k["d_bos"][sec], k["d_lid"][sec]
    dL, dT, dZ = k["dL"][sec].astype(float), k["dT"][sec].astype(float), k["dZ"][sec].astype(float)
    print(f"\n-- 1a. ORB noktaları ({'bant içi, ' if ad == 'A' else ''}lidar başlangıcının maskesi): {n} nokta, kare başına {n / nk:.0f}")
    print(f"ZED-geçersiz pikselde: {pay(~zg)} (bunların LiDAR pikseli olan payı {pay(k['lidar'][sec][~zg])}); "
          f"boşluğa <= 1 px: {pay(db <= 1)}; <= 2 px: {pay(db <= 2)}; <= 3 px: {pay(db <= 3)}")
    mp = d[f"f_{ad}_maske_2px"].sum() / d[f"f_{ad}_yayin"].sum()
    print(f"karşılaştırma: maskedeki piksellerin boşluğa <= 2 px olan payı %{100 * mp:.1f} -> noktalar bu bölgede "
          f"{(db <= 2).mean() / mp:.2f} kat yoğun" + (" (A: maske bütün görüntü, noktalar bant içi)" if ad == "A" else ""))
    gec = dL > 0
    print(f"derinliği geçerli nokta (lidar): {pay(gec)}; tez başlangıcıyla aynı pikselde derinlik yok (dT <= 0): "
          f"{pay(gec & ~(dT > 0), gec.sum())}")

    print("\n-- 1b. noktalardaki derinlik (m): medyan [çeyrekler arası]; fark ve oran (dL/dT − 1 vb.)")
    gruplar = [("ZED-geçersiz piksel (LiDAR)", ~zg), ("ZED-geçerli, boşluğa <= 2 px", zg & (db <= 2)),
               ("ZED-geçerli, boşluğa 2–5 px", zg & (db > 2) & (db <= 5)), ("ZED-geçerli, boşluğa > 5 px", zg & (db > 5)),
               ("hepsi", np.ones_like(zg))]
    for ga, gm in gruplar:
        m = gm & gec & (dT > 0)
        print(f"{ga:30s} n={m.sum():6d} ({pay(m, gec.sum())}) | dL {q(dL[m])} | dT {q(dT[m])} | dZ {q(dZ[m])}")
        print(f"{'':30s} dL−dT {q(dL[m] - dT[m])} | dL−dZ {q(dL[m] - dZ[m])} | dT−dZ {q(dT[m] - dZ[m])}")
        print(f"{'':30s} dL/dT−1 {qy(dL[m] / dT[m] - 1)} | dL/dZ−1 {qy(dL[m] / dZ[m] - 1)} | dT/dZ−1 {qy(dT[m] / dZ[m] - 1)}"
              f" | |dL/dT−1|>%1: {pay(np.abs(dL[m] / dT[m] - 1) > 0.01)}, >%5: {pay(np.abs(dL[m] / dT[m] - 1) > 0.05)}")
    m = gec & (dT > 0)
    kare = k["kare"][sec][m]
    r = dL[m] / dT[m] - 1
    km = np.array([np.median(r[kare == i]) for i in np.unique(kare)])
    print(f"kare başına medyan dL/dT−1 > 0 olan kare: %{100 * (km > 0).mean():.0f} ({len(km)} kare); kare medyanlarının "
          f"medyanı {100 * np.median(km):+.1f}%; ortalama dL/dT−1 (bütün noktalar) {100 * np.mean(r):+.1f}%")

    print("\n-- 1c. başlangıç PG'den sonra ne kadar kalıyor")
    p = {a[len(f'px_{ad}_bos_'):]: d[a].astype(float) for a in d.files if a.startswith(f"px_{ad}_bos_")}
    di, dc = p["ilkL"] - p["ilkT"], p["icL"] - p["icT"]
    lp = p["lidar"] > 0
    print(f"boşluk pikselleri (bant içi örnek, n={len(di)}): başlangıç farkı (L−T) {q(di)}; PG'den sonra iç fark {q(dc)}")
    for ga, gm in [("LiDAR pikseli", lp), ("LiDAR'a <= 3 px", ~lp & (p["d_lid"] <= 3)), ("LiDAR'a > 3 px", p["d_lid"] > 3)]:
        mm = gm & (np.abs(di) > 0.5)
        print(f"  {ga:18s} n={gm.sum():7d} | kalan pay (iç fark / başlangıç farkı, |başl.|>0.5 m) {q(dc[mm] / di[mm])} | "
              f"iç fark {q(dc[gm])} m")
    for lo, hi in [(0, 2), (2, 5), (5, 10), (10, 20), (20, 1e9)]:
        mm = (p["d_gec"] > lo) & (p["d_gec"] <= hi) & ~lp & (np.abs(di) > 0.5)
        if mm.sum():
            print(f"  en yakın ZED-geçerliye {lo:>2}–{hi if hi < 1e8 else '∞'} px, LiDAR'sız: n={mm.sum():7d} kalan pay {q(dc[mm] / di[mm])}")
    g = {a[len(f'px_{ad}_gec_'):]: d[a].astype(float) for a in d.files if a.startswith(f"px_{ad}_gec_")}
    print(f"ZED-geçerli yayın pikselleri (bant içi örnek, n={len(g['pL'])}): yayındaki fark pL−pT, boşluğa uzaklığa göre:")
    for lo, hi in [(0, 1), (1, 2), (2, 3), (3, 5), (5, 10), (10, 20), (20, 1e9)]:
        mm = (g["d_bos"] > lo) & (g["d_bos"] <= hi) & (g["pT"] > 0)
        if mm.sum():
            print(f"  {lo:>2}–{hi if hi < 1e8 else '∞':>2} px: n={mm.sum():7d} ({pay(mm, len(mm))}) | pL−pT {q(g['pL'][mm] - g['pT'][mm])} m | "
                  f"pL/pT−1 {qy(g['pL'][mm] / g['pT'][mm] - 1)} | pL/ZED−1 {qy(g['pL'][mm] / g['zed'][mm] - 1)} | pT/ZED−1 {qy(g['pT'][mm] / g['zed'][mm] - 1)}")

    print("\n-- 1d. noktanın en yakın boşluğundaki başlangıç, noktanın ZED derinliğine göre (ZED-geçerli, boşluğa <= 2 px)")
    m = zg & (db <= 2) & np.isfinite(k["h_ilkL"][sec]) & (dZ > 0)
    hL, hT = k["h_ilkL"][sec][m].astype(float), k["h_ilkT"][sec][m].astype(float)
    print(f"n={m.sum()} | lidar başlangıcı / dZ − 1 {qy(hL / dZ[m] - 1)}; > 1.1 dZ (daha uzak): {pay(hL > 1.1 * dZ[m])}, "
          f"< 0.9 dZ (daha yakın): {pay(hL < 0.9 * dZ[m])}")
    print(f"{'':6s} tez başlangıcı / dZ − 1 {qy(hT / dZ[m] - 1)}; < 0.5 dZ: {pay(hT < 0.5 * dZ[m])}")
    hcL, hcT = k["h_icL"][sec][m].astype(float), k["h_icT"][sec][m].astype(float)
    print(f"{'':6s} o boşlukta PG'den sonra: lidar {qy(hcL / dZ[m] - 1)} | tez {qy(hcT / dZ[m] - 1)} (dZ'ye göre)")

    y = YOL[ad]
    print(f"\n-- 1e. yön: bisection yol oranları ({y['kaynak']}): zed {y['zed']:.4f}, pg(lidar) {y['L']:.4f}, pg(tez) {y['T']:.4f}")
    m = gec & (dT > 0) & (dZ > 0)
    print(f"bütün geçerli noktalarda medyan: dL/dZ−1 {qy(dL[m] / dZ[m] - 1)}; dT/dZ−1 {qy(dT[m] / dZ[m] - 1)}; "
          f"dL/dT−1 {qy(dL[m] / dT[m] - 1)}")
