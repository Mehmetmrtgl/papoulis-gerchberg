#!/usr/bin/env python3
"""16 kanal + 10 tarama + PG'nin (son sürüm: 64 x 2008 uzaklık görüntüsü, 5 yineleme, düşey σ 1,00) gerçek 64 kanala karşı ölçümü ve adil odometri girdileri.
  hoca_girdi.py <dizi> <parça> <parça sayısı> [--faz 0,1,2] [--adim 1] [--yalniz_olc] [--oz]   (ana makine, micromamba adaptive; girdiler salt okunur)
Girdi, Codex'in kayıtları: 16 kanallı tarama, 10 taramalık birikim (EKF pozu, tetik anı), stereo. Faz 0'da üretilen bulut onun temel.bag'iyle bire bir karşılaştırılır.
Ölçüm (veri/hoca/olcum_<dizi>_<parça>.npz): aynı açısal hücrede gizli 48 halkanın gerçek uzaklığı ile PG, kamera başlangıcı, yalnız LiDAR ara değeri ve öteki σ'lar.
Bulutlar (veri/bag/<dizi>/h<kol><faz><parça>.bag), hepsinde aynı 16 + 10 tarama ve aynı kullanım:
  t  PG yok   p  PG (son sürüm)   i  aynı hücrelerde yalnız LiDAR ara değeri   e  PG, yalnız gerçek 64 kanalın da dönüş verdiği hücrelerde
  g  e'nin hücrelerinde tahmin yerine gerçek ölçüm   k  gerçek 64 kanal + aynı eski taramalar
--kol mnr (ölçüm yapmadan yalnız bu bulutlar): gerçek ölçüm nereye ve nasıl girerse ne olur; hepsi 16 + 10 tarama üstüne, tetik anına taşınmış gizli 48 halka
  m  g'nin noktaları, işaretsiz (haritaya da yazılır)   n  bütün çevre, işaretli (yalnız güncelleme)   r  bütün çevre, işaretsiz (harita + güncelleme)
--kol c: p'nin noktaları, uzaklık yalnız kameradan (stereo başlangıç değeri, PG yok)
--oz: birikim EKF yerine düz 16 kanallı FAST-LIVO2 koşusunun kendi pozuyla (GPS hiç girmez): o PG yok, q PG. Birikim kodu önce EKF ile Codex'in kaydına karşı denenir (--oz_dene).
--duzelt --kol ...: aynı kollar, LiDAR'ın yatay açı hatası düzeltilmiş ham taramalarla; çıktı d<kol><faz><parça>.bag."""
import argparse
import json
import os
import sys
import time

os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
import cv2  # noqa: E402
import numpy as np  # noqa: E402
from collections import deque  # noqa: E402
from scipy.spatial import cKDTree  # noqa: E402

V = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); sys.path[:0] = [f"{V}/vc", f"{V}/lvio/onhesap"]
import menzil_ortak as mo  # noqa: E402
import ortak as o  # noqa: E402
from rosbags.rosbag1 import Reader  # noqa: E402

ko = mo.ko; cv2.setNumThreads(1)
CX = "/home/mehmet/papoulis-gerchberg-lvio/results"; SG, LV = f"{CX}/pg_sigma07", f"{CX}/lvio"
YOL = {"05": (f"{SG}/d05-s100/results/birikim.bag", f"{SG}/d05-s100/results/sayim.npz", f"{SG}/d05-s100/results/temel.bag"),
       "07": (f"{LV}/kitti_zengin/bag/07/z16x10.bag", f"{LV}/kitti_zengin/bag/07/dogrulama.npz", f"{SG}/s100/results/temel.bag"),
       "09": (f"{SG}/devam/results/birikim.bag", f"{SG}/devam/results/sayim.npz", f"{SG}/d09-s100/results/temel.bag")}
NOKTA = np.dtype([("xyz", "<f4", 3), ("intensity", "<f4"), ("ring", "<u2"), ("time", "<f4")])
SIGMA, YIN = 1.0, 5


def akis(yol, b0, b1):
    """Kayıttaki [b0, b1) kareleri: (mesaj, zaman, noktalar)."""
    with Reader(yol) as r:
        z = sorted(x.time for v in r.indexes.values() for x in v)
        for i, (c, t, ham) in enumerate(r.messages(start=z[b0], stop=z[b1 - 1] + 1), b0):
            m = o.TS.deserialize_ros1(ham, c.msgtype); assert m.header.seq == i and m.point_step == NOKTA.itemsize, (yol, i, m.header.seq)
            yield m, t, np.frombuffer(m.data, NOKTA)


def stereo(D, i):
    k = D.kal; d = cv2.imread(f"{LV}/kitti_arama/sgbm_png/{D.dizi}/{i:06d}.png", cv2.IMREAD_UNCHANGED).astype(np.float64) / 256.0
    S = np.where(d > 0, k["fx"] * k["taban"] / np.maximum(d, 1e-9), np.nan); S[S > 80] = np.nan
    return S


def ara_deger(G):
    """Yalnız LiDAR: aynı sütunda üstteki ve alttaki en yakın ölçüm arasında 1/uzaklık doğrusal ara değeri (düzlemde tam doğru); uçlarda en yakın ölçüm."""
    m, r = np.isfinite(G), np.arange(64)[:, None]
    u = np.maximum.accumulate(np.where(m, r, -1), 0); d = np.minimum.accumulate(np.where(m, r, 99)[::-1], 0)[::-1]
    with np.errstate(divide="ignore", invalid="ignore"):
        T = 1 / G; gu, gd = np.take_along_axis(T, u.clip(0), 0), np.take_along_axis(T, d.clip(0, 63), 0)
        w = np.where(d > u, (r - u) / np.maximum(d - u, 1), 0.0); x = np.where(u < 0, gd, np.where(d > 63, gu, (1 - w) * gu + w * gd)); return np.where((u < 0) & (d > 63), np.nan, 1 / x)


def kamerada(xyz, k):
    c = xyz @ k["T_cam2_velo"][:3, :3].T + k["T_cam2_velo"][:3, 3]; q = c @ k["K"].T
    with np.errstate(divide="ignore", invalid="ignore"): u, v = q[:, 0] / q[:, 2], q[:, 1] / q[:, 2]
    return (c[:, 2] > 0) & (u >= 0) & (u < k["W"]) & (v >= 0) & (v < k["H"])


def tetikte(x, D, ekf, i):
    return ko.sensore(ko.dunyaya(x["xyz"].astype(float), D.t_bas[i] + x["time"].astype(float), ekf), ekf, D.t_tetik[i])


def hazirla(D, oz=False):
    T = np.linalg.inv(D.kal["T_velo_imu"])
    if oz: q = np.loadtxt(f"{V}/sonuc/fl/k16_{D.dizi}_f0/fastlivo2_poz.txt").reshape(-1, 8); P = ko.PozTablosu(q[:, 0] - 86400 * np.floor(q[0, 0] / 86400), q[:, 1:4], q[:, 4:8], T_ek=T)
    else: P = ko.PozTablosu.tum(f"{ko.CIKTI}/ekf/{D.dizi}.tum", T_ek=T)
    return P, {s: mo.maske(s) for s in (SIGMA, 0.16, 0.48)}


def gorunur(x, ref, ring):
    """Codex'in görünürlük denetimi (birikim05.py): eski nokta, şimdiki taramanın komşu iki halkasının gördüğü yüzeyin %20'den fazla arkasındaysa atılır."""
    az = lambda p: ((np.arctan2(p[:, 1], p[:, 0]) + np.pi) * (mo.AZB / (2 * np.pi))).astype(np.int32) % mo.AZB; el = lambda p: np.arctan2(p[:, 2], np.hypot(p[:, 0], p[:, 1]))
    G = np.full((16, mo.AZB), -np.inf, np.float32); np.maximum.at(G, (ring, az(ref)), np.linalg.norm(ref, axis=1)); G = np.maximum(G, np.maximum(np.roll(G, 1, axis=1), np.roll(G, -1, axis=1)))
    say = np.bincount(ring, minlength=16); sira = np.flatnonzero(say); yuk = (np.bincount(ring, weights=el(ref), minlength=16) / np.maximum(say, 1))[sira]; j = np.argsort(yuk)
    k = np.searchsorted(yuk[j], el(x), side="right") - 1; ara = (k >= 0) & (k < len(sira) - 1); k = k.clip(0, len(sira) - 2); a, b = G[sira[j[k]], az(x)], G[sira[j[k + 1]], az(x)]
    return ~(ara & np.isfinite(a) & np.isfinite(b) & (np.linalg.norm(x, axis=1) > 1.2 * np.maximum(a, b)))


def biriktir(D, poz, yol, b0, b1):
    """Codex'in birikimi (birikim05.py) verilen pozla: [b0, b1) kareleri için (şimdiki + son 9 tarama, tetik anı; şimdiki taramadan kalan nokta sayısı)."""
    gec = deque(maxlen=10)
    for i, (_, _, x) in enumerate(akis(yol, max(b0 - 9, 0), b1), max(b0 - 9, 0)):
        gec.appendleft((ko.dunyaya(x["xyz"].astype(float), D.t_bas[i] + x["time"].astype(float), poz), x["ring"].copy()))
        if i < b0: continue
        c = np.zeros(sum(len(r) for _, r in gec), NOKTA); c["xyz"] = ko.sensore(np.concatenate([p for p, _ in gec]), poz, D.t_tetik[i]).astype(np.float32); c["ring"] = np.concatenate([r for _, r in gec]); m = gorunur(c["xyz"], c["xyz"][:len(x)], x["ring"])
        yield c[m], int(m[:len(x)].sum())


def coz(D, ekf, M, i, x64, bir, n):
    """Karenin bütün görüntüleri. Dönen: Kare, PG (uzaklık görüntüsü, hücre maskesi, noktalar), eski noktalar, gerçek 64'ün tetik anındaki noktaları, gizli halka görüntüsü ve nokta dizini."""
    eski = bir[mo.bos_voxel(bir["xyz"], n)].copy(); K = mo.Kare(np.concatenate([bir["xyz"][:n], eski["xyz"]]), stereo(D, i), D.kal); X, s, p = K.coz(M[SIGMA], YIN)
    g = tetikte(x64, D, ekf, i); giz = np.flatnonzero((63 - x64["ring"].astype(int)) % 4 != 0); GH, sec, sat = mo.izgara(g[giz]); ind = np.full(GH.shape, -1); ind[sat, mo.sutun(g[giz][sec].astype(float))] = giz[sec]
    return K, X, s, p, eski, g, giz, GH, ind


def secilen(ek, f):
    """destek_sec: 1–80 m, her üçüncü nokta (faz f)."""
    u = np.linalg.norm(ek["xyz"], axis=1); ek["intensity"] = -1000; return np.flatnonzero((u > 1) & (u <= 80))[f::3]


def araligi(x): x["intensity"] = -1000; return x[mo.araligi(x["xyz"])]


def duzeltmeyi_ac(dizi):
    """--duzelt: ham taramaların yatay açısı, LiDAR'ın öteki iki sürüşten öğrenilen açı hatasıyla düzeltilir (veri/neden/kaldis<dizi>_4.npz; bkz. vc/neden/kalib.py). Birikim EKF pozuyla, aynı kodla yeniden kurulur."""
    sys.path.insert(0, f"{V}/vc/neden"); import kalib; c = np.load(f"{V}/veri/neden/kaldis{dizi}_4.npz")["c"]; c[:, 1:] = 0; ham = globals()["akis"]

    def duz(yol, b0, b1):
        for m, t, x in ham(yol, b0, b1):
            if "/lidar_" in yol: x = x.copy(); r = x["ring"].astype(int); x["xyz"] = kalib.uygula(x["xyz"], 3 + 4 * r if "lidar_16" in yol else r, c)
            yield m, t, x
    globals()["akis"] = duz


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("dizi"); ap.add_argument("parca", type=int); ap.add_argument("n", type=int); ap.add_argument("--faz", default="0"); ap.add_argument("--adim", type=int, default=1); ap.add_argument("--yalniz_olc", action="store_true"); ap.add_argument("--duzelt", action="store_true"); ap.add_argument("--oz", action="store_true"); ap.add_argument("--kol", default=""); ap.add_argument("--oz_dene", action="store_true"); a = ap.parse_args()
    if a.duzelt: duzeltmeyi_ac(a.dizi); a.oz = True
    D = ko.Dizi(a.dizi); ekf, M = hazirla(D, a.oz and not a.duzelt); KOL = a.kol or ("oq" if a.oz else "tpiegk"); OLC = not a.kol; b0, b1 = D.n * a.parca // a.n, D.n * (a.parca + 1) // a.n; fz = [int(x) for x in a.faz.split(",")]; Y = YOL[a.dizi]; sy = np.load(Y[1]); at, top = sy["ac_yeni_atilan"], sy["ac_nokta"]
    on = "d" if a.duzelt else "h"; KY = f"{V}/veri/bag/{a.dizi}"; W = {} if a.yalniz_olc or a.oz_dene else {(k, f): o.Bag1(f"{KY}/{on}{k}{'abc'[f]}{a.parca}.bag.yarim") for f in fz for k in KOL}; L, U, P, O, say, t0 = [], [], [], [], dict(kare=0, esit=0, gizli=0, gizli_kamera=0, dolu=0, pg=0), time.time()
    B = f"{V}/veri/bag/{a.dizi}"
    if a.oz_dene:                                                                     # birikim kodunun denetimi: EKF ile Codex'in kaydı aynen çıkmalı
        e = [(np.abs(c["xyz"] - x["xyz"]).max() if len(c) == len(x) else np.inf, np.array_equal(c["ring"], x["ring"]), n == len_ - at[i]) for i, ((c, n), (_, _, x), len_) in enumerate(zip(biriktir(D, ekf, f"{B}/lidar_16.bag", b0, b1), akis(Y[0], b0, b1), [len(q[2]) for q in akis(f"{B}/lidar_16.bag", b0, b1)]), b0)]
        print(a.dizi, a.parca, len(e), "kare | en büyük konum farkı", max(q[0] for q in e), "m | halka eşit", all(q[1] for q in e), "| sayım eşit", all(q[2] for q in e)); return
    birikim = biriktir(D, ekf, f"{B}/lidar_16.bag", b0, b1) if a.oz else ((x, None) for _, _, x in akis(Y[0], b0, b1))
    for i, ((m, t, x16), (bir, n), (_, _, x64), (_, _, cx)) in enumerate(zip(akis(f"{B}/lidar_16.bag", b0, b1), birikim, akis(f"{B}/lidar_64.bag", b0, b1), akis(Y[2], b0, b1), strict=True), b0):
        if a.yalniz_olc and i % a.adim: continue
        if not a.oz: assert len(bir) == top[i]; n = len(x16) - at[i]
        K, X, s, p, eski, g, giz, GH, ind = coz(D, ekf, M, i, x64, bir, n); dt = D.t_tetik[i] - D.t_bas[i]; R, C = np.nonzero(s)
        # --- ölçüm: PG'nin doldurduğu ve gerçek 64'ün de dönüş verdiği hücreler
        say["kare"] += 1; A = K.kam if a.kol else ara_deger(K.G); u = np.linalg.norm(p, axis=1); ic = (u > 1) & (u <= 80); gr = GH[R, C]; es = ic & np.isfinite(gr) & (gr > 1) & (gr <= 80); r, c = R[es], C[es]
        if OLC: x16_, x48_ = K.coz(M[0.16], YIN)[0], K.coz(M[0.48], YIN)[0]
        if OLC: L.append(np.stack([np.full(len(r), i, np.float32), r, gr[es]] + [(z[r, c] - gr[es]) for z in (X, K.kam, A, x16_, x48_)], 1).astype(np.float32))
        ob = np.isfinite(K.G) & np.isfinite(GH); r2, c2 = np.nonzero(ob)
        if OLC: O.append(np.stack([np.full(len(r2), i, np.float32), r2, GH[ob], K.G[ob] - GH[ob]], 1).astype(np.float32))   # eski taramaların gizli halkalara düşen ölçümleri
        kam = kamerada(g[giz], D.kal); say["gizli"] += len(giz); say["gizli_kamera"] += int(kam.sum()); say["pg"] += int(ic.sum()); hk = np.isfinite(GH); dol = np.zeros_like(hk); dol[R[ic], C[ic]] = True
        kk = kamerada(np.where(hk[..., None], mo.ORG + mo.DIR * mo.t_rho(np.where(hk, GH, 1.0))[..., None], 0.0)[hk], D.kal); say["hucre_kamera"] = say.get("hucre_kamera", 0) + int(kk.sum()); say["dolu"] += int(dol[hk][kk].sum()); say["birikim_dolu_kamera"] = say.get("birikim_dolu_kamera", 0) + int(ob[hk][kk].sum()); say["hucre"] = say.get("hucre", 0) + int(hk.sum()); say["birikim_dolu"] = say.get("birikim_dolu", 0) + len(r2); say["eski"] = say.get("eski", 0) + len(eski); say["simdiki"] = say.get("simdiki", 0) + n
        if OLC and i % 10 == 0:                                                             # 3B: en yakın gerçek noktaya uzaklık (doğruluk) ve gizli gerçek noktadan üretilen buluta uzaklık (eksiksizlik)
            T64 = cKDTree(g); h = giz[kam]; tam = mo.ORG[r, c] + mo.DIR[r, c] * mo.t_rho(np.where(hk, GH, 1.0))[r, c][:, None]
            U.append((T64.query(p[ic])[0], T64.query(tam)[0], cKDTree(np.concatenate([bir["xyz"][:n], eski["xyz"], p[ic]])).query(g[h])[0], cKDTree(np.concatenate([bir["xyz"][:n], eski["xyz"]])).query(g[h])[0], cKDTree(bir["xyz"][:n]).query(g[h])[0], T64.query(eski["xyz"])[0], es[ic]))
        if OLC and i % 50 == 0: P.append([float(z[r, c].mean()) for z in K.paylar(M[SIGMA], YIN)])
        if a.yalniz_olc: continue
        # --- odometri girdileri
        ek = np.zeros(len(p), NOKTA); ek["xyz"], ek["ring"], ek["time"] = p, 63 - R, dt; es_ = np.zeros(len(eski), NOKTA); es_["xyz"], es_["ring"], es_["time"] = eski["xyz"], 3 + 4 * eski["ring"], dt; go = ind[R, C]; ar = np.where(np.isfinite(A), A, X)[R, C]; ei = ek.copy(); ei["xyz"] = mo.ORG[R, C] + mo.DIR[R, C] * mo.t_rho(np.where(s, np.where(np.isfinite(A), A, X), 1.0))[R, C][:, None]
        ec = ek.copy(); ec["xyz"] = mo.ORG[R, C] + mo.DIR[R, C] * mo.t_rho(np.where(s, K.kam, 1.0))[R, C][:, None]
        for f in fz:
            asil = x16[f::3].copy(); asil["ring"] = 3 + 4 * asil["ring"]; ee = es_.copy(); ee = ee[secilen(ee, f)]; ee["intensity"] = 0; q = ek.copy(); j = secilen(q, f); jm = j[es[j]]; ge = q[jm].copy(); ge["xyz"] = g[go[jm]]; gm = ge.copy(); gm["intensity"] = 0; qn = np.zeros(len(giz), NOKTA); qn["xyz"], qn["ring"], qn["time"] = g[giz], x64["ring"][giz], dt; qn = qn[secilen(qn, f)]; qr = qn.copy(); qr["intensity"] = 0
            for k, bas, son in (("t", asil, q[:0]), ("p", asil, q[j]), ("i", asil, araligi(ei[j])), ("c", asil, araligi(ec[j])), ("o", asil, q[:0]), ("q", asil, q[j]), ("e", asil, q[jm]), ("g", asil, ge), ("m", asil, gm), ("n", asil, qn), ("r", asil, qr), ("k", x64[f::3], q[:0])):
                if k not in KOL: continue
                z = np.concatenate([bas, ee]); z = z[np.argsort(z["time"], kind="stable")]; z = np.concatenate([z, son]); z = z[np.argsort(z["time"], kind="stable")]; assert np.isfinite(z["xyz"]).all()
                if k == "p" and f == 0: assert np.array_equal(z, cx), f"Codex'in kaydından farklı: {a.dizi} kare {i}"; say["esit"] += 1
                m.width = len(z); m.row_step = m.width * m.point_step; m.data = z.view(np.uint8); W[k, f].yaz("/points_raw", m, t)
    for (k, f), w in W.items(): w.kapat(); y = f"{KY}/{on}{k}{'abc'[f]}{a.parca}.bag"; os.replace(y + ".yarim", y)
    if OLC: np.savez(f"{V}/veri/hoca/olcum{'_oz' * a.oz}_{a.dizi}_{a.parca}.npz", L=np.concatenate(L), O=np.concatenate(O), **{f"U{j}": np.concatenate([q[j] for q in U]).astype(np.float32) for j in range(7) if U}, P=np.array(P), say=json.dumps(say, default=int))
    print(a.dizi, a.parca, say, f"{time.time() - t0:.0f} s", flush=True)


if __name__ == "__main__":
    main()
