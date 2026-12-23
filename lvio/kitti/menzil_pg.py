#!/usr/bin/env python3
"""LiDAR uzaklık görüntüsünde PG, ADIM 1 (koşusuz; ana makinede, scipy).
  python3 menzil_pg.py <dizi> --bas B --son S --parca DOSYA     (kare aralığı; birikimler DOSYA.npz)
  python3 menzil_pg.py <dizi> --birlestir DOSYA1 DOSYA2 ...       (-> kamera_derinlik/<dizi>_menzil_pg.json)
Uzaklık görüntüsü: 64 satır (halka k_ortak.halkalar, 0 = en üst) × 2008 sütun; sütun = floor((atan2(y, x) + π) · 2008 / 2π)
  (pg.visible_mask ızgarası). Ham (deskew'siz) tarama; hücrede en yakın noktanın uzaklığı |p|.
Bilinen: r % 4 == 0 satırlarının dönüşü olan hücreleri. Öteki bütün hücreler bilinmeyen.
Işın (r, c): köken (0, 0, h_r), h_r = KACIK_C[r] · π / 180 m; yön yükselme KACIK_THETA[r], azimut sütun ortası
  (c + 0.5) · 2π / 2008 − π (zbag.sabit_desen ile aynı kaçıklık modeli). Uzaklık ρ = |o + d t|.
Başlangıç (48 gizli halka): ışın cam2'ye düşüyorsa ve kamera derinliği varsa kamera; yoksa aynı sütundaki en yakın gerçek halkanın
  (r % 4 == 0, dönüşü olan; eşitlikte üstteki) uzaklığı. Kamera: ışın, sütunun zamanındaki (nokta_zamani, sütun ortası) EKF
  pozuyla tetik zamanındaki velo çerçevesine; 1. geçiş t0 = yedek başlangıçtan; piksel (yuvarlama), Z, t1 = (Z − oc_z) / dc_z;
  2. geçiş t1'in pikselinden t2. t2 geçerliyse t2, değilse t1 geçerliyse t1, değilse yedek. "Kameraya düşüyor": 1. geçişte
  piksel görüntüde ve kamera z > 0. Bilinen halkaların boş hücreleri ve sütunda hiç gerçek dönüş yoksa: satırda dairesel
  doğrusal ara değer (önce yedek kural; sonra ara değer; satır bomboşsa görüntü ortancası).
PG: x[bilinen] = gerçek; x = LPF(x); 5 / 10 / 20 yineleme; her çıktıda x[bilinen] = gerçek. LPF: final PG'nin gaussian_mask'ı
  (σ 0.16, frekans her eksende kendi yarı boyutuna göre), halka yönünde 32 satır yansıtmalı dolgu (final lpf_pad 32), azimut
  yönünde dolgusuz (FFT dairesel). Kamera değeri yinelemede dayatılmaz.
Yayım: gizli hücre (r, c) üstteki (r − r % 4) ve alttaki (+4) gerçek halkanın ikisinde de c − 1..c + 1 sütunlarında dönüş
  varsa ve değer > 0 ise (61–63 halkaların altında gerçek halka yok: yayımlanmaz). Gerçek 64 kanaldan bilgi kullanılmaz.
Ölçüm: başvuru noktaları gizli 48 halkanın bütün gerçek noktaları. Kamera alanı: noktanın EKF ile tetik zamanına deskew'li
  konumu cam2 görüntüsünde (kamera_derinlik.py / hata_turu.py başvuru kümesi; sayı her karede <dizi>_nokta.npz ile denetlenir).
  Yeni yöntem: s = noktanın hücresinin (r, c) yayımlanan değeri, g = |p| (ham), e = s − g; sanal nokta o + d t(s) (ham çerçeve),
  düzlem için ağaç ham tam 64 kanal taraması. Önceki pg64 (SGBM) = pg_16_1, pg64_fs = pg_fs: <dizi>_nokta.npz /
  <dizi>_nokta_fs.npz değerleri, g deskew'li (hata_turu.py ile aynı); düzlem uzaklıkları hata_turu JSON'larından.
  Kenar (hata_turu.kenar_bayragi, deskew'li tarama; bütün yöntemlerde aynı bayrak). Ortanca ve yüzdelikler histogramdan
  (log ızgara, onlukta 1000 bölme).
--yumusak A (varsayılan 0, kapalı): her yinelemede süzgeçten sonra kamera başlangıç değeri olan (gizli) hücrelerde
  x ← (1 − A) x + A · kamera (final PG'deki ZED yumuşak geri koyması); --birlestir ile çıktı <dizi>_menzil_pg_yum.json.
--bulut DOSYA.npy --kaynak sgbm|fs --yin N [--yumusak A] [--bas B --son S] (varsayılan kapalı): ölçüm yerine kare başına
  N. yinelemedeki yayımlanan gizli hücre değerleri (yayım kuralı yukarıdaki; öteki hücreler nan) (n, 64, 2008) float32
  dosyasına (önceden kurulmuş; zbag.py --menzil_npy okur)."""
import argparse
import json
import os
import sys

import cv2
import numpy as np
from scipy.spatial import cKDTree

sys.path.insert(0, "/home/mehmet/papoulis-gerchberg-version-claude/scripts/kitti")
import k_ortak as ko  # noqa: E402
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from hata_turu import kenar_bayragi  # noqa: E402

KOK = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
Y = f"{KOK}/results/lvio/kitti_arama/kamera_derinlik"
KAYNAK = {"sgbm": f"{KOK}/results/lvio/kitti_arama/sgbm_png/{{D}}", "fs": "/home/mehmet/foundationstereo/cikti/{D}"}
AZB, PAD, SIGMA, YIN = 2008, 32, 0.16, (5, 10, 20)
KUTU = [("0-10", 0, 10), ("10-20", 10, 20), ("20-40", 20, 40), ("40+", 40, 1e9)]
YENI = [f"{k}_{n}" for k in KAYNAK for n in YIN]
ESKI = ["pg_16_1", "pg_fs"]
BOLGE = ["kamera", "disi"]
LOG0, LOG1, BOL = -7.0, 3.0, 1000                      # |x| ızgarası 1e-7 .. 1e3, onlukta 1000
NB = int((LOG1 - LOG0) * BOL)


def kova(x):
    return np.clip(((np.log10(np.maximum(np.abs(x), 1e-30)) - LOG0) * BOL).astype(np.int64), 0, NB - 1)


def isaretli_kova(e):
    k = kova(e)
    return np.where(e < 0, NB - 1 - k, NB + k)          # 0..2NB−1, artan e


def kova_deger(k, isaretli):
    if isaretli:
        neg = k < NB
        kk = np.where(neg, NB - 1 - k, k - NB)
        v = 10 ** (LOG0 + (kk + 0.5) / BOL)
        return np.where(neg, -v, v)
    return 10 ** (LOG0 + (k + 0.5) / BOL)


def yuzdelik(h, qs, isaretli):
    c = np.cumsum(h)
    if c[-1] == 0:
        return [float("nan")] * len(qs)
    return [float(kova_deger(int(np.searchsorted(c, q / 100.0 * c[-1])), isaretli)) for q in qs]


def gaussian_mask(shape, sigma):                       # sfitc.pg.LPFCache.gaussian_mask (numpy)
    rows, cols = shape
    crow, ccol = rows // 2, cols // 2
    Yg, Xg = np.meshgrid(np.arange(rows) - crow, np.arange(cols) - ccol, indexing="ij")
    return np.exp(-((Yg / crow) ** 2 + (Xg / ccol) ** 2) / (2 * sigma ** 2))


MASKE = gaussian_mask((64 + 2 * PAD, AZB), SIGMA)


def lpf(x):
    xp_ = np.pad(x, ((PAD, PAD), (0, 0)), mode="reflect")
    f = np.fft.fftshift(np.fft.fft2(xp_)) * MASKE
    return np.real(np.fft.ifft2(np.fft.ifftshift(f)))[PAD:-PAD]


def sutun(p):
    return np.floor((np.arctan2(p[:, 1], p[:, 0]) + np.pi) * (AZB / (2 * np.pi))).astype(np.int64) % AZB


TH = np.radians(ko.KACIK_THETA)
HK = np.radians(ko.KACIK_C)
AZC = (np.arange(AZB) + 0.5) * (2 * np.pi / AZB) - np.pi
DIR = np.stack([np.cos(TH)[:, None] * np.cos(AZC)[None], np.cos(TH)[:, None] * np.sin(AZC)[None],
                np.repeat(np.sin(TH)[:, None], AZB, 1)], -1)          # (64, AZB, 3)
ORG = np.zeros((64, AZB, 3))
ORG[:, :, 2] = HK[:, None]
OD = np.einsum("rci,rci->rc", ORG, DIR)
OO = np.einsum("rci,rci->rc", ORG, ORG)


def t_rho(rho):
    return -OD + np.sqrt(np.maximum(OD ** 2 - OO + rho ** 2, 0.0))


def ileri(img_known):
    """Yedek başlangıç: aynı sütunda en yakın gerçek halka (dönüşü olan; eşitlikte üstteki), sonra satırda dairesel ara değer."""
    out = np.full((64, AZB), np.nan)
    gercek = np.arange(0, 64, 4)
    for R in range(64):
        aday = sorted([K for K in gercek if K != R], key=lambda K: (abs(K - R), K))
        v = np.full(AZB, np.nan)
        for K in aday:
            v = np.where(np.isnan(v), img_known[K], v)
        out[R] = v
    for R in range(64):
        v = out[R]
        b = np.isnan(v)
        if b.all():
            continue
        if b.any():
            x = np.flatnonzero(~b)
            out[R, b] = np.interp(np.flatnonzero(b), x, v[x], period=AZB)
    if np.isnan(out).any():
        out[np.isnan(out)] = np.nanmedian(out) if np.isfinite(out).any() else 10.0
    return out


class Birikim:
    def __init__(self):
        self.d = {}

    def h(self, ad, n):
        if ad not in self.d:
            self.d[ad] = np.zeros(n, np.int64)
        return self.d[ad]

    def s(self, ad, v):
        self.d[ad] = self.d.get(ad, 0) + v

    def ekle(self, y, b, e, g, ken, dz=None):
        """e: başvuru noktaları başına (nan = yayımlanmamış / geçersiz)."""
        k = f"{y}|{b}"
        self.s(f"{k}|n_bas", len(e))
        v = np.isfinite(e)
        self.s(f"{k}|n", int(v.sum()))
        for ad, m in (("tum", v), ("kenar", v & ken), ("duz", v & ~ken)):
            em, gm = e[m], g[m]
            self.s(f"{k}|{ad}|n", len(em))
            self.s(f"{k}|{ad}|abs", float(np.abs(em).sum()))
            self.s(f"{k}|{ad}|gt1", int((np.abs(em) > 1).sum()))
            self.h(f"{k}|{ad}|bag", NB)[:] += np.bincount(kova(em / gm), minlength=NB)
            self.h(f"{k}|{ad}|ise", 2 * NB)[:] += np.bincount(isaretli_kova(em), minlength=2 * NB)
        for ad, lo, hi in KUTU:
            m = v & (g >= lo) & (g < hi)
            self.s(f"{k}|{ad}|n", int(m.sum()))
            self.h(f"{k}|{ad}|ise", 2 * NB)[:] += np.bincount(isaretli_kova(e[m]), minlength=2 * NB)
        if dz is not None:
            dd = dz[np.isfinite(dz)]
            self.s(f"{k}|duzlem|n", len(dd))
            self.h(f"{k}|duzlem|h", NB)[:] += np.bincount(kova(dd), minlength=NB)


def duzlem_uzaklik(agac, P0, X, k=30, yaricap=0.5, en_az=5):   # hata_turu.duzlem_uzaklik, workers=1
    out = np.full(len(X), np.nan)
    if not len(X):
        return out
    dist, ind = agac.query(X, k=k, distance_upper_bound=yaricap, workers=1)
    var = np.isfinite(dist)
    n = var.sum(1)
    ok = n >= en_az
    if not ok.any():
        return out
    ind, var, n, Xo = ind[ok], var[ok], n[ok], X[ok]
    P = P0[np.where(var, ind, 0)]
    w = var[:, :, None].astype(np.float64)
    c = (P * w).sum(1) / n[:, None]
    Q = (P - c[:, None]) * w
    C = np.einsum("mki,mkj->mij", Q, Q)
    _, V = np.linalg.eigh(C)
    out[ok] = np.abs(np.einsum("mi,mi->m", Xo - c, V[:, :, 0]))
    return out


def kamera_baslangic(S, yedek, Ro, po, Rk, pk, Rc, tc, K, H, W):
    """S: kamera derinliği (H, W). Işınlar sütun zamanındaki pozla tetik çerçevesine; dönüş: (ρ ya da nan, kameraya düşen)."""
    o_ = np.einsum("cij,rcj->rci", Ro, ORG) + po[None]                  # dünya
    d_ = np.einsum("cij,rcj->rci", Ro, DIR)
    o_ = (o_ - pk) @ Rk                                                 # tetik velo
    d_ = d_ @ Rk
    oc = o_ @ Rc.T + tc
    dc = d_ @ Rc.T
    t0 = t_rho(yedek)

    def piksel(t):
        X = oc + dc * t[..., None]
        with np.errstate(divide="ignore", invalid="ignore"):
            u = np.round(X[..., 0] * K[0, 0] / X[..., 2] + K[0, 2])
            v = np.round(X[..., 1] * K[1, 1] / X[..., 2] + K[1, 2])
        ic = (X[..., 2] > 0) & (u >= 0) & (u < W) & (v >= 0) & (v < H)
        Z = np.full(t.shape, np.nan)
        Z[ic] = S[v[ic].astype(int), u[ic].astype(int)]
        with np.errstate(divide="ignore", invalid="ignore"):
            tn = (Z - oc[..., 2]) / dc[..., 2]
        gec = ic & np.isfinite(Z) & (Z > 0) & np.isfinite(tn) & (tn > 0)
        return ic, np.where(gec, tn, np.nan)

    ic0, t1 = piksel(t0)
    _, t2 = piksel(np.where(np.isfinite(t1), t1, t0))
    t2 = np.where(np.isfinite(t1), t2, np.nan)
    t = np.where(np.isfinite(t2), t2, t1)
    X = ORG + DIR * t[..., None]
    rho = np.where(np.isfinite(t), np.linalg.norm(X, axis=-1), np.nan)
    return rho, ic0


KNOWN = np.arange(64) % 4 == 0


def kare_hazirla(D, i, ekf):
    """Ham tarama, bilinen 16 halkanın uzaklık görüntüsü, yedek başlangıç, sütun / tetik pozları, yayım maskesi."""
    p4 = np.fromfile(f"{D.kok}/velodyne_points/data/{D.bas + i:010d}.bin", np.float32).reshape(-1, 4)
    p = p4[:, :3].astype(np.float64)
    r = ko.halkalar(p)
    assert r is not None
    tn = ko.nokta_zamani(p, D.t_bas[i], D.t_son[i])
    tk = D.t_tetik[i]
    L = ko.sensore(ko.dunyaya(p, tn, ekf), ekf, tk)
    rho = np.linalg.norm(p, axis=1)
    c = sutun(p)
    img = np.full(64 * AZB, np.inf)                     # uzaklık görüntüsü (en yakın), yalnız bilinen 16 halka
    np.minimum.at(img, r * AZB + c, rho)
    img = img.reshape(64, AZB)
    bil = np.isfinite(img) & KNOWN[:, None]
    gercek = np.where(bil, img, np.nan)
    yedek = ileri(gercek)
    f_ = np.mod(180.0 - np.degrees(AZC), 360.0) / 360.0  # sütun zamanları ve pozlar
    tcol = D.t_bas[i] + f_ * (D.t_son[i] - D.t_bas[i])
    Ro, po = ekf.poz(tcol)
    Rk, pk = ekf.poz([tk])
    Rk, pk = Rk[0], pk[0]
    var = np.isfinite(gercek)                           # yayım maskesi
    var3 = var | np.roll(var, 1, 1) | np.roll(var, -1, 1)
    yay = np.zeros((64, AZB), bool)
    for R in range(64):
        if R % 4 == 0:
            continue
        ust = R - R % 4
        alt = ust + 4
        if alt > 60:
            continue
        yay[R] = var3[ust] & var3[alt]
    return p4, p, r, tn, tk, L, rho, c, gercek, bil, yedek, Ro, po, Rk, pk, yay


def yinele(S, gercek, bil, yedek, Ro, po, Rk, pk, Rc, tc, K, H, W, yumusak, n=max(YIN)):
    """Kamera başlangıcı + PG yinelemeleri; her yinelemede (yineleme no, süzgeç [+ yumuşak geri koyma] sonrası x)."""
    rk, _ = kamera_baslangic(S, yedek, Ro, po, Rk, pk, Rc, tc, K, H, W)
    ykam = (~KNOWN)[:, None] & np.isfinite(rk)
    x0 = np.where(ykam, rk, yedek)
    x0 = np.where(bil, gercek, x0)
    x = x0.copy()
    for it in range(1, n + 1):
        x[bil] = gercek[bil]
        x = lpf(x)
        if yumusak > 0:
            x = np.where(ykam, (1.0 - yumusak) * x + yumusak * rk, x)
        yield it, x


def kamera_oku(yol, i, fx, B, H, W):
    d = cv2.imread(f"{yol}/{i:06d}.png", cv2.IMREAD_UNCHANGED)
    assert d is not None and d.shape == (H, W), f"{yol} kare {i}"
    d = d.astype(np.float64) / 256.0
    return np.where(d > 0, fx * B / np.maximum(d, 1e-9), np.nan)


def parca(a):
    dz = a.dizi
    D = ko.Dizi(dz)
    kal = D.kal
    H, W, K = kal["H"], kal["W"], kal["K"]
    fx, B = kal["fx"], kal["taban"]
    Tc = kal["T_cam2_velo"]
    Rc, tc = Tc[:3, :3], Tc[:3, 3]
    ekf = ko.PozTablosu.tum(f"{ko.CIKTI}/ekf/{dz}.tum", T_ek=np.linalg.inv(kal["T_velo_imu"]))
    mm = {k: np.load(f"{Y}/mm/{dz}_{k}.npy", mmap_mode="r") for k in ("kare", "idx", "pg_16_1", "pg_fs")}
    sinir = np.searchsorted(mm["kare"], np.arange(D.n + 1))
    bir = Birikim()
    son = min(a.son, D.n)
    for i in range(a.bas, son):
        p4, p, r, tn, tk, L, rho, c, gercek, bil, yedek, Ro, po, Rk, pk, yay = kare_hazirla(D, i, ekf)
        gizli = ~KNOWN
        # başvuru noktaları
        q = np.flatnonzero(r % 4 != 0)
        Pc = L[q] @ Rc.T + tc
        with np.errstate(divide="ignore", invalid="ignore"):
            u = np.round(Pc[:, 0] * K[0, 0] / Pc[:, 2] + K[0, 2])
            v = np.round(Pc[:, 1] * K[1, 1] / Pc[:, 2] + K[1, 2])
        kam = (Pc[:, 2] > 0) & (u >= 0) & (u < W) & (v >= 0) & (v < H)
        b0, b1 = sinir[i], sinir[i + 1]
        assert b1 - b0 == kam.sum(), f"kare {i}: kamera alanı başvuru sayısı {kam.sum()} ≠ {b1 - b0}"
        idx_k = np.asarray(mm["idx"][b0:b1]).astype(np.int64)
        assert (idx_k == q[kam]).all(), f"kare {i}: başvuru indisleri farklı"
        gL = np.linalg.norm(L, axis=1)
        azL = ko.azimut(L)
        ken = kenar_bayragi(L, r, azL, gL, q)
        rq, cq, gq = r[q], c[q], rho[q]
        agac = cKDTree(p)
        for kay, yol in KAYNAK.items():
            S = kamera_oku(yol.format(D=dz), i, fx, B, H, W)
            for it, x in yinele(S, gercek, bil, yedek, Ro, po, Rk, pk, Rc, tc, K, H, W, a.yumusak):
                if it in YIN:
                    y = x.copy()
                    y[bil] = gercek[bil]
                    yv = np.where(yay & (y > 0), y, np.nan)
                    s = yv[rq, cq]
                    e = s - gq
                    vv = np.isfinite(s)
                    dzv = np.full(len(q), np.nan)
                    if vv.any():
                        rr_, cc_ = rq[vv], cq[vv]
                        tv = -OD[rr_, cc_] + np.sqrt(np.maximum(OD[rr_, cc_] ** 2 - OO[rr_, cc_] + s[vv] ** 2, 0.0))
                        Xv = ORG[rr_, cc_] + DIR[rr_, cc_] * tv[:, None]
                        dzv[vv] = duzlem_uzaklik(agac, p, Xv)
                    for b, m in (("kamera", kam), ("disi", ~kam)):
                        bir.ekle(f"{kay}_{it}", b, e[m], gq[m], ken[m], dzv[m])
        for y_ in ESKI:
            s = np.asarray(mm[y_][b0:b1]).astype(np.float64)
            gk = gL[q[kam]]
            bir.ekle(y_, "kamera", s - gk, gk, ken[kam])
        if (i - a.bas) % 50 == 0:
            print(f"{dz} {i}/{son}", flush=True)
    np.savez_compressed(a.parca, **{k: np.asarray(v) for k, v in bir.d.items()})
    print("bitti", dz, a.bas, son, flush=True)


def birlestir(a):
    dz = a.dizi
    T = {}
    for f in a.birlestir:
        z = np.load(f)
        for k in z.files:
            T[k] = T.get(k, 0) + z[k]
    eski_dz = {"pg_16_1": json.load(open(f"{Y}/{dz}_hata_turu.json"))["pg_16_1"]["duzlem"],
               "pg_fs": json.load(open(f"{Y}/{dz}_hata_turu_fs.json"))["pg_fs"]["duzlem"]}
    out = dict(dizi=dz)
    for y in YENI + ESKI:
        for b in BOLGE:
            k = f"{y}|{b}"
            if f"{k}|n_bas" not in T:
                continue
            o = dict(n_basvuru=int(T[f"{k}|n_bas"]), n=int(T[f"{k}|n"]),
                     yayim_orani=float(T[f"{k}|n"] / max(T[f"{k}|n_bas"], 1)))
            for ad in ("tum", "kenar", "duz"):
                n = int(T[f"{k}|{ad}|n"])
                o[ad] = dict(n=n, ortanca_bagil=yuzdelik(T[f"{k}|{ad}|bag"], [50], False)[0],
                             ortalama_abs_m=float(T[f"{k}|{ad}|abs"] / max(n, 1)),
                             ortanca_isaretli_m=yuzdelik(T[f"{k}|{ad}|ise"], [50], True)[0],
                             pay_abs_gt_1m=float(T[f"{k}|{ad}|gt1"] / max(n, 1)))
            o["tum"]["yuzdelik"] = yuzdelik(T[f"{k}|tum|ise"], [5, 25, 50, 75, 95], True)
            for ad, _, _ in KUTU:
                o[ad] = dict(n=int(T[f"{k}|{ad}|n"]), yuzdelik=yuzdelik(T[f"{k}|{ad}|ise"], [5, 25, 50, 75, 95], True))
            if f"{k}|duzlem|h" in T:
                h = T[f"{k}|duzlem|h"]
                o["duzlem"] = dict(n=int(h.sum()), ortanca_m=yuzdelik(h, [50], False)[0], p90_m=yuzdelik(h, [90], False)[0])
            elif y in eski_dz:
                o["duzlem"] = dict(eski_dz[y], kaynak="hata_turu JSON")
            out[f"{y}|{b}"] = o
    json.dump(out, open(f"{Y}/{dz}_menzil_pg{'_yum' if a.yumusak > 0 else ''}.json", "w"), indent=1)
    print("bitti", dz, flush=True)


def bulut(a):
    """--bulut DOSYA.npy: kaynak --kaynak, --yin yineleme, --yumusak; [bas, son) karelerinin yayımlanan gizli hücre değerleri
    (ötekiler nan) önceden kurulmuş (n, 64, AZB) float32 dosyasına (np.lib.format.open_memmap, r+). Ölçüm yapılmaz."""
    dz = a.dizi
    D = ko.Dizi(dz)
    kal = D.kal
    H, W, K = kal["H"], kal["W"], kal["K"]
    fx, B = kal["fx"], kal["taban"]
    Tc = kal["T_cam2_velo"]
    Rc, tc = Tc[:3, :3], Tc[:3, 3]
    ekf = ko.PozTablosu.tum(f"{ko.CIKTI}/ekf/{dz}.tum", T_ek=np.linalg.inv(kal["T_velo_imu"]))
    out = np.lib.format.open_memmap(a.bulut, mode="r+")
    assert out.shape == (D.n, 64, AZB) and out.dtype == np.float32
    son = min(a.son, D.n)
    for i in range(a.bas, son):
        _, _, _, _, _, _, _, _, gercek, bil, yedek, Ro, po, Rk, pk, yay = kare_hazirla(D, i, ekf)
        S = kamera_oku(KAYNAK[a.kaynak].format(D=dz), i, fx, B, H, W)
        for it, x in yinele(S, gercek, bil, yedek, Ro, po, Rk, pk, Rc, tc, K, H, W, a.yumusak, n=a.yin):
            pass
        y = x.copy()
        y[bil] = gercek[bil]
        out[i] = np.where(yay & (y > 0), y, np.nan).astype(np.float32)
        if (i - a.bas) % 50 == 0:
            print(f"{dz} {i}/{son}", flush=True)
    out.flush()
    print("bitti", dz, a.bas, son, flush=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("dizi")
    ap.add_argument("--bas", type=int, default=0)
    ap.add_argument("--son", type=int, default=10 ** 9)
    ap.add_argument("--parca", default="")
    ap.add_argument("--birlestir", nargs="*", default=None)
    ap.add_argument("--yumusak", type=float, default=0.0)
    ap.add_argument("--bulut", default="")
    ap.add_argument("--kaynak", default="sgbm")
    ap.add_argument("--yin", type=int, default=5)
    a = ap.parse_args()
    if a.bulut:
        bulut(a)
    elif a.birlestir is not None:
        birlestir(a)
    else:
        parca(a)


if __name__ == "__main__":
    main()
