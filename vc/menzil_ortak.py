"""LiDAR uzaklık görüntüsünde PG (64 satır × 2008 sütun). Ölçümler her yinelemede geri konur, kamera yalnız başlangıçta girer.
Yöntem ve hesap Codex'in sürümü (~/papoulis-gerchberg-lvio: lvio/kitti/birikim_pg.py grid / fuse, menzil_pg.py ileri /
kamera_baslangic / lpf, destek_bulutu.py bos_voxel, results/pg_sigma07 düşey σ); buraya kopyalandı, FFT istenirse GPU'da (xp).
Satır r: halka (0 = en üst), köken (0, 0, HK[r]), yükselme TH[r]; sütun: azimut; değer: sensör merkezinden uzaklık (m)."""
import os
import sys

import numpy as np

KOK = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, f"{KOK}/scripts/kitti")
import k_ortak as ko  # noqa: E402

AZB, PAD, SIGMA = 2008, 32, 0.16
TH, HK = np.radians(ko.KACIK_THETA), np.radians(ko.KACIK_C)
AZC = (np.arange(AZB) + 0.5) * (2 * np.pi / AZB) - np.pi
DIR = np.stack([np.cos(TH)[:, None] * np.cos(AZC)[None], np.cos(TH)[:, None] * np.sin(AZC)[None],
                np.repeat(np.sin(TH)[:, None], AZB, 1)], -1)
ORG = np.zeros((64, AZB, 3))
ORG[:, :, 2] = HK[:, None]
OD, OO = np.einsum("rci,rci->rc", ORG, DIR), np.einsum("rci,rci->rc", ORG, ORG)


def t_rho(rho):
    """Merkezden uzaklık -> ışının kendi kökeninden uzaklık."""
    return -OD + np.sqrt(np.maximum(OD ** 2 - OO + rho ** 2, 0.0))


def maske(sv, su=SIGMA):
    """Gauss süzgeci (frekans, her eksende yarı boyutun oranı). sv: düşey (halkalar arası), su: yatay. np.fft sırasında."""
    h, w = 64 + 2 * PAD, AZB
    fy, fx = (np.arange(h) - h // 2) / (h // 2), (np.arange(w) - w // 2) / (w // 2)
    return np.fft.ifftshift(np.exp(-0.5 * ((fy[:, None] / sv) ** 2 + (fx[None] / su) ** 2)))


def sutun(p):
    return np.floor((np.arctan2(p[:, 1], p[:, 0]) + np.pi) * (AZB / (2 * np.pi))).astype(np.int64) % AZB


def izgara(xyz):
    """Noktalar -> uzaklık görüntüsü (hücrede en yakın), seçilen noktalar, satırları. Satır noktanın şimdiki yönünden."""
    xyz = xyz.astype(float)
    uz = np.linalg.norm(xyz, axis=1)
    yuk = np.arctan2(xyz[:, 2], np.hypot(xyz[:, 0], xyz[:, 1]))
    en, sat = np.full(len(xyz), np.inf), np.zeros(len(xyz), dtype=int)
    for b in (0, 32):                                                                 # iki lazer bloğunun düşey kaçıklığı farklı
        sag = np.searchsorted(-TH[b:b + 32], -(yuk - HK[b + 16] / uz))
        for a in (sag - 1, sag):
            r = b + a.clip(0, 31)
            f = np.abs(yuk - TH[r] - HK[r] / uz)
            k = f < en
            sat[k], en[k] = r[k], f[k]
    ic = (yuk <= TH[0] + HK[0] / uz + (TH[0] - TH[1]) / 2) & (yuk >= TH[-1] + HK[-1] / uz - (TH[-2] - TH[-1]) / 2)
    n = np.flatnonzero(ic)
    huc = sat[n] * AZB + sutun(xyz[n])
    so = np.lexsort((uz[n], huc))
    ilk = so[np.r_[True, np.diff(huc[so]) != 0]]
    G = np.full((64, AZB), np.nan)
    G.flat[huc[ilk]] = uz[n[ilk]]
    return G, n[ilk], sat[n[ilk]]


def gecici_dolgu(G):
    """Yalnız ışın izdüşümü ve FFT sınırı için: aynı sütunda en yakın gerçek halka, sonra satırda dairesel ara değer."""
    out = np.full((64, AZB), np.nan)
    for R in range(64):
        v = np.full(AZB, np.nan)
        for K in sorted((K for K in range(0, 64, 4) if K != R), key=lambda K: (abs(K - R), K)):
            v = np.where(np.isnan(v), G[K], v)
        b = np.isnan(v)
        if b.any() and not b.all():
            x = np.flatnonzero(~b)
            v[b] = np.interp(np.flatnonzero(b), x, v[x], period=AZB)
        out[R] = v
    if np.isnan(out).any():
        out[np.isnan(out)] = np.nanmedian(out) if np.isfinite(out).any() else 10.0
    return out


def kamera_baslangic(S, dolgu, Rc, tc, K):
    """Hücrelerin ışınlarında stereo derinliğine (S: H × W, m) denk uzaklık; görüntü dışında ya da ölçüm yoksa NaN. İki geçiş."""
    H, W = S.shape
    oc, dc = ORG @ Rc.T + tc, DIR @ Rc.T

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
        return np.where(ic & np.isfinite(Z) & (Z > 0) & np.isfinite(tn) & (tn > 0), tn, np.nan)

    t0 = t_rho(dolgu)
    t1 = piksel(t0)
    t2 = np.where(np.isfinite(t1), piksel(np.where(np.isfinite(t1), t1, t0)), np.nan)
    t = np.where(np.isfinite(t2), t2, t1)
    return np.where(np.isfinite(t), np.linalg.norm(ORG + DIR * t[..., None], axis=-1), np.nan)


def pg(ilk, olculen, deger, M, n, xp=np):
    """n kez: ölçülen hücreler = ölçüm; alçak geçiren süzgeç (halka yönünde yansıtmalı dolgu, azimutta dairesel)."""
    x, o, d = xp.asarray(ilk), xp.asarray(olculen), xp.asarray(np.where(olculen, deger, 0.0))
    for _ in range(n):
        x = xp.where(o, d, x)
        x = xp.real(xp.fft.ifft2(xp.fft.fft2(xp.pad(x, ((PAD, PAD), (0, 0)), mode="reflect")) * M))[PAD:-PAD]
    return x if xp is np else xp.asnumpy(x)


class Kare:
    """Bir karenin girdisi: ölçüm noktaları (n × 3, sensör çerçevesi) ve aynı andaki stereo derinliği."""

    def __init__(self, xyz, S, kal):
        self.G, self.secilen, _ = izgara(xyz)
        self.olc = np.isfinite(self.G)
        self.dolgu = gecici_dolgu(self.G)
        T = kal["T_cam2_velo"]
        self.kam = kamera_baslangic(S, self.dolgu, T[:3, :3], T[:3, 3], kal["K"])
        self.san = ~self.olc & np.isfinite(self.kam)                                  # PG noktası: ölçümsüz ve kamera başlangıcı olan hücre
        self.ilk = np.where(self.san, self.kam, self.dolgu)

    def coz(self, M, n, xp=np, ters=False):
        """ters: süzgeç uzaklık yerine 1/uzaklık üzerinde (düzlem, ışın yönünün 1/uzaklıkta doğrusal fonksiyonudur; uzaklıkta dışbükeydir
        ve ortalaması fazla uzağa düşer). Girdiler, ölçümlerin geri konması ve kameranın yalnız başlangıçta girmesi aynı."""
        if ters:
            with np.errstate(divide="ignore", invalid="ignore"):
                y = pg(1 / self.ilk, self.olc, np.where(self.olc, 1 / self.G, 0.0), M, n, xp)
                x = np.where(y > 1 / 200, 1 / y, np.nan)
        else:
            x = pg(self.ilk, self.olc, self.G, M, n, xp)
        s = self.san & np.isfinite(x) & (x > 0)
        return x, s, ORG[s] + DIR[s] * t_rho(x)[s, None]                              # uzaklık görüntüsü, hücreler, noktalar

    def paylar(self, M, n, xp=np):
        """Her hücrede kamera başlangıcının, ölçümlerin ve geçici dolgunun ağırlığı (PG girdilerine göre doğrusal; toplam 1)."""
        z = np.zeros_like(self.G)
        return tuple(pg(a, self.olc, b, M, n, xp) for a, b in ((self.san * 1.0, z), (z, z + 1), ((~self.san) * 1.0, z)))


def bos_voxel(xyz, n0):
    """İlk n0 nokta şimdiki tarama; sonrakiler yeniden eskiye. Şimdiki taramanın girmediği her 0.5 m hücrenin en yeni eski noktası."""
    k = np.floor(xyz / 0.5).astype(np.int64)
    ilk = np.unique((k[:, 0] * 2 ** 21 + k[:, 1]) * 2 ** 21 + k[:, 2], return_index=True)[1]
    return np.sort(ilk[ilk >= n0])


def araligi(X):
    """1–80 m."""
    u = np.linalg.norm(X, axis=1)
    return (u > 1) & (u <= 80)
