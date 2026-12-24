#!/usr/bin/env python3
"""Ham HDL-64E taramasının 64 satırlı matrisi: 16 satır bırakılır, 48 satırın tamamı PG ile doldurulur (bütün çevre, tek tarama, eski tarama yok).
Matris: satır = lazer kanalı (0 en üst), sütun = azimut (2008), değer = sensör merkezinden uzaklık (m). Ham tarama hareket düzeltmesi görmeden, kendi halka
numarasıyla yazılır; bu yüzden hiçbir ölçüm kanal arasına düşmez. Bırakılan satırlar 0, 4, ..., 60 (16 kanallı girdideki halkalar).
PG: eksik hücreler alçak geçiren süzgeçten, ölçülen hücreler her yinelemede yeniden ölçümden; kamera (stereo) yalnız başlangıç değeri olarak girer."""
import os
import sys

os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
import numpy as np  # noqa: E402
import scipy.fft as sf  # noqa: E402

V = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); sys.path.insert(0, f"{V}/vc")
import hoca_girdi as h  # noqa: E402

mo, ko = h.mo, h.ko; AZB = mo.AZB; BIRAK = np.arange(0, 64, 4)
AYAR = dict(ters=True, sv=0.5, su=1.0, n=50, tur="yakin")                             # ayrı bir dizide seçildi (tam64_ara.py, KITTI 10)


def stereo(D, i):
    """Karenin stereo derinliği (m): hazır SGBM görüntüsü varsa o, yoksa aynı SGBM ile ham görüntülerden."""
    if os.path.exists(f"{h.LV}/kitti_arama/sgbm_png/{D.dizi}/{i:06d}.png"): return h.stereo(D, i)
    sys.path.insert(0, f"{V}/scripts/kitti"); import cv2; import k_derinlik as kd
    a, b = (cv2.cvtColor(cv2.imread(D.goruntu_yolu(i, k), cv2.IMREAD_COLOR), cv2.COLOR_BGR2GRAY) for k in ("02", "03")); d = kd.SGBM.compute(a, b).astype(np.float64) / 16.0
    S = np.where(d > 0, D.kal["fx"] * D.kal["taban"] / np.maximum(d, 1e-6), np.nan); S[S > 80] = np.nan; return S


def matris(x):
    """Ham tarama (xyz, ring) -> 64 × AZB uzaklık matrisi (hücrede en yakın nokta) ve hücrenin nokta dizini (-1: dönüş yok)."""
    p = x["xyz"].astype(float); u = np.linalg.norm(p, axis=1); s = 63 - x["ring"].astype(int); c = mo.sutun(p); so = np.argsort(-u, kind="stable")
    G, J = np.full((64, AZB), np.nan), np.full((64, AZB), -1); G[s[so], c[so]] = u[so]; J[s[so], c[so]] = so; return G, J


def maskele(G):
    M = np.full_like(G, np.nan); M[BIRAK] = G[BIRAK]; return M


def yakin_dolgu(M, w=2):
    """Bırakılan satırlardaki küçük boşluklar (en çok w sütun ötede dönüş varsa) komşu sütundan; yalnız başlangıç değeri ve dolum alanı için."""
    S = M[BIRAK].copy()
    for k in range(1, w + 1):
        for q in (k, -k): S = np.where(np.isnan(S), np.roll(M[BIRAK], q, 1), S)
    return S


def baslangic(M, tur="dogrusal", ters=True):
    """Eksik hücrelerin (48 kanal ve bırakılan 16 kanaldaki tek tük boşluklar) LiDAR başlangıcı ve doldurulacak hücreler. tur: yakin (en yakın kanal) | dogrusal (üst ve alt kanal arası).
    Dolum alanı: üstteki ya da alttaki bırakılan kanalda (en çok 2 sütun ötede) dönüş olan her hücre; ikisi de boşsa (gökyüzü, cam) değer üretilmez."""
    S = yakin_dolgu(M); r = np.arange(64); a = r // 4; b = np.minimum(a + 1, 15); w = ((r % 4) / 4)[:, None] * (a < 15)[:, None]; f = (lambda z: 1 / z) if ters else (lambda z: z)
    A, B = f(S[a]), f(S[b]); ia, ib = np.isfinite(A), np.isfinite(B); x = (np.where(w < 0.5, A, B) if tur == "yakin" else (1 - w) * A + w * B)
    x = np.where(ia & ib, x, np.where(ia, A, B)); alan = (ia | ib) & np.isnan(M); return f(x), alan, (ia & ib)


def bos_doldur(x):
    """FFT sınırı için: değeri olmayan hücreler aynı satırda dairesel ara değer (çıktıya girmez)."""
    x = x.copy()
    for r in range(64):
        b = np.isnan(x[r])
        if b.all(): x[r] = np.nan; continue
        if b.any(): i = np.flatnonzero(~b); x[r][b] = np.interp(np.flatnonzero(b), i, x[r][i], period=AZB)
    if np.isnan(x).any():
        dolu = np.flatnonzero(np.isfinite(x).all(1)); x = x[dolu[np.abs(dolu[None] - np.arange(64)[:, None]).argmin(1)]]
    return x


def pg(ilk, olc, deger, K, n):
    """mo.pg ile aynı yineleme, gerçel FFT ile: n kez süzgeç; her yinelemeden önce ölçülen hücreler = ölçüm."""
    P, d, K = mo.PAD, deger[olc], K[:, :AZB // 2 + 1]; x = ilk.copy(); y = np.empty((64 + 2 * P, AZB))
    for _ in range(n):
        x[olc] = d; y[P:-P] = x; y[:P] = x[P:0:-1]; y[-P:] = x[-2:-P - 2:-1]; x = sf.irfft2(sf.rfft2(y) * K, s=y.shape)[P:-P]
    return x


def doldur(M, S=None, kal=None, sv=1.0, su=0.16, n=5, ters=False, tur="yakin", maskeler={}):
    """PG: 64 satırın tamamı. Dönen: dolu matris (ölçülen satırlar aynen), PG'nin yazdığı hücreler. S: stereo derinliği (yalnız başlangıç)."""
    x0, alan, _ = baslangic(M, tur, ters); olc = np.isfinite(M); ilk = bos_doldur(np.where(olc, M, x0))
    if S is not None:
        T = kal["T_cam2_velo"]; k = mo.kamera_baslangic(S, ilk, T[:3, :3], T[:3, 3], kal["K"]); ilk = np.where(~olc & np.isfinite(k), k, ilk)
    if (sv, su) not in maskeler: maskeler[sv, su] = mo.maske(sv, su)
    K = maskeler[sv, su]
    if ters: y = pg(1 / ilk, olc, np.where(olc, 1 / M, 0.0), K, n); X = np.where(y > 1 / 200, 1 / np.where(y > 1 / 200, y, 1.0), np.nan)
    else: X = pg(ilk, olc, M, K, n)
    s = alan & np.isfinite(X) & (X > 1) & (X <= 80); return np.where(olc, M, np.where(s, X, np.nan)), s


def noktalar(X, s):
    """Hücreler -> ham taramanın çerçevesinde noktalar (ışın yönü ve kökeni kanalın kendi kalibrasyonu)."""
    return mo.ORG[s] + mo.DIR[s] * mo.t_rho(np.where(s, X, 1.0))[s, None]


def olcu(e):
    f = np.abs(e); return dict(n=len(f), ortanca=float(np.median(f)), ort=float(f.mean()), rmse=float(np.sqrt((f ** 2).mean())), a10=float((f <= .1).mean() * 100), a20=float((f <= .2).mean() * 100), a50=float((f <= .5).mean() * 100), a100=float((f <= 1).mean() * 100), yan=float(np.median(e)))
