"""PG derinlik kaynakları ve gizli halka ışınları (container, GPU). Final PG: sfitc/pg.py'nin kendisi (pg_harness üstünden).
Kaynaklar (derinlik görüntüsü, m; geçersiz NaN):
  pg   final PG (Z üzerinde; bütün eski pg64 kollarının girdisi pg_16_1 ile aynı)
  st   stereo (SGBM, k_derinlik.py ayarı)
  suz  final PG'nin LiDAR'sız hali: yalnız stereonun aynı süzgeç ve yinelemelerle yumuşatılmışı (LiDAR etkisini ölçmek için)
  pgt  final PG'nin aynısı, 1/Z (ters derinlik) üzerinde
  pgf  fark PG'si: LiDAR ile stereonun ters derinlik farkı (yalnız LiDAR piksellerinde bilinir) halka aralığına uygun
       bantla yayılır (normalize evrişim + PG yinelemesi), stereoya eklenir"""
import os
import sys

KOK = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, f"{KOK}/scripts/pg_harness")
sys.path.insert(0, f"{KOK}/scripts/kitti")
import pg_harness as h  # noqa: E402
import k_ortak as ko  # noqa: E402
import k_derinlik as kd  # noqa: E402
import cv2  # noqa: E402
import numpy as np  # noqa: E402
from types import SimpleNamespace  # noqa: E402

xp, pgm = h.xp, h.pgm


def cekirdek(shape, sv, su):
    """Uzayda std'si (sv, su) piksel olan Gauss süzgecinin frekans maskesi (rfft2)."""
    fv = xp.fft.fftfreq(shape[0])[:, None]
    fu = xp.fft.rfftfreq(shape[1])[None]
    return xp.exp(-2 * np.pi ** 2 * ((fv * sv) ** 2 + (fu * su) ** 2)).astype(xp.float32)


class Suz:
    def __init__(self, H, W, sv, su):
        self.p = (int(3 * sv) + 1, int(3 * su) + 1)
        self.HW = (H, W)
        self.s = (H + 2 * self.p[0], W + 2 * self.p[1])
        self.m = cekirdek(self.s, sv, su)

    def __call__(self, x):
        y = xp.pad(x, ((self.p[0],) * 2, (self.p[1],) * 2), mode="reflect")
        y = xp.fft.irfft2(xp.fft.rfft2(y) * self.m, s=self.s)
        return y[self.p[0]:self.p[0] + self.HW[0], self.p[1]:self.p[1] + self.HW[1]].astype(xp.float32)


class PG:
    def __init__(self, D, poz=None):
        self.D = D
        k = D.kal
        self.kal, self.H, self.W, self.K = k, k["H"], k["W"], k["K"]
        self.Rc, self.tc = k["T_cam2_velo"][:3, :3], k["T_cam2_velo"][:3, 3]
        K = self.K
        self.CI = SimpleNamespace(k=[K[0, 0], 0.0, K[0, 2], 0.0, K[1, 1], K[1, 2], 0.0, 0.0, 1.0])
        self.TX = (xp.asarray(self.Rc.astype(np.float32)), xp.asarray(self.tc.astype(np.float32)))
        self.fB = k["fx"] * k["taban"]
        self.poz = poz or ko.PozTablosu.tum(f"{ko.CIKTI}/ekf/{D.dizi}.tum", T_ek=np.linalg.inv(k["T_velo_imu"]))
        self.sz = {}

    def kare(self, i):
        D = self.D
        p4 = np.fromfile(f"{D.kok}/velodyne_points/data/{D.bas + i:010d}.bin", np.float32).reshape(-1, 4)
        p = p4[:, :3].astype(np.float64)
        r = ko.halkalar(p)
        if r is None:
            return None
        tn = ko.nokta_zamani(p, D.t_bas[i], D.t_son[i])
        L = ko.sensore(ko.dunyaya(p, tn, self.poz), self.poz, D.t_tetik[i])
        return p4, p, r, tn, L

    def stereo(self, i):
        a, b = (cv2.cvtColor(cv2.imread(self.D.goruntu_yolu(i, k), cv2.IMREAD_COLOR), cv2.COLOR_BGR2GRAY) for k in ("02", "03"))
        d = kd.SGBM.compute(a, b).astype(np.float32) / 16.0
        return np.where(d > 0, self.fB / np.maximum(d, 1e-6), np.nan).astype(np.float32)

    def lidar(self, L16):
        """16 kanalın (tetik zamanındaki velo çerçevesi) cam2 derinlik görüntüsü; düğümün açı kapısı, en yakın kazanır."""
        q = L16[kd.kapi(L16)].astype(np.float32)
        return kd.izdusum(xp.asarray(q), self.CI, (self.H, self.W), self.TX)

    def pg(self, S, V, **ek):
        """ek: kd.PG_AYAR'ın yerine geçen ayarlar. zed_agirlik=0: kamera yalnız başlangıç görüntüsünde, yinelemelerde yalnız LiDAR geri konur."""
        Sx = xp.asarray(S)
        return h.pg_calistir(Sx.copy(), pgm.zed_preproc(Sx.copy(), h.ZED_MAX), V.copy(), "B", "lidar", **{**kd.PG_AYAR, **ek})[0]

    def pgt(self, S, V):
        x = 1.0 / xp.asarray(S)
        z = 1.0 / h.pg_calistir(x.copy(), x.copy(), 1.0 / V, "B", "lidar", **kd.PG_AYAR)[0]
        return np.where(z > 0, z, np.nan)

    def suz(self, S, V):
        Sx = xp.asarray(S)
        t, b, l, r = pgm.lidar_crop(V, h.KIRP_720P)
        s = Sx[t:self.H - b, l:self.W - r]
        ilk = pgm.nearest_fill(s)
        x = xp.where(xp.isfinite(s), s, ilk)
        y = pgm.pg(x.copy(), xp.full_like(s, xp.nan), pgm.LPFCache(), "gaussian", h.NCUT, h.BUTTER, kd.PG_AYAR["iterasyon"], h.Log(),
                   final_force=True, pad=32, gecerli=xp.isfinite(s), zed_olcum=s, zed_agirlik=kd.PG_AYAR["zed_agirlik"])
        o = Sx.copy()
        o[t:self.H - b, l:self.W - r] = xp.where(xp.isfinite(s), y, xp.nan)
        return h.np_(o)

    def pgf(self, S, V, sv=9.0, su=5.0, n=0, ayk=3.0, taban=0.02, stereo_suz=0.0):
        """Ters derinlikte fark: e = 1/V − 1/S (LiDAR piksellerinde, |e| fB < ayk px). c = G(w e)/G(w) (sv, su piksel);
        n > 0 ise aynı bantla PG yinelemesi (bilinen farklar her adımda geri konur). D = 1/S + c."""
        x = 1.0 / xp.asarray(S)
        if stereo_suz > 0:                                       # stereonun kendi gürültüsü için küçük, maskeli yumuşatma
            g = self.sz.setdefault(("s", stereo_suz), Suz(self.H, self.W, stereo_suz, stereo_suz))
            w0 = xp.isfinite(x).astype(xp.float32)
            x = xp.where(w0 > 0, g(xp.where(w0 > 0, x, 0)) / xp.maximum(g(w0), 1e-3), xp.nan)
        e = 1.0 / V - x
        w = (xp.isfinite(e) & (xp.abs(e) * self.fB < ayk))
        e = xp.where(w, e, 0).astype(xp.float32)
        g = self.sz.setdefault((sv, su), Suz(self.H, self.W, sv, su))
        pay = g(w.astype(xp.float32))
        c = g(e) / xp.maximum(pay, 1e-6)
        for _ in range(n):
            c = g(xp.where(w, e, c))
        z = 1.0 / (x + c)
        z = xp.where((z > 0) & (pay > taban * 0.01), z, xp.nan)
        z = xp.where(xp.isfinite(V), V, z)                      # LiDAR pikseli aynen
        return h.np_(z)

    def piksel(self, X):
        P = X @ self.Rc.T + self.tc
        with np.errstate(divide="ignore", invalid="ignore"):
            u = np.round(P[:, 0] * self.K[0, 0] / P[:, 2] + self.K[0, 2])
            v = np.round(P[:, 1] * self.K[1, 1] / P[:, 2] + self.K[1, 2])
        ic = (P[:, 2] > 0) & (u >= 0) & (u < self.W) & (v >= 0) & (v < self.H)
        return np.where(ic, u, 0).astype(int), np.where(ic, v, 0).astype(int), ic

    def menzil(self, Z, u, v, d):
        """Orijinden d yönündeki ışının, (u, v) pikselindeki Z derinliğine denk uzaklığı (zbag.pg_kare ile aynı)."""
        z = Z[v, u].astype(np.float64)
        with np.errstate(divide="ignore", invalid="ignore"):
            s = (z - self.tc[2]) / (d @ self.Rc[2])
        return np.where(np.isfinite(s) & (s > 0) & (z > 0), s, np.nan)


def halka_iz(L16, r16, n=2008):
    """Gerçek 16 halkanın azimut ızgarasında en yakın noktası: (16, n) indis (-1 yok), 0 = en üst halka."""
    az = ko.azimut(L16)
    s = np.floor((az + 180.0) * n / 360.0).astype(int) % n
    out = np.full((16, n), -1, np.int64)
    m = np.linalg.norm(L16, axis=1)
    o = np.argsort(-m, kind="stable")                           # en yakın sona yazılır
    out[r16[o] // 4, s[o]] = o
    for kay in (1, -1, 2, -2):                                  # tek tük boş hücre: komşu sütun
        bos = out < 0
        out[bos] = np.roll(out, kay, axis=1)[bos]
    return out


def ara_deger(L16, iz, d, o_z, rr, az):
    """Işın (köken (0, 0, o_z), yön d, halka rr) ile üst / alt gerçek halkanın aynı azimuttaki noktalarını birleştiren
    doğru parçasının kesişimi (ışının düşey düzleminde). Dönüş: uzaklık (ışın parametresi t), gec, üst / alt nokta indisleri."""
    n = iz.shape[1]
    s = np.floor((az + 180.0) * n / 360.0).astype(int) % n
    ku, kl = rr // 4, rr // 4 + 1
    var = kl < 16
    iu = np.where(var, iz[np.minimum(ku, 15), s], -1)
    il = np.where(var, iz[np.minimum(kl, 15), s], -1)
    gec = (iu >= 0) & (il >= 0)
    Pu, Pl = L16[np.maximum(iu, 0)], L16[np.maximum(il, 0)]
    ru, zu, rl, zl = np.hypot(Pu[:, 0], Pu[:, 1]), Pu[:, 2], np.hypot(Pl[:, 0], Pl[:, 1]), Pl[:, 2]
    ch, sh = np.hypot(d[:, 0], d[:, 1]), d[:, 2]
    # (ch t, o_z + sh t) = (ru, zu) + a (rl − ru, zl − zu)
    A, B = rl - ru, zl - zu
    pay = ch * B - sh * A
    with np.errstate(divide="ignore", invalid="ignore"):
        t = (ru * B - (zu - o_z) * A) / pay
        a = np.where(np.abs(A) > np.abs(B), (ch * t - ru) / A, (o_z + sh * t - zu) / B)
    ok = gec & np.isfinite(t) & (t > 0) & (a > -0.05) & (a < 1.05)
    return np.where(ok, t, np.nan), ok, iu, il
