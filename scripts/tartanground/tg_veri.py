#!/usr/bin/env python3
"""TartanGround okuyucusu ve derinlik küpünden LiDAR üretimi (yalnız numpy + cv2; host'ta da container'da da çalışır).

Veri (indir.sh): <kök>/<ortam>/Data_diff/<yörünge>/*.zip; zip'ler açılmaz, üyeler doğrudan okunur.
Veriden doğrulananlar (SeasonalForestAutumn/P1000, 16 Aralık 2026):
- Kameralar 640x640, 90° görüş: fx = fy = 320, cx = cy = 319.5 (piksel merkezi tamsayıda). lcam_front/left/right/back aynı
  noktada, birbirine 90° dönük; rcam_front lcam_front'un 0.25 m sağında (pose_*.txt'lerden).
- Poz dosyaları: satır başına x y z qx qy qz qw, kamera gövdesi NED (x ileri, y sağ, z aşağı), dünya çerçevesi de NED.
- Derinlik: depth_lcam_*/NNNNNN_lcam_*_depth.png, RGBA'ya paketlenmiş float32 düzlemsel derinlik (Z, m); gökyüzü ~1e4 m.
- Hazır LiDAR (lidar/NNNNNN_lcam_front_lidar.ply): 16 halka, yükseliş −15°…+15° 2° aralık, azimut adımı 0.1°, menzil
  ≤ 100 m, lcam_front'un merkezinde; eksenler x sağ, y ileri, z yukarı. Derinlik küpünden üretilmiş: ışının düştüğü
  piksel round(319.5 + f·tan) ve oradaki derinlik; bu dosyadaki sentez() hazır taramayı noktaların ~%85'inde 1 cm içinde
  aynen veriyor (fark nesne kenarlarında; dogrula alt komutu).
Üretilen taramalar ön kameranın NED gövde çerçevesindedir (x ileri, y sağ, z aşağı).
"""
import io
import os
import sys
import zipfile

import cv2
import numpy as np

W = H = 640
F, C = 320.0, 319.5
TABAN = 0.25                       # stereo taban çizgisi (m), lcam_front -> rcam_front
YATAY = ("front", "left", "right", "back")
MENZIL = 100.0
AZ_ADIM = 0.1
R_NED_OPT = np.array([[0, 1, 0], [0, 0, 1], [1, 0, 0]], np.float32)   # optik (x sağ, y aşağı, z ileri) = R · NED


def q2R(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


# Halka desenleri (yükseliş açıları, derece). Yerli: hazır taramanınki (±15°, 2°); r8/r4 CitrusFarm'daki gibi
# her ikinci/dördüncü halka (sfitc/lidar_halka.py). r32/r64/r128: aynı ±15°'yi eşit aralıkla sıklaştırır.
# k64: KITTI'nin HDL-64E'sine benzer dağılım (üst blok +2°…−8.33°, 32 halka 1/3°; alt blok −8.83°…−24.33°, 32 halka 1/2°;
# A-LOAM scanRegistration.cpp'deki halka formülünün tersi); k32/k16/k8 her 2./4./8. halka.
_R16 = np.arange(-15.0, 15.1, 2.0)
_K64 = np.concatenate([2.0 - np.arange(32) / 3.0, -8.83 - np.arange(32) / 2.0])[::-1]
DESENLER = {
    "r4": _R16[[0, 4, 8, 12]], "r8": _R16[0::2], "r16": _R16,
    "r32": np.linspace(-15, 15, 32), "r64": np.linspace(-15, 15, 64), "r128": np.linspace(-15, 15, 128),
    "k8": _K64[0::8], "k16": _K64[0::4], "k32": _K64[0::2], "k64": _K64,
}


class Isinlar:
    """Bir desenin sabit ışınları (gövdeye göre değişmez): her ışın için hangi kameranın hangi pikseline düştüğü."""

    def __init__(self, yukselis, kam_R, az_adim=AZ_ADIM):
        el = np.radians(np.asarray(yukselis, float))[:, None]
        az = np.radians(np.arange(-180.0, 180.0, az_adim))[None, :]
        # NED gövde: x ileri, y sağ, z aşağı; azimut ileriden sağa, yükseliş yukarı pozitif
        d = np.stack([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), -np.sin(el) * np.ones_like(az)], -1)
        self.yon = d.reshape(-1, 3)
        self.halka = np.repeat(np.arange(len(yukselis)), az.shape[1])
        self.kam = np.full(len(self.yon), -1, int)
        self.v = np.zeros(len(self.yon), int)
        self.u = np.zeros(len(self.yon), int)
        self.olcek = np.zeros(len(self.yon))
        for k, c in enumerate(YATAY):
            dc = self.yon @ kam_R[c]                     # c kamerasının gövdesinde (R_c^T R_front d)
            ok = (self.kam < 0) & (dc[:, 0] > 0) & (np.abs(dc[:, 1]) <= dc[:, 0]) & (np.abs(dc[:, 2]) <= dc[:, 0])
            x = np.where(ok, dc[:, 0], 1.0)
            self.u[ok] = np.clip(np.round(C + F * dc[ok, 1] / x[ok]), 0, W - 1)
            self.v[ok] = np.clip(np.round(C + F * dc[ok, 2] / x[ok]), 0, H - 1)
            self.olcek[ok] = 1.0 / x[ok]                 # menzil = düzlemsel derinlik / cos
            self.kam[ok] = k
        assert (self.kam >= 0).all(), "küpün kapsamadığı ışın (yükseliş ±35°'yi aşıyor)"

    def tara(self, kup, menzil=MENZIL, gurultu=0.0, rng=None):
        """kup: (4, H, W) düzlemsel derinlik (YATAY sırası). Dönüş: noktalar (N x 3, NED gövde), halka numaraları."""
        r = kup[self.kam, self.v, self.u] * self.olcek
        ok = np.isfinite(r) & (r > 0) & (r <= menzil)
        r = r[ok]
        if gurultu > 0:
            r = r + rng.normal(0.0, gurultu, r.shape)
        return (self.yon[ok] * r[:, None]).astype(np.float32), self.halka[ok]


class Yorunge:
    def __init__(self, yol):
        self.yol = yol
        self._z = {}
        m = self.zip("metadata")
        self.poz = {c: np.loadtxt(io.BytesIO(m.read(f"pose_lcam_{c}.txt"))) for c in YATAY}
        self.poz_r = np.loadtxt(io.BytesIO(m.read("pose_rcam_front.txt")))
        self.n = len(self.poz["front"])
        R0 = q2R(self.poz["front"][0, 3:])
        self.kam_R = {}
        for c in YATAY:
            Rc = R0.T @ q2R(self.poz[c][0, 3:])
            Ry = np.round(Rc)
            assert np.abs(Rc - Ry).max() < 1e-3 and np.abs(self.poz[c][0, :3] - self.poz["front"][0, :3]).max() < 1e-3, c
            self.kam_R[c] = Ry
        t = R0.T @ (self.poz_r[0, :3] - self.poz["front"][0, :3])
        assert np.abs(t - [0, TABAN, 0]).max() < 1e-3, f"stereo tabanı beklenenden farklı: {t}"

    def zip(self, ad):
        if ad not in self._z:
            self._z[ad] = zipfile.ZipFile(os.path.join(self.yol, ad + ".zip"))
        return self._z[ad]

    def _png(self, ad, uye, bayrak):
        return cv2.imdecode(np.frombuffer(self.zip(ad).read(uye), np.uint8), bayrak)

    def derinlik(self, c, i):
        a = self._png(f"depth_lcam_{c}", f"depth_lcam_{c}/{i:06d}_lcam_{c}_depth.png", cv2.IMREAD_UNCHANGED)
        return a.view("<f4")[..., 0]

    def kup(self, i):
        return np.stack([self.derinlik(c, i) for c in YATAY])

    def gri(self, kamera, i):
        """kamera: lcam_front | rcam_front."""
        return self._png(f"image_{kamera}", f"image_{kamera}/{i:06d}_{kamera}.png", cv2.IMREAD_GRAYSCALE)

    def hazir_lidar(self, i):
        """Hazır 16 halkalı tarama, NED gövde çerçevesine çevrilmiş."""
        b = self.zip("lidar").read(f"lidar/{i:06d}_lcam_front_lidar.ply")
        h = b.find(b"end_header\n")
        bas = b[:h].decode()
        assert "property float x" in bas and "binary_little_endian" in bas and bas.count("property") == 3, bas
        n = int(bas.split("element vertex")[1].split()[0])
        p = np.frombuffer(b[h + 11:h + 11 + 12 * n], "<f4").reshape(n, 3)
        return np.stack([p[:, 1], p[:, 0], -p[:, 2]], 1)      # (x sağ, y ileri, z yukarı) -> NED

    def T(self, i):
        """lcam_front gövdesinden dünyaya: (R, t)."""
        p = self.poz["front"][i]
        return q2R(p[3:]), p[:3]


def dogrula(yol, adim=50):
    """Sentezlenen r16 ile hazır taramayı ışın ışın karşılaştırır."""
    y = Yorunge(yol)
    ir = Isinlar(DESENLER["r16"], y.kam_R)
    na = int(round(360 / AZ_ADIM))
    farklar, sayi = [], []
    for i in range(0, y.n, adim):
        kup = y.kup(i)
        r = kup[ir.kam, ir.v, ir.u] * ir.olcek
        r = np.where(np.isfinite(r) & (r <= MENZIL), r, np.nan).reshape(16, na)
        p = y.hazir_lidar(i).astype(float)
        rp = np.linalg.norm(p, axis=1)
        el = np.degrees(np.arcsin(-p[:, 2] / rp))
        az = np.degrees(np.arctan2(p[:, 1], p[:, 0]))
        hi = np.round((el + 15) / 2).astype(int)
        ai = np.round((az + 180) / AZ_ADIM).astype(int) % na
        assert np.abs(el - (hi * 2 - 15)).max() < 1e-3
        rs = r[hi, ai]
        ok = np.isfinite(rs)
        farklar.append(np.abs(rs[ok] - rp[ok]))
        sayi.append((len(p), int(np.isfinite(r).sum()), int(ok.sum())))
    f = np.concatenate(farklar)
    s = np.array(sayi)
    print(f"{yol}: {len(s)} kare; hazır nokta/kare {s[:, 0].mean():.0f}, sentez {s[:, 1].mean():.0f}, eşleşen {s[:, 2].mean():.0f}")
    print(f"  |fark|: medyan {np.median(f):.4f} m, p95 {np.percentile(f, 95):.3f}, p99 {np.percentile(f, 99):.3f}; "
          f"<1 cm %{100 * np.mean(f < 0.01):.1f}, <10 cm %{100 * np.mean(f < 0.1):.1f}")


if __name__ == "__main__":
    if len(sys.argv) >= 3 and sys.argv[1] == "dogrula":
        for yol in sys.argv[2:]:
            dogrula(yol)
    else:
        print("kullanım: tg_veri.py dogrula <yörünge dizini> ...")
