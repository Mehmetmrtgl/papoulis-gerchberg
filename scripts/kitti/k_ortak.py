"""KITTI kanal deneyi: ortak okuma ve geometri (ham sürüşler, odometri GT'si, kalibrasyon, halkalar, nokta zamanları).

Veri (ana makine yolu; container'da aynı yollar /dataset/kitti ve /kitti altında, bkz. kok()):
  - ham eşzamanlı sürüşler: /dataset/kitti/raw/<tarih>/<sürüş>_sync/{image_02,image_03,velodyne_points,oxts}
    (velodyne hareket düzeltmesiz, görüntüler düzeltilmiş renkli), tarih başına calib_*.txt;
  - odometri GT'si ve devkit: /home/mehmet/veri/kitti/odometry/{dataset/poses,dataset/sequences,devkit}.
Eşleme devkit readme.txt'den; k_dogrula.py ile doğrulandı (10 dizi, 03'ün ham sürüşü yok).

Çerçeveler: velo (x ileri, y sol, z yukarı), imu (OXTS; x ileri, y sol, z yukarı), cam0 / cam2 (düzeltilmiş; x sağ,
y aşağı, z ileri). GT pozları cam0'ın ilk kareye göre pozu; T_w_velo(i) = Tr⁻¹ · P_i · Tr (dünya = ilk karenin velo'su).

Halkalar (halkalar()): KITTI taramasında halka alanı yok. Noktalar dosyada halka halka saklı; her halka ön-solda
(azimut ≈ 0⁺) başlar, azimut artarak döner ve ön-sağda (≈ 0⁻) biter. Halka sınırı: 4. çeyrekten (x > 0, y < 0) 1.
çeyreğe (x > 0, y ≥ 0) geçiş. Sonra her parçanın ortanca yükselme açısı sıralanır: 64 parça ve kesin azalan sıra
(0 = en üst) değilse tarama reddedilir. Yalnız yükselme açısıyla (en yakın halka merkezi) atama, lazerlerin dikey
kaçıklığı yüzünden yakın noktalarda karışır: k_halka.py ikisini karşılaştırır.

Nokta zamanı (nokta_zamani()): velodyne_points/timestamps_start / _end taramanın başı ve sonu (~104 ms),
timestamps.txt kamera tetiği = tam orta (k_halka.py: oran 0.5000). Tarama arkada (azimut ±180°) başlar, saat yönünde
(yukarıdan bakınca; azimut azalarak) döner, önde (0°) tetik, arkada biter: f = ((180° − azimut) mod 360°) / 360°,
t = t_bas + f · (t_son − t_bas). Yön k_halka.py'de ardışık taramaların artığıyla sınandı.
"""
import datetime as dt
import os

import numpy as np

HAM = "/dataset/kitti/raw"
OD = "/home/mehmet/veri/kitti/odometry"
CIKTI = "/home/mehmet/veri/kitti"
if os.path.isdir("/kitti") and not os.path.isdir(CIKTI):       # container
    OD, CIKTI = "/kitti/odometry", "/kitti"

# devkit readme.txt (k_dogrula.py ile doğrulandı): dizi -> (sürüş, başlangıç, bitiş karesi)
ESLEME = {
    "00": ("2011_10_03_drive_0027", 0, 4540), "01": ("2011_10_03_drive_0042", 0, 1100),
    "02": ("2011_10_03_drive_0034", 0, 4660), "04": ("2011_09_30_drive_0016", 0, 270),
    "05": ("2011_09_30_drive_0018", 0, 2760), "06": ("2011_09_30_drive_0020", 0, 1100),
    "07": ("2011_09_30_drive_0027", 0, 1100), "08": ("2011_09_30_drive_0028", 1100, 5170),
    "09": ("2011_09_30_drive_0033", 0, 1590), "10": ("2011_09_30_drive_0034", 0, 1200),
}

# Halka kümeleri (halka 0 = en üst). Saklanan (değerlendirme) halkaları r % 8 == 7: hiçbir girdiye girmez.
# 16 = r % 4 == 0, 32 = r % 2 == 0, "64" = saklanmayan 56 halka; 16 ⊂ 32 ⊂ 56, hiçbiri saklananı içermez.
def halka_kumesi(ad):
    r = np.arange(64)
    return {"16": r % 4 == 0, "32": r % 2 == 0, "64": r % 8 != 7, "sakli": r % 8 == 7}[ad]


def kok(dizi):
    s = ESLEME[dizi][0]
    return f"{HAM}/{s[:10]}/{s}_sync"


def ham_no(dizi, i):
    return ESLEME[dizi][1] + i


def n_kare(dizi):
    s, b, e = ESLEME[dizi]
    return e - b + 1


def damga_oku(yol):
    """KITTI zaman damgası dosyası -> gün içi saniye (float64). Sürüş tek günde."""
    out = []
    for s in open(yol):
        s = s.strip()
        if not s:
            continue
        _, saat = s.split(" ")
        h, m, sn = saat.split(":")
        out.append(int(h) * 3600 + int(m) * 60 + float(sn))
    return np.array(out)


class Dizi:
    """Bir odometri dizisinin ham verisi; kare i = odometri karesi (ham kare = başlangıç + i)."""

    def __init__(self, dizi):
        self.dizi = dizi
        self.kok = kok(dizi)
        self.surus, self.bas, self.bit = ESLEME[dizi]
        self.n = self.bit - self.bas + 1
        sl = slice(self.bas, self.bit + 1)
        v = f"{self.kok}/velodyne_points"
        self.t_bas = damga_oku(f"{v}/timestamps_start.txt")[sl]
        self.t_son = damga_oku(f"{v}/timestamps_end.txt")[sl]
        self.t_tetik = damga_oku(f"{v}/timestamps.txt")[sl]
        self.t_kam = damga_oku(f"{self.kok}/image_02/timestamps.txt")[sl]
        self.t_oxts = damga_oku(f"{self.kok}/oxts/timestamps.txt")[sl]
        self.kal = kalibrasyon(dizi)

    def velo(self, i):
        p = np.fromfile(f"{self.kok}/velodyne_points/data/{self.bas + i:010d}.bin", np.float32).reshape(-1, 4)
        return p[:, :3].astype(np.float64)

    def goruntu_yolu(self, i, kam="02"):
        return f"{self.kok}/image_{kam}/data/{self.bas + i:010d}.png"

    def oxts(self):
        """(n, 30): lat lon alt roll pitch yaw vn ve vf vl vu ax ay az af al au wx wy wz wf wl wu posacc velacc navstat
        numsats posmode velmode orimode (devkit dataformat.txt)."""
        return np.array([np.loadtxt(f"{self.kok}/oxts/data/{self.bas + i:010d}.txt") for i in range(self.n)])

    def gt(self):
        """(n, 4, 4) T_w_velo, dünya = ilk karenin velo çerçevesi; zaman = kamera tetiği (t_tetik)."""
        P = np.loadtxt(f"{OD}/dataset/poses/{self.dizi}.txt").reshape(-1, 3, 4)
        T = np.tile(np.eye(4), (len(P), 1, 1))
        T[:, :3] = P
        Tr = self.kal["T_cam0_velo"]
        return np.linalg.inv(Tr) @ T @ Tr


def _oku(yol):
    d = {}
    for s in open(yol):
        if ":" in s:
            k, v = s.split(":", 1)
            try:
                d[k.strip()] = np.array([float(x) for x in v.split()])
            except ValueError:
                pass
    return d


def T4(R, t):
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = t
    return T


def kalibrasyon(dizi):
    """Ham sürüşün tarih kalibrasyonu. T_a_b: b'deki noktayı a'ya taşır."""
    tarih = ESLEME[dizi][0][:10]
    cc = _oku(f"{HAM}/{tarih}/calib_cam_to_cam.txt")
    vc = _oku(f"{HAM}/{tarih}/calib_velo_to_cam.txt")
    iv = _oku(f"{HAM}/{tarih}/calib_imu_to_velo.txt")
    R0 = T4(cc["R_rect_00"].reshape(3, 3), np.zeros(3))
    T_cam0_velo = R0 @ T4(vc["R"].reshape(3, 3), vc["T"])      # düzeltilmiş cam0 (odometri calib.txt Tr'si)
    P2, P3 = cc["P_rect_02"].reshape(3, 4), cc["P_rect_03"].reshape(3, 4)
    K = P2[:, :3]
    t2 = np.linalg.solve(K, P2[:, 3])                          # düzeltilmiş cam2 = cam0 + t2
    t3 = np.linalg.solve(P3[:, :3], P3[:, 3])
    T_cam2_velo = T4(np.eye(3), t2) @ T_cam0_velo
    T_velo_imu = T4(iv["R"].reshape(3, 3), iv["T"])
    W, H = (int(x) for x in cc["S_rect_02"])
    return dict(K=K, P2=P2, P3=P3, taban=float(t2[0] - t3[0]), fx=float(K[0, 0]), W=W, H=H,
                T_cam0_velo=T_cam0_velo, T_cam2_velo=T_cam2_velo, T_velo_imu=T_velo_imu,
                T_cam2_cam0=T4(np.eye(3), t2))


def azimut(p):
    return np.degrees(np.arctan2(p[:, 1], p[:, 0]))


def yukselme(p):
    return np.degrees(np.arctan2(p[:, 2], np.hypot(p[:, 0], p[:, 1])))


# Lazer başına dikey kaçıklık modeli: yükselme (merkezden, °) ≈ θ_k + c_k / uzaklık (m). k_halka.py, tarama sırasından gelen
# halkalarla her dizide ayrı oturtur; bu değerler bütün taramaları geçen dokuz dizinin ortancası (c üst blokta ~11.2–12 °·m,
# alt blokta ~6–7 °·m: ~0.21 / ~0.12 m kaçıklık). Ayrı tutulan taramalarda bu modelle atama tarama sırasıyla %100 uyuşuyor.
KACIK_THETA = np.array([1.937, 1.574, 1.305, 0.871, 0.579, 0.180, -0.089, -0.452, -0.803, -1.201, -1.494, -1.833, -2.208, -2.547, -2.874, -3.236, -3.540, -3.936, -4.216, -4.588, -4.914, -5.251, -5.611, -5.959, -6.329, -6.676, -6.999, -7.288, -7.679, -8.058, -8.311, -8.712, -9.026, -9.574, -10.063, -10.471, -10.957, -11.599, -12.115, -12.562, -13.041, -13.485, -14.049, -14.598, -15.189, -15.657, -16.177, -16.554, -17.187, -17.731, -18.324, -18.797, -19.321, -19.737, -20.223, -20.788, -21.319, -21.936, -22.438, -22.857, -23.323, -23.971, -24.507, -25.000])
KACIK_C = np.array([11.98, 11.95, 11.93, 11.90, 11.88, 11.85, 11.83, 11.81, 11.78, 11.75, 11.73, 11.71, 11.68, 11.66, 11.63, 11.61, 11.59, 11.56, 11.54, 11.51, 11.49, 11.46, 11.44, 11.41, 11.38, 11.36, 11.34, 11.31, 11.29, 11.26, 11.24, 11.21, 7.12, 7.09, 7.06, 7.03, 7.00, 6.96, 6.92, 6.89, 6.86, 6.83, 6.80, 6.76, 6.72, 6.69, 6.66, 6.63, 6.59, 6.55, 6.51, 6.48, 6.44, 6.41, 6.38, 6.34, 6.30, 6.25, 6.22, 6.19, 6.16, 6.10, 6.07, 6.03])


def halkalar(p):
    """Tarama sırasından halka no (0 = en üst … 63); denetimden geçmezse None.
    Denetim: tam 64 parça ve parçaların kaçıklıkla düzeltilmiş (yükselme − c_k / uzaklık) ortanca yükselmeleri kesin azalan.
    Düzeltmesiz ortanca, yakın nesne gören alt halkada üstteki halkanın üstüne çıkabiliyor (07'de 1101 taramadan 21'i)."""
    x, y = p[:, 0], p[:, 1]
    q4 = (x > 0) & (y < 0)
    q1 = (x > 0) & (y >= 0)
    sinir = np.where(q4[:-1] & q1[1:])[0] + 1
    r = np.zeros(len(p), np.int64)
    r[sinir] = 1
    r = np.cumsum(r)
    if r[-1] != 63:
        return None
    el = yukselme(p) - KACIK_C[r] / np.maximum(np.linalg.norm(p[:, :3], axis=1), 0.5)
    med = np.array([np.median(el[r == k]) for k in range(64)])
    if not np.all(np.diff(med) < 0):
        return None
    return r


def nokta_zamani(p, t_bas, t_son):
    """Saat yönünde dönüş, arkada başlayan tarama (modül açıklaması)."""
    f = np.mod(180.0 - azimut(p), 360.0) / 360.0
    return t_bas + f * (t_son - t_bas)


# --- pozlar -------------------------------------------------------------------------------------------------------
def quat_matris(q):
    q = q / np.linalg.norm(q, axis=1, keepdims=True)
    x, y, z, w = q[:, 0], q[:, 1], q[:, 2], q[:, 3]
    R = np.empty((len(q), 3, 3))
    R[:, 0, 0] = 1 - 2 * (y * y + z * z)
    R[:, 0, 1] = 2 * (x * y - z * w)
    R[:, 0, 2] = 2 * (x * z + y * w)
    R[:, 1, 0] = 2 * (x * y + z * w)
    R[:, 1, 1] = 1 - 2 * (x * x + z * z)
    R[:, 1, 2] = 2 * (y * z - x * w)
    R[:, 2, 0] = 2 * (x * z - y * w)
    R[:, 2, 1] = 2 * (y * z + x * w)
    R[:, 2, 2] = 1 - 2 * (x * x + y * y)
    return R


def matris_quat(R):
    """(N, 3, 3) -> (N, 4) xyzw."""
    R = np.asarray(R)
    q = np.empty((len(R), 4))
    for k, M in enumerate(R):
        tr = np.trace(M)
        if tr > 0:
            s = np.sqrt(tr + 1.0) * 2
            q[k] = [(M[2, 1] - M[1, 2]) / s, (M[0, 2] - M[2, 0]) / s, (M[1, 0] - M[0, 1]) / s, 0.25 * s]
        else:
            i = int(np.argmax(np.diag(M)))
            j, l = (i + 1) % 3, (i + 2) % 3
            s = np.sqrt(1.0 + M[i, i] - M[j, j] - M[l, l]) * 2
            v = np.zeros(4)
            v[i] = 0.25 * s
            v[j] = (M[j, i] + M[i, j]) / s
            v[l] = (M[l, i] + M[i, l]) / s
            v[3] = (M[l, j] - M[j, l]) / s
            q[k] = v
    return q


class PozTablosu:
    """Zamanda ara değerli poz: konum doğrusal, dönme normalize doğrusal (ideal_lidar.PozTablosu'nun aynısı).
    T_ek verilirse her poz sağdan onunla çarpılır (ör. T_w_imu · T_imu_velo = T_w_velo)."""

    def __init__(self, t, p, q, T_ek=None):
        q = np.array(q, dtype=np.float64)
        for i in range(1, len(q)):
            if np.dot(q[i], q[i - 1]) < 0:
                q[i] = -q[i]
        self.t, self.p, self.q = np.asarray(t, np.float64), np.asarray(p, np.float64), q
        self.T_ek = T_ek

    @classmethod
    def tum(cls, yol, T_ek=None):
        d = np.loadtxt(yol)
        d = d[np.argsort(d[:, 0], kind="stable")]
        return cls(d[:, 0], d[:, 1:4], d[:, 4:8], T_ek)

    @classmethod
    def matrislerden(cls, t, T, T_ek=None):
        return cls(t, T[:, :3, 3], matris_quat(T[:, :3, :3]), T_ek)

    def kapsar(self, t):
        return (np.asarray(t) >= self.t[0]) & (np.asarray(t) <= self.t[-1])

    def poz(self, t):
        t = np.atleast_1d(np.asarray(t, dtype=np.float64))
        i = np.clip(np.searchsorted(self.t, t), 1, len(self.t) - 1)
        t0, t1 = self.t[i - 1], self.t[i]
        a = ((t - t0) / np.maximum(t1 - t0, 1e-9))[:, None]
        p = (1 - a) * self.p[i - 1] + a * self.p[i]
        q = (1 - a) * self.q[i - 1] + a * self.q[i]
        R = quat_matris(q)
        if self.T_ek is not None:
            p = p + np.einsum("nij,j->ni", R, self.T_ek[:3, 3])
            R = R @ self.T_ek[:3, :3]
        return R, p


def dunyaya(xyz, t_nok, poz, kutu=0.001):
    """Her nokta kendi zamanındaki sensör pozuyla dünyaya (1 ms kutular; ideal_lidar.dunyaya gibi, kaldıraç T_ek'te)."""
    tb = np.round(t_nok / kutu) * kutu
    u, inv = np.unique(tb, return_inverse=True)
    R, p = poz.poz(u)
    return np.einsum("nij,nj->ni", R[inv], xyz) + p[inv]


def sensore(Xw, poz, t):
    R, p = poz.poz([t])
    return (Xw - p[0]) @ R[0]
