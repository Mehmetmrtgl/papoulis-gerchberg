#!/usr/bin/env python3
"""Sunum şekilleri için kare çıkarımı (çevrimdışı, PG harness'ı; odometri yok). Container'da, GPU ile (HARNESS_GPU=1, PG çıktısı
canlı düğümle bit bit aynı).

faz1.py'nin kare döngüsü kullanılır (faz1.kare_isle yerine buradaki işlev; faz1.py değişmez): istenen her t için kaydın
[t, t+1) aralığındaki ilk ZED karesi (Aşama 1'in kare kuralı; t kayıt başından saniye). Kaydedilenler (karede bir npz):
  rgb (sol renkli görüntü), zed (ham ZED derinliği), lid1 / lid10 / lid10s (LiDAR izdüşümü: LU = 1 sınırsız, LU = 10 canlı nokta
  sınırı = bugünkü hat, LU = 10 sınırsız = LU_MAX_NOKTA), pg_def (bugünkü varsayılan PG: V0, LU = 10 canlı), pg_m10 (aynısı, yalnız
  maskeli süzgeç: PG_LPF_MASKELI), pg_son (Aşama 1'in son
  değişkeni: maskeli süzgeç + PG_ZED_AGIRLIK 0.25 + 5 yineleme, LU = 1 sınırsız), d_bos (ZED-geçerli pikselin en yakın ZED-geçersiz
  piksele uzaklığı, px), ORB noktaları (RTAB-Map ayarları; maske = PG varsayılanın / PG son değişkenin / ZED'in yayını),
  LU noktaları görüntüde (LU = 1 ve LU = 10 sınırsız; taramanın yaşı ile).
Kullanım (container, scripts/pg_harness içinde):
  HARNESS_GPU=1 python3 /app/scripts/sunum/kareler.py --t 699 791 1151 1277 525 --cikti /app/results/sunum/veri
"""
import argparse
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "pg_harness"))
import faz1  # noqa: E402  (pg_harness'ı yükler)

h, xp = faz1.h, faz1.xp
cv2 = h.cv2
_SON = {}
_gri_asil = h.gri


def _gri(m):
    k = {"bgra8": 4, "bgr8": 3, "rgba8": 4, "rgb8": 3}[m.encoding]
    im = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:, :m.width * k].reshape(m.height, m.width, k)
    donus = {"bgra8": cv2.COLOR_BGRA2RGB, "bgr8": cv2.COLOR_BGR2RGB, "rgba8": cv2.COLOR_RGBA2RGB}
    _SON["rgb"] = cv2.cvtColor(im, donus[m.encoding]) if m.encoding in donus else im.copy()
    _SON["damga"] = m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec
    return _gri_asil(m)


h.gri = _gri


def izdusum_liste(pts, k=None):
    """Noktaların görüntüdeki pikselleri (pg.cart_pts_to_depth_image ile aynı izdüşüm; z-tampon yok)."""
    R, t = h.T_CAM_LIDAR
    c = pts @ R.T + t
    with np.errstate(all="ignore"):
        u = np.round(c[:, 0] * faz1.FX / c[:, 2] + faz1.CX).astype(np.int32)
        v = np.round(c[:, 1] * faz1.FY / c[:, 2] + faz1.CY).astype(np.int32)
    ok = (c[:, 2] > 0) & (u >= 0) & (u < faz1.HW[1]) & (v >= 0) & (v < faz1.HW[0])
    out = dict(u=u[ok].astype(np.int16), v=v[ok].astype(np.int16), z=c[ok, 2].astype(np.float32))
    if k is not None:
        out["k"] = k[ok].astype(np.int8)
    return out


def kare_isle(no, s, zed_raw, g, tarama, lu_c, lu_s, odom_c, odom_s, girdiler, varyantlar, F):
    F.append(dict(kare=no, t=s))
    if _SON.get("bitti"):
        return []
    zed_raw_x = xp.asarray(zed_raw)
    zed_pre = faz1.pgm.zed_preproc(zed_raw_x, h.ZED_MAX)
    gri_x = xp.asarray(g, dtype=xp.float32) / 255.0
    zv = np.isfinite(zed_raw) & (zed_raw > 0)
    d_bos = h.np_(faz1.ndix.distance_transform_edt(xp.asarray(zv))).astype(np.float32)
    lid = {}
    for gi in ("H1s", "H10", "H10s"):
        H, lu_ad = faz1.GIRDI_TANIM[gi]
        pts, _, _ = (lu_c if lu_ad == "canli" else lu_s).bulut(H)
        lid[gi] = h.lidar_goruntu(pts, faz1.CI, faz1.HW, "B")
    pg_def, _, _, _ = faz1.pg_kos(zed_raw_x, zed_pre, lid["H10"], gri_x, faz1.varyant_coz("V0"))
    pg_son, _, _, _ = faz1.pg_kos(zed_raw_x, zed_pre, lid["H1s"], gri_x, faz1.varyant_coz("M_a25_i5"))
    pg_m10, _, _, _ = faz1.pg_kos(zed_raw_x, zed_pre, lid["H10"], gri_x, faz1.varyant_coz("M"))
    pg_def, pg_son, pg_m10 = (h.np_(x).astype(np.float32) for x in (pg_def, pg_son, pg_m10))
    out = dict(t=np.float64(s), damga=np.float64(_SON["damga"]), fx=faz1.FX, fy=faz1.FY, cx=faz1.CX, cy=faz1.CY,
               rgb=_SON["rgb"], gri=g, zed=zed_raw.astype(np.float32), lid1=h.np_(lid["H1s"]).astype(np.float32),
               lid10=h.np_(lid["H10"]).astype(np.float32), lid10s=h.np_(lid["H10s"]).astype(np.float32), pg_def=pg_def,
               pg_son=pg_son, pg_m10=pg_m10, d_bos=d_bos.astype(np.float16), p_canli=np.int32(lu_c.P or 0))
    for ad, D in (("def", pg_def), ("son", pg_son), ("zed", zed_raw)):
        x, y, o = h.orb(g, D)
        out[f"kp_{ad}_x"], out[f"kp_{ad}_y"], out[f"kp_{ad}_okt"] = x.astype(np.float32), y.astype(np.float32), o
    for ad, (lu, H) in (("lu1", (lu_s, 1)), ("lu10s", (lu_s, 10)), ("lu10", (lu_c, 10))):
        pts, _, k = lu.bulut(H)
        for a, b in izdusum_liste(pts, k).items():
            out[f"{ad}_{a}"] = b
    np.savez_compressed(_SON["cikti"], **out)
    print(f"kaydedildi: {_SON['cikti']} (t = {s:.3f} s, damga {_SON['damga']:.3f})", flush=True)
    _SON["bitti"] = True
    return []


faz1.kare_isle = kare_isle


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--t", type=int, nargs="+", required=True)
    p.add_argument("--cikti", required=True)
    a = p.parse_args()
    os.makedirs(a.cikti, exist_ok=True)
    for t in a.t:
        _SON.clear()
        _SON["cikti"] = os.path.join(a.cikti, f"kare_{t:04d}.npz")
        sys.argv = ["faz1", os.path.join("/tmp", f"sunum_kare_{t}.npz"), "--varyant", "V0", "--girdi", "H1s",
                    "--bas", str(t), "--son", str(t + 1), "--adim", "1"]
        faz1.main()


if __name__ == "__main__":
    main()
