#!/usr/bin/env python3
"""CitrusFarm arama (docs/lvio_arama.md, Bölüm E): VLP-16 + sabit desenli sanal halkalar -> ROS1 bag (pg_claude container'ı):
  python3 csanal.py <04|01> --kol AD [--fused onhesap.bag] [süzgeçler] [--son S]
  python3 csanal.py <04|01> --dogrulama --fused onhesap_gizli3.bag --gizli 3 [süzgeçler]   (bag yazmaz; saklı halka testi)
Sanal halkalar: VLP-16'nın komşu iki halkası arasına eşit aralıklı 3 halka (yükselme −15 + 2r + 0.5k°, k = 1..3; toplam 61 halka,
  halka no 4r + k, gerçek halkalar 4r), azimut adımı 0.2°, |azimut| < 51° (kamera kapısı, hibrit.py ile aynı). Işın kökeni LiDAR.
Uzaklık: birleşik derinlik (final PG, onhesap.bag /depth/fused; taramaya en yakın kare <= 0.1 s, hibrit.py Kareler). Işın
  t_ref = kare damgasının tarama aralığına [başlık, başlık + 0.1 s] kırpılmışı anındaki LiDAR çerçevesinde; kare anına ve
  kameraya EKF (tekerlek + Microstrain IMU, o.EKF) pozları ve T_BV kaldıracıyla (hibrit.py gibi); ışın boyunca t:
  z_cam(t) = α t + β = Z (piksel yeni noktadan, 4 kez).
Süzgeçler (varsayılan kapalı): --halka_arasi (aynı azimuttaki alt ve üst gerçek halka uzaklıkları arasında; en yakın azimut
  ≤ 0.5°), --sanal_enfazla M, --duzlem_mutlak E (üst / alt gerçek halkanın azimutça kuşatan ikişer noktasının düzlemine
  uzaklık), --zamansal tutarli (önceki 3 karenin derinliği EKF pozlarıyla; hepsinde |s_k − s| / s < 0.03).
Çıktı results/lvio/citrus_arama/bag/<dizi>/<kol>/hibrit15.bag (+ temel.bag, imu.bag bağlantıları; ckos.sh kol S:61 bu adı
  okur), kayıt results/lvio/citrus_arama/bag/<dizi>/kayit_<kol>.json.
Bulut: gerçek VLP-16 noktaları (ham konum, time, intensity; halka 4r) + sanal (intensity 0 ya da --sanal_isaret ile −1000,
  time = t_ref − başlık); zamana göre kararlı sıralı; başlık ve bag zamanı ham taramanınki. Konu /points_sanal.
Doğrulama: saklı halkalar (halka % 4 == gizli) PG girdisinde yok (pg_onhesap.py --gizli); her saklı halka noktasının ham
  yönünde aynı yolla PG uzaklığı s, gerçek g = noktanın uzaklığı; süzgeçlerde komşu halkalar saklanmayan halkalar."""
import argparse
import json
import os
import sys
import time

import numpy as np

sys.path.insert(0, "/app/ros_ws/src/sfitc")
sys.path.insert(0, "/app/lvio/onhesap")
import hibrit as hb  # noqa: E402
import ortak as o  # noqa: E402
import sfitc.ideal_lidar as il  # noqa: E402

KUTU = [("0-10", 0, 10), ("10-20", 10, 20), ("20-40", 20, 40), ("40+", 40, 1e9), ("tum", 0, 1e9)]
KEN = np.logspace(-5, 1, 601)


class Dogrulama:
    def __init__(self):
        self.v = {k[0]: np.zeros(5 + len(KEN) + 1) for k in KUTU}

    def ekle(self, s, g):
        e = s - g
        for ad, lo, hi in KUTU:
            m = (g >= lo) & (g < hi)
            if m.any():
                v = self.v[ad]
                v[0] += m.sum(); v[1] += np.abs(e[m]).sum(); v[2] += e[m].sum(); v[3] += (np.abs(e[m]) > 1).sum()
                v[4] += (np.abs(e[m]) / g[m]).sum()
                v[5:] += np.bincount(np.searchsorted(KEN, np.abs(e[m]) / g[m]), minlength=len(KEN) + 1)

    def ozet(self):
        out = {}
        for ad, v in self.v.items():
            n = v[0]
            if not n:
                out[ad] = dict(n=0)
                continue
            k = int(np.searchsorted(np.cumsum(v[5:]), n / 2))
            out[ad] = dict(n=int(n), ortanca_bagil=float(KEN[min(k, len(KEN) - 1)]), ortalama_abs_m=float(v[1] / n),
                           isaretli_m=float(v[2] / n), pay_abs_gt_1m=float(v[3] / n), ortalama_bagil=float(v[4] / n))
        return out


def isin_derinlik(d, R_ref, p_ref, R_s, p_s, T_cv, K, PG, dongu=4):
    """LiDAR(t_ref) çerçevesindeki birim ışınlar d (n, 3) boyunca t (PG derinliğinden); geçersizde nan."""
    M = R_s.T @ R_ref
    c = R_s.T @ (R_ref @ hb.T_BV + p_ref - p_s) - hb.T_BV
    Rcv, tcv = T_cv[:3, :3], T_cv[:3, 3]
    A = d @ M.T @ Rcv.T                                       # dX_cam / dt
    b = c @ Rcv.T + tcv
    H, W = PG.shape
    t = np.full(len(d), 10.0)
    ok = np.ones(len(d), bool)
    for _ in range(dongu):
        Pc = A * t[:, None] + b
        with np.errstate(divide="ignore", invalid="ignore"):
            u = np.round(Pc[:, 0] * K[0, 0] / Pc[:, 2] + K[0, 2])
            v = np.round(Pc[:, 1] * K[1, 1] / Pc[:, 2] + K[1, 2])
        ic = ok & (Pc[:, 2] > 0) & (u >= 0) & (u < W) & (v >= 0) & (v < H)
        Z = np.full(len(d), np.nan)
        Z[ic] = PG[v[ic].astype(int), u[ic].astype(int)]
        Z[Z <= 0] = np.nan
        with np.errstate(divide="ignore", invalid="ignore"):
            t_ = (Z - b[2]) / A[:, 2]
        ok = ic & np.isfinite(t_) & (t_ > 0)
        t = np.where(ok, t_, 10.0)
    return np.where(ok, t, np.nan)


def komsu(p, r, az_v, ru, rl, en_fazla=0.5):
    """Her sanal ışın için halka ru ve rl'de azimutça kuşatan noktalar (indis) ve en yakını; geçerlilik."""
    n = len(az_v)
    out = {k: np.zeros(n, np.int64) for k in ("us", "ua", "as", "aa", "uy", "ay")}
    gec = np.ones(n, bool)
    azp = np.degrees(np.arctan2(p[:, 1], p[:, 0]))
    for rol, rh in (("u", ru), ("a", rl)):
        for R in np.unique(rh):
            q = np.flatnonzero(rh == R)
            idx = np.flatnonzero(r == R)
            if len(idx) < 2:
                gec[q] = False
                continue
            o_ = np.argsort(azp[idx], kind="stable")
            ids, azs = idx[o_], azp[idx][o_]
            j = np.clip(np.searchsorted(azs, az_v[q]), 1, len(azs) - 1)
            ds, da = az_v[q] - azs[j - 1], azs[j] - az_v[q]
            out[rol + "s"][q], out[rol + "a"][q] = ids[j - 1], ids[j]
            out[rol + "y"][q] = np.where(np.abs(ds) <= np.abs(da), ids[j - 1], ids[j])
            gec[q] &= (np.abs(ds) <= en_fazla) & (np.abs(da) <= en_fazla)
    out["gec"] = gec
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("dizi")
    ap.add_argument("--kol", default="")
    ap.add_argument("--fused", default="onhesap.bag")
    ap.add_argument("--dogrulama", action="store_true")
    ap.add_argument("--gizli", type=int, default=3)
    ap.add_argument("--halka_arasi", action="store_true")
    ap.add_argument("--sanal_enfazla", type=float, default=0.0)
    ap.add_argument("--duzlem_mutlak", type=float, default=0.0)
    ap.add_argument("--zamansal", default="")
    ap.add_argument("--sanal_isaret", action="store_true")
    ap.add_argument("--son", type=float, default=1e9)
    a = ap.parse_args()
    assert a.dogrulama or a.kol
    kl = f"/app/results/lvio/bag/{a.dizi}"
    cik = f"/app/results/lvio/citrus_arama/bag/{a.dizi}"
    os.makedirs(cik, exist_ok=True)
    D = json.load(open("/app/results/lvio/disparam.json"))["T_velo_cam"]
    T_vc = np.eye(4)
    T_vc[:3, :3], T_vc[:3, 3] = np.array(D["R"]), np.array(D["t"])
    T_cv = np.linalg.inv(T_vc)
    poz = il.PozTablosu(*il.tum_oku(o.EKF[a.dizi]))
    K = None
    for _, m in hb.mesajlar(f"{kl}/temel.bag", "/camera/camera_info"):
        K = np.array(m.K).reshape(3, 3)
        break
    ad = a.kol if not a.dogrulama else f"dogrulama_{a.kol or 'pg'}"
    b = None
    if not a.dogrulama:                                          # koşu klasörü: temel / imu bağlantı, sanal bulut hibrit15.bag adıyla
        kd = f"{cik}/{a.kol}"
        os.makedirs(kd, exist_ok=True)
        for ad_ in ("temel.bag", "imu.bag"):
            if not os.path.lexists(f"{kd}/{ad_}"):
                os.symlink(f"../../../../bag/{a.dizi}/{ad_}", f"{kd}/{ad_}")
        if os.path.exists(f"{kd}/hibrit15.bag"):
            os.remove(f"{kd}/hibrit15.bag")
        b = o.Bag1(f"{kd}/hibrit15.bag")
    kareler = hb.Kareler(a.fused if a.fused.startswith("/") else f"{kl}/{a.fused}")
    azg = np.arange(-hb.AZ_FOV + 0.1, hb.AZ_FOV, 0.2)
    sanal_r = np.array([4 * r + k for r in range(15) for k in (1, 2, 3)])
    el = -15.0 + 0.5 * sanal_r
    RR = np.repeat(sanal_r, len(azg))
    AZ = np.tile(azg, len(sanal_r))
    EL = np.repeat(el, len(azg))
    Dsabit = np.stack([np.cos(np.radians(EL)) * np.cos(np.radians(AZ)), np.cos(np.radians(EL)) * np.sin(np.radians(AZ)),
                       np.sin(np.radians(EL))], 1)
    dog = Dogrulama()
    say = dict(tarama=0, karesiz=0, sanal=[], gercek=[], atilan={}, el_denetim=[])
    gecmis = []                                                 # (s, PG) son 3 kare
    bas = time.time()
    t0 = None
    for tb, m in hb.mesajlar(f"{kl}/temel.bag", "/points_raw"):
        t0 = t0 or tb
        if (tb - t0) * 1e-9 > a.son:
            break
        hs = hb.damga(m.header)
        p, inten, ring, tn = hb.bulut_oku(m)
        p = p.astype(np.float64)
        ring = ring.astype(np.int64)
        if say["tarama"] == 0:                                  # halka 0 = en alt (−15°) denetimi
            elv = np.degrees(np.arctan2(p[:, 2], np.hypot(p[:, 0], p[:, 1])))
            say["el_denetim"] = [float(np.median(elv[ring == r])) for r in range(16)]
        say["tarama"] += 1
        k = kareler.en_yakin(hs)
        if k is None:
            say["karesiz"] += 1
            if b is not None:
                b.yaz("/points_sanal", o.bulut_msg(hs, "velodyne", p.astype(np.float32), inten, (4 * ring).astype(np.uint16),
                                                   tn, say["tarama"]), tb)
            continue
        s_k, mk = k
        PG = np.frombuffer(np.asarray(mk.data).tobytes(), np.uint16).reshape(mk.height, mk.width).astype(np.float64) / 1000.0
        t_ref = min(max(s_k, hs), hs + 0.1)
        R, pp = poz.poz([t_ref, s_k])
        if a.dogrulama:
            gm = ring % 4 == a.gizli
            azp = np.degrees(np.arctan2(p[:, 1], p[:, 0]))
            q = np.flatnonzero(gm & (np.abs(azp) < hb.AZ_FOV) & (p[:, 0] > 0))
            g = np.linalg.norm(p[q], axis=1)
            d = p[q] / g[:, None]
            rr, az = 4 * ring[q], azp[q]
            gercek = ~gm
        else:
            d, rr, az = Dsabit, RR, AZ
            g = None
            gercek = np.ones(len(p), bool)
        s = isin_derinlik(d, R[0], pp[0], R[1], pp[1], T_cv, K, PG)
        iyi = np.isfinite(s)

        def at(ad_, kn):
            say["atilan"][ad_] = say["atilan"].get(ad_, 0) + int((iyi & kn).sum())
            return iyi & ~kn

        if a.halka_arasi or a.duzlem_mutlak > 0:
            pr, rgr = p[gercek], ring[gercek]
            ru = rr // 4 - (1 if a.dogrulama else 0)          # doğrulamada saklı halkanın alt / üst komşuları
            rl = rr // 4 + 1
            kc = komsu(pr, rgr, az, ru, rl)
            iyi = at("komsu_yok", ~kc["gec"])
            X = d * np.where(iyi, s, 0)[:, None]
            gu, gl = np.linalg.norm(pr[kc["uy"]], axis=1), np.linalg.norm(pr[kc["ay"]], axis=1)
            if a.halka_arasi:
                iyi = at("halka_arasi", ~((s >= np.minimum(gu, gl)) & (s <= np.maximum(gu, gl))))
            if a.duzlem_mutlak > 0:
                P4 = pr[np.stack([kc["us"], kc["ua"], kc["as"], kc["aa"]], 1)]
                c4 = P4.mean(1)
                _, V4 = np.linalg.eigh(np.einsum("nki,nkj->nij", P4 - c4[:, None], P4 - c4[:, None]))
                iyi = at("duzlem", ~(np.abs(np.einsum("ni,ni->n", X - c4, V4[:, :, 0])) <= a.duzlem_mutlak))
        if a.zamansal == "tutarli":
            sk = []
            for s_p, PGp in gecmis:
                Rp, pp_ = poz.poz([s_p])
                sk.append(isin_derinlik(d, R[0], pp[0], Rp[0], pp_[0], T_cv, K, PGp, dongu=1))
            tut = np.zeros(len(s), bool)
            if len(sk) == 3:
                with np.errstate(invalid="ignore"):
                    tut = np.all(np.abs(np.stack(sk) - s) / s < 0.03, axis=0)
            iyi = at("zamansal", ~tut)
            gecmis.append((s_k, PG))
            del gecmis[:-3]
        if a.sanal_enfazla > 0:
            iyi = at("uzak", ~(s <= a.sanal_enfazla))
        if a.dogrulama:
            dog.ekle(s[iyi], g[iyi])
            say["sanal"].append(int(iyi.sum()))
            continue
        Xs = d[iyi] * s[iyi][:, None]
        xyz = np.concatenate([p, Xs]).astype(np.float32)
        it_ = np.concatenate([inten, np.full(len(Xs), -1000.0 if a.sanal_isaret else 0.0, np.float32)])
        rg = np.concatenate([4 * ring, rr[iyi]]).astype(np.uint16)
        tt = np.concatenate([tn, np.full(len(Xs), t_ref - hs, np.float32)])
        so = np.argsort(tt, kind="stable")
        b.yaz("/points_sanal", o.bulut_msg(hs, "velodyne", xyz[so], it_[so], rg[so], tt[so], say["tarama"]), tb)
        say["sanal"].append(int(len(Xs))); say["gercek"].append(int(len(p)))
        if say["tarama"] % 1000 == 0:
            print(f"{say['tarama']} tarama, {time.time() - bas:.0f} s, sanal medyanı {np.median(say['sanal']):.0f}", flush=True)
    if b is not None:
        b.kapat()
    kay = dict(dizi=a.dizi, kol=ad, secenekler=vars(a), tarama=say["tarama"], karesiz=say["karesiz"],
               sanal_medyan=float(np.median(say["sanal"])) if say["sanal"] else 0.0,
               sanal_ortalama=float(np.mean(say["sanal"])) if say["sanal"] else 0.0, atilan=say["atilan"],
               halka_yukselme_ortanca=say["el_denetim"], sure_s=round(time.time() - bas, 1))
    if a.dogrulama:
        kay["dogrulama"] = dog.ozet()
    json.dump(kay, open(f"{cik}/kayit_{ad}.json", "w"), indent=1, ensure_ascii=False)
    print("bitti " + json.dumps(kay, ensure_ascii=False)[:600], flush=True)


if __name__ == "__main__":
    main()
