#!/usr/bin/env python3
"""Koşu özeti: yatay APE, yol oranı, yön payı (faz2.json), iz kaybı ve sıfırlamalar, 10 m'lik bölümlerde göreli poz hatası
(RPE). Ana makinede; önce citrusfarm_degerlendir.sh ve faz2_ozet.py koşmuş olmalı.

İz kaybı (TUM'daki boş pozlar; publish_null_when_lost): ardışık boş pozlar bir kayıp bölümü. ODOM_SIFIRLA ile her kayıp
bölümünden sonra odometri son başarılı pozdan yeniden başlar (sıfırlama). Kayıp süresi: kayıptan önceki son iyi poz ile
sonraki ilk iyi poz arası (bu aralıktaki hareket odometriye girmez); kayıp yolu: aynı aralıkta GPS'in yatay yolu.

RPE (GPS-RTK'ya göre; GPS'in yönelimi yok, yön hareket yönünden): bolum_degerlendir'in çapaları (GPS yolunda 2 m'de bir).
Her çapadan başlayıp GPS yolu 10 m'ye ulaşan ilk çapada biten bölüm (bölümler örtüşür, adım bir çapa). Kestirim zamanca
ara değerle çapalarda; bölümün başındaki yön farkı Δθ0 (ilk iki parçanın, ~4 m, kirişinin yönü: kestirim − GPS) giderilir.
  öteleme (%): |R(−Δθ0)·(E_son − E_baş) − (G_son − G_baş)| / L · 100, L: GPS yolu
  yön (°/10 m): |Δθ_son − Δθ0| · 10 / L, Δθ_son: son iki parçanın kirişinin yön farkı
Kaydın başındaki boş pozlar (ilk iyi pozdan önce) kayıp sayılmaz.
Bölüm geçersiz: içinde kayıp/sıfırlama var, kestirim kapsamıyor ya da çapalar arasında 0.5 s'den uzun poz boşluğu var.
Ortak bölümler ("RPE ortak"): bir koşuda bütün kollarda geçerli olan bölümler; kollar aynı bölümlerde karşılaştırılır
(her kolun kendi geçerli bölümleri farklıysa, iz kaybettiği zor bölümler yalnız onun ortalamasından düşer).
Kullanım: python3 rpe_ozet.py <koşu klasörü> [...] --kollar zed pg pg_son pg_teker [--ciftler A:B ...] [--json çıktı]
"""
import argparse
import json
import os
import sys

import numpy as np

BURASI = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, BURASI)
import bolum_degerlendir as bd  # noqa: E402
from faz2_ozet import isaret_p, permutasyon_p  # noqa: E402

A = argparse.Namespace(esik=5.0, parca=2.0, pay=1, tmax=0.05, bosluk=0.5, dizin="degerlendirme")
L_RPE = 10.0


def gps_yolu(gps, a, b):
    m = (gps[:, 0] >= a) & (gps[:, 0] <= b)
    p = gps[m, 1:3]
    return float(np.hypot(*np.diff(p, axis=0).T).sum()) if len(p) > 1 else 0.0


def kayiplar(e, gps):
    """Boş poz bölümleri: [(t_son_iyi, t_ilk_iyi, kare)]; t_ilk_iyi yoksa kaydın sonu."""
    bos = np.all(e[:, 1:4] == 0.0, axis=1)
    out = []
    i = int(np.argmax(~bos)) if (~bos).any() else len(e)   # ilk iyi pozdan önceki boşlar kayıp değil
    while i < len(e):
        if bos[i]:
            j = i
            while j < len(e) and bos[j]:
                j += 1
            a = e[i - 1, 0] if i > 0 else e[i, 0]
            b = e[j, 0] if j < len(e) else e[-1, 0]
            out.append((float(a), float(b), j - i, j < len(e)))
            i = j
        else:
            i += 1
    return out


def rpe(e, gps, kayip):
    iyi = e[~np.all(e[:, 1:4] == 0.0, axis=1)]
    te, PE = iyi[:, 0], iyi[:, 1:4]
    i, j = bd.eslestir(gps[:, 0], te, A.tmax)
    R, t = bd.umeyama(PE[j], gps[i, 1:4])
    PEh = (R @ PE.T).T + t
    k = bd.capalar(gps[:, 1:3], A.parca)
    tk, GA = gps[k, 0], gps[k, 1:3]
    m = np.clip(np.searchsorted(te, tk), 1, len(te) - 1)
    ok = (tk >= te[0]) & (tk <= te[-1]) & (te[m] - te[m - 1] <= A.bosluk)
    EA = np.stack([np.interp(tk, te, PEh[:, 0]), np.interp(tk, te, PEh[:, 1])], axis=1)
    g = np.diff(GA, axis=0)
    lg = np.hypot(g[:, 0], g[:, 1])
    kum = np.r_[0.0, np.cumsum(lg)]

    def kiris(a, b):   # çapa a'dan b'ye kirişin yön farkı, kestirim − GPS
        o, q = EA[b] - EA[a], GA[b] - GA[a]
        return bd.sar(np.arctan2(o[1], o[0]) - np.arctan2(q[1], q[0]))
    kt = np.array([(a, b) for a, b, _, _ in kayip]) if kayip else np.zeros((0, 2))
    ot, yo, sb, gecersiz = [], [], [], 0
    for s in range(len(tk) - 1):
        f = max(int(np.searchsorted(kum, kum[s] + L_RPE)), s + 4)
        if f >= len(tk):
            break
        L = kum[f] - kum[s]
        bozuk = (not ok[s:f + 1].all()) or (len(kt) and np.any((kt[:, 1] > tk[s]) & (kt[:, 0] < tk[f])))
        if bozuk:
            gecersiz += 1
            continue
        d0 = kiris(s, s + 2)
        c, sn = np.cos(-d0), np.sin(-d0)
        d = EA[f] - EA[s]
        d = np.array([c * d[0] - sn * d[1], sn * d[0] + c * d[1]])
        sb.append(s)
        ot.append(100.0 * np.hypot(*(d - (GA[f] - GA[s]))) / L)
        yo.append(np.degrees(abs(bd.sar(kiris(f - 2, f) - d0))) * L_RPE / L)
    ot, yo = np.array(ot), np.array(yo)
    return dict(n=int(len(ot)), gecersiz=int(gecersiz), oteleme_ort=float(ot.mean()) if len(ot) else None,
                oteleme_medyan=float(np.median(ot)) if len(ot) else None, yon_ort=float(yo.mean()) if len(yo) else None,
                yon_medyan=float(np.median(yo)) if len(yo) else None, _s=np.array(sb, int), _ot=ot, _yo=yo)


def kosu_isle(klasor, kollar):
    d = os.path.join(klasor, A.dizin)
    gps = bd.tum_oku(os.path.join(d, "gps_fix_odometry.tum"))
    J = json.load(open(os.path.join(d, "faz2.json")))
    out = {}
    for kol in kollar:
        f = os.path.join(d, f"rtabmap_{kol}_odom.tum")
        if not os.path.isfile(f):
            continue
        e = bd.tum_oku(f)
        K = kayiplar(e, gps)
        tam = (J["kollar"].get(kol) or {}).get("tam")
        out[kol] = dict(
            ape_yatay=tam["ape_yatay"] if tam else None, yol_orani=tam["yol_orani"] if tam else None,
            yon_payi=tam["ape_yalniz_yon"] if tam else None,
            cokus_s=(J["kollar"].get(kol) or {}).get("cokus_s"),
            kayip_bolum=len(K), sifirlama=int(sum(1 for x in K if x[3])), kayip_kare=int(sum(x[2] for x in K)),
            kayip_sure_s=float(sum(b - a for a, b, _, _ in K)), kayip_yol_m=float(sum(gps_yolu(gps, a, b) for a, b, _, _ in K)),
            rpe=rpe(e, gps, K))
    ortak = None
    for v in out.values():
        ortak = set(v["rpe"]["_s"]) if ortak is None else ortak & set(v["rpe"]["_s"])
    for v in out.values():
        r = v["rpe"]
        m = np.isin(r.pop("_s"), sorted(ortak or []))
        ot, yo = r.pop("_ot")[m], r.pop("_yo")[m]
        r.update(ortak_n=int(m.sum()), ortak_oteleme_ort=float(ot.mean()) if m.any() else None,
                 ortak_oteleme_medyan=float(np.median(ot)) if m.any() else None, ortak_yon_ort=float(yo.mean()) if m.any() else None)
    return out


def main():
    p = argparse.ArgumentParser()
    p.add_argument("klasor", nargs="+")
    p.add_argument("--kollar", nargs="+", required=True)
    p.add_argument("--ciftler", nargs="*", default=[])
    p.add_argument("--json")
    a = p.parse_args()
    R = {os.path.basename(os.path.normpath(k)): kosu_isle(k, a.kollar) for k in a.klasor}
    olcu = [("ape_yatay", "yatay APE (m)", lambda x: x["ape_yatay"]),
            ("yol", "|yol oranı − 1|", lambda x: abs(x["yol_orani"] - 1) if x["yol_orani"] is not None else None),
            ("yol_orani", "yol oranı", lambda x: x["yol_orani"]),
            ("yon_payi", "yön payı (m)", lambda x: x["yon_payi"]),
            ("kayip_bolum", "iz kaybı (bölüm)", lambda x: x["kayip_bolum"]),
            ("sifirlama", "sıfırlama", lambda x: x["sifirlama"]),
            ("kayip_sure_s", "kayıp süresi (s)", lambda x: x["kayip_sure_s"]),
            ("kayip_yol_m", "kayıp yolu (m)", lambda x: x["kayip_yol_m"]),
            ("rpe_ot", "RPE öteleme ort. (%)", lambda x: x["rpe"]["oteleme_ort"]),
            ("rpe_ot_med", "RPE öteleme medyan (%)", lambda x: x["rpe"]["oteleme_medyan"]),
            ("rpe_yon", "RPE yön ort. (°/10 m)", lambda x: x["rpe"]["yon_ort"]),
            ("rpe_o_ot", "RPE ortak öteleme ort. (%)", lambda x: x["rpe"]["ortak_oteleme_ort"]),
            ("rpe_o_ot_med", "RPE ortak öteleme medyan (%)", lambda x: x["rpe"]["ortak_oteleme_medyan"]),
            ("rpe_o_yon", "RPE ortak yön ort. (°/10 m)", lambda x: x["rpe"]["ortak_yon_ort"]),
            ("rpe_o_n", "RPE ortak bölüm", lambda x: x["rpe"]["ortak_n"]),
            ("rpe_n", "RPE bölüm (geçerli)", lambda x: x["rpe"]["n"]),
            ("rpe_gecersiz", "RPE bölüm (dışarıda)", lambda x: x["rpe"]["gecersiz"])]
    print("== Kol başına (koşu başına; ortalama [en az, en çok]) ==")
    for anah, et, fn in olcu:
        print(f"  {et}")
        for kol in a.kollar:
            v = [fn(r[kol]) for r in R.values() if kol in r]
            v2 = [x for x in v if x is not None]
            if v2:
                print(f"    {kol:10s} " + " ".join("-" if x is None else f"{x:8.3f}" for x in v)
                      + f" | ort. {np.mean(v2):.3f} [{min(v2):.3f}, {max(v2):.3f}]")
    print("\n== Eşli farklar (A − B, koşu başına; işaret / permütasyon p) ==")
    F = {}
    for c in a.ciftler:
        x_, y_ = c.split(":")
        for anah, et, fn in olcu:
            if anah in ("rpe_n", "rpe_gecersiz", "yol_orani", "rpe_o_n"):
                continue
            f = [fn(r[x_]) - fn(r[y_]) for r in R.values() if x_ in r and y_ in r and fn(r[x_]) is not None
                 and fn(r[y_]) is not None]
            if f:
                F[f"{c}:{anah}"] = f
                print(f"  {x_:9s} − {y_:9s} {et:22s} n = {len(f)}: {', '.join(f'{v:+.3f}' for v in f)} | ort. {np.mean(f):+.3f}, "
                      f"A küçük {sum(v < 0 for v in f)}/{len(f)}, p = {isaret_p(f):.3f} / {permutasyon_p(f):.3f}")
    if a.json:
        json.dump(dict(kosular=R, farklar=F), open(a.json, "w"), indent=1, ensure_ascii=False)


if __name__ == "__main__":
    main()
