#!/usr/bin/env python3
"""Bölüm bölüm değerlendirme: düz sıralar ve dönüşler ayrı ayrı.

Yörünge, GPS-RTK yolunun yön değişim hızına göre "duz" ve "donus" bölümlerine ayrılır. Her kol ve her bölüm türü
için yön hatası, yol uzunluğu oranı ve APE payı verilir. Bütün yörünge ölçütlerine (ozet.txt) dokunulmaz; çıktılar
ayrı dosyalardadır. Bölümler yalnız GPS'ten çıkar; bir koşunun bütün kolları aynı bölümlerle değerlendirilir.

Kullanım:
  bolum_degerlendir.py [seçenekler] <koşu klasörü> [...]
      Her koşunun degerlendirme/ klasörüne bolumler.csv, bolum_listesi.csv, bolumler.txt (matplotlib varsa
      bolumler.png) yazar. Önce citrusfarm_degerlendir.sh'nin ürettiği TUM dosyaları gerekir.
  bolum_degerlendir.py --ozet [--csv dosya] <koşu klasörü> [...]
      Var olan bolumler.csv'leri okur, koşu adının sonundaki _<sayı> atılarak gruplar, kol başına ortalamayı yazar.

Seçenekler: --esik 5.0 (°/s)  --parca 2.0 (m)  --pay 1 (parça)  --tmax 0.05 (s)  --bosluk 0.5 (s)
            --dizin degerlendirme (koşu klasöründe okunan ve yazılan alt klasör; GPS_CERCEVESI=true ile
            citrusfarm_degerlendir.sh degerlendirme_gps verir)

Tanımlar:
  Eşleştirme ve hizalama evo_ape -a ile aynı: kısa yörüngenin her pozuna uzun yörüngedeki en yakın poz (en çok
  --tmax), SE(3) Umeyama, ölçek yok. Odometrideki (0,0,0) pozları (iz kaybı) atılır, APE_temiz'deki gibi.
  Parça: GPS yolunda, bir öncekinden en az --parca m uzaklaşınca konan iki çapa arası. Odometrinin (hizalanmış,
  yatay) konumu çapa zamanlarında doğrusal ara değerle bulunur. Odometride --bosluk s'den uzun boşluğa düşen çapa
  geçersizdir; geçersiz parçalar hatasız sayılır ve toplamlara girmez.
  Dönüş: GPS parça yönünün değişim hızı |dψ/dt| > --esik. Dönüş parçaları iki yana --pay parça genişletilir.
  Bölüm: aynı türden art arda parçalar.
  φ_k: k. parçada odometrinin yer değiştirme yönü − GPS'inki; δ_k = φ_k − φ_(k−1). r_k: uzunluklarının oranı.
  dphi (bölümün yön hatası) = Σ δ_k, bölümün parçaları üzerinden: bölüm boyunca biriken yön hatası.
  gps_aci = bölüm boyunca GPS'in yön değişimi.
  donus_orani = Σ (gps_aci + dphi)·işaret(gps_aci) / Σ |gps_aci|. 1: dönüşler tam ölçülüyor; 0.8: %20 eksik.
  yon_kaymasi = Σ |dphi| / türün yolu × 100 (°/100 m); yon_kaymasi_net aynısı işaretli (saat yönü tersi +).
  yol_orani = Σ odometri parça uzunluğu / Σ GPS parça uzunluğu.
  ape_yalniz*: GPS parçalarından yapay yörünge kurulur, yalnız bu türün parçalarının yön (δ) ve/veya uzunluk (r)
  hataları uygulanır, yeniden hizalanır, çapalardaki yatay APE alınır. "hepsi" satırında bütün parçalar: yapay
  yörünge odometrinin kendisidir, ape_yalniz onun çapalardaki yatay APE'si olur.
  ape_evo = √(ape_yatay² + ape_dikey²): evo'nun APE'si (aynı hizalama), yatay ve dikey parçalarıyla. Bölümlere
  ayırma yalnız yatay hatayı açıklar; dikey hata ayrıca verilir. hizalama_egim_derece: hizalamanın odometriyi
  yataydan eğdiği açı (odometrinin çerçevesi GPS'inkine göre ne kadar eğik).
  hata_karesi_payi: hizalanmış odometrinin (evo'daki gibi eşleşen pozlar) yatay hata karelerinin bu türün zamanlarına
  düşen payı. Hata birikerek taşındığı için bu pay, hatanın nerede doğduğunu değil nerede ölçüldüğünü gösterir.
"""
import argparse
import csv
import glob
import os
import re
import sys
from collections import OrderedDict

import numpy as np

TURLER = ("hepsi", "duz", "donus")
SUTUNLAR = ["kosu", "kol", "tur", "esik_derece_s", "parca_m", "pay", "ape_ozet_temiz", "ape_evo", "ape_yatay", "ape_dikey", "hizalama_egim_derece", "yol_m", "yol_payi",
            "bolum_sayisi", "gecersiz_parca", "gps_donus_derece", "donus_orani", "dphi_ort_mutlak_derece",
            "yon_kaymasi_derece_100m", "yon_kaymasi_net_derece_100m", "yol_orani", "ape_yalniz", "ape_yalniz_yon",
            "ape_yalniz_uzunluk", "hata_karesi_payi"]


def sar(a):
    """Açıyı (-π, π] aralığına sarar."""
    return np.angle(np.exp(1j * np.asarray(a)))


def tum_oku(f):
    a = np.loadtxt(f, ndmin=2)
    return a[np.argsort(a[:, 0], kind="stable")]


def _en_yakin(t_uzun, t):
    j = np.clip(np.searchsorted(t_uzun, t), 1, len(t_uzun) - 1)
    return np.where(np.abs(t_uzun[j - 1] - t) <= np.abs(t_uzun[j] - t), j - 1, j)


def eslestir(t_ref, t_est, tmax):
    """evo'nun associate_trajectories'i: kısa yörüngenin her damgasına uzun yörüngedeki en yakın damga (<= tmax)."""
    if len(t_est) > len(t_ref):
        j = _en_yakin(t_est, t_ref)
        ok = np.abs(t_est[j] - t_ref) <= tmax
        return np.nonzero(ok)[0], j[ok]
    j = _en_yakin(t_ref, t_est)
    ok = np.abs(t_ref[j] - t_est) <= tmax
    return j[ok], np.nonzero(ok)[0]


def umeyama(x, y):
    """y ≈ R x + t (ölçek yok); evo'nun umeyama_alignment'ı gibi."""
    mx, my = x.mean(0), y.mean(0)
    U, _, Vt = np.linalg.svd((y - my).T @ (x - mx) / len(x))
    D = np.eye(x.shape[1])
    if np.linalg.det(U) * np.linalg.det(Vt) < 0:
        D[-1, -1] = -1
    R = U @ D @ Vt
    return R, my - R @ mx


def ape_hizali(Q, G):
    R, t = umeyama(Q, G)
    d = (R @ Q.T).T + t - G
    return float(np.sqrt(np.mean(np.sum(d ** 2, axis=1))))


def capalar(P, L):
    """GPS yolunda bir öncekinden en az L m uzaklaşınca konan çapaların indeksleri."""
    k, son, L2 = [0], P[0], L * L
    for i in range(1, len(P)):
        if (P[i, 0] - son[0]) ** 2 + (P[i, 1] - son[1]) ** 2 >= L2:
            k.append(i)
            son = P[i]
    return np.array(k)


def kosular(etiket):
    """Aynı etiketli art arda parçalar: [(başlangıç, bitiş), ...], bitiş dahil değil."""
    b = np.r_[0, np.nonzero(np.diff(etiket.astype(int)))[0] + 1, len(etiket)]
    return [(int(b[i]), int(b[i + 1])) for i in range(len(b) - 1)]


def gps_bolumle(tg, PG, a):
    k = capalar(PG[:, :2], a.parca)
    tk, GA = tg[k], PG[k, :2]
    g = np.diff(GA, axis=0)
    psi = np.arctan2(g[:, 1], g[:, 0])
    dpsi = np.r_[0.0, sar(np.diff(psi))]                     # parçadan parçaya GPS yön değişimi
    t_orta = (tk[:-1] + tk[1:]) / 2
    w = np.degrees(np.gradient(np.cumsum(dpsi), t_orta))     # yön değişim hızı, °/s
    don = np.abs(w) > a.esik
    if a.pay > 0:
        d2 = don.copy()
        for s in range(1, a.pay + 1):
            d2[s:] |= don[:-s]
            d2[:-s] |= don[s:]
        don = d2
    return dict(tk=tk, GA=GA, g=g, lg=np.hypot(g[:, 0], g[:, 1]), psi=psi, dpsi=dpsi, w=w, don=don)


def yapay_ape(GA, g, r, delta, phi0, m_yon, m_uz):
    """GPS parçalarına yalnız seçilen parçaların yön (δ) ve uzunluk (r) hatası uygulanıp kurulan yörüngenin APE'si."""
    Phi = phi0 + np.cumsum(np.where(m_yon, delta, 0.0))
    rr = np.where(m_uz, r, 1.0)
    c, s = np.cos(Phi), np.sin(Phi)
    q = rr[:, None] * np.stack([c * g[:, 0] - s * g[:, 1], s * g[:, 0] + c * g[:, 1]], axis=1)
    Q = np.vstack([GA[:1], GA[:1] + np.cumsum(q, axis=0)])
    return ape_hizali(Q, GA)


def ozet_ape(d, kol):
    """ozet.txt'teki APE_temiz (karşılaştırma için)."""
    try:
        for satir in open(os.path.join(d, "ozet.txt")):
            p = satir.split()
            if len(p) > 1 and p[1] == kol:
                m = re.search(r"APE_temiz\s+([0-9.]+)", satir)
                return float(m.group(1)) if m else float("nan")
    except OSError:
        pass
    return float("nan")


def kol_degerlendir(ad, kol, d, gps, B, a):
    tg, PG3 = gps[:, 0], gps[:, 1:4]
    e = tum_oku(os.path.join(d, f"rtabmap_{kol}_odom.tum"))
    e = e[~np.all(e[:, 1:4] == 0.0, axis=1)]
    if len(e) < 10:
        return None, None
    te, PE3 = e[:, 0], e[:, 1:4]
    i, j = eslestir(tg, te, a.tmax)
    R, t = umeyama(PE3[j], PG3[i])
    PEh = (R @ PE3.T).T + t
    fark = PEh[j] - PG3[i]
    ape_evo = float(np.sqrt(np.mean(np.sum(fark ** 2, axis=1))))
    hata2 = np.sum(fark[:, :2] ** 2, axis=1)                      # yatay hata kareleri
    ape_yatay, ape_dikey = float(np.sqrt(hata2.mean())), float(np.sqrt(np.mean(fark[:, 2] ** 2)))
    egim = float(np.degrees(np.arccos(np.clip(R[2, 2], -1.0, 1.0))))  # hizalamanın odometriyi eğdiği açı

    tk, GA, g, lg, psi, dpsi, don = B["tk"], B["GA"], B["g"], B["lg"], B["psi"], B["dpsi"], B["don"]
    # Çapa zamanlarında odometri konumu; kapsam dışı ya da uzun boşluktaki çapalar geçersiz.
    m = np.clip(np.searchsorted(te, tk), 1, len(te) - 1)
    capa_ok = (tk >= te[0]) & (tk <= te[-1]) & (te[m] - te[m - 1] <= a.bosluk)
    EA = np.stack([np.interp(tk, te, PEh[:, 0]), np.interp(tk, te, PEh[:, 1])], axis=1)
    p_ok = capa_ok[:-1] & capa_ok[1:]
    if p_ok.sum() < 10:
        return None, None
    # Kolun değerlendirildiği aralık: ilk geçerli parçadan son geçerli parçaya.
    bas, son = int(np.argmax(p_ok)), int(len(p_ok) - np.argmax(p_ok[::-1]))
    sl = slice(bas, son)
    g_, lg_, don_, ok_ = g[sl], lg[sl], don[sl], p_ok[sl]
    o = np.diff(EA, axis=0)[sl]
    lo = np.hypot(o[:, 0], o[:, 1])
    phi = sar(np.arctan2(o[:, 1], o[:, 0]) - psi[sl])
    phi = np.where(ok_, phi, np.nan)
    # Geçersiz parçada φ bir öncekinin aynısı (δ = 0), r = 1.
    for n in range(len(phi)):
        if np.isnan(phi[n]):
            phi[n] = phi[n - 1] if n > 0 else 0.0
    r = np.where(ok_, lo / np.maximum(lg_, 1e-9), 1.0)
    delta = np.r_[0.0, sar(np.diff(phi))]
    dpsi_ = np.r_[0.0, dpsi[sl][1:]]
    GA_ = GA[bas:son + 1]

    # Hata karelerinin parça türüne göre payı (değerlendirme aralığındaki eşleşen pozlar).
    pi = np.searchsorted(tk, tg[i], side="right") - 1 - bas
    ic = (pi >= 0) & (pi < len(don_))
    tur_poz = np.where(don_[np.clip(pi, 0, len(don_) - 1)], 1, 0)

    bolumler = kosular(don_)
    liste = []
    for no, (b0, b1) in enumerate(bolumler):
        tur = "donus" if don_[b0] else "duz"
        s = slice(b0, b1)
        liste.append(OrderedDict(
            kosu=ad, kol=kol, no=no, tur=tur, t_bas=round(float(tk[bas + b0] - tg[0]), 2),
            t_son=round(float(tk[bas + b1] - tg[0]), 2), yol_m=round(float(lg_[s][ok_[s]].sum()), 3),
            gps_aci_derece=round(float(np.degrees(dpsi_[s].sum())), 2),
            dphi_derece=round(float(np.degrees(delta[s].sum())), 2),
            yol_orani=round(float(lo[s][ok_[s]].sum() / max(lg_[s][ok_[s]].sum(), 1e-9)), 4)))

    tum = np.ones(len(don_), dtype=bool)
    satirlar = []
    for tur in TURLER:
        sec = tum if tur == "hepsi" else (don_ if tur == "donus" else ~don_)
        bl = [L for L in liste if tur == "hepsi" or L["tur"] == tur]
        gaci = np.radians([L["gps_aci_derece"] for L in bl])
        dphi = np.radians([L["dphi_derece"] for L in bl])
        yol = float(lg_[sec & ok_].sum())
        donus_orani = float(np.sum((gaci + dphi) * np.sign(gaci)) / np.sum(np.abs(gaci))) if tur != "duz" and len(bl) else float("nan")
        satirlar.append(OrderedDict(
            kosu=ad, kol=kol, tur=tur, esik_derece_s=a.esik, parca_m=a.parca, pay=a.pay,
            ape_ozet_temiz=ozet_ape(d, kol) if tur == "hepsi" else "", ape_evo=round(ape_evo, 4) if tur == "hepsi" else "",
            ape_yatay=round(ape_yatay, 4) if tur == "hepsi" else "", ape_dikey=round(ape_dikey, 4) if tur == "hepsi" else "",
            hizalama_egim_derece=round(egim, 2) if tur == "hepsi" else "",
            yol_m=round(yol, 2), yol_payi=round(yol / float(lg_[ok_].sum()), 4), bolum_sayisi=len(bl),
            gecersiz_parca=int((sec & ~ok_).sum()),
            gps_donus_derece=round(float(np.degrees(np.abs(gaci).sum())), 1),
            donus_orani=round(donus_orani, 4) if np.isfinite(donus_orani) else "",
            dphi_ort_mutlak_derece=round(float(np.degrees(np.abs(dphi).mean())), 3) if len(bl) else "",
            yon_kaymasi_derece_100m=round(float(np.degrees(np.abs(dphi).sum()) / yol * 100), 3),
            yon_kaymasi_net_derece_100m=round(float(np.degrees(dphi.sum()) / yol * 100), 3),
            yol_orani=round(float(lo[sec & ok_].sum() / max(lg_[sec & ok_].sum(), 1e-9)), 4),
            ape_yalniz=round(yapay_ape(GA_, g_, r, delta, phi[0], sec, sec), 4),
            ape_yalniz_yon=round(yapay_ape(GA_, g_, r, delta, phi[0], sec, ~tum), 4),
            ape_yalniz_uzunluk=round(yapay_ape(GA_, g_, r, delta, phi[0], ~tum, sec), 4),
            hata_karesi_payi=round(float(hata2[ic][(tur_poz[ic] == 1) == (tur == "donus")].sum() / hata2[ic].sum()), 4)
            if tur != "hepsi" else 1.0))
    return satirlar, liste


def yaz_csv(yol, satirlar, sutunlar=None):
    if not satirlar:
        return
    sutunlar = sutunlar or list(satirlar[0].keys())
    with open(yol, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=sutunlar)
        w.writeheader()
        for s in satirlar:
            w.writerow(s)


def ciz(yol, B, a):
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        return False
    GA, don = B["GA"], B["don"]
    fig, ax = plt.subplots(figsize=(9, 9))
    for b0, b1 in kosular(don):
        P = GA[b0:b1 + 1]
        ax.plot(P[:, 0], P[:, 1], color="#c0392b" if don[b0] else "#2c3e50", lw=1.2)
    ax.plot([], [], color="#2c3e50", label="düz")
    ax.plot([], [], color="#c0392b", label=f"dönüş (|dψ/dt| > {a.esik:g} °/s)")
    ax.set_aspect("equal")
    ax.set_xlabel("x (m)")
    ax.set_ylabel("y (m)")
    ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.07), ncol=2, frameon=False)
    ax.set_title("GPS-RTK yolu, bölümler")
    fig.tight_layout()
    fig.savefig(yol, dpi=120)
    plt.close(fig)
    return True


def kos_isle(klasor, a):
    d = os.path.join(klasor, a.dizin)
    ad = os.path.basename(os.path.normpath(klasor))
    gf = os.path.join(d, "gps_fix_odometry.tum")
    if not os.path.isfile(gf):
        print(f"{ad}: {gf} yok", file=sys.stderr)
        return False
    gps = tum_oku(gf)
    B = gps_bolumle(gps[:, 0], gps[:, 1:4], a)
    kollar = sorted(re.match(r"rtabmap_(.+)_odom\.tum$", os.path.basename(f)).group(1)
                    for f in glob.glob(os.path.join(d, "rtabmap_*_odom.tum")))
    tum_s, tum_l = [], []
    for kol in kollar:
        s, L = kol_degerlendir(ad, kol, d, gps, B, a)
        if s is None:
            print(f"{ad} {kol}: yeterli poz yok, atlandı", file=sys.stderr)
            continue
        tum_s += s
        tum_l += L
    yaz_csv(os.path.join(d, "bolumler.csv"), tum_s, SUTUNLAR)
    yaz_csv(os.path.join(d, "bolum_listesi.csv"), tum_l)
    n_don = int(np.sum([1 for b0, b1 in kosular(B["don"]) if B["don"][b0]]))
    with open(os.path.join(d, "bolumler.txt"), "w") as f:
        f.write(f"# {ad}: eşik {a.esik:g} °/s, parça {a.parca:g} m, pay {a.pay}; GPS yolu {B['lg'].sum():.1f} m, "
                f"dönüş bölümü {n_don}, dönüş yolu payı %{100 * B['lg'][B['don']].sum() / B['lg'].sum():.1f}\n")
        for s in tum_s:
            if s["tur"] == "hepsi":
                f.write(f"{s['kol']:18s} APE {s['ape_evo']:.3f} = yatay {s['ape_yatay']:.3f} (+) dikey {s['ape_dikey']:.3f}"
                        f"; hizalamanın eğimi {s['hizalama_egim_derece']:.1f}°\n")
        f.write(f"{'kol':18s} {'tür':6s} {'yol_payı':>8s} {'dönüş_oranı':>11s} {'yön_kayması':>11s} "
                f"{'yol_oranı':>9s} {'APE_yalnız':>10s} {'yalnız_yön':>10s} {'yalnız_uzn':>10s}\n")
        for s in tum_s:
            f.write(f"{s['kol']:18s} {s['tur']:6s} {s['yol_payi']:8.3f} {str(s['donus_orani']):>11s} "
                    f"{s['yon_kaymasi_derece_100m']:11.2f} {s['yol_orani']:9.4f} {s['ape_yalniz']:10.3f} "
                    f"{s['ape_yalniz_yon']:10.3f} {s['ape_yalniz_uzunluk']:10.3f}\n")
    ciz(os.path.join(d, "bolumler.png"), B, a)
    print(open(os.path.join(d, "bolumler.txt")).read(), end="")
    return True


def ozet(klasorler, a):
    satirlar = []
    for k in klasorler:
        if not os.path.isdir(k):
            continue
        f = os.path.join(k, a.dizin, "bolumler.csv")
        if not os.path.isfile(f):
            print(f"{k}: bolumler.csv yok", file=sys.stderr)
            continue
        satirlar += list(csv.DictReader(open(f)))
    if a.csv:
        yaz_csv(a.csv, satirlar, SUTUNLAR)
    gr = OrderedDict()
    for s in satirlar:
        anahtar = (re.sub(r"_\d+$", "", s["kosu"]), s["kol"])
        gr.setdefault(anahtar, {}).setdefault(s["tur"], []).append(s)

    def ort(L, k):
        v = [float(x[k]) for x in L if x[k] not in ("", "nan")]
        return np.mean(v) if v else float("nan")

    print(f"{'grup':20s} {'kol':18s} {'n':>2s} {'APE':>6s} {'yatay':>6s} {'dikey':>6s} | {'dönüş: oran':>11s} {'kayma':>6s} {'yol':>6s} {'APE_y':>6s} | "
          f"{'düz: kayma':>10s} {'yol':>6s} {'APE_y':>6s} | {'yol_oranı':>9s}")
    for (grup, kol), T in gr.items():
        h, dn, dz = T.get("hepsi", []), T.get("donus", []), T.get("duz", [])
        print(f"{grup:20s} {kol:18s} {len(h):2d} {ort(h, 'ape_ozet_temiz'):6.2f} {ort(h, 'ape_yatay'):6.2f} "
              f"{ort(h, 'ape_dikey'):6.2f} | {ort(dn, 'donus_orani'):11.3f} "
              f"{ort(dn, 'yon_kaymasi_derece_100m'):6.1f} {ort(dn, 'yol_orani'):6.3f} {ort(dn, 'ape_yalniz'):6.2f} | "
              f"{ort(dz, 'yon_kaymasi_derece_100m'):10.1f} {ort(dz, 'yol_orani'):6.3f} {ort(dz, 'ape_yalniz'):6.2f} | "
              f"{ort(h, 'yol_orani'):9.4f}")


def main():
    p = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    p.add_argument("klasor", nargs="+", help="koşu klasörü (results/<RUN_NAME>)")
    p.add_argument("--esik", type=float, default=5.0, help="dönüş eşiği, GPS yön değişim hızı (°/s)")
    p.add_argument("--parca", type=float, default=2.0, help="parça uzunluğu (m)")
    p.add_argument("--pay", type=int, default=1, help="dönüşleri iki yana genişletme (parça)")
    p.add_argument("--tmax", type=float, default=0.05, help="eşleştirmede en büyük zaman farkı (s), evo gibi")
    p.add_argument("--bosluk", type=float, default=0.5, help="odometride bundan uzun boşluğa düşen çapa geçersiz (s)")
    p.add_argument("--ozet", action="store_true", help="var olan bolumler.csv'lerden grup ortalamaları")
    p.add_argument("--csv", help="--ozet ile: bütün satırları bu dosyaya da yaz")
    p.add_argument("--dizin", default="degerlendirme", help="koşu klasöründeki değerlendirme alt klasörü")
    a = p.parse_args()
    if a.ozet:
        ozet(a.klasor, a)
        return 0
    print(f"parametreler: esik={a.esik} °/s parca={a.parca} m pay={a.pay} tmax={a.tmax} s bosluk={a.bosluk} s "
          f"dizin={a.dizin}")
    ok = [kos_isle(k, a) for k in a.klasor]
    return 0 if all(ok) else 1


if __name__ == "__main__":
    sys.exit(main())
