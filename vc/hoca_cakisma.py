#!/usr/bin/env python3
"""Hocanın sorusu: 10 tarama birleşirken aynı yere iki ölçüm düşünce hangisi alınıyor, bu ne sıklıkta oluyor, kural değişirse PG'nin hatası değişiyor mu?
  hoca_cakisma.py [dizi ...] [--adim 10]   -> docs/hoca/cakisma.json
Algoritmanın kuralı (Codex'in son sürümü): 1) eski nokta şimdiki yüzeyin %20'den fazla arkasındaysa atılır; 2) 0,5 m'lik her küpte şimdiki tarama varsa eski nokta alınmaz, yoksa yalnız en yeni eski nokta;
3) 64 satırlı matriste bir hücreye birden çok nokta düşerse sensöre en yakın olan yazılır.
Denenen öteki kurallar (yalnız 3. adım): yeni = şimdiki tarama önce, sonra en yeni; onsuz = yeni + iki komşu halkanın ikisinin de gördüğü yüzeyin %20'den fazla önünde kalan eski noktayı atma."""
import json
import os
import sys
from collections import deque
from multiprocessing import Pool

os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
import numpy as np  # noqa: E402

V = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); sys.path.insert(0, f"{V}/vc")
import hoca_girdi as h  # noqa: E402

mo, ko = h.mo, h.ko


def hucre(xyz):
    """mo.izgara'nın hücre ataması, bütün noktalar için: (hücre dizini ya da -1, uzaklık)."""
    x = xyz.astype(float); uz = np.linalg.norm(x, axis=1); yuk = np.arctan2(x[:, 2], np.hypot(x[:, 0], x[:, 1])); en, sat = np.full(len(x), np.inf), np.zeros(len(x), int)
    for b in (0, 32):
        sag = np.searchsorted(-mo.TH[b:b + 32], -(yuk - mo.HK[b + 16] / uz))
        for a in (sag - 1, sag): r = b + a.clip(0, 31); f = np.abs(yuk - mo.TH[r] - mo.HK[r] / uz); k = f < en; sat[k], en[k] = r[k], f[k]
    ic = (yuk <= mo.TH[0] + mo.HK[0] / uz + (mo.TH[0] - mo.TH[1]) / 2) & (yuk >= mo.TH[-1] + mo.HK[-1] / uz - (mo.TH[-2] - mo.TH[-1]) / 2); return np.where(ic, sat * mo.AZB + mo.sutun(x), -1), uz


def onde(x, ref, ring):
    """Eski nokta, komşu iki halkanın gördüğü yüzeyin %20'den fazla önünde mi (ışınlar oradan geçmiş: nesne artık orada değil ya da iki halka arasında kalan ince nesne)."""
    az = lambda p: ((np.arctan2(p[:, 1], p[:, 0]) + np.pi) * (mo.AZB / (2 * np.pi))).astype(np.int32) % mo.AZB; el = lambda p: np.arctan2(p[:, 2], np.hypot(p[:, 0], p[:, 1])); G = np.full((16, mo.AZB), np.inf, np.float32); np.minimum.at(G, (ring, az(ref)), np.linalg.norm(ref, axis=1)); G = np.minimum(G, np.minimum(np.roll(G, 1, 1), np.roll(G, -1, 1)))
    say = np.bincount(ring, minlength=16); sira = np.flatnonzero(say); yuk = (np.bincount(ring, weights=el(ref), minlength=16) / np.maximum(say, 1))[sira]; j = np.argsort(yuk); k = np.searchsorted(yuk[j], el(x), side="right") - 1; ara = (k >= 0) & (k < len(sira) - 1); k = k.clip(0, len(sira) - 2); a, b = G[sira[j[k]], az(x)], G[sira[j[k + 1]], az(x)]
    return ara & np.isfinite(a) & np.isfinite(b) & (np.linalg.norm(x, axis=1) < 0.8 * np.minimum(a, b))


def kazanan(hc, uz, yas, kural):
    """Her hücrede kurala göre seçilen noktanın dizini."""
    i = np.flatnonzero(hc >= 0); so = i[np.lexsort((uz[i], hc[i]))] if kural == "yakin" else i[np.lexsort((uz[i], yas[i], hc[i]))]; return so[np.r_[True, np.diff(hc[so]) != 0]]


def parca(is_):
    dz, b0, b1, adim = is_; D = ko.Dizi(dz); ekf, M = h.hazirla(D); B = f"{V}/veri/bag/{dz}"; gec = deque(maxlen=10); S = dict(kare=0); E = {k: [] for k in ("yakin", "yeni", "onsuz")}; CK, ES, TEK = [], [], []; ek = lambda k, v: S.__setitem__(k, S.get(k, 0) + int(v)); bas = max(b0 - 9, 0)
    for i, ((_, _, x), (_, _, x64)) in enumerate(zip(h.akis(f"{B}/lidar_16.bag", bas, b1), h.akis(f"{B}/lidar_64.bag", bas, b1)), bas):
        gec.appendleft((ko.dunyaya(x["xyz"].astype(float), D.t_bas[i] + x["time"].astype(float), ekf), x["ring"].copy()))
        if i < b0 or i % adim: continue
        p = ko.sensore(np.concatenate([q for q, _ in gec]), ekf, D.t_tetik[i]).astype(np.float32); yas = np.concatenate([np.full(len(r), a) for a, (_, r) in enumerate(gec)]); m = h.gorunur(p, p[:len(x)], x["ring"]); ek("eski_ham", (yas > 0).sum()); ek("arkada_atilan", ((yas > 0) & ~m).sum()); ref, ring = p[:len(x)][m[:len(x)]], x["ring"][m[:len(x)]]; p, yas = p[m], yas[m]; n = int((yas == 0).sum())
        # 0,5 m küpler
        k = np.floor(p / 0.5).astype(np.int64); k = (k[:, 0] * 2 ** 21 + k[:, 1]) * 2 ** 21 + k[:, 2]; sec = mo.bos_voxel(p, n); yeni_k = np.unique(k[:n]); dolu = np.isin(k[n:], yeni_k); ek("kare", 1); ek("eski", len(p) - n); ek("simdiki", n); ek("kup_simdiki_var", dolu.sum()); ek("alinan", len(sec)); u, c = np.unique(k[n:][~dolu], return_counts=True); assert len(u) == len(sec); ek("kup_cok", (c > 1).sum())
        # matris hücreleri
        q = np.concatenate([p[:n], p[sec]]); y = np.r_[yas[:n], yas[sec]]; hc, uz = hucre(q); kam = h.kamerada(q.astype(float), D.kal); G, sy, _ = mo.izgara(q); w = kazanan(hc, uz, y, "yakin"); assert np.array_equal(np.sort(w), np.sort(sy)); w2 = kazanan(hc, uz, y, "yeni")
        g = h.tetikte(x64, D, ekf, i); GH = mo.izgara(g[(63 - x64["ring"].astype(int)) % 4 != 0])[0].ravel(); ns, ne = np.bincount(hc[(hc >= 0) & (y == 0)], minlength=64 * mo.AZB), np.bincount(hc[(hc >= 0) & (y > 0)], minlength=64 * mo.AZB); kh = np.zeros(64 * mo.AZB, bool); kh[hc[(hc >= 0) & kam]] = True
        for ad, a in (("", np.ones_like(kh)), ("_kam", kh)): ek("dolu_hucre" + ad, ((ns + ne > 0) & a).sum()); ek("cok_hucre" + ad, ((ns + ne > 1) & a).sum()); ek("yeni_yeni" + ad, ((ns > 1) & (ne == 0) & a).sum()); ek("karisik" + ad, ((ns > 0) & (ne > 0) & a).sum()); ek("eski_eski" + ad, ((ns == 0) & (ne > 1) & a).sum()); ek("yalniz_eski" + ad, ((ns == 0) & (ne > 0) & a).sum())
        d1, d2 = np.full(64 * mo.AZB, np.nan), np.full(64 * mo.AZB, np.nan); d1[hc[w]] = uz[w]; d2[hc[w2]] = uz[w2]; o = np.zeros(64 * mo.AZB, bool); o[hc[w]] = y[w] > 0; kr = (ns > 0) & (ne > 0); ek("karisik_eski_kazanan", (kr & o).sum()); ek("karisik_eski_kazanan_kam", (kr & o & kh).sum()); CK.append(np.stack([(d1 - d2)[kr & o], kh[kr & o]], 1)); r = np.repeat(np.arange(64), mo.AZB); e = (ns == 0) & (ne > 0) & (r % 4 != 0) & np.isfinite(GH) & (GH > 1) & (GH <= 80); ES.append(np.stack([d1[e] - GH[e], kh[e], (ne[e] > 1)], 1))
        # kural değişince PG'nin hatası (aynı hücreler)
        St = h.stereo(D, i); Z = {}; on = np.zeros(len(q), bool); on[n:] = onde(q[n:], ref, ring); ek("onde", on.sum()); ek("onde_kam", (on & kam).sum()); ek("alinan_kam", (kam & (y > 0)).sum()); o_ = np.zeros(64 * mo.AZB, bool); o_[hc[w]] = on[w]; TEK.append(np.stack([(d1 - GH)[e & o_], kh[e & o_]], 1))
        for kur, sc in (("yakin", w), ("yeni", w2), ("onsuz", kazanan(np.where(on, -1, hc), uz, y, "yeni"))): K = mo.Kare(q[sc], St, D.kal); X, s, _ = K.coz(M[h.SIGMA], h.YIN); Z[kur] = (X, s)
        gh = GH.reshape(64, mo.AZB); or_ = np.logical_and.reduce([s for _, s in Z.values()]) & np.isfinite(gh) & (gh > 1) & (gh <= 80)
        for kur, (X, s) in Z.items(): f = (X - gh)[or_]; E[kur].append(f[np.isfinite(f)].astype(np.float32))
    return dz, S, {k: np.concatenate(v) for k, v in E.items()}, np.concatenate(CK), np.concatenate(ES), np.concatenate(TEK)


if __name__ == "__main__":
    adim = int(sys.argv[sys.argv.index("--adim") + 1]) if "--adim" in sys.argv else 10; dl = [a for a in sys.argv[1:] if len(a) == 2 and a.isdigit() and a != str(adim)] or ["05", "07", "09"]; I = [(d, D * j // 12, D * (j + 1) // 12, adim) for d in dl for D in [ko.Dizi(d).n] for j in range(12)]
    with Pool(12) as p: R = p.map(parca, I, chunksize=1)
    o = lambda f: dict(n=len(f), ortanca=float(np.median(np.abs(f))), a20=float((np.abs(f) <= .2).mean() * 100), a100=float((np.abs(f) <= 1).mean() * 100), rmse=float(np.sqrt((f.astype(float) ** 2).mean()))) if len(f) else None; C = {}
    for d in dl:
        r = [x for x in R if x[0] == d]; S = {k: sum(x[1].get(k, 0) for x in r) for k in r[0][1]}; ck, es, tk = (np.concatenate([x[j] for x in r]) for j in (3, 4, 5)); C[d] = dict(say=S, pg={k: o(np.concatenate([x[2][k] for x in r])) for k in ("yakin", "yeni", "onsuz")}, eski_kazaninca_fark=dict(n=len(ck), ortanca=float(np.median(-ck[:, 0])), ustu_50cm=float((-ck[:, 0] > .5).mean() * 100), ustu_1m=float((-ck[:, 0] > 1).mean() * 100)), eski_olcum=o(es[:, 0]), eski_olcum_kam=o(es[es[:, 1] > 0, 0]), eski_olcum_cok=o(es[es[:, 2] > 0, 0]), onde_hata=o(tk[:, 0]), onde_yakin1m=float((tk[:, 0] < -1).mean() * 100))
        k = S["kare"]; print(f"\nKITTI {d}, {k} kare (kare başına ortalama):"); print("  ", {a: round(b / k, 1) for a, b in S.items() if a != "kare"}); [print("  ", a, C[d][a]) for a in C[d] if a != "say"]
    json.dump(C, open(f"{V}/docs/hoca/cakisma.json", "w"), indent=1)
