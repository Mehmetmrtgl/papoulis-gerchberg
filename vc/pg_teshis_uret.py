"""Teşhis örnekleri (container): seçili karelerde gizli halka dönüşlerinin yönlerinde kaynak uzaklıkları -> sonuc/teshis/<D>.npz
  pg_teshis_uret.py <D> <adım> <kaydırma>"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import pgd  # noqa: E402
from pgd import h, ko, np, xp  # noqa: E402

dz, adim, kay = sys.argv[1], int(sys.argv[2]), int(sys.argv[3])
D = ko.Dizi(dz)
P = pgd.PG(D)
FARK = [(9, 5, 0, 0), (9, 5, 20, 0), (6, 4, 0, 0), (14, 8, 0, 0), (9, 5, 0, 1.5), (20, 20, 0, 0)]
out, Ls, rs, no = {}, [], [], []


def ekle(k, v):
    out.setdefault(k, []).append(np.asarray(v))


for i in range(kay, D.n, adim):
    q = P.kare(i)
    if q is None:
        continue
    p4, p, r, tn, L = q
    m = r % 4 == 0
    S = P.stereo(i)
    V = P.lidar(L[m])
    hid = np.flatnonzero(~m)
    u, v, ic = P.piksel(L[hid])
    hid, u, v = hid[ic], u[ic], v[ic]
    g = np.linalg.norm(L[hid], axis=1)
    d = L[hid] / g[:, None]
    Vn = h.np_(V)
    dy = h.np_(pgd.pgm.cupyx.scipy.ndimage.distance_transform_edt(~xp.isfinite(V)))
    ekle("kare", np.full(len(g), len(no), np.int32)); ekle("rr", r[hid].astype(np.int16)); ekle("g", g.astype(np.float32))
    ekle("d", d.astype(np.float32)); ekle("uz_px", dy[v, u].astype(np.float32)); ekle("u", u.astype(np.int16)); ekle("v", v.astype(np.int16))
    ekle("s_pg", P.menzil(P.pg(S, V), u, v, d).astype(np.float32))
    ekle("s_st", P.menzil(S, u, v, d).astype(np.float32))
    ekle("s_suz", P.menzil(P.suz(S, V), u, v, d).astype(np.float32))
    ekle("s_pgt", P.menzil(P.pgt(S, V), u, v, d).astype(np.float32))
    for k, (sv, su, n, ss) in enumerate(FARK):
        ekle(f"s_f{k}", P.menzil(P.pgf(S, V, sv, su, n, stereo_suz=ss), u, v, d).astype(np.float32))
    iz = pgd.halka_iz(L[m], r[m])
    t, ok, iu, il = pgd.ara_deger(L[m], iz, d, np.zeros(len(d)), r[hid], ko.azimut(L[hid]))
    ekle("s_ara", t.astype(np.float32))
    G16 = np.linalg.norm(L[m], axis=1)
    ekle("gu", np.where(iu >= 0, G16[np.maximum(iu, 0)], np.nan).astype(np.float32)); ekle("gl", np.where(il >= 0, G16[np.maximum(il, 0)], np.nan).astype(np.float32))
    Ls.append(L.astype(np.float32)); rs.append(r.astype(np.int16)); no.append(i)
os.makedirs(f"{pgd.KOK}/sonuc/teshis", exist_ok=True)
np.savez(f"{pgd.KOK}/sonuc/teshis/{dz}.npz", no=np.array(no), L=np.concatenate(Ls), Ln=np.array([len(x) for x in Ls]), r=np.concatenate(rs),
         **{k: np.concatenate(v) for k, v in out.items()})
print(dz, len(no), "kare", len(np.concatenate(out["g"])), "nokta")
