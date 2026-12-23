"""PG çıktısında kameranın payı (container, GPU): kamera_payi.py <D> <adım> <a:n,...>
PG, maskeler sabitken girdilerine göre doğrusaldır: stereo = 1, LiDAR = 0 verilince çıkan değer, o pikselde kameranın ağırlığıdır
(gerisi LiDAR'ın). Gizli halkaların dönüş yönlerindeki piksellerde (PG noktalarının konduğu yer), en yakın LiDAR pikseline uzaklığa göre."""
import os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import pgd  # noqa: E402
from pgd import ko, np, xp  # noqa: E402
import cv2  # noqa: E402
edt = lambda bos: cv2.distanceTransform(bos.astype(np.uint8), cv2.DIST_L2, cv2.DIST_MASK_PRECISE)   # en yakın LiDAR pikseline uzaklık
D = ko.Dizi(sys.argv[1]); P = pgd.PG(D); AY = [tuple(float(y) for y in x.split(":")) for x in sys.argv[3].split(",")]
W, U = {a: [] for a in AY}, []
for i in range(50, D.n - 50, int(sys.argv[2])):
    k = P.kare(i)
    if k is None: continue
    p4, p, r, tn, L = k; m = r % 4 == 0; S, V = P.stereo(i), P.lidar(L[m])
    S1, V0 = np.where(np.isfinite(S), 1.0, np.nan).astype(np.float32), xp.where(xp.isfinite(V), 0.0, xp.nan).astype(xp.float32)
    u, v, ic = P.piksel(L[~m]); u, v = u[ic], v[ic]; e = edt(~np.isfinite(pgd.h.np_(V)))[v, u]; g = np.isfinite(S[v, u]); U.append(e[g])
    for a in AY: W[a].append(P.pg(S1, V0, zed_agirlik=a[0], iterasyon=int(a[1]))[v, u][g])
U = np.concatenate(U); KUTU = ((0, 3), (3, 5), (5, 8), (8, 99)); print(D.dizi, "nokta", len(U), " LiDAR'a uzaklık ortanca %.1f px" % np.median(U), " pay (px):", " ".join("%d-%d %%%.0f" % (a, b, 100 * np.mean((U >= a) & (U < b))) for a, b in KUTU))
for a in AY:
    w = np.concatenate(W[a]); print("a=%g n=%d  kameranın payı ortalama %%%.0f ortanca %%%.0f |" % (*a, 100 * w.mean(), 100 * np.median(w)), " ".join("%d-%d px %%%.0f" % (x, y, 100 * w[(U >= x) & (U < y)].mean()) for x, y in KUTU))
