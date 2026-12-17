"""LaTeX tables (booktabs) in paper/tables/ from saved results. Horizontal APE everywhere (bolum_degerlendir.py
ape_yatay: Umeyama SE(3) alignment without scale, RMSE of the xy residual; read via cozunurluk_ozet.kosu); never the
3D value of ozet.txt."""
import csv
import itertools
import json
import os
from math import comb

import numpy as np

import data
import style as S

CSV = os.path.join(S.TABLES, "csv")
SEQ = {k: v.replace("_", "\\_") for k, v in data.SEQ.items()}


def sign_p(d):
    """Exact two-sided sign test on paired differences (zeros dropped)."""
    d = [x for x in d if x != 0]
    n, k = len(d), sum(x > 0 for x in d)
    if n == 0:
        return 1.0
    m = min(k, n - k)
    return min(1.0, 2 * sum(comb(n, i) for i in range(m + 1)) / 2 ** n)


def perm_p(d):
    """Exact paired sign-flip permutation test on the mean (two-sided)."""
    d = np.asarray(d, float)
    obs = abs(d.mean())
    flips = np.array(list(itertools.product([1, -1], repeat=len(d))))
    return float(np.mean(np.abs((flips * d).mean(1)) >= obs - 1e-12))


def _rng(v, f="{:.2f}"):
    v = [x for x in v if x is not None]
    if not v:
        return "---"
    return f"{f.format(np.mean(v))} [{f.format(min(v))}, {f.format(max(v))}]"


def odometry():
    rows, notes, status_all = [], [], []
    for seq in ("04", "01"):
        runs, arms, status, R = data.odom_table(seq)
        status_all.append(status)
        if rows:
            rows.append("---")
        first = True
        for k in data.ODOM_KEYS:
            if k not in arms:
                if status == "final":
                    continue
                rows.append([f"{SEQ[seq]}" if first else "", S.lab(k), "\\multicolumn{6}{l}{not in the draft run set}"])
                first = False
                continue
            ape = [r[k]["ape"] for r in R]
            lost = all(a is None for a in ape)
            yol = [r[k]["yol"] for r in R if r[k]["yol"] is not None]
            kb = [r[k]["kayip_bolum"] for r in R if r[k]["kayip_bolum"] is not None]
            rot = [r[k]["rpe"]["ot"] for r in R if r[k].get("rpe")]
            ryon = [r[k]["rpe"]["yon"] for r in R if r[k].get("rpe")]
            if lost:
                ks = [r[k]["kayip_sure_s"] for r in R]
                rows.append([f"{SEQ[seq]}" if first else "", S.lab(k),
                             f"\\multicolumn{{6}}{{l}}{{track lost in {len(R)}/{len(R)} runs (lost for {np.mean(ks):.0f} s on average)}}"])
            else:
                rows.append([f"{SEQ[seq]}" if first else "", S.lab(k), _rng(ape), f"{np.mean(yol):.3f}",
                             f"{np.mean(kb):.1f}", f"{np.mean(rot):.2f}", f"{np.mean(ryon):.2f}", str(len(ape))])
            first = False
        # paired tests: final arm against the others
        for k in [x for x in data.ODOM_KEYS if x in arms and x != "f10wi"]:
            d = [r["f10wi"]["ape"] - r[k]["ape"] for r in R if r["f10wi"]["ape"] is not None and r[k]["ape"] is not None]
            if len(d) < 2:
                notes.append(f"{SEQ[seq]}: {S.lab(k)}: no paired runs without track loss")
                continue
            notes.append(f"{SEQ[seq]}: final $-$ {S.lab(k)}: {np.mean(d):+.2f} m, final lower in "
                         f"{sum(x < 0 for x in d)}/{len(d)} runs, sign test $p$ = {sign_p(d):.3f}, permutation $p$ = "
                         f"{perm_p(d):.3f}")
    status = "final" if all(s == "final" for s in status_all) else "draft"
    cap = ("CitrusFarm odometry: horizontal APE (mean [min, max] over runs, m), horizontal path-length ratio "
           "(odometry / GPS-RTK), tracking-loss segments, RPE over 10 m segments: translation (\\%) and heading (deg per 10 m), per run.")
    if status == "draft":
        cap += " DRAFT: scan-count x pose-source grid runs (6 per sequence); replaced by the final 10-run set."
    S.latex_table("odometry_citrusfarm", ["Seq.", "Method", "Hor. APE (m)", "Path ratio", "Losses", "RPE t. (\\%)",
                                          "RPE h.", "Runs"], rows, cap, "tab:odometry", colspec="llrrrrrr",
                  notes="Paired tests on the horizontal APE, Fused 10 scans (wheel+IMU) against each arm (runs where an arm loses track for more than 5\\% of the time are excluded): " + "; ".join(notes) + ".")
    return status


def scan_pose():
    src = [("s", "wheel"), ("@ti", "wheel+IMU"), ("@ref", "reference")]
    rows = []
    for n in (5, 10):
        for suf, name in src:
            row = [str(n) if suf == "s" else "", name]
            for seq in ("04", "01"):
                h = data.h8_grid(seq)["girdi"][f"H{n}{suf}"]
                g = data.grid_summary(seq)["tablo"]
                arm = {"s": "pg_ideal_teker", "@ti": "pg_ideal_ti", "@ref": "pg_ideal"}[suf] + ("10" if n == 10 else "")
                row += [f"{h['mae']:.3f}", f"{h['yanlilik']:+.3f}", f"{h['gor_atilan']:.1f}", _rng(g[arm]["ape_kosular"])]
            rows.append(row)
        if n == 5:
            rows.append("---")
    rows.append("---")
    z = [_rng(data.grid_summary(q)["tablo"]["zed"]["ape_kosular"]) for q in ("04", "01")]
    rows.append(["\\multicolumn{2}{l}{Stereo (ZED)}", "", "", "", z[0], "", "", "", z[1]])
    fx = []
    for seq in ("04", "01"):
        F = data.h8_grid(seq)["fark"]
        for k, lab in (("tarama sayısı ana etkisi (10 − 5, kaynakların ortalaması)", "10 $-$ 5 scans"),
                       ("poz ana etkisi: tekerlek + IMU − tekerlek (tarama sayılarının ortalaması)", "wheel+IMU $-$ wheel"),
                       ("poz ana etkisi: tekerlek + IMU − başvuru (tarama sayılarının ortalaması)", "wheel+IMU $-$ reference")):
            v = F[k]
            fx.append(f"{SEQ[seq]} {lab}: {v['ort']:+.3f} m [{v['ga'][0]:+.3f}, {v['ga'][1]:+.3f}]")
    S.latex_table("scan_pose_grid", ["Scans", "Poses", "MAE", "Bias", "Vis. (\\%)", "Hor. APE (m)", "MAE", "Bias",
                                     "Vis. (\\%)", "Hor. APE (m)"], rows,
                  "Scan count x pose source (CitrusFarm, masked PG with the visibility check). Depth against held-out "
                  "LiDAR rings (MAE and signed bias in m; held-out LiDAR is a reference, not ground truth; Vis.: points "
                  "removed by the visibility check) and odometry horizontal APE (mean [min, max], 6 runs). Left block "
                  "04\\_13D, right block 01\\_13B.", "tab:scan_pose", colspec="llrrrrrrrr",
                  notes="Held-out MAE main effects (paired over points, 95\\% block-bootstrap interval): " + "; ".join(fx) + ".")


def resolution():
    arms = [("sparse", "seyrek1{}_maskesiz"), ("f1", "pg_son{}"), ("f10w", "pg_teker{}"), ("fref", "pg_ideal{}")]
    rows = []
    for seq in ("04", "01"):
        t = data.resolution(seq)["tablo"]
        if rows:
            rows.append("---")
        z = t["zed"]
        rows.append([SEQ[seq], S.lab("zed"), _rng(z["ape_kosular"]), "", ""])
        for k, pat in arms:
            row = ["", S.lab(k) if k != "f10w" else "Fused 10 scans (wheel, live)"]
            for r in ("r16", "r8", "r4"):
                key = pat.format("" if r == "r16" else "_" + r)
                e = t.get(key)
                if e is None:
                    row.append("---")
                elif e["ape"] is None:
                    row.append("lost")
                else:
                    row.append(_rng(e["ape_kosular"]))
            rows.append(row)
    S.latex_table("resolution_citrusfarm", ["Seq.", "Method", "16 rings", "8 rings", "4 rings"], rows,
                  "Resolution study on CitrusFarm: horizontal APE (m, mean [min, max] over runs) with every 1st, 2nd "
                  "or 4th LiDAR ring. Fused (reference poses) uses 5 scans in this study.", "tab:resolution",
                  colspec="llrrr", notes="Stereo (ZED) does not use LiDAR (12 runs). 'lost': track lost in every run.")


def cf_depth():
    f = os.path.join(CSV, "B1_derinlik_dogrulugu.csv")
    if not os.path.isfile(f):
        return
    R = list(csv.DictReader(open(f)))
    name = {"LiDAR only (LU=1)": "Nearest-LiDAR fill (1 scan)", "PG final": "Fused 1 scan",
            "PG default": "Baseline PG (leaky)", "ZED": "Stereo (ZED)", "Linear interp. (reference)": "Linear interp. (ref.)"}
    rows = []
    for k, lab in name.items():
        g = {(r["yontem"], r["yari"]): r for r in R}
        row = [lab]
        for unit in ("", " [m]"):
            for half in ("development", "test"):
                r = g[(k + unit, half)]
                f_ = "{:.2f}" if unit == "" else "{:.3f}"
                row.append(f"{f_.format(float(r['deger']))} [{f_.format(float(r['alt_95']))}, {f_.format(float(r['ust_95']))}]")
        rows.append(row)
    S.latex_table("depth_citrusfarm", ["Method", "Med. rel. dev. (\\%)", "Med. rel. test (\\%)", "Mean $|e|$ dev. (m)",
                                       "Mean $|e|$ test (m)"], rows,
                  "CitrusFarm depth against held-out LiDAR rings (every 4th ring held out; straight segments; 95\\% "
                  "block-bootstrap intervals). Held-out LiDAR is a reference, not ground truth.", "tab:depth_cf",
                  colspec="lrrrr", notes="Linear interpolation between rings is a reference only (it uses the ring "
                                         "structure of the held-out evaluation).")


def make():
    # depth_citrusfarm.tex is written by fig_cf_depth.py (final method); cf_depth() is the earlier development table
    st = odometry()
    scan_pose()
    resolution()
    return st


if __name__ == "__main__":
    S.setup()
    make()
