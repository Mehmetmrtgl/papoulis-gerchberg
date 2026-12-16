"""Loaders for saved results (no recomputation of odometry). Run sets are configured here: after the final runs
(step 4) exist, FINAL is used automatically and figures switch from 'draft' to 'final'."""
import csv
import glob
import json
import os
import sys

import numpy as np

from style import RES, KOK

sys.path.insert(0, os.path.join(KOK, "scripts"))

SEQ = {"04": "04_13D", "01": "01_13B"}
# scan-count x pose-source grid (2026-12-16; ideal_lidar chain, masked PG, visibility check on)
GRID = {s: [f"ti{s}_{i}" for i in range(1, 7)] for s in SEQ}
GRID_ARMS = {"zed": "zed", "f10w": "pg_ideal_teker10", "f10wi": "pg_ideal_ti10", "fref": "pg_ideal10",
             "w5": "pg_ideal_teker", "wi5": "pg_ideal_ti", "ref5": "pg_ideal"}
# final paper runs (night batch 2026-12-16, scripts/son_gece.sh). Arm keys -> RTAB-Map arm names. Both sparse arms use the
# final method's chain (ideal_lidar, wheel+IMU poses, deskew, visibility check) without PG.
FINAL = {s: [f"son{s}_{i}" for i in range(1, 11)] for s in SEQ}
FINAL_ARMS = {"zed": "zed", "sparse": "seyrek_ti1", "sparse10wi": "seyrek_ti10", "f10wi": "pg_ideal_ti10"}
ODOM_KEYS = ["zed", "sparse", "sparse10wi", "f1", "f10w", "f10wi", "fref"]


def evaluated(run):
    return os.path.isfile(os.path.join(RES, run, "degerlendirme", "bolumler.csv"))


def odom_set(seq):
    """(runs, arm map, status). Final runs if all evaluated, otherwise the grid runs (draft)."""
    if all(evaluated(r) for r in FINAL[seq]):
        return FINAL[seq], FINAL_ARMS, "final"
    return GRID[seq], {k: v for k, v in GRID_ARMS.items() if k in ODOM_KEYS}, "draft"


def per_run(run, arms):
    """Per arm: horizontal APE, path ratio, tracking-loss segments/s, RPE (cozunurluk_ozet.kosu)."""
    import cozunurluk_ozet as co
    out = co.kosu(os.path.join(RES, run), list(arms.values()))
    inv = {v: k for k, v in arms.items()}
    return {inv[k]: v for k, v in out.items()}


def odom_table(seq):
    runs, arms, status = odom_set(seq)
    return runs, arms, status, [per_run(r, arms) for r in runs]


def tum(path):
    a = np.loadtxt(path, ndmin=2)
    return a


def traj(run, arm):
    d = os.path.join(RES, run, "degerlendirme")
    e = tum(os.path.join(d, f"rtabmap_{arm}_odom_temiz.tum"))
    g = tum(os.path.join(d, "gps_fix_odometry.tum"))
    return e, g


def odom_info(run):
    f = os.path.join(RES, run, "odom_bilgi.npz")
    return dict(np.load(f)) if os.path.isfile(f) else None


def grid_summary(seq):
    return json.load(open(os.path.join(RES, "teker_imu", f"ozet{seq}.json")))


def h8_grid(seq):
    return json.load(open(os.path.join(RES, "microstrain", f"h8g_{seq}.json")))


def transfer_check(seq):
    f = os.path.join(RES, "microstrain", f"aktarim_{seq}.json")
    return json.load(open(f)) if os.path.isfile(f) else None


def resolution(seq):
    return json.load(open(os.path.join(RES, "cozunurluk", f"ozet{seq}.json")))


# ---- TartanGround (tg_pg.py sums; 6 trajectories) ----
TG_TRAJ = ["SeasonalForestAutumn_P1000", "SeasonalForestSpring_P1002", "SeasonalForestWinter_P1000",
           "ForestEnv_P1000", "GreatMarsh_P1000", "Gascola_P1001"]


def tg_sums(per_traj=False):
    """{key: [n, sum|e|, sum e, set size, hist...]} summed over trajectories (or per trajectory)."""
    out = {}
    kenar = None
    for t in TG_TRAJ:
        z = np.load(os.path.join(RES, "tartanground", f"{t}.npz"))
        kenar = z["kenar"]
        d = {k: v for k, v in zip(z["anahtar"], z["deger"])}
        if per_traj:
            out[t] = d
        else:
            for k, v in d.items():
                out[k] = out.get(k, 0) + v
    return out, kenar


def tg_median(v, kenar):
    """Same as tg_ozet.medyan (log-linear inside the histogram bin)."""
    hist = v[4:]
    n = hist.sum()
    if n == 0:
        return np.nan
    c = np.cumsum(hist)
    j = int(np.searchsorted(c, n / 2))
    if j == 0:
        return 0.0
    if j >= len(kenar):
        return float(kenar[-1])
    f = (n / 2 - c[j - 1]) / max(hist[j], 1)
    return float(np.exp(np.log(kenar[j - 1]) + f * (np.log(kenar[j]) - np.log(kenar[j - 1]))))


def tg_stats(v, kenar, cov_den=None):
    """coverage %, median |e|/GT %, mean |e| m, bias m from a summed vector (tg_ozet.satir)."""
    n, sa, se, ns = v[:4]
    return dict(n=n, cov=100 * n / max(cov_den if cov_den is not None else ns, 1), med=100 * tg_median(v, kenar),
                mae=sa / max(n, 1), bias=se / max(n, 1))


def bolumler(run):
    rows = list(csv.DictReader(open(os.path.join(RES, run, "degerlendirme", "bolumler.csv"))))
    return rows
