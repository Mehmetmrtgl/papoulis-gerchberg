"""KITTI trajectories for fig_kitti.py: GT (velo frame of the first frame) and an odometry run aligned to it with the same
SE(3) fit as k_odom_degerlendir.py (valid poses only, no scale)."""
import os
import sys

import numpy as np

_B = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(_B, "..", "kitti"))
sys.path.insert(0, os.path.join(_B, ".."))
import k_ortak as ko  # noqa: E402
import bolum_degerlendir as bd  # noqa: E402

_cache = {}


def _gt(seq):
    if seq not in _cache:
        D = ko.Dizi(seq)
        _cache[seq] = (D.t_tetik, D.gt()[:, :3, 3])
    return _cache[seq]


def gt_xy(seq):
    return _gt(seq)[1][:, :2]


def aligned_xy(seq, run, kol):
    f = os.path.join(ko.CIKTI, "odom", run, f"{kol}.tum")
    if not os.path.isfile(f) or os.path.getsize(f) == 0:
        return None
    e = bd.tum_oku(f)
    e = e[~np.all(e[:, 1:8] == 0, axis=1)]
    t, G = _gt(seq)
    k = np.clip(np.searchsorted(t, e[:, 0]), 1, len(t) - 1)
    k = np.where(np.abs(t[k - 1] - e[:, 0]) < np.abs(t[k] - e[:, 0]), k - 1, k)
    ok = np.abs(t[k] - e[:, 0]) < 0.005
    if ok.sum() < 10:
        return None
    R, tt = bd.umeyama(e[ok, 1:4], G[k[ok]])
    return (e[ok, 1:4] @ R.T + tt)[:, :2]
