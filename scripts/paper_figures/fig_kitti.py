"""KITTI figures: skeletons only. KITTI is still downloading; nothing here reads or runs KITTI yet. Every function
registers its figure as 'waiting for data' until results/kitti/<...> exists, then it must be implemented (it raises
NotImplementedError so a half-finished figure is never written silently)."""
import os

import style as S

KITTI = os.path.join(S.RES, "kitti")

PLANNED = [
    dict(name="kitti_depth_accuracy", width="double", section="Experiments / KITTI depth",
         caption=("KITTI depth: accuracy against the semi-dense ground truth of the depth-completion validation split "
                  "(median relative error, mean absolute error, coverage) for Stereo (SGBM), Sparse LiDAR, Fused 1 scan "
                  "and Fused 10 scans, on all pixels and on pixels without LiDAR."),
         source="results/kitti/depth/*.npz (to be produced with the PG harness; same settings as tg_pg.py)",
         needs="depth"),
    dict(name="kitti_resolution", width="single", section="Experiments / resolution study",
         caption=("KITTI resolution study: depth error with the 64-ring LiDAR subsampled to 32, 16, 8 and 4 rings "
                  "(every k-th ring)."),
         source="results/kitti/depth/*_r{64,32,16,8,4}.npz", needs="depth"),
    dict(name="kitti_depth_panels", width="double", section="Experiments / qualitative depth (KITTI)",
         caption="KITTI frames: RGB, ground truth, Stereo (SGBM), Sparse LiDAR, fused depth and error maps.",
         source="results/kitti/frames.npz", needs="frames.npz"),
    dict(name="kitti_odometry", width="double", section="Experiments / KITTI odometry",
         caption=("KITTI odometry sequences: horizontal APE and RPE per sequence for Stereo, Sparse LiDAR, Fused 1 "
                  "scan and Fused 10 scans (GT poses as reference)."),
         source="results/kitti/odom/<seq>/ (RTAB-Map runs, evo against the KITTI GT poses)", needs="odom"),
    dict(name="kitti_trajectories", width="double", section="Experiments / KITTI odometry",
         caption="KITTI trajectories (top view) of a representative run per method against the GT poses.",
         source="results/kitti/odom/<seq>/", needs="odom"),
]


def _ready(sub):
    return os.path.exists(os.path.join(KITTI, sub))


def make():
    for p in PLANNED:
        if not _ready(p["needs"]):
            S.placeholder(p["name"], width=p["width"], section=p["section"], caption=p["caption"], source=p["source"],
                          reason="KITTI still downloading; skeleton only (scripts/paper_figures/fig_kitti.py)")
            continue
        raise NotImplementedError(f"{p['name']}: KITTI data found at {KITTI}/{p['needs']}; implement this figure")


if __name__ == "__main__":
    S.setup()
    make()
