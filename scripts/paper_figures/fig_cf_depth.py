"""CitrusFarm depth with the final method: held-out ring accuracy (table + bars) and qualitative panels.
Data: results/cf_final_derinlik/ozet.json (scripts/pg_harness/final_h8.sh + final_h8_ozet.py) and
results/cf_final_derinlik/kareler/01_<t>.npz (scripts/pg_harness/final_kareler.py)."""
import glob
import json
import os

import numpy as np

import style as S
from style import plt

D = os.path.join(S.RES, "cf_final_derinlik")
SRC = ("results/cf_final_derinlik/ozet.json (scripts/pg_harness/final_h8.sh + final_h8_ozet.py; 10 scans, wheel+IMU EKF, "
       "deskew, visibility check, masked PG; every 4th ring held out; whole recordings, one frame per second)")
ARMS = [("zed", "zed", "Stereo (ZED)"), ("seyrek", "sparse10wi", "Sparse LiDAR (10 scans)"),
        ("final", "f10wi", "Fused 10 scans (wheel+IMU)")]
SETS = [("tum", "All points"), ("uzak", "> 2 px from LiDAR"), ("orb", "ORB keypoints")]
SEQS = [("04", "04_13D"), ("01", "01_13B")]
MET = [("kapsam", "Coverage (%)", "{:.1f}"), ("medyan", "Median |rel. error| (%)", "{:.2f}"),
       ("ort", "Mean |error| (m)", "{:.3f}"), ("sapma", "Bias (m)", "{:+.3f}")]


def _load():
    f = os.path.join(D, "ozet.json")
    return json.load(open(f)) if os.path.isfile(f) else None


def table(R):
    rows = []
    for seq, name in SEQS:
        if rows:
            rows.append("---")
        o = R[seq]["sonuc"]
        first_seq = True
        for kk, sname in SETS:
            first_set = True
            for kol, _, lab in ARMS:
                v = o[f"{kol}|{kk}"]
                cells = []
                for m, _, fmt in MET:
                    x = v[m]
                    if m != "kapsam" and (v["n"] == 0 or not np.isfinite(x[0])):
                        cells.append("---")
                    else:
                        cells.append(f"{fmt.format(x[0])} [{fmt.format(x[1])}, {fmt.format(x[2])}]".replace("-", "$-$")
                                     if m == "sapma" else f"{fmt.format(x[0])} [{fmt.format(x[1])}, {fmt.format(x[2])}]")
                rows.append([name if first_seq else "", sname if first_set else "", lab] + cells)
                first_seq = first_set = False
    S.latex_table("depth_citrusfarm", ["Seq.", "Point set", "Method", "Cov. (\\%)", "Med. rel. (\\%)", "Mean $|e|$ (m)",
                                       "Bias (m)"], rows,
                  "CitrusFarm depth against held-out LiDAR rings (every 4th ring held out in turn; whole recordings, one "
                  "frame per second; 95\\% block-bootstrap intervals over 10 s blocks). Held-out LiDAR is a reference, "
                  "not ground truth.", "tab:depth_cf", colspec="lllrrrr",
                  notes="All methods use the same input: the last 10 scans accumulated with the wheel+IMU EKF poses, "
                        "deskewed, visibility-checked, with the held-out rings removed. Sparse LiDAR has depth only on its "
                        "own pixels, so it covers no point more than 2 px from LiDAR. ORB keypoints: held-out points within "
                        "2 px of an ORB keypoint of the image (detected without a depth mask). Coverage: share of the "
                        "held-out points of the set where the method has depth; errors over those points.")


def bars(R):
    fig = S.figure("double", 5.2)
    gs, lax = S.grid_with_legend(fig, len(MET), len(SETS), leg=0.08)
    w = 0.26
    for c, (kk, sname) in enumerate(SETS):
        for r, (m, ylab, _) in enumerate(MET):
            ax = fig.add_subplot(gs[r, c])
            for i, (kol, key, _) in enumerate(ARMS):
                for j, (seq, _) in enumerate(SEQS):
                    v = R[seq]["sonuc"][f"{kol}|{kk}"]
                    x0 = j + (i - 1) * w
                    if m != "kapsam" and v["n"] == 0:
                        ax.text(x0, 0, "n/a", ha="center", va="bottom", fontsize=6, color=S.INK2, rotation=90)
                        continue
                    y, lo, hi = v[m]
                    ax.bar(x0, y, w * 0.92, color=S.col(key), edgecolor="white", linewidth=0.5)
                    ax.errorbar(x0, y, yerr=[[y - lo], [hi - y]], color=S.INK, lw=0.7, capsize=1.5)
            ax.set_xticks(range(len(SEQS)))
            ax.set_xticklabels([n for _, n in SEQS] if r == len(MET) - 1 else [])
            ax.axhline(0, color=S.INK2, lw=0.5)
            ax.set_ylabel(ylab if c == 0 else "")
            ax.grid(axis="x", visible=False)
            S.panel(ax, "abcdefghijkl"[r * len(SETS) + c], sname if r == 0 else None)
    S.legend_methods(lax, [k for _, k, _ in ARMS], lines=False, ncol=3)
    S.save(fig, "cf_depth_accuracy_bars", width="double", section="Experiments / CitrusFarm depth (held-out rings)",
           caption=("CitrusFarm depth against held-out LiDAR rings for Stereo (ZED), Sparse LiDAR (10 scans) and the final "
                    "method (Fused 10 scans, wheel+IMU), both sequences: coverage, median relative error, mean absolute "
                    "error and bias on all held-out points, on points more than 2 px from the input LiDAR and near ORB "
                    "keypoints. Whiskers: 95% block-bootstrap intervals (10 s blocks). Sparse LiDAR has no depth more "
                    "than 2 px from LiDAR (n/a). Held-out LiDAR is a reference, not ground truth."),
           source=SRC, status="final")


def panels():
    files = sorted(glob.glob(os.path.join(D, "kareler", "01_*.npz")))
    if not files:
        S.placeholder("cf_depth_panels", width="double", section="Experiments / qualitative depth (CitrusFarm)",
                      caption="CitrusFarm frames with the final method.", source="results/cf_final_derinlik/kareler",
                      reason="scripts/pg_harness/final_kareler.py not run yet")
        return
    names = ["Straight row", "U-turn", "Close range", "Far range"]
    cols = [("rgb", "RGB"), ("zed", "Stereo (ZED)"), ("seyrek1", "Sparse LiDAR (1 scan)"),
            ("seyrek10", "Sparse LiDAR (10 scans)"), ("final", "Fused 10 scans (final)")]
    fig = S.figure("double", 0.8 * len(files) + 0.35)
    gs = fig.add_gridspec(len(files), len(cols) + 1, width_ratios=[1] * len(cols) + [0.05], wspace=0.04, hspace=0.06)
    im = None
    for i, f in enumerate(files):
        Z = np.load(f)
        for j, (k, name) in enumerate(cols):
            ax = fig.add_subplot(gs[i, j])
            if k == "rgb":
                ax.imshow(Z["rgb"], interpolation="bilinear")
                S.clean(ax)
                ax.text(-0.04, 0.5, f"{names[i] if i < len(names) else ''}\nt = {float(Z['t']):.0f} s",
                        transform=ax.transAxes, ha="right", va="center", fontsize=7, color=S.INK)
            else:
                X = Z[k]
                X = S.dilate(X, 1) if k.startswith("seyrek") else X
                im = S.show_depth(ax, X)
            if i == 0:
                ax.set_title(name, fontsize=7.5, color=S.INK)
    cax = fig.add_subplot(gs[:, -1])
    S.depth_colorbar(fig, im, None, cax=cax)
    S.save(fig, "cf_depth_panels", width="double", section="Experiments / qualitative depth (CitrusFarm)",
           caption=("Four CitrusFarm frames of 01_13B (straight row, U-turn, close range with many depth edges, far range; "
                    "time from the start of the recording in the row label): RGB, Stereo (ZED), Sparse LiDAR with 1 and "
                    "with 10 scans (wheel+IMU EKF poses, deskew, visibility check; pixels dilated 3x3 for visibility) and "
                    "the final method's fused depth from the 10-scan input, on one log color scale (1-25 m, white = no "
                    "depth). No ground truth exists on CitrusFarm."),
           source="results/cf_final_derinlik/kareler/01_<t>.npz (scripts/pg_harness/final_kareler.py)", status="final")


def make():
    R = _load()
    if R is None or not all(s in R for s, _ in SEQS):
        print("  fig_cf_depth: results/cf_final_derinlik/ozet.json missing; skipped")
    else:
        table(R)
        bars(R)
    panels()
