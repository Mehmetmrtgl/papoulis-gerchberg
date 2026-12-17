"""Re-renders the advisor figure package (scripts/sunum, spec A1-F) in the paper style: final method names and the
fixed palette, 8 pt text, T-RO widths, panel labels instead of titles, explanatory figure text moved to the caption.
The sunum plotting code is reused unchanged; only its style module (stil) and matplotlib's title / text calls are
redirected here."""
import os
import re
import sys

import matplotlib.axes
import numpy as np
import matplotlib.figure

import style as S

SUNUM = os.path.join(S.KOK, "scripts", "sunum")
sys.path.insert(0, SUNUM)
import stil  # noqa: E402  (sunum style module)

# old arm key -> new method key
REMAP = {"seyrek1": "sparse", "seyrek10": "sparse10", "pg_son": "f1", "pg": "leaky", "zed": "zed", "gps": "gps",
         "lidar_icp": "icp"}
for old, new in REMAP.items():
    stil.RENK[old] = S.col(new) if new != "gps" else S.INK
    stil.ETIKET[old] = S.lab(new)
    stil.CIZGI[old] = S.ls(new) if new != "gps" else "-"
    stil.ISARET[old] = S.mk(new)
stil.ETIKET["nn"] = S.lab("nearest")
stil.RENK["ara"] = S.col("interp")
stil.ETIKET["ara"] = S.lab("interp")

# text-level renaming (exact phrases first, longest first)
RENAME = [
    ("LiDAR only (LU=1)", "Nearest-LiDAR fill"), ("ZED (visual)", "Stereo (ZED)"),
    ("PG default (visual)", "Baseline PG (leaky)"), ("(PG default)", "(baseline)"),
    ("Horizontal path-length ratio (odometry / GPS)", "Path-length ratio (odom. / GPS)"),
    ("LiDAR only\n(LU=1)", "Nearest-LiDAR\nfill"), ("LiDAR only (nearest, LU=1)", "Nearest-LiDAR fill"),
    ("LiDAR only (nearest pixel)", "Nearest-LiDAR fill"), ("Linear interp.\n(reference)", "Linear\ninterp."),
    ("Sparse LiDAR (LU=10)", "Sparse LiDAR (10 scans)"), ("Sparse LiDAR (LU=1)", "Sparse LiDAR"),
    ("PG final filter", "Masked PG"), ("PG default filter", "Baseline PG (leaky)"),
    ("PG default arm", "Baseline PG (leaky)"), ("PG final arm", "Fused 1 scan"),
    ("PG default", "Baseline PG (leaky)"), ("PG final", "Fused 1 scan"),
    ("LU = 10", "10 scans"), ("LU=10", "10 scans"), ("LU = 1", "1 scan"), ("LU=1", "1 scan"),
    ("PG arm", "Baseline PG (leaky)"), ("ZED arm", "Stereo (ZED)"),
    ("Thesis init\n(inpaint)", "Inpaint init"), ("Thesis init", "Inpaint init"),
    ("none\n(thesis)", "none"), ("none (thesis)", "none"),
]
EXACT = {"ZED": "Stereo (ZED)", "ZED depth": "Stereo (ZED)", "pg": "Baseline PG (leaky)", "ZED = 0": "Stereo (ZED) = 0"}


def rename(s):
    if not isinstance(s, str) or not s:
        return s
    if s in EXACT:
        return EXACT[s]
    for a, b in RENAME:
        s = s.replace(a, b)
    s = re.sub(r"(?<![\w-])ZED(?![\w-]| \()", "Stereo (ZED)", s) if s.strip() in ("ZED",) else s
    return s


_letters = {}
_orig_set_title = matplotlib.axes.Axes.set_title


def _set_title(self, label, *a, **k):
    fig = self.figure
    n = _letters.get(id(fig), 0)
    _letters[id(fig)] = n + 1
    text = rename(label).replace("\n", ", ")
    S.panel(self, "abcdefghijklmnopqrstuvwxyz"[n], text if len(text) <= 26 else None)
    return None


matplotlib.axes.Axes.set_title = _set_title
matplotlib.figure.Figure.suptitle = lambda self, *a, **k: None

CURRENT = {}


def _finish(fig):
    """rename every text, drop long explanatory figure texts, snap the width to 3.5 / 7.16 in."""
    for t in list(fig.texts):
        if len(t.get_text()) > 30:
            CURRENT.setdefault("dropped", []).append(t.get_text())
            t.remove()
    for t in fig.findobj(match=lambda o: hasattr(o, "get_text") and hasattr(o, "set_text")):
        try:
            t.set_text(rename(t.get_text()))
        except Exception:
            pass
    from matplotlib.ticker import FixedFormatter, FuncFormatter
    for ax in fig.axes:
        for axis in (ax.xaxis, ax.yaxis):
            # mpl 3.5 stores set_*ticklabels as a FuncFormatter over a fixed list: re-set the renamed labels
            if isinstance(axis.get_major_formatter(), (FixedFormatter, FuncFormatter)):
                fmt, locs = axis.get_major_formatter(), axis.get_ticklocs()
                labs = [fmt(x, i) for i, x in enumerate(locs)]
                new = [rename(x) for x in labs]
                if axis is ax.xaxis and len(locs) >= 4:
                    import textwrap
                    new = ["\n".join(textwrap.fill(q, 10) for q in x.split("\n")) if isinstance(x, str) else x
                           for x in new]
                if any(labs) and new != labs:
                    axis.set_ticks(locs)
                    axis.set_ticklabels(new)
        for t in ax.get_xticklabels() + ax.get_yticklabels():
            t.set_fontsize(8)
        ax.xaxis.label.set_fontsize(8)
        ax.yaxis.label.set_fontsize(8)
        leg = ax.get_legend()
        if leg:
            for t in leg.get_texts():
                t.set_fontsize(8)
                t.set_text(rename(t.get_text()))
    for leg in fig.legends:
        for t in leg.get_texts():
            t.set_fontsize(8)
            t.set_text(rename(t.get_text()))
    w, h = fig.get_size_inches()
    width = "single" if w <= 4.6 else "double"
    target = S.SINGLE if width == "single" else S.DOUBLE
    if abs(w - target) > 0.01:
        fig.set_size_inches(target, h * (target / w) if width == "single" else h)
    if fig.legends:
        # mpl 3.5: constrained layout ignores figure legends; reserve a bottom band and put the legend there
        fig.set_constrained_layout(False)
        h_in = fig.get_figheight()
        cap = 4 if target > 5 else 2
        for l in list(fig.legends):
            if l._ncol > cap:   # re-create: mpl lays a legend out once, at construction
                hs, ls_ = l.legendHandles, [t.get_text() for t in l.get_texts()]
                l.remove()
                fig.legend(hs, ls_, ncol=cap, loc="lower center", fontsize=8, frameon=False)
        nrow = max(1, max(int(np.ceil(len(l.get_texts()) / max(l._ncol, 1))) for l in fig.legends))
        band = (0.16 * nrow + 0.08) / h_in
        for l in fig.legends:
            l.set_bbox_to_anchor((0.5, 0.0), transform=fig.transFigure)
            l._loc = 8
        import warnings
        with warnings.catch_warnings():
            warnings.simplefilter("ignore")
            fig.tight_layout(rect=(0, band, 1, 1), pad=0.3)
    else:
        fig.set_constrained_layout(True)
    return width


def _source(ad, kaynak):
    """English-neutral data source: the presentation script plus the result paths and files named in its (Turkish)
    source note."""
    toks = re.findall(r"results/[\w/\.\-\*{},<>]+|[\w\-]+\.(?:py|csv|json|npz|tum)\b", kaynak)
    seen = []
    for t in toks:
        t = t.rstrip(".,)")
        if t not in seen:
            seen.append(t)
    return f"scripts/sunum ({ad})" + (": " + ", ".join(seen) if seen else "")


def _kaydet(fig, ad, baslik, cikarim, kaynak, notlar=""):
    spec = PORT[ad]
    width = _finish(fig)
    cap = spec["caption"]
    dropped = CURRENT.pop("dropped", [])
    S.save(fig, spec["name"], width=width, section=spec["section"], caption=cap,
           source=_source(ad, kaynak), status=spec.get("status", "final"),
           notes="; ".join(["figure text moved to caption: " + d for d in dropped]))


def _tablo(ad, basliklar, satirlar):
    import csv
    d = os.path.join(S.TABLES, "csv")
    os.makedirs(d, exist_ok=True)
    with open(os.path.join(d, f"{ad}.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(basliklar)
        w.writerows(satirlar)


stil.kaydet = _kaydet
stil.tablo_yaz = _tablo

LEAK = "Leakage mechanism"
DEP = "Experiments / CitrusFarm depth (held-out rings)"
PORT = {
    "01_A1_depth_panels": dict(name="cf_depth_panels", section="Experiments / qualitative depth (CitrusFarm)",
        caption=("Four representative CitrusFarm frames (straight row, U-turn, close range with many depth edges, far "
                 "range; timestamps in the panel labels): RGB, Stereo (ZED) depth, Sparse LiDAR projection (1 scan, "
                 "pixels dilated 3x3 for visibility), Baseline PG (leaky) and Fused 1 scan, on one log color scale "
                 "(1-25 m, white = no depth). No ground truth exists on CitrusFarm.")),
    "02_A2_difference_maps": dict(name="leak_difference_maps", section=LEAK,
        caption=("(PG - ZED)/ZED on the frames of the qualitative figure: Baseline PG (leaky), the baseline with only "
                 "the masked low-pass filter added (10 scans), and Fused 1 scan. Gray contours outline ZED-invalid "
                 "pixels (no reference inside). The leak into ZED-valid pixels next to holes disappears with the "
                 "masked filter; the thin lines left are LiDAR pixels.")),
    "03_A3_lidar_overlay_uturn": dict(name="accum_lidar_overlay_uturn", section="Experiments / accumulation and pose source",
        caption=("LiDAR points over RGB in the middle of a U-turn: newest scan only (1 scan) and 10 scans transferred "
                 "with wheel odometry (color = scan age); bottom row: zoom where the 10-scan points spill into the sky "
                 "(gray line: sky boundary, 3 px inside). Wheel odometry misplaces older scans during the turn.")),
    "04_A4_lu_blind_slice": dict(name="accum_point_cap_slice", section="Supplement / implementation",
        caption=("Effect of the live point cap of the accumulation node (t = 525 s): LiDAR pixels with the cap (left) "
                 "and without it (right); black: pixels only present without the cap, a slice rotating with each "
                 "scan.")),
    "05_A5_orb_hole_edges": dict(name="leak_keypoints_hole_edges", section=LEAK,
        caption=("ORB keypoints extracted by RTAB-Map on the Baseline PG (leaky) depth (mask = published depth) and "
                 "ZED-invalid pixels (gray); right: zoom. Keypoints concentrate at hole edges, where the leaked depth "
                 "is.")),
    "06_B1_depth_accuracy_bars": dict(name="cf_depth_accuracy_bars", section=DEP,
        caption=("Depth error against held-out LiDAR rings on straight segments (development and test halves of "
                 "01_13B), 95% CIs from a frame-block bootstrap; linear interpolation is a hatched reference. Held-out "
                 "LiDAR is not ground truth.")),
    "07_B2_error_vs_range": dict(name="cf_error_vs_range", section=DEP,
        caption=("Median relative error against held-out LiDAR by range, test half, straight segments; shaded: 95% CI. "
                 "Held-out LiDAR is not ground truth.")),
    "08_B3_error_vs_lidar_distance": dict(name="cf_reach_lidar_distance", section="Experiments / LiDAR reach",
        caption=("CitrusFarm: median relative error against held-out LiDAR by distance to the nearest visible LiDAR "
                 "pixel, test half, straight segments, 95% CI; (a) 1-scan input, (b) 10-scan input with the live point "
                 "cap. All methods use the same input and points per panel; the share of points per bin is under each "
                 "label.")),
    "09_B4_keypoint_bias_path_ratio": dict(name="leak_bias_vs_path_ratio", section=LEAK,
        caption=("Signed depth bias at ORB keypoints for each hole-initialization setting (inpainting initialization, LiDAR "
                 "initialization, masked filter) next to the path-length ratio of the matching odometry runs: a "
                 "positive keypoint bias lengthens the path.")),
    "10_B5_error_maps": dict(name="cf_error_maps", section=DEP,
        caption=("Error on held-out ring points for two frames: Fused 1 scan vs nearest-LiDAR fill (absolute error, "
                 "log color). Held-out LiDAR is not ground truth.")),
    "11_B6_phase1_steps": dict(name="cf_phase1_steps", section="Method / design choices",
        caption=("Step-by-step change of the held-out error during method development (1 scan instead of 10, soft "
                 "re-imposition of ZED, rejected guided filter, iteration count), 95% CIs.")),
    "12_C1_leakage_vs_distance": dict(name="leak_vs_hole_distance", section=LEAK,
        caption=("|PG - ZED|/ZED on ZED-valid published pixels by distance to the nearest hole (a) and to the nearest "
                 "LiDAR pixel (b), for the baseline (LiDAR initialization), the masked filter and ZED initialization.")),
    "13_C2_keypoint_hole_distance": dict(name="leak_keypoint_hole_histogram", section=LEAK,
        caption=("Distance of ORB keypoints of the Baseline PG (leaky) arm to the nearest ZED-invalid pixel, against "
                 "all published ZED-valid pixels.")),
    "14_C3_bisection_path_ratio": dict(name="leak_bisection_path_ratio", section=LEAK,
        caption=("Bisection between the baseline and the final configuration: horizontal and 3D path-length ratio per "
                 "step.")),
    "15_D1_specific_force": dict(name="imu_specific_force", section="Setup / IMU frame",
        caption=("Mean accelerometer reading while stationary, transformed to base_link with the original and the "
                 "corrected ZED IMU chain; ticks: expected (0, 0, +9.81).")),
    "16_D2_gyro_vs_gps": dict(name="imu_gyro_vs_gps", section="Setup / IMU frame",
        caption=("ZED gyro z against the GPS yaw rate (2 m GPS segments), original vs corrected chain, with correlation "
                 "and slope.")),
    "17_D3_vertical_drift": dict(name="imu_vertical_drift", section="Setup / IMU frame",
        caption="Vertical drift over time for Stereo (ZED) and the PG arm with the original and the corrected IMU chain."),
    "18_E1_trajectories": dict(name="p2_trajectories", section="Experiments / leakage in odometry (Phase 2)",
        caption=("Phase 2 (01_13B): top-down trajectories of one representative run, GPS-RTK, Sparse LiDAR (1 and 10 "
                 "scans, track-loss points marked), Fused 1 scan, Baseline PG (leaky), Stereo (ZED); with a zoom on "
                 "the first 50 m.")),
    "19_E2_ape_paired": dict(name="p2_ape_paired", section="Experiments / leakage in odometry (Phase 2)",
        caption="Phase 2 (01_13B): horizontal APE per run and arm with paired lines (6 runs)."),
    "20_E3_ape_over_distance": dict(name="p2_ape_over_distance", section="Experiments / leakage in odometry (Phase 2)",
        caption="Phase 2 (01_13B): horizontal error over distance for one run, all arms that keep tracking."),
    "21_E4_keypoints_inliers": dict(name="p2_keypoints_inliers", section="Experiments / leakage in odometry (Phase 2)",
        caption=("Phase 2 (01_13B): valid-depth keypoints and inliers per frame over time, all arms; Sparse LiDAR "
                 "fails for lack of valid-depth keypoints.")),
    "22_E5_path_ratio": dict(name="p2_path_ratio", section="Experiments / leakage in odometry (Phase 2)",
        caption="Phase 2 (01_13B): horizontal path-length ratio per arm (mean, min-max over 6 runs)."),
    "23_E6_heading_error": dict(name="p2_heading_error", section="Experiments / leakage in odometry (Phase 2)",
        caption="Phase 2 (01_13B): heading error per segment type (turns, straights) and cumulative heading error."),
    "24_E7_t6_decomposition": dict(name="p2_horizontal_vertical_ape", section="Supplement / evaluation",
        caption="Horizontal and vertical APE components for the visual and ICP arms (earlier runs)."),
    "25_E8_icp_arms": dict(name="p2_icp_arms", section="Supplement / limitations",
        caption="LiDAR ICP arms (LiDAR, PG depth, matching variants): horizontal APE (earlier runs), as a limitation."),
}


def make():
    import sekil_a
    import sekil_b
    import sekil_c
    import sekil_d
    import sekil_e
    # a1 (cf_depth_panels) and b1 (cf_depth_accuracy_bars) are drawn by fig_cf_depth.py with the final method
    for mod, fns in ((sekil_a, "a2 a3 a4 a5"), (sekil_b, "b2 b3 b4 b5 b6"), (sekil_c, "c1 c2 c3"),
                     (sekil_d, "d1 d2 d3"), (sekil_e, "e1 e2 e3 e4 e5 e6 e7 e8")):
        for fn in fns.split():
            try:
                getattr(mod, fn)()
            except Exception as ex:  # keep going; report
                print(f"  FAILED {mod.__name__}.{fn}: {type(ex).__name__}: {ex}", flush=True)
