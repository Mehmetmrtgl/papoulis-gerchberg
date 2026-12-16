"""CitrusFarm odometry figures: trajectories, per-run APE (paired), tracking failures, RPE, keypoints/inliers over
time, scan-count x pose-source grid, short-window rotation of the pose sources."""
import numpy as np

import data
import style as S
from style import plt


def align_se3(e, g, tmax=0.05):
    """evo -a: SE(3) Umeyama on time-matched positions (no scale). Returns aligned e positions (N x 3)."""
    j = np.searchsorted(g[:, 0], e[:, 0])
    j = np.clip(j, 1, len(g) - 1)
    jj = np.where(np.abs(g[j - 1, 0] - e[:, 0]) < np.abs(g[j, 0] - e[:, 0]), j - 1, j)
    ok = np.abs(g[jj, 0] - e[:, 0]) <= tmax
    A, B = e[ok, 1:4], g[jj[ok], 1:4]
    ma, mb = A.mean(0), B.mean(0)
    U, _, Vt = np.linalg.svd((B - mb).T @ (A - ma))
    D = np.eye(3)
    D[2, 2] = np.sign(np.linalg.det(U @ Vt))
    R = U @ D @ Vt
    return (e[:, 1:4] - ma) @ R.T + mb


def _status(st):
    return "final" if st == "final" else "draft (grid runs, 6 per sequence; rebuild after final runs)"


def _present(T):
    keys = [k for k in data.ODOM_KEYS if all(k in t and t[k].get("ape") is not None for t in T)]
    return keys


def trajectories():
    fig = S.figure("double", 3.4)
    gs, lax = S.grid_with_legend(fig, 1, 2, leg=0.09, width_ratios=[1.15, 3])
    axs = [fig.add_subplot(gs[0, 0]), fig.add_subplot(gs[0, 1])]
    src = []
    for ax, seq, letter in zip(axs, ("01", "04"), "ab"):
        runs, arms, st, T = data.odom_table(seq)
        keys = _present(T)
        main = "f10wi"
        apes = np.array([t[main]["ape"] for t in T])
        r = int(np.argmin(np.abs(apes - apes.mean())))
        run = runs[r]
        g = None
        for k in keys:
            e, g = data.traj(run, arms[k])
            p = align_se3(e, g)
            ax.plot(p[:, 0], p[:, 1], color=S.col(k), ls=S.ls(k), lw=0.9, zorder=3 if k == main else 2)
        ax.plot(g[:, 1], g[:, 2], color=S.col("gps"), lw=3.0, zorder=1, solid_capstyle="round")
        ax.plot(g[0, 1], g[0, 2], marker="o", color=S.INK, ms=4, zorder=4)
        ax.set_aspect("equal", adjustable="datalim")
        ax.set_xlabel("x (m)")
        ax.set_ylabel("y (m)")
        S.panel(ax, letter, f"{data.SEQ[seq]}, run {run}")
        src.append(f"{data.SEQ[seq]}: {run} (horizontal APE of {S.lab(main)} closest to the mean over {len(runs)} runs)")
    S.legend_methods(lax, ["gps"] + keys, ncol=4, markers=False)
    missing = [S.lab(k) for k in data.ODOM_KEYS if k not in keys]
    S.save(fig, "odom_trajectories", width="double", section="Experiments / CitrusFarm odometry",
           caption=("Top-down trajectories on 01_13B (a) and 04_13D (b) for one representative run each, aligned to "
                    "GPS-RTK with an SE(3) fit (no scale) as in the APE evaluation; GPS-RTK is the thick gray line, the "
                    "dot marks the start."),
           source="; ".join(src) + "; results/<run>/degerlendirme/*_odom_temiz.tum, gps_fix_odometry.tum",
           status=_status(st), notes=("missing arms until the final runs: " + ", ".join(missing)) if missing else "")


def per_run():
    fig = S.figure("double", 3.8)
    gs, lax = S.grid_with_legend(fig, 2, 4, leg=0.12)
    src, st_all = [], []
    for row, seq in enumerate(("01", "04")):
        runs, arms, st, T = data.odom_table(seq)
        st_all.append(st)
        keys = _present(T) or [k for k in data.ODOM_KEYS if k in arms]
        x = np.arange(len(keys))
        quant = [("ape", "Horizontal APE (m)"), ("loss", "Tracking losses"), ("ot", "RPE transl. (%)"),
                 ("yo", "RPE heading (°/10 m)")]
        for c, (q, ylab) in enumerate(quant):
            ax = fig.add_subplot(gs[row, c])
            V = np.full((len(T), len(keys)), np.nan)
            for i, t in enumerate(T):
                for j, k in enumerate(keys):
                    v = t.get(k)
                    if v is None:
                        continue
                    V[i, j] = {"ape": v.get("ape"), "loss": v.get("kayip_bolum"),
                               "ot": (v.get("rpe") or {}).get("ot"), "yo": (v.get("rpe") or {}).get("yon")}[q] or np.nan
            for i in range(len(T)):
                ax.plot(x, V[i], color=S.GRAY3, lw=0.6, zorder=1)
            for j, k in enumerate(keys):
                ax.scatter(np.full(len(T), x[j]), V[:, j], s=10, color=S.col(k), marker=S.mk(k), zorder=3,
                           edgecolor="white", linewidth=0.3)
                ax.plot([x[j] - 0.25, x[j] + 0.25], [np.nanmean(V[:, j])] * 2, color=S.INK, lw=1.0, zorder=4)
            ax.set_xticks(x)
            ax.set_xticklabels([])
            ax.set_xlim(-0.5, len(keys) - 0.5)
            ax.set_ylabel(ylab)
            ax.grid(axis="x", visible=False)
            if q == "loss":
                ax.set_ylim(-0.08 * max(1, np.nanmax(V)) - 0.5, max(1, np.nanmax(V)) * 1.1 + 0.5)
            S.panel(ax, "abcdefgh"[row * 4 + c], data.SEQ[seq] if c == 0 else None)
        src.append(f"{data.SEQ[seq]}: {', '.join(runs)}")
    S.legend_methods(lax, keys, ncol=len(keys), lines=False)
    st = "final" if all(s == "final" for s in st_all) else "draft"
    S.save(fig, "odom_per_run", width="double", section="Experiments / CitrusFarm odometry",
           caption=("Per-run results on 01_13B (a-d) and 04_13D (e-h): horizontal APE, number of tracking-loss "
                    "segments, and RPE over 10 m segments (translation, heading). Gray lines join the same run (all "
                    "arms run simultaneously on the same bag replay); black bars are means."),
           source="; ".join(src) + "; cozunurluk_ozet.kosu (bolumler.csv, RPE on each arm's valid segments)",
           status=_status(st))


def keypoints_inliers():
    seq = "04"
    runs, arms, st, T = data.odom_table(seq)
    keys = [k for k in data.ODOM_KEYS if k in arms]
    apes = np.array([t["f10wi"]["ape"] for t in T])
    run = runs[int(np.argmin(np.abs(apes - apes.mean())))]
    O = data.odom_info(run)
    if O is None:
        S.placeholder("odom_keypoints_inliers_04", width="double", section="Experiments / mechanism",
                      caption="Valid-depth keypoints and PnP inliers per frame over time on 04_13D.",
                      source=run, reason="odom_bilgi.npz missing (run scripts/analiz/odom_bilgi.py)")
        return
    fig = S.figure("double", 3.0)
    gs, lax = S.grid_with_legend(fig, 2, 1, leg=0.16)
    axs = [fig.add_subplot(gs[0, 0])]
    axs.append(fig.add_subplot(gs[1, 0], sharex=axs[0]))
    t0 = min(O[a][0, 0] for a in arms.values() if a in O)

    def smooth(y, w=31):
        from scipy.ndimage import median_filter
        return median_filter(y, size=w, mode="nearest")
    for k in keys:
        a = arms[k]
        if a not in O:
            continue
        d = O[a]
        t = d[:, 0] - t0
        m = t > 1.0
        axs[0].plot(t[m], smooth(d[m, 2]), color=S.col(k), ls=S.ls(k), lw=0.8)
        axs[1].plot(t[m], smooth(d[m, 3]), color=S.col(k), ls=S.ls(k), lw=0.8)
        lost = (d[:, 1] > 0) & m
        if lost.any():
            axs[1].plot(t[lost], np.full(lost.sum(), -25), "|", color=S.col(k), ms=5, mew=0.8, clip_on=False)
    axs[0].set_ylabel("Valid-depth\nkeypoints")
    axs[1].set_ylabel("PnP inliers")
    axs[1].set_xlabel("Time since start (s)")
    axs[1].set_ylim(-45, None)
    S.panel(axs[0], "a")
    S.panel(axs[1], "b")
    S.legend_methods(lax, keys, ncol=len(keys), markers=False)
    missing = [S.lab(k) for k in data.ODOM_KEYS if k not in keys]
    S.save(fig, "odom_keypoints_inliers_04", width="double", section="Experiments / mechanism",
           caption=("Valid-depth ORB keypoints (a) and PnP inliers (b) per frame on 04_13D, one run (running median "
                    "over 31 frames); ticks at the bottom of (b) mark frames where odometry was lost."),
           source=f"{run}/odom_bilgi.npz (odom_info_lite: features, inliers, lost)", status=_status(st),
           notes=("missing arms until the final runs: " + ", ".join(missing)) if missing else "")


def scan_pose_grid():
    fig = S.figure("double", 3.5)
    gs, lax = S.grid_with_legend(fig, 2, 2, leg=0.1)
    axs = [[fig.add_subplot(gs[r, c]) for c in range(2)] for r in range(2)]
    pose_arms = {"wheel": ("w5", "f10w"), "wheel+IMU": ("wi5", "f10wi"), "reference": ("ref5", "fref")}
    h8 = {"wheel": ("H5s", "H10s"), "wheel+IMU": ("H5@ti", "H10@ti"), "reference": ("H5@ref", "H10@ref")}
    for row, seq in enumerate(("01", "04")):
        J = data.grid_summary(seq)
        tab = dict(J["tablo"]) if not isinstance(J["tablo"], dict) else J["tablo"]
        H = data.h8_grid(seq)["girdi"]
        ax, bx = axs[row]
        for off, (pose, (a5, a10)) in zip((-0.06, 0, 0.06), pose_arms.items()):
            k = S.POSE[pose]
            y = [tab[data.GRID_ARMS[a]]["ape_kosular"] for a in (a5, a10)]
            m = [np.mean(v) for v in y]
            lo = [m[i] - min(y[i]) for i in range(2)]
            hi = [max(y[i]) - m[i] for i in range(2)]
            ax.errorbar(np.array([5, 10]) + off * 5, m, yerr=[lo, hi], color=S.col(k), ls=S.ls(k), marker=S.mk(k),
                        capsize=2, lw=1.0, ms=4)
            d = [H[h]["mae"] for h in h8[pose]]
            bx.plot(np.array([5, 10]) + off * 5, d, color=S.col(k), ls=S.ls(k), marker=S.mk(k), lw=1.0, ms=4)
        z = tab["zed"]["ape_kosular"]
        ax.axhspan(min(z), max(z), color=S.col("zed"), alpha=0.15, lw=0)
        ax.axhline(np.mean(z), color=S.col("zed"), ls=S.ls("zed"), lw=0.9)
        for a_ in (ax, bx):
            a_.set_xticks([5, 10])
            a_.set_xlim(3.8, 11.2)
        ax.set_ylabel("Horizontal APE (m)")
        bx.set_ylabel("Held-out MAE (m)")
        if row == 1:
            ax.set_xlabel("Accumulated scans")
            bx.set_xlabel("Accumulated scans")
        S.panel(ax, "ac"[row], f"{data.SEQ[seq]}, odometry")
        S.panel(bx, "bd"[row], f"{data.SEQ[seq]}, depth")
    from matplotlib.lines import Line2D
    h = [Line2D([], [], color=S.col(S.POSE[p]), ls=S.ls(S.POSE[p]), marker=S.mk(S.POSE[p]), ms=4) for p in pose_arms]
    from matplotlib.patches import Patch
    h.append((Patch(color=S.col("zed"), alpha=0.15, lw=0), Line2D([], [], color=S.col("zed"), ls=S.ls("zed"))))
    lax.legend(h, ["wheel poses", "wheel+IMU poses", "reference poses", S.lab("zed") + " (mean, min-max)"],
               loc="center", ncol=4)
    S.save(fig, "accum_scan_pose_grid", width="double", section="Experiments / accumulation and pose source",
           caption=("Scan count x pose source. (a, c) Horizontal APE of the fused arm with 5 and 10 accumulated scans "
                    "transferred with wheel, wheel+IMU or reference poses (mean, min-max over 6 runs; all arms in the "
                    "same runs, visibility check on); the shaded band is Stereo (ZED). (b, d) Mean absolute error "
                    "against held-out LiDAR rings for the same inputs (offline, H8 test; held-out LiDAR is not "
                    "ground truth)."),
           source=("results/teker_imu/ozet{01,04}.json (izgara_ozet.py, runs ti01_1..6, ti04_1..6); "
                   "results/microstrain/h8g_{01,04}.json (teker_imu_h8.sh + teker_imu_ozet.py, --gorunurluk 0.2)"),
           status="final")


def rotation_check():
    fig = S.figure("single", 2.3)
    ax = fig.subplots(1, 1)
    src = {"wheel": "teker", "wheel+IMU": "teker_imu", "reference": "basvuru"}
    comps = [("yuvarlanma_rms", "roll"), ("yunuslama_rms", "pitch"), ("yaw_zed_rms", "yaw")]
    xs, labels = [], []
    w = 0.26
    for si, seq in enumerate(("01", "04")):
        J = data.transfer_check(seq)
        for ci, (key, nm) in enumerate(comps):
            x0 = si * 3.6 + ci * 1.1
            for pi, (p, s) in enumerate(src.items()):
                k = S.POSE[p]
                v = J["kaynak"][s][key]
                ax.bar(x0 + (pi - 1) * w, v, w * 0.92, color=S.col(k), edgecolor="white", lw=0.3,
                       hatch="////" if p == "reference" else None)
            xs.append(x0)
            labels.append(nm)
        ax.text(si * 3.6 + 1.1, -0.17, data.SEQ[seq], transform=ax.get_xaxis_transform(), ha="center", va="top",
                fontsize=8, color=S.INK2)
    ax.set_xticks(xs)
    ax.set_xticklabels(labels)
    ax.set_ylabel("RMS error in 1 s (°)")
    ax.grid(axis="x", visible=False)
    from matplotlib.patches import Patch
    h = [Patch(color=S.col(S.POSE[p]), hatch="////" if p == "reference" else None) for p in src]
    ax.set_ylim(0, 3.9)
    ax.legend(h, ["wheel", "wheel+IMU", "reference"], loc="upper center", ncol=3)
    S.save(fig, "accum_rotation_1s", width="single", section="Experiments / accumulation and pose source",
           caption=("Rotation error of the pose sources over 1 s windows against the ZED gyroscope (roll, pitch from "
                    "the integrated body rates, yaw from the gyro z), 01_13B and 04_13D. Wheel odometry cannot observe "
                    "roll and pitch; adding the Microstrain IMU brings them to the level of the offline reference."),
           source="results/microstrain/aktarim_{01,04}.json (scripts/lu_ekf/aktarim_denetim.py)", status="final")


def make():
    trajectories()
    per_run()
    keypoints_inliers()
    scan_pose_grid()
    rotation_check()
