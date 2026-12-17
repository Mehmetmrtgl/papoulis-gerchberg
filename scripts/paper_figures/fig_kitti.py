"""KITTI channel study: can 16 LiDAR rings plus previous scans compete with 32 rings, without and with PG?
HDL-64E rings are selected from the raw (not motion-corrected) scans: 16 = r % 4 == 0, 32 = r % 2 == 0, "64" = the 56 rings
that are not held out; held-out rings r % 8 == 7 are in no input and serve as the depth reference (a reference, not ground
truth). Accumulation uses the final method's EKF (OXTS forward speed + angular rates), deskew and the visibility check.
Inputs (produced by scripts/kitti/, outside the repo, under KITTI_CIKTI = /home/mehmet/veri/kitti):
  derinlik/ozet.json   k_derinlik_ozet.py (block-bootstrap 95% CIs)
  panel/07_dok.npz     k_derinlik.py --dok (qualitative frames)
  odom/degerlendirme.json   k_odom_degerlendir.py (10 runs per sequence, all arms in the same replay)
Each figure is registered as 'waiting for data' until its input exists."""
import itertools
import json
import os

import numpy as np

import style as S

KITTI = os.environ.get("KITTI_CIKTI", "/home/mehmet/veri/kitti")
DEPTH = os.path.join(KITTI, "derinlik", "ozet.json")
ODOM = os.path.join(KITTI, "odom", "degerlendirme.json")
PANEL = os.path.join(KITTI, "panel", "07_dok.npz")
SEQS = ["05", "07", "09"]
K_RANGE = (2.0, 60.0)     # display depth range for KITTI panels (CitrusFarm uses 1-25 m)
SEQ_NAME = {"05": "KITTI 05", "07": "KITTI 07", "09": "KITTI 09"}
# depth arms (k_derinlik): style key, label
DEPTH_ARMS = [("stereo", "k_sgbm", "Stereo (SGBM)"),
              ("seyrek_16_1", "k_sparse", "Sparse 16"), ("seyrek_32_1", "k_sparse", "Sparse 32"),
              ("seyrek_64_1", "k_sparse", "Sparse 64"), ("seyrek_16_10", "k_sparse_acc", "Sparse 16 + 10 scans"),
              ("pg_16_1", "k_fused", "Fused 16"), ("pg_32_1", "k_fused", "Fused 32"), ("pg_64_1", "k_fused", "Fused 64"),
              ("pg_16_10", "k_fused_acc", "Fused 16 + 10 scans"), ("pg_16_10_gt", "k_ref", "Fused 16 + 10 (GT poses)")]
# odometry arms (bag), in display order
ODOM_ARMS = [("stereo", "k_sgbm", "Stereo"), ("seyrek_16_1", "k_sparse", "S16"), ("seyrek_32_1", "k_sparse", "S32"),
             ("seyrek_64_1", "k_sparse", "S64"), ("seyrek_16_10", "k_sparse_acc", "S16+10"),
             ("pg_16_1", "k_fused", "F16"), ("pg_32_1", "k_fused", "F32"), ("pg_64_1", "k_fused", "F64"),
             ("pg_16_10", "k_fused_acc", "F16+10")]
# channel axis: label, sparse arm, fused arm
CHANNELS = [("16", "seyrek_16_1", "pg_16_1"), ("16+2", "seyrek_16_2", "pg_16_2"),
            ("16+5", "seyrek_16_5", "pg_16_5"), ("16+10", "seyrek_16_10", "pg_16_10"),
            ("32", "seyrek_32_1", "pg_32_1"), ("64*", "seyrek_64_1", "pg_64_1")]
QUESTIONS = [("16 + 10 scans $-$ 32, without PG", "seyrek_16_10", "seyrek_32_1"),
             ("16 + 10 scans $-$ 32, with PG", "pg_16_10", "pg_32_1"),
             ("Fused 16 + 10 scans $-$ Sparse 32", "pg_16_10", "seyrek_32_1"),
             ("Fused 16 + 10 scans $-$ Sparse 64", "pg_16_10", "seyrek_64_1"),
             ("Fused 16 + 10 scans $-$ Stereo (SGBM)", "pg_16_10", "stereo")]
LOSS_MAX = 0.05
MIN_COV = 0.01        # error statistics are shown only where the arm covers >= 1% of the point set
DEPTH_SRC = ("/home/mehmet/veri/kitti/derinlik/ozet.json (scripts/kitti/k_derinlik.py + k_derinlik_ozet.py; held-out rings "
             "r%8==7, sequences 05, 07, 09)")
ODOM_SRC = ("/home/mehmet/veri/kitti/odom/degerlendirme.json (scripts/kitti/k_odom_degerlendir.py; RTAB-Map rgbd_odometry "
            "with the CitrusFarm settings, no IMU; 10 runs per sequence)")


def _depth():
    return json.load(open(DEPTH)) if os.path.isfile(DEPTH) else None


def _odom():
    return json.load(open(ODOM)) if os.path.isfile(ODOM) else None


def sign_p(d):
    from math import comb
    d = [x for x in d if x != 0]
    n, k = len(d), sum(x < 0 for x in d)
    if n == 0:
        return 1.0
    t = min(k, n - k)
    return min(1.0, 2 * sum(comb(n, i) for i in range(t + 1)) / 2 ** n)


def perm_p(d):
    d = np.asarray(d, float)
    flips = np.array(list(itertools.product([1, -1], repeat=len(d))))
    return float(np.mean(np.abs((flips * d).mean(1)) >= abs(d.mean()) - 1e-12))


def dstat(Dz, kol, kume="tum", grup="birleşik"):
    return Dz["sonuc"][grup].get(f"{kol}|{kume}")


def odom_vals(O, seq, kol, m, loss_ok=False):
    out = []
    for run, R in sorted(O.get(seq, {}).items()):
        v = R.get(kol, {})
        if v.get(m) is None:
            out.append(None)
            continue
        if loss_ok and v.get("kayip_pay", 1) > LOSS_MAX:
            out.append(None)
            continue
        out.append(v[m])
    return out


def _mean(v):
    v = [x for x in v if x is not None]
    return (float(np.mean(v)), float(min(v)), float(max(v)), len(v)) if v else None


def has_err(st):
    return st is not None and st["n"] > 0 and st["kapsam"] >= MIN_COV


def _ci(st, m, f=1.0):
    lo, hi = st[m + "_ga"]
    return st[m] * f, (st[m] - lo) * f, (hi - st[m]) * f


def _placeholder(name, width, section, caption, source, reason):
    S.placeholder(name, width=width, section=section, caption=caption, source=source, reason=reason)


# ------------------------------------------------------------------------------------------------------------- figures
def channel_study(Dz, O):
    """(a-c) depth vs channel configuration, (d-f) odometry KITTI t_err per sequence."""
    fig = S.figure("double", 4.4)
    gs, lax = S.grid_with_legend(fig, 2, 3, leg=0.2)
    x = np.arange(len(CHANNELS))
    labs = [c[0] for c in CHANNELS]
    panels = [("kapsam", "tum", "Coverage (%)", 100, ["k_sparse"], "coverage"),
              ("ort", "tum", "Mean |error| (m)", 1, ["k_fused"], "all points"),
              ("ort", "uzak", "Mean |error| (m)", 1, ["k_fused"], "away from LiDAR")]
    for c, (m, kume, ylab, f, fams, ptxt) in enumerate(panels):
        ax = fig.add_subplot(gs[0, c])
        if m != "kapsam" and kume != "uzak":
            st = dstat(Dz, "stereo", kume)
            if st:
                ax.axhline(st[m] * f, color=S.col("k_sgbm"), ls=S.ls("k_sgbm"), lw=0.9)
        if kume == "uzak":
            # the away-from-LiDAR set differs per input: SGBM on each input's own set (open markers)
            ys = []
            for ch in CHANNELS:
                R_, n_ = ch[2].split("_")[1:3]
                st = dstat(Dz, "stereo", f"uzak_{R_}_{n_}_ekf")
                ys.append(st[m] * f if st else np.nan)
            ax.plot(x, ys, ls="none", marker=S.mk("k_sgbm"), ms=4, mfc="white", mec=S.col("k_sgbm"), mew=0.9)
        for fam in fams:
            idx = 1 if fam == "k_sparse" else 2
            y, lo, hi = [], [], []
            for ch in CHANNELS:
                st = dstat(Dz, ch[idx], kume)
                if st is None or (m != "kapsam" and not has_err(st)):
                    y.append(np.nan); lo.append(0); hi.append(0)
                    continue
                v, a, b = _ci(st, m, f)
                y.append(v); lo.append(a); hi.append(b)
            ax.errorbar(x, y, yerr=[lo, hi], color=S.col(fam), ls="none", marker=S.mk(fam), ms=4, capsize=1.5, lw=0.8)
            acc = [i for i, ch in enumerate(CHANNELS) if "+" in ch[0]]
            ax.plot([0] + acc, [y[0]] + [y[i] for i in acc], color=S.col(fam), lw=0.8, ls=S.ls(fam))
        ax.set_xticks(x)
        ax.set_xticklabels(labs)
        ax.set_xlabel("Rings (+ accumulated scans)")
        ax.set_ylabel(ylab)
        ax.grid(axis="x", visible=False)
        S.panel(ax, "abc"[c], ptxt)
    odo_x = [("16", "seyrek_16_1", "pg_16_1"), ("16+10", "seyrek_16_10", "pg_16_10"),
             ("32", "seyrek_32_1", "pg_32_1"), ("64*", "seyrek_64_1", "pg_64_1")]
    xo = np.arange(len(odo_x))
    for c, seq in enumerate(SEQS):
        ax = fig.add_subplot(gs[1, c])
        if O is None or seq not in O or not O[seq]:
            ax.text(0.5, 0.5, "odometry pending", transform=ax.transAxes, ha="center", color=S.INK2)
            S.panel(ax, "def"[c], SEQ_NAME[seq])
            continue
        z = _mean(odom_vals(O, seq, "stereo", "kitti_t_yuzde"))
        if z:
            ax.axhspan(z[1], z[2], color=S.col("k_sgbm"), alpha=0.15, lw=0)
            ax.axhline(z[0], color=S.col("k_sgbm"), ls=S.ls("k_sgbm"), lw=0.9)
        for fam, idx, dx in (("k_sparse", 1, -0.08), ("k_fused", 2, 0.08)):
            y, lo, hi = [], [], []
            for ch in odo_x:
                s = _mean(odom_vals(O, seq, ch[idx], "kitti_t_yuzde"))
                y.append(s[0] if s else np.nan)
                lo.append(s[0] - s[1] if s else 0)
                hi.append(s[2] - s[0] if s else 0)
            for i, ch in enumerate(odo_x):
                k = fam if i != 1 else ("k_sparse_acc" if fam == "k_sparse" else "k_fused_acc")
                kp = _mean(odom_vals(O, seq, ch[idx], "kayip_pay"))
                lost = kp is not None and kp[0] > LOSS_MAX
                ax.errorbar(xo[i] + dx, y[i], yerr=[[lo[i]], [hi[i]]], color=S.col(k), marker=S.mk(k), ms=4,
                            capsize=1.5, lw=0.8, ls="none", mfc="white" if lost else S.col(k), mew=0.9)
        ax.set_xticks(xo)
        ax.set_xticklabels([c_[0] for c_ in odo_x])
        ax.set_xlabel("Rings (+ accumulated scans)")
        ax.set_ylabel("KITTI translational error (%)")
        ax.set_yscale("log")
        from matplotlib.ticker import FixedLocator, FormatStrFormatter, NullFormatter
        ax.yaxis.set_major_locator(FixedLocator([1, 2, 3, 5, 10, 20, 50, 100]))
        ax.yaxis.set_major_formatter(FormatStrFormatter("%g"))
        ax.yaxis.set_minor_formatter(NullFormatter())
        ax.grid(axis="x", visible=False)
        S.panel(ax, "def"[c], SEQ_NAME[seq])
    from matplotlib.lines import Line2D
    from matplotlib.patches import Patch
    keys = ["k_sparse", "k_sparse_acc", "k_fused", "k_fused_acc"]
    h = [(Patch(color=S.col("k_sgbm"), alpha=0.15, lw=0), Line2D([], [], color=S.col("k_sgbm"), ls=S.ls("k_sgbm")))] + \
        [Line2D([], [], color=S.col(k), ls="none", marker=S.mk(k), ms=4) for k in keys]
    lax.legend(h, ["Stereo (SGBM)", "Sparse LiDAR", "Sparse LiDAR + previous scans", "Fused (PG)",
                   "Fused + previous scans (final)"], loc="center", ncol=3)
    st = "final" if O is not None and all(O.get(s) for s in SEQS) else "draft"
    S.save(fig, "kitti_channel_study", width="double", section="Experiments / KITTI channel study",
           caption=("KITTI channel study: 16 HDL-64E rings with 1, 2, 5 or 10 accumulated scans against 32 and 56 rings "
                    "(the held-out rings r mod 8 = 7 are excluded from every input; 64* = the 56 other rings). "
                    "(a) Coverage of the held-out LiDAR points by the sparse input; (b, c) mean absolute depth error "
                    "of the fused depth against the held-out points, over all points and over points more than 2 px from "
                    "the input LiDAR (horizontal line: SGBM; in (c) the point set depends on the input, and SGBM is shown on each "
                    "input's own set as open diamonds; "
                    "whiskers: 95% block-bootstrap intervals over 2 s blocks; held-out LiDAR is a reference, not ground "
                    "truth). (d-f) KITTI translational error (100-800 m segments) of RTAB-Map visual odometry per sequence, "
                    "mean and range over 10 runs, log scale; open markers: track lost for more than 5% of the time, error over the "
                    "segments with valid poses only; band: SGBM. Accumulation uses the final method's EKF poses (OXTS "
                    "forward speed and angular rates), deskew and the visibility check."),
           source=DEPTH_SRC + "; " + ODOM_SRC, status=st,
           notes="" if st == "final" else "odometry panels pending")


def depth_accuracy(Dz):
    fig = S.figure("double", 4.4)
    gs, lax = S.grid_with_legend(fig, 3, 3, leg=0.18)
    rows = [("medyan", "Median |rel. error| (%)", 100), ("ort", "Mean |error| (m)", 1), ("kapsam", "Coverage (%)", 100)]
    sets = [("tum", "All held-out points"), ("uzak", "Away from input LiDAR (> 2 px)"), ("orb", "ORB keypoints")]
    for c, (kume, name) in enumerate(sets):
        for r, (m, ylab, f) in enumerate(rows):
            ax = fig.add_subplot(gs[r, c])
            for i, (kol, k, lab) in enumerate(DEPTH_ARMS):
                kk = kume
                if kol == "stereo" and kume == "uzak":
                    kk = "uzak_16_10_ekf"            # SGBM on the points away from the final arm's input
                st = dstat(Dz, kol, kk)
                if st is None or (m != "kapsam" and not has_err(st)):
                    continue
                v, a, b = _ci(st, m, f)
                hatch = "////" if (kol == "stereo" and kume == "uzak") else None
                ax.bar(i, v, 0.78, color="white" if hatch else S.col(k), edgecolor=S.col(k), hatch=hatch,
                       lw=0.8 if hatch else 0)
                ax.errorbar(i, v, yerr=[[a], [b]], color=S.INK, lw=0.7, capsize=1.5)
            ax.set_xticks([])
            ax.grid(axis="x", visible=False)
            if c == 0:
                ax.set_ylabel(ylab)
            S.panel(ax, "abcdefghi"[r * 3 + c], name if r == 0 else None)
    from matplotlib.patches import Patch
    keys = ["k_sgbm", "k_sparse", "k_sparse_acc", "k_fused", "k_fused_acc", "k_ref"]
    h = [Patch(color=S.col(k)) for k in keys]
    lab = ["Stereo (SGBM)", "Sparse 16 / 32 / 64 (1 scan)", "Sparse 16 + 10 scans", "Fused 16 / 32 / 64 (1 scan)",
           "Fused 16 + 10 scans (final)", "Fused 16 + 10 scans (GT poses, reference)"]
    lax.legend(h, lab, loc="center", ncol=3)
    b = Dz["bilgi"]
    nfr = sum(v["kare"] for v in b.values())
    S.save(fig, "kitti_depth_accuracy", width="double", section="Experiments / KITTI depth",
           caption=("KITTI depth against the held-out HDL-64E rings (r mod 8 = 7; deskewed with GT poses, occluded "
                    f"points removed; {nfr} frames of sequences {', '.join(sorted(b))}). Bars left to right: SGBM, Sparse "
                    "16 / 32 / 64, Sparse 16 + 10 scans, Fused 16 / 32 / 64, Fused 16 + 10 scans, Fused 16 + 10 scans "
                    "with GT poses. Columns: all held-out points; points more than 2 px from the arm's input LiDAR (SGBM "
                    "hatched, on the set of the final arm); ORB keypoints selected on each arm's valid depth. Whiskers: "
                    "95% block-bootstrap intervals (2 s blocks). Sparse 1-scan inputs cover almost none of the held-out "
                    "points by construction; error bars are drawn only where an arm covers at least 1% of the point set. "
                    "Held-out LiDAR is a reference, not ground truth."),
           source=DEPTH_SRC, status="final")


def reach(Dz):
    bins = ["0-1", "1-2", "2-3", "3-5", "5-10", "10-20", ">20"]
    fig = S.figure("double", 2.8)
    gs, lax = S.grid_with_legend(fig, 1, 2, leg=0.24)
    arms = [("pg_16_1", "k_fused", (0, (5, 2))), ("pg_16_10", "k_fused_acc", "-"), ("pg_32_1", "k_fused", (0, (1, 1))),
            ("pg_64_1", "k_fused", (0, (3, 1, 1, 1)))]
    for c, (m, ylab, f) in enumerate((("medyan", "Median |rel. error| (%)", 100), ("ort", "Mean |error| (m)", 1))):
        ax = fig.add_subplot(gs[0, c])
        for kol, k, ls_ in arms:
            y = [(dstat(Dz, kol, f"uzaklik_{b_}") or {}).get(m, np.nan) for b_ in bins]
            ys = [(dstat(Dz, "stereo@" + kol, f"uzaklik_{b_}") or {}).get(m, np.nan) for b_ in bins]
            ax.plot(range(len(bins)), np.array(y, float) * f, color=S.col(k), ls=ls_, marker=S.mk(k), ms=3)
            ax.plot(range(len(bins)), np.array(ys, float) * f, color=S.col("k_sgbm"), ls=ls_, lw=0.7, marker=S.mk("k_sgbm"),
                    ms=2.5, mfc="white")
        ax.set_xticks(range(len(bins)))
        ax.set_xticklabels(bins)
        ax.set_xlabel("Distance to the nearest input LiDAR pixel (px)")
        ax.set_ylabel(ylab)
        S.panel(ax, "ab"[c])
    from matplotlib.lines import Line2D
    h = [Line2D([], [], color=S.col(k), ls=ls_, marker=S.mk(k), ms=3) for _, k, ls_ in arms] + \
        [Line2D([], [], color=S.col("k_sgbm"), lw=0.7, marker=S.mk("k_sgbm"), ms=2.5, mfc="white")]
    lax.legend(h, ["Fused 16", "Fused 16 + 10 scans", "Fused 32", "Fused 64 (56)",
                   "SGBM on the same points (line style of the fused arm)"], loc="center", ncol=3)
    S.save(fig, "kitti_reach", width="double", section="Experiments / KITTI depth",
           caption=("KITTI: depth error against the held-out rings by distance to the nearest input LiDAR pixel, on points "
                    "where SGBM is also valid; SGBM (open markers) is evaluated on exactly the points of each fused arm."),
           source=DEPTH_SRC + " (distance-to-LiDAR bins)", status="final")


def panels(Z):
    frames = sorted({k.split("|")[0] for k in Z.files}, key=int)
    fr = frames[len(frames) // 2]
    g = lambda k: Z[f"{fr}|{k}"].astype(np.float32)  # noqa: E731
    rgb = Z[f"{fr}|rgb"]
    vk, uk = Z[f"{fr}|kaynak"]
    gk = Z[f"{fr}|kaynak_g"]
    items = [("RGB (left camera)", None), ("Stereo (SGBM)", g("stereo")),
             ("Sparse 16, 1 scan (dilated)", S.dilate(g("seyrek_16_1"), 1)),
             ("Sparse 16 + 10 scans (dilated)", S.dilate(g("seyrek_16_10"), 1)),
             ("Sparse 32, 1 scan (dilated)", S.dilate(g("seyrek_32_1"), 1)), ("Fused 16 + 10 scans (final)", g("pg_16_10")),
             ("Fused 32, 1 scan", g("pg_32_1")), ("Held-out points: |error| of Fused 16 + 10 scans", None)]
    fig = S.figure("double", 4.6)
    gs = fig.add_gridspec(4, 3, width_ratios=[1, 1, 0.05])
    im = None
    for n, (lab, D) in enumerate(items):
        ax = fig.add_subplot(gs[n // 2, n % 2])
        if n == 0:
            ax.imshow(rgb)
            S.clean(ax)
        elif n == 7:
            ax.imshow(rgb.mean(axis=2), cmap="gray", vmin=0, vmax=400)
            e = np.abs(g("pg_16_10")[vk, uk] - gk)
            sc = ax.scatter(uk, vk, c=np.clip(e, 0, 2), s=0.6, cmap=S.ERR_CMAP, vmin=0, vmax=2, lw=0)
            S.clean(ax)
            ax.set_xlim(0, rgb.shape[1])
            ax.set_ylim(rgb.shape[0], 0)
        else:
            im = S.show_depth(ax, D, rng=K_RANGE)
        S.panel(ax, "abcdefgh"[n], lab)
    cax = fig.add_subplot(gs[0:3, 2])
    cb0 = S.depth_colorbar(fig, im, None, cax=cax)
    cb0.set_ticks([2, 5, 10, 20, 50])
    cb0.set_ticklabels(["2", "5", "10", "20", "50"])
    cax2 = fig.add_subplot(gs[3, 2])
    cb = fig.colorbar(sc, cax=cax2)
    cb.set_label("|error| (m)", color=S.INK2)
    cb.outline.set_visible(False)
    S.save(fig, "kitti_depth_panels", width="double", section="Experiments / qualitative depth (KITTI)",
           caption=(f"KITTI 07, frame {fr}: left image, SGBM, sparse inputs (16 rings; 16 rings with 10 accumulated scans; "
                    "32 rings), fused depth from 16 rings + 10 scans (final method) and from 32 rings, and the absolute "
                    "error of the final method at the held-out LiDAR points (r mod 8 = 7, clipped at 2 m)."),
           source="/home/mehmet/veri/kitti/panel/07_dok.npz (k_derinlik.py --dok)", status="final")


def odometry_runs(O):
    fig = S.figure("double", 3.8)
    gs, lax = S.grid_with_legend(fig, 2, 3, leg=0.18)
    for r, (m, ylab) in enumerate((("ape_yatay", "Horizontal APE (m)"), ("kitti_t_yuzde", "KITTI transl. error (%)"))):
        for c, seq in enumerate(SEQS):
            ax = fig.add_subplot(gs[r, c])
            runs = sorted(O.get(seq, {}))
            V = np.full((len(runs), len(ODOM_ARMS)), np.nan)
            for i, run in enumerate(runs):
                for j, (kol, _, _) in enumerate(ODOM_ARMS):
                    v = O[seq][run].get(kol, {})
                    if v.get(m) is not None and v.get("kayip_pay", 1) <= LOSS_MAX:
                        V[i, j] = v[m]
            x = np.arange(len(ODOM_ARMS))
            for i in range(len(runs)):
                ax.plot(x, V[i], color=S.GRAY3, lw=0.5, zorder=1)
            for j, (kol, k, _) in enumerate(ODOM_ARMS):
                ax.scatter(np.full(len(runs), x[j]), V[:, j], s=9, color=S.col(k), marker=S.mk(k), zorder=3,
                           edgecolor="white", linewidth=0.3)
                if np.isfinite(V[:, j]).any():
                    ax.plot([x[j] - 0.3, x[j] + 0.3], [np.nanmean(V[:, j])] * 2, color=S.INK, lw=1.0, zorder=4)
                n_lost = int(np.sum(~np.isfinite(V[:, j])))
                if n_lost and r == 0:
                    kp = _mean(odom_vals(O, seq, kol, "kayip_pay"))
                    lab_ = (f"lost\n{100 * kp[0]:.0f}%" if n_lost == len(runs) and kp else f"{n_lost}/{len(runs)}\nlost")
                    ax.text(x[j], 0.99, lab_, transform=ax.get_xaxis_transform(), ha="center", va="top",
                            color=S.INK2, fontsize=5.5, linespacing=0.95)
            ax.set_xticks(x)
            ax.set_xticklabels([a[2] for a in ODOM_ARMS] if r == 1 else [], rotation=60, ha="right", fontsize=7)
            ax.set_xlim(-0.6, len(ODOM_ARMS) - 0.4)
            ax.set_ylabel(ylab if c == 0 else "")
            ax.grid(axis="x", visible=False)
            S.panel(ax, "abcdef"[r * 3 + c], SEQ_NAME[seq] if r == 0 else None)
    S.legend_methods(lax, ["k_sgbm", "k_sparse", "k_sparse_acc", "k_fused", "k_fused_acc"], lines=False, ncol=3)
    S.save(fig, "kitti_odometry", width="double", section="Experiments / KITTI odometry",
           caption=("KITTI odometry per run (10 runs per sequence; all arms on the same bag replay, gray lines join a "
                    "replay; black bars: means). S = sparse LiDAR, F = fused (PG), number = rings, +10 = 10 accumulated "
                    "scans. Runs where an arm loses track for more than 5% of the time are not plotted; the label above the "
                    "axis gives the mean share of lost time (or the number of such runs)."),
           source=ODOM_SRC, status="final")


def trajectories(O):
    import k_traj
    fig = S.figure("double", 3.2)
    gs, lax = S.grid_with_legend(fig, 1, 3, leg=0.2)
    show = [("stereo", "k_sgbm"), ("seyrek_32_1", "k_sparse"), ("seyrek_16_10", "k_sparse_acc"), ("pg_32_1", "k_fused"),
            ("pg_16_10", "k_fused_acc")]
    src = []
    for c, seq in enumerate(SEQS):
        ax = fig.add_subplot(gs[0, c])
        runs = sorted(O.get(seq, {}))
        a = np.array([O[seq][r_].get("pg_16_10", {}).get("ape_yatay", np.nan) for r_ in runs], float)
        run = runs[int(np.nanargmin(np.abs(a - np.nanmean(a))))]
        G = k_traj.gt_xy(seq)
        ax.plot(G[:, 0], G[:, 1], color=S.col("k_gt"), lw=3.0, zorder=1, solid_capstyle="round")
        for kol, k in show:
            P = k_traj.aligned_xy(seq, run, kol)
            if P is not None:
                ax.plot(P[:, 0], P[:, 1], color=S.col(k), ls=S.ls(k), lw=0.8, zorder=3 if k == "k_fused_acc" else 2)
        ax.plot(G[0, 0], G[0, 1], marker="o", color=S.INK, ms=3.5, zorder=4)
        ax.set_aspect("equal", adjustable="datalim")
        ax.set_xlabel("x (m)")
        ax.set_ylabel("y (m)" if c == 0 else "")
        S.panel(ax, "abc"[c], f"{SEQ_NAME[seq]}, {run}")
        src.append(f"{seq}: {run}")
    from matplotlib.lines import Line2D
    keys = ["k_gt", "k_sgbm", "k_sparse", "k_sparse_acc", "k_fused", "k_fused_acc"]
    labs = ["GT poses", "Stereo (SGBM)", "Sparse 32", "Sparse 16 + 10 scans", "Fused 32", "Fused 16 + 10 scans (final)"]
    h = [Line2D([], [], color=S.col(k), ls=S.ls(k), lw=3.0 if k == "k_gt" else 1.0) for k in keys]
    lax.legend(h, labs, loc="center", ncol=3)
    S.save(fig, "kitti_trajectories", width="double", section="Experiments / KITTI odometry",
           caption=("KITTI trajectories (top view) of one representative run per sequence (horizontal APE of the final arm "
                    "closest to its mean over 10 runs), each aligned to the GT poses with an SE(3) fit on its valid poses."),
           source="; ".join(src) + "; /home/mehmet/veri/kitti/odom/<run>/<arm>.tum", status="final")


# -------------------------------------------------------------------------------------------------------------- tables
def table_depth(Dz):
    rows = []
    for kume, name in (("tum", "All"), ("uzak", "Away from LiDAR"), ("orb", "ORB keypoints")):
        if rows:
            rows.append("---")
        first = True
        for kol, _, lab in DEPTH_ARMS:
            kk = "uzak_16_10_ekf" if (kol == "stereo" and kume == "uzak") else kume
            st = dstat(Dz, kol, kk)
            if st is None:
                continue
            if not has_err(st):
                cells = [f"{100 * st['kapsam']:.1f}", "---", "---", "---"]
            else:
                ci = lambda m, f, fmt: f"{fmt.format(st[m] * f)} [{fmt.format(st[m + '_ga'][0] * f)}, {fmt.format(st[m + '_ga'][1] * f)}]"  # noqa: E731,E501
                cells = [ci("kapsam", 100, "{:.1f}"), ci("medyan", 100, "{:.2f}"), ci("ort", 1, "{:.3f}"),
                         ci("sapma", 1, "{:+.3f}")]
            rows.append([name if first else "", lab + (" (on the final arm's set)" if kk != kume else "")] + cells)
            first = False
    S.latex_table("kitti_depth", ["Point set", "Method", "Cov. (\\%)", "Med. rel. (\\%)", "Mean $|e|$ (m)", "Bias (m)"],
                  rows, "KITTI depth against the held-out HDL-64E rings (sequences 05, 07, 09; 95\\% block-bootstrap "
                  "intervals over 2 s blocks).", "tab:kitti_depth", colspec="llrrrr",
                  notes="Held-out rings r mod 8 = 7 are in no input; they are a reference, not ground truth. 64 = the 56 "
                        "rings that are not held out. Accumulation: 10 scans, final method's EKF poses, deskew, visibility "
                        "check; GT poses only in the reference row. Errors are given only where an arm covers at least "
                        "1\\% of the point set. 'Away from LiDAR' (> 2 px from the arm's own input LiDAR pixels) is a "
                        "different point set for each input; SGBM is given on the set of Fused 16 + 10 scans.")


def table_odometry(O):
    rows, notes = [], []
    for seq in SEQS:
        if rows:
            rows.append("---")
        first = True
        for kol, _, lab in ODOM_ARMS:
            g = lambda m: _mean(odom_vals(O, seq, kol, m))  # noqa: E731
            gl = lambda m: _mean(odom_vals(O, seq, kol, m, loss_ok=True))  # noqa: E731
            ape, a3, te, re_, yol, kp = gl("ape_yatay"), gl("ape_3b"), gl("kitti_t_yuzde"), gl("kitti_r_derece_m"), \
                gl("yol_orani"), g("kayip_pay")
            nrun = len(O[seq])
            if ape is None:
                ra, rt = g("ape_yatay"), g("kitti_t_yuzde")
                raw = (f"; raw hor. APE {ra[0]:.2f} m, $t_{{err}}$ {rt[0]:.2f}\\%" if ra and rt else "")
                rows.append([SEQ_NAME[seq] if first else "", lab,
                             f"\\multicolumn{{7}}{{l}}{{lost $>$ 5\\% of the time in {nrun}/{nrun} runs "
                             f"(mean {100 * kp[0]:.1f}\\%){raw}}}"
                             if kp else "\\multicolumn{7}{l}{no output}"])
            else:
                rows.append([SEQ_NAME[seq] if first else "", lab, f"{ape[0]:.2f} [{ape[1]:.2f}, {ape[2]:.2f}]", f"{a3[0]:.2f}",
                             f"{te[0]:.2f}", f"{re_[0]:.4f}", f"{yol[0]:.3f}", f"{100 * kp[0]:.1f}",
                             f"{ape[3]}/{nrun}"])
            first = False
    neg = lambda v, f="{:+.2f}": f.format(v).replace("-", "$-$")  # noqa: E731
    for qname, A, B in QUESTIONS:
        parts, any_pair = [], False
        for seq in SEQS:
            seg = []
            for m, mlab, unit in (("ape_yatay", "hor. APE", " m"), ("kitti_t_yuzde", "$t_{err}$", "\\%")):
                a, b = odom_vals(O, seq, A, m, True), odom_vals(O, seq, B, m, True)
                d = [x - y for x, y in zip(a, b) if x is not None and y is not None]
                if len(d) >= 2:
                    seg.append(f"{mlab} {neg(np.mean(d))}{unit} (A lower in {sum(x < 0 for x in d)}/{len(d)}, sign $p$ = "
                               f"{sign_p(d):.3f}, perm.\\ $p$ = {perm_p(d):.3f})")
            if seg:
                any_pair = True
                parts.append(f"{SEQ_NAME[seq]}: " + ", ".join(seg))
            else:
                parts.append(f"{SEQ_NAME[seq]}: no paired runs")
        if not any_pair:
            # an arm is lost in every run: the paired test is on the share of lost time, over all runs
            parts = []
            for seq in SEQS:
                a, b = odom_vals(O, seq, A, "kayip_pay"), odom_vals(O, seq, B, "kayip_pay")
                d = [100 * (x - y) for x, y in zip(a, b) if x is not None and y is not None]
                if len(d) >= 2:
                    parts.append(f"{SEQ_NAME[seq]}: {neg(np.mean(d), '{:+.1f}')} points (A lower in {sum(x < 0 for x in d)}/"
                                 f"{len(d)}, sign $p$ = {sign_p(d):.3f}, perm.\\ $p$ = {perm_p(d):.3f})")
            notes.append(f"{qname}: an arm loses track for more than 5\\% of the time in every run; lost time: "
                         + "; ".join(parts))
        else:
            notes.append(f"{qname}: " + "; ".join(parts))
    S.latex_table("kitti_odometry", ["Seq.", "Arm", "Hor. APE (m)", "3D APE (m)", "$t_{err}$ (\\%)",
                                     "$r_{err}$ (deg/m)", "Path ratio", "Lost (\\%)", "Runs"], rows,
                  "KITTI odometry (RTAB-Map rgbd\\_odometry, CitrusFarm settings without IMU; 10 runs per sequence, all "
                  "arms on the same replay): horizontal APE mean [min, max], 3D APE, KITTI translational and rotational "
                  "errors over 100--800 m segments, path-length ratio, share of time with lost tracking.",
                  "tab:kitti_odometry", colspec="llrrrrrrr",
                  notes="S = sparse LiDAR, F = fused (PG), number = rings (64 = 56 non-held-out rings), +10 = 10 "
                        "accumulated scans. Runs with more than 5\\% lost time are excluded from the error columns and the "
                        "paired tests (A $-$ B per replay); for arms excluded in every run the raw errors over valid poses "
                        "are given. Paired tests, A $-$ B: " + ". ".join(notes) + ".")


def table_channels(Dz, O):
    rows = []
    for lab, sp, fu in (("16 rings", "seyrek_16_1", "pg_16_1"), ("16 rings + 10 scans", "seyrek_16_10", "pg_16_10"),
                        ("32 rings", "seyrek_32_1", "pg_32_1"), ("64 (56) rings", "seyrek_64_1", "pg_64_1")):
        row = [lab]
        for kol, with_pg in ((sp, False), (fu, True)):
            st = dstat(Dz, kol, "tum")
            if not with_pg:
                row.append(f"{100 * st['kapsam']:.1f}" if st else "---")
            row.append(f"{st['ort']:.3f} [{st['ort_ga'][0]:.3f}, {st['ort_ga'][1]:.3f}]" if has_err(st) else "---")
            if O is None:
                row += ["pending"]
                continue
            te = []
            lost = 0
            for seq in SEQS:
                s = _mean(odom_vals(O, seq, kol, "kitti_t_yuzde", loss_ok=True))
                r_ = _mean(odom_vals(O, seq, kol, "kitti_t_yuzde"))
                te.append(f"{s[0]:.2f}" if s else (f"{r_[0]:.1f}$^\\dagger$" if r_ else "---"))
            row.append(" / ".join(te))
        rows.append(row)
    st = dstat(Dz, "stereo", "tum")
    zrow = ["Stereo (SGBM)", "", f"{st['ort']:.3f} [{st['ort_ga'][0]:.3f}, {st['ort_ga'][1]:.3f}]",
            " / ".join(f"{_mean(odom_vals(O, s, 'stereo', 'kitti_t_yuzde', True))[0]:.2f}"
                       if O is not None and _mean(odom_vals(O, s, 'stereo', 'kitti_t_yuzde', True)) else "---"
                       for s in SEQS), "", ""]
    rows += ["---", zrow]
    S.latex_table("kitti_channel_study", ["Input", "Cov. (\\%)", "Mean $|e|$ (m)", "$t_{err}$ (\\%) 05 / 07 / 09",
                                          "Mean $|e|$ (m)", "$t_{err}$ (\\%) 05 / 07 / 09"], rows,
                  "KITTI channel study: without PG (sparse LiDAR, left) and with PG (fused, right). Depth against the "
                  "held-out rings over all held-out points (coverage, mean absolute error with 95\\% block-bootstrap "
                  "interval); odometry: KITTI translational error per sequence, mean over 10 runs.",
                  "tab:kitti_channels", colspec="lrrrrr",
                  notes="Coverage: share of held-out points that the sparse input covers (1-scan sparse inputs cover "
                        "almost none by construction; errors are given only where an arm covers at least 1\\% of the held-out "
                        "points). $^\\dagger$: track lost for more than 5\\% of the time in every run; raw error over the segments "
                        "with valid poses (lost shares in Table~\\ref{tab:kitti_odometry}).")


def make():
    Dz, O = _depth(), _odom()
    have_panel = os.path.isfile(PANEL)
    if Dz is None:
        for n, w, sec in (("kitti_channel_study", "double", "Experiments / KITTI channel study"),
                          ("kitti_depth_accuracy", "double", "Experiments / KITTI depth"),
                          ("kitti_reach", "double", "Experiments / KITTI depth")):
            _placeholder(n, w, sec, "KITTI channel study (depth part pending).", DEPTH_SRC, "depth evaluation not run yet")
    else:
        channel_study(Dz, O)
        depth_accuracy(Dz)
        reach(Dz)
        table_depth(Dz)
        table_channels(Dz, O)
    if have_panel:
        panels(np.load(PANEL))
    else:
        _placeholder("kitti_depth_panels", "double", "Experiments / qualitative depth (KITTI)",
                     "KITTI frame: RGB, SGBM, sparse inputs, fused depth and held-out error.", PANEL, "panel dump not run yet")
    if O is None or not all(O.get(s) for s in SEQS):
        for n in ("kitti_odometry", "kitti_trajectories"):
            _placeholder(n, "double", "Experiments / KITTI odometry", "KITTI odometry (pending).", ODOM_SRC,
                         "odometry runs not finished")
    else:
        odometry_runs(O)
        trajectories(O)
        table_odometry(O)


if __name__ == "__main__":
    S.setup()
    make()
