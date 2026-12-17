"""TartanGround (simulation, ground-truth depth) figures and the resolution study (CitrusFarm rings 16/8/4,
TartanGround rings 16/32/64/128)."""
import json
import os

import numpy as np

import data
import style as S
from style import plt

TG_SRC = "results/tartanground/<6 trajectories>.npz (scripts/tartanground/tg_pg.py; 1931 frames, GT <= 40 m)"
SETS = [("tum", "All pixels"), ("lidarsiz", "Pixels without LiDAR"), ("orb", "ORB keypoints")]


def _key(kol, d, kip, kume):
    return f"{kol}|{d}|{kip}|{kume}|0-40"


def _stat(T, k, kenar, orb_den=None):
    v = T.get(k)
    if v is None:
        return None
    return data.tg_stats(v, kenar, cov_den=orb_den if "|orb|" in k else None)


def _methods(kume):
    """(label key, npz key, hatch, own label) per pixel set."""
    if kume == "lidarsiz":
        return [("sgbm", _key("sgbm", "r16", "son", "lidarsiz"), "////", "SGBM, set of F1"),
                ("f1", _key("pg", "r16", "son", "lidarsiz"), None, None),
                ("sgbm", _key("sgbm", "r16", "birikim_gor", "lidarsiz"), "////", "SGBM, set of F10"),
                ("fref", _key("pg", "r16", "birikim_gor", "lidarsiz"), None, None),
                ("nearest", _key("en_yakin", "r16", "son", "lidarsiz"), None, None)]
    sg = "sgbm|-|-|" + kume + "|0-40"
    return [("sgbm", sg, None, None), ("sparse", _key("lidar", "r16", "son", kume), None, None),
            ("nearest", _key("en_yakin", "r16", "son", kume), None, None),
            ("f1", _key("pg", "r16", "son", kume), None, None), ("fref", _key("pg", "r16", "birikim_gor", kume), None, None)]


def accuracy_bars():
    T, kenar = data.tg_sums()
    P, _ = data.tg_sums(per_traj=True)
    orb_den = T["orb_ref|-|-|-|-"][1]
    fig = S.figure("double", 4.3)
    gs, lax = S.grid_with_legend(fig, 3, 3, leg=0.16)
    rows = [("med", "Median |rel. error| (%)"), ("mae", "Mean |error| (m)"), ("cov", "Coverage (%)")]
    table = []
    for c, (kume, name) in enumerate(SETS):
        meth = _methods(kume)
        for r, (q, ylab) in enumerate(rows):
            ax = fig.add_subplot(gs[r, c])
            for i, (mk_, k, hatch, own) in enumerate(meth):
                st = _stat(T, k, kenar, orb_den)
                if st is None:
                    continue
                per = []
                for t in data.TG_TRAJ:
                    v = P[t].get(k)
                    if v is not None:
                        den = P[t]["orb_ref|-|-|-|-"][1] if "|orb|" in k else None
                        per.append(data.tg_stats(v, kenar, cov_den=den)[q])
                val = st[q]
                face = S.col(mk_) if hatch is None else "white"
                ax.bar(i, val, 0.78, color=face, edgecolor=S.col(mk_), hatch=hatch, lw=0.8 if hatch else 0)
                if per:
                    ax.errorbar(i, val, yerr=[[val - min(per)], [max(per) - val]], color=S.INK, lw=0.7, capsize=1.5)
                if r == 0:
                    table.append((name, own or S.lab(mk_), st["cov"], st["med"], st["mae"], st["bias"]))
            ax.set_xticks([])
            ax.grid(axis="x", visible=False)
            if c == 0:
                ax.set_ylabel(ylab)
            S.panel(ax, "abcdefghi"[r * 3 + c], name if r == 0 else None)
    from matplotlib.patches import Patch
    keys = ["sgbm", "sparse", "nearest", "f1", "fref"]
    h = [Patch(color=S.col(k)) for k in keys] + [Patch(facecolor="white", edgecolor=S.col("sgbm"), hatch="////")]
    lab = [S.lab(k) if k != "fref" else "Fused 10 scans (GT poses, visibility)" for k in keys] + \
          ["SGBM on the same no-LiDAR set"]
    lax.legend(h, lab, loc="center", ncol=3)
    S.save(fig, "tg_depth_accuracy", width="double", section="Experiments / TartanGround depth",
           caption=("TartanGround depth accuracy against ground-truth depth (GT <= 40 m, 6 trajectories, 1931 frames, "
                    "r16 LiDAR synthesized from the depth cube, noise-free) for all GT pixels (a, d, g), pixels without "
                    "a LiDAR return (b, e, h; SGBM hatched on the same pixel set, separately for the 1-scan and 10-scan "
                    "input) and ORB keypoints (c, f, i; coverage relative to keypoints selected on GT depth). Bars: pooled "
                    "over trajectories; whiskers: range of the per-trajectory values. Sparse LiDAR is exact where it "
                    "exists (noise-free simulation) but covers 2.8% of the pixels."),
           source=TG_SRC, status="final")
    # tg_depth_accuracy.tex is written by accuracy_table() (Stereo, Sparse LiDAR 10 scans, Fused reference poses)


def accuracy_table():
    """Table: Stereo (SGBM), Sparse LiDAR (10 scans) and Fused (reference poses, 10 scans), same 10-scan input
    (GT poses + visibility check), against GT depth."""
    T, kenar = data.tg_sums()
    orb_den = T["orb_ref|-|-|-|-"][1]
    arms = {"tum": [("Stereo (SGBM)", "sgbm|-|-|tum|0-40"), ("Sparse LiDAR (10 scans)", _key("lidar", "r16", "birikim_gor", "tum")),
                    ("Fused (reference poses, 10 scans)", _key("pg", "r16", "birikim_gor", "tum"))],
            "lidarsiz": [("Stereo (SGBM)", _key("sgbm", "r16", "birikim_gor", "lidarsiz")),
                         ("Fused (reference poses, 10 scans)", _key("pg", "r16", "birikim_gor", "lidarsiz"))],
            "orb": [("Stereo (SGBM)", "sgbm|-|-|orb|0-40"), ("Sparse LiDAR (10 scans)", _key("lidar", "r16", "birikim_gor", "orb")),
                    ("Fused (reference poses, 10 scans)", _key("pg", "r16", "birikim_gor", "orb"))]}
    rows = []
    for kume, name in SETS:
        if rows:
            rows.append("---")
        for j, (lab, k) in enumerate(arms[kume]):
            st = _stat(T, k, kenar, orb_den)
            rows.append([name if j == 0 else "", lab, f"{st['cov']:.1f}", f"{st['med']:.2f}", f"{st['mae']:.3f}",
                         f"{st['bias']:+.3f}".replace("-", "$-$")])
    S.latex_table("tg_depth_accuracy", ["Pixel set", "Method", "Cov. (\\%)", "Med. rel. (\\%)", "Mean $|e|$ (m)",
                                        "Bias (m)"], rows,
                  "TartanGround depth accuracy against ground truth (r16, GT $\\le$ 40 m, 6 trajectories).",
                  "tab:tg_depth", colspec="llrrrr",
                  notes="Sparse LiDAR and Fused use the same input: the last 10 scans accumulated with ground-truth poses "
                        "and the visibility check (noise-free simulated LiDAR). Pixels without LiDAR: pixels without an "
                        "accumulated LiDAR return; Sparse LiDAR has no depth there. ORB keypoints: coverage relative to "
                        "keypoints selected on GT depth.")


def reach():
    """10 scans accumulated with GT poses + visibility check: SGBM and Fused 10 scans by distance to the nearest accumulated
    LiDAR pixel; Sparse LiDAR (10 scans) exists only on its own pixels (bin 0)."""
    T, kenar = data.tg_sums()
    bins = ["0", "0-1", "1-2", "2-3", "3-5", "5-10", "10-20", ">20"]
    labs = ["LiDAR\npx", "0-1", "1-2", "2-3", "3-5", "5-10", "10-20", ">20"]
    fig = S.figure("double", 2.6)
    gs, lax = S.grid_with_legend(fig, 1, 2, leg=0.14)
    for c, (q, ylab, letter) in enumerate((("med", "Median |rel. error| (%)", "a"), ("mae", "Mean |error| (m)", "b"))):
        ax = fig.add_subplot(gs[0, c])
        for mk_, kol in (("sgbm", "sgbm"), ("f10wi", "pg")):
            y = [data.tg_stats(T[f"{kol}|r16|birikim_gor|uzak_{b}|0-40"], kenar)[q] for b in bins]
            ax.plot(range(len(bins)), y, color=S.col(mk_), ls=S.ls(mk_), marker=S.mk(mk_), ms=3.5)
        sp = data.tg_stats(T["lidar|r16|birikim_gor|tum|0-40"], kenar)[q]
        ax.plot([0], [sp], ls="none", color=S.col("sparse10wi"), marker=S.mk("sparse10wi"), ms=5)
        ax.set_xticks(range(len(bins)))
        ax.set_xticklabels(labs)
        ax.set_xlabel("Distance to the nearest accumulated LiDAR pixel (px)")
        ax.set_ylabel(ylab)
        if q == "med":
            ax.set_yscale("log")
            ax.set_yticks([0.2, 0.5, 1, 2, 5, 10, 20])
            ax.set_yticklabels(["0.2", "0.5", "1", "2", "5", "10", "20"])
        S.panel(ax, letter, "10 scans + visibility")
    from matplotlib.lines import Line2D
    h = [Line2D([], [], color=S.col(k), ls=S.ls(k), marker=S.mk(k), ms=3.5) for k in ("sgbm", "f10wi")] + \
        [Line2D([], [], ls="none", color=S.col("sparse10wi"), marker=S.mk("sparse10wi"), ms=5)]
    lax.legend(h, ["Stereo (SGBM)", "Fused 10 scans", "Sparse LiDAR (10 scans), on its own pixels"], loc="center", ncol=3)
    S.save(fig, "tg_reach", width="double", section="Experiments / LiDAR reach",
           caption=("TartanGround: error by distance to the nearest accumulated LiDAR pixel (r16, 10 scans accumulated "
                    "with GT poses and the visibility check) on pixels where GT and SGBM are both valid. Sparse LiDAR "
                    "has depth only on its own pixels; its marker gives its error over all of its pixels with GT."),
           source=TG_SRC + " (distance-to-LiDAR bins)", status="final")


def resolution():
    fig = S.figure("double", 4.0)
    gs, lax = S.grid_with_legend(fig, 2, 3, leg=0.14)
    rings = ["r16", "r8", "r4"]
    arms = [("sparse", "seyrek1{}_maskesiz"), ("f1", "pg_son{}"), ("f10w", "pg_teker{}"), ("fref", "pg_ideal{}")]
    for c, seq in enumerate(("01", "04")):
        ax = fig.add_subplot(gs[0, c])
        t = data.resolution(seq)["tablo"]
        z = t["zed"]["ape"]
        ax.axhspan(z["en_az"], z["en_cok"], color=S.col("zed"), alpha=0.15, lw=0)
        ax.axhline(z["ort"], color=S.col("zed"), ls=S.ls("zed"), lw=0.9)
        for mk_, pat in arms:
            ys, lo, hi = [], [], []
            for r in rings:
                e = t.get(pat.format("" if r == "r16" else "_" + r), {}).get("ape")
                ys.append(e["ort"] if e else np.nan)
                lo.append(e["ort"] - e["en_az"] if e else 0)
                hi.append(e["en_cok"] - e["ort"] if e else 0)
            x = np.array([16, 8, 4])
            if np.all(np.isnan(ys)):
                ax.text(0.03, 0.04, "Sparse LiDAR: lost at every ring count", transform=ax.transAxes,
                        color=S.INK2, fontsize=8)
                continue
            ax.errorbar(x, ys, yerr=[lo, hi], color=S.col(mk_), ls=S.ls(mk_), marker=S.mk(mk_), ms=3.5, capsize=1.5,
                        lw=1.0)
        ax.set_xscale("log", base=2)
        ax.set_xticks([4, 8, 16])
        ax.set_xticklabels(["4", "8", "16"])
        ax.set_xlabel("LiDAR rings")
        ax.set_ylabel("Horizontal APE (m)")
        ax.set_ylim(0, None)
        S.panel(ax, "ab"[c], f"CitrusFarm {data.SEQ[seq]}")
    ax = fig.add_subplot(gs[0, 2])
    for c, seq in enumerate(("01", "04")):
        t = data.resolution(seq)["tablo"]
        for k, (mk_, pat) in enumerate(arms[1:]):
            y = []
            for r in rings:
                v = t.get(pat.format("" if r == "r16" else "_" + r), {}).get("kayip_bolum")
                y.append(v["ort"] if v else np.nan)
            ax.plot([16, 8, 4], y, color=S.col(mk_), ls=S.ls(mk_) if seq == "04" else ":", marker=S.mk(mk_), ms=3,
                    mfc="white" if seq == "01" else S.col(mk_), lw=0.9)
    ax.set_xscale("log", base=2)
    ax.set_xticks([4, 8, 16])
    ax.set_xticklabels(["4", "8", "16"])
    ax.set_xlabel("LiDAR rings")
    ax.set_ylabel("Tracking-loss segments")
    S.panel(ax, "c", "filled: 04, open: 01")
    T, kenar = data.tg_sums()
    trings = ["r16", "r32", "r64", "r128"]
    xs = np.array([16, 32, 64, 128])
    for c, (q, ylab) in enumerate((("med", "Median |rel. error| (%)"), ("mae", "Mean |error| (m)"),
                                   ("cov", "Coverage (%)"))):
        ax = fig.add_subplot(gs[1, c])
        sg = data.tg_stats(T["sgbm|-|-|tum|0-40"], kenar)[q]
        ax.axhline(sg, color=S.col("sgbm"), ls=S.ls("sgbm"), lw=0.9)
        for mk_, kol, kip in (("sparse", "lidar", "son"), ("nearest", "en_yakin", "son"), ("f1", "pg", "son"),
                              ("fref", "pg", "birikim_gor")):
            y = [data.tg_stats(T[f"{kol}|{r}|{kip}|tum|0-40"], kenar)[q] if f"{kol}|{r}|{kip}|tum|0-40" in T else np.nan
                 for r in trings]
            if mk_ == "sparse" and q != "cov":
                continue
            ax.plot(xs, y, color=S.col(mk_), ls=S.ls(mk_), marker=S.mk(mk_), ms=3.5, lw=1.0)
        ax.set_xscale("log", base=2)
        ax.set_xticks(xs)
        ax.set_xticklabels([str(x) for x in xs])
        ax.set_xlabel("LiDAR rings")
        ax.set_ylabel(ylab)
        S.panel(ax, "def"[c], "TartanGround" if c == 0 else None)
    from matplotlib.lines import Line2D
    from matplotlib.patches import Patch
    keys = ["zed", "sparse", "nearest", "f1", "f10w", "fref"]
    h = [(Patch(color=S.col("zed"), alpha=0.15, lw=0), Line2D([], [], color=S.col("zed"), ls=S.ls("zed")))] + \
        [Line2D([], [], color=S.col(k), ls=S.ls(k), marker=S.mk(k), ms=3.5) for k in keys[1:]]
    lab = ["Stereo (ZED / SGBM)", "Sparse LiDAR", S.lab("nearest"), "Fused 1 scan", "Fused 10 scans (wheel, live)",
           "Fused (reference / GT poses)"]
    lax.legend(h, lab, loc="center", ncol=3)
    S.save(fig, "resolution_study", width="double", section="Experiments / resolution study",
           caption=("Resolution study. (a, b) CitrusFarm horizontal APE with 16, 8 and 4 LiDAR rings (mean, min-max over "
                    "6 runs; band: Stereo (ZED) over 12 runs): Fused 1 scan, Fused 10 scans with wheel poses (live "
                    "accumulation) and Fused with reference poses (5 scans, I16/I8/I4); Sparse LiDAR loses track at every "
                    "resolution. (c) Tracking-loss segments. (d-f) TartanGround against ground "
                    "truth with 16-128 rings: median relative error, mean absolute error and coverage over all GT pixels "
                    "(SGBM: horizontal line; fused with GT poses: 10 scans + visibility; the fused methods were not run at 128 "
                    "rings, tg_pg.py --pg_desen default r16,r32,r64)."),
           source=("results/cozunurluk/ozet{01,04}.json (cozunurluk_ozet.py, horizontal APE; cz01_*, cz04_*); " + TG_SRC),
           status="final")


def bias_decomposition():
    f = os.path.join(S.RES, "analiz", "tg_yanlilik.json")
    if not os.path.isfile(f):
        S.placeholder("tg_accumulation_bias", width="double", section="Mechanism / accumulation bias",
                      caption="Sources of the positive depth bias added by accumulation (TartanGround).",
                      source="results/analiz/tg_yanlilik.json", reason="scripts/analiz/tg_yanlilik.py not run yet")
        return
    J = json.load(open(f))
    sy, gor = J["say"], J["gor"]
    modes = [("son", "1 scan"), ("birikim", "10 scans"), ("birikim_gor", "10 + vis.")]
    cls = [("arkada", "behind the visible surface", "#7a2e0b"), ("onde", "in front of it", "#519ced"),
           ("dogru", "within tolerance", S.GRAY3)]
    fig = S.figure("double", 2.55)
    gs, lax = S.grid_with_legend(fig, 1, 4, leg=0.2)
    # (a) LiDAR pixels: contribution of each class to the mean signed error
    ax = fig.add_subplot(gs[0, 0])
    for i, (m, _) in enumerate(modes):
        n = sy[f"{m}|lidar|hepsi"][0]
        pos = neg = 0.0
        for c, _, colr in cls:
            v = sy[f"{m}|lidar|sinif|{c}"][1] / n
            ax.bar(i, v, 0.62, bottom=pos if v >= 0 else neg, color=colr, lw=0)
            pos, neg = (pos + v, neg) if v >= 0 else (pos, neg + v)
        ax.plot(i, sy[f"{m}|lidar|hepsi"][1] / n, marker="o", color=S.INK, ms=4, ls="none")
    ax.axhline(0, color=S.AXIS, lw=0.6)
    ax.set_xticks(range(3))
    ax.set_xticklabels([m[1] for m in modes])
    ax.set_ylabel("Contribution to bias (m)")
    S.panel(ax, "a", "LiDAR pixels")
    # (b) share of accumulated LiDAR pixels behind the visible surface, by scan age
    ax = fig.add_subplot(gs[0, 1])
    ages = ["0", "1-3", "4-6", "7-9"]
    for m, mkr, lsty in (("birikim", "o", "-"), ("birikim_gor", "s", "--")):
        y = []
        for a_ in ages:
            tot = sum(sy[f"{m}|lidar|sinif×yas|{c}|{a_}"][0] for c, _, _ in cls)
            y.append(100 * sy[f"{m}|lidar|sinif×yas|arkada|{a_}"][0] / max(tot, 1))
        ax.plot(range(4), y, color="#7a2e0b", marker=mkr, ls=lsty, ms=3.5, lw=1.0)
    ax.set_xticks(range(4))
    ax.set_xticklabels(ages)
    ax.set_xlabel("Scan age (scans)")
    ax.set_ylabel("Behind the visible surface (%)")
    ax.set_ylim(0, None)
    S.panel(ax, "b", "dashed: + visibility")
    # (c) share removed by the visibility check, by class and age
    ax = fig.add_subplot(gs[0, 2])
    for j, (c, _, colr) in enumerate(cls):
        y = [100 * gor[f"{c}|{a_}"][1] / max(gor[f"{c}|{a_}"][0], 1) for a_ in ages[1:]]
        ax.plot(range(3), y, color=colr if c != "dogru" else S.GRAY1, marker="o^s"[j], ms=3.5, lw=1.0)
    ax.set_xticks(range(3))
    ax.set_xticklabels(ages[1:])
    ax.set_xlabel("Scan age (scans)")
    ax.set_ylabel("Removed by visibility check (%)")
    ax.set_ylim(0, None)
    S.panel(ax, "c")
    # (d) fused output: where the bias sits
    ax = fig.add_subplot(gs[0, 3])
    parts = [("LiDAR pixels", S.col("fref")), ("no LiDAR, <= 2 px from a 'behind' pixel", "#c4501a"),
             ("other pixels", S.GRAY2)]
    for i, (m, _) in enumerate(modes):
        n = sy[f"{m}|pg|hepsi"][0]
        lid = sy[f"{m}|pg|lidar_pikseli"][1]
        near = sy[f"{m}|pg|lidarsiz×arkaya_uzaklik|1-2"][1]
        rest = sy[f"{m}|pg|hepsi"][1] - lid - near
        pos = neg = 0.0
        for v, (_, colr) in zip((lid / n, near / n, rest / n), parts):
            ax.bar(i, v, 0.62, bottom=pos if v >= 0 else neg, color=colr, lw=0)
            pos, neg = (pos + v, neg) if v >= 0 else (pos, neg + v)
        ax.plot(i, sy[f"{m}|pg|hepsi"][1] / n, marker="o", color=S.INK, ms=4, ls="none")
    ax.axhline(0, color=S.AXIS, lw=0.6)
    ax.set_xticks(range(3))
    ax.set_xticklabels([m[1] for m in modes])
    ax.set_ylabel("Contribution to bias (m)")
    S.panel(ax, "d", "fused output")
    from matplotlib.patches import Patch
    from matplotlib.lines import Line2D
    h = [Patch(color=c_[2]) for c_ in cls] + [Patch(color=p_[1]) for p_ in parts] + \
        [Line2D([], [], ls="none", marker="o", color=S.INK, ms=4)]
    lab = ["LiDAR point behind the visible surface", "LiDAR point in front of it", "LiDAR point within tolerance"] + \
          ["fused: LiDAR pixels", "fused: no LiDAR, <= 2 px from a 'behind' pixel", "fused: other pixels",
           "total (mean signed error)"]
    lax.legend(h, lab, loc="center", ncol=3)
    S.save(fig, "tg_accumulation_bias", width="double", section="Mechanism / accumulation bias",
           caption=("Where the positive depth bias of accumulation comes from (TartanGround, r16, ground-truth poses, "
                    "1931 frames, GT <= 40 m). A LiDAR pixel is 'behind' if its depth exceeds the ground truth by more "
                    "than max(0.3 m, 5%), i.e. the point of an older scan is hidden behind a surface visible in the "
                    "current frame. (a) Contribution of each class to the mean signed error at LiDAR pixels. (b) Share "
                    "of 'behind' pixels by scan age (dashed: after the visibility check). (c) Share of points removed by "
                    "the visibility check, by class (colors as in a) and age. (d) The fused output keeps the LiDAR "
                    "values, so the added bias sits at LiDAR pixels and at pixels within 2 px of a 'behind' pixel."),
           source="results/analiz/tg_yanlilik.json (scripts/analiz/tg_yanlilik.py, same frames and pipeline as tg_pg.py)",
           status="final")


def qualitative():
    f = os.path.join(S.RES, "paper", "tg_frames.npz")
    if not os.path.isfile(f):
        S.placeholder("tg_depth_panels", width="double", section="Experiments / qualitative depth (TartanGround)",
                      caption="TartanGround frames with GT and error maps.", source="results/paper/tg_frames.npz",
                      reason="scripts/paper_figures/tg_frames.py not run yet")
        return
    Z = np.load(f)
    nfr = len([k for k in Z.files if k.endswith("_name")])
    fig = S.figure("double", 2.3 * nfr + 0.15)
    gs = fig.add_gridspec(2 * nfr, 6, width_ratios=[1] * 5 + [0.06])
    cols = [("rgb", "RGB"), ("gt", "Ground truth"), ("sgbm", "Stereo (SGBM)"), ("f10_lidar", "Sparse LiDAR (10 scans)"),
            ("f10", "Fused 10 scans")]
    from matplotlib.colors import Normalize
    im_d = im_e = None
    for fr in range(nfr):
        G = Z[f"{fr}_gt"]
        Gv = np.isfinite(G) & (G > 0) & (G <= 40)
        for c, (k, name) in enumerate(cols):
            ax = fig.add_subplot(gs[2 * fr, c])
            if k == "rgb":
                ax.imshow(Z[f"{fr}_rgb"])
                S.clean(ax)
            else:
                D = Z[f"{fr}_{k}"]
                D = S.dilate(D, 1) if k.endswith("_lidar") else D
                im_d = S.show_depth(ax, np.where((D > 0) & np.isfinite(D), D, np.nan), rng=(1, 40))
            if fr == 0:
                S.panel(ax, "abcdef"[c], name, y=1.01)
            if c == 0:
                ax.text(-0.06, 0.5, str(Z[f"{fr}_name"]).replace(" frame", "\nframe"), transform=ax.transAxes,
                        rotation=90, ha="right", va="center", fontsize=8, color=S.INK)
            ax = fig.add_subplot(gs[2 * fr + 1, c])
            S.clean(ax)
            if k in ("sgbm", "f10"):
                D = Z[f"{fr}_{k}"]
                E = np.where(Gv & np.isfinite(D) & (D > 0), np.abs(D - G) / np.where(Gv, G, 1), np.nan)
                im_e = ax.imshow(100 * E, cmap=S.ERR_CMAP, norm=Normalize(0, 10), interpolation="nearest")
                ax.text(0.02, 0.97, f"median {100 * np.nanmedian(E):.1f}%", transform=ax.transAxes, ha="left", va="top",
                        fontsize=8, color=S.INK, bbox=dict(fc="white", ec="none", alpha=0.8, pad=1))
        cax = fig.add_subplot(gs[2 * fr, 5])
        cb = fig.colorbar(im_d, cax=cax)
        cb.set_ticks([1, 2, 5, 10, 20, 40])
        cb.set_ticklabels(["1", "2", "5", "10", "20", "40"])
        cb.set_label("Depth (m)", color=S.INK2)
        cb.outline.set_visible(False)
        cax = fig.add_subplot(gs[2 * fr + 1, 5])
        cb = fig.colorbar(im_e, cax=cax, extend="max")
        cb.set_label("|rel. error| (%)", color=S.INK2)
        cb.outline.set_visible(False)
    S.save(fig, "tg_depth_panels", width="double", section="Experiments / qualitative depth (TartanGround)",
           caption=("TartanGround frames (trajectory and frame in the row label): RGB, ground-truth depth, Stereo "
                    "(SGBM), Sparse LiDAR (r16, 10 scans accumulated with GT poses and the visibility check, pixels dilated 3x3 "
                    "for visibility) and Fused 10 scans from that input; second row of each frame: relative error against ground truth "
                    "(GT <= 40 m; median over the pixels with depth in the corner). White: no depth or GT > 40 m."),
           source="results/paper/tg_frames.npz (scripts/paper_figures/tg_frames.py, same pipeline as tg_pg.py)",
           status="final")


def make():
    accuracy_bars()
    accuracy_table()
    reach()
    resolution()
    bias_decomposition()
    qualitative()
