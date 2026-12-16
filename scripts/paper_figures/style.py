"""Paper figure style (IEEE T-RO): sizes, fonts, fixed method palette and names, saving and the figure registry.

Sizes: single column 3.5 in, double column 7.16 in; all text 8 pt; no titles inside figures (panels carry "(a)", "(b)"
labels; the caption says what each panel is). Output: vector PDF (raster content embedded at native resolution,
>= 300 dpi at print size) + PNG preview (300 dpi) in paper/figures/.

Method palette (fixed in every figure; dataviz reference ramps, light surface). The six methods that share the
odometry figures (Stereo, Sparse LiDAR, Fused 1 scan, Fused 10 scans wheel / wheel+IMU, Fused reference poses)
validate on ALL pairs: worst normal-vision dE 17.2, worst CVD dE 8.3 (scripts/validate_palette.py --pairs all).
Baseline PG (leaky) only appears with Stereo, Sparse LiDAR and Fused 1 scan; that set also validates on all pairs
(normal 21.8, CVD 10.2). Yellow and aqua are below 3:1 on white, so every chart also uses markers / line styles and
direct labels or a legend (secondary encoding). Reference poses use the primary ink (dashed); GPS-RTK is a light
gray underlay. Variants outside the final method list (nearest fill, linear interpolation, LU=10 sparse, ICP) are
grays with their own line style / hatch.
"""
import json
import os

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.colors import LinearSegmentedColormap  # noqa: E402

KOK = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
RES = os.path.join(KOK, "results")
OUT = os.path.join(KOK, "paper", "figures")
TABLES = os.path.join(KOK, "paper", "tables")
REGISTRY = os.path.join(OUT, "registry.json")
SINGLE, DOUBLE = 3.5, 7.16

INK, INK2, GRID, AXIS = "#191919", "#666666", "#e7e7e7", "#c2c2c2"
GRAY1, GRAY2, GRAY3 = "#666666", "#9c9c9c", "#c2c2c2"

# key: (label, color, line style, marker)
M = {
    "zed": ("Stereo (ZED)", "#00b894", (0, (5, 1.5, 1, 1.5)), "D"),
    "sgbm": ("Stereo (SGBM)", "#00b894", (0, (5, 1.5, 1, 1.5)), "D"),
    "sparse": ("Sparse LiDAR", "#f2a600", (0, (1, 1.2)), "v"),
    "f1": ("Fused 1 scan", "#ec4647", (0, (5, 2)), "s"),
    "f10w": ("Fused 10 scans (wheel)", "#008a17", (0, (3, 1.5)), "^"),
    "f10wi": ("Fused 10 scans (wheel+IMU)", "#257de0", "-", "o"),
    "fref": ("Fused (reference poses)", INK, (0, (2, 1)), "P"),
    "leaky": ("Baseline PG (leaky)", "#6a4ce2", (0, (4, 1, 1, 1)), "X"),
    "gps": ("GPS-RTK", GRAY3, "-", None),
    "nearest": ("Nearest-LiDAR fill", GRAY1, (0, (1, 1)), "<"),
    "interp": ("Linear interp.", GRAY2, (0, (3, 1, 1, 1, 1, 1)), ">"),
    "sparse10": ("Sparse LiDAR (10 scans)", GRAY1, (0, (3, 1.5)), "^"),
    # final batch: sparse 10 scans with the final method's chain (wheel+IMU poses, deskew, visibility), no PG
    "sparse10wi": ("Sparse LiDAR (10 scans)", "#008a17", (0, (1, 1.2, 4, 1.2)), "p"),
    "icp": ("LiDAR ICP", GRAY1, "-", "h"),
    # KITTI channel study (HDL-64E rings selected as 16 / 32 / 56; accumulation = final method's EKF poses, deskew, visibility)
    "k_sgbm": ("Stereo (SGBM)", "#00b894", (0, (5, 1.5, 1, 1.5)), "D"),
    "k_sparse": ("Sparse LiDAR, 1 scan", "#f2a600", (0, (1, 1.2)), "v"),
    "k_sparse_acc": ("Sparse LiDAR + 10 scans", "#008a17", (0, (1, 1.2, 4, 1.2)), "p"),
    "k_fused": ("Fused, 1 scan", "#ec4647", (0, (5, 2)), "s"),
    "k_fused_acc": ("Fused + 10 scans (final)", "#257de0", "-", "o"),
    "k_ref": ("Fused + 10 scans (GT poses)", INK, (0, (2, 1)), "P"),
    "k_gt": ("GT poses", GRAY3, "-", None),
}
# pose source for the scan-count x pose-source grid uses the 10-scan method colors
POSE = {"wheel": "f10w", "wheel+IMU": "f10wi", "reference": "fref"}


def lab(k):
    return M[k][0]


def col(k):
    return M[k][1]


def ls(k):
    return M[k][2]


def mk(k):
    return M[k][3]


DEPTH_CMAP = LinearSegmentedColormap.from_list(
    "depth", [matplotlib.colormaps["YlGnBu"](x) for x in np.linspace(1.0, 0.2, 12)])
DEPTH_CMAP.set_bad("#ffffff")
DEPTH_RANGE = (1.0, 25.0)
ERR_CMAP = LinearSegmentedColormap.from_list("err", ["#fde0c5", "#f9b48a", "#f47230", "#c4501a", "#7a2e0b"])
ERR_CMAP.set_bad("#ffffff")
DIFF_CMAP = LinearSegmentedColormap.from_list("diff", ["#1757ac", "#519ced", "#b6d5f8", "#efefef", "#f6b8b8", "#ec4647",
                                                       "#a32223"])
DIFF_CMAP.set_bad("#ffffff")


def setup():
    plt.rcParams.update({
        "font.family": "sans-serif", "font.sans-serif": ["Liberation Sans", "DejaVu Sans"],
        "font.size": 8, "axes.titlesize": 8, "axes.labelsize": 8, "xtick.labelsize": 8, "ytick.labelsize": 8,
        "legend.fontsize": 8, "legend.frameon": False, "legend.handlelength": 2.2, "legend.columnspacing": 1.0,
        "axes.edgecolor": AXIS, "axes.linewidth": 0.6, "axes.labelcolor": INK2, "axes.titlecolor": INK,
        "axes.titleweight": "normal", "axes.titlelocation": "left", "axes.spines.top": False,
        "axes.spines.right": False, "axes.grid": True, "axes.axisbelow": True, "grid.color": GRID,
        "grid.linewidth": 0.5, "xtick.color": INK2, "ytick.color": INK2, "xtick.major.width": 0.6,
        "ytick.major.width": 0.6, "xtick.major.size": 2.5, "ytick.major.size": 2.5, "text.color": INK,
        "lines.linewidth": 1.2, "lines.markersize": 4, "savefig.dpi": 300, "pdf.fonttype": 42, "ps.fonttype": 42,
        "figure.dpi": 100, "figure.constrained_layout.use": True,
        "figure.constrained_layout.h_pad": 0.02, "figure.constrained_layout.w_pad": 0.02,
    })


def figure(width, height, **kw):
    w = {"single": SINGLE, "double": DOUBLE}.get(width, width)
    return plt.figure(figsize=(w, height), **kw)


def panel(ax, letter, text=None, x=-0.02, y=1.02):
    """Panel label '(a)' (+ optional short descriptor) at the top-left, 8 pt; not a title."""
    s = f"({letter})" + (f" {text}" if text else "")
    ax.text(x, y, s, transform=ax.transAxes, ha="left", va="bottom", fontsize=8, color=INK)


def clean(ax):
    ax.set_xticks([])
    ax.set_yticks([])
    ax.grid(False)
    for s in ax.spines.values():
        s.set_visible(False)


def show_depth(ax, D, rng=DEPTH_RANGE):
    from matplotlib.colors import LogNorm
    D = np.where(np.isfinite(D) & (D > 0), D, np.nan)
    im = ax.imshow(np.clip(D, *rng), cmap=DEPTH_CMAP, norm=LogNorm(*rng), interpolation="nearest")
    clean(ax)
    return im


def depth_colorbar(fig, im, ax, label="Depth (m)", **kw):
    cb = fig.colorbar(im, ax=ax, **kw)
    cb.set_ticks([1, 2, 5, 10, 20])
    cb.set_ticklabels(["1", "2", "5", "10", "20"])
    cb.set_label(label, color=INK2)
    cb.outline.set_visible(False)
    cb.ax.tick_params(labelsize=8, color=INK2)
    return cb


def dilate(Mk, r=1):
    """Display-only enlargement of sparse LiDAR pixels (nearest value wins)."""
    from scipy import ndimage
    if Mk.dtype == bool:
        return ndimage.binary_dilation(Mk, iterations=r)
    V = np.where(np.isfinite(Mk), Mk, np.inf)
    V = ndimage.grey_erosion(V, size=(2 * r + 1, 2 * r + 1))
    return np.where(np.isfinite(V), V, np.nan)


def save(fig, name, *, width, section, caption, source, status="final", notes=""):
    """Writes paper/figures/<name>.pdf and .png and records the INDEX entry. width: 'single' | 'double'."""
    os.makedirs(OUT, exist_ok=True)
    target = {"single": SINGLE, "double": DOUBLE}[width]
    w_in = fig.get_figwidth()
    assert abs(w_in - target) < 0.01, f"{name}: width {w_in} != {target}"
    fig.savefig(os.path.join(OUT, f"{name}.pdf"))
    fig.savefig(os.path.join(OUT, f"{name}.png"), dpi=300)
    h_in = fig.get_figheight()
    plt.close(fig)
    reg = json.load(open(REGISTRY)) if os.path.isfile(REGISTRY) else {}
    reg[name] = dict(width=width, width_in=round(w_in, 2), height_in=round(h_in, 2), section=section, caption=caption,
                     source=source, status=status, notes=notes)
    json.dump(reg, open(REGISTRY, "w"), ensure_ascii=False, indent=1, sort_keys=True)
    print(f"  wrote {name} ({w_in:.2f} x {h_in:.2f} in, {status})", flush=True)


def placeholder(name, *, width, section, caption, source, reason):
    """Registers a figure that cannot be built yet (status 'waiting for data'); writes no image."""
    os.makedirs(OUT, exist_ok=True)
    reg = json.load(open(REGISTRY)) if os.path.isfile(REGISTRY) else {}
    reg[name] = dict(width=width, width_in={"single": SINGLE, "double": DOUBLE}[width], height_in=None,
                     section=section, caption=caption, source=source, status="waiting for data", notes=reason)
    json.dump(reg, open(REGISTRY, "w"), ensure_ascii=False, indent=1, sort_keys=True)
    print(f"  waiting: {name} ({reason})", flush=True)


def grid_with_legend(fig, nrows, ncols, leg=0.14, **kw):
    """GridSpec with an extra bottom row (height fraction leg of one plot row) holding the legend (mpl 3.5 has no
    'outside' legends under constrained layout). Returns (gridspec, legend axes)."""
    gs = fig.add_gridspec(nrows + 1, ncols, height_ratios=[1] * nrows + [leg], **kw)
    lax = fig.add_subplot(gs[nrows, :])
    lax.axis("off")
    return gs, lax


def legend_methods(ax_or_fig, keys, loc="center", ncol=None, bbox=None, lines=True, markers=True, **kw):
    from matplotlib.lines import Line2D
    h = [Line2D([], [], color=col(k), ls=ls(k) if lines else "none", marker=mk(k) if markers else None,
                markersize=4, lw=1.2) for k in keys]
    return ax_or_fig.legend(h, [lab(k) for k in keys], loc=loc, ncol=ncol or len(keys), bbox_to_anchor=bbox,
                            frameon=False, **kw)


def latex_table(name, header, rows, caption, label, colspec=None, notes=None):
    """paper/tables/<name>.tex (booktabs)."""
    os.makedirs(TABLES, exist_ok=True)
    colspec = colspec or ("l" + "r" * (len(header) - 1))
    out = ["% generated by scripts/paper_figures/make_all.py; do not edit by hand",
           "\\begin{table}[t]", "\\centering", "\\footnotesize", f"\\caption{{{caption}}}", f"\\label{{{label}}}",
           f"\\begin{{tabular}}{{{colspec}}}", "\\toprule", " & ".join(header) + " \\\\", "\\midrule"]
    for r in rows:
        if r == "---":
            out.append("\\midrule")
        else:
            out.append(" & ".join(str(c) for c in r) + " \\\\")
    out += ["\\bottomrule", "\\end{tabular}"]
    if notes:
        out.append(f"\\\\[2pt]\\parbox{{\\linewidth}}{{\\scriptsize {notes}}}")
    out.append("\\end{table}")
    open(os.path.join(TABLES, f"{name}.tex"), "w").write("\n".join(out) + "\n")
    print(f"  table {name}.tex", flush=True)
