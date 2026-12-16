"""Method overview diagram (vector, matplotlib boxes and arrows)."""
import style as S
from style import plt
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch


def _box(ax, x, y, w, h, text, face="white", edge=S.INK2, bold=False, color=S.INK):
    ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0.004,rounding_size=0.012", fc=face, ec=edge,
                                lw=0.8))
    ax.text(x + w / 2, y + h / 2, text, ha="center", va="center", fontsize=8, color=color,
            fontweight="bold" if bold else "normal", linespacing=1.15)
    return (x, y, w, h)


def _arrow(ax, a, b, side_a="r", side_b="l", color=S.INK2, text=None, rad=0.0):
    def pt(bx, side):
        x, y, w, h = bx
        return {"r": (x + w, y + h / 2), "l": (x, y + h / 2), "t": (x + w / 2, y + h), "b": (x + w / 2, y)}[side]
    p, q = pt(a, side_a), pt(b, side_b)
    ax.add_patch(FancyArrowPatch(p, q, arrowstyle="-|>", mutation_scale=7, lw=0.8, color=color,
                                 connectionstyle=f"arc3,rad={rad}", shrinkA=1, shrinkB=1))
    if text:
        ax.text((p[0] + q[0]) / 2, (p[1] + q[1]) / 2 + 0.025, text, ha="center", va="bottom", fontsize=8, color=S.INK2)


def make():
    fig = S.figure("double", 2.35)
    fig.set_constrained_layout(False)
    ax = fig.add_axes([0, 0, 1, 1])
    ax.set_xlim(0, 1)
    ax.set_ylim(0, 1)
    ax.axis("off")
    H, Y1, Y2 = 0.24, 0.62, 0.30
    lid = "#fdf1d6"   # light tint of the Sparse LiDAR hue
    pg = "#d9e8f9"    # light tint of the final-method hue
    cam = _box(ax, 0.005, Y1, 0.10, H, "Stereo\ncamera\n(left, right)")
    sd = _box(ax, 0.13, Y1, 0.14, H, "Stereo depth\n(holes at weak\ntexture)")
    l16 = _box(ax, 0.005, Y2, 0.10, H, "16-ring\nLiDAR scan")
    acc = _box(ax, 0.13, Y2, 0.15, H, "Deskew and\naccumulate the\nlast 10 scans", face=lid)
    pose = _box(ax, 0.13, 0.02, 0.15, 0.18, "Wheel translation +\nIMU rotation", face=lid)
    vis = _box(ax, 0.305, Y2, 0.18, H, "Visibility check:\nremove old points\nbehind the newest scan", face=lid)
    prj = _box(ax, 0.525, Y2, 0.15, H, "Project to the\nleft camera\n(sparse depth)", face=lid)
    fus = _box(ax, 0.49, 0.585, 0.22, 0.345, "Masked PG fusion\n5 iterations: low-pass on\nvalid pixels, keep LiDAR,\n"
                                           "stereo weight 0.25; stereo\nholes start from nearest\nLiDAR pixel",
               face=pg, edge=S.col("f10wi"))
    dd = _box(ax, 0.735, Y1, 0.09, H, "Dense\ndepth", face=pg, edge=S.col("f10wi"))
    vo = _box(ax, 0.85, Y1, 0.145, H, "RGB-D visual\nodometry\n(ORB keypoints)")
    out = _box(ax, 0.85, Y2, 0.145, H, "6-DoF pose")
    _arrow(ax, cam, sd)
    _arrow(ax, sd, fus, "r", "l")
    _arrow(ax, l16, acc)
    _arrow(ax, pose, acc, "t", "b")
    _arrow(ax, acc, vis)
    _arrow(ax, vis, prj)
    _arrow(ax, prj, fus, "t", "b")
    _arrow(ax, fus, dd)
    _arrow(ax, dd, vo)
    _arrow(ax, vo, out, "b", "t")
    yr, xa, xb = 0.975, cam[0] + cam[2] / 2, vo[0] + vo[2] / 2
    ax.plot([xa, xa, xb], [Y1 + H, yr, yr], color=S.INK2, lw=0.8, solid_joinstyle="miter")
    ax.add_patch(FancyArrowPatch((xb, yr), (xb, Y1 + H), arrowstyle="-|>", mutation_scale=7, lw=0.8, color=S.INK2,
                                 shrinkA=0, shrinkB=1))
    ax.text(0.30, yr - 0.012, "left image", ha="center", va="top", fontsize=8, color=S.INK2)
    ax.text(0.305, 0.11, "1 s roll / pitch error (RMS):\n0.2-0.6° (wheel only 1.3-3.1°)", fontsize=8, color=S.INK2,
            va="center")
    S.save(fig, "method_overview", width="double", section="Method",
           caption=("Pipeline of the final method (Fused 10 scans, wheel+IMU). The last 10 LiDAR scans (1 s) are "
                    "deskewed and accumulated with wheel-odometry translation and IMU rotation, old points hidden behind "
                    "the newest scan are removed, and the sparse depth image initializes and constrains a masked "
                    "Papoulis-Gerchberg fusion with the stereo depth. The dense depth gives depth to the ORB keypoints "
                    "of an RGB-D visual odometry; the left image is the only image input of the odometry. Rotation error "
                    "over the 1 s accumulation window: see the rotation-check figure."),
           source="schematic (citrusfarm.yaml ideal_zincir + pg_dugumu; scripts/tartanground/tg_pg.py PG_AYAR)",
           status="final", notes="schematic; check box wording against the method section")


if __name__ == "__main__":
    S.setup()
    make()
