"""Rapor için yörünge figürleri: her kol ayrı panelde, her panelde başvuru (GPS-RTK / GT) gri. Temsilci koşu: final kolun
yatay APE'si 10 koşunun ortalamasına en yakın olan. Çıktı results/rapor/*.png."""
import os
import sys

import numpy as np

B = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.join(B, "..", "paper_figures"), os.path.join(B, "..", "kitti"), os.path.join(B, "..")]
import style as S  # noqa: E402
S.setup()
from style import plt  # noqa: E402
import data  # noqa: E402
from fig_odometry import align_se3  # noqa: E402
import k_traj  # noqa: E402
import json  # noqa: E402

OUT = os.path.join(S.RES, "rapor")


def panel(ax, P, G, color, title):
    ax.plot(G[:, 0], G[:, 1], color="#BBBBBB", lw=3.0, zorder=1, solid_capstyle="round")
    if P is not None:
        ax.plot(P[:, 0], P[:, 1], color=color, lw=1.0, zorder=2)
    ax.plot(G[0, 0], G[0, 1], marker="o", color=S.INK, ms=3.5, zorder=3)
    ax.set_aspect("equal", adjustable="datalim")
    ax.set_title(title, fontsize=8, color=S.INK)
    ax.tick_params(labelsize=7)


def citrus():
    arms = [("zed", "Stereo (ZED)"), ("sparse10wi", "Sparse LiDAR 10 tarama"), ("f10wi", "Final (Fused 10 tarama)")]
    fig, axs = plt.subplots(2, 3, figsize=(10, 6.2))
    for row, seq in enumerate(("01", "04")):
        runs, arm_map, st, T = data.odom_table(seq)
        apes = np.array([t["f10wi"]["ape"] for t in T])
        r = int(np.argmin(np.abs(apes - apes.mean())))
        for c, (k, lab) in enumerate(arms):
            e, g = data.traj(runs[r], arm_map[k])
            p = align_se3(e, g)
            ape = np.mean([t[k]["ape"] for t in T])
            panel(axs[row, c], p, g[:, 1:3], S.col(k), f"{data.SEQ[seq]} · {lab}\nyatay APE {ape:.2f} m (10 koşu ort.)")
    fig.text(0.5, 0.005, "Gri kalın çizgi: GPS-RTK. Nokta: başlangıç. Temsilci koşu, SE(3) hizalama (ölçeksiz).",
             ha="center", fontsize=8, color=S.INK2)
    fig.tight_layout(rect=(0, 0.02, 1, 1))
    fig.savefig(os.path.join(OUT, "cf_yorungeler.png"), dpi=150)


def kitti():
    D = json.load(open("/home/mehmet/veri/kitti/odom/degerlendirme.json"))
    arms = [("stereo", "k_sgbm", "Stereo (SGBM)"), ("seyrek_16_10", "k_sparse_acc", "Sparse 16 + 10 tarama"),
            ("pg_32_1", "k_fused", "Fused 32 kanal"), ("pg_16_10", "k_fused_acc", "Final (Fused 16 + 10 tarama)")]
    fig, axs = plt.subplots(3, 4, figsize=(12, 9.5))
    for row, seq in enumerate(("05", "07", "09")):
        R = D[seq]
        runs = sorted(R, key=lambda s: int(s.split("_")[1]))
        a = np.array([R[r].get("pg_16_10", {}).get("ape_yatay", np.nan) for r in runs])
        run = runs[int(np.nanargmin(np.abs(a - np.nanmean(a))))]
        G = k_traj.gt_xy(seq)
        for c, (kol, k, lab) in enumerate(arms):
            ape = np.nanmean([R[r].get(kol, {}).get("ape_yatay", np.nan) for r in runs])
            panel(axs[row, c], k_traj.aligned_xy(seq, run, kol), G, S.col(k), f"KITTI {seq} · {lab}\nyatay APE {ape:.2f} m")
    fig.text(0.5, 0.005, "Gri kalın çizgi: GT. Nokta: başlangıç. Temsilci koşu, SE(3) hizalama (ölçeksiz).",
             ha="center", fontsize=8, color=S.INK2)
    fig.tight_layout(rect=(0, 0.02, 1, 1))
    fig.savefig(os.path.join(OUT, "kitti_yorungeler.png"), dpi=150)


def kitti09_gt():
    J = json.load(open("/home/mehmet/veri/kitti/odom/k09gt_inceleme.json"))
    A = J["ape_kosu"]
    a = np.array(A["pg_16_10"])
    run = f"k09gt_{int(np.argmin(np.abs(a - a.mean()))) + 1}"
    arms = [("pg_16_1", "#888888", "Fused 16, 1 tarama"), ("pg_16_10", S.col("k_fused_acc"), "Fused 16 + 10, EKF pozları (final)"),
            ("pg_16_10_gt", "#2E7D32", "Fused 16 + 10, GT pozları (başvuru)")]
    G = k_traj.gt_xy("09")
    fig, axs = plt.subplots(1, 3, figsize=(11, 3.9))
    for c, (kol, col, lab) in enumerate(arms):
        panel(axs[c], k_traj.aligned_xy("09", run, kol), G, col, f"KITTI 09 · {lab}\nyatay APE {np.median(A[kol]):.2f} m (10 koşu ortanca)")
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, "kitti09_gt_birikim.png"), dpi=150)


if __name__ == "__main__":
    os.makedirs(OUT, exist_ok=True)
    citrus()
    kitti()
    kitti09_gt()
    print("tamam")
