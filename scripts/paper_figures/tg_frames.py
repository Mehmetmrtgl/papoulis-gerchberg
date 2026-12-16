#!/usr/bin/env python3
"""Container (HARNESS_GPU=1): renders TartanGround frames for the qualitative figure with exactly tg_pg.py's pipeline
(SGBM, synthetic r16 LiDAR, masked PG pg_son setting; 10 scans with GT poses + visibility check) and saves
results/paper/tg_frames.npz. Usage: tg_frames.py <traj dir>:<frame> [...]"""
import os
import sys

if sys.flags.isolated:   # run with -I (reads downloaded data); keep the ROS overlay from PYTHONPATH
    sys.path[:0] = [q for q in os.environ.get("PYTHONPATH", "").split(":") if q]
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "pg_harness"))
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "tartanground"))
import pg_harness as h  # noqa: E402
import tg_veri as tg  # noqa: E402
import tg_pg  # noqa: E402
import numpy as np  # noqa: E402
import cv2  # noqa: E402

xp, pgm = h.xp, h.pgm


def render(yol, i, H=10):
    y = tg.Yorunge(yol)
    isin = tg.Isinlar(tg.DESENLER["r16"], y.kam_R)
    gec = []
    for j in range(i - H + 1, i + 1):
        p, hh = isin.tara(y.kup(j))
        R, t = y.T(j)
        gec.append((p, hh, R, t))
    R, t = gec[-1][2], gec[-1][3]
    G = y.kup(i)[0]
    rgb = y._png("image_lcam_front", f"image_lcam_front/{i:06d}_lcam_front.png", cv2.IMREAD_COLOR)[..., ::-1]
    sol = y.gri("lcam_front", i)
    S = tg_pg.sgbm(sol, y.gri("rcam_front", i))
    S_x = xp.asarray(S)
    S_pre = pgm.zed_preproc(S_x.copy(), h.ZED_MAX)
    out = dict(rgb=rgb, gt=G, sgbm=S)
    p_son, h_son = gec[-1][0], gec[-1][1]
    tum = np.concatenate([((g[0] @ g[2].T + g[3]) - t) @ R for g in gec]).astype(np.float32)
    gor = h.np_(pgm.visible_mask(xp.asarray(tum * tg_pg.FLU), xp.asarray(p_son * tg_pg.FLU), xp.asarray(h_son),
                                 tg_pg.VIS_TAU)).astype(bool)
    for ad, pts in (("f1", p_son.astype(np.float32)), ("f10", tum[gor])):
        vlp = pgm.cart_pts_to_depth_image(xp.asarray(pts), tg_pg.CI, (tg.H, tg.W), T_cam_lidar=tg_pg.T_OPT, nearest=True)
        yay, _, _, _ = h.pg_calistir(S_x.copy(), S_pre.copy(), vlp.copy(), "B", "lidar", **tg_pg.PG_AYAR)
        out[ad] = yay
        out[ad + "_lidar"] = h.np_(vlp)
    return out


if __name__ == "__main__":
    all_ = {}
    for k, arg in enumerate(sys.argv[1:]):
        yol, i = arg.rsplit(":", 1)
        o = render(yol, int(i))
        for a, v in o.items():
            all_[f"{k}_{a}"] = v
        all_[f"{k}_name"] = np.array(f"{os.path.basename(os.path.dirname(os.path.dirname(yol)))}/{os.path.basename(yol)} "
                                     f"frame {int(i)}")
        print(arg, "ok", flush=True)
    os.makedirs("/app/results/paper", exist_ok=True)
    np.savez_compressed("/app/results/paper/tg_frames.npz", **all_)
