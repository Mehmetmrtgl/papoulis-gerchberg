# LVIO kaynakları (lvio_ws/src, git dışında; derleme: docker/lvio/Dockerfile + catkin build)

| paket | depo | commit | yama |
|---|---|---|---|
| LVI-SAM | https://github.com/shanpenghui/LVI_SAM_fixed | 6f8306030447dd2b66a3dabb10e7306930afa622 | patches/LVI_SAM_fixed.patch |
| FAST-LIVO2 | https://github.com/hku-mars/FAST-LIVO2 | 0d2c0346107b75b59934975adec9a6eeeb913c64 | patches/FAST-LIVO2.patch |
| rpg_vikit | https://github.com/xuankuzcr/rpg_vikit | 6c886c8e5d83997806e00294826d528cea3581dd | yok |
| livox_ros_driver | lvio/pkgs/livox_ros_driver (yalnız mesaj tipleri, bizim) | — | — |
| Sophus | https://github.com/strasdat/Sophus | a621ff (+ so2.cpp derleme düzeltmesi, Dockerfile) | — |
| GTSAM | ppa:borglab/gtsam-release-4.0 (4.0.3) | — | — |
| Ceres | Ubuntu 20.04 libceres-dev (1.14) | — | — |

Kurulum: `git clone` + `git checkout <commit>` + `git apply ../../lvio/patches/<paket>.patch`.
