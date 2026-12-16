# Final method: exact parameters

Method frozen on 2026-12-16: **Fused 10 scans (wheel+IMU)** = 10 scans accumulated with wheel + Microstrain IMU
poses, visibility check, masked PG, RGB-D visual odometry. In the run scripts this is the arm `pg_ideal_ti10`
(chain `iti16n10`).

Values were read from three sources:
- the logs of the grid runs that used this arm (`ti04_*`, `ti01_*`; git 8ffd77c; `results/<run>/parametreler.txt` and
  node start-up logs);
- the code: `pg.py`, `ideal_lidar.py`, `citrusfarm.yaml`, `teker_imu_girdi.py`;
- the configs: `citrusfarm_ekf_teker_imu.yaml`, `citrusfarm_odom.yaml`.

Software: ROS 2 Humble, robot_localization 3.5.5, RTAB-Map 0.23.14 (rtabmap_odom 0.23.13). PG runs on the GPU (CuPy),
about 45 ms per frame.

## 1. Sensors and topics (CitrusFarm, Clearpath Jackal)

| Input | Topic | Used for |
|---|---|---|
| ZED 2i left rectified image | `/zed2i/zed_node/left/image_rect_color` | ORB features of the odometry |
| ZED SDK depth (as recorded) | `/zed2i/zed_node/depth/depth_registered` | stereo depth input of PG |
| Velodyne VLP-16, 10 Hz | `/velodyne_points` | LiDAR |
| Wheel odometry | `/jackal_velocity_controller/odom` | EKF: forward speed only |
| Microstrain 3DM-GX5 IMU (separate bag) | `/microstrain/imu/data` | EKF: angular rates only |
| ZED IMU | `/zed2i/zed_node/imu/data` | odometry: orientation only (initial attitude, rotation guess) |

## 2. Pose source for the accumulation: wheel + IMU EKF

robot_localization `ekf_node`, config `citrusfarm_ekf_teker_imu.yaml`. It runs offline, once per sequence. Its output
is a TUM file (`results/microstrain/ekf/<seq>.tum`, 50 Hz, base_link pose; 04: 38118 poses).

| Parameter | Value |
|---|---|
| frequency | 50 Hz |
| sensor_timeout | 0.2 s |
| two_d_mode | false (full 3D: roll and pitch from the gyro) |
| smooth_lagged_data / history_length | true / 1.0 s |
| publish_tf | false; world frame `odom_ti`, base frame `base_link` |
| odom0 (wheel) | fuses **vx only** (odom0_config: vx); differential false |
| odom0 covariance | σ_vx = 0.05 m/s (variance 0.0025); every other entry 1e6 (pose and other twist unused) |
| imu0 (Microstrain gyro) | fuses **angular rates only** (vroll, vpitch, vyaw); acceleration and orientation not used |
| imu0 frame | `microstrain_link` → `base_link` by static TF (official calibration chain) |
| gyro bias | constant per sequence, from stationary intervals, subtracted in the IMU frame (see below) |
| gyro covariance | diagonal, noise sd² measured at rest (see below) |
| process_noise_covariance | not set → robot_localization default diagonal (see below) |
| initial_estimate_covariance | not set → default (1e-9 diagonal) |

Gyro bias and noise per sequence (`scripts/lu_ekf/microstrain_sapma.json`):

| Sequence | Bias x, y, z (deg/s) | Noise sd x, y, z (rad/s) | Stationary time used |
|---|---|---|---|
| 01_13B | −0.0572, +0.0305, −0.0828 | 0.00132, 0.00294, 0.00376 | 12.5 s |
| 04_13D | −0.0730, +0.0028, −0.1060 | 0.00103, 0.00179, 0.00217 | 6.9 s |

Default process noise (diagonal), in state order:

| State | Process noise |
|---|---|
| x, y | 0.05 |
| z | 0.06 |
| roll, pitch | 0.03 |
| yaw | 0.06 |
| vx, vy | 0.025 |
| vz | 0.04 |
| vroll, vpitch | 0.01 |
| vyaw | 0.02 |
| ax, ay | 0.01 |
| az | 0.015 |

Offline feeding:
- The wheel odometry is replayed at 2× with `--clock 100`.
- `teker_imu_girdi.py` publishes the IMU from its own bag in step with `/clock`, at most 10 ms late
  (`smooth_lagged_data` absorbs this).

Rotation check over the 1 s accumulation window (RMS against the ZED gyroscope; roll, pitch from integrated body rates):

| | 04 | 01 |
|---|---:|---:|
| roll | 0.19° | 0.31° |
| pitch | 0.36° | 0.60° |
| wheel only, roll | 1.33° | 1.33° |
| wheel only, pitch | 3.12° | 2.19° |

## 3. LiDAR accumulation (`ideal_lidar.py`)

The final arm uses `sfitc/ideal_lidar.py`, not the live LU node `lu.cpp`. `lu.cpp` is the accumulation node of the
earlier live arms (`pg_teker`, `pg_son`). Its settings (`LU_HISTORY=10`, `LU_MAX_NOKTA=0`) do not apply to the final
arm. Both files are in the package.

| Parameter | Value |
|---|---|
| n_tarama (scans) | **10** (current scan + 9 previous, 1 s at 10 Hz); no point cap |
| deskew | true |
| per-point time | from azimuth: t_i = t_stamp − (1 − f_i)·T, with stamp = last packet (`damga_kurali=son`), f_i = swept-angle fraction, T = 0.1 s × swept angle / 360° |
| point transfer | each point moved with the pose at its own time (1 ms bins) into the world, then into the current scan's LiDAR frame at its stamp |
| pose interpolation | position linear, rotation normalized linear (nlerp) between TUM poses |
| LiDAR lever arm | base_link → velodyne (0.04, 0.0, 0.3787) m, no rotation |
| coverage | scans outside the TUM time range are skipped; 0 skipped in all runs |

Points per accumulated cloud (04): about 230 000–270 000; one scan has about 25 000.

## 4. Visibility check (`pg.py: visible_mask`; `PG_VISIBILITY=true`, `PG_VISIBILITY_TAU=0.2`)

- **Reference:** the newest raw scan (`/velodyne_points` with its ring field), in its own frame.
- **Grid:** ring × azimuth with 0.2° bins (1800 bins, the VLP-16 horizontal step at 10 Hz). Each cell holds the largest
  range, and is dilated by ±1 azimuth bin.
- **Rule:** for each accumulated point, take the rings just below and just above it in elevation (ring elevation = mean
  in that scan). The point is removed if:
  - both rings have a return in its azimuth bin, and
  - its range r > (1 + 0.2) · max(r_below, r_above).
- **Kept:** points outside the ring span, points in directions where either ring has no return (sky), and the newest
  scan's own points.
- **Missing reference:** if the newest raw scan of a cloud is missing, the frame passes unchecked. Run 1: 21 / 7626
  frames on 04, 67 / 12755 on 01.
- **Share of points removed** (grid mean): 4.1% on 04, 3.3% on 01.

## 5. Projection to the camera

| Parameter | Value |
|---|---|
| extrinsic | from TF, velodyne → zed2i_left_camera_optical_frame: t = [0.0652, −0.1584, −0.2030] m, R = [[0.0263, −0.9997, 0.0009], [−0.0092, −0.0011, −1.0000], [0.9996, 0.0263, −0.0092]] (`PG_EXTRINSIC=tf`) |
| FOV gate | LiDAR points with x > 0 and azimuth within ±51° (`zed_h_angle` 102°) |
| pixel rule | nearest point wins (`lidar_nearest=true`) |
| intrinsics | ZED depth `camera_info` |
| `lidar_max` | 40 m is passed, but the fusion path does not use it |
| sync | approximate time sync of ZED depth, image and LiDAR cloud, slop 0.1 s |

## 6. Masked Papoulis–Gerchberg fusion (`pg.py: fuse_depth`, `pg`)

| Parameter | Node parameter / env | Value |
|---|---|---|
| band (where PG runs) | `pg_auto_crop=true` | per frame, the bounding rectangle of the LiDAR pixels. If the image has no LiDAR: crop top 167, bottom 213, left 47, right 7 px. Outside the band, raw ZED. |
| LiDAR–ZED outlier gate | `zed_vlp_diff_max` | 50 m (effectively off); measured against raw ZED |
| initialization | `pg_hole_fill=lidar` | raw ZED where valid; ZED-invalid pixels from the nearest LiDAR pixel |
| filter type | `filter_type` | **Gaussian** low-pass in the frequency domain (FFT) |
| cutoff | `current_ncutoff` | **σ = 0.16**: H(u,v) = exp(−D²/(2σ²)), D² = (v/(H_b/2))² + (u/(W_b/2))², H_b × W_b = band size |
| padding | `pg_lpf_pad` | 32 px, reflect (no wrap-around of the FFT) |
| masked filter | `pg_lpf_maskeli=true` | normalized filtering x ← LPF(x·w) / LPF(w); w = 1 at ZED-valid or LiDAR pixels, else 0; where LPF(w) ≤ 1e-3 the previous value stays |
| iterations | `current_threshold` | **5** |
| per iteration | | (1) LiDAR pixels set to the LiDAR depth (hard); (2) masked low-pass; (3) ZED soft re-imposition at ZED-valid pixels |
| ZED weight | `pg_zed_agirlik` | **0.25**: x ← 0.75·x + 0.25·ZED |
| final LiDAR re-imposition | `pg_final_force=true` | LiDAR depth put back after the last iteration |
| published pixels | `pg_keep_lidar=true` | ZED-valid ∪ LiDAR pixels; all other pixels NaN (holes are not published) |
| `zed_max` | | 20 m (ceiling for unfilled ZED values in preprocessing) |
| off | | guided filter (`pg_rehber=false`), `pg_fill_between=false`, `pg_bosluk_gecersiz=false`, ZED scale correction off |

The same settings are used offline (`scripts/pg_harness`, variant `M_a25_i5`) and on TartanGround
(`scripts/tartanground/tg_pg.py`: `PG_AYAR = maskeli True, zed_agirlik 0.25, iterasyon 5`, `VIS_TAU 0.2`; SGBM replaces
the ZED depth).

## 7. Visual odometry (RTAB-Map `rgbd_odometry`, `citrusfarm_odom.yaml`)

Set explicitly:

| Parameter | Value |
|---|---|
| `Odom/Strategy` | 1: frame-to-frame (against the last key frame, no local map) |
| `Vis/FeatureType` | 2: ORB |
| `Vis/MaxFeatures` | 2000 |
| `Vis/CorNNDR` | 0.7 |
| `Vis/MinInliers` | 10 |
| `Odom/ResetCountdown` | 1 (`ODOM_SIFIRLA=1`): restart right after a tracking loss |
| `wait_imu_to_init` | true: the ZED IMU orientation sets the initial attitude and replaces the rotation part of the motion guess; it does not enter the estimate |
| frames | `frame_id` base_link, `publish_tf` false |
| sync | `approx_sync` true, `approx_sync_max_interval` 0.05 s, queues 50 |
| inputs | RGB = ZED left image, depth = fused depth (`/islam/iti16n10/pg_depth`), camera_info = ZED left |

Relevant defaults, unchanged (see `docs/rtabmap_nasil_calisir.md`):

| Parameter | Default value |
|---|---|
| `Vis/EstimationType` | 1 (PnP, 3D→2D) |
| `Vis/CorType` | 0 (feature matching) |
| `Vis/PnPReprojError` | 2 px |
| `Vis/BundleAdjustment` | 1 (g2o, two-frame BA) |
| `Vis/DepthAsMask` | true (features only at valid-depth pixels, in both frames) |
| `Vis/MinDepth`, `Vis/MaxDepth` | 0, 0 (no limit) |
| `Odom/KeyFrameThr` | 0.3 |
| `Odom/VisKeyFrameThr` | 150 |
| `Odom/GuessMotion` | true |
| `Odom/FilteringStrategy` | 0 (no output filter) |

Not enabled: `ODOM_3DOF=false`, `ODOM_F2M_YERCEKIMI=false`. Bag replay rate 1.0.

## 8. Evaluation (for the methods / experiments text)

- **APE:** horizontal APE, computed by `scripts/bolum_degerlendir.py` (`ape_yatay`):
  - zero poses are removed and odometry poses are time-matched to GPS-RTK (`gps_fix_odometry.tum`);
  - one Umeyama SE(3) alignment in 3D, without scale (the same alignment as evo);
  - RMSE of the horizontal (xy) part of the residual.
- **Path-length ratio:** horizontal odometry path / GPS-RTK path.
- **RPE:** over 10 m segments along the GPS path, without tracking resets inside a segment (`scripts/rpe_ozet.py`).
  Translation in %, heading in degrees per 10 m; mean over each arm's valid segments.
- **Runs:** all arms run simultaneously on the same bag replay, so pairs are matched per run.
