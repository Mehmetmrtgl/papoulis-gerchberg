# SFITC ROS 2

SFITC is a ROS 2 implementation of iterative stereo-camera and LiDAR depth
fusion developed for the master's thesis *Enhancing Depth Estimation with
Iterative Stereo Camera and LiDAR Fusion*.

This repository is the maintained successor to the thesis-era ROS 1 projects
`lidar_upsample` and `CitrusFarmSFITC`. The exact ROS 1 package used for the
reported thesis experiments is preserved in the archived `master_thesis`
repository.

## Nodes

- `lu`: synchronizes LiDAR and odometry, transforms a bounded history of point
  clouds, and publishes the accumulated cloud.
- `pg`: projects the accumulated LiDAR cloud into the stereo depth image and
  applies GPU-accelerated Papoulis-Gerchberg iterations to publish fused depth
  and point-cloud products.

The default inputs are:

- `lu`: `/velodyne_points` and `/jackal_velocity_controller/odom`
- `pg`: `/synced/zed/zed_node/depth/depth_registered`,
  `/synced/zed/zed_node/left/camera_info`,
  `/synced/zed/zed_node/left/image_rect_color`, and
  `/synced/cumulative_origin_point_cloud`

Topic names, history length, filtering parameters, crop boundaries, hardware
limits, synchronization tolerance, and auxiliary outputs are ROS parameters;
see the `declare_parameter` calls in `sfitc/lu.py` and `sfitc/pg.py` for the
complete list and defaults.

## Requirements

- ROS 2 Humble
- Python 3
- NumPy, OpenCV, CuPy, and `tf_transformations`
- ROS packages `rclpy`, `sensor_msgs`, `nav_msgs`, `message_filters`, and
  `cv_bridge`
- A CUDA-capable environment for the PG node

## Build and run

From a ROS 2 workspace containing this repository:

```bash
colcon build --symlink-install --packages-select sfitc
source install/setup.bash
ros2 run sfitc lu
ros2 run sfitc pg
```

Override parameters with normal ROS 2 arguments, for example:

```bash
ros2 run sfitc lu --ros-args -p pc_history_size:=10 -p use_gpu:=true
```

## Project lineage

1. `lidar_upsample`: ROS 1 temporal LiDAR accumulation experiments.
2. `CitrusFarmSFITC`: ROS 1 Papoulis-Gerchberg fusion and Citrus Farm tests.
3. `master_thesis/Code/sfitc`: integrated ROS 1 package used for thesis runs.
4. `sfitc-ros2`: maintained ROS 2 implementation in this repository.

## License

GNU General Public License v3.0. See `LICENSE`.
