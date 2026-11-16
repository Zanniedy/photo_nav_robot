# zhao_lio_x5

This directory is the X5 project copy of the three `zhao_lio` ROS 2 packages,
plus the point-cloud optimization package used before the estimator:

```text
input PointCloud2 → zhao_lio_pointcloud_preprocessor → zhao_lio_ros2
input IMU ──────────────────────────────────────────→ zhao_lio_ros2
```

The original source under `ros_ws/src/processing/zhao_lio/` is kept unchanged.
This directory is independently buildable as a colcon source tree:

```bash
source /opt/ros/humble/setup.bash
colcon --log-base log_zhao_lio_x5 build --base-paths zhao_lio_x5 \
  --build-base build_zhao_lio_x5 \
  --install-base install_zhao_lio_x5 \
  --packages-up-to zhao_lio_pointcloud_preprocessor zhao_lio_ros2 \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
```

The optimizer removes non-finite and out-of-range points, then performs
deterministic voxel selection. It copies complete `PointCloud2` point records,
so `timestamp`, intensity, labels, and other fields belonging to retained
points remain available to `zhao_lio`. The input frame and message timestamp
are unchanged. Set `voxel_size: 0.0` to disable voxel selection.

The default optimizer is intentionally conservative: it does not claim to
classify ground, reflective returns, or dynamic people. Those operations need
validated extrinsics, time alignment, and (for temporal filtering) a common
coordinate frame. The original `/input/lidar` topic remains untouched.

Run only the optimizer with:

```bash
ros2 launch zhao_lio_pointcloud_preprocessor pointcloud_optimizer.launch.py
```

Point `zhao_lio_ros2` at `/zhao_lio_x5/points/optimized` in its PointCloud2
configuration when the optimized path has been validated.

## RViz2 bag replay

The latest local bag can be replayed with the optimizer and mapper together:

```bash
source /opt/ros/humble/setup.bash
source install_zhao_lio_x5/setup.bash
ros2 launch zhao_lio_pointcloud_preprocessor replay_mapping.launch.py \
  bag:=/home/lsy/cs_project/robot/experiments/mid70_bag_20261116_195353
```

RViz shows raw input, optimized input, the current scan in `lio_odom`, the
accumulated map, trajectory, odometry, and TF. This is an uncalibrated replay
view using identity LiDAR/IMU extrinsics and is for observing the optimization
pipeline only; it is not a navigation or accuracy acceptance test.
