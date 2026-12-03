# odometry_adapter

A C++17 ROS 2 node that converts sensor-frame Odometry to the actual robot base. It preserves the source timestamp and publishes the matching `odom → base_link` transform. This package does not depend on FAST-LIO, KISS-ICP, SLAM, or navigation.

The node subscribes to the relative topic `odometry_in` and publishes `odometry`. `slam_bringup` supplies the remappings and parameters. Input pose and fixed-axis pose covariance are in `odom`. Twist and twist covariance are in the original child frame. Pose composition uses the full mounting rotation and translation. Twist accounts for the lever-arm effect of angular velocity at the mounting offset. Each full 6×6 covariance is transformed with the corresponding Jacobian, retaining cross terms.

Mounting parameters are `base_to_lidar.translation/quaternion`, with quaternions in x/y/z/w order. With `source_is_imu: true`, supply `lidar_to_imu.translation/rotation` as well, with the 3×3 rotation in row-major order. The adapter computes `T_base_imu = T_base_lidar × inverse(T_imu_lidar)`.

The node uses the same calibration to publish the static base-to-lidar transform and, when applicable, the base-to-IMU transform. Disable the algorithm's own dynamic TF and avoid duplicate publishers of these static transforms.

The adapter checks frames, numeric values, quaternions, covariances, and timestamps. It reports and drops invalid messages and ignores duplicate timestamps. A backward jump makes the node and combined launch exit. Restarting rebuilds the algorithm state. Mounting extrinsics are treated as fixed constants, so uncertainty in calibration itself is not propagated.

`rigid_body.hpp` is ROS-independent and can be built and tested alone. Offline regression tests cover mounting rotation and offset, the lever-arm effect on twist, covariance cross terms, and numerical perturbations. The ROS node built and installed and the base-conversion CTest passed on Ubuntu 22.04 / Humble. Load the workspace and run the checks from the `tk27_navigation` root.

```bash
source install/setup.bash
ros2 pkg executables odometry_adapter
ctest --test-dir build/odometry_adapter --output-on-failure
```

Synthetic replay with both backends verified matching timestamps on `/odometry`, scans, and dynamic TF, with one publisher for each base transform. On the robot, use the measured mounting parameters in `robot_mount.yaml`. Check that `/odometry` and dynamic TF represent the same pose. Verify velocity direction, scan alignment, mounting calibration, and publishers while stationary, driving straight, and turning. [Replay with both backends](../../docs/VALIDATION.md#replay-with-both-backends) · [Robot acceptance](../../docs/VALIDATION.md#on-robot-saving-and-navigation)
