# FAST-LIO package migration

> This page records the initial 2026-10-13 import, including the original checksums, Python dependency, `ROOT_DIR` output path, and legacy input topic. The 2026-10-14 fixes to preprocessing, odometry output, and resource management are documented in the cleanup notes.
> [Current interface](cleanup.md#fast-lio2) · [Current build and validation](cleanup.md#build-and-validation-record) · [Robot procedure](VALIDATION.md#on-robot-saving-and-navigation)

## Initial scope

On 2026-10-13, the complete legacy `tk26_navigation/src/FAST_LIO_ROS2` algorithm package was imported into `tk27_slam/src/fast_lio`. The ROS package and executable names stayed `fast_lio` and `fastlio_mapping`. The algorithm remains independent of `slam_bringup` and the navigation packages.

The import retained the algorithm source and headers, IKFoM, ikd-Tree, the Pose6D message, five lidar configurations, legacy launch files, RViz profiles, original README, and license. Only `CMakeLists.txt` and `package.xml` changed. The runtime `Log/` and `PCD/` directories were added. [Source and per-file checksums](fast_lio_reference_checksums.json)

The source repository's HEAD was `f82e397b0fb7ea2e3b179b95e9488fb0f452d04b`. The latest commit affecting the algorithm directory was `b6b6989d928dd00b0ae8cd53fd21cce7d7f9f4dd`. These revisions document provenance, not hardware acceptance.

## Build dependencies

- ROS 2 Humble ament, rclcpp, message generation, tf2_ros, PCL's ROS interfaces, and message packages.
- Eigen3, PCL, OpenMP, pthread, and Python 3 development files at the time of the import.
- **livox_ros_driver2.** The source compiles the CustomMsg interface. Using PointCloud2 at runtime does not remove the build dependency.

Load the independent Livox driver installation before building the workspace. At that time, `ros2 pkg prefix fast_lio` was checked against the local `tk27_slam/install/fast_lio`. [Livox workspace](setup.md#independent-livox-workspace) · [Workspace build](setup.md#build-the-workspace)

## Build declaration changes

- Standardized C++17 and removed duplicate or conflicting global `-std` flags.
- Kept the default Release build, `-O3`, exception support, and the thread-count rule.
- Required OpenMP and linked it explicitly because the source calls `omp_get_wtime()` unconditionally.
- Used `Threads::Threads` for pthread and kept the Python.h support through `Python3::Python` at the time.
- Added the missing tf2_ros, std_srvs, visualization_msgs, and legacy launch runtime dependencies.
- Removed unused matplotlib lookup and rclcpp_components. Used Humble's message typesupport API.
- Set the minimum CMake to 3.16 for the dependency lookup, targeting ROS 2 Humble.
- Installed the original README and license and preserved the original authors, maintainers, and license files.

The original `package.xml` declares BSD, the bundled license text is GPL v2, and some files have their own copyright notices. The import retained those declarations and recorded the existing discrepancy without reinterpreting the license.

## Legacy runtime paths and scope

At the time, the algorithm used a compile-time `ROOT_DIR` pointing to the source directory and wrote `Log/` and `PCD/` there. The import added both directories and ignore rules so default log opening did not fail because a directory was missing. The source directory still needed to be writable at runtime. Output-path parameters came in the later interface cleanup.

The legacy standalone launch was retained.

```bash
ros2 launch fast_lio mapping.launch.py rviz:=false
```

It starts the algorithm, not the lidar, cloud filter, SLAM Toolbox, or base mounting TF. Its original defaults consumed `/livox_cloud_filtered` and `/livox/imu` and published `/odometry` and `odom → lidar_odom_base`. These were legacy defaults, not the final shared interface. `rviz` still defaulted to true, so the example disables it explicitly.

The initial import did not change point fields, motion compensation, TF, twist or covariance outputs, or lidar parameters. It preserved the baseline for later fixes to the old input filter and preprocessing paths. `slam_bringup/odometry.launch.py` and the shared odometry settings were later additions.

## Validation record

On Windows, the initial import checked package XML, YAML and Python launch syntax, resource paths, and per-file SHA-256 checksums. Of 38 files in the source package, only `CMakeLists.txt` and `package.xml` changed. The other 36 matched the original bytes. The extra `Log/` and `PCD/` `.gitignore` files kept the directories without tracking generated data.

The initial Windows host had neither ROS 2 nor colcon, so this stage was static validation only. Later builds and tests are in the [FAST-LIO build and validation record](cleanup.md#build-and-validation-record).
