# Migration cleanup notes

These notes track the algorithm interfaces, launch changes, and runtime artifacts cleaned up after import from `tk26_navigation`. The initial import records retain the original file list and checksums. [Migration record](MIGRATION.md) · [Architecture](structure.md) · [Setup](setup.md)

## FAST-LIO2

The first source fixes on 2026-10-14 focused on input, output, and resource management in `src/fast_lio`. IKFoM, ikd-Tree, and `use-ikfom.hpp` were retained. The package and executable names remain `fast_lio` and `fastlio_mapping`. [Initial migration](FAST_LIO_MIGRATION.md) · [Original checksums](fast_lio_reference_checksums.json)

- **Cloud reading.** MID360 PointCloud2 uses actual per-point time. The old branch that estimated time from the rotation angle was removed. Lidar type 1 uses Livox CustomMsg, and type 4 uses MID360 PointCloud2. The reader checks message layout, field types, finite values, and scan time span. Empty rings and IMU initialization no longer cause out-of-bounds access or reuse stale output.
- **Buffers and time.** Clouds and timestamps are stored in the same queue element with scoped locking. `common.max_lidar_buffer` and `common.max_imu_buffer` default to limits of 20 and 2000 respectively. Duplicate timestamps are dropped. When a queue overflows, the oldest pending item is dropped and reported. A backward jump shuts down the algorithm with an error, so restarting or looping playback requires restarting odometry. Seconds-to-ROS-nanoseconds conversion was corrected.
- **Odometry.** Covariance is filled from the actual filter-state indices for the current frame before publishing. The output includes linear velocity in the IMU child frame, angular velocity with gyro bias removed, and their covariance with cross terms.
- **Memory and output.** Corrected indexed writes after clearing the matched cloud. Residual and selection arrays are sized to the current frame. Large timing arrays were removed, and optional runtime logs write per frame. `publish.path_history_limit` defaults to 2000 poses.
- **Build and parameters.** Standardized C++17 and linked OpenMP and threads explicitly. Added checks for buffer, extrinsic, and output-path parameters. Removed unused Python development dependencies and the `ROOT_DIR` build definition. The compile-time Livox CustomMsg interface remains and comes from the independent `livox_ros_driver2`. [Livox workspace](setup.md#independent-livox-workspace)

Both `src/fast_lio/config/mid360.yaml` and the standard `src/slam_bringup/config/fast_lio.yaml` use raw lidar and IMU inputs. In the root namespace these are `/livox/lidar` and `/livox/imu`. Keep the following fields in PointCloud2. The reader handles unaligned fields, either endianness, and organized-cloud row padding.

| Fields | Type |
| --- | --- |
| `x`, `y`, `z`, `intensity` (or `reflectivity`) | FLOAT32 |
| `tag`, `line` | UINT8 |
| `timestamp` | FLOAT64 |

The legacy Livox driver supplies per-point time in absolute nanoseconds. The MID360 baseline sets `preprocess.lidar_type: 4`, `timestamp_unit: 3`, `timestamp_is_absolute: true`, and `max_scan_duration: 1.0`. Unit values remain 0 for seconds, 1 for milliseconds, 2 for microseconds, and 3 for nanoseconds. Match the unit and absolute/relative flag to any new data source. Point offsets are converted to milliseconds for deskewing. The full scan duration is calculated before subsampling. The legacy `/livox_cloud_filtered` drops required fields, so the standard entry uses the raw cloud.

`output_directory` controls runtime output and defaults to `./fast_lio_output` relative to the process working directory. With `runtime_pos_log_enable: true`, logs go into its `Log` subdirectory. Relative `map_file_path` values resolve under the output directory, and absolute paths are used as given. Empty maps and directory creation or write failures are reported in a service response or log.

The standard entry remaps sensor odometry and the current cloud to `fast_lio/odometry` and `fast_lio/cloud_registered_body`, respectively. It disables algorithm TF and online extrinsic estimation. The base adapter publishes base odometry using the fixed mounting calibration. The standalone algorithm entry still uses the caller's YAML. [SLAM runtime interfaces](../src/slam_bringup/README.md)

## KISS-ICP

After importing the ROS 2 wrapper and C++ core on 2026-10-14, the review covered I/O, deskewing, registration, the voxel local map, threshold updates, and the build. [Source and checksums](KISS_ICP_MIGRATION.md)

- **Input.** Validates layout, field types, row padding, endianness, and finite values. It uses `memcpy` for potentially unaligned Livox timestamps and keeps points paired with their timestamps when filtering invalid geometry or untrusted `tag` values.
- **Deskewing and time.** Requires valid per-point times and rejects empty scans, zero time spans, incorrect units, or times outside the scan. Accepts `timestamp`, `time`, or `t` with FLOAT64, FLOAT32, or UINT32. Livox defaults to absolute nanoseconds. Deskewed clouds and odometry both use the scan midpoint. Duplicates are skipped. Backward scan time exits before updating the ICP local map.
- **Odometry.** Computes body-frame twist from consecutive SE(3) increments divided by elapsed time. The first frame reports larger twist covariance. Later twist and pose covariances are configurable heuristics. When the setup needs mounting TF and lookup fails, processing stops instead of substituting an identity transform. The shared entry keeps the native sensor pose for the adapter.
- **Registration and resources.** ICP reports and exits on fewer than six correspondences, a degenerate linear system, or a nonfinite increment. The original registration residuals, Jacobians, robust kernel, deskewing, and local-map formula are unchanged. Current-frame publishing is independent of keypoint and local-map diagnostics. The latter are off by default, avoiding a local-map copy when disabled.
- **Build.** The ROS package builds the bundled C++ core against installed Eigen3, Sophus, TBB, and tsl-robin-map. The original third-party scripts are kept for provenance. Normal builds do not download the algorithm or dependencies. [System dependencies](setup.md#ubuntu-2204-system-dependencies)

The current `src/slam_bringup/config/kiss_icp.yaml` uses 0.5 m minimum range, 0.2 m voxels, and deskewing enabled. The legacy settings were 5 m, 1 m, and deskewing disabled. The current candidate settings are for comparisons with shared input and still need robot validation. The scan converter consumes the full deskewed current frame, while registration uses voxel keypoints. [Replay with both backends](VALIDATION.md#replay-with-both-backends)

## SLAM orchestration and frames

- **Inputs and publishers.** The standalone MID360 entry provides raw lidar and IMU. Combined mapping selects one odometry backend. The adapter transforms pose, twist, and covariance using the mounting calibration without relabeling the native child frame. It publishes `/odometry`, the single `odom → base_link` transform, and the base-to-sensor static transforms from the same calibration.
- **Scan and clock.** Body crop transforms the deskewed cloud at its timestamp, validates the layout, and drops frames missing TF or valid points. Combined launch checks cloud output, SLAM frames, and the scan topic against the mount profile. Odometry, mapping, and visualization share the wall clock for live runs or `/clock` for replay.
- **Mapping and resuming.** SLAM Toolbox publishes `map → odom` online, while AMCL publishes it for saved-map localization. Resume launch verifies the archive pair and only forwards scans after a valid restored grid arrives. Archive damage, timeouts, or an unexpected critical process exit shut down the launch with an error.
- **Launch settings.** `profile.launch.py` reads `config/robot.yaml` by default. Odometry and scan conversion can run separately with the same calibration. Paths resolve relative to the profile. The robot Nav2 entry uses external base odometry. [Launch relationships](structure.md#launch-and-runtime-relationships) · [Robot configuration](setup.md#robot-configuration)

## Nav2 configuration and launch

- **Configuration.** Common parameters and mode overlays are separate. Modes share the robot footprint, clock, and frames. The controllers use the legacy DWB settings and the legacy MPPI `FollowPath` settings as a baseline. Tracking uses the old DWB `Tracking` and `TrackingCruise` settings. Composition validates the MPPI period and behavior-tree controller and goal checker references. Robot controller parameters still need target testing.
- **Commands and maps.** Controller and recovery velocity commands pass through the velocity smoother. Mapless mode uses rolling costmaps without a static layer. Launch explicitly supplies frames to Humble's `RemovePassedGoals`. The inactive EKF keys `kissicp` and `kissicp_config` were removed. Lidar odometry is used through the external-odometry mode. [Nav2 Humble RemovePassedGoals](https://github.com/ros-navigation/navigation2/blob/humble/nav2_behavior_tree/plugins/action/remove_passed_goals_action.cpp)
- **Processes.** One standalone-process launch graph starts Nav2 after input readiness and checks lifecycle activation. Monotonic wall-clock timeouts still work with the simulation clock paused. Measure CPU and message overhead on the robot to assess whether composed processes would help.

## Generated artifacts and paths

| Path | Cleanup |
| --- | --- |
| `build/` and `install/` | Local colcon artifacts. Clear them for a full rebuild, then rebuild before running `./tk`. |
| `log/`, Python caches, and test caches | Keep logs and reports needed for investigation before clearing generated data. |
| `src/map_studio/web/node_modules/` and `src/map_studio/web/dist/` | Can be regenerated from the pinned dependencies. Build the frontend first if you need colcon to install it. |
| `config/local/`, `config/replay.yaml`, `config/resume.yaml`, `data/maps/`, and `data/bags/` | Git ignores these by default. Keep calibration, field settings, maps, pose graphs, and recordings per robot. |
| `fast_lio_output/` | The Git-ignored default algorithm output. Archive any point clouds or logs needed for follow-up before deleting them. |

Clean specific paths rather than sweeping the workspace. A running robot needs `install/`, and Livox installation is managed in its own workspace. Migrate the source and the robot's configuration and data, then rebuild on the target computer. [Workspace build](setup.md#build-the-workspace) · [Development retest](VALIDATION.md#pre-deployment-development-retest)

## Build and validation record

The independent Livox driver, SDK2, and both odometry packages built on Ubuntu 22.04 / ROS 2 Humble. Check the artifacts and regressions from the built `tk27_navigation` root.

```bash
source install/setup.bash
ros2 pkg prefix fast_lio
ros2 pkg executables fast_lio
ros2 pkg prefix kiss_icp
ros2 pkg executables kiss_icp
ctest --test-dir build/fast_lio --output-on-failure
ctest --test-dir build/kiss_icp --output-on-failure
```

`fastlio_mapping` and `kiss_icp_node` resolve to `install/fast_lio` and `install/kiss_icp` in this workspace. Both `fast_lio_runtime_test` and `kiss_input_test` passed. In the combined launch, synthetic clouds and IMU exercised base odometry, scan-time TF, grid save and reload, and pose-graph resuming. [FAST-LIO retest](VALIDATION.md#fast-lio-build-and-launch-retest) · [KISS-ICP validation](KISS_ICP_MIGRATION.md#validation-scope)

Robot checks still include MID360 deskewing, calibration, latency, ICP degeneration, and map quality. FAST-LIO2's other lidar branches still need runtime acceptance. For repeat comparisons, record the same raw topics in one area and use the same geometry settings and playback rate. [Robot procedure](VALIDATION.md#on-robot-saving-and-navigation) · [Input replay](VALIDATION.md#replay-with-both-backends)
