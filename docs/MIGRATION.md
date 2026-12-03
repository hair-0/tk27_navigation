# Migration record

## tk27_navigation integration

The SLAM source is [pinned to tk27_slam commit `43d4c091de403ed04c95b25a7aec885bb82258e5`](https://github.com/hair-0/tk27_slam/commit/43d4c091de403ed04c95b25a7aec885bb82258e5). An upstream reference checkout does not participate in the build. The import includes committed source, parameters, and documentation, but not installed artifacts, calibration, maps, or bags from upstream.

| Area | Integration |
| --- | --- |
| SLAM | Replaced the mapping-only package with the full mapping pipeline while retaining the standalone SLAM Toolbox entry. Added FAST-LIO2, KISS-ICP, base odometry adaptation, point-cloud cropping, LaserScan conversion, RViz, and pose-graph resuming. |
| Nav2 | Retained the node orchestration, parameters, DWB and MPPI controllers, and public behavior trees. Added a shared robot profile and `robot_*.launch.py` entries. The robot-level navigation entry defaults to external odometry on `/odometry`. |
| Online interfaces | SLAM Toolbox publishes `/map` and `map → odom`, the adapter publishes `/odometry` and `odom → base_link`, and the scan layer publishes `/scan`. The default is one robot in the root namespace. Online mapping does not also launch AMCL, Map Server, or the chassis EKF. |
| Field tools | Imported `./tk` for startup, monitoring, saving, recording, and Map Studio. Web dependencies are installed separately. The existing chassis, camera, and Livox driver sources were not changed. |
| Build | Package discovery under `src/` finds the seven packages in this workspace. It does not reuse build directories from the old workspace. The build uses system Humble and an independent Livox installation. |

The integration build and tests are recorded separately below. Historical results do not replace tests on the target computer or robot. [Integration validation](VALIDATION.md#tk27_navigation-integration-validation) · [Deployment](setup.md) · [Launch and interfaces](structure.md)

## Upstream migration status

| Area | Completed and verified upstream | Remaining acceptance |
| --- | --- | --- |
| Source and build | Built all seven ROS packages and the independent Livox driver on Ubuntu 22.04 / Humble. Checked the installed package, SDK2 library, and parameter file origins. | Rebuild from source on the robot computer and verify its runtime paths. |
| Field commands | `./tk` provides shortcuts for startup, status, saving, recording, and Map Studio. Stub tests covered 12 command paths. In-process ROS tests exercised status reporting and pose-graph services. | Check interprocess DDS discovery, live map saving, and recording on the robot computer. |
| MID360 and shared profile | The default entry reads `config/robot.yaml`. The lidar, SLAM, RViz2, odometry, scan conversion, and Nav2 can be launched separately. Synthetic tests covered the relative MID360 JSON path, RViz2 presets, and shared clock setting. | Prepare the robot's JSON and measured mounting calibration, then check clocks, latency, and dropped frames. |
| FAST-LIO2 and KISS-ICP | Both backends use the same base odometry adapter, crop, LaserScan converter, and SLAM Toolbox. In 27 seconds of synthetic input, FAST-LIO2 produced 265 odometry and scan frames, and KISS-ICP produced 269. Each produced five distinct grids and passed publisher and same-timestamp TF checks. | Check live initialization, straight runs, turns, and a low-speed loop. Inspect map boundaries, orientation, scale, and runtime stability. |
| RViz2 | Imported the grid, LaserScan, and TF preset and independent launch entry. Verified topic settings, late map delivery, and process exit. | In a real desktop session, check alignment of the map, scan, and TF before accepting robot mapping. |
| Save and resume | Verified grid save and reload through Map Saver and Map Server. With a synthetic pose graph, verified restore, expansion, saving under a new name, and rejection of a damaged archive. | Save a robot map, verify AMCL localization, then resume from a known starting pose, align with the old map, and save an expanded map. |
| Nav2 | Verified all three modes with DWB and MPPI using synthetic navigation inputs. The shared launch also verified that missing input times out without starting the controller. | Verify real SLAM map, scan, odometry, and TF at the Nav2 consumers. Then check planning, low-speed goal completion, and stopping. |
| Map Studio | Imported map browsing, editing, build controls, saving, resuming, and localization. Uses the shared profile and `data/maps/`. The frontend production build and ROS I/O were verified. | Complete browser-based validation of robot workflows. |

- **2026-10-13.** Tksrv tested Nav2 in isolated ROS domains using synthetic map, scan, odometry, and TF. Tests covered lifecycle activation, planning, single and multi-pose goals, cleanup, and failure cases. The test fixture supplied outputs for the online SLAM mode. [Original navigation baseline](VALIDATION.md#2026-10-13-results)
- **2026-11-19 to 2026-11-20.** The development host verified both backends, grid reload, pose-graph resuming, and the robot YAML. In that round, 298 Python/ROS tests, four CTest groups, and 66 frontend tests passed. [Launch profiles](VALIDATION.md#shared-launch-profile-retest) · [Development retest](VALIDATION.md#pre-deployment-development-retest) · [Map Studio](VALIDATION.md#map-studio-source-validation)
- **2026-11-25.** Robot configuration and runtime data moved into the project directory, and the project profile became the default. All seven packages rebuilt, the shortcuts loaded, and 317 Python/ROS tests and four CTest groups passed. [Workspace configuration and shortcuts](VALIDATION.md#workspace-configuration-and-shortcut-retest)
- **2026-12-01.** Verified `./tk` dispatch, ROS graph observation, and archiving. Three archive tests passed, and Nav2 Map IO saved and reloaded the grid. [Field command retest](VALIDATION.md#field-command-retest)

## Legacy feature mapping

The reference source is `f82e397b0fb7ea2e3b179b95e9488fb0f452d04b`, the old repository's HEAD when it was inspected. The imported parameters and behavior trees retain their [source checksums](reference_checksums.json).

| Legacy feature | Replacement |
| --- | --- |
| Duplicate `bringup_launch`, `bringup_dwb`, and `full_dwb` entries | `navigation.launch.py` provides `mode` and `controller`. `bringup.py` defines the explicit Nav2 node list. |
| AMCL and Map Server | `mode:=mapped` uses `localization.yaml`. Load maps from an external path and keep the map YAML's referenced image relative to it. |
| EKF and `no_ekf` variants | Choose `odometry:=ekf` or `odometry:=external`. EKF parameters are in `ekf.yaml`. |
| SLAM navigation | `mode:=slam` consumes SLAM outputs. The `navigation_bringup` `slam.launch.py` can include an external SLAM launch. |
| Rolling costmap | `mode:=mapless` uses rolling costmaps in `odom`. |
| Large MPPI and DWB YAML files | `navigation_config` supplies common settings with controller, mode, and feature overlays. |
| Tracking, TrackingCruise, and eight public behavior trees | Shared `features/tracking.yaml`. Behavior tree filenames and controller IDs are unchanged. |
| STVL mode | Enabled through `layers/stvl.yaml`. Launch fails early if the plugin is absent. |
| Driver gating, navigation readiness, and crash handling | Dedicated readiness nodes and launch event handlers. |
| Multiple RViz entries | Mapping uses `slam_bringup/rviz.launch.py`. The navigation entry retains `rviz` and `rviz_config`. |
| Combined lidar driver and odometry entry | `slam_bringup` has separate entries for MID360, odometry, scan conversion, and mapping. It reuses the hardware driver. |
| FAST-LIO2 and KISS-ICP | Independent packages. The shared entry selects a `backend` and reuses base adaptation, cropping, and 2D mapping. |
| Map saving and restart from saved data | Nav2 Map Saver saves the grid. SLAM Toolbox saves the pose graph. `slam_bringup` accepts the archive prefix and a starting pose. |
| Map Studio | `src/map_studio` integrates mapping, saving, resuming, and Nav2 localization. |
| Visual tracking, `follow_server`, task behavior trees, and tools like `nav_monitor` | Kept in the upstream workspace or in separate application packages. Chassis and camera drivers are deployed separately. |

See the [cleanup notes](cleanup.md) for the FAST-LIO2, KISS-ICP, SLAM orchestration, and Nav2 changes.

## Pre-deployment and robot acceptance

### 1. Build and configure the robot computer

- [ ] Prepare the source, ROS 2 Humble, full Nav2, and the independent Livox driver on the robot computer. Build from the `tk27_navigation` root. Verify the origins of `livox_ros_driver2`, `fast_lio`, `kiss_icp`, `slam_bringup`, and the Nav2 packages.
- [ ] Provide `config/local/MID360_config.json` and the measured mounting calibration. Verify the wall clock, backend, and robot settings in `config/robot.yaml`. Record the source version, field parameters, and startup logs.

Acceptance means the robot computer can reproduce the deployment from source and load the intended packages and robot configuration. [Build commands](setup.md#build-the-workspace) · [Startup commands](../README.md#online-mapping-and-navigation) · [Verify package origins](setup.md#load-the-runtime-environment)

### 2. Live mapping and RViz2

- [ ] Run `./tk base`, `./tk lidar`, and `./tk slam` separately. Start the default FAST-LIO2 while stationary, then drive straight, turn in place, and complete a low-speed loop. Check the measured extrinsics, velocity direction, body crop, and retention of close obstacles.
- [ ] Open RViz2 on the robot desktop or on a terminal connected to the same ROS graph. Compare map boundaries, orientation, scale, and scan overlap. Check the `odom → base_link`, `map → odom`, and `/scan` publishers. Reopen the viewer to verify map delivery. Use the room sample to verify the display pipeline before working on the robot.
- [ ] Stop SLAM and repeat with KISS-ICP using the same mounting and scan configuration. Record output stalls, latency, dropped frames, registration degradation, and resource use.

Acceptance means live SLAM is stable, scan and odometry timestamps have matching TF, features in the map match the environment, and RViz2 can display the map and receive it after joining late. [Robot procedure](VALIDATION.md#on-robot-saving-and-navigation) · [RViz2 replay sample](VALIDATION.md#development-replay-sample)

### 3. Nav2, saving, and resuming

- [ ] After online mapping stabilizes, set `nav2.mode: slam` and run `./tk nav`. Use the [live ROS graph checks](VALIDATION.md#inspect-the-live-ros-graph) to verify connections at the two costmaps and the controller, not just readiness of the published inputs. Verify lifecycle activation, planning, low-speed short-goal completion, and stopping.
- [ ] Inspect the map in RViz2 and use `./tk save` on the mapping host to save `.yaml`, `.pgm`, `.posegraph`, and `.data` under one prefix. Stop combined SLAM and use the separate odometry and scan entries. Switch Nav2 to `mapped` with the saved grid. Set the AMCL initial pose from RViz2 and check scan alignment.
- [ ] Restore the pose graph from a known starting pose. Check alignment to the old map, enter a new area, and save the extended map under a new name. Keep the test report, map archive, resource measurements, and any issues.
- [ ] If the deployment uses namespaces, verify topics and TF with the standalone entries that support them. Test narrow corridors, moving people, and upstream tracking against their own requirements.

Acceptance means live robot mapping supports low-speed navigation, the saved grid supports AMCL localization, and the restored graph aligns with the old area and can be expanded and saved separately. [Robot procedure](VALIDATION.md#on-robot-saving-and-navigation) · [Resume from a pose graph](VALIDATION.md#resume-mapping-from-a-pose-graph)

### 4. Optional recording and playback

The robot uses live sensor data directly. Record raw MID360 point clouds and IMU when you need to reproduce a problem, compare backends, or tune parameters on a developer machine.

- [ ] Use `./tk record` to save a bag in `data/bags/`. Verify `/livox/lidar` and `/livox/imu` with `ros2 bag info`. Check point fields, the lidar frame, per-point time units, and the lidar and IMU time bases.
- [ ] Compare backends using the same bag, playback rate, geometry, and mapping parameters. Keep the interface report and RViz2 views. Record time to first map, P95 latency, output stalls, loop trajectory, map boundaries, and resource use.

[Recording](VALIDATION.md#build-and-record) · [Replay with both backends](VALIDATION.md#replay-with-both-backends)

### 5. Map Studio acceptance

- [ ] Install the Python web dependencies and run the HTTP tests on the target host. In a browser, check map browsing and editing, mapping startup and saving, defining a starting pose and resuming, control session release, and restarting after a failure.
- [ ] When testing with tinker-sim, check `/clock` and the base inputs. Compare map and pose views with RViz2 as needed.

[Map Studio acceptance checklist](../src/map_studio/README.md#acceptance-checklist)

## Algorithm provenance

- The FAST-LIO2 import scope and checksums are documented separately from later cleanup. [Initial import](FAST_LIO_MIGRATION.md) · [Current interfaces and cleanup](cleanup.md#fast-lio2) · [Original ikd-Tree notes](../src/fast_lio/include/ikd-Tree/README.md)
- The KISS-ICP wrapper and C++ core provenance and build changes are recorded in the migration notes. [Import and build](KISS_ICP_MIGRATION.md) · [Original C++ library notes](../src/kiss_icp/cpp/kiss_icp/README.md)
