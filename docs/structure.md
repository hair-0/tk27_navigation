# Architecture and workspace layout

`tk27_navigation` provides mapping and navigation on Ubuntu 22.04 / ROS 2 Humble. It consumes data from independent MID360, chassis, and camera drivers and supplies lidar odometry, 2D mapping, map browsing and archiving, and Nav2 localization and navigation. See the [README](../README.md) for commands and the [migration record](MIGRATION.md) for provenance and acceptance.

## Directories and packages

```text
tk27_navigation/
├── README.md                         Features and commands
├── tk                                Startup, status, save, and record commands
├── config/
│   ├── robot.yaml                     Shared robot profile
│   └── local/                         Robot-specific JSON and calibration
├── data/
│   ├── maps/                          Grids, pose graphs, and named poses
│   └── bags/                          Recordings and replay samples
├── src/
│   ├── fast_lio/                      FAST-LIO2, IKFoM, and ikd-Tree
│   ├── kiss_icp/                      KISS-ICP ROS node and C++ core
│   ├── odometry_adapter/              Sensor-to-base odometry conversion
│   ├── slam_bringup/                  Lidar, odometry, scan conversion, SLAM, and RViz2
│   │   ├── launch/
│   │   ├── config/
│   │   ├── rviz/
│   │   └── src/                       Body crop and resume scan gate
│   ├── navigation_bringup/            Nav2 and robot launch orchestration
│   │   ├── launch/
│   │   ├── navigation_bringup/         Parameters, orchestration, and readiness
│   │   └── behavior_trees/
│   ├── navigation_config/             Nav2 parameters and robot profiles
│   │   └── config/
│   └── map_studio/                    Browser tools for maps and named poses
│       ├── map_studio/                 Python server, ROS I/O, and process management
│       └── web/                        React, TypeScript, and Vite
├── tools/                             SLAM checks and isolated navigation tests
└── docs/                              Architecture, migration, validation, and provenance
```

| ROS package | Responsibility |
| --- | --- |
| `fast_lio` | Runs `fastlio_mapping`. Fuses MID360 clouds and IMU into sensor odometry and deskewed clouds. |
| `kiss_icp` | Runs `kiss_icp_node`. Registers point clouds to produce lidar odometry and deskewed clouds. The bundled core uses system Eigen, Sophus, TBB, and robin-map. |
| `odometry_adapter` | Transforms sensor pose, twist, and 6×6 covariance to the base, retaining timestamps and publishing dynamic and static TF from shared calibration. |
| `slam_bringup` | Selects and wires an odometry backend, crops chassis points in the base frame, converts scans, and runs SLAM Toolbox. Also supplies independent MID360 and RViz2 launch entries. |
| `navigation_bringup` | Provides robot launch entries, the Nav2 node graph, parameter composition, input and lifecycle readiness checks, and behavior trees. |
| `navigation_config` | Installs shared Nav2 parameters, mode and controller overlays, localization and EKF parameters, and example robot profiles. |
| `map_studio` | Browses and edits maps and named poses. Optionally uses ROS services and launches for mapping, saving, resuming, and saved-map localization. |

The algorithm, adapter, SLAM, and Nav2 packages have local regression tests. Map Studio keeps Python tests in `test/` and frontend tests in `web/`. `tools/check_slam.py` inspects messages, timestamps, and TF in a running graph. `tools/smoke_navigation.py` and `tools/check_failures.py` exercise navigation and failure paths in isolated ROS domains. [Test procedures](VALIDATION.md)

## Build order and deployment directories

```text
Ubuntu 22.04 / ROS 2 Humble
    └── Separate Livox workspace, livox_ws
            ├── Livox SDK2
            └── livox_ros_driver2
                    └── tk27_navigation
                            ├── C++ nodes, Python packages, and configurations
                            └── Map Studio static website (optional)
```

1. **System underlay.** Humble supplies the ROS 2 toolchain and messages. C++ builds use CMake, colcon, PCL, and Eigen. KISS-ICP also uses Sophus, TBB, and robin-map. Install SLAM Toolbox, `pointcloud_to_laserscan`, RViz2, Nav2, and `robot_localization` as needed. [System dependencies](setup.md#ubuntu-2204-system-dependencies)
2. **Driver underlay.** Use the local Humble Livox prefix. On a new installation, build SDK2 and `livox_ros_driver2` into one separate prefix. SDK2 supplies hardware communication. The driver supplies the MID360 node and `CustomMsg`. FAST-LIO2 requires this interface at build time even though the standard MID360 profile uses PointCloud2 at runtime. [Livox workspace](setup.md#independent-livox-workspace)
3. **Optional frontend.** If using Map Studio, build `web/dist` from the locked dependencies in `src/map_studio/web` before colcon. The install step copies the static files to the package share directory. [Map Studio setup](setup.md#map-studio)
4. **Project overlay.** In a fresh shell, load Humble and Livox, then build the seven packages under `src/` from the `tk27_navigation` root. Ament should locate `livox_ros_driver2` in the separate prefix and the algorithm and bringup packages in the local `tk27_navigation/install`. `install/setup.bash` sets `TK27_SLAM_ROOT` to the source root for this build. Map Studio prefers `.venv/map-studio`. [Workspace build](setup.md#build-the-workspace)

Build `build/`, `install/`, and `log/` separately on development and robot computers. Copy the source and any required robot configuration and maps for deployment. Use any writable workspace location and either a neighboring `livox_ws/install` or an existing robot prefix. FAST-LIO2 and KISS-ICP run on the CPU. RViz2 uses OpenGL in an accessible desktop session, on the robot or on another host connected to the same ROS graph.

| Files or data | Location |
| --- | --- |
| Shared launch files, parameters, behavior trees, and RViz2 presets | Maintained in the source packages and found in the installed share directories through Ament. |
| Single-robot profile and hardware JSON | Edit `config/robot.yaml`. MID360 defaults to `config/local/MID360_config.json`. Keep measured calibration and other robot-specific settings in `config/local/`. |
| Playback and resume profiles | Copy the profile to `config/replay.yaml` or `config/resume.yaml` and select it with `config_file`. |
| Maps and bags | Grid maps, pose graphs, and named poses go in `data/maps/`. Bags go in `data/bags/`. Map Studio accepts `MAP_STUDIO_MAPS_DIR` or `--maps-dir`. |
| Local build and verification artifacts | Stored in `build/`, `install/`, and `log/`. ROS logs default to `log/ros/`. |

Git ignores `config/local/`, local playback and resume profiles, `data/`, `.venv/`, and build and log directories. Deploy the matching hardware files, maps, and runtime profile separately.

## Launch and runtime relationships

For robot operation use the `navigation_bringup` `robot_*.launch.py` entries. Each starts one component and can be stopped or restarted in its own terminal. `./tk` is the shortcut. It loads the local install and dispatches the same component through `profile.launch.py component:=...`. [Field commands](../README.md#online-mapping-and-navigation)

Both routes read `$TK27_SLAM_ROOT/config/robot.yaml` by default. Startup logs show the resolved config path, component, and applicable backend or Nav2 mode. The single-robot entries use the root namespace. Use `config_file:=config/replay.yaml` for playback and set `use_sim_time: true` for SLAM, RViz2, and Nav2 through the shared profile. Play the point clouds, IMU, and `/clock` from the bag. Relative paths are resolved against the selected YAML's directory. [Robot configuration](../config/robot.yaml)

| Entry | Starts | Settings |
| --- | --- | --- |
| `robot_lidar.launch.py` | Independent Livox node. Publishes lidar clouds at 10 Hz in `livox360` and publishes IMU. | `mid360.config_path`, wall clock. |
| `robot_slam.launch.py` | Selected odometry backend, base adapter, body crop, LaserScan conversion, and SLAM Toolbox. | `slam.backend`, optional YAMLs, resume graph, and starting pose. |
| `robot_rviz.launch.py` | RViz2 with grid, LaserScan, and TF displays. | `rviz.rviz_config`, map frame, and topics. |
| `robot_odom.launch.py` | Odometry backend and base adapter. | Shared backend, mounting calibration, and algorithm parameters. |
| `robot_scan.launch.py` | Body crop and LaserScan conversion. | Shared backend, mounting calibration, and scan settings. |
| `robot_nav.launch.py` | Selected Nav2 mode with external base odometry. | `nav2.mode`, `nav2.map` for saved maps, controller, robot file, overrides, and readiness timeout. The default robot file is `tinker_slam.yaml`. |

Start the chassis separately before mapping. Then start MID360, SLAM, and RViz2 and verify map, scan, and TF before adding Nav2. For saved-map localization and mapless navigation, use the separate odometry and scan entries. Stop combined SLAM before switching to a saved map so AMCL is the only `map → odom` publisher. With an existing scan and base TF, use `mapping.launch.py` for SLAM Toolbox alone. [Standalone SLAM interfaces](../src/slam_bringup/README.md)

### SLAM data and frames

```text
MID360 /livox/lidar (FAST-LIO2 also reads /livox/imu)
    └── FAST-LIO2 or KISS-ICP
            ├── Native sensor odometry → base adapter → /odometry and odom → base_link
            └── Deskewed cloud → timestamped TF lookup and body crop → /scan
                                                                      │
                                             /scan and TF → SLAM Toolbox
                                                                      └── /map and map → odom
```

FAST-LIO2's native child frame is the IMU, and KISS-ICP's is the lidar. The crop node looks up TF at the cloud timestamp and removes the points inside the base-frame box in `robot_mount.yaml`. The converter uses height, angle, and range from `scan.yaml`. The scan and corresponding odometry share the same time base. Raw clouds must preserve per-point time and the correct frame. The algorithm YAML specifies the units and whether timestamps are absolute or relative. [Mounting and scan conversion](../src/slam_bringup/README.md#mounting-configuration-and-tf)

| Transform | Standard publisher |
| --- | --- |
| `odom → base_link` | `odometry_adapter`. The standard backends disable their own dynamic TF. |
| `base_link → livox360` | `odometry_adapter` using `robot_mount.yaml` calibration. |
| `base_link → lidar_odom_base` | `odometry_adapter` in FAST-LIO2 mode, using the fixed lidar–IMU calibration from the algorithm YAML. |
| `map → odom` | SLAM Toolbox in online SLAM, or AMCL in saved-map mode. |

Restart the entire SLAM pipeline after switching backends or seeking back in a recording. Online SLAM uses `odometry:=external`, with the adapter publishing `odom → base_link`. If you select the chassis EKF, the EKF owns that transform instead. For independent launches in multiple namespaces, assign unique frame IDs and verify the resolved TF and topic connections per robot.

### Map saving and resuming

Nav2 Map Saver produces `.yaml` and `.pgm` for viewing and saved-map localization. SLAM Toolbox stores constraints, poses, and scans in a matching `.posegraph` and `.data` pair to resume mapping. Resuming takes an approximate base pose `[x, y, yaw]` in meters, meters, and radians in the map. Startup validates the archive pair and waits for a valid restored occupancy grid before forwarding scans. It exits on timeout. Deploy the grid YAML and image with their relative paths intact. [Saving and resuming](../src/slam_bringup/README.md#resume-mapping-from-a-pose-graph)

## Nav2 modes and parameters

| Mode | Localization and map | Use |
| --- | --- | --- |
| `slam` | SLAM supplies the grid and `map → odom`. The default robot profile uses `/odometry`, `/scan`, and `/map` as upstream inputs. The gate subscribes to a frame-matched OccupancyGrid with reliable, transient-local QoS. The optional `slam_launch` takes `namespace` and `use_sim_time`. | Navigate while mapping. |
| `mapped` | Map Server loads the YAML. AMCL uses the initial pose and scan to localize. | Navigate on a saved map. |
| `mapless` | `odom` is the global frame. The costmaps roll, with a 12 × 12 m global window by default. | Navigate to local goals inside the window. |

The profile selects `nav2.mode` and defaults to `slam`. In `mapped` mode, set `nav2.map` to a grid YAML such as `../data/maps/site.yaml`. The standalone `navigation.launch.py` also supports a chassis EKF that consumes `tracer/odom` and publishes `odometry/filtered` and base TF. For another odometry source or simulator, use `odometry:=external` and set `robot_file` to the actual topics and frames.

The default Tinker footprint is approximately 0.95 × 0.50 m. In mapless mode, keep goals and the footprint inside the rolling window. Unknown space is initially free by default. The usable range depends on sensor observations, speed, and braking distance.

Nav2 composes parameters from the base and overlays in this order.

1. Load `nav2.yaml` and `controllers/dwb.yaml` or `controllers/mppi.yaml`.
2. Optionally merge `features/tracking.yaml`, then the selected `modes/*.yaml`.
3. Merge `localization.yaml` in saved-map mode, then merge `ekf.yaml`. The chosen odometry source determines whether to launch the EKF.
4. If selected, merge `layers/stvl.yaml` and replace the obstacle-layer plugins with the installed `spatio_temporal_voxel_layer`. The default is a local VoxelLayer and a global ObstacleLayer.
5. Apply user `overrides`, substitute robot frames, topics, and footprint, and set the clock and map path.

Mappings merge recursively and lists are replaced as a whole. `config_dir` can point to another config package. `robot_file` defines one robot's frames, topics, and footprint. `render_config` prints the composed settings. Launch creates temporary copies of the runtime parameters and behavior trees, then removes them on exit. It explicitly binds the frame arguments for Humble's `RemovePassedGoals`. Custom trees should use the frames of the selected mode.

Normal navigation uses `FollowPath` and `general_goal_checker`. Tracking trees share `Tracking`, `TrackingCruise`, and `tracking_goal_checker`. Final-stop trees terminate instead of tracking continuously. The application packages handle vision tracking and task coordination.

### ROS 2 communication maps

The [README maps](../README.md#ros-2-node-communication) show each mode separately for the shared profile on Humble. The action clients for planning, following, and recovery run in the navigator's behavior-tree helper nodes. The planner returns the path in an action result and the tree passes it to `/follow_path`. `/smooth_path` is available to custom trees and clients but is not called by the shipped default trees. Recovery also calls `/global_costmap/clear_entirely_global_costmap` and `/local_costmap/clear_entirely_local_costmap`. Both controller and recovery velocity commands flow through `/cmd_vel_nav → velocity_smoother → /cmd_vel`.

The diagram labels observed topic names. In this profile, the costmap scan subscriptions and controller odometry subscription do not match the scan and odometry publishers. See the [live graph checks](VALIDATION.md#inspect-the-live-ros-graph) for the exact endpoints. The open-loop velocity smoother does not subscribe to odometry.

To regenerate the English and Simplified Chinese SVGs after a topology change, install Graphviz and a Simplified Chinese font such as Noto Sans CJK SC (`fonts-noto-cjk` on Ubuntu). Then run this from the repository root:

```bash
python3 docs/diagrams/render_nav2_graphs.py
```

Launch checks packages and files before starting. By default, the input gate checks freshness, odometry frames, connected TF, and the map in applicable modes. Then launch starts navigation, the lifecycle manager activates its nodes, and the health check confirms the active state. Input and activation timeouts use wall time, and a critical process exit closes the same launch. Use `autostart:=false` for manual lifecycle management or `wait_for_inputs:=false` to debug startup alone. [Navigation launch implementation](../src/navigation_bringup/navigation_bringup/bringup.py)

## Map Studio and RViz2

RViz2 and the CLI cover viewing, saving, reloading, and resuming maps. Map Studio adds browser-based editing, named poses, mapping control, and localization on the same ROS interfaces. It reads the same `config/robot.yaml` and defaults to `data/maps/`. Its robot workflows manage their own chassis, lidar, and SLAM or localization processes. Stop equivalent manual processes before switching, so scan, map, and each TF link still have one publisher. The server defaults to `127.0.0.1:9080` and can be reached over SSH port forwarding. For browsing and editing only, use `--no-ros`. [Map Studio guide](../src/map_studio/README.md)
