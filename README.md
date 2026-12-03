# tk27_navigation

English · [简体中文](README.zh-CN.md)

A Tinker mapping and navigation workspace for Ubuntu 22.04 and ROS 2 Humble. The SLAM stack uses raw MID360 point clouds and IMU data with FAST-LIO2 or KISS-ICP. Nav2 supports online mapping, saved-map localization, and mapless navigation with DWB, MPPI, and the existing behavior trees.

[Build and configure](#build-and-configure) · [Run the stack](#online-mapping-and-navigation) · [ROS 2 node communication](#ros-2-node-communication) · [Save and resume maps](#save-resume-and-map-studio)

## Build and configure

Install ROS 2 Humble and build the Livox driver in a separate workspace. From this repository's root, run:

```bash
source /opt/ros/humble/setup.bash
source /path/to/livox_ws/install/local_setup.bash
colcon build --base-paths src
source install/setup.bash
```

If you keep a `tk27_slam/` reference checkout, leave it out of package discovery and do not source it. In the [robot configuration](config/robot.yaml), select the SLAM backend, mounting calibration, clock, and Nav2 mode. The defaults are FAST-LIO2, DWB, wall-clock time, and a single robot in the root namespace. Put the robot's MID360 JSON in `config/local/MID360_config.json` and use measured mounting calibration. Nav2 does not launch the chassis, lidar, or camera drivers. [Dependencies and deployment](docs/setup.md)

## Online mapping and navigation

Source `install/setup.bash` in each terminal. Start each component separately, reusing any chassis or MID360 driver that is already running. The chassis driver comes from its own workspace.

```bash
ros2 launch tracer_base tracer_mini_base.launch.py
ros2 launch navigation_bringup robot_lidar.launch.py
ros2 launch navigation_bringup robot_slam.launch.py
ros2 launch navigation_bringup robot_rviz.launch.py
```

Set `nav2.mode: slam`. Once the map, laser scan, and TF align in RViz, start Nav2 in another terminal.

```bash
ros2 launch navigation_bringup robot_nav.launch.py
./tk status
```

The corresponding shortcuts are `./tk lidar`, `./tk slam`, `./tk rviz`, and `./tk nav`. These robot-level launch entries share `config/robot.yaml` by default. For playback, pass the same `config_file:=config/replay.yaml` to SLAM, RViz, and Nav2, enable `common.use_sim_time`, and let the bag publish `/clock`. Leave the live MID360 driver stopped.

Nav2's startup gate checks for fresh scans and odometry, connected TF, and a valid map when the mode requires one. In online mode, SLAM Toolbox publishes the reliable, transient-local `/map` and the `map → odom` transform. The odometry adapter supplies `/odometry` and `odom → base_link`. This entry does not start AMCL, Map Server, or the chassis EKF. For a custom profile, align the frame IDs in `slam.mount_file`, `slam.slam_params_file`, and `nav2.robot_file`. [Launch and interface details](docs/structure.md#launch-and-runtime-relationships)

## Saved maps, mapless mode, and external inputs

- **Saved-map localization.** Stop online SLAM and the previous Nav2 launch, leaving the drivers running. Set `nav2.mode: mapped` and `nav2.map`. Start `./tk odom`, `./tk scan`, and `./tk nav` in separate terminals. Set the initial pose in RViz so AMCL can publish `map → odom`. Keep the image at the path referenced by the map YAML.
- **Mapless navigation.** Set `nav2.mode: mapless` and remove `nav2.map`. Start the same odometry, scan, and navigation components. Goals are in `odom`. The rolling global costmap is 12 × 12 m by default and is intended for local goals.
- **External inputs.** The low-level `navigation.launch.py` still supports the chassis EKF, or `odometry:=external` with a `robot_file` that matches the user's odometry source. The low-level `navigation_bringup/slam.launch.py` consumes external SLAM by default and can also include a `slam_launch`. Prefer `robot_nav.launch.py` with this workspace's SLAM stack because it selects the matching `/odometry` profile.

To run only 2D mapping with an existing LaserScan source and base TF, use `ros2 launch slam_bringup mapping.launch.py`. The standalone launch files retain their `namespace` options. The shared robot profile and the diagrams below describe one robot in the root namespace.

## ROS 2 node communication

The three diagrams show the main topics, actions, services, TF, and startup relationships for `robot_nav.launch.py` with external lidar odometry. Action arrows point from client to server. Names repeated across panels refer to the same ROS endpoints. Routine ROS plumbing and debug topics are omitted.

**Observed wiring in the stock Humble profile.** The scan node publishes `/scan`, but the two costmaps subscribe to `/local_costmap/scan` and `/global_costmap/scan`. The controller subscribes to `/odom`, while the adapter publishes `/odometry`. The diagrams mark these three subscriptions as having no matching publisher in the observed profile. The input gate checks the upstream scan and odometry topics, so passing it does not verify these downstream connections. [How to inspect the live graph](docs/VALIDATION.md#inspect-the-live-ros-graph)

### Online SLAM

![Online SLAM ROS 2 graph showing the MID360 input chain, SLAM Toolbox, Nav2 actions and costmaps, the velocity path, and unmatched subscriptions](docs/diagrams/nav2-slam.svg)

### Saved-map localization

![Saved-map ROS 2 graph showing Map Server, AMCL, initial pose and TF, Nav2 actions and the velocity path, and unmatched subscriptions](docs/diagrams/nav2-mapped.svg)

### Mapless navigation

![Mapless ROS 2 graph showing lidar odometry, rolling costmaps in odom without a map server, Nav2 actions and the velocity path, and unmatched subscriptions](docs/diagrams/nav2-mapless.svg)

## Save, resume, and Map Studio

`./tk save site` saves the grid (`.yaml` and `.pgm`) and pose graph (`.posegraph` and `.data`) in `data/maps/`. Use the grid for visualization and AMCL localization. To resume mapping, set the `slam.pose_graph` prefix and the base pose `slam.start_pose: [x, y, yaw]` in the saved map, then restart SLAM. Use `./tk record site` to record raw MID360 point clouds and IMU in `data/bags/`. [Saving and resuming](src/slam_bringup/README.md#resume-mapping-from-a-pose-graph)

Map Studio is an optional local browser tool. After building its frontend and installing the Python dependencies, use `./tk studio` to map, save, resume, or localize. Use `./tk poses` to edit maps and mark poses offline. Stop any equivalent manual processes before handing control of the robot to Map Studio. [Setup](docs/setup.md#map-studio) · [Map Studio guide](src/map_studio/README.md)

[Architecture](docs/structure.md) · [Migration and source provenance](docs/MIGRATION.md) · [Validation and robot acceptance](docs/VALIDATION.md)
