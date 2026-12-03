# slam_bringup

This ROS 2 Humble mapping package does not depend on `navigation_bringup` or `navigation_config`. Each launch file can run on its own.

- `mapping.launch.py` starts only SLAM Toolbox with externally supplied scan and base TF.
- `odometry.launch.py` starts one odometry backend and the base odometry adapter.
- `scan.launch.py` removes points inside the chassis box and converts the backend's deskewed cloud to a LaserScan in the base frame.
- `slam.launch.py` combines odometry, scan conversion, and mapping.
- `mid360.launch.py` launches the MID360 node from the external Livox driver.
- `rviz.launch.py` opens a viewer for the grid, LaserScan, and TF.

FAST-LIO2 and KISS-ICP are separate packages. `odometry_adapter` handles the base conversion. [Robot procedure](../../docs/VALIDATION.md#on-robot-saving-and-navigation) · [Robot acceptance plan](../../docs/MIGRATION.md#pre-deployment-and-robot-acceptance)

## Build

Install Humble, SLAM Toolbox, `pointcloud_to_laserscan`, both backends' system dependencies, and the independent Livox driver. Build from the `tk27_navigation` root and load `install/setup.bash`. `slam_bringup` loads its configurations and RViz2 presets from the package share directory. `mapping.launch.py` can use an external scan and base TF directly. [System dependencies](../../docs/setup.md#ubuntu-2204-system-dependencies) · [Workspace build](../../docs/setup.md#build-the-workspace)

For provenance and changes, see [FAST-LIO migration](../../docs/FAST_LIO_MIGRATION.md), [cleanup notes](../../docs/cleanup.md), and [KISS-ICP migration](../../docs/KISS_ICP_MIGRATION.md).

## Shared launch profile

On a single robot, run `./tk lidar`, `./tk slam`, and `./tk rviz` from the project root. They share `config/robot.yaml`. Select the backend with `slam.backend` and set `slam.mount_file` to the measured calibration in `config/local/`.

For saved-map localization or mapless navigation, use `./tk odom` and `./tk scan` as inputs. The independent entries below help debug individual components. Source `install/setup.bash` before running them. [Robot configuration](../../docs/setup.md#robot-configuration) · [Startup commands](../../README.md#online-mapping-and-navigation)

## MID360

Run the Livox underlay's driver executable in a separate terminal.

```bash
ros2 launch slam_bringup mid360.launch.py config_path:="$TK27_SLAM_ROOT/config/local/MID360_config.json"
```

The launch validates the JSON file and publishes `/livox/lidar` at 10 Hz in frame `livox360` along with `/livox/imu`. This entry runs only the driver node. The base adapter supplies mounting TF, and the scan layer supplies `/scan`.

The old `driver.launch.py` already included the lidar, scan conversion, and mounting TF. On the robot, use the standalone MID360 entry in place of that part of the old launch.

## Standalone odometry

After the external driver supplies raw Livox PointCloud2 and IMU messages, start one of the backends.

```bash
ros2 launch slam_bringup odometry.launch.py
ros2 launch slam_bringup odometry.launch.py backend:=kiss_icp
```

The entry accepts `backend`, `params_file`, `mount_file`, `namespace`, and `use_sim_time`. Only the selected backend starts. The default is `fast_lio`. Leave `params_file` empty to use `config/fast_lio.yaml` or `config/kiss_icp.yaml`. A custom algorithm YAML and the combined launch's SLAM YAML must use one `/**: ros__parameters:` block so node-specific overrides do not bypass the launch checks. Missing or malformed files are reported.

Both backends use `/livox/lidar`, and FAST-LIO additionally uses `/livox/imu`. Raw clouds retain XYZ, `tag`, `line`, and `timestamp`. Both defaults assume absolute nanoseconds. For a different source, set the time unit and the absolute/relative time flag explicitly.

FAST-LIO publishes native odometry on `/fast_lio/odometry` with the IMU as the child frame. KISS-ICP publishes `/kiss_icp/odometry` with the incoming lidar frame as the child. The adapter publishes `/odometry` with pose in `odom`, twist in `base_link`, and the original timestamp. It transforms pose, twist, and the full 6×6 covariances, including the effects of mounting rotation and the angular velocity at an offset. KISS-ICP estimates velocity from consecutive poses and uses configurable heuristic covariances. This is not calibrated fused odometry.

## Mounting configuration and TF

`config/robot_mount.yaml` defines frame IDs and the base-to-lidar mounting transform. The historical default from the old driver sets `base_link → livox360` to a translation of [0.12, 0.0, 0.25] m and an identity quaternion. It is not a new measurement. Quaternions use x/y/z/w order, and matrices use row-major order.

FAST-LIO also reads lidar-to-IMU `extrinsic_T/R` from the selected algorithm YAML and computes `T_base_imu = T_base_lidar × inverse(T_imu_lidar)`. The default places the IMU at [0.131, 0.02329, 0.20588] m relative to the base. The base adapter and scan conversion share this calibration. The standard entry fixes `mapping.extrinsic_est_en: false` so FAST-LIO deskewing uses the same lidar–IMU calibration as the static TF.

The standard entry disables dynamic TF from the algorithms. The adapter is the only publisher of `odom → base_link`. It also publishes `base_link → livox360` and, with FAST-LIO, `base_link → lidar_odom_base`. Do not start duplicate mounting or legacy odometry TF broadcasters. Native odometry keeps its sensor child frame rather than relabeling it as `base_link`.

Both backends check the lidar message frame against the mount file. For example, the old `msg_MID360_launch.py` used `laser` at 20 Hz, while the legacy combined lidar entry used `livox360` at 10 Hz. Set the mount profile and `scan_time` for the actual input. Run the raw driver without the legacy scan converter and mounting TF.

## Scan conversion and combined mapping

```bash
ros2 launch slam_bringup scan.launch.py backend:=fast_lio

# Choose one backend for mapping on the robot
ros2 launch slam_bringup slam.launch.py backend:=fast_lio use_sim_time:=false
# Stop the previous run before switching to KISS-ICP
ros2 launch slam_bringup slam.launch.py backend:=kiss_icp use_sim_time:=false
```

The scan layer uses `/fast_lio/cloud_registered_body` or `/kiss_icp/cloud` by default. It takes the full deskewed current frame rather than sparse registration keypoints. The cloud timestamp matches the corresponding odometry. FAST-LIO uses the end of the scan, and KISS-ICP uses its midpoint.

Tinker's `body_crop` sets an inclusive box using `min` and `max` in the base frame. The crop node looks up TF at the cloud timestamp, excludes points inside the box, and publishes XYZ points in the base frame on `slam/cloud_cropped` with the timestamp unchanged. It skips and logs frames with missing TF, invalid layout, or no valid points after cropping. Other robots can omit `body_crop` in their mount file to feed the deskewed cloud directly into the converter. The converter takes its `target_frame` from the mount file's base frame and outputs the relative topic `scan`. [Humble scan converter](https://github.com/ros-perception/pointcloud_to_laserscan/blob/humble/src/pointcloud_to_laserscan_node.cpp)

`scan.yaml` retains the legacy height band, forward angular limits, and range. `scan_time` assumes a nominal 10 Hz scan period. These parameters and the crop box need robot measurements. FAST-LIO disables accumulated map publishing and PCD saving by default, while retaining a bounded trajectory and the current frame. KISS-ICP enables the separate current-frame output and leaves keypoint and local-map diagnostics off by default.

The combined entry accepts `backend`, `odometry_params_file`, `mount_file`, `scan_params_file`, `slam_params_file`, `namespace`, and `use_sim_time`. It checks that SLAM's base and odom frames match the mount profile, that `scan_topic` is the relative name `scan`, and that the selected backend publishes its current frame. If a critical process exits unexpectedly, the launch reports the process and exit code and shuts down the pipeline with an error. The independent MID360 launch uses the same exit handling.

The mapping-only entry is still available.

```bash
ros2 launch slam_bringup mapping.launch.py
```

It accepts `params_file`, `namespace`, `use_sim_time`, and the resume arguments. Its mode is fixed to mapping. It takes the scan, `odom → base_link` TF, and the scan frame's mounting transform and publishes `map`, `map_metadata`, and `map → odom`. It does not subscribe to Odometry messages. The legacy numeric settings came from the `slam_toolbox` section of `slam_params.yaml`. Inactive QoS overrides were removed and topic names made relative.

## View and save maps in RViz2

Start `./tk rviz` from the project root after mapping starts. The viewer and mapping host must use the same ROS domain. The top-down preset uses `map` as the fixed frame, displays TF, and subscribes to `map` and `scan`. The Map display uses reliable, transient-local QoS for late delivery. LaserScan uses best effort.

```bash
./tk rviz
```

```bash
# For SLAM playback in the robot1 namespace with the bag clock
ros2 launch slam_bringup rviz.launch.py namespace:=robot1 use_sim_time:=true
```

Pass the actual `map_topic`, `scan_topic`, and `map_frame` when using custom names, or provide your own `rviz_config`. Match the ROS domain and `use_sim_time` to the mapping host. Check the Map and Laser Scan displays, confirm `map → odom → base_link`, and compare walls against the scan.

A 45-second synthetic room replay previously verified the grid, scan, and TF. Saving with Map Saver and reloading with Map Server also passed. Use the [development replay sample procedure](../../docs/VALIDATION.md#development-replay-sample) to verify the RViz2 window itself.

Save on the mapping host as the user running SLAM Toolbox. The command shares its map directory with Map Studio. The grid is for viewing and localization, and the pose graph is for resuming. Pick a new name for each save.

```bash
./tk save tinker_loop
```

If a standalone entry uses a namespace, call Nav2 Map Saver and the SLAM Toolbox serialization service directly with that namespace prefixed to the map topic and service name.

To check a saved grid in the same RViz2 view, stop the mapping process that publishes `/map` and start Map Server in a separate terminal. The example uses `tinker_loop.yaml`, but a saved replay grid such as `room.yaml` also works. Source `install/setup.bash` before running native ROS commands.

```bash
map_base="${MAP_STUDIO_MAPS_DIR:-$TK27_SLAM_ROOT/data/maps}/tinker_loop"
ros2 run nav2_map_server map_server --ros-args -p yaml_filename:="${map_base}.yaml"
```

Activate Map Server in another terminal, then open RViz2. If only the static grid is needed, turn off Laser Scan and TF in Displays.

```bash
ros2 lifecycle set /map_server configure
ros2 lifecycle set /map_server activate
./tk rviz
```

## Resume mapping from a pose graph

Both `mapping.launch.py` and the combined `slam.launch.py` accept `pose_graph` and `start_pose`. Pass the saved prefix or the `.posegraph` path. The same directory must have a corresponding `.data` file with the same prefix. `start_pose` is the approximate robot base pose `[x, y, yaw]` in the old map, in meters and radians.

With the robot profile, copy `config/robot.yaml` to `config/resume.yaml` and set `slam.pose_graph` (for example, `../data/maps/site`) and `slam.start_pose`. Select the profile with `config_file:=config/resume.yaml component:=slam` on the generic profile launch. When debugging the low-level entry, pass an absolute path to the same map.

```bash
ros2 launch slam_bringup slam.launch.py \
  pose_graph:="$TK27_SLAM_ROOT/data/maps/site" \
  'start_pose:=[1.2, -0.4, 1.57]'
```

Resuming uses a single `/**: ros__parameters:` block. The launch validates both archive files and the starting pose. New scans are forwarded only after the current SLAM Toolbox process publishes a valid grid from the restored map. If no map arrives within 60 seconds of wall time, launch reports an error and exits. After the first scan, check `map → base_link` and align with the old map before expanding it. Leave both arguments empty to start a new map. [Humble pose-graph loading](https://github.com/SteveMacenski/slam_toolbox/blob/humble/src/slam_toolbox_common.cpp)

## Namespaces, playback, and validation

Namespaces affect relative inputs and outputs. For example, `robot1` produces `/robot1/odometry`, `/robot1/scan`, and `/robot1/map`. The default inputs also become `/robot1/livox/lidar` and `/robot1/livox/imu`. If the external driver stays in the root namespace, use absolute input names in the algorithm YAML. TF and `/clock` remain global, and frame IDs are not automatically prefixed. For multiple robots, set matching, unique frame IDs in the mount and SLAM YAML files.

Live MID360 uses `use_sim_time:=false`. For playback, the bag publishes `/clock` and the mapping pipeline and RViz2 use `use_sim_time:=true`. A backward time jump or KISS-ICP registration loss makes the pipeline exit. Restart the entire pipeline instead of seeking backward or looping playback with state retained.

The standard single-robot SLAM and Nav2 integration uses the root namespace. See the [README communication maps](../../README.md#ros-2-node-communication) and [SLAM migration validation](../../docs/VALIDATION.md#slam-migration-validation) for the observed interfaces, both backends, and robot checks.
