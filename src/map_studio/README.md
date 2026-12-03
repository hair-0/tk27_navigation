# Map Studio

Map Studio migrated from `tk26_navigation/src/map_studio`. It controls mapping, saves and resumes maps, browses and edits grids, manages named poses, and runs saved-map localization. The server listens only on localhost. Use SSH port forwarding for remote access. Robot mapping, saving, resuming, and Nav2 integration can also be verified independently through the command line and RViz2. [RViz2 guide](../slam_bringup/README.md#view-and-save-maps-in-rviz2)

On Ubuntu 22.04 / Humble, the upstream frontend that includes resuming and starting poses was built and installed, 66 frontend tests passed, and 10 ROS I/O tests passed in an isolated domain after the ROS dependencies were installed. The current integration also ran the Python web tests. [Upstream source tests](../../docs/VALIDATION.md#map-studio-source-validation) · [Current integration results](../../docs/VALIDATION.md#integration-results)

## Install and run

Build the frontend and workspace and install the Python web dependencies. Robot mode also needs a chassis driver environment with `tracer_base` available. Put the vehicle's lidar JSON in `config/local/MID360_config.json`. The default `config/robot.yaml` points to it. Start from the project root. [Map Studio setup](../../docs/setup.md#map-studio)

```bash
./tk studio
```

Open `http://localhost:9080`. From a development machine, forward the port on the robot computer over SSH.

```bash
ssh -N -L 9080:localhost:9080 robot-user@robot-host
```

To browse or edit grids or mark poses without robot control, open the standalone editor.

```bash
./tk poses
```

The server and application-level `load_poses` use the project's `data/maps/` by default. Set `MAP_STUDIO_MAPS_DIR` to change the shared location. To pass server arguments, load `install/setup.bash` and run `ros2 run map_studio server`. Use `--maps-dir` to select an existing directory for this session and `--no-ros` to open only the map and pose editor.

For robot jobs, the server reads `config/robot.yaml`. Use `--robot-config` to choose another profile and `--mid360-config` to override its lidar JSON. The server prefers `.venv/map-studio`. `MAP_STUDIO_PYTHON` selects a different compatible interpreter. Use `--port` or `--web-dir` to change the port or static asset location.

## Start, stop, save, and localize

- **Robot mapping.** On the Build page, select FAST-LIO2 or KISS-ICP. The job inherits mounting and scan parameters from the robot profile. It checks `can0` and the MID360 configuration path, then manages the Tracer chassis, independent lidar, combined SLAM, and map-saving services. Stop equivalent manual processes first so that `/scan`, `/map`, and each TF link have one publisher. Stopping mapping stops those processes.
- **Save a map.** Use a new name for the grid (`.yaml` and `.pgm`) and pose graph (`.posegraph` and `.data`). The default directory is `data/maps/`. The UI reports the grid and pose-graph results separately.
- **Localize using a saved map.** On Poses, select a map and click Localize. Robot mode uses the profile's backend and scan parameters to start external base odometry, then starts Nav2 with the selected grid. Set the AMCL initial pose after it starts.
- **Simulation.** Start tinker-sim, then pass its actual source path with `ros2 launch map_studio sim_base.launch.py project_root:=/path/to/tinker-sim`. Alternatively, set `TINKER_SIM_ROOT`. The sim profile uses `/scan` and `odometry/filtered` from the simulated base and runs on simulation time.

Grid saving uses Nav2's `map_saver` and a lifecycle manager. Pose-graph saving uses the SLAM Toolbox serialization service. [Nav2 Humble map-saver launch](https://github.com/ros-navigation/navigation2/blob/humble/nav2_map_server/launch/map_saver_server.launch.py)

## Resume mapping API

Send `POST /api/procs/start` while keeping the `/api/ws` control session connected. Put the `client_id` from its `hello` message in the `X-Client-Id` header. Include the map name and initial base pose in the request.

```json
{
  "mode": "mapping",
  "target": "robot",
  "odom": "fast",
  "map_name": "site",
  "start_pose": {"x": 1.2, "y": -0.4, "yaw": 1.57}
}
```

`map_name` selects `site.posegraph` and `site.data` in the map directory. The pose is in meters and radians in the saved map frame. For simulation, pass `"target": "sim"` and omit `odom`. Resuming uses the same [map loading and scan-gating process](../slam_bringup/README.md#resume-mapping-from-a-pose-graph) as the SLAM launch.

On Build map, pick a map with a complete pose-graph archive. Click the robot's position on the map and drag in its heading direction, then click Continue mapping. After editing the frontend, run tests and rebuild inside `web` with Node 20 or later, then install the build with colcon. [Robot acceptance plan](../../docs/MIGRATION.md#pre-deployment-and-robot-acceptance)

## Acceptance checklist

1. Load `install/setup.bash` from a built `tk27_navigation` workspace. Put a test map's `.yaml` and image in `data/map-studio-test/`. Run `ros2 run map_studio server --no-ros --maps-dir data/map-studio-test` and verify viewing, saving edits under a new name, and naming poses in the browser.
2. Install the web test, Nav2 message, and SLAM Toolbox dependencies. Run `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 .venv/map-studio/bin/python -m pytest -q src/map_studio/test` in a test ROS domain. Keep real ROS tests in an isolated local domain.
3. In simulation, check control ownership across two pages, mapping start and stop, saving, the resume starting pose, and control release when a page disconnects. Verify that a failed mapping process reports an error and can be restarted. With tinker-sim's `/clock`, check consistency across scan, base odometry, and TF.
4. On the robot, repeat mapping and archiving. Verify that the pose graph loads, aligns, expands, and saves under a new name. [Robot resuming checks](../../docs/VALIDATION.md#resume-mapping-from-a-pose-graph)
