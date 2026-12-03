# Validation

This page separates the current integration results from the upstream record. Robot acceptance takes place on the Ubuntu 22.04 robot computer with that vehicle's MID360 and chassis setup. [Robot acceptance plan](MIGRATION.md#pre-deployment-and-robot-acceptance)

## tk27_navigation integration validation

### Reproduce the online interface test

Load the built workspace from this repository's root. Choose an unused local ROS domain for each test. Do not load a production workspace or connect to a robot. The test supplies synthetic LaserScan, base odometry, and base TF to a real SLAM Toolbox process. Only that process publishes `/map` and `map → odom`.

```bash
source install/setup.bash
export ROS_DOMAIN_ID=201 ROS_LOCALHOST_ONLY=1

# Input gate only. Requires SLAM Toolbox and the ROS message interfaces.
python3 tools/smoke_navigation.py --mode slam --slam-source toolbox --inputs-only --output-dir log/tk27_verification
python3 tools/smoke_navigation.py --mode slam --slam-source toolbox --inputs-only --missing-map --output-dir log/tk27_verification

# Full Nav2 runtime. Start navigation through the shared robot profile.
python3 tools/smoke_navigation.py --mode slam --slam-source toolbox --controller dwb --output-dir log/tk27_verification
python3 tools/smoke_navigation.py --mode slam --slam-source toolbox --controller mppi --output-dir log/tk27_verification
python3 tools/smoke_navigation.py --mode slam --slam-source toolbox --missing-map --output-dir log/tk27_verification
```

The positive case requires a late subscriber to receive the actual grid, exactly one publisher each for scan, odometry, and map, connected TF, and no AMCL, Map Server, or EKF. The full navigation check also requires seven active lifecycle nodes, a computed path, and completed single and multi-pose goals. The negative case leaves scan and odometry running but withholds map and map TF. It must time out on wall-clock time without starting the controller or publishing motion.

### Integration results

Completed on 2026-12-03 on an Ubuntu 22.04 / Humble development machine. The independent Livox installation served as the build underlay. Full Nav2 runtime dependencies were unpacked in a temporary prefix for the tests. The system ROS installation was not modified, and no robot was connected.

| Check | Result |
| --- | --- |
| Build and package origins | colcon discovered and built only the seven workspace packages. Algorithm and launch packages came from this workspace, and Livox came from the independent install. |
| Configuration and component regressions | 106 launch, SLAM configuration, and field-command tests passed. Four CTest groups for FAST-LIO2, KISS-ICP, base conversion, and SLAM launch passed. |
| Both backends start | FAST-LIO2 and KISS-ICP each started five nodes, exposed one scan and one base odometry publisher, and stopped all five processes cleanly. This check did not use real point clouds. |
| Online SLAM with Nav2 | A real SLAM Toolbox process produced a 160 × 160 grid. DWB and MPPI each activated seven lifecycle nodes, generated a path, and reached single and multi-pose goals. Late map delivery and input TF checks passed. |
| Other modes and failure paths | Saved-map tests with AMCL and mapless tests passed with both DWB and MPPI. The default EKF and all six tracking trees also passed. Without a map and its TF, the robot entry timed out without starting the controller. All five original startup and lifecycle failure checks passed. |
| Save and resume | `./tk save` produced the four grid and pose-graph files. After loading the saved graph, the resume gate received a valid map and forwarded scans. |
| Map Studio | 335 Python, ROS I/O, and HTTP/WebSocket tests and 66 frontend tests passed. The production web build was installed in the package share directory. |

Local logs are in `log/tk27_verification/`. Map Studio's Python tests used uvloop from `uvicorn[standard]` in the restricted environment. The online runs used synthetic sensors and a simple motion model. Live mapping for both backends, calibration, inter-host communication, obstacle avoidance, and braking still require the [robot procedure](#on-robot-saving-and-navigation).

### Inspect the live ROS graph

The [README communication maps](../README.md#ros-2-node-communication) were checked against the three active Humble graphs on 2026-12-03 in isolated local domains. The checks used `robot_nav.launch.py` in the single-robot root namespace and synthetic sensor inputs. The following subscriptions had **no matching publisher** in that setup.

| Subscribing node | Observed subscription | Standard producer output |
| --- | --- | --- |
| `/global_costmap/global_costmap` | `/global_costmap/scan` | Scan conversion publishes `/scan`. |
| `/local_costmap/local_costmap` | `/local_costmap/scan` | Scan conversion publishes `/scan`. |
| `/controller_server` | `/odom` | The base adapter publishes `/odometry`. |

Use node and topic introspection after the stack is active to check your resolved namespaces, remaps, and publishers.

```bash
ros2 node info /global_costmap/global_costmap
ros2 node info /local_costmap/local_costmap
ros2 node info /controller_server
ros2 topic info /scan --verbose
ros2 topic info /odometry --verbose
```

The startup gate checks `/scan` and `/odometry`, not the three subscriptions above. A passing gate or goal smoke test does not confirm live scan-driven costmap updates or controller odometry delivery. Check those connections separately before robot acceptance.

## Historical Nav2 validation

The 2026-10-13 runs used generated scan, odometry, TF, and maps on tksrv. They used isolated domains `ROS_DOMAIN_ID=187–197`, `ROS_LOCALHOST_ONLY=1`, and namespace `clean_test`, or `failure_test` for failure cases. No physical chassis was attached and no goals or velocity commands went to the production graph.

### Reproduce the original navigation baseline

Use a Humble host with a complete Nav2 installation. Build and run from the repository root. [Workspace build](setup.md#build-the-workspace)

```bash
source install/setup.bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q src/navigation_bringup/test

export ROS_DOMAIN_ID=187 ROS_LOCALHOST_ONLY=1
python3 tools/smoke_navigation.py --mode mapless --controller dwb
```

The AnyIO pytest plugin in the tksrv user's Python environment was incompatible with the system pytest. Disabling third-party plugin autoload lets the project tests run without changing the system Python installation.

`smoke_navigation.py` runs real Nav2 processes in an isolated domain. A simple differential-drive model consumes `cmd_vel` and supplies scan, odometry, and TF. The checks require all seven navigation lifecycle nodes to be active, `ComputePathToPose` to return a path, `NavigateToPose` to reach a goal with actual simulated movement, `NavigateThroughPoses` to complete, and child processes to exit within the timeout after SIGINT.

The historical `mapped` test used a generated room map and real AMCL. The historical `slam` test used the default `--slam-source fixture`, which supplies SLAM outputs without running the algorithm. The model has no realistic physics, sensor noise, or obstacle collisions. These checks demonstrate software plumbing, not robot obstacle avoidance or braking.

### 2026-10-13 results

| Check | Result |
| --- | --- |
| colcon build of two packages with only the Humble underlay | Passed |
| Configuration, modes, behavior-tree frames, controller timing, and EKF types | 35 passed |
| `mapless` with DWB and MPPI | Both passed |
| `mapped` with DWB and MPPI, using real AMCL | Both passed |
| `slam` with DWB and MPPI, using a fixture for map and TF | Both passed |
| `mapless` with DWB and the default EKF | Passed |
| Loaded and ran all six `tracking*.xml` files | Continuous trees stayed running and could be canceled. Final trees completed. |
| Missing map, missing STVL, and invalid mode | Exited nonzero before starting processes. |
| Missing inputs with simulation time paused | Wall-clock timeout before starting `controller_server`. |
| Bad controller plugin causing activation failure | Lifecycle check timed out and closed the launch. |
| Legacy parameter and behavior-tree checksums | All 11 files were unchanged. |

The final successful runs all passed child-process exit checks. Startup service queries were retried after request timeouts to avoid hanging on lost responses during discovery. Cleanup sent SIGINT only to the test's own launch parent, which shut down its children. The final mapless DWB run also covered all tracking trees.

Additional regression commands:

```bash
python3 tools/smoke_navigation.py --mode mapless --controller dwb --odometry ekf
python3 tools/smoke_navigation.py --mode mapless --controller dwb --tracking-bts
python3 tools/check_failures.py
```

Set an isolated `ROS_DOMAIN_ID >= 100` and `ROS_LOCALHOST_ONLY=1` first. The scripts refuse to run without explicit isolation.

## SLAM migration validation

The following development results come from upstream `tk27_slam`. Run the reproduction commands from this repository. See [setup](setup.md) for system dependencies, Livox, and Map Studio installation.

### Retest after installing dependencies

These synthetic-input checks ran on Ubuntu 22.04 / Humble on 2026-11-19.

| Check | Observed result |
| --- | --- |
| KISS-ICP build and CTest | `kiss_icp_node` built and `kiss_input_test` passed. |
| Combined KISS-ICP mapping | 12 synthetic clouds produced 12 base odometry messages, 10 scans with matching TF, and two grids. All five processes exited normally. |
| Map Saver and Map Server | Saved a 120 × 80 replay grid. Grid values, resolution, and origin matched on reload. Both the room sample and legacy map `1104` loaded. |
| Pose-graph save and resume | Serialized the graph built from synthetic scans. After restart and restore, the gate forwarded 19 new scans. The map could be saved under a new prefix. |
| RViz2 window | Found and launched installed RViz2, but the development session's display connection was denied. The visible window and map still required a desktop session. |

### FAST-LIO build and launch retest

The separate Livox workspace used the pinned SDK2 and matching legacy Humble driver revision. The checks verified `livox_ros_driver2_node`, the `CustomMsg` interface, and the SDK2 dynamic library path. With that underlay loaded, `fastlio_mapping` built and installed into `tk27_slam/install/fast_lio`, and `fast_lio_runtime_test` passed. [Livox workspace](setup.md#independent-livox-workspace)

The first `slam.launch.py backend:=fast_lio` run sent 15 synthetic clouds with per-point timestamps and 211 IMU messages. It received 12 base odometry messages, 11 scans with matching TF, and two valid grids. All five children exited normally.

### Clean workspace build

On 2026-11-20, a clean Ubuntu 22.04 / Humble build used the standard layout for the independent Livox driver and all seven `tk27_slam` packages. From outside the workspace, the installed `setup.bash` was checked for package origins, SDK2 libraries, launch arguments, RViz2 presets, Nav2 parameter composition, and Map Studio assets. The install used real files.

Both backends ran from the install and replayed a 27-second synthetic sample. FAST-LIO received 265 scans and KISS-ICP received 269. Each generated five distinct grids, passed interface checks, and exited normally. That round passed 280 Python/ROS tests, four CTest groups, and 66 frontend tests. The build, path checks, and replay reports were from the development host.

### Shared launch profile retest

On 2026-11-20, the installed robot entries were sourced from outside the workspace. A shared test YAML resolved the relative MID360 JSON and provided RViz2 with the view file and shared clock setting. Both checks used stub executables. In an isolated ROS domain, online Nav2 waited for map, scan, odometry, and TF for the YAML's configured timeout, then exited nonzero without starting the controller.

Through the robot entry, the same synthetic bag yielded 265 FAST-LIO scans and 269 KISS-ICP scans. Each backend produced five distinct grids and passed the report's timestamped scan and odometry TF checks. The first FAST-LIO stop escalated to SIGTERM. Retesting with Linux pidfd child waiting let all five exit normally in about 0.22 seconds. A separate test loaded a pose graph with a relative path containing spaces and an initial pose from YAML and received the restored grid.

There were 298 passing Python/ROS tests and four CTest groups, covering config validation, launch files, and Map Studio startup and ROS I/O. This was a development check. Live lidar, visible RViz2 rendering, and complete Nav2 integration remained for the robot computer. [Robot procedure](#on-robot-saving-and-navigation)

### Pre-deployment development retest

On 2026-11-19, two synthetic MID360 inputs were used. The samples, reports, and maps were temporary and were cleaned up. The first, `synthetic_mid360`, was a 27-second out-and-back recording with 269 raw-format clouds and 2701 IMU messages. Each backend ran at the recorded rate in its own isolated ROS domain and used `tools/check_slam.py` for reporting.

| Backend | Odometry frames | Scan frames | Distinct grids | Interface report |
| --- | ---: | ---: | ---: | --- |
| FAST-LIO | 265 | 265 | 5 | Passed |
| KISS-ICP | 269 | 269 | 5 | Passed |

Both reports found matching timestamps for scan and odometry TF and passed the publisher checks. Map Saver and SLAM Toolbox saved readable `.yaml`, `.pgm`, `.posegraph`, and `.data` files with the same prefix for each run.

Both archives restored their grids before new input was published. A turn-only sample restored the map and forwarded scans but did not expand the bounds. Humble's scan acceptance also checks XY translation, so the second test used `synthetic_turn_and_move`, a 21-second sample with translation after map reception and unchanged mapping parameters. Both backends extended the left boundary from −0.12 m to −3.44 m. The expanded archives were saved under new names and reloaded as a 249 × 106 grid in Map Server. Map Studio recognized the pose-graph file pairs for both original and expanded maps. [Humble scan acceptance](https://github.com/SteveMacenski/slam_toolbox/blob/humble/src/slam_toolbox_common.cpp#L474-L518)

A missing `.data` and a damaged archive each made startup exit nonzero. No scans passed through for the damaged archive. Tests covered independent RViz2 failures, normal exit, and closing it intentionally. The actual launch was also retested with stubs that exited with 0 and 7. All seven packages built together, and 279 Python/ROS tests, four CTest groups, and 66 frontend tests passed.

That round verified configuration and the input gate, but online Nav2 could not start because `nav2_controller` was missing. Map Studio HTTP and browser checks required FastAPI, Uvicorn, and httpx. [Robot acceptance plan](MIGRATION.md#pre-deployment-and-robot-acceptance)

### Workspace configuration and shortcut retest

On 2026-11-25, all seven packages built with temporary build directories on Ubuntu 22.04 / Humble. Loading the installation from outside the workspace resolved the profile and the Map Studio default map directory inside the project. Stub processes for the MID360 and RViz2 shortcuts verified JSON path, preset, clock, and clean shutdown.

There were 317 passing Python/ROS tests and four CTest groups. They covered three Nav2 mode parameters, calibration reuse by standalone odometry and scan conversion, and Map Studio paths and job configuration. HTTP tests require the Python web dependencies. [Setup](setup.md) · [Robot acceptance plan](MIGRATION.md#pre-deployment-and-robot-acceptance)

### Field command retest

The development host verified `./tk` on 2026-12-01.

| Check | Result |
| --- | --- |
| Commands and environment | Stubs checked argument dispatch for 12 field commands, the working directory, and ROS domain inheritance. Help worked via the script path from outside the repository. |
| Status | In-process ROS nodes and synthetic publishers verified counts on five topics. The controller state was read via the lifecycle service. |
| Save archive | Three pytest cases covered final YAML references, rejecting missing files, and rolling back after a path collision. A typed in-process pose-graph serialization request passed. Humble Nav2 Map IO saved and reloaded the archived PGM and YAML. |

Interprocess DDS discovery and service calls, live MID360 mapping, saving and recording, and driving remained robot-computer checks. [Field commands](../README.md) · [Robot procedure](#on-robot-saving-and-navigation)

To rerun the archive tests from the project root:

```bash
PYTHONDONTWRITEBYTECODE=1 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 \
  python3 -m pytest -q -p no:cacheprovider tools/test_field_ops.py
```

### Build and record

Build and verify the target installation, and record the system dependencies and source version. Follow the [robot procedure](#on-robot-saving-and-navigation) for live mapping. [Build](setup.md#build-the-workspace) · [Verify package origins](setup.md#load-the-runtime-environment)

Record the raw topics during integration when you need to replay or compare backends on a development host. Use the already running independent MID360. Let the IMU initialize while stationary, then drive straight, turn in place, and return to the start. Verify lidar frame `livox360` and point fields `intensity`, `tag`, `line`, and `timestamp`. Check that point time is absolute nanoseconds and that clouds and IMU share the same clock. Use `ros2 bag info data/bags/mid360_loop` to verify both topics after recording. Keep the bag path, date, input fields, and timing information. Source the local installation before inspecting the raw topics directly.

```bash
ros2 topic echo /livox/lidar --once --field header
ros2 topic echo /livox/lidar --once --field fields
ros2 topic echo /livox/imu --once
./tk record mid360_loop
```

### Replay with both backends

Use the same unused ROS domain in every replay terminal, for example `ROS_DOMAIN_ID=203` and `ROS_LOCALHOST_ONLY=1`. From the `tk27_navigation` root, start the observer, then SLAM, then playback. Copy `config/robot.yaml` to `config/replay.yaml` and set `common.use_sim_time: true` and `slam.backend: fast_lio`. The bag supplies the raw clouds and IMU. [Robot configuration](setup.md#robot-configuration)

```bash
# Terminal A
python3 tools/check_slam.py --output log/slam/fast_lio.json --ros-args -p use_sim_time:=true
# Terminal B
ros2 launch navigation_bringup robot_slam.launch.py config_file:=config/replay.yaml
# Terminal C
ros2 bag play data/bags/mid360_loop --rate 1 --clock 100 --topics /livox/lidar /livox/imu
```

After playback, let the nodes drain the received frames. Stop the observer with Ctrl+C and inspect the JSON. Stop SLAM, change `slam.backend` in the same profile to `kiss_icp` and the report path to `log/slam/kiss_icp.json`, then repeat. Keep the raw bag, playback rate, extrinsics, crop, and mapping settings the same. Record each backend's parameters, logs, screenshots of the important sections, and resource use.

Use `ros2 launch navigation_bringup robot_rviz.launch.py config_file:=config/replay.yaml` during playback to check Map, Laser Scan, and TF. Open RViz2 again after the map stabilizes to verify late delivery.

The report checks frames, increasing timestamps, same-timestamp odometry and TF poses, and scan-to-base TF at scan time. It requires `map → odom` and at least two grids with different content. It also checks for duplicate topic publishers, duplicate base TF timestamps, and unexpected parents for `odom` or `base_link`. The command exits nonzero if a check fails.

Frequency, longest interval, and the end-of-bag time offset between raw lidar and output are computed from message timestamps. Latency is ROS receive time minus message time. Compare P95 latency between the first and second halves for backlog. The report separates the last scan's offset from the last received map and from the last map content change, distinguishing stalled publishing from repeated identical maps. `passed` refers to the interface checks. Interpret timing and map changes against movement and exploration in the bag. A stationary robot in a known area may leave the map unchanged.

Time to first map uses wall time, and start-to-end XY distance comes from odometry. Assess the map and loop trajectory in RViz and check launch logs for dropped scans, registration exits, and clock errors.

### Basic RViz2 workflow

`slam_bringup` installs a standalone RViz2 launch with Map, LaserScan, and TF displays. Open it in a running ROS graph with a map. Verify that a late Map display receives the grid, LaserScan aligns, and TF is connected. Close and reopen RViz2 and confirm that mapping continues. After saving the grid and pose graph, reload the grid with Map Server and inspect boundaries, orientation, and scale. [View and save maps in RViz2](../src/slam_bringup/README.md#view-and-save-maps-in-rviz2)

The development run covered the preset, default launch arguments, custom namespace, topic remapping, fixed frame, and simulation time. Verify the actual window on an Ubuntu desktop session. [Save and reload results](#retest-after-installing-dependencies)

#### Development replay sample

A 45-second synthetic room recording contained `/map`, `/scan`, `/tf`, and `/tf_static`. Frame-by-frame decoding verified matching scan timestamps and dynamic TF, with scan points on the room walls. In actual ROS playback, a subscriber joining about three seconds late still received the map and static TF, both published only once. A second replay used `/clock` and a real TF2 buffer. The five scans after late joining could each be transformed to `map` at their timestamp, and the forward range matched the known wall. The sample was removed. Prepare a bag and set `fixture` before rerunning.

On a development host with RViz2, use two terminals with the workspace loaded and the same unused ROS domain, such as 207 below. Start the player first, then open RViz2 before it finishes to inspect the map, scan outline, and TF.

```bash
# Terminal A, from the tk27_navigation root. Set fixture to your sample directory.
export ROS_DOMAIN_ID=207 ROS_LOCALHOST_ONLY=1
fixture=data/bags/room_sample
ros2 bag play "$fixture/room_bag" --clock 100 \
  --qos-profile-overrides-path "$fixture/playback_qos.yaml"

# Terminal B
export ROS_DOMAIN_ID=207 ROS_LOCALHOST_ONLY=1
ros2 launch slam_bringup rviz.launch.py use_sim_time:=true
```

The sample previously included `room.yaml` for a Map Server reload. `legacy_1104.yaml` is a resaved physical grid from the old project and was checked offline for pixels, resolution, and origin. Forty legacy map images decoded completely. `beijing_success1_fixed.pgm` failed because it had a Photoshop file header.

The room recording tests RViz2's map subscription, scans, and TF. To compare backend behavior with real sensors, use a raw MID360 bag with `/livox/lidar` and `/livox/imu`.

While the room recording plays, save the grid from another terminal in the same ROS domain. This creates a new directory for each run.

```bash
export ROS_DOMAIN_ID=207 ROS_LOCALHOST_ONLY=1
mkdir -p log/validation
save_dir=$(mktemp -d "$PWD/log/validation/rviz-saved.XXXXXX")
ros2 run nav2_map_server map_saver_cli -t /map -f "$save_dir/room_saved" --fmt pgm --mode trinary
ls -l "$save_dir/room_saved.yaml" "$save_dir/room_saved.pgm"
```

After playback, reload the saved YAML using the [Map Server procedure](../src/slam_bringup/README.md#view-and-save-maps-in-rviz2). For static reload, reopen RViz2 on the default clock and check boundaries, orientation, and scale. Prepare and copy the sample directory before rerunning. Use a running SLAM Toolbox process to create a pose-graph archive.

### On-robot saving and navigation

1. [Build on the robot computer](setup.md#build-the-workspace) and verify package paths. Start the chassis and MID360 independently in the root namespace. The old combined `driver.launch.py` also publishes scan and mounting TF, so use the independent driver entry for this stack. Put the vehicle's MID360 JSON in `config/local/MID360_config.json` and set `common.use_sim_time: false` in `config/robot.yaml`. Keep one ROS domain across the terminals. `./tk` loads the robot's installed workspace. [Robot configuration](setup.md#robot-configuration)

   ```bash
   # Run in separate terminals
   ./tk base
   ./tk lidar
   ./tk slam
   ./tk rviz
   ```

   Verify mounting calibration with live sensors. Adjust the box in `robot_mount.yaml` to cover the chassis in its navigation pose while keeping nearby obstacles visible. Check speed, direction, and map updates while stationary, driving straight, turning in place, and making a slow loop.

   Use `./tk status` to inspect publishers. With the workspace sourced, check verbose `ros2 topic info` and the TF tree for `/scan`, `/tf`, and `/tf_static`. The adapter publishes `odom → base_link` and the mounting transforms. SLAM Toolbox publishes `map → odom`. Record the interface report with `python3 tools/check_slam.py --output log/slam/robot.json`.
2. After online mapping stabilizes, leave combined SLAM running. Set `nav2.mode: slam` and start Nav2 in another terminal.

   ```bash
   ./tk nav
   ```

   Verify that the startup gate sees `/odometry`, `/scan`, `/map`, and connected TF. Use the [live graph checks](#inspect-the-live-ros-graph) to verify the actual subscribers at the costmaps and controller. Confirm lifecycle activation with DWB and a path from `ComputePathToPose` before a low-speed short-goal test that checks arrival and stopping.
3. On the SLAM Toolbox host, save the grid and pose graph as the same user that started mapping. Use a new name each time.

   ```bash
   ./tk save tinker_loop
   ```

   Check all four files (`.yaml`, `.pgm`, `.posegraph`, and `.data`) and reload the grid in RViz2. [RViz2 guide](../src/slam_bringup/README.md#view-and-save-maps-in-rviz2) · [Nav2 save command](https://github.com/ros-navigation/navigation2/blob/humble/nav2_map_server/src/map_saver/main_cli.cpp) · [SLAM Toolbox serialization service](https://github.com/SteveMacenski/slam_toolbox/blob/humble/srv/SerializePoseGraph.srv)

   To test saved-map localization, stop online Nav2, combined SLAM, and any standalone Map Server. Keep the live drivers. Set `nav2.mode: mapped` and `nav2.map` to the saved grid, such as `../data/maps/tinker_loop.yaml`. Run the following in three terminals. Odometry and scan conversion share the same backend, mounting, and scan settings.

   ```bash
   ./tk odom
   ./tk scan
   ./tk nav
   ```

   Verify that `map_server` publishes the saved grid. Use **2D Pose Estimate** in RViz2 to send an initial pose on `/initialpose`, then verify scan-to-map alignment. Navigation waits for localization TF. Set `nav2.input_timeout: 120` if needed.
4. Stop mapped navigation and the independent odometry and scan launches. Resume the pose graph from a known pose with live data. Check alignment, expansion, and saving separately. [Resume mapping](#resume-mapping-from-a-pose-graph)

### Mapless navigation and parameter checks

In the single-robot root namespace, stop online or saved-map navigation and combined SLAM. Leave the independent drivers. Set `nav2.mode: mapless` in `config/robot.yaml` and remove `nav2.map`. Keep any already-running standalone odometry and scan converters or start them in new terminals. For custom topics, use the corresponding robot profile under `nav2.robot_file`. Set RViz2's fixed frame to `odom` for mapless navigation.

```bash
./tk odom
./tk scan
./tk nav
```

Use these commands to inspect launch arguments and composed Nav2 parameters.

```bash
ros2 launch navigation_bringup robot_nav.launch.py --show-args
ros2 launch navigation_bringup navigation.launch.py --show-args
ros2 launch slam_bringup slam.launch.py --show-args
ros2 run navigation_bringup render_config --mode mapless --controller mppi
```

### Local test record

From the `tk27_navigation` root, load the installation and rerun the regression tests. They cover backend input handling, base conversion, timestamped TF, body crop, launch contracts, resume behavior, and Map Studio ROS I/O. Run the HTTP tests after installing the Python web dependencies. [Map Studio acceptance checklist](../src/map_studio/README.md#acceptance-checklist)

```bash
source install/setup.bash
export PYTHONDONTWRITEBYTECODE=1 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 ROS_LOG_DIR="$PWD/log/ros"
python3 -m pytest -q -p no:cacheprovider -c /dev/null \
  src/navigation_bringup/test src/slam_bringup/test src/map_studio/test \
  --ignore=src/map_studio/test/test_server.py --ignore=src/map_studio/test/test_server_edit.py \
  --ignore=src/map_studio/test/test_server_live.py
for package in fast_lio kiss_icp odometry_adapter slam_bringup; do
  ctest --test-dir "build/$package" --output-on-failure
done
```

### Resume mapping from a pose graph

1. Choose a known base pose within the old map for the restart. Save the `.posegraph` and `.data` from the same run and stop that run. Resume with the original scan frames and geometry.
2. Supply MID360 data using the same geometry, either from the robot or a bag with a known start. Copy `config/robot.yaml` to `config/resume.yaml`. Set `slam.pose_graph` (for example, `../data/maps/tinker_loop`) and `slam.start_pose`. Run `ros2 launch navigation_bringup robot_slam.launch.py config_file:=config/resume.yaml` from the root. For playback, set `common.use_sim_time: true` and play `/clock`. Check for `Restored occupancy grid received` in the launch logs and verify the old map in RViz2.
3. After the first matched scan, check `map → base_link` and the robot's pose in the old map. Once aligned, enter a new area, verify that the old area remains and the bounds can expand, and save the grid and pose-graph archive under a new prefix.
4. Try an archive with no `.data` and verify it fails before startup. In an isolated domain, then try an archive that cannot deserialize. Verify the gate does not send scans to SLAM and launch fails by the load timeout.

Tests in an isolated graph verified that unrelated maps, maps after scanning began, and invalid grids do not open the scan gate. Only a valid startup grid from the mapping node allows scans through. With simulation time and no `/clock` or map, the scan gate exits nonzero after a 60-second wall-clock timeout. A Humble development setup with real SLAM Toolbox verified archiving, deserialization, scan forwarding, and saving again with synthetic scans. Repeat alignment and expansion with live MID360 on the target robot and compare its actual pose with its pose after restart.

## Map Studio source validation

### Development environment retest

The locked frontend dependencies ran with local Node 24 for Vitest, the TypeScript check, and the Vite production build. All 66 frontend tests passed. The new `web/dist` included the resume and starting-pose controls. The installed HTML, JS, and CSS matched the build outputs. Use a Node release supported by the project's Vite and Vitest.

At that time, `map_studio` installed into `tk27_slam/install/map_studio`. With the Nav2 messages and SLAM Toolbox installed, ten `test_ros_io.py` tests passed in an isolated domain, covering grids, TF, the velocity watchdog, and map saving services. That host did not yet have FastAPI, Uvicorn, or httpx. [Browser and HTTP acceptance checklist](../src/map_studio/README.md#acceptance-checklist) · [Current integration results](#integration-results)
