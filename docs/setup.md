# Setup and deployment

Prepare an Ubuntu 22.04 / ROS 2 Humble host in this order: system dependencies, Livox, optional web build, workspace build, and robot configuration. Use Bash and run commands from the `tk27_navigation` repository root unless noted otherwise. See the [README](../README.md) for day-to-day startup.

## Ubuntu 22.04 system dependencies

Install the ROS base environment, build tools, and runtime packages on an Ubuntu 22.04 host with the ROS 2 Humble APT repository configured.

```bash
sudo apt update
sudo apt install build-essential cmake git python3-colcon-common-extensions python3-pytest \
  libapr1-dev libeigen3-dev libtbb-dev robin-map-dev \
  ros-humble-ros-base ros-humble-ament-cmake-pytest \
  ros-humble-pcl-ros ros-humble-pcl-conversions ros-humble-sophus \
  ros-humble-slam-toolbox ros-humble-pointcloud-to-laserscan ros-humble-rviz2 \
  ros-humble-navigation2 ros-humble-robot-localization ros-humble-rosbag2
```

## Source checkout

These commands use this repository only. There is no need to clone or source the upstream `tk27_slam`. If you keep an upstream reference checkout in this directory, colcon defaults to discovering packages only under `src/`.

The examples assume a neighboring `livox_ws`, but you can point to an existing driver prefix. Build `build/`, `install/`, and `log/` separately on the robot computer and development machine. When moving from an older project, archive its `build/` and `install/` before rebuilding. Deploy the source, robot-specific configuration, and the maps you need.

## Independent Livox workspace

The Humble version of `livox_ros_driver2` provides the MID360 driver and the message interface used to build FAST-LIO2. If the robot computer already has a working installation, [build this workspace](#build-the-workspace) with `livox_install` set to the actual prefix.

### Prepare the Livox sources

For a first build, use the verified legacy driver revision and the pinned Livox SDK2 revision below. From the `tk27_navigation` root, set `legacy_repo` to a `tk26_navigation` checkout that contains the specified commit. For offline deployment, place the corresponding source trees in `livox_ws/src/livox_ros_driver2` and `livox_ws/vendor/Livox-SDK2` ahead of time, then go straight to the build.

```bash
legacy_repo="$(realpath ../tk26_navigation)"
livox_ws="$(realpath -m ../livox_ws)"
mkdir -p "$livox_ws/vendor"
git -C "$legacy_repo" archive f82e397b0fb7ea2e3b179b95e9488fb0f452d04b src/livox_ros_driver2 \
  | tar -xf - -C "$livox_ws"

sdk_src="$livox_ws/vendor/Livox-SDK2"
git init "$sdk_src"
git -C "$sdk_src" fetch --depth 1 https://github.com/Livox-SDK/Livox-SDK2.git \
  f5d9375f84efe2b15bc0a052d3e18482ed13adf4
git -C "$sdk_src" checkout --detach FETCH_HEAD
```

### Build Livox SDK2 and the driver

Install SDK2 and the driver into the same prefix. The driver environment hook adds that prefix's `lib` directory to the dynamic linker search path.

```bash
(
  cd ../livox_ws || exit
  source /opt/ros/humble/setup.bash

  cmake -S vendor/Livox-SDK2 -B build/livox_sdk2 \
    -DCMAKE_BUILD_TYPE=Release "-DCMAKE_INSTALL_PREFIX=$PWD/install"
  cmake --build build/livox_sdk2 --parallel 2
  cmake --install build/livox_sdk2

  colcon build --base-paths src --merge-install --packages-select livox_ros_driver2 \
    --cmake-args -DROS_EDITION=ROS2 -DHUMBLE_ROS=humble -DBUILD_TESTING=OFF \
    "-DLIVOX_LIDAR_SDK_LIBRARY=$PWD/install/lib/liblivox_lidar_sdk_shared.so" \
    "-DLIVOX_LIDAR_SDK_INCLUDE_DIR=$PWD/install/include"

  source install/local_setup.bash
  ros2 pkg prefix livox_ros_driver2
  ros2 interface show livox_ros_driver2/msg/CustomMsg
  ldd install/lib/liblivox_ros_driver2.so | grep liblivox_lidar_sdk_shared
)
```

Confirm that both the package prefix and SDK2 shared library resolve to the local `livox_ws/install`.

## Build the workspace

If you need Map Studio, [build the frontend](#build-the-frontend) first. In a fresh Bash shell, load Humble and the local Livox installation. If Livox is installed elsewhere, set `livox_install` to its actual prefix.

```bash
source /opt/ros/humble/setup.bash
livox_install="$(realpath ../livox_ws/install)"
source "$livox_install/local_setup.bash"
ros2 pkg prefix livox_ros_driver2
colcon build --base-paths src
```

On hosts with limited memory, use this command instead of a parallel build.

```bash
MAKEFLAGS=-j2 colcon build --base-paths src --executor sequential
```

## Load the runtime environment

From the project root in each new Bash terminal, source the installed workspace before running the native ROS commands in the README. `TK27_SLAM_ROOT` is the retained environment variable that the field commands and Map Studio use to find the `tk27_navigation` root. ROS logs go to `log/ros/` by default.

```bash
source install/setup.bash
printf '%s\n' "$TK27_SLAM_ROOT"
```

Start the chassis with `ros2 launch tracer_base tracer_mini_base.launch.py`. If you sourced the chassis workspace at build time, it is already included in the workspace environment. Otherwise, source the actual chassis driver installation in the terminal that will launch the chassis or run a robot job from Map Studio, for example `source /path/to/tracer_ws/install/setup.bash`.

`./tk` is the field shortcut. After building, it loads the workspace automatically and uses the current ROS domain. You can run it by absolute path from another directory. Its help is available before the build.

```bash
./tk help
```

Use the same `ROS_DOMAIN_ID` in each terminal. If RViz2 runs on another machine, both hosts must use the same domain and have `ROS_LOCALHOST_ONLY` unset or set to `0`.

Follow the [startup order](../README.md#online-mapping-and-navigation) in separate terminals. Each process runs in the foreground and can be stopped with Ctrl+C in its terminal. Start Nav2 after checking that the map, scan, and TF align. After a short discovery window, `./tk status` reports publisher counts for `/livox/lidar`, `/livox/imu`, `/odometry`, `/scan`, and `/map`. It also reports the `/controller_server` lifecycle state if the controller responds.

After the first build, verify package origins. Livox should resolve to the separate driver workspace, the SLAM and navigation bringup packages to the local `tk27_navigation/install`, and Nav2 to the local Humble prefix.

```bash
ros2 pkg prefix livox_ros_driver2
ros2 pkg prefix fast_lio
ros2 pkg prefix kiss_icp
ros2 pkg prefix slam_bringup
ros2 pkg prefix navigation_bringup
ros2 pkg prefix nav2_controller
```

## Robot configuration

### Connect the chassis and MID360

Load the independent chassis driver on the robot. The Tracer Mini uses CAN. Check the interface status first. If `can0` must be enabled manually, use the vehicle's configured bitrate. The command below uses the legacy Tinker setting of `500000` and applies only when that rate is confirmed and the interface is not already up.

```bash
ip -details link show can0
ros2 pkg prefix tracer_base
```

```bash
sudo ip link set can0 up type can bitrate 500000
```

Prepare the MID360 JSON for this robot and verify the IP addresses of the sensor and robot computer. Use a graphical desktop session for RViz2.

### Edit robot.yaml

The project ships `config/robot.yaml` at its root. Run the following at the root, replacing the source path with the robot's actual MID360 JSON. Keep it and the robot-specific calibration files in the Git-ignored `config/local/` directory. Paths inside the robot YAML are relative to that YAML file.

```bash
mkdir -p config/local data/maps data/bags
cp -n /path/to/your/MID360_config.json config/local/MID360_config.json
"${EDITOR:-nano}" config/robot.yaml
```

| Field | Setting |
| --- | --- |
| `common.use_sim_time` | Use `false` on the robot. For bag playback, copy to `config/replay.yaml`, set `true`, and let the player publish `/clock`. |
| `common.namespace` | Use an empty string for the single-robot root namespace. |
| `mid360.config_path` | Defaults to `local/MID360_config.json`. |
| `slam.backend` | Defaults to `fast_lio`. You can set `kiss_icp` and restart SLAM. |
| `slam.mount_file` | Use the bundled `robot_mount.yaml` as a template. Place measured calibration in `config/local/` and refer to it as `local/robot_mount.yaml`. |
| `slam.odometry_params_file`, `slam.scan_params_file`, `slam.slam_params_file` | Optional YAML overrides for the selected odometry backend, LaserScan conversion, or SLAM Toolbox. Omit them to use the bundled defaults. |
| `nav2.mode`, `nav2.map` | Defaults to `slam`. For saved-map localization, set `mapped` and a grid YAML path such as `../data/maps/site.yaml`. Remove `nav2.map` for `slam` or `mapless`. |
| `nav2.robot_file`, `nav2.controller` | Match the robot's topics, frames, and footprint. Use the default `dwb` or select `mppi`. |

On the mapping host, run `./tk save` as the user running SLAM Toolbox. Map Studio and `./tk save` both default to `data/maps/`. Set `MAP_STUDIO_MAPS_DIR` to use another existing directory. Run `./tk record` to capture raw MID360 point clouds and IMU in `data/bags/`. Both commands accept a new name such as `site_1` and default to a timestamp. If the name is taken, choose another.

For playback or resuming, copy the profile to `config/replay.yaml` or `config/resume.yaml` in the same directory. For playback, run `ros2 launch navigation_bringup robot_slam.launch.py config_file:=config/replay.yaml` from the project root. Pass the same `config_file` to RViz and Nav2. Use `config/resume.yaml` when resuming. Keeping the copy in the same directory preserves `local/` and `../data/maps/` references. [Replay](VALIDATION.md#replay-with-both-backends) · [Resume from a pose graph](VALIDATION.md#resume-mapping-from-a-pose-graph)

[Robot configuration](../config/robot.yaml) · [Mounting calibration and frames](../src/slam_bringup/README.md#mounting-configuration-and-tf)

### Optional local-data migration

Only run this on machines that used the old local directories. Run it from the project root to import existing configuration and archives. Use the copied legacy robot YAML for comparison and merge the necessary robot settings into `config/robot.yaml`. Copy maps and bags only into empty directories. Where archives already exist, import each complete archive manually under a distinct name.

```bash
legacy_config="$HOME/.config/tk27_slam"
legacy_data="$HOME/.local/share/tk27_slam"
mkdir -p config/local data/maps data/bags

if [[ -f "$legacy_config/robot.yaml" ]]; then
  cp -n "$legacy_config/robot.yaml" config/local/robot.previous.yaml
fi
if [[ -f "$legacy_config/MID360_config.json" ]]; then
  cp -n "$legacy_config/MID360_config.json" config/local/MID360_config.json
fi
if [[ -d "$legacy_data/maps" ]] && [[ -z "$(find data/maps -mindepth 1 -print -quit)" ]]; then
  cp -a "$legacy_data/maps/." data/maps/
fi
if [[ -d "$legacy_data/bags" ]] && [[ -z "$(find data/bags -mindepth 1 -print -quit)" ]]; then
  cp -a "$legacy_data/bags/." data/bags/
fi
```

If the old configuration refers to other JSON or calibration files, copy those files to `config/local/` and update their relative paths. Preserve the relative paths from grid YAML to the image and from the pose graph to its `.data` companion. If the old YAML uses an absolute `image` path, edit the copied YAML to point to the copied image. Keep each bag's directory, `metadata.yaml`, and data files together. For Map Studio, create the local virtual environment below.

## Map Studio

Map Studio needs a frontend build and Python web dependencies. Robot mapping or localization through Map Studio also needs working `can0`, the installed chassis driver, and MID360 JSON.

### Build the frontend

Use Node 20 or later and npm. Run from the `tk27_navigation` root before building the workspace.

```bash
node --version
npm --version
(
  cd src/map_studio/web || exit
  npm ci
  npm run build
)
```

If you already built the workspace, reinstall the Map Studio package after the web build in a shell that has loaded Humble and Livox.

```bash
colcon build --base-paths src --packages-select map_studio
```

### Install the Python web dependencies

Use the system Python that matches Humble's `rclpy`. Create a virtual environment with access to system packages, then install the pinned requirements.

```bash
sudo apt install python3-venv
python3 -m venv --system-site-packages .venv/map-studio
.venv/map-studio/bin/python -m pip install -r src/map_studio/requirements.txt
```

Start the server with `ros2 run map_studio server`. It uses the project's virtual environment, `config/robot.yaml`, and `data/maps/`. Add `--no-ros` for browsing, editing, and pose marking only. The `./tk studio` and `./tk poses` shortcuts still work.

To override defaults, use `MAP_STUDIO_PYTHON` for the interpreter, `--robot-config` for a different robot profile, or `--mid360-config` for a different lidar JSON. For simulation, point `TINKER_SIM_ROOT` or the `project_root` argument of `sim_base.launch.py` to the tinker-sim checkout.

[Map Studio commands](../src/map_studio/README.md#install-and-run) · [Robot acceptance plan](MIGRATION.md#pre-deployment-and-robot-acceptance)
