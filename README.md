# tk27_navigation

面向 Ubuntu 22.04 和 ROS 2 Humble 的 Tinker 建图与导航工作区。SLAM 使用 MID360 的原始点云和 IMU，可选 FAST-LIO2 或 KISS-ICP。Nav2 保留有图、无图和在线建图三种模式，以及 DWB、MPPI 和原有行为树。SLAM 迁移来源和验收记录见 [迁移记录](docs/MIGRATION.md) 和 [验证](docs/VALIDATION.md)。

## 构建与配置

先准备系统 Humble 和独立的 Livox 驱动工作区。从当前仓库根目录构建。如果保留了 `tk27_slam/` 参考副本，它不参与包发现，也不需要加载它的安装环境。

```bash
source /opt/ros/humble/setup.bash
source /path/to/livox_ws/install/local_setup.bash
colcon build --base-paths src
source install/setup.bash
```

在 [整车配置](config/robot.yaml) 中选择 SLAM 后端、安装外参、时钟和 Nav2 模式。默认使用 FAST-LIO2、DWB、实时时钟和单车根命名空间。实车 MID360 JSON 放在 `config/local/MID360_config.json`，实际外参应以该车测量值为准。底盘、雷达和相机驱动不由 Nav2 启动。 [依赖与部署步骤](docs/setup.md)

## 在线建图与导航

在各终端加载本工作区的 `install/setup.bash`，再分别运行下面的命令。底盘驱动从它自己的工作区启动。已有 MID360 或底盘驱动在运行时，不要再启动一份。

```bash
ros2 launch tracer_base tracer_mini_base.launch.py
ros2 launch navigation_bringup robot_lidar.launch.py
ros2 launch navigation_bringup robot_slam.launch.py
ros2 launch navigation_bringup robot_rviz.launch.py
```

设置 `nav2.mode: slam`。RViz 中地图、激光和 TF 对齐后，在另一个终端启动 Nav2。

```bash
ros2 launch navigation_bringup robot_nav.launch.py
./tk status
```

`./tk lidar`、`./tk slam`、`./tk rviz` 和 `./tk nav` 是对应的快捷命令。所有整车入口共用一份 YAML，默认读项目内的 `config/robot.yaml`，也可以在手动启动时指定 `config_file:=config/replay.yaml`。录包回放时让 SLAM、RViz 和 Nav2 使用同一份开启 `common.use_sim_time` 的配置，由播放器发布 `/clock`，不启动实时 MID360。

| 在线接口 | 发布方与用途 |
| --- | --- |
| `/odometry` 和 `odom → base_link` | 基座适配器发布，Nav2 使用同一份里程计。此入口不启动底盘 EKF。 |
| `/scan` | 由当前后端的去畸变点云转换，供 SLAM Toolbox 和 Nav2 代价地图使用。 |
| `/map` 和 `map → odom` | SLAM Toolbox 发布。地图使用可靠、transient-local QoS，Nav2 晚启动也能收到。此模式不启动 AMCL 或 Map Server。 |

Nav2 等待新鲜的 scan、里程计、有效地图以及连通的 TF，输入齐全后才启动生命周期节点。默认整车配置使用全局 `/tf` 与 `/tf_static`，每段 TF 只应有一个来源。自定义整车配置时，对齐 `slam.mount_file`、`slam.slam_params_file` 和 `nav2.robot_file` 中的 frame ID，并保留 `scan` 和 `map` 作为相对话题。 [接口与独立入口](docs/structure.md)

## 有图、无图与外部输入

- **有图定位。** 停止在线 SLAM 和之前的 Nav2，保留驱动。在 `nav2.mode: mapped` 下设置 `nav2.map`，依次启动 `./tk odom`、`./tk scan` 和 `./tk nav`。由 AMCL 提供 `map → odom`，在 RViz 设置初始位姿。保存图的 YAML 和图片需保留其相对路径关系。
- **无图导航。** 设置 `nav2.mode: mapless` 并移除 `nav2.map`，使用同样的独立里程计、扫描和 Nav2 入口。目标在 `odom` frame 内，默认滚动全局窗口为 12 × 12 m，只适合局部目标。
- **保留独立启动。** `navigation.launch.py` 仍可使用旧底盘 EKF 或指定 `odometry:=external`、`robot_file` 接入其他来源，控制器、STVL 选项和行为树接口保持不变。直接启动 `navigation_bringup/slam.launch.py` 时，默认只消费外部 SLAM，也可传入 `slam_launch`。接本工作区建图链时，优先使用 `robot_nav.launch.py`，它会选用匹配 `/odometry` 的配置。

需要纯二维建图而不启用 MID360 里程计链时，可运行 `ros2 launch slam_bringup mapping.launch.py`，由外部提供 LaserScan 和基座 TF。低层入口的 `namespace` 仍可用于独立部署。本仓库整车联调只覆盖单车根命名空间。

## 保存、续建与 Map Studio

`./tk save site` 保存栅格 `.yaml`、`.pgm` 和位姿图 `.posegraph`、`.data` 到 `data/maps/`。栅格用于查看及 AMCL 定位，位姿图用于续建。切到续建配置时填写 `slam.pose_graph` 前缀以及旧地图中的 `slam.start_pose: [x, y, yaw]`，再重新启动 SLAM。用 `./tk record site` 将 MID360 原始点云和 IMU 录到 `data/bags/`。 [保存与续建指南](src/slam_bringup/README.md#从位姿图继续建图)

Map Studio 是可选的本地浏览器工具。打包网页并准备 Python 依赖后，使用 `./tk studio` 进入建图、存图、续建和定位工作流，或用 `./tk poses` 离线编辑地图与标记位姿。由 Map Studio 管理实车进程前，先停止对应的手动实例。 [环境准备](docs/setup.md#map-studio) · [使用说明](src/map_studio/README.md)

[结构](docs/structure.md) · [迁移](docs/MIGRATION.md) · [测试与实车验收](docs/VALIDATION.md)
