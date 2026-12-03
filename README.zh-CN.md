# tk27_navigation 中文快速开始

[English](README.md) · 简体中文

这是面向 Tinker 机器人的 ROS 2 建图与导航工作区，运行环境为 Ubuntu 22.04 和 ROS 2 Humble。SLAM 使用 Livox MID360 的点云和 IMU 数据，可选 FAST-LIO2 或 KISS-ICP。Nav2 支持在线建图导航、已有地图定位导航和无图导航。

[安装与配置](#安装与配置) · [在线建图](#在线建图) · [切换导航模式](#切换导航模式) · [ROS 2 节点通信图](#ros-2-节点通信图) · [保存与续建](#保存与续建)

## 安装与配置

先安装 ROS 2 Humble，并在独立工作区编译 Livox 驱动。然后在本仓库根目录执行以下命令，将 `/path/to/livox_ws` 换成实际路径。

```bash
source /opt/ros/humble/setup.bash
source /path/to/livox_ws/install/local_setup.bash
colcon build --base-paths src
source install/setup.bash
```

在 `config/robot.yaml` 中设置 SLAM 后端、安装标定和导航模式。默认使用 FAST-LIO2、DWB 和在线建图模式。将实车的 MID360 配置放到 `config/local/MID360_config.json`，并使用实测的安装外参。底盘和雷达驱动需单独启动，Nav2 不会启动它们。 [机器人配置](config/robot.yaml) · [依赖安装与部署（英文）](docs/setup.md)

## 在线建图

确认 `nav2.mode` 为 `slam`。在仓库根目录打开多个终端，每个终端先加载 `install/setup.bash`，再各运行下面的一条命令。已运行的底盘或雷达驱动不必重复启动。底盘驱动来自独立工作区。

```bash
ros2 launch tracer_base tracer_mini_base.launch.py
./tk lidar
./tk slam
./tk rviz
```

在 RViz 确认地图、激光扫描和 TF 对齐后，另开终端运行 `./tk nav`。用 `./tk status` 查看输入话题的发布者数量和控制器状态。 [启动与回放细节（英文）](README.md#online-mapping-and-navigation)

## 切换导航模式

| 模式 | 配置与启动 |
| --- | --- |
| `slam` 在线建图 | 运行 `./tk slam`，由 SLAM Toolbox 发布 `/map` 和 `map → odom`。 |
| `mapped` 已有地图 | 停止在线 SLAM 和原来的 Nav2，保留驱动。设置 `nav2.map` 为地图 YAML 路径，分别运行 `./tk odom`、`./tk scan` 和 `./tk nav`，再在 RViz 设置 AMCL 初始位姿。 |
| `mapless` 无图导航 | 停止在线 SLAM 和原来的 Nav2，保留驱动。不设置 `nav2.map`，分别运行 `./tk odom`、`./tk scan` 和 `./tk nav`。目标位姿使用 `odom` 坐标系，适合局部目标。 |

修改 `config/robot.yaml` 的 `nav2.mode` 来选择模式。 [模式与外部输入（英文）](README.md#saved-maps-mapless-mode-and-external-inputs)

## ROS 2 节点通信图

下图展示单机器人在根命名空间、使用激光里程计时的主要话题、动作、服务、TF 和启动依赖。动作箭头从客户端指向服务端。节点名、话题名和坐标系名称保留原样，方便对照实机输出。

**默认配置中已观察到的话题不匹配。** 扫描节点发布 `/scan`，而两个代价地图分别订阅 `/local_costmap/scan` 和 `/global_costmap/scan`。里程计适配器发布 `/odometry`，而控制器订阅 `/odom`。启动检查通过不代表这三条下游订阅已连通。 [检查实际运行的 ROS 图（英文）](docs/VALIDATION.md#inspect-the-live-ros-graph)

### 在线 SLAM

![在线建图模式的 ROS 2 通信图](docs/diagrams/nav2-slam.zh-CN.svg)

### 已有地图定位

![已有地图定位模式的 ROS 2 通信图](docs/diagrams/nav2-mapped.zh-CN.svg)

### 无图导航

![无图导航模式的 ROS 2 通信图](docs/diagrams/nav2-mapless.zh-CN.svg)

## 保存与续建

建图时运行 `./tk save site`，将栅格地图和位姿图保存到 `data/maps/`。栅格地图用于可视化和 AMCL 定位。续建时，填写 `slam.pose_graph` 和 `slam.start_pose`，然后重启 SLAM。可选的 Map Studio 提供浏览器界面，用于建图、保存地图和标记位姿。 [续建说明（英文）](src/slam_bringup/README.md#resume-mapping-from-a-pose-graph) · [Map Studio 安装（英文）](docs/setup.md#map-studio)

[项目结构](docs/structure.md) · [迁移与来源](docs/MIGRATION.md) · [验证与实车验收](docs/VALIDATION.md)（英文）
