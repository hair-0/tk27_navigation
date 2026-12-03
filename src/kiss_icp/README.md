# KISS-ICP ROS 2 Wrapper

In `tk27_navigation`, start odometry with `ros2 launch slam_bringup odometry.launch.py backend:=kiss_icp`. Use `ros2 launch slam_bringup slam.launch.py backend:=kiss_icp` for the combined mapping pipeline. The build uses the bundled C++ core and the system Eigen3, Sophus, TBB, and tsl-robin-map packages.

Build, the cloud-input CTest, synthetic mapping, and pose-graph resuming passed on Ubuntu 22.04 / ROS 2 Humble. Retest on the target computer with live MID360 point clouds. For an offline comparison with FAST-LIO, replay the same bag. [Current build and validation](../../docs/KISS_ICP_MIGRATION.md#validation-scope) · [Robot acceptance](../../docs/VALIDATION.md#on-robot-saving-and-navigation)

## Upstream notes

The original ROS 2 wrapper instructions below are kept for provenance.

### How to build

You should not need any extra dependency, just clone and build:

```sh
git clone https://github.com/PRBonn/kiss-icp
colcon build
source ./install/setup.bash
```

### How to run

The only required argument to provide is the **topic name** so KISS-ICP knows which PointCloud2 to process:

```sh
ros2 launch kiss_icp odometry.launch.py bagfile:=<path_to_rosbag> topic:=<topic_name>
```

You can optionally launch the node with any bagfile, and play the bagfiles on a different shell:

```sh
ros2 launch kiss_icp odometry.launch.py topic:=<topic_name>
```

and then,

```sh
ros2 bag play <path>*.bag
```

## Out of source builds

Good news! If you don't have git or you don't need to change the core KISS-ICP library, you can just
copy paste this folder into your ROS2 workspace and build as usual. The build system will fetch
the latest stable release for you.

## Looking how to run KITTI on ROS along with KISS-ICP?

I believe you could use the python API instead, to avoid converting all the data to a format that is
not the original one. If you still insist in doing it, I've created a separate repository for this,
just clone and build [this package](https://github.com/nachovizzo/kiss_icp_kitti)
