# KISS-ICP package migration

On 2026-10-14, 43 files from the legacy ROS 2 wrapper and C++ core were imported. The ROS package is `kiss_icp` and the executable is `kiss_icp_node`. The source directory's latest commit was `f835e956a2ae5821bc18afb7d398bd10cc37ce67`. The legacy project was not modified. The authors and MIT license were retained. The Python API, evaluation tools, and drivers were not imported. [Source files and checksums](kiss_icp_reference_checksums.json)

The unified entry uses `slam_bringup/config/kiss_icp.yaml`. Select `slam.backend: kiss_icp` in `robot.yaml`. The legacy launch and parameters remain as references. Input, deskewing, registration, output, and build changes are documented in the cleanup notes. [Current interface and parameters](cleanup.md#kiss-icp) · [Robot configuration](setup.md#robot-configuration)

## Validation scope

The production cloud parser header passed a GCC C++17 build with strict warnings and 23 offline assertions. These covered absolute and relative time, deskewing to the midpoint, point–time pairing after filtering, unaligned fields, both endiannesses, organized-cloud row padding, and malformed fields, time, or layout. Launch scripts, configuration, dependencies, and source checksums passed static checks.

The package was rebuilt on Ubuntu 22.04 / Humble and all 23 assertions passed again. See [system dependencies](setup.md#ubuntu-2204-system-dependencies) and the [build and validation record](cleanup.md#build-and-validation-record) for package origin checks and CTest commands.

Synthetic cloud input verified base odometry, matching scan and TF timestamps, a SLAM Toolbox grid, saving, and pose-graph resuming. Use live MID360 `/livox/lidar` on the target computer to verify ICP degeneration, velocity estimates, runtime latency, and map quality. For a repeatable comparison, use the same raw bag, geometry, and replay rate for both backends. [Pre-deployment development retest](VALIDATION.md#pre-deployment-development-retest) · [Robot procedure](VALIDATION.md#on-robot-saving-and-navigation)
