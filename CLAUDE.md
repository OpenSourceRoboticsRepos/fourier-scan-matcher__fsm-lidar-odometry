# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Overview

`fsm_lidar_odometry` is a ROS 2 (Lyrical, C++23) package giving lidar odometry from a single **panoramic** (360 deg) 2D lidar using FSM, the Fourier Scan Matcher (IROS 2022, "FSM: Correspondenceless scan-matching of panoramic 2D range scans"). Consecutive scans are matched without correspondences: rotation is estimated from the DFT of the periodic range signal, translation by iterative minimisation against the polygon formed by the reference scan (CGAL), with random-restart "recoveries" when a match goes badly. The README states the package is superseded by `fsm_localisation` (odometry mode); the ROS 1 version lives on the `kinetic-devel` branch.

## Architecture

```
fsm_lidar_odometry/
├── include/fsm_lidar_odometry/fsm_core.hpp            matcher core (header-heavy: DFT, rotation/translation stages, ray search)
├── include/fsm_lidar_odometry/fsm_lidar_odometry.hpp  ROS-free API: Parameters, Matcher::process(ranges) -> std::expected<MatchResult, MatchError>
├── src/fsm_lidar_odometry/fsm_lidar_odometry.cpp      -> lib fsm_lidar_odometry_core (Eigen, CGAL, FFTW3; no ROS)
├── src/.../fsm_lidar_odometry_interface.cpp            -> lib fsm_lidar_odometry_interface (rclcpp node class)
├── src/.../fsm_lidar_odometry_interface_node.cpp       -> exe fsm_lidar_odometry_interface_node (multi-threaded executor)
├── config/params.yaml, launch/fsm_lidar_odometry.launch.xml
└── test/  gtests (golden comparison vs. fixtures/*_core.csv at 1e-9, DFT, geometry, params, ...) and launch tests (node startup/behaviour/initial pose)
```

- Node: subscribes `/base_scan` (LaserScan) and `/amcl_pose` (initial pose); publishes `fsm_lidar_odometry/pose_estimate`, `path_estimate`, `lo` and TF `lo <- base_laser_link`. It is idle until `/fsm_lidar_odometry/start` (std_srvs/Trigger) is called. The first scan is only stored as reference (no pose).
- Compile flags: default `-Ofast -fno-finite-math-only`; `-DFSM_LIDAR_ODOMETRY_EXACT_FP=ON` and `-DFSM_LIDAR_ODOMETRY_DETERMINISTIC_FFT=ON` give reproducible arithmetic. Tests link an "exact" object library regardless.
- `FOLLOWUP.md` lists known gaps (unused core functions, intersection accuracy, etc.).

## Commands

```bash
# in a ROS 2 Lyrical workspace with this repo under src/
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-select fsm_lidar_odometry
colcon test --packages-select fsm_lidar_odometry && colcon test-result --verbose
ros2 launch fsm_lidar_odometry fsm_lidar_odometry.launch.xml
ros2 service call /fsm_lidar_odometry/start std_srvs/srv/Trigger
```

## Docker

- Upstream: `docker/Dockerfile` (`FROM ros:lyrical-ros-base`, builds the workspace as user `fsm_lidar_odometry`, entrypoint drops to that user via gosu). Works unchanged.
- Replication (untracked): `docker/Dockerfile.demo` layers `docker/demo/` on the upstream image. `docker/demo/run_demo.bash` runs `colcon test` (upstream unit, golden and launch tests) and then `docker/demo/odometry_demo.py`, which publishes simulated 360-ray scans of an 8x5 m room along a known curved trajectory (noise-free and 1 cm noise), starts the node and compares pose estimates with ground truth. Ends with `[demo] RESULT: PASS|FAIL`.

```bash
docker build --progress=plain -f docker/Dockerfile -t osrr/fourier-scan-matcher__fsm-lidar-odometry:upstream .
docker build --progress=plain -f docker/Dockerfile.demo -t osrr/fourier-scan-matcher__fsm-lidar-odometry:demo .
docker run --rm --name osrr_fsm --network none -e ROS_DOMAIN_ID=51 osrr/fourier-scan-matcher__fsm-lidar-odometry:demo
```

CPU only; no GPU needed.

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/fourier-scan-matcher__fsm-lidar-odometry:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/fourier-scan-matcher__fsm-lidar-odometry:demo osrr/fourier-scan-matcher__fsm-lidar-odometry:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
