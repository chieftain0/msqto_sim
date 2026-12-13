# ROS 2 localization (imu_filter_madgwick + robot_localization), in Docker

This replaces our own odometry, step by step, with standard ROS 2 packages. They're installed from apt and **unchanged**; only their YAML parameters are ours.

| Step | What | Status |
|---|---|---|
| A | raw IMU → `imu_filter_madgwick` (orientation) → `robot_localization` EKF; replaces Gazebo's perfect attitude | done |
| B | x / y: the ORIGINAL sparse-gslam's pose fused in a second (map) EKF with the IMU and the ToF velocity; fly on it (`--position ros2`), plus a heading from straight walls (`--wall-heading`) | done |
| C | the EKF's odometry fed to the original graph SLAM (`sparse_gslam_ros/`) | done, as part of the simplified flow below |
| Simplified | Betaflight's attitude (MSP) → guide 4 → ONE EKF (`odom → base_link`) → sparse-gslam (`map → odom`) → fly.py; no Madgwick, no map EKF, one wall-heading fix (inside guide 4) | built, not flown yet |

## The simplified flow (`run.sh odom`)

```
Betaflight (MSP_ATTITUDE: roll, pitch 0.1 deg, heading 1 deg; every 10 ms)
   -> guide 4 (ToF zones; straight walls fix its yaw with --wall-heading)
   -> robot_localization ekf_odom_node (config/ekf_odom.yaml): guide 4's x, y, yaw + vx, vy
      -> odometry/filtered, tf odom -> base_link
   -> the original sparse-gslam (fed that odometry + the 24 ranges): its correction T = map -> odom
   -> fly.py flies on T o odometry; height z from guide 4
```

- Python side: `msqto_sim/bf_attitude.py` (attitude), `msqto_sim/ros2_odom.py` (to and from the EKF).
- ROS side: `odom.launch.py` starts the EKF and the bridge with `mode:=odom`: guide 4's pose comes in on tcp 5612 as kind 3, `odometry/filtered` goes out on tcp 5611 as `'<7d'` (t, x, y, yaw, vx, vy, yaw rate).
- If the EKF's output is over 0.5 s old, guide 4 is passed through (`ekf_fallback` in the log).
- In SITL Betaflight's attitude is computed from noise-free sensor data, so it is better than a real drone's. Test heading drift with `--gyro-bias-dps`.

```bash
bash ros2_localization/run.sh odom      # instead of run.sh
/usr/bin/python3 fly.py waypoints missions/rooms.json --estimator graphslam-original --attitude betaflight --position odom-ekf --wall-heading
```

How the whole pipeline works, with results: [docs/3_localization_and_slam.md](../docs/3_localization_and_slam.md).

**Frames** (REP-105):
- `base_link` is the drone.
- `odom` is the smooth frame the EKF integrates in. It never jumps, but it drifts.
- `map` is the corrected frame. Graph SLAM publishes `map → odom`.

Two instances of the same `robot_localization` EKF, the package's documented setup for odometry plus a global position source (`config/ekf.yaml`):
- **odom EKF** (`ekf_filter_node`): IMU + ToF velocity → `odometry/filtered`, tf `odom → base_link`. It never jumps; it gives the attitude (step A).
- **map EKF** (`ekf_map_node`): IMU yaw rate + ToF velocity + the original sparse-gslam's corrected pose (x, y, yaw) + the wall heading (yaw) → `odometry/map`, tf `map → odom`. The drone flies on it in step B.

**Why not an ICP package for step B:** MOLA LiDAR odometry (mp2p_icp) was tried offline on recorded ToF frames (now in `archive/mola/`). With ~66 points within 1.5 m, often a single wall, its ICP is ill-conditioned: 405 cm RMSE, jumps of up to 3 m, then a crash (`inverse_LLt`: matrix not positive-definite). Generic ICP odometry assumes dense scans. Sparse-gslam is built for this sensing, so its pose is the x / y measurement.

**The IMU:** a standard Gazebo IMU sensor on the drone (`models/msqto/model.sdf`, topic `/msqto/imu`, 200 Hz) with typical MEMS noise and a random gyro bias of about 0.1°/s per run. Every world loads `gz-sim-imu-system`. On the real drone the raw IMU will have to come from the flight controller instead. Note that Betaflight's `MSP_RAW_IMU` reports gyro rates in whole °/s, too coarse for this, so that needs a different route.

**Gyro calibration:** the bridge averages the first 2 s of gyro samples while the drone sits on the ground and subtracts that bias from then on, as Betaflight does before arming. Here the IMU comes from Gazebo directly, so Betaflight's own calibration never reaches it. Without this, a typical bias of 0.09°/s turned the yaw 14° over one flight and the drone hit the bookshelf (Gazebo `20261204_204252`). Restart `run.sh` before each flight; it prints the bias it found.

There's **no magnetometer**, so yaw comes from integrating the gyro and drifts with its bias. That's expected; correcting it is SLAM's job (`map → odom`).

| File | |
|---|---|
| `Dockerfile` | `ros:jazzy-ros-base` + `ros-jazzy-robot-localization` + `ros-jazzy-imu-filter-madgwick` (apt) |
| `config/madgwick.yaml`, `config/ekf.yaml` | the packages' parameters |
| `localization.launch.py` | starts both, plus the bridge |
| `odom.launch.py`, `config/ekf_odom.yaml` | the simplified flow: one EKF + the bridge in mode odom |
| `msqto_bridge.py` | ours: ZeroMQ ↔ ROS 2 topics. Raw IMU in on tcp 5610 → `imu/data_raw`; ToF velocity + SLAM pose in on tcp 5612 → `odom/twist`, `slam/pose`; `imu/data` + `odometry/filtered` + `odometry/map` out on tcp 5611 |
| `build.sh`, `run.sh` | build the image; start the pipeline (at most 1 core, low priority) |

## Run (Linux)

**Once:** build this image (a few minutes). The Gazebo IMU system is part of gz-sim, so nothing else needs building:

```bash
cd ~/msqto/simulation && bash ros2_localization/build.sh
```

**Each flight** uses four terminals:
1. `bash scripts/start_betaflight.sh`
2. `bash scripts/start_gazebo.sh rooms`
3. Start the ROS 2 pipeline:
   ```bash
   bash ros2_localization/run.sh
   ```
4. Fly:
   ```bash
   /usr/bin/python3 fly.py waypoints missions/rooms.json --estimator tof --attitude ros2
   ```

Then check the attitude error:

```bash
python3 tools/plot_attitude.py logs/flight_waypoints_<time>.csv
```

### Step B: fly on the map EKF

Five terminals: as above, plus the original SLAM (`sparse_gslam_ros/run_live.sh`, see its README). Restart both containers before each flight. Then fly:

```bash
/usr/bin/python3 fly.py waypoints missions/rooms.json --estimator graphslam-original --attitude ros2 --position ros2
```

Then compare the errors of the odometry, the SLAM pose and the EKF against the truth:

```bash
python3 tools/plot_fused.py logs/flight_waypoints_<time>.csv
```

**Heading from straight walls** (`--wall-heading`): each SLAM frame's straight walls give a heading measurement, modulo 90°, assuming walls along x and y (`msqto_sim/wall_heading.py`). It goes to the map EKF as a yaw-only input (`pose1` in `config/ekf.yaml`, 2° standard deviation, readings beyond 3σ rejected). The SLAM pose's own yaw is given a loose 0.2 rad, so the heading comes mainly from the walls. Replayed on the 4 Dec flights it was within 1.1–1.4° RMS of the true heading, against 5.7–18° for the heading flown on. The original sparse-gslam stays unchanged: this is the straight-walls prior our earlier Python port had, as a measurement for the standard EKF rather than inside the SLAM. (SoMaSLAM's Manhattan constraints only relate walls to each other, so they can't stop heading drift: `archive/README.md`.)

```bash
/usr/bin/python3 fly.py waypoints missions/rooms.json --estimator graphslam-original --attitude ros2 --position ros2 --wall-heading --odom-scale 0.05 --gyro-bias-dps 0.1
```

Still ours: the guide-4 ToF odometry fed to the original SLAM and the ToF velocity fed to the EKFs. Step C feeds the original SLAM the odom EKF's odometry instead. If the map EKF's output stops arriving for more than 0.5 s, fly.py falls back to the SLAM pose and counts it (`ekf_fallback`).

With `--attitude ros2` the IMU has a real (calibrated) bias of its own; `--gyro-bias-dps` adds extra yaw drift to the odometry only, as a test.
