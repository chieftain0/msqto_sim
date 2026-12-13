# MSQTO simulation: Betaflight SITL + Gazebo

The custom MSQTO micro-drone (200 g, 10 cm, six ToF sensors) simulated in Gazebo 10
(Jetty), stabilised by real Betaflight firmware running as a Linux program (SITL), and
flown by a Python "offboard computer" that does position control, waypoints and path
planning.

```
fly.py (Python, 50 Hz) --RC sticks UDP 9004--> Betaflight SITL --motors UDP 9002--> bridge --> Gazebo physics
       ^                                                                     |
       +------------- ground truth UDP 9005 / ToF topics <-------------------+
```

**Start here:**
1. [docs/1_how_it_works.md](docs/1_how_it_works.md): drones, control loops, Gazebo,
   Betaflight and how they connect, from zero.
2. [docs/2_running_and_testing.md](docs/2_running_and_testing.md): setup, every
   command, troubleshooting, exercises.
3. [docs/3_localization_and_slam.md](docs/3_localization_and_slam.md): **how the drone
   finds its position without GPS**. ToF odometry, the original sparse-gslam (wall lines,
   landmark graph, submaps, loop closure), robot_localization's EKFs and the heading from
   straight walls, end to end: which package does what, what is our code, and the results.
4. [docs/4_tof_position_estimation.md](docs/4_tof_position_estimation.md): the ToF
   odometry (guide 4) step by step with worked numbers.
5. [docs/5_tof_localization_literature.md](docs/5_tof_localization_literature.md):
   the published ToF localization methods for micro-drones (MCL, NanoSLAM, plane-based
   graph SLAM, tinySLAM), compared.

Component READMEs: [ros2_localization/](ros2_localization/README.md) (IMU filter + EKFs),
[sparse_gslam_ros/](sparse_gslam_ros/README.md) (the original graph SLAM in Docker),
[archive/](archive/README.md) (earlier stages and experiments not adopted).

## Quick start (Ubuntu machine, after the one-time setup in guide 2)

```bash
cd ~/msqto/simulation
bash scripts/start_betaflight.sh                 # terminal 1
bash scripts/start_gazebo.sh                     # terminal 2 (or: ... obstacle_course)
/usr/bin/python3 fly.py check                    # terminal 3, then: hover | rise |
                                                 #   waypoints missions/square.json | navigate
python3 tools/plot_flight.py logs/flight_check_<time>.csv
```

## Layout

| Path | Contents |
|---|---|
| `fly.py` | mission runner (entry point) |
| `msqto_sim/` | `bf_link` (UDP/MSP links), `control` (position/velocity/attitude cascade), `guidance` (smooth waypoint following), `flight` (missions, safety, logs), `planner` (A*), `tof`, `tof_model` (ToF sensors, ray geometry), `estimate` (noisy truth, for controller tests); localization: `tof_estimate` (guide 4 odometry), `scan_odometry` (its optional ICP), `frames`, `se2`, `slam_original` (feeds the original sparse-gslam), `ros2_attitude`, `ros2_fused`, `wall_heading` |
| `ros2_localization/` | ROS 2 Jazzy container: imu_filter_madgwick, two robot_localization EKFs, `msqto_bridge.py` |
| `sparse_gslam_ros/` | ROS 1 Noetic container: the original sparse-gslam, unchanged, + `msqto_live` adapter |
| `models/` | `params.json` + `build_model.py` → generated `msqto/model.sdf` (drone, ToF sensors, IMU) |
| `worlds/` | `lab.sdf` (empty floor), `obstacle_course.sdf`, `corridor.sdf`, `loop.sdf`, `rooms.sdf` (the localization test world), `curved.sdf` |
| `missions/` | waypoint files (`square.json`, `rooms.json`, `loop.json`, `corridor.json`, planned `obstacle_course.json`, `helix.csv`, ...) |
| `bridge/` | `MsqtoBetaflightBridge` Gazebo plugin (C++) |
| `betaflight/` | reference `eeprom.bin` config, required `scheduler_fix.patch` |
| `scripts/` | `start_betaflight.sh`, `start_gazebo.sh` |
| `tools/` | flying: `bf_cli.py`, `ground_test.py`, `plan_path.py`, `dry_run.py`; plots: `plot_flight.py`, `plot_mission.py`, `waypoint_error.py`, `animate_flight.py`, `tof_compare.py`; localization: `plot_fused.py`, `plot_attitude.py`, `plot_estimate.py`, `tof_replay.py`, `gslam_original.py`, `gslam_sweep.py` |
| `tests/` | offline checks: `python3 -m unittest discover -s tests` |
| `archive/` | earlier stages and experiments not adopted (our SLAM ports, MOLA, SoMaSLAM, X3 baseline, ...) |

## Status

* **Validated in Gazebo (1 Nov 2026, reorganised code):** `fly.py check`, `hover`,
  `rise`, `waypoints missions/square.json`, the six ToF sensors, the obstacle-course
  world, the planned course mission and `navigate` (A* + ToF stop), all with Betaflight
  in the loop.
* **ToF odometry (11 Nov 2026):** position from the ToF sensors + IMU only, no ground
  truth: `fly.py ... --estimator tof` in `worlds/corridor.sdf` flew the corridor mission
  with 0.6 / 0.1 / 0.4 cm RMS error (x / y / height). See guide 4.
* **Full localization pipeline (5 Dec 2026):** ToF odometry + the original sparse-gslam +
  robot_localization + wall heading, flown on the real (simulated, noisy) IMU through
  ROS 2, completes the 3-minute rooms mission. With realistic odometry drift injected
  (5 % scale, 0.1°/s yaw) the error flown on is 22–25 cm RMS against 41 cm for the
  odometry alone, with 8 loop closures and the heading within 1–3°. See guide 3.
* Simulated sensors are cleaner than real ones (ideal walls, Gaussian ToF noise),
  and mass/inertia/thrust are provisional. It validates software, not the aircraft.
