# 3. Localization, SLAM and loop closure

This guide explains how the drone works out where it is, from its six ToF sensors and
its IMU, to the position the controller flies on. It covers every stage of the pipeline
we use now: what each stage does, how it does it, which ready-made package runs it and
which parts are our own code, and how well it works. Guide 4 goes deeper into the ToF
odometry; guide 5 surveys the published methods.

The full pipeline is one command (after starting its three helper processes, 3.15):

```bash
/usr/bin/python3 fly.py waypoints missions/rooms.json --estimator graphslam-original \
    --attitude ros2 --position ros2 --wall-heading
```

Contents:
3.1 the problem · 3.2 the pipeline in one picture · 3.3 who does what ·
3.4 frames and clocks · 3.5 attitude · 3.6 odometry (guide 4) · 3.7 into SLAM ·
3.8 SLAM frontend: wall lines and the landmark graph · 3.9 SLAM backend: submaps and
loop closure · 3.10 fusion: the map EKF · 3.11 the heading from straight walls ·
3.12 back to the controller · 3.13 one second of flight · 3.14 results ·
3.15 running it · 3.16 logs and tools · 3.17 what was tried and dropped ·
3.18 limits and open questions · 3.19 settings · 3.20 code map

---

## 3.1 The problem

The controller needs the drone's position, velocity and heading 50 times a second. The
drone flies indoors with no GPS, no camera and no optical flow sensor. It has:

| Sensor | Gives | Rate |
|---|---|---|
| IMU (gyro + accelerometer) | rotation rates, specific force | 200 Hz |
| 6 × VL53L5CX ToF (front, back, left, right, up, down) | 16 distances each (4 × 4 zones, 45° field of view, 4 cm – 4 m) | 30 Hz |

Three things make this hard:
- **Integrating the IMU drifts.** Roll and pitch can be held by gravity, but heading
  (yaw) has nothing to correct it: no magnetometer. A gyro bias of 0.1°/s is 18° after 3
  minutes. Position from the accelerometer drifts metres within seconds.
- **The ToF data is sparse.** Each horizontal sensor gives 4 usable directions per frame
  (its zone columns), so a frame is at most 16 points around the drone. Generic lidar
  methods expect hundreds or thousands.
- **Small heading errors grow into big position errors.** 1° of heading error turns
  every metre flown into 1.7 cm sideways, and it keeps adding up.

So the pipeline has layers. A fast, smooth **odometry** (ToF + attitude) gives position
and velocity every frame, but it drifts slowly. **Graph SLAM** builds a map of the walls
over longer stretches, recognises places it has seen before (**loop closure**), and
corrects the drift. An **EKF** fuses all of it into one estimate in the standard ROS
frames, and a **heading from straight walls** stops the yaw from drifting.

---

## 3.2 The pipeline in one picture

```
 Gazebo IMU (200 Hz)                         6 × ToF, 4×4 zones (30 Hz)
   │                                                   │
   │ ZeroMQ 5610                                       │ gz-transport
   ▼                                                   ▼
 ┌─ ROS 2 container (ros2_localization/) ─┐   ┌─ fly.py process (msqto_sim/) ───────────────────┐
 │ msqto_bridge  gyro bias calibration     │   │                                                  │
 │   │ imu/data_raw                        │   │ [A] guide-4 ToF odometry (tof_estimate.py)       │
 │   ▼                                     │   │     walls + Kalman filter per axis               │
 │ imu_filter_madgwick → imu/data          │◄──┼── roll, pitch, yaw (5611) ───┐                    │
 │   ▼                                     │   │     → x, y, z, vx, vy        │                    │
 │ odom EKF (robot_localization)           │───┼──────────────────────────────┘                    │
 │   IMU + ToF velocity                    │   │          │ odometry pose, 7.5 Hz                 │
 │   → odom → base_link                    │   │          ▼                                       │
 │                                         │   │ [B] slam_original.py: 16 points → 24-beam ring ──┼──► ZeroMQ 5600
 │ map EKF (robot_localization)            │   │                                                  │      │
 │   IMU yaw rate + ToF velocity           │◄──┼── velocity, SLAM pose, wall heading (5612) ──┐   │      ▼
 │   + SLAM pose + wall heading            │   │                                              │   │ ┌─ SLAM container (sparse_gslam_ros/) ─┐
 │   → map → odom                          │   │ [C] ros2_fused.py ◄── corrected pose (5601) ─┼───┼─│ original sparse-gslam, unchanged     │
 │   │                                     │   │     wall_heading.py ─────────────────────────┘   │ │   frontend: lines + landmark graph   │
 └───┼─────────────────────────────────────┘   │                                                  │ │   backend: submaps + loop closure    │
     │ map EKF x, y, yaw, vx, vy (5611)        │                                                  │ │ msqto_live adapter (ours)            │
     └─────────────────────────────────────────┼─► [D] position controller, 50 Hz (flight.py)     │ └──────────────────────────────────────┘
                                               └──────────────────────────────────────────────────┘
```

**In one sentence:** guide 4 turns ToF distances and the IMU's attitude into a smooth but
slowly drifting position; the original sparse-gslam turns the same distances into a map
of wall lines and loop closures that removes the drift; robot_localization's map EKF
blends the two with the IMU and a heading from the walls; the drone flies on the map EKF.

The four processes, and how they talk:

| Process | Runs | Talks over |
|---|---|---|
| Gazebo + Betaflight SITL | physics, sensors, attitude control | UDP, gz-transport (guide 1) |
| `fly.py` (host Python) | guide-4 odometry, SLAM feed, fusion glue, controller | everything below |
| ROS 2 Jazzy container (`ros2_localization/run.sh`) | imu_filter_madgwick, two robot_localization EKFs, `msqto_bridge.py` | ZeroMQ 5610 (IMU in), 5612 (velocity / SLAM pose / wall heading in), 5611 (attitude, odom EKF, map EKF out) |
| ROS 1 Noetic container (`sparse_gslam_ros/run_live.sh`) | the original sparse-gslam + our `msqto_live` adapter | ZeroMQ 5600 (frames in), 5601 (corrected poses out) |

ZeroMQ is used instead of a ROS bridge because the SLAM package is ROS 1 and the
localization packages are ROS 2, and `fly.py` uses neither: a few fixed-size binary
messages over localhost connect all three without a ROS install on the host.

---

## 3.3 Who does what

**Ready-made packages, unchanged** (installed from apt or built from a pinned commit;
only their parameter files are ours):

| Package | Version | What it does here |
|---|---|---|
| [imu_filter_madgwick](https://github.com/CCNYRoboticsLab/imu_tools) | ROS 2 Jazzy, apt | raw gyro + accelerometer → orientation (3.5) |
| [robot_localization](https://github.com/cra-ros-pkg/robot_localization) | ROS 2 Jazzy, apt | two EKFs: `odom` (3.5) and `map` (3.10) |
| [sparse-gslam](https://github.com/shiftlab-nanodrone/sparse-gslam) (Zhou, Hu, Liu, Khan, IROS 2022, MIT) | commit `c772618`, built in Docker with its pinned Cartographer, g2o and Ceres | graph SLAM: wall lines, landmark graph, submaps, loop closure (3.8, 3.9) |

**Our code, and why it exists:**

| File | What it does | Why it's ours |
|---|---|---|
| `msqto_sim/tof_estimate.py` | guide-4 odometry: position and velocity from the ToF sensors + attitude (3.6) | No package computes velocity from 4×4-zone ToF sensors: every published nano-drone uses an optical flow sensor for this (guide 5, 3.17) |
| `msqto_sim/frames.py` | ToF zones → horizontal points (NanoSLAM's rule, extended for tilt) | a small format conversion |
| `msqto_sim/slam_original.py` | feeds the original SLAM, applies its correction to the odometry, test drift injection | glue |
| `sparse_gslam_ros/msqto_live/src/live_runner.cpp` | live adapter: makes the original's own `log_runner` calls, on frames from ZeroMQ | the original only ships an offline log runner |
| `ros2_localization/msqto_bridge.py` | ZeroMQ ↔ ROS 2 topics, gyro calibration on the ground | glue; Gazebo's IMU bypasses Betaflight's own calibration |
| `msqto_sim/wall_heading.py` | heading measurement from straight walls (3.11) | the straight-walls prior, as a measurement for the standard EKF |
| `msqto_sim/ros2_fused.py`, `msqto_sim/ros2_attitude.py` | send measurements to the EKFs, read their outputs | glue |
| `msqto_sim/flight.py`, `control.py`, `guidance.py` | the position controller | not part of localization |

The rule we followed: **the algorithms that estimate pose are packages wherever a
package can do the job, run unchanged; our code converts formats, moves data, and
covers the one gap no package fills (velocity from the ToF).**

---

## 3.4 Frames and clocks

**Frames** (ROS REP-105), all planar here (`two_d_mode`):

| Frame | Meaning | Who publishes it |
|---|---|---|
| `base_link` | the drone: x forward, y left, z up | – |
| `odom` | smooth, continuous; never jumps, but drifts | odom EKF: tf `odom → base_link` |
| `map` | corrected by SLAM; may jump when SLAM corrects | map EKF: tf `map → odom` |

The map frame starts where the drone starts (the bridge resets the map EKF to the first
SLAM pose), with x along the direction it faces at take-off. In our worlds the drone
takes off facing +x at the origin, so `map` and Gazebo's world frame coincide and the
log's estimate and truth compare directly.

**Clocks.** `fly.py` and the SLAM messages use simulation time (`t`, from Gazebo). The
ROS 2 nodes use their own wall clock. The bridge stamps each IMU sample with its arrival
time (latency over localhost ≪ 1 ms), and stamps a SLAM pose, which describes an older
frame, that much in the past: by the simulation-time difference between the frame and
the latest IMU sample. The map EKF keeps 2 s of history (`smooth_lagged_data`) and
re-runs itself from that time when a late pose arrives.

---

## 3.5 Attitude: imu_filter_madgwick + the odom EKF

```
Gazebo IMU (200 Hz) → bridge: subtract gyro bias → imu/data_raw → imu_filter_madgwick → imu/data
                                                                       → odom EKF (+ ToF velocity) → odometry/filtered
```

**Gyro calibration on the ground (ours, `msqto_bridge.py`).** Betaflight averages the
gyro before arming and subtracts that bias. Gazebo's IMU reaches us directly, so that
calibration never applies. The bridge does the same thing: it averages 2 s of samples
while every axis turns slower than 0.02 rad/s, then subtracts the average from every
later sample, and publishes nothing until it's done. Before this, a typical bias of
0.09°/s turned the heading 14° over one flight and the drone hit a bookshelf (flight
`20261204_204252`); after it, the drift was 0.010°/s (`20261204_205535`). Restart the
container before each flight so it recalibrates.

**Madgwick filter (package).** Integrates the gyro into an orientation and uses the
accelerometer to stop roll and pitch drifting. No magnetometer (`use_mag: false`), so yaw
is the gyro's integral. One parameter matters: `gain`, the accelerometer's weight. On a
multicopter the accelerometer measures mostly thrust along the body's own z axis, so it
"sees" level flight whatever the tilt. With the package default of 0.1 the estimate was
pulled to level within about a second and read 0° while the drone pitched 11.5°
(`20261204_164659`: the position estimate fell behind and the drone hit a wall). With
0.005 the tilt comes from the gyro and the accelerometer only removes slow drift.

**Odom EKF (package).** Fuses the IMU's yaw and yaw rate with the ToF body velocity
(3.6) into `odometry/filtered` and tf `odom → base_link`. Its roll, pitch and yaw are
what guide 4 uses, so guide 4 never sees a SLAM jump.

---

## 3.6 Odometry: the guide-4 ToF estimator (ours)

Full derivation with worked numbers: [guide 4](4_tof_position_estimation.md). In short:

1. **Zones → 3-D points.** Every zone is a ray with a known direction (sensor mounting +
   zone angle, rotated by the attitude). Range × direction + sensor position = the point
   it hit, relative to the drone.
2. **Points → walls.** Indoors, most surfaces are flat walls along x or y, plus the floor.
   A point on a known wall says where the drone is along that wall's axis: drone_x =
   wall_x − (hit_x relative to the drone). Side walls fix y, end walls fix x, the floor
   fixes height.
3. **Learning walls.** A flat patch (several zones agreeing, wide enough, 3 of 4 columns)
   that belongs to no known wall becomes a new wall, placed using the current estimate.
   At take-off this finds the walls around the drone, and the frame is defined by them.
4. **A Kalman filter per axis**, state [position, velocity, unmodelled acceleration]:
   *predict* with the acceleration the tilt implies (a = g·tan(tilt): in angle mode the
   drone tilts to accelerate), *correct* with every wall's position. Velocity is never
   measured directly; the filter infers it from how the wall distances change.
5. **Robustness rules.** A gate rejects measurements more than 4σ from the prediction (a
   person walking past); pillars and curved surfaces are kept out by flatness checks; if
   every measurement on an axis is rejected for 2 s, the axis re-synchronises.
   **Lost axis (added Dec 2026):** if an axis's walls match *no* hit for 2 s while its
   sensors see something, the estimate has drifted further than the 0.15 m matching
   tolerance from every wall: nothing is matched, so nothing is rejected, and the old
   re-sync never fired (flight `20261205_100017` drifted 1 m in x this way and crashed).
   The axis is now declared lost and matches walls within 1 m until one is accepted.

**Output:** x, y, z, vx, vy at every control step, plus the heading from the attitude.
In Gazebo's ideal rooms it's very accurate (2.9 cm RMS over a 3-minute flight,
`20261205_104157`), because Gazebo's walls are perfectly flat and at right angles and its
sensor noise is clean. Its weak points are open space (no walls in range on an axis:
that axis runs on the motion model and drifts), non-flat surfaces, and anything that
breaks wall matching.

Every flight writes `<log>_tof.csv` (every zone, the attitude and the truth, per step), and
`tools/tof_replay.py` re-runs guide 4 on it offline, so odometry problems can be debugged
and settings tried without flying.

---

## 3.7 Into SLAM: frames, the ring, ZeroMQ (ours)

`msqto_sim/slam_original.py`, 7.5 times a second:

1. **Points** (`frames.py`, NanoSLAM's rule): of each horizontal sensor, the two middle
   zone rows (the top and bottom rows see ceiling and floor). Each zone becomes a point
   through the drone's roll and pitch; per column the median horizontal point is kept;
   points beyond 1.5 m are dropped; a sensor with fewer than 3 columns left is dropped.
   At most 4 sensors × 4 columns = **16 points**.
2. **A 24-beam ring.** The original reads a planar laser scan: a ring of ranges at fixed
   angles. Our 16 zone columns sit at −172.5° + 15°·k (front −22.5° … +22.5°, left
   67.5° … 112.5°, and so on), so a 24-beam ring at 15° spacing holds all 16; the 8 beams
   between sensors are "no return" (99 m, beyond `range_max`).
3. **Odometry pose.** Guide 4's (x, y, yaw), accumulated step by step. For tests it can
   be made worse on purpose (`--odom-scale 0.05`: every step 5 % long; `--gyro-bias-dps
   0.1`: 0.1°/s of yaw drift), to stand in for a real drone's odometry; the velocity sent
   to the EKFs gets the same scale error, so drift tests stay fair.
4. **Send** `t, x, y, yaw, 24 ranges` to ZeroMQ 5600. If the container isn't running, the
   flight carries on with odometry alone and warns after 10 s.

The original answers each frame with its corrected pose for that frame (5601). From each
answer we keep the correction

```
T = (SLAM's pose at t) ∘ (odometry pose at t)⁻¹
```

and apply it to every later odometry pose: corrected pose = T ∘ odometry. So the
controller always has a correction for *now*, even though SLAM answers a few frames
late. Before the first answer (the first multiscan takes 2 s), T is the identity.

---

## 3.8 SLAM frontend: wall lines and the landmark graph (the original)

The original sparse-gslam runs in its container exactly as published; our adapter
(`msqto_live/live_runner.cpp`) makes the same calls, in the same order, as the
original's own `log_runner` in real-time mode. Everything in 3.8 and 3.9 is the
original's code (`drone.cpp`, `multicloud2.cpp`, `submap_loop_closer.cpp`,
`ls_extractor/`); only the parameters (`config/slam.yaml`) are ours.

**Multiscan** (`MulticloudConverter`). One frame is far too sparse to find walls in. The
original keeps a rolling window of the last `multicloud_size` = 360 points (15 frames ×
24 beams: 2 s) and moves them all into the current body frame using the odometry
between frames. Over 2 s odometry is good to millimetres, so this is a dense, sharp
picture of the walls around the drone. Each point also carries a covariance: the range
noise (`std_r` 5 cm) plus the odometry uncertainty propagated from the frame it came from.

**Wall lines** (`ls_extractor`, split-and-merge). The multiscan is clustered, split
recursively where points stray from the line through a segment's ends, and neighbouring
segments are merged. A line is kept if it has ≥ 10 points, is ≥ 0.5 m long and has gaps
< 0.25 m. Each line is stored in polar form (ρ, θ) with a covariance from its points.

**Corrected pose for every frame.** The pose of the last keyframe (optimised) composed
with the odometry since then. This is what the original publishes as `/corrected_pose`.

**Keyframes.** When the drone has moved more than 0.5 m or turned 30° since the last
keyframe, a new keyframe pose is added to the **landmark graph** (g2o), with:
- an **odometry edge** from the previous keyframe. Its information is the inverse of
  the odometry covariance, propagated step by step through the motion with
  `std_x` 0.2, `std_y` 1.0, `std_w` 1.0 (each scaled by how far the step went), so
  long or turning steps are trusted less;
- a **landmark edge** to every wall line seen in the current multiscan, with the line's
  covariance.

**Data association** (`mergeLine`). Each line, moved into the world with the current
pose, is matched to the known landmark whose line is closest (`ll_distance` <
`landmark_assoc_thresh` 0.5) and that overlaps it along its length (gap < 0.5 m).
Landmarks not seen for `landmark_max_dist` (10 m of travel) are not matched any more:
coming back to them is the backend's job. No match → a new landmark.

**Optimise and check.** g2o runs 15 Levenberg-Marquardt iterations on the landmark graph.
Then a χ² consistency test: if the total error exceeds the 99 % quantile of a χ²
distribution with as many degrees of freedom as the active edges have dimensions, an
association must have been wrong. This keyframe's landmark edges are removed and the
previous estimate restored. One wrong wall match therefore can't bend the map.

What the frontend achieves: as long as the drone keeps seeing walls it has seen before,
its pose is tied to them, not to the drifting odometry. What it can't do: once it has
moved on past the 10 m window, coming back to an old place is invisible to it. That's
the backend.

---

## 3.9 SLAM backend: submaps and loop closure (the original)

Runs in its own thread (in our adapter: `precompute()` then `match()`, every 10 ms).

**Submaps** (`precompute`). Every `submap_trajectory_length` = 3 m of keyframe path, the
points of those keyframes, placed with their *corrected* poses, are drawn into two
occupancy grids of 10 cm cells (hit probability 0.7, miss 0.4; one coarse grid for the
search and one for refinement). The submap is anchored to its middle keyframe.
Consecutive submaps overlap by 2 keyframes. For each submap, Cartographer's
**fast correlative scan matcher** precomputes a stack of grids at coarser and coarser
resolution (each cell = the max of the finer cells under it), up to
`branch_and_bound_depth` 5.

**The query** (`match`). The last `last_traj_length` = 3 m of keyframes, their points
moved into the frame of the middle keyframe: a fresh multiscan of the drone's
surroundings. It isn't tried until at least 2 keyframes have passed since the last
optimisation.

**Candidates.** Every submap except the newest `last_submap_not_match` = 4 (that's just
where the drone has been), and only those within `max_match_distance` = 3 m of the
query's current estimate. Matched in parallel on 4 threads.

**The search: branch and bound** (Cartographer's `FastCorrelativeScanMatcher2D`). It
tries every shift within ±`linear_search_window` (1.0 m) and every rotation within
±`angular_search_window` (0.35 rad, 20°), scoring each pose by the mean occupancy of the
submap cells under the query's points. Searching that whole window cell by cell would be
slow; branch and bound scores whole blocks of poses at once on the coarse precomputed
grids (a coarse cell's max is an upper bound for every pose in the block), and only
descends into blocks whose bound beats the best score found so far. The result is the
best pose in the window, exactly, at a fraction of the cost. A match counts if its score
is ≥ `loop_closure_min_score` 0.6 (tuned: 0.7 → 9.8 cm mean, 0.6 → 9.2 cm, sweep round 1).
The best-scoring submap wins.

**Refine.** Cartographer's Ceres scan matcher polishes the pose on the fine grid.

**Close the loop: state copying, then the pose graph.**
1. Every landmark-graph keyframe since the last loop closure is copied into the
   separate **pose graph**, each linked to the previous one by the relative pose the
   *landmark graph* found (already wall-corrected), with the odometry edge's information.
2. The landmark graph is cleared and re-anchored at the newest keyframe (fixed): it
   starts afresh from the corrected state.
3. A **loop edge** is added from the matched submap's anchor keyframe to the query's
   middle keyframe: the measured relative pose, with the matcher's covariance as its
   uncertainty.
4. **DCS** (dynamic covariance scaling, `dcs_phi` 1.0) is set on the loop edge as a
   robust kernel: an edge that disagrees strongly with the rest of the graph gets its
   weight scaled down instead of tearing the map apart. A wrong loop closure is thus
   mostly ignored.
5. g2o optimises the pose graph (20 iterations): the whole trajectory bends so the drone
   is in the same place it was when it built that submap.

**The corrected pose after a loop closure (our adapter).** The original publishes
`/corrected_pose` from the landmark graph only, and an accepted loop closure optimises
the *pose graph*, so its correction never reaches `/corrected_pose`. The original applies
it where it writes its trajectory file instead (`log_runner`, `write_result_odom`).
`live_runner.cpp` does the same before sending each pose:

```
corrected = pose_graph[k−1] ∘ landmark_graph[k−1]⁻¹ ∘ landmark-graph pose
```

where k is the last keyframe the pose graph was optimised up to. That's the same
transform the original's loop closer uses (`trans_pre`). Each answer also carries the
keyframe count, the number of accepted loop closures and k (logged as `slam_kf`,
`slam_loops`, `slam_opt`).

**What loop closure looks like in a flight** (`20261204_230023`, 0.1°/s gyro bias and 5 %
odometry scale error injected): four loop closures, at 42, 84, 96 and 128 s. The one at
128 s cut the position error from 56 to 14 cm at once. A flight with 8–9 loop closures
in the rooms world (3 min) is now typical.

---

## 3.10 Fusion: the map EKF (robot_localization)

A second instance of the same `robot_localization` EKF, the package's documented setup
for "odometry plus a global position source" (`config/ekf.yaml`, `ekf_map_node`):

| Input | Topic | Fused | Uncertainty (σ) | From |
|---|---|---|---|---|
| IMU | `imu/data` | yaw **rate** only | IMU covariance | Madgwick |
| ToF velocity | `odom/twist` | vx, vy (body frame) | 0.10 m/s | guide 4, every control step |
| SLAM pose | `slam/pose` | x, y, yaw | 0.05 m; yaw 0.2 rad | the original, 7.5 Hz |
| wall heading | `wall/heading` | yaw only | 0.035 rad (2°); readings beyond 3σ rejected | 3.11, with `--wall-heading` |

Output: `odometry/map` (x, y, yaw, vx, vy), and tf `map → odom`.

Why each choice:
- **Yaw rate, not yaw, from the IMU:** the IMU's yaw is the gyro's drifting integral;
  absolute yaw must come from somewhere that doesn't drift.
- **SLAM yaw loose (0.2 rad), wall heading tight (2°):** sparse-gslam's map frame
  drifts slowly in yaw along with the odometry it's fed; the wall heading is absolute.
  Loosening SLAM's yaw from 0.03 rad cut the heading error from 3.9° to 1.6–3.0° RMS.
- **SLAM x, y at 0.05 m:** loosening it to 0.25 m was tried and made no difference
  (the EKF stayed within 1 cm of SLAM): SLAM is the only absolute position source, and
  its error is a slow offset, not jitter, so no weighting can remove it (3.14).
- **Start-up:** the first SLAM pose resets the map EKF (`set_pose`), so `map` starts where
  the drone is. Before SLAM's first answer, `fly.py` sends the odometry pose in its place.
- **Late poses:** `smooth_lagged_data` with 2 s of history (3.4).

---

## 3.11 The heading from straight walls (ours, `wall_heading.py`)

Indoors, most walls run along two perpendicular directions. Line the map up with them
and every straight wall lies at 0°, 90°, 180° or 270°. So when the drone sees a straight
wall at angle φ in its own frame, its heading must be k·90° − φ for some k.

For each SLAM frame's points (in the body frame):
1. **Runs:** split the points into runs of consecutive points (a sensor lists its columns
   in order) wherever two neighbours are more than 0.6 m apart.
2. **Fit:** for each run of ≥ 3 points, the principal direction φ by PCA; keep it if the
   run spans ≥ 0.25 m and the points are within 1.5 cm RMS of the line.
3. **Resolve the 90° ambiguity** with the map EKF's current yaw: k is the multiple of 90°
   nearest yaw + φ, giving a measurement k·90° − φ.
4. **Gate:** drop walls that disagree with the current yaw by more than 10° (a slanted
   wall, a pillar's face); the median of what's left is the measurement.

It goes to the map EKF as a yaw-only measurement (x and y covariance 10⁶, not fused),
where the EKF's own 3σ outlier test is a second filter.

Replayed against the truth on three flights, the wall heading was within 1.1–1.4° RMS of
the true heading, against 5.7–18° for the heading flown on at the time. In flight it
keeps the heading within 1–3° RMS, ending within about 1°.

Limits: it needs the heading right to within ±45° (it is right to within a few degrees
after the ground calibration), and walls along two perpendicular directions. In a room
with no straight walls it simply sends nothing. (SoMaSLAM's Manhattan constraints could
not do this job: they relate walls to each other, not to a fixed direction, 3.17.)

---

## 3.12 Back to the controller (ours, `ros2_fused.py`)

Every control step (50 Hz), `Ros2FusedSource`:
1. gets the SLAM-corrected state (3.7);
2. sends guide 4's velocity, rotated into the body frame (kind 0 on 5612);
3. forwards each new SLAM answer once (kind 1), and each new frame's wall heading
   (kind 2);
4. reads the newest map EKF output (5611) and flies on it: x, y, yaw from the EKF,
   velocity rotated into the world, height and attitude unchanged from guide 4 and the
   odom EKF.

If the map EKF's output is more than 0.5 s old, it flies on the SLAM-corrected pose
instead and counts it (`ekf_fallback`). In every flight so far the EKF output was 6–21 ms
old and the fallback never triggered.

---

## 3.13 One second of flight, in order

| Every | What happens |
|---|---|
| 5 ms | IMU sample → bridge → Madgwick → odom EKF → roll, pitch, yaw to `fly.py` |
| 20 ms | control step: guide 4 predicts with the tilt; ToF velocity → both EKFs; map EKF output → controller |
| 33 ms | ToF frame (6 × 16 zones): guide 4 corrects each axis with its walls |
| 133 ms | SLAM frame: 16 points → ring → original; multiscan → lines; corrected pose back a few frames later → map EKF (fused at its own time); wall heading → map EKF |
| 0.5 m or 30° | keyframe: landmark graph grows, optimised, χ² checked |
| 3 m of path | a new submap |
| continuously, in the background | loop-closure search against older submaps; on a match, the pose graph is optimised and every following pose carries the correction |

---

## 3.14 Results

All in Gazebo, the rooms world (`missions/rooms.json`, 28 waypoints, about 3 minutes),
real IMU through ROS 2, error against Gazebo's truth (`tools/plot_fused.py`).

**Full pipeline, latest settings** (SLAM yaw 0.2 rad, wall heading on, lost-axis fix):

| Flight | Odometry drift injected | Guide 4 | Original SLAM | Map EKF (flown) | Heading RMS (end) | Loop closures |
|---|---|---|---|---|---|---|
| `20261205_104157` | none | **2.9 cm** | 8.3 cm | 8.3 cm | 0.7° (−0.4°) | 9 |
| `20261205_104539` | 5 % + 0.1°/s | 40.7 cm | **22.0 cm** | 22.0 cm | 2.4° (+0.2°) | 8 |
| `20261205_102918` | 5 % + 0.1°/s | 40.8 cm | **24.9 cm** | 24.9 cm | 3.0° (−1.3°) | 8 |

**How we got there** (same mission, 5 % + 0.1°/s drift unless noted):

| Flight | Setup | SLAM / flown | Heading RMS | Outcome |
|---|---|---|---|---|
| `20261204_204252` | no gyro calibration | – | 14° drift | crashed (bookshelf) |
| `20261204_205535` | ground calibration, no drift | 11.0 cm | – | completed |
| `20261204_224525` | 0.3°/s + 5 % | 58 cm | 18° | crashed at 116 s |
| `20261204_225253` | SLAM pose only | 33.1 cm | 5.7° | completed |
| `20261204_230023` | same, loop logging | 36.4 cm | 7.3° | aborted, waypoint 25/28 |
| `20261205_001729` | + wall heading | 21.0 cm | 3.9° | completed |
| `20261205_100017` | + SLAM yaw 0.2 rad | 59.3 cm | 1.6° | crashed: guide 4 lost x (3.6) |
| `20261205_102918` | + lost-axis fix | 24.9 cm | 3.0° | completed |

**What the numbers say:**
- **SLAM bounds the drift.** With realistic odometry errors injected, the error flown on
  is about half the odometry's (22–25 cm against 41 cm), and loop closures pull it back
  repeatedly instead of letting it grow.
- **The wall heading fixes the yaw.** From 6–7° RMS to 1–3°, ending within about 1°.
- **In Gazebo, guide 4 alone is better than SLAM when nothing is injected** (2.9 vs 8.3
  cm). Gazebo's rooms are ideal for guide 4: perfectly flat, right-angled walls and clean
  sensor noise. Sparse-gslam fits its map from 24 points per frame and is coarser. On the
  real drone, guide 4 will drift and lose walls more (as it did in `100017` even in
  simulation), which is what SLAM is there to correct.
- **The map EKF follows SLAM's position to within about 1 cm.** SLAM's remaining error is
  a slow offset of its map, not jitter, and it's the only absolute position source, so
  the EKF can't remove it. The EKF's value is the standard frames, the heading fusion,
  and smoothing over SLAM's latency.

---

## 3.15 Running it

On the Linux machine (`~/msqto/simulation`), five terminals, after the one-time builds
(`bash ros2_localization/build.sh`, `bash sparse_gslam_ros/build.sh`, `sudo apt install
python3-zmq`):

```bash
bash scripts/start_betaflight.sh
```
```bash
bash scripts/start_gazebo.sh rooms
```
```bash
bash ros2_localization/run.sh
```
```bash
bash sparse_gslam_ros/run_live.sh
```
```bash
/usr/bin/python3 fly.py waypoints missions/rooms.json --estimator graphslam-original --attitude ros2 --position ros2 --wall-heading
```

Restart both containers before each flight: the bridge recalibrates the gyro and SLAM's
graph starts empty. Add `--odom-scale 0.05 --gyro-bias-dps 0.1` to test with odometry
drift. Lighter variants:

| Flags | Flies on |
|---|---|
| `--estimator tof` | guide 4 alone, Gazebo's perfect attitude |
| `--estimator tof --attitude ros2` | guide 4 alone, IMU attitude through ROS 2 |
| `--estimator graphslam-original` (+ `--attitude ros2`) | guide 4 corrected by SLAM, no EKF |
| `... --position ros2` | the map EKF, without the wall heading |

---

### The simplified flow

Built after a design review: fewer stages, standard frames.

| Frame link | Given by |
|---|---|
| `odom → base_link` | one robot_localization EKF fusing guide 4's pose and velocity (`ros2_localization/config/ekf_odom.yaml`) |
| `map → odom` | the original sparse-gslam (its correction `T`, `msqto_sim/slam_original.py`) |

The attitude comes from Betaflight over MSP (`msqto_sim/bf_attitude.py`) instead of imu_filter_madgwick, and the only wall-heading correction is the one inside guide 4. The map EKF, `ros2_fused.py`'s wall heading and the IMU path through the bridge are not used. The old flows still work (`--attitude ros2`, `--position ros2`).

```bash
bash ros2_localization/run.sh odom
/usr/bin/python3 fly.py waypoints missions/rooms.json --estimator graphslam-original --attitude betaflight --position odom-ekf --wall-heading
```

New log columns: `g4_x, g4_y, g4_yaw` (guide 4), `ekf_x, ekf_y, ekf_yaw, ekf_age, ekf_fallback` (the odom EKF); `odom_x...` is what SLAM was fed (the EKF's odometry, with any `--odom-scale`), and `x, y` is what the drone flew on (`T` ∘ that odometry).

## 3.16 Logs and tools

Each flight writes, in `logs/`:

| File | Contents |
|---|---|
| `flight_<mission>_<time>.csv` | one row per control step: setpoint, estimate flown on, truth, and every stage's own columns (below) |
| `<log>_slam_orig.csv` | the original's corrected pose per frame, keyframes, loop closures, optimised index |
| `<log>_frames.csv` | every frame sent to SLAM (time, odometry pose, body-frame points): re-run SLAM offline |
| `<log>_tof.csv` | every ToF zone guide 4 used, attitude and truth per step: re-run guide 4 offline |

Main log columns by stage: guide 4 `est_std_x/y/z`, `est_walls`, `est_rejected`,
`est_lost`; attitude `att_roll/pitch/yaw`, `true_roll/pitch/yaw`, `att_age`; SLAM
`odom_x/y/yaw`, `slam_kf`, `slam_loops`, `slam_lag`, `slam_opt`; fusion `slam_x/y/yaw`,
`ekf_x/y/yaw`, `ekf_age`, `ekf_fallback`, `wall_yaw`, `wall_n`.

| Tool | What it does |
|---|---|
| `tools/plot_fused.py LOG` | error vs truth of odometry, SLAM, EKF and flown; heading error; loop closures; wall headings; EKF age |
| `tools/plot_attitude.py LOG` | attitude error of the ROS 2 pipeline |
| `tools/plot_estimate.py LOG` | guide-4 error per axis |
| `tools/tof_replay.py LOG` | re-run guide 4 offline on `_tof.csv` (`--from`/`--to` trace, `--set` to try settings) |
| `sparse_gslam_ros/run_offline.sh LOG` | re-run the original offline on `_frames.csv` (`tools/gslam_original.py`) and plot its error |
| `tools/gslam_sweep.py` | tune the original's parameters on several recorded flights at once |

---

## 3.17 What was tried and dropped

All kept in [`archive/`](../archive/README.md).

| Tried | Result | Why dropped |
|---|---|---|
| Our Python ports of NanoSLAM and sparse-gslam (Nov 2026) | worked, with our right-angle prior | replaced by the original package, unchanged, per the professor's guidance |
| MOLA LiDAR odometry (ICP), offline | 405 cm RMSE, 3 m jumps, then a crash | ~66 points within 1.5 m is too sparse for generic ICP |
| SoMaSLAM (sparse-gslam + Manhattan constraints) | 33.4 vs 30.8 cm on one flight; 50–52 vs 35.8 cm mean in a sweep | not better; its constraints are relative, so they can't anchor the heading |
| Madgwick gain 0.1 (default) | attitude pulled to level in flight | 0.005 |
| No gyro calibration | 14° of yaw drift, crash | calibration in the bridge |
| SLAM yaw stddev 0.03 rad | heading 3.9° RMS | 0.2 rad, with the wall heading |
| SLAM x/y stddev 0.25 m | no change | kept 0.05 m |
| Packages to compute velocity from ToF | none exist for 4×4-zone sensors; ICP matchers fail as MOLA did; RF2O (dense range flow) untested | every published nano-drone uses an optical flow sensor (PMW3901) for velocity |

---

## 3.18 Limits and open questions

- **Velocity is still our code.** Guide 4 is the one estimation stage no package
  replaces. The options: keep guide 4; add an optical flow sensor (PMW3901) whose
  velocity goes straight into robot_localization as a twist; or write a simpler
  velocity-only estimator. This is a hardware decision.
- **Step C** (feeding SLAM the odom EKF's position instead of guide 4's) would make the
  frames more standard but not remove guide 4: the odom EKF still needs its velocity.
- **The simulator is too kind to guide 4.** Real rooms have furniture, non-right angles,
  glass, people, multipath and sunlight. Adding ToF noise, dropouts and non-Manhattan
  rooms would make the comparison more realistic.
- **Straight-wall assumptions.** Guide 4 and the wall heading both assume flat walls
  along two perpendicular directions. Guide 4 copes with some curved surfaces (archive
  guide 9); the wall heading sends nothing without straight walls.
- **The real IMU.** Betaflight's `MSP_RAW_IMU` reports gyro rates in whole °/s, too coarse
  for Madgwick; the raw IMU will need another route from the flight controller.
- **Compute.** The original's loop-closure search runs in bursts on several threads;
  `run_live.sh` limits it to 2 cores at low priority so it can't starve Betaflight (it
  once caused a failsafe disarm). On the drone this runs on the offboard computer.

---

## 3.19 Settings

| Where | Setting | Value | Meaning |
|---|---|---|---|
| `ros2_localization/config/madgwick.yaml` | `gain` | 0.005 | accelerometer weight (3.5) |
| `ros2_localization/msqto_bridge.py` | `CAL_S`, `CAL_STILL` | 2 s, 0.02 rad/s | ground gyro calibration |
| | `twist_stddev` | 0.10 m/s | ToF velocity |
| | `pose_xy_stddev`, `pose_yaw_stddev` | 0.05 m, 0.2 rad | SLAM pose |
| | `wall_yaw_stddev` | 0.035 rad | wall heading |
| `ros2_localization/config/ekf.yaml` | `smooth_lagged_data`, `history_length` | true, 2 s | late SLAM poses |
| | `pose1_rejection_threshold` | 3.0 | wall-heading outlier test |
| `sparse_gslam_ros/config/slam.yaml` | `multicloud_size` | 360 | 15 frames per multiscan |
| | `std_x`, `std_y`, `std_w`, `std_r` | 0.2, 1.0, 1.0, 0.05 | odometry and range noise |
| | `landmark_assoc_thresh`, `landmark_max_gap`, `landmark_max_dist` | 0.5, 0.5 m, 10 m | data association |
| | `submap_trajectory_length`, `submap_resolution` | 3 m, 0.1 m | submaps |
| | `last_traj_length`, `last_submap_not_match`, `max_match_distance` | 3 m, 4, 3 m | loop-closure query and candidates |
| | `linear_search_window`, `angular_search_window`, `branch_and_bound_depth` | 1.0 m, 0.35 rad, 5 | search window |
| | `loop_closure_min_score` | 0.6 | accept a match |
| | `dcs_phi` | 1.0 | robust kernel on loop edges |
| `msqto_sim/slam_original.py` (`fly.py --slam-…`) | `slam_rate_hz`, `slam_max_range` | 7.5, 1.5 m | frames to SLAM |
| `msqto_sim/wall_heading.py` | `max_gap`, `min_span`, `max_rms`, `gate` | 0.6 m, 0.25 m, 1.5 cm, 10° | wall heading |
| `msqto_sim/tof_estimate.py` (`fly.py --…`) | `plane_tol`, `resync_s`, `lost_tol` | 0.15 m, 2 s, 1.0 m | guide 4 (all settings: guide 4.12) |

---

## 3.20 Code map

| Path | What |
|---|---|
| `fly.py` | entry point: `--estimator`, `--attitude`, `--position`, `--wall-heading` |
| `msqto_sim/tof_estimate.py` | guide 4 (3.6) |
| `msqto_sim/tof_model.py`, `msqto_sim/tof.py` | ToF geometry, sensor subscription |
| `msqto_sim/frames.py`, `msqto_sim/se2.py` | zones → points, 2-D pose maths |
| `msqto_sim/slam_original.py` | feed the original, apply its correction (3.7) |
| `msqto_sim/ros2_attitude.py` | IMU → ROS 2, attitude back (3.5) |
| `msqto_sim/ros2_fused.py` | measurements → map EKF, fly on its output (3.12) |
| `msqto_sim/wall_heading.py` | heading from straight walls (3.11) |
| `ros2_localization/` | ROS 2 container: Dockerfile, launch, `config/`, `msqto_bridge.py`, README |
| `sparse_gslam_ros/` | SLAM container: Dockerfile, `msqto_live/` adapter, `config/`, run scripts, README |
| `tools/` | `plot_fused.py`, `plot_attitude.py`, `plot_estimate.py`, `tof_replay.py`, `gslam_original.py`, `gslam_sweep.py` |
| `tests/` | `test_ros2_fused.py`, `test_wall_heading.py`, `test_tof_lost.py`, `test_slam_original.py`, `test_offline.py` |
