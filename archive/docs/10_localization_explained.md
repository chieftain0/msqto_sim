# 10. The localization algorithm, end to end

This guide explains how the drone works out where it is, from the six ToF sensors and
the IMU to the position the controller flies on. It also says, for every part, **where
the idea and the code came from**: what we took from the graph SLAM GitHub repository
or its paper, what we took from NanoSLAM, and what we wrote ourselves.

It is the overview. The deeper derivations live in:
- guide 4: the ToF wall estimator
- guide 7: graph SLAM and the comparison with NanoSLAM
- guide 8: graph SLAM step by step, with worked numbers
- guide 9: curved surfaces and scan odometry

**The configuration we recommend for the real test (flat walls):**

```
python3 fly.py waypoints <mission>.json --estimator graphslam --gslam-manhattan-deg 2
```

That is the guide-4 ToF odometry with graph SLAM on top, plus the right-angle prior. Scan-to-scan odometry (`--scan-odom True`) stays off: it brings nothing with flat walls (guide 9, section 5).

Contents:
- 10.1 Where everything came from
- 10.2 The whole pipeline in one picture
- 10.3 Stage 1: sensors → 3-D points
- 10.4 Stage 2: odometry, the ToF wall estimator
- 10.5 Stage 3: the bridge into SLAM
- 10.6 Stage 4: graph SLAM
- 10.7 Stage 5: the correction back to the controller
- 10.8 One second of flight, in order
- 10.9 How well it works on flat walls
- 10.10 Limits, and licences

---

## 10.1 Where everything came from

**Nothing is installed from GitHub.** The graph SLAM repository,
[shiftlab-nanodrone/sparse-gslam](https://github.com/shiftlab-nanodrone/sparse-gslam)
(MIT licence), is C++ built on ROS 1, Google Cartographer, g2o and Ceres. None of those
can run inside our Python controller or on the drone's coprocessor. So we
**re-implemented its algorithm in pure Python** (`msqto_sim/sparse_gslam/`), following
the paper and the repository's source:

> Zhou, Hu, Liu, Khan, "Efficient 2D Graph SLAM for Sparse Sensing", IROS 2022.

The same is true of NanoSLAM:

> Niculescu et al., "NanoSLAM: Enabling Fully Onboard SLAM for Tiny Robots", IEEE IoT
> Journal 2023; [ETH-PBL/NanoSLAM](https://github.com/ETH-PBL/NanoSLAM), GPL-3.0.

From NanoSLAM we use two pieces: its rule for turning ToF zones into points, and its pose-graph solver design.

So "from GitHub" below means *the algorithm, its structure and its parameters came from
there, and we wrote the Python*. "Ours" means the idea and the code are both ours.

Legend:
- 🟦 **Repo:** algorithm from sparse-gslam (paper + C++ source), re-implemented by us
- 🟩 **NanoSLAM:** algorithm from NanoSLAM (paper + C source), re-implemented by us
- 🟧 **Ours:** designed and written for msqto

| File | What it does | Source |
|---|---|---|
| `msqto_sim/tof_model.py` | ray direction of every ToF zone, sensor mounting | 🟧 Ours |
| `msqto_sim/tof_estimate.py` | **odometry**: position and velocity from the ToF sensors and the IMU attitude (planes + Kalman filter) | 🟧 Ours |
| `msqto_sim/scan_odometry.py` | optional scan-to-scan odometry (ICP), off by default | 🟧 Ours |
| `msqto_sim/slam_estimate.py` | the bridge: feeds SLAM, runs it in a background thread, applies its correction | 🟧 Ours |
| `msqto_sim/nanoslam/frames.py` | ToF zones → horizontal points (middle rows, median per column) | 🟩 NanoSLAM (`scan.c`), extended by us for drone tilt and real ray angles |
| `msqto_sim/nanoslam/se2.py` | 2-D pose maths (compose, invert, between) | 🟧 Ours (textbook) |
| `msqto_sim/nanoslam/graph.py` | pose-graph optimiser (Gauss-Newton, RCM ordering, skyline Cholesky, DCS) | 🟩 NanoSLAM's design (its paper; the GAP9 source isn't public), written by us; DCS from the literature, as the repo uses it |
| `msqto_sim/nanoslam/icp.py` | point-to-point ICP (used to refine loop-closure matches) | 🟩 NanoSLAM's ICP (its paper), written by us, with our grid neighbour search |
| `msqto_sim/sparse_gslam/lines.py` | wall line segments from a multiscan | 🟦 Repo's step, **our method** (RANSAC instead of split-and-merge) |
| `msqto_sim/sparse_gslam/landmarks.py` | landmark graph: keyframes + wall lines, χ² check, odometry covariance | 🟦 Repo, with **our** sliding window and **our** right-angle prior |
| `msqto_sim/sparse_gslam/submaps.py` | occupancy-grid submaps, "approximate match" | 🟦 Repo, with **our** grid search and ICP refinement |
| `msqto_sim/sparse_gslam/slam.py` | ties it together: keyframes, multiscans, submaps, loop closure, state copying | 🟦 Repo (`drone.cpp`, `submap_loop_closer.cpp`) |
| `fly.py`, `msqto_sim/flight.py` | flight controller, `--estimator graphslam` | 🟧 Ours |
| `tools/dry_run.py`, `tools/slam_sim.py`, `tools/plot_slam.py`, `tools/slam_truth_odom.py` | test harnesses and plots | 🟧 Ours |

Each section below marks its steps the same way.

---

## 10.2 The whole pipeline in one picture

```
 6 x VL53L5CX (4x4 zones, 30 Hz)        IMU via Betaflight (roll, pitch, yaw)
            |                                        |
            v                                        |
 [1] zones -> 3-D hit points  <----------------------+   tof_model.py            Ours
            |
            v
 [2] ODOMETRY  (50 Hz loop, every ToF frame)              tof_estimate.py         Ours
     flat walls (planes) + floor + Kalman filter per axis
     -> x, y, z, velocity   (drifts slowly: walls are re-learned from the estimate)
            |                                   |
            | odometry pose (x, y, yaw)         | z, velocity, attitude pass straight through
            v                                   |
 [3] BRIDGE  7.5 frames/s, background thread    |         slam_estimate.py        Ours
     middle-row points of the 4 side sensors ---+-------  nanoslam/frames.py      NanoSLAM rule
            |
            v
 [4] GRAPH SLAM                                           sparse_gslam/           Repo algorithm,
     4a multiscan -> wall lines                           lines.py                our Python
     4b landmark graph: keyframes + lines (frontend)      landmarks.py            (+ our prior)
     4c submaps + loop closure (backend)                  submaps.py, slam.py
     4d pose graph with DCS                               nanoslam/graph.py       NanoSLAM design
            |
            v   T = (slam pose) o (odometry pose)^-1   (a 2-D shift + rotation)
 [5] corrected pose = T o odometry pose  ->  controller   slam_estimate.py        Ours
```

**In one sentence:** the odometry gives a smooth, fast position that drifts slowly; graph SLAM
looks at the walls over a longer stretch, works out how much the odometry has drifted,
and hands back one small correction that is applied to every odometry pose afterwards.

Why two layers? Graph SLAM in Python takes 10–300 ms per step, far too slow and too
jumpy to fly on directly. The odometry runs every frame and is smooth but drifts. Together they give a smooth position that doesn't drift.

---

## 10.3 Stage 1: sensors → 3-D points (🟧 Ours, `tof_model.py`)

Each VL53L5CX returns a 4 × 4 grid of distances. Every zone is a ray with a known direction: the sensor's mounting direction, plus the zone's angle inside the 45° field of view.

Each ray is rotated by the IMU's roll, pitch and yaw. Then:

```
hit point (relative to the drone) = sensor position + range * ray direction
```

This gives up to 96 points per frame in 3-D, relative to the drone, in world-aligned axes.

---

## 10.4 Stage 2: odometry, the ToF wall estimator (🟧 Ours, `tof_estimate.py`)

This is the first estimate of position. It is entirely our design (guide 4 has the full derivation).

### The idea

Indoors, most surfaces are flat walls lined up with the room. A point that lies on a known wall tells you where the drone is along that wall's axis:

```
drone_x = wall_x - (hit point's x relative to the drone)
```

- An end wall fixes x.
- A side wall fixes y.
- The floor (seen by the down sensor) fixes z.

The perpendicular distance is used, not the raw range, so tilted rays are handled correctly.

### Learning walls

There's no map file. At take-off, the drone learns the walls it sees and defines its frame from them (x = 0 at the start, y = 0 midway between two side walls if it's in a corridor).

While flying, a group of zones that agree on a new flat surface becomes a new wall. It is placed using the current estimate, which is a tiny SLAM of its own, and also why the estimate slowly drifts.

### Rules that keep it honest (all ours)

| Rule | Prevents |
|---|---|
| Only rays within ~45° of a wall's normal measure it | a slanting ray "measuring" the wrong surface |
| Tight association tolerance (3 cm + 3σ + 1 % of range) | a corner hit being taken for the other wall |
| A new wall needs ≥ 3 zones over ≥ 2 rows and ≥ 2 columns that agree to within 4 cm | phantom walls from one column |
| Per frame, only the largest cluster of zones agreeing to within 3 cm is used | a pillar edge or sloped surface mixed into "the wall" |
| A new wall must be flat over 3 columns, or over 0.3 m and ≥ 1.8 m away | the flat-looking front of a cylinder learned as a wall |
| Walls have a length and only explain hits within 25 cm of it | a short wall patch "explaining" something a metre away |
| Candidate walls are used only after 0.6 m of them has been seen flat | round surfaces (never flat for 0.6 m) |
| A measurement more than 4σ from the prediction is rejected; the filter only re-syncs after 2 s of disagreement | a person or pillar passing the sensor causing a jump |

### The Kalman filter (velocity without a velocity sensor)

There is one filter per axis. Its state is position, velocity, unmodelled acceleration, plus a keyframe copy of the position that only the optional scan odometry uses.

- **Predict:** in ANGLE mode the drone accelerates by tilting:

  ```
  a_forward = g * tan(pitch),   a_left = -g * tan(roll)
  ```

  These are rotated into the world by the yaw, and integrated into velocity and position.
- **Correct:** with each wall measurement (about 1.5 cm noise).

Velocity is never measured directly. The filter infers it from how the wall distances change, smoothed by the motion model.

### Optional: scan-to-scan odometry (🟧 Ours, `scan_odometry.py`, off by default)

This matches the horizontal points of each frame to a small map of the last 0.5 s (point-to-line ICP), giving "moved d since the keyframe". It is built for curved surfaces. With flat walls it adds nothing, and it still has a known drag (guide 9, section 5), so it stays off.

### Output

x, y, z, velocities, and the IMU's attitude. The x/y/yaw part is the **odometry** that SLAM corrects.

---

## 10.5 Stage 3: the bridge into SLAM (🟧 Ours, `slam_estimate.py`)

`GraphSlamSource` wraps the odometry and does four things:

1. **Passes most of the state straight through.** Height, vertical speed and attitude come from the odometry and IMU unchanged. SLAM only corrects x, y and yaw.
2. **Feeds SLAM at 7.5 frames/s** (every 4th ToF frame, the rate the SLAM paper's tests used). Each frame is:
   - the odometry pose (x, y, yaw)
   - the horizontal points from the four side sensors, made with **NanoSLAM's rule** (🟩, `nanoslam/frames.py`):
     - keep the middle rows (they look horizontally at walls, not at the floor or ceiling)
     - take the **median** of each column (guide 9 explains why not the mean)
     - drop points beyond 1.5 m
     - drop a sensor with fewer than 3 columns left

   Our extension: each point is projected along its real ray, including the drone's roll and pitch, so a tilted drone still gives a level slice.
3. **Runs SLAM in a background thread.** A loop-closure search can take a few hundred milliseconds in Python. The 50 Hz control loop never waits: it only queues frames.
4. **Test hooks:** it can make the odometry worse on purpose (`--gyro-bias-dps`, `--odom-scale`) to see what a real gyro's drift would do, since Gazebo's attitude is perfect.

---

## 10.6 Stage 4: graph SLAM (🟦 Repo algorithm, our Python)

This follows the paper and `drone.cpp` / `submap_loop_closer.cpp` of sparse-gslam.
Our changes are marked **[ours]**. Guide 8 walks through each step with numbers.

### 4a. Keyframes and multiscans (🟦)

- A **keyframe** is made every 0.5 m of travel or 30° of turn.
- Between keyframes, frames are attached to the last keyframe by their odometry offset.
- At each keyframe the last 15 frames (about 2 s) are combined into a **multiscan**: a few hundred points, placed using odometry. Over 2 s, odometry is accurate, so the multiscan is a sharp picture of the nearby walls.

This is the paper's answer to sparse sensors: one frame is far too few points, and a short stack of them is enough.

### 4b. Wall lines (🟦 step, **[ours]** method; `lines.py`)

Straight wall segments are found in the multiscan. Each is stored in polar form (ρ = distance, α = direction of its normal), with a covariance from the fit.

- The original uses split-and-merge, which needs points in scan order (one spinning lidar).
- **[ours]** Ours come from 4 sensors and many frames, so we use **sequential RANSAC + total least squares**:
  1. Find the line with the most points within 4 cm.
  2. Fit it.
  3. Cut it at gaps longer than 0.3 m.
  4. Keep pieces of 10+ points and 0.5+ m.
  5. Repeat.

### 4c. The landmark graph, the frontend (🟦, with two **[ours]** changes; `landmarks.py`)

Unknowns:
- the recent keyframe poses
- the wall lines

Constraints ("edges"):
- **odometry edges:** keyframe i−1 → i moved by z, with a covariance that grows with distance and turning (🟦 paper eq. 13–14). **[ours]** It grows with motion in any direction, because a drone moves sideways; the original modelled a ground robot.
- **line edges:** keyframe i sees line j at (ρ, α) in its own frame, with the fit's covariance.
- **[ours] right-angle (Manhattan) prior** (`--gslam-manhattan-deg 2`): a line within 15° of 0°/90°/180°/270° is pulled toward it, with a 2° standard deviation. Walls become a compass, which stops heading drift building up wall after wall. This is not in the paper or the repo.

**Association** (🟦): a newly seen line is matched to a known one if its endpoints are within 0.3 m (the original uses 0.5 m; ours is tighter because our corridors are 1 m wide).

**Solve:** Gauss-Newton moves the poses and lines until all edges agree as well as possible. Precise line edges pull drift out of the odometry, continuously while flying.

- **[ours]** The original optimises the whole graph in g2o and prunes it at loop closures. We optimise a **sliding window of the newest 12 keyframes**; older ones are held fixed but still anchor the lines. Same idea, small enough for Python.

**Consistency check** (🟦): after solving, if the total error χ² exceeds the 99% χ² quantile for its degrees of freedom, the newest associations were probably wrong. They are undone and the lines are treated as new.

### 4d. Submaps and loop closure, the backend (🟦, with **[ours]** search; `submaps.py`, `slam.py`)

- **Submaps** (🟦): every 3 m of path (the original uses 6 m; our test loop is only 14 m), the keyframes' points become an **occupancy grid** with 10 cm cells, using Cartographer's hit-probability update.
- **Query** (🟦): every 2nd keyframe, the last 3 m of points is matched against older submaps within 3 m. The newest 4 submaps are skipped, because they are just the path behind.
- **Score:** shift and rotate the query, and average the grid occupancy under its points.
  - 🟦 The paper's **"approximate match"**: look the points up after a 3 × 3 max filter, so a point a few centimetres off a wall still scores. With sparse, noisy points this separates right from wrong matches much better.
  - **[ours]** The original searches ±5 m / ±57° with branch-and-bound. We do a plain grid search over ±0.6 m / ±12°, which is enough for our drift and much faster in Python.
  - **[ours]** The original refines the match with Ceres on a 5 cm grid. We refine with **ICP** against the submap's points.
- A score ≥ 0.7 is a **loop closure**: "I'm back at that submap, and my estimate is off by this much".

### 4e. Pose graph (🟦 structure, 🟩 solver; `slam.py`, `nanoslam/graph.py`)

- 🟦 **State copying:** keyframes leaving the landmark window are copied into a **pose graph**, with the landmark graph's (already wall-corrected) relative poses as edges.
- Loop closures are added as extra edges.
- 🟦 **DCS** (Dynamic Covariance Scaling, robust kernel φ = 1, as in the repo): an edge that disagrees badly with everything else has its weight scaled down, so one false loop closure can't tear the map apart.
- 🟩 **Solver**, as described in the NanoSLAM paper, written by us:
  - Gauss-Newton with **reverse Cuthill-McKee** reordering, which turns a loop into a narrow band
  - a **skyline Cholesky** that only works inside that band

  This is fast enough for hundreds of poses in Python.
- **[ours]** A fixed loop-edge uncertainty (5 cm / 2°), instead of the original's Gaussian fitted to the score around the match.

### 4f. What graph SLAM outputs

The corrected pose of the newest keyframe, plus the frames since it. That is `slam.pose()`.

---

## 10.7 Stage 5: the correction back to the controller (🟧 Ours, `slam_estimate.py`)

After each SLAM step, the bridge computes one rigid 2-D transform:

```
T = slam_pose  o  odometry_pose^-1            (o = compose two 2-D poses)
```

It is "how far, and how rotated, the odometry frame has drifted from the SLAM frame".
Every control cycle (50 Hz) then flies on:

```
corrected pose      = T o (latest odometry pose)
corrected velocity  = odometry velocity rotated by T's angle
height, attitude    = straight from the odometry / IMU
```

Why apply T rather than the SLAM pose directly?
- The **odometry is updated every frame** and SLAM only every few hundred milliseconds. T changes rarely and the odometry carries the motion between updates, so the position is smooth and fresh.
- When SLAM finishes a step (a loop closure, say), T changes and the controller sees **one small step** in position, not a stall.

Only T is guarded by a lock. The control loop never waits for SLAM.

---

## 10.8 One second of flight, in order

At 50 Hz, the control loop calls `GraphSlamSource.get()` each cycle:

1. The odometry predicts from the IMU tilt (every cycle). It corrects with walls whenever a new ToF frame has arrived (30 Hz).
2. On every 4th ToF frame (7.5 Hz), the bridge makes horizontal points (NanoSLAM's rule) and queues `(odometry pose, points)` for SLAM.
3. The controller gets `T ∘ odometry pose` and flies on it.

Meanwhile, in the background thread, for each queued frame:

4. SLAM attaches the frame to the current keyframe. After 0.5 m of travel:
   - it makes a new keyframe
   - builds a multiscan and extracts lines
   - associates them and solves the landmark window (with the χ² check)
5. Every 3 m it closes a submap. Every 2nd keyframe it searches for a loop closure; if one is found, it adds the edge and solves the pose graph with DCS.
6. It publishes the new T.

---

## 10.9 How well it works on flat walls

Dry run through `fly.py` (the same code Gazebo runs), loop world (1 m corridor around a 3 × 2 m block), two laps. Horizontal RMSE in cm (max in brackets):

| Odometry error added | Odometry alone | + graph SLAM | + graph SLAM + right-angle prior |
|---|---|---|---|
| none (perfect attitude) | 0.5 | 1.4 | – |
| gyro drift 0.1°/s | 23 | 8.1 (13.2) | **5.2** (8.3) |
| gyro drift 0.3°/s | 60–69 | 36 (aborted) | **17.6** (completed) |

**What this shows:**
- **The odometry is excellent while its walls are fine**, but any heading error bends the whole path.
- **Graph SLAM removes most of that**, and the right-angle prior removes most of the rest, because flat indoor walls are almost always at right angles.
- **2D comparison** (guide 7, 5 seeds): graph SLAM 15.8 cm online vs NanoSLAM 22.1 cm. It never needs to stop and spin, and it still works with 4 × 4 zones, where NanoSLAM fails.

**Still to do:** a Gazebo flight (`missions/loop.json`), checked with `tools/plot_slam.py`, which plots x, y, z and yaw against Gazebo's truth.

---

## 10.10 Limits, and licences

**Limits:**
- **Walls need to be in view.** With all walls beyond ~1.5 m, there is nothing to correct with, and the odometry runs on the IMU motion model.
- **Heading comes from the gyro.** The right-angle prior assumes a room built at right angles. Turn it off (`--gslam-manhattan-deg 0`) in a room that isn't.
- **Loop closure only corrects drift up to about 0.6 m** (our search window). A larger jump is kept, not fixed.
- **Curved and round surfaces** reduce what the odometry can use (guide 9). That's acceptable for the planned flat-wall test.
- **Python speed:** fine on a laptop. The coprocessor port will need C, or a smaller window.

**Licences:**
- `msqto_sim/sparse_gslam` re-implements an **MIT-licensed** project. The MIT licence only asks that its copyright and licence notice be kept with copies of its code. We copied no code, but crediting the repository (the docstrings and this guide do) is the right thing to do.
- `msqto_sim/nanoslam` re-implements **GPL-3.0** NanoSLAM. Because `frames.py` follows its `scan.c` closely, treat that package as GPL-3.0 if the project is ever distributed.
- Everything marked 🟧 is ours.
