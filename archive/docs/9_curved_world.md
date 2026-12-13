# 9. Graph SLAM with curved and sloped surfaces

Guides 6 to 8 tested SLAM in `worlds/loop.sdf`, where every wall is flat, vertical and
lined up with x or y. Real rooms are not like that. This guide tests graph SLAM in a
world with cylinders, cones and a curved wall.

## The world: `worlds/curved.sdf`

```
  bash scripts/start_gazebo.sh curved          # Gazebo (needs SDF 1.11 <cone>: Ionic or newer; we run Jetty)
  python3 fly.py waypoints missions/curved.json --estimator graphslam
```

The world is a 6 × 4 m room, seen from above at flight height (0.8 m):

- **Walls:**
  - West, south and north walls are flat.
  - The east end is a half circle, radius 2 m. It is built from 36 straight facets, 5° each, because Gazebo has no tube shape. At ToF resolution it looks round.
- **Wall features:**
  - Two pillars on the south wall: cylinders, r = 0.15 m.
  - One cone on the north wall: sloped, r = 0.19 m at 0.8 m.
- **Island in the middle:**
  - a cylinder (r = 0.45 m)
  - a cone (base on the floor, tip at 1.6 m)
  - the same cone upside down

  At 0.8 m both cones are 0.3 m in radius. ToF zones that look up or down hit them nearer or further away, so the middle-row median (below) matters.

The mission is two laps around the island: y = 0 and y = 3, with the east end on a 1.5 m circle.

`msqto_sim/planner.py` now understands `<cone>` too: ray cast, inside test and distance. The dry run and `slam_sim.py` can therefore simulate this world.

## Results

### 1. Graph SLAM vs NanoSLAM (`slam_sim.py --compare --world worlds/curved.sdf --seeds 3`)

This is the same 2D test as guide 7: the same flights and odometry noise for both methods, with errors in cm.

| | odometry | online | final | map |
|---|---|---|---|---|
| graph SLAM, curved world | 39.7 | **17.9** | **15.6** | **6.1** |
| NanoSLAM, curved world | 40.7 | 30.1 | 27.5 | 14.0 |
| graph SLAM, loop world (guide 7) | – | 15.8 | 15.1 | 7.6 |

- **Graph SLAM** barely notices the curves.
  - Wall lines are found only on the straight parts.
  - Loop closures match occupancy-grid submaps, which work for any shape.
- **NanoSLAM** gets worse. Its scan-to-scan ICP needs good overlap, and round obstacles give few points.

### 2. Full flight code with near-perfect odometry (`tools/slam_truth_odom.py`)

Odometry here is the true pose plus a 0.1°/s gyro drift. It runs through `Flight`, so it is the same code as `fly.py`.

| world | odometry RMSE | graph SLAM RMSE (max) | yaw error |
|---|---|---|---|
| loop (flat walls) | 23.2 | **8.9** (13.4) | 5.6° → 1.8° |
| curved | 26.7 | 16.6 (30.6) | 6.1° → 3.3° |
| curved, right-angle prior 2° | 26.7 | **14.4** (25.5) | 6.1° → 2.8° |

Graph SLAM still halves the error with curved walls. It does about half as well as with flat walls, because fewer straight lines means fewer wall constraints.

The right-angle (Manhattan) prior still helps. It only acts on lines within 15° of 0°/90°, and straight walls are there too. The arc facets that fall inside 15° are short and rarely become lines.

![graph SLAM in the curved world](images/curved_graphslam_gyro01.png)

The plot from `tools/plot_slam.py` shows:
- the top view
- the horizontal error over time, with loop closures marked
- **x, y, z and yaw against time**, each compared to Gazebo's truth

### 3. Full pipeline: guide-4 ToF odometry + graph SLAM: **failed** (before the fix in 4)

| run | result |
|---|---|
| gyro perfect | Completes the mission, badly: odometry 30 cm RMSE, SLAM 38 cm. At the end it flies into the south wall. |
| gyro 0.1°/s (± right-angle prior) | Odometry loses track at the first curve (25 s) and the drone hits the curved wall. |

![guide-4 odometry in the curved world](images/curved_tof_odometry_fails.png)

**The cause is the odometry, not graph SLAM.** Guide 4 measures position from walls that it assumes are flat planes lined up with x or y:

- **Pillars** stick 15 cm out of the south wall. Their hits are partly accepted as "the wall", so y wobbles by ±20 cm (bumps at x = 1.5 and 3.0).
- **The curved wall** gets learned as an axis-aligned plane wherever the drone first sees it. As the drone goes around, the real surface turns away from that plane, so the position "measured" from it slides. On lap 2 that made a 0.5 m jump.
- **Graph SLAM cannot undo a sudden 0.5 m odometry jump.**
  - Its loop-closure search window is ±0.6 m, and the robust kernel distrusts a loop closure that disagrees that much with the chain.
  - So it keeps the jump, and the map gets a ghost north wall at y = 4.15.

### 4. Robust guide-4 odometry (the fix)

Five changes in `msqto_sim/tof_estimate.py`, all in `ToFEstimatorConfig`:

| change | what it stops |
|---|---|
| **Flat clusters per frame** (`flat_tol` 3 cm): per sensor, only the largest group of zones on a wall that agree to within 3 cm counts | a pillar's edge or a cone's sloped rows mixed into "the wall" |
| **Stricter learning**: a new wall must be flat over 3 of 4 columns, or over 2 columns ≥ 0.3 m wide **and** ≥ 1.8 m away (`learn_width`, `learn_far`) | the flat-looking front of the island cylinder learned as a wall |
| **Walls have a length** (`lo`/`hi`, `extent_margin` 0.25 m): a wall only explains hits within 25 cm of the stretch seen so far, and grows as more of it is seen | a short flat patch "explaining" hits on a cone 1 m further on (planes used to be infinite) |
| **Candidate walls** (`confirm_len` 0.6 m): a newly learned wall is only tracked, not used, until 0.6 m of it has been seen agreeing | anything round: a cylinder or cone is never flat for 0.6 m. A real wall is confirmed at once, or after a few cm of flight. A 2 m-radius arc patch is confirmed, and is accurate to within 3 cm there |
| **Slower re-sync** (`resync_s` 2 s instead of 15 rejected readings ≈ 0.25 s) | the filter snapping onto a pillar the drone flies past |

Where nothing flat is in view (around the curve), that axis runs on the IMU motion model and its std grows. Graph SLAM then corrects what drift results.

Dry run, full pipeline (`fly.py --estimator graphslam`). Horizontal RMSE in cm (max):

| run | before | robust odometry | + graph SLAM |
|---|---|---|---|
| curved, gyro perfect | crash | 20.4 (36.5) | 20.3 (36.6) |
| curved, gyro 0.1°/s, right-angle prior 2° | crash | 34.7 (73.9) | **26.1** (49.3) |
| curved, gyro 0.1°/s, no prior | crash | **still crashes** (lap 1, end of the curve) | |
| loop (flat walls), gyro 0.1°/s, prior 2° | 23.2 → 5.8 | 23.4 | **5.4** (8.5) |
| corridor, ToF only (unit test) | 0.5 | 2.3 (max 7.6) | |

![robust odometry + graph SLAM, curved world](images/curved_robust_odometry_gyro01_manhattan.png)

**Where it stands:**
- The curved world can now be flown. It completes with perfect attitude, and with gyro drift if the right-angle prior is on.
- There is no regression in the flat worlds.
- It is not yet good enough:
  - **Error is about 20–26 cm**, vs 5 cm with flat walls. Most of it builds up while no flat wall is in view (the curve, the island side), where the odometry is IMU-only.
  - **Without the right-angle prior, 0.1°/s of gyro drift still crashes** at the end of the first curve.
  - **The second-lap pillar section still wobbles** (about 30 cm of y).
  - **It is fragile.** With a 0.5 s pause at each waypoint (`tests/test_offline.py`,
    `test_curved_world`, marked as an expected failure), the drone spends about 15 s in
    the curve with no confirmed flat wall. The IMU-only prediction drifts about 1.5 m and
    the drone hits the wall. Option (a) can only *ignore* curved surfaces, so anything that
    makes the drone linger where nothing is flat breaks it.

Removing that IMU-only stretch is what option (b) is for: **scan-to-scan odometry**, which matches the horizontal ToF points of each frame to the last few frames (ICP). It doesn't care whether the surface is flat, so curves and pillars give odometry too.

### 5. Scan-to-scan odometry (option b): built, opt-in, not yet the default

`msqto_sim/scan_odometry.py`, switched on with `--scan-odom True` (`ToFEstimatorConfig.scan_odom`).

**How it works:**
- **Keyframe:** every 0.3 m of travel, the horizontal ToF points of the last 0.5 s become a small local map. Points are placed where the estimator thought the drone was, relative to its position now.
- **Normals:** each map point gets a short tangent line fitted to neighbours from **at least two different beams**. Two traps had to be avoided:
  - One beam's hits over several frames lie *along the beam*, so a line fitted to them points the wrong way.
  - At a room corner, a beam's hit slides along *with* the drone, which would claim "not moving".
- **Matching:** each frame is matched to the map with point-to-line ICP. It is translation only, since yaw comes from the IMU.
  - The result is "moved d since the keyframe", with covariance σ²(Σ n nᵀ)⁻¹.
  - A direction with no information is not reported, such as along a straight corridor.
- **Filter:** each axis Kalman filter keeps a **copy of its position at the keyframe** (stochastic cloning, a 4th state). So "moved d" is applied exactly as `position − keyframe position = d`, and wall fixes and scan matches never fight.

**Results** (dry run, horizontal RMSE in cm, max in brackets):

| test | wall estimator only | + scan odometry |
|---|---|---|
| ToF only, corridor (unit test) | 2.3 (7.6) | **1.0 (3.7)** |
| ToF only, loop world | 0.4 (3.2) | 0.6 (2.2) |
| ToF only, curved, 0.5 s pause at waypoints | crash (1.7 m) | **10.7 (24.3)**, now a unit test |
| ToF only, curved, no pause | 17.2 (34.3) | 18.8 (51.2) |
| graph SLAM, curved, gyro perfect | **20.3** | aborts (≈ 50 cm x error) |
| graph SLAM, curved, 0.1°/s + prior | **26.1** | aborts |
| graph SLAM, loop, 0.1°/s + prior | 5.4 | 5.2 |
| corridor with 3° heading error (unit test) | < 4 | 6.0 (fails the test) |

**It is not the default yet because of a self-reinforcing drag:**
- The map is placed using the filter's own estimate. After a stretch with few matches, the x velocity is a bit low, and the map inherits that error.
- The next matches then confirm it: measured displacements come out 3–4 cm short per 0.1 m.
- In the curved world with graph SLAM, that builds into about 50 cm of x error.
- Separately, a 3° heading error rotates every scan, and translation-only ICP turns that into a sideways pull.

**Why it is hard with this sensor:** with 4 × 4 zones, a frame gives only about 10 horizontal points (one per zone column, middle rows). A cylinder 1 m away is 2 points. The real VL53L5CX also has an 8 × 8 mode (15 Hz instead of 30), which gives twice the columns and four times the points per frame.

**Next steps for it:**
1. Place the keyframe map from a scan-only chain, not the fused estimate, to break the drag.
2. Estimate a small yaw correction in the ICP (or reject frames whose residual says the heading is off).
3. Test 8 × 8 zones (Gazebo model and `tof_model`), and ask whether the hardware can run 8 × 8.

### 6. Known limitation: phantom walls on cones (Gazebo, 30 Nov 2026)

**Status: not fixed.** The curved world is a stress test only; the real test uses flat walls, where graph SLAM gives 1.1 cm (perfect gyro) and 7.1 cm (0.1°/s gyro drift) in Gazebo.

**What happened.** Gazebo flight `flight_waypoints_20261130_222103` (`missions/curved.json`, graph SLAM) was fine for lap 1 and the start of lap 2 (1–15 cm). At 64 s the estimate jumped 17 cm south in 0.3 s. The drone steered north to "correct" it, drifted 1.1 m, and touched `island_cone`. It later got stuck against the north wall, about 1.9 m from where it thought it was. Graph SLAM did not help, because it builds on the same odometry: 147 cm RMSE against 144 cm for odometry alone.

**Cause.**
- On lap 2 the drone was about 5 cm further south than on lap 1. From there, the left sensor saw `island_cone` about 1.4 m away.
- In a single frame, its zones lined up within `learn_spread` (4 cm) across 0.75 m. That is longer than `confirm_len` (0.6 m), so the cone was **confirmed at once as a flat wall** at y ≈ 1.34.
- As the drone moved on, the cone's curve made that "wall" drift. Each frame's change was within the 4σ gate, so it pulled the estimate away step by step.
- Reproduced offline: a scripted pass 10 cm south of the lap-1 line gives the same −17 cm jump at x ≈ 1.65 m.

**Fix tried, not kept.** A wall first seen from more than 1 m away, on an axis another wall already pins, must keep a constant offset while the drone flies 0.3 m before it is used. Results:

| Test | Before | With the fix |
|---|---|---|
| Offline pass, 10 cm south | −17 cm | −2.2 cm |
| Flat loop, graph SLAM | 0.8 cm | 0.8 cm |
| Flat loop with gyro drift | 5.4 cm | 5.4 cm |
| Curved world, graph SLAM (dry run) | 5.2 cm | 780 cm (diverges) |

The current code also learns phantom walls on the island cones. In the curved east end there is no real flat wall, and those phantoms happen to land close enough to give y a usable fix. So the curved world's 5 cm dry-run result partly relies on them. Changing when they are confirmed changes how they form, and that run diverges.

**What a real fix needs.** Never learn walls on curved objects. Instead, use scan matching (section 5) wherever no flat wall is visible. That is a redesign of how odometry handles curves, not a parameter change.

**Also fixed from this flight:** the drone hovering blocked in front of an obstacle hit one map cell more than 840 times. That overflowed the SLAM occupancy grid and stopped the SLAM thread. The hit count is now capped (commit `bf3a1bb`).

## Why the median, not the mean (the "boundary layer" problem)

Each ToF sensor has a grid of zones. For each column we use only the middle rows, which look roughly horizontal. We keep **one** distance per column: the median of those rows (NanoSLAM's rule, `nanoslam/frames.py`, also used by graph SLAM).

The rows of one column do not all see the same thing:
- At an **edge** (the boundary between a pillar and the wall behind it, or a doorway), one zone sees the near object and its neighbour sees the far one.
- On a **cone** or a sloped surface, the upper and lower zones hit at different distances.
- Now and then a zone gives a **bad reading** (multipath, a hit on the floor).

| | what happens | result |
|---|---|---|
| Mean | 0.50 m and 1.40 m average to **0.95 m** | A point in mid-air where nothing exists: a ghost wall. One outlier moves the mean by (error ÷ number of zones). |
| Median | Picks one of the real readings | Ignores up to half the zones being wrong. The point always lies on a real surface. |

Mid-air ghost points break line extraction (a ghost line) and submap matching. For SLAM, a slightly noisier point on a real surface is far better than a smooth point on no surface.

The cost: for normal noise the median is a bit noisier than the mean (about 1.25× for many samples), which is negligible at 1 cm sensor noise.

With 4 × 4 zones there are only 2 middle rows. The "median" then takes the nearer of the two, which still never invents a point between them.
