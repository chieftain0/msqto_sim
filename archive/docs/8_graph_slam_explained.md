# 8. Graph SLAM in detail, and flying it in Gazebo

This guide explains how graph SLAM for sparse sensing works, with numbers you can
check by hand. It then shows how our implementation is built, how it is wired into
`fly.py`, and how to fly it in Gazebo. Guide 7 compares it with NanoSLAM; this guide
is about how it works.

**Our setup, and the constraint behind every design choice here:** the drone has
**six ToF sensors and an IMU, and nothing else**. There is no optical flow, no camera
and no GPS, and it only flies **indoors**, near walls. So:

- **Odometry** (how the drone moved since the last moment) comes from the guide-4
  ToF + IMU wall estimator.
- **Graph SLAM** corrects that odometry using the shape of the walls (straight, and
  at right angles to each other) and by recognising places it has seen before.

```bash
# Gazebo (Ubuntu machine), after scripts/start_betaflight.sh
bash scripts/start_gazebo.sh loop
/usr/bin/python3 fly.py waypoints missions/loop.json --estimator graphslam --gslam-manhattan-deg 2
python3 tools/plot_slam.py logs/flight_waypoints_<time>.csv

# Same flight without Gazebo (any computer, ~20 s)
python3 tools/dry_run.py waypoints missions/loop.json --estimator graphslam --world worlds/loop.sdf --gslam-manhattan-deg 2
```

Contents:
8.1 the problem in one picture · 8.2 graph SLAM in five ideas · 8.3 from ToF zones to
points · 8.4 wall lines · 8.5 the landmark graph (frontend) · 8.6 the right-angle
(Manhattan) prior · 8.7 submaps and loop closure (backend) · 8.8 the pose graph and
DCS · 8.9 how the pieces fit together each frame · 8.10 our code, file by file ·
8.11 in fly.py and Gazebo · 8.12 results · 8.13 limits and what to watch for ·
8.14 settings

---

## 8.1 The problem in one picture

```
 true path          what odometry thinks             what graph SLAM keeps
 ┌──────────┐       ┌──────────┐                     ┌──────────┐
 │          │        \          \                    │          │
 │  ring    │         \  ring    \   heading drift    │  ring    │   walls straight,
 │ corridor │          \corridor  \  bends the path   │ corridor │   corners at 90°,
 └──────────┘           └──────────┘                 └──────────┘   same place = same place
```

Odometry is good over a second, bad over a minute. Small errors in heading pile up,
because a 1° heading error turns every metre flown into 1.7 cm of sideways error, and
that keeps growing. Graph SLAM's job is to stop that build-up with three facts about
indoor spaces:
1. **A wall is straight and stays where it is.** If the drone sees the same wall from
   two places, those two poses must agree about where it is.
2. **Indoor walls meet at right angles** (optional, 8.6). A wall's direction then
   gives the absolute heading.
3. **Coming back to a known place** (loop closure). The map seen now must line up
   with the map seen earlier.

---

## 8.2 Graph SLAM in five ideas

1. **Poses are unknowns.** The drone's pose `(x, y, θ)` at a number of moments
   (keyframes) is what we want to find.
2. **Measurements are links ("edges") between unknowns.** "From keyframe 4 to
   keyframe 5 I moved 0.5 m forward" is an edge. So is "keyframe 5 sees wall 2 at
   0.4 m, straight to the left".
3. **Every edge has an uncertainty**, written as its *information* = 1 / variance. A
   precise measurement has large information and pulls hard; a vague one pulls gently.
4. **The best estimate is the one that disagrees least with all edges**, weighted by
   their information:
   `minimise  Σ  errorᵀ · information · error`.
   This is weighted least squares. The quantity is called χ² ("chi-squared").
5. **Gauss-Newton solves it.** Linearise every edge around the current guess, solve
   one big linear system `H · Δx = −b` for the correction of *all* unknowns at once,
   apply it, and repeat until nothing moves. Because each edge only touches 2
   unknowns, H is mostly zeros, which keeps this fast.

A one-line example. Odometry says keyframe 1 is at x = 0.50 m (σ = 5 cm, so
information 400). A wall at x = 2.00 m is measured at 1.46 m ahead (σ = 0.5 cm,
information 40 000), which suggests x = 0.54 m. Least squares gives

```
x = (400 · 0.50 + 40000 · 0.54) / (400 + 40000) = 0.5396 m
```

The precise wall measurement wins, but odometry still counts. Every step below is
this idea in more dimensions.

---

## 8.3 From ToF zones to points (`nanoslam/frames.py`, shared)

Only the **four horizontal sensors** (front, back, left, right) are used for SLAM.
The up and down sensors give height (guide 4), not the 2D map.

For each sensor, and for each column of zones:
1. Take the **middle rows** only. In 4×4 that's rows 1–2: the top and bottom rows look
   at the ceiling and floor.
2. Turn each zone into a 3D point using the drone's roll and pitch and the zone's
   ray direction (the same maths as guide 4.3), and keep its horizontal (x, y).
3. Keep the zone with the **median** horizontal distance in that column.
4. Drop points further than `slam_max_range` (1.5 m in fly.py).

Worked example (guide 4.3's zone 5 of the left sensor, drone level): range 0.405 m,
ray direction (0.129, 0.983, −0.131). The horizontal point is offset + r · (dx, dy) =
(0 + 0.405 · 0.129, 0.022 + 0.405 · 0.983) = **(0.052, 0.420)** in the body frame:
5 cm ahead and 42 cm to the left.

One frame gives **at most 4 sensors × 4 columns = 16 points** (32 with 8×8). That is
far too few to recognise anything, which is why everything below combines many frames.

---

## 8.4 Wall lines (`sparse_gslam/lines.py`)

**Multiscan.** At every keyframe, the points of the last 15 frames (2 s at 7.5 Hz) are
placed in the keyframe's own frame using odometry. Over 2 s odometry is good to a
few mm, so the multiscan is a sharp, dense picture of the walls around the drone:
up to 240 points with 4×4.

**Fitting lines** (sequential RANSAC):
1. Try 60 random pairs of points. For each pair, count the points within 4 cm of the
   line through them, and keep the best line.
2. Refit that line to all its points by least squares, cut it where there's a gap
   > 0.3 m, and keep each piece with ≥ 10 points and ≥ 0.5 m length.
3. Remove those points and repeat until no line has enough points.

**Polar form.** A line is stored as `(ρ, α)`: the points p with p · (cos α, sin α) = ρ.
ρ is the distance from the origin to the line and α is the direction of its normal.
For the wall y = 0.5 m: ρ = 0.5, α = 90°.

**How sure is each line?** From the fit (σ = 3 cm per point, or the actual scatter if
larger). For n points spread over length L:

```
var(α) ≈ σ² / Σ t²      (t = position along the line;  Σ t² ≈ n L² / 12)
var(ρ) ≈ σ² / n  +  t̄² var(α)      (t̄ = where the centre of the points is along the line)
```

Example: 40 points along 1 m with σ = 3 cm gives Σ t² = 3.3 m², so σ_α = 0.94° and
σ_ρ ≈ 5 mm at the centre. That is **ten times more precise than odometry over the same
step** (σ = 5 cm per 0.5 m, see 8.5), which is why walls can correct odometry.

---

## 8.5 The landmark graph: the frontend (`sparse_gslam/landmarks.py`)

**Unknowns:** keyframe poses `(x, y, θ)` and wall lines `(ρ, α)` in the world.

**Keyframes** are added every 0.5 m or 30° of turn.

**Odometry edges.** The motion between keyframes, with an uncertainty that grows with
the motion (first-order propagation through every small step, paper eq. 13–14). Per
step of length d, turning Δθ:

```
σ_x = σ_y = 0.1 · d          σ_θ = 0.1 · |Δθ| + 0.03 rad/m · d
```

So for a 0.5 m straight step: σ_xy = 5 cm, σ_θ = 0.86°. These are deliberately
pessimistic, so the walls win.

**Line edges.** Keyframe k saw line j at `(ρ_k, α_k)` in its own frame. The current
estimates predict what it *should* have seen:

```
α_pred = α − θ
ρ_pred = ρ − (x cos α + y sin α)
error  = (ρ_k − ρ_pred,  α_k − α_pred)
```

Worked example: the wall is y = 0.5 (ρ = 0.5, α = 90°), and the estimate says the drone
is at (2.00, 0.15) with heading 2°. Predicted: α_pred = 88°, ρ_pred = 0.5 − 0.15 =
0.35 m. The multiscan measured ρ_k = 0.40, α_k = 90° (the drone is really at y = 0.10,
heading 0°). Error = (+5 cm, +2°). Gauss-Newton moves y towards 0.10 and the heading
towards 0°, and moves the line a little too, weighted by all the information involved.

**Association** (is this the same wall as one I know?). A new segment belongs to a known
line if both its endpoints are within 0.3 m in total of that line (paper eq. 5) and it
overlaps the line's known extent (eq. 8, with 0.5 m of slack). Otherwise it's a new
line. Lines not seen for 10 m of travel are no longer matched; going round a loop is
the backend's job.

**Optimise.** After each keyframe, Gauss-Newton runs over the newest 12 keyframes and
every line they see. Older keyframes stay fixed but still hold their lines in place.

**χ² check (consistency).** If associations are right, χ² should look like random noise
with `dof` = total edge dimensions. For dof = 45, the 99 % threshold is about 70. If
χ² is larger, an association was wrong: this keyframe's line edges are thrown away and
the previous estimate is restored. That's how one wrong wall match doesn't bend the map.

---

## 8.6 The right-angle (Manhattan) prior: our addition (`--gslam-manhattan-deg 2`)

Lines fix the drone's heading **relative to walls it has seen**. When the drone turns a
corner and meets a new wall, that wall's direction is first measured with the drone's
current, slightly drifted heading. So heading error can still build up wall after wall
(the test in `tests/test_sparse_gslam.py` gives 18° after 20 m).

Indoors, walls are almost always at 0°, 90°, 180° or 270°. The prior adds one tiny
edge per line: "this line's direction is the nearest multiple of 90°", with
σ = 2°. It only applies to lines within 15° of a multiple of 90°. A wall at 45° or a
curved wall is simply left alone.

Example: a new line comes out at α = 91.5°. The prior error is 1.5° with σ = 2°, so it
pulls gently. But every line, at every keyframe, pulls the same way, so the heading
can no longer drift away. **It turns the walls into a compass.** The same idea is used
in SoMaSLAM (guide 5.8), the follow-up to this paper.

**Requirement:** start the drone roughly aligned with the walls (within 15°), because
the prior defines "0°" as the direction of the walls in the start frame.

---

## 8.7 Submaps and loop closure: the backend (`sparse_gslam/submaps.py`)

**Submaps.** Every 3 m of path, the points of those keyframes are put into an occupancy
grid of 10 cm cells, in the frame of the middle keyframe. A cell hit h times has
occupancy `1 − 1/(1 + (0.7/0.3)^h)`: 0.70 after 1 hit, 0.84 after 2, 0.93 after 3.
Cells never hit count as 0.1.

**Loop-closure search** (every 2nd keyframe). The query is the last 3 m of points,
anchored at its middle keyframe. It's compared with every stored submap within 3 m,
except the newest ~6 m of path, which are just where the drone has been. For each
submap, the search tries:

```
shifts:     −0.6 … +0.6 m in x and y, 10 cm steps
rotations:  −12 … +12°, 2° steps
score     = mean occupancy under the query points
```

**The approximate-match trick** (paper eq. 22). Before scoring, each cell is replaced by
the **max of its 3×3 neighbourhood**. A point 4 cm off the wall then falls in a
neighbouring cell. Without the trick it would score 0.1; with it, 0.93. Sparse, noisy
points often land "next to" the wall, so this makes right and wrong matches far easier
to tell apart.

**Refine.** The max filter makes neighbouring poses tie, so the best grid pose is only
good to about 10 cm. ICP against the submap's actual points refines it to about 1 cm.

**Accept** if the score is ≥ 0.7.

---

## 8.8 The pose graph and DCS (`nanoslam/graph.py`, shared)

When a loop closure is accepted:
1. **State copying** (paper eq. 20). The landmark graph's keyframes since the last loop
   closure are copied into the pose graph. Each odometry edge becomes the relative pose
   the *landmark graph* found (already wall-corrected), with the odometry's information.
2. The **loop edge** "keyframe m is at z in the submap's frame" is added, with σ = 5 cm
   and 2°.
3. **Gauss-Newton** (up to 20 iterations) bends the whole chain to fit, using the
   sparse solver from guide 6: RCM ordering plus skyline Cholesky.
4. **DCS (Dynamic Covariance Scaling)** protects against a wrong loop closure. Each
   loop edge's information is scaled by s², with
   ```
   s = min(1,  2φ / (φ + χ²_edge))         φ = 1
   ```
   A good edge (χ² = 0.5) gets s = 1, full weight. A wrong one that disagrees badly
   (χ² = 50) gets s = 0.039, weight 0.0015: it's effectively ignored instead of tearing
   the map apart.
5. **Prune.** The landmark graph freezes everything so far, and from now on the
   correction is `T = pose-graph pose ∘ (landmark-graph pose)⁻¹`.

---

## 8.9 How the pieces fit together each frame

```
            ToF frames (30 Hz)        IMU attitude
                   │                       │
                   ▼                       ▼
      guide-4 wall estimator  ──►  odometry pose (x, y, θ), height, velocity
                   │
      every 1/7.5 s: 16 points ──► SLAM thread (background)
                   │                 ├─ add frame; every 0.5 m: keyframe
                   │                 │     ├─ multiscan → wall lines → landmark graph → χ² check
                   │                 │     ├─ new submap every 3 m
                   │                 │     └─ every 2nd keyframe: loop-closure search → pose graph
                   │                 └─ publishes T = (SLAM pose) ∘ (odometry pose)⁻¹
                   ▼
   controller (50 Hz):  position = T ∘ odometry pose,  velocity rotated by T,
                        height + attitude straight from the estimator
```

Why a thread: a loop-closure search can take a few hundred ms in Python, and the
controller must get a position every 20 ms. The controller always uses the latest T
with the newest odometry, so it never waits.

---

## 8.10 Our code, file by file

| File | What it does |
|---|---|
| `msqto_sim/nanoslam/frames.py` | ToF zones → horizontal points (8.3) |
| `msqto_sim/nanoslam/graph.py` | pose graph: Gauss-Newton, RCM, skyline Cholesky, DCS (8.8) |
| `msqto_sim/nanoslam/icp.py` | ICP, used to refine loop closures (8.7) |
| `msqto_sim/sparse_gslam/lines.py` | wall lines: RANSAC, least-squares fit, covariance (8.4) |
| `msqto_sim/sparse_gslam/landmarks.py` | landmark graph, odometry covariance, association, χ² check, Manhattan prior (8.5, 8.6) |
| `msqto_sim/sparse_gslam/submaps.py` | occupancy submaps, approximate-match search (8.7) |
| `msqto_sim/sparse_gslam/slam.py` | `SparseGraphSLAM`: keyframes, multiscans, submaps, loop closure, state copying (8.9) |
| `msqto_sim/slam_estimate.py` | `GraphSlamSource`: the state source for fly.py, with the thread, T and logging (8.11) |
| `tools/plot_slam.py` | error vs truth and a top-view plot of a graph SLAM flight |
| `tools/slam_sim.py` | the offline SLAM test flights and comparisons of guide 7 |
| `tests/test_sparse_gslam.py` | line extraction, wall correction, Manhattan prior, submap matching, end-to-end, fly.py source |

---

## 8.11 In fly.py and Gazebo

`fly.py --estimator graphslam` builds the guide-4 `ToFEstimator` (odometry), wraps it in
`GraphSlamSource`, and flies on the corrected position. Nothing else in the flight code
changes.

**World and mission:** `worlds/loop.sdf` is a 1 m corridor around a 3×2 m block.
`missions/loop.json` flies two laps of the centre line at 0.8 m, starting at the start
pad (0, 0).

**In Gazebo** (Ubuntu machine):
```bash
bash scripts/start_betaflight.sh                      # terminal 1
bash scripts/start_gazebo.sh loop                     # terminal 2
/usr/bin/python3 fly.py waypoints missions/loop.json --estimator graphslam --gslam-manhattan-deg 2
python3 tools/plot_slam.py logs/flight_waypoints_<time>.csv
```

**Imitating a real gyro.** Gazebo's attitude is perfect; a real IMU's yaw drifts. To
see what SLAM does about that, add an artificial drift to the odometry SLAM uses (and
the drone flies on):
```bash
... --estimator graphslam --gslam-manhattan-deg 2 --gyro-bias-dps 0.1
```
`--odom-scale 0.05` also adds a 5 % distance error, but our ToF odometry measures
distance directly, so that error is not realistic for it.

**What a run writes:**
- `logs/flight_waypoints_<time>.csv`: the usual flight log, plus `odom_x/odom_y/odom_yaw`
  (the uncorrected odometry), `slam_kf`, `slam_lines`, `slam_loops` and `slam_lag`
  (frames waiting for the SLAM thread; should stay near 0)
- `..._slam.csv`: every SLAM frame's final corrected pose
- `..._slam_map.csv`: the map points
- `tools/plot_slam.py` prints the odometry and SLAM error against truth and the map
  error, and writes `..._slamplot.png`.

**Things to check in the first Gazebo run:**
- `slam_lag` stays small (< 5). If it grows, the SLAM thread can't keep up: try
  `--slam-rate-hz 5` or `--gslam-match-every 4`.
- "max waypoint error" is a few cm, and `plot_slam.py` shows the SLAM path on the truth.
- `slam_lines` grows to about 10–20 and `slam_loops` to ≥ 4 over two laps.

---

## 8.12 Results (dry run through fly.py; Gazebo still to do)

`tools/dry_run.py` runs exactly the fly.py code above against a simple simulated drone
and ray-cast 4×4 ToF sensors (no Betaflight, no Gazebo). Two laps of
`missions/loop.json`, ~100 s. Horizontal error against truth, RMSE / max in cm:

| Odometry test error | Odometry (guide 4) | Graph SLAM | Graph SLAM + Manhattan | Mission |
|---|---|---|---|---|
| none (perfect simulated attitude) | **0.5** / 2.3 | 1.4 / 3.1 | 1.2 / 2.4 | completes |
| gyro 0.1 °/s | 23.2 / 43 | 8.0 / 12 | **5.8 / 8.8** | completes |
| gyro 0.3 °/s | 60–69 / 88–125 | 36.1 / 51 (**stopped by a wall**) | **17.6 / 27** | only with Manhattan |
| gyro 0.5 °/s | 90 / 130 | | 36.4 / 49 (stopped by a wall) | fails |
| gyro 0.1 °/s + 5 % scale | 24.4 / 43 | 12.9 / 21 | 12.8 / 21 | completes |

![Dry run, gyro 0.1 deg/s, Manhattan](images/graphslam_gazebo_path_gyro01.png)

*Gyro drift 0.1 °/s, with the Manhattan prior: odometry (red) drifts to 43 cm, while
graph SLAM (blue dashed, what the drone flew on) stays within 9 cm of the truth (black).*

What this says:
1. **With perfect attitude, our ToF odometry is already excellent in this world**
   (0.5 cm), and SLAM adds about 1 cm of noise. The guide-4 estimator already "maps"
   axis-aligned walls, so in Gazebo, with Gazebo's perfect attitude, expect SLAM to
   change little.
2. **SLAM matters once the yaw drifts,** which a real IMU's does (Betaflight has no
   magnetometer). At 0.1 °/s it cuts the error by 65–75 %. At 0.3 °/s the drone only
   finishes the mission **with** SLAM + Manhattan.
3. **The Manhattan prior is the most valuable single setting for indoor flight:** it
   turns walls into a heading reference. Use `--gslam-manhattan-deg 2` unless the
   building has many non-square walls.
4. **The limit is around 0.3–0.5 °/s of gyro drift.** Beyond that, the heading goes
   wrong faster than new walls can correct it. Measure the real drone's yaw drift
   (hover 60 s, compare the start and end heading) to know which side of that you're on.

---

## 8.13 Limits and what to watch for

- **Walls in range.** With max range 1.5 m (and 4 m sensors), the drone must stay
  within ~1.5 m of walls on at least two sides. That's fine in corridors and rooms,
  not in a hall.
- **Long featureless corridors.** Walls fix the sideways position and the heading, but
  not the position *along* the corridor. That comes from the end walls, the guide-4
  estimator and loop closures.
- **Clutter.** Furniture, people and glass make short or false lines. The χ² check and
  DCS limit the damage, but they don't remove it.
- **The 2D map.** Only the four horizontal sensors are used. Height and tilt come from
  the guide-4 estimator, which is fine for flat floors.
- **Compute.** Python, on a companion computer or offboard. The dry run took about
  20 s of CPU for 100 s of flight.

---

## 8.14 Settings

Source options (`fly.py`):

| Option | Default | Meaning |
|---|---|---|
| `--slam-rate-hz` | 7.5 | frames per second fed to SLAM |
| `--slam-max-range` | 1.5 m | horizontal points used up to this range |
| `--gyro-bias-dps` | 0 | test only: yaw drift added to the odometry |
| `--odom-scale` | 0 | test only: distance error added to the odometry |

Algorithm options: every `GraphSlamConfig` field as `--gslam-...` (guide 7.6 lists
them). The ones you're most likely to touch:

| Option | Default | Meaning |
|---|---|---|
| `--gslam-manhattan-deg` | 0 (off) | **2 recommended indoors**: walls at multiples of 90° |
| `--gslam-manhattan-tol-deg` | 15 | lines further from 0/90/180/270° are left alone |
| `--gslam-odom-std-t`, `--gslam-odom-std-rt` | 0.1, 0.03 | how little odometry is trusted |
| `--gslam-min-score` | 0.7 | loop closure acceptance (2 = loop closure off) |
| `--gslam-match-every` | 2 | keyframes between loop-closure searches (raise if `slam_lag` grows) |
