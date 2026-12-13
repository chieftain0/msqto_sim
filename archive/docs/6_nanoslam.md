# 6. NanoSLAM in msqto (`msqto_sim/nanoslam`)

A Python port of **NanoSLAM** (Niculescu et al., IEEE IoT Journal 2023,
[ETH-PBL/NanoSLAM](https://github.com/ETH-PBL/NanoSLAM); paper summary in guide 5.3)
and how it was tested. NanoSLAM builds a 2D map and corrects the drone's drifting
position using the four horizontal ToF sensors, scans at corners and loop closures.

```bash
python3 tools/slam_sim.py                         # test flight, ~5 s, any computer
python3 -m unittest tests.test_nanoslam -v         # the offline checks
```

Contents: 6.1 what was ported, and what was not · 6.2 the package · 6.3 the test
flight · 6.4 results · 6.5 what the results mean · 6.6 settings · 6.7 next steps

![NanoSLAM test flight](images/nanoslam_loop.png)

*Two laps of `worlds/loop.sdf`. Left: grey = walls, black = true path, red = odometry
and the map it makes, blue dashed = NanoSLAM's path and its map. Right: position
error over time; each orange line is a loop closure.*

---

## 6.1 What was ported, and what was not

The NanoSLAM repository has two programs: one for the drone's STM32 (flight
logic, sensor reading, the scan / loop-closure decisions) and one for the GAP9
co-processor (ICP and the pose-graph optimisation).

| Part | Source | In msqto |
|---|---|---|
| 8×8 zones → points (middle rows, median per column, 0.8 m limit) | `stm32-app/src/scan.c` | `frames.py`, ported |
| Corner detector (Hough transform) | `corner_detector.c` | `corner.py`, ported |
| When to scan, when to try a loop closure (1.2 m, 0.6 m, 1 m rules), scan log | `main_app.c`, `scan_log.c` | `slam.py`, ported |
| Wall-following exploration | `exploration.c` | `explore.py`, ported |
| **ICP** | GAP9 `icp/icp.c` | `icp.py`, **written from the paper** |
| **Pose-graph optimisation** (Gauss-Newton, RCM ordering, sparse Cholesky) | GAP9 `slam/`, `point-cloud/` | `graph.py`, **written from the paper** |

**The GAP9 sources are not public.** The GAP9 Makefile lists `icp/icp.c`, `slam/*.c`
and `point-cloud/*.c`, but the repository only contains `main.c`. Its README says a
PC version "will soon" be released. So ICP and the graph optimiser follow the paper's
description (Sec. V) and `main.c`'s parameters (24 ICP iterations, 0.3 m pair
distance, 20 frames per scan, loop edges weighted 20× odometry).

**Licence.** The ported files come from GPL-3.0 code (ETH Zürich; scan.c and
exploration.c by Carl Friess), so `msqto_sim/nanoslam` is GPL-3.0 too. That only
matters if the code is distributed outside the project; keep the attribution
headers.

**Changes from the original** (all because our geometry is known exactly, or to make
it run in Python):
- Each point is projected along its zone's real ray, with the sensor's mounting
  offset, and through roll/pitch when given. The original assumes a level drone.
- Nearest neighbours in ICP use a grid instead of brute force: same pairs, faster.
- Any n×n zone layout works (our Gazebo model has 4×4).
- An optional check rejects ambiguous loop closures (`min_constraint`; see 6.5). It
  is off by default, as in NanoSLAM.

---

## 6.2 The package

```
msqto_sim/nanoslam/
  frames.py   FrameExtractor.points(zones)   one ToF frame -> <= 4 x n points (body frame)
  corner.py   corner_detected(points)        two walls at an angle in view?
  icp.py      icp(ref, cur)                  align two point sets -> (dx, dy, dyaw), rms
              constraint_ratio(points)       do the walls fix position in both directions?
  graph.py    PoseGraph                      poses + edges, optimize() (Gauss-Newton)
  slam.py     NanoSLAM, NanoSlamConfig       the whole pipeline (below)
  explore.py  Explorer                       wall following from the ToF distances
  se2.py      compose / inverse / between    2D pose maths
```

Using it from flight code (one call per frame, NanoSLAM's rate is 7.5 Hz):

```python
slam = NanoSLAM()
ev = slam.update(odom_pose, frames.points(zones))
if ev and ev['type'] == 'scan':           # corner, or back near an old scan
    # stop (for a loop closure: fly to ev['goto'] first), then:
    slam.start_scan()                     # and spin 45 deg and back, calling update()
pose = slam.pose()                        # corrected (x, y, yaw) for the controller
```

What happens inside `update()`, step by step:
1. **New pose.** The odometry step since the last frame becomes a graph edge (weight 1).
2. **Reference scan** if a corner is in view and the last scan is more than 1.2 m away.
   The flight code stops and spins 45° and back. The next 20 frames, placed using
   their pose estimates, form the scan (about 600 points: a full 360° view).
3. **Loop-closure scan** if a stored scan is less than 0.6 m away (by the current
   estimate) and the last scan is more than 1 m away. The drone flies to the old
   scan's position, stops and spins.
4. **ICP** aligns the new scan with the old one. If they fit (pairs RMS ≤ 5 cm, ≥ 50 %
   of points matched), the result becomes a loop edge with 20× the odometry weight.
5. **Gauss-Newton** (3 iterations) moves every pose so all edges fit as well as
   possible. Pose 0 is held fixed. The drone's current pose jumps to the corrected
   one, and the stored scan positions are updated.

---

## 6.3 The test flight (`tools/slam_sim.py`)

There is no Gazebo here: a simple drone flies in a world file, and the sensors are
ray-cast. That lets us run many flights in seconds and know the true position exactly.

- **World:** `worlds/loop.sdf`, a 1 m wide corridor around a 3×2 m block (14 m
  around), so the drone can come back to where it started. It is also a Gazebo world:
  `bash scripts/start_gazebo.sh loop`.
- **Flight:** NanoSLAM's wall following at 0.4 m/s for 150 s (about two laps), with
  stops and 45° spins whenever NanoSLAM asks for a scan.
- **Sensors:** the four horizontal VL53L5CX, **8×8 zones** (default), 1 cm noise,
  7.5 frames/s.
- **Odometry:** the stand-in for NanoSLAM's optical-flow deck, which we don't have:
  - velocity read 5 % too high forward and 3 % too low sideways, ±2 cm/s noise
  - yaw from a gyro with a 0.1 °/s bias
  - this gives 30–45 cm RMSE over the flight, about what the paper reports for its
    flow deck (33–46 cm).
- **Walls are solid:** if the drone touches one, the run reports a crash.
- **Output:** `logs/nanoslam_loop_<time>.csv` (method_world_time), and `_slam.png` if matplotlib is
  installed. The terminal table mirrors the paper's Table III.

---

## 6.4 Results

Each row is one 150 s flight (≈ 1135 frames, 9 scans). "Online" is what the
controller flew on at each moment; "final" is the whole path after the last
optimisation. The paper's real flights reported 10.7–15.4 cm for the path and
4.5–7.5 cm for the map, from 32.6–46 cm of odometry error.

| Setup (seed) | Loop closures accepted / tried | Odometry only | NanoSLAM online | NanoSLAM final | Map: odometry → NanoSLAM |
|---|---|---|---|---|---|
| 8×8, 0.8 m (1) | 5 / 5 | 35.9 cm | 18.8 cm | **13.6 cm** | 15.5 → **6.5 cm** |
| 8×8, 0.8 m (2) | 5 / 5 | 35.5 | 16.7 | **13.8** | 15.5 → **6.5** |
| 8×8, 0.8 m (3) | 5 / 5 | 43.8 | 27.8 | **24.1** | 19.1 → **11.7** |
| 8×8, 0.8 m (4) | 3 / 5 | 38.8 | 28.9 | **27.3** | 17.2 → **13.7** |
| 8×8, 0.8 m (5) | 5 / 5 | 36.1 | 18.1 | **13.6** | 16.0 → **7.0** |
| 8×8, **1.5 m** (1–3) | 4–5 / 4–5 | 29–36 | 21–25 | **12–15** | 13–16 → **6–8** |
| **4×4**, 0.8 m (1–3) | 2–5 / 3–5 | 35–42 | 28–48 | 26–51 | 13–18 → 12–24 |
| gyro bias **0.3 °/s** (1) | 4 / 5 | 101.6 | 60.7 | 57.3 | 26.9 → 24.5 |

Gyro bias 0.05 °/s (odometry 20–29 cm) gave 11–13.5 cm final and 5–7 cm map.
Position error is RMSE; the max errors are in the terminal output.

---

## 6.5 What the results mean

1. **It works, and the numbers match the paper.** With 8×8 zones and flow-deck-quality
   odometry, NanoSLAM cut the path error by about 40–60 % and the map error by about
   half, landing in the paper's range. Each loop closure removes the drift built up
   since the last one (the orange lines on the plot).
2. **8×8 zones are needed; 4×4 is not enough.** With 4×4 (16 points per frame) the
   scans are too sparse: ICP matches are weaker, some are wrong, and in one run the
   result was **worse** than odometry alone. Our Gazebo model uses 4×4
   (`models/params.json`). **To use NanoSLAM in Gazebo, set `zones_per_side` to 8.**
   The real VL53L5CX supports 8×8 at 15 Hz.
3. **Odometry quality decides whether it works at all.** NanoSLAM needs the estimate
   to be within about 0.3–0.6 m when the drone returns to a scan. Otherwise the
   "return to the stored scan" goes to the wrong place and ICP can't recover. With a
   0.3 °/s gyro bias (odometry ≈ 1 m off after one lap):
   - the first loop closure matched **the wrong place**: a corridor-only scan slid
     0.75 m along the corridor
   - with the `min_constraint` check on, that match is rejected, but then nothing
     corrects the drift, and the drone hit a wall while flying back to the stored scan.

   This is guide 5's point again: **all the papers rely on optical flow**. Our
   odometry must be at least that good: the guide-4 wall estimator, or adding a flow
   sensor.
4. **Corridors are the weak spot,** as expected. A scan that sees only two parallel
   walls fixes nothing along the corridor. `constraint_ratio` measures this (0 = only
   parallel walls, ~0.3–0.9 at corners); `--slam-min-constraint 0.1` rejects such
   matches.
5. **A longer range limit helps.** With 1.5 m instead of 0.8 m, scans see more walls,
   which gives a slightly better and more consistent result. The 0.8 m limit is the
   original's choice for the real sensor's accuracy; Gazebo's sensor has no such
   limit, but the real one gets worse beyond ~1 m (paper: ~5 % range error).

**What this test does NOT show:** real flight dynamics (the drone here is
kinematic and level), Betaflight, Gazebo's rendering of the sensors, or real sensor
errors (reflective or dark surfaces, multipath). Those come with the Gazebo test (6.7).

---

## 6.6 Settings

Every `NanoSlamConfig` field is a `--slam-...` option of `tools/slam_sim.py`;
`--help` lists them all. The ones that matter most:

| Setting | Default | Meaning |
|---|---|---|
| `scan_frames` | 20 | frames per scan (the 45° spin and back) |
| `corner_scan_spacing` | 1.2 m | min distance between reference scans |
| `loop_radius` / `loop_scan_spacing` | 0.6 / 1.0 m | when to try a loop closure |
| `icp_max_dist` | 0.3 m | ICP ignores pairs further apart: the largest error it can fix |
| `icp_max_rms`, `icp_min_matched` | 5 cm, 50 % | when a match is accepted (our choice; the original's error threshold is not documented) |
| `loop_weight` | 20 | loop edges vs odometry edges |
| `min_constraint` | 0 (off) | reject corridor-only matches (msqto addition) |

Test-flight options: `--zones 4|8`, `--max-range`, `--duration`, `--speed`,
`--odom-scale-x/-y`, `--vel-noise`, `--gyro-bias-dps`, `--gyro-noise-dps`,
`--tof-noise`, `--seed`, `--no-slam`, `--world`.

---

## 6.7 Next steps

(Guide 7 compares NanoSLAM with graph SLAM for sparse sensing on the same flights; graph
SLAM came out ahead, and works with 4×4 zones.)

1. **Gazebo:**
   - set `zones_per_side: 8` (and rebuild the model)
   - add `--estimator nanoslam` to `fly.py`: odometry from the guide-4 ToF estimator
     or `--noisy` truth, scans as yaw spins in `Flight`
   - fly `worlds/loop.sdf` and compare with these numbers.
2. **Odometry without optical flow:** test NanoSLAM on top of our guide-4 estimator.
   It has no yaw drift in walled areas, which was the main problem in 6.5.3.
3. **Ask the professor about an optical-flow sensor** (PMW3901). It makes NanoSLAM's
   assumptions hold directly.
4. **Graph size:** our optimiser keeps every pose (about 1100 after 150 s, solved in
   well under a second). NanoSLAM's hierarchical, sparse-graph trick is only needed
   for much longer flights or for a microcontroller.
