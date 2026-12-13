# 7. Graph SLAM for sparse sensing, and how it compares with NanoSLAM

A Python port of **"Efficient 2D Graph SLAM for Sparse Sensing"** (Zhou, Hu, Liu,
Khan, IROS 2022; [shiftlab-nanodrone/sparse-gslam](https://github.com/shiftlab-nanodrone/sparse-gslam),
MIT licence; guide 5.8). It was flown on the same simulated flights as NanoSLAM
(guide 6).

```bash
python3 tools/slam_sim.py --method graphslam       # one flight, ~30-50 s to compute
python3 tools/slam_sim.py --compare --seeds 5      # both methods, same flights, ~3 min
python3 -m unittest tests.test_sparse_gslam -v
```

Contents: 7.1 the idea · 7.2 how it works, step by step · 7.3 what was ported, and
what changed · 7.4 results · 7.5 which one is better · 7.6 settings

![Graph SLAM test flight](images/graphslam_loop.png)

*Graph SLAM, seed 1: same world, odometry errors and colours as guide 6. No stops; the
orange lines on the right are loop closures.*

---

## 7.1 The idea, compared with NanoSLAM

Both are **graph SLAM**: the path is a chain of poses, the links get corrected, and an
optimiser bends the chain. They differ in **where the corrections come from**:

| | NanoSLAM (guide 6) | Graph SLAM for sparse sensing |
|---|---|---|
| Between loop closures | odometry only | **wall lines** correct the odometry all the time |
| Loop closure | stop at a corner, spin 45°, ICP of two scans | match the last few metres against stored **submaps**, while flying |
| Flight | must stop and spin (9 times per 150 s) | **never stops** |
| Bad matches | accepted if ICP fits | **robust kernel (DCS)**, plus a χ² test on line matches |
| Compute (our Python) | ~5 s per 150 s flight | ~30–50 s per 150 s flight |
| Runs on a microcontroller? | yes, that was its goal (GAP9) | written for a PC (needs a companion computer or offboard) |

---

## 7.2 How it works, step by step

**Frontend: the landmark graph (`landmarks.py`, `lines.py`)**
1. **Keyframes.** A new keyframe is added every 0.5 m of travel or 30° of turn. The
   odometry between keyframes becomes a link, with an uncertainty that grows with
   distance and turning (first-order error propagation).
2. **Multiscan.** At each keyframe, the points of the last 15 frames (~2 s) are placed
   in the keyframe's frame using odometry. One frame has ≤ 32 points; the multiscan
   has a few hundred, enough to see the shape of the walls.
3. **Wall lines.** Straight wall segments are fitted to the multiscan: a segment needs
   ≥ 10 points within 4 cm of a line and ≥ 0.5 m length. Each line comes with its
   uncertainty.
4. **Association.** Is this the same wall as one already known? Yes if the segment's
   ends are within 0.3 m (summed) of a known line and overlap it. Otherwise it becomes
   a new line. Each match is a link: "keyframe k sees line j at (distance, angle)".
5. **Optimise** the newest 12 keyframes and the lines they see together. A wall must
   be straight and in one place for every keyframe that sees it, so heading drift and
   sideways drift are pulled out **continuously**.
6. **χ² check.** If the result fits the links much worse than the noise allows (99 %
   chi-squared test), one of the new associations was wrong: this keyframe's line
   links are dropped and the previous estimate is restored.

**Backend: the pose graph (`slam.py`, `submaps.py`)**

7. **Submaps.** Every 3 m of path, the keyframes' points become a 10 cm occupancy grid
   anchored at the middle keyframe.
8. **Loop-closure search** (every 2nd keyframe):
   - The last 3 m of points (the query) are matched against every stored submap
     within 3 m, except the newest ~6 m, which are its own recent past.
   - The search tries shifts within ±0.6 m and rotations within ±12°.
   - Each pose is scored by the mean occupancy under the points, after a **3×3 max
     filter** (the paper's "approximate match": a point a few cm off still counts).
   - The best match is then refined with ICP against the submap's points.
9. **Accept** if the score is ≥ 0.7. Then:
   - copy the landmark graph's corrected keyframes into the pose graph
   - add the loop link with the **DCS robust kernel**, which shrinks the weight of a
     link that disagrees with everything else
   - optimise for up to 20 Gauss-Newton iterations.
10. **Prune.** Keyframes up to now are frozen in the landmark graph, and the current
    pose = pose-graph correction ∘ landmark-graph pose ∘ odometry since the last keyframe.

---

## 7.3 What was ported, and what changed

The original needs ROS 1, Google Cartographer, g2o and Ceres, so it can't run here as
is. The algorithm and its parameters were ported. Differences:

| Part | Original | Here | Why |
|---|---|---|---|
| Line extraction | split-and-merge | sequential RANSAC + least-squares fit | our points come from 4 sensors and many frames, not one sweeping scan in order |
| Landmark graph | whole graph in g2o, pruned at loop closures | sliding window of 12 keyframes + pruning | keeps the pure-Python solve small |
| Odometry uncertainty | grows with forward motion (ground robot) | grows with distance in any direction | a drone moves sideways too |
| Loop search | branch-and-bound, ±5 m, ±57° | grid search, ±0.6 m, ±12° | speed in Python; our drift is well under 0.6 m |
| Match refinement | Ceres on a 5 cm grid | ICP against the submap points | same purpose, no Ceres |
| Loop-edge uncertainty | Gaussian fitted to the score around the match | fixed 5 cm / 2° | simpler |
| Submap length / skipped submaps | 6 m / 3 | 3 m / 4 (~6 m of path) | our loop is only 14 m long |
| Line association threshold ε | 0.5 m | 0.3 m | our corridors are 1 m wide |

---

## 7.4 Results

Same simulator as guide 6 (`worlds/loop.sdf`, 150 s, wall following at 0.4 m/s,
four 8×8 ToF sensors, 0.8 m range, odometry with 5 %/3 % scale error and a
0.1 °/s gyro bias unless stated). Same seeds = same sensor and odometry noise.
Errors are RMSE against the true path. "Online" is what the controller flew on;
"final" is after the last optimisation.

**Default setup, 5 seeds**

| Seed | Method | Loop closures (accepted / tried) | Stops | Odometry | Online | Final | Map: odometry → SLAM |
|---|---|---|---|---|---|---|---|
| 1 | NanoSLAM | 5 / 5 | 9 | 35.9 | 18.8 | 13.6 | 15.5 → 6.5 |
| 1 | Graph SLAM | 10 / 20 | 0 | 34.5 | **13.5** | **12.9** | 13.8 → **6.1** |
| 2 | NanoSLAM | 5 / 5 | 9 | 35.5 | 16.7 | **13.8** | 15.5 → **6.5** |
| 2 | Graph SLAM | 10 / 20 | 0 | 34.9 | **14.1** | 13.9 | 14.2 → 6.7 |
| 3 | NanoSLAM | 5 / 5 | 9 | 43.8 | 27.8 | 24.1 | 19.1 → 11.7 |
| 3 | Graph SLAM | 10 / 20 | 0 | 40.5 | **20.0** | **18.3** | 17.4 → **10.0** |
| 4 | NanoSLAM | 3 / 5 | 9 | 38.8 | 28.9 | 27.3 | 17.2 → 13.7 |
| 4 | Graph SLAM | 10 / 20 | 0 | 38.4 | **17.1** | **16.8** | 16.3 → **8.5** |
| 5 | NanoSLAM | 5 / 5 | 9 | 36.1 | 18.1 | **13.6** | 16.0 → 7.0 |
| 5 | Graph SLAM | 10 / 20 | 0 | 32.9 | **14.4** | 13.8 | 13.8 → **6.9** |
| **mean** | NanoSLAM | | 9 | 38.0 | 22.1 | 18.5 | 16.7 → 9.1 |
| **mean** | **Graph SLAM** | | **0** | 36.2 | **15.8** | **15.1** | 15.1 → **7.6** |

(cm. The odometry columns differ slightly between methods because the flights differ:
NanoSLAM stops to spin, graph SLAM keeps flying.)

**Harder and easier cases (3 seeds each, means)**

| Case | NanoSLAM online / final / map | Graph SLAM online / final / map | Odometry |
|---|---|---|---|
| **4×4 zones** (our Gazebo model) | 36.5 / 37.5 / 18.7, **1 crash** | **15.5 / 14.4 / 7.4**, 0 crashes | 37 |
| Gyro bias 0.3 °/s (bad odometry) | 65.7 / 64.2 / 25.8 | **57.0 / 56.7 / 21.5** | 102–105 |
| Range 1.5 m instead of 0.8 m | 22.2 / 13.3 / 6.8 | **10.6 / 10.2 / 4.8** | 33–37 |

**Graph SLAM without loop closure** (frontend only, `--gslam-min-score 2`), seeds 1–3:
online 12.8 / 11.6 / 19.4 cm, final 12.4 / 11.3 / 18.0 cm, map 6.0 / 5.5 / 9.9 cm.
That is as good as with loop closure: **in this world the wall-line frontend does
almost all the work.**

---

## 7.5 Which one is better?

**In these tests, graph SLAM for sparse sensing is the better choice:**

1. **More accurate.** Its online position is about 30 % better (15.8 vs 22.1 cm mean),
   and the final path and map are slightly better. It was more consistent too: on the
   two seeds where NanoSLAM struggled (24–27 cm), it stayed at 17–18 cm.
2. **It works with 4×4 zones; NanoSLAM doesn't.** This matters most: our Gazebo
   model has 4×4. Wall lines are fitted to a multiscan of 15 frames, so sparse frames
   are fine. NanoSLAM's 360° scans become too sparse for ICP.
3. **It never stops.** NanoSLAM stops and spins 9 times in 150 s (roughly a quarter of
   the flight). Graph SLAM corrects while flying.
4. **It corrects all the time, not just at loop closures.** Every wall seen fixes
   heading and sideways drift within seconds. That is why its online error stays low
   between loop closures, and why it did as well with loop closure switched off.

**Where NanoSLAM is still the better choice:**
- **Compute.** In our Python, NanoSLAM needs ~5 s per 150 s flight and graph SLAM
  ~30–50 s (faster than real time on a laptop; the original C++ runs at ~1/100 of real
  time on a desktop PC). It is meant for a companion computer or offboard processing;
  which onboard computer is enough is untested. NanoSLAM was designed for a 90 mW
  microcontroller.
- **Simplicity:** fewer parts to tune.

**What neither fixes: bad odometry.** With a 0.3 °/s gyro bias (odometry about 1 m off
after a lap), both stay around 55–65 cm. The wall lines only correct drift relative
to walls seen in the last few metres; a slow heading drift still builds up, and the
loop-closure search (±0.6 m) can't reach that far. **Odometry quality (guide-4
estimator or an optical-flow sensor) remains the deciding factor,** as in guide 6.

**Caveats.** This is one world (a rectangular ring with straight walls, where wall
lines are ideal), a kinematic drone and ray-cast sensors. Rooms with clutter, round
objects or glass would hurt the line frontend more than NanoSLAM's point matching.
Loop closure added little here because the frontend already kept the drift small;
it should matter more on longer flights and bigger maps. Next step for both: Gazebo
(guide 6.7).

**Recommendation:** use graph SLAM for sparse sensing as the main SLAM method, run on
the companion/offboard computer, with our 4×4 sensors or 8×8. Keep NanoSLAM as the
lightweight fallback. Fix odometry first, as it limits both.

---

## 7.6 Settings

Every `GraphSlamConfig` field is a `--gslam-...` option of `tools/slam_sim.py`
(`--help` lists them). The most useful:

| Setting | Default | Meaning |
|---|---|---|
| `keyframe_dist` | 0.5 m | spacing of keyframes |
| `multiscan_frames` | 15 | frames per multiscan (paper Fig. 5: too few = few lines, too many = odometry error bends them) |
| `line_min_points`, `line_min_length` | 10, 0.5 m | what counts as a wall |
| `assoc_thresh` | 0.3 m | how close a segment must be to a known wall to be the same wall |
| `window` | 12 | keyframes optimised in the landmark graph |
| `submap_length`, `skip_recent` | 3 m, 4 | submap size; newest submaps not matched |
| `min_score` | 0.7 | loop closure acceptance (set 2 to switch loop closure off) |
| `lin_window`, `ang_window` | 0.6 m, 12° | loop search window: the largest error a loop closure can fix |
| `dcs_phi` | 1.0 | robust kernel: smaller = distrust disagreeing loop links more |
| `manhattan_deg` | 0 (off) | msqto addition: walls at multiples of 90° (2 recommended indoors; guide 8.6) |
