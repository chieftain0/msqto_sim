# 5. ToF localization on micro-drones: what the papers do

A reading guide to the four papers the professor sent, plus the most useful papers
they cite. For each paper: what problem it solves, the hardware, the algorithm in
plain terms, the results, and what it means for our drone. Section 5.6 compares them
and 5.7 suggests a direction for msqto.

Contents: 5.1 background terms · 5.2 Müller et al.: particle filter on a known map ·
5.3 NanoSLAM: ICP + pose graph · 5.4 Karam et al.: plane-based graph SLAM ·
5.5 Vikgren & Markdahl: tinySLAM swarm · 5.6 comparison · 5.7 what this means for
msqto · 5.8 further reading

---

## 5.1 Background terms (read first)

| Term | Meaning |
|---|---|
| **Odometry** | Position worked out step by step from the previous one ("I moved 10 cm since the last frame"). Small errors add up: **drift**. |
| **Localization** | Working out where you are **in a map you already have**. |
| **SLAM** | Simultaneous Localization And Mapping: building the map *and* locating yourself in it, when there is no map beforehand. |
| **Occupancy grid** | A top-down map made of small squares (e.g. 5 cm), each marked free, occupied or unknown. |
| **Particle filter / MCL** | Monte Carlo Localization: keep many guesses ("particles") of where the drone might be; guesses whose predicted sensor readings match the real readings survive, others die out. |
| **ICP** | Iterative Closest Point: finds the shift and rotation that line up two point sets (two scans, or a scan and a map). |
| **Pose graph** | The path stored as a chain of poses (x, y, yaw) linked by measured motions. Loop closures add extra links; an optimiser bends the chain so all links fit, removing drift. |
| **Loop closure** | Recognising a place visited before and using that to correct the accumulated drift. |
| **Optical flow deck** | Downward camera that measures how fast the floor moves past: gives velocity, so very good odometry. **All four papers use one; we do not have one.** |

Every paper below flies a **Crazyflie 2.1** (Bitcraze, ~27–44 g), the standard
research nano-drone, and every one works in **2D** (x, y, yaw) with height from a
downward range sensor, exactly the split the professor suggested.

---

## 5.2 Müller, Zimmerman et al.: particle filter on a known map (DATE 2023)

*"Fully On-board Low-Power Localization with Multizone Time-of-Flight Sensors on
Nano-UAVs"*, H. Müller, N. Zimmerman, T. Polonelli, M. Magno, J. Behley, C. Stachniss,
L. Benini (ETH Zürich + Uni Bonn). [arXiv 2212.00710](https://arxiv.org/abs/2212.00710)

**Problem.** Localize a nano-drone in a **known** map, fully onboard, with no
infrastructure (no UWB anchors, no motion capture), using multizone ToF.

**Hardware.**
- Crazyflie 2.1 + **Flow deck v2** (optical flow + downward 1-zone ToF → odometry and height).
- **One or two VL53L5CX (8×8)**, facing forward and backward.
- **GAP9** co-processor (RISC-V, 8+1 cores, 400 MHz) runs the filter.

**Algorithm: Monte Carlo Localization.**
1. **State** of each particle: x, y, yaw (2D, fixed flight height).
2. **Map**: occupancy grid at **5 cm**, plus a precomputed **distance transform**:
   for every cell, the distance to the nearest wall (cut off at 1.5 m).
3. **Predict**: move every particle by the odometry from the flow deck, plus random
   noise (σ = 0.1 m, 0.1 m, 0.1 rad) so particles spread out.
4. **Weight** (the "beam end-point" or "likelihood field" model): for each ToF zone,
   compute where its ray would end if the drone were at that particle's pose, look up
   that end point in the distance transform, and score it with a Gaussian. An end point
   that lands on a wall scores high; one that lands in free space scores low. Multiply
   over all zones.
5. **Resample**: draw a new set of particles in proportion to their weights
   (systematic resampling). Bad guesses die out, good ones multiply.
6. **Estimate** = weighted mean of the particles.
7. Only update after the drone moved **> 10 cm or turned > 0.1 rad** (saves compute and
   stops particles collapsing while hovering).

**Results.**
- Maze of 16 m² measured by Vicon; map artificially extended to **31.2 m²**.
- **≈ 15 cm accuracy, > 95 % success** (success = converged and stayed within 1 m).
- The filter starts **not knowing where it is** (global localization) and converges.
- **Two sensors were clearly better than one**: higher success, faster convergence.
- 1024 particles take ~1.9 ms at 61 mW on GAP9; 64 to 16 384 particles tested.
- Lower-precision maths (FP16, 8-bit distance map) worked as well as full precision.

**Limits.** Needs the map in advance (theirs was measured by hand, which added error);
one environment; 2D only; relies on the flow deck for odometry.

**For us.** This is the method the professor's "2D + height separately" description
fits best. The standard ROS 2 implementation of the same idea is **AMCL**
(Nav2), and our Gazebo world files already *are* the map. We have more sensors than
they did (four horizontal, not one or two), which should help, but **no flow deck**,
so our odometry for step 3 would have to come from the IMU plus our wall estimator.

---

## 5.3 Niculescu et al.: NanoSLAM, ICP + pose graph (IEEE IoT Journal)

*"NanoSLAM: Enabling Fully Onboard SLAM for Tiny Robots"*, V. Niculescu,
T. Polonelli, M. Magno, L. Benini (ETH Zürich). [arXiv 2309.12008](https://arxiv.org/abs/2309.12008),
code: [ETH-PBL/NanoSLAM](https://github.com/ETH-PBL/NanoSLAM)

**Problem.** Full SLAM (no map beforehand) onboard a nano-drone, in a sub-watt budget.

**Hardware.**
- Crazyflie 2.1 (44 g with decks) + Flow deck v2 for odometry.
- **Four VL53L5CX (8×8)**: front, back, left, right → 180° of the circle covered.
- GAP9 co-processor.

**Turning 8×8 zones into a 2D scan** (directly reusable for us):
1. Drop the top two and bottom two rows (they hit floor/ceiling or miss walls).
2. In each of the 8 columns, take the **median of the 4 middle zones** → 8 values per sensor.
3. Drop columns with no valid return.
4. Project each value into the world using the drone pose, the sensor's mounting
   position/rotation and the column's angle.

So one frame = up to 4 × 8 = **32 points**.

**Algorithm.**
1. **Odometry** from the flow deck gives the pose chain (the graph's nodes).
2. **Scan = many frames combined.** One frame is too sparse, so the drone **spins 45°
   on the spot** while collecting **20 frames** (~2.7 s, at 7.5 Hz). That fills the
   gaps between the four sensors and gives up to **640 points**, a full 360° view.
3. Scans are taken at **corners** (detected with a Hough transform) that have no scan
   nearby, after ≥ 1.2 m of travel.
4. **Loop closure**: when the drone comes within **0.6 m** of an old scan pose, it takes a
   new scan and aligns it with the old one using **point-to-point ICP** (25 iterations,
   nearest neighbours by brute force, transform by SVD). ~55 ms on 8 cores.
5. **Pose graph optimisation** (Gauss-Newton, sparse Cholesky): loop edges are trusted
   20× more than odometry edges. Large graphs are handled hierarchically (optimise a
   sparse "skeleton" first, then fill in).
6. **Map** = all ToF points re-projected with the corrected path.

**Flight strategy.** Follow the right-hand wall at 0.5 m/s; turn at walls; land at a
dead end.

**Results** (positioning RMSE, mapping RMSE):

| Maze | Odometry only | NanoSLAM |
|---|---|---|
| 1 (loop) | 46 cm / 21.5 cm | **14.6 cm / 5.8 cm** |
| 2 | 32.6 cm / 16.0 cm | **10.7 cm / 4.5 cm** |
| 3 | 44.1 cm / 20.3 cm | **15.4 cm / 7.5 cm** |

- Loop closure removes **65–67 %** of the trajectory error.
- One ICP match: 3.5 cm and 2.3° error. Whole pipeline < 500 kB RAM, ~88 mW average.

**Limits.** 2D, static walls; needs the 45° spin to see enough; optical-flow bias
(camera tilt) caused an 11 % scale error that the graph could not fix; ToF zone
resolution gives ~5 % range error beyond 1 m.

**For us.** Our sensor layout is a superset of theirs (same four horizontal sensors
plus up/down). Their 8×8 → 2D conversion and "combine frames, then ICP" are directly
usable. The missing piece is again their odometry source (flow deck).

---

## 5.4 Karam, Nex, Chidura, Kerle: plane-based graph SLAM (Drones 2022)

*"Microdrone-Based Indoor Mapping with Graph SLAM"*, S. Karam, F. Nex, B. T. Chidura,
N. Kerle (University of Twente). Drones 6(11):352.
[MDPI](https://www.mdpi.com/2504-446X/6/11/352) · [open PDF (Zenodo)](https://zenodo.org/records/7569585)

**Problem.** Build 3D exploration maps of building interiors (emergency response)
with a cheap micro-drone, comparable to a large LiDAR drone.

**Hardware.**
- Crazyflie with Flow deck v2 and **Multi-ranger deck**: **six single-zone ToF
  sensors (VL53L1X)**, front/back/left/right/up/down, 4 m range. One point per sensor
  per frame: **far sparser than ours**.
- Data streamed to a laptop; the SLAM ran **offline** (after the flight).

**Algorithm (feature-based, using planes).**
1. Predict the path with the Crazyflie's onboard EKF (flow deck + IMU) and project all
   range points into a rough point cloud.
2. As the drone flies, each side sensor traces a **line of points along a wall**. Fit
   **line segments** to them (≥ 10 points, ≥ 15 cm long, residual < 5 cm) and turn each
   into a **vertical plane** (walls assumed vertical). Up/down points give
   floor/ceiling planes.
3. **Plane-to-plane matching**: two planes closer than 20 cm and within 10° are the
   same wall → merge. Points are then assigned to their nearest plane.
4. **Loop closure**: looser thresholds (1 m, 22°) plus a scoring system find "this wall
   is one I saw much earlier"; those planes are merged.
5. **Graph optimisation**: one big least-squares problem solves the **plane parameters
   and the whole trajectory** together. The trajectory is a smooth spline (6 DOF).

**Results.**
- Drift without loop closure: **1.1 % of distance** (0.35 m over 31 m).
- ~**85 % of map points within 10 cm** of the LiDAR macro-drone's map.

**Limits.** Offline; relies on planar, vertical walls; 1-zone sensors mean the drone
must fly along a wall to "see" it.

**For us.** This is the closest published method to **what our current estimator
already does** (guide 4): find wall planes, match new points to known planes, use
floor/ceiling for height. Karam adds the two things we lack: **merging walls seen
twice (loop closure)** and **optimising the whole path together**. It is evidence that
our plane-based approach is a recognised one, and a template for extending it.

---

## 5.5 Vikgren & Markdahl: tinySLAM swarm exploration (arXiv 2023)

*"tinySLAM-based exploration with a swarm of nano-UAVs"*, M. Vikgren, J. Markdahl
(Swedish Defence Research Agency). [arXiv 2309.02834](https://arxiv.org/abs/2309.02834)

**Problem.** Three Crazyflies explore two rooms together, each running SLAM onboard
with no external positioning; mainly about **swarm coordination**.

**Hardware.** Crazyflie 2.1 with Multi-ranger (six 1-zone ToF) + flow deck + camera
(camera only for coverage, not SLAM). Everything on the Crazyflie's own STM32.

**Algorithm.**
1. **tinySLAM** (Steux & Hamzaoui 2010, "SLAM in less than 200 lines of C"):
   - Map: occupancy grid, **10 cm cells**, 100 × 100 cells, 1 byte each (10 kB).
   - Each new scan is matched to the map by **trying random small changes to the
     pose** (random-walk search) and keeping the best fit; that pose corrects the EKF.
   - Only one hypothesis (no particle filter: too heavy for the STM32). **No loop closure.**
2. Drones align their maps with each other using **ICP** on a few dozen wall points,
   then exchange only positions.
3. A coverage controller (with a stability proof) spreads the drones out.

**Results.** Qualitative only: walls mapped, rooms covered. **No accuracy numbers.**
The authors call it a proof of concept.

**For us.** Shows the **simplest** possible onboard SLAM (grid + scan-to-map search)
working with very sparse ToF. Useful as a baseline idea; its own results are too
thin to rely on. Its swarm/coverage parts are out of our scope.

---

## 5.6 Comparison

| | Müller (MCL) | NanoSLAM | Karam | Vikgren (tinySLAM) |
|---|---|---|---|---|
| Needs a map beforehand | **yes** | no | no | no |
| ToF sensors | 1–2 × VL53L5CX 8×8 | 4 × VL53L5CX 8×8 | 6 × VL53L1X (1 zone) | 6 × VL53L1X (1 zone) |
| Odometry from | flow deck | flow deck | flow deck + EKF | flow deck + EKF |
| Map type | occupancy grid + distance transform | point cloud scans | planes (walls) | occupancy grid |
| Core method | particle filter | ICP + pose graph | plane matching + least squares | scan-to-map search |
| Loop closure | not needed (fixed map) | yes | yes | no |
| Runs onboard | yes (GAP9) | yes (GAP9) | no (offline) | yes (STM32) |
| Accuracy | ~15 cm | 11–15 cm path, 5–8 cm map | 1.1 % drift, 85 % < 10 cm | not reported |
| Ready-made ROS 2 equivalent | **AMCL (Nav2)** | partly (slam_toolbox) | no | no |

**What they all have in common:**
1. **2D localization** (x, y, yaw) + height from a downward sensor.
2. **Optical flow for odometry.** The ToF part only *corrects* the odometry. None
   of them localizes from ToF + IMU alone, which is what our drone has to do.
3. **Sparse data is handled by accumulating**: over time (Karam, NanoSLAM's 20 frames),
   by spinning (NanoSLAM's 45°), or with more sensors (Müller: 2 better than 1).
4. **Walls are the signal.** All of them are tested in rooms/mazes with plenty of
   walls in range; long featureless corridors are a known weak case.

---

## 5.7 What this means for msqto

**Our advantage:** more ToF data than any of them: six 8×8-capable VL53L5CX in all
directions, including up/down.

**Our gap:** **no optical flow.** In every paper the flow deck carries the drone between
ToF corrections. Our options:
- use our **guide-4 wall estimator** (ToF + IMU) as the odometry, which works in Gazebo
  to ~1 cm in the corridor; or
- add a flow sensor to the hardware (PMW3901, as on the Flow deck), which would make
  every paper directly applicable. **Worth asking the professor.**

**Suggested path (each step uses an existing, widely used package):**
1. **Known map → MCL (Müller), via ROS 2 Nav2 AMCL.**
   - Build a 2D `LaserScan` from the four horizontal sensors the NanoSLAM way
     (middle rows, median per column → 32 beams).
   - Odometry: our wall estimator + IMU.
   - Map: an occupancy grid exported from the Gazebo world.
   - Height from the down sensor.
   - Compare against Gazebo truth (`plot_estimate.py`, `evo`).
2. **Unknown map → NanoSLAM-style SLAM, via `slam_toolbox` or Cartographer.**
   Both are widely used ROS 2 2D SLAM packages with scan matching and pose-graph loop
   closure; Cartographer can combine several scans before matching
   (`num_accumulated_range_data`), which is what sparse ToF needs.
3. **Hector SLAM** once, as the baseline the professor asked about.

---

## 5.8 Further reading (from the papers' references)

**Same research line (ETH Zürich, multizone ToF on nano-drones):**
- V. Niculescu et al., *"Towards a Multi-Pixel Time-of-Flight Indoor Navigation System
  for Nano-Drone Applications"*, I2MTC 2022: characterises the VL53L5CX for drones
  (accuracy vs. distance, surfaces, rates).
- H. Müller et al., *"Robust and Efficient Depth-based Obstacle Avoidance for
  Autonomous Miniaturized UAVs"*, IEEE T-RO 2023 ([arXiv 2208.12624](https://arxiv.org/abs/2208.12624)):
  the VL53L5CX for obstacle avoidance.
- Same ETH/Bonn group, *"Fully Onboard Low-Power Localization with Semantic Sensor
  Fusion on a Nano-UAV using Floor Plans"* ([arXiv 2310.12536](https://arxiv.org/abs/2310.12536)):
  the follow-up to 5.2, localizing in **building floor plans**.
- V. Niculescu et al., *"Fully Onboard SLAM for Distributed Mapping with a Swarm of
  Nano-Drones"* ([arXiv 2309.03678](https://arxiv.org/abs/2309.03678)): NanoSLAM for a swarm.
- T. Polonelli et al., *"Towards Robust and Efficient On-board Mapping for Autonomous
  Miniaturized UAVs"*, IWASI 2023.

**Sparse-sensing SLAM (directly about our "too few points" problem):**
- H. Zhou, Z. Hu, S. Liu, S. Khan, *"Efficient 2D Graph SLAM for Sparse Sensing"*,
  IROS 2022 ([arXiv 2312.02353](https://arxiv.org/abs/2312.02353),
  code: [shiftlab-nanodrone/sparse-gslam](https://github.com/shiftlab-nanodrone/sparse-gslam)).
  Graph SLAM designed for sparse, noisy range sensors on nano robots.
- J. Han, Z. Hu, S. Yang, M. Kim, P. Kim, *"SoMaSLAM: 2D Graph SLAM for Sparse Range
  Sensing"*, 2024 ([arXiv 2409.15736](https://arxiv.org/abs/2409.15736),
  [project page](https://SoMaSLAM.github.io/)). Builds on the above; uses the fact that
  most indoor walls are at right angles, as our estimator does.
- E. Jeong et al., *"Parsing Indoor Manhattan Scenes Using Four-Point LiDAR on a
  Micro UAV"*, ICCAS 2022.

**Foundations:**
- F. Dellaert, D. Fox, W. Burgard, S. Thrun, *"Monte Carlo Localization for Mobile
  Robots"*, ICRA 1999. The original MCL.
- S. Thrun, W. Burgard, D. Fox, *Probabilistic Robotics*, MIT Press 2005, ch. 4
  (particle filters), 6 (sensor models), 8 (MCL). The standard textbook.
- G. Grisetti, R. Kümmerle, C. Stachniss, W. Burgard, *"A Tutorial on Graph-Based
  SLAM"*, IEEE ITS Magazine 2010. The pose graph used by NanoSLAM.
- B. Steux, O. El Hamzaoui, *"tinySLAM: A SLAM Algorithm in Less than 200 Lines
  C-Language Program"*, ICARCV 2010.
- K. McGuire et al., *"Minimal Navigation Solution for a Swarm of Tiny Flying Robots to
  Explore an Unknown Environment"*, Science Robotics 2019. Crazyflie exploration with
  Multi-ranger, no map.

**Suggested reading order:** 5.1 terms → Müller (simplest, and our first step) →
NanoSLAM (our second step) → Karam (closest to our current estimator) → Zhou /
SoMaSLAM (sparse-sensing SLAM) → Vikgren (optional).
