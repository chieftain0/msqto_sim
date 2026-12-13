# 3. Waypoints, ToF sensors and navigation

The project goal is autonomous flight through a confined indoor space **without GPS**,
using only six ToF sensors plus the flight controller's IMU (no optical flow, no
camera, no GPS). This guide covers what is in place
now, how each piece works, and a step-by-step roadmap from here to that goal. Each
step can be tested in simulation before hardware exists.

## 3.1 Where we are

| Capability | Status in sim |
|---|---|
| Stable hover / height changes / square, Betaflight in the loop | done (26 Oct) |
| Waypoint files, smooth trajectory between waypoints | done (`fly.py waypoints`) |
| Six ToF sensors on the model, published as Gazebo topics | done (needs a Gazebo run to confirm) |
| Obstacle-course world | done (`worlds/obstacle_course.sdf`) |
| A* path planning from a known map + ToF stop rule | done (`fly.py navigate`) |
| Imperfect position (noise, drift, delay on ground truth) | done (`--noisy`, M2) |
| **Position from ToF + IMU only**, no ground truth (corridor) | done, flown in Gazebo 11 Nov (`--estimator tof`, M3, guide 4) |
| Position from ToF on a known map, any course | next (M4) |
| SLAM: map + loop closures from the 4 horizontal ToF (NanoSLAM, graph SLAM for sparse sensing) | offline tests done 25 Nov (guides 6, 7; graph SLAM better); in fly.py as `--estimator graphslam` (guide 8), dry run done, Gazebo next |
| Mapping an unknown space, re-planning | later |

Until M3, everything used **ground-truth position** from the simulator. That was
deliberate: first prove the planning and following logic with perfect position, then
replace the position source and see what breaks.

## 3.2 Waypoint following

A **waypoint** is a point the drone should reach: (x, y, height). Following a list of
them has three parts:

1. **Setpoint generation (trajectory).** If you jumped the setpoint straight to the
   next waypoint, the position controller would see a huge error and tilt to its limit,
   overshooting at the end. Instead `Flight.go_to()` slides the setpoint along the
   straight line with a **trapezoidal speed profile**: accelerate at `xy_accel`
   (0.5 m/s²), cruise at `xy_speed` (0.3 m/s), and brake so it arrives at zero speed:

   ```
   speed = min(cruise, speed + accel·dt, sqrt(2·accel·distance_left))
   ```

   The last term is "the fastest you can go and still stop in time", from v² = 2·a·d.

2. **Tracking.** The position and velocity loops (guide 1, 1.4) follow the moving
   setpoint. They are also told the setpoint's velocity and acceleration
   (**feed-forward**). Without that, the drone lags ~40 cm behind a 0.3 m/s setpoint
   (v / kp_pos = 0.3 / 0.75), because a P loop needs an error to produce any output.
   With it, the lag was ~2–3 cm in offline testing.

3. **Arrival.** At the end of each leg the setpoint parks on the waypoint, the drone
   holds for `hold_s`, and the remaining error is printed (`reached within 0.9 cm`).

Heading is held constant by default (`--yaw-mode fixed`). The drone is symmetric, so
it does not need to face where it is going, and the "front" ToF keeps pointing along
world +x. With `--yaw-mode face` the drone turns on the spot to face each leg before
flying it, until the heading is within `--yaw-tol-deg` (10°) and has settled.
(With `--smooth` it turns while flying instead, see below.)

### Flying through waypoints without stopping (`--smooth`)

Stopping at every waypoint is precise but slow and jerky when waypoints are close
together (the 100-point helix took 109 s, never faster than ~0.3 m/s mid-leg).
`--smooth` uses `guidance.WaypointFollower` instead:

1. **Euclidean switching.** One waypoint is *active*. When the drone's 3-D distance
   to it, `sqrt(dx² + dy² + dz²)`, drops below `--accept-radius` (8 cm), the next
   waypoint becomes active. A drone that passes a waypoint without getting that
   close (it is already nearer the next leg) also moves on, so it never circles back.
2. **Steering (pure pursuit).** The drone steers towards a point `--lookahead`
   (15 cm) further along the path than its own nearest point on the path. That
   point slides smoothly, so the direction of flight turns gradually through each
   waypoint and the drone is pulled back onto the line if it drifts off.
3. **Speed.** Cruise at `--xy-speed`, slowing before a corner to
   `v_turn = speed·(1 + cos θ)/2` (θ = turn angle: 18° on the helix ≈ full speed,
   90° = half speed, U-turn = stop), and braking to a stop only at the last waypoint.
4. **Command.** The result is a velocity command (changed by at most `--xy-accel`
   per second) that goes straight into the velocity loop; the acceleration
   feed-forward is low-pass filtered so it does not jerk the tilt at each switch.

5. **Heading** (`--yaw-mode face`). The nose points at the steering point, i.e. along
   the path, the way the drone is about to fly. Not at the active waypoint itself:
   that direction jumps each time the waypoint switches (by up to 18° on the helix),
   and it swings round when the drone is close to the waypoint. The rate at which
   the heading setpoint turns is passed to the yaw loop as a **feed-forward**, so the
   drone turns with the path (34°/s round the helix at 0.3 m/s) instead of trailing
   it by 17° (P only: lag = rate / `kp_yaw`). If the nose is more than
   `--yaw-tol-deg` off (the first corner of the helix, 90°), the speed is scaled by
   cos(error) so the drone turns before it flies sideways. Seen from the drone, it
   now flies straight ahead and banks into a steady turn (constant −1° roll on the
   helix), like an aircraft; with `fixed` it slides sideways and backwards in turn.
   Why bother on this drone: the front ToF then looks where the drone is going.

In the dry run the helix takes ~56 s instead of 109 s, never drops below 0.27 m/s,
and stays within ~2 cm of the path (RMS). Measure it in Gazebo with
`tools/waypoint_error.py`: for smooth runs use **closest approach** (how near the drone
came to each waypoint) and **path deviation**; the end-of-leg error is just the accept
radius. Smaller `--accept-radius` and `--lookahead` follow the waypoints more tightly
but turn more sharply; larger ones cut corners more but fly more smoothly.

```bash
/usr/bin/python3 fly.py waypoints missions/helix.csv --z-offset 0.3 --smooth                  # without yaw
/usr/bin/python3 fly.py waypoints missions/helix.csv --z-offset 0.3 --smooth --yaw-mode face  # with yaw
/usr/bin/python3 fly.py navigate --smooth
```

Comparing the two helix runs (dry run; `tools/waypoint_error.py` prints the heading lines):

| | fixed | face |
|---|---|---|
| mission time | 56 s | 57 s |
| closest approach, mean / max | 2.5 / 4.2 cm | 2.6 / 4.2 cm |
| nose vs direction of travel, mean | 87° (anything) | 1.3° (95 % within 1.6°) |
| same, P only (no feed-forward) | | 16.5° |

**Waypoint files** (`missions/*.json`):

```json
{
  "frame": "start",          // "start": offsets from take-off point; "world": Gazebo coordinates
  "height_m": 1.0,           // used for waypoints written as [x, y]
  "hold_s": 3.0,             // pause at each waypoint
  "waypoints": [[0, 0], [0.5, 0], [0.5, 0.5, 1.2]]   // [x, y] or [x, y, height]
}
```

(JSON has no comments: remove them in real files.) Fly with
`/usr/bin/python3 fly.py waypoints missions/yourfile.json [--tof] [--xy-speed 0.4]`.

## 3.3 The ToF sensors

**Real part:** VL53L5CX (see `hardware/README.md`): a multizone ToF with a 45°×45°
field of view. It reports a 4×4 (up to 60 Hz) or 8×8 (up to 15 Hz) grid of distances,
range ~4 cm to 4 m, accuracy about ±5 %. One sensor per axis: front, back, left,
right, up, down.

**In Gazebo** each sensor is a `gpu_lidar`: a tiny depth camera that casts N×N rays
over the field of view and reports the distance along each ray (`add_tof()` in
`models/build_model.py`, settings in `models/params.json` → `tof`):

| Setting | Value | Meaning |
|---|---|---|
| `zones_per_side` | 4 | 4×4 = 16 rays, like the 4×4 mode |
| `fov_deg` | 45 | rays spread over ±22.5° both ways |
| `update_rate_hz` | 30 | messages per second |
| `min_range_m`, `max_range_m` | 0.04, 4.0 | closer → `-inf`, nothing in range → `+inf` |
| `noise_stddev_m` | 0.01 | Gaussian noise on each range |

Placement (body frame, metres): front (+0.036, 0, 0), back (−0.036, 0, 0),
left (0, +0.022, 0), right (0, −0.022, 0), up (0, 0, +0.007), down (0, 0, −0.030).
They sit just outside the body so their cones don't hit the drone's own arms or props.
The model's mass was **not** changed for the sensors (a few grams), so it stays
identical to the validated flights.

**Reading them**

* CLI: `export GZ_PARTITION=msqto; gz topic -e -t /msqto/tof/front -n 1` prints a
  `gz.msgs.LaserScan`. `ranges` holds 16 values row by row.
* Python: `msqto_sim/tof.py` `ToFArray` subscribes to all six. `ranges()` gives the
  closest zone per sensor. That is roughly what a single-point ToF would report, and
  what the safety logic uses. `zone_grid(name)` gives the 4×4 grid.
* fly.py logs the six closest-zone values (`tof_front` ... `tof_down` columns), and
  `plot_flight.py` plots them. `tof_down` should track the true height.

**Requirements and cost:** gpu_lidar needs the `Sensors` system with a renderer
(`ogre2`), which only `obstacle_course.sdf` loads. It costs CPU/GPU. On a VNC desktop
with software rendering, watch RTF. If it drops, lower `update_rate_hz` or use 2×2 zones.

**What the simulated sensor does not model:** surface reflectivity, sunlight/IR
interference, multipath and crosstalk between zones, and the real sensor's per-zone
target-status flags. The noise is a constant 1 cm, not ±5 % of range. Tune
`noise_stddev_m` once you have real data.

> **Not yet verified in Gazebo:** this repo's sensors were authored on a machine
> without Gazebo. Before relying on them, run the obstacle course, check
> `gz topic -f -t /msqto/tof/front` shows ~30 Hz, and `set_pose` the drone at known
> distances from a wall to confirm the readings (exercise 7 in guide 2).

## 3.4 The obstacle course

`worlds/obstacle_course.sdf` is a 6.2 m × 3 m room with 1.5 m walls, in four sections
(the file header has a map):

1. **Slalom:** two partitions with 0.9 m gaps on opposite sides.
2. **Pillar field:** square pillars and a round column on the direct line.
3. **Tunnel:** 1 m wide, roof at 1.0 m. It is the only way through the wall at x = 4.3.
   Flying at 0.8 m, the up-ToF reads ~0.2 m inside it.
4. **Goal pad** at (5.25, 0). The start pad is at the origin.

Obstacles are plain static boxes and cylinders, so they are easy to copy, move and
resize. Keep gaps at least `2 × clearance` (0.37 m by default) or the planner will
treat them as closed. The proposal's 10–20 cm per side matches `--clearance` 0.165–0.265.

## 3.5 Path planning (finding the waypoints)

`msqto_sim/planner.py` turns a world file into waypoints in four steps. Run
`python3 tools/plan_path.py --goal 5.25 0 --plot` and open `missions/planned.png`
alongside this section. `missions/obstacle_course.png` is the committed example.

1. **Read the map.** `load_obstacles()` collects every box/cylinder `<collision>` of
   static models, composing model → link → collision poses. Visual-only models are
   ignored. Gazebo and the planner read the *same* file, so they cannot disagree.

2. **Occupancy grid at flight height.** The floor is cut into 5 cm cells. A cell is an
   obstacle if any shape is there within ±15 cm of the flight height. So the tunnel roof
   at 1.0 m does not block a 0.8 m flight, while walls do.

3. **Inflation (configuration space).** Planning for a 13 cm-wide drone is hard;
   planning for a *point* is easy. So every obstacle is grown by the drone radius
   (6.5 cm) plus a safety margin (12 cm). Any cell outside the grown shapes is a safe
   place for the drone's *centre*. These are the orange cells in the plot.

4. **A\* search.** A* finds the shortest chain of free cells from start to goal. It
   explores cells in order of `cost so far + estimate to goal`. The estimate (octile
   distance) never overestimates, which guarantees the result is shortest.

   ```
   open = {start}
   while open not empty:
       cell = open cell with lowest  g(cell) + h(cell)      # g: cost so far, h: estimate
       if cell == goal: walk back through came_from -> path
       for each of the 8 neighbours n that is free:
           if g(cell) + step_cost < g(n): g(n) = ...; came_from[n] = cell; add n to open
   ```

5. **Shortcutting.** The cell chain has a point every 5 cm. `shortcut()` keeps a point
   only where the straight line to the next one would hit an inflated obstacle. 134
   cells become 9 waypoints.

`fly.py navigate --goal X Y` plans from wherever the drone actually is, then takes off,
follows the waypoints and lands. `--clearance` and `--height` change the plan.

Limits to know: 2-D at one height, a fixed known map, straight legs with a stop at
each corner (simple but slow), and corners hug the inflated boundary. Natural next
improvements: smooth the corners (fly through waypoints with an acceptance radius),
plan in 3-D for the tunnel roof, or use a cost map that prefers the middle of gaps.

## 3.6 Reactive safety with ToF

The map can be wrong (moved furniture, position drift). So while moving, `go_to()`
checks the ToF sensors that face the direction of motion (within ~60°). If one reads
less than `tof_stop_m` (0.10 m), the setpoint **stops** and the drone holds position.
If it stays blocked for `tof_block_s` (5 s), the mission aborts. In the sim an abort
cuts throttle and disarms, so the drone drops. On hardware you would land instead (M6).

On a correctly planned path, the side sensors read about `clearance − 0.03` ≈ 0.15 m
at the closest points, above the 0.10 m stop threshold. If you make clearance smaller,
make `--tof-stop-m` smaller too, or the drone will stop in gaps it could pass.

## 3.7 Roadmap to GPS-denied navigation

Each milestone is testable in sim and has a clear pass criterion. Do them in order.
Every one is a change to `msqto_sim/` (Python), not to Gazebo or Betaflight.

**M1: Planned course with ground truth (now).**
Fly `navigate` through the obstacle course. Pass: completes, no ToF stops, tracking
error < 5 cm (check with `plot_flight.py --world`).

**M2: Imperfect position.** `msqto_sim/estimate.py` has `NoisyTruth`, a wrapper
around `GroundTruth` that adds white noise, a random-walk drift and a delay to the
position and velocity the controller sees. `--noisy` turns it on; each part of the
error model is an option (`fly.py --help`, group "position error model"). The log keeps
the real position in `true_x/y/z`, and waypoint errors are measured against the truth.

```bash
/usr/bin/python3 fly.py navigate --noisy                          # defaults: 1 cm noise, 2 cm/sqrt(s) drift, 50 ms delay
/usr/bin/python3 fly.py navigate --noisy --drift-xy 0.05 --seed 2
python3 tools/plot_flight.py logs/flight_navigate_<time>.csv --world worlds/obstacle_course.sdf
```

The plot script prints the estimate-vs-truth error and the closest approach of the
real drone to any obstacle. Sweep one parameter at a time (drift 0, 0.02, 0.05, 0.1;
delay 0, 0.05, 0.1, 0.2 s) with 2–3 seeds each, and record closest approach and
whether the mission completed. Watch for: drift pushing the real drone into the
clearance band (the planner assumes 18.5 cm), delay making the position loop
oscillate (lower `--kp-vel` / `--kp-pos` if so), and noise shaking the sticks.
Pass: you can state "with X cm drift we still clear the course with margin Y", and
you know which error (noise, drift or delay) the system is most sensitive to. With
ToF only, drift stands for how far the position wanders while no wall is in range,
so this result tells M4 how long the drone may fly without seeing a wall.

**M3: Position from ToF + IMU only (`--estimator tof`).** `msqto_sim/tof_estimate.py`
replaces ground truth with an estimate from the six ToF sensors and the IMU's attitude.
From the bridge packet it keeps only the time and the attitude (what an IMU gives);
Gazebo's position and velocity go only into the log (`true_x/y/z`), so the two can be
compared. Test world: `worlds/corridor.sdf`, a 1 m × 6 m corridor with the drone
starting on the centre line at the world origin.

```bash
bash scripts/start_gazebo.sh corridor                       # (Betaflight first, as always)
/usr/bin/python3 fly.py waypoints missions/corridor.json --estimator tof
python3 tools/plot_estimate.py logs/flight_waypoints_<time>.csv     # estimate vs truth
python3 tools/dry_run.py waypoints missions/corridor.json --estimator tof --world worlds/corridor.sdf
```

How it works (in full, with worked numbers: **guide 4**,
[4_tof_position_estimation.md](4_tof_position_estimation.md)):

1. **Rays → hit points.** Each of the 96 zones is a ray: mounting direction + zone angle,
   rotated by the IMU's roll/pitch/yaw. Range × direction = where it hit, relative to
   the drone (`tof_model.sensor_rays()`).
2. **Walls → coordinates.** The world is modelled as flat walls lined up with x / y, plus
   the floor (z = 0, known). A hit on a known wall gives one coordinate of the drone:
   `drone_x = wall_x − hit_x(relative)`. Side walls fix y, end walls fix x, the floor fixes
   height. This uses the perpendicular distance, so tilted rays are fine. A wall is
   measured only by rays within ~45° of its normal (front/back for x, left/right for y,
   up/down for z).
3. **Learning walls (a small SLAM).** Zones that agree on one coordinate, across at least
   2 rows AND 2 columns, and that no known wall can explain, form a new wall, placed
   using the current estimate. At take-off this finds the side walls and the wall
   behind; flying on, the end wall comes into range and is learned while the back wall
   still pins x. Learned walls carry an uncertainty and are refined whenever two or
   more walls pin the same axis.
4. **Kalman filter per axis**, state [position, velocity, unmodelled acceleration].
   Predict: ANGLE mode tilts to accelerate, `a = g·tan(tilt)`, rotated by yaw. Correct:
   each wall's measurement (1.5 cm), with outliers (> 4σ) rejected. Velocity is never
   measured; the filter infers it from how wall distances change.
5. Frame: x = 0 at take-off, y = 0 on the centre line between the two side walls seen
   at take-off, z = base_link height above the floor.

Mistakes found (and fixed) by testing, worth knowing because they are the classic
failure modes of localisation:
* **A single "closest zone" per sensor cannot give x in a corridor.** The front sensor's
  closest zone is a side wall seen 22.5° off (1.32 m in a 1 m corridor), wherever the
  drone is. Individual zones are needed.
* **Phantom walls that move with the drone.** One column of zones on a side wall agrees
  on x (same horizontal angle), and a centred drone's left and right columns agree with
  each other. Learned as an "end wall", those hits stay at the same distance however
  the drone moves, so the filter believes it is standing still while it flies off (seen
  in a test: 44 m). Hence: 2 rows AND 2 columns, nearest walls learned first, and no
  learning from hits that a known wall could explain given ~3.5° of attitude error.
* **Infinite planes.** A slanting ray that meets a different surface where it crosses a
  known wall's coordinate (the tunnel wall just behind the entrance face) gives the
  same wrong position every frame. Hence the ~45°-from-normal rule for measurements.

Results in the dry run (ray-cast sensors with 1 cm noise, 30 Hz; x estimate − truth,
x being the weakest axis, excluding take-off and landing; the IMU's yaw given a constant
error and all angles some noise, to test robustness):

| IMU error (yaw bias, noise) | corridor RMS / max | obstacle course (`navigate`) RMS / max |
|---|---|---|
| none | 1.6 / 3.4 cm | 1.1 / 4.0 cm |
| 1°, 0.3° | 0.6 / 2.2 cm | 1.5 / 5.1 cm |
| 3°, 0.5° | 1.5 / 4.3 cm | 2.4 / 7.3 cm |

All missions complete. In the corridor, x is coasting on the motion model for ~0.5 m
near x = 3.5 (the back wall goes out of view before the end wall is learned): the
filter's uncertainty grows to ~10 cm there, and `plot_estimate.py` shows it as a wider
band. Height (down ToF) and y (two side walls) are always measured: ~0.2 cm and ~0.1 cm.

Pass: the corridor mission in Gazebo with `--estimator tof` completes, estimate − truth
< 5 cm RMS (`plot_estimate.py`). **Passed 11 Nov 2026:** 0.6 / 0.1 / 0.4 cm RMS (x / y /
height), max 1.6 / 0.5 / 2.4 cm, truth inside the filter's ±2σ 99–100 % of the time,
real arrival error at each waypoint 0.3–1.4 cm. Before that, check the sensors themselves with
`tools/tof_compare.py` (3.3): the estimator relies on each zone's direction being right.

Limits, i.e. why M4: walls must be flat and axis-aligned (a round column becomes a
rough plane), walls are treated as infinite, a wall learned while x is uncertain keeps
that error until two walls pin x again, and yaw comes from the IMU only (Betaflight's
yaw drifts without a magnetometer; a few degrees are tolerated, see the table).

**M4: State estimation on a map (the core GPS-denied problem).** Generalise M3 from
learned walls to the known map: an estimate built only from what the real drone has,
**six ToF sensors and the IMU**, that works anywhere in the course.
There is no optical-flow sensor, so nothing measures velocity directly. Velocity and
position both have to come from ToF ranges to surfaces the drone can see.
* height ← down ToF, corrected for tilt: `h = range · cos(roll) · cos(pitch)`
* attitude ← Betaflight's own estimate (`MSP_ATTITUDE`), already available
* horizontal position ← ToF ranges to the known walls of the map (map-based
  localisation). Each side that sees a wall pins one coordinate: left/right fix y in
  an x-aligned corridor, front/back fix x.
* horizontal velocity ← change of those ranges over time (filtered, not raw
  differences: 1 cm noise at 30 Hz is 0.3 m/s of noise per step)
* prediction between ToF updates ← a motion model from attitude: a tilt θ gives
  roughly `a = g · tan(θ)` horizontally, minus drag. This drifts within seconds, so
  it only bridges the gaps between ToF corrections; it cannot replace them.

  Tools: a particle filter is the natural first choice (thousands of guessed poses,
  each moved by the motion model, scored by how well the six predicted ToF ranges
  match the measured ones, then resampled). An EKF works too once the ambiguities
  below are handled. For ray-casting predicted ranges, `planner.Obstacle` already has
  the geometry; the 4×4 zones also give the angle of a wall, which helps fix heading.

  **What ToF-only cannot see, and how to live with it:**
  * along a long featureless wall, or in open space beyond 4 m, one axis has no
    measurement and drifts at the motion model's rate. The filter should report that
    (particles spread out), and the drone should slow down there.
  * make the planner prefer paths that keep walls within range (a cost for cells
    more than ~3 m from any obstacle), so localisation never goes blind for long.
  * in symmetric spaces (a corridor looks the same everywhere) the start pose must be
    known; begin from a known take-off spot.

  Use M2 to set the targets: the drift and delay that M2 showed the course tolerates
  are the error budget the estimator has to meet. Pass: `navigate` with the estimator
  instead of truth completes the course. Log estimate vs truth and plot the error.

**M5: Mapping and re-planning.** Build the occupancy grid *from ToF hits* while flying
(each zone ray marks free cells along it and an occupied cell at its end), re-run A*
on the growing map every second, and stop treating the world file as known.
Pass: reaches the goal in a world it has never seen (move the obstacles).

**M6: Toward hardware.** The offboard program keeps the same structure, and only the
links change: sensor data arrives over the ESP32 WiFi link instead of UDP 9005/Gazebo
topics, and commands go out as MSP RC (`MSP_SET_RAW_RC`, Betaflight `receiver_type =
MSP`) or your firmware's own protocol instead of UDP 9004. Replace "abort = cut
motors" with "abort = land". Keep `bf_link.py` as the only file that knows about
transport. Then hardware-in-the-loop: run the real flight controller board on the
bench with the simulator feeding it.

## 3.8 Where to make changes

| You want to... | Change |
|---|---|
| different speed/acceleration between waypoints | `--xy-speed`, `--xy-accel` (or defaults in `FlightConfig`) |
| turn smoothly through corners | `Flight.follow()`/`go_to()`: start the next leg before the setpoint stops |
| more/fewer ToF zones, rate, noise | `models/params.json` → `tof`, then `python3 models/build_model.py` |
| a sensor at a different place/angle | `TOF_SENSORS` in `models/build_model.py` |
| planner resolution / margin | `plan_path.py --res --margin`, `fly.py navigate --clearance` |
| a different planning algorithm | `msqto_sim/planner.py` (keep `plan()`'s return shape) |
| how waypoints are flown through (`--smooth`) | `msqto_sim/guidance.py` (`WaypointFollower.step()`) |
| what the ToF sensors should read from a pose | `msqto_sim/tof_model.py` (`predict()`), `planner.Obstacle.raycast()` |
| a position estimator | new module in `msqto_sim/` with the same `.start()` / `.get()` as `GroundTruth` (and `.true_state()` for logging, like `NoisyTruth`; `LOG_COLUMNS` / `log_values()` add log columns). Pass it as `Flight(..., source=...)` |
| ToF-only estimate: noise model, wall learning, outlier gate | `msqto_sim/tof_estimate.py` (`ToFEstimatorConfig`, or `fly.py --sigma-meas ...`) |
