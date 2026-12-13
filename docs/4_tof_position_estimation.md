# 4. Position from ToF sensors (how `--estimator tof` works)

This guide explains, step by step and with numbers you can check by hand, how the
drone works out where it is using only its six ToF distance sensors and the attitude
from its IMU: no GPS, no optical flow, no camera, no position from the simulator.
The code is `msqto_sim/tof_estimate.py`. In the full pipeline it is the odometry under
graph SLAM and the map EKF ([guide 3](3_localization_and_slam.md), section 3.6).

```bash
bash scripts/start_gazebo.sh corridor                    # after start_betaflight.sh
/usr/bin/python3 fly.py waypoints missions/corridor.json --estimator tof
python3 tools/plot_estimate.py logs/flight_waypoints_<time>.csv
```

Contents: 4.1 the problem · 4.2 the sensor · 4.3 one zone → one 3-D point ·
4.4 points on walls → position · 4.5 start-up and the coordinate frame ·
4.6 learning new walls · 4.7 the Kalman filter (velocity without a velocity sensor) ·
4.8 special cases · 4.9 failure modes and the rules that prevent them ·
4.10 results · 4.11 reading the plot and log · 4.12 settings · 4.13 limits and next
steps · 4.14 code map

---

## 4.1 The problem

The controller (guide 1) needs, 50 times a second, the drone's **position** (x, y,
height) and **velocity**. Before this estimator they came straight from Gazebo ("ground truth").
A real drone indoors has nothing like that. Ours has:

| Sensor | Gives | Does not give |
|---|---|---|
| IMU (in Betaflight) | roll, pitch, yaw (attitude), rotation rates | position, velocity (integrating the accelerometer drifts metres within seconds) |
| 6 × VL53L5CX ToF | 6 × 16 distances, 30 times a second | which surface each distance hit, or where the drone is |

So position has to come from **distances to surfaces**. The idea in one sentence:
*if you know where a wall is and you measure how far away it is, you know where you
are along that wall's direction.* Everything below is making that robust.

---

## 4.2 The sensor

A time-of-flight sensor sends out infrared light and times how long it takes to come
back: distance = speed of light × time / 2. The VL53L5CX does this for a grid of
**zones**: it splits its 45° × 45° field of view into 4 × 4 (or 8 × 8) cells and
reports one distance per cell. Range ~4 cm to 4 m.

In the simulation each sensor is a Gazebo `gpu_lidar` with 4 × 4 rays (settings in
`models/params.json` → `tof`):

* **16 rays per sensor**, at angles −22.5°, −7.5°, +7.5°, +22.5° horizontally and the
  same vertically (45° split into 4 cells, each ray through a cell's centre). There is
  **no ray straight ahead**: the most central rays are 7.5° off in both directions.
* Order of the 16 values: row by row, bottom row first (vertical −22.5°), and within a
  row from the sensor's right (−22.5°) to its left (+22.5°). Zone index k → row k // 4,
  column k % 4.
* 30 readings per second, 1 cm noise (Gaussian), and two special values: **+inf** =
  nothing within 4 m, **−inf** = something closer than 4 cm.
* Mounting (body frame, x forward, y left, z up): front (+3.6 cm, 0, 0), back
  (−3.6 cm, 0, 0), left (0, +2.2 cm, 0), right (0, −2.2 cm, 0), up (0, 0, +0.7 cm),
  down (0, 0, −3.0 cm), each pointing outwards along its axis.

`msqto_sim/tof.py` (`ToFArray`) subscribes to the six Gazebo topics. `frames()` gives
each sensor's latest 16 values plus a message counter, so the estimator can tell a new
reading from one it has already used. In the dry run (`tools/dry_run.py`) `SimToF`
produces the same thing by ray-casting the world file.

---

## 4.3 One zone → one 3-D point

Each zone reading is a distance r **along a known ray**. If we know the ray's
direction in the world, we know the 3-D point the light bounced off.

The direction of zone k is built in three rotations (`tof_model.sensor_rays()`):

1. **zone angles** (h horizontal, v vertical) → direction in the sensor's own frame:
   `u = (cos v · cos h, cos v · sin h, sin v)` (x = the sensor's boresight)
2. **mounting** → body frame: the left sensor is turned +90° about z, the down sensor
   pitched +90°, etc. (`TOF_SENSORS` in `models/build_model.py`)
3. **attitude** → world frame: rotate by the IMU's roll, pitch and yaw

Then

```
hit point (relative to the drone) = sensor offset + r × direction
```

where the sensor offset (e.g. 2.2 cm to the left) is also rotated by the attitude.

**Worked example.** Drone level, heading 0°, in the corridor 8 cm left of the centre
line; the left wall is at y = +0.50. Left sensor zone 5 (row 1, column 1: v = −7.5°,
h = −7.5°) has world direction (0.129, 0.983, −0.131): mostly +y (left), a little
forward and a little down. It reads r = 0.405 m. Its y-component:

```
rel_y = 0.022 + 0.405 × 0.983 = 0.420 m    (the wall is 0.420 m to the left of base_link)
```

A corner zone (0: v = h = −22.5°) points more obliquely (y-component 0.854) and reads
a longer 0.466 m, but gives the same answer: 0.022 + 0.466 × 0.854 = 0.420 m. **The
raw ranges differ by 6 cm; the perpendicular distances agree.** That is why the
estimator works with directions, not raw ranges, and why tilting the drone (which
tilts every ray) does no harm as long as the IMU's attitude is right.

**Why one number per sensor is not enough.** `ToFArray.ranges()` reports each sensor's
*closest* zone, which is what the ToF safety stop uses. In the 1 m wide corridor, with
the end wall 4.5 m ahead, the front sensor's 16 zones read:

```
1.64  2.09  2.09  1.19        (bottom row: the floor, and the side walls)
1.53  inf   3.25  1.11
1.53  inf   3.25  1.11        (inf = nothing within 4 m)
1.64  inf   inf   1.19        (top row)
```

Its closest zone (1.11 m) is a *side wall* seen 22.5° off, and stays ~1.1–1.3 m
wherever the drone is along the corridor. A single-point ToF in the front would tell
you nothing about x here. The zones, plus knowing which surface each zone hit, are
what make this work.

---

## 4.4 Points on walls → position

The estimator models the world as **flat walls aligned with the x and y axes** (true
for a corridor or a normal room), plus the **floor at z = 0**. A wall is stored as
(`Plane`):

* `axis`: which coordinate it fixes (x, y or z)
* `coord`: where it is along that axis (e.g. y = +0.50)
* `facing`: which way a ray must be travelling to hit its face (+1 or −1)
* `var`: how uncertain `coord` is (0 for the floor)

If a zone's hit point lies on a known wall, then

```
drone coordinate = wall coordinate − hit point relative to the drone (along that axis)
```

Example above: y = 0.50 − 0.420 = **0.080 m**. Correct.

Each wall gives exactly **one** coordinate:

| Wall | Measured by (rays within ~45° of the wall's normal) | Gives |
|---|---|---|
| side walls (left/right) | left and right sensors | y |
| end walls (ahead/behind) | front and back sensors | x |
| floor | down sensor | height |
| ceiling (e.g. tunnel roof) | up sensor | height |

For each wall, all zones that hit it give one value each; the **median** is used (one
odd zone cannot drag it). That value goes to the Kalman filter (4.7) as a measurement
of that axis with σ = 1.5 cm.

**Which wall did a zone hit?** For each known wall, compute the hit point's coordinate
along the wall's axis using the current position estimate; if it is within a tolerance
of the wall (and the ray travels towards the wall's face), the zone belongs to the
nearest such wall. The tolerance follows the uncertainty:

```
tolerance = 3 cm + 3 × (position std on that axis) + 1 % of the range     (at most 15 cm)
```

1 % of range allows ~0.6° of attitude error, which moves a point 4 m away by 4 cm.

**Why only rays within ~45° of the normal measure a wall.** Walls are stored as
infinite planes. A ray that slants across a wall's coordinate may really hit a
*different* surface there (see 4.9, "infinite planes"). Rays pointing roughly at the
wall do not have that problem. So x comes only from the front/back sensors, y only
from left/right, height only from up/down.

---

## 4.5 Start-up and the coordinate frame

The drone needs to know where the walls are before it can use them, and nobody gives
it a map. So it **finds them at take-off** (`_init`), standing on the floor:

1. Wait until all six sensors have sent at least one reading.
2. Turn every valid zone into a hit point (4.3).
3. Learn walls from them (4.6), nearest sensor first. In the corridor this finds the
   wall behind (x = −0.50), the two side walls (y = ±0.50) and keeps the known floor.
   Nothing ahead: the end wall is 5.5 m away, beyond the 4 m range.
4. Define the frame:
   * **x = 0** where the drone took off
   * **y = 0** midway between the two side walls (the corridor's centre line), if
     both were found; otherwise y = 0 at take-off
   * **z** = height of base_link above the floor (0.029 m standing on its battery)

Your Gazebo run printed exactly this:

```
ToF estimator: walls found at start: floor z=+0.00, back@x=-0.50 x=-0.50,
left@y=+0.50 y=+0.50, right@y=-0.50 y=-0.50
```

`worlds/corridor.sdf` puts the drone on the centre line at the world origin, so this
frame **is** Gazebo's world frame and the log's estimate (x, y, z) and truth
(true_x, true_y, true_z) can be subtracted directly. Mission files for
`--estimator tof` use this frame (`missions/corridor.json` uses `"frame": "world"`).

The walls found at start-up define the frame, so they are fixed (tiny uncertainty).

---

## 4.6 Learning new walls (a small SLAM)

As the drone flies, new surfaces come into range: in the corridor, the far end wall
once it is within ~4 m. Zones that hit **no known wall** are candidates (`_learn`).
For each sensor, the estimator takes the axis the sensor points along (front/back →
x, left/right → y, up → z) and looks for a **flat patch**:

* at least 3 zones whose hit points agree on that coordinate to within 4 cm,
* spanning at least **2 rows AND 2 columns** of the zone grid,
* none of which could belong to a known wall, even allowing a few degrees of attitude
  error (tolerance 5 cm + 6 % of the range; 4.9 explains why this is so strict).

Then a new wall is added at the median coordinate, **placed using the current
position estimate**. So a wall learned while the position is 3 cm off is 3 cm off
too. To keep track of that, it gets an uncertainty:

```
wall variance = (position std at that moment)² + (2 cm)²
```

and its measurements count less (the filter uses σ² = 1.5 cm² + wall variance).

**Refining learned walls.** Whenever two or more walls measure the same axis in one
step, every learned wall is nudged towards where the combined estimate says it is,
by a Kalman-style gain `k = var / (var + σ² + position variance)`, and its variance
shrinks by (1 − k). The floor and the start-up walls are never moved. Without this, a
wall learned a few cm off would bias the estimate for the rest of the flight. In one
test the tunnel roof (z = 1.00) and the entrance top above it (z = 1.05) were learned
as a single ceiling at 1.04, and that pulled the height estimate up by 2 cm after
landing.

This is a tiny version of **SLAM** (simultaneous localisation and mapping): the walls
are the map, built from the same measurements the position comes from. Its weakness
is the same as SLAM's: errors in the position when a wall is learned stay in that
wall until other walls correct it.

**The corridor timeline** (dry run, drone near the centre line):

| x (m) | What fixes x |
|---|---|
| 0 – ~3.3 | the back wall (behind). Beyond ~3.3 m the back sensor's rays meet the side walls before they reach it |
| ~3.3 – ~3.7 | nothing: x coasts on the motion model, its uncertainty grows to ~10 cm |
| ~3.7 | the end wall is learned (front sensor) |
| 3.7 – 4.5 | the end wall; on the way back the back wall takes over again |

y (side walls) and height (floor) are measured the whole time.

---

## 4.7 The Kalman filter: velocity without a velocity sensor

The wall measurements arrive 30 times a second with 1 cm noise. The controller needs
smooth position *and velocity* 50 times a second. Differencing positions is useless:
two readings 33 ms apart, each ±1 cm, give a speed error of ~±0.4 m/s. The drone
flies at 0.3 m/s.

So each axis has a small **Kalman filter** (`AxisFilter`) with state

```
[ position,  velocity,  unmodelled acceleration b ]
```

**Predict** (every control step). In ANGLE mode the drone accelerates by tilting:
pitched forward by θ, it accelerates forward at about `g · tan θ` (5° → 0.86 m/s²).
The IMU's roll and pitch give the acceleration in the drone's frame, the yaw rotates
it into the world:

```
a_forward = g · tan(pitch)        a_left = −g · tan(roll)
a_x = a_forward · cos(yaw) − a_left · sin(yaw)
a_y = a_forward · sin(yaw) + a_left · cos(yaw)
a_z = 0      (no thrust model: vertical motion is left to the measurements)

position += velocity · dt + ½ (a + b) dt²
velocity += (a + b) dt
```

`b` soaks up whatever the model misses (air drag, a slightly off trim, a constant
tilt error) and is itself allowed to wander slowly (`sigma_bias`). The uncertainty
grows with each prediction: the model is trusted to ±0.6 m/s² horizontally
(`sigma_acc_xy`) and ±1.5 m/s² vertically (`sigma_acc_z`).

**Correct** (whenever a wall measures this axis). The standard Kalman update: compare
the measurement with the predicted position; move position, velocity and b towards it,
each by its own gain, which depends on how uncertain the prediction is relative to the
measurement.

**Where velocity comes from.** It is never measured. If the walls keep saying the drone
is further along than predicted, the filter concludes it is moving faster than it
thought and raises the velocity. The motion model keeps that smooth; the walls keep
it honest. Same for b.

**Rejecting outliers.** If a measurement is more than 4σ from the prediction
(σ = combined uncertainty of prediction and measurement) it is thrown away: a person
walking past, or a ray clipping a doorway. If an axis rejects measurements for ~0.5 s
in a row (15 frames), the filter decides it is the one that is lost, opens up its
uncertainty and follows the measurements again.

**The ±σ the filter reports** (log columns `est_std_x/y/z`) is its own estimate of its
error. When a wall is in view on that axis, it is ~0.5 cm. With none, it grows each
step. That is the honest "I am coasting" signal, and a mission could slow down when it
gets large.

---

## 4.8 Special cases

* **On the floor.** The down sensor is 3 cm below base_link, so standing it is closer
  than the sensor's 4 cm minimum (−inf), or in Gazebo just below the floor surface where
  it may see nothing (+inf). When the down sensor has no valid zone and the drone is
  low (or most zones read −inf), the estimator measures height = 0.034 m ± 1 cm
  (standing height + 0.5 cm). Above ~7 cm the down sensor works normally.
* **Landing.** Touch-down is detected from the estimated height (< 1 cm above the
  start height, not moving). If the estimate is a little off and that never happens,
  `Flight.land()` stops waiting after the time a landing should take + 8 s and cuts the
  throttle anyway.
* **ToF stops arriving.** If no ToF reading has arrived for 0.2 s, the estimator reports
  its state as stale, and `Flight` aborts (the same safety as a lost Gazebo link).
* **Gazebo partition.** The sensors are found only if Python and Gazebo use the same
  `GZ_PARTITION`. `tof.py` now always uses `msqto`, like `start_gazebo.sh`.

---

## 4.9 Failure modes and the rules that prevent them

Each of these broke a test flight during development. They are the classic ways
range-based localisation goes wrong, so they are worth understanding.

**1. "Closest distance" hides which surface was hit.** (4.3) In a corridor the front
sensor's closest zone is a side wall. → Use every zone, and work out which wall each
one hit.

**2. Phantom walls that move with the drone.** One column of zones (same horizontal
angle, different heights) hitting a *side* wall gives hit points that all have the
same x, so they look like a flat wall straight ahead. Worse, a centred drone's left
column (on the left wall) and right column (on the right wall) agree with each other
too. If that is learned as an "end wall", its hits stay at the same distance ahead
*however the drone moves*. The filter then believes it is standing still while the
controller, trying to move it, flies it away. In one test it went 44 m (through the
wall, in the dry run) while the estimate said "almost there". The rules that prevent it:
* a new wall needs **2 rows AND 2 columns** of zones. One column's hit points lie on one
  vertical line, and *any* vertical wall through that line fits them, whichever way it
  faces; a second column fixes the orientation;
* learn the **nearest** walls first and drop hits a known wall explains before looking
  for the next one (the side walls are learned before anything ahead);
* never learn from a hit that **could** be on a known wall given a few degrees of
  attitude error (5 cm + 6 % of the range). A 3° yaw error moves a point 3.8 m away
  sideways by 20 cm.

**3. Grazing rays.** A ray 7.5° off the corridor's axis meets a side wall 3.8 m ahead
at a shallow angle. It still counts as *belonging* to that wall (so it is not mistaken
for a new one), but it is not used to measure: at a shallow angle a tiny attitude
error moves the hit point a lot.

**4. Infinite planes.** Walls are stored as infinite planes, but real ones end. In the
obstacle course the tunnel entrance face was learned as "x = 4.25". The side sensors'
forward rays then hit the tunnel's side walls, which start at x = 4.30, right where
they cross that plane, so they were taken as hits on it and kept saying "x = 4.2"
while the drone flew through the tunnel. → A wall is measured only by rays within
~45° of its normal (4.4).

**5. A wall learned slightly wrong.** (4.6) → Learned walls carry an uncertainty and
are refined whenever other walls pin the same axis.

The common thread: **a measurement attached to the wrong landmark is far more
dangerous than noise**, because it is confidently wrong in a way that follows the
drone. Noise averages out; misassociation does not.

---

## 4.10 Results

**Gazebo** (11 Nov 2026, corridor mission, Betaflight in the loop, `--estimator tof`):

| | RMS | max | truth inside the filter's ±2σ |
|---|---|---|---|
| x | 0.6 cm | 1.6 cm | 99 % |
| y | 0.1 cm | 0.5 cm | 100 % |
| height | 0.4 cm | 2.4 cm | 100 % |

The real distance to each waypoint on arrival (from Gazebo's truth) was 0.3–1.4 cm.
The walls found at start-up were exactly the corridor's.

**Dry run** (ray-cast sensors, 1 cm noise, 30 Hz). x error, x being the weakest axis.
The IMU's yaw was given a constant error and all angles some noise, to see how much
attitude error the method tolerates:

| IMU error (yaw bias, noise) | corridor RMS / max | obstacle course `navigate` RMS / max |
|---|---|---|
| none | 1.6 / 3.4 cm | 1.1 / 4.0 cm |
| 1°, 0.3° | 0.6 / 2.2 cm | 1.5 / 5.1 cm |
| 3°, 0.5° | 1.5 / 4.3 cm | 2.4 / 7.3 cm |

In Gazebo SITL, Betaflight's attitude is effectively Gazebo's own, a perfect IMU. Real
hardware will be more like the 1–3° rows.

---

## 4.11 Reading the plot and the log

`python3 tools/plot_estimate.py LOG` prints the table above and writes
`<log>_estimate.png`:

* **Estimate vs truth** (x, y, height over time): the dashed estimate should sit on the
  truth.
* **Estimate − truth with ±2σ** (shaded): the error should stay inside its band about
  95 % of the time. Error outside a *narrow* band means the filter is confidently wrong
  (suspect a wrong wall, 4.9). A *wide* band means no wall on that axis: the filter is
  coasting, as in the corridor around x ≈ 3.5.
* **Walls in view**: how many walls were measured each step, and any rejected
  measurements (crosses).
* **Top view**: true and estimated paths and the setpoint.

Log columns added by the estimator: `est_std_x/y/z` (the filter's σ, m),
`est_walls` (walls used that step), `est_rejected` (measurements rejected that step).
`x, y, z, vx, vy, vz` are the estimate; `true_x/y/z` are Gazebo's truth (logging
only). `tof_front` … `tof_down` are each sensor's closest zone.

---

## 4.12 Settings

All in `ToFEstimatorConfig`, and each one is a `fly.py` option (`fly.py --help`, group
"ToF estimator"):

| Setting | Default | Meaning / when to change |
|---|---|---|
| `--sigma-meas` | 0.015 m | trust in one wall measurement. Raise for the real sensor (±5 % of range) |
| `--sigma-acc-xy` | 0.6 m/s² | trust in the tilt → acceleration model. Raise if the estimate lags fast moves |
| `--sigma-acc-z` | 1.5 m/s² | same, vertical (no thrust model) |
| `--sigma-bias` | 0.1 m/s²/√s | how fast the unmodelled acceleration may change |
| `--gate` | 4 σ | outlier rejection threshold |
| `--plane-tol` | 0.15 m | upper limit on the "this hit belongs to that wall" tolerance |
| `--learn-spread` | 0.04 m | how flat a patch must be to become a new wall |
| `--min-zones` | 3 | zones needed for a new wall |
| `--learn-margin` | 0.06 m/m | attitude-error allowance when learning (~3.5°) |
| `--rest-z` | 0.029 m | base_link height standing on the floor (from the model) |

Change one at a time and compare `plot_estimate.py` results.

---

## 4.13 Limits and next steps

* **Axis-aligned flat walls only.** A round column becomes an approximate flat wall; a
  wall at 45° is not understood. Graph SLAM (guide 3) corrects the drift this causes.
* **Coverage.** An axis with no wall facing its sensors coasts. Long featureless
  corridors (x) and open rooms wider than 8 m are the hard cases. → Plan paths that
  keep walls in range; slow down when `est_std` grows.
* **Yaw comes only from the IMU.** Without a magnetometer Betaflight's yaw drifts
  slowly. Up to ~3° is tolerated (4.10). → The zone grid on a flat wall also shows the
  wall's angle: the wall heading (guide 3.11) now corrects yaw in the map EKF.
* **The real VL53L5CX** has ±5 % range error (not a constant 1 cm), per-zone "target
  status" flags (use them to drop bad zones), sensitivity to sunlight, and some
  crosstalk between zones. Expect to raise `--sigma-meas`.
* **On hardware**, the attitude comes from Betaflight (`MSP_ATTITUDE`) instead of the
  Gazebo packet, and the ToF frames over the ESP32 link instead of Gazebo topics. Only
  the inputs change; the estimator stays the same.

---

## 4.14 Code map

| Where | What |
|---|---|
| `msqto_sim/tof_estimate.py` `ToFEstimator.get()` | one step: predict, use new ToF frames, return the state Flight uses |
| `_init()` | start-up: learn walls, define the frame (4.5) |
| `_predict()` | tilt → acceleration motion model (4.7) |
| `_hits()` | zone readings → (direction, range) hit list (4.3) |
| `_plane_of()` | which known wall a hit belongs to (4.4, 4.9) |
| `_correct()` | wall measurements → filter updates, wall refinement, on-ground rule (4.4, 4.6, 4.8) |
| `_learn()` | new walls from unexplained hits (4.6, 4.9) |
| `AxisFilter` | the per-axis Kalman filter (4.7) |
| `msqto_sim/tof_model.py` `sensor_rays()`, `predict()` | ray directions; predicted readings on a map |
| `msqto_sim/tof.py` `ToFArray.frames()` | the six Gazebo sensors |
| `tools/dry_run.py` `SimToF` | simulated sensors for offline runs |
| `tools/plot_estimate.py` | estimate vs truth report |
| `tests/test_offline.py` `ToFEstimation` | start-up walls, corridor flight, corridor with 3° yaw error |
