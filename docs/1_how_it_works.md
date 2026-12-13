# 1. How the simulation works

This guide explains what every piece of the simulation does and how the pieces talk
to each other. It assumes you know programming, networking and embedded basics, but
nothing about drones or control theory. Read it once top to bottom. After that,
[2_running_and_testing.md](2_running_and_testing.md) is the hands-on manual and
[3_localization_and_slam.md](3_localization_and_slam.md) explains how the drone finds its
position without GPS.

---

## 1.1 The big picture

The real MSQTO drone will have two "brains":

| Real hardware | Job | Speed |
|---|---|---|
| STM32H743 flight controller running Betaflight-style firmware | Keep the drone level and turning at the commanded rate. Reads the IMU and drives the 4 ESCs/motors. | 1–8 kHz |
| Offboard computer, over the ESP32 WiFi link | Decide **where** to go: localisation, mapping, path planning. Sends "stick" commands back. | 10–50 Hz |

The simulation keeps exactly that split and replaces the hardware with software:

```
                 +--------------------------- Gazebo (gz sim) ---------------------------+
                 |                                                                        |
                 |  physics (1 ms steps)  <--forces--  4 x MulticopterMotorModel           |
                 |        |                                  ^ rotor speed targets        |
                 |        | true motion                      |                            |
                 |        v                                  |                            |
                 |  MsqtoBetaflightBridge (our C++ plugin, bridge/)                       |
                 |        |  fake IMU (gyro, accel,    ^ 4 motor commands               |
                 |        |  attitude) + baro/GPS      |                                  |
                 |        |                            |        6 x ToF (gpu_lidar) ----+---> topics /msqto/tof/*
                 +--------|----------------------------|-----------------------------------+
            UDP 9003      |                            |  UDP 9002          UDP 9005 (ground truth)
                          v                            |                       |
                 +-------------------------------------+---+                   |
                 |  Betaflight SITL (real firmware,        |                   |
                 |  compiled for Linux)                    |                   |
                 |  ANGLE mode: holds the commanded tilt   |                   |
                 +-----------------------------------------+                   |
                     ^ UDP 9004 RC sticks      ^ TCP 5761 MSP (status)         |
                     |                         |                               v
                 +---+-------------------------+-----------------------------------+
                 |  fly.py + msqto_sim/  (the "offboard computer", Python)          |
                 |  position/height/heading control, waypoints, planning, logging  |
                 +----------------------------------------------------------------+
```

* **Gazebo** simulates the physical world: gravity, the drone's mass, the motors and
  propellers, the floor and walls, and the ToF sensors.
* **Betaflight SITL** is the real Betaflight firmware compiled as a normal Linux
  program ("Software In The Loop"). It thinks it is running on a flight controller.
* **The bridge** is the adapter between them: it turns Gazebo's physics state into
  the sensor packet Betaflight expects, and Betaflight's motor outputs into Gazebo
  rotor commands.
* **fly.py** plays the offboard computer. It "moves the sticks" of a virtual radio.

Why use Betaflight instead of writing our own controller now? Because it is a proven
stabiliser. It lets us develop the navigation layer before the custom firmware
exists, and the custom firmware can later replace Betaflight behind the same
interfaces.

---

## 1.2 How a quadcopter flies

### Thrust and hover

Each propeller pushes air down and so pushes the drone up. Thrust grows with the
square of rotor speed:

```
thrust = k_f * w^2          (w in rad/s; k_f = 3.35e-8 N/(rad/s)^2 for our model)
```

To **hover**, the four thrusts must add up to the weight: 0.200 kg × 9.81 = 1.96 N,
so 0.49 N per rotor, which needs about 3825 rad/s (64 % of the assumed maximum).
That is why the "hover throttle" in Betaflight is around 1640–1660 out of 1000–2000.

### Rotating: roll, pitch, yaw

| Axis | Motion | How the drone makes it |
|---|---|---|
| **Roll** | tilt left/right (around the forward axis) | left rotors faster than right rotors, or the reverse |
| **Pitch** | nose up/down (around the sideways axis) | rear rotors faster than front rotors, or the reverse |
| **Yaw** | turn on the spot (around the vertical axis) | rotors spinning one way faster than rotors spinning the other way |

Yaw works because each spinning propeller drags on the air and twists the body the
opposite way (reaction torque). Two rotors spin clockwise (CW) and two
counter-clockwise (CCW), so at equal speeds the twists cancel. Speed up the two CCW
rotors and the body turns clockwise.

Our model (`models/build_model.py`), seen from above, with the nose pointing up the page:

```
          front
   rotor 0 (FL)   rotor 2 (FR)          Betaflight motor numbers:
      CCW    \   /    CW                  FL = motor 4,  FR = motor 2
              [ ]                         RL = motor 3,  RR = motor 1
      CW     /   \    CCW
   rotor 3 (RL)   rotor 1 (RR)          rotors 30 mm from the centre on x and y
          back
```

The bridge maps Betaflight's motor order (RR, FR, RL, FL) to Gazebo rotors 1, 2, 3, 0.
Turning "I want this much roll/pitch/yaw torque plus this much total thrust" into
four motor speeds is called **mixing**. Betaflight's mixer does it.

### Moving sideways means tilting

A quadcopter cannot push sideways. To move forward it tilts nose-down, so part of
the thrust points backwards and pushes it forward. To stop, it tilts the other way.

```
horizontal acceleration ≈ g * tan(tilt)      12° of tilt ≈ 2 m/s²
```

Two consequences you will see in the code:

1. **Position control is done through attitude.** fly.py computes a desired
   acceleration, converts it to a tilt angle, and asks Betaflight for that tilt.
2. **Tilting loses lift.** Only `cos(tilt)` of the thrust points up. The altitude
   controller divides throttle by `cos(roll)·cos(pitch)` to compensate.

---

## 1.3 Coordinate frames

This is the most common source of bugs in drone software. There are two families of
conventions, and this project uses both:

| Convention | Body frame | World frame | Who uses it |
|---|---|---|---|
| **FLU / ENU** | x **F**orward, y **L**eft, z **U**p | x East, y North, z **U**p | Gazebo, ROS, fly.py, all our logs |
| **FRD / NED** | x **F**orward, y **R**ight, z **D**own | x North, y East, z **D**own | aviation, Betaflight |

Going from one to the other is a 180° rotation about the forward axis, which flips
the sign of y and z. The bridge does this flip when it builds Betaflight's sensor
packet. One exception was found by testing: the **yaw-rate** sign had to stay +FLU z.
With the textbook flip, Betaflight's yaw loop pushed the wrong way and the drone spun
up (see the bridge header and the history in 1.9).

Signs used in fly.py and the CSV logs (FLU body, ENU world):

| Quantity | Positive means |
|---|---|
| roll | right side down (rolling right) |
| pitch | **nose down** (FLU rotation about +y), which accelerates the drone forward |
| yaw | counter-clockwise seen from above, 0 = facing +x |
| x, y, z | world position. z is height of the body origin; resting on the floor z ≈ 0.029 m |

Attitude is sent as a **quaternion** (w, x, y, z): a 4-number way to store a 3-D
rotation without the singularities of roll/pitch/yaw angles.
`bf_link.quat_to_euler_deg` converts it to angles for humans.

---

## 1.4 Control loops

### Feedback and PID

A controller compares where you **are** with where you **want** to be (the
**setpoint**). The difference is the **error**. It then outputs a correction. The
classic recipe, PID, adds three terms:

| Term | Output proportional to | Intuition | Too much of it |
|---|---|---|---|
| **P** | the error now | "push harder the further away you are" | overshoot, oscillation |
| **I** | the error added up over time | "if you are still off after a while, push more" (fixes steady offsets, e.g. a slightly wrong hover throttle) | slow wobble, overshoot after big moves |
| **D** | how fast the error changes | "brake when you are approaching fast", acts like damping | amplifies noise, jitter |

Our altitude controller is exactly that (`msqto_sim/control.py`):

```python
throttle = hover + kp_z * height_error + kd_z * vertical_speed_error + integral
```

**Feed-forward** is the fourth tool. If you *know* what is about to be needed, add it
directly instead of waiting for an error. `hover` above is feed-forward: we know about
1640 µs of throttle is needed just to stay up. The waypoint follower also feeds
forward the setpoint's planned velocity and acceleration (`msqto_sim/guidance.py`).

### Cascaded loops

Drones stack loops, each one setting the target of the next faster one:

```
 fly.py, 50 Hz                                                      Betaflight, kHz
 ┌───────────┐ velocity ┌───────────┐ tilt angle ┌────────────┐ rotation rate ┌──────────┐ torques ┌───────┐
 │ position P│ ───────> │velocity PI│ ─────────> │ angle loop │ ────────────> │ rate PID │ ──────> │ mixer │ -> 4 motors
 │ height PID│ ─ throttle ────────────────────────────────────────────────────────────────────────> │       │
 │ heading P │ ─ yaw rate + feed-forward ─────────────────────────────────> │          │         └───────┘
 └───────────┘          └───────────┘            └────────────┘               └──────────┘
   position control      velocity control         attitude control (Betaflight ANGLE mode)
```

The position loop turns the position error into a **velocity command**
(`kp_pos` × error, plus the setpoint's own velocity, limited to `max_vel`). The
velocity loop turns the velocity error into an **acceleration** (`kp_vel`, optional
`ki_vel`), which becomes a tilt angle. Betaflight's attitude control then holds that
tilt. `fly.py ... --kp-pos 0.9 --kp-vel 1.8` tunes the first two; Betaflight's own
PIDs tune the attitude loops (guide 2, 2.5). With `ki_vel = 0` this cascade gives
exactly the same commands as a PD position controller with kp = kp_pos·kp_vel = 1.2
and kd = kp_vel = 1.6, which is how it was first written and flown.

Rule of thumb: each outer loop must be several times slower than the loop inside it,
so the inner loop has already settled from the outer loop's point of view. Here the
position loop responds in about a second, Betaflight's angle loop in about a tenth of
a second, and its rate loop in a few hundredths.

### What fly.py does on each tick (50 Hz)

1. Read ground truth (position, velocity, attitude) from the bridge.
2. **Height:** PID on the height error gives the throttle, corrected for tilt.
3. **Position → velocity → attitude:** P on the position error (plus the setpoint's
   velocity) gives a velocity command; PI on the velocity error (plus the setpoint's
   acceleration) gives the desired horizontal acceleration, limited to `max_acc`.
   Rotate it into the drone's heading, and convert to roll/pitch angles with
   `atan(a / g)`, limited to `max_tilt`. When flying through waypoints
   (`--smooth`), the waypoint follower supplies the velocity command directly.
4. **Heading:** P on the yaw error gives the yaw rate, plus a feed-forward of how
   fast the heading setpoint itself is turning (`--yaw-mode face` with `--smooth`).
   Without it a P loop can only follow a steadily turning heading by lagging behind
   it by turn rate / `kp_yaw` (34°/s ÷ 2 = 17° on the helix).
5. Convert angles and rates to **stick values**. This needs care, see 1.6 "Rates".
6. Send the sticks to Betaflight. Run the safety checks and write a log row.

---

## 1.5 Gazebo

Gazebo ("gz sim", version 10 "Jetty") is a robot simulator: a physics engine, a 3-D
renderer, and a plugin system, configured with XML files called **SDF**.

### Server and GUI

`gz sim world.sdf` starts two processes. The **server** runs physics and plugins.
The **GUI** only draws what the server sends. You can run the server alone
(`HEADLESS=1 bash scripts/start_gazebo.sh`), and the drone still flies.
The GUI's bottom bar shows **RTF** (real-time factor). It must stay near 100 %,
because Betaflight runs on the wall clock (see 1.8).

### SDF: the world description

```
<world>                        one simulation
  <physics>                    step size (1 ms) and real-time factor
  <plugin> (world systems)     Physics, UserCommands, SceneBroadcaster, Sensors
  <model> / <include>          things in the world
    <link>                     a rigid body: <inertial> (mass, inertia), <visual> (what you see),
                               <collision> (what you bump into), <sensor>
    <joint>                    connects two links (our rotors: revolute = spins about an axis)
    <plugin> (model systems)   code attached to this model
```

* `worlds/lab.sdf` is a floor plus the drone. `worlds/obstacle_course.sdf` adds walls.
* `models/msqto/model.sdf` is the drone. It is **generated** by
  `models/build_model.py` from `models/params.json`, because the inertia has to be
  computed from the parts. Worlds pull it in with `<include><uri>model://msqto</uri>`.
  Gazebo finds it through the `GZ_SIM_RESOURCE_PATH` variable, which
  `scripts/start_gazebo.sh` sets.
* A **visual** is only drawn. A **collision** only takes part in physics. Static
  models (`<static>true</static>`) never move.

### Entities, components, systems

Internally Gazebo is an ECS: every model, link, joint and sensor is an **entity**,
data hangs off entities as **components** (pose, velocity, actuator commands...), and
**systems** (plugins) read and write components every step:

```
for every 1 ms step:
    PreUpdate(all systems)    # e.g. our bridge writes motor targets
    Update(all systems)       # e.g. physics integrates forces
    PostUpdate(all systems)   # e.g. our bridge reads the new pose, sensors render
```

The systems we use:

| System | What it does here |
|---|---|
| `Physics` | integrates forces into motion every 1 ms |
| `MulticopterMotorModel` ×4 | one per rotor. Takes a target speed, applies a first-order lag (20 ms up, 30 ms down), spins the joint, and applies thrust `k_f·w²` and drag torque `0.006·thrust` |
| `MsqtoBetaflightBridge` | our plugin (`bridge/MsqtoBetaflightBridge.cc`), see 1.7 |
| `OdometryPublisher` | publishes the true pose on topic `/msqto/odometry`, handy for `gz topic -e` |
| `Sensors` + 6 × `gpu_lidar` | renders the ToF sensors and publishes `/msqto/tof/<dir>` (loaded only in `obstacle_course.sdf`) |
| `UserCommands`, `SceneBroadcaster` | let the GUI and CLI move/spawn things, stream the scene to the GUI |

### gz-transport: topics and services

Gazebo processes talk over **gz-transport**, a publish/subscribe system like ROS
topics. Messages are protobufs (`gz.msgs.Odometry`, `gz.msgs.LaserScan`...).

* `gz topic -l` lists topics. `gz topic -e -t <topic>` prints messages.
* `gz service` calls request/response services, e.g. pause or reset the world.
* **`GZ_PARTITION`** isolates groups of processes. `start_gazebo.sh` sets
  `GZ_PARTITION=msqto`. Any terminal where you run `gz topic` must `export` the same
  value, or it will see nothing. The Python ToF reader sets it for you.

---

## 1.6 Betaflight

Betaflight is open-source firmware for racing and freestyle drones. It reads the
gyro thousands of times a second, runs the rate/angle loops and the mixer, and
outputs motor commands. Its **SITL** build replaces hardware drivers with sockets:

| On real hardware | In SITL (pinned commit `4fc1520c`) |
|---|---|
| IMU over SPI | UDP 9003: 144-byte "FDM" packet from the simulator |
| ESC/motor outputs | UDP 9002: 4 floats 0..1 to the simulator |
| radio receiver (CRSF, SBUS...) | UDP 9004: `<d16H` = timestamp + 16 channels in µs |
| USB serial for Configurator/CLI | TCP 5761 (UART1) |
| flash memory for settings | `eeprom.bin` in the working directory |

### Radio channels and modes

A pilot's radio sends **channels** as pulse widths of 1000–2000 µs (1500 = centred).
Betaflight's default order is **AETR**: roll (aileron), pitch (elevator), throttle,
yaw (rudder). Then AUX switches. Our config:

| Channel | Index | Use |
|---|---|---|
| roll, pitch, yaw | 0, 1, 3 | sticks. 1500 = centre |
| throttle | 2 | 1000 = off |
| AUX1 | 4 | **ARM** switch (high = armed) |
| AUX2 | 5 | **ANGLE** mode switch (high = ANGLE) |

* **ACRO (rate) mode**, the default: sticks command a **rotation rate**. Centre the
  stick and the drone keeps whatever tilt it had. Pilots love it. An autopilot does not.
* **ANGLE mode**: sticks command a **tilt angle**. Centre the stick and the drone
  levels itself. fly.py always flies in ANGLE mode.
* **Arming**: motors only run when armed. Betaflight refuses to arm unless throttle is
  low, the arm switch was seen OFF first, the RC link is alive, it is level, not in
  CLI mode, and so on. The CLI command `status` lists the current **arming-disable
  flags** (e.g. `RXLOSS`, `THROTTLE`, `ANGLE`, `CLI`, `BOOTGRACE`).

### Rates: why sticks are not linear

Betaflight shapes stick input with a **rates** curve. Our config uses "ACTUAL" rates
with centre sensitivity 70 °/s, max 670 °/s, no expo:

```
rate(x) = 70·x + 600·x·|x|      (x = stick deflection, -1..1)
```

In ANGLE mode the target angle is `angle_limit (60°) × rate(x) / 670`. So a small
stick movement gives a small angle and the curve steepens towards the ends.
`control.angle_to_stick()` inverts this curve exactly. **If you change rates or
angle_limit in Betaflight, update the constants at the top of `control.py`.**

### Talking to Betaflight: MSP and CLI on TCP 5761

* **MSP** (MultiWii Serial Protocol) is a small binary request/response protocol:
  `$M<` + size + command id + payload + XOR checksum. We use `MSP_STATUS` (armed flag),
  `MSP_ATTITUDE`, `MSP_MOTOR`, `MSP_ALTITUDE`, `MSP_BOXIDS`. See `bf_link.Msp`.
* **CLI** is a text console. Send `#` and Betaflight switches that port to CLI mode
  (`tools/bf_cli.py`). While in CLI mode arming is blocked. `save` stores settings
  and reboots, and a SITL reboot means the program exits.
* **Configurator** (the GUI app) uses MSP on the same port. Only one client at a
  time, so close it before running fly.py.

### Settings: eeprom.bin

All settings (PIDs, rates, modes, AUX mapping...) live in `eeprom.bin`.
`betaflight/eeprom.bin` is the reference config used for all validated flights.
`start_betaflight.sh` copies it to `runtime/eeprom.bin` (git-ignored) and runs
Betaflight there, so experiments never overwrite the reference. To see the settings
as text, run `python3 tools/bf_cli.py diff`. Saving that output as
`betaflight/config_diff.txt` would make the config reviewable in git.

### The scheduler patch

`betaflight/scheduler_fix.patch` fixes a real Betaflight bug found during
integration. Betaflight runs its tasks (gyro, PID, RX...) from a cooperative scheduler.
After a single overrun of the gyro loop, the recovery code always scheduled the next
deadline in the future. On a fast PC that deadline could never be reached, so the
gyro, PID and RX tasks silently stopped forever. Symptoms: gyro rate 0, `BOOTGRACE`
never clearing, no arming. The patch removes one `1 +` so the overdue deadline runs.
Without it, SITL works on some machines and not others.

---

## 1.7 The bridge, step by step

`bridge/MsqtoBetaflightBridge.cc` is a Gazebo model plugin (about 300 lines):

**Configure** (once): finds `base_link` and the 4 rotor joints, binds UDP 9002, and
starts a sender thread.

**PreUpdate** (each 1 ms step, before physics):
1. Drain all queued motor packets on 9002. Accept only exactly 4 finite floats in [0, 1].
2. If the last valid packet is older than 0.25 s, or the sim is paused or rewound,
   command zero.
3. Map BF motors (RR, FR, RL, FL) to rotors (1, 2, 3, 0). Scale 0..1 to 0..6000 rad/s.
   Write the result to the model's `Actuators` component. The 4 MulticopterMotorModel
   systems read it in the same step.

**PostUpdate** (each step, after physics):
1. Read the body's pose, velocity, angular velocity and acceleration.
2. Build an **ideal IMU**. Gyro = angular velocity in the body frame. Accelerometer =
   *specific force* = (acceleration − gravity) in the body frame. At rest that reads
   +9.81 up, which is what a real accelerometer measures. Convert to Betaflight's
   axis convention (1.3).
3. Fake GPS (a synthetic latitude/longitude origin, pre-mirrored to match this
   firmware) and barometric pressure from height. Betaflight does not need them for
   ANGLE mode, but `MSP_ALTITUDE` uses the baro.
4. Store this packet for the sender thread.
5. Every 5 ms of sim time, send **ground truth** to fly.py on UDP 9005: 14 doubles
   `t, x, y, z, vx, vy, vz, qw, qx, qy, qz, p, q, r`. This stands in for an indoor
   motion-capture system.
6. Once a second, print an `[MSQTO]` status line: packets sent and received, height,
   rotor targets.

**Sender thread**: sends the latest sensor packet to Betaflight on UDP 9003 at an
even **1 kHz of wall-clock time**, with wall-clock timestamps. SITL rescales its
internal clock from the spacing of these timestamps, so uneven packets made its
clock wobble.

The bridge never applies forces itself. It only sets rotor speed targets, and
Gazebo's motor models produce thrust and torque.

---

## 1.8 Timing: what happens in real time

* Gazebo steps physics 1 ms at a time and tries to keep pace with the wall clock (RTF 1).
* Betaflight runs its loops on the wall clock, fed by 1 kHz sensor packets.
* fly.py runs at 50 Hz on the wall clock.

This is **asynchronous** SITL, not lockstep. Nobody waits for anybody. If Gazebo
falls behind real time (RTF 70 %), the drone's physics runs slower than its
controller expects. That acts like extra delay and can cause wobble. Keep RTF near
100 %. Close other heavy programs and turn off the ToF Sensors system if you don't
need it.

---

## 1.9 Limits of this simulation

It validates **software and logic**, not the real aircraft:

* **Perfect sensors.** The IMU has no noise, bias or vibration. fly.py uses perfect
  position from the simulator. The real drone will have neither.
* **Provisional physics.** Mass 200 g, inertia from simple shapes, max thrust from a
  preliminary test table, an *assumed* 6000 rad/s max rotor speed, assumed motor time
  constants. See `models/params.json`. No aerodynamic drag, ground effect, propwash or
  battery sag.
* **Betaflight stands in for the custom firmware.** Its gains are tuned for this
  model, not for the real drone.

### History (why the folder looks like this)

| Stage | What | Where now |
|---|---|---|
| X3 baseline (Sep 2026) | Gazebo's stock X3 quadcopter, flown with Gazebo's built-in velocity controller | `archive/x3_baseline/` |
| velocity_control_v1 (Oct 2026) | our msqto model, still Gazebo's velocity controller | `archive/velocity_control_v1/` |
| Betaflight SITL (26 Oct 2026) | real Betaflight as the stabiliser. Bridge v3, scheduler patch, yaw-sign fix. Hover/rise/square missions within 1.5 cm | this folder. Original files in `archive/betaflight_bringup/` |
| + ToF, worlds, planner (29 Oct 2026) | 6 ToF sensors, obstacle course, waypoint files, A* navigation | this folder |
