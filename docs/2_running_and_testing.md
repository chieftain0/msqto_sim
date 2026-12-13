# 2. Running and testing, by hand

Everything here runs on the **Ubuntu 24.04 machine with Gazebo Jetty** (the lab
laptop). The repo is assumed to be at `~/msqto` and Betaflight at
`~/msqto_sitl/betaflight`. Commands are run from `~/msqto/simulation` unless they say
otherwise. Use `/usr/bin/python3` for anything that talks to Gazebo, because the
Gazebo Python bindings are installed for the system Python only.

## 2.1 Folder map

| Path | What it is | Edit it? |
|---|---|---|
| `fly.py` | run missions (check, hover, rise, waypoints, navigate) | yes |
| `msqto_sim/` | Python library: links, control, flight logic, ToF, planner | yes |
| `models/params.json`, `models/build_model.py` | drone parameters and the generator | yes, then regenerate |
| `models/msqto/` | **generated** drone model (model.sdf) | no, regenerate instead |
| `worlds/` | `lab.sdf` (empty), `obstacle_course.sdf`, `corridor.sdf`, `loop.sdf`, `rooms.sdf`, `curved.sdf` | yes |
| `missions/` | waypoint files (JSON) and planned paths | yes |
| `bridge/` | C++ Gazebo↔Betaflight plugin | rarely. Rebuild after changes |
| `betaflight/` | reference `eeprom.bin` config + required firmware patch | via the CLI only |
| `scripts/` | `start_betaflight.sh`, `start_gazebo.sh` | rarely |
| `ros2_localization/` | ROS 2 container: imu_filter_madgwick + robot_localization + our bridge (guide 3) | config only |
| `sparse_gslam_ros/` | ROS 1 container: the original sparse-gslam + our live adapter (guide 3) | config only |
| `tools/` | CLI client, ground tests, planner, plotting, dry run, localization plots and replays | yes |
| `tests/` | offline checks: `python3 -m unittest discover -s tests` | yes |
| `docs/` | these guides | |
| `archive/` | earlier stages, kept for reference (not maintained) | no |
| `logs/`, `runtime/`, `bridge/build/` | per-run output, git-ignored | |

## 2.2 One-time setup

```bash
# Python packages from apt (do not pip-install over the Gazebo bindings)
sudo apt install python3-matplotlib python3-gz-transport15 python3-gz-msgs12

# Betaflight SITL at the pinned commit, with our scheduler fix
git clone https://github.com/betaflight/betaflight.git ~/msqto_sitl/betaflight
cd ~/msqto_sitl/betaflight
git checkout 4fc1520c5a5decddc8ef07ad57c0e766ea8747ba
git apply ~/msqto/simulation/betaflight/scheduler_fix.patch
make CONFIG=SITL_GAZEBO -j8         # -> obj/main/betaflight_SITL_SITL_GAZEBO.elf
# (the config repo under src/config was at e1d87e7 for the validated build)

# The bridge plugin
cd ~/msqto/simulation
cmake -S bridge -B bridge/build -DCMAKE_BUILD_TYPE=RelWithDebInfo
cmake --build bridge/build -j8      # -> bridge/build/libMsqtoBetaflightBridge.so

# Sanity checks that need no simulator
python3 -m unittest discover -s tests
gz sdf -k models/msqto/model.sdf    # SDF validity check
```

If you already have Betaflight built from the earlier package, nothing to redo: the
scripts use the same `~/msqto_sitl/betaflight` path. Set `BF_DIR=/other/path` to use
another location.

## 2.3 Every session: three terminals

**Order matters: Betaflight first, then Gazebo, then your script.**

```bash
# Terminal 1: flight controller
bash scripts/start_betaflight.sh            # add --reset to restore the reference config

# Terminal 2: simulator (in the VNC desktop, so the GUI can open)
bash scripts/start_gazebo.sh                # or: bash scripts/start_gazebo.sh obstacle_course

# Terminal 3: missions
/usr/bin/python3 fly.py check
```

What healthy output looks like:

* Terminal 1 prints Betaflight's start-up lines and then stays quiet.
* Terminal 2 prints `[MSQTO] Bridge v3 ready ...`. After that it prints one line per
  second: `[MSQTO] t=... fdm=<growing> motor_packets=<growing> bad=0 ... z=0.029`.
  If `motor_packets` stays at 0, Betaflight is not receiving or not answering: was it
  started first?
* GUI: the drone sits on the floor. It is only 10 cm wide, so right-click it in the
  entity tree and choose "Move to". Keep an eye on RTF in the bottom bar.

To stop: Ctrl+C in each terminal. **Restart both Gazebo and Betaflight between
missions** if anything odd happened. It is cheap and avoids chasing stale state.

## 2.4 Looking inside Gazebo with `gz`

In any new terminal, first:

```bash
export GZ_PARTITION=msqto          # same as start_gazebo.sh, or you will see nothing
```

| Command | What you learn |
|---|---|
| `gz topic -l` | all topics. Expect `/msqto/odometry`, `/msqto/tof/front`... (ToF only in obstacle_course) |
| `gz topic -e -t /msqto/odometry -n 1` | one true pose/velocity message |
| `gz topic -e -t /msqto/tof/front -n 1` | one ToF scan: `ranges` holds 16 zone distances (4×4), `inf` = nothing within 4 m |
| `gz topic -i -t /msqto/tof/down` | message type and publishers of a topic |
| `gz topic -f -t /msqto/tof/down` | publish rate. Should be ~30 Hz |
| `gz model --list` | models in the world |
| `gz model -m msqto -p` | the drone's pose |
| `gz service -l` | services. World control is `/world/<world name>/control` |

Pause and resume the simulation (world name is `msqto_lab` or `msqto_obstacle_course`):

```bash
gz service -s /world/msqto_lab/control --reqtype gz.msgs.WorldControl \
  --reptype gz.msgs.Boolean --timeout 3000 --req 'pause: true'     # 'pause: false' to resume
```

Move the drone (only while disarmed):

```bash
gz service -s /world/msqto_lab/set_pose --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean \
  --timeout 3000 --req 'name: "msqto", position: {x: 1.0, y: 0.0, z: 0.05}'
```

Pausing or resetting while armed makes the bridge cut the motors (stale or rewound
time). Betaflight will then stay armed with no physics, so disarm first.

## 2.5 Talking to Betaflight

### CLI

```bash
python3 tools/bf_cli.py status          # look at "Arming disable flags"
python3 tools/bf_cli.py tasks           # GYRO / PID / RX rates. All must be non-zero
python3 tools/bf_cli.py "get angle_limit" "get rates_type"
python3 tools/bf_cli.py diff            # every setting that differs from the defaults
python3 tools/bf_cli.py "set angle_limit = 45" save    # change + persist in runtime/eeprom.bin
```

* The CLI blocks arming while active, and `save` reboots Betaflight (SITL exits).
  Treat the CLI as a setup step: when you are done, **restart Betaflight and Gazebo**
  before flying.
* A setting you saved lives in `runtime/eeprom.bin`. To make it the team's reference,
  copy it to `betaflight/eeprom.bin`, save `python3 tools/bf_cli.py diff` to
  `betaflight/config_diff.txt`, and commit both.
* If you change rates or `angle_limit`, update `ANGLE_LIMIT_DEG` / `RATE_*` in
  `msqto_sim/control.py`.

### Betaflight Configurator (GUI)

The Configurator speaks MSP over WebSocket, so put a proxy in front of TCP 5761:

```bash
sudo apt install websockify
websockify 127.0.0.1:6761 127.0.0.1:5761
```

In Configurator, enable manual connection and connect to `ws://127.0.0.1:6761`.
You can then watch the attitude, motors, receiver channels and modes live. **Close it
(and websockify) before running fly.py or ground_test.py**, because only one MSP
client is allowed.

### Flying the sticks yourself (Python REPL)

The best way to really understand arming, modes and throttle. With Betaflight and
Gazebo running:

```text
$ cd ~/msqto/simulation && /usr/bin/python3
>>> from msqto_sim.bf_link import RcSender, Msp
>>> rc = RcSender(); rc.start()          # starts streaming sticks at 50 Hz (throttle low, disarmed)
>>> msp = Msp(); bit = msp.arm_bit()
>>> rc.set(angle=2000)                   # ANGLE mode switch on
>>> rc.set(arm=2000)                     # arm switch on (wait ~3 s after start first)
>>> bool(msp.status()['mode_flags'] >> bit & 1)    # True = armed
>>> msp.motors()                         # idle motor outputs
>>> rc.set(throttle=1300)                # motors faster, no lift-off yet
>>> msp.motors()
>>> rc.set(throttle=1000); rc.kill()     # throttle down, disarm, stop streaming
```

Watch the rotor stripes in the GUI. Going above ~1660 lifts off, and nothing holds
height or position then, so use `rc.kill()` quickly.

## 2.6 Missions

```bash
/usr/bin/python3 fly.py check                        # ALWAYS first after any change
/usr/bin/python3 fly.py hover
/usr/bin/python3 fly.py rise
/usr/bin/python3 fly.py waypoints missions/square.json
/usr/bin/python3 fly.py waypoints missions/helix.csv --z-offset 0.3 --smooth   # fly through, no stops
/usr/bin/python3 fly.py waypoints missions/helix.csv --z-offset 0.3 --smooth --yaw-mode face  # nose along the path
/usr/bin/python3 fly.py waypoints missions/square.json --yaw-mode face        # nose along each leg
/usr/bin/python3 fly.py navigate --goal 5.25 0       # needs: start_gazebo.sh obstacle_course
/usr/bin/python3 fly.py waypoints missions/corridor.json --estimator tof   # needs: start_gazebo.sh corridor
/usr/bin/python3 fly.py waypoints missions/rooms.json --estimator graphslam-original --attitude ros2 --position ros2 --wall-heading
                                                     # the full localization pipeline: guide 3.15
/usr/bin/python3 fly.py --help                       # all options, including every gain
```

* `check` takes off to 0.5 m and applies ±5° roll and pitch steps. Each must tilt the
  commanded way and recover. A FAIL means a sign or mapping problem, so do not fly
  further.
* Any gain or limit can be overridden for one run, e.g.
  `fly.py hover --kp-z 150 --hover 1650` or `fly.py waypoints missions/square.json --xy-speed 0.5`.
  Change **one** thing at a time and compare logs.
* Each run writes `logs/flight_<mission>_<time>.csv`. Plot it:

```bash
python3 tools/plot_flight.py logs/flight_hover_20261030_101500.csv
python3 tools/plot_flight.py logs/flight_navigate_....csv --world worlds/obstacle_course.sdf
```

For waypoint missions, the mission report gives the Euclidean (3-D) errors, a 3-D
path, and the control cascade (position error, velocity command vs actual, attitude
command vs actual, heading vs direction of travel):

```bash
python3 tools/waypoint_error.py logs/flight_waypoints_<time>.csv missions/helix.csv --z-offset 0.3
python3 tools/plot_mission.py   logs/flight_waypoints_<time>.csv missions/helix.csv --z-offset 0.3
python3 tools/animate_flight.py logs/flight_waypoints_<time>.csv --mission missions/helix.csv --z-offset 0.3
```

`animate_flight.py` writes an MP4 (needs `sudo apt install ffmpeg`, else a GIF) of the
drone flying its logged path, 2× real time by default (`--speed`). With ToF data
(obstacle course), `tools/tof_compare.py LOG --world worlds/obstacle_course.sdf --plot`
compares each sensor's reading with a ray-traced prediction from the true pose.

**Dry runs without the simulator.** `tools/dry_run.py` runs any `fly.py` mission
through the real flight code against a crude built-in drone model, on any computer,
in seconds. Use it to check a mission file or a code change before going to Gazebo;
its numbers are not Gazebo predictions (no Betaflight, simplified thrust and height
response). The ToF sensors are simulated by ray-casting the `--world` file (default
obstacle course), so `navigate` and `--estimator tof` work too:

```bash
python3 tools/dry_run.py waypoints missions/helix.csv --z-offset 0.3 --smooth
python3 tools/dry_run.py waypoints missions/corridor.json --estimator tof --world worlds/corridor.sdf
python3 tools/dry_run.py navigate --estimator tof
```

**Position from ToF only** (guide 4): `fly.py ... --estimator tof` flies on
an estimate from the ToF sensors and attitude instead of Gazebo's position.
`python3 tools/plot_estimate.py LOG` prints the estimate − truth error per axis and
writes `<log>_estimate.png` (estimate vs truth, error with the filter's ±2σ band, walls
in view). The full pipeline (ToF odometry + the original sparse-gslam + robot_localization)
needs its two containers; see [guide 3](3_localization_and_slam.md), section 3.15.

**Recording a video of Gazebo.** In the Gazebo window, open the plugin menu (⋮, top
right), search for **Video recorder**, and use its record button; it saves an MP4
when you stop. Or record the screen: `ffmpeg -f x11grab -framerate 30 -i $DISPLAY
gazebo.mp4` (Ctrl+C to stop) or any screen recorder. Start recording, then the
mission. With headless Gazebo (`HEADLESS=1`) there is no window to record: use
`animate_flight.py` instead.

How to read the plot: **Tracking error** should stay within a few cm and settle back
to ~0 at each waypoint. **Attitude** should show clean tilts during moves and ~0 when
holding. A sustained oscillation there means a gain is too high. **RC sticks** near
1150 or 1850 (throttle) or a tilt stuck at ±12° means the controller is saturated. The
truth vs Betaflight roll lines should overlap.

## 2.7 Ground tests

```bash
/usr/bin/python3 tools/ground_test.py axes     # after changing model geometry, motors, mixer, bridge
/usr/bin/python3 tools/ground_test.py hover    # after changing mass or thrust: finds lift-off throttle
```

`axes` arms at low throttle in ACRO mode. On the floor the drone can't rotate, so a
small stick input makes Betaflight keep pushing the motors that *would* rotate it.
The test checks those are the right motors, in both Betaflight's output and the
bridge's rotor targets. `hover` ramps throttle to find lift-off. Use a value ~20 µs
below it as `--hover` in fly.py.

## 2.8 Common workflows

**Change the drone (mass, thrust, ToF settings...)**
1. Edit `models/params.json` (or geometry constants in `models/build_model.py`).
2. `python3 models/build_model.py`. It prints mass, inertia and hover rotor speed.
3. `python3 -m unittest discover -s tests`
4. Restart Gazebo, then `ground_test.py axes`, then `ground_test.py hover`. Update `--hover`.
5. `fly.py check`, then the other missions.

**Make a new world**
1. Copy `worlds/obstacle_course.sdf` to `worlds/my_world.sdf` and edit the obstacles.
   Each one is a static `<model>` with a `<pose>` and a box/cylinder `<collision>` + `<visual>`.
2. `python3 tools/plan_path.py --world worlds/my_world.sdf --goal X Y --plot` and look
   at the PNG. The planner reads the same collisions Gazebo does.
3. `bash scripts/start_gazebo.sh my_world`

**Write your own mission**
- Waypoint list: copy `missions/square.json`. Use `"frame": "start"` for offsets from the
  take-off point, `"world"` for Gazebo coordinates.
- New behaviour: add a branch in `fly.py` `main()` using `Flight` methods (`takeoff`,
  `hold`, `go_to`, `follow`, `land`). Or write your own script that builds a `Flight`.

(`tools/stand_in_sim.py`, a stand-in physics model for Betaflight without Gazebo, is in
`archive/tools/`.)

## 2.9 Troubleshooting

| Symptom | Likely cause → fix |
|---|---|
| `Cannot bind UDP 9002` in Gazebo | another Gazebo/bridge still running → `pkill -f "gz sim"`; check `ss -lunp \| grep 900` |
| fly.py: `no ground truth on UDP 9005` | Gazebo not running, bridge not loaded (`[MSQTO] Bridge v3 ready` missing), or another script holds 9005 |
| fly.py: `cannot reach Betaflight MSP` | Betaflight not running, or Configurator/websockify/another script is connected |
| `Betaflight would not arm` | `python3 tools/bf_cli.py status`, read the flags, then **restart Betaflight** (the CLI itself blocks arming) |
| `tasks` shows GYRO rate 0 / `BOOTGRACE` never clears | firmware built without `scheduler_fix.patch` |
| Gazebo: `Unable to find uri[model://msqto]` | started `gz sim` by hand without `GZ_SIM_RESOURCE_PATH`. Use `start_gazebo.sh` |
| Gazebo: bridge plugin not found | `bridge/build` missing → rebuild (2.2) |
| drone wobbles more than usual | RTF below ~95 % (close programs, use lab world without Sensors), or a gain changed |
| `no ToF data` | world without the Sensors system (use `obstacle_course`), rendering failed (look for ogre2 errors in the Gazebo log), or wrong `GZ_PARTITION` |
| `recovery check FAILED` | sign/mapping error: model, bridge or Betaflight config changed. Run `ground_test.py axes` |
| `start_betaflight.sh`: revision changed | the Betaflight checkout moved off the pinned commit. Check out `4fc1520c...` again |

## 2.10 Exercises: becoming independent

Do these yourself, without AI. Each one teaches one piece:

1. **Read the bridge.** Find where motor packets are validated, where the BF→rotor
   mapping is, and where the 9005 truth packet is built. Change the 1 Hz `[MSQTO]` log
   line to also print the drone's x and y. Rebuild, run, check.
2. **Hand-fly in the REPL** (2.5). Find the throttle where the motors spin but the
   drone does not lift, and the lift-off throttle. Compare with `ground_test.py hover`.
3. **Tune altitude.** Run `fly.py rise` with `--kp-z 60`, then `--kp-z 250`, then
   `--ki-z 0`. Plot each and describe what P and I do.
4. **Break it on purpose.** In a scratch copy of `control.py` flip the sign of
   `roll_deg`. Run `fly.py check` and watch the recovery check catch it. Restore.
5. **Mission file.** Write a figure-eight or a 1 m triangle as JSON and fly it at
   `--xy-speed 0.2` and `0.6`. Compare the tracking error.
6. **World editing.** Add a wall to the obstacle course, plan around it with
   `plan_path.py --plot`, then fly `navigate`.
7. **Read the ToF.** With the obstacle course running, `gz topic -e` the front sensor,
   then `set_pose` the drone 0.5 m from a wall and check the reading changes as expected.
