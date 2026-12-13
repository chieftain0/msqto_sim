# MSQTO 1003 provisional simulation package

This package is for Gazebo Jetty (Sim 10, Transport 15), Ubuntu 24.04, and
`/usr/bin/python3`. It does not run Betaflight, PX4, or your real firmware.
Gazebo's MulticopterVelocityControl stabilizes the model. The Python mission
adds a position-to-velocity outer loop using ideal simulator pose feedback.

## Installation on the Ubuntu laptop

Extract the archive under `~/msqto/simulation/`. This produces
`~/msqto/simulation/msqto_sim_v1/`, separate from the existing X3 files.

```bash
sudo apt update
sudo apt install python3-matplotlib python3-numpy python3-tk unzip
cd ~/msqto/simulation/msqto_sim_v1
/usr/bin/python3 build_model.py
/usr/bin/python3 check_package.py
gz sdf -k worlds/msqto_1003.sdf
```

Your working Gazebo installation should already include the unversioned imports
`gz.transport` and `gz.msgs`. If missing, install `python3-gz-transport15` and
`python3-gz-msgs12` from your existing Gazebo apt repository. Do not use pip to
replace these packages. `check_package.py` is an offline test, not a flight test.
Read the SDF check output and resolve any errors before launching.

## Stage 1: spawn, scale, and ground contact

Use a terminal inside the RealVNC desktop, so Gazebo has a graphical display:

```bash
cd ~/msqto/simulation/msqto_sim_v1
export GZ_PARTITION=msqto_lab
gz sim -v 3 worlds/msqto_1003.sdf
```

Press Play, let the model settle, and select/focus `msqto_1003` in the entity tree.
It is only 10 cm wide, so zoom in. The orange marker indicates the front.
Propellers are translucent disks, not detailed rotating blades. The battery is
under the electronics body and acts as a simple flat landing contact.
No Fuel downloads or custom resource paths are required.

Expected: model settles near z=0.029 m, remains level, and does not fall through
the floor. No script should be running yet. If it shakes on the floor, resolve
contact/model issues before flight. Do not interpret this as airborne instability.

In a second remote terminal (VS Code is fine):

```bash
export GZ_PARTITION=msqto_lab
gz topic -l
gz topic -e -t /msqto/odometry
```

Stop the topic echo with Ctrl+C. Check for `/msqto/odometry` and no plugin errors.
The command topics are `/msqto/cmd_vel` and `/msqto/enable`.

## Stage 2: automated takeoff, hover, landing

```bash
cd ~/msqto/simulation/msqto_sim_v1
export GZ_PARTITION=msqto_lab
/usr/bin/python3 mission.py --mission hover
```

The script waits for one second of stationary grounded pose. It requests a 1 m
rise, stays within 5 cm horizontal/vertical tolerance and below 0.05 m/s for
20 continuous seconds, then descends. Near the original floor height, low
speed and low tilt must persist for one second before motor disable is requested.
The model must remain stable on the ground for two further seconds to complete.
Landing uses a flat-floor height heuristic, not a contact sensor. It is specific
to this world. Disable requests are logged, but actual motor RPM is not logged.

Freshly close and reopen the world before EVERY mission. Press Play and settle.
Do not reset time during a run. Run only one controller at a time. Do not run
the old X3 controller against this model.

Ctrl+C or a detected problem requests zero velocity; it does not land the drone.
It can remain airborne. Pause Gazebo, stop the script, and restart the world.
A stalled simulation/odometry stream for >3 wall seconds aborts the mission.
Other guards: 200 s simulation timeout, 35 degree tilt, 2 m horizontal radius,
2.2 m height, >0.1 s odometry gaps, non-finite data, or time moving backwards.
These are simulation diagnostics, not real-aircraft failsafes.

## Stage 3: Matplotlib plots

The mission prints the exact CSV path. After it ends:

```bash
/usr/bin/python3 plot_flight.py logs/REPLACE_WITH_PRINTED_FILENAME.csv
```

This works through SSH without a GUI and writes a PNG plus `_metrics.json`
alongside the CSV. Open the PNG in VS Code. The other JSON next to the CSV
records mission status and the model configuration used for that run.

For live updates, use a THIRD terminal in the RealVNC desktop while a mission runs:

```bash
cd ~/msqto/simulation/msqto_sim_v1
/usr/bin/python3 plot_flight.py logs/REPLACE_WITH_PRINTED_FILENAME.csv --watch
```

Close the plot to stop watching. Run the non-watch command again after flight
for final results. The plotting process never controls the drone. Do not start
the GUI plot in an SSH terminal without a display; use VNC for `--watch`/`--show`.

Plots: top-down waypoint path; height and target; estimated world velocities;
velocity commands; roll/pitch; estimated roll/pitch rates. Vertical lines mark
phase changes. Landing's plotted height target is the floor reference, while
the controller uses a limited downward velocity.

## Stages 4-6: further missions (fresh world for each)

```bash
/usr/bin/python3 mission.py --mission rise
```

Rise: 1.0 m / hold 20 s, 1.4 m / hold 8 s, 0.6 m / hold 8 s, 1.0 m / hold 8 s,
then land. Heights are relative to the starting grounded reference.

```bash
/usr/bin/python3 mission.py --mission waypoints
```

Waypoints: takeoff and hold, then a 0.5 m square in world x/y at 1 m height:
(0.5,0), (0.5,0.5), (0,0.5), (0,0), then land. Corners have 5 s dwells, home 8 s.
Horizontal velocity magnitude and vertical velocity are limited to 0.20 m/s.
Yaw rate is commanded zero; absolute yaw is not an outer-loop controlled state.

```bash
/usr/bin/python3 mission.py --mission wobble
```

Wobble: takeoff and hold, request +0.20 m/s world x for 1 s while maintaining
height, then return to the initial x/y and hold 15 continuous seconds in
tolerance before landing. The short maneuver excites a recovery response;
it is NOT a simulated wind impulse, rotor imbalance, or vibration measurement.

For first-run acceptance, require completion without tipping, growing
oscillations, timeout, or excessive drift. The 5 cm position band is an initial
engineering target, not a certified criterion. Inspect final five-second hold
windows in metrics: mean tilt, standard deviation about the mean, peak-to-peak
tilt, and position RMSE. A momentary tilt during horizontal motion is expected;
look for sustained/growing oscillations AFTER commands settle.

If wobble appears, send the CSV, its status/config JSON, generated model_report,
and terminal errors. Do not immediately change multiple gains. To distinguish
numerical behavior, repeat the same mission with a 0.0005 s physics step:

```bash
/usr/bin/python3 build_model.py --step 0.0005
```

Restart Gazebo to load the regenerated world. Restore default with
`/usr/bin/python3 build_model.py`. Edit `config.json` to vary motor lag or
attitude damping ONE AT A TIME, regenerate, restart, and repeat. Do not regenerate
while a flight is running: metadata must describe the world actually loaded.

## Model assumptions and limits

* 100 x 100 mm total propeller footprint, 40 mm propeller diameter, no guards.
* Motor centers at (+/-30,+/-30) mm; roll/pitch lever arms 30 mm; radial arms 42.4 mm.
* Electronics visual/collision box 40 x 40 x 12 mm.
* Battery envelope 68 x 40 x 21 mm, center at body z=-18.5 mm; 100 g pack.
* Body/frame/electronics residual 82.6 g lumped into a central box inertia.
  Arms are rigid geometry with their mass included in that residual, so their
  true distributed inertia is not captured. Motor mass is included in base inertia.
* Each motor is 3.35 g at z=10 mm; each propeller 1 g disk at z=18 mm.
* Total 200 g, center of mass body z=-8.22 mm.
* Aggregate principal inertia about COM is approximately
  (6.8672e-5, 9.3872e-5, 1.06328e-4) kg m^2.
* Maximum rotor thrust 1.20663 N from the user's preliminary 123 gf test table.
  Not independently verified for the precise propeller/voltage.
* 6000 rad/s maximum rotor speed is an ASSUMED calibration scale, not measured RPM.
  kf = 1.20663 / 6000^2 = 3.35175e-8 N/(rad/s)^2.
* Motor time constants 20 ms up / 30 ms down and torque/thrust ratio 0.006 m
  are assumed. They strongly affect oscillation predictions.
* Rotor joint visualization is slowed 100x. It is not physical rotor RPM.
* Attitude gains use the estimated inertia and a provisional 10 rad/s natural
  frequency, damping ratio 1.0. Initial velocity gain is mass x 3 per axis.
  Gains are not validated flight tuning. Gazebo plugin divides gains by inertia
  or mass internally; X3 gains must not be copied blindly to this tiny model.
* Air drag, propwash interaction, ground effect, frame flexibility, sensor noise,
  battery sag/endurance, motor imbalance, and electrical behavior are omitted.
* The 2S pack / STSPIN32F0 supply compatibility remains a hardware design issue.
* This model can reveal control oscillation within these assumptions. It cannot
  establish that the physical drone will or will not wobble.

## Files and provenance

`build_model.py` regenerates the model SDF, inlined world SDF, and model_report.
`config.json` contains editable assumed propulsion and tuning parameters.
`mission.py` logs at the received odometry rate (requested 100 Hz). Filtered
finite differences estimate velocities and Euler-angle rates; they are not IMU
measurements or unfiltered angular-body rates. Source pose remains ground truth.
`check_package.py` tests state logic, frames, footprint, mass, and inertia.
`plot_flight.py` reads CSV independently and creates plots and summary metrics.

API/source references used:
https://gazebosim.org/api/sim/10/classgz_1_1sim_1_1systems_1_1MulticopterVelocityControl.html
https://gazebosim.org/api/transport/15/python.html
https://github.com/gazebosim/gz-sim/blob/gz-sim10/examples/worlds/multicopter_velocity_control.sdf
https://github.com/gazebosim/gz-sim/blob/gz-sim10/src/systems/multicopter_control/LeeVelocityController.cc
https://www.hglrc.com/products/specter-1003-10000kv-brushless-motor
https://www.molicel.com/wp-content/uploads/Product-Data-Sheet-of-INR-18650-P30B-80111-1.pdf

Offline validation at creation: Python compilation, six logical/model tests,
and Matplotlib rendering with synthetic test data. No Gazebo executable was
available in the authoring environment. SDF runtime loading, actual closed-loop
flight, and graphical live plotting must be tested on the Ubuntu laptop.

After a successful first flight, from `~/msqto`, review `git status` and commit
the new `simulation/msqto_sim_v1/` folder and selected results. Preserve your X3
baseline tag. Do not mistake this new unvalidated model for that working baseline.
