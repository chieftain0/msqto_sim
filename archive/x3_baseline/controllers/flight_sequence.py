import csv
import math
import threading
import time
from pathlib import Path

from gz.transport import Node
from gz.msgs.odometry_pb2 import Odometry
from gz.msgs.twist_pb2 import Twist
from gz.msgs.boolean_pb2 import Boolean


# ---------- Settings ----------

HEIGHT = 1.0
KP = 0.8
MAX_SPEED = 0.25

HOLD_TOLERANCE = 0.05       # metres
HOLD_DURATION = 20.0       # continuous simulation seconds in tolerance

DESCENT_SPEED = 0.10       # m/s
FINAL_DESCENT_SPEED = 0.04 # m/s near the floor

GROUND_TOLERANCE = 0.008   # 8 mm above/below starting height
STOP_SPEED = 0.015         # inferred vertical speed threshold, m/s
TOUCHDOWN_DURATION = 1.0   # seconds satisfying touchdown conditions

MISSION_TIMEOUT = 90.0    # simulation seconds


# ---------- Communication ----------

node = Node()
command_pub = node.advertise("/X3/gazebo/command/twist", Twist)
enable_pub = node.advertise("/X3/enable", Boolean)

lock = threading.Lock()
latest = None


def receive_odometry(msg):
    global latest
    p = msg.pose.position
    q = msg.pose.orientation
    stamp = msg.header.stamp

    sample = (
        stamp.sec + stamp.nsec * 1e-9,
        p.x, p.y, p.z,
        q.w, q.x, q.y, q.z,
        time.monotonic(),
    )

    with lock:
        latest = sample


def set_enabled(value):
    msg = Boolean()
    msg.data = value
    enable_pub.publish(msg)


def send_vertical_velocity(vz, quaternion):
    """Convert a world-vertical command into body coordinates."""
    norm = math.sqrt(sum(a * a for a in quaternion))
    if not math.isfinite(norm) or norm < 1e-9:
        raise RuntimeError("Invalid orientation")

    w, x, y, z = (a / norm for a in quaternion)

    msg = Twist()
    msg.linear.x = 2 * (x*z - w*y) * vz
    msg.linear.y = 2 * (y*z + w*x) * vz
    msg.linear.z = (1 - 2 * (x*x + y*y)) * vz
    msg.angular.z = 0.0
    command_pub.publish(msg)


if not node.subscribe(
    Odometry, "/model/x3/odometry", receive_odometry
):
    raise RuntimeError("Could not subscribe to odometry")


# ---------- Logging ----------

log_dir = Path.home() / "capstone_drone" / "logs"
log_dir.mkdir(parents=True, exist_ok=True)
log_path = log_dir / f"flight_sequence_{time.time_ns()}.csv"

completed = False
phase = "INITIALIZING"

print("Start with X3 resting on the floor and Gazebo playing.")
print("Do not send other motor or velocity commands.")
print("Ctrl+C aborts and requests zero velocity.")
print(f"CSV: {log_path}")

try:
    time.sleep(1.0)  # Allow communication discovery.

    waiting_since = time.monotonic()
    start_time = None
    last_t = None
    last_z = None
    last_print = None

    ground_z = None
    target_z = None
    initial_x = None
    initial_y = None

    hold_since = None
    touchdown_since = None
    landed_since = None
    estimated_vz = 0.0

    with log_path.open("w", newline="") as log_file:
        writer = csv.writer(log_file)
        writer.writerow([
            "elapsed_sim_s",
            "phase",
            "x_m", "y_m", "height_m",
            "ground_reference_m",
            "target_height_m",
            "height_error_m",
            "command_world_vz_m_s",
            "estimated_world_vz_m_s",
            "horizontal_drift_m",
            "roll_deg", "pitch_deg",
            "hold_elapsed_s",
        ])

        while True:
            with lock:
                sample = latest

            if sample is None:
                if time.monotonic() - waiting_since > 10:
                    raise RuntimeError("No odometry. Check Gazebo Play.")
                time.sleep(0.02)
                continue

            t, px, py, z, qw, qx, qy, qz, received_at = sample

            if not all(math.isfinite(a) for a in sample):
                raise RuntimeError("Invalid numerical measurement")

            if time.monotonic() - received_at > 2:
                raise RuntimeError("Odometry stopped or Gazebo paused")

            if last_t is not None:
                if t < last_t:
                    raise RuntimeError("Simulation reset detected")
                if t == last_t:
                    time.sleep(0.01)
                    continue

                dt = t - last_t
                if dt > 0.25:
                    raise RuntimeError("Large gap in odometry timestamps")

                # Estimate vertical speed from height changes.
                # Low-pass filter with a 0.1-second time constant.
                raw_vz = (z - last_z) / dt
                alpha = dt / (0.1 + dt)
                estimated_vz += alpha * (raw_vz - estimated_vz)

            if start_time is None:
                # Require a freshly restarted, grounded X3.
                ground_z = z
                target_z = ground_z + HEIGHT
                initial_x, initial_y = px, py
                start_time = t
                phase = "TAKEOFF"
                set_enabled(True)
                print(f"Ground reference: {ground_z:.3f} m")
                print(f"Flight target:    {target_z:.3f} m")

            elapsed = t - start_time

            if elapsed > MISSION_TIMEOUT:
                raise RuntimeError("Mission timeout")

            norm = math.sqrt(qw*qw + qx*qx + qy*qy + qz*qz)
            if norm < 1e-9:
                raise RuntimeError("Invalid quaternion")

            w, x, y, zz = (
                a / norm for a in (qw, qx, qy, qz)
            )
            roll = math.atan2(
                2 * (w*x + y*zz), 1 - 2 * (x*x + y*y)
            )
            pitch = math.asin(
                max(-1.0, min(1.0, 2 * (w*y - zz*x)))
            )

            error = target_z - z
            hold_elapsed = 0.0
            vz_command = 0.0

            if phase in ("TAKEOFF", "HOLD"):
                vz_command = max(
                    -MAX_SPEED, min(MAX_SPEED, KP * error)
                )

                if abs(error) <= HOLD_TOLERANCE:
                    if hold_since is None:
                        hold_since = t
                        phase = "HOLD"
                        print("Within tolerance: starting 20-second hold.")

                    hold_elapsed = t - hold_since

                    if hold_elapsed >= HOLD_DURATION:
                        phase = "DESCENT"
                        print("Hold complete. Starting descent.")
                else:
                    if hold_since is not None:
                        print("Outside tolerance: restarting hold timer.")
                    hold_since = None
                    phase = "TAKEOFF"

            if phase == "DESCENT":
                # Reduce descent speed within 15 cm of starting height.
                clearance = z - ground_z
                vz_command = (
                    -DESCENT_SPEED
                    if clearance > 0.15
                    else -FINAL_DESCENT_SPEED
                )

                touchdown_candidate = (
                    abs(clearance) <= GROUND_TOLERANCE
                    and abs(estimated_vz) < STOP_SPEED
                    and abs(roll) < math.radians(10)
                    and abs(pitch) < math.radians(10)
                )

                if touchdown_candidate:
                    if touchdown_since is None:
                        touchdown_since = t

                    if t - touchdown_since >= TOUCHDOWN_DURATION:
                        phase = "LANDED"
                        landed_since = t
                        vz_command = 0.0
                        print("Touchdown inferred. Disabling controller.")
                else:
                    touchdown_since = None

            if phase == "LANDED":
                # Repeated shutdown requests; observe for another 2 s.
                set_enabled(False)
                vz_command = 0.0
            else:
                send_vertical_velocity(
                    vz_command, (qw, qx, qy, qz)
                )

            drift = math.hypot(px - initial_x, py - initial_y)

            # Altitude target/error apply only during takeoff and hold.
            target_for_log = (
                target_z if phase in ("TAKEOFF", "HOLD") else ""
            )
            error_for_log = (
                error if phase in ("TAKEOFF", "HOLD") else ""
            )

            writer.writerow([
                elapsed, phase,
                px, py, z, ground_z,
                target_for_log, error_for_log,
                vz_command, estimated_vz, drift,
                math.degrees(roll), math.degrees(pitch),
                hold_elapsed,
            ])

            if last_print is None or t - last_print >= 1:
                print(
                    f"t={elapsed:5.1f}s  {phase:8s}  "
                    f"z={z:.3f}m  cmd={vz_command:+.3f}m/s  "
                    f"drift={drift:.3f}m"
                )
                log_file.flush()
                last_print = t

            if phase == "LANDED" and t - landed_since >= 2:
                if (
                    abs(z - ground_z) > GROUND_TOLERANCE
                    or abs(estimated_vz) >= STOP_SPEED
                    or abs(roll) >= math.radians(10)
                    or abs(pitch) >= math.radians(10)
                ):
                    raise RuntimeError(
                        "Post-shutdown ground check failed"
                    )

                completed = True
                print("Sequence complete; ground check passed.")
                break

            last_t, last_z = t, z
            time.sleep(0.01)

except KeyboardInterrupt:
    print("\nAborted by user.")

except RuntimeError as exc:
    print(f"\nAborted: {exc}")

finally:
    for _ in range(5):
        if completed or phase == "LANDED":
            set_enabled(False)
        else:
            # Do not intentionally cut thrust while airborne.
            command_pub.publish(Twist())
        time.sleep(0.05)

    if not completed:
        print("Test incomplete. Inspect Gazebo before continuing.")
        if phase != "LANDED":
            print("Zero velocity requested; drone may still be airborne.")

    print(f"CSV saved: {log_path}")
