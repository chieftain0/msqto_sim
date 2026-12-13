import csv
import math
import threading
import time
from pathlib import Path

from gz.transport import Node
from gz.msgs.odometry_pb2 import Odometry
from gz.msgs.twist_pb2 import Twist
from gz.msgs.boolean_pb2 import Boolean


# ---------- Controller settings ----------

HEIGHT = 1.0       # Height above initial position, metres
KP = 0.8           # Proportional gain, 1/second
MAX_SPEED = 0.25   # Maximum vertical speed, metres/second

ODOMETRY_TOPIC = "/model/x3/odometry"
COMMAND_TOPIC = "/X3/gazebo/command/twist"
ENABLE_TOPIC = "/X3/enable"


# ---------- Gazebo communication ----------

node = Node()

command_pub = node.advertise(COMMAND_TOPIC, Twist)
enable_pub = node.advertise(ENABLE_TOPIC, Boolean)

lock = threading.Lock()
latest = None


def receive_odometry(msg):
    """Store the latest measurement from Gazebo."""
    global latest

    stamp = msg.header.stamp
    q = msg.pose.orientation

    sample = (
        stamp.sec + stamp.nsec * 1e-9,
        msg.pose.position.z,
        q.w,
        q.x,
        q.y,
        q.z,
        time.monotonic(),
    )

    with lock:
        latest = sample


def send_velocity(vz_world, quaternion):
    """Convert world-vertical velocity to body-frame velocity."""
    norm = math.sqrt(sum(value * value for value in quaternion))

    if not math.isfinite(norm) or norm < 1e-9:
        raise RuntimeError("Invalid orientation received")

    w, x, y, z = (value / norm for value in quaternion)

    msg = Twist()

    # R^T * [0, 0, vz_world]: world frame to body frame.
    msg.linear.x = 2 * (x * z - w * y) * vz_world
    msg.linear.y = 2 * (y * z + w * x) * vz_world
    msg.linear.z = (1 - 2 * (x * x + y * y)) * vz_world

    msg.angular.z = 0.0

    command_pub.publish(msg)


if not node.subscribe(
    Odometry,
    ODOMETRY_TOPIC,
    receive_odometry,
):
    raise RuntimeError("Could not subscribe to X3 odometry")


# ---------- CSV logging ----------

log_dir = Path.home() / "capstone_drone" / "logs"
log_dir.mkdir(parents=True, exist_ok=True)

log_path = log_dir / f"altitude_{time.time_ns()}.csv"


# ---------- Main control loop ----------

print("Waiting for odometry. Gazebo must be playing.")
print("Start with X3 resting on the floor.")
print("The target is 1 metre above the initial position.")
print("Ctrl+C stops the script and requests zero velocity.")

try:
    # Allow Gazebo publishers and subscribers to discover each other.
    time.sleep(1.0)

    target = None
    start_time = None
    last_sim_time = None
    last_print_time = None
    waiting_since = time.monotonic()

    with log_path.open("w", newline="") as log_file:
        writer = csv.writer(log_file)

        writer.writerow([
            "sim_time_s",
            "height_m",
            "target_height_m",
            "error_m",
            "command_world_vz_m_s",
        ])

        while True:
            with lock:
                sample = latest

            # Wait for the first measurement.
            if sample is None:
                if time.monotonic() - waiting_since > 10:
                    raise RuntimeError(
                        "No odometry received. Check that Gazebo is "
                        "playing and the odometry topic exists."
                    )

                time.sleep(0.02)
                continue

            sim_time, height, w, x, y, z, received_at = sample

            if not all(math.isfinite(value) for value in sample):
                raise RuntimeError("Invalid numerical measurement received")

            # Stop if measurements are stale.
            if time.monotonic() - received_at > 2.0:
                raise RuntimeError(
                    "Odometry stopped or simulation paused. "
                    "Restart this test from the floor."
                )

            if last_sim_time is not None:
                if sim_time < last_sim_time:
                    raise RuntimeError(
                        "Simulation reset detected. Restart the test."
                    )

                # Process each simulation timestamp only once.
                if sim_time == last_sim_time:
                    time.sleep(0.01)
                    continue

            # Set the target from the first valid measurement.
            if target is None:
                target = height + HEIGHT
                start_time = sim_time

                enabled = Boolean()
                enabled.data = True
                enable_pub.publish(enabled)

                print(f"Initial height: {height:.3f} m")
                print(f"Target height:  {target:.3f} m")
                print(f"CSV log: {log_path}")

            # Proportional altitude control with a speed limit.
            error = target - height
            vz = max(-MAX_SPEED, min(MAX_SPEED, KP * error))

            send_velocity(vz, (w, x, y, z))

            writer.writerow([
                sim_time,
                height,
                target,
                error,
                vz,
            ])

            # Print approximately once per simulation second.
            if (
                last_print_time is None
                or sim_time - last_print_time >= 1.0
            ):
                print(
                    f"t={sim_time - start_time:5.1f}s  "
                    f"height={height:.3f}m  "
                    f"error={error:+.3f}m  "
                    f"vz={vz:+.3f}m/s"
                )

                log_file.flush()
                last_print_time = sim_time

            last_sim_time = sim_time
            time.sleep(0.01)

except KeyboardInterrupt:
    print("\nStopped by user.")

except RuntimeError as exc:
    print(f"\nStopped: {exc}")

finally:
    # Request zero velocity several times before exiting.
    # This requests hover; it does NOT shut down the motors.
    for _ in range(5):
        command_pub.publish(Twist())
        time.sleep(0.05)

    print("Requested zero velocity. The drone may remain airborne.")
    print(f"Log file: {log_path}")
