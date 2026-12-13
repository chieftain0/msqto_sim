"""Ray-traced ToF readings: what each sensor SHOULD read from a given pose on a known map.

Each simulated VL53L5CX is an N x N grid of rays (models/build_model.py: 4 x 4 over a
45 deg field of view). For a drone pose (position + roll/pitch/yaw), predict() casts
every ray from the sensor's mounting point against the map's boxes and cylinders
(planner.load_obstacles) and the floor, and returns each zone's distance, like Gazebo
does. Uses:

  * checking the Gazebo sensors: measured vs predicted from the true pose
    (tools/tof_compare.py); a large difference means a wrong mounting pose or frame
  * position estimation: tof_estimate.py uses sensor_rays() to turn each zone reading
    into a 3-D hit point; a map-based filter would score guessed poses by
    how well predict() at that pose matches the real readings
  * the dry run (tools/dry_run.py) uses predict() to simulate the sensors

Gazebo conventions are kept: +inf = nothing within max range, -inf = closer than min.
"""
import importlib.util
import json
import math
from pathlib import Path

from .planner import _rpy_matrix

_MODELS = Path(__file__).resolve().parent.parent / 'models'


def _sensor_config():
    spec = importlib.util.spec_from_file_location('build_model', _MODELS / 'build_model.py')
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)                     # only definitions run (main is guarded)
    params = json.loads((_MODELS / 'params.json').read_text())['tof']
    return mod.TOF_SENSORS, params


SENSORS, PARAMS = _sensor_config()     # name -> (xyz, rpy) in the body frame; zone/fov/range


def zone_directions(n=None, fov_deg=None):
    """Unit ray directions in the sensor frame (x = boresight), row by row like Gazebo:
    vertical angle outer loop, horizontal inner, both from -fov/2 to +fov/2."""
    n = n or PARAMS['zones_per_side']
    half = math.radians(fov_deg or PARAMS['fov_deg']) / 2
    angles = [-half + 2 * half * k / (n - 1) for k in range(n)] if n > 1 else [0.0]
    return [(math.cos(v) * math.cos(h), math.cos(v) * math.sin(h), math.sin(v))
            for v in angles for h in angles]


def cast(obstacles, origin, direction, floor_z=0.0):
    """Range along one ray against the obstacles and the floor plane, Gazebo conventions."""
    best = math.inf
    if direction[2] < -1e-12:                        # floor
        best = (floor_z - origin[2]) / direction[2]
    for o in obstacles:
        t = o.raycast(origin, direction)
        if t is not None and t < best:
            best = t
    if best < PARAMS['min_range_m']:
        return -math.inf
    return best if best <= PARAMS['max_range_m'] else math.inf


def sensor_rays(roll_deg, pitch_deg, yaw_deg):
    """{name: (offset, [unit ray directions])} in WORLD axes for a drone with this attitude.
    offset = the sensor's position relative to base_link; ray k is zone k (row by row)."""
    body = _rpy_matrix(*(math.radians(a) for a in (roll_deg, pitch_deg, yaw_deg)))
    rays = zone_directions()
    out = {}
    for name, (xyz, rpy) in SENSORS.items():
        mount = _rpy_matrix(*rpy)
        offset = [sum(body[i][k] * xyz[k] for k in range(3)) for i in range(3)]
        R = [[sum(body[i][m] * mount[m][j] for m in range(3)) for j in range(3)] for i in range(3)]
        out[name] = (offset, [[sum(R[i][k] * d[k] for k in range(3)) for i in range(3)] for d in rays])
    return out


def predict(obstacles, pos, roll_deg, pitch_deg, yaw_deg, floor_z=0.0, zones=False):
    """Predicted readings for a drone at world `pos` (base_link) with the given attitude.
    Returns {name: closest zone} (what tof.ToFArray.ranges() reports), or
    {name: [N*N zone ranges]} with zones=True."""
    out = {}
    for name, (offset, dirs) in sensor_rays(roll_deg, pitch_deg, yaw_deg).items():
        origin = [pos[i] + offset[i] for i in range(3)]
        ranges = [cast(obstacles, origin, d, floor_z) for d in dirs]
        if zones:
            out[name] = ranges
        else:
            closest = min(ranges)
            out[name] = 0.0 if closest == -math.inf else closest
    return out
