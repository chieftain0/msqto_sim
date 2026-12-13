#!/usr/bin/env python3
"""Generate models/msqto/model.sdf, the Gazebo model of the MSQTO micro-drone.

Why generate instead of hand-writing the SDF? The inertia tensor of the body has
to be computed from its parts (battery, electronics, motors), and every rotor
needs the same plugin block. Change a number here or in params.json, re-run:

    python3 models/build_model.py

and restart Gazebo. The model contains:
  * base_link        body (electronics + battery + motors), 6 ToF sensors
  * rotor_0..3       propeller discs on revolute joints
  * MulticopterMotorModel x4   Gazebo's motor/propeller physics (thrust, drag torque, lag)
  * MsqtoBetaflightBridge      our plugin: talks to Betaflight SITL over UDP
  * OdometryPublisher          ground-truth pose on /msqto/odometry (for gz topic -e)

All mass/thrust values are provisional estimates, not measurements.
"""
import argparse
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

HERE = Path(__file__).resolve().parent
MODEL_NAME = 'msqto'

# Rotor layout in the body frame (FLU: x forward, y left, z up), metres.
# Index = Gazebo rotor number. CCW rotors 0,1 and CW rotors 2,3 cancel yaw torque.
ROTORS = [  # (x, y, spin)
    (+0.03, +0.03, 'ccw'),  # 0 front-left
    (-0.03, -0.03, 'ccw'),  # 1 rear-right
    (+0.03, -0.03, 'cw'),   # 2 front-right
    (-0.03, +0.03, 'cw'),   # 3 rear-left
]
ROTOR_Z = 0.018
ROTOR_MASS, ROTOR_RADIUS, ROTOR_THICKNESS = 0.001, 0.020, 0.001

# Lumped body parts: (mass kg, centre xyz, shape, dims). Motors are added per rotor.
ELECTRONICS = (0.0826, [0, 0, 0], 'box', [0.04, 0.04, 0.012])
BATTERY = (0.100, [0, 0, -0.0185], 'box', [0.068, 0.040, 0.021])
MOTOR_MASS, MOTOR_Z, MOTOR_RADIUS, MOTOR_HEIGHT = 0.00335, 0.010, 0.00685, 0.0092

# ToF sensors: name -> (position xyz, orientation rpy). Each looks along its own +x.
# Positions sit just outside the body so the cone does not see the drone itself.
TOF_SENSORS = {
    'front': ([+0.036, 0, 0], [0, 0, 0]),
    'back':  ([-0.036, 0, 0], [0, 0, math.pi]),
    'left':  ([0, +0.022, 0], [0, 0, math.pi / 2]),
    'right': ([0, -0.022, 0], [0, 0, -math.pi / 2]),
    'up':    ([0, 0, +0.007], [0, -math.pi / 2, 0]),
    'down':  ([0, 0, -0.030], [0, math.pi / 2, 0]),
}


# --------------------------------------------------------------- inertia maths
def box_inertia(m, size):
    x, y, z = size
    return [m * (y * y + z * z) / 12, m * (x * x + z * z) / 12, m * (x * x + y * y) / 12]


def cylinder_inertia(m, r, h):
    return [m * (3 * r * r + h * h) / 12] * 2 + [m * r * r / 2]


def combine(parts):
    """Total mass, centre of mass and inertia tensor (about the COM) of point-placed parts.
    parts: list of (mass, centre, principal inertia diagonal). Parallel-axis theorem."""
    mass = sum(m for m, _, _ in parts)
    com = [sum(m * c[i] for m, c, _ in parts) / mass for i in range(3)]
    tensor = [[0.0] * 3 for _ in range(3)]
    for m, c, diag in parts:
        d = [c[i] - com[i] for i in range(3)]
        d2 = sum(v * v for v in d)
        for i in range(3):
            for j in range(3):
                own = diag[i] if i == j else 0.0
                tensor[i][j] += own + m * ((d2 if i == j else 0.0) - d[i] * d[j])
    return mass, com, tensor


# --------------------------------------------------------------- SDF helpers
def fmt(values):
    return ' '.join(f'{v:.12g}' for v in values)


def el(parent, tag, text=None, **attrs):
    node = ET.SubElement(parent, tag, attrs)
    if text is not None:
        node.text = text if isinstance(text, str) else f'{text:.12g}'
    return node


def add_inertial(link, mass, com, tensor):
    inertial = el(link, 'inertial')
    el(inertial, 'pose', fmt(com + [0, 0, 0]))
    el(inertial, 'mass', mass)
    inertia = el(inertial, 'inertia')
    for name, i, j in [('ixx', 0, 0), ('iyy', 1, 1), ('izz', 2, 2), ('ixy', 0, 1), ('ixz', 0, 2), ('iyz', 1, 2)]:
        el(inertia, name, tensor[i][j])


def add_shape(link, name, pose, kind, dims, color, collision=False):
    """A visual (and optionally an identical collision) box or cylinder."""
    for tag in ('visual', 'collision') if collision else ('visual',):
        node = el(link, tag, name=name)
        el(node, 'pose', fmt(pose))
        geometry = el(el(node, 'geometry'), kind)
        if kind == 'box':
            el(geometry, 'size', fmt(dims))
        else:
            el(geometry, 'radius', dims[0])
            el(geometry, 'length', dims[1])
        if tag == 'visual':
            material = el(node, 'material')
            el(material, 'ambient', color)
            el(material, 'diffuse', color)


def add_plugin(parent, filename, name, params):
    plugin = el(parent, 'plugin', filename=filename, name=name)
    for key, value in params.items():
        el(plugin, key, value if isinstance(value, str) else f'{value:.12g}')
    return plugin


def add_tof(link, name, xyz, rpy, cfg):
    """One VL53L5CX-like multizone ToF, simulated as a tiny gpu_lidar (N x N rays).
    Gazebo publishes gz.msgs.LaserScan on /msqto/tof/<name>; N*N ranges, inf = no target."""
    add_shape(link, f'tof_{name}_visual', xyz + rpy, 'box', [0.003, 0.006, 0.006], '0.05 0.05 0.05 1')
    sensor = el(link, 'sensor', name=f'tof_{name}', type='gpu_lidar')
    el(sensor, 'pose', fmt(xyz + rpy))
    el(sensor, 'topic', f'/{MODEL_NAME}/tof/{name}')
    el(sensor, 'update_rate', cfg['update_rate_hz'])
    el(sensor, 'always_on', 'true')
    el(sensor, 'visualize', 'false')
    half = math.radians(cfg['fov_deg']) / 2
    scan = el(el(sensor, 'lidar'), 'scan')
    for axis in ('horizontal', 'vertical'):
        a = el(scan, axis)
        el(a, 'samples', cfg['zones_per_side'])
        el(a, 'resolution', 1)
        el(a, 'min_angle', -half)
        el(a, 'max_angle', half)
    lidar = sensor.find('lidar')
    rng = el(lidar, 'range')
    el(rng, 'min', cfg['min_range_m'])
    el(rng, 'max', cfg['max_range_m'])
    el(rng, 'resolution', 0.001)
    noise = el(lidar, 'noise')
    el(noise, 'type', 'gaussian')
    el(noise, 'mean', 0)
    el(noise, 'stddev', cfg['noise_stddev_m'])


# --------------------------------------------------------------- model
def build(cfg):
    kf = cfg['max_thrust_per_rotor_n'] / cfg['assumed_max_rotor_rad_s'] ** 2   # thrust = kf * w^2

    body_parts = [(m, c, box_inertia(m, d)) for m, c, _, d in (ELECTRONICS, BATTERY)]
    body_parts += [(MOTOR_MASS, [x, y, MOTOR_Z], cylinder_inertia(MOTOR_MASS, MOTOR_RADIUS, MOTOR_HEIGHT))
                   for x, y, _ in ROTORS]
    body_mass, body_com, body_inertia = combine(body_parts)
    rotor_diag = cylinder_inertia(ROTOR_MASS, ROTOR_RADIUS, ROTOR_THICKNESS)
    total_mass, total_com, total_inertia = combine(
        body_parts + [(ROTOR_MASS, [x, y, ROTOR_Z], rotor_diag) for x, y, _ in ROTORS])

    model = ET.Element('model', name=MODEL_NAME)
    # Bridge first, so its motor commands are in place before the motor models read them.
    add_plugin(model, 'MsqtoBetaflightBridge', 'msqto::BetaflightBridge', {
        'enable_actuation': 'true',
        'max_rot_velocity': cfg['assumed_max_rotor_rad_s']})
    el(model, 'static', 'false')

    base = el(model, 'link', name='base_link')
    add_inertial(base, body_mass, body_com, body_inertia)
    add_shape(base, 'electronics', ELECTRONICS[1] + [0, 0, 0], 'box', ELECTRONICS[3], '0.1 0.4 0.7 1', True)
    add_shape(base, 'battery', BATTERY[1] + [0, 0, 0], 'box', BATTERY[3], '0.2 0.25 0.2 1', True)
    add_shape(base, 'front_marker', [0.019, 0, 0.007, 0, 0, 0], 'box', [0.006, 0.015, 0.002], '1 0.2 0.1 1')
    for i, (x, y, _) in enumerate(ROTORS):
        add_shape(base, f'arm_{i}', [x / 2, y / 2, 0.001, 0, 0, math.atan2(y, x)], 'box',
                  [math.hypot(x, y), 0.005, 0.003], '0.3 0.3 0.3 1', True)
        add_shape(base, f'motor_{i}', [x, y, MOTOR_Z, 0, 0, 0], 'cylinder',
                  [MOTOR_RADIUS, MOTOR_HEIGHT], '0.7 0.7 0.7 1', True)
    for name, (xyz, rpy) in TOF_SENSORS.items():
        add_tof(base, name, xyz, rpy, cfg['tof'])

    for i, (x, y, spin) in enumerate(ROTORS):
        link = el(model, 'link', name=f'rotor_{i}')
        el(link, 'pose', fmt([x, y, ROTOR_Z, 0, 0, 0]))
        add_inertial(link, ROTOR_MASS, [0, 0, 0], [[rotor_diag[j] if j == k else 0 for k in range(3)] for j in range(3)])
        # Visual disc only: no blade collisions, no blade-resolved aerodynamics.
        add_shape(link, 'propeller', [0, 0, 0, 0, 0, 0], 'cylinder', [ROTOR_RADIUS, ROTOR_THICKNESS],
                  '0.9 0.4 0.1 0.5' if i < 2 else '0.1 0.8 0.7 0.5')
        # White stripe so you can see the disc spin (visual only).
        add_shape(link, 'rotation_marker', [0.009, 0, 0.001, 0, 0, 0], 'box', [0.016, 0.002, 0.0005], '1 1 1 1')

        joint = el(model, 'joint', name=f'rotor_{i}_joint', type='revolute')
        el(joint, 'parent', 'base_link')
        el(joint, 'child', f'rotor_{i}')
        axis = el(joint, 'axis')
        el(axis, 'xyz', '0 0 1')
        limit = el(axis, 'limit')
        el(limit, 'lower', '-1e16')
        el(limit, 'upper', '1e16')

        add_plugin(model, 'gz-sim-multicopter-motor-model-system', 'gz::sim::systems::MulticopterMotorModel', {
            'robotNamespace': MODEL_NAME,
            'jointName': f'rotor_{i}_joint',
            'linkName': f'rotor_{i}',
            'turningDirection': spin,
            'timeConstantUp': cfg['assumed_motor_tau_up_s'],
            'timeConstantDown': cfg['assumed_motor_tau_down_s'],
            'maxRotVelocity': cfg['assumed_max_rotor_rad_s'],
            'motorConstant': kf,
            'momentConstant': cfg['assumed_torque_thrust_ratio_m'],
            'commandSubTopic': 'command/motor_speed',
            'actuator_number': i,
            'rotorDragCoefficient': 0,
            'rollingMomentCoefficient': 0,
            'rotorVelocitySlowdownSim': 100,   # slows the drawn spin only
            'motorType': 'velocity'})

    add_plugin(model, 'gz-sim-odometry-publisher-system', 'gz::sim::systems::OdometryPublisher', {
        'dimensions': 3,
        'odom_publish_frequency': 100,
        'odom_topic': f'/{MODEL_NAME}/odometry',
        'odom_frame': 'world',
        'robot_base_frame': 'base_link'})

    summary = {
        'total_mass_kg': total_mass,
        'com_body_m': total_com,
        'inertia_about_com_kg_m2': [total_inertia[i][i] for i in range(3)],
        'thrust_coefficient_n_per_rad_s2': kf,
        'hover_rotor_speed_rad_s': math.sqrt(total_mass * 9.81 / (4 * kf)),
        'hover_motor_command_0_to_1': math.sqrt(total_mass * 9.81 / (4 * kf)) / cfg['assumed_max_rotor_rad_s'],
    }
    return model, summary


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--params', type=Path, default=HERE / 'params.json')
    args = ap.parse_args()
    cfg = json.loads(args.params.read_text())
    model, summary = build(cfg)

    out = HERE / MODEL_NAME
    out.mkdir(exist_ok=True)
    sdf = ET.Element('sdf', version='1.9')
    sdf.append(model)
    ET.indent(sdf, space='  ')
    ET.ElementTree(sdf).write(out / 'model.sdf', encoding='utf-8', xml_declaration=True)
    (out / 'model.config').write_text(
        '<?xml version="1.0"?>\n<model>\n  <name>msqto</name>\n  <version>1.0</version>\n'
        '  <sdf version="1.9">model.sdf</sdf>\n'
        '  <description>MSQTO micro-drone for Betaflight SITL. Generated by build_model.py.</description>\n'
        '</model>\n')
    print(json.dumps(summary, indent=2))
    print('Wrote', out / 'model.sdf')


if __name__ == '__main__':
    main()
