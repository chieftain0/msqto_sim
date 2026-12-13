#!/usr/bin/env python3
"""ZeroMQ <-> ROS 2 bridge for the MSQTO flight code (ours; the ROS packages are unchanged).

  in   PULL tcp://*:5610   raw IMU, '<7d': sim time t, gyro x y z (rad/s), accel x y z (m/s^2),
                           body frame FLU (= ROS base_link), as Gazebo's IMU sensor gives them
       -> imu/data_raw (sensor_msgs/Imu)  -> imu_filter_madgwick -> imu/data
                                          -> robot_localization ekf -> odometry/filtered
       PULL tcp://*:5612   step B (fly.py --position ros2), '<5d': kind, sim time t, a, b, c
                           kind 0: body velocity vx, vy (m/s; the ToF estimate)
                                   -> odom/twist (TwistWithCovarianceStamped, base_link) -> both EKFs
                           kind 1: pose x, y, yaw (m, rad; the ORIGINAL sparse-gslam's corrected
                                   pose for the frame taken at t)
                                   -> slam/pose (PoseWithCovarianceStamped, map) -> map EKF only
                           kind 2: heading a (rad) from straight walls, frame at t
                                   (msqto_sim/wall_heading.py; fly.py --wall-heading)
                                   -> wall/heading (PoseWithCovarianceStamped, map, yaw only)
                                   -> map EKF only
                           kind 3 (mode odom): guide 4's pose x, y, yaw (m, rad; odom frame)
                                   -> guide4/pose (PoseWithCovarianceStamped, odom) -> odom EKF
  out  PUB  tcp://*:5611   '<9d': t of the latest IMU sample, roll, pitch (imu/data), yaw, yaw
                           rate, x, y, vx, vy (odometry/filtered: the odom EKF); angles in rad, ROS
                           conventions (+roll right side down, +pitch nose down, +yaw counter-clockwise)
                           '<6d': t, x, y, yaw, vx, vy (odometry/map: the map EKF; vx, vy body frame)
                           '<7d' (mode odom): t, x, y, yaw, vx, vy, yaw rate (odometry/filtered)

Mode (ROS parameter `mode`):
  full (default)  imu_filter_madgwick + odom EKF + map EKF (localization.launch.py), for
                  fly.py --attitude ros2 [--position ros2]
  odom            the simplified flow (odom.launch.py, run.sh odom), for fly.py --attitude
                  betaflight --position odom-ekf: no IMU here (the attitude comes from
                  Betaflight); one robot_localization EKF fuses guide 4's pose and velocity
                  into odom -> base_link, and the original sparse-gslam on top gives map -> odom.
                  Time: the newest sim time received on 5612.

Gyro calibration: like Betaflight before arming, the first 2 s of IMU samples (drone on the
ground, still) are averaged and that bias is subtracted from every later sample; nothing is
published until then. Here the IMU comes from Gazebo directly, not through Betaflight, so
Betaflight's own calibration never reaches it. Restart the container before each flight.

Messages are stamped with this node's clock when they arrive (the IMU latency over
localhost is well under a millisecond); fly.py keeps its own (simulation) time. A SLAM pose
describes an older frame (SLAM lags a few frames): it is stamped that much in the past,
by the simulation-time difference to the latest IMU sample, and the map EKF (smooth_lagged_data)
fuses it at that time. The first SLAM pose also resets the map EKF there (set_pose), so the
map frame starts where the drone does.
"""
import math
import struct

import rclpy
import zmq
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseWithCovarianceStamped, TwistWithCovarianceStamped
from rclpy.duration import Duration
from rclpy.node import Node
from sensor_msgs.msg import Imu


def euler(q):
    """roll, pitch, yaw (rad) of a geometry_msgs quaternion (ZYX)."""
    w, x, y, z = q.w, q.x, q.y, q.z
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


CAL_S = 2.0          # s of still gyro samples averaged for the ground calibration
CAL_STILL = 0.02     # rad/s (1.1 deg/s): faster than this, the drone is not still


class Bridge(Node):
    def __init__(self):
        super().__init__('msqto_bridge')
        self.pub_imu = self.create_publisher(Imu, 'imu/data_raw', 50)
        self.create_subscription(Imu, 'imu/data', self.on_orientation, 50)
        self.create_subscription(Odometry, 'odometry/filtered', self.on_odometry, 50)
        self.create_subscription(Odometry, 'odometry/map', self.on_map, 50)
        self.pub_twist = self.create_publisher(TwistWithCovarianceStamped, 'odom/twist', 50)
        self.pub_pose = self.create_publisher(PoseWithCovarianceStamped, 'slam/pose', 20)
        self.pub_wall = self.create_publisher(PoseWithCovarianceStamped, 'wall/heading', 20)
        self.declare_parameter('wall_yaw_stddev', 0.035)   # rad (2 deg): measured 1.1-1.4 deg RMS
        self.walls = 0
        self.pub_set = self.create_publisher(PoseWithCovarianceStamped, 'set_pose_map', 5)
        self.declare_parameter('twist_stddev', 0.10)       # m/s, the ToF velocity
        self.declare_parameter('pose_xy_stddev', 0.25)     # m, the SLAM pose (loose: slow drift only, see ekf.yaml)
        self.declare_parameter('pose_yaw_stddev', 0.2)     # rad (11 deg): loose, so the wall heading sets yaw
        self.declare_parameter('mode', 'full')
        self.declare_parameter('g4_xy_stddev', 0.02)       # m, guide 4's pose (mode odom)
        self.declare_parameter('g4_yaw_stddev', 0.02)      # rad (1.1 deg)
        self.odom_mode = self.get_parameter('mode').value == 'odom'
        self.pub_g4 = self.create_publisher(PoseWithCovarianceStamped, 'guide4/pose', 50)
        ctx = zmq.Context.instance()
        self.pull = ctx.socket(zmq.PULL)
        self.pull.bind('tcp://*:5610')
        self.pull_b = ctx.socket(zmq.PULL)
        self.pull_b.bind('tcp://*:5612')
        self.poses = 0
        self.out = ctx.socket(zmq.PUB)
        self.out.bind('tcp://*:5611')
        self.t_sim = None
        self.gyro_bias = None           # rad/s, from calibrate()
        self.cal = []
        self.roll_pitch = None
        self.count = 0
        self.create_timer(0.002, self.poll)
        if self.odom_mode:
            self.get_logger().info('msqto_bridge (mode odom): guide-4 pose + velocity in on tcp 5612, '
                                   'odom EKF odometry out on tcp 5611')
        else:
            self.get_logger().info('msqto_bridge: IMU in on tcp 5610, velocity + SLAM pose in on tcp 5612, '
                                   'attitude/odometry out on tcp 5611')

    def poll(self):
        self.poll_imu()
        self.poll_step_b()

    def stamp(self, t):
        """This node's clock, moved back by how much older sim time t is than the latest IMU sample."""
        now = self.get_clock().now()
        lag = 0.0 if self.t_sim is None else max(0.0, self.t_sim - t)
        return (now - Duration(nanoseconds=int(lag * 1e9))).to_msg()

    def poll_step_b(self):
        while True:
            try:
                data = self.pull_b.recv(zmq.NOBLOCK)
            except zmq.Again:
                return
            if len(data) != 40:
                continue
            kind, t, a, b, c = struct.unpack('<5d', data)
            if self.odom_mode:
                self.t_sim = t if self.t_sim is None else max(self.t_sim, t)
            if kind == 3:
                m = PoseWithCovarianceStamped()
                m.header.stamp = self.stamp(t)
                m.header.frame_id = 'odom'
                m.pose.pose.position.x, m.pose.pose.position.y = a, b
                m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(c / 2), math.cos(c / 2)
                sxy = self.get_parameter('g4_xy_stddev').value
                m.pose.covariance[0] = m.pose.covariance[7] = sxy ** 2
                m.pose.covariance[35] = self.get_parameter('g4_yaw_stddev').value ** 2
                self.pub_g4.publish(m)
                self.poses += 1
                if self.poses % 2000 == 0:
                    self.get_logger().info(f'{self.poses} guide-4 poses fused (sim t {t:.1f} s)')
            elif kind == 0:
                m = TwistWithCovarianceStamped()
                m.header.stamp = self.stamp(t)
                m.header.frame_id = 'base_link'
                m.twist.twist.linear.x, m.twist.twist.linear.y = a, b
                sd = self.get_parameter('twist_stddev').value
                m.twist.covariance[0] = m.twist.covariance[7] = sd ** 2
                self.pub_twist.publish(m)
            elif kind == 1:
                m = PoseWithCovarianceStamped()
                m.header.stamp = self.stamp(t)
                m.header.frame_id = 'map'
                m.pose.pose.position.x, m.pose.pose.position.y = a, b
                m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(c / 2), math.cos(c / 2)
                sxy = self.get_parameter('pose_xy_stddev').value
                syaw = self.get_parameter('pose_yaw_stddev').value
                m.pose.covariance[0] = m.pose.covariance[7] = sxy ** 2
                m.pose.covariance[35] = syaw ** 2
                if self.poses == 0:
                    self.pub_set.publish(m)
                    self.get_logger().info(f'map EKF starts at the first SLAM pose ({a:.2f}, {b:.2f}, '
                                           f'{math.degrees(c):.1f} deg)')
                else:
                    self.pub_pose.publish(m)
                self.poses += 1
                if self.poses % 200 == 0:
                    self.get_logger().info(f'{self.poses} SLAM poses fused, {self.walls} wall headings')
            elif kind == 2 and self.poses > 0:   # only once the map EKF has been set to the start
                m = PoseWithCovarianceStamped()
                m.header.stamp = self.stamp(t)
                m.header.frame_id = 'map'
                m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(a / 2), math.cos(a / 2)
                m.pose.covariance[0] = m.pose.covariance[7] = 1e6      # x, y: not measured (not fused)
                m.pose.covariance[35] = self.get_parameter('wall_yaw_stddev').value ** 2
                self.pub_wall.publish(m)
                self.walls += 1

    def poll_imu(self):
        while True:
            try:
                data = self.pull.recv(zmq.NOBLOCK)
            except zmq.Again:
                return
            if len(data) != 56:
                continue
            t, gx, gy, gz, ax, ay, az = struct.unpack('<7d', data)
            if self.gyro_bias is None:
                self.calibrate(t, gx, gy, gz)
                continue
            gx, gy, gz = gx - self.gyro_bias[0], gy - self.gyro_bias[1], gz - self.gyro_bias[2]
            m = Imu()
            m.header.stamp = self.get_clock().now().to_msg()
            m.header.frame_id = 'base_link'
            m.orientation_covariance[0] = -1.0          # no orientation in the raw message
            m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = gx, gy, gz
            m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = ax, ay, az
            for i in (0, 4, 8):
                m.angular_velocity_covariance[i] = 0.0012 ** 2
                m.linear_acceleration_covariance[i] = 0.02 ** 2
            self.pub_imu.publish(m)
            self.t_sim = t
            self.count += 1
            if self.count % 2000 == 0:
                self.get_logger().info(f'{self.count} IMU samples (sim t {t:.1f} s)')

    def calibrate(self, t, gx, gy, gz):
        """Gyro calibration on the ground, as Betaflight does before arming: average the gyro
        over CAL_S seconds of samples while the drone sits still, and subtract that bias from
        then on. Any rotation faster than CAL_STILL rad/s restarts the average (not still).
        Nothing is published until it is done."""
        if max(abs(gx), abs(gy), abs(gz)) > CAL_STILL:
            self.cal = []
            return
        self.cal.append((t, gx, gy, gz))
        if self.cal[-1][0] - self.cal[0][0] >= CAL_S:
            n = len(self.cal)
            self.gyro_bias = tuple(sum(c[i] for c in self.cal) / n for i in (1, 2, 3))
            self.get_logger().info('gyro calibrated on the ground (%d samples): bias %s deg/s' % (
                n, ', '.join(f'{math.degrees(b):+.3f}' for b in self.gyro_bias)))

    def on_orientation(self, msg):
        roll, pitch, _ = euler(msg.orientation)
        self.roll_pitch = (roll, pitch)

    def on_odometry(self, msg):
        if self.odom_mode:
            if self.t_sim is None:
                return
            _, _, yaw = euler(msg.pose.pose.orientation)
            tw = msg.twist.twist
            self.out.send(struct.pack('<7d', self.t_sim, msg.pose.pose.position.x, msg.pose.pose.position.y,
                                      yaw, tw.linear.x, tw.linear.y, tw.angular.z), zmq.NOBLOCK)
            return
        if self.t_sim is None or self.roll_pitch is None:
            return
        _, _, yaw = euler(msg.pose.pose.orientation)
        tw = msg.twist.twist
        self.out.send(struct.pack('<9d', self.t_sim, *self.roll_pitch, yaw, tw.angular.z,
                                  msg.pose.pose.position.x, msg.pose.pose.position.y,
                                  tw.linear.x, tw.linear.y), zmq.NOBLOCK)


    def on_map(self, msg):
        if self.t_sim is None:
            return
        _, _, yaw = euler(msg.pose.pose.orientation)
        tw = msg.twist.twist
        self.out.send(struct.pack('<6d', self.t_sim, msg.pose.pose.position.x, msg.pose.pose.position.y,
                                  yaw, tw.linear.x, tw.linear.y), zmq.NOBLOCK)


def main():
    rclpy.init()
    rclpy.spin(Bridge())


if __name__ == '__main__':
    main()
