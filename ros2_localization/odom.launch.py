"""The simplified flow: one robot_localization EKF (odom -> base_link) fusing guide 4, and our
ZeroMQ bridge in mode odom. No imu_filter_madgwick, no map EKF (sparse-gslam gives map -> odom).
Started by ros2_localization/run.sh odom."""
from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node

CFG = '/opt/msqto/config/'


def generate_launch_description():
    return LaunchDescription([
        Node(package='robot_localization', executable='ekf_node', name='ekf_odom_node',
             parameters=[CFG + 'ekf_odom.yaml'], output='screen'),
        ExecuteProcess(cmd=['python3', '/opt/msqto/msqto_bridge.py', '--ros-args', '-p', 'mode:=odom'],
                       output='screen'),
    ])
