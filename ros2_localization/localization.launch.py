"""imu_filter_madgwick + two robot_localization EKFs (odom, map; unchanged, from apt) + our ZeroMQ bridge.
Started by ros2_localization/run.sh."""
from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node

CFG = '/opt/msqto/config/'


def generate_launch_description():
    return LaunchDescription([
        Node(package='imu_filter_madgwick', executable='imu_filter_madgwick_node', name='imu_filter',
             parameters=[CFG + 'madgwick.yaml'], output='screen'),
        Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node',
             parameters=[CFG + 'ekf.yaml'], output='screen'),
        # step B: the map EKF, which also fuses the original sparse-gslam's pose (see ekf.yaml)
        Node(package='robot_localization', executable='ekf_node', name='ekf_map_node',
             parameters=[CFG + 'ekf.yaml'], output='screen',
             remappings=[('odometry/filtered', 'odometry/map'), ('set_pose', 'set_pose_map')]),
        ExecuteProcess(cmd=['python3', '/opt/msqto/msqto_bridge.py'], output='screen'),
    ])
