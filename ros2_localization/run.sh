#!/usr/bin/env bash
# Start the ROS 2 localization (ROS 2 Jazzy, Docker). Leave it running in its own terminal
# (Ctrl-C stops it); restart it before each flight so the filters start fresh. Low priority,
# at most 1 core: Gazebo and Betaflight SITL must keep real time.
#
#   bash ros2_localization/run.sh        imu_filter_madgwick + odom EKF + map EKF
#                                        (fly.py --attitude ros2 [--position ros2])
#   bash ros2_localization/run.sh odom   the simplified flow: one EKF, odom -> base_link
#                                        (fly.py --attitude betaflight --position odom-ekf)
#
# The parameters (config/), the launch files and the bridge are mounted from the repo, so
# changing them needs no rebuild.
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
launch=localization.launch.py
if [ "${1:-}" = odom ]; then launch=odom.launch.py; fi
exec docker run --rm -it --network host --cpus "${ROS2_CPUS:-1}" -v "$here/config":/opt/msqto/config:ro \
    -v "$here/msqto_bridge.py":/opt/msqto/msqto_bridge.py:ro \
    -v "$here/localization.launch.py":/opt/msqto/localization.launch.py:ro \
    -v "$here/odom.launch.py":/opt/msqto/odom.launch.py:ro \
    msqto/ros2-localization:jazzy bash -c "
    source /opt/ros/jazzy/setup.bash
    exec nice -n 10 ros2 launch /opt/msqto/$launch"
