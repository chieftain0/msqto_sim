#!/usr/bin/env bash
# Start the ORIGINAL sparse-gslam live (Docker), for
#   fly.py ... --estimator graphslam-original
# It listens for frames on localhost:5600 and sends corrected poses on localhost:5601
# (ZeroMQ; the container shares the host network). Leave it running in its own terminal;
# Ctrl-C stops it. Start it before fly.py, and restart it before each flight (its graph
# starts empty).
#
# CPU: Gazebo and Betaflight SITL must keep real time. The original's loop-closure search
# runs in bursts on several threads; unlimited, a burst can starve Betaflight long enough
# to miss stick packets (RXLOSS -> failsafe disarm, Gazebo 20261204_155311). So the
# container gets at most SLAM_CPUS cores (default 2) and runs at low priority (nice 10).
set -euo pipefail
sim="$(cd "$(dirname "$0")/.." && pwd)"
source "$sim/sparse_gslam_ros/slam_image.sh"     # image, default config, results folder
exec docker run --rm -it --network host --cpus "${SLAM_CPUS:-2}" \
    --user "$(id -u):$(id -g)" -e HOME=/tmp -e ROS_HOME=/tmp/.ros \
    -v "$sim":/sim $SLAM_IMAGE bash -c "
    source /opt/ros/noetic/setup.bash && source /opt/sparse-gslam/devel/setup.bash
    mkdir -p /tmp/.ros/log
    exec nice -n 10 roslaunch /sim/sparse_gslam_ros/live.launch config:=/sim/${SLAM_CONFIG:-$SLAM_DEFAULT_CONFIG}"
