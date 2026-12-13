#!/usr/bin/env bash
# Open a shell in the sparse-gslam container. simulation/ is mounted at /sim (logs in, results
# out), and the container shares the host network, so our flight code reaches ROS / rosbridge
# at localhost. Extra arguments are run instead of an interactive shell, e.g.
#   bash sparse_gslam_ros/run.sh roscore
set -euo pipefail
sim="$(cd "$(dirname "$0")/.." && pwd)"
source "$sim/sparse_gslam_ros/slam_image.sh"     # image, default config, results folder
if [ $# -eq 0 ]; then
    exec docker run --rm -it --network host -v "$sim":/sim $SLAM_IMAGE bash
else
    exec docker run --rm -it --network host -v "$sim":/sim $SLAM_IMAGE bash -ic "$*"
fi
