#!/usr/bin/env bash
# Build the graph SLAM image (ROS 1 Noetic). Run from anywhere; 30-60 min the first time,
# seconds afterwards (Docker caches each step).
#   bash sparse_gslam_ros/build.sh                  the original sparse-gslam -> msqto/sparse-gslam:c772618
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
source "$here/slam_image.sh"
jobs="${JOBS:-$(nproc)}"
docker build --build-arg JOBS="$jobs" --build-arg SLAM_REPO="$SLAM_REPO" \
    --build-arg SLAM_COMMIT="$SLAM_COMMIT" -t "$SLAM_IMAGE" "$here"
echo
echo "Built $SLAM_IMAGE. Check it with:"
echo "  docker run --rm $SLAM_IMAGE bash -lc 'ls /opt/sparse-gslam/devel/lib/sparse_gslam'"
