#!/usr/bin/env bash
# Run the ORIGINAL sparse-gslam (C++, in Docker) on one of our flights and score it:
#
#   bash sparse_gslam_ros/run_offline.sh logs/flight_waypoints_<time>.csv [--world worlds/rooms.sdf]
#
# 1. tools/gslam_original.py prepare: flight -> logs/gslam/<stem>/<stem>.log (Carmen format)
# 2. the original's log_runner, unchanged, in the container (offline.launch, config/*.yaml)
#    -> logs/gslam/<stem>/<stem>.result
# 3. tools/gslam_original.py score: error vs Gazebo truth, plot <stem>_compare.png
# --world is only needed for flights without <log>_frames.csv (flown before 4 Dec 2026).
# Environment: SLAM_CONFIG=<file under simulation/> to use other parameters (tools/gslam_sweep.py),
#              SKIP_PREPARE=1 to reuse an existing logs/gslam/<stem>/<stem>.log,
#              NO_SCORE=1 to skip step 3.
set -euo pipefail
sim="$(cd "$(dirname "$0")/.." && pwd)"
source "$sim/sparse_gslam_ros/slam_image.sh"     # image, default config, results folder
cd "$sim"
log="$1"; shift
stem="$(basename "$log" .csv)"
dir="logs/$SLAM_OUT/$stem"
config="/sim/${SLAM_CONFIG:-$SLAM_DEFAULT_CONFIG}"

if [ "${SKIP_PREPARE:-0}" != 1 ] || [ ! -f "$dir/$stem.log" ]; then
    python3 tools/gslam_original.py prepare "$log" "$@"
fi

echo "Running ${SLAM:-original} sparse-gslam (log_runner, $SLAM_IMAGE) in Docker..."
docker run --rm --user "$(id -u):$(id -g)" -e HOME=/tmp -e ROS_HOME=/tmp/.ros \
    -v "$sim":/sim $SLAM_IMAGE bash -c "
    source /opt/ros/noetic/setup.bash && source /opt/sparse-gslam/devel/setup.bash
    mkdir -p /tmp/.ros/log
    out=/sim/$dir/log_runner.out
    roslaunch /sim/sparse_gslam_ros/offline.launch dir:=/sim/$dir/ name:=$stem config:=$config > \$out 2>&1 &
    pid=\$!
    # log_runner waits for Ctrl-C after it has written the result: stop it then
    for i in \$(seq 1 1800); do
        grep -q 'Log runner finished' \$out && break
        kill -0 \$pid 2>/dev/null || break
        sleep 1
    done
    kill -INT \$pid 2>/dev/null; wait \$pid 2>/dev/null || true
    grep -q 'Log runner finished' \$out || { echo 'log_runner did not finish; last lines:'; tail -30 \$out; exit 1; }
    grep -c 'removing edge' \$out | sed 's/^/false loop closures removed at the end: /' || true
"
if [ "${NO_SCORE:-0}" != 1 ]; then
    python3 tools/gslam_original.py score "$log"
fi
