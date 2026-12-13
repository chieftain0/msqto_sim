#!/usr/bin/env bash
# Step B candidate, offline: MOLA LiDAR odometry (ICP; from apt, unchanged) on one of our
# recorded flights, scored against Gazebo's truth.
#
#   bash ros2_localization/mola/run_offline.sh logs/flight_waypoints_<time>.csv [--world worlds/rooms.sdf]
#
# Environment:
#   ACCUMULATE=N   each cloud = the last N frames (default 1 = raw frames; see frames_to_bag.py)
#   SKIP_FIRST=N   MOLA ignores the first N clouds (e.g. 30: on the ground / take-off, where the
#                  horizontal sensors see only the floor)
#   TAG=name       output name (default mola_acc<N>_skip<N>)
#   MOLA_*         passed through to MOLA (e.g. MOLA_MIN_NEARBY_POSES_OCCUPIED=3)
# Outputs in logs/mola/<stem>/: frames.csv, <tag>_bag/, <tag>.tum, <tag>.out, <tag>_compare.png.
set -euo pipefail
sim="$(cd "$(dirname "$0")/../.." && pwd)"
cd "$sim"
log="$1"; shift
stem="$(basename "$log" .csv)"
acc="${ACCUMULATE:-1}"
tag="${TAG:-mola_acc${acc}_skip${SKIP_FIRST:-0}}"
dir="logs/mola/$stem"

python3 tools/mola_offline.py prepare "$log" "$@"
rm -rf "$dir/${tag}_bag"
mola_env=()
while IFS= read -r v; do mola_env+=(-e "$v"); done < <(env | grep '^MOLA_' || true)

echo "Running MOLA LiDAR odometry (lidar2d pipeline) in Docker..."
docker run --rm --user "$(id -u):$(id -g)" -e HOME=/tmp -e ROS_HOME=/tmp/.ros \
    -e MOLA_USE_FIXED_LIDAR_POSE=true -e MOLA_DROP_STALE_SCANS=false "${mola_env[@]}" \
    -v "$sim":/sim msqto/ros2-localization:jazzy bash -c "
    source /opt/ros/jazzy/setup.bash
    set -e
    python3 /sim/ros2_localization/mola/frames_to_bag.py /sim/$dir/frames.csv /sim/$dir/${tag}_bag --accumulate $acc
    bag=\$(ls /sim/$dir/${tag}_bag/*.mcap | head -1)
    share=\$(ros2 pkg prefix mola_lidar_odometry)/share/mola_lidar_odometry
    mola-lidar-odometry-cli \
        -c \$share/pipelines/lidar2d.yaml \
        --state-estimator-param-file \$share/state-estimator-params/state-estimation-simple.yaml \
        --input-rosbag2 \$bag --lidar-sensor-label /lidar --skip-first-n ${SKIP_FIRST:-0} \
        --output-tum-path /sim/$dir/$tag.tum > /sim/$dir/$tag.out 2>&1 \
      || { echo 'MOLA stopped early:'; grep -A2 'Message:' /sim/$dir/$tag.out | head -3;
           grep 'Run totals' /sim/$dir/$tag.out || true; echo '(scoring the trajectory up to that point)'; }
"
python3 tools/mola_offline.py score "$log" --tag "$tag"
