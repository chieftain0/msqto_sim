#!/usr/bin/env bash
# Start Gazebo with one of the worlds in worlds/. Run AFTER start_betaflight.sh.
#
#   bash scripts/start_gazebo.sh                    # worlds/lab.sdf
#   bash scripts/start_gazebo.sh obstacle_course    # worlds/obstacle_course.sdf
#   bash scripts/start_gazebo.sh corridor           # worlds/corridor.sdf (ToF-only flight, M3)
#   bash scripts/start_gazebo.sh loop               # worlds/loop.sdf (ring corridor, SLAM tests)
#   bash scripts/start_gazebo.sh curved             # worlds/curved.sdf (cylinders, cones, curved wall)
#   bash scripts/start_gazebo.sh rooms              # worlds/rooms.sdf (three rooms, doorways, furniture)
#   HEADLESS=1 bash scripts/start_gazebo.sh         # server only, no GUI window
set -euo pipefail
sim_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
world="$sim_dir/worlds/${1:-lab}.sdf"
[[ -f "$world" ]] || { echo "No such world: $world"; ls "$sim_dir/worlds"; exit 1; }
[[ -f "$sim_dir/bridge/build/libMsqtoBetaflightBridge.so" ]] ||
  { echo "Bridge plugin not built. Run: cmake -S bridge -B bridge/build && cmake --build bridge/build -j8"; exit 1; }

# A partition keeps our topics separate from any other Gazebo running on this machine.
# Use the same value in every terminal where you run `gz topic` / `gz service`.
export GZ_PARTITION=msqto
# Where Gazebo looks for system plugins (our bridge) and for model://msqto.
export GZ_SIM_SYSTEM_PLUGIN_PATH="$sim_dir/bridge/build${GZ_SIM_SYSTEM_PLUGIN_PATH:+:$GZ_SIM_SYSTEM_PLUGIN_PATH}"
export GZ_SIM_RESOURCE_PATH="$sim_dir/models${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"

mkdir -p "$sim_dir/logs"
log="$sim_dir/logs/gz_$(date +%Y%m%d_%H%M%S).log"
echo "Gazebo output is also saved to $log"
# -r: start running immediately (no need to press Play). -v 4: verbose, shows [MSQTO] lines.
gz sim -r -v 4 ${HEADLESS:+-s} "$world" 2>&1 | tee "$log"
