#!/usr/bin/env bash
# Start Betaflight SITL (the flight controller firmware compiled for Linux).
# Run this FIRST, in its own terminal, then scripts/start_gazebo.sh.
#
#   bash scripts/start_betaflight.sh           # use runtime/eeprom.bin (your working config)
#   bash scripts/start_betaflight.sh --reset   # start again from betaflight/eeprom.bin
#
# Betaflight keeps its settings in eeprom.bin in its working directory and
# rewrites it when you type `save` in the CLI. We run it from runtime/ (git-ignored)
# so experiments never overwrite the reference config in betaflight/eeprom.bin.
set -euo pipefail
sim_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
bf_dir="${BF_DIR:-$HOME/msqto_sitl/betaflight}"
expected_commit=4fc1520c5a5decddc8ef07ad57c0e766ea8747ba
elf="$bf_dir/obj/main/betaflight_SITL_SITL_GAZEBO.elf"

# The bridge's packet layout matches this exact Betaflight revision.
actual_commit="$(git -C "$bf_dir" rev-parse HEAD)"
if [[ "$actual_commit" != "$expected_commit" ]]; then
  echo "Betaflight source is at $actual_commit, expected $expected_commit."
  echo "Check the FDM packet layout in sitl.c before using another revision."
  exit 1
fi
[[ -x "$elf" ]] || { echo "Missing $elf. Build it: see docs/2_running_and_testing.md"; exit 1; }

mkdir -p "$sim_dir/runtime" "$sim_dir/logs"
if [[ "${1:-}" == "--reset" || ! -f "$sim_dir/runtime/eeprom.bin" ]]; then
  cp "$sim_dir/betaflight/eeprom.bin" "$sim_dir/runtime/eeprom.bin"
  echo "Copied reference config betaflight/eeprom.bin -> runtime/eeprom.bin"
fi

log="$sim_dir/logs/bf_$(date +%Y%m%d_%H%M%S).log"
echo "Betaflight output is also saved to $log"
cd "$sim_dir/runtime"
"$elf" 2>&1 | tee "$log"
