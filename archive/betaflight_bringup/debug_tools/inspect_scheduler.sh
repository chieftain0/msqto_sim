#!/usr/bin/env bash
# Starts YOUR Betaflight binary (copy of your eeprom, temp folder, no Gazebo),
# waits 12 s, then uses gdb to read the scheduler's internal state twice,
# 1 s apart. Read-only inspection; Betaflight is stopped afterwards.
# Stop Gazebo / the normal Betaflight / Configurator first.
set -uo pipefail
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
bin="${BF_BIN:-$HOME/msqto_sitl/betaflight/obj/main/betaflight_SITL_SITL_GAZEBO.elf}"
eeprom="${BF_EEPROM:-$HOME/msqto_sitl/msqto-bf-package/runtime/eeprom.bin}"
GDB="${GDB_CMD:-sudo gdb}"
out="$HOME/msqto_sitl/logs/gdb_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$out"

command -v gdb >/dev/null || { echo "gdb missing. Install with: sudo apt install -y gdb"; exit 1; }
if [ -z "${SKIP_PORT_CHECK:-}" ]; then
  if ss -lun | grep -qE ':(9002|9003|9004)\b' || ss -ltn | grep -qE ':5761\b'; then
    echo "Ports in use. Stop Gazebo, Betaflight, websockify and Configurator first."; exit 1
  fi
fi

cp "$eeprom" "$out/eeprom.bin"
cd "$out"
"$bin" > sitl.log 2>&1 &
bfpid=$!
echo "Betaflight pid $bfpid; waiting 12 s before inspecting..."
sleep 12

$GDB -p "$bfpid" -batch -x "$here/scheduler_state.gdb" > sample1.txt 2>&1
sleep 1
$GDB -p "$bfpid" -batch -x "$here/scheduler_state.gdb" > sample2.txt 2>&1

kill $bfpid 2>/dev/null; sleep 1; kill -9 $bfpid 2>/dev/null
echo
echo "===== saved in $out ====="
for f in sample1.txt sample2.txt; do
  echo "######## $f"
  grep -v "^\[New LWP\|^\[Thread debugging\|^Using host libthread\|^warning:\|^Download\|^\[Inferior" "$f"
done
