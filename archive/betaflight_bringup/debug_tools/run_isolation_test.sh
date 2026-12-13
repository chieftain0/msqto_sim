#!/usr/bin/env bash
# Betaflight isolation test: runs YOUR Betaflight binary with a COPY of your
# eeprom.bin in a temporary folder, without Gazebo.
#   Stage A: Betaflight alone, no sensor feed (15 s) -> status + tasks
#   Stage B: same process + fake Gazebo feed (15 s)  -> status + tasks
# Nothing in ~/msqto_sitl is modified. Stop Gazebo and the normal Betaflight first.
set -uo pipefail
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
bin="${BF_BIN:-$HOME/msqto_sitl/betaflight/obj/main/betaflight_SITL_SITL_GAZEBO.elf}"
eeprom="${BF_EEPROM:-$HOME/msqto_sitl/msqto-bf-package/runtime/eeprom.bin}"
out="$HOME/msqto_sitl/logs/isolation_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$out"

if ss -lun | grep -qE ':(9002|9003|9004)\b' || ss -ltn | grep -qE ':5761\b'; then
  echo "Ports 9002/9003/9004/5761 are in use. Stop Gazebo, Betaflight, websockify and Configurator first:"
  ss -lunp | grep -E ':900[234]'; ss -ltnp | grep -E ':5761'
  exit 1
fi

cp "$eeprom" "$out/eeprom.bin"
cd "$out"
{
  echo "== machine =="; uname -a; nproc; lscpu | grep -E 'Model name|^CPU\(s\)'
  cat /proc/uptime
  echo "clocksource: $(cat /sys/devices/system/clocksource/clocksource0/current_clocksource)"
} > machine.txt

"$bin" > sitl.log 2>&1 &
bfpid=$!
echo "Betaflight started (pid $bfpid). Stage A: no sensor feed, waiting 15 s..."
sleep 15
/usr/bin/python3 "$here/bf_cli.py" status tasks > stageA_cli.txt 2>&1

echo "Stage B: fake Gazebo feed for 20 s..."
/usr/bin/python3 "$here/fake_gazebo.py" 20 > stageB_feed.txt 2>&1 &
feedpid=$!
sleep 15
/usr/bin/python3 "$here/bf_cli.py" status tasks > stageB_cli.txt 2>&1
wait $feedpid

kill $bfpid 2>/dev/null; sleep 1; kill -9 $bfpid 2>/dev/null

echo
echo "===== RESULTS (saved in $out) ====="
cat machine.txt
echo "--- Stage A (no feed) ---"
grep -aE "Uptime|cycle time|Arming|GYRO\)|PID\)| RX\)|SYSTEM\)" stageA_cli.txt
echo "--- Stage B (fake feed) ---"
grep -aE "Uptime|cycle time|Arming|GYRO\)|PID\)| RX\)|SYSTEM\)" stageB_cli.txt
cat stageB_feed.txt
echo "--- Betaflight messages ---"
grep -a "Arming disabled" sitl.log | sed 's/t=[0-9]*ms //' | sort | uniq -c
