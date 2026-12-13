#!/usr/bin/env python3
"""Send Betaflight CLI commands to SITL over TCP 5761 and print the replies.

  python3 tools/bf_cli.py status                 # arming flags, CPU load, sensors
  python3 tools/bf_cli.py tasks                  # scheduler: GYRO/PID/RX rates
  python3 tools/bf_cli.py "get angle_limit" "get rc_rate"
  python3 tools/bf_cli.py diff > betaflight/config_diff.txt   # readable copy of the config
  python3 tools/bf_cli.py "set angle_limit = 50" save         # change + store in runtime/eeprom.bin

Sending '#' switches the MSP port into CLI mode. `save` (and `exit`) make Betaflight
reboot: SITL then quits, so restart scripts/start_betaflight.sh (and Gazebo) afterwards.
Only one program may use TCP 5761: close Configurator and stop fly.py first.
"""
import socket
import sys
import time


def read(sock, seconds=1.5):
    out, end = b'', time.time() + seconds
    while time.time() < end:
        try:
            chunk = sock.recv(65536)
        except socket.timeout:
            continue
        if not chunk:
            break
        out += chunk
    return out.decode(errors='replace')


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    sock = socket.create_connection(('127.0.0.1', 5761), timeout=3)
    sock.settimeout(0.5)
    sock.sendall(b'#\r\n')
    read(sock, 1.0)                      # discard the CLI banner
    for command in sys.argv[1:]:
        sock.sendall(command.encode() + b'\r\n')
        print(read(sock), end='')
    sock.close()


if __name__ == '__main__':
    main()
