#!/usr/bin/env bash
# Build the ROS 2 localization image (a few minutes: apt packages only).
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
docker build -t msqto/ros2-localization:jazzy "$here"
