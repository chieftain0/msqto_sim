"""NanoSLAM for msqto: 2D SLAM from the four horizontal multizone ToF sensors.

A Python port of NanoSLAM (Niculescu, Polonelli, Magno, Benini, "NanoSLAM: Enabling
Fully Onboard SLAM for Tiny Robots", IEEE IoT Journal 2023;
https://github.com/ETH-PBL/NanoSLAM). Guide: docs/6_nanoslam.md.

How it works, in one paragraph: odometry gives a chain of poses (x, y, yaw), one per
ToF frame. Each frame is reduced to <= 4 x n points in a horizontal slice (frames.py).
At corners the drone stops and spins 45 deg while it records `scan_frames` frames: a
"scan" (slam.py). When it later comes back within 0.6 m of a stored scan it scans
again, ICP lines the new scan up with the old one (icp.py), and that alignment becomes
an extra, trusted link in the pose graph. Gauss-Newton then bends the whole chain so
all links fit (graph.py), which removes the drift the odometry built up.

Where each part comes from:
  frames.py, corner.py, and the scan / loop-closure rules in slam.py are ports of the
  published NanoSLAM STM32 code (stm32-app/src: scan.c, corner_detector.c,
  scan_log.c, main_app.c). Those files are GPL-3.0 (ETH Zurich; scan.c by Carl
  Friess), so this package is distributed under GPL-3.0 as well.
  icp.py and graph.py are written from the paper: the repository's GAP9 ICP and
  graph-optimisation sources are referenced by its Makefile but are not published.

Pure Python (no numpy) like the rest of msqto_sim, so it runs on any machine.
"""
from .frames import FrameExtractor
from .graph import PoseGraph
from .icp import icp
from .slam import NanoSLAM, NanoSlamConfig

__all__ = ['FrameExtractor', 'PoseGraph', 'icp', 'NanoSLAM', 'NanoSlamConfig']
