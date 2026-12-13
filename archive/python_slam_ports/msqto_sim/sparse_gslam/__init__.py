"""Graph SLAM for sparse sensing (Zhou, Hu, Liu, Khan, "Efficient 2D Graph SLAM for
Sparse Sensing", IROS 2022; https://github.com/shiftlab-nanodrone/sparse-gslam, MIT
licence). Guide: docs/7_slam_comparison.md.

Built for exactly our problem: a nano-drone with a few ToF rays per frame. Unlike
NanoSLAM it never stops to scan. Two graphs:

  1. Landmark graph (the "frontend", landmarks.py). Recent frames are combined into a
     "multiscan"; wall LINE SEGMENTS are fitted to it (lines.py); each keyframe gets
     edges to the wall lines it sees. Optimising poses + lines together corrects the
     odometry continuously while flying (walls are straight, so drift that bends a
     wall is removed). A chi-squared test throws away bad line associations.
  2. Pose graph (the "backend", slam.py). Every few metres the keyframes' points
     become an occupancy-grid "submap" (submaps.py). The latest multiscan is matched
     against older submaps (correlative scan-to-map matching with the paper's 3 x 3
     "approximate match" max kernel); a good match is a loop closure. The pose graph
     takes its odometry from the landmark graph, adds the loop edge with a robust
     kernel (DCS) and is optimised.

Pure Python like the rest of msqto_sim. What differs from the C++ original (which
needs ROS 1, Cartographer and g2o) is listed in docs/7_slam_comparison.md.
"""
from .slam import GraphSlamConfig, SparseGraphSLAM

__all__ = ['GraphSlamConfig', 'SparseGraphSLAM']
