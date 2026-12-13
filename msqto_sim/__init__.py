"""MSQTO offboard flight code for the Betaflight SITL + Gazebo simulation.

  bf_link   UDP/TCP links to Betaflight (RC, MSP) and the Gazebo bridge (ground truth)
  control   outer loop: position -> velocity -> attitude cascade, height, heading -> sticks
  guidance  smooth waypoint following (Euclidean switching, pure pursuit)
  flight    missions: arm, take off, go to waypoints, land, log, safety checks
  estimate  NoisyTruth: ground truth made imperfect (noise, drift, delay), for controller tests
  tof       the six simulated ToF sensors (Gazebo topics)
  tof_model ray geometry of every ToF zone; ray-traced readings from a pose on a known map
  planner   occupancy grid + A* path planning from a world file

Localization (docs/3_localization_and_slam.md):
  tof_estimate   guide-4 odometry: position and velocity from the ToF sensors + attitude
  scan_odometry  its optional scan-to-scan ICP (--scan-odom)
  frames, se2    ToF zones -> horizontal points; 2-D pose maths
  slam_original  feeds the original sparse-gslam (Docker) and applies its correction
  ros2_attitude  IMU -> imu_filter_madgwick + robot_localization (ROS 2), attitude back
  ros2_fused     ToF velocity, SLAM pose, wall heading -> the map EKF; fly on its output
  wall_heading   heading from straight walls
"""
