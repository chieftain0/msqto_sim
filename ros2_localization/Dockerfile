# ROS 2 Jazzy with the standard localization packages, from apt, unchanged:
#   imu_filter_madgwick  raw gyro + accelerometer -> orientation  (imu/data_raw -> imu/data)
#   robot_localization   two EKFs: odom (IMU + ToF velocity) and map (+ SLAM pose, wall heading)
# plus msqto_bridge.py (ours): ZeroMQ <-> ROS 2 topics, so fly.py on the host needs no ROS.
#
#   build:  bash ros2_localization/build.sh
#   run:    bash ros2_localization/run.sh        (see README.md)
FROM ros:jazzy-ros-base

ARG DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-jazzy-robot-localization ros-jazzy-imu-filter-madgwick python3-zmq \
    && rm -rf /var/lib/apt/lists/*

# (MOLA LiDAR odometry was installed here for an offline test and dropped: archive/mola/README.md.
# An image built before that still works; rebuilding just makes it smaller.)

COPY msqto_bridge.py localization.launch.py /opt/msqto/
COPY config /opt/msqto/config
RUN echo 'source /opt/ros/jazzy/setup.bash' >> /root/.bashrc
WORKDIR /opt/msqto
CMD ["bash"]
