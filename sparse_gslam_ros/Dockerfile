# The ORIGINAL graph SLAM for sparse sensing, built exactly as its README says, unchanged:
#   Zhou, Hu, Liu, Khan, "Efficient 2D Graph SLAM for Sparse Sensing", IROS 2022
#   https://github.com/shiftlab-nanodrone/sparse-gslam (MIT licence)
#
# It needs ROS 1 Noetic (Ubuntu 20.04), Google Cartographer built from source and a
# specially configured g2o, none of which install on our Ubuntu 24.04 machine, hence the
# container. Every upstream repository is pinned to a commit so the build is repeatable.
#
#   build:  bash sparse_gslam_ros/build.sh       (from simulation/, takes 30-60 min once)
#   shell:  bash sparse_gslam_ros/run.sh
#
# See sparse_gslam_ros/README.md.
FROM ros:noetic-ros-base-focal

ARG DEBIAN_FRONTEND=noninteractive
ARG JOBS=4

# ---------------------------------------------------------------- 1. ROS packages (README step 1)
# + the catkin packages sparse_gslam's CMakeLists asks for (pcl_ros, tf, nav/sensor/geometry
# msgs, visualization_msgs), OpenCV, Python 3 dev + numpy/matplotlib (ls_extractor), and
# rosbridge for talking to it from our flight code later.
RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-noetic-jsk-rviz-plugins ros-noetic-navigation ros-noetic-joy \
        ros-noetic-pcl-ros ros-noetic-tf ros-noetic-tf2-ros \
        ros-noetic-nav-msgs ros-noetic-sensor-msgs ros-noetic-geometry-msgs \
        ros-noetic-visualization-msgs ros-noetic-rosbridge-suite \
        libopencv-dev python3-dev python3-numpy python3-matplotlib \
        git wget build-essential cmake \
    && rm -rf /var/lib/apt/lists/*

# ---------------------------------------------------------------- 2. Google Cartographer (README step 2)
# Its own instructions (scripts/install_debs_cmake.sh + install_abseil.sh, Ubuntu focal),
# pinned to the last commit before mid-2022, when sparse-gslam was written.
ARG CARTOGRAPHER_COMMIT=b1b63a3cb1e24098b1473e79cc05be7116e2a48a
RUN apt-get update && apt-get install -y --no-install-recommends \
        clang g++ google-mock libboost-all-dev libcairo2-dev libceres-dev \
        libcurl4-openssl-dev libeigen3-dev libgflags-dev libgoogle-glog-dev \
        liblua5.2-dev libsuitesparse-dev lsb-release ninja-build stow \
        libgmock-dev protobuf-compiler libprotobuf-dev \
    && rm -rf /var/lib/apt/lists/*
WORKDIR /opt/src
RUN git clone https://github.com/abseil/abseil-cpp.git \
    && cd abseil-cpp && git checkout 215105818dfde3174fe799600bb0f3cae233d0bf \
    && mkdir build && cd build \
    && cmake -G Ninja -DCMAKE_BUILD_TYPE=Release -DCMAKE_POSITION_INDEPENDENT_CODE=ON \
             -DCMAKE_INSTALL_PREFIX=/usr/local/stow/absl .. \
    && ninja -j${JOBS} && ninja install \
    && cd /usr/local/stow && stow absl
RUN git clone https://github.com/cartographer-project/cartographer.git \
    && cd cartographer && git checkout ${CARTOGRAPHER_COMMIT} \
    && mkdir build && cd build \
    && cmake -G Ninja -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF .. \
    && ninja -j${JOBS} && ninja install

# ---------------------------------------------------------------- 3. g2o (README step 3)
# libg2o-release, branch release/noetic/libg2o, with the two settings the README requires:
#   G2O_DELETE_IMPLICITLY_OWNED_OBJECTS 0  <- cmake option G2O_NO_IMPLICIT_OWNERSHIP_OF_OBJECTS=ON
#                                            (config.h.in: #ifdef ... -> define ... 0)
#   BUILD_WITH_MARCH_NATIVE ON             <- cmake option of the same name
# (setting them as cmake options is the same as editing the two files, and leaves them as
# published). -march=native: the image only runs on the machine that built it.
ARG G2O_COMMIT=f0970d3
RUN git clone -b release/noetic/libg2o https://github.com/ros-gbp/libg2o-release.git \
    && cd libg2o-release && git checkout ${G2O_COMMIT} \
    && mkdir build && cd build \
    && cmake -DCMAKE_BUILD_TYPE=Release \
             -DG2O_NO_IMPLICIT_OWNERSHIP_OF_OBJECTS=ON -DBUILD_WITH_MARCH_NATIVE=ON \
             -DG2O_BUILD_APPS=OFF -DG2O_BUILD_EXAMPLES=OFF .. \
    && make -j${JOBS} && make install && ldconfig \
    && grep -q "^#define G2O_NO_IMPLICIT_OWNERSHIP_OF_OBJECTS" /usr/local/include/g2o/config.h

# ---------------------------------------------------------------- 4. sparse-gslam itself (README step 4)
# The repository is itself a catkin workspace. Built unchanged, at a fixed commit (build.sh
# passes SLAM_REPO / SLAM_COMMIT from slam_image.sh). Cloned to /opt/sparse-gslam. A fork with
# the same code base builds the same way (SoMaSLAM was tried so: archive/somaslam/README.md).
ARG SLAM_REPO=https://github.com/shiftlab-nanodrone/sparse-gslam.git
ARG SLAM_COMMIT=c772618
WORKDIR /opt
RUN git clone ${SLAM_REPO} sparse-gslam \
    && cd sparse-gslam && git checkout ${SLAM_COMMIT} \
    && . /opt/ros/noetic/setup.sh \
    && catkin_make -DCMAKE_BUILD_TYPE=Release -j${JOBS} \
    && test -x devel/lib/sparse_gslam/log_runner

# ---------------------------------------------------------------- 5. our live adapter (not upstream)
# One extra package in the same workspace (msqto_live/: live_runner.cpp makes log_runner's
# calls on the unchanged library, frames in / poses out over ZeroMQ). Last, so changing it
# only rebuilds this step.
RUN apt-get update && apt-get install -y --no-install-recommends libzmq3-dev \
    && rm -rf /var/lib/apt/lists/*
COPY msqto_live /opt/sparse-gslam/src/msqto_live
RUN cd /opt/sparse-gslam && . /opt/ros/noetic/setup.sh \
    && catkin_make -DCMAKE_BUILD_TYPE=Release -j${JOBS} \
    && test -x devel/lib/msqto_live/live_runner

RUN echo 'source /opt/ros/noetic/setup.bash' >> /root/.bashrc \
    && echo 'source /opt/sparse-gslam/devel/setup.bash' >> /root/.bashrc
WORKDIR /opt/sparse-gslam
CMD ["bash"]
