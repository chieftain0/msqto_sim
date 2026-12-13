# MSQTO live adapter: one extra package in the original sparse-gslam workspace. It links the
# original's libraries exactly as its log_runner does (sparse_gslam/CMakeLists.txt); the
# original's own files are not modified.
cmake_minimum_required(VERSION 3.0.2)
project(msqto_live)

set(SG ${CMAKE_CURRENT_SOURCE_DIR}/../sparse_gslam)
set(CMAKE_MODULE_PATH ${CMAKE_MODULE_PATH} "${SG}/cmake/")
# same flags as the library (struct layouts must match)
add_compile_options(-std=c++14 -Wall -Wno-sign-compare -march=native)
add_definitions(-DVISUALIZE_SUBMAP=1)

find_package(catkin REQUIRED COMPONENTS
  roscpp std_msgs geometry_msgs sensor_msgs nav_msgs tf2_ros tf pcl_ros visualization_msgs
  sparse_gslam ls_extractor
)
find_package(OpenCV REQUIRED)
find_package(Python3 COMPONENTS Development)
find_package(Lua REQUIRED)
find_package(cartographer REQUIRED)
find_package(G2O REQUIRED)
find_package(Boost REQUIRED COMPONENTS iostreams)
find_package(absl REQUIRED)
catkin_package()

include_directories(
  ${SG}/include
  ${ls_extractor_INCLUDE_DIRS}
  ${catkin_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
  ${Python3_INCLUDE_DIRS}
  ${LUA_INCLUDE_DIR}
  ${G2O_INCLUDE_DIR}
)

set(G2O_LIBS
  ${G2O_STUFF_LIBRARY} ${G2O_CORE_LIBRARY} ${G2O_TYPES_SLAM2D} ${G2O_SOLVER_SLAM2D_LINEAR}
  ${G2O_SOLVER_STRUCTURE_ONLY} ${G2O_SOLVER_EIGEN} g2o_bindings
)

add_executable(live_runner src/live_runner.cpp)
add_dependencies(live_runner sparse_slam ls_visualizer cartographer_bindings)
target_link_libraries(live_runner
  ${catkin_LIBRARIES} sparse_slam ls_visualizer cartographer_bindings
  ${Boost_LIBRARIES} ${G2O_LIBS} zmq
)
