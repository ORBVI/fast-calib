cmake_minimum_required(VERSION 3.0.2)
project(fast_calib)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  sensor_msgs
  rosbag
  pcl_ros
  pcl_conversions
  geometry_msgs
)

find_package(PCL 1.10 REQUIRED)
find_package(OpenCV REQUIRED)
find_package(Ceres REQUIRED)

catkin_package(
  CATKIN_DEPENDS roscpp sensor_msgs rosbag pcl_conversions pcl_ros
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
  ${CERES_INCLUDE_DIRS}
)

set(CMAKE_BUILD_TYPE Release)

if (CMAKE_BUILD_TYPE STREQUAL "Release")
    set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -O3")
endif()

# 把 PTHREAD_STACK_MIN 直接变成常量，Boost 1.71 就安全了
# (glibc >= 2.34 makes PTHREAD_STACK_MIN a runtime sysconf() call, which breaks
#  Boost 1.71's `#if PTHREAD_STACK_MIN > 0`, pulled in via ros.h / cv_bridge.h)
add_definitions(-DPTHREAD_STACK_MIN=16384)

add_executable(fast_calib src/main.cpp src/TS.cpp)

target_link_libraries(fast_calib
  ${catkin_LIBRARIES}
  ${PCL_LIBRARIES}
  ${OpenCV_LIBRARIES}
  ${CERES_LIBRARIES}
)

add_executable(multi_fast_calib src/multi_scene.cpp src/TS.cpp)
target_link_libraries(multi_fast_calib
  ${catkin_LIBRARIES}
  ${PCL_LIBRARIES}
  ${OpenCV_LIBRARIES}
  ${CERES_LIBRARIES}
)
