cmake_minimum_required(VERSION 3.10)
project(radar_accumulator)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Always build in Release for maximum performance
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -march=native")

find_package(catkin REQUIRED COMPONENTS
  rosbag
  sensor_msgs
  nav_msgs
  std_msgs
  std_srvs
  roscpp
  nodelet
  pluginlib
  pcl_ros
  geometry_msgs
  x_rio
)

find_package(Eigen3 REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(PCL REQUIRED COMPONENTS common filters kdtree)
find_package(OpenMP)

catkin_package(
  CATKIN_DEPENDS
    roscpp nodelet pluginlib sensor_msgs nav_msgs std_msgs geometry_msgs pcl_ros
)

include_directories(
  ${catkin_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
)

# ── Offline batch tool ──────────────────────────────────────────────────────
add_executable(accumulate_radar src/accumulate_radar.cpp)
target_link_libraries(accumulate_radar
  ${catkin_LIBRARIES}
  yaml-cpp
)
if(OpenMP_CXX_FOUND)
  target_link_libraries(accumulate_radar OpenMP::OpenMP_CXX)
  message(STATUS "OpenMP found – parallel buffer processing enabled")
else()
  message(WARNING "OpenMP not found – running single-threaded")
endif()

# ── Online nodelet library ──────────────────────────────────────────────────
add_library(radar_accumulator_nodelets
  src/radar_format_converter_nodelet.cpp
  src/online_radar_accumulator_nodelet.cpp
  src/pointcloud2_to_pointcloud_nodelet.cpp
)
target_link_libraries(radar_accumulator_nodelets
  ${catkin_LIBRARIES}
  ${PCL_LIBRARIES}
)
if(OpenMP_CXX_FOUND)
  target_link_libraries(radar_accumulator_nodelets OpenMP::OpenMP_CXX)
endif()

# ── Install ─────────────────────────────────────────────────────────────────
install(TARGETS accumulate_radar radar_accumulator_nodelets
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY config/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/config
)

install(FILES nodelet_plugins.xml
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
