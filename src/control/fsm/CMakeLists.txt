cmake_minimum_required(VERSION 2.8.3)
project(icarus)

set(CMAKE_VERBOSE_MAKEFILE "false")

set(CMAKE_BUILD_TYPE "Release")
set(CMAKE_CXX_FLAGS "-std=c++14")
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -Wall -g -pthread")
find_package(OpenCV REQUIRED)
find_package(catkin REQUIRED COMPONENTS
  roscpp
  rospy
  quadrotor_msgs
  geometry_msgs
  sensor_msgs
  uav_utils
  mavros_msgs
  geometry_msgs
  object_msgs
  nav_msgs
  std_srvs
)

# add_message_files(
#   FILES
#   object.msg
#   # Message2.msg
# )

list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_LIST_DIR}/cmake")
find_package(Eigen3 REQUIRED) 

catkin_package(
CATKIN_DEPENDS message_runtime
)

include_directories(
  ${catkin_INCLUDE_DIRS}
  ${EIGEN_INCLUDE_DIRS}
  include/${PROJECT_NAME}
  include
)
add_library(icarus_lib STATIC
  include/parameters.h
  include/interface.h
  include/controller.h
  include/fsm.hpp
  include/orbit.h
  src/orbit.cpp
  src/parameters.cpp
  src/interface.cpp
  src/controller.cpp
)

target_link_libraries(icarus_lib
${catkin_LIBRARIES} icarus_lib yaml-cpp glog 
)
add_executable(fsm_node

  src/icarus_node.cpp

)

add_executable(test_node

   src/debug/test.cpp

)

# add_executable(debug_node

#   src/debug/debug.cpp

# )

# add_executable(circle_node

#   src/debug/circle.cpp

# )

# add_executable(baseline_node

#   src/debug/baseline.cpp

# )

# add_executable(orbit_node

#   src/debug/orbit_debug.cpp

# )

 add_executable(linedebug

   src/debug/linedebug.cpp

 )

# add_executable(bspline

#   src/debug/bspline_debug.cpp

# )

add_executable(mission

  src/mission.cpp

)

add_dependencies(fsm_node quadrotor_msgs)

target_link_libraries(fsm_node
  ${catkin_LIBRARIES} icarus_lib yaml-cpp glog
)

target_link_libraries(test_node
   ${catkin_LIBRARIES} icarus_lib yaml-cpp glog
)

# target_link_libraries(debug_node
#   ${catkin_LIBRARIES} icarus_lib yaml-cpp glog
# )

# target_link_libraries(circle_node
#   ${catkin_LIBRARIES} icarus_lib yaml-cpp glog
# )

# target_link_libraries(baseline_node
#   ${catkin_LIBRARIES} icarus_lib yaml-cpp glog
# )

# target_link_libraries(orbit_node
#   ${catkin_LIBRARIES} icarus_lib yaml-cpp glog
#   ${OpenCV_LIBS}
# )

 target_link_libraries(linedebug
   ${catkin_LIBRARIES} icarus_lib yaml-cpp glog
#   ${OpenCV_LIBS}
 )

target_link_libraries(mission
  ${catkin_LIBRARIES} icarus_lib yaml-cpp glog
  ${OpenCV_LIBS}
)

# add_dependencies(baseline_node quadrotor_msgs)
# add_dependencies(circle_node quadrotor_msgs)
# add_dependencies(test_node quadrotor_msgs)

# add_dependencies(orbit_node quadrotor_msgs)