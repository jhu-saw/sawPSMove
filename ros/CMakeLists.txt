# SPDX-License-Identifier: MIT
# Copyright (c) 2025 Johns Hopkins University

cmake_minimum_required (VERSION 3.16)
if (POLICY CMP0144)
  cmake_policy (SET CMP0144 NEW)
endif ()
project (ps_move VERSION 0.1.0)

# first test for ROS1
set (ROS1_depends cisst_ros_crtk roscpp roslib)

find_package (catkin QUIET
  COMPONENTS
  ${ROS1_depends})

# ROS 1
if (catkin_FOUND)
  set (ROS_VERSION 1)
  catkin_package (CATKIN_DEPENDS ${ROS1_depends})
  include_directories (${catkin_INCLUDE_DIRS})
else (catkin_FOUND)

  # look for ROS2
  find_package (ament_cmake QUIET)
  if (ament_cmake_FOUND)
    set (ROS_VERSION 2)
    set (ROS2_depends rclcpp
      std_msgs std_srvs
      geometry_msgs sensor_msgs diagnostic_msgs
      tf2_ros tf2_msgs
      cisst_msgs crtk_msgs
      cisst_ros_bridge cisst_ros_crtk
      )
    foreach (_dep ${ROS2_depends})
      find_package (${_dep} REQUIRED)
    endforeach ()

  endif (ament_cmake_FOUND)
endif (catkin_FOUND)

# find cisst and make sure the required libraries have been compiled
set (REQUIRED_CISST_LIBRARIES
  cisstCommon
  cisstCommonQt
  cisstVector
  cisstVectorQt
  cisstOSAbstraction
  cisstMultiTask
  cisstMultiTaskQt
  cisstParameterTypes
  cisstParameterTypesQt)

find_package (cisst 1.5 REQUIRED COMPONENTS ${REQUIRED_CISST_LIBRARIES})

# set paths
cisst_set_output_path ()

  # sawPSMove has been compiled within cisst, we should find it automatically
find_package (sawPSMove REQUIRED)

# sawPSMove configuration
include_directories (${CATKIN_DEVEL_PREFIX}/include ${sawPSMove_INCLUDE_DIR})

link_directories (${sawPSMove_LIBRARY_DIR})

add_executable (ps_move src/ps_move.cpp)
target_link_libraries (ps_move
  ${sawPSMove_LIBRARIES}
  ${catkin_LIBRARIES}
  ${cisst_LIBRARIES})

install (FILES ../LICENSE
  DESTINATION share/${PROJECT_NAME})
install (TARGETS ps_move
  LIBRARY DESTINATION lib/${PROJECT_NAME}
  RUNTIME DESTINATION lib/${PROJECT_NAME}
  LIBRARY DESTINATION lib
  INCLUDES DESTINATION include)

install (DIRECTORY ../share/
  DESTINATION share/${PROJECT_NAME}
  PATTERN "launch" EXCLUDE
  PATTERN "*.launch.py" EXCLUDE
  PATTERN "*.pyc" EXCLUDE)

install (DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch)

if (ROS_VERSION EQUAL 2)
  ament_target_dependencies (
    ps_move
    ${ROS2_depends}
    )
  ament_package ()
endif ()
