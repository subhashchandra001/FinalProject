cmake_minimum_required(VERSION 3.0.2)
project(smart_tourbot_pkg)

## Compile as C++11, supported in ROS Kinetic and newer
# add_compile_options(-std=c++11)

## Find catkin macros and libraries
find_package(catkin REQUIRED COMPONENTS
  gazebo_ros
  geometry_msgs
  rospy
  sensor_msgs
  std_msgs
  nav_msgs
)

################################################
## Declare ROS messages, services and actions ##
################################################

# (None for this package right now – everything is Python nodes.)

###################################
## catkin specific configuration ##
###################################
## The catkin_package macro generates cmake config files for your package
catkin_package(
  # INCLUDE_DIRS include
  # LIBRARIES smart_tourbot_pkg
  CATKIN_DEPENDS gazebo_ros geometry_msgs rospy sensor_msgs std_msgs nav_msgs
  # DEPENDS system_lib
)

###########
## Build ##
###########

## Specify additional locations of header files
include_directories(
  # include
  ${catkin_INCLUDE_DIRS}
)

#############
## Install ##
#############

## Install Python nodes so they are usable after install
catkin_install_python(PROGRAMS
  scripts/reactive_controller.py
  scripts/world_model.py
  scripts/route_planner.py
  scripts/tour_executor.py
  scripts/path_follower.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

#############
## Testing ##
#############

## (No tests defined yet)
# catkin_add_nosetests(test)

