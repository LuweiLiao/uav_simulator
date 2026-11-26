cmake_minimum_required(VERSION 2.8.3)

project(uav_gazebo_plugin)

set(CMAKE_MODULE_PATH "${CMAKE_MODULE_PATH}" "${CMAKE_CURRENT_SOURCE_DIR}/cmake")


add_definitions(-std=c++11)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  sensor_msgs
  geometry_msgs
  std_msgs
  mav_msgs
)


find_package(gazebo REQUIRED)
find_package(Eigen REQUIRED)
find_package(mavlink REQUIRED)

# Load catkin and all dependencies required for this package
find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
  gazebo_ros
  gazebo_plugins
)

catkin_package(
  INCLUDE_DIRS include ${Eigen_INCLUDE_DIRS}
  # LIBRARIES pid 
  CATKIN_DEPENDS roscpp geometry_msgs gazebo_plugins mav_msgs std_msgs
  DEPENDS Eigen3
)

include_directories(
  include 
  ${catkin_INCLUDE_DIRS}
  ${GAZEBO_INCLUDE_DIRS}
  ${Eigen_INCLUDE_DIRS}
  ${mavlink_INCLUDE_DIRS}
)
include_directories(${mav_msgs_INCLUDE_DIRS})

add_library(HelloModelPlugin SHARED src/HelloModelPlugin.cc)
target_link_libraries(HelloModelPlugin ${catkin_LIBRARIES} ${GAZEBO_LIBRARIES})

add_library(HelloWorldPlugin SHARED src/HelloWorldPlugin.cc)
target_link_libraries(HelloWorldPlugin ${catkin_LIBRARIES} ${GAZEBO_LIBRARIES})

add_library(MotorsPlugin SHARED src/MotorsPlugin.cc)
target_link_libraries(MotorsPlugin ${catkin_LIBRARIES} ${GAZEBO_LIBRARIES})

add_library(ArduRotorNormPlugin SHARED src/ArduRotorNormPlugin.cc)
target_link_libraries(ArduRotorNormPlugin ${catkin_LIBRARIES} ${GAZEBO_LIBRARIES})

add_library(PoleHoldReleasePlugin SHARED src/PoleHoldReleasePlugin.cc)
target_link_libraries(PoleHoldReleasePlugin ${catkin_LIBRARIES} ${GAZEBO_LIBRARIES})

add_library(PoleMavlinkPosePlugin SHARED src/PoleMavlinkPosePlugin.cc)
target_link_libraries(PoleMavlinkPosePlugin ${catkin_LIBRARIES} ${GAZEBO_LIBRARIES})

add_library(SawMavlinkPosePlugin SHARED src/SawMavlinkPosePlugin.cc)
target_link_libraries(SawMavlinkPosePlugin ${catkin_LIBRARIES} ${GAZEBO_LIBRARIES})

add_library(ArduRotorTiltPlugin SHARED src/ArduRotorTiltPlugin.cc)
target_link_libraries(ArduRotorTiltPlugin ${catkin_LIBRARIES} ${GAZEBO_LIBRARIES})

add_library(ArduRotorOctBoxPlugin SHARED src/ArduRotorOctBoxPlugin.cc)
target_link_libraries(ArduRotorOctBoxPlugin ${catkin_LIBRARIES} ${GAZEBO_LIBRARIES})

add_library(position_controller SHARED src/position_controller.cc)
target_link_libraries(position_controller ${catkin_LIBRARIES} ${GAZEBO_LIBRARIES})

add_library(ArduRotorTiltPIDPlugin SHARED src/ArduRotorTiltPIDPlugin.cc)
target_link_libraries(ArduRotorTiltPIDPlugin ${catkin_LIBRARIES} ${GAZEBO_LIBRARIES})

add_library(ArduRotorQuadOctPlugin SHARED src/ArduRotorQuadOctPlugin.cc)
target_link_libraries(ArduRotorQuadOctPlugin ${catkin_LIBRARIES} ${GAZEBO_LIBRARIES})

add_library(ArduRotorBalancebotPlugin SHARED src/ArduRotorBalancebotPlugin.cc)
target_link_libraries(ArduRotorBalancebotPlugin ${catkin_LIBRARIES} ${GAZEBO_LIBRARIES})

add_library(ArduRotorBalanceTailsitter SHARED src/ArduRotorBalanceTailsitter.cc)
target_link_libraries(ArduRotorBalanceTailsitter ${catkin_LIBRARIES} ${GAZEBO_LIBRARIES})

add_library(ArduRotorBV2 SHARED src/ArduRotorBV2.cc)
target_link_libraries(ArduRotorBV2 ${catkin_LIBRARIES} ${GAZEBO_LIBRARIES})

add_library(ArduRotorBicopter SHARED src/ArduRotorBicopter.cc)
target_link_libraries(ArduRotorBicopter ${catkin_LIBRARIES} ${GAZEBO_LIBRARIES})

add_library(ArduRotorQuadruped SHARED src/ArduRotorQuadruped.cc)
target_link_libraries(ArduRotorQuadruped ${catkin_LIBRARIES} ${GAZEBO_LIBRARIES})

add_library(ArduRotorQuadrupedBicopter SHARED src/ArduRotorQuadrupedBicopter.cc)
target_link_libraries(ArduRotorQuadrupedBicopter ${catkin_LIBRARIES} ${GAZEBO_LIBRARIES})

add_library(ArduRotorScorpio SHARED src/ArduRotorScorpio.cc)
target_link_libraries(ArduRotorScorpio ${catkin_LIBRARIES} ${GAZEBO_LIBRARIES})

add_library(ArduRotorQuadruped_ck SHARED src/ArduRotorQuadruped_ck.cc)
target_link_libraries(ArduRotorQuadruped_ck ${catkin_LIBRARIES} ${GAZEBO_LIBRARIES})


add_library(ArduRotorTiltTricopter SHARED src/ArduRotorTiltTricopter.cc)
target_link_libraries(ArduRotorTiltTricopter ${catkin_LIBRARIES} ${GAZEBO_LIBRARIES})

add_library(ArduRotorM22Tricopter SHARED src/ArduRotorM22Tricopter.cc src/M22LkJointSim.cc)
target_link_libraries(ArduRotorM22Tricopter ${catkin_LIBRARIES} ${GAZEBO_LIBRARIES})

add_library(ArduRotorTiltQuadcopter SHARED src/ArduRotorTiltQuadcopter.cc)
target_link_libraries(ArduRotorTiltQuadcopter ${catkin_LIBRARIES} ${GAZEBO_LIBRARIES})

add_library(GazeboAdm002Plugin SHARED src/GazeboAdm002Plugin.cc)
set_target_properties(GazeboAdm002Plugin PROPERTIES OUTPUT_NAME gazebo_adm002_plugin)
target_link_libraries(GazeboAdm002Plugin ${catkin_LIBRARIES} ${GAZEBO_LIBRARIES})

if(CATKIN_ENABLE_TESTING)
  catkin_add_gtest(test_adm002_protocol test/test_adm002_protocol.cpp)
  if(TARGET test_adm002_protocol)
    target_link_libraries(test_adm002_protocol ${catkin_LIBRARIES})
  endif()
endif()

add_library(ArduRotorTiltQuadcopterArm SHARED src/ArduRotorTiltQuadcopterArm.cc)
target_link_libraries(ArduRotorTiltQuadcopterArm ${catkin_LIBRARIES} ${GAZEBO_LIBRARIES})
