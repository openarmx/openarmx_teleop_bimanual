# Creative Commons Attribution-NonCommercial-ShareAlike 4.0 International
#
# Copyright (c) 2026 Chengdu Changshu Robot Co., Ltd.
# https://www.openarmx.com
#
# This work is licensed under the Creative Commons Attribution-NonCommercial-ShareAlike
# 4.0 International License (CC BY-NC-SA 4.0).
#
# To view a copy of this license, visit:
# http://creativecommons.org/licenses/by-nc-sa/4.0/
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND.

cmake_minimum_required(VERSION 3.8)
project(openarmx_teleop_bimanual)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(openarmx_can REQUIRED)
find_package(openarmx_interfaces REQUIRED)
find_package(urdf REQUIRED)
find_package(urdfdom REQUIRED)
find_package(urdfdom_headers REQUIRED)
find_package(orocos_kdl REQUIRED)
find_package(kdl_parser REQUIRED)
find_package(Eigen3 REQUIRED)

# Dynamics library
add_library(openarmx_teleop_bimanual_dynamics STATIC
  src/dynamics.cpp
)

target_include_directories(openarmx_teleop_bimanual_dynamics PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(openarmx_teleop_bimanual_dynamics
  urdf
  urdfdom
  urdfdom_headers
  orocos_kdl
  kdl_parser
)

target_link_libraries(openarmx_teleop_bimanual_dynamics
  Eigen3::Eigen
  openarmx_can::openarmx_can
)

# Mode 1: teleop_bimanual_node (without gravity compensation)
add_executable(teleop_bimanual_node
  src/teleop_bimanual_node.cpp
)

target_include_directories(teleop_bimanual_node PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_link_libraries(teleop_bimanual_node
  openarmx_can::openarmx_can
)

ament_target_dependencies(teleop_bimanual_node
  rclcpp
  std_msgs
  sensor_msgs
  builtin_interfaces
  openarmx_interfaces
  urdf
  urdfdom
  urdfdom_headers
)

# Mode 2: teleop_bimanual_with_gravitycomp_single (with gravity compensation)
add_executable(teleop_bimanual_with_gravitycomp_single
  src/teleop_bimanual_with_gravitycomp_single.cpp
)

target_include_directories(teleop_bimanual_with_gravitycomp_single PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_link_libraries(teleop_bimanual_with_gravitycomp_single
  openarmx_teleop_bimanual_dynamics
)

ament_target_dependencies(teleop_bimanual_with_gravitycomp_single
  rclcpp
  std_msgs
  sensor_msgs
  builtin_interfaces
  openarmx_interfaces
  urdf
  urdfdom
  urdfdom_headers
)

install(TARGETS
  teleop_bimanual_node
  teleop_bimanual_with_gravitycomp_single
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  include/
  DESTINATION include
)

install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
