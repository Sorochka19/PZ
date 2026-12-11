cmake_minimum_required(VERSION 3.10.2)
project(gazebo_sim_testing_lab)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_robot_motion
    test/test_robot_motion.cpp
  )
  ament_target_dependencies(test_robot_motion
    rclcpp
    geometry_msgs
    nav_msgs
  )
endif()

ament_package()
