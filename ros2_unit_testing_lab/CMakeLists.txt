cmake_minimum_required(VERSION 3.10.2)
project(ros2_unit_testing_lab)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)

include_directories(include)

add_library(battery_monitor_lib SHARED src/battery_monitor.cpp)
target_include_directories(battery_monitor_lib PUBLIC include)
ament_target_dependencies(battery_monitor_lib rclcpp std_msgs std_srvs)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_gmock REQUIRED)
  find_package(rtest REQUIRED)

  ament_add_gtest(test_filter
    test/test_filter.cpp
    src/low_pass_filter.cpp
  )
  target_include_directories(test_filter PUBLIC include)
  ament_target_dependencies(test_filter rclcpp std_msgs)

  test_tools_add_doubles(battery_monitor_lib
    AMENT_DEPENDENCIES
      rclcpp::rclcpp
      ${std_msgs_TARGETS}
      ${std_srvs_TARGETS}
  )

  add_executable(test_battery_rtest
    test/test_battery_rtest.cpp
  )
  target_include_directories(test_battery_rtest PRIVATE include)
  target_link_libraries(test_battery_rtest
    battery_monitor_lib_test_doubles
  )
  ament_add_gmock_test(test_battery_rtest)
endif()

ament_package()
