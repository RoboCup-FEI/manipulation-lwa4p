cmake_minimum_required(VERSION 3.8)
project(grasp_point_cv)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED)
find_package(grasp_point_cv_interfaces REQUIRED)

# Pure logic (OpenCV only, no ROS): Hough, median depth, pinhole.
add_library(grasp_point_cv_core src/grasp_point_cv.cpp)
target_include_directories(grasp_point_cv_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  ${OpenCV_INCLUDE_DIRS})
target_link_libraries(grasp_point_cv_core ${OpenCV_LIBS})

# ROS node: the ROS layer + main, linked to the pure logic.
add_executable(grasp_point_cv_node
  src/grasp_point_cv_ros.cpp
  src/grasp_point_cv_node.cpp)
ament_target_dependencies(grasp_point_cv_node
  rclcpp sensor_msgs geometry_msgs std_msgs cv_bridge grasp_point_cv_interfaces)
target_link_libraries(grasp_point_cv_node grasp_point_cv_core)

install(TARGETS grasp_point_cv_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # Linters that ament_lint_auto must skip:
  # copyright (no headers in this repository, the MIT license is in LICENSE)
  # and cpplint (added by hand below).
  list(APPEND AMENT_LINT_AUTO_EXCLUDE ament_cmake_copyright ament_cmake_cpplint)
  ament_lint_auto_find_test_dependencies()

  # Same check as the cpp-style CI job: cpplint without legal/copyright.
  find_package(ament_cmake_cpplint REQUIRED)
  ament_cpplint(FILTERS "-legal/copyright")

  # Unit tests of the pure logic (no ROS needed at runtime).
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_grasp_point_cv test/test_grasp_point_cv.cpp)
  target_link_libraries(test_grasp_point_cv grasp_point_cv_core)
endif()

ament_package()
