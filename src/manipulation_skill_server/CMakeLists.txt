cmake_minimum_required(VERSION 3.8)
project(manipulation_skill_server)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(control_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(manipulation_interfaces REQUIRED)
find_package(moveit_core REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(moveit_ros_planning REQUIRED)
find_package(moveit_task_constructor_core REQUIRED)
find_package(moveit_task_constructor_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(Threads REQUIRED)
find_package(trajectory_msgs REQUIRED)

# The core without ROS: tasks, runner and backend interfaces. Its tests link only this.
add_library(${PROJECT_NAME}_core STATIC
  src/busy_task_runner.cpp
  src/go_to_position_task.cpp
  src/grip_task.cpp
  src/gripper_settings.cpp
  src/named_pose_table.cpp
  src/release_task.cpp
)
target_compile_features(${PROJECT_NAME}_core PUBLIC cxx_std_17)
target_include_directories(${PROJECT_NAME}_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
target_link_libraries(${PROJECT_NAME}_core PUBLIC Threads::Threads)
set_target_properties(${PROJECT_NAME}_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

# The ROS layer: parameters, the action server and message conversions, without logic.
add_library(${PROJECT_NAME}_ros STATIC
  src/conversions.cpp
  src/skill_server_ros.cpp
)
target_link_libraries(${PROJECT_NAME}_ros PUBLIC
  ${PROJECT_NAME}_core
  ${manipulation_interfaces_TARGETS}
  rclcpp::rclcpp
  rclcpp_action::rclcpp_action
)
set_target_properties(${PROJECT_NAME}_ros PROPERTIES POSITION_INDEPENDENT_CODE ON)

# The motion backend on the MoveIt Task Constructor, and the execution of its solutions.
add_library(${PROJECT_NAME}_mtc STATIC
  src/mtc_motion_backend.cpp
  src/task_solution_executor.cpp
)
target_link_libraries(${PROJECT_NAME}_mtc PUBLIC
  ${PROJECT_NAME}_core
  ${moveit_msgs_TARGETS}
  ${moveit_task_constructor_msgs_TARGETS}
  moveit_core::moveit_planning_scene
  moveit_ros_planning::moveit_robot_model_loader
  moveit_task_constructor_core::moveit_task_constructor_core_stages
  rclcpp::rclcpp
  rclcpp_action::rclcpp_action
  ${geometry_msgs_TARGETS}
  tf2::tf2
  tf2_geometry_msgs::tf2_geometry_msgs
  tf2_ros::tf2_ros
)
set_target_properties(${PROJECT_NAME}_mtc PROPERTIES POSITION_INDEPENDENT_CODE ON)

# The gripper backend on a JointTrajectoryController (Isaac Sim).
add_library(${PROJECT_NAME}_gripper STATIC
  src/trajectory_gripper_backend.cpp
)
target_link_libraries(${PROJECT_NAME}_gripper PUBLIC
  ${PROJECT_NAME}_core
  ${control_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  ${trajectory_msgs_TARGETS}
  rclcpp::rclcpp
  rclcpp_action::rclcpp_action
)
set_target_properties(${PROJECT_NAME}_gripper PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_executable(skill_server_node src/skill_server_node.cpp)
target_link_libraries(skill_server_node
  ${PROJECT_NAME}_ros ${PROJECT_NAME}_mtc ${PROJECT_NAME}_gripper)
install(TARGETS skill_server_node DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # LICENSE-TEAM covers the team's code: no per-file copyright headers here.
  set(ament_cmake_copyright_FOUND TRUE)
  # The cpplint hook of ament_lint_auto takes no filters, so cpplint is registered below.
  list(APPEND AMENT_LINT_AUTO_EXCLUDE ament_cmake_cpplint)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_cpplint REQUIRED)
  ament_cpplint(FILTERS "-legal/copyright")

  find_package(ament_cmake_gtest REQUIRED)
  foreach(test_name
      test_busy_task_runner
      test_go_to_position_task
      test_grip_task
      test_gripper_settings
      test_named_pose_table
      test_release_task)
    ament_add_gtest(${test_name} test/${test_name}.cpp)
    target_link_libraries(${test_name} ${PROJECT_NAME}_core)
  endforeach()
  foreach(test_name
      test_conversions
      test_skill_server_ros)
    ament_add_gtest(${test_name} test/${test_name}.cpp TIMEOUT 120)
    target_link_libraries(${test_name} ${PROJECT_NAME}_ros)
  endforeach()
  ament_add_gtest(test_task_solution_executor test/test_task_solution_executor.cpp TIMEOUT 120)
  target_link_libraries(test_task_solution_executor ${PROJECT_NAME}_mtc)

  # The MoveIt parameters of the LWA 4P, as skill_server.launch.py builds them. Written at
  # every build, so the test always plans with the current robot model.
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  set(moveit_parameters_file ${CMAKE_CURRENT_BINARY_DIR}/test_moveit_parameters.yaml)
  add_custom_target(test_moveit_parameters ALL
    COMMAND Python3::Interpreter
      ${CMAKE_CURRENT_SOURCE_DIR}/test/write_moveit_parameters.py ${moveit_parameters_file}
    BYPRODUCTS ${moveit_parameters_file}
    COMMENT "Writing the MoveIt parameters of the LWA 4P for test_mtc_motion_backend")
  ament_add_gtest(test_mtc_motion_backend test/test_mtc_motion_backend.cpp TIMEOUT 300)
  target_link_libraries(test_mtc_motion_backend ${PROJECT_NAME}_mtc)
  target_compile_definitions(test_mtc_motion_backend PRIVATE
    MOVEIT_PARAMETERS_FILE="${moveit_parameters_file}")
  add_dependencies(test_mtc_motion_backend test_moveit_parameters)
  ament_add_gtest(
    test_trajectory_gripper_backend test/test_trajectory_gripper_backend.cpp TIMEOUT 120)
  target_link_libraries(test_trajectory_gripper_backend ${PROJECT_NAME}_gripper)
endif()

ament_package()
