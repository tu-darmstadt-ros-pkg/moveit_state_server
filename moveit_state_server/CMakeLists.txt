cmake_minimum_required(VERSION 3.25)
project(moveit_state_server)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(action_msgs REQUIRED)
find_package(moveit_core REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(moveit_state_server_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(controller_manager REQUIRED)
find_package(controller_orchestrator REQUIRED)
find_package(Eigen3 REQUIRED)

include_directories(include ${EIGEN3_INCLUDE_DIRS})

add_library(
  joint_state_storage_objs STATIC
  src/joint_state_file_storage.cpp # + src/joint_state_database.cpp ...
)
target_include_directories(joint_state_storage_objs PUBLIC include)
target_link_libraries(joint_state_storage_objs rclcpp::rclcpp
                      sensor_msgs::sensor_msgs)

add_executable(moveit_state_server src/moveit_state_server.cpp
                                   src/goal_execution.cpp)
target_link_libraries(moveit_state_server joint_state_storage_objs)
target_link_libraries(
  moveit_state_server
  rclcpp::rclcpp
  rclcpp_action::rclcpp_action
  action_msgs::action_msgs
  moveit_core::moveit_core
  moveit_msgs::moveit_msgs
  moveit_ros_planning_interface::moveit_ros_planning_interface
  moveit_state_server_msgs::moveit_state_server_msgs
  geometry_msgs::geometry_msgs
  controller_manager::controller_manager
  sensor_msgs::sensor_msgs
  tf2_ros::tf2_ros
  controller_orchestrator::controller_orchestrator)

install(TARGETS moveit_state_server RUNTIME DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(joint_state_storage_test test/joint_state_storage_test.cpp)
  target_link_libraries(joint_state_storage_test joint_state_storage_objs)
  target_link_libraries(
    joint_state_storage_test
    rclcpp::rclcpp
    moveit_core::moveit_core
    moveit_ros_planning_interface::moveit_ros_planning_interface
    moveit_state_server_msgs::moveit_state_server_msgs
    geometry_msgs::geometry_msgs
    controller_manager::controller_manager)
  ament_add_gtest(goal_execution_test test/goal_execution_test.cpp
                  src/goal_execution.cpp)
  target_link_libraries(
    goal_execution_test controller_orchestrator::controller_orchestrator
    moveit_msgs::moveit_msgs moveit_state_server_msgs::moveit_state_server_msgs
    rclcpp_action::rclcpp_action)

endif()

ament_package()
