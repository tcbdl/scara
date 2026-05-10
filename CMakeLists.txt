cmake_minimum_required(VERSION 3.8)
project(scara_ros2_sim)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(robot_state_publisher REQUIRED)
find_package(urdf REQUIRED)
find_package(xacro REQUIRED)
find_package(Eigen3 REQUIRED)

include_directories(
  include
  ${EIGEN3_INCLUDE_DIRS}
)

add_executable(scara_sim_node
  src/main.cpp
  src/scara_controllers.cpp
  src/scara_dynamics.cpp
  src/scara_kinematics.cpp
  src/scara_parameters.cpp
  src/scara_publish.cpp
  src/scara_sim_node_constructor.cpp
  src/scara_simulation.cpp
  src/scara_trajectory.cpp
)

ament_target_dependencies(scara_sim_node
  rclcpp
  sensor_msgs
  std_msgs
)

target_link_libraries(scara_sim_node
  Eigen3::Eigen
)

install(
  TARGETS
    scara_sim_node
  DESTINATION
    lib/${PROJECT_NAME}
)

install(
  DIRECTORY
    include/
  DESTINATION
    include
)

install(
  DIRECTORY
    config
    launch
    urdf
    rviz
  DESTINATION
    share/${PROJECT_NAME}
  OPTIONAL
)

install(
  PROGRAMS
    tools/generate_scara_urdf.py
    tools/plot_scara_results.py
  DESTINATION
    lib/${PROJECT_NAME}
  OPTIONAL
)

ament_package()
