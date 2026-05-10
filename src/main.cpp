// src/main.cpp

#include <exception>
#include <iostream>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "scara_ros2_sim/scara_sim_node.hpp"

/**
 * @brief ROS2 节点入口函数。
 * @param argc 命令行参数数量。
 * @param argv 命令行参数数组。
 * @return 程序退出码。
 */
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  try {
    const auto node = std::make_shared<scara_ros2_sim::ScaraSimNode>();
    rclcpp::spin(node);
  } catch (const std::exception & e) {
    std::cerr << "SCARA 仿真节点错误: " << e.what() << std::endl;
  }

  rclcpp::shutdown();
  return 0;
}