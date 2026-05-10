#include <chrono>
#include <functional>

#include "scara_ros2_sim/scara_sim_node.hpp"

namespace scara_ros2_sim
{

ScaraSimNode::ScaraSimNode()
: Node("scara_sim_node")
{
  initializeRobotParams();
  loadParameters();
  validateParameters();

  state_.q = q0_;
  state_.dq = Vector3d::Zero();
  state_.ddq = Vector3d::Zero();

  impedance_xd_ = endEffectorPosition(impedance_qd_);

  joint_state_pub_ = create_publisher<sensor_msgs::msg::JointState>("joint_states", 10);
  desired_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>("scara/desired", 10);
  actual_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>("scara/actual", 10);
  torque_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>("scara/torque", 10);
  ee_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>("scara/end_effector", 10);
  error_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>("scara/error", 10);

  const auto period = std::chrono::duration<double>(dt_);
  timer_ = create_wall_timer(
    std::chrono::duration_cast<std::chrono::nanoseconds>(period),
    std::bind(&ScaraSimNode::onTimer, this));

  RCLCPP_INFO(get_logger(), "SCARA ROS2 仿真节点已启动。");
  RCLCPP_INFO(get_logger(), "controller_type = %s", controller_type_.c_str());
  RCLCPP_INFO(get_logger(), "dt = %.6f, tm = %.3f, tf = %.3f", dt_, tm_, tf_);
}

void ScaraSimNode::onTimer()
{
  if (finished_) {
    return;
  }

  try {
    TrajectoryState desired = cubicTrajectory(sim_time_);
    Vector3d tau = Vector3d::Zero();

    if (controller_type_ == "pd") {
      tau = pdControl(desired);
    } else if (controller_type_ == "computed_torque") {
      tau = computedTorqueControl(desired);
    } else if (controller_type_ == "impedance") {
      tau = impedanceControl();
      desired.q = impedance_qd_;
      desired.dq = Vector3d::Zero();
      desired.ddq = Vector3d::Zero();
    } else {
      RCLCPP_ERROR_THROTTLE(
        get_logger(),
        *get_clock(),
        1000,
        "无效控制器类型: %s",
        controller_type_.c_str());
      return;
    }

    const Vector3d tau_ext = externalGeneralizedForce(sim_time_);
    const Vector3d ddq = computeAcceleration(tau, tau_ext);

    integrate(ddq);
    publishData(desired, tau, tau_ext);

    sim_time_ += dt_;

    if (sim_time_ > tf_ + 0.5) {
      finished_ = true;
      timer_->cancel();
      RCLCPP_INFO(get_logger(), "SCARA 仿真完成，最终时间 %.3f s。", sim_time_);
    }
  } catch (const std::exception & e) {
    finished_ = true;
    timer_->cancel();
    RCLCPP_ERROR(get_logger(), "SCARA 仿真因数值错误停止: %s", e.what());
  }
}

}  // namespace scara_ros2_sim