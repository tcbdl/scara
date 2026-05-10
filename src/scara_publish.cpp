// src/scara_publish.cpp

#include "scara_ros2_sim/scara_sim_node.hpp"

namespace scara_ros2_sim
{

void ScaraSimNode::publishData(
  const TrajectoryState & desired,
  const Vector3d & tau,
  const Vector3d & tau_ext)
{
  sensor_msgs::msg::JointState joint_msg;
  joint_msg.header.stamp = now();
  joint_msg.name = {"joint1", "joint2", "joint3"};
  joint_msg.position = toStdVector(state_.q);
  joint_msg.velocity = toStdVector(state_.dq);
  joint_msg.effort = toStdVector(tau);
  joint_state_pub_->publish(joint_msg);

  std::vector<double> desired_data;
  desired_data.reserve(9);

  for (int i = 0; i < 3; ++i) {
    desired_data.push_back(desired.q(i));
  }

  for (int i = 0; i < 3; ++i) {
    desired_data.push_back(desired.dq(i));
  }

  for (int i = 0; i < 3; ++i) {
    desired_data.push_back(desired.ddq(i));
  }

  desired_pub_->publish(makeArrayMsg(desired_data));

  std::vector<double> actual_data;
  actual_data.reserve(9);

  for (int i = 0; i < 3; ++i) {
    actual_data.push_back(state_.q(i));
  }

  for (int i = 0; i < 3; ++i) {
    actual_data.push_back(state_.dq(i));
  }

  for (int i = 0; i < 3; ++i) {
    actual_data.push_back(state_.ddq(i));
  }

  actual_pub_->publish(makeArrayMsg(actual_data));

  std::vector<double> torque_data;
  torque_data.reserve(6);

  for (int i = 0; i < 3; ++i) {
    torque_data.push_back(tau(i));
  }

  for (int i = 0; i < 3; ++i) {
    torque_data.push_back(tau_ext(i));
  }

  torque_pub_->publish(makeArrayMsg(torque_data));

  const Vector3d x = endEffectorPosition(state_.q);
  const Vector3d dx = jacobianLinear(state_.q) * state_.dq;

  std::vector<double> ee_data;
  ee_data.reserve(6);

  for (int i = 0; i < 3; ++i) {
    ee_data.push_back(x(i));
  }

  for (int i = 0; i < 3; ++i) {
    ee_data.push_back(dx(i));
  }

  ee_pub_->publish(makeArrayMsg(ee_data));

  const Vector3d e = desired.q - state_.q;
  const Vector3d de = desired.dq - state_.dq;

  std::vector<double> error_data;
  error_data.reserve(6);

  for (int i = 0; i < 3; ++i) {
    error_data.push_back(e(i));
  }

  for (int i = 0; i < 3; ++i) {
    error_data.push_back(de(i));
  }

  error_pub_->publish(makeArrayMsg(error_data));
}

std::vector<double> ScaraSimNode::toStdVector(const Vector3d & v) const
{
  return {v(0), v(1), v(2)};
}

std_msgs::msg::Float64MultiArray ScaraSimNode::makeArrayMsg(
  const std::vector<double> & data) const
{
  std_msgs::msg::Float64MultiArray msg;
  msg.data = data;
  return msg;
}

}  // namespace scara_ros2_sim