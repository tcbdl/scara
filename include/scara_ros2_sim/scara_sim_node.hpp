#ifndef SCARA_ROS2_SIM__SCARA_SIM_NODE_HPP_
#define SCARA_ROS2_SIM__SCARA_SIM_NODE_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Dense>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"

namespace scara_ros2_sim
{

using Vector3d = Eigen::Matrix<double, 3, 1>;
using Matrix3d = Eigen::Matrix<double, 3, 3>;
using Matrix4d = Eigen::Matrix<double, 4, 4>;

/**
 * @brief SCARA 机器人物理参数结构体。
 */
struct RobotParams
{
  double m1{2.4312};
  double m2{3.7860};
  double m3{0.5552};

  double l1{0.250};
  double l2{0.250};
  double l3{0.245};

  double r1{0.11860};
  double r2{0.14925};

  double I1{0.03219};
  double I2{0.03376};

  double g{9.8};

  double A1{0.0};
  double A2{0.0};
  double A3{0.0};
  double A4{0.0};
};

/**
 * @brief 期望关节轨迹状态。
 */
struct TrajectoryState
{
  Vector3d q{Vector3d::Zero()};
  Vector3d dq{Vector3d::Zero()};
  Vector3d ddq{Vector3d::Zero()};
};

/**
 * @brief 仿真中的实际关节状态。
 */
struct SimState
{
  Vector3d q{Vector3d::Zero()};
  Vector3d dq{Vector3d::Zero()};
  Vector3d ddq{Vector3d::Zero()};
};

/**
 * @brief 用于 ROS2 的 SCARA RRP 机器人动力学仿真节点。
 */
class ScaraSimNode final : public rclcpp::Node
{
public:
  /**
   * @brief 构造 SCARA 仿真节点。
   */
  ScaraSimNode();

private:
  /**
   * @brief 初始化机器人动力学常数。
   */
  void initializeRobotParams();

  /**
   * @brief 声明并读取 ROS2 参数。
   */
  void loadParameters();

  /**
   * @brief 检查物理参数和仿真参数是否合法。
   */
  void validateParameters() const;

  /**
   * @brief 主仿真定时器回调函数。
   */
  void onTimer();

  /**
   * @brief 计算末端执行器的齐次变换矩阵。
   * @param q 关节变量向量 [q1, q2, q3]，单位分别为 [rad, rad, m]。
   * @return 4x4 齐次变换矩阵。
   */
  Matrix4d forwardKinematics(const Vector3d & q) const;

  /**
   * @brief 计算末端执行器的位置。
   * @param q 关节变量向量。
   * @return 末端笛卡尔位置 [x, y, z]。
   */
  Vector3d endEffectorPosition(const Vector3d & q) const;

  /**
   * @brief 计算末端线速度 Jacobian 矩阵。
   * @param q 关节变量向量。
   * @return 3x3 线速度 Jacobian 矩阵。
   */
  Matrix3d jacobianLinear(const Vector3d & q) const;

  /**
   * @brief 计算末端线速度 Jacobian 对时间的一阶导数。
   * @param q 关节变量向量。
   * @param dq 关节速度向量。
   * @return Jacobian 时间导数矩阵。
   */
  Matrix3d jacobianLinearDot(const Vector3d & q, const Vector3d & dq) const;

  /**
   * @brief 计算机器人惯量矩阵。
   * @param q 关节变量向量。
   * @return 惯量矩阵 M(q)。
   */
  Matrix3d inertiaMatrix(const Vector3d & q) const;

  /**
   * @brief 计算 Coriolis 矩阵。
   * @param q 关节变量向量。
   * @param dq 关节速度向量。
   * @return Coriolis 矩阵 C(q,dq)。
   */
  Matrix3d coriolisMatrix(const Vector3d & q, const Vector3d & dq) const;

  /**
   * @brief 计算 Coriolis 与离心力向量。
   * @param q 关节变量向量。
   * @param dq 关节速度向量。
   * @return C(q,dq)*dq 向量。
   */
  Vector3d coriolisVector(const Vector3d & q, const Vector3d & dq) const;

  /**
   * @brief 计算机器人重力广义力。
   * @return 重力向量 G(q)。
   */
  Vector3d gravityVector() const;

  /**
   * @brief 生成两段三次多项式期望轨迹。
   * @param t 当前仿真时间。
   * @return 期望轨迹状态。
   */
  TrajectoryState cubicTrajectory(const double t) const;

  /**
   * @brief 生成一段起止速度均为零的三次多项式轨迹。
   * @param t 当前局部时间。
   * @param T 轨迹段总时长。
   * @param q_start 起点关节位置。
   * @param q_goal 终点关节位置。
   * @return 期望轨迹状态。
   */
  TrajectoryState cubicSegmentZeroVelocity(
    const double t,
    const double T,
    const Vector3d & q_start,
    const Vector3d & q_goal) const;

  /**
   * @brief 计算 PD 加重力补偿控制力矩。
   * @param desired 期望轨迹状态。
   * @return 控制力矩/力向量 [Nm, Nm, N]。
   */
  Vector3d pdControl(const TrajectoryState & desired) const;

  /**
   * @brief 计算逆动力学控制力矩。
   * @param desired 期望轨迹状态。
   * @return 控制力矩/力向量 [Nm, Nm, N]。
   */
  Vector3d computedTorqueControl(const TrajectoryState & desired) const;

  /**
   * @brief 计算笛卡尔空间阻抗控制力矩。
   * @return 控制力矩/力向量 [Nm, Nm, N]。
   */
  Vector3d impedanceControl() const;

  /**
   * @brief 计算外部广义力。
   * @param t 当前仿真时间。
   * @return 外部广义力 [Nm, Nm, N]。
   */
  Vector3d externalGeneralizedForce(const double t) const;

  /**
   * @brief 根据动力学方程计算关节加速度。
   * @param tau 控制输入力矩/力。
   * @param tau_ext 外部广义力。
   * @return 关节加速度向量。
   */
  Vector3d computeAcceleration(const Vector3d & tau, const Vector3d & tau_ext) const;

  /**
   * @brief 使用半隐式欧拉法积分机器人状态。
   * @param ddq 当前关节加速度。
   */
  void integrate(const Vector3d & ddq);

  /**
   * @brief 发布全部仿真数据。
   * @param desired 期望轨迹状态。
   * @param tau 控制力矩/力。
   * @param tau_ext 外部广义力。
   */
  void publishData(
    const TrajectoryState & desired,
    const Vector3d & tau,
    const Vector3d & tau_ext);

  /**
   * @brief 将 Eigen 三维向量转换为 std::vector。
   * @param v Eigen 三维向量。
   * @return 标准库 vector。
   */
  std::vector<double> toStdVector(const Vector3d & v) const;

  /**
   * @brief 创建 Float64MultiArray 消息。
   * @param data 待发布的数值数组。
   * @return ROS2 Float64MultiArray 消息。
   */
  std_msgs::msg::Float64MultiArray makeArrayMsg(const std::vector<double> & data) const;

  /**
   * @brief 对向量按元素限幅。
   * @param value 原始向量。
   * @param limit 正限幅向量。
   * @return 限幅后的向量。
   */
  Vector3d saturateVector(const Vector3d & value, const Vector3d & limit) const;

  /**
   * @brief 检查向量中是否全部为有限数。
   * @param value 待检查向量。
   * @return 如果全部为有限数则返回 true。
   */
  bool isFiniteVector(const Vector3d & value) const;

private:
  RobotParams params_;
  SimState state_;

  Vector3d q0_{Vector3d::Zero()};
  Vector3d qmid_{Vector3d::Zero()};
  Vector3d qf_{Vector3d::Zero()};

  Vector3d kp_diag_{Vector3d::Zero()};
  Vector3d kd_diag_{Vector3d::Zero()};

  Matrix3d kx_{Matrix3d::Identity()};
  Matrix3d bx_{Matrix3d::Identity()};
  Matrix3d mx_{Matrix3d::Identity()};

  Vector3d impedance_qd_{Vector3d::Zero()};
  Vector3d impedance_xd_{Vector3d::Zero()};
  Vector3d impedance_dxd_{Vector3d::Zero()};
  Vector3d impedance_ddxd_{Vector3d::Zero()};
  Vector3d external_task_force_{Vector3d::Zero()};
  Vector3d external_tau_value_{Vector3d::Zero()};

  Vector3d tau_limit_{80.0, 80.0, 300.0};
  Vector3d dq_limit_{8.0, 8.0, 2.0};
  Vector3d ddq_limit_{80.0, 80.0, 40.0};

  double dt_{0.001};
  double tm_{5.0};
  double tf_{10.0};
  double sim_time_{0.0};
  double external_start_time_{4.0};
  double external_end_time_{6.0};

  std::string controller_type_{"computed_torque"};

  bool finished_{false};

  rclcpp::TimerBase::SharedPtr timer_;

  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr desired_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr actual_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr torque_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr ee_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr error_pub_;
};

}  // namespace scara_ros2_sim

#endif  // SCARA_ROS2_SIM__SCARA_SIM_NODE_HPP_