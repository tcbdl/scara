#include "scara_ros2_sim/scara_sim_node.hpp"

namespace scara_ros2_sim
{

Matrix4d ScaraSimNode::forwardKinematics(const Vector3d & q) const
{
  const double q1 = q(0);
  const double q2 = q(1);
  const double q3 = q(2);

  const double c12 = std::cos(q1 + q2);
  const double s12 = std::sin(q1 + q2);

  Matrix4d T = Matrix4d::Identity();

  T(0, 0) = c12;
  T(0, 1) = -s12;
  T(1, 0) = s12;
  T(1, 1) = c12;

  T(0, 3) = params_.l1 * std::cos(q1) + params_.l2 * c12;
  T(1, 3) = params_.l1 * std::sin(q1) + params_.l2 * s12;

  // 第三关节为移动关节，正方向定义为沿 -Z 向下。
  T(2, 3) = -q3;

  return T;
}

Vector3d ScaraSimNode::endEffectorPosition(const Vector3d & q) const
{
  const Matrix4d T = forwardKinematics(q);
  return T.block<3, 1>(0, 3);
}

Matrix3d ScaraSimNode::jacobianLinear(const Vector3d & q) const
{
  const double q1 = q(0);
  const double q2 = q(1);

  const double s1 = std::sin(q1);
  const double c1 = std::cos(q1);
  const double s12 = std::sin(q1 + q2);
  const double c12 = std::cos(q1 + q2);

  Matrix3d J = Matrix3d::Zero();

  J(0, 0) = -params_.l1 * s1 - params_.l2 * s12;
  J(0, 1) = -params_.l2 * s12;
  J(0, 2) = 0.0;

  J(1, 0) = params_.l1 * c1 + params_.l2 * c12;
  J(1, 1) = params_.l2 * c12;
  J(1, 2) = 0.0;

  J(2, 0) = 0.0;
  J(2, 1) = 0.0;

  // q3 正方向为 -Z，因此 z = -q3。
  J(2, 2) = -1.0;

  return J;
}

Matrix3d ScaraSimNode::jacobianLinearDot(const Vector3d & q, const Vector3d & dq) const
{
  const double q1 = q(0);
  const double q2 = q(1);

  const double dq1 = dq(0);
  const double dq2 = dq(1);

  const double c1 = std::cos(q1);
  const double s1 = std::sin(q1);
  const double c12 = std::cos(q1 + q2);
  const double s12 = std::sin(q1 + q2);

  Matrix3d Jdot = Matrix3d::Zero();

  Jdot(0, 0) = -params_.l1 * c1 * dq1 - params_.l2 * c12 * (dq1 + dq2);
  Jdot(0, 1) = -params_.l2 * c12 * (dq1 + dq2);
  Jdot(0, 2) = 0.0;

  Jdot(1, 0) = -params_.l1 * s1 * dq1 - params_.l2 * s12 * (dq1 + dq2);
  Jdot(1, 1) = -params_.l2 * s12 * (dq1 + dq2);
  Jdot(1, 2) = 0.0;

  Jdot(2, 0) = 0.0;
  Jdot(2, 1) = 0.0;
  Jdot(2, 2) = 0.0;

  return Jdot;
}

}  // namespace scara_ros2_sim