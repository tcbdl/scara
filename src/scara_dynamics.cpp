// src/scara_dynamics.cpp

#include "scara_ros2_sim/scara_sim_node.hpp"

namespace scara_ros2_sim
{

Matrix3d ScaraSimNode::inertiaMatrix(const Vector3d & q) const
{
  const double q2 = q(1);
  const double c2 = std::cos(q2);

  Matrix3d M = Matrix3d::Zero();

  M(0, 0) = params_.A1 + params_.A2 + params_.A3 + 2.0 * params_.A4 * c2;
  M(0, 1) = params_.A3 + params_.A4 * c2;
  M(0, 2) = 0.0;

  M(1, 0) = M(0, 1);
  M(1, 1) = params_.A3;
  M(1, 2) = 0.0;

  M(2, 0) = 0.0;
  M(2, 1) = 0.0;
  M(2, 2) = params_.m3;

  return M;
}

Matrix3d ScaraSimNode::coriolisMatrix(const Vector3d & q, const Vector3d & dq) const
{
  const double q2 = q(1);
  const double dq1 = dq(0);
  const double dq2 = dq(1);

  const double h = params_.A4 * std::sin(q2);

  Matrix3d C = Matrix3d::Zero();

  C(0, 0) = -h * dq2;
  C(0, 1) = -h * (dq1 + dq2);
  C(0, 2) = 0.0;

  C(1, 0) = h * dq1;
  C(1, 1) = 0.0;
  C(1, 2) = 0.0;

  C(2, 0) = 0.0;
  C(2, 1) = 0.0;
  C(2, 2) = 0.0;

  return C;
}

Vector3d ScaraSimNode::coriolisVector(const Vector3d & q, const Vector3d & dq) const
{
  return coriolisMatrix(q, dq) * dq;
}

Vector3d ScaraSimNode::gravityVector() const
{
  Vector3d G = Vector3d::Zero();

  G(0) = 0.0;
  G(1) = 0.0;

  // q3 正方向为 -Z 向下。
  // 势能 V = m * g * z = m * g * (-q3)。
  // 因此 G3 = dV/dq3 = -m * g。
  G(2) = -params_.m3 * params_.g;

  return G;
}

}  // namespace scara_ros2_sim