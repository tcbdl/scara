#include "scara_ros2_sim/scara_sim_node.hpp"

namespace scara_ros2_sim
{

Vector3d ScaraSimNode::pdControl(const TrajectoryState & desired) const
{
  const Vector3d e = desired.q - state_.q;
  const Vector3d de = desired.dq - state_.dq;

  const Matrix3d Kp = kp_diag_.asDiagonal();
  const Matrix3d Kd = kd_diag_.asDiagonal();

  const Vector3d tau_raw = Kp * e + Kd * de + gravityVector();

  return saturateVector(tau_raw, tau_limit_);
}

Vector3d ScaraSimNode::computedTorqueControl(const TrajectoryState & desired) const
{
  const Vector3d e = desired.q - state_.q;
  const Vector3d de = desired.dq - state_.dq;

  const Matrix3d Kp = kp_diag_.asDiagonal();
  const Matrix3d Kd = kd_diag_.asDiagonal();

  const Vector3d v = desired.ddq + Kd * de + Kp * e;

  const Matrix3d M = inertiaMatrix(state_.q);
  const Vector3d Cqd = coriolisVector(state_.q, state_.dq);
  const Vector3d G = gravityVector();

  const Vector3d tau_raw = M * v + Cqd + G;

  return saturateVector(tau_raw, tau_limit_);
}

Vector3d ScaraSimNode::impedanceControl() const
{
  const Vector3d x = endEffectorPosition(state_.q);
  const Matrix3d J = jacobianLinear(state_.q);
  const Matrix3d Jdot = jacobianLinearDot(state_.q, state_.dq);

  const Vector3d dx = J * state_.dq;

  const Vector3d ex = impedance_xd_ - x;
  const Vector3d dex = impedance_dxd_ - dx;

  const Vector3d impedance_rhs = bx_ * dex + kx_ * ex - external_task_force_;
  const Vector3d ddxr = impedance_ddxd_ + mx_.ldlt().solve(impedance_rhs);

  const Vector3d joint_acc_rhs = ddxr - Jdot * state_.dq;

  Vector3d ddqr = Vector3d::Zero();

  const double det_j = J.determinant();

  if (std::abs(det_j) > 1.0e-8) {
    ddqr = J.fullPivLu().solve(joint_acc_rhs);
  } else {
    const Matrix3d damping = 1.0e-6 * Matrix3d::Identity();
    ddqr = J.transpose() * (J * J.transpose() + damping).ldlt().solve(joint_acc_rhs);
  }

  ddqr = saturateVector(ddqr, ddq_limit_);

  const Matrix3d M = inertiaMatrix(state_.q);
  const Vector3d Cqd = coriolisVector(state_.q, state_.dq);
  const Vector3d G = gravityVector();

  const Vector3d tau_raw = M * ddqr + Cqd + G;

  return saturateVector(tau_raw, tau_limit_);
}

}  // namespace scara_ros2_sim