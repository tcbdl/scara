// src/scara_simulation.cpp

#include "scara_ros2_sim/scara_sim_node.hpp"

namespace scara_ros2_sim
{

Vector3d ScaraSimNode::externalGeneralizedForce(const double t) const
{
  if (t >= external_start_time_ && t <= external_end_time_) {
    return external_tau_value_;
  }

  return Vector3d::Zero();
}

Vector3d ScaraSimNode::computeAcceleration(
  const Vector3d & tau,
  const Vector3d & tau_ext) const
{
  const Matrix3d M = inertiaMatrix(state_.q);
  const Vector3d Cqd = coriolisVector(state_.q, state_.dq);
  const Vector3d G = gravityVector();

  const Vector3d tau_limited = saturateVector(tau, tau_limit_);
  const Vector3d tau_ext_limited = saturateVector(tau_ext, tau_limit_);

  const Vector3d rhs = tau_limited + tau_ext_limited - Cqd - G;
  Vector3d ddq = M.ldlt().solve(rhs);

  if (!isFiniteVector(ddq)) {
    throw std::runtime_error("computeAcceleration produced non-finite ddq.");
  }

  ddq = saturateVector(ddq, ddq_limit_);

  return ddq;
}

void ScaraSimNode::integrate(const Vector3d & ddq)
{
  if (!isFiniteVector(ddq)) {
    throw std::runtime_error("integrate received non-finite ddq.");
  }

  state_.ddq = saturateVector(ddq, ddq_limit_);

  state_.dq += state_.ddq * dt_;
  state_.dq = saturateVector(state_.dq, dq_limit_);

  state_.q += state_.dq * dt_;

  if (!isFiniteVector(state_.q) || !isFiniteVector(state_.dq)) {
    throw std::runtime_error("Robot state became non-finite during integration.");
  }
}

Vector3d ScaraSimNode::saturateVector(const Vector3d & value, const Vector3d & limit) const
{
  Vector3d result = value;

  for (int i = 0; i < 3; ++i) {
    if (!std::isfinite(result(i))) {
      result(i) = 0.0;
    }

    const double abs_limit = std::abs(limit(i));

    if (result(i) > abs_limit) {
      result(i) = abs_limit;
    } else if (result(i) < -abs_limit) {
      result(i) = -abs_limit;
    }
  }

  return result;
}

bool ScaraSimNode::isFiniteVector(const Vector3d & value) const
{
  return std::isfinite(value(0)) && std::isfinite(value(1)) && std::isfinite(value(2));
}

}  // namespace scara_ros2_sim