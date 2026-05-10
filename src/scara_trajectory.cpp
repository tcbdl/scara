// src/scara_trajectory.cpp

#include "scara_ros2_sim/scara_sim_node.hpp"

namespace scara_ros2_sim
{

TrajectoryState ScaraSimNode::cubicTrajectory(const double t) const
{
  if (t <= tm_) {
    return cubicSegmentZeroVelocity(t, tm_, q0_, qmid_);
  }

  if (t <= tf_) {
    return cubicSegmentZeroVelocity(t - tm_, tf_ - tm_, qmid_, qf_);
  }

  TrajectoryState desired;
  desired.q = qf_;
  desired.dq = Vector3d::Zero();
  desired.ddq = Vector3d::Zero();

  return desired;
}

TrajectoryState ScaraSimNode::cubicSegmentZeroVelocity(
  const double t,
  const double T,
  const Vector3d & q_start,
  const Vector3d & q_goal) const
{
  if (T <= 0.0) {
    throw std::invalid_argument("三次多项式轨迹段时间 T 必须大于 0。");
  }

  const double tc = std::clamp(t, 0.0, T);
  const Vector3d delta = q_goal - q_start;

  const double T2 = T * T;
  const double T3 = T2 * T;

  const double t2 = tc * tc;
  const double t3 = t2 * tc;

  TrajectoryState desired;

  desired.q = q_start +
    3.0 * delta * t2 / T2 -
    2.0 * delta * t3 / T3;

  desired.dq =
    6.0 * delta * tc / T2 -
    6.0 * delta * t2 / T3;

  desired.ddq =
    6.0 * delta / T2 -
    12.0 * delta * tc / T3;

  return desired;
}

}  // namespace scara_ros2_sim