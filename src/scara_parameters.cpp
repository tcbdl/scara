#include "scara_ros2_sim/scara_sim_node.hpp"

namespace scara_ros2_sim
{

void ScaraSimNode::initializeRobotParams()
{
  params_.A1 = params_.m1 * params_.r1 * params_.r1 + params_.I1;

  params_.A2 = (params_.m2 + params_.m3) * params_.l1 * params_.l1;

  params_.A3 = params_.m2 * params_.r2 * params_.r2 +
    params_.I2 +
    params_.m3 * params_.l2 * params_.l2;

  params_.A4 = params_.m2 * params_.l1 * params_.r2 +
    params_.m3 * params_.l1 * params_.l2;
}

void ScaraSimNode::loadParameters()
{
  declare_parameter<std::string>("controller_type", "computed_torque");

  declare_parameter<double>("dt", 0.001);
  declare_parameter<double>("tm", 5.0);
  declare_parameter<double>("tf", 10.0);

  declare_parameter<std::vector<double>>("q0", {0.0, 0.0, 0.0});
  declare_parameter<std::vector<double>>("qmid", {M_PI / 9.0, 2.0 * M_PI / 9.0, 0.1});
  declare_parameter<std::vector<double>>("qf", {M_PI / 6.0, M_PI / 3.0, 0.15});

  declare_parameter<std::vector<double>>("kp", {80.0, 70.0, 250.0});
  declare_parameter<std::vector<double>>("kd", {18.0, 16.0, 45.0});

  declare_parameter<std::vector<double>>("kx", {500.0, 500.0, 500.0});
  declare_parameter<std::vector<double>>("bx", {50.0, 50.0, 30.0});
  declare_parameter<std::vector<double>>("mx", {1.0, 1.0, 1.0});

  declare_parameter<std::vector<double>>("impedance_qd", {M_PI / 6.0, M_PI / 3.0, 0.15});
  declare_parameter<std::vector<double>>("external_task_force", {0.0, 0.0, 0.0});
  declare_parameter<std::vector<double>>("external_tau", {2.0, 2.0, 3.0});

  declare_parameter<double>("external_start_time", 4.0);
  declare_parameter<double>("external_end_time", 6.0);

  controller_type_ = get_parameter("controller_type").as_string();

  dt_ = get_parameter("dt").as_double();
  tm_ = get_parameter("tm").as_double();
  tf_ = get_parameter("tf").as_double();

  const std::vector<double> q0_vec = get_parameter("q0").as_double_array();
  const std::vector<double> qmid_vec = get_parameter("qmid").as_double_array();
  const std::vector<double> qf_vec = get_parameter("qf").as_double_array();

  const std::vector<double> kp_vec = get_parameter("kp").as_double_array();
  const std::vector<double> kd_vec = get_parameter("kd").as_double_array();

  const std::vector<double> kx_vec = get_parameter("kx").as_double_array();
  const std::vector<double> bx_vec = get_parameter("bx").as_double_array();
  const std::vector<double> mx_vec = get_parameter("mx").as_double_array();

  const std::vector<double> impedance_qd_vec = get_parameter("impedance_qd").as_double_array();
  const std::vector<double> external_task_force_vec =
    get_parameter("external_task_force").as_double_array();
  const std::vector<double> external_tau_vec = get_parameter("external_tau").as_double_array();

  if (
    q0_vec.size() != 3 || qmid_vec.size() != 3 || qf_vec.size() != 3 ||
    kp_vec.size() != 3 || kd_vec.size() != 3 ||
    kx_vec.size() != 3 || bx_vec.size() != 3 || mx_vec.size() != 3 ||
    impedance_qd_vec.size() != 3 ||
    external_task_force_vec.size() != 3 ||
    external_tau_vec.size() != 3)
  {
    throw std::invalid_argument("All vector parameters must have length 3.");
  }

  q0_ << q0_vec[0], q0_vec[1], q0_vec[2];
  qmid_ << qmid_vec[0], qmid_vec[1], qmid_vec[2];
  qf_ << qf_vec[0], qf_vec[1], qf_vec[2];

  kp_diag_ << kp_vec[0], kp_vec[1], kp_vec[2];
  kd_diag_ << kd_vec[0], kd_vec[1], kd_vec[2];

  kx_ = Matrix3d::Zero();
  bx_ = Matrix3d::Zero();
  mx_ = Matrix3d::Zero();

  kx_(0, 0) = kx_vec[0];
  kx_(1, 1) = kx_vec[1];
  kx_(2, 2) = kx_vec[2];

  bx_(0, 0) = bx_vec[0];
  bx_(1, 1) = bx_vec[1];
  bx_(2, 2) = bx_vec[2];

  mx_(0, 0) = mx_vec[0];
  mx_(1, 1) = mx_vec[1];
  mx_(2, 2) = mx_vec[2];

  impedance_qd_ << impedance_qd_vec[0], impedance_qd_vec[1], impedance_qd_vec[2];

  external_task_force_ <<
    external_task_force_vec[0],
    external_task_force_vec[1],
    external_task_force_vec[2];

  external_tau_value_ <<
    external_tau_vec[0],
    external_tau_vec[1],
    external_tau_vec[2];

  external_start_time_ = get_parameter("external_start_time").as_double();
  external_end_time_ = get_parameter("external_end_time").as_double();
}

void ScaraSimNode::validateParameters() const
{
  if (dt_ <= 0.0) {
    throw std::invalid_argument("dt must be positive.");
  }

  if (dt_ > 0.005) {
    throw std::invalid_argument("For explicit integration, dt should not exceed 0.005 s.");
  }

  if (!(0.0 < tm_ && tm_ < tf_)) {
    throw std::invalid_argument("Trajectory time must satisfy 0 < tm < tf.");
  }

  if (external_end_time_ < external_start_time_) {
    throw std::invalid_argument("external_end_time must be greater than external_start_time.");
  }

  if (params_.m1 <= 0.0 || params_.m2 <= 0.0 || params_.m3 <= 0.0) {
    throw std::invalid_argument("Robot masses must be positive.");
  }

  if (params_.l1 <= 0.0 || params_.l2 <= 0.0) {
    throw std::invalid_argument("Robot link lengths must be positive.");
  }

  if (
    controller_type_ != "pd" &&
    controller_type_ != "computed_torque" &&
    controller_type_ != "impedance")
  {
    throw std::invalid_argument("controller_type must be pd, computed_torque, or impedance.");
  }

  if (mx_(0, 0) <= 0.0 || mx_(1, 1) <= 0.0 || mx_(2, 2) <= 0.0) {
    throw std::invalid_argument("Impedance mass matrix diagonal values must be positive.");
  }

  if (
    kp_diag_(0) < 0.0 || kp_diag_(1) < 0.0 || kp_diag_(2) < 0.0 ||
    kd_diag_(0) < 0.0 || kd_diag_(1) < 0.0 || kd_diag_(2) < 0.0)
  {
    throw std::invalid_argument("Controller gains must be non-negative.");
  }
}

}  // namespace scara_ros2_sim