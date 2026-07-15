// Copyright (c) 2026 Franka Robotics GmbH
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <franka_follower_controllers/cartesian_impedance_controller.hpp>

#include <Eigen/Eigen>
#include <franka/model.h>   // franka::Frame (kEndEffector) for the Jacobian / pose query
#include <array>
#include <cassert>
#include <cmath>
#include <exception>
#include <string>

namespace franka_follower_controllers
{

controller_interface::InterfaceConfiguration
CartesianImpedanceController::command_interface_configuration() const
{
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (int i = 1; i <= num_joints; ++i) {
    config.names.push_back(namespace_prefix_ + arm_id_ + "_joint" + std::to_string(i) + "/effort");
  }
  return config;
}

controller_interface::InterfaceConfiguration
CartesianImpedanceController::state_interface_configuration() const
{
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (int i = 1; i <= num_joints; ++i) {
    config.names.push_back(namespace_prefix_ + arm_id_ + "_joint" + std::to_string(i) +
                           "/position");
    config.names.push_back(namespace_prefix_ + arm_id_ + "_joint" + std::to_string(i) +
                           "/velocity");
  }
  // Claim the robot-model interfaces (<prefix><arm_id>/robot_model + /robot_state)
  // so we can read O_T_EE (current EE pose), the base-frame Jacobian and the
  // Coriolis force vector in update().
  for (const auto & name : franka_robot_model_->get_state_interface_names()) {
    config.names.push_back(name);
  }
  return config;
}

controller_interface::return_type CartesianImpedanceController::update(
  const rclcpp::Time & time,
  const rclcpp::Duration & /*period*/)
{
  updateJointStates_();

  // Current EE pose from the franka model (O_T_EE), base-frame Jacobian.
  Eigen::Vector3d p_cur;
  Eigen::Quaterniond q_cur;
  if (!readCurrentPose_(p_cur, q_cur)) {
    // Model not ready yet (first cycles). Hold with zero commanded torque
    // (libfranka still applies gravity compensation, so the arm stays put).
    for (int i = 0; i < num_joints; ++i) {
      command_interfaces_[i].set_value(0.0);
    }
    return controller_interface::return_type::OK;
  }

  // Seed the interpolated active setpoint to the CURRENT measured pose on the
  // first valid cycle so the controller holds in place (no jump) until a target
  // arrives.
  if (!setpoint_initialized_) {
    p_active_ = p_cur;
    q_active_ = q_cur;
    // Seed the null-space reference to the CURRENT measured posture (standard
    // franka Cartesian-impedance behaviour, == the joint follower's
    // sync_after_activation). The configured q_ref is the canonical home, but
    // gravity-comp leaves the arm at an arbitrary posture; using the fixed home
    // here makes (q_ref - q) large at activation, so the null-space term yanks
    // the arm toward home and trips a power_limit_violation reflex before any
    // target arrives. Holding the activation posture instead => tau_ns ~= 0 at
    // handoff, jolt-free regardless of where the arm starts.
    q_ref_ = q_;
    setpoint_initialized_ = true;
  }

  // Read the latest target once per cycle (C4/W6: RT-safe lock-free double
  // buffer; the target mutex is gone from the RT path).
  const TargetPose * tgt = target_buffer_.readFromRT();
  const bool have_target = (tgt != nullptr) && tgt->have;
  Eigen::Vector3d p_tgt = p_active_;
  Eigen::Quaterniond q_tgt = q_active_;
  if (have_target) {
    p_tgt = Eigen::Vector3d(tgt->px, tgt->py, tgt->pz);
    q_tgt = Eigen::Quaterniond(tgt->qw, tgt->qx, tgt->qy, tgt->qz);
  }

  // Watchdog: once we have started receiving targets, a stale stream is a fault.
  // RT-safe fault (C1) instead of the old RCLCPP_FATAL + rclcpp::shutdown() (which
  // blocked and killed the node from the RT thread): latch, freeze the active
  // setpoint (hold the last commanded pose) and publish a non-FOLLOWING token.
  // Before the first target we simply HOLD at the activation pose.
  if (!fault_latched_ && have_target) {
    const double age = (time - tgt->stamp).seconds();
    if (age > watchdog_timeout_) {
      fault_latched_ = true;
      RCLCPP_ERROR(get_node()->get_logger(),
                   "Target watchdog fault: no valid target pose for %.3f s (> %.3f s watchdog); "
                   "holding pose; deactivate/reactivate to recover",
                   age, watchdog_timeout_);
    }
  }

  if (fault_latched_) {
    // Freeze the active setpoint (do not advance toward the target) and hold.
    publishSyncState_("FAULT_HOLD");
  } else if (have_target) {
    publishSyncState_("FOLLOWING");
    // Advance the interpolated setpoint one 1 kHz step toward the latest target.
    advanceSetpoint_(1e-3, have_target, p_tgt, q_tgt);
  } else {
    publishSyncState_("HOLDING");
  }

  // Coriolis/centrifugal feedforward (libfranka adds gravity but not these).
  std::array<double, 7> coriolis_array = franka_robot_model_->getCoriolisForceVector();
  Vector7d coriolis(coriolis_array.data());

  // Base-frame EE Jacobian (6x7, libfranka column-major -> Eigen column-major Map).
  std::array<double, 42> jac_array =
    franka_robot_model_->getZeroJacobian(franka::Frame::kEndEffector);
  Eigen::Map<const Eigen::Matrix<double, 6, 7>> J(jac_array.data());

  Vector7d tau_d = computeTorque_(p_cur, q_cur, J, coriolis);

  for (int i = 0; i < num_joints; ++i) {
    command_interfaces_[i].set_value(tau_d(i));
  }
  return controller_interface::return_type::OK;
}

// First-order (exponential) setpoint filter. Each 1 kHz cycle the active
// setpoint moves a fixed fraction alpha of the remaining distance toward the
// latest received target, with alpha = 1 - exp(-dt/tau). This is the key
// DROID-faithful behavior the ZOH joint follower lacks: it turns the ~15 Hz
// pose stream into a smooth 1 kHz reference (≡ polymetis internal
// interpolation) without ever overshooting the target (the filter is a
// contraction, so it is unconditionally stable regardless of arrival jitter or
// dropped messages). tau ~ the inter-arrival period (1/15 s) so the setpoint
// essentially reaches each target by the time the next one arrives. Orientation
// uses slerp by the same fraction.
void CartesianImpedanceController::advanceSetpoint_(
  double dt, bool have, const Eigen::Vector3d & p_tgt, const Eigen::Quaterniond & q_tgt)
{
  if (!have) {
    return;  // hold the (activation) setpoint until the first target arrives
  }

  const double tau = std::max(interp_time_constant_, dt);  // guard tau >= dt
  const double alpha = 1.0 - std::exp(-dt / tau);          // in (0, 1]

  p_active_ += alpha * (p_tgt - p_active_);

  // Shortest-path slerp; Eigen::slerp handles the double-cover internally.
  q_active_ = q_active_.slerp(alpha, q_tgt);
  q_active_.normalize();
}

auto CartesianImpedanceController::computeTorque_(
  const Eigen::Vector3d & p_cur,
  const Eigen::Quaterniond & q_cur,
  const Eigen::Matrix<double, 6, 7> & J,
  const Vector7d & coriolis) -> Vector7d
{
  // Velocity low-pass (same form/coefficient as the joint follower) before it
  // feeds the Cartesian damping term.
  dq_filtered_ = (1 - k_alpha_) * dq_filtered_ + k_alpha_ * dq_;

  // --- Cartesian error (6) in the base frame -------------------------------
  Vector6d x_err;
  x_err.head(3) = p_active_ - p_cur;

  // Orientation error = axis-angle of q_active * q_cur^{-1} (a base-frame
  // rotation, left-multiplication). Normalize and resolve the quaternion
  // double-cover (force the scalar part non-negative) so we always take the
  // shortest rotation.
  Eigen::Quaterniond q_err = q_active_ * q_cur.inverse();
  q_err.normalize();
  if (q_err.w() < 0.0) {
    q_err.coeffs() = -q_err.coeffs();
  }
  Eigen::AngleAxisd aa(q_err);
  x_err.tail(3) = aa.angle() * aa.axis();

  // --- Cartesian (task-space) impedance ------------------------------------
  // ẋ = J dq_filtered (base-frame twist); tau_task = Jᵀ (Kx·x_err − Kxd·ẋ).
  Vector6d xdot = J * dq_filtered_;
  Vector6d wrench = cartesian_stiffness_.cwiseProduct(x_err) -
                    cartesian_damping_.cwiseProduct(xdot);
  Vector7d tau_task = J.transpose() * wrench;

  // --- Joint null-space term -----------------------------------------------
  // Project a joint-space PD toward q_ref into the Jacobian null-space so it
  // pulls the posture toward q_ref without disturbing the Cartesian task:
  //   tau_ns = (I − Jᵀ (Jᵀ)^pinv) (Kq·(q_ref − q) − Kqd·dq_filtered)
  // (Jᵀ)^pinv is the damped pseudo-inverse of Jᵀ:
  //   pinv(Jᵀ) = (J Jᵀ + λ²I)^{-1} J            (6x7)
  Eigen::Matrix<double, 6, 6> JJt =
    J * J.transpose() +
    nullspace_pinv_damping_ * nullspace_pinv_damping_ * Eigen::Matrix<double, 6, 6>::Identity();
  Eigen::Matrix<double, 6, 7> jacobian_transpose_pinv = JJt.ldlt().solve(J);
  Eigen::Matrix<double, 7, 7> nullspace_projector =
    Eigen::Matrix<double, 7, 7>::Identity() - J.transpose() * jacobian_transpose_pinv;
  Vector7d tau_ns = nullspace_projector *
                    (k_gains_.cwiseProduct(q_ref_ - q_) - d_gains_.cwiseProduct(dq_filtered_));

  Vector7d tau_d = tau_task + tau_ns + coriolis;

  // Commanded-torque low-pass (first-order, libfranka lowpassFilter form),
  // identical to the joint follower: replicates the 100 Hz torque LPF
  // DROID/polymetis got from robot->control(..., cutoff). Disabled when
  // cutoff >= controller rate (>= 1000 Hz).
  if (torque_lpf_cutoff_hz_ > 0.0 && torque_lpf_cutoff_hz_ < 1000.0) {
    const double dt = 1e-3;  // 1 kHz controller period
    const double gain = dt / (dt + 1.0 / (2.0 * M_PI * torque_lpf_cutoff_hz_));
    tau_filtered_ = gain * tau_d + (1.0 - gain) * tau_filtered_;
    return tau_filtered_;
  }
  return tau_d;
}

void CartesianImpedanceController::poseCallback_(const geometry_msgs::msg::PoseStamped & msg)
{
  const auto & p = msg.pose.position;
  const auto & o = msg.pose.orientation;

  // Guard against NaN/Inf targets: ignore + hold (do not update the target).
  const double vals[7] = {p.x, p.y, p.z, o.x, o.y, o.z, o.w};
  for (double v : vals) {
    if (!std::isfinite(v)) {
      RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,
                           "Received non-finite target pose; ignoring.");
      return;
    }
  }

  Eigen::Quaterniond q(o.w, o.x, o.y, o.z);  // Eigen ctor order is (w, x, y, z)
  const double norm = q.norm();
  if (norm < 1e-6) {
    RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,
                         "Received degenerate (zero-norm) target quaternion; ignoring.");
    return;
  }
  q.normalize();

  TargetPose target;
  target.px = p.x;
  target.py = p.y;
  target.pz = p.z;
  target.qw = q.w();
  target.qx = q.x();
  target.qy = q.y();
  target.qz = q.z();
  // Watchdog uses controller-clock arrival time (the stream may not stamp
  // headers); matches the "time since last received" check the joint follower
  // applies in addition to the message-stamp check.
  target.stamp = get_node()->now();
  target.have = true;
  target_buffer_.writeFromNonRT(target);
}

CallbackReturn CartesianImpedanceController::on_init()
{
  try {
    auto_declare<std::string>("arm_id", "");
    auto_declare<std::string>("target_pose_topic_name", "policy/target_pose");
    auto_declare<double>("k_alpha", 0.99);
    auto_declare<double>("torque_lpf_cutoff_hz", 100.0);
    auto_declare<double>("watchdog_timeout", 0.5);
    auto_declare<double>("interp_time_constant", 0.067);
    auto_declare<double>("nullspace_pinv_damping", 0.2);
    // DROID HybridJointImpedanceControl task-space gains (default_Kx / default_Kxd).
    auto_declare<std::vector<double>>("cartesian_stiffness", {400.0, 400.0, 400.0, 15.0, 15.0, 15.0});
    auto_declare<std::vector<double>>("cartesian_damping", {37.0, 37.0, 37.0, 2.0, 2.0, 2.0});
    // Joint null-space Kq/Kqd (reuse the joint follower defaults).
    auto_declare<std::vector<double>>("k_gains", {40.0, 30.0, 50.0, 25.0, 35.0, 25.0, 10.0});
    auto_declare<std::vector<double>>("d_gains", {4.0, 6.0, 5.0, 5.0, 3.0, 2.0, 1.0});
    // Null-space reference posture (default = follower.launch.py RESET_POSITION).
    auto_declare<std::vector<double>>(
      "q_ref",
      {0.0, -0.785398163, 0.0, -2.35619449, 0.0, 1.57079632, 0.785398163});
  } catch (const std::exception & e) {
    fprintf(stderr, "Exception thrown during init stage with message: %s \n", e.what());
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

CallbackReturn CartesianImpedanceController::on_configure(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  arm_id_ = get_node()->get_parameter("arm_id").as_string();
  namespace_prefix_ = get_node()->get_namespace();
  if (namespace_prefix_ == "/" || namespace_prefix_.empty()) {
    namespace_prefix_.clear();
  } else {
    // Remove leading slash and add trailing underscore (matches joint follower).
    namespace_prefix_ = namespace_prefix_.substr(1) + "_";
  }

  // Robot model for O_T_EE / Jacobian / Coriolis. Interface names must match
  // what the hardware exports: <namespace_prefix><arm_id>/robot_model and
  // /robot_state (e.g. "fr3_fr3/robot_model"). Constructed here so its interface
  // names are available to state_interface_configuration() during the
  // configure->inactive transition.
  franka_robot_model_ = std::make_unique<franka_semantic_components::FrankaRobotModel>(
    namespace_prefix_ + arm_id_ + "/robot_model",
    namespace_prefix_ + arm_id_ + "/robot_state");

  target_pose_topic_name_ = get_node()->get_parameter("target_pose_topic_name").as_string();

  auto cart_k = get_node()->get_parameter("cartesian_stiffness").as_double_array();
  auto cart_d = get_node()->get_parameter("cartesian_damping").as_double_array();
  auto k_gains = get_node()->get_parameter("k_gains").as_double_array();
  auto d_gains = get_node()->get_parameter("d_gains").as_double_array();
  auto q_ref = get_node()->get_parameter("q_ref").as_double_array();

  if (!validateGains_(cart_k, "cartesian_stiffness", 6) ||
      !validateGains_(cart_d, "cartesian_damping", 6) ||
      !validateGains_(k_gains, "k_gains", num_joints) ||
      !validateGains_(d_gains, "d_gains", num_joints) ||
      !validateGains_(q_ref, "q_ref", num_joints)) {
    return CallbackReturn::FAILURE;
  }
  for (int i = 0; i < 6; ++i) {
    cartesian_stiffness_(i) = cart_k.at(i);
    cartesian_damping_(i) = cart_d.at(i);
  }
  for (int i = 0; i < num_joints; ++i) {
    k_gains_(i) = k_gains.at(i);
    d_gains_(i) = d_gains.at(i);
    q_ref_(i) = q_ref.at(i);
  }

  k_alpha_ = get_node()->get_parameter("k_alpha").as_double();
  if (k_alpha_ < 0.0 || k_alpha_ > 1.0) {
    RCLCPP_FATAL(get_node()->get_logger(), "k_alpha should be in the range [0, 1]");
    return CallbackReturn::FAILURE;
  }
  torque_lpf_cutoff_hz_ = get_node()->get_parameter("torque_lpf_cutoff_hz").as_double();
  watchdog_timeout_ = get_node()->get_parameter("watchdog_timeout").as_double();
  interp_time_constant_ = get_node()->get_parameter("interp_time_constant").as_double();
  nullspace_pinv_damping_ = get_node()->get_parameter("nullspace_pinv_damping").as_double();

  RCLCPP_INFO(get_node()->get_logger(),
              "CartesianImpedanceController: arm_id=%s, target_pose_topic=%s, "
              "k_alpha=%.3f, torque_lpf_cutoff_hz=%.1f, watchdog=%.3f s, interp_tau=%.4f s",
              arm_id_.c_str(), target_pose_topic_name_.c_str(), k_alpha_,
              torque_lpf_cutoff_hz_, watchdog_timeout_, interp_time_constant_);

  dq_filtered_.setZero();
  tau_filtered_.setZero();

  // RT-correct QoS for the streaming target: BEST_EFFORT + KEEP_LAST(1) +
  // VOLATILE (SensorDataQoS), identical to the joint follower's target QoS and
  // to the franka-policy publisher (interface contract).
  auto target_qos = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort().durability_volatile();
  target_pose_subscriber_ = get_node()->create_subscription<geometry_msgs::msg::PoseStamped>(
    target_pose_topic_name_, target_qos,
    [this](const geometry_msgs::msg::PoseStamped & msg) {poseCallback_(msg);});

  auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local();
  state_publisher_ = get_node()->create_publisher<std_msgs::msg::String>("~/state", qos);
  // Wrap in a RealtimePublisher (W5): update() publishes state transitions via a
  // non-blocking trylock so the RT thread never blocks in the DDS publish path.
  state_rt_publisher_ =
    std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::String>>(state_publisher_);
  if (state_rt_publisher_->trylock()) {
    state_rt_publisher_->msg_.data = current_state_;
    state_rt_publisher_->unlockAndPublish();
  }

  return CallbackReturn::SUCCESS;
}

CallbackReturn CartesianImpedanceController::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  dq_filtered_.setZero();
  tau_filtered_.setZero();
  setpoint_initialized_ = false;   // re-seed the active setpoint from the live pose
  fault_latched_ = false;          // clear any latched watchdog fault on (re)activation
  // Drop any target received before this activation so we hold the fresh
  // activation pose until a new target arrives (have = false).
  target_buffer_.writeFromNonRT(TargetPose{});

  if (!franka_robot_model_->assign_loaned_state_interfaces(state_interfaces_)) {
    RCLCPP_FATAL(get_node()->get_logger(), "Failed to assign Franka model/state interfaces");
    return CallbackReturn::FAILURE;
  }

  publishSyncState_("HOLDING");
  return CallbackReturn::SUCCESS;
}

CallbackReturn CartesianImpedanceController::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  franka_robot_model_->release_interfaces();
  publishSyncState_("INACTIVE");
  return CallbackReturn::SUCCESS;
}

bool CartesianImpedanceController::readCurrentPose_(
  Eigen::Vector3d & p_cur, Eigen::Quaterniond & q_cur)
{
  // O_T_EE: 4x4 homogeneous transform, libfranka column-major.
  std::array<double, 16> pose_array = franka_robot_model_->getPoseMatrix(franka::Frame::kEndEffector);
  Eigen::Map<const Eigen::Matrix<double, 4, 4>> T(pose_array.data());

  // The model returns all-zeros until the first robot state is latched; reject
  // that (a zero rotation block is not a valid pose).
  Eigen::Matrix3d R = T.topLeftCorner<3, 3>();
  if (R.isZero(1e-9)) {
    return false;
  }
  p_cur = T.topRightCorner<3, 1>();
  q_cur = Eigen::Quaterniond(R);
  q_cur.normalize();
  return true;
}

bool CartesianImpedanceController::validateGains_(
  const std::vector<double> & gains, const std::string & name, std::size_t expected)
{
  if (gains.size() != expected) {
    RCLCPP_FATAL(get_node()->get_logger(), "%s should be of size %zu but is of size %zu",
                 name.c_str(), expected, gains.size());
    return false;
  }
  return true;
}

void CartesianImpedanceController::updateJointStates_()
{
  for (auto i = 0; i < num_joints; ++i) {
    const auto & position_interface = state_interfaces_.at(2 * i);
    const auto & velocity_interface = state_interfaces_.at(2 * i + 1);
    assert(position_interface.get_interface_name() == "position");
    assert(velocity_interface.get_interface_name() == "velocity");
    q_(i) = position_interface.get_value();
    dq_(i) = velocity_interface.get_value();
  }
}

void CartesianImpedanceController::publishSyncState_(const std::string & state)
{
  if (state == current_state_) {
    return;
  }
  // RT-safe (W5): non-blocking trylock. If contended this cycle, leave
  // current_state_ unchanged so the next cycle re-attempts the transition.
  if (!state_rt_publisher_ || !state_rt_publisher_->trylock()) {
    return;
  }
  state_rt_publisher_->msg_.data = state;
  state_rt_publisher_->unlockAndPublish();
  current_state_ = state;
  RCLCPP_INFO(get_node()->get_logger(), "Sync state: %s", state.c_str());
}

}  // namespace franka_follower_controllers
#include "pluginlib/class_list_macros.hpp"
// NOLINTNEXTLINE
PLUGINLIB_EXPORT_CLASS(franka_follower_controllers::CartesianImpedanceController,
                       controller_interface::ControllerInterface)
