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

#include <franka_follower_controllers/safe_gravity_compensation_controller.hpp>

#include <franka_follower_controllers/safety_reflex.hpp>

#include <Eigen/Eigen>
#include <algorithm>
#include <array>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <exception>
#include <limits>
#include <string>
#include <vector>

namespace franka_follower_controllers
{

namespace
{

// Maps a YAML frame string to a libfranka Jacobian/pose-query Frame. Accepts
// "joint1".."joint7", "flange", "endeffector"/"end_effector"/"ee".
bool parseFrameName(const std::string & name, franka::Frame & out)
{
  if (name == "joint1") { out = franka::Frame::kJoint1; return true; }
  if (name == "joint2") { out = franka::Frame::kJoint2; return true; }
  if (name == "joint3") { out = franka::Frame::kJoint3; return true; }
  if (name == "joint4") { out = franka::Frame::kJoint4; return true; }
  if (name == "joint5") { out = franka::Frame::kJoint5; return true; }
  if (name == "joint6") { out = franka::Frame::kJoint6; return true; }
  if (name == "joint7") { out = franka::Frame::kJoint7; return true; }
  if (name == "flange") { out = franka::Frame::kFlange; return true; }
  if (name == "endeffector" || name == "end_effector" || name == "ee") {
    out = franka::Frame::kEndEffector;
    return true;
  }
  return false;
}

Eigen::Matrix3d skew(const Eigen::Vector3d & r)
{
  Eigen::Matrix3d s;
  s <<     0.0, -r.z(),  r.y(),
        r.z(),     0.0, -r.x(),
       -r.y(),  r.x(),     0.0;
  return s;
}

}  // namespace

controller_interface::InterfaceConfiguration
SafeGravityCompensationController::command_interface_configuration() const
{
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (int i = 1; i <= num_joints; ++i) {
    config.names.push_back(full_prefix_ + "_joint" + std::to_string(i) + "/effort");
  }
  return config;
}

controller_interface::InterfaceConfiguration
SafeGravityCompensationController::state_interface_configuration() const
{
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  // Joint position/velocity, claimed in the same (pos, vel) interleaving that
  // updateJointStates_ reads back (state_interfaces_.at(2*i), .at(2*i+1)).
  for (int i = 1; i <= num_joints; ++i) {
    config.names.push_back(full_prefix_ + "_joint" + std::to_string(i) + "/position");
    config.names.push_back(full_prefix_ + "_joint" + std::to_string(i) + "/velocity");
  }
  // Robot-model interfaces (<full_prefix>/robot_model + /robot_state) for
  // pose/Jacobian queries.
  for (const auto & name : franka_robot_model_->get_state_interface_names()) {
    config.names.push_back(name);
  }
  return config;
}

CallbackReturn SafeGravityCompensationController::on_init()
{
  try {
    auto_declare<std::string>("robot_type", "fr3");
    auto_declare<std::string>("arm_prefix", "");

    auto_declare<double>("k_joint_pos", 50.0);
    auto_declare<double>("margin_joint_pos", 0.2);
    auto_declare<std::vector<double>>(
      "joint_pos_lower", {-2.80, -1.66, -2.80, -2.97, -2.80, 0.08, -2.80});
    auto_declare<std::vector<double>>(
      "joint_pos_upper", {2.80, 1.66, 2.80, -0.17, 2.80, 3.65, 2.80});

    auto_declare<double>("k_joint_vel", 20.0);
    auto_declare<double>("margin_joint_vel", 0.5);
    auto_declare<std::vector<double>>(
      "joint_vel_limits", {2.075, 2.075, 2.075, 2.075, 2.51, 2.51, 2.51});

    auto_declare<double>("k_cartesian", 200.0);
    auto_declare<double>("margin_cartesian", 0.05);
    // Matches the YAML box (follower_controllers.yaml, cartesian_pos_lower/upper
    // under safe_gravity_compensation_controller) so the YAML-absent path
    // behaves identically to the shipped configuration.
    auto_declare<std::vector<double>>("cartesian_pos_lower", {0.1, -0.4, -0.05});
    auto_declare<std::vector<double>>("cartesian_pos_upper", {1.0, 0.4, 1.0});

    auto_declare<double>("kd_joint", 5.0);
    auto_declare<double>("kd_cartesian", 20.0);
    auto_declare<double>("k_selfcol", 200.0);
    auto_declare<double>("kd_selfcol", 20.0);
    auto_declare<double>("d_active", 0.05);

    auto_declare<std::vector<double>>("tau_safety_max", {20.0, 20.0, 20.0, 20.0, 3.0, 3.0, 3.0});
    auto_declare<double>("lpf_cutoff_hz", 100.0);
    auto_declare<double>("safety_scale", 0.0);

    // Capsules: ros2 params can't express a list of structs, so the set is a
    // string array of names plus per-name sub-parameters. Declared here (yaml
    // overrides applied by auto_declare) so their values are readable in
    // on_configure.
    const auto capsule_names =
      auto_declare<std::vector<std::string>>("capsule_names", std::vector<std::string>{});
    for (const auto & n : capsule_names) {
      auto_declare<std::string>("capsules." + n + ".frame", "");
      auto_declare<std::vector<double>>("capsules." + n + ".p_a", {0.0, 0.0, 0.0});
      auto_declare<std::vector<double>>("capsules." + n + ".p_b", {0.0, 0.0, 0.0});
      auto_declare<double>("capsules." + n + ".radius", 0.0);
    }
    auto_declare<std::vector<std::string>>("capsule_pairs_excluded", std::vector<std::string>{});
  } catch (const std::exception & e) {
    fprintf(stderr, "Exception thrown during init stage with message: %s \n", e.what());
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

CallbackReturn SafeGravityCompensationController::on_configure(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  auto logger = get_node()->get_logger();

  robot_type_ = get_node()->get_parameter("robot_type").as_string();
  arm_prefix_ = get_node()->get_parameter("arm_prefix").as_string();
  full_prefix_ = arm_prefix_.empty() ? robot_type_ : arm_prefix_ + "_" + robot_type_;

  // Robot model. Interface names must match what the hardware exports:
  // <full_prefix>/robot_model and /robot_state (e.g. "fr3/robot_model").
  // Constructed here so its interface names are available to
  // state_interface_configuration() during the configure->inactive transition.
  franka_robot_model_ = std::make_unique<franka_semantic_components::FrankaRobotModel>(
    full_prefix_ + "/robot_model", full_prefix_ + "/robot_state");

  // --- scalar gains ---
  k_joint_pos_ = get_node()->get_parameter("k_joint_pos").as_double();
  margin_joint_pos_ = get_node()->get_parameter("margin_joint_pos").as_double();
  k_joint_vel_ = get_node()->get_parameter("k_joint_vel").as_double();
  margin_joint_vel_ = get_node()->get_parameter("margin_joint_vel").as_double();
  k_cartesian_ = get_node()->get_parameter("k_cartesian").as_double();
  margin_cartesian_ = get_node()->get_parameter("margin_cartesian").as_double();
  kd_joint_ = get_node()->get_parameter("kd_joint").as_double();
  kd_cartesian_ = get_node()->get_parameter("kd_cartesian").as_double();
  k_selfcol_ = get_node()->get_parameter("k_selfcol").as_double();
  kd_selfcol_ = get_node()->get_parameter("kd_selfcol").as_double();
  d_active_ = get_node()->get_parameter("d_active").as_double();
  lpf_cutoff_hz_ = get_node()->get_parameter("lpf_cutoff_hz").as_double();
  safety_scale_.store(get_node()->get_parameter("safety_scale").as_double());

  // --- validate safety-critical scalar parameters (fail loud: undetected bad
  // values here are either undefined behavior in the 1 kHz loop -- a
  // non-positive d_active makes capsuleReflex's force_magnitude go negative,
  // and the later std::clamp(coeff, 0.0, force_magnitude) in update() is then
  // called with lo > hi -- or a silent sign inversion that turns a repelling
  // spring into an attractive one pulling the arm INTO a limit, or negative
  // damping that injects energy into a hand-guided arm) ---
  if (!(d_active_ > 0.0)) {
    RCLCPP_FATAL(logger, "d_active must be > 0 (got %f)", d_active_);
    return CallbackReturn::FAILURE;
  }
  if (k_joint_pos_ < 0.0 || k_joint_vel_ < 0.0 || k_cartesian_ < 0.0 || k_selfcol_ < 0.0) {
    RCLCPP_FATAL(logger,
                 "gains k_joint_pos/k_joint_vel/k_cartesian/k_selfcol must all be >= 0 "
                 "(got %f, %f, %f, %f)",
                 k_joint_pos_, k_joint_vel_, k_cartesian_, k_selfcol_);
    return CallbackReturn::FAILURE;
  }
  if (kd_joint_ < 0.0 || kd_cartesian_ < 0.0 || kd_selfcol_ < 0.0) {
    RCLCPP_FATAL(logger,
                 "damping kd_joint/kd_cartesian/kd_selfcol must all be >= 0 (got %f, %f, %f)",
                 kd_joint_, kd_cartesian_, kd_selfcol_);
    return CallbackReturn::FAILURE;
  }
  if (margin_joint_pos_ < 0.0 || margin_joint_vel_ < 0.0 || margin_cartesian_ < 0.0) {
    RCLCPP_FATAL(logger,
                 "margins margin_joint_pos/margin_joint_vel/margin_cartesian must all be >= 0 "
                 "(got %f, %f, %f)",
                 margin_joint_pos_, margin_joint_vel_, margin_cartesian_);
    return CallbackReturn::FAILURE;
  }
  if (!(lpf_cutoff_hz_ > 0.0)) {
    RCLCPP_FATAL(logger, "lpf_cutoff_hz must be > 0 (got %f)", lpf_cutoff_hz_);
    return CallbackReturn::FAILURE;
  }
  {
    // safety_scale is re-validated to [0, 1] by onSetParameters_ on every
    // dynamic update, but that callback is only wired up further below -- the
    // initial value declared in YAML/on_init must be checked here too, or a
    // YAML value of e.g. 5.0 slips through unchecked at startup.
    const double ss = safety_scale_.load();
    if (!std::isfinite(ss) || ss < 0.0 || ss > 1.0) {
      RCLCPP_FATAL(logger, "safety_scale must be finite in [0.0, 1.0] (got %f)", ss);
      return CallbackReturn::FAILURE;
    }
  }

  // --- 7-vectors ---
  auto load7 = [&](const std::string & pname, Vector7d & out) -> bool {
    auto v = get_node()->get_parameter(pname).as_double_array();
    if (static_cast<int>(v.size()) != num_joints) {
      RCLCPP_FATAL(logger, "%s must be size %d (got %zu)", pname.c_str(), num_joints, v.size());
      return false;
    }
    for (int i = 0; i < num_joints; ++i) {
      out(i) = v.at(i);
    }
    return true;
  };
  if (!load7("joint_pos_lower", joint_pos_lower_) ||
      !load7("joint_pos_upper", joint_pos_upper_) ||
      !load7("joint_vel_limits", joint_vel_limits_) ||
      !load7("tau_safety_max", tau_safety_max_)) {
    return CallbackReturn::FAILURE;
  }
  for (int i = 0; i < num_joints; ++i) {
    if (tau_safety_max_(i) <= 0.0) {
      RCLCPP_FATAL(logger, "tau_safety_max entries must be > 0");
      return CallbackReturn::FAILURE;
    }
    if (joint_pos_lower_(i) > joint_pos_upper_(i)) {
      RCLCPP_FATAL(logger, "joint_pos_lower[%d] (%f) must be <= joint_pos_upper[%d] (%f)",
                   i, joint_pos_lower_(i), i, joint_pos_upper_(i));
      return CallbackReturn::FAILURE;
    }
    if (!(joint_vel_limits_(i) > 0.0)) {
      RCLCPP_FATAL(logger, "joint_vel_limits[%d] must be > 0 (got %f)", i, joint_vel_limits_(i));
      return CallbackReturn::FAILURE;
    }
  }

  // --- cartesian box (size 3) ---
  auto cart_lower = get_node()->get_parameter("cartesian_pos_lower").as_double_array();
  auto cart_upper = get_node()->get_parameter("cartesian_pos_upper").as_double_array();
  if (cart_lower.size() != 3 || cart_upper.size() != 3) {
    RCLCPP_FATAL(logger, "cartesian_pos_lower/upper must be size 3 (got %zu/%zu)",
                 cart_lower.size(), cart_upper.size());
    return CallbackReturn::FAILURE;
  }
  for (int i = 0; i < 3; ++i) {
    cartesian_pos_lower_(i) = cart_lower.at(i);
    cartesian_pos_upper_(i) = cart_upper.at(i);
  }
  for (int i = 0; i < 3; ++i) {
    if (cartesian_pos_lower_(i) > cartesian_pos_upper_(i)) {
      RCLCPP_FATAL(logger, "cartesian_pos_lower[%d] (%f) must be <= cartesian_pos_upper[%d] (%f)",
                   i, cartesian_pos_lower_(i), i, cartesian_pos_upper_(i));
      return CallbackReturn::FAILURE;
    }
  }

  // --- capsules ---
  capsules_.clear();
  const auto capsule_names = get_node()->get_parameter("capsule_names").as_string_array();
  for (const auto & n : capsule_names) {
    CapsuleDef def;
    def.name = n;
    const std::string frame_str = get_node()->get_parameter("capsules." + n + ".frame").as_string();
    if (!parseFrameName(frame_str, def.frame)) {
      RCLCPP_FATAL(logger,
                   "capsule \"%s\": frame \"%s\" is not one of joint1..joint7, flange, "
                   "endeffector/ee",
                   n.c_str(), frame_str.c_str());
      return CallbackReturn::FAILURE;
    }
    auto pa = get_node()->get_parameter("capsules." + n + ".p_a").as_double_array();
    auto pb = get_node()->get_parameter("capsules." + n + ".p_b").as_double_array();
    if (pa.size() != 3 || pb.size() != 3) {
      RCLCPP_FATAL(logger, "capsule \"%s\": p_a/p_b must be size 3 (got %zu/%zu)",
                   n.c_str(), pa.size(), pb.size());
      return CallbackReturn::FAILURE;
    }
    def.p_a_local = Eigen::Vector3d(pa.at(0), pa.at(1), pa.at(2));
    def.p_b_local = Eigen::Vector3d(pb.at(0), pb.at(1), pb.at(2));
    def.radius = get_node()->get_parameter("capsules." + n + ".radius").as_double();
    if (def.radius <= 0.0) {
      RCLCPP_FATAL(logger, "capsule \"%s\": radius must be > 0 (got %f)", n.c_str(), def.radius);
      return CallbackReturn::FAILURE;
    }
    capsules_.push_back(std::move(def));
  }
  capsule_world_.assign(capsules_.size(), CapsuleWorld{});

  // Excluded pairs: parse "nameA:nameB" into an index-pair set.
  auto index_of = [&](const std::string & name, int & idx) -> bool {
    for (size_t i = 0; i < capsules_.size(); ++i) {
      if (capsules_[i].name == name) {
        idx = static_cast<int>(i);
        return true;
      }
    }
    return false;
  };
  const auto excluded_strs = get_node()->get_parameter("capsule_pairs_excluded").as_string_array();
  std::vector<std::pair<int, int>> excluded;  // normalized (min,max)
  for (const auto & s : excluded_strs) {
    const auto colon = s.find(':');
    if (colon == std::string::npos) {
      RCLCPP_FATAL(logger, "capsule_pairs_excluded entry \"%s\" must be \"nameA:nameB\"", s.c_str());
      return CallbackReturn::FAILURE;
    }
    const std::string a = s.substr(0, colon);
    const std::string b = s.substr(colon + 1);
    int ia = -1;
    int ib = -1;
    if (!index_of(a, ia) || !index_of(b, ib)) {
      RCLCPP_FATAL(logger, "capsule_pairs_excluded \"%s\" references unknown capsule name", s.c_str());
      return CallbackReturn::FAILURE;
    }
    excluded.emplace_back(std::min(ia, ib), std::max(ia, ib));
  }
  auto is_excluded = [&](int i, int j) -> bool {
    const int lo = std::min(i, j);
    const int hi = std::max(i, j);
    for (const auto & e : excluded) {
      if (e.first == lo && e.second == hi) {
        return true;
      }
    }
    return false;
  };

  // Build the active pair list (all non-excluded i<j) and prepopulate the
  // self-collision edge-trigger keys.
  capsule_pairs_.clear();
  active_constraints_.clear();
  release_cycles_.clear();
  for (size_t i = 0; i < capsules_.size(); ++i) {
    for (size_t j = i + 1; j < capsules_.size(); ++j) {
      if (is_excluded(static_cast<int>(i), static_cast<int>(j))) {
        continue;
      }
      CapsulePair p;
      p.i = static_cast<int>(i);
      p.j = static_cast<int>(j);
      p.name = "selfcol " + capsules_[i].name + ":" + capsules_[j].name;
      active_constraints_.emplace(p.name, false);
      release_cycles_.emplace(p.name, 0);
      capsule_pairs_.push_back(std::move(p));
    }
  }
  // Prepopulate the remaining edge-trigger keys so update() never inserts.
  // Joint constraint names are precomputed once here (F8) and indexed by
  // update() instead of concatenating "joint" + std::to_string(i+1) + "_pos"
  // every cycle.
  for (int i = 0; i < num_joints; ++i) {
    joint_pos_constraint_names_[i] = "joint" + std::to_string(i + 1) + "_pos";
    joint_vel_constraint_names_[i] = "joint" + std::to_string(i + 1) + "_vel";
    active_constraints_.emplace(joint_pos_constraint_names_[i], false);
    active_constraints_.emplace(joint_vel_constraint_names_[i], false);
    release_cycles_.emplace(joint_pos_constraint_names_[i], 0);
    release_cycles_.emplace(joint_vel_constraint_names_[i], 0);
  }
  active_constraints_.emplace("cart_x", false);
  active_constraints_.emplace("cart_y", false);
  active_constraints_.emplace("cart_z", false);
  release_cycles_.emplace("cart_x", 0);
  release_cycles_.emplace("cart_y", 0);
  release_cycles_.emplace("cart_z", 0);

  // Dynamic-parameter callback for safety_scale (lock-free store into an atomic).
  param_cb_handle_ = get_node()->add_on_set_parameters_callback(
    [this](const std::vector<rclcpp::Parameter> & params) {
      return onSetParameters_(params);
    });

  // Diagnostic publisher (10 Hz, cycle-gated). std_msgs::String matches the
  // package's existing publishSyncState_ precedent (no new message type).
  // Wrapped in a RealtimePublisher (W5): the 10 Hz publish is issued from the RT
  // update() via a non-blocking trylock. Reserve the message string capacity once
  // so the snprintf-built payload assign never reallocates on the RT thread.
  auto qos = rclcpp::QoS(rclcpp::KeepLast(1));
  safety_state_publisher_ =
    get_node()->create_publisher<std_msgs::msg::String>("~/safety_state", qos);
  safety_state_rt_publisher_ =
    std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::String>>(
      safety_state_publisher_);
  safety_state_rt_publisher_->msg_.data.reserve(safety_state_buf_.size());

  tau_filtered_.setZero();
  tau_safety_.setZero();

  RCLCPP_INFO(logger,
              "SafeGravityCompensationController configured: full_prefix=%s, capsules=%zu, "
              "pairs=%zu, safety_scale=%f, lpf_cutoff_hz=%f",
              full_prefix_.c_str(), capsules_.size(), capsule_pairs_.size(),
              safety_scale_.load(), lpf_cutoff_hz_);
  return CallbackReturn::SUCCESS;
}

CallbackReturn SafeGravityCompensationController::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  if (!franka_robot_model_->assign_loaned_state_interfaces(state_interfaces_)) {
    RCLCPP_FATAL(get_node()->get_logger(), "Failed to assign Franka model/state interfaces");
    return CallbackReturn::FAILURE;
  }

  tau_filtered_.setZero();
  tau_safety_.setZero();
  nan_active_ = false;
  cycle_count_ = 0;
  for (auto & kv : active_constraints_) {
    kv.second = false;
  }
  for (auto & kv : release_cycles_) {
    kv.second = 0;
  }

  RCLCPP_INFO(get_node()->get_logger(), "SafeGravityCompensationController activated");
  return CallbackReturn::SUCCESS;
}

CallbackReturn SafeGravityCompensationController::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  franka_robot_model_->release_interfaces();
  return CallbackReturn::SUCCESS;
}

void SafeGravityCompensationController::updateJointStates_()
{
  for (int i = 0; i < num_joints; ++i) {
    const auto & position_interface = state_interfaces_.at(2 * i);
    const auto & velocity_interface = state_interfaces_.at(2 * i + 1);
    assert(position_interface.get_interface_name() == "position");
    assert(velocity_interface.get_interface_name() == "velocity");
    q_(i) = position_interface.get_value();
    dq_(i) = velocity_interface.get_value();
  }
}

void SafeGravityCompensationController::setConstraint_(const std::string & name, bool active)
{
  // `name` is a key prepopulated (in both maps) in on_configure, so operator[]
  // never allocates.
  bool & prev = active_constraints_[name];
  int & inactive_cycles = release_cycles_[name];
  if (active) {
    inactive_cycles = 0;
    if (!prev) {
      prev = true;
      RCLCPP_INFO(get_node()->get_logger(), "Safety constraint active: %s", name.c_str());
    }
    return;
  }
  if (!prev) {
    return;
  }
  // Release-side hysteresis (F3): only deactivate (and log) once the
  // constraint has been continuously inactive for kConstraintReleaseCycles.
  // Hand-guiding deliberately parks the arm near limits, so noise around the
  // strict `> -margin` edge must not toggle the constraint -- and log a line
  // -- every cycle from the RT thread. The activate side above stays
  // immediate; only the release side is debounced.
  ++inactive_cycles;
  if (inactive_cycles >= kConstraintReleaseCycles) {
    prev = false;
    inactive_cycles = 0;
    RCLCPP_INFO(get_node()->get_logger(), "Safety constraint released: %s", name.c_str());
  }
}

auto SafeGravityCompensationController::pointJacobianLinear_(
  const Matrix6x7d & J,
  const Eigen::Vector3d & origin,
  const Eigen::Vector3d & world_point) const -> Matrix3x7d
{
  // v_p = v_f + omega x r, with r = world_point - origin. As a linear map of
  // qdot: (omega x r) = -skew(r) * omega, so J_p = J_v - skew(r) * J_w.
  const Eigen::Vector3d r = world_point - origin;
  return J.topRows<3>() - skew(r) * J.bottomRows<3>();
}

rcl_interfaces::msg::SetParametersResult
SafeGravityCompensationController::onSetParameters_(
  const std::vector<rclcpp::Parameter> & parameters)
{
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;
  for (const auto & p : parameters) {
    if (p.get_name() == "safety_scale") {
      const double v = p.as_double();
      if (!std::isfinite(v) || v < 0.0 || v > 1.0) {
        result.successful = false;
        result.reason = "safety_scale must be finite in [0.0, 1.0]";
        return result;
      }
      safety_scale_.store(v);
    }
  }
  return result;
}

controller_interface::return_type SafeGravityCompensationController::update(
  const rclcpp::Time & /*time*/,
  const rclcpp::Duration & period)
{
  namespace sr = franka_follower_controllers::safety_reflex;

  updateJointStates_();
  tau_safety_.setZero();

  double min_gap = std::numeric_limits<double>::infinity();

  // Caps (spring + damping) to spring-saturation parity (F5, spec R2 "damping
  // force is capped by the same saturation as the spring"): the magnitude may
  // not exceed the spring's own saturation bound k*2*margin, and damping can
  // never flip the total to the opposite (attractive) side of the spring's
  // push direction. `spring` is the signed, already-saturated output of
  // repellingForce1D; its sign IS the push direction. Mirrors the
  // coefficient-clamp the capsule path below already applies in its own
  // (magnitude, explicit normal) representation.
  auto capDamped = [](double spring, double damping, double margin, double k) -> double {
    const double sat = std::abs(k * 2.0 * margin);
    return (spring >= 0.0) ? std::clamp(spring + damping, 0.0, sat)
                           : std::clamp(spring + damping, -sat, 0.0);
  };

  // ---------------------------------------------------------------------------
  // (a) Joint-position limits: saturated spring per joint + gated joint damping.
  // ---------------------------------------------------------------------------
  for (int i = 0; i < num_joints; ++i) {
    const double spring = sr::repellingForce1D(
      q_(i), joint_pos_lower_(i), joint_pos_upper_(i), margin_joint_pos_, k_joint_pos_);
    const bool active =
      sr::reflexActive(q_(i), joint_pos_lower_(i), joint_pos_upper_(i), margin_joint_pos_);
    const double damping = active ? -kd_joint_ * dq_(i) : 0.0;
    tau_safety_(i) += capDamped(spring, damping, margin_joint_pos_, k_joint_pos_);
    setConstraint_(joint_pos_constraint_names_[i], active);
  }

  // ---------------------------------------------------------------------------
  // (b) Joint-velocity limits: velocity-dependent reflex (no extra damping).
  // ---------------------------------------------------------------------------
  for (int i = 0; i < num_joints; ++i) {
    tau_safety_(i) +=
      sr::velocityReflex1D(dq_(i), joint_vel_limits_(i), margin_joint_vel_, k_joint_vel_);
    const bool active =
      sr::reflexActive(dq_(i), -joint_vel_limits_(i), joint_vel_limits_(i), margin_joint_vel_);
    setConstraint_(joint_vel_constraint_names_[i], active);
  }

  // ---------------------------------------------------------------------------
  // (c) Cartesian workspace box on the end-effector.
  // ---------------------------------------------------------------------------
  {
    const std::array<double, 16> ee_pose = franka_robot_model_->getPoseMatrix(
      franka::Frame::kEndEffector);
    Eigen::Map<const Eigen::Matrix4d> O_T_EE(ee_pose.data());
    const Eigen::Vector3d p = O_T_EE.block<3, 1>(0, 3);

    const std::array<double, 42> jac = franka_robot_model_->getZeroJacobian(
      franka::Frame::kEndEffector);
    Eigen::Map<const Matrix6x7d> J_ee(jac.data());
    const Eigen::Vector3d v = J_ee.topRows<3>() * dq_;  // translational EE velocity

    Eigen::Vector3d F = Eigen::Vector3d::Zero();
    const char * axis_names[3] = {"cart_x", "cart_y", "cart_z"};
    for (int a = 0; a < 3; ++a) {
      const double spring = sr::repellingForce1D(
        p(a), cartesian_pos_lower_(a), cartesian_pos_upper_(a), margin_cartesian_, k_cartesian_);
      const bool active =
        sr::reflexActive(p(a), cartesian_pos_lower_(a), cartesian_pos_upper_(a), margin_cartesian_);
      const double damping = active ? -kd_cartesian_ * v(a) : 0.0;
      F(a) = capDamped(spring, damping, margin_cartesian_, k_cartesian_);
      setConstraint_(axis_names[a], active);
    }
    tau_safety_ += J_ee.topRows<3>().transpose() * F;
  }

  // ---------------------------------------------------------------------------
  // (d) Self-collision between capsules.
  // ---------------------------------------------------------------------------
  if (!capsule_pairs_.empty()) {
    // Refresh every capsule's world endpoints, frame origin and base Jacobian
    // once per cycle (cached; reused across pairs).
    for (size_t c = 0; c < capsules_.size(); ++c) {
      const CapsuleDef & def = capsules_[c];
      CapsuleWorld & cw = capsule_world_[c];
      const std::array<double, 16> pose = franka_robot_model_->getPoseMatrix(def.frame);
      Eigen::Map<const Eigen::Matrix4d> O_T_f(pose.data());
      const Eigen::Matrix3d R = O_T_f.block<3, 3>(0, 0);
      const Eigen::Vector3d t = O_T_f.block<3, 1>(0, 3);
      cw.origin = t;
      cw.a0 = R * def.p_a_local + t;
      cw.a1 = R * def.p_b_local + t;
      const std::array<double, 42> jac = franka_robot_model_->getZeroJacobian(def.frame);
      cw.J = Eigen::Map<const Matrix6x7d>(jac.data());
    }

    for (const auto & pair : capsule_pairs_) {
      const CapsuleWorld & ca = capsule_world_[pair.i];
      const CapsuleWorld & cb = capsule_world_[pair.j];
      const double r_a = capsules_[pair.i].radius;
      const double r_b = capsules_[pair.j].radius;

      const sr::CapsuleReflexResult res = sr::capsuleReflex(
        ca.a0, ca.a1, r_a, cb.a0, cb.a1, r_b, d_active_, k_selfcol_);

      if (res.gap < min_gap) {
        min_gap = res.gap;
      }
      if (!res.active) {
        setConstraint_(pair.name, false);
        continue;
      }
      setConstraint_(pair.name, true);

      const Matrix3x7d Jpa = pointJacobianLinear_(ca.J, ca.origin, res.point_a);
      const Matrix3x7d Jpb = pointJacobianLinear_(cb.J, cb.origin, res.point_b);

      // Spring force plus normal damping both act along `normal`, so F reduces
      // to a scalar coefficient on the normal. Clamp that coefficient to
      // [0, force_magnitude]: >= 0 forbids attraction, <= saturation cap keeps
      // damping from dominating past the spring's saturation.
      const Eigen::Vector3d v_rel = Jpa * dq_ - Jpb * dq_;
      const double v_n = res.normal.dot(v_rel);
      double coeff = res.force_magnitude - kd_selfcol_ * v_n;
      coeff = std::clamp(coeff, 0.0, res.force_magnitude);
      const Eigen::Vector3d F = coeff * res.normal;

      // +F at point_a, -F at point_b, mapped through the point Jacobians.
      tau_safety_ += Jpa.transpose() * F;
      tau_safety_ += Jpb.transpose() * (-F);
    }
  }

  // ---------------------------------------------------------------------------
  // (3) scale, (4) clamp, (6) NaN guard, (5) LPF, (7) write.
  // ---------------------------------------------------------------------------
  tau_safety_ *= safety_scale_.load();

  for (int i = 0; i < num_joints; ++i) {
    tau_safety_(i) = std::clamp(tau_safety_(i), -tau_safety_max_(i), tau_safety_max_(i));
  }

  // NaN/inf guard BEFORE the LPF so a non-finite input never corrupts the
  // retained filter state: command zeros this cycle, edge-triggered error, leave
  // tau_filtered_ untouched.
  if (!tau_safety_.allFinite()) {
    if (!nan_active_) {
      nan_active_ = true;
      RCLCPP_ERROR(get_node()->get_logger(),
                   "Non-finite safety torque computed; commanding zero torque");
    }
    for (int i = 0; i < num_joints; ++i) {
      command_interfaces_[i].set_value(0.0);
    }
    return controller_interface::return_type::OK;
  }
  nan_active_ = false;

  // First-order low-pass (libfranka lowpassFilter form) against the controller's
  // own retained state, so away from every margin the command decays to exactly 0.
  double max_abs_tau = 0.0;
  if (lpf_cutoff_hz_ > 0.0 && lpf_cutoff_hz_ < 1000.0) {
    const double dt = period.seconds() > 0.0 ? period.seconds() : 1e-3;
    const double gain = dt / (dt + 1.0 / (2.0 * M_PI * lpf_cutoff_hz_));
    tau_filtered_ = gain * tau_safety_ + (1.0 - gain) * tau_filtered_;
  } else {
    tau_filtered_ = tau_safety_;
  }

  for (int i = 0; i < num_joints; ++i) {
    command_interfaces_[i].set_value(tau_filtered_(i));
    max_abs_tau = std::max(max_abs_tau, std::abs(tau_filtered_(i)));
  }

  // Low-rate diagnostic publish (10 Hz at 1 kHz control).
  if ((++cycle_count_ % 100) == 0) {
    publishSafetyState_(min_gap, max_abs_tau);
  }

  return controller_interface::return_type::OK;
}

void SafeGravityCompensationController::publishSafetyState_(double min_gap, double max_abs_tau)
{
  // W5: RT-safe. Non-blocking trylock (skip this 10 Hz sample if contended) and
  // format into the preallocated char buffer via snprintf -- no std::string /
  // std::to_string heap allocation on the RT thread (the previous path did both).
  if (!safety_state_rt_publisher_ || !safety_state_rt_publisher_->trylock()) {
    return;
  }
  char * buf = safety_state_buf_.data();
  const int cap = static_cast<int>(safety_state_buf_.size());
  int n = std::snprintf(buf, cap, "active=[");
  bool first = true;
  for (const auto & kv : active_constraints_) {
    if (!kv.second) {
      continue;
    }
    if (n < 0 || n >= cap) {
      break;
    }
    n += std::snprintf(buf + n, cap - n, "%s%s", first ? "" : ",", kv.first.c_str());
    first = false;
  }
  if (n >= 0 && n < cap) {
    std::snprintf(buf + n, cap - n, "] min_gap=%f max_tau=%f safety_scale=%f",
                  min_gap, max_abs_tau, safety_scale_.load());
  }
  // assign() reuses the capacity reserved in on_configure (no reallocation).
  safety_state_rt_publisher_->msg_.data.assign(buf);
  safety_state_rt_publisher_->unlockAndPublish();
}

}  // namespace franka_follower_controllers

#include "pluginlib/class_list_macros.hpp"
// NOLINTNEXTLINE
PLUGINLIB_EXPORT_CLASS(franka_follower_controllers::SafeGravityCompensationController,
                       controller_interface::ControllerInterface)
