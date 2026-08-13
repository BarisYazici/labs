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

#include <franka_follower_controllers/joint_follower_controller.hpp>

#include <Eigen/Eigen>
#include <franka/model.h>   // franka::Frame (kEndEffector) for the Jacobian query
#include <franka/robot_state.h>
#include <realtime_tools/realtime_buffer.hpp>
#include <algorithm>        // std::clamp (torque clamp)
#include <array>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <exception>
#include <memory>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

namespace franka_follower_controllers
{

namespace
{

template <class To, class From>
std::enable_if_t<sizeof(To) == sizeof(From) && std::is_trivially_copyable<From>::value &&
                   std::is_trivially_copyable<To>::value,
                 To>
bitCast(const From & src) noexcept
{
  To dst;
  std::memcpy(&dst, &src, sizeof(To));
  return dst;
}

// Index -> libfranka query frame. collision_avoidance.hpp is deliberately
// libfranka-free (so its math unit-tests against Eigen alone), so the capsule
// tables carry an integer frame index and THIS table is the only place the enum
// is bound. Written out rather than static_cast'ing franka::Frame so a future
// reordering of the enum cannot silently re-point every capsule.
constexpr std::array<franka::Frame, collision_avoidance::kNumFrames> kFrameByIndex = {
  franka::Frame::kJoint1, franka::Frame::kJoint2, franka::Frame::kJoint3,
  franka::Frame::kJoint4, franka::Frame::kJoint5, franka::Frame::kJoint6,
  franka::Frame::kJoint7, franka::Frame::kFlange, franka::Frame::kEndEffector,
  franka::Frame::kStiffness};

// Maps a YAML capsule frame string to an index into kFrameByIndex. Same accepted
// spellings as SafeGravityCompensationController::parseFrameName, so the capsule
// tables are copy-compatible between the two controllers (they describe the same
// physical arm).
bool parseCapsuleFrameIndex(const std::string & name, int & out)
{
  if (name == "joint1") { out = 0; return true; }
  if (name == "joint2") { out = 1; return true; }
  if (name == "joint3") { out = 2; return true; }
  if (name == "joint4") { out = 3; return true; }
  if (name == "joint5") { out = 4; return true; }
  if (name == "joint6") { out = 5; return true; }
  if (name == "joint7") { out = 6; return true; }
  if (name == "flange") { out = 7; return true; }
  if (name == "endeffector" || name == "end_effector" || name == "ee") { out = 8; return true; }
  if (name == "stiffness") { out = 9; return true; }
  return false;
}

}  // namespace

// Maps the `jacobian_frame` parameter to a libfranka Jacobian-query frame plus
// whether the explicit TCP offset correction (see calculateTauDGains_) must be
// applied on top of it.
//
// Provenance: DROID/polymetis production evaluates the impedance Jacobian at
// panda_hand_tcp = flange + 0.1034 m (robot_model=franka_panda_tcp,
// ee_link_name=panda_hand_tcp); no libfranka Frame enum equals it (kEndEffector
// sits at Desk F_T_EE = flange+0.174 on this rig, kJoint7 at flange-0.107),
// hence the explicit correction applied for "tcp" (the default).
//
// "panda_link8"/"fr3_link8" name the FLANGE link (not joint 7's own frame before
// the flange rotation), so they map to kFlange, not kJoint7 -- fixed here; a
// prior hot-patch had them (and "joint7") aliased together, which is wrong on
// its own terms even before considering DROID parity.
franka::Frame parseJacobianFrame(
  const rclcpp::Logger & logger,
  const std::string & frame_name,
  bool & ok,
  bool & apply_tcp_offset)
{
  ok = true;
  apply_tcp_offset = false;
  if (frame_name == "tcp") {
    apply_tcp_offset = true;
    return franka::Frame::kFlange;
  }
  if (frame_name == "flange" || frame_name == "panda_link8" || frame_name == "fr3_link8") {
    return franka::Frame::kFlange;
  }
  if (frame_name == "joint7") {
    return franka::Frame::kJoint7;
  }
  if (frame_name == "end_effector") {
    return franka::Frame::kEndEffector;
  }

  RCLCPP_FATAL(logger,
               "jacobian_frame must be one of tcp, flange, panda_link8, fr3_link8, joint7, end_effector");
  ok = false;
  return franka::Frame::kFlange;
}

controller_interface::InterfaceConfiguration
JointFollowerController::command_interface_configuration() const
{
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;

  for (int i = 1; i <= num_joints; ++i) {
    config.names.push_back(namespace_prefix_ + arm_id_ + "_joint" + std::to_string(i) + "/effort");
  }
  return config;
}

controller_interface::InterfaceConfiguration
JointFollowerController::state_interface_configuration() const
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
  // so we can read the Coriolis force vector for feedforward in update().
  for (const auto & name : franka_robot_model_->get_state_interface_names()) {
    config.names.push_back(name);
  }
  // Cross-arm capsule avoidance additionally reads the SIBLING arm's model
  // (<other_arm_prefix>/robot_model + /robot_state). ros2_control state
  // interfaces are non-exclusive, and this deployment runs a single controller
  // manager over all three hardware components, so both arms' follower instances
  // can hold the same pair concurrently. Only claimed when the cross-arm half is
  // configured -- claiming an interface that does not exist makes the controller
  // manager REFUSE activation outright, which is why this is opt-in per config
  // rather than on by default.
  if (franka_robot_model_other_ != nullptr) {
    for (const auto & name : franka_robot_model_other_->get_state_interface_names()) {
      config.names.push_back(name);
    }
  }
  return config;
}

controller_interface::return_type JointFollowerController::update(
  const rclcpp::Time & time,
  const rclcpp::Duration & /*period*/)
{
  updateJointStates_();
  Vector7d q_goal;
  Vector7d tau_d_calculated;

  // Read the latest target once per cycle (C3: RT-safe lock-free double buffer).
  // Staleness is judged here against `time` (W1), not in the callback, so a
  // silently-stopped publisher (buffer retains the last stamp -> age grows) is
  // detected too.
  const TargetJointState * target = target_buffer_.readFromRT();
  const bool have_valid_target = (target != nullptr) && target->valid;
  const bool target_fresh =
    have_valid_target && ((time - target->stamp) <= max_time_diff_);

  if (sync_after_activation_) {
    if (!motion_generator_initialized_) {
      // After starting the controller, we wait for a valid joint state from the target topic
      // Until we get valid joint states, we will send zero torques to the robot
      //  to allow the user to reposition the robot
      motion_generator_initialized_ = initializeMotionGenerator_(target, target_fresh, time);

      if (!motion_generator_initialized_) {
        for (int i = 0; i < num_joints; ++i) {
          command_interfaces_[i].set_value(0.0);
        }

        return controller_interface::return_type::OK;
      }
    }

    if (!move_to_start_position_finished_) {
      // We have received valid joint states and initialized the motion generator
      // Now we move smoothly to the first joint position received from the target topic
      auto trajectory_time = time - start_time_;
      auto motion_generator_output = motion_generator_.getDesiredJointPositions(trajectory_time);
      move_to_start_position_finished_ = motion_generator_output.second;

      q_goal = motion_generator_output.first;
    }
  }

  if (move_to_start_position_finished_ || !sync_after_activation_) {
    // After reaching the start position, we follow the joint position from the
    // target topic (normal operation). A stale/absent target is handled with a
    // deterministic, RT-safe fault instead of the old RCLCPP_FATAL +
    // rclcpp::shutdown() (which blocked and killed the node from the RT thread).
    if (!fault_latched_) {
      if (have_valid_target && !target_fresh) {
        // Had a valid target, the stream went stale -> latch, hold last valid target.
        for (int i = 0; i < num_joints; ++i) {
          q_fault_hold_(i) = target->positions[i];
        }
        latchFault_("target joint states stale");
      } else if (!have_valid_target &&
                 (time - activation_time_) > max_time_diff_) {
        // No target ever arrived within the post-activation grace -> latch, hold
        // the measured pose (there is no valid target to hold).
        q_fault_hold_ = q_;
        latchFault_("no target joint states received");
      }
    }

    if (fault_latched_) {
      // Safe hold: keep impedance-holding the frozen goal (same control math as
      // the happy path, just a fixed q_goal). Latches until deactivation.
      publishSyncState_("FAULT_HOLD");
      q_goal = q_fault_hold_;
    } else if (target_fresh) {
      // Normal operation mode of the controller.
      publishSyncState_("FOLLOWING");
      for (int i = 0; i < num_joints; ++i) {
        q_goal(i) = target->positions[i];
      }
    } else {
      // Pre-first-target grace window (W1/W7): no valid target yet, but still
      // within the activation grace -> hold the measured pose instead of faulting
      // (the old code faulted the first update() when sync_after_activation=false).
      publishSyncState_("HOLDING");
      q_goal = q_;
    }
  }

  tau_d_calculated = calculateTauDGains_(q_goal);

  for (int i = 0; i < num_joints; ++i) {
    command_interfaces_[i].set_value(tau_d_calculated(i));
  }

  return controller_interface::return_type::OK;
}

void JointFollowerController::jointStateCallback_(const sensor_msgs::msg::JointState & msg)
{
  // Ignore targets that arrive before activation (or after deactivation): the
  // watchdog grace / active target are only meaningful once activated. Replaces
  // the previous last_target_joint_state_time_ == 0 gate.
  if (!accepting_targets_.load(std::memory_order_acquire)) {
    return;
  }

  if (static_cast<int>(msg.position.size()) < num_joints) {
    // Per-message callback: throttle so a misconfigured publisher can't spam at stream rate.
    RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,
                         "Received joint state size is smaller than expected size.");
    return;
  }

  // Reject non-finite targets (C5), mirroring poseCallback_ in the cartesian
  // controller: ignore + keep the previous target rather than poisoning the
  // impedance law with NaN/Inf.
  for (int i = 0; i < num_joints; ++i) {
    if (!std::isfinite(msg.position[i])) {
      RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 1000,
                           "Received non-finite target joint state; ignoring.");
      return;
    }
  }

  TargetJointState target;
  for (int i = 0; i < num_joints; ++i) {
    target.positions[i] = msg.position[i];
  }
  target.stamp = msg.header.stamp;
  target.valid = true;
  target_buffer_.writeFromNonRT(target);
}

CallbackReturn JointFollowerController::on_init()
{
  try {
    auto_declare<std::string>("arm_id", "");
    //  Interface prefix. "" -> derive from the node namespace (single-CM-per-arm
    //  deployments like fr3_droid). Non-empty -> use it verbatim, which is what the
    //  fr3_mobile_duo stack needs because ONE controller manager at the root
    //  namespace hosts both arms' controllers.
    auto_declare<std::string>("arm_prefix", "");
    auto_declare<std::string>("target_joint_states_topic_name", "");
    auto_declare<bool>("sync_after_activation", false);
    auto_declare<double>("k_alpha", 0.99);
    // Stale-target timeout [s]: how old a target's header stamp may be (judged
    // against the controller-clock `time` in update()) before it is treated as
    // stale, and also the pre-first-target grace window after activation. See
    // max_time_diff_ in the header.
    auto_declare<double>("max_time_diff", 0.5);
    // Default "tcp": Jacobian at franka::Frame::kFlange, shifted by tcp_z_offset to
    // panda_hand_tcp -- exact DROID/polymetis production parity (see
    // parseJacobianFrame / calculateTauDGains_ for the derivation).
    auto_declare<std::string>("jacobian_frame", "tcp");
    // Flange-local offset [m] along +z applied when jacobian_frame == "tcp".
    // Default 0.1034 = polymetis panda_hand_tcp offset from the flange.
    auto_declare<double>("tcp_z_offset", 0.1034);
    auto_declare<double>("torque_lpf_cutoff_hz", 100.0);
    auto_declare<bool>("enable_torque_clamp", true);
    auto_declare<std::vector<double>>("torque_limits",
                                      {86.0, 86.0, 86.0, 86.0, 11.5, 11.5, 11.5});
    auto_declare<std::vector<double>>("k_gains", {});
    auto_declare<std::vector<double>>("d_gains", {});
    // DROID HybridJointImpedanceControl task-space gains (default_Kx / default_Kxd).
    auto_declare<std::vector<double>>("cartesian_stiffness", {400.0, 400.0, 400.0, 15.0, 15.0, 15.0});
    auto_declare<std::vector<double>>("cartesian_damping", {37.0, 37.0, 37.0, 2.0, 2.0, 2.0});

    // --- Client-side safety controller (DROID/polymetis parity) ---
    // Ported from polymetis franka_panda_client.cpp checkStateLimits(); defaults are
    // DROID production values from polymetis/conf/robot_client/franka_hardware.yaml
    // (limits: lines 39-83; safety_controller: lines 91-100).
    auto_declare<bool>("safety_controller_active", true);
    auto_declare<std::vector<double>>("cartesian_pos_upper", {1.0, 0.4, 1.0});
    auto_declare<std::vector<double>>("cartesian_pos_lower", {0.1, -0.4, -0.05});
    // J6 uses FR3 limits, not DROID's PANDA values (see safe_gravity block note
    // in follower_controllers.yaml).
    auto_declare<std::vector<double>>(
      "joint_pos_upper", {2.80, 1.66, 2.80, -0.17, 2.80, 4.52, 2.80});
    auto_declare<std::vector<double>>(
      "joint_pos_lower", {-2.80, -1.66, -2.80, -2.97, -2.80, 0.54, -2.80});
    auto_declare<std::vector<double>>(
      "joint_vel_safety_limit", {2.075, 2.075, 2.075, 2.075, 2.51, 2.51, 2.51});
    auto_declare<double>("safety_margin_cartesian_pos", 0.05);
    auto_declare<double>("safety_margin_joint_pos", 0.2);
    auto_declare<double>("safety_margin_joint_vel", 0.5);
    auto_declare<double>("safety_stiffness_cartesian_pos", 200.0);
    auto_declare<double>("safety_stiffness_joint_pos", 50.0);
    auto_declare<double>("safety_stiffness_joint_vel", 20.0);

    // --- Capsule collision avoidance (fr3_mobile_duo) ---
    // Gates ONLY the cartesian workspace box inside computeSafetyTorque_. The
    // joint-position and joint-velocity reflexes stay unconditional. Default
    // true == the historical behavior, so fr3_droid needs no YAML change.
    auto_declare<bool>("cartesian_box_active", true);
    // Default false: the whole feature is opt-in, and every default below is
    // inert until it is switched on.
    auto_declare<bool>("collision_avoidance.enabled", false);
    // Gain names/defaults mirror the self-collision block of
    // SafeGravityCompensationController (k_selfcol / d_active / kd_selfcol), which
    // is the same reflex applied to a different pair of bodies.
    auto_declare<double>("collision_avoidance.stiffness", 200.0);
    auto_declare<double>("collision_avoidance.activation_distance", 0.05);
    auto_declare<double>("collision_avoidance.damping", 20.0);
    // Authority budget on the SUMMED torque (see
    // collision_avoidance::scaleAndClampTorque): per-pair saturation does not
    // bound a 97-pair sum. Defaults are SafeGravityCompensationController's own
    // safety_scale / tau_safety_max, which are the only numbers on this rig that
    // have ever been felt on hardware.
    auto_declare<double>("collision_avoidance.scale", 0.2);
    auto_declare<std::vector<double>>("collision_avoidance.tau_max",
                                      {20.0, 20.0, 20.0, 20.0, 3.0, 3.0, 3.0});
    // ros2 params cannot express a list of structs, so a capsule set is a string
    // array of names plus per-name sub-parameters -- identical idiom to
    // safe_gravity_compensation_controller's capsule_names/capsules.<n>.*.
    const auto capsule_names = auto_declare<std::vector<std::string>>(
      "collision_avoidance.capsule_names", std::vector<std::string>{});
    for (const auto & n : capsule_names) {
      auto_declare<std::string>("collision_avoidance.capsules." + n + ".frame", "");
      auto_declare<std::vector<double>>("collision_avoidance.capsules." + n + ".p_a",
                                        {0.0, 0.0, 0.0});
      auto_declare<std::vector<double>>("collision_avoidance.capsules." + n + ".p_b",
                                        {0.0, 0.0, 0.0});
      auto_declare<double>("collision_avoidance.capsules." + n + ".radius", 0.0);
    }
    auto_declare<bool>("collision_avoidance.cross_arm.enabled", false);
    // FULL interface prefix of the sibling arm, e.g. "right_fr3v2" -- the same
    // string the hardware exports as "<prefix>/robot_model".
    auto_declare<std::string>("collision_avoidance.cross_arm.other_arm_prefix", "");
    // Leave EMPTY to reuse this arm's own capsule table verbatim: both arms on
    // this carriage are FR3v2, so one geometry table describes both. Overridable
    // for the day the rig becomes heterogeneous.
    const auto other_capsule_names = auto_declare<std::vector<std::string>>(
      "collision_avoidance.cross_arm.capsule_names", std::vector<std::string>{});
    for (const auto & n : other_capsule_names) {
      auto_declare<std::string>("collision_avoidance.cross_arm.capsules." + n + ".frame", "");
      auto_declare<std::vector<double>>("collision_avoidance.cross_arm.capsules." + n + ".p_a",
                                        {0.0, 0.0, 0.0});
      auto_declare<std::vector<double>>("collision_avoidance.cross_arm.capsules." + n + ".p_b",
                                        {0.0, 0.0, 0.0});
      auto_declare<double>("collision_avoidance.cross_arm.capsules." + n + ".radius", 0.0);
    }
    // This arm's base pose in the carriage (mount_link) frame, and the sibling
    // arm's. rpy is the URDF convention R = Rz(yaw) Ry(pitch) Rx(roll). Both are
    // rigid on the same carriage, so their relative transform -- the only thing
    // the hot path needs -- is constant and is composed once in on_configure.
    // Identity defaults mean "mount_link == this arm's base frame".
    auto_declare<std::vector<double>>("collision_avoidance.mount_transform.xyz",
                                      {0.0, 0.0, 0.0});
    auto_declare<std::vector<double>>("collision_avoidance.mount_transform.rpy",
                                      {0.0, 0.0, 0.0});
    auto_declare<std::vector<double>>(
      "collision_avoidance.cross_arm.other_mount_transform.xyz", {0.0, 0.0, 0.0});
    auto_declare<std::vector<double>>(
      "collision_avoidance.cross_arm.other_mount_transform.rpy", {0.0, 0.0, 0.0});
    // Static obstacles, endpoints in the MOUNT_LINK frame (they describe carriage
    // furniture, not arm geometry); transformed into this arm's base frame once
    // in on_configure.
    const auto obstacle_names = auto_declare<std::vector<std::string>>(
      "collision_avoidance.obstacle_names", std::vector<std::string>{});
    for (const auto & n : obstacle_names) {
      auto_declare<std::vector<double>>("collision_avoidance.obstacles." + n + ".p_a",
                                        {0.0, 0.0, 0.0});
      auto_declare<std::vector<double>>("collision_avoidance.obstacles." + n + ".p_b",
                                        {0.0, 0.0, 0.0});
      auto_declare<double>("collision_avoidance.obstacles." + n + ".radius", 0.0);
    }
    // "own_capsule:other_body", where other_body is a cross-arm capsule name or
    // an obstacle name.
    auto_declare<std::vector<std::string>>("collision_avoidance.pairs_excluded",
                                           std::vector<std::string>{});
  } catch (const std::exception & e) {
    fprintf(stderr, "Exception thrown during init stage with message: %s \n", e.what());
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

CallbackReturn JointFollowerController::on_configure(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  arm_id_ = get_node()->get_parameter("arm_id").as_string();
  arm_prefix_ = get_node()->get_parameter("arm_prefix").as_string();
  if (!arm_prefix_.empty()) {
    namespace_prefix_ = arm_prefix_ + "_";
  } else {
    namespace_prefix_ = get_node()->get_namespace();
    if (namespace_prefix_ == "/" || namespace_prefix_.empty()) {
      namespace_prefix_.clear();
    } else {
      // Remove leading slash and add trailing underscore
      namespace_prefix_ = namespace_prefix_.substr(1) + "_";
    }
  }
  RCLCPP_INFO(get_node()->get_logger(),
              "interface prefix: '%s' (arm_prefix='%s', arm_id='%s') -> %sjoint1/effort",
              namespace_prefix_.c_str(), arm_prefix_.c_str(), arm_id_.c_str(),
              (namespace_prefix_ + arm_id_ + "_").c_str());

  // Robot model for Coriolis feedforward. Interface names must match what the
  // hardware exports: <namespace_prefix><arm_id>/robot_model and /robot_state
  // (e.g. "fr3_fr3/robot_model"). Constructed here so its interface names are
  // available to state_interface_configuration() during the configure->inactive
  // transition.
  franka_robot_model_ = std::make_unique<franka_semantic_components::FrankaRobotModel>(
    namespace_prefix_ + arm_id_ + "/robot_model",
    namespace_prefix_ + arm_id_ + "/robot_state");
  robot_state_interface_name_ = namespace_prefix_ + arm_id_ + "/robot_state";

  sync_after_activation_ = get_node()->get_parameter("sync_after_activation").as_bool();

  max_time_diff_ =
    rclcpp::Duration::from_seconds(get_node()->get_parameter("max_time_diff").as_double());

  target_joint_states_topic_name_ =
    get_node()->get_parameter("target_joint_states_topic_name").as_string();

  auto k_gains = get_node()->get_parameter("k_gains").as_double_array();
  auto d_gains = get_node()->get_parameter("d_gains").as_double_array();
  auto k_alpha = get_node()->get_parameter("k_alpha").as_double();
  const auto jacobian_frame_name = get_node()->get_parameter("jacobian_frame").as_string();

  RCLCPP_INFO(get_node()->get_logger(),
              "Controller parameters: arm_id: %s, target_joint_states_topic_name: %s, sync_after_activation: "
              "%s, k_alpha: %f (ignored; DROID/Polymetis damping uses raw dq), jacobian_frame: %s",
              arm_id_.c_str(), target_joint_states_topic_name_.c_str(),
              sync_after_activation_ ? "true" : "false", k_alpha, jacobian_frame_name.c_str());

  if (!validateGains_(k_gains, "k_gains") || !validateGains_(d_gains, "d_gains")) {
    return CallbackReturn::FAILURE;
  }

  for (int i = 0; i < num_joints; ++i) {
    d_gains_(i) = d_gains.at(i);
    k_gains_(i) = k_gains.at(i);
  }

  // Task-space (Cartesian) gains for the hybrid impedance (DROID HybridJointImpedanceControl).
  auto cart_k = get_node()->get_parameter("cartesian_stiffness").as_double_array();
  auto cart_d = get_node()->get_parameter("cartesian_damping").as_double_array();
  if (cart_k.size() != 6 || cart_d.size() != 6) {
    RCLCPP_FATAL(get_node()->get_logger(),
                 "cartesian_stiffness/cartesian_damping must be size 6 (got %zu/%zu)",
                 cart_k.size(), cart_d.size());
    return CallbackReturn::FAILURE;
  }
  for (int i = 0; i < 6; ++i) {
    cartesian_stiffness_(i) = cart_k.at(i);
    cartesian_damping_(i) = cart_d.at(i);
  }

  if (k_alpha < 0.0 || k_alpha > 1.0) {
    RCLCPP_FATAL(get_node()->get_logger(),
                 "k_alpha should be in the range [0, 1]");
    return CallbackReturn::FAILURE;
  }

  bool jacobian_frame_ok = false;
  jacobian_frame_ = parseJacobianFrame(
    get_node()->get_logger(), jacobian_frame_name, jacobian_frame_ok, apply_tcp_offset_);
  if (!jacobian_frame_ok) {
    return CallbackReturn::FAILURE;
  }
  tcp_z_offset_ = get_node()->get_parameter("tcp_z_offset").as_double();
  RCLCPP_INFO(get_node()->get_logger(),
              "jacobian_frame resolved: apply_tcp_offset=%s, tcp_z_offset=%f m",
              apply_tcp_offset_ ? "true" : "false", tcp_z_offset_);

  torque_lpf_cutoff_hz_ = get_node()->get_parameter("torque_lpf_cutoff_hz").as_double();
  RCLCPP_INFO(get_node()->get_logger(), "torque_lpf_cutoff_hz: %f", torque_lpf_cutoff_hz_);

  enable_torque_clamp_ = get_node()->get_parameter("enable_torque_clamp").as_bool();
  auto torque_limits = get_node()->get_parameter("torque_limits").as_double_array();
  if (!validateGains_(torque_limits, "torque_limits")) {
    return CallbackReturn::FAILURE;
  }
  for (int i = 0; i < num_joints; ++i) {
    if (torque_limits.at(i) <= 0.0) {
      RCLCPP_FATAL(get_node()->get_logger(), "torque_limits entries must be > 0");
      return CallbackReturn::FAILURE;
    }
    torque_limits_(i) = torque_limits.at(i);
  }
  RCLCPP_INFO(get_node()->get_logger(),
              "enable_torque_clamp: %s, torque_limits: [%f, %f, %f, %f, %f, %f, %f]",
              enable_torque_clamp_ ? "true" : "false",
              torque_limits_(0), torque_limits_(1), torque_limits_(2), torque_limits_(3),
              torque_limits_(4), torque_limits_(5), torque_limits_(6));

  // --- Client-side safety controller (DROID/polymetis parity) ---
  safety_controller_active_ = get_node()->get_parameter("safety_controller_active").as_bool();
  auto cart_pos_upper = get_node()->get_parameter("cartesian_pos_upper").as_double_array();
  auto cart_pos_lower = get_node()->get_parameter("cartesian_pos_lower").as_double_array();
  if (cart_pos_upper.size() != 3 || cart_pos_lower.size() != 3) {
    RCLCPP_FATAL(get_node()->get_logger(),
                 "cartesian_pos_upper/cartesian_pos_lower must be size 3 (got %zu/%zu)",
                 cart_pos_upper.size(), cart_pos_lower.size());
    return CallbackReturn::FAILURE;
  }
  for (int i = 0; i < 3; ++i) {
    cartesian_pos_upper_(i) = cart_pos_upper.at(i);
    cartesian_pos_lower_(i) = cart_pos_lower.at(i);
  }

  auto joint_pos_upper = get_node()->get_parameter("joint_pos_upper").as_double_array();
  auto joint_pos_lower = get_node()->get_parameter("joint_pos_lower").as_double_array();
  auto joint_vel_safety_limit = get_node()->get_parameter("joint_vel_safety_limit").as_double_array();
  if (!validateGains_(joint_pos_upper, "joint_pos_upper") ||
      !validateGains_(joint_pos_lower, "joint_pos_lower") ||
      !validateGains_(joint_vel_safety_limit, "joint_vel_safety_limit")) {
    return CallbackReturn::FAILURE;
  }
  for (int i = 0; i < num_joints; ++i) {
    joint_pos_upper_(i) = joint_pos_upper.at(i);
    joint_pos_lower_(i) = joint_pos_lower.at(i);
    joint_vel_safety_limit_(i) = joint_vel_safety_limit.at(i);
  }

  margin_cartesian_pos_ = get_node()->get_parameter("safety_margin_cartesian_pos").as_double();
  margin_joint_pos_ = get_node()->get_parameter("safety_margin_joint_pos").as_double();
  margin_joint_vel_ = get_node()->get_parameter("safety_margin_joint_vel").as_double();
  k_cartesian_pos_ = get_node()->get_parameter("safety_stiffness_cartesian_pos").as_double();
  k_joint_pos_ = get_node()->get_parameter("safety_stiffness_joint_pos").as_double();
  k_joint_vel_ = get_node()->get_parameter("safety_stiffness_joint_vel").as_double();

  RCLCPP_INFO(get_node()->get_logger(),
              "safety_controller_active: %s, cartesian_pos_upper: [%f, %f, %f], "
              "cartesian_pos_lower: [%f, %f, %f], margins(cart/joint_pos/joint_vel): "
              "[%f, %f, %f], stiffness(cart/joint_pos/joint_vel): [%f, %f, %f]",
              safety_controller_active_ ? "true" : "false",
              cartesian_pos_upper_(0), cartesian_pos_upper_(1), cartesian_pos_upper_(2),
              cartesian_pos_lower_(0), cartesian_pos_lower_(1), cartesian_pos_lower_(2),
              margin_cartesian_pos_, margin_joint_pos_, margin_joint_vel_,
              k_cartesian_pos_, k_joint_pos_, k_joint_vel_);
  RCLCPP_INFO(get_node()->get_logger(),
              "joint_pos_upper: [%f, %f, %f, %f, %f, %f, %f], joint_pos_lower: "
              "[%f, %f, %f, %f, %f, %f, %f], joint_vel_safety_limit: "
              "[%f, %f, %f, %f, %f, %f, %f]",
              joint_pos_upper_(0), joint_pos_upper_(1), joint_pos_upper_(2), joint_pos_upper_(3),
              joint_pos_upper_(4), joint_pos_upper_(5), joint_pos_upper_(6),
              joint_pos_lower_(0), joint_pos_lower_(1), joint_pos_lower_(2), joint_pos_lower_(3),
              joint_pos_lower_(4), joint_pos_lower_(5), joint_pos_lower_(6),
              joint_vel_safety_limit_(0), joint_vel_safety_limit_(1), joint_vel_safety_limit_(2),
              joint_vel_safety_limit_(3), joint_vel_safety_limit_(4), joint_vel_safety_limit_(5),
              joint_vel_safety_limit_(6));

  // --- Capsule collision avoidance (fr3_mobile_duo) ---
  cartesian_box_active_ = get_node()->get_parameter("cartesian_box_active").as_bool();
  if (!configureCollisionAvoidance_()) {
    return CallbackReturn::FAILURE;
  }

  tau_filtered_.setZero();

  // Prepopulate the edge-trigger keys the safety reflex uses (W2), exactly like
  // safe_gravity_compensation_controller, so computeSafetyReflex_ never inserts
  // into the std::map (heap alloc) from the 1 kHz control path.
  active_safety_constraints_.clear();
  active_safety_constraints_.emplace("EE position", false);
  active_safety_constraints_.emplace("Joint position", false);
  active_safety_constraints_.emplace("Joint velocity", false);

  auto parameters_client =
    std::make_shared<rclcpp::AsyncParametersClient>(get_node(), "robot_state_publisher");
  parameters_client->wait_for_service();

  auto future = parameters_client->get_parameters({"robot_description"});
  auto result = future.get();
  if (!result.empty()) {
    robot_description_ = result[0].value_to_string();
  } else {
    RCLCPP_ERROR(get_node()->get_logger(), "Failed to get robot_description parameter.");
  }

  // RT-correct QoS for the streaming target: BEST_EFFORT + KEEP_LAST(1) + VOLATILE
  // (SensorDataQoS). A retransmitted/late joint target is worse than a dropped one;
  // RELIABLE (the previous bare-int `1` default) adds retransmit / head-of-line
  // jitter on the 1 kHz control input. Must match the franka-vr publisher (also
  // BEST_EFFORT). The watchdog still catches a truly stale stream.
  auto target_qos = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort().durability_volatile();
  target_joint_state_subscriber_ = get_node()->create_subscription<sensor_msgs::msg::JointState>(
          target_joint_states_topic_name_, target_qos,
    [this](const sensor_msgs::msg::JointState & msg) {jointStateCallback_(msg);});

  auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local();
  state_publisher_ = get_node()->create_publisher<std_msgs::msg::String>("~/state", qos);
  // Wrap the state publisher in a RealtimePublisher (W5): update() publishes state
  // transitions via a non-blocking trylock, so the RT thread never blocks in the
  // DDS publish path. Lifecycle callbacks below publish through the same wrapper.
  state_rt_publisher_ =
    std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::String>>(state_publisher_);

  // Publish the initial (latched) state, bypassing publishSyncState_'s dedup check.
  if (state_rt_publisher_->trylock()) {
    state_rt_publisher_->msg_.data = current_state_;
    state_rt_publisher_->unlockAndPublish();
  }

  return CallbackReturn::SUCCESS;
}

CallbackReturn JointFollowerController::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  activation_time_ = get_node()->now();
  tau_filtered_.setZero();
  move_to_start_position_finished_ = false;
  motion_generator_initialized_ = false;
  fault_latched_ = false;              // clear any latched watchdog fault on (re)activation
  lpf_read_fault_ = false;
  // Drop any target received before this activation so we hold the fresh
  // activation posture until a new target arrives (valid = false).
  target_buffer_.writeFromNonRT(TargetJointState{});
  accepting_targets_.store(true, std::memory_order_release);

  if (!franka_robot_model_->assign_loaned_state_interfaces(state_interfaces_)) {
    RCLCPP_FATAL(get_node()->get_logger(), "Failed to assign Franka model/state interfaces");
    return CallbackReturn::FAILURE;
  }

  // Cross-arm fail-safe (W-style edge-triggered, logs once): if the sibling arm's
  // model interfaces cannot be assigned, run WITHOUT the arm-vs-arm half rather
  // than refusing to activate. Losing this arm entirely is strictly worse than
  // losing one of its two repellers -- the spine-column obstacle and every joint
  // reflex keep working, and the sibling arm's own instance still pushes its half
  // of any arm-vs-arm pair. Note the honest limit of this guard: if the
  // interfaces do not EXIST at all, the controller manager rejects the activation
  // before on_activate is ever called, which is why cross_arm.enabled is opt-in
  // per deployment instead of on by default.
  cross_arm_active_ = false;
  cross_arm_assign_fault_ = false;
  cross_arm_read_fault_ = false;
  collision_nan_fault_ = false;
  collision_cycle_count_ = 0;
  if (collision_cross_arm_requested_) {
    cross_arm_active_ = franka_robot_model_other_->assign_loaned_state_interfaces(state_interfaces_);
    if (!cross_arm_active_) {
      // MUST release even though the assign FAILED. get_ordered_interfaces
      // (ros2_control controller_interface/helpers.hpp) APPENDS whatever it did
      // find and never clears on the failure path, so the partial set stays held
      // -- and because release only ever happens in on_deactivate, the next
      // activation appends on top of dangling references from the last one and
      // the count grows without bound. Observed: 1 held after the first failed
      // activation, 3 after the second, cross-arm permanently unrecoverable.
      franka_robot_model_other_->release_interfaces();
      cross_arm_assign_fault_ = true;
      RCLCPP_ERROR(get_node()->get_logger(),
                   "Failed to assign the sibling arm's Franka model/state interfaces; "
                   "arm-vs-arm collision avoidance is DISABLED for this activation "
                   "(static obstacles and joint reflexes stay active)");
    }
  }
  collision_world_.setCrossArmEnabled(cross_arm_active_);

  // "HOLDING", not "FOLLOWING": when sync_after_activation_ is false the target
  // buffer was just reset to invalid above, so the first update() cycle takes
  // the "no valid target yet" branch and publishes "HOLDING" itself. Publishing
  // "FOLLOWING" here would be an immediately-stale token.
  publishSyncState_(sync_after_activation_ ? "SYNCING" : "HOLDING");

  return CallbackReturn::SUCCESS;
}

CallbackReturn JointFollowerController::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  accepting_targets_.store(false, std::memory_order_release);
  franka_robot_model_->release_interfaces();
  // Unconditional whenever the second model EXISTS -- not gated on
  // cross_arm_active_. A failed assign still leaves partially-held loans (see
  // on_activate), so gating the release on success is precisely how they would
  // accumulate across activations. release_interfaces() is a bare clear() and is
  // safe to call when nothing is held.
  if (franka_robot_model_other_ != nullptr) {
    franka_robot_model_other_->release_interfaces();
  }
  cross_arm_active_ = false;
  collision_world_.setCrossArmEnabled(false);

  publishSyncState_("INACTIVE");

  return CallbackReturn::SUCCESS;
}

auto JointFollowerController::calculateTauDGains_(const Vector7d & q_goal) -> Vector7d
{
  // DROID HybridJointImpedanceControl: task-space (Cartesian) impedance mapped to
  // joint space through the Jacobian, plus a joint null-space term:
  //     Kp = Jᵀ Kx J + Kq ,   Kd = Jᵀ Kxd J + Kqd
  //     tau = Kp (q_goal - q) - Kd dq + coriolis
  // The Cartesian term (Kx/Kxd) dominates the stiffness/damping; k_gains_/d_gains_
  // are the small joint null-space Kq/Kqd.
  //
  // Frame parity with DROID/polymetis production: polymetis evaluates this
  // Jacobian at panda_hand_tcp = flange + 0.1034 m along the flange z-axis
  // (robot_model=franka_panda_tcp, ee_link_name=panda_hand_tcp), base-frame /
  // world-aligned convention (Pinocchio LOCAL_WORLD_ALIGNED, same family as
  // libfranka's zeroJacobian). No libfranka Frame enum lands there: kEndEffector
  // sits at this rig's Desk F_T_EE = flange + 0.174 m, kJoint7 at flange - 0.107 m.
  // So we query the Jacobian at kFlange and, when jacobian_frame == "tcp"
  // (apply_tcp_offset_), explicitly shift the evaluation point by tcp_z_offset_
  // along the flange's own +z axis. libfranka column-major -> Eigen map.
  std::array<double, 42> jac_array =
    franka_robot_model_->getZeroJacobian(jacobian_frame_);
  Eigen::Map<const Eigen::Matrix<double, 6, 7>> J_frame(jac_array.data());
  Eigen::Matrix<double, 6, 7> J = J_frame;

  if (apply_tcp_offset_) {
    // r_world: vector from the flange origin to the TCP point, expressed in the
    // base/world frame (both Jacobians here are base-frame / world-aligned, so
    // the point-shift formula below must use r expressed in that same frame).
    std::array<double, 16> flange_pose_array =
      franka_robot_model_->getPoseMatrix(franka::Frame::kFlange);
    Eigen::Map<const Eigen::Matrix<double, 4, 4>> O_T_flange(flange_pose_array.data());
    const Eigen::Matrix3d R_flange = O_T_flange.block<3, 3>(0, 0);
    const Eigen::Vector3d p_local(0.0, 0.0, tcp_z_offset_);
    const Eigen::Vector3d r_world = R_flange * p_local;

    // Rigid-body point-velocity transport from the flange origin to the TCP:
    //     v_tcp = v_flange + omega x r_world
    // Expand the cross product in index notation to get the correct sign for
    // the matrix form (this is the trap called out in the task: omega x r is
    // NOT -skew(r)*omega by "just believing" the identity -- derive it):
    //     (omega x r)_i = eps_ijk * omega_j * r_k
    //                   = -eps_ikj * omega_j * r_k         (swap last two indices, sign flips)
    //                   = -eps_ikj * r_k * omega_j
    //                   = (-skew(r) * omega)_i             (since (skew(r)*omega)_i = eps_ikj * r_k * omega_j)
    // => omega x r_world = -skew(r_world) * omega
    // => v_tcp = v_flange - skew(r_world) * omega
    //          = J_lin_flange * qdot - skew(r_world) * (J_ang_flange * qdot)
    //          = (J_lin_flange - skew(r_world) * J_ang_flange) * qdot
    // The angular part is unchanged by a fixed-point offset on the same rigid
    // body: J_ang_tcp = J_ang_flange.
    Eigen::Matrix3d skew_r;
    skew_r <<          0.0, -r_world.z(),  r_world.y(),
               r_world.z(),          0.0, -r_world.x(),
              -r_world.y(),  r_world.x(),          0.0;
    J.topRows<3>() = J_frame.topRows<3>() - skew_r * J_frame.bottomRows<3>();
    // J.bottomRows<3>() intentionally left equal to J_frame's angular rows.
  }

  Eigen::Matrix<double, 7, 7> Kp = J.transpose() * cartesian_stiffness_.asDiagonal() * J;
  Kp.diagonal() += k_gains_;
  Eigen::Matrix<double, 7, 7> Kd = calculateDamping_(J, Kp);

  // Coriolis/centrifugal feedforward (libfranka adds gravity but not these).
  std::array<double, 7> coriolis_array = franka_robot_model_->getCoriolisForceVector();
  Vector7d coriolis(coriolis_array.data());

  Vector7d tau_d_calculated = Kp * (q_goal - q_) - Kd * dq_ + coriolis;

  // Client-side safety controller (DROID/polymetis parity): ADD the repulsive-
  // spring safety torque to the impedance torque BEFORE the torque clamp and LPF,
  // mirroring polymetis's control_callback pipeline order exactly:
  //   torque_applied_ = torque_commanded_ + torque_safety_;     // ADD
  //   postprocessTorques(torque_applied_);                      // clamp
  //   robot_ptr_->control(control_callback, limit_rate_, lpf_cutoff_freq_); // libfranka LPF
  // (franka_panda_client.cpp:159-163, run()). Labs mirrors this ordering below:
  // safety add -> clampTorque_ -> torque_lpf_cutoff_hz_ filter.
  tau_d_calculated += computeSafetyTorque_();

  tau_d_calculated = clampTorque_(tau_d_calculated);

  // Commanded-torque low-pass (first-order, libfranka lowpassFilter form), replicating
  // the 100 Hz torque LPF DROID/polymetis got from robot->control(..., cutoff).
  // libfranka filters against robot_state.tau_J_d (previous desired/applied torque),
  // not an internal controller accumulator; matching that avoids startup/history mismatch.
  // Disabled when cutoff >= controller rate (>=1000 Hz).
  if (torque_lpf_cutoff_hz_ > 0.0 && torque_lpf_cutoff_hz_ < 1000.0) {
    // RT-safe fallback (C2): if the previous desired torque cannot be read this
    // cycle, do NOT rclcpp::shutdown() from the RT thread. Filter against the
    // controller's own retained LPF state instead (bounded -- tau_d_calculated is
    // already clamped above). Edge-triggered error so it logs once, not at 1 kHz.
    Vector7d previous_tau_d;
    if (!readPreviousDesiredTorque_(previous_tau_d)) {
      if (!lpf_read_fault_) {
        lpf_read_fault_ = true;
        RCLCPP_ERROR(get_node()->get_logger(),
                     "Failed to read %s for torque LPF previous tau_J_d; "
                     "filtering against retained state",
                     robot_state_interface_name_.c_str());
      }
      previous_tau_d = tau_filtered_;
    } else {
      lpf_read_fault_ = false;
    }
    const double dt = 1e-3;  // 1 kHz controller period
    const double gain = dt / (dt + 1.0 / (2.0 * M_PI * torque_lpf_cutoff_hz_));
    tau_filtered_ = gain * tau_d_calculated + (1.0 - gain) * previous_tau_d;
    return tau_filtered_;
  }
  return tau_d_calculated;
}

auto JointFollowerController::computeSafetyTorque_() -> Vector7d
{
  // Direct port of polymetis's checkStateLimits (franka_panda_client.cpp:305-364).
  Vector7d safety_torque = Vector7d::Zero();
  if (!safety_controller_active_) {
    return safety_torque;
  }

  // Cartesian workspace box: uses the O_T_EE position and the zero-Jacobian both
  // queried at franka::Frame::kEndEffector -- the SAME frame polymetis's
  // checkStateLimits uses (model_ptr_->zeroJacobian(franka::Frame::kEndEffector,
  // libfranka_robot_state), franka_panda_client.cpp:329-336), and deliberately
  // NOT the tcp-corrected Jacobian calculateTauDGains_ uses above for the
  // impedance law. polymetis's client-side safety layer never knew about the
  // panda_hand_tcp offset (that correction lives only in the policy-side
  // impedance controller); replicating the policy's safety torque exactly means
  // replicating that frame choice too, not "fixing" it to be tcp-consistent.
  //
  // cartesian_box_active_ gates ONLY this block (default true). The box is an
  // axis-aligned volume in the ARM'S OWN base frame, derived on an upright
  // single-arm rig; on the fr3_duo carriage the arm base is rotated ~52 deg away
  // from the carriage vertical, so the same numbers cut across the reachable
  // workspace at an angle and protect nothing that is actually there. The
  // fr3_mobile_duo deployment turns it off and switches on the capsule repeller
  // at the bottom of this function instead. The assignment (not +=) below is kept
  // deliberately: safety_torque is still exactly zero at this point, so the
  // enabled path stays bit-identical to the pre-gate code.
  if (cartesian_box_active_) {
    std::array<double, 16> ee_pose_array =
      franka_robot_model_->getPoseMatrix(franka::Frame::kEndEffector);
    Eigen::Map<const Eigen::Matrix<double, 4, 4>> O_T_EE(ee_pose_array.data());
    Eigen::Vector3d ee_pos = O_T_EE.block<3, 1>(0, 3);

    Eigen::Vector3d force_xyz = Eigen::Vector3d::Zero();
    computeSafetyReflex_(ee_pos, cartesian_pos_lower_, cartesian_pos_upper_, false,
                         force_xyz, margin_cartesian_pos_, k_cartesian_pos_, "EE position");

    std::array<double, 42> jac_array =
      franka_robot_model_->getZeroJacobian(franka::Frame::kEndEffector);
    Eigen::Map<const Eigen::Matrix<double, 6, 7>> J_ee(jac_array.data());

    // Cartesian force -> joint torque via Jᵀ (world-frame force mapped through the
    // kEndEffector Jacobian's transpose), matching franka_panda_client.cpp:339-347
    // exactly (force_vec = [force_xyz; 0,0,0], torque_vec = Jᵀ * force_vec).
    Eigen::Matrix<double, 6, 1> force_vec;
    force_vec.head<3>() = force_xyz;
    force_vec.tail<3>().setZero();
    safety_torque = J_ee.transpose() * force_vec;
  }

  // Joint position limits (measured q). Same pure-spring form as the cartesian
  // term above (no damping term -- checkStateLimits/computeSafetyReflex has none).
  computeSafetyReflex_(q_, joint_pos_lower_, joint_pos_upper_, false, safety_torque,
                       margin_joint_pos_, k_joint_pos_, "Joint position");

  // Joint velocity limits (measured dq). invert_lower=true: the config supplies a
  // single symmetric magnitude used for both the upper and (sign-flipped) lower
  // bound, matching polymetis's checkStateLimits call with joint_vel_limits_ for
  // both the lower_limit and upper_limit arguments (franka_panda_client.cpp:355-357).
  computeSafetyReflex_(dq_, joint_vel_safety_limit_, joint_vel_safety_limit_, true,
                       safety_torque, margin_joint_vel_, k_joint_vel_, "Joint velocity");

  // Elbow velocity ("Miscellaneous velocity limits", checkStateLimits ~lines
  // 359-363) deliberately NOT ported: polymetis calls computeSafetyReflex for it
  // with margin=0, k=0 into a `dummy` output buffer, so it contributes ZERO
  // safety torque there -- it only feeds the hard-limit throw/log path, which we
  // already don't replicate (see computeSafetyReflex_ below). There is no torque
  // effect being left out.

  // Capsule repulsion against the sibling arm and the carriage's static
  // obstacles. Inert (early return) unless collision_avoidance.enabled, which is
  // what keeps fr3_droid's safety torque bit-identical without a YAML change.
  addCollisionAvoidanceTorque_(safety_torque);
  return safety_torque;
}

bool JointFollowerController::configureCollisionAvoidance_()
{
  namespace ca = collision_avoidance;
  auto logger = get_node()->get_logger();
  auto params = [this](const std::string & name) { return get_node()->get_parameter(name); };
  // as_string_array() hands back a reference INTO the rclcpp::Parameter, and
  // params() returns that Parameter by value -- iterating the reference directly
  // would iterate a destroyed temporary. Always materialise a copy first.
  auto string_array = [&params](const std::string & name) -> std::vector<std::string> {
    return params(name).as_string_array();
  };

  collision_avoidance_enabled_ =
    params("collision_avoidance.enabled").as_bool();
  collision_cross_arm_requested_ = false;
  cross_arm_active_ = false;
  franka_robot_model_other_.reset();
  if (!collision_avoidance_enabled_) {
    return true;
  }

  ca::Gains gains;
  gains.stiffness = params("collision_avoidance.stiffness").as_double();
  gains.activation_distance = params("collision_avoidance.activation_distance").as_double();
  gains.damping = params("collision_avoidance.damping").as_double();

  // Authority budget. Validated here rather than trusted: a scale outside [0, 1]
  // or a non-positive cap would either hand the repeller more authority than the
  // impedance law or invert the clamp range.
  collision_scale_ = params("collision_avoidance.scale").as_double();
  if (!std::isfinite(collision_scale_) || collision_scale_ < 0.0 || collision_scale_ > 1.0) {
    RCLCPP_FATAL(logger, "collision_avoidance.scale must be finite in [0.0, 1.0] (got %f)",
                 collision_scale_);
    return false;
  }
  const auto tau_max = params("collision_avoidance.tau_max").as_double_array();
  if (static_cast<int>(tau_max.size()) != num_joints) {
    RCLCPP_FATAL(logger, "collision_avoidance.tau_max must be size %d (got %zu)", num_joints,
                 tau_max.size());
    return false;
  }
  for (int i = 0; i < num_joints; ++i) {
    if (!(tau_max.at(i) > 0.0)) {
      RCLCPP_FATAL(logger, "collision_avoidance.tau_max[%d] must be > 0 (got %f)", i,
                   tau_max.at(i));
      return false;
    }
    collision_tau_max_(i) = tau_max.at(i);
  }

  // Reads one `<names_param>` + `<prefix><name>.frame/p_a/p_b/radius` capsule
  // table. Configure-time only, so the allocations here are fine.
  auto load_capsules = [&](const std::string & names_param, const std::string & prefix,
                           std::vector<ca::CapsuleSpec> & out) -> bool {
    out.clear();
    for (const auto & n : string_array(names_param)) {
      ca::CapsuleSpec spec;
      spec.name = n;
      const std::string frame_str = params(prefix + n + ".frame").as_string();
      if (!parseCapsuleFrameIndex(frame_str, spec.frame)) {
        RCLCPP_FATAL(logger,
                     "collision_avoidance capsule \"%s\": frame \"%s\" is not one of "
                     "joint1..joint7, flange, endeffector/ee, stiffness",
                     n.c_str(), frame_str.c_str());
        return false;
      }
      const auto pa = params(prefix + n + ".p_a").as_double_array();
      const auto pb = params(prefix + n + ".p_b").as_double_array();
      if (pa.size() != 3 || pb.size() != 3) {
        RCLCPP_FATAL(logger, "collision_avoidance capsule \"%s\": p_a/p_b must be size 3 "
                             "(got %zu/%zu)", n.c_str(), pa.size(), pb.size());
        return false;
      }
      spec.p_a = Eigen::Vector3d(pa.at(0), pa.at(1), pa.at(2));
      spec.p_b = Eigen::Vector3d(pb.at(0), pb.at(1), pb.at(2));
      spec.radius = params(prefix + n + ".radius").as_double();
      out.push_back(std::move(spec));
    }
    return true;
  };

  std::vector<ca::CapsuleSpec> own_capsules;
  if (!load_capsules("collision_avoidance.capsule_names", "collision_avoidance.capsules.",
                     own_capsules)) {
    return false;
  }
  if (own_capsules.empty()) {
    RCLCPP_FATAL(logger,
                 "collision_avoidance.enabled is true but collision_avoidance.capsule_names is "
                 "empty -- the repeller would silently protect nothing");
    return false;
  }

  // xyz/rpy pair -> rigid transform. rpy is the URDF convention
  // R = Rz(yaw) Ry(pitch) Rx(roll); see collision_avoidance::rotationFromRpy.
  auto load_transform = [&](const std::string & prefix, Eigen::Isometry3d & out) -> bool {
    const auto xyz = params(prefix + ".xyz").as_double_array();
    const auto rpy = params(prefix + ".rpy").as_double_array();
    if (xyz.size() != 3 || rpy.size() != 3) {
      RCLCPP_FATAL(logger, "%s.xyz/.rpy must be size 3 (got %zu/%zu)", prefix.c_str(),
                   xyz.size(), rpy.size());
      return false;
    }
    out = ca::isometryFromXyzRpy(Eigen::Vector3d(xyz.at(0), xyz.at(1), xyz.at(2)),
                                 Eigen::Vector3d(rpy.at(0), rpy.at(1), rpy.at(2)));
    return true;
  };

  Eigen::Isometry3d T_mount_from_own = Eigen::Isometry3d::Identity();
  if (!load_transform("collision_avoidance.mount_transform", T_mount_from_own)) {
    return false;
  }
  const Eigen::Isometry3d T_own_from_mount = T_mount_from_own.inverse();

  // --- cross-arm half ---
  std::vector<ca::CapsuleSpec> other_capsules;
  Eigen::Isometry3d T_own_from_other = Eigen::Isometry3d::Identity();
  const bool cross_arm = params("collision_avoidance.cross_arm.enabled").as_bool();
  if (cross_arm) {
    const std::string other_prefix =
      params("collision_avoidance.cross_arm.other_arm_prefix").as_string();
    if (other_prefix.empty()) {
      RCLCPP_FATAL(logger, "collision_avoidance.cross_arm.enabled requires "
                           "collision_avoidance.cross_arm.other_arm_prefix (e.g. \"right_fr3v2\")");
      return false;
    }
    if (!load_capsules("collision_avoidance.cross_arm.capsule_names",
                       "collision_avoidance.cross_arm.capsules.", other_capsules)) {
      return false;
    }
    if (other_capsules.empty()) {
      // Both arms on this carriage are FR3v2, so the geometry table is shared;
      // an empty cross-arm table means "same arm, same capsules" rather than
      // "no cross-arm geometry" (which would silently disable the whole half).
      other_capsules = own_capsules;
    }

    Eigen::Isometry3d T_mount_from_other = Eigen::Isometry3d::Identity();
    if (!load_transform("collision_avoidance.cross_arm.other_mount_transform",
                        T_mount_from_other)) {
      return false;
    }
    // Both arm bases are bolted to the SAME carriage, so this composition is a
    // constant -- it does not depend on the lift height, the base pose or either
    // arm's joints. That is the whole reason a per-cycle TF lookup (which the RT
    // thread must never do) is unnecessary here.
    T_own_from_other = T_own_from_mount * T_mount_from_other;

    franka_robot_model_other_ = std::make_unique<franka_semantic_components::FrankaRobotModel>(
      other_prefix + "/robot_model", other_prefix + "/robot_state");
    collision_cross_arm_requested_ = true;
    RCLCPP_INFO(logger,
                "collision_avoidance cross-arm: other_prefix=%s, base offset in this arm's "
                "frame = [%f, %f, %f] m",
                other_prefix.c_str(), T_own_from_other.translation().x(),
                T_own_from_other.translation().y(), T_own_from_other.translation().z());
  }

  // --- static obstacles (given in mount_link, stored in this arm's base frame) ---
  std::vector<ca::StaticCapsule> obstacles;
  for (const auto & n : string_array("collision_avoidance.obstacle_names")) {
    ca::StaticCapsule obs;
    obs.name = n;
    const auto pa = params("collision_avoidance.obstacles." + n + ".p_a").as_double_array();
    const auto pb = params("collision_avoidance.obstacles." + n + ".p_b").as_double_array();
    if (pa.size() != 3 || pb.size() != 3) {
      RCLCPP_FATAL(logger, "collision_avoidance obstacle \"%s\": p_a/p_b must be size 3 "
                           "(got %zu/%zu)", n.c_str(), pa.size(), pb.size());
      return false;
    }
    obs.p_a = Eigen::Vector3d(pa.at(0), pa.at(1), pa.at(2));
    obs.p_b = Eigen::Vector3d(pb.at(0), pb.at(1), pb.at(2));
    obs.radius = params("collision_avoidance.obstacles." + n + ".radius").as_double();
    obstacles.push_back(ca::transformCapsule(T_own_from_mount, obs));
  }

  // --- excluded pairs ("own_capsule:other_body") ---
  std::vector<std::pair<std::string, std::string>> excluded;
  for (const auto & s : string_array("collision_avoidance.pairs_excluded")) {
    const auto colon = s.find(':');
    if (colon == std::string::npos) {
      RCLCPP_FATAL(logger,
                   "collision_avoidance.pairs_excluded entry \"%s\" must be "
                   "\"own_capsule:other_body\"", s.c_str());
      return false;
    }
    excluded.emplace_back(s.substr(0, colon), s.substr(colon + 1));
  }

  std::string error;
  if (!collision_world_.configure(own_capsules, other_capsules, obstacles, T_own_from_other,
                                  gains, excluded, &error)) {
    RCLCPP_FATAL(logger, "collision_avoidance configuration rejected: %s", error.c_str());
    return false;
  }
  collision_world_.setCrossArmEnabled(false);  // armed in on_activate, after the assign

  // Zero-init the per-frame scratch so an unreferenced frame slot can never be
  // read as uninitialized memory if the capsule tables are ever edited.
  for (auto & pose : own_frame_poses_) {
    pose = Eigen::Matrix4d::Identity();
  }
  for (auto & pose : other_frame_poses_) {
    pose = Eigen::Matrix4d::Identity();
  }
  for (auto & jac : own_frame_jacobians_) {
    jac = collision_avoidance::Matrix6x7d::Zero();
  }

  // Repeller telemetry on its OWN topic. ~/state is the controller-coordinator's
  // FOLLOWING/HOLDING contract and must stay single-purpose. Capacity is reserved
  // once here so the snprintf-built payload assign never reallocates on the RT
  // thread (same construction as safe_gravity's ~/safety_state).
  collision_state_publisher_ = get_node()->create_publisher<std_msgs::msg::String>(
    "~/collision_state", rclcpp::QoS(rclcpp::KeepLast(1)));
  collision_state_rt_publisher_ =
    std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::String>>(
      collision_state_publisher_);
  collision_state_rt_publisher_->msg_.data.reserve(collision_state_buf_.size());

  RCLCPP_INFO(logger,
              "collision_avoidance enabled: capsules=%zu, cross_arm=%s, obstacles=%zu, "
              "pairs=%zu, k=%f, d_active=%f, kd=%f, scale=%f, "
              "tau_max=[%.1f, %.1f, %.1f, %.1f, %.1f, %.1f, %.1f] "
              "(cartesian_box_active=%s)",
              own_capsules.size(), cross_arm ? "true" : "false", obstacles.size(),
              collision_world_.pairCount(), gains.stiffness, gains.activation_distance,
              gains.damping, collision_scale_, collision_tau_max_(0), collision_tau_max_(1),
              collision_tau_max_(2), collision_tau_max_(3), collision_tau_max_(4),
              collision_tau_max_(5), collision_tau_max_(6),
              cartesian_box_active_ ? "true" : "false");
  return true;
}

void JointFollowerController::addCollisionAvoidanceTorque_(Vector7d & safety_torque)
{
  namespace ca = collision_avoidance;
  if (!collision_avoidance_enabled_) {
    return;
  }

  // One getPoseMatrix + getZeroJacobian per DISTINCT frame the capsule table
  // references (shoulder and upper_arm both live on joint2, so a per-capsule loop
  // would query libfranka nine times for eight frames). Same proven refresh
  // pattern as SafeGravityCompensationController::update()'s self-collision block.
  for (const int f : collision_world_.ownFramesUsed()) {
    const std::array<double, 16> pose =
      franka_robot_model_->getPoseMatrix(kFrameByIndex[static_cast<size_t>(f)]);
    own_frame_poses_[static_cast<size_t>(f)] = Eigen::Map<const Eigen::Matrix4d>(pose.data());
    const std::array<double, 42> jac =
      franka_robot_model_->getZeroJacobian(kFrameByIndex[static_cast<size_t>(f)]);
    own_frame_jacobians_[static_cast<size_t>(f)] =
      Eigen::Map<const ca::Matrix6x7d>(jac.data());
  }
  collision_world_.updateOwn(own_frame_poses_, own_frame_jacobians_);

  if (cross_arm_active_) {
    // Everything read from the SECOND model is a cross-hardware-component read:
    // that arm can fault, be deactivated or stop publishing independently of this
    // one. A non-finite pose there must disable the cross-arm half for the cycle,
    // never reach a commanded torque. Edge-triggered so a sustained fault logs one
    // line, not one per millisecond.
    bool other_finite = true;
    for (const int f : collision_world_.otherFramesUsed()) {
      const std::array<double, 16> pose =
        franka_robot_model_other_->getPoseMatrix(kFrameByIndex[static_cast<size_t>(f)]);
      other_frame_poses_[static_cast<size_t>(f)] = Eigen::Map<const Eigen::Matrix4d>(pose.data());
      other_finite = other_finite && other_frame_poses_[static_cast<size_t>(f)].allFinite();
    }
    collision_world_.setCrossArmEnabled(other_finite);
    if (other_finite) {
      collision_world_.updateOther(other_frame_poses_);
      cross_arm_read_fault_ = false;
    } else if (!cross_arm_read_fault_) {
      cross_arm_read_fault_ = true;
      RCLCPP_ERROR(get_node()->get_logger(),
                   "Non-finite pose from the sibling arm's robot model; skipping arm-vs-arm "
                   "collision avoidance until it recovers");
    }
  }

  const auto & contacts = collision_world_.computeRepulsion(dq_);
  Vector7d tau = Vector7d::Zero();
  for (const auto & contact : contacts) {
    // J_pᵀ F: the world already built the point Jacobian of the own-side closest
    // point (it needs it for the damping term), so it is not recomputed here.
    tau.noalias() += contact.point_jacobian.transpose() * contact.force;
  }

  // Authority budget BEFORE the sum reaches the impedance torque. Each pair is
  // saturated at k*2*d_active, but dozens of the 97 pairs can be active at once
  // (a swept-configuration study over the real FR3 kinematics found 49 active,
  // 780 N summed, 303 Nm on one joint), which rails the downstream torque clamp
  // and decouples the command from the teleop target entirely. scale + per-joint
  // cap is the same budget SafeGravityCompensationController::update() applies to
  // its own safety torque.
  tau = collision_avoidance::scaleAndClampTorque(tau, collision_scale_, collision_tau_max_);

  // The world drops non-finite pairs individually, so reaching here with a
  // non-finite sum means something upstream (dq, a Jacobian) went bad in a way
  // the per-pair guards did not catch. Drop the whole contribution rather than
  // poisoning the impedance torque; the joint reflexes still run. Checked AFTER
  // the budget because std::clamp propagates NaN rather than filtering it.
  if (!tau.allFinite()) {
    if (!collision_nan_fault_) {
      collision_nan_fault_ = true;
      RCLCPP_ERROR(get_node()->get_logger(),
                   "Non-finite collision-avoidance torque; contribution dropped");
    }
    return;
  }
  collision_nan_fault_ = false;
  safety_torque += tau;

  // Low-rate telemetry (10 Hz at 1 kHz control), same cycle gate as safe_gravity.
  if ((++collision_cycle_count_ % 100) == 0) {
    double max_abs_tau = 0.0;
    for (int i = 0; i < num_joints; ++i) {
      max_abs_tau = std::max(max_abs_tau, std::abs(tau(i)));
    }
    publishCollisionState_(collision_world_.minGap(), contacts.size(), max_abs_tau);
  }
}

void JointFollowerController::publishCollisionState_(double min_gap, size_t active_contacts,
                                                     double max_abs_tau)
{
  // RT-safe: non-blocking trylock (drop this 10 Hz sample if contended) and
  // snprintf into the preallocated buffer -- no std::string/std::to_string heap
  // traffic on the RT thread.
  if (!collision_state_rt_publisher_ || !collision_state_rt_publisher_->trylock()) {
    return;
  }
  std::snprintf(collision_state_buf_.data(), collision_state_buf_.size(),
                "min_gap=%.4f active=%zu max_tau=%.3f cross_arm=%s pairs=%zu",
                min_gap, active_contacts, max_abs_tau,
                collision_world_.crossArmEnabled() ? "on" : "off",
                collision_world_.pairCount());
  // assign() reuses the capacity reserved in on_configure (no reallocation).
  collision_state_rt_publisher_->msg_.data.assign(collision_state_buf_.data());
  collision_state_rt_publisher_->unlockAndPublish();
}

void JointFollowerController::computeSafetyReflex_(
  const Eigen::Ref<const Eigen::VectorXd> & values,
  const Eigen::Ref<const Eigen::VectorXd> & lower_limit,
  const Eigen::Ref<const Eigen::VectorXd> & upper_limit,
  bool invert_lower,
  Eigen::Ref<Eigen::VectorXd> safety_torques,
  double margin,
  double k,
  const std::string & item_name)
{
  // Direct port of polymetis's computeSafetyReflex (franka_panda_client.cpp:382-456).
  // invert_lower flips the sign of the lower limit; used for velocities, where the
  // config supplies one symmetric magnitude for both the upper and lower bound.
  const double lower_sign = invert_lower ? -1.0 : 1.0;

  // item_name is one of the three keys prepopulated in on_configure (W2), so the
  // operator[] accesses below never insert (no heap allocation in the RT path).
  bool constraint_triggered = false;
  const int n = static_cast<int>(values.size());
  for (int i = 0; i < n; ++i) {
    const double upper_violation = values(i) - upper_limit(i);
    const double lower_violation = lower_sign * lower_limit(i) - values(i);

    // Hard-limit check (polymetis: throws std::runtime_error here, relying on its
    // automatic-recovery reconnect loop in run()). Labs has no equivalent
    // supervising loop around this ros2_control update(), so a throw/shutdown here
    // would be a harder, less-controlled failure mode than intended -- we log
    // (edge-triggered, like polymetis's active_constraints_map_) but do not stop.
    // The repulsive spring below keeps growing linearly with penetration past this
    // point regardless, which is the actual safety action.
    if (upper_violation > 0.0 || lower_violation > 0.0) {
      constraint_triggered = true;
      if (!active_safety_constraints_[item_name]) {
        active_safety_constraints_[item_name] = true;
        RCLCPP_WARN(get_node()->get_logger(),
                    "Safety limits exceeded: type=\"%s\" dim=%d limits=[%f, %f] value=%f",
                    item_name.c_str(), i, lower_sign * lower_limit(i), upper_limit(i),
                    values(i));
      }
    }

    // Soft-limit feedback (the actual repulsive spring): proportional to how far
    // the value has penetrated the margin band ahead of the limit. At
    // value == limit - margin the force is exactly zero; it grows linearly with
    // penetration, continuing to grow past the hard limit itself (matches
    // franka_panda_client.cpp:441-448 exactly, including the if/elif -- a DOF can
    // only be penalized from one side per cycle).
    if (safety_controller_active_) {
      if (upper_violation > -margin) {
        safety_torques(i) -= k * (margin + upper_violation);
      } else if (lower_violation > -margin) {
        safety_torques(i) += k * (margin + lower_violation);
      }
    }
  }

  if (!constraint_triggered && active_safety_constraints_[item_name]) {
    active_safety_constraints_[item_name] = false;
    RCLCPP_INFO(get_node()->get_logger(), "Safety limits no longer violated: \"%s\"",
                item_name.c_str());
  }
}

bool JointFollowerController::readPreviousDesiredTorque_(Vector7d & tau_j_d) const
{
  const auto robot_state_interface = std::find_if(
    state_interfaces_.cbegin(), state_interfaces_.cend(), [this](const auto & interface) {
      return interface.get_name() == robot_state_interface_name_;
    });
  if (robot_state_interface == state_interfaces_.cend()) {
    return false;
  }

  const auto value = robot_state_interface->get_optional();
  if (!value.has_value()) {
    return false;
  }

  auto * buffer_ptr =
    bitCast<realtime_tools::RealtimeBuffer<franka::RobotState> *>(value.value());
  if (buffer_ptr == nullptr) {
    return false;
  }

  const auto * robot_state = buffer_ptr->readFromRT();
  if (robot_state == nullptr) {
    return false;
  }

  for (int i = 0; i < num_joints; ++i) {
    tau_j_d(i) = robot_state->tau_J_d.at(i);
  }
  return true;
}

auto JointFollowerController::clampTorque_(const Vector7d & tau) const -> Vector7d
{
  if (!enable_torque_clamp_) {
    return tau;
  }

  Vector7d clamped;
  for (int i = 0; i < num_joints; ++i) {
    clamped(i) = std::clamp(tau(i), -torque_limits_(i), torque_limits_(i));
  }
  return clamped;
}

Eigen::Matrix<double, 7, 7> JointFollowerController::calculateDamping_(
  const Eigen::Matrix<double, 6, 7> & jacobian,
  const Eigen::Matrix<double, 7, 7> & /*stiffness*/)
{
  Eigen::Matrix<double, 7, 7> Kd =
    jacobian.transpose() * cartesian_damping_.asDiagonal() * jacobian;
  Kd.diagonal() += d_gains_;
  return Kd;
}

bool JointFollowerController::validateGains_(
  const std::vector<double> & gains,
  const std::string & gains_name)
{
  if (gains.empty()) {
    RCLCPP_FATAL(get_node()->get_logger(), "%s parameter not set", gains_name.c_str());
    return false;
  }

  if (gains.size() != static_cast<uint>(num_joints)) {
    RCLCPP_FATAL(get_node()->get_logger(), "%s should be of size %d but is of size %ld",
                 gains_name.c_str(), num_joints, gains.size());
    return false;
  }

  return true;
}

void JointFollowerController::updateJointStates_()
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

bool JointFollowerController::initializeMotionGenerator_(
  const TargetJointState * target, bool target_fresh, const rclcpp::Time & time)
{
  if (!target_fresh) {
    // Only send a warning once every 10 seconds in order not to spam the log
    RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 10 * 1000,
                         "Waiting for valid joint states...");
    return false;
  }

  Vector7d q_goal;
  updateJointStates_();
  for (int i = 0; i < num_joints; ++i) {
    q_goal(i) = target->positions[i];
  }
  RCLCPP_INFO(get_node()->get_logger(), "q_goal of motion generator: [%f, %f, %f, %f, %f, %f, %f]",
              q_goal(0), q_goal(1), q_goal(2), q_goal(3), q_goal(4), q_goal(5), q_goal(6));

  const double motion_generator_speed_factor = 0.2;
  // reset() in place -- no heap allocation in the control path (W3).
  motion_generator_.reset(motion_generator_speed_factor, q_, q_goal);
  start_time_ = time;
  return true;
}

void JointFollowerController::latchFault_(const char * reason)
{
  // Edge-triggered: only called once, on the false->true fault transition, so the
  // error logs a single line (RT-safe pattern, like safe_gravity's nan_active_).
  fault_latched_ = true;
  RCLCPP_ERROR(get_node()->get_logger(),
               "Target watchdog fault (%s): holding position; deactivate/reactivate to recover",
               reason);
}

void JointFollowerController::publishSyncState_(const std::string & state)
{
  if (state == current_state_) {
    return;
  }
  // RT-safe (W5): non-blocking trylock. If the publish is contended this cycle,
  // leave current_state_ unchanged so the next cycle re-attempts the transition
  // (a state change is never silently dropped). Any token != "FOLLOWING" reads as
  // "not following" to the controller-coordinator.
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
PLUGINLIB_EXPORT_CLASS(franka_follower_controllers::JointFollowerController,
                       controller_interface::ControllerInterface)
