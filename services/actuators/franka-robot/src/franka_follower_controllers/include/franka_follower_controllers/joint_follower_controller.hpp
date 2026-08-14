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

#pragma once

#include "franka_follower_controllers/collision_avoidance.hpp"
#include "franka_follower_controllers/motion_generator.hpp"
#include <Eigen/Eigen>
#include <controller_interface/controller_interface.hpp>
#include <franka/model.h>
#include <franka_semantic_components/franka_robot_model.hpp>
#include <realtime_tools/realtime_buffer.hpp>
#include <realtime_tools/realtime_publisher.hpp>
#include <array>
#include <atomic>
#include <map>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/string.hpp>
#include <string>
#include <vector>

using CallbackReturn =
  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

namespace franka_follower_controllers
{

/**
 * Controller to move the robot to a desired joint position.
 */
class JointFollowerController
  : public controller_interface::ControllerInterface {
public:
  using Vector7d = Eigen::Matrix<double, 7, 1>;
  using Vector6d = Eigen::Matrix<double, 6, 1>;
  [[nodiscard]] controller_interface::InterfaceConfiguration
  command_interface_configuration() const override;
  [[nodiscard]] controller_interface::InterfaceConfiguration
  state_interface_configuration() const override;
  controller_interface::return_type
  update(const rclcpp::Time & time, const rclcpp::Duration & period) override;
  CallbackReturn on_init() override;
  CallbackReturn
  on_configure(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn
  on_activate(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn
  on_deactivate(const rclcpp_lifecycle::State & previous_state) override;

protected:
  std::string arm_id_;
  //  Explicit interface prefix, e.g. "left" -> left_fr3v2_joint1/effort. Empty
  //  (the default) falls back to the node namespace, which is how the single-arm
  //  fr3_droid stack has always resolved it. Same semantics as
  //  SafeGravityCompensationController::arm_prefix_: the "_" is appended here.
  std::string arm_prefix_;
  std::string namespace_prefix_;
  std::string robot_description_;
  std::string robot_state_interface_name_;
  std::string target_joint_states_topic_name_;
  const int num_joints = 7;
  Vector7d q_;
  Vector7d dq_;
  Vector7d tau_filtered_;   // Last filtered command, retained for logging/debugging.
  Vector7d torque_limits_;  // DROID/Polymetis effort clamp before libfranka post-processing.
  Vector7d k_gains_;          // joint null-space stiffness Kq (DROID default_Kq)
  Vector7d d_gains_;          // joint null-space damping  Kqd (DROID default_Kqd)
  Vector6d cartesian_stiffness_;  // task-space Kx (DROID default_Kx), mapped via Jᵀ Kx J
  Vector6d cartesian_damping_;    // task-space Kxd (DROID default_Kxd), mapped via Jᵀ Kxd J
  // Frame the Jacobian is queried at (kFlange for the default "tcp" and for
  // "flange"/"panda_link8"/"fr3_link8"; kJoint7/kEndEffector for A/B). See
  // parseJacobianFrame() in the .cpp for the mapping and provenance.
  franka::Frame jacobian_frame_{franka::Frame::kFlange};
  // True when jacobian_frame == "tcp": the kFlange Jacobian is shifted to the
  // panda_hand_tcp point (flange + tcp_z_offset_ along flange +z) before use,
  // for exact DROID/polymetis parity. See calculateTauDGains_ for the math.
  bool apply_tcp_offset_{true};
  double tcp_z_offset_{0.1034};
  // Commanded-torque low-pass cutoff [Hz]. DROID/polymetis ran libfranka's 100 Hz
  // torque LPF (robot->control(..., cutoff)); franka_hardware's effort path applies
  // torque-rate limiting but not that LPF, so we replicate it here using tau_J_d as
  // the previous desired torque, just like libfranka control_loop.cpp. Set >=1000
  // to disable.
  double torque_lpf_cutoff_hz_{100.0};
  bool enable_torque_clamp_{true};
  bool sync_after_activation_{false};
  bool move_to_start_position_finished_{false};
  bool motion_generator_initialized_{false};
  rclcpp::Time start_time_;
  // Held by value (preallocated) and re-seeded in place via reset(), so no heap
  // allocation happens inside the 1 kHz update() (W3). Only valid after
  // initializeMotionGenerator_ has run (guarded by motion_generator_initialized_).
  MotionGenerator motion_generator_;
  // Coriolis feedforward: libfranka auto-compensates GRAVITY in torque mode but NOT
  // Coriolis/centrifugal terms. Without this, those torques are an uncompensated
  // disturbance the PD must fight during motion (rough/sluggish tracking). DROID's
  // HybridJointImpedanceControl added the same term, so this is dataset-faithful.
  std::unique_ptr<franka_semantic_components::FrankaRobotModel> franka_robot_model_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr
    target_joint_state_subscriber_ = nullptr;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_publisher_;
  // RT-safe state publisher (W5): trylock + background thread, so a state
  // transition published from update() never blocks/allocates on the RT thread.
  std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::String>>
    state_rt_publisher_;
  // "INACTIVE", "SYNCING", "FOLLOWING", "HOLDING", "FAULT_HOLD". Only tracks the
  // last SUCCESSFULLY published token (advanced by publishSyncState_ after a
  // successful trylock) so a contended cycle re-attempts the transition. Any
  // token != "FOLLOWING" reads as "not following" to the controller-coordinator.
  std::string current_state_{"INACTIVE"};

  // --- Target joint state (C3: RT-safe single-producer/single-consumer) -------
  // Written by jointStateCallback_ on the executor thread (writeFromNonRT) and
  // read once per update() (readFromRT); replaces the previously torn read of
  // target_joint_state_ / target_joint_state_valid_ / the stamp.
  struct TargetJointState {
    std::array<double, 7> positions{{0, 0, 0, 0, 0, 0, 0}};
    // message header stamp (staleness is judged in update()). Pinned to
    // RCL_ROS_TIME to match the controller-clock `time` it is subtracted from
    // (a clock-type mismatch would throw from rclcpp::Time::operator-).
    rclcpp::Time stamp{int64_t{0}, RCL_ROS_TIME};
    bool valid{false};    // a finite, correctly-sized target has been received
  };
  realtime_tools::RealtimeBuffer<TargetJointState> target_buffer_;
  // Gate: ignore targets that arrive before activation / after deactivation.
  // Replaces the previous last_target_joint_state_time_ == 0 gate.
  std::atomic<bool> accepting_targets_{false};
  // Controller-clock time of the last on_activate; used for the pre-first-target
  // grace window (W1/W7) before a fault is declared.
  rclcpp::Time activation_time_;
  // Stale-target timeout, read from the `max_time_diff` parameter once in
  // on_configure (was the local max_time_diff in the old
  // validateTargetJointState_). Also the pre-first-target grace window. Default
  // value (0.5 s) matches the declared parameter default, so behavior is
  // unchanged when the parameter is left at its default.
  rclcpp::Duration max_time_diff_{rclcpp::Duration::from_seconds(0.5)};
  // Latched watchdog fault (C1). Once set, update() commands a safe impedance
  // hold at q_fault_hold_ and publishes "FAULT_HOLD"; it does NOT auto-resume on
  // a new target. Cleared only by on_deactivate/on_activate (coordinator recovery
  // deactivates + reactivates the controller). Edge-triggered log via latchFault_.
  bool fault_latched_{false};
  Vector7d q_fault_hold_;   // frozen safe-hold goal captured at the fault edge
  // Edge-trigger for the torque-LPF previous-torque read failure (C2), so the
  // fallback logs once instead of every 1 kHz cycle.
  bool lpf_read_fault_{false};

  // --- Client-side safety controller (DROID/polymetis parity) ---
  // Ported from polymetis's franka_panda_client.cpp: checkStateLimits() (~lines
  // 305-364) runs client-side at 1 kHz on top of whatever torque the policy/
  // impedance law computes, adding a repulsive spring near (a) a cartesian
  // workspace box, (b) joint position limits, (c) joint velocity limits. Labs
  // lacked this layer entirely (no z-floor cushion, no j7 velocity damper/
  // position spring) -- this is the fix. Defaults below are the DROID
  // production values from polymetis/conf/robot_client/franka_hardware.yaml.
  bool safety_controller_active_{true};
  Eigen::Vector3d cartesian_pos_upper_{1.0, 0.4, 1.0};
  Eigen::Vector3d cartesian_pos_lower_{0.1, -0.4, -0.05};
  Vector7d joint_pos_upper_;   // set in on_configure ([2.80,1.66,2.80,-0.17,2.80,4.52,2.80]; J6 is FR3, not DROID/PANDA)
  Vector7d joint_pos_lower_;   // set in on_configure ([-2.80,-1.66,-2.80,-2.97,-2.80,0.54,-2.80]; J6 is FR3, not DROID/PANDA)
  Vector7d joint_vel_safety_limit_;  // set in on_configure; the polymetis
                                      // safety-reflex velocity threshold
                                      // (DROID: [2.075]*4 + [2.51]*3).
  double margin_cartesian_pos_{0.05};
  double margin_joint_pos_{0.2};
  double margin_joint_vel_{0.5};
  double k_cartesian_pos_{200.0};
  double k_joint_pos_{50.0};
  double k_joint_vel_{20.0};
  // Edge-triggered warn-once state, mirroring polymetis's active_constraints_map_
  // (checkStateLimits/computeSafetyReflex) so a sustained violation doesn't spam
  // the log every 1 kHz cycle.
  std::map<std::string, bool> active_safety_constraints_;

  // --- Capsule collision avoidance (fr3_mobile_duo) ---------------------------
  // The cartesian box above is a DROID/polymetis artefact of an upright, single-
  // arm rig: an axis-aligned box in the arm's own base frame. On the fr3_duo
  // carriage each arm is bolted at ~52 deg off the carriage vertical facing the
  // other arm, so that box describes neither the reachable workspace nor the two
  // hazards that actually exist (the other arm, and the spine column standing
  // behind both). cartesian_box_active_ therefore gates ONLY the box -- the joint
  // position/velocity reflexes stay unconditional, exactly as before -- and the
  // capsule repeller below replaces it. Default true + collision disabled keeps
  // fr3_droid bit-identical without touching its YAML.
  bool cartesian_box_active_{true};
  bool collision_avoidance_enabled_{false};
  // Config asked for the cross-arm half. cross_arm_active_ is what the RT path
  // actually honours: it drops to false if the other arm's model interfaces
  // could not be assigned at activation, so the arm keeps its spine-column
  // protection instead of refusing to run.
  bool collision_cross_arm_requested_{false};
  bool cross_arm_active_{false};
  bool cross_arm_assign_fault_{false};   // edge-trigger, logs once
  bool cross_arm_read_fault_{false};     // edge-trigger for a non-finite other-arm read
  bool collision_nan_fault_{false};      // edge-trigger for a non-finite collision torque
  // Second robot model, bound to <other_arm_prefix>/robot_model + /robot_state.
  // ros2_control STATE interfaces are non-exclusive and this deployment runs ONE
  // controller_manager over all three hardware components, so a controller may
  // read the sibling arm's model (joint_state_broadcaster already spans all
  // three). Only ever constructed when the cross-arm half is configured.
  std::unique_ptr<franka_semantic_components::FrankaRobotModel> franka_robot_model_other_;
  collision_avoidance::CollisionWorld collision_world_;
  // Authority budget on the SUMMED repulsion torque. capsuleReflex saturates each
  // PAIR, but this world has ~97 pairs and dozens can be active at once, so the
  // sum needs its own bound -- same "(3) scale, (4) clamp" stage
  // SafeGravityCompensationController applies to its safety torque. Defaults
  // match that controller's safety_scale / tau_safety_max.
  double collision_scale_{0.2};
  // Zero-initialised rather than left indeterminate: configureCollisionAvoidance_
  // always fills it before the feature can run, so if this value were ever read it
  // would mean a path that skipped configure -- and a zero cap is the safe
  // direction (no repulsion) rather than a garbage torque bound.
  Vector7d collision_tau_max_{Vector7d::Zero()};
  // Per-frame scratch, refreshed in place each cycle (no allocation). Only the
  // frames the capsule tables actually reference are written.
  collision_avoidance::FramePoses own_frame_poses_;
  collision_avoidance::FrameJacobians own_frame_jacobians_;
  collision_avoidance::FramePoses other_frame_poses_;
  // Low-rate telemetry for the repeller (10 Hz, cycle-gated), on its OWN topic:
  // ~/state carries the coordinator's FOLLOWING/HOLDING contract and must not be
  // multiplexed. Same RT discipline as
  // SafeGravityCompensationController::publishSafetyState_ -- non-blocking
  // trylock plus snprintf into a preallocated buffer, no heap on the RT thread.
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr collision_state_publisher_;
  std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::String>>
    collision_state_rt_publisher_;
  std::array<char, 160> collision_state_buf_;
  uint64_t collision_cycle_count_{0};

  Vector7d computeSafetyTorque_();
  // Reads the collision_avoidance.* parameter tree and builds collision_world_.
  // Returns false on a config error (fails the configure transition rather than
  // activating a repeller that silently protects nothing).
  bool configureCollisionAvoidance_();
  // Adds the capsule repulsion torque into `safety_torque`. No-op when the
  // feature is disabled, which is why fr3_droid's torque is untouched.
  void addCollisionAvoidanceTorque_(Vector7d & safety_torque);
  // 10 Hz repeller telemetry on ~/collision_state. RT-safe (trylock + snprintf).
  void publishCollisionState_(double min_gap, size_t active_contacts, double max_abs_tau);
  void computeSafetyReflex_(
    const Eigen::Ref<const Eigen::VectorXd> & values,
    const Eigen::Ref<const Eigen::VectorXd> & lower_limit,
    const Eigen::Ref<const Eigen::VectorXd> & upper_limit,
    bool invert_lower,
    Eigen::Ref<Eigen::VectorXd> safety_torques,
    double margin,
    double k,
    const std::string & item_name);

  Vector7d calculateTauDGains_(const Vector7d & q_goal);
  bool readPreviousDesiredTorque_(Vector7d & tau_j_d) const;
  Vector7d clampTorque_(const Vector7d & tau) const;
  virtual Eigen::Matrix<double, 7, 7> calculateDamping_(
    const Eigen::Matrix<double, 6, 7> & jacobian,
    const Eigen::Matrix<double, 7, 7> & stiffness);
  bool validateGains_(
    const std::vector<double> & gains,
    const std::string & gains_name);
  bool initializeMotionGenerator_(
    const TargetJointState * target, bool target_fresh, const rclcpp::Time & time);
  void updateJointStates_();
  void jointStateCallback_(const sensor_msgs::msg::JointState & msg);
  void publishSyncState_(const std::string & state);
  // Edge-triggered latch of the watchdog fault (logs once). See fault_latched_.
  void latchFault_(const char * reason);
};

} // namespace franka_follower_controllers
