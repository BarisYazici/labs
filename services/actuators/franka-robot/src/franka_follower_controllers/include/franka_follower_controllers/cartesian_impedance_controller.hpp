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

#include <Eigen/Eigen>
#include <atomic>
#include <controller_interface/controller_interface.hpp>
#include <franka_semantic_components/franka_robot_model.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <realtime_tools/realtime_buffer.hpp>
#include <realtime_tools/realtime_publisher.hpp>
#include <std_msgs/msg/string.hpp>
#include <string>
#include <vector>

using CallbackReturn =
  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

namespace franka_follower_controllers
{

/**
 * Task-space Cartesian impedance controller (effort interface, 1 kHz), the
 * DROID-faithful counterpart to JointFollowerController.
 *
 * This is the opt-in "cartesian_pose" path described in the DROID-vs-labs
 * control-alignment analysis. Where the JointFollowerController takes joint
 * targets (post mujoco-IK) and zero-order
 * holds them between 15 Hz ticks, this controller takes the ABSOLUTE Cartesian
 * EE pose the policy produced and realizes it with polymetis-style task-space
 * impedance plus an internal 1 kHz setpoint interpolation, so the motion the
 * policy expects to be tracked smoothly is actually tracked smoothly (no joint
 * staircase, no Python IK on this path).
 *
 * Control law (1 kHz, gravity auto-compensated by libfranka, same as the joint
 * follower):
 *     x_err   = [ p_active - p_cur ;  axisangle(q_active * q_cur^{-1}) ]   (base frame)
 *     xdot    = J * dq_filtered                                            (base-frame twist)
 *     tau_task = Jᵀ (Kx ⊙ x_err - Kxd ⊙ xdot)
 *     tau_ns   = (I - Jᵀ (Jᵀ)^pinv) (Kq ⊙ (q_ref - q) - Kqd ⊙ dq_filtered)
 *     tau      = tau_task + tau_ns + coriolis
 * followed by the same 100 Hz commanded-torque LPF as the joint follower.
 *
 * Interface contract with the Python node (must match both sides):
 *   topic  : <target_pose_topic_name> (relative -> /{ns}/policy/target_pose)
 *   type   : geometry_msgs/msg/PoseStamped
 *   frame  : robot base (fr3_link0); position [m], orientation quaternion
 *   QoS    : BEST_EFFORT, KEEP_LAST(1), VOLATILE (matches target_joint_state)
 *   the controller interpolates internally; no velocities are sent.
 */
class CartesianImpedanceController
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

private:
  std::string arm_id_;
  std::string namespace_prefix_;
  std::string target_pose_topic_name_;
  const int num_joints = 7;

  // Measured state (filled every update from the state interfaces).
  Vector7d q_;
  Vector7d dq_;
  Vector7d dq_filtered_;
  Vector7d tau_filtered_;   // LPF state for the commanded-torque low-pass

  // Gains. Cartesian Kx/Kxd are the dominant task-space impedance; k_gains_/
  // d_gains_ (Kq/Kqd) are the small joint null-space terms (reused from the
  // joint follower config so both paths share the same numbers).
  Vector6d cartesian_stiffness_;   // task-space Kx  (DROID default_Kx)
  Vector6d cartesian_damping_;     // task-space Kxd (DROID default_Kxd)
  Vector7d k_gains_;               // joint null-space stiffness Kq
  Vector7d d_gains_;               // joint null-space damping  Kqd
  Vector7d q_ref_;                 // null-space reference posture

  double k_alpha_{0.99};           // velocity LPF coefficient (same as joint follower)
  double torque_lpf_cutoff_hz_{100.0};
  double watchdog_timeout_{0.5};   // [s] stale-target timeout (matches joint follower)
  double interp_time_constant_{0.067};  // [s] 1 kHz setpoint filter time constant
  double nullspace_pinv_damping_{0.2};  // damping for the Jᵀ pseudo-inverse

  // ---- Interpolated active setpoint (advanced every 1 kHz cycle) -----------
  // The setpoint we actually track. It chases the latest received target via a
  // first-order (exponential) filter so the raw ~15 Hz pose stream never reaches
  // the impedance law as a step. Initialized to the measured EE pose on
  // activation so there is no jump.
  Eigen::Vector3d p_active_;
  Eigen::Quaterniond q_active_;

  // ---- Latest received target (C4/W6: RT-safe, mutex removed from RT path) ----
  // Written by poseCallback_ on the executor thread (writeFromNonRT) and read once
  // per update() (readFromRT). Stored as plain doubles (not Eigen types) so the
  // heap-held buffer struct has no extended-alignment requirement. `stamp` is the
  // controller-clock arrival time (the pose stream may not stamp headers -- see
  // poseCallback_), matching the previous last_target_time_ watchdog semantics.
  struct TargetPose {
    double px{0.0}, py{0.0}, pz{0.0};
    double qw{1.0}, qx{0.0}, qy{0.0}, qz{0.0};
    // Controller-clock arrival time. Pinned to RCL_ROS_TIME to match the `time`
    // it is subtracted from in update() (mismatch would throw from operator-).
    rclcpp::Time stamp{int64_t{0}, RCL_ROS_TIME};
    bool have{false};                       // a valid pose has been received
  };
  realtime_tools::RealtimeBuffer<TargetPose> target_buffer_;

  // ---- Lifecycle / safety flags --------------------------------------------
  bool setpoint_initialized_{false};        // active setpoint seeded from current pose
  // Latched watchdog fault (C1). Once set, update() freezes the active setpoint
  // (holds the last commanded pose) and publishes "FAULT_HOLD"; does NOT auto-
  // resume. Cleared only by on_activate/on_deactivate. Edge-triggered log.
  bool fault_latched_{false};

  std::unique_ptr<franka_semantic_components::FrankaRobotModel> franka_robot_model_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr
    target_pose_subscriber_ = nullptr;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_publisher_;
  // RT-safe state publisher (W5): trylock + background thread.
  std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::String>>
    state_rt_publisher_;
  // "INACTIVE", "HOLDING", "FOLLOWING", "FAULT_HOLD". Only tracks the last
  // successfully published token (see publishSyncState_).
  std::string current_state_{"INACTIVE"};

  Vector7d computeTorque_(const Eigen::Vector3d & p_cur,
                          const Eigen::Quaterniond & q_cur,
                          const Eigen::Matrix<double, 6, 7> & J,
                          const Vector7d & coriolis);
  void advanceSetpoint_(double dt, bool have, const Eigen::Vector3d & p_tgt,
                        const Eigen::Quaterniond & q_tgt);
  void poseCallback_(const geometry_msgs::msg::PoseStamped & msg);
  void updateJointStates_();
  bool readCurrentPose_(Eigen::Vector3d & p_cur, Eigen::Quaterniond & q_cur);
  bool validateGains_(const std::vector<double> & gains, const std::string & name, std::size_t expected);
  void publishSyncState_(const std::string & state);
};

}  // namespace franka_follower_controllers
