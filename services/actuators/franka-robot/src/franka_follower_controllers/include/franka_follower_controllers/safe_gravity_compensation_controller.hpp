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
#include <array>
#include <atomic>
#include <controller_interface/controller_interface.hpp>
#include <cstdint>
#include <franka/model.h>
#include <franka_semantic_components/franka_robot_model.hpp>
#include <map>
#include <memory>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <rclcpp/rclcpp.hpp>
#include <realtime_tools/realtime_publisher.hpp>
#include <std_msgs/msg/string.hpp>
#include <string>
#include <vector>

using CallbackReturn =
  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

namespace franka_follower_controllers
{

/**
 * SafeGravityCompensationController
 *
 * The arm free-floats on libfranka's internal gravity compensation (this
 * controller commands zero torque) EXCEPT near safety boundaries, where four
 * repellers push back:
 *   a) joint-position limits,
 *   b) joint-velocity limits,
 *   c) a cartesian workspace box on the end-effector,
 *   d) self-collision between hand-rolled capsules.
 *
 * Every position-type repeller is damped, force-saturated (via the shared
 * franka_follower_controllers::safety_reflex library) and the total torque is
 * scaled (safety_scale), element-wise clamped (tau_safety_max) and low-pass
 * filtered. safety_scale == 0 ⇒ bit-identical to stock gravity comp.
 *
 * See the safe gravity-compensation repelling design notes.
 */
class SafeGravityCompensationController
  : public controller_interface::ControllerInterface {
public:
  using Vector7d = Eigen::Matrix<double, 7, 1>;
  using Vector6d = Eigen::Matrix<double, 6, 1>;
  using Matrix6x7d = Eigen::Matrix<double, 6, 7>;
  using Matrix3x7d = Eigen::Matrix<double, 3, 7>;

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
  static constexpr int num_joints = 7;

  // --- interface / naming ---
  std::string robot_type_;   // e.g. "fr3"
  std::string arm_prefix_;   // optional prefix, e.g. "" or "left_"
  std::string full_prefix_;  // arm_prefix_ + robot_type_ (joint interface prefix)

  std::unique_ptr<franka_semantic_components::FrankaRobotModel> franka_robot_model_;

  // --- measured state (refreshed each cycle) ---
  Vector7d q_;
  Vector7d dq_;

  // --- reflex gains / limits (read once in on_configure) ---
  double k_joint_pos_{50.0};
  double margin_joint_pos_{0.2};
  Vector7d joint_pos_lower_;
  Vector7d joint_pos_upper_;

  double k_joint_vel_{20.0};
  double margin_joint_vel_{0.5};
  Vector7d joint_vel_limits_;

  double k_cartesian_{200.0};
  double margin_cartesian_{0.05};
  // Matches the YAML box (follower_controllers.yaml, cartesian_pos_lower/upper
  // under safe_gravity_compensation_controller) so the YAML-absent path
  // behaves identically to the shipped configuration.
  Eigen::Vector3d cartesian_pos_lower_{0.1, -0.4, -0.05};
  Eigen::Vector3d cartesian_pos_upper_{1.0, 0.4, 1.0};

  double kd_joint_{5.0};
  double kd_cartesian_{20.0};
  double k_selfcol_{200.0};
  double kd_selfcol_{20.0};
  double d_active_{0.05};

  Vector7d tau_safety_max_;
  double lpf_cutoff_hz_{100.0};

  // Dynamic parameter: re-read cheaply each cycle from a std::atomic updated by
  // the on-set-parameters callback (RT-safe, lock-free).
  std::atomic<double> safety_scale_{0.0};
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_handle_;

  // --- self-collision capsules ---
  struct CapsuleDef {
    std::string name;
    franka::Frame frame{franka::Frame::kFlange};
    Eigen::Vector3d p_a_local{Eigen::Vector3d::Zero()};
    Eigen::Vector3d p_b_local{Eigen::Vector3d::Zero()};
    double radius{0.0};
  };
  // Per-cycle world-space cache for a capsule (preallocated in on_configure).
  struct CapsuleWorld {
    Eigen::Vector3d a0{Eigen::Vector3d::Zero()};      // world endpoint p_a
    Eigen::Vector3d a1{Eigen::Vector3d::Zero()};      // world endpoint p_b
    Eigen::Vector3d origin{Eigen::Vector3d::Zero()};  // frame origin (world)
    Matrix6x7d J{Matrix6x7d::Zero()};                 // base zero-Jacobian of frame
  };
  struct CapsulePair {
    int i{0};
    int j{0};
    std::string name;  // "selfcol nameA:nameB" (prebuilt; no string ops in update())
  };
  std::vector<CapsuleDef> capsules_;
  std::vector<CapsuleWorld> capsule_world_;  // sized == capsules_ (preallocated)
  std::vector<CapsulePair> capsule_pairs_;   // non-excluded pairs (precomputed)

  // --- torque pipeline state ---
  Vector7d tau_safety_;    // accumulator, zeroed each cycle
  Vector7d tau_filtered_;  // internal LPF state
  bool nan_active_{false}; // edge-trigger for the NaN/inf guard

  // --- observability ---
  // Edge-triggered active/release logging, prepopulated in on_configure so no
  // map insertion (heap alloc) happens in update(). Mirrors the
  // active_safety_constraints_ pattern in joint_follower_controller.cpp.
  std::map<std::string, bool> active_constraints_;
  // Release-side hysteresis (F3): a constraint only deactivates (and logs)
  // after this many consecutive inactive cycles, so noise around the strict
  // `> -margin` edge -- expected during hand-guiding, which deliberately
  // parks the arm near limits -- cannot toggle a constraint (and its log
  // line) every cycle. The activate side stays immediate. Keyed and
  // prepopulated the same way as active_constraints_ so update() never
  // inserts into the map.
  static constexpr int kConstraintReleaseCycles = 50;  // 50 ms at 1 kHz
  std::map<std::string, int> release_cycles_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr safety_state_publisher_;
  // RT-safe diagnostic publisher (W5): trylock + background thread, and the
  // message is formatted into safety_state_buf_ with snprintf (no std::string /
  // std::to_string heap allocation on the RT thread as the old path had).
  std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::String>>
    safety_state_rt_publisher_;
  std::array<char, 256> safety_state_buf_;  // preallocated snprintf scratch
  uint64_t cycle_count_{0};
  // Prebuilt constraint-name strings (F8): avoids per-cycle std::string
  // construction ("joint" + std::to_string(i+1) + "_pos") in update().
  std::array<std::string, num_joints> joint_pos_constraint_names_;
  std::array<std::string, num_joints> joint_vel_constraint_names_;

  // --- helpers ---
  void updateJointStates_();
  // Edge-triggered INFO on activate/release for a named constraint. `name` must
  // be a key already present in active_constraints_ (no allocation).
  void setConstraint_(const std::string & name, bool active);
  // Point-Jacobian (linear, 3x7) of the world point `world_point` rigidly
  // attached to a frame whose base zero-Jacobian is `J` and origin is `origin`:
  //   J_p = J_v - skew(r) * J_w ,   r = world_point - origin.
  Matrix3x7d pointJacobianLinear_(
    const Matrix6x7d & J,
    const Eigen::Vector3d & origin,
    const Eigen::Vector3d & world_point) const;
  rcl_interfaces::msg::SetParametersResult onSetParameters_(
    const std::vector<rclcpp::Parameter> & parameters);
  void publishSafetyState_(double min_gap, double max_abs_tau);
};

} // namespace franka_follower_controllers
