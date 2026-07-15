// Copyright (c) 2023 Franka Robotics GmbH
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

#include <array>
#include <utility>

#include <Eigen/Core>
#include <rclcpp/duration.hpp>
/**
 * An example showing how to generate a joint pose motion to a goal position.
 * Adapted from: Wisama Khalil and Etienne Dombre. 2002. Modeling,
 * Identification and Control of Robots (Kogan Page Science Paper edition).
 */
class MotionGenerator {
public:
  using Vector7d = Eigen::Matrix<double, 7, 1>;
  /**
   * Creates a new MotionGenerator instance for a target q.
   *
   * @param[in] speed_factor General speed factor in range (0, 1].
   * @param[in] q_start Start joint positions.
   * @param[in] q_goal Target joint positions.
   */
  MotionGenerator(
    double speed_factor, const Vector7d & q_start,
    const Vector7d & q_goal);

  /**
   * Default-constructs an unconfigured generator. reset() must be called before
   * getDesiredJointPositions(). Exists so a MotionGenerator can be held by value
   * (preallocated) and re-seeded in place, instead of being heap-allocated inside
   * the 1 kHz control loop.
   */
  MotionGenerator() = default;

  /**
   * Re-seed the trajectory in place (no heap allocation), for a new start/goal.
   * Shares the exact same math as the constructor: scales the base velocity /
   * acceleration limits by speed_factor and recomputes the synchronized profile.
   *
   * @param[in] speed_factor General speed factor in range (0, 1].
   * @param[in] q_start Start joint positions.
   * @param[in] q_goal Target joint positions.
   */
  void reset(double speed_factor, const Vector7d & q_start, const Vector7d & q_goal);

  /**
   * Sends joint position calculations
   *
   * @param[in] robot_state Current state of the robot.
   * @param[in] trajectory_time Amount of time, that has passed since the start
   * of the trajectory.
   *
   * @return Joint positions to use inside a control loop and a boolean
   * indicating whether the motion is finished.
   */
  std::pair<Vector7d, bool>
  getDesiredJointPositions(const rclcpp::Duration & trajectory_time);

private:
  using Vector7i = Eigen::Matrix<int, 7, 1>;

  bool calculateDesiredValues(double time, Vector7d *delta_q_d) const;
  void calculateSynchronizedValues();

  static constexpr double kDeltaQMotionFinished = 1e-6;
  static const int kJoints = 7;

  // Base (unscaled) velocity / acceleration limits. reset() multiplies these by
  // speed_factor. Defined out-of-line (motion_generator.cpp) so the constructor
  // and reset() both start from the same numbers -- the previous in-place `*=`
  // on the member could not be re-applied on a second reset().
  static const Vector7d kDqMax;        // in m/s
  static const Vector7d kDdqMaxStart;  // in m/s^2
  static const Vector7d kDdqMaxGoal;   // in m/s^2

  Vector7d q_start_;
  Vector7d delta_q_;

  Vector7d dq_max_sync_;
  Vector7d t_1_sync_;
  Vector7d t_2_sync_;
  Vector7d t_f_sync_;
  Vector7d q_1_;

  double time_ = 0.0;

  Vector7d dq_max_;        // = speed_factor * kDqMax        (set in reset())
  Vector7d ddq_max_start_; // = speed_factor * kDdqMaxStart  (set in reset())
  Vector7d ddq_max_goal_;  // = speed_factor * kDdqMaxGoal   (set in reset())
};
