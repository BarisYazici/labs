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

// Guards the W3 refactor of MotionGenerator: the heap-allocated per-activation
// `make_unique<MotionGenerator>` inside the 1 kHz update() was replaced by a
// preallocated value member re-seeded via reset(). These tests assert reset()
// produces a BIT-IDENTICAL trajectory to the constructor (EXPECT_DOUBLE_EQ), so
// the motion-profile math is provably unchanged, and that reset() is reusable
// (the old in-place `dq_max_ *= speed_factor` could not be re-applied).

#include <Eigen/Core>
#include <gtest/gtest.h>
#include <rclcpp/duration.hpp>

#include "franka_follower_controllers/motion_generator.hpp"

namespace
{
using Vector7d = MotionGenerator::Vector7d;

// Compares two generators' outputs over a dense time sweep, bit-for-bit.
void expectIdenticalTrajectory(MotionGenerator & a, MotionGenerator & b, double t_end)
{
  for (double t = 0.0; t <= t_end; t += 0.01) {
    const auto ra = a.getDesiredJointPositions(rclcpp::Duration::from_seconds(t));
    const auto rb = b.getDesiredJointPositions(rclcpp::Duration::from_seconds(t));
    ASSERT_EQ(ra.second, rb.second) << "motion_finished flag differs at t=" << t;
    for (int i = 0; i < 7; ++i) {
      EXPECT_DOUBLE_EQ(ra.first(i), rb.first(i)) << "differs at t=" << t << " joint " << i;
    }
  }
}
}  // namespace

TEST(MotionGenerator, ResetMatchesConstructor)
{
  Vector7d q_start;
  q_start << 0.0, -0.3, 0.1, -1.5, 0.2, 1.0, 0.4;
  Vector7d q_goal;
  q_goal << 0.5, -0.1, -0.2, -1.2, 0.0, 1.3, 0.8;
  const double speed = 0.2;

  MotionGenerator ctor_gen(speed, q_start, q_goal);
  MotionGenerator reset_gen;
  reset_gen.reset(speed, q_start, q_goal);

  expectIdenticalTrajectory(ctor_gen, reset_gen, 10.0);
}

TEST(MotionGenerator, ResetIsReusable)
{
  // A second reset() on the same instance must reproduce a fresh construction --
  // guards against the old in-place `*= speed_factor` that could not be re-applied.
  Vector7d q_start;
  q_start << 0.1, 0.2, 0.3, -1.0, 0.0, 1.1, 0.5;
  Vector7d q_goal1;
  q_goal1 << 0.4, 0.0, 0.1, -1.3, 0.2, 1.2, 0.6;
  Vector7d q_goal2;
  q_goal2 << -0.2, 0.3, -0.1, -0.9, 0.1, 1.0, 0.7;
  const double speed = 0.3;

  MotionGenerator gen(speed, q_start, q_goal1);
  gen.reset(speed, q_start, q_goal2);  // reuse the same instance
  MotionGenerator fresh(speed, q_start, q_goal2);

  expectIdenticalTrajectory(gen, fresh, 8.0);
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
