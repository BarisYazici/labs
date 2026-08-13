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

#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <gtest/gtest.h>

#include "franka_follower_controllers/collision_avoidance.hpp"

namespace ca = franka_follower_controllers::collision_avoidance;

namespace
{
constexpr double kTol = 1e-9;

// The REAL fr3_duo mount numbers (franka_description @ 72baf5b,
// robots/fr3_duo/fr3_duo_mount/kinematics.yaml). Hard-coded here on purpose:
// these tests exist to catch a transcription or convention error in exactly
// these values, so they must not be read back from the same YAML the shipped
// config reads.
const Eigen::Vector3d kLeftXyz(0.0369, 0.05018, 0.050885);
const Eigen::Vector3d kLeftRpy(-0.89334809, -0.17456074, -0.46334506);
const Eigen::Vector3d kRightXyz(0.0369, -0.05018, 0.050885);
const Eigen::Vector3d kRightRpy(0.89334809, -0.17456074, 0.46334506);

Eigen::Isometry3d mountLeft() { return ca::isometryFromXyzRpy(kLeftXyz, kLeftRpy); }
Eigen::Isometry3d mountRight() { return ca::isometryFromXyzRpy(kRightXyz, kRightRpy); }

// Identity poses for every canonical frame: a capsule's frame-local endpoints
// then ARE its base-frame endpoints, which keeps the geometry in these tests
// hand-checkable without an FR3 forward-kinematics model.
ca::FramePoses identityPoses()
{
  ca::FramePoses poses;
  for (auto & p : poses) {
    p = Eigen::Matrix4d::Identity();
  }
  return poses;
}

ca::FrameJacobians zeroJacobians()
{
  ca::FrameJacobians jacs;
  for (auto & j : jacs) {
    j = ca::Matrix6x7d::Zero();
  }
  return jacs;
}

// Pure translational Jacobian: joint i moves the frame along world axis
// (i mod 3). Enough to exercise J_p^T F without a real arm.
ca::FrameJacobians translationJacobians()
{
  ca::FrameJacobians jacs = zeroJacobians();
  for (auto & j : jacs) {
    for (int c = 0; c < 7; ++c) {
      j(c % 3, c) = 1.0;
    }
  }
  return jacs;
}

ca::CapsuleSpec capsule(const std::string & name, int frame, const Eigen::Vector3d & a,
                        const Eigen::Vector3d & b, double r)
{
  ca::CapsuleSpec c;
  c.name = name;
  c.frame = frame;
  c.p_a = a;
  c.p_b = b;
  c.radius = r;
  return c;
}

ca::StaticCapsule obstacle(const std::string & name, const Eigen::Vector3d & a,
                           const Eigen::Vector3d & b, double r)
{
  ca::StaticCapsule o;
  o.name = name;
  o.p_a = a;
  o.p_b = b;
  o.radius = r;
  return o;
}
}  // namespace

// ---------------------------------------------------------------------------
// rpy convention + the constant carriage transform
// ---------------------------------------------------------------------------

TEST(RotationFromRpy, ComposesZYXInThatOrder)
{
  const double r = 0.3;
  const double p = -0.7;
  const double y = 1.1;
  const Eigen::Matrix3d expected =
    (Eigen::AngleAxisd(y, Eigen::Vector3d::UnitZ()).toRotationMatrix() *
     Eigen::AngleAxisd(p, Eigen::Vector3d::UnitY()).toRotationMatrix() *
     Eigen::AngleAxisd(r, Eigen::Vector3d::UnitX()).toRotationMatrix());
  EXPECT_TRUE(ca::rotationFromRpy(r, p, y).isApprox(expected, kTol));
  // Order matters: the reversed composition must NOT accidentally agree.
  const Eigen::Matrix3d reversed =
    (Eigen::AngleAxisd(r, Eigen::Vector3d::UnitX()).toRotationMatrix() *
     Eigen::AngleAxisd(p, Eigen::Vector3d::UnitY()).toRotationMatrix() *
     Eigen::AngleAxisd(y, Eigen::Vector3d::UnitZ()).toRotationMatrix());
  EXPECT_FALSE(ca::rotationFromRpy(r, p, y).isApprox(reversed, 1e-6));
}

TEST(MountTransform, RightArmBaseSeenFromLeftArmBase)
{
  const Eigen::Isometry3d T_left_from_right = mountLeft().inverse() * mountRight();

  // Hand-computed reference: the origin of the RIGHT arm's base frame expressed
  // in the LEFT arm's base frame is R_left^T * (t_right - t_left). The two mount
  // corners differ only in y (+/-0.05018) and in the sign of roll/yaw, so
  // t_right - t_left = (0, -0.10036, 0) in mount_link coordinates.
  const Eigen::Vector3d d_mount = kRightXyz - kLeftXyz;
  ASSERT_TRUE(d_mount.isApprox(Eigen::Vector3d(0.0, -0.10036, 0.0), 1e-12));
  const Eigen::Vector3d expected =
    ca::rotationFromRpy(kLeftRpy.x(), kLeftRpy.y(), kLeftRpy.z()).transpose() * d_mount;
  EXPECT_TRUE(T_left_from_right.translation().isApprox(expected, kTol));

  // Numeric value pinned so a future edit to the mount numbers has to be
  // deliberate: 0.10036 m of separation, seen mostly along the left arm's -y/-z.
  EXPECT_NEAR(T_left_from_right.translation().x(), 0.044174, 1e-6);
  EXPECT_NEAR(T_left_from_right.translation().y(), -0.050204, 1e-6);
  EXPECT_NEAR(T_left_from_right.translation().z(), -0.074836, 1e-6);
  EXPECT_NEAR(T_left_from_right.translation().norm(), 0.10036, 1e-6);

  // The bases are rigid on one carriage, so the two directions are exact inverses.
  const Eigen::Isometry3d T_right_from_left = mountRight().inverse() * mountLeft();
  EXPECT_TRUE((T_left_from_right * T_right_from_left).isApprox(Eigen::Isometry3d::Identity(), kTol));

  // Mirror symmetry of the rig: the left arm's base seen from the right arm has
  // the same numbers with y flipped.
  EXPECT_NEAR(T_right_from_left.translation().x(), 0.044174, 1e-6);
  EXPECT_NEAR(T_right_from_left.translation().y(), 0.050204, 1e-6);
  EXPECT_NEAR(T_right_from_left.translation().z(), -0.074836, 1e-6);
}

TEST(MountTransform, MountedArmsAreTiltedFiftyTwoDegrees)
{
  // Sanity fence on the rpy convention itself: the arms are known to stand ~52
  // deg off the carriage vertical. A wrong composition order lands elsewhere.
  const Eigen::Vector3d z_in_mount =
    ca::rotationFromRpy(kLeftRpy.x(), kLeftRpy.y(), kLeftRpy.z()) * Eigen::Vector3d::UnitZ();
  EXPECT_NEAR(std::acos(z_in_mount.z()) * 180.0 / M_PI, 51.882, 1e-2);
}

// ---------------------------------------------------------------------------
// static obstacle placement
// ---------------------------------------------------------------------------

TEST(TransformCapsule, SpineColumnLandsInTheArmBaseFrame)
{
  // The shipped spine capsule (mount_link frame) -- see the YAML derivation.
  const ca::StaticCapsule in_mount = obstacle(
    "spine_column_yp", Eigen::Vector3d(-0.25375, 0.07525, -1.000),
    Eigen::Vector3d(-0.25375, 0.07525, 1.061), 0.156);

  const Eigen::Isometry3d T_left_from_mount = mountLeft().inverse();
  const ca::StaticCapsule in_arm = ca::transformCapsule(T_left_from_mount, in_mount);

  // Round-tripping back through the mount transform must reproduce the input.
  const ca::StaticCapsule back = ca::transformCapsule(mountLeft(), in_arm);
  EXPECT_TRUE(back.p_a.isApprox(in_mount.p_a, kTol));
  EXPECT_TRUE(back.p_b.isApprox(in_mount.p_b, kTol));
  EXPECT_EQ(back.radius, in_mount.radius);
  EXPECT_EQ(in_arm.name, "spine_column_yp");

  // A rigid transform preserves the capsule's length, so the swept extent the
  // YAML derivation asks for cannot be silently lost in the frame change.
  EXPECT_NEAR((in_arm.p_b - in_arm.p_a).norm(), (in_mount.p_b - in_mount.p_a).norm(), kTol);
  // Swept column extent z in [-0.95, 1.011] over the full 0..0.85 m lift travel,
  // each end extended by one activation_distance (0.05) -> 2.061 m of capsule.
  EXPECT_NEAR((in_arm.p_b - in_arm.p_a).norm(), 2.061, 1e-12);

  // The column stands BEHIND the arms: the left arm base origin (which is the
  // origin of `in_arm`'s frame) must be clear of the capsule surface. Distance
  // from the arm base origin to the column axis, in mount coordinates, is the
  // in-plane distance because the axis is vertical there.
  const double axis_dist =
    std::hypot(kLeftXyz.x() - (-0.25375), kLeftXyz.y() - 0.07525);
  EXPECT_GT(axis_dist - 0.156, 0.0) << "arm base sits inside the modelled column";
}

// ---------------------------------------------------------------------------
// cross-arm repulsion
// ---------------------------------------------------------------------------

TEST(CollisionWorld, ConfigureRejectsBadGeometryAndGains)
{
  ca::CollisionWorld world;
  std::string err;
  const std::vector<ca::CapsuleSpec> own{
    capsule("a", 0, Eigen::Vector3d::Zero(), Eigen::Vector3d(0, 0, 0.2), 0.05)};

  ca::Gains g;
  g.activation_distance = 0.0;
  EXPECT_FALSE(world.configure(own, {}, {}, Eigen::Isometry3d::Identity(), g, {}, &err));
  EXPECT_NE(err.find("activation_distance"), std::string::npos);

  g = ca::Gains{};
  g.stiffness = -1.0;
  EXPECT_FALSE(world.configure(own, {}, {}, Eigen::Isometry3d::Identity(), g, {}, &err));

  g = ca::Gains{};
  const std::vector<ca::CapsuleSpec> bad_radius{
    capsule("a", 0, Eigen::Vector3d::Zero(), Eigen::Vector3d(0, 0, 0.2), 0.0)};
  EXPECT_FALSE(world.configure(bad_radius, {}, {}, Eigen::Isometry3d::Identity(), g, {}, &err));

  const std::vector<ca::CapsuleSpec> bad_frame{
    capsule("a", ca::kNumFrames, Eigen::Vector3d::Zero(), Eigen::Vector3d(0, 0, 0.2), 0.05)};
  EXPECT_FALSE(world.configure(bad_frame, {}, {}, Eigen::Isometry3d::Identity(), g, {}, &err));

  const std::vector<ca::CapsuleSpec> dupes{
    capsule("a", 0, Eigen::Vector3d::Zero(), Eigen::Vector3d(0, 0, 0.2), 0.05),
    capsule("a", 1, Eigen::Vector3d::Zero(), Eigen::Vector3d(0, 0, 0.2), 0.05)};
  EXPECT_FALSE(world.configure(dupes, {}, {}, Eigen::Isometry3d::Identity(), g, {}, &err));

  // An obstacle sharing a cross-arm capsule name would make exclusions ambiguous.
  EXPECT_FALSE(world.configure(own, own,
                               {obstacle("a", Eigen::Vector3d::Zero(),
                                         Eigen::Vector3d(0, 0, 1.0), 0.1)},
                               Eigen::Isometry3d::Identity(), g, {}, &err));

  // An exclusion naming something that does not exist is a typo, not a no-op.
  EXPECT_FALSE(world.configure(own, own, {}, Eigen::Isometry3d::Identity(), g,
                               {{"a", "nope"}}, &err));
  EXPECT_FALSE(world.configure(own, own, {}, Eigen::Isometry3d::Identity(), g,
                               {{"nope", "a"}}, &err));

  EXPECT_TRUE(world.configure(own, own, {}, Eigen::Isometry3d::Identity(), g, {{"a", "a"}}, &err))
    << err;
}

TEST(CollisionWorld, PairsAndFrameListsArePrecomputed)
{
  ca::CollisionWorld world;
  std::string err;
  const std::vector<ca::CapsuleSpec> own{
    capsule("u", 1, Eigen::Vector3d::Zero(), Eigen::Vector3d(0, 0, 0.2), 0.05),
    capsule("v", 1, Eigen::Vector3d::Zero(), Eigen::Vector3d(0, 0.2, 0), 0.05),
    capsule("w", 4, Eigen::Vector3d::Zero(), Eigen::Vector3d(0.2, 0, 0), 0.05)};
  const std::vector<ca::CapsuleSpec> other{
    capsule("p", 7, Eigen::Vector3d::Zero(), Eigen::Vector3d(0, 0, 0.2), 0.05)};
  const std::vector<ca::StaticCapsule> obs{
    obstacle("col", Eigen::Vector3d(1, 0, -1), Eigen::Vector3d(1, 0, 1), 0.1)};

  ASSERT_TRUE(world.configure(own, other, obs, Eigen::Isometry3d::Identity(), ca::Gains{},
                              {{"v", "col"}}, &err))
    << err;
  // 3 own x (1 cross-arm + 1 obstacle) - 1 exclusion
  EXPECT_EQ(world.pairCount(), 5u);
  EXPECT_EQ(world.otherArmBodyCount(), 1);
  // Frames 1 and 4 are used by the own table; frame 1 is shared by two capsules
  // and must be listed once (this is what stops the controller from querying
  // libfranka twice for the same frame).
  EXPECT_EQ(world.ownFramesUsed(), (std::vector<int>{1, 4}));
  EXPECT_EQ(world.otherFramesUsed(), (std::vector<int>{7}));
  EXPECT_EQ(world.otherBodyNames(), (std::vector<std::string>{"p", "col"}));
}

// Builds a minimal two-arm scene where the two arms hold one capsule each and
// the bases are `separation` apart along the shared x axis (no rotation), so the
// geometry is hand-checkable.
struct FacingArms
{
  ca::CollisionWorld left;
  ca::CollisionWorld right;
  double separation{0.0};

  void build(double sep, double gap_between_surfaces, double radius, const ca::Gains & g)
  {
    separation = sep;
    // Each arm's capsule is a short vertical segment at a distance from its own
    // base along +x, chosen so the surface gap is exactly gap_between_surfaces.
    const double reach = 0.5 * (sep - gap_between_surfaces - 2.0 * radius);
    const std::vector<ca::CapsuleSpec> own{
      capsule("tool", 0, Eigen::Vector3d(reach, 0, -0.1), Eigen::Vector3d(reach, 0, 0.1), radius)};

    Eigen::Isometry3d T_l_from_r = Eigen::Isometry3d::Identity();
    // The right arm's base sits at +x with its own +x pointing back at the left.
    T_l_from_r.translation() = Eigen::Vector3d(sep, 0, 0);
    T_l_from_r.linear() =
      Eigen::AngleAxisd(M_PI, Eigen::Vector3d::UnitZ()).toRotationMatrix();

    std::string err;
    ASSERT_TRUE(left.configure(own, own, {}, T_l_from_r, g, {}, &err)) << err;
    ASSERT_TRUE(right.configure(own, own, {}, T_l_from_r.inverse(), g, {}, &err)) << err;
    left.setCrossArmEnabled(true);
    right.setCrossArmEnabled(true);
  }
};

TEST(CollisionWorld, CrossArmForcesAreEqualAndOpposite)
{
  ca::Gains g;
  g.stiffness = 100.0;
  g.activation_distance = 0.05;
  g.damping = 0.0;  // isolate the spring; damping is exercised separately

  FacingArms arms;
  arms.build(/*sep=*/1.0, /*gap_between_surfaces=*/0.02, /*radius=*/0.06, g);

  const auto poses = identityPoses();
  const auto jacs = translationJacobians();
  arms.left.updateOwn(poses, jacs);
  arms.left.updateOther(poses);
  arms.right.updateOwn(poses, jacs);
  arms.right.updateOther(poses);

  const auto & cl = arms.left.computeRepulsion(ca::Vector7d::Zero());
  const auto & cr = arms.right.computeRepulsion(ca::Vector7d::Zero());
  ASSERT_EQ(cl.size(), 1u);
  ASSERT_EQ(cr.size(), 1u);

  EXPECT_NEAR(cl[0].gap, 0.02, 1e-12);
  EXPECT_NEAR(cr[0].gap, 0.02, 1e-12);
  EXPECT_NEAR(cl[0].force.norm(), cr[0].force.norm(), 1e-12);
  EXPECT_NEAR(cl[0].force.norm(), g.stiffness * (g.activation_distance - 0.02), 1e-12);

  // Each half is expressed in its OWN base frame; both must push their arm AWAY
  // from the other. The left arm's -x and the right arm's -x are antiparallel in
  // the shared carriage frame, which is exactly the equal-and-opposite property.
  EXPECT_TRUE(cl[0].force.normalized().isApprox(-Eigen::Vector3d::UnitX(), 1e-9));
  EXPECT_TRUE(cr[0].force.normalized().isApprox(-Eigen::Vector3d::UnitX(), 1e-9));

  // Same statement in one common frame: map the right arm's force into the left
  // arm's base frame and it is the negative of the left arm's force.
  Eigen::Isometry3d T_l_from_r = Eigen::Isometry3d::Identity();
  T_l_from_r.translation() = Eigen::Vector3d(arms.separation, 0, 0);
  T_l_from_r.linear() = Eigen::AngleAxisd(M_PI, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  const Eigen::Vector3d right_force_in_left = T_l_from_r.linear() * cr[0].force;
  EXPECT_TRUE(right_force_in_left.isApprox(-cl[0].force, 1e-9));

  // The right arm's own closest point, mapped into the left arm's frame, must
  // land exactly one centreline distance (gap + both radii) from the left arm's
  // closest point, along the outward normal -- i.e. both instances agreed on
  // WHERE the near miss is, not just on how hard to push.
  const double centreline_distance = 0.02 + 2 * 0.06;
  EXPECT_TRUE((T_l_from_r * cr[0].point)
                .isApprox(cl[0].point - cl[0].force.normalized() * centreline_distance, 1e-9));
}

TEST(CollisionWorld, ForceIsZeroBeyondActivationAndSaturatesInside)
{
  ca::Gains g;
  g.stiffness = 100.0;
  g.activation_distance = 0.05;
  g.damping = 0.0;

  const auto poses = identityPoses();
  const auto jacs = translationJacobians();

  {  // gap larger than d_active -> no contact at all
    FacingArms arms;
    arms.build(1.0, 0.08, 0.06, g);
    arms.left.updateOwn(poses, jacs);
    arms.left.updateOther(poses);
    EXPECT_TRUE(arms.left.computeRepulsion(ca::Vector7d::Zero()).empty());
    EXPECT_NEAR(arms.left.minGap(), 0.08, 1e-12);
  }
  {  // just inside d_active -> active, with a vanishing force (continuous at the
     // edge, so a capsule drifting across the threshold cannot step-kick the arm).
     // The exact `gap == d_active` boundary is not asserted here: the geometry is
     // built by subtraction, so which side of the strict `gap < d_active` test it
     // lands on at exactly the threshold is a rounding artefact of the fixture,
     // not of the reflex (safety_reflex's own tests pin that boundary).
    FacingArms arms;
    arms.build(1.0, 0.05 - 1e-6, 0.06, g);
    arms.left.updateOwn(poses, jacs);
    arms.left.updateOther(poses);
    const auto & c = arms.left.computeRepulsion(ca::Vector7d::Zero());
    ASSERT_EQ(c.size(), 1u);
    EXPECT_NEAR(c[0].force.norm(), g.stiffness * 1e-6, 1e-9);
  }
  {  // deep penetration -> saturated at k * 2 * d_active, never more
    // gap >= -2*radius keeps the two axes from crossing over each other, which
    // is the range the FacingArms construction is valid on.
    FacingArms arms;
    arms.build(1.0, -0.10, 0.06, g);
    arms.left.updateOwn(poses, jacs);
    arms.left.updateOther(poses);
    const auto & c = arms.left.computeRepulsion(ca::Vector7d::Zero());
    ASSERT_EQ(c.size(), 1u);
    EXPECT_NEAR(c[0].force.norm(), g.stiffness * 2.0 * g.activation_distance, 1e-9);
  }
}

TEST(CollisionWorld, DampingIsBracketedByZeroAndTheSpring)
{
  // Replicates SafeGravityCompensationController's coefficient clamp exactly:
  // coeff = force_magnitude - kd * v_n, clamped to [0, force_magnitude]. So the
  // damper can only ever SUBTRACT (when the arm is already retreating) and can
  // never invert the repeller into an attractor.
  ca::Gains g;
  g.stiffness = 100.0;
  g.activation_distance = 0.05;
  g.damping = 50.0;

  FacingArms arms;
  arms.build(1.0, 0.02, 0.06, g);
  const auto poses = identityPoses();
  const auto jacs = translationJacobians();
  arms.left.updateOwn(poses, jacs);
  arms.left.updateOther(poses);

  const double spring = g.stiffness * (g.activation_distance - 0.02);

  // Joint 0 drives the point along +x, i.e. INTO the other arm (the normal is
  // -x), so a positive dq(0) is an approach: v_n < 0, coeff > force_magnitude,
  // clamped back to the spring value.
  ca::Vector7d dq_in = ca::Vector7d::Zero();
  dq_in(0) = 1.0;
  {
    const auto & approaching = arms.left.computeRepulsion(dq_in);
    ASSERT_EQ(approaching.size(), 1u);
    EXPECT_NEAR(approaching[0].force.norm(), spring, 1e-12);
  }

  // Mild retreat: force is reduced but still repelling.
  ca::Vector7d dq_slow = ca::Vector7d::Zero();
  dq_slow(0) = -0.01;
  {
    const auto & slow = arms.left.computeRepulsion(dq_slow);
    ASSERT_EQ(slow.size(), 1u);
    EXPECT_LT(slow[0].force.norm(), spring);
    EXPECT_GT(slow[0].force.dot(-Eigen::Vector3d::UnitX()), 0.0);
  }

  // Fast retreat: the coefficient clamps at zero rather than going negative.
  ca::Vector7d dq_out = ca::Vector7d::Zero();
  dq_out(0) = -100.0;
  {
    const auto & retreating = arms.left.computeRepulsion(dq_out);
    ASSERT_EQ(retreating.size(), 1u);
    EXPECT_NEAR(retreating[0].force.norm(), 0.0, 1e-12);
    EXPECT_GE(retreating[0].force.dot(-Eigen::Vector3d::UnitX()), 0.0);
  }
}

TEST(CollisionWorld, ExcludedPairsProduceNothing)
{
  ca::Gains g;
  g.stiffness = 100.0;
  g.activation_distance = 0.05;
  g.damping = 0.0;

  const std::vector<ca::CapsuleSpec> own{
    capsule("tool", 0, Eigen::Vector3d(0.4, 0, -0.1), Eigen::Vector3d(0.4, 0, 0.1), 0.06)};
  // Bases 0.92 m apart, facing: the two tools sit 0.12 m apart centreline to
  // centreline, i.e. a surface gap of exactly 0 -> comfortably active.
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.translation() = Eigen::Vector3d(0.92, 0, 0);
  T.linear() = Eigen::AngleAxisd(M_PI, Eigen::Vector3d::UnitZ()).toRotationMatrix();

  const auto poses = identityPoses();
  const auto jacs = translationJacobians();

  ca::CollisionWorld included;
  ca::CollisionWorld excluded;
  std::string err;
  ASSERT_TRUE(included.configure(own, own, {}, T, g, {}, &err)) << err;
  ASSERT_TRUE(excluded.configure(own, own, {}, T, g, {{"tool", "tool"}}, &err)) << err;
  included.setCrossArmEnabled(true);
  excluded.setCrossArmEnabled(true);

  included.updateOwn(poses, jacs);
  included.updateOther(poses);
  excluded.updateOwn(poses, jacs);
  excluded.updateOther(poses);

  EXPECT_EQ(included.computeRepulsion(ca::Vector7d::Zero()).size(), 1u);
  EXPECT_EQ(excluded.pairCount(), 0u);
  EXPECT_TRUE(excluded.computeRepulsion(ca::Vector7d::Zero()).empty());
}

TEST(CollisionWorld, CrossArmCanBeDisabledWithoutLosingStaticObstacles)
{
  ca::Gains g;
  g.stiffness = 100.0;
  g.activation_distance = 0.05;
  g.damping = 0.0;

  const std::vector<ca::CapsuleSpec> own{
    capsule("tool", 0, Eigen::Vector3d(0.4, 0, -0.1), Eigen::Vector3d(0.4, 0, 0.1), 0.06)};
  const std::vector<ca::StaticCapsule> obs{
    obstacle("col", Eigen::Vector3d(0.4, 0.15, -1.0), Eigen::Vector3d(0.4, 0.15, 1.0), 0.07)};
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.translation() = Eigen::Vector3d(0.92, 0, 0);
  T.linear() = Eigen::AngleAxisd(M_PI, Eigen::Vector3d::UnitZ()).toRotationMatrix();

  ca::CollisionWorld world;
  std::string err;
  ASSERT_TRUE(world.configure(own, own, obs, T, g, {}, &err)) << err;

  const auto poses = identityPoses();
  const auto jacs = translationJacobians();
  world.updateOwn(poses, jacs);
  world.updateOther(poses);

  world.setCrossArmEnabled(true);
  EXPECT_EQ(world.computeRepulsion(ca::Vector7d::Zero()).size(), 2u);

  // Fail-safe path: the other arm's model interfaces went missing at activation.
  // The column repeller must survive that.
  world.setCrossArmEnabled(false);
  const auto & c = world.computeRepulsion(ca::Vector7d::Zero());
  ASSERT_EQ(c.size(), 1u);
  EXPECT_EQ(world.otherBodyNames()[static_cast<size_t>(c[0].other_body)], "col");
  // Column at +y relative to the tool -> push along -y.
  EXPECT_TRUE(c[0].force.normalized().isApprox(-Eigen::Vector3d::UnitY(), 1e-9));
}

TEST(CollisionWorld, StaticObstacleTorqueUsesThePointJacobian)
{
  ca::Gains g;
  g.stiffness = 100.0;
  g.activation_distance = 0.05;
  g.damping = 0.0;

  const std::vector<ca::CapsuleSpec> own{
    capsule("tool", 0, Eigen::Vector3d(0.4, 0, -0.1), Eigen::Vector3d(0.4, 0, 0.1), 0.06)};
  const std::vector<ca::StaticCapsule> obs{
    obstacle("col", Eigen::Vector3d(0.4, 0.15, -1.0), Eigen::Vector3d(0.4, 0.15, 1.0), 0.07)};

  ca::CollisionWorld world;
  std::string err;
  ASSERT_TRUE(world.configure(own, {}, obs, Eigen::Isometry3d::Identity(), g, {}, &err)) << err;
  world.updateOwn(identityPoses(), translationJacobians());
  const auto & c = world.computeRepulsion(ca::Vector7d::Zero());
  ASSERT_EQ(c.size(), 1u);

  // With a purely translational Jacobian the point Jacobian is the frame
  // Jacobian's linear block, so tau = J_p^T F is a plain re-indexing of F.
  ca::Vector7d tau = ca::Vector7d::Zero();
  tau.noalias() += c[0].point_jacobian.transpose() * c[0].force;
  const double fy = c[0].force.y();
  EXPECT_NEAR(tau(1), fy, 1e-12);
  EXPECT_NEAR(tau(4), fy, 1e-12);
  EXPECT_NEAR(tau(0), c[0].force.x(), 1e-12);
  EXPECT_TRUE(tau.allFinite());
}

TEST(CollisionWorld, DegenerateOverlapProducesNoNaN)
{
  ca::Gains g;
  g.stiffness = 100.0;
  g.activation_distance = 0.05;
  g.damping = 20.0;

  // Two capsules with COINCIDENT centrelines (the pathological case where the
  // b->a direction is undefined) plus a zero-length capsule.
  const std::vector<ca::CapsuleSpec> own{
    capsule("seg", 0, Eigen::Vector3d(0, 0, -0.1), Eigen::Vector3d(0, 0, 0.1), 0.06),
    capsule("pt", 0, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), 0.05)};
  const std::vector<ca::StaticCapsule> obs{
    obstacle("same", Eigen::Vector3d(0, 0, -0.1), Eigen::Vector3d(0, 0, 0.1), 0.06),
    obstacle("point", Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), 0.05)};

  ca::CollisionWorld world;
  std::string err;
  ASSERT_TRUE(world.configure(own, own, obs, Eigen::Isometry3d::Identity(), g, {}, &err)) << err;
  world.setCrossArmEnabled(true);
  world.updateOwn(identityPoses(), translationJacobians());
  world.updateOther(identityPoses());

  ca::Vector7d dq = ca::Vector7d::Constant(1.5);
  const auto & c = world.computeRepulsion(dq);
  EXPECT_FALSE(c.empty());
  ca::Vector7d tau = ca::Vector7d::Zero();
  for (const auto & contact : c) {
    EXPECT_TRUE(contact.force.allFinite());
    EXPECT_TRUE(contact.point.allFinite());
    EXPECT_TRUE(contact.point_jacobian.allFinite());
    EXPECT_LE(contact.force.norm(), g.stiffness * 2.0 * g.activation_distance + 1e-9);
    tau.noalias() += contact.point_jacobian.transpose() * contact.force;
  }
  EXPECT_TRUE(tau.allFinite());
  EXPECT_TRUE(std::isfinite(world.minGap()));
}

TEST(CollisionWorld, NonFinitePosesAreDroppedNotPropagated)
{
  ca::Gains g;
  g.stiffness = 100.0;
  g.activation_distance = 0.05;
  g.damping = 0.0;

  const std::vector<ca::CapsuleSpec> own{
    capsule("tool", 0, Eigen::Vector3d(0.4, 0, -0.1), Eigen::Vector3d(0.4, 0, 0.1), 0.06)};
  const std::vector<ca::CapsuleSpec> other{
    capsule("tool", 1, Eigen::Vector3d(0.4, 0, -0.1), Eigen::Vector3d(0.4, 0, 0.1), 0.06)};
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.translation() = Eigen::Vector3d(0.92, 0, 0);
  T.linear() = Eigen::AngleAxisd(M_PI, Eigen::Vector3d::UnitZ()).toRotationMatrix();

  ca::CollisionWorld world;
  std::string err;
  ASSERT_TRUE(world.configure(own, other, {}, T, g, {}, &err)) << err;
  world.setCrossArmEnabled(true);

  // Clean inputs first, otherwise "empty" below would prove nothing.
  world.updateOwn(identityPoses(), translationJacobians());
  world.updateOther(identityPoses());
  ASSERT_EQ(world.computeRepulsion(ca::Vector7d::Zero()).size(), 1u);

  auto poisoned = identityPoses();
  poisoned[1](0, 3) = std::numeric_limits<double>::quiet_NaN();
  world.updateOwn(identityPoses(), translationJacobians());
  world.updateOther(poisoned);
  EXPECT_TRUE(world.computeRepulsion(ca::Vector7d::Zero()).empty());

  // Same for the own side.
  auto poisoned_jacs = translationJacobians();
  poisoned_jacs[0](2, 3) = std::numeric_limits<double>::infinity();
  world.updateOwn(identityPoses(), poisoned_jacs);
  world.updateOther(identityPoses());
  EXPECT_TRUE(world.computeRepulsion(ca::Vector7d::Zero()).empty());
}

// ---------------------------------------------------------------------------
// authority budget on the SUMMED torque
// ---------------------------------------------------------------------------

TEST(ScaleAndClampTorque, CapsEachJointAndPreservesDirection)
{
  const ca::Vector7d tau_max =
    (ca::Vector7d() << 20.0, 20.0, 20.0, 20.0, 3.0, 3.0, 3.0).finished();

  // A sum far above cap/scale on every joint, mixed signs. 303 Nm is the worst
  // single-joint value the swept-configuration study actually produced.
  ca::Vector7d huge;
  huge << 303.0, -280.0, 150.0, -195.0, 44.0, -61.0, 88.0;
  const ca::Vector7d capped = ca::scaleAndClampTorque(huge, 0.2, tau_max);
  for (int i = 0; i < 7; ++i) {
    EXPECT_NEAR(std::abs(capped(i)), tau_max(i), 1e-12) << "joint " << i;
    // Direction preserved per joint -- the clamp must never flip a push.
    EXPECT_GT(capped(i) * huge(i), 0.0) << "joint " << i;
  }

  // Below the cap the scale is the only effect (pure linear attenuation).
  ca::Vector7d small;
  small << 10.0, -10.0, 5.0, -5.0, 1.0, -1.0, 0.5;
  EXPECT_TRUE(ca::scaleAndClampTorque(small, 0.2, tau_max).isApprox(0.2 * small, 1e-12));

  // scale == 0 is a hard off switch.
  EXPECT_TRUE(ca::scaleAndClampTorque(huge, 0.0, tau_max).isZero(0.0));

  // Non-finite input is PROPAGATED, not silently zeroed: the caller owns the
  // single non-finite guard and must be able to see the fault.
  ca::Vector7d poisoned = small;
  poisoned(3) = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(ca::scaleAndClampTorque(poisoned, 0.2, tau_max).allFinite());
}

TEST(CollisionWorld, ManySimultaneousContactsAreBoundedByTheBudget)
{
  // The defect this guards: capsuleReflex saturates each PAIR at k*2*d_active,
  // but nothing bounds the SUM. Build a pathological scene -- 8 own capsules all
  // deeply penetrating 8 obstacles, i.e. 64 saturated pairs at once -- and check
  // that the raw sum really does blow past the joint limits while the budgeted
  // torque lands exactly on the cap.
  ca::Gains g;
  g.stiffness = 200.0;
  g.activation_distance = 0.05;
  g.damping = 0.0;

  // Eight own capsules stacked 1 mm apart in y, eight obstacles 50 mm away in y.
  // Every centreline distance is ~0.05 against a 0.16 m combined radius, so all
  // 64 pairs are past the spring saturation individually.
  std::vector<ca::CapsuleSpec> own;
  std::vector<ca::StaticCapsule> obs;
  for (int i = 0; i < 8; ++i) {
    const double y_own = 0.001 * i;
    const double y_obs = 0.05 + 0.001 * i;
    own.push_back(capsule("own" + std::to_string(i), 0, Eigen::Vector3d(0.4, y_own, 0.0),
                          Eigen::Vector3d(0.5, y_own, 0.0), 0.08));
    obs.push_back(obstacle("obs" + std::to_string(i), Eigen::Vector3d(0.4, y_obs, 0.0),
                           Eigen::Vector3d(0.5, y_obs, 0.0), 0.08));
  }

  ca::CollisionWorld world;
  std::string err;
  ASSERT_TRUE(world.configure(own, {}, obs, Eigen::Isometry3d::Identity(), g, {}, &err)) << err;
  world.updateOwn(identityPoses(), translationJacobians());
  const auto & contacts = world.computeRepulsion(ca::Vector7d::Zero());
  ASSERT_EQ(contacts.size(), 64u);

  ca::Vector7d raw = ca::Vector7d::Zero();
  for (const auto & c : contacts) {
    raw.noalias() += c.point_jacobian.transpose() * c.force;
  }
  const ca::Vector7d tau_max =
    (ca::Vector7d() << 20.0, 20.0, 20.0, 20.0, 3.0, 3.0, 3.0).finished();
  // Sanity: the unbudgeted sum is genuinely dangerous, not a strawman.
  EXPECT_GT(raw.cwiseAbs().maxCoeff(), 10.0 * tau_max.minCoeff());

  const ca::Vector7d budgeted = ca::scaleAndClampTorque(raw, 0.2, tau_max);
  for (int i = 0; i < 7; ++i) {
    EXPECT_LE(std::abs(budgeted(i)), tau_max(i) + 1e-12) << "joint " << i;
    if (std::abs(raw(i)) > 1e-12) {
      EXPECT_GE(budgeted(i) * raw(i), 0.0) << "joint " << i;
    }
  }
}

TEST(CollisionWorld, FailedReconfigureLeavesTheWorldInertNotInconsistent)
{
  // configure() rewrites the index arrays as it goes, so a late `return fail(...)`
  // on a RE-configure used to leave longer/shorter arrays reachable through a
  // still-true configured_ -- an out-of-bounds read in computeRepulsion.
  ca::Gains g;
  const std::vector<ca::CapsuleSpec> big{
    capsule("a", 0, Eigen::Vector3d::Zero(), Eigen::Vector3d(0, 0, 0.2), 0.05),
    capsule("b", 0, Eigen::Vector3d::Zero(), Eigen::Vector3d(0, 0.2, 0), 0.05),
    capsule("c", 0, Eigen::Vector3d::Zero(), Eigen::Vector3d(0.2, 0, 0), 0.05)};
  const std::vector<ca::StaticCapsule> obs{
    obstacle("col", Eigen::Vector3d(0, 0, -1), Eigen::Vector3d(0, 0, 1), 0.1)};

  ca::CollisionWorld world;
  std::string err;
  ASSERT_TRUE(world.configure(big, big, obs, Eigen::Isometry3d::Identity(), g, {}, &err)) << err;
  ASSERT_TRUE(world.configured());
  ASSERT_GT(world.pairCount(), 0u);

  // Re-configure with a SMALLER own table that fails late (unknown exclusion).
  const std::vector<ca::CapsuleSpec> small{
    capsule("a", 0, Eigen::Vector3d::Zero(), Eigen::Vector3d(0, 0, 0.2), 0.05)};
  EXPECT_FALSE(world.configure(small, small, obs, Eigen::Isometry3d::Identity(), g,
                               {{"a", "does_not_exist"}}, &err));
  EXPECT_FALSE(world.configured());
  world.updateOwn(identityPoses(), translationJacobians());
  world.updateOther(identityPoses());
  EXPECT_TRUE(world.computeRepulsion(ca::Vector7d::Zero()).empty());
}

TEST(CollisionWorld, RepeatedCyclesDoNotGrowTheContactBuffer)
{
  // Guards the RT no-allocation contract: contacts_ is reserved to the pair count
  // in configure() and only cleared afterwards, so its capacity must never move.
  ca::Gains g;
  g.stiffness = 100.0;
  g.activation_distance = 0.05;
  g.damping = 20.0;

  const std::vector<ca::CapsuleSpec> own{
    capsule("tool", 0, Eigen::Vector3d(0.4, 0, -0.1), Eigen::Vector3d(0.4, 0, 0.1), 0.06),
    capsule("wrist", 0, Eigen::Vector3d(0.3, 0, -0.1), Eigen::Vector3d(0.3, 0, 0.1), 0.06)};
  const std::vector<ca::StaticCapsule> obs{
    obstacle("col", Eigen::Vector3d(0.4, 0.15, -1.0), Eigen::Vector3d(0.4, 0.15, 1.0), 0.07)};

  ca::CollisionWorld world;
  std::string err;
  ASSERT_TRUE(world.configure(own, own, obs, Eigen::Isometry3d::Identity(), g, {}, &err)) << err;
  world.setCrossArmEnabled(true);
  world.updateOwn(identityPoses(), translationJacobians());
  world.updateOther(identityPoses());

  world.computeRepulsion(ca::Vector7d::Zero());
  const size_t capacity = world.contacts().capacity();
  ASSERT_GE(capacity, world.pairCount());
  for (int i = 0; i < 1000; ++i) {
    world.computeRepulsion(ca::Vector7d::Constant(0.01 * i));
  }
  EXPECT_EQ(world.contacts().capacity(), capacity);
}
