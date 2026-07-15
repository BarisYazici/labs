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
#include <random>

#include <Eigen/Core>
#include <gtest/gtest.h>

#include "franka_follower_controllers/safety_reflex.hpp"

namespace sr = franka_follower_controllers::safety_reflex;

namespace
{
constexpr double kTol = 1e-9;

// Explicit 3-vector helper: avoids relying on Eigen's initializer_list
// constructor being usable in copy-list-initialization of function arguments.
inline Eigen::Vector3d V(double x, double y, double z)
{
  return Eigen::Vector3d(x, y, z);
}

// Verifies that point p lies on segment [s0, s1] (parameter in [0, 1], on line).
::testing::AssertionResult pointOnSegment(const Eigen::Vector3d & p, const Eigen::Vector3d & s0,
                                          const Eigen::Vector3d & s1, double tol = 1e-9)
{
  const Eigen::Vector3d d = s1 - s0;
  const double len2 = d.squaredNorm();
  double param = 0.0;
  if (len2 > 1e-18) {
    param = (p - s0).dot(d) / len2;
  }
  if (param < -tol || param > 1.0 + tol) {
    return ::testing::AssertionFailure() << "parameter " << param << " outside [0, 1]";
  }
  const Eigen::Vector3d proj = s0 + std::clamp(param, 0.0, 1.0) * d;
  const double off = (p - proj).norm();
  if (off > tol) {
    return ::testing::AssertionFailure() << "point off segment by " << off;
  }
  return ::testing::AssertionSuccess();
}
}  // namespace

// ---------------------------------------------------------------------------
// repellingForce1D
// ---------------------------------------------------------------------------

TEST(RepellingForce1D, ZeroDeepInside)
{
  // Value at the centre of a wide band: no reflex.
  EXPECT_DOUBLE_EQ(sr::repellingForce1D(0.0, -1.0, 1.0, 0.2, 50.0), 0.0);
}

TEST(RepellingForce1D, ZeroAtMarginBoundary)
{
  // Edge choice (matches the port's strict `> -margin`): the force is exactly
  // zero at value == upper - margin and value == lower + margin, and becomes
  // nonzero only *strictly* inside the band. margin = 0.25 keeps the boundary
  // exactly representable in double so the knife-edge is deterministic.
  const double margin = 0.25;
  EXPECT_DOUBLE_EQ(sr::repellingForce1D(1.0 - margin, -1.0, 1.0, margin, 50.0), 0.0);
  EXPECT_DOUBLE_EQ(sr::repellingForce1D(-1.0 + margin, -1.0, 1.0, margin, 50.0), 0.0);
  // Just inside the boundary the reflex has engaged.
  EXPECT_LT(sr::repellingForce1D(1.0 - margin + 1e-6, -1.0, 1.0, margin, 50.0), 0.0);
}

TEST(RepellingForce1D, LinearGrowthInsideMarginUpper)
{
  const double k = 50.0, margin = 0.2, upper = 1.0, lower = -1.0;
  // At the hard limit itself, upper_violation == 0 -> force = -k * margin.
  EXPECT_NEAR(sr::repellingForce1D(upper, lower, upper, margin, k), -k * margin, kTol);
  // Halfway into the margin band: upper_violation = -margin/2.
  EXPECT_NEAR(sr::repellingForce1D(upper - margin / 2.0, lower, upper, margin, k),
              -k * (margin / 2.0), kTol);
}

TEST(RepellingForce1D, SignBothSidesPushesInterior)
{
  const double k = 50.0, margin = 0.2, upper = 1.0, lower = -1.0;
  // Near the upper limit the force is negative (pushes down toward interior).
  EXPECT_LT(sr::repellingForce1D(upper, lower, upper, margin, k), 0.0);
  // Near the lower limit the force is positive (pushes up toward interior).
  EXPECT_GT(sr::repellingForce1D(lower, lower, upper, margin, k), 0.0);
}

TEST(RepellingForce1D, SaturationPlateauUpper)
{
  const double k = 50.0, margin = 0.2, upper = 1.0, lower = -1.0;
  const double sat = k * 2.0 * margin;
  // Exactly margin past the hard limit -> reaches the plateau.
  EXPECT_NEAR(sr::repellingForce1D(upper + margin, lower, upper, margin, k), -sat, kTol);
  // Far past the hard limit -> clamped, no further growth.
  EXPECT_NEAR(sr::repellingForce1D(upper + 100.0, lower, upper, margin, k), -sat, kTol);
  EXPECT_NEAR(sr::repellingForce1D(lower - 100.0, lower, upper, margin, k), sat, kTol);
}

TEST(RepellingForce1D, SymmetryBetweenUpperAndLower)
{
  const double k = 50.0, margin = 0.2, upper = 1.0, lower = -1.0;
  for (double x = 0.0; x <= 1.5; x += 0.1) {
    const double up = sr::repellingForce1D(x, lower, upper, margin, k);
    const double lo = sr::repellingForce1D(-x, lower, upper, margin, k);
    EXPECT_NEAR(up, -lo, kTol) << "asymmetry at x=" << x;
  }
}

TEST(ReflexActive, MatchesNonzeroForce)
{
  const double margin = 0.25, upper = 1.0, lower = -1.0;  // 0.25: exact boundary in double
  EXPECT_FALSE(sr::reflexActive(0.0, lower, upper, margin));
  EXPECT_FALSE(sr::reflexActive(upper - margin, lower, upper, margin));  // boundary: inactive
  EXPECT_TRUE(sr::reflexActive(upper - margin / 2.0, lower, upper, margin));
  EXPECT_TRUE(sr::reflexActive(lower + margin / 2.0, lower, upper, margin));
  EXPECT_TRUE(sr::reflexActive(upper + 10.0, lower, upper, margin));
}

// ---------------------------------------------------------------------------
// velocityReflex1D
// ---------------------------------------------------------------------------

TEST(VelocityReflex1D, OpposesVelocitySign)
{
  const double limit = 1.0, margin = 0.5, k = 20.0;
  // Positive velocity above threshold -> negative (braking) force.
  EXPECT_LT(sr::velocityReflex1D(1.0, limit, margin, k), 0.0);
  // Negative velocity -> positive force.
  EXPECT_GT(sr::velocityReflex1D(-1.0, limit, margin, k), 0.0);
}

TEST(VelocityReflex1D, ZeroBelowThreshold)
{
  const double limit = 1.0, margin = 0.5, k = 20.0;
  // |velocity| < limit - margin = 0.5 -> no reflex.
  EXPECT_DOUBLE_EQ(sr::velocityReflex1D(0.0, limit, margin, k), 0.0);
  EXPECT_DOUBLE_EQ(sr::velocityReflex1D(0.4, limit, margin, k), 0.0);
  EXPECT_DOUBLE_EQ(sr::velocityReflex1D(-0.4, limit, margin, k), 0.0);
}

TEST(VelocityReflex1D, MatchesRepellingForceWrapper)
{
  const double limit = 1.0, margin = 0.5, k = 20.0;
  for (double v = -2.0; v <= 2.0; v += 0.13) {
    EXPECT_DOUBLE_EQ(sr::velocityReflex1D(v, limit, margin, k),
                     sr::repellingForce1D(v, -limit, limit, margin, k));
  }
}

// ---------------------------------------------------------------------------
// segmentSegmentClosest
// ---------------------------------------------------------------------------

TEST(SegmentSegmentClosest, ParallelSegments)
{
  const auto res = sr::segmentSegmentClosest(V(0, 0, 0), V(1, 0, 0), V(0, 1, 0), V(1, 1, 0));
  EXPECT_NEAR(res.distance, 1.0, kTol);
  EXPECT_TRUE(pointOnSegment(res.closest_a, V(0, 0, 0), V(1, 0, 0)));
  EXPECT_TRUE(pointOnSegment(res.closest_b, V(0, 1, 0), V(1, 1, 0)));
  EXPECT_TRUE(res.closest_a.allFinite());
  EXPECT_TRUE(res.closest_b.allFinite());
}

TEST(SegmentSegmentClosest, PerpendicularSkew)
{
  // Segment a along x at z=0; segment b along y at z=1, crossing above x=0.5.
  const auto res = sr::segmentSegmentClosest(V(0, 0, 0), V(1, 0, 0), V(0.5, -1, 1), V(0.5, 1, 1));
  EXPECT_NEAR(res.distance, 1.0, kTol);
  EXPECT_NEAR((res.closest_a - V(0.5, 0, 0)).norm(), 0.0, kTol);
  EXPECT_NEAR((res.closest_b - V(0.5, 0, 1)).norm(), 0.0, kTol);
}

TEST(SegmentSegmentClosest, PointSegmentDegenerate)
{
  // Zero-length segment a (a point) above segment b.
  const auto res = sr::segmentSegmentClosest(V(0.5, 2, 0), V(0.5, 2, 0), V(0, 0, 0), V(1, 0, 0));
  EXPECT_NEAR(res.distance, 2.0, kTol);
  EXPECT_NEAR((res.closest_a - V(0.5, 2, 0)).norm(), 0.0, kTol);
  EXPECT_TRUE(pointOnSegment(res.closest_b, V(0, 0, 0), V(1, 0, 0)));
}

TEST(SegmentSegmentClosest, PointPointDegenerate)
{
  const auto res = sr::segmentSegmentClosest(V(0, 0, 0), V(0, 0, 0), V(3, 4, 0), V(3, 4, 0));
  EXPECT_NEAR(res.distance, 5.0, kTol);
  EXPECT_TRUE(res.closest_a.allFinite());
  EXPECT_TRUE(res.closest_b.allFinite());
}

TEST(SegmentSegmentClosest, CollinearOverlapping)
{
  // Collinear segments that overlap on [1, 2] -> distance 0.
  const auto res = sr::segmentSegmentClosest(V(0, 0, 0), V(2, 0, 0), V(1, 0, 0), V(3, 0, 0));
  EXPECT_NEAR(res.distance, 0.0, kTol);
  EXPECT_TRUE(pointOnSegment(res.closest_a, V(0, 0, 0), V(2, 0, 0)));
  EXPECT_TRUE(pointOnSegment(res.closest_b, V(1, 0, 0), V(3, 0, 0)));
}

TEST(SegmentSegmentClosest, IdenticalSegments)
{
  const auto res = sr::segmentSegmentClosest(V(0, 0, 0), V(1, 0, 0), V(0, 0, 0), V(1, 0, 0));
  EXPECT_NEAR(res.distance, 0.0, kTol);
  EXPECT_TRUE(pointOnSegment(res.closest_a, V(0, 0, 0), V(1, 0, 0)));
  EXPECT_TRUE(pointOnSegment(res.closest_b, V(0, 0, 0), V(1, 0, 0)));
}

// ---------------------------------------------------------------------------
// capsuleReflex
// ---------------------------------------------------------------------------

TEST(CapsuleReflex, TwoSpheresExactGap)
{
  // Zero-length capsules (spheres) 1 m apart, radii 0.1 and 0.2 -> gap 0.7.
  const auto res = sr::capsuleReflex(V(0, 0, 0), V(0, 0, 0), 0.1, V(1, 0, 0), V(1, 0, 0), 0.2,
                                     /*d_active=*/0.05, /*k=*/100.0);
  EXPECT_NEAR(res.gap, 0.7, kTol);
  EXPECT_FALSE(res.active);
  EXPECT_DOUBLE_EQ(res.force_magnitude, 0.0);
  EXPECT_DOUBLE_EQ(res.normal.norm(), 0.0);  // zero normal when inactive
}

TEST(CapsuleReflex, ActivationThreshold)
{
  const double d_active = 0.05, k = 100.0, r = 0.1;
  // Centreline distance chosen so the surface gap straddles d_active.
  // gap = dist - 2r.  Just inside -> active; just outside -> inactive.
  const double dist_active = 2.0 * r + d_active - 1e-4;  // gap slightly < d_active
  const double dist_inactive = 2.0 * r + d_active + 1e-4;  // gap slightly > d_active

  const auto in = sr::capsuleReflex(V(0, 0, 0), V(0, 0, 0), r, V(dist_active, 0, 0),
                                    V(dist_active, 0, 0), r, d_active, k);
  EXPECT_TRUE(in.active);
  EXPECT_GT(in.force_magnitude, 0.0);
  EXPECT_NEAR(in.normal.norm(), 1.0, kTol);

  const auto out = sr::capsuleReflex(V(0, 0, 0), V(0, 0, 0), r, V(dist_inactive, 0, 0),
                                     V(dist_inactive, 0, 0), r, d_active, k);
  EXPECT_FALSE(out.active);
  EXPECT_DOUBLE_EQ(out.force_magnitude, 0.0);
}

TEST(CapsuleReflex, NormalPointsFromBTowardA)
{
  // a at origin, b to the +x side -> push on a points in -x.
  // Centreline distance 0.2, radii 0.1+0.1 -> gap 0.0 < d_active, so active.
  const auto res = sr::capsuleReflex(V(0, 0, 0), V(0, 0, 0), 0.1, V(0.2, 0, 0), V(0.2, 0, 0), 0.1,
                                     /*d_active=*/0.05, /*k=*/100.0);
  ASSERT_TRUE(res.active);
  EXPECT_NEAR((res.normal - V(-1, 0, 0)).norm(), 0.0, kTol);
}

TEST(CapsuleReflex, SaturationPlateau)
{
  const double d_active = 0.05, k = 100.0, r = 0.1;
  // Deep penetration: gap = -0.1 well past -d_active -> saturated at k*2*d_active.
  const double dist = 0.1;  // gap = 0.1 - 0.2 = -0.1
  const auto res = sr::capsuleReflex(V(0, 0, 0), V(0, 0, 0), r, V(dist, 0, 0), V(dist, 0, 0), r,
                                     d_active, k);
  ASSERT_TRUE(res.active);
  EXPECT_LT(res.gap, 0.0);
  EXPECT_NEAR(res.force_magnitude, k * 2.0 * d_active, kTol);
  EXPECT_NEAR(res.normal.norm(), 1.0, kTol);
}

TEST(CapsuleReflex, PenetratingFiniteUnitNormal)
{
  const auto res = sr::capsuleReflex(V(0, 0, 0), V(0, 0, 0), 0.15, V(0.2, 0, 0), V(0.2, 0, 0),
                                     0.15, /*d_active=*/0.05, /*k=*/100.0);
  ASSERT_TRUE(res.active);
  EXPECT_LT(res.gap, 0.0);
  EXPECT_TRUE(res.normal.allFinite());
  EXPECT_NEAR(res.normal.norm(), 1.0, kTol);
  EXPECT_TRUE(std::isfinite(res.force_magnitude));
}

TEST(CapsuleReflex, CoincidentCenterlinesFallbackNormal)
{
  // Fully overlapping capsules: centreline distance ~0 -> unit-Z fallback normal.
  const auto res = sr::capsuleReflex(V(0, 0, 0), V(0, 0, 0), 0.1, V(0, 0, 0), V(0, 0, 0), 0.1,
                                     /*d_active=*/0.05, /*k=*/100.0);
  ASSERT_TRUE(res.active);
  EXPECT_TRUE(res.normal.allFinite());
  EXPECT_NEAR((res.normal - Eigen::Vector3d::UnitZ()).norm(), 0.0, kTol);
  EXPECT_TRUE(std::isfinite(res.force_magnitude));
  EXPECT_TRUE(std::isfinite(res.gap));
}

TEST(CapsuleReflex, NegativeGainsClampNonNegative)
{
  // Belt-and-braces (F1): even with a garbage negative k and negative
  // d_active, force_magnitude must stay finite and >= 0, so an upstream bug
  // can never hand update()'s std::clamp(coeff, 0.0, force_magnitude) an
  // inverted [lo, hi] range in the 1 kHz loop.
  const auto res = sr::capsuleReflex(V(0, 0, 0), V(0, 0, 0), 0.1, V(0.05, 0, 0), V(0.05, 0, 0),
                                     0.1, /*d_active=*/-0.05, /*k=*/-100.0);
  ASSERT_TRUE(res.active);
  EXPECT_TRUE(std::isfinite(res.force_magnitude));
  EXPECT_GE(res.force_magnitude, 0.0);
}

// ---------------------------------------------------------------------------
// Finite-output sweep over seeded pseudo-random inputs
// ---------------------------------------------------------------------------

TEST(FiniteSweep, AllOutputsFinite)
{
  std::mt19937 rng(42);  // fixed seed; never std::random_device
  std::uniform_real_distribution<double> pos(-5.0, 5.0);
  std::uniform_real_distribution<double> nonneg(0.0, 5.0);

  auto vec = [&]() { return Eigen::Vector3d(pos(rng), pos(rng), pos(rng)); };

  for (int i = 0; i < 20000; ++i) {
    // repellingForce1D / reflexActive / velocityReflex1D
    const double value = pos(rng);
    const double lower = pos(rng);
    const double upper = lower + nonneg(rng);  // upper >= lower
    const double margin = nonneg(rng);
    const double k = nonneg(rng);
    EXPECT_TRUE(std::isfinite(sr::repellingForce1D(value, lower, upper, margin, k)));
    EXPECT_TRUE(std::isfinite(sr::velocityReflex1D(value, nonneg(rng), margin, k)));
    (void)sr::reflexActive(value, lower, upper, margin);

    // segmentSegmentClosest
    const auto seg = sr::segmentSegmentClosest(vec(), vec(), vec(), vec());
    EXPECT_TRUE(std::isfinite(seg.distance));
    EXPECT_GE(seg.distance, 0.0);
    EXPECT_TRUE(seg.closest_a.allFinite());
    EXPECT_TRUE(seg.closest_b.allFinite());

    // capsuleReflex
    const auto cap = sr::capsuleReflex(vec(), vec(), nonneg(rng), vec(), vec(), nonneg(rng),
                                       nonneg(rng), nonneg(rng));
    EXPECT_TRUE(std::isfinite(cap.gap));
    EXPECT_TRUE(std::isfinite(cap.force_magnitude));
    EXPECT_GE(cap.force_magnitude, 0.0);
    EXPECT_TRUE(cap.normal.allFinite());
    EXPECT_TRUE(cap.point_a.allFinite());
    EXPECT_TRUE(cap.point_b.allFinite());
  }
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
