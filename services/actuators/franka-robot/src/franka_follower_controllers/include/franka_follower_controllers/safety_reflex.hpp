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

/**
 * @file safety_reflex.hpp
 * @brief Dependency-free (Eigen only) safety-reflex math for the
 *        SafeGravityCompensationController.
 *
 * This is a header-only port of the polymetis / DROID `checkStateLimits`
 * repelling-spring reflex (see `computeSafetyReflex_` in
 * `src/joint_follower_controller.cpp`, lines 678-741) plus a hand-rolled
 * capsule self-collision model. It intentionally depends only on Eigen and the
 * C++ standard library so it can be unit-tested and reused without pulling in
 * rclcpp or libfranka.
 *
 * All functions return finite values for all finite inputs.
 */

#include <algorithm>
#include <cmath>

#include <Eigen/Core>

namespace franka_follower_controllers::safety_reflex
{

/**
 * @brief Repelling spring against a soft limit band `[lower, upper]`.
 *
 * Port of the polymetis / DROID `checkStateLimits` reflex, with identical
 * semantics to `computeSafetyReflex_` in `src/joint_follower_controller.cpp`:
 *
 *   let upper_violation = value - upper;
 *   let lower_violation = lower - value;
 *   if      (upper_violation > -margin) out -= k * (margin + upper_violation);
 *   else if (lower_violation > -margin) out += k * (margin + lower_violation);
 *
 * The force is exactly zero at `value == upper - margin` (and at
 * `value == lower + margin`): the reflex only engages once a violation is
 * *strictly* greater than `-margin`, matching the port's `> -margin` test. It
 * grows linearly with penetration and keeps growing past the hard limit, then
 * is saturated (NEW vs. the port) so `|out| <= k * 2 * margin` — penetration
 * deeper than `margin` past the soft edge adds no further force. The sign
 * always pushes @p value back toward the interior of the band. Returns 0 when
 * the value is outside both influence zones.
 *
 * @param value  Current value (position, velocity, ...).
 * @param lower  Lower soft limit.
 * @param upper  Upper soft limit.
 * @param margin Influence-zone width ahead of each limit.
 * @param k      Spring stiffness.
 * @return Repelling force/torque contribution (finite for all finite inputs).
 */
inline double repellingForce1D(double value, double lower, double upper, double margin,
                               double k)
{
  const double upper_violation = value - upper;
  const double lower_violation = lower - value;

  double out = 0.0;
  if (upper_violation > -margin) {
    out -= k * (margin + upper_violation);
  } else if (lower_violation > -margin) {
    out += k * (margin + lower_violation);
  }

  // Saturate the spring magnitude at k * 2 * margin. std::abs keeps the clamp
  // bounds ordered (lo <= hi) even for pathological negative k or margin, so
  // the result is always finite.
  const double sat = std::abs(k * 2.0 * margin);
  return std::clamp(out, -sat, sat);
}

/**
 * @brief True iff @p value lies inside the influence zone of either limit.
 *
 * Equivalent to "repellingForce1D(value, lower, upper, margin, k) would be
 * nonzero for k > 0". Uses the same strict `> -margin` boundary as the spring.
 */
inline bool reflexActive(double value, double lower, double upper, double margin)
{
  const double upper_violation = value - upper;
  const double lower_violation = lower - value;
  return (upper_violation > -margin) || (lower_violation > -margin);
}

/**
 * @brief Symmetric velocity reflex (magnitude limit).
 *
 * Convenience wrapper equivalent to
 * `repellingForce1D(velocity, -limit, +limit, margin, k)`. The returned force
 * opposes the sign of @p velocity once its magnitude enters the influence zone
 * `limit - margin`, and is zero below that threshold.
 */
inline double velocityReflex1D(double velocity, double limit, double margin, double k)
{
  return repellingForce1D(velocity, -limit, limit, margin, k);
}

/**
 * @brief Result of a segment-to-segment closest-point query.
 */
struct SegSegResult
{
  double distance = 0.0;                                  ///< distance between the segments (>= 0)
  Eigen::Vector3d closest_a = Eigen::Vector3d::Zero();    ///< closest point on segment a
  Eigen::Vector3d closest_b = Eigen::Vector3d::Zero();    ///< closest point on segment b
};

/**
 * @brief Closest points and distance between segments `[a0,a1]` and `[b0,b1]`.
 *
 * Robust port of Ericson, "Real-Time Collision Detection", §5.1.9
 * (ClosestPtSegmentSegment). Handles all degenerate cases — zero-length
 * segments (point-segment, point-point), parallel and collinear segments —
 * without producing NaN. The returned closest points always lie *on* their
 * respective segments (parameters clamped to `[0, 1]`).
 */
inline SegSegResult segmentSegmentClosest(const Eigen::Vector3d & a0, const Eigen::Vector3d & a1,
                                          const Eigen::Vector3d & b0, const Eigen::Vector3d & b1)
{
  // Absolute epsilon on squared lengths. At meter scale a 1e-6 m segment has a
  // squared length of 1e-12, so this cleanly separates real segments from
  // degenerate points without spuriously collapsing tiny-but-valid segments.
  constexpr double kEps = 1e-12;

  const Eigen::Vector3d d1 = a1 - a0;  // direction / length of segment a
  const Eigen::Vector3d d2 = b1 - b0;  // direction / length of segment b
  const Eigen::Vector3d r = a0 - b0;
  const double a = d1.squaredNorm();   // squared length of segment a
  const double e = d2.squaredNorm();   // squared length of segment b
  const double f = d2.dot(r);

  double s = 0.0;  // parameter along segment a in [0, 1]
  double t = 0.0;  // parameter along segment b in [0, 1]

  if (a <= kEps && e <= kEps) {
    // Both segments degenerate to points.
    s = 0.0;
    t = 0.0;
  } else if (a <= kEps) {
    // Segment a is a point; project onto segment b.
    s = 0.0;
    t = std::clamp(f / e, 0.0, 1.0);
  } else {
    const double c = d1.dot(r);
    if (e <= kEps) {
      // Segment b is a point; project onto segment a.
      t = 0.0;
      s = std::clamp(-c / a, 0.0, 1.0);
    } else {
      // General non-degenerate case.
      const double b = d1.dot(d2);
      const double denom = a * e - b * b;  // always >= 0

      if (denom > kEps) {
        s = std::clamp((b * f - c * e) / denom, 0.0, 1.0);
      } else {
        // Segments (near-)parallel: pick an arbitrary point on a, refine on b.
        s = 0.0;
      }

      t = (b * s + f) / e;
      if (t < 0.0) {
        t = 0.0;
        s = std::clamp(-c / a, 0.0, 1.0);
      } else if (t > 1.0) {
        t = 1.0;
        s = std::clamp((b - c) / a, 0.0, 1.0);
      }
    }
  }

  SegSegResult result;
  result.closest_a = a0 + d1 * s;
  result.closest_b = b0 + d2 * t;
  result.distance = (result.closest_a - result.closest_b).norm();
  return result;
}

/**
 * @brief Result of a capsule-vs-capsule repelling-reflex query.
 */
struct CapsuleReflexResult
{
  bool active = false;                                 ///< true iff gap < d_active
  double gap = 0.0;                                    ///< surface-to-surface gap:
                                                       ///< centerline distance - r_a - r_b
                                                       ///< (negative if penetrating)
  Eigen::Vector3d point_a = Eigen::Vector3d::Zero();   ///< closest CENTERLINE point on a (world)
  Eigen::Vector3d point_b = Eigen::Vector3d::Zero();   ///< closest CENTERLINE point on b (world)
  Eigen::Vector3d normal = Eigen::Vector3d::Zero();    ///< unit push direction on capsule a
                                                       ///< (from point_b toward point_a);
                                                       ///< zero if !active
  double force_magnitude = 0.0;                        ///< saturated spring magnitude, >= 0
};

/**
 * @brief Saturated repelling spring between two capsules (world coordinates).
 *
 * Capsules are given as their axis segments `[a0,a1]` / `[b0,b1]` plus radii.
 * The reflex activates when the surface gap
 * `gap = centerline_distance - r_a - r_b` is less than @p d_active, and the
 * force magnitude follows the saturated spring
 * `min(k * (d_active - gap), k * 2 * d_active)`. The push direction @p normal
 * points from the closest point on capsule b toward the closest point on
 * capsule a; when the centerlines (nearly) coincide a fixed unit-Z fallback is
 * used so no NaN is produced.
 *
 * @param a0,a1 Axis segment of capsule a (world frame).
 * @param r_a   Radius of capsule a.
 * @param b0,b1 Axis segment of capsule b (world frame).
 * @param r_b   Radius of capsule b.
 * @param d_active Surface-gap activation threshold.
 * @param k     Spring stiffness.
 */
inline CapsuleReflexResult capsuleReflex(const Eigen::Vector3d & a0, const Eigen::Vector3d & a1,
                                         double r_a, const Eigen::Vector3d & b0,
                                         const Eigen::Vector3d & b1, double r_b, double d_active,
                                         double k)
{
  const SegSegResult seg = segmentSegmentClosest(a0, a1, b0, b1);

  CapsuleReflexResult result;
  result.point_a = seg.closest_a;
  result.point_b = seg.closest_b;
  result.gap = seg.distance - r_a - r_b;

  if (result.gap < d_active) {
    result.active = true;

    const Eigen::Vector3d dir = seg.closest_a - seg.closest_b;
    const double n = dir.norm();
    // Degenerate overlap (centerlines coincide): fall back to a fixed unit-Z
    // normal rather than dividing by ~0 and producing NaN.
    result.normal = (n > 1e-9) ? Eigen::Vector3d(dir / n) : Eigen::Vector3d::UnitZ();

    // Belt-and-braces (F1): force_magnitude must stay >= 0 even if a caller
    // passes a garbage negative k or d_active (the update() loop's
    // std::clamp(coeff, 0.0, force_magnitude) requires force_magnitude >= 0
    // to avoid an inverted [lo, hi] range, which is undefined behavior).
    result.force_magnitude =
      std::max(0.0, std::min(k * (d_active - result.gap), k * 2.0 * d_active));
  }

  return result;
}

}  // namespace franka_follower_controllers::safety_reflex
