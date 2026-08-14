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
 * @file collision_avoidance.hpp
 * @brief Dependency-free (Eigen + safety_reflex.hpp) distance-based repulsion
 *        between ONE arm's capsules and (a) a second arm's capsules and
 *        (b) static obstacle capsules.
 *
 * Why this exists at all: on the fr3_mobile_duo carriage the two FR3v2 arms are
 * mounted 52 deg off vertical facing each other, and a 1.1 m spine column stands
 * directly behind them. The axis-aligned cartesian workspace box the follower
 * inherited from DROID/polymetis was derived on an UPRIGHT single-arm rig; on a
 * tilted mount it neither describes the reachable workspace nor covers the two
 * hazards that actually exist here. This header replaces that box with the same
 * capsule reflex `SafeGravityCompensationController` already runs for own-arm
 * self-collision, extended across bodies.
 *
 * Three deliberate restrictions, each load-bearing:
 *
 *  1. ONE SIDE ONLY. `computeRepulsion` reports the force on the OWN arm only.
 *     The reaction on the other arm is NOT applied here -- that arm runs its own
 *     mirrored controller instance and computes its own half from its own
 *     perspective, so applying both halves from one instance would double the
 *     pair's authority. Static obstacles are infinite-mass and take no reaction
 *     at all.
 *  2. libfranka's `franka::Model` is ARM-LOCAL: every pose and Jacobian it
 *     returns is expressed in that arm's own base frame, and it knows nothing
 *     about the carriage. Every cross-body placement therefore has to be chained
 *     by hand, which is what `T_own_from_other` (constant, both bases ride the
 *     same rigid carriage) and the configure-time obstacle transform do.
 *  3. NO libfranka / rclcpp INCLUDES. Frames are plain integer indices into a
 *     caller-supplied per-frame array (the controller casts `franka::Frame` to
 *     that index), so this file compiles and unit-tests against Eigen alone.
 *
 * RT contract: `configure()` is the only allocating call. `updateOwn`,
 * `updateOther` and `computeRepulsion` do no allocation (the contact vector is
 * reserved to the worst case in `configure()` and only ever `clear()`ed), take
 * no locks, log nothing, and return finite values for all finite inputs --
 * non-finite inputs are dropped pair-wise rather than propagated.
 */

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "franka_follower_controllers/safety_reflex.hpp"

namespace franka_follower_controllers::collision_avoidance
{

using Matrix6x7d = Eigen::Matrix<double, 6, 7>;
using Matrix3x7d = Eigen::Matrix<double, 3, 7>;
using Vector7d = Eigen::Matrix<double, 7, 1>;

/// Number of canonical frames libfranka's model can be queried at
/// (kJoint1..kJoint7, kFlange, kEndEffector, kStiffness == 0..9). Kept as a bare
/// count so this header stays libfranka-free; the controller indexes its pose /
/// Jacobian arrays with `static_cast<int>(franka::Frame)`.
inline constexpr int kNumFrames = 10;

/// Per-frame kinematic input for one arm, indexed by the frame index above.
using FramePoses = std::array<Eigen::Matrix4d, kNumFrames>;
using FrameJacobians = std::array<Matrix6x7d, kNumFrames>;

/**
 * @brief Rotation from URDF roll/pitch/yaw.
 *
 * URDF `<origin rpy="r p y">` means R = Rz(yaw) * Ry(pitch) * Rx(roll) (fixed-axis
 * XYZ / intrinsic ZYX). Spelled out because the fr3_duo mount angles are a
 * GENERAL rotation (~52 deg tilt, all three components non-zero), so getting the
 * composition order wrong does not show up as an obvious axis swap -- it shows up
 * as a plausible-looking transform that puts the other arm tens of centimetres
 * from where it really is.
 */
inline Eigen::Matrix3d rotationFromRpy(double roll, double pitch, double yaw)
{
  return (Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
          Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
          Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX()))
    .toRotationMatrix();
}

/// Rigid transform from a URDF-style xyz + rpy pair (see rotationFromRpy).
inline Eigen::Isometry3d isometryFromXyzRpy(const Eigen::Vector3d & xyz,
                                            const Eigen::Vector3d & rpy)
{
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.linear() = rotationFromRpy(rpy.x(), rpy.y(), rpy.z());
  T.translation() = xyz;
  return T;
}

/**
 * @brief Linear (3x7) point Jacobian of a world point rigidly attached to a frame.
 *
 * v_p = v_f + omega x r with r = world_point - origin. As a linear map of qdot,
 * omega x r = -skew(r) * omega, so J_p = J_v - skew(r) * J_w. Identical math to
 * `SafeGravityCompensationController::pointJacobianLinear_`; hoisted here because
 * it is pure Eigen and now has two callers.
 *
 * @param J           Base (zero) Jacobian of the frame, linear rows on top.
 * @param origin      Frame origin in the same base frame as @p J.
 * @param world_point Point on the rigid body, same frame.
 */
inline Matrix3x7d pointJacobianLinear(const Matrix6x7d & J, const Eigen::Vector3d & origin,
                                      const Eigen::Vector3d & world_point)
{
  const Eigen::Vector3d r = world_point - origin;
  Eigen::Matrix3d skew_r;
  skew_r <<     0.0, -r.z(),  r.y(),
              r.z(),    0.0, -r.x(),
             -r.y(),  r.x(),    0.0;
  return J.topRows<3>() - skew_r * J.bottomRows<3>();
}

/**
 * @brief A capsule whose endpoints are given in the LOCAL frame of `frame`.
 *
 * Same schema as `SafeGravityCompensationController::CapsuleDef`, minus the
 * libfranka enum (see kNumFrames).
 */
struct CapsuleSpec
{
  std::string name;                                   ///< unique within its own list
  int frame{0};                                       ///< index in [0, kNumFrames)
  Eigen::Vector3d p_a{Eigen::Vector3d::Zero()};       ///< endpoint A, frame-local
  Eigen::Vector3d p_b{Eigen::Vector3d::Zero()};       ///< endpoint B, frame-local
  double radius{0.0};
};

/**
 * @brief A capsule that never moves, with endpoints in the OWN ARM BASE frame.
 *
 * The spine column is modelled this way rather than as a kinematic body because
 * the real lift firmware exposes no reliable height feed (`get_position` 404s;
 * the action server only streams feedback at ~10 Hz while it is actually
 * moving). A repeller that trusted a stale height would be worse than no
 * repeller, so the shipped obstacle instead covers the column's swept extent
 * over the WHOLE 0..0.85 m travel. See the deployment YAML for the derivation.
 */
struct StaticCapsule
{
  std::string name;
  Eigen::Vector3d p_a{Eigen::Vector3d::Zero()};
  Eigen::Vector3d p_b{Eigen::Vector3d::Zero()};
  double radius{0.0};
};

/// Re-express a static capsule in another frame: p' = T * p.
inline StaticCapsule transformCapsule(const Eigen::Isometry3d & T, const StaticCapsule & in)
{
  StaticCapsule out;
  out.name = in.name;
  out.p_a = T * in.p_a;
  out.p_b = T * in.p_b;
  out.radius = in.radius;
  return out;
}

/// Repeller gains. Names/defaults mirror the self-collision block of
/// SafeGravityCompensationController (k_selfcol / d_active / kd_selfcol).
struct Gains
{
  double stiffness{200.0};             ///< k, spring [N/m]
  double activation_distance{0.05};    ///< d_active, surface-gap threshold [m]
  double damping{20.0};                ///< kd, normal-direction damping [Ns/m]
};

/**
 * @brief Authority budget for the SUMMED repulsion torque: scale, then clamp.
 *
 * WHY THIS EXISTS. `capsuleReflex` saturates each PAIR at `k * 2 * d_active`
 * (20 N with the shipped gains), but nothing bounds the SUM. This world has 97
 * pairs, and a swept-configuration study over the real FR3 kinematics found up
 * to 49 pairs active at once, 780 N of summed force and 303 Nm on a single
 * joint -- two centimetres into the (deliberately conservative) spine field is
 * enough to rail the wrist torque clamp. A railed command no longer depends on
 * the teleop target at all, and a PERSISTENT geometric rail is exactly the
 * shape that trips libfranka's torque-discontinuity reflex. So the repeller
 * gets an explicit budget, the same two-stage one
 * SafeGravityCompensationController::update() applies to its own safety torque
 * (safe_gravity_compensation_controller.cpp, "(3) scale, (4) clamp"):
 * a global authority scale, then a per-joint magnitude cap.
 *
 * The clamp is per-joint and symmetric, so it preserves each joint's sign (the
 * push direction) and only ever reduces magnitude -- it cannot turn a repeller
 * into an attractor on any joint.
 *
 * NaN is deliberately NOT filtered here: `std::clamp` propagates it (all its
 * comparisons are false), which keeps this a pure algebraic budget and leaves
 * the single non-finite guard where the caller already has one.
 *
 * @param tau     Summed repulsion torque.
 * @param scale   Authority in [0, 1]. 0 == the repeller is off.
 * @param tau_max Per-joint magnitude cap, all entries > 0.
 */
inline Vector7d scaleAndClampTorque(const Vector7d & tau, double scale, const Vector7d & tau_max)
{
  Vector7d out = tau * scale;
  for (int i = 0; i < out.size(); ++i) {
    // std::abs on the bound keeps the [lo, hi] range ordered even if a caller
    // ever passes a negative cap (an inverted range is undefined behavior).
    const double cap = std::abs(tau_max(i));
    out(i) = std::clamp(out(i), -cap, cap);
  }
  return out;
}

/**
 * @brief One active contact, expressed on the OWN arm side only.
 *
 * `point_jacobian` is handed out already built so the controller's hot loop is
 * exactly `tau += point_jacobian.transpose() * force` and the Jacobian is not
 * computed twice (the damping term needs it here first).
 */
struct Contact
{
  int own_capsule{0};                                  ///< index into the own-capsule list
  int other_body{0};                                   ///< index into the other-body list
  double gap{0.0};                                     ///< surface gap (negative == penetrating)
  Eigen::Vector3d point{Eigen::Vector3d::Zero()};      ///< own-side closest centreline point
  Eigen::Vector3d force{Eigen::Vector3d::Zero()};      ///< own-side force at `point`
  Matrix3x7d point_jacobian{Matrix3x7d::Zero()};       ///< J_p of `point`
};

/**
 * @brief Capsule repulsion of one arm against a second arm plus static obstacles.
 *
 * The second arm's capsules and the static obstacles live in ONE "other body"
 * list: once the other arm's endpoints have been mapped into the own base frame
 * they behave exactly like obstacles as far as the own side is concerned (no
 * reaction is applied to either), so a single pair list and a single exclusion
 * mechanism cover both. Cross-arm bodies occupy the first `otherArmBodyCount()`
 * slots, which is also how `setCrossArmEnabled(false)` can skip exactly them.
 */
class CollisionWorld
{
public:
  /**
   * @brief Build the world. The ONLY allocating call; not RT-safe.
   *
   * @param own_capsules     Own arm's capsules (frame-local endpoints).
   * @param other_capsules   Other arm's capsules, in the OTHER arm's frames.
   * @param obstacles        Static capsules, already in the OWN ARM BASE frame.
   * @param T_own_from_other Constant transform mapping other-arm base coordinates
   *                         into own-arm base coordinates.
   * @param gains            Spring/activation/damping gains.
   * @param excluded         Pairs to skip, as (own capsule name, other body name).
   *                         Other body names span other-arm capsules AND obstacles.
   * @param error            Filled with a human-readable reason on failure.
   * @return false if a radius/gain is invalid, a name is duplicated inside its own
   *         list, a frame index is out of range, or an exclusion names something
   *         that does not exist. Every one of those is a config error that would
   *         otherwise degrade silently into "the repeller quietly does nothing".
   */
  bool configure(const std::vector<CapsuleSpec> & own_capsules,
                 const std::vector<CapsuleSpec> & other_capsules,
                 const std::vector<StaticCapsule> & obstacles,
                 const Eigen::Isometry3d & T_own_from_other,
                 const Gains & gains,
                 const std::vector<std::pair<std::string, std::string>> & excluded,
                 std::string * error)
  {
    // FIRST statement: every `return fail(...)` below can leave own_/other_names_/
    // other_radius_/pairs_ half-rewritten, and on a RE-configure those arrays would
    // otherwise stay reachable through a still-true configured_ with mismatched
    // lengths -- i.e. an out-of-bounds index in computeRepulsion(). A failed
    // configure must leave the world inert, not inconsistent.
    configured_ = false;

    auto fail = [&](const std::string & why) {
      if (error != nullptr) {
        *error = why;
      }
      return false;
    };

    // A non-positive activation distance makes capsuleReflex's force_magnitude
    // go negative, and the std::clamp(coeff, 0.0, force_magnitude) below is then
    // called with lo > hi -- undefined behavior in the 1 kHz loop. A negative
    // stiffness silently inverts the spring into an ATTRACTOR pulling the arm
    // into the obstacle; negative damping injects energy. Fail loud on all three.
    if (!(gains.activation_distance > 0.0)) {
      return fail("collision_avoidance.activation_distance must be > 0");
    }
    if (!(gains.stiffness >= 0.0) || !(gains.damping >= 0.0)) {
      return fail("collision_avoidance.stiffness/damping must be >= 0");
    }

    auto check_capsules = [&](const std::vector<CapsuleSpec> & list, const char * what) {
      for (size_t i = 0; i < list.size(); ++i) {
        if (list[i].frame < 0 || list[i].frame >= kNumFrames) {
          return fail(std::string(what) + " capsule \"" + list[i].name + "\": frame index out of range");
        }
        if (!(list[i].radius > 0.0)) {
          return fail(std::string(what) + " capsule \"" + list[i].name + "\": radius must be > 0");
        }
        for (size_t j = 0; j < i; ++j) {
          if (list[j].name == list[i].name) {
            return fail(std::string(what) + " capsule name \"" + list[i].name + "\" is duplicated");
          }
        }
      }
      return true;
    };
    if (!check_capsules(own_capsules, "own") || !check_capsules(other_capsules, "cross-arm")) {
      return false;
    }

    own_ = own_capsules;
    T_own_from_other_ = T_own_from_other;
    gains_ = gains;

    // --- other-body list: cross-arm capsules first, then static obstacles ---
    other_specs_ = other_capsules;
    other_arm_body_count_ = static_cast<int>(other_capsules.size());
    other_names_.clear();
    other_radius_.clear();
    for (const auto & c : other_capsules) {
      other_names_.push_back(c.name);
      other_radius_.push_back(c.radius);
    }
    obstacles_ = obstacles;
    for (const auto & o : obstacles) {
      if (!(o.radius > 0.0)) {
        return fail("obstacle \"" + o.name + "\": radius must be > 0");
      }
      // Names must be unique across the WHOLE other-body list, otherwise an
      // exclusion string would silently resolve to the wrong body.
      for (const auto & n : other_names_) {
        if (n == o.name) {
          return fail("obstacle name \"" + o.name + "\" collides with a cross-arm capsule name");
        }
      }
      other_names_.push_back(o.name);
      other_radius_.push_back(o.radius);
    }

    // --- resolve exclusions to index pairs ---
    auto index_of = [](const std::vector<std::string> & names, const std::string & n, int & idx) {
      for (size_t i = 0; i < names.size(); ++i) {
        if (names[i] == n) {
          idx = static_cast<int>(i);
          return true;
        }
      }
      return false;
    };
    std::vector<std::string> own_names;
    own_names.reserve(own_.size());
    for (const auto & c : own_) {
      own_names.push_back(c.name);
    }
    std::vector<std::pair<int, int>> excluded_idx;
    excluded_idx.reserve(excluded.size());
    for (const auto & e : excluded) {
      int io = -1;
      int ib = -1;
      if (!index_of(own_names, e.first, io)) {
        return fail("pairs_excluded \"" + e.first + ":" + e.second +
                    "\": no own capsule named \"" + e.first + "\"");
      }
      if (!index_of(other_names_, e.second, ib)) {
        return fail("pairs_excluded \"" + e.first + ":" + e.second +
                    "\": no cross-arm capsule or obstacle named \"" + e.second + "\"");
      }
      excluded_idx.emplace_back(io, ib);
    }

    // --- pair list (every own x other-body combination that is not excluded) ---
    pairs_.clear();
    for (int i = 0; i < static_cast<int>(own_.size()); ++i) {
      for (int j = 0; j < static_cast<int>(other_names_.size()); ++j) {
        bool skip = false;
        for (const auto & e : excluded_idx) {
          if (e.first == i && e.second == j) {
            skip = true;
            break;
          }
        }
        if (!skip) {
          pairs_.push_back(PairIdx{i, j});
        }
      }
    }

    // --- preallocate every per-cycle buffer (no heap traffic after this) ---
    own_world_.assign(own_.size(), OwnWorld{});
    other_world_.assign(other_names_.size(), OtherWorld{});
    // Obstacles never move: seed their segments once, here.
    for (size_t k = 0; k < obstacles_.size(); ++k) {
      OtherWorld & w = other_world_[static_cast<size_t>(other_arm_body_count_) + k];
      w.b0 = obstacles_[k].p_a;
      w.b1 = obstacles_[k].p_b;
      w.finite = w.b0.allFinite() && w.b1.allFinite();
    }
    contacts_.clear();
    contacts_.reserve(pairs_.size());

    // Frames actually referenced, so the controller queries each libfranka frame
    // at most once per cycle instead of once per capsule (several capsules share
    // a frame: shoulder and upper_arm are both joint2).
    own_frames_used_ = uniqueFrames_(own_);
    other_frames_used_ = uniqueFrames_(other_specs_);

    configured_ = true;
    return true;
  }

  /// Enable/disable the cross-arm half at runtime (used by the activation-time
  /// fail-safe when the other arm's model interfaces are unavailable). Static
  /// obstacles keep working either way.
  void setCrossArmEnabled(bool enabled) { cross_arm_enabled_ = enabled; }
  [[nodiscard]] bool crossArmEnabled() const { return cross_arm_enabled_; }

  [[nodiscard]] bool configured() const { return configured_; }
  [[nodiscard]] int otherArmBodyCount() const { return other_arm_body_count_; }
  [[nodiscard]] size_t pairCount() const { return pairs_.size(); }
  [[nodiscard]] const std::vector<int> & ownFramesUsed() const { return own_frames_used_; }
  [[nodiscard]] const std::vector<int> & otherFramesUsed() const { return other_frames_used_; }
  [[nodiscard]] const std::vector<CapsuleSpec> & ownCapsules() const { return own_; }
  [[nodiscard]] const std::vector<std::string> & otherBodyNames() const { return other_names_; }
  /// Smallest surface gap seen by the last computeRepulsion() over ALL evaluated
  /// pairs (not just active ones); +inf when nothing was evaluated.
  [[nodiscard]] double minGap() const { return min_gap_; }

  /**
   * @brief Refresh the own arm's world-frame capsule segments and Jacobians.
   *
   * @param poses     Per-frame 4x4 pose in the OWN base frame. Only the entries
   *                  listed by ownFramesUsed() are read.
   * @param jacobians Per-frame base (zero) Jacobian, same indexing.
   */
  void updateOwn(const FramePoses & poses, const FrameJacobians & jacobians)
  {
    for (size_t c = 0; c < own_.size(); ++c) {
      const CapsuleSpec & spec = own_[c];
      OwnWorld & w = own_world_[c];
      const Eigen::Matrix4d & T = poses[static_cast<size_t>(spec.frame)];
      const Eigen::Matrix3d R = T.block<3, 3>(0, 0);
      const Eigen::Vector3d t = T.block<3, 1>(0, 3);
      w.origin = t;
      w.a0 = R * spec.p_a + t;
      w.a1 = R * spec.p_b + t;
      w.J = jacobians[static_cast<size_t>(spec.frame)];
      // A single non-finite value anywhere in the chain (a model read that came
      // back garbage) must disable THIS capsule for the cycle, never leak into a
      // torque. Checked once here rather than per pair.
      w.finite = w.a0.allFinite() && w.a1.allFinite() && w.J.allFinite();
    }
  }

  /**
   * @brief Refresh the other arm's capsule segments, mapped into the own base frame.
   *
   * @param poses Per-frame 4x4 pose in the OTHER arm's OWN base frame -- exactly
   *              what that arm's `franka::Model` returns. The mapping through
   *              T_own_from_other happens here, which is the single place the
   *              carriage geometry enters the hot path.
   */
  void updateOther(const FramePoses & poses)
  {
    for (size_t c = 0; c < other_specs_.size(); ++c) {
      const CapsuleSpec & spec = other_specs_[c];
      OtherWorld & w = other_world_[c];
      const Eigen::Matrix4d & T = poses[static_cast<size_t>(spec.frame)];
      const Eigen::Matrix3d R = T.block<3, 3>(0, 0);
      const Eigen::Vector3d t = T.block<3, 1>(0, 3);
      w.b0 = T_own_from_other_ * (R * spec.p_a + t);
      w.b1 = T_own_from_other_ * (R * spec.p_b + t);
      w.finite = w.b0.allFinite() && w.b1.allFinite();
    }
  }

  /**
   * @brief Evaluate every pair and return the active own-side contacts.
   *
   * @param dq Own arm's measured joint velocity, for the normal-direction damping.
   *
   * Damping mirrors the self-collision block of SafeGravityCompensationController
   * (spring magnitude and damping both act along the same unit normal, so the
   * force collapses to a scalar coefficient which is clamped to
   * [0, force_magnitude]: >= 0 forbids the damper from turning the repeller into
   * an attractor, <= saturation stops it dominating past the spring's own cap).
   *
   * SIMPLIFICATION, deliberate: the relative-velocity term uses the OWN point
   * velocity only. This controller instance claims only its own arm's joint
   * velocity interfaces, so the other arm's dq is not observable here; for static
   * obstacles the other side is genuinely zero. The effect is that a fast
   * approach driven purely by the OTHER arm is met by the spring alone. That is
   * the conservative direction (less damping, never negative damping), and the
   * other arm's own controller instance is simultaneously damping the same
   * closing motion from its side.
   */
  const std::vector<Contact> & computeRepulsion(const Vector7d & dq)
  {
    namespace sr = franka_follower_controllers::safety_reflex;

    contacts_.clear();
    min_gap_ = std::numeric_limits<double>::infinity();
    if (!configured_) {
      return contacts_;
    }

    for (const auto & p : pairs_) {
      if (!cross_arm_enabled_ && p.other < other_arm_body_count_) {
        continue;
      }
      const OwnWorld & a = own_world_[static_cast<size_t>(p.own)];
      const OtherWorld & b = other_world_[static_cast<size_t>(p.other)];
      if (!a.finite || !b.finite) {
        continue;
      }

      const sr::CapsuleReflexResult res =
        sr::capsuleReflex(a.a0, a.a1, own_[static_cast<size_t>(p.own)].radius, b.b0, b.b1,
                          other_radius_[static_cast<size_t>(p.other)],
                          gains_.activation_distance, gains_.stiffness);
      if (res.gap < min_gap_) {
        min_gap_ = res.gap;
      }
      if (!res.active) {
        continue;
      }

      const Matrix3x7d Jp = pointJacobianLinear(a.J, a.origin, res.point_a);
      const double v_n = res.normal.dot(Eigen::Vector3d(Jp * dq));
      double coeff = res.force_magnitude - gains_.damping * v_n;
      coeff = std::clamp(coeff, 0.0, res.force_magnitude);

      Contact contact;
      contact.own_capsule = p.own;
      contact.other_body = p.other;
      contact.gap = res.gap;
      contact.point = res.point_a;
      contact.force = coeff * res.normal;
      contact.point_jacobian = Jp;
      // Last line of defense: dq arrives straight from a state interface, so a
      // non-finite velocity would otherwise reach the commanded torque through
      // the damping coefficient.
      if (!contact.force.allFinite() || !contact.point_jacobian.allFinite()) {
        continue;
      }
      contacts_.push_back(contact);
    }
    return contacts_;
  }

  [[nodiscard]] const std::vector<Contact> & contacts() const { return contacts_; }

private:
  struct PairIdx
  {
    int own{0};
    int other{0};
  };
  struct OwnWorld
  {
    Eigen::Vector3d a0{Eigen::Vector3d::Zero()};
    Eigen::Vector3d a1{Eigen::Vector3d::Zero()};
    Eigen::Vector3d origin{Eigen::Vector3d::Zero()};
    Matrix6x7d J{Matrix6x7d::Zero()};
    bool finite{false};
  };
  struct OtherWorld
  {
    Eigen::Vector3d b0{Eigen::Vector3d::Zero()};
    Eigen::Vector3d b1{Eigen::Vector3d::Zero()};
    bool finite{false};
  };

  static std::vector<int> uniqueFrames_(const std::vector<CapsuleSpec> & list)
  {
    std::vector<int> frames;
    for (const auto & c : list) {
      if (std::find(frames.begin(), frames.end(), c.frame) == frames.end()) {
        frames.push_back(c.frame);
      }
    }
    std::sort(frames.begin(), frames.end());
    return frames;
  }

  bool configured_{false};
  bool cross_arm_enabled_{false};
  int other_arm_body_count_{0};
  Gains gains_{};
  Eigen::Isometry3d T_own_from_other_{Eigen::Isometry3d::Identity()};

  std::vector<CapsuleSpec> own_;
  std::vector<CapsuleSpec> other_specs_;      ///< cross-arm capsules only
  std::vector<StaticCapsule> obstacles_;      ///< own-base-frame, never move
  std::vector<std::string> other_names_;      ///< cross-arm names then obstacle names
  std::vector<double> other_radius_;          ///< same indexing as other_names_
  std::vector<PairIdx> pairs_;

  std::vector<OwnWorld> own_world_;
  std::vector<OtherWorld> other_world_;
  std::vector<Contact> contacts_;
  std::vector<int> own_frames_used_;
  std::vector<int> other_frames_used_;
  double min_gap_{std::numeric_limits<double>::infinity()};
};

}  // namespace franka_follower_controllers::collision_avoidance
