// Copyright 2026

#ifndef EEF_TELEOP_CONTROLLER__MOTION_LIMITER_HPP_
#define EEF_TELEOP_CONTROLLER__MOTION_LIMITER_HPP_

#include <Eigen/Core>

namespace eef_teleop_controller
{

/// Every vector has one entry per joint
struct MotionLimiterConfig
{
  Eigen::VectorXd velocity_limits;       ///< rad/s
  Eigen::VectorXd acceleration_limits;   ///< rad/s^2, used with accel_enabled
  Eigen::VectorXd pos_lower;
  Eigen::VectorXd pos_upper;
  bool accel_enabled = false;            ///< adds the acceleration and stopping distance windows
  double brake_safety_factor = 0.9;      ///< below 1 leaves margin in the stopping distance
};

/// Per cycle joint position window [lo, hi] from the velocity limit and, with acceleration
/// limits, the acceleration step and the stopping distance to the position limits
class MotionLimiter
{
public:
  explicit MotionLimiter(MotionLimiterConfig config)
  : cfg_(std::move(config)) {}

  MotionLimiterConfig & config() { return cfg_; }
  const MotionLimiterConfig & config() const { return cfg_; }

  /// q_vel centres the acceleration window and is ignored without acceleration limits
  void computeWindow(
    const Eigen::VectorXd & q, const Eigen::VectorXd & q_vel, double dt,
    Eigen::VectorXd & lo, Eigen::VectorXd & hi) const;

private:
  MotionLimiterConfig cfg_;
};

}  // namespace eef_teleop_controller

#endif  // EEF_TELEOP_CONTROLLER__MOTION_LIMITER_HPP_
