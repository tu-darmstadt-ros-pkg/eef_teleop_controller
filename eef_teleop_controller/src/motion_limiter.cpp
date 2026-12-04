// Copyright 2026
#include "eef_teleop_controller/motion_limiter.hpp"

#include <algorithm>
#include <cmath>

namespace eef_teleop_controller
{

void MotionLimiter::computeWindow( const Eigen::VectorXd &q, const Eigen::VectorXd &q_vel,
                                   double dt, Eigen::VectorXd &lo, Eigen::VectorXd &hi ) const
{
  const int n = static_cast<int>( cfg_.velocity_limits.size() );
  lo.resize( n );
  hi.resize( n );

  const bool accel_on = cfg_.accel_enabled && cfg_.acceleration_limits.size() == n;
  const double sf = cfg_.brake_safety_factor;

  for ( int i = 0; i < n; ++i ) {
    double v_hi = cfg_.velocity_limits( i );
    double v_lo = -cfg_.velocity_limits( i );

    if ( accel_on ) {
      const double a = cfg_.acceleration_limits( i );
      // A velocity from before a change of the limits must not exceed them
      const double v_prev = std::clamp( q_vel( i ), v_lo, v_hi );

      // Excludes v = 0 when |v_prev| > a*dt, so the joint may be forced to keep moving
      v_hi = std::min( v_hi, v_prev + a * dt );
      v_lo = std::max( v_lo, v_prev - a * dt );

      // sqrt(2 a d) assumes continuous braking. Braking on the distance left after this
      // step, minus one cycle of deceleration, keeps the discrete stop within a.
      const double d_up = std::max( 0.0, cfg_.pos_upper( i ) - q( i ) - std::max( 0.0, v_hi ) * dt );
      const double d_lo = std::max( 0.0, q( i ) - cfg_.pos_lower( i ) - std::max( 0.0, -v_lo ) * dt );
      const double brake_up = std::max( 0.0, sf * std::sqrt( 2.0 * a * d_up ) - a * dt );
      const double brake_lo = std::max( 0.0, sf * std::sqrt( 2.0 * a * d_lo ) - a * dt );
      v_hi = std::min( v_hi, brake_up );
      v_lo = std::max( v_lo, -brake_lo );

      // A velocity from before a change of the limits may not be brakeable, keep the box non-empty
      if ( v_lo > v_hi ) {
        const double v_mid = 0.5 * ( v_lo + v_hi );
        v_lo = v_hi = v_mid;
      }
    }

    // A joint measured beyond its limit, e.g. from a calibration offset, may only move back
    const double lower = std::min( cfg_.pos_lower( i ), q( i ) );
    const double upper = std::max( cfg_.pos_upper( i ), q( i ) );
    lo( i ) = std::max( lower, q( i ) + v_lo * dt );
    hi( i ) = std::min( upper, q( i ) + v_hi * dt );
    if ( lo( i ) > hi( i ) ) {
      // Acceleration forces motion past a limit, the position limit wins
      lo( i ) = hi( i ) = q( i ) + v_lo * dt > upper ? upper : lower;
    }
  }
}

} // namespace eef_teleop_controller
