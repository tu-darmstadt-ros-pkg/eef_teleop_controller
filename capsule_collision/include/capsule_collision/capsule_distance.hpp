#pragma once

#include <algorithm>
#include <cmath>

#include <Eigen/Core>

#include <capsule_collision/capsule.hpp>

namespace capsule_collision
{

/// Compute the minimum distance between two line segments in 3D.
///
/// Segment A: A0 + s*(A1-A0), s ∈ [0,1]
/// Segment B: B0 + t*(B1-B0), t ∈ [0,1]
///
/// Based on Ericson, "Real-Time Collision Detection", Section 5.1.9.
///
/// @param[out] s  Parameter on segment A for the closest point
/// @param[out] t  Parameter on segment B for the closest point
/// @return Squared distance between the closest points
inline double segmentSegmentDistanceSq( const Eigen::Vector3d &A0, const Eigen::Vector3d &A1,
                                        const Eigen::Vector3d &B0, const Eigen::Vector3d &B1,
                                        double &s, double &t )
{
  const Eigen::Vector3d d1 = A1 - A0; // direction of segment A
  const Eigen::Vector3d d2 = B1 - B0; // direction of segment B
  const Eigen::Vector3d r = A0 - B0;

  const double a = d1.dot( d1 ); // squared length of A
  const double e = d2.dot( d2 ); // squared length of B
  const double f = d2.dot( r );

  constexpr double eps = 1e-12;

  // Both segments degenerate to points
  if ( a <= eps && e <= eps ) {
    s = t = 0.0;
    return r.squaredNorm();
  }

  // Segment A degenerates to a point
  if ( a <= eps ) {
    s = 0.0;
    t = std::clamp( f / e, 0.0, 1.0 );
  }
  // Segment B degenerates to a point
  else if ( e <= eps ) {
    t = 0.0;
    s = std::clamp( -d1.dot( r ) / a, 0.0, 1.0 );
  }
  // General case
  else {
    const double b = d1.dot( d2 );
    const double c = d1.dot( r );
    const double denom = a * e - b * b; // always >= 0

    // If segments are not parallel, compute closest point on line A to line B
    // and clamp to segment A. Otherwise pick arbitrary s (0).
    if ( denom > eps ) {
      s = std::clamp( ( b * f - c * e ) / denom, 0.0, 1.0 );
    } else {
      s = 0.0;
    }

    // Compute point on line B closest to point on A at parameter s
    t = ( b * s + f ) / e;

    // If t is outside [0,1], clamp and recompute s
    if ( t < 0.0 ) {
      t = 0.0;
      s = std::clamp( -c / a, 0.0, 1.0 );
    } else if ( t > 1.0 ) {
      t = 1.0;
      s = std::clamp( ( b - c ) / a, 0.0, 1.0 );
    }
  }

  const Eigen::Vector3d closest = r + s * d1 - t * d2;
  return closest.squaredNorm();
}

/// Compute the minimum distance between two capsules.
///
/// @param p0_a, p1_a  Endpoints of capsule A centerline (world frame)
/// @param r_a         Radius of capsule A
/// @param p0_b, p1_b  Endpoints of capsule B centerline (world frame)
/// @param r_b         Radius of capsule B
/// @return DistanceResult with signed distance and witness points
inline DistanceResult capsuleDistance( const Eigen::Vector3d &p0_a, const Eigen::Vector3d &p1_a,
                                       double r_a, const Eigen::Vector3d &p0_b,
                                       const Eigen::Vector3d &p1_b, double r_b )
{
  DistanceResult result;

  const double dist_sq = segmentSegmentDistanceSq( p0_a, p1_a, p0_b, p1_b, result.t_a, result.t_b );

  const double segment_dist = std::sqrt( dist_sq );
  result.distance = segment_dist - r_a - r_b;

  // Witness points on the centerlines
  result.witness_a = p0_a + result.t_a * ( p1_a - p0_a );
  result.witness_b = p0_b + result.t_b * ( p1_b - p0_b );

  return result;
}

} // namespace capsule_collision
