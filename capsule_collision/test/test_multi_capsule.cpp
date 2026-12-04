#include <gtest/gtest.h>

#include <cmath>
#include <random>

#include <capsule_collision/capsule_approximation.hpp>
#include <capsule_collision/minimum_enclosing_capsule.hpp>

#include "test_utils.hpp"

using namespace capsule_collision;
using test_utils::pointToAnyCapsule;

// =============================================================================
// Cylinder tests
// =============================================================================

TEST( MultiCapsuleCylinder, SmallRadiusSingleCapsule )
{
  // Cylinder with radius < max_excess → single capsule
  coal::Cylinder cyl( 0.05, 0.4 ); // radius=0.05, halfLength=0.2
  auto caps = approximateCapsules( cyl, 0, "link", 0.1 );

  ASSERT_EQ( caps.size(), 1u );
  EXPECT_DOUBLE_EQ( caps[0].radius, 0.05 );
  EXPECT_NEAR( caps[0].p0.z(), -0.2, 1e-10 );
  EXPECT_NEAR( caps[0].p1.z(), 0.2, 1e-10 );
}

TEST( MultiCapsuleCylinder, EqualRadiusSingleCapsule )
{
  // Cylinder with radius == max_excess → single capsule
  coal::Cylinder cyl( 0.1, 0.4 );
  auto caps = approximateCapsules( cyl, 0, "link", 0.1 );

  ASSERT_EQ( caps.size(), 1u );
  EXPECT_DOUBLE_EQ( caps[0].radius, 0.1 );
}

TEST( MultiCapsuleCylinder, LargeRadiusMultipleCapsules )
{
  // Cylinder with radius > max_excess → multiple capsules
  coal::Cylinder cyl( 0.15, 0.4 ); // radius=0.15, halfLength=0.2
  auto caps = approximateCapsules( cyl, 0, "link", 0.05 );

  ASSERT_GT( caps.size(), 1u );
  // All capsules should have radius = max_excess
  for ( const auto &cap : caps ) {
    EXPECT_DOUBLE_EQ( cap.radius, 0.05 );
    EXPECT_NEAR( cap.p0.z(), -0.2, 1e-10 );
    EXPECT_NEAR( cap.p1.z(), 0.2, 1e-10 );
  }

  // First capsule should be at center
  EXPECT_NEAR( caps[0].p0.x(), 0.0, 1e-10 );
  EXPECT_NEAR( caps[0].p0.y(), 0.0, 1e-10 );
}

TEST( MultiCapsuleCylinder, InfinityDefaultSingleCapsule )
{
  // Default max_excess (infinity) → always single capsule
  coal::Cylinder cyl( 0.15, 0.4 );
  auto caps = approximateCapsules( cyl, 0, "link" );

  ASSERT_EQ( caps.size(), 1u );
  EXPECT_DOUBLE_EQ( caps[0].radius, 0.15 );
}

TEST( MultiCapsuleCylinder, CoverageVerification )
{
  // Verify that every point on the cylinder surface is covered by at least one capsule
  const double R = 0.15;
  const double hL = 0.2;
  const double max_excess = 0.05;

  coal::Cylinder cyl( R, 2.0 * hL );
  auto caps = approximateCapsules( cyl, 0, "link", max_excess );

  std::mt19937 rng( 42 );
  std::uniform_real_distribution<double> angle_dist( 0.0, 2.0 * M_PI );
  std::uniform_real_distribution<double> z_dist( -hL, hL );

  // Sample points on the cylinder barrel surface
  for ( int i = 0; i < 1000; ++i ) {
    double theta = angle_dist( rng );
    double z = z_dist( rng );
    Eigen::Vector3d pt( R * std::cos( theta ), R * std::sin( theta ), z );

    double dist = pointToAnyCapsule( pt, caps );
    // Point must be inside or on the capsule surface (dist <= 0)
    // or at most max_excess away from the original surface
    // Since the capsule must contain the cylinder, the point should be INSIDE some capsule
    EXPECT_LE( dist, 1e-10 ) << "Barrel point (" << pt.transpose()
                             << ") not covered by any capsule, dist=" << dist;
  }

  // Sample points on the flat end caps
  std::uniform_real_distribution<double> r_dist( 0.0, R );
  for ( int end = 0; end < 2; ++end ) {
    double z = ( end == 0 ) ? -hL : hL;
    for ( int i = 0; i < 500; ++i ) {
      double r = r_dist( rng );
      double theta = angle_dist( rng );
      Eigen::Vector3d pt( r * std::cos( theta ), r * std::sin( theta ), z );

      double dist = pointToAnyCapsule( pt, caps );
      // The end cap is flat, capsule domes extend beyond.
      // The point might be deeper inside a capsule than the barrel points.
      EXPECT_LE( dist, 1e-10 ) << "End cap point (" << pt.transpose()
                               << ") not covered, dist=" << dist;
    }
  }
}

TEST( MultiCapsuleCylinder, MaxExcessBound )
{
  // Verify that no capsule extends more than max_excess beyond the cylinder surface
  const double R = 0.2;
  const double hL = 0.15;
  const double max_excess = 0.06;

  coal::Cylinder cyl( R, 2.0 * hL );
  auto caps = approximateCapsules( cyl, 0, "link", max_excess );

  // Check dome excess: each capsule has radius r_cap = max_excess.
  // The dome extends max_excess beyond the flat end cap → that's exactly the bound.
  for ( const auto &cap : caps ) { EXPECT_NEAR( cap.radius, max_excess, 1e-10 ); }

  // Check side excess: for each ring capsule at offset (cx, cy),
  // the farthest point from center is at sqrt(cx^2+cy^2) + r_cap.
  // This should not exceed R + max_excess.
  for ( const auto &cap : caps ) {
    double offset = std::sqrt( cap.p0.x() * cap.p0.x() + cap.p0.y() * cap.p0.y() );
    double max_reach = offset + cap.radius;
    EXPECT_LE( max_reach, R + max_excess + 1e-10 )
        << "Capsule at offset " << offset << " with radius " << cap.radius << " reaches "
        << max_reach << " > R + maxExcess = " << R + max_excess;
  }
}

TEST( MultiCapsuleCylinder, VerySmallMaxExcess )
{
  // Very small max_excess → many capsules
  coal::Cylinder cyl( 0.2, 0.4 );
  auto caps = approximateCapsules( cyl, 0, "link", 0.02 );

  // Should produce many capsules (center + large ring)
  EXPECT_GT( caps.size(), 5u );

  // All should have radius = max_excess
  for ( const auto &cap : caps ) { EXPECT_DOUBLE_EQ( cap.radius, 0.02 ); }
}

// =============================================================================
// Sphere tests (always single, unchanged)
// =============================================================================

TEST( MultiCapsuleSphere, AlwaysSingle )
{
  coal::Sphere sph( 0.1 );
  auto caps = approximateCapsules( sph, 0, "link", 0.01 ); // even very small max_excess

  ASSERT_EQ( caps.size(), 1u );
  EXPECT_DOUBLE_EQ( caps[0].radius, 0.1 );
}

// =============================================================================
// coal Capsule tests (always single, unchanged)
// =============================================================================

TEST( MultiCapsuleFclCapsule, AlwaysSingle )
{
  coal::Capsule fcl_cap( 0.05, 0.3 );
  auto caps = approximateCapsules( fcl_cap, 0, "link", 0.01 );

  ASSERT_EQ( caps.size(), 1u );
  EXPECT_DOUBLE_EQ( caps[0].radius, 0.05 );
}

// =============================================================================
// Box tests
// =============================================================================

TEST( MultiCapsuleBox, SmallCrossSectionSingleCapsule )
{
  // Box with small cross-section: bounding circle < max_excess → single capsule
  // halfSide = (0.02, 0.03, 0.2) → cross-section radius = sqrt(0.02^2+0.03^2) ≈ 0.036
  coal::Box box( 0.04, 0.06, 0.4 );
  auto caps = approximateCapsules( box, 0, "link", 0.05 );

  ASSERT_EQ( caps.size(), 1u );
  EXPECT_NEAR( caps[0].radius, std::sqrt( 0.02 * 0.02 + 0.03 * 0.03 ), 1e-10 );
}

TEST( MultiCapsuleBox, LargeCrossSectionMultipleCapsules )
{
  // Box with large cross-section → multiple capsules
  // halfSide = (0.1, 0.15, 0.5) → cross-section radius = sqrt(0.1^2+0.15^2) ≈ 0.18
  coal::Box box( 0.2, 0.3, 1.0 );
  auto caps = approximateCapsules( box, 0, "link", 0.05 );

  ASSERT_GT( caps.size(), 1u );

  // All capsules along Z axis (longest)
  for ( const auto &cap : caps ) {
    EXPECT_DOUBLE_EQ( cap.radius, 0.05 );
    EXPECT_NEAR( cap.p0.z(), -0.5, 1e-10 );
    EXPECT_NEAR( cap.p1.z(), 0.5, 1e-10 );
  }
}

TEST( MultiCapsuleBox, InfinityDefaultSingleCapsule )
{
  // Default max_excess → single capsule
  coal::Box box( 0.2, 0.3, 1.0 );
  auto caps = approximateCapsules( box, 0, "link" );

  ASSERT_EQ( caps.size(), 1u );
}

TEST( MultiCapsuleBox, CoverageVerification )
{
  // Verify that every point on the box surface is covered
  const double hx = 0.1, hy = 0.15, hz = 0.5;
  const double max_excess = 0.06;

  coal::Box box( 2 * hx, 2 * hy, 2 * hz );
  auto caps = approximateCapsules( box, 0, "link", max_excess );

  std::mt19937 rng( 42 );
  std::uniform_real_distribution<double> x_dist( -hx, hx );
  std::uniform_real_distribution<double> y_dist( -hy, hy );
  std::uniform_real_distribution<double> z_dist( -hz, hz );

  // Sample points on each face of the box
  // +X face
  for ( int i = 0; i < 200; ++i ) {
    Eigen::Vector3d pt( hx, y_dist( rng ), z_dist( rng ) );
    double dist = pointToAnyCapsule( pt, caps );
    EXPECT_LE( dist, 1e-10 ) << "+X face point not covered: " << pt.transpose();
  }
  // -X face
  for ( int i = 0; i < 200; ++i ) {
    Eigen::Vector3d pt( -hx, y_dist( rng ), z_dist( rng ) );
    double dist = pointToAnyCapsule( pt, caps );
    EXPECT_LE( dist, 1e-10 ) << "-X face point not covered: " << pt.transpose();
  }
  // +Y face
  for ( int i = 0; i < 200; ++i ) {
    Eigen::Vector3d pt( x_dist( rng ), hy, z_dist( rng ) );
    double dist = pointToAnyCapsule( pt, caps );
    EXPECT_LE( dist, 1e-10 ) << "+Y face point not covered: " << pt.transpose();
  }
  // -Y face
  for ( int i = 0; i < 200; ++i ) {
    Eigen::Vector3d pt( x_dist( rng ), -hy, z_dist( rng ) );
    double dist = pointToAnyCapsule( pt, caps );
    EXPECT_LE( dist, 1e-10 ) << "-Y face point not covered: " << pt.transpose();
  }
  // +Z face (end cap — capsule domes extend here)
  for ( int i = 0; i < 200; ++i ) {
    Eigen::Vector3d pt( x_dist( rng ), y_dist( rng ), hz );
    double dist = pointToAnyCapsule( pt, caps );
    EXPECT_LE( dist, 1e-10 ) << "+Z face point not covered: " << pt.transpose();
  }
  // -Z face
  for ( int i = 0; i < 200; ++i ) {
    Eigen::Vector3d pt( x_dist( rng ), y_dist( rng ), -hz );
    double dist = pointToAnyCapsule( pt, caps );
    EXPECT_LE( dist, 1e-10 ) << "-Z face point not covered: " << pt.transpose();
  }

  // Also check corners (worst case)
  for ( int sx : { -1, 1 } ) {
    for ( int sy : { -1, 1 } ) {
      for ( int sz : { -1, 1 } ) {
        Eigen::Vector3d corner( sx * hx, sy * hy, sz * hz );
        double dist = pointToAnyCapsule( corner, caps );
        EXPECT_LE( dist, 1e-10 ) << "Corner not covered: " << corner.transpose();
      }
    }
  }
}

// =============================================================================
// coverDisk helper tests
// =============================================================================

TEST( CoverDisk, SingleCircle )
{
  auto centers = detail::coverDisk( 0.05, 0.1 ); // r >= R
  ASSERT_EQ( centers.size(), 1u );
  EXPECT_NEAR( centers[0].x(), 0.0, 1e-10 );
  EXPECT_NEAR( centers[0].y(), 0.0, 1e-10 );
}

TEST( CoverDisk, MultipleCircles )
{
  auto centers = detail::coverDisk( 0.15, 0.05 );
  ASSERT_GT( centers.size(), 1u );

  // First center should be at origin
  EXPECT_NEAR( centers[0].x(), 0.0, 1e-10 );
  EXPECT_NEAR( centers[0].y(), 0.0, 1e-10 );

  // All ring centers should be at similar distance from origin
  for ( size_t i = 1; i < centers.size(); ++i ) {
    double dist = centers[i].norm();
    EXPECT_GT( dist, 0.01 ) << "Ring center " << i << " too close to origin";
  }
}

TEST( CoverDisk, CoverageVerification )
{
  const double R = 0.2;
  const double r = 0.06;
  auto centers = detail::coverDisk( R, r );

  // Sample points on the disk and verify coverage
  std::mt19937 rng( 42 );
  std::uniform_real_distribution<double> angle_dist( 0.0, 2.0 * M_PI );
  std::uniform_real_distribution<double> r_dist( 0.0, R );

  for ( int i = 0; i < 2000; ++i ) {
    double rr = r_dist( rng );
    double theta = angle_dist( rng );
    Eigen::Vector2d pt( rr * std::cos( theta ), rr * std::sin( theta ) );

    // Check if point is within r of any center
    bool covered = false;
    for ( const auto &c : centers ) {
      if ( ( pt - c ).norm() <= r + 1e-10 ) {
        covered = true;
        break;
      }
    }
    EXPECT_TRUE( covered ) << "Disk point (" << pt.transpose() << ") at r=" << rr
                           << " not covered by any circle";
  }
}

// =============================================================================
// coverRectangle helper tests
// =============================================================================

TEST( CoverRectangle, SingleCircle )
{
  // Small rectangle that fits in one circle
  auto centers = detail::coverRectangle( 0.04, 0.06, 0.1 );
  // diagonal = sqrt(0.04^2 + 0.06^2) = 0.072, need half-diag 0.036 <= r=0.1 → 1 cell
  ASSERT_EQ( centers.size(), 1u );
  EXPECT_NEAR( centers[0].x(), 0.0, 1e-10 );
  EXPECT_NEAR( centers[0].y(), 0.0, 1e-10 );
}

TEST( CoverRectangle, MultipleCircles )
{
  auto centers = detail::coverRectangle( 0.3, 0.2, 0.05 );
  ASSERT_GT( centers.size(), 1u );
}

TEST( CoverRectangle, CoverageVerification )
{
  const double a = 0.3, b = 0.25;
  const double r = 0.06;
  auto centers = detail::coverRectangle( a, b, r );

  std::mt19937 rng( 42 );
  std::uniform_real_distribution<double> x_dist( -a / 2, a / 2 );
  std::uniform_real_distribution<double> y_dist( -b / 2, b / 2 );

  for ( int i = 0; i < 2000; ++i ) {
    Eigen::Vector2d pt( x_dist( rng ), y_dist( rng ) );

    bool covered = false;
    for ( const auto &c : centers ) {
      if ( ( pt - c ).norm() <= r + 1e-10 ) {
        covered = true;
        break;
      }
    }
    EXPECT_TRUE( covered ) << "Rectangle point (" << pt.transpose() << ") not covered by any circle";
  }

  // Check corners (worst case)
  for ( double sx : { -1.0, 1.0 } ) {
    for ( double sy : { -1.0, 1.0 } ) {
      Eigen::Vector2d corner( sx * a / 2, sy * b / 2 );
      bool covered = false;
      for ( const auto &c : centers ) {
        if ( ( corner - c ).norm() <= r + 1e-10 ) {
          covered = true;
          break;
        }
      }
      EXPECT_TRUE( covered ) << "Rectangle corner (" << corner.transpose() << ") not covered";
    }
  }
}

// =============================================================================
// Metadata
// =============================================================================

TEST( MultiCapsuleMetadata, MetadataPreserved )
{
  coal::Cylinder cyl( 0.15, 0.4 );
  auto caps = approximateCapsules( cyl, 42, "test_link", 0.05 );

  for ( const auto &cap : caps ) {
    EXPECT_EQ( cap.parent_joint, 42u );
    ASSERT_EQ( cap.source_link_names.size(), 1u );
    EXPECT_EQ( cap.source_link_names[0], "test_link" );
  }
}
