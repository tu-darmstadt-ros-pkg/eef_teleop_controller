#include <gtest/gtest.h>

#include <capsule_collision/capsule_distance.hpp>

using namespace capsule_collision;

TEST( CapsuleDistance, ParallelSegmentsXAxis )
{
  // Two parallel segments along X, separated by 1.0 in Y
  Eigen::Vector3d A0( 0, 0, 0 ), A1( 1, 0, 0 );
  Eigen::Vector3d B0( 0, 1, 0 ), B1( 1, 1, 0 );

  double s, t;
  double dist_sq = segmentSegmentDistanceSq( A0, A1, B0, B1, s, t );

  EXPECT_NEAR( dist_sq, 1.0, 1e-10 );
}

TEST( CapsuleDistance, PerpendicularSegments )
{
  // Segment A along X from (0,0,0) to (1,0,0)
  // Segment B along Y from (0.5,0,1) to (0.5,1,1)
  Eigen::Vector3d A0( 0, 0, 0 ), A1( 1, 0, 0 );
  Eigen::Vector3d B0( 0.5, 0, 1 ), B1( 0.5, 1, 1 );

  double s, t;
  double dist_sq = segmentSegmentDistanceSq( A0, A1, B0, B1, s, t );

  // Closest: A at (0.5,0,0), B at (0.5,0,1) → distance = 1.0
  EXPECT_NEAR( dist_sq, 1.0, 1e-10 );
  EXPECT_NEAR( s, 0.5, 1e-10 );
  EXPECT_NEAR( t, 0.0, 1e-10 );
}

TEST( CapsuleDistance, PointToPoint )
{
  Eigen::Vector3d A0( 0, 0, 0 ), A1( 0, 0, 0 );
  Eigen::Vector3d B0( 3, 4, 0 ), B1( 3, 4, 0 );

  double s, t;
  double dist_sq = segmentSegmentDistanceSq( A0, A1, B0, B1, s, t );

  EXPECT_NEAR( dist_sq, 25.0, 1e-10 );
}

TEST( CapsuleDistance, SegmentToPoint )
{
  // Segment A: (0,0,0) to (4,0,0)
  // Point B at (2,3,0)
  Eigen::Vector3d A0( 0, 0, 0 ), A1( 4, 0, 0 );
  Eigen::Vector3d B0( 2, 3, 0 ), B1( 2, 3, 0 );

  double s, t;
  double dist_sq = segmentSegmentDistanceSq( A0, A1, B0, B1, s, t );

  // Closest on A: (2,0,0), distance to B: 3
  EXPECT_NEAR( dist_sq, 9.0, 1e-10 );
  EXPECT_NEAR( s, 0.5, 1e-10 );
}

TEST( CapsuleDistance, SegmentEndpointClosest )
{
  // Two segments that diverge
  Eigen::Vector3d A0( 0, 0, 0 ), A1( 1, 0, 0 );
  Eigen::Vector3d B0( 2, 1, 0 ), B1( 3, 1, 0 );

  double s, t;
  double dist_sq = segmentSegmentDistanceSq( A0, A1, B0, B1, s, t );

  // Closest: A at (1,0,0), B at (2,1,0) → distance = sqrt(2)
  EXPECT_NEAR( dist_sq, 2.0, 1e-10 );
  EXPECT_NEAR( s, 1.0, 1e-10 );
  EXPECT_NEAR( t, 0.0, 1e-10 );
}

TEST( CapsuleDistance, CollinearOverlapping )
{
  // Two collinear segments with overlap
  Eigen::Vector3d A0( 0, 0, 0 ), A1( 3, 0, 0 );
  Eigen::Vector3d B0( 1, 0, 0 ), B1( 4, 0, 0 );

  double s, t;
  double dist_sq = segmentSegmentDistanceSq( A0, A1, B0, B1, s, t );

  EXPECT_NEAR( dist_sq, 0.0, 1e-10 );
}

TEST( CapsuleDistance, CapsuleDistanceTouching )
{
  // Two capsules with radius 0.5 each, centerlines 1.0 apart → distance = 0
  Eigen::Vector3d A0( 0, 0, 0 ), A1( 1, 0, 0 );
  Eigen::Vector3d B0( 0, 1, 0 ), B1( 1, 1, 0 );

  auto result = capsuleDistance( A0, A1, 0.5, B0, B1, 0.5 );
  EXPECT_NEAR( result.distance, 0.0, 1e-10 );
}

TEST( CapsuleDistance, CapsuleDistanceSeparated )
{
  // Centerlines 2.0 apart, radii 0.3 each → distance = 2.0 - 0.6 = 1.4
  Eigen::Vector3d A0( 0, 0, 0 ), A1( 1, 0, 0 );
  Eigen::Vector3d B0( 0, 2, 0 ), B1( 1, 2, 0 );

  auto result = capsuleDistance( A0, A1, 0.3, B0, B1, 0.3 );
  EXPECT_NEAR( result.distance, 1.4, 1e-10 );
}

TEST( CapsuleDistance, CapsuleDistancePenetrating )
{
  // Centerlines 0.5 apart, radii 0.4 each → distance = 0.5 - 0.8 = -0.3
  Eigen::Vector3d A0( 0, 0, 0 ), A1( 1, 0, 0 );
  Eigen::Vector3d B0( 0, 0.5, 0 ), B1( 1, 0.5, 0 );

  auto result = capsuleDistance( A0, A1, 0.4, B0, B1, 0.4 );
  EXPECT_NEAR( result.distance, -0.3, 1e-10 );
}

TEST( CapsuleDistance, CapsuleDistanceWitnessPoints )
{
  Eigen::Vector3d A0( 0, 0, 0 ), A1( 2, 0, 0 );
  Eigen::Vector3d B0( 1, 3, 0 ), B1( 1, 5, 0 );

  auto result = capsuleDistance( A0, A1, 0.1, B0, B1, 0.2 );

  // Witness A should be at (1, 0, 0)
  EXPECT_NEAR( result.witness_a.x(), 1.0, 1e-10 );
  EXPECT_NEAR( result.witness_a.y(), 0.0, 1e-10 );

  // Witness B should be at (1, 3, 0)
  EXPECT_NEAR( result.witness_b.x(), 1.0, 1e-10 );
  EXPECT_NEAR( result.witness_b.y(), 3.0, 1e-10 );

  EXPECT_NEAR( result.distance, 3.0 - 0.3, 1e-10 );
}
