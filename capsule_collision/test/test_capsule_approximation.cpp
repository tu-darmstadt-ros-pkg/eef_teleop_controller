#include <gtest/gtest.h>

#include <capsule_collision/capsule_approximation.hpp>

using namespace capsule_collision;

TEST( CapsuleApproximation, Cylinder )
{
  coal::Cylinder cyl( 0.05, 0.4 ); // radius=0.05, full length=0.4 (halfLength=0.2)
  auto cap = approximateCapsules( cyl, 0, "test_link" ).front();

  EXPECT_DOUBLE_EQ( cap.radius, 0.05 );
  EXPECT_DOUBLE_EQ( cap.p0.z(), -0.2 );
  EXPECT_DOUBLE_EQ( cap.p1.z(), 0.2 );
  EXPECT_DOUBLE_EQ( cap.p0.x(), 0.0 );
  EXPECT_DOUBLE_EQ( cap.p0.y(), 0.0 );
  ASSERT_EQ( cap.source_link_names.size(), 1u );
  EXPECT_EQ( cap.source_link_names[0], "test_link" );
}

TEST( CapsuleApproximation, Sphere )
{
  coal::Sphere sph( 0.1 );
  auto cap = approximateCapsules( sph, 0, "sphere_link" ).front();

  EXPECT_DOUBLE_EQ( cap.radius, 0.1 );
  EXPECT_TRUE( cap.p0.isZero() );
  EXPECT_TRUE( cap.p1.isZero() );
}

TEST( CapsuleApproximation, CoalCapsule )
{
  coal::Capsule fcl_cap( 0.03, 0.3 ); // radius=0.03, full length=0.3 (halfLength=0.15)
  auto cap = approximateCapsules( fcl_cap, 0, "capsule_link" ).front();

  EXPECT_DOUBLE_EQ( cap.radius, 0.03 );
  EXPECT_DOUBLE_EQ( cap.p0.z(), -0.15 );
  EXPECT_DOUBLE_EQ( cap.p1.z(), 0.15 );
}

TEST( CapsuleApproximation, BoxLongestX )
{
  coal::Box box( 1.0, 0.2, 0.3 ); // halfSide = (0.5, 0.1, 0.15)
  auto cap = approximateCapsules( box, 0, "box_link" ).front();

  // Longest axis is X (0.5)
  EXPECT_DOUBLE_EQ( cap.p0.x(), -0.5 );
  EXPECT_DOUBLE_EQ( cap.p1.x(), 0.5 );
  EXPECT_DOUBLE_EQ( cap.p0.y(), 0.0 );
  EXPECT_DOUBLE_EQ( cap.p0.z(), 0.0 );
  // Radius covers Y and Z: sqrt(0.1^2 + 0.15^2)
  EXPECT_NEAR( cap.radius, std::sqrt( 0.01 + 0.0225 ), 1e-10 );
}

TEST( CapsuleApproximation, BoxLongestZ )
{
  coal::Box box( 0.2, 0.2, 1.0 ); // halfSide = (0.1, 0.1, 0.5)
  auto cap = approximateCapsules( box, 0, "box_link" ).front();

  EXPECT_DOUBLE_EQ( cap.p0.z(), -0.5 );
  EXPECT_DOUBLE_EQ( cap.p1.z(), 0.5 );
  EXPECT_NEAR( cap.radius, std::sqrt( 0.01 + 0.01 ), 1e-10 );
}

TEST( CapsuleApproximation, BoxCube )
{
  // A cube: all sides equal, longest axis is index 0 (first found)
  coal::Box box( 0.4, 0.4, 0.4 ); // halfSide = (0.2, 0.2, 0.2)
  auto cap = approximateCapsules( box, 0, "cube_link" ).front();

  EXPECT_NEAR( cap.radius, std::sqrt( 0.04 + 0.04 ), 1e-10 );
}
