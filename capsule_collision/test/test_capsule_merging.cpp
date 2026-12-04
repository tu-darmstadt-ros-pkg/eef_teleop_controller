#include <gtest/gtest.h>

#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/fwd.hpp>
#include <pinocchio/parsers/urdf.hpp>

#include <capsule_collision/capsule_approximation.hpp>
#include <capsule_collision/capsule_model.hpp>
#include <capsule_collision/minimum_enclosing_capsule.hpp>

#include "test_utils.hpp"

#include <cmath>
#include <random>

using namespace capsule_collision;

// =============================================================================
// Test URDFs
// =============================================================================

// URDF with a revolute joint + fixed sub-links: link1 and link1_part2 share the same parentJoint
static const char *FIXED_JOINT_URDF = R"(
<?xml version="1.0"?>
<robot name="fixed_joint_test">
  <link name="base_link">
    <collision>
      <geometry><cylinder radius="0.05" length="0.1"/></geometry>
    </collision>
  </link>

  <link name="link1">
    <collision>
      <origin xyz="0 0 0.1" rpy="0 0 0"/>
      <geometry><cylinder radius="0.04" length="0.2"/></geometry>
    </collision>
  </link>

  <link name="link1_part2">
    <collision>
      <origin xyz="0.1 0 0.05" rpy="0 0 0"/>
      <geometry><box size="0.08 0.08 0.1"/></geometry>
    </collision>
  </link>

  <link name="link2">
    <collision>
      <origin xyz="0 0 0.15" rpy="0 0 0"/>
      <geometry><cylinder radius="0.03" length="0.3"/></geometry>
    </collision>
  </link>

  <joint name="joint1" type="revolute">
    <parent link="base_link"/>
    <child link="link1"/>
    <origin xyz="0 0 0.1" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
    <limit lower="-3.14" upper="3.14" effort="100" velocity="1"/>
  </joint>

  <joint name="fixed_joint" type="fixed">
    <parent link="link1"/>
    <child link="link1_part2"/>
    <origin xyz="0 0 0.2" rpy="0 0 0"/>
  </joint>

  <joint name="joint2" type="revolute">
    <parent link="link1"/>
    <child link="link2"/>
    <origin xyz="0 0 0.3" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
    <limit lower="-3.14" upper="3.14" effort="100" velocity="1"/>
  </joint>
</robot>
)";

static const char *EMPTY_SRDF = R"(
<?xml version="1.0"?>
<robot name="test">
</robot>
)";

// SRDF that disables some link pairs (for testing partial/full SRDF merge logic)
static const char *PARTIAL_SRDF = R"(
<?xml version="1.0"?>
<robot name="fixed_joint_test">
  <disable_collisions link1="base_link" link2="link1" reason="Adjacent"/>
  <disable_collisions link1="base_link" link2="link1_part2" reason="Adjacent"/>
  <disable_collisions link1="link1" link2="link2" reason="Adjacent"/>
</robot>
)";

// SRDF where ALL source links in the merged group are disabled vs base_link
static const char *FULL_DISABLE_SRDF = R"(
<?xml version="1.0"?>
<robot name="fixed_joint_test">
  <disable_collisions link1="base_link" link2="link1" reason="Adjacent"/>
  <disable_collisions link1="base_link" link2="link1_part2" reason="Adjacent"/>
  <disable_collisions link1="link1" link2="link2" reason="Adjacent"/>
  <disable_collisions link1="link1_part2" link2="link2" reason="Adjacent"/>
</robot>
)";

// URDF with no fixed joints (single geometry per joint)
static const char *NO_MERGE_URDF = R"(
<?xml version="1.0"?>
<robot name="no_merge_test">
  <link name="base_link">
    <collision>
      <geometry><cylinder radius="0.05" length="0.1"/></geometry>
    </collision>
  </link>

  <link name="link1">
    <collision>
      <geometry><cylinder radius="0.04" length="0.3"/></geometry>
    </collision>
  </link>

  <joint name="joint1" type="revolute">
    <parent link="base_link"/>
    <child link="link1"/>
    <origin xyz="0 0 0.1" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
    <limit lower="-3.14" upper="3.14" effort="100" velocity="1"/>
  </joint>
</robot>
)";

// URDF with multiple fixed-joint groups on different joints
static const char *MULTI_GROUP_URDF = R"(
<?xml version="1.0"?>
<robot name="multi_group_test">
  <link name="base_link">
    <collision>
      <geometry><cylinder radius="0.05" length="0.1"/></geometry>
    </collision>
  </link>

  <link name="base_sensor">
    <collision>
      <origin xyz="0.1 0 0" rpy="0 0 0"/>
      <geometry><box size="0.04 0.04 0.04"/></geometry>
    </collision>
  </link>

  <link name="link1">
    <collision>
      <geometry><cylinder radius="0.04" length="0.3"/></geometry>
    </collision>
  </link>

  <link name="link1_camera">
    <collision>
      <origin xyz="0.05 0 0" rpy="0 0 0"/>
      <geometry><box size="0.06 0.04 0.03"/></geometry>
    </collision>
  </link>

  <joint name="base_sensor_joint" type="fixed">
    <parent link="base_link"/>
    <child link="base_sensor"/>
    <origin xyz="0 0 0.05" rpy="0 0 0"/>
  </joint>

  <joint name="joint1" type="revolute">
    <parent link="base_link"/>
    <child link="link1"/>
    <origin xyz="0 0 0.1" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
    <limit lower="-3.14" upper="3.14" effort="100" velocity="1"/>
  </joint>

  <joint name="link1_camera_joint" type="fixed">
    <parent link="link1"/>
    <child link="link1_camera"/>
    <origin xyz="0 0 0.15" rpy="0 0 0"/>
  </joint>
</robot>
)";

// =============================================================================
// Helper
// =============================================================================

static int findCapsuleByLink( const std::vector<Capsule> &capsules, const std::string &link_name )
{
  for ( size_t i = 0; i < capsules.size(); ++i ) {
    for ( const auto &name : capsules[i].source_link_names ) {
      if ( name == link_name )
        return static_cast<int>( i );
    }
  }
  return -1;
}

// =============================================================================
// Tests
// =============================================================================

// Fixed joint geometries on the same parentJoint should be merged into one capsule
TEST( CapsuleMerging, FixedJointMerge )
{
  pinocchio::Model model;
  pinocchio::urdf::buildModelFromXML( FIXED_JOINT_URDF, model );

  CapsuleModel capsule_model( model, FIXED_JOINT_URDF, EMPTY_SRDF );
  const auto &capsules = capsule_model.capsules();

  // base_link: 1 geometry on universe joint → 1 capsule (no merge, single item)
  // link1 + link1_part2: 2 geometries on joint1 → merged into 1 capsule
  // link2: 1 geometry on joint2 → 1 capsule
  EXPECT_EQ( capsules.size(), 3u );

  // Find the merged capsule (should contain both link1 and link1_part2)
  int merged_idx = findCapsuleByLink( capsules, "link1" );
  ASSERT_GE( merged_idx, 0 );
  const auto &merged = capsules[merged_idx];

  EXPECT_EQ( merged.source_link_names.size(), 2u );
  bool has_link1 = false, has_link1_part2 = false;
  for ( const auto &name : merged.source_link_names ) {
    if ( name == "link1" )
      has_link1 = true;
    if ( name == "link1_part2" )
      has_link1_part2 = true;
  }
  EXPECT_TRUE( has_link1 );
  EXPECT_TRUE( has_link1_part2 );
}

// No merging when each joint has a single geometry
TEST( CapsuleMerging, NoMergeWhenSingleGeometry )
{
  pinocchio::Model model;
  pinocchio::urdf::buildModelFromXML( NO_MERGE_URDF, model );

  CapsuleModel capsule_model( model, NO_MERGE_URDF, EMPTY_SRDF );
  const auto &capsules = capsule_model.capsules();

  EXPECT_EQ( capsules.size(), 2u );
  for ( const auto &cap : capsules ) { EXPECT_EQ( cap.source_link_names.size(), 1u ); }
}

TEST( CapsuleMerging, SingleBoxSphereGroupSamplesFaces )
{
  const std::string urdf = R"(
<?xml version="1.0"?>
<robot name="single_box">
  <link name="base_link">
    <collision><geometry><box size="0.2 0.2 0.2"/></geometry></collision>
  </link>
</robot>
)";
  pinocchio::Model model;
  pinocchio::urdf::buildModelFromXML( urdf, model );

  CapsuleModel capsule_model( model, urdf, EMPTY_SRDF );
  ASSERT_EQ( capsule_model.sphereGroups().size(), 1u );
  EXPECT_GT( capsule_model.sphereGroups()[0].size(), 8u );
}

// Merged capsule must enclose all original collision geometries.
// Verification via weighted sphere containment (exact for all primitive types).
TEST( CapsuleMerging, MergedCapsuleEnclosesOriginals )
{
  pinocchio::Model model;
  pinocchio::urdf::buildModelFromXML( FIXED_JOINT_URDF, model );

  pinocchio::GeometryModel geom_model;
  {
    std::istringstream s( FIXED_JOINT_URDF );
    pinocchio::urdf::buildGeom( model, s, pinocchio::COLLISION, geom_model );
  }

  CapsuleModel merged_model( model, FIXED_JOINT_URDF, EMPTY_SRDF );

  // Find the merged capsule on joint1
  int merged_idx = findCapsuleByLink( merged_model.capsules(), "link1" );
  ASSERT_GE( merged_idx, 0 );
  const auto &merged = merged_model.capsules()[merged_idx];

  // For each geometry on joint1, extract weighted spheres and verify they're enclosed
  for ( size_t gi = 0; gi < geom_model.geometryObjects.size(); ++gi ) {
    const auto &geom_obj = geom_model.geometryObjects[gi];
    if ( geom_obj.parentJoint != merged.parent_joint )
      continue;

    try {
      auto spheres = extractWeightedSpheres( *geom_obj.geometry );
      for ( auto &s : spheres ) { s.center = geom_obj.placement.act( s.center ); }
      for ( const auto &s : spheres ) {
        double violation = sphereContainmentViolation( s, merged );
        EXPECT_LE( violation, 1e-10 ) << "Sphere at " << s.center.transpose() << " r=" << s.radius
                                      << " violates merged capsule by " << violation;
      }
    } catch ( const std::runtime_error & ) {
      // skip unsupported geometries
    }
  }
}

// Merged capsule world-frame positions should be correct at various configurations
TEST( CapsuleMerging, MergedPlacementCorrectness )
{
  pinocchio::Model model;
  pinocchio::urdf::buildModelFromXML( FIXED_JOINT_URDF, model );
  pinocchio::Data data( model );

  CapsuleModel capsule_model( model, FIXED_JOINT_URDF, EMPTY_SRDF );

  std::vector<Eigen::VectorXd> configs;
  configs.push_back( pinocchio::neutral( model ) );
  configs.push_back( ( Eigen::VectorXd( 2 ) << 0.5, -1.0 ).finished() );
  configs.push_back( ( Eigen::VectorXd( 2 ) << -1.2, 0.8 ).finished() );
  configs.push_back( pinocchio::randomConfiguration( model ) );

  for ( const auto &q : configs ) {
    pinocchio::forwardKinematics( model, data, q );
    pinocchio::updateFramePlacements( model, data );
    capsule_model.updatePlacements( model, data );

    const auto &capsules = capsule_model.capsules();
    const auto &wc = capsule_model.worldCapsules();

    for ( size_t i = 0; i < capsules.size(); ++i ) {
      const auto &cap = capsules[i];
      pinocchio::SE3 oMj;
      if ( cap.parent_joint > 0 ) {
        oMj = data.oMi[cap.parent_joint];
      } else {
        oMj = pinocchio::SE3::Identity();
      }
      Eigen::Vector3d exp_p0 = oMj.act( cap.p0 );
      Eigen::Vector3d exp_p1 = oMj.act( cap.p1 );

      EXPECT_TRUE( wc[i].p0.isApprox( exp_p0, 1e-10 ) )
          << "Capsule " << i << " p0 mismatch at q=(" << q.transpose() << ")";
      EXPECT_TRUE( wc[i].p1.isApprox( exp_p1, 1e-10 ) )
          << "Capsule " << i << " p1 mismatch at q=(" << q.transpose() << ")";
    }
  }
}

// Jacobian finite-difference verification for merged capsules
TEST( CapsuleMerging, MergedJacobianCorrectness )
{
  pinocchio::Model model;
  pinocchio::urdf::buildModelFromXML( FIXED_JOINT_URDF, model );
  pinocchio::Data data( model );

  CapsuleModel capsule_model( model, FIXED_JOINT_URDF, EMPTY_SRDF );

  Eigen::VectorXd q( 2 );
  q << 0.5, -1.0;

  pinocchio::forwardKinematics( model, data, q );
  pinocchio::updateFramePlacements( model, data );
  pinocchio::computeJointJacobians( model, data, q );
  capsule_model.updatePlacements( model, data );

  auto results = capsule_model.computeDistancesWithJacobians( model, data, 1e6 );
  ASSERT_FALSE( results.empty() );

  const double h = 1e-7;

  for ( const auto &res : results ) {
    for ( int i = 0; i < model.nv; ++i ) {
      Eigen::VectorXd q_plus = q, q_minus = q;
      q_plus( i ) += h;
      q_minus( i ) -= h;

      pinocchio::forwardKinematics( model, data, q_plus );
      pinocchio::updateFramePlacements( model, data );
      capsule_model.updatePlacements( model, data );
      auto dp = capsule_model.computeAllDistances();

      pinocchio::forwardKinematics( model, data, q_minus );
      pinocchio::updateFramePlacements( model, data );
      capsule_model.updatePlacements( model, data );
      auto dm = capsule_model.computeAllDistances();

      double fd = ( dp[res.pair_idx].distance - dm[res.pair_idx].distance ) / ( 2.0 * h );

      EXPECT_NEAR( res.dd_dq( i ), fd, 1e-4 )
          << "Jacobian mismatch at pair " << res.pair_idx << ", joint " << i;
    }
  }
}

// When ALL source links in a merged group are disabled vs another link, the pair is skipped
TEST( CapsuleMerging, SRDFAllDisabledMerge )
{
  pinocchio::Model model;
  pinocchio::urdf::buildModelFromXML( FIXED_JOINT_URDF, model );

  // FULL_DISABLE_SRDF disables (base_link, link1), (base_link, link1_part2),
  // (link1, link2), and (link1_part2, link2).
  // So merged{link1,link1_part2} vs base_link: ALL disabled → skip
  // And merged{link1,link1_part2} vs link2: ALL disabled → skip
  // Only remaining: base_link vs link2 (not disabled)
  CapsuleModel capsule_model( model, FIXED_JOINT_URDF, FULL_DISABLE_SRDF );

  EXPECT_EQ( capsule_model.pairs().size(), 1u );

  // Verify the active pair is base_link vs link2
  const auto &capsules = capsule_model.capsules();
  const auto &pair = capsule_model.pairs()[0];
  const auto &names_a = capsules[pair.capsule_a].source_link_names;
  const auto &names_b = capsules[pair.capsule_b].source_link_names;

  auto hasName = []( const std::vector<std::string> &v, const std::string &n ) {
    return std::find( v.begin(), v.end(), n ) != v.end();
  };

  bool is_base_vs_link2 = ( hasName( names_a, "base_link" ) && hasName( names_b, "link2" ) ) ||
                          ( hasName( names_a, "link2" ) && hasName( names_b, "base_link" ) );
  EXPECT_TRUE( is_base_vs_link2 );
}

// When only SOME source links are disabled, the pair should remain active
TEST( CapsuleMerging, SRDFPartialDisabledMerge )
{
  pinocchio::Model model;
  pinocchio::urdf::buildModelFromXML( FIXED_JOINT_URDF, model );

  // PARTIAL_SRDF disables (base_link, link1), (base_link, link1_part2), (link1, link2)
  // but NOT (link1_part2, link2).
  // So merged{link1,link1_part2} vs link2: NOT all disabled → pair remains active
  // merged{link1,link1_part2} vs base_link: ALL disabled → pair skipped
  // base_link vs link2: not disabled → active
  CapsuleModel capsule_model( model, FIXED_JOINT_URDF, PARTIAL_SRDF );

  // Expected: 2 active pairs (merged vs link2, base_link vs link2)
  EXPECT_EQ( capsule_model.pairs().size(), 2u );
}

// Multiple joints with fixed sub-links → each group merges independently
TEST( CapsuleMerging, MultipleGroupsMerge )
{
  pinocchio::Model model;
  pinocchio::urdf::buildModelFromXML( MULTI_GROUP_URDF, model );

  CapsuleModel capsule_model( model, MULTI_GROUP_URDF, EMPTY_SRDF );
  const auto &capsules = capsule_model.capsules();

  // base_link + base_sensor share universe joint (parentJoint=0) → merged into 1
  // link1 + link1_camera share joint1 → merged into 1
  // Total: 2 capsules
  EXPECT_EQ( capsules.size(), 2u );

  // Find base group
  int base_idx = findCapsuleByLink( capsules, "base_link" );
  ASSERT_GE( base_idx, 0 );
  EXPECT_EQ( capsules[base_idx].source_link_names.size(), 2u );

  // Find link1 group
  int link1_idx = findCapsuleByLink( capsules, "link1" );
  ASSERT_GE( link1_idx, 0 );
  EXPECT_EQ( capsules[link1_idx].source_link_names.size(), 2u );

  // They should be on different joints
  EXPECT_NE( capsules[base_idx].parent_joint, capsules[link1_idx].parent_joint );
}

// =============================================================================
// Sphere extraction tests
// =============================================================================

TEST( CapsuleMerging, ExtractWeightedSpheresSphere )
{
  coal::Sphere sph( 0.1 );
  auto spheres = extractWeightedSpheres( sph );
  ASSERT_EQ( spheres.size(), 1u );
  EXPECT_DOUBLE_EQ( spheres[0].radius, 0.1 );
  EXPECT_TRUE( spheres[0].center.isZero() );
}

TEST( CapsuleMerging, ExtractWeightedSpheresCylinder )
{
  // Tall cylinder: R=0.05, halfLength=0.2 (H >= R)
  // Spheres along axis with Eberly trick: R' = sqrt(2)*R, spacing <= 2*R
  // z_lo = -(H-R) = -0.15, z_hi = +(H-R) = 0.15, span = 0.3
  // n = max(2, ceil(span/(2R)) + 1) = max(2, ceil(3.0+eps)+1) = 5
  coal::Cylinder cyl( 0.05, 0.4 ); // radius=0.05, halfLength=0.2
  auto spheres = extractWeightedSpheres( cyl );
  ASSERT_GE( spheres.size(), 2u );

  const double expected_r = 0.05 * std::sqrt( 2.0 );
  for ( const auto &s : spheres ) { EXPECT_NEAR( s.radius, expected_r, 1e-12 ); }
  // First and last spheres at z_lo and z_hi
  EXPECT_NEAR( spheres.front().center.z(), -0.15, 1e-12 );
  EXPECT_NEAR( spheres.back().center.z(), 0.15, 1e-12 );
  // All spheres on the z axis
  for ( const auto &s : spheres ) {
    EXPECT_NEAR( s.center.x(), 0.0, 1e-12 );
    EXPECT_NEAR( s.center.y(), 0.0, 1e-12 );
  }
  // Spacing between adjacent spheres <= 2*R for barrel coverage
  for ( size_t i = 1; i < spheres.size(); ++i ) {
    double dz = spheres[i].center.z() - spheres[i - 1].center.z();
    EXPECT_LE( dz, 2.0 * 0.05 + 1e-12 );
  }
}

TEST( CapsuleMerging, ExtractWeightedSpheresFlatCylinder )
{
  // Flat cylinder: H < R (like Athena flipper wheels)
  const double R = 0.1035;
  const double H_half = 0.0235;          // halfLength
  coal::Cylinder cyl( R, 2.0 * H_half ); // radius=0.1035, halfLength=0.0235

  auto spheres = extractWeightedSpheres( cyl );

  // Rim-point approach: N rim points on top + N on bottom + 2 center points
  const int expected_N = std::max( 12, static_cast<int>( std::ceil( 2.0 * M_PI * R / H_half ) ) );
  EXPECT_EQ( spheres.size(), static_cast<size_t>( 2 * expected_N + 2 ) );

  // All spheres should have zero radius (rim points, not inflated spheres)
  for ( const auto &s : spheres ) { EXPECT_DOUBLE_EQ( s.radius, 0.0 ); }

  // Sphere centers should be at z = +H or z = -H (top/bottom rims)
  for ( const auto &s : spheres ) {
    EXPECT_TRUE( std::abs( s.center.z() - H_half ) < 1e-12 || std::abs( s.center.z() + H_half ) < 1e-12 )
        << "Sphere center z=" << s.center.z() << " not at +/-H_half=" << H_half;
  }

  // Rim points should be on the circle of radius R
  // (last two are center points at (0,0,+/-H))
  for ( size_t i = 0; i < spheres.size() - 2; ++i ) {
    double dist_from_axis = std::sqrt( spheres[i].center.x() * spheres[i].center.x() +
                                       spheres[i].center.y() * spheres[i].center.y() );
    EXPECT_NEAR( dist_from_axis, R, 1e-10 );
  }

  // Center points should be at origin in x,y
  EXPECT_NEAR( spheres[spheres.size() - 2].center.x(), 0.0, 1e-12 );
  EXPECT_NEAR( spheres[spheres.size() - 2].center.y(), 0.0, 1e-12 );
  EXPECT_NEAR( spheres[spheres.size() - 1].center.x(), 0.0, 1e-12 );
  EXPECT_NEAR( spheres[spheres.size() - 1].center.y(), 0.0, 1e-12 );
}

TEST( CapsuleMerging, FlatCylinderEnclosingCapsuleContainment )
{
  // Verify that the enclosing capsule from flat cylinder rim points fully contains the cylinder.
  // (Individual zero-radius rim points don't cover the surface, but the enclosing capsule does.)
  const double R = 0.1035;
  const double H_half = 0.0235;
  coal::Cylinder cyl( R, 2.0 * H_half );

  auto spheres = extractWeightedSpheres( cyl );
  auto capsule = minimumEnclosingCapsule( spheres, 0, { "test_link" } );

  // Sample points on the cylinder surface and verify each is inside the enclosing capsule
  std::mt19937 rng( 42 );
  std::uniform_real_distribution<double> angle_dist( 0.0, 2.0 * M_PI );
  std::uniform_real_distribution<double> z_dist( -H_half, H_half );
  std::uniform_real_distribution<double> r_dist( 0.0, R );

  auto pointInCapsule = [&]( const Eigen::Vector3d &pt ) {
    return test_utils::pointToCapsuleSurface( pt, capsule ) <= 1e-6;
  };

  // Barrel surface
  for ( int i = 0; i < 2000; ++i ) {
    double theta = angle_dist( rng );
    double z = z_dist( rng );
    Eigen::Vector3d pt( R * std::cos( theta ), R * std::sin( theta ), z );
    EXPECT_TRUE( pointInCapsule( pt ) )
        << "Barrel point (" << pt.transpose() << ") not inside enclosing capsule";
  }

  // End caps
  for ( int end = 0; end < 2; ++end ) {
    double z = ( end == 0 ) ? -H_half : H_half;
    for ( int i = 0; i < 1000; ++i ) {
      double r = r_dist( rng );
      double theta = angle_dist( rng );
      Eigen::Vector3d pt( r * std::cos( theta ), r * std::sin( theta ), z );
      EXPECT_TRUE( pointInCapsule( pt ) )
          << "End cap point (" << pt.transpose() << ") not inside enclosing capsule";
    }
  }

  // The capsule radius should be close to R (much tighter than the old sqrt(2)*R approach)
  EXPECT_LT( capsule.radius, R * 1.1 )
      << "Enclosing capsule radius " << capsule.radius << " is too large vs cylinder R=" << R;
}

TEST( CapsuleMerging, ExtractWeightedSpheresBox )
{
  coal::Box box( 0.2, 0.4, 0.6 ); // halfSide = (0.1, 0.2, 0.3)
  auto spheres = extractWeightedSpheres( box );
  ASSERT_EQ( spheres.size(), 8u );
  for ( const auto &s : spheres ) {
    EXPECT_DOUBLE_EQ( s.radius, 0.0 );
    EXPECT_NEAR( std::abs( s.center.x() ), 0.1, 1e-12 );
    EXPECT_NEAR( std::abs( s.center.y() ), 0.2, 1e-12 );
    EXPECT_NEAR( std::abs( s.center.z() ), 0.3, 1e-12 );
  }
}

TEST( CapsuleMerging, ExtractWeightedSpheresCapsule )
{
  coal::Capsule cap( 0.03, 0.3 ); // radius=0.03, halfLength=0.15
  auto spheres = extractWeightedSpheres( cap );
  ASSERT_EQ( spheres.size(), 2u );
  EXPECT_DOUBLE_EQ( spheres[0].radius, 0.03 );
  EXPECT_DOUBLE_EQ( spheres[1].radius, 0.03 );
  EXPECT_DOUBLE_EQ( spheres[0].center.z(), -0.15 );
  EXPECT_DOUBLE_EQ( spheres[1].center.z(), 0.15 );
}

// =============================================================================
// Multi-capsule splitting tests
// =============================================================================

TEST( CapsuleMerging, ComputePCA )
{
  // Spheres along x-axis → primary axis should be x
  std::vector<WeightedSphere> spheres;
  spheres.push_back( { Eigen::Vector3d( -1, 0, 0 ), 0.0 } );
  spheres.push_back( { Eigen::Vector3d( 1, 0, 0 ), 0.0 } );
  spheres.push_back( { Eigen::Vector3d( 0, 0.3, 0 ), 0.0 } );
  spheres.push_back( { Eigen::Vector3d( 0, -0.3, 0 ), 0.0 } );
  spheres.push_back( { Eigen::Vector3d( 0, 0, 0.1 ), 0.0 } );
  spheres.push_back( { Eigen::Vector3d( 0, 0, -0.1 ), 0.0 } );

  auto pca = detail::computePCA( spheres );

  // Eigenvalues ascending: λ₃ < λ₂ < λ₁
  EXPECT_LT( pca.eigenvalues( 0 ), pca.eigenvalues( 1 ) );
  EXPECT_LT( pca.eigenvalues( 1 ), pca.eigenvalues( 2 ) );

  // Primary axis (col(2)) should be roughly aligned with x
  Eigen::Vector3d primary = pca.eigenvectors.col( 2 ).normalized();
  EXPECT_GT( std::abs( primary.dot( Eigen::Vector3d::UnitX() ) ), 0.9 );

  // Secondary axis (col(1)) should be roughly aligned with y
  Eigen::Vector3d secondary = pca.eigenvectors.col( 1 ).normalized();
  EXPECT_GT( std::abs( secondary.dot( Eigen::Vector3d::UnitY() ) ), 0.9 );
}

TEST( CapsuleMerging, SplitElongatedCrossSection )
{
  // Create an elongated cross-section: spheres spread wide along x, narrow along z,
  // with primary axis along y (the "long" dimension)
  std::vector<WeightedSphere> spheres;
  for ( double x : { -0.2, -0.1, 0.0, 0.1, 0.2 } ) {
    spheres.push_back( { Eigen::Vector3d( x, -0.3, 0 ), 0.01 } );
    spheres.push_back( { Eigen::Vector3d( x, 0.3, 0 ), 0.01 } );
  }

  auto multi = minimumEnclosingCapsules( spheres, 1, { "test_link" }, 4 );

  // Should produce more than 1 capsule for this elongated distribution
  EXPECT_GT( multi.capsules.size(), 1u );
  EXPECT_LE( multi.capsules.size(), 4u );

  // All capsules should share the same parent_joint and source_link_names
  for ( const auto &cap : multi.capsules ) {
    EXPECT_EQ( cap.parent_joint, 1u );
    EXPECT_EQ( cap.source_link_names.size(), 1u );
    EXPECT_EQ( cap.source_link_names[0], "test_link" );
  }
}

TEST( CapsuleMerging, CircularCrossSectionSplitReducesVolume )
{
  // Circular distribution in xz-plane, primary axis along y.
  // Splitting along the principal (y) axis can still reduce total volume
  // by using shorter capsules even though cross-section is circular.
  std::vector<WeightedSphere> spheres;
  for ( int i = 0; i < 8; ++i ) {
    double angle = i * M_PI / 4.0;
    double x = 0.1 * std::cos( angle );
    double z = 0.1 * std::sin( angle );
    spheres.push_back( { Eigen::Vector3d( x, -0.3, z ), 0.01 } );
    spheres.push_back( { Eigen::Vector3d( x, 0.3, z ), 0.01 } );
  }

  auto single = minimumEnclosingCapsule( spheres, 1, { "test_link" } );
  double single_vol = capsuleVolume( single );

  auto multi = minimumEnclosingCapsules( spheres, 1, { "test_link" }, 4 );

  // If split occurred, total volume must be less than single
  if ( multi.capsules.size() > 1 ) {
    double multi_vol = 0.0;
    for ( const auto &cap : multi.capsules ) { multi_vol += capsuleVolume( cap ); }
    EXPECT_LT( multi_vol, single_vol );
  }

  // All original spheres must be covered
  for ( const auto &sphere : spheres ) {
    bool covered = false;
    for ( const auto &cap : multi.capsules ) {
      if ( sphereContainmentViolation( sphere, cap ) <= 1e-9 ) {
        covered = true;
        break;
      }
    }
    EXPECT_TRUE( covered );
  }
}

TEST( CapsuleMerging, SplitCoverage )
{
  // Elongated cross-section
  std::vector<WeightedSphere> spheres;
  for ( double x : { -0.2, -0.1, 0.0, 0.1, 0.2 } ) {
    spheres.push_back( { Eigen::Vector3d( x, -0.3, 0 ), 0.02 } );
    spheres.push_back( { Eigen::Vector3d( x, 0.3, 0 ), 0.02 } );
  }

  auto multi = minimumEnclosingCapsules( spheres, 1, { "test_link" }, 4 );

  // Every original sphere must be enclosed by at least one capsule
  for ( const auto &sphere : spheres ) {
    bool covered = false;
    for ( const auto &cap : multi.capsules ) {
      if ( sphereContainmentViolation( sphere, cap ) <= 1e-9 ) {
        covered = true;
        break;
      }
    }
    EXPECT_TRUE( covered ) << "Sphere at " << sphere.center.transpose() << " r=" << sphere.radius
                           << " not covered by any capsule";
  }
}

TEST( CapsuleMerging, SplitVolumeReduction )
{
  // Elongated cross-section should have less total volume when split
  std::vector<WeightedSphere> spheres;
  for ( double x : { -0.2, -0.1, 0.0, 0.1, 0.2 } ) {
    spheres.push_back( { Eigen::Vector3d( x, -0.3, 0 ), 0.01 } );
    spheres.push_back( { Eigen::Vector3d( x, 0.3, 0 ), 0.01 } );
  }

  auto single_cap = minimumEnclosingCapsule( spheres, 1, { "test_link" } );
  double single_vol = capsuleVolume( single_cap );

  auto multi = minimumEnclosingCapsules( spheres, 1, { "test_link" }, 4 );

  if ( multi.capsules.size() > 1 ) {
    double multi_vol = 0.0;
    for ( const auto &cap : multi.capsules ) { multi_vol += capsuleVolume( cap ); }
    EXPECT_LT( multi_vol, single_vol )
        << "Multi-capsule volume " << multi_vol << " should be less than single " << single_vol;
  }
}

TEST( CapsuleMerging, SplitOnlyWhenVolumeReduced )
{
  // Square cross-section around z-axis. Splitting along z (principal axis)
  // may still reduce volume. Key invariant: if split, volume must be lower.
  std::vector<WeightedSphere> spheres;
  spheres.push_back( { Eigen::Vector3d( 0.05, 0.05, -0.3 ), 0.02 } );
  spheres.push_back( { Eigen::Vector3d( -0.05, 0.05, -0.3 ), 0.02 } );
  spheres.push_back( { Eigen::Vector3d( 0.05, -0.05, -0.3 ), 0.02 } );
  spheres.push_back( { Eigen::Vector3d( -0.05, -0.05, -0.3 ), 0.02 } );
  spheres.push_back( { Eigen::Vector3d( 0.05, 0.05, 0.3 ), 0.02 } );
  spheres.push_back( { Eigen::Vector3d( -0.05, 0.05, 0.3 ), 0.02 } );
  spheres.push_back( { Eigen::Vector3d( 0.05, -0.05, 0.3 ), 0.02 } );
  spheres.push_back( { Eigen::Vector3d( -0.05, -0.05, 0.3 ), 0.02 } );

  auto single = minimumEnclosingCapsule( spheres, 1, { "test_link" } );
  double single_vol = capsuleVolume( single );

  auto multi = minimumEnclosingCapsules( spheres, 1, { "test_link" }, 4 );

  if ( multi.capsules.size() > 1 ) {
    double multi_vol = 0.0;
    for ( const auto &cap : multi.capsules ) { multi_vol += capsuleVolume( cap ); }
    EXPECT_LT( multi_vol, single_vol );
  }

  // All original spheres must be covered
  for ( const auto &sphere : spheres ) {
    bool covered = false;
    for ( const auto &cap : multi.capsules ) {
      if ( sphereContainmentViolation( sphere, cap ) <= 1e-9 ) {
        covered = true;
        break;
      }
    }
    EXPECT_TRUE( covered );
  }
}

TEST( CapsuleMerging, MaxCapsulesOneDisablesSplitting )
{
  // Even elongated distribution should stay as one capsule with max_capsules=1
  std::vector<WeightedSphere> spheres;
  for ( double x : { -0.2, -0.1, 0.0, 0.1, 0.2 } ) {
    spheres.push_back( { Eigen::Vector3d( x, -0.3, 0 ), 0.01 } );
    spheres.push_back( { Eigen::Vector3d( x, 0.3, 0 ), 0.01 } );
  }

  auto multi = minimumEnclosingCapsules( spheres, 1, { "test_link" }, 1 );
  EXPECT_EQ( multi.capsules.size(), 1u );
}

TEST( CapsuleMerging, PreferCapsuleFit )
{
  EXPECT_TRUE( detail::preferCapsuleFit( 2, 1.5, 1, 1.0 ) );
  EXPECT_FALSE( detail::preferCapsuleFit( 2, 1.51, 1, 1.0 ) );
  EXPECT_TRUE( detail::preferCapsuleFit( 1, 0.69, 2, 1.0 ) );
  EXPECT_FALSE( detail::preferCapsuleFit( 1, 0.7, 2, 1.0 ) );
  EXPECT_TRUE( detail::preferCapsuleFit( 2, 0.9, 2, 1.0 ) );
  EXPECT_FALSE( detail::preferCapsuleFit( 2, 1.0, 2, 1.0 ) );
}

TEST( CapsuleMerging, CapsuleVolume )
{
  Capsule cap;
  cap.p0 = Eigen::Vector3d( 0, 0, 0 );
  cap.p1 = Eigen::Vector3d( 0, 0, 1.0 );
  cap.radius = 0.5;

  double vol = capsuleVolume( cap );
  // V = pi * R^2 * L + 4/3 * pi * R^3
  double expected = M_PI * 0.25 * 1.0 + ( 4.0 / 3.0 ) * M_PI * 0.125;
  EXPECT_NEAR( vol, expected, 1e-10 );
}

TEST( CapsuleMerging, SplitIntegrationWithCapsuleModel )
{
  pinocchio::Model model;
  pinocchio::urdf::buildModelFromXML( FIXED_JOINT_URDF, model );

  // max_capsules_per_group=4 — allows splitting
  CapsuleModel split_model( model, FIXED_JOINT_URDF, EMPTY_SRDF,
                            std::numeric_limits<double>::infinity(), 4 );

  // max_capsules_per_group=1 — no splitting (default)
  CapsuleModel single_model( model, FIXED_JOINT_URDF, EMPTY_SRDF );

  // Split model should have >= as many capsules as single
  EXPECT_GE( split_model.capsules().size(), single_model.capsules().size() );

  // All split capsules from merged groups should still enclose their sphere groups.
  // Single-geometry capsules use approximateCapsules() which doesn't use the sphere
  // representation, so we only check merged groups (source_link_names.size() > 1).
  const auto &capsules = split_model.capsules();
  const auto &sphere_groups = split_model.sphereGroups();
  ASSERT_EQ( capsules.size(), sphere_groups.size() );

  for ( size_t i = 0; i < capsules.size(); ++i ) {
    if ( capsules[i].source_link_names.size() <= 1 )
      continue; // skip single-geometry
    for ( const auto &s : sphere_groups[i] ) {
      double violation = sphereContainmentViolation( s, capsules[i] );
      EXPECT_LE( violation, 1e-9 ) << "Sphere at " << s.center.transpose() << " r=" << s.radius
                                   << " violates capsule " << i << " by " << violation;
    }
  }

  // Verify that merged groups with multiple source links have proper coverage
  // (check that link1 + link1_part2 merged group covers all its spheres)
  for ( size_t i = 0; i < capsules.size(); ++i ) {
    if ( capsules[i].source_link_names.size() > 1 ) {
      // This is a merged capsule — its sphere group should be non-empty
      EXPECT_FALSE( sphere_groups[i].empty() ) << "Merged capsule " << i << " has empty sphere group";
    }
  }
}

// =============================================================================
// Analytical containment verification via weighted spheres
// =============================================================================

TEST( CapsuleMerging, SphereContainmentVerification )
{
  pinocchio::Model model;
  pinocchio::urdf::buildModelFromXML( FIXED_JOINT_URDF, model );

  pinocchio::GeometryModel geom_model;
  {
    std::istringstream s( FIXED_JOINT_URDF );
    pinocchio::urdf::buildGeom( model, s, pinocchio::COLLISION, geom_model );
  }

  CapsuleModel merged_model( model, FIXED_JOINT_URDF, EMPTY_SRDF );

  int merged_idx = findCapsuleByLink( merged_model.capsules(), "link1" );
  ASSERT_GE( merged_idx, 0 );
  const auto &merged = merged_model.capsules()[merged_idx];

  // Verify each source geometry's weighted spheres are enclosed
  for ( size_t gi = 0; gi < geom_model.geometryObjects.size(); ++gi ) {
    const auto &geom_obj = geom_model.geometryObjects[gi];
    if ( geom_obj.parentJoint != merged.parent_joint )
      continue;

    try {
      auto spheres = extractWeightedSpheres( *geom_obj.geometry );
      for ( auto &s : spheres ) { s.center = geom_obj.placement.act( s.center ); }
      for ( const auto &s : spheres ) {
        double violation = sphereContainmentViolation( s, merged );
        EXPECT_LE( violation, 1e-10 ) << "Sphere at " << s.center.transpose() << " r=" << s.radius
                                      << " violates merged capsule by " << violation;
      }
    } catch ( const std::runtime_error & ) {
      // skip unsupported
    }
  }
}
