#include <gtest/gtest.h>

#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/geometry.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/fwd.hpp>
#include <pinocchio/parsers/urdf.hpp>

#include <capsule_collision/capsule_model.hpp>

using namespace capsule_collision;

// URDF with collision geometry offsets from joint frames.
// The collision <origin> tag creates a placement offset, so parentFrame.placement != identity.
// This exercises the critical path: placement is relative to parentJoint, not parentFrame.
static const char *OFFSET_URDF = R"(
<?xml version="1.0"?>
<robot name="offset_test">
  <link name="base_link">
    <collision>
      <origin xyz="0 0 0.05" rpy="0 0 0"/>
      <geometry><cylinder radius="0.05" length="0.1"/></geometry>
    </collision>
  </link>

  <link name="link1">
    <collision>
      <origin xyz="0.1 0 0.15" rpy="0 1.5707963 0"/>
      <geometry><cylinder radius="0.04" length="0.3"/></geometry>
    </collision>
  </link>

  <link name="link2">
    <collision>
      <origin xyz="0 0.05 0.1" rpy="0 0 0"/>
      <geometry><cylinder radius="0.03" length="0.2"/></geometry>
    </collision>
  </link>

  <joint name="joint1" type="revolute">
    <parent link="base_link"/>
    <child link="link1"/>
    <origin xyz="0 0 0.1" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
    <limit lower="-3.14" upper="3.14" effort="100" velocity="1"/>
  </joint>

  <joint name="joint2" type="revolute">
    <parent link="link1"/>
    <child link="link2"/>
    <origin xyz="0 0 0.3" rpy="0 0 0"/>
    <axis xyz="0 0 1"/>
    <limit lower="-3.14" upper="3.14" effort="100" velocity="1"/>
  </joint>
</robot>
)";

static const char *EMPTY_SRDF = R"(
<?xml version="1.0"?>
<robot name="offset_test">
</robot>
)";

class CapsulePlacementTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    pinocchio::urdf::buildModelFromXML( OFFSET_URDF, model_ );
    data_ = pinocchio::Data( model_ );

    // Build geometry model separately for reference
    std::istringstream urdf_stream( OFFSET_URDF );
    pinocchio::urdf::buildGeom( model_, urdf_stream, pinocchio::COLLISION, geom_model_ );
    geom_data_ = pinocchio::GeometryData( geom_model_ );

    capsule_model_ = std::make_unique<CapsuleModel>( model_, OFFSET_URDF, EMPTY_SRDF );
  }

  /// Run FK and update both Pinocchio geometry and our capsule placements
  void updateAll( const Eigen::VectorXd &q )
  {
    pinocchio::forwardKinematics( model_, data_, q );
    pinocchio::updateFramePlacements( model_, data_ );
    pinocchio::updateGeometryPlacements( model_, data_, geom_model_, geom_data_ );
    capsule_model_->updatePlacements( model_, data_ );
  }

  /// Find capsule index by link name
  int findCapsuleByLink( const std::string &link_name ) const
  {
    const auto &capsules = capsule_model_->capsules();
    for ( size_t i = 0; i < capsules.size(); ++i ) {
      for ( const auto &name : capsules[i].source_link_names ) {
        if ( name == link_name )
          return static_cast<int>( i );
      }
    }
    return -1;
  }

  pinocchio::Model model_;
  pinocchio::Data data_;
  pinocchio::GeometryModel geom_model_;
  pinocchio::GeometryData geom_data_;
  std::unique_ptr<CapsuleModel> capsule_model_;
};

// Verify that our capsule world endpoints match the positions computed from
// Pinocchio's own updateGeometryPlacements (oMg).
// Capsule endpoints are now in parent joint frame (pre-transformed by placement).
// World endpoints should match: oMi[parent_joint] * cap.p0 == oMg * local_p0
TEST_F( CapsulePlacementTest, MatchesPinocchioGeometryPlacements )
{
  // Test at multiple configurations
  std::vector<Eigen::VectorXd> configs;
  configs.push_back( pinocchio::neutral( model_ ) );
  configs.push_back( ( Eigen::VectorXd( 2 ) << 0.5, -1.0 ).finished() );
  configs.push_back( ( Eigen::VectorXd( 2 ) << -1.2, 0.8 ).finished() );
  configs.push_back( ( Eigen::VectorXd( 2 ) << 2.5, -2.0 ).finished() );
  configs.push_back( pinocchio::randomConfiguration( model_ ) );

  // In this URDF, each link has exactly one collision geometry and each is on a
  // different parentJoint, so no merging occurs. We can match capsules to geometry
  // objects by link name.
  for ( const auto &q : configs ) {
    updateAll( q );

    const auto &world_capsules = capsule_model_->worldCapsules();

    for ( size_t gi = 0; gi < geom_model_.geometryObjects.size(); ++gi ) {
      const auto &geom_obj = geom_model_.geometryObjects[gi];
      const std::string &frame_name = model_.frames[geom_obj.parentFrame].name;

      // Find corresponding capsule
      int ci = findCapsuleByLink( frame_name );
      ASSERT_GE( ci, 0 ) << "Could not find capsule for link " << frame_name;

      const auto &wc = world_capsules[ci];

      // Compute reference world position via Pinocchio's oMg
      const pinocchio::SE3 &oMg_ref = geom_data_.oMg[gi];

      // Capsule endpoints are in joint frame = placement * geometry_local
      // So world = oMi * cap.p0 (our way) = oMg * geometry_local (Pinocchio way)
      // We need the geometry-local endpoints to compute reference.
      // For a cylinder, they are (0,0,-hL) and (0,0,hL).
      const auto *geom = geom_obj.geometry.get();
      if ( geom->getNodeType() == coal::GEOM_CYLINDER ) {
        const auto *cyl = dynamic_cast<const coal::Cylinder *>( geom );
        Eigen::Vector3d local_p0( 0, 0, -cyl->halfLength );
        Eigen::Vector3d local_p1( 0, 0, cyl->halfLength );

        Eigen::Vector3d expected_p0 = oMg_ref.act( local_p0 );
        Eigen::Vector3d expected_p1 = oMg_ref.act( local_p1 );

        EXPECT_TRUE( wc.p0.isApprox( expected_p0, 1e-8 ) )
            << "Capsule " << ci << " (" << frame_name << ") p0 mismatch at q=(" << q.transpose()
            << ")\n"
            << "  got:      " << wc.p0.transpose() << "\n"
            << "  expected: " << expected_p0.transpose();

        EXPECT_TRUE( wc.p1.isApprox( expected_p1, 1e-8 ) )
            << "Capsule " << ci << " (" << frame_name << ") p1 mismatch at q=(" << q.transpose()
            << ")\n"
            << "  got:      " << wc.p1.transpose() << "\n"
            << "  expected: " << expected_p1.transpose();
      }
    }
  }
}

// Verify that capsule dimensions match the source geometry primitives
TEST_F( CapsulePlacementTest, CapsuleDimensionsMatchGeometry )
{
  const auto &capsules = capsule_model_->capsules();

  // In this URDF all geometries are cylinders. Verify radius and half-length.
  // base_link: r=0.05, hL=0.05
  // link1: r=0.04, hL=0.15
  // link2: r=0.03, hL=0.1
  struct Expected {
    std::string link;
    double radius;
    double half_length;
  };
  std::vector<Expected> expected = {
      { "base_link", 0.05, 0.05 },
      { "link1", 0.04, 0.15 },
      { "link2", 0.03, 0.1 },
  };

  for ( const auto &e : expected ) {
    int ci = findCapsuleByLink( e.link );
    ASSERT_GE( ci, 0 ) << "Missing capsule for " << e.link;
    const auto &cap = capsules[ci];

    EXPECT_DOUBLE_EQ( cap.radius, e.radius ) << e.link << " radius mismatch";
    double cap_half_length = ( cap.p1 - cap.p0 ).norm() / 2.0;
    EXPECT_NEAR( cap_half_length, e.half_length, 1e-10 ) << e.link << " half-length mismatch";
  }
}

// Verify capsule endpoints at zero config for a specific geometry
// Link1 has collision at origin xyz="0.1 0 0.15" rpy="0 pi/2 0", cylinder(r=0.04, l=0.3)
// Joint1 is at xyz="0 0 0.1" from base.
// The cylinder axis is Z in local frame, halfLength=0.15.
// After rpy="0 pi/2 0" the Z axis of the geometry rotates to the X axis in the link frame.
// So local endpoints are (0,0,-0.15) and (0,0,0.15) in geometry frame.
// Geometry origin offset from joint1 frame: translation (0.1, 0, 0.15), rotation Ry(pi/2).
// After placement transform to joint frame:
//   Ry(pi/2) * (0,0,-0.15) = (-0.15, 0, 0), + T(0.1,0,0.15) = (-0.05, 0, 0.15)
//   Ry(pi/2) * (0,0,0.15)  = (0.15, 0, 0),  + T(0.1,0,0.15) = (0.25, 0, 0.15)
// These are the joint-frame endpoints (cap.p0, cap.p1).
TEST_F( CapsulePlacementTest, Link1EndpointsAtZeroConfig )
{
  Eigen::VectorXd q = pinocchio::neutral( model_ );
  updateAll( q );

  int link1_idx = findCapsuleByLink( "link1" );
  ASSERT_GE( link1_idx, 0 ) << "Could not find link1 capsule";

  const auto &cap = capsule_model_->capsules()[link1_idx];

  // Verify joint-frame endpoints (pre-transformed by placement)
  EXPECT_NEAR( cap.p0.x(), -0.05, 1e-8 );
  EXPECT_NEAR( cap.p0.y(), 0.0, 1e-10 );
  EXPECT_NEAR( cap.p0.z(), 0.15, 1e-8 );

  EXPECT_NEAR( cap.p1.x(), 0.25, 1e-8 );
  EXPECT_NEAR( cap.p1.y(), 0.0, 1e-10 );
  EXPECT_NEAR( cap.p1.z(), 0.15, 1e-8 );

  // At zero config, joint1 is at (0,0,0.1) in world frame.
  // World: p0 = (0,0,0.1) + (-0.05,0,0.15) = (-0.05,0,0.25)
  //        p1 = (0,0,0.1) + (0.25,0,0.15) = (0.25,0,0.25)
  const auto &wc = capsule_model_->worldCapsules()[link1_idx];
  EXPECT_NEAR( wc.p0.x(), -0.05, 1e-8 ) << "p0 world x";
  EXPECT_NEAR( wc.p0.y(), 0.0, 1e-10 ) << "p0 world y";
  EXPECT_NEAR( wc.p0.z(), 0.25, 1e-8 ) << "p0 world z";

  EXPECT_NEAR( wc.p1.x(), 0.25, 1e-8 ) << "p1 world x";
  EXPECT_NEAR( wc.p1.y(), 0.0, 1e-10 ) << "p1 world y";
  EXPECT_NEAR( wc.p1.z(), 0.25, 1e-8 ) << "p1 world z";
}

// Verify that at zero config the base_link capsule is placed correctly.
// base_link has collision at origin xyz="0 0 0.05", cylinder(r=0.05, l=0.1).
// base_link is attached to the universe joint (joint_id=0), so placement is used directly.
// Local endpoints: (0,0,-0.05) and (0,0,0.05) in geometry frame.
// Geometry placement: T(0,0,0.05).
// Joint-frame endpoints: T(0,0,0.05) * (0,0,-0.05) = (0,0,0)
//                        T(0,0,0.05) * (0,0,0.05) = (0,0,0.1)
// World = joint-frame (since parentJoint=0, universe joint, oMi = identity)
TEST_F( CapsulePlacementTest, BaseEndpointsAtZeroConfig )
{
  Eigen::VectorXd q = pinocchio::neutral( model_ );
  updateAll( q );

  int base_idx = findCapsuleByLink( "base_link" );
  ASSERT_GE( base_idx, 0 ) << "Could not find base_link capsule";

  const auto &wc = capsule_model_->worldCapsules()[base_idx];
  EXPECT_NEAR( wc.p0.x(), 0.0, 1e-10 );
  EXPECT_NEAR( wc.p0.y(), 0.0, 1e-10 );
  EXPECT_NEAR( wc.p0.z(), 0.0, 1e-10 );

  EXPECT_NEAR( wc.p1.x(), 0.0, 1e-10 );
  EXPECT_NEAR( wc.p1.y(), 0.0, 1e-10 );
  EXPECT_NEAR( wc.p1.z(), 0.1, 1e-10 );
}

// Test with a URDF containing mixed geometry types (box, sphere, cylinder)
static const char *MIXED_GEOM_URDF = R"(
<?xml version="1.0"?>
<robot name="mixed_test">
  <link name="base_link">
    <collision>
      <geometry><sphere radius="0.08"/></geometry>
    </collision>
  </link>

  <link name="link1">
    <collision>
      <origin xyz="0 0 0.15" rpy="0 0 0"/>
      <geometry><box size="0.1 0.06 0.4"/></geometry>
    </collision>
  </link>

  <link name="link2">
    <collision>
      <origin xyz="0 0 0.1" rpy="0 0 0"/>
      <geometry><cylinder radius="0.04" length="0.2"/></geometry>
    </collision>
  </link>

  <joint name="joint1" type="revolute">
    <parent link="base_link"/>
    <child link="link1"/>
    <origin xyz="0 0 0.1" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
    <limit lower="-3.14" upper="3.14" effort="100" velocity="1"/>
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

TEST( CapsulePlacementMixed, MixedGeometryTypes )
{
  pinocchio::Model model;
  pinocchio::urdf::buildModelFromXML( MIXED_GEOM_URDF, model );
  pinocchio::Data data( model );

  pinocchio::GeometryModel geom_model;
  std::istringstream urdf_stream( MIXED_GEOM_URDF );
  pinocchio::urdf::buildGeom( model, urdf_stream, pinocchio::COLLISION, geom_model );
  pinocchio::GeometryData geom_data( geom_model );

  CapsuleModel capsule_model( model, MIXED_GEOM_URDF, EMPTY_SRDF );

  // One capsule per link (no merging since each link has exactly one geometry on a separate joint)
  EXPECT_EQ( capsule_model.capsules().size(), 3u );

  // Verify by link name and expected properties
  const auto &capsules = capsule_model.capsules();
  bool has_sphere = false, has_box = false, has_cylinder = false;

  for ( const auto &cap : capsules ) {
    const std::string &name = cap.source_link_names[0];
    if ( name == "base_link" ) {
      has_sphere = true;
      EXPECT_DOUBLE_EQ( cap.radius, 0.08 );
    } else if ( name == "link1" ) {
      has_box = true;
      // Box 0.1 x 0.06 x 0.4 → halfSide (0.05, 0.03, 0.2)
      // Longest axis is Z (0.2), radius = sqrt(0.05^2 + 0.03^2)
      EXPECT_NEAR( cap.radius, std::sqrt( 0.05 * 0.05 + 0.03 * 0.03 ), 1e-10 );
      // Half-length along longest axis
      double cap_half_length = ( cap.p1 - cap.p0 ).norm() / 2.0;
      EXPECT_NEAR( cap_half_length, 0.2, 1e-10 );
    } else if ( name == "link2" ) {
      has_cylinder = true;
      EXPECT_DOUBLE_EQ( cap.radius, 0.04 );
    }
  }
  EXPECT_TRUE( has_sphere );
  EXPECT_TRUE( has_box );
  EXPECT_TRUE( has_cylinder );

  // Verify placements match Pinocchio at random config
  Eigen::VectorXd q = pinocchio::randomConfiguration( model );
  pinocchio::forwardKinematics( model, data, q );
  pinocchio::updateFramePlacements( model, data );
  pinocchio::updateGeometryPlacements( model, data, geom_model, geom_data );
  capsule_model.updatePlacements( model, data );

  const auto &world_capsules = capsule_model.worldCapsules();
  for ( size_t i = 0; i < capsules.size(); ++i ) {
    const auto &cap = capsules[i];

    // Compute expected world position: oMi[parent_joint] * cap.p0
    pinocchio::SE3 oMj;
    if ( cap.parent_joint > 0 ) {
      oMj = data.oMi[cap.parent_joint];
    } else {
      oMj = pinocchio::SE3::Identity();
    }
    Eigen::Vector3d exp_p0 = oMj.act( cap.p0 );
    Eigen::Vector3d exp_p1 = oMj.act( cap.p1 );

    EXPECT_TRUE( world_capsules[i].p0.isApprox( exp_p0, 1e-10 ) )
        << "Mixed geom capsule " << i << " p0 mismatch";
    EXPECT_TRUE( world_capsules[i].p1.isApprox( exp_p1, 1e-10 ) )
        << "Mixed geom capsule " << i << " p1 mismatch";
  }
}

// Test that the Jacobian is still correct after the placement fix
// (using the offset URDF which exercises non-trivial placements)
TEST_F( CapsulePlacementTest, JacobianWithOffsets )
{
  // Use a config where capsules are close enough to have active pairs
  Eigen::VectorXd q( 2 );
  q << 0.5, -1.0;

  pinocchio::forwardKinematics( model_, data_, q );
  pinocchio::updateFramePlacements( model_, data_ );
  pinocchio::computeJointJacobians( model_, data_, q );
  capsule_model_->updatePlacements( model_, data_ );

  auto results = capsule_model_->computeDistancesWithJacobians( model_, data_, 1e6 );
  ASSERT_FALSE( results.empty() );

  // Finite difference verification
  const double h = 1e-7;

  for ( const auto &res : results ) {
    const Eigen::RowVectorXd &dd_dq = res.dd_dq;

    for ( int i = 0; i < model_.nv; ++i ) {
      Eigen::VectorXd q_plus = q, q_minus = q;
      q_plus( i ) += h;
      q_minus( i ) -= h;

      pinocchio::forwardKinematics( model_, data_, q_plus );
      pinocchio::updateFramePlacements( model_, data_ );
      capsule_model_->updatePlacements( model_, data_ );
      auto dp = capsule_model_->computeAllDistances();

      pinocchio::forwardKinematics( model_, data_, q_minus );
      pinocchio::updateFramePlacements( model_, data_ );
      capsule_model_->updatePlacements( model_, data_ );
      auto dm = capsule_model_->computeAllDistances();

      double fd = ( dp[res.pair_idx].distance - dm[res.pair_idx].distance ) / ( 2.0 * h );

      EXPECT_NEAR( dd_dq( i ), fd, 1e-4 )
          << "Jacobian mismatch at pair " << res.pair_idx << ", joint " << i
          << ": analytical=" << dd_dq( i ) << " fd=" << fd;
    }
  }
}
