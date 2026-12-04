#include <gtest/gtest.h>

#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/fwd.hpp>
#include <pinocchio/parsers/urdf.hpp>

#include <capsule_collision/capsule_model.hpp>

#include <cmath>
#include <fstream>
#include <sstream>

using namespace capsule_collision;

// Minimal 2-link robot URDF for testing
static const char *TWO_LINK_URDF = R"(
<?xml version="1.0"?>
<robot name="two_link">
  <link name="base_link">
    <collision>
      <geometry><cylinder radius="0.05" length="0.1"/></geometry>
    </collision>
  </link>

  <link name="link1">
    <collision>
      <origin xyz="0 0 0.15" rpy="0 0 0"/>
      <geometry><cylinder radius="0.04" length="0.3"/></geometry>
    </collision>
  </link>

  <link name="link2">
    <collision>
      <origin xyz="0 0 0.1" rpy="0 0 0"/>
      <geometry><cylinder radius="0.03" length="0.2"/></geometry>
    </collision>
  </link>

  <joint name="joint1" type="revolute">
    <parent link="base_link"/>
    <child link="link1"/>
    <origin xyz="0 0 0.05" rpy="0 0 0"/>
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

static const char *TWO_LINK_SRDF = R"(
<?xml version="1.0"?>
<robot name="two_link">
  <disable_collisions link1="base_link" link2="link1" reason="Adjacent"/>
  <disable_collisions link1="link1" link2="link2" reason="Adjacent"/>
</robot>
)";

class CapsuleJacobianTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    pinocchio::urdf::buildModelFromXML( TWO_LINK_URDF, model_ );
    data_ = pinocchio::Data( model_ );

    capsule_model_ = std::make_unique<CapsuleModel>( model_, TWO_LINK_URDF, TWO_LINK_SRDF );
  }

  void updateFK( const Eigen::VectorXd &q )
  {
    pinocchio::forwardKinematics( model_, data_, q );
    pinocchio::updateFramePlacements( model_, data_ );
    pinocchio::computeJointJacobians( model_, data_, q );
    capsule_model_->updatePlacements( model_, data_ );
  }

  pinocchio::Model model_;
  pinocchio::Data data_;
  std::unique_ptr<CapsuleModel> capsule_model_;
};

TEST_F( CapsuleJacobianTest, CapsuleCount )
{
  // 3 links with collision geometry → 3 capsules
  EXPECT_EQ( capsule_model_->capsules().size(), 3u );
}

TEST_F( CapsuleJacobianTest, PairCount )
{
  // base_link-link1 disabled, link1-link2 disabled
  // Only pair: base_link-link2
  EXPECT_EQ( capsule_model_->pairs().size(), 1u );
}

TEST_F( CapsuleJacobianTest, JacobianFiniteDifference )
{
  // Verify analytical Jacobian against finite differences
  Eigen::VectorXd q = Eigen::VectorXd::Zero( model_.nv );
  q( 0 ) = 0.5;  // joint1 bent
  q( 1 ) = -1.0; // joint2 bent back (creates interesting geometry)

  updateFK( q );

  auto results = capsule_model_->computeDistancesWithJacobians( model_, data_, 1e6 );
  ASSERT_FALSE( results.empty() );

  const auto &res = results[0];
  const Eigen::RowVectorXd &dd_dq = res.dd_dq;

  // Finite difference verification
  const double h = 1e-7;
  Eigen::RowVectorXd dd_dq_fd( model_.nv );

  for ( int i = 0; i < model_.nv; ++i ) {
    Eigen::VectorXd q_plus = q;
    Eigen::VectorXd q_minus = q;
    q_plus( i ) += h;
    q_minus( i ) -= h;

    // Forward
    pinocchio::forwardKinematics( model_, data_, q_plus );
    pinocchio::updateFramePlacements( model_, data_ );
    capsule_model_->updatePlacements( model_, data_ );
    auto dists_plus = capsule_model_->computeAllDistances();

    // Backward
    pinocchio::forwardKinematics( model_, data_, q_minus );
    pinocchio::updateFramePlacements( model_, data_ );
    capsule_model_->updatePlacements( model_, data_ );
    auto dists_minus = capsule_model_->computeAllDistances();

    dd_dq_fd( i ) =
        ( dists_plus[res.pair_idx].distance - dists_minus[res.pair_idx].distance ) / ( 2.0 * h );
  }

  // Restore FK for analytical
  updateFK( q );

  for ( int i = 0; i < model_.nv; ++i ) {
    EXPECT_NEAR( dd_dq( i ), dd_dq_fd( i ), 1e-4 )
        << "Jacobian mismatch at joint " << i << ": analytical=" << dd_dq( i )
        << " fd=" << dd_dq_fd( i );
  }
}

TEST_F( CapsuleJacobianTest, JacobianMultipleConfigurations )
{
  // Test at several configurations
  std::vector<Eigen::VectorXd> configs;
  configs.push_back( ( Eigen::VectorXd( 2 ) << 0.0, 0.0 ).finished() );
  configs.push_back( ( Eigen::VectorXd( 2 ) << 1.0, -0.5 ).finished() );
  configs.push_back( ( Eigen::VectorXd( 2 ) << -0.8, 1.2 ).finished() );
  configs.push_back( ( Eigen::VectorXd( 2 ) << 2.5, -2.0 ).finished() );

  const double h = 1e-7;

  for ( const auto &q : configs ) {
    updateFK( q );
    auto results = capsule_model_->computeDistancesWithJacobians( model_, data_, 1e6 );
    if ( results.empty() )
      continue;

    const auto &res = results[0];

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

      EXPECT_NEAR( res.dd_dq( i ), fd, 1e-4 ) << "Config q=(" << q.transpose() << "), joint " << i;
    }

    // Restore FK
    updateFK( q );
  }
}

TEST_F( CapsuleJacobianTest, DistancesMatchDirect )
{
  Eigen::VectorXd q( 2 );
  q << 0.3, -0.7;
  updateFK( q );

  auto all_dists = capsule_model_->computeAllDistances();
  auto jac_results = capsule_model_->computeDistancesWithJacobians( model_, data_, 1e6 );

  ASSERT_EQ( all_dists.size(), jac_results.size() );
  for ( size_t i = 0; i < jac_results.size(); ++i ) {
    EXPECT_NEAR( all_dists[jac_results[i].pair_idx].distance, jac_results[i].dist.distance, 1e-12 );
  }
}
