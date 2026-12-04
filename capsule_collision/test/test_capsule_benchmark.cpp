/**
 * @file test_capsule_benchmark.cpp
 * @brief Benchmarks and correctness tests for capsule collision checking:
 *   - Part A: Capsule vs coal exact geometry timing
 *   - Part B: Conservativeness test (capsule must never miss a real collision)
 *   - Part C: Per-component timing breakdown
 *
 * Uses test/urdf/athena_arm_simplified.urdf.
 */

#include <pinocchio/fwd.hpp>

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include <pinocchio/algorithm/geometry.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/collision/distance.hpp>
#include <pinocchio/parsers/srdf.hpp>
#include <pinocchio/parsers/urdf.hpp>

#include <coal/distance.h>

#include <capsule_collision/capsule_model.hpp>

#include "test_utils.hpp"

using namespace Eigen;
using Clock = std::chrono::steady_clock;

namespace
{

// ============================================================================
// Helpers
// ============================================================================

VectorXd randomConfig( const pinocchio::Model &model )
{
  // pinocchio::randomConfiguration properly handles SO(2) joints
  // (generates (cos, sin) pairs on the unit circle).
  VectorXd lower = model.lowerPositionLimit;
  VectorXd upper = model.upperPositionLimit;
  for ( int i = 0; i < lower.size(); ++i ) {
    if ( lower( i ) >= upper( i ) || std::abs( lower( i ) ) > 100 || std::abs( upper( i ) ) > 100 ) {
      lower( i ) = -M_PI;
      upper( i ) = M_PI;
    }
  }
  return pinocchio::randomConfiguration( model, lower, upper );
}

// ============================================================================
// Test Fixture
// ============================================================================

class CapsuleBenchmark : public ::testing::Test
{
protected:
  void SetUp() override
  {
    const std::string urdf_dir = test_utils::urdfDir();
    urdf_content_ = test_utils::readFile( urdf_dir + "athena_arm_simplified.urdf" );
    srdf_content_ = test_utils::readFile( urdf_dir + "athena_arm_simplified.srdf" );

    // Build pinocchio model
    pinocchio::urdf::buildModelFromXML( urdf_content_, model_ );
    data_ = pinocchio::Data( model_ );

    // Build capsule model
    capsule_model_ =
        std::make_unique<capsule_collision::CapsuleModel>( model_, urdf_content_, srdf_content_ );

    // Build coal geometry model (same SRDF filtering)
    std::istringstream urdf_stream( urdf_content_ );
    pinocchio::urdf::buildGeom( model_, urdf_stream, pinocchio::COLLISION, geom_model_ );
    geom_model_.addAllCollisionPairs();
    if ( !srdf_content_.empty() ) {
      pinocchio::srdf::removeCollisionPairsFromXML( model_, geom_model_, srdf_content_ );
    }
    geom_data_ = pinocchio::GeometryData( geom_model_ );

    // Pre-generate random configs (pinocchio handles SO(2) joints correctly)
    configs_.resize( NUM_CONFIGS );
    for ( auto &q : configs_ ) { q = randomConfig( model_ ); }

    std::cout << "Capsules: " << capsule_model_->capsules().size()
              << ", pairs: " << capsule_model_->pairs().size() << std::endl;
    std::cout << "coal geom objects: " << geom_model_.geometryObjects.size()
              << ", collision pairs: " << geom_model_.collisionPairs.size() << std::endl;
  }

  void runFK( const VectorXd &q )
  {
    pinocchio::forwardKinematics( model_, data_, q );
    pinocchio::computeJointJacobians( model_, data_, q );
  }

  void updateGeometryPlacements()
  {
    pinocchio::updateGeometryPlacements( model_, data_, geom_model_, geom_data_ );
  }

  double computeCoalMinDistance()
  {
    pinocchio::computeDistances( geom_model_, geom_data_ );
    double min_dist = std::numeric_limits<double>::max();
    for ( size_t k = 0; k < geom_model_.collisionPairs.size(); ++k ) {
      double d = geom_data_.distanceResults[k].min_distance;
      if ( d < min_dist )
        min_dist = d;
    }
    return min_dist;
  }

  static constexpr int NUM_CONFIGS = 5000;

  std::string urdf_content_;
  std::string srdf_content_;

  pinocchio::Model model_;
  pinocchio::Data data_;
  pinocchio::GeometryModel geom_model_;
  pinocchio::GeometryData geom_data_;

  std::unique_ptr<capsule_collision::CapsuleModel> capsule_model_;

  std::vector<VectorXd> configs_;
};

// ============================================================================
// Part A: Capsule vs coal Timing
// ============================================================================

TEST_F( CapsuleBenchmark, CapsuleVsCoal )
{
  std::cout << "\n=== Part A: Capsule vs coal Timing ===" << std::endl;

  // --- Capsule ---
  double capsule_us = 0;
  for ( int i = 0; i < NUM_CONFIGS; ++i ) {
    runFK( configs_[i] );
    auto t0 = Clock::now();
    capsule_model_->updatePlacements( model_, data_ );
    capsule_model_->computeMinPairDistance();
    auto t1 = Clock::now();
    capsule_us += std::chrono::duration<double, std::micro>( t1 - t0 ).count();
  }

  // --- coal (distance only, FK already done) ---
  double fcl_us = 0;
  for ( int i = 0; i < NUM_CONFIGS; ++i ) {
    runFK( configs_[i] );
    auto t0 = Clock::now();
    updateGeometryPlacements();
    computeCoalMinDistance();
    auto t1 = Clock::now();
    fcl_us += std::chrono::duration<double, std::micro>( t1 - t0 ).count();
  }

  std::cout << std::fixed << std::setprecision( 2 );
  std::cout << "\nCapsule:  " << capsule_us / NUM_CONFIGS << " us/call ("
            << capsule_model_->pairs().size() << " pairs)\n";
  std::cout << "coal:  " << fcl_us / NUM_CONFIGS << " us/call ("
            << geom_model_.collisionPairs.size() << " pairs)\n";
  std::cout << "Speedup:  " << fcl_us / capsule_us << "x\n";
}

// ============================================================================
// Part B: Conservativeness (CRITICAL — capsule must NEVER miss a collision)
// ============================================================================

TEST_F( CapsuleBenchmark, Conservativeness )
{
  std::cout << "\n=== Part B: Conservativeness ===" << std::endl;
  std::cout << "Capsule must never report distance > coal (must be conservative).\n";

  // Helper: get link name for a geometry object
  auto getLinkName = [&]( size_t geom_idx ) -> std::string {
    return model_.frames[geom_model_.geometryObjects[geom_idx].parentFrame].name;
  };

  const auto &capsules = capsule_model_->capsules();
  const auto &pairs = capsule_model_->pairs();

  // Build: link pair → capsule pair indices
  std::map<std::pair<std::string, std::string>, std::vector<size_t>> link_pair_to_capsule;
  for ( size_t pi = 0; pi < pairs.size(); ++pi ) {
    const auto &cap_a = capsules[pairs[pi].capsule_a];
    const auto &cap_b = capsules[pairs[pi].capsule_b];
    for ( const auto &name_a : cap_a.source_link_names ) {
      for ( const auto &name_b : cap_b.source_link_names ) {
        auto key = std::make_pair( std::min( name_a, name_b ), std::max( name_a, name_b ) );
        link_pair_to_capsule[key].push_back( pi );
      }
    }
  }

  // Build: link pair → fcl pair indices
  std::map<std::pair<std::string, std::string>, std::vector<size_t>> link_pair_to_fcl;
  for ( size_t pi = 0; pi < geom_model_.collisionPairs.size(); ++pi ) {
    const auto &cp = geom_model_.collisionPairs[pi];
    std::string la = getLinkName( cp.first );
    std::string lb = getLinkName( cp.second );
    auto key = std::make_pair( std::min( la, lb ), std::max( la, lb ) );
    link_pair_to_fcl[key].push_back( pi );
  }

  // Report uncovered link pairs (fcl has coverage but capsule doesn't)
  int uncovered_link_pair_count = 0;
  for ( const auto &[link_pair, fcl_indices] : link_pair_to_fcl ) {
    if ( link_pair_to_capsule.count( link_pair ) == 0 ) {
      ++uncovered_link_pair_count;
    }
  }
  if ( uncovered_link_pair_count > 0 ) {
    std::cout << "WARNING: " << uncovered_link_pair_count
              << " link pairs have coal coverage but NO capsule coverage.\n";
  }

  // Check conservativeness: for every covered link pair,
  // capsule distance must be <= fcl distance.
  int fcl_collisions = 0, capsule_collisions = 0;
  int false_negatives = 0;
  int uncovered_collisions = 0;
  double max_overestimate = 0;

  for ( int ci = 0; ci < NUM_CONFIGS; ++ci ) {
    runFK( configs_[ci] );
    capsule_model_->updatePlacements( model_, data_ );
    updateGeometryPlacements();

    auto capsule_dists = capsule_model_->computeAllDistances();
    pinocchio::computeDistances( geom_model_, geom_data_ );

    // Per-link-pair comparison
    for ( const auto &[link_pair, capsule_indices] : link_pair_to_capsule ) {
      auto it = link_pair_to_fcl.find( link_pair );
      if ( it == link_pair_to_fcl.end() )
        continue;

      double min_cap = std::numeric_limits<double>::max();
      for ( size_t pi : capsule_indices ) {
        min_cap = std::min( min_cap, capsule_dists[pi].distance );
      }

      double min_fcl = std::numeric_limits<double>::max();
      for ( size_t pi : it->second ) {
        min_fcl = std::min( min_fcl, geom_data_.distanceResults[pi].min_distance );
      }

      max_overestimate = std::max( max_overestimate, min_cap - min_fcl );

      if ( min_fcl <= 0.0 && min_cap > 0.0 ) {
        ++false_negatives;
      }
    }

    // Global collision stats
    double global_fcl_min = std::numeric_limits<double>::max();
    for ( size_t k = 0; k < geom_model_.collisionPairs.size(); ++k ) {
      global_fcl_min = std::min( global_fcl_min, geom_data_.distanceResults[k].min_distance );
    }
    double global_cap_min = capsule_model_->computeMinPairDistance().distance;

    if ( global_fcl_min <= 0.0 )
      ++fcl_collisions;
    if ( global_cap_min <= 0.0 )
      ++capsule_collisions;

    if ( global_fcl_min <= 0.0 && global_cap_min > 0.0 ) {
      for ( size_t k = 0; k < geom_model_.collisionPairs.size(); ++k ) {
        if ( geom_data_.distanceResults[k].min_distance <= 0.0 ) {
          const auto &cp = geom_model_.collisionPairs[k];
          auto key = std::make_pair( std::min( getLinkName( cp.first ), getLinkName( cp.second ) ),
                                     std::max( getLinkName( cp.first ), getLinkName( cp.second ) ) );
          if ( link_pair_to_capsule.count( key ) == 0 ) {
            ++uncovered_collisions;
            break;
          }
        }
      }
    }
  }

  // Print summary
  std::cout << std::fixed << std::setprecision( 1 );
  std::cout << "\n--- Results (" << NUM_CONFIGS << " configs) ---\n";
  std::cout << "coal collisions:    " << fcl_collisions << " ("
            << 100.0 * fcl_collisions / NUM_CONFIGS << "%)\n";
  std::cout << "Capsule collisions:    " << capsule_collisions << " ("
            << 100.0 * capsule_collisions / NUM_CONFIGS << "%)\n";
  std::cout << "False negatives (covered pairs): " << false_negatives << "\n";
  std::cout << "Uncovered-pair collisions:        " << uncovered_collisions << "\n";
  std::cout << std::setprecision( 4 );
  std::cout << "Max overestimate (covered): " << max_overestimate << " m (should be <= 0)\n";

  // Print capsule info
  std::cout << "\n--- Capsule Details ---\n";
  for ( size_t ci = 0; ci < capsules.size(); ++ci ) {
    const auto &cap = capsules[ci];
    std::cout << "  Capsule " << ci << " (joint " << cap.parent_joint
              << ", r=" << std::setprecision( 4 ) << cap.radius
              << ", L=" << ( cap.p1 - cap.p0 ).norm() << "): ";
    for ( const auto &name : cap.source_link_names ) std::cout << name << " ";
    std::cout << "\n";
  }

  // Assertions
  EXPECT_EQ( false_negatives, 0 ) << "Capsule missed " << false_negatives
                                  << " collisions on covered link pairs!";

  EXPECT_LE( max_overestimate, 0.005 ) << "Capsule overestimates distance by " << max_overestimate
                                       << " m — not conservative enough!";

  if ( uncovered_collisions > 0 ) {
    std::cout << "\nACTION NEEDED: " << uncovered_collisions
              << " collisions missed due to uncovered link pairs.\n";
  }
}

// ============================================================================
// Part C: Per-Component Timing Breakdown
// ============================================================================

TEST_F( CapsuleBenchmark, TimingBreakdown )
{
  std::cout << "\n=== Part C: Per-Component Timing ===" << std::endl;

  double t_update = 0, t_dist = 0, t_jac = 0;
  size_t jac_pairs = 0;

  for ( int i = 0; i < NUM_CONFIGS; ++i ) {
    runFK( configs_[i] );

    auto t0 = Clock::now();
    capsule_model_->updatePlacements( model_, data_ );
    auto t1 = Clock::now();
    auto min_result = capsule_model_->computeMinPairDistance();
    auto t2 = Clock::now();

    t_update += std::chrono::duration<double, std::micro>( t1 - t0 ).count();
    t_dist += std::chrono::duration<double, std::micro>( t2 - t1 ).count();

    if ( min_result.distance < 0.15 ) {
      auto t3 = Clock::now();
      jac_pairs += capsule_model_->computeDistancesWithJacobians( model_, data_, 0.15 ).size();
      auto t4 = Clock::now();
      t_jac += std::chrono::duration<double, std::micro>( t4 - t3 ).count();
    }
  }

  std::cout << std::fixed << std::setprecision( 2 );
  std::cout << "\n--- Capsule Timing (" << NUM_CONFIGS << " configs, "
            << capsule_model_->pairs().size() << " pairs) ---\n";
  std::cout << "updatePlacements: " << t_update / NUM_CONFIGS << " us/call\n";
  std::cout << "computeMinDist:   " << t_dist / NUM_CONFIGS << " us/call\n";
  std::cout << "computeDistancesWithJacobians: " << t_jac / NUM_CONFIGS << " us/call (" << jac_pairs
            << " pairs below 0.15 m)\n";
  std::cout << "Total avg:        " << ( t_update + t_dist + t_jac ) / NUM_CONFIGS << " us/call\n";
}

} // namespace

int main( int argc, char **argv )
{
  ::testing::InitGoogleTest( &argc, argv );
  return RUN_ALL_TESTS();
}
