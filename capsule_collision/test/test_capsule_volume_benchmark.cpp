/**
 * @file test_capsule_volume_benchmark.cpp
 * @brief Volume-based benchmarking of capsule approximation approaches.
 *
 * Compares different CapsuleModel configurations on the simplified Athena robot:
 *   - Per-link capsule count breakdown
 *   - Per-link geometry volume vs capsule union volume (Monte Carlo)
 *   - Overapproximation ratio
 *   - Total capsule and collision pair counts
 *
 * Uses test/urdf/athena_base_simplified.urdf.
 */

#include <pinocchio/fwd.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <map>
#include <random>
#include <string>
#include <vector>

#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/parsers/urdf.hpp>

#include <coal/shape/geometric_shapes.h>

#include <capsule_collision/capsule_model.hpp>
#include <capsule_collision/minimum_enclosing_capsule.hpp>

#include "test_utils.hpp"

using namespace capsule_collision;

namespace
{

// ============================================================================
// Helpers
// ============================================================================

/// Compute exact volume of an coal primitive.
double geometryVolume( const coal::CollisionGeometry &geom )
{
  switch ( geom.getNodeType() ) {
  case coal::GEOM_SPHERE: {
    auto *s = dynamic_cast<const coal::Sphere *>( &geom );
    return ( 4.0 / 3.0 ) * M_PI * s->radius * s->radius * s->radius;
  }
  case coal::GEOM_CYLINDER: {
    auto *c = dynamic_cast<const coal::Cylinder *>( &geom );
    return M_PI * c->radius * c->radius * 2.0 * c->halfLength;
  }
  case coal::GEOM_BOX: {
    auto *b = dynamic_cast<const coal::Box *>( &geom );
    return 8.0 * b->halfSide.x() * b->halfSide.y() * b->halfSide.z();
  }
  case coal::GEOM_CAPSULE: {
    auto *c = dynamic_cast<const coal::Capsule *>( &geom );
    double r = c->radius;
    double l = 2.0 * c->halfLength;
    return M_PI * r * r * l + ( 4.0 / 3.0 ) * M_PI * r * r * r;
  }
  default:
    return 0.0;
  }
}

/// Estimate the union volume of a set of capsules using Monte Carlo sampling.
/// Samples random points in the AABB of all capsules and counts hits.
double estimateUnionVolume( const std::vector<Capsule> &capsules, int num_samples = 100000 )
{
  if ( capsules.empty() )
    return 0.0;

  // Compute AABB
  Eigen::Vector3d lo = Eigen::Vector3d::Constant( std::numeric_limits<double>::max() );
  Eigen::Vector3d hi = Eigen::Vector3d::Constant( std::numeric_limits<double>::lowest() );

  for ( const auto &cap : capsules ) {
    for ( const auto &p : { cap.p0, cap.p1 } ) {
      Eigen::Vector3d offset = Eigen::Vector3d::Constant( cap.radius );
      lo = lo.cwiseMin( p - offset );
      hi = hi.cwiseMax( p + offset );
    }
  }

  const double aabb_volume = ( hi.x() - lo.x() ) * ( hi.y() - lo.y() ) * ( hi.z() - lo.z() );
  if ( aabb_volume <= 0 )
    return 0.0;

  std::mt19937 rng( 42 );
  std::uniform_real_distribution<double> dist_x( lo.x(), hi.x() );
  std::uniform_real_distribution<double> dist_y( lo.y(), hi.y() );
  std::uniform_real_distribution<double> dist_z( lo.z(), hi.z() );

  int hits = 0;
  for ( int i = 0; i < num_samples; ++i ) {
    Eigen::Vector3d pt( dist_x( rng ), dist_y( rng ), dist_z( rng ) );
    if ( test_utils::pointToAnyCapsule( pt, capsules ) <= 1e-9 ) {
      hits++;
    }
  }

  return aabb_volume * static_cast<double>( hits ) / num_samples;
}

/// Collect capsules belonging to a specific parent joint.
std::vector<Capsule> capsulesForJoint( const std::vector<Capsule> &all_capsules,
                                       pinocchio::JointIndex joint_id )
{
  std::vector<Capsule> result;
  for ( const auto &cap : all_capsules ) {
    if ( cap.parent_joint == joint_id ) {
      result.push_back( cap );
    }
  }
  return result;
}

/// Compute sum of individual capsule volumes (with overlap double-counting).
double sumCapsuleVolumes( const std::vector<Capsule> &capsules )
{
  double total = 0.0;
  for ( const auto &cap : capsules ) { total += capsuleVolume( cap ); }
  return total;
}

/// Info about one joint's capsule approximation.
struct JointInfo {
  std::string name;
  pinocchio::JointIndex joint_id;
  int num_geometries = 0;
  double geom_volume = 0.0; // sum of individual geometry volumes (with overlap)
  int num_capsules = 0;
  double sum_cap_volume = 0.0;   // sum of capsule volumes (with overlap)
  double union_cap_volume = 0.0; // Monte Carlo union volume
};

/// Build per-joint info from a CapsuleModel.
std::vector<JointInfo> buildJointInfo( const pinocchio::Model &model,
                                       const pinocchio::GeometryModel &geom_model,
                                       const std::vector<Capsule> &capsules )
{
  // Group geometries by parent joint
  std::map<pinocchio::JointIndex, std::vector<size_t>> geom_by_joint;
  for ( size_t i = 0; i < geom_model.geometryObjects.size(); ++i ) {
    geom_by_joint[geom_model.geometryObjects[i].parentJoint].push_back( i );
  }

  // Build info per joint
  std::vector<JointInfo> infos;
  for ( auto &[jid, geom_indices] : geom_by_joint ) {
    JointInfo info;
    info.name = model.names[jid];
    info.joint_id = jid;
    info.num_geometries = static_cast<int>( geom_indices.size() );

    for ( size_t gi : geom_indices ) {
      info.geom_volume += geometryVolume( *geom_model.geometryObjects[gi].geometry );
    }

    auto joint_caps = capsulesForJoint( capsules, jid );
    info.num_capsules = static_cast<int>( joint_caps.size() );
    info.sum_cap_volume = sumCapsuleVolumes( joint_caps );
    info.union_cap_volume = estimateUnionVolume( joint_caps, 50000 );

    infos.push_back( info );
  }

  return infos;
}

/// Configuration for one benchmark variant.
struct BenchmarkConfig {
  std::string name;
  double max_excess;
  int max_capsules_per_group;
  SplitOptions split_options;
  std::vector<std::string> split_links;
};

} // anonymous namespace

// ============================================================================
// Test fixture
// ============================================================================

class CapsuleVolumeBenchmark : public ::testing::Test
{
protected:
  void SetUp() override
  {
    const std::string urdf_dir = test_utils::urdfDir();
    urdf_string_ = test_utils::readFile( urdf_dir + "athena_base_simplified.urdf" );
    srdf_string_ = test_utils::readFile( urdf_dir + "athena_base_simplified.srdf" );

    pinocchio::urdf::buildModelFromXML( urdf_string_, model_ );
    data_ = pinocchio::Data( model_ );
  }

  pinocchio::Model model_;
  pinocchio::Data data_;
  std::string urdf_string_;
  std::string srdf_string_;
};

// ============================================================================
// Benchmark test: compare different configurations
// ============================================================================

TEST_F( CapsuleVolumeBenchmark, ApproachComparison )
{
  // Define configurations to compare
  std::vector<BenchmarkConfig> configs;

  // Config 1: Current default (max_capsules=3, try_all_axes, split sensors)
  {
    SplitOptions opts;
    opts.try_all_axes = true;
    opts.min_split_extent = 0.03;
    configs.push_back( { "current (mcpg=3, all_axes)",
                         0.02,
                         3,
                         opts,
                         { "back_sensor_mount_link", "front_sensor_mount_link" } } );
  }

  // Config 2: Higher budget (max_capsules=4)
  {
    SplitOptions opts;
    opts.try_all_axes = true;
    opts.min_split_extent = 0.03;
    configs.push_back(
        { "mcpg=4, all_axes", 0.02, 4, opts, { "back_sensor_mount_link", "front_sensor_mount_link" } } );
  }

  // Config 3: max_capsules=6 (generous)
  {
    SplitOptions opts;
    opts.try_all_axes = true;
    opts.min_split_extent = 0.03;
    configs.push_back(
        { "mcpg=6, all_axes", 0.02, 6, opts, { "back_sensor_mount_link", "front_sensor_mount_link" } } );
  }

  // Config 4: Single capsule per group (baseline)
  {
    SplitOptions opts;
    configs.push_back( { "single (mcpg=1)", std::numeric_limits<double>::infinity(), 1, opts, {} } );
  }

  // Header
  std::cout << "\n"
            << std::string( 120, '=' ) << "\n"
            << "Capsule Volume Benchmark — Simplified Athena Robot\n"
            << std::string( 120, '=' ) << "\n\n";

  // Per-config summary
  std::cout << std::left << std::setw( 30 ) << "Configuration" << std::setw( 10 ) << "Capsules"
            << std::setw( 10 ) << "Pairs" << std::setw( 14 ) << "SumCapVol" << std::setw( 14 )
            << "UnionCapVol" << std::setw( 14 ) << "GeomVol" << std::setw( 12 ) << "Overap(sum)"
            << std::setw( 14 ) << "Overap(union)"
            << "\n"
            << std::string( 120, '-' ) << "\n";

  for ( const auto &cfg : configs ) {
    CapsuleModel cm( model_, urdf_string_, srdf_string_, cfg.max_excess, cfg.max_capsules_per_group,
                     cfg.split_links, cfg.split_options );

    auto infos = buildJointInfo( model_, cm.geometryModel(), cm.capsules() );

    double total_geom_vol = 0, total_sum_cap_vol = 0, total_union_cap_vol = 0;
    int total_caps = 0;
    for ( const auto &info : infos ) {
      total_geom_vol += info.geom_volume;
      total_sum_cap_vol += info.sum_cap_volume;
      total_union_cap_vol += info.union_cap_volume;
      total_caps += info.num_capsules;
    }

    std::cout << std::left << std::setw( 30 ) << cfg.name << std::setw( 10 ) << total_caps
              << std::setw( 10 ) << cm.pairs().size() << std::setw( 14 ) << std::fixed
              << std::setprecision( 6 ) << total_sum_cap_vol << std::setw( 14 )
              << total_union_cap_vol << std::setw( 14 ) << total_geom_vol << std::setw( 12 )
              << std::setprecision( 2 ) << ( total_sum_cap_vol / total_geom_vol ) << std::setw( 14 )
              << ( total_union_cap_vol / total_geom_vol ) << "\n";
  }
  std::cout << "\n";

  // Detailed per-link breakdown for the current config (first one)
  {
    const auto &cfg = configs[0];
    CapsuleModel cm( model_, urdf_string_, srdf_string_, cfg.max_excess, cfg.max_capsules_per_group,
                     cfg.split_links, cfg.split_options );

    auto infos = buildJointInfo( model_, cm.geometryModel(), cm.capsules() );

    std::cout << "Per-link breakdown: " << cfg.name << "\n"
              << std::string( 110, '-' ) << "\n"
              << std::left << std::setw( 35 ) << "Joint" << std::setw( 6 ) << "Geom"
              << std::setw( 6 ) << "Caps" << std::setw( 14 ) << "GeomVol" << std::setw( 14 )
              << "SumCapVol" << std::setw( 14 ) << "UnionCapVol" << std::setw( 14 ) << "Overap(union)"
              << "\n"
              << std::string( 110, '-' ) << "\n";

    for ( const auto &info : infos ) {
      double overap =
          ( info.geom_volume > 1e-12 ) ? ( info.union_cap_volume / info.geom_volume ) : 0.0;
      std::cout << std::left << std::setw( 35 ) << info.name << std::setw( 6 )
                << info.num_geometries << std::setw( 6 ) << info.num_capsules << std::setw( 14 )
                << std::fixed << std::setprecision( 6 ) << info.geom_volume << std::setw( 14 )
                << info.sum_cap_volume << std::setw( 14 ) << info.union_cap_volume
                << std::setw( 14 ) << std::setprecision( 2 ) << overap << "\n";
    }
    std::cout << "\n";
  }

  // Guideline checks (soft — print warnings, don't fail)
  {
    const auto &cfg = configs[0];
    CapsuleModel cm( model_, urdf_string_, srdf_string_, cfg.max_excess, cfg.max_capsules_per_group,
                     cfg.split_links, cfg.split_options );

    const int total_caps = static_cast<int>( cm.capsules().size() );
    std::cout << "=== Guideline Check ===\n";
    std::cout << "Total capsules: " << total_caps << " (target: < 50) "
              << ( total_caps < 50 ? "OK" : "OVER" ) << "\n";

    // Per-link checks
    std::map<std::string, int> link_caps;
    for ( const auto &cap : cm.capsules() ) {
      // Use first source link name as key
      if ( !cap.source_link_names.empty() ) {
        link_caps[cap.source_link_names.front()]++;
      }
    }

    // Build joint-level counts (group by parent joint)
    std::map<pinocchio::JointIndex, int> joint_cap_count;
    for ( const auto &cap : cm.capsules() ) { joint_cap_count[cap.parent_joint]++; }

    // arm_link_1 check
    for ( pinocchio::JointIndex jid = 1; jid < static_cast<pinocchio::JointIndex>( model_.njoints );
          ++jid ) {
      const std::string &jname = model_.names[jid];
      int count = joint_cap_count[jid];

      if ( jname.find( "arm_link_1" ) != std::string::npos ) {
        std::cout << jname << ": " << count << " capsule(s) (target: >= 2) "
                  << ( count >= 2 ? "OK" : "LOW" ) << "\n";
      }
      if ( jname.find( "flipper" ) != std::string::npos ) {
        std::cout << jname << ": " << count << " capsule(s) (target: >= 3) "
                  << ( count >= 3 ? "OK" : "LOW" ) << "\n";
      }
    }
    std::cout << "\n";

    // Hard assertions
    EXPECT_LT( total_caps, 50 ) << "Total capsule count exceeds 50";
  }
}

// ============================================================================
// Containment verification: all geometry spheres must be inside capsule union
// ============================================================================

TEST_F( CapsuleVolumeBenchmark, ContainmentVerification )
{
  SplitOptions opts;
  opts.try_all_axes = true;
  opts.min_split_extent = 0.03;

  CapsuleModel cm( model_, urdf_string_, srdf_string_, 0.02, 3,
                   { "back_sensor_mount_link", "front_sensor_mount_link" }, opts );

  // For each capsule, verify all its source spheres are contained by the
  // union of capsules on the same parent joint.  (Single-geometry boxes/cylinders
  // may produce multiple capsules that each cover only part of the geometry,
  // but all spheres share the same sphere_groups entry.)
  const auto &capsules = cm.capsules();
  const auto &sphere_groups = cm.sphereGroups();

  // Group capsule indices by parent joint
  std::map<pinocchio::JointIndex, std::vector<size_t>> caps_by_joint;
  for ( size_t i = 0; i < capsules.size(); ++i ) {
    caps_by_joint[capsules[i].parent_joint].push_back( i );
  }

  int violations = 0;
  for ( size_t i = 0; i < capsules.size(); ++i ) {
    if ( i >= sphere_groups.size() )
      break;
    const auto &cap = capsules[i];
    const auto &joint_caps = caps_by_joint[cap.parent_joint];

    for ( const auto &sphere : sphere_groups[i] ) {
      // Check if sphere is inside ANY capsule on the same joint
      bool contained = false;
      for ( size_t ci : joint_caps ) {
        if ( sphereContainmentViolation( sphere, capsules[ci] ) <= 1e-6 ) {
          contained = true;
          break;
        }
      }
      if ( !contained ) {
        // Find minimum violation across all joint capsules for reporting
        double min_viol = std::numeric_limits<double>::max();
        for ( size_t ci : joint_caps ) {
          min_viol = std::min( min_viol, sphereContainmentViolation( sphere, capsules[ci] ) );
        }
        violations++;
        std::cerr << "Containment violation: joint=" << cap.parent_joint << " sphere at ("
                  << sphere.center.transpose() << ")"
                  << " r=" << sphere.radius << " min_violation=" << min_viol << "\n";
      }
    }
  }

  EXPECT_EQ( violations, 0 ) << violations << " sphere containment violations found";
}
