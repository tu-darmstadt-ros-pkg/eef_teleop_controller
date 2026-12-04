/**
 * @file test_capsule_tightness.cpp
 * @brief Benchmark: capsule tightness for flat cylinders and multi-axis splitting.
 *
 * Part A: Flat cylinder rim-point approach — volume reduction vs cylinder geometry.
 * Part B: Multi-axis splitting — volume reduction with try_all_axes.
 * Part C: Containment correctness for various R/H ratios.
 */

#include <cmath>
#include <gtest/gtest.h>
#include <iomanip>
#include <iostream>
#include <random>
#include <vector>

#include <capsule_collision/minimum_enclosing_capsule.hpp>

#include "test_utils.hpp"

using namespace capsule_collision;
using test_utils::pointToCapsuleSurface;

namespace
{

// ============================================================================
// Helpers
// ============================================================================

/// Compute the volume of a cylinder (for reference).
double cylinderVolume( double R, double H_half ) { return M_PI * R * R * ( 2.0 * H_half ); }

// ============================================================================
// Part A: Flat cylinder capsule tightness
// ============================================================================

struct FlatCylinderCase {
  double R;
  double H_half;
  std::string label;
};

TEST( CapsuleTightness, FlatCylinderVolumeReduction )
{
  // Test various R/H ratios — the rim-point approach should produce capsules
  // with radius close to R, not inflated by sqrt(2)*H.
  std::vector<FlatCylinderCase> cases = {
      { 0.1035, 0.0235, "Athena wheel (R/H=4.4)" },
      { 0.10, 0.05, "R/H=2" },
      { 0.10, 0.025, "R/H=4" },
      { 0.20, 0.025, "R/H=8" },
      { 0.30, 0.020, "R/H=15" },
      { 0.05, 0.04, "R/H=1.25 (barely flat)" },
  };

  std::cout << "\n" << std::string( 80, '=' ) << "\n";
  std::cout << "Part A: Flat Cylinder Capsule Tightness (rim-point approach)\n";
  std::cout << std::string( 80, '-' ) << "\n";
  std::cout << std::setw( 28 ) << "Case" << std::setw( 8 ) << "R" << std::setw( 8 ) << "H"
            << std::setw( 10 ) << "Cap.R" << std::setw( 12 ) << "CylVol" << std::setw( 12 )
            << "CapVol" << std::setw( 10 ) << "Ratio"
            << "\n";
  std::cout << std::string( 80, '-' ) << "\n";

  for ( const auto &c : cases ) {
    coal::Cylinder cyl( c.R, 2.0 * c.H_half );
    auto spheres = extractWeightedSpheres( cyl );
    auto capsule = minimumEnclosingCapsule( spheres, 0, { "test" } );

    double cyl_vol = cylinderVolume( c.R, c.H_half );
    double cap_vol = capsuleVolume( capsule );

    std::cout << std::setw( 28 ) << c.label << std::setw( 8 ) << std::fixed << std::setprecision( 4 )
              << c.R << std::setw( 8 ) << c.H_half << std::setw( 10 ) << capsule.radius
              << std::setw( 12 ) << std::setprecision( 6 ) << cyl_vol << std::setw( 12 ) << cap_vol
              << std::setw( 10 ) << std::setprecision( 2 ) << ( cap_vol / cyl_vol ) << "\n";

    // Capsule radius is bounded by sqrt(R² + H²) in the worst case (degenerate sphere).
    // For high R/H, the capsule axis aligns with the cylinder axis and cap.R ≈ R.
    // For low R/H, the best capsule may be a sphere of radius sqrt(R²+H²).
    double max_expected_r = std::sqrt( c.R * c.R + c.H_half * c.H_half );
    EXPECT_LT( capsule.radius, max_expected_r * 1.02 )
        << c.label << ": capsule radius " << capsule.radius << " too large vs theoretical max "
        << max_expected_r;

    // Capsule must enclose the rim — radius >= min(R, H)
    double min_expected_r = std::min( c.R, c.H_half );
    EXPECT_GE( capsule.radius, min_expected_r - 1e-6 )
        << c.label << ": capsule radius " << capsule.radius << " suspiciously small";
  }
  std::cout << std::string( 80, '=' ) << "\n";
}

// ============================================================================
// Part B: Multi-axis splitting
// ============================================================================

/// Create an L-shaped arrangement of spheres.
std::vector<WeightedSphere> makeLShape( double arm_length, double arm_radius, int n_per_arm )
{
  std::vector<WeightedSphere> spheres;
  // Horizontal arm along X
  for ( int i = 0; i < n_per_arm; ++i ) {
    double x = arm_length * i / ( n_per_arm - 1 );
    spheres.push_back( { Eigen::Vector3d( x, 0, 0 ), arm_radius } );
  }
  // Vertical arm along Y
  for ( int i = 1; i < n_per_arm; ++i ) {
    double y = arm_length * i / ( n_per_arm - 1 );
    spheres.push_back( { Eigen::Vector3d( 0, y, 0 ), arm_radius } );
  }
  return spheres;
}

/// Create a T-shaped arrangement.
std::vector<WeightedSphere> makeTShape( double width, double height, double radius, int n )
{
  std::vector<WeightedSphere> spheres;
  // Horizontal bar
  for ( int i = 0; i < n; ++i ) {
    double x = -width / 2.0 + width * i / ( n - 1 );
    spheres.push_back( { Eigen::Vector3d( x, height, 0 ), radius } );
  }
  // Vertical bar
  for ( int i = 0; i < n; ++i ) {
    double y = height * i / ( n - 1 );
    spheres.push_back( { Eigen::Vector3d( 0, y, 0 ), radius } );
  }
  return spheres;
}

/// Create an elongated cross-section (two clusters separated along an axis).
std::vector<WeightedSphere> makeTwoClusters( double separation, double cluster_radius,
                                             int n_per_cluster )
{
  std::vector<WeightedSphere> spheres;
  std::mt19937 rng( 123 );
  std::normal_distribution<double> noise( 0.0, cluster_radius * 0.3 );

  for ( int c = 0; c < 2; ++c ) {
    double cx = ( c == 0 ) ? -separation / 2.0 : separation / 2.0;
    for ( int i = 0; i < n_per_cluster; ++i ) {
      spheres.push_back( { Eigen::Vector3d( cx + noise( rng ), noise( rng ), noise( rng ) ),
                           cluster_radius * 0.1 } );
    }
  }
  return spheres;
}

struct SplitTestCase {
  std::string name;
  std::vector<WeightedSphere> spheres;
};

TEST( CapsuleTightness, MultiAxisSplitting )
{
  std::vector<SplitTestCase> cases;
  cases.push_back( { "L-shape (0.3m arms)", makeLShape( 0.3, 0.01, 8 ) } );
  cases.push_back( { "T-shape (0.4m wide, 0.2m tall)", makeTShape( 0.4, 0.2, 0.01, 8 ) } );
  cases.push_back( { "Two clusters (0.3m apart)", makeTwoClusters( 0.3, 0.03, 10 ) } );
  cases.push_back( { "Two clusters (0.1m apart)", makeTwoClusters( 0.1, 0.02, 8 ) } );

  std::cout << "\n" << std::string( 90, '=' ) << "\n";
  std::cout << "Part B: Multi-Axis Splitting Comparison\n";
  std::cout << std::string( 90, '-' ) << "\n";
  std::cout << std::setw( 35 ) << "Case" << std::setw( 12 ) << "SingleVol" << std::setw( 12 )
            << "v2 Vol" << std::setw( 12 ) << "AllAxes Vol" << std::setw( 10 ) << "v2 %"
            << std::setw( 10 ) << "All %"
            << "\n";
  std::cout << std::string( 90, '-' ) << "\n";

  for ( const auto &tc : cases ) {
    // Single capsule (no splitting)
    auto single = minimumEnclosingCapsule( tc.spheres, 0, { "test" } );
    double single_vol = capsuleVolume( single );

    // Split with default options (v2 only)
    SplitOptions opts_v2;
    opts_v2.min_split_extent = 0.01;
    opts_v2.try_all_axes = false;
    auto multi_v2 = minimumEnclosingCapsules( tc.spheres, 0, { "test" }, 4, opts_v2 );
    double vol_v2 = 0.0;
    for ( const auto &cap : multi_v2.capsules ) vol_v2 += capsuleVolume( cap );

    // Split with all axes
    SplitOptions opts_all;
    opts_all.min_split_extent = 0.01;
    opts_all.try_all_axes = true;
    auto multi_all = minimumEnclosingCapsules( tc.spheres, 0, { "test" }, 4, opts_all );
    double vol_all = 0.0;
    for ( const auto &cap : multi_all.capsules ) vol_all += capsuleVolume( cap );

    std::cout << std::setw( 35 ) << tc.name << std::setw( 12 ) << std::scientific
              << std::setprecision( 3 ) << single_vol << std::setw( 12 ) << vol_v2
              << std::setw( 12 ) << vol_all << std::setw( 10 ) << std::fixed
              << std::setprecision( 1 ) << ( 100.0 * vol_v2 / single_vol ) << std::setw( 10 )
              << ( 100.0 * vol_all / single_vol ) << "\n";

    // Multi-axis should never be worse than single
    EXPECT_LE( vol_all, single_vol * 1.01 ) << tc.name << ": all-axes split (" << vol_all
                                            << ") worse than single (" << single_vol << ")";
  }
  std::cout << std::string( 90, '=' ) << "\n";
}

// ============================================================================
// Part C: Containment correctness for various R/H ratios
// ============================================================================

TEST( CapsuleTightness, FlatCylinderContainmentSweep )
{
  // Verify enclosing capsule correctness across R/H ratios from 1.5 to 20
  std::vector<std::pair<double, double>> params = {
      { 0.075, 0.050 },   // R/H = 1.5
      { 0.10, 0.050 },    // R/H = 2
      { 0.10, 0.025 },    // R/H = 4
      { 0.1035, 0.0235 }, // Athena wheel
      { 0.20, 0.025 },    // R/H = 8
      { 0.30, 0.015 },    // R/H = 20
  };

  std::mt19937 rng( 42 );

  std::cout << "\n" << std::string( 60, '=' ) << "\n";
  std::cout << "Part C: Flat Cylinder Containment Sweep\n";
  std::cout << std::string( 60, '-' ) << "\n";

  for ( const auto &[R, H_half] : params ) {
    coal::Cylinder cyl( R, 2.0 * H_half );
    auto spheres = extractWeightedSpheres( cyl );
    auto capsule = minimumEnclosingCapsule( spheres, 0, { "test" } );

    std::uniform_real_distribution<double> angle_dist( 0.0, 2.0 * M_PI );
    std::uniform_real_distribution<double> z_dist( -H_half, H_half );
    std::uniform_real_distribution<double> r_dist( 0.0, R );

    int n_fail = 0;
    const int N_samples = 5000;

    // Barrel surface
    for ( int i = 0; i < N_samples; ++i ) {
      double theta = angle_dist( rng );
      double z = z_dist( rng );
      Eigen::Vector3d pt( R * std::cos( theta ), R * std::sin( theta ), z );
      if ( pointToCapsuleSurface( pt, capsule ) > 1e-6 )
        n_fail++;
    }

    // End caps
    for ( int i = 0; i < N_samples; ++i ) {
      double r = r_dist( rng );
      double theta = angle_dist( rng );
      double z = ( i % 2 == 0 ) ? -H_half : H_half;
      Eigen::Vector3d pt( r * std::cos( theta ), r * std::sin( theta ), z );
      if ( pointToCapsuleSurface( pt, capsule ) > 1e-6 )
        n_fail++;
    }

    std::cout << "  R=" << std::setw( 6 ) << std::fixed << std::setprecision( 4 ) << R
              << "  H=" << std::setw( 6 ) << H_half << "  R/H=" << std::setw( 5 )
              << std::setprecision( 1 ) << ( R / H_half ) << "  cap.R=" << std::setw( 7 )
              << std::setprecision( 4 ) << capsule.radius << "  fails=" << n_fail << "/"
              << ( 2 * N_samples ) << "\n";

    EXPECT_EQ( n_fail, 0 ) << "R=" << R << " H=" << H_half << ": " << n_fail
                           << " points outside capsule";
  }
  std::cout << std::string( 60, '=' ) << "\n";
}

// ============================================================================
// Part D: Split containment — verify all spheres stay inside their capsules
// ============================================================================

TEST( CapsuleTightness, SplitContainmentCheck )
{
  auto spheres = makeTwoClusters( 0.3, 0.03, 10 );

  SplitOptions opts;
  opts.min_split_extent = 0.01;
  opts.try_all_axes = true;

  auto result = minimumEnclosingCapsules( spheres, 0, { "test" }, 4, opts );

  for ( const auto &sphere : spheres ) {
    bool covered = false;
    for ( const auto &cap : result.capsules ) {
      if ( sphereContainmentViolation( sphere, cap ) <= 1e-6 ) {
        covered = true;
        break;
      }
    }
    EXPECT_TRUE( covered ) << "Sphere at (" << sphere.center.transpose() << ") r=" << sphere.radius
                           << " not covered by any split capsule";
  }
}

} // namespace
