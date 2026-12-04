/**
 * @file test_box_face_containment.cpp
 * @brief Regression test: merged box geometries must contain their FACES, not
 *        just their corners.
 *
 * A box is represented by extractWeightedSpheres(). With corner-only sampling,
 * an enclosing capsule fit to a box merged with other geometries only guarantees
 * the 8 corners are inside — the flat faces bulge outside the capsule, so the
 * visualization (and the conservative-distance guarantee) leaks. Sampling the
 * faces (box_sample_spacing > 0) fixes this.
 *
 * These tests densely sample the full box surface — corners, edges, AND face
 * interiors — and require every sample to be inside some capsule. Corner-only
 * sampling is intentionally NOT enough to pass.
 */

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <vector>

#include <capsule_collision/minimum_enclosing_capsule.hpp>

#include "test_utils.hpp"

using namespace capsule_collision;
using test_utils::pointToAnyCapsule;

namespace
{

/// Densely sample the full surface of a box (all 6 faces on an NxN grid).
std::vector<Eigen::Vector3d> sampleBoxSurface( const Eigen::Vector3d &half,
                                               const Eigen::Vector3d &center, int n = 30 )
{
  std::vector<Eigen::Vector3d> pts;
  for ( int axis = 0; axis < 3; ++axis ) {
    const int a0 = ( axis + 1 ) % 3;
    const int a1 = ( axis + 2 ) % 3;
    for ( int sign : { -1, 1 } ) {
      for ( int i = 0; i <= n; ++i ) {
        for ( int j = 0; j <= n; ++j ) {
          Eigen::Vector3d p;
          p( axis ) = sign * half( axis );
          p( a0 ) = -half( a0 ) + 2.0 * half( a0 ) * i / n;
          p( a1 ) = -half( a1 ) + 2.0 * half( a1 ) * j / n;
          pts.push_back( p + center );
        }
      }
    }
  }
  return pts;
}

/// Worst-case excess (how far outside the nearest capsule) over a point set.
double worstExcess( const std::vector<Eigen::Vector3d> &pts, const std::vector<Capsule> &caps )
{
  double worst = -std::numeric_limits<double>::infinity();
  for ( const auto &p : pts ) { worst = std::max( worst, pointToAnyCapsule( p, caps ) ); }
  return worst;
}

struct BoxSpec {
  Eigen::Vector3d half;
  Eigen::Vector3d center;
};

/// Build a merged sphere cloud (with geometry boundaries) from several boxes.
std::vector<WeightedSphere> mergedBoxSpheres( const std::vector<BoxSpec> &boxes, double spacing,
                                              std::vector<size_t> &boundaries_out )
{
  std::vector<WeightedSphere> all;
  boundaries_out.clear();
  for ( const auto &b : boxes ) {
    boundaries_out.push_back( all.size() );
    coal::Box box( 2.0 * b.half.x(), 2.0 * b.half.y(), 2.0 * b.half.z() );
    auto spheres = extractWeightedSpheres( box, spacing );
    for ( auto &s : spheres ) s.center += b.center;
    all.insert( all.end(), spheres.begin(), spheres.end() );
  }
  return all;
}

/// Fit merged enclosing capsules and return the worst face-leak across all boxes.
double mergedBoxWorstExcess( const std::vector<BoxSpec> &boxes, double spacing )
{
  std::vector<size_t> boundaries;
  auto spheres = mergedBoxSpheres( boxes, spacing, boundaries );

  SplitOptions opts;
  opts.try_all_axes = true;
  opts.min_split_extent = 0.02;

  auto result = minimumEnclosingCapsules( spheres, /*parent_joint=*/0, { "link" },
                                          /*max_capsules=*/3, opts, boundaries );

  double worst = -std::numeric_limits<double>::infinity();
  for ( const auto &b : boxes ) {
    auto surf = sampleBoxSurface( b.half, b.center, 35 );
    worst = std::max( worst, worstExcess( surf, result.capsules ) );
  }
  return worst;
}

// ===========================================================================
// extractWeightedSpheres: face sampling places samples on every face
// ===========================================================================

TEST( BoxFaceContainment, ExtractAddsFaceSamplesWhenSpacingPositive )
{
  coal::Box box( 1.0, 0.6, 0.1 ); // half = (0.5, 0.3, 0.05)

  auto corners_only = extractWeightedSpheres( box, 0.0 );
  EXPECT_EQ( corners_only.size(), 8u ) << "Zero spacing must keep legacy corner-only behavior";

  auto sampled = extractWeightedSpheres( box, 0.05 );
  EXPECT_GT( sampled.size(), 8u ) << "Positive spacing must add face/edge samples";

  // Every sample must lie on the box surface (within fp tolerance).
  const Eigen::Vector3d half( 0.5, 0.3, 0.05 );
  for ( const auto &s : sampled ) {
    const Eigen::Vector3d a = s.center.cwiseAbs();
    const bool on_surface = ( std::abs( a.x() - half.x() ) < 1e-9 && a.y() <= half.y() + 1e-9 &&
                              a.z() <= half.z() + 1e-9 ) ||
                            ( std::abs( a.y() - half.y() ) < 1e-9 && a.x() <= half.x() + 1e-9 &&
                              a.z() <= half.z() + 1e-9 ) ||
                            ( std::abs( a.z() - half.z() ) < 1e-9 && a.x() <= half.x() + 1e-9 &&
                              a.y() <= half.y() + 1e-9 );
    EXPECT_TRUE( on_surface ) << "Sample off the box surface: " << s.center.transpose();
    EXPECT_EQ( s.radius, 0.0 );
  }
}

// ===========================================================================
// Merge path: faces of merged boxes must stay inside the capsules
// ===========================================================================

class MergedBoxCoverage : public ::testing::TestWithParam<std::vector<BoxSpec>>
{
};

TEST_P( MergedBoxCoverage, FacesContainedWithSampling )
{
  const auto boxes = GetParam();
  const double spacing = 0.04;

  std::vector<size_t> boundaries;
  auto spheres = mergedBoxSpheres( boxes, spacing, boundaries );

  SplitOptions opts;
  opts.try_all_axes = true;
  opts.min_split_extent = 0.02;

  auto result = minimumEnclosingCapsules( spheres, /*parent_joint=*/0, { "link" },
                                          /*max_capsules=*/3, opts, boundaries );

  // Densely sample every box's full surface and require containment.
  // tol: capsule surface may sit at most ~spacing outside the true face
  // (the sampling guarantee is "within spacing"), plus fp slack.
  const double tol = spacing + 1e-6;
  for ( const auto &b : boxes ) {
    auto surf = sampleBoxSurface( b.half, b.center, 35 );
    double excess = worstExcess( surf, result.capsules );
    EXPECT_LE( excess, tol ) << "Box at " << b.center.transpose() << " half " << b.half.transpose()
                             << " leaks " << excess << " m outside all " << result.capsules.size()
                             << " capsules";
  }
}

INSTANTIATE_TEST_SUITE_P( Configs, MergedBoxCoverage,
                          ::testing::Values(
                              // L-shaped pair (axis gets pulled into the corner)
                              std::vector<BoxSpec>{ { { 0.40, 0.08, 0.08 }, { 0.0, 0.0, 0.0 } },
                                                    { { 0.08, 0.40, 0.08 }, { 0.32, 0.32, 0.0 } } },
                              // Large flat plate merged with a small upright box
                              std::vector<BoxSpec>{ { { 0.50, 0.40, 0.03 }, { 0.0, 0.0, 0.0 } },
                                                    { { 0.05, 0.05, 0.20 }, { 0.0, 0.0, 0.20 } } },
                              // Three boxes in a line (the chest-like split case)
                              std::vector<BoxSpec>{ { { 0.15, 0.15, 0.15 }, { -0.40, 0.0, 0.0 } },
                                                    { { 0.15, 0.15, 0.15 }, { 0.0, 0.0, 0.0 } },
                                                    { { 0.15, 0.15, 0.15 }, { 0.40, 0.0, 0.0 } } },
                              // Wide thin slab + offset cube (strong axis pull)
                              std::vector<BoxSpec>{ { { 0.60, 0.30, 0.04 }, { 0.0, 0.0, 0.0 } },
                                                    { { 0.10, 0.10, 0.10 }, { 0.55, 0.25, 0.0 } } } ) );

// ===========================================================================
// Control: prove the bug is real (corner-only leaks, sampling fixes it)
// ===========================================================================

TEST( BoxFaceContainment, SamplingFixesAtLeastOneLeakingConfig )
{
  // Guards against the fix being reverted: at least one config must leak badly
  // with corner-only sampling AND be contained once sampled.
  // (Some configs self-cover even with corners — that's fine, we need one that
  // demonstrably exercises the bug.)
  const std::vector<std::vector<BoxSpec>> configs = {
      { { { 0.40, 0.08, 0.08 }, { 0.0, 0.0, 0.0 } }, { { 0.08, 0.40, 0.08 }, { 0.32, 0.32, 0.0 } } },
      { { { 0.50, 0.40, 0.03 }, { 0.0, 0.0, 0.0 } }, { { 0.05, 0.05, 0.20 }, { 0.0, 0.0, 0.20 } } },
      { { { 0.60, 0.30, 0.04 }, { 0.0, 0.0, 0.0 } }, { { 0.10, 0.10, 0.10 }, { 0.55, 0.25, 0.0 } } },
  };

  const double spacing = 0.04;
  bool any_demonstrates_bug = false;
  for ( const auto &boxes : configs ) {
    const double corner_excess = mergedBoxWorstExcess( boxes, 0.0 );
    const double sampled_excess = mergedBoxWorstExcess( boxes, spacing );

    // Sampling must always keep coverage within tolerance.
    EXPECT_LE( sampled_excess, spacing + 1e-6 )
        << "Sampled merge still leaks " << sampled_excess << " m";

    // A config "demonstrates the bug" if corner-only leaks well beyond the
    // sampling tolerance (so reverting the fix would visibly regress).
    if ( corner_excess > 0.05 ) { // 5 cm — far beyond the 4 cm spacing tolerance
      any_demonstrates_bug = true;
    }
  }
  EXPECT_TRUE( any_demonstrates_bug )
      << "No config exercised the corner-only leak — regression test is toothless";
}

// ===========================================================================
// Single box: sampling must not break the already-correct single-box case
// ===========================================================================

TEST( BoxFaceContainment, SingleBoxStillContained )
{
  const std::array<BoxSpec, 4> boxes = { {
      { { 0.50, 0.30, 0.05 }, { 0, 0, 0 } },
      { { 0.40, 0.40, 0.40 }, { 0, 0, 0 } },
      { { 1.00, 0.20, 0.15 }, { 0, 0, 0 } },
      { { 0.30, 0.30, 0.03 }, { 0, 0, 0 } },
  } };

  const double spacing = 0.04;
  for ( const auto &b : boxes ) {
    coal::Box box( 2.0 * b.half.x(), 2.0 * b.half.y(), 2.0 * b.half.z() );
    auto spheres = extractWeightedSpheres( box, spacing );
    auto cap = minimumEnclosingCapsule( spheres, 0, { "link" } );

    auto surf = sampleBoxSurface( b.half, b.center, 35 );
    double excess = worstExcess( surf, { cap } );
    EXPECT_LE( excess, spacing + 1e-6 )
        << "Single box half " << b.half.transpose() << " leaks " << excess << " m";
  }
}

} // namespace
