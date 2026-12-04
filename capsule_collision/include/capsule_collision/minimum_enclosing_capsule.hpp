#pragma once

#include <string>
#include <vector>

#include <Eigen/Core>

#include <coal/shape/geometric_shapes.h>

#include <capsule_collision/capsule.hpp>

namespace capsule_collision
{

/// Sphere sample of a geometry, the input of the enclosing capsule fit.
struct WeightedSphere {
  Eigen::Vector3d center;
  double radius;
};

namespace detail
{

/// Parameters of an enclosing capsule for a given axis direction.
struct EnclosingParams {
  double radius;
  double t_lo; ///< axial coordinate of segment start (relative to centroid)
  double t_hi; ///< axial coordinate of segment end
  double volume;
};

/// Compute enclosing capsule parameters for a fixed axis direction d.
EnclosingParams computeEnclosingParams( const std::vector<WeightedSphere> &spheres,
                                        const Eigen::Vector3d &centroid, const Eigen::Vector3d &d );

/// Convert spherical coordinates to unit direction vector.
Eigen::Vector3d sphericalToDirection( double theta, double phi );

/// Convert unit direction to spherical coordinates (theta, phi).
std::pair<double, double> directionToSpherical( const Eigen::Vector3d &d );

/// Full PCA result: centroid, eigenvalues (ascending), and eigenvectors.
struct PCAResult {
  Eigen::Vector3d centroid;
  Eigen::Vector3d eigenvalues;  ///< ascending: (λ₃, λ₂, λ₁) where λ₁ ≥ λ₂ ≥ λ₃
  Eigen::Matrix3d eigenvectors; ///< columns match eigenvalues (col(2) = largest)
};

/// Compute full PCA of weighted sphere centers.
PCAResult computePCA( const std::vector<WeightedSphere> &spheres );

/// True if a fit with n_a capsules of total volume_a beats one with n_b capsules and volume_b.
/// More capsules win unless they cost over 1.5x the volume. Fewer win below 0.7x.
bool preferCapsuleFit( size_t n_a, double volume_a, size_t n_b, double volume_b );

} // namespace detail

/// Extract weighted spheres that represent a coal primitive for enclosing capsule fits.
///
/// One capsule enclosing all spheres encloses spheres, capsules, boxes and cylinders with
/// halfLength >= radius. Flat cylinders are sampled at N >= 12 rim points per face and leak
/// up to R(1 - cos(pi/N)), at most 3.4% of R. When the spheres are split over several
/// capsules, flat cylinders and boxes are only covered at their samples.
///
/// All sphere centers are in the geometry object's local frame.
/// The caller must transform them via GeometryObject::placement.
///
/// @param box_sample_spacing  Grid spacing (meters) of box face samples. <= 0 samples the
///   8 corners only, which suffices for a single enclosing capsule.
///
/// Supported types: Sphere, Capsule, Cylinder, Box.
/// Throws std::runtime_error for unsupported types.
std::vector<WeightedSphere> extractWeightedSpheres( const coal::CollisionGeometry &geometry,
                                                    double box_sample_spacing = 0.0 );

/// Compute the minimum-volume enclosing capsule for a set of weighted spheres.
///
/// Uses PCA initialization + multi-start Nelder-Mead optimization over axis
/// direction on S².  For a fixed axis direction, the radius and endpoints are
/// computed analytically using the Eberly hemispherical-cap trick.
Capsule minimumEnclosingCapsule( const std::vector<WeightedSphere> &spheres,
                                 pinocchio::JointIndex parent_joint,
                                 std::vector<std::string> source_link_names );

/// Check containment of a weighted sphere inside a capsule.
/// Returns the maximum violation distance (negative = fully enclosed).
double sphereContainmentViolation( const WeightedSphere &sphere, const Capsule &capsule );

/// Compute the volume of a capsule.
double capsuleVolume( const Capsule &cap );

/// Options controlling how geometry groups are split into multiple capsules.
struct SplitOptions {
  /// Minimum spatial extent (meters) along the split axis to allow splitting.
  /// Prevents splitting tiny geometry groups. Default 0.04.
  double min_split_extent = 0.04;

  /// When true, try splitting along all 3 PCA eigenvectors and keep the
  /// split that produces the lowest total capsule volume. When false,
  /// only the principal PCA axis is tried. Default false.
  bool try_all_axes = false;
};

/// Result of multi-capsule splitting.
struct MultiCapsuleResult {
  std::vector<Capsule> capsules;
  std::vector<std::vector<WeightedSphere>> sphere_groups;
};

/// Compute minimum-volume enclosing capsules, potentially splitting into
/// multiple capsules when the cross-section is elongated.
///
/// @param geometry_boundaries  Optional: indices into @p spheres marking the start
///   of each source geometry's sphere block.  When provided, PCA for split-axis
///   detection uses geometry centroids (one per geometry) instead of individual
///   sphere centers, preventing a single geometry with many spheres (e.g. a flat
///   cylinder's rim points) from dominating the splitting decision.
///   Example: {0, 28, 36} means spheres[0..27] are geometry 0, spheres[28..35]
///   are geometry 1, and spheres[36..end] are geometry 2.
MultiCapsuleResult minimumEnclosingCapsules( const std::vector<WeightedSphere> &spheres,
                                             pinocchio::JointIndex parent_joint,
                                             std::vector<std::string> source_link_names,
                                             int max_capsules = 1, const SplitOptions &options = {},
                                             const std::vector<size_t> &geometry_boundaries = {} );

/// Greedily merge capsules (with their underlying sphere groups) down to a budget.
///
/// Starting from one capsule per geometry, repeatedly merges the pair whose
/// combined bounding capsule (fit to the union of their source spheres) has
/// the smallest volume.  This guarantees that merged capsules tightly enclose
/// the actual geometry, not just the previous capsule endpoints.
///
/// @param capsules        Input capsules (one per geometry, already in joint frame)
/// @param sphere_groups   Source spheres for each capsule (parallel to @p capsules)
/// @param max_capsules    Target capsule count
/// @return Merged capsules + sphere groups (size <= max_capsules)
MultiCapsuleResult greedyMergeCapsules( std::vector<Capsule> capsules,
                                        std::vector<std::vector<WeightedSphere>> sphere_groups,
                                        int max_capsules );

} // namespace capsule_collision
