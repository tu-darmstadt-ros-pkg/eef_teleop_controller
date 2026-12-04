#pragma once

#include <limits>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Core>

#include <pinocchio/fwd.hpp>
#include <pinocchio/multibody/data.hpp>
#include <pinocchio/multibody/geometry.hpp>
#include <pinocchio/multibody/model.hpp>

#include <capsule_collision/capsule.hpp>
#include <capsule_collision/capsule_distance.hpp>
#include <capsule_collision/minimum_enclosing_capsule.hpp>

namespace capsule_collision
{

/// Result of the minimum-distance scan across all pairs. Without pairs distance stays max().
struct MinDistanceResult {
  double distance = std::numeric_limits<double>::max();
  size_t pair_idx = 0;
  double t_a = 0.0; // segment parameter for witness point A
  double t_b = 0.0; // segment parameter for witness point B
};

/// Full robot capsule model built from URDF collision geometry and SRDF allowed collision matrix.
///
/// Usage:
///   1. Construct with pinocchio Model, URDF string, and SRDF string
///   2. After running pinocchio FK, call updatePlacements() to transform capsules to world frame
///   3. Call computeMinPairDistance() for distance only or computeDistancesWithJacobians() for distance + gradient
class CapsuleModel
{
public:
  /// Capsule endpoint in world frame
  struct WorldCapsule {
    Eigen::Vector3d p0;
    Eigen::Vector3d p1;
  };

  /// Distance result augmented with Jacobian
  struct DistanceWithJacobian {
    size_t pair_idx;
    DistanceResult dist;
    Eigen::RowVectorXd dd_dq; // 1 × nv Jacobian of distance w.r.t. joint angles
  };

  /// Construct from URDF + SRDF strings.
  ///
  /// @param model  Pinocchio kinematic model (must already be built from the same URDF)
  /// @param urdf_string  URDF XML content
  /// @param srdf_string  SRDF XML content (for disable_collisions entries)
  /// @param max_excess  Maximum allowed excess distance for capsule approximation.
  ///                    Default infinity = single bounding capsule per geometry object.
  /// @param max_capsules_per_group  Maximum capsules per merged geometry group.
  ///                    When > 1, elongated groups are split into multiple tighter capsules.
  ///                    Default 1 = no splitting (single enclosing capsule per group).
  /// @param split_links  Link names that act as split boundaries.  Geometries on a split
  ///                     link (or any of its descendant frames) are placed in a separate
  ///                     capsule group even though Pinocchio folds them into the same
  ///                     parent joint as the rest of the rigid body.
  /// @param split_options  Controls how geometry groups are split into multiple capsules.
  CapsuleModel( const pinocchio::Model &model, const std::string &urdf_string,
                const std::string &srdf_string,
                double max_excess = std::numeric_limits<double>::infinity(),
                int max_capsules_per_group = 1, const std::vector<std::string> &split_links = {},
                const capsule_collision::SplitOptions &split_options = {} );

  /// Update all capsule positions in world frame.
  /// Must be called after pinocchio::forwardKinematics() and pinocchio::updateFramePlacements().
  void updatePlacements( const pinocchio::Model &model, pinocchio::Data &data );

  /// Find the minimum-distance pair across all active pairs without heap allocation.
  /// Must be called after updatePlacements().
  MinDistanceResult computeMinPairDistance() const;

  /// Compute distances for all active pairs
  std::vector<DistanceResult> computeAllDistances() const;

  /// Compute distance + Jacobian for pairs below threshold.
  /// Must be called after updatePlacements() and pinocchio::computeJointJacobians().
  std::vector<DistanceWithJacobian> computeDistancesWithJacobians( const pinocchio::Model &model,
                                                                   pinocchio::Data &data,
                                                                   double threshold ) const;

  // --- Accessors ---

  const std::vector<Capsule> &capsules() const { return capsules_; }
  const std::vector<CapsulePair> &pairs() const { return pairs_; }
  const std::vector<WorldCapsule> &worldCapsules() const { return world_capsules_; }
  const pinocchio::GeometryModel &geometryModel() const { return geom_model_; }
  const std::vector<std::vector<WeightedSphere>> &sphereGroups() const { return sphere_groups_; }

private:
  static std::set<std::pair<std::string, std::string>> parseSRDF( const std::string &srdf_string );
  void generatePairs( const std::set<std::pair<std::string, std::string>> &disabled_pairs );

  /// Accumulate sign * n^T * J of the witness point at parameter t on capsule cap.
  void addWitnessJacobian( const Capsule &cap, const WorldCapsule &wc, double t, double sign,
                           const Eigen::Vector3d &n, const pinocchio::Model &model,
                           pinocchio::Data &data, Eigen::Ref<Eigen::RowVectorXd> dd_dq_out ) const;

  pinocchio::GeometryModel geom_model_;

  std::vector<Capsule> capsules_;
  std::vector<std::vector<WeightedSphere>> sphere_groups_;
  std::vector<CapsulePair> pairs_;
  std::vector<WorldCapsule> world_capsules_;

  /// Pre-computed radius sum per pair (avoids indirection in hot loop)
  std::vector<double> pair_radius_sums_;

  int nv_ = 0;

  mutable Eigen::MatrixXd J_workspace_; // 6 × nv
};

} // namespace capsule_collision
