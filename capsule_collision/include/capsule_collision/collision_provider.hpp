#pragma once

#include <pinocchio/fwd.hpp>

#include <string>
#include <vector>

#include <Eigen/Core>
#include <pinocchio/multibody/data.hpp>
#include <pinocchio/multibody/model.hpp>

namespace capsule_collision
{

/// Gradients live inline up to this many chain joints, so reused results never allocate
constexpr int kMaxChainDof = 16;
using ChainRow = Eigen::Matrix<double, 1, Eigen::Dynamic, Eigen::RowMajor, 1, kMaxChainDof>;

/// Result for a single active collision pair
struct CollisionPairResult {
  int pair_idx = 0;
  double distance = 0.0;
  ChainRow dd_dq_chain;                              ///< 1 × chain_nv distance gradient
  Eigen::Vector3d point_a = Eigen::Vector3d::Zero(); ///< witness point on the first body (world)
  Eigen::Vector3d point_b = Eigen::Vector3d::Zero(); ///< witness point on the second body (world)
};

/// Self-collision distances and their gradients in chain velocity space
class CollisionProvider
{
public:
  virtual ~CollisionProvider() = default;

  /// Collects all pairs closer than threshold with their chain-space distance gradients.
  /// @param model Pinocchio model that data was computed with
  /// @param data  Pinocchio data with placements and joint Jacobians from computeJointJacobians
  /// @param threshold Only return pairs with distance < threshold
  /// @param results Active pair results with distances and gradients, its capacity is reused
  virtual void computeActiveCollisionPairs( const pinocchio::Model &model, pinocchio::Data &data,
                                            double threshold,
                                            std::vector<CollisionPairResult> &results ) const = 0;

  std::vector<CollisionPairResult> computeActiveCollisionPairs( const pinocchio::Model &model,
                                                                pinocchio::Data &data,
                                                                double threshold ) const
  {
    std::vector<CollisionPairResult> results;
    computeActiveCollisionPairs( model, data, threshold, results );
    return results;
  }

  /// Minimum distance over all pairs, cheaper since it skips the gradients
  virtual double computeMinDistance( const pinocchio::Model &model, pinocchio::Data &data ) const = 0;

  /// Number of pairs that are checked
  virtual std::size_t numPairs() const = 0;
};

} // namespace capsule_collision
