#pragma once

#include <pinocchio/fwd.hpp>

#include <memory>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <pinocchio/multibody/data.hpp>
#include <pinocchio/multibody/model.hpp>

#include "capsule_collision/collision_provider.hpp"

namespace capsule_collision
{

/// Exact distances between the URDF collision meshes via Pinocchio's GeometryModel and coal.
/// Skips SRDF disabled pairs, adjacent links and pairs no chain joint can move.
/// Capsule lower bounds per joint and per primitive select the pairs for an exact coal query,
/// which yields distance and witness points. Gradients are n^T (Jp2 - Jp1).
/// PIMPL keeps the geometry types out of this header to avoid Eigen ABI issues with prebuilt pinocchio.
class FclCollisionProvider final : public CollisionProvider
{
public:
  FclCollisionProvider( const pinocchio::Model &model, const std::string &urdf_string,
                        const std::string &srdf_string, const std::vector<int> &chain_v_indices,
                        int chain_nv );

  ~FclCollisionProvider() override;

  FclCollisionProvider( const FclCollisionProvider & ) = delete;
  FclCollisionProvider &operator=( const FclCollisionProvider & ) = delete;
  FclCollisionProvider( FclCollisionProvider && ) noexcept;
  FclCollisionProvider &operator=( FclCollisionProvider && ) noexcept;

  using CollisionProvider::computeActiveCollisionPairs;
  void computeActiveCollisionPairs( const pinocchio::Model &model, pinocchio::Data &data,
                                    double threshold,
                                    std::vector<CollisionPairResult> &results ) const override;

  /// Pairs closer than threshold or than reach + horizon * s, with s a bound on the pair's
  /// approach speed while chain joint i moves at most at joint_speed(i). Pairs without a capsule
  /// bound always count.
  void computeApproachingCollisionPairs( const pinocchio::Model &model, pinocchio::Data &data,
                                         double threshold, double reach,
                                         const Eigen::VectorXd &joint_speed, double horizon,
                                         std::vector<CollisionPairResult> &results ) const;

  double computeMinDistance( const pinocchio::Model &model, pinocchio::Data &data ) const override;

  std::size_t numPairs() const override;

  /// Capsule of the first filter stage, endpoints in the world frame
  struct WorldCapsule {
    Eigen::Vector3d p0;
    Eigen::Vector3d p1;
    double radius;
  };

  /// Joint capsules placed at the last query, `capsules` keeps its capacity
  void linkCapsules( std::vector<WorldCapsule> &capsules ) const;

  /// Keep only the closest `max_pairs` results (0 = all)
  void setMaxPairs( std::size_t max_pairs ) { max_pairs_ = max_pairs; }

private:
  /// Without joint_speed it is computeActiveCollisionPairs
  void collectPairs( const pinocchio::Model &model, pinocchio::Data &data, double threshold,
                     double reach, const Eigen::VectorXd *joint_speed, double horizon,
                     std::vector<CollisionPairResult> &results ) const;

  struct Impl;
  std::unique_ptr<Impl> impl_;

  std::vector<int> chain_v_indices_;
  int chain_nv_;
  std::size_t max_pairs_ = 0;
};

} // namespace capsule_collision
