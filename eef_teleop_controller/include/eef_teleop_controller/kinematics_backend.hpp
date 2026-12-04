// Copyright 2026

#ifndef EEF_TELEOP_CONTROLLER__KINEMATICS_BACKEND_HPP_
#define EEF_TELEOP_CONTROLLER__KINEMATICS_BACKEND_HPP_

#include <memory>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "rclcpp/logger.hpp"

#include "capsule_collision/fcl_collision_provider.hpp"
#include "halley_ik/core/pinocchio_model.hpp"
#include "halley_ik/solver/halley_solver.hpp"
#include "halley_ik/solver/solver_options.hpp"

namespace eef_teleop_controller
{

/// Pinocchio model, nullspace refinement and collision model, used by one thread at a time
class KinematicsBackend
{
public:
  explicit KinematicsBackend( rclcpp::Logger logger ) : logger_( std::move( logger ) ) { }

  /// Fails unless the chain has one joint per entry of arm_joints
  bool loadModel( const std::string &urdf, const std::string &base_frame,
                  const std::string &tip_frame, const std::vector<std::string> &arm_joints );

  /// Keeps the closest `max_pairs` pairs per query. Fails for 0, which the provider reads as
  /// unlimited while the step QP sizes its rows by max_pairs.
  bool loadCollision( const std::string &urdf, const std::string &srdf, std::size_t max_pairs );

  int dof() const { return dof_; }
  bool hasCollision() const { return collision_ != nullptr; }
  std::size_t maxCollisionPairs() const { return max_collision_pairs_; }

  /// Pairs closer than `threshold` at chain configuration q, with chain-space gradients.
  /// Reuses the capacity of `pairs`.
  void collisionPairs( const Eigen::VectorXd &q, double threshold,
                       std::vector<capsule_collision::CollisionPairResult> &pairs ) const;

  /// Pairs closer than `threshold` and those that can come closer than `reach` within `horizon`
  /// seconds while chain joint i moves at most at joint_speed(i), see
  /// FclCollisionProvider::computeApproachingCollisionPairs
  void collisionPairs( const Eigen::VectorXd &q, double threshold, double reach,
                       const Eigen::VectorXd &joint_speed, double horizon,
                       std::vector<capsule_collision::CollisionPairResult> &pairs ) const;

  /// Joint capsules of the collision filter at the last collision query
  void
  collisionCapsules( std::vector<capsule_collision::FclCollisionProvider::WorldCapsule> &capsules ) const
  {
    collision_->linkCapsules( capsules );
  }

  /// Static gravity torque on the chain and its derivative w.r.t. the chain angles
  void gravity( const Eigen::VectorXd &q, Eigen::VectorXd &tau, Eigen::MatrixXd &dtau ) const
  {
    model_->computeGravity( q, tau, dtau );
  }

  /// Non-chain joints (e.g. flippers) whose measured state the collision model and the gravity
  /// torque use
  halley_ik::PinocchioModel::JointSlot jointSlot( const std::string &name ) const
  {
    return model_->jointSlot( name );
  }
  /// True for a joint between base_frame and tip_frame, it moves the tip relative to the base
  bool onChainPath( const std::string &joint ) const;
  void setJointPositions( const std::vector<halley_ik::PinocchioModel::JointSlot> &slots,
                          const Eigen::VectorXd &q )
  {
    model_->setJointPositions( slots, q );
  }
  /// Position limits, infinite for continuous joints
  const Eigen::VectorXd &jointLowerLimits() const { return lower_limits_; }
  const Eigen::VectorXd &jointUpperLimits() const { return upper_limits_; }

  Eigen::Isometry3d forwardKinematics( const Eigen::VectorXd &q ) const;
  void computeKinematics( const Eigen::VectorXd &q, Eigen::Isometry3d &T, Eigen::MatrixXd &J ) const;

  halley_ik::RefinementResult refine( const Eigen::Isometry3d &goal, const Eigen::VectorXd &q_start,
                                      const halley_ik::RefinementOptions &opts ) const;

private:
  rclcpp::Logger logger_;
  std::shared_ptr<halley_ik::PinocchioModel> model_;
  std::unique_ptr<halley_ik::HalleySolver<Eigen::Dynamic>> refiner_;
  std::shared_ptr<capsule_collision::FclCollisionProvider> collision_;
  std::size_t max_collision_pairs_ = 0;
  int dof_ = 0;
  std::string base_frame_, tip_frame_;
  Eigen::VectorXd lower_limits_, upper_limits_;
};

} // namespace eef_teleop_controller

#endif // EEF_TELEOP_CONTROLLER__KINEMATICS_BACKEND_HPP_
