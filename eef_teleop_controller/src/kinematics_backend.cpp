// Copyright 2026
#include "eef_teleop_controller/kinematics_backend.hpp"

#include <limits>

#include "rclcpp/logging.hpp"

namespace eef_teleop_controller
{

bool KinematicsBackend::loadModel( const std::string &urdf, const std::string &base_frame,
                                   const std::string &tip_frame,
                                   const std::vector<std::string> &arm_joints )
{
  auto new_model = std::make_shared<halley_ik::PinocchioModel>();
  if ( !new_model->loadFromURDF( urdf, base_frame, tip_frame, arm_joints ) ) {
    RCLCPP_ERROR( logger_, "PinocchioModel::loadFromURDF failed (base=%s, tip=%s)",
                  base_frame.c_str(), tip_frame.c_str() );
    return false;
  }

  const int model_dof = new_model->getDof();
  if ( model_dof != static_cast<int>( arm_joints.size() ) ) {
    RCLCPP_ERROR( logger_, "Model DOF (%d) != arm_joints size (%zu)", model_dof, arm_joints.size() );
    return false;
  }

  model_ = new_model;
  dof_ = model_dof;
  base_frame_ = base_frame;
  tip_frame_ = tip_frame;
  refiner_ = std::make_unique<halley_ik::HalleySolver<Eigen::Dynamic>>( model_ );
  // The model's ±π for continuous joints is their wrap range, not a stop
  lower_limits_ = model_->getJointLowerLimits();
  upper_limits_ = model_->getJointUpperLimits();
  for ( int i = 0; i < dof_; ++i ) {
    if ( model_->getJointContinuousFlags()[i] ) {
      lower_limits_( i ) = -std::numeric_limits<double>::infinity();
      upper_limits_( i ) = std::numeric_limits<double>::infinity();
    }
  }
  return true;
}

bool KinematicsBackend::loadCollision( const std::string &urdf, const std::string &srdf,
                                       std::size_t max_pairs )
{
  if ( max_pairs == 0 ) {
    RCLCPP_ERROR( logger_, "The collision model needs max_pairs of at least 1" );
    return false;
  }
  try {
    collision_ = std::make_shared<capsule_collision::FclCollisionProvider>(
        model_->getModel(), urdf, srdf, model_->getChainVIndices(), model_->getDof() );
  } catch ( const std::exception &e ) {
    RCLCPP_ERROR( logger_, "Failed to load the collision model: %s", e.what() );
    collision_.reset();
    return false;
  }
  collision_->setMaxPairs( max_pairs );
  max_collision_pairs_ = max_pairs;
  RCLCPP_INFO( logger_, "Collision model loaded: %zu pairs", collision_->numPairs() );
  return true;
}

void KinematicsBackend::collisionPairs( const Eigen::VectorXd &q, double threshold,
                                        std::vector<capsule_collision::CollisionPairResult> &pairs ) const
{
  model_->computeJointJacobians( q );
  collision_->computeActiveCollisionPairs( model_->getModel(), model_->getThreadData(), threshold,
                                           pairs );
}

void KinematicsBackend::collisionPairs( const Eigen::VectorXd &q, double threshold, double reach,
                                        const Eigen::VectorXd &joint_speed, double horizon,
                                        std::vector<capsule_collision::CollisionPairResult> &pairs ) const
{
  model_->computeJointJacobians( q );
  collision_->computeApproachingCollisionPairs( model_->getModel(), model_->getThreadData(),
                                                threshold, reach, joint_speed, horizon, pairs );
}

bool KinematicsBackend::onChainPath( const std::string &joint ) const
{
  const auto &model = model_->getModel();
  if ( !model.existJointName( joint ) ) {
    return false;
  }
  const auto id = model.getJointId( joint );
  auto ancestor_of = [&]( const std::string &frame ) {
    for ( auto j = model.frames[model.getFrameId( frame )].parentJoint; j != 0;
          j = model.parents[j] ) {
      if ( j == id ) {
        return true;
      }
    }
    return false;
  };
  return ancestor_of( base_frame_ ) != ancestor_of( tip_frame_ );
}

Eigen::Isometry3d KinematicsBackend::forwardKinematics( const Eigen::VectorXd &q ) const
{
  return model_->forwardKinematics( q );
}

void KinematicsBackend::computeKinematics( const Eigen::VectorXd &q, Eigen::Isometry3d &T,
                                           Eigen::MatrixXd &J ) const
{
  model_->computeKinematics( q, T, J );
}

halley_ik::RefinementResult KinematicsBackend::refine( const Eigen::Isometry3d &goal,
                                                       const Eigen::VectorXd &q_start,
                                                       const halley_ik::RefinementOptions &opts ) const
{
  return refiner_->refine( goal, q_start, opts );
}

} // namespace eef_teleop_controller
