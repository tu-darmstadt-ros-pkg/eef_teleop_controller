#pragma once

#include <Eigen/Core>

#include "eef_teleop_controller/cycle_stepper.hpp"
#include "eef_teleop_controller/kinematics_backend.hpp"

#include "package_file.hpp"

namespace test_helpers
{

/// update_rate of config/athena.yaml
constexpr double kAthenaDt = 0.02;

/// The simplified Athena arm from base_link to arm_end_link with its collision model
inline bool loadAthenaArm( eef_teleop_controller::KinematicsBackend &backend )
{
  const std::string urdf =
      loadPackageFile( "capsule_collision", "test/urdf/athena_arm_simplified.urdf" );
  return backend.loadModel( urdf, "base_link", "arm_end_link",
                            { "arm_joint_1", "arm_joint_2", "arm_joint_3", "arm_joint_4",
                              "arm_joint_5", "arm_joint_6", "arm_joint_7" } ) &&
         backend.loadCollision(
             urdf, loadPackageFile( "capsule_collision", "test/urdf/athena_arm_simplified.srdf" ),
             32 );
}

// Copied from config/athena.yaml, keep them in sync

inline eef_teleop_controller::MotionLimiterConfig
athenaLimits( const eef_teleop_controller::KinematicsBackend &backend )
{
  eef_teleop_controller::MotionLimiterConfig limits;
  limits.velocity_limits = ( Eigen::VectorXd( 7 ) << 1.0, 1.5, 1.5, 1.5, 2.3, 2.3, 2.3 ).finished();
  limits.acceleration_limits = Eigen::VectorXd::Constant( 7, 5.28 );
  limits.accel_enabled = true;
  limits.pos_lower = backend.jointLowerLimits();
  limits.pos_upper = backend.jointUpperLimits();
  return limits;
}

inline eef_teleop_controller::StepperConfig athenaStepperConfig()
{
  eef_teleop_controller::StepperConfig config;
  config.lambda_squared = 1e-6;
  config.damping_velocity = 0.001;
  config.damping_acceleration = 0.01;
  config.twist_linear_acceleration = 1.5;
  config.twist_angular_acceleration = 4.0;
  config.collision_avoidance = true;
  config.torque_limits =
      ( Eigen::VectorXd( 7 ) << 45.0, 19.0, 45.0, 45.0, 45.0, 10.0, 45.0 ).finished();
  config.manipulability_floor = 0.03;
  return config;
}

} // namespace test_helpers
