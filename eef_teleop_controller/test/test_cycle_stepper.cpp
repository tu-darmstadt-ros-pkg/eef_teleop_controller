// Pinocchio fwd header must come first
#include <pinocchio/fwd.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <random>
#include <string>

#include "eef_teleop_controller/cycle_stepper.hpp"
#include "eef_teleop_controller/kinematics_backend.hpp"
#include "halley_ik/core/manipulability.hpp"

#include "alloc_counter.hpp"
#include "athena_config.hpp"

using eef_teleop_controller::CycleStepper;
using eef_teleop_controller::KinematicsBackend;
using eef_teleop_controller::MotionLimiter;
using eef_teleop_controller::MotionLimiterConfig;
using eef_teleop_controller::StepCommand;
using eef_teleop_controller::StepperConfig;
using eef_teleop_controller::StepResult;

namespace
{

constexpr double kDt = 0.01;

class CycleStepperTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    urdf_ = test_helpers::loadPackageFile( "capsule_collision",
                                           "test/urdf/athena_arm_simplified.urdf" );
    ASSERT_TRUE( backend_.loadModel( urdf_, "base_link", "arm_end_link",
                                     { "arm_joint_1", "arm_joint_2", "arm_joint_3", "arm_joint_4",
                                       "arm_joint_5", "arm_joint_6", "arm_joint_7" } ) );
    ASSERT_TRUE(
        backend_.loadCollision( urdf_,
                                test_helpers::loadPackageFile(
                                    "capsule_collision", "test/urdf/athena_arm_simplified.srdf" ),
                                32 ) );
  }

  std::unique_ptr<CycleStepper> makeStepper( const StepperConfig &config, bool accel = false,
                                             double acceleration_limit = 10.0 )
  {
    MotionLimiterConfig limits;
    limits.accel_enabled = accel;
    limits.velocity_limits = Eigen::VectorXd::Constant( 7, 1.5 );
    limits.acceleration_limits = Eigen::VectorXd::Constant( 7, acceleration_limit );
    limits.pos_lower = backend_.jointLowerLimits();
    limits.pos_upper = backend_.jointUpperLimits();
    return std::make_unique<CycleStepper>( backend_, MotionLimiter( limits ), config );
  }

  /// Smallest distance over all pairs within a metre
  double minDistance( const Eigen::VectorXd &q )
  {
    std::vector<capsule_collision::CollisionPairResult> pairs;
    backend_.collisionPairs( q, 1.0, pairs );
    double d = std::numeric_limits<double>::infinity();
    for ( const auto &pair : pairs ) { d = std::min( d, pair.distance ); }
    return d;
  }

  /// Jog with constant joint velocity, perfect tracking, return the visited configurations
  std::vector<Eigen::VectorXd> jog( CycleStepper &stepper, const Eigen::VectorXd &q0,
                                    const Eigen::VectorXd &velocity, int cycles )
  {
    stepper.reset( q0 );
    StepCommand command;
    command.kind = StepCommand::Kind::JOINT;
    command.joint_velocity = velocity;
    std::vector<Eigen::VectorXd> visited;
    for ( int c = 0; c < cycles; ++c ) {
      stepper.step( command, stepper.command(), kDt );
      visited.push_back( stepper.command() );
    }
    return visited;
  }

  std::string urdf_;
  KinematicsBackend backend_{ rclcpp::get_logger( "test" ) };
};

/// Heap allocations per cycle once the buffers are warm
double allocationsPerCycle( CycleStepper &stepper, const StepCommand &command )
{
  for ( int c = 0; c < 20; ++c ) { stepper.step( command, stepper.command(), kDt ); }
  constexpr int kCycles = 100;
  alloc_counter::count = 0;
  alloc_counter::counting = true;
  for ( int c = 0; c < kCycles; ++c ) { stepper.step( command, stepper.command(), kDt ); }
  alloc_counter::counting = false;
  return static_cast<double>( alloc_counter::count ) / kCycles;
}

} // namespace

class CollisionTest : public CycleStepperTest, public ::testing::WithParamInterface<bool>
{
};

TEST_P( CollisionTest, CollisionDamperStopsAtTheSafetyDistance )
{
  const bool accel = GetParam();
  // A configuration with one pair a few centimetres apart
  std::mt19937 rng( 11 );
  Eigen::VectorXd q0( 7 );
  Eigen::RowVectorXd gradient;
  std::vector<capsule_collision::CollisionPairResult> pairs;
  for ( int attempt = 0; attempt < 5000 && gradient.size() == 0; ++attempt ) {
    for ( int i = 0; i < 7; ++i ) {
      q0( i ) = std::uniform_real_distribution<double>( -2.0, 2.0 )( rng );
    }
    backend_.collisionPairs( q0, 0.08, pairs );
    if ( !pairs.empty() && pairs.front().distance > 0.05 && minDistance( q0 ) > 0.05 ) {
      gradient = pairs.front().dd_dq_chain;
    }
  }
  ASSERT_GT( gradient.size(), 0 ) << "no configuration near a collision found";
  // Straight down the distance gradient at 0.5 rad/s
  const Eigen::VectorXd velocity = -0.5 * gradient.transpose().normalized();

  StepperConfig config;
  config.collision_avoidance = true;
  config.collision_safety_distance = 0.02;
  config.collision_activation_distance = 0.1;
  auto avoiding = makeStepper( config, accel );
  double avoided_min = std::numeric_limits<double>::infinity();
  for ( const auto &q : jog( *avoiding, q0, velocity, 150 ) ) {
    avoided_min = std::min( avoided_min, minDistance( q ) );
  }

  config.collision_avoidance = false;
  auto blind = makeStepper( config, accel );
  double blind_min = std::numeric_limits<double>::infinity();
  for ( const auto &q : jog( *blind, q0, velocity, 150 ) ) {
    blind_min = std::min( blind_min, minDistance( q ) );
  }

  EXPECT_LT( blind_min, 0.02 ) << "the jog does not reach a collision, the test proves nothing";
  EXPECT_GT( avoided_min, 0.02 - 2e-3 );
}

class TorqueTest : public CycleStepperTest, public ::testing::WithParamInterface<bool>
{
};

TEST_P( TorqueTest, TorqueLimitIsNotExceeded )
{
  const bool accel = GetParam();
  Eigen::VectorXd q0 = Eigen::VectorXd::Zero( 7 );
  q0( 1 ) = 0.6;
  q0( 3 ) = -0.8;
  Eigen::VectorXd tau;
  Eigen::MatrixXd dtau;
  backend_.gravity( q0, tau, dtau );

  // Jog the joint that loads joint 2 fastest, toward more load
  Eigen::Index joint;
  dtau.row( 1 ).cwiseAbs().maxCoeff( &joint );
  Eigen::VectorXd velocity = Eigen::VectorXd::Zero( 7 );
  velocity( joint ) = 0.5 * ( ( dtau( 1, joint ) > 0.0 ) == ( tau( 1 ) > 0.0 ) ? 1.0 : -1.0 );

  const double torque_limit = std::abs( tau( 1 ) ) + 1.0;
  StepperConfig config;
  config.torque_limits = Eigen::VectorXd::Constant( 7, 1000.0 );
  config.torque_limits( 1 ) = torque_limit;
  auto limited = makeStepper( config, accel );
  double limited_peak = 0.0;
  for ( const auto &q : jog( *limited, q0, velocity, 100 ) ) {
    backend_.gravity( q, tau, dtau );
    limited_peak = std::max( limited_peak, std::abs( tau( 1 ) ) );
  }

  config.torque_limits.resize( 0 );
  auto unlimited = makeStepper( config, accel );
  double unlimited_peak = 0.0;
  for ( const auto &q : jog( *unlimited, q0, velocity, 100 ) ) {
    backend_.gravity( q, tau, dtau );
    unlimited_peak = std::max( unlimited_peak, std::abs( tau( 1 ) ) );
  }

  EXPECT_GT( unlimited_peak, torque_limit + 0.5 ) << "the jog never exceeds the limit";
  EXPECT_LT( limited_peak, torque_limit + 0.05 );
}

TEST_F( CycleStepperTest, ContinuousJointsPassHalfATurn )
{
  // MoveIt's front and back poses put arm_joint_1 and arm_joint_5 at 3.14
  StepperConfig config;
  auto stepper = makeStepper( config, true );
  Eigen::VectorXd q0( 7 );
  q0 << 3.14, 1.2, 0.0, -0.4, 3.14, 0.6, 0.0;
  Eigen::VectorXd velocity = Eigen::VectorXd::Zero( 7 );
  velocity( 0 ) = 0.5;
  velocity( 4 ) = 0.5;
  const Eigen::VectorXd q = jog( *stepper, q0, velocity, 100 ).back();
  EXPECT_GT( q( 0 ), 3.5 );
  EXPECT_GT( q( 4 ), 3.5 );
}

TEST_F( CycleStepperTest, PhaseTimesCoverTheStep )
{
  StepperConfig config;
  config.collision_avoidance = true;
  config.torque_limits = Eigen::VectorXd::Constant( 7, 1000.0 );
  auto stepper = makeStepper( config, true );
  Eigen::VectorXd q0 = Eigen::VectorXd::Zero( 7 );
  q0( 1 ) = 0.6;
  q0( 3 ) = -0.8;
  stepper->reset( q0 );
  StepCommand command;
  command.kind = StepCommand::Kind::TWIST;
  command.linear = Eigen::Vector3d( 0.05, 0.0, 0.0 );
  const auto r = stepper->step( command, q0, kDt );
  EXPECT_GT( r.task_us, 0.0 );
  EXPECT_GT( r.collision_us, 0.0 );
  EXPECT_GT( r.torque_us, 0.0 );
  EXPECT_GT( r.qp_us, 0.0 );
  EXPECT_GE( r.step_time_us, r.task_us + r.collision_us + r.torque_us + r.qp_us );
}

TEST_F( CycleStepperTest, CycleAllocatesOnlyInProxSuite )
{
  StepperConfig config;
  config.damping_velocity = 0.001;
  config.damping_acceleration = 0.01;
  config.torque_limits = Eigen::VectorXd::Constant( 7, 1000.0 );
  config.manipulability_floor = 0.03;
  config.twist_linear_acceleration = 1.5;
  config.twist_angular_acceleration = 4.0;
  auto stepper = makeStepper( config, true );
  Eigen::VectorXd q0 = Eigen::VectorXd::Zero( 7 );
  q0( 1 ) = 0.6;
  q0( 3 ) = -0.8;
  stepper->reset( q0 );
  StepCommand command;
  command.kind = StepCommand::Kind::TWIST;
  command.linear = Eigen::Vector3d( 0.05, 0.0, 0.0 );
  command.nullspace_velocity = Eigen::VectorXd::Constant( 7, 0.1 );
  // ProxSuite allocates in update() and solve(), at most 3 per cycle here. A solve that runs to
  // max_iter allocates far more.
  EXPECT_LE( allocationsPerCycle( *stepper, command ), 3.0 );
}

/// Peak tip acceleration and largest distance from the commanded polyline: 0.1 m/s along
/// +x for 0.5 s, then +y for 1 s, then a zero twist, perfect tracking
std::pair<double, double> cornerRun( CycleStepper &stepper, const KinematicsBackend &backend )
{
  Eigen::VectorXd q0 = Eigen::VectorXd::Zero( 7 );
  q0( 1 ) = 0.6;
  q0( 3 ) = -0.8;
  q0( 5 ) = 0.4;
  stepper.reset( q0 );
  const Eigen::Vector3d start = backend.forwardKinematics( q0 ).translation();
  const std::vector<Eigen::Vector3d> corners = { start, start + Eigen::Vector3d( 0.05, 0.0, 0.0 ),
                                                 start + Eigen::Vector3d( 0.05, 0.1, 0.0 ) };
  std::vector<Eigen::Vector3d> tips{ start };
  StepCommand command;
  command.kind = StepCommand::Kind::TWIST;
  for ( int c = 0; c < 200; ++c ) {
    const Eigen::Vector3d base = c < 50    ? Eigen::Vector3d( 0.1, 0.0, 0.0 )
                                 : c < 150 ? Eigen::Vector3d( 0.0, 0.1, 0.0 )
                                           : Eigen::Vector3d::Zero();
    command.linear = backend.forwardKinematics( stepper.command() ).rotation().transpose() * base;
    stepper.step( command, stepper.command(), kDt );
    tips.push_back( backend.forwardKinematics( stepper.command() ).translation() );
  }
  double peak_accel = 0.0;
  double deviation = 0.0;
  for ( size_t k = 0; k < tips.size(); ++k ) {
    if ( k >= 2 ) {
      peak_accel = std::max(
          peak_accel, ( ( tips[k] - 2 * tips[k - 1] + tips[k - 2] ) / ( kDt * kDt ) ).norm() );
    }
    double nearest = 1e9;
    for ( size_t s = 1; s < corners.size(); ++s ) {
      const Eigen::Vector3d seg = corners[s] - corners[s - 1];
      const double t =
          std::clamp( ( tips[k] - corners[s - 1] ).dot( seg ) / seg.squaredNorm(), 0.0, 1.0 );
      nearest = std::min( nearest, ( tips[k] - corners[s - 1] - t * seg ).norm() );
    }
    deviation = std::max( deviation, nearest );
  }
  return { peak_accel, deviation };
}

/// Largest drift of a tool center 0.15 m ahead of the tip while it turns about base z at
/// 0.5 rad/s for 1 s, reverses for 1 s and stops, and its peak angular acceleration
std::pair<double, double> turnRun( CycleStepper &stepper, const KinematicsBackend &backend )
{
  Eigen::VectorXd q0 = Eigen::VectorXd::Zero( 7 );
  q0( 1 ) = 0.6;
  q0( 3 ) = -0.8;
  q0( 5 ) = 0.4;
  stepper.reset( q0 );
  StepCommand command;
  command.kind = StepCommand::Kind::TWIST;
  command.tool_offset.translation() = Eigen::Vector3d( 0.0, 0.0, 0.15 );
  auto tool = [&]( const Eigen::VectorXd &q ) {
    return backend.forwardKinematics( q ) * command.tool_offset;
  };
  const Eigen::Vector3d start = tool( q0 ).translation();
  std::vector<Eigen::Matrix3d> rotations{ tool( q0 ).linear() };
  double drift = 0.0;
  for ( int c = 0; c < 250; ++c ) {
    const double wz = c < 100 ? 0.5 : c < 200 ? -0.5 : 0.0;
    command.angular = tool( stepper.command() ).linear().transpose() * Eigen::Vector3d( 0, 0, wz );
    stepper.step( command, stepper.command(), kDt );
    drift = std::max( drift, ( tool( stepper.command() ).translation() - start ).norm() );
    rotations.push_back( tool( stepper.command() ).linear() );
  }
  double peak = 0.0;
  for ( size_t k = 2; k < rotations.size(); ++k ) {
    const Eigen::Vector3d w1 =
        Eigen::AngleAxisd( rotations[k] * rotations[k - 1].transpose() ).angle() *
        Eigen::AngleAxisd( rotations[k] * rotations[k - 1].transpose() ).axis() / kDt;
    const Eigen::Vector3d w0 =
        Eigen::AngleAxisd( rotations[k - 1] * rotations[k - 2].transpose() ).angle() *
        Eigen::AngleAxisd( rotations[k - 1] * rotations[k - 2].transpose() ).axis() / kDt;
    peak = std::max( peak, ( w1 - w0 ).norm() / kDt );
  }
  return { drift, peak };
}

TEST_F( CycleStepperTest, TwistShapingKeepsTheToolOnItsPath )
{
  // Athena's joint acceleration limit, where the motion window binds while turning
  constexpr double kJointAccel = 5.28;
  StepperConfig config;
  config.damping_velocity = 0.001;
  config.damping_acceleration = 0.01;
  auto unshaped = makeStepper( config, true, kJointAccel );
  const auto [unshaped_accel, unshaped_deviation] = cornerRun( *unshaped, backend_ );
  const auto [unshaped_drift, unshaped_angular_accel] = turnRun( *unshaped, backend_ );

  config.twist_linear_acceleration = 1.5;
  config.twist_angular_acceleration = 4.0;
  auto shaped = makeStepper( config, true, kJointAccel );
  const auto [shaped_accel, shaped_deviation] = cornerRun( *shaped, backend_ );
  const auto [shaped_drift, shaped_angular_accel] = turnRun( *shaped, backend_ );

  EXPECT_GT( unshaped_accel, 3.0 ) << "the corner does not test the limit";
  EXPECT_LT( shaped_accel, 1.5 * 1.02 );
  // The velocity turns along a straight line, which rounds the corner by about 1 mm
  EXPECT_LT( shaped_deviation, 0.002 );

  EXPECT_GT( unshaped_drift, 0.015 ) << "the turn does not bind the window";
  EXPECT_LT( shaped_angular_accel, 4.0 * 1.02 );
  EXPECT_LT( shaped_drift, 0.006 );
}

/// Lowest manipulability and height gain of the tip pushed straight up at 0.15 m/s for 5 s
std::pair<double, double> upRun( CycleStepper &stepper, const KinematicsBackend &backend )
{
  Eigen::VectorXd q0 = Eigen::VectorXd::Zero( 7 );
  q0( 1 ) = 0.6;
  q0( 3 ) = -0.8;
  q0( 5 ) = 0.4;
  stepper.reset( q0 );
  StepCommand command;
  command.kind = StepCommand::Kind::TWIST;
  const double start = backend.forwardKinematics( q0 ).translation().z();
  double w_min = 1e9;
  Eigen::Isometry3d T;
  Eigen::MatrixXd J;
  backend.computeKinematics( q0, T, J );
  for ( int c = 0; c < 1000; ++c ) {
    command.linear = backend.forwardKinematics( stepper.command() ).rotation().transpose() *
                     Eigen::Vector3d( 0.0, 0.0, 0.15 );
    stepper.step( command, stepper.command(), kDt );
    backend.computeKinematics( stepper.command(), T, J );
    w_min = std::min( w_min, halley_ik::computeManipulability( J ) );
  }
  return { w_min, T.translation().z() - start };
}

TEST_F( CycleStepperTest, ManipulabilityFloorHoldsOffTheSingularity )
{
  StepperConfig config;
  config.damping_velocity = 0.001;
  config.damping_acceleration = 0.01;
  auto free = makeStepper( config, true );
  const auto [free_w, free_rise] = upRun( *free, backend_ );

  config.manipulability_floor = 0.03;
  auto floored = makeStepper( config, true );
  const auto [floored_w, floored_rise] = upRun( *floored, backend_ );

  EXPECT_LT( free_w, 0.015 ) << "the push does not approach the singularity";
  // The row is linear in log w, which curves near the singularity, so w dips slightly
  EXPECT_GT( floored_w, 0.9 * config.manipulability_floor );
  EXPECT_GT( floored_rise, 0.8 * free_rise ) << "the arm stalls at the floor";
}

TEST_F( CycleStepperTest, LimitRowsDoNotHoldAPairInsideTheSafetyDistance )
{
  // From a random search, a pair 2.5 to 3.2 mm inside the safety distance where pushing it out
  // raises gravity torques set to their current values, or lowers w below a floor 30 % above it
  struct Run {
    std::vector<double> q0;
    bool floor;
  };
  const std::vector<Run> runs = {
      { { -0.075733427111218887, -1.8649125716693145, -1.2755737277749959, -1.3795605862849292,
          -2.468322569848806, -0.51454634223423423, 2.4080340125316688 },
        false },
      { { -1.4162532845053004, 2.1357390032117332, 2.4358900868808515, 2.3980510467223768,
          -2.0956611819832767, -0.8920973384583788, 2.0573660761561916 },
        false },
      { { -2.2345451704124071, 1.5308968422743057, 1.9551582181448568, -2.0496216821710402,
          -1.986872682642526, 0.87729036510644631, -1.9483592368451226 },
        true },
      { { -2.2423093040456159, -0.060288155146073219, -0.79702771017166496, -2.1014764958769909,
          -1.8138453053513306, -2.2202800613524554, 1.7802791024745437 },
        true } };
  MotionLimiterConfig limits;
  limits.accel_enabled = true;
  limits.velocity_limits = ( Eigen::VectorXd( 7 ) << 1.0, 1.5, 1.5, 1.5, 2.3, 2.3, 2.3 ).finished();
  limits.acceleration_limits = Eigen::VectorXd::Constant( 7, 5.28 );
  limits.pos_lower = backend_.jointLowerLimits();
  limits.pos_upper = backend_.jointUpperLimits();
  for ( std::size_t run = 0; run < runs.size(); ++run ) {
    const Eigen::VectorXd q0 = Eigen::Map<const Eigen::VectorXd>( runs[run].q0.data(), 7 );
    StepperConfig config;
    config.collision_avoidance = true;
    config.damping_velocity = 0.001;
    config.damping_acceleration = 0.01;
    ASSERT_LT( minDistance( q0 ), config.collision_safety_distance - 2e-3 ) << "run " << run;
    if ( runs[run].floor ) {
      Eigen::Isometry3d T;
      Eigen::MatrixXd J;
      backend_.computeKinematics( q0, T, J );
      config.manipulability_floor = 1.3 * halley_ik::computeManipulability( J );
    } else {
      Eigen::VectorXd tau;
      Eigen::MatrixXd dtau;
      backend_.gravity( q0, tau, dtau );
      config.torque_limits = tau.cwiseAbs().cwiseMax( 0.5 );
    }
    CycleStepper stepper( backend_, MotionLimiter( limits ), config );
    stepper.reset( q0 );
    StepCommand command;
    command.kind = StepCommand::Kind::JOINT;
    command.joint_velocity = Eigen::VectorXd::Zero( 7 );
    bool limits_relaxed = false;
    for ( int c = 0; c < 50; ++c ) {
      limits_relaxed |= ( stepper.step( command, stepper.command(), 0.02 ).relaxed_rows &
                          StepResult::LIMIT_ROWS ) != 0;
    }
    EXPECT_TRUE( limits_relaxed ) << "run " << run << ", the limit rows do not conflict";
    const double out = minDistance( stepper.command() );
    EXPECT_GT( out, config.collision_safety_distance - 5e-4 ) << "run " << run << " ends at " << out;
  }
}

TEST_F( CycleStepperTest, ReanchorUsesTheMeasuredJacobian )
{
  Eigen::VectorXd q_measured( 7 );
  q_measured << 0.0, 0.6, 0.0, -0.8, 0.0, 0.4, 0.0;
  // Far beyond max_tracking_error and with a larger w than the measured configuration
  Eigen::VectorXd q_reset = q_measured;
  q_reset( 3 ) = -0.05;
  auto manipulability = [this]( const Eigen::VectorXd &q ) {
    Eigen::Isometry3d T;
    Eigen::MatrixXd J;
    backend_.computeKinematics( q, T, J );
    return halley_ik::computeManipulability( J );
  };
  const double w_measured = manipulability( q_measured );
  StepperConfig config;
  // Between the two, so only the measured configuration is below it
  config.manipulability_floor = 0.5 * ( w_measured + manipulability( q_reset ) );
  // The row asks for the whole gap to the floor within one step
  config.manipulability_approach_time = kDt;
  auto stepper = makeStepper( config, false );
  stepper->reset( q_reset );
  StepCommand command;
  command.kind = StepCommand::Kind::JOINT;
  command.joint_velocity = Eigen::VectorXd::Zero( 7 );
  stepper->step( command, q_measured, kDt );
  // The window allows about 30 % of the gap, the old Jacobian none
  EXPECT_GT( manipulability( stepper->command() ),
             w_measured + 0.1 * ( config.manipulability_floor - w_measured ) )
      << "the floor row used the Jacobian from before the re-anchor";
}

TEST_F( CycleStepperTest, UnreachableManipulabilityFloorIsReported )
{
  StepperConfig config;
  config.manipulability_floor = 1.0;
  auto stepper = makeStepper( config, true );
  Eigen::VectorXd q0( 7 );
  q0 << 0.0, 0.6, 0.0, -0.8, 0.0, 0.4, 0.0;
  stepper->reset( q0 );
  StepCommand command;
  command.kind = StepCommand::Kind::JOINT;
  command.joint_velocity = Eigen::VectorXd::Zero( 7 );
  const auto &r = stepper->step( command, q0, kDt );
  EXPECT_FALSE( r.fallback );
  EXPECT_EQ( r.relaxed_rows, StepResult::LIMIT_ROWS );
}

/// Runs a configuration optimization to completion from q0, measured state q_measured
const StepResult &optimizeRun( CycleStepper &stepper, const Eigen::VectorXd &q0,
                               const Eigen::VectorXd &q_measured, int &qp_cycles )
{
  stepper.reset( q0 );
  StepCommand command;
  command.kind = StepCommand::Kind::OPTIMIZE;
  qp_cycles = 0;
  const StepResult *r = &stepper.step( command, q_measured, kDt );
  for ( int c = 0; c < 500 && r->optimization != StepResult::Optimization::COMPLETE; ++c ) {
    r = &stepper.step( command, stepper.command(), kDt );
    qp_cycles += r->solved && !r->collision_pairs.empty();
  }
  return *r;
}

TEST_F( CycleStepperTest, OptimizationKeepsTheSafetyRows )
{
  StepperConfig config;
  config.lambda_squared = 1e-6;
  config.collision_avoidance = true;
  config.collision_activation_distance = 1.0;
  auto stepper = makeStepper( config, true );
  Eigen::VectorXd q0( 7 );
  q0 << 0.3, 0.9, 0.5, -1.4, 0.4, 0.2, 0.0;
  int qp_cycles = 0;
  const auto &r = optimizeRun( *stepper, q0, q0, qp_cycles );
  ASSERT_EQ( r.optimization, StepResult::Optimization::COMPLETE );
  EXPECT_GT( qp_cycles, 0 ) << "the interpolation bypassed the collision rows";
}

TEST_F( CycleStepperTest, OptimizationUsesTheConfiguredManipulabilityWeight )
{
  StepperConfig config;
  config.optimize.manipulability_weight = 0.0;
  auto stepper = makeStepper( config, true );
  Eigen::VectorXd q0( 7 );
  q0 << 0.3, 0.9, 0.5, -1.4, 0.4, 0.2, 0.0;
  stepper->reset( q0 );
  StepCommand command;
  command.kind = StepCommand::Kind::OPTIMIZE;
  const auto &r = stepper->step( command, q0, kDt );
  EXPECT_EQ( r.optimization, StepResult::Optimization::NO_IMPROVEMENT );
}

TEST_F( CycleStepperTest, OptimizationAfterReanchorKeepsTheMeasuredPose )
{
  StepperConfig config;
  config.lambda_squared = 1e-6;
  auto stepper = makeStepper( config, true );
  Eigen::VectorXd q0( 7 );
  q0 << 0.3, 0.9, 0.5, -1.4, 0.4, 0.2, 0.0;
  // The measured state is 0.3 rad away from the command, so the first cycle re-anchors
  Eigen::VectorXd measured = q0;
  measured( 0 ) += 0.3;
  int qp_cycles = 0;
  optimizeRun( *stepper, q0, measured, qp_cycles );
  const Eigen::Vector3d drift = backend_.forwardKinematics( stepper->command() ).translation() -
                                backend_.forwardKinematics( measured ).translation();
  EXPECT_LT( drift.norm(), 0.002 ) << "optimized toward the pose before the re-anchor";
}

// A ball two sliders away from a fixed sphere, so the pair is not adjacent. At slide 0 the
// spheres are 0.1 m apart.
const char *const kSpheresUrdf = R"(<robot name="spheres">
    <link name="base_link">
      <collision><geometry><sphere radius="0.05"/></geometry></collision>
    </link>
    <link name="carriage"/>
    <link name="ball">
      <collision><geometry><sphere radius="0.05"/></geometry></collision>
    </link>
    <joint name="lift" type="prismatic">
      <parent link="base_link"/><child link="carriage"/><axis xyz="0 0 1"/>
      <limit lower="-0.5" upper="0.5" effort="1" velocity="1"/>
    </joint>
    <joint name="slide" type="prismatic">
      <parent link="carriage"/><child link="ball"/><origin xyz="0.2 0 0"/><axis xyz="1 0 0"/>
      <limit lower="-0.5" upper="0.5" effort="1" velocity="1"/>
    </joint>
  </robot>)";

bool loadSpheres( KinematicsBackend &backend )
{
  return backend.loadModel( kSpheresUrdf, "base_link", "ball", { "lift", "slide" } ) &&
         backend.loadCollision( kSpheresUrdf, R"(<robot name="spheres"/>)", 8 );
}

MotionLimiterConfig spheresLimits( const KinematicsBackend &backend )
{
  MotionLimiterConfig limits;
  limits.velocity_limits = Eigen::VectorXd::Constant( 2, 1.0 );
  limits.acceleration_limits = Eigen::VectorXd::Constant( 2, 10.0 );
  limits.pos_lower = backend.jointLowerLimits();
  limits.pos_upper = backend.jointUpperLimits();
  return limits;
}

double spheresDistance( const KinematicsBackend &backend, const Eigen::VectorXd &q )
{
  std::vector<capsule_collision::CollisionPairResult> pairs;
  backend.collisionPairs( q, 1.0, pairs );
  return pairs.at( 0 ).distance;
}

TEST( SphereCollisionTest, CollisionNeedsAPairLimit )
{
  KinematicsBackend backend( rclcpp::get_logger( "test" ) );
  ASSERT_TRUE( backend.loadModel( kSpheresUrdf, "base_link", "ball", { "lift", "slide" } ) );
  EXPECT_FALSE( backend.loadCollision( kSpheresUrdf, R"(<robot name="spheres"/>)", 0 ) );
  EXPECT_FALSE( backend.hasCollision() );
}

TEST( SphereCollisionTest, CollisionRowsDoNotAllocate )
{
  KinematicsBackend backend( rclcpp::get_logger( "test" ) );
  ASSERT_TRUE( loadSpheres( backend ) );
  for ( const bool accel : { false, true } ) {
    MotionLimiterConfig limits = spheresLimits( backend );
    limits.accel_enabled = accel;
    StepperConfig config;
    config.collision_avoidance = true;
    CycleStepper stepper( backend, MotionLimiter( limits ), config );
    stepper.reset( Eigen::Vector2d( 0.0, -0.05 ) );
    StepCommand command;
    command.kind = StepCommand::Kind::JOINT;
    command.joint_velocity = Eigen::Vector2d( 0.0, -0.2 );
    const double allocations = allocationsPerCycle( stepper, command );
    std::vector<capsule_collision::CollisionPairResult> pairs;
    backend.collisionPairs( stepper.command(), 1.0, pairs );
    ASSERT_EQ( pairs.size(), 1u );
    EXPECT_LT( pairs.front().distance, config.collision_activation_distance )
        << "the pair is not active";
    EXPECT_LE( allocations, 3.0 ) << "accel " << accel;
  }
}

TEST( SphereCollisionTest, FastApproachStopsBeforeTheSafetyDistance )
{
  KinematicsBackend backend( rclcpp::get_logger( "test" ) );
  ASSERT_TRUE( loadSpheres( backend ) );
  MotionLimiterConfig limits = spheresLimits( backend );
  limits.accel_enabled = true;
  // Stopping from 1 m/s takes 0.17 m, twice the activation distance
  limits.acceleration_limits.setConstant( 3.0 );
  StepperConfig config;
  config.collision_avoidance = true;
  CycleStepper stepper( backend, MotionLimiter( limits ), config );
  stepper.reset( Eigen::Vector2d( 0.0, 0.5 ) );
  StepCommand command;
  command.kind = StepCommand::Kind::JOINT;
  command.joint_velocity = Eigen::Vector2d( 0.0, -1.0 );
  double closest = std::numeric_limits<double>::infinity();
  for ( int c = 0; c < 150; ++c ) {
    stepper.step( command, stepper.command(), kDt );
    closest = std::min( closest, spheresDistance( backend, stepper.command() ) );
  }
  EXPECT_GE( closest, config.collision_safety_distance - 1e-4 );
  EXPECT_LT( closest, config.collision_activation_distance ) << "stopped far from the sphere";
}

TEST( SphereCollisionTest, InfeasibleStepBrakesAlongThePair )
{
  KinematicsBackend backend( rclcpp::get_logger( "test" ) );
  ASSERT_TRUE( loadSpheres( backend ) );
  MotionLimiterConfig limits = spheresLimits( backend );
  limits.accel_enabled = true;
  StepperConfig config;
  CycleStepper stepper( backend, MotionLimiter( limits ), config );
  stepper.reset( Eigen::Vector2d( 0.0, 0.05 ) );
  StepCommand command;
  command.kind = StepCommand::Kind::JOINT;
  command.joint_velocity = Eigen::Vector2d( 0.0, -1.0 );
  // Blind at full speed into the activation distance
  Eigen::VectorXd anchor = stepper.command();
  while ( spheresDistance( backend, stepper.command() ) > 0.08 ) {
    anchor = stepper.command();
    stepper.step( command, anchor, kDt );
  }
  const Eigen::VectorXd velocity = ( stepper.command() - anchor ) / kDt;
  ASSERT_NEAR( velocity( 1 ), -1.0, 1e-6 );
  const Eigen::VectorXd q = stepper.command();

  // The damper allows 3 mm toward the sphere, braking still moves 9 mm
  stepper.config().collision_avoidance = true;
  const auto &r = stepper.step( command, q, kDt );
  Eigen::VectorXd lo, hi;
  MotionLimiter( limits ).computeWindow( q, velocity, kDt, lo, hi );
  const Eigen::VectorXd brake = q.cwiseMax( lo ).cwiseMin( hi );
  EXPECT_FALSE( r.fallback ) << "the retry is infeasible";
  EXPECT_EQ( r.relaxed_rows, StepResult::COLLISION_ROWS );
  EXPECT_GE( spheresDistance( backend, stepper.command() ), spheresDistance( backend, brake ) - 1e-6 );
}

/// Angle by which the tip z axis turns while the tip moves along base +y with rotation
/// about mask z free
double maskRun( CycleStepper &stepper, const KinematicsBackend &backend, const Eigen::VectorXd &q0,
                const Eigen::Matrix3d &mask_frame )
{
  stepper.reset( q0 );
  StepCommand command;
  command.kind = StepCommand::Kind::TWIST;
  command.task_mask = { true, true, true, true, true, false };
  command.mask_frame = mask_frame;
  const Eigen::Vector3d z0 = backend.forwardKinematics( q0 ).rotation().col( 2 );
  for ( int c = 0; c < 150; ++c ) {
    command.linear = backend.forwardKinematics( stepper.command() ).rotation().transpose() *
                     Eigen::Vector3d( 0.0, 0.05, 0.0 );
    stepper.step( command, stepper.command(), kDt );
  }
  const Eigen::Vector3d z = backend.forwardKinematics( stepper.command() ).rotation().col( 2 );
  return std::acos( std::clamp( z.dot( z0 ), -1.0, 1.0 ) );
}

MotionLimiter oneJointLimiter( bool accel )
{
  MotionLimiterConfig limits;
  limits.accel_enabled = accel;
  limits.velocity_limits = Eigen::VectorXd::Constant( 1, 1.5 );
  limits.acceleration_limits = Eigen::VectorXd::Constant( 1, 5.28 );
  limits.pos_lower = Eigen::VectorXd::Constant( 1, -1.0 );
  limits.pos_upper = Eigen::VectorXd::Constant( 1, 1.0 );
  return MotionLimiter( limits );
}

TEST_F( CycleStepperTest, MaskActsInTheMaskFrame )
{
  StepperConfig config;
  config.damping_velocity = 0.001;
  config.damping_acceleration = 0.01;
  auto stepper = makeStepper( config, true );
  Eigen::VectorXd q0 = Eigen::VectorXd::Zero( 7 );
  q0( 1 ) = 0.6;
  q0( 3 ) = -0.8;
  q0( 5 ) = 0.4;
  const Eigen::Matrix3d R0 = backend_.forwardKinematics( q0 ).rotation();
  // Roll about the tip axis is free, so the tip axis itself must stay put
  EXPECT_LT( maskRun( *stepper, backend_, q0, Eigen::Matrix3d::Identity() ), 0.005 );
  // Free yaw about base z turns the tilted tip axis
  EXPECT_GT( maskRun( *stepper, backend_, q0, R0.transpose() ), 0.02 );
}

TEST_F( CycleStepperTest, ShapedTwistLetsMaskedRowsGo )
{
  // Turning about the tip z axis of a tool center 0.15 m to the side, then rotation masked
  StepperConfig config;
  config.damping_velocity = 0.001;
  config.damping_acceleration = 0.01;
  config.twist_linear_acceleration = 1.5;
  config.twist_angular_acceleration = 4.0;
  auto stepper = makeStepper( config, true );
  Eigen::VectorXd q0 = Eigen::VectorXd::Zero( 7 );
  q0( 1 ) = 0.6;
  q0( 3 ) = -0.8;
  q0( 5 ) = 0.4;
  stepper->reset( q0 );
  StepCommand command;
  command.kind = StepCommand::Kind::TWIST;
  command.tool_offset.translation() = Eigen::Vector3d( 0.15, 0.0, 0.0 );
  command.angular = Eigen::Vector3d( 0.0, 0.0, 0.5 );
  for ( int c = 0; c < 60; ++c ) { stepper->step( command, stepper->command(), kDt ); }
  command.angular.setZero();
  command.task_mask = { true, true, true, false, false, false };
  const Eigen::Vector3d tip = backend_.forwardKinematics( stepper->command() ).translation();
  for ( int c = 0; c < 60; ++c ) { stepper->step( command, stepper->command(), kDt ); }
  // Only the stop of the turning arm may move the tip, a held turn rate drags it along
  EXPECT_LT( ( backend_.forwardKinematics( stepper->command() ).translation() - tip ).norm(), 0.005 );
}

TEST_F( CycleStepperTest, ZeroTwistDoesNotCreepWhileTheJointsLag )
{
  auto stepper = std::make_unique<CycleStepper>(
      backend_, MotionLimiter( test_helpers::athenaLimits( backend_ ) ),
      test_helpers::athenaStepperConfig() );
  Eigen::VectorXd q0( 7 );
  q0 << 0.0, 0.6, 0.0, -0.8, 0.0, 0.4, 0.0;
  stepper->reset( q0 );
  constexpr double dt = test_helpers::kAthenaDt;
  // First-order position lag of 40 ms
  Eigen::VectorXd measured = q0;
  StepCommand command;
  command.kind = StepCommand::Kind::TWIST;
  auto cycle = [&]() {
    measured += ( stepper->command() - measured ) * ( 1.0 - std::exp( -dt / 0.04 ) );
    stepper->step( command, measured, dt );
  };
  command.linear = Eigen::Vector3d( 0.1, 0.0, 0.05 );
  for ( int c = 0; c < 50; ++c ) { cycle(); }
  command.linear.setZero();
  // One second to stop, then 10 s at rest
  for ( int c = 0; c < 50; ++c ) { cycle(); }
  const Eigen::VectorXd rest = stepper->command();
  double drift = 0.0;
  for ( int c = 0; c < 500; ++c ) {
    cycle();
    drift = std::max( drift, ( stepper->command() - rest ).cwiseAbs().maxCoeff() );
  }
  EXPECT_LT( drift, 1e-6 );
}

TEST_F( CycleStepperTest, TwistBlockedByACollisionReversesAtOnce )
{
  // Only the collision rows block the tool
  StepperConfig config = test_helpers::athenaStepperConfig();
  config.torque_limits.resize( 0 );
  config.manipulability_floor = 0.0;
  CycleStepper stepper( backend_, MotionLimiter( test_helpers::athenaLimits( backend_ ) ), config );
  Eigen::VectorXd q0( 7 );
  q0 << 0.0, 0.6, 0.0, -0.8, 0.0, 0.4, 0.0;
  stepper.reset( q0 );
  constexpr double dt = test_helpers::kAthenaDt;
  StepCommand command;
  command.kind = StepCommand::Kind::TWIST;
  // A copy, the translation of the returned temporary dies with it
  auto tool = [&]() -> Eigen::Vector3d {
    return backend_.forwardKinematics( stepper.command() ).translation();
  };
  auto step = [&]( const Eigen::Vector3d &base_velocity ) {
    command.linear =
        backend_.forwardKinematics( stepper.command() ).rotation().transpose() * base_velocity;
    stepper.step( command, stepper.command(), dt );
  };
  // At 0.3 m/s into the arm's own body for 3 s
  const Eigen::Vector3d body( 0.0, 0.0, 0.15 );
  for ( int c = 0; c < 150; ++c ) { step( 0.3 * ( body - tool() ).normalized() ); }
  const Eigen::Vector3d away = ( tool() - body ).normalized();
  const Eigen::Vector3d blocked = tool();
  step( -0.3 * away );
  ASSERT_LT( -( tool() - blocked ).dot( away ), 0.3 * dt * 0.1 ) << "the tool is not blocked";
  ASSERT_LT( minDistance( stepper.command() ), 0.03 ) << "blocked far from a collision";

  // Away again, it has to move 1 mm back within 0.25 s
  const Eigen::Vector3d start = tool();
  int cycles = 0;
  while ( cycles < 100 && ( tool() - start ).dot( away ) < 1e-3 ) {
    step( 0.3 * away );
    ++cycles;
  }
  EXPECT_LE( cycles * dt, 0.25 );
}

TEST( MotionLimiterTest, MeasuredVelocityGlitchStaysWithinTheVelocityLimit )
{
  // A 0.3 rad encoder glitch at 500 Hz re-anchors with a finite difference of 150 rad/s
  constexpr double dt = 0.002;
  Eigen::VectorXd lo, hi;
  oneJointLimiter( true ).computeWindow( Eigen::VectorXd::Zero( 1 ),
                                         Eigen::VectorXd::Constant( 1, 150.0 ), dt, lo, hi );
  EXPECT_LE( hi( 0 ) / dt, 1.5 + 1e-9 );
  EXPECT_GE( lo( 0 ) / dt, -1.5 - 1e-9 );
}

TEST( MotionLimiterTest, JointBeyondItsLimitDoesNotJumpBack )
{
  constexpr double dt = 0.002;
  for ( bool accel : { false, true } ) {
    Eigen::VectorXd lo, hi;
    // Measured 0.05 rad above the upper limit, at rest
    oneJointLimiter( accel ).computeWindow( Eigen::VectorXd::Constant( 1, 1.05 ),
                                            Eigen::VectorXd::Zero( 1 ), dt, lo, hi );
    EXPECT_GE( hi( 0 ), 1.05 - 1e-12 ) << "accel " << accel << " snaps onto the limit";
    EXPECT_LE( hi( 0 ), 1.05 + 1e-12 ) << "accel " << accel << " moves further out";
    EXPECT_LE( lo( 0 ), hi( 0 ) );
    // Below the lower limit and still moving outward
    oneJointLimiter( accel ).computeWindow( Eigen::VectorXd::Constant( 1, -1.05 ),
                                            Eigen::VectorXd::Constant( 1, -1.0 ), dt, lo, hi );
    EXPECT_GE( lo( 0 ), -1.05 - 1e-12 ) << "accel " << accel << " moves further out";
    EXPECT_LE( lo( 0 ), hi( 0 ) );
  }
}

TEST( FlatContactTest, PlateDoesNotRockOnAFlatContact )
{
  // A plate on a slider and a tilt joint, pressed face down onto a fixed box. Starting
  // tilted, it levels out on the contact.
  const std::string urdf = R"(<robot name="flat">
    <link name="base_link">
      <collision><geometry><box size="0.4 0.4 0.1"/></geometry></collision>
    </link>
    <link name="slider"/>
    <link name="plate">
      <collision><origin xyz="0 0 -0.06"/><geometry><box size="0.2 0.2 0.02"/></geometry></collision>
    </link>
    <joint name="lift" type="prismatic">
      <parent link="base_link"/><child link="slider"/><origin xyz="0 0 0.2"/><axis xyz="0 0 1"/>
      <limit lower="-0.5" upper="0.5" effort="1" velocity="1"/>
    </joint>
    <joint name="tilt" type="revolute">
      <parent link="slider"/><child link="plate"/><axis xyz="1 0 0"/>
      <limit lower="-1" upper="1" effort="1" velocity="1"/>
    </joint>
  </robot>)";
  KinematicsBackend backend( rclcpp::get_logger( "test" ) );
  ASSERT_TRUE( backend.loadModel( urdf, "base_link", "plate", { "lift", "tilt" } ) );
  ASSERT_TRUE( backend.loadCollision( urdf, R"(<robot name="flat"/>)", 8 ) );

  MotionLimiterConfig limits;
  limits.velocity_limits = Eigen::VectorXd::Constant( 2, 1.0 );
  limits.acceleration_limits = Eigen::VectorXd::Constant( 2, 10.0 );
  limits.pos_lower = backend.jointLowerLimits();
  limits.pos_upper = backend.jointUpperLimits();
  StepperConfig config;
  config.collision_avoidance = true;
  CycleStepper stepper( backend, MotionLimiter( limits ), config );
  stepper.reset( Eigen::Vector2d( 0.0, 0.05 ) );

  StepCommand command;
  command.kind = StepCommand::Kind::JOINT;
  command.joint_velocity = Eigen::Vector2d( -0.2, 0.0 );
  std::vector<Eigen::VectorXd> qs;
  for ( int c = 0; c < 600; ++c ) {
    stepper.step( command, stepper.command(), kDt );
    qs.push_back( stepper.command() );
  }
  // Resting on the contact after levelling out, the plate should not rock between corners
  double tilt_travel = 0.0;
  for ( size_t k = 400; k < qs.size(); ++k ) {
    tilt_travel += std::abs( qs[k]( 1 ) - qs[k - 1]( 1 ) );
  }
  EXPECT_NEAR( qs.back()( 0 ), -0.06, 1e-3 ) << "the plate does not rest at the safety distance";
  EXPECT_LT( tilt_travel, 1e-4 );
}

// With acceleration limits the arm cannot stop in one cycle, the dampers have to slow it early
INSTANTIATE_TEST_SUITE_P( AccelLimits, CollisionTest, ::testing::Values( false, true ) );
INSTANTIATE_TEST_SUITE_P( AccelLimits, TorqueTest, ::testing::Values( false, true ) );
