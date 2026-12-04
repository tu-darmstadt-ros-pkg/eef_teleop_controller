// Pinocchio fwd header must come first
#include <pinocchio/fwd.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <deque>
#include <limits>
#include <random>
#include <vector>

#include "eef_teleop_controller/cycle_stepper.hpp"
#include "eef_teleop_controller/kinematics_backend.hpp"

#include "athena_config.hpp"

// CycleStepper on athena_arm with the settings of config/athena.yaml in closed loop with a
// plant that lags, overshoots its calibration and measures late and noisily

using eef_teleop_controller::CycleStepper;
using eef_teleop_controller::KinematicsBackend;
using eef_teleop_controller::MotionLimiter;
using eef_teleop_controller::StepCommand;
using eef_teleop_controller::StepResult;

namespace
{

constexpr double kTau = 0.04;
constexpr double kOffset = 0.005;
constexpr double kNoise = 2e-4;
constexpr int kMaxDelay = 2;
constexpr double kDropRate = 0.05;
constexpr double kSubstep = 0.001;

// The linear brake rows miss the curvature of the distance along the brake path, upgrade is a
// curvature term
constexpr double kBrakeCurvatureAllowance = 0.002;
// The STOP brake has no QP, so its faster joints may carry the static torque past the limit
// the torque rows held, upgrade is brake-aware torque rows
constexpr double kStopTorqueAllowance = 1.02;
// Slack retries that hit their iteration cap per cycle
constexpr double kMaxFallbackRate = 1e-4;

/// Joint position loop of the hardware, it tracks the command in encoder coordinates
struct Plant {
  Eigen::VectorXd encoder; ///< true position plus the calibration offset
  Eigen::VectorXd offset;
  Eigen::VectorXd velocity_cap;

  void advance( const Eigen::VectorXd &command, double dt )
  {
    for ( double t = 0.0; t < dt; t += kSubstep ) {
      const double h = std::min( kSubstep, dt - t );
      encoder +=
          ( ( command - encoder ) / kTau ).cwiseMax( -velocity_cap ).cwiseMin( velocity_cap ) * h;
    }
  }
  Eigen::VectorXd truePosition() const { return encoder - offset; }
};

struct Worst {
  double command_distance = std::numeric_limits<double>::infinity();
  double plant_distance = std::numeric_limits<double>::infinity();
  double torque_ratio = 0.0;
  /// Cycles where the QP ran without relaxing a row and the torque still rose past the limit
  int torque_rises = 0;
  int fallbacks = 0;
  int cycles = 0;
};

double minDistance( const KinematicsBackend &backend, const Eigen::VectorXd &q )
{
  thread_local std::vector<capsule_collision::CollisionPairResult> pairs;
  backend.collisionPairs( q, 1.0, pairs );
  double d = std::numeric_limits<double>::infinity();
  for ( const auto &pair : pairs ) { d = std::min( d, pair.distance ); }
  return d;
}

Worst run( const KinematicsBackend &backend, const eef_teleop_controller::MotionLimiterConfig &limits,
           const eef_teleop_controller::StepperConfig &config, unsigned seed, int cycles )
{
  constexpr double dt_nominal = test_helpers::kAthenaDt;
  std::mt19937 rng( seed );
  std::uniform_real_distribution<double> unit( -1.0, 1.0 );
  std::uniform_real_distribution<double> jitter( 0.5, 2.0 );
  std::uniform_int_distribution<int> delay( 0, kMaxDelay );
  std::normal_distribution<double> noise( 0.0, kNoise );
  auto chance = [&]( double p ) {
    return std::uniform_real_distribution<double>( 0.0, 1.0 )( rng ) < p;
  };

  CycleStepper stepper( backend, MotionLimiter( limits ), config );
  Eigen::VectorXd q0( 7 );
  q0 << 0.0, 0.6, 0.0, -0.8, 0.0, 0.4, 0.0;
  Plant plant;
  plant.offset = Eigen::VectorXd::NullaryExpr( 7, [&]() { return kOffset * unit( rng ); } );
  plant.encoder = q0 + plant.offset;
  plant.velocity_cap = limits.velocity_limits;
  stepper.reset( q0 + plant.offset );

  std::deque<Eigen::VectorXd> readings( kMaxDelay + 1, plant.encoder );
  Eigen::VectorXd measured = plant.encoder;
  Eigen::VectorXd tau;
  Eigen::MatrixXd dtau;

  StepCommand command;
  command.joint_velocity = Eigen::VectorXd::Zero( 7 );
  int segment_left = 0;
  double previous_ratio = 0.0;
  Worst worst;
  for ( int c = 0; c < cycles; ++c ) {
    const double dt = dt_nominal * jitter( rng );
    plant.advance( stepper.command(), dt );

    readings.pop_front();
    readings.push_back( plant.encoder +
                        Eigen::VectorXd::NullaryExpr( 7, [&]() { return noise( rng ); } ) );
    if ( !chance( kDropRate ) ) {
      measured = readings[static_cast<std::size_t>( kMaxDelay - delay( rng ) )];
    }

    const double command_distance = minDistance( backend, stepper.command() );
    const bool moving = command.kind != StepCommand::Kind::STOP;
    if ( moving && command_distance < config.collision_activation_distance && chance( 0.1 ) ) {
      // Abrupt idle at speed next to a pair
      command.kind = StepCommand::Kind::STOP;
      segment_left = 10 + static_cast<int>( 20 * chance( 0.5 ) );
    } else if ( --segment_left <= 0 ) {
      segment_left = 10 + static_cast<int>( 40 * std::abs( unit( rng ) ) );
      const double pick = std::abs( unit( rng ) );
      if ( pick < 0.5 ) {
        // Teleop toward the arm's own body at up to 0.5 m/s, with a random turn
        const Eigen::Isometry3d tip = backend.forwardKinematics( stepper.command() );
        const Eigen::Vector3d body( 0.0, 0.0, 0.15 + 0.2 * std::abs( unit( rng ) ) );
        const Eigen::Vector3d toward = ( body - tip.translation() ).normalized();
        command.kind = StepCommand::Kind::TWIST;
        command.linear = tip.rotation().transpose() * ( 0.5 * toward );
        command.angular = Eigen::Vector3d( unit( rng ), unit( rng ), unit( rng ) );
      } else if ( pick < 0.85 ) {
        // Every joint at its velocity limit in a random direction
        command.kind = StepCommand::Kind::JOINT;
        for ( int i = 0; i < 7; ++i ) {
          command.joint_velocity( i ) =
              ( unit( rng ) < 0.0 ? -1.0 : 1.0 ) * limits.velocity_limits( i );
        }
      } else {
        command.kind = StepCommand::Kind::STOP;
      }
    }

    const StepResult &r = stepper.step( command, measured, dt );
    worst.fallbacks += r.fallback;
    worst.command_distance =
        std::min( worst.command_distance, minDistance( backend, stepper.command() ) );
    worst.plant_distance =
        std::min( worst.plant_distance, minDistance( backend, plant.truePosition() ) );
    backend.gravity( stepper.command(), tau, dtau );
    const double ratio = tau.cwiseQuotient( config.torque_limits ).cwiseAbs().maxCoeff();
    worst.torque_rises += r.solved && !r.fallback && r.relaxed_rows == 0 &&
                          ratio > std::max( 1.0 + 1e-3, previous_ratio );
    previous_ratio = ratio;
    worst.torque_ratio = std::max( worst.torque_ratio, ratio );
    ++worst.cycles;
  }
  return worst;
}

class StepperFuzzTest : public ::testing::Test
{
protected:
  void SetUp() override { ASSERT_TRUE( test_helpers::loadAthenaArm( backend_ ) ); }

  KinematicsBackend backend_{ rclcpp::get_logger( "fuzz" ) };
};

TEST_F( StepperFuzzTest, RealisticPlantKeepsTheSafetyRows )
{
  const auto limits = test_helpers::athenaLimits( backend_ );
  const auto config = test_helpers::athenaStepperConfig();
  int fallbacks = 0;
  int cycles = 0;
  for ( unsigned seed = 1; seed <= 40; ++seed ) {
    const Worst worst = run( backend_, limits, config, seed, 4500 );
    // Fallback cycles included
    EXPECT_GE( worst.command_distance, config.collision_safety_distance - kBrakeCurvatureAllowance )
        << "seed " << seed;
    EXPECT_GT( worst.plant_distance, 0.0 ) << "seed " << seed;
    EXPECT_EQ( worst.torque_rises, 0 ) << "seed " << seed;
    EXPECT_LE( worst.torque_ratio, kStopTorqueAllowance ) << "seed " << seed;
    fallbacks += worst.fallbacks;
    cycles += worst.cycles;
    std::printf( "seed %u: command %.5f m, plant %.5f m, torque %.5f, fallbacks %d\n", seed,
                 worst.command_distance, worst.plant_distance, worst.torque_ratio, worst.fallbacks );
  }
  EXPECT_LE( fallbacks, kMaxFallbackRate * cycles );
}

} // namespace
