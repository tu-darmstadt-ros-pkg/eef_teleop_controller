// Pinocchio fwd header must come first
#include <pinocchio/fwd.hpp>

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <random>
#include <string>
#include <vector>

#include "eef_teleop_controller/cycle_stepper.hpp"
#include "eef_teleop_controller/kinematics_backend.hpp"

#include "athena_config.hpp"

// Times CycleStepper on athena_arm with the settings of config/athena.yaml under random
// teleop twists and joint jogs. athena_arm ends at arm_end_link, it has no grasp tip frame.
// Usage: benchmark_cycle [cycles] [seed]

using eef_teleop_controller::CycleStepper;
using eef_teleop_controller::KinematicsBackend;
using eef_teleop_controller::MotionLimiter;
using eef_teleop_controller::MotionLimiterConfig;
using eef_teleop_controller::StepCommand;
using eef_teleop_controller::StepperConfig;
using eef_teleop_controller::StepResult;

namespace
{

constexpr double kDt = test_helpers::kAthenaDt;
constexpr int kHoldCycles = 25; // a new random command every 0.5 s
constexpr int kWarmupCycles = 200;

struct Timing {
  std::vector<double> samples;

  void print( const char *name )
  {
    double sum = 0.0;
    for ( double t : samples ) { sum += t; }
    std::sort( samples.begin(), samples.end() );
    const double p99 = samples[static_cast<std::size_t>( 0.99 * ( samples.size() - 1 ) )];
    std::printf( "  %-10s %8.1f %8.1f %8.1f\n", name, sum / samples.size(), p99, samples.back() );
  }
};

void run( const KinematicsBackend &backend, bool jog, bool collision, int cycles, unsigned seed )
{
  const MotionLimiterConfig limits = test_helpers::athenaLimits( backend );
  StepperConfig config = test_helpers::athenaStepperConfig();
  config.collision_avoidance = collision;

  CycleStepper stepper( backend, MotionLimiter( limits ), config );
  Eigen::VectorXd q0( 7 );
  q0 << 0.0, 0.6, 0.0, -0.8, 0.0, 0.4, 0.0;
  stepper.reset( q0 );

  std::mt19937 rng( seed );
  std::uniform_real_distribution<double> unit( -1.0, 1.0 );
  StepCommand command;
  command.kind = jog ? StepCommand::Kind::JOINT : StepCommand::Kind::TWIST;
  command.joint_velocity = Eigen::VectorXd::Zero( 7 );

  Timing step, task, coll, torque, qp;
  int fallbacks = 0, relaxed = 0;
  double min_distance = std::numeric_limits<double>::infinity();
  double torque_ratio = 0.0;
  Eigen::VectorXd tau;
  Eigen::MatrixXd dtau;
  for ( int c = 0; c < kWarmupCycles + cycles; ++c ) {
    if ( c % kHoldCycles == 0 ) {
      for ( int i = 0; i < 3; ++i ) {
        command.linear( i ) = 0.15 * unit( rng );
        command.angular( i ) = 0.5 * unit( rng );
      }
      for ( int i = 0; i < 7; ++i ) {
        command.joint_velocity( i ) = 0.5 * limits.velocity_limits( i ) * unit( rng );
      }
    }
    const StepResult &r = stepper.step( command, stepper.command(), kDt );
    if ( c < kWarmupCycles ) {
      continue;
    }
    step.samples.push_back( r.step_time_us );
    task.samples.push_back( r.task_us );
    coll.samples.push_back( r.collision_us );
    torque.samples.push_back( r.torque_us );
    qp.samples.push_back( r.qp_us );
    fallbacks += r.fallback;
    relaxed += r.relaxed_rows != 0;
    min_distance = std::min( min_distance, r.min_collision_distance );
    backend.gravity( stepper.command(), tau, dtau );
    torque_ratio =
        std::max( torque_ratio, tau.cwiseQuotient( config.torque_limits ).cwiseAbs().maxCoeff() );
  }

  std::printf( "%s, collision %s, %d cycles, seed %u\n", jog ? "jog" : "teleop",
               collision ? "on" : "off", cycles, seed );
  std::printf( "  %-10s %8s %8s %8s\n", "phase us", "mean", "p99", "max" );
  step.print( "step" );
  task.print( "task" );
  coll.print( "collision" );
  torque.print( "torque" );
  qp.print( "qp" );
  std::printf( "  fallbacks %d, relaxed %d, min collision distance %.6f m, peak torque/limit "
               "%.6f\n",
               fallbacks, relaxed, min_distance, torque_ratio );
  std::printf( "  final q" );
  for ( int i = 0; i < 7; ++i ) { std::printf( " %.9f", stepper.command()( i ) ); }
  std::printf( "\n\n" );
  // Two linked octomap versions may abort at exit and lose buffered output
  std::fflush( stdout );
}

} // namespace

int main( int argc, char **argv )
{
  const int cycles = argc > 1 ? std::atoi( argv[1] ) : 30000;
  const unsigned seed = argc > 2 ? static_cast<unsigned>( std::atoi( argv[2] ) ) : 1u;
  KinematicsBackend backend( rclcpp::get_logger( "benchmark" ) );
  if ( !test_helpers::loadAthenaArm( backend ) ) {
    return 1;
  }
  for ( const bool jog : { false, true } ) {
    for ( const bool collision : { true, false } ) { run( backend, jog, collision, cycles, seed ); }
  }
  return 0;
}
