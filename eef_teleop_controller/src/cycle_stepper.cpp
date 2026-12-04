// Copyright 2026
#include "eef_teleop_controller/cycle_stepper.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>

#include <proxsuite/proxqp/dense/dense.hpp>

#include "halley_ik/core/manipulability.hpp"
#include "halley_ik/core/twist_error.hpp"

namespace eef_teleop_controller
{

namespace
{

using Clock = std::chrono::steady_clock;

double microsecondsSince( Clock::time_point start )
{
  return std::chrono::duration<double, std::micro>( Clock::now() - start ).count();
}

constexpr double kInf = 1e30;

// Slack weights of the infeasible retry, so 1 mm of collision weighs like 1 % of a torque limit
// and like 0.1 of log w, and all of them more than the task
constexpr double kCollisionSlackWeight = 1e7;
constexpr double kTorqueSlackWeight = 1e5;
constexpr double kManipulabilitySlackWeight = 1e3;
// Slack worth reporting, 0.1 mm on a collision row
constexpr double kRelaxTolerance = 1e-4;

// Twist goal step per cycle, far beyond any arm. A turn beyond pi would turn the other way,
// a huge travel overflows the QP.
constexpr double kMaxTurnPerCycle = 0.5;
constexpr double kMaxTravelPerCycle = 0.5;

// Joint step per cycle the QP tolerance leaves at rest, the Athena arm crept 7e-6 rad per cycle
constexpr double kRestStep = 1e-5;

// Seconds of joint travel the optimization window allows per FK call, 100 calls give 0.2 s
constexpr double kOptimizeTimePerFkCall = 0.002;

bool hasBias( const StepCommand &command, int dof )
{
  return command.nullspace_velocity.size() == dof &&
         command.nullspace_velocity.cwiseAbs().maxCoeff() > 0.0;
}

} // namespace

Eigen::Isometry3d twistStep( const Eigen::Vector3d &linear, const Eigen::Vector3d &angular, double dt )
{
  Eigen::Isometry3d delta = Eigen::Isometry3d::Identity();
  const Eigen::Vector3d rotation = dt * angular;
  if ( rotation.norm() > 1e-12 ) {
    delta.linear() = Eigen::AngleAxisd( rotation.norm(), rotation.normalized() ).matrix();
  }
  delta.translation() = dt * linear;
  return delta;
}

/// One-step QP over the joint step d from the seed
struct CycleStepper::Qp {
  using QP = proxsuite::proxqp::dense::QP<double>;

  /// ProxQP problems with room for `rows` rows. The equilibration and the solve cost grows
  /// with the rows even when they are unbounded, so a cycle uses the smallest that fits.
  struct Solver {
    Solver( int n, int rows )
        : rows( rows ), qp( n, 0, rows, true ), slack_qp( 2 * n + 3, 0, rows, true )
    {
    }
    int rows;
    QP qp;
    QP slack_qp;
  };

  /// Rows are collision rows, brake rows, then up to n torque rows, then a manipulability row
  Qp( int n, int max_rows )
      : H( n, n ), g( n ), C( max_rows, n ), l( max_rows ), u( max_rows ),
        H_slack( RowMatrix::Zero( 2 * n + 3, 2 * n + 3 ) ),
        g_slack( Eigen::VectorXd::Zero( 2 * n + 3 ) ),
        C_slack( RowMatrix::Zero( max_rows, 2 * n + 3 ) ),
        box_lo_slack( Eigen::VectorXd::Constant( 2 * n + 3, -kInf ) ),
        box_hi_slack( Eigen::VectorXd::Constant( 2 * n + 3, kInf ) )
  {
    H_slack.diagonal()( n ) = kCollisionSlackWeight;
    H_slack.diagonal()( n + 1 ) = kCollisionSlackWeight;
    H_slack.diagonal().segment( n + 2, n ).setConstant( kTorqueSlackWeight );
    H_slack.diagonal()( 2 * n + 2 ) = kManipulabilitySlackWeight;

    // init() here allocates the workspaces, so the control loop only updates them
    H.setIdentity();
    g.setZero();
    C.setZero();
    l.setConstant( -kInf );
    u.setConstant( kInf );
    const Eigen::VectorXd box = Eigen::VectorXd::Ones( n );
    H_slack.topLeftCorner( n, n ).setIdentity();
    box_lo_slack.head( n ) = -box;
    box_hi_slack.head( n ) = box;
    // Room for the torque and manipulability rows, doubled up to max_rows for collision rows
    std::vector<int> capacities;
    for ( int rows = std::min( n + 1, max_rows );; rows = std::min( 2 * rows, max_rows ) ) {
      capacities.push_back( rows );
      if ( rows == max_rows ) {
        break;
      }
    }
    solvers.reserve( capacities.size() );
    for ( const int rows : capacities ) {
      Solver &s = solvers.emplace_back( n, rows );
      for ( QP *p : { &s.qp, &s.slack_qp } ) {
        p->settings.eps_abs = 1e-6;
        // Solved ones take up to 38 outer iterations. The largest qp_us over 16 fuzz variants
        // on athena_arm with max_pairs 32 was 1.06 ms, retries included.
        // An infeasible problem runs to this cap before the retry. Upgrade path: ProxQP's
        // primal infeasibility detection or a lower cap for the main QP.
        p->settings.max_iter = 50;
        p->settings.max_iter_in = 5;
        p->settings.verbose = false;
        p->settings.initial_guess = proxsuite::proxqp::InitialGuessStatus::NO_INITIAL_GUESS;
      }
      // The slack weights scale the multipliers, so an absolute dual tolerance of 1e-6 alone
      // is not reached within max_iter
      s.slack_qp.settings.eps_rel = 1e-8;
      // With the brake rows the retry is common, at 50 iterations many fuzz cycles braked
      s.slack_qp.settings.max_iter = 150;
      s.qp.init( H, g, std::nullopt, std::nullopt, C.topRows( rows ), l.head( rows ),
                 u.head( rows ), -box, box, true );
      s.slack_qp.init( H_slack, g_slack, std::nullopt, std::nullopt, C_slack.topRows( rows ),
                       l.head( rows ), u.head( rows ), box_lo_slack, box_hi_slack, true );
    }
  }

  /// Leaves the solver's rows after `rows` unbounded
  bool solve( const Eigen::VectorXd &box_lo, const Eigen::VectorXd &box_hi, int rows,
              Eigen::VectorXd &x )
  {
    solver = &*std::find_if( solvers.begin(), solvers.end(),
                             [rows]( const Solver &s ) { return s.rows >= rows; } );
    const int size = solver->rows;
    C.middleRows( rows, size - rows ).setZero();
    l.segment( rows, size - rows ).setConstant( -kInf );
    u.segment( rows, size - rows ).setConstant( kInf );
    QP &qp = solver->qp;
    // update() reuses the workspace, init() would rebuild it every cycle
    qp.update( H, g, std::nullopt, std::nullopt, C.topRows( size ), l.head( size ), u.head( size ),
               box_lo, box_hi, true );
    qp.solve();
    if ( qp.results.info.status != proxsuite::proxqp::QPSolverOutput::PROXQP_SOLVED ) {
      return false;
    }
    x = qp.results.x;
    return x.allFinite();
  }

  /// Retry of an infeasible solve with penalized slack inside the hard box. The collision rows
  /// share one slack, their worst violation, so the problem size does not grow with the pairs.
  /// The brake rows share another, so a stopping distance the window cannot keep does not
  /// free the distance rows. Each torque row and the manipulability row have their own.
  bool solveSlack( const Eigen::VectorXd &box_lo, const Eigen::VectorXd &box_hi, int rows,
                   int collision_rows, int brake_rows, int torque_rows, Eigen::VectorXd &x )
  {
    const int n = static_cast<int>( H.rows() );
    const int size = solver->rows;
    H_slack.topLeftCorner( n, n ) = H;
    g_slack.head( n ) = g;
    // solve() left C, l and u of the solver's rows after `rows` empty
    C_slack.topLeftCorner( size, n ) = C.topRows( size );
    C_slack.topRightCorner( size, C_slack.cols() - n ).setZero();
    C_slack.col( n ).head( collision_rows ).setOnes();
    C_slack.col( n + 1 ).segment( collision_rows, brake_rows ).setOnes();
    const int limit_rows = collision_rows + brake_rows;
    for ( int r = limit_rows; r < limit_rows + torque_rows; ++r ) {
      C_slack( r, n + 2 + r - limit_rows ) = 1.0;
    }
    if ( rows > limit_rows + torque_rows ) {
      C_slack( rows - 1, 2 * n + 2 ) = 1.0;
    }
    box_lo_slack.head( n ) = box_lo;
    box_hi_slack.head( n ) = box_hi;
    QP &slack_qp = solver->slack_qp;
    slack_qp.update( H_slack, g_slack, std::nullopt, std::nullopt, C_slack.topRows( size ),
                     l.head( size ), u.head( size ), box_lo_slack, box_hi_slack, true );
    slack_qp.solve();
    if ( slack_qp.results.info.status != proxsuite::proxqp::QPSolverOutput::PROXQP_SOLVED ) {
      return false;
    }
    x = slack_qp.results.x.head( n );
    return x.allFinite();
  }

  std::vector<Solver> solvers;
  /// The solver of the last solve()
  Solver *solver = nullptr;
  // Row-major like ProxSuite's MatRef, a column-major matrix would be copied every call
  using RowMatrix = Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>;
  RowMatrix H;
  Eigen::VectorXd g;
  RowMatrix C;
  Eigen::VectorXd l;
  Eigen::VectorXd u;
  /// The problem over [d; collision slack; brake slack; torque slacks; manipulability slack]
  RowMatrix H_slack;
  Eigen::VectorXd g_slack;
  RowMatrix C_slack;
  Eigen::VectorXd box_lo_slack, box_hi_slack;
};

CycleStepper::CycleStepper( const KinematicsBackend &backend, MotionLimiter limiter,
                            StepperConfig config )
    : backend_( backend ), limiter_( std::move( limiter ) ), cfg_( std::move( config ) ),
      dof_( backend.dof() )
{
  q_cmd_ = Eigen::VectorXd::Zero( dof_ );
  v_cmd_ = Eigen::VectorXd::Zero( dof_ );
  anchor_ = Eigen::VectorXd::Zero( dof_ );
  lo_ = Eigen::VectorXd::Zero( dof_ );
  hi_ = Eigen::VectorXd::Zero( dof_ );
  q_next_ = Eigen::VectorXd::Zero( dof_ );
  J_ = Eigen::MatrixXd::Zero( 6, dof_ );
  // Three rows per collision pair, one torque row per joint and one manipulability row
  const int collision_rows =
      backend.hasCollision() ? 3 * static_cast<int>( backend.maxCollisionPairs() ) : 0;
  qp_ = std::make_unique<Qp>( dof_, collision_rows + dof_ + 1 );

  const std::size_t max_pairs = backend.hasCollision() ? backend.maxCollisionPairs() : 0;
  pair_memory_.reserve( max_pairs );
  next_pair_memory_.reserve( max_pairs );
  result_.collision_pairs.reserve( max_pairs );
  for ( Eigen::VectorXd *v : { &seed_, &step_offset_, &d_, &box_lo_, &box_hi_, &scratch_, &tau_,
                               &torque_offset_, &joint_speed_, &jog_velocity_, &bias_velocity_ } ) {
    *v = Eigen::VectorXd::Zero( dof_ );
  }
  dtau_ = Eigen::MatrixXd::Zero( dof_, dof_ );
  N_ = Eigen::MatrixXd::Zero( dof_, dof_ );
  JJt_inv_J_ = Eigen::MatrixXd::Zero( 6, dof_ );
  J_anchor_ = Eigen::MatrixXd::Zero( 6, dof_ );
  J6_ = Eigen::Matrix<double, 6, Eigen::Dynamic>::Zero( 6, dof_ );
  manip_grad_ = Eigen::VectorXd::Zero( dof_ );
  brake_row_ = capsule_collision::ChainRow::Zero( dof_ );
  brake_rows_ = Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>::Zero(
      static_cast<int>( max_pairs ), dof_ );
  brake_lower_ = Eigen::VectorXd::Zero( static_cast<int>( max_pairs ) );
  q_optimize_target_ = Eigen::VectorXd::Zero( dof_ );
  optimize_jog_.joint_velocity = Eigen::VectorXd::Zero( dof_ );
  reset( q_cmd_ );
}

CycleStepper::~CycleStepper() = default;

void CycleStepper::reset( const Eigen::VectorXd &q )
{
  q_cmd_ = q;
  v_cmd_.setZero();
  backend_.computeKinematics( q, ee_goal_, J_anchor_ );
  optimizing_ = false;
  optimize_done_ = false;
  pair_memory_.clear();
  shaped_valid_ = false;
}

const StepResult &CycleStepper::step( const StepCommand &command, const Eigen::VectorXd &q_measured,
                                      double dt )
{
  const auto start = Clock::now();
  // A fresh result that keeps the capacity of its buffers
  StepResult &result = result_;
  auto pairs = std::move( result.collision_pairs );
  result = StepResult{};
  pairs.clear();
  result.collision_pairs = std::move( pairs );

  // Position-controlled joints lag the command. Beyond the tolerance the command is stale.
  if ( ( q_cmd_ - q_measured ).cwiseAbs().maxCoeff() > cfg_.max_tracking_error ) {
    q_cmd_ = q_measured;
    // At rest, a velocity from delayed or dropped readings is no state the brake rows checked
    v_cmd_.setZero();
    backend_.computeKinematics( q_measured, ee_goal_, J_anchor_ );
    shaped_valid_ = false;
  }
  anchor_ = q_cmd_;
  const Eigen::Isometry3d T_anchor = ee_goal_;
  limiter_.computeWindow( anchor_, v_cmd_, dt, lo_, hi_ );

  // Zero velocity clamped into the window: hold at rest, maximal braking in motion
  q_next_ = anchor_.cwiseMax( lo_ ).cwiseMin( hi_ );

  const bool has_bias = hasBias( command, dof_ );

  if ( command.kind != StepCommand::Kind::TWIST ) {
    shaped_valid_ = false;
  }
  if ( command.kind == StepCommand::Kind::OPTIMIZE ) {
    optimize( dt, result );
  } else {
    optimize_done_ = false;
    if ( optimizing_ ) {
      optimizing_ = false;
      result.optimization = StepResult::Optimization::CANCELLED;
    }
    if ( command.kind == StepCommand::Kind::JOINT ) {
      solveQpStep( command, nullptr, dt, result );
    } else if ( command.kind != StepCommand::Kind::STOP || has_bias ) {
      Eigen::Isometry3d goal = command.pose;
      bool stop = false;
      if ( command.kind == StepCommand::Kind::STOP ) {
        // Nullspace motion alone keeps the tip where it is
        goal = T_anchor;
      } else if ( command.kind == StepCommand::Kind::TWIST ) {
        Eigen::Vector3d linear = command.linear;
        Eigen::Vector3d angular = command.angular;
        // Uniformly, so the twist keeps its direction
        const double scale =
            std::min( { 1.0, kMaxTravelPerCycle / ( dt * linear.cwiseAbs().maxCoeff() ),
                        kMaxTurnPerCycle / ( dt * angular.cwiseAbs().maxCoeff() ) } );
        linear *= scale;
        angular *= scale;
        if ( cfg_.twist_linear_acceleration > 0.0 || cfg_.twist_angular_acceleration > 0.0 ) {
          shapeTwist( command, T_anchor, dt, linear, angular );
        }
        // At rest a QP toward the anchor creeps within its tolerance, a STOP holds exactly
        stop = linear.isZero( 0.0 ) && angular.isZero( 0.0 ) && !has_bias &&
               v_cmd_.cwiseAbs().maxCoeff() * dt < kRestStep;
        // The twist acts on the tool center, the goal is the tip
        goal = T_anchor * command.tool_offset * twistStep( linear, angular, dt ) *
               command.tool_offset.inverse();
      }
      if ( !stop ) {
        ee_goal_ = goal;
        solveQpStep( command, &goal, dt, result );
      }
    }
  }

  if ( cfg_.smoothing_factor > 0.0 && !limiter_.config().accel_enabled ) {
    q_next_ = cfg_.smoothing_factor * anchor_ + ( 1.0 - cfg_.smoothing_factor ) * q_next_;
  }

  // The kinematics of the command are those of the next anchor
  Eigen::Isometry3d T;
  backend_.computeKinematics( q_next_, T, J_anchor_ );
  result.manipulability = halley_ik::computeManipulability( J_anchor_ );
  result.goal_error_norm = halley_ik::computeTwistError( ee_goal_, T ).norm();
  ee_goal_ = T;

  v_cmd_ = ( q_next_ - anchor_ ) / dt;
  q_cmd_ = q_next_;
  if ( result.collision_pairs.empty() ) {
    pair_memory_.clear();
  }
  result.step_time_us = microsecondsSince( start );
  return result;
}

void CycleStepper::solveQpStep( const StepCommand &command, const Eigen::Isometry3d *goal,
                                double dt, StepResult &result )
{
  const auto start = Clock::now();
  seed_ = ( anchor_ + v_cmd_ * dt ).cwiseMax( lo_ ).cwiseMin( hi_ );
  const Eigen::VectorXd &seed = seed_;
  Qp &qp = *qp_;
  qp.H.setIdentity();
  qp.H *= cfg_.lambda_squared;
  qp.g.setZero();

  Eigen::Isometry3d T;
  backend_.computeKinematics( seed, T, J_ );
  Eigen::Vector<double, 6> e = Eigen::Vector<double, 6>::Zero();
  if ( goal ) {
    e = halley_ik::computeTwistError( *goal, T );
    if ( std::find( command.task_mask.begin(), command.task_mask.end(), false ) !=
         command.task_mask.end() ) {
      // Express the task in the mask axes, a rotation keeps the unmasked rows' cost
      const Eigen::Matrix3d Rt = ( T.rotation() * command.mask_frame ).transpose();
      for ( Eigen::Index c = 0; c < J_.cols(); ++c ) {
        const Eigen::Vector3d linear = Rt * J_.col( c ).head<3>();
        const Eigen::Vector3d angular = Rt * J_.col( c ).tail<3>();
        J_.col( c ).head<3>() = linear;
        J_.col( c ).tail<3>() = angular;
      }
      e.head<3>() = ( Rt * e.head<3>() ).eval();
      e.tail<3>() = ( Rt * e.tail<3>() ).eval();
      for ( int r = 0; r < 6; ++r ) {
        if ( !command.task_mask[r] ) {
          J_.row( r ).setZero();
          e( r ) = 0.0;
        }
      }
    }
    qp.H.noalias() += J_.transpose() * J_;
    qp.g.noalias() -= J_.transpose() * e;
  } else {
    // A JOINT command follows its joint velocity without a task
    qp.H.diagonal().array() += 1.0;
    boundToVelocityLimits( command.joint_velocity, jog_velocity_ );
    qp.g += seed - ( anchor_ + dt * jog_velocity_ );
  }

  const double w_v = cfg_.damping_velocity;
  const double w_a = cfg_.damping_acceleration;
  qp.H.diagonal().array() += w_v + w_a;
  qp.g += w_v * ( seed - anchor_ ) + w_a * ( seed - anchor_ - dt * v_cmd_ );

  // The bias acts in the task nullspace only, so it does not pull the tip away
  if ( goal && hasBias( command, dof_ ) && cfg_.nullspace_weight > 0.0 ) {
    const Eigen::MatrixXd &N = nullspaceProjector( J_ );
    qp.H += cfg_.nullspace_weight * N;
    boundToVelocityLimits( command.nullspace_velocity, bias_velocity_ );
    scratch_ = seed - anchor_ - dt * bias_velocity_;
    qp.g.noalias() += cfg_.nullspace_weight * N * scratch_;
  }

  result.task_us = microsecondsSince( start );

  // Rows are linearized at the anchor, at the seed their normal would depend on the last velocity
  step_offset_ = seed - anchor_;
  const Eigen::VectorXd &step_offset = step_offset_;
  int rows = 0;
  int brake_count = 0;
  auto phase = Clock::now();
  std::vector<PairMemory> &memory = next_pair_memory_;
  memory.clear();
  box_lo_ = lo_ - seed;
  box_hi_ = hi_ - seed;
  if ( cfg_.collision_avoidance && backend_.hasCollision() ) {
    const MotionLimiterConfig &limits = limiter_.config();
    const Eigen::VectorXd &accel = limits.acceleration_limits;
    const bool braking = limits.accel_enabled && accel.size() == dof_;
    const double sf = limits.brake_safety_factor;
    if ( braking ) {
      // Under s <= sf sqrt(2 a_n d) a pair at s stops within s * stop_time / (2 sf^2) since
      // a_n / s >= 1 / stop_time
      double stop_time = 0.0;
      for ( int i = 0; i < dof_; ++i ) {
        joint_speed_( i ) = std::abs( v_cmd_( i ) ) + 2.0 * accel( i ) * dt;
        stop_time = std::max( stop_time, joint_speed_( i ) / accel( i ) );
      }
      backend_.collisionPairs( anchor_, cfg_.collision_activation_distance,
                               cfg_.collision_safety_distance, joint_speed_,
                               dt + stop_time / ( 2.0 * sf * sf ), result.collision_pairs );
    } else {
      backend_.collisionPairs( anchor_, cfg_.collision_activation_distance, result.collision_pairs );
    }
    // A row the window cannot violate would only enlarge the QP
    const auto windowKeeps = [&]( const capsule_collision::ChainRow &c, double lower ) {
      return braking && ( c.transpose().array() * box_lo_.array() )
                                .min( c.transpose().array() * box_hi_.array() )
                                .sum() >= lower;
    };
    const auto add_row = [&]( const capsule_collision::ChainRow &c, double lower ) {
      if ( windowKeeps( c, lower ) ) {
        return;
      }
      qp.C.row( rows ) = c;
      qp.l( rows ) = lower;
      qp.u( rows ) = kInf;
      ++rows;
    };
    const double gain = std::min( 1.0, dt / cfg_.collision_approach_time );
    for ( const auto &pair : result.collision_pairs ) {
      result.min_collision_distance = std::min( result.min_collision_distance, pair.distance );
      // Inside d_safe push out fully, a partial push leaves the pair below d_safe because
      // the linear row misses the curvature
      const double margin = pair.distance - cfg_.collision_safety_distance;
      double d_min = cfg_.collision_safety_distance;
      if ( margin >= 0.0 ) {
        d_min = pair.distance -
                ( pair.distance < cfg_.collision_activation_distance ? gain * margin : kInf );
      }
      add_row( pair.dd_dq_chain, d_min - pair.distance - pair.dd_dq_chain.dot( step_offset ) );
      if ( braking ) {
        // The idle brake stops every joint on its own at sf^2 a_i, so the pair closes by up to
        // the sum of |g_i| v_i^2 / (2 sf^2 a_i) over the joints that close it. That is convex in
        // v_i, its chord over the window bounds it linearly. The row ignores gradient curvature.
        double chord_offset = 0.0;
        for ( int i = 0; i < dof_; ++i ) {
          const double g = pair.dd_dq_chain( i );
          const double a = sf * sf * accel( i );
          auto closing = [g, a]( double v ) {
            return std::max( 0.0, -g * v ) * std::abs( v ) / ( 2.0 * a );
          };
          const double v_lo = ( lo_( i ) - anchor_( i ) ) / dt;
          const double v_hi = ( hi_( i ) - anchor_( i ) ) / dt;
          const double slope =
              v_hi > v_lo ? ( closing( v_hi ) - closing( v_lo ) ) / ( v_hi - v_lo ) : 0.0;
          brake_row_( i ) = g - slope / dt;
          chord_offset += closing( v_lo ) - slope * v_lo;
        }
        // Collected apart, they follow the collision rows with their own slack
        const double lower = cfg_.collision_safety_distance - pair.distance + chord_offset -
                             brake_row_.dot( step_offset );
        if ( !windowKeeps( brake_row_, lower ) ) {
          brake_rows_.row( brake_count ) = brake_row_;
          brake_lower_( brake_count ) = lower;
          ++brake_count;
        }
      }
      // The witness point of a flat contact jumps between its corners. The last different
      // gradient keeps the other corner, else the arm rocks.
      PairMemory &entry = memory.emplace_back();
      entry.pair_idx = pair.pair_idx;
      entry.last = pair.dd_dq_chain;
      entry.other.resize( 0 );
      const auto known =
          std::find_if( pair_memory_.begin(), pair_memory_.end(),
                        [&pair]( const PairMemory &m ) { return m.pair_idx == pair.pair_idx; } );
      if ( known != pair_memory_.end() ) {
        entry.other = ( known->last - pair.dd_dq_chain ).norm() > 1e-6 ? known->last : known->other;
      }
      if ( entry.other.size() == dof_ ) {
        add_row( entry.other, d_min - pair.distance - entry.other.dot( step_offset ) );
      }
    }
  }
  std::swap( pair_memory_, next_pair_memory_ );
  const int collision_rows = rows;
  qp.C.middleRows( rows, brake_count ) = brake_rows_.topRows( brake_count );
  qp.l.segment( rows, brake_count ) = brake_lower_.head( brake_count );
  qp.u.segment( rows, brake_count ).setConstant( kInf );
  rows += brake_count;
  result.collision_us = microsecondsSince( phase );

  phase = Clock::now();
  const int torque_rows = cfg_.torque_limits.size() == dof_ ? dof_ : 0;
  if ( torque_rows > 0 ) {
    Eigen::VectorXd &tau = tau_;
    Eigen::MatrixXd &dtau = dtau_;
    backend_.gravity( anchor_, tau, dtau );
    // Damped like the collision rows, so the arm slows down while it still can. The STOP brake
    // has no QP, its faster joints may carry the torque past the limit, upgrade is brake rows.
    const double gain = std::min( 1.0, dt / cfg_.torque_approach_time );
    Eigen::VectorXd &offset = torque_offset_;
    offset.noalias() = dtau * step_offset;
    for ( int i = 0; i < dof_; ++i ) {
      const double limit = cfg_.torque_limits( i );
      const double upper = std::max( 0.0, gain * ( limit - tau( i ) ) );
      const double lower = -std::max( 0.0, gain * ( limit + tau( i ) ) );
      // In fractions of the limit, so the slack weight means the same for every joint and arm
      qp.C.row( rows ) = dtau.row( i ) / limit;
      qp.l( rows ) = ( lower - offset( i ) ) / limit;
      qp.u( rows ) = ( upper - offset( i ) ) / limit;
      ++rows;
    }
  }

  if ( cfg_.manipulability_floor > 0.0 ) {
    J6_ = J_anchor_;
    double w = 0.0;
    halley_ik::computeLogManipulabilityGradient<Eigen::Dynamic>( J6_, manip_grad_, &w );
    // At an exact singularity log w and its gradient are undefined, the damping holds
    if ( w > 1e-10 ) {
      // log w stays informative where w and its gradient vanish
      const double gain = std::min( 1.0, dt / cfg_.manipulability_approach_time );
      const double lower = -gain * std::log( w / cfg_.manipulability_floor );
      const double offset = manip_grad_.dot( step_offset );
      qp.C.row( rows ) = manip_grad_.transpose();
      qp.l( rows ) = lower - offset;
      qp.u( rows ) = kInf;
      ++rows;
    }
  }
  result.torque_us = microsecondsSince( phase );

  phase = Clock::now();
  Eigen::VectorXd &d = d_;
  bool ok = qp.solve( box_lo_, box_hi_, rows, d );
  if ( !ok && rows > 0 ) {
    ok = qp.solveSlack( box_lo_, box_hi_, rows, collision_rows, brake_count, torque_rows, d );
    const auto slack = qp.solver->slack_qp.results.x.tail( dof_ + 3 ).cwiseAbs();
    if ( ok && slack.head( 2 ).maxCoeff() > kRelaxTolerance ) {
      result.relaxed_rows |= StepResult::COLLISION_ROWS;
    }
    if ( ok && slack.tail( dof_ + 1 ).maxCoeff() > kRelaxTolerance ) {
      result.relaxed_rows |= StepResult::LIMIT_ROWS;
    }
  }
  result.qp_us = microsecondsSince( phase );
  result.solve_time_us = microsecondsSince( start );
  result.solved = true;
  result.error_norm = e.norm();
  if ( !ok ) {
    result.fallback = true;
    return;
  }
  q_next_ = ( seed + d ).cwiseMax( lo_ ).cwiseMin( hi_ );
}

void CycleStepper::boundToVelocityLimits( const Eigen::VectorXd &v, Eigen::VectorXd &bounded ) const
{
  const double ratio =
      ( v.cwiseAbs().array() / limiter_.config().velocity_limits.array() ).maxCoeff();
  if ( ratio > 1.0 ) {
    bounded = v / ratio;
  } else {
    bounded = v;
  }
}

void CycleStepper::shapeTwist( const StepCommand &command, const Eigen::Isometry3d &T, double dt,
                               Eigen::Vector3d &linear, Eigen::Vector3d &angular )
{
  // Ramping along the straight line between the velocities keeps a straight tool path, a
  // per-joint limit bends it
  const Eigen::Isometry3d tool = T * command.tool_offset;
  if ( !shaped_valid_ ) {
    // Start once from what the arm does, so a blocked component cannot take the change budget
    const Eigen::Vector<double, 6> tip = J_anchor_ * v_cmd_;
    shaped_angular_ = tip.tail<3>();
    shaped_linear_ = tip.head<3>() + shaped_angular_.cross( tool.translation() - T.translation() );
    shaped_valid_ = true;
  }
  const Eigen::Vector3d v_prev = shaped_linear_;
  const Eigen::Vector3d w_prev = shaped_angular_;
  const Eigen::Matrix3d &R = tool.linear();
  const Eigen::Matrix3d M = T.rotation() * command.mask_frame;
  auto ramp = [&]( const Eigen::Vector3d &prev_base, const Eigen::Vector3d &goal_base, int row,
                   double limit ) -> Eigen::Vector3d {
    if ( limit <= 0.0 ) {
      return goal_base;
    }
    const Eigen::Vector3d prev = M.transpose() * prev_base;
    const Eigen::Vector3d goal = M.transpose() * goal_base;
    Eigen::Vector3d change = goal - prev;
    for ( int r = 0; r < 3; ++r ) {
      // A masked row is free, its change must not slow the others down
      if ( !command.task_mask[row + r] ) {
        change( r ) = 0.0;
      }
    }
    const double max_change = limit * dt;
    const double norm = change.norm();
    Eigen::Vector3d shaped =
        norm > max_change ? Eigen::Vector3d( prev + change * ( max_change / norm ) ) : goal;
    for ( int r = 0; r < 3; ++r ) {
      // A held value in a free row would still move the goal and drag the active rows
      if ( !command.task_mask[row + r] ) {
        shaped( r ) = goal( r );
      }
    }
    return M * shaped;
  };
  shaped_linear_ = ramp( v_prev, R * linear, 0, cfg_.twist_linear_acceleration );
  shaped_angular_ = ramp( w_prev, R * angular, 3, cfg_.twist_angular_acceleration );
  linear = R.transpose() * shaped_linear_;
  angular = R.transpose() * shaped_angular_;
}

const Eigen::MatrixXd &CycleStepper::nullspaceProjector( const Eigen::MatrixXd &J )
{
  // Damped so it stays bounded near singularities
  // Product straight into the fixed 6x6, inside a sum it would evaluate into a heap temporary
  Eigen::Matrix<double, 6, 6> JJt;
  JJt.noalias() = J * J.transpose();
  JJt.diagonal().array() += 1e-6;
  const Eigen::Matrix<double, 6, 6> JJt_inv =
      JJt.ldlt().solve( Eigen::Matrix<double, 6, 6>::Identity() );
  JJt_inv_J_.noalias() = JJt_inv * J;
  N_.noalias() = -J.transpose() * JJt_inv_J_;
  N_.diagonal().array() += 1.0;
  return N_;
}

void CycleStepper::optimize( double dt, StepResult &result )
{
  if ( !optimizing_ ) {
    if ( optimize_done_ ) {
      return;
    }
    optimize_done_ = true;
    if ( dof_ <= 6 ) {
      result.optimization = StepResult::Optimization::UNAVAILABLE;
      return;
    }
    // Filled in place, so a repeated optimization does not allocate here
    halley_ik::RefinementOptions &opts = cfg_.optimize;
    // A velocity window over the whole optimization, an acceleration window over it is too small
    const double opt_dt = opts.max_fk_calls * kOptimizeTimePerFkCall;
    MotionLimiterConfig &limits = limiter_.config();
    const bool accel_enabled = limits.accel_enabled;
    limits.accel_enabled = false;
    limiter_.computeWindow( anchor_, v_cmd_, opt_dt, opts.dynamic_joint_lower,
                            opts.dynamic_joint_upper );
    limits.accel_enabled = accel_enabled;
    opts.exit_tolerance = cfg_.exit_tolerance;
    opts.lambda_squared = cfg_.lambda_squared;
    opts.task_mask = { true, true, true, true, true, true };

    result.refinement = backend_.refine( ee_goal_, anchor_, opts );
    const auto &r = result.refinement;
    if ( r.manipulability_after <= r.manipulability_before * 1.01 ) {
      result.optimization = StepResult::Optimization::NO_IMPROVEMENT;
      return;
    }
    q_optimize_target_ = r.solution;
    optimizing_ = true;
    result.optimization = StepResult::Optimization::STARTED;
  }

  // Move toward the target with the fastest joint at interpolation_speed of its limit
  scratch_ = q_optimize_target_ - anchor_;
  const Eigen::VectorXd &v_max = limiter_.config().velocity_limits;
  double max_ratio = 0.0;
  for ( int i = 0; i < dof_; ++i ) {
    const double max_step = v_max( i ) * cfg_.optimize_interpolation_speed * dt;
    if ( max_step > 1e-10 ) {
      max_ratio = std::max( max_ratio, std::abs( scratch_( i ) ) / max_step );
    }
  }
  if ( max_ratio < 1.0 ) {
    scratch_ = q_optimize_target_;
  } else {
    scratch_ = anchor_ + scratch_ / max_ratio;
  }
  scratch_ = scratch_.cwiseMax( lo_ ).cwiseMin( hi_ );
  // Through the QP so collision, torque and manipulability rows hold, as for a joint jog
  optimize_jog_.kind = StepCommand::Kind::JOINT;
  optimize_jog_.joint_velocity = ( scratch_ - anchor_ ) / dt;
  solveQpStep( optimize_jog_, nullptr, dt, result );

  if ( max_ratio < 1.0 ) {
    optimizing_ = false;
    result.optimization = StepResult::Optimization::COMPLETE;
  }
}

} // namespace eef_teleop_controller
