// Copyright 2026

#ifndef EEF_TELEOP_CONTROLLER__CYCLE_STEPPER_HPP_
#define EEF_TELEOP_CONTROLLER__CYCLE_STEPPER_HPP_

#include <array>
#include <limits>
#include <memory>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "eef_teleop_controller/kinematics_backend.hpp"
#include "eef_teleop_controller/motion_limiter.hpp"

namespace eef_teleop_controller
{

struct StepperConfig {
  /// Twist error tolerance of the configuration optimization
  double exit_tolerance = 1e-5;
  /// Step regularization, and the damping of the configuration optimization
  double lambda_squared = 0.0;

  /// Re-anchor on the measured state when the last command is further away than this (rad)
  double max_tracking_error = 0.2;

  /// EMA weight of the previous command, only used without acceleration limits
  double smoothing_factor = 0.0;

  /// Pull of the step toward rest and toward constant velocity (an acceleration cost),
  /// relative to the squared twist error per cycle.
  double damping_velocity = 0.0;
  double damping_acceleration = 0.0;

  /// Acceleration limits of the commanded tool center twist in the base frame (m/s^2,
  /// rad/s^2), 0 = off. A TWIST after another command ramps from the arm's current twist.
  double twist_linear_acceleration = 0.0;
  double twist_angular_acceleration = 0.0;

  /// Weight of the per-joint nullspace bias, projected into the task nullspace
  double nullspace_weight = 1.0;

  /// A pair approaches at most at (d - safety_distance) / approach_time and, with acceleration
  /// limits, no faster than it can still stop before safety_distance.
  bool collision_avoidance = false;
  double collision_safety_distance = 0.02;
  double collision_activation_distance = 0.1;
  double collision_approach_time = 0.2;

  /// Static gravity torque limit per chain joint in Nm, empty = off. The torque approaches
  /// it at most at (limit - torque) / approach_time.
  Eigen::VectorXd torque_limits;
  double torque_approach_time = 0.2;

  /// log w of w = sqrt(det(J J^T)) at the tip approaches log floor at most at
  /// log(w / floor) / approach_time, 0 = off.
  double manipulability_floor = 0.0;
  double manipulability_approach_time = 0.2;

  /// Configuration optimization. The stepper fills in the window, task mask, exit_tolerance
  /// and lambda_squared.
  halley_ik::RefinementOptions optimize;
  double optimize_interpolation_speed = 0.5;
};

struct StepCommand {
  /// STOP brakes to rest at the brake point without a QP, unless a nullspace bias is set
  enum class Kind { STOP, TWIST, POSE, JOINT, OPTIMIZE };
  Kind kind = Kind::STOP;
  /// Velocity of a TWIST in the tool center frame
  Eigen::Vector3d linear = Eigen::Vector3d::Zero();
  Eigen::Vector3d angular = Eigen::Vector3d::Zero();
  /// Tool center relative to the tip frame, the point the twist acts on
  Eigen::Isometry3d tool_offset = Eigen::Isometry3d::Identity();
  /// Tip goal of a POSE in the base frame
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  /// Active task rows of the twist error, in the axes of mask_frame
  std::array<bool, 6> task_mask = { true, true, true, true, true, true };
  /// Axes of the task mask relative to the tip frame
  Eigen::Matrix3d mask_frame = Eigen::Matrix3d::Identity();
  /// Joint velocities of a JOINT in rad/s
  Eigen::VectorXd joint_velocity;
  /// Joint velocity bias (rad/s) applied in the task nullspace, empty or zero = none
  Eigen::VectorXd nullspace_velocity;
};

struct StepResult {
  enum class Optimization { NONE, STARTED, NO_IMPROVEMENT, UNAVAILABLE, COMPLETE, CANCELLED };

  bool solved = false;     ///< a step QP ran this cycle
  double error_norm = 0.0; ///< twist error norm at the seed, valid when solved
  double solve_time_us = 0.0;
  double step_time_us = 0.0; ///< the whole cycle
  /// Phases of the one-step QP in microseconds
  double task_us = 0.0;      ///< kinematics, task, damping and nullspace terms
  double collision_us = 0.0; ///< distances and collision rows
  double torque_us = 0.0;    ///< gravity, torque and manipulability rows
  double qp_us = 0.0;        ///< ProxSuite, including the retry
  bool fallback = false;     ///< no usable step, the window brake was used
  /// Rows the one-step QP had to violate. The retry penalizes collision violation with the
  /// largest weight, then torque, then manipulability.
  enum RelaxedRows : uint8_t { COLLISION_ROWS = 1, LIMIT_ROWS = 2 };
  uint8_t relaxed_rows = 0;
  double manipulability = 0.0;
  double goal_error_norm = 0.0; ///< goal vs FK(command)
  /// Collision pairs at the anchor the one-step QP checks, inside the activation distance plus,
  /// with acceleration limits, a bound on their stopping distance
  std::vector<capsule_collision::CollisionPairResult> collision_pairs;
  double min_collision_distance = std::numeric_limits<double>::infinity();
  Optimization optimization = Optimization::NONE;
  halley_ik::RefinementResult refinement; ///< valid for STARTED and NO_IMPROVEMENT
};

/// Motion of a frame that follows the twist (linear, angular) in its own axes for dt
Eigen::Isometry3d twistStep( const Eigen::Vector3d &linear, const Eigen::Vector3d &angular,
                             double dt );

/// One control cycle without ROS, so a closed loop simulation runs the controller's code
class CycleStepper
{
public:
  CycleStepper( const KinematicsBackend &backend, MotionLimiter limiter, StepperConfig config );
  ~CycleStepper();

  /// Start from rest at q
  void reset( const Eigen::VectorXd &q );

  /// One cycle. q_measured only matters when the command has to re-anchor.
  /// The result stays valid until the next call. Its buffers are reused, so a cycle of the
  /// one-step QP does not allocate.
  const StepResult &step( const StepCommand &command, const Eigen::VectorXd &q_measured, double dt );

  const Eigen::VectorXd &command() const { return q_cmd_; }
  /// Velocity of the last step toward command()
  const Eigen::VectorXd &velocity() const { return v_cmd_; }
  /// Command at the start of the last step, where the joints should be now
  const Eigen::VectorXd &anchor() const { return anchor_; }
  /// Tip pose of the command
  const Eigen::Isometry3d &goalPose() const { return ee_goal_; }
  StepperConfig &config() { return cfg_; }
  MotionLimiter &limiter() { return limiter_; }

private:
  struct Qp;
  /// Distance gradient of a collision pair, and the last different one
  struct PairMemory {
    int pair_idx;
    capsule_collision::ChainRow last, other;
  };

  /// One-step QP toward `goal` (task) or toward the joint velocity of a JOINT command
  void solveQpStep( const StepCommand &command, const Eigen::Isometry3d *goal, double dt,
                    StepResult &result );
  /// v scaled uniformly so no joint exceeds its velocity limit, which keeps its direction
  void boundToVelocityLimits( const Eigen::VectorXd &v, Eigen::VectorXd &bounded ) const;
  /// N = I - J^T (J J^T + mu I)^-1 J into N_
  const Eigen::MatrixXd &nullspaceProjector( const Eigen::MatrixXd &J );
  /// Ramp the TWIST command toward its goal. T is the tip pose at the anchor and J_anchor_
  /// its Jacobian. linear and angular are in the tool center frame, like the command.
  void shapeTwist( const StepCommand &command, const Eigen::Isometry3d &T, double dt,
                   Eigen::Vector3d &linear, Eigen::Vector3d &angular );
  void optimize( double dt, StepResult &result );

  const KinematicsBackend &backend_;
  MotionLimiter limiter_;
  StepperConfig cfg_;
  int dof_;
  std::unique_ptr<Qp> qp_;

  Eigen::VectorXd q_cmd_;   ///< last command
  Eigen::VectorXd v_cmd_;   ///< velocity of the last command
  Eigen::VectorXd anchor_;  ///< command at the start of this cycle
  Eigen::VectorXd lo_, hi_; ///< motion window of this cycle
  Eigen::VectorXd q_next_;
  Eigen::MatrixXd J_;
  Eigen::Isometry3d ee_goal_ = Eigen::Isometry3d::Identity();
  std::vector<PairMemory> pair_memory_, next_pair_memory_;
  /// Shaped tool center twist of the last TWIST cycle in the base frame
  bool shaped_valid_ = false;
  Eigen::Vector3d shaped_linear_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d shaped_angular_ = Eigen::Vector3d::Zero();

  // Per-cycle buffers, sized once so a cycle does not allocate
  StepResult result_;
  Eigen::VectorXd seed_, step_offset_, d_, box_lo_, box_hi_, scratch_;
  Eigen::VectorXd tau_, torque_offset_;
  /// Joint jog and nullspace bias within the velocity limits
  Eigen::VectorXd jog_velocity_, bias_velocity_;
  /// Joint speed bound in the acceleration window for the collision query
  Eigen::VectorXd joint_speed_;
  Eigen::MatrixXd dtau_, N_, JJt_inv_J_;
  /// Tip Jacobian of q_cmd_, whose tip pose ee_goal_ holds between cycles
  Eigen::MatrixXd J_anchor_;
  Eigen::Matrix<double, 6, Eigen::Dynamic> J6_;
  Eigen::VectorXd manip_grad_;
  /// Collision rows of the idle brake's stopping distance, one per pair
  capsule_collision::ChainRow brake_row_;
  Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor> brake_rows_;
  Eigen::VectorXd brake_lower_;

  bool optimizing_ = false;
  bool optimize_done_ = false; ///< one attempt per optimization request
  Eigen::VectorXd q_optimize_target_;
  StepCommand optimize_jog_;
};

} // namespace eef_teleop_controller

#endif // EEF_TELEOP_CONTROLLER__CYCLE_STEPPER_HPP_
