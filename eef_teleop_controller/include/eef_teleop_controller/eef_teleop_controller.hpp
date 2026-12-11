// Copyright 2026
#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "controller_interface/controller_interface.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "realtime_tools/realtime_publisher.hpp"
#include "realtime_tools/realtime_thread_safe_box.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "std_srvs/srv/empty.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

#include "eef_teleop_controller/cycle_stepper.hpp"
#include "eef_teleop_controller/kinematics_backend.hpp"
#include "eef_teleop_controller/motion_limiter.hpp"
#include "eef_teleop_controller/stats_accumulator.hpp"

#include "eef_teleop_controller/eef_teleop_controller_parameters.hpp"
#include "eef_teleop_controller_msgs/msg/solver_stats_accumulated.hpp"
#include "eef_teleop_controller_msgs/msg/solver_status.hpp"
#include "eef_teleop_controller_msgs/srv/set_tool_offset.hpp"

namespace eef_teleop_controller
{

using SolverStatusMsg = eef_teleop_controller_msgs::msg::SolverStatus;
using SolverStatsAccMsg = eef_teleop_controller_msgs::msg::SolverStatsAccumulated;
using SetToolOffsetSrv = eef_teleop_controller_msgs::srv::SetToolOffset;
using SteadyTime = std::chrono::steady_clock::time_point;

struct Twist {
  Eigen::Vector3d linear = Eigen::Vector3d::Zero();
  Eigen::Vector3d angular = Eigen::Vector3d::Zero();
  /// False where the message has NaN, in the axes of `frame`
  std::array<bool, 6> task_mask = { true, true, true, true, true, true };
  /// Axes of the message frame in the tip frame, the mask acts in them
  Eigen::Matrix3d frame = Eigen::Matrix3d::Identity();
  /// Receive time, zero until the first message
  SteadyTime stamp{};
};

/// Per-joint velocity command (joint jog or nullspace bias)
struct JointVelocity {
  Eigen::VectorXd velocity;
  SteadyTime stamp{};
};

/// Transform from hold_mode_world_frame into base_frame
struct HoldSample {
  Eigen::Isometry3d base_from_world = Eigen::Isometry3d::Identity();
  /// TF stamp on the steady clock, zero until the first sample
  SteadyTime stamp{};
};

/// Collision geometry of one cycle, drawn by the marker timer
struct MarkerSample {
  struct Pair {
    Eigen::Vector3d point_a;
    Eigen::Vector3d point_b;
    double closeness; ///< 0 at the safety distance, 1 at the activation distance
  };
  bool show = false;
  rclcpp::Time stamp{ 0, 0, RCL_ROS_TIME };
  std::vector<Pair> pairs;
  std::vector<capsule_collision::FclCollisionProvider::WorldCapsule> capsules;
};

class EefTeleopController : public controller_interface::ControllerInterface
{
public:
  EefTeleopController() = default;
  ~EefTeleopController() override = default;

  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;
  controller_interface::CallbackReturn on_init() override;
  controller_interface::CallbackReturn
  on_configure( const rclcpp_lifecycle::State &previous_state ) override;
  controller_interface::CallbackReturn
  on_activate( const rclcpp_lifecycle::State &previous_state ) override;
  controller_interface::CallbackReturn
  on_deactivate( const rclcpp_lifecycle::State &previous_state ) override;
  controller_interface::return_type update( const rclcpp::Time &time,
                                            const rclcpp::Duration &period ) override;

private:
  /// Fills `command` in place, so its buffers keep their capacity
  void buildCommand( SteadyTime now, double dt, StepCommand &command );
  /// False and nothing written if values are not finite
  bool writeCommands( const Eigen::VectorXd &values );
  /// Sizes the marker message at configure, so publishing only overwrites it
  void initCollisionMarkers();
  /// Hands this cycle's collision geometry to the marker timer without allocating
  void sampleCollisionMarkers( const StepResult &result, const rclcpp::Time &time );
  /// Timer callback outside the update thread, publishes the latest sample as markers
  void publishCollisionMarkers();
  /// Queues the offset for the update thread, rejects poses that are not finite or not unit
  void setToolOffset( const SetToolOffsetSrv::Request &request, SetToolOffsetSrv::Response &response );

  // Parameters mapped onto the non-ROS building blocks
  MotionLimiterConfig limiterConfig() const;
  StepperConfig stepperConfig() const;

  /// SRDF from collision.srdf_string, the robot_description_semantic parameter or its topic
  std::string loadSemanticDescription();
  /// Rejects a safety_distance at or above activation_distance, also when both change at once
  rcl_interfaces::msg::SetParametersResult
  validateParameters( const std::vector<rclcpp::Parameter> &parameters );
  /// Torque limits from torque_limits.default_limit and torque_limits.<joint>, empty = off
  Eigen::VectorXd loadTorqueLimits();
  using JointVelocityBox = realtime_tools::RealtimeThreadSafeBox<JointVelocity>;
  /// Joint velocity from a ~/joint_cmd or ~/nullspace_cmd box into `velocity`, zero when stale.
  /// `copy` keeps the last value the box gave.
  void freshVelocity( JointVelocityBox &box, JointVelocity &copy, SteadyTime now,
                      Eigen::VectorXd &velocity ) const;

  bool requestHold( bool enable, std::string &error );
  /// Timer callback outside the update thread, the latest transform into hold_sample_
  void sampleHoldTransform();
  /// hold_target_ toward `goal`, at most at the hold_mode speeds over dt seconds
  void moveHoldTarget( const Eigen::Isometry3d &goal, double dt );
  /// Never received, or older than cmd_timeout
  bool isStale( SteadyTime stamp, SteadyTime now ) const
  {
    return stamp == SteadyTime{} ||
           now - stamp > std::chrono::duration<double>( params_.cmd_timeout );
  }
  /// With twist limits a fresh zero twist ramps down instead of braking per joint
  bool shapesTwist() const
  {
    return params_.twist_limits.linear_acceleration > 0.0 ||
           params_.twist_limits.angular_acceleration > 0.0;
  }

  std::unique_ptr<KinematicsBackend> backend_;
  std::unique_ptr<CycleStepper> stepper_;

  int dof_ = 0;
  bool initialized_ = false;
  /// Every position was read once since activation, a missing value may keep the last one
  bool positions_read_ = false;
  /// Consecutive cycles with a missing position, more than max_missed_reads_ fail the update
  int missed_reads_ = 0;
  int max_missed_reads_ = 1;
  std::vector<std::string> arm_joint_names_;
  std::vector<std::string> collision_joint_names_;
  std::vector<halley_ik::PinocchioModel::JointSlot> collision_joint_slots_;
  Eigen::VectorXd q_current_;
  Eigen::VectorXd q_collision_joints_;
  Eigen::VectorXd velocity_limits_;
  Eigen::VectorXd acceleration_limits_;
  Eigen::VectorXd torque_limits_;
  std::string root_frame_;
  // Frame names for the callbacks, which must not read params_ while update() reassigns it
  std::string tip_frame_, base_frame_, hold_frame_;

  // Hold mode. The service only requests, the update thread captures the pose once a fresh
  // transform arrives.
  std::atomic<bool> hold_requested_{ false };
  rclcpp::TimerBase::SharedPtr hold_timer_;
  realtime_tools::RealtimeThreadSafeBox<HoldSample> hold_sample_;
  HoldSample hold_sample_copy_;
  bool hold_mode_ = false;
  /// Held tip pose in hold_mode_world_frame
  Eigen::Isometry3d hold_pose_world_ = Eigen::Isometry3d::Identity();
  /// Tip goal in base_frame
  Eigen::Isometry3d hold_target_ = Eigen::Isometry3d::Identity();

  std::atomic<bool> reset_pose_{ false };

  // Tool center relative to the tip. Services request changes, update applies them.
  Eigen::Isometry3d tool_offset_ = Eigen::Isometry3d::Identity();
  /// Empty once the update thread took the request
  realtime_tools::RealtimeThreadSafeBox<std::optional<Eigen::Isometry3d>> tool_offset_request_;
  std::atomic<bool> move_tool_center_{ false };

  // Commands from the callbacks, and the copies the update thread took last
  realtime_tools::RealtimeThreadSafeBox<Twist> twist_box_;
  JointVelocityBox joint_cmd_box_, nullspace_cmd_box_;
  Twist twist_cmd_;
  JointVelocity joint_cmd_, nullspace_cmd_;

  Params params_;
  std::shared_ptr<ParamListener> param_listener_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr validate_parameters_;

  mutable std::map<std::string, size_t> cmd_interface_map_;
  mutable std::map<std::string, size_t> state_interface_map_;
  // Interface index per joint, -1 when missing, resolved at activation so update() needs no strings
  std::vector<int> arm_position_state_, collision_position_state_;
  std::vector<int> arm_command_;
  bool velocity_output_ = false;
  Eigen::VectorXd velocity_command_; ///< sized at configure, so update() does not allocate

  StepCommand command_; ///< reused every cycle

  SolverStatusMsg solver_status_msg_;
  geometry_msgs::msg::PoseStamped goal_pose_msg_;
  visualization_msgs::msg::MarkerArray marker_msg_;

  static constexpr double kStatsPublishIntervalS = 1.0;
  StatsAccumulator stats_accumulator_{ kStatsPublishIntervalS };

  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr twist_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr joint_cmd_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr nullspace_cmd_sub_;

  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr hold_mode_srv_;
  rclcpp::Service<std_srvs::srv::Empty>::SharedPtr reset_pose_srv_;
  rclcpp::Service<std_srvs::srv::Empty>::SharedPtr reset_tool_center_srv_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr move_tool_center_srv_;
  rclcpp::Service<SetToolOffsetSrv>::SharedPtr set_tool_offset_srv_;

  using RtGoalPosePub = realtime_tools::RealtimePublisher<geometry_msgs::msg::PoseStamped>;
  using RtEnabledPub = realtime_tools::RealtimePublisher<std_msgs::msg::Bool>;
  using RtSolverStatusPub = realtime_tools::RealtimePublisher<SolverStatusMsg>;
  using RtSolverStatsPub = realtime_tools::RealtimePublisher<SolverStatsAccMsg>;

  std::shared_ptr<RtGoalPosePub> rt_goal_pose_pub_;
  std::shared_ptr<RtEnabledPub> rt_enabled_pub_;
  std::shared_ptr<RtSolverStatusPub> rt_solver_status_pub_;
  std::shared_ptr<RtSolverStatsPub> rt_solver_stats_pub_;
  // Lyrical's message copies allocate, so the markers are built and published outside the update
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  rclcpp::TimerBase::SharedPtr marker_timer_;
  realtime_tools::RealtimeThreadSafeBox<MarkerSample> marker_sample_;
  MarkerSample marker_sample_copy_; ///< timer thread only
  std::int64_t last_marker_sample_ns_ = 0;
  bool marker_sample_shown_ = false; ///< update thread, the show flag the timer last got
  bool markers_shown_ = false;       ///< timer thread only

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
};

} // namespace eef_teleop_controller
