// Pinocchio fwd header must be first
#include <pinocchio/fwd.hpp>

#include "eef_teleop_controller/eef_teleop_controller.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <mutex>
#include <optional>
#include <thread>

#include <urdf/model.hpp>

#include <std_msgs/msg/string.hpp>
#include <tf2_eigen/tf2_eigen.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <pluginlib/class_list_macros.hpp>

namespace eef_teleop_controller
{

namespace
{

// Lock contention hides a reading for a cycle or two, a longer gap means the state is gone
constexpr double kMaxMissedReadTime = 0.1;

bool collisionDistancesValid( bool avoidance, double safety_distance, double activation_distance )
{
  return !avoidance || safety_distance < activation_distance;
}

} // namespace

void EefTeleopController::setToolOffset( const SetToolOffsetSrv::Request &request,
                                         SetToolOffsetSrv::Response &response )
{
  const auto &p = request.tool_pose.position;
  const auto &o = request.tool_pose.orientation;
  const Eigen::Vector3d position( p.x, p.y, p.z );
  const Eigen::Quaterniond orientation( o.w, o.x, o.y, o.z );
  if ( !position.allFinite() || !orientation.coeffs().allFinite() ||
       std::abs( orientation.norm() - 1.0 ) > 1e-3 ) {
    response.success = false;
    response.message = "tool_pose must be finite with a unit quaternion";
    return;
  }
  Eigen::Isometry3d offset = Eigen::Isometry3d::Identity();
  offset.translation() = position;
  offset.linear() = orientation.normalized().toRotationMatrix();
  tool_offset_request_.set( std::optional<Eigen::Isometry3d>( offset ) );
  response.success = true;
  response.message = "Tool offset queued";
}

controller_interface::InterfaceConfiguration EefTeleopController::command_interface_configuration() const
{
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  const std::string prefix =
      params_.chained_controller.empty() ? "" : params_.chained_controller + "/";

  size_t index = 0;
  for ( const auto &joint_name : arm_joint_names_ ) {
    config.names.push_back( prefix + joint_name + "/" + params_.interface_type );
    cmd_interface_map_[joint_name] = index++;
  }
  return config;
}

controller_interface::InterfaceConfiguration EefTeleopController::state_interface_configuration() const
{
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;

  size_t index = 0;
  auto claim = [&]( const std::string &key ) {
    config.names.push_back( key );
    state_interface_map_[key] = index++;
  };
  for ( const auto &joint_name : arm_joint_names_ ) { claim( joint_name + "/position" ); }
  for ( const auto &joint_name : collision_joint_names_ ) { claim( joint_name + "/position" ); }
  return config;
}

controller_interface::CallbackReturn EefTeleopController::on_init()
{
  try {
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(
        get_node()->get_clock(), tf2::BUFFER_CORE_DEFAULT_CACHE_TIME, get_node() );
    // The controller manager spins the node. A listener thread destroyed before it spins can
    // hang in join().
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>( *tf_buffer_, get_node(), false );
    param_listener_ = std::make_shared<ParamListener>( get_node() );
    // rclcpp runs on-set callbacks in reverse registration order, so this one runs first
    validate_parameters_ = get_node()->add_on_set_parameters_callback(
        [this]( const std::vector<rclcpp::Parameter> &parameters ) {
          return validateParameters( parameters );
        } );
  } catch ( const std::exception &e ) {
    RCLCPP_ERROR( get_node()->get_logger(), "Exception during on_init: %s", e.what() );
    return controller_interface::CallbackReturn::ERROR;
  }
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn
EefTeleopController::on_configure( const rclcpp_lifecycle::State & /*previous_state*/ )
{
  try {
    params_ = param_listener_->get_params();
    velocity_output_ = params_.interface_type == "velocity";
    auto logger = get_node()->get_logger();

    const std::string urdf_string = get_robot_description();
    if ( urdf_string.empty() ) {
      RCLCPP_ERROR( logger, "robot_description is empty" );
      return controller_interface::CallbackReturn::ERROR;
    }
    arm_joint_names_ = params_.arm_joints;
    if ( arm_joint_names_.empty() ) {
      RCLCPP_ERROR( logger, "arm_joints parameter is empty" );
      return controller_interface::CallbackReturn::ERROR;
    }
    dof_ = static_cast<int>( arm_joint_names_.size() );
    if ( !collisionDistancesValid( params_.collision.avoidance, params_.collision.safety_distance,
                                   params_.collision.activation_distance ) ) {
      RCLCPP_ERROR( logger, "collision.safety_distance (%f) must be below activation_distance (%f)",
                    params_.collision.safety_distance, params_.collision.activation_distance );
      return controller_interface::CallbackReturn::ERROR;
    }

    velocity_limits_ = Eigen::VectorXd::Constant( dof_, M_PI );
    velocity_command_ = Eigen::VectorXd::Zero( dof_ );
    urdf::Model urdf_model;
    if ( !urdf_model.initString( urdf_string ) ) {
      RCLCPP_ERROR( logger, "Failed to parse robot_description" );
      return controller_interface::CallbackReturn::ERROR;
    }
    root_frame_ = urdf_model.getRoot()->name;
    tip_frame_ = params_.tip_frame;
    base_frame_ = params_.base_frame;
    hold_frame_ = params_.hold_mode_world_frame;
    for ( int i = 0; i < dof_; ++i ) {
      auto joint = urdf_model.getJoint( arm_joint_names_[static_cast<size_t>( i )] );
      if ( joint && joint->limits ) {
        velocity_limits_( i ) = joint->limits->velocity;
      }
    }
    if ( !params_.velocity_limits.empty() ) {
      if ( static_cast<int>( params_.velocity_limits.size() ) != dof_ ) {
        RCLCPP_ERROR( logger, "velocity_limits has %zu values, expected %d",
                      params_.velocity_limits.size(), dof_ );
        return controller_interface::CallbackReturn::ERROR;
      }
      velocity_limits_ = Eigen::Map<const Eigen::VectorXd>( params_.velocity_limits.data(), dof_ );
    }
    for ( int i = 0; i < dof_; ++i ) {
      if ( !std::isfinite( velocity_limits_( i ) ) || velocity_limits_( i ) <= 0.0 ) {
        RCLCPP_ERROR( logger, "Velocity limit of %s is %f, it must be positive and finite",
                      arm_joint_names_[static_cast<size_t>( i )].c_str(), velocity_limits_( i ) );
        return controller_interface::CallbackReturn::ERROR;
      }
    }

    // URDF has no acceleration limits
    if ( params_.acceleration_limits_enabled && params_.acceleration_limits.empty() ) {
      RCLCPP_ERROR( logger, "acceleration_limits_enabled needs acceleration_limits" );
      return controller_interface::CallbackReturn::ERROR;
    }
    acceleration_limits_.resize( 0 );
    if ( !params_.acceleration_limits.empty() ) {
      if ( static_cast<int>( params_.acceleration_limits.size() ) != dof_ ) {
        RCLCPP_ERROR( logger, "acceleration_limits has %zu values, expected %d",
                      params_.acceleration_limits.size(), dof_ );
        return controller_interface::CallbackReturn::ERROR;
      }
      acceleration_limits_ =
          Eigen::Map<const Eigen::VectorXd>( params_.acceleration_limits.data(), dof_ );
    }
    if ( acceleration_limits_.size() > 0 &&
         ( !acceleration_limits_.allFinite() || acceleration_limits_.minCoeff() <= 0.0 ) ) {
      RCLCPP_ERROR( logger, "acceleration_limits must be positive and finite" );
      return controller_interface::CallbackReturn::ERROR;
    }

    torque_limits_ = loadTorqueLimits();
    if ( torque_limits_.size() > 0 && torque_limits_.minCoeff() <= 0.0 ) {
      RCLCPP_ERROR( logger, "torque_limits.<joint> must be positive" );
      return controller_interface::CallbackReturn::ERROR;
    }

    backend_ = std::make_unique<KinematicsBackend>( logger );
    if ( !backend_->loadModel( urdf_string, params_.base_frame, params_.tip_frame,
                               arm_joint_names_ ) ) {
      return controller_interface::CallbackReturn::ERROR;
    }

    collision_joint_names_ = params_.collision.state_joints;
    collision_joint_slots_.clear();
    for ( const auto &name : collision_joint_names_ ) {
      const auto slot = backend_->jointSlot( name );
      if ( slot.q_index < 0 ) {
        RCLCPP_ERROR( logger, "collision.state_joints: '%s' is not in the model", name.c_str() );
        return controller_interface::CallbackReturn::ERROR;
      }
      // The stepper keeps the tip kinematics of a command across cycles
      if ( backend_->onChainPath( name ) ) {
        RCLCPP_ERROR( logger, "collision.state_joints: '%s' lies between base_frame and tip_frame",
                      name.c_str() );
        return controller_interface::CallbackReturn::ERROR;
      }
      collision_joint_slots_.push_back( slot );
    }
    q_collision_joints_ = Eigen::VectorXd::Zero( static_cast<int>( collision_joint_names_.size() ) );

    if ( params_.collision.avoidance ) {
      const std::string srdf = loadSemanticDescription();
      if ( srdf.empty() ) {
        RCLCPP_ERROR( logger, "collision.avoidance needs an SRDF" );
        return controller_interface::CallbackReturn::ERROR;
      }
      if ( !backend_->loadCollision( urdf_string, srdf,
                                     static_cast<std::size_t>( params_.collision.max_pairs ) ) ) {
        return controller_interface::CallbackReturn::ERROR;
      }
    }

    MotionLimiterConfig limits = limiterConfig();
    stepper_ = std::make_unique<CycleStepper>( *backend_, MotionLimiter( limits ), stepperConfig() );

    q_current_ = Eigen::VectorXd::Zero( dof_ );

    const rclcpp::QoS qos( 10 );
    rt_goal_pose_pub_ = std::make_shared<RtGoalPosePub>( get_node(), "~/goal_pose", qos );
    rt_enabled_pub_ = std::make_shared<RtEnabledPub>( get_node(), "~/enabled", qos );
    rt_solver_status_pub_ = std::make_shared<RtSolverStatusPub>( get_node(), "~/solver_status", qos );
    rt_solver_stats_pub_ = std::make_shared<RtSolverStatsPub>( get_node(), "~/solver_stats", qos );
    marker_pub_ = rclcpp::create_publisher<visualization_msgs::msg::MarkerArray>(
        get_node(), "~/collision_markers", qos );
    markers_shown_ = false;
    marker_sample_shown_ = false;
    marker_timer_.reset();
    if ( backend_->hasCollision() ) {
      initCollisionMarkers();
      // RViz renders at about 30 Hz
      marker_timer_ = get_node()->create_wall_timer( std::chrono::milliseconds( 40 ),
                                                     [this]() { publishCollisionMarkers(); } );
    }

    twist_sub_ = get_node()->create_subscription<geometry_msgs::msg::TwistStamped>(
        "~/eef_cmd", rclcpp::SensorDataQoS(),
        [this]( const geometry_msgs::msg::TwistStamped::SharedPtr msg ) {
          Eigen::Matrix3d rotation = Eigen::Matrix3d::Identity();
          if ( !msg->header.frame_id.empty() ) {
            try {
              const auto tf = tf_buffer_->lookupTransform( tip_frame_, msg->header.frame_id,
                                                           tf2::TimePointZero );
              rotation = tf2::transformToEigen( tf.transform ).rotation();
            } catch ( tf2::TransformException &ex ) {
              RCLCPP_WARN_THROTTLE( get_node()->get_logger(), *get_node()->get_clock(), 1000,
                                    "TF lookup failed for twist frame: %s", ex.what() );
              return;
            }
          }

          // NaN frees an axis, zero holds it
          Eigen::Vector<double, 6> raw;
          raw << msg->twist.linear.x, msg->twist.linear.y, msg->twist.linear.z,
              msg->twist.angular.x, msg->twist.angular.y, msg->twist.angular.z;
          std::array<bool, 6> mask;
          for ( int i = 0; i < 6; ++i ) {
            mask[i] = !std::isnan( raw( i ) );
            if ( !mask[i] ) {
              raw( i ) = 0.0;
            }
          }
          if ( !raw.allFinite() ) {
            RCLCPP_WARN_THROTTLE( get_node()->get_logger(), *get_node()->get_clock(), 2000,
                                  "Ignoring eef_cmd with an infinite component" );
            return;
          }

          Twist twist;
          twist.linear = rotation * raw.head<3>();
          twist.angular = rotation * raw.tail<3>();
          twist.task_mask = mask;
          twist.frame = rotation;
          twist.stamp = std::chrono::steady_clock::now();
          twist_box_.set( twist );
        } );

    auto joint_velocity_sub = [this]( const std::string &topic, JointVelocityBox &box ) {
      return get_node()->create_subscription<std_msgs::msg::Float64MultiArray>(
          topic, 10, [this, topic, &box]( const std_msgs::msg::Float64MultiArray::SharedPtr msg ) {
            if ( static_cast<int>( msg->data.size() ) != dof_ ) {
              RCLCPP_WARN_THROTTLE( get_node()->get_logger(), *get_node()->get_clock(), 2000,
                                    "Ignoring %s with %zu values, expected %d", topic.c_str(),
                                    msg->data.size(), dof_ );
              return;
            }
            if ( !Eigen::Map<const Eigen::VectorXd>( msg->data.data(), dof_ ).allFinite() ) {
              RCLCPP_WARN_THROTTLE( get_node()->get_logger(), *get_node()->get_clock(), 2000,
                                    "Ignoring %s with a non-finite value", topic.c_str() );
              return;
            }
            box.set( [&]( JointVelocity &target ) {
              target.velocity = Eigen::Map<const Eigen::VectorXd>( msg->data.data(), dof_ );
              target.stamp = std::chrono::steady_clock::now();
            } );
          } );
    };
    joint_cmd_sub_ = joint_velocity_sub( "~/joint_cmd", joint_cmd_box_ );
    nullspace_cmd_sub_ = joint_velocity_sub( "~/nullspace_cmd", nullspace_cmd_box_ );

    // The update thread only reads the latest sample, a TF lookup there may block
    hold_timer_ = get_node()->create_wall_timer( std::chrono::milliseconds( 20 ),
                                                 [this]() { sampleHoldTransform(); } );
    hold_mode_srv_ = get_node()->create_service<std_srvs::srv::SetBool>(
        "~/hold_mode", [this]( const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
                               std::shared_ptr<std_srvs::srv::SetBool::Response> response ) {
          std::string error;
          response->success = requestHold( request->data, error );
          response->message = error;
        } );
    reset_pose_srv_ = get_node()->create_service<std_srvs::srv::Empty>(
        "~/reset_pose",
        [this]( const std::shared_ptr<std_srvs::srv::Empty::Request>,
                std::shared_ptr<std_srvs::srv::Empty::Response> ) { reset_pose_.store( true ); } );
    reset_tool_center_srv_ = get_node()->create_service<std_srvs::srv::Empty>(
        "~/reset_tool_center", [this]( const std::shared_ptr<std_srvs::srv::Empty::Request>,
                                       std::shared_ptr<std_srvs::srv::Empty::Response> ) {
          tool_offset_request_.set(
              std::optional<Eigen::Isometry3d>( Eigen::Isometry3d::Identity() ) );
        } );
    move_tool_center_srv_ = get_node()->create_service<std_srvs::srv::SetBool>(
        "~/move_tool_center", [this]( const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
                                      std::shared_ptr<std_srvs::srv::SetBool::Response> response ) {
          move_tool_center_.store( request->data );
          response->success = true;
        } );
    set_tool_offset_srv_ = get_node()->create_service<SetToolOffsetSrv>(
        "~/set_tool_offset", [this]( const std::shared_ptr<SetToolOffsetSrv::Request> request,
                                     std::shared_ptr<SetToolOffsetSrv::Response> response ) {
          setToolOffset( *request, *response );
        } );

    RCLCPP_INFO( logger, "Configured: %d DOF, base=%s, tip=%s, collision=%s, torque=%s", dof_,
                 params_.base_frame.c_str(), params_.tip_frame.c_str(),
                 backend_->hasCollision() ? "on" : "off", torque_limits_.size() > 0 ? "on" : "off" );
  } catch ( const std::exception &e ) {
    RCLCPP_ERROR( get_node()->get_logger(), "Exception during on_configure: %s", e.what() );
    return controller_interface::CallbackReturn::ERROR;
  }

  return controller_interface::CallbackReturn::SUCCESS;
}

std::string EefTeleopController::loadSemanticDescription()
{
  if ( !params_.collision.srdf_string.empty() ) {
    return params_.collision.srdf_string;
  }
  auto node = get_node();
  if ( !node->has_parameter( "robot_description_semantic" ) ) {
    node->declare_parameter( "robot_description_semantic", std::string() );
  }
  std::string srdf = node->get_parameter( "robot_description_semantic" ).as_string();
  if ( !srdf.empty() ) {
    return srdf;
  }

  // move_group publishes it latched. The controller node spins in its own executor.
  std::mutex mutex;
  auto sub = node->create_subscription<std_msgs::msg::String>(
      "robot_description_semantic", rclcpp::QoS( 1 ).transient_local(),
      [&]( const std_msgs::msg::String::SharedPtr msg ) {
        std::lock_guard<std::mutex> lock( mutex );
        srdf = msg->data;
      } );
  const auto deadline =
      std::chrono::steady_clock::now() +
      std::chrono::duration<double>( params_.collision.robot_descriptions_loading_timeout );
  while ( std::chrono::steady_clock::now() < deadline ) {
    {
      std::lock_guard<std::mutex> lock( mutex );
      if ( !srdf.empty() ) {
        break;
      }
    }
    std::this_thread::sleep_for( std::chrono::milliseconds( 100 ) );
  }
  std::lock_guard<std::mutex> lock( mutex );
  return srdf;
}

rcl_interfaces::msg::SetParametersResult
EefTeleopController::validateParameters( const std::vector<rclcpp::Parameter> &parameters )
{
  // The node still holds the old values, a rejected request must not reach the ParamListener
  auto node = get_node();
  double safety_distance = node->get_parameter( "collision.safety_distance" ).as_double();
  double activation_distance = node->get_parameter( "collision.activation_distance" ).as_double();
  for ( const auto &parameter : parameters ) {
    if ( parameter.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE ) {
      continue;
    }
    if ( parameter.get_name() == "collision.safety_distance" ) {
      safety_distance = parameter.as_double();
    } else if ( parameter.get_name() == "collision.activation_distance" ) {
      activation_distance = parameter.as_double();
    }
  }
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = collisionDistancesValid(
      node->get_parameter( "collision.avoidance" ).as_bool(), safety_distance, activation_distance );
  if ( !result.successful ) {
    result.reason = "collision.safety_distance must stay below collision.activation_distance";
  }
  return result;
}

Eigen::VectorXd EefTeleopController::loadTorqueLimits()
{
  if ( params_.torque_limits.default_limit <= 0.0 ) {
    return {};
  }
  Eigen::VectorXd limits = Eigen::VectorXd::Constant( dof_, params_.torque_limits.default_limit );
  for ( int i = 0; i < dof_; ++i ) {
    const std::string name = "torque_limits." + arm_joint_names_[static_cast<size_t>( i )];
    auto node = get_node();
    if ( !node->has_parameter( name ) ) {
      rcl_interfaces::msg::ParameterDescriptor descriptor;
      descriptor.read_only = true;
      node->declare_parameter( name, rclcpp::ParameterValue( limits( i ) ), descriptor );
    }
    limits( i ) = node->get_parameter( name ).as_double();
  }
  return limits;
}

bool EefTeleopController::requestHold( bool enable, std::string &error )
{
  if ( enable && !tf_buffer_->canTransform( hold_frame_, base_frame_, tf2::TimePointZero, &error ) ) {
    return false;
  }
  hold_requested_.store( enable );
  return true;
}

controller_interface::CallbackReturn
EefTeleopController::on_activate( const rclcpp_lifecycle::State & /*previous_state*/ )
{
  reset_pose_.store( true );
  hold_requested_.store( false );
  hold_mode_ = false;
  hold_sample_.set( HoldSample{} );
  hold_sample_copy_ = HoldSample{};
  positions_read_ = false;
  missed_reads_ = 0;
  max_missed_reads_ =
      std::max( 1, static_cast<int>( std::ceil( kMaxMissedReadTime * get_update_rate() ) ) );
  move_tool_center_.store( false );
  twist_box_.set( Twist{} );
  twist_cmd_ = Twist{};
  // Sized here, so the update thread copies without allocating
  const JointVelocity no_velocity{ Eigen::VectorXd::Zero( dof_ ), SteadyTime{} };
  for ( JointVelocityBox *box : { &joint_cmd_box_, &nullspace_cmd_box_ } ) {
    box->set( no_velocity );
  }
  joint_cmd_ = no_velocity;
  nullspace_cmd_ = no_velocity;
  stats_accumulator_.reset( get_node()->now() );

  auto indices = []( const std::map<std::string, size_t> &map,
                     const std::vector<std::string> &joints, const std::string &suffix ) {
    std::vector<int> out;
    for ( const auto &joint : joints ) {
      const auto it = map.find( joint + suffix );
      out.push_back( it == map.end() ? -1 : static_cast<int>( it->second ) );
    }
    return out;
  };
  arm_position_state_ = indices( state_interface_map_, arm_joint_names_, "/position" );
  collision_position_state_ = indices( state_interface_map_, collision_joint_names_, "/position" );
  arm_command_ = indices( cmd_interface_map_, arm_joint_names_, "" );
  command_.joint_velocity = Eigen::VectorXd::Zero( dof_ );
  command_.nullspace_velocity = Eigen::VectorXd::Zero( dof_ );

  std_msgs::msg::Bool enabled;
  enabled.data = true;
  rt_enabled_pub_->try_publish( enabled );
  initialized_ = true;
  RCLCPP_INFO( get_node()->get_logger(), "Controller activated" );
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn
EefTeleopController::on_deactivate( const rclcpp_lifecycle::State & /*previous_state*/ )
{
  initialized_ = false;
  std_msgs::msg::Bool enabled;
  enabled.data = false;
  rt_enabled_pub_->try_publish( enabled );
  RCLCPP_INFO( get_node()->get_logger(), "Controller deactivated" );
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::return_type EefTeleopController::update( const rclcpp::Time &time,
                                                               const rclcpp::Duration &period )
{
  if ( !initialized_ ) {
    return controller_interface::return_type::OK;
  }
  // A stalled cycle, e.g. a paused sim, must not turn into one large step
  const unsigned rate = get_update_rate();
  const double dt = rate > 0 ? std::min( period.seconds(), 2.0 / rate ) : period.seconds();
  if ( dt <= 0.0 ) {
    return controller_interface::return_type::OK;
  }

  // Does not block on a parameter callback, a busy listener delivers the update next cycle
  if ( param_listener_->try_update_params( params_ ) ) {
    stepper_->config() = stepperConfig();
    stepper_->limiter().config() = limiterConfig();
  }

  auto read = [this]( int index ) {
    return index < 0 ? std::nullopt : state_interfaces_[static_cast<size_t>( index )].get_optional();
  };
  // A missing value is lock contention and keeps the last reading. A broken position would be
  // commanded back to the arm.
  bool missing = false;
  auto read_position = [&]( int index, const std::string &joint, double &value ) {
    const auto state = read( index );
    if ( state.has_value() && std::isfinite( state.value() ) ) {
      value = state.value();
      return true;
    }
    if ( !state.has_value() && index >= 0 ) {
      missing = true;
      return true;
    }
    RCLCPP_ERROR( get_node()->get_logger(), "Position of %s is %s", joint.c_str(),
                  state.has_value() ? "not finite" : "not claimed" );
    return false;
  };
  for ( int i = 0; i < dof_; ++i ) {
    const auto joint = static_cast<size_t>( i );
    if ( !read_position( arm_position_state_[joint], arm_joint_names_[joint], q_current_( i ) ) ) {
      return controller_interface::return_type::ERROR;
    }
  }
  for ( size_t i = 0; i < collision_joint_names_.size(); ++i ) {
    if ( !read_position( collision_position_state_[i], collision_joint_names_[i],
                         q_collision_joints_( static_cast<int>( i ) ) ) ) {
      return controller_interface::return_type::ERROR;
    }
  }
  missed_reads_ = missing ? missed_reads_ + 1 : 0;
  if ( missed_reads_ > max_missed_reads_ ) {
    RCLCPP_ERROR( get_node()->get_logger(), "No joint position reading for %d cycles", missed_reads_ );
    return controller_interface::return_type::ERROR;
  }
  if ( missing && !positions_read_ ) {
    // Nothing to keep yet, the next cycle starts from a full reading
    RCLCPP_WARN_THROTTLE( get_node()->get_logger(), *get_node()->get_clock(), 1000,
                          "Joint positions locked by the hardware, waiting" );
    return controller_interface::return_type::OK;
  }
  positions_read_ = positions_read_ || !missing;
  if ( !collision_joint_names_.empty() ) {
    backend_->setJointPositions( collision_joint_slots_, q_collision_joints_ );
  }

  if ( reset_pose_.exchange( false ) ) {
    stepper_->reset( q_current_ );
  }

  tool_offset_request_.try_set( [this]( std::optional<Eigen::Isometry3d> &request ) {
    if ( request ) {
      tool_offset_ = *request;
      request.reset();
    }
  } );

  // Command age on the steady clock, the update time may jump or come from another clock
  buildCommand( std::chrono::steady_clock::now(), dt, command_ );
  const StepCommand &command = command_;
  const StepResult &r = stepper_->step( command, q_current_, dt );

  if ( r.fallback ) {
    RCLCPP_WARN_THROTTLE( get_node()->get_logger(), *get_node()->get_clock(), 2000,
                          "Step QP infeasible, braking" );
  }
  if ( r.relaxed_rows != 0 ) {
    RCLCPP_WARN_THROTTLE( get_node()->get_logger(), *get_node()->get_clock(), 2000,
                          "Step QP infeasible, violating the%s%s rows as little as possible",
                          r.relaxed_rows & StepResult::COLLISION_ROWS ? " collision" : "",
                          r.relaxed_rows & StepResult::LIMIT_ROWS ? " torque/manipulability" : "" );
  }

  if ( velocity_output_ ) {
    // The hardware integrates open loop, so lag and sag would otherwise accumulate
    velocity_command_ =
        stepper_->velocity() + params_.position_feedback_gain * ( stepper_->anchor() - q_current_ );
    velocity_command_ = velocity_command_.cwiseMax( -velocity_limits_ ).cwiseMin( velocity_limits_ );
  }
  if ( !writeCommands( velocity_output_ ? velocity_command_ : stepper_->command() ) ) {
    return controller_interface::return_type::ERROR;
  }

  solver_status_msg_ = SolverStatusMsg{};
  solver_status_msg_.header.stamp = time;
  solver_status_msg_.hold_mode = hold_mode_;
  solver_status_msg_.solved = r.solved;
  solver_status_msg_.fallback = r.fallback;
  solver_status_msg_.error_norm = r.error_norm;
  solver_status_msg_.solve_time_us = r.solve_time_us;
  solver_status_msg_.step_time_us = r.step_time_us;
  solver_status_msg_.task_us = r.task_us;
  solver_status_msg_.collision_us = r.collision_us;
  solver_status_msg_.torque_us = r.torque_us;
  solver_status_msg_.qp_us = r.qp_us;
  solver_status_msg_.manipulability = r.manipulability;
  solver_status_msg_.goal_error_norm = r.goal_error_norm;
  solver_status_msg_.nullspace_speed = command.nullspace_velocity.norm();
  solver_status_msg_.min_collision_distance = r.min_collision_distance;
  solver_status_msg_.relaxed_rows = r.relaxed_rows;

  if ( params_.publish_goal_pose && rt_goal_pose_pub_->can_publish() ) {
    goal_pose_msg_.header.frame_id = params_.base_frame;
    goal_pose_msg_.header.stamp = time;
    goal_pose_msg_.pose = tf2::toMsg( stepper_->goalPose() * tool_offset_ );
    rt_goal_pose_pub_->try_publish( goal_pose_msg_ );
  }

  if ( backend_->hasCollision() ) {
    sampleCollisionMarkers( r, time );
  }

  rt_solver_status_pub_->try_publish( solver_status_msg_ );
  if ( stats_accumulator_.record( solver_status_msg_, time ) ) {
    rt_solver_stats_pub_->try_publish( stats_accumulator_.lastWindow() );
  }
  return controller_interface::return_type::OK;
}

void EefTeleopController::freshVelocity( JointVelocityBox &box, JointVelocity &copy, SteadyTime now,
                                         Eigen::VectorXd &velocity ) const
{
  // A box held by a callback leaves the copy of the last cycle
  box.try_get( [&copy]( const JointVelocity &cmd ) {
    copy.velocity = cmd.velocity;
    copy.stamp = cmd.stamp;
  } );
  if ( isStale( copy.stamp, now ) ) {
    velocity.setZero( dof_ );
  } else {
    velocity = copy.velocity;
  }
}

void EefTeleopController::buildCommand( SteadyTime now, double dt, StepCommand &command )
{
  command.kind = StepCommand::Kind::STOP;
  command.linear.setZero();
  command.angular.setZero();
  command.tool_offset = tool_offset_;
  command.pose.setIdentity();
  command.task_mask = { true, true, true, true, true, true };
  command.mask_frame.setIdentity();
  command.nullspace_velocity.setZero( dof_ );

  // Joint jogging takes precedence. The twist path needs no reset afterwards, its goal
  // always starts from the last command.
  freshVelocity( joint_cmd_box_, joint_cmd_, now, command.joint_velocity );
  if ( command.joint_velocity.cwiseAbs().maxCoeff() > 0.0 ) {
    command.kind = StepCommand::Kind::JOINT;
    return;
  }

  freshVelocity( nullspace_cmd_box_, nullspace_cmd_, now, command.nullspace_velocity );

  if ( !hold_requested_.load() ) {
    hold_mode_ = false;
  } else {
    if ( const auto latest = hold_sample_.try_get() ) {
      hold_sample_copy_ = *latest;
    }
    const HoldSample &sample = hold_sample_copy_;
    // Without a fresh transform the held pose is unknown in the base frame. A stamp up to
    // cmd_timeout ahead is a clock offset to the machine that sent it.
    if ( isStale( sample.stamp, now ) ||
         sample.stamp - now > std::chrono::duration<double>( params_.cmd_timeout ) ) {
      return;
    }
    if ( !hold_mode_ ) {
      hold_mode_ = true;
      hold_pose_world_ = sample.base_from_world.inverse() * stepper_->goalPose();
      hold_target_ = stepper_->goalPose();
    }
    moveHoldTarget( sample.base_from_world * hold_pose_world_, dt );
    command.kind = StepCommand::Kind::POSE;
    command.pose = hold_target_;
    return;
  }

  // A box held by the callback leaves the copy of the last cycle
  if ( const auto latest = twist_box_.try_get() ) {
    twist_cmd_ = *latest;
  }
  const Twist &twist = twist_cmd_;

  // Brake instead of executing a stale command from a dead commander
  if ( isStale( twist.stamp, now ) ) {
    return;
  }

  const bool all_nan = std::none_of( twist.task_mask.begin(), twist.task_mask.end(),
                                     []( bool active ) { return active; } );
  if ( all_nan ) {
    command.kind = StepCommand::Kind::OPTIMIZE;
  } else if ( !twist.linear.isZero() || !twist.angular.isZero() || shapesTwist() ) {
    // The twist arrives in tip axes, it acts on the tool center in tool axes
    const Eigen::Matrix3d tool_from_tip = tool_offset_.linear().transpose();
    if ( move_tool_center_.load() ) {
      // The twist moves the tool center, the arm holds
      tool_offset_ = tool_offset_ *
                     twistStep( tool_from_tip * twist.linear, tool_from_tip * twist.angular, dt );
      command.tool_offset = tool_offset_;
      return;
    }
    command.kind = StepCommand::Kind::TWIST;
    command.linear = tool_from_tip * twist.linear;
    command.angular = tool_from_tip * twist.angular;
    command.task_mask = twist.task_mask;
    command.mask_frame = twist.frame;
  }
}

void EefTeleopController::moveHoldTarget( const Eigen::Isometry3d &goal, double dt )
{
  const Eigen::Vector3d travel = goal.translation() - hold_target_.translation();
  const Eigen::AngleAxisd turn( goal.linear() * hold_target_.linear().transpose() );
  // Uniformly, so the target stays on the straight path to the goal
  const double scale = std::min( { 1.0, params_.hold_mode.max_linear_speed * dt / travel.norm(),
                                   params_.hold_mode.max_angular_speed * dt / turn.angle() } );
  hold_target_.translation() += scale * travel;
  hold_target_.linear() =
      Eigen::AngleAxisd( scale * turn.angle(), turn.axis() ) * hold_target_.linear();
}

void EefTeleopController::sampleHoldTransform()
{
  if ( !hold_requested_.load() ) {
    return;
  }
  geometry_msgs::msg::TransformStamped tf;
  try {
    tf = tf_buffer_->lookupTransform( base_frame_, hold_frame_, tf2::TimePointZero );
  } catch ( const tf2::TransformException &ex ) {
    RCLCPP_WARN_THROTTLE( get_node()->get_logger(), *get_node()->get_clock(), 1000,
                          "Hold mode TF lookup failed: %s", ex.what() );
    return;
  }
  const rclcpp::Time tf_time( tf.header.stamp, get_node()->get_clock()->get_clock_type() );
  // A chain of static transforms has stamp 0 and never ages
  const double age = tf_time.nanoseconds() == 0 ? 0.0 : ( get_node()->now() - tf_time ).seconds();
  const double timeout = param_listener_->get_params().cmd_timeout;
  if ( std::abs( age ) > timeout ) {
    RCLCPP_WARN_THROTTLE( get_node()->get_logger(), *get_node()->get_clock(), 1000,
                          "Hold mode transform from %s to %s is %.3f s old, braking",
                          hold_frame_.c_str(), base_frame_.c_str(), age );
  }
  HoldSample sample;
  sample.base_from_world = tf2::transformToEigen( tf.transform );
  // The TF stamp on the steady clock, so the update thread ages it without the ROS clock
  sample.stamp = std::chrono::steady_clock::now() -
                 std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                     std::chrono::duration<double>( age ) );
  hold_sample_.set( sample );
}

bool EefTeleopController::writeCommands( const Eigen::VectorXd &values )
{
  if ( !values.allFinite() ) {
    RCLCPP_ERROR( get_node()->get_logger(), "Joint command is not finite, not writing it" );
    return false;
  }
  for ( int i = 0; i < dof_; ++i ) {
    const int index = arm_command_[static_cast<size_t>( i )];
    if ( index >= 0 ) {
      (void)command_interfaces_[static_cast<size_t>( index )].set_value( values( i ) );
    }
  }
  return true;
}

void EefTeleopController::initCollisionMarkers()
{
  using visualization_msgs::msg::Marker;
  std::vector<capsule_collision::FclCollisionProvider::WorldCapsule> capsules;
  backend_->collisionCapsules( capsules );
  const std::size_t max_pairs = backend_->maxCollisionPairs();
  marker_sample_.set( [&]( MarkerSample &sample ) {
    sample = MarkerSample();
    sample.pairs.reserve( max_pairs );
    sample.capsules = capsules;
  } );

  auto &markers = marker_msg_.markers;
  markers.assign( 1 + 2 * capsules.size(), Marker() );
  for ( auto &m : markers ) {
    m.header.frame_id = root_frame_;
    m.pose.orientation.w = 1.0;
  }
  markers[0].ns = "collision_pairs";
  markers[0].type = Marker::LINE_LIST;
  markers[0].scale.x = 0.005;
  for ( std::size_t c = 0; c < capsules.size(); ++c ) {
    Marker &body = markers[1 + 2 * c];
    Marker &ends = markers[2 + 2 * c];
    body.ns = "capsules";
    body.type = Marker::CYLINDER;
    ends.ns = "capsule_ends";
    ends.type = Marker::SPHERE_LIST;
    ends.points.resize( 2 );
    for ( Marker *m : { &body, &ends } ) {
      m->id = static_cast<int>( c );
      m->color.r = 0.2f;
      m->color.g = 0.6f;
      m->color.b = 1.0f;
      m->color.a = 0.3f;
    }
  }
}

void EefTeleopController::sampleCollisionMarkers( const StepResult &result, const rclcpp::Time &time )
{
  constexpr std::int64_t kMarkerPeriodNs = 40'000'000;
  const bool show = params_.collision.publish_markers;
  if ( !show && !marker_sample_shown_ ) {
    return;
  }
  const std::int64_t elapsed = time.nanoseconds() - last_marker_sample_ns_;
  if ( show && elapsed >= 0 && elapsed < kMarkerPeriodNs ) {
    return;
  }
  // Two captured pointers fit std::function's local storage, so try_set does not allocate
  struct Input {
    const StepResult &result;
    const rclcpp::Time &time;
    bool show;
    double safety;
    double span;
  } in{ result, time, show, params_.collision.safety_distance,
        params_.collision.activation_distance - params_.collision.safety_distance };
  const bool sampled = marker_sample_.try_set( [this, &in]( MarkerSample &sample ) {
    sample.show = in.show;
    sample.stamp = in.time;
    sample.pairs.clear();
    if ( !in.show ) {
      return;
    }
    for ( const auto &pair : in.result.collision_pairs ) {
      sample.pairs.push_back( { pair.point_a, pair.point_b,
                                std::clamp( ( pair.distance - in.safety ) / in.span, 0.0, 1.0 ) } );
    }
    backend_->collisionCapsules( sample.capsules );
  } );
  if ( sampled ) {
    marker_sample_shown_ = show;
    last_marker_sample_ns_ = time.nanoseconds();
  }
}

void EefTeleopController::publishCollisionMarkers()
{
  using visualization_msgs::msg::Marker;
  marker_sample_.get( [this]( const MarkerSample &sample ) { marker_sample_copy_ = sample; } );
  const MarkerSample &sample = marker_sample_copy_;
  if ( !sample.show && !markers_shown_ ) {
    return;
  }
  auto &markers = marker_msg_.markers;
  for ( auto &m : markers ) {
    m.header.stamp = sample.stamp;
    m.action = sample.show ? Marker::ADD : Marker::DELETE;
  }
  if ( sample.pairs.empty() ) {
    markers[0].action = Marker::DELETE;
  }
  markers[0].points.clear();
  markers[0].colors.clear();
  for ( const auto &pair : sample.pairs ) {
    // Red at the safety distance, yellow at the activation distance
    std_msgs::msg::ColorRGBA color;
    color.r = 1.0f;
    color.g = static_cast<float>( pair.closeness );
    color.a = 1.0f;
    for ( const Eigen::Vector3d &p : { pair.point_a, pair.point_b } ) {
      markers[0].points.push_back( tf2::toMsg( p ) );
      markers[0].colors.push_back( color );
    }
  }

  for ( std::size_t c = 0; c < sample.capsules.size(); ++c ) {
    const auto &cap = sample.capsules[c];
    const Eigen::Vector3d axis = cap.p1 - cap.p0;
    const double diameter = 2.0 * cap.radius;
    Marker &body = markers[1 + 2 * c];
    body.pose.position = tf2::toMsg( Eigen::Vector3d( 0.5 * ( cap.p0 + cap.p1 ) ) );
    body.pose.orientation = tf2::toMsg(
        axis.norm() > 1e-9 ? Eigen::Quaterniond::FromTwoVectors( Eigen::Vector3d::UnitZ(), axis )
                           : Eigen::Quaterniond::Identity() );
    body.scale.x = body.scale.y = diameter;
    body.scale.z = axis.norm();
    Marker &ends = markers[2 + 2 * c];
    ends.points[0] = tf2::toMsg( cap.p0 );
    ends.points[1] = tf2::toMsg( cap.p1 );
    ends.scale.x = ends.scale.y = ends.scale.z = diameter;
  }
  marker_pub_->publish( marker_msg_ );
  markers_shown_ = sample.show;
}

MotionLimiterConfig EefTeleopController::limiterConfig() const
{
  MotionLimiterConfig cfg;
  cfg.velocity_limits = velocity_limits_;
  cfg.acceleration_limits = acceleration_limits_;
  cfg.accel_enabled = params_.acceleration_limits_enabled;
  cfg.brake_safety_factor = params_.acceleration_brake_safety_factor;
  cfg.pos_lower = backend_->jointLowerLimits();
  cfg.pos_upper = backend_->jointUpperLimits();
  return cfg;
}

StepperConfig EefTeleopController::stepperConfig() const
{
  StepperConfig cfg;
  cfg.exit_tolerance = params_.ik.exit_tolerance;
  cfg.lambda_squared = params_.ik.lambda_squared;
  cfg.max_tracking_error = params_.max_tracking_error;
  cfg.smoothing_factor = params_.smoothing_factor;
  cfg.damping_velocity = params_.damping.velocity;
  cfg.damping_acceleration = params_.damping.acceleration;
  cfg.twist_linear_acceleration = params_.twist_limits.linear_acceleration;
  cfg.twist_angular_acceleration = params_.twist_limits.angular_acceleration;
  cfg.nullspace_weight = params_.nullspace.weight;
  cfg.collision_avoidance = params_.collision.avoidance;
  cfg.collision_safety_distance = params_.collision.safety_distance;
  cfg.collision_activation_distance = params_.collision.activation_distance;
  cfg.collision_approach_time = params_.collision.approach_time;
  cfg.torque_limits = torque_limits_;
  cfg.torque_approach_time = params_.torque_limits.approach_time;
  cfg.manipulability_floor = params_.manipulability.floor;
  cfg.manipulability_approach_time = params_.manipulability.approach_time;
  cfg.optimize.max_fk_calls = params_.optimize.max_fk_calls;
  cfg.optimize.step_size = params_.optimize.step_size;
  cfg.optimize_interpolation_speed = params_.optimize.interpolation_speed;
  return cfg;
}

} // namespace eef_teleop_controller

PLUGINLIB_EXPORT_CLASS( eef_teleop_controller::EefTeleopController,
                        controller_interface::ControllerInterface )
