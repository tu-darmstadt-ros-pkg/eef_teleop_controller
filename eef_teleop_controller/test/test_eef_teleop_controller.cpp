// Pinocchio fwd header must come first
#include <pinocchio/fwd.hpp>

#include "alloc_counter.hpp"
#include "test_helpers.hpp"

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "halley_ik/core/twist_error.hpp"

#include <lifecycle_msgs/msg/state.hpp>
#include <tf2_eigen/tf2_eigen.hpp>

#include <functional>
#include <future>
#include <limits>
#include <mutex>
#include <thread>

using Controller = eef_teleop_controller::EefTeleopController;
using eef_teleop_controller::SolverStatusMsg;

class EefTeleopControllerTest : public ::testing::Test
{
protected:
  static constexpr unsigned int kUpdateRate = 100;
  static constexpr double kDt = 0.01; // 100 Hz

  std::vector<std::string> arm_joints_{ "arm_joint_1", "arm_joint_2", "arm_joint_3", "arm_joint_4",
                                        "arm_joint_5", "arm_joint_6", "arm_joint_7" };

  std::shared_ptr<Controller> controller_;

  std::vector<std::shared_ptr<hardware_interface::CommandInterface>> cmd_ifaces_;
  std::vector<std::shared_ptr<hardware_interface::StateInterface>> state_ifaces_;

  void SetUp() override { controller_ = std::make_shared<Controller>(); }

  void TearDown() override
  {
    if ( controller_ ) {
      controller_->command_interfaces_.clear();
      controller_->state_interfaces_.clear();
    }
    cmd_ifaces_.clear();
    state_ifaces_.clear();
    controller_.reset();
    rtest::StaticMocksRegistry::instance().reset();
  }

  void initController( const std::vector<rclcpp::Parameter> &extra = {},
                       const std::string &urdf = test_helpers::loadPackageFile(
                           "capsule_collision", "test/urdf/athena_arm_simplified.urdf" ) )
  {

    controller_interface::ControllerInterfaceParams params;
    params.controller_name = "test_ctrl";
    params.robot_description = urdf;
    params.update_rate = kUpdateRate;
    params.controller_manager_update_rate = kUpdateRate;
    params.node_namespace = "";

    std::vector<rclcpp::Parameter> overrides = {
        rclcpp::Parameter( "arm_joints", arm_joints_ ),
        rclcpp::Parameter( "base_frame", std::string( "base_link" ) ),
        rclcpp::Parameter( "tip_frame", std::string( "arm_end_link" ) ),
        rclcpp::Parameter( "publish_goal_pose", false ),
        rclcpp::Parameter( "collision.avoidance", false ),
        rclcpp::Parameter( "acceleration_limits_enabled", false ),
    };
    overrides.insert( overrides.end(), extra.begin(), extra.end() );

    rclcpp::NodeOptions opts;
    opts.parameter_overrides( overrides );
    params.node_options = opts;

    auto result = controller_->init( params );
    ASSERT_EQ( result, controller_interface::return_type::OK );
  }

  void configureController()
  {
    rclcpp_lifecycle::State unconfigured( lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED,
                                          "unconfigured" );
    auto cb = controller_->on_configure( unconfigured );
    ASSERT_EQ( cb, controller_interface::CallbackReturn::SUCCESS );
  }

  void setupHardwareInterfaces()
  {
    cmd_ifaces_.clear();
    state_ifaces_.clear();

    for ( const auto &joint : arm_joints_ ) {
      cmd_ifaces_.push_back( std::make_shared<hardware_interface::CommandInterface>(
          joint, "position", "double", "0.0" ) );
      state_ifaces_.push_back( std::make_shared<hardware_interface::StateInterface>(
          joint, "position", "double", "0.0" ) );
    }

    // The controller manager calls these to fill the interface index maps
    controller_->command_interface_configuration();
    controller_->state_interface_configuration();

    controller_->command_interfaces_.clear();
    controller_->state_interfaces_.clear();

    for ( auto &ci : cmd_ifaces_ ) {
      controller_->command_interfaces_.emplace_back( ci, []() { } );
    }
    for ( auto &si : state_ifaces_ ) { controller_->state_interfaces_.emplace_back( si ); }
  }

  void activateController()
  {
    rclcpp_lifecycle::State inactive( lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE,
                                      "inactive" );
    auto cb = controller_->on_activate( inactive );
    ASSERT_EQ( cb, controller_interface::CallbackReturn::SUCCESS );
  }

  void deactivateController()
  {
    rclcpp_lifecycle::State active( lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE, "active" );
    auto cb = controller_->on_deactivate( active );
    ASSERT_EQ( cb, controller_interface::CallbackReturn::SUCCESS );
  }

  controller_interface::return_type callUpdate()
  {
    rclcpp::Duration period( std::chrono::milliseconds( 10 ) );
    return controller_->update( controller_->get_node()->now(), period );
  }

  Eigen::VectorXd command() const { return controller_->stepper_->command(); }
  const Eigen::Isometry3d &goalPose() const { return controller_->stepper_->goalPose(); }

  /// Perfect position tracking: the measured state follows the last command
  void followCommand() { setAllJointStates( command() ); }

  void setAllJointStates( const Eigen::VectorXd &q )
  {
    for ( int i = 0; i < q.size() && i < static_cast<int>( arm_joints_.size() ); ++i ) {
      setHwState( static_cast<size_t>( i ), q( i ) );
    }
  }

  void setHwState( size_t i, double value ) { EXPECT_TRUE( state_ifaces_[i]->set_value( value ) ); }

  void setHwCommands( double value )
  {
    for ( auto &ci : cmd_ifaces_ ) { EXPECT_TRUE( ci->set_value( value ) ); }
  }

  double hwCommand( size_t i ) const { return cmd_ifaces_[i]->get_optional().value(); }

  Eigen::Isometry3d getFK( const Eigen::VectorXd &q )
  {
    return controller_->backend_->forwardKinematics( q );
  }

  /// Fresh command so the cmd_timeout check does not discard it
  void setTwist( const Eigen::Vector3d &linear, const Eigen::Vector3d &angular )
  {
    eef_teleop_controller::Twist twist;
    twist.linear = linear;
    twist.angular = angular;
    twist.stamp = std::chrono::steady_clock::now();
    controller_->twist_box_.set( twist );
  }
};

TEST_F( EefTeleopControllerTest, OnInitSucceeds )
{
  initController();
  EXPECT_TRUE( controller_->param_listener_ != nullptr );
}

TEST_F( EefTeleopControllerTest, OnConfigureSucceeds )
{
  initController();
  configureController();
  EXPECT_EQ( controller_->dof_, 7 );
  EXPECT_EQ( controller_->arm_joint_names_.size(), 7u );
  EXPECT_EQ( controller_->backend_->dof(), 7 );
}

TEST_F( EefTeleopControllerTest, OnConfigureFailsEmptyJoints )
{
  arm_joints_ = {};

  controller_interface::ControllerInterfaceParams params;
  params.controller_name = "test_ctrl";
  params.robot_description =
      test_helpers::loadPackageFile( "capsule_collision", "test/urdf/athena_arm_simplified.urdf" );
  params.update_rate = kUpdateRate;
  params.controller_manager_update_rate = kUpdateRate;

  rclcpp::NodeOptions opts;
  opts.parameter_overrides( {
      rclcpp::Parameter( "arm_joints", std::vector<std::string>{} ),
      rclcpp::Parameter( "base_frame", std::string( "base_link" ) ),
      rclcpp::Parameter( "tip_frame", std::string( "arm_end_link" ) ),
      rclcpp::Parameter( "publish_goal_pose", false ),
  } );
  params.node_options = opts;
  controller_->init( params );

  rclcpp_lifecycle::State unconfigured( lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED,
                                        "unconfigured" );
  auto cb = controller_->on_configure( unconfigured );
  EXPECT_EQ( cb, controller_interface::CallbackReturn::ERROR );
}

TEST_F( EefTeleopControllerTest, RepeatedActivateDeactivate )
{
  initController();
  configureController();
  setupHardwareInterfaces();

  for ( int cycle = 0; cycle < 3; ++cycle ) {
    activateController();

    auto ret = callUpdate();
    EXPECT_EQ( ret, controller_interface::return_type::OK ) << "Cycle " << cycle << ": update failed";

    deactivateController();
  }
}

TEST_F( EefTeleopControllerTest, ZeroTwistHoldsPosition )
{
  initController();
  configureController();
  setupHardwareInterfaces();
  activateController();

  callUpdate();

  Eigen::VectorXd cmd_before( 7 );
  for ( int i = 0; i < 7; ++i ) { cmd_before( i ) = hwCommand( static_cast<size_t>( i ) ); }

  for ( int i = 0; i < 10; ++i ) { callUpdate(); }

  for ( int i = 0; i < 7; ++i ) {
    EXPECT_NEAR( hwCommand( static_cast<size_t>( i ) ), cmd_before( i ), 1e-8 )
        << "Joint " << i << " changed with zero twist";
  }
}

TEST_F( EefTeleopControllerTest, LinearTwistMovesEEF )
{
  initController();
  configureController();
  setupHardwareInterfaces();
  activateController();

  callUpdate();

  Eigen::Isometry3d pose_before = goalPose();

  setTwist( Eigen::Vector3d( 0.1, 0.0, 0.0 ), Eigen::Vector3d::Zero() );

  for ( int i = 0; i < 5; ++i ) { callUpdate(); }

  Eigen::Isometry3d pose_after = goalPose();
  double dist = ( pose_after.translation() - pose_before.translation() ).norm();
  EXPECT_GT( dist, 1e-4 ) << "EEF did not move with linear twist";
}

TEST_F( EefTeleopControllerTest, AngularTwistRotatesEEF )
{
  initController();
  configureController();
  setupHardwareInterfaces();
  activateController();

  callUpdate();

  Eigen::Quaterniond rot_before( goalPose().rotation() );

  setTwist( Eigen::Vector3d::Zero(), Eigen::Vector3d( 0.0, 0.0, 0.5 ) );

  for ( int i = 0; i < 5; ++i ) { callUpdate(); }

  Eigen::Quaterniond rot_after( goalPose().rotation() );
  double angle_diff = rot_before.angularDistance( rot_after );
  EXPECT_GT( angle_diff, 1e-4 ) << "EEF did not rotate with angular twist";
}

TEST_F( EefTeleopControllerTest, VelocityLimitsRespected )
{
  initController();
  configureController();
  setupHardwareInterfaces();
  activateController();

  callUpdate();

  setTwist( Eigen::Vector3d( 1.0, 0.0, 0.0 ), Eigen::Vector3d::Zero() );

  Eigen::VectorXd q_before = controller_->q_current_;

  callUpdate();

  for ( int i = 0; i < 7; ++i ) {
    double delta = std::abs( command()( i ) - q_before( i ) );
    double max_delta = controller_->velocity_limits_( i ) * kDt;
    EXPECT_LE( delta, max_delta + 1e-10 )
        << "Joint " << i << ": delta=" << delta << " > max_delta=" << max_delta;
  }
}

TEST_F( EefTeleopControllerTest, DynamicLimitsComputedCorrectly )
{
  initController();
  configureController();

  Eigen::VectorXd q = Eigen::VectorXd::Zero( 7 );
  Eigen::VectorXd dyn_lower( 7 ), dyn_upper( 7 );

  controller_->stepper_->limiter().computeWindow( q, Eigen::VectorXd::Zero( 7 ), kDt, dyn_lower,
                                                  dyn_upper );

  for ( int i = 0; i < 7; ++i ) {
    double window = controller_->velocity_limits_( i ) * kDt;
    double expected_lower =
        std::max( controller_->backend_->jointLowerLimits()( i ), q( i ) - window );
    double expected_upper =
        std::min( controller_->backend_->jointUpperLimits()( i ), q( i ) + window );
    EXPECT_DOUBLE_EQ( dyn_lower( i ), expected_lower ) << "Joint " << i << " dynamic lower limit";
    EXPECT_DOUBLE_EQ( dyn_upper( i ), expected_upper ) << "Joint " << i << " dynamic upper limit";
  }
}

TEST_F( EefTeleopControllerTest, VelocityLimitsParsedFromURDF )
{
  initController();
  configureController();

  // All joints in the test URDF have velocity=6.5
  for ( int i = 0; i < 7; ++i ) {
    EXPECT_DOUBLE_EQ( controller_->velocity_limits_( i ), 6.5 ) << "Joint " << i << " velocity limit";
  }
}

class JointCommandTest : public EefTeleopControllerTest
{
protected:
  void setJointCommand( const std::string &topic_member, const Eigen::VectorXd &v,
                        eef_teleop_controller::SteadyTime stamp = std::chrono::steady_clock::now() )
  {
    auto &box =
        topic_member == "joint" ? controller_->joint_cmd_box_ : controller_->nullspace_cmd_box_;
    box.set( eef_teleop_controller::JointVelocity{ v, stamp } );
  }
};

TEST_F( JointCommandTest, NullspaceBiasMovesJointsButNotTheTool )
{
  initController();
  configureController();
  setupHardwareInterfaces();
  activateController();
  callUpdate();

  const Eigen::Isometry3d pose_before = getFK( command() );
  const Eigen::VectorXd q_before = command();
  Eigen::VectorXd bias = Eigen::VectorXd::Zero( 7 );
  bias( 2 ) = 0.5;
  for ( int i = 0; i < 20; ++i ) {
    setJointCommand( "nullspace", bias );
    callUpdate();
    followCommand();
  }

  EXPECT_GT( ( command() - q_before ).norm(), 0.02 ) << "No nullspace motion";
  const auto error = halley_ik::computeTwistError( pose_before, getFK( command() ) );
  EXPECT_LT( error.norm(), 2e-3 ) << "Tool moved by " << error.norm();
}

TEST_F( JointCommandTest, NullspaceBiasRespectsVelocityLimits )
{
  initController();
  configureController();
  setupHardwareInterfaces();
  activateController();
  callUpdate();

  setTwist( Eigen::Vector3d( 0.01, 0.0, 0.0 ), Eigen::Vector3d::Zero() );
  setJointCommand( "nullspace", Eigen::VectorXd::Constant( 7, 50.0 ) );
  const Eigen::VectorXd q_before = command();
  callUpdate();

  for ( int i = 0; i < 7; ++i ) {
    EXPECT_LE( std::abs( command()( i ) - q_before( i ) ), controller_->velocity_limits_( i ) * kDt + 1e-9 )
        << "Joint " << i;
  }
}

TEST_F( JointCommandTest, JointCommandJogsSingleJoints )
{
  initController();
  configureController();
  setupHardwareInterfaces();
  activateController();
  callUpdate();

  const Eigen::VectorXd q_before = command();
  Eigen::VectorXd jog = Eigen::VectorXd::Zero( 7 );
  jog( 3 ) = 0.4;
  // A twist at the same time is ignored, joint jogging takes precedence
  setTwist( Eigen::Vector3d( 0.1, 0.0, 0.0 ), Eigen::Vector3d::Zero() );
  for ( int i = 0; i < 10; ++i ) {
    setJointCommand( "joint", jog );
    callUpdate();
    followCommand();
  }

  Eigen::VectorXd moved = command() - q_before;
  EXPECT_NEAR( moved( 3 ), 0.4 * 10 * kDt, 1e-3 );
  moved( 3 ) = 0.0;
  EXPECT_LT( moved.cwiseAbs().maxCoeff(), 1e-6 );
}

TEST_F( JointCommandTest, VelocityOutputWritesTheVelocityOfEachStep )
{
  initController( { rclcpp::Parameter( "interface_type", std::string( "velocity" ) ) } );
  configureController();
  setupHardwareInterfaces();
  activateController();
  callUpdate();
  for ( size_t i = 0; i < 7; ++i ) { EXPECT_EQ( hwCommand( i ), 0.0 ); }

  Eigen::VectorXd jog = Eigen::VectorXd::Zero( 7 );
  jog( 3 ) = 0.4;
  for ( int cycle = 0; cycle < 10; ++cycle ) {
    const Eigen::VectorXd q_before = command();
    setJointCommand( "joint", jog );
    callUpdate();
    followCommand();
    for ( int i = 0; i < 7; ++i ) {
      EXPECT_NEAR( hwCommand( static_cast<size_t>( i ) ), ( command()( i ) - q_before( i ) ) / kDt,
                   1e-9 );
    }
  }
  EXPECT_NEAR( hwCommand( 3 ), 0.4, 1e-3 );
}

TEST_F( JointCommandTest, VelocityOutputPullsALaggingJointBackToItsCommand )
{
  initController( { rclcpp::Parameter( "interface_type", std::string( "velocity" ) ),
                    rclcpp::Parameter( "position_feedback_gain", 5.0 ) } );
  configureController();
  setupHardwareInterfaces();
  activateController();
  callUpdate();

  Eigen::VectorXd sagged = command();
  sagged( 3 ) -= 0.05;
  setAllJointStates( sagged );
  callUpdate();
  for ( size_t i = 0; i < 7; ++i ) { EXPECT_NEAR( hwCommand( i ), i == 3 ? 0.25 : 0.0, 1e-9 ); }
}

TEST_F( JointCommandTest, VelocityOutputFeedbackStaysWithinTheVelocityLimits )
{
  initController( { rclcpp::Parameter( "interface_type", std::string( "velocity" ) ),
                    rclcpp::Parameter( "position_feedback_gain", 20.0 ),
                    rclcpp::Parameter( "velocity_limits", std::vector<double>( 7, 1.0 ) ) } );
  configureController();
  setupHardwareInterfaces();
  activateController();
  callUpdate();

  Eigen::VectorXd lagging = command();
  lagging( 3 ) -= 0.15;
  setAllJointStates( lagging );
  callUpdate();
  EXPECT_DOUBLE_EQ( hwCommand( 3 ), 1.0 );
}

TEST_F( JointCommandTest, StaleJointCommandIsIgnored )
{
  initController();
  configureController();
  setupHardwareInterfaces();
  activateController();
  callUpdate();

  Eigen::VectorXd jog = Eigen::VectorXd::Zero( 7 );
  jog( 0 ) = 0.4;
  setJointCommand( "joint", jog, std::chrono::steady_clock::now() - std::chrono::seconds( 1 ) );
  const Eigen::VectorXd q_before = command();
  callUpdate();
  EXPECT_LT( ( command() - q_before ).cwiseAbs().maxCoeff(), 1e-12 );
}

TEST_F( JointCommandTest, FailedStepQpHoldsAndIsReported )
{
  initController();
  configureController();
  setupHardwareInterfaces();
  activateController();
  callUpdate();
  // In motion, so a step that coasts on differs from the brake
  Eigen::VectorXd jog = Eigen::VectorXd::Zero( 7 );
  jog( 3 ) = 0.4;
  for ( int i = 0; i < 5; ++i ) {
    setJointCommand( "joint", jog );
    callUpdate();
    followCommand();
  }
  ASSERT_FALSE( controller_->solver_status_msg_.fallback );

  // Finite, so the stepper takes it, but the QP Hessian overflows
  controller_->stepper_->config().damping_velocity = std::numeric_limits<double>::max();
  controller_->stepper_->config().damping_acceleration = std::numeric_limits<double>::max();
  setJointCommand( "joint", jog );
  const Eigen::VectorXd q_before = command();
  callUpdate();

  EXPECT_TRUE( controller_->solver_status_msg_.solved );
  EXPECT_TRUE( controller_->solver_status_msg_.fallback );
  // Without acceleration limits the brake stops within the cycle
  EXPECT_LT( ( command() - q_before ).cwiseAbs().maxCoeff(), 1e-12 );
}

TEST_F( EefTeleopControllerTest, HugeTwistMovesWithinTheLimitsWithoutFallback )
{
  initController();
  configureController();
  setupHardwareInterfaces();
  setAllJointStates( ( Eigen::VectorXd( 7 ) << 0.0, 0.6, 0.0, -0.8, 0.0, 0.4, 0.0 ).finished() );
  activateController();
  ASSERT_EQ( callUpdate(), controller_interface::return_type::OK );
  for ( const double speed : { 1e6, 1e300 } ) {
    for ( const bool angular : { false, true } ) {
      const Eigen::Vector3d v( speed, 0.0, 0.0 );
      for ( int i = 0; i < 5; ++i ) {
        const Eigen::VectorXd q_before = command();
        setTwist( angular ? Eigen::Vector3d::Zero() : v, angular ? v : Eigen::Vector3d::Zero() );
        ASSERT_EQ( callUpdate(), controller_interface::return_type::OK );
        followCommand();
        EXPECT_FALSE( controller_->solver_status_msg_.fallback )
            << speed << ( angular ? " rad/s" : " m/s" ) << ", cycle " << i;
        EXPECT_GT( ( command() - q_before ).cwiseAbs().maxCoeff(), 1e-6 ) << "did not move";
        EXPECT_LE( ( ( command() - q_before ).cwiseAbs().array() /
                     ( controller_->velocity_limits_.array() * kDt ) )
                       .maxCoeff(),
                   1.0 + 1e-9 );
      }
    }
  }
}

TEST_F( JointCommandTest, HugeJointCommandMovesAtTheVelocityLimit )
{
  initController();
  configureController();
  setupHardwareInterfaces();
  activateController();
  ASSERT_EQ( callUpdate(), controller_interface::return_type::OK );
  Eigen::VectorXd jog = Eigen::VectorXd::Zero( 7 );
  jog( 3 ) = 1e300;
  for ( int i = 0; i < 5; ++i ) {
    const Eigen::VectorXd q_before = command();
    setJointCommand( "joint", jog );
    ASSERT_EQ( callUpdate(), controller_interface::return_type::OK );
    followCommand();
    EXPECT_FALSE( controller_->solver_status_msg_.fallback );
    Eigen::VectorXd moved = command() - q_before;
    EXPECT_NEAR( moved( 3 ), controller_->velocity_limits_( 3 ) * kDt, 1e-6 );
    moved( 3 ) = 0.0;
    EXPECT_LT( moved.cwiseAbs().maxCoeff(), 1e-9 );
  }
}

TEST_F( JointCommandTest, HugeNullspaceBiasMovesInTheNullspace )
{
  initController();
  configureController();
  setupHardwareInterfaces();
  setAllJointStates( ( Eigen::VectorXd( 7 ) << 0.0, 0.6, 0.0, -0.8, 0.0, 0.4, 0.0 ).finished() );
  activateController();
  ASSERT_EQ( callUpdate(), controller_interface::return_type::OK );
  const Eigen::Isometry3d pose_before = getFK( command() );
  const Eigen::VectorXd q_before = command();
  Eigen::VectorXd bias = Eigen::VectorXd::Zero( 7 );
  bias( 2 ) = 1e300;
  for ( int i = 0; i < 5; ++i ) {
    setJointCommand( "nullspace", bias );
    ASSERT_EQ( callUpdate(), controller_interface::return_type::OK );
    followCommand();
    EXPECT_FALSE( controller_->solver_status_msg_.fallback );
  }
  EXPECT_GT( ( command() - q_before ).norm(), 0.01 ) << "No nullspace motion";
  EXPECT_LT( halley_ik::computeTwistError( pose_before, getFK( command() ) ).norm(), 2e-3 );
}

TEST_F( EefTeleopControllerTest, ResetPoseResetsGoal )
{
  initController();
  configureController();
  setupHardwareInterfaces();
  activateController();

  callUpdate();

  setTwist( Eigen::Vector3d( 0.1, 0.0, 0.0 ), Eigen::Vector3d::Zero() );
  for ( int i = 0; i < 10; ++i ) { callUpdate(); }

  controller_->reset_pose_.store( true );
  controller_->twist_box_.set( eef_teleop_controller::Twist{} );
  callUpdate();

  Eigen::Isometry3d fk_current = getFK( controller_->q_current_ );
  double dist = ( goalPose().translation() - fk_current.translation() ).norm();
  EXPECT_LT( dist, 1e-6 ) << "Goal pose did not reset to FK of current state";
}

TEST_F( EefTeleopControllerTest, SetToolOffsetRejectsInvalidPoses )
{
  initController();
  configureController();
  eef_teleop_controller::SetToolOffsetSrv::Request request;
  eef_teleop_controller::SetToolOffsetSrv::Response response;
  auto expectRejected = [&]() {
    controller_->setToolOffset( request, response );
    EXPECT_FALSE( response.success );
    EXPECT_FALSE( controller_->tool_offset_request_.get().has_value() );
  };
  request.tool_pose.orientation.w = 0.0;
  expectRejected();
  request.tool_pose.orientation.w = 2.0;
  expectRejected();
  request.tool_pose.orientation.w = 1.0;
  request.tool_pose.position.z = std::numeric_limits<double>::quiet_NaN();
  expectRejected();

  request.tool_pose.position.z = 0.15;
  controller_->setToolOffset( request, response );
  EXPECT_TRUE( response.success );
  ASSERT_TRUE( controller_->tool_offset_request_.get().has_value() );
  EXPECT_DOUBLE_EQ( controller_->tool_offset_request_.get()->translation().z(), 0.15 );
}

TEST_F( EefTeleopControllerTest, TwistRotatesAboutTheToolCenter )
{
  initController();
  configureController();
  setupHardwareInterfaces();
  activateController();
  callUpdate();

  // What ~/set_tool_offset hands to the update thread
  Eigen::Isometry3d request = Eigen::Isometry3d::Identity();
  request.translation() = Eigen::Vector3d( 0.0, 0.0, 0.15 );
  controller_->tool_offset_request_.set( std::optional<Eigen::Isometry3d>( request ) );
  callUpdate();

  const Eigen::Isometry3d offset = controller_->tool_offset_;
  const Eigen::Vector3d tcp_before = ( getFK( command() ) * offset ).translation();
  const Eigen::Vector3d tip_before = getFK( command() ).translation();
  setTwist( Eigen::Vector3d::Zero(), Eigen::Vector3d( 0.3, 0.0, 0.0 ) );
  for ( int i = 0; i < 10; ++i ) {
    callUpdate();
    followCommand();
  }

  EXPECT_LT( ( ( getFK( command() ) * offset ).translation() - tcp_before ).norm(), 1e-3 )
      << "tool center moved";
  EXPECT_GT( ( getFK( command() ).translation() - tip_before ).norm(), 1e-3 )
      << "tip did not swing";
}

TEST_F( EefTeleopControllerTest, MoveToolCenterMovesOnlyTheOffset )
{
  initController();
  configureController();
  setupHardwareInterfaces();
  activateController();
  callUpdate();

  controller_->move_tool_center_.store( true );
  const Eigen::VectorXd q_before = command();
  setTwist( Eigen::Vector3d( 0.0, 0.0, 0.1 ), Eigen::Vector3d::Zero() );
  for ( int i = 0; i < 10; ++i ) { callUpdate(); }
  EXPECT_LT( ( command() - q_before ).cwiseAbs().maxCoeff(), 1e-12 );
  EXPECT_NEAR( controller_->tool_offset_.translation().z(), 0.1 * 10 * kDt, 1e-9 );

  controller_->tool_offset_request_.set(
      std::optional<Eigen::Isometry3d>( Eigen::Isometry3d::Identity() ) );
  controller_->move_tool_center_.store( false );
  setTwist( Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero() );
  callUpdate();
  EXPECT_TRUE( controller_->tool_offset_.isApprox( Eigen::Isometry3d::Identity() ) );
}

TEST_F( EefTeleopControllerTest, SmoothingApplied )
{
  initController();
  configureController();
  setupHardwareInterfaces();
  activateController();

  callUpdate();

  controller_->stepper_->config().smoothing_factor = 0.5;

  setTwist( Eigen::Vector3d( 0.1, 0.0, 0.0 ), Eigen::Vector3d::Zero() );

  callUpdate();
  Eigen::VectorXd q_smoothed = command();

  for ( int i = 0; i < 7; ++i ) {
    EXPECT_FALSE( std::isnan( q_smoothed( i ) ) ) << "NaN in smoothed joint " << i;
  }
}

TEST_F( EefTeleopControllerTest, TwistIntegrationCorrect )
{
  initController();
  configureController();
  setupHardwareInterfaces();
  activateController();
  callUpdate();

  const Eigen::Vector3d initial_pos = goalPose().translation();
  const double vx = 0.1;
  setTwist( Eigen::Vector3d( vx, 0.0, 0.0 ), Eigen::Vector3d::Zero() );
  callUpdate();

  const Eigen::Vector3d delta = goalPose().translation() - initial_pos;
  EXPECT_NEAR( delta.norm(), vx * kDt, 1e-5 ) << "Translation magnitude incorrect";
}

TEST_F( EefTeleopControllerTest, ZeroTwistNoChange )
{
  initController();
  configureController();
  setupHardwareInterfaces();
  activateController();
  callUpdate();

  const Eigen::Isometry3d pose_before = goalPose();
  setTwist( Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero() );
  callUpdate();

  EXPECT_LT( ( goalPose().translation() - pose_before.translation() ).norm(), 1e-12 );
}

namespace
{
const double kAccel = 2.0; // rad/s^2

std::vector<rclcpp::Parameter> accelParams()
{
  return { rclcpp::Parameter( "acceleration_limits_enabled", true ),
           rclcpp::Parameter( "acceleration_limits", std::vector<double>( 7, kAccel ) ) };
}
} // namespace

TEST_F( EefTeleopControllerTest, AccelLimitedStartAndStopTrackTheTwist )
{
  initController( accelParams() );
  configureController();
  setupHardwareInterfaces();
  activateController();
  callUpdate();

  const Eigen::Vector3d p0 = getFK( command() ).translation();
  std::vector<Eigen::VectorXd> commands{ command() };
  setTwist( Eigen::Vector3d( 0.2, 0.0, 0.0 ), Eigen::Vector3d::Zero() );
  for ( int i = 0; i < 30; ++i ) {
    callUpdate();
    followCommand();
    commands.push_back( command() );
  }
  // Throttled IK steps are progress, not failures
  EXPECT_GT( getFK( command() ).translation().x() - p0.x(), 1e-3 );

  setTwist( Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero() );
  for ( int i = 0; i < 30; ++i ) {
    callUpdate();
    followCommand();
    commands.push_back( command() );
  }
  for ( size_t k = 2; k < commands.size(); ++k ) {
    const Eigen::VectorXd acc =
        ( commands[k] - 2.0 * commands[k - 1] + commands[k - 2] ) / ( kDt * kDt );
    EXPECT_LE( acc.cwiseAbs().maxCoeff(), kAccel + 1e-6 ) << "cycle " << k;
  }
}

TEST_F( EefTeleopControllerTest, AccelLimitedStopStaysAtRest )
{
  initController( accelParams() );
  configureController();
  setupHardwareInterfaces();
  activateController();
  callUpdate();

  const Eigen::VectorXd q0 = command();
  for ( int i = 0; i < 20; ++i ) {
    callUpdate();
    followCommand();
  }
  EXPECT_LT( ( command() - q0 ).cwiseAbs().maxCoeff(), 1e-12 );
}

TEST_F( EefTeleopControllerTest, LaggingJointsKeepCommandAccelerationBounded )
{
  initController( accelParams() );
  configureController();
  setupHardwareInterfaces();
  activateController();
  callUpdate();

  // The hardware reaches each command one cycle late
  std::vector<Eigen::VectorXd> commands{ command(), command() };
  setTwist( Eigen::Vector3d( 0.2, 0.0, 0.0 ), Eigen::Vector3d::Zero() );
  for ( int i = 0; i < 40; ++i ) {
    setAllJointStates( commands[commands.size() - 2] );
    callUpdate();
    commands.push_back( command() );
  }
  for ( size_t k = 2; k < commands.size(); ++k ) {
    const Eigen::VectorXd acc =
        ( commands[k] - 2.0 * commands[k - 1] + commands[k - 2] ) / ( kDt * kDt );
    EXPECT_LE( acc.cwiseAbs().maxCoeff(), kAccel + 1e-6 ) << "cycle " << k;
  }
}

TEST_F( EefTeleopControllerTest, ReanchorsWhenJointsAreFarFromCommand )
{
  initController();
  configureController();
  setupHardwareInterfaces();
  activateController();
  callUpdate();

  Eigen::VectorXd q_measured = command();
  q_measured( 1 ) += 0.5; // beyond max_tracking_error
  setAllJointStates( q_measured );
  callUpdate();

  for ( int i = 0; i < 7; ++i ) {
    EXPECT_LE( std::abs( command()( i ) - q_measured( i ) ),
               controller_->velocity_limits_( i ) * kDt + 1e-9 )
        << "Joint " << i;
  }
}

TEST_F( EefTeleopControllerTest, AccelerationDampingSoftensATwistStep )
{
  initController();
  configureController();
  setupHardwareInterfaces();
  activateController();
  callUpdate();

  auto peak_accel = [&]() {
    controller_->reset_pose_.store( true );
    setTwist( Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero() );
    callUpdate();
    std::vector<Eigen::VectorXd> commands{ command(), command() };
    setTwist( Eigen::Vector3d( 0.2, 0.0, 0.0 ), Eigen::Vector3d::Zero() );
    for ( int i = 0; i < 30; ++i ) {
      callUpdate();
      followCommand();
      commands.push_back( command() );
    }
    double peak = 0.0;
    for ( size_t k = 2; k < commands.size(); ++k ) {
      peak = std::max( peak,
                       ( ( commands[k] - 2.0 * commands[k - 1] + commands[k - 2] ) / ( kDt * kDt ) )
                           .cwiseAbs()
                           .maxCoeff() );
    }
    return peak;
  };

  const double undamped = peak_accel();
  controller_->stepper_->config().damping_acceleration = 1.0;
  controller_->stepper_->config().damping_velocity = 0.01;
  const double damped = peak_accel();
  EXPECT_LT( damped, 0.5 * undamped ) << "undamped " << undamped << ", damped " << damped;
}

TEST_F( EefTeleopControllerTest, CommandInterfaceConfiguration )
{
  initController();
  configureController();

  auto config = controller_->command_interface_configuration();
  EXPECT_EQ( config.type, controller_interface::interface_configuration_type::INDIVIDUAL );
  EXPECT_EQ( config.names.size(), 7u );
  for ( const auto &name : config.names ) {
    EXPECT_NE( name.find( "/position" ), std::string::npos );
  }
}

TEST_F( EefTeleopControllerTest, ChainedControllerPrefixesCommandInterfaces )
{
  initController( { rclcpp::Parameter( "chained_controller", std::string( "safety" ) ) } );
  configureController();
  const auto config = controller_->command_interface_configuration();
  ASSERT_EQ( config.names.size(), 7u );
  EXPECT_EQ( config.names[0], "safety/arm_joint_1/position" );
}

TEST_F( EefTeleopControllerTest, VelocityOutputClaimsVelocityInterfaces )
{
  initController( { rclcpp::Parameter( "chained_controller", std::string( "safety" ) ),
                    rclcpp::Parameter( "interface_type", std::string( "velocity" ) ) } );
  configureController();
  const auto config = controller_->command_interface_configuration();
  ASSERT_EQ( config.names.size(), 7u );
  EXPECT_EQ( config.names[0], "safety/arm_joint_1/velocity" );
  EXPECT_EQ( controller_->state_interface_configuration().names[0], "arm_joint_1/position" );
}

TEST_F( EefTeleopControllerTest, StateInterfaceConfiguration )
{
  initController();
  configureController();

  auto config = controller_->state_interface_configuration();
  EXPECT_EQ( config.type, controller_interface::interface_configuration_type::INDIVIDUAL );
  EXPECT_EQ( config.names.size(), 7u );
}

TEST_F( EefTeleopControllerTest, StateJointBetweenBaseAndTipIsRejected )
{
  // arm_joint_7 moves arm_end_link but is not a chain joint
  arm_joints_.pop_back();
  initController( { rclcpp::Parameter( "collision.state_joints",
                                       std::vector<std::string>{ "arm_joint_7" } ) } );
  rclcpp_lifecycle::State unconfigured( lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED,
                                        "unconfigured" );
  EXPECT_EQ( controller_->on_configure( unconfigured ), controller_interface::CallbackReturn::ERROR );
}

TEST_F( EefTeleopControllerTest, StateJointsAreReadButNeverCommanded )
{
  arm_joints_.pop_back();
  initController( { rclcpp::Parameter( "tip_frame", std::string( "arm_link_6" ) ),
                    rclcpp::Parameter( "collision.state_joints",
                                       std::vector<std::string>{ "arm_joint_7" } ) } );
  configureController();

  const auto commands = controller_->command_interface_configuration().names;
  ASSERT_EQ( commands.size(), 6u );
  for ( const auto &name : commands ) {
    EXPECT_EQ( name.find( "arm_joint_7" ), std::string::npos ) << name;
  }
  const auto states = controller_->state_interface_configuration().names;
  EXPECT_EQ( states.size(), 7u );
  EXPECT_EQ( states.back(), "arm_joint_7/position" );
}

TEST_F( EefTeleopControllerTest, TwistMovesTheToolAlongTheMessageAxes )
{
  // A tool frame turned 90 deg about the tip z axis, the twist is given in tip axes
  initController( { rclcpp::Parameter( "cmd_timeout", 2.0 ) } );
  configureController();
  setupHardwareInterfaces();
  setAllJointStates( ( Eigen::VectorXd( 7 ) << 0.0, 0.6, 0.0, -0.8, 0.0, 0.4, 0.0 ).finished() );
  activateController();
  controller_->tool_offset_ =
      Eigen::Isometry3d( Eigen::AngleAxisd( M_PI / 2, Eigen::Vector3d::UnitZ() ) );
  controller_->tool_offset_.translation() = Eigen::Vector3d( 0.0, 0.0, 0.1 );
  callUpdate();
  followCommand();
  const Eigen::Isometry3d tip = goalPose();
  const Eigen::Vector3d start = ( tip * controller_->tool_offset_ ).translation();
  setTwist( Eigen::Vector3d( 0.02, 0.0, 0.0 ), Eigen::Vector3d::Zero() );
  for ( int i = 0; i < 50; ++i ) {
    callUpdate();
    followCommand();
  }
  const Eigen::Vector3d in_tip = tip.rotation().transpose() *
                                 ( ( goalPose() * controller_->tool_offset_ ).translation() - start );
  ASSERT_GT( in_tip.norm(), 0.005 ) << "the tool did not move";
  EXPECT_GT( in_tip.normalized().x(), 0.99 ) << "moved along " << in_tip.transpose();
}

TEST_F( EefTeleopControllerTest, NonFiniteCommandsAreIgnored )
{
  initController();
  configureController();
  setupHardwareInterfaces();
  activateController();

  geometry_msgs::msg::TwistStamped twist;
  twist.twist.linear.x = 0.05;
  controller_->twist_sub_->handle_message( twist );
  EXPECT_DOUBLE_EQ( controller_->twist_box_.get().linear.x(), 0.05 );
  twist.twist.linear.x = std::numeric_limits<double>::infinity();
  controller_->twist_sub_->handle_message( twist );
  EXPECT_DOUBLE_EQ( controller_->twist_box_.get().linear.x(), 0.05 )
      << "an infinite twist was taken";

  std_msgs::msg::Float64MultiArray joints;
  joints.data.assign( 7, 0.0 );
  joints.data[2] = std::numeric_limits<double>::quiet_NaN();
  controller_->joint_cmd_sub_->handle_message( joints );
  controller_->nullspace_cmd_sub_->handle_message( joints );
  EXPECT_EQ( controller_->joint_cmd_box_.get().stamp, eef_teleop_controller::SteadyTime{} )
      << "a NaN joint command was taken";
  EXPECT_EQ( controller_->nullspace_cmd_box_.get().stamp, eef_teleop_controller::SteadyTime{} );
}

TEST_F( EefTeleopControllerTest, NonFiniteJointStateIsNotCommanded )
{
  initController();
  configureController();
  setupHardwareInterfaces();
  const Eigen::VectorXd q0 =
      ( Eigen::VectorXd( 7 ) << 0.0, 0.6, 0.0, -0.8, 0.0, 0.4, 0.0 ).finished();
  setAllJointStates( q0 );
  setHwState( 2, std::numeric_limits<double>::quiet_NaN() );
  setHwCommands( 0.5 );
  activateController();
  EXPECT_EQ( callUpdate(), controller_interface::return_type::ERROR );
  for ( size_t i = 0; i < 7; ++i ) {
    EXPECT_EQ( hwCommand( i ), 0.5 ) << "a command was written from a NaN state";
  }
  EXPECT_TRUE( command().allFinite() ) << "the stepper took the NaN state";

  setAllJointStates( q0 );
  EXPECT_EQ( callUpdate(), controller_interface::return_type::OK );
  EXPECT_TRUE( command().isApprox( q0 ) ) << "the first good cycle did not start at the state";
}

TEST_F( EefTeleopControllerTest, LockedStateKeepsTheLastReading )
{
  initController();
  configureController();
  setupHardwareInterfaces();
  const Eigen::VectorXd q0 =
      ( Eigen::VectorXd( 7 ) << 0.0, 0.6, 0.0, -0.8, 0.0, 0.4, 0.0 ).finished();
  setAllJointStates( q0 );
  setHwCommands( 0.5 );
  activateController();
  {
    // A held handle lock makes get_optional() return nullopt
    std::unique_lock<std::shared_mutex> lock( state_ifaces_[2]->handle_mutex_ );
    EXPECT_EQ( callUpdate(), controller_interface::return_type::OK );
    EXPECT_EQ( hwCommand( 2 ), 0.5 ) << "a command was written without a reading";
  }
  ASSERT_EQ( callUpdate(), controller_interface::return_type::OK );
  EXPECT_TRUE( command().isApprox( q0 ) ) << "the first full reading did not reset the command";
  {
    std::unique_lock<std::shared_mutex> lock( state_ifaces_[2]->handle_mutex_ );
    EXPECT_EQ( callUpdate(), controller_interface::return_type::OK );
  }
  EXPECT_TRUE( command().isApprox( q0 ) );
}

TEST_F( EefTeleopControllerTest, MissedReadsFailTheUpdateAfterATenthOfASecond )
{
  initController();
  configureController();
  setupHardwareInterfaces();
  activateController();
  ASSERT_EQ( callUpdate(), controller_interface::return_type::OK );
  const int allowed = static_cast<int>( std::ceil( 0.1 * kUpdateRate ) );
  std::unique_lock<std::shared_mutex> lock( state_ifaces_[2]->handle_mutex_ );
  for ( int i = 0; i < allowed; ++i ) {
    ASSERT_EQ( callUpdate(), controller_interface::return_type::OK ) << "cycle " << i;
  }
  EXPECT_EQ( callUpdate(), controller_interface::return_type::ERROR );
}

TEST_F( EefTeleopControllerTest, ReactivationDoesNotResetOnAStaleReading )
{
  initController();
  configureController();
  setupHardwareInterfaces();
  Eigen::VectorXd q = ( Eigen::VectorXd( 7 ) << 0.0, 0.6, 0.0, -0.8, 0.0, 0.4, 0.0 ).finished();
  setAllJointStates( q );
  activateController();
  ASSERT_EQ( callUpdate(), controller_interface::return_type::OK );
  deactivateController();

  // The arm moved while the controller was inactive
  q( 2 ) += 0.3;
  setAllJointStates( q );
  setHwCommands( 0.5 );
  activateController();
  {
    std::unique_lock<std::shared_mutex> lock( state_ifaces_[2]->handle_mutex_ );
    EXPECT_EQ( callUpdate(), controller_interface::return_type::OK );
    EXPECT_EQ( hwCommand( 2 ), 0.5 ) << "commanded the reading from before the deactivation";
  }
  ASSERT_EQ( callUpdate(), controller_interface::return_type::OK );
  EXPECT_TRUE( command().isApprox( q ) ) << "reset on the reading from before the deactivation";
}

TEST_F( EefTeleopControllerTest, NonFiniteJointCommandIsNotWritten )
{
  initController();
  configureController();
  setupHardwareInterfaces();
  activateController();
  setHwCommands( 0.5 );
  Eigen::VectorXd q = Eigen::VectorXd::Zero( 7 );
  q( 4 ) = std::numeric_limits<double>::infinity();
  EXPECT_FALSE( controller_->writeCommands( q ) );
  for ( size_t i = 0; i < 7; ++i ) { EXPECT_EQ( hwCommand( i ), 0.5 ); }
}

TEST_F( EefTeleopControllerTest, StalledCycleDoesNotMakeALargeStep )
{
  initController( { rclcpp::Parameter( "cmd_timeout", 2.0 ) } );
  configureController();
  setupHardwareInterfaces();
  setAllJointStates( ( Eigen::VectorXd( 7 ) << 0.0, 0.6, 0.0, -0.8, 0.0, 0.4, 0.0 ).finished() );
  activateController();
  setTwist( Eigen::Vector3d( 0.05, 0.0, 0.0 ), Eigen::Vector3d::Zero() );
  for ( int i = 0; i < 10; ++i ) {
    callUpdate();
    followCommand();
  }
  const Eigen::Vector3d before = goalPose().translation();
  // One second without an update, e.g. a paused simulation
  controller_->update( controller_->get_node()->now(), rclcpp::Duration::from_seconds( 1.0 ) );
  // At most two nominal periods of tip travel at 0.05 m/s, not one second of it
  EXPECT_LT( ( goalPose().translation() - before ).norm(), 0.05 * 2.0 / kUpdateRate + 1e-4 );
}

TEST_F( EefTeleopControllerTest, NonPositiveJointTorqueLimitIsRejected )
{
  initController( { rclcpp::Parameter( "torque_limits.default_limit", 45.0 ),
                    rclcpp::Parameter( "torque_limits.arm_joint_2", 0.0 ) } );
  rclcpp_lifecycle::State unconfigured( lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED,
                                        "unconfigured" );
  EXPECT_EQ( controller_->on_configure( unconfigured ), controller_interface::CallbackReturn::ERROR );
}

TEST_F( EefTeleopControllerTest, NonPositiveOrNonFiniteAccelerationLimitIsRejected )
{
  for ( const double bad : { 0.0, -1.0, std::numeric_limits<double>::infinity() } ) {
    std::vector<double> limits( arm_joints_.size(), 5.0 );
    limits[2] = bad;
    controller_ = std::make_shared<Controller>();
    initController( { rclcpp::Parameter( "acceleration_limits_enabled", true ),
                      rclcpp::Parameter( "acceleration_limits", limits ) } );
    rclcpp_lifecycle::State unconfigured( lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED,
                                          "unconfigured" );
    EXPECT_EQ( controller_->on_configure( unconfigured ), controller_interface::CallbackReturn::ERROR )
        << bad;
  }
}

TEST_F( EefTeleopControllerTest, DefaultsEnableCollisionAvoidanceAndAccelerationLimits )
{
  // Without the fixture's overrides
  auto configure = [this]( const std::vector<rclcpp::Parameter> &extra ) {
    controller_ = std::make_shared<Controller>();
    controller_interface::ControllerInterfaceParams params;
    params.controller_name = "test_ctrl";
    params.robot_description = test_helpers::loadPackageFile(
        "capsule_collision", "test/urdf/athena_arm_simplified.urdf" );
    params.update_rate = kUpdateRate;
    params.controller_manager_update_rate = kUpdateRate;
    std::vector<rclcpp::Parameter> overrides = {
        rclcpp::Parameter( "arm_joints", arm_joints_ ),
        rclcpp::Parameter( "base_frame", std::string( "base_link" ) ),
        rclcpp::Parameter( "tip_frame", std::string( "arm_end_link" ) ),
        rclcpp::Parameter( "collision.srdf_string",
                           test_helpers::loadPackageFile(
                               "capsule_collision", "test/urdf/athena_arm_simplified.srdf" ) ) };
    overrides.insert( overrides.end(), extra.begin(), extra.end() );
    rclcpp::NodeOptions options;
    options.parameter_overrides( overrides );
    params.node_options = options;
    EXPECT_EQ( controller_->init( params ), controller_interface::return_type::OK );
    rclcpp_lifecycle::State unconfigured( lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED,
                                          "unconfigured" );
    return controller_->on_configure( unconfigured );
  };
  EXPECT_EQ( configure( {} ), controller_interface::CallbackReturn::ERROR )
      << "acceleration limits on without values";
  ASSERT_EQ(
      configure( { rclcpp::Parameter( "acceleration_limits", std::vector<double>( 7, 5.0 ) ) } ),
      controller_interface::CallbackReturn::SUCCESS );
  EXPECT_TRUE( controller_->stepper_->config().collision_avoidance );
  EXPECT_TRUE( controller_->backend_->hasCollision() );
  EXPECT_TRUE( controller_->stepper_->limiter().config().accel_enabled );
}

TEST_F( EefTeleopControllerTest, CommandTimeoutCannotBeDisabled )
{
  initController();
  EXPECT_FALSE(
      controller_->get_node()->set_parameter( rclcpp::Parameter( "cmd_timeout", 0.0 ) ).successful );
  EXPECT_FALSE(
      controller_->get_node()->set_parameter( rclcpp::Parameter( "cmd_timeout", 5.0 ) ).successful );
}

TEST_F( EefTeleopControllerTest, InvalidVelocityLimitIsRejected )
{
  rclcpp_lifecycle::State unconfigured( lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED,
                                        "unconfigured" );
  for ( const double bad : { 0.0, -1.0, std::numeric_limits<double>::infinity() } ) {
    std::vector<double> limits( arm_joints_.size(), 1.0 );
    limits[2] = bad;
    controller_ = std::make_shared<Controller>();
    initController( { rclcpp::Parameter( "velocity_limits", limits ) } );
    EXPECT_EQ( controller_->on_configure( unconfigured ), controller_interface::CallbackReturn::ERROR )
        << bad;
  }
}

TEST_F( EefTeleopControllerTest, LimitVectorOfTheWrongSizeIsRejected )
{
  rclcpp_lifecycle::State unconfigured( lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED,
                                        "unconfigured" );
  for ( const std::string name : { "velocity_limits", "acceleration_limits" } ) {
    controller_ = std::make_shared<Controller>();
    initController( { rclcpp::Parameter( name, std::vector<double>( 6, 1.0 ) ) } );
    EXPECT_EQ( controller_->on_configure( unconfigured ), controller_interface::CallbackReturn::ERROR )
        << name;
  }
}

TEST_F( EefTeleopControllerTest, SafetyDistanceMustBeBelowTheActivationDistance )
{
  const std::string srdf =
      test_helpers::loadPackageFile( "capsule_collision", "test/urdf/athena_arm_simplified.srdf" );
  const std::string urdf =
      test_helpers::loadPackageFile( "capsule_collision", "test/urdf/athena_arm_simplified.urdf" );
  auto configure = [&]( double safety_distance ) {
    controller_ = std::make_shared<Controller>();
    initController( { rclcpp::Parameter( "collision.avoidance", true ),
                      rclcpp::Parameter( "collision.srdf_string", srdf ),
                      rclcpp::Parameter( "collision.safety_distance", safety_distance ),
                      rclcpp::Parameter( "collision.activation_distance", 0.1 ) },
                    urdf );
    rclcpp_lifecycle::State unconfigured( lifecycle_msgs::msg::State::PRIMARY_STATE_UNCONFIGURED,
                                          "unconfigured" );
    return controller_->on_configure( unconfigured );
  };
  EXPECT_EQ( configure( 0.05 ), controller_interface::CallbackReturn::SUCCESS );
  EXPECT_EQ( configure( 0.1 ), controller_interface::CallbackReturn::ERROR );
}

TEST_F( EefTeleopControllerTest, SafetyDistanceAtTheActivationDistanceIsRejected )
{
  const std::string srdf =
      test_helpers::loadPackageFile( "capsule_collision", "test/urdf/athena_arm_simplified.srdf" );
  const std::string urdf =
      test_helpers::loadPackageFile( "capsule_collision", "test/urdf/athena_arm_simplified.urdf" );
  initController( { rclcpp::Parameter( "collision.avoidance", true ),
                    rclcpp::Parameter( "collision.srdf_string", srdf ) },
                  urdf );
  configureController();
  setupHardwareInterfaces();
  setAllJointStates( ( Eigen::VectorXd( 7 ) << 0.0, 0.6, 0.0, -0.8, 0.0, 0.4, 0.0 ).finished() );
  activateController();
  auto node = controller_->get_node();
  auto safety_distance = [&]() {
    return node->get_parameter( "collision.safety_distance" ).as_double();
  };

  EXPECT_FALSE(
      node->set_parameter( rclcpp::Parameter( "collision.safety_distance", 0.5 ) ).successful );
  EXPECT_DOUBLE_EQ( safety_distance(), 0.02 );
  ASSERT_EQ( callUpdate(), controller_interface::return_type::OK );
  EXPECT_DOUBLE_EQ( controller_->stepper_->config().collision_safety_distance, 0.02 );

  // Both at once, each alone would cross the other
  ASSERT_TRUE(
      node->set_parameters_atomically( { rclcpp::Parameter( "collision.safety_distance", 0.15 ),
                                         rclcpp::Parameter( "collision.activation_distance", 0.3 ) } )
          .successful );
  EXPECT_DOUBLE_EQ( safety_distance(), 0.15 );
  EXPECT_FALSE( node->set_parameters_atomically(
                        { rclcpp::Parameter( "collision.safety_distance", 0.05 ),
                          rclcpp::Parameter( "collision.activation_distance", 0.04 ) } )
                    .successful );
  EXPECT_DOUBLE_EQ( safety_distance(), 0.15 );
  ASSERT_EQ( callUpdate(), controller_interface::return_type::OK );
  EXPECT_DOUBLE_EQ( controller_->stepper_->config().collision_safety_distance, 0.15 );
  EXPECT_DOUBLE_EQ( controller_->stepper_->config().collision_activation_distance, 0.3 );
}

TEST_F( EefTeleopControllerTest, TorqueLimitsAndAccelerationLimitsEnabledAreReadOnly )
{
  initController( { rclcpp::Parameter( "torque_limits.default_limit", 45.0 ) } );
  configureController();
  auto node = controller_->get_node();
  EXPECT_FALSE(
      node->set_parameter( rclcpp::Parameter( "torque_limits.arm_joint_2", 10.0 ) ).successful );
  EXPECT_FALSE(
      node->set_parameter( rclcpp::Parameter( "acceleration_limits_enabled", true ) ).successful );
}

TEST_F( EefTeleopControllerTest, BusyParameterListenerDoesNotBlockTheUpdate )
{
  initController();
  configureController();
  setupHardwareInterfaces();
  activateController();
  ASSERT_EQ( callUpdate(), controller_interface::return_type::OK );
  ASSERT_TRUE(
      controller_->get_node()->set_parameter( rclcpp::Parameter( "damping.velocity", 0.5 ) ).successful );

  // A parameter callback holds the listener's mutex on another thread. mutex_ is private to
  // the class generate_parameter_library generates, which has no public way to hold it.
  std::promise<void> locked, release;
  std::thread callback( [&]() {
    std::lock_guard<std::mutex> lock( controller_->param_listener_->mutex_ );
    locked.set_value();
    release.get_future().wait();
  } );
  locked.get_future().wait();
  auto update = std::async( std::launch::async, [this]() { return callUpdate(); } );
  const bool returned = update.wait_for( std::chrono::seconds( 1 ) ) == std::future_status::ready;
  release.set_value();
  callback.join();
  EXPECT_TRUE( returned ) << "update() waited for the parameter callback";
  EXPECT_EQ( update.get(), controller_interface::return_type::OK );

  ASSERT_EQ( callUpdate(), controller_interface::return_type::OK );
  EXPECT_DOUBLE_EQ( controller_->stepper_->config().damping_velocity, 0.5 )
      << "the update was lost";
}

TEST_F( EefTeleopControllerTest, ManipulabilityFloorReachesTheStepper )
{
  initController( { rclcpp::Parameter( "manipulability.floor", 0.03 ) } );
  configureController();
  EXPECT_DOUBLE_EQ( controller_->stepper_->config().manipulability_floor, 0.03 );
}

TEST_F( EefTeleopControllerTest, UpdateAllocatesOnlyInProxSuite )
{
  initController( { rclcpp::Parameter( "acceleration_limits_enabled", true ),
                    rclcpp::Parameter( "acceleration_limits", std::vector<double>( 7, 10.0 * M_PI ) ),
                    rclcpp::Parameter( "damping.velocity", 0.001 ),
                    rclcpp::Parameter( "damping.acceleration", 0.01 ),
                    rclcpp::Parameter( "torque_limits.default_limit", 1000.0 ),
                    rclcpp::Parameter( "manipulability.floor", 0.03 ),
                    rclcpp::Parameter( "cmd_timeout", 2.0 ) } );
  configureController();
  setupHardwareInterfaces();
  setAllJointStates( ( Eigen::VectorXd( 7 ) << 0.0, 0.6, 0.0, -0.8, 0.0, 0.4, 0.0 ).finished() );
  activateController();
  const rclcpp::Duration period( std::chrono::milliseconds( 10 ) );
  const rclcpp::Time time = controller_->get_node()->now();
  using Optimization = eef_teleop_controller::StepResult::Optimization;
  // Mean allocations per cycle until `done`, without the cycle that runs the refinement of
  // halley_ik, which allocates
  auto allocations = [&]( const std::function<bool()> &done ) {
    long total = 0;
    int cycles = 0;
    while ( !done() ) {
      alloc_counter::count = 0;
      alloc_counter::counting = true;
      controller_->update( time, period );
      alloc_counter::counting = false;
      followCommand();
      if ( controller_->stepper_->result_.optimization != Optimization::STARTED ) {
        total += alloc_counter::count;
        ++cycles;
      }
    }
    return static_cast<double>( total ) / cycles;
  };
  auto cycles = [&]( int n ) {
    for ( int i = 0; i < 20; ++i ) {
      controller_->update( time, period );
      followCommand();
    }
    return [n]() mutable { return n-- == 0; };
  };
  // ProxSuite's dense update evaluates g, l and u into temporaries, 3 per solve
  setTwist( Eigen::Vector3d( 0.02, 0.0, 0.0 ), Eigen::Vector3d::Zero() );
  EXPECT_LE( allocations( cycles( 100 ) ), 3.0 ) << "twist";

  setTwist( Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero() );
  controller_->joint_cmd_box_.set( eef_teleop_controller::JointVelocity{
      Eigen::VectorXd::Constant( 7, 0.1 ), std::chrono::steady_clock::now() } );
  EXPECT_LE( allocations( cycles( 100 ) ), 3.0 ) << "jog";
  controller_->joint_cmd_box_.set(
      eef_teleop_controller::JointVelocity{ Eigen::VectorXd::Zero( 7 ), {} } );

  // All NaN, from the start of the optimization to its end, from a configuration it improves
  setAllJointStates( ( Eigen::VectorXd( 7 ) << 0.3, 0.9, 0.5, -1.4, 0.4, 0.2, 0.0 ).finished() );
  controller_->reset_pose_.store( true );
  controller_->update( time, period );
  eef_teleop_controller::Twist optimize;
  optimize.task_mask.fill( false );
  optimize.stamp = std::chrono::steady_clock::now();
  controller_->twist_box_.set( optimize );
  int remaining = 500;
  const double optimizing = allocations( [&]() {
    return --remaining == 0 || controller_->stepper_->result_.optimization == Optimization::COMPLETE;
  } );
  ASSERT_GT( remaining, 0 ) << "the optimization did not complete";
  EXPECT_LE( optimizing, 3.0 ) << "optimize";
}

TEST_F( EefTeleopControllerTest, UpdateDoesNotWaitForACallbackHoldingTheTwist )
{
  initController();
  configureController();
  setupHardwareInterfaces();
  activateController();
  ASSERT_EQ( callUpdate(), controller_interface::return_type::OK );
  std::promise<void> locked, release;
  std::thread callback( [&]() {
    std::lock_guard<realtime_tools::prio_inherit_mutex> lock( controller_->twist_box_.get_mutex() );
    locked.set_value();
    release.get_future().wait();
  } );
  locked.get_future().wait();
  auto update = std::async( std::launch::async, [this]() { return callUpdate(); } );
  const bool returned = update.wait_for( std::chrono::seconds( 1 ) ) == std::future_status::ready;
  release.set_value();
  callback.join();
  EXPECT_TRUE( returned ) << "update() waited for the twist callback";
  EXPECT_EQ( update.get(), controller_interface::return_type::OK );
}

TEST_F( EefTeleopControllerTest, CollisionMarkersShowTheCapsulesWithoutAllocating )
{
  const std::string srdf =
      test_helpers::loadPackageFile( "capsule_collision", "test/urdf/athena_arm_simplified.srdf" );
  const std::string urdf =
      test_helpers::loadPackageFile( "capsule_collision", "test/urdf/athena_arm_simplified.urdf" );
  initController( { rclcpp::Parameter( "collision.avoidance", true ),
                    rclcpp::Parameter( "collision.srdf_string", srdf ),
                    rclcpp::Parameter( "collision.activation_distance", 1.0 ),
                    rclcpp::Parameter( "cmd_timeout", 2.0 ) },
                  urdf );
  configureController();
  setupHardwareInterfaces();
  setAllJointStates( ( Eigen::VectorXd( 7 ) << 0.0, 0.6, 0.0, 2.4, 0.0, 1.4, 0.0 ).finished() );
  activateController();
  setTwist( Eigen::Vector3d( 0.001, 0.0, 0.0 ), Eigen::Vector3d::Zero() );
  const rclcpp::Duration period( std::chrono::milliseconds( 10 ) );
  rclcpp::Time time = controller_->get_node()->now();
  auto run = [&]( int cycles ) {
    for ( int i = 0; i < cycles; ++i ) {
      time += period;
      controller_->update( time, period );
    }
  };
  auto allocations = [&]() {
    alloc_counter::count = 0;
    alloc_counter::counting = true;
    run( 100 );
    alloc_counter::counting = false;
    return alloc_counter::count;
  };
  run( 5 );
  const double min_distance = controller_->solver_status_msg_.min_collision_distance;
  EXPECT_GT( min_distance, 0.0 );
  EXPECT_LT( min_distance, 1.0 ) << "no active pair in ~/solver_status";
  const long without_markers = allocations();
  const auto &markers = controller_->marker_msg_.markers;
  controller_->publishCollisionMarkers();
  EXPECT_EQ( rclcpp::Time( markers.at( 0 ).header.stamp ).nanoseconds(), 0 );

  controller_->get_node()->set_parameter( rclcpp::Parameter( "collision.publish_markers", true ) );
  run( 5 );
  controller_->publishCollisionMarkers();
  ASSERT_TRUE( controller_->markers_shown_ );
  EXPECT_FALSE( markers[0].points.empty() );
  const auto &capsules = controller_->marker_sample_copy_.capsules;
  ASSERT_GT( capsules.size(), 0u );
  ASSERT_EQ( markers.size(), 1 + 2 * capsules.size() );
  for ( std::size_t c = 0; c < capsules.size(); ++c ) {
    const auto &cap = capsules[c];
    const auto &body = markers[1 + 2 * c];
    EXPECT_EQ( body.action, visualization_msgs::msg::Marker::ADD );
    EXPECT_NEAR( body.scale.z, ( cap.p1 - cap.p0 ).norm(), 1e-9 );
    EXPECT_NEAR( body.pose.position.z, 0.5 * ( cap.p0.z() + cap.p1.z() ), 1e-9 );
    EXPECT_NEAR( markers[2 + 2 * c].points[1].x, cap.p1.x(), 1e-9 );
  }

  EXPECT_LE( allocations(), without_markers );

  controller_->get_node()->set_parameter( rclcpp::Parameter( "collision.publish_markers", false ) );
  {
    // A sample lost to the timer holding the box keeps the hide request for the next cycle
    std::promise<void> locked;
    std::promise<void> release;
    std::thread timer( [&]() {
      std::lock_guard held( controller_->marker_sample_.get_mutex() );
      locked.set_value();
      release.get_future().wait();
    } );
    locked.get_future().wait();
    run( 1 );
    release.set_value();
    timer.join();
  }
  controller_->publishCollisionMarkers();
  EXPECT_TRUE( controller_->markers_shown_ ) << "hidden without a sample that hides";
  run( 1 );
  controller_->publishCollisionMarkers();
  EXPECT_FALSE( controller_->markers_shown_ );
  EXPECT_EQ( markers[1].action, visualization_msgs::msg::Marker::DELETE );
}

TEST_F( EefTeleopControllerTest, ZeroTwistRampsDownUnderTwistLimits )
{
  // Without acceleration limits a stop halts the arm within one cycle
  initController( { rclcpp::Parameter( "twist_limits.linear_acceleration", 0.5 ),
                    rclcpp::Parameter( "twist_limits.angular_acceleration", 2.0 ),
                    rclcpp::Parameter( "cmd_timeout", 2.0 ) } );
  configureController();
  setupHardwareInterfaces();
  setAllJointStates( ( Eigen::VectorXd( 7 ) << 0.0, 0.6, 0.0, -0.8, 0.0, 0.4, 0.0 ).finished() );
  activateController();

  std::vector<Eigen::Vector3d> tips;
  auto run = [&]( const Eigen::Vector3d &linear, int cycles ) {
    setTwist( linear, Eigen::Vector3d::Zero() );
    for ( int i = 0; i < cycles; ++i ) {
      callUpdate();
      followCommand();
      tips.push_back( goalPose().translation() );
    }
  };
  run( Eigen::Vector3d( 0.05, 0.0, 0.0 ), 60 );
  const size_t stop = tips.size();
  run( Eigen::Vector3d::Zero(), 30 );

  double peak_decel = 0.0;
  for ( size_t k = stop; k < tips.size(); ++k ) {
    peak_decel = std::max( peak_decel,
                           ( ( tips[k] - 2 * tips[k - 1] + tips[k - 2] ) / ( kDt * kDt ) ).norm() );
  }
  EXPECT_NEAR( ( tips[stop - 1] - tips[stop - 2] ).norm() / kDt, 0.05, 0.005 ) << "not at speed";
  EXPECT_LT( peak_decel, 0.5 * 1.1 );
  EXPECT_LT( ( tips.back() - tips[tips.size() - 2] ).norm() / kDt, 1e-3 ) << "did not stop";
}

TEST_F( EefTeleopControllerTest, TimeGoingBackwardsDoesNotKeepACommandAlive )
{
  initController( { rclcpp::Parameter( "cmd_timeout", 0.05 ) } );
  configureController();
  setupHardwareInterfaces();
  activateController();
  ASSERT_EQ( callUpdate(), controller_interface::return_type::OK );

  geometry_msgs::msg::TwistStamped twist;
  twist.twist.linear.x = 0.1;
  controller_->twist_sub_->handle_message( twist );
  std::this_thread::sleep_for( std::chrono::milliseconds( 100 ) );
  const Eigen::VectorXd q_before = command();
  // E.g. a restarted simulation clock
  const rclcpp::Time earlier =
      controller_->get_node()->now() - rclcpp::Duration::from_seconds( 100.0 );
  ASSERT_EQ( controller_->update( earlier, rclcpp::Duration::from_seconds( kDt ) ),
             controller_interface::return_type::OK );
  EXPECT_LT( ( command() - q_before ).cwiseAbs().maxCoeff(), 1e-12 )
      << "a timed out twist moved the arm";
}

TEST_F( EefTeleopControllerTest, UpdateTimeOfAnotherClockDoesNotKeepACommandAlive )
{
  initController( { rclcpp::Parameter( "cmd_timeout", 0.05 ) } );
  configureController();
  setupHardwareInterfaces();
  activateController();
  ASSERT_EQ( callUpdate(), controller_interface::return_type::OK );
  // The node runs on ROS time, the controller manager may pass another clock type
  auto steady_time = []() {
    return rclcpp::Time( std::chrono::duration_cast<std::chrono::nanoseconds>(
                             std::chrono::steady_clock::now().time_since_epoch() )
                             .count(),
                         RCL_STEADY_TIME );
  };
  const rclcpp::Duration period = rclcpp::Duration::from_seconds( kDt );

  geometry_msgs::msg::TwistStamped twist;
  twist.twist.linear.x = 0.1;
  controller_->twist_sub_->handle_message( twist );
  Eigen::VectorXd q_before = command();
  ASSERT_EQ( controller_->update( steady_time(), period ), controller_interface::return_type::OK );
  EXPECT_GT( ( command() - q_before ).cwiseAbs().maxCoeff(), 1e-6 ) << "a fresh twist did not move";

  std::this_thread::sleep_for( std::chrono::milliseconds( 100 ) );
  // Braking from the twist takes a cycle without acceleration limits
  ASSERT_EQ( controller_->update( steady_time(), period ), controller_interface::return_type::OK );
  q_before = command();
  ASSERT_EQ( controller_->update( steady_time(), period ), controller_interface::return_type::OK );
  EXPECT_LT( ( command() - q_before ).cwiseAbs().maxCoeff(), 1e-12 )
      << "a timed out twist moved the arm";
}

class HoldModeTest : public EefTeleopControllerTest
{
protected:
  void SetUp() override
  {
    EefTeleopControllerTest::SetUp();
    initController();
    configureController();
    setupHardwareInterfaces();
    setAllJointStates( ( Eigen::VectorXd( 7 ) << 0.0, 0.6, 0.0, -0.8, 0.0, 0.4, 0.0 ).finished() );
    activateController();
    callUpdate();
    followCommand();
  }

  /// base_link at x and yaw in odom, stamped now
  Eigen::Isometry3d setBasePose( double x, double yaw = 0.0 )
  {
    Eigen::Isometry3d pose( Eigen::AngleAxisd( yaw, Eigen::Vector3d::UnitZ() ) );
    pose.translation().x() = x;
    geometry_msgs::msg::TransformStamped transform = tf2::eigenToTransform( pose );
    transform.header.stamp = controller_->get_node()->now();
    transform.header.frame_id = "odom";
    transform.child_frame_id = "base_link";
    controller_->tf_buffer_->setTransform( transform, "test", false );
    return pose;
  }

public:
  /// One cycle as the controller manager runs it, the timer and then the update
  void cycle()
  {
    controller_->sampleHoldTransform();
    callUpdate();
    followCommand();
  }
};

TEST_F( HoldModeTest, ToolStaysInTheWorldWhileTheBaseMoves )
{
  Eigen::Isometry3d odom_from_base = setBasePose( 0.0 );
  controller_->hold_requested_.store( true );
  cycle();
  ASSERT_TRUE( controller_->hold_mode_ );
  const Eigen::Isometry3d held = odom_from_base * getFK( command() );
  const Eigen::Vector3d tip_start = getFK( command() ).translation();
  // At the pace of the TF stamps, so the target speed between samples is the base speed
  const auto start = std::chrono::steady_clock::now();
  double drift = 0.0;
  for ( int i = 0; i < 60; ++i ) {
    std::this_thread::sleep_for( std::chrono::milliseconds( 10 ) );
    const double t =
        std::chrono::duration<double>( std::chrono::steady_clock::now() - start ).count();
    odom_from_base = setBasePose( 0.3 * t );
    cycle();
    ASSERT_EQ( controller_->command_.kind, eef_teleop_controller::StepCommand::Kind::POSE );
    drift = std::max(
        drift, halley_ik::computeTwistError( held, odom_from_base * getFK( command() ) ).norm() );
  }
  EXPECT_GT( ( getFK( command() ).translation() - tip_start ).norm(), 0.15 )
      << "the arm did not follow";
  EXPECT_LT( drift, 0.002 );
}

TEST_F( HoldModeTest, HoldContinuesWithoutTfUntilTheSampleIsStale )
{
  setBasePose( 0.0 );
  controller_->hold_requested_.store( true );
  cycle();
  ASSERT_TRUE( controller_->hold_mode_ );
  std::this_thread::sleep_for( std::chrono::milliseconds( 10 ) );
  setBasePose( 0.005 );
  controller_->sampleHoldTransform();
  // The update thread does not look the transform up, it keeps the last sample
  controller_->tf_buffer_->clear();
  const Eigen::VectorXd q_before = command();
  cycle();
  EXPECT_EQ( controller_->command_.kind, eef_teleop_controller::StepCommand::Kind::POSE );
  EXPECT_GT( ( command() - q_before ).cwiseAbs().maxCoeff(), 1e-6 ) << "the hold stopped";

  std::this_thread::sleep_for( std::chrono::milliseconds( 300 ) );
  cycle();
  const Eigen::VectorXd q_stale = command();
  cycle();
  EXPECT_EQ( controller_->command_.kind, eef_teleop_controller::StepCommand::Kind::STOP );
  EXPECT_LT( ( command() - q_stale ).cwiseAbs().maxCoeff(), 1e-12 ) << "a stale hold moved the arm";
  EXPECT_TRUE( controller_->hold_requested_.load() );
}

TEST_F( HoldModeTest, HoldWaitsForAFreshTransform )
{
  controller_->hold_requested_.store( true );
  const Eigen::VectorXd q_before = command();
  cycle();
  EXPECT_EQ( controller_->command_.kind, eef_teleop_controller::StepCommand::Kind::STOP );
  EXPECT_FALSE( controller_->hold_mode_ );
  EXPECT_TRUE( controller_->hold_requested_.load() );

  // Stamped before the timeout
  geometry_msgs::msg::TransformStamped transform;
  transform.header.stamp = controller_->get_node()->now() - rclcpp::Duration::from_seconds( 1.0 );
  transform.header.frame_id = "odom";
  transform.child_frame_id = "base_link";
  transform.transform.rotation.w = 1.0;
  controller_->tf_buffer_->setTransform( transform, "test", false );
  cycle();
  EXPECT_EQ( controller_->command_.kind, eef_teleop_controller::StepCommand::Kind::STOP );
  EXPECT_FALSE( controller_->hold_mode_ );
  EXPECT_LT( ( command() - q_before ).cwiseAbs().maxCoeff(), 1e-12 );

  setBasePose( 0.0 );
  cycle();
  EXPECT_EQ( controller_->command_.kind, eef_teleop_controller::StepCommand::Kind::POSE );
  EXPECT_TRUE( controller_->hold_mode_ );
}

/// Largest per-cycle linear and angular motion of the hold target over `cycles` cycles
std::pair<double, double> targetSteps( HoldModeTest &test, Controller &controller, int cycles )
{
  double linear = 0.0, angular = 0.0;
  for ( int i = 0; i < cycles; ++i ) {
    const Eigen::Isometry3d before = controller.hold_target_;
    test.cycle();
    const Eigen::Isometry3d &after = controller.hold_target_;
    linear = std::max( linear, ( after.translation() - before.translation() ).norm() );
    angular = std::max( angular,
                        Eigen::AngleAxisd( after.linear() * before.linear().transpose() ).angle() );
  }
  return { linear, angular };
}

TEST_F( HoldModeTest, OdometryJumpMovesTheTargetAtMostAtTheSpeedLimits )
{
  setBasePose( 0.0 );
  controller_->hold_requested_.store( true );
  cycle();
  ASSERT_TRUE( controller_->hold_mode_ );
  const Eigen::Vector3d start = controller_->hold_target_.translation();
  setBasePose( 1.0, 1.0 );
  const auto [linear, angular] = targetSteps( *this, *controller_, 20 );
  EXPECT_LE( linear, 1.0 * kDt + 1e-9 );
  EXPECT_LE( angular, 2.0 * kDt + 1e-9 );
  EXPECT_GT( ( controller_->hold_target_.translation() - start ).norm(), 0.1 )
      << "the target did not follow the jump";
}

TEST_F( HoldModeTest, JumpAfterAStaleGapMovesTheTargetAtMostAtTheSpeedLimits )
{
  setBasePose( 0.0 );
  controller_->hold_requested_.store( true );
  cycle();
  ASSERT_TRUE( controller_->hold_mode_ );
  // Localization drops out past cmd_timeout, then comes back corrected by 1 m
  std::this_thread::sleep_for( std::chrono::milliseconds( 300 ) );
  callUpdate();
  ASSERT_EQ( controller_->command_.kind, eef_teleop_controller::StepCommand::Kind::STOP );
  setBasePose( 1.0 );
  const auto [linear, angular] = targetSteps( *this, *controller_, 5 );
  EXPECT_LE( linear, 1.0 * kDt + 1e-9 );
}

TEST_F( HoldModeTest, TransformFromAClockSlightlyAheadEngagesTheHold )
{
  geometry_msgs::msg::TransformStamped transform;
  transform.header.stamp = controller_->get_node()->now() + rclcpp::Duration::from_seconds( 0.05 );
  transform.header.frame_id = "odom";
  transform.child_frame_id = "base_link";
  transform.transform.rotation.w = 1.0;
  controller_->tf_buffer_->setTransform( transform, "test", false );
  controller_->hold_requested_.store( true );
  cycle();
  EXPECT_EQ( controller_->command_.kind, eef_teleop_controller::StepCommand::Kind::POSE );
  EXPECT_TRUE( controller_->hold_mode_ );
}

TEST_F( HoldModeTest, StaticTransformHoldsWithoutAging )
{
  geometry_msgs::msg::TransformStamped transform;
  transform.header.frame_id = "odom";
  transform.child_frame_id = "base_link";
  transform.transform.rotation.w = 1.0;
  controller_->tf_buffer_->setTransform( transform, "test", true );
  controller_->hold_requested_.store( true );
  cycle();
  ASSERT_TRUE( controller_->hold_mode_ );
  std::this_thread::sleep_for( std::chrono::milliseconds( 300 ) );
  cycle();
  EXPECT_EQ( controller_->command_.kind, eef_teleop_controller::StepCommand::Kind::POSE );
}

TEST( StatsAccumulatorTest, TimingsReportMeanP99AndMax )
{
  using eef_teleop_controller::StatsAccumulator;
  StatsAccumulator accumulator( 1.0 );
  accumulator.reset( rclcpp::Time( 0LL, RCL_ROS_TIME ) );
  // 200 cycles at 200 Hz, the last one closes the one second window
  StatsAccumulator::StatusMsg status;
  for ( int i = 1; i <= 200; ++i ) {
    status.step_time_us = i;
    status.qp_us = 2.0 * i;
    accumulator.record( status, rclcpp::Time( i * 5'000'000LL, RCL_ROS_TIME ) );
  }
  const auto stats = accumulator.lastWindow();
  EXPECT_EQ( stats.window_cycles, 200u );
  EXPECT_DOUBLE_EQ( stats.step_time_avg_us, 100.5 );
  EXPECT_DOUBLE_EQ( stats.step_time_p99_us, 198.0 );
  EXPECT_DOUBLE_EQ( stats.step_time_max_us, 200.0 );
  EXPECT_DOUBLE_EQ( stats.qp_max_us, 400.0 );
}

TEST( StatsAccumulatorTest, CountsSolvesAndFallbacks )
{
  using eef_teleop_controller::StatsAccumulator;
  StatsAccumulator accumulator( 1.0 );
  accumulator.reset( rclcpp::Time( 0LL, RCL_ROS_TIME ) );
  StatsAccumulator::StatusMsg status;
  status.solve_time_us = 10.0;
  for ( int i = 1; i <= 200; ++i ) {
    status.solved = i % 4 != 0;
    status.fallback = i % 2 == 1;
    accumulator.record( status, rclcpp::Time( i * 5'000'000LL, RCL_ROS_TIME ) );
  }
  const auto stats = accumulator.lastWindow();
  EXPECT_EQ( stats.solve_count, 150u );
  EXPECT_EQ( stats.fallback_count, 100u );
}

TEST( StatsAccumulatorTest, TimeGoingBackwardsRestartsTheWindow )
{
  using eef_teleop_controller::StatsAccumulator;
  StatsAccumulator accumulator( 1.0 );
  accumulator.reset( rclcpp::Time( 100LL * 1'000'000'000LL, RCL_ROS_TIME ) );
  StatsAccumulator::StatusMsg status;
  // The window restarts at the first sample and closes one second after it
  for ( int i = 1; i <= 202; ++i ) {
    accumulator.record( status, rclcpp::Time( i * 5'000'000LL, RCL_ROS_TIME ) );
  }
  const auto stats = accumulator.lastWindow();
  EXPECT_GT( stats.window_cycles, 0u ) << "no window closed within one second";
}

int main( int argc, char **argv )
{
  testing::InitGoogleMock( &argc, argv );
  rclcpp::init( argc, argv );
  int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  _exit( result );
}
