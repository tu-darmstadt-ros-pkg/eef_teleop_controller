// Pinocchio fwd header must come first
#include <pinocchio/fwd.hpp>

#include <gtest/gtest.h>

#include <chrono>
#include <string>
#include <thread>
#include <vector>

#include <controller_interface/controller_interface_params.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/static_transform_broadcaster.hpp>
#include <tf2_ros/transform_broadcaster.hpp>

#define private public
#include <eef_teleop_controller/eef_teleop_controller.hpp>
#undef private

#include "package_file.hpp"

// Without the rtest doubles, so real subscriptions receive the transforms
TEST( TfListener, ReceivesTransformsWhenTheControllerNodeSpins )
{
  auto publisher = std::make_shared<rclcpp::Node>( "tf_listener_test_publisher" );
  tf2_ros::StaticTransformBroadcaster static_broadcaster( *publisher );
  geometry_msgs::msg::TransformStamped transform;
  transform.header.stamp = publisher->now();
  transform.header.frame_id = "tf_test_world";
  transform.child_frame_id = "base_link";
  transform.transform.rotation.w = 1.0;
  // Latched, so it reaches a listener created later
  static_broadcaster.sendTransform( transform );

  auto controller = std::make_shared<eef_teleop_controller::EefTeleopController>();
  controller_interface::ControllerInterfaceParams params;
  params.controller_name = "tf_listener_test_controller";
  params.robot_description =
      test_helpers::loadPackageFile( "capsule_collision", "test/urdf/athena_arm_simplified.urdf" );
  params.update_rate = 100;
  params.controller_manager_update_rate = 100;
  rclcpp::NodeOptions options;
  options.parameter_overrides(
      { rclcpp::Parameter( "arm_joints",
                           std::vector<std::string>{ "arm_joint_1", "arm_joint_2", "arm_joint_3",
                                                     "arm_joint_4", "arm_joint_5", "arm_joint_6",
                                                     "arm_joint_7" } ),
        rclcpp::Parameter( "base_frame", std::string( "base_link" ) ),
        rclcpp::Parameter( "tip_frame", std::string( "arm_end_link" ) ) } );
  params.node_options = options;
  ASSERT_EQ( controller->init( params ), controller_interface::return_type::OK );
  const tf2_ros::Buffer &buffer = *controller->tf_buffer_;
  std::this_thread::sleep_for( std::chrono::milliseconds( 300 ) );
  EXPECT_FALSE( buffer.canTransform( "tf_test_world", "base_link", tf2::TimePointZero ) )
      << "the listener runs its own thread";

  // The controller manager spins the controller node like this executor
  rclcpp::executors::MultiThreadedExecutor executor;
  executor.add_node( controller->get_node()->get_node_base_interface() );
  executor.add_node( publisher );
  std::thread spinner( [&executor]() { executor.spin(); } );
  tf2_ros::TransformBroadcaster broadcaster( *publisher );
  bool latched = false, streamed = false;
  for ( int i = 0; i < 300 && !( latched && streamed ); ++i ) {
    transform.header.stamp = publisher->now();
    transform.header.frame_id = "base_link";
    transform.child_frame_id = "tf_test_tool";
    broadcaster.sendTransform( transform );
    std::this_thread::sleep_for( std::chrono::milliseconds( 10 ) );
    latched = buffer.canTransform( "tf_test_world", "base_link", tf2::TimePointZero );
    streamed = buffer.canTransform( "base_link", "tf_test_tool", tf2::TimePointZero );
  }
  executor.cancel();
  spinner.join();
  EXPECT_TRUE( latched ) << "/tf_static from before the controller is missing";
  EXPECT_TRUE( streamed ) << "/tf is missing";
}

int main( int argc, char **argv )
{
  ::testing::InitGoogleTest( &argc, argv );
  rclcpp::init( argc, argv );
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
