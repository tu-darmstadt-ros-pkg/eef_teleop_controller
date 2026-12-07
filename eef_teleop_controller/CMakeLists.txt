cmake_minimum_required(VERSION 3.16)
project(eef_teleop_controller)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_CXX_COMPILER_ID MATCHES "(GNU|Clang)")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(
  THIS_PACKAGE_INCLUDE_DEPENDS
  controller_interface
  hardware_interface
  generate_parameter_library
  geometry_msgs
  std_msgs
  visualization_msgs
  std_srvs
  tf2_ros
  tf2_eigen
  tf2_geometry_msgs
  pluginlib
  rclcpp
  rclcpp_lifecycle
  realtime_tools
  urdf
  halley_ik
  capsule_collision
  eef_teleop_controller_msgs
)

find_package(ament_cmake REQUIRED)
foreach(Dep IN ITEMS ${THIS_PACKAGE_INCLUDE_DEPENDS})
  find_package(${Dep} REQUIRED)
endforeach()
find_package(Eigen3 3.3 REQUIRED NO_MODULE)
find_package(proxsuite REQUIRED)

generate_parameter_library(eef_teleop_controller_parameters
  src/eef_teleop_controller.yaml
)

# Control cycle without ros2_control, so a closed loop simulation can link it
add_library(
  eef_teleop_controller_core
  SHARED
  src/motion_limiter.cpp
  src/kinematics_backend.cpp
  src/cycle_stepper.cpp
)
target_compile_features(eef_teleop_controller_core PUBLIC cxx_std_17)
target_include_directories(
  eef_teleop_controller_core
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include/eef_teleop_controller>
)
target_link_libraries(
  eef_teleop_controller_core
  PUBLIC halley_ik::halley_ik capsule_collision::capsule_collision rclcpp::rclcpp Eigen3::Eigen
)
target_link_libraries(eef_teleop_controller_core PRIVATE proxsuite::proxsuite)

add_library(
  eef_teleop_controller_lib
  SHARED
  src/eef_teleop_controller.cpp
  src/stats_accumulator.cpp
)
target_compile_features(eef_teleop_controller_lib PUBLIC cxx_std_17)
target_include_directories(
  eef_teleop_controller_lib
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include/eef_teleop_controller>
)
target_link_libraries(
  eef_teleop_controller_lib
  PUBLIC eef_teleop_controller_core eef_teleop_controller_parameters
)
target_link_libraries(
  eef_teleop_controller_lib
  PUBLIC
    controller_interface::controller_interface
    hardware_interface::hardware_interface
    pluginlib::pluginlib
    rclcpp_lifecycle::rclcpp_lifecycle
    realtime_tools::realtime_tools
    tf2_ros::tf2_ros
    tf2_eigen::tf2_eigen
    tf2_geometry_msgs::tf2_geometry_msgs
    urdf::urdf
    ${geometry_msgs_TARGETS}
    ${std_msgs_TARGETS}
    ${std_srvs_TARGETS}
    ${visualization_msgs_TARGETS}
    ${eef_teleop_controller_msgs_TARGETS}
)

pluginlib_export_plugin_description_file(controller_interface
  eef_teleop_controller.xml
)

if(BUILD_TESTING)
  find_package(ament_cmake_gmock REQUIRED)
  find_package(GTest CONFIG REQUIRED COMPONENTS GTest GMock)
  find_package(rtest REQUIRED)
  find_package(ament_index_cpp REQUIRED)
  find_package(lifecycle_msgs REQUIRED)

  test_tools_add_doubles(
    eef_teleop_controller_lib
    AMENT_DEPENDENCIES
    ${geometry_msgs_TARGETS}
    ${std_msgs_TARGETS}
    ${visualization_msgs_TARGETS}
    ${std_srvs_TARGETS}
    ${eef_teleop_controller_msgs_TARGETS}
    rclcpp::rclcpp
    rclcpp_lifecycle::rclcpp_lifecycle
    controller_interface::controller_interface
    hardware_interface::hardware_interface
    pluginlib::pluginlib
    tf2_ros::tf2_ros
    tf2_eigen::tf2_eigen
    ${tf2_geometry_msgs_TARGETS}
    urdf::urdf
    halley_ik::halley_ik
    capsule_collision::capsule_collision
    Eigen3::Eigen
    eef_teleop_controller_parameters
  )

  ament_add_gmock(test_cycle_stepper test/test_cycle_stepper.cpp TIMEOUT 120)
  target_link_libraries(
    test_cycle_stepper
    eef_teleop_controller_core
    ament_index_cpp::ament_index_cpp
  )

  ament_add_gmock(test_stepper_fuzz test/test_stepper_fuzz.cpp TIMEOUT 120)
  target_link_libraries(
    test_stepper_fuzz
    eef_teleop_controller_core
    ament_index_cpp::ament_index_cpp
  )

  ament_add_gmock(test_eef_teleop_controller
    test/test_eef_teleop_controller.cpp
  )
  target_include_directories(
    test_eef_teleop_controller
    PRIVATE ${PROJECT_SOURCE_DIR}/include ${PROJECT_SOURCE_DIR}/test
  )
  target_link_libraries(
    test_eef_teleop_controller
    ${PROJECT_NAME}::eef_teleop_controller_lib_test_doubles
    eef_teleop_controller_core
    ament_index_cpp::ament_index_cpp
    ${lifecycle_msgs_TARGETS}
  )

  add_executable(benchmark_cycle test/benchmark_cycle.cpp)
  target_link_libraries(benchmark_cycle eef_teleop_controller_core ament_index_cpp::ament_index_cpp)
  install(TARGETS benchmark_cycle DESTINATION lib/${PROJECT_NAME})

  ament_add_gmock(test_tf_listener test/test_tf_listener.cpp)
  target_include_directories(test_tf_listener PRIVATE ${PROJECT_SOURCE_DIR}/test)
  target_link_libraries(test_tf_listener eef_teleop_controller_lib ament_index_cpp::ament_index_cpp)
endif()

install(DIRECTORY include/ DESTINATION include/eef_teleop_controller)

install(
  TARGETS eef_teleop_controller_lib eef_teleop_controller_core eef_teleop_controller_parameters
  EXPORT export_eef_teleop_controller
  RUNTIME DESTINATION bin
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  INCLUDES DESTINATION include
)

install(DIRECTORY config/ DESTINATION share/${PROJECT_NAME}/config)

install(FILES eef_teleop_controller.xml DESTINATION share/${PROJECT_NAME})

ament_export_targets(export_eef_teleop_controller HAS_LIBRARY_TARGET)
ament_export_dependencies(${THIS_PACKAGE_INCLUDE_DEPENDS} Eigen3)
ament_package()
