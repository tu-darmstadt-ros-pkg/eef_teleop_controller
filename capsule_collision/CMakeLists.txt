cmake_minimum_required(VERSION 3.14)
project(capsule_collision)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(pinocchio REQUIRED)
find_package(coal REQUIRED)
find_package(tinyxml2 REQUIRED)

# Library (SRDF/URDF parsing requires compilation)
add_library(
  ${PROJECT_NAME}
  SHARED
  src/capsule_model.cpp
  src/minimum_enclosing_capsule.cpp
  src/capsule_approximation.cpp
  src/fcl_collision_provider.cpp
)
target_include_directories(
  ${PROJECT_NAME}
  PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>
)
target_link_libraries(
  ${PROJECT_NAME}
  PUBLIC Eigen3::Eigen pinocchio::pinocchio coal::coal tinyxml2::tinyxml2
)

# Install
install(
  TARGETS ${PROJECT_NAME}
  EXPORT ${PROJECT_NAME}Targets
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/ DESTINATION include)
# Simplified robot models, the tests of eef_teleop_controller load them too
install(DIRECTORY test/urdf DESTINATION share/${PROJECT_NAME}/test)

# Testing
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(halley_ik REQUIRED)

  ament_add_gtest(test_capsule_approximation test/test_capsule_approximation.cpp)
  target_link_libraries(test_capsule_approximation ${PROJECT_NAME})

  ament_add_gtest(test_capsule_distance test/test_capsule_distance.cpp)
  target_link_libraries(test_capsule_distance ${PROJECT_NAME})

  ament_add_gtest(test_capsule_jacobian test/test_capsule_jacobian.cpp)
  target_link_libraries(test_capsule_jacobian ${PROJECT_NAME})

  ament_add_gtest(test_capsule_placement test/test_capsule_placement.cpp)
  target_link_libraries(test_capsule_placement ${PROJECT_NAME})

  ament_add_gtest(test_multi_capsule test/test_multi_capsule.cpp)
  target_link_libraries(test_multi_capsule ${PROJECT_NAME})

  ament_add_gtest(test_capsule_merging test/test_capsule_merging.cpp)
  target_link_libraries(test_capsule_merging ${PROJECT_NAME})

  ament_add_gtest(test_box_face_containment test/test_box_face_containment.cpp)
  target_link_libraries(test_box_face_containment ${PROJECT_NAME})

  ament_add_gtest(test_capsule_benchmark test/test_capsule_benchmark.cpp
    TIMEOUT 300
  )
  target_link_libraries(test_capsule_benchmark ${PROJECT_NAME})

  ament_add_gtest(test_capsule_tightness test/test_capsule_tightness.cpp)
  target_link_libraries(test_capsule_tightness ${PROJECT_NAME})

  ament_add_gtest(test_fcl_collision_provider test/test_fcl_collision_provider.cpp)
  target_link_libraries(test_fcl_collision_provider ${PROJECT_NAME} halley_ik::halley_ik)

  ament_add_gtest(test_capsule_volume_benchmark test/test_capsule_volume_benchmark.cpp
    TIMEOUT 300
  )
  target_link_libraries(test_capsule_volume_benchmark ${PROJECT_NAME})
endif()

ament_export_targets(${PROJECT_NAME}Targets HAS_LIBRARY_TARGET)
ament_export_dependencies(Eigen3 pinocchio coal tinyxml2)
ament_package()
