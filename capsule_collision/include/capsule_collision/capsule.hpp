#pragma once

#include <string>
#include <vector>

#include <Eigen/Core>
#include <pinocchio/multibody/model.hpp>

namespace capsule_collision {

/// A capsule defined by two endpoints (in the parent joint frame) and a radius.
/// The capsule is the Minkowski sum of the line segment [p0, p1] and a sphere of radius r.
struct Capsule {
  Eigen::Vector3d p0;  // endpoint 0 in parent joint frame
  Eigen::Vector3d p1;  // endpoint 1 in parent joint frame
  double radius;

  pinocchio::JointIndex parent_joint;           // joint this capsule moves with
  std::vector<std::string> source_link_names;   // contributing link names (1 for non-merged, N for merged)
};

/// A pair of capsule indices to check for collision
struct CapsulePair {
  size_t capsule_a;
  size_t capsule_b;
};

/// Result of a distance query between two capsules
struct DistanceResult {
  double distance;            // signed distance (negative = penetration)
  Eigen::Vector3d witness_a;  // closest point on capsule A centerline (world frame)
  Eigen::Vector3d witness_b;  // closest point on capsule B centerline (world frame)
  double t_a;                 // parameter on segment A [0,1]
  double t_b;                 // parameter on segment B [0,1]
};

}  // namespace capsule_collision
