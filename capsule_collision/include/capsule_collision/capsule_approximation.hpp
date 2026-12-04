#pragma once

#include <limits>
#include <string>
#include <vector>

#include <Eigen/Core>

#include <coal/shape/geometric_shapes.h>

#include <capsule_collision/capsule.hpp>

namespace capsule_collision
{

namespace detail
{

/// Cover a disk of radius R with circles of radius r (r < R).
/// Returns 2D center positions (x, y) of the covering circles.
std::vector<Eigen::Vector2d> coverDisk( double R, double r );

/// Cover a rectangle of full sides (a, b) with circles of radius r.
/// Returns 2D center positions within the rectangle (centered at origin).
std::vector<Eigen::Vector2d> coverRectangle( double a, double b, double r );

} // namespace detail

/// Convert an coal collision geometry into one or more bounding capsules.
///
/// Supported shapes:
///   - Cylinder: single capsule if radius <= max_excess, else multiple parallel capsules
///               covering the circular cross-section
///   - Capsule:  direct copy (always single)
///   - Sphere:   degenerate capsule (p0 = p1 = origin, always single)
///   - Box:      single capsule if bounding circle of cross-section <= max_excess,
///               else grid of parallel capsules covering the rectangular cross-section
///
/// Every point of the original geometry is guaranteed to lie inside at least one capsule.
/// max_excess bounds how far any capsule surface extends beyond the original geometry.
///
/// Endpoints are in the geometry object's local frame. The caller is responsible for
/// transforming them to the parent joint frame using GeometryObject::placement.
///
/// @param max_excess  Maximum allowed excess distance. Default infinity = single bounding capsule.
std::vector<Capsule>
approximateCapsules( const coal::CollisionGeometry &geometry, pinocchio::JointIndex parent_joint,
                     const std::string &link_name,
                     double max_excess = std::numeric_limits<double>::infinity() );

} // namespace capsule_collision
