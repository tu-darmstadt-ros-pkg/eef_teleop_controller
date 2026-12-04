#include <pinocchio/fwd.hpp>

#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/multibody/geometry.hpp>
#include <pinocchio/parsers/urdf.hpp>

#include <tinyxml2.h>

#include <algorithm>
#include <cmath>
#include <map>
#include <sstream>
#include <stdexcept>
#include <unordered_set>

#include <capsule_collision/capsule_approximation.hpp>
#include <capsule_collision/capsule_model.hpp>
#include <capsule_collision/minimum_enclosing_capsule.hpp>

namespace capsule_collision
{

namespace
{

/// Transform capsule endpoints and sphere centers from geometry-local to joint frame,
/// then append to model vectors.
void appendTransformed( const pinocchio::SE3 &placement, std::vector<Capsule> &caps,
                        const std::vector<WeightedSphere> &spheres,
                        std::vector<Capsule> &capsules_out,
                        std::vector<std::vector<WeightedSphere>> &sphere_groups_out )
{
  std::vector<WeightedSphere> transformed_spheres;
  transformed_spheres.reserve( spheres.size() );
  for ( const auto &s : spheres ) {
    transformed_spheres.push_back( { placement.act( s.center ), s.radius } );
  }

  for ( auto &cap : caps ) {
    cap.p0 = placement.act( cap.p0 );
    cap.p1 = placement.act( cap.p1 );
    capsules_out.push_back( std::move( cap ) );
    sphere_groups_out.push_back( transformed_spheres );
  }
}

/// Find the split link that is an ancestor of (or equal to) the given frame.
/// Returns the split link name, or empty string if no split link is an ancestor.
std::string findSplitAncestor( const pinocchio::Model &model, pinocchio::FrameIndex frame_idx,
                               const std::unordered_set<std::string> &split_link_set )
{
  pinocchio::FrameIndex current = frame_idx;
  while ( current > 0 ) {
    const auto &frame = model.frames[current];
    if ( split_link_set.count( frame.name ) ) {
      return frame.name;
    }
    current = frame.parentFrame;
  }
  return "";
}

} // anonymous namespace

CapsuleModel::CapsuleModel( const pinocchio::Model &model, const std::string &urdf_string,
                            const std::string &srdf_string, double max_excess,
                            int max_capsules_per_group, const std::vector<std::string> &split_links,
                            const capsule_collision::SplitOptions &split_options )
    : nv_( model.nv )
{
  // Build geometry model from URDF
  std::istringstream urdf_stream( urdf_string );
  pinocchio::urdf::buildGeom( model, urdf_stream, pinocchio::COLLISION, geom_model_ );

  const std::unordered_set<std::string> split_link_set( split_links.begin(), split_links.end() );

  // Box faces between samples may leak out of split capsules, so bound the gap by max_excess
  const double box_sample_spacing =
      std::isfinite( max_excess ) ? std::max( 1e-3, 2.0 * max_excess ) : 0.02;

  // Group geometry objects by (parentJoint, split_ancestor) so that geometries under
  // a split link get their own group even if Pinocchio folds them into the same joint.
  // Key: (joint_id, split_ancestor_name) where empty string = no split ancestor.
  using GroupKey = std::pair<size_t, std::string>;
  std::map<GroupKey, std::vector<size_t>> groups;
  for ( size_t i = 0; i < geom_model_.geometryObjects.size(); ++i ) {
    const auto &geom_obj = geom_model_.geometryObjects[i];
    size_t joint_id = geom_obj.parentJoint;
    std::string split_ancestor;
    if ( !split_link_set.empty() ) {
      split_ancestor = findSplitAncestor( model, geom_obj.parentFrame, split_link_set );
    }
    groups[{ joint_id, split_ancestor }].push_back( i );
  }

  for ( const auto &[group_key, geom_indices] : groups ) {
    const size_t joint_id = group_key.first;

    if ( geom_indices.size() == 1 ) {
      // A single geometry gets the exact analytic capsule
      const auto &geom_obj = geom_model_.geometryObjects[geom_indices[0]];
      const std::string &frame_name = model.frames[geom_obj.parentFrame].name;

      try {
        auto spheres = extractWeightedSpheres( *geom_obj.geometry, box_sample_spacing );
        auto caps =
            approximateCapsules( *geom_obj.geometry, static_cast<pinocchio::JointIndex>( joint_id ),
                                 frame_name, max_excess );
        appendTransformed( geom_obj.placement, caps, spheres, capsules_, sphere_groups_ );
      } catch ( const std::runtime_error & ) {
        // Meshes get no capsule
      }
    } else {
      // Compare (A) PCA splitting of the pooled spheres with (B) greedy merging of per-geometry capsules
      bool has_unsupported = false;

      std::vector<Capsule> per_geom_caps;
      std::vector<std::vector<WeightedSphere>> per_geom_spheres;
      std::vector<WeightedSphere> all_spheres;
      std::vector<std::string> all_source_links;
      std::vector<size_t> geometry_boundaries;

      for ( size_t idx : geom_indices ) {
        const auto &geom_obj = geom_model_.geometryObjects[idx];
        const std::string &frame_name = model.frames[geom_obj.parentFrame].name;

        try {
          auto spheres = extractWeightedSpheres( *geom_obj.geometry, box_sample_spacing );
          for ( auto &s : spheres ) { s.center = geom_obj.placement.act( s.center ); }

          geometry_boundaries.push_back( all_spheres.size() );
          all_spheres.insert( all_spheres.end(), spheres.begin(), spheres.end() );

          auto geom_cap = minimumEnclosingCapsule(
              spheres, static_cast<pinocchio::JointIndex>( joint_id ), { frame_name } );
          per_geom_caps.push_back( std::move( geom_cap ) );
          per_geom_spheres.push_back( std::move( spheres ) );

          if ( std::find( all_source_links.begin(), all_source_links.end(), frame_name ) ==
               all_source_links.end() ) {
            all_source_links.push_back( frame_name );
          }
        } catch ( const std::runtime_error & ) {
          has_unsupported = true;
        }
      }

      if ( has_unsupported ) {
        for ( size_t idx : geom_indices ) {
          const auto &geom_obj = geom_model_.geometryObjects[idx];
          const std::string &frame_name = model.frames[geom_obj.parentFrame].name;
          try {
            auto spheres = extractWeightedSpheres( *geom_obj.geometry, box_sample_spacing );
            auto caps = approximateCapsules( *geom_obj.geometry,
                                             static_cast<pinocchio::JointIndex>( joint_id ),
                                             frame_name, max_excess );
            appendTransformed( geom_obj.placement, caps, spheres, capsules_, sphere_groups_ );
          } catch ( const std::runtime_error & ) {
            // skip
          }
        }
      } else if ( !all_spheres.empty() ) {
        auto split_result = minimumEnclosingCapsules(
            all_spheres, static_cast<pinocchio::JointIndex>( joint_id ), all_source_links,
            max_capsules_per_group, split_options, geometry_boundaries );

        auto merge_result =
            greedyMergeCapsules( per_geom_caps, per_geom_spheres, max_capsules_per_group );

        double split_vol = 0.0;
        for ( const auto &cap : split_result.capsules ) split_vol += capsuleVolume( cap );
        double merge_vol = 0.0;
        for ( const auto &cap : merge_result.capsules ) merge_vol += capsuleVolume( cap );

        auto *best = detail::preferCapsuleFit( split_result.capsules.size(), split_vol,
                                               merge_result.capsules.size(), merge_vol )
                         ? &split_result
                         : &merge_result;
        for ( size_t ci = 0; ci < best->capsules.size(); ++ci ) {
          capsules_.push_back( std::move( best->capsules[ci] ) );
          sphere_groups_.push_back( std::move( best->sphere_groups[ci] ) );
        }
      }
    }
  }

  world_capsules_.resize( capsules_.size() );

  // Parse SRDF and generate collision pairs
  auto disabled_pairs = parseSRDF( srdf_string );
  generatePairs( disabled_pairs );

  // Pre-compute radius sums per pair (avoids indirection in hot loop)
  pair_radius_sums_.resize( pairs_.size() );
  for ( size_t pi = 0; pi < pairs_.size(); ++pi ) {
    pair_radius_sums_[pi] =
        capsules_[pairs_[pi].capsule_a].radius + capsules_[pairs_[pi].capsule_b].radius;
  }

  J_workspace_.resize( 6, nv_ );
}

void CapsuleModel::updatePlacements( const pinocchio::Model & /* model */, pinocchio::Data &data )
{
  for ( size_t i = 0; i < capsules_.size(); ++i ) {
    const auto &cap = capsules_[i];
    const pinocchio::SE3 &oMj = data.oMi[cap.parent_joint];
    world_capsules_[i].p0 = oMj.act( cap.p0 );
    world_capsules_[i].p1 = oMj.act( cap.p1 );
  }
}

MinDistanceResult CapsuleModel::computeMinPairDistance() const
{
  MinDistanceResult result;

  for ( size_t pi = 0; pi < pairs_.size(); ++pi ) {
    const auto &pair = pairs_[pi];
    const auto &wa = world_capsules_[pair.capsule_a];
    const auto &wb = world_capsules_[pair.capsule_b];
    const double r_sum = pair_radius_sums_[pi];

    double t_a, t_b;
    const double dist_sq = segmentSegmentDistanceSq( wa.p0, wa.p1, wb.p0, wb.p1, t_a, t_b );

    // Skip sqrt when this pair can't possibly beat current best:
    // distance = sqrt(dist_sq) - r_sum >= best  ⟺  dist_sq >= (best + r_sum)²
    const double threshold = result.distance + r_sum;
    if ( threshold > 0.0 && dist_sq >= threshold * threshold ) {
      continue;
    }

    const double distance = std::sqrt( dist_sq ) - r_sum;

    if ( distance < result.distance ) {
      result.distance = distance;
      result.pair_idx = pi;
      result.t_a = t_a;
      result.t_b = t_b;
    }
  }

  return result;
}

void CapsuleModel::addWitnessJacobian( const Capsule &cap, const WorldCapsule &wc, double t,
                                       double sign, const Eigen::Vector3d &n,
                                       const pinocchio::Model &model, pinocchio::Data &data,
                                       Eigen::Ref<Eigen::RowVectorXd> dd_dq_out ) const
{
  const pinocchio::JointIndex joint_id = cap.parent_joint;

  J_workspace_.setZero();
  pinocchio::getJointJacobian( model, data, joint_id, pinocchio::LOCAL_WORLD_ALIGNED, J_workspace_ );

  const Eigen::Vector3d &frame_origin = data.oMi[joint_id].translation();
  const auto J_lin = J_workspace_.topRows<3>();
  const auto J_ang = J_workspace_.bottomRows<3>();

  const Eigen::Vector3d w = ( 1.0 - t ) * wc.p0 + t * wc.p1;
  const Eigen::Vector3d r = w - frame_origin;

  // n^T (J_lin - [r]x J_ang) = n^T J_lin - (n x r)^T J_ang
  const Eigen::Vector3d m = n.cross( r );
  // Two products keep Eigen from building a 3 x nv temporary
  dd_dq_out.noalias() += sign * n.transpose() * J_lin;
  dd_dq_out.noalias() -= sign * m.transpose() * J_ang;
}

std::vector<DistanceResult> CapsuleModel::computeAllDistances() const
{
  std::vector<DistanceResult> results;
  results.reserve( pairs_.size() );

  for ( const auto &pair : pairs_ ) {
    const auto &wa = world_capsules_[pair.capsule_a];
    const auto &wb = world_capsules_[pair.capsule_b];

    results.push_back( capsuleDistance( wa.p0, wa.p1, capsules_[pair.capsule_a].radius, wb.p0,
                                        wb.p1, capsules_[pair.capsule_b].radius ) );
  }

  return results;
}

std::vector<CapsuleModel::DistanceWithJacobian>
CapsuleModel::computeDistancesWithJacobians( const pinocchio::Model &model, pinocchio::Data &data,
                                             double threshold ) const
{
  std::vector<DistanceWithJacobian> results;

  for ( size_t pi = 0; pi < pairs_.size(); ++pi ) {
    const auto &pair = pairs_[pi];
    const auto &cap_a = capsules_[pair.capsule_a];
    const auto &cap_b = capsules_[pair.capsule_b];
    const auto &wa = world_capsules_[pair.capsule_a];
    const auto &wb = world_capsules_[pair.capsule_b];

    DistanceResult dist = capsuleDistance( wa.p0, wa.p1, cap_a.radius, wb.p0, wb.p1, cap_b.radius );

    if ( dist.distance > threshold ) {
      continue;
    }

    const Eigen::Vector3d diff = dist.witness_a - dist.witness_b;
    const double segment_dist = diff.norm();
    const Eigen::Vector3d n = ( segment_dist > 1e-12 ) ? Eigen::Vector3d( diff / segment_dist )
                                                       : Eigen::Vector3d::UnitZ();

    Eigen::RowVectorXd dd_dq = Eigen::RowVectorXd::Zero( nv_ );
    addWitnessJacobian( cap_a, wa, dist.t_a, +1.0, n, model, data, dd_dq );
    addWitnessJacobian( cap_b, wb, dist.t_b, -1.0, n, model, data, dd_dq );

    results.push_back( { pi, dist, std::move( dd_dq ) } );
  }

  return results;
}

// ============================================================================
// SRDF parsing and pair generation
// ============================================================================

std::set<std::pair<std::string, std::string>> CapsuleModel::parseSRDF( const std::string &srdf_string )
{
  std::set<std::pair<std::string, std::string>> disabled;

  if ( srdf_string.empty() ) {
    return disabled;
  }

  tinyxml2::XMLDocument doc;
  if ( doc.Parse( srdf_string.c_str() ) != tinyxml2::XML_SUCCESS ) {
    throw std::runtime_error( "[CapsuleModel] Failed to parse SRDF string" );
  }

  const auto *robot = doc.FirstChildElement( "robot" );
  if ( !robot ) {
    return disabled;
  }

  for ( auto *elem = robot->FirstChildElement( "disable_collisions" ); elem != nullptr;
        elem = elem->NextSiblingElement( "disable_collisions" ) ) {
    const char *link1 = elem->Attribute( "link1" );
    const char *link2 = elem->Attribute( "link2" );
    if ( link1 && link2 ) {
      // Canonical ordering: alphabetically sorted pair
      std::string l1( link1 ), l2( link2 );
      if ( l1 > l2 )
        std::swap( l1, l2 );
      disabled.emplace( std::move( l1 ), std::move( l2 ) );
    }
  }

  return disabled;
}

void CapsuleModel::generatePairs( const std::set<std::pair<std::string, std::string>> &disabled_pairs )
{
  pairs_.clear();

  for ( size_t i = 0; i < capsules_.size(); ++i ) {
    for ( size_t j = i + 1; j < capsules_.size(); ++j ) {
      // Skip pairs on the same rigid body (same parent joint)
      if ( capsules_[i].parent_joint == capsules_[j].parent_joint ) {
        continue;
      }

      // For merged capsules with multiple source_link_names, the pair is disabled
      // only if ALL combinations of source link names are in the disabled set.
      bool all_disabled = true;
      for ( const auto &name_i : capsules_[i].source_link_names ) {
        for ( const auto &name_j : capsules_[j].source_link_names ) {
          // Canonical ordering without copying: compare references, look up with temp pair
          const auto &[lo, hi] =
              ( name_i < name_j ) ? std::tie( name_i, name_j ) : std::tie( name_j, name_i );

          if ( disabled_pairs.count( { lo, hi } ) == 0 ) {
            all_disabled = false;
            break;
          }
        }
        if ( !all_disabled )
          break;
      }

      if ( all_disabled )
        continue;

      pairs_.push_back( { i, j } );
    }
  }
}

} // namespace capsule_collision
