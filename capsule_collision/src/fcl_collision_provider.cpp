#include <pinocchio/fwd.hpp>

#include "capsule_collision/fcl_collision_provider.hpp"

#include <algorithm>
#include <limits>
#include <map>
#include <sstream>
#include <stdexcept>
#include <unordered_set>
#include <utility>

#include <coal/BVH/BVH_model.h>
#include <pinocchio/algorithm/geometry.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/collision/distance.hpp>
#include <pinocchio/multibody/geometry.hpp>
#include <pinocchio/parsers/srdf.hpp>
#include <pinocchio/parsers/urdf.hpp>

#include "capsule_collision/capsule_approximation.hpp"
#include "capsule_collision/capsule_distance.hpp"
#include "capsule_collision/capsule_model.hpp"

namespace capsule_collision
{

namespace
{

/// Merged link capsules enclose sampled boxes only to about 1 mm, the filters keep this margin
constexpr double kFilterMargin = 0.002;

/// Vertices may lie this far outside a face plane of a mesh that counts as convex (m)
constexpr double kConvexTolerance = 1e-6;

/// Closed, every edge shared by exactly two faces, and no face plane has vertices on both sides
bool isConvex( const coal::BVHModelBase &mesh )
{
  if ( !mesh.vertices || !mesh.tri_indices || mesh.tri_indices->empty() ) {
    return false;
  }
  // Coal's support search climbs the hull edge graph, which an open patch leaves incomplete
  std::map<std::pair<coal::Triangle::index_type, coal::Triangle::index_type>, int> faces_at;
  for ( const auto &t : *mesh.tri_indices ) {
    for ( int i = 0; i < 3; ++i ) { ++faces_at[std::minmax( t[i], t[( i + 1 ) % 3] )]; }
  }
  if ( std::any_of( faces_at.begin(), faces_at.end(),
                    []( const auto &e ) { return e.second != 2; } ) ) {
    return false;
  }
  const auto &v = *mesh.vertices;
  // O(T V) per mesh at load time, a hull comparison would scale to large meshes
  for ( const auto &t : *mesh.tri_indices ) {
    const coal::Vec3s n = ( v[t[1]] - v[t[0]] ).cross( v[t[2]] - v[t[0]] );
    const double area = n.norm();
    if ( area < 1e-12 ) {
      continue;
    }
    double below = 0.0;
    double above = 0.0;
    for ( const auto &p : v ) {
      const double d = n.dot( p - v[t[0]] ) / area;
      below = std::min( below, d );
      above = std::max( above, d );
    }
    if ( below < -kConvexTolerance && above > kConvexTolerance ) {
      return false;
    }
  }
  return true;
}

} // namespace

struct FclCollisionProvider::Impl {
  pinocchio::GeometryModel geom_model;
  pinocchio::GeometryData geom_data;

  Eigen::MatrixXd J1_workspace;
  Eigen::MatrixXd J2_workspace;

  // Capsule lower bounds pick the pairs that need an exact coal query. One capsule per joint
  // filters first, one capsule per primitive second.
  std::unique_ptr<capsule_collision::CapsuleModel> link_capsules;
  std::vector<std::vector<std::size_t>> pairs_behind; ///< active pairs per link capsule pair
  std::vector<std::size_t> uncovered; ///< active pairs without a capsule bound, always exact
  std::vector<capsule_collision::Capsule> primitive; ///< per geometry, in its own frame
  std::vector<char> has_primitive;
  std::vector<std::pair<Eigen::Vector3d, Eigen::Vector3d>> primitive_world;
  std::vector<std::size_t> closest;   ///< pairs of the last query, closest first
  std::vector<double> capsule_margin; ///< horizon times the speed bound per link capsule
  std::vector<double> pair_threshold; ///< per geometry pair at the last query
  std::vector<std::pair<double, std::size_t>> by_bound;

  Impl() : geom_data( geom_model ) { }

  void init( const pinocchio::Model &model, const std::string &urdf_string,
             const std::string &srdf_string, const std::vector<int> &chain_v_indices )
  {
    std::istringstream urdf_stream( urdf_string );
    pinocchio::urdf::buildGeom( model, urdf_stream, pinocchio::COLLISION, geom_model );
    // Coal walks a BVH over every triangle of a mesh, a convex shape gets GJK and a depth
    for ( auto &object : geom_model.geometryObjects ) {
      const auto mesh = std::dynamic_pointer_cast<coal::BVHModelBase>( object.geometry );
      if ( mesh && isConvex( *mesh ) ) {
        mesh->buildConvexRepresentation( false );
        object.geometry = mesh->convex;
      }
    }

    geom_model.addAllCollisionPairs();
    if ( !srdf_string.empty() ) {
      pinocchio::srdf::removeCollisionPairsFromXML( model, geom_model, srdf_string );
    }

    removeAdjacentPairs( model );
    geom_data = pinocchio::GeometryData( geom_model );
    deactivateIrrelevantPairs( model, chain_v_indices );

    J1_workspace = Eigen::MatrixXd::Zero( 6, model.nv );
    J2_workspace = Eigen::MatrixXd::Zero( 6, model.nv );
    // Coal warm starts the support hint per pair, a cached guess lets exactDistance reset it
    for ( auto &request : geom_data.distanceRequests ) {
      request = coal::DistanceRequest( true );
      request.gjk_initial_guess = coal::GJKInitialGuess::CachedGuess;
    }
    buildCapsuleFilter( model, urdf_string, srdf_string );
  }

  void buildCapsuleFilter( const pinocchio::Model &model, const std::string &urdf_string,
                           const std::string &srdf_string )
  {
    const std::size_t n_geoms = geom_model.geometryObjects.size();
    primitive.resize( n_geoms );
    has_primitive.assign( n_geoms, 0 );
    primitive_world.resize( n_geoms );
    for ( std::size_t g = 0; g < n_geoms; ++g ) {
      const auto &object = geom_model.geometryObjects[g];
      try {
        primitive[g] = capsule_collision::approximateCapsules( *object.geometry, object.parentJoint,
                                                               object.name )
                           .front();
        has_primitive[g] = 1;
      } catch ( const std::runtime_error & ) {
        // Meshes have no capsule, their pairs always get the exact query
      }
    }

    link_capsules =
        std::make_unique<capsule_collision::CapsuleModel>( model, urdf_string, srdf_string );
    std::map<pinocchio::JointIndex, int> capsule_of_joint;
    for ( std::size_t c = 0; c < link_capsules->capsules().size(); ++c ) {
      const auto joint = link_capsules->capsules()[c].parent_joint;
      // A joint with several capsules has no single bound
      capsule_of_joint[joint] = capsule_of_joint.count( joint ) ? -1 : static_cast<int>( c );
    }
    std::map<std::pair<int, int>, std::size_t> capsule_pair;
    for ( std::size_t p = 0; p < link_capsules->pairs().size(); ++p ) {
      const auto &pr = link_capsules->pairs()[p];
      const int a = static_cast<int>( pr.capsule_a );
      const int b = static_cast<int>( pr.capsule_b );
      capsule_pair[{ std::min( a, b ), std::max( a, b ) }] = p;
    }

    pairs_behind.assign( link_capsules->pairs().size(), {} );
    uncovered.clear();
    for ( std::size_t k = 0; k < geom_model.collisionPairs.size(); ++k ) {
      if ( !geom_data.activeCollisionPairs[k] ) {
        continue;
      }
      const auto &cp = geom_model.collisionPairs[k];
      auto capsule = [&]( std::size_t g ) {
        const auto it = capsule_of_joint.find( geom_model.geometryObjects[g].parentJoint );
        return has_primitive[g] && it != capsule_of_joint.end() ? it->second : -1;
      };
      const int a = capsule( cp.first );
      const int b = capsule( cp.second );
      const auto it = a >= 0 && b >= 0 ? capsule_pair.find( { std::min( a, b ), std::max( a, b ) } )
                                       : capsule_pair.end();
      if ( it == capsule_pair.end() ) {
        uncovered.push_back( k );
      } else {
        pairs_behind[it->second].push_back( k );
      }
    }
    capsule_margin.assign( link_capsules->capsules().size(), 0.0 );
    pair_threshold.assign( geom_model.collisionPairs.size(), 0.0 );
    closest.reserve( geom_model.collisionPairs.size() );
    by_bound.reserve( geom_model.collisionPairs.size() );
  }

  void updatePlacements( const pinocchio::Model &model, pinocchio::Data &data )
  {
    pinocchio::updateGeometryPlacements( model, data, geom_model, geom_data );
    link_capsules->updatePlacements( model, data );
    for ( std::size_t g = 0; g < primitive.size(); ++g ) {
      if ( has_primitive[g] ) {
        const auto &M = geom_data.oMg[g];
        primitive_world[g] = { M.act( primitive[g].p0 ), M.act( primitive[g].p1 ) };
      }
    }
  }

  /// Lower bound of a pair's distance from the primitive capsules, -inf without capsules
  double primitiveBound( std::size_t k ) const
  {
    const auto &cp = geom_model.collisionPairs[k];
    if ( !has_primitive[cp.first] || !has_primitive[cp.second] ) {
      return -std::numeric_limits<double>::infinity();
    }
    const auto &a = primitive_world[cp.first];
    const auto &b = primitive_world[cp.second];
    return capsule_collision::capsuleDistance( a.first, a.second, primitive[cp.first].radius,
                                               b.first, b.second, primitive[cp.second].radius )
        .distance;
  }

  /// Exact distance, it also stores the witness points in geom_data
  double exactDistance( std::size_t k )
  {
    // Coal defaults, so a query does not depend on earlier ones
    auto &r = geom_data.distanceRequests[k];
    r.cached_gjk_guess = coal::Vec3s( 1, 0, 0 );
    r.cached_support_func_guess.setZero();
    return pinocchio::computeDistance( geom_model, geom_data, k ).min_distance;
  }

  void removeAdjacentPairs( const pinocchio::Model &model )
  {
    // Links joined by fixed joints form one body, so adjacency is decided between actuated ancestors
    std::vector<pinocchio::JointIndex> actuated_ancestor( model.njoints, 0 );
    for ( pinocchio::JointIndex j = 1; j < static_cast<pinocchio::JointIndex>( model.njoints ); ++j ) {
      pinocchio::JointIndex a = j;
      while ( a != 0 && model.nvs[a] == 0 ) { a = model.parents[a]; }
      actuated_ancestor[j] = a;
    }

    std::vector<pinocchio::CollisionPair> filtered;
    filtered.reserve( geom_model.collisionPairs.size() );

    for ( const auto &cp : geom_model.collisionPairs ) {
      const pinocchio::JointIndex j1 = geom_model.geometryObjects[cp.first].parentJoint;
      const pinocchio::JointIndex j2 = geom_model.geometryObjects[cp.second].parentJoint;
      const pinocchio::JointIndex a1 = actuated_ancestor[j1];
      const pinocchio::JointIndex a2 = actuated_ancestor[j2];

      if ( a1 == a2 ) {
        continue;
      }

      bool is_adjacent = false;
      {
        pinocchio::JointIndex p = model.parents[a2];
        while ( p != 0 && model.nvs[p] == 0 ) { p = model.parents[p]; }
        if ( p == a1 ) {
          is_adjacent = true;
        }
      }
      if ( !is_adjacent ) {
        pinocchio::JointIndex p = model.parents[a1];
        while ( p != 0 && model.nvs[p] == 0 ) { p = model.parents[p]; }
        if ( p == a2 ) {
          is_adjacent = true;
        }
      }

      if ( !is_adjacent ) {
        filtered.push_back( cp );
      }
    }

    geom_model.collisionPairs = std::move( filtered );

    // Pinocchio looks pairs up by this mapping, so it must follow the filtered indices
    geom_model.collisionPairMapping.setConstant( -1 );
    for ( std::size_t k = 0; k < geom_model.collisionPairs.size(); ++k ) {
      const auto &cp = geom_model.collisionPairs[k];
      const auto i1 = static_cast<Eigen::DenseIndex>( cp.first );
      const auto i2 = static_cast<Eigen::DenseIndex>( cp.second );
      geom_model.collisionPairMapping( i1, i2 ) = static_cast<int>( k );
      geom_model.collisionPairMapping( i2, i1 ) = static_cast<int>( k );
    }
  }

  /// The chain changes a pair's distance only if a chain joint lies between its two bodies,
  /// so pairs whose bodies share the deepest chain ancestor are deactivated
  void deactivateIrrelevantPairs( const pinocchio::Model &model,
                                  const std::vector<int> &chain_v_indices )
  {
    if ( chain_v_indices.empty() ) {
      return;
    }
    std::unordered_set<pinocchio::JointIndex> chain_joints;
    for ( pinocchio::JointIndex jid = 1; jid < static_cast<pinocchio::JointIndex>( model.njoints );
          ++jid ) {
      for ( int v_idx : chain_v_indices ) {
        if ( model.nvs[jid] > 0 && model.idx_vs[jid] == v_idx ) {
          chain_joints.insert( jid );
        }
      }
    }
    std::vector<pinocchio::JointIndex> deepest_chain( model.njoints, 0 );
    for ( pinocchio::JointIndex jid = 1; jid < static_cast<pinocchio::JointIndex>( model.njoints );
          ++jid ) {
      for ( pinocchio::JointIndex j = jid; j != 0; j = model.parents[j] ) {
        if ( chain_joints.count( j ) ) {
          deepest_chain[jid] = j;
          break;
        }
      }
    }
    for ( std::size_t k = 0; k < geom_model.collisionPairs.size(); ++k ) {
      const auto &cp = geom_model.collisionPairs[k];
      const pinocchio::JointIndex j1 = geom_model.geometryObjects[cp.first].parentJoint;
      const pinocchio::JointIndex j2 = geom_model.geometryObjects[cp.second].parentJoint;
      if ( deepest_chain[j1] == deepest_chain[j2] ) {
        geom_data.activeCollisionPairs[k] = false;
      }
    }
  }

  std::size_t countActivePairs() const
  {
    std::size_t count = 0;
    for ( std::size_t k = 0; k < geom_model.collisionPairs.size(); ++k ) {
      if ( geom_data.activeCollisionPairs[k] ) {
        ++count;
      }
    }
    return count;
  }
};

FclCollisionProvider::FclCollisionProvider( const pinocchio::Model &model,
                                            const std::string &urdf_string,
                                            const std::string &srdf_string,
                                            const std::vector<int> &chain_v_indices, int chain_nv )
    : impl_( std::make_unique<Impl>() ), chain_v_indices_( chain_v_indices ), chain_nv_( chain_nv )
{
  if ( chain_nv_ > kMaxChainDof ) {
    throw std::invalid_argument( "FclCollisionProvider supports up to " +
                                 std::to_string( kMaxChainDof ) + " chain joints, got " +
                                 std::to_string( chain_nv_ ) );
  }
  impl_->init( model, urdf_string, srdf_string, chain_v_indices );
}

FclCollisionProvider::~FclCollisionProvider() = default;
FclCollisionProvider::FclCollisionProvider( FclCollisionProvider && ) noexcept = default;
FclCollisionProvider &FclCollisionProvider::operator=( FclCollisionProvider && ) noexcept = default;

void FclCollisionProvider::computeActiveCollisionPairs( const pinocchio::Model &model,
                                                        pinocchio::Data &data, double threshold,
                                                        std::vector<CollisionPairResult> &results ) const
{
  collectPairs( model, data, threshold, 0.0, nullptr, 0.0, results );
}

void FclCollisionProvider::computeApproachingCollisionPairs(
    const pinocchio::Model &model, pinocchio::Data &data, double threshold, double reach,
    const Eigen::VectorXd &joint_speed, double horizon,
    std::vector<CollisionPairResult> &results ) const
{
  if ( joint_speed.size() != chain_nv_ ) {
    throw std::invalid_argument( "joint_speed has " + std::to_string( joint_speed.size() ) +
                                 " entries for " + std::to_string( chain_nv_ ) + " chain joints" );
  }
  collectPairs( model, data, threshold, reach, &joint_speed, horizon, results );
}

void FclCollisionProvider::collectPairs( const pinocchio::Model &model, pinocchio::Data &data,
                                         double threshold, double reach,
                                         const Eigen::VectorXd *joint_speed, double horizon,
                                         std::vector<CollisionPairResult> &results ) const
{
  results.clear();
  auto &d = *impl_;

  if ( d.geom_model.collisionPairs.empty() ) {
    return;
  }

  d.updatePlacements( model, data );
  auto &heap = d.closest;
  heap.clear();
  const auto &caps = d.link_capsules->capsules();
  const auto &world = d.link_capsules->worldCapsules();
  if ( joint_speed ) {
    for ( std::size_t c = 0; c < caps.size(); ++c ) {
      const pinocchio::JointIndex joint = caps[c].parent_joint;
      d.J1_workspace.setZero();
      pinocchio::getJointJacobian( model, data, joint, pinocchio::LOCAL_WORLD_ALIGNED,
                                   d.J1_workspace );
      const Eigen::Vector3d r0 = world[c].p0 - data.oMi[joint].translation();
      const Eigen::Vector3d r1 = world[c].p1 - data.oMi[joint].translation();
      // The point speed |v + w x r| is convex in r, so the capsule ends bound the segment
      double speed = 0.0;
      for ( int i = 0; i < chain_nv_; ++i ) {
        const auto column = d.J1_workspace.col( chain_v_indices_[i] );
        const Eigen::Vector3d v = column.head<3>();
        const Eigen::Vector3d w = column.tail<3>();
        speed += ( *joint_speed )( i ) *
                 ( std::max( ( v + w.cross( r0 ) ).norm(), ( v + w.cross( r1 ) ).norm() ) +
                   ( caps[c].radius + kFilterMargin ) * w.norm() );
      }
      d.capsule_margin[c] = horizon * speed;
    }
  }
  // Candidates by a lower bound of their distance
  d.by_bound.clear();
  for ( std::size_t p = 0; p < d.pairs_behind.size(); ++p ) {
    if ( d.pairs_behind[p].empty() ) {
      continue;
    }
    const auto &pr = d.link_capsules->pairs()[p];
    const double pair_threshold = joint_speed
                                      ? std::max( threshold, reach + d.capsule_margin[pr.capsule_a] +
                                                                 d.capsule_margin[pr.capsule_b] )
                                      : threshold;
    const double bound_limit = pair_threshold + kFilterMargin;
    const double bound =
        capsule_collision::capsuleDistance( world[pr.capsule_a].p0, world[pr.capsule_a].p1,
                                            caps[pr.capsule_a].radius, world[pr.capsule_b].p0,
                                            world[pr.capsule_b].p1, caps[pr.capsule_b].radius )
            .distance;
    if ( bound >= bound_limit ) {
      continue;
    }
    for ( std::size_t k : d.pairs_behind[p] ) {
      const double primitive_bound = d.primitiveBound( k );
      if ( primitive_bound < bound_limit ) {
        d.pair_threshold[k] = pair_threshold;
        d.by_bound.emplace_back( std::max( bound, primitive_bound ) - kFilterMargin, k );
      }
    }
  }
  // Nothing bounds the speed of a pair without capsules
  for ( std::size_t k : d.uncovered ) {
    d.pair_threshold[k] = joint_speed ? std::numeric_limits<double>::infinity() : threshold;
    d.by_bound.emplace_back( -std::numeric_limits<double>::infinity(), k );
  }
  std::sort( d.by_bound.begin(), d.by_bound.end() );

  const auto distance = [&d]( std::size_t k ) { return d.geom_data.distanceResults[k].min_distance; };
  const auto closer = [&distance]( std::size_t a, std::size_t b ) {
    return distance( a ) < distance( b );
  };
  // A max heap of the max_pairs closest pairs, exact queries stop once no bound can enter it.
  // Beyond max_pairs close pairs a fast far pair is dropped, close pairs need their damper rows.
  for ( const auto &[lower, k] : d.by_bound ) {
    if ( max_pairs_ > 0 && heap.size() == max_pairs_ && lower > distance( heap.front() ) ) {
      break;
    }
    if ( d.exactDistance( k ) >= d.pair_threshold[k] ) {
      continue;
    }
    heap.push_back( k );
    std::push_heap( heap.begin(), heap.end(), closer );
    if ( max_pairs_ > 0 && heap.size() > max_pairs_ ) {
      std::pop_heap( heap.begin(), heap.end(), closer );
      heap.pop_back();
    }
  }
  std::sort_heap( heap.begin(), heap.end(), closer );

  for ( std::size_t k : heap ) {
    CollisionPairResult &pr = results.emplace_back();
    pr.pair_idx = static_cast<int>( k );
    pr.distance = d.geom_data.distanceResults[k].min_distance;

    ChainRow &dd_dq_chain = pr.dd_dq_chain;
    dd_dq_chain.setZero( chain_nv_ );

    const auto &dres = d.geom_data.distanceResults[k];
    const Eigen::Vector3d p1 = dres.nearest_points[0];
    const Eigen::Vector3d p2 = dres.nearest_points[1];
    pr.point_a = p1;
    pr.point_b = p2;

    if ( p1.allFinite() && p2.allFinite() ) {
      // For penetrating pairs p2 - p1 points into the collision, the separation is the opposite
      const Eigen::Vector3d diff =
          dres.min_distance < 0.0 ? Eigen::Vector3d( p1 - p2 ) : Eigen::Vector3d( p2 - p1 );
      const double dist_norm = diff.norm();
      if ( dist_norm > 1e-12 ) {
        const Eigen::Vector3d n = diff / dist_norm;

        const auto &cp = d.geom_model.collisionPairs[k];
        const pinocchio::JointIndex j1 = d.geom_model.geometryObjects[cp.first].parentJoint;
        const pinocchio::JointIndex j2 = d.geom_model.geometryObjects[cp.second].parentJoint;

        d.J1_workspace.setZero();
        d.J2_workspace.setZero();
        pinocchio::getJointJacobian( model, data, j1, pinocchio::LOCAL_WORLD_ALIGNED, d.J1_workspace );
        pinocchio::getJointJacobian( model, data, j2, pinocchio::LOCAL_WORLD_ALIGNED, d.J2_workspace );

        const Eigen::Vector3d r1 = p1 - data.oMi[j1].translation();
        const Eigen::Vector3d r2 = p2 - data.oMi[j2].translation();

        // dd/dv = n^T * (Jp2 - Jp1) where Jp = J_lin - skew(r) * J_ang, per chain column
        const Eigen::Matrix3d S1 = pinocchio::skew( r1 );
        const Eigen::Matrix3d S2 = pinocchio::skew( r2 );
        for ( int i = 0; i < chain_nv_; ++i ) {
          const int v = chain_v_indices_[i];
          const Eigen::Vector3d jp2 =
              d.J2_workspace.col( v ).head<3>() - S2 * d.J2_workspace.col( v ).tail<3>();
          const Eigen::Vector3d jp1 =
              d.J1_workspace.col( v ).head<3>() - S1 * d.J1_workspace.col( v ).tail<3>();
          dd_dq_chain( i ) = n.dot( jp2 - jp1 );
        }
      }
    }
  }
}

double FclCollisionProvider::computeMinDistance( const pinocchio::Model &model,
                                                 pinocchio::Data &data ) const
{
  auto &d = *impl_;
  if ( d.geom_model.collisionPairs.empty() ) {
    return std::numeric_limits<double>::max();
  }

  d.updatePlacements( model, data );
  // Exact queries in order of their lower bound, until no bound can beat the best distance
  d.by_bound.clear();
  for ( std::size_t p = 0; p < d.pairs_behind.size(); ++p ) {
    for ( std::size_t k : d.pairs_behind[p] ) {
      d.by_bound.emplace_back( d.primitiveBound( k ), k );
    }
  }
  for ( std::size_t k : d.uncovered ) {
    d.by_bound.emplace_back( -std::numeric_limits<double>::infinity(), k );
  }
  std::sort( d.by_bound.begin(), d.by_bound.end() );
  double best = std::numeric_limits<double>::max();
  for ( const auto &[bound, k] : d.by_bound ) {
    if ( bound - kFilterMargin >= best ) {
      break;
    }
    best = std::min( best, d.exactDistance( k ) );
  }
  return best;
}

void FclCollisionProvider::linkCapsules( std::vector<WorldCapsule> &capsules ) const
{
  const auto &local = impl_->link_capsules->capsules();
  const auto &world = impl_->link_capsules->worldCapsules();
  capsules.resize( world.size() );
  for ( std::size_t c = 0; c < world.size(); ++c ) {
    capsules[c] = { world[c].p0, world[c].p1, local[c].radius };
  }
}

std::size_t FclCollisionProvider::numPairs() const { return impl_->countActivePairs(); }

} // namespace capsule_collision
