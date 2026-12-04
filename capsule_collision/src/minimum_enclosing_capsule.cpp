#include <capsule_collision/minimum_enclosing_capsule.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <numeric>
#include <stdexcept>
#include <utility>

#include <Eigen/Eigenvalues>

namespace capsule_collision
{

// ============================================================================
// extractWeightedSpheres
// ============================================================================

std::vector<WeightedSphere> extractWeightedSpheres( const coal::CollisionGeometry &geometry,
                                                    double box_sample_spacing )
{
  std::vector<WeightedSphere> spheres;
  const auto node_type = geometry.getNodeType();

  switch ( node_type ) {
  case coal::NODE_TYPE::GEOM_SPHERE: {
    const auto *sph = dynamic_cast<const coal::Sphere *>( &geometry );
    spheres.push_back( { Eigen::Vector3d::Zero(), sph->radius } );
    break;
  }

  case coal::NODE_TYPE::GEOM_CAPSULE: {
    const auto *cap = dynamic_cast<const coal::Capsule *>( &geometry );
    spheres.push_back( { Eigen::Vector3d( 0, 0, -cap->halfLength ), cap->radius } );
    spheres.push_back( { Eigen::Vector3d( 0, 0, cap->halfLength ), cap->radius } );
    break;
  }

  case coal::NODE_TYPE::GEOM_CYLINDER: {
    const auto *cyl = dynamic_cast<const coal::Cylinder *>( &geometry );
    const double R = cyl->radius;
    const double H = cyl->halfLength;

    if ( H >= R ) {
      // Tall cylinder: Place spheres along the axis with the Eberly trick.
      const double Rp = std::sqrt( 2.0 ) * R;
      const double z_lo = -( H - R );
      const double z_hi = ( H - R );
      const double span = z_hi - z_lo;

      int n = std::max( 2, static_cast<int>( std::ceil( span / ( 2.0 * R ) ) ) + 1 );
      const double step = ( n > 1 ) ? span / ( n - 1 ) : 0.0;

      for ( int i = 0; i < n; ++i ) {
        double z = z_lo + i * step;
        spheres.push_back( { Eigen::Vector3d( 0, 0, z ), Rp } );
      }
    } else {
      // Flat cylinder (H < R): rim points, whose chords leak at most R*(1-cos(pi/N))
      const int N = std::max( 12, static_cast<int>( std::ceil( 2.0 * M_PI * R / H ) ) );
      for ( int i = 0; i < N; ++i ) {
        const double theta = 2.0 * M_PI * i / N;
        const double cx = R * std::cos( theta );
        const double cy = R * std::sin( theta );
        spheres.push_back( { Eigen::Vector3d( cx, cy, -H ), 0.0 } );
        spheres.push_back( { Eigen::Vector3d( cx, cy, +H ), 0.0 } );
      }
      // Center points on top/bottom faces for interior coverage
      spheres.push_back( { Eigen::Vector3d( 0, 0, -H ), 0.0 } );
      spheres.push_back( { Eigen::Vector3d( 0, 0, +H ), 0.0 } );
    }
    break;
  }

  case coal::NODE_TYPE::GEOM_BOX: {
    const auto *box = dynamic_cast<const coal::Box *>( &geometry );
    const Eigen::Vector3d h = box->halfSide;

    // Corners suffice for one convex capsule, but split capsules need face samples
    if ( box_sample_spacing > 0.0 ) {
      for ( int axis = 0; axis < 3; ++axis ) {
        const int a0 = ( axis + 1 ) % 3;
        const int a1 = ( axis + 2 ) % 3;
        const double full0 = 2.0 * h( a0 );
        const double full1 = 2.0 * h( a1 );
        const int n0 = std::max( 1, static_cast<int>( std::ceil( full0 / box_sample_spacing ) ) );
        const int n1 = std::max( 1, static_cast<int>( std::ceil( full1 / box_sample_spacing ) ) );
        for ( int sign : { -1, 1 } ) {
          for ( int i = 0; i <= n0; ++i ) {
            for ( int j = 0; j <= n1; ++j ) {
              Eigen::Vector3d p;
              p( axis ) = sign * h( axis );
              p( a0 ) = -h( a0 ) + full0 * i / n0;
              p( a1 ) = -h( a1 ) + full1 * j / n1;
              spheres.push_back( { p, 0.0 } );
            }
          }
        }
      }
    } else {
      for ( int sx : { -1, 1 } )
        for ( int sy : { -1, 1 } )
          for ( int sz : { -1, 1 } )
            spheres.push_back( { Eigen::Vector3d( sx * h.x(), sy * h.y(), sz * h.z() ), 0.0 } );
    }
    break;
  }

  default:
    throw std::runtime_error(
        "[capsule_collision] Unsupported geometry type for sphere extraction: " +
        std::to_string( static_cast<int>( node_type ) ) );
  }

  return spheres;
}

// ============================================================================
// detail namespace
// ============================================================================

namespace detail
{

EnclosingParams computeEnclosingParams( const std::vector<WeightedSphere> &spheres,
                                        const Eigen::Vector3d &centroid, const Eigen::Vector3d &d )
{
  double R = 0.0;

  struct SphereInfo {
    double t;
    double perp;
    double r_src;
  };
  std::vector<SphereInfo> infos;
  infos.reserve( spheres.size() );

  for ( const auto &s : spheres ) {
    const Eigen::Vector3d rel = s.center - centroid;
    const double t = rel.dot( d );
    const Eigen::Vector3d perp_vec = rel - t * d;
    const double perp = perp_vec.norm();
    infos.push_back( { t, perp, s.radius } );
    R = std::max( R, perp + s.radius );
  }

  double t_lo = std::numeric_limits<double>::max();
  double t_hi = std::numeric_limits<double>::lowest();

  for ( const auto &info : infos ) {
    const double w = R - info.r_src;
    const double delta_sq = w * w - info.perp * info.perp;
    const double delta = ( delta_sq > 0.0 ) ? std::sqrt( delta_sq ) : 0.0;

    t_hi = std::max( t_hi, info.t - delta );
    t_lo = std::min( t_lo, info.t + delta );
  }

  if ( t_lo > t_hi ) {
    const double mid = ( t_lo + t_hi ) / 2.0;
    t_lo = mid;
    t_hi = mid;
  }

  const double L = std::max( 0.0, t_hi - t_lo );
  const double V = M_PI * R * R * L + ( 4.0 / 3.0 ) * M_PI * R * R * R;

  return { R, t_lo, t_hi, V };
}

Eigen::Vector3d sphericalToDirection( double theta, double phi )
{
  const double st = std::sin( theta );
  return { st * std::cos( phi ), st * std::sin( phi ), std::cos( theta ) };
}

std::pair<double, double> directionToSpherical( const Eigen::Vector3d &d )
{
  const double theta = std::acos( std::clamp( d.z(), -1.0, 1.0 ) );
  const double phi = std::atan2( d.y(), d.x() );
  return { theta, phi };
}

PCAResult computePCA( const std::vector<WeightedSphere> &spheres )
{
  PCAResult result;

  result.centroid = Eigen::Vector3d::Zero();
  for ( const auto &s : spheres ) { result.centroid += s.center; }
  result.centroid /= static_cast<double>( spheres.size() );

  Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();
  for ( const auto &s : spheres ) {
    const Eigen::Vector3d d = s.center - result.centroid;
    cov.noalias() += d * d.transpose();
  }

  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver( cov );
  result.eigenvalues = solver.eigenvalues();
  result.eigenvectors = solver.eigenvectors();

  return result;
}

bool preferCapsuleFit( size_t n_a, double volume_a, size_t n_b, double volume_b )
{
  if ( n_a > n_b ) {
    return volume_a <= 1.5 * volume_b;
  }
  if ( n_a < n_b ) {
    return volume_a < 0.7 * volume_b;
  }
  return volume_a < volume_b;
}

namespace
{

template<typename F>
std::pair<double, double> nelderMead2D( F &&f, double theta0, double phi0, int max_iter = 200,
                                        double tol = 1e-8 )
{
  constexpr double delta = 0.15;

  struct Vertex {
    double theta, phi, val;
  };
  std::array<Vertex, 3> simplex;

  simplex[0] = { theta0, phi0, f( theta0, phi0 ) };
  simplex[1] = { theta0 + delta, phi0, f( theta0 + delta, phi0 ) };
  simplex[2] = { theta0, phi0 + delta, f( theta0, phi0 + delta ) };

  constexpr double alpha_nm = 1.0;
  constexpr double gamma = 2.0;
  constexpr double rho = 0.5;
  constexpr double sigma = 0.5;

  for ( int iter = 0; iter < max_iter; ++iter ) {
    std::sort( simplex.begin(), simplex.end(),
               []( const Vertex &a, const Vertex &b ) { return a.val < b.val; } );

    double diam = 0;
    for ( int i = 0; i < 3; ++i ) {
      for ( int j = i + 1; j < 3; ++j ) {
        const double dt = simplex[i].theta - simplex[j].theta;
        const double dp = simplex[i].phi - simplex[j].phi;
        diam = std::max( diam, std::sqrt( dt * dt + dp * dp ) );
      }
    }
    if ( diam < tol )
      break;

    const double c_th = ( simplex[0].theta + simplex[1].theta ) / 2.0;
    const double c_ph = ( simplex[0].phi + simplex[1].phi ) / 2.0;

    const double r_th = c_th + alpha_nm * ( c_th - simplex[2].theta );
    const double r_ph = c_ph + alpha_nm * ( c_ph - simplex[2].phi );
    const double f_r = f( r_th, r_ph );

    if ( f_r >= simplex[0].val && f_r < simplex[1].val ) {
      simplex[2] = { r_th, r_ph, f_r };
      continue;
    }

    if ( f_r < simplex[0].val ) {
      const double e_th = c_th + gamma * ( r_th - c_th );
      const double e_ph = c_ph + gamma * ( r_ph - c_ph );
      const double f_e = f( e_th, e_ph );
      simplex[2] = ( f_e < f_r ) ? Vertex{ e_th, e_ph, f_e } : Vertex{ r_th, r_ph, f_r };
      continue;
    }

    const double ctr_th = c_th + rho * ( simplex[2].theta - c_th );
    const double ctr_ph = c_ph + rho * ( simplex[2].phi - c_ph );
    const double f_c = f( ctr_th, ctr_ph );

    if ( f_c < simplex[2].val ) {
      simplex[2] = { ctr_th, ctr_ph, f_c };
      continue;
    }

    for ( int i = 1; i < 3; ++i ) {
      simplex[i].theta = simplex[0].theta + sigma * ( simplex[i].theta - simplex[0].theta );
      simplex[i].phi = simplex[0].phi + sigma * ( simplex[i].phi - simplex[0].phi );
      simplex[i].val = f( simplex[i].theta, simplex[i].phi );
    }
  }

  std::sort( simplex.begin(), simplex.end(),
             []( const Vertex &a, const Vertex &b ) { return a.val < b.val; } );
  return { simplex[0].theta, simplex[0].phi };
}

} // anonymous namespace

} // namespace detail

// ============================================================================
// Top-level functions
// ============================================================================

Capsule minimumEnclosingCapsule( const std::vector<WeightedSphere> &spheres,
                                 pinocchio::JointIndex parent_joint,
                                 std::vector<std::string> source_link_names )
{
  if ( spheres.size() == 1 ) {
    Capsule cap;
    cap.p0 = spheres[0].center;
    cap.p1 = spheres[0].center;
    cap.radius = spheres[0].radius;
    cap.parent_joint = parent_joint;
    cap.source_link_names = std::move( source_link_names );
    return cap;
  }

  Eigen::Vector3d centroid = Eigen::Vector3d::Zero();
  for ( const auto &s : spheres ) { centroid += s.center; }
  centroid /= static_cast<double>( spheres.size() );

  auto objective = [&]( double theta, double phi ) -> double {
    const Eigen::Vector3d d = detail::sphericalToDirection( theta, phi );
    return detail::computeEnclosingParams( spheres, centroid, d ).volume;
  };

  const Eigen::Vector3d d_pca = detail::computePCA( spheres ).eigenvectors.col( 2 ).normalized();
  auto [theta_pca, phi_pca] = detail::directionToSpherical( d_pca );

  auto [best_theta, best_phi] = detail::nelderMead2D( objective, theta_pca, phi_pca );
  double best_vol = objective( best_theta, best_phi );

  const std::array<Eigen::Vector3d, 3> axis_seeds = {
      Eigen::Vector3d::UnitX(), Eigen::Vector3d::UnitY(), Eigen::Vector3d::UnitZ() };

  for ( const auto &seed : axis_seeds ) {
    auto [th0, ph0] = detail::directionToSpherical( seed );
    auto [th, ph] = detail::nelderMead2D( objective, th0, ph0 );
    const double vol = objective( th, ph );
    if ( vol < best_vol ) {
      best_vol = vol;
      best_theta = th;
      best_phi = ph;
    }
  }

  const Eigen::Vector3d d_best = detail::sphericalToDirection( best_theta, best_phi );
  const auto params = detail::computeEnclosingParams( spheres, centroid, d_best );

  Capsule result;
  result.p0 = centroid + params.t_lo * d_best;
  result.p1 = centroid + params.t_hi * d_best;
  result.radius = params.radius;
  result.parent_joint = parent_joint;
  result.source_link_names = std::move( source_link_names );
  return result;
}

double sphereContainmentViolation( const WeightedSphere &sphere, const Capsule &capsule )
{
  const Eigen::Vector3d axis = capsule.p1 - capsule.p0;
  const double axis_len_sq = axis.squaredNorm();
  double t;
  if ( axis_len_sq < 1e-24 ) {
    t = 0.0;
  } else {
    t = std::clamp( ( sphere.center - capsule.p0 ).dot( axis ) / axis_len_sq, 0.0, 1.0 );
  }
  const Eigen::Vector3d closest = capsule.p0 + t * axis;
  const double dist = ( sphere.center - closest ).norm();
  return dist + sphere.radius - capsule.radius;
}

double capsuleVolume( const Capsule &cap )
{
  const double R = cap.radius;
  const double L = ( cap.p1 - cap.p0 ).norm();
  return M_PI * R * R * L + ( 4.0 / 3.0 ) * M_PI * R * R * R;
}

namespace
{

struct SplitCandidate {
  double volume = std::numeric_limits<double>::infinity();
  std::vector<Capsule> capsules;
  std::vector<std::vector<WeightedSphere>> groups;
};

/// Split spheres into k equal-count groups along axis and fit one capsule per group.
/// Volume stays infinity if the extent along axis is below min_split_extent.
SplitCandidate trySplitAlongAxis( const std::vector<WeightedSphere> &spheres,
                                  const Eigen::Vector3d &centroid, const Eigen::Vector3d &axis,
                                  int k, double min_split_extent, pinocchio::JointIndex parent_joint,
                                  const std::vector<std::string> &source_link_names )
{
  SplitCandidate candidate;

  // Project spheres onto axis
  const size_t n = spheres.size();
  std::vector<double> projections( n );
  double proj_min = std::numeric_limits<double>::max();
  double proj_max = std::numeric_limits<double>::lowest();

  for ( size_t i = 0; i < n; ++i ) {
    projections[i] = ( spheres[i].center - centroid ).dot( axis );
    proj_min = std::min( proj_min, projections[i] - spheres[i].radius );
    proj_max = std::max( proj_max, projections[i] + spheres[i].radius );
  }

  if ( proj_max - proj_min < min_split_extent ) {
    return candidate; // volume = infinity → not viable
  }

  // Sort by projection and partition into k equal-size groups
  std::vector<size_t> sorted_idx( n );
  std::iota( sorted_idx.begin(), sorted_idx.end(), 0 );
  std::sort( sorted_idx.begin(), sorted_idx.end(),
             [&]( size_t a, size_t b ) { return projections[a] < projections[b]; } );

  candidate.groups.resize( k );
  for ( size_t rank = 0; rank < n; ++rank ) {
    int g = std::min( static_cast<int>( rank * k / n ), k - 1 );
    candidate.groups[g].push_back( spheres[sorted_idx[rank]] );
  }

  // k <= n keeps every group non-empty, and each capsule encloses its own group
  candidate.volume = 0.0;
  for ( const auto &group : candidate.groups ) {
    candidate.capsules.push_back( minimumEnclosingCapsule( group, parent_joint, source_link_names ) );
    candidate.volume += capsuleVolume( candidate.capsules.back() );
  }

  return candidate;
}

} // anonymous namespace

MultiCapsuleResult minimumEnclosingCapsules( const std::vector<WeightedSphere> &spheres,
                                             pinocchio::JointIndex parent_joint,
                                             std::vector<std::string> source_link_names,
                                             int max_capsules, const SplitOptions &options,
                                             const std::vector<size_t> &geometry_boundaries )
{
  MultiCapsuleResult result;

  if ( spheres.size() <= 2 || max_capsules <= 1 ) {
    result.capsules.push_back( minimumEnclosingCapsule( spheres, parent_joint, source_link_names ) );
    result.sphere_groups.push_back( spheres );
    return result;
  }

  // Geometry centroids give each geometry equal weight regardless of its sample count
  detail::PCAResult pca;
  if ( geometry_boundaries.size() >= 2 ) {
    std::vector<WeightedSphere> centroids;
    for ( size_t gi = 0; gi < geometry_boundaries.size(); ++gi ) {
      size_t start = geometry_boundaries[gi];
      size_t end =
          ( gi + 1 < geometry_boundaries.size() ) ? geometry_boundaries[gi + 1] : spheres.size();
      if ( start >= end )
        continue;

      Eigen::Vector3d c = Eigen::Vector3d::Zero();
      for ( size_t si = start; si < end; ++si ) { c += spheres[si].center; }
      c /= static_cast<double>( end - start );
      centroids.push_back( { c, 0.0 } );
    }

    if ( centroids.size() >= 2 ) {
      pca = detail::computePCA( centroids );
    } else {
      pca = detail::computePCA( spheres );
    }
  } else {
    pca = detail::computePCA( spheres );
  }

  int k_max = std::min( max_capsules, static_cast<int>( spheres.size() ) );
  k_max = std::max( k_max, 2 );

  // The minor axes matter for L and T shaped groups
  std::vector<Eigen::Vector3d> axes;
  axes.push_back( pca.eigenvectors.col( 2 ).normalized() );
  if ( options.try_all_axes ) {
    axes.push_back( pca.eigenvectors.col( 1 ).normalized() );
    axes.push_back( pca.eigenvectors.col( 0 ).normalized() );
  }

  SplitCandidate best;
  for ( const auto &axis : axes ) {
    for ( int k = 2; k <= k_max; ++k ) {
      auto candidate = trySplitAlongAxis( spheres, pca.centroid, axis, k, options.min_split_extent,
                                          parent_joint, source_link_names );
      if ( candidate.volume >= std::numeric_limits<double>::infinity() )
        continue;

      if ( best.volume >= std::numeric_limits<double>::infinity() ||
           detail::preferCapsuleFit( candidate.capsules.size(), candidate.volume,
                                     best.capsules.size(), best.volume ) ) {
        best = std::move( candidate );
      }
    }
  }

  // Split only if it beats the single capsule
  auto single_cap = minimumEnclosingCapsule( spheres, parent_joint, source_link_names );
  const double single_volume = capsuleVolume( single_cap );

  if ( best.volume >= single_volume ) {
    result.capsules.push_back( std::move( single_cap ) );
    result.sphere_groups.push_back( spheres );
    return result;
  }
  result.capsules = std::move( best.capsules );
  result.sphere_groups = std::move( best.groups );
  return result;
}

MultiCapsuleResult greedyMergeCapsules( std::vector<Capsule> capsules,
                                        std::vector<std::vector<WeightedSphere>> sphere_groups,
                                        int max_capsules )
{
  MultiCapsuleResult result;
  const int n = static_cast<int>( capsules.size() );

  if ( n <= max_capsules || n <= 1 ) {
    result.capsules = std::move( capsules );
    result.sphere_groups = std::move( sphere_groups );
    return result;
  }

  struct Entry {
    Capsule capsule;
    std::vector<WeightedSphere> spheres;
    bool alive = true;
  };

  std::vector<Entry> entries( n );
  for ( int i = 0; i < n; ++i ) {
    entries[i].capsule = std::move( capsules[i] );
    entries[i].spheres = std::move( sphere_groups[i] );
  }

  // Symmetric n x n volume of the capsule enclosing the spheres of entries i and j
  auto flatIdx = [&]( int i, int j ) -> size_t { return static_cast<size_t>( i ) * n + j; };
  std::vector<double> merge_volume( static_cast<size_t>( n ) * n,
                                    std::numeric_limits<double>::infinity() );

  auto computeMergeCost = [&]( int i, int j ) -> double {
    std::vector<WeightedSphere> merged;
    merged.reserve( entries[i].spheres.size() + entries[j].spheres.size() );
    merged.insert( merged.end(), entries[i].spheres.begin(), entries[i].spheres.end() );
    merged.insert( merged.end(), entries[j].spheres.begin(), entries[j].spheres.end() );

    auto cap = minimumEnclosingCapsule( merged, entries[i].capsule.parent_joint,
                                        entries[i].capsule.source_link_names );
    return capsuleVolume( cap );
  };

  for ( int i = 0; i < n; ++i ) {
    for ( int j = i + 1; j < n; ++j ) {
      double cost = computeMergeCost( i, j );
      merge_volume[flatIdx( i, j )] = cost;
      merge_volume[flatIdx( j, i )] = cost;
    }
  }

  int alive_count = n;

  while ( alive_count > max_capsules ) {
    // Find the pair with minimum merge volume
    double best_cost = std::numeric_limits<double>::infinity();
    int best_i = -1, best_j = -1;

    for ( int i = 0; i < n; ++i ) {
      if ( !entries[i].alive )
        continue;
      for ( int j = i + 1; j < n; ++j ) {
        if ( !entries[j].alive )
          continue;
        if ( merge_volume[flatIdx( i, j )] < best_cost ) {
          best_cost = merge_volume[flatIdx( i, j )];
          best_i = i;
          best_j = j;
        }
      }
    }

    if ( best_i < 0 )
      break; // shouldn't happen

    // Merge j into i
    entries[best_i].spheres.insert( entries[best_i].spheres.end(), entries[best_j].spheres.begin(),
                                    entries[best_j].spheres.end() );

    // Merge source link names
    for ( const auto &name : entries[best_j].capsule.source_link_names ) {
      auto &names = entries[best_i].capsule.source_link_names;
      if ( std::find( names.begin(), names.end(), name ) == names.end() ) {
        names.push_back( name );
      }
    }

    // Refit capsule to merged spheres
    entries[best_i].capsule =
        minimumEnclosingCapsule( entries[best_i].spheres, entries[best_i].capsule.parent_joint,
                                 entries[best_i].capsule.source_link_names );

    entries[best_j].alive = false;
    alive_count--;

    // Update merge costs for the modified entry
    for ( int k = 0; k < n; ++k ) {
      if ( !entries[k].alive || k == best_i )
        continue;
      double cost = computeMergeCost( best_i, k );
      merge_volume[flatIdx( best_i, k )] = cost;
      merge_volume[flatIdx( k, best_i )] = cost;
    }
  }

  for ( int i = 0; i < n; ++i ) {
    if ( !entries[i].alive )
      continue;
    result.capsules.push_back( std::move( entries[i].capsule ) );
    result.sphere_groups.push_back( std::move( entries[i].spheres ) );
  }

  return result;
}

} // namespace capsule_collision
