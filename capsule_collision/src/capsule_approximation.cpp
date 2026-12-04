#include <capsule_collision/capsule_approximation.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>

namespace capsule_collision
{

namespace detail
{

std::vector<Eigen::Vector2d> coverDisk( double R, double r )
{
  std::vector<Eigen::Vector2d> centers;
  centers.push_back( Eigen::Vector2d::Zero() );

  if ( r >= R ) {
    return centers;
  }

  double remaining_radius = R;

  while ( remaining_radius > r ) {
    double shift = remaining_radius;

    double cos_arg = ( remaining_radius * remaining_radius + shift * shift - r * r ) /
                     ( 2.0 * remaining_radius * shift );
    cos_arg = std::clamp( cos_arg, -1.0, 1.0 );
    double alpha = 2.0 * std::acos( cos_arg );

    int N = static_cast<int>( std::ceil( 2.0 * M_PI / alpha ) );
    if ( N < 3 )
      N = 3;

    alpha = 2.0 * M_PI / N;

    double sin_half = std::sin( alpha / 2.0 );
    double cos_half = std::cos( alpha / 2.0 );
    Eigen::Vector2d intersection( remaining_radius * sin_half, remaining_radius * cos_half );
    double inner_sq = r * r - intersection.x() * intersection.x();
    if ( inner_sq < 0 )
      inner_sq = 0;
    shift = intersection.y() - std::sqrt( inner_sq );

    for ( int i = 0; i < N; ++i ) {
      double angle = i * alpha;
      centers.push_back( Eigen::Vector2d( shift * std::sin( angle ), shift * std::cos( angle ) ) );
    }

    double sin_sq = sin_half * sin_half;
    double discriminant = r * r - shift * shift * sin_sq;
    double inner_edge;
    if ( discriminant <= 0 ) {
      inner_edge = shift;
    } else {
      inner_edge = shift * cos_half - std::sqrt( discriminant );
    }
    if ( inner_edge <= r ) {
      break;
    }
    remaining_radius = inner_edge;
  }

  return centers;
}

std::vector<Eigen::Vector2d> coverRectangle( double a, double b, double r )
{
  std::vector<Eigen::Vector2d> centers;

  int n_a = std::max( 1, static_cast<int>( std::ceil( a / ( 2.0 * r ) ) ) );
  int n_b = std::max( 1, static_cast<int>( std::ceil( b / ( 2.0 * r ) ) ) );

  while ( true ) {
    double sp_a = a / n_a;
    double sp_b = b / n_b;
    double diag = std::sqrt( sp_a * sp_a + sp_b * sp_b );
    if ( diag <= 2.0 * r )
      break;

    if ( sp_a >= sp_b ) {
      n_a++;
    } else {
      n_b++;
    }
  }

  double sp_a = a / n_a;
  double sp_b = b / n_b;

  for ( int i = 0; i < n_a; ++i ) {
    for ( int j = 0; j < n_b; ++j ) {
      double cx = -a / 2.0 + sp_a / 2.0 + i * sp_a;
      double cy = -b / 2.0 + sp_b / 2.0 + j * sp_b;
      centers.push_back( Eigen::Vector2d( cx, cy ) );
    }
  }

  return centers;
}

} // namespace detail

std::vector<Capsule> approximateCapsules( const coal::CollisionGeometry &geometry,
                                          pinocchio::JointIndex parent_joint,
                                          const std::string &link_name, double max_excess )
{
  std::vector<Capsule> result;

  auto makeCapsule = [&]( const Eigen::Vector3d &p0, const Eigen::Vector3d &p1, double radius ) {
    Capsule cap;
    cap.parent_joint = parent_joint;
    cap.source_link_names = { link_name };
    cap.p0 = p0;
    cap.p1 = p1;
    cap.radius = radius;
    return cap;
  };

  const auto node_type = geometry.getNodeType();

  switch ( node_type ) {
  case coal::NODE_TYPE::GEOM_CYLINDER: {
    const auto *cyl = dynamic_cast<const coal::Cylinder *>( &geometry );
    const double R = cyl->radius;
    const double hL = cyl->halfLength;

    if ( R <= max_excess ) {
      result.push_back(
          makeCapsule( Eigen::Vector3d( 0.0, 0.0, -hL ), Eigen::Vector3d( 0.0, 0.0, hL ), R ) );
    } else {
      double r_cap = max_excess;
      auto centers = detail::coverDisk( R, r_cap );
      for ( const auto &c : centers ) {
        result.push_back( makeCapsule( Eigen::Vector3d( c.x(), c.y(), -hL ),
                                       Eigen::Vector3d( c.x(), c.y(), hL ), r_cap ) );
      }
    }
    break;
  }

  case coal::NODE_TYPE::GEOM_CAPSULE: {
    const auto *fcl_cap = dynamic_cast<const coal::Capsule *>( &geometry );
    result.push_back( makeCapsule( Eigen::Vector3d( 0.0, 0.0, -fcl_cap->halfLength ),
                                   Eigen::Vector3d( 0.0, 0.0, fcl_cap->halfLength ),
                                   fcl_cap->radius ) );
    break;
  }

  case coal::NODE_TYPE::GEOM_SPHERE: {
    const auto *sph = dynamic_cast<const coal::Sphere *>( &geometry );
    result.push_back( makeCapsule( Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), sph->radius ) );
    break;
  }

  case coal::NODE_TYPE::GEOM_BOX: {
    const auto *box = dynamic_cast<const coal::Box *>( &geometry );
    const Eigen::Vector3d half = box->halfSide;

    std::array<int, 3> idx = { 0, 1, 2 };
    std::sort( idx.begin(), idx.end(), [&half]( int a, int b ) { return half( a ) < half( b ); } );

    const int ax_short = idx[0];
    const int ax_medium = idx[1];
    const int ax_long = idx[2];

    const double s0 = half( ax_short ) * 2.0;
    const double s1 = half( ax_medium ) * 2.0;
    const double hL = half( ax_long );

    double cross_radius =
        std::sqrt( half( ax_short ) * half( ax_short ) + half( ax_medium ) * half( ax_medium ) );

    if ( cross_radius <= max_excess ) {
      Eigen::Vector3d p0 = Eigen::Vector3d::Zero();
      Eigen::Vector3d p1 = Eigen::Vector3d::Zero();
      p0( ax_long ) = -hL;
      p1( ax_long ) = hL;
      result.push_back( makeCapsule( p0, p1, cross_radius ) );
    } else {
      double r_cap = max_excess;
      auto centers_2d = detail::coverRectangle( s0, s1, r_cap );

      for ( const auto &c : centers_2d ) {
        Eigen::Vector3d p0 = Eigen::Vector3d::Zero();
        Eigen::Vector3d p1 = Eigen::Vector3d::Zero();
        p0( ax_short ) = c.x();
        p0( ax_medium ) = c.y();
        p0( ax_long ) = -hL;
        p1( ax_short ) = c.x();
        p1( ax_medium ) = c.y();
        p1( ax_long ) = hL;
        result.push_back( makeCapsule( p0, p1, r_cap ) );
      }
    }
    break;
  }

  default:
    throw std::runtime_error(
        "[capsule_collision] Unsupported geometry type for capsule approximation: " +
        std::to_string( static_cast<int>( node_type ) ) );
  }

  return result;
}

} // namespace capsule_collision
