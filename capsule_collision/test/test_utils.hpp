#pragma once

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Core>

#include <capsule_collision/capsule.hpp>

namespace test_utils
{

/// Signed distance from a point to a capsule surface (negative = inside).
inline double pointToCapsuleSurface( const Eigen::Vector3d &pt, const capsule_collision::Capsule &cap )
{
  const Eigen::Vector3d axis = cap.p1 - cap.p0;
  const double len_sq = axis.squaredNorm();
  const double t =
      ( len_sq < 1e-24 ) ? 0.0 : std::clamp( ( pt - cap.p0 ).dot( axis ) / len_sq, 0.0, 1.0 );
  return ( pt - ( cap.p0 + t * axis ) ).norm() - cap.radius;
}

inline double pointToAnyCapsule( const Eigen::Vector3d &pt,
                                 const std::vector<capsule_collision::Capsule> &caps )
{
  double best = std::numeric_limits<double>::infinity();
  for ( const auto &cap : caps ) { best = std::min( best, pointToCapsuleSurface( pt, cap ) ); }
  return best;
}

/// Robot models of the tests
inline std::string urdfDir()
{
  return ( std::filesystem::path( __FILE__ ).parent_path() / "urdf" / "" ).string();
}

inline std::string readFile( const std::string &path )
{
  std::ifstream f( path );
  if ( !f.is_open() ) {
    throw std::runtime_error( "Cannot open: " + path );
  }
  return std::string( std::istreambuf_iterator<char>( f ), {} );
}

} // namespace test_utils
