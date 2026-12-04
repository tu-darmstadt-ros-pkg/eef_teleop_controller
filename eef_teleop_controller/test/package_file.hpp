#pragma once

#include <ament_index_cpp/get_package_share_directory.hpp>

#include <fstream>
#include <iterator>
#include <stdexcept>
#include <string>

namespace test_helpers
{

/// Contents of `path` relative to the share directory of `package`
inline std::string loadPackageFile( const std::string &package, const std::string &path )
{
  const std::string full = ament_index_cpp::get_package_share_directory( package ) + "/" + path;
  std::ifstream ifs( full );
  if ( !ifs.is_open() ) {
    throw std::runtime_error( "Cannot open " + full );
  }
  return std::string( std::istreambuf_iterator<char>( ifs ), std::istreambuf_iterator<char>() );
}

} // namespace test_helpers
