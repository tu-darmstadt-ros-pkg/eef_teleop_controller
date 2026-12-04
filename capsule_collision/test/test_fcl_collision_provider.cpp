#include <pinocchio/fwd.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <filesystem>
#include <fstream>
#include <limits>
#include <random>
#include <sstream>
#include <string>
#include <vector>

#include "capsule_collision/fcl_collision_provider.hpp"
#include "halley_ik/core/pinocchio_model.hpp"

namespace
{

std::string readFile( const std::string &path )
{
  std::ifstream file( path );
  std::stringstream buffer;
  buffer << file.rdbuf();
  return buffer.str();
}

std::string robotFile( const std::string &name )
{
  return ( std::filesystem::path( __FILE__ ).parent_path() / "urdf" / name ).string();
}

using Triangle = std::array<Eigen::Vector3d, 3>;

/// Corner, x, y and z tips of a tetrahedron with edge length 0.1 at offset
std::vector<Triangle> tetrahedron( const Eigen::Vector3d &offset )
{
  const Eigen::Vector3d o = offset, x = o + Eigen::Vector3d( 0.1, 0, 0 ),
                        y = o + Eigen::Vector3d( 0, 0.1, 0 ), z = o + Eigen::Vector3d( 0, 0, 0.1 );
  return { Triangle{ o, x, y }, Triangle{ o, z, x }, Triangle{ o, y, z }, Triangle{ x, z, y } };
}

std::string writeStl( const std::string &name, const std::vector<Triangle> &faces )
{
  const auto path = std::filesystem::temp_directory_path() / name;
  std::ofstream out( path );
  out << "solid t\n";
  for ( const auto &f : faces ) {
    out << "facet normal 0 0 0\nouter loop\n";
    for ( const auto &v : f ) { out << "vertex " << v.x() << " " << v.y() << " " << v.z() << "\n"; }
    out << "endloop\nendfacet\n";
  }
  out << "endsolid t\n";
  return path.string();
}

/// A mesh base and a body, by default a 2 cm ball, that slides along x from origin
std::string meshAndBodyUrdf( const std::string &stl, const std::string &origin,
                             const std::string &body = R"(<sphere radius="0.02"/>)" )
{
  return R"(<robot name="mesh">
    <link name="base_link">
      <collision><geometry><mesh filename=")" +
         stl + R"("/></geometry></collision>
    </link>
    <link name="carriage"/>
    <link name="ball">
      <collision><geometry>)" +
         body + R"(</geometry></collision>
    </link>
    <joint name="lift" type="prismatic">
      <parent link="base_link"/><child link="carriage"/><axis xyz="0 0 1"/>
      <limit lower="-1" upper="1" effort="1" velocity="1"/>
    </joint>
    <joint name="slide" type="prismatic">
      <parent link="carriage"/><child link="ball"/><origin xyz=")" +
         origin +
         R"("/><axis xyz="1 0 0"/>
      <limit lower="-1" upper="1" effort="1" velocity="1"/>
    </joint>
  </robot>)";
}

/// The single mesh and body pair at the slide position, NaN distance on failure
capsule_collision::CollisionPairResult meshPair( const std::string &urdf, double slide )
{
  capsule_collision::CollisionPairResult failed;
  failed.distance = std::numeric_limits<double>::quiet_NaN();
  halley_ik::PinocchioModel model;
  if ( !model.loadFromURDF( urdf, "base_link", "ball" ) ) {
    ADD_FAILURE() << "cannot load the mesh URDF";
    return failed;
  }
  capsule_collision::FclCollisionProvider provider(
      model.getModel(), urdf, R"(<robot name="mesh"/>)", model.getChainVIndices(), model.getDof() );
  EXPECT_EQ( provider.numPairs(), 1u );
  model.computeJointJacobians( Eigen::Vector2d( 0.0, slide ) );
  const auto pairs =
      provider.computeActiveCollisionPairs( model.getModel(), model.getThreadData(), 0.1 );
  EXPECT_EQ( pairs.size(), 1u ) << "the mesh pair was filtered out";
  return pairs.empty() ? failed : pairs.front();
}

double meshPairDistance( const std::string &urdf, double slide )
{
  return meshPair( urdf, slide ).distance;
}

/// Pairs that can come within 2 cm in 0.1 s, or are within 10 cm, of a chain from base_link
std::vector<capsule_collision::CollisionPairResult> approachingPairs( const std::string &urdf,
                                                                      const std::string &tip,
                                                                      const Eigen::VectorXd &speed,
                                                                      std::size_t max_pairs = 0 )
{
  halley_ik::PinocchioModel model;
  if ( !model.loadFromURDF( urdf, "base_link", tip ) ) {
    ADD_FAILURE() << "cannot load the URDF";
    return {};
  }
  capsule_collision::FclCollisionProvider provider( model.getModel(), urdf, "<robot name=\"r\"/>",
                                                    model.getChainVIndices(), model.getDof() );
  provider.setMaxPairs( max_pairs );
  model.computeJointJacobians( Eigen::VectorXd::Zero( model.getDof() ) );
  std::vector<capsule_collision::CollisionPairResult> pairs;
  provider.computeApproachingCollisionPairs( model.getModel(), model.getThreadData(), 0.1, 0.02,
                                             speed, 0.1, pairs );
  return pairs;
}

std::string sphere( const std::string &xyz )
{
  return R"(<collision><origin xyz=")" + xyz +
         R"("/><geometry><sphere radius="0.02"/></geometry></collision>)";
}

std::string joint( const std::string &name, const std::string &type, const std::string &parent,
                   const std::string &child, const std::string &xyz, const std::string &axis )
{
  return R"(<joint name=")" + name + R"(" type=")" + type + R"("><parent link=")" + parent +
         R"("/><child link=")" + child + R"("/><origin xyz=")" + xyz + R"("/><axis xyz=")" + axis +
         R"("/><limit lower="-3" upper="3" effort="1" velocity="1"/></joint>)";
}

} // namespace

TEST( FclCollisionProvider, CapsuleFilterKeepsEveryPairBelowTheThreshold )
{
  // A 10 m threshold passes every capsule bound, so it queries each active pair exactly
  for ( const std::string robot : { "athena_arm_simplified", "athena_base_simplified" } ) {
    const std::string urdf = readFile( robotFile( robot + ".urdf" ) );
    const std::string srdf = readFile( robotFile( robot + ".srdf" ) );
    halley_ik::PinocchioModel model;
    ASSERT_TRUE( model.loadFromURDF( urdf, "base_link", "arm_end_link" ) );
    capsule_collision::FclCollisionProvider provider( model.getModel(), urdf, srdf,
                                                      model.getChainVIndices(), model.getDof() );
    std::mt19937 rng( 8 );
    int near = 0;
    for ( int sample = 0; sample < 100; ++sample ) {
      Eigen::VectorXd q( model.getDof() );
      for ( int i = 0; i < q.size(); ++i ) {
        q( i ) = std::uniform_real_distribution<double>( -2.0, 2.0 )( rng );
      }
      model.computeJointJacobians( q );
      const auto all =
          provider.computeActiveCollisionPairs( model.getModel(), model.getThreadData(), 10.0 );
      const auto filtered =
          provider.computeActiveCollisionPairs( model.getModel(), model.getThreadData(), 0.1 );
      double min_distance = std::numeric_limits<double>::max();
      for ( const auto &pair : all ) {
        min_distance = std::min( min_distance, pair.distance );
        if ( pair.distance >= 0.1 ) {
          continue;
        }
        ++near;
        const auto it = std::find_if( filtered.begin(), filtered.end(), [&pair]( const auto &f ) {
          return f.pair_idx == pair.pair_idx;
        } );
        ASSERT_NE( it, filtered.end() ) << robot << " sample " << sample << " pair " << pair.pair_idx;
        // A query must not depend on the previous one, or repeated solves differ
        EXPECT_EQ( it->distance, pair.distance );
      }
      EXPECT_EQ( provider.computeMinDistance( model.getModel(), model.getThreadData() ), min_distance )
          << robot << " sample " << sample;
    }
    EXPECT_GT( near, 100 ) << robot << " rarely comes near a collision";
  }
}

TEST( FclCollisionProvider, ApproachingPairsKeepEveryPairThatCanReachTheThreshold )
{
  constexpr double threshold = 0.1;
  constexpr double reach = 0.02;
  constexpr double horizon = 0.1;
  for ( const std::string robot : { "athena_arm_simplified", "athena_base_simplified" } ) {
    const std::string urdf = readFile( robotFile( robot + ".urdf" ) );
    const std::string srdf = readFile( robotFile( robot + ".srdf" ) );
    halley_ik::PinocchioModel model;
    ASSERT_TRUE( model.loadFromURDF( urdf, "base_link", "arm_end_link" ) );
    capsule_collision::FclCollisionProvider provider( model.getModel(), urdf, srdf,
                                                      model.getChainVIndices(), model.getDof() );
    std::mt19937 rng( 9 );
    std::uniform_real_distribution<double> angle( -2.0, 2.0 );
    std::uniform_real_distribution<double> rate( 0.0, 2.0 );
    int reachable = 0;
    std::size_t approaching_count = 0;
    std::size_t all_count = 0;
    for ( int sample = 0; sample < 100; ++sample ) {
      Eigen::VectorXd q( model.getDof() );
      Eigen::VectorXd speed( model.getDof() );
      for ( int i = 0; i < q.size(); ++i ) {
        q( i ) = angle( rng );
        speed( i ) = rate( rng );
      }
      model.computeJointJacobians( q );
      const auto all =
          provider.computeActiveCollisionPairs( model.getModel(), model.getThreadData(), 10.0 );
      std::vector<capsule_collision::CollisionPairResult> approaching;
      provider.computeApproachingCollisionPairs( model.getModel(), model.getThreadData(), threshold,
                                                 reach, speed, horizon, approaching );
      all_count += all.size();
      approaching_count += approaching.size();
      // The capped queries stop their exact queries early but must keep the closest pairs
      std::vector<capsule_collision::CollisionPairResult> capped;
      provider.setMaxPairs( 4 );
      provider.computeApproachingCollisionPairs( model.getModel(), model.getThreadData(), threshold,
                                                 reach, speed, horizon, capped );
      const auto capped_active =
          provider.computeActiveCollisionPairs( model.getModel(), model.getThreadData(), 10.0 );
      provider.setMaxPairs( 0 );
      ASSERT_EQ( capped.size(), std::min<std::size_t>( 4, approaching.size() ) );
      ASSERT_EQ( capped_active.size(), std::min<std::size_t>( 4, all.size() ) );
      // Distances, since pairs at equal distance may swap
      for ( std::size_t i = 0; i < capped.size(); ++i ) {
        EXPECT_EQ( capped[i].distance, approaching[i].distance ) << robot << " sample " << sample;
      }
      for ( std::size_t i = 0; i < capped_active.size(); ++i ) {
        EXPECT_EQ( capped_active[i].distance, all[i].distance ) << robot << " sample " << sample;
      }
      for ( const auto &pair : all ) {
        if ( pair.distance >=
             std::max( threshold, reach + horizon * pair.dd_dq_chain.cwiseAbs().dot( speed ) ) ) {
          continue;
        }
        ++reachable;
        const auto it =
            std::find_if( approaching.begin(), approaching.end(),
                          [&pair]( const auto &a ) { return a.pair_idx == pair.pair_idx; } );
        ASSERT_NE( it, approaching.end() )
            << robot << " sample " << sample << " pair " << pair.pair_idx;
      }
    }
    EXPECT_GT( reachable, 100 ) << robot;
    EXPECT_LT( approaching_count, all_count / 2 ) << robot << " the speed bound filters nothing";
  }
}

TEST( FclCollisionProvider, ApproachingBoundCoversTheCapsuleRadius )
{
  // A wide box spins about its long axis, so its capsule axis rests while the faces sweep
  const std::string urdf = R"(<robot name="spin"><link name="base_link">)" + sphere( "0.27 0 0" ) +
                           R"(</link><link name="l0"/><link name="box"><collision><geometry>
    <box size="0.2 0.05 0.4"/></geometry></collision></link>)" +
                           joint( "j0", "prismatic", "base_link", "l0", "0 0 0", "1 0 0" ) +
                           joint( "j1", "revolute", "l0", "box", "0 0 0", "0 0 1" ) + "</robot>";
  // The face 15 cm from the ball closes at up to 2 m/s
  ASSERT_TRUE( approachingPairs( urdf, "box", Eigen::Vector2d::Zero() ).empty() );
  const auto pairs = approachingPairs( urdf, "box", Eigen::Vector2d( 0.0, 20.0 ) );
  ASSERT_EQ( pairs.size(), 1u );
  EXPECT_NEAR( pairs.front().distance, 0.15, 1e-6 );
}

TEST( FclCollisionProvider, MeshPairsGetTheExactQuery )
{
  // Meshes have no capsule bound, a sphere next to a mesh base must still be reported
  const auto urdf = meshAndBodyUrdf(
      writeStl( "capsule_collision_tetra.stl", tetrahedron( Eigen::Vector3d::Zero() ) ),
      "0.2 0.02 0.02" );
  // The sphere surface 5 cm beyond the tetrahedron's x extent
  EXPECT_NEAR( meshPairDistance( urdf, -0.05 ), 0.05, 0.02 );
  // Nothing bounds how fast it approaches, so it counts even at rest and far away
  EXPECT_EQ( approachingPairs( meshAndBodyUrdf( writeStl( "capsule_collision_tetra.stl",
                                                          tetrahedron( Eigen::Vector3d::Zero() ) ),
                                                "1 0 0" ),
                               "ball", Eigen::Vector2d::Zero() )
                 .size(),
             1u );
}

TEST( FclCollisionProvider, ConvexMeshesKeepTheirDistanceAndGetAPenetrationDepth )
{
  const auto stl = writeStl( "capsule_collision_tetra.stl", tetrahedron( Eigen::Vector3d::Zero() ) );
  const auto urdf = meshAndBodyUrdf( stl, "0.2 0 0", R"(<mesh filename=")" + stl + R"("/>)" );
  // The second tetrahedron's corner 5 cm beyond the first one's x tip
  EXPECT_NEAR( meshPairDistance( urdf, -0.05 ), 0.05, 1e-6 );
  // Overlapping by 2 cm along x, coal reports overlapping triangle meshes as 0
  EXPECT_LT( meshPairDistance( urdf, -0.12 ), -1e-3 );
  for ( const double slide : { -0.05, -0.12 } ) {
    constexpr double h = 1e-4;
    const double fd =
        ( meshPairDistance( urdf, slide + h ) - meshPairDistance( urdf, slide - h ) ) / ( 2.0 * h );
    const auto pair = meshPair( urdf, slide );
    ASSERT_EQ( pair.dd_dq_chain.size(), 2 );
    EXPECT_NEAR( pair.dd_dq_chain( 1 ), fd, 1e-3 ) << "slide " << slide;
  }
}

TEST( FclCollisionProvider, NonConvexMeshKeepsTheMeshQuery )
{
  // Two tetrahedra in one mesh, their convex hull would contain the ball between them
  auto faces = tetrahedron( Eigen::Vector3d::Zero() );
  const auto second = tetrahedron( Eigen::Vector3d( 0.3, 0, 0 ) );
  faces.insert( faces.end(), second.begin(), second.end() );
  const auto urdf =
      meshAndBodyUrdf( writeStl( "capsule_collision_two_tetra.stl", faces ), "0.2 0 0" );
  EXPECT_NEAR( meshPairDistance( urdf, 0.0 ), 0.08, 1e-6 );
}

TEST( FclCollisionProvider, OpenConvexPatchKeepsTheMeshQuery )
{
  // Without the slanted face a small ball inside the tetrahedron is clear of every triangle
  auto faces = tetrahedron( Eigen::Vector3d::Zero() );
  faces.pop_back();
  const auto urdf = meshAndBodyUrdf( writeStl( "capsule_collision_open_tetra.stl", faces ),
                                     "0.025 0.025 0.025", R"(<sphere radius="0.01"/>)" );
  EXPECT_NEAR( meshPairDistance( urdf, 0.0 ), 0.015, 1e-6 );
}

TEST( FclCollisionProvider, GradientsMatchFiniteDifferences )
{
  const std::string urdf = readFile( robotFile( "athena_arm_simplified.urdf" ) );
  const std::string srdf = readFile( robotFile( "athena_arm_simplified.srdf" ) );
  halley_ik::PinocchioModel model;
  ASSERT_TRUE( model.loadFromURDF( urdf, "base_link", "arm_end_link" ) );
  capsule_collision::FclCollisionProvider provider( model.getModel(), urdf, srdf,
                                                    model.getChainVIndices(), model.getDof() );

  auto pairs_at = [&]( const Eigen::VectorXd &q ) {
    model.computeJointJacobians( q );
    return provider.computeActiveCollisionPairs( model.getModel(), model.getThreadData(), 10.0 );
  };

  std::mt19937 rng( 5 );
  int checked = 0;
  int matching = 0;
  for ( int sample = 0; sample < 20; ++sample ) {
    Eigen::VectorXd q( model.getDof() );
    for ( int i = 0; i < q.size(); ++i ) {
      q( i ) = std::uniform_real_distribution<double>( -1.5, 1.5 )( rng );
    }
    const auto pairs = pairs_at( q );
    Eigen::VectorXd dir = Eigen::VectorXd::Random( q.size() ).normalized();
    // Central difference, coal's distance is only accurate to about 1e-6
    constexpr double h = 1e-4;
    const auto plus = pairs_at( q + h * dir );
    const auto minus = pairs_at( q - h * dir );
    for ( const auto &p : pairs ) {
      if ( p.distance < 1e-3 ) {
        continue; // penetrating or touching pairs have no smooth distance
      }
      const auto find = [&p]( const auto &list ) {
        return std::find_if( list.begin(), list.end(),
                             [&p]( const auto &o ) { return o.pair_idx == p.pair_idx; } );
      };
      const auto p_plus = find( plus );
      const auto p_minus = find( minus );
      if ( p_plus == plus.end() || p_minus == minus.end() ) {
        continue;
      }
      // Witness points slide over faces, so a few pairs are not smooth at this scale
      const double fd = ( p_plus->distance - p_minus->distance ) / ( 2.0 * h );
      if ( std::abs( fd - p.dd_dq_chain.dot( dir ) ) < 2e-3 + 0.1 * std::abs( fd ) ) {
        ++matching;
      }
      ++checked;
    }
  }
  EXPECT_GT( checked, 100 );
  EXPECT_GT( matching, 0.99 * checked ) << matching << " of " << checked;
}
