// Copyright 2026
#include "eef_teleop_controller/stats_accumulator.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>

namespace eef_teleop_controller
{

namespace
{

// Reserved up front so recording never allocates. A longer window keeps the first samples.
constexpr std::size_t kMaxTimingSamples = 4096;

void finalizeTiming( std::vector<double> &samples, double &avg, double &p99, double &max )
{
  if ( samples.empty() ) {
    return;
  }
  double sum = 0.0;
  for ( double t : samples ) { sum += t; }
  avg = sum / static_cast<double>( samples.size() );
  max = *std::max_element( samples.begin(), samples.end() );
  const auto k = samples.begin() + static_cast<std::ptrdiff_t>( 0.99 * ( samples.size() - 1 ) );
  std::nth_element( samples.begin(), k, samples.end() );
  p99 = *k;
}

} // namespace

StatsAccumulator::StatsAccumulator( double publish_interval_s )
    : publish_interval_s_( publish_interval_s )
{
  for ( auto &samples : timings_ ) { samples.reserve( kMaxTimingSamples ); }
}

void StatsAccumulator::resetWindow()
{
  const uint64_t total = stats_.total_cycles;
  stats_ = StatsMsg{};
  stats_.total_cycles = total;
  stats_.solve_time_min_us = std::numeric_limits<double>::max();
  stats_.solve_time_max_us = 0.0;
  stats_.error_norm_min = std::numeric_limits<double>::max();
  stats_.error_norm_max = 0.0;
  stats_.manipulability_min = std::numeric_limits<double>::max();
  stats_.manipulability_max = 0.0;
  stats_.goal_error_norm_min = std::numeric_limits<double>::max();
  stats_.goal_error_norm_max = 0.0;
  for ( auto &samples : timings_ ) { samples.clear(); }
}

void StatsAccumulator::reset( const rclcpp::Time &now )
{
  resetWindow();
  stats_.total_cycles = 0;
  window_start_ = now;
}

void StatsAccumulator::record( const StatusMsg &m, const rclcpp::Time &now,
                               const std::shared_ptr<StatsPub> &pub )
{
  auto &s = stats_;
  // Time from another clock or time that went backwards would hold the window open
  if ( now.get_clock_type() != window_start_.get_clock_type() ||
       now.nanoseconds() < window_start_.nanoseconds() ) {
    resetWindow();
    window_start_ = now;
  }

  s.total_cycles++;
  s.window_cycles++;

  s.manipulability_avg += m.manipulability;
  s.manipulability_min = std::min( s.manipulability_min, m.manipulability );
  s.manipulability_max = std::max( s.manipulability_max, m.manipulability );

  s.goal_error_norm_avg += m.goal_error_norm;
  s.goal_error_norm_min = std::min( s.goal_error_norm_min, m.goal_error_norm );
  s.goal_error_norm_max = std::max( s.goal_error_norm_max, m.goal_error_norm );

  if ( timings_[0].size() < kMaxTimingSamples ) {
    timings_[0].push_back( m.step_time_us );
    timings_[1].push_back( m.task_us );
    timings_[2].push_back( m.collision_us );
    timings_[3].push_back( m.torque_us );
    timings_[4].push_back( m.qp_us );
  }

  if ( m.solved ) {
    s.solve_count++;

    s.solve_time_avg_us += m.solve_time_us;
    s.solve_time_min_us = std::min( s.solve_time_min_us, m.solve_time_us );
    s.solve_time_max_us = std::max( s.solve_time_max_us, m.solve_time_us );

    s.error_norm_avg += m.error_norm;
    s.error_norm_min = std::min( s.error_norm_min, m.error_norm );
    s.error_norm_max = std::max( s.error_norm_max, m.error_norm );

    if ( m.fallback ) {
      s.fallback_count++;
    }
  }

  if ( std::abs( m.nullspace_speed ) > 1e-10 ) {
    s.nullspace_applied_count++;
  }

  double window_elapsed = ( now - window_start_ ).seconds();
  if ( window_elapsed >= publish_interval_s_ && pub && pub->trylock() ) {
    s.header.stamp = now;
    s.window_duration_s = window_elapsed;

    s.manipulability_avg /= static_cast<double>( s.window_cycles );
    s.goal_error_norm_avg /= static_cast<double>( s.window_cycles );
    if ( s.solve_count > 0 ) {
      double n = static_cast<double>( s.solve_count );
      s.solve_time_avg_us /= n;
      s.error_norm_avg /= n;
    }
    finalizeTiming( timings_[0], s.step_time_avg_us, s.step_time_p99_us, s.step_time_max_us );
    finalizeTiming( timings_[1], s.task_avg_us, s.task_p99_us, s.task_max_us );
    finalizeTiming( timings_[2], s.collision_avg_us, s.collision_p99_us, s.collision_max_us );
    finalizeTiming( timings_[3], s.torque_avg_us, s.torque_p99_us, s.torque_max_us );
    finalizeTiming( timings_[4], s.qp_avg_us, s.qp_p99_us, s.qp_max_us );

    if ( s.solve_count == 0 ) {
      s.solve_time_min_us = 0.0;
      s.error_norm_min = 0.0;
    }

    pub->msg_ = s;
    pub->unlockAndPublish();

    resetWindow();
    window_start_ = now;
  }
}

} // namespace eef_teleop_controller
