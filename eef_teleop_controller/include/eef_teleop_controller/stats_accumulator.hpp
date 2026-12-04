// Copyright 2026

#ifndef EEF_TELEOP_CONTROLLER__STATS_ACCUMULATOR_HPP_
#define EEF_TELEOP_CONTROLLER__STATS_ACCUMULATOR_HPP_

#include <array>
#include <vector>

#include "rclcpp/time.hpp"

#include "eef_teleop_controller_msgs/msg/solver_stats_accumulated.hpp"
#include "eef_teleop_controller_msgs/msg/solver_status.hpp"

namespace eef_teleop_controller
{

/// Folds per cycle SolverStatus messages into a SolverStatsAccumulated per window
class StatsAccumulator
{
public:
  using StatusMsg = eef_teleop_controller_msgs::msg::SolverStatus;
  using StatsMsg = eef_teleop_controller_msgs::msg::SolverStatsAccumulated;

  explicit StatsAccumulator( double publish_interval_s );

  /// Clears the window and total_cycles, call on activation
  void reset( const rclcpp::Time &now );

  /// Returns true when the interval has elapsed, the closed window is then in lastWindow()
  bool record( const StatusMsg &status, const rclcpp::Time &now );

  const StatsMsg &lastWindow() const { return last_window_; }

private:
  void resetWindow();

  StatsMsg stats_;
  StatsMsg last_window_;
  /// Timing samples of this window in the order step, task, collision, torque, qp
  std::array<std::vector<double>, 5> timings_;
  rclcpp::Time window_start_{ 0, 0, RCL_ROS_TIME };
  double publish_interval_s_;
};

} // namespace eef_teleop_controller

#endif // EEF_TELEOP_CONTROLLER__STATS_ACCUMULATOR_HPP_
