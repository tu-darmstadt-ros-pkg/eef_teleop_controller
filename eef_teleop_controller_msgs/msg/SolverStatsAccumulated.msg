# Published on ~/solver_stats once per window of 1 s
std_msgs/Header header

uint64 total_cycles                     # Update cycles since activation
uint64 window_cycles
float64 window_duration_s

uint64 solve_count                      # Cycles with a step QP
uint64 fallback_count                   # Steps whose QP failed, so the window brake was commanded

# Over the solves, in microseconds
float64 solve_time_avg_us
float64 solve_time_min_us
float64 solve_time_max_us

# Phases of all cycles in microseconds, see SolverStatus. A window keeps its first 4096 samples.
float64 step_time_avg_us
float64 step_time_p99_us
float64 step_time_max_us
float64 task_avg_us
float64 task_p99_us
float64 task_max_us
float64 collision_avg_us
float64 collision_p99_us
float64 collision_max_us
float64 torque_avg_us
float64 torque_p99_us
float64 torque_max_us
float64 qp_avg_us
float64 qp_p99_us
float64 qp_max_us

# Over the solves
float64 error_norm_avg
float64 error_norm_min
float64 error_norm_max

# Over all cycles
float64 manipulability_avg
float64 manipulability_min
float64 manipulability_max
uint64 nullspace_applied_count          # Cycles with a nonzero nullspace command
float64 goal_error_norm_avg
float64 goal_error_norm_min
float64 goal_error_norm_max
