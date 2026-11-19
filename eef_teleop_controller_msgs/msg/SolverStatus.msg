# Published every cycle on ~/solver_status
std_msgs/Header header

bool solved                      # A step QP ran this cycle
bool fallback                    # The step QP failed, the window brake was commanded
float64 solve_time_us            # Whole QP step in microseconds
float64 step_time_us             # Whole stepper cycle in microseconds

# One-step QP phases in microseconds
float64 task_us                  # Kinematics, task, damping and nullspace terms
float64 collision_us             # Distances and collision rows
float64 torque_us                # Gravity, torque and manipulability rows
float64 qp_us                    # ProxSuite, including the slack retry
float64 error_norm               # Twist error norm at the seed, 0 without a step

float64 manipulability           # Yoshikawa manipulability w = sqrt(det(J*J^T)) at the command
float64 nullspace_speed          # Norm of the commanded nullspace velocity in rad/s
bool hold_mode
float64 goal_error_norm          # Twist error norm between the goal and the pose of the command
# Smallest self-collision distance in m among the pairs the step checks, those inside
# collision.activation_distance plus, with acceleration limits, a bound on their stopping distance.
# +inf without such a pair.
float64 min_collision_distance
# Bits of the rows the step had to violate because they were infeasible together.
uint8 relaxed_rows
uint8 COLLISION_ROWS=1
uint8 LIMIT_ROWS=2               # Torque and manipulability rows
