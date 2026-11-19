# eef_teleop_controller

This `ros2_control` controller turns an end-effector twist, joint velocities or a held
pose into joint position commands. Each cycle solves one QP for the next joint step.
The QP holds the motion window as box bounds and the self-collision, static torque and
manipulability dampers as rows.

- **Type:** `controller_interface::ControllerInterface` plugin
- **Command interfaces:** `<arm_joint>/position`, prefixed with `chained_controller/` if set
- **State interfaces:** `<arm_joint>/position`, `<collision.state_joints>/position`
- **Plugin class:** `eef_teleop_controller/EefTeleopController`

The control cycle is `CycleStepper` ([cycle_stepper.hpp](include/eef_teleop_controller/cycle_stepper.hpp)),
a C++ class without ros2_control. The controller wraps it with ROS I/O, a closed loop
simulation can run it directly.

## Control cycle

```
1. anchor:  last command q_cmd and its velocity v_cmd
            (re-anchor on the measured state if any joint is > max_tracking_error away)
2. window:  [lo, hi] = MotionLimiter(q_cmd, v_cmd, dt)
3. goal:    twist: FK(q_cmd) · exp(shaped twist · dt), hold mode: the held pose,
            joint: q_cmd + v_joint · dt, stop: none, the command is the brake point
4. step:    one QP from seed = clamp(q_cmd + v_cmd·dt), see below
5. command: the step, or the brake point clamp(q_cmd, lo, hi) if ProxQP fails
```

The window is centred on the previous command, not on the measured state. Position
controlled joints lag their command, and centring on the lagging measurement would
make the commanded acceleration jump. `max_tracking_error` (default 0.2 rad) bounds
how far the command may run ahead before the controller re-anchors. The re-anchor
starts at rest on the measured position, a velocity from lagging or dropped readings is
no state the collision rows checked. A joint measured beyond its position limit may only move back toward it.

Each cycle steps toward the goal of that cycle only, so motion the acceleration window
or the damping withholds is dropped.

`twist_limits.*` ramp the commanded tool center twist in the base frame before the
goal is built. The velocity changes along the straight line toward the new command,
so the tool keeps a straight path and the joint window rarely binds. Without it each
joint ramps at its own rate and a corner or a turn in place bends the tool path. On
Athena 1.5 m/s² and 4 rad/s² keep a corner within 2 mm of the commanded path
(`TwistShapingKeepsTheToolOnItsPath`). A twist that follows another command kind ramps
from the arm's current twist.

The brake point is zero velocity clamped into the window. At rest it is an exact
hold. In motion it is the strongest deceleration the acceleration limit allows.

## The QP

    min |J·d − e|² + λ²|d|² + w_v|q + d − q_cmd|² + w_a|q + d − (q_cmd + v_cmd·dt)|²
        + w_n |N·(q + d − q_cmd − dt·v_bias)|²
    s.t. window, collision rows, torque rows, manipulability row

`q` is the seed, `d` the step from it, `e` the twist error to the goal at the seed and
`N` the task nullspace projector. `λ²` is `ik.lambda_squared`. A joint jog replaces the
task term with `|q + d − (q_cmd + v_joint·dt)|²`. ProxSuite solves the QP.

`~/solver_stats` reports the mean, p99 and max time per phase.

The update does not allocate in this package, and callbacks hand commands over through
`realtime_tools::RealtimeThreadSafeBox`, which the update only tries to lock. The first
cycle of a configuration optimization runs the refinement of `halley_ik`, which allocates.
ProxSuite allocates 3 to 14 times
in a converged solve and about 140 times in one that runs to the iteration cap. coal
allocates 2 times per narrowphase query.

- **Damping** (`damping.*`) pulls the step toward constant velocity (`acceleration`)
  and toward rest (`velocity`). Without damping the window alone gives bang-bang motion.
- **Nullspace bias** (`~/nullspace_cmd`) moves joints in the task nullspace only, so
  it does not pull the tool away. `nullspace.weight` scales it against the damping.
- **Self-collision** (`collision.avoidance`): exact coal distances between all pairs the
  SRDF allows, linearized at the last command. Capsule lower bounds, one capsule per
  joint and one per primitive, select the pairs that need the exact query. Each pair closer than
  `activation_distance` adds a velocity damper. The pair approaches at most at
  `(d − safety_distance) / approach_time`. A pair inside `safety_distance` is pushed
  out. With `acceleration_limits_enabled` each pair gets a brake row: the brake of an idle
  cycle, which stops every joint on its own at `acceleration_brake_safety_factor`² times its
  limit, must stop the pair before `safety_distance`. Its closing travel is convex in the
  joint velocities, the chord over the window bounds it linearly. Pairs beyond
  `activation_distance` count if they can reach `safety_distance` within their braking time.
  The arm slides along obstacles instead of stopping. A flat contact has no unique
  witness point, so each pair also keeps the last different distance gradient as a
  second row. Without it the arm rocks between the corners of the contact. At most
  `max_pairs` nearest pairs enter the QP.
- **Static torque** (`torque_limits.*`): gravity torque and its derivative per chain
  joint. The torque approaches its limit at most at `(limit − τ) / approach_time`
  and may not grow beyond it. Only the static gravity torque is limited.
- **Manipulability** (`manipulability.floor`): `log w` of `w = sqrt(det(J Jᵀ))` at the
  tip approaches `log floor` at most at `log(w / floor) / approach_time`. The gradient
  of `log w` stays informative where `w` vanishes. The arm slows down before a
  singularity and slides along it instead of stopping. Pushed straight up into the
  stretched-elbow singularity, Athena keeps `w` above 90% of the floor and 80% of the
  reach (`ManipulabilityFloorHoldsOffTheSingularity`). The gradient holds for revolute
  and prismatic joints.

If the rows are infeasible, a retry adds slack with a quadratic penalty inside the hard
window: one slack for the worst collision row, one for the worst brake row, one per torque
row in fractions of its limit and one for the manipulability row. Their weights, 1e7, 1e7,
1e5 and 1e3, make 1 mm of collision
weigh like 1 % of a torque limit and like 0.1 of log w, so the step violates the collision
rows least, then the torque rows, then the manipulability row, then the task.
`~/solver_status` reports violated row groups in `relaxed_rows`. An infeasible cycle first
runs the main QP to its iteration cap of 50, which allocates in ProxSuite, then the retry
with a cap of 150. If the retry also hits its cap, the controller brakes.

## Configuration optimization

Configuration optimization runs while `~/eef_cmd` messages with all six components `NaN`
keep arriving. It stops when they stop, after `cmd_timeout`, or when another command
arrives. It needs more than 6 joints and uses the nullspace refinement of `halley_ik`. Its interpolation toward the result runs through the
QP like a joint jog, so the collision, torque and manipulability rows still hold.

## Inputs and outputs

| Topic | Type | Meaning |
|---|---|---|
| `~/eef_cmd` (sub) | `geometry_msgs/TwistStamped` | twist of the tool center in the axes of `header.frame_id`, the tip frame if empty. A `NaN` component frees that axis in the axes of `header.frame_id`, e.g. a `NaN` `angular.z` leaves rotation about its z axis free. All six `NaN` run the configuration optimization. A message with an infinite component is ignored |
| `~/joint_cmd` (sub) | `std_msgs/Float64MultiArray` | joint velocities in rad/s, one per arm joint. Takes precedence over the twist and hold mode |
| `~/nullspace_cmd` (sub) | `std_msgs/Float64MultiArray` | joint velocity bias in rad/s applied in the task nullspace |
| `~/goal_pose` (pub) | `geometry_msgs/PoseStamped` | tool center pose of the last command in `base_frame` |
| `~/enabled` (pub) | `std_msgs/Bool` | activation status |
| `~/solver_status` (pub) | `…_msgs/SolverStatus` | per-cycle step result, phase times and smallest collision distance |
| `~/solver_stats` (pub) | `…_msgs/SolverStatsAccumulated` | statistics over 1 s windows |
| `~/collision_markers` (pub) | `visualization_msgs/MarkerArray` | filter capsules and witness lines of the active pairs at 25 Hz, with `collision.publish_markers` |

A joint velocity or bias beyond the velocity limits is scaled down uniformly, so it keeps
its direction. A twist goal moves at most 0.5 m and 0.5 rad per cycle, scaled the same way.

A twist older than `cmd_timeout` brakes the arm. Older joint and nullspace commands
count as zero. The age counts on the steady clock from receipt, so the update time and
`use_sim_time` do not affect it. Commands with a non-finite value are ignored. With `twist_limits` a fresh
zero twist ramps down at the twist limits, a timed out one still brakes. A cycle longer
than two nominal periods, e.g. after a paused simulation, moves at most two periods'
worth.
A missing joint position, from lock contention, keeps the last reading. After more than
0.1 s of consecutive missing readings the update fails. Before the first
full reading after activation the cycle is skipped without writing. A non-finite position
or a non-finite command fails the update without writing, and the controller manager
deactivates the controller.

| Service | Type | Meaning |
|---|---|---|
| `~/hold_mode` | `std_srvs/SetBool` | hold the current tool pose fixed in `hold_mode_world_frame`, fails without its transform |
| `~/reset_pose` | `std_srvs/Empty` | re-anchor at rest on the measured configuration |
| `~/move_tool_center` | `std_srvs/SetBool` | while true, the twist moves the tool center instead of the arm |
| `~/reset_tool_center` | `std_srvs/Empty` | tool center back to the tip frame |
| `~/set_tool_offset` | `…_msgs/SetToolOffset` | set the tool center relative to the tip frame |

In hold mode a 50 Hz timer outside the update thread looks up `hold_mode_world_frame`
in `base_frame`. The update only reads the latest sample. Without a sample, or with one
whose TF stamp is more than `cmd_timeout` old or ahead, the arm brakes, hold mode stays
requested and the timer warns. A stamp of 0, from a chain of static transforms, never ages.
The held target in `base_frame` moves at most at `hold_mode.max_linear_speed` and
`hold_mode.max_angular_speed` per update, so an odometry jump does not jerk the arm, also
after a gap in the transforms.

## Parameters

See [the parameter schema](src/eef_teleop_controller.yaml) for every parameter
and [config/athena.yaml](config/athena.yaml) for an example.

| Parameter | Default | Description |
|---|---|---|
| `arm_joints` | `[]` | chain joints from base to tip (required) |
| `base_frame`, `tip_frame` | `base_link`, `arm_end_link` | ends of the chain |
| `chained_controller` | `""` | prefix of the command interfaces |
| `cmd_timeout` | `0.25` | s, between 0.05 and 2 |
| `max_tracking_error` | `0.2` | re-anchor threshold in rad |
| `velocity_limits` | `[]` | rad/s, empty uses the URDF |
| `acceleration_limits_enabled`, `acceleration_limits` | `true`, `[]` | rad/s², required when enabled |
| `acceleration_brake_safety_factor` | `0.9` | margin of the stopping distance before a position limit |
| `damping.velocity`, `damping.acceleration` | `0.0` | pull toward rest and constant velocity |
| `twist_limits.linear_acceleration`, `twist_limits.angular_acceleration` | `0.0` (off) | m/s², rad/s² of the commanded twist |
| `nullspace.weight` | `1.0` | weight of the nullspace bias |
| `collision.avoidance` | `true` | collision rows, needs an SRDF |
| `collision.srdf_string` | `""` | SRDF, else the `robot_description_semantic` parameter or topic |
| `collision.state_joints` | `[]` | non-arm joints that move collision bodies or the arm's load, read from state interfaces and never commanded, none between `base_frame` and `tip_frame` |
| `collision.safety_distance`, `collision.activation_distance` | `0.02`, `0.1` | m |
| `collision.approach_time`, `collision.max_pairs` | `0.2`, `32` | s, nearest pairs per cycle |
| `collision.publish_markers` | `false` | capsules and witness lines on `~/collision_markers` |
| `torque_limits.default_limit`, `torque_limits.<joint>` | `0.0` (off) | static torque limit in Nm |
| `torque_limits.approach_time` | `0.2` | s |
| `manipulability.floor`, `manipulability.approach_time` | `0.0` (off), `0.2` | w_min, s |
| `smoothing_factor` | `0.0` | EMA on the command, ignored with acceleration limits |
| `hold_mode_world_frame` | `odom` | frame of `~/hold_mode` |
| `hold_mode.max_linear_speed`, `hold_mode.max_angular_speed` | `1.0`, `2.0` | m/s, rad/s of the held target in `base_frame` |

## Timing

`benchmark_cycle` times `CycleStepper::step` on the simplified Athena arm of
`capsule_collision/test/urdf/athena_arm_simplified.urdf` with the
settings of [config/athena.yaml](config/athena.yaml) at 50 Hz and perfect tracking. Teleop
sends a random twist and jog random joint velocities up to half the limit, a new one every
0.5 s from a fixed seed. It is built with the tests.

```bash
colcon build --packages-select eef_teleop_controller --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
taskset -c 24 ros2 run eef_teleop_controller benchmark_cycle 30000 1  # cycles, seed
```

Mean / p99 / max in µs over 30000 cycles, seed 1, on core 24 of an AMD Ryzen 9 9950X
(16 cores, 32 threads) with a load average of 1.3. `step` is the whole cycle.

| Phase | teleop, collision on | teleop, collision off | jog, collision on | jog, collision off |
|---|---|---|---|---|
| step | 9.9 / 21.4 / 185 | 8.1 / 15.1 / 175 | 15.1 / 34.6 / 266 | 11.1 / 21.6 / 158 |
| task | 0.5 / 0.6 / 3.2 | 0.5 / 0.6 / 3.6 | 0.4 / 0.4 / 3.0 | 0.4 / 0.4 / 2.9 |
| collision | 2.0 / 10.2 / 24 | 0 / 0 / 3.1 | 3.9 / 18.0 / 27 | 0 / 0 / 0.2 |
| torque | 1.7 / 1.8 / 5.4 | 1.7 / 1.8 / 5.1 | 1.8 / 1.8 / 5.5 | 1.7 / 1.8 / 12 |
| qp | 4.8 / 11.5 / 173 | 4.9 / 11.9 / 172 | 8.4 / 19.9 / 243 | 8.3 / 18.8 / 155 |

## Build and test

```bash
colcon build --packages-up-to eef_teleop_controller --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
colcon test --packages-select eef_teleop_controller && colcon test-result --verbose
```

Tests need `rtest` and `libgmock-dev`.
