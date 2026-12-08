# eef_teleop_controller

This `ros2_control` controller turns an end-effector twist, joint velocities or a held
pose into joint position or velocity commands. Each cycle solves one QP for the next joint step.
The QP holds the motion window as box bounds and the self-collision, static torque and
manipulability dampers as rows.

- **Type:** `controller_interface::ControllerInterface` plugin
- **Command interfaces:** `<arm_joint>/<interface_type>` (`position` or `velocity`), prefixed with `chained_controller/` if set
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

With `interface_type: velocity` the controller writes the velocity of that step plus a
position feedback, `(q_next − q_cmd) / dt + k · (q_cmd − q_measured)`, clamped to the
velocity limits, and the downstream integrates it. The downstream integrates open loop, so
without the feedback any lag or sag would accumulate up to `max_tracking_error`, and the
arm would not hold its command at rest. `k` is `position_feedback_gain`. A cycle that writes nothing leaves the last velocity in the interface, so the
downstream has to stop on a velocity that is not refreshed, as the velocity mode of
`safety_position_controller` does.

The window is centred on the previous command, not on the measured state, because
position controlled joints lag their command and a lagging anchor would make the
commanded acceleration jump. If the command runs more than `max_tracking_error`
(default 0.2 rad) ahead, the controller re-anchors at rest on the measured position. A
joint measured beyond its position limit may only move back toward it.

Each cycle steps toward the goal of that cycle only. Motion that the window or the
damping holds back is dropped, not caught up later.

`twist_limits.*` ramp the commanded tool twist in the base frame along a straight line
toward the new command. Without them each joint ramps at its own rate and corners bend
the tool path. On Athena 1.5 m/s² and 4 rad/s² keep a corner within 2 mm of the path
(`TwistShapingKeepsTheToolOnItsPath`).

The brake point is zero velocity clamped into the window. At rest it holds exactly. In
motion it is the strongest deceleration the acceleration limit allows.

## The QP

    min |J·d − e|² + λ²|d|² + w_v|q + d − q_cmd|² + w_a|q + d − (q_cmd + v_cmd·dt)|²
        + w_n |N·(q + d − q_cmd − dt·v_bias)|²
    s.t. window, collision rows, torque rows, manipulability row

`q` is the seed, `d` the step from it, `e` the twist error to the goal at the seed and
`N` the task nullspace projector. `λ²` is `ik.lambda_squared`. A joint jog replaces the
task term with `|q + d − (q_cmd + v_joint·dt)|²`. ProxSuite solves the QP.

- **Damping** (`damping.*`) pulls the step toward constant velocity (`acceleration`)
  and toward rest (`velocity`). Without damping the window alone gives bang-bang motion.
- **Nullspace bias** (`~/nullspace_cmd`) moves joints in the task nullspace only, so
  it does not pull the tool away. `nullspace.weight` scales it against the damping.
- **Self-collision** (`collision.avoidance`) uses exact coal distances between the pairs
  the SRDF allows, linearized at the last command. Capsule lower bounds select the pairs
  that need the exact query, and at most `max_pairs` nearest pairs enter the QP.
  - Each pair closer than `activation_distance` approaches at most at
    `(d − safety_distance) / approach_time`. A pair inside `safety_distance` is pushed out.
  - With `acceleration_limits_enabled` each pair also gets a brake row: braking every joint
    at `acceleration_brake_safety_factor`² times its limit must stop the pair before
    `safety_distance`. The chord over the window bounds the convex braking travel linearly.
    Pairs beyond `activation_distance` count if they can reach `safety_distance` while braking.
  - Each pair keeps its last different gradient as a second row, so the arm slides along a
    flat contact instead of rocking between its corners.
- **Static torque** (`torque_limits.*`): the gravity torque of each chain joint approaches
  its limit at most at `(limit − τ) / approach_time` and may not grow beyond it.
- **Manipulability** (`manipulability.floor`): `log w` of `w = sqrt(det(J Jᵀ))` approaches
  `log floor` at most at `log(w / floor) / approach_time`. The arm slows down before a
  singularity and slides along it. Pushed straight up into the stretched-elbow singularity,
  Athena keeps `w` above 90% of the floor and 80% of the reach
  (`ManipulabilityFloorHoldsOffTheSingularity`).

If the rows are infeasible, a retry adds slack with a quadratic penalty inside the hard
window: one slack for the worst collision row, one for the worst brake row, one per torque
row in fractions of its limit and one for the manipulability row. The weights 1e7, 1e7, 1e5
and 1e3 make 1 mm of collision weigh like 1 % of a torque limit and like 0.1 of `log w`. The
step therefore gives up the task first, then manipulability, then torque, and collision
last. `~/solver_status` reports the relaxed row groups in `relaxed_rows`. The main QP is
capped at 50 iterations and the retry at 150. If the retry also hits its cap, the
controller brakes.

`~/solver_stats` reports the mean, p99 and max time per phase.

The update does not allocate in this package, and callbacks hand commands over through
`realtime_tools::RealtimeThreadSafeBox`, which the update only tries to lock. Dependencies
do allocate. ProxSuite allocates 3 to 14 times in a converged solve and about 140 times at
the iteration cap. coal allocates 2 times per narrowphase query. The first cycle of a
configuration optimization runs the `halley_ik` refinement, which allocates.

## Configuration optimization

Configuration optimization runs while `~/eef_cmd` messages with all six components `NaN`
keep arriving, and stops on `cmd_timeout` or another command. It needs more than 6 joints
and uses the nullspace refinement of `halley_ik`. The motion toward the result runs through
the QP like a joint jog, so all rows still hold.

## Inputs and outputs

| Topic | Type | Meaning |
|---|---|---|
| `~/eef_cmd` (sub) | `geometry_msgs/TwistStamped` | tool center twist in the axes of `header.frame_id`, the tip frame if empty. A `NaN` component frees that axis, e.g. `NaN` `angular.z` frees rotation about z. All six `NaN` run the configuration optimization |
| `~/joint_cmd` (sub) | `std_msgs/Float64MultiArray` | joint velocities in rad/s, one per arm joint. Takes precedence over the twist and hold mode |
| `~/nullspace_cmd` (sub) | `std_msgs/Float64MultiArray` | joint velocity bias in rad/s applied in the task nullspace |
| `~/goal_pose` (pub) | `geometry_msgs/PoseStamped` | tool center pose of the last command in `base_frame` |
| `~/enabled` (pub) | `std_msgs/Bool` | activation status |
| `~/solver_status` (pub) | `…_msgs/SolverStatus` | per-cycle step result, phase times and smallest collision distance |
| `~/solver_stats` (pub) | `…_msgs/SolverStatsAccumulated` | statistics over 1 s windows |
| `~/collision_markers` (pub) | `visualization_msgs/MarkerArray` | filter capsules and witness lines of the active pairs at 25 Hz, with `collision.publish_markers` |

Commands:
- An `~/eef_cmd` with an infinite component and joint or nullspace commands with any
  non-finite value, or of the wrong size, are ignored.
- A joint velocity or bias beyond the velocity limits is scaled down uniformly, so it keeps
  its direction. A twist goal moves at most 0.5 m and 0.5 rad per cycle, scaled the same way.
- With `twist_limits` a fresh zero twist ramps down at the twist limits.
- A twist older than `cmd_timeout` brakes the arm, even with `twist_limits`. Older joint and
  nullspace commands count as zero. The age counts on the steady clock from receipt, so
  `use_sim_time` does not affect it.
- A cycle longer than two nominal periods, e.g. after a paused simulation, moves at most two
  periods' worth.

State:
- A joint position missing due to lock contention keeps the last reading. After 0.1 s of
  missing readings the update fails.
- Until the first full reading after activation, cycles are skipped without writing.
- A non-finite position or computed joint command fails the update without writing, and the
  controller manager deactivates the controller.

| Service | Type | Meaning |
|---|---|---|
| `~/hold_mode` | `std_srvs/SetBool` | hold the current tool pose fixed in `hold_mode_world_frame`, fails without its transform |
| `~/reset_pose` | `std_srvs/Empty` | re-anchor at rest on the measured configuration |
| `~/move_tool_center` | `std_srvs/SetBool` | while true, the twist moves the tool center instead of the arm |
| `~/reset_tool_center` | `std_srvs/Empty` | tool center back to the tip frame |
| `~/set_tool_offset` | `…_msgs/SetToolOffset` | set the tool center relative to the tip frame |

In hold mode a 50 Hz timer outside the update thread looks up `hold_mode_world_frame` in
`base_frame`, and the update reads only the latest sample. If there is no sample, or its
stamp is more than `cmd_timeout` old or ahead, the arm brakes and hold mode stays requested.
A stamp of 0, from static transforms, never ages. The held target moves at most at
`hold_mode.max_linear_speed` and `hold_mode.max_angular_speed`, so an odometry jump or a gap
in the transforms does not jerk the arm.

## Parameters

See [the parameter schema](src/eef_teleop_controller.yaml) for every parameter
and [config/athena.yaml](config/athena.yaml) for an example.

| Parameter | Default | Description |
|---|---|---|
| `arm_joints` | `[]` | chain joints from base to tip (required) |
| `base_frame`, `tip_frame` | `base_link`, `arm_end_link` | ends of the chain |
| `chained_controller` | `""` | prefix of the command interfaces |
| `interface_type` | `position` | `position` or `velocity` command interfaces |
| `cmd_timeout` | `0.25` | s, between 0.05 and 2 |
| `max_tracking_error` | `0.2` | re-anchor threshold in rad |
| `position_feedback_gain` | `5.0` | 1/s, velocity output only, pulls the joints to the command |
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

Mean / p99 / max in µs over 30000 cycles, seed 1, on ROS 2 Lyrical and core 24 of an AMD
Ryzen 9 9950X (16 cores, 32 threads) with a load average of 4.6. `step` is the whole cycle.

| Phase | teleop, collision on | teleop, collision off | jog, collision on | jog, collision off |
|---|---|---|---|---|
| step | 9.6 / 20.5 / 182 | 7.9 / 14.3 / 161 | 14.4 / 32.3 / 249 | 10.5 / 20.1 / 146 |
| task | 0.5 / 0.6 / 3.1 | 0.5 / 0.6 / 3.2 | 0.4 / 0.5 / 6.7 | 0.4 / 0.4 / 2.9 |
| collision | 1.9 / 9.6 / 20 | 0 / 0 / 0.5 | 3.6 / 16.8 / 27 | 0 / 0 / 2.1 |
| torque | 1.8 / 2.1 / 17 | 1.8 / 2.0 / 5.2 | 1.8 / 2.2 / 5.3 | 1.7 / 1.8 / 9.5 |
| qp | 4.6 / 10.8 / 166 | 4.8 / 11.1 / 158 | 7.9 / 18.6 / 228 | 7.7 / 17.2 / 144 |

## Build and test

```bash
colcon build --packages-up-to eef_teleop_controller --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
colcon test --packages-select eef_teleop_controller && colcon test-result --verbose
```

Tests need `rtest` and `libgmock-dev`.
