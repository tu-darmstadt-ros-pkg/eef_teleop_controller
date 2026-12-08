# eef_teleop_controller

eef_teleop_controller is a `ros2_control` controller for end-effector teleoperation of robot
arms. It turns a tool twist, joint velocities or a held pose into joint position or velocity commands
and solves one QP per cycle, so every step respects the limits and keeps the arm clear of
self-collisions.

| Package | Content |
|---|---|
| [`eef_teleop_controller`](eef_teleop_controller) | the controller plugin `eef_teleop_controller/EefTeleopController` |
| [`eef_teleop_controller_msgs`](eef_teleop_controller_msgs) | status messages and the tool offset service |
| [`capsule_collision`](capsule_collision) | capsule self-collision distances and Jacobians for Pinocchio models |

## Features

- Twist teleop, joint jog and a hold mode that keeps the tool pose while the base moves
- Joint position, velocity, acceleration and static torque limits in every step
- Self-collision avoidance with braking-aware distance rows, so the arm can always stop in time
- Manipulability floor that keeps the arm out of singularities
- `NaN` twist components free single axes, an all-`NaN` twist optimizes the arm
  configuration in place
- Brakes on stale commands and falls back to a clamped stop if the QP fails
- 10 µs mean and 21 µs p99 per cycle on a 7-DOF arm with collision checks

## Quick start

```yaml
controller_manager:
  ros__parameters:
    eef_teleop_controller:
      type: eef_teleop_controller/EefTeleopController
```

```bash
ros2 topic pub /eef_teleop_controller/eef_cmd geometry_msgs/msg/TwistStamped \
  "{twist: {linear: {x: 0.05}}}" -r 50
```

[config/athena.yaml](eef_teleop_controller/config/athena.yaml) is a full example
configuration. The [controller README](eef_teleop_controller/README.md) describes the
control cycle, the QP, all topics and parameters, and the timing benchmark.

## Build

The controller depends on [halley_ik](https://github.com/tu-darmstadt-ros-pkg/halley_ik).
Clone both into your workspace.

```bash
colcon build --packages-up-to eef_teleop_controller --cmake-args -DCMAKE_BUILD_TYPE=Release
```

## License

BSD-3-Clause
