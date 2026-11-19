# eef_teleop_controller_msgs

This package defines the messages and the service of
[`eef_teleop_controller`](../eef_teleop_controller). Dashboards and loggers
can depend on it without the controller, Pinocchio and ProxSuite.

| Interface | Topic or service | Content |
|---|---|---|
| `msg/SolverStatus` | `~/solver_status` | step result of every cycle (solved, fallback, relaxed rows), the time per QP phase and the smallest collision distance |
| `msg/SolverStatsAccumulated` | `~/solver_stats` | solve and fallback counts and solve statistics over a 1 s window, with p99 per phase |
| `srv/SetToolOffset` | `~/set_tool_offset` | tool center pose relative to the tip frame |

```cmake
find_package(eef_teleop_controller_msgs REQUIRED)
```
```cpp
#include "eef_teleop_controller_msgs/msg/solver_status.hpp"
```
