# franka-spine

Upstream `franka_spine_server` (franka_ros2 jazzy pin `73a1501`) in a thin container. The spine
lift is **not** `ros2_control` — the node wraps an HTTPS REST API on the mobile base.

## Interface

| Kind | Name | Type |
|---|---|---|
| action | `/franka_spine_node/move_absolute` | `franka_spine_msgs/action/MoveAbsolute` |
| service | `/franka_spine_node/get_state` | `franka_spine_msgs/srv/GetSpineState` |
| service | `/franka_spine_node/get_position` | `franka_spine_msgs/srv/GetPosition` |
| service | `/franka_spine_node/switch_on` | `franka_spine_msgs/srv/SwitchOn` |
| service | `/franka_spine_node/switch_off` | `franka_spine_msgs/srv/SwitchOff` |
| service | `/franka_spine_node/halt` | `franka_spine_msgs/srv/Halt` |
| service | `/franka_spine_node/fault_reset` | `franka_spine_msgs/srv/FaultReset` |
| service | `/franka_spine_node/get_parameters_spine` | `franka_spine_msgs/srv/GetParameters` |

`MoveAbsolute` goal: `position` [m], `velocity` [m/s > 0], `acceleration` [m/s² > 0],
`deceleration` [m/s² > 0]. Feedback: `current_position` [m] at `feedback_rate` (10 Hz).
Result: `success`, `stop_by`, `error`.

**A goal is REJECTED while a motion is in progress.** Cancel is always accepted and calls
`halt_motion()`. The lift jog module in `franka_vr` is built around exactly this: it issues one
lookahead goal at a time and cancels on release or reversal.

## Configuration

| Env | Required | Meaning |
|---|---|---|
| `SPINE_IP` | yes | Host of the REST API (`https://<ip>/spine/api`). The node dies if empty. |
| `SPINE_NAMESPACE` | no | ROS namespace for the node (default: none). |

TLS verification is disabled upstream (`session.verify = False`). Keep the spine on a private network.
