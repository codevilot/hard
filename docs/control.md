# Outbound ROS control

CLI 0.1.0 accepts an optional device-level `control ros2` block.
[See the complete example](../examples/ros2/control.hard).
These commands are offline previews. They neither load ROS nor contact a device.

```sh
hard control examples/ros2/control.hard start
hard control examples/ros2/control.hard stop
hard control examples/ros2/control.hard move axis_1 0.005
```

The target is an absolute angle in radians. An offline plan checks the route and
number format. Step size and joint limits require live evidence. The preview
cannot predict whether a request will be admitted.

## Semantics

- One SetBool service receives true for start and false for stop. The start
  and stop labels describe the upstream effects for human review. The server
  response can only confirm acknowledgement. Neither operation proves motor
  power or provides emergency stopping.
- Bind action targets with `members axis_1 axis_2`. Legacy `axis_1 through axis_2` expands a numeric suffix with a common prefix. Use explicit members for other names. Routes cannot overlap.
  Each goal contains one position for one joint. Require a controller that
  accepts partial goals, handles omitted joints correctly and independently
  enforces all dynamic limits. Duration is 2000–5000 ms. The requested
  displacement must exceed tolerance and be at most max_step (up to 0.01 rad).
- The optional fault_topic carries std_msgs/String. Every message vetoes
  execution. The supervisor must independently account for faults already
  active before discovery.
- `hard serve` does not dispatch this block. The older `hard driver` interface
  requires a distinct lifecycle definition and cannot execute these profiles.

## Supervision contract

With `identity MODEL scope SCOPE`, pass `--instance ID` before `--execute`. The grant must also match the request fields `identity`, `scope` and `instance`. The supervisor must verify hardware identity independently. Legacy profiles without identity lack this check.

Live dispatch requires the explicit final flag `--execute`, a sourced Linux
ROS 2 Jazzy environment with rclpy, diagnostic_msgs, sensor_msgs, std_srvs,
std_msgs, trajectory_msgs, action_msgs and control_msgs, and a separate trusted
supervisor. HARD does not supply production authorization. Restrict the DDS
domain. ROS names and publisher counts do not authenticate participants.

The CLI writes a JSON request descriptor to stderr, including a unique
session node name. A supervising launcher can read this descriptor.
It must independently validate each request, exclusive ownership, physical
limits, readiness, the actual upstream device, and the effects of power
changes. It must prohibit concurrent commands, hold a persistent interlock
after any unknown result, and provide independent watchdog and stop functions.

The supervisor publishes stamped diagnostic_msgs/DiagnosticArray on the
declared topic. A record addressing this request has hardware_id equal to
the session, name equal to the selected endpoint, level OK, message GRANTED
and unique key/value fields device and operation. Motion also requires
joint, target_rad and the independently approved lower and upper positions
in radians. Bounds must stay constant. Use synchronized clocks. Renew the
grant within the specified age (25–150 ms) until the final response.
A missing grant blocks **all** operations, including the normal stop request.

Discovery waits up to five seconds. Motion also requires fresh, complete
JointState feedback from a single publisher and a unique action endpoint.
The client requests cancellation on loss of supervision during an accepted
goal. It never retries a goal. A missing goal acknowledgement can leave
no handle to cancel. A cancellation request gives no proof of a physical
stop. An in-flight service cannot be recalled. The client reports ambiguous
outcomes for external reconciliation. Never infer that the device is safe
from process exit or automatically repeat an unconfirmed request.

TARGET_OBSERVED requires a successful action result followed by a fresh
measurement stamped after receipt of that result within the declared tolerance.
It makes no claim about stability, contact or collision avoidance.

## Reproduce the fixture

From the repository root after sourcing ROS 2 Jazzy, run

```sh
cargo build --locked
/usr/bin/python3 tests/control.py
```

The fixture remaps endpoints under a random local namespace. Its simulated
grants exist solely for synthetic devices. Never run it in a live robot domain.
Pass additional trusted control definitions as arguments to test their routes.
