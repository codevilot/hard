# Serving a ROS 2 interface

HARD CLI 0.0.3 adds an optional `server ros2` block at device scope.
The document header stays `hard 0.0.1`. The transport describes the device
side. The server describes what other programs can request or subscribe to.
`hard check` prints both plans without loading code. `hard inspect` also
checks native export names. Neither command starts a server.

## Run the simulated arm

On Linux, source ROS 2 Jazzy with rclpy, std_srvs, sensor_msgs, std_msgs,
control_msgs, action_msgs and trajectory_msgs available to /usr/bin/python3.
The CLI embeds the Python server. The native device uses the Rust session
worker, so this simulation needs no C++ ROS build. Use a trusted isolated
ROS graph. The runtime grants capabilities to reachable callers and does
not authenticate them. Use independent access controls on real deployments.

Review [the definition](../examples/server/arm.hard) and [simulated provider](../examples/server/bench.c).
Run the following from the repository root in a private test environment.

```sh
source /opt/ros/jazzy/setup.bash
cargo build --locked
./tests/ros_server.sh
```

The test creates a temporary library and namespace, makes real ROS requests
against the in-memory provider, checks limits, cancels an active action,
observes the latched fault, resets and checks power-off feedback.

For manual inspection use a separate, isolated test domain in both terminals.
Verify there are no existing users of the example endpoints.

```sh
cc -std=c11 -shared -fPIC -Iinclude examples/server/bench.c -o examples/server/bench.so
target/debug/hard inspect examples/server/arm.hard
target/debug/hard serve examples/server/arm.hard --allow-native --allow-power --execute
```

The server connects once. It never automatically enables power. A Trigger
request on /bench/status returns a JSON snapshot in the message field.
The SetBool response on /bench/power records the hook, its raw return value
and the subsequent feedback. See [lifecycle](lifecycle.md) for the exact
readiness and power conditions. A session lost during an operation requires
external reconciliation. Shutdown does not imply power-off.

## Supported declarations

| Declaration inside server ros2 | Behavior |
| --- | --- |
| service std_srvs/SetBool /bench/power power | Native power-on for true and power-off for false |
| service std_srvs/Trigger /bench/reset reset | Clear a recoverable native session fault after recovery |
| service std_srvs/Trigger /bench/cancel cancel | Invoke the native cancel hook when idle. For an active goal use the action cancel request |
| service std_srvs/Trigger /bench/status status | Query a snapshot. Success means the snapshot was obtained |
| publish std_msgs/String /bench/state state 10hz | Periodic JSON snapshot including busy, sample availability and most recent error |
| publish sensor_msgs/JointState /bench/joints joints 20hz | One monitored native joint while ready, or fresh named ROS positions in definition order |
| publish std_msgs/String /bench/errors errors | JSON error events. Incoming driver text is preserved under raw |
| action_server control_msgs/FollowJointTrajectory /bench/trajectory move | One supervised native joint with cooperative cancellation |

Periodic publications accept 1hz through 100hz. These are timer requests
and offer no real-time guarantee. Native stamps describe the host snapshot.
Forwarded joint samples preserve the source timestamp. Missing or duplicate
names, non-finite positions and stale samples do not yield a joint publication.

A native server needs the five lifecycle hooks and a power service.
Supply --allow-native and --allow-power. Only a declared action server
also requires --execute. The action supports a single point with one position
for the authorized joint, 100–5000 ms in integer milliseconds. Scheduled starts,
velocities, accelerations, effort, extra points and tolerance options are
unsupported. Concurrent requests cannot queue motion. The session validates
bounds, step and speed again against feedback before dispatch.

Action providers implement hard_move_v3 from [hard.h](../include/hard.h).
Poll the borrowed interruption callback during motion. The provider owns
device monitoring, stopping and verification. Code 32 requires confirmed
stationary cancellation. Code 33 indicates an unknown stop. A confirmed
cancellation still latches a fault until reset. A failed stop blocks reset.
The provider must handle loss of communications independently. Neither
ROS cancellation nor termination of the worker is an emergency stop.

## Forwarding to an existing driver

For an [external driver plan](lifecycle.md#external-ros-2-driver) with
`driver set_bool /demo/set`, add this block at device scope.

```text
server ros2 {
    service std_srvs/SetBool /demo/set driver
    client std_srvs/SetBool /backend/set driver
    service std_srvs/Trigger /demo/status status
    publish sensor_msgs/JointState /demo/joints joints 20hz
    publish std_msgs/String /demo/state state 10hz
    publish std_msgs/String /demo/errors errors
}
```

Remap the original server to /backend/set in its launch scope. Run
`hard serve FILE --allow-driver` in a sourced ROS environment. The server
checks for a unique upstream and public endpoint, calls SetBool once and
returns the driver's response. It never retries ambiguous requests. An
unconfirmed response locks further requests until external reconciliation
and restart. Service discovery alone provides no exclusivity or authorization.
Restrict direct access to upstream endpoints. State ACCEPTED records driver
acknowledgement only. This mode does not start a supervised motion session.
The existing ROS action client remains available through a separate session.

## Explicit start and stop events

See the [complete forwarding definition](../examples/ros2/driver.hard).
The public SetBool request selects start for true and stop for false.

```text
on start {
    require unique client 1000ms
    forward client true once
    await reply 8000ms
    on unknown lock
}
```

Declare both events together. Stop must forward false. Discovery waits
1–1000 ms for availability and checks uniqueness before dispatch.
The reply deadline is 1–8000 ms. Old definitions use the maximum waits.
An uncertain result locks both directions, even if a late reply arrives.

The optional `on driver_error` block inhibits future starts on **any** string
received on the fault topic and publishes the raw text. Status reports
`start_inhibited`. A stop remains available unless the request path is
already locked. This policy does not cancel an in-flight request or stop
the underlying driver. It is local to the server process. Reconcile actual
device state before restarting. Use independent safeguards and access control.
