# Trace a service or topic to a device

Runtime 0.2.4 accepts typed handlers in a `hard 0.0.1` document. Use
`requires runtime 0.2.4` to reject older tools. Choose the process that
owns the device before assigning endpoints.

## Existing driver

Follow [relay.hard](../examples/interface/relay.hard) from the public
`SetBool` service to a distinct upstream service.

```hard
service std_srvs/SetBool /bench/set {
    when request.data == true call enable
    when request.data == false call disable
}
client std_srvs/SetBool /bench/upstream vendor
```

The named procedure lives at device scope.

```hard
procedure enable {
    require state WAITING
    require no_fault
    require unique vendor 1000ms
    call vendor true once
    await reply 400ms
    on success transition STARTING respond "Start accepted"
    on failure transition REJECTED respond reply.message
    on timeout transition UNKNOWN lock
}
```

The example also requires fresh interlock data. The state guard is optional
on start. Stop forwards false without the start guard. Both branches must
preserve the request value. Discovery must find one upstream server.
A reply reports what that server accepted. Check physical feedback separately.
If a sent request times out, reconcile externally before restarting.
The server locks forwarding and never retries an uncertain call.
Serving this route requires `--allow-driver`.

A Trigger can respond with a snapshot or use `on request call cancel respond result`
or the equivalent reset binding where the session supports it.

The JointState handler updates the named joints and publishes event outputs.
A timeout after the first valid sample raises the declared error once per
lapse. Its duration must match the freshness limit. A String fault handler
classifies the raw driver text, inhibits starts and publishes errors. Bool,
Int32 and Float64 inputs can update named fields for threshold rules.
Use `on_receive` for event-driven outputs or a frequency for periodic ones.

### Sample-driven joint publication

In a JointState subscription, use `on receive publish joints at 20hz`
with `publish sensor_msgs/JointState /bench/joints joints on_receive`.
The optional rate accepts 1–100 Hz. Every valid input updates the snapshot.
The first fresh sample is sent immediately. Subsequent outputs use the
first fresh sample arriving at or after each monotonic deadline. Missed
slots are skipped. The rate is an average cadence, not a minimum gap
between messages. An idle input produces no messages. The source timestamp,
freshness check and timeout policy still apply.

Omit `at 20hz` to forward every fresh sample. For consumers that require
a periodic heartbeat even between samples, keep the periodic server output.

## Direct C library

[handle.hard](../examples/interface/handle.hard) and [handle.c](../examples/interface/handle.c)
show a memory-only device. The server connects once. Both native and power
permissions are required. The true branch calls `motor.power_on`, bound to
`sdk_enable`. Feedback mode 8 means ready and 4 means off. The false
branch calls `sdk_disable`. The session owns cancellation and disconnect.

```hard
subscribe std_msgs/Empty /bench/read {
    on receive call motor.position
    on receive publish joints
}
publish sensor_msgs/JointState /bench/joints joints on_receive
```

This read requests a fresh supervised sample. The binding selects channel 7,
converts degrees to radians and emits a JointState only when ready.
Periodic supervision continues between requests. A topic cannot invoke power
or motion through this handler.

All functions return int32_t with zero for success. Use one ABI family per library.

| Binding | Arguments |
| --- | --- |
| c.open | void **out |
| c.method | void *handle |
| c.callback | void *handle, uint32_t id, void (*callback)(void *, double), void *context |
| c.handle_status | void *handle, uint32_t id, struct status *out |
| c.command | void |
| c.channel | uint32_t id, double *out |
| c.status | uint32_t id, int32_t *mode, uint32_t *age_ms |

The status struct contains int32_t mode followed by uint32_t age_ms.
Open must return a non-null handle. Close releases it. Invoke the callback
once synchronously unless the binding declares a deadline. Check the vendor
header and lifetime contract before loading a trusted library. Symbol lookup
cannot verify signatures. Arbitrary C++ objects need a wrapper.
See [sdk.hard](../examples/interface/sdk.hard) for the handle-free family.

## Reproduce the checks

From the repository root on Linux with a C compiler, run the parser and
memory SDK tests. For the last two commands, source the ROS 2 environment
described in [bindings](bindings.md) and use a Python interpreter with rclpy.

```sh
cargo test --locked --test interface
cargo build --locked --features ros2
HARD_BIN="$PWD/target/debug/hard" python3 tests/interface_ros.py
```

The loopback test uses randomized names, a simulated upstream service
and two temporary libraries. It exercises acceptance, rejection, lost
acknowledgement, input expiry and power feedback without hardware.

## Watch a start request in 0.2.5

Set `requires runtime 0.2.5`. Insert these lines immediately after
`require no_fault` in the start procedure and use `inhibit start` on the
joint timeout.

```hard
on duplicate reject
after acceptance require joints within 2500ms
after acceptance require control_msgs/JointTrajectoryControllerState /arm/controller_state
```

The controller line is optional and requires declared controller axes.
The service returns the vendor reply. The asynchronous watch accepts only
fresh, post-acknowledgement timestamps on the same ROS clock. Controller
names must match the declared set and all feedback positions must be finite.
The deadline uses elapsed time. The timer checks at half the configured
freshness interval, so reporting can lag the deadline by a timer cycle
plus scheduling delay.

A repeated start reports START_PENDING or ALREADY_STARTED. FEEDBACK_ACTIVE
means the required streams were observed. Torque, controller ownership
and motion permission remain separate checks. A missed deadline raises
STARTUP_TIMEOUT. Losing controller samples while joints continue raises
CONTROLLER_NOT_READY. These faults latch the start gate. A stop can still
be forwarded. An unknown vendor reply locks both directions. No request
is automatically replayed. Reconcile the device before restarting a server.
The latch and the last 16 diagnostic entries are process-local.

## Monitor a ROS graph

[monitor.hard](../examples/interface/monitor.hard) shows reliable JointState
input, a scalar Temperature field and diagnostic_msgs/DiagnosticArray.
Choose reliable or best_effort and a depth from 1 to 100. Keep the offered
and requested DDS reliability compatible. The input field syntax accepts
top-level booleans, floats and integers up to 32 bits from installed
sensor_msgs, geometry_msgs and std_msgs types. The server validates these
fields with ROS introspection at startup. Field freshness uses receipt time.

The diagnostics_hz parameter accepts integers from 1 to the declared
diagnostics rate. Thresholds and motion limits stay fixed. The bounded
FollowJointTrajectory server publishes final measured feedback when a
successful sample is available. It supports one joint and one point.

Run the integration test with ROS Jazzy and robot_state_publisher installed
under /opt/ros/jazzy. The test remaps TF and JointState into a random
namespace and checks the wrist rotation against the example URDF.

```sh
HARD_MONITOR_ROUNDS=1000 python3 tests/monitor_ros.py
```

## Asynchronous SDK sample

```hard
bind position sdk_angle c.callback 7 deg within 50ms
```

The callback signature is unchanged. Echo the opaque context unchanged
exactly once. Never dereference it. The worker allows one outstanding read
and discards replies for expired tokens. The deadline ranges from 1 to
1000 ms and must be shorter than the freshness limit. A deadline cannot
interrupt a blocked C function. The SDK must join all callback threads
before close returns so no thread runs in an unloaded library.
