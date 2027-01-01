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
exactly once synchronously on the caller thread. Retaining the callback
or context can cause memory corruption. Check the vendor header and lifetime
contract before loading any trusted library. Symbol lookup cannot verify
signatures. Arbitrary C++ objects and asynchronous callbacks need a wrapper.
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
