# Name a capability once and choose a transport

Start with the data that the caller needs. Declare the actual provider and
the wire interface alongside it. The same `arm.joint_positions` name works
in the [native socket server](../examples/capabilities/socket.hard),
[TCP receiver](../examples/capabilities/receiver.hard) and
[ROS 2 publisher](../examples/capabilities/ros2.hard).

```hard
hard 0.0.1
requires runtime 0.3.0

device encoder {
    capability arm {
        observe joint_positions
    }

    observe c.channel encoder.so read_angle 42 7
    units deg
    joint wrist
    joint elbow

    server socket {
        listen tcp 127.0.0.1:17781
        publish arm.joint_positions
    }
}
```

The C example uses a documented zero-on-success channel function. The
runtime reads channels 42 and 7 and converts degrees to radians. No C++
adapter is involved. Replace the server block with the ROS 2 example to
publish a JointState topic and answer a status service. A ROS JointState
publication requires the full device order. The TCP server can publish a subset.

## Try the read-only fixture

Run from the repository root on Linux. Only load libraries you trust.

```sh
set -eu
cargo build --locked --features network
hard=target/debug/hard
work=$(mktemp -d)
cp examples/capabilities/*.hard "$work/"
cc -shared -fPIC examples/telemetry/encoder.c -o "$work/encoder.so"
"$hard" capabilities "$work/socket.hard"
"$hard" observe "$work/socket.hard" --capability arm --allow-native
"$hard" serve "$work/socket.hard" --allow-native --allow-network
```

In another terminal, from the same repository:

```sh
target/debug/hard observe examples/capabilities/receiver.hard --capability tool --allow-network
```

Expect the wrist alone at approximately 1.5708 rad. The server listens
on loopback and sends one newline-delimited JSON frame per connection.
Any local client can cause a sample. Each read uses a fresh isolated
worker. No command or remote listener is supported. A failing provider
stops the server. End the example with Ctrl+C.

| Declaration | Direction |
| --- | --- |
| observe c.channel, c.f64, c.f32 or native.v1 | Local library to HARD |
| transport tcp or transport udp | JSON socket to HARD |
| transport ros2 | ROS 2 subscription to HARD |
| server socket | Local read-only TCP publication |
| server ros2 | Declared ROS 2 topics, services or actions |
| control ros2 | Supervised outbound ROS 2 requests |

## Commands and lifecycle

A capability without members uses all device joints. Use `members J1 J2`
for explicit order or `members J1 through J7` for an inclusive span in
the original joint list. Inspect `hard capabilities FILE` to see which
members are commandable. Names select existing routes. They do not grant
permission, replace low-level commands or certify readiness.

```hard
capability arm {
    observe joint_positions
    command joint_trajectory
}

capability gripper {
    members wrist
    command open 0.005 2000ms
    command close 0 2000ms
}

on start {
    connect
    await ready
}
on fault {
    cancel
    inhibit motion
}
```

The [session fixture](../examples/capabilities/session.hard) uses one
memory-only wrist axis to demonstrate both a numeric target and two named
presets. Never copy the targets to a physical gripper. Supply measured
radian targets and durations for its own axis.

- Send `start` to a supervised session. It connects and checks feedback
  within the configured startup budget. Confirmed power-off leaves the
  session connected with POWER_OFF. No automatic power request is issued.
- In READY, `arm.joint_trajectory 0.002 2000` requests one bounded target
  on the existing motion joint. `gripper.open` and `gripper.close` use
  their declared targets. The ordinary execution, step, speed, freshness
  and reconciliation checks still apply.
- For a device with control ros2, use `hard control FILE arm.joint_trajectory JOINT TARGET_RAD`
  to preview the existing single-joint action route. An out-of-group joint
  is rejected. No multi-waypoint trajectory is synthesized.
- The fault block uses the existing cancellation path and prevents motion
  in FAULT. Cancellation depends on provider support and explicit authority.
  A failed cancellation requires reconciliation. This is not an emergency stop.

Run `python3 tests/capabilities.py` with the network build for the mock
session and local TCP round trip. Run `bash tests/telemetry.sh` in a sourced
ROS 2 Jazzy environment for the native publisher and ROS subscriber.
