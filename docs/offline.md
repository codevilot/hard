# Test a robot integration without a robot

The examples use HARD 0.2.6. Build the CLI with `cargo build --locked`.
Run commands from the repository root. Use a separate ROS domain for
simulation. No example needs device files.

## Multi-axis trajectory server

The [two-axis profile](../examples/simulation/arm.hard) declares one
FollowJointTrajectory server. Each sim_axis line defines a name, initial
angle, lower and upper bounds in radians, and a speed ceiling in rad/s.

```hard
server ros2 {
    action_server control_msgs/FollowJointTrajectory /hard_sim/arm/follow_joint_trajectory simulate
    sim_axis elbow 0 -1.5 1.5 1
    sim_axis wrist 0 -2 2 2
}
```

With ROS Jazzy and control_msgs sourced, run the integration test or launch
the example for your own local action client.

```sh
/usr/bin/python3 tests/trajectory_ros.py
ROS_DOMAIN_ID=189 target/debug/hard serve examples/simulation/arm.hard --simulate
```

The endpoint must start with /hard_sim/. The parser requires an inert stdin
source, exactly one limit per joint and no other endpoints, motion permission
or control routes. The simulator keeps joint positions in memory. It only
accepts a complete permutation of the joint names and 1 to 256 position
points. Times must increase by at least 20 ms and end within 60 seconds.
Each segment uses cubic smoothstep, so the speed check includes the 1.5
peak factor. Unsupported derivatives, tolerances and scheduled starts are
rejected. Concurrent goals are rejected. Cancellation retains the last
simulated position. Feedback reflects ideal interpolation without physics,
mechanical compliance or sensor delay. The physical server keeps its original
single-point limits.

## Generate a C wrapper from a reviewed C++ mapping

Read the [header](../examples/cpp/bench.hpp) alongside the
[declaration](../examples/cpp/arm.hard). The method names and nested fields
are explicit. For example, `cpp position wrist.degrees` reads the angle from
the same snapshot as `health.mode` and `health.age`. HARD writes C++ source
to standard output. The generator never opens a library or runs a compiler.

```sh
target/debug/hard bridge-cpp examples/cpp/arm.hard > adapter.cpp
cargo test --locked --test bridge
/usr/bin/python3 tests/interface_ros.py
```

The Linux tests build a separate vendor library, compile the generated
adapter and load it in an isolated worker. The ROS test exercises the full
service and read topic. The exception fixture verifies that a thrown enable
call becomes SDK_EXCEPTION (-1000).

The supported C++17 contract uses a default-constructible class, a nonthrowing
destructor, three no-argument methods returning int32_t and a read method
taking the channel. It returns an object with double position, int32_t mode
and uint32_t age in milliseconds. The compiler checks field types and call
expressions. The SDK must match the compiler ABI. Review units, ownership,
mode codes and side effects against the vendor documentation. SDKs with
different construction, streaming or threading contracts need custom code.
A binary alone cannot establish these contracts. Compile only trusted headers.

## Disconnect a network

With Docker and cached python:3.12-alpine and ubuntu:24.04 images, run
`bash tests/network_partition.sh`. It creates a private internal bridge,
disconnects the TCP publisher, checks for a failed read with empty stdout
and reconnects before an explicit new request. No host ports are published.
This checks a virtual link outage independently of the ROS discovery test.

To repeat the ROS monitor checks, see [interfaces](interfaces.md).
