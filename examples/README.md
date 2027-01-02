# Try HARD without a robot

[Try inverse kinematics, Cartesian paths and whole-body coordination](kinematics/)

Run the commands from the repository root with a stable Rust toolchain. The first example uses a recorded frame and requires no network connection or vendor SDK at runtime.

```sh
cargo build --locked
target/debug/hard observe examples/quickstart/arm.hard < examples/quickstart/frame.json
```

The frame lists the wrist first. The definition places it last. The result is in radians.

```json
{"device":"bench_arm","names":["axis_1","axis_2","wrist"],"positions":[0.25,-0.5,0.125],"unit":"rad"}
```

| Example | What to try | Requirements |
| --- | --- | --- |
| [Channel SDK](telemetry/encoder.hard) | Read two channels in ID order | C compiler and Linux |
| [SDK feedback](telemetry/switch.hard) | Verify a simulated power cycle without HARD exports | [Channel guide](../docs/telemetry.md) |
| [ROS composition](telemetry/display.hard) | Join fields, transform angles and emit threshold events | ROS 2 Jazzy |
| [Recorded sample](quickstart/arm.hard) | Reorder joints in the definition and observe the same frame | Default build |
| [Native read](native/native.hard) | Compare the C provider with the recorded sample | [C11 build instructions](../README.md#read-the-same-sample-from-a-shared-library) |
| [Synthetic motion](native/motion.hard) | Check the bounds of a simulated wrist | The bundled bench provider only |
| [TCP](tcp/tcp.hard) | Read one JSON line over loopback | Network feature |
| [UDP](udp/udp.hard) | Read one JSON datagram over loopback | Network feature |
| [ROS 2](ros2/ros2.hard) | Inspect topics, motor IDs, limits and cancellation policy | Default build for validation |

## Exercise both network examples

```sh
cargo test --locked --features network --test network
```

The test replaces the example port with a temporary loopback port, checks that network access requires permission, and sends a frame with the joints reversed. See the [wire format](../docs/bindings.md#transport-blocks) before connecting a device.

## Validate ROS 2 bindings offline

```sh
target/debug/hard check examples/ros2/ros2.hard
```

This parses the declaration without contacting a robot. See the [ROS 2 build requirements](../docs/bindings.md#built-in-ros-2-transport) before trying a live integration.
