# HARD

[Declare capabilities and select a transport](docs/capabilities.md) · [Working examples](examples/capabilities)

[Manage a C++ SDK connection](docs/connection.md) · [Memory example](examples/cpp/lifetime/session.hard)

[Inspect a robot SDK and verify a read-only draft](docs/sdk.md) · [Assistant skill](skills/hard-sdk/SKILL.md)

[Compose profiles from local files](docs/profiles.md) · [ROS 2 security and console authority](docs/security.md) · [Joint round trips](docs/offline.md#sequential-joint-round-trips-runtime-030)

[Simulate joint trajectories and generate C++ adapters](docs/offline.md)

[Trace a ROS 2 request to a driver or C library](docs/interfaces.md) · [Runnable examples](examples/interface)

[Compile a URDF and declare supervised faults](docs/runtime-0.2.md)

[Draft a binding and replay it offline](docs/runtime-0.1.md) · [Lift and LiDAR examples](examples/channels)
[Serve a ROS 2 interface](docs/server.md) · [Lifecycle bindings](docs/lifecycle.md) · [In-memory device](examples/lifecycle/arm.hard)


[![CI](https://github.com/codevilot/hard/actions/workflows/ci.yml/badge.svg)](https://github.com/codevilot/hard/actions/workflows/ci.yml)
[Examples](examples/README.md) · [Specification](docs/spec.md) · [Changelog](CHANGELOG.md) · [BSD-3-Clause](LICENSE)

**Hardware Abstraction Runtime Definition** is a declarative language and Rust runtime for reading device state and issuing bounded joint commands. A `.hard` file describes one device, its data source, joint order and optional motion limits.

The `hard-runtime` package provides the `hard` CLI and Rust library. Version 0.3.0 supports recorded data, [TCP and UDP observations](docs/bindings.md#transport-blocks), trusted native providers, [C buffers and ROS 2](docs/bindings.md). See [inspection and provider setup](docs/session-v2.md) and [supervised sessions](docs/session.md) before integrating hardware.

For ROS 2 subscriptions, motor monitoring and trajectory actions, build the [integrated Linux transport](docs/bindings.md#built-in-ros-2-transport) and see the [typed device example](examples/ros2/ros2.hard).

Read the [native event sequence](docs/lifecycle.md#read-an-event-from-top-to-bottom) or follow [a start request](examples/ros2/driver.hard) through an existing ROS driver.

[Connect a channel SDK and compose devices](docs/telemetry.md) with named fields, freshness checks and conditional events.

[Preview an outbound ROS request](docs/control.md) and test supervised execution on loopback.

## Serve a device

A [server block](examples/server/arm.hard) exposes typed services, periodic
joint and state topics, error events and a bounded trajectory action.
Use the [isolated ROS test](docs/server.md) to try a real client against a
simulated shared library. Existing SetBool drivers can keep their own
control loops behind a distinct upstream endpoint.

## Read a recorded sample

From the repository root, use a current stable Rust toolchain with Cargo.

```sh
cargo build --locked
target/debug/hard check examples/quickstart/arm.hard
target/debug/hard observe examples/quickstart/arm.hard < examples/quickstart/frame.json
```

The [definition](examples/quickstart/arm.hard) sets the output order.

```text
hard 0.0.1

device bench_arm {
    observe stdin
    joints axis_ 1..2
    joint wrist
}
```

The [input](examples/quickstart/frame.json) lists the wrist first. HARD matches each angle by name and emits the wrist last.

```json
{"device":"bench_arm","names":["axis_1","axis_2","wrist"],"positions":[0.25,-0.5,0.125],"unit":"rad"}
```

## Read the same sample from a shared library

The [native definition](examples/native/native.hard) changes one line to `observe native.v1 libbench.so`. Compile the [synthetic provider](examples/native/bench.c) with a C11 compiler and run it with explicit permission.

```sh
cc -std=c11 -shared -fPIC -Iinclude examples/native/bench.c -o examples/native/libbench.so
target/debug/hard observe examples/native/native.hard --allow-native
```

**Only load libraries you trust.** Native code runs in a supervised child process with your permissions. A vendor SDK outside the supported C buffer and channel signatures needs a provider implementing [hard.h](include/hard.h). Read the [trust model](SECURITY.md) before integrating a device.

## Try a simulated position command

Use the same synthetic library built above. The [motion definition](examples/native/motion.hard) grants one writable joint. This example requests a wrist target of 0.15 radians over 1000 milliseconds.

```sh
target/debug/hard check examples/native/motion.hard
target/debug/hard move examples/native/motion.hard wrist 0.15 1000 --allow-native --execute
```

The bench simulates cubic interpolation in memory, starting at 0.125 radians. It advances virtual time and resets on process exit. Expect positions of `[0.25,-0.5,0.15]`. No hardware driver ships with HARD.

The build commands above target Linux. On macOS, use `cc -std=c11 -dynamiclib -Iinclude examples/native/bench.c -o examples/native/libbench.dylib`. On Windows with MinGW, use `gcc -std=c11 -shared -Iinclude examples/native/bench.c -o examples/native/libbench.dll`. Change the library filename in the example definitions to match.

## Integrate

- Use `hard check FILE` for a JSON description without loading a provider.
- Embed `hard::parse` in a Rust application to inspect device files. Run `cargo doc --no-deps --open` for the API.
- Run `hard observe FILE` as a supervised process to collect a sample. Send one JSON object followed by EOF for stdin providers.

The CLI exits after each request. A failed or timed-out motion may already have started. Never retry automatically. See the [motion contract](docs/spec.md#position-commands) before writing an adapter.

[Format and ABI specification](docs/spec.md) · [Development and tests](CONTRIBUTING.md) · [Security](SECURITY.md)

## License

HARD is distributed under the [BSD 3-Clause License](LICENSE). Third-party providers and SDKs retain their own licenses.

### Plan a trajectory offline

A capability can declare a complete position trajectory for one controller.
Use `groups left_arm right_arm` inside another capability to combine previously
declared, disjoint observation groups. Composite groups inherit planning routes
only. They never inherit execution permissions.

```hard
hard 0.0.1
device bench {
    observe stdin
    joint wrist
    capability arm {
        members wrist
        observe joint_positions
        plan joint_trajectory {
            via ros2
            controller /bench/arm
            interface position
            mode action
            partial false
        }
    }
}
```

Save as `bench.hard` and run the following command.

```sh
echo '{"joint_names":["wrist"],"points":[{"time_ms":500,"positions":[0.01]}]}' | hard plan bench.hard arm
```

The planner requires every group member exactly once and strictly increasing
timestamps. It preserves the supplied units and timestamps and reorders each
point by joint name. It does no bounds checking, collision checking, dispatch
or synchronisation. There is no execute flag. A live `command joint_trajectory`
block requires `partial true` and a matching existing control or supervised
session route. The underlying single-joint restrictions still apply.
