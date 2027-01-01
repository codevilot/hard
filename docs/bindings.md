# HARD 0.0.1 bindings

All native sources require
`--allow-native`, run in the supervised worker and resolve libraries next to
the canonical definition file. Use only a trusted definition and binaries.
`check` validates syntax without loading code.

## Ordered C buffer

```text
hard 0.0.1
device encoder {
    observe c.f64 vendor.so read_positions
    units rad
    order 0 1
    joints axis 1..2
}
```

The shared library name is an identifier followed by .so. The third argument
is an exported C identifier with exactly this signature.

```c
int32_t read_positions(double *out_radians, uint32_t count);
```

Return zero on success. Fill every element in declaration order, synchronously,
without retaining the pointer. The worker rejects missing or non-finite values.
This source is read-only. No HARD exports are required. Symbol lookup cannot
check the calling convention, types, bounds or side effects. Never guess a
vendor signature or bind C++ member functions directly.

## Built-in ROS 2 transport

The default build validates definitions on all supported platforms. Executing a ROS definition requires a Linux build with the `ros2` feature. Source the ROS 2 Jazzy environment and a trusted overlay providing `dynamixel_interfaces` before building. A C++17 compiler, rclcpp, rclcpp_action, diagnostic_msgs, sensor_msgs and control_msgs development packages are required.

```sh
cargo build --locked --release --features ros2
target/release/hard inspect examples/ros2/ros2.hard
```

The build links the transport into the executable. The ROS worker resolves its entry points from that executable. Keep ROS shared libraries, message type support and the selected DDS implementation available at runtime. For cross compilation, build `ros2/compile.sh OUTPUT.o` on the target and set `HARD_ROS_OBJECT` to that trusted object. Supply target library prefixes via `AMENT_PREFIX_PATH` and a compatible linker.

The [example](../examples/ros2/ros2.hard) shows the supported typed bindings. Paths are absolute and contain identifier components. A read-only definition needs just a subscription and joint selection. Motion additionally requires the [supervision settings](session-v2.md), a motion limit, an action and a motor monitor.

- `subscribe sensor_msgs/JointState TOPIC` selects the joint sample source.
- `action control_msgs/FollowJointTrajectory PATH AXES` names the action ending in `/follow_joint_trajectory`. Its parent identifies the controller for authority checks and the controller_state subscription. AXES is the expected feedback count (1–255). Only two-second trajectories are accepted.
- `monitor dynamixel_interfaces/DynamixelState TOPIC IDS...` selects the exact motor state topic. IDs are unique integers from 1 through 252 or inclusive ranges. Both optional IDs must be present together or absent together.
- `on fault cancel` is required for typed ROS motion. The transport cancels its own goal on lost readiness and checks for a canceled result and stationary feedback. Unconfirmed outcomes require external reconciliation. Cancellation is not an emergency stop.

The compact spellings `observe ros2.joint_state TOPIC`, `trajectory CONTROLLER AXES` and `dynamixel BUS IDS...` use the same transport with conventional action and dxl_state suffixes. Fault cancellation always applies. The type names above are a fixed set. Arbitrary ROS types and services are unsupported.

## Transport blocks

Use one transport per device. Keep joint selection, motion limits, lifecycle and fault policy at device scope. Existing flat bindings still work. Mixing flat and scoped bindings is rejected.

- `transport ros2` groups the subscription, action, motor monitor, optional pair, fault topic and supervisor. See [ros2.hard](../examples/ros2/ros2.hard).
- `transport native` accepts `observe native.v1 libarm.so` or a C buffer binding with its units and order. Native motion requires the HARD provider ABI.
- `transport stdin` accepts `observe stdin`.
- `transport tcp` connects to a server. `transport udp` binds a local address. Both supply read-only observations.

Build with `cargo build --locked --features network` to enable socket I/O. All builds can run `hard check` without opening sockets. Use `hard observe examples/tcp/tcp.hard --allow-network` or [udp.hard](../examples/udp/udp.hard) on a trusted network. Use a specific numeric IP and nonzero port. TCP reads a single line terminated by LF or EOF. UDP reads a single datagram from any sender. The maximum frame size is 64 KiB, with a two-second timeout. No authentication, encryption, discovery, retries or motion commands are provided.

Example UTF-8 JSON frame in radians

```json
{"names":["axis1","axis2"],"positions":[0.1,-0.2]}
```

Network inputs use the same joint selection and frame checks as stdin. A device using a vendor binary protocol requires a decoder before it can supply this format.
