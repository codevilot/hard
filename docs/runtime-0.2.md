# Model compilation and supervised fault policies

The language header remains `hard 0.0.1`. Use `requires runtime 0.2.0` when
shipping fault blocks. Existing joint lists and error labels still work.

## Resolve a model on the development machine

```sh
cargo build --locked --features urdf
export PATH="$PWD/target/debug:$PATH"
hard compile examples/model/arm.hard.in > arm.hard
hard check arm.hard
hard compile examples/model/encoder.hard.in > encoder.hard
hard simulate encoder.hard examples/telemetry/encoder.jsonl
```

The [example arm](../examples/model/arm.hard.in) resolves to elbow followed
by wrist. The runtime consumes that ordinary .hard file without an XML dependency.
The target still needs any selected transport and trusted SDK. Review the output
with `hard diff` when changing the model.

```hard
model urdf "arm.urdf"
group arm chain base to follower
observe groups arm
```

- The quoted local filename is relative to the template. Pass
  `--urdf PATH` to choose an externally maintained model. Supply expanded XML.
  The compiler never expands xacro or fetches meshes. It checks the link tree
  and selected joints, not dynamics, calibration or collision geometry.
- Chain selection walks from ancestor to descendant. List several group names
  in observation order. Alternatively `group hand match "finger*"` uses a
  literal prefix in document order. `joints from model` uses all independent
  angular joints in document order. Fixed, mimic, prismatic, floating and planar
  joints are skipped. Only rotational joints fit the radian observation format.
  Empty groups, duplicate selections and unknown links fail compilation.
- Explicit joints are checked against the model too. For a declared motion
  target, the compiler checks maximum velocity and revolute position bounds.
  It does not grant authority or infer a motion target. A passive revolute joint
  can still appear in observations.
- Positional SDK mappings require explicit order. For a channel SDK, see
  [encoder.hard.in](../examples/model/encoder.hard.in). Each
  `map joint wrist to sdk 42` contributes a name and numeric channel ID in the
  same order. Verify IDs independently against the SDK documentation.

## Read a fault from source to recovery

See the [complete ROS definition](../examples/ros2/faults.hard).
The following predicates compile to the existing supervised ROS signals.

| Name | Source | Condition | Signal |
| --- | --- | --- | --- |
| MOTOR_OVERHEATED | motor.dxl_hw_state | when bit 2 | 20 |
| MOTOR_OVERLOADED | motor.dxl_hw_state | when bit 5 | 21 |
| TORQUE_UNCONFIRMED | motor.torque_state | when false | 1 |
| STALE_STATE | joint_states | timeout 150ms | 3 |

Bit numbering starts at zero. These are fixed bindings to the transport's
decoded motor and controller feedback. The backend retains its checks even
when the declarations are omitted. Names and predicates cannot be reassigned
to another signal. The stale timeout can tighten the shared supervision age
for controller state, motor feedback and authority. It must be 25–150 ms and
no longer than the lifecycle maximum. The supervised session uses controller
state for joint freshness. A separate observation server uses JointState.

```hard
fault MOTOR_OVERHEATED {
    source motor.dxl_hw_state
    when bit 2
    severity critical
    on enter cancel
    recovery manual
}
```

Each block requires an action. `inhibit motion` blocks new motion.
`on enter cancel` declares cancellation of an active goal. All definitions
with these blocks require the session-wide `on fault cancel` fallback,
including during a torque loss. Cancellation is a request. Treat an
unconfirmed stop as unresolved. Critical severity requires cancellation
and manual recovery. Manual recovery locks reset in the current session.
Clearing the input does not release this lock. Independent reconciliation,
ownership and hardware checks are still required. The lock is process-local.
No startup, power service or emergency-stop mechanism is created.

```sh
hard capabilities examples/ros2/faults.hard
hard simulate examples/ros2/faults.hard examples/ros2/feedback.jsonl
```

The second synthetic sample matches all four predicates. Replay evaluates
one motor sample per line without retaining session state or dispatching
commands. An empty match list cannot establish readiness.

For a full loopback test use an isolated Linux ROS 2 Jazzy environment with
control_msgs and dynamixel_interfaces, build with `--features ros2` and run
`timeout 30 /usr/bin/python3 tests/ros_faults.py`. The fixture creates local
action servers and synthetic ownership grants. Never run it on a robot network.
