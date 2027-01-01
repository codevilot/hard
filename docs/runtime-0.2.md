# Model compilation and supervised fault policies

The language header remains `hard 0.0.1`. Use `requires runtime 0.2.3` when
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
The following built-in predicates compile to the existing supervised ROS signals.

| Name | Source | Condition | Signal |
| --- | --- | --- | --- |
| MOTOR_OVERHEATED | motor.dxl_hw_state | when bit 2 | 20 |
| MOTOR_OVERLOADED | motor.dxl_hw_state | when bit 5 | 21 |
| TORQUE_UNCONFIRMED | motor.torque_state | when false | 1 |
| COMMUNICATION_LOST | motor.comm_state | when != 0 | 4 |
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

The second synthetic sample matches the four original predicates. The third requires operator approval. Replay evaluates
one motor sample per line without retaining session state or dispatching
commands. An empty match list cannot establish readiness.

For a full loopback test use an isolated Linux ROS 2 Jazzy environment with
control_msgs and dynamixel_interfaces, build with `--features ros2` and run
`timeout 30 /usr/bin/python3 tests/ros_faults.py`. The fixture creates local
action servers and synthetic ownership grants. Never run it on a robot network.

## 0.2.1 · Joint contracts

```hard
expect joints axis 1..2
controller joints axis 1..2
```

Use the first line to verify the complete expanded observation list in
order. Use the second to pin the axes of the supervised trajectory controller.
Repeat lines for multiple ranges, or write `expect members shoulder wrist`
and `controller members shoulder wrist` for individual names. The compiler
checks a model against the same contract as the runtime. Order matters for the
observation contract. Controller feedback is matched by name, so message order
may vary. Duplicates, unexpected names or missing members yield invalid state.

When the number of axes equals the number of observed joints, all belong to
the controller by default. If you observe a larger set, declare the subset
before starting a session. Older definitions may still parse for inspection.
These checks cover the named controller, not other controllers or physical
serial numbers. Rebuild the integrated ROS transport from the same source
as the CLI. Stale prebuilt ROS objects lack the required configuration ABI.

## 0.2.2 · Add register diagnostics

```hard
fault VENDOR_FLAG {
    signal 107
    source motor.dxl_hw_state
    when all 0x24
    on enter cancel
    recovery manual
}
```

Use a unique name and signal from 100 through 999. Up to 32 fault blocks
are supported per device, including built-ins. For the unsigned byte register,
`bit 2` tests one zero-based index (0–7), `any 0x24` tests either selected
bit, `all 0x24` requires both, and `== 36` requires an exact match. Masks and
exact values accept 1–255 in decimal or hexadecimal. In this example, decimal
36 also preserves signals 20 and 21. Replay and the live transport use the
same predicates. The runtime precomputes the 256 byte cases at configuration
time. No arbitrary expressions or SDK calls are evaluated. Custom rules
add diagnostics to the existing nonzero-register interlock.

## 0.2.3 · Acknowledged recovery

```hard
fault COMMUNICATION_LOST {
    source motor.comm_state
    when != 0
    inhibit motion
    recovery {
        require fresh_feedback
        require controller_ready
        require operator_approval
    }
}
```

The session enters FAULT on communication loss. Feedback freshness and
controller readiness are baseline reset conditions even if omitted. After
all blockers clear, read the session's `reset_ticket` using `status`.
The independent supervisor must verify operator approval and include exactly
one `reset_approval` key containing the decimal ticket in the values of its
fresh GRANTED DiagnosticStatus. Keep the existing controller name and session
hardware_id. The grant timestamp must follow ticket issuance. A later
unhealthy sample invalidates the ticket. A separate reset request returns
the ROS session to DISCONNECTED. Reconnect and arm explicitly. No motion is
replayed. A manual reconciliation lock always takes precedence.

The ticket correlates a request in one live process. It is neither a credential
nor persistent storage. The deployment must authenticate and isolate its
supervisor, verify operator identity, and retain unresolved interlocks across
process restarts. The CLI does not provide that service. Replay reports the
approval requirement without issuing a grant.
