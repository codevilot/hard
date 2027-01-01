# HARD 0.0.1 supervised sessions

The [lifecycle extension](lifecycle.md) in CLI 0.0.2 adds explicit native hooks. The following table describes definitions without hooks.

A session keeps a trusted provider open across commands, samples readiness while idle,
and latches faults. It does not own the robot's physical power switch. Use the device
manager to establish ownership and enable hardware. Do not infer permission to
move from a running process, a connected transport or the absence of a fault.

## Definition

A supervised device with a motion
rule must declare exactly one `lifecycle supervised MAX_AGE_MS` line. The age is
an integer from 25 through 150. A read-only device must omit this line. Both
native.v1 and ros2.joint_state support sessions with a compatible backend.

```text
hard 0.0.1
device bench {
    observe native.v1 bench.so
    joint elbow
    lifecycle supervised 150
    startup_ms 2500
    motion elbow -1 1 0.01 0.01
}
```

Run `hard session bench.hard --allow-native` with a trusted backend. Add
`--execute` at startup only when authorized to send motion. A one-shot
`hard move` cannot dispatch a supervised definition.

## Protocol

Write one newline-terminated command at a time, up to 4096 bytes including
the newline. Wait for the command's JSON response before sending another.
A fault may also arrive unsolicited with event `fault`. EOF terminates the
session. A lost session means hardware state is unknown.

| Command | Effect |
| --- | --- |
| connect | Begin monitoring. A fresh connection may still report power, servo, torque or ownership not ready. |
| power-on | Check the current signal. Enter READY only on OK with valid measured position. Never enable a motor. |
| status | Report current state, signal, position when valid, and latched error and component if any. |
| move JOINT TARGET_RAD DURATION_MS | Require READY, execution permission, fresh feedback and valid limits. Verify position after dispatch. The ROS backend accepts 2000 ms. |
| power-off | Revoke session readiness. Hardware power stays under the device manager. |
| reset | After recovery, clear a resettable session fault and return to DISCONNECTED. Does not reset hardware or grant permission. |
| disconnect | End the worker. Do not assume the physical device powered off or released external claims. |

A controller ownership loss can produce the following event.

```json
{"device":"bench","event":"fault","state":"FAULT","error":"CONTROL_NOT_OWNED","component":null,"signal":"CONTROL_NOT_OWNED","position":null}
```

A nonzero signal while READY blocks further commands. Restored telemetry does
not clear a latched failure. Resolve the cause, issue reset, connect and
power-on. A failed move may have partially executed. Never retry automatically.

## Backend contract

Implement [setup, poll and move](../include/hard.h) with the v2 signatures alongside the v1 read function. See [provider setup](session-v2.md) for startup deadlines and ROS supervision. Report the measured motion joint in radians and an optional numeric
component ID. Return the first applicable blocking condition. Return OK only
when all platform-specific checks pass, including ownership when required.
Unknown signal codes block readiness.

| Code | Signal | Code | Signal |
| --- | --- | --- | --- |
| 0 | OK | 8 | BUSY |
| 1 | TORQUE_UNCONFIRMED | 9 | EMERGENCY_STOP |
| 2 | CONTROLLER_NOT_READY | 10 | POWER_OFF |
| 3 | STALE_STATE | 11 | SERVO_OFF |
| 4 | COMMUNICATION_LOST | 12 | CONTROL_NOT_OWNED |
| 5 | HARDWARE_FAULT | 13 | NOT_READY |
| 6 | INVALID_STATE | 14 | MOTION_UNCONFIRMED |
| 7 | CONTROL_CONFLICT | 15 | RELEASE_UNCONFIRMED |

A servo controller can check power, per-axis readiness, stop inputs and
freshness. A controller with exclusive ownership also needs to check the
active controller set and claimed command interfaces. A register-based bus
can consume status broadcasts without blocking the control loop on a service
call. Never convert an unknown torque bit into an enabled motor.

The worker polls about every 10 ms when idle. The provider must check timestamps
and reject stale or incomplete feedback. During synchronous dispatch the provider
must continue its own monitoring, compare expected position, and handle loss
of readiness, including cancellation and device-specific stopping behavior.
An eight-second supervisor timeout bounds silence from the worker. It does not
guarantee physical stopping. The protocol is sequential and is not an emergency
stop channel. Keep independent hardware protection and a watchdog.
