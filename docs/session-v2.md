# HARD 0.0.1

## Read a supported SDK directly

Place this definition beside a trusted Linux SDK exporting
`int32_t angles(float *out, uint32_t count)` with zero indicating success.

```text
hard 0.0.1
device encoder {
    observe c.f32 sdk.so angles
    units deg
    order 1 0
    joint elbow
    joint shoulder
}
```

Run `hard inspect encoder.hard` to compare the ELF dynamic exports with
the required symbols without loading the library. Verify the architecture,
dependencies, function prototype, initialization requirements and side effects
against the SDK documentation before allowing native execution with
`hard observe encoder.hard --allow-native`. Symbol names cannot confirm types.
A mismatched call can corrupt memory.

Use `c.f64` for a double buffer. Each output slot selects one zero-based
native index. Here elbow reads index 1 and shoulder reads index 0. Supply
a complete permutation and either `deg` or `rad`. Output is in radians.
Both bindings are read-only. SDKs requiring handles, callbacks or C++ objects
need a compatible provider. See [fixture tests](../tests/supervision.rs).

## Configure a supervised provider

Use the [session protocol](session.md) and specify
`lifecycle supervised 150` (maximum age 25–150 ms) and
`startup_ms 2500` (250–5000 ms). ROS motion also requires distinct absolute
topics such as `fault_topic /error` and `supervisor /control/owner`.
The backend defines their message types and must check command authority.

Use the v1 ABI and read exports. Implement setup, poll and move from
[the header](../include/hard.h) using the v2 signatures. Supervised
definitions require these exports. Poll reports up to 64 faults including
component and raw values. Clients should consume asynchronous fault and
diagnostics events and distinguish current faults from latched faults.
Clear the underlying condition before requesting reset.

Send one command at a time. Arm and disarm control local permission.
A queued command cannot interrupt a pending move. Distinguish rejection
(30), unconfirmed acknowledgment (31), cancellation with stationary feedback
(32), unconfirmed stop (33) and failed preflight (34). If
`reconciliation_required` is true, inhibit further commands and reconcile
controller state externally. The session lock does not survive a process
restart. Never automatically retry an ambiguous motion. Provide independent
hardware stopping and access controls.
