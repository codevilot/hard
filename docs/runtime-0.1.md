# Runtime 0.1.0

Keep the language header `hard 0.0.1`. Add `requires runtime 0.1.0` before
`device` to reject older runtimes. The minimum uses three unsigned decimal
components. It does not pin a binary or check SDK compatibility.

## From SDK evidence to a reviewable file

Build with `cargo build --locked` and add target/debug to PATH. From the repository root run

```sh
hard generate examples/telemetry/evidence.json > encoder.hard
hard check encoder.hard
hard capabilities encoder.hard
hard simulate encoder.hard examples/telemetry/encoder.jsonl
hard diff encoder.hard examples/telemetry/encoder.hard
```

A human or an external model can fill out [the evidence record](../examples/telemetry/evidence.json).
Ask for a citation, library basename, exact exported symbol, channel IDs in
joint order and angular units. If any are unknown, stop for review.
The compiler accepts only C linkage with int32_t(uint32_t,double*), zero on
success, one angle per call, degrees or radians. A citation is a review aid.
HARD cannot validate its truth, C signatures or hidden side effects.
Generation never adds lifecycle or motion commands. Do not load an untrusted library.

Each line of the encoder fixture lists [channel ID, status, angle] triples.
The example yields wrist = π/2 and elbow = −π/12 radians despite reversed input.
Missing IDs and nonzero status stop replay at the failing line. Other joint
sources replay normalized names and positions in radians. This exercises data
mapping only. Native calls, ROS timing, stale data and actuator behavior require
separate tests. Compare the draft with a reviewed file before deployment.

## Physical observations

```sh
hard observe examples/channels/lift.hard < examples/channels/lift.json
hard simulate examples/channels/lift.hard examples/channels/lift.json
```

Declare `channel NAME UNIT COUNT frame FRAME` for JSON observations over
stdin or network. A record has stamp_ns and an exact map of channels with
unit, frame and values. Stamp is metadata. Replay does not enforce freshness.
Use 1–65536 values per channel and up to 64 channels. Supported conversions
are m/mm, rad/deg and ratio/percent. Other units must match exactly
(m/s, rad/s, N, Nm, A, V, degC, Pa). No coordinate transforms are implied.

[LaserScan](../examples/channels/scan.hard) uses a ROS server with a single
ranges channel in metres. Match the sensor frame and ray count. Invalid rays
become null in live snapshots. Expired samples disappear. Offline numeric
channel fixtures require finite numbers and cannot replay null rays.

## Compose and recover

The [display](../examples/telemetry/display.hard) combines an encoder topic
and a scalar subscription. Each expires independently. Inputs need not be
synchronized. After a high threshold rule, `recover HIGH_ANGLE below 80`
keeps the event active at 80 and clears it below 80. The recovery threshold
must be strictly lower than the trigger. Recovery never clears a latched
start inhibit or issues a command.

Declare `state HOT when HIGH_ANGLE` after the rule. The first declared active
state wins. Otherwise derived_state is NORMAL. Missing or expired fields yield
UNKNOWN. This label is independent of lifecycle state and control permission.

## Migrate control definitions

Inspect [control grants and explicit members](control.md). Diff reports
top-level changes and added or removed outbound action targets. Review all
other changes too. Capabilities describe declarations. Readiness remains
unknown and physical verification remains unverified until checked separately.
