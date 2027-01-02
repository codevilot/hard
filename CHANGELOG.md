# Changelog

## 0.3.0 (unreleased)

- Select named profiles and expand shared local declarations into a standalone definition.
- Test sequential joint round trips against isolated simulated controllers with URDF limits and per-joint feedback reports.
- Declare ROS 2 security modes, keystore paths and distinct session and issuer enclaves.
- Export an offline SROS2 policy for a supervised session and its console issuer.
- Require fresh, single-session console authorization and explicit DDS cleanup on disconnect.
- Keep the 0.0.1 document header and existing definitions compatible.

## 0.2.6

- Simulate bounded multi-axis, multi-point FollowJointTrajectory goals with feedback, cancellation and concurrent-goal rejection.
- Generate a C++17 adapter for a declared SDK class and nested telemetry fields. Compile and test it against a separate in-memory shared library.
- Test a TCP link outage and reconnection on an internal Docker network.
- Keep hardware commands outside the simulation path. See [offline integration](https://github.com/codevilot/hard/blob/v0.2.6/docs/offline.md) for supported contracts and limitations.

## 0.2.5

- Watch accepted starts for fresh joint and optional controller feedback. Reject duplicate starts and latch missing feedback until reconciliation.
- Configure JointState reliability and depth. Read numeric ROS message fields, publish diagnostic arrays and adjust the diagnostic rate within a declared ceiling.
- Add a bounded error history and final measured feedback to the single-point trajectory server.
- Support one-shot asynchronous C position callbacks with deadlines and opaque request tokens.
- Exercise ROS publisher restart, URDF transforms, parameter bounds and native thread teardown in loopback tests.

## 0.2.4

- Declare SetBool branches, named driver procedures, response messages and timeout locks.
- Trace subscriptions to field updates, joint publications and fault handling.
- Bind trusted C SDKs with opaque handles, synchronous position callbacks and structured feedback.
- Exercise both SDK families and a driver relay with memory-only fixtures and ROS 2 loopback tests.

## 0.2.3

- Check expanded joint order at compile time and exact controller membership on every supervised feedback sample.
- Add bit, mask and byte equality predicates for custom motor diagnostics. Retain mandatory hardware checks.
- Require a fresh, session-specific supervisor attestation for configured recovery after communication loss. Never automatically resume motion.

Rebuild the integrated ROS backend. Declare controller membership before starting a session that observes more joints than its controller manages.

[Syntax, migration and operator approval contract](https://github.com/codevilot/hard/blob/v0.2.3/docs/runtime-0.2.md)

Validated using simulated ROS endpoints. Physical hardware, operator authentication and persistent interlocks remain deployment responsibilities.

## 0.2.0

- Resolve URDF chains, prefix groups and explicit SDK channel maps on a development machine. The default runtime stays XML-free.
- Declare overheat, overload, torque and stale feedback policies. Replay fault samples offline and require manual reconciliation for critical signals.
- Retain transient motor warnings through cancellation and drain ROS callbacks before shutdown.

[Examples, limits and migration](https://github.com/codevilot/hard/blob/v0.2.0/docs/runtime-0.2.md)

This source release was tested with simulated ROS endpoints. Physical device behavior and deployment-specific SDKs require independent verification.

## 0.1.0

- Review exact action membership, device scope and instance-bound supervisor grants. Use diff and capabilities offline.
- Declare physical channels with dimensions and frames, including ROS LaserScan snapshots.
- Compose fresh telemetry into named states with separate recovery thresholds.
- Generate read-only C channel drafts from explicit evidence and replay recorded samples without loading a library.

Keep the hard 0.0.1 header. Migrate nonnumeric action ranges to explicit members. Identity-bound execution requires a matching external supervisor. No hardware verification is implied.

[Examples and migration](https://github.com/codevilot/hard/blob/v0.1.0/docs/runtime-0.1.md)

## 0.0.7

- Preview a typed SetBool request or route a single joint to a FollowJointTrajectory server offline.
- Require an explicit execution flag and a fresh independent per-request grant for outbound commands.
- Bound the requested step, request cancellation on lost supervision and verify the measured target after completion.
- Exercise the client against isolated ROS fixtures, including missing permission, delayed feedback and cancellation.

## 0.0.6

- Read C SDK channels by ID. Use explicit feedback and five lifecycle calls for compatible single-channel devices without HARD exports.
- Serve read-only C and ROS sensors without a motion controller.
- Map joint values, subscribe to scalar topics, classify driver errors and emit threshold events.
- Forward SetBool to an existing driver with a freshness gate and latched start inhibition.
- Test four definitions together with in-memory SDKs and an isolated ROS graph.

## 0.0.5

- Read native power transitions as ordered requirements, calls and feedback checks.
- Set separate discovery and acknowledgement deadlines for driver start and stop.
- Inhibit new starts on driver errors and require external reconciliation for selected session signals.
- Exercise delayed replies and verify that ambiguous requests are never replayed.

## 0.0.4

- Drain server callbacks before closing the ROS context on SIGINT or SIGTERM.
- Separate bounded idle polling from command exclusion to avoid rejecting requests during a snapshot.
- Check both simulated servers for shutdown errors during the integration test.

## 0.0.3

- Serve ROS 2 services, publish timed state and joint samples, and relay error events.
- Add single-joint action goals and cooperative interruption via hard_move_v3.
- Forward SetBool requests to a separate driver service with bounded waits.
- Recognize emergency stop button and invalid stop input messages in the ROS transport.

See the [server guide](docs/server.md) for supported types, permissions and limits.

## 0.0.2

- Declare native lifecycle hooks, idle polling, fault labels and a separate power permission.
- Inspect external driver plans and request a ROS 2 SetBool driver transition.
- Accept hyphens in explicit joint names. See the [lifecycle guide](docs/lifecycle.md).

## 0.0.1

First source preview of the HARD definition language, parser and CLI.

- Validate a definition offline and read a recorded JSON frame in the declared joint order.
- Inspect ELF exports and exercise a synthetic C provider with bounded position commands.
- Read one TCP or UDP frame with the optional network feature and explicit runtime permission.
- Declare ROS 2 subscriptions, controller actions, motor feedback and cancellation on faults with the optional Linux transport.

Start with the [examples](examples/README.md). The format and native ABI are experimental. Review the [trust boundaries](SECURITY.md) before loading native code.
