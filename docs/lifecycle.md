# Lifecycle bindings in HARD CLI 0.0.2

The file header remains `hard 0.0.1`. An older parser rejects the new directives.
Inspect a definition with `hard check FILE` (data only) or `hard inspect FILE`
(required exports, no native execution). Both include the lifecycle plan.
Inspection cannot validate a C signature, behavior, interlocks or hardware readiness.

## Try an in-memory device on Linux

The [definition](../examples/lifecycle/arm.hard) and [provider](../examples/lifecycle/bench.c)
simulate a power switch and one joint in a single worker. Review both before
granting native permissions. The following commands only target this example.

```sh
cargo build --locked
cd examples/lifecycle
cc -std=c11 -shared -fPIC -I../../include bench.c -o bench.so
hard=../../target/debug/hard
"$hard" inspect arm.hard
printf 'connect\npower-on\nstatus\npower-off\ndisconnect\n' |
  "$hard" session arm.hard --allow-native --allow-power
printf 'connect\npower-on\nstatus\ndisconnect\n' |
  BENCH_DENY=1 "$hard" session arm.hard --allow-native --allow-power
```

The first trace reaches CONNECTED, READY, READY, CONNECTED and DISCONNECTED.
The second reports `bench_enable`, raw -7 and SUPPLY_DENIED. The fault stays
latched. Try BENCH_NO_ACK=1 for a successful return with missing confirmation.
The worker issues no automatic power retry. A failed transition requires
external reconciliation. The process lock does not survive a restart.

## Native provider contract

The five `hook OP SYMBOL` declarations form one set. Each distinct, trusted C
export is `int32_t fn(void)`. A zero return attests success. The provider must
verify ownership, hardware interlocks, support against gravity and other
device-specific conditions before any change. Never bind a guessed signature.
Keep an independent watchdog and emergency stop. A timeout leaves state unknown.

| Phase | Runtime call | Required evidence |
| --- | --- | --- |
| Load | hard_abi, hard_setup_v2 | ABI 1, configuration accepted without enabling motion |
| connect | connect hook, hard_poll_v2 | Open once and report current state |
| power-on | power_on hook, hard_poll_v2 | Confirmed off (10) before request, 0 and finite in-range position afterward |
| Idle | hard_poll_v2 | Provider enforces maximum telemetry age, reports component and raw faults |
| move | hard_move_v2 | Optional motion rule, --execute, fresh measured start, bounded move and verified target |
| cancel or new fault | cancel hook | Provider must verify a stationary result before returning zero |
| power-off | power_off hook, hard_poll_v2 | Ready feedback before request, confirmed off (10) afterward |
| disconnect or normal EOF | disconnect hook | Release connection without silently changing power |

`--allow-native` trusts all code including constructors, setup, connect and disconnect.
`--allow-power` permits power requests and cancellation. `--execute` independently
permits bounded motion and cancellation. Either permission enables automatic
cancellation on a new fault while connected. A monitoring-only session does
not dispatch cancel. `arm` and `disarm` only change local readiness.
For definitions without hooks, power-on and power-off retain the legacy
readiness semantics. Never infer physical power from READY or DISCONNECTED.

`poll_ms N` sets the idle wait (5–100 ms, shorter than the maximum sample age,
default 10 ms). A synchronous call blocks the worker. The provider must
monitor and cancel during dispatch and enforce its own deadlines. Each
power hook must wait for a verifiable transition within the worker deadline.
An aborted worker may never call disconnect.

`error CODE LABEL` attaches a label to matching poll signals, fault signals
and hook return codes. Use distinct code ranges, for example negative hook
returns and positive status signals. Labels never change readiness, built-in
severity or recovery policy. Unmapped codes stay visible. `on fault cancel`
is mandatory with hooks. A failed cancel locks the session. See the
[signal table](session.md) and [C header](../include/hard.h).

## External ROS 2 driver

An existing driver may own the hardware and expose a SetBool service.
A supervised ROS definition can describe the hosting process using these
nine device-level fields. The following is illustrative.

```text
driver init s6
driver package example_bringup
driver daemon daemon.launch.py
driver manager libmanager.so
driver set_bool /example/driver_enabled
driver launch robot.launch.py
driver plugin libdevice.so
driver sdk libsdk.so
driver stop SIGTERM
```

The host pack validates the launch and library inventory and owns startup
and container shutdown. In a trusted, sourced ROS 2 environment with
/usr/bin/python3, rclpy and std_srvs, `hard driver FILE start --execute`
requests true and `hard driver FILE stop --execute` requests false on the
declared endpoint. Both may affect hardware. Use only with authorized,
exclusive access and independent supervision. The CLI requires one visible
server, sends one request, and fails on rejection or missing confirmation.
Discovery cannot establish ownership. Verify device status independently.
These requests do not start a HARD session, enforce motion limits on other
clients or prove that the motors changed state.

## Read an event from top to bottom

CLI 0.0.5 accepts event blocks with the 0.0.1 document header. In the
[simulated device](../examples/lifecycle/arm.hard), the power request reads

```text
on power_on {
    require off
    call bench_enable
    verify ready
}
```

These blocks compile to the five native hooks above. The session enforces
the checks in its transition table. Omitting or reordering a required step
fails parsing. A symbol names a trusted export in the declared provider.
There are no arbitrary expressions, shell commands or automatic retries.
Legacy hook declarations remain supported once per operation.

`every 10ms poll feedback` sets the same idle wait as `poll_ms 10`.
An in-flight move still needs provider monitoring.
`on signal 20 require reconciliation` escalates a supervised fault when
the primary or any component signal is 20. Declare that code with `error`.
Even after feedback clears, reset cannot unlock this session. Inspect the
device externally before starting a new session. Raw hook returns and
incoming ROS strings are separate from numeric feedback signals.
