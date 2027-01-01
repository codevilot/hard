# Connect a channel SDK and compose devices

CLI 0.0.6 keeps the 0.0.1 document header. Choose the narrowest interface that fits the device.

| Starting point | Example | What the runtime does |
| --- | --- | --- |
| C getter per channel | [encoder](../examples/telemetry/encoder.hard) | Reads IDs 42 and 7, converts degrees to radians, exports a display field |
| C getter, status and lifecycle functions | [switch](../examples/telemetry/switch.hard) | Connects, verifies power transitions and polls a single channel |
| A JointState publisher | [display](../examples/telemetry/display.hard) | Selects joints, consumes a scalar topic and reports a threshold crossing |
| An existing SetBool service | [relay](../examples/telemetry/relay.hard) | Forwards once and checks prerequisites before start |

## Try the memory-only SDK

From the checkout root on Linux with a C compiler and Rust installed, run

```sh
cargo build --locked
cli=target/debug/hard
dir=$(mktemp -d)
cp examples/telemetry/*.hard "$dir/"
cc -shared -fPIC examples/telemetry/encoder.c -o "$dir/encoder.so"
cc -shared -fPIC examples/telemetry/switch.c -o "$dir/switch.so"
"$cli" observe "$dir/encoder.hard" --allow-native
"$cli" inspect "$dir/switch.hard"
printf 'connect\npower-on\npower-off\ndisconnect\n' |
  "$cli" session "$dir/switch.hard" --allow-native --allow-power
```

The two readings are π/2 and −π/12 radians. The switch cycle reports
CONNECTED, READY, CONNECTED and DISCONNECTED. Set NO_ACK=1 on the switch
process to simulate an enable function returning success without changing
mode. Expect a fault requiring external reconciliation.

## Match the signatures first

```text
observe c.channel switch.so sdk_angle 7
units deg
joint wrist
feedback c.status sdk_status ready 8 off 4
```

```c
int32_t sdk_angle(uint32_t id, double *position);
int32_t sdk_status(uint32_t id, int32_t *mode, uint32_t *age_ms);
```

All functions return zero for success. Use a trusted library next to the
definition. Each getter must synchronously populate caller-owned outputs
without retaining pointers. The ID list must contain one distinct uint32
per joint in declaration order. Use rad or deg. A stateless getter supports
up to 256 channels. Reads are sequential and do not imply an atomic snapshot.

Adding feedback requires exactly one channel, a supervised lifecycle and
all five [lifecycle hooks](lifecycle.md) with distinct int32_t(void) exports.
Use session or serve. There is no motion dispatch through this ABI.
The status age must cover the oldest measurement including the position.
The runtime conservatively adds the duration of both calls. Modes must be
distinct and cannot use INT32_MIN. Unknown modes report signal 29. Stale
samples report 3. A read error reports 4. The connection deadline checks
the duration of the open call on return. It cannot interrupt native code.

Use this path only when the vendor SDK provides the required semantics,
including ownership, interlocks and confirmed cancellation. Symbol inspection
cannot verify a signature. Native code runs with your privileges. Keep the
definition and libraries trusted and immutable. Use a provider for different
ABIs, stateful C++ objects, real-time loops or motion.

## Join four definitions in a test

Source [ROS 2 Jazzy](server.md) and run `bash tests/telemetry.sh` in a
trusted, isolated test domain. The script uses a random namespace. It starts
the four example servers with only the permissions each needs.

- A read-only C server needs --allow-native. It runs a fresh process per
  sample for stateless c.channel, c.f32 or c.f64 reads at 1–20 Hz.
- A read-only JointState relay needs --allow-ros. It uses rclpy directly.
- An existing SetBool relay needs --allow-driver, both request flows,
  driver set_bool, a joint source and a distinct fault topic. No manager
  inventory or motion declaration is needed for this standalone relay.
- The in-memory switch requires --allow-native --allow-power.

Without a supervised session, specify freshness in the server block
(25–5000 ms, longer than one C sampling interval). A sensor snapshot
reports FRESH or UNAVAILABLE for the joint source. Joint timestamps and
local arrival times must both be current. Unstamped scalar topics use
receipt time only. These checks cannot detect an old value republished
with a new timestamp. Fields expire independently and do not imply
synchronized observations. A status response acknowledges the query only.

## Fields and events

```text
map wrist_deg joint wrist scale 57.29577951308232 offset 0
input std_msgs/Bool /demo/blocked blocked
when blocked == 1 inhibit_start INTERLOCK
when wrist_deg >= 85 emit HIGH_ANGLE
publish std_msgs/Float64 /demo/degrees wrist_deg
classify BUSY 7
classify * 29
```

These lines illustrate server directives. Declare the corresponding joints,
error codes and errors publisher. Map computes radians × scale + offset.
Scalar inputs accept Float64, Bool (0 or 1) or Int32 from std_msgs. Float64
outputs publish on field update. Status includes fields, missing_inputs,
active_events and start_inhibited. There are at most 64 fields and 64 rules.

Comparisons support <, <=, >, >=, == and != against finite constants.
An event is emitted when a condition becomes true. A valid false observation
rearms it. Missing data removes the field from the snapshot.
A driver rule using inhibit_start blocks starts on missing or expired
inputs. Once triggered it remains latched for the process lifetime.
Stop is still available unless a request is unresolved. The policy never
interrupts an in-flight request. Use independent hardware safeguards.

Classification reads the leading [TAG] of driver error strings and preserves
the original text. An optional * entry handles unmatched messages. The
numeric label comes from a declared error. Classification does not grant
control or change the independent supervised session.
