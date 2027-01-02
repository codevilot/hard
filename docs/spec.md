# HARD 0.0.1 reference

See [profile selection and local file expansion](profiles.md) for the 0.3.0 CLI.

[Review ROS 2 security and console authority](security.md) · runtime 0.3.0

See [trajectory simulation and C++ SDK mappings](offline.md) for runtime 0.2.6.

See [typed handlers and SDK bindings](interfaces.md) for runtimes 0.2.4 and 0.2.5.

See [runtime 0.2.0](runtime-0.2.md) for optional URDF compilation and supervised fault blocks.

See [runtime 0.1.0 additions and migration](runtime-0.1.md) for channels, identity, replay and state rules.

See [ROS 2 server declarations](server.md) for CLI 0.0.3 and [lifecycle bindings](lifecycle.md) for native power, driver inventory and error labels in CLI 0.0.2.

The core grammar covers recorded samples and native providers. See [bindings](bindings.md) and [supervised sessions](session.md) for additional sources and lifecycle requirements. Native ABI suffixes identify function signatures independently of the document version.

## Text format

Definitions are UTF-8 text. Use LF or CRLF. The last line may omit its newline. Strip each line from the first `#` onward, then discard blank lines. Each header, declaration and closing brace occupies one line. Separate tokens with ASCII whitespace. The opening brace is a separate token on the device header line.

```text
document    = version header declaration+ close
version     = "hard" "0.0.1"
header      = "device" identifier "{"
declaration = "observe" "stdin"
            | "observe" "native.v1" library
            | "joint" joint_name
            | "joints" identifier range
            | "lifecycle" "oneshot"
            | "motion" joint_name lower upper max_step max_speed
close       = "}"
identifier  = [A-Za-z_][A-Za-z0-9_]*
joint_name  = [A-Za-z_][A-Za-z0-9_-]*
library     = identifier followed immediately by ".so", ".dylib" or ".dll"
range       = decimal followed immediately by ".." and decimal
decimal     = 0 | [1-9][0-9]*
```

Names are case sensitive. A document requires exactly one provider and 1–256 unique expanded joints. Both range bounds are inclusive integers from 0 to 255, in ascending order. Equal bounds select one joint. Expansion concatenates the prefix and decimal index without padding. Declaration order determines output order.

For example, `joints axis_ 1..2` followed by `joint axis_2` fails on the second declaration. Unknown versions, unsupported directives, paths in library names and trailing declarations fail validation.

## Commands and data

The CLI accepts a definition up to 65,536 bytes. All limits count bytes before comment removal. Failures return a nonzero exit code and diagnostics on stderr. The CLI writes one JSON object to stdout on success. Object key order is unspecified.

`hard check FILE` validates the definition without checking hardware or opening the library. The output for [the native example](../examples/native/native.hard) is

```json
{"hard":"0.0.1","device":"bench_arm","source":{"kind":"native.v1","library":"libbench.so"},"joints":["axis_1","axis_2","wrist"]}
```

For the stdin provider the source object is `{"kind":"stdin"}`.

`hard observe FILE` reads one JSON object up to 1,048,576 bytes through EOF for stdin. Supply exactly two fields, `names` (unique strings) and `positions` (finite numbers in radians), with equal array lengths. Every selected name must occur once. Additional joints are ignored after validation. A missing value never defaults to zero.

Both providers return `device`, `names`, `positions`, and `unit` (always `rad`). Output arrays pair names with angles at the same index. See the [worked example](../README.md#read-a-recorded-sample).

## Native ABI 1

`hard observe FILE --allow-native` resolves the library beside the canonical definition file. The library itself must be a regular file, not a symlink. Install its dependencies according to the system loader's rules.

Implement both C exports in [hard.h](../include/hard.h). C++ providers must catch exceptions internally.

1. The loader calls `hard_abi()` and requires the unsigned integer 1.
2. The CLI allocates one double per joint and initializes every slot to NaN.
3. It calls `hard_read_v1(names, count, out)` once. The array holds exactly count pointers to NUL-terminated names in definition order. All memory belongs to the caller and is valid only during the call.
4. Fill every slot with a finite angle in radians. Finish resource cleanup before returning. Zero signals success. Any other status discards the entire sample. The CLI rejects unwritten or non-finite slots.

The ABI has no persistent session or deadline negotiation. Providers must keep stdout clear and bound their own I/O. A caller should enforce an external deadline. See [security considerations](../SECURITY.md).

## Position commands

A native provider can explicitly opt into a one-shot command. This mode has no session monitoring. For supervised operation use [the session protocol](session.md). A device without a motion declaration is read-only.

```text
lifecycle oneshot
motion wrist -0.5 0.5 0.05 0.1
```

The fields after the joint name are the lower and upper position in radians, maximum absolute step in radians and maximum peak speed in radians per second. Use finite decimal numbers. The bounds must increase, both maxima must be positive, and the name must match a declared joint. The check output includes these values in the optional motion object.

`hard move FILE JOINT TARGET_RAD DURATION_MS --allow-native --execute` accepts an absolute target and an integer duration from 100 to 5000 ms. Both flags are required. A worker reads the starting position, rejects endpoints outside the inclusive bounds, zero or excessive steps and any cubic trajectory with peak speed above the declared maximum. Given normalized time t in [0,1], the provider must follow the fraction 3t² − 2t³ of the step. Peak speed is 1.5 times the absolute step divided by duration in seconds.

The optional export `hard_move_v1(name, expected, target, duration_ms)` must check the expected starting position against current feedback and enforce its own limits and exclusive control. It must finish synchronously and return zero on success. A second read must confirm the requested position within 0.0001 rad. The CLI returns that sample. It cannot verify the entire trajectory.

The CLI runs each native request in a fresh child process with an eight-second deadline. It rejects invalid output and never retries. Errors after dispatch leave physical state unknown. See [trust boundaries](../SECURITY.md).
