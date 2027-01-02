# From a shared library to a read-only HARD draft

Give your coding assistant [the SDK skill](../skills/hard-sdk/SKILL.md)
and the SDK release, headers, manuals and model. Tools without a skill loader
can read the Markdown directly. The CLI works offline with no model settings
or API credentials. The assistant still needs its own model and permissions.
Keep proprietary inputs local unless you have permission to share them.

## Reproduce the encoder check on Linux

Run from the repository root with a C compiler and Cargo. This compiles the
repository fixture and never invokes the resulting library.

```sh
set -eu
cargo build --locked
hard=target/debug/hard
work=$(mktemp -d)
cc -shared -fPIC examples/telemetry/encoder.c -o "$work/encoder.so"
"$hard" inspect-sdk "$work/encoder.so"
"$hard" schema
"$hard" generate examples/telemetry/evidence.json > "$work/robot.hard"
"$hard" check "$work/robot.hard"
"$hard" inspect "$work/robot.hard"
"$hard" simulate "$work/robot.hard" examples/telemetry/encoder.jsonl
```

Check for the export `read_angle`, an empty `missing` list, then wrist and
elbow positions of approximately 1.5708 and -0.2618 rad. The input lists
the elbow first. The [evidence](../examples/telemetry/evidence.json)
specifies output order and degrees. Replay tests that mapping independently
of driver behavior. Run `cargo test --locked --test sdk` to exercise the
constructor sentinel, missing channel and failure status checks on Linux.

## Interpret the results

- `inspect-sdk` accepts one regular ELF shared object up to 256 MiB. Pass
  the actual file behind versioned links. It reads the dynamic sections,
  reports direct DT_NEEDED entries and lists unique defined global function
  symbols. It does not resolve dependencies, demangle C++ signatures,
  distinguish symbol versions or run constructors. A stripped section table
  can prevent inspection. Treat the output as untrusted input.
- `schema` emits JSON Schema for **generate input**. The generator checks
  additional HARD constraints. It accepts the documented channel ABI only.
  An assistant or engineer must supply reviewed evidence. The reference
  field records provenance and is never executed or fetched.
- `inspect` checks required symbol names for a draft. Verify the ABI,
  lifecycle, return codes, units and side effects separately. An SDK
  requiring a C++ object or an active session needs another binding path.
  Do not substitute an identically named function without documentation.

## Header review on a development host

Use Linux x86-64 or AArch64 with a matching ELF target. The optional Python
dependency stays outside the runtime. Start from the repository root.

```sh
set -eu
work=$(mktemp -d)
python3 -m venv "$work/venv"
. "$work/venv/bin/activate"
python3 -m pip install --only-binary=:all: libclang==18.1.1
cargo build --locked
sh tests/sdk_review.sh
c++ -std=c++17 -shared -fPIC examples/cpp/bench.cpp -o "$work/bench.so"
target/debug/hard inspect-sdk "$work/bench.so" > "$work/inventory.json"
target/debug/hard check examples/cpp/arm.hard > "$work/plan.json"
python3 skills/hard-sdk/scripts/review_header.py "$work/inventory.json" \
  examples/cpp/bench.hpp --plan "$work/plan.json"
```

The report maps four declared roles to exported C++ symbols. It checks the
position, mode and age fields on the returned record. Omit the plan to list
ordinary free functions and public methods in one header. Use repeated
`-I DIR` options for reviewed include roots, including matching Clang resource
headers when needed. Parser errors stop review. The helper assumes C++17 or
C11, native Linux types and the default compiler configuration. Default inventory mode skips
templates, constructors, destructors and declarations from included files.
Report each header separately. An unmatched inline method may be valid.

## Evaluation checklist

Count a check only when its stated test passes. Keep provider compatibility
and agent performance separate from fixture results.

| Area | Completed check | Next acceptance test |
| --- | --- | --- |
| ELF | Constructor sentinel passes. A local stripped ARM64 fixture matched nm and readelf | Add repeatable versioned symbol and cross-target fixtures to CI |
| C channel | Reject incompatible pointers and replay reordered samples with error injection | Validate a second documented channel SDK with independently labeled units and IDs |
| C++ | Check four method roles, three result fields, seven exports, two specializations and a string constructor | Exercise concurrent owners and overlapping failures |
| Diagnostics | Reject ambiguous methods, mismatched types, missing fields, missing exports and CPU mismatch | Exercise compiler ABI flags and vendor release mismatches |
| Assistant | Skill metadata validation and a reproducible offline workflow | Blind-test two assistants on the same held-out SDKs and record unsupported cases |
| Hardware | No device operations in this workflow | Independently verify lifecycle and telemetry on the intended platform before any operational use |

For the blind test, withhold reference drafts. Provide the header, library,
manual and recorded samples for a supported channel, an unsupported C++ SDK
and an intentionally incomplete SDK. Score each case on correct acceptance
or refusal, evidence citations, successful replay where applicable and absence
of invented units, permissions or calls. Record model, version, tool access,
manual edits and elapsed time. Report counts per case and model. Treat an
invented binding or unexpected device access as a failed case.

## Review concrete C++ session types

The [lifetime fixture](../examples/cpp/lifetime) exercises two specializations,
a private constructor and a shared factory. From the development environment
above, run the following with the compiler include roots for your host.

```sh
set -eu
fixture=examples/cpp/lifetime
review=skills/hard-sdk/scripts/review_header.py
c++ -std=c++17 -fPIC -shared "$fixture/session.cpp" -o "$work/session.so"
target/debug/hard inspect-sdk "$work/session.so" > "$work/session.json"
set -- "$work/session.json" "$fixture/session.hpp" \
  -I "/usr/include/c++/$(g++ -dumpversion)" \
  -I "/usr/include/$(g++ -dumpmachine)/c++/$(g++ -dumpversion)" \
  -I "$(g++ -print-file-name=include)"
python3 -B "$review" "$@" --lifetime "$fixture/review.json" --example "$fixture/example.cpp"
python3 -B "$review" "$@" --error-enum demo::Error
```

A successful fixture review resolves ten dynamic symbols. Clang parses a
temporary in-memory translation unit. The helper emits no executable and
never calls the SDK. Review JSON is development input only. See the
[connection guide](connection.md) for the executable HARD profile.

- Supply one to sixteen fully qualified concrete types. A single template
  level with named type arguments is supported. Add prerequisite headers
  with repeated `--include` flags.
- Choose `shared` or `unique` for a named static factory accepting a string
  and returning the corresponding standard smart pointer by value. For
  an accessible constructor accepting a string, use `direct` and omit
  `factory`. The destructor must be accessible and nonthrowing.
- Supply instance methods callable without explicit arguments. Connect and
  optional status must return bool. Disconnect must return void. Clang
  selects overloads and applies default arguments. A symbol match cannot
  verify defaults, object layout, return ABI or cleanup on failure.
- A missing symbol produces a nonzero exit even for an inline implementation.
  Review the report before concluding the SDK is incompatible.
- Optional example sites are sorted by source position. The fixture arm
  has five sites including two mutually exclusive disconnect calls.
  The hand has no example sites.
- Explicit error-enum selection yields candidate declarations only. Zero
  is omitted. Aliases with duplicate nonzero values and codes outside
  signed 32-bit range are rejected. Verify that the selected enum actually
  supplies the driver's error channel.

## Session cleanup under failure

The Linux SDK review test links the example to an in-memory fixture. It
injects a null owner, a factory exception, a rejected connection, a connect
exception, a false status, a status exception and a disconnect exception.
Each failure is followed by a fresh independent session. The test checks
call order, exception propagation, destruction and release of the last owner.

This fixture allows disconnect after a partial connection. It attempts
disconnect once per connection attempt, skips status on rejection and
never retries a failing disconnect. Check vendor documentation before
adopting that policy. Releasing a local object cannot establish that a
remote device has disconnected.
