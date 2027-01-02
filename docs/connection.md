# Hold a C++ SDK connection from HARD

Use a connection-only profile when the SDK owns a stateful C++ object.
One .hard file defines construction, status checks and cleanup. HARD
generates and compiles the typed bridge on the build host. Deployment
needs HARD, the definition, the generated bridge, the vendor library
and its runtime dependencies. The target needs no headers or compiler.

## Try it with the memory fixture

From the repository root on Linux with Cargo and a C++17 compiler:

```sh
set -eu
cargo build --locked
hard=target/debug/hard
work=$(mktemp -d)
cp examples/cpp/lifetime/session.hard examples/cpp/lifetime/session.hpp examples/cpp/lifetime/session.cpp "$work/"
c++ -std=c++17 -shared -fPIC "$work/session.cpp" -o "$work/session.so"
"$hard" check "$work/session.hard"
"$hard" build-cpp "$work/session.hard"
"$hard" inspect "$work/session.hard"
printf 'status\ndisconnect\n' | "$hard" connect "$work/session.hard" \
  --address memory --allow-native --execute
```

Expect two `{"connected":true}` lines. The first follows connection.
The second is the requested status of the same object. Disconnect and EOF
both close the session. Input errors, failed status and SDK exceptions
also end it. There is no background health polling. No motion, torque or
power operation is exposed. Vendor code can have side effects even on load.
Use only trusted libraries and headers in a trusted directory.

## Declare the SDK contract

See the [memory example](../examples/cpp/lifetime/session.hard) and
[template factory example](../examples/cpp/connection/rby1.hard).
A device with `cpp ownership` accepts one library and no unrelated directives.

| Field | Contract |
| --- | --- |
| library | Quoted .so basename beside the definition. Its linked dependency name must match. |
| cpp include | Optional prerequisite header before the main header |
| cpp header | Required header relative to the definition or a reviewed include directory |
| cpp class | Qualified type, optionally with one level of named template arguments |
| cpp ownership | direct constructs from a string, shared or unique requires a static factory |
| cpp factory | Takes a string and returns the corresponding standard smart pointer by value |
| cpp connect | Instance call with no explicit arguments returning bool |
| cpp status | Instance call returning bool, queried immediately and on request |
| cpp disconnect | Instance call returning void |
| cpp cleanup | after_attempt or after_success, chosen from SDK documentation |

The class must be nothrow destructible. Default method arguments are those
of the selected header. A null factory result or failed construction never
calls disconnect. After a successful connect, HARD attempts disconnect
once before releasing its owner, even when status fails. On rejection or
a connect exception, only after_attempt calls disconnect. Use this policy
only if the SDK permits disconnect after a partial connection. A cleanup
exception is reported as unconfirmed. HARD does not retry. Shared ownership
can delay destruction beyond release. Process termination and blocking
SDK calls can prevent cleanup. A status reply does not establish motion
authority or hardware readiness.

## Build and review

`hard bridge-cpp FILE` prints the generated translation unit without
compiling it. `hard build-cpp FILE -I INCLUDE_ROOT -I OTHER_ROOT` uses
the host c++ compiler and links a Linux ELF bridge named DEVICE.session.so.
A failed build leaves the prior bridge in place. Use a build environment
matching the target CPU, C++ ABI, compiler headers and SDK version.
The loader searches the bridge directory via $ORIGIN. Review the loader
environment and dependencies before enabling native execution.

`hard inspect FILE` checks the embedded binding plan, declared dependency
name and the three bridge entry points without loading the library.
Changing a mapping requires a rebuild. This check does not prove vendor
binary identity or compatibility. Rebuild after SDK changes even if the
names stay the same. For header cross-checks, pass the JSON from
`hard check FILE` to the [SDK helper](sdk.md) as `--lifetime`.
