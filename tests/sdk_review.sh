#!/bin/sh
# Run from the repo root on Linux with Python libclang and a trusted fixture compiler.
set -eu
hard=${HARD_BIN:-target/debug/hard}
review=skills/hard-sdk/scripts/review_header.py
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
reject() {
    if "$@" >"$tmp/out" 2>"$tmp/error"; then
        echo "Unexpected success: $*" >&2
        exit 1
    fi
    if grep -q Traceback "$tmp/error"; then cat "$tmp/error" >&2; exit 1; fi
}

cc -shared -fPIC examples/telemetry/encoder.c -o "$tmp/encoder.so"
"$hard" inspect-sdk "$tmp/encoder.so" >"$tmp/c.json"
echo 'int read_angle(unsigned int, double *);' >"$tmp/input.h"
python3 "$review" "$tmp/c.json" "$tmp/input.h" --language c --channel read_angle >"$tmp/channel.json"
sed 's/"architecture":"[^"]*"/"architecture":"wrong"/' "$tmp/c.json" >"$tmp/other.json"
reject python3 "$review" "$tmp/other.json" "$tmp/input.h" --language c --channel read_angle
grep -q 'matching x86_64 or aarch64' "$tmp/error"
for type in 'float *' 'const double *' 'double'; do
    echo "int read_angle(unsigned int, $type);" >"$tmp/input.h"
    reject python3 "$review" "$tmp/c.json" "$tmp/input.h" --language c --channel read_angle
    grep -q 'unsupported channel' "$tmp/error"
done

cp examples/cpp/arm.hard examples/cpp/bench.hpp "$tmp/"
c++ -std=c++17 -fPIC -shared examples/cpp/bench.cpp -o "$tmp/bench.so"
"$hard" check "$tmp/arm.hard" >"$tmp/plan.json"
"$hard" inspect-sdk "$tmp/bench.so" >"$tmp/cpp.json"
verify() {
    python3 "$review" "$tmp/cpp.json" "$tmp/bench.hpp" --plan "$tmp/plan.json"
}
verify >"$tmp/review.json"
python3 - "$tmp/review.json" <<'PY'
import json, sys
data = json.load(open(sys.argv[1]))
assert len(data["roles"]) == data["matched"] == 4
assert not data["executed"] and not data["signature_verified"]
PY
"$hard" bridge-cpp "$tmp/arm.hard" >"$tmp/bridge.cpp"
c++ -std=c++17 -shared -fPIC -Wl,-z,defs "$tmp/bridge.cpp" "$tmp/bench.so" -o "$tmp/handle.so"
"$hard" inspect "$tmp/arm.hard" >"$tmp/bridge.json"
sed 's/enable();/enable(); int enable(int);/' examples/cpp/bench.hpp >"$tmp/bench.hpp"
reject verify
grep -q 'overloaded method' "$tmp/error"
sed 's/std::int32_t enable()/double enable()/' examples/cpp/bench.hpp >"$tmp/bench.hpp"
reject verify
grep -q 'unsupported or missing method' "$tmp/error"
sed 's/ sample(std::uint32_t channel) const/ sample(std::uint32_t channel)/' examples/cpp/bench.hpp >"$tmp/bench.hpp"
reject verify
grep -q 'unsupported or missing method' "$tmp/error"
sed 's/double degrees/float degrees/' examples/cpp/bench.hpp >"$tmp/bench.hpp"
reject verify
grep -q 'unexpected field type' "$tmp/error"
sed 's/uint32_t age/uint32_t stale/' examples/cpp/bench.hpp >"$tmp/bench.hpp"
reject verify
grep -q 'missing or inaccessible field' "$tmp/error"
echo 'void sdk_angle(void) {}' | cc -shared -fPIC -xc - -o "$tmp/handle.so"
reject "$hard" inspect "$tmp/arm.hard"
python3 - "$tmp/out" <<'PY'
import json, sys
report = json.load(open(sys.argv[1]))
assert len(report["required"]) == 7 and len(report["missing"]) == 6
PY
echo "PASS C channel, four C++ methods, linked bridge, seven exports and rejection cases"

life=examples/cpp/lifetime
c++ -std=c++17 -shared -fPIC "$life/session.cpp" -o "$tmp/session.so"
"$hard" inspect-sdk "$tmp/session.so" >"$tmp/inventory.json"
lifetime() {
    python3 -B "$review" "$tmp/inventory.json" "$life/session.hpp" \
        -I "/usr/include/c++/$(g++ -dumpversion)" \
        -I "/usr/include/$(g++ -dumpmachine)/c++/$(g++ -dumpversion)" \
        -I "$(g++ -print-file-name=include)" "$@"
}
lifetime --error-enum demo::Error >"$tmp/enums.json"
reject lifetime --error-enum demo::Unknown
grep -q 'no nonzero codes' "$tmp/error"
lifetime --lifetime "$life/review.json" --example "$life/example.cpp" >"$tmp/methods.json"
echo '{"types":["demo::Direct"],"ownership":"direct","connect":"connect","disconnect":"disconnect"}' >"$tmp/direct.json"
lifetime --lifetime "$tmp/direct.json" >"$tmp/ctor.json"
python3 - "$tmp" <<'PY'
from pathlib import Path
import json, sys
root = Path(sys.argv[1])
methods = json.loads((root / "methods.json").read_text())
assert methods["matched"] == methods["requested"] == 10
assert not methods["executed"] and not methods["signature_verified"]
assert [r["role"] for r in methods["example_call_sites"]] == ["factory","connect","status","disconnect","disconnect"]
lines = json.loads((root / "enums.json").read_text())["error_candidates"]
assert lines == ["error -10 MissingAddress", "error -11 Timeout"]
text = (root / "arm.hard").read_text()
(root / "errors.hard").write_text(text.replace("    error -7", "".join("    "+s+"\n" for s in lines)+"    error -7"))
assert [r["value"] for r in json.loads((root / "enums.json").read_text())["enum_constants"]] == [-10,-11]
assert json.loads((root / "ctor.json").read_text())["matched"] == 4
inventory = json.loads((root / "inventory.json").read_text())
inventory["exports"].remove(methods["types"]["demo::Session<demo::Hand>"]["destructor"]["symbol"])
(root / "incomplete.json").write_text(json.dumps(inventory))
PY
"$hard" check "$tmp/errors.hard" >/dev/null
sed 's/"shared"/"unique"/' "$life/review.json" >"$tmp/bad.json"
reject lifetime --lifetime "$tmp/bad.json"
grep -q 'static assertion' "$tmp/error"
sed 's/demo::Direct/demo::Session<demo::Arm>/' "$tmp/direct.json" >"$tmp/private.json"
reject lifetime --lifetime "$tmp/private.json"
grep -q 'private constructor' "$tmp/error"
sed 's/demo::Direct/demo::Direct();/' "$tmp/direct.json" >"$tmp/invalid.json"
reject lifetime --lifetime "$tmp/invalid.json"
grep -q 'concrete C++ type' "$tmp/error"
mv "$tmp/incomplete.json" "$tmp/inventory.json"
reject lifetime --lifetime "$life/review.json"
grep -q 'missing lifecycle exports' "$tmp/error"
echo "PASS templates, constructor, ownership, missing destructor, enum and source sites"
c++ -std=c++17 -Wall -Wextra -Werror -I "$life" "$life/example.cpp" tests/sdk_lifetime.cpp -o "$tmp/lifetime"
"$tmp/lifetime"
echo "PASS seven injected failures and seven fresh sessions"

# Use the same HARD source for static lifetime review and the generated bridge.
cp "$life/session.hard" "$tmp/session.hard"
cp "$life/session.hpp" "$tmp/session.hpp"
"$hard" check "$tmp/session.hard" >"$tmp/checked.json"
"$hard" inspect-sdk "$tmp/session.so" >"$tmp/inventory.json"
lifetime --lifetime "$tmp/checked.json" >"$tmp/checked-review.json"
"$hard" build-cpp "$tmp/session.hard"
"$hard" inspect "$tmp/session.hard"
printf 'status\ndisconnect\n' | "$hard" connect "$tmp/session.hard" --address memory --allow-native --execute >"$tmp/responses"
test "$(grep -c '^{"connected":true}$' "$tmp/responses")" -eq 2
python3 tests/sdk_session.py
