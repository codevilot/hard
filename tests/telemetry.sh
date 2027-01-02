#!/bin/bash
set -eu
cd "$(dirname "$0")/.."
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=${HARD_TEST_DOMAIN:-196}
unset ROS_STATIC_PEERS
dir=$(mktemp -d)
pids=()
cleanup() {
    for pid in "${pids[@]}"; do kill "$pid" 2>/dev/null || true; done
    wait
    cat "$dir"/*.log
    rm -rf "$dir"
}
trap cleanup EXIT
name="telemetry_$$_$RANDOM"
cc -Wall -Wextra -Werror -shared -fPIC examples/telemetry/encoder.c -o "$dir/encoder.so"
cli=${HARD_BIN:-target/debug/hard}
cc -Wall -Wextra -Werror -shared -fPIC examples/telemetry/switch.c -o "$dir/switch.so"
for file in display relay switch; do
    sed "s|/demo/|/$name/|g;s|/backend/|/$name/backend/|g;s|/sim/|/$name/sim/|g" "examples/telemetry/$file.hard" >"$dir/$file.hard"
done
sed "s|/demo/|/$name/|g" examples/capabilities/ros2.hard >"$dir/encoder.hard"
"$cli" inspect "$dir/encoder.hard" >/dev/null
"$cli" observe "$dir/encoder.hard" --allow-native
for pair in encoder:native display:ros relay:driver; do
    file=${pair%:*}
    "$cli" serve "$dir/$file.hard" "--allow-${pair#*:}" >"$dir/$file.log" 2>&1 &
    pids+=("$!")
done
"$cli" serve "$dir/switch.hard" --allow-native --allow-power >"$dir/switch.log" 2>&1 &
pids+=("$!")
sed "s|/demo/|/$name/|g;s|/backend/|/$name/backend/|g;s|/sim/|/$name/sim/|g" tests/telemetry.py >"$dir/test.py"
timeout 35 /usr/bin/python3 "$dir/test.py" "${pids[0]}"
for pid in "${pids[@]:1}"; do kill "$pid"; done
for pid in "${pids[@]}"; do wait "$pid"; done
pids=()
if grep -E 'Traceback|context is invalid' "$dir"/*.log; then exit 1; fi
