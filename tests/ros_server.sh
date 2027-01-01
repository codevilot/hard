#!/bin/bash
set -eu
cd "$(dirname "$0")/.."
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=${HARD_TEST_DOMAIN:-195}
unset ROS_STATIC_PEERS
tmp=$(mktemp -d)
trap 'if [[ -n ${pid:-} ]]; then kill "$pid" 2>/dev/null || true; wait "$pid" || true; fi; rm -rf "$tmp"' EXIT
stop_server() {
    kill "$pid"
    wait "$pid"
    pid=
    if grep -E "context is invalid|exception was never retrieved|Traceback" "$tmp/server.log"; then
        exit 1
    fi
}
# Randomize the fixture namespace to avoid routing to an unrelated bench.
ns="bench_$$_$RANDOM"
sed "s|/bench/|/$ns/|g" examples/server/arm.hard >"$tmp/arm.hard"
sed "s|/bench/|/$ns/|g" tests/ros_server.py >"$tmp/test.py"
cc -std=c11 -Wall -Wextra -Werror -shared -fPIC -Iinclude examples/server/bench.c -o "$tmp/bench.so"
cli=${HARD_BIN:-target/debug/hard}
"$cli" serve "$tmp/arm.hard" --allow-native --allow-power --execute 2>"$tmp/server.log" &
pid=$!
timeout 30 /usr/bin/python3 "$tmp/test.py"
stop_server
ns="failure_$$_$RANDOM"
sed "s|/bench/|/$ns/|g" examples/server/arm.hard >"$tmp/arm.hard"
sed "s|/bench/|/$ns/|g" tests/ros_failures.py >"$tmp/fail.py"
BENCH_DENY=1 "$cli" serve "$tmp/arm.hard" --allow-native --allow-power --execute 2>"$tmp/server.log" &
pid=$!
timeout 20 /usr/bin/python3 "$tmp/fail.py"
stop_server

ns="forward_$$_$RANDOM"
sed -e "s|/demo/|/$ns/demo/|g;s|/backend/|/$ns/backend/|g;s|/error|/$ns/error|g;s|/arm/|/$ns/arm/|g;s|8000ms|350ms|g" \
    examples/ros2/driver.hard >"$tmp/driver.hard"
sed "s|/demo/|/$ns/demo/|g;s|/backend/|/$ns/backend/|g;s|/error|/$ns/error|g" tests/ros_driver.py >"$tmp/driver.py"
"$cli" serve "$tmp/driver.hard" --allow-driver 2>"$tmp/server.log" &
pid=$!
timeout 20 /usr/bin/python3 "$tmp/driver.py"
stop_server
