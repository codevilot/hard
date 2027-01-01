#!/usr/bin/env bash
# Build the transport on Linux against a sourced Jazzy installation.
set -euo pipefail
includes=()
IFS=: read -r -a prefixes <<< "${AMENT_PREFIX_PATH:?Source ROS and the Dynamixel message overlay first}"
for p in "${prefixes[@]}"; do
    includes+=("-I$p/include")
    for dir in "$p"/include/*; do
        if [[ -d "$dir" ]]; then includes+=("-I$dir"); fi
    done
done
exec "${CXX:-c++}" -std=c++17 -fPIC -Os -Iinclude "${includes[@]}" -c ros2/transport.cpp -o "$1"
