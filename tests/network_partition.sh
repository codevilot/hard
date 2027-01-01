#!/usr/bin/env bash
# A private Docker bridge with no external route or published ports.
set -euo pipefail
cd "$(dirname "$0")/.."
cargo build --locked --features network
tmp=$(mktemp -d)
net="hard-test-$$-$RANDOM"
docker network create --internal "$net" >/dev/null
cleanup() {
    for id in "${tx:-}" "${rx:-}"; do
        if [[ -n $id ]]; then docker rm -f "$id" >/dev/null; fi
    done
    docker network rm "$net" >/dev/null
    rm -rf "$tmp"
}
trap cleanup EXIT
tx=$(docker run -d --pull never --network "$net" python:3.12-alpine python -u -c '
import socket
s=socket.socket()
s.setsockopt(socket.SOL_SOCKET,socket.SO_REUSEADDR,1)
s.bind(("",7001))
s.listen()
while True:
    c,_=s.accept()
    with c:
        c.sendall(b"{\"names\":[\"axis1\",\"axis2\"],\"positions\":[1,2]}\n")
')
ip=$(docker inspect -f '{{range .NetworkSettings.Networks}}{{.IPAddress}}{{end}}' "$tx")
sed "s/127.0.0.1/$ip/" examples/tcp/tcp.hard >"$tmp/check.hard"
cp target/debug/hard "$tmp/"
rx=$(docker run -d --pull never --network "$net" -v "$tmp:/case:ro" ubuntu:24.04 sleep 120)
read_frame() {
    docker exec "$rx" /case/hard observe /case/check.hard --allow-network
}
read_frame | grep -F '"positions":[1.0,2.0]'
docker network disconnect "$net" "$tx"
if read_frame >"$tmp/out" 2>"$tmp/err"; then exit 1; fi
test ! -s "$tmp/out"
grep -Ei 'timed out|unreachable|refused' "$tmp/err"
docker network connect "$net" "$tx"
ip=$(docker inspect -f '{{range .NetworkSettings.Networks}}{{.IPAddress}}{{end}}' "$tx")
sed "s/127.0.0.1/$ip/" examples/tcp/tcp.hard >"$tmp/check.hard"
read_frame | grep -F '"positions":[1.0,2.0]'
echo 'PASS isolated bridge outage and explicit reconnect'
