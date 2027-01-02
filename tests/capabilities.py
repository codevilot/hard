"""Offline fixtures and a loopback-only socket. No physical SDKs or ROS graph."""

import json
import math
import os
import socket
import subprocess
import tempfile
import time
from pathlib import Path

hard = os.environ.get("HARD_BIN", "target/debug/hard")
examples = Path("examples/capabilities")


def run(*args, commands="", env=None, ok=True):
    result = subprocess.run(
        [hard, *args],
        input=commands,
        env=env,
        capture_output=True,
        text=True,
        check=False,
        timeout=12,
    )
    assert result.returncode == (0 if ok else 1), (args, result.stderr, result.stdout)
    return [json.loads(s) for s in result.stdout.splitlines()]


with tempfile.TemporaryDirectory() as tmp:
    root = Path(tmp)
    for name, src in [("encoder", "telemetry/encoder"), ("bench", "lifecycle/bench")]:
        subprocess.run(
            [
                "cc",
                "-shared",
                "-fPIC",
                "-Iinclude",
                f"examples/{src}.c",
                "-o",
                root / f"{name}.so",
            ],
            check=True,
        )
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        port = sock.getsockname()[1]
    for path in examples.glob("*.hard"):
        (root / path.name).write_text(path.read_text().replace(":17781", f":{port}"))
    source = root / "socket.hard"
    receiver = root / "receiver.hard"
    (direct,) = run("observe", source, "--capability", "arm", "--allow-native")
    assert direct["names"] == ["wrist", "elbow"]
    assert math.isclose(direct["positions"][0], math.pi / 2)
    run("serve", source, "--allow-native", ok=False)
    run("observe", receiver, "--capability", "arm", ok=False)
    run("observe", source, "--capability", "unknown", "--allow-native", ok=False)
    server = subprocess.Popen(
        [hard, "serve", source, "--allow-native", "--allow-network"]
    )
    try:
        for _ in range(100):
            assert server.poll() is None
            try:
                with socket.create_connection(("127.0.0.1", port), timeout=2) as peer:
                    frame = json.loads(peer.makefile().readline())
                    assert frame["positions"] == direct["positions"]
                break
            except ConnectionRefusedError:
                time.sleep(0.02)
        else:
            raise AssertionError("TCP server did not start")
        for name, order in [("arm", [1, 0]), ("tool", [0])]:
            (frame,) = run("observe", receiver, "--capability", name, "--allow-network")
            assert frame["positions"] == [direct["positions"][i] for i in order]
            assert frame["names"] == [direct["names"][i] for i in order]
    finally:
        server.terminate()
        server.wait(timeout=4)

    def session(lines, **flags):
        return run(
            "session",
            root / "session.hard",
            "--allow-native",
            "--execute",
            "--allow-power",
            commands=lines + "\ndisconnect\n",
            env={**os.environ, **flags},
        )

    ready = session("start", BENCH_ALREADY_READY="1")
    assert ready[0]["state"] == "READY" and [
        h["operation"] for h in ready[0]["hooks"]
    ] == ["connect"]
    rows = session(
        "start\ngripper.open\npower-on\ngripper.open\ngripper.close\narm.joint_trajectory 0.002 2000\narm.joint_trajectory 1 2000\npower-off"
    )
    assert rows[0]["state"] == "CONNECTED" and rows[0]["error"] == "POWER_OFF"
    assert rows[1]["error"] == "INVALID_TRANSITION"
    assert [r["position"] for r in rows[3:6]] == [0.005, 0, 0.002]
    assert rows[6]["error"] == "LIMIT_VIOLATION"
    rows = session("start\npower-on\ngripper.open\ngripper.close", BENCH_HOT="1")
    assert rows[2]["state"] == "FAULT" and rows[2]["reconciliation_required"]
    assert any(h["operation"] == "cancel" for h in rows[2]["hooks"])
    assert rows[3]["state"] == "FAULT" and rows[3]["motion"] is None
    rows = run(
        "session",
        root / "session.hard",
        "--allow-native",
        commands="start\npower-on\ngripper.open\ndisconnect\n",
    )
    assert (
        rows[1]["error"] == "POWER_DISABLED"
        and rows[2]["error"] == "EXECUTION_DISABLED"
    )
print(
    "PASS native read, TCP projection, named session commands, power gates, fault cancellation"
)
