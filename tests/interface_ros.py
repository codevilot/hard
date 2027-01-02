"""Real loopback ROS with randomized names and memory-only SDKs."""

import json
import math
import os
from pathlib import Path
import subprocess
import tempfile
import time
import uuid

os.environ.update(ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST", ROS_DOMAIN_ID="192")
for key in (
    "ROS_STATIC_PEERS",
    "ROS_DISCOVERY_SERVER",
    "CYCLONEDDS_URI",
    "FASTDDS_DEFAULT_PROFILES_FILE",
):
    os.environ.pop(key, None)
import rclpy
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Empty, String
from std_srvs.srv import SetBool, Trigger

cli = os.environ.get("HARD_BIN", "target/debug/hard")
root = Path("examples/interface")
rclpy.init()


def exercise(tmp, name):
    ns = "/test_" + uuid.uuid4().hex
    path = tmp / (name + ".hard")
    spec = Path("examples/cpp/arm.hard") if name == "cpp" else root / (name + ".hard")
    path.write_text(spec.read_text().replace("/bench/", ns + "/"))
    native = name != "relay"
    args = ["--allow-driver"]
    if native:
        args = ["--allow-native", "--allow-power"]
        if name == "cpp":
            adapter = tmp / "adapter.cpp"
            adapter.write_bytes(subprocess.check_output([cli, "bridge-cpp", path]))
            flags = ["c++", "-std=c++17", "-shared", "-fPIC", "-Iexamples/cpp"]
            subprocess.run(
                [*flags, "examples/cpp/bench.cpp", "-o", tmp / "libbench.so"],
                check=True,
            )
            subprocess.run(
                [
                    *flags,
                    adapter,
                    "-L",
                    tmp,
                    "-lbench",
                    "-Wl,-rpath,$ORIGIN",
                    "-o",
                    tmp / "handle.so",
                ],
                check=True,
            )
        else:
            src = (
                root / "handle.c"
                if name == "handle"
                else Path("examples/telemetry/switch.c")
            )
            subprocess.run(
                [
                    "cc",
                    "-pthread",
                    "-shared",
                    "-fPIC",
                    src,
                    "-o",
                    tmp / (src.stem + ".so"),
                ],
                check=True,
            )
        result = json.loads(subprocess.check_output([cli, "inspect", path]))
        assert not result["missing"] and len(result["required"]) == 7
    node = rclpy.create_node(ns[1:])
    calls, errors, states, positions = [], [], [], []

    def vendor(req, res):
        calls.append(req.data)
        if len(calls) == 3:
            time.sleep(0.65)
        res.success = len(calls) != 2
        res.message = "upstream response"
        return res

    if name in ("handle", "cpp"):
        read = node.create_publisher(Empty, ns + "/read", 1)
    if not native:
        node.create_service(SetBool, ns + "/upstream", vendor)
        blocked = node.create_publisher(Bool, ns + "/interlock", 10)
        fault = node.create_publisher(String, ns + "/fault", 10)
        source = node.create_publisher(JointState, ns + "/input", 10)
        state_sub = node.create_subscription(
            String, ns + "/state", lambda m: states.append(json.loads(m.data)), 10
        )
    error_sub = node.create_subscription(
        String, ns + "/errors", lambda m: errors.append(json.loads(m.data)), 10
    )
    joint_sub = node.create_subscription(
        JointState, ns + ("/joints" if native else "/positions"), positions.append, 10
    )
    switch = node.create_client(SetBool, ns + ("/power" if native else "/set"))
    status = node.create_client(Trigger, ns + "/status")

    def until(predicate):
        end = time.monotonic() + 5
        while not predicate():
            assert time.monotonic() < end, (calls, states[-1:], errors[-1:])
            rclpy.spin_once(node, timeout_sec=0.01)

    def request(client, req):
        f = client.call_async(req)
        until(f.done)
        return f.result()

    def toggle(v):
        return request(switch, SetBool.Request(data=v))

    def snapshot():
        return json.loads(request(status, Trigger.Request()).message)

    proc = subprocess.Popen([cli, "serve", path, *args])
    try:
        assert status.wait_for_service(timeout_sec=5) and switch.wait_for_service(
            timeout_sec=5
        )
        # Volatile on-receive outputs are sent once. Service discovery can finish first.
        until(lambda: joint_sub.get_publisher_count() and error_sub.get_publisher_count())
        if native:
            assert toggle(True).success
            if name in ("handle", "cpp"):
                until(
                    lambda: (
                        read.get_subscription_count()
                        and node.count_publishers(ns + "/joints")
                    )
                )
                assert not positions
                read.publish(Empty())
            until(lambda: positions)
            assert math.isclose(positions[-1].position[0], math.pi / 6)
            assert snapshot()["state"] == "READY"
            assert toggle(False).success
            assert snapshot()["state"] == "CONNECTED"
        else:
            assert toggle(True).message == "MISSING_START_INPUT"
            until(
                lambda: (
                    state_sub.get_publisher_count()
                    and blocked.get_subscription_count()
                    and source.get_subscription_count()
                    and fault.get_subscription_count()
                )
            )
            blocked.publish(Bool(data=False))
            until(lambda: "blocked" in snapshot()["fields"])
            res = toggle(True)
            assert res.success and res.message == "Start accepted"
            assert toggle(True).message == "STATE_MISMATCH"
            m = JointState(name=["other", "wrist"], position=[1.0, 0.5])
            # Sensor-data QoS is best effort. Stream fresh frames until both
            # outputs arrive, then stop streaming to exercise expiry.
            def emit():
                m.header.stamp = node.get_clock().now().to_msg()
                source.publish(m)

            stream = node.create_timer(0.025, emit)
            try:
                until(lambda: states and positions)
            finally:
                node.destroy_timer(stream)
            assert states[-1]["state"] == "STARTING" and list(
                positions[-1].position
            ) == [0.5]
            until(lambda: any(e.get("error") == "SAMPLE_EXPIRED" for e in errors))
            assert not snapshot()["sample_available"] and snapshot()["start_inhibited"]
            fault.publish(String(data="[BUSY] simulated"))
            until(lambda: any(e.get("code") == 7 for e in errors))
            res = toggle(False)
            assert not res.success and res.message == "Stop rejected"
            assert snapshot()["state"] == "REJECTED"
            assert not toggle(False).success
            assert snapshot()["state"] == "UNKNOWN"
            assert toggle(True).message == "RECONCILIATION_REQUIRED"
            assert calls == [True, False, False]
        print("PASS", name, flush=True)
    finally:
        proc.terminate()
        proc.wait(timeout=6)
        node.destroy_node()
    assert proc.returncode == 0


try:
    with tempfile.TemporaryDirectory() as folder:
        for fixture in ("relay", "sdk", "handle", "cpp"):
            exercise(Path(folder), fixture)
finally:
    rclpy.shutdown()
