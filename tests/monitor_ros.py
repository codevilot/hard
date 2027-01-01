"""ROS Jazzy loopback for diagnostics, parameter bounds, discovery and TF."""

import os
import time
import uuid
import tempfile
import subprocess
import json
from pathlib import Path

os.environ.update(ROS_DOMAIN_ID="191", ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST")
for key in (
    "ROS_STATIC_PEERS",
    "ROS_DISCOVERY_SERVER",
    "CYCLONEDDS_URI",
    "FASTDDS_DEFAULT_PROFILES_FILE",
):
    os.environ.pop(key, None)

import rclpy
from rclpy.parameter import Parameter
from rclpy.parameter_client import AsyncParameterClient
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from std_srvs.srv import Trigger
from sensor_msgs.msg import JointState, Temperature
from tf2_msgs.msg import TFMessage

name = "monitor_" + uuid.uuid4().hex
ns = "/" + name
rclpy.init()
node = rclpy.create_node(name)
temp = node.create_publisher(Temperature, ns + "/sensor", 10)
pub = node.create_publisher(JointState, ns + "/raw", 10)
service = node.create_client(Trigger, ns + "/status")
params = AsyncParameterClient(node, "/hard_" + name)
tf, reports = [], []
node.create_subscription(TFMessage, ns + "/tf", lambda m: tf.extend(m.transforms), 10)
node.create_subscription(
    DiagnosticArray, ns + "/health", lambda m: reports.extend(m.status), 10
)


def wait(f):
    rclpy.spin_until_future_complete(node, f, timeout_sec=3)
    assert f.done()
    return f.result()


def snapshot():
    return json.loads(wait(service.call_async(Trigger.Request())).message)


def rate(n):
    return (
        wait(params.set_parameters([Parameter("diagnostics_hz", value=n)]))
        .results[0]
        .successful
    )


def feed():
    end = time.monotonic() + 5
    while time.monotonic() < end:
        m = JointState(name=["wrist", "elbow"], position=[0.5, 0.25])
        m.header.stamp = node.get_clock().now().to_msg()
        pub.publish(m)
        temp.publish(Temperature(temperature=32.5))
        rclpy.spin_once(node, timeout_sec=0.03)
        time.sleep(0.02)
        if (
            reports
            and reports[-1].level == DiagnosticStatus.OK
            and tf
            and snapshot()["fields"].get("temp") == 32.5
        ):
            return
    raise AssertionError((reports[-1:], tf[-1:], snapshot()))


with tempfile.TemporaryDirectory() as tmp:
    path = Path(tmp) / "monitor.hard"
    path.write_text(
        Path("examples/interface/monitor.hard")
        .read_text()
        .replace("/bench/", ns + "/")
        .replace("device monitor", "device " + name)
    )
    cli = os.environ.get("HARD_BIN", "target/debug/hard")
    children = []
    try:
        children.append(subprocess.Popen([cli, "serve", path, "--allow-ros"]))
        assert service.wait_for_service(timeout_sec=6)
        children.append(
            subprocess.Popen(
                [
                    "/opt/ros/jazzy/lib/robot_state_publisher/robot_state_publisher",
                    "--ros-args",
                    "-p",
                    "robot_description:=" + Path("examples/model/arm.urdf").read_text(),
                    "-r",
                    "__ns:=" + ns,
                    "-r",
                    "joint_states:=" + ns + "/joints",
                    "-r",
                    "/tf:=" + ns + "/tf",
                    "-r",
                    "/tf_static:=" + ns + "/tf_static",
                ]
            )
        )
        assert params.wait_for_services(timeout_sec=4)
        assert rate(5) and not rate(0) and not rate(11)
        feed()
        assert any(
            t.child_frame_id == "tool" and abs(t.transform.rotation.x - 0.247404) < 1e-5
            for t in tf
        )
        node.destroy_publisher(pub)
        time.sleep(0.9)
        s = snapshot()
        assert (
            not s["sample_available"]
            and s["error_history"]
            and s["last_error"]["error"] == "STALE_STATE"
        )
        pub = node.create_publisher(JointState, ns + "/raw", 10)
        for _ in range(int(os.environ.get("HARD_MONITOR_ROUNDS", "1"))):
            tf.clear()
            feed()
        print(
            "PASS reliable input, temperature field, diagnostics, parameter bounds, TF, publisher restart"
        )
    finally:
        for proc in reversed(children):
            proc.terminate()
            proc.wait(timeout=5)
        node.destroy_node()
        rclpy.shutdown()
