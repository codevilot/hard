"""Loopback LaserScan test using randomized topic names."""
import json
import os
from pathlib import Path
import subprocess
import tempfile
import time
import uuid

os.environ.update(ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST", ROS_DOMAIN_ID="190")
os.environ.pop("ROS_STATIC_PEERS", None)
import rclpy
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Trigger

ns = "/scan_" + uuid.uuid4().hex
rclpy.init()
node = rclpy.create_node(ns[1:])
pub = node.create_publisher(LaserScan, ns + "/scan", 10)
client = node.create_client(Trigger, ns + "/ranges")


def query():
    reply = client.call_async(Trigger.Request())
    rclpy.spin_until_future_complete(node, reply, timeout_sec=2)
    return json.loads(reply.result().message)


with tempfile.TemporaryDirectory() as tmp:
    path = Path(tmp) / "scan.hard"
    path.write_text(Path("examples/channels/scan.hard").read_text().replace("/bench/", ns + "/"))
    proc = subprocess.Popen([os.environ.get("HARD_BIN", "target/debug/hard"), "serve", path, "--allow-ros"])
    try:
        assert client.wait_for_service(timeout_sec=6)
        msg = LaserScan(range_min=0.1, range_max=10., angle_increment=0.1,
                        ranges=[float("inf"), 0.5, 11.0])
        msg.header.frame_id = "laser"
        for _ in range(40):
            msg.header.stamp = node.get_clock().now().to_msg()
            pub.publish(msg)
            time.sleep(0.03)
            state = query()
            if state["sample_available"]:
                break
        assert state["channels"]["ranges"]["values"] == [None, 0.5, None]
        time.sleep(.3)
        assert "channels" not in query()
        msg.header.frame_id = "wrong"
        msg.header.stamp = node.get_clock().now().to_msg()
        pub.publish(msg)
        time.sleep(.1)
        assert query()["last_error"]["error"] == "INVALID_SCAN"
        print("PASS LaserScan range, expiry, frame")
    finally:
        proc.terminate()
        proc.wait(timeout=6)
        node.destroy_node()
        rclpy.shutdown()
