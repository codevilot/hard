"""Run only against the randomly named synthetic fixture in ros_server.sh."""
import json
import time

import rclpy
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger

rclpy.init()
node = rclpy.create_node("bench_failure_test")
events = []
node.create_subscription(String, "/bench/errors", lambda m: events.append(json.loads(m.data)), 10)
power = node.create_client(SetBool, "/bench/power")
reset = node.create_client(Trigger, "/bench/reset")
assert power.wait_for_service(timeout_sec=6) and reset.wait_for_service(timeout_sec=6)
limit = time.monotonic() + 4
while node.count_publishers("/bench/errors") != 1:
    assert time.monotonic() < limit
    rclpy.spin_once(node, timeout_sec=0.1)


def rejected(future):
    rclpy.spin_until_future_complete(node, future, timeout_sec=5)
    assert future.done() and not future.result().success
    assert future.result().message.startswith("{"), future.result().message
    return json.loads(future.result().message)


denial = rejected(power.call_async(SetBool.Request(data=True)))
assert denial["state"] == "FAULT" and denial["reconciliation_required"]
assert denial["hooks"][0]["raw"] == -7 and denial["hooks"][0]["label"] == "SUPPLY_DENIED"
assert denial["hooks"][1]["operation"] == "cancel"
result = rejected(reset.call_async(Trigger.Request()))
assert result["request_error"] == "MANUAL_RECONCILIATION_REQUIRED"
limit = time.monotonic() + 3
while not events:
    assert time.monotonic() < limit
    rclpy.spin_once(node, timeout_sec=0.1)
assert events[0]["error"] == "POWER_ON_UNCONFIRMED"
print("PASS rejected power, raw error, cancel hook, blocked reset")
node.destroy_node()
rclpy.shutdown()
