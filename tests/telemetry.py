"""End-to-end test of three independent definitions with no physical hardware."""
import json
import math
import os
import signal
import sys
import time

import rclpy
from std_msgs.msg import Bool, Float64, String
from std_srvs.srv import SetBool, Trigger

rclpy.init()
node = rclpy.create_node("telemetry_test")
states, calls, values, errors = [], [], [], []
node.create_subscription(String, "/demo/state", lambda m: states.append(json.loads(m.data)), 10)
node.create_subscription(String, "/demo/errors", lambda m: errors.append(json.loads(m.data)), 10)
node.create_subscription(Float64, "/demo/reversed", lambda m: values.append(m.data), 10)
blocked = node.create_publisher(Bool, "/demo/blocked", 10)
fault = node.create_publisher(String, "/demo/fault", 10)


def until(predicate):
    end = time.monotonic() + 6
    while not predicate():
        assert time.monotonic() < end, (states[-1:], calls, errors[-1:])
        rclpy.spin_once(node, timeout_sec=0.04)


def backend(req, res):
    calls.append(req.data)
    res.success = True
    return res


def call(client, req):
    future = client.call_async(req)
    until(future.done)
    return future.result()


node.create_service(SetBool, "/backend/set", backend)
driver = node.create_client(SetBool, "/demo/set")
status = node.create_client(Trigger, "/demo/display_status")
power = node.create_client(SetBool, "/sim/power")
assert power.wait_for_service(timeout_sec=6)
on = call(power, SetBool.Request(data=True))
assert on.success and json.loads(on.message)["state"] == "READY"
off = call(power, SetBool.Request(data=False))
assert off.success and json.loads(off.message)["signal_id"] == 10
assert driver.wait_for_service(timeout_sec=6)
until(lambda: values and states and states[-1].get("derived_state") == "HOT" and "HIGH_ANGLE" in states[-1]["active_events"])
assert math.isclose(values[-1], math.pi/12)
assert math.isclose(states[-1]["fields"]["angle"], 90)
until(lambda: blocked.get_subscription_count() and fault.get_subscription_count())
start = SetBool.Request(data=True)
assert call(driver, start).message == "MISSING_START_INPUT"
blocked.publish(Bool(data=False))
time.sleep(0.1)
assert call(driver, start).success
time.sleep(0.6)
assert call(driver, start).message == "MISSING_START_INPUT"
blocked.publish(Bool(data=True))
until(lambda: any(e.get("error") == "INTERLOCK" for e in errors))
blocked.publish(Bool(data=False))
assert call(driver, start).message == "START_INHIBITED"
assert call(driver, SetBool.Request(data=False)).success
assert calls == [True, False]
fault.publish(String(data="[BUSY] fixture"))
until(lambda: any(e.get("code") == 7 and e["error"] == "DEVICE_BUSY" for e in errors))
os.kill(int(sys.argv[1]), signal.SIGTERM)
until(lambda: states[-1]["state"] == "UNAVAILABLE" and not states[-1]["fields"])
snapshot = json.loads(call(status, Trigger.Request()).message)
assert not snapshot["active_events"] and not snapshot["sample_available"]
assert snapshot["derived_state"] == "UNKNOWN"
angle = node.create_publisher(Float64, "/demo/degrees", 10)
until(lambda: angle.get_subscription_count())
for value, high in [(82., True), (80., True), (79., False), (82., False), (85., True)]:
    angle.publish(Float64(data=value))
    until(lambda: states[-1]["fields"].get("angle") == value)
    assert ("HIGH_ANGLE" in states[-1]["active_events"]) == high
node.destroy_node()
rclpy.shutdown()
print("PASS channel SDK, two-device relay, mappings, events, interlock, expiry, classification")
