"""Exercise a simulated upstream in an isolated, randomized namespace."""
import json
import time

import rclpy
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger

rclpy.init()
node = rclpy.create_node("flow_test")
calls = []


def upstream(req, res):
    calls.append(req.data)
    if len(calls) == 3:
        time.sleep(0.6)
    res.success = True
    return res


node.create_service(SetBool, "/backend/set", upstream)
fault = node.create_publisher(String, "/error", 10)
driver = node.create_client(SetBool, "/demo/set")
status = node.create_client(Trigger, "/demo/status")


def request(client, req):
    future = client.call_async(req)
    rclpy.spin_until_future_complete(node, future, timeout_sec=4)
    assert future.done()
    return future.result()


assert driver.wait_for_service(timeout_sec=6)
assert status.wait_for_service(timeout_sec=6)
start = SetBool.Request(data=True)
stop = SetBool.Request(data=False)
assert request(driver, start).success
for _ in range(40):
    fault.publish(String(data="simulated failure"))
    time.sleep(0.05)
    state = json.loads(request(status, Trigger.Request()).message)
    if state["start_inhibited"]:
        break
assert state["start_inhibited"]
assert request(driver, start).message == "START_INHIBITED"
assert request(driver, stop).success
assert request(driver, stop).message == "driver acknowledgement unknown"
assert request(driver, stop).message == "RECONCILIATION_REQUIRED"
assert calls == [True, False, False]
node.destroy_node()
rclpy.shutdown()
print("PASS start, error inhibition, stop, late acknowledgement, no replay")
