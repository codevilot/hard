"""Integration check for the synthetic bench server in a private ROS domain."""
import json
import math
import time

import rclpy
from control_msgs.action import FollowJointTrajectory as Follow
from action_msgs.msg import GoalStatus
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger
from rclpy.action import ActionClient


def wait(future):
    rclpy.spin_until_future_complete(node, future, timeout_sec=5)
    assert future.done(), "response timeout"
    return future.result()


def service(name, value=None):
    kind = Trigger if value is None else SetBool
    c = node.create_client(kind, "/bench/" + name)
    assert c.wait_for_service(timeout_sec=6), name
    result = wait(c.call_async(kind.Request() if value is None else kind.Request(data=value)))
    assert result.success, result.message
    return json.loads(result.message)


def move(value, ms):
    goal = Follow.Goal()
    point = JointTrajectoryPoint(positions=[value])
    point.time_from_start.sec, remainder = divmod(ms, 1000)
    point.time_from_start.nanosec = remainder * 1000000
    goal.trajectory.joint_names = ["wrist"]
    goal.trajectory.points = [point]
    return wait(action.send_goal_async(goal, feedback_callback=lambda m: feedback.append(m.feedback)))


def until(test):
    end = time.monotonic() + 3
    while not test():
        assert time.monotonic() < end, "topic timeout"
        rclpy.spin_once(node, timeout_sec=0.1)


rclpy.init()
node = rclpy.create_node("bench_test")
action = ActionClient(node, Follow, "/bench/trajectory")
states, errors, joints, feedback = [], [], [], []
node.create_subscription(String, "/bench/state", lambda m: states.append(json.loads(m.data)), 10)
node.create_subscription(String, "/bench/errors", lambda m: errors.append(json.loads(m.data)), 10)
node.create_subscription(JointState, "/bench/joints", joints.append, 10)
assert action.wait_for_server(timeout_sec=6)
assert service("status")["state"] == "CONNECTED"
assert not move(0.001, 500).accepted
assert service("power", True)["state"] == "READY"
until(lambda: joints and states)
assert joints[-1].name == ["wrist"]
assert not move(0.5, 500).accepted
assert not move(0.005, 100).accepted
first = move(0.001, 400)
assert first.accepted
assert wait(first.get_result_async()).status == GoalStatus.STATUS_SUCCEEDED
until(lambda: feedback)
assert feedback[-1].joint_names == ["wrist"]
assert math.isclose(feedback[-1].actual.positions[0], 0.001)
until(lambda: math.isclose(joints[-1].position[0], 0.001))
print("PASS power, state, ordered joints, readiness, bounds, speed, move")
second = move(0.006, 2000)
assert second.accepted
time.sleep(0.2)
assert not move(0.0011, 300).accepted
assert wait(second.cancel_goal_async()).goals_canceling
assert wait(second.get_result_async()).status == GoalStatus.STATUS_CANCELED
until(lambda: errors)
assert errors[-1]["motion"] == "CANCELED_STATIONARY", errors[-1]
assert service("status")["state"] == "FAULT"
assert service("reset")["state"] == "CONNECTED"
assert service("cancel")["state"] == "CONNECTED"
assert service("power", False)["signal"] == "POWER_OFF"
print("PASS busy, verified cancel, fault publication, reset and off")
node.destroy_node()
rclpy.shutdown()
