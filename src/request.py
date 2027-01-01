"""One ROS request. Never start a supervisor, manufacture permission or resend."""
import json
import math
import signal
import sys
import time
import uuid

import rclpy
from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory as Follow
from diagnostic_msgs.msg import DiagnosticArray
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import SetBool
from trajectory_msgs.msg import JointTrajectoryPoint


class Request:
    def __init__(self, node, plan, command):
        self.node, self.plan, self.cmd = node, plan, command
        self.spec = plan["control"]
        self.endpoint = command["endpoint"]
        self.age = self.spec["age_ms"] / 1000
        self.op = command["operation"]
        self.motion = self.op == "move"
        self.grant_until = self.sample_until = 0
        self.position = None
        self.fault = None
        self.sent = False
        self.stamp_ns = 0
        self.initial = None
        self.bounds = None
        node.create_subscription(DiagnosticArray, self.spec["supervisor"], self.authority, 1)
        if self.spec["fault_topic"]:
            node.create_subscription(String, self.spec["fault_topic"], self.on_fault, 10)
        if self.motion:
            node.create_subscription(JointState, plan["source"]["topic"], self.feedback,
                                     qos_profile_sensor_data)
            self.client = ActionClient(node, Follow, self.endpoint)
        else:
            self.client = node.create_client(SetBool, self.endpoint)

    def on_fault(self, _msg):
        self.fault = "DRIVER_FAULT"

    def deadline(self, msg):
        stamp = msg.header.stamp
        elapsed = (self.node.get_clock().now().nanoseconds - stamp.sec * 10**9 - stamp.nanosec) / 1e9
        return time.monotonic() + self.age - elapsed if 0 <= elapsed < self.age else 0

    def authority(self, msg):
        records = [s for s in msg.status if s.hardware_id == self.node.get_name()]
        if not records:
            return
        if self.sent and time.monotonic() >= self.grant_until:
            self.fault = "SUPERVISION_LOST"
        self.grant_until = 0
        s = records[0]
        fields = {v.key: v.value for v in s.values}
        if (len(records) != 1 or len(fields) != len(s.values) or s.name != self.endpoint
                or s.level != b'\x00' or s.message != "GRANTED"
                or fields.get("device") != self.plan["device"] or fields.get("operation") != self.op):
            self.fault = "CONTROL_NOT_OWNED"
            return
        if self.cmd["identity"] and any(fields.get(key) != self.cmd[key] for key in ("identity","scope","instance")):
            self.fault = "DEVICE_MISMATCH"
            return
        if self.motion:
            try:
                low, high, target = (float(fields[k]) for k in ("lower", "upper", "target_rad"))
                if (fields.get("joint") != self.cmd["joint"] or target != self.cmd["target_rad"]
                        or not all(map(math.isfinite, (low, high))) or not low < target < high
                        or self.bounds not in (None, (low, high))):
                    raise ValueError
                self.bounds = (low, high)
            except (ValueError, KeyError):
                self.fault = "INVALID_MOTION_GRANT"
                return
        self.grant_until = self.deadline(msg)
        if not self.grant_until:
            self.fault = "STALE_GRANT"

    def feedback(self, msg):
        if self.sent and time.monotonic() >= self.sample_until:
            self.fault = "FEEDBACK_LOST"
        self.sample_until = 0
        data = dict(zip(msg.name, msg.position))
        if (len(msg.name) != len(msg.position) or len(data) != len(msg.name)
                or not all(k in data and math.isfinite(data[k]) for k in self.plan["joints"])):
            self.fault = "INVALID_JOINT_FRAME"
            return
        self.position = data[self.cmd["joint"]]
        self.sample_until = self.deadline(msg)
        stamp = msg.header.stamp
        self.stamp_ns = stamp.sec * 10**9 + stamp.nanosec
        if self.initial is not None and (not self.in_bounds()
                or abs(self.position - self.initial) > self.spec["max_step"] + self.spec["tolerance"]):
            self.fault = "POSITION_LIMIT"

    def in_bounds(self):
        return self.bounds is not None and self.bounds[0] <= self.position <= self.bounds[1]

    def ready(self):
        now = time.monotonic()
        if self.fault or now >= self.grant_until or self.node.count_publishers(self.spec["supervisor"]) != 1:
            return False
        if not self.motion:
            return self.client.service_is_ready() and self.node.count_services(self.endpoint) == 1
        return (now < self.sample_until and self.in_bounds() and
                self.node.count_publishers(self.plan["source"]["topic"]) == 1 and
                self.client.server_is_ready() and all(
                    self.node.count_services(self.endpoint + "/_action/" + k) == 1
                    for k in ("send_goal", "get_result", "cancel_goal")))

    def spin(self):
        rclpy.spin_once(self.node, timeout_sec=0.01)

    def wait_reply(self, future, seconds):
        # Keep listening after a revocation to recover a late goal handle for cancellation.
        deadline = time.monotonic() + seconds
        while not future.done() and time.monotonic() < deadline:
            self.spin()
            if not self.ready():
                self.fault = self.fault or "SUPERVISION_LOST"
        if not future.done():
            raise RuntimeError("ACK_UNKNOWN")
        return future.result()

    def run(self):
        deadline = time.monotonic() + 5
        while not self.ready():
            if self.fault or time.monotonic() >= deadline:
                raise RuntimeError(self.fault or "PREFLIGHT_FAILED")
            self.spin()
        if not self.motion:
            self.sent = True
            reply = self.wait_reply(self.client.call_async(SetBool.Request(data=self.op == "start")), 25)
            if not reply.success:
                raise RuntimeError("DRIVER_REJECTED: " + reply.message)
            if self.fault or not self.ready():
                raise RuntimeError(self.fault or "SUPERVISION_LOST")
            return "DRIVER_ACCEPTED"
        target = self.cmd["target_rad"]
        delta = abs(self.position - target)
        if not self.spec["tolerance"] < delta <= self.spec["max_step"]:
            raise RuntimeError("STEP_OUTSIDE_LIMIT")
        self.initial = self.position
        goal = Follow.Goal()
        goal.trajectory.joint_names = [self.cmd["joint"]]
        point = JointTrajectoryPoint(positions=[target])
        sec, ms = divmod(self.spec["duration_ms"], 1000)
        point.time_from_start.sec = sec
        point.time_from_start.nanosec = ms * 1000000
        goal.trajectory.points = [point]
        if not self.ready():
            raise RuntimeError("PREFLIGHT_FAILED")
        self.sent = True
        handle = self.wait_reply(self.client.send_goal_async(goal), 3)
        if not handle.accepted:
            raise RuntimeError("GOAL_REJECTED")
        try:
            result = handle.get_result_async()
            end = time.monotonic() + self.spec["duration_ms"] / 1000 + 5
            while not result.done():
                if not self.ready() or time.monotonic() >= end:
                    raise RuntimeError(self.fault or "MOTION_UNCONFIRMED")
                self.spin()
            reply = result.result()
        except Exception:
            cancel = handle.cancel_goal_async()
            self.wait_reply(cancel, 2)
            raise
        if (reply.status != GoalStatus.STATUS_SUCCEEDED or reply.result.error_code != 0
                or not self.ready()):
            raise RuntimeError(self.fault or "MOTION_UNCONFIRMED")
        result_ns = self.node.get_clock().now().nanoseconds
        end = time.monotonic() + self.age
        while self.stamp_ns <= result_ns and time.monotonic() < end and self.ready():
            self.spin()
        if (not self.ready() or self.stamp_ns <= result_ns
                or abs(self.position - target) > self.spec["tolerance"]):
            raise RuntimeError("TARGET_UNCONFIRMED")
        return "TARGET_OBSERVED"


def main():
    plan, cmd = map(json.loads, sys.argv[1:])
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("hard_request_" + uuid.uuid4().hex, use_global_arguments=False)
    try:
        request = Request(node, plan, cmd)

        def interrupt(*_):
            request.fault = "INTERRUPTED"

        signal.signal(signal.SIGINT, interrupt)
        signal.signal(signal.SIGTERM, interrupt)
        print(json.dumps(dict(cmd, session=node.get_name())), file=sys.stderr, flush=True)
        try:
            outcome = request.run()
            print(json.dumps(dict(cmd, outcome=outcome, sent=True)))
        except Exception as exc:
            print(json.dumps(dict(cmd, error=str(exc), sent=request.sent,
                                  reconciliation_required=request.sent)))
            return 1
        return 0
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


sys.exit(main())
