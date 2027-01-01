"""Position-only trajectory simulator with no driver, SDK or outgoing goals."""

import os
import signal
import json
import math
import sys
import threading
import time

os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
for key in (
    "ROS_STATIC_PEERS",
    "ROS_DISCOVERY_SERVER",
    "CYCLONEDDS_URI",
    "FASTDDS_DEFAULT_PROFILES_FILE",
):
    os.environ.pop(key, None)
import rclpy
from rclpy.signals import SignalHandlerOptions
from control_msgs.action import FollowJointTrajectory as Follow
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor, ExternalShutdownException
from rclpy.node import Node


class Simulator(Node):
    def __init__(self, spec):
        super().__init__("hard_sim_" + spec["device"], use_global_arguments=False)
        self.axes = spec["server"]["simulation"]
        self.positions = {k: v[0] for k, v in self.axes.items()}
        self.busy = threading.Lock()
        self.action = ActionServer(
            self,
            Follow,
            spec["server"]["endpoints"]["simulate"],
            self.execute,
            goal_callback=self.accept,
            cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=ReentrantCallbackGroup(),
        )

    def valid(self, goal):
        t = goal.trajectory
        if (
            len(t.joint_names) != len(self.axes)
            or set(t.joint_names) != self.axes.keys()
            or not 1 <= len(t.points) <= 256
            or t.header.frame_id
            or t.header.stamp.sec
            or t.header.stamp.nanosec
            or goal.path_tolerance
            or goal.goal_tolerance
            or goal.component_path_tolerance
            or goal.component_goal_tolerance
            or goal.goal_time_tolerance.sec
            or goal.goal_time_tolerance.nanosec
            or goal.multi_dof_trajectory.points
            or goal.multi_dof_trajectory.joint_names
        ):
            return False
        prev = self.positions
        last = 0
        for p in t.points:
            stamp = p.time_from_start
            ns = stamp.sec * 10**9 + stamp.nanosec
            if (
                p.velocities
                or p.effort
                or p.accelerations
                or len(p.positions) != len(self.axes)
                or stamp.nanosec >= 10**9
                or ns - last < 20_000_000
                or ns > 60_000_000_000
            ):
                return False
            values = dict(zip(t.joint_names, p.positions))
            for k, v in values.items():
                _, lo, hi, speed = self.axes[k]
                if (
                    not lo <= v <= hi
                    or not math.isfinite(v - prev[k])
                    or 1.5e9 * abs(v - prev[k]) / (ns - last) > speed
                ):
                    return False
            last, prev = ns, values
        return True

    def accept(self, goal):
        if not self.busy.acquire(False):
            return GoalResponse.REJECT
        if self.valid(goal):
            return GoalResponse.ACCEPT
        self.busy.release()
        return GoalResponse.REJECT

    def execute(self, handle):
        result = Follow.Result()
        try:
            t = handle.request.trajectory
            start = time.monotonic_ns()
            last = 0
            for p in t.points:
                initial = [self.positions[k] for k in t.joint_names]
                end = p.time_from_start.sec * 10**9 + p.time_from_start.nanosec
                while True:
                    if shutdown.is_set():
                        handle.abort()
                        result.error_code = Follow.Result.INVALID_GOAL
                        return result
                    if handle.is_cancel_requested:
                        handle.canceled()
                        return result
                    elapsed = min(time.monotonic_ns() - start, end)
                    x = (elapsed - last) / (end - last)
                    blend = x * x * (3 - 2 * x)
                    values = [a + (b - a) * blend for a, b in zip(initial, p.positions)]
                    self.positions.update(zip(t.joint_names, values))
                    f = Follow.Feedback()
                    f.header.stamp = self.get_clock().now().to_msg()
                    f.joint_names = t.joint_names
                    for part in (f.actual, f.desired, f.error):
                        part.time_from_start.sec, part.time_from_start.nanosec = divmod(
                            elapsed, 10**9
                        )
                    f.actual.positions = f.desired.positions = values
                    f.error.positions = [0.0] * len(values)
                    handle.publish_feedback(f)
                    if elapsed == end:
                        break
                    time.sleep(min(0.02, (end - elapsed) / 1e9))
                last = end
            if handle.is_cancel_requested:
                handle.canceled()
            else:
                handle.succeed()
            return result
        finally:
            self.busy.release()


shutdown = threading.Event()
for sig in (signal.SIGTERM, signal.SIGINT):
    signal.signal(sig, lambda *_: shutdown.set())
rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
node = Simulator(json.loads(sys.argv[3]))
executor = MultiThreadedExecutor(num_threads=3)
executor.add_node(node)
try:
    while not shutdown.is_set():
        executor.spin_once(timeout_sec=0.05)
except (KeyboardInterrupt, ExternalShutdownException):
    pass
finally:
    executor.shutdown()
    node.destroy_node()
    rclpy.try_shutdown()
