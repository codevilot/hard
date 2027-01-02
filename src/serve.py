"""Embedded by the CLI. Only Rust-validated, fixed ROS types and operations."""
from concurrent.futures import ThreadPoolExecutor
import json
import math
import queue
import signal
import subprocess
import sys
import threading
import time

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor, ExternalShutdownException
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty, String
from std_srvs.srv import SetBool, Trigger


class Session:
    """One persistent, supervised worker. Never load an SDK in a ROS callback."""

    def __init__(self, exe, path, move, notify):
        args = [exe, "session", path, "--allow-native"]
        if move:
            args.append("--execute")
        args.append("--allow-power")
        self.process = subprocess.Popen(args, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                        text=True, bufsize=1)
        self.replies = queue.Queue()
        self.notify = notify
        self.broken = False
        self.write_lock = threading.Lock()
        threading.Thread(target=self.read, daemon=True).start()

    def read(self):
        try:
            for line in self.process.stdout:
                frame = json.loads(line)
                if frame["event"] in ("fault", "diagnostics"):
                    self.notify(frame)
                else:
                    self.replies.put(frame)
        finally:
            self.broken = True
            self.replies.put(None)

    def send(self, line):
        with self.write_lock:
            if self.broken:
                raise RuntimeError("session lost")
            self.process.stdin.write(line + "\n")
            self.process.stdin.flush()

    def call(self, command):
        self.send(command)
        return self.reply(command)

    def reply(self, command):
        try:
            frame = self.replies.get(timeout=9)
        except queue.Empty:
            self.broken = True
            raise RuntimeError("session response timed out") from None
        if frame is None or frame["event"] != command.split()[0]:
            self.broken = True
            raise RuntimeError("session reply missing or out of order")
        return frame

    def close(self):
        try:
            self.process.stdin.close()
            self.process.wait(timeout=9)
        except subprocess.TimeoutExpired:
            self.process.kill()
            self.process.wait()


class Server(Node):
    def __init__(self, exe, path, plan):
        super().__init__("hard_" + plan["device"], use_global_arguments=False)
        self.plan = plan
        self.interface = plan.get("interface", {})
        self.joint_input = self.interface.get("joint_input")
        hz = (self.joint_input or {}).get("joint_output_hz")
        self.joint_period_ns = 1_000_000_000 // hz if hz else 0
        self.next_joint_ns = 0
        self.monitored = False
        self.first_ms = self.interface.get("first_sample_ms")
        self.first_deadline = None
        self.accepted_stamp = None
        self.controller_topic = self.interface.get("controller_input")
        self.controller_at = None
        self.active_start = False
        self.stopping_driver = False
        self.history = []
        self.history_lock = threading.Lock()
        qos = self.interface.get("joint_qos")
        joint_qos = qos_profile_sensor_data
        if qos:
            from rclpy.qos import QoSProfile, ReliabilityPolicy
            joint_qos = QoSProfile(depth=qos["depth"], reliability=(
                ReliabilityPolicy.RELIABLE if qos["reliable"] else ReliabilityPolicy.BEST_EFFORT))
        self.ep = ep = plan["server"]["endpoints"]
        self.group = ReentrantCallbackGroup()
        self.busy = threading.Lock()
        self.polling = threading.Lock()
        self.session = None
        self.frame = {"state": "WAITING"}
        self.latest = None
        self.uncertain = False
        spec = plan["server"]["telemetry"]
        self.readonly = "lifecycle" not in plan
        self.flow = plan.get("lifecycle", {}).get("flow", {})
        self.start_inhibited = False
        self.driver_gate = threading.Lock()
        self.last_error = None
        self.outputs = {}
        self.move_lock = threading.Lock()
        self.moving = False
        self.interrupted = False
        self.age = plan.get("stale_ms", spec["freshness_ms"]) / 1000
        for key in ("errors", "state", "joints"):
            if key in ep:
                self.outputs[key] = self.create_publisher(
                    JointState if key == "joints" else String, ep[key], 10)
        self.telemetry = Telemetry(self, spec)
        if spec["sample_hz"]:
            self.create_timer(1 / spec["sample_hz"], lambda: self.read_sensor(exe, path))
        elif plan["source"]["kind"] == "ros2.laser_scan":
            from sensor_msgs.msg import LaserScan
            self.create_subscription(LaserScan, plan["source"]["topic"], self.scan, qos_profile_sensor_data)
        elif self.readonly:
            self.create_subscription(JointState, plan["source"]["topic"],
                                     self.receive, joint_qos)
        elif "client" in ep:
            self.upstream = self.create_client(SetBool, ep["client"], callback_group=self.group)
            self.create_subscription(JointState, plan["source"]["topic"],
                                     self.receive, joint_qos)
            self.create_subscription(String, plan["fault_topic"],
                                     self.driver_error, 10)
        else:
            self.session = Session(exe, path, "move" in ep, self.notify)
            try:
                self.notify(self.session.call("connect"))
                if self.frame["state"] != "CONNECTED":
                    raise RuntimeError("initial connection failed")
            except Exception:
                self.session.close()
                raise
            self.create_timer(min(1 / plan["server"]["rates"].get("joints", 20), self.age / 2), self.refresh)
            if request := self.interface.get("native_input"):
                self.create_subscription(Empty, request["topic"], self.read_position, 1)
        if self.controller_topic:
            from control_msgs.msg import JointTrajectoryControllerState
            self.create_subscription(JointTrajectoryControllerState, self.controller_topic,
                                     self.receive_controller, qos_profile_sensor_data)
        if self.joint_input:
            self.create_timer(self.age / 2, self.check_joint_timeout)
        for key in ("power", "driver", "reset", "status", "cancel"):
            if key in ep:
                self.create_service(SetBool if key in ("driver", "power") else Trigger,
                                    ep[key], self.handler(key), callback_group=self.group)
        for key, rate in plan["server"]["rates"].items():
            if key == "diagnostics":
                from diagnostic_msgs.msg import DiagnosticArray
                from rcl_interfaces.msg import IntegerRange, ParameterDescriptor
                self.diag_pub = self.create_publisher(DiagnosticArray, ep[key], 5)
                descriptor = ParameterDescriptor(integer_range=[
                    IntegerRange(from_value=1, to_value=rate, step=1)])
                self.declare_parameter("diagnostics_hz", rate, descriptor)
                self.diag_timer = self.create_timer(1.0 / rate, self.diagnostics)
                self.add_post_set_parameters_callback(self.apply_parameters)
            else:
                self.create_timer(1.0 / rate, lambda k=key: self.publish(k))
        if "move" in ep:
            from rclpy.action import ActionServer
            from control_msgs.action import FollowJointTrajectory
            self.action = ActionServer(self, FollowJointTrajectory, ep["move"],
                                       self.execute, goal_callback=self.goal,
                                       cancel_callback=self.cancel, callback_group=self.group)

    def apply_parameters(self, params):
        for param in params:
            if param.name == "diagnostics_hz":
                self.diag_timer.timer_period_ns = 1_000_000_000 // param.value

    def diagnostics(self):
        from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
        msg = DiagnosticArray()
        msg.header.stamp = self.get_clock().now().to_msg()
        s = json.loads(self.status())
        state = s["state"]
        level = DiagnosticStatus.OK
        if state in ("UNKNOWN", "FAULT") or s["start_inhibited"]:
            level = DiagnosticStatus.ERROR
        elif not s["sample_available"] or s["active_events"]:
            level = DiagnosticStatus.WARN
        fields = ["sample_available", "start_inhibited", "missing_inputs", "active_events", "last_error"]
        msg.status = [DiagnosticStatus(level=level, name=self.get_name(), hardware_id=self.plan["device"],
            message=state, values=[KeyValue(key=k, value=json.dumps(s[k])[:512]) for k in fields])]
        self.diag_pub.publish(msg)

    def read_sensor(self, exe, path):
        # Stateless C reads only. Charge worker startup and the entire read to freshness.
        stamp = self.get_clock().now().to_msg()
        try:
            child = subprocess.run([exe, "__worker", "observe", path, "--allow-native"],
                                   stdin=subprocess.DEVNULL, capture_output=True,
                                   timeout=self.age, check=True)
            data = json.loads(child.stdout)
            if (data["names"] != self.plan["joints"] or data["unit"] != "rad"
                    or data["device"] != self.plan["device"]):
                raise ValueError("sensor definition changed")
            msg = JointState(name=data["names"], position=data["positions"])
            msg.header.stamp = stamp
            self.receive(msg)
        except (OSError, ValueError, KeyError, TypeError, AssertionError, subprocess.SubprocessError) as exc:
            self.latest = None
            self.telemetry.joints(None)
            detail = {"error": "SENSOR_READ_FAILED", "reason": type(exc).__name__}
            if isinstance(exc, subprocess.CalledProcessError):
                detail["raw"] = exc.stderr[:512].decode(errors="replace").strip()
            if detail != self.last_error:
                self.error(detail)

    def driver_error(self, msg):
        if self.flow["inhibit_start"]:
            with self.driver_gate:
                self.start_inhibited = True
                if self.first_ms and self.active_start and not self.uncertain:
                    self.frame = dict(self.frame, state="FAULT")
        detail = {"source": "driver", "raw": msg.data}
        labels = self.plan["server"]["telemetry"]["labels"]
        tag, sep, _ = msg.data.partition("]")
        code = labels.get(tag[1:]) if sep and tag.startswith("[") else None
        if code is None:
            code = labels.get("*")
        if code is not None:
            detail.update(code=code, error=self.plan["lifecycle"]["errors"][str(code)])
        self.error(detail)

    def error(self, detail):
        with self.history_lock:
            self.last_error = detail
            self.history.append(dict(at_ns=self.get_clock().now().nanoseconds,
                                     detail=json.dumps(detail, ensure_ascii=False)[:512]))
            del self.history[:-16]
        if "errors" in self.outputs:
            self.outputs["errors"].publish(String(data=json.dumps(detail)))

    def notify(self, frame):
        self.sample_time = time.monotonic()
        self.sample_stamp = self.get_clock().now().to_msg()
        self.frame = frame
        if self.session:
            self.telemetry.joints(self.sample())
        if frame.get("error") and (frame["event"] != "status" or self.last_error is None):
            self.error(frame)

    def read_position(self, _request):
        if self.frame.get("state") == "READY" and self.refresh():
            self.publish("joints")

    def refresh(self):
        if self.session.broken or self.uncertain:
            self.frame = {"state": "UNKNOWN", "error": "SESSION_LOST"}
            if self.last_error != self.frame:
                self.error(self.frame)
            return
        with self.polling:
            if self.busy.locked():
                return
            try:
                self.notify(self.session.call("status"))
                return True
            except (RuntimeError, OSError) as exc:
                self.lost(exc)

    def reserve(self):
        # Never queue a command behind another command. An idle snapshot may
        # finish first, within one freshness window, without causing spurious BUSY.
        if not self.busy.acquire(False):
            return False
        if not self.polling.acquire(timeout=self.age):
            self.busy.release()
            return False
        self.polling.release()
        if self.uncertain or (self.session and self.session.broken):
            self.busy.release()
            return False
        return True

    def lost(self, exc):
        with self.driver_gate:
            self.first_deadline = None
            self.monitored = False
        self.uncertain = True
        self.latest = None
        self.frame = {"state": "UNKNOWN", "error": str(exc)}
        self.error(self.frame)

    def scan(self, msg):
        spec = self.plan["channels"]["ranges"]
        self.latest = None
        if (msg.header.frame_id != spec["frame"] or len(msg.ranges) != spec["count"]
                or not all(math.isfinite(x) for x in (msg.range_min, msg.range_max,
                                                      msg.angle_min, msg.angle_increment))
                or not 0 <= msg.range_min < msg.range_max or msg.angle_increment == 0):
            self.error({"error": "INVALID_SCAN"})
            return
        self.latest = (time.monotonic(), msg)

    def receive(self, msg):
        if len(msg.name) != len(msg.position) or len(set(msg.name)) != len(msg.name):
            self.latest = None
            self.telemetry.joints(None)
            self.error({"error": "INVALID_JOINT_FRAME"})
            return
        values = dict(zip(msg.name, msg.position))
        names = self.plan["joints"]
        if not all(n in values and math.isfinite(values[n]) for n in names):
            self.latest = None
            self.telemetry.joints(None)
            self.error({"error": "MISSING_OR_INVALID_JOINT"})
            return
        self.latest = (time.monotonic(), JointState(header=msg.header, name=names,
                                                   position=[values[n] for n in names]))

        sample = self.sample()
        self.telemetry.joints(sample)
        if self.joint_input and sample is not None:
            with self.driver_gate:
                self.confirm_feedback()
                self.monitored = not self.stopping_driver
            for key in self.joint_input["publish"]:
                if key == "joints" and self.joint_period_ns:
                    # Anchor to the first fresh sample. Skip missed slots, never replay.
                    now = time.monotonic_ns()
                    if now < self.next_joint_ns:
                        continue
                    due = self.next_joint_ns or now
                    slots = (now - due) // self.joint_period_ns + 1
                    self.next_joint_ns = due + slots * self.joint_period_ns
                self.publish(key)

    def receive_controller(self, msg):
        axes = self.plan["controller_joints"]
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        delta = self.get_clock().now().nanoseconds - stamp
        with self.driver_gate:
            if not self.active_start or self.uncertain:
                return
            if (stamp <= self.accepted_stamp or not 0 <= delta <= self.age * 1e9
                    or len(msg.joint_names) != len(axes) or set(msg.joint_names) != set(axes)
                    or len(msg.feedback.positions) != len(axes)
                    or not all(math.isfinite(v) for v in msg.feedback.positions)):
                self.controller_at = None
                return
            self.controller_at = time.monotonic() - delta * 1e-9
            self.confirm_feedback()

    def controller_fresh(self):
        return not self.controller_topic or (self.controller_at is not None and
                time.monotonic() - self.controller_at <= self.age)

    def confirm_feedback(self):
        if (self.first_deadline is None or time.monotonic() >= self.first_deadline
                or not self.controller_fresh() or self.uncertain):
            return
        sample = self.sample()
        if not sample:
            return
        stamp = sample.header.stamp
        if stamp.sec * 10**9 + stamp.nanosec <= self.accepted_stamp:
            return
        self.first_deadline = None
        if not self.start_inhibited:
            self.frame = dict(self.frame, state="FEEDBACK_ACTIVE")

    def check_joint_timeout(self):
        if self.uncertain:
            return
        with self.driver_gate:
            if self.first_deadline is not None:
                if time.monotonic() < self.first_deadline:
                    return
                self.first_deadline = None
                reason = "STARTUP_TIMEOUT"
            elif self.monitored and self.sample() is None:
                reason = self.joint_input["error"]
            elif self.monitored and self.active_start and not self.controller_fresh():
                reason = "CONTROLLER_NOT_READY"
            else:
                return
            self.monitored = False
            if self.joint_input["inhibit_start"]:
                self.start_inhibited = True
                if self.first_ms:
                    self.frame = dict(self.frame, state="FAULT")
            source = self.controller_topic if reason == "CONTROLLER_NOT_READY" else self.joint_input["topic"]
            self.error({"error": reason, "source": source})
        self.telemetry.joints(None)

    def sample(self):
        if self.session:
            if ("joints" not in self.outputs or self.busy.locked() or self.session.broken or self.frame["state"] != "READY"
                    or time.monotonic() - self.sample_time > self.age):
                return None
            value = self.frame.get("position")
            if value is None:
                return None
            sample = JointState(name=self.plan["joints"], position=[value])
            sample.header.stamp = self.sample_stamp
            return sample
        latest = self.latest
        if latest is None or time.monotonic() - latest[0] > self.age:
            return None
        stamp = latest[1].header.stamp
        delta = self.get_clock().now().nanoseconds - stamp.sec * 10**9 - stamp.nanosec
        return latest[1] if 0 <= delta <= self.age * 1e9 else None

    def status(self):
        sample = self.sample()
        available = sample is not None
        frame = self.frame
        if self.readonly:
            frame = {"state": "FRESH" if available else "UNAVAILABLE"}
        if available and self.plan["source"]["kind"] == "ros2.laser_scan":
            stamp = sample.header.stamp
            frame["stamp_ns"] = stamp.sec * 10**9 + stamp.nanosec
            frame["channels"] = {"ranges": dict(self.plan["channels"]["ranges"],
                angle_min_rad=sample.angle_min, angle_increment_rad=sample.angle_increment,
                values=[v if sample.range_min <= v <= sample.range_max else None for v in sample.ranges])}
        with self.history_lock:
            history = list(self.history)
        return json.dumps(dict(frame, error_history=history, busy=self.busy.locked(), sample_available=available,
                               **self.telemetry.snapshot(), last_error=self.last_error))

    def publish(self, key):
        msg = String(data=self.status()) if key == "state" else self.sample()
        if msg is not None:
            self.outputs[key].publish(msg)

    def forward(self, start, target=None):
        procedure = self.interface.get("procedures", {}).get(target)
        if procedure:
            start = procedure["argument"]
        event = "start" if start else "stop"
        rule = self.flow["requests"].get(event, {"discover_ms": 1000, "reply_ms": 8000})
        if not self.upstream.wait_for_service(timeout_sec=rule["discover_ms"] / 1000):
            return False, "driver unavailable"
        if self.count_services(self.ep["client"]) != 1 or self.count_services(self.ep["driver"]) != 1:
            return False, "expected unique service endpoints"
        done = threading.Event()
        with self.driver_gate:
            if procedure and procedure["guard"] and self.frame["state"] != procedure["guard"]:
                return False, "STATE_MISMATCH"
            if start and self.start_inhibited:
                return False, "START_INHIBITED"
            if start and self.stopping_driver and self.sample() is not None:
                return False, "STOP_UNCONFIRMED"
            if start and self.active_start:
                return False, "START_PENDING" if self.first_deadline else "ALREADY_STARTED"
            if start and self.telemetry.missing():
                return False, "MISSING_START_INPUT"
            future = self.upstream.call_async(SetBool.Request(data=start))
        future.add_done_callback(lambda _: done.set())
        if not done.wait(rule["reply_ms"] / 1000) or future.cancelled():
            self.upstream.remove_pending_request(future)
            raise RuntimeError("driver acknowledgement unknown")
        reply = future.result()
        with self.driver_gate:
            self.frame = {"state": "ACCEPTED" if reply.success else "REJECTED",
                          "requested": "start" if start else "stop", "message": reply.message}
            if procedure:
                policy = procedure["success" if reply.success else "failure"]
                self.frame.update(state=policy["state"], procedure=target)
                if self.first_ms and reply.success:
                    self.controller_at = None
                    self.active_start = start
                    self.stopping_driver = not start
                    self.monitored = False
                    self.accepted_stamp = self.get_clock().now().nanoseconds
                    self.first_deadline = time.monotonic() + self.first_ms / 1000 if start else None
                    if start and self.start_inhibited:
                        self.frame["state"] = "FAULT"
                if policy["message"] is not None:
                    return reply.success, policy["message"]
        return reply.success, reply.message

    def handler(self, key):
        def callback(request, response):
            if key == "status":
                response.success = True
                response.message = self.status()
                return response
            if self.uncertain:
                response.message = "RECONCILIATION_REQUIRED"
                return response
            if self.count_services(self.ep[key]) != 1:
                response.message = "AMBIGUOUS_SERVICE"
                return response
            if not self.reserve():
                response.message = "BUSY"
                return response
            try:
                if self.uncertain:
                    response.message = "RECONCILIATION_REQUIRED"
                    return response
                target = None
                branches = self.interface.get("branches", {})
                if branches and key in ("driver", "power"):
                    target = branches["true" if request.data else "false"]
                if key == "driver":
                    response.success, response.message = self.forward(request.data, target)
                    if not response.success:
                        self.error({"error": response.message, "request": key})
                else:
                    command = ("power-on" if request.data else "power-off") if key == "power" else key
                    if target:
                        command = target.split(".", 1)[1].replace("_", "-")
                    frame = self.session.call(command)
                    self.notify(frame)
                    response.success = not frame["error"] and not frame["request_error"]
                    response.message = json.dumps(frame)
            except Exception as exc:
                self.lost(exc)
                response.success = False
                response.message = str(exc)
            finally:
                self.busy.release()
            return response
        return callback

    def goal(self, goal):
        from rclpy.action import GoalResponse
        t = goal.trajectory
        rule = self.plan["motion"]
        if (t.joint_names != [rule["joint"]] or len(t.points) != 1 or
                t.header.stamp.sec or t.header.stamp.nanosec or t.header.frame_id or
                goal.multi_dof_trajectory.points or goal.multi_dof_trajectory.joint_names or
                goal.path_tolerance or goal.goal_tolerance or goal.component_path_tolerance or
                goal.component_goal_tolerance or goal.goal_time_tolerance.sec or
                goal.goal_time_tolerance.nanosec):
            return GoalResponse.REJECT
        point = t.points[0]
        duration = point.time_from_start
        ms = duration.sec * 1000 + duration.nanosec // 1000000
        if (len(point.positions) != 1 or point.velocities or point.accelerations or point.effort
                or duration.nanosec >= 10**9 or duration.nanosec % 1000000 or not 100 <= ms <= 5000
                or not self.reserve()):
            return GoalResponse.REJECT
        pos = self.frame.get("position")
        target = point.positions[0]
        if (time.monotonic() - self.sample_time > self.age or self.frame["state"] != "READY" or pos is None or self.session.broken or self.uncertain
                or not rule["lower"] <= target <= rule["upper"]
                or not 0 < abs(target - pos) <= rule["max_step"]
                or 1500 * abs(target - pos) / ms > rule["max_speed"]):
            self.busy.release()
            return GoalResponse.REJECT
        with self.move_lock:
            self.interrupted = False
            self.moving = True
        return GoalResponse.ACCEPT

    def cancel(self, handle):
        from rclpy.action import CancelResponse
        with self.move_lock:
            if not self.moving or self.session.broken:
                return CancelResponse.REJECT
            self.interrupted = True
            self.session.send("interrupt")
            return CancelResponse.ACCEPT

    def execute(self, handle):
        from control_msgs.action import FollowJointTrajectory
        result = FollowJointTrajectory.Result()
        t = handle.request.trajectory
        p = t.points[0]
        ms = p.time_from_start.sec * 1000 + p.time_from_start.nanosec // 1000000
        try:
            with self.move_lock:
                if self.interrupted:
                    command = "cancel"
                else:
                    command = f"move {t.joint_names[0]} {p.positions[0]} {ms}"
                self.session.send(command)
            frame = self.session.reply(command)
            self.notify(frame)
            if frame.get("position") is not None and not frame["error"] and handle.is_active:
                feedback = FollowJointTrajectory.Feedback()
                feedback.header.stamp = self.get_clock().now().to_msg()
                feedback.joint_names = t.joint_names
                feedback.desired = p
                feedback.actual.positions = [frame["position"]]
                feedback.error.positions = [p.positions[0] - frame["position"]]
                handle.publish_feedback(feedback)
            with self.move_lock:
                self.moving = False
            if (handle.is_cancel_requested and not frame["reconciliation_required"] and
                    (frame["motion"] == "CANCELED_STATIONARY" or
                     (command == "cancel" and not frame["error"]))):
                handle.canceled()
            elif frame["motion"] == "COMPLETED" and not frame["error"] and not self.interrupted:
                handle.succeed()
            else:
                result.error_code = result.GOAL_TOLERANCE_VIOLATED
                result.error_string = frame["error"] or "unconfirmed result"
                handle.abort()
        except Exception as exc:
            self.lost(exc)
            result.error_code = result.INVALID_GOAL
            result.error_string = str(exc)
            handle.abort()
        finally:
            with self.move_lock:
                self.moving = False
            self.busy.release()
        return result


def main():
    exe, path, data = sys.argv[1:]
    plan = json.loads(data)
    # Default SIGTERM handling invalidates the ROS context while a timer or
    # service callback can still be publishing. Drain workers before teardown.
    stopping = False

    def stop(signum, frame):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = Server(exe, path, plan)
    # Observation needs no worker handoff. Driver services still require concurrency.
    executor = (SingleThreadedExecutor() if node.readonly and node.joint_period_ns
                else MultiThreadedExecutor(num_threads=4))
    executor.add_node(node)
    try:
        while not stopping and rclpy.ok():
            executor.spin_once(timeout_sec=0.05)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        with node.move_lock:
            if node.moving and not node.session.broken:
                node.interrupted = True
                try:
                    node.session.send("interrupt")
                except (OSError, RuntimeError):
                    pass
        # Detach first so no more timer callbacks can be scheduled. Let the
        # current executor cycle finish before its guard conditions disappear.
        executor.remove_node(node)
        if rclpy.ok():
            executor.spin_once(timeout_sec=0.05)
        # Jazzy can destroy the guard before an already submitted handler
        # starts. Join queued jobs while the guard is still valid. No spin
        # occurs after this point. Other executor implementations own teardown.
        pool = getattr(executor, "_executor", None)
        if isinstance(pool, ThreadPoolExecutor):
            pool.shutdown(wait=True)
        executor.shutdown()
        if node.session:
            node.session.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
