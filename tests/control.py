"""Exercise fixed ROS types on a random loopback test graph, never original endpoints."""
import json
import os
from pathlib import Path
import re
import select
import subprocess
import sys
import tempfile
import threading
import time
import uuid

os.environ.update(ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST", ROS_DOMAIN_ID="188")
os.environ.pop("ROS_STATIC_PEERS", None)

import rclpy
from control_msgs.action import FollowJointTrajectory as Follow
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rclpy.action import ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from sensor_msgs.msg import JointState
from std_srvs.srv import SetBool

cli = os.environ.get("HARD_BIN", "target/debug/hard")


def exercise(path, directory, failures):
    prefix = "/fixture_" + uuid.uuid4().hex
    file = Path(directory) / "fixture.hard"
    file.write_text(re.sub(r"(?<=\s)/", prefix + "/", path.read_text()))
    plan = json.loads(subprocess.check_output([cli, "check", file]))
    spec = plan["control"]
    for p in [spec["service"], spec["supervisor"], plan["source"]["topic"],
              *(r["action"] for r in spec["routes"])]:
        if not p.startswith(prefix + "/"):
            raise RuntimeError("non-fixture endpoint")
    node = rclpy.create_node(prefix[1:])
    grants = node.create_publisher(DiagnosticArray, spec["supervisor"], 10)
    feedback = node.create_publisher(JointState, plan["source"]["topic"], 10)
    calls, goals, cancelled = [], [], []
    current = dict.fromkeys(plan["joints"], 0.0)
    group = ReentrantCallbackGroup()
    session = None
    scenario = "normal"

    def toggle(req, res):
        calls.append(req.data)
        res.success = scenario != "reject"
        return res

    def goal(handle):
        traj = handle.request.trajectory
        assert len(traj.points) == len(traj.joint_names) == 1
        point = traj.points[0]
        assert point.time_from_start.sec == 2 and len(point.positions) == 1
        goals.append(traj.joint_names[0])
        if scenario in ("revoke", "lost_feedback"):
            end = time.monotonic() + 4
            while not handle.is_cancel_requested and time.monotonic() < end:
                time.sleep(.01)
            if handle.is_cancel_requested:
                cancelled.append(True)
                handle.canceled()
                return Follow.Result()
            handle.abort()
            return Follow.Result()
        if scenario != "mismatch":
            current[traj.joint_names[0]] = point.positions[0]
        handle.succeed()
        return Follow.Result()

    def tick():
        cmd = session
        if cmd is None:
            return
        values = dict(current)
        frame = JointState(name=list(values), position=list(values.values()))
        frame.header.stamp = node.get_clock().now().to_msg()
        if not (scenario == "lost_feedback" and len(goals) > prior):
            feedback.publish(frame)
        if scenario == "missing":
            return
        values = {"device": cmd["device"], "operation": cmd["operation"]}
        if cmd["identity"]:
            values.update(identity=cmd["identity"],scope=cmd["scope"],instance="wrong" if scenario=="wrong" else "fixture")
        if "joint" in cmd:
            values.update(joint=cmd["joint"], target_rad=str(cmd["target_rad"]), lower="-1", upper="-0.1" if scenario=="outside" else "1")
        msg = "DENIED" if scenario == "deny" or (scenario == "revoke" and len(goals) > prior) else "GRANTED"
        status = DiagnosticStatus(name=cmd["endpoint"], hardware_id=cmd["session"], message=msg,
                                  values=[KeyValue(key=k, value=v) for k, v in values.items()])
        grant = DiagnosticArray(status=[status])
        if scenario != "stale":
            grant.header.stamp = node.get_clock().now().to_msg()
        grants.publish(grant)

    node.create_service(SetBool, spec["service"], toggle)
    servers = [ActionServer(node, Follow, r["action"], goal, callback_group=group,
                            cancel_callback=lambda _: CancelResponse.ACCEPT) for r in spec["routes"]]
    node.create_timer(.025, tick)
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    thread = threading.Thread(target=executor.spin)
    thread.start()

    def run(case, *op):
        nonlocal scenario, session, prior
        scenario, prior = case, len(goals)
        args = [cli, "control", file, *op]
        assert json.loads(subprocess.check_output(args))["executed"] is False
        child = subprocess.Popen([*args, "--instance", "fixture", "--execute"], text=True, stderr=subprocess.PIPE, stdout=subprocess.PIPE)
        try:
            assert select.select([child.stderr], [], [], 8)[0], "no session"
            while True:
                line = child.stderr.readline()
                assert line, "missing session"
                if line.startswith("{"):
                    session = json.loads(line)
                    break
            stdout, stderr = child.communicate(timeout=12)
            assert (child.returncode == 0) == (case == "normal"), (case, stdout, stderr)
            return json.loads(stdout)
        finally:
            session = None
            if child.poll() is None:
                child.kill()
                child.wait()

    prior = 0
    try:
        assert run("normal", "start")["outcome"] == "DRIVER_ACCEPTED"
        for route in spec["routes"]:
            joint = route["members"][0]
            assert run("normal", "move", joint, "0.005")["outcome"] == "TARGET_OBSERVED"
            assert goals[-1] == joint
        assert run("normal", "stop")["outcome"] == "DRIVER_ACCEPTED"
        assert calls == [True, False]
        if failures:
            for case in ["deny", "stale", "missing"]:
                assert not run(case, "start")["sent"]
            if spec["identity"]:
                assert run("wrong","start")["error"]=="DEVICE_MISMATCH"
            assert calls == [True, False]
            assert run("reject", "start")["error"].startswith("DRIVER_REJECTED")
            assert not run("limit", "move", joint, "0.05")["sent"]
            assert not run("outside", "move", joint, "0")["sent"]
            assert len(goals) == len(servers)
            assert run("mismatch", "move", joint, "0")["error"] == "TARGET_UNCONFIRMED"
            assert run("revoke", "move", joint, "0")["reconciliation_required"]
            assert run("lost_feedback", "move", joint, "0")["reconciliation_required"]
            assert len(cancelled) == 2
        print("PASS", plan["device"], len(servers), "routes", flush=True)
    finally:
        executor.shutdown()
        thread.join()
        for server in servers:
            server.destroy()
        node.destroy_node()


rclpy.init(args=[])
try:
    with tempfile.TemporaryDirectory() as directory:
        for i, source in enumerate(sys.argv[1:] or ["examples/ros2/control.hard"]):
            exercise(Path(source), directory, i == 0)
finally:
    rclpy.shutdown()
