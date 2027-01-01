"""Run only against a local simulation overlay. All endpoints are randomized."""

import json
import math
import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile
import time
import uuid

os.environ.update(ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST", ROS_DOMAIN_ID="198")
for key in (
    "ROS_STATIC_PEERS",
    "ROS_DISCOVERY_SERVER",
    "CYCLONEDDS_URI",
    "FASTDDS_DEFAULT_PROFILES_FILE",
):
    os.environ.pop(key, None)

import rclpy
from rclpy.action import ActionServer, CancelResponse
from control_msgs.action import FollowJointTrajectory as Follow
from control_msgs.msg import JointTrajectoryControllerState
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from dynamixel_interfaces.msg import DynamixelState

cli = os.environ.get("HARD_BIN", "target/debug/hard")
source = Path(sys.argv[1] if len(sys.argv) > 1 else "examples/ros2/faults.hard")
ns = "/fixture_" + uuid.uuid4().hex
tmp = tempfile.TemporaryDirectory()
path = Path(tmp.name) / "fixture.hard"
fixture = source.read_text().replace(
    "    on fault cancel",
    """    fault BENCH_DIAGNOSTIC {
        signal 107
        source motor.dxl_hw_state
        when all 0x24
        on enter cancel
        recovery manual
    }
    on fault cancel""",
)
path.write_text(re.sub(r"(?<=\s)/", ns + "/", fixture))
plan = json.loads(subprocess.check_output([cli, "check", path]))
t = plan["trajectory"]
ctrl = t["controller"]
for endpoint in (
    ctrl,
    t["action"],
    t["motor_topic"],
    plan["supervisor"],
    plan["fault_topic"],
):
    assert endpoint.startswith(ns + "/")
assert plan["source"]["kind"].startswith("ros2")
rclpy.init()
node = rclpy.create_node(ns[1:])
motors = node.create_publisher(DynamixelState, t["motor_topic"], 10)
joints = node.create_publisher(
    JointTrajectoryControllerState, ctrl + "/controller_state", 10
)
auth = node.create_publisher(DiagnosticArray, plan["supervisor"], 10)
angles = dict.fromkeys(plan["joints"][: t["axes"]], 0.0)
joint = plan["motion"]["joint"]
goals = []
cancels = []
raw, torque, stale, inject = 0, True, False, False


async def execute(handle):
    global raw
    traj = handle.request.trajectory
    assert traj.joint_names == [joint]
    target = traj.points[-1].positions[0]
    goals.append(target)
    if inject:
        raw = 36
        done = rclpy.task.Future()
        timer = node.create_timer(
            0.01,
            lambda: (
                done.set_result(True)
                if handle.is_cancel_requested and not done.done()
                else None
            ),
        )
        await done
        node.destroy_timer(timer)
        raw = 0
        cancels.append(target)
        handle.canceled()
    else:
        angles[joint] = target
        handle.succeed()
    return Follow.Result()


action = ActionServer(
    node,
    Follow,
    t["action"],
    execute,
    cancel_callback=lambda req: CancelResponse.ACCEPT,
)


mismatch = False
communication = 0
approval = None


def publish():
    stamp = node.get_clock().now().to_msg()
    m = DynamixelState()
    m.header.stamp = stamp
    m.comm_state = communication
    m.id = t["motors"]
    m.dxl_hw_state = [raw] + [0] * (len(m.id) - 1)
    m.torque_state = [torque] + [True] * (len(m.id) - 1)
    motors.publish(m)
    if not stale:
        s = JointTrajectoryControllerState()
        s.header.stamp = stamp
        s.joint_names = list(angles)
        if mismatch:
            s.joint_names[0] = "unexpected_axis"
        s.feedback.positions = list(angles.values())
        s.reference.positions = list(angles.values())
        s.feedback.velocities = [0.0] * len(angles)
        joints.publish(s)
    for sub in node.get_subscriptions_info_by_topic(plan["supervisor"]):
        if sub.node_name.startswith("hard_session_"):
            msg = DiagnosticArray()
            msg.header.stamp = stamp
            msg.status = [
                DiagnosticStatus(
                    name=ctrl,
                    hardware_id=sub.node_name,
                    message="GRANTED",
                    values=[]
                    if approval is None
                    else [KeyValue(key="reset_approval", value=str(approval))],
                )
            ]
            auth.publish(msg)


node.create_timer(0.01, publish)


def spin(duration):
    end = time.monotonic() + duration
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.005)


def request(cmd=None):
    if cmd:
        proc.stdin.write((cmd + "\n").encode())
        proc.stdin.flush()
    end = time.monotonic() + 7
    import select

    while not select.select([proc.stdout], [], [], 0)[0]:
        assert time.monotonic() < end, cmd
        rclpy.spin_once(node, timeout_sec=0.005)
    line = proc.stdout.readline()
    assert line, proc.poll()
    frame = json.loads(line)
    print(
        cmd,
        frame["event"],
        frame["state"],
        frame["signal_id"],
        frame.get("motion"),
        flush=True,
    )

    return frame


def reset():
    frame = request("reset")
    if frame["event"] == "diagnostics":
        frame = request()
    assert frame["event"] == "reset"
    return frame


try:
    proc = subprocess.Popen(
        [cli, "session", path, "--allow-native", "--execute"],
        stdin=subprocess.PIPE,
        stdout=subprocess.PIPE,
        bufsize=0,
    )
    for _ in range(6):
        if request("connect")["state"] == "CONNECTED":
            break
        spin(0.2)
    spin(0.25)
    assert request("arm")["state"] == "READY"
    step = min(math.radians(0.5), plan["motion"]["max_step"])
    for target in (step, 0.0):
        assert request(f"move {joint} {target} 2000")["motion"] == "COMPLETED"
    assert goals == [step, 0.0]
    mismatch = True
    assert request()["signal_id"] == 6
    mismatch = False
    spin(0.25)
    assert reset()["state"] == "DISCONNECTED"
    assert request("connect")["state"] == "CONNECTED"
    assert request("arm")["state"] == "READY"
    torque = False
    assert request()["signal_id"] == 1
    assert request("reset")["request_error"] == "FAULT_STILL_ACTIVE"
    torque = True
    spin(0.25)
    assert reset()["state"] == "DISCONNECTED"
    assert request("connect")["state"] == "CONNECTED"
    assert request("arm")["state"] == "READY"
    stale = True
    assert request()["signal_id"] == 3
    stale = False
    spin(0.25)
    assert reset()["state"] == "DISCONNECTED"
    assert request("connect")["state"] == "CONNECTED"
    assert request("arm")["state"] == "READY"
    # A missing grant, a wrong ticket and a ticket from an earlier recovery
    # cannot clear the fault. Successful reset still requires reconnect and arm.
    for attempt in range(2):
        communication = 1
        assert request()["signal_id"] == 4
        assert reset()["request_error"] == "FAULT_STILL_ACTIVE"
        communication = 0
        spin(0.25)
        pending = reset()
        assert pending["request_error"] == "OPERATOR_APPROVAL_REQUIRED", pending
        ticket = pending["reset_ticket"]
        assert ticket and ticket != approval
        approval = ticket + 10
        spin(0.15)
        assert reset()["request_error"] == "OPERATOR_APPROVAL_REQUIRED"
        approval = ticket
        spin(0.15)
        if attempt == 0:
            # A later health failure must invalidate even a matching grant.
            stale = True
            spin(0.3)
            stale = False
            spin(0.25)
            renewed = reset()
            assert renewed["request_error"] == "OPERATOR_APPROVAL_REQUIRED", renewed
            assert renewed["reset_ticket"] != approval
            approval = renewed["reset_ticket"]
            spin(0.15)
        assert reset()["state"] == "DISCONNECTED"
        assert request("connect")["state"] == "CONNECTED"
        assert request("arm")["state"] == "READY"
    assert goals == [step, 0.0]
    inject = True
    fault = request(f"move {joint} {step} 2000")
    assert any(f["signal_id"] == 107 and f["raw"] == 36 for f in fault["faults"]), fault
    assert cancels == [step] and fault["reconciliation_required"], fault
    assert any(
        f["signal_id"] == 20 and f["policy"]["manual"] for f in fault["faults"]
    ), fault
    assert any(
        f["signal_id"] == 21 and f["policy"]["manual"] for f in fault["faults"]
    ), fault
    spin(0.25)
    frame = reset()
    assert frame["request_error"] == "MANUAL_RECONCILIATION_REQUIRED", frame
    print(
        "PASS simulated round trip, torque, stale feedback, overheat, cancel and reset lock"
    )
finally:
    proc.stdin.close()
    try:
        proc.wait(timeout=4)
    except subprocess.TimeoutExpired:
        proc.kill()
        proc.wait()
    action.destroy()
    node.destroy_node()
    rclpy.shutdown()
    tmp.cleanup()
