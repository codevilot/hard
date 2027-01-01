"""Isolated two-axis FollowJointTrajectory integration test."""

import os
import subprocess
import tempfile
import uuid
from pathlib import Path

os.environ.update(ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST", ROS_DOMAIN_ID="189")
for key in (
    "ROS_STATIC_PEERS",
    "ROS_DISCOVERY_SERVER",
    "CYCLONEDDS_URI",
    "FASTDDS_DEFAULT_PROFILES_FILE",
):
    os.environ.pop(key, None)
import rclpy
from rclpy.action import ActionClient
from control_msgs.action import FollowJointTrajectory as Follow
from action_msgs.msg import GoalStatus
from trajectory_msgs.msg import JointTrajectoryPoint


def wait(f):
    rclpy.spin_until_future_complete(node, f, timeout_sec=5)
    assert f.done()
    return f.result()


def send(points, names=("wrist", "elbow")):
    g = Follow.Goal()
    g.trajectory.joint_names = list(names)
    for t, w, e in points:
        p = JointTrajectoryPoint(positions=[w, e])
        p.time_from_start.sec, t_ms = divmod(t, 1000)
        p.time_from_start.nanosec = t_ms * 1000000
        g.trajectory.points.append(p)
    return wait(
        client.send_goal_async(
            g, feedback_callback=lambda m: feedback.append(m.feedback)
        )
    )


rclpy.init()
ident = "sim_" + uuid.uuid4().hex
node = rclpy.create_node(ident)
endpoint = "/hard_sim/" + ident + "/follow_joint_trajectory"
client = ActionClient(node, Follow, endpoint)
feedback = []
with tempfile.TemporaryDirectory() as tmp:
    path = Path(tmp) / "arm.hard"
    path.write_text(
        Path("examples/simulation/arm.hard")
        .read_text()
        .replace("/arm/", "/" + ident + "/")
    )
    cmd = [os.environ.get("HARD_BIN", "target/debug/hard"), "serve", path]
    assert subprocess.run([*cmd, "--execute"], capture_output=True).returncode != 0
    proc = subprocess.Popen([*cmd, "--simulate"])
    try:
        assert client.wait_for_server(timeout_sec=6)
        assert not send([(500, 0.0, 0.0)], ("elbow", "elbow")).accepted
        assert not send([(500, 0.0, 0.0), (300, 0.0, 0.0)]).accepted
        assert not send([(100, 0.5, 0.0)]).accepted
        assert not send([(5000, 2.1, 0.0)]).accepted
        assert not send([(500, float("nan"), 0.0)]).accepted
        goal = send([(300, 0.1, -0.1), (600, 0.25, 0.05)])
        assert goal.accepted and not send([(400, 0.0, 0.0)]).accepted
        assert wait(goal.get_result_async()).status == GoalStatus.STATUS_SUCCEEDED
        assert len(feedback) > 2 and feedback[-1].joint_names == ["wrist", "elbow"]
        assert all(
            abs(a - b) < 1e-9
            for a, b in zip(feedback[-1].actual.positions, [0.25, 0.05])
        )
        goal = send([(2000, 0.0, 0.0)])
        assert goal.accepted and wait(goal.cancel_goal_async()).goals_canceling
        assert wait(goal.get_result_async()).status == GoalStatus.STATUS_CANCELED
        print(
            "PASS reordered axes, multi-point feedback, limits, exclusivity and cancel"
        )
    finally:
        proc.terminate()
        assert proc.wait(timeout=5) == 0
        node.destroy_node()
        rclpy.shutdown()
