"""Check the routed output with independent planar geometry."""
import json
import math
import subprocess
import sys
from pathlib import Path

import numpy as np

root = Path(__file__).resolve().parent


def xy(q, side):
    w = q["waist"]
    s = w + q[side + "_shoulder"]
    e = s + q[side + "_elbow"]
    y = 0.18 if side == "left" else -0.18
    return np.array([
        -y * math.sin(w) + 0.32 * math.cos(s) + 0.28 * math.cos(e),
        y * math.cos(w) + 0.32 * math.sin(s) + 0.28 * math.sin(e),
    ])


for mode in ("ik", "cartesian", "body"):
    group = "body" if mode == "body" else "left"
    frame = subprocess.check_output([sys.executable, root / "demo.py", mode])
    plan = json.loads(subprocess.check_output(
        [sys.argv[1], "plan", root / "bench.hard", group], input=frame))
    goals = plan["goals"]
    assert plan["offline"] and len(goals) == (3 if group == "body" else 1)
    steps = 1 if mode == "ik" else 20
    assert all(len(g["points"]) == steps + 1 for g in goals)
    for i in range(steps + 1):
        q = {"waist": 0.}
        for goal in goals:
            point = goal["points"][i]
            assert point["time_ms"] == i * 2000 // steps
            q.update(zip(goal["joint_names"], point["positions"], strict=True))
        if i == 0:
            initial = q.copy()
        target = xy(initial, "left") + np.array([-0.03, 0.04]) * (i / steps)
        np.testing.assert_allclose(xy(q, "left"), target, rtol=0, atol=1e-7)
        if group == "body":
            np.testing.assert_allclose(xy(q, "right"), xy(initial, "right"), rtol=0, atol=1e-7)
    if group == "body":
        assert abs(q["waist"]) > 1e-4 and abs(q["right_shoulder"] - initial["right_shoulder"]) > 1e-4
    print(f"PASS {mode}, {len(goals)} routes, {steps + 1} samples")
