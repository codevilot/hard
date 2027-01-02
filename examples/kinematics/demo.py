"""Offline planar example. Write HARD input to stdout and diagnostics to stderr."""
import argparse
import json
import sys

import modern_robotics as mr
import numpy as np

NAMES = ["waist", "left_shoulder", "left_elbow", "right_shoulder", "right_elbow"]
HOME = np.array([0., 0.45, -1., -0.45, 1.])
STEP = np.array([-0.03, 0.04])  # metres, world XY


def hand(q, side):
    # Shoulder offset +/-0.18 m. Both links point along +X at zero.
    y = 0.18 * side
    cols = [0, 1, 2] if side == 1 else [0, 3, 4]
    axes = np.array([[0., 0., 1., py, -px, 0.]
                     for px, py in [(0., 0.), (0., y), (0.32, y)]]).T
    home = np.eye(4)
    home[:3, 3] = [0.60, y, 0.]
    p = mr.FKinSpace(home, axes, q[cols])[:3, 3]
    twist = mr.JacobianSpace(axes, q[cols])
    # A space twist gives point velocity v + omega cross p.
    jac = np.zeros((2, 5))
    jac[:, cols] = (twist[3:] + np.cross(twist[:3].T, p).T)[:2]
    return p[:2], jac


def task(q, body):
    left, jl = hand(q, 1)
    if not body:
        return left, jl[:, 1:3]
    right, jr = hand(q, -1)
    return np.r_[left, right], np.vstack([jl, jr])


def solve(q, goal, body):
    # Damped least squares. Local iterations are never emitted as waypoints.
    for _ in range(40):
        pos, jac = task(q, body)
        error = goal - pos
        if np.linalg.norm(error) < 1e-7:
            return
        delta = jac.T @ np.linalg.solve(jac @ jac.T + 1e-5 * np.eye(len(pos)), error)
        q[:] += delta if body else np.r_[0., delta, 0., 0.]
        if not np.isfinite(q).all() or np.max(np.abs(q)) > 2.5:
            raise ValueError("bench joint bound exceeded")
    raise ValueError("target did not converge")


def generate(mode):
    body = mode == "body"
    q = HOME.copy()
    start, _ = task(q, body)
    points = []
    worst = 0.
    steps = 1 if mode == "ik" else 20
    for i in range(steps + 1):
        goal = start.copy()
        goal[:2] += STEP * (i / steps)
        solve(q, goal, body)
        actual, _ = task(q, body)
        worst = max(worst, float(np.linalg.norm(actual - goal)))
        points.append(dict(time_ms=i * 2000 // steps,
                           positions=(q if body else q[1:3]).tolist()))
    print(f"{mode}: max sampled task error {worst:.3g} m", file=sys.stderr)
    return dict(joint_names=NAMES if body else NAMES[1:3], points=points)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("mode", choices=["ik", "cartesian", "body"])
    print(json.dumps(generate(parser.parse_args().mode), allow_nan=False))
