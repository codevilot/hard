"""Sequential tests only against simulators created in this process."""

import uuid
from action_msgs.msg import GoalStatus
from rclpy.action import ActionClient
from trajectory_msgs.msg import JointTrajectoryPoint


def validate_frame(names, positions, origin, active, target, tolerance):
    if (
        len(names) != len(origin)
        or set(names) != origin.keys()
        or len(positions) != len(names)
    ):
        raise ValueError("missing or duplicate feedback")
    values = dict(zip(names, positions))
    for name, actual in values.items():
        last = origin[name]
        end = target if name == active else last
        if not min(last, end) - tolerance <= actual <= max(last, end) + tolerance:
            raise ValueError(f"unexpected movement on {name}")
    return values[active]


def leg(executor, client, origin, active, target, duration, tol):
    goal = Follow.Goal()
    names = list(origin)
    goal.trajectory.joint_names = names
    point = JointTrajectoryPoint(
        positions=[target if k == active else origin[k] for k in names]
    )
    point.time_from_start.sec, point.time_from_start.nanosec = divmod(
        duration * 1000000, 10**9
    )
    goal.trajectory.points = [point]
    samples, faults = [], []

    def feedback(msg):
        frame = msg.feedback
        try:
            value = validate_frame(
                frame.joint_names, frame.actual.positions, origin, active, target, tol
            )
            stamp = frame.actual.time_from_start
            samples.append((stamp.sec * 10**9 + stamp.nanosec, value))
        except ValueError as e:
            faults.append(str(e))

    def wait(future, timeout):
        executor.spin_until_future_complete(future, timeout_sec=timeout)
        if not future.done():
            raise TimeoutError("simulation timeout")
        return future.result()

    handle = wait(client.send_goal_async(goal, feedback_callback=feedback), 2)
    if not handle.accepted:
        raise RuntimeError("simulator rejected goal")
    result = handle.get_result_async()
    deadline = time.monotonic() + duration / 1000 + 2
    try:
        while not result.done() or not samples or samples[-1][0] != duration * 1000000:
            if faults or time.monotonic() >= deadline:
                raise RuntimeError(faults[0] if faults else "missing final feedback")
            executor.spin_once(timeout_sec=0.01)
            if result.done() and result.result().status != GoalStatus.STATUS_SUCCEEDED:
                raise RuntimeError("action did not succeed")
        reply = result.result()
        if (
            faults
            or reply.status != GoalStatus.STATUS_SUCCEEDED
            or reply.result.error_code != Follow.Result.SUCCESSFUL
        ):
            raise RuntimeError("invalid feedback or result")
        actual = samples[-1][1]
        if abs(actual - target) > tol:
            raise ValueError("target error exceeds tolerance")
        return actual, len(samples)
    except Exception:
        if not result.done():
            wait(handle.cancel_goal_async(), 1)
        raise


def run(plan, executor, nodes, report):
    token = uuid.uuid4().hex
    groups = {}
    for axis in plan["axes"]:
        groups.setdefault(axis["group"], {})[axis["joint"]] = [
            axis[k] for k in ("initial", "lower", "upper", "velocity")
        ]
    client_node = Node("roundtrip_" + token, use_global_arguments=False)
    nodes.append(client_node)
    executor.add_node(client_node)
    servers, clients = {}, {}
    for i, (group, axes) in enumerate(groups.items()):
        name = f"fixture_{token}_{i}"
        route = f"/hard_sim/{name}/follow_joint_trajectory"
        server = Simulator(
            {
                "device": name,
                "server": {"simulation": axes, "endpoints": {"simulate": route}},
            }
        )
        servers[group] = server
        nodes.append(server)
        executor.add_node(server)
        clients[group] = ActionClient(client_node, Follow, route)
        if not clients[group].wait_for_server(timeout_sec=4):
            raise RuntimeError("simulator unavailable")

    tol = math.radians(plan["tolerance_deg"])
    step = math.radians(plan["step_deg"])
    duration = plan["duration_ms"]
    home = {k: v[0] for axes in groups.values() for k, v in axes.items()}

    def snapshot():
        return {
            k: v for server in servers.values() for k, v in server.positions.items()
        }

    started = time.monotonic()
    for cycle in range(1, plan.get("cycles", 1) + 1):
        report.update(cycle=cycle, joints=[])
        for axis in plan["axes"]:
            group, name = axis["group"], axis["joint"]
            server = servers[group]
            origin = dict(server.positions)
            start = origin[name]
            target = start + step if start + step <= axis["upper"] else start - step
            row = {
                "joint": name,
                "group": group,
                "start_deg": math.degrees(start),
                "target_deg": math.degrees(target),
                "status": "FAIL",
            }
            report["joints"].append(row)
            if (
                not axis["lower"] <= target <= axis["upper"]
                or abs(start - home[name]) > tol
            ):
                raise ValueError("invalid starting position or target")
            outward, n = leg(
                executor, clients[group], origin, name, target, duration, tol
            )
            measured = snapshot()
            actual = validate_frame(
                list(measured), list(measured.values()), home, name, target, tol
            )
            if abs(actual - target) > tol:
                raise ValueError("simulator did not reach target")
            row.update(
                moved_deg=math.degrees(outward - start),
                out_error_deg=math.degrees(abs(outward - target)),
            )
            returned, m = leg(
                executor,
                clients[group],
                dict(server.positions),
                name,
                start,
                duration,
                tol,
            )
            error = abs(returned - start)
            row.update(
                return_deg=math.degrees(returned),
                return_error_deg=math.degrees(error),
                feedback_samples=n + m,
                drift_deg=math.degrees(abs(returned - home[name])),
            )
            if error > tol or any(
                abs(v - home[k]) > tol for k, v in snapshot().items()
            ):
                raise ValueError("return or idle joint error")
            row["status"] = "PASS"
        report["elapsed_s"] = round(time.monotonic() - started, 3)
        report["completed_cycles"] = cycle
        report["completed_roundtrips"] = cycle * len(plan["axes"])
        for key in ("return_error_deg", "drift_deg", "out_error_deg"):
            report["peak_" + key] = max(
                report.get("peak_" + key, 0.0),
                max(row[key] for row in report["joints"]),
            )
        if cycle < plan.get("cycles", 1):
            print(
                json.dumps(dict(report, status="PASS", final=False), allow_nan=False),
                flush=True,
            )


def main():
    device = json.loads(sys.argv[1])
    plan = device["roundtrip"]
    report = {
        "simulation": True,
        "final": True,
        "completed_cycles": 0,
        "completed_roundtrips": 0,
        "planned_cycles": plan.get("cycles", 1),
        "step_deg": plan["step_deg"],
        "device": device["device"],
        "status": "FAIL",
        "joints": [],
        "duration_ms_per_leg": plan["duration_ms"],
        "tolerance_deg": plan["tolerance_deg"],
    }
    nodes = []
    rclpy.init(args=[])
    executor = MultiThreadedExecutor(num_threads=3)
    try:
        run(plan, executor, nodes, report)
        report["status"] = "PASS"
    except Exception as exc:
        report["error"] = str(exc)
    finally:
        shutdown.set()
        executor.shutdown()
        for node in nodes:
            node.destroy_node()
        rclpy.try_shutdown()
    print(json.dumps(report, allow_nan=False))
    return 0 if report["status"] == "PASS" else 1


sys.exit(main())
