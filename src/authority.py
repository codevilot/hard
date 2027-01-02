"""One foreground, one-shot console lease for one HARD session."""

import argparse
import fcntl
import ipaddress
import json
import os
from pathlib import Path
import re
import secrets
import socket
import stat
import sys
import time


class Lease:
    def __init__(self, nonce):
        self.nonce = nonce
        self.seq = 0
        self.browser = self.since = self.start = self.last = self.stamp = None
        self.closed = False

    def expired(self, now):
        return self.closed or (
            self.start is not None
            and (now - self.start >= 10 or now - self.last >= 0.115)
        )

    def accept(self, packet, now, wall_ms):
        # Bad input consumes the offer. Sequence zero only pairs the session.
        if self.expired(now):
            self.closed = True
            return False
        self.closed = True
        if not isinstance(packet, dict) or packet.get("nonce") != self.nonce:
            return False
        if any(type(packet.get(k)) is not int for k in ("seq", "since", "ms")):
            return False
        browser = packet.get("browser")
        if not isinstance(browser, str) or not browser:
            return False
        stamp = packet["ms"]
        if packet["seq"] != self.seq or not 0 <= wall_ms - stamp <= 75:
            return False
        if self.start is None:
            self.start, self.since, self.browser = now, packet["since"], browser
        elif (
            browser != self.browser
            or packet["since"] != self.since
            or not 0 < stamp - self.stamp < 115
        ):
            return False
        self.last, self.stamp = now, stamp
        self.seq += 1
        self.closed = False
        return self.seq > 1


def endpoint(node, topic, session):
    peers = node.get_subscriptions_info_by_topic(topic)
    if len(peers) != 1 or node.count_publishers(topic) != 1:
        return None
    peer = peers[0]
    if (
        peer.node_name != session
        or peer.node_namespace != "/"
        or peer.topic_type != "diagnostic_msgs/msg/DiagnosticArray"
        or not any(peer.endpoint_gid)
    ):
        return None
    return bytes(peer.endpoint_gid)


def serve(node, topic, offer, directory):
    from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
    import rclpy

    session = offer["session"]
    pub = node.create_publisher(DiagnosticArray, topic, 1)
    deadline = time.monotonic() + 5
    while time.monotonic() < deadline:
        time.sleep(0.02)
        gid = endpoint(node, topic, session)
        if gid and pub.get_subscription_count() == 1:
            break
    else:
        raise RuntimeError(
            "Expected exactly one matching HARD session and one publisher"
        )

    ticket, path = directory / "offer.json", directory / "lease.sock"
    lease = Lease(offer["nonce"])
    with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as rx:
        path.unlink(missing_ok=True)
        rx.bind(str(path))
        rx.settimeout(0.02)
        try:
            tmp = directory / "offer.tmp"
            tmp.unlink(missing_ok=True)
            with tmp.open("x") as out:
                json.dump(offer, out)
            tmp.replace(ticket)
            deadline = time.monotonic() + 90
            while (
                rclpy.ok()
                and time.monotonic() < deadline
                and not lease.expired(time.monotonic())
            ):
                try:
                    packet = json.loads(rx.recv(1024))
                except socket.timeout:
                    continue
                if (
                    endpoint(node, topic, session) != gid
                    or pub.get_subscription_count() != 1
                ):
                    break
                if not lease.accept(
                    packet, time.monotonic(), time.time_ns() // 1000000
                ):
                    continue
                msg = DiagnosticArray()
                msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(
                    lease.stamp * 1000000, 10**9
                )
                msg.status = [
                    DiagnosticStatus(
                        name=offer["controller"],
                        hardware_id=session,
                        level=DiagnosticStatus.OK,
                        message="GRANTED",
                    )
                ]
                pub.publish(msg)
        finally:
            ticket.unlink(missing_ok=True)
            path.unlink(missing_ok=True)


def main():
    plan = json.loads(sys.argv.pop(1))
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--robot", required=True)
    parser.add_argument("--address", required=True, type=ipaddress.ip_address)
    parser.add_argument("--session", required=True)
    args = parser.parse_args()
    if not (
        re.fullmatch(r"h2:[0-9a-f]{16}", args.robot)
        and re.fullmatch(r"hard_session_\d+_\d+_\d+", args.session)
    ):
        parser.error("Expected a concrete robot ID and HARD session name")
    if (
        os.getenv("ROS_SECURITY_ENABLE") != "true"
        or os.getenv("ROS_SECURITY_STRATEGY") != "Enforce"
    ):
        parser.error(
            "Requires enforced DDS security with exclusive supervisor publish rights"
        )
    directory = Path(os.environ["HARD_AUTHORITY_DIR"])
    info = directory.lstat()
    if (
        not directory.is_absolute()
        or not stat.S_ISDIR(info.st_mode)
        or info.st_uid != os.geteuid()
        or stat.S_IMODE(info.st_mode) != 0o700
    ):
        parser.error("Expected a private 0700 directory owned by this user")
    offer = dict(
        device=plan["device"],
        enclave=plan["authority"]["enclave"],
        sessionEnclave=plan["security"]["enclave"],
        robot=args.robot,
        address=str(args.address),
        session=args.session,
        controller=plan["trajectory"]["controller"],
        nonce=secrets.token_hex(32),
    )
    import rclpy

    os.umask(0o077)
    with (directory / "lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        rclpy.init(args=[])
        try:
            from rclpy.parameter import Parameter

            node = rclpy.create_node(
                "hard_authority",
                start_parameter_services=False,
                parameter_overrides=[
                    Parameter("start_type_description_service", value=False)
                ],
            )
            serve(node, plan["supervisor"], offer, directory)
        finally:
            rclpy.try_shutdown()


if __name__ == "__main__":
    main()
