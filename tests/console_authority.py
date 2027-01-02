"""Run with PYTHONPATH=.:$PYTHONPATH /usr/bin/python3 tests/console_authority.py."""

import json
import os
from pathlib import Path
import socket
import tempfile
import time
import unittest
import uuid
from concurrent.futures import ThreadPoolExecutor
from src.authority import Lease, serve


class TestAuthority(unittest.TestCase):
    def test_reject_and_consume(self):
        for change in [
            dict(ms=1100),
            dict(ms=950),
            dict(browser="a", seq=0),
            dict(browser="a", seq=2),
            dict(browser="b"),
            dict(since=4),
            dict(nonce="wrong"),
            dict(browser="a", seq=True),
        ]:
            lease = Lease("abc")
            packet = dict(browser="a", seq=0, since=3, nonce="abc", ms=1000)
            self.assertFalse(lease.accept(packet, 0, 1000))
            packet.update(seq=1, ms=1040)
            self.assertFalse(lease.accept({**packet, **change}, 0.04, 1040))
            self.assertFalse(lease.accept(packet, 0.05, 1050))

    def test_deadlines(self):
        lease = Lease("abc")
        for i in range(201):
            packet = dict(browser="a", seq=i, since=3, nonce="abc", ms=1000 + 50 * i)
            self.assertEqual(lease.accept(packet, 0.05 * i, packet["ms"]), 0 < i < 200)
        lease = Lease("abc")
        lease.accept(dict(browser="a", seq=0, since=3, nonce="abc", ms=0), 0, 0)
        self.assertTrue(lease.expired(0.116))

    @unittest.skipUnless(
        os.getenv("TEST_HARD_LOCAL_ROS") == "1", "opt-in local DDS test"
    )
    def test_loopback(self):
        os.environ.update(
            ROS_DOMAIN_ID="197", ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST"
        )
        for k in (
            "ROS_STATIC_PEERS",
            "ROS_DISCOVERY_SERVER",
            "CYCLONEDDS_URI",
            "FASTDDS_DEFAULT_PROFILES_FILE",
            "FASTRTPS_DEFAULT_PROFILES_FILE",
        ):
            os.environ.pop(k, None)
        import rclpy
        from diagnostic_msgs.msg import DiagnosticArray

        rclpy.init(args=[])
        self.addCleanup(rclpy.shutdown)
        topic = "/fixture_" + uuid.uuid4().hex
        offer = dict(
            session="hard_session_99999_1_2", controller=topic + "/mock", nonce="abc"
        )
        issuer = rclpy.create_node("fixture_issuer")
        listener = rclpy.create_node(offer["session"])
        received = []
        listener.create_subscription(DiagnosticArray, topic, received.append, 5)
        with (
            tempfile.TemporaryDirectory() as tmp,
            ThreadPoolExecutor(1) as pool,
            socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as tx,
        ):
            directory = Path(tmp)
            future = pool.submit(serve, issuer, topic, offer, directory)
            end = time.monotonic() + 6
            while not (directory / "offer.json").exists() and time.monotonic() < end:
                if future.done():
                    future.result()
                time.sleep(0.01)

            def pulse(seq):
                ms = time.time_ns() // 1000000
                tx.sendto(
                    json.dumps(
                        dict(browser="a", nonce="abc", since=42, seq=seq, ms=ms)
                    ).encode(),
                    str(directory / "lease.sock"),
                )
                return ms

            pulse(0)
            rclpy.spin_once(listener, timeout_sec=0.035)
            self.assertFalse(received)
            stamp = pulse(1)
            rclpy.spin_once(listener, timeout_sec=0.25)
            future.result(timeout=1)
            self.assertFalse((directory / "offer.json").exists())
            self.assertEqual(len(received), 1)
            msg = received[0]
            self.assertEqual(
                msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec, stamp * 10**6
            )
            self.assertEqual(len(msg.status), 1)
            s = msg.status[0]
            self.assertEqual(
                (s.name, s.hardware_id, s.message, s.values),
                (offer["controller"], offer["session"], "GRANTED", []),
            )


if __name__ == "__main__":
    unittest.main()
