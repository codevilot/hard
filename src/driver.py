"""One SetBool request in a sourced ROS 2 environment. No motor claims."""
import json
import sys

import rclpy
from std_srvs.srv import SetBool


def request(node, endpoint, start):
    client = node.create_client(SetBool, endpoint)
    if not client.wait_for_service(timeout_sec=3.0):
        return "unavailable", "No service found"
    if sum(endpoint == path for name, ns in node.get_node_names_and_namespaces()
           for path, _ in node.get_service_names_and_types_by_node(name, ns)) != 1:
        return "ambiguous", "Expected exactly one server"
    future = client.call_async(SetBool.Request(data=start))
    rclpy.spin_until_future_complete(node, future, timeout_sec=10.0)
    if not future.done() or future.cancelled():
        return "unknown", "No confirmed response"
    reply = future.result()
    return ("accepted" if reply.success else "rejected"), reply.message


if __name__ == "__main__":
    endpoint, operation = sys.argv[1:]
    rclpy.init(args=[])
    node = rclpy.create_node("hard_driver_client")
    try:
        result, message = request(node, endpoint, operation == "start")
        print(json.dumps(dict(service=endpoint, operation=operation, result=result, message=message)))
        sys.exit(0 if result == "accepted" else 1)
    finally:
        node.destroy_node()
        rclpy.shutdown()
