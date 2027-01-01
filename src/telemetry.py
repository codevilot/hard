"""Embedded with serve.py. Only fixed message classes and comparisons are allowed."""
import operator
from std_msgs.msg import Bool, Float64, Int32

SCALARS = {"std_msgs/Bool": Bool, "std_msgs/Float64": Float64, "std_msgs/Int32": Int32}
COMPARE = {">": operator.gt, ">=": operator.ge, "<": operator.lt, "<=": operator.le,
           "==": operator.eq, "!=": operator.ne}


class Telemetry:
    def __init__(self, node, spec):
        self.node = node
        self.spec = spec
        self.values = {}
        self.active = set()
        self.required = {r["field"] for r in spec["rules"] if r["inhibit"]}
        self.outputs = {name: node.create_publisher(Float64, path, 10)
                        for name, path in spec["outputs"].items()}
        for name, field in spec["fields"].items():
            if field["kind"] != "joint":
                kind, _, member = field["kind"].partition(".")
                if member:
                    from rosidl_runtime_py.utilities import get_message
                    cls = get_message(kind.replace("/", "/msg/"))
                    if cls.get_fields_and_field_types().get(member) not in (
                            "float", "double", "boolean", "int8", "uint8", "int16", "uint16", "int32", "uint32"):
                        raise ValueError("expected a scalar ROS input field")
                else:
                    cls, member = SCALARS[kind], "data"
                node.create_subscription(cls, field["source"],
                                         lambda msg, k=name, m=member: self.update(k, float(getattr(msg, m))),
                                         qos_profile_sensor_data)

    def update(self, name, value, deadline=None):
        # Serialize the start gate with input updates, including invalidation.
        with self.node.driver_gate:
            if not math.isfinite(value):
                self.values.pop(name, None)
                self.node.error({"error": "NONFINITE_FIELD", "field": name})
                return
            if deadline is None:
                deadline = time.monotonic() + self.node.age
            if deadline <= time.monotonic():
                self.values.pop(name, None)
                return
            self.values[name] = (value, deadline)
            for rule in self.spec["rules"]:
                if rule["field"] != name:
                    continue
                event = rule["event"]
                if not COMPARE[rule["op"]](value, rule["threshold"]):
                    low = self.spec.get("recovery", {}).get(event)
                    if low is None or value < low:
                        self.active.discard(event)
                    continue
                if rule["inhibit"]:
                    self.node.start_inhibited = True
                if event not in self.active:
                    self.active.add(event)
                    self.node.error({"error": event, "field": name, "value": value})
        if name in self.outputs:
            self.outputs[name].publish(Float64(data=value))

    def joints(self, sample):
        if not self.spec["fields"]:
            return
        data = dict(zip(sample.name, sample.position)) if sample is not None else {}
        if sample is not None:
            stamp = sample.header.stamp
            elapsed = (self.node.get_clock().now().nanoseconds - stamp.sec * 10**9 - stamp.nanosec) / 1e9
            deadline = time.monotonic() + self.node.age - elapsed if elapsed >= 0 else 0
        for name, field in self.spec["fields"].items():
            if field["kind"] == "joint":
                if field["source"] in data:
                    self.update(name, data[field["source"]] * field["scale"] + field["offset"], deadline)
                else:
                    with self.node.driver_gate:
                        self.values.pop(name, None)

    def missing(self):
        # Caller holds driver_gate. A missing prerequisite never authorizes start.
        now = time.monotonic()
        return sorted(k for k in self.required if k not in self.values or self.values[k][1] <= now)

    def snapshot(self):
        with self.node.driver_gate:
            now = time.monotonic()
            fields = {k: value for k, (value, end) in self.values.items() if end > now}
            missing = self.missing()
            states = self.spec.get("states", [])
            derived = {}
            if states:
                state = next((name for name, event in states if event in self.active), "NORMAL")
                derived["derived_state"] = state if len(fields) == len(self.spec["fields"]) else "UNKNOWN"
            return dict(**derived, fields=fields, missing_inputs=missing,
                        active_events=sorted(r["event"] for r in self.spec["rules"]
                                             if r["event"] in self.active and r["field"] in fields),
                        start_inhibited=self.node.uncertain or self.node.start_inhibited or bool(missing))
