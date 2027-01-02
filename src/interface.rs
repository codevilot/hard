//! Lower typed handlers to the checked lifecycle and ROS endpoint plan.
//! No script execution, dynamic function lookup by request or implicit retries.
use crate::{Device, Diagnostic, identifier, parse_core};
use serde::Serialize;
use std::collections::BTreeMap;

#[derive(Default, Debug, Serialize)]
pub struct Interface {
    pub branches: BTreeMap<bool, String>,
    pub procedures: BTreeMap<String, Procedure>,
    pub library: Option<Library>,
    pub native_input: Option<NativeInput>,
    pub controller_input: Option<String>,
    pub first_sample_ms: Option<u32>,
    pub joint_qos: Option<JointQos>,
    pub joint_input: Option<JointInput>,
    pub fault_input: Option<String>,
    pub triggers: BTreeMap<String, String>,
}
#[derive(Debug, Serialize)]
pub struct Library {
    #[serde(skip_serializing_if = "BTreeMap::is_empty")]
    pub cpp: BTreeMap<String, String>,
    pub callback_ms: Option<u32>,
    pub handle: bool,
    pub alias: String,
    pub file: String,
    pub bindings: BTreeMap<String, Vec<String>>,
}
#[derive(Debug, Serialize)]
pub struct NativeInput {
    pub topic: String,
    pub target: String,
}
#[derive(Debug, Serialize)]
pub struct JointQos {
    pub reliable: bool,
    pub depth: u32,
}
#[derive(Debug, Serialize)]
pub struct JointInput {
    pub topic: String,
    pub publish: Vec<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub joint_output_hz: Option<u32>,
    pub timeout_ms: u32,
    pub error: String,
    pub inhibit_start: bool,
}
#[derive(Debug, Serialize)]
pub struct Procedure {
    pub target: String,
    pub argument: bool,
    pub guard: Option<String>,
    pub success: Reply,
    pub failure: Reply,
}
#[derive(Debug, Serialize)]
pub struct Reply {
    pub state: String,
    pub message: Option<String>,
}
type ResultAt<T> = Result<T, &'static str>;
fn reply(t: &[&str], outcome: &str) -> ResultAt<Reply> {
    let ["on", when, "transition", state, "respond", message @ ..] = t else {
        return Err("expected outcome, transition and response");
    };
    if *when != outcome
        || !identifier(state)
        || matches!(
            *state,
            "READY" | "RUNNING" | "STOPPED" | "UNKNOWN" | "DISCONNECTED"
        )
        || message.is_empty()
    {
        return Err("invalid acknowledgement state or outcome");
    }
    let message = if message == ["reply.message"] {
        None
    } else {
        let m = message.join(" ");
        let m = m
            .strip_prefix('"')
            .and_then(|v| v.strip_suffix('"'))
            .filter(|v| !v.contains('"') && !v.is_empty() && v.len() <= 256)
            .ok_or("expected quoted reply or reply.message")?;
        Some(m.to_owned())
    };
    Ok(Reply {
        state: state.to_string(),
        message,
    })
}

impl Interface {
    fn procedure(&mut self, name: &str, body: &[&[&str]]) -> ResultAt<Vec<String>> {
        if !identifier(name) || self.procedures.contains_key(name) || self.procedures.len() >= 2 {
            return Err("invalid or duplicate procedure");
        }
        let mut b = body;
        let guard = if let [["require", "state", s], tail @ ..] = b {
            if !identifier(s) {
                return Err("invalid request state");
            }
            b = tail;
            Some(s.to_string())
        } else {
            None
        };
        let no_fault = b.first() == Some(&&["require", "no_fault"][..]);
        if no_fault {
            b = &b[1..]
        }
        if let [
            ["on", "duplicate", "reject"],
            ["after", "acceptance", "require", "joints", "within", ms],
            tail @ ..,
        ] = b
        {
            if !no_fault || self.first_sample_ms.is_some() {
                return Err("startup watch requires a single start procedure");
            }
            self.first_sample_ms = Some(
                ms.strip_suffix("ms")
                    .and_then(|v| v.parse().ok())
                    .filter(|n| (250..=30000).contains(n))
                    .ok_or("expected startup deadline 250..30000ms")?,
            );
            b = tail;
            if let [
                [
                    "after",
                    "acceptance",
                    "require",
                    "control_msgs/JointTrajectoryControllerState",
                    path,
                ],
                rest @ ..,
            ] = b
            {
                if !crate::ros_name(path) {
                    return Err("invalid controller input");
                }
                self.controller_input = Some(path.to_string());
                b = rest;
            }
        }
        let [
            ["require", "unique", "vendor", wait],
            ["call", "vendor", arg, "once"],
            ["await", "reply", timeout],
            success,
            failure,
            ["on", "timeout", "transition", "UNKNOWN", "lock"],
        ] = b
        else {
            return Err(
                "expected unique vendor, one call, reply deadline, outcomes and timeout lock",
            );
        };
        let value = arg
            .parse::<bool>()
            .map_err(|_| "expected boolean vendor argument")?;
        if value != no_fault || !value && guard.is_some() {
            return Err("require no_fault for start and never guard stop");
        }
        let op = if value { "start" } else { "stop" };
        self.procedures.insert(
            name.into(),
            Procedure {
                target: "vendor".into(),
                argument: value,
                guard,
                success: reply(success, "success")?,
                failure: reply(failure, "failure")?,
            },
        );
        Ok(vec![
            format!("on {op} {{"),
            format!("require unique client {wait}"),
            format!("forward client {arg} once"),
            format!("await reply {timeout}"),
            "on unknown lock".into(),
            "}".into(),
        ])
    }

    fn library(&mut self, alias: &str, file: &str, b: &[&[&str]]) -> ResultAt<Vec<String>> {
        let file = file
            .strip_prefix('"')
            .and_then(|s| s.strip_suffix('"'))
            .ok_or("expected quoted library basename")?;
        if self.library.is_some()
            || !identifier(alias)
            || !file.strip_suffix(".so").is_some_and(identifier)
        {
            return Err("invalid library declaration");
        }
        let handle = b
            .iter()
            .any(|row| matches!(*row, ["bind", "connect", _, "c.open"]));
        let mut cpp = BTreeMap::new();
        let mut callback_ms = None;
        let mut bindings = BTreeMap::new();
        let mut result = Vec::new();
        for row in b {
            if let ["cpp", role, value] = *row {
                let valid = match *role {
                    "header" => value
                        .strip_suffix(".hpp")
                        .or_else(|| value.strip_suffix(".h"))
                        .is_some_and(identifier),
                    "class" => value.split("::").all(identifier),
                    "position" | "mode" | "age_ms" => value.split('.').all(identifier),
                    "power_on" | "power_off" | "cancel" | "read" => identifier(value),
                    _ => false,
                };
                if !handle || !valid || cpp.insert(role.to_string(), value.to_string()).is_some() {
                    return Err("invalid or duplicate C++ mapping");
                }
                continue;
            }
            let ["bind", role, symbol, sig @ ..] = *row else {
                return Err("expected bind operation symbol ABI");
            };
            if !identifier(symbol)
                || symbol.starts_with("hard_")
                || bindings
                    .insert(
                        role.to_string(),
                        row[2..].iter().map(|s| s.to_string()).collect(),
                    )
                    .is_some()
            {
                return Err("duplicate or invalid SDK binding");
            }
            let sig = if let ("position", true, ["c.callback", _, _, "within", ms]) =
                (*role, handle, sig)
            {
                callback_ms = Some(
                    ms.strip_suffix("ms")
                        .and_then(|s| s.parse().ok())
                        .filter(|v| (1..=1000).contains(v))
                        .ok_or("expected callback deadline 1..1000ms")?,
                );
                &sig[..3]
            } else {
                sig
            };
            let expected = match (*role, handle) {
                ("connect", true) => "c.open",
                ("position", true) => "c.callback",
                ("feedback", true) => "c.handle_status",
                (_, true) => "c.method",
                ("position", false) => "c.channel",
                ("feedback", false) => "c.status",
                (_, false) => "c.command",
            };
            if sig.first() != Some(&expected) {
                return Err("missing ABI or mixed handle and plain SDK bindings");
            }
            match (*role, sig) {
                ("position", [_, id, unit @ ("deg" | "rad")]) => {
                    result.push(format!("observe c.channel {file} {symbol} {id}"));
                    result.push(format!("units {unit}"));
                }
                ("feedback", [_, "ready", ready, "off", off]) => result.push(format!(
                    "feedback c.status {symbol} ready {ready} off {off}"
                )),
                ("connect" | "power_on" | "power_off" | "cancel" | "disconnect", [_]) => {
                    result.push(format!("hook {role} {symbol}"))
                }
                _ => return Err("unsupported operation or ABI"),
            }
        }
        if bindings.len() != 7 {
            return Err("library requires position, feedback and five lifecycle hooks");
        }
        if !cpp.is_empty()
            && (cpp.len() != 9
                || callback_ms.is_some()
                || cpp["power_on"] == cpp["power_off"]
                || cpp["power_on"] == cpp["cancel"])
        {
            return Err(
                "expected distinct C++ start and stop methods and complete synchronous mapping",
            );
        }
        self.library = Some(Library {
            cpp,
            callback_ms,
            handle,
            alias: alias.into(),
            file: file.into(),
            bindings,
        });
        Ok(result)
    }
    fn block(&mut self, context: &str, head: &[&str], b: &[&[&str]]) -> ResultAt<Vec<String>> {
        let line = match (context, head) {
            ("device", ["library", alias, file, "{"]) => return self.library(alias, file, b),
            ("device", ["procedure", name, "{"]) => return self.procedure(name, b),
            ("server", ["service", "std_srvs/SetBool", path, "{"]) => {
                if !self.branches.is_empty() || b.len() != 2 {
                    return Err("SetBool requires exactly two branches");
                }
                for row in b {
                    let ["when", "request.data", "==", v, "call", target] = *row else {
                        return Err("expected when request.data == BOOL call NAME");
                    };
                    let key = v.parse().map_err(|_| "expected true or false")?;
                    if self.branches.insert(key, target.to_string()).is_some() {
                        return Err("duplicate boolean branch");
                    }
                }
                let role = if self.branches[&true].contains('.') {
                    "power"
                } else {
                    "driver"
                };
                format!("service std_srvs/SetBool {path} {role}")
            }
            ("server", ["service", "std_srvs/Trigger", path, "{"]) => {
                let op = match b {
                    [["on", "request", "respond", "snapshot"]] => "status",
                    [
                        [
                            "on",
                            "request",
                            "call",
                            op @ ("cancel" | "reset"),
                            "respond",
                            "result",
                        ],
                    ] => *op,
                    _ => return Err("invalid Trigger request handler"),
                };
                self.triggers.insert(path.to_string(), op.into());
                format!("service std_srvs/Trigger {path} {op}")
            }
            (
                "server",
                [
                    "subscribe",
                    kind @ ("std_msgs/Bool" | "std_msgs/Float64" | "std_msgs/Int32"),
                    path,
                    "{",
                ],
            ) => {
                let [["on", "receive", "update", field]] = b else {
                    return Err("expected on receive update FIELD");
                };
                format!("input {kind} {path} {field}")
            }
            ("server", ["subscribe", "std_msgs/Empty", path, "{"]) => {
                let [
                    ["on", "receive", "call", target],
                    ["on", "receive", "publish", "joints"],
                ] = b
                else {
                    return Err("expected position read and joint publication");
                };
                if !crate::ros_name(path) || self.native_input.is_some() {
                    return Err("invalid or duplicate sample request");
                }
                self.native_input = Some(NativeInput {
                    topic: path.to_string(),
                    target: target.to_string(),
                });
                String::new()
            }
            ("device" | "transport", ["subscribe", "sensor_msgs/JointState", path, "{"]) => {
                let b = if let [
                    ["qos", mode @ ("reliable" | "best_effort"), "depth", depth],
                    tail @ ..,
                ] = b
                {
                    self.joint_qos = Some(JointQos {
                        reliable: *mode == "reliable",
                        depth: depth
                            .parse()
                            .ok()
                            .filter(|n| (1..=100).contains(n))
                            .ok_or("expected QoS depth 1..100")?,
                    });
                    tail
                } else {
                    b
                };
                let [
                    ["on", "receive", "update", "joints"],
                    publish @ ..,
                    ["on", "timeout", ms, "raise", error, policy @ ..],
                ] = b
                else {
                    return Err("expected joint update and timeout policy");
                };
                if !identifier(error)
                    || !matches!(policy, [] | ["inhibit", "start"])
                    || self.joint_input.is_some()
                {
                    return Err("invalid timeout policy");
                }
                let timeout_ms = ms
                    .strip_suffix("ms")
                    .and_then(|s| s.parse().ok())
                    .filter(|v| (25..=5000).contains(v))
                    .ok_or("invalid joint timeout")?;
                let mut outputs = Vec::new();
                let mut joint_output_hz = None;
                for row in publish {
                    let key = match *row {
                        ["on", "receive", "publish", key @ ("state" | "joints")] => key,
                        ["on", "receive", "publish", "joints", "at", hz] => {
                            joint_output_hz = Some(
                                hz.strip_suffix("hz")
                                    .and_then(|s| s.parse::<u32>().ok())
                                    .filter(|v| (1..=100).contains(v))
                                    .ok_or("expected joint cadence 1hz..100hz")?,
                            );
                            "joints"
                        }
                        _ => return Err("unsupported receive action"),
                    };
                    if outputs.iter().any(|k| k == key) {
                        return Err("duplicate receive action");
                    }
                    outputs.push(key.to_string());
                }
                self.joint_input = Some(JointInput {
                    topic: path.to_string(),
                    publish: outputs,
                    joint_output_hz,
                    timeout_ms,
                    error: error.to_string(),
                    inhibit_start: !policy.is_empty(),
                });
                format!("subscribe sensor_msgs/JointState {path}")
            }
            ("device" | "transport", ["subscribe", "std_msgs/String", path, "{"])
                if matches!(
                    b,
                    [
                        ["on", "receive", "classify"],
                        ["on", "receive", "inhibit", "start"],
                        ["on", "receive", "publish", "errors"]
                    ]
                ) =>
            {
                if self.fault_input.replace(path.to_string()).is_some() {
                    return Err("duplicate fault input");
                }
                format!("fault_topic {path}")
            }
            _ => return Err("unsupported handler or invalid placement"),
        };
        Ok(vec![line])
    }
    fn validate(&self, d: &Device) -> ResultAt<()> {
        let server = d.server.as_ref().ok_or("handlers require server ros2")?;
        if let Some(ms) = self.library.as_ref().and_then(|l| l.callback_ms)
            && ms >= d.stale_ms().unwrap_or_default()
        {
            return Err("callback deadline must be shorter than freshness");
        }
        if self.first_sample_ms.is_some()
            && !self.joint_input.as_ref().is_some_and(|j| j.inhibit_start)
        {
            return Err("startup watch requires a joint timeout with inhibit start");
        }
        if let Some(path) = &self.controller_input
            && (d.controller_joints.is_empty()
                || server.endpoints.values().any(|k| k == path)
                || server.telemetry.paths().any(|x| x == path)
                || self.joint_input.as_ref().is_some_and(|j| &j.topic == path)
                || d.supervisor.as_ref() == Some(path)
                || d.fault_topic.as_ref() == Some(path)
                || d.trajectory()
                    .is_none_or(|t| &t.motor_topic == path || &t.action == path))
        {
            return Err("controller watch requires declared axes and a distinct input");
        }
        if let Some(j) = &self.joint_input
            && (!matches!(d.source(),crate::Source::Ros{topic} if topic==&j.topic)
                || Some(j.timeout_ms) != d.stale_ms().or(server.telemetry.freshness_ms)
                || !server.endpoints.contains_key("errors")
                || j.inhibit_start && !server.endpoints.contains_key("driver")
                || j.publish
                    .iter()
                    .any(|k| !server.endpoints.contains_key(k) || server.rates.contains_key(k)))
        {
            return Err(
                "joint policy requires matching freshness, error output and event-driven publishers",
            );
        }
        if let Some(n) = &self.native_input
            && (!self
                .library
                .as_ref()
                .is_some_and(|l| n.target == format!("{}.position", l.alias))
                || server.endpoints.values().any(|x| x == &n.topic)
                || server.telemetry.paths().any(|x| x == n.topic)
                || !server.endpoints.contains_key("joints")
                || server.rates.contains_key("joints"))
        {
            return Err(
                "sample request requires a distinct topic, bound position and event-driven joints",
            );
        }
        for k in ["state", "joints"] {
            if k == "joints" && self.native_input.is_some() {
                continue;
            }
            if server.endpoints.contains_key(k)
                && !server.rates.contains_key(k)
                && !self
                    .joint_input
                    .as_ref()
                    .is_some_and(|j| j.publish.iter().any(|p| p == k))
            {
                return Err("missing receive handler");
            }
        }
        if (self.fault_input.is_some() || !self.procedures.is_empty())
            && (!server.endpoints.contains_key("driver")
                || !d.lifecycle.as_ref().is_some_and(|l| l.flow.inhibit_start))
        {
            return Err("expected driver_error interlock");
        }
        if self.branches.is_empty() && (!self.procedures.is_empty() || self.library.is_some()) {
            return Err("missing service branches");
        }
        for (&key, target) in &self.branches {
            if let Some(lib) = &self.library {
                let op = if key { "power_on" } else { "power_off" };
                if target != &format!("{}.{op}", lib.alias)
                    || !server.endpoints.contains_key("power")
                {
                    return Err("invalid SDK power branch");
                }
            } else if !self
                .procedures
                .get(target)
                .is_some_and(|p| p.argument == key)
                || !server.endpoints.contains_key("driver")
            {
                return Err("unresolved procedure or reversed start/stop");
            }
        }
        Ok(())
    }
}

pub(crate) fn compile(text: &str) -> Result<Device, Diagnostic> {
    let lines: Vec<_> = text.lines().collect();
    let tokens: Vec<Vec<_>> = lines
        .iter()
        .map(|s| s.split('#').next().unwrap().split_whitespace().collect())
        .collect();
    let mut output = lines.iter().map(|s| s.to_string()).collect::<Vec<_>>();
    let mut stack = Vec::new();
    let mut plan = Interface::default();
    let mut i = 0;
    let mut changed = false;
    let mut vendor = false;
    while i < lines.len() {
        let row = tokens[i].as_slice();
        let context = stack.last().copied().unwrap_or("");
        let error = |m: &str| Diagnostic {
            line: i + 1,
            message: m.into(),
        };
        match row {
            ["client", "std_srvs/SetBool", path, "vendor"] if context == "server" => {
                vendor = true;
                output[i] = format!("client std_srvs/SetBool {path} driver");
                changed = true;
            }
            ["service" | "procedure" | "library" | "subscribe", .., "{"] => {
                let mut end = i + 1;
                while end < lines.len() && tokens[end] != ["}"] {
                    end += 1
                }
                if end == lines.len() {
                    return Err(error("unclosed interface block"));
                }
                let body: Vec<_> = tokens[i + 1..end]
                    .iter()
                    .filter(|v| !v.is_empty())
                    .map(Vec::as_slice)
                    .collect();
                let replacement = plan.block(context, row, &body).map_err(error)?;
                for line in &mut output[i..=end] {
                    line.clear()
                }
                for (slot, line) in output[i..=end].iter_mut().zip(replacement) {
                    *slot = line
                }
                changed = true;
                i = end;
            }
            ["publish", .., "on_receive"] => changed = true,
            [kind, .., "{"] => stack.push(*kind),
            ["}"] => {
                if context == "device" && plan.fault_input.is_some() {
                    output[i] = "on driver_error {\ninhibit start\npublish errors\n}\n}".into();
                }
                stack.pop();
            }
            _ => (),
        }
        i += 1
    }
    if !changed {
        return parse_core(text);
    }
    let err = |m: &str| Diagnostic {
        line: lines.len(),
        message: m.into(),
    };
    if vendor == plan.procedures.is_empty() {
        return Err(err(
            "vendor client and procedures must be declared together",
        ));
    }
    let mut device = parse_core(&output.join("\n"))?;
    plan.validate(&device).map_err(err)?;
    device.interface = Some(plan);
    Ok(device)
}
