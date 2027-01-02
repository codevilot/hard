//! Named views over an existing device. Validation never creates motion authority.
use crate::{Device, Diagnostic, Source, identifier};
use serde::Serialize;
use std::{collections::BTreeMap, net::SocketAddr};

#[derive(Debug, Default, Serialize)]
pub struct Capability {
    pub members: Vec<String>,
    pub observe: Vec<String>,
    #[serde(skip_serializing_if = "BTreeMap::is_empty")]
    pub trajectory_routes: BTreeMap<String, Vec<String>>,
    pub commands: BTreeMap<String, Command>,
}
#[derive(Debug, Serialize)]
#[serde(tag = "via", rename_all = "snake_case")]
pub enum Command {
    Session {
        joint: String,
        target: Option<f64>,
        duration_ms: Option<u32>,
    },
    Ros2 {
        joints: Vec<String>,
    },
}
#[derive(Debug, Serialize)]
pub struct SocketServer {
    pub listen: SocketAddr,
    pub publish: String,
}

type Rows<'a> = Vec<Vec<&'a str>>;

fn bind(d: &Device, rows: Rows<'_>) -> Result<Capability, String> {
    let mut cap = Capability::default();
    let mut commands = vec![];
    let mut route = None;
    let mut composite = false;
    let mut iter = rows.iter();
    while let Some(row) = iter.next() {
        match row.as_slice() {
            ["groups", names @ ..] if !names.is_empty() && cap.members.is_empty() => {
                composite = true;
                for name in names {
                    let child = d.observation(name)?;
                    for joint in &child.members {
                        if cap.members.contains(joint) {
                            return Err("overlapping groups".into());
                        }
                        cap.members.push(joint.clone());
                    }
                    for (path, members) in &child.trajectory_routes {
                        cap.trajectory_routes
                            .entry(path.clone())
                            .or_default()
                            .extend_from_slice(members);
                    }
                }
            }
            [kind @ ("plan" | "command"), "joint_trajectory", "{"] if route.is_none() => {
                let mut fields = BTreeMap::new();
                loop {
                    match iter.next().map(Vec::as_slice) {
                        Some(["}"]) => break,
                        Some([key, value]) if fields.insert(*key, *value).is_none() => (),
                        _ => return Err("invalid or duplicate trajectory field".into()),
                    }
                }
                let path = fields.remove("controller").ok_or("missing controller")?;
                if fields
                    != BTreeMap::from([
                        ("via", "ros2"),
                        ("interface", "position"),
                        ("mode", "action"),
                        ("partial", if *kind == "plan" { "false" } else { "true" }),
                    ])
                    || !crate::ros_name(path)
                    || path.ends_with("/follow_joint_trajectory")
                {
                    return Err("expected via ros2, controller path, interface position, mode action, partial false for plans or true for bounded commands".into());
                }
                let action = format!("{path}/follow_joint_trajectory");
                if !crate::ros_name(&action) {
                    return Err("invalid action path".into());
                }
                if *kind == "command" {
                    commands.push(&row[1..2]);
                }
                route = Some((action, *kind == "command"));
            }
            ["members", first, "through", last] if cap.members.is_empty() => {
                let index = |key: &str| {
                    d.joints()
                        .iter()
                        .position(|j| j == key)
                        .ok_or_else(|| format!("unknown member {key}"))
                };
                let from = index(first)?;
                let to = index(last)?;
                if from > to {
                    return Err("reversed member range".into());
                }
                cap.members = d.joints()[from..=to].to_vec();
            }
            ["members", names @ ..] if !names.is_empty() && cap.members.is_empty() => {
                for name in names {
                    if !d.joints().iter().any(|j| j == name)
                        || cap.members.iter().any(|j| j == name)
                    {
                        return Err(format!("unknown or repeated member {name}"));
                    }
                    cap.members.push(name.to_string());
                }
            }
            ["observe", "joint_positions"] if cap.observe.is_empty() => {
                cap.observe.push("joint_positions".into())
            }
            ["command", args @ ..] => commands.push(args),
            _ => return Err("expected members, observe joint_positions or command".into()),
        }
    }
    if cap.members.is_empty() {
        cap.members = d.joints().to_vec();
    }
    if cap.members.is_empty() || (commands.is_empty() && cap.observe.is_empty()) {
        return Err("capability requires joints and a supported operation".into());
    }
    if let Some((action, live)) = route {
        if composite || (!live && !commands.is_empty()) {
            return Err("plan routes must be separate from commands and composite groups".into());
        }
        if live {
            let matches = if let Some(c) = &d.control {
                cap.members
                    .iter()
                    .all(|j| c.route(d.joints(), j) == Some(action.as_str()))
            } else {
                d.trajectory().is_some_and(|t| {
                    t.action == action && t.cancel_on_fault && cap.members == d.controller_joints
                })
            };
            if !matches {
                return Err("controller does not match supervised route".into());
            }
        }
        cap.trajectory_routes.insert(action, cap.members.clone());
    }
    for args in commands {
        let (name, command) = match args {
            ["joint_trajectory"] if d.control.is_some() => {
                let control = d.control.as_ref().unwrap();
                let joints: Vec<_> = cap
                    .members
                    .iter()
                    .filter(|j| control.route(d.joints(), j).is_some())
                    .cloned()
                    .collect();
                if joints.is_empty() {
                    return Err("no routed capability joint".into());
                }
                ("joint_trajectory", Command::Ros2 { joints })
            }
            ["joint_trajectory"] | ["open" | "close", _, _] => {
                let motion = d
                    .motion()
                    .filter(|m| d.stale_ms().is_some() && cap.members.contains(&m.joint))
                    .ok_or("command requires supervised motion for a capability member")?;
                let (target, duration_ms) = if let [_, raw, time] = args {
                    let v = raw
                        .parse::<f64>()
                        .ok()
                        .filter(|v| (motion.lower..=motion.upper).contains(v))
                        .ok_or("preset outside motion bounds")?;
                    let ms = time
                        .strip_suffix("ms")
                        .and_then(|s| s.parse().ok())
                        .filter(|v| (100..=5000).contains(v))
                        .ok_or("expected preset duration 100..5000ms")?;
                    if d.trajectory().is_some() && ms != 2000 {
                        return Err("ROS trajectory requires 2000ms".into());
                    }
                    (Some(v), Some(ms))
                } else {
                    (None, None)
                };
                (
                    args[0],
                    Command::Session {
                        joint: motion.joint.clone(),
                        target,
                        duration_ms,
                    },
                )
            }
            _ => return Err("unsupported capability command".into()),
        };
        if cap.commands.insert(name.into(), command).is_some() {
            return Err("duplicate command".into());
        }
    }
    Ok(cap)
}

impl Device {
    pub fn observation(&self, name: &str) -> Result<&Capability, String> {
        let c = self.capabilities.get(name).ok_or("unknown capability")?;
        if c.observe.is_empty() {
            return Err("joint_positions not declared".into());
        }
        Ok(c)
    }
    pub fn capability_command(&self, op: &str) -> Option<&Command> {
        let (name, verb) = op.split_once('.')?;
        self.capabilities.get(name)?.commands.get(verb)
    }
}

pub(crate) fn compile(text: &str) -> Result<Device, Diagnostic> {
    let mut lines: Vec<_> = text
        .lines()
        .map(|s| s.split('#').next().unwrap().trim())
        .collect();
    let err = |i: usize, msg: &str| Diagnostic {
        line: i + 1,
        message: msg.into(),
    };
    let mut publications = Vec::new();
    let mut groups = Vec::new();
    let mut socket = None;
    let mut start = false;
    let mut fault = false;
    let mut depth = 0usize;
    let mut i = 0;
    while i < lines.len() {
        let head: Vec<_> = lines[i].split_ascii_whitespace().collect();
        if let ["publish", "sensor_msgs/JointState", topic, op, rate] = head.as_slice()
            && let Some(name) = op.strip_suffix(".joint_positions")
        {
            publications.push((
                i,
                name.to_string(),
                format!("publish sensor_msgs/JointState {topic} joints {rate}"),
            ));
        }
        let special = match head.as_slice() {
            ["capability", _, "{"] | ["server", "socket", "{"] | ["on", "fault", "{"] => true,
            ["on", "start", "{"] => {
                lines[i + 1..].iter().find(|s| !s.is_empty()) == Some(&"connect")
            }
            _ => false,
        };
        if !special {
            if head.last() == Some(&"{") {
                depth += 1;
            }
            if head == ["}"] {
                depth = depth.saturating_sub(1);
            }
            i += 1;
            continue;
        }
        if depth != 1 {
            return Err(err(i, "expected device-level declaration"));
        }
        let mut nested = false;
        let end = lines[i + 1..]
            .iter()
            .position(|s| {
                if s.ends_with('{') {
                    nested = true;
                }
                if *s == "}" && nested {
                    nested = false;
                    return false;
                }
                *s == "}"
            })
            .map(|n| n + i + 1)
            .ok_or_else(|| err(i, "unclosed capability or event"))?;
        let body: Rows = lines[i + 1..end]
            .iter()
            .filter(|s| !s.is_empty())
            .map(|s| s.split_ascii_whitespace().collect())
            .collect();
        let steps: Vec<_> = body.iter().map(Vec::as_slice).collect();
        lines[i..=end].fill("");
        match head.as_slice() {
            ["capability", name, "{"] if identifier(name) && name.len() <= 48 => {
                groups.push((i, *name, body))
            }
            ["on", "start", "{"]
                if !start && matches!(steps.as_slice(), [["connect"], ["await", "ready"]]) =>
            {
                start = true
            }
            ["on", "fault", "{"]
                if !fault && matches!(steps.as_slice(), [["cancel"], ["inhibit", "motion"]]) =>
            {
                fault = true;
                lines[i] = "on fault cancel";
            }
            ["server", "socket", "{"] if socket.is_none() => {
                let [["listen", "tcp", addr], ["publish", op]] = steps.as_slice() else {
                    return Err(err(
                        i,
                        "expected listen tcp ADDRESS and publish NAME.joint_positions",
                    ));
                };
                let listen = addr
                    .parse::<SocketAddr>()
                    .ok()
                    .filter(|a| a.ip().is_loopback() && a.port() != 0)
                    .ok_or_else(|| {
                        err(
                            i,
                            "socket server requires a loopback address and nonzero port",
                        )
                    })?;
                let publish = op
                    .strip_suffix(".joint_positions")
                    .ok_or_else(|| err(i, "expected NAME.joint_positions"))?
                    .into();
                socket = Some((i, SocketServer { listen, publish }));
            }
            _ => return Err(err(i, "invalid or duplicate capability, event or server")),
        }
        i = end + 1;
    }
    for (i, _, text) in &publications {
        lines[*i] = text;
    }
    let mut d = crate::interface::compile(&lines.join("\n"))?;
    if (start || fault)
        && (d.stale_ms().is_none()
            || (d.trajectory().is_none()
                && !d
                    .lifecycle
                    .as_ref()
                    .is_some_and(|p| p.hooks.contains_key("cancel"))))
    {
        return Err(err(
            0,
            "start and fault blocks require supervised feedback and cancellation",
        ));
    }
    if start && d.startup_ms.is_none_or(|ms| ms == 0 || ms > 5000) {
        return Err(err(0, "await ready requires startup_ms within 1..5000"));
    }
    if start
        && d.lifecycle
            .as_ref()
            .is_some_and(|l| l.flow.requests.contains_key("start"))
    {
        return Err(err(0, "ambiguous session and driver start"));
    }
    d.start_ready = start;
    for (line, name, rows) in groups {
        let cap = bind(&d, rows).map_err(|e| err(line, &e))?;
        if d.capabilities.insert(name.into(), cap).is_some() {
            return Err(err(line, "duplicate capability"));
        }
    }
    for (i, name, _) in publications {
        let cap = d.observation(&name).map_err(|e| err(i, &e))?;
        if cap.members != d.joints() {
            return Err(err(
                i,
                "ROS JointState publisher requires the full declared joint order",
            ));
        }
    }
    if let Some((line, server)) = socket {
        d.observation(&server.publish).map_err(|e| err(line, &e))?;
        if d.server.is_some()
            || d.stale_ms().is_some()
            || d.motion().is_some()
            || !matches!(
                d.source(),
                Source::Channel { .. }
                    | Source::Native { .. }
                    | Source::Buffer { .. }
                    | Source::FloatBuffer { .. }
            )
        {
            return Err(err(
                line,
                "socket server requires standalone read-only native observations",
            ));
        }
        d.socket_server = Some(server);
    }
    Ok(d)
}
