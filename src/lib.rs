//! Parse a Hardware Abstraction Runtime Definition without executing device code.
//!
//! ```
//! let arm = hard::parse("hard 0.0.1\ndevice arm {\nobserve stdin\njoints j 1..2\n}")?;
//! assert_eq!(arm.joints(), ["j1", "j2"]);
//! # Ok::<(), hard::Diagnostic>(())
//! ```
mod connection;
pub use connection::Connection;
mod capability;
pub use capability::{Capability, Command as CapabilityCommand, SocketServer};
mod interface;
pub use interface::Interface;
mod fault;
pub use fault::{FaultRule, Feedback};
mod channel;
pub use channel::Channel;
mod control;
pub use control::Control;
mod flow;
mod lifecycle;
pub mod review;
mod roundtrip;
mod security;
pub use roundtrip::Roundtrip;
mod server;
pub use security::{Authority, Security};
mod telemetry;
pub use lifecycle::Lifecycle;
use serde::{Deserialize, Serialize};
pub use server::Server;
use std::{collections::HashMap, fmt};

/// Maximum number of joints after range expansion.
pub const LIMIT: usize = 256;

/// Which provider supplies one sample.
#[derive(Debug, PartialEq, Serialize)]
#[serde(tag = "kind")]
pub enum Source {
    /// A JSON sample supplied on standard input.
    #[serde(rename = "stdin")]
    Stdin,
    #[serde(rename = "cpp.session")]
    Connection { plan: Box<Connection> },
    /// One JSON frame from a TCP server or a local UDP socket.
    #[serde(rename = "tcp")]
    Tcp { connect: std::net::SocketAddr },
    #[serde(rename = "udp")]
    Udp { bind: std::net::SocketAddr },
    /// An HARD v1 shared library beside the definition.
    #[serde(rename = "native.v1")]
    Native { library: String },
    /// Ordered output buffer in radians, int32_t fn(double *, uint32_t).
    #[serde(rename = "c.f64")]
    Buffer { library: String, symbol: String },
    #[serde(rename = "c.f32")]
    FloatBuffer { library: String, symbol: String },
    /// One read per channel, int32_t fn(uint32_t, double *).
    #[serde(rename = "c.channel")]
    Channel {
        library: String,
        symbol: String,
        ids: Vec<u32>,
    },
    #[serde(rename = "ros2.laser_scan")]
    Scan { topic: String },
    /// A standard sensor_msgs/msg/JointState subscription.
    #[serde(rename = "ros2.joint_state")]
    Ros { topic: String },
}

/// A single writable joint and its limits in radians and radians per second.
#[derive(Debug, Serialize)]
pub struct Motion {
    pub joint: String,
    pub lower: f64,
    pub upper: f64,
    pub max_step: f64,
    pub max_speed: f64,
}

impl Motion {
    /// Check the requested position against a fresh reading before dispatch.
    pub fn validate(&self, current: f64, target: f64, ms: u32) -> Result<(), String> {
        if !(100..=5000).contains(&ms) {
            return Err("duration must be 100..5000 ms".into());
        }
        let bounds = self.lower..=self.upper;
        if !bounds.contains(&current) || !bounds.contains(&target) {
            return Err("position outside limits".into());
        }
        let delta = (target - current).abs();
        if delta == 0.0 || delta > self.max_step {
            return Err("zero or excessive step".into());
        }
        // Cubic smoothstep has a maximum slope of 1.5.
        if 1500.0 * delta / f64::from(ms) > self.max_speed {
            return Err("peak speed exceeds limit".into());
        }
        Ok(())
    }
}

#[derive(Debug, Serialize)]
pub struct Trajectory {
    pub controller: String,
    pub axes: u8,
    pub motor_topic: String,
    pub action: String,
    pub cancel_on_fault: bool,
    pub motors: Vec<u8>,
    pub optional_pair: Option<[u8; 2]>,
}

fn ros_name(path: &str) -> bool {
    path.len() <= 180
        && path
            .strip_prefix('/')
            .is_some_and(|p| p.split('/').all(identifier))
}

fn motor_id(text: &str) -> Option<u8> {
    index(text).filter(|id| (1..=252).contains(id))
}

/// A validated, ordered joint selection.
#[derive(Debug, Serialize)]
pub struct Device {
    #[serde(skip_serializing_if = "std::collections::BTreeMap::is_empty")]
    pub capabilities: std::collections::BTreeMap<String, Capability>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub socket_server: Option<SocketServer>,
    #[serde(skip_serializing_if = "std::ops::Not::not")]
    pub start_ready: bool,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub interface: Option<Interface>,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub controller_joints: Vec<String>,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub faults: Vec<FaultRule>,
    hard: &'static str,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub requires: Option<String>,
    device: String,
    source: Source,
    joints: Vec<String>,
    #[serde(skip_serializing_if = "std::collections::BTreeMap::is_empty")]
    pub channels: std::collections::BTreeMap<String, Channel>,
    #[serde(skip_serializing_if = "Option::is_none")]
    motion: Option<Motion>,
    #[serde(skip_serializing_if = "Option::is_none")]
    trajectory: Option<Trajectory>,
    #[serde(skip_serializing_if = "Option::is_none")]
    stale_ms: Option<u32>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub buffer_unit: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub order: Option<Vec<usize>>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub startup_ms: Option<u32>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub fault_topic: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub supervisor: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub security: Option<Security>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub authority: Option<Authority>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub roundtrip: Option<Roundtrip>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub lifecycle: Option<Lifecycle>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub server: Option<Server>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub control: Option<Control>,
}

/// One-based source line and an actionable diagnostic.
#[derive(Debug, PartialEq)]
pub struct Diagnostic {
    pub line: usize,
    pub message: String,
}
impl fmt::Display for Diagnostic {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "line {}: {}", self.line, self.message)
    }
}
impl std::error::Error for Diagnostic {}

fn identifier(s: &str) -> bool {
    let mut bytes = s.bytes();
    matches!(bytes.next(), Some(b'a'..=b'z' | b'A'..=b'Z' | b'_'))
        && bytes.all(|b| b.is_ascii_alphanumeric() || b == b'_')
}
fn joint_name(s: &str) -> bool {
    let mut bytes = s.bytes();
    matches!(bytes.next(), Some(b'a'..=b'z' | b'A'..=b'Z' | b'_'))
        && bytes.all(|b| b.is_ascii_alphanumeric() || matches!(b, b'_' | b'-'))
}
fn index(s: &str) -> Option<u8> {
    if s.len() > 1 && s.starts_with('0') {
        return None;
    }
    s.bytes()
        .all(|b| b.is_ascii_digit())
        .then(|| s.parse().ok())
        .flatten()
}

impl Device {
    /// Maximum telemetry age for supervised commands.
    pub fn stale_ms(&self) -> Option<u32> {
        self.stale_ms
    }
    pub fn trajectory(&self) -> Option<&Trajectory> {
        self.trajectory.as_ref()
    }
}

/// Parse a single HARD 0.0.1 declaration. Comments start with `#`.
pub fn parse(text: &str) -> Result<Device, Diagnostic> {
    if text.lines().any(|line| {
        line.split_ascii_whitespace()
            .take(2)
            .eq(["cpp", "ownership"])
    }) {
        return connection::parse(text);
    }
    capability::compile(text)
}
fn parse_core(text: &str) -> Result<Device, Diagnostic> {
    parse_with_source(text, None)
}
fn parse_with_source(text: &str, mut source: Option<Source>) -> Result<Device, Diagnostic> {
    let mut device = None;
    let mut channels = std::collections::BTreeMap::new();
    let mut joints = Vec::<String>::new();
    let mut expected = Vec::new();
    let mut controller_joints = Vec::new();
    let mut version = None;
    let mut requires = None;
    let mut oneshot = false;
    let mut motion: Option<Motion> = None;
    let mut controller = None;
    let mut bus = None;
    let mut explicit_ros = false;
    let mut cancel = false;
    let mut motors = Vec::new();
    let mut optional_pair: Option<[u8; 2]> = None;
    let mut lifecycle: Option<Lifecycle> = None;
    let mut stale_ms = None;
    let mut buffer_unit = None;
    let mut order: Option<Vec<usize>> = None;
    let mut startup_ms = None;
    let mut fault_topic = None;
    let mut supervisor = None;
    let mut security = None;
    let mut authority = None;
    let mut roundtrip: Option<Roundtrip> = None;
    let mut testing = false;
    let mut policy: Option<(bool, security::Fields)> = None;
    let mut block = None;
    let mut has_transport = false;
    let mut server: Option<Server> = None;
    let mut serving = false;
    let mut controlling = false;
    let mut control: Option<Control> = None;
    let mut event = None;
    let mut steps = Vec::new();
    let mut recovery = None;
    let mut requirements = Vec::new();
    let mut fault_name = None;
    let mut fault_lines = Vec::new();
    let mut faults = Vec::<FaultRule>::new();
    let mut scoped = false;
    let mut closed = false;
    for (row, line) in text.lines().enumerate() {
        let error = |msg: &str| Diagnostic {
            line: row + 1,
            message: msg.into(),
        };
        let tokens: Vec<_> = line
            .split('#')
            .next()
            .unwrap_or("")
            .split_ascii_whitespace()
            .collect();
        if tokens.is_empty() {
            continue;
        }
        if closed {
            return Err(error("unexpected content after device"));
        }
        if version.is_none() {
            version = Some(match tokens.as_slice() {
                ["hard", "0.0.1"] => "0.0.1",
                _ => return Err(error("expected hard 0.0.1")),
            });
            continue;
        }
        if device.is_none()
            && let ["requires", "runtime", minimum] = tokens.as_slice()
        {
            let semver = |s: &str| -> Option<[u32; 3]> {
                let mut parts = s.split('.');
                let mut v = [0; 3];
                for n in &mut v {
                    let raw = parts.next()?;
                    *n = raw.parse().ok()?;
                    if raw != n.to_string() {
                        return None;
                    }
                }
                parts.next().is_none().then_some(v)
            };
            if requires.is_some()
                || semver(minimum).ok_or_else(|| error("expected major.minor.patch"))?
                    > semver(env!("CARGO_PKG_VERSION")).unwrap()
            {
                return Err(error("duplicate requirement or runtime too old"));
            }
            requires = Some(minimum.to_string());
            continue;
        }
        if device.is_none() {
            match tokens.as_slice() {
                ["device", name, "{"] if identifier(name) => device = Some(name.to_string()),
                _ => return Err(error("expected 'device NAME {'")),
            }
            continue;
        }
        if let Some(name) = fault_name {
            if recovery == Some(true) {
                match tokens.as_slice() {
                    ["}"] if !requirements.is_empty() => recovery = Some(false),
                    [
                        "require",
                        req @ ("fresh_feedback" | "controller_ready" | "operator_approval"),
                    ] if !requirements.contains(req) => requirements.push(*req),
                    _ => return Err(error("invalid, duplicate or empty recovery requirement")),
                }
                continue;
            }
            if tokens == ["recovery", "{"] {
                if recovery.is_some() {
                    return Err(error("duplicate recovery block"));
                }
                recovery = Some(true);
                continue;
            }
            if tokens == ["}"] {
                let mut f = FaultRule::parse(name, &fault_lines).map_err(error)?;
                if recovery.take().is_some() {
                    if f.manual {
                        return Err(error("manual recovery cannot be overridden"));
                    }
                    f.recovery = requirements.drain(..).map(str::to_string).collect();
                }
                if faults.len() >= 32
                    || faults
                        .iter()
                        .any(|other| other.signal == f.signal || other.name == f.name)
                {
                    return Err(error("duplicate fault"));
                }
                faults.push(f);
                fault_name = None;
                fault_lines.clear();
            } else {
                if fault_lines.len() >= 6 {
                    return Err(error("excessive fault directives"));
                }
                fault_lines.push(tokens);
            }
            continue;
        }
        if let Some(name) = event {
            if tokens == ["}"] {
                lifecycle
                    .get_or_insert_with(Lifecycle::default)
                    .compile(name, &steps)
                    .map_err(error)?;
                steps.clear();
                event = None;
            } else {
                if steps.len() >= 4 || tokens.contains(&"{") {
                    return Err(error("invalid event body"));
                }
                steps.push(tokens);
            }
            continue;
        }
        if serving {
            if tokens == ["}"] {
                serving = false;
            } else {
                server.as_mut().unwrap().add(&tokens).map_err(error)?;
            }
            continue;
        }
        if controlling {
            if tokens == ["}"] {
                controlling = false;
            } else {
                control.as_mut().unwrap().add(&tokens).map_err(error)?;
            }
            continue;
        }
        if testing {
            if tokens == ["}"] {
                testing = false;
            } else {
                roundtrip.as_mut().unwrap().add(&tokens).map_err(error)?;
            }
            continue;
        }
        if block.is_none() && policy.is_none() && tokens == ["test", "joint_roundtrip", "{"] {
            if roundtrip.is_some() {
                return Err(error("duplicate roundtrip test"));
            }
            roundtrip = Some(Roundtrip::default());
            testing = true;
            continue;
        }
        if let Some((is_security, mut fields)) = policy.take() {
            if tokens == ["}"] {
                if is_security {
                    security = Some(fields.security().map_err(error)?);
                } else {
                    authority = Some(fields.authority().map_err(error)?);
                }
            } else {
                fields.add(&tokens).map_err(error)?;
                policy = Some((is_security, fields));
            }
            continue;
        }
        if tokens == ["security", "{"] || tokens == ["authority", "{"] {
            let sec = tokens[0] == "security";
            if (sec && (block != Some("ros2") || security.is_some()))
                || (!sec && (block.is_some() || authority.is_some()))
            {
                return Err(error("duplicate or misplaced security/authority block"));
            }
            policy = Some((sec, security::Fields::default()));
            continue;
        }
        if block.is_none() && tokens == ["control", "ros2", "{"] {
            if control.is_some() {
                return Err(error("duplicate control block"));
            }
            controlling = true;
            control = Some(Control::default());
            continue;
        }
        if block.is_none() && tokens == ["server", "ros2", "{"] {
            if server.is_some() {
                return Err(error("duplicate server block"));
            }
            server = Some(Server::default());
            serving = true;
            continue;
        }
        if block.is_none()
            && let ["on", name, "{"] = tokens.as_slice()
        {
            event = Some(*name);
            continue;
        }
        // A device may use one scoped transport or legacy flat declarations.
        let binding = matches!(
            tokens[0],
            "observe"
                | "subscribe"
                | "action"
                | "monitor"
                | "trajectory"
                | "dynamixel"
                | "optional_pair"
                | "fault_topic"
                | "supervisor"
                | "units"
                | "order"
                | "connect"
                | "bind"
        );
        if let Some(kind) = block {
            if tokens == ["}"] {
                if source.is_none() {
                    return Err(error("transport requires a source"));
                }
                block = None;
                continue;
            }
            let valid = match kind {
                "ros2" => matches!(
                    tokens[0],
                    "subscribe"
                        | "action"
                        | "monitor"
                        | "optional_pair"
                        | "fault_topic"
                        | "supervisor"
                ),
                "native" => matches!(
                    tokens.as_slice(),
                    ["observe", "native.v1" | "c.f32" | "c.f64", ..] | ["units" | "order", ..]
                ),
                "stdin" => tokens == ["observe", "stdin"],
                "tcp" => tokens[0] == "connect",
                "udp" => tokens[0] == "bind",
                _ => false,
            };
            if !valid {
                return Err(error("invalid declaration for transport"));
            }
        } else if let [
            "transport",
            kind @ ("ros2" | "native" | "stdin" | "tcp" | "udp"),
            "{",
        ] = tokens.as_slice()
        {
            if has_transport {
                return Err(error("cannot mix transport blocks and flat bindings"));
            }
            block = Some(*kind);
            scoped = true;
            has_transport = true;
            continue;
        } else if binding {
            if scoped {
                return Err(error("binding outside transport block"));
            }
            has_transport = true;
        }
        let mut add = |key: String| -> Result<(), Diagnostic> {
            if joints.len() == LIMIT {
                return Err(error("more than 256 joints"));
            }
            if joints.contains(&key) {
                return Err(error(&format!("duplicate joint '{key}'")));
            }
            joints.push(key);
            Ok(())
        };
        match tokens.as_slice() {
            ["}"] => {
                if source.is_none() {
                    return Err(error("missing observe declaration"));
                }
                if !channels.is_empty()
                    && (!joints.is_empty()
                        || !matches!(
                            source,
                            Some(
                                Source::Stdin
                                    | Source::Tcp { .. }
                                    | Source::Udp { .. }
                                    | Source::Scan { .. }
                            )
                        ))
                {
                    return Err(error(
                        "physical channels require a separate JSON or LaserScan device",
                    ));
                }
                if matches!(source, Some(Source::Scan { .. }))
                    && (channels.len() != 1
                        || !channels
                            .get("ranges")
                            .is_some_and(|c: &Channel| c.unit == "m")
                        || server.is_none())
                {
                    return Err(error(
                        "LaserScan requires one ranges channel in metres and a server",
                    ));
                }
                if joints.is_empty()
                    && channels.is_empty()
                    && !matches!(source, Some(Source::Connection { .. }))
                {
                    return Err(error("missing joint selection"));
                }
                if let Some(rule) = &motion
                    && (!matches!(source, Some(Source::Native { .. } | Source::Ros { .. }))
                        || !joints.contains(&rule.joint))
                {
                    return Err(error("motion requires a declared native joint"));
                }
                let writable_ros = matches!(source, Some(Source::Ros { .. })) && motion.is_some();
                let managed = lifecycle
                    .as_ref()
                    .is_some_and(|plan| !plan.hooks.is_empty());
                if managed && !cancel {
                    return Err(error("native hooks require on fault cancel"));
                }
                if cancel && !(writable_ros || managed) || writable_ros && explicit_ros && !cancel {
                    return Err(error("typed ROS motion requires on fault cancel"));
                }
                if writable_ros != controller.is_some()
                    || writable_ros != bus.is_some()
                    || optional_pair.is_some() && !writable_ros
                {
                    return Err(error(
                        "ROS motion requires trajectory and dynamixel together",
                    ));
                }
                if let Some(pair) = optional_pair
                    && pair.iter().any(|id| motors.contains(id))
                {
                    return Err(error("optional motor also required"));
                }
                if (motion.is_some() || managed) != (stale_ms.is_some() || oneshot)
                    || (oneshot && !matches!(source, Some(Source::Native { .. })))
                {
                    return Err(error(
                        "motion requires supervised telemetry or explicit native oneshot",
                    ));
                }
                {
                    if startup_ms.is_some() != stale_ms.is_some() {
                        return Err(error("supervised motion requires startup_ms"));
                    }
                    let proxy = matches!(source, Some(Source::Ros { .. }))
                        && server
                            .as_ref()
                            .is_some_and(|s| s.endpoints.contains_key("driver"));
                    if (writable_ros || proxy) != fault_topic.is_some()
                        || writable_ros != supervisor.is_some()
                        || writable_ros && fault_topic == supervisor
                    {
                        return Err(error(
                            "ROS motion requires distinct fault_topic and supervisor paths",
                        ));
                    }
                }
                {
                    let buffer = matches!(
                        source,
                        Some(Source::Buffer { .. } | Source::FloatBuffer { .. })
                    );
                    let channel = matches!(source, Some(Source::Channel { .. }));
                    if let Some(Source::Channel { ids, .. }) = &source
                        && ids.len() != joints.len()
                    {
                        return Err(error("expected one channel ID per joint"));
                    }
                    if (buffer || channel) != buffer_unit.is_some() || buffer != order.is_some() {
                        return Err(error("C buffers require units rad|deg and order INDICES"));
                    }
                    if let Some(indices) = &order {
                        let mut sorted = indices.clone();
                        sorted.sort_unstable();
                        if !sorted.into_iter().eq(0..joints.len()) {
                            return Err(error("order must permute all zero-based joint indices"));
                        }
                    }
                }
                closed = true;
            }
            ["fault", name, "{"] => fault_name = Some(*name),
            ["every", interval, "poll", "feedback"] => {
                let ms = interval
                    .strip_suffix("ms")
                    .ok_or_else(|| error("expected interval in ms"))?;
                lifecycle
                    .get_or_insert_with(Lifecycle::default)
                    .add(&["poll_ms", ms])
                    .map_err(error)?;
            }
            ["on", "signal", id, "require", "reconciliation"] => {
                let id = id
                    .parse::<i32>()
                    .ok()
                    .filter(|v| *v > 0)
                    .ok_or_else(|| error("expected positive signal"))?;
                let ids = &mut lifecycle
                    .get_or_insert_with(Lifecycle::default)
                    .flow
                    .reconcile;
                if ids.contains(&id) {
                    return Err(error("duplicate signal policy"));
                }
                ids.push(id);
            }
            ["feedback" | "hook" | "error" | "poll_ms" | "driver", ..] => {
                lifecycle
                    .get_or_insert_with(Lifecycle::default)
                    .add(&tokens)
                    .map_err(error)?;
            }
            ["startup_ms", ms] if startup_ms.is_none() => {
                startup_ms = Some(
                    ms.parse::<u32>()
                        .ok()
                        .filter(|v| (250..=5000).contains(v) && v.to_string() == *ms)
                        .ok_or_else(|| error("startup_ms must be 250..5000"))?,
                );
            }
            ["fault_topic", path] if fault_topic.is_none() && ros_name(path) => {
                fault_topic = Some(path.to_string())
            }
            ["supervisor", path] if supervisor.is_none() && ros_name(path) => {
                supervisor = Some(path.to_string())
            }
            ["lifecycle", "oneshot"] if !oneshot && stale_ms.is_none() => oneshot = true,
            ["lifecycle", "supervised", age] if !oneshot && stale_ms.is_none() => {
                stale_ms = Some(u32::from(
                    index(age)
                        .filter(|ms| (25..=150).contains(ms))
                        .ok_or_else(|| error("expected maximum telemetry age in 25..150 ms"))?,
                ));
            }
            ["motion", key, lo, hi, step, speed] if motion.is_none() && joint_name(key) => {
                let number = |v: &str| {
                    v.parse::<f64>()
                        .ok()
                        .filter(|n| n.is_finite())
                        .ok_or_else(|| error("expected finite motion limits"))
                };
                let rule = Motion {
                    joint: key.to_string(),
                    lower: number(lo)?,
                    upper: number(hi)?,
                    max_step: number(step)?,
                    max_speed: number(speed)?,
                };
                if rule.lower >= rule.upper || rule.max_step <= 0.0 || rule.max_speed <= 0.0 {
                    return Err(error("invalid motion limits"));
                }
                motion = Some(rule);
            }
            ["motion", ..] => {
                return Err(error(
                    "expected one motion JOINT LOWER UPPER MAX_STEP MAX_SPEED",
                ));
            }
            ["observe", ..] if source.is_some() => {
                return Err(error("multiple observe declarations"));
            }
            ["units", unit @ ("rad" | "deg")] if buffer_unit.is_none() => {
                buffer_unit = Some(unit.to_string())
            }
            ["order", indices @ ..]
                if order.is_none() && !indices.is_empty() && indices.len() <= LIMIT =>
            {
                order = Some(
                    indices
                        .iter()
                        .map(|n| {
                            index(n)
                                .map(usize::from)
                                .ok_or_else(|| error("invalid index"))
                        })
                        .collect::<Result<Vec<_>, _>>()?,
                );
            }
            ["observe", "c.channel", lib, symbol, ids @ ..]
                if lib.strip_suffix(".so").is_some_and(identifier)
                    && identifier(symbol)
                    && !ids.is_empty()
                    && ids.len() <= LIMIT =>
            {
                let mut channels = Vec::new();
                for id in ids {
                    let n = id.parse::<u32>().map_err(|_| error("invalid channel ID"))?;
                    if n.to_string() != *id || channels.contains(&n) {
                        return Err(error("invalid or duplicate channel ID"));
                    }
                    channels.push(n);
                }
                source = Some(Source::Channel {
                    library: lib.to_string(),
                    symbol: symbol.to_string(),
                    ids: channels,
                });
            }
            ["observe", "c.f32", lib, symbol]
                if lib.strip_suffix(".so").is_some_and(identifier) && identifier(symbol) =>
            {
                source = Some(Source::FloatBuffer {
                    library: lib.to_string(),
                    symbol: symbol.to_string(),
                });
            }
            ["observe", "c.f64", lib, symbol]
                if lib.strip_suffix(".so").is_some_and(identifier) && identifier(symbol) =>
            {
                source = Some(Source::Buffer {
                    library: lib.to_string(),
                    symbol: symbol.to_string(),
                });
            }
            ["on", "fault", "cancel"] if !cancel => cancel = true,
            ["channel", name, u, count, "frame", frame]
                if identifier(name) && channels.len() < 64 =>
            {
                if channels
                    .insert(
                        name.to_string(),
                        Channel::new(u, count, frame).map_err(error)?,
                    )
                    .is_some()
                {
                    return Err(error("duplicate channel"));
                }
            }
            ["subscribe", "sensor_msgs/LaserScan", topic]
                if ros_name(topic) && source.is_none() =>
            {
                source = Some(Source::Scan {
                    topic: topic.to_string(),
                });
            }
            ["subscribe", "sensor_msgs/JointState", topic]
            | ["observe", "ros2.joint_state", topic]
                if ros_name(topic) && source.is_none() =>
            {
                explicit_ros |= tokens[0] == "subscribe";
                source = Some(Source::Ros {
                    topic: topic.to_string(),
                });
            }
            ["action", "control_msgs/FollowJointTrajectory", path, axes]
            | ["trajectory", path, axes]
                if controller.is_none() && ros_name(path) =>
            {
                let path = if tokens[0] == "action" {
                    explicit_ros = true;
                    path.strip_suffix("/follow_joint_trajectory")
                        .filter(|p| ros_name(p))
                        .ok_or_else(|| error("expected controller/follow_joint_trajectory"))?
                } else {
                    *path
                };
                let n = index(axes)
                    .filter(|x| *x > 0)
                    .ok_or_else(|| error("invalid axis count"))?;
                controller = Some((path.to_string(), n));
            }
            [
                "monitor",
                "dynamixel_interfaces/DynamixelState",
                path,
                ids @ ..,
            ]
            | ["dynamixel", path, ids @ ..]
                if bus.is_none() && ros_name(path) && !ids.is_empty() =>
            {
                bus = Some(if tokens[0] == "monitor" {
                    explicit_ros = true;
                    path.to_string()
                } else {
                    format!("{path}/dxl_state")
                });
                for id in ids {
                    let (first, last) = id.split_once("..").unwrap_or((id, id));
                    let (Some(a), Some(b)) = (motor_id(first), motor_id(last)) else {
                        return Err(error("invalid motor ID"));
                    };
                    if a > b {
                        return Err(error("reversed motor range"));
                    }
                    for num in a..=b {
                        if motors.contains(&num) {
                            return Err(error("duplicate motor"));
                        }
                        motors.push(num);
                    }
                }
            }
            ["optional_pair", a, b] if optional_pair.is_none() && a != b => {
                let (Some(a), Some(b)) = (motor_id(a), motor_id(b)) else {
                    return Err(error("invalid motor pair"));
                };
                optional_pair = Some([a, b]);
            }
            [op @ ("connect" | "bind"), addr, "json"] if block.is_some() && source.is_none() => {
                let endpoint = addr
                    .parse::<std::net::SocketAddr>()
                    .ok()
                    .filter(|a| a.port() != 0 && !a.ip().is_unspecified() && !a.ip().is_multicast())
                    .ok_or_else(|| error("expected a specific IP:PORT"))?;
                source = Some(if *op == "connect" {
                    Source::Tcp { connect: endpoint }
                } else {
                    Source::Udp { bind: endpoint }
                });
            }
            ["observe", "stdin"] => source = Some(Source::Stdin),
            ["observe", "native.v1", lib]
                if [".so", ".dll", ".dylib"]
                    .iter()
                    .any(|suffix| lib.strip_suffix(suffix).is_some_and(identifier)) =>
            {
                source = Some(Source::Native {
                    library: lib.to_string(),
                })
            }
            ["observe", ..] => {
                return Err(error(
                    "invalid observe source or arguments for this HARD version",
                ));
            }
            [kind @ ("expect" | "controller"), "members", members @ ..] if !members.is_empty() => {
                let list = if *kind == "expect" {
                    &mut expected
                } else {
                    &mut controller_joints
                };
                for &name in members {
                    if !joint_name(name) || list.len() >= LIMIT || list.iter().any(|n| n == name) {
                        return Err(error("invalid or duplicate joint contract"));
                    }
                    list.push(name.to_string());
                }
            }
            [kind @ ("expect" | "controller"), "joints", prefix, span] if identifier(prefix) => {
                let (a, b) = span
                    .split_once("..")
                    .and_then(|(l, r)| Some((index(l)?, index(r)?)))
                    .filter(|(a, b)| a <= b)
                    .ok_or_else(|| error("invalid joint contract range"))?;
                let list = if *kind == "expect" {
                    &mut expected
                } else {
                    &mut controller_joints
                };
                for i in a..=b {
                    let name = format!("{prefix}{i}");
                    if list.len() >= LIMIT || list.contains(&name) {
                        return Err(error("duplicate or excessive joint contract"));
                    }
                    list.push(name);
                }
            }
            ["joint", key] if joint_name(key) => add(key.to_string())?,
            ["joints", prefix, span] if identifier(prefix) => {
                let bounds = span
                    .split_once("..")
                    .and_then(|(a, b)| Some((index(a)?, index(b)?)));
                let (a, b) = bounds
                    .filter(|(a, b)| a <= b)
                    .ok_or_else(|| error("expected inclusive range 0..255 or a subset"))?;
                for n in a..=b {
                    add(format!("{prefix}{n}"))?
                }
            }
            _ => return Err(error("expected observe, joint, joints, or '}'")),
        }
    }
    let eof = |msg: &str| Diagnostic {
        line: text.lines().count() + 1,
        message: msg.into(),
    };
    if version.is_none() {
        return Err(eof("missing version"));
    }
    let device = device.ok_or_else(|| eof("missing device"))?;
    if !closed {
        return Err(eof("missing '}'"));
    }
    if !faults.is_empty() {
        if bus.is_none() || !cancel || !matches!(source, Some(Source::Ros { .. })) {
            return Err(eof(
                "fault rules require supervised ROS motor feedback and on fault cancel",
            ));
        }
        let plan = lifecycle.get_or_insert_with(Lifecycle::default);
        let age = stale_ms
            .as_mut()
            .ok_or_else(|| eof("faults require supervised lifecycle"))?;
        for rule in &faults {
            rule.bind(plan, age).map_err(eof)?
        }
    }
    if let Some(plan) = &lifecycle {
        plan.flow.validate(plan, server.as_ref()).map_err(eof)?;
        plan.validate(source.as_ref().unwrap(), stale_ms)
            .map_err(eof)?;
    }
    if !expected.is_empty() && joints != expected {
        return Err(eof("joint names or order differ from expected model"));
    }
    if let Some((_, axes)) = &controller {
        if controller_joints.is_empty() && joints.len() == usize::from(*axes) {
            controller_joints = joints.clone()
        }
        if controller_joints.len() != usize::from(*axes)
            || controller_joints.iter().any(|j| !joints.contains(j))
            || motion
                .as_ref()
                .is_none_or(|m| !controller_joints.contains(&m.joint))
        {
            // Older profiles can observe more than one controller. Never infer a subset.
            if !controller_joints.is_empty() || !expected.is_empty() {
                return Err(eof(
                    "controller joint contract must match axes and include motion target",
                ));
            }
        }
    } else if !controller_joints.is_empty() {
        return Err(eof("controller joints require supervised trajectory"));
    }
    if authority.is_some()
        && let Some(topic) = supervisor.as_deref()
        && (matches!(topic, "/rosout" | "/parameter_events" | "/clock")
            || bus.as_deref() == Some(topic)
            || controller.as_ref().is_some_and(|(name, _)| {
                topic == format!("{name}/controller_state")
                    || topic.starts_with(&format!("{name}/follow_joint_trajectory/"))
            }))
    {
        return Err(eof("console supervisor requires a dedicated grant topic"));
    }
    if let Some(a) = &authority
        && (!security
            .as_ref()
            .is_some_and(|s| s.mode == "enforce" && s.enclave.as_ref() != Some(&a.enclave))
            || stale_ms != Some(a.timeout_ms)
            || supervisor.is_none()
            || controller.is_none()
            || !cancel
            || server.is_some()
            || control.is_some())
    {
        return Err(eof(
            "console authority requires an isolated supervised session, distinct enforced enclaves, matching timeout and fault cancellation",
        ));
    }
    let result = Device {
        capabilities: Default::default(),
        socket_server: None,
        start_ready: false,
        roundtrip,
        security,
        authority,
        interface: None,
        controller_joints,
        faults,
        channels,
        requires,
        control,
        server,
        lifecycle,
        hard: version.unwrap(),
        stale_ms,
        buffer_unit,
        order,
        startup_ms,
        fault_topic,
        supervisor,
        trajectory: controller
            .zip(bus)
            .map(|((controller, axes), bus)| Trajectory {
                action: format!("{controller}/follow_joint_trajectory"),
                controller,
                axes,
                motor_topic: bus,
                cancel_on_fault: true,
                motors,
                optional_pair,
            }),
        motion,
        device,
        source: source.ok_or_else(|| eof("missing source"))?,
        joints,
    };
    if let Some(t) = &result.roundtrip {
        t.validate(&result).map_err(eof)?;
    }
    if let Some(server) = &result.server {
        server.validate(&result).map_err(eof)?;
    }
    if let Some(c) = &result.control {
        c.validate(&result).map_err(eof)?;
    }
    Ok(result)
}

/// One input frame. Positions are radians in the order given by names.
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Frame {
    pub names: Vec<String>,
    pub positions: Vec<f64>,
}

impl Device {
    /// Optional motion permission.
    pub fn motion(&self) -> Option<&Motion> {
        self.motion.as_ref()
    }
    /// Identifier from the device header.
    pub fn name(&self) -> &str {
        &self.device
    }
    /// Provider configuration without opening a library.
    pub fn source(&self) -> &Source {
        &self.source
    }
    /// Expanded joint names in declaration order.
    pub fn joints(&self) -> &[String] {
        &self.joints
    }
    /// Select a subset by name and return it in declaration order.
    pub fn select(&self, frame: Frame) -> Result<Vec<f64>, String> {
        if frame.names.len() != frame.positions.len() {
            return Err("names and positions differ in length".into());
        }
        let mut data = HashMap::new();
        for (key, value) in frame.names.into_iter().zip(frame.positions) {
            if !value.is_finite() {
                return Err(format!("non-finite position for {key}"));
            }
            if data.insert(key, value).is_some() {
                return Err("duplicate sample name".into());
            }
        }
        self.joints
            .iter()
            .map(|k| {
                data.get(k)
                    .copied()
                    .ok_or_else(|| format!("missing joint '{k}'"))
            })
            .collect()
    }
}
