//! Outbound commands for an already running, independently supervised ROS driver.
use crate::{Device, Source, ros_name};
use serde::Serialize;
use std::collections::BTreeSet;

#[derive(Default, Debug, Serialize)]
pub struct Control {
    pub service: String,
    pub identity: String,
    pub scope: String,
    pub start_effect: String,
    pub stop_effect: String,
    pub supervisor: String,
    pub fault_topic: String,
    pub age_ms: u32,
    pub duration_ms: u32,
    pub max_step: f64,
    pub tolerance: f64,
    pub routes: Vec<Route>,
}
#[derive(Debug, Serialize)]
pub struct Route {
    pub action: String,
    pub members: Vec<String>,
}
fn positive(text: &str) -> Result<f64, &'static str> {
    text.parse::<f64>()
        .ok()
        .filter(|n| n.is_finite() && *n > 0.)
        .ok_or("expected a positive finite number")
}
impl Control {
    pub(crate) fn add(&mut self, t: &[&str]) -> Result<(), &'static str> {
        match t {
            ["identity", model, "scope", scope]
                if self.identity.is_empty()
                    && crate::identifier(model)
                    && crate::identifier(scope) =>
            {
                self.identity = model.to_string();
                self.scope = scope.to_string();
            }
            [
                "action",
                "control_msgs/FollowJointTrajectory",
                path,
                "members",
                names @ ..,
            ] if ros_name(path)
                && path.ends_with("/follow_joint_trajectory")
                && !names.is_empty() =>
            {
                self.routes.push(Route {
                    action: path.to_string(),
                    members: names.iter().map(|s| s.to_string()).collect(),
                });
            }
            ["service", "std_srvs/SetBool", path] if self.service.is_empty() && ros_name(path) => {
                self.service = path.to_string()
            }
            ["start", label] if self.start_effect.is_empty() && crate::identifier(label) => {
                self.start_effect = label.to_string()
            }
            ["stop", label] if self.stop_effect.is_empty() && crate::identifier(label) => {
                self.stop_effect = label.to_string()
            }
            ["supervisor", path, age] if self.supervisor.is_empty() && ros_name(path) => {
                self.supervisor = path.to_string();
                self.age_ms = age
                    .strip_suffix("ms")
                    .and_then(|v| v.parse().ok())
                    .filter(|n| (25..=150).contains(n))
                    .ok_or("expected supervisor age 25ms..150ms")?;
            }
            ["fault_topic", path] if self.fault_topic.is_empty() && ros_name(path) => {
                self.fault_topic = path.to_string()
            }
            [
                "action",
                "control_msgs/FollowJointTrajectory",
                path,
                first,
                "through",
                last,
            ] if ros_name(path) && path.ends_with("/follow_joint_trajectory") => {
                // Legacy ranges expand by name, never by editable observation order.
                let prefix = first.trim_end_matches(|c: char| c.is_ascii_digit());
                let a = first[prefix.len()..]
                    .parse::<u32>()
                    .map_err(|_| "use explicit action members")?;
                let b = last
                    .strip_prefix(prefix)
                    .and_then(|s| s.parse::<u32>().ok())
                    .ok_or("use explicit action members")?;
                if a > b
                    || b - a >= crate::LIMIT as u32
                    || format!("{prefix}{a}") != *first
                    || format!("{prefix}{b}") != *last
                {
                    return Err("invalid numeric controller range; use explicit members");
                }
                self.routes.push(Route {
                    action: path.to_string(),
                    members: (a..=b).map(|n| format!("{prefix}{n}")).collect(),
                });
            }
            ["single_joint", ms, "max_step", delta, "tolerance", tol] if self.duration_ms == 0 => {
                self.duration_ms = ms
                    .strip_suffix("ms")
                    .and_then(|v| v.parse().ok())
                    .filter(|n| (2000..=5000).contains(n))
                    .ok_or("expected 2000ms..5000ms")?;
                self.max_step = positive(delta)?;
                self.tolerance = positive(tol)?;
                if self.max_step > 0.01 || self.tolerance >= self.max_step / 2. {
                    return Err("invalid step or tolerance");
                }
            }
            _ => return Err("invalid or duplicate control binding"),
        }
        Ok(())
    }
    pub(crate) fn validate(&self, d: &Device) -> Result<(), &'static str> {
        let Source::Ros { topic } = d.source() else {
            return Err("control requires ROS JointState");
        };
        if d.motion().is_some()
            || d.lifecycle.is_some()
            || self.service.is_empty()
            || self.supervisor.is_empty()
            || self.start_effect.is_empty()
            || self.stop_effect.is_empty()
            || self.routes.is_empty()
            || self.duration_ms == 0
        {
            return Err(
                "control requires an independent driver, effects, supervisor and bounded actions",
            );
        }
        let mut paths = BTreeSet::from([topic.as_str()]);
        if let Some(server) = &d.server {
            paths.extend(server.endpoints.values().map(String::as_str));
            paths.extend(server.telemetry.paths());
        }
        for path in [&self.service, &self.supervisor, &self.fault_topic] {
            if !path.is_empty() && !paths.insert(path) {
                return Err("overlapping control endpoints");
            }
        }
        let mut assigned = BTreeSet::new();
        let index = |key: &str| {
            d.joints()
                .iter()
                .position(|v| v == key)
                .ok_or("unknown control joint")
        };
        for r in &self.routes {
            for member in &r.members {
                if !assigned.insert(index(member)?) {
                    return Err("duplicate action member");
                }
            }
            if !paths.insert(&r.action) {
                return Err("overlapping or reversed controller range");
            }
        }
        Ok(())
    }
    pub fn route<'a>(&'a self, joints: &[String], joint: &str) -> Option<&'a str> {
        if !joints.iter().any(|n| n == joint) {
            return None;
        }
        self.routes
            .iter()
            .find(|r| r.members.iter().any(|n| n == joint))
            .map(|r| r.action.as_str())
    }
}
