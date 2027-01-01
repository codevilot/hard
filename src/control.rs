//! Outbound commands for an already running, independently supervised ROS driver.
use crate::{Device, Source, ros_name};
use serde::Serialize;
use std::collections::BTreeSet;

#[derive(Default, Debug, Serialize)]
pub struct Control {
    pub service: String,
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
    first: String,
    last: String,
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
                self.routes.push(Route {
                    action: path.to_string(),
                    first: first.to_string(),
                    last: last.to_string(),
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
            let (a, b) = (index(&r.first)?, index(&r.last)?);
            if a > b || !(a..=b).all(|i| assigned.insert(i)) || !paths.insert(&r.action) {
                return Err("overlapping or reversed controller range");
            }
        }
        Ok(())
    }
    pub fn route<'a>(&'a self, joints: &[String], joint: &str) -> Option<&'a str> {
        let index = |key: &str| joints.iter().position(|v| v == key);
        let i = index(joint)?;
        self.routes.iter().find_map(|r| {
            (index(&r.first)?..=index(&r.last)?)
                .contains(&i)
                .then_some(r.action.as_str())
        })
    }
}
