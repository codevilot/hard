//! Validate inbound ROS interfaces independently of the device transport.
use crate::{Device, Source, ros_name};
use serde::Serialize;
use std::collections::BTreeMap;

#[derive(Default, Debug, Serialize)]
pub struct Server {
    pub telemetry: crate::telemetry::Telemetry,
    pub endpoints: BTreeMap<String, String>,
    pub rates: BTreeMap<String, u32>,
}

impl Server {
    pub(crate) fn add(&mut self, fields: &[&str]) -> Result<(), &'static str> {
        let (key, path, rate) = match fields {
            [
                "service",
                "std_srvs/SetBool",
                path,
                op @ ("power" | "driver"),
            ] => (*op, *path, None),
            ["client", "std_srvs/SetBool", path, "driver"] => ("client", *path, None),
            [
                "service",
                "std_srvs/Trigger",
                path,
                op @ ("reset" | "cancel" | "status"),
            ] => (*op, *path, None),
            [
                "publish",
                "diagnostic_msgs/DiagnosticArray",
                path,
                "diagnostics",
                hz,
            ] => ("diagnostics", *path, Some(*hz)),
            ["publish", "std_msgs/String", path, "errors"] => ("errors", *path, None),
            ["publish", "std_msgs/String", path, "state", "on_receive"] => ("state", *path, None),
            [
                "publish",
                "sensor_msgs/JointState",
                path,
                "joints",
                "on_receive",
            ] => ("joints", *path, None),
            ["publish", "std_msgs/String", path, "state", hz] => ("state", *path, Some(*hz)),
            ["publish", "sensor_msgs/JointState", path, "joints", hz] => {
                ("joints", *path, Some(*hz))
            }
            [
                "action_server",
                "control_msgs/FollowJointTrajectory",
                path,
                "move",
            ] => ("move", *path, None),
            _ => return self.telemetry.add(fields),
        };
        if !ros_name(path)
            || self.endpoints.contains_key(key)
            || self.endpoints.values().any(|v| v == path)
        {
            return Err("invalid or duplicate server endpoint");
        }
        if let Some(hz) = rate {
            let n = hz
                .strip_suffix("hz")
                .and_then(|s| s.parse::<u32>().ok())
                .filter(|v| (1..=100).contains(v))
                .ok_or("expected 1hz..100hz")?;
            self.rates.insert(key.into(), n);
        }
        self.endpoints.insert(key.into(), path.into());
        Ok(())
    }

    pub(crate) fn validate(&self, d: &Device) -> Result<(), &'static str> {
        let ep = &self.endpoints;
        let has = |name: &str| ep.contains_key(name);
        self.telemetry.validate(d, self)?;
        if d.lifecycle.is_none() {
            if ep.keys().any(|k| {
                !matches!(
                    k.as_str(),
                    "status" | "joints" | "state" | "errors" | "diagnostics"
                )
            }) || ep.is_empty() && self.telemetry.outputs.is_empty()
            {
                return Err("observation server requires read-only endpoints");
            }
            return match d.source() {
                Source::Scan { topic }
                    if !has("joints")
                        && !ep.values().any(|v| v == topic)
                        && (has("status") || has("state")) =>
                {
                    Ok(())
                }
                Source::Ros { topic } if !ep.values().any(|v| v == topic) => Ok(()),
                Source::Channel { .. } | Source::Buffer { .. } | Source::FloatBuffer { .. } => {
                    Ok(())
                }
                _ => Err("unsupported or overlapping observation source"),
            };
        }
        let plan = d
            .lifecycle
            .as_ref()
            .ok_or("server requires supervised lifecycle")?;
        match d.source() {
            Source::Native { .. } | Source::Channel { .. } if !plan.hooks.is_empty() => {
                if has("driver") || has("client") || !has("power") {
                    return Err("native server requires a power service and no driver proxy");
                }
                if has("move") && d.motion().is_none() {
                    return Err("action server requires a bounded motion rule");
                }
                if has("joints")
                    && (d.joints().len() != 1 || (d.motion().is_none() && plan.feedback.is_none()))
                {
                    return Err("native joint publication requires one monitored motion joint");
                }
            }
            Source::Ros { topic } if !plan.driver.is_empty() => {
                if !has("client")
                    || ep.get("driver") != plan.driver.get("set_bool")
                    || has("power")
                    || has("move")
                    || has("reset")
                    || has("cancel")
                {
                    return Err(
                        "ROS driver requires matching public service and distinct upstream client",
                    );
                }
                if d.fault_topic.as_ref() == Some(topic) {
                    return Err("fault topic overlaps joint input");
                }
                if ep.values().any(|v| {
                    v == topic
                        || Some(v) == d.fault_topic.as_ref()
                        || Some(v) == d.supervisor.as_ref()
                        || d.trajectory()
                            .is_some_and(|t| v == &t.motor_topic || v == &t.action)
                }) {
                    return Err("server endpoint overlaps transport");
                }
            }
            _ => return Err("expected native hooks or external ROS driver"),
        }
        Ok(())
    }
}
