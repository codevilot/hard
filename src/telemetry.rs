//! Typed, read-only mappings and threshold events for ROS servers.
use crate::{Device, Server, Source, identifier, ros_name};
use serde::Serialize;
use std::collections::{BTreeMap, BTreeSet};

#[derive(Debug, Default, Serialize, PartialEq)]
pub struct Telemetry {
    pub freshness_ms: Option<u32>,
    pub sample_hz: Option<u32>,
    pub fields: BTreeMap<String, Field>,
    pub outputs: BTreeMap<String, String>,
    pub rules: Vec<Rule>,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub states: Vec<(String, String)>,
    #[serde(skip_serializing_if = "BTreeMap::is_empty")]
    pub recovery: BTreeMap<String, f64>,
    pub labels: BTreeMap<String, i32>,
}

#[derive(Debug, Serialize, PartialEq)]
pub struct Field {
    kind: String,
    source: String,
    scale: f64,
    offset: f64,
}

#[derive(Debug, Serialize, PartialEq)]
pub struct Rule {
    field: String,
    op: String,
    threshold: f64,
    event: String,
    inhibit: bool,
}

fn number(s: &str) -> Result<f64, &'static str> {
    s.parse::<f64>()
        .ok()
        .filter(|x| x.is_finite())
        .ok_or("expected finite number")
}

impl Telemetry {
    fn field(
        &mut self,
        name: &str,
        kind: &str,
        source: &str,
        scale: f64,
        offset: f64,
    ) -> Result<(), &'static str> {
        if !identifier(name) || self.fields.len() >= 64 || self.fields.contains_key(name) {
            return Err("invalid, duplicate or excessive telemetry fields");
        }
        self.fields.insert(
            name.into(),
            Field {
                kind: kind.into(),
                source: source.into(),
                scale,
                offset,
            },
        );
        Ok(())
    }

    pub(crate) fn add(&mut self, t: &[&str]) -> Result<(), &'static str> {
        match t {
            ["freshness", ms] if self.freshness_ms.is_none() => {
                let ms = ms
                    .strip_suffix("ms")
                    .and_then(|s| s.parse().ok())
                    .filter(|m| (25..=5000).contains(m))
                    .ok_or("expected 25ms..5000ms")?;
                self.freshness_ms = Some(ms);
            }
            ["sample", rate] if self.sample_hz.is_none() => {
                self.sample_hz = Some(
                    rate.strip_suffix("hz")
                        .and_then(|s| s.parse().ok())
                        .filter(|h| (1..=20).contains(h))
                        .ok_or("expected 1hz..20hz")?,
                );
            }
            ["map", name, "joint", src, "scale", factor, "offset", bias] => {
                self.field(name, "joint", src, number(factor)?, number(bias)?)?
            }
            [
                "input",
                kind @ ("std_msgs/Float64" | "std_msgs/Bool" | "std_msgs/Int32"),
                path,
                name,
            ] if ros_name(path) => self.field(name, kind, path, 1., 0.)?,
            ["input", kind, path, name, "field", member]
                if ros_name(path)
                    && identifier(member)
                    && !member.starts_with('_')
                    && kind.split_once('/').is_some_and(|(pkg, ty)| {
                        matches!(pkg, "sensor_msgs" | "geometry_msgs" | "std_msgs")
                            && identifier(ty)
                            && !ty.starts_with('_')
                    }) =>
            {
                self.field(name, &format!("{kind}.{member}"), path, 1., 0.)?
            }
            ["publish", "std_msgs/Float64", path, name]
                if ros_name(path) && identifier(name) && !self.outputs.contains_key(*name) =>
            {
                self.outputs.insert(name.to_string(), path.to_string());
            }
            [
                "when",
                field,
                op @ ("<" | "<=" | ">" | ">=" | "==" | "!="),
                value,
                action @ ("emit" | "inhibit_start"),
                event,
            ] if identifier(event)
                && self.rules.len() < 64
                && !self.rules.iter().any(|r| r.event == *event) =>
            {
                self.rules.push(Rule {
                    field: field.to_string(),
                    op: op.to_string(),
                    threshold: number(value)?,
                    event: event.to_string(),
                    inhibit: *action == "inhibit_start",
                });
            }
            ["state", name, "when", event]
                if identifier(name)
                    && !matches!(*name, "NORMAL" | "UNKNOWN")
                    && self.rules.iter().any(|r| r.event == *event)
                    && !self.states.iter().any(|(n, e)| n == name || e == event) =>
            {
                self.states.push((name.to_string(), event.to_string()))
            }
            ["recover", event, "below", value] if !self.recovery.contains_key(*event) => {
                let v = number(value)?;
                if !self.rules.iter().any(|r| {
                    r.event == *event && matches!(r.op.as_str(), ">" | ">=") && v < r.threshold
                }) {
                    return Err("expected lower recovery threshold for a preceding high event");
                }
                self.recovery.insert(event.to_string(), v);
            }
            ["classify", label, id]
                if (identifier(label) || *label == "*") && !self.labels.contains_key(*label) =>
            {
                self.labels.insert(
                    label.to_string(),
                    id.parse().map_err(|_| "expected error code")?,
                );
            }
            _ => return Err("unsupported or duplicate server binding"),
        }
        Ok(())
    }

    pub(crate) fn validate(&self, d: &Device, server: &Server) -> Result<(), &'static str> {
        let ep = &server.endpoints;
        let driver = ep.contains_key("driver");
        let sensor = d.stale_ms().is_none();
        let c = sensor
            && matches!(
                d.source(),
                Source::Buffer { .. } | Source::FloatBuffer { .. } | Source::Channel { .. }
            );
        if sensor != self.freshness_ms.is_some() || c != self.sample_hz.is_some() {
            return Err(
                "servers without supervised sessions require freshness and only C sensors require sample",
            );
        }
        if let (Some(rate), Some(ms)) = (self.sample_hz, self.freshness_ms)
            && rate * ms <= 1000
        {
            return Err("freshness must exceed one sample interval");
        }
        if !self.labels.is_empty()
            && (!driver
                || self.labels.values().any(|v| {
                    !d.lifecycle
                        .as_ref()
                        .is_some_and(|l| l.errors.contains_key(v))
                }))
        {
            return Err("classification requires declared driver error codes");
        }
        if (!self.rules.is_empty() || !self.labels.is_empty()) && !ep.contains_key("errors") {
            return Err("events require an errors publisher");
        }
        if self
            .rules
            .iter()
            .any(|r| !self.fields.contains_key(&r.field) || r.inhibit && !driver)
        {
            return Err("rule requires a known field and inhibit_start requires a driver");
        }
        let mut paths: BTreeSet<&str> = ep.values().map(String::as_str).collect();
        if let Source::Ros { topic } | Source::Scan { topic } = d.source() {
            paths.insert(topic);
        }
        paths.extend(d.fault_topic.as_deref());
        paths.extend(d.supervisor.as_deref());
        if let Some(t) = d.trajectory() {
            paths.extend([t.action.as_str(), t.motor_topic.as_str()]);
        }
        for f in self.fields.values() {
            if f.kind == "joint" {
                if !d.joints().contains(&f.source)
                    || ep.contains_key("power") && !ep.contains_key("joints")
                {
                    return Err("joint mapping requires an observable joint");
                }
            } else if !paths.insert(&f.source) {
                return Err("overlapping input topic");
            }
        }
        for (name, path) in &self.outputs {
            if !self.fields.contains_key(name) || !paths.insert(path) {
                return Err("invalid or overlapping telemetry output");
            }
        }
        Ok(())
    }
}

impl Telemetry {
    pub(crate) fn paths(&self) -> impl Iterator<Item = &str> {
        self.fields
            .values()
            .filter(|f| f.kind != "joint")
            .map(|f| f.source.as_str())
            .chain(self.outputs.values().map(String::as_str))
    }
}
