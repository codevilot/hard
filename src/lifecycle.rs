//! Explicit lifecycle bindings. Descriptions are data, never shell commands.
use crate::{Source, identifier, ros_name};
use serde::Serialize;
use std::collections::BTreeMap;

#[derive(Debug, Default, Serialize)]
pub struct Lifecycle {
    pub flow: crate::flow::Flow,
    pub hooks: BTreeMap<String, String>,
    pub errors: BTreeMap<i32, String>,
    pub driver: BTreeMap<String, String>,
    pub poll_ms: Option<u32>,
}

impl Lifecycle {
    pub(crate) fn add(&mut self, tokens: &[&str]) -> Result<(), &'static str> {
        let ok = match tokens {
            [
                "hook",
                op @ ("connect" | "power_on" | "power_off" | "cancel" | "disconnect"),
                symbol,
            ] if identifier(symbol)
                && !symbol.starts_with("hard_")
                && !self.hooks.values().any(|existing| existing == symbol) =>
            {
                self.hooks
                    .insert(op.to_string(), symbol.to_string())
                    .is_none()
            }
            ["error", raw, name] if identifier(name) && name.len() <= 64 => {
                let code = raw.parse::<i32>().map_err(|_| "invalid error code")?;
                code != 0 && self.errors.insert(code, name.to_string()).is_none()
            }
            ["poll_ms", ms] if self.poll_ms.is_none() => {
                self.poll_ms = ms.parse().ok().filter(|n| (5..=100).contains(n));
                self.poll_ms.is_some()
            }
            ["driver", role, value]
                if match *role {
                    "sdk" | "plugin" | "manager" => {
                        value.strip_suffix(".so").is_some_and(identifier)
                    }
                    "set_bool" => ros_name(value),
                    "daemon" | "launch" => value.strip_suffix(".launch.py").is_some_and(identifier),
                    "package" => identifier(value),
                    "init" => *value == "s6",
                    "stop" => *value == "SIGINT" || *value == "SIGTERM",
                    _ => false,
                } =>
            {
                self.driver
                    .insert(role.to_string(), value.to_string())
                    .is_none()
            }
            _ => false,
        };
        ok.then_some(())
            .ok_or("invalid or duplicate lifecycle directive")
    }
    pub(crate) fn validate(&self, source: &Source, age: Option<u32>) -> Result<(), &'static str> {
        let age = age.ok_or("lifecycle bindings require supervised telemetry")?;
        if self.poll_ms.is_some_and(|ms| ms >= age) {
            return Err("poll_ms must be shorter than maximum sample age");
        }
        if !self.hooks.is_empty()
            && (self.hooks.len() != 5 || !matches!(source, Source::Native { .. }))
        {
            return Err("declare all five hooks on a native provider");
        }
        if !self.driver.is_empty()
            && (self.driver.len() != 9 || !matches!(source, Source::Ros { .. }))
        {
            return Err("external driver requires all nine ROS driver fields");
        }
        Ok(())
    }
}
