//! Explicit lifecycle bindings. Descriptions are data, never shell commands.
use crate::{Source, identifier, ros_name};
use serde::Serialize;
use std::collections::BTreeMap;

#[derive(Debug, Serialize)]
pub struct Feedback {
    pub symbol: String,
    pub ready: i32,
    pub off: i32,
}

#[derive(Debug, Default, Serialize)]
pub struct Lifecycle {
    #[serde(skip_serializing_if = "Option::is_none")]
    pub feedback: Option<Feedback>,
    pub flow: crate::flow::Flow,
    pub hooks: BTreeMap<String, String>,
    pub errors: BTreeMap<i32, String>,
    pub driver: BTreeMap<String, String>,
    pub poll_ms: Option<u32>,
}

impl Lifecycle {
    pub(crate) fn add(&mut self, tokens: &[&str]) -> Result<(), &'static str> {
        let ok = match tokens {
            ["feedback", "c.status", symbol, "ready", ready, "off", off]
                if self.feedback.is_none()
                    && identifier(symbol)
                    && !symbol.starts_with("hard_") =>
            {
                let ready = ready.parse().map_err(|_| "invalid ready state")?;
                let off = off.parse().map_err(|_| "invalid off state")?;
                if ready == off || ready == i32::MIN || off == i32::MIN {
                    return Err("expected distinct feedback states");
                }
                self.feedback = Some(Feedback {
                    symbol: symbol.to_string(),
                    ready,
                    off,
                });
                true
            }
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
        if age.is_none()
            && matches!(source, Source::Ros { .. })
            && self.driver.len() == 1
            && self.driver.contains_key("set_bool")
            && self.flow.requests.len() == 2
            && self.flow.reconcile.is_empty()
            && self.poll_ms.is_none()
            && self.hooks.is_empty()
        {
            return Ok(());
        }
        let age = age.ok_or("lifecycle bindings require supervised telemetry")?;
        if self.poll_ms.is_some_and(|ms| ms >= age) {
            return Err("poll_ms must be shorter than maximum sample age");
        }
        if let Some(fb) = &self.feedback {
            let Source::Channel { symbol, ids, .. } = source else {
                return Err("c.status requires c.channel");
            };
            if ids.len() != 1
                || self.hooks.len() != 5
                || !self.driver.is_empty()
                || symbol == &fb.symbol
                || self.hooks.values().any(|s| s == symbol || *s == fb.symbol)
            {
                return Err("c.status requires one channel and five distinct hooks");
            }
            return Ok(());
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
