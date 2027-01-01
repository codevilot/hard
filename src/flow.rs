//! Compile event bodies to bounded operations. Never evaluate user expressions.
use crate::Lifecycle;
use serde::Serialize;
use std::collections::BTreeMap;

#[derive(Debug, Serialize)]
pub struct Forward {
    pub discover_ms: u32,
    pub reply_ms: u32,
}

#[derive(Default, Debug, Serialize)]
pub struct Flow {
    pub requests: BTreeMap<String, Forward>,
    pub inhibit_start: bool,
    pub reconcile: Vec<i32>,
}

fn millis(s: &str, max: u32) -> Result<u32, &'static str> {
    s.strip_suffix("ms")
        .and_then(|v| v.parse().ok())
        .filter(|v| (1..=max).contains(v))
        .ok_or("invalid or excessive timeout")
}

impl Lifecycle {
    pub(crate) fn compile(&mut self, name: &str, body: &[Vec<&str>]) -> Result<(), &'static str> {
        let lines: Vec<_> = body.iter().map(Vec::as_slice).collect();
        match (name, lines.as_slice()) {
            ("connect", [["call", f], ["verify", "connected"]])
            | ("power_on", [["require", "off"], ["call", f], ["verify", "ready"]])
            | ("power_off", [["require", "ready"], ["call", f], ["verify", "off"]])
            | ("cancel" | "disconnect", [["call", f]]) => self.add(&["hook", name, f]),
            (
                "start" | "stop",
                [
                    ["require", "unique", "client", wait],
                    ["forward", "client", value, "once"],
                    ["await", "reply", timeout],
                    ["on", "unknown", "lock"],
                ],
            ) => {
                if *value != if name == "start" { "true" } else { "false" } {
                    return Err("start must forward true and stop must forward false");
                }
                let rule = Forward {
                    discover_ms: millis(wait, 1000)?,
                    reply_ms: millis(timeout, 8000)?,
                };
                if self.flow.requests.insert(name.to_owned(), rule).is_some() {
                    return Err("duplicate driver event");
                }
                Ok(())
            }
            ("driver_error", [["inhibit", "start"], ["publish", "errors"]])
                if !self.flow.inhibit_start =>
            {
                self.flow.inhibit_start = true;
                Ok(())
            }
            _ => Err("unsupported event or missing, duplicate or out-of-order steps"),
        }
    }
}

impl Flow {
    pub(crate) fn validate(
        &self,
        plan: &Lifecycle,
        server: Option<&crate::Server>,
    ) -> Result<(), &'static str> {
        if !self.requests.is_empty() || self.inhibit_start {
            let server = server.ok_or("driver events require a ROS driver server")?;
            if self.requests.len() != 2 || plan.driver.is_empty() {
                return Err("driver events require start, stop and an external driver");
            }
            if self.inhibit_start && !server.endpoints.contains_key("errors") {
                return Err("driver_error requires errors publisher");
            }
        }
        if self
            .reconcile
            .iter()
            .any(|id| !plan.errors.contains_key(id))
        {
            return Err("signal policy requires a declared error code");
        }
        Ok(())
    }
}
