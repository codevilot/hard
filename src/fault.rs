//! Bind supervised ROS predicates to the existing diagnostic ABI.
use crate::Lifecycle;
use serde::{Deserialize, Serialize};

#[derive(Debug, Serialize)]
pub struct FaultRule {
    pub name: String,
    pub signal: i32,
    pub source: String,
    pub bit: Option<u8>,
    pub timeout_ms: Option<u32>,
    pub severity: String,
    pub cancel: bool,
    pub inhibit_motion: bool,
    pub manual: bool,
}

impl FaultRule {
    pub(crate) fn parse(name: &str, lines: &[Vec<&str>]) -> Result<Self, &'static str> {
        let mut source = None;
        let mut condition = None;
        let mut severity = None;
        let mut action = None;
        let mut manual = false;
        for line in lines {
            match line.as_slice() {
                ["source", s] if source.is_none() => source = Some(*s),
                ["when", ..] | ["timeout", _] if condition.is_none() => {
                    condition = Some(line.as_slice())
                }
                ["severity", s @ ("critical" | "error")] if severity.is_none() => {
                    severity = Some(*s)
                }
                ["on", "enter", "cancel"] if action.is_none() => action = Some(true),
                ["inhibit", "motion"] if action.is_none() => action = Some(false),
                ["recovery", "manual"] if !manual => manual = true,
                _ => return Err("invalid or duplicate fault directive"),
            }
        }
        let source = source.ok_or("missing fault source")?;
        let (signal, bit, timeout_ms) =
            match (source, condition.ok_or("missing fault condition")?, name) {
                ("motor.dxl_hw_state", ["when", "bit", "2"], "MOTOR_OVERHEATED") => {
                    (20, Some(2), None)
                }
                ("motor.dxl_hw_state", ["when", "bit", "5"], "MOTOR_OVERLOADED") => {
                    (21, Some(5), None)
                }
                ("motor.torque_state", ["when", "false"], "TORQUE_UNCONFIRMED") => (1, None, None),
                ("joint_states", ["timeout", timeout], "STALE_STATE") => {
                    let ms = timeout
                        .strip_suffix("ms")
                        .and_then(|s| s.parse().ok())
                        .filter(|v| (25..=150).contains(v))
                        .ok_or("invalid freshness timeout")?;
                    (3, None, Some(ms))
                }
                _ => return Err("unsupported fault name, source or condition"),
            };
        let cancel = action.ok_or("fault requires on enter cancel or inhibit motion")?;
        if severity == Some("critical") && (!cancel || !manual) {
            return Err("critical fault requires cancellation and manual recovery");
        }
        Ok(Self {
            name: name.into(),
            signal,
            source: source.into(),
            bit,
            timeout_ms,
            severity: severity.unwrap_or("error").into(),
            cancel,
            inhibit_motion: true,
            manual,
        })
    }
    pub(crate) fn bind(&self, plan: &mut Lifecycle, age: &mut u32) -> Result<(), &'static str> {
        if let Some(ms) = self.timeout_ms {
            if ms > *age {
                return Err("fault timeout exceeds lifecycle freshness");
            }
            *age = ms;
        }
        if plan
            .errors
            .iter()
            .any(|(&id, n)| (id == self.signal) != (n == &self.name))
        {
            return Err("fault conflicts with error mapping");
        }
        plan.errors.insert(self.signal, self.name.clone());
        if self.manual && !plan.flow.reconcile.contains(&self.signal) {
            plan.flow.reconcile.push(self.signal)
        }
        if !self.manual && plan.flow.reconcile.contains(&self.signal) {
            return Err("specify recovery manual on reconciled fault");
        }
        Ok(())
    }
    pub fn matches(&self, s: &Feedback) -> bool {
        match self.signal {
            1 => !s.torque_state,
            3 => self.timeout_ms.is_some_and(|ms| s.joint_age_ms > ms),
            _ => self.bit.is_some_and(|bit| s.dxl_hw_state & (1 << bit) != 0),
        }
    }
}

/// Single motor fixture. Evaluating it cannot authorize motion.
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Feedback {
    pub dxl_hw_state: u8,
    pub torque_state: bool,
    pub joint_age_ms: u32,
}
