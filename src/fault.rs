//! Bind supervised ROS predicates to the existing diagnostic ABI.
use crate::Lifecycle;
use serde::{Deserialize, Serialize};

#[derive(Debug, Serialize)]
pub struct FaultRule {
    #[serde(skip_serializing_if = "Option::is_none")]
    pub predicate: Option<RegisterTest>,
    pub name: String,
    pub signal: i32,
    pub source: String,
    pub bit: Option<u8>,
    pub timeout_ms: Option<u32>,
    pub severity: String,
    pub cancel: bool,
    pub inhibit_motion: bool,
    pub manual: bool,
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub recovery: Vec<String>,
}

#[derive(Debug, Serialize, Clone, Copy)]
#[serde(rename_all = "snake_case")]
pub enum RegisterTest {
    Bit(u8),
    Any(u8),
    All(u8),
    Equal(u8),
}
impl RegisterTest {
    fn parse(op: &str, value: &str) -> Result<Self, &'static str> {
        let v = if let Some(hex) = value.strip_prefix("0x") {
            u8::from_str_radix(hex, 16)
        } else {
            value.parse()
        }
        .map_err(|_| "invalid byte")?;
        match op {
            "bit" if v < 8 => Ok(Self::Bit(v)),
            "any" if v != 0 => Ok(Self::Any(v)),
            "all" if v != 0 => Ok(Self::All(v)),
            "==" if v != 0 => Ok(Self::Equal(v)),
            _ => Err("expected bit 0..7 or any/all/== with a nonzero byte"),
        }
    }
    fn matches(self, v: u8) -> bool {
        match self {
            Self::Bit(b) => v & (1 << b) != 0,
            Self::Any(m) => v & m != 0,
            Self::All(m) => v & m == m,
            Self::Equal(m) => v == m,
        }
    }
}
impl FaultRule {
    pub(crate) fn parse(name: &str, lines: &[Vec<&str>]) -> Result<Self, &'static str> {
        let mut custom = None;
        let mut source = None;
        let mut condition = None;
        let mut severity = None;
        let mut action = None;
        let mut manual = false;
        for line in lines {
            match line.as_slice() {
                ["signal", id] if custom.is_none() => {
                    custom = Some(
                        id.parse::<i32>()
                            .ok()
                            .filter(|i| (100..=999).contains(i))
                            .ok_or("custom signals must be 100..999")?,
                    )
                }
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
        let condition = condition.ok_or("missing fault condition")?;
        let mut predicate = None;
        let (signal, bit, timeout_ms) = if let Some(id) = custom {
            if !crate::identifier(name)
                || name.len() > 64
                || matches!(
                    name,
                    "MOTOR_OVERHEATED"
                        | "MOTOR_OVERLOADED"
                        | "TORQUE_UNCONFIRMED"
                        | "STALE_STATE"
                        | "COMMUNICATION_LOST"
                        | "EMERGENCY_STOP"
                        | "OK"
                        | "HARDWARE_FAULT"
                )
            {
                return Err("invalid or reserved custom fault name");
            }
            let ("motor.dxl_hw_state", ["when", op, value]) = (source, condition) else {
                return Err("custom faults require motor.dxl_hw_state");
            };
            let test = RegisterTest::parse(op, value)?;
            predicate = Some(test);
            (
                id,
                if let RegisterTest::Bit(b) = test {
                    Some(b)
                } else {
                    None
                },
                None,
            )
        } else {
            match (source, condition, name) {
                ("motor.dxl_hw_state", ["when", "bit", "2"], "MOTOR_OVERHEATED") => {
                    (20, Some(2), None)
                }
                ("motor.dxl_hw_state", ["when", "bit", "5"], "MOTOR_OVERLOADED") => {
                    (21, Some(5), None)
                }
                ("motor.comm_state", ["when", "!=", "0"], "COMMUNICATION_LOST") => (4, None, None),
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
            }
        };
        if predicate.is_none() {
            predicate = bit.map(RegisterTest::Bit)
        }
        let cancel = action.ok_or("fault requires on enter cancel or inhibit motion")?;
        if severity == Some("critical") && (!cancel || !manual) {
            return Err("critical fault requires cancellation and manual recovery");
        }
        Ok(Self {
            recovery: Vec::new(),
            predicate,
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
    pub fn needs_approval(&self) -> bool {
        self.recovery.iter().any(|r| r == "operator_approval")
    }
    pub fn matches(&self, s: &Feedback) -> bool {
        match self.signal {
            1 => !s.torque_state,
            3 => self.timeout_ms.is_some_and(|ms| s.joint_age_ms > ms),
            4 => s.comm_state != 0,
            _ => self
                .predicate
                .is_some_and(|test| test.matches(s.dxl_hw_state)),
        }
    }
}

/// Single motor fixture. Evaluating it cannot authorize motion.
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Feedback {
    #[serde(default)]
    pub comm_state: i32,
    pub dxl_hw_state: u8,
    pub torque_state: bool,
    pub joint_age_ms: u32,
}
