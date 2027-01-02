//! A test plan has no hardware endpoint or motion permission.
use serde::Serialize;

#[derive(Debug, Serialize)]
pub struct Axis {
    pub group: String,
    pub joint: String,
    pub initial: f64,
    pub lower: f64,
    pub upper: f64,
    pub velocity: f64,
}

#[derive(Default, Debug, Serialize)]
pub struct Roundtrip {
    pub axes: Vec<Axis>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub cycles: Option<u32>,
    pub step_deg: f64,
    pub tolerance_deg: f64,
    pub duration_ms: u32,
}

fn number(value: &str) -> Result<f64, &'static str> {
    value
        .parse::<f64>()
        .ok()
        .filter(|v| v.is_finite())
        .ok_or("expected finite test value")
}
impl Roundtrip {
    pub(crate) fn add(&mut self, row: &[&str]) -> Result<(), &'static str> {
        match row {
            ["axis", group, joint, start, lo, hi, speed]
                if super::identifier(group) && self.axes.len() < super::LIMIT =>
            {
                let axis = Axis {
                    group: group.to_string(),
                    joint: joint.to_string(),
                    initial: number(start)?,
                    lower: number(lo)?,
                    upper: number(hi)?,
                    velocity: number(speed)?,
                };
                if !(axis.lower..=axis.upper).contains(&axis.initial) || axis.velocity <= 0. {
                    return Err("invalid roundtrip limits");
                }
                self.axes.push(axis);
            }
            ["cycles", s] if self.cycles.is_none() => {
                self.cycles = Some(
                    s.parse()
                        .ok()
                        .filter(|v| (1..=100000).contains(v))
                        .ok_or("expected 1..100000 cycles")?,
                );
            }
            ["step_deg", s] if self.step_deg == 0. => {
                self.step_deg = number(s)?;
                if !(0.0 < self.step_deg && self.step_deg <= 0.5) {
                    return Err("expected step in (0, 0.5] degrees");
                }
            }
            ["tolerance_deg", s] if self.tolerance_deg == 0. => {
                self.tolerance_deg = number(s)?;
                if self.tolerance_deg <= 0. {
                    return Err("expected positive tolerance");
                }
            }
            ["duration_ms", s] if self.duration_ms == 0 => {
                self.duration_ms = s
                    .parse()
                    .ok()
                    .filter(|v| (100..=5000).contains(v))
                    .ok_or("expected 100..5000 ms per leg")?;
            }
            _ => return Err("invalid or duplicate roundtrip declaration"),
        }
        Ok(())
    }

    pub(crate) fn validate(&self, d: &super::Device) -> Result<(), &'static str> {
        if !matches!(d.source(), super::Source::Stdin)
            || d.control.is_some()
            || d.server.is_some()
            || d.lifecycle.is_some()
            || d.motion.is_some()
            || !d.channels.is_empty()
            || self.axes.is_empty()
            || !self.axes.iter().map(|a| &a.joint).eq(d.joints())
        {
            return Err("roundtrip requires isolated stdin and exact ordered axes");
        }
        if self.duration_ms == 0
            || self.tolerance_deg <= 0.
            || self.tolerance_deg * 2. >= self.step_deg
        {
            return Err("require duration, step and tolerance below half the step");
        }
        let step = self.step_deg.to_radians();
        for a in &self.axes {
            if step <= 0.
                || (a.initial + step > a.upper && a.initial - step < a.lower)
                || a.initial + step == a.initial
                || 1500. * step / f64::from(self.duration_ms) > a.velocity
            {
                return Err("roundtrip exceeds position or peak velocity limit");
            }
        }
        Ok(())
    }
}
