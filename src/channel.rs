//! Non-joint observations. Wire values carry their own unit and frame.
use serde::{Deserialize, Serialize};
use serde_json::{Value, json};
use std::collections::BTreeMap;
#[derive(Debug, Serialize)]
pub struct Channel {
    pub unit: String,
    pub count: usize,
    pub frame: String,
}
fn unit(name: &str) -> Option<(&'static str, f64)> {
    Some(match name {
        "m" => ("length", 1.),
        "mm" => ("length", 0.001),
        "rad" => ("angle", 1.),
        "deg" => ("angle", std::f64::consts::PI / 180.),
        "m/s" => ("speed", 1.),
        "rad/s" => ("angular_speed", 1.),
        "N" => ("force", 1.),
        "Nm" => ("torque", 1.),
        "A" => ("current", 1.),
        "V" => ("voltage", 1.),
        "degC" => ("temperature", 1.),
        "Pa" => ("pressure", 1.),
        "ratio" => ("ratio", 1.),
        "percent" => ("ratio", 0.01),
        _ => return None,
    })
}
impl Channel {
    pub(crate) fn new(u: &str, count: &str, frame: &str) -> Result<Self, &'static str> {
        if unit(u).is_none() || !crate::identifier(frame) {
            return Err("invalid channel unit or frame");
        }
        let count = count
            .parse::<usize>()
            .ok()
            .filter(|n| (1..=65536).contains(n))
            .ok_or("channel count must be 1..65536")?;
        Ok(Self {
            unit: u.into(),
            count,
            frame: frame.into(),
        })
    }
}
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Sample {
    unit: String,
    frame: String,
    values: Vec<f64>,
}
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Frame {
    stamp_ns: u64,
    channels: BTreeMap<String, Sample>,
}
impl crate::Device {
    pub fn read_channels(&self, data: &str) -> Result<Value, String> {
        let frame: Frame = serde_json::from_str(data).map_err(|e| e.to_string())?;
        if frame.channels.len() != self.channels.len() || self.channels.is_empty() {
            return Err("unexpected channel set".into());
        }
        let mut output = BTreeMap::new();
        for (name, c) in &self.channels {
            let s = frame
                .channels
                .get(name)
                .ok_or_else(|| format!("missing channel {name}"))?;
            let (dim, factor) = unit(&s.unit).ok_or("unknown input unit")?;
            let (want, scale) = unit(&c.unit).ok_or("unknown output unit")?;
            if dim != want || s.frame != c.frame || s.values.len() != c.count {
                return Err(format!("{name}: incompatible dimension, frame or length"));
            }
            let values: Vec<_> = s.values.iter().map(|x| x * (factor / scale)).collect();
            if values.iter().any(|x| !x.is_finite()) {
                return Err(format!("{name}: non-finite conversion"));
            }
            output.insert(name, json!({"unit":c.unit,"frame":c.frame,"values":values}));
        }
        Ok(json!({"device":self.name(),"stamp_ns":frame.stamp_ns,"channels":output}))
    }
}
