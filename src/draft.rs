//! Offline fixture replay and SDK evidence processing.
use hard::{Device, Source};
use serde_json::{Value, json};

pub fn replay(d: &Device, line: &str) -> Result<Value, String> {
    if !d.channels.is_empty() {
        return d.read_channels(line);
    }
    let positions = if let Source::Channel { ids, .. } = d.source() {
        let samples: Vec<(u32, i32, f64)> =
            serde_json::from_str(line).map_err(|e| e.to_string())?;
        if samples.len() != ids.len() {
            return Err("expected one sample per SDK channel".into());
        }
        ids.iter()
            .map(|id| {
                let (_, status, v) = samples
                    .iter()
                    .find(|row| row.0 == *id)
                    .ok_or_else(|| format!("missing channel {id}"))?;
                if *status != 0 {
                    return Err(format!("channel {id} status {status}"));
                }
                Ok(if d.buffer_unit.as_deref() == Some("deg") {
                    v.to_radians()
                } else {
                    *v
                })
            })
            .collect::<Result<Vec<_>, String>>()?
    } else {
        d.select(serde_json::from_str(line).map_err(|e| e.to_string())?)?
    };
    Ok(json!({"device":d.name(),"names":d.joints(),"positions":positions,"unit":"rad"}))
}
