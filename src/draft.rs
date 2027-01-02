//! Offline fixture replay and SDK evidence processing.
use hard::{Device, Source};
use serde_json::{Value, json};

pub fn replay(d: &Device, line: &str) -> Result<Value, String> {
    if !d.faults.is_empty() {
        #[derive(serde::Deserialize)]
        #[serde(deny_unknown_fields)]
        struct Input {
            feedback: hard::Feedback,
        }
        if let Ok(input) = serde_json::from_str::<Input>(line) {
            let rules: Vec<_> = d
                .faults
                .iter()
                .filter(|r| r.matches(&input.feedback))
                .collect();
            return Ok(
                json!({"matched_rules":rules,"operator_approval_required":rules.iter().any(|r|r.needs_approval()),"reconciliation_required":rules.iter().any(|r|r.manual),"executed":false}),
            );
        }
    }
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

#[derive(serde::Deserialize)]
#[serde(deny_unknown_fields)]
struct Evidence {
    device: String,
    library: String,
    symbol: String,
    abi: String,
    units: String,
    joints: Vec<(String, u32)>,
    reference: String,
}
const CHANNEL_ABI: &str = "int32_t(uint32_t,double*)";

pub fn schema() -> Value {
    let token = json!({"type":"string","pattern":"^[A-Za-z0-9_.-]+$"});
    json!({
        "$schema":"https://json-schema.org/draft/2020-12/schema",
        "title":"HARD generate evidence for read-only c.channel",
        "type":"object","additionalProperties":false,
        "required":["device","library","symbol","abi","units","joints","reference"],
        "properties":{
            "device":token,"library":token,"symbol":token,"abi":{"const":CHANNEL_ABI},
            "units":{"enum":["deg","rad"]},
            "joints":{"type":"array","minItems":1,"uniqueItems":true,
                "items":{"type":"array","minItems":2,"maxItems":2,"prefixItems":[token,{"type":"integer","minimum":0,"maximum":u32::MAX}]}},
            "reference":{"type":"string","minLength":1,"pattern":r"\S"}
        }
    })
}

pub fn generate(data: &str) -> Result<String, String> {
    let e: Evidence = serde_json::from_str(data).map_err(|e| e.to_string())?;
    if e.abi != CHANNEL_ABI
        || !matches!(e.units.as_str(), "deg" | "rad")
        || e.reference.trim().is_empty()
        || e.reference.chars().any(char::is_control)
    {
        return Err("expected a documented channel ABI and explicit angular units".into());
    }
    for s in [&e.device, &e.library, &e.symbol]
        .into_iter()
        .chain(e.joints.iter().map(|j| &j.0))
    {
        if s.is_empty()
            || !s
                .bytes()
                .all(|c| c.is_ascii_alphanumeric() || matches!(c, b'_' | b'-' | b'.'))
        {
            return Err("invalid evidence token".into());
        }
    }
    let ids = e
        .joints
        .iter()
        .map(|j| j.1.to_string())
        .collect::<Vec<_>>()
        .join(" ");
    let mut text = format!(
        "hard 0.0.1\nrequires runtime 0.1.0\n# Draft from {}\ndevice {} {{\n    observe c.channel {} {} {}\n    units {}\n",
        e.reference, e.device, e.library, e.symbol, ids, e.units
    );
    for (name, _) in e.joints {
        text.push_str(&format!("    joint {name}\n"))
    }
    text.push_str("}\n");
    hard::parse(&text).map_err(|e| e.to_string())?;
    Ok(text)
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn evidence_is_read_only() {
        let s = include_str!("../examples/telemetry/evidence.json");
        let d = hard::parse(&generate(s).unwrap()).unwrap();
        assert!(d.motion().is_none() && d.control.is_none() && d.lifecycle.is_none());
        for bad in [
            s.replace("wrist", "wrist\\njoint other"),
            s.replace("double", "float"),
            s.replace("encoder.c", "encoder.c\\nobserve stdin"),
            s.replace("42", "7"),
            s.replacen('{', "{\"power\":true,", 1),
        ] {
            assert!(generate(&bad).is_err(), "{bad}")
        }
        assert!(replay(&d, "[[42,-1,0],[7,0,20]]").is_err());
    }
}
