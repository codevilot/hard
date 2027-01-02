//! Pure offline splitter. No transport, native libraries or authority.
use serde::Deserialize;
use serde_json::json;
use std::io::Read;

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Input {
    joint_names: Vec<String>,
    points: Vec<Point>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Point {
    time_ms: u32,
    positions: Vec<f64>,
}

pub fn run(d: &hard::Device, name: &str) -> Result<(), String> {
    let cap = d.capabilities.get(name).ok_or("unknown group")?;
    let mut bytes = Vec::new();
    std::io::stdin()
        .take(1048577)
        .read_to_end(&mut bytes)
        .map_err(|e| e.to_string())?;
    if bytes.len() > 1048576 {
        return Err("trajectory too large".into());
    }
    let input: Input = serde_json::from_slice(&bytes).map_err(|e| e.to_string())?;
    let n = cap.members.len();
    if input.joint_names.len() != n
        || cap.trajectory_routes.values().map(Vec::len).sum::<usize>() != n
        || input.points.is_empty()
        || input
            .points
            .iter()
            .any(|p| p.positions.len() != n || p.positions.iter().any(|v| !v.is_finite()))
        || input
            .points
            .windows(2)
            .any(|w| w[0].time_ms >= w[1].time_ms)
        || input.points.last().unwrap().time_ms == 0
    {
        return Err("expected complete routed group and increasing timestamps".into());
    }
    let mut goals = Vec::new();
    for (action, members) in &cap.trajectory_routes {
        let indices = members
            .iter()
            .map(|j| {
                input
                    .joint_names
                    .iter()
                    .position(|s| s == j)
                    .ok_or("missing joint")
            })
            .collect::<Result<Vec<_>, _>>()?;
        let points = input.points.iter().map(|p|json!({"time_ms":p.time_ms,"positions":indices.iter().map(|&i|p.positions[i]).collect::<Vec<_>>() })).collect::<Vec<_>>();
        goals.push(json!({"action":action,"joint_names":members,"points":points}));
    }
    println!("{}", json!({"offline":true,"goals":goals}));
    Ok(())
}
