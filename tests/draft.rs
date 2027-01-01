use std::process::Command;
#[test]
fn replay_without_library() {
    let out = Command::new(env!("CARGO_BIN_EXE_hard"))
        .args([
            "simulate",
            "examples/telemetry/encoder.hard",
            "examples/telemetry/encoder.jsonl",
        ])
        .output()
        .unwrap();
    assert!(out.status.success());
    let v: serde_json::Value = serde_json::from_slice(&out.stdout).unwrap();
    assert_eq!(v["positions"][0], std::f64::consts::FRAC_PI_2);
}
