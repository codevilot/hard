use serde_json::Value;
use std::process::Command;

fn cli() -> Command {
    Command::new(env!("CARGO_BIN_EXE_hard"))
}

#[test]
fn evidence_contract() {
    let out = cli().arg("schema").output().unwrap();
    assert!(out.status.success());
    let schema: Value = serde_json::from_slice(&out.stdout).unwrap();
    let evidence: Value =
        serde_json::from_str(include_str!("../examples/telemetry/evidence.json")).unwrap();
    assert_eq!(schema["properties"]["abi"]["const"], evidence["abi"]);
    for key in schema["required"].as_array().unwrap() {
        assert!(evidence.get(key.as_str().unwrap()).is_some());
    }
    assert!(
        !cli()
            .args(["inspect-sdk", "Cargo.toml"])
            .output()
            .unwrap()
            .status
            .success()
    );
}

#[cfg(target_os = "linux")]
#[test]
fn inspect_generate_and_replay_without_loading() {
    use std::fs;
    let root = std::env::temp_dir().join(format!("hard-sdk-{}", std::process::id()));
    fs::create_dir(&root).unwrap();
    let src = root.join("fixture.c");
    fs::write(
        &src,
        concat!(
            include_str!("../examples/telemetry/encoder.c"),
            r#"
#include <stdio.h>
__attribute__((constructor)) static void loaded(void) { fclose(fopen("loaded","w")); }
"#
        ),
    )
    .unwrap();
    assert!(
        Command::new("cc")
            .current_dir(&root)
            .args(["-fPIC", "-shared", "fixture.c", "-o", "encoder.so"])
            .status()
            .unwrap()
            .success()
    );
    let run = |args: &[&str]| cli().current_dir(&root).args(args).output().unwrap();
    let json = |args: &[&str]| -> Value {
        let o = run(args);
        assert!(o.status.success(), "{}", String::from_utf8_lossy(&o.stderr));
        serde_json::from_slice(&o.stdout).unwrap()
    };
    let report = json(&["inspect-sdk", "encoder.so"]);
    assert_eq!(report["executed"], false);
    assert_eq!(report["signature_verified"], false);
    assert!(
        report["exports"]
            .as_array()
            .unwrap()
            .iter()
            .any(|s| s == "read_angle")
    );
    assert!(!report["needed"].as_array().unwrap().is_empty());
    fs::write(
        root.join("evidence.json"),
        include_str!("../examples/telemetry/evidence.json"),
    )
    .unwrap();
    let draft = run(&["generate", "evidence.json"]);
    assert!(draft.status.success());
    fs::write(root.join("robot.hard"), draft.stdout).unwrap();
    assert!(run(&["check", "robot.hard"]).status.success());
    assert_eq!(
        json(&["inspect", "robot.hard"])["missing"],
        serde_json::json!([])
    );
    let samples = root.join("samples.jsonl");
    fs::write(
        &samples,
        include_str!("../examples/telemetry/encoder.jsonl"),
    )
    .unwrap();
    let args = ["simulate", "robot.hard", "samples.jsonl"];
    let result = json(&args);
    assert_eq!(result["positions"][0], std::f64::consts::FRAC_PI_2);
    for bad in ["[[42,0,90]]", "[[42,-8,90],[7,0,-15]]"] {
        fs::write(&samples, bad).unwrap();
        assert!(!run(&args).status.success());
    }
    assert!(!root.join("loaded").exists());
    fs::remove_dir_all(root).unwrap();
}
