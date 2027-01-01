use hard::parse;
const SWITCH: &str = include_str!("../examples/telemetry/switch.hard");
const ENCODER: &str = include_str!("../examples/telemetry/encoder.hard");
const RELAY: &str = include_str!("../examples/telemetry/relay.hard");
const DISPLAY: &str = include_str!("../examples/telemetry/display.hard");

#[test]
fn reject_ambiguous_or_unsafe_bindings() {
    for bad in [
        DISPLAY.replace("below 80", "below 86"),
        DISPLAY.replace("when HIGH_ANGLE", "when ABSENT"),
        SWITCH.replace("off 4", "off 8"),
        SWITCH.replace("sdk_status", "sdk_angle"),
        SWITCH.replace("sdk_cancel", "sdk_status"),
        SWITCH.replace("feedback c.status sdk_status ready 8 off 4", ""),
        SWITCH.replace(
            "on fault cancel",
            "motion wrist -1 1 0.01 0.01\n on fault cancel",
        ),
        ENCODER.replace("42 7", "42 42"),
        ENCODER.replace("42 7", "7"),
        ENCODER.replace("sample 10hz", "sample 0hz"),
        ENCODER.replace("400ms", "100ms"),
        ENCODER.replace(
            "Trigger /demo/encoder_status status",
            "SetBool /demo/enable power",
        ),
        DISPLAY.replace("scale -1", "scale NaN"),
        DISPLAY.replace("/demo/reversed", "/demo/degrees"),
        DISPLAY.replace("joint elbow scale", "joint absent scale"),
        DISPLAY.replace("when angle", "when absent"),
        DISPLAY.replace("emit HIGH", "inhibit_start HIGH"),
        DISPLAY.replace("Float64 /demo/degrees", "String /demo/degrees"),
        RELAY.replace("classify BUSY 7", "classify BUSY 8"),
        RELAY.replace("fault_topic /demo/fault", "fault_topic /demo/positions"),
        RELAY.replace("when blocked", "when unknown"),
        RELAY.replace("on stop", "on start"),
    ] {
        assert!(parse(&bad).is_err(), "{bad}");
    }
}

#[cfg(target_os = "linux")]
#[test]
fn channel_sdk_needs_no_hard_exports() {
    use std::{
        fs,
        io::Write,
        process::{Command, Stdio},
    };
    let dir = std::env::temp_dir().join(format!("hard-sdk-{}", std::process::id()));
    fs::create_dir(&dir).unwrap();
    let path = dir.join("device.hard");
    fs::write(&path, SWITCH).unwrap();
    assert!(
        Command::new("cc")
            .args([
                "-std=c11",
                "-Wall",
                "-Werror",
                "-shared",
                "-fPIC",
                "examples/telemetry/switch.c",
                "-o"
            ])
            .arg(dir.join("switch.so"))
            .status()
            .unwrap()
            .success()
    );
    let cli = env!("CARGO_BIN_EXE_hard");
    assert!(
        Command::new(cli)
            .arg("inspect")
            .arg(&path)
            .output()
            .unwrap()
            .status
            .success()
    );
    let run = |key: &str, allow: bool| {
        let mut cmd = Command::new(cli);
        cmd.arg("session")
            .arg(&path)
            .arg("--allow-native")
            .env(key, "1");
        if allow {
            cmd.arg("--allow-power");
        }
        let mut child = cmd
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .spawn()
            .unwrap();
        child
            .stdin
            .take()
            .unwrap()
            .write_all(b"connect\npower-on\npower-off\ndisconnect\n")
            .unwrap();
        let out = child.wait_with_output().unwrap();
        assert!(out.status.success());
        String::from_utf8(out.stdout)
            .unwrap()
            .lines()
            .map(|l| serde_json::from_str::<serde_json::Value>(l).unwrap())
            .collect::<Vec<_>>()
    };
    let ok = run("SIM", true);
    assert_eq!(ok[1]["state"], "READY");
    assert!((ok[1]["position"].as_f64().unwrap() - std::f64::consts::FRAC_PI_6).abs() < 1e-9);
    assert_eq!(ok[2]["signal_id"], 10);
    assert_eq!(run("SIM", false)[1]["request_error"], "POWER_DISABLED");
    assert_eq!(run("DENY", true)[1]["hooks"][0]["label"], "SUPPLY_DENIED");
    assert_eq!(run("NO_ACK", true)[1]["reconciliation_required"], true);
    assert_eq!(run("STALE", true)[0]["signal_id"], 3);
    assert_eq!(run("UNKNOWN", true)[0]["reconciliation_required"], true);
    fs::remove_dir_all(dir).unwrap();
}
