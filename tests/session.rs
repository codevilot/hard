use hard::parse;
const DEVICE: &str = "hard 0.0.1
device bench {
    observe native.v1 bench.so
    joint elbow
    lifecycle supervised 150
    startup_ms 2500
    motion elbow -1 1 0.1 0.2
}";

#[test]
fn lifecycle_cannot_be_silently_ignored() {
    assert_eq!(parse(DEVICE).unwrap().stale_ms(), Some(150));
    for bad in [
        DEVICE.replace("0.0.1", "9.9.9"),
        DEVICE.replace("150", "151"),
        DEVICE.replace("150", "0"),
        DEVICE.replace("lifecycle supervised 150", ""),
        DEVICE.replace("150", "150\nlifecycle supervised 150"),
        DEVICE.replace("native.v1 bench.so", "stdin"),
    ] {
        assert!(parse(&bad).is_err(), "{bad}")
    }
}

#[cfg(target_os = "linux")]
#[test]
fn supervised_native_session() {
    use std::{
        fs,
        io::Write,
        process::{Command, Stdio},
    };
    let dir = std::env::temp_dir().join(format!("hard-session-{}", std::process::id()));
    fs::create_dir(&dir).unwrap();
    fs::write(dir.join("bench.hard"), DEVICE).unwrap();
    fs::write(
        dir.join("bench.c"),
        r#"
#include "hard.h"
#include <stdlib.h>
static double position;
uint32_t hard_abi(void){return 1;}
int32_t hard_setup_v2(uint32_t ms,const char *f,const char *s){return ms!=2500;}
int32_t hard_poll_v2(uint32_t ms,hard_report *out){
    out->position=position; out->component=7;
    return ms == 150 ? atoi(getenv("TEST_SIGNAL")) : 6;
}
int32_t hard_move_v2(const char *joint,double expected,double target,uint32_t ms){
    if (position != expected || ms!=2000) return 1;
    if (target>0) position=target;
    return 0;
}
"#,
    )
    .unwrap();
    assert!(
        Command::new("cc")
            .arg("-I")
            .arg(std::env::current_dir().unwrap().join("include"))
            .current_dir(&dir)
            .args(["-shared", "-fPIC", "bench.c", "-o", "bench.so"])
            .status()
            .unwrap()
            .success()
    );
    let run = |signal: &str, execute: bool| {
        let mut cmd = Command::new(env!("CARGO_BIN_EXE_hard"));
        cmd.current_dir(&dir).env("TEST_SIGNAL", signal).args([
            "session",
            "bench.hard",
            "--allow-native",
        ]);
        if execute {
            cmd.arg("--execute");
        }
        let mut p = cmd
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .spawn()
            .unwrap();
        p.stdin.take().unwrap().write_all(b"connect\npower-on\nmove elbow 0.05 2000\nmove elbow -0.01 2000\npower-on\nreset\ndisconnect\n").unwrap();
        let out = p.wait_with_output().unwrap();
        assert!(out.status.success());
        String::from_utf8(out.stdout)
            .unwrap()
            .lines()
            .map(|s| serde_json::from_str::<serde_json::Value>(s).unwrap())
            .collect::<Vec<_>>()
    };
    let ok = run("0", true);
    assert_eq!(ok[2]["position"], 0.05);
    assert_eq!(ok[3]["error"], "MOTION_UNCONFIRMED");
    assert_eq!(ok[4]["state"], "FAULT");
    assert_eq!(ok[5]["state"], "FAULT");
    assert_eq!(ok[5]["request_error"], "MANUAL_RECONCILIATION_REQUIRED");
    assert_eq!(run("0", false)[2]["error"], "EXECUTION_DISABLED");
    for (code, reason) in [
        ("1", "TORQUE_UNCONFIRMED"),
        ("10", "POWER_OFF"),
        ("11", "SERVO_OFF"),
        ("12", "CONTROL_NOT_OWNED"),
    ] {
        let blocked = run(code, true);
        assert_eq!(blocked[1]["error"], reason);
        assert_eq!(blocked[2]["state"], "CONNECTED");
    }
    for (code, reason) in [
        ("9", "EMERGENCY_STOP"),
        ("15", "RELEASE_UNCONFIRMED"),
        ("99", "BACKEND_ERROR"),
    ] {
        assert_eq!(run(code, true)[0]["error"], reason);
    }
    let bypass = Command::new(env!("CARGO_BIN_EXE_hard"))
        .current_dir(&dir)
        .args([
            "move",
            "bench.hard",
            "elbow",
            "0.05",
            "2000",
            "--allow-native",
            "--execute",
        ])
        .output()
        .unwrap();
    assert!(!bypass.status.success());
    fs::remove_dir_all(dir).unwrap();
}
