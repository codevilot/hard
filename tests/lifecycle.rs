#![cfg(target_os = "linux")]
use serde_json::Value;
use std::{
    fs,
    io::Write,
    process::{Command, Stdio},
};

const SPEC: &str = include_str!("../examples/lifecycle/arm.hard");
const CLI: &str = env!("CARGO_BIN_EXE_hard");

#[test]
fn reject_incomplete_or_ambiguous_bindings() {
    for bad in ["call bench_enable", "call hard_poll_v2", "call ../bad", ""] {
        assert!(hard::parse(&SPEC.replace("call bench_cancel", bad)).is_err());
    }
    for bad in [
        "poll_ms 151",
        "poll_ms 0",
        "error 0 OK",
        "error -7 OTHER",
        "hook power_on enable2",
    ] {
        assert!(hard::parse(&SPEC.replace("every 10ms poll feedback", bad)).is_err());
    }
}

#[test]
fn native_lifecycle() {
    let dir = std::env::temp_dir().join(format!("hard-lifecycle-{}", std::process::id()));
    fs::create_dir(&dir).unwrap();
    let file = dir.join("arm.hard");
    fs::write(&file, SPEC).unwrap();
    assert!(
        Command::new("cc")
            .args([
                "-Wall",
                "-Wextra",
                "-Werror",
                "-shared",
                "-fPIC",
                "-Iinclude",
                "examples/lifecycle/bench.c",
                "-o"
            ])
            .arg(dir.join("bench.so"))
            .status()
            .unwrap()
            .success()
    );
    let inspect = || {
        Command::new(CLI)
            .arg("inspect")
            .arg(&file)
            .output()
            .unwrap()
    };
    assert!(inspect().status.success());
    fs::write(&file, SPEC.replace("bench_enable", "absent")).unwrap();
    assert!(!inspect().status.success());
    fs::write(&file, SPEC).unwrap();
    let run = |flags: &[&str], faults: &[&str], commands: &str| {
        let mut cmd = Command::new(CLI);
        cmd.arg("session")
            .arg(&file)
            .arg("--allow-native")
            .args(flags);
        for key in faults {
            cmd.env(key, "1");
        }
        let mut child = cmd
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .stderr(Stdio::piped())
            .spawn()
            .unwrap();
        child
            .stdin
            .take()
            .unwrap()
            .write_all(commands.as_bytes())
            .unwrap();
        let out = child.wait_with_output().unwrap();
        assert_eq!(
            out.status.success(),
            !faults.contains(&"BENCH_CLOSE_FAIL"),
            "{out:?}"
        );
        String::from_utf8(out.stdout)
            .unwrap()
            .lines()
            .map(|s| serde_json::from_str::<Value>(s).unwrap())
            .collect::<Vec<_>>()
    };
    let yes = ["--execute", "--allow-power"];
    let seq = "connect\npower-on\nmove wrist 0.005 2000\npower-off\ndisconnect\n";
    let ok = run(&yes, &[], seq);
    assert_eq!(ok[0]["signal"], "POWER_OFF");
    assert_eq!(ok[1]["state"], "READY");
    assert_eq!(ok[2]["position"], 0.005);
    assert_eq!(ok[3]["signal"], "POWER_OFF");
    assert_eq!(ok[4]["hooks"][0]["symbol"], "bench_close");
    for flags in [&[][..], &["--execute"][..]] {
        let denied = run(flags, &[], seq);
        assert_eq!(denied[1]["error"], "POWER_DISABLED");
        assert_eq!(denied[1]["hooks"], serde_json::json!([]));
    }
    let denied = run(&yes, &["BENCH_DENY"], seq);
    assert_eq!(denied[1]["hooks"][0]["label"], "SUPPLY_DENIED");
    assert_eq!(denied[1]["hooks"][0]["raw"], -7);
    for (fault, index) in [
        ("BENCH_OPEN_FAIL", 0),
        ("BENCH_NO_ACK", 1),
        ("BENCH_STUCK", 3),
        ("BENCH_CLOSE_FAIL", 4),
    ] {
        let out = run(&yes, &[fault], seq);
        assert_eq!(out[index]["reconciliation_required"], true, "{out:?}");
    }
    let hot = run(&yes, &["BENCH_HOT", "BENCH_CANCEL_FAIL"], seq);
    assert_eq!(hot[2]["hooks"][0]["operation"], "cancel");
    assert_eq!(hot[2]["faults"][0]["label"], "OVERHEAT");
    assert_eq!(hot[2]["reconciliation_required"], true);
    let hot = run(
        &yes,
        &["BENCH_HOT"],
        "connect\npower-on\nmove wrist 0.005 2000\nreset\ndisconnect\n",
    );
    assert_eq!(hot[2]["reconciliation_required"], true);
    assert_eq!(hot[3]["request_error"], "MANUAL_RECONCILIATION_REQUIRED");
    let cancel = run(&yes, &[], "connect\npower-on\ncancel\ndisconnect\n");
    assert_eq!(cancel[2]["state"], "CONNECTED");
    let no_move = run(&["--allow-power"], &[], seq);
    assert_eq!(no_move[2]["error"], "EXECUTION_DISABLED");
    assert_eq!(no_move[3]["signal"], "POWER_OFF");
    fs::write(&file, SPEC.replace("motion wrist -1 1 0.01 0.01", "")).unwrap();
    let power_only = run(&yes, &[], seq);
    assert_eq!(power_only[2]["error"], "INVALID_TRANSITION");
    assert_eq!(power_only[3]["signal"], "POWER_OFF");
    fs::remove_dir_all(dir).unwrap();
}

#[test]
fn driver_inventory_is_complete_and_never_an_arbitrary_command() {
    let plan = include_str!("../examples/ros2/ros2.hard").replace(
        "    lifecycle",
        "    driver init s6
    driver package example_bringup
    driver daemon daemon.launch.py
    driver manager libmanager.so
    driver set_bool /example/driver_enabled
    driver launch robot.launch.py
    driver plugin libdevice.so
    driver sdk libsdk.so
    driver stop SIGTERM
    lifecycle",
    );
    let parsed = hard::parse(&plan).unwrap();
    assert_eq!(
        parsed.lifecycle.unwrap().driver["set_bool"],
        "/example/driver_enabled"
    );
    for invalid in [
        plan.replace("driver init s6", ""),
        plan.replace("libsdk.so", "../lib.so"),
        plan.replace("libsdk.so", "libsdk.so\n    driver sdk other.so"),
        plan.replace("/example/driver_enabled", "/example/enable;bad"),
        plan.replace("driver stop SIGTERM", "driver stop SIGKILL"),
        plan.replace("example_bringup", "$(command)"),
        plan.replace("driver init s6", "driver init s6\nhook connect arbitrary"),
    ] {
        assert!(hard::parse(&invalid).is_err());
    }
    assert!(
        !Command::new(CLI)
            .args(["driver", "examples/ros2/ros2.hard", "start"])
            .output()
            .unwrap()
            .status
            .success()
    );
}
