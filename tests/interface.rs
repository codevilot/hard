use hard::parse;
const RELAY: &str = include_str!("../examples/interface/relay.hard");
const SDK: &str = include_str!("../examples/interface/sdk.hard");
const HANDLE: &str = include_str!("../examples/interface/handle.hard");
#[test]
fn inspect_routes_and_reject_invalid_edges() {
    let d = parse(RELAY).unwrap();
    let i = d.interface.unwrap();
    assert_eq!(i.branches[&true], "enable");
    assert_eq!(
        i.procedures["enable"].success.message.as_deref(),
        Some("Start accepted")
    );
    assert!(i.joint_input.unwrap().inhibit_start);
    assert!(
        !parse(SDK)
            .unwrap()
            .interface
            .unwrap()
            .library
            .unwrap()
            .handle
    );
    assert!(
        parse(HANDLE)
            .unwrap()
            .interface
            .unwrap()
            .library
            .unwrap()
            .handle
    );
    for bad in [
        HANDLE.replace("call motor.position", "call motor.power_on"),
        HANDLE.replace("/bench/read", "/bench/power"),
        HANDLE.replace("on_receive", "10hz"),
        RELAY.replace("false call disable", "true call disable"),
        RELAY.replace("true call enable", "true call disable"),
        RELAY.replace("call vendor false", "call vendor true"),
        RELAY.replace("require no_fault", ""),
        RELAY.replace("UNKNOWN lock", "UNKNOWN retry"),
        RELAY.replace("400ms", "9000ms"),
        RELAY.replace("require unique vendor", "require unique missing"),
        RELAY.replace("/bench/upstream", "/bench/set"),
        RELAY.replace("STARTING", "READY"),
        RELAY.replace("250ms raise", "500ms raise"),
        RELAY.replace("publish state", "publish power"),
        RELAY.replace("on receive publish joints", ""),
        RELAY.replace("on receive classify", "on receive call enable"),
        SDK.replace("motor.power_on", "motor.power_off"),
        SDK.replace("sdk_disable", "sdk_enable"),
        SDK.replace("switch.so", "../switch.so"),
        HANDLE.replace("c.open", "c.command"),
        HANDLE.replace("c.callback", "c.channel"),
        HANDLE.replace("7 deg", "7 deg within 150ms"),
        HANDLE.replace("bind feedback", "bind invalid"),
    ] {
        assert!(parse(&bad).is_err(), "accepted {bad}");
    }
}
#[cfg(target_os = "linux")]
#[test]
fn trace_handle_lifetime_and_invalid_feedback() {
    use std::{
        fs,
        io::Write,
        process::{Command, Stdio},
    };
    let dir = std::env::temp_dir().join(format!("hard-handle-{}", std::process::id()));
    fs::create_dir(&dir).unwrap();
    fs::write(dir.join("test.hard"), HANDLE).unwrap();
    assert!(
        Command::new("cc")
            .args([
                "-pthread",
                "-Wall",
                "-Wextra",
                "-Werror",
                "-shared",
                "-fPIC",
                "examples/interface/handle.c",
                "-o"
            ])
            .arg(dir.join("handle.so"))
            .status()
            .unwrap()
            .success()
    );
    for scenario in [
        "OK",
        "NULL",
        "MISSING",
        "DUPLICATE",
        "STALE",
        "DENY",
        "ASYNC",
        "LATE",
    ] {
        if matches!(scenario, "ASYNC" | "LATE") {
            fs::write(
                dir.join("test.hard"),
                HANDLE.replace("7 deg", "7 deg within 50ms"),
            )
            .unwrap();
        }
        let mut p = Command::new(env!("CARGO_BIN_EXE_hard"))
            .args(["session", "test.hard", "--allow-native", "--allow-power"])
            .env("BENCH_TRACE", scenario)
            .env(format!("BENCH_{scenario}"), "1")
            .current_dir(&dir)
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .spawn()
            .unwrap();
        p.stdin
            .take()
            .unwrap()
            .write_all(b"connect\npower-on\npower-off\ndisconnect\n")
            .unwrap();
        let out = p.wait_with_output().unwrap();
        let data = String::from_utf8(out.stdout).unwrap();
        let trace = fs::read_to_string(dir.join(scenario)).unwrap();
        match scenario {
            "OK" | "ASYNC" => {
                assert_eq!(trace, "open\nenable\ndisable\nclose\n", "{data}");
                assert!(data.contains("READY"));
            }
            "NULL" => {
                assert_eq!(trace, "open\n");
                assert!(data.contains("CONNECT_UNCONFIRMED"));
            }
            "DENY" => {
                assert!(data.contains("SUPPLY_DENIED"));
                assert!(trace.ends_with("cancel\nclose\n"));
            }
            _ => {
                assert!(!trace.contains("enable"));
                assert!(trace.ends_with("close\n"));
                assert!(data.contains("FAULT"))
            }
        }
    }
    fs::remove_dir_all(dir).unwrap();
}

#[test]
fn feedback_watch_requires_an_interlocked_start_and_valid_qos() {
    let s = RELAY
        .replace(
            "require no_fault",
            "require no_fault\non duplicate reject\nafter acceptance require joints within 2500ms",
        )
        .replace(
            "on receive update joints",
            "qos reliable depth 3\non receive update joints",
        );
    let i = parse(&s).unwrap().interface.unwrap();
    assert_eq!(i.first_sample_ms, Some(2500));
    assert!(i.joint_qos.unwrap().reliable);
    for invalid in [
        s.replace("2500ms", "0ms"),
        s.replace("depth 3", "depth 0"),
        s.replace("reliable", "other"),
        s.replace("on duplicate reject", ""),
        s.replace("SAMPLE_EXPIRED inhibit start", "SAMPLE_EXPIRED"),
    ] {
        assert!(parse(&invalid).is_err());
    }
}

#[test]
fn joint_cadence_is_explicit_and_bounded() {
    let source = include_str!("../examples/interface/monitor.hard");
    let paced = source.replace(
        "on receive publish joints",
        "on receive publish joints at 20hz",
    );
    let input = parse(&paced)
        .unwrap()
        .interface
        .unwrap()
        .joint_input
        .unwrap();
    assert_eq!(input.joint_output_hz, Some(20));
    for invalid in ["0hz", "101hz", "20ms", "20", "-1hz"] {
        assert!(parse(&paced.replace("at 20hz", &format!("at {invalid}"))).is_err());
    }
    assert!(parse(&paced.replace("joints on_receive", "joints 20hz")).is_err());
}
