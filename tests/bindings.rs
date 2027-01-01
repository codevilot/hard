use hard::parse;

fn spec(body: &str) -> String {
    format!("hard 0.0.1\ndevice fixture {{\njoints axis 1..2\n{body}\n}}")
}

#[test]
fn ros_bindings_are_explicit_and_complete() {
    let read = "observe ros2.joint_state /arm/states";
    assert!(parse(&spec(read)).unwrap().trajectory().is_none());
    let config = format!(
        "{read}\nlifecycle supervised 150\nstartup_ms 2500\nfault_topic /error\nsupervisor /owner\nmotion axis2 -1 1 0.01 0.1\ntrajectory /arm/controller 2\ndynamixel /arm/bus 1..2 5\noptional_pair 6 8"
    );
    let d = parse(&spec(&config)).unwrap();
    let t = d.trajectory().unwrap();
    assert_eq!(t.motors, [1, 2, 5]);
    assert_eq!(t.optional_pair, Some([6, 8]));
    for bad in [
        config.replace("6 8", "1 8"),
        config.replace("6 8", "6 6"),
        config.replace("1..2 5", "2..1"),
        config.replace("1..2 5", "1..2 2"),
        config.replace("/arm/bus", "../bus"),
        config.replace("controller 2", "controller 0"),
        config.replace("trajectory /arm/controller 2", ""),
        config.replace("dynamixel /arm/bus 1..2 5", ""),
        config.replace(read, "observe c.f64 libdevice.so read_all"),
        config.replace("axis2", "unknown"),
        format!("{read}\ntrajectory /controller 1"),
        "observe c.f64 ../bad.so read_all".into(),
        "observe c.f64 vendor.so bad-name".into(),
    ] {
        assert!(parse(&spec(&bad)).is_err(), "{bad}");
    }
    assert!(parse(&spec(&config).replace("0.0.1", "9.9.9")).is_err());
}

#[cfg(target_os = "linux")]
#[test]
fn buffer_without_hard_exports() {
    use std::{fs, process::Command};
    let dir = std::env::temp_dir().join(format!("hard-buffer-{}", std::process::id()));
    fs::create_dir(&dir).unwrap();
    let file = dir.join("fixture.hard");
    let run = |symbol: &str, args: &[&str]| {
        fs::write(
            &file,
            spec(&format!(
                "observe c.f64 vendor.so {symbol}\nunits rad\norder 0 1"
            )),
        )
        .unwrap();
        Command::new(env!("CARGO_BIN_EXE_hard"))
            .arg(args[0])
            .arg(&file)
            .args(&args[1..])
            .output()
            .unwrap()
    };
    assert!(run("positions", &["check"]).status.success());
    fs::write(
        dir.join("fixture.c"),
        r#"
#include <stdint.h>
int32_t positions(double *out, uint32_t n) {
    if (n != 2) return 7;
    out[0] = 0.25; out[1] = -0.5; return 0;
}
int32_t partial(double *out, uint32_t n) { out[0]=0; return 0; }
int32_t failed(double *out, uint32_t n) { return 42; }
"#,
    )
    .unwrap();
    assert!(
        Command::new("cc")
            .current_dir(&dir)
            .args(["-shared", "-fPIC", "fixture.c", "-o", "vendor.so"])
            .status()
            .unwrap()
            .success()
    );
    assert!(!run("positions", &["observe"]).status.success());
    let args = ["observe", "--allow-native"];
    let result = run("positions", &args);
    assert!(result.status.success(), "{:?}", result.stderr);
    let sample: serde_json::Value = serde_json::from_slice(&result.stdout).unwrap();
    assert_eq!(sample["positions"], serde_json::json!([0.25, -0.5]));
    for symbol in ["partial", "failed", "absent"] {
        assert!(!run(symbol, &args).status.success());
    }
    fs::remove_dir_all(dir).unwrap();
}

#[test]
fn typed_ros_endpoints_and_fault_policy() {
    let spec = include_str!("../examples/ros2/ros2.hard");
    let d = parse(spec).unwrap();
    let t = d.trajectory().unwrap();
    assert_eq!(t.action, "/arm/controller/follow_joint_trajectory");
    assert_eq!(t.controller, "/arm/controller");
    assert_eq!(t.motor_topic, "/arm/motors");
    assert!(t.cancel_on_fault);
    for bad in [
        spec.replace("on fault cancel", ""),
        spec.replace("on fault cancel", "on fault ignore"),
        spec.replace("on fault cancel", "on fault cancel\non fault cancel"),
        spec.replace("/follow_joint_trajectory", "/bad"),
        spec.replace("sensor_msgs/JointState", "sensor_msgs/Unknown"),
        spec.replace("/arm/motors", "arm/motors"),
        spec.replace("dynamixel_interfaces/DynamixelState", "std_msgs/String"),
        spec.replace("control_msgs/FollowJointTrajectory", "control_msgs/Unknown"),
        spec.replace("subscribe", "observe stdin\nsubscribe"),
    ] {
        assert!(parse(&bad).is_err(), "{bad}");
    }
}

#[test]
fn ros_execution_requires_a_linked_transport() {
    let result = std::process::Command::new(env!("CARGO_BIN_EXE_hard"))
        .args(["inspect", "examples/ros2/ros2.hard"])
        .output()
        .unwrap();
    if cfg!(feature = "ros2") {
        assert!(result.status.success(), "{result:?}");
        assert!(String::from_utf8_lossy(&result.stdout).contains("builtin:ros2"));
    } else {
        assert!(!result.status.success());
        assert!(String::from_utf8_lossy(&result.stderr).contains("--features ros2"));
    }
}

#[test]
fn scoped_bindings_preserve_flat_semantics() {
    for (kind, body) in [
        ("ros2", "subscribe sensor_msgs/JointState /arm/states"),
        ("native", "observe native.v1 libarm.so"),
        (
            "native",
            "observe c.f64 libarm.so read\nunits rad\norder 0 1",
        ),
        ("stdin", "observe stdin"),
    ] {
        let scoped = spec(&format!("transport {kind} {{\n{body}\n}}"));
        assert_eq!(
            serde_json::to_value(parse(&scoped).unwrap()).unwrap(),
            serde_json::to_value(parse(&spec(body)).unwrap()).unwrap()
        );
    }
    for bad in [
        "transport ros2 {\nobserve stdin\n}",
        "transport native {\nobserve native.v1 libarm.so\n}\nobserve stdin",
        "observe stdin\ntransport stdin {\nobserve stdin\n}",
        "transport tcp {\nbind 127.0.0.1:1234 json\n}",
        "transport udp {\nbind 0.0.0.0:1234 json\n}",
        "transport udp {\nbind 127.0.0.1:0 json\n}",
        "transport tcp {\nconnect 127.0.0.1:1234 json\n}\nlifecycle oneshot\nmotion axis1 -1 1 0.01 0.1",
        "transport ros2 {\n}",
        "transport ros2 {\ntransport ros2 {\n}",
    ] {
        assert!(parse(&spec(bad)).is_err(), "{bad}");
    }
}
