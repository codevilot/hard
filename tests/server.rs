use hard::parse;
use std::process::Command;

const BENCH: &str = include_str!("../examples/server/arm.hard");

#[test]
fn validates_native_server_and_permissions() {
    let server = parse(BENCH).unwrap().server.unwrap();
    assert_eq!(server.endpoints["power"], "/bench/power");
    assert_eq!(server.rates["joints"], 20);
    for bad in [
        BENCH.replace("20hz", "101hz"),
        BENCH.replace("20hz", "20"),
        BENCH.replace("10hz", "0hz"),
        BENCH.replace("/bench/status", "/bench/joints"),
        BENCH.replace("std_srvs/SetBool", "std_srvs/Trigger"),
        BENCH.replace("status status", "status shell"),
        BENCH.replace("motion wrist -1 1 0.01 0.01", ""),
        BENCH.replace("joint wrist", "joint wrist\n    joint elbow"),
        BENCH.replace(
            "server ros2 {",
            "server ros2 {\n    client std_srvs/SetBool /up driver",
        ),
    ] {
        assert!(parse(&bad).is_err(), "{bad}");
    }
    for flags in [
        vec![],
        vec!["--allow-native", "--execute"],
        vec!["--allow-native", "--allow-power"],
        vec!["--allow-driver"],
    ] {
        let out = Command::new(env!("CARGO_BIN_EXE_hard"))
            .args(["serve", "examples/server/arm.hard"])
            .args(flags)
            .output()
            .unwrap();
        assert!(!out.status.success());
        assert!(String::from_utf8_lossy(&out.stderr).contains("permissions"));
    }
}

#[test]
fn validates_driver_routing() {
    let spec = include_str!("../examples/ros2/ros2.hard").replace(
        "    lifecycle",
        "    driver init s6
    driver package demo
    driver daemon daemon.launch.py
    driver manager libmanager.so
    driver set_bool /demo/set
    driver launch robot.launch.py
    driver plugin libdevice.so
    driver sdk libsdk.so
    driver stop SIGTERM
    server ros2 {
        service std_srvs/SetBool /demo/set driver
        client std_srvs/SetBool /vendor/set driver
        publish sensor_msgs/JointState /demo/joints joints 10hz
    }
    lifecycle",
    );
    parse(&spec).unwrap();
    for bad in [
        spec.replace("/vendor/set", "/demo/set"),
        spec.replace("/demo/joints", "/arm/joint_states"),
        spec.replace("driver set_bool /demo/set", "driver set_bool /other"),
        spec.replace("client std_srvs/SetBool /vendor/set driver", ""),
        spec.replace(
            "client std_srvs/SetBool /vendor/set driver",
            "service std_srvs/Trigger /reset reset",
        ),
    ] {
        assert!(parse(&bad).is_err());
    }
}

#[test]
fn event_order_and_policy_are_checked_before_loading() {
    let driver = include_str!("../examples/ros2/driver.hard");
    let plan = parse(driver).unwrap().lifecycle.unwrap();
    assert!(plan.flow.inhibit_start);
    assert_eq!(plan.flow.requests["start"].reply_ms, 8000);
    for bad in [
        BENCH.replace("verify ready", "verify off"),
        BENCH.replace("require off", ""),
        BENCH.replace("call bench_enable", "call evil;"),
        BENCH.replace("on signal 20", "on signal 999"),
        BENCH.replace("on connect {", "hook connect other\non connect {"),
        driver.replace("true once", "false once"),
        driver.replace("8000ms", "8001ms"),
        driver.replace("1000ms", "0ms"),
        driver.replace("on unknown lock", ""),
        driver.replace("on stop", "on start"),
        driver.replace("inhibit start", "inhibit stop"),
        driver.replace("publish std_msgs/String /demo/errors errors", ""),
    ] {
        assert!(parse(&bad).is_err(), "{bad}");
    }
}
