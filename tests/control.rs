use hard::parse;
use std::process::Command;

const SPEC: &str = include_str!("../examples/ros2/control.hard");
#[test]
fn validate_control_routes_and_guards() {
    let plan = parse(SPEC).unwrap();
    assert_eq!(
        plan.control
            .as_ref()
            .unwrap()
            .route(plan.joints(), "axis_2"),
        Some("/bench/arm/follow_joint_trajectory")
    );
    for bad in [
        SPEC.replace("through axis_2","through axis_3"),
        SPEC.replace("axis_1 through axis_2","axis_2 through axis_1"),
        SPEC.replace("0.008","NaN"),
        SPEC.replace("0.0005","0.007"),
        SPEC.replace("0.008","0.5"),
        SPEC.replace("150ms","151ms"),
        SPEC.replace("2000ms","10ms"),
        SPEC.replace("/bench/error","/bench/positions"),
        SPEC.replace("supervisor /bench/permit 150ms",""),
        SPEC.replace("stop stop_driver",""),
        SPEC.replace("start launch_driver","start launch_driver\nstart duplicate"),
        SPEC.replace("action control_msgs","action control_msgs/FollowJointTrajectory /other/follow_joint_trajectory axis_1 through axis_1\naction control_msgs"),
    ] {assert!(parse(&bad).is_err(),"{bad}");}
}
#[test]
fn control_is_offline_by_default() {
    let run = |args: &[&str]| {
        Command::new(env!("CARGO_BIN_EXE_hard"))
            .args(["control", "examples/ros2/control.hard"])
            .args(args)
            .output()
            .unwrap()
    };
    for op in [&["start"][..], &["stop"], &["move", "axis_1", "0.005"]] {
        let out = run(op);
        assert!(out.status.success());
        let v: serde_json::Value = serde_json::from_slice(&out.stdout).unwrap();
        assert_eq!(v["executed"], false);
    }
    for bad in [
        &["move", "axis_3", "0.1"][..],
        &["move", "axis_1", "inf"],
        &["start", "--execute", "--execute"],
        &["toggle"],
    ] {
        assert!(!run(bad).status.success());
    }
}
#[test]
fn observation_edits_do_not_expand_authority() {
    let spec = SPEC.replace(
        "joints axis_ 1..2",
        "joint axis_1\njoint unrelated\njoint axis_2",
    );
    let p = parse(&spec).unwrap();
    assert_eq!(
        p.control.as_ref().unwrap().route(p.joints(), "unrelated"),
        None
    );
    assert!(parse(&spec.replace("axis_1 through axis_2", "members axis_2 axis_1")).is_ok());
    assert!(parse(&spec.replace("axis_1 through axis_2", "members axis_1 axis_1")).is_err());
    assert!(
        parse(&spec.replace(
            "device test_arm",
            "requires runtime 99.0.0\ndevice test_arm"
        ))
        .is_err()
    );
}
