use hard::{CapabilityCommand, parse};
const SESSION: &str = include_str!("../examples/capabilities/session.hard");
const SOCKET: &str = include_str!("../examples/capabilities/socket.hard");
const ROS: &str = include_str!("../examples/capabilities/ros2.hard");

#[test]
fn invalid_capabilities_cannot_add_authority() {
    for bad in [
        SESSION.replace("0.005 2000ms", "NaN 2000ms"),
        SESSION.replace("0.005 2000ms", "2 2000ms"),
        SESSION.replace("0.005 2000ms", "0 9ms"),
        SESSION.replace("capability arm", "capability gripper"),
        SESSION.replace("members wrist", "members missing"),
        SESSION.replace("await ready", "power_on"),
        SESSION.replace("inhibit motion", "allow motion"),
        SESSION.replace("motion wrist -1 1 0.01 0.01", ""),
        SOCKET.replace("127.0.0.1", "0.0.0.0"),
        SOCKET.replace("arm.joint_positions", "hand.joint_positions"),
        SOCKET.replace("observe joint_positions", "command joint_trajectory"),
        ROS.replace(
            "observe joint_positions",
            "members wrist\nobserve joint_positions",
        ),
        ROS.replace("arm.joint_positions", "arm.open"),
    ] {
        assert!(parse(&bad).is_err(), "{bad}");
    }
}

#[test]
fn presets_bind_to_existing_motion_and_ros_uses_existing_routes() {
    let d = parse(SESSION).unwrap();
    assert!(d.start_ready);
    assert_eq!(d.observation("arm").unwrap().members, ["wrist"]);
    assert!(d.observation("gripper").is_err());
    assert!(
        matches!(d.capability_command("gripper.open"),Some(CapabilityCommand::Session{joint,target:Some(0.005),duration_ms:Some(2000)}) if joint=="wrist")
    );
    let control = include_str!("../examples/ros2/control.hard").replace(
        "    control ros2 {",
        "capability tool {\nmembers axis_2\ncommand joint_trajectory\n}\ncontrol ros2 {",
    );
    assert!(
        matches!(parse(&control).unwrap().capability_command("tool.joint_trajectory"),Some(CapabilityCommand::Ros2{joints}) if joints==&["axis_2"])
    );
    assert!(parse(&control.replace("members axis_2", "members axis_2 through axis_1")).is_err());
}
