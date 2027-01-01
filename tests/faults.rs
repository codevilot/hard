use hard::{Feedback, parse};
const SPEC: &str = include_str!("../examples/ros2/faults.hard");
#[test]
fn fault_rules_bind_to_the_supervised_session() {
    let d = parse(SPEC).unwrap();
    let p = d.lifecycle.as_ref().unwrap();
    assert_eq!(p.flow.reconcile, [20, 21]);
    assert_eq!(p.errors[&20], "MOTOR_OVERHEATED");
    let matches = |raw, torque, age| {
        let f = Feedback {
            dxl_hw_state: raw,
            torque_state: torque,
            joint_age_ms: age,
        };
        d.faults
            .iter()
            .filter(|r| r.matches(&f))
            .map(|r| r.signal)
            .collect::<Vec<_>>()
    };
    assert!(matches(0, true, 150).is_empty());
    assert_eq!(matches(36, false, 151), [20, 21, 1, 3]);
    assert_eq!(
        parse(&SPEC.replace("timeout 150ms", "timeout 90ms"))
            .unwrap()
            .stale_ms(),
        Some(90)
    );
    for bad in [
        SPEC.replace("bit 2", "bit 5"),
        SPEC.replace("manual", "auto"),
        SPEC.replace("150ms", "160ms"),
        SPEC.replace("when false", "when true"),
        SPEC.replace("on fault cancel", ""),
        SPEC.replace("inhibit motion", ""),
        SPEC.replace("startup_ms", "error 20 OTHER\nstartup_ms"),
        SPEC.replace("severity critical", "severity critical\nseverity critical"),
    ] {
        assert!(parse(&bad).is_err(), "{bad}");
    }
}

#[test]
fn contract_rejects_unexpected_non_target_joint() {
    let s = SPEC.replace(
        "joints axis 1..2",
        "joint axis1\njoint axis2\nexpect joints axis 1..2\ncontroller joints axis 1..2",
    );
    assert_eq!(parse(&s).unwrap().controller_joints, ["axis1", "axis2"]);
    assert!(parse(&s.replace("joint axis1", "joint replacement")).is_err());
    assert!(
        parse(&s.replace("controller joints axis 1..2", "controller joints axis 2..3")).is_err()
    );
}
