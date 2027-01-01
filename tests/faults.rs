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
            comm_state: 0,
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

#[test]
fn register_predicates_and_custom_signals() {
    let spec = |op: &str| {
        SPEC.replace("on fault cancel",&format!("fault VENDOR_FLAG {{\nsignal 110\nsource motor.dxl_hw_state\nwhen {op}\ninhibit motion\n}}\non fault cancel"))
    };
    for (op, want) in [
        ("bit 7", true),
        ("all 0x81", true),
        ("all 0x82", false),
        ("any 0x03", true),
        ("== 129", true),
        ("== 1", false),
    ] {
        let d = parse(&spec(op)).unwrap();
        let f = d.faults.last().unwrap();
        assert_eq!(
            f.matches(&Feedback {
                dxl_hw_state: 129,
                torque_state: true,
                comm_state: 0,
                joint_age_ms: 0
            }),
            want
        );
    }
    for op in ["bit 8", "any 0", "== 0", "all 256"] {
        assert!(parse(&spec(op)).is_err())
    }
    assert!(parse(&spec("bit 3").replace("signal 110", "signal 9")).is_err());
}

#[test]
fn scoped_recovery_is_explicit_and_cannot_override_a_lock() {
    let d = parse(SPEC).unwrap();
    let rule = d.faults.iter().find(|f| f.signal == 4).unwrap();
    assert!(rule.matches(&Feedback {
        dxl_hw_state: 0,
        comm_state: 7,
        torque_state: true,
        joint_age_ms: 0
    }));
    assert!(rule.needs_approval());
    for bad in [
        SPEC.replace("require operator_approval", "require fresh_feedback"),
        SPEC.replace("require operator_approval", "require auto_resume"),
        SPEC.replace("recovery {", "recovery manual\nrecovery {"),
        SPEC.replace("recovery {", "recovery {\nrecovery {"),
        SPEC.replace("recovery {", "on enter cancel\nrecovery {"),
        SPEC.replace("recovery {", "recovery {\n}"),
    ] {
        assert!(parse(&bad).is_err(), "{bad}")
    }
    let named = SPEC.replace(
        "joints axis 1..2",
        "joints axis 1..2\ncontroller members axis2 axis1\nexpect members axis1 axis2",
    );
    assert!(parse(&named).is_ok());
    assert!(parse(&named.replace("axis2 axis1", "axis2 axis2")).is_err());
}
