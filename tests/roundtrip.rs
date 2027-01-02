use std::process::Command;

const PLAN: &str = include_str!("../examples/simulation/roundtrip.hard");

#[test]
fn only_ordered_bounded_simulation_axes() {
    let d = hard::parse(PLAN).unwrap();
    assert!(d.motion().is_none() && d.control.is_none() && d.trajectory().is_none());
    let test = d.roundtrip.unwrap();
    assert_eq!(test.axes.len(), 2);
    assert_eq!(test.axes[0].initial, 0.1);
    for (a, b) in [
        ("observe stdin", "observe native.v1 libbench.so"),
        ("right_arm right", "right_arm left"),
        ("right_arm right", "right_arm other"),
        ("0.1 0 1 0.5", "0.1 0 1 0.0001"),
        ("0 -1 0 0.5", "0 -0.00001 0 0.5"),
        ("step_deg 0.25", "step_deg NaN"),
        ("step_deg 0.25", "step_deg 0.51"),
        ("step_deg 0.25", "step_deg 0.1\nstep_deg 0.1"),
        ("duration_ms 300", "duration_ms 0"),
        ("duration_ms 300", "duration_ms 300\ncycles 0"),
        ("duration_ms 300", "duration_ms 300\ncycles 100001"),
        ("duration_ms 300", "duration_ms 300\ncycles 2\ncycles 3"),
        ("tolerance_deg 0.01", "tolerance_deg 0.25"),
        ("tolerance_deg 0.01", ""),
    ] {
        assert!(hard::parse(&PLAN.replace(a, b)).is_err(), "accepted {b}");
    }
}

#[test]
fn no_live_test_mode() {
    for args in [
        ["test", "examples/simulation/roundtrip.hard", "--execute"],
        ["test", "examples/ros2/secure.hard", "--simulate"],
        ["serve", "examples/simulation/roundtrip.hard", "--simulate"],
    ] {
        assert!(
            !Command::new(env!("CARGO_BIN_EXE_hard"))
                .args(args)
                .output()
                .unwrap()
                .status
                .success()
        );
    }
}
