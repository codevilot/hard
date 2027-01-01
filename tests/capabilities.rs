#[test]
fn channels_are_observation_only() {
    let d = hard::parse(include_str!("../examples/channels/lift.hard")).unwrap();
    let c = hard::review::capabilities(&d);
    assert_eq!(c["runtime_readiness"], "unknown");
    assert_eq!(c["observe"]["channels"]["height"]["unit"], "m");
    assert_eq!(c["action_targets"], serde_json::json!([]));
    assert!(c["motion"].is_null());
}
