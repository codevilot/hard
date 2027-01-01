use hard::parse;
const LIFT: &str = include_str!("../examples/channels/lift.hard");
const FRAME: &str = include_str!("../examples/channels/lift.json");
#[test]
fn dimensional_observations() {
    let d = parse(LIFT).unwrap();
    assert!(d.joints().is_empty());
    let s = d.read_channels(FRAME).unwrap();
    assert_eq!(s["channels"]["height"]["values"][0], 0.2);
    for bad in [
        FRAME.replace("mm", "deg"),
        FRAME.replace("base", "wrist"),
        FRAME.replace("200", "1,2"),
        FRAME.replace("load", "weight"),
    ] {
        assert!(d.read_channels(&bad).is_err());
    }
    assert!(parse(&LIFT.replace("observe stdin", "observe stdin\njoint wrist")).is_err());
}
