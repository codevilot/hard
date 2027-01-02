use std::process::Command;

const SPEC: &str = include_str!("../examples/ros2/secure.hard");

#[test]
fn console_contract_is_fail_closed() {
    let device = hard::parse(SPEC).unwrap();
    let caps = hard::review::capabilities(&device);
    assert_eq!(caps["security"]["mode"], "enforce");
    assert_eq!(caps["authority"]["timeout_ms"], 150);
    for (from, to) in [
        ("mode enforce", "mode disabled"),
        ("mode enforce", "mode permissive"),
        ("mode enforce", "mode enforce\nmode enforce"),
        ("enclave /bench/session", "enclave /bench/authority"),
        ("keystore /etc/hard/keys", "keystore ../unsafe"),
        ("keystore /etc/hard/keys", "keystore /a/../b"),
        ("enclave /bench/session", "enclave /bench/*"),
        ("provider console", "provider unknown"),
        ("require onsite", ""),
        ("require occupancy", ""),
        ("timeout 150ms", "timeout 300ms"),
        ("lifecycle supervised 150", "lifecycle supervised 100"),
        ("on lost cancel", "on lost ignore"),
        ("on fault cancel", ""),
        ("supervisor /control/owner", ""),
        ("supervisor /control/owner", "supervisor /rosout"),
        ("supervisor /control/owner", "supervisor /arm/motors"),
    ] {
        assert!(
            hard::parse(&SPEC.replace(from, to)).is_err(),
            "{from} -> {to}"
        );
    }
}

#[test]
fn observation_security_is_optional() {
    let definition = |body: &str| {
        format!(
            "hard 0.0.1\ndevice probe {{\ntransport ros2 {{\n{body}\nsubscribe sensor_msgs/JointState /state\n}}\njoint j\n}}"
        )
    };
    let old = hard::parse(&definition("")).unwrap();
    assert!(old.security.is_none());
    for mode in ["disabled", "permissive", "enforce"] {
        let keys = if mode == "disabled" {
            ""
        } else {
            "keystore /tmp/keys\nenclave /probe"
        };
        let d = hard::parse(&definition(&format!(
            "security {{\nmode {mode}\n{keys}\n}}"
        )))
        .unwrap();
        assert_eq!(d.security.as_ref().unwrap().mode, mode);
        assert_eq!(
            hard::review::diff(&old, &d)["changes"][0]["field"],
            "security"
        );
    }
}

#[test]
fn policy_is_offline_and_scope_is_directional() {
    let output = Command::new(env!("CARGO_BIN_EXE_hard"))
        .args(["policy", "examples/ros2/secure.hard"])
        .output()
        .unwrap();
    assert!(output.status.success());
    let xml = String::from_utf8(output.stdout).unwrap();
    let (session, issuer) = xml
        .split_once("<enclave path=\"/bench/authority\">")
        .unwrap();
    assert!(session.contains("<actions call=\"ALLOW\">"));
    assert!(!issuer.contains("<actions"));
    assert!(!xml.contains('*'));
    assert!(issuer.contains("<topic>/control/owner</topic>"));
    assert!(
        !session
            .split_once("<topics subscribe")
            .unwrap()
            .0
            .contains("/control/owner")
    );
}
