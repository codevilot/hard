use hard::{Frame, parse};
use std::{
    io::Write,
    process::{Command, Stdio},
};
fn spec(lines: &str) -> String {
    format!("hard 0.0.1\ndevice d {{\n{lines}\n}}")
}
#[test]
fn endpoints_and_comments() {
    let d = parse(&spec("observe stdin # test\r\njoints m 0..255")).unwrap();
    assert_eq!(d.joints().len(), 256);
    assert_eq!(d.joints()[255], "m255");
}
#[test]
fn grammar_rejects_ambiguity() {
    for lines in [
        "",
        "observe stdin",
        "joint a",
        "observe stdin\njoint b\njoint b",
        "observe stdin\njoints a 0..255\njoint b",
        "observe stdin\njoints m 1..3\njoint m2",
        "observe stdin\njoints a 2..1",
        "observe stdin\njoints a 01..2",
        "observe stdin\njoints a 1..256",
        "observe stdin\njoint 2",
        "observe native.v1 ../a.so\njoint a",
        "observe native.v1 /x.so\njoint a",
        "observe stdin\nobserve stdin\njoint a",
        "observe stdin\njoint a\naction move",
    ] {
        assert!(parse(&spec(lines)).is_err(), "{lines}");
    }
    for bad in [
        "",
        "hard 0.0.1",
        "hard 0.0.1\ndevice a {",
        "hard 0.0.1\ndevice a {\njoint a\nobserve stdin\n}\nmore",
    ] {
        assert!(parse(bad).is_err());
    }
    assert_eq!(
        parse(&spec("observe stdin\n# blank\njoint *"))
            .unwrap_err()
            .line,
        5
    );
}
#[test]
fn frame_validation() {
    let d = parse(&spec("observe stdin\njoint a")).unwrap();
    let frame = |names: Vec<&str>, positions| Frame {
        names: names.into_iter().map(String::from).collect(),
        positions,
    };
    assert_eq!(d.select(frame(vec!["b", "a"], vec![2., 1.])).unwrap(), [1.]);
    for bad in [
        frame(vec!["a"], vec![]),
        frame(vec!["b"], vec![1.]),
        frame(vec!["a", "a"], vec![1., 1.]),
        frame(vec!["a"], vec![f64::NAN]),
    ] {
        assert!(d.select(bad).is_err());
    }
}
fn stdin_sample(input: &[u8]) -> std::process::Output {
    let mut child = Command::new(env!("CARGO_BIN_EXE_hard"))
        .args(["observe", "examples/quickstart/arm.hard"])
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .unwrap();
    child.stdin.take().unwrap().write_all(input).unwrap();
    child.wait_with_output().unwrap()
}
#[test]
fn json_roundtrip() {
    let result = stdin_sample(include_bytes!("../examples/quickstart/frame.json"));
    assert!(result.status.success());
    let value: serde_json::Value = serde_json::from_slice(&result.stdout).unwrap();
    assert_eq!(
        value,
        serde_json::json!({"device":"bench_arm","names":["axis_1","axis_2","wrist"],"positions":[0.25,-0.5,0.125],"unit":"rad"})
    );
}
#[test]
fn malformed_input_has_no_sample() {
    for input in [
        "null",
        r#"[["axis_1","axis_2","wrist"],[1,2,3]]"#,
        "{}",
        "{\"names\":[],\"positions\":[]}",
        "[]",
        "{}{}",
    ] {
        let result = stdin_sample(input.as_bytes());
        assert!(!result.status.success() && result.stdout.is_empty() && !result.stderr.is_empty());
    }
}

#[test]
fn native_loader_contract() {
    use std::fs;
    let dir = std::env::current_exe()
        .unwrap()
        .parent()
        .unwrap()
        .join(format!("fixture-{}", std::process::id()));
    fs::create_dir(&dir).unwrap();
    let file = dir.join("arm.hard");
    let lib = format!("libbench.{}", std::env::consts::DLL_EXTENSION);
    let so = dir.join(&lib);
    let definition = include_str!("../examples/native/native.hard").replace("libbench.so", &lib);
    fs::write(&file, &definition).unwrap();
    let run = |mode: &str, allow: bool| {
        let mut cmd = Command::new(env!("CARGO_BIN_EXE_hard"));
        cmd.arg(mode).arg(&file);
        if allow {
            cmd.arg("--allow-native");
        }
        cmd.output().unwrap()
    };
    assert!(run("check", false).status.success());
    assert!(!run("observe", true).status.success());
    let compile = |path: &str| {
        assert!(
            Command::new(if cfg!(windows) { "gcc" } else { "cc" })
                .args(["-std=c11", "-Wall", "-Werror", "-Iinclude",])
                .args(if cfg!(windows) {
                    vec!["-shared"]
                } else if cfg!(target_os = "macos") {
                    vec!["-dynamiclib", "-fPIC"]
                } else {
                    vec!["-shared", "-fPIC"]
                })
                .args([path, "-o"])
                .arg(&so)
                .status()
                .unwrap()
                .success()
        );
    };
    compile("examples/native/bench.c");
    let denied = run("observe", false);
    assert!(
        !denied.status.success()
            && String::from_utf8_lossy(&denied.stderr).contains("--allow-native")
    );
    let ok = run("observe", true);
    assert!(ok.status.success());
    assert_eq!(
        ok.stdout,
        stdin_sample(include_bytes!("../examples/quickstart/frame.json")).stdout
    );
    let motion = |joint: &str, value: &str, ms: &str, execute: bool| {
        let mut cmd = Command::new(env!("CARGO_BIN_EXE_hard"));
        cmd.arg("move")
            .arg(&file)
            .args([joint, value, ms, "--allow-native"]);
        if execute {
            cmd.arg("--execute");
        }
        cmd.output().unwrap()
    };
    assert!(!motion("wrist", "0.15", "1000", true).status.success());
    let writable = include_str!("../examples/native/motion.hard").replace("libbench.so", &lib);
    fs::write(&file, &writable).unwrap();
    for (joint, value, ms, execute) in [
        ("axis_1", "0.15", "1000", true),
        ("wrist", "0.15", "1000", false),
        ("wrist", "NaN", "1000", true),
        ("wrist", "0.15", "100", true),
        ("wrist", "0.15", "0", true),
        ("wrist", "0.9", "1000", true),
        ("wrist", "0.25", "4000", true),
    ] {
        let denied = motion(joint, value, ms, execute);
        assert!(!denied.status.success() && denied.stdout.is_empty());
    }
    let moved = motion("wrist", "0.15", "1000", true);
    assert!(moved.status.success(), "{moved:?}");
    let feedback: serde_json::Value = serde_json::from_slice(&moved.stdout).unwrap();
    assert_eq!(feedback["positions"], serde_json::json!([0.25, -0.5, 0.15]));
    let source = dir.join("bad.c");
    fs::write(
        &source,
        r#"#include "hard.h"
uint32_t hard_abi(void){return 1;}
int32_t hard_read_v1(const char *const *names,uint32_t n,double *out){
    for(uint32_t i=0;i<n;i++){out[i]=0.125;}
    return 0;
}
int32_t hard_move_v1(const char *key,double expected,double target,uint32_t ms){return 0;}"#,
    )
    .unwrap();
    compile(source.to_str().unwrap());
    let stale = motion("wrist", "0.15", "1000", true);
    assert!(
        !stale.status.success() && String::from_utf8_lossy(&stale.stderr).contains("not confirmed")
    );
    fs::write(&file, definition).unwrap();
    for (body, error) in [
        (
            "unsigned hard_abi(void){return 2;}",
            "unsupported native ABI",
        ),
        ("unsigned hard_abi(void){return 1;}", "hard_read_v1"),
        (
            "unsigned hard_abi(void){return 1;} int hard_read_v1(const char *const *k,unsigned n,double *x){return -7;}",
            "status -7",
        ),
        (
            "unsigned hard_abi(void){return 1;} int hard_read_v1(const char *const *k,unsigned n,double *x){x[0]=1;return 0;}",
            "non-finite",
        ),
    ] {
        fs::write(&source, body).unwrap();
        compile(source.to_str().unwrap());
        let output = run("observe", true);
        assert!(!output.status.success() && output.stdout.is_empty());
        assert!(String::from_utf8_lossy(&output.stderr).contains(error));
    }
    #[cfg(unix)]
    {
        for (body, expected) in [
            (
                "#include <signal.h>\nunsigned hard_abi(void){raise(SIGKILL);return 0;}",
                "native worker failed",
            ),
            (
                "#include <unistd.h>\nunsigned hard_abi(void){sleep(30);return 0;}",
                "timed out",
            ),
        ] {
            fs::write(&source, body).unwrap();
            compile(source.to_str().unwrap());
            let result = run("observe", true);
            assert_eq!(result.status.code(), Some(1));
            assert!(
                result.stdout.is_empty()
                    && String::from_utf8_lossy(&result.stderr).contains(expected)
            );
        }
        fs::remove_file(&so).unwrap();
        std::os::unix::fs::symlink(&source, &so).unwrap();
        assert!(String::from_utf8_lossy(&run("observe", true).stderr).contains("symlink"));
    }
    fs::remove_dir_all(&dir).unwrap();
}

#[test]
fn motion_permissions_are_explicit() {
    let good = include_str!("../examples/native/motion.hard");
    for bad in [
        good.replace("hard 0.0.1", "hard 9.9.9"),
        good.replace("lifecycle oneshot", ""),
        good.replace(
            "lifecycle oneshot",
            "lifecycle oneshot\nlifecycle supervised 150\nstartup_ms 1000",
        ),
        good.replace("motion wrist", "motion missing"),
        good.replace("native.v1 libbench.so", "stdin"),
        good.replace("-0.5", "NaN"),
        good.replace("-0.5", "0.6"),
        good.replace("0.05", "0"),
        good.replace("0.05 0.1", "0.05 -1"),
        good.replace("}", "motion wrist -1 1 1 1\n}"),
    ] {
        assert_ne!(bad, good);
        assert!(parse(&bad).is_err(), "{bad}");
    }
    let crlf = good.lines().collect::<Vec<_>>().join("\r\n");
    assert!(parse(&crlf).unwrap().motion().is_some());
    let device = parse(good).unwrap();
    let rule = device.motion().unwrap();
    assert!(rule.validate(0.48, 0.5, 1000).is_ok());
    assert!(rule.validate(0.501, 0.5, 1000).is_err());
    assert!(rule.validate(0.0, 0.0, 1000).is_err());
    assert!(rule.validate(0.0, 0.01, 5001).is_err());
    assert!(rule.validate(0.0, f64::INFINITY, 1000).is_err());
}

#[test]
fn hyphens_are_local_to_joint_names() {
    parse(&spec("observe stdin\njoint L1-J\njoint R7-J")).unwrap();
    for name in ["-J", "L1/J", "L1.J"] {
        assert!(parse(&spec(&format!("observe stdin\njoint {name}"))).is_err());
    }
    assert!(
        parse(&spec(
            "observe c.f64 sdk.so read-joint\nunits rad\norder 0\njoint a"
        ))
        .is_err()
    );
}
