use hard::parse;

const CPP: &str = include_str!("../examples/cpp/arm.hard");
const SIM: &str = include_str!("../examples/simulation/arm.hard");

#[test]
fn reject_unsafe_inputs_and_simulator_route_mixing() {
    parse(CPP).unwrap();
    parse(SIM).unwrap();
    for bad in [
        CPP.replace("bench.hpp", "../bench.hpp"),
        CPP.replace("bench::Motor", "bench::Motor;bad"),
        CPP.replace("wrist.degrees", "wrist.degrees()"),
        CPP.replace("cpp power_off disable", "cpp power_off enable"),
        CPP.replace("cpp cancel stop", ""),
        SIM.replace("/hard_sim/", "/hardware/"),
        SIM.replace("sim_axis elbow", "sim_axis wrist"),
        SIM.replace("0 -1.5", "0 NaN"),
        SIM.replace("observe stdin", "observe native.v1 robot.so"),
        SIM.replace(
            "server ros2 {",
            "server ros2 {\nservice std_srvs/Trigger /status status",
        ),
    ] {
        assert!(parse(&bad).is_err());
    }
}

#[cfg(target_os = "linux")]
#[test]
fn compile_and_run_cpp_sdk() {
    use std::{
        fs,
        io::Write,
        process::{Command, Stdio},
    };
    let dir = std::env::temp_dir().join(format!("hard-cpp-{}", std::process::id()));
    fs::create_dir(&dir).unwrap();
    let cli = env!("CARGO_BIN_EXE_hard");
    let generated = Command::new(cli)
        .args(["bridge-cpp", "examples/cpp/arm.hard"])
        .output()
        .unwrap();
    assert!(generated.status.success());
    fs::write(dir.join("adapter.cpp"), generated.stdout).unwrap();
    fs::write(dir.join("arm.hard"), CPP).unwrap();
    for args in [
        vec!["examples/cpp/bench.cpp", "-o", "libbench.so"],
        vec![
            "adapter.cpp",
            "-L.",
            "-lbench",
            "-Wl,-rpath,$ORIGIN",
            "-o",
            "handle.so",
        ],
    ] {
        let mut command = Command::new("c++");
        command
            .current_dir(&dir)
            .arg("-I")
            .arg(std::env::current_dir().unwrap().join("examples/cpp"))
            .args([
                "-std=c++17",
                "-Wall",
                "-Werror",
                "-shared",
                "-fPIC",
                "-Wl,-z,defs",
            ]);
        if args[0].starts_with("examples/") {
            command
                .arg(std::env::current_dir().unwrap().join(args[0]))
                .args(&args[1..]);
        } else {
            command.args(args);
        }
        assert!(command.status().unwrap().success());
    }
    for throws in [false, true] {
        let mut cmd = Command::new(cli);
        if throws {
            cmd.env("BENCH_THROW", "1");
        } else {
            cmd.env_remove("BENCH_THROW");
        }
        let mut child = cmd
            .current_dir(&dir)
            .args(["session", "arm.hard", "--allow-native", "--allow-power"])
            .stdin(Stdio::piped())
            .stdout(Stdio::piped())
            .spawn()
            .unwrap();
        child
            .stdin
            .take()
            .unwrap()
            .write_all(b"connect\npower-on\npower-off\ndisconnect\n")
            .unwrap();
        let result = child.wait_with_output().unwrap();
        let text = String::from_utf8(result.stdout).unwrap();
        assert!(result.status.success(), "{text}");
        if throws {
            assert!(
                text.contains("SDK_EXCEPTION") && !text.contains("READY"),
                "{text}"
            );
        } else {
            assert!(
                text.contains("READY") && text.contains("0.523598"),
                "{text}"
            );
        }
    }
    fs::remove_dir_all(dir).unwrap();
}

#[test]
fn invalid_cpp_inputs_never_reach_generation() {
    let doc = CPP.replace("cpp read sample", "cpp read sample()");
    assert!(parse(&doc).is_err());
    let d = parse(SIM).unwrap();
    assert!(d.motion().is_none() && d.control.is_none());
    assert_eq!(
        hard::review::capabilities(&d)["action_targets"],
        serde_json::json!([])
    );
}
