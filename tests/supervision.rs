use hard::parse;
const ARM: &str = "hard 0.0.1
device test_arm {
 observe native.v1 sdk.so
 joint elbow
 lifecycle supervised 150
 startup_ms 1500
 motion elbow -1 1 0.1 0.2
}";
const BUFFER: &str = "hard 0.0.1
device encoder {
 observe c.f32 sdk.so angles
 units deg
 order 1 0
 joint a
 joint b
}";

#[test]
fn no_implicit_units_or_permutation() {
    assert!(parse(BUFFER).is_ok());
    for bad in [
        BUFFER.replace("units deg", ""),
        BUFFER.replace("order 1 0", ""),
        BUFFER.replace("1 0", "0 0"),
        BUFFER.replace("1 0", "0 2"),
        BUFFER.replace("deg", "degrees"),
        BUFFER.replace("0.0.1", "9.9.9"),
        ARM.replace("startup_ms 1500", ""),
        ARM.replace("1500", "5001"),
        ARM.replace("1500", "0"),
        ARM.replace("startup_ms", "fault_topic"),
    ] {
        assert!(parse(&bad).is_err(), "{bad}");
    }
}

#[test]
fn ros_supervision_has_no_defaults() {
    let ros=ARM.replace("observe native.v1 sdk.so","observe ros2.joint_state /state\ntrajectory /controller 1\ndynamixel /bus 1\nfault_topic /error\nsupervisor /owner");
    assert!(parse(&ros).is_ok());
    for bad in [
        ros.replace("/owner", "/error"),
        ros.replace("supervisor /owner", ""),
        ros.replace("/owner", "../host"),
        ros.replace("fault_topic /error", ""),
        ros.replace("0.0.1", "9.9.9"),
    ] {
        assert!(parse(&bad).is_err(), "{bad}");
    }
}

#[cfg(target_os = "linux")]
mod native {
    use super::*;
    use serde_json::Value;
    use std::{
        fs,
        io::Write,
        path::PathBuf,
        process::{Command, Stdio},
    };
    struct Fixture(PathBuf);
    impl Drop for Fixture {
        fn drop(&mut self) {
            let _ = fs::remove_dir_all(&self.0);
        }
    }
    impl Fixture {
        fn new(name: &str) -> Self {
            let dir = std::env::temp_dir().join(format!("hard05-{name}-{}", std::process::id()));
            fs::create_dir(&dir).unwrap();
            fs::write(
                dir.join("sdk.c"),
                r#"
#include "hard.h"
#include <stdlib.h>
#include <stdio.h>
__attribute__((constructor)) static void init(void){fclose(fopen("loaded","w"));}
int32_t angles(float *out,uint32_t n){if(n!=2)return 3; out[0]=90;out[1]=-45;return 0;}
int32_t radians(double *out,uint32_t n){if(n!=2)return 3;out[0]=0.25;out[1]=-0.75;return 0;}
uint32_t hard_abi(void){return 1;}
int32_t hard_read_v1(const char *const *keys,uint32_t count,double *out){return 1;}
int32_t hard_setup_v2(uint32_t ms,const char *f,const char *s){return ms!=1500||*f||*s;}
static double position;
int32_t hard_poll_v2(uint32_t ms,hard_report *r){
    if(ms!=150)return 6;
    r->position=position;
    if(getenv("OVERFLOW"))r->count=65;
    if(getenv("MULTI")){
        r->count=3;
        r->faults[0]=(hard_fault){20,7,36};
        r->faults[1]=(hard_fault){21,7,36};
        r->faults[2]=r->faults[1];
    }
    return 0;
}
int32_t hard_move_v2(const char *name,double current,double target,uint32_t ms){
    int rc=atoi(getenv("RESULT"));if(!rc)position=target;return rc;
}
"#,
            )
            .unwrap();
            assert!(
                Command::new("cc")
                    .arg("-I")
                    .arg(std::env::current_dir().unwrap().join("include"))
                    .current_dir(&dir)
                    .args(["-shared", "-fPIC", "sdk.c", "-o", "sdk.so"])
                    .status()
                    .unwrap()
                    .success()
            );
            fs::remove_file(dir.join("sdk.c")).unwrap();
            Self(dir)
        }
        fn cmd(&self, manifest: &str, mode: &str) -> Command {
            fs::write(self.0.join("robot.hard"), manifest).unwrap();
            let mut cmd = Command::new(env!("CARGO_BIN_EXE_hard"));
            cmd.current_dir(&self.0).args([mode, "robot.hard"]);
            cmd
        }
        fn session(&self, result: &str, scenario: &str) -> Vec<Value> {
            let mut p = self
                .cmd(ARM, "session")
                .args(["--allow-native", "--execute"])
                .env("RESULT", result)
                .env_remove("OVERFLOW")
                .env_remove("MULTI")
                .env(scenario, "1")
                .stdin(Stdio::piped())
                .stdout(Stdio::piped())
                .spawn()
                .unwrap();
            p.stdin
                .take()
                .unwrap()
                .write_all(b"connect\narm\nmove elbow 0.05 2000\nreset\nstatus\ndisconnect\n")
                .unwrap();
            let out = p.wait_with_output().unwrap();
            assert!(out.status.success());
            String::from_utf8(out.stdout)
                .unwrap()
                .lines()
                .map(|line| serde_json::from_str(line).unwrap())
                .collect()
        }
    }
    #[test]
    fn only_the_definition_changes() {
        let f = Fixture::new("buffer");
        let sample = f.cmd(BUFFER, "inspect").output().unwrap();
        assert!(sample.status.success());
        assert!(
            !f.cmd(&BUFFER.replace("angles", "absent"), "inspect")
                .output()
                .unwrap()
                .status
                .success()
        );
        assert!(!f.0.join("loaded").exists());
        let read = |text: &str| {
            let out = f
                .cmd(text, "observe")
                .arg("--allow-native")
                .output()
                .unwrap();
            assert!(out.status.success());
            serde_json::from_slice::<Value>(&out.stdout).unwrap()
        };
        let a = read(BUFFER);
        assert!((a["positions"][0].as_f64().unwrap() + std::f64::consts::FRAC_PI_4).abs() < 1e-9);
        assert!((a["positions"][1].as_f64().unwrap() - std::f64::consts::FRAC_PI_2).abs() < 1e-9);
        let b = read(
            &BUFFER
                .replace("c.f32", "c.f64")
                .replace("angles", "radians")
                .replace("deg", "rad")
                .replace("1 0", "0 1"),
        );
        assert_eq!(b["positions"], serde_json::json!([0.25, -0.75]));
    }
    #[test]
    fn unresolved_motion_cannot_reset() {
        let f = Fixture::new("motion");
        for (code, expected) in [
            ("31", "ACK_UNCONFIRMED"),
            ("33", "STOP_UNCONFIRMED"),
            ("99", "MOTION_UNCONFIRMED"),
        ] {
            let v = f.session(code, "BENCH");
            assert_eq!(v[2]["motion"], expected);
            assert_eq!(v[3]["request_error"], "MANUAL_RECONCILIATION_REQUIRED");
            assert_eq!(v[4]["state"], "FAULT");
        }
        for (code, expected) in [
            ("30", "GOAL_REJECTED"),
            ("32", "CANCELED_STATIONARY"),
            ("34", "PREFLIGHT_FAILED"),
        ] {
            let v = f.session(code, "BENCH");
            assert_eq!(v[2]["motion"], expected);
            assert_eq!(v[3]["state"], "DISCONNECTED");
        }
        assert_eq!(f.session("0", "BENCH")[2]["motion"], "COMPLETED");
    }
    #[test]
    fn contradictory_or_malformed_reports_block_commands() {
        let f = Fixture::new("signals");
        let v = f.session("0", "MULTI");
        assert_eq!(v[0]["faults"].as_array().unwrap().len(), 2);
        assert_eq!(v[0]["error"], "MOTOR_OVERHEATED");
        assert_eq!(v[2]["state"], "DISCONNECTED");
        assert_eq!(f.session("0", "OVERFLOW")[0]["error"], "INVALID_STATE");
    }
}
