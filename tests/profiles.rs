use std::{
    fs,
    path::Path,
    process::{Command, Output},
};

fn expand(path: &Path, name: &str) -> Output {
    Command::new(env!("CARGO_BIN_EXE_hard"))
        .arg("expand")
        .arg(path)
        .args(["--profile", name])
        .output()
        .unwrap()
}

#[test]
fn select_one_validated_profile() {
    let path = Path::new("examples/profiles/robot.hard");
    for (name, device) in [("default", "bench"), ("playback", "replay")] {
        let out = expand(path, name);
        assert!(out.status.success());
        let d = hard::parse(std::str::from_utf8(&out.stdout).unwrap()).unwrap();
        assert_eq!(d.name(), device);
        assert_eq!(d.joints(), ["axis_1", "axis_2", "wrist"]);
    }
    assert!(!expand(path, "missing").status.success());
}

#[test]
fn reject_unsafe_parts_and_invalid_profiles() {
    let root = std::env::temp_dir().join(format!("hard-profiles-{}", std::process::id()));
    fs::create_dir(&root).unwrap();
    let file = root.join("robot.hard");
    let parts = root.join("parts");
    fs::create_dir(&parts).unwrap();
    let spec = include_str!("../examples/profiles/robot.hard");
    fs::write(&file, spec).unwrap();
    let part = parts.join("joints.inc");
    assert!(!expand(&file, "default").status.success());
    for content in [
        "...[\"parts/joints.inc\"]",
        "}\ndevice other {",
        "fault BROKEN {",
        "joint x\njoint x",
    ] {
        fs::write(&part, content).unwrap();
        assert!(!expand(&file, "default").status.success());
    }
    fs::write(&part, "joint wrist").unwrap();
    for bad in [
        spec.replace("parts/joints.inc", "parts/../parts/joints.inc"),
        spec.replace("profile playback", "profile default"),
        spec.replace("profile default", "profile other"),
        spec.replace("parts/joints.inc", "/tmp/joints.inc"),
        spec.replace("parts/joints.inc", "https://example.invalid/joints.inc"),
    ] {
        fs::write(&file, bad).unwrap();
        assert!(!expand(&file, "default").status.success());
    }
    #[cfg(unix)]
    {
        fs::write(&file, spec).unwrap();
        fs::rename(&part, root.join("other")).unwrap();
        std::os::unix::fs::symlink(root.join("other"), &part).unwrap();
        assert!(!expand(&file, "default").status.success());
    }
    fs::remove_dir_all(root).unwrap();
}

#[test]
fn inline_definitions_are_local_and_nonrecursive() {
    let file = std::env::temp_dir().join(format!("inline-{}.hard", std::process::id()));
    let spec = "hard 0.0.1\ndefine arm {\njoint wrist\n}\nprofile default {\ndevice bench {\nobserve stdin\n...arm\n}\n}\n";
    fs::write(&file, spec).unwrap();
    let out = expand(&file, "default");
    assert!(out.status.success());
    assert_eq!(
        hard::parse(std::str::from_utf8(&out.stdout).unwrap())
            .unwrap()
            .joints(),
        ["wrist"]
    );
    for invalid in [
        spec.replace("...arm", "...unknown"),
        spec.replace("...arm", "...arm\n...arm"),
        spec.replace("joint wrist", "...arm"),
        spec.replace("joint wrist", "joint wrist\n}\ndefine arm {\njoint other"),
        spec.replace("joint wrist", ""),
    ] {
        fs::write(&file, invalid).unwrap();
        assert!(!expand(&file, "default").status.success());
    }
    fs::remove_file(file).unwrap();
}
