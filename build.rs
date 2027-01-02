use std::{env, path::PathBuf, process::Command};

fn main() {
    if env::var_os("CARGO_FEATURE_ROS2").is_none() {
        return;
    }
    assert_eq!(
        env::var("CARGO_CFG_TARGET_OS").unwrap(),
        "linux",
        "ROS 2 requires Linux"
    );
    for key in ["HARD_ROS_OBJECT", "AMENT_PREFIX_PATH", "CXX"] {
        println!("cargo:rerun-if-env-changed={key}");
    }
    for file in ["ros2/compile.sh", "ros2/transport.cpp", "include/hard.h"] {
        println!("cargo:rerun-if-changed={file}");
    }
    let obj = match env::var_os("HARD_ROS_OBJECT") {
        Some(path) => {
            let file = PathBuf::from(path)
                .canonicalize()
                .expect("missing transport object");
            println!("cargo:rerun-if-changed={}", file.display());
            file
        }
        None => {
            let path = PathBuf::from(env::var_os("OUT_DIR").unwrap()).join("transport.o");
            assert!(
                Command::new("bash")
                    .arg("ros2/compile.sh")
                    .arg(&path)
                    .status()
                    .expect("compile ROS transport")
                    .success()
            );
            path
        }
    };
    println!("cargo:rustc-link-arg-bin=hard={}", obj.display());
    for p in env::split_paths(&env::var_os("AMENT_PREFIX_PATH").expect("missing AMENT_PREFIX_PATH"))
    {
        println!(
            "cargo:rustc-link-arg-bin=hard=-L{}",
            p.join("lib").display()
        );
    }
    for symbol in [
        "hard_ros_configure_v3",
        "hard_ros_reset_v1",
        "hard_ros_shutdown_v1",
        "hard_abi",
        "hard_read_v1",
        "hard_setup_v2",
        "hard_poll_v2",
        "hard_move_v2",
    ] {
        println!("cargo:rustc-link-arg-bin=hard=-Wl,--export-dynamic-symbol={symbol}");
    }
    for lib in [
        "diagnostic_msgs__rosidl_typesupport_cpp",
        "std_msgs__rosidl_typesupport_cpp",
        "dynamixel_interfaces__rosidl_typesupport_cpp",
        "rclcpp_action",
        "rcl_action",
        "action_msgs__rosidl_typesupport_cpp",
        "control_msgs__rosidl_typesupport_cpp",
        "trajectory_msgs__rosidl_typesupport_cpp",
        "rosidl_runtime_c",
        "rclcpp",
        "rcl",
        "rcutils",
        "rmw",
        "tracetools",
        "libstatistics_collector",
        "statistics_msgs__rosidl_typesupport_cpp",
        "sensor_msgs__rosidl_typesupport_cpp",
        ":libstdc++.so.6",
    ] {
        println!("cargo:rustc-link-arg-bin=hard=-l{lib}");
    }
}
