//! Borrowed configuration copied by the ROS backend during worker startup.
use hard::Device;
use std::ffi::{CString, c_char};

#[repr(C)]
struct Config {
    topic: *const c_char,
    controller: *const c_char,
    bus: *const c_char,
    joint: *const c_char,
    action: *const c_char,
    motors: *const u8,
    count: u32,
    axes: u32,
    optional: [u8; 2],
    lower: f64,
    upper: f64,
    step: f64,
    speed: f64,
    members: *const *const c_char,
    member_count: u32,
    register_table: *const u32,
    signal_ids: *const i32,
    signal_count: u32,
}

pub fn configure(lib: &libloading::Library, device: &Device, topic: &str) -> Result<(), String> {
    let motion = device.motion();
    let trajectory = device.trajectory();
    let text = |s: &str| CString::new(s).map_err(|e| e.to_string());
    let topic = text(topic)?;
    let controller = text(trajectory.map_or("", |t| &t.controller))?;
    let bus = text(trajectory.map_or("", |t| &t.motor_topic))?;
    let action = text(trajectory.map_or("", |t| &t.action))?;
    let joint = text(motion.map_or("", |m| &m.joint))?;
    let ids = trajectory.map_or(&[][..], |t| t.motors.as_slice());
    let names = device
        .controller_joints
        .iter()
        .map(|s| text(s))
        .collect::<Result<Vec<_>, _>>()?;
    let members = names.iter().map(|s| s.as_ptr()).collect::<Vec<_>>();
    // Compile every possible register value with the same predicates as replay.
    // The transport copies the table once and needs no Rust calls on its control loop.
    let rules: Vec<_> = device
        .faults
        .iter()
        .filter(|r| r.predicate.is_some())
        .collect();
    let signals: Vec<_> = rules.iter().map(|r| r.signal).collect();
    let mut table = [0u32; 256];
    for raw in 1..=u8::MAX {
        let sample = hard::Feedback {
            dxl_hw_state: raw,
            torque_state: true,
            joint_age_ms: 0,
            comm_state: 0,
        };
        for (i, rule) in rules.iter().enumerate() {
            if rule.matches(&sample) {
                table[usize::from(raw)] |= 1 << i;
            }
        }
    }
    let config = Config {
        register_table: table.as_ptr(),
        signal_ids: signals.as_ptr(),
        signal_count: signals.len() as u32,
        members: members.as_ptr(),
        member_count: members.len() as u32,
        topic: topic.as_ptr(),
        controller: controller.as_ptr(),
        bus: bus.as_ptr(),
        joint: joint.as_ptr(),
        action: action.as_ptr(),
        motors: ids.as_ptr(),
        count: ids.len() as u32,
        axes: trajectory.map_or(0, |t| t.axes.into()),
        optional: trajectory.and_then(|t| t.optional_pair).unwrap_or_default(),
        lower: motion.map_or(0., |m| m.lower),
        upper: motion.map_or(0., |m| m.upper),
        step: motion.map_or(0., |m| m.max_step),
        speed: motion.map_or(0., |m| m.max_speed),
    };
    // SAFETY: trusted backend copies the borrowed fields before returning.
    let status = unsafe {
        let configure = lib
            .get::<unsafe extern "C" fn(*const Config) -> i32>(b"hard_ros_configure_v3")
            .map_err(|e| e.to_string())?;
        configure(&config)
    };
    if status != 0 {
        return Err(format!("ROS configuration rejected ({status})"));
    }
    Ok(())
}

// A ROS definition never selects an executable or a library from its directory.
pub fn provider_path(
    path: &std::path::Path,
    library: Option<&str>,
) -> Result<std::path::PathBuf, String> {
    if let Some(name) = library {
        return Ok(path
            .canonicalize()
            .map_err(|e| e.to_string())?
            .with_file_name(name));
    }
    if !cfg!(all(target_os = "linux", feature = "ros2")) {
        return Err("ROS 2 transport unavailable: build HARD with --features ros2".into());
    }
    std::env::current_exe().map_err(|e| e.to_string())
}

// SAFETY: the caller must authorize native execution before loading external code.
pub unsafe fn open(device: &Device, path: &std::path::Path) -> Result<libloading::Library, String> {
    if matches!(device.source(), hard::Source::Ros { .. }) {
        #[cfg(all(target_os = "linux", feature = "ros2"))]
        return Ok(libloading::os::unix::Library::this().into());
        #[cfg(not(all(target_os = "linux", feature = "ros2")))]
        return Err("ROS 2 transport unavailable".into());
    }
    unsafe { libloading::Library::new(path) }.map_err(|e| e.to_string())
}
