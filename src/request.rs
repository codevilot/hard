//! Planning is offline. Only an explicit execution request can start ROS.
use hard::Device;
use serde_json::json;
use std::{ffi::OsString, process::Command};

pub fn run(device: &Device, args: &[OsString]) -> Result<(), String> {
    let spec = device
        .control
        .as_ref()
        .ok_or("missing control ros2 block")?;
    let args = args
        .iter()
        .map(|v| v.to_str().ok_or("expected UTF-8 arguments"))
        .collect::<Result<Vec<_>, _>>()?;
    let execute = args.ends_with(&["--execute"]);
    let args = if execute {
        &args[..args.len() - 1]
    } else {
        &args[..]
    };
    let (args, instance) = match args {
        [op @ .., "--instance", id]
            if !id.is_empty()
                && id.len() <= 128
                && id
                    .bytes()
                    .all(|c| c.is_ascii_alphanumeric() || b"_-.".contains(&c)) =>
        {
            (op, Some(*id))
        }
        _ => (args, None),
    };
    if execute && !spec.identity.is_empty() && instance.is_none() {
        return Err("expected --instance DEVICE_ID before --execute".into());
    }
    let routed;
    let args = if let [op, joint, target] = args
        && op.contains('.')
    {
        let Some(hard::CapabilityCommand::Ros2 { joints }) = device.capability_command(op) else {
            return Err("unknown ROS capability command".into());
        };
        if !joints.iter().any(|j| j == joint) {
            return Err("joint outside capability".into());
        }
        routed = ["move", *joint, *target];
        &routed[..]
    } else {
        args
    };
    let mut request = match args {
        [op @ ("start" | "stop")] => {
            json!({"operation":op,"endpoint":spec.service,"effect":if *op=="start"{&spec.start_effect}else{&spec.stop_effect}})
        }
        ["move", joint, target] => {
            let action = spec
                .route(device.joints(), joint)
                .ok_or("joint outside configured action routes")?;
            let target = target
                .parse::<f64>()
                .ok()
                .filter(|t| t.is_finite())
                .ok_or("expected a finite target in radians")?;
            json!({"operation":"move","endpoint":action,"joint":joint,"target_rad":target,
            "duration_ms":spec.duration_ms,"max_step_rad":spec.max_step,"tolerance_rad":spec.tolerance})
        }
        _ => {
            return Err(
                "expected start, stop or move JOINT TARGET_RAD followed by optional --execute"
                    .into(),
            );
        }
    };
    request["identity"] = json!(spec.identity);
    request["scope"] = json!(spec.scope);
    request["instance"] = json!(instance);
    request["device"] = json!(device.name());
    request["supervisor"] = json!(&spec.supervisor);
    if !execute {
        request["executed"] = json!(false);
        println!("{request}");
        return Ok(());
    }
    let mut cmd = Command::new("/usr/bin/python3");
    crate::dds::configure(&mut cmd, device, false)?;
    cmd.arg("-c")
        .arg(include_str!("request.py"))
        .arg(json!(device).to_string())
        .arg(request.to_string());
    #[cfg(unix)]
    {
        use std::os::unix::process::CommandExt;
        Err(cmd.exec().to_string())
    }
    #[cfg(not(unix))]
    Err("live ROS requests require Unix".into())
}
