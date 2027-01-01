//! Static inspection never dlopens the candidate or runs its constructors.
use hard::{Device, Source};
use object::{Object, ObjectSymbol};
use serde_json::json;
use std::{fs, io::Read, path::Path};

pub fn inspect(device: &Device, path: &Path) -> Result<(), String> {
    let mut required = vec![];
    let library = match device.source() {
        Source::Tcp { .. } | Source::Udp { .. } => {
            return Err("network sources have no native library".into());
        }
        Source::Scan { .. } => {
            return Err("LaserScan uses a ROS subscription without a native library".into());
        }
        Source::Stdin => return Err("no library for stdin source".into()),
        Source::Channel {
            library, symbol, ..
        }
        | Source::FloatBuffer { library, symbol }
        | Source::Buffer {
            library, symbol, ..
        } => {
            required.push(symbol.as_str());
            Some(library.as_str())
        }
        Source::Native { library } => Some(library.as_str()),
        Source::Ros { .. } => {
            required.push("hard_ros_configure_v3");
            if device.faults.iter().any(|f| f.needs_approval()) {
                required.push("hard_ros_reset_v1");
            }
            None
        }
    };
    if !matches!(
        device.source(),
        Source::Channel { .. } | Source::Buffer { .. } | Source::FloatBuffer { .. }
    ) {
        required.extend(["hard_abi", "hard_read_v1"]);
        if device.startup_ms.is_some() {
            required.extend(["hard_setup_v2", "hard_poll_v2"]);
            if device.motion().is_some() {
                required.push(
                    if device
                        .server
                        .as_ref()
                        .is_some_and(|s| s.endpoints.contains_key("move"))
                    {
                        "hard_move_v3"
                    } else {
                        "hard_move_v2"
                    },
                );
            }
        } else if device.motion().is_some() {
            required.push("hard_move_v1")
        }
    }
    if let Some(plan) = &device.lifecycle {
        if let Some(fb) = &plan.feedback {
            required.push(fb.symbol.as_str());
        }
        required.extend(plan.hooks.values().map(String::as_str));
    }
    let file = crate::ros::provider_path(path, library)?;
    if file.is_symlink() || !file.is_file() {
        return Err("missing or symlinked library".into());
    }
    const LIMIT: u64 = 256 * 1024 * 1024;
    let mut bytes = Vec::new();
    fs::File::open(file)
        .map_err(|e| e.to_string())?
        .take(LIMIT + 1)
        .read_to_end(&mut bytes)
        .map_err(|e| e.to_string())?;
    if bytes.len() as u64 > LIMIT {
        return Err("library exceeds 256 MiB".into());
    }
    let elf = object::File::parse(bytes.as_slice()).map_err(|e| e.to_string())?;
    if elf.kind() != object::ObjectKind::Dynamic {
        return Err("expected a shared ELF object".into());
    }
    let mut missing = required.clone();
    for sym in elf.dynamic_symbols() {
        if !sym.is_undefined()
            && sym.is_global()
            && sym.kind() == object::SymbolKind::Text
            && let Ok(name) = sym.name()
        {
            missing.retain(|key| *key != name)
        }
    }
    println!(
        "{}",
        json!({"device":device.name(),"library":library.unwrap_or("builtin:ros2"),"architecture":format!("{:?}",elf.architecture()),
        "server":device.server,"lifecycle":device.lifecycle,"required":required,"missing":missing,"executed":false,"signature_verified":false,
        "manual_checks":["C ABI and return convention","units and joint order","dependencies and side effects"]})
    );
    if missing.is_empty() {
        Ok(())
    } else {
        Err("missing dynamic function exports".into())
    }
}
