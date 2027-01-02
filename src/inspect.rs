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
        Source::Connection { plan } => {
            let file = crate::cpp_runtime::bridge(path, device, plan)?;
            let report = check_bridge(&file, plan)?;
            println!("{report}");
            return Ok(());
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
    let bytes = read_library(&file)?;
    let elf = parse_library(&bytes)?;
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

fn read_library(file: &Path) -> Result<Vec<u8>, String> {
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
    Ok(bytes)
}

fn parse_library(bytes: &[u8]) -> Result<object::File<'_>, String> {
    let elf = object::File::parse(bytes).map_err(|e| e.to_string())?;
    if elf.kind() != object::ObjectKind::Dynamic {
        return Err("expected a shared ELF object".into());
    }
    Ok(elf)
}

fn needed<Elf: object::read::elf::FileHeader>(
    file: &object::read::elf::ElfFile<'_, Elf>,
) -> Result<Vec<String>, String> {
    use object::{elf, read::elf::Dyn};
    let endian = file.endian();
    let tables = file.elf_section_table();
    let (entries, index) = tables
        .dynamic(endian, file.data())
        .map_err(|e| e.to_string())?
        .ok_or("missing ELF dynamic section")?;
    let strings = tables
        .strings(endian, file.data(), index)
        .map_err(|e| e.to_string())?;
    let mut names = Vec::new();
    for entry in entries {
        match entry.tag32(endian) {
            Some(elf::DT_NULL) => break,
            Some(elf::DT_NEEDED) => {
                let name = entry.string(endian, strings).map_err(|e| e.to_string())?;
                if names.len() >= 1024 || name.len() > 4096 {
                    return Err("excessive ELF dependencies".into());
                }
                names.push(
                    std::str::from_utf8(name)
                        .map_err(|e| e.to_string())?
                        .to_owned(),
                );
            }
            Some(elf::DT_FLAGS_1) if entry.d_val(endian).into() & u64::from(elf::DF_1_PIE) != 0 => {
                return Err("expected a library, found PIE executable".into());
            }
            _ => {}
        }
    }
    Ok(names)
}

fn dependencies(file: &object::File<'_>) -> Result<Vec<String>, String> {
    match file {
        object::File::Elf32(f) => needed(f),
        object::File::Elf64(f) => needed(f),
        _ => Err("expected ELF".into()),
    }
}

pub fn generated(path: &Path) -> Result<bool, String> {
    let bytes = read_library(path)?;
    Ok(parse_library(&bytes)?
        .section_by_name(".hard_plan")
        .is_some())
}

pub fn sdk(path: &Path) -> Result<serde_json::Value, String> {
    let bytes = read_library(path)?;
    let file = parse_library(&bytes)?;
    let dependencies = dependencies(&file)?;
    let mut exports = Vec::new();
    let mut budget = 16 * 1024 * 1024usize;
    for sym in file.dynamic_symbols() {
        if sym.is_undefined() || !sym.is_global() || sym.kind() != object::SymbolKind::Text {
            continue;
        }
        let name = sym.name().map_err(|e| e.to_string())?;
        budget = budget
            .checked_sub(name.len() + 32)
            .ok_or("excessive export names")?;
        exports.push(name);
    }
    exports.sort_unstable();
    exports.dedup();
    Ok(
        json!({"architecture":format!("{:?}",file.architecture()),"needed":dependencies,"exports":exports,"executed":false,"signature_verified":false}),
    )
}

pub fn check_bridge(path: &Path, plan: &hard::Connection) -> Result<serde_json::Value, String> {
    use object::ObjectSection;
    let bytes = read_library(path)?;
    let file = parse_library(&bytes)?;
    if !dependencies(&file)?.contains(&plan.library) {
        return Err("expected declared vendor library in bridge DT_NEEDED (check SONAME)".into());
    }
    let data = file
        .section_by_name(".hard_plan")
        .ok_or("missing HARD bridge definition")?
        .data()
        .map_err(|e| e.to_string())?;
    if data.strip_suffix(&[0]) != Some(serde_json::to_vec(plan).unwrap().as_slice()) {
        return Err("bridge definition changed, rebuild with hard build-cpp".into());
    }
    let mut required = vec![
        "hard_cpp_open_v1",
        "hard_cpp_status_v1",
        "hard_cpp_close_v1",
    ];
    let names = required.clone();
    for sym in file.dynamic_symbols() {
        if !sym.is_undefined()
            && sym.is_global()
            && sym.kind() == object::SymbolKind::Text
            && let Ok(name) = sym.name()
        {
            required.retain(|s| *s != name);
        }
    }
    if !required.is_empty() {
        return Err(format!("missing bridge exports {required:?}"));
    }
    Ok(
        json!({"library":plan.library,"required":names,"missing":[],"executed":false,"signature_verified":false,"architecture":format!("{:?}",file.architecture())}),
    )
}
