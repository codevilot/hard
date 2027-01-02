//! Offline generation only. No compiler invocation or SDK loading.
use hard::Device;
pub fn generate(device: &Device) -> Result<String, String> {
    if let hard::Source::Connection { plan } = device.source() {
        return Ok(connection_source(plan));
    }
    let l = device
        .interface
        .as_ref()
        .and_then(|i| i.library.as_ref())
        .filter(|l| !l.cpp.is_empty())
        .ok_or("missing cpp declaration")?;
    let mut source = include_str!("adapter.cpp.in").to_owned();
    for (role, value) in &l.cpp {
        source = source.replace(&format!("@cpp_{role}@"), value);
    }
    for (role, words) in &l.bindings {
        source = source.replace(&format!("@{role}@"), &words[0]);
    }
    if source.contains('@') {
        return Err("incomplete adapter".into());
    }
    Ok(source)
}

pub fn connection_source(plan: &hard::Connection) -> String {
    let cpp = &plan.cpp;
    let create = match cpp.get("factory") {
        Some(factory) => format!("Target::{factory}(std::string(address))"),
        None => "std::make_unique<Target>(std::string(address))".to_string(),
    };
    let mut source = include_str!("connection.cpp.in")
        .replace(
            "@include@",
            &cpp.get("include")
                .map(|h| format!("#include \"{h}\""))
                .unwrap_or_default(),
        )
        .replace("@create@", &create)
        .replace(
            "@owner@",
            if cpp["ownership"] == "shared" {
                "shared_ptr"
            } else {
                "unique_ptr"
            },
        )
        .replace(
            "@after_attempt@",
            if cpp["cleanup"] == "after_attempt" {
                "true"
            } else {
                "false"
            },
        )
        .replace("@plan@", &serde_json::to_string(plan).unwrap());
    for (key, value) in cpp {
        source = source.replace(&format!("@{key}@"), value);
    }
    source
}
