//! Offline generation only. No compiler invocation or SDK loading.
use hard::Device;
pub fn generate(device: &Device) -> Result<String, String> {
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
