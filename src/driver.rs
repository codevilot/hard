//! Explicit external ROS driver request. No automatic retries or shell evaluation.
use hard::Device;
use std::process::Command;

pub fn request(device: &Device, operation: &str) -> Result<(), String> {
    let endpoint = device
        .lifecycle
        .as_ref()
        .and_then(|p| p.driver.get("set_bool"))
        .ok_or("missing external SetBool driver")?;
    if !matches!(operation, "start" | "stop") {
        return Err("expected driver start or stop".into());
    }
    let mut cmd = Command::new("/usr/bin/python3");
    crate::dds::configure(&mut cmd, device, false)?;
    let status = cmd
        .args(["-c", include_str!("driver.py"), endpoint, operation])
        .status()
        .map_err(|e| e.to_string())?;
    if !status.success() {
        return Err(
            "driver request failed or unconfirmed; check external state before retrying".into(),
        );
    }
    Ok(())
}
