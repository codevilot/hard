//! Supervise a single provider invocation. The child owns every native pointer.
use std::{
    env,
    ffi::OsString,
    io::Read,
    process::{Command, Stdio},
    sync::mpsc,
    thread,
    time::{Duration, Instant},
};

pub fn run(
    args: &[OsString],
    device: &hard::Device,
    expected: &[String],
    name: &str,
) -> Result<(), String> {
    let mut cmd = Command::new(env::current_exe().map_err(|e| e.to_string())?);
    crate::dds::configure(&mut cmd, device, false)?;
    let mut child = cmd
        .arg("__worker")
        .args(args)
        .stdin(Stdio::null())
        .stdout(Stdio::piped())
        .spawn()
        .map_err(|e| e.to_string())?;
    let stdout = child.stdout.take().unwrap();
    let (tx, rx) = mpsc::channel();
    let deadline = Instant::now() + Duration::from_secs(8);
    thread::spawn(move || {
        let mut bytes = Vec::new();
        let result = stdout
            .take(1_048_577)
            .read_to_end(&mut bytes)
            .map(|_| bytes);
        let _ = tx.send(result);
    });
    let result = loop {
        if Instant::now() >= deadline {
            break Err("native worker timed out; state unknown".to_string());
        }
        match child.try_wait() {
            Ok(Some(status)) if status.success() => break Ok(()),
            Ok(Some(status)) => {
                break Err(format!("native worker failed ({status}); state unknown"));
            }
            Ok(None) => thread::sleep(Duration::from_millis(10)),
            Err(e) => break Err(e.to_string()),
        }
    };
    if let Err(e) = result {
        let _ = child.kill();
        let _ = child.wait();
        return Err(e);
    }
    let data = rx
        .recv_timeout(deadline.saturating_duration_since(Instant::now()))
        .map_err(|_| "native output timeout")?
        .map_err(|e| e.to_string())?;
    if data.len() > 1_048_576 {
        return Err("native output too large".into());
    }
    let sample: serde_json::Value =
        serde_json::from_slice(&data).map_err(|_| "invalid native output")?;
    if sample["device"] != name
        || sample["unit"] != "rad"
        || sample["names"] != serde_json::json!(expected)
        || !sample["positions"]
            .as_array()
            .is_some_and(|p| p.len() == expected.len() && p.iter().all(|x| x.is_number()))
    {
        return Err("invalid native sample".into());
    }
    println!("{sample}");
    Ok(())
}
