//! Persistent, supervised session. Only the child owns the backend.
use hard::{Device, Source};
use serde_json::json;
use std::{
    ffi::OsString,
    io::{self, BufRead, Write},
    path::Path,
    process::{Command, Stdio},
    sync::mpsc,
    thread,
    time::{Duration, Instant},
};

fn lines(input: impl io::Read + Send + 'static, limit: usize) -> mpsc::Receiver<String> {
    let (tx, rx) = mpsc::sync_channel(1);
    thread::spawn(move || {
        let mut reader = io::BufReader::new(input);
        loop {
            let mut line = String::new();
            use io::Read;
            if reader
                .by_ref()
                .take((limit + 1) as u64)
                .read_line(&mut line)
                .is_err()
                || line.len() > limit
                || !line.ends_with('\n')
                || tx.send(line).is_err()
            {
                break;
            }
        }
    });
    rx
}

pub fn run(device: &Device, args: &[OsString]) -> Result<(), String> {
    let mut child = Command::new(std::env::current_exe().map_err(|e| e.to_string())?)
        .arg("__session")
        .args(&args[1..])
        .stdout(Stdio::piped())
        .spawn()
        .map_err(|e| e.to_string())?;
    let rx = lines(child.stdout.take().unwrap(), 32768);
    let result = loop {
        match rx.recv_timeout(Duration::from_secs(8)) {
            Ok(line) if line.trim() == "." => continue,
            Ok(line) => {
                let Ok(frame) = serde_json::from_str::<serde_json::Value>(&line) else {
                    break Err("invalid backend output");
                };
                if frame["device"] != device.name() || !frame["state"].is_string() {
                    break Err("invalid session frame");
                }
                if writeln!(io::stdout().lock(), "{frame}").is_err() {
                    break Err("output closed");
                }
                if frame["event"] == "disconnect"
                    && frame["state"] == "DISCONNECTED"
                    && frame["error"] != "INVALID_TRANSITION"
                {
                    break Ok(());
                }
            }
            Err(_) => break Err("session lost or timed out, device state unknown"),
        }
    };
    // A blocked native destructor must not stall the supervisor either.
    let until = Instant::now() + Duration::from_millis(500);
    while Instant::now() < until {
        if let Ok(Some(status)) = child.try_wait() {
            if !status.success() {
                return Err("session worker failed, device state unknown".into());
            }
            return result.map_err(String::from);
        }
        thread::sleep(Duration::from_millis(10));
    }
    let _ = child.kill();
    let _ = child.wait();
    Err("session shutdown unconfirmed".into())
}

pub(crate) fn can_connect(code: i32) -> bool {
    matches!(code,0..=2 | 8 | 10..=13)
}

pub(crate) fn reason(code: i32) -> &'static str {
    match code {
        0 => "OK",
        1 => "TORQUE_UNCONFIRMED",
        2 => "CONTROLLER_NOT_READY",
        3 => "STALE_STATE",
        4 => "COMMUNICATION_LOST",
        5 => "HARDWARE_FAULT",
        6 => "INVALID_STATE",
        7 => "CONTROL_CONFLICT",
        8 => "BUSY",
        9 => "EMERGENCY_STOP",
        10 => "POWER_OFF",
        11 => "SERVO_OFF",
        12 => "CONTROL_NOT_OWNED",
        13 => "NOT_READY",
        14 => "MOTION_UNCONFIRMED",
        15 => "RELEASE_UNCONFIRMED",
        20 => "MOTOR_OVERHEATED",
        21 => "MOTOR_OVERLOADED",
        22 => "MOTOR_MULTITURN_BATTERY_FAULT",
        23 => "MOTOR_MULTITURN_POSITION_LOST",
        24 => "MOTOR_POSITION_FOLLOWING_ERROR",
        25 => "MOTOR_POSITION_OR_SPEED_LIMIT_EXCEEDED",
        26 => "MOTOR_PORT_IN_USE",
        27 => "MOTOR_STATUS_PACKET_INVALID",
        28 => "DEFAULT_GRIPPER_NOT_DETECTED",
        29 => "UNCLASSIFIED_DEVICE_ERROR",
        30 => "GOAL_REJECTED",
        31 => "ACK_UNCONFIRMED",
        32 => "CANCELED_STATIONARY",
        33 => "STOP_UNCONFIRMED",
        34 => "PREFLIGHT_FAILED",
        _ => "BACKEND_ERROR",
    }
}

pub fn backend(device: &Device, path: &Path, execute: bool) -> Result<(), String> {
    let library = match device.source() {
        Source::Ros { .. } => None,
        Source::Native { library } => Some(library.as_str()),
        _ => return Err("unsupported session source".into()),
    };
    let target = crate::ros::provider_path(path, library)?;
    if target.is_symlink() || !target.is_file() {
        return Err("expected regular backend file".into());
    }
    type Abi = unsafe extern "C" fn() -> u32;
    // SAFETY: --allow-native trusts the ABI. All borrowed buffers live through each call.
    let lib = unsafe { crate::ros::open(device, &target) }?;
    unsafe {
        if lib.get::<Abi>(b"hard_abi").map_err(|e| e.to_string())?() != 1 {
            return Err("unsupported ABI".into());
        }
        if let Source::Ros { topic } = device.source() {
            crate::ros::configure(&lib, device, topic)?
        }
    }
    let guard = crate::guard::Guard::load(&lib, device)?;

    let mut locked = false;
    let mut latched = Vec::new();
    let mut last_faults = Vec::new();
    let rule = device.motion().unwrap();
    let input = lines(io::stdin(), 4096);
    let mut state = "DISCONNECTED";
    let mut failure = None;
    let mut heartbeat = Instant::now();
    loop {
        let line = match input.recv_timeout(Duration::from_millis(10)) {
            Ok(line) => Some(line),
            Err(mpsc::RecvTimeoutError::Timeout) => None,
            Err(_) => Some("disconnect".into()),
        };
        let mut event = line.as_deref().unwrap_or("").trim();
        if line.is_some() && event.is_empty() {
            event = "invalid";
        }
        let mut spontaneous = false;
        let previously_faulted = state == "FAULT";
        let (mut code, mut id, mut pos, mut faults) =
            if state == "DISCONNECTED" && event != "connect" {
                (13, -1, f64::NAN, vec![])
            } else {
                guard.poll()
            };
        let mut outcome = None;
        if code == 0 && !(rule.lower..=rule.upper).contains(&pos) {
            code = 6
        }
        let mut error = None;
        if (state == "READY" && code != 0) || (state == "CONNECTED" && !can_connect(code)) {
            failure = Some((reason(code), id));
            state = "FAULT";
            if event.is_empty() {
                spontaneous = true;
                event = "fault"
            }
        }

        let args: Vec<_> = event.split_ascii_whitespace().collect();
        match args.as_slice() {
            ["disconnect"] => state = "DISCONNECTED",
            ["status"] | [] => {}
            ["fault"] if spontaneous => {}
            ["reset"] if state == "FAULT" && (locked || code != 0 || !previously_faulted) => {
                error = Some(if locked {
                    "MANUAL_RECONCILIATION_REQUIRED"
                } else {
                    "FAULT_STILL_ACTIVE"
                });
            }
            ["reset"] if state == "FAULT" => {
                latched.clear();
                failure = None;
                state = "DISCONNECTED";
            }
            ["connect"] if state == "DISCONNECTED" => {
                if can_connect(code) {
                    state = "CONNECTED"
                } else {
                    error = Some(reason(code))
                }
            }
            ["power-on"] | ["arm"] if state == "CONNECTED" => {
                if code == 0 {
                    state = "READY"
                } else {
                    error = Some(reason(code))
                }
            }
            ["power-off"] | ["disarm"] if state == "READY" => state = "CONNECTED",
            ["move", name, value, duration]
                if state == "READY" && execute && *name == rule.joint =>
            {
                if device.trajectory().is_some() && *duration != "2000" {
                    error = Some("LIMIT_VIOLATION")
                } else if let (Ok(target), Ok(ms)) = (value.parse::<f64>(), duration.parse::<u32>())
                    && rule.validate(pos, target, ms).is_ok()
                {
                    let result = guard.send(pos, target, ms);
                    (code, id, pos, faults) = guard.poll();
                    let measured = pos;
                    {
                        outcome = Some(match result {
                            0 => "COMPLETED",
                            30..=34 => reason(result),
                            _ => "MOTION_UNCONFIRMED",
                        });
                        locked = !matches!(result, 0 | 30 | 32 | 34)
                            || (result == 0
                                && (code != 0
                                    || !(rule.lower..=rule.upper).contains(&measured)
                                    || !measured.is_finite()
                                    || (measured - target).abs() > 0.0001));
                    }
                    if code != 0
                        || !(rule.lower..=rule.upper).contains(&measured)
                        || result != 0
                        || !((measured - target).abs() <= 0.0001 && measured.is_finite())
                    {
                        if result == 0 {
                            outcome = Some("MOTION_UNCONFIRMED");
                        }
                        let cause = if code != 0 {
                            code
                        } else if (30..=34).contains(&result) {
                            result
                        } else {
                            14
                        };
                        failure = Some((reason(cause), id));
                        state = "FAULT";
                    }
                } else {
                    error = Some("LIMIT_VIOLATION")
                }
            }
            ["move", ..] if !execute => error = Some("EXECUTION_DISABLED"),
            _ => error = Some("INVALID_TRANSITION"),
        }
        if state == "FAULT" && !previously_faulted {
            latched = faults.clone();
        }
        if state == "FAULT" && event.is_empty() && faults != last_faults {
            event = "diagnostics"
        }
        last_faults = faults.clone();
        if !event.is_empty() {
            let (err, component) = failure.map_or((error, id), |(r, i)| (Some(r), i));
            let verb = match event.split_ascii_whitespace().next() {
                Some("disconnect") if event != "disconnect" => "invalid",
                Some(v) if v.len() <= 32 => v,
                _ => "invalid",
            };
            println!(
                "{}",
                json!({"device":device.name(),"event":verb,"state":state,
                "error":err,"request_error":error,"motion":outcome,"reconciliation_required":locked,
                "faults":faults.iter().map(|x|x.json()).collect::<Vec<_>>(),
                "latched_faults":latched.iter().map(|x|x.json()).collect::<Vec<_>>(),
                "component":(component>=0).then_some(component),
                "signal":reason(code),"position":(code==0 && pos.is_finite()).then_some(pos)})
            );
            if event == "disconnect" {
                return Ok(());
            }
        } else if heartbeat.elapsed() > Duration::from_millis(500) {
            println!(".");
            heartbeat = Instant::now();
        }
        io::stdout().flush().map_err(|e| e.to_string())?;
    }
}
