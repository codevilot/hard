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

// One isolated provider per worker process. The reader requests a stop and the worker clears it after dispatch.
// Cancellation never calls the SDK from a second thread.
use std::sync::atomic::{AtomicBool, Ordering};
static INTERRUPT: AtomicBool = AtomicBool::new(false);
pub extern "C" fn interrupt_requested() -> i32 {
    i32::from(INTERRUPT.load(Ordering::SeqCst))
}

fn lines(
    input: impl io::Read + Send + 'static,
    limit: usize,
    cooperative: bool,
) -> mpsc::Receiver<String> {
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
            {
                if cooperative {
                    INTERRUPT.store(true, Ordering::SeqCst);
                }
                break;
            }
            if cooperative && line.trim() == "interrupt" {
                INTERRUPT.store(true, Ordering::SeqCst);
                continue;
            }
            if tx.send(line).is_err() {
                break;
            }
        }
    });
    rx
}

pub fn run(device: &Device, args: &[OsString]) -> Result<(), String> {
    let mut cmd = Command::new(std::env::current_exe().map_err(|e| e.to_string())?);
    crate::dds::configure(&mut cmd, device, false)?;
    let mut child = cmd
        .arg("__session")
        .args(&args[1..])
        .stdout(Stdio::piped())
        .spawn()
        .map_err(|e| e.to_string())?;
    let rx = lines(child.stdout.take().unwrap(), 32768, false);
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

pub fn backend(device: &Device, path: &Path, execute: bool, power: bool) -> Result<(), String> {
    let library = match device.source() {
        Source::Ros { .. } => None,
        Source::Native { library } | Source::Channel { library, .. } => Some(library.as_str()),
        _ => return Err("unsupported session source".into()),
    };
    if device.trajectory().is_some() && device.controller_joints.is_empty() {
        return Err(
            "declare controller joints for a partial controller before starting a session".into(),
        );
    }
    let target = crate::ros::provider_path(path, library)?;
    if target.is_symlink() || !target.is_file() {
        return Err("expected regular backend file".into());
    }
    type Abi = unsafe extern "C" fn() -> u32;
    // SAFETY: --allow-native trusts the ABI. All borrowed buffers live through each call.
    let lib = unsafe { crate::ros::open(device, &target) }?;
    unsafe {
        if !matches!(device.source(), Source::Channel { .. })
            && lib.get::<Abi>(b"hard_abi").map_err(|e| e.to_string())?() != 1
        {
            return Err("unsupported ABI".into());
        }
        if let Source::Ros { topic } = device.source() {
            crate::ros::configure(&lib, device, topic)?
        }
    }
    let shutdown = if matches!(device.source(), Source::Ros { .. }) {
        // SAFETY: the built-in transport owns all session resources on this thread.
        Some(
            unsafe { lib.get::<unsafe extern "C" fn() -> i32>(b"hard_ros_shutdown_v1") }
                .map_err(|e| e.to_string())?,
        )
    } else {
        None
    };
    let hooks = crate::guard::Hooks::load(&lib, device)?;
    if power && hooks.is_none() {
        return Err("power requires a complete native hook set".into());
    }
    let poll_ms = device
        .lifecycle
        .as_ref()
        .and_then(|p| p.poll_ms)
        .unwrap_or(10);
    let mut linked = false;
    let guard = crate::guard::Guard::load(&lib, device, hooks.as_ref())?;

    // This symbol belongs only to the integrated ROS backend. A missing
    // implementation must fail before any commands can be accepted.
    let approval = if device.faults.iter().any(|r| r.needs_approval()) {
        // SAFETY: ROS providers are built in, and lib outlives this session.
        Some(
            unsafe { lib.get::<unsafe extern "C" fn(u64) -> i32>(b"hard_ros_reset_v1") }
                .map_err(|e| e.to_string())?,
        )
    } else {
        None
    };
    let mut requires_approval = false;
    let mut ticket = None;
    let mut generation = 0u64;
    let mut locked = false;
    let mut latched = Vec::new();
    let mut last_faults = Vec::new();
    let valid = |pos: f64| {
        pos.is_finite()
            && device
                .motion()
                .is_none_or(|m| (m.lower..=m.upper).contains(&pos))
    };
    let input = lines(
        io::stdin(),
        4096,
        device
            .server
            .as_ref()
            .is_some_and(|s| s.endpoints.contains_key("move")),
    );
    let mut state = "DISCONNECTED";
    let mut failure = None;
    let mut heartbeat = Instant::now();
    loop {
        let line = match input.recv_timeout(Duration::from_millis(poll_ms.into())) {
            Ok(line) => Some(line),
            Err(mpsc::RecvTimeoutError::Timeout) => None,
            Err(_) => Some("disconnect".into()),
        };
        let mut event = line.as_deref().unwrap_or("").trim();
        if line.is_some() && event.is_empty() {
            event = "invalid";
        }
        // "start" never enables power. It waits only for existing readiness.
        let starting = event == "start" && device.start_ready && state == "DISCONNECTED";
        let started = Instant::now();
        if starting {
            event = "connect";
        }
        let mut calls = Vec::new();
        let mut invoke = |op| {
            let (ok, details) = hooks.as_ref().unwrap().invoke(op);
            calls.push(details);
            ok
        };
        let mut spontaneous = false;
        let previously_faulted = state == "FAULT";
        if hooks.is_some() && state == "DISCONNECTED" && event == "connect" && !linked {
            linked = invoke("connect");
            let late = matches!(device.source(), Source::Channel { .. })
                && started.elapsed() > Duration::from_millis(device.startup_ms.unwrap().into());
            if !linked || late {
                failure = Some(("CONNECT_UNCONFIRMED", -1));
                locked = true;
                state = "FAULT";
            }
        }
        let (mut code, mut id, mut pos, mut faults) =
            if (state == "DISCONNECTED" && event != "connect") || (hooks.is_some() && !linked) {
                (13, -1, f64::NAN, vec![])
            } else {
                guard.poll()
            };
        if starting && state != "FAULT" {
            let budget = Duration::from_millis(device.startup_ms.unwrap_or(0).into());
            while code != 0
                && code != 10
                && can_connect(code)
                && faults.is_empty()
                && started.elapsed() < budget
            {
                thread::sleep(
                    Duration::from_millis(poll_ms.into())
                        .min(budget.saturating_sub(started.elapsed())),
                );
                (code, id, pos, faults) = guard.poll();
            }
            if started.elapsed() >= budget && code == 0 {
                code = 2;
            }
        }
        let mut outcome = None;
        if code == 0 && !valid(pos) {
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

        let approved = match (ticket, approval.as_ref()) {
            // SAFETY: single worker thread, scalar argument, no borrowed buffers.
            (Some(id), Some(check)) if code == 0 && !locked => unsafe { check(id) == 1 },
            _ => false,
        };
        let expanded;
        let mut args: Vec<_> = event.split_ascii_whitespace().collect();
        if let Some(op) = args.first()
            && let Some(hard::CapabilityCommand::Session {
                joint,
                target,
                duration_ms,
            }) = device.capability_command(op)
        {
            expanded = match (args.as_slice(), target, duration_ms) {
                ([_], Some(v), Some(ms)) => format!("move {joint} {v} {ms}"),
                ([_, value, ms], None, None) => format!("move {joint} {value} {ms}"),
                _ => "invalid".into(),
            };
            args = expanded.split_ascii_whitespace().collect();
        }
        match args.as_slice() {
            ["disconnect"] => {
                if linked
                    && (execute || power)
                    && state == "FAULT"
                    && !previously_faulted
                    && !invoke("cancel")
                {
                    locked = true;
                    outcome = Some("STOP_UNCONFIRMED");
                }
                let disconnected = !linked || invoke("disconnect");
                // SAFETY: no more polls or commands follow a disconnect.
                if shutdown
                    .as_ref()
                    .is_some_and(|close| unsafe { close() != 0 })
                    || !disconnected
                {
                    locked = true;
                    failure = Some(("DISCONNECT_UNCONFIRMED", -1));
                }
                state = "DISCONNECTED";
            }
            ["cancel"] if linked && (execute || power) => {
                if !invoke("cancel") {
                    locked = true;
                    failure = Some(("STOP_UNCONFIRMED", id));
                    state = "FAULT";
                } else if state == "READY" {
                    state = "CONNECTED";
                }
            }
            ["power-on"] | ["power-off"] if hooks.is_some() && !power => {
                error = Some("POWER_DISABLED")
            }
            ["power-on"] if linked && state == "CONNECTED" => {
                if code != 10 || !faults.iter().all(|f| f.signal == 10) {
                    error = Some("EXPECTED_CONFIRMED_OFF");
                } else {
                    let ok = invoke("power_on");
                    (code, id, pos, faults) = guard.poll();
                    if ok && code == 0 && valid(pos) {
                        state = "READY";
                    } else {
                        locked = true;
                        state = "FAULT";
                        failure = Some(("POWER_ON_UNCONFIRMED", id));
                    }
                }
            }
            ["power-off"] if linked && matches!(state, "READY" | "CONNECTED") => {
                if code != 0 {
                    error = Some("EXPECTED_READY_FEEDBACK");
                } else {
                    let ok = invoke("power_off");
                    (code, id, pos, faults) = guard.poll();
                    if ok && code == 10 && faults.iter().all(|f| f.signal == 10) {
                        state = "CONNECTED";
                    } else {
                        locked = true;
                        state = "FAULT";
                        failure = Some(("POWER_OFF_UNCONFIRMED", id));
                    }
                }
            }
            ["status"] | [] => {}
            ["fault"] if spontaneous => {}
            ["reset"] if state == "FAULT" && (locked || code != 0 || !previously_faulted) => {
                error = Some(if locked {
                    "MANUAL_RECONCILIATION_REQUIRED"
                } else {
                    "FAULT_STILL_ACTIVE"
                });
            }
            ["reset"] if state == "FAULT" && requires_approval && !approved => {
                error = Some("OPERATOR_APPROVAL_REQUIRED");
            }
            ["reset"] if state == "FAULT" && linked => {
                latched.clear();
                failure = None;
                state = "CONNECTED";
            }
            ["reset"] if state == "FAULT" => {
                latched.clear();
                failure = None;
                state = "DISCONNECTED";
            }
            ["connect"] if state == "DISCONNECTED" => {
                if starting && code == 0 && (hooks.is_none() || linked) {
                    state = "READY"
                } else if can_connect(code) && (hooks.is_none() || linked) {
                    if starting {
                        error = Some(reason(code));
                    }
                    state = "CONNECTED"
                } else if linked {
                    failure = Some((reason(code), id));
                    state = "FAULT";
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
                if state == "READY"
                    && execute
                    && device.motion().is_some_and(|m| *name == m.joint) =>
            {
                if device.trajectory().is_some() && *duration != "2000" {
                    error = Some("LIMIT_VIOLATION")
                } else if let (Ok(target), Ok(ms)) = (value.parse::<f64>(), duration.parse::<u32>())
                    && device
                        .motion()
                        .is_some_and(|m| m.validate(pos, target, ms).is_ok())
                {
                    let result = guard.send(pos, target, ms);
                    INTERRUPT.store(false, Ordering::SeqCst);
                    (code, id, pos, faults) = guard.poll();
                    let measured = pos;
                    // A cancellation acknowledgement with broken telemetry cannot prove a stop.
                    let result = if result == 32 && (code != 0 || !valid(measured)) {
                        33
                    } else {
                        result
                    };
                    {
                        outcome = Some(match result {
                            0 => "COMPLETED",
                            30..=34 => reason(result),
                            _ => "MOTION_UNCONFIRMED",
                        });
                        locked = !matches!(result, 0 | 30 | 32 | 34)
                            || (result == 0
                                && (code != 0
                                    || !valid(measured)
                                    || !measured.is_finite()
                                    || (measured - target).abs() > 0.0001));
                    }
                    if code != 0
                        || !valid(measured)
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
        // Escalate even if a second fault arrives while a recoverable one is latched.
        if state == "FAULT"
            && device.lifecycle.as_ref().is_some_and(|p| {
                p.flow.reconcile.contains(&code)
                    || faults.iter().any(|f| p.flow.reconcile.contains(&f.signal))
            })
        {
            locked = true;
        }
        if state == "FAULT" && !previously_faulted {
            if linked && (execute || power) && !calls.iter().any(|v| v["operation"] == "cancel") {
                let (ok, detail) = hooks.as_ref().unwrap().invoke("cancel");
                calls.push(detail);
                if !ok {
                    locked = true;
                    outcome = Some("STOP_UNCONFIRMED");
                }
            }
            latched = faults.clone();
        }
        if state == "FAULT" && event.is_empty() && faults != last_faults {
            event = "diagnostics"
        }
        if state == "FAULT" {
            requires_approval |= device.faults.iter().any(|rule| {
                rule.needs_approval()
                    && (code == rule.signal || faults.iter().any(|f| f.signal == rule.signal))
            });
            if code != 0 || locked {
                ticket = None
            } else if requires_approval && ticket.is_none() {
                generation = generation
                    .checked_add(1)
                    .ok_or("reset generation exhausted")?;
                ticket = Some(generation);
                // SAFETY: this registers a new request. Earlier attestations are discarded.
                if let Some(check) = &approval {
                    unsafe {
                        check(generation);
                    }
                }
            }
        } else {
            ticket = None;
            requires_approval = false;
        }
        last_faults = faults.clone();
        if !event.is_empty() {
            let (err, component) = failure.map_or((error, id), |(r, i)| (Some(r), i));
            let verb = match event.split_ascii_whitespace().next() {
                _ if starting => "start",
                Some(v) if device.capability_command(v).is_some() => v,
                Some("disconnect") if event != "disconnect" => "invalid",
                Some(v) if v.len() <= 32 => v,
                _ => "invalid",
            };
            let detail = |f: &crate::guard::Fault| {
                let mut value = f.json();
                if let Some(rule) = device.faults.iter().find(|r| r.signal == f.signal) {
                    value["policy"] = json!(rule);
                }
                if let Some(label) = device
                    .lifecycle
                    .as_ref()
                    .and_then(|p| p.errors.get(&f.signal))
                {
                    value["label"] = json!(label);
                }
                value
            };
            println!(
                "{}",
                json!({"device":device.name(),"event":verb,"state":state,
                "hooks":calls,"signal_id":code,"label":device.lifecycle.as_ref().and_then(|p|p.errors.get(&code)),
                "error":err,"request_error":error,"motion":outcome,"reconciliation_required":locked,
                "faults":faults.iter().map(detail).collect::<Vec<_>>(),
                "latched_faults":latched.iter().map(detail).collect::<Vec<_>>(),
                "component":(component>=0).then_some(component),
                "reset_ticket":ticket,"operator_approval_required":requires_approval,
                "reset_approved":ticket.is_some() && approved,
                "signal":reason(code),"position":(code==0 && pos.is_finite()).then_some(pos)})
            );
            if event == "disconnect" {
                if failure.is_some_and(|(name, _)| name == "DISCONNECT_UNCONFIRMED") {
                    return Err("disconnect unconfirmed".into());
                }
                return Ok(());
            }
        } else if heartbeat.elapsed() > Duration::from_millis(500) {
            println!(".");
            heartbeat = Instant::now();
        }
        io::stdout().flush().map_err(|e| e.to_string())?;
    }
}
