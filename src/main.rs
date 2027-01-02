mod camera;
mod cpp;
mod cpp_runtime;
mod dds;
mod draft;
mod driver;
mod guard;
mod inspect;
#[cfg(feature = "urdf")]
mod model;
#[cfg(feature = "network")]
mod network;
mod profile;
mod request;
mod ros;
mod session;
mod trajectory_plan;
mod worker;
use hard::{Device, Source};
use serde_json::json;
use std::{
    env,
    ffi::CString,
    fs,
    io::{self, Read},
    path::Path,
    process::ExitCode,
};

const HELP: &str = "HARD — Hardware Abstraction Runtime Definition

Usage:
  hard test FILE --simulate
  hard policy FILE
  hard authority FILE --robot ID --address IP --session NAME
  hard serve FILE --allow-native [--allow-power] [--execute]
  hard bridge-cpp FILE
  hard build-cpp FILE [-I DIR ...]
  hard connect FILE --address ADDRESS --allow-native --execute
  hard serve FILE --simulate
  hard serve FILE --allow-ros
  hard serve FILE --allow-driver
  hard control FILE start|stop [--instance ID] [--execute]
  hard control FILE move JOINT TARGET_RAD [--instance ID] [--execute]
  hard driver FILE start|stop --execute
  hard capabilities FILE
  hard camera-plan FILE --profile NAME
  hard expand FILE [--profile NAME]
  hard compile FILE [--profile NAME] [--urdf MODEL]  (build with --features urdf)
  hard inspect-sdk LIBRARY.so
  hard schema
  hard generate EVIDENCE.json
  hard simulate FILE FIXTURES.jsonl
  hard diff OLD NEW
  hard check FILE
  hard inspect FILE
  hard session FILE --allow-native [--execute] [--allow-power]
  hard plan FILE GROUP < trajectory.json (offline only)
  hard observe FILE [--capability NAME] [--allow-native | --allow-network]
  hard serve FILE --allow-native --allow-network  (loopback socket)
  hard observe FILE --allow-network
  hard observe FILE --allow-native
  hard move FILE JOINT TARGET_RAD DURATION_MS --allow-native --execute
  hard --version

check parses only. observe reads one JSON frame from stdin or loads a trusted
native library with explicit consent. Native code runs with your privileges.";

fn bounded(reader: impl Read, limit: u64) -> Result<String, String> {
    let mut text = String::new();
    reader
        .take(limit + 1)
        .read_to_string(&mut text)
        .map_err(|e| e.to_string())?;
    if text.len() as u64 > limit {
        return Err(format!("input exceeds {limit} bytes"));
    }
    Ok(text)
}

struct Request {
    joint: String,
    target: f64,
    ms: u32,
}

fn native(device: &Device, path: &Path, request: Option<Request>) -> Result<Vec<f64>, String> {
    type Version = unsafe extern "C" fn() -> u32;
    type Sample = unsafe extern "C" fn(*const *const std::ffi::c_char, u32, *mut f64) -> i32;
    let names = device
        .joints()
        .iter()
        .map(|k| CString::new(k.as_str()))
        .collect::<Result<Vec<_>, _>>()
        .map_err(|e| e.to_string())?;
    let keys: Vec<_> = names.iter().map(|k| k.as_ptr()).collect();
    let mut angles = vec![f64::NAN; keys.len()];
    // SAFETY: --allow-native is an explicit trust decision for include/hard.h.
    // Names, pointers, buffer and library stay live across the synchronous read.
    // The parser limits count to 256. Symbol lookup cannot validate signatures.
    unsafe {
        let library = ros::open(device, path)?;
        if let Source::Channel { symbol, ids, .. } = device.source() {
            type ReadChannel = unsafe extern "C" fn(u32, *mut f64) -> i32;
            let read = library
                .get::<ReadChannel>(symbol.as_bytes())
                .map_err(|e| e.to_string())?;
            for (&id, angle) in ids.iter().zip(&mut angles) {
                let status = read(id, angle);
                if status != 0 || !angle.is_finite() {
                    return Err(format!("channel {id} invalid or missing (status {status})"));
                }
                if device.buffer_unit.as_deref() == Some("deg") {
                    *angle = angle.to_radians();
                }
            }
            return Ok(angles);
        }
        if let Source::Buffer { symbol, .. } | Source::FloatBuffer { symbol, .. } = device.source()
        {
            let status = if matches!(device.source(), Source::FloatBuffer { .. }) {
                type F32 = unsafe extern "C" fn(*mut f32, u32) -> i32;
                let read = library
                    .get::<F32>(symbol.as_bytes())
                    .map_err(|e| e.to_string())?;
                let mut values = vec![f32::NAN; angles.len()];
                let status = read(values.as_mut_ptr(), values.len() as u32);
                angles = values.into_iter().map(f64::from).collect();
                status
            } else {
                type F64 = unsafe extern "C" fn(*mut f64, u32) -> i32;
                let read = library
                    .get::<F64>(symbol.as_bytes())
                    .map_err(|e| e.to_string())?;
                read(angles.as_mut_ptr(), angles.len() as u32)
            };
            if let Some(order) = &device.order {
                angles = order.iter().map(|&i| angles[i]).collect();
            }
            if device.buffer_unit.as_deref() == Some("deg") {
                for angle in &mut angles {
                    *angle = angle.to_radians()
                }
            }
            if status != 0 {
                return Err(format!("buffer read failed ({status})"));
            }
            if angles.iter().any(|v| !v.is_finite()) {
                return Err("missing or non-finite position".into());
            }
            return Ok(angles);
        }
        let abi = library
            .get::<Version>(b"hard_abi")
            .map_err(|e| e.to_string())?;
        if abi() != 1 {
            return Err("unsupported native ABI (expected 1)".into());
        }
        if let Source::Ros { topic } = device.source() {
            ros::configure(&library, device, topic)?;
        }
        let read = library
            .get::<Sample>(b"hard_read_v1")
            .map_err(|e| format!("hard_read_v1: {e}"))?;
        let sample = |angles: &mut [f64]| -> Result<(), String> {
            angles.fill(f64::NAN);
            let status = read(keys.as_ptr(), keys.len() as u32, angles.as_mut_ptr());
            if status != 0 {
                return Err(format!("native read failed with status {status}"));
            }
            if angles.iter().any(|v| !v.is_finite()) {
                return Err("missing or non-finite native position".into());
            }
            Ok(())
        };
        sample(&mut angles)?;
        if let Some(req) = request {
            type Move = unsafe extern "C" fn(*const std::ffi::c_char, f64, f64, u32) -> i32;
            let rule = device.motion().ok_or("motion disabled")?;
            let i = device
                .joints()
                .iter()
                .position(|key| key == &req.joint)
                .ok_or("unknown joint")?;
            rule.validate(angles[i], req.target, req.ms)?;
            let dispatch = library
                .get::<Move>(b"hard_move_v1")
                .map_err(|e| e.to_string())?;
            let status = dispatch(keys[i], angles[i], req.target, req.ms);
            if status != 0 {
                return Err(format!("native move failed with status {status}"));
            }
            sample(&mut angles)?;
            if (angles[i] - req.target).abs() > 0.0001 {
                return Err("motion not confirmed by feedback".into());
            }
        }
    }
    Ok(angles)
}

fn run() -> Result<(), String> {
    let args: Vec<_> = env::args_os().skip(1).collect();
    if let [mode, file, flag, name] = args.as_slice()
        && mode == "camera-plan"
        && flag == "--profile"
    {
        let text = profile::load(
            Path::new(file),
            Some(name.to_str().ok_or("invalid profile")?),
        )?;
        println!("{}", camera::plan(&text)?);
        return Ok(());
    }
    if let [mode, file, rest @ ..] = args.as_slice()
        && (mode == "build-cpp" || mode == "connect")
    {
        let path = Path::new(file);
        let device = hard::parse(&profile::load(path, None)?).map_err(|e| e.to_string())?;
        let Source::Connection { plan } = device.source() else {
            return Err("expected C++ connection declaration".into());
        };
        if mode == "build-cpp" {
            return cpp_runtime::build(path, &device, plan, rest);
        }
        if let [flag, address, allow, execute] = rest
            && flag == "--address"
            && allow == "--allow-native"
            && execute == "--execute"
        {
            return cpp_runtime::connect(
                path,
                &device,
                plan,
                address.to_str().ok_or("expected UTF-8 address")?,
            );
        }
        return Err("expected --address ADDRESS --allow-native --execute".into());
    }
    if let [mode] = args.as_slice()
        && mode == "schema"
    {
        println!("{}", draft::schema());
        return Ok(());
    }
    if let [mode, file] = args.as_slice()
        && mode == "inspect-sdk"
    {
        println!("{}", inspect::sdk(Path::new(file))?);
        return Ok(());
    }
    if let [mode, file, rest @ ..] = args.as_slice()
        && mode == "expand"
    {
        let profile = match rest {
            [] => None,
            [flag, name] if flag == "--profile" => Some(name.to_str().ok_or("invalid profile")?),
            _ => return Err("expected expand FILE [--profile NAME]".into()),
        };
        let text = profile::load(Path::new(file), profile)?;
        hard::parse(&text).map_err(|e| e.to_string())?;
        print!("{text}");
        return Ok(());
    }
    #[cfg(feature = "urdf")]
    if args.first().is_some_and(|a| a == "compile") {
        return model::compile(&args[1..]);
    }
    if let [mode, file] = args.as_slice()
        && mode == "generate"
    {
        let data = bounded(fs::File::open(file).map_err(|e| e.to_string())?, 65536)?;
        print!("{}", draft::generate(&data)?);
        return Ok(());
    }
    if let [mode, file] = args.as_slice()
        && mode == "bridge-cpp"
    {
        let text = profile::load(Path::new(file), None)?;
        let device = hard::parse(&text).map_err(|e| e.to_string())?;
        print!("{}", cpp::generate(&device)?);
        return Ok(());
    }
    if let [mode, file, rest @ ..] = args.as_slice()
        && (mode == "authority" || mode == "policy")
    {
        let text = profile::load(Path::new(file), None)?;
        let device = hard::parse(&text).map_err(|e| e.to_string())?;
        if mode == "policy" && rest.is_empty() {
            println!("{}", dds::policy(&device)?);
            return Ok(());
        }
        if mode != "authority" || device.authority.is_none() {
            return Err("expected authority block".into());
        }
        let mut cmd = std::process::Command::new("/usr/bin/python3");
        dds::configure(&mut cmd, &device, true)?;
        cmd.args(["-c", include_str!("authority.py")])
            .arg(json!(device).to_string())
            .args(rest);
        #[cfg(unix)]
        {
            use std::os::unix::process::CommandExt;
            return Err(cmd.exec().to_string());
        }
        #[cfg(not(unix))]
        return Err("console authority requires Unix".into());
    }
    if let [mode, file, flag] = args.as_slice()
        && mode == "test"
        && flag == "--simulate"
    {
        let text = profile::load(Path::new(file), None)?;
        let device = hard::parse(&text).map_err(|e| e.to_string())?;
        if device.roundtrip.is_none() {
            return Err("missing test joint_roundtrip".into());
        }
        let mut cmd = std::process::Command::new("/usr/bin/python3");
        cmd.arg("-c")
            .arg(concat!(
                include_str!("simulator.py"),
                "\n",
                include_str!("roundtrip.py")
            ))
            .arg(json!(device).to_string());
        #[cfg(unix)]
        {
            use std::os::unix::process::CommandExt;
            return Err(cmd.exec().to_string());
        }
        #[cfg(not(unix))]
        return Err("simulation requires Unix".into());
    }
    let child = args.first().is_some_and(|arg| arg == "__worker");
    let args = if child { &args[1..] } else { &args[..] };
    if let [mode, a, b] = args
        && (mode == "simulate" || mode == "diff")
    {
        let read = |p: &std::ffi::OsString| -> Result<Device, String> {
            let text = profile::load(Path::new(p), None)?;
            hard::parse(&text).map_err(|e| e.to_string())
        };
        if mode == "simulate" {
            let d = read(a)?;
            let data = bounded(
                fs::File::open(b).map_err(|e| e.to_string())?,
                4 * 1024 * 1024,
            )?;
            if data.trim().is_empty() {
                return Err("empty fixture".into());
            }
            for (i, line) in data.lines().enumerate() {
                let v = draft::replay(&d, line).map_err(|e| format!("frame {}: {e}", i + 1))?;
                println!("{v}");
            }
            return Ok(());
        }
        println!("{}", hard::review::diff(&read(a)?, &read(b)?));
        return Ok(());
    }
    if let [mode, file, rest @ ..] = args
        && mode == "control"
        && !child
    {
        let text = profile::load(Path::new(file), None)?;
        let device = hard::parse(&text).map_err(|e| e.to_string())?;
        return request::run(&device, rest);
    }
    if let [mode, file, allow, rest @ ..] = args
        && (mode == "session" || mode == "__session")
        && allow == "--allow-native"
        && (rest.is_empty()
            || (rest.len() == 1 && rest[0] == "--allow-power")
            || (rest[0] == "--execute"
                && (rest.len() == 1 || (rest.len() == 2 && rest[1] == "--allow-power"))))
    {
        let path = Path::new(file);
        let text = profile::load(Path::new(path), None)?;
        let device = hard::parse(&text).map_err(|e| e.to_string())?;
        if device.stale_ms().is_none() {
            return Err("session requires lifecycle supervised".into());
        }
        return if mode == "session" {
            session::run(&device, args)
        } else {
            dds::verify_child(&device)?;
            session::backend(
                &device,
                path,
                rest.iter().any(|a| a == "--execute"),
                rest.iter().any(|a| a == "--allow-power"),
            )
        };
    }
    if let [mode, file, flags @ ..] = args
        && mode == "serve"
    {
        let path = Path::new(file);
        let text = profile::load(Path::new(path), None)?;
        let device = hard::parse(&text).map_err(|e| e.to_string())?;
        if let Some(socket) = &device.socket_server {
            if flags != ["--allow-native", "--allow-network"] {
                return Err("socket serving requires --allow-native --allow-network".into());
            }
            #[cfg(feature = "network")]
            return network::serve(path, &device, socket);
            #[cfg(not(feature = "network"))]
            {
                let _ = socket;
                return Err("build HARD with --features network".into());
            }
        }
        let server = device.server.as_ref().ok_or("missing server ros2 block")?;
        let native = server.endpoints.contains_key("power");
        let simulated = server.endpoints.contains_key("simulate");
        let expected: &[&str] = if simulated {
            &["--simulate"]
        } else if server.endpoints.contains_key("move") {
            &["--allow-native", "--allow-power", "--execute"]
        } else if native {
            &["--allow-native", "--allow-power"]
        } else if server.endpoints.contains_key("driver") {
            &["--allow-driver"]
        } else if matches!(device.source(), Source::Ros { .. } | Source::Scan { .. }) {
            &["--allow-ros"]
        } else {
            &["--allow-native"]
        };
        if flags.len() != expected.len()
            || !expected.iter().all(|key| flags.iter().any(|f| f == key))
        {
            return Err("explicit permissions required for declared server".into());
        }
        let mut cmd = std::process::Command::new("/usr/bin/python3");
        crate::dds::configure(&mut cmd, &device, false)?;
        cmd.arg("-c")
            .arg(if simulated {
                concat!(
                    include_str!("simulator.py"),
                    "\n",
                    include_str!("simulation.py")
                )
            } else {
                concat!(include_str!("telemetry.py"), "\n", include_str!("serve.py"))
            })
            .arg(env::current_exe().map_err(|e| e.to_string())?)
            .arg(path.canonicalize().map_err(|e| e.to_string())?)
            .arg(json!(device).to_string());
        #[cfg(unix)]
        {
            use std::os::unix::process::CommandExt;
            return Err(cmd.exec().to_string());
        }
        #[cfg(not(unix))]
        return Err("ROS server requires Unix".into());
    }
    let mut selection = None;
    let simple;
    let args = if let [mode, file, flag, name, rest @ ..] = args
        && mode == "observe"
        && flag == "--capability"
    {
        selection = Some(name.to_str().ok_or("invalid capability")?);
        simple = [&[mode.clone(), file.clone()][..], rest].concat();
        simple.as_slice()
    } else {
        args
    };
    let mut request = None;
    let (mode, file, allow) = match args {
        [mode, file, joint, target, ms, allow, execute]
            if mode == "move" && allow == "--allow-native" && execute == "--execute" =>
        {
            request = Some(Request {
                joint: joint.to_str().ok_or("invalid joint")?.into(),
                target: target
                    .to_str()
                    .and_then(|s| s.parse().ok())
                    .filter(|n: &f64| n.is_finite())
                    .ok_or("invalid target")?,
                ms: ms
                    .to_str()
                    .and_then(|s| s.parse().ok())
                    .filter(|d| (100..=5000).contains(d))
                    .ok_or("invalid duration")?,
            });
            (mode, file, true)
        }
        [arg] if arg == "--help" || arg == "-h" => {
            println!("{HELP}");
            return Ok(());
        }
        [arg] if arg == "--version" => {
            println!("hard {}", env!("CARGO_PKG_VERSION"));
            return Ok(());
        }
        [mode, file, op, flag]
            if mode == "driver" && (op == "start" || op == "stop") && flag == "--execute" =>
        {
            (mode, file, false)
        }
        [mode, file, _] if mode == "plan" => (mode, file, false),
        [mode, file]
            if mode == "capabilities"
                || mode == "check"
                || mode == "inspect"
                || mode == "observe" =>
        {
            (mode, file, false)
        }
        [mode, file, flag] if mode == "observe" && flag == "--allow-network" => (mode, file, false),
        [mode, file, flag] if mode == "observe" && flag == "--allow-native" => (mode, file, true),
        _ => return Err(HELP.into()),
    };
    let path = Path::new(file);
    let text = profile::load(path, None)?;
    let device = hard::parse(&text).map_err(|e| format!("{}: {e}", path.display()))?;
    if let Some(name) = selection {
        device.observation(name)?;
    }
    if mode == "plan" {
        return trajectory_plan::run(&device, args[2].to_str().ok_or("invalid group")?);
    }
    if mode == "driver" {
        return driver::request(&device, args[2].to_str().unwrap());
    }
    if mode == "capabilities" {
        println!("{}", hard::review::capabilities(&device));
        return Ok(());
    }
    if mode == "inspect" {
        return inspect::inspect(&device, path);
    }
    if mode == "check" {
        println!("{}", json!(device));
        return Ok(());
    }
    if device
        .lifecycle
        .as_ref()
        .is_some_and(|p| p.feedback.is_some())
    {
        return Err("managed channel requires a session or server".into());
    }
    if request.is_some() && device.stale_ms().is_some() {
        return Err("supervised motion requires a session".into());
    }
    if let Some(req) = &request {
        let rule = device.motion().ok_or("motion disabled")?;
        if rule.joint != req.joint || !(rule.lower..=rule.upper).contains(&req.target) {
            return Err("joint or target outside motion permission".into());
        }
    }
    let positions = match device.source() {
        Source::Stdin | Source::Tcp { .. } | Source::Udp { .. } => {
            let data = if matches!(device.source(), Source::Stdin) {
                bounded(io::stdin().lock(), 1048576)?
            } else {
                if !args.last().is_some_and(|a| a == "--allow-network") {
                    return Err("network observation requires --allow-network".into());
                }
                #[cfg(not(feature = "network"))]
                return Err("build HARD with --features network".into());
                #[cfg(feature = "network")]
                network::receive(device.source()).map_err(|e| e.to_string())?
            };
            if !data.trim_start().starts_with('{') {
                return Err("expected one JSON object".into());
            }
            if !device.channels.is_empty() {
                println!("{}", device.read_channels(&data)?);
                return Ok(());
            }
            let frame = serde_json::from_str(&data).map_err(|e| format!("invalid frame: {e}"))?;
            device.select(frame)?
        }
        source => {
            let library = match source {
                Source::Native { library }
                | Source::Channel { library, .. }
                | Source::Buffer { library, .. }
                | Source::FloatBuffer { library, .. } => Some(library.as_str()),
                Source::Connection { .. } => return Err("use hard connect for C++ sessions".into()),
                Source::Scan { .. } => return Err("LaserScan requires serve --allow-ros".into()),
                Source::Ros { .. } => None,
                Source::Stdin | Source::Tcp { .. } | Source::Udp { .. } => unreachable!(),
            };
            if !allow {
                return Err(
                    "native execution requires --allow-native for a trusted library".into(),
                );
            }
            let target = crate::ros::provider_path(path, library)?;
            if target.is_symlink() {
                return Err("native library cannot be a symlink".into());
            }
            if !target.is_file() {
                return Err(format!("not a regular file: {}", target.display()));
            }
            if !child {
                let sample = worker::sample(args, &device, device.joints(), device.name())?;
                return print_sample(&device, selection, sample);
            }
            dds::verify_child(&device)?;
            native(&device, &target, request)?
        }
    };
    print_sample(
        &device,
        selection,
        json!({"device":device.name(),"names":device.joints(),"positions":positions,"unit":"rad"}),
    )
}

fn projection(
    device: &Device,
    name: &str,
    sample: &serde_json::Value,
) -> Result<serde_json::Value, String> {
    let members = &device.observation(name)?.members;
    let positions = members
        .iter()
        .map(|joint| {
            let i = device
                .joints()
                .iter()
                .position(|j| j == joint)
                .ok_or("unknown joint")?;
            sample["positions"][i].as_f64().ok_or("missing position")
        })
        .collect::<Result<Vec<_>, _>>()?;
    Ok(json!({"names":members,"positions":positions}))
}

fn print_sample(
    device: &Device,
    selection: Option<&str>,
    mut sample: serde_json::Value,
) -> Result<(), String> {
    if let Some(name) = selection {
        let view = projection(device, name, &sample)?;
        sample["names"] = view["names"].clone();
        sample["positions"] = view["positions"].clone();
        sample["capability"] = json!(name);
    }
    println!("{sample}");
    Ok(())
}
fn main() -> ExitCode {
    if let Err(e) = run() {
        eprintln!("hard: {e}");
        ExitCode::FAILURE
    } else {
        ExitCode::SUCCESS
    }
}
