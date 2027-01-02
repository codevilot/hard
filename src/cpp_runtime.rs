//! Explicit, connection-only C++ sessions. No compiler runs in the execution path.
use hard::{Connection, Device};
use std::{
    ffi::{CString, OsString, c_char, c_void},
    fs,
    io::{self, BufRead, Write},
    path::{Path, PathBuf},
    process::{Command, Stdio},
};

pub fn bridge(path: &Path, device: &Device, plan: &Connection) -> Result<PathBuf, String> {
    let output = crate::ros::provider_path(path, Some(&format!("{}.session.so", device.name())))?;
    let sdk = output.with_file_name(&plan.library);
    if sdk == output || !sdk.is_file() || sdk.is_symlink() {
        return Err("expected a separate, regular vendor .so beside the definition".into());
    }
    Ok(output)
}

pub fn build(
    path: &Path,
    device: &Device,
    plan: &Connection,
    args: &[OsString],
) -> Result<(), String> {
    let output = bridge(path, device, plan)?;
    let root = output.parent().ok_or("missing device directory")?;
    if output.is_symlink() || (output.exists() && !crate::inspect::generated(&output)?) {
        return Err("refusing to replace a file other than a generated bridge".into());
    }
    let mut cmd = Command::new("c++");
    cmd.args([
        "-std=c++17",
        "-shared",
        "-Os",
        "-s",
        "-fPIC",
        "-Wl,-z,defs",
        "-Wl,-rpath,$ORIGIN",
        "-I",
    ])
    .arg(root);
    for pair in args.chunks(2) {
        let [flag, dir] = pair else {
            return Err("expected -I DIR".into());
        };
        if flag != "-I" || !Path::new(dir).is_dir() {
            return Err("expected -I DIR".into());
        }
        cmd.arg("-I")
            .arg(Path::new(dir).canonicalize().map_err(|e| e.to_string())?);
    }
    let temp = root.join(format!(".hard-build-{}", std::process::id()));
    fs::create_dir(&temp).map_err(|e| e.to_string())?;
    let candidate = temp.join("session.so");
    let result = (|| -> Result<(), String> {
        let mut child = cmd
            .args(["-x", "c++", "-", "-x", "none", "-L"])
            .arg(root)
            .arg(format!("-l:{}", plan.library))
            .arg("-o")
            .arg(&candidate)
            .stdin(Stdio::piped())
            .spawn()
            .map_err(|e| e.to_string())?;
        let sent = child
            .stdin
            .take()
            .unwrap()
            .write_all(crate::cpp::connection_source(plan).as_bytes());
        let status = child.wait().map_err(|e| e.to_string())?;
        if !status.success() {
            return Err("C++ bridge compilation or linking failed".into());
        }
        sent.map_err(|e| e.to_string())?;
        crate::inspect::check_bridge(&candidate, plan)?;
        fs::rename(&candidate, &output).map_err(|e| e.to_string())?;
        println!("{}", output.display());
        Ok(())
    })();
    let _ = fs::remove_dir_all(temp);
    result
}

type Open = unsafe extern "C" fn(*const c_char, *mut *mut c_void) -> i32;
type Operation = unsafe extern "C" fn(*mut c_void) -> i32;

fn watch(handle: *mut c_void, status: Operation) -> Result<(), String> {
    let stdin = io::stdin();
    let mut lines = stdin.lock().lines();
    loop {
        // SAFETY: the generated bridge owns this non-null, live handle.
        match unsafe { status(handle) } {
            0 => (),
            5 => return Err("SDK reports disconnected".into()),
            code => return Err(format!("SDK status failed ({code})")),
        }
        let mut out = io::stdout().lock();
        writeln!(out, "{{\"connected\":true}}")
            .and_then(|_| out.flush())
            .map_err(|e| e.to_string())?;
        drop(out);
        match lines
            .next()
            .transpose()
            .map_err(|e| e.to_string())?
            .as_deref()
        {
            Some("status") => continue,
            Some("disconnect") | None => return Ok(()),
            _ => return Err("expected status or disconnect".into()),
        }
    }
}

pub fn connect(
    path: &Path,
    device: &Device,
    plan: &Connection,
    address: &str,
) -> Result<(), String> {
    if address.trim().is_empty() || address.chars().any(char::is_control) {
        return Err("invalid address".into());
    }
    let address = CString::new(address).map_err(|e| e.to_string())?;
    let file = bridge(path, device, plan)?;
    crate::inspect::check_bridge(&file, plan)?;
    // SAFETY: explicit native consent is required by the caller. Only trusted
    // generated bridges may be used. Resolve all functions before opening.
    unsafe {
        let lib = libloading::Library::new(file).map_err(|e| e.to_string())?;
        let open = lib
            .get::<Open>(b"hard_cpp_open_v1")
            .map_err(|e| e.to_string())?;
        let status = lib
            .get::<Operation>(b"hard_cpp_status_v1")
            .map_err(|e| e.to_string())?;
        let close = lib
            .get::<Operation>(b"hard_cpp_close_v1")
            .map_err(|e| e.to_string())?;
        let mut handle = std::ptr::null_mut();
        let code = open(address.as_ptr(), &mut handle);
        if handle.is_null() {
            return Err(format!("SDK creation failed ({code})"));
        }
        let result = if code == 0 {
            watch(handle, *status)
        } else {
            Err(format!("SDK connect failed ({code})"))
        };
        let cleanup = close(handle);
        if cleanup != 0 {
            return Err(format!(
                "{}disconnect unconfirmed ({cleanup})",
                result.err().map(|e| format!("{e}; ")).unwrap_or_default()
            ));
        }
        result
    }
}
