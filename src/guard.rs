//! Bounded status snapshots for supervised providers. This module owns all
//! pointers returned by libloading and borrows the library for their lifetime.
use crate::session::reason;
use hard::Device;
use libloading::{Library, Symbol};
use std::ffi::{CString, c_char};

#[repr(C)]
#[derive(Clone, Copy, Default, PartialEq, Eq, Debug)]
pub struct Fault {
    pub signal: i32,
    pub component: i32,
    pub raw: i32,
}
impl Fault {
    pub fn json(&self) -> serde_json::Value {
        serde_json::json!({"code":reason(self.signal),"signal_id":self.signal,
            "component":(self.component>=0).then_some(self.component),"raw":self.raw})
    }
}
#[repr(C)]
struct Report {
    position: f64,
    count: u32,
    component: i32,
    faults: [Fault; 64],
}

type Poll2 = unsafe extern "C" fn(u32, *mut Report) -> i32;
type Setup = unsafe extern "C" fn(u32, *const c_char, *const c_char) -> i32;
type Move = unsafe extern "C" fn(*const c_char, f64, f64, u32) -> i32;

type Interruptible =
    unsafe extern "C" fn(*const c_char, f64, f64, u32, extern "C" fn() -> i32) -> i32;
enum Dispatch<'a> {
    Sync(Symbol<'a, Move>),
    Cooperative(Symbol<'a, Interruptible>),
}

type Handle = *mut std::ffi::c_void;
type SharedHandle = std::rc::Rc<std::cell::Cell<Handle>>;
type Open = unsafe extern "C" fn(*mut Handle) -> i32;
type Method = unsafe extern "C" fn(Handle) -> i32;
#[repr(C)]
struct Status {
    mode: i32,
    age_ms: u32,
}
// One outstanding sample per worker process. The SDK echoes an opaque
// non-reused token. Late replies can never address stack or freed storage.
struct Pending {
    next: usize,
    token: usize,
    reply: Option<f64>,
}
static PENDING: std::sync::Mutex<Pending> = std::sync::Mutex::new(Pending {
    next: 1,
    token: 0,
    reply: None,
});
static WAKE: std::sync::Condvar = std::sync::Condvar::new();
unsafe extern "C" fn collect(context: Handle, value: f64) {
    if let Ok(mut p) = PENDING.lock()
        && p.token != 0
        && p.token == context as usize
    {
        p.reply = Some(if p.reply.is_none() { value } else { f64::NAN });
        WAKE.notify_one();
    }
}
fn read_callback(read: Callback, handle: Handle, id: u32, ms: Option<u32>) -> (i32, f64) {
    let mut p = PENDING.lock().unwrap();
    if p.token != 0 {
        return (0, f64::NAN);
    }
    let token = p.next;
    let Some(next) = token.checked_add(1) else {
        return (0, f64::NAN);
    };
    *p = Pending {
        next,
        token,
        reply: None,
    };
    drop(p);
    let start = std::time::Instant::now();
    // SAFETY: a trusted SDK treats the token as opaque and drains all its
    // threads before close returns. No lock is held across foreign code.
    let rc = unsafe { read(handle, id, collect, token as Handle) };
    let mut p = PENDING.lock().unwrap();
    if let Some(ms) = ms
        && rc == 0
    {
        let limit = std::time::Duration::from_millis(ms.into());
        let remaining = limit.saturating_sub(start.elapsed());
        (p, _) = WAKE
            .wait_timeout_while(p, remaining, |p| p.reply.is_none())
            .unwrap();
        if start.elapsed() > limit {
            p.reply = None;
        }
    }
    p.token = 0;
    (rc, p.reply.take().unwrap_or(f64::NAN))
}
type Callback = unsafe extern "C" fn(Handle, u32, unsafe extern "C" fn(Handle, f64), Handle) -> i32;
type HandleStatus = unsafe extern "C" fn(Handle, u32, *mut Status) -> i32;
type ReadChannel = unsafe extern "C" fn(u32, *mut f64) -> i32;
type ReadStatus = unsafe extern "C" fn(u32, *mut i32, *mut u32) -> i32;
enum Reader<'a> {
    Plain(Symbol<'a, ReadChannel>, Symbol<'a, ReadStatus>),
    Managed(
        SharedHandle,
        Option<u32>,
        Symbol<'a, Callback>,
        Symbol<'a, HandleStatus>,
    ),
}
enum FeedbackSource<'a> {
    Provider(Symbol<'a, Poll2>),
    Channel {
        reader: Reader<'a>,
        id: u32,
        ready: i32,
        off: i32,
        degrees: bool,
    },
}

pub struct Guard<'a> {
    poll: FeedbackSource<'a>,
    dispatch: Option<Dispatch<'a>>,
    joint: CString,
    age: u32,
}

impl<'a> Guard<'a> {
    pub fn load(
        lib: &'a Library,
        device: &Device,
        hooks: Option<&Hooks<'_>>,
    ) -> Result<Self, String> {
        let text = |s: &str| CString::new(s).map_err(|e| e.to_string());
        let age = device.stale_ms().ok_or("missing lifecycle")?;
        let joint = text(device.motion().map_or("", |m| &m.joint))?;
        if let hard::Source::Channel { symbol, ids, .. } = device.source() {
            let fb = device
                .lifecycle
                .as_ref()
                .and_then(|l| l.feedback.as_ref())
                .ok_or("missing channel feedback")?;
            // SAFETY: explicit channel and status declarations require trusted C signatures.
            let poll = unsafe {
                FeedbackSource::Channel {
                    reader: if let Some(h) = hooks.and_then(|h| h.handle.clone()) {
                        Reader::Managed(
                            h,
                            device
                                .interface
                                .as_ref()
                                .and_then(|i| i.library.as_ref())
                                .and_then(|l| l.callback_ms),
                            lib.get::<Callback>(symbol.as_bytes())
                                .map_err(|e| e.to_string())?,
                            lib.get::<HandleStatus>(fb.symbol.as_bytes())
                                .map_err(|e| e.to_string())?,
                        )
                    } else {
                        Reader::Plain(
                            lib.get::<ReadChannel>(symbol.as_bytes())
                                .map_err(|e| e.to_string())?,
                            lib.get::<ReadStatus>(fb.symbol.as_bytes())
                                .map_err(|e| e.to_string())?,
                        )
                    },
                    id: ids[0],
                    ready: fb.ready,
                    off: fb.off,
                    degrees: device.buffer_unit.as_deref() == Some("deg"),
                }
            };
            return Ok(Self {
                poll,
                dispatch: None,
                joint,
                age,
            });
        }
        // SAFETY: session --allow-native is required. Symbol signatures are
        // specified by the manifest version and include/hard.h. No fallback.
        let (poll, dispatch) = unsafe {
            let startup = device.startup_ms.ok_or("missing startup timeout")?;
            let setup = lib
                .get::<Setup>(b"hard_setup_v2")
                .map_err(|e| e.to_string())?;
            let read = lib
                .get::<Poll2>(b"hard_poll_v2")
                .map_err(|e| e.to_string())?;
            let send = device
                .motion()
                .map(|_| {
                    if device
                        .server
                        .as_ref()
                        .is_some_and(|s| s.endpoints.contains_key("move"))
                    {
                        lib.get::<Interruptible>(b"hard_move_v3")
                            .map(Dispatch::Cooperative)
                    } else {
                        lib.get::<Move>(b"hard_move_v2").map(Dispatch::Sync)
                    }
                })
                .transpose()
                .map_err(|e| e.to_string())?;
            let events = text(device.fault_topic.as_deref().unwrap_or(""))?;
            let supervisor = text(device.supervisor.as_deref().unwrap_or(""))?;
            if setup(startup, events.as_ptr(), supervisor.as_ptr()) != 0 {
                return Err("provider rejected supervision configuration".into());
            }
            (FeedbackSource::Provider(read), send)
        };
        Ok(Self {
            poll,
            dispatch,
            joint,
            age,
        })
    }

    pub fn poll(&self) -> (i32, i32, f64, Vec<Fault>) {
        let mut data = Report {
            position: f64::NAN,
            component: -1,
            count: 0,
            faults: [Fault::default(); 64],
        };
        // SAFETY: the stack snapshot stays live until the synchronous call returns.
        let mut code = match &self.poll {
            FeedbackSource::Provider(poll) => unsafe { poll(self.age, &mut data) },
            FeedbackSource::Channel {
                reader,
                id,
                ready,
                off,
                degrees,
            } => {
                let mut value = f64::NAN;
                let mut mode = i32::MIN;
                let mut age = u32::MAX;
                let start = std::time::Instant::now();
                // SAFETY: initialized output slots live until each synchronous call returns.
                let rc = match reader {
                    Reader::Plain(read, status) => {
                        let rc = unsafe { read(*id, &mut value) };
                        if rc == 0 {
                            unsafe { status(*id, &mut mode, &mut age) }
                        } else {
                            rc
                        }
                    }
                    Reader::Managed(h, ms, read, status) => {
                        let handle = h.get();
                        if handle.is_null() {
                            return (6, -1, f64::NAN, vec![]);
                        }
                        let mut out = Status { mode, age_ms: age };
                        let (rc, sample) = read_callback(**read, handle, *id, *ms);
                        if rc != 0 {
                            rc
                        } else {
                            if !sample.is_finite() {
                                return (6, -1, f64::NAN, vec![]);
                            }
                            value = sample;
                            let rc = unsafe { status(handle, *id, &mut out) };
                            mode = out.mode;
                            age = out.age_ms;
                            rc
                        }
                    }
                };
                let code = if rc != 0 {
                    4
                } else if start.elapsed() + std::time::Duration::from_millis(age.into())
                    > std::time::Duration::from_millis(self.age.into())
                {
                    3
                } else if !value.is_finite() || mode == i32::MIN {
                    6
                } else if mode == *ready {
                    0
                } else if mode == *off {
                    10
                } else {
                    29
                };
                let faults = if code == 0 {
                    vec![]
                } else {
                    vec![Fault {
                        signal: code,
                        component: -1,
                        raw: if rc != 0 { rc } else { mode },
                    }]
                };
                let pos = if matches!(code, 0 | 10) {
                    if *degrees { value.to_radians() } else { value }
                } else {
                    f64::NAN
                };
                return (code, -1, pos, faults);
            }
        };
        let Some(list) = data.faults.get(..data.count as usize) else {
            return (6, -1, f64::NAN, vec![]);
        };
        let mut faults = vec![];
        for f in list {
            if f.signal <= 0 || f.component < -1 {
                return (6, -1, f64::NAN, vec![]);
            }
            if !faults.contains(f) {
                faults.push(*f)
            }
        }
        // A provider cannot grant readiness with outstanding blockers.
        if let Some(f) = faults.iter().find(|f| {
            code == 0
                || (super::session::can_connect(code) && !super::session::can_connect(f.signal))
        }) {
            code = f.signal;
            data.component = f.component;
        }
        (code, data.component, data.position, faults)
    }

    pub fn send(&self, expected: f64, target: f64, ms: u32) -> i32 {
        // SAFETY: the session has validated the target and the borrowed joint.
        let Some(dispatch) = &self.dispatch else {
            return 34;
        };
        unsafe {
            match dispatch {
                Dispatch::Sync(send) => send(self.joint.as_ptr(), expected, target, ms),
                Dispatch::Cooperative(send) => send(
                    self.joint.as_ptr(),
                    expected,
                    target,
                    ms,
                    crate::session::interrupt_requested,
                ),
            }
        }
    }
}

type Call = unsafe extern "C" fn() -> i32;

enum Hook<'a> {
    Plain(Symbol<'a, Call>),
    Open(Symbol<'a, Open>),
    Method(Symbol<'a, Method>),
}
/// Resolve the entire set before setup. No operation is inferred from a name.
pub struct Hooks<'a> {
    calls: std::collections::BTreeMap<&'a str, Hook<'a>>,
    handle: Option<SharedHandle>,
    plan: &'a hard::Lifecycle,
}

impl<'a> Hooks<'a> {
    pub fn load(lib: &'a Library, device: &'a Device) -> Result<Option<Self>, String> {
        let Some(plan) = device.lifecycle.as_ref().filter(|p| !p.hooks.is_empty()) else {
            return Ok(None);
        };
        let mut calls = std::collections::BTreeMap::new();
        let handle = device
            .interface
            .as_ref()
            .and_then(|i| i.library.as_ref())
            .filter(|l| l.handle)
            .map(|_| SharedHandle::default());
        for (op, symbol) in &plan.hooks {
            // SAFETY: the parser checks the full ABI family before any symbol is called.
            let f = unsafe {
                if handle.is_none() {
                    lib.get::<Call>(symbol.as_bytes()).map(Hook::Plain)
                } else if op == "connect" {
                    lib.get::<Open>(symbol.as_bytes()).map(Hook::Open)
                } else {
                    lib.get::<Method>(symbol.as_bytes()).map(Hook::Method)
                }
            }
            .map_err(|e| e.to_string())?;
            calls.insert(op.as_str(), f);
        }
        Ok(Some(Self {
            calls,
            plan,
            handle,
        }))
    }
    pub fn invoke(&self, op: &str) -> (bool, serde_json::Value) {
        // SAFETY: one session thread owns the handle and library. A close
        // invalidates the pointer even when the SDK returns an error.
        let rc = unsafe {
            match (&self.calls[op], &self.handle) {
                (Hook::Plain(call), None) => call(),
                (Hook::Open(open), Some(h)) if h.get().is_null() => {
                    let mut ptr = std::ptr::null_mut();
                    let rc = open(&mut ptr);
                    if rc != 0 {
                        rc
                    } else if ptr.is_null() {
                        i32::MIN
                    } else {
                        h.set(ptr);
                        0
                    }
                }
                (Hook::Method(call), Some(h)) if !h.get().is_null() => {
                    let ptr = if op == "disconnect" {
                        h.replace(std::ptr::null_mut())
                    } else {
                        h.get()
                    };
                    call(ptr)
                }
                _ => i32::MIN,
            }
        };
        (
            rc == 0,
            serde_json::json!({"operation":op,"symbol":self.plan.hooks[op],"raw":rc,"label":self.plan.errors.get(&rc)}),
        )
    }
}
