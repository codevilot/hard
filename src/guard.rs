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

type ReadChannel = unsafe extern "C" fn(u32, *mut f64) -> i32;
type ReadStatus = unsafe extern "C" fn(u32, *mut i32, *mut u32) -> i32;
enum FeedbackSource<'a> {
    Provider(Symbol<'a, Poll2>),
    Channel {
        read: Symbol<'a, ReadChannel>,
        status: Symbol<'a, ReadStatus>,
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
    pub fn load(lib: &'a Library, device: &Device) -> Result<Self, String> {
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
                    read: lib
                        .get::<ReadChannel>(symbol.as_bytes())
                        .map_err(|e| e.to_string())?,
                    status: lib
                        .get::<ReadStatus>(fb.symbol.as_bytes())
                        .map_err(|e| e.to_string())?,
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
                read,
                status,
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
                let rc = unsafe { read(*id, &mut value) };
                let rc = if rc == 0 {
                    unsafe { status(*id, &mut mode, &mut age) }
                } else {
                    rc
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

/// Resolve the entire set before setup. No operation is inferred from a name.
pub struct Hooks<'a> {
    calls: std::collections::BTreeMap<&'a str, Symbol<'a, Call>>,
    plan: &'a hard::Lifecycle,
}

impl<'a> Hooks<'a> {
    pub fn load(lib: &'a Library, device: &'a Device) -> Result<Option<Self>, String> {
        let Some(plan) = device.lifecycle.as_ref().filter(|p| !p.hooks.is_empty()) else {
            return Ok(None);
        };
        let mut calls = std::collections::BTreeMap::new();
        for (op, symbol) in &plan.hooks {
            // SAFETY: trusted definitions declare int32_t fn(void) for each hook.
            let call = unsafe { lib.get::<Call>(symbol.as_bytes()) }.map_err(|e| e.to_string())?;
            calls.insert(op.as_str(), call);
        }
        Ok(Some(Self { calls, plan }))
    }
    pub fn invoke(&self, op: &str) -> (bool, serde_json::Value) {
        // SAFETY: symbols borrow the live provider and calls are serialized.
        let rc = unsafe { (self.calls[op])() };
        (
            rc == 0,
            serde_json::json!({"operation":op,"symbol":self.plan.hooks[op],"raw":rc,"label":self.plan.errors.get(&rc)}),
        )
    }
}
