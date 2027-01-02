//! Offline comparisons never open a device.
use crate::Device;
use serde_json::{Value, json};
use std::collections::BTreeSet;

fn targets(d: &Device) -> BTreeSet<(&str, &str)> {
    let mut result = BTreeSet::new();
    if let Some(c) = &d.control {
        for r in &c.routes {
            for j in &r.members {
                result.insert((r.action.as_str(), j.as_str()));
            }
        }
    }
    result
}

pub fn diff(before: &Device, after: &Device) -> Value {
    let a = json!(before);
    let b = json!(after);
    let keys: BTreeSet<_> = a
        .as_object()
        .unwrap()
        .keys()
        .chain(b.as_object().unwrap().keys())
        .collect();
    let changes: Vec<_> = keys
        .into_iter()
        .filter(|k| a[*k] != b[*k])
        .map(|k| json!({"field":k,"before":a[k],"after":b[k]}))
        .collect();
    let old = targets(before);
    let new = targets(after);
    json!({"changes":changes,"added_action_targets":new.difference(&old).collect::<Vec<_>>(),"removed_action_targets":old.difference(&new).collect::<Vec<_>>()})
}

/// Only static bindings. This command never grants access.
pub fn capabilities(d: &Device) -> Value {
    json!({"device":d.name(),"capabilities":d.capabilities,"socket_server":d.socket_server,"start_ready":d.start_ready,"interface":d.interface,"runtime_readiness":"unknown","physical_verification":"unverified",
        "observe":{"joints":d.joints(),"channels":d.channels,"source":d.source()},
        "roundtrip":d.roundtrip,"security":d.security,"authority":d.authority,"action_targets":targets(d),"control":d.control,"server":d.server,
        "faults":d.faults,"session":d.lifecycle,"motion":d.motion(),"trajectory":d.trajectory(),"controller_joints":d.controller_joints})
}
