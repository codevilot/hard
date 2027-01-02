//! Set ROS security only in the process that will initialize ROS.
use hard::Device;
use std::{env, path::Path, process::Command};

pub fn configure(cmd: &mut Command, d: &Device, issuer: bool) -> Result<(), String> {
    let Some(s) = &d.security else { return Ok(()) };
    if s.mode != "enforce"
        && env::var("ROS_SECURITY_ENABLE").as_deref() == Ok("true")
        && (s.mode == "disabled" || env::var("ROS_SECURITY_STRATEGY").as_deref() == Ok("Enforce"))
    {
        return Err("refusing to weaken inherited ROS security".into());
    }
    if s.mode == "disabled" {
        cmd.env("ROS_SECURITY_ENABLE", "false");
        return Ok(());
    }
    let root = s.keystore.as_deref().ok_or("missing keystore")?;
    let enclave = if issuer {
        &d.authority.as_ref().ok_or("missing authority")?.enclave
    } else {
        s.enclave.as_ref().ok_or("missing enclave")?
    };
    if s.mode == "enforce" {
        let dir = Path::new(root).join("enclaves").join(&enclave[1..]);
        for file in [
            "key.pem",
            "cert.pem",
            "identity_ca.cert.pem",
            "permissions_ca.cert.pem",
            "governance.p7s",
            "permissions.p7s",
        ] {
            let path = dir.join(file);
            if !path.metadata().is_ok_and(|m| m.is_file() && m.len() > 0)
                || std::fs::File::open(&path).is_err()
            {
                return Err(format!(
                    "missing or unreadable DDS credential: {}",
                    path.display()
                ));
            }
        }
    }
    cmd.env("ROS_SECURITY_ENABLE", "true")
        .env(
            "ROS_SECURITY_STRATEGY",
            if s.mode == "enforce" {
                "Enforce"
            } else {
                "Permissive"
            },
        )
        .env("ROS_SECURITY_KEYSTORE", root)
        .env("ROS_SECURITY_ENCLAVE_OVERRIDE", enclave);
    Ok(())
}

pub fn verify_child(d: &Device) -> Result<(), String> {
    let mut cmd = Command::new("hard");
    configure(&mut cmd, d, false)?;
    for (name, value) in cmd.get_envs() {
        if env::var_os(name).as_deref() != value {
            return Err("ROS security worker environment mismatch".into());
        }
    }
    Ok(())
}

pub fn policy(d: &Device) -> Result<String, String> {
    let issuer = &d
        .authority
        .as_ref()
        .ok_or("expected console authority")?
        .enclave;
    let session = d
        .security
        .as_ref()
        .and_then(|s| s.enclave.as_ref())
        .ok_or("missing session enclave")?;
    let t = d.trajectory().ok_or("missing action")?;
    let supervisor = d.supervisor.as_ref().ok_or("missing supervisor")?;
    let fault = d.fault_topic.as_ref().ok_or("missing fault topic")?;
    let motor = &t.motor_topic;
    let controller = &t.controller;
    let action = &t.action;
    for s in [
        issuer, session, supervisor, fault, motor, controller, action,
    ] {
        if !s.starts_with('/')
            || !s
                .bytes()
                .all(|b| b.is_ascii_alphanumeric() || b"_/".contains(&b))
        {
            return Err("expected literal ROS names".into());
        }
    }
    Ok(format!(
        r#"<policy version="0.2.0">
  <enclaves>
    <enclave path="{session}">
      <profiles><profile ns="/" node="hard_session">
        <topics publish="ALLOW"><topic>/rosout</topic><topic>/parameter_events</topic></topics>
        <topics subscribe="ALLOW"><topic>/parameter_events</topic>
          <topic>{supervisor}</topic><topic>{fault}</topic>
          <topic>{motor}</topic><topic>{controller}/controller_state</topic>
          <topic>{action}/_action/status</topic>
        </topics>
        <actions call="ALLOW"><action>{action}</action></actions>
      </profile></profiles>
    </enclave>
    <enclave path="{issuer}">
      <profiles><profile ns="/" node="hard_authority">
        <topics publish="ALLOW">
          <topic>/rosout</topic><topic>/parameter_events</topic><topic>{supervisor}</topic>
        </topics>
      </profile></profiles>
    </enclave>
  </enclaves>
</policy>"#
    ))
}
