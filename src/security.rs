//! Declarative ROS security. Parsing never touches the keystore.
use serde::Serialize;
use std::collections::BTreeMap;

#[derive(Debug, PartialEq, Serialize)]
pub struct Security {
    pub mode: String,
    pub keystore: Option<String>,
    pub enclave: Option<String>,
}
#[derive(Debug, PartialEq, Serialize)]
pub struct Authority {
    pub provider: String,
    pub enclave: String,
    pub timeout_ms: u32,
    pub require: [&'static str; 2],
    pub on_lost: &'static str,
}
#[derive(Default)]
pub(crate) struct Fields(BTreeMap<String, String>);
impl Fields {
    pub fn add(&mut self, words: &[&str]) -> Result<(), &'static str> {
        let (key, val) = match words {
            ["require", v @ ("occupancy" | "onsite")] => (*v, "required"),
            ["on", "lost", "cancel"] => ("on_lost", "cancel"),
            [
                k @ ("mode" | "keystore" | "enclave" | "provider" | "timeout"),
                v,
            ] => (*k, *v),
            _ => return Err("invalid security or authority declaration"),
        };
        if self.0.insert(key.into(), val.into()).is_some() {
            return Err("duplicate security or authority field");
        }
        Ok(())
    }
    fn enclave(&mut self) -> Result<String, &'static str> {
        self.0
            .remove("enclave")
            .filter(|s| s.starts_with('/') && s[1..].split('/').all(super::identifier))
            .ok_or("expected absolute ROS enclave")
    }
    pub fn security(mut self) -> Result<Security, &'static str> {
        let mode = self.0.remove("mode").ok_or("missing security mode")?;
        let (keystore, enclave) = match mode.as_str() {
            "disabled" => (None, None),
            "enforce" | "permissive" => {
                let path = self
                    .0
                    .remove("keystore")
                    .filter(|s| {
                        s.starts_with('/')
                            && s[1..].split('/').all(|p| {
                                !matches!(p, "" | "." | "..")
                                    && p.bytes()
                                        .all(|b| b.is_ascii_alphanumeric() || b"_-.".contains(&b))
                            })
                    })
                    .ok_or("expected absolute keystore path")?;
                (Some(path), Some(self.enclave()?))
            }
            _ => return Err("expected disabled, permissive or enforce"),
        };
        if !self.0.is_empty() {
            return Err("unexpected security field");
        }
        Ok(Security {
            mode,
            keystore,
            enclave,
        })
    }
    pub fn authority(mut self) -> Result<Authority, &'static str> {
        let enclave = self.enclave()?;
        let timeout_ms = self
            .0
            .remove("timeout")
            .and_then(|s| s.strip_suffix("ms")?.parse::<u32>().ok())
            .filter(|t| *t == 150)
            .ok_or("console authority requires timeout 150ms")?;
        if self.0.remove("provider").as_deref() != Some("console")
            || self.0.remove("occupancy").is_none()
            || self.0.remove("onsite").is_none()
            || self.0.remove("on_lost").is_none()
            || !self.0.is_empty()
        {
            return Err(
                "expected provider console, require occupancy, require onsite and on lost cancel",
            );
        }
        Ok(Authority {
            provider: "console".into(),
            enclave,
            timeout_ms,
            require: ["occupancy", "onsite"],
            on_lost: "cancel",
        })
    }
}
