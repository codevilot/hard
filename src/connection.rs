//! Connection-only C++ bindings. No motor, observation or controller permissions.
use crate::{Device, Diagnostic, Source, identifier};
use std::collections::BTreeMap;

#[derive(Debug, PartialEq, serde::Serialize)]
pub struct Connection {
    pub alias: String,
    pub library: String,
    pub cpp: BTreeMap<String, String>,
}

fn qualified(s: &str) -> bool {
    s.split("::").all(identifier)
}

fn class(s: &str) -> bool {
    match s.split_once('<') {
        None => qualified(s),
        Some((name, params)) => {
            qualified(name)
                && params
                    .strip_suffix('>')
                    .is_some_and(|p| p.split(',').all(qualified))
        }
    }
}

fn header(s: &str) -> bool {
    (s.ends_with(".h") || s.ends_with(".hpp"))
        && s.split('/').all(|p| {
            !p.is_empty()
                && !p.starts_with('.')
                && p.bytes()
                    .all(|b| b.is_ascii_alphanumeric() || matches!(b, b'.' | b'-' | b'_'))
        })
}

pub(crate) fn parse(text: &str) -> Result<Device, Diagnostic> {
    let lines: Vec<_> = text
        .lines()
        .enumerate()
        .filter_map(|(n, line)| {
            let words: Vec<_> = line.split('#').next()?.split_ascii_whitespace().collect();
            (!words.is_empty()).then_some((n + 1, words))
        })
        .collect();
    let error = |line, msg: &str| Diagnostic {
        line,
        message: msg.into(),
    };
    let start = if lines
        .get(1)
        .is_some_and(|(_, w)| w.first() == Some(&"requires"))
    {
        3
    } else {
        2
    };
    let (line, head) = lines
        .get(start)
        .ok_or_else(|| error(1, "expected library"))?;
    let ["library", alias, file, "{"] = head.as_slice() else {
        return Err(error(*line, "connection requires a single library"));
    };
    let library = file
        .strip_prefix('"')
        .and_then(|s| s.strip_suffix('"'))
        .filter(|s| {
            s.ends_with(".so")
                && !s.starts_with('.')
                && s.bytes()
                    .all(|b| b.is_ascii_alphanumeric() || matches!(b, b'.' | b'-' | b'_'))
        })
        .ok_or_else(|| error(*line, "expected quoted SDK library basename"))?;
    if !identifier(alias)
        || lines.len() < start + 4
        || !lines.iter().rev().take(2).all(|(_, w)| w == &["}"])
    {
        return Err(error(*line, "invalid connection library or closing braces"));
    }
    let mut cpp = BTreeMap::new();
    for (n, words) in &lines[start + 1..lines.len() - 2] {
        let ["cpp", key, value] = words.as_slice() else {
            return Err(error(*n, "expected cpp ROLE VALUE"));
        };
        let valid = match *key {
            "header" | "include" => header(value),
            "class" => class(value),
            "factory" | "connect" | "status" | "disconnect" => identifier(value),
            "ownership" => matches!(*value, "direct" | "shared" | "unique"),
            "cleanup" => matches!(*value, "after_attempt" | "after_success"),
            _ => false,
        };
        if !valid || value.len() > 256 || cpp.insert(key.to_string(), value.to_string()).is_some() {
            return Err(error(*n, "invalid or duplicate connection mapping"));
        }
    }
    for key in [
        "header",
        "class",
        "ownership",
        "connect",
        "status",
        "disconnect",
        "cleanup",
    ] {
        if !cpp.contains_key(key) {
            return Err(error(*line, &format!("missing cpp {key}")));
        }
    }
    if (cpp["ownership"] == "direct") == cpp.contains_key("factory") {
        return Err(error(
            *line,
            "only shared and unique ownership require a factory",
        ));
    }
    let mut methods = std::collections::BTreeSet::new();
    for k in ["factory", "connect", "status", "disconnect"] {
        if let Some(m) = cpp.get(k)
            && !methods.insert(m)
        {
            return Err(error(*line, "connection methods must be distinct"));
        }
    }
    let mut envelope = lines[..start]
        .iter()
        .map(|(_, w)| w.join(" "))
        .collect::<Vec<_>>()
        .join("\n");
    envelope.push_str("\n}");
    let plan = Connection {
        alias: alias.to_string(),
        library: library.to_string(),
        cpp,
    };
    crate::parse_with_source(
        &envelope,
        Some(Source::Connection {
            plan: Box::new(plan),
        }),
    )
}
