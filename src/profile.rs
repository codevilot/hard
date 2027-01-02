//! Expand one explicitly selected, non-recursive profile before normal validation.
use std::{collections::BTreeMap, fs, path::Path};

fn read(path: &Path) -> Result<String, String> {
    super::bounded(
        fs::File::open(path).map_err(|e| format!("{}: {e}", path.display()))?,
        65536,
    )
}
fn code(line: &str) -> &str {
    line.split('#').next().unwrap_or("").trim()
}
fn identifier(name: &str) -> bool {
    !name.is_empty()
        && name.len() <= 64
        && name.bytes().all(|b| b.is_ascii_alphanumeric() || b == b'_')
}

pub fn load(path: &Path, profile: Option<&str>) -> Result<String, String> {
    let text = read(path)?;
    let mut lines = text.lines().map(code).filter(|s| !s.is_empty());
    let version = lines.next();
    if !lines
        .clone()
        .next()
        .is_some_and(|s| matches!(s.split_whitespace().next(), Some("profile" | "define")))
    {
        if profile.is_some() {
            return Err("expected a profile document".into());
        }
        return Ok(text);
    }
    if version != Some("hard 0.0.1") {
        return Err("expected hard 0.0.1".into());
    }
    let mut profiles = BTreeMap::new();
    let mut definitions = BTreeMap::new();
    while let Some(header) = lines.next() {
        let (kind, rest) = header.split_once(' ').ok_or("expected profile or define")?;
        let blocks = match kind {
            "define" => &mut definitions,
            "profile" => &mut profiles,
            _ => return Err("expected profile or define".into()),
        };
        let name = rest
            .strip_suffix(" {")
            .filter(|s| identifier(s))
            .ok_or("expected profile NAME { or define NAME {")?;
        let mut body = Vec::new();
        let mut depth = 1;
        for line in lines.by_ref() {
            if line.ends_with(" {") {
                depth += 1;
            }
            if line == "}" {
                depth -= 1;
                if depth == 0 {
                    break;
                }
            }
            if line.starts_with("define ")
                || line.starts_with("profile ")
                || (kind == "define" && line.starts_with("..."))
            {
                return Err("nested declarations and recursive spreads are disabled".into());
            }
            body.push(line);
        }
        if depth != 0 || body.is_empty() || blocks.insert(name, body).is_some() {
            return Err(format!("unclosed, empty or duplicate {kind} {name}"));
        }
    }
    if !profiles.contains_key("default") {
        return Err("missing default profile".into());
    }
    let name = profile.unwrap_or("default");
    let body = profiles
        .get(name)
        .ok_or_else(|| format!("unknown profile {name}"))?;
    let root = path.parent().ok_or("missing profile root")?.join("parts");
    let mut output = String::from("hard 0.0.1\n");
    let mut seen = std::collections::BTreeSet::new();
    for &line in body {
        if let Some(key) = line.strip_prefix("...").filter(|key| identifier(key)) {
            if !seen.insert(key) || seen.len() > 32 {
                return Err("duplicate or excessive profile parts".into());
            }
            for row in definitions
                .get(key)
                .ok_or_else(|| format!("unknown definition {key}"))?
            {
                output.push_str(row);
                output.push('\n');
            }
        } else if line.starts_with("...") {
            let part = line
                .strip_prefix("...[\"parts/")
                .and_then(|v| v.strip_suffix(".inc\"]"))
                .filter(|v| identifier(v))
                .ok_or("expected ...[\"parts/NAME.inc\"]")?;
            if !seen.insert(part) || seen.len() > 32 {
                return Err("duplicate or excessive profile parts".into());
            }
            let file = root.join(format!("{part}.inc"));
            if root.is_symlink() || file.is_symlink() || !file.is_file() {
                return Err(format!("expected regular local part {part}"));
            }
            let text = read(&file)?;
            let mut depth = 0;
            for row in text.lines().map(code).filter(|s| !s.is_empty()) {
                if row.starts_with("define ")
                    || row.starts_with("...")
                    || row.starts_with("profile ")
                {
                    return Err("nested profile expansion is disabled".into());
                }
                if row.ends_with(" {") {
                    depth += 1;
                }
                if row == "}" {
                    depth -= 1;
                    if depth < 0 {
                        return Err("part closes enclosing block".into());
                    }
                }
                output.push_str(row);
                output.push('\n');
            }
            if depth != 0 {
                return Err("unbalanced profile part".into());
            }
        } else {
            output.push_str(line);
            output.push('\n');
        }
        if output.len() > 65536 {
            return Err("expanded definition too large".into());
        }
    }
    Ok(output)
}
