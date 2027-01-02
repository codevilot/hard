//! Build-time URDF expansion. Never follow mesh URIs or execute xacro.
use roxmltree::Node;
use std::{
    collections::{BTreeMap, BTreeSet},
    ffi::OsString,
    path::Path,
};

fn attr<'a>(n: Node<'a, '_>, key: &str) -> Result<&'a str, String> {
    n.attribute(key)
        .filter(|s| !s.is_empty())
        .ok_or_else(|| format!("missing {key} at byte {}", n.range().start))
}
fn child<'a, 'b>(n: Node<'a, 'b>, tag: &str) -> Result<Node<'a, 'b>, String> {
    let mut it = n.children().filter(|x| x.has_tag_name(tag));
    let value = it.next().ok_or_else(|| format!("missing {tag}"))?;
    if it.next().is_some() {
        return Err(format!("duplicate {tag}"));
    }
    Ok(value)
}
fn resolve(text: &str, xml: &str) -> Result<String, String> {
    let doc = roxmltree::Document::parse(xml).map_err(|e| e.to_string())?;
    let root = doc.root_element();
    if !root.has_tag_name("robot") {
        return Err("expected URDF robot".into());
    }
    let mut links = BTreeSet::new();
    for n in root.children().filter(|n| n.has_tag_name("link")) {
        if !links.insert(attr(n, "name")?) {
            return Err("duplicate link".into());
        }
    }
    let mut parent = BTreeMap::new();
    let mut names = BTreeSet::new();
    let mut angular = BTreeMap::new();
    let mut order = Vec::new();
    for n in root.children().filter(|n| n.has_tag_name("joint")) {
        let name = attr(n, "name")?;
        let a = attr(child(n, "parent")?, "link")?;
        let b = attr(child(n, "child")?, "link")?;
        if !names.insert(name)
            || !links.contains(a)
            || !links.contains(b)
            || parent.insert(b, (a, name)).is_some()
        {
            return Err(format!("invalid or duplicate joint {name}"));
        }
        match attr(n, "type")? {
            "revolute" | "continuous" => {
                if !n.children().any(|x| x.has_tag_name("mimic")) {
                    if !name
                        .bytes()
                        .all(|b| b.is_ascii_alphanumeric() || matches!(b, b'_' | b'-'))
                    {
                        return Err("unsupported URDF joint name".into());
                    }
                    angular.insert(name, n);
                    order.push(name);
                }
            }
            "fixed" | "prismatic" | "floating" | "planar" => (),
            _ => return Err(format!("unknown type on {name}")),
        }
    }
    if links.len() != parent.len() + 1 {
        return Err("expected one root link".into());
    }
    let mut seen = BTreeSet::new();
    for &start in &links {
        let mut path = BTreeSet::new();
        let mut tip = start;
        while !seen.contains(tip) {
            if !path.insert(tip) {
                return Err("cycle in URDF".into());
            }
            let Some(&(up, _)) = parent.get(tip) else {
                break;
            };
            tip = up;
        }
        seen.extend(path);
    }
    let mut mapped = Vec::new();
    for line in text.lines() {
        let t = line
            .split('#')
            .next()
            .unwrap()
            .split_whitespace()
            .collect::<Vec<_>>();
        if let ["map", "joint", joint, "to", "sdk", id] = t.as_slice() {
            mapped.push((*joint, *id));
        }
    }
    if mapped.len() > hard::LIMIT {
        return Err("excessive SDK mappings".into());
    }
    let mut groups = BTreeMap::new();
    let mut output = String::new();
    let mut expanded = false;
    for (i, line) in text.lines().enumerate() {
        let t = line
            .split('#')
            .next()
            .unwrap()
            .split_whitespace()
            .collect::<Vec<_>>();
        let mut selected = Vec::new();
        match t.as_slice() {
            ["model", "urdf", _] => continue,
            ["observe", "c.channel", lib, symbol] if !mapped.is_empty() => {
                let ids = mapped
                    .iter()
                    .map(|(_, id)| *id)
                    .collect::<Vec<_>>()
                    .join(" ");
                output.push_str(&format!("    observe c.channel {lib} {symbol} {ids}\n"));
                continue;
            }
            ["map", "joint", joint, "to", "sdk", _] => {
                output.push_str(&format!("    joint {joint}\n"));
                continue;
            }
            ["group", id, selector @ ..] => {
                if groups.len() >= 64 {
                    return Err("too many model groups".into());
                }
                let mut joints = Vec::new();
                match selector {
                    ["chain", base, "to", end] => {
                        let mut tip = *end;
                        while tip != *base {
                            let &(up, name) = parent
                                .get(tip)
                                .ok_or_else(|| format!("no chain from {base} to {end}"))?;
                            if angular.contains_key(name) {
                                joints.push(name)
                            }
                            tip = up;
                        }
                        joints.reverse();
                    }
                    ["match", pattern] => {
                        let p = pattern
                            .strip_prefix('"')
                            .and_then(|s| s.strip_suffix('"'))
                            .and_then(|s| s.strip_suffix('*'))
                            .filter(|s| !s.contains('*'))
                            .ok_or("expected quoted prefix*")?;
                        joints.extend(order.iter().copied().filter(|s| s.starts_with(p)));
                    }
                    _ => return Err(format!("invalid group at line {}", i + 1)),
                }
                if joints.len() > hard::LIMIT {
                    return Err("too many joints in group".into());
                }
                if joints.is_empty() || groups.insert(*id, joints).is_some() {
                    return Err(format!("empty or duplicate group {id}"));
                }
                continue;
            }
            ["axes", "from", "groups", ids @ ..] if !ids.is_empty() => {
                for id in ids {
                    for joint in groups
                        .get(id)
                        .ok_or_else(|| format!("unknown group {id}"))?
                    {
                        let n = angular[joint];
                        if attr(n, "type")? != "revolute" {
                            return Err(format!("expected bounded revolute axis {joint}"));
                        }
                        let limit = child(n, "limit")?;
                        let mut bounds = [0.; 3];
                        for (b, key) in bounds.iter_mut().zip(["lower", "upper", "velocity"]) {
                            *b = attr(limit, key)?
                                .parse::<f64>()
                                .ok()
                                .filter(|v| v.is_finite())
                                .ok_or_else(|| format!("invalid {key} for {joint}"))?;
                        }
                        let [lo, hi, v] = bounds;
                        if lo >= hi || v <= 0. {
                            return Err(format!("invalid limits for {joint}"));
                        }
                        let initial = 0.0_f64.clamp(lo, hi);
                        output.push_str(&format!(
                            "        axis {id} {joint} {initial} {lo} {hi} {v}\n"
                        ));
                        if output.len() > 65536 {
                            return Err("compiled definition too large".into());
                        }
                    }
                }
                continue;
            }
            ["joints", "from", "model"] => selected.extend_from_slice(&order),
            ["observe", "groups", ids @ ..] if !ids.is_empty() => {
                for id in ids {
                    if selected.len() + groups.get(id).map_or(0, Vec::len) > hard::LIMIT {
                        return Err("excessive model selection".into());
                    }
                    selected.extend_from_slice(
                        groups
                            .get(id)
                            .ok_or_else(|| format!("unknown group {id}"))?,
                    );
                }
            }
            _ => {
                output.push_str(line);
                output.push('\n');
                continue;
            }
        }
        expanded = true;
        if selected.is_empty() || selected.len() > hard::LIMIT {
            return Err("invalid model selection size".into());
        }
        for name in selected {
            output.push_str(&format!("    joint {name}\n"))
        }
        if output.len() > 65536 {
            return Err("compiled definition too large".into());
        }
    }
    if output.len() > 65536 {
        return Err("compiled definition too large".into());
    }
    let d = hard::parse(&output).map_err(|e| e.to_string())?;
    if !mapped.is_empty() {
        let hard::Source::Channel { ids, .. } = d.source() else {
            return Err("SDK map requires c.channel".into());
        };
        if mapped.len() != ids.len()
            || mapped
                .iter()
                .zip(ids)
                .zip(d.joints())
                .any(|(((name, id), actual), joint)| *name != joint || *id != actual.to_string())
        {
            return Err("inconsistent SDK map".into());
        }
    }
    for name in d.joints() {
        if !angular.contains_key(name.as_str()) {
            return Err(format!("{name} is not an independent angular joint"));
        }
    }
    if expanded
        && !matches!(
            d.source(),
            hard::Source::Ros { .. }
                | hard::Source::Stdin
                | hard::Source::Tcp { .. }
                | hard::Source::Udp { .. }
        )
    {
        return Err("positional SDKs require explicit joint order".into());
    }
    if let Some(test) = &d.roundtrip {
        for a in &test.axes {
            let n = angular[a.joint.as_str()];
            let limit = child(n, "limit")?;
            let bound = |key| {
                attr(limit, key)?
                    .parse::<f64>()
                    .ok()
                    .filter(|v| v.is_finite())
                    .ok_or_else(|| format!("invalid {key} for {}", a.joint))
            };
            if attr(n, "type")? != "revolute"
                || a.lower < bound("lower")?
                || a.upper > bound("upper")?
                || a.velocity > bound("velocity")?
            {
                return Err(format!("roundtrip exceeds URDF limit on {}", a.joint));
            }
        }
    }
    if let Some(m) = d.motion() {
        let n = angular[m.joint.as_str()];
        let limit = child(n, "limit")?;
        let number = |key| {
            attr(limit, key)?
                .parse::<f64>()
                .ok()
                .filter(|x| x.is_finite())
                .ok_or_else(|| format!("invalid {key}"))
        };
        if m.max_speed > number("velocity")?
            || (attr(n, "type")? == "revolute"
                && (m.lower < number("lower")? || m.upper > number("upper")?))
        {
            return Err(format!("motion exceeds URDF limit on {}", m.joint));
        }
    }
    Ok(output)
}
pub fn compile(args: &[OsString]) -> Result<(), String> {
    let (file, options) = args.split_first().ok_or("expected compile FILE")?;
    let (profile, options) = match options {
        [flag, name, rest @ ..] if flag == "--profile" => {
            (Some(name.to_str().ok_or("invalid profile")?), rest)
        }
        rest => (None, rest),
    };
    let override_path = match options {
        [] => None,
        [flag, p] if flag == "--urdf" => Some(Path::new(p)),
        _ => return Err("expected compile FILE [--profile NAME] [--urdf MODEL]".into()),
    };
    let read = |p: &Path, n| {
        super::bounded(
            std::fs::File::open(p).map_err(|e| format!("{}: {e}", p.display()))?,
            n,
        )
    };
    let file = Path::new(file);
    let text = super::profile::load(file, profile)?;
    let mut model = None;
    for line in text.lines() {
        let t = line
            .split('#')
            .next()
            .unwrap()
            .split_whitespace()
            .collect::<Vec<_>>();
        if let ["model", "urdf", name] = t.as_slice() {
            let name = name
                .strip_prefix('"')
                .and_then(|s| s.strip_suffix('"'))
                .filter(|s| s.ends_with(".urdf") && !s.contains(['/', '\\', ':']))
                .ok_or("expected a quoted local .urdf filename")?;
            if model.replace(file.with_file_name(name)).is_some() {
                return Err("duplicate model".into());
            }
        }
    }
    let path = override_path
        .or(model.as_deref())
        .ok_or("missing URDF model")?;
    let xml = read(path, 16 * 1024 * 1024)?;
    print!("{}", resolve(&text, &xml)?);
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    const XML: &str = include_str!("../examples/model/arm.urdf");
    const ARM: &str = include_str!("../examples/model/arm.hard.in");
    const SDK: &str = include_str!("../examples/model/encoder.hard.in");
    #[test]
    fn reject_motion_outside_model_limits() {
        let source = include_str!("../examples/ros2/faults.hard")
            .replace("joints axis 1..2", "joint wrist\njoint elbow")
            .replace("motion axis2", "motion elbow");
        assert!(resolve(&source, XML).is_ok());
        assert!(resolve(&source.replace("-0.5 0.5", "-2 0.5"), XML).is_err());
        assert!(
            resolve(
                &source,
                &XML.replace("velocity=\"1\"", "velocity=\"0.001\"")
            )
            .is_err()
        );
    }

    #[test]
    fn expand_and_check() {
        let checked = |text: &str| hard::parse(&resolve(text, XML).unwrap()).unwrap();
        assert_eq!(checked(ARM).joints(), ["elbow", "wrist"]);
        assert_eq!(
            checked(&ARM.replace("observe groups arm", "joints from model")).joints(),
            ["elbow", "wrist"]
        );
        assert_eq!(
            checked(&ARM.replace("chain base to follower", "match \"wr*\"")).joints(),
            ["wrist"]
        );
        let d = checked(SDK);
        assert_eq!(d.joints(), ["wrist", "elbow"]);
        assert!(matches!(d.source(),hard::Source::Channel{ids,..} if ids==&[42,7]));
        for bad in [
            SDK.replace("sdk 7", "sdk 42"),
            ARM.replace("groups arm", "groups arm arm"),
            ARM.replace("base to", "missing to"),
            ARM.replace("observe groups arm", "joint mirror"),
            ARM.replace("observe groups arm", "joint mount"),
            ARM.replace("observe groups arm", "joint unknown"),
        ] {
            assert!(resolve(&bad, XML).is_err(), "{bad}");
        }
        assert!(
            resolve(
                ARM,
                &XML.replace("parent link=\"base\"", "parent link=\"tool\"")
            )
            .is_err()
        );
    }
}
