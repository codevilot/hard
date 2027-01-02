//! Compile a read-only ShareIO plan. The robot owns role-to-serial bindings.
use serde_json::{Value, json};
use std::collections::BTreeSet;

pub fn plan(text: &str) -> Result<Value, String> {
    let rows: Vec<_> = text
        .lines()
        .filter(|r| !r.trim().is_empty())
        .map(|s| s.split_ascii_whitespace().collect::<Vec<_>>())
        .collect();
    let lines: Vec<_> = rows.iter().map(Vec::as_slice).collect();
    if lines.get(3).is_some_and(|r| r.first() == Some(&"runtime")) {
        return cameras(&lines);
    }
    let [
        ["hard", "0.0.1"],
        ["requires", "runtime", "0.3.0"],
        ["device", "cameras", "{"],
        ["source", "shareio", "rectified", format, "640", "480"],
        ["encode", "jpeg", quality],
        routes @ ..,
        ["}"],
    ] = lines.as_slice()
    else {
        return Err("invalid ShareIO camera profile".into());
    };
    if !matches!(*format, "bgra" | "ycbcr") {
        return Err("unsupported camera format".into());
    }
    let quality = quality
        .parse::<u8>()
        .ok()
        .filter(|n| (1..=95).contains(n))
        .ok_or("expected quality 1..95")?;
    if !(1..=4).contains(&routes.len()) {
        return Err("expected 1..4 camera routes".into());
    }
    let mut names = BTreeSet::new();
    let mut streams = vec![];
    for row in routes {
        let route = match *row {
            ["publish", role, "sensor_msgs/CompressedImage", topic, rate] => vec![
                "publish",
                role,
                "slot",
                "sensor_msgs/CompressedImage",
                topic,
                rate,
            ],
            _ => row.to_vec(),
        };
        let [
            "publish",
            role,
            model,
            "sensor_msgs/CompressedImage",
            topic,
            rate,
        ] = route.as_slice()
        else {
            return Err("invalid camera publication".into());
        };
        if !matches!(*model, "d405" | "zedm" | "slot")
            || role.len() > 64
            || !role.starts_with(|c: char| c.is_ascii_alphabetic())
            || !role.bytes().all(|c| c.is_ascii_alphanumeric() || c == b'_')
            || !names.insert(*role)
            || *topic != format!("/sensors/camera/{role}/rgb/image_rect/compressed")
        {
            return Err("invalid camera model, role or topic".into());
        }
        let hz = rate
            .strip_suffix("hz")
            .and_then(|v| v.parse::<u8>().ok())
            .filter(|v| (1..=30).contains(v))
            .ok_or("expected 1..30hz")?;
        streams.push(json!({"role":role,"model":model,"topic":topic,"hz":hz,"quality":quality}));
    }
    Ok(json!({"schema":"shareio-rectified-v1","format":format,"streams":streams}))
}

#[test]
fn limited_preview() {
    let text = "hard 0.0.1\nrequires runtime 0.3.0\ndevice cameras {\nsource shareio rectified bgra 640 480\nencode jpeg 80\npublish hand d405 sensor_msgs/CompressedImage /sensors/camera/hand/rgb/image_rect/compressed 15hz\n}";
    assert_eq!(plan(text).unwrap()["streams"][0]["hz"], 15);
    assert_eq!(
        plan(&text.replace("hand d405", "hand").replace("bgra", "ycbcr")).unwrap()["streams"][0]["model"],
        "slot"
    );
    for bad in [
        text.replace("15hz", "31hz"),
        text.replace("/hand/", "/other/"),
        text.replace("jpeg 80", "jpeg 0"),
        text.replace("rectified", "raw"),
        text.replace("d405", "unknown"),
        text.replace('}', &format!("{}\n}}", text.lines().nth(5).unwrap())),
    ] {
        assert!(plan(&bad).is_err());
    }
}
fn cameras(rows: &[&[&str]]) -> Result<Value, String> {
    let [
        ["hard", "0.0.1"],
        ["requires", "runtime", "0.3.0"],
        ["device", "cameras", "{"],
        ["runtime", "shareio", "{"],
        ["start", "on", "demand"],
        ["stop", "when", "idle"],
        ["recovery", "auto"],
        ["}"],
        body @ ..,
        ["}"],
    ] = rows
    else {
        return Err("expected on-demand ShareIO runtime".into());
    };
    let mut body = body;
    let mut names = BTreeSet::new();
    let mut streams = Vec::new();
    while let [first, rest @ ..] = body {
        let ["camera", role, "{"] = *first else {
            return Err("expected camera ROLE {".into());
        };
        if role.len() > 64
            || !role.starts_with(|c: char| c.is_ascii_alphabetic())
            || !role.bytes().all(|b| b.is_ascii_alphanumeric() || b == b'_')
            || !names.insert(*role)
            || names.len() > 4
        {
            return Err(format!("invalid or duplicate camera {role}"));
        }
        let end = rest
            .iter()
            .position(|r| *r == ["}"])
            .ok_or("unclosed camera")?;
        let mut keys = BTreeSet::new();
        let (mut width, mut height, mut hz, mut quality) = (0u16, 0u16, 15u8, 80u8);
        let mut stereo = false;
        let mut factory = false;
        let mut angle = None;
        let mut fallback = false;
        let mut crop = "none";
        let mut encoder = "auto";
        for row in &rest[..end] {
            if !keys.insert(row[0]) {
                return Err(format!("{role}: repeated {}", row[0]));
            }
            match *row {
                ["resolution", "native"] | ["fov", "native"] | ["calibration", "auto"] => (),
                ["projection", "factory"] => factory = true,
                ["rectification", "stereo"] => stereo = true,
                ["resolution", w, h] => {
                    width = w.parse().map_err(|_| "invalid width")?;
                    height = h.parse().map_err(|_| "invalid height")?;
                    if !(160..=1280).contains(&width)
                        || !(120..=720).contains(&height)
                        || !width.is_multiple_of(2)
                        || !height.is_multiple_of(2)
                    {
                        return Err("expected even dimensions 160..1280 by 120..720".into());
                    }
                }
                ["fov", "horizontal", v] | ["fov", "horizontal", v, "fallback", "native"] => {
                    fallback = row.len() == 5;
                    angle = Some(
                        v.parse::<f64>()
                            .ok()
                            .filter(|n| (10.0..=140.0).contains(n))
                            .ok_or("invalid FOV")?,
                    )
                }
                ["crop", mode @ ("none" | "center")] => crop = mode,
                ["encoder", mode @ ("auto" | "cpu")] => encoder = mode,
                ["fps", v] => {
                    hz = v
                        .parse()
                        .ok()
                        .filter(|n| (1..=30).contains(n))
                        .ok_or("fps must be 1..30")?
                }
                ["quality", v] => {
                    quality = v
                        .parse()
                        .ok()
                        .filter(|n| (1..=95).contains(n))
                        .ok_or("quality must be 1..95")?
                }
                _ => return Err(format!("{role}: invalid {}", row.join(" "))),
            }
        }
        if factory != stereo || (stereo && (width == 0 || keys.contains("fov") || crop != "none")) {
            return Err("projection factory requires rectification stereo, explicit dimensions, no FOV or center crop".into());
        }
        if angle.is_some() && crop != "none" {
            return Err("choose horizontal FOV or center crop".into());
        }
        streams.push(
            json!({"role":role,"width":width,"height":height,"hz":hz,"quality":quality,
            "stereo":stereo,"horizontal_deg":angle,"fallback_native":fallback,"center_crop":crop=="center","encoder":encoder,
            "topic":format!("/sensors/camera/{role}/rgb/image_rect/compressed")}),
        );
        body = &rest[end + 1..];
    }
    if streams.is_empty() {
        return Err("missing camera".into());
    }
    let version = if streams.iter().any(|r| r["stereo"] == true) {
        "shareio-rectified-v3"
    } else {
        "shareio-rectified-v2"
    };
    Ok(json!({"schema":version,"format":"ycbcr","runtime":"shareio","streams":streams}))
}

#[test]
fn camera_options() {
    let text = "hard 0.0.1\nrequires runtime 0.3.0\ndevice cameras {\nruntime shareio {\nstart on demand\nstop when idle\nrecovery auto\n}\ncamera face {\nresolution 672 376\nfov horizontal 90\nfps 30\nencoder auto\n}\n}";
    let r = &plan(text).unwrap()["streams"][0];
    assert_eq!(r["horizontal_deg"], 90.);
    assert_eq!(r["width"], 672);
    let pair = text.replace(
        "fov horizontal 90",
        "projection factory\nrectification stereo",
    );
    assert_eq!(plan(&pair).unwrap()["schema"], "shareio-rectified-v3");
    assert_eq!(plan(&pair).unwrap()["streams"][0]["stereo"], true);
    for bad in [
        "projection factory",
        "rectification stereo",
        "projection factory\nrectification stereo\nfov horizontal 90",
        "projection factory\nrectification stereo\ncrop center",
    ] {
        assert!(plan(&text.replace("fov horizontal 90", bad)).is_err());
    }
    for bad in [
        "fps 31",
        "fps 0",
        "fps 2\nfps 3",
        "crop center",
        "encoder not_an_encoder",
        "calibration off",
    ] {
        assert!(plan(&text.replace("fps 30", bad)).is_err());
    }
    assert!(plan(&text.replace("672", "671")).is_err());
    assert!(plan(&text.replace("90", "NaN")).is_err());
}
