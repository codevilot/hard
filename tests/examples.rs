use std::{fs, path::Path};

fn check_definitions(dir: &Path) -> usize {
    let mut count = 0;
    for entry in fs::read_dir(dir).unwrap() {
        let entry = entry.unwrap();
        let path = entry.path();
        if entry.file_type().unwrap().is_dir() {
            count += check_definitions(&path);
        } else if path.extension().is_some_and(|ext| ext == "hard") {
            let output = std::process::Command::new(env!("CARGO_BIN_EXE_hard"))
                .arg("expand")
                .arg(&path)
                .output()
                .unwrap();
            assert!(
                output.status.success(),
                "{}: {}",
                path.display(),
                String::from_utf8_lossy(&output.stderr)
            );
            let text = String::from_utf8(output.stdout).unwrap();
            hard::parse(&text).unwrap_or_else(|error| panic!("{}: {error}", path.display()));
            count += 1;
        }
    }
    count
}

#[test]
fn every_example_parses_without_loading_a_provider() {
    let examples = Path::new(env!("CARGO_MANIFEST_DIR")).join("examples");
    assert!(check_definitions(&examples) > 0, "no HARD examples found");
}
