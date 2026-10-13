//! Tests for the `scenario-weaver` binary (`src/main.rs`).
//!
//! The library tests cannot reach what only the CLI does: the flag handling
//! (`--adversarial`, `--optimize`, `-n`, `--seed`), the file names in the output
//! directory, and the `<LogicFile>` that the written `.xosc` has but
//! `export_scenario_to_xosc` does not.
//!
//! The binary path comes from `CARGO_BIN_EXE_<name>`:
//! <https://doc.rust-lang.org/cargo/reference/environment-variables.html>
//! (section "Environment variables Cargo sets for crates").

mod common;

use std::path::Path;
use std::process::{Command, Output};

use serde_json::Value;
use tempfile::TempDir;

/// Run the binary with `-i <example> -o <out>` followed by `extra`.
fn run_cli(example: &str, out: &Path, extra: &[&str]) -> Output {
    Command::new(env!("CARGO_BIN_EXE_scenario-weaver"))
        .arg("-i")
        .arg(common::example_path(example))
        .arg("-o")
        .arg(out)
        .args(extra)
        .output()
        .expect("the scenario-weaver binary starts")
}

/// Like `run_cli`, but the exit code must be 0.
fn run_cli_ok(example: &str, out: &Path, extra: &[&str]) {
    let output = run_cli(example, out, extra);
    assert!(
        output.status.success(),
        "scenario-weaver {extra:?} failed: {}\nstderr: {}",
        output.status,
        String::from_utf8_lossy(&output.stderr)
    );
}

fn read_json(path: &Path) -> Value {
    let text = std::fs::read_to_string(path).unwrap_or_else(|e| panic!("{}: {e}", path.display()));
    serde_json::from_str(&text).unwrap_or_else(|e| panic!("{}: {e}", path.display()))
}

/// The scenario JSON without the random `scenario_id`.
fn read_scenario_json(path: &Path) -> Value {
    let mut json = read_json(path);
    json.as_object_mut()
        .expect("scenario JSON is an object")
        .remove("scenario_id")
        .expect("scenario JSON has scenario_id");
    json
}

fn validation_f64(json: &Value, key: &str) -> f64 {
    json["validation"][key]
        .as_f64()
        .unwrap_or_else(|| panic!("validation.{key} is a number: {json}"))
}

#[test]
fn single_scenario_writes_six_files_and_xosc_points_to_xodr() {
    let out = TempDir::new().expect("temp dir");
    run_cli_ok("pedestrian_crossing.yaml", out.path(), &["-n", "1"]);

    for ext in ["json", "xosc", "xodr", "svg", "gif", "ol.json"] {
        let path = out.path().join(format!("scenario.{ext}"));
        let len = std::fs::metadata(&path)
            .unwrap_or_else(|e| panic!("{}: {e}", path.display()))
            .len();
        assert!(len > 0, "{} is empty", path.display());
    }

    let xosc = std::fs::read_to_string(out.path().join("scenario.xosc")).expect("xosc is text");
    common::artifacts::validate_against_xsd(&xosc, "cli scenario.xosc")
        .unwrap_or_else(|e| panic!("{e}"));

    let doc = logic_file_path(&xosc);
    assert_eq!(
        doc, "scenario.xodr",
        "<LogicFile filepath> in scenario.xosc"
    );
}

/// The `filepath` attribute of the one `<LogicFile>` element.
fn logic_file_path(xml: &str) -> String {
    use quick_xml::events::Event;
    let mut reader = quick_xml::Reader::from_str(xml);
    loop {
        match reader.read_event().expect("xosc is well-formed XML") {
            Event::Empty(e) | Event::Start(e) if e.name().as_ref() == "LogicFile" => {
                let attr = e
                    .try_get_attribute("filepath")
                    .expect("attribute is well-formed")
                    .expect("<LogicFile> has filepath");
                return attr
                    .normalized_value(quick_xml::XmlVersion::Implicit1_0)
                    .expect("attribute text")
                    .into_owned();
            }
            Event::Eof => panic!("no <LogicFile> element in the xosc"),
            _ => {}
        }
    }
}

#[test]
fn seed_controls_a_multi_scenario_batch() {
    let run = |seed: &str| {
        let out = TempDir::new().expect("temp dir");
        run_cli_ok(
            "pedestrian_crossing.yaml",
            out.path(),
            &["-n", "2", "--seed", seed],
        );
        for ext in ["json", "xosc", "xodr", "svg", "gif", "ol.json"] {
            for i in 0..2 {
                let path = out.path().join(format!("scenario_{i}.{ext}"));
                assert!(path.is_file(), "missing {}", path.display());
            }
        }
        assert!(
            !out.path().join("scenario.json").exists(),
            "a batch must not write the single-scenario name"
        );
        (0..2)
            .map(|i| read_scenario_json(&out.path().join(format!("scenario_{i}.json"))))
            .collect::<Vec<_>>()
    };

    let first = run("1");
    assert_eq!(first, run("1"), "the same seed must give the same batch");
    assert_ne!(
        first,
        run("2"),
        "a different seed must give a different batch"
    );
}

#[test]
fn adversarial_flag_violates_the_constraints_the_spec_enforces() {
    // `unsafe_following` enforces min_ttc 3.0 s and min_distance 5.0 m.
    let (min_ttc, min_distance) = (3.0, 5.0);

    let plain = TempDir::new().expect("temp dir");
    run_cli_ok("unsafe_following.yaml", plain.path(), &["-n", "1"]);
    let plain = read_json(&plain.path().join("scenario.json"));
    assert!(
        validation_f64(&plain, "min_distance") >= min_distance,
        "without --adversarial the distance bound holds: {}",
        plain["validation"]
    );

    let adversarial = TempDir::new().expect("temp dir");
    run_cli_ok(
        "unsafe_following.yaml",
        adversarial.path(),
        &["-n", "1", "--adversarial"],
    );
    let adversarial = read_json(&adversarial.path().join("scenario.json"));
    assert!(
        validation_f64(&adversarial, "min_distance") < min_distance,
        "--adversarial must break min_distance: {}",
        adversarial["validation"]
    );
    assert!(
        validation_f64(&adversarial, "min_ttc") < min_ttc,
        "--adversarial must break min_ttc: {}",
        adversarial["validation"]
    );
}

#[test]
fn optimize_flag_sets_the_optimization_target() {
    let out = TempDir::new().expect("temp dir");
    run_cli_ok(
        "pedestrian_crossing.yaml",
        out.path(),
        &["-n", "1", "--optimize", "min-ttc"],
    );
    let json = read_json(&out.path().join("scenario.json"));
    assert_eq!(
        json["optimization"]["target"], "MinimizeTtc",
        "{}",
        json["optimization"]
    );
}

#[test]
fn missing_input_file_fails_and_names_the_path() {
    let out = TempDir::new().expect("temp dir");
    let missing = out.path().join("no_such_spec.yaml");
    let output = Command::new(env!("CARGO_BIN_EXE_scenario-weaver"))
        .arg("-i")
        .arg(&missing)
        .arg("-o")
        .arg(out.path())
        .output()
        .expect("the scenario-weaver binary starts");

    assert!(!output.status.success(), "a missing input must fail");
    let stderr = String::from_utf8_lossy(&output.stderr);
    assert!(
        stderr.contains(missing.to_str().expect("UTF-8 path")),
        "stderr must name the path: {stderr}"
    );
}
