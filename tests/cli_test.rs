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
        json["optimization"]["target"], "minimize_ttc",
        "{}",
        json["optimization"]
    );
    assert!(
        json["optimization"]["optimal_value"].is_number(),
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

/// The stdout and stderr of a run, one text. `tracing` writes the log lines to stdout.
fn all_text(output: &Output) -> String {
    format!(
        "{}{}",
        String::from_utf8_lossy(&output.stdout),
        String::from_utf8_lossy(&output.stderr)
    )
}

#[test]
fn timeout_flag_stops_a_hard_solve_with_the_solver_unknown_error() {
    let out = TempDir::new().expect("temp dir");
    let output = run_cli(
        "cut_in_left.yaml",
        out.path(),
        &["-n", "1", "--timeout", "0.001"],
    );

    assert!(!output.status.success(), "a 1 ms Z3 timeout must fail");
    let text = all_text(&output);
    assert!(
        text.contains("Z3 solver returned UNKNOWN"),
        "the error must be SolverUnknown: {text}"
    );
}

#[test]
fn batch_that_finds_fewer_scenarios_than_asked_says_so() {
    // Each start value of `cut_in_left` gets a range of 0.1. The blocking clause of a
    // scenario covers 0.5 m and 0.2 m/s around its start state, so no second scenario fits.
    let yaml = common::load_example("cut_in_left.yaml");
    let mut narrow = yaml.clone();
    for (from, to) in [
        ("position: [0.0, 55.0]", "position: [10.0, 10.1]"),
        ("initial_speed: [14.0, 16.0]", "initial_speed: [15.0, 15.1]"),
        ("position: [20.0, 80.0]", "position: [40.0, 40.1]"),
        ("initial_speed: [16.0, 20.0]", "initial_speed: [18.0, 18.1]"),
    ] {
        assert!(narrow.contains(from), "cut_in_left.yaml has `{from}`");
        narrow = narrow.replacen(from, to, 1);
    }
    let dir = TempDir::new().expect("temp dir");
    let spec_path = dir.path().join("narrow.yaml");
    std::fs::write(&spec_path, narrow).expect("write the spec");

    let out = dir.path().join("out");
    let output = Command::new(env!("CARGO_BIN_EXE_scenario-weaver"))
        .arg("-i")
        .arg(&spec_path)
        .arg("-o")
        .arg(&out)
        .args(["-n", "3"])
        .output()
        .expect("the scenario-weaver binary starts");

    assert!(output.status.success(), "a short batch keeps exit code 0");
    let text = all_text(&output);
    assert!(
        text.contains(
            "Generated 1 of 3 scenarios: no more scenarios with a different start state."
        ),
        "the short batch must be named: {text}"
    );
    assert!(
        out.join("scenario_0.json").exists(),
        "the one scenario is written"
    );
}

#[test]
fn optimize_flag_accepts_min_pet_on_a_crossing_pair() {
    let out = TempDir::new().expect("temp dir");
    run_cli_ok(
        "crossing_left_turn_after_straight.yaml",
        out.path(),
        &["-n", "1", "--optimize", "min-pet"],
    );
    let json = read_json(&out.path().join("scenario.json"));
    assert_eq!(
        json["optimization"]["target"], "minimize_pet",
        "{}",
        json["optimization"]
    );
}

#[test]
fn spec_error_for_a_cli_target_names_the_flag_not_the_yaml_key() {
    let out = TempDir::new().expect("temp dir");
    let output = run_cli(
        "crossing_left_turn_after_straight.yaml",
        out.path(),
        &["-n", "1", "--optimize", "min-ttc"],
    );

    assert!(
        !output.status.success(),
        "min-ttc needs a shared frame, so the crossing pair is rejected"
    );
    let text = all_text(&output);
    assert!(
        text.contains("--optimize min-ttc"),
        "the error must name the flag: {text}"
    );
    assert!(
        !text.contains("optimization_target"),
        "the user did not write optimization_target: {text}"
    );
}

#[test]
fn flags_that_the_run_would_ignore_are_rejected() {
    let out = TempDir::new().expect("temp dir");
    let scenario = out.path().join("scenario.json");
    std::fs::write(&scenario, "{}").expect("write a file for --pin-check");
    let pin_check = scenario.to_str().expect("UTF-8 path");

    for (name, extra, expected) in [
        (
            "-o with --pin-check",
            vec!["--pin-check", pin_check],
            "cannot be used with",
        ),
        (
            "--seed with -n 1",
            vec!["-n", "1", "--seed", "7"],
            "--seed has no effect for one scenario",
        ),
    ] {
        let output = run_cli("cut_in_left.yaml", &out.path().join("o"), &extra);
        assert!(!output.status.success(), "{name} must be rejected");
        let stderr = String::from_utf8_lossy(&output.stderr);
        assert!(
            stderr.contains(expected),
            "{name}: the error must contain `{expected}`: {stderr}"
        );
    }
}

/// Two runs with the same input and `SOURCE_DATE_EPOCH` write equal files, byte for byte
/// (<https://reproducible-builds.org/specs/source-date-epoch/>). Before the fix, the id and the
/// file dates changed in five of the six files.
#[test]
fn same_input_and_source_date_epoch_give_byte_equal_files() {
    let run = || {
        let out = TempDir::new().expect("temp dir");
        let output = Command::new(env!("CARGO_BIN_EXE_scenario-weaver"))
            .env("SOURCE_DATE_EPOCH", "1700000000")
            .arg("-i")
            .arg(common::example_path("longitudinal_follow_lead.yaml"))
            .arg("-o")
            .arg(out.path())
            .output()
            .expect("the scenario-weaver binary starts");
        assert!(
            output.status.success(),
            "stderr: {}",
            String::from_utf8_lossy(&output.stderr)
        );
        out
    };
    let (first, second) = (run(), run());

    let mut names: Vec<_> = std::fs::read_dir(first.path())
        .expect("output dir")
        .map(|entry| entry.expect("dir entry").file_name())
        .collect();
    names.sort();
    assert_eq!(names.len(), 6, "the six output files: {names:?}");
    for name in names {
        let a = std::fs::read(first.path().join(&name)).expect("first run file");
        let b = std::fs::read(second.path().join(&name)).expect("second run file");
        assert!(a == b, "{name:?} differs between two runs");
    }
}
