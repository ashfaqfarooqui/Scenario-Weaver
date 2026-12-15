//! Snapshot tests of the JSON, the `.xosc` and the `.xodr` of four examples.
//!
//! ## What a snapshot proves
//!
//! A snapshot is a change detector. It is not a proof of correctness. The
//! expected text is the output of the code at the last accept, thus a snapshot
//! agrees with the code and not with a standard. A snapshot diff tells you that
//! an edit changed the output. Only a review of the diff can tell if the change
//! is correct. Review each diff with `cargo insta review` before you accept it.
//!
//! The tests that compare the output with an outside reference are in other
//! files: `tests/artifact_validation_test.rs` (the OpenSCENARIO XSD, the
//! OpenDRIVE lane ids) and `tests/junction_export_test.rs` (the OpenDRIVE links
//! of a junction).
//!
//! ## Coverage
//!
//! One example for each model of motion and each road form:
//! - `cut_in_left.yaml`: the cartesian model, with a lane change.
//! - `bicycle_lane_change.yaml`: the bicycle model.
//! - `pedestrian_crossing.yaml`: the pedestrian model.
//! - `crossing_left_turn_after_straight.yaml`: a `t_junction` road, with paths.
//!
//! The `.xosc` is the file that the CLI writes (`src/main.rs`):
//! `export_scenario_to_xosc_with_road_file`, with a `<LogicFile>` that points to
//! `scenario.xodr`. The `.xodr` gets the spec of the example, thus the
//! `rules:` and the `max_velocity` of that spec.
//!
//! ## Redaction
//!
//! The Z3 output is deterministic. Three fields change from run to run, and a
//! filter replaces each of them before the compare:
//!
//! - `Scenario::scenario_id` (`src/scenario/model.rs`, `Uuid::new_v4`). It is
//!   in the JSON, and two times in the description of the `.xosc`
//!   (`build_scenario_description` in `src/scenario/xosc_exporter.rs`).
//! - The `date` of the `<FileHeader>` of the `.xosc`. `openscenario-rs` 0.6.0
//!   writes `chrono::Utc::now()` (`ScenarioBuilder::with_header`).
//! - The `date` of the `<header>` of the `.xodr`
//!   (`src/scenario/xodr_exporter.rs`, `chrono::Utc::now()`).
//!
//! The filters are regular expressions on the text, thus one set of filters
//! applies to the JSON, the `.xosc` and the `.xodr`.

mod common;

use insta::assert_snapshot;

use scenario_weaver::{export_scenario_to_xodr, export_scenario_to_xosc_with_road_file};

/// Build the insta settings that redact the two nondeterministic patterns
/// documented in the module docs. Applied via `.bind(...)` around every
/// assertion in this file so no raw UUID or timestamp ever reaches a
/// committed snapshot.
fn redacted_settings() -> insta::Settings {
    let mut settings = insta::Settings::clone_current();
    // Uuid::new_v4().to_string(): lowercase-hex 8-4-4-4-12.
    settings.add_filter(
        r"[0-9a-fA-F]{8}-[0-9a-fA-F]{4}-[0-9a-fA-F]{4}-[0-9a-fA-F]{4}-[0-9a-fA-F]{12}",
        "[uuid]",
    );
    // Utc::now() rendered either as "%Y-%m-%dT%H:%M:%S" (xodr_exporter.rs,
    // openscenario-rs's FileHeader builder) or full RFC3339 with a
    // fractional-second/offset tail (belt and braces for any format that
    // shows up in generated output).
    settings.add_filter(
        r"\d{4}-\d{2}-\d{2}T\d{2}:\d{2}:\d{2}(\.\d+)?(Z|[+-]\d{2}:\d{2})?",
        "[timestamp]",
    );
    settings
}

/// Snapshot one example's generated JSON, `.xosc` and `.xodr`, under a
/// shared `snapshot_name` prefix.
fn snapshot_example(file: &str, snapshot_name: &str) {
    let settings = redacted_settings();
    settings.bind(|| {
        let (scenario, spec) = common::generate_example_with_spec(file);

        let json = serde_json::to_string_pretty(&scenario)
            .unwrap_or_else(|e| panic!("{file}: failed to serialize scenario to JSON: {e}"));
        assert_snapshot!(format!("{snapshot_name}_json"), json);

        let xosc = export_scenario_to_xosc_with_road_file(&scenario, "scenario.xodr")
            .unwrap_or_else(|e| panic!("{file}: xosc export failed: {e}"));
        assert_snapshot!(format!("{snapshot_name}_xosc"), xosc);

        let xodr = export_scenario_to_xodr(&scenario, &spec)
            .unwrap_or_else(|e| panic!("{file}: xodr export failed: {e}"));
        assert_snapshot!(format!("{snapshot_name}_xodr"), xodr);
    });
}

/// Cartesian coordinate system, with a lane change (`cut_in_left.yaml`).
#[test]
fn snapshot_cut_in_left_cartesian() {
    snapshot_example("cut_in_left.yaml", "cut_in_left");
}

/// Bicycle model coordinate system (`bicycle_lane_change.yaml`).
#[test]
fn snapshot_bicycle_lane_change() {
    snapshot_example("bicycle_lane_change.yaml", "bicycle_lane_change");
}

/// Pedestrian physics (`pedestrian_crossing.yaml`).
#[test]
fn snapshot_pedestrian_crossing() {
    snapshot_example("pedestrian_crossing.yaml", "pedestrian_crossing");
}

/// A `t_junction` road, with paths (`crossing_left_turn_after_straight.yaml`).
#[test]
fn snapshot_crossing_left_turn_after_straight() {
    snapshot_example(
        "crossing_left_turn_after_straight.yaml",
        "crossing_left_turn_after_straight",
    );
}
