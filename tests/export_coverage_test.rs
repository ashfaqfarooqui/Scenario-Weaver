//! Export join test: the `.ol.json` and the `.xosc` of one scenario name the
//! same actors.
//!
//! The per-format export checks for every example (XSD validation, round-trip,
//! structure, `viewBox`) live in `tests/artifact_validation_test.rs`. The
//! decoded GIF contract is owned by
//! `scenario::gif_animator::tests::test_export_to_gif_decodes_with_frames_size_and_delay`.

mod common;

use scenario_weaver::scenario::model::Scenario;
use scenario_weaver::{export_scenario_to_openlabel, export_scenario_to_xosc_with_road_file};

/// Generate one example, failing loudly rather than returning `Option` and
/// letting the caller "skip".
fn generate_from_file(file: &str) -> Scenario {
    common::generate_example(file)
}

// ===========================================================================
// SW-17 E4/D4: .ol.json <-> .xosc join by actor name
// ===========================================================================

/// The whole point of D4 (Route A): the `.ol.json` for a scenario must be
/// joinable to its sibling `.xosc` by actor name. This reads the *real*
/// exported `.xosc` back through `openscenario_rs::parse_from_str` (not a
/// string/regex check — the SW-15/SW-18 lesson is that a comment claiming
/// two artifacts agree is not a substitute for a test that reads both) and
/// compares its `<ScenarioObject name="...">` set against the `.ol.json`
/// `objects[*].name` set, for a 3-actor scenario (`head_on_near_miss.yaml`:
/// ego, slow_npc, oncoming_npc — see `tests/pass_test.rs`).
#[test]
fn test_openlabel_objects_join_xosc_entities_by_name() {
    let scenario = generate_from_file("head_on_near_miss.yaml");

    let xosc = export_scenario_to_xosc_with_road_file(&scenario, "scenario.xodr").unwrap();
    let doc = openscenario_rs::parse_from_str(&xosc)
        .expect("head_on_near_miss.yaml: xosc did not round-trip through parse_from_str");
    let entities = doc
        .entities
        .as_ref()
        .expect("head_on_near_miss.yaml: round-tripped xosc has no <Entities>");
    let mut xosc_names: Vec<String> = entities
        .scenario_objects
        .iter()
        .map(|so| {
            so.name
                .as_literal()
                .map(String::as_str)
                .unwrap_or("")
                .to_string()
        })
        .collect();
    xosc_names.sort();

    let ol_json_str = export_scenario_to_openlabel(&scenario).unwrap();
    let ol_json: serde_json::Value = serde_json::from_str(&ol_json_str).unwrap();
    let objects = ol_json["openlabel"]["objects"]
        .as_object()
        .expect("openlabel.objects must be present (SW-17 E4)");
    let mut ol_names: Vec<String> = objects
        .values()
        .map(|o| o["name"].as_str().unwrap().to_string())
        .collect();
    ol_names.sort();

    assert_eq!(
        xosc_names, ol_names,
        "head_on_near_miss.yaml: .ol.json object names must match .xosc \
         ScenarioObject names exactly, or the two artifacts cannot be joined"
    );
    assert_eq!(
        xosc_names.len(),
        3,
        "expected 3 actors (ego, slow_npc, oncoming_npc)"
    );

    // And the frames actually carry per-timestep data, not just object stubs.
    let frames = ol_json["openlabel"]["frames"]
        .as_object()
        .expect("openlabel.frames must be present (SW-17 E4)");
    assert!(!frames.is_empty(), "frames must not be empty");
    let frame0 = frames.get("0").expect("frame 0 must exist");
    assert_eq!(
        frame0["objects"].as_object().unwrap().len(),
        3,
        "frame 0 must carry all 3 actors' positions"
    );
}

/// The `dimensions` key of an actor reaches the `.xosc` of that actor, and only that actor.
/// This runs the whole path: the spec, the extraction, the `ActorTrajectory` and the exporter.
/// The unit test in `scenario::xosc_exporter` owns the exporter alone. It cannot see a lost
/// copy in the extraction.
#[test]
fn test_actor_dimensions_key_reaches_xosc_bounding_box() {
    let mut spec = common::parse_example("head_on_near_miss.yaml");
    let index = spec
        .actors
        .iter()
        .position(|a| a.id == "slow_npc")
        .expect("head_on_near_miss.yaml has a slow_npc");
    spec.actors[index].dimensions = Some(scenario_weaver::dsl::types::ActorDimensions {
        length: 6.0,
        width: 2.1,
        height: 1.7,
    });
    let scenario = common::generate_spec_or_fail(spec);

    let xosc = export_scenario_to_xosc_with_road_file(&scenario, "scenario.xodr").unwrap();

    assert_eq!(
        xosc.matches("length=\"6\"").count(),
        1,
        "only slow_npc has length 6.0 m"
    );
    assert_eq!(
        xosc.matches("length=\"4.5\"").count(),
        2,
        "ego and oncoming_npc keep the default 4.5 m"
    );
}
