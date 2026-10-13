//! Integration tests for ScenarioWeaver public API error paths

mod common;

use scenario_weaver::*;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::Arc;

const VALID_YAML: &str = r#"
scenario_type: cut_in_left
time_step: 0.5
duration: 5.0

road:
  num_lanes: 2
  lane_width: 3.5
  lane_directions: [1, 1]

actors:
  - id: ego
    role: ego
    lane: 1
    position: 50.0
    speed: 15.0
    direction: 1
    acceleration: [-8.0, 3.0]
  - id: npc
    role: npc
    lane: 0
    direction: 1
    position: 70.0
    speed: 15.0
    acceleration: [-8.0, 3.0]
    lane_changes:
      - direction: right
        start_time: [2.0, 3.0]
        duration: [3.0, 4.0]

min_ttc: 3.0
min_distance: 5.0
num_scenarios: 1
"#;

// `generate_single_scenario` with unparseable YAML or with no `actors` key is owned by
// `comprehensive_test::test_parse_invalid_yaml` and `::test_parse_missing_actors`.

#[test]
fn test_generate_single_scenario_empty_yaml() {
    let err = generate_single_scenario("").expect_err("empty input must be rejected");
    assert!(
        matches!(&err, error::ScenarioGenError::YamlParse(e) if e.to_string().contains("scenario_type")),
        "expected YamlParse naming the first missing field `scenario_type`, got: {err:?}"
    );
}

#[test]
fn test_generate_multiple_scenarios_zero_count() {
    // Pins the current behaviour: `drive_generation` (src/solver/multi_solve.rs) solves
    // nothing for a zero count, then returns `Unsatisfiable` for the empty batch.
    // `Unsatisfiable` says "proved no solution", which is wrong for "asked for none".
    let err = generate_multiple_scenarios(
        VALID_YAML,
        0,
        None::<fn(usize, &scenario::model::Scenario) -> error::Result<()>>,
    )
    .expect_err("a zero count currently gives an error");
    assert!(
        matches!(err, error::ScenarioGenError::Unsatisfiable),
        "expected Unsatisfiable, got: {err:?}"
    );
}

#[test]
fn test_generate_multiple_scenarios_invalid_yaml() {
    let err = generate_multiple_scenarios(
        "{{{{not yaml",
        3,
        None::<fn(usize, &scenario::model::Scenario) -> error::Result<()>>,
    )
    .expect_err("invalid YAML must be rejected");
    assert!(
        matches!(err, error::ScenarioGenError::YamlParse(_)),
        "expected YamlParse, got: {err:?}"
    );
}

#[test]
fn test_export_scenario_to_svg_valid() {
    let scenario = common::generate_or_fail(VALID_YAML);
    let svg = export_scenario_to_svg(&scenario).expect("Should export to SVG");
    assert!(svg.contains("<svg"), "SVG output should contain <svg tag");
}

#[test]
fn test_export_scenario_to_xodr_valid() {
    let scenario = common::generate_or_fail(VALID_YAML);
    let xodr = export_scenario_to_xodr(&scenario).expect("Should export to XODR");
    assert!(
        xodr.contains("OpenDRIVE"),
        "XODR output should contain OpenDRIVE"
    );
}

#[test]
fn test_export_scenario_to_openlabel_valid() {
    let scenario = common::generate_or_fail(VALID_YAML);
    let json_str = export_scenario_to_openlabel(&scenario).expect("Should export to OpenLABEL");
    let parsed: serde_json::Value = serde_json::from_str(&json_str).expect("Should be valid JSON");
    assert!(
        parsed.get("openlabel").is_some(),
        "JSON should have 'openlabel' key"
    );
}

#[test]
fn test_export_scenario_to_xosc_with_road_file() {
    let scenario = common::generate_or_fail(VALID_YAML);
    let road_path = "my_road_network.xodr";
    let xosc = export_scenario_to_xosc_with_road_file(&scenario, road_path)
        .expect("Should export XOSC with road file");
    assert_eq!(logic_file_path(&xosc), road_path);
}

/// The `filepath` attribute of the `<LogicFile>` element.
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
fn test_generate_single_scenario_lane_out_of_range() {
    // Actor must be in lane 5 on a 2-lane road: rejected by spec validation,
    // before the solver is reached.
    let yaml = r#"
scenario_type: cut_in_left
time_step: 0.5
duration: 5.0

road:
  num_lanes: 2
  lane_width: 3.5
  lane_directions: [1, 1]

actors:
  - id: ego
    role: ego
    lane: 5
    position: 50.0
    speed: 15.0
    direction: 1
    acceleration: [-8.0, 3.0]
  - id: npc
    role: npc
    lane: 0
    direction: 1
    position: 70.0
    speed: 15.0
    acceleration: [-8.0, 3.0]
    lane_changes:
      - direction: right
        start_time: [2.0, 3.0]
        duration: [3.0, 4.0]

min_ttc: 3.0
min_distance: 5.0
num_scenarios: 1
"#;
    let err = generate_single_scenario(yaml).expect_err("lane 5 on a 2-lane road must be rejected");
    assert!(
        matches!(&err, error::ScenarioGenError::InvalidSpec(msg) if msg.contains("lane 5 exceeds num_lanes 2")),
        "expected InvalidSpec naming lane 5 and num_lanes 2, got: {err:?}"
    );
}

#[test]
fn test_generate_callback_invoked() {
    let count = Arc::new(AtomicUsize::new(0));
    let count_clone = count.clone();

    let callback = move |_idx: usize, _scenario: &scenario::model::Scenario| -> error::Result<()> {
        count_clone.fetch_add(1, Ordering::SeqCst);
        Ok(())
    };

    let scenarios = generate_multiple_scenarios(VALID_YAML, 2, Some(callback))
        .expect("Should generate scenarios");

    // The callback path builds its scenarios the same way, so it is held to the
    // same invariants as everything routed through `common`.
    let spec = dsl::parser::parse_yaml(VALID_YAML).expect("VALID_YAML should parse");
    for scenario in &scenarios {
        common::assert_scenario_invariants(scenario, &spec);
    }

    let invocations = count.load(Ordering::SeqCst);
    assert_eq!(
        invocations,
        scenarios.len(),
        "Callback should be invoked once per generated scenario"
    );
}
