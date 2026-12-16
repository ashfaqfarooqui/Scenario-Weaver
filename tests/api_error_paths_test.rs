//! Integration tests for ScenarioWeaver public API error paths

mod common;

use scenario_weaver::*;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::Arc;
use std::time::Duration;

const VALID_YAML: &str = r#"
scenario_type: enter_lead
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
    initial_speed: 15.0
    acceleration: [-8.0, 3.0]
  - id: npc
    role: npc
    lane: 0
    position: 70.0
    initial_speed: 15.0
    acceleration: [-8.0, 3.0]
    lane_changes:
      - direction: left
        start_time: 2.5
        duration: 2.5

min_ttc: 3.0
min_distance: 5.0
num_scenarios: 1
"#;

/// A document that does not parse is a `YamlParse` error from each public entry point. Both
/// entry points read the document with one parser, and the table gives it each bad document
/// through both. When a row names a key, the error text must name that key.
#[test]
fn test_unparseable_documents_are_yaml_parse_errors() {
    type Call = fn(&str) -> error::Result<()>;
    let calls: [(&str, Call); 2] = [
        ("generate_single_scenario", |yaml| {
            generate_single_scenario(yaml).map(drop)
        }),
        ("generate_multiple_scenarios", |yaml| {
            generate_multiple_scenarios(
                yaml,
                3,
                None::<fn(usize, &scenario::model::Scenario) -> error::Result<()>>,
            )
            .map(drop)
        }),
    ];
    let no_actors = "scenario_type: enter_lead\ntime_step: 0.5\nduration: 5.0\n\
                     road:\n  num_lanes: 2\n  lane_width: 3.5\n  lane_directions: [1, 1]\n\
                     num_scenarios: 1\n";
    for (name, document, key) in [
        ("empty", "", None),
        ("garbage", "{{{{not yaml", None),
        ("no actors", no_actors, Some("actors")),
    ] {
        for (call_name, call) in &calls {
            let err = call(document).expect_err("a bad document must be rejected");
            assert!(
                matches!(&err, error::ScenarioGenError::YamlParse(e)
                    if key.is_none_or(|k| e.to_string().contains(k))),
                "{call_name} with the {name} document: expected YamlParse naming {key:?}, \
                 got: {err:?}"
            );
        }
    }
}

/// A lane change takes one value for `start_time` and for `duration`. A range is an
/// `InvalidSpec` that names the key and the actor. The range used to collapse to a truncated
/// midpoint, and the YAML promised that Z3 would choose.
#[test]
fn test_lane_change_range_is_rejected_with_the_key_named() {
    for (key, range_yaml) in [
        (
            "start_time",
            VALID_YAML.replace("start_time: 2.5", "start_time: [2.0, 3.0]"),
        ),
        (
            "duration",
            VALID_YAML.replace("duration: 2.5", "duration: [2.0, 2.5]"),
        ),
    ] {
        let err = generate_single_scenario(&range_yaml)
            .expect_err("a range for a lane change time must be rejected");
        match err {
            error::ScenarioGenError::InvalidSpec(msg) => {
                assert!(
                    msg.contains(&format!("lane change {key} is a range")) && msg.contains("npc"),
                    "the message must name the key and the actor, got: {msg}"
                );
                assert!(
                    msg.contains("give one value"),
                    "the message must say what to do, got: {msg}"
                );
            }
            other => panic!("expected InvalidSpec for {key}, got: {other:?}"),
        }
    }
}

#[test]
fn test_generate_multiple_scenarios_zero_count() {
    let err = generate_multiple_scenarios(
        VALID_YAML,
        0,
        None::<fn(usize, &scenario::model::Scenario) -> error::Result<()>>,
    )
    .expect_err("a zero count must be rejected");
    match err {
        error::ScenarioGenError::InvalidSpec(msg) => assert!(
            msg.contains("got 0"),
            "the message must name the count, got: {msg}"
        ),
        other => panic!("expected InvalidSpec, got: {other:?}"),
    }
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

/// The options of a generate call apply to that call only (D10). A call with a Z3 time
/// limit of 1 ms runs in the callback of a batch with no limit, after the first scenario of
/// the batch and before the second. The 1 ms call must stop with `SolverUnknown` (the
/// example and the limit of `cli_test::timeout_flag_stops_a_hard_solve_with_the_solver_unknown_error`).
/// The batch must still give its two scenarios. With one limit for the whole process (a
/// static that each call sets), the second solve of the batch also gets 1 ms, and the batch
/// stops after one scenario.
#[test]
fn test_options_of_one_call_do_not_change_another_call() {
    let spec = common::parse_example("cut_in_left.yaml");
    let one_ms = GenerateOptions::default().with_timeout(Some(Duration::from_millis(1)));
    let mut inner = None;
    let callback = |index: usize, _: &scenario::model::Scenario| -> error::Result<()> {
        if index == 0 {
            inner = Some(generate_single_scenario_from_spec(spec.clone(), &one_ms));
        }
        Ok(())
    };

    let scenarios = generate_multiple_scenarios_from_spec(
        spec.clone(),
        2,
        &GenerateOptions::default(),
        Some(callback),
    )
    .expect("a batch with no time limit solves");

    match inner {
        Some(Err(error::ScenarioGenError::SolverUnknown)) => {}
        Some(Err(other)) => panic!("the 1 ms call must give SolverUnknown, got: {other:?}"),
        Some(Ok(_)) => panic!("the 1 ms call must give SolverUnknown, but it found a scenario"),
        None => panic!("the callback did not run after the first scenario"),
    }
    assert_eq!(
        scenarios.len(),
        2,
        "the 1 ms limit of the inner call must not reach the batch"
    );
    for scenario in &scenarios {
        common::assert_scenario_invariants(scenario, &spec);
    }
}

const PEDESTRIAN_YAML: &str = r#"
scenario_type: pedestrian_crossing
time_step: 0.3
duration: 10.0

road:
  num_lanes: 2
  lane_width: 3.5
  lane_directions: [1, 1]

actors:
  - id: ego
    role: ego
    lane: 0
    position: [0.0, 40.0]
    initial_speed: [8.0, 12.0]
    acceleration: [-5.0, 2.0]
  - id: ped
    role: pedestrian
    lane: 0
    position: [10.0, 60.0]
    initial_speed: [0.8, 1.5]
    acceleration: [-1.0, 1.0]
    behavior:
      walking_mode: walk
      direction: right_to_left

constraint_modes:
  min_ttc: ignore
  min_distance: ignore

min_ttc: 2.0
min_distance: 2.0
num_scenarios: 1
"#;

/// A key that the solver does not read, a `walking_mode` outside `walk|run|hesitate`
/// (`docs/yaml-reference.md`) and a `num_lanes` that would exhaust memory are each an error
/// that names the key. Before the fix each one gave a scenario or a panic.
#[test]
fn test_ignored_or_out_of_range_keys_are_rejected_with_the_key_named() {
    let lane_change =
        "    lane_changes:\n      - direction: left\n        start_time: 2.0\n        duration: 2.0\n";
    let bicycle =
        "    bicycle_params: {wheelbase: 2.7, max_steering_angle: 0.5, max_steering_rate: 0.5}\n";
    let ped_behavior = "    behavior:\n      walking_mode: walk\n      direction: right_to_left\n";
    let ego_accel = "    acceleration: [-5.0, 2.0]\n";
    let rows = [
        (
            "lane_changes on a pedestrian",
            PEDESTRIAN_YAML.replace(ped_behavior, &format!("{ped_behavior}{lane_change}")),
            "Actor ped: a pedestrian takes no `lane_changes`",
        ),
        (
            "bicycle_params on a pedestrian under the bicycle system",
            PEDESTRIAN_YAML
                .replace(
                    "time_step: 0.3\n",
                    "time_step: 0.3\ncoordinate_system: bicycle\n",
                )
                .replace(ped_behavior, &format!("{bicycle}{ped_behavior}"))
                .replace(ego_accel, &format!("{ego_accel}{bicycle}")),
            "Actor ped: a pedestrian takes no `bicycle_params`",
        ),
        (
            "walking_mode on a vehicle",
            PEDESTRIAN_YAML.replace(
                ego_accel,
                &format!("{ego_accel}    behavior:\n      walking_mode: run\n"),
            ),
            "Actor ego: behavior.walking_mode applies to a pedestrian only",
        ),
        (
            "direction on a vehicle",
            PEDESTRIAN_YAML.replace(
                ego_accel,
                &format!("{ego_accel}    behavior:\n      direction: 1\n"),
            ),
            "Actor ego: behavior.direction applies to a pedestrian only",
        ),
        (
            "walking_mode outside walk, run and hesitate",
            PEDESTRIAN_YAML.replace("walking_mode: walk", "walking_mode: sprint"),
            "behavior.walking_mode \"sprint\" is not valid",
        ),
        (
            "num_lanes of usize::MAX with no lane_directions",
            PEDESTRIAN_YAML
                .replace("num_lanes: 2", "num_lanes: 18446744073709551615")
                .replace("  lane_directions: [1, 1]\n", ""),
            "num_lanes 18446744073709551615 is above the limit of 32",
        ),
    ];
    let mut failures = Vec::new();
    for (what, yaml, expected) in rows {
        match generate_single_scenario(&yaml) {
            Ok(_) => failures.push(format!("{what}: the spec was accepted")),
            Err(err) if err.to_string().contains(expected) => {}
            Err(err) => failures.push(format!("{what}: expected `{expected}`, got: {err}")),
        }
    }
    assert!(failures.is_empty(), "{failures:#?}");
}

/// Two actors 2 m apart cannot reach 500 m of separation in 5 s. The solver must prove that no
/// model exists, not just fail to find one.
#[test]
fn test_conflicting_constraints_have_no_model() {
    // Ego and NPC very close, but require huge min_distance — should be UNSAT
    let yaml = r"
scenario_type: enter_lead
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
    initial_speed: 15.0
    acceleration: [-1.0, 1.0]
  - id: npc
    role: npc
    lane: 0
    position: 52.0
    initial_speed: 15.0
    acceleration: [-1.0, 1.0]
    lane_changes:
      - direction: left
        start_time: 0.5
        duration: 1.5

min_ttc: 100.0
min_distance: 500.0
num_scenarios: 1
";

    let spec = scenario_weaver::dsl::parser::parse_yaml(yaml).expect("spec should parse");
    common::assert_infeasible(
        spec,
        "min_distance: 500.0 is unreachable from a 2 m initial gap within 5 s",
    );
}
