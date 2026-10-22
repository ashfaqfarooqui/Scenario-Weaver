//! Comprehensive integration tests for ScenarioWeaver
//!
//! Covers scenario types (cut_in_right, overtake_left, pedestrian_crossing),
//! bicycle model, adversarial/constraint modes, all exporters, DSL parser
//! edge cases, negative/edge cases, and multi-scenario generation.
//!
//! Tests use coarse time steps (0.5s) and short durations (5s) for speed.
//! Every generation carries a committed expectation: it must produce a model, or
//! it must be proved to have none.

mod common;

use scenario_weaver::error::ScenarioGenError;

// =========================================================================
// Group 1: Scenario Type Coverage
// =========================================================================

#[test]
fn test_cut_in_right_scenario() {
    let yaml = r"
scenario_type: cut_in_right
time_step: 0.5
duration: 10.0

road:
  num_lanes: 2
  lane_width: 3.5
  lane_directions: [1, 1]

actors:
  - id: ego
    role: ego
    lane: 0
    position: [45.0, 55.0]
    initial_speed: [14.0, 16.0]
    direction: 1
    acceleration: [-8.0, 3.0]

  - id: npc
    role: npc
    lane: 1
    position: [60.0, 80.0]
    initial_speed: [12.0, 14.0]
    direction: 1
    acceleration: [-8.0, 3.0]
    lane_changes:
      - direction: left
        start_time: [2.5, 7.5]
        duration: [3.0, 4.0]

min_ttc: 3.0
min_distance: 5.0
num_scenarios: 1
";

    let scenario = common::generate_or_fail(yaml);

    assert_eq!(scenario.scenario_type, "cut_in_right");
    assert!(scenario.actors.len() >= 2, "Need at least ego + npc");

    let npc = scenario.get_actor("npc").expect("npc actor");
    // NPC starts in lane 1, should eventually reach lane 0
    assert_eq!(npc.states[0].lane(), 1, "NPC should start in lane 1");
    let reached_lane_0 = npc.states.iter().any(|s| s.lane() == 0);
    assert!(reached_lane_0, "NPC should eventually change to lane 0");

    println!(
        "cut_in_right: min_ttc={:?}, min_dist={:?}",
        scenario.validation.min_ttc, scenario.validation.min_distance
    );
}

#[test]
fn test_overtake_left_scenario() {
    let scenario = common::generate_example("overtake_left.yaml");

    assert_eq!(scenario.scenario_type, "overtake_left");
    assert!(scenario.actors.len() >= 2);

    let npc = scenario.get_actor("npc").expect("npc actor");
    // The manoeuvre is two lane changes: out into lane 0, then back into lane 1.
    let visited_lane_0 = npc.states.iter().any(|s| s.lane() == 0);
    assert!(
        visited_lane_0,
        "NPC should enter the passing lane during an overtake"
    );
    let returned_lane_1 = npc.states.iter().rev().take(3).any(|s| s.lane() == 1);
    assert!(
        returned_lane_1,
        "NPC should return to lane 1 after overtake"
    );
}

// =========================================================================
// Group 2: Bicycle Model Integration
// =========================================================================

#[test]
fn test_bicycle_lane_change_scenario() {
    let scenario = common::generate_example("bicycle_lane_change.yaml");

    assert!(scenario.actors.len() >= 2);
    let npc = scenario.get_actor("npc").expect("npc");
    // The spec has the NPC start in lane 0 and change right into lane 1, and the
    // change ends at 7.5 s at the latest, inside the 10 s horizon.
    assert_eq!(npc.states[0].lane(), 0, "NPC should start in lane 0");
    assert_eq!(
        npc.states.last().expect("NPC has states").lane(),
        1,
        "NPC should end in lane 1"
    );
}

// =========================================================================
// Group 5: DSL Parser Edge Cases
// =========================================================================

#[test]
fn test_parse_invalid_yaml() {
    let err = scenario_weaver::generate_single_scenario("{{{{not yaml at all!!!}}}}")
        .expect_err("garbage YAML must be rejected");
    assert!(
        matches!(err, ScenarioGenError::YamlParse(_)),
        "expected YamlParse, got: {err:?}"
    );
}

#[test]
fn test_parse_missing_actors() {
    let yaml = r"
scenario_type: cut_in_left
time_step: 0.5
duration: 5.0
road:
  num_lanes: 2
  lane_width: 3.5
  lane_directions: [1, 1]
num_scenarios: 1
";
    let err = scenario_weaver::generate_single_scenario(yaml)
        .expect_err("a spec without actors must be rejected");
    assert!(
        matches!(&err, ScenarioGenError::YamlParse(e) if e.to_string().contains("actors")),
        "expected YamlParse naming `actors`, got: {err:?}"
    );
}

#[test]
fn test_parse_range_values() {
    let yaml = r"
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
    position: [20.0, 80.0]
    initial_speed: [10.0, 20.0]
    direction: 1
    acceleration: [-8.0, 3.0]
  - id: npc
    role: npc
    lane: 0
    position: [40.0, 100.0]
    initial_speed: [12.0, 22.0]
    direction: 1
    acceleration: [-8.0, 3.0]
    lane_changes:
      - direction: right
        start_time: [1.0, 2.0]
        duration: [2.0, 3.0]

min_ttc: 3.0
min_distance: 5.0
num_scenarios: 1
";

    let scenario = common::generate_or_fail(yaml);
    let ego = scenario.get_actor("ego").expect("ego");
    let init = &ego.states[0];

    let px = init.position().x;
    let vx = init.velocity().vx;
    assert!(
        (20.0..=80.0).contains(&px),
        "Ego px {px} should be in [20, 80]"
    );
    assert!(
        (10.0..=20.0).contains(&vx),
        "Ego vx {vx} should be in [10, 20]"
    );
    println!("Range values: ego px={px:.2}, vx={vx:.2}");
}

#[test]
fn test_parse_fixed_values() {
    let yaml = r"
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
    initial_speed: 15.0
    direction: 1
    acceleration: [-8.0, 3.0]
  - id: npc
    role: npc
    lane: 0
    position: 80.0
    initial_speed: 18.0
    direction: 1
    acceleration: [-8.0, 3.0]
    lane_changes:
      - direction: right
        start_time: [1.0, 2.0]
        duration: [2.0, 3.0]

min_ttc: 3.0
min_distance: 5.0
num_scenarios: 1
";

    let scenario = common::generate_or_fail(yaml);
    let ego = scenario.get_actor("ego").expect("ego");
    let init = &ego.states[0];

    let px = init.position().x;
    let vx = init.velocity().vx;
    assert!(
        (px - 50.0).abs() < common::TOL,
        "Fixed ego px should be 50.0, got {px}"
    );
    assert!(
        (vx - 15.0).abs() < common::TOL,
        "Fixed ego vx should be 15.0, got {vx}"
    );
    println!("Fixed values: ego px={px:.2}, vx={vx:.2}");
}

// =========================================================================
// Group 6: Negative / Edge Case Tests
// =========================================================================

#[test]
fn test_conflicting_constraints_have_no_model() {
    // Ego and NPC very close, but require huge min_distance — should be UNSAT
    let yaml = r"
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
    initial_speed: 15.0
    direction: 1
    acceleration: [-1.0, 1.0]
  - id: npc
    role: npc
    lane: 0
    position: 52.0
    initial_speed: 15.0
    direction: 1
    acceleration: [-1.0, 1.0]
    lane_changes:
      - direction: right
        start_time: [0.5, 1.0]
        duration: [1.0, 2.0]

min_ttc: 100.0
min_distance: 500.0
num_scenarios: 1
";

    // Two actors 2 m apart on a 5 s horizon cannot reach 500 m of separation:
    // the solver must *prove* there is no model, not merely fail to find one and
    // not produce a degenerate one.
    let spec = scenario_weaver::dsl::parser::parse_yaml(yaml).expect("spec should parse");
    common::assert_infeasible(
        spec,
        "min_distance: 500.0 is unreachable from a 2 m initial gap within 5 s",
    );
}

#[test]
fn test_zero_duration_scenario() {
    let yaml = r"
scenario_type: cut_in_left
time_step: 0.5
duration: 0.0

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
    direction: 1
    acceleration: [-8.0, 3.0]
  - id: npc
    role: npc
    lane: 0
    position: 70.0
    initial_speed: 15.0
    direction: 1
    acceleration: [-8.0, 3.0]
    lane_changes:
      - direction: right
        start_time: [0.0, 0.0]
        duration: [0.0, 0.0]

min_ttc: 3.0
min_distance: 5.0
num_scenarios: 1
";

    // `duration: 0.0` is rejected by ScenarioSpec::validate before the solver is
    // ever reached, with a specific message. Assert that, rather than accepting
    // "an error or a trivial scenario, both fine".
    let err = scenario_weaver::generate_single_scenario(yaml)
        .expect_err("zero duration must be rejected");
    let msg = err.to_string();
    assert!(
        msg.contains("duration must be positive"),
        "expected a validation error naming the duration, got: {msg}"
    );
}

// =========================================================================
// Group 7: Multi-Scenario Generation
// =========================================================================

#[test]
fn test_multi_scenario_cut_in_right() {
    let yaml = r"
scenario_type: cut_in_right
time_step: 0.5
duration: 10.0

road:
  num_lanes: 2
  lane_width: 3.5
  lane_directions: [1, 1]

actors:
  - id: ego
    role: ego
    lane: 0
    position: [45.0, 55.0]
    initial_speed: [14.0, 16.0]
    direction: 1
    acceleration: [-8.0, 3.0]

  - id: npc
    role: npc
    lane: 1
    position: [60.0, 80.0]
    initial_speed: [12.0, 14.0]
    direction: 1
    acceleration: [-8.0, 3.0]
    lane_changes:
      - direction: left
        start_time: [2.5, 7.5]
        duration: [3.0, 4.0]

min_ttc: 3.0
min_distance: 5.0
num_scenarios: 2
";

    let scenarios = common::generate_multiple_or_fail(yaml, 2);

    assert_eq!(scenarios.len(), 2, "num_scenarios: 2 must give 2 scenarios");

    for (i, s) in scenarios.iter().enumerate() {
        assert_eq!(s.scenario_type, "cut_in_right");
        assert!(s.actors.len() >= 2);
        println!(
            "  Scenario {i}: npc_px={:.2}",
            s.get_actor("npc").unwrap().states[0].position().x
        );
    }

    let npc_initial = |i: usize| &scenarios[i].get_actor("npc").unwrap().states[0];
    let (px0, px1) = (npc_initial(0).position().x, npc_initial(1).position().x);
    let (vx0, vx1) = (npc_initial(0).velocity().vx, npc_initial(1).velocity().vx);
    let different = (px0 - px1).abs() > 0.01 || (vx0 - vx1).abs() > 0.01;
    assert!(different, "Multi-scenarios should differ");
}
