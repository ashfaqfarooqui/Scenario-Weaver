//! Integration tests for ScenarioWeaver
//!
//! These tests verify the end-to-end functionality of ScenarioWeaver.

mod common;

#[test]
fn test_overtake_left_scenario() {
    let scenario = common::generate_example("overtake_left.yaml");

    assert_eq!(scenario.scenario_type, "pass");
    assert!(scenario.actors.len() >= 2);

    let npc = scenario.get_actor("npc").expect("npc actor");
    // The manoeuvre is two lane changes: out into lane 2, then back into lane 1. A pass on
    // the left on `road_fwd` goes to +y, the higher lane index.
    let visited_lane_2 = npc.states.iter().any(|s| s.lane() == 2);
    assert!(
        visited_lane_2,
        "NPC should enter the passing lane 2 on the left of the ego during an overtake"
    );
    let returned_lane_1 = npc.states.iter().rev().take(3).any(|s| s.lane() == 1);
    assert!(
        returned_lane_1,
        "NPC should return to lane 1 after overtake"
    );
}

/// Compare two JSON values: equal structure, equal strings, bools and nulls, and numbers
/// within `common::TOL`. `serde_json` without its `float_roundtrip` feature parses some
/// decimal strings one unit in the last place away from the printed `f64` (for example
/// `1.4000000000000001` reads back as `1.4`), so exact number equality cannot hold.
fn assert_json_equal_within_tol(a: &serde_json::Value, b: &serde_json::Value, path: &str) {
    use serde_json::Value;
    match (a, b) {
        (Value::Number(x), Value::Number(y)) => {
            let (x, y) = (x.as_f64().unwrap(), y.as_f64().unwrap());
            assert!((x - y).abs() <= common::TOL, "{path}: {x} != {y}");
        }
        (Value::Array(x), Value::Array(y)) => {
            assert_eq!(x.len(), y.len(), "{path}: array length");
            for (i, (x, y)) in x.iter().zip(y).enumerate() {
                assert_json_equal_within_tol(x, y, &format!("{path}[{i}]"));
            }
        }
        (Value::Object(x), Value::Object(y)) => {
            assert_eq!(
                x.keys().collect::<Vec<_>>(),
                y.keys().collect::<Vec<_>>(),
                "{path}: object keys"
            );
            for (k, x) in x {
                assert_json_equal_within_tol(x, &y[k], &format!("{path}.{k}"));
            }
        }
        _ => assert_eq!(a, b, "{path}"),
    }
}

#[test]
fn test_scenario_json_serialization() {
    // Generate a scenario
    let yaml_content = common::load_example("cut_in_left.yaml");

    let scenario = common::generate_or_fail(&yaml_content);

    // Serialize to JSON
    let json = serde_json::to_string_pretty(&scenario).expect("Should serialize to JSON");

    // Verify JSON is valid
    assert!(!json.is_empty());
    assert!(json.contains("scenario_id"));
    assert!(json.contains("scenario_type"));
    assert!(json.contains("actors"));
    assert!(json.contains("validation"));

    // Verify we can deserialize it back
    let deserialized: scenario_weaver::scenario::model::Scenario =
        serde_json::from_str(&json).expect("Should deserialize from JSON");

    // `Scenario` has no `PartialEq`, so compare the two serialized values.
    let original_value = serde_json::to_value(&scenario).expect("Should serialize to a value");
    let round_trip_value =
        serde_json::to_value(&deserialized).expect("Should serialize to a value");
    assert_json_equal_within_tol(&original_value, &round_trip_value, "$");

    println!("JSON serialization test passed");
}

/// A batch of three scenarios from one spec spreads over the declared ranges. The measure is
/// `scenario_diversity`: the minimum pairwise L-infinity distance of the trajectories, each
/// dimension divided by the declared range of the spec.
///
/// The threshold is 0.25, not the measured 0.6667 (`cut_in_left.yaml`, n = 3, default seed).
/// The strata of the sampler give about `1/N` of separation on each stratified dimension. A
/// quarter of a range is a floor that the design cannot go below without a defect. It leaves
/// room for the fallback ladder to drop a stratum on a spec whose cells cannot all be filled.
#[test]
fn test_batch_spreads_over_the_declared_ranges() {
    let yaml_content = common::load_example("cut_in_left.yaml");
    let scenarios = common::generate_multiple_or_fail(&yaml_content, 3);
    assert_eq!(scenarios.len(), 3, "num_scenarios: 3 must give 3 scenarios");

    let spec = common::parse_example_yaml("cut_in_left.yaml");
    let diversity = scenario_weaver::scenario::scenario_diversity(&spec, &scenarios);

    let min_dist = diversity
        .min_pairwise_distance
        .expect("3 scenarios must yield a min pairwise distance");
    assert!(
        min_dist >= 0.25,
        "stratified sampling should spread this batch across a substantial fraction \
         of its declared ranges, but min pairwise L-infinity distance was {min_dist}"
    );
}
