//! Integration tests for ScenarioWeaver
//!
//! These tests verify the end-to-end functionality of ScenarioWeaver.

mod common;

use scenario_weaver::dsl;
use scenario_weaver::dsl::types::ActorRole;

#[test]
fn test_parse_example_yaml() {
    let yaml_path = std::path::Path::new("examples/cut_in_left.yaml");
    assert!(yaml_path.exists(), "Example YAML file should exist");

    let spec = dsl::parse_yaml_file(yaml_path).expect("Should parse example YAML successfully");

    // Verify basic properties
    assert_eq!(spec.scenario_type, dsl::ScenarioType::CutInLeft);
    assert_eq!(spec.time_step, 0.1);
    assert_eq!(spec.duration, 10.0);
    assert_eq!(spec.num_time_steps(), 100);

    // Verify ego (now supports ranges)
    let ego = spec.ego().expect("Should have ego actor");
    assert_eq!(ego.lane, 1);
    assert_eq!(ego.position.min(), 0.0);
    assert_eq!(ego.position.max(), 55.0);
    assert_eq!(ego.speed.min(), 14.0);
    assert_eq!(ego.speed.max(), 16.0);

    // Verify npc
    let npcs = spec.npcs();
    assert_eq!(npcs.len(), 1);
    let npc = npcs[0];
    assert_eq!(npc.lane, 0);
    assert_eq!(npc.position.min(), 20.0);
    assert_eq!(npc.position.max(), 80.0);
    assert!(!npc.position.is_fixed());
}

#[test]
fn test_generate_single_scenario_integration() {
    // Read example YAML
    let yaml_content = common::load_example("cut_in_left.yaml");

    // Generate scenario
    let scenario = common::generate_or_fail(&yaml_content);

    // Verify basic structure
    assert_eq!(scenario.scenario_type, "cut_in_left");
    assert_eq!(scenario.time_step, 0.1);
    assert_eq!(scenario.duration, 10.0);
    assert_eq!(scenario.actors.len(), 2);

    // Verify ego actor
    let ego = scenario.get_actor("ego").expect("Should have ego actor");
    assert_eq!(ego.role, ActorRole::Ego);
    assert_eq!(ego.states.len(), 101); // 0..=100 time steps (10s / 0.1s)

    // Verify ego initial conditions (should be within ranges)
    let ego_initial = &ego.states[0];
    assert_eq!(ego_initial.lane(), 1);
    assert!(
        ego_initial.position().x >= 0.0 && ego_initial.position().x <= 55.0,
        "Ego position {} should be in range [0.0, 55.0]",
        ego_initial.position().x
    );
    assert!(
        ego_initial.velocity().vx >= 14.0 && ego_initial.velocity().vx <= 16.0,
        "Ego speed {} should be in range [14.0, 16.0]",
        ego_initial.velocity().vx
    );

    // Verify NPC actor
    let npc = scenario.get_actor("npc").expect("Should have npc actor");
    assert_eq!(npc.role, ActorRole::Npc);
    assert_eq!(npc.states.len(), 101);

    // Verify NPC initial conditions
    let npc_initial = &npc.states[0];
    assert_eq!(npc_initial.lane(), 0);
    assert!(npc_initial.position().x >= 20.0 && npc_initial.position().x <= 80.0);
    assert!(npc_initial.velocity().vx >= 16.0 && npc_initial.velocity().vx <= 20.0);

    // Verify NPC is initially ahead of ego
    assert!(npc_initial.position().x > ego_initial.position().x);

    // Verify NPC eventually changes to lane 1
    let mut found_lane_change = false;
    for state in &npc.states {
        if state.lane() == 1 {
            found_lane_change = true;
            break;
        }
    }
    assert!(found_lane_change, "NPC should eventually change to lane 1");

    // Both metrics must be measured on this spec, and satisfy the declared bounds
    // (3.0 s, 5.0 m) up to the rational-to-double rounding of `common::TOL`.
    assert!(
        scenario
            .validation
            .min_ttc
            .is_some_and(|ttc| ttc >= 3.0 - common::TOL),
        "min_ttc should be a measured value >= 3.0, got: {:?}",
        scenario.validation.min_ttc
    );
    assert!(
        scenario
            .validation
            .min_distance
            .is_some_and(|d| d >= 5.0 - common::TOL),
        "min_distance should be a measured value >= 5.0, got: {:?}",
        scenario.validation.min_distance
    );

    println!("Generated scenario:");
    println!("  Scenario ID: {}", scenario.scenario_id);
    println!("  Min TTC: {:?}", scenario.validation.min_ttc);
    println!("  Min Distance: {:?}", scenario.validation.min_distance);
    println!(
        "  All constraints satisfied: {}",
        scenario.validation.all_constraints_satisfied
    );
}

#[test]
fn test_generate_multiple_scenarios_integration() {
    // Read example YAML
    let yaml_content = common::load_example("cut_in_left.yaml");

    // Generate 3 scenarios
    let scenarios = common::generate_multiple_or_fail(&yaml_content, 3);

    assert_eq!(scenarios.len(), 3, "num_scenarios: 3 must give 3 scenarios");
    println!("Generated {} scenarios", scenarios.len());

    // Verify each scenario
    for (i, scenario) in scenarios.iter().enumerate() {
        println!("\n--- Scenario {} ---", i);

        // Basic structure
        assert_eq!(scenario.scenario_type, "cut_in_left");
        assert_eq!(scenario.actors.len(), 2);

        // Get actors
        let ego = scenario.get_actor("ego").unwrap();
        let npc = scenario.get_actor("npc").unwrap();

        // Initial conditions
        let ego_initial = &ego.states[0];
        let npc_initial = &npc.states[0];

        println!(
            "  NPC initial: px={:.2}, vx={:.2}, lane={}",
            npc_initial.position().x,
            npc_initial.velocity().vx,
            npc_initial.lane()
        );

        // Verify NPC eventually changes lanes
        let mut found_lane_change = false;
        for state in &npc.states {
            if state.lane() == 1 {
                found_lane_change = true;
                break;
            }
        }
        assert!(found_lane_change, "NPC should change to lane 1");

        // Verify NPC is ahead initially
        assert!(npc_initial.position().x > ego_initial.position().x);
    }

    // Verify scenarios are different
    let npc0 = scenarios[0].get_actor("npc").unwrap();
    let npc1 = scenarios[1].get_actor("npc").unwrap();

    let px0 = npc0.states[0].position().x;
    let vx0 = npc0.states[0].velocity().vx;
    let px1 = npc1.states[0].position().x;
    let vx1 = npc1.states[0].velocity().vx;

    let different = (px0 - px1).abs() > 0.01 || (vx0 - vx1).abs() > 0.01;
    assert!(
        different,
        "Scenarios should have different initial conditions"
    );

    println!("\nVerified scenarios are different:");
    println!("  Scenario 0: px={:.2}, vx={:.2}", px0, vx0);
    println!("  Scenario 1: px={:.2}, vx={:.2}", px1, vx1);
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

#[test]
fn test_xosc_export_multiple() {
    // Generate multiple scenarios
    let yaml_content = common::load_example("cut_in_left.yaml");

    let scenarios = common::generate_multiple_or_fail(&yaml_content, 3);

    assert_eq!(scenarios.len(), 3, "num_scenarios: 3 must give 3 scenarios");

    // Export each scenario to XOSC
    for (i, scenario) in scenarios.iter().enumerate() {
        let xosc_xml = scenario_weaver::export_scenario_to_xosc(scenario)
            .expect("Should export scenario to XOSC");

        // Validate each XOSC output
        assert!(
            xosc_xml.contains("OpenSCENARIO"),
            "Scenario {} XOSC should contain OpenSCENARIO element",
            i
        );
        assert!(
            xosc_xml.contains(&scenario.scenario_id),
            "Scenario {} XOSC should contain its scenario ID",
            i
        );

        println!("Scenario {} XOSC export: {} bytes", i, xosc_xml.len());
    }

    // Verify the scenarios actually differ.
    //
    // This used to be `assert_ne!(xosc0, xosc1, ...)` — a check that can never fail,
    // since every `Scenario::new` embeds a fresh random UUID (`scenario_id`) that
    // gets exported straight into the XOSC, so two scenarios with byte-identical
    // trajectories still produce different XML strings. SW-52 replaces it with an
    // assertion on `scenario_diversity`'s min pairwise L∞ distance over the
    // scenarios' own extracted trajectories (position/speed, normalized by the
    // spec's declared ranges) — a metric that is genuinely 0.0 for identical
    // trajectories, unlike the UUID-poisoned string comparison it replaces.
    //
    // SW-52 measured 0.0108 here and set the threshold to `> 0.0`, noting it should be
    // raised once SW-53 landed. SW-53 replaced "not a duplicate" with stratified
    // sampling over the declared ranges, and this batch (`cut_in_left.yaml`, n = 3,
    // default seed) now measures min pairwise L∞ = 0.6667, mean 0.9686.
    //
    // The threshold is 0.25, not 0.6667: the strata guarantee roughly `1/N` of
    // normalized separation on each stratified dimension, so a quarter of a range is a
    // floor the design cannot fall below without something being wrong, while leaving
    // room for the fallback ladder to drop a stratum on a spec whose cells cannot all
    // be filled. It is ~23x the pre-SW-53 value, which is the point.
    let spec = common::parse_example_yaml("cut_in_left.yaml");
    let diversity = scenario_weaver::scenario::scenario_diversity(&spec, &scenarios);

    let min_dist = diversity
        .min_pairwise_distance
        .expect("3 scenarios must yield a min pairwise distance");
    assert!(
        min_dist >= 0.25,
        "stratified sampling should spread this batch across a substantial fraction \
         of its declared ranges, but min pairwise L∞ distance was {min_dist} \
         (pre-SW-53 it was 0.0108; at this HEAD it measures 0.6667)"
    );

    println!("{diversity}");

    println!("Multiple XOSC export test passed");
}
