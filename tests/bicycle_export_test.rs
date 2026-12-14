//! Integration tests for the bicycle-model lane-change scenarios.
//!
//! Export checks for the bicycle examples (`bicycle_lane_change.yaml`,
//! `cut_in_right_bicycle.yaml`) come from the corpus sweep in
//! `tests/artifact_validation_test.rs`.

mod common;

fn generate_bicycle_cut_in_left() -> scenario_weaver::scenario::model::Scenario {
    common::generate_example("bicycle_lane_change.yaml")
}

fn generate_bicycle_cut_in_right() -> scenario_weaver::scenario::model::Scenario {
    common::generate_example("cut_in_right_bicycle.yaml")
}

// =========================================================================
// Bicycle cut_in_right generation
// =========================================================================

#[test]
fn test_bicycle_cut_in_right_generation() {
    let scenario = generate_bicycle_cut_in_right();

    assert_eq!(scenario.scenario_type, "enter_lead");
    assert_eq!(scenario.actors.len(), 2, "Should have ego + npc");

    let npc = scenario.get_actor("npc").expect("npc actor");
    // NPC starts in lane 0 (on the right of the ego), and changes left to lane 1
    assert_eq!(npc.states[0].lane(), 0, "NPC should start in lane 0");
    let reached_lane_1 = npc.states.iter().any(|s| s.lane() == 1);
    assert!(reached_lane_1, "NPC should perform lane change to lane 1");
}

// =========================================================================
// Bicycle lane-change outcome
// =========================================================================

#[test]
fn test_bicycle_scenario_trajectory_physics() {
    let scenario = generate_bicycle_cut_in_left();
    let npc = scenario.get_actor("npc").expect("npc");

    // NPC lateral position should change during lane change
    let npc_y_values: Vec<f64> = npc.states.iter().map(|s| s.position().y).collect();
    let y_min = npc_y_values.iter().cloned().fold(f64::INFINITY, f64::min);
    let y_max = npc_y_values
        .iter()
        .cloned()
        .fold(f64::NEG_INFINITY, f64::max);
    assert!(
        (y_max - y_min).abs() > 0.5,
        "NPC lateral position should change during lane change, range={:.2}",
        y_max - y_min
    );
}
