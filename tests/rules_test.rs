//! SWJ-07 — each key of the `rules:` block changes the scenarios that exist.
//!
//! Before the block existed, these rules were constants in the encoder, the
//! pedestrian model and the validator. Each row of the table sets one key to a
//! value that is not its default and then checks a result that only that key
//! can cause. Most rows use a spec that has no model under one of the two
//! values, so a key that the code ignores gives a solver verdict that is wrong
//! for the row. The remaining rows read a fixed start state from the
//! trajectory (`pedestrian_walk_speed`, `pedestrian_run_speed`,
//! `sidewalk_width`, `road_length_per_second`).
//!
//! The two bicycle keys (`bicycle_speed_bucket_width`, `bicycle_max_speed_buckets`) change no
//! observable result of a scenario that the table can name. The unit test
//! `test_speed_bucket_rules_set_the_count_and_the_width` in `bicycle.rs` checks them.
//!
//! The ranges of the keys are checked in `src/dsl/types.rs`
//! (`test_validate_rejects_each_broken_spec_with_its_own_message`).

mod common;

use common::TOL;
use scenario_weaver::scenario::model::Scenario;

/// What a spec must give.
enum Outcome {
    /// The solver proves that no model exists.
    Infeasible,
    /// The solver finds a model.
    Solvable,
    /// The solver finds a model, and the property is true for it.
    Holds(fn(&Scenario) -> bool),
    /// The solver finds a model, and the property is false for it.
    Fails(fn(&Scenario) -> bool),
}

struct Row {
    /// The key under test and the road it runs on.
    name: &'static str,
    /// A full scenario YAML with no `rules:` block.
    base: String,
    /// The lines of the `rules:` block. Each line starts with two spaces.
    rules: &'static str,
    /// The result with the rules.
    with_rules: Outcome,
    /// The result of the same spec with no `rules:` block (the default values).
    by_default: Outcome,
}

fn check(name: &str, which: &str, yaml: &str, expected: &Outcome) {
    let spec = scenario_weaver::dsl::parser::parse_yaml(yaml)
        .unwrap_or_else(|e| panic!("{name} ({which}): cannot parse the YAML: {e}"));
    if let Outcome::Infeasible = expected {
        common::assert_infeasible(spec, &format!("{name} ({which})"));
        return;
    }
    let scenario = common::generate_spec_or_fail(spec);
    match expected {
        Outcome::Infeasible | Outcome::Solvable => {}
        Outcome::Holds(property) => {
            assert!(
                property(&scenario),
                "{name} ({which}): the property is false"
            );
        }
        Outcome::Fails(property) => {
            assert!(
                !property(&scenario),
                "{name} ({which}): the property is true"
            );
        }
    }
}

// --- Trajectory readings -------------------------------------------------------

/// The optimum that the optimizer reports.
fn optimal_value(scenario: &Scenario) -> f64 {
    scenario
        .optimization
        .as_ref()
        .and_then(|o| o.optimal_value)
        .expect("the optimizer path records an optimal value")
}

fn max_abs_vy(scenario: &Scenario, actor: &str) -> f64 {
    let trajectory = scenario.get_actor(actor).expect("actor trajectory");
    trajectory
        .states
        .iter()
        .map(|s| s.velocity().vy.abs())
        .fold(0.0, f64::max)
}

fn ego_displacement(scenario: &Scenario) -> f64 {
    let ego = scenario.get_actor("ego").expect("ego trajectory");
    ego.states.last().unwrap().position().x - ego.states[0].position().x
}

fn ego_final_speed(scenario: &Scenario) -> f64 {
    let ego = scenario.get_actor("ego").expect("ego trajectory");
    ego.states.last().unwrap().velocity().vx
}

/// Some step of `npc` where `|vy|` is above `ratio * |vx|`.
fn npc_vy_above_ratio(scenario: &Scenario, ratio: f64) -> bool {
    let npc = scenario.get_actor("npc").expect("npc trajectory");
    npc.states.iter().any(|s| {
        let v = s.velocity();
        v.vy.abs() > ratio * v.vx.abs() + TOL
    })
}

// --- Base specs ----------------------------------------------------------------

/// A pedestrian crossing, with free settings for the ego and the pedestrian.
/// Both safety constraints are ignored, so the ego and the pedestrian are independent.
fn pedestrian_yaml(
    ego_speed: &str,
    ego_acceleration: &str,
    pedestrian_speed: &str,
    walking_mode: &str,
    extra: &str,
) -> String {
    format!(
        r#"
scenario_type: pedestrian_crossing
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
    position: [0.0, 40.0]
    initial_speed: {ego_speed}
    direction: 1
    acceleration: {ego_acceleration}
  - id: pedestrian
    role: pedestrian
    lane: 0
    position: [10.0, 60.0]
    initial_speed: {pedestrian_speed}
    direction: 1
    acceleration: [-1.0, 1.0]
    behavior:
      walking_mode: {walking_mode}
      direction: left_to_right
constraint_modes:
  min_ttc: ignore
  min_distance: ignore
min_ttc: 2.0
min_distance: 2.0
num_scenarios: 1
{extra}
"#
    )
}

/// An NPC cuts in from the left lane with a lane change of `lane_change_duration`
/// seconds. The ego can brake and speed up.
fn cut_in_yaml(npc_speed: &str, npc_position: &str, lane_change_duration: &str) -> String {
    format!(
        r#"
scenario_type: cut_in_left
time_step: 0.5
duration: 10.0
road:
  num_lanes: 3
  lane_width: 3.5
  lane_directions: [1, 1, -1]
actors:
  - id: ego
    role: ego
    lane: 1
    position: [0.0, 10.0]
    initial_speed: [14.0, 16.0]
    direction: 1
    acceleration: [-8.0, 3.0]
  - id: npc
    role: npc
    lane: 0
    position: {npc_position}
    initial_speed: {npc_speed}
    speed_limits: {npc_speed}
    direction: 1
    acceleration: [-8.0, 3.0]
    lane_changes:
      - direction: right
        start_time: [1.4, 3.5]
        duration: {lane_change_duration}
min_ttc: 3.0
min_distance: 5.0
num_scenarios: 1
"#
    )
}

/// The bicycle-model cut-in of `examples/cut_in_right_bicycle.yaml`, with a coarser step.
const BICYCLE_CUT_IN: &str = r#"
scenario_type: cut_in_right
coordinate_system: bicycle
time_step: 0.25
duration: 10.0
bicycle_config:
  default_wheelbase: 2.7
  default_max_steering_angle: 0.6
  default_max_steering_rate: 0.5
road:
  num_lanes: 3
  lane_width: 3.5
  lane_directions: [1, 1, 1]
actors:
  - id: ego
    role: ego
    lane: 1
    position: [40.0, 60.0]
    initial_speed: [14.0, 16.0]
    direction: 1
    acceleration: [-8.0, 3.0]
  - id: npc
    role: npc
    lane: 2
    position: [50.0, 80.0]
    initial_speed: [16.0, 20.0]
    speed_limits: [16.0, 20.0]
    direction: 1
    acceleration: [-8.0, 3.0]
    lane_changes:
      - direction: left
        start_time: [2.5, 3.5]
        duration: [3.0, 4.0]
min_ttc: 3.0
min_distance: 5.0
num_scenarios: 1
"#;

/// A 20 m/s ego passes a pedestrian on a one-lane road with the safety box enforced
/// (`tests/pedestrian_box_tunnelling_test.rs`).
const BOX_PASS: &str = r#"
scenario_type: pedestrian_crossing
time_step: 0.5
duration: 8.0
road:
  num_lanes: 1
  lane_width: 3.5
  lane_directions: [1]
actors:
  - id: ego
    role: ego
    lane: 0
    position: 0.0
    initial_speed: 20.0
    direction: 1
    acceleration: [-1.0, 1.0]
  - id: pedestrian
    role: pedestrian
    lane: 0
    position: [70.0, 90.0]
    initial_speed: [0.8, 1.5]
    direction: 1
    acceleration: [-1.0, 1.0]
    behavior:
      walking_mode: walk
      direction: left_to_right
constraint_modes:
  min_ttc: ignore
  min_distance: enforce
min_ttc: 2.0
min_distance: 5.0
num_scenarios: 1
"#;

/// `BOX_PASS` with the safety box off and a lateral clearance that the road cannot give. The
/// lateral window is `max(min_ttc * 20 m/s, min_distance / divisor)`. Here `min_ttc * 20` is 2 m,
/// so the second term sets the window.
fn lateral_window_yaml() -> String {
    BOX_PASS
        .replace("min_distance: enforce", "min_distance: ignore")
        .replace(
            "min_ttc: 2.0\nmin_distance: 5.0",
            "min_ttc: 0.1\nmin_distance: 8.0\nmin_lateral_distance: 4.0",
        )
}

fn rows() -> Vec<Row> {
    // The ego brakes at least 1.5 m/s² at every step, so it travels at most 85 m from 16 m/s.
    let braking_ego = pedestrian_yaml("[14.0, 16.0]", "[-8.0, -1.5]", "[0.8, 1.5]", "walk", "");
    // The ego brakes at least 0.9 m/s² and `max_velocity` caps it at 15 m/s. Its final speed
    // is at most 6 m/s. The encoder decides from the start range (up to 16 m/s) whether it
    // asserts the terminal-speed floor. It asserts the floor, and the floor of 7 m/s fails.
    let capped_braking_ego = pedestrian_yaml(
        "[14.0, 16.0]",
        "[-8.0, -0.9]",
        "[0.8, 1.5]",
        "walk",
        "max_velocity: 15.0",
    );
    // The ladder `[7.0]` has no level below the top, so the optimum of `minimize_ttc` is
    // 7.0. That value is not on the default ladder, so the default cannot give it.
    let min_ttc_by_alias = format!(
        "{}optimization_target: minimize_ttc\n",
        cut_in_yaml("[16.0, 20.0]", "[20.0, 80.0]", "[3.0, 4.0]")
    );
    let min_ttc_by_pair = format!(
        "{}optimize:\n  minimize: ttc\n  actors: [ego, npc]\n",
        cut_in_yaml("[16.0, 20.0]", "[20.0, 80.0]", "[3.0, 4.0]")
    );
    vec![
        Row {
            name: "ttc_levels (optimization_target)",
            base: min_ttc_by_alias,
            rules: "  ttc_levels: [7.0]\n",
            with_rules: Outcome::Holds(|s| (optimal_value(s) - 7.0).abs() < TOL),
            by_default: Outcome::Fails(|s| (optimal_value(s) - 7.0).abs() < TOL),
        },
        Row {
            name: "ttc_levels (optimize)",
            base: min_ttc_by_pair,
            rules: "  ttc_levels: [7.0]\n",
            with_rules: Outcome::Holds(|s| (optimal_value(s) - 7.0).abs() < TOL),
            by_default: Outcome::Fails(|s| (optimal_value(s) - 7.0).abs() < TOL),
        },
        Row {
            name: "forward_progress_fraction",
            base: braking_ego,
            rules: "  forward_progress_fraction: 0.9\n",
            // 0.9 * 14 m/s * 10 s = 126 m is more than the 85 m that the ego can travel.
            with_rules: Outcome::Infeasible,
            // 0.5 * 14 m/s * 10 s = 70 m.
            by_default: Outcome::Holds(|s| ego_displacement(s) >= 70.0 - TOL),
        },
        Row {
            name: "terminal_speed_fraction",
            base: capped_braking_ego,
            rules: "  terminal_speed_fraction: 0.4\n",
            // 0.4 * 14 m/s = 5.6 m/s is below the 6 m/s that the ego can have at the end.
            with_rules: Outcome::Holds(|s| ego_final_speed(s) >= 5.6 - TOL),
            // 0.5 * 14 m/s = 7 m/s is above it.
            by_default: Outcome::Infeasible,
        },
        Row {
            name: "lateral_velocity_ratio (cartesian)",
            // 3.5 m in at most 2.2 s needs |vy| above 1.5 m/s. A speed of 10 m/s and the
            // default ratio of 0.15 give 1.5 m/s at most.
            base: cut_in_yaml("[8.0, 10.0]", "[30.0, 50.0]", "[2.0, 2.2]"),
            rules: "  lateral_velocity_ratio: 0.3\n",
            with_rules: Outcome::Holds(|s| npc_vy_above_ratio(s, 0.15)),
            by_default: Outcome::Infeasible,
        },
        Row {
            name: "lateral_velocity_ratio (bicycle)",
            // 3.5 m in at most 4 s needs |vy| above 0.875 m/s. A ratio of 0.03 and a speed
            // of 20 m/s at most give 0.6 m/s.
            base: BICYCLE_CUT_IN.to_string(),
            rules: "  lateral_velocity_ratio: 0.03\n",
            with_rules: Outcome::Infeasible,
            by_default: Outcome::Holds(|s| npc_vy_above_ratio(s, 0.03)),
        },
        Row {
            name: "max_lateral_speed (cartesian)",
            // 3.5 m in at most 2.2 s needs |vy| above 1.5 m/s.
            base: cut_in_yaml("[16.0, 20.0]", "[20.0, 40.0]", "[2.0, 2.2]"),
            rules: "  max_lateral_speed: 1.0\n",
            with_rules: Outcome::Infeasible,
            by_default: Outcome::Holds(|s| max_abs_vy(s, "npc") > 1.0 + TOL),
        },
        Row {
            name: "max_lateral_speed (bicycle)",
            // 3.5 m in at most 4 s needs |vy| above 0.875 m/s.
            base: BICYCLE_CUT_IN.to_string(),
            rules: "  max_lateral_speed: 0.5\n",
            with_rules: Outcome::Infeasible,
            by_default: Outcome::Holds(|s| max_abs_vy(s, "npc") > 0.5 + TOL),
        },
        Row {
            name: "pedestrian_walk_speed",
            // The authored speed 1.5 m/s is above the new cap of 1.0 m/s.
            base: pedestrian_yaml("[8.0, 12.0]", "[-5.0, 2.0]", "1.5", "walk", ""),
            rules: "  pedestrian_walk_speed: 1.0\n",
            with_rules: Outcome::Holds(|s| max_abs_vy(s, "pedestrian") <= 1.0 + TOL),
            by_default: Outcome::Fails(|s| max_abs_vy(s, "pedestrian") <= 1.0 + TOL),
        },
        Row {
            name: "pedestrian_run_speed",
            // The authored speed 1.9 m/s is above the new cap of 1.5 m/s. The walk speed
            // must not be above the run speed.
            base: pedestrian_yaml("[8.0, 12.0]", "[-5.0, 2.0]", "1.9", "run", ""),
            rules: "  pedestrian_walk_speed: 1.0\n  pedestrian_run_speed: 1.5\n",
            with_rules: Outcome::Holds(|s| max_abs_vy(s, "pedestrian") <= 1.5 + TOL),
            by_default: Outcome::Fails(|s| max_abs_vy(s, "pedestrian") <= 1.5 + TOL),
        },
        Row {
            name: "pedestrian_acceleration",
            // The pedestrian starts at 2.0 m/s and the sidewalk ends 10 m from its start.
            // It must stop within that distance, so it must brake with 0.2 m/s² or more.
            base: pedestrian_yaml("[8.0, 12.0]", "[-5.0, 2.0]", "2.0", "walk", ""),
            rules: "  pedestrian_acceleration: 0.1\n",
            with_rules: Outcome::Infeasible,
            by_default: Outcome::Holds(|s| {
                let pedestrian = s.get_actor("pedestrian").expect("pedestrian trajectory");
                pedestrian
                    .states
                    .iter()
                    .any(|st| st.acceleration().ay < -0.1 - TOL)
            }),
        },
        Row {
            name: "pedestrian_box_divisors",
            // The lateral box is 5 m wide, and the road is 3.5 m wide. The ego cannot pass the
            // pedestrian from the side.
            base: BOX_PASS.to_string(),
            rules: "  pedestrian_box_divisors: [2.0, 1.0]\n",
            with_rules: Outcome::Infeasible,
            by_default: Outcome::Solvable,
        },
        Row {
            name: "pedestrian_box_divisors (lateral window)",
            // The ego steps 10 m each step, and the lateral clearance of 4 m is more than the
            // 3.5 m road gives. The ego and the pedestrian must stay `W` apart along the road.
            // With divisor 2 (default), `W` is 4 m. The pedestrian fits between two ego steps.
            // With divisor 1, `W` is 8 m. A gap of 10 m is too small for two margins of 8 m.
            base: lateral_window_yaml(),
            rules: "  pedestrian_box_divisors: [1.0, 1.0]\n",
            with_rules: Outcome::Infeasible,
            by_default: Outcome::Solvable,
        },
        Row {
            name: "road_length_per_second",
            base: pedestrian_yaml("[8.0, 12.0]", "[-5.0, 2.0]", "[0.8, 1.5]", "walk", ""),
            rules: "  road_length_per_second: 10.0\n",
            with_rules: Outcome::Holds(|s| {
                s.road.as_straight().unwrap().road_length == Some(100.0)
            }),
            by_default: Outcome::Holds(|s| {
                s.road.as_straight().unwrap().road_length == Some(300.0)
            }),
        },
        Row {
            name: "sidewalk_width",
            base: pedestrian_yaml("[8.0, 12.0]", "[-5.0, 2.0]", "[0.8, 1.5]", "walk", ""),
            rules: "  sidewalk_width: 4.0\n",
            // The pedestrian starts on the middle of the sidewalk.
            with_rules: Outcome::Holds(|s| {
                let pedestrian = s.get_actor("pedestrian").expect("pedestrian trajectory");
                (pedestrian.states[0].position().y + 2.0).abs() < TOL
            }),
            by_default: Outcome::Holds(|s| {
                let pedestrian = s.get_actor("pedestrian").expect("pedestrian trajectory");
                (pedestrian.states[0].position().y + 1.0).abs() < TOL
            }),
        },
    ]
}

/// One row for each key of `rules:`. A row passes only when the code reads the key.
///
/// A failed row does not stop the loop, so one run names every row that fails.
#[test]
fn test_each_rule_key_changes_the_scenarios_that_exist() {
    let mut failed = Vec::new();
    for row in rows() {
        let with_rules = format!("{}\nrules:\n{}", row.base, row.rules);
        let outcome = std::panic::catch_unwind(|| {
            check(row.name, "with rules", &with_rules, &row.with_rules);
            check(row.name, "by default", &row.base, &row.by_default);
        });
        if outcome.is_err() {
            failed.push(row.name);
        }
    }
    assert!(failed.is_empty(), "rows that fail: {failed:#?}");
}
