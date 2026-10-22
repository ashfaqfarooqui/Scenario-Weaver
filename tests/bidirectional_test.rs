//! Integration tests for bidirectional traffic scenarios
//!
//! The contract: a vehicle's longitudinal velocity follows the direction of its lane. No
//! invariant in `tests/common/invariants.rs` checks it, so this table owns it. One row per
//! road layout.

mod common;

struct Layout {
    name: &'static str,
    yaml: &'static str,
    /// Sign of the NPC's `vx` on every step: `1` for a forward lane, `-1` for a backward lane.
    npc_direction: i8,
    /// How many scenarios to generate from the spec; each one is checked.
    count: usize,
}

const LAYOUTS: &[Layout] = &[
    Layout {
        name: "four_lanes_two_forward_two_oncoming_npc_forward",
        yaml: r#"
scenario_type: cut_in_left
time_step: 0.5
duration: 10.0

road:
  num_lanes: 4
  lane_width: 3.5
  lane_directions: [1, 1, -1, -1]

actors:
  - id: ego
    role: ego
    lane: 1
    position: [45.0, 55.0]
    initial_speed: [14.0, 16.0]
    direction: 1
    acceleration: [-8.0, 3.0]

  - id: npc
    role: npc
    lane: 0
    position: [60.0, 80.0]
    initial_speed: [12.0, 14.0]
    direction: 1
    acceleration: [-8.0, 3.0]
    lane_changes:
      - direction: right
        start_time: [2.5, 7.5]
        duration: [3.0, 4.0]

min_ttc: 3.0
min_distance: 5.0
num_scenarios: 3
"#,
        npc_direction: 1,
        count: 3,
    },
    Layout {
        name: "four_lanes_oncoming_npc_in_backward_lane",
        yaml: r#"
scenario_type: cut_in_left
time_step: 0.5
duration: 10.0

road:
  num_lanes: 4
  lane_width: 3.5
  lane_directions: [1, 1, -1, -1]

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
    lane: 2
    position: 150.0
    initial_speed: 16.0
    direction: -1
    acceleration: [-2.0, 0.0]
    lane_changes:
      - direction: right
        start_time: [2.5, 7.5]
        duration: [3.0, 4.0]

min_ttc: 3.0
min_distance: 5.0
num_scenarios: 1
# SW-22. An oncoming pair that must cross cannot carry an `enforce`d `min_ttc`: it is
# satisfiable only vacuously, and `Invariant::ConstraintModes` reports that. The
# derivation is in `tests/constraint_modes_test.rs`. `ignore` is the mode this spec
# can honour, and nothing asserted here depends on `min_ttc`.
constraint_modes:
  min_ttc: ignore
"#,
        npc_direction: -1,
        count: 1,
    },
    Layout {
        name: "two_lanes_oncoming_npc_fast_pair",
        yaml: r#"
scenario_type: cut_in_left
time_step: 0.5
duration: 10.0

road:
  num_lanes: 2
  lane_width: 3.0
  lane_directions: [1, -1]

actors:
  - id: ego
    role: ego
    lane: 0
    position: 50.0
    initial_speed: 20.0
    direction: 1
    acceleration: [-8.0, 3.0]

  - id: npc
    role: npc
    lane: 1
    position: 150.0
    initial_speed: 18.0
    direction: -1
    acceleration: [-2.0, 0.0]
    lane_changes:
      - direction: right
        start_time: [2.5, 7.5]
        duration: [3.0, 4.0]

min_ttc: 3.0
min_distance: 5.0
num_scenarios: 1
# SW-22. An oncoming pair that must cross cannot carry an `enforce`d `min_ttc`: it is
# satisfiable only vacuously, and `Invariant::ConstraintModes` reports that. The
# derivation is in `tests/constraint_modes_test.rs`. `ignore` is the mode this spec
# can honour, and nothing asserted here depends on `min_ttc`.
constraint_modes:
  min_ttc: ignore
"#,
        npc_direction: -1,
        count: 1,
    },
    Layout {
        name: "two_lanes_narrow_rural_road",
        yaml: r#"
scenario_type: cut_in_left
time_step: 0.5
duration: 10.0

road:
  num_lanes: 2
  lane_width: 3.0
  lane_directions: [1, -1]

actors:
  - id: ego
    role: ego
    lane: 0
    position: 50.0
    initial_speed: 15.0
    direction: 1
    acceleration: [-8.0, 3.0]

  - id: npc
    role: npc
    lane: 1
    position: 120.0
    initial_speed: 14.0
    direction: -1
    acceleration: [-2.0, 0.0]
    lane_changes:
      - direction: right
        start_time: [2.5, 7.5]
        duration: [3.0, 4.0]

min_ttc: 3.0
min_distance: 5.0
num_scenarios: 1
# SW-22. An oncoming pair that must cross cannot carry an `enforce`d `min_ttc`: it is
# satisfiable only vacuously, and `Invariant::ConstraintModes` reports that. The
# derivation is in `tests/constraint_modes_test.rs`. `ignore` is the mode this spec
# can honour, and nothing asserted here depends on `min_ttc`.
constraint_modes:
  min_ttc: ignore
"#,
        npc_direction: -1,
        count: 1,
    },
    Layout {
        name: "three_lanes_two_forward_one_backward",
        yaml: r#"
scenario_type: cut_in_left
time_step: 0.5
duration: 10.0

road:
  num_lanes: 3
  lane_width: 3.75
  lane_directions: [1, 1, -1]

actors:
  - id: ego
    role: ego
    lane: 1
    position: 50.0
    initial_speed: 20.0
    direction: 1
    acceleration: [-8.0, 3.0]

  - id: npc
    role: npc
    lane: 0
    position: [60.0, 80.0]
    initial_speed: [18.0, 22.0]
    direction: 1
    acceleration: [-8.0, 3.0]
    lane_changes:
      - direction: right
        start_time: [2.5, 7.5]
        duration: [3.0, 4.0]

min_ttc: 3.0
min_distance: 5.0
num_scenarios: 1
"#,
        npc_direction: 1,
        count: 1,
    },
];

#[test]
fn velocity_sign_follows_lane_direction() {
    for layout in LAYOUTS {
        let scenarios = common::generate_multiple_or_fail(layout.yaml, layout.count);
        assert_eq!(
            scenarios.len(),
            layout.count,
            "{}: wrong number of scenarios",
            layout.name
        );
        for (idx, scenario) in scenarios.iter().enumerate() {
            for (id, direction) in [("ego", 1), ("npc", layout.npc_direction)] {
                let actor = scenario.get_actor(id).unwrap();
                // `vx * direction >= 0` allows the zero a stopped vehicle has.
                assert!(
                    actor
                        .states
                        .iter()
                        .all(|s| s.velocity().vx * f64::from(direction) >= 0.0),
                    "{} (scenario {idx}): {id} velocity must have sign {direction} on every step",
                    layout.name
                );
            }
        }
    }
}
