//! Integration tests for bidirectional traffic scenarios
//!
//! The contract: the sign of the longitudinal velocity of a vehicle follows the direction of
//! its start lane. A lane change does not change it: the ego of a `pass` row drives
//! forward in the oncoming lane. No invariant in `tests/common/invariants.rs` checks it, thus
//! this table owns it. One row for each road layout.
//!
//! An `enter_lead` pair on opposite paths is not valid (`Opposing`). The rejection row of
//! `scenarios::enter_lead::tests::test_enter_lead_validate_rejections` owns that contract.
//! Thus the rows with an oncoming NPC use the `head_on_collision` and `overtake_with_opposite` examples.

mod common;

struct Layout {
    name: &'static str,
    yaml: &'static str,
    /// Each actor id and the sign of its `vx` on every step: `1` for a start lane that goes
    /// forward, `-1` for a start lane that goes backward.
    directions: &'static [(&'static str, i8)],
    /// How many scenarios to generate from the spec; each one is checked.
    count: usize,
}

const LAYOUTS: &[Layout] = &[
    Layout {
        name: "four_lanes_two_forward_two_oncoming_npc_forward",
        yaml: r#"
scenario_type: enter_lead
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
    acceleration: [-8.0, 3.0]

  - id: npc
    role: npc
    lane: 0
    position: [60.0, 80.0]
    initial_speed: [12.0, 14.0]
    acceleration: [-8.0, 3.0]
    lane_changes:
      - direction: right
        start_time: [2.5, 7.5]
        duration: [3.0, 4.0]

min_ttc: 3.0
min_distance: 5.0
num_scenarios: 3
"#,
        directions: &[("ego", 1), ("npc", 1)],
        count: 3,
    },
    Layout {
        name: "three_lanes_two_forward_one_backward",
        yaml: r#"
scenario_type: enter_lead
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
    acceleration: [-8.0, 3.0]

  - id: npc
    role: npc
    lane: 0
    position: [60.0, 80.0]
    initial_speed: [18.0, 22.0]
    acceleration: [-8.0, 3.0]
    lane_changes:
      - direction: right
        start_time: [2.5, 7.5]
        duration: [3.0, 4.0]

min_ttc: 3.0
min_distance: 5.0
num_scenarios: 1
"#,
        directions: &[("ego", 1), ("npc", 1)],
        count: 1,
    },
    Layout {
        name: "two_lanes_oncoming_npc",
        yaml: include_str!("../examples/head_on_collision.yaml"),
        directions: &[("ego", 1), ("slow_npc", 1), ("oncoming_npc", -1)],
        count: 1,
    },
    Layout {
        name: "three_lanes_two_forward_oncoming_npc",
        yaml: include_str!("../examples/overtake_with_opposite.yaml"),
        directions: &[("ego", 1), ("slow_npc", 1), ("oncoming_npc", -1)],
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
            for &(id, direction) in layout.directions {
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
