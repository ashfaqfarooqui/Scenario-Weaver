//! Integration tests for the `pass` scenario type, on the examples with oncoming traffic.

mod common;

use scenario_weaver::dsl::types::ActorRole;
use scenario_weaver::scenario::model::Scenario;

fn near_miss() -> Scenario {
    common::generate_example("head_on_near_miss.yaml")
}

/// SW-47: the `generate_ltl` of the old `head_on` type was `Ok(LTLFormula::True)` — no
/// behavioral goal at all — so nothing required the ego to actually finish
/// the overtake it is set up to attempt. It could dip into the oncoming lane
/// and back without ever passing the slow vehicle, and Z3 was free to return
/// exactly that "weave without passing" model whenever the ego is not
/// guaranteed faster than the slow NPC it is meant to overtake.
///
/// This spec deliberately does not guarantee the ego is faster: both the ego
/// and `slow_npc` share the same declared speed range and `slow_npc` starts
/// only a short distance ahead, so a model in which the ego merely performs
/// its two lane changes without ever getting ahead of `slow_npc` is entirely
/// consistent with the (pre-fix) constraints. Before SW-47, Z3 returned
/// exactly that model. The `pass` formula requires the passer (the ego) to end up
/// back in its own lane *and* ahead of the passed actor `slow_npc`, which forbids it.
#[test]
fn test_pass_ego_forced_to_complete_overtake() {
    let yaml = r#"
scenario_type: pass
behavior:
  passer: ego
  passed: slow_npc
time_step: 0.5
duration: 10.0
road:
  num_lanes: 2
  lane_width: 3.5
  lane_directions: [1, -1]
actors:
  - id: ego
    role: ego
    lane: 0
    position: 0.0
    initial_speed: [8.0, 10.0]
    acceleration: [-5.0, 3.0]
    lane_changes:
      - direction: left
        start_time: [2.0, 3.0]
        duration: [2.0, 3.0]
      - direction: right
        start_time: [6.0, 7.0]
        duration: [2.0, 3.0]
  - id: slow_npc
    role: npc
    lane: 0
    position: [20.0, 30.0]
    initial_speed: [8.0, 10.0]
    acceleration: [-5.0, 3.0]
  - id: oncoming_npc
    role: npc
    lane: 1
    position: [150.0, 180.0]
    initial_speed: [10.0, 12.0]
    acceleration: [-2.0, 1.0]
min_ttc: 0.5
min_distance: 1.0
num_scenarios: 1
constraint_modes:
  min_ttc: ignore
  min_distance: ignore
"#;

    let scenario = common::generate_or_fail(yaml);

    let ego = scenario.get_actor("ego").expect("ego");
    let slow_npc = scenario.get_actor("slow_npc").expect("slow_npc");

    let ego_final = ego.states.last().expect("ego has states");
    let slow_final = slow_npc.states.last().expect("slow_npc has states");

    assert_eq!(
        ego_final.lane(),
        0,
        "ego should be back in its own lane (0) at the end, was {}",
        ego_final.lane()
    );
    assert!(
        ego_final.position().x > slow_final.position().x,
        "ego should have completed the overtake and be ahead of slow_npc by the end: \
         ego.x={:.3}, slow_npc.x={:.3}",
        ego_final.position().x,
        slow_final.position().x
    );
}

/// A *near miss* is by definition a scenario in which the safety constraints
/// hold. `head_on_near_miss.yaml` must generate with every constraint satisfied,
/// and it must set up the head-on geometry: the ego and `slow_npc` drive forward
/// and `oncoming_npc` drives the other way. No other test asserts
/// `all_constraints_satisfied` on this example.
#[test]
fn test_pass_near_miss_generation() {
    let scenario = near_miss();

    assert_eq!(scenario.scenario_type, "pass");
    assert_eq!(scenario.actors.len(), 3);

    // Ego exists
    let ego = scenario.get_actor("ego").expect("Should have ego");
    assert_eq!(ego.role, ActorRole::Ego);

    // Initial along-track velocity signs: ego and slow_npc forward, oncoming_npc backward.
    for (id, forward) in [("ego", true), ("slow_npc", true), ("oncoming_npc", false)] {
        let vx = scenario.get_actor(id).expect(id).states[0].velocity().vx;
        assert!(
            (vx > 0.0) == forward,
            "{id} should start with {} vx, got {vx}",
            if forward { "positive" } else { "negative" }
        );
    }

    // A near miss must actually be a near miss: no constraint may be violated.
    assert!(
        scenario.validation.all_constraints_satisfied,
        "head_on_near_miss must satisfy its constraints; min_ttc={:?}, \
         min_distance={:?}, violations={:?}",
        scenario.validation.min_ttc,
        scenario.validation.min_distance,
        scenario.validation.safety_violations
    );
    assert!(
        scenario.validation.safety_violations.is_empty(),
        "unexpected violations: {:?}",
        scenario.validation.safety_violations
    );
}

/// `head_on_collision.yaml` is the adversarial counterpart: it must be solvable
/// and its solution must actually breach the safety constraints.
#[test]
fn test_pass_collision_generation() {
    let scenario = common::generate_example("head_on_collision.yaml");

    assert_eq!(scenario.scenario_type, "pass");
    assert_eq!(scenario.actors.len(), 3);
    assert!(
        !scenario.validation.all_constraints_satisfied,
        "an adversarial collision scenario must report violated constraints; \
         min_ttc={:?}, min_distance={:?}",
        scenario.validation.min_ttc, scenario.validation.min_distance
    );
}

/// `speed_limits: [min, max]` holds at every step, not only at `t = 0`. The
/// forward-progress floors bound only the mean speed and the last step, so without
/// this key the slow vehicle of `head_on_near_miss.yaml` drove faster than the ego,
/// and the oncoming vehicle slowed to 4.1 m/s against `[10.0, 12.0]` (SW-50).
///
/// The test reads the limits from the spec, so a new value in an example does not
/// leave the assertion on an old number. `oncoming_npc` is in a backward lane (path `road_bwd`), so the
/// along-track check below covers a backward actor. The bicycle example is included
/// because `get_longitudinal_vel` is the signed along-track velocity in both
/// coordinate systems.
#[test]
fn test_pass_speed_limits_hold_at_every_step() {
    for example in ["head_on_near_miss.yaml", "head_on_near_miss_bicycle.yaml"] {
        let (scenario, spec) = common::generate_example_with_spec(example);

        let mut checked = Vec::new();
        for actor_spec in &spec.actors {
            let Some(limits) = &actor_spec.speed_limits else {
                continue;
            };
            let direction = spec.get_lane_direction(actor_spec.lane);
            checked.push((actor_spec.id.as_str(), direction));

            let (floor, ceiling) = (limits.min(), limits.max());
            let direction = f64::from(direction);
            let actor = scenario
                .get_actor(&actor_spec.id)
                .unwrap_or_else(|| panic!("{example}: missing actor {}", actor_spec.id));
            let series: Vec<f64> = actor
                .states
                .iter()
                .map(|s| direction * s.velocity().vx)
                .collect();

            for (step, along_track) in series.iter().enumerate() {
                assert!(
                    *along_track >= floor - 1e-6 && *along_track <= ceiling + 1e-6,
                    "{example}: {} has speed_limits [{floor}, {ceiling}], so its \
                     along-track speed must stay in that range at every step; step \
                     {step} is {along_track:.3}; series: {series:?}",
                    actor_spec.id,
                );
            }
        }

        assert_eq!(
            checked,
            [("slow_npc", 1), ("oncoming_npc", -1)],
            "{example} must set speed_limits on slow_npc and on the backward oncoming_npc"
        );
    }
}

/// `speed_limits` is opt-in for each actor, and the ego of a `head_on_*` example does not
/// set it. The ego is the vehicle under test and must be free to brake hard. This
/// test reads the example spec only: it guards the declaration, not the solver.
#[test]
fn test_pass_near_miss_spec_does_not_give_the_ego_speed_limits() {
    let spec = common::parse_example("head_on_near_miss.yaml");

    let ego = spec
        .actors
        .iter()
        .find(|a| a.role == ActorRole::Ego)
        .expect("head_on_near_miss.yaml has an ego");

    assert!(
        ego.speed_limits.is_none(),
        "the ego must not have speed_limits: it is the vehicle under test \
         and has to stay free to brake"
    );
}
