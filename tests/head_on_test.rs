//! Integration tests for the head_on scenario type.

mod common;

use scenario_weaver::dsl::types::ActorRole;
use scenario_weaver::scenario::model::Scenario;

fn near_miss() -> Scenario {
    common::generate_example("head_on_near_miss.yaml")
}

/// SW-47: `HeadOnModel::generate_ltl` used to be `Ok(LTLFormula::True)` — no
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
/// exactly that model. After SW-47, `generate_ltl` requires the ego to end up
/// back in its own lane *and* ahead of `slow_npc`, which forbids it.
#[test]
fn test_head_on_ego_forced_to_complete_overtake() {
    let yaml = r#"
scenario_type: head_on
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
    direction: 1
    acceleration: [-5.0, 3.0]
    lane_changes:
      - direction: right
        start_time: [2.0, 3.0]
        duration: [2.0, 3.0]
      - direction: left
        start_time: [6.0, 7.0]
        duration: [2.0, 3.0]
  - id: slow_npc
    role: npc
    lane: 0
    position: [20.0, 30.0]
    initial_speed: [8.0, 10.0]
    direction: 1
    acceleration: [-5.0, 3.0]
  - id: oncoming_npc
    role: npc
    lane: 1
    position: [150.0, 180.0]
    initial_speed: [10.0, 12.0]
    direction: -1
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
fn test_head_on_near_miss_generation() {
    let scenario = near_miss();

    assert_eq!(scenario.scenario_type, "head_on");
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
fn test_head_on_collision_generation() {
    let scenario = common::generate_example("head_on_collision.yaml");

    assert_eq!(scenario.scenario_type, "head_on");
    assert_eq!(scenario.actors.len(), 3);
    assert!(
        !scenario.validation.all_constraints_satisfied,
        "an adversarial collision scenario must report violated constraints; \
         min_ttc={:?}, min_distance={:?}",
        scenario.validation.min_ttc, scenario.validation.min_distance
    );
}

/// SW-50: the SW-39/SW-40 floors bound the *average* over the horizon and the
/// *final* step; nothing bounded the steps in between. On the shipped
/// `head_on_near_miss.yaml` at `2c7c8fc` the oncoming vehicle decayed
/// monotonically from -12.0 to -4.1 m/s against a declared `[10.0, 12.0]`
/// (riding `TERMINAL_SPEED_FRACTION` back up to exactly -5.0 at the horizon),
/// and the "slow vehicle motivating overtake" reached 13.5 m/s against a
/// declared `[6.0, 8.0]` — 69% over its own maximum, and faster than the ego's
/// declared 12.0. The overtake was still enforced (SW-47); its motivation was
/// not.
///
/// Both actors now carry `behavior.speed_retention: 1.0`, which asserts the
/// declared band as a two-sided per-step bound on along-track speed. This test
/// reads the fraction and the band out of the spec rather than restating them,
/// so re-tuning either example cannot leave the assertion checking a stale
/// number — and it checks **every** step, which is the whole point: the
/// pre-SW-50 trajectory satisfied a terminal-step check and violated this one
/// at 17 of its 21 steps.
///
/// The bicycle example is included because `get_longitudinal_vel` is the signed
/// along-track velocity in both coordinate frames (Cartesian `vx`; the bicycle
/// model's `longitudinal_vel = direction * speed_v`), so the retention bound is
/// asserted frame-independently and both frames should honour it.
#[test]
fn test_head_on_speed_retention_holds_the_declared_band_at_every_step() {
    for example in ["head_on_near_miss.yaml", "head_on_near_miss_bicycle.yaml"] {
        let (scenario, spec) = common::generate_example_with_spec(example);

        let mut actors_checked = 0;
        for actor_spec in &spec.actors {
            let Some(fraction) = actor_spec.speed_retention() else {
                continue;
            };
            actors_checked += 1;

            let floor = fraction * actor_spec.initial_speed.min();
            let ceiling = actor_spec.initial_speed.max() / fraction;
            let direction = f64::from(actor_spec.direction);
            let actor = scenario
                .get_actor(&actor_spec.id)
                .unwrap_or_else(|| panic!("{example}: missing actor {}", actor_spec.id));

            for (step, state) in actor.states.iter().enumerate() {
                let along_track = direction * state.velocity().vx;
                assert!(
                    along_track >= floor - 1e-6 && along_track <= ceiling + 1e-6,
                    "{example}: {} declares speed_retention {fraction} over speed \
                     [{:.1}, {:.1}], so its along-track speed must stay within \
                     [{floor:.3}, {ceiling:.3}] m/s at every step — step {step} is \
                     {along_track:.3}; series: {:?}",
                    actor_spec.id,
                    actor_spec.initial_speed.min(),
                    actor_spec.initial_speed.max(),
                    actor
                        .states
                        .iter()
                        .map(|s| direction * s.velocity().vx)
                        .collect::<Vec<_>>()
                );
            }
        }

        assert_eq!(
            actors_checked, 2,
            "{example} should declare speed_retention on slow_npc and oncoming_npc; \
             found {actors_checked} actor(s) with the key"
        );
    }
}

/// SW-50, the other half of the same property: the retention band is **opt-in
/// per actor**, and the ego of a head-on example does not carry it. That is
/// deliberate — the ego is the vehicle under test and must stay free to brake
/// hard, which is exactly what `encode_forward_progress`'s doc comment refuses
/// to forbid globally and what SW-40 had to reopen for a declared braking
/// manoeuvre. This test reads the example spec only: it guards the declaration, not
/// the solver's behaviour for the ego.
#[test]
fn test_head_on_near_miss_spec_does_not_opt_the_ego_in_to_speed_retention() {
    let spec = common::parse_example("head_on_near_miss.yaml");

    let ego = spec
        .actors
        .iter()
        .find(|a| a.role == ActorRole::Ego)
        .expect("head_on_near_miss.yaml has an ego");

    assert!(
        ego.speed_retention().is_none(),
        "the ego must not opt in to speed retention: it is the vehicle under test \
         and has to stay free to brake"
    );
}
