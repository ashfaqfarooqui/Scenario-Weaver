//! The `crossing_conflict` scenario type (SWJ-26, SWP-31): zone exclusion, zone order and PET
//! on a `t_junction` road. The YAML gives the path of each actor and the roles
//! `behavior.first` and `behavior.second`.
//!
//! The checks read the trajectory only. The zone of each path comes from the closed form of
//! the T-junction geometry (`common::invariants::junction_zone`), not from the lane graph of
//! the crate. Each scenario comes from `common::generate_or_fail`, thus it passes the
//! invariants of `tests/common/invariants.rs`.

mod common;

use common::invariants::{junction_zone, steps_in_zone, LEFT_TURN, STRAIGHT_SB};
use scenario_weaver::dsl::types::{RoadSpec, TJunctionSpec};
use scenario_weaver::error::ScenarioGenError;
use scenario_weaver::scenario::model::{Scenario, ViolationKind};
use scenario_weaver::GenerateOptions;

const LANE_WIDTH: f64 = 3.5;
const CORNER: f64 = 2.0;
const ARM: f64 = 50.0;
const TIME_STEP: f64 = 0.25;
const PET_MIN: f64 = 1.0;
/// `ceil(PET_MIN / TIME_STEP)`.
const PET_MIN_STEPS: usize = 4;
/// The T-junction of each spec of this file.
const JUNCTION: TJunctionSpec = TJunctionSpec {
    lane_width: LANE_WIDTH,
    corner: CORNER,
    arm_length: ARM,
};

/// A `crossing_conflict` spec with the PET minimum of 1 s: the ego on `left_turn`, the NPC on
/// `straight_sb`, and the NPC first. `extra` is YAML that the spec adds at the top level.
fn spec_yaml(extra: &str) -> String {
    spec_yaml_with_pet(&format!("{{ min: {PET_MIN} }}"), extra)
}

/// A `crossing_conflict` spec with the value `pet` of the key `pet`.
fn spec_yaml_with_pet(pet: &str, extra: &str) -> String {
    format!(
        r#"
scenario_type: crossing_conflict
time_step: {TIME_STEP}
duration: 7.0
num_scenarios: 1
road:
  t_junction: {{ lane_width: {LANE_WIDTH}, corner: {CORNER}, arm_length: {ARM} }}
pet: {pet}
behavior: {{ first: npc, second: ego }}
actors:
  - id: ego
    role: ego
    path: left_turn
    distance_to_zone: [8.0, 15.0]
    initial_speed: [3.0, 5.0]
    acceleration: [-3.0, 2.0]
  - id: npc
    role: npc
    path: straight_sb
    distance_to_zone: [5.0, 15.0]
    initial_speed: [6.0, 9.0]
    acceleration: [-3.0, 2.0]
{extra}
"#
    )
}

/// The steps at which the actor `id` is in the zone of its path against `other`.
fn steps_in(scenario: &Scenario, id: &str, path: &str, other: &str) -> Vec<i64> {
    let actor = scenario
        .get_actor(id)
        .unwrap_or_else(|| panic!("no actor {id}"));
    let zone = junction_zone(&JUNCTION, path, other).expect("a zone of the T-junction");
    steps_in_zone(actor, zone)
}

/// The path of each actor of [`spec_yaml`].
fn path_of(id: &str) -> &'static str {
    if id == "ego" {
        LEFT_TURN
    } else {
        STRAIGHT_SB
    }
}

/// The zone order and the PET in steps, from the trajectory, for the roles `first` and
/// `second` (actor ids): the last step of `first` in its zone, the first step of `second` in
/// its zone, and the PET (the first step of `second` in its zone minus the first step after
/// `first` is out of its zone).
///
/// The PET in steps of `validation.pet` must be this PET.
fn order_and_pet(scenario: &Scenario, [first, second]: [&str; 2]) -> (i64, i64, i64) {
    let first_steps = steps_in(scenario, first, path_of(first), path_of(second));
    let second_steps = steps_in(scenario, second, path_of(second), path_of(first));
    let first_last = *first_steps.last().expect("the first actor is in its zone");
    let second_first = *second_steps
        .first()
        .expect("the second actor is in its zone");
    let pet = second_first - (first_last + 1);
    let [reported] = scenario.validation.pet.as_slice() else {
        panic!("one PET entry: {:?}", scenario.validation.pet);
    };
    assert_eq!(
        reported.steps,
        Some(pet),
        "validation.pet must be the PET of the trajectory"
    );
    (first_last, second_first, pet)
}

/// The actor `behavior.first` is out of its zone before the actor `behavior.second` is in its
/// zone, and the PET in steps is at least the PET minimum, in each coordinate system (D18).
/// With `pet.max`, the PET is at most `floor(max / time_step)` steps. The roles are data
/// (D20 (a)): with `first: ego`, the ego passes first on the same two paths.
#[test]
fn the_first_actor_clears_the_zone_a_pet_before_the_second_enters() {
    let bicycle = "coordinate_system: bicycle\nbicycle_config:\n  default_wheelbase: 2.7\n  \
                   default_max_steering_angle: 0.6\n  default_max_steering_rate: 0.5";
    let npc_first = ["npc", "ego"];
    let ego_first = ["ego", "npc"];
    // (name, YAML, roles [first, second], PET maximum in steps)
    let rows = [
        ("cartesian", spec_yaml(""), npc_first, None),
        ("bicycle", spec_yaml(bicycle), npc_first, None),
        (
            "pet.max 1.5 s",
            spec_yaml_with_pet(&format!("{{ min: {PET_MIN}, max: 1.5 }}"), ""),
            npc_first,
            Some(6),
        ),
        (
            "the ego first",
            spec_yaml("").replacen(
                "behavior: { first: npc, second: ego }",
                "behavior: { first: ego, second: npc }",
                1,
            ),
            ego_first,
            None,
        ),
    ];
    for (name, yaml, roles, max_steps) in rows {
        let scenario = common::generate_or_fail(&yaml);
        assert!(
            matches!(scenario.road, RoadSpec::TJunction(_)),
            "{name}: a junction"
        );
        let (first_last, second_first, pet) = order_and_pet(&scenario, roles);
        assert!(
            first_last < second_first,
            "{name}: {} is in its zone at step {first_last}, {} enters at step {second_first}",
            roles[0],
            roles[1]
        );
        assert!(
            pet >= PET_MIN_STEPS as i64,
            "{name}: PET {pet} steps, below the minimum of {PET_MIN_STEPS}"
        );
        if let Some(max_steps) = max_steps {
            assert!(
                pet <= max_steps,
                "{name}: PET {pet} steps, above the maximum of {max_steps}"
            );
        }
    }
}

/// With `constraint_modes.pet: violate`, the PET is below the minimum, and the validator
/// reports it as a PET violation. The order holds, because `zone_order` stays `enforce`.
#[test]
fn a_violated_pet_is_below_the_minimum() {
    let yaml = spec_yaml("constraint_modes: { pet: violate }");
    let scenario = common::generate_or_fail(&yaml);
    let (npc_last, ego_first, pet) = order_and_pet(&scenario, ["npc", "ego"]);
    assert!(npc_last < ego_first, "the order must still hold");
    assert!(
        pet < PET_MIN_STEPS as i64,
        "PET {pet} steps: Violate needs fewer than {PET_MIN_STEPS}"
    );
    let validation = &scenario.validation;
    let kinds: Vec<ViolationKind> = validation.violations.iter().map(|v| v.kind).collect();
    assert_eq!(
        kinds,
        [ViolationKind::Pet],
        "the validator must report the PET and nothing else: {:?}",
        validation.safety_violations
    );
    assert!(!validation.all_constraints_satisfied);
}

/// A junction state off the `d` band of its path fails `Containment`, and only that check.
/// The perturbation moves every state of the ego one lane width to the left, in `d` and in
/// the world (through the map of the crate). The kinematics, the path frame and the PET do
/// not change.
#[test]
fn a_junction_state_off_its_band_fails_containment() {
    use common::{check_scenario_invariants, Invariant};
    let (scenario, spec) = common::generate_yaml_with_spec(&spec_yaml(""));
    let mut moved = scenario.clone();
    let ego = moved
        .actors
        .iter()
        .position(|a| a.id == "ego")
        .expect("an ego");
    for i in 0..moved.actors[ego].states.len() {
        let frenet = {
            let state = &mut moved.actors[ego].states[i];
            let frenet = state.frenet.as_mut().expect("a path frame");
            frenet.d += LANE_WIDTH;
            frenet.clone()
        };
        let (p, v, a) =
            scenario_weaver::path_state_to_world(&moved, &frenet).expect("a path of the road");
        let cartesian = &mut moved.actors[ego].states[i].cartesian;
        (
            cartesian.position,
            cartesian.velocity,
            cartesian.acceleration,
        ) = (p, v, a);
    }
    let fired: std::collections::BTreeSet<Invariant> = check_scenario_invariants(&moved, &spec)
        .iter()
        .map(|v| v.invariant)
        .collect();
    assert_eq!(fired, [Invariant::Containment].into());
}

/// The pair of a `crossing_conflict` run crosses, thus it has no shared frame. The encoder
/// asserts no pair bound on it, and the validator measures none. Thus the invariants judge
/// no `max_relative_velocity` on it (SWJ-54). `crossing_conflict` rejects the key, so the
/// test sets it on the spec after the generation. A bound of 0 m/s with the mode `enforce`
/// is broken at each step by a reading that compares the speeds on the two paths: the ego
/// starts at 3 to 5 m/s and the NPC at 6 to 9 m/s.
#[test]
fn the_invariants_judge_no_relative_speed_on_a_crossing_pair() {
    let (scenario, mut spec) = common::generate_yaml_with_spec(&spec_yaml(""));
    spec.max_relative_velocity = Some(0.0);
    let found = common::check_scenario_invariants(&scenario, &spec);
    assert!(
        found.is_empty(),
        "a crossing pair has no relative speed to judge: {found:?}"
    );
}

/// Each error of a junction spec names its key: a straight-road key on a junction, a pair key
/// that needs a shared frame, a start that the junction cannot place, a missing PET, a missing
/// or doubled role, paths that do not cross, and `crossing_conflict` on a straight road. The
/// pair of a `crossing_conflict` run crosses, thus the encoder does not bound
/// `max_relative_velocity` there and the validator does not check it.
#[test]
fn each_junction_spec_error_names_its_key() {
    let base = spec_yaml("");
    let rows: [(&str, String, &str); 14] = [
        (
            "lane on a junction actor",
            base.replacen("    role: ego\n", "    role: ego\n    lane: 0\n", 1),
            "Actor ego: a `t_junction` road takes no `lane`",
        ),
        (
            "direction on a junction actor",
            base.replacen("    role: npc\n", "    role: npc\n    direction: 1\n", 1),
            "remove `direction`, or set `path:`",
        ),
        (
            "min_ttc on a junction",
            spec_yaml("min_ttc: 2.0"),
            "a `t_junction` road takes no `min_ttc`",
        ),
        (
            "max_relative_velocity on a junction",
            spec_yaml("max_relative_velocity: 5.0"),
            "crossing_conflict takes no `max_relative_velocity`: the paths of the two actors \
             cross and have no shared frame",
        ),
        (
            "min_ttc mode on a junction",
            spec_yaml("constraint_modes: { min_ttc: violate }"),
            "a `t_junction` road takes no `constraint_modes.min_ttc`: use `constraint_modes.pet`",
        ),
        (
            "min_ttc mode enforce on a junction",
            spec_yaml("constraint_modes: { min_ttc: enforce }"),
            "a `t_junction` road takes no `constraint_modes.min_ttc`: use `constraint_modes.pet`",
        ),
        (
            "min_distance mode on a junction",
            spec_yaml("constraint_modes: { min_distance: ignore }"),
            "a `t_junction` road takes no `constraint_modes.min_distance`: use \
             `constraint_modes.zone_order`",
        ),
        (
            "no distance_to_zone",
            base.replacen("    distance_to_zone: [8.0, 15.0]\n", "", 1),
            "Actor ego: a `t_junction` road needs `distance_to_zone`",
        ),
        (
            "distance_to_zone past the start of the path",
            base.replacen("[5.0, 15.0]", "[5.0, 60.0]", 1),
            "Actor npc: distance_to_zone 60 is longer than the 50 m of the path before the zone",
        ),
        (
            "no pet",
            base.replacen("pet: { min: 1 }\n", "", 1),
            "crossing_conflict requires `pet: { min: <s> }`",
        ),
        (
            "paths that merge",
            base.replacen("path: straight_sb", "path: straight_nb", 1),
            "crossing_conflict needs the paths of `npc` and `ego` to cross (relation \
             Crossing), but their paths `straight_nb` and `left_turn` have the relation Merge",
        ),
        (
            "no behavior.first",
            base.replacen("first: npc, ", "", 1),
            "crossing_conflict requires `behavior.first`",
        ),
        (
            "one actor in both roles",
            base.replacen("second: ego", "second: npc", 1),
            "crossing_conflict: `behavior.first` and `behavior.second` are both `npc`",
        ),
        (
            "crossing_conflict on a straight road",
            common::load_example("cut_in_left.yaml").replacen(
                "scenario_type: enter_lead",
                "scenario_type: crossing_conflict\npet: { min: 1.0 }\n\
                 behavior: { first: npc, second: ego }",
                1,
            ),
            "but their paths `road_fwd` and `road_fwd` have the relation Parallel",
        ),
    ];
    for (name, yaml, expected) in rows {
        let result = scenario_weaver::dsl::parser::parse_yaml(&yaml).and_then(|spec| {
            scenario_weaver::generate_single_scenario_from_spec(spec, &GenerateOptions::default())
        });
        // A key error comes from the serde path and keeps its line and column. The other
        // errors come from validation.
        let message = match result {
            Err(ScenarioGenError::InvalidSpec(message)) => message,
            Err(ScenarioGenError::YamlParse(error)) => error.to_string(),
            other => panic!("{name}: expected an error, got {:?}", other.map(|_| ())),
        };
        assert!(
            message.contains(expected),
            "{name}: `{message}` lacks `{expected}`"
        );
    }
}

/// A wrong type under `distance_to_zone` is a YAML error that names the line of the key, as
/// it is on a straight road. The YAML error tells the user where to look.
#[test]
fn test_a_wrong_type_under_distance_to_zone_names_its_line() {
    let yaml = spec_yaml("").replacen("[8.0, 15.0]", "fast", 1);
    let line = yaml
        .lines()
        .position(|text| text.contains("distance_to_zone: fast"))
        .expect("the YAML has the wrong value")
        + 1;
    match scenario_weaver::dsl::parser::parse_yaml(&yaml) {
        Err(ScenarioGenError::YamlParse(error)) => {
            let message = error.to_string();
            assert!(
                message.contains(&format!("line {line}")),
                "`{message}` lacks `line {line}`"
            );
        }
        other => panic!("expected YamlParse, got {:?}", other.map(|_| ())),
    }
}

/// A batch of three junction scenarios has three different starts, and the diversity score is
/// above 0.05. The strata and the score read `s`, not the world `x`: at the
/// junction the world `x` of the two paths is not the distance along the path.
#[test]
fn a_batch_of_three_differs_in_its_start_and_scores_above_zero() {
    // The ego is fixed, thus only the NPC adds to the score. The NPC drives straight south,
    // thus its world `x` is constant: a score from the world `x` is 0.
    let yaml = spec_yaml("")
        .replacen("num_scenarios: 1", "num_scenarios: 3", 1)
        .replacen("[8.0, 15.0]", "10.0", 1)
        .replacen("[3.0, 5.0]", "4.0", 1);
    let spec = scenario_weaver::dsl::parser::parse_yaml(&yaml).expect("a valid spec");
    let scenarios = common::generate_multiple_or_fail(&yaml, 3);
    // The start (`s`, `s_dot`) of each actor, in the order of the scenarios.
    let starts: Vec<Vec<(f64, f64)>> = scenarios
        .iter()
        .map(|scenario| {
            ["ego", "npc"]
                .map(|id| {
                    let state = &scenario.get_actor(id).expect("an actor").states[0];
                    let frenet = state.frenet.as_ref().expect("a path frame");
                    (frenet.s, frenet.s_dot)
                })
                .to_vec()
        })
        .collect();
    // The blocking clause: two scenarios differ in the start of at least one actor, by more
    // than 0.5 m in `s` or 0.2 m/s in `s_dot`.
    for (i, a) in starts.iter().enumerate() {
        for b in &starts[i + 1..] {
            let differs = a
                .iter()
                .zip(b)
                .any(|(x, y)| (x.0 - y.0).abs() > 0.5 || (x.1 - y.1).abs() > 0.2);
            assert!(differs, "equal starts in one batch: {starts:?}");
        }
    }
    let diversity = scenario_weaver::scenario::scenario_diversity(&spec, &scenarios);
    let min = diversity.min_pairwise_distance.expect("three scenarios");
    // The three NPC starts are at least 0.5 m apart in a range of 10 m.
    assert!(min > 0.05, "min pairwise distance {min}: {diversity}");
}

/// The validator and the invariants read the speed of a junction run on the path of each
/// actor: `|s_dot|`, as the encoder does. The NPC drives south, thus its world `vx` is near 0
/// at each step, but its `s_dot` is the speed along its path.
///
/// The validator must flag only the steps with `|s_dot|` below `min_velocity`, and not each
/// NPC step with a small `|vx|`:
/// - With `violate`, the solver puts `|s_dot|` below the minimum at one step or more.
/// - With `enforce`, `|s_dot|` stays above the minimum. The invariants of
///   `common::generate_or_fail` must accept this run, although `|vx|` of the NPC is below it.
#[test]
fn the_validator_reads_the_speed_along_the_path() {
    // (mode, minimum speed)
    let rows = [("violate", 3.0), ("enforce", 1.0)];
    for (mode, min_velocity) in rows {
        let yaml = spec_yaml(&format!(
            "min_velocity: {min_velocity}\nconstraint_modes: {{ min_velocity: {mode} }}"
        ));
        let scenario = common::generate_or_fail(&yaml);
        let flagged: Vec<(&str, f64)> = scenario
            .validation
            .violations
            .iter()
            .filter(|v| v.kind == ViolationKind::Velocity)
            .map(|v| (v.actors[0].as_str(), v.time))
            .collect();
        let is_flagged = |id: &str, time: f64| flagged.iter().any(|&(a, t)| a == id && t == time);

        let mut npc_fast_steps = 0;
        for actor in &scenario.actors {
            for state in &actor.states {
                let s_dot = state.frenet.as_ref().expect("a path frame").s_dot.abs();
                let flagged_here = is_flagged(&actor.id, state.time);
                if flagged_here {
                    assert!(
                        s_dot < min_velocity,
                        "{mode}: {} at t={}: flagged, but |s_dot| = {s_dot}",
                        actor.id,
                        state.time
                    );
                }
                if s_dot > min_velocity + 0.01 {
                    assert!(
                        !flagged_here,
                        "{mode}: {} at t={}: |s_dot| = {s_dot} is above {min_velocity}, but \
                         flagged",
                        actor.id, state.time
                    );
                    if actor.id == "npc" {
                        // The precondition: `|vx|` alone gives a false violation here.
                        assert!(
                            state.velocity().vx.abs() < min_velocity,
                            "{mode}: the NPC drives south"
                        );
                        npc_fast_steps += 1;
                    }
                }
            }
        }
        assert!(
            npc_fast_steps > 0,
            "{mode}: the NPC needs a step above the minimum"
        );
        assert_eq!(
            flagged.is_empty(),
            mode == "enforce",
            "{mode}: the flagged steps are {flagged:?}"
        );
    }
}

/// A spec that the code changes after the parse starts each actor at the `s` that its
/// `distance_to_zone` gives, as a spec from `parse_yaml` does. The zone of `straight_sb`
/// against `left_turn` starts at `arm_length` (`junction_zone`), thus an NPC at 12 m before the
/// zone starts at `s = 50 - 12 = 38`. The parse of the YAML places the NPC at 35 to 45 m
/// (`distance_to_zone: [5.0, 15.0]`); the change to 12 m must move the start.
#[test]
fn a_spec_changed_after_the_parse_starts_at_its_distance_to_zone() {
    use scenario_weaver::dsl::types::ValueOrRange;

    let mut spec = scenario_weaver::dsl::parser::parse_yaml(&spec_yaml("")).expect("a valid spec");
    let npc = spec
        .actors
        .iter_mut()
        .find(|actor| actor.id == "npc")
        .expect("an NPC");
    npc.distance_to_zone = Some(ValueOrRange::Value(12.0));

    let scenario =
        scenario_weaver::generate_single_scenario_from_spec(spec, &GenerateOptions::default())
            .expect("a scenario");
    let state = &scenario.get_actor("npc").expect("an NPC").states[0];
    let start = state.frenet.as_ref().expect("a path frame").s;
    let (zone_start, _) = junction_zone(&JUNCTION, STRAIGHT_SB, LEFT_TURN).expect("a zone");
    assert!(
        (start - (zone_start - 12.0)).abs() < 1e-6,
        "the NPC starts at s = {start}, not 12 m before the zone at {zone_start}"
    );
}
