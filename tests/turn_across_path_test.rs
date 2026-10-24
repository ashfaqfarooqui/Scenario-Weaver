//! The `turn_across_path` scenario type (SWJ-26): zone exclusion, zone order and PET on a
//! `t_junction` road.
//!
//! The checks read the trajectory only. The zone of each path comes from the closed form of
//! the T-junction geometry, not from the lane graph of the crate. The junction trajectory does
//! not pass the straight-road invariants of `tests/common/invariants.rs` yet (SWJ-28), thus
//! these tests use `generate_single_scenario`, the solver entry with no invariants.

mod common;

use scenario_weaver::error::ScenarioGenError;
use scenario_weaver::scenario::model::Scenario;

const LANE_WIDTH: f64 = 3.5;
const CORNER: f64 = 2.0;
const ARM: f64 = 50.0;
const TIME_STEP: f64 = 0.25;
const PET_MIN: f64 = 1.0;
/// `ceil(PET_MIN / TIME_STEP)`.
const PET_MIN_STEPS: usize = 4;
/// An `s` closer than this to a zone end is in the zone: the zones are closed intervals.
const TOL: f64 = 1e-9;

/// The zone of the left turn: the arc of radius `R = 1.5·w + c` from the angle at which its
/// outer edge meets the south-bound lane to its end. Derivation in
/// `src/road/mod.rs::t_junction_left_turn_crosses_the_south_bound_path_in_closed_form_zones`.
fn ego_zone() -> (f64, f64) {
    let r = 1.5 * LANE_WIDTH + CORNER;
    let start = ARM + r * (CORNER / (2.0 * LANE_WIDTH + CORNER)).asin();
    (start, ARM + r * std::f64::consts::FRAC_PI_2)
}

/// The zone of the straight south-bound path: from the edge of the junction area for
/// `2·sqrt(w·(w + c))`.
fn npc_zone() -> (f64, f64) {
    (ARM, ARM + 2.0 * (LANE_WIDTH * (LANE_WIDTH + CORNER)).sqrt())
}

/// A `turn_across_path` spec with the PET minimum of 1 s. `extra` is YAML that the spec adds
/// at the top level.
fn spec_yaml(extra: &str) -> String {
    spec_yaml_with_pet(&format!("{{ min: {PET_MIN} }}"), extra)
}

/// A `turn_across_path` spec with the value `pet` of the key `pet`.
fn spec_yaml_with_pet(pet: &str, extra: &str) -> String {
    format!(
        r#"
scenario_type: turn_across_path
time_step: {TIME_STEP}
duration: 7.0
num_scenarios: 1
road:
  t_junction: {{ lane_width: {LANE_WIDTH}, corner: {CORNER}, arm_length: {ARM} }}
pet: {pet}
actors:
  - id: ego
    role: ego
    distance_to_zone: [8.0, 15.0]
    initial_speed: [3.0, 5.0]
    acceleration: [-3.0, 2.0]
  - id: npc
    role: npc
    distance_to_zone: [5.0, 15.0]
    initial_speed: [6.0, 9.0]
    acceleration: [-3.0, 2.0]
{extra}
"#
    )
}

/// The steps at which the actor `id` is in the zone `[lo, hi]`, from the `s` of its path frame.
fn steps_in_zone(scenario: &Scenario, id: &str, (lo, hi): (f64, f64)) -> Vec<usize> {
    let actor = scenario
        .actors
        .iter()
        .find(|a| a.id == id)
        .unwrap_or_else(|| panic!("no actor {id}"));
    actor
        .states
        .iter()
        .enumerate()
        .filter(|(_, state)| {
            let s = state.frenet.as_ref().expect("a path frame").s;
            s >= lo - TOL && s <= hi + TOL
        })
        .map(|(t, _)| t)
        .collect()
}

/// The zone order and the PET in steps, from the trajectory: the last step of the NPC in its
/// zone, the first step of the ego in its zone, and the PET (the first step of the ego in
/// its zone minus the first step after the NPC is out of its zone).
fn order_and_pet(scenario: &Scenario) -> (usize, usize, i64) {
    let npc_steps = steps_in_zone(scenario, "npc", npc_zone());
    let ego_steps = steps_in_zone(scenario, "ego", ego_zone());
    let npc_last = *npc_steps.last().expect("the NPC is in its zone at a step");
    let ego_first = *ego_steps.first().expect("the ego is in its zone at a step");
    let pet = ego_first as i64 - (npc_last as i64 + 1);
    (npc_last, ego_first, pet)
}

/// The NPC is out of its zone before the ego is in its zone, and the PET in steps is at least
/// the PET minimum, in each coordinate system (D18). With `pet.max`, the PET is at most
/// `floor(max / time_step)` steps.
#[test]
fn the_npc_clears_the_zone_a_pet_before_the_ego_enters() {
    let bicycle = "coordinate_system: bicycle\nbicycle_config:\n  default_wheelbase: 2.7\n  \
                   default_max_steering_angle: 0.6\n  default_max_steering_rate: 0.5";
    // (name, YAML, PET maximum in steps)
    let rows = [
        ("cartesian", spec_yaml(""), None),
        ("bicycle", spec_yaml(bicycle), None),
        (
            "pet.max 1.5 s",
            spec_yaml_with_pet(&format!("{{ min: {PET_MIN}, max: 1.5 }}"), ""),
            Some(6),
        ),
    ];
    for (name, yaml, max_steps) in rows {
        let scenario = scenario_weaver::generate_single_scenario(&yaml)
            .unwrap_or_else(|e| panic!("{name}: the spec must solve: {e}"));
        let (npc_last, ego_first, pet) = order_and_pet(&scenario);
        assert!(
            npc_last < ego_first,
            "{name}: the NPC is in its zone at step {npc_last}, the ego enters at step \
             {ego_first}"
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

/// With `constraint_modes.pet: violate`, the PET is below the minimum. The order holds,
/// because `zone_order` stays `enforce`.
#[test]
fn a_violated_pet_is_below_the_minimum() {
    let yaml = spec_yaml("constraint_modes: { pet: violate }");
    let scenario =
        scenario_weaver::generate_single_scenario(&yaml).expect("the Violate spec must solve");
    let (npc_last, ego_first, pet) = order_and_pet(&scenario);
    assert!(npc_last < ego_first, "the order must still hold");
    assert!(
        pet < PET_MIN_STEPS as i64,
        "PET {pet} steps: Violate needs fewer than {PET_MIN_STEPS}"
    );
}

/// Each error of a junction spec names its key: a straight-road key on a junction, a start
/// that the junction cannot place, a missing PET, and `turn_across_path` on a straight road.
#[test]
fn each_junction_spec_error_names_its_key() {
    let base = spec_yaml("");
    let rows: [(&str, String, &str); 9] = [
        (
            "lane on a junction actor",
            base.replacen("    role: ego\n", "    role: ego\n    lane: 0\n", 1),
            "Actor ego: a `t_junction` road takes no `lane`",
        ),
        (
            "direction on a junction actor",
            base.replacen("    role: npc\n", "    role: npc\n    direction: 1\n", 1),
            "Actor npc: a `t_junction` road takes no `direction`",
        ),
        (
            "min_ttc on a junction",
            spec_yaml("min_ttc: 2.0"),
            "a `t_junction` road takes no `min_ttc`",
        ),
        (
            "min_ttc mode on a junction",
            spec_yaml("constraint_modes: { min_ttc: violate }"),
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
            "turn_across_path requires `pet: { min: <s> }`",
        ),
        (
            "turn_across_path on a straight road",
            common::load_example("cut_in_left.yaml").replacen(
                "scenario_type: cut_in_left",
                "scenario_type: turn_across_path",
                1,
            ),
            "scenario type `turn_across_path` does not accept a `straight` road",
        ),
    ];
    for (name, yaml, expected) in rows {
        let result = scenario_weaver::dsl::parser::parse_yaml(&yaml)
            .and_then(scenario_weaver::generate_single_scenario_from_spec);
        match result {
            Err(ScenarioGenError::InvalidSpec(message)) => assert!(
                message.contains(expected),
                "{name}: `{message}` lacks `{expected}`"
            ),
            other => panic!("{name}: expected InvalidSpec, got {:?}", other.map(|_| ())),
        }
    }
}
