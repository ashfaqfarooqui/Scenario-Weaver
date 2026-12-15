//! The `merge_conflict` scenario type (SWP-34, D22 (A)): two paths that merge on a
//! `t_junction` road. Before the merge point, the zone order and the PET on the overlap of
//! the two lanes. After the merge point, `min_distance` and the optional `min_ttc` on the
//! shared frame.
//!
//! Each scenario comes from `common::generate_or_fail`, thus it passes the invariants of
//! `tests/common/invariants.rs`. These judge each `constraint_modes` field against the
//! validator, and they derive each validator value again from the trajectory. The tests here
//! add what the invariants cannot see: that each bound is active (the optimizer pushes the
//! measure onto the bound and not past it), and that a `violate` mode gives the breach of its
//! own field.

mod common;

use scenario_weaver::error::ScenarioGenError;
use scenario_weaver::scenario::model::{Scenario, ViolationKind};

const TIME_STEP: f64 = 0.25;
const PET_MIN: f64 = 1.0;
/// `ceil(PET_MIN / TIME_STEP)`.
const PET_MIN_STEPS: i64 = 4;
const MIN_DISTANCE: f64 = 10.0;
const MIN_TTC: f64 = 2.0;
/// The tolerance of the invariants (`tests/common/invariants.rs::TOL`).
const TOL: f64 = 1e-6;

/// A `merge_conflict` spec: the ego on `ego_path`, the NPC on `npc_path`, the NPC first. The
/// PET minimum is 1 s and the gap minimum is 10 m. `extra` is YAML that the spec adds at the
/// top level.
fn spec_yaml_on(ego_path: &str, npc_path: &str, extra: &str) -> String {
    format!(
        r#"
scenario_type: merge_conflict
time_step: {TIME_STEP}
duration: 10.0
num_scenarios: 1
road:
  t_junction: {{ lane_width: 3.5, corner: 2.0, arm_length: 50.0 }}
pet: {{ min: {PET_MIN} }}
min_distance: {MIN_DISTANCE}
behavior: {{ first: npc, second: ego }}
actors:
  - id: ego
    role: ego
    path: {ego_path}
    distance_to_zone: [8.0, 15.0]
    initial_speed: [3.0, 5.0]
    speed_limits: [2.0, 10.0]
    acceleration: [-3.0, 2.0]
  - id: npc
    role: npc
    path: {npc_path}
    distance_to_zone: [5.0, 15.0]
    initial_speed: [6.0, 9.0]
    speed_limits: [3.0, 10.0]
    acceleration: [-3.0, 2.0]
{extra}
"#
    )
}

/// [`spec_yaml_on`] with the ego on `left_turn` and the NPC on `straight_nb`.
fn spec_yaml(extra: &str) -> String {
    spec_yaml_on("left_turn", "straight_nb", extra)
}

/// The PET in steps of the one pair of `scenario`, and the actor in its zone first.
fn pet_of(scenario: &Scenario) -> (i64, Option<String>) {
    let [pet] = scenario.validation.pet.as_slice() else {
        panic!("one PET entry: {:?}", scenario.validation.pet);
    };
    (
        pet.steps.expect("both actors are in their zones"),
        pet.first.clone(),
    )
}

/// The kinds of the violations that the validator reports for `scenario`.
fn kinds(scenario: &Scenario) -> Vec<ViolationKind> {
    scenario
        .validation
        .violations
        .iter()
        .map(|v| v.kind)
        .collect()
}

/// Two paths that do not merge give `InvalidSpec`, and the message names the two paths and
/// their relation: two paths that cross, two paths that split, and two paths that do not
/// meet.
#[test]
fn a_pair_of_paths_that_do_not_merge_is_invalid() {
    let rows = [
        ("straight_sb", "Crossing"),
        ("right_turn", "Split"),
        ("north_right", "None"),
    ];
    for (npc_path, relation) in rows {
        let yaml = spec_yaml_on("left_turn", npc_path, "");
        let result = scenario_weaver::dsl::parser::parse_yaml(&yaml).and_then(|spec| {
            scenario_weaver::generate_single_scenario_from_spec(
                spec,
                &scenario_weaver::GenerateOptions::default(),
            )
        });
        let Err(ScenarioGenError::InvalidSpec(message)) = result else {
            panic!(
                "{npc_path}: expected InvalidSpec, got {:?}",
                result.map(|_| ())
            );
        };
        let expected = format!(
            "merge_conflict needs the paths of `npc` and `ego` to merge (relation Merge), but \
             their paths `{npc_path}` and `left_turn` have the relation {relation}"
        );
        assert!(
            message.contains(&expected),
            "{npc_path}: `{message}` lacks `{expected}`"
        );
    }
}

/// The measure of one `enforce`d bound, and how near the optimizer comes to it.
enum Bound {
    /// The PET in steps is the minimum, exactly.
    PetOnTheMinimum,
    /// `validation.min_distance` is `min_distance`, exactly.
    GapOnTheMinimum,
    /// `validation.min_ttc` is measured. The invariants judge it against `min_ttc`.
    TtcMeasured,
}

/// With each bound `enforce`d, the optimizer pushes the measure of the bound down, and the
/// bound stops it. The invariants judge `enforce`: no step is below the bound. This test adds
/// that the bound is active. A bound that the encoder lost gives a measure below the bound:
///
/// - `minimize: pet` and `minimize: gap` stop on the bound.
/// - `maximize: relative_speed` makes the ego close fast on the NPC after the merge point.
///   With `min_ttc` the TTC stays above the bound. Without the TTC bound, the TTC of this
///   spec is 1.43 s, below `min_ttc` of 2 s. (`minimize: ttc` would test the bound more
///   directly, but it takes about 90 s on this spec.)
///
/// The PET rows also guard the zone order: with the order lost, the ego can go first, and
/// the smallest PET is then below the minimum.
#[test]
fn each_enforced_bound_stops_the_optimizer() {
    let rows = [
        (
            "pet, left turn",
            spec_yaml("optimize: { minimize: pet, actors: [ego, npc] }"),
            Bound::PetOnTheMinimum,
        ),
        (
            "pet, right turn",
            spec_yaml_on(
                "right_turn",
                "straight_sb",
                "optimize: { minimize: pet, actors: [ego, npc] }",
            ),
            Bound::PetOnTheMinimum,
        ),
        (
            "gap",
            spec_yaml("optimize: { minimize: gap, actors: [ego, npc] }"),
            Bound::GapOnTheMinimum,
        ),
        (
            "ttc",
            spec_yaml(&format!(
                "min_ttc: {MIN_TTC}\noptimize: {{ maximize: relative_speed, actors: [ego, npc] }}"
            )),
            Bound::TtcMeasured,
        ),
    ];
    for (name, yaml, bound) in rows {
        let scenario = common::generate_or_fail(&yaml);
        let validation = &scenario.validation;
        let (pet, first) = pet_of(&scenario);
        assert_eq!(first.as_deref(), Some("npc"), "{name}: the npc is first");
        let on_the_bound = |measured: Option<f64>, bound: f64| {
            let measured = measured.unwrap_or_else(|| panic!("{name}: the measure is evaluated"));
            assert!(
                (measured - bound).abs() <= TOL,
                "{name}: the optimizer stops at {measured}, not at the bound {bound}"
            );
        };
        match bound {
            Bound::PetOnTheMinimum => on_the_bound(Some(pet as f64), PET_MIN_STEPS as f64),
            Bound::GapOnTheMinimum => on_the_bound(validation.min_distance, MIN_DISTANCE),
            Bound::TtcMeasured => assert!(
                validation.min_ttc.is_some(),
                "{name}: the TTC is measured after the merge point"
            ),
        }
        assert!(
            validation.all_constraints_satisfied,
            "{name}: {:?}",
            validation.safety_violations
        );
    }
}

/// With `min_ttc`, the ego closes on the NPC after the merge point, thus the TTC is measured
/// and an `enforce`d `min_ttc` is not vacuous. The roles are data (D20 (a)): with
/// `first: ego`, the ego passes the merge point first, and the NPC closes on it.
#[test]
fn the_second_actor_closes_on_the_first_after_the_merge_point() {
    let min_ttc = format!("min_ttc: {MIN_TTC}");
    let ego_first = spec_yaml(&min_ttc).replacen(
        "behavior: { first: npc, second: ego }",
        "behavior: { first: ego, second: npc }",
        1,
    );
    for (name, yaml, first) in [
        ("npc first", spec_yaml(&min_ttc), "npc"),
        ("ego first", ego_first, "ego"),
    ] {
        let scenario = common::generate_or_fail(&yaml);
        let (pet, reported_first) = pet_of(&scenario);
        assert_eq!(reported_first.as_deref(), Some(first), "{name}: order");
        assert!(pet >= PET_MIN_STEPS, "{name}: PET {pet} steps");
        let ttc = scenario
            .validation
            .min_ttc
            .unwrap_or_else(|| panic!("{name}: the TTC is measured after the merge point"));
        assert!(ttc >= MIN_TTC - TOL, "{name}: TTC {ttc}");
    }
}

/// With `violate` on one field, the validator reports a breach of that field. The other
/// fields stay `enforce`. A breach of `zone_order` puts the ego in its zone first or at the
/// same step as the NPC, thus the PET is negative or the ego is first.
#[test]
fn each_violated_bound_gives_its_own_breach() {
    let min_ttc = format!("min_ttc: {MIN_TTC}");
    let rows = [
        (
            "pet",
            spec_yaml("constraint_modes: { pet: violate }"),
            ViolationKind::Pet,
        ),
        (
            "min_distance",
            spec_yaml("constraint_modes: { min_distance: violate }"),
            ViolationKind::Distance,
        ),
        (
            "min_ttc",
            spec_yaml(&format!(
                "{min_ttc}\nconstraint_modes: {{ min_ttc: violate }}"
            )),
            ViolationKind::Ttc,
        ),
    ];
    for (name, yaml, kind) in rows {
        let scenario = common::generate_or_fail(&yaml);
        assert!(
            kinds(&scenario).contains(&kind),
            "{name}: no {kind:?} breach in {:?}",
            scenario.validation.safety_violations
        );
    }

    let scenario = common::generate_or_fail(&spec_yaml(
        "constraint_modes: { zone_order: violate, pet: ignore }",
    ));
    let (pet, first) = pet_of(&scenario);
    assert!(
        pet < 0 || first.as_deref() != Some("npc"),
        "zone_order: PET {pet} steps with {first:?} first; violate needs the ego first or \
         both in their zones at one step"
    );
}
