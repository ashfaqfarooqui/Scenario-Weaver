//! `min_lateral_distance` on a pedestrian crossing: encoded, guarded on
//! longitudinal relevance, and measured the same way. The guard moved
//! to `scenarios::lateral_relevance_window`, and it now applies to every
//! actor pair of every scenario type, not only to pedestrians.
//!
//! The first fix made `PedestrianCrossingModel::generate_safety` stop silently
//! dropping the field — before it, a spec that set `min_lateral_distance` in
//! any constraint mode got exactly the same encoding as one that omitted it.
//!
//! The second fix made the constraint mean something. The first fix lowered it as an
//! *unguarded* `|py_ego − py_ped| >= d` at every step, and for a perpendicular
//! crossing that is self-contradictory: the pedestrian's path runs through
//! `py_ego`, so a continuous crossing has `|dy| = 0` at some instant. It was
//! satisfiable only because the trajectory is *sampled*, with a ceiling of
//! `(v_ped × time_step) / 2` — the half-hop the pedestrian takes across the
//! forbidden band between two samples. Measured at HEAD before the fix:
//!
//! ```text
//! pedestrian_crossing.yaml (v_ped <= 1.5, time_step 0.30)  d = 0.22  SAT
//! pedestrian_crossing.yaml (v_ped <= 1.5, time_step 0.30)  d = 0.25  UNSAT
//! pedestrian_crossing.yaml (v_ped <= 1.5, time_step 0.15)  d = 0.22  UNSAT
//! pedestrian_crossing.yaml (v_ped <= 1.5, time_step 0.15)  d = 0.11  SAT
//! pedestrian_wide_road.yaml (v_ped <= 1.4, time_step 0.40) d = 0.25  SAT
//! pedestrian_wide_road.yaml (v_ped <= 1.4, time_step 0.20) d = 0.25  UNSAT
//! ```
//!
//! — a feasible set that is a function of the discretisation, not of the
//! physics, and in which every value a user would plausibly author (`2.0`, the
//! same order as the `min_distance: 2.0` beside it in the example) is UNSAT by
//! construction. **This file used to encode that ceiling as its own threshold**
//! (0.4 m, recalibrated to 0.25 m when the walking speed was fixed). The
//! number was the symptom; the guard is the finding, and the thresholds below
//! are deliberately physically meaningful values rather than half-hops.
//!
//! The constraint is now
//!
//! ```text
//! G( |dx| <= W  =>  |dy| >= min_lateral_distance )
//! ```
//!
//! with `W = scenarios::lateral_relevance_window(spec)` (`src/scenarios/mod.rs`) — lowered as
//! the equivalent box `RectangularDistanceGT { threshold_x: W, threshold_y: d }`.
//!
//! `pedestrian_wide_road.yaml` is used for most cases rather than
//! `pedestrian_crossing.yaml` because it puts the ego in lane 1 and the
//! pedestrian in lane 0, so the pair's `py` values start further apart and the
//! crossing has more road to cover; `pedestrian_crossing.yaml` carries the
//! sampling-independence case, which is where its finer `time_step` matters.

mod common;

use scenario_weaver::dsl::types::{
    Constraint, ConstraintMode, ConstraintModes, ConstraintShorthand, ScenarioSpec,
};
use scenario_weaver::scenario::model::Scenario;

/// Every constraint but `min_lateral_distance` ignored, so only the
/// constraint under test can affect satisfiability or its reported metric.
fn modes_isolating_lateral(min_lateral_distance: ConstraintMode) -> ConstraintModes {
    ConstraintModes::Shorthand(ConstraintShorthand::IgnoreAll)
        .with_mode(Constraint::MinLateralDistance, min_lateral_distance)
}

/// `(|dx|, |dy|)` between the pedestrian and the ego at every step.
fn separations(scenario: &Scenario, ped_id: &str) -> Vec<(f64, f64)> {
    let ped = scenario.get_actor(ped_id).expect("pedestrian actor");
    let ego = scenario.get_actor("ego").expect("ego actor");
    ped.states
        .iter()
        .zip(&ego.states)
        .map(|(p, e)| {
            (
                (p.position().x - e.position().x).abs(),
                (p.position().y - e.position().y).abs(),
            )
        })
        .collect()
}

/// A physically meaningful lateral clearance — the same order as the
/// `min_distance` sitting beside it in both example specs, and roughly a
/// vehicle's half-width plus a margin. Under the earlier unguarded lowering
/// every value at this scale was UNSAT by construction.
const MEANINGFUL_CLEARANCE: f64 = 2.0;

/// A physically meaningful value is now satisfiable, and the shipped
/// trajectory honours the guarded property (the `ConstraintModes` invariant).
///
/// This is the regression test for the core claim of the guard. Against the pre-fix
/// (unguarded) lowering this spec is `Unsatisfiable` — verified by running it —
/// because the pedestrian has to walk through `py_ego` and the unguarded form
/// forbids `|dy| < 2.0` at every step of that walk.
///
/// The validator must measure the guarded property too. If it measured the
/// unguarded `|dy| >= d`, it would report the approach phase, where the encoder
/// asserts nothing, as lateral-distance violations, and this `enforce`d spec
/// would ship with `all_constraints_satisfied: false`. The generator's
/// `Invariant::ConstraintModes` rejects any lateral-distance violation here;
/// the last assertion below checks the reported flag.
#[test]
fn a_meaningful_min_lateral_distance_is_satisfiable_and_guarded() {
    let mut spec = common::parse_example("pedestrian_wide_road.yaml");
    spec.constraint_modes = modes_isolating_lateral(ConstraintMode::Enforce);
    spec.min_lateral_distance = Some(MEANINGFUL_CLEARANCE);
    let window = common::invariants::lateral_relevance_window(&spec);

    let scenario = common::generate_spec_or_fail(spec);

    let pairs = separations(&scenario, "ped");

    // The guarded property at every step is the `ConstraintModes` invariant that
    // `generate_spec_or_fail` runs. Here the guard must not be vacuous: some step is
    // inside the window, so `enforce` does work and the ego is not always somewhere else.
    let guarded_steps = pairs.iter().filter(|(dx, _)| *dx < window).count();
    assert!(
        guarded_steps > 0,
        "no step fell inside the {window:.2} m relevance window, so the enforced \
         constraint was vacuously true"
    );

    // ...and the pedestrian really does traverse the ego's lateral position —
    // which is the whole reason the unguarded form could not work. It may only
    // do so outside the window.
    let closest = pairs
        .iter()
        .map(|(_, dy)| *dy)
        .fold(f64::INFINITY, f64::min);
    assert!(
        closest < MEANINGFUL_CLEARANCE,
        "the pedestrian never came within {MEANINGFUL_CLEARANCE} m of the ego laterally \
         (closest {closest:.4} m), so this scenario is not a crossing and the guard was \
         never tested"
    );

    assert!(
        scenario.validation.all_constraints_satisfied,
        "all_constraints_satisfied must be true: {:?}",
        scenario.validation.safety_violations
    );
}

/// The feasible set no longer depends on the sampling rate.
///
/// This is the criterion that separates a real fix from a re-tuned constant.
/// Pre-fix, `pedestrian_crossing.yaml` at `time_step: 0.30` topped out at
/// `d = 0.22` and at `time_step: 0.15` at `d = 0.11` — halving the step halved
/// the achievable separation, because the ceiling was `(v_ped × time_step) / 2`
/// and nothing else. Post-fix the same physically meaningful `d` holds at both.
#[test]
fn satisfiability_does_not_depend_on_the_time_step() {
    for time_step in [0.3, 0.15] {
        let mut spec = common::parse_example("pedestrian_crossing.yaml");
        spec.constraint_modes = modes_isolating_lateral(ConstraintMode::Enforce);
        spec.min_lateral_distance = Some(MEANINGFUL_CLEARANCE);
        spec.time_step = time_step;
        common::generate_spec_or_fail(spec);
    }
}

/// And with that same scenario-wide window, even a *meaningful* value is
/// unsatisfiable — because a crossing pedestrian must traverse `py_ego`.
///
/// This pins the geometry the guard is built on: the guard is not what makes
/// `2.0 m` reachable in general, it is what makes it reachable *where lateral
/// separation is a safety property*. Remove the window and the old
/// impossibility returns.
#[test]
fn a_scenario_wide_window_reproduces_the_unguarded_impossibility() {
    let mut spec = common::parse_example("pedestrian_wide_road.yaml");
    spec.constraint_modes = modes_isolating_lateral(ConstraintMode::Enforce);
    spec.min_ttc = Some(100.0);
    spec.min_lateral_distance = Some(MEANINGFUL_CLEARANCE);

    common::assert_infeasible(
        spec,
        "with a relevance window covering the whole scenario the guarded constraint is the \
         unguarded one, which a perpendicular crossing cannot satisfy at 2.0 m",
    );
}

/// The harness window follows `rules.pedestrian_box_divisors[0]`, as the encoder does.
///
/// The expected number is worked out by hand: with no `min_ttc`, the window is the box
/// term `min_distance / divisor = 6.0 / 1.5 = 4.0` m. The default divisor 2.0 gives
/// 3.0 m, so a harness that divides by a fixed 2.0 checks the wrong region.
#[test]
fn the_harness_window_follows_the_box_divisor() {
    let mut spec = common::parse_example("pedestrian_wide_road.yaml");
    spec.min_ttc = None;
    spec.min_distance = Some(6.0);
    spec.rules.pedestrian_box_divisors = [1.5, 1.0];

    let window = common::invariants::lateral_relevance_window(&spec);

    assert!(
        (window - 4.0).abs() < 1e-12,
        "the window must be 6.0 / 1.5 = 4.0 m, got {window}"
    );
}
