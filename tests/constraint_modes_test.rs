//! Integration tests for constraint modes (enforce, violate, ignore, violate_all)
//! and the optimizer, across scenario types.
//!
//! Every generation here has a committed expectation: either it must produce a
//! model, or it must be proved to have none. Nothing is accepted "either way".
//!
//! The shared generators run `common::invariants`, and its `ConstraintModes`
//! check reads the six fields that take a mode. So a test here that generates a
//! `violate` spec does not measure the breach again; the invariant does.

mod common;

use common::invariants::{
    PEDESTRIAN_BOX_BREACH, PEDESTRIAN_BREACH_MESSAGES, PEDESTRIAN_LATERAL_BREACH,
    PEDESTRIAN_TTC_BREACH, PEDESTRIAN_TUNNELLING_BREACH,
};
use common::Expect;
use scenario_weaver::dsl::types::{
    Constraint, ConstraintMode, ConstraintModes, ConstraintShorthand, OptimizationTarget,
    ScenarioSpec, ValueOrRange,
};

// ---------------------------------------------------------------------------
// Adversarial examples: the named constraint must actually end up violated
// ---------------------------------------------------------------------------

#[test]
fn test_adversarial_all_from_file() {
    let scenario = common::generate_example("cut_in_left_adversarial_all.yaml");

    assert_eq!(scenario.scenario_type, "cut_in_left");
    assert!(
        scenario.validation.min_distance.is_some_and(|d| d < 5.0),
        "violate_all should drive min_distance below the 5.0 m threshold, got {:?}",
        scenario.validation.min_distance
    );
    assert!(
        !scenario.validation.all_constraints_satisfied,
        "violate_all should report the scenario as violating its constraints"
    );
    assert!(
        !scenario.validation.safety_violations.is_empty(),
        "violate_all should enumerate the violations it produced"
    );
}

/// Each adversarial example that violates one optional field: the validator
/// must report that breach.
///
/// The breach itself is the `ConstraintModes` invariant's job, and
/// `generate_example` runs it. This test owns the other half: the report.
///
/// SW-31: `compute_validation_metrics` did not measure `VelocityLT`
/// (`max_velocity`), `RelativeVelocityGT` (`max_relative_velocity`) or the
/// lateral check of `min_lateral_distance` (then a separate proposition, which
/// SWT-45 removed; now the guarded `RectangularDistanceGT`). These three examples are
/// built to violate exactly those fields, and each one reported
/// `all_constraints_satisfied: true` with no violations recorded. Verified
/// pre-fix: `all_ok=true violations=[]` on `speed_limit_violation.yaml` and
/// `unsafe_following.yaml`.
#[test]
fn test_each_adversarial_example_is_reported_by_the_validator() {
    let rows = [
        ("speed_limit_violation.yaml", "Velocity violation"),
        ("unsafe_following.yaml", "Relative velocity violation"),
        ("multi_lane_safety.yaml", "Lateral distance violation"),
    ];

    let mut wrong = Vec::new();
    for (example, message) in rows {
        let scenario = common::generate_example(example);
        let validation = &scenario.validation;
        if validation.all_constraints_satisfied
            || !validation
                .safety_violations
                .iter()
                .any(|v| v.contains(message))
        {
            wrong.push(format!(
                "{example}: expected all_constraints_satisfied = false and a {message:?}, \
                 got all_constraints_satisfied = {} and {:?}",
                validation.all_constraints_satisfied, validation.safety_violations
            ));
        }
    }
    assert!(wrong.is_empty(), "{}", wrong.join("\n"));
}

// ---------------------------------------------------------------------------
// Optimizer paths
// ---------------------------------------------------------------------------

/// `cut_in_right` under `MinimizeTtc`, at a horizon its manoeuvre fits in.
///
/// The horizon matters and is not free to shorten: the npc's lane change is
/// scheduled at the midpoint of `start_time: [2.5, 7.5]`, i.e. t = 5.0 s, so
/// 10 s at 0.5 s steps puts the whole window (steps 10..17) inside the
/// trajectory. See `test_a_lane_change_past_the_horizon_is_rejected_by_validation`
/// for the truncated variant this test used to carry.
#[test]
fn test_optimizer_minimize_ttc_cut_in_right() {
    let mut spec = common::parse_example("cut_in_right.yaml");
    spec.optimization_target = OptimizationTarget::MinimizeTtc;
    spec.time_step = 0.5;

    let scenario = common::generate_spec_or_fail(spec);

    assert_eq!(scenario.scenario_type, "cut_in_right");
    let opt = scenario
        .optimization
        .as_ref()
        .expect("optimizer path must record optimization metadata");
    assert!(opt.target.contains("MinimizeTtc"), "got {}", opt.target);
    let val = opt
        .optimal_value
        .expect("optimizer must report an optimal value");
    // Since SW-14 the objective is a TTC in seconds, not the old
    // `|Δpx| − dt·|Δvx|` metre-scale proxy: a non-negative, finite time.
    assert!(
        val.is_finite() && val >= 0.0 && val < 1000.0,
        "minimised TTC out of range: {val}"
    );
    // `min-ttc` is a certified lower bound (SW-14), so the trajectory the
    // optimiser returned cannot be safer than the optimum it reported.
    let measured = scenario
        .validation
        .min_ttc
        .expect("cut_in_right must report a measured min_ttc");
    assert!(
        val <= measured + 1e-6,
        "optimiser reported {val:.6} s but the trajectory's min_ttc is {measured:.6} s"
    );
}

#[test]
fn test_optimizer_minimize_distance_overtake() {
    // The full 12 s horizon is required: overtake_left's second lane change
    // starts at t ∈ [7.0, 8.0], so a shortened horizon is genuinely infeasible
    // (see test_a_lane_change_past_the_horizon_is_rejected_by_validation).
    let mut spec = common::parse_example("overtake_left.yaml");
    spec.optimization_target = OptimizationTarget::MinimizeDistance;

    let scenario = common::generate_spec_or_fail(spec);

    assert_eq!(scenario.scenario_type, "overtake_left");
    let opt = scenario
        .optimization
        .as_ref()
        .expect("optimizer path must record optimization metadata");
    assert!(
        opt.target.contains("MinimizeDistance"),
        "got {}",
        opt.target
    );
    let val = opt
        .optimal_value
        .expect("optimizer must report an optimal value");
    assert!(
        val >= 0.0 && val.is_finite(),
        "minimised distance must be a finite non-negative length, got {val}"
    );
    // The objective is the minimum inter-actor distance, so it must not exceed
    // the distance the validator measured on the very trajectory it chose.
    let measured_min_distance = scenario
        .validation
        .min_distance
        .expect("min_distance must be measured to compare it against the objective");
    assert!(
        val <= measured_min_distance + 1e-6,
        "optimiser reported {val:.6} but the trajectory's min_distance is {measured_min_distance:.6}"
    );
}

// ---------------------------------------------------------------------------
// Horizons too short for the manoeuvre: rejected by validation
// ---------------------------------------------------------------------------

/// A lane change that starts at or after the last step cannot happen, and
/// `ScenarioSpec::validate` names it before the solver runs.
///
/// - `cut_in_right` truncated to 5 s puts the npc's lane change at step 10 of
///   a 10-step horizon. This spec used to reach the solver and produce a wrong
///   model (SW-25): step 10 had *no* lateral constraint, so the npc sat at
///   `py = 5.00` (inside lane 1) with `lane = 0`, and `MinimizeTtc` chose that
///   lane because a free `lane` let it claim to share the ego's. After SW-25
///   the solver proved it infeasible. `optimization_target` stays set, as in
///   the optimizer test above; validation rejects first, so it has no effect.
/// - `overtake_left` truncated to 5 s removes the window of its second lane
///   change (`start_time: [7.0, 8.0]`). This used to be swallowed by an
///   `Err(_) => println!` arm, then was proved infeasible by the solver.
///
/// SW-29 put `ScenarioSpec::validate` on the generation path. The message now
/// names the step and the time, which a solver UNSAT does not.
#[test]
fn test_a_lane_change_past_the_horizon_is_rejected_by_validation() {
    let rows: [(&str, Option<OptimizationTarget>, &str); 2] = [
        (
            "cut_in_right.yaml",
            Some(OptimizationTarget::MinimizeTtc),
            "lane change starts at step 10 (t = 5.000 s), at or past the scenario horizon",
        ),
        (
            "overtake_left.yaml",
            None,
            "lane change starts at step 15 (t = 7.500 s), at or past the scenario horizon",
        ),
    ];

    for (example, target, message) in rows {
        let mut spec = common::parse_example(example);
        if let Some(target) = target {
            spec.optimization_target = target;
        }
        spec.duration = 5.0;
        spec.time_step = 0.5;
        common::assert_invalid_spec(spec, message);
    }
}

// ---------------------------------------------------------------------------
// enforce / violate / ignore, for each field that takes a mode (SWT-02, F4)
// ---------------------------------------------------------------------------

/// A `cut_in_left` in which no longitudinal value is free.
///
/// Every speed and acceleration is fixed, so `vx` is 20 m/s for the ego and
/// 15 m/s for the npc at every step, and the gap is `40 − 5·t` m. The npc
/// merges into the ego's lane from t = 1 s to t = 5 s, so at t = 6 s the pair
/// shares a lane with a 10 m gap, closing at 5 m/s: a TTC of 2 s. The
/// lateral path of the npc is the only thing the solver chooses.
///
/// Every mode starts as `ignore`; each row then sets one field.
const PINNED_CUT_IN: &str = r"
scenario_type: cut_in_left
time_step: 0.5
duration: 6.0
num_scenarios: 1
road:
  num_lanes: 2
  lane_width: 3.5
  lane_directions: [1, 1]
actors:
  - id: ego
    role: ego
    lane: 1
    position: 0.0
    initial_speed: 20.0
    direction: 1
    acceleration: 0.0
  - id: npc
    role: npc
    lane: 0
    position: 40.0
    initial_speed: 15.0
    direction: 1
    acceleration: 0.0
    lane_changes:
      - direction: right
        start_time: [1.0, 1.0]
        duration: [4.0, 4.0]
min_ttc: 1.0
min_distance: 1.0
constraint_modes: ignore_all
";

/// One field of the T3 table: a bound that the pinned trajectory breaks.
struct ModeRow {
    field: Constraint,
    /// Why no model exists when the field is `enforce`d.
    why_unsat: &'static str,
    /// Set the bound (and anything else the row needs) on the base spec.
    set_bound: fn(&mut ScenarioSpec),
}

fn set_mode(modes: &mut ConstraintModes, field: Constraint, mode: ConstraintMode) {
    let ConstraintModes::Detailed {
        min_ttc,
        min_distance,
        max_velocity,
        min_velocity,
        min_lateral_distance,
        max_relative_velocity,
        zone_order,
        pet,
    } = modes
    else {
        unreachable!("with_every_mode_ignored gives a Detailed mapping")
    };
    *match field {
        Constraint::MinTtc => min_ttc,
        Constraint::MinDistance => min_distance,
        Constraint::MaxVelocity => max_velocity,
        Constraint::MinVelocity => min_velocity,
        Constraint::MinLateralDistance => min_lateral_distance,
        Constraint::MaxRelativeVelocity => max_relative_velocity,
        Constraint::ZoneOrder => zone_order,
        Constraint::Pet => pet,
    } = mode;
}

fn pinned_spec() -> ScenarioSpec {
    with_every_mode_ignored(
        scenario_weaver::dsl::parser::parse_yaml(PINNED_CUT_IN)
            .unwrap_or_else(|e| panic!("cannot parse PINNED_CUT_IN: {e}")),
    )
}

/// `spec` with a `Detailed` mapping that ignores all eight fields, so that a
/// row sets the mode of one field only.
fn with_every_mode_ignored(mut spec: ScenarioSpec) -> ScenarioSpec {
    spec.constraint_modes = ConstraintModes::Detailed {
        min_ttc: ConstraintMode::Ignore,
        min_distance: ConstraintMode::Ignore,
        max_velocity: ConstraintMode::Ignore,
        min_velocity: ConstraintMode::Ignore,
        min_lateral_distance: ConstraintMode::Ignore,
        max_relative_velocity: ConstraintMode::Ignore,
        zone_order: ConstraintMode::Ignore,
        pet: ConstraintMode::Ignore,
    };
    spec
}

/// For each row and each mode, the committed outcome:
///
/// - `enforce`: no model (the bound cannot hold on the pinned trajectory);
/// - `ignore`: a model, so `ignore` removed the constraint that made
///   `enforce` UNSAT;
/// - `violate`: a model, the `ConstraintModes` invariant finds the strict
///   breach, and the validator reports the scenario as not satisfied.
///
/// Every failure of every row is collected before the assertion.
fn assert_each_mode_does_what_it_promises(base: fn() -> ScenarioSpec, rows: &[ModeRow]) {
    let mut wrong = Vec::new();
    for row in rows {
        for mode in [
            ConstraintMode::Enforce,
            ConstraintMode::Ignore,
            ConstraintMode::Violate,
        ] {
            let mut spec = base();
            (row.set_bound)(&mut spec);
            set_mode(&mut spec.constraint_modes, row.field, mode);
            let label = format!("{:?} = {mode:?}", row.field);
            let expect = if mode == ConstraintMode::Enforce {
                Expect::Infeasible
            } else {
                Expect::Solvable
            };

            match common::check_expectation(&label, spec.clone(), expect) {
                Err(e) if mode == ConstraintMode::Enforce => {
                    wrong.push(format!("{e} (expected UNSAT because {})", row.why_unsat));
                }
                Err(e) => wrong.push(e),
                Ok(None) => {}
                Ok(Some(scenario)) => {
                    for v in common::check_scenario_invariants(&scenario, &spec) {
                        wrong.push(format!("{label}: {v}"));
                    }
                    if mode == ConstraintMode::Violate
                        && scenario.validation.all_constraints_satisfied
                    {
                        wrong.push(format!(
                            "{label}: the validator reports all_constraints_satisfied = true"
                        ));
                    }
                }
            }
        }
    }
    assert!(
        wrong.is_empty(),
        "{} mode outcome(s) wrong:\n  {}",
        wrong.len(),
        wrong.join("\n  ")
    );
}

/// T3: `enforce` adds the bound, `ignore` removes it, `violate` breaks it, for
/// the six fields that the encoder lowers.
///
/// In the two velocity rows, both actors break the bound. For a bound that
/// only one actor breaks, see
/// `test_violate_of_a_speed_bound_needs_one_actor_to_break_it`. The former seventh
/// field, `max_acceleration`, is gone and takes no mode (SWT-25): the YAML mapping rejects
/// it, see `dsl::types::tests::test_constraint_modes_detailed_rejects_each_bad_key`.
#[test]
fn test_each_mode_does_what_it_promises_for_each_field() {
    assert_each_mode_does_what_it_promises(
        pinned_spec,
        &[
            ModeRow {
                field: Constraint::MinTtc,
                why_unsat: "the pair shares a lane at t = 6 s with a TTC of 10 m / 5 m/s = 2 s",
                set_bound: |s| s.min_ttc = Some(3.0),
            },
            ModeRow {
                field: Constraint::MinDistance,
                why_unsat: "the pair shares a lane at t = 6 s with a 10 m gap",
                set_bound: |s| s.min_distance = Some(12.0),
            },
            ModeRow {
                field: Constraint::MaxVelocity,
                why_unsat: "both actors drive faster than 14 m/s at every step",
                set_bound: |s| s.max_velocity = Some(14.0),
            },
            ModeRow {
                field: Constraint::MinVelocity,
                why_unsat: "both actors drive slower than 21 m/s at every step",
                set_bound: |s| s.min_velocity = Some(21.0),
            },
            ModeRow {
                field: Constraint::MinLateralDistance,
                why_unsat: "at t = 6 s the npc is in the ego's lane, |dy| = 0, and \
                            |dx| = 10 m is inside the window W = 1 s · 20 m/s = 20 m",
                set_bound: |s| s.min_lateral_distance = Some(1.0),
            },
            ModeRow {
                field: Constraint::MaxRelativeVelocity,
                why_unsat: "|vx_ego − vx_npc| = 5 m/s at every step",
                set_bound: |s| s.max_relative_velocity = Some(4.0),
            },
        ],
    );
}

/// T3 control: a bound that the pinned trajectory keeps must not be reported.
///
/// Every T3 `enforce` row above is UNSAT by design, so none of them shows that
/// the validator stays silent on a compliant scenario. Each row here sets one
/// bound that the pinned trajectory meets, and the validator must list no
/// breach. The two velocity rows have slack. The relative-velocity bound
/// equals its measured value, 5 m/s, so a check that adds the tolerance with
/// the wrong operator, or flips a sign in the difference, reports a breach.
///
/// The lateral bound applies only while `|dx| < W`, with
/// `W = max(min_ttc · ego top speed, min_distance / 2)` (SWT-45). The lateral
/// row sets `min_ttc` to 0.5 s, so `W` is 0.5 s · 20 m/s = 10 m. The npc is in
/// the ego's lane, `|dy| = 0`, only at t = 6 s, where `|dx|` is 10 m. That is
/// exactly `W`, and the bound is `|dx| >= W OR |dy| >= d`, so the step is
/// safe. A validator that measures `|dy|` without the window, or that flips
/// the boundary of the window, reports a breach. Before SWT-45 the encoder
/// had no window, and this row was UNSAT.
#[test]
fn test_a_compliant_scenario_with_each_optional_bound_has_no_breach() {
    let rows: [(Constraint, ConstraintMode, fn(&mut ScenarioSpec)); 4] = [
        (Constraint::MaxVelocity, ConstraintMode::Enforce, |s| {
            s.max_velocity = Some(25.0);
        }),
        (Constraint::MinVelocity, ConstraintMode::Enforce, |s| {
            s.min_velocity = Some(10.0);
        }),
        (
            Constraint::MaxRelativeVelocity,
            ConstraintMode::Enforce,
            |s| {
                s.max_relative_velocity = Some(5.0);
            },
        ),
        (
            Constraint::MinLateralDistance,
            ConstraintMode::Enforce,
            |s| {
                s.min_ttc = Some(0.5);
                s.min_lateral_distance = Some(2.0);
            },
        ),
    ];
    let mut wrong = Vec::new();
    for (field, mode, set_bound) in rows {
        let mut spec = pinned_spec();
        set_bound(&mut spec);
        set_mode(&mut spec.constraint_modes, field, mode);
        let scenario = common::generate_spec_or_fail(spec);
        let report = &scenario.validation;
        if !report.all_constraints_satisfied || !report.safety_violations.is_empty() {
            wrong.push(format!(
                "{field:?} = {mode:?}: satisfied = {}, violations = {:?}",
                report.all_constraints_satisfied, report.safety_violations
            ));
        }
    }
    assert!(
        wrong.is_empty(),
        "the validator reported a breach on a compliant scenario:\n  {}",
        wrong.join("\n  ")
    );
}

/// `min_lateral_distance: violate` on a vehicle pair asks for a real near
/// miss: one step with `|dx| < W` and `|dy| < d` (SWT-45).
///
/// `multi_lane_safety.yaml` with every other mode ignored, the ego pinned at
/// 30 m and the npc at 60 m, and `min_ttc` set to 1 s, so
/// `W = max(1 s · 20 m/s, 5 m / 2) = 20 m`. Without the window, `violate`
/// asks only for `|dy| < 1.5 m` at some step. The cut-in puts the npc in the
/// ego's lane anyway, so the solver gave that with the pair 23.7 m to 26.2 m
/// apart. The `ConstraintModes` invariant reads the breach inside the window;
/// this test reads the validator report.
#[test]
fn test_violate_of_min_lateral_distance_is_a_near_miss_inside_the_window() {
    let mut spec = with_every_mode_ignored(common::parse_example("multi_lane_safety.yaml"));
    set_mode(
        &mut spec.constraint_modes,
        Constraint::MinLateralDistance,
        ConstraintMode::Violate,
    );
    spec.min_ttc = Some(1.0);
    for (actor, px) in spec.actors.iter_mut().zip([30.0, 60.0]) {
        actor.position = ValueOrRange::Value(px);
    }
    let scenario = common::generate_spec_or_fail(spec);
    let report = &scenario.validation;
    assert!(
        !report.all_constraints_satisfied
            && report
                .safety_violations
                .iter()
                .any(|v| v.contains("Lateral distance violation")),
        "the validator must report the lateral near miss: satisfied = {}, violations = {:?}",
        report.all_constraints_satisfied,
        report.safety_violations
    );
}

/// T3 for the two report-only fields (SWT-37, D5).
///
/// `max_acceleration` and `max_deceleration` only feed the validator report.
/// No scenario type lowers them, so no mode can enforce or violate them. The
/// `ConstraintModes` invariant must not judge `ax` against them, whatever the
/// mode. The example has a free `ax` in `[-8.0, 3.0]`. A tight bound would
/// make an `Enforce` judge fire. A loose bound would make a `Violate` judge
/// fire, because no step breaks it.
#[test]
fn test_report_only_acceleration_bounds_are_not_judged() {
    let rows = [
        (ConstraintModes::default(), 0.01),
        (
            ConstraintModes::Shorthand(ConstraintShorthand::ViolateAll),
            100.0,
        ),
    ];
    for (modes, bound) in rows {
        let mut spec = common::parse_example("cut_in_left.yaml");
        spec.max_acceleration = Some(bound);
        spec.max_deceleration = Some(-bound);
        spec.constraint_modes = modes;
        let _ = common::generate_spec_or_fail(spec);
    }
}

/// T3 for a speed bound that only one of the two actors breaks.
///
/// The docs promise `F(¬safe)` for the scene, "the condition fails at some
/// time step" (`docs/adversarial-generation.md`). So `max_velocity: violate`
/// must lower to `F(|vx_ego| > v ∨ |vx_npc| > v)`, one breach by any actor.
/// Here the ego breaks each bound at every step and the npc never does. Before
/// SWT-26, `push_constraint` lowered one `F` per actor,
/// `F(|vx_ego| > v) ∧ F(|vx_npc| > v)`, and `violate` was UNSAT.
#[test]
fn test_violate_of_a_speed_bound_needs_one_actor_to_break_it() {
    assert_each_mode_does_what_it_promises(
        pinned_spec,
        &[
            ModeRow {
                field: Constraint::MaxVelocity,
                why_unsat: "the ego drives at 20 m/s at every step",
                set_bound: |s| s.max_velocity = Some(18.0),
            },
            ModeRow {
                field: Constraint::MinVelocity,
                why_unsat: "the npc drives at 15 m/s at every step",
                set_bound: |s| s.min_velocity = Some(17.0),
            },
        ],
    );
}

/// T3 for the fields that `head_on` used to skip.
///
/// `head_on.rs` overrides `generate_safety` and lowered only `min_ttc` and
/// `min_distance`. So `enforce` on the other four fields added nothing: the
/// solver returned a model that broke the bound (SWT-26).
///
/// The lateral row sets `min_ttc` to 100 s. Its mode stays `ignore`, so the
/// value only widens the window `W` of the lateral bound (SWT-45) past the
/// whole scenario.
#[test]
fn test_head_on_lowers_the_speed_and_lateral_bounds() {
    assert_each_mode_does_what_it_promises(
        || with_every_mode_ignored(common::parse_example("head_on_collision.yaml")),
        &[
            ModeRow {
                field: Constraint::MaxVelocity,
                why_unsat: "the ego starts at 15 m/s",
                set_bound: |s| s.max_velocity = Some(14.0),
            },
            ModeRow {
                field: Constraint::MinVelocity,
                why_unsat: "slow_npc starts at 10 m/s at most",
                set_bound: |s| s.min_velocity = Some(11.0),
            },
            ModeRow {
                field: Constraint::MinLateralDistance,
                why_unsat: "the ego and slow_npc start in lane 0, |dy| = 0, and the window \
                            W = 100 s · 15 m/s = 1500 m covers the whole scenario",
                set_bound: |s| {
                    s.min_ttc = Some(100.0);
                    s.min_lateral_distance = Some(1.0);
                },
            },
            ModeRow {
                field: Constraint::MaxRelativeVelocity,
                why_unsat: "the ego (+15 m/s) and oncoming_npc (−12 m/s or faster) start \
                            27 m/s apart at least",
                set_bound: |s| s.max_relative_velocity = Some(20.0),
            },
        ],
    );
}

/// T3 for the fields that `pedestrian_crossing` used to skip.
///
/// `pedestrian_crossing.rs` overrides `generate_safety` and lowers
/// `min_lateral_distance` with its own guard, but did not lower the three
/// speed bounds (SWT-26).
#[test]
fn test_pedestrian_crossing_lowers_the_speed_bounds() {
    assert_each_mode_does_what_it_promises(
        || with_every_mode_ignored(common::parse_example("pedestrian_crossing.yaml")),
        &[
            ModeRow {
                field: Constraint::MaxVelocity,
                why_unsat: "the ego starts at 8 m/s at least",
                set_bound: |s| s.max_velocity = Some(7.0),
            },
            ModeRow {
                field: Constraint::MinVelocity,
                why_unsat: "the ego starts at 12 m/s at most",
                set_bound: |s| s.min_velocity = Some(13.0),
            },
            ModeRow {
                field: Constraint::MaxRelativeVelocity,
                why_unsat: "the ego starts at 8 m/s at least, and the pedestrian crosses \
                            with vx = 0",
                set_bound: |s| s.max_relative_velocity = Some(7.0),
            },
        ],
    );
}

// ---------------------------------------------------------------------------
// The validator messages the pedestrian constraint-mode check reads (T10, F5)
// ---------------------------------------------------------------------------

/// A 20 m/s ego on a single-lane road, sampled every 0.5 s: 10 m of travel per
/// step. With `min_distance: 6.0` the lateral half-box is 4.0 m and the far
/// kerb is 3.75 m from the ego's lane centre, so with the box `ignore`d the
/// ego passes the pedestrian with no lateral clearance, between two steps.
/// The same spec as `pedestrian_box_tunnelling_test.rs`.
const TUNNELLING_CROSSING: &str = r"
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
  min_distance: ignore
min_ttc: 2.0
min_distance: 6.0
num_scenarios: 1
";

/// T10: each message `check_pedestrian_constraint_modes` reads appears on a
/// known breach.
///
/// That check decides `Enforce` from the absence of these messages (F5). If
/// `metrics.rs` renames one, every `Enforce` check of that field passes with
/// no check, and only this test fails.
#[test]
fn test_each_pedestrian_breach_message_appears_on_a_known_breach() {
    let violated = |example: &str, field: Constraint| -> ScenarioSpec {
        let mut spec = common::parse_example(example);
        spec.constraint_modes = ConstraintModes::Detailed {
            min_ttc: ConstraintMode::Ignore,
            min_distance: ConstraintMode::Ignore,
            max_velocity: ConstraintMode::Ignore,
            min_velocity: ConstraintMode::Ignore,
            min_lateral_distance: ConstraintMode::Ignore,
            max_relative_velocity: ConstraintMode::Ignore,
            zone_order: ConstraintMode::Ignore,
            pet: ConstraintMode::Ignore,
        };
        set_mode(&mut spec.constraint_modes, field, ConstraintMode::Violate);
        spec
    };
    let rows = [
        (
            PEDESTRIAN_BOX_BREACH,
            violated("pedestrian_crossing.yaml", Constraint::MinDistance),
        ),
        (
            PEDESTRIAN_TUNNELLING_BREACH,
            scenario_weaver::dsl::parser::parse_yaml(TUNNELLING_CROSSING)
                .unwrap_or_else(|e| panic!("cannot parse TUNNELLING_CROSSING: {e}")),
        ),
        (
            PEDESTRIAN_TTC_BREACH,
            violated("pedestrian_crossing.yaml", Constraint::MinTtc),
        ),
        (
            PEDESTRIAN_LATERAL_BREACH,
            violated("pedestrian_wide_road.yaml", Constraint::MinLateralDistance),
        ),
    ];

    let mut covered: Vec<&str> = rows.iter().map(|(message, _)| *message).collect();
    covered.sort_unstable();
    let mut read = PEDESTRIAN_BREACH_MESSAGES.to_vec();
    read.sort_unstable();
    assert_eq!(
        covered, read,
        "every message the invariant reads needs a row here"
    );

    let mut wrong = Vec::new();
    for (message, spec) in rows {
        let scenario = common::generate_spec_or_fail(spec);
        let violations = &scenario.validation.safety_violations;
        if !violations.iter().any(|v| v.starts_with(message)) {
            wrong.push(format!(
                "no message starts with {message:?}: {violations:?}"
            ));
        }
    }
    assert!(wrong.is_empty(), "{}", wrong.join("\n"));
}

// ---------------------------------------------------------------------------
// min_distance is lane-guarded (SW-10 / H7)
// ---------------------------------------------------------------------------

/// `min_distance` applies to actors sharing a lane, not to every pair on the
/// road.
///
/// The two actors here start side by side — both at `x` in `[0, 5]`, so
/// `|px_ego - px_npc| <= 5` at t=0, far inside the declared 40 m threshold —
/// but in *different* lanes, and the npc only merges into the ego's lane at
/// t=14 s, by which time it is far ahead.
///
/// Before SW-10, `Proposition::DistanceGT` lowered to a bare
/// `|px1 - px2| > d` with no lane guard, so two cars in different lanes still
/// had to be 40 m apart longitudinally and this spec was UNSAT (verified
/// against the pre-SW-10 binary). `compute_validation_metrics` meanwhile has
/// always gated `min_distance` on the pair sharing a lane, so the encoder was
/// enforcing a constraint the validator would never have checked, and
/// over-constraining every multi-lane spec in the process.
///
/// Both sides now use `encoder_utils::encode_same_lane_constraint`.
#[test]
fn test_min_distance_is_lane_guarded() {
    let yaml = r#"
    scenario_type: cut_in_left
    time_step: 0.5
    duration: 20.0
    num_scenarios: 1

    actors:
      - id: ego
        role: ego
        lane: 1
        position: [0.0, 5.0]
        initial_speed: [15.0, 16.0]
        direction: 1
        acceleration: [-0.5, 0.5]

      - id: npc
        role: npc
        lane: 0
        position: [0.0, 5.0]
        initial_speed: [20.0, 22.0]
        direction: 1
        acceleration: [-0.5, 0.5]
        lane_changes:
          - direction: right
            start_time: [14.0, 14.0]
            duration: [2.0, 2.0]

    road:
      num_lanes: 2
      lane_width: 3.5
      lane_directions: [1, 1]

    min_ttc: 3.0
    min_distance: 40.0

    constraint_modes:
      min_ttc: enforce
      min_distance: enforce

    max_lateral_acceleration: 3.0"#;

    let (scenario, spec) = common::generate_yaml_with_spec(yaml);

    // The pair really is closer than min_distance while in different lanes:
    // the guard is doing work, not passing vacuously.
    let ego = scenario.get_actor("ego").expect("ego");
    let npc = scenario.get_actor("npc").expect("npc");
    let gap_at_start = (ego.states[0].position().x - npc.states[0].position().x).abs();
    let min_distance = spec.min_distance.expect("a straight spec has min_distance");
    assert!(
        gap_at_start < min_distance,
        "the fixture is meant to start the pair inside min_distance ({} m) in \
         different lanes; measured {gap_at_start:.4} m",
        min_distance
    );
    assert_ne!(
        ego.states[0].lane(),
        npc.states[0].lane(),
        "the fixture is meant to start the pair in different lanes"
    );

    // And the metric the validator reports still honours the threshold, because
    // it is measured over the same-lane steps only.
    let measured = scenario
        .validation
        .min_distance
        .expect("min_distance must be measured: the pair does share a lane after the merge");
    assert!(
        measured >= min_distance,
        "same-lane min_distance should be >= {:.1}, got {measured:.4}",
        min_distance
    );
}
