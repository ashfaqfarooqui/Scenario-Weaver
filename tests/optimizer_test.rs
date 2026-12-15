//! Integration tests for the optimization (--optimize) code path.
//!
//! Tests verify that optimization targets (min-ttc, min-distance, max-ttc, max-severity)
//! produce valid scenarios with optimization metadata, and that each target's
//! objective is the quantity the validator then reports (SW-14).

mod common;

use scenario_weaver::dsl::types::{OptimizationTarget, ScenarioSpec};
use scenario_weaver::scenario::model::Scenario;

/// Helper to create a spec from the cut_in_left example and set an optimization target.
fn create_optimized_spec(target: OptimizationTarget) -> scenario_weaver::dsl::types::ScenarioSpec {
    let mut spec = common::parse_example("cut_in_left.yaml");
    spec.optimization_target = target;
    // Use a shorter duration for faster tests
    spec.duration = 5.0;
    spec.time_step = 0.5;
    // From step 4 (2.4 s) to the horizon, as the lane change was before the check on its end.
    spec.actors[1].lane_changes[0].duration = 3.0;
    spec
}

#[test]
fn test_optimize_none_via_normal_path() {
    // OptimizationTarget::None should use the normal solver path (not optimizer)
    let mut spec = common::parse_example("cut_in_left.yaml");
    spec.optimization_target = OptimizationTarget::None;
    spec.duration = 5.0;
    spec.time_step = 0.5;
    // From step 4 (2.4 s) to the horizon, as the lane change was before the check on its end.
    spec.actors[1].lane_changes[0].duration = 3.0;

    let scenario = common::generate_spec_or_fail(spec);

    // Normal path should NOT have optimization info
    assert!(
        scenario.optimization.is_none(),
        "Normal path should not have optimization info"
    );
    assert_eq!(scenario.scenario_type, "enter_lead");
    assert!(!scenario.actors.is_empty());
}

/// The JSON export of an optimized scenario carries the `optimization` object
/// with the requested target and the reported optimal value.
#[test]
fn test_optimized_scenario_json_carries_the_optimization_object() {
    let spec = create_optimized_spec(OptimizationTarget::MinimizeTtc);
    let scenario = common::generate_spec_or_fail(spec);
    let reported = scenario
        .optimization
        .as_ref()
        .and_then(|o| o.optimal_value)
        .expect("MinimizeTtc should report an optimal value");

    let json: serde_json::Value = serde_json::from_str(
        &serde_json::to_string_pretty(&scenario).expect("Should serialize to JSON"),
    )
    .expect("the serialized scenario should parse back as JSON");

    assert_eq!(json["optimization"]["target"], "minimize_ttc");
    assert_eq!(
        json["optimization"]["optimal_value"].as_f64(),
        Some(reported),
        "the JSON `optimization.optimal_value` must equal the value on the scenario"
    );
}

#[test]
fn test_optimizer_pedestrian_crossing() {
    let mut spec = common::parse_example("pedestrian_crossing.yaml");
    spec.optimization_target = OptimizationTarget::MinimizeDistance;
    // 8.0 s, not 5.0 s: SW-45 makes the pedestrian cross at its authored walking
    // speed (<= 1.5 m/s) rather than the 2.0 m/s walk cap the buggy encoder let
    // it use, and SW-46 requires it to actually reach the far kerb and settle
    // there. Crossing a 7 m road from the near kerb (py = -1.0) to past the far
    // kerb centre (py >= 8.0) is 9 m, which needs ~6 s at 1.5 m/s; a 5.0 s
    // horizon is now physically too short and the spec is (correctly) UNSAT.
    // The optimiser property under test is unchanged by the longer horizon.
    spec.duration = 8.0;
    spec.time_step = 0.5;

    let scenario = common::generate_spec_or_fail(spec.clone());

    let opt = scenario
        .optimization
        .as_ref()
        .expect("Should have optimization info");
    let reported = opt
        .optimal_value
        .expect("MinimizeDistance should report an optimal value");
    let recomputed = objective::value(&scenario, OptimizationTarget::MinimizeDistance);
    assert!(
        (reported - recomputed).abs() <= common::TOL,
        "optimization.optimal_value = {reported:.9} but the extracted trajectories give \
         {recomputed:.9}"
    );

    let mut base = spec;
    base.optimization_target = OptimizationTarget::None;
    let failures = optimality_failures(&base, &[OptimizationTarget::MinimizeDistance]);
    assert!(failures.is_empty(), "{}", failures.join("\n"));
}

/// A single-step horizon leaves no room for `cut_in_left`'s lane change
/// (`start_time: 5.0`), so no model can exist. Committed as an
/// expectation rather than an "acceptable either way" branch.
///
/// SW-29 wires `ScenarioSpec::validate` into the generation path, and a lane
/// change scheduled past the horizon is exactly the case that check rejects —
/// so this spec is now invalid before it ever reaches the solver/optimizer.
/// What this test was actually proving — that the lane change's window
/// doesn't fit a 0.5 s horizon — still holds; the rejection message names the
/// same fact more precisely than a solver UNSAT would.
#[test]
fn test_optimizer_minimal_horizon_is_rejected_by_validation() {
    let mut spec = common::parse_example("cut_in_left.yaml");
    spec.optimization_target = OptimizationTarget::MinimizeDistance;
    spec.duration = 0.5;
    spec.time_step = 0.5;

    common::assert_invalid_spec(
        spec,
        "lane change starts at step 4 (t = 2.000 s), at or past the scenario horizon",
    );
}

// ---------------------------------------------------------------------------
// The optimality property (SW-06 / finding M16)
// ---------------------------------------------------------------------------

/// The objective values `GenericEncoder::encode_objective` optimises, recomputed
/// from an extracted `Scenario`.
///
/// Mirrored from the objective region of `src/solver/encoder.rs`:
/// `solver::measures::same_lane_gap`, `same_lane_closing_speed`,
/// `collect_directed_conflicts`, `DEFAULT_TTC_LEVELS` and the `9999` sentinel returned
/// for a pair that is not in the same lane. **If an objective's definition
/// changes, this module must move with it** — it is the only check that the
/// reported `optimal_value` matches the shipped trajectory.
mod objective {
    use super::{OptimizationTarget, Scenario};

    /// The `big_val` the encoder substitutes when two actors are not in the
    /// same lane, so an out-of-lane pair cannot look like the closest approach.
    const BIG: f64 = 9999.0;

    /// `src/solver/encoder.rs::TTC_LEVELS` — the ladder of constant TTC levels the
    /// two TTC objectives are expressed over.
    const TTC_LEVELS: [f64; 21] = [
        0.25, 0.5, 0.75, 1.0, 1.5, 2.0, 2.5, 3.0, 3.5, 4.0, 5.0, 6.0, 8.0, 10.0, 12.5, 15.0, 20.0,
        25.0, 30.0, 40.0, 60.0,
    ];

    /// `src/solver/encoder.rs::TTC_CLOSING_SPEED_EPSILON`. The validator uses the
    /// same value through `pair_step_metrics` (`src/scenario/metrics.rs`).
    const CLOSING_SPEED_EPSILON: f64 = 0.01;

    /// Slack for the rational→`f64` rounding described by `Encoder::METRIC_TOL`.
    ///
    /// The encoder asserts `gap ≤ T · closing` over exact rationals; recovering the
    /// TTC from the extracted doubles by *dividing* does not round back to the same
    /// number, so an exactly-satisfying solution recomputes as `3.0000000000000004`.
    /// Without this slack the ladder lookup would jump a whole level.
    const LADDER_TOL: f64 = 1e-6;

    /// `src/solver/encoder_utils.rs::encode_same_lane_constraint`: a discrete lane
    /// match **or** lateral overlap within half a lane width. This is also the predicate
    /// `compute_validation_metrics` uses, which is the point — before SW-14 the
    /// objectives used the discrete half alone and scored a different set of states
    /// than the tool reported on. Calls the shared `same_lane_f64` directly rather
    /// than re-typing the comparison, so the threshold stays in lockstep with the
    /// encoder (SW-49 tightened it from `lane_width` to `lane_width / 2`).
    fn same_lane(scenario: &Scenario, a: usize, b: usize, t: usize) -> bool {
        let (s1, s2) = (&scenario.actors[a].states[t], &scenario.actors[b].states[t]);
        scenario_weaver::same_lane_f64(
            s1.lane(),
            s2.lane(),
            s1.position().y,
            s2.position().y,
            scenario.road.lane_width(),
        )
    }

    /// Same-lane longitudinal gap at one step, or `BIG`.
    fn effective_dist(scenario: &Scenario, a: usize, b: usize, t: usize) -> f64 {
        if same_lane(scenario, a, b, t) {
            let (s1, s2) = (&scenario.actors[a].states[t], &scenario.actors[b].states[t]);
            (s1.position().x - s2.position().x).abs()
        } else {
            BIG
        }
    }

    /// The closing speed that the `max-severity` objective scores at one step: `vx` of
    /// the rear actor minus `vx` of the front actor, when the two are in one lane, the
    /// rear actor is strictly behind the front actor and it gains
    /// by strictly more than `CLOSING_SPEED_EPSILON`. Else 0. A pair that moves apart scores 0.
    fn effective_closing_speed(scenario: &Scenario, a: usize, b: usize, t: usize) -> f64 {
        if !same_lane(scenario, a, b, t) {
            return 0.0;
        }
        let (sa, sb) = (&scenario.actors[a].states[t], &scenario.actors[b].states[t]);
        [(sa, sb), (sb, sa)]
            .into_iter()
            .map(|(rear, front)| {
                let gap = front.position().x - rear.position().x;
                let closing = rear.velocity().vx - front.velocity().vx;
                if gap > 0.0 && closing > CLOSING_SPEED_EPSILON {
                    closing
                } else {
                    0.0
                }
            })
            .fold(0.0, f64::max)
    }

    /// The smallest TTC over every directed conflict in the scenario, or `INFINITY`
    /// when no pair is ever same-lane, ordered and closing — the encoder's
    /// `collect_directed_conflicts`, and the validator's own TTC block.
    pub fn min_ttc(scenario: &Scenario) -> f64 {
        let n = scenario.actors.len();
        let mut best = f64::INFINITY;
        for a in 0..n {
            for b in (a + 1)..n {
                let steps = scenario.actors[a]
                    .states
                    .len()
                    .min(scenario.actors[b].states.len());
                for t in 0..steps {
                    if !same_lane(scenario, a, b, t) {
                        continue;
                    }
                    for (follow, lead) in [(a, b), (b, a)] {
                        let sf = &scenario.actors[follow].states[t];
                        let sl = &scenario.actors[lead].states[t];
                        let gap = sl.position().x - sf.position().x;
                        let closing = sf.velocity().vx - sl.velocity().vx;
                        if gap > 0.0 && closing > CLOSING_SPEED_EPSILON {
                            best = best.min(gap / closing);
                        }
                    }
                }
            }
        }
        best
    }

    /// The lowest ladder level that `ttc` does not exceed — what
    /// `encode_minimize_ttc_objective` reports (`obj = T_m`, the smallest `T_m` with a
    /// step at or below it), saturating at the top of the ladder.
    pub fn ladder_ceiling(ttc: f64) -> f64 {
        let top = TTC_LEVELS[TTC_LEVELS.len() - 1];
        TTC_LEVELS
            .iter()
            .copied()
            .find(|&level| ttc <= level + LADDER_TOL)
            .unwrap_or(top)
    }

    /// The highest ladder level that `ttc` clears — what
    /// `encode_maximize_ttc_objective` reports (`obj = T_M`, the largest `T_M` every
    /// step clears), and 0 when even the lowest level is breached.
    pub fn ladder_floor(ttc: f64) -> f64 {
        TTC_LEVELS
            .iter()
            .copied()
            .filter(|&level| ttc >= level - LADDER_TOL)
            .next_back()
            .unwrap_or(0.0)
    }

    fn fold_pairs(
        scenario: &Scenario,
        init: f64,
        term: fn(&Scenario, usize, usize, usize) -> f64,
        combine: fn(f64, f64) -> f64,
    ) -> f64 {
        let n = scenario.actors.len();
        let mut acc = init;
        for a in 0..n {
            for b in (a + 1)..n {
                let steps = scenario.actors[a]
                    .states
                    .len()
                    .min(scenario.actors[b].states.len());
                for t in 0..steps {
                    acc = combine(acc, term(scenario, a, b, t));
                }
            }
        }
        acc
    }

    /// The smallest same-lane gap of the pair `a`, `b` (actor ids), or `BIG` when the
    /// pair is never in the same lane: the objective of
    /// `optimize: { minimize: gap, actors: [a, b] }`.
    pub fn pair_min_gap(scenario: &Scenario, a: &str, b: &str) -> f64 {
        let index = |id: &str| {
            scenario
                .actors
                .iter()
                .position(|actor| actor.id == id)
                .unwrap_or_else(|| panic!("the scenario has no actor `{id}`"))
        };
        let (a, b) = (index(a), index(b));
        let steps = scenario.actors[a]
            .states
            .len()
            .min(scenario.actors[b].states.len());
        (0..steps)
            .map(|t| effective_dist(scenario, a, b, t))
            .fold(f64::INFINITY, f64::min)
    }

    /// The value `target` is trying to move, computed from a finished scenario.
    pub fn value(scenario: &Scenario, target: OptimizationTarget) -> f64 {
        match target {
            OptimizationTarget::MinimizeDistance => {
                fold_pairs(scenario, f64::INFINITY, effective_dist, f64::min)
            }
            OptimizationTarget::MinimizeTtc => ladder_ceiling(min_ttc(scenario)),
            OptimizationTarget::MaximizeTtc => ladder_floor(min_ttc(scenario)),
            OptimizationTarget::MaximizeSeverity => fold_pairs(
                scenario,
                f64::NEG_INFINITY,
                effective_closing_speed,
                f64::max,
            ),
            // Only `optimize:` selects PET, on a pair whose paths cross:
            // `test_optimize_minimize_pet_reaches_the_pet_minimum` measures it.
            OptimizationTarget::None | OptimizationTarget::MinimizePet => f64::NAN,
            _ => panic!("no measure for the optimization target {target:?}"),
        }
    }

    /// True when `target` pushes its objective up rather than down.
    ///
    /// `MaximizeSeverity` maximises: severity correlates with impact speed, so
    /// the encoder drives the highest same-lane closing speed up.
    pub fn is_maximiser(target: OptimizationTarget) -> bool {
        matches!(
            target,
            OptimizationTarget::MaximizeTtc | OptimizationTarget::MaximizeSeverity
        )
    }
}

/// All four optimizer targets.
const ALL_TARGETS: [OptimizationTarget; 4] = [
    OptimizationTarget::MinimizeTtc,
    OptimizationTarget::MinimizeDistance,
    OptimizationTarget::MaximizeSeverity,
    OptimizationTarget::MaximizeTtc,
];

/// The targets whose optimality property is asserted — all four.
///
/// `MinimizeDistance` used to be split out into an `#[ignore]`d test against
/// SW-14, on a measurement taken on the SW-08 branch (optimised 123.45 against
/// a plain-solver 45.83, i.e. `Optimize` returning a model it had not proved
/// optimal). Re-measured at `dfb58a1` that no longer reproduces — both paths
/// land on 5.000000 — so the entry is retired rather than suppressed, and the
/// property is asserted for every target.
const OPTIMAL_TARGETS: [OptimizationTarget; 4] = ALL_TARGETS;

/// The optimality check for one target, as a list of failure descriptions.
fn optimality_failures(base: &ScenarioSpec, targets: &[OptimizationTarget]) -> Vec<String> {
    let mut failures: Vec<String> = Vec::new();
    for target in targets.iter().copied() {
        let (optimized, plain) = optimality_gap(base, target);
        let maximiser = objective::is_maximiser(target);
        let ok = if maximiser {
            optimized >= plain - common::TOL
        } else {
            optimized <= plain + common::TOL
        };

        println!(
            "{target:?} ({}): optimized={optimized:.6}, unoptimized={plain:.6}, delta={:+.6}",
            if maximiser { "maximise" } else { "minimise" },
            optimized - plain
        );

        if !ok {
            failures.push(format!(
                "{target:?} is a {} but optimising made its objective worse: \
                 optimized={optimized:.9}, unoptimized={plain:.9}",
                if maximiser { "maximiser" } else { "minimiser" }
            ));
        }
    }
    failures
}

/// Run one spec twice — once through the Optimize backend, once through the
/// plain Solver — and compare the objective the target claims to move.
///
/// The baseline matters: `OptimizationTarget::None` takes an entirely different
/// code path (`generate_with_solver`), so this compares the optimizer against
/// the thing it is supposed to improve on, not against itself.
fn optimality_gap(base: &ScenarioSpec, target: OptimizationTarget) -> (f64, f64) {
    let mut optimized_spec = base.clone();
    optimized_spec.optimization_target = target;
    let optimized = common::generate_spec_or_fail(optimized_spec);

    let mut plain_spec = base.clone();
    plain_spec.optimization_target = OptimizationTarget::None;
    let unoptimized = common::generate_spec_or_fail(plain_spec);

    (
        objective::value(&optimized, target),
        objective::value(&unoptimized, target),
    )
}

/// The optimizer's defining property: optimising must not produce a worse
/// objective than not optimising.
///
/// Nothing asserted this before. `test_optimize_minimize_ttc` checked
/// `val > -1000.0 && val < 1000.0` — a finiteness check standing in for an
/// optimality check, which an optimizer that returned the first satisfying
/// model it found would pass. Two solver calls and one comparison per target is
/// the whole of what actually validates this code path.
///
/// The baseline matters: `OptimizationTarget::None` takes an entirely different
/// code path (`generate_with_solver`), so this compares the optimizer against
/// the thing it is supposed to improve on, not against itself. Both paths run
/// the same `encode_*` sequence in `lib.rs`, so the two runs share a constraint
/// set and the property must hold however tight that set is.
///
/// All four targets hold since SW-14.
#[test]
fn test_optimization_never_worsens_its_own_objective() {
    let base = create_optimized_spec(OptimizationTarget::None);
    let failures = optimality_failures(&base, &OPTIMAL_TARGETS);

    assert!(
        failures.is_empty(),
        "{} of {} optimizer targets failed the optimality property:\n  {}",
        failures.len(),
        OPTIMAL_TARGETS.len(),
        failures.join("\n  ")
    );
}

/// Every target must report an optimal value, and it must be the value of the
/// objective in the scenario that was actually extracted.
///
/// A reported `optimal_value` that does not match the trajectory shipped
/// alongside it is worse than none: it is the number a consumer would trust.
#[test]
fn test_reported_optimal_value_matches_the_extracted_scenario() {
    let mut failures: Vec<String> = Vec::new();

    for target in ALL_TARGETS {
        let spec = create_optimized_spec(target);
        let scenario = common::generate_spec_or_fail(spec);
        let opt = scenario
            .optimization
            .as_ref()
            .unwrap_or_else(|| panic!("{target:?} should record optimization info"));
        let yaml_name = match target {
            OptimizationTarget::MinimizeTtc => "minimize_ttc",
            OptimizationTarget::MinimizeDistance => "minimize_distance",
            OptimizationTarget::MaximizeSeverity => "maximize_severity",
            OptimizationTarget::MaximizeTtc => "maximize_ttc",
            other => panic!("{other:?} is not in ALL_TARGETS"),
        };
        assert_eq!(
            opt.target, yaml_name,
            "the scenario must record the target that was requested"
        );
        let reported = opt
            .optimal_value
            .unwrap_or_else(|| panic!("{target:?} should report an optimal value"));
        let recomputed = objective::value(&scenario, target);

        println!("{target:?}: reported={reported:.6}, from trajectories={recomputed:.6}");
        if (reported - recomputed).abs() > common::TOL {
            failures.push(format!(
                "{target:?}: optimization.optimal_value = {reported:.9} but the extracted \
                 trajectories give {recomputed:.9}"
            ));
        }
    }

    assert!(
        failures.is_empty(),
        "{} of {} targets report an optimal value that the extracted scenario does not \
         support:\n  {}",
        failures.len(),
        ALL_TARGETS.len(),
        failures.join("\n  ")
    );
}

/// `max-severity` scores a pair that closes and scores 0 for a pair that moves apart.
///
/// The speed ranges make "apart" the larger speed difference. The front actor `lead` can
/// drive 20 m/s faster than `ego` (30 m/s against 10 m/s). The rear actor `ego` gains on
/// `lead` by 5 m/s at the most (15 m/s against 10 m/s). An objective that scores `|dv|` in
/// one lane reports 20 m/s at a step where the pair moves apart. The closing-speed
/// objective reports 5 m/s at the most. The extracted scenario must support the reported
/// value under the closing rule. `road_length` is 300 m: the default for 3 s is 90 m, and a
/// fast `lead` would leave the road.
#[test]
fn test_max_severity_scores_closing_pairs_only() {
    let yaml = "\
scenario_type: longitudinal
time_step: 0.5
duration: 3.0
road:
  num_lanes: 1
  lane_width: 3.5
  lane_directions: [1]
  road_length: 300.0
actors:
  - id: ego
    role: ego
    lane: 0
    position: [0.0, 10.0]
    initial_speed: [10.0, 15.0]
    speed_limits: [10.0, 15.0]
    acceleration: [-8.0, 3.0]
  - id: lead
    role: npc
    lane: 0
    position: [60.0, 100.0]
    initial_speed: [10.0, 30.0]
    speed_limits: [10.0, 30.0]
    acceleration: [-8.0, 3.0]
min_ttc: 3.0
min_distance: 1.0
num_scenarios: 1
constraint_modes:
  min_ttc: ignore
  min_distance: enforce
";
    let mut spec = scenario_weaver::dsl::parser::parse_yaml(yaml)
        .unwrap_or_else(|e| panic!("the inline spec must parse: {e}"));
    spec.optimization_target = OptimizationTarget::MaximizeSeverity;

    let scenario = common::generate_spec_or_fail(spec);
    let reported = scenario
        .optimization
        .as_ref()
        .and_then(|o| o.optimal_value)
        .expect("MaximizeSeverity should report an optimal value");
    let recomputed = objective::value(&scenario, OptimizationTarget::MaximizeSeverity);

    assert!(
        (reported - recomputed).abs() <= common::TOL,
        "optimization.optimal_value = {reported:.9} but the extracted trajectories give \
         {recomputed:.9}"
    );
    assert!(
        reported <= 5.0 + common::TOL,
        "the rear actor gains 5 m/s at the most, but the reported severity is {reported:.9}"
    );
}

// ---------------------------------------------------------------------------
// SW-14 — the objective must be the quantity the tool reports
// ---------------------------------------------------------------------------

/// Every `optimization_target` value must parse **from YAML**.
///
/// `docs/optimizer.md:20` shipped `optimization_target: min-distance` — the *CLI*
/// spelling in a *YAML* snippet — for as long as it did precisely because nothing
/// exercised this field through the parser. `OptimizationTarget` is
/// `#[serde(rename_all = "snake_case")]`, so the CLI's kebab-case spellings are not
/// valid YAML; this pins both halves, the five that must parse and the four that
/// must not.
#[test]
fn test_all_optimization_target_values_parse_from_yaml() {
    let base = std::fs::read_to_string("examples/cut_in_left.yaml")
        .expect("examples/cut_in_left.yaml should be readable");

    let expected = [
        ("none", OptimizationTarget::None),
        ("minimize_ttc", OptimizationTarget::MinimizeTtc),
        ("minimize_distance", OptimizationTarget::MinimizeDistance),
        ("maximize_severity", OptimizationTarget::MaximizeSeverity),
        ("maximize_ttc", OptimizationTarget::MaximizeTtc),
    ];

    for (yaml_value, want) in expected {
        let yaml = format!("{base}\noptimization_target: {yaml_value}\n");
        let spec = scenario_weaver::dsl::parser::parse_yaml(&yaml)
            .unwrap_or_else(|e| panic!("`optimization_target: {yaml_value}` must parse: {e}"));
        assert_eq!(
            spec.optimization_target, want,
            "`optimization_target: {yaml_value}` parsed to the wrong variant"
        );
        println!("optimization_target: {yaml_value} -> {want:?}");
    }

    // The CLI spellings are kebab-case and must NOT be accepted as YAML.
    for cli_value in ["min-ttc", "min-distance", "max-severity", "max-ttc"] {
        let yaml = format!("{base}\noptimization_target: {cli_value}\n");
        assert!(
            scenario_weaver::dsl::parser::parse_yaml(&yaml).is_err(),
            "`optimization_target: {cli_value}` is the CLI spelling and must not parse as YAML"
        );
        println!("optimization_target: {cli_value} -> rejected (CLI spelling)");
    }
}

/// `optimize: { minimize: gap, actors: [a, b] }` minimizes the gap of the named pair only.
///
/// The spec has three actors. The objective must be the smallest same-lane gap of
/// `ego` and `oncoming_npc`. The smallest gap over all pairs is the gap of `ego` and
/// `slow_npc`, and it is smaller: if the objective reads all pairs, the reported value
/// changes to that gap.
#[test]
fn test_optimize_minimize_gap_reads_only_the_named_pair() {
    let yaml = format!(
        "{}\noptimize:\n  minimize: gap\n  actors: [ego, oncoming_npc]\n",
        common::load_example("overtake_with_opposite.yaml")
    );
    let scenario = common::generate_or_fail(&yaml);

    let reported = scenario
        .optimization
        .as_ref()
        .and_then(|o| o.optimal_value)
        .expect("`optimize:` must report an optimal value");
    assert_eq!(
        scenario
            .optimization
            .as_ref()
            .and_then(|o| o.actors.clone()),
        Some(["ego".to_string(), "oncoming_npc".to_string()]),
        "the `optimization` block must name the pair of `optimize:`"
    );
    let pair = objective::pair_min_gap(&scenario, "ego", "oncoming_npc");
    let all_pairs = objective::value(&scenario, OptimizationTarget::MinimizeDistance);
    println!("reported={reported:.6}, named pair={pair:.6}, all pairs={all_pairs:.6}");

    assert!(
        (reported - pair).abs() <= common::TOL,
        "the objective {reported:.9} must be the smallest gap of ego and oncoming_npc, \
         {pair:.9}"
    );
    assert!(
        all_pairs < pair - 1.0,
        "the spec must have a pair with a smaller gap ({all_pairs:.6}) than the named pair \
         ({pair:.6}), else the test cannot tell the named pair from all pairs"
    );
}

/// Every scenario of a multi-scenario batch with `optimize:` names the pair of `optimize:`.
///
/// The batch runs `solve_one_optimized` in `src/solver/multi_solve.rs`. The single-scenario
/// test above reaches only the other construction site of `OptimizationInfo`, in `lib.rs`.
#[test]
fn test_multi_scenario_optimize_names_the_pair_in_every_scenario() {
    let yaml = format!(
        "{}\noptimize:\n  minimize: gap\n  actors: [ego, oncoming_npc]\n",
        common::load_example("overtake_with_opposite.yaml")
    );
    let scenarios = common::generate_multiple_or_fail(&yaml, 2);

    assert_eq!(scenarios.len(), 2, "the batch must return two scenarios");
    for (i, scenario) in scenarios.iter().enumerate() {
        let info = scenario
            .optimization
            .as_ref()
            .unwrap_or_else(|| panic!("scenario {i} of an `optimize:` batch has no optimization"));
        assert_eq!(
            info.actors,
            Some(["ego".to_string(), "oncoming_npc".to_string()]),
            "scenario {i}: the `optimization` block must name the pair of `optimize:`"
        );
    }
}

// ---------------------------------------------------------------------------
// SWJ-27 — minimize the PET of a pair whose paths cross
// ---------------------------------------------------------------------------

/// The T-junction of the PET spec: lane width, corner radius, arm length (m).
const LANE_WIDTH: f64 = 3.5;
const CORNER: f64 = 2.0;
const ARM: f64 = 50.0;

/// The PET in steps of a `crossing_conflict` scenario, from `s` on the path frame of each
/// actor: the first step of the ego in its zone minus the first step after the last step of
/// the NPC in its zone. The zones are the closed form of `common::invariants::junction_zone`.
fn trajectory_pet_steps(scenario: &Scenario) -> i64 {
    use common::invariants::{junction_zone, steps_in_zone, LEFT_TURN, STRAIGHT_SB};
    let junction = scenario_weaver::dsl::types::TJunctionSpec::new(LANE_WIDTH, CORNER, ARM);
    let steps_in = |id: &str, path: &str, other: &str| -> Vec<i64> {
        let actor = scenario.get_actor(id).expect("the actor");
        let zone = junction_zone(&junction, path, other).expect("a zone of the T-junction");
        steps_in_zone(actor, zone)
    };
    let ego_first = steps_in("ego", LEFT_TURN, STRAIGHT_SB)[0];
    let npc_last = *steps_in("npc", STRAIGHT_SB, LEFT_TURN)
        .last()
        .expect("the NPC is in its zone");
    ego_first - (npc_last + 1)
}

/// `optimize: { minimize: pet, actors: [ego, npc] }` gives the PET minimum of the YAML,
/// rounded up to whole steps (D4 a): `pet.min` 1.1 s in steps of 0.25 s is 5 steps, 1.25 s.
/// The reported optimal value and the PET of the trajectory are both that minimum.
#[test]
fn test_optimize_minimize_pet_reaches_the_pet_minimum() {
    const TIME_STEP: f64 = 0.25;
    const MIN_STEPS: i64 = 5;
    let yaml = format!(
        r#"
scenario_type: crossing_conflict
time_step: {TIME_STEP}
duration: 7.0
num_scenarios: 1
road:
  t_junction: {{ lane_width: {LANE_WIDTH}, corner: {CORNER}, arm_length: {ARM} }}
pet: {{ min: 1.1 }}
optimize: {{ minimize: pet, actors: [ego, npc] }}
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
"#
    );
    let scenario = common::generate_or_fail(&yaml);
    let info = scenario
        .optimization
        .as_ref()
        .expect("`optimize:` must record optimization info");
    assert_eq!(info.target, "minimize_pet");
    let reported = info
        .optimal_value
        .expect("MinimizePet must report an optimal value");
    let pet = trajectory_pet_steps(&scenario);
    println!("reported={reported:.6} s, trajectory PET={pet} steps");

    assert_eq!(
        pet, MIN_STEPS,
        "the PET of the trajectory must be the minimum of {MIN_STEPS} steps"
    );
    assert!(
        (reported - MIN_STEPS as f64 * TIME_STEP).abs() <= common::TOL,
        "optimization.optimal_value {reported:.9} must be {MIN_STEPS} steps of {TIME_STEP} s"
    );
}
