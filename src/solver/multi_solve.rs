//! Multiple scenario generation with blocking clauses
//!
//! Generates multiple diverse scenarios from the same specification.
//!
//! Diversity is produced by *construction*, not by exclusion: a
//! [`DiversityPlan`] cuts every free initial-condition range — every actor's,
//! the ego's included — into `N` strata and confines scenario `i` to one
//! stratum per dimension (see [`crate::solver::diversity`]). The blocking
//! clauses below are retained underneath as a safety net: they still guarantee
//! non-duplication on the rungs of the fallback ladder where the strata have
//! been given up.

use crate::dsl::types::{ActorRole, OptimizationTarget as DslOptimizationTarget, ScenarioSpec};
use crate::error::{Result, ScenarioGenError};
use crate::ltl::formula::LTLFormula;
use crate::scenario::model::{OptimizationInfo, Scenario};
use crate::scenarios::ScenarioModel;
use crate::solver::backend::{
    OptimizationTarget as BackendOptimizationTarget, OptimizerBackend, Z3Backend,
};
use crate::solver::diversity::{DimensionKind, DiversityPlan, StratumBound};
use crate::solver::encoder::EncoderAccessor;
use crate::solver::encoder_utils::{position_on_path, real_from_f64};
use crate::solver::{GenericEncoder, Z3Encoder};
use crate::GenerateOptions;
use std::time::Duration;
use z3::ast::{Bool, Real};
use z3::{Config, SatResult};

/// Outcome of a single Z3 solve attempt, kept distinguishable all the way out to the
/// caller. Folding `Unknown` into `Unsat` would be wrong: a solver timeout or
/// incompleteness result is not a proof that no scenario exists.
enum SolveOutcome {
    Sat(Box<Scenario>),
    Unsat,
    Unknown,
}

/// Standard constraint-encoding pipeline shared by every solve attempt (both the SAT
/// and optimizer backends, single- and multi-scenario). Centralised so the two
/// backends cannot silently diverge in which constraints they encode.
pub(crate) fn encode_standard_pipeline<B: Z3Backend + 'static>(
    encoder: &mut GenericEncoder<B>,
    ltl_formula: &LTLFormula,
    scenario_model: &dyn ScenarioModel,
) -> Result<()> {
    encoder.create_variables();
    encoder.encode_initial_conditions();
    encoder.encode_kinematics();
    encoder.encode_velocity_constraints();
    encoder.encode_acceleration_constraints();
    encoder.encode_lane_velocity_constraints();
    encoder.encode_lateral_velocity_bounds();
    encoder.encode_ltl(ltl_formula);
    encoder.encode_scenario_specific_constraints(scenario_model)?;
    // Safety constraints are encoded via LTL propositions inside encode_ltl().
    Ok(())
}

/// Encoders for unit tests, built the way the product builds them.
#[cfg(test)]
pub(crate) mod test_support {
    use super::encode_standard_pipeline;
    use crate::dsl::types::ScenarioSpec;
    use crate::ltl::formula::LTLFormula;
    use crate::ltl::generator::LTLGenerator;
    use crate::solver::backend::{SolverBackend, Z3Backend};
    use crate::solver::{GenericEncoder, Z3Encoder};

    /// A SAT-backend encoder for `spec` after [`encode_standard_pipeline`], with the
    /// LTL formula that `LTLGenerator` makes from `spec`. Call it inside
    /// `z3::with_z3_config`.
    pub(crate) fn standard_encoder(spec: ScenarioSpec) -> Z3Encoder {
        let ltl_formula = LTLGenerator::generate(&spec).expect("test spec must be valid");
        encoder_with_formula(spec, SolverBackend::new(), &ltl_formula)
    }

    /// An encoder for `spec` on `backend` after [`encode_standard_pipeline`], with
    /// `ltl_formula` in place of the formula that `LTLGenerator` makes. Use it when a
    /// test checks its own formula, or when `spec` is not valid for `LTLGenerator`.
    pub(crate) fn encoder_with_formula<B: Z3Backend + 'static>(
        spec: ScenarioSpec,
        backend: B,
        ltl_formula: &LTLFormula,
    ) -> GenericEncoder<B> {
        let scenario_model = spec.scenario_type.get_model();
        let mut encoder = GenericEncoder::with_backend(spec, backend);
        encode_standard_pipeline(&mut encoder, ltl_formula, &*scenario_model)
            .expect("standard pipeline must encode");
        encoder
    }
}

/// Drive the generate-N-diverse-scenarios loop, given a closure that runs one solve
/// attempt (already including blocking clauses against everything generated so far).
///
/// Behaviour:
/// - `Unsat` on any iteration stops the loop — "no more unique scenarios exist" is a
///   legitimate, successful terminal state, so a partial result (e.g. `-n 10` yielding
///   3) is returned as `Ok` with only a `warn!`.
///
///   With stratification this contract moved *into the closure*, deliberately, rather
///   than being weakened here. A raw `SatResult::Unsat` from a strata-constrained solve
///   usually means "this stratum cell is empty", not "no more scenarios exist", and
///   breaking on it would silently turn `-n 5` into `-n 1`. `solve_with_ladder` therefore
///   walks the whole relaxation ladder — dropping one dimension's stratum at a time and
///   finally all of them — before it ever hands an `Unsat` back to this function. An
///   `Unsat` seen here is thus still what it always was: unsatisfiable with nothing left
///   to relax but the blocking clauses.
/// - `Unknown` on any iteration also stops the loop, but is NOT treated as equivalent
///   to `Unsat`: if it happens before anything was generated, the caller gets
///   `ScenarioGenError::SolverUnknown`, not `Unsatisfiable` — the two are different
///   diagnoses (timeout/incompleteness vs. a proof of no solution). If some scenarios
///   were already generated, they are still returned as a (loudly logged) partial
///   success, on the same reasoning as the `Unsat` case.
fn drive_generation<F>(
    num_scenarios: usize,
    mut callback: Option<F>,
    mut solve_one: impl FnMut(&[Scenario]) -> Result<SolveOutcome>,
    unknown_label: &str,
) -> Result<Vec<Scenario>>
where
    F: FnMut(usize, &Scenario) -> Result<()>,
{
    let mut scenarios = Vec::new();
    let mut saw_unknown = false;

    for i in 0..num_scenarios {
        let scenario = match solve_one(&scenarios)? {
            SolveOutcome::Sat(scenario) => *scenario,
            SolveOutcome::Unsat => {
                tracing::warn!(
                    "No scenario with a different start state after {} scenario(s)",
                    scenarios.len()
                );
                break;
            }
            SolveOutcome::Unknown => {
                tracing::error!(
                    "Z3 {} returned UNKNOWN for scenario {}",
                    unknown_label,
                    i + 1
                );
                saw_unknown = true;
                break;
            }
        };

        tracing::info!("Generated scenario {}/{}", i + 1, num_scenarios);

        // Call callback if provided (after Z3 context is released)
        if let Some(ref mut cb) = callback {
            cb(i, &scenario)?;
        }

        scenarios.push(scenario);
    }

    if scenarios.is_empty() {
        return Err(if saw_unknown {
            ScenarioGenError::SolverUnknown
        } else {
            ScenarioGenError::Unsatisfiable
        });
    }

    if saw_unknown {
        tracing::warn!(
            "Returning {} scenario(s): Z3 returned UNKNOWN partway through generation. \
             This is a timeout/incompleteness signal, not proof that no further unique \
             scenarios exist.",
            scenarios.len()
        );
    }

    Ok(scenarios)
}

/// Generate multiple diverse scenarios from the same specification
///
/// Spread comes from a [`DiversityPlan`]: each scenario is confined to its own
/// stratum of every free initial-condition range, across every actor including the
/// ego. Blocking clauses run underneath as a safety net so that non-duplication
/// still holds on the ladder rungs where a stratum had to be given up.
///
/// Honours `spec.optimization_target`: each of the N solves runs through the Z3
/// optimizer backend when one is set, with the same blocking clauses enforcing
/// diversity between them, rather than always going through the plain SAT solver
/// (which would silently drop `--optimize` set on the CLI whenever
/// `num_scenarios > 1`).
///
/// # Arguments
/// * `spec` - Scenario specification
/// * `ltl_formula` - Generated LTL formula (same for all scenarios)
/// * `num_scenarios` - Number of scenarios to generate
/// * `options` - `options.seed` is the seed of the stratum permutations; the same seed
///   reproduces the same batch (see [`crate::solver::diversity`] and `solve_config`).
///   `options.timeout` is the time limit of each Z3 check.
/// * `callback` - Optional callback invoked after each scenario is generated
///
/// # Returns
/// A vector of unique scenarios
///
/// # Errors
/// - [`ScenarioGenError::InvalidSpec`] if `num_scenarios` is 0: a request for no
///   scenarios is not a proof that none exist. This function does not validate the
///   spec itself.
/// - [`ScenarioGenError::Unsatisfiable`] if Z3 finds no scenario. If Z3 stops after one
///   or more scenarios, the function returns those scenarios as `Ok`.
/// - [`ScenarioGenError::SolverUnknown`] if Z3 cannot decide (timeout or
///   incompleteness) before it finds the first scenario. After one or more scenarios,
///   the function returns those scenarios as `Ok`.
/// - The error that `callback` returns. The first callback error stops the batch.
/// - [`ScenarioGenError::InvalidSpec`] if the scenario type rejects the spec when it adds
///   its Z3 constraints.
/// - [`ScenarioGenError::ExtractionFailed`], [`ScenarioGenError::Z3ModelParsing`] or
///   [`ScenarioGenError::ActorNotFound`] if a blocking clause or the extraction of the Z3
///   model fails. These are internal errors.
pub fn generate_scenarios<F>(
    spec: &ScenarioSpec,
    ltl_formula: &LTLFormula,
    num_scenarios: usize,
    options: &GenerateOptions,
    callback: Option<F>,
) -> Result<Vec<Scenario>>
where
    F: FnMut(usize, &Scenario) -> Result<()>,
{
    if num_scenarios == 0 {
        return Err(ScenarioGenError::InvalidSpec(format!(
            "num_scenarios must be at least 1, got {num_scenarios}"
        )));
    }
    let plan = DiversityPlan::new(spec, num_scenarios, options.seed);
    tracing::debug!(
        "diversity plan: {} stratified dimension(s) over {} scenario(s), seed {}",
        plan.dimension_count(),
        num_scenarios,
        options.seed
    );
    let timeout = options.timeout;

    match spec.resolved_optimization_target() {
        DslOptimizationTarget::None => drive_generation(
            num_scenarios,
            callback,
            |prev_scenarios| {
                // The index of the scenario being solved *is* the number already
                // generated: `drive_generation` pushes only on success.
                let index = prev_scenarios.len();
                solve_with_ladder(&plan, index, |strata| {
                    solve_one_sat(spec, ltl_formula, prev_scenarios, strata, timeout)
                })
            },
            "solver",
        ),
        target => {
            let backend_target = crate::dsl_target_to_backend_target(target)?;
            drive_generation(
                num_scenarios,
                callback,
                |prev_scenarios| {
                    let index = prev_scenarios.len();
                    solve_with_ladder(&plan, index, |strata| {
                        solve_one_optimized(
                            spec,
                            ltl_formula,
                            backend_target,
                            target,
                            prev_scenarios,
                            strata,
                            timeout,
                        )
                    })
                },
                "optimizer",
            )
        }
    }
}

/// Run one scenario's solve, walking the stratum-relaxation ladder on `Unsat`.
///
/// A cell of the Latin hypercube can be genuinely empty — `cut_in_left` requires the NPC
/// ahead of the ego, so some ego/NPC stratum pairs have no solution at all. Rung `k`
/// drops the `k` narrowest dimensions' strata; the last rung drops all of them, leaving
/// exactly the pre-stratification constraint set (blocking clauses only). Only an `Unsat` from
/// that last rung is returned as `Unsat`, which is what keeps `-n 5` returning 5.
///
/// `Unknown` is returned immediately and never relaxed: it is a timeout/incompleteness
/// signal about the query as posed, not evidence that the cell is empty, and retrying a
/// strictly weaker query would just spend the same time again.
fn solve_with_ladder(
    plan: &DiversityPlan,
    scenario_index: usize,
    mut attempt: impl FnMut(&[StratumBound]) -> Result<SolveOutcome>,
) -> Result<SolveOutcome> {
    for level in 0..=plan.max_relaxation() {
        let strata = plan.strata_for(scenario_index, level);
        match attempt(&strata)? {
            SolveOutcome::Unsat if level < plan.max_relaxation() => {
                tracing::warn!(
                    "Scenario {}: no solution inside its assigned stratum cell; \
                     relaxing {} and retrying. The batch will be less evenly spread \
                     than requested — the spec's declared ranges cannot fill {} cells.",
                    scenario_index + 1,
                    plan.dropped_at(level)
                        .unwrap_or_else(|| "a dimension".to_string()),
                    plan.max_relaxation()
                );
            }
            outcome => return Ok(outcome),
        }
    }

    // Unreachable: the loop always runs its last iteration, whose arm returns.
    Ok(SolveOutcome::Unsat)
}

/// Assert one scenario's stratum cell: a closed interval on each stratified `t = 0`
/// variable.
///
/// Reuses the path accessors `get_s` and `get_s_dot` of the encoder rather than reaching into
/// a backend. They give the same variables in the Cartesian and the bicycle encoder.
///
/// A position cell is in the units of the YAML `position`, thus it goes to the path of the
/// actor first, as the start position does ([`position_on_path`]). On `road_bwd` the cell
/// `[lo, hi]` of `x` is the cell `[L - hi, L - lo]` of `s`.
fn assert_strata<B: Z3Backend + 'static>(encoder: &mut GenericEncoder<B>, strata: &[StratumBound]) {
    for stratum in strata {
        // Cloned out of the encoder first: the accessors borrow it immutably and
        // `assert_constraint` needs it mutably.
        let (var, (lo, hi)) = match stratum.kind {
            DimensionKind::LongitudinalPosition => (
                encoder.get_s(&stratum.actor_id, 0).clone(),
                position_on_path(
                    encoder.road_graph(),
                    encoder.actor_path(&stratum.actor_id),
                    stratum.lo,
                    stratum.hi,
                ),
            ),
            DimensionKind::LongitudinalVelocity => (
                encoder.get_s_dot(&stratum.actor_id, 0).clone(),
                (stratum.lo, stratum.hi),
            ),
        };

        let lo = real_from_f64(lo);
        let hi = real_from_f64(hi);
        let cell = Bool::and(&[&var.ge(&lo), &var.le(&hi)]);
        encoder.assert_constraint(&cell);
    }
}

/// The `Config` every solve attempt runs under: the Z3 `timeout` of the options of the
/// call ([`GenerateOptions::timeout`]), and no other parameter.
///
/// Seeding Z3 itself per solve (`smt.random_seed = seed + scenario_index`) does not work
/// here: `Z3_set_param_value` on a *config* accepts only Z3's small fixed set (`model`,
/// `proof`, `timeout`, `auto_config`, ...). Both `smt.random_seed` and the unqualified
/// `random_seed` are rejected at runtime with `WARNING: unknown parameter` on stderr and
/// leave the seed unset — verified by running, not assumed. The seed would have to be
/// set on the `Solver`/`Optimize` object's own `Params`, which lives in
/// `solver::backend`.
///
/// Little is lost. Z3's LRA simplex answers a satisfiable query with a vertex of the
/// feasible polytope either way; a different random seed reorders which vertex, it does
/// not spread the batch out. **Stratification is the mechanism** — `--seed` moves the
/// stratum permutations, and that is what the measured spread comes from.
fn solve_config(timeout: Option<Duration>) -> Config {
    crate::solver_config(timeout)
}

/// Run one SAT-backend solve attempt (the scenario's stratum cell, plus blocking clauses
/// against `prev_scenarios` already generated), classified into a [`SolveOutcome`].
fn solve_one_sat(
    spec: &ScenarioSpec,
    ltl_formula: &LTLFormula,
    prev_scenarios: &[Scenario],
    strata: &[StratumBound],
    timeout: Option<Duration>,
) -> Result<SolveOutcome> {
    let scenario_model = spec.scenario_type.get_model();
    let cfg = solve_config(timeout);
    z3::with_z3_config(&cfg, || {
        let mut encoder = Z3Encoder::new(spec.clone());
        encode_standard_pipeline(&mut encoder, ltl_formula, &*scenario_model)?;

        assert_strata(&mut encoder, strata);

        for prev_scenario in prev_scenarios {
            let blocking_clause = create_blocking_clause(&encoder, prev_scenario)?;
            encoder.assert_constraint(&blocking_clause);
        }

        match encoder.check() {
            SatResult::Sat => {
                let model = encoder.get_model().ok_or_else(|| {
                    ScenarioGenError::ExtractionFailed("Failed to get Z3 model".to_string())
                })?;
                let scenario = encoder.extract_scenario(&model)?;
                Ok(SolveOutcome::Sat(Box::new(scenario)))
            }
            SatResult::Unsat => Ok(SolveOutcome::Unsat),
            SatResult::Unknown => Ok(SolveOutcome::Unknown),
        }
    })
}

/// Run one optimizer-backend solve attempt (the scenario's stratum cell, blocking clauses
/// against `prev_scenarios` already generated, plus the objective for `backend_target`),
/// classified into a [`SolveOutcome`]. On `Sat`, the scenario's `optimization` field is
/// populated exactly as the single-scenario optimizer path (`generate_with_optimizer` in
/// `lib.rs`) does.
fn solve_one_optimized(
    spec: &ScenarioSpec,
    ltl_formula: &LTLFormula,
    backend_target: BackendOptimizationTarget,
    dsl_target: DslOptimizationTarget,
    prev_scenarios: &[Scenario],
    strata: &[StratumBound],
    timeout: Option<Duration>,
) -> Result<SolveOutcome> {
    let scenario_model = spec.scenario_type.get_model();
    let cfg = solve_config(timeout);
    z3::with_z3_config(&cfg, || {
        let mut encoder =
            GenericEncoder::with_backend(spec.clone(), OptimizerBackend::new(backend_target));
        encode_standard_pipeline(&mut encoder, ltl_formula, &*scenario_model)?;

        assert_strata(&mut encoder, strata);

        for prev_scenario in prev_scenarios {
            let blocking_clause = create_blocking_clause(&encoder, prev_scenario)?;
            encoder.assert_constraint(&blocking_clause);
        }

        encoder.encode_objective();

        match encoder.check() {
            SatResult::Sat => {
                let model = encoder.get_model().ok_or_else(|| {
                    ScenarioGenError::ExtractionFailed("Failed to get Z3 model".to_string())
                })?;
                encoder.extract_optimal_value(&model);
                let opt_val = encoder.get_optimal_value();

                let mut scenario = encoder.extract_scenario(&model)?;
                scenario.optimization = Some(OptimizationInfo {
                    target: dsl_target.yaml_name().to_string(),
                    optimal_value: opt_val,
                    actors: spec
                        .optimize
                        .as_ref()
                        .map(|o| [o.actors[0].clone(), o.actors[1].clone()]),
                });

                Ok(SolveOutcome::Sat(Box::new(scenario)))
            }
            SatResult::Unsat => Ok(SolveOutcome::Unsat),
            SatResult::Unknown => Ok(SolveOutcome::Unknown),
        }
    })
}

/// Create a blocking clause to prevent generating the same scenario
///
/// We block based on **every** actor's initial conditions (position and velocity at t=0),
/// the ego included. The ego used to be excluded, which is why its initial state came out
/// bit-identical across a whole batch: the vehicle under test is exactly the one whose
/// starting geometry decides what the encounter looks like, so it is diversified like any
/// other actor.
///
/// This clause is the *safety net*, not the mechanism. Stratification (see
/// [`crate::solver::diversity`]) is what spreads a batch out; what this guarantees is that
/// no two scenarios are near-duplicates even on the ladder rungs where a stratum was
/// dropped.
///
/// Uses `s` and `s_dot` for all coordinate systems (Cartesian and bicycle).
///
/// The blocking clause is: !(actor1_equal AND actor2_equal AND ...)
/// Which is equivalent to: (actor1_differs OR actor2_differs OR ...)
/// At least one actor must have different initial conditions from previous scenarios.
fn create_blocking_clause<B: Z3Backend + 'static>(
    encoder: &GenericEncoder<B>,
    prev_scenario: &Scenario,
) -> Result<Bool> {
    let mut all_blocking_clauses = Vec::new();

    // Every actor in the spec, ego included.
    for actor in &encoder.spec.actors {
        // Get actor trajectory from previous scenario
        let actor_traj = prev_scenario
            .get_actor(&actor.id)
            .ok_or_else(|| ScenarioGenError::ActorNotFound(actor.id.clone()))?;

        // Get actor initial state (t=0)
        let actor_initial = &actor_traj.states[0];

        // Block based on position_x and velocity_x (works for both Cartesian and Bicycle)
        let blocking_clause = {
            // The encoder variables are `s` and `s_dot`. On the straight road they equal
            // the world `x` and `vx`. On a junction path they do not.
            let (prev_px0, prev_vx0) = actor_initial.frenet.as_ref().map_or(
                (actor_initial.position().x, actor_initial.velocity().vx),
                |f| (f.s, f.s_dot),
            );

            let actor_px0 = encoder.get_s(&actor.id, 0);
            let actor_vx0 = encoder.get_s_dot(&actor.id, 0);

            let prev_px0_z3 = real_from_f64(prev_px0);
            let prev_vx0_z3 = real_from_f64(prev_vx0);

            // Tolerance bands for diversity (block near-duplicates)
            let pos_tolerance = Real::from_rational(5_i64, 10_i64); // 0.5m
            let vel_tolerance = Real::from_rational(2_i64, 10_i64); // 0.2 m/s

            let px_close = Bool::and(&[
                &actor_px0.ge(&(&prev_px0_z3 - &pos_tolerance)),
                &actor_px0.le(&(&prev_px0_z3 + &pos_tolerance)),
            ]);

            let vx_close = Bool::and(&[
                &actor_vx0.ge(&(&prev_vx0_z3 - &vel_tolerance)),
                &actor_vx0.le(&(&prev_vx0_z3 + &vel_tolerance)),
            ]);

            // For pedestrians, also block lateral (y-axis) initial conditions
            if actor.role == ActorRole::Pedestrian {
                let (prev_py0, prev_vy0) = actor_initial.frenet.as_ref().map_or(
                    (actor_initial.position().y, actor_initial.velocity().vy),
                    |f| (f.d, f.d_dot),
                );

                let actor_py0 = encoder.get_position_y(&actor.id, 0);
                let actor_vy0 = encoder.get_velocity_y(&actor.id, 0);

                let prev_py0_z3 = real_from_f64(prev_py0);
                let prev_vy0_z3 = real_from_f64(prev_vy0);

                let py_close = Bool::and(&[
                    &actor_py0.ge(&(&prev_py0_z3 - &pos_tolerance)),
                    &actor_py0.le(&(&prev_py0_z3 + &pos_tolerance)),
                ]);

                let vy_close = Bool::and(&[
                    &actor_vy0.ge(&(&prev_vy0_z3 - &vel_tolerance)),
                    &actor_vy0.le(&(&prev_vy0_z3 + &vel_tolerance)),
                ]);

                // Block if all four are within tolerance
                let all_close = Bool::and(&[&px_close, &vx_close, &py_close, &vy_close]);
                all_close.not()
            } else {
                // For vehicles, block if both longitudinal values are within tolerance
                let both_close = Bool::and(&[&px_close, &vx_close]);
                both_close.not()
            }
        };

        all_blocking_clauses.push(blocking_clause);
    }

    // Combine with OR: at least one actor must differ
    if all_blocking_clauses.is_empty() {
        Ok(Bool::from_bool(true))
    } else if all_blocking_clauses.len() == 1 {
        Ok(all_blocking_clauses
            .into_iter()
            .next()
            .expect("len checked above"))
    } else {
        Ok(Bool::or(&all_blocking_clauses))
    }
}

#[cfg(test)]
mod tests {
    use super::test_support::standard_encoder;
    use super::*;
    use crate::dsl::types::{RoadSpec, StraightRoadSpec};
    use crate::ltl::generator::LTLGenerator;
    use crate::test_support::cut_in_from_right_spec;

    /// `SatResult::Unknown` must never be reported to the caller as
    /// `Unsatisfiable` — a solver timeout/incompleteness is a different diagnosis
    /// from a proof that no scenario exists. Exercised at the `drive_generation`
    /// level with a stubbed solve result, since forcing a real Z3 `unknown` would
    /// require deliberately leaving the decidable linear-arithmetic fragment.
    #[test]
    fn unknown_on_first_attempt_reports_solver_unknown_not_unsatisfiable() {
        let result: Result<Vec<Scenario>> = drive_generation(
            1,
            None::<fn(usize, &Scenario) -> Result<()>>,
            |_prev_scenarios| Ok(SolveOutcome::Unknown),
            "solver",
        );

        match result {
            Err(ScenarioGenError::SolverUnknown) => {}
            other => panic!("expected Err(SolverUnknown), got {other:?}"),
        }
    }

    /// Unsat, by contrast, is a legitimate proof there is no (further) solution and
    /// must still map to `Unsatisfiable` when nothing was generated.
    #[test]
    fn unsat_on_first_attempt_still_reports_unsatisfiable() {
        let result: Result<Vec<Scenario>> = drive_generation(
            1,
            None::<fn(usize, &Scenario) -> Result<()>>,
            |_prev_scenarios| Ok(SolveOutcome::Unsat),
            "solver",
        );

        assert!(
            matches!(result, Err(ScenarioGenError::Unsatisfiable)),
            "expected Err(Unsatisfiable), got {result:?}"
        );
    }

    /// A scenario model can reject a spec in `add_z3_constraints`. The encoding pipeline
    /// gives that error to its caller unchanged: an `InvalidSpec` stays `InvalidSpec`, with
    /// the text of the model and no other label (F29). The pedestrian model reads
    /// `min_distance` there when the mode is `enforce`. In the product,
    /// `LTLGenerator::generate` rejects a spec with no `min_distance` first, thus no public
    /// call reaches this error. The spec goes in with the formula `True` to get past it.
    #[test]
    fn model_invalid_spec_reaches_the_caller_as_invalid_spec() {
        let spec = ScenarioSpec {
            min_distance: None,
            ..crate::test_support::pedestrian_crossing_spec()
        };
        let model = spec.scenario_type.get_model();
        let result = z3::with_z3_config(&Config::new(), || {
            let mut encoder = Z3Encoder::new(spec);
            encode_standard_pipeline(&mut encoder, &LTLFormula::True, &*model)
        });
        match result {
            Err(ScenarioGenError::InvalidSpec(message)) => {
                assert_eq!(message, "missing field `min_distance`");
            }
            other => panic!("expected Err(InvalidSpec), got {other:?}"),
        }
    }

    /// Minimal placeholder `Scenario` for `SolveOutcome::Sat` stubs — its contents are
    /// irrelevant to the `drive_generation` control-flow tests, only its presence.
    fn dummy_scenario() -> Scenario {
        Scenario {
            scenario_id: "test".to_string(),
            scenario_type: "cut_in_left".to_string(),
            time_step: 0.5,
            duration: 1.0,
            road: RoadSpec::Straight(StraightRoadSpec {
                num_lanes: 1,
                lane_width: 3.5,
                lane_directions: vec![1],
                road_length: None,
            }),
            actors: vec![],
            validation: crate::scenario::model::ValidationInfo {
                min_ttc: None,
                min_distance: None,
                all_constraints_satisfied: true,
                safety_violations: vec![],
                violations: vec![],
                max_acceleration: 0.0,
                max_deceleration: 0.0,
                acceleration_violations: vec![],
                pet: vec![],
            },
            optimization: None,
        }
    }

    /// A partial result (some scenarios generated, then Unknown) is still returned
    /// as `Ok` — documented behaviour, see `drive_generation`'s doc comment — but the
    /// caller has no way to tell from the `Ok` alone that generation was cut short by
    /// an UNKNOWN rather than by genuinely running out of unique solutions. This test
    /// pins the current decision (partial success) so a future change to it is
    /// deliberate, not silent.
    #[test]
    fn unknown_after_partial_success_returns_scenarios_generated_so_far() {
        let mut attempt = 0;
        let result: Result<Vec<Scenario>> = drive_generation(
            3,
            None::<fn(usize, &Scenario) -> Result<()>>,
            |_prev_scenarios| {
                attempt += 1;
                if attempt == 1 {
                    Ok(SolveOutcome::Sat(Box::new(dummy_scenario())))
                } else {
                    Ok(SolveOutcome::Unknown)
                }
            },
            "solver",
        );

        let scenarios = result.expect("partial success should be Ok, not Err");
        assert_eq!(scenarios.len(), 1);
    }

    fn create_test_spec() -> ScenarioSpec {
        ScenarioSpec {
            num_scenarios: 5,
            ..cut_in_from_right_spec()
        }
    }

    #[test]
    fn test_generate_multiple_scenarios() {
        let spec = create_test_spec();
        let ltl_formula = LTLGenerator::generate(&spec).unwrap();

        // Generate 3 scenarios
        let scenarios = generate_scenarios(
            &spec,
            &ltl_formula,
            3,
            &GenerateOptions::default(),
            None::<fn(usize, &Scenario) -> Result<()>>,
        )
        .unwrap();

        // Three, not merely "not empty": with stratification a `SatResult::Unsat` from
        // one stratum cell must be recovered from by the fallback ladder, not reported
        // upward as "no more scenarios exist". If that ever regresses this batch
        // silently shrinks.
        assert_eq!(
            scenarios.len(),
            3,
            "the fallback ladder must still deliver the full batch"
        );
        println!("Generated {} scenarios", scenarios.len());

        // Verify each scenario is different
        for (i, scenario) in scenarios.iter().enumerate() {
            let npc = scenario.get_actor("npc").unwrap();
            let npc_px0 = npc.states[0].position().x;
            let npc_vx0 = npc.states[0].velocity().vx;

            println!("Scenario {}: NPC px0={:.2}, vx0={:.2}", i, npc_px0, npc_vx0);

            // Verify NPC eventually changes to lane 1
            let mut found_lane_change = false;
            for state in &npc.states {
                if state.lane() == 1 {
                    found_lane_change = true;
                    break;
                }
            }
            assert!(found_lane_change, "NPC should change to lane 1");
        }

        // Verify scenarios are different (at least one parameter different)
        if scenarios.len() >= 2 {
            let npc0 = scenarios[0].get_actor("npc").unwrap();
            let npc1 = scenarios[1].get_actor("npc").unwrap();

            let px0_0 = npc0.states[0].position().x;
            let vx0_0 = npc0.states[0].velocity().vx;
            let px0_1 = npc1.states[0].position().x;
            let vx0_1 = npc1.states[0].velocity().vx;

            let different = (px0_0 - px0_1).abs() > 0.01 || (vx0_0 - vx0_1).abs() > 0.01;
            assert!(
                different,
                "Scenarios should have different initial conditions"
            );
        }
    }

    /// The strata of an actor on `road_bwd` are cells of its YAML `position` (the world `x`)
    /// and of its speed. `assert_strata` maps a position cell `[lo, hi]` to `[L - hi, L - lo]`
    /// of `s` on `road_bwd`, as the start position is mapped. Thus each scenario starts the
    /// oncoming actor inside the world cell and the speed cell that the plan gives it.
    #[test]
    fn strata_of_a_backward_actor_are_cells_of_its_world_position_and_speed() {
        use crate::dsl::types::ValueOrRange;
        use crate::test_support::{actor, road, spec};
        let npc = crate::dsl::types::ActorSpec {
            ..actor(
                "npc",
                ActorRole::Npc,
                1,
                ValueOrRange::Range([150.0, 180.0]),
                ValueOrRange::Range([10.0, 14.0]),
            )
        };
        let ego = actor(
            "ego",
            ActorRole::Ego,
            0,
            ValueOrRange::Value(0.0),
            ValueOrRange::Value(12.0),
        );
        let spec = ScenarioSpec {
            road: Some(road(vec![1, -1])),
            num_scenarios: 3,
            ..spec(crate::dsl::types::ScenarioType::Pass, vec![ego, npc])
        };
        let options = GenerateOptions::default();
        let plan = DiversityPlan::new(&spec, 3, options.seed);
        let scenarios = generate_scenarios(
            &spec,
            &LTLFormula::True,
            3,
            &options,
            None::<fn(usize, &Scenario) -> Result<()>>,
        )
        .unwrap();
        assert_eq!(scenarios.len(), 3);

        for (i, scenario) in scenarios.iter().enumerate() {
            let start = &scenario.get_actor("npc").unwrap().states[0];
            for stratum in plan.strata_for(i, 0) {
                let value = match stratum.kind {
                    DimensionKind::LongitudinalPosition => start.position().x,
                    DimensionKind::LongitudinalVelocity => -start.velocity().vx,
                };
                assert!(
                    stratum.lo - 1e-6 <= value && value <= stratum.hi + 1e-6,
                    "scenario {i}: npc {:?} = {value} is outside its cell [{}, {}]",
                    stratum.kind,
                    stratum.lo,
                    stratum.hi
                );
            }
        }
    }

    #[test]
    fn test_blocking_clause() {
        let spec = create_test_spec();

        // Generate first scenario in its own context
        let cfg = Config::new();
        let scenario1 = z3::with_z3_config(&cfg, || {
            let mut encoder = Z3Encoder::new(spec.clone());

            encoder.create_variables();
            encoder.encode_initial_conditions();

            // Generate first scenario
            let ltl_formula = LTLGenerator::generate(&spec).unwrap();
            let scenario_model = spec.scenario_type.get_model();
            encoder.encode_kinematics();
            encoder.encode_velocity_constraints();
            encoder.encode_acceleration_constraints();
            encoder.encode_lane_velocity_constraints();
            encoder.encode_lateral_velocity_bounds();
            encoder.encode_ltl(&ltl_formula);
            encoder
                .encode_scenario_specific_constraints(&*scenario_model)
                .unwrap();
            // Safety constraints are now included in LTL formula via generate_safety()

            let result = encoder.check();
            assert_eq!(result, SatResult::Sat);

            let model = encoder.get_model().unwrap();
            encoder.extract_scenario(&model).unwrap()
        });

        // Generate second scenario in a separate context (not nested)
        let cfg2 = Config::new();
        let scenario2 = z3::with_z3_config(&cfg2, || {
            let ltl_formula = LTLGenerator::generate(&spec).unwrap();
            let scenario_model = spec.scenario_type.get_model();
            let mut enc = Z3Encoder::new(spec.clone());
            enc.create_variables();
            enc.encode_initial_conditions();
            enc.encode_kinematics();
            enc.encode_velocity_constraints();
            enc.encode_acceleration_constraints();
            enc.encode_lane_velocity_constraints();
            enc.encode_lateral_velocity_bounds();
            enc.encode_ltl(&ltl_formula);
            enc.encode_scenario_specific_constraints(&*scenario_model)
                .unwrap();
            // Safety constraints are now included in LTL formula via generate_safety()

            // Add blocking clause
            let blocking = create_blocking_clause(&enc, &scenario1).unwrap();
            enc.assert_constraint(&blocking);

            // Should still be satisfiable (with different solution)
            let result2 = enc.check();
            assert_eq!(result2, SatResult::Sat);

            let model2 = enc.get_model().unwrap();
            enc.extract_scenario(&model2).unwrap()
        });

        // Verify scenarios are different
        let npc1 = scenario1.get_actor("npc").unwrap();
        let npc2 = scenario2.get_actor("npc").unwrap();

        let px1 = npc1.states[0].position().x;
        let vx1 = npc1.states[0].velocity().vx;
        let px2 = npc2.states[0].position().x;
        let vx2 = npc2.states[0].velocity().vx;

        println!("Scenario 1: px0={:.2}, vx0={:.2}", px1, vx1);
        println!("Scenario 2: px0={:.2}, vx0={:.2}", px2, vx2);

        let different = (px1 - px2).abs() > 0.01 || (vx1 - vx2).abs() > 0.01;
        assert!(different, "Scenarios should be different");
    }

    /// The blocking clause compares the previous start with `s` and `s_dot`, the variables of
    /// the encoder. On a junction path the world `x` is not `s`. A clause on `x` blocks
    /// nothing. Thus a solve that pins every start to the previous start must be unsatisfiable.
    #[test]
    fn blocking_clause_blocks_the_previous_junction_start() {
        let yaml = "scenario_type: crossing_conflict\ntime_step: 0.25\nduration: 7.0\n\
                    num_scenarios: 2\nroad:\n  t_junction: { lane_width: 3.5, corner: 2.0, \
                    arm_length: 50.0 }\npet: { min: 1.0 }\n\
                    behavior: { first: npc, second: ego }\nactors:\n  \
                    - { id: ego, role: ego, path: left_turn, distance_to_zone: [8.0, 15.0], \
                    initial_speed: [3.0, 5.0], acceleration: [-3.0, 2.0] }\n  \
                    - { id: npc, role: npc, path: straight_sb, distance_to_zone: [5.0, 15.0], \
                    initial_speed: [6.0, 9.0], acceleration: [-3.0, 2.0] }\n";
        let spec = crate::dsl::parser::parse_yaml(yaml).expect("a valid junction spec");
        let first = z3::with_z3_config(&Config::new(), || {
            let encoder = standard_encoder(spec.clone());
            assert_eq!(encoder.check(), SatResult::Sat);
            let model = encoder.get_model().expect("a model");
            encoder.extract_scenario(&model).expect("a scenario")
        });
        z3::with_z3_config(&Config::new(), || {
            let mut encoder = standard_encoder(spec.clone());
            for actor in &spec.actors {
                let frenet = first.get_actor(&actor.id).expect("an actor").states[0]
                    .frenet
                    .clone()
                    .expect("a path frame");
                let s = encoder.get_s(&actor.id, 0).eq(real_from_f64(frenet.s));
                let s_dot = encoder
                    .get_s_dot(&actor.id, 0)
                    .eq(real_from_f64(frenet.s_dot));
                encoder.assert_constraint(&s);
                encoder.assert_constraint(&s_dot);
            }
            assert_eq!(
                encoder.check(),
                SatResult::Sat,
                "the previous start must be possible before the blocking clause"
            );
            let blocking = create_blocking_clause(&encoder, &first).expect("a clause");
            encoder.assert_constraint(&blocking);
            assert_eq!(encoder.check(), SatResult::Unsat);
        });
    }
}
