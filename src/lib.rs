//! ScenarioWeaver
//!
//! Generate driving test scenarios from high-level specifications using
//! Linear Temporal Logic (LTL) + Z3 SMT solver.

pub mod dsl;
pub mod error;
mod ltl;
mod road;
pub mod scenario;
mod scenarios;
mod solver;

pub use solver::DEFAULT_DIVERSITY_SEED;

// Only the tests in `tests/` and the hidden `--pin-check` flag use these items. They are
// not part of the API. The feature `test-support` turns them on. The tests get the feature
// from the dev-dependency of the crate on itself (see `Cargo.toml`).
#[cfg(feature = "test-support")]
#[doc(hidden)]
pub use scenario::model::path_state_to_world;
#[cfg(feature = "test-support")]
#[doc(hidden)]
pub use solver::encoder::SIDEWALK_WIDTH;
#[cfg(feature = "test-support")]
#[doc(hidden)]
pub use solver::encoder_utils::same_lane_f64;

#[cfg(test)]
mod test_support;

// The Rust blocks of these docs run as doctests. `cargo doc` does not see this module.
// The blocks of `creating-scenario-types.md` are `ignore`: they are code inside this crate
// (`crate::` paths), and a doctest is an external crate.
#[cfg(doctest)]
mod docs_examples {
    #[doc = include_str!("../docs/output-formats.md")]
    pub struct OutputFormats;

    #[doc = include_str!("../docs/creating-scenario-types.md")]
    pub struct CreatingScenarioTypes;
}

use dsl::types::OptimizationTarget;
use error::{Result, ScenarioGenError};
use scenario::model::Scenario;
use std::time::Duration;
use z3::SatResult;

/// The options of one generate call: the diversity seed of a batch and the time limit of
/// each Z3 check.
///
/// A generate function reads its options only for that call. The options of one call do
/// not change another call.
///
/// The type is `#[non_exhaustive]`, thus a later version can add a field. Outside this
/// crate, a struct literal of the type does not compile, also not with
/// `..Default::default()`. Start from [`GenerateOptions::default()`] and set a field with
/// its `with_` method.
///
/// # Example
/// ```no_run
/// use scenario_weaver::{generate_multiple_scenarios_from_spec, GenerateOptions};
/// use scenario_weaver::dsl::parser::parse_yaml_file;
/// use scenario_weaver::scenario::model::Scenario;
/// use std::path::Path;
/// use std::time::Duration;
///
/// let spec = parse_yaml_file(Path::new("scenario.yaml")).unwrap();
/// let options = GenerateOptions::default()
///     .with_seed(7)
///     .with_timeout(Some(Duration::from_secs(60)));
/// let no_callback = None::<fn(usize, &Scenario) -> scenario_weaver::error::Result<()>>;
/// let scenarios = generate_multiple_scenarios_from_spec(spec, 5, &options, no_callback).unwrap();
/// ```
#[derive(Debug, Clone)]
#[non_exhaustive]
pub struct GenerateOptions {
    /// The seed of the stratum permutations that spread a batch over the ranges of the
    /// spec. The same seed and the same spec give the same batch. A different seed gives
    /// a different batch that is equally valid. The single-scenario functions do not read
    /// the seed. Default: [`DEFAULT_DIVERSITY_SEED`].
    pub seed: u64,
    /// The time limit of each Z3 check, or `None` for no limit. Default: `None`.
    ///
    /// The limit applies to each call of `check` on a solver or an optimizer: the diversity
    /// ladder of a batch can make more than one. A check that reaches the limit gives
    /// [`ScenarioGenError::SolverUnknown`] before the first scenario of a batch. After the
    /// first scenario, a batch returns the scenarios that it has. The limit is rounded up to
    /// a whole millisecond, and a value above `u32::MAX` ms (about 49.7 days) is cut to
    /// `u32::MAX` ms, the largest value of the Z3 parameter `timeout`.
    pub timeout: Option<Duration>,
}

impl Default for GenerateOptions {
    /// The seed [`DEFAULT_DIVERSITY_SEED`] and no time limit.
    fn default() -> Self {
        Self {
            seed: DEFAULT_DIVERSITY_SEED,
            timeout: None,
        }
    }
}

impl GenerateOptions {
    /// Set [`seed`](Self::seed).
    #[must_use]
    pub fn with_seed(mut self, seed: u64) -> Self {
        self.seed = seed;
        self
    }

    /// Set [`timeout`](Self::timeout). `None` removes the limit.
    #[must_use]
    pub fn with_timeout(mut self, timeout: Option<Duration>) -> Self {
        self.timeout = timeout;
        self
    }
}

/// The Z3 `Config` of each check of a generate call: the `timeout` parameter is `timeout`
/// in whole milliseconds ([`GenerateOptions::timeout`] gives the rounding). With no limit
/// the config has no parameter.
pub(crate) fn solver_config(timeout: Option<Duration>) -> z3::Config {
    let mut cfg = z3::Config::new();
    if let Some(limit) = timeout {
        let ms = limit.as_nanos().div_ceil(1_000_000).max(1);
        cfg.set_timeout_msec(u64::from(u32::try_from(ms).unwrap_or(u32::MAX)));
    }
    cfg
}

/// Generate a single scenario from YAML specification
///
/// This is the main entry point for scenario generation.
///
/// # Arguments
/// * `yaml_content` - YAML specification string
///
/// # Returns
/// A single generated scenario with actor trajectories
///
/// The function always gives one scenario. It does not read `num_scenarios` from the
/// YAML for the count. Validation still rejects a value of 0.
///
/// The function uses [`GenerateOptions::default()`]: no time limit. To set the options,
/// parse the YAML with [`dsl::parser::parse_yaml`] and call
/// [`generate_single_scenario_from_spec`].
///
/// # Errors
/// - [`ScenarioGenError::YamlParse`] if the YAML text does not parse into a spec.
/// - Each error of [`generate_single_scenario_from_spec`].
pub fn generate_single_scenario(yaml_content: &str) -> Result<Scenario> {
    let spec = dsl::parser::parse_yaml(yaml_content)?;
    generate_single_scenario_from_spec(spec, &GenerateOptions::default())
}

/// Generate a single scenario from a pre-parsed specification
///
/// Use this when you have already parsed and possibly modified the spec,
/// to avoid a fragile YAML round-trip.
///
/// The function validates the spec before it generates. All generation paths use the
/// same validation.
///
/// On a `t_junction` road the function sets the start `position` of each actor from its
/// `distance_to_zone`. A change to `distance_to_zone` after the parse has an effect.
///
/// The function always gives one scenario. It does not read `spec.num_scenarios` for
/// the count. Validation still rejects a value of 0.
///
/// `options.timeout` is the time limit of each Z3 check. The function does not read
/// `options.seed`: the seed spreads a batch, and one scenario is not a batch.
///
/// # Errors
/// - [`ScenarioGenError::InvalidSpec`] if the spec or its scenario type is not valid.
/// - [`ScenarioGenError::Unsatisfiable`] if Z3 proves that no scenario satisfies the spec.
/// - [`ScenarioGenError::SolverUnknown`] if Z3 cannot decide (incompleteness, or the
///   check reaches `options.timeout`).
/// - [`ScenarioGenError::ExtractionFailed`], [`ScenarioGenError::Z3ModelParsing`] or
///   [`ScenarioGenError::ActorNotFound`] if the extraction of the Z3 model fails. These are
///   internal errors.
pub fn generate_single_scenario_from_spec(
    mut spec: dsl::types::ScenarioSpec,
    options: &GenerateOptions,
) -> Result<Scenario> {
    dsl::parser::place_at_zone_distance(&mut spec)?;
    let scenario_model = spec.scenario_type.get_model();

    // Validation is intentionally omitted here; LTLGenerator::generate is the
    // canonical validation point and runs unconditionally on all code paths.
    let ltl_formula = ltl::generator::LTLGenerator::generate(&spec)?;

    match spec.resolved_optimization_target() {
        OptimizationTarget::None => {
            generate_with_solver(spec, &ltl_formula, &*scenario_model, options.timeout)
        }
        target => {
            tracing::info!("Optimization target: {:?}", target);
            generate_with_optimizer(
                spec,
                &ltl_formula,
                target,
                &*scenario_model,
                options.timeout,
            )
        }
    }
}

/// Check that the encoder of `spec` accepts the trajectories of `scenario`: `Ok(true)` for
/// SAT, `Ok(false)` for UNSAT.
///
/// Not API. It exists only with the feature `test-support`. The hidden flag `--pin-check`
/// of the binary uses it for the cross-check of two encoders (D11 of the paths campaign). The check pins the world position and velocity of
/// each actor at each step, with a box of 1e-6. It adds the LTL, the safety set and the
/// constraints of the scenario type. It does not add the diversity constraints of a
/// multi-solve or an optimizer objective.
///
/// # Errors
/// - [`ScenarioGenError::InvalidSpec`] if the spec is not valid, or if a trajectory does
///   not have one state for each step of the spec.
/// - [`ScenarioGenError::ActorNotFound`] if `scenario` has no trajectory for an actor of
///   the spec.
/// - [`ScenarioGenError::SolverUnknown`] if Z3 cannot decide.
#[cfg(feature = "test-support")]
#[doc(hidden)]
pub fn pin_check(spec: dsl::types::ScenarioSpec, scenario: &Scenario) -> Result<bool> {
    match solver::pin::pin_check(spec, scenario)? {
        SatResult::Sat => Ok(true),
        SatResult::Unsat => Ok(false),
        SatResult::Unknown => Err(ScenarioGenError::SolverUnknown),
    }
}

/// Generate scenario using standard Z3 Solver (SAT checking)
fn generate_with_solver(
    spec: dsl::types::ScenarioSpec,
    ltl_formula: &ltl::formula::LTLFormula,
    scenario_model: &dyn scenarios::ScenarioModel,
    timeout: Option<Duration>,
) -> Result<Scenario> {
    let cfg = solver_config(timeout);
    z3::with_z3_config(&cfg, || {
        let mut encoder = solver::Z3Encoder::new(spec);
        solver::multi_solve::encode_standard_pipeline(&mut encoder, ltl_formula, scenario_model)?;

        require_sat(encoder.check())?;
        let model = encoder.get_model().ok_or_else(|| {
            ScenarioGenError::ExtractionFailed("Failed to get Z3 model".to_string())
        })?;
        encoder.extract_scenario(&model)
    })
}

/// Turn a solver verdict into `Ok(())` for SAT, or into the error that the caller sees.
///
/// `Unknown` (timeout or incompleteness) becomes [`ScenarioGenError::SolverUnknown`], as on
/// the multi-scenario path: it is not an encoding error and not a proof of `Unsatisfiable`.
fn require_sat(result: SatResult) -> Result<()> {
    match result {
        SatResult::Sat => Ok(()),
        SatResult::Unsat => Err(ScenarioGenError::Unsatisfiable),
        SatResult::Unknown => Err(ScenarioGenError::SolverUnknown),
    }
}

/// Map a DSL optimization target to the solver-backend's target.
///
/// Shared by the single-scenario optimizer path ([`generate_with_optimizer`]) and the
/// multi-scenario optimizer path ([`solver::multi_solve::generate_scenarios`]) so the
/// two paths cannot silently diverge on what `--optimize` / `optimization_target:`
/// means: `--optimize` must be honoured regardless of `num_scenarios`, not only
/// when it is `1`.
pub(crate) fn dsl_target_to_backend_target(
    target: dsl::types::OptimizationTarget,
) -> Result<solver::backend::OptimizationTarget> {
    use dsl::types::OptimizationTarget as Dsl;
    use solver::backend::OptimizationTarget as Backend;

    match target {
        Dsl::MinimizeTtc => Ok(Backend::MinimizeTtc),
        Dsl::MinimizeDistance => Ok(Backend::MinimizeDistance),
        Dsl::MaximizeSeverity => Ok(Backend::MaximizeSeverity),
        Dsl::MaximizeTtc => Ok(Backend::MaximizeTtc),
        Dsl::MinimizePet => Ok(Backend::MinimizePet),
        Dsl::None => Err(ScenarioGenError::InvalidSpec(
            "OptimizationTarget::None passed to optimizer path".to_string(),
        )),
    }
}

/// Generate scenario using Z3 Optimize (objective optimization)
fn generate_with_optimizer(
    spec: dsl::types::ScenarioSpec,
    ltl_formula: &ltl::formula::LTLFormula,
    target: dsl::types::OptimizationTarget,
    scenario_model: &dyn scenarios::ScenarioModel,
    timeout: Option<Duration>,
) -> Result<Scenario> {
    use solver::backend::OptimizerBackend;

    let backend_target = dsl_target_to_backend_target(target)?;
    let optimize_actors = spec
        .optimize
        .as_ref()
        .map(|o| [o.actors[0].clone(), o.actors[1].clone()]);

    let cfg = solver_config(timeout);
    z3::with_z3_config(&cfg, || {
        let backend = OptimizerBackend::new(backend_target);
        let mut encoder = solver::GenericEncoder::with_backend(spec, backend);

        solver::multi_solve::encode_standard_pipeline(&mut encoder, ltl_formula, scenario_model)?;
        encoder.encode_objective();

        require_sat(encoder.check())?;
        let model = encoder.get_model().ok_or_else(|| {
            ScenarioGenError::ExtractionFailed("Failed to get Z3 model".to_string())
        })?;

        encoder.extract_optimal_value(&model);
        let opt_val = encoder.get_optimal_value();

        let mut scenario = encoder.extract_scenario(&model)?;

        scenario.optimization = Some(scenario::model::OptimizationInfo {
            target: format!("{:?}", target),
            optimal_value: opt_val,
            actors: optimize_actors,
        });

        Ok(scenario)
    })
}

/// Generate multiple diverse scenarios from YAML specification
///
/// Stratified sampling spreads the batch: each scenario gets its own stratum of the
/// free initial-condition ranges of every actor, the ego included. Blocking clauses make
/// sure that no two scenarios are near-duplicates.
///
/// # Arguments
/// * `yaml_content` - YAML specification string
/// * `num_scenarios` - Number of scenarios to generate. This argument sets the count;
///   the function does not read `num_scenarios` from the YAML for the count.
/// * `callback` - Optional callback invoked after each scenario is generated
///
/// # Returns
/// A vector of generated scenarios
///
/// The function uses [`GenerateOptions::default()`]: the seed [`DEFAULT_DIVERSITY_SEED`]
/// and no time limit. To set the options, parse the YAML with
/// [`dsl::parser::parse_yaml`] and call [`generate_multiple_scenarios_from_spec`].
///
/// # Errors
/// - [`ScenarioGenError::YamlParse`] if the YAML text does not parse into a spec.
/// - [`ScenarioGenError::Unsatisfiable`] or [`ScenarioGenError::SolverUnknown`] if Z3
///   does not find the first scenario.
/// - Each error of [`generate_multiple_scenarios_from_spec`]. That list also
///   tells when a batch with fewer scenarios than `num_scenarios` comes back as `Ok`.
pub fn generate_multiple_scenarios<F>(
    yaml_content: &str,
    num_scenarios: usize,
    callback: Option<F>,
) -> Result<Vec<Scenario>>
where
    F: FnMut(usize, &Scenario) -> Result<()>,
{
    let spec = dsl::parser::parse_yaml(yaml_content)?;
    generate_multiple_scenarios_from_spec(
        spec,
        num_scenarios,
        &GenerateOptions::default(),
        callback,
    )
}

/// Generate multiple diverse scenarios from a pre-parsed specification
///
/// Use this when you have already parsed and possibly modified the spec,
/// to avoid a fragile YAML round-trip.
///
/// `options.seed` drives the Latin-hypercube stratum permutations that spread the batch
/// across the spec's declared ranges. The same seed and spec reproduce the same batch; a
/// different seed gives a different, equally valid one. The seed has no YAML key.
/// `options.timeout` is the time limit of each Z3 check.
///
/// The `num_scenarios` argument sets the count. The function does not read
/// `spec.num_scenarios` for the count. Validation still rejects a `spec.num_scenarios`
/// of 0.
///
/// # Errors
/// - [`ScenarioGenError::InvalidSpec`] if `num_scenarios` is 0, or if the spec or its
///   scenario type is not valid.
/// - [`ScenarioGenError::Unsatisfiable`] if Z3 finds no scenario. If Z3 stops after one
///   or more scenarios, the function returns those scenarios as `Ok`.
/// - [`ScenarioGenError::SolverUnknown`] if Z3 cannot decide (incompleteness, or a check
///   reaches `options.timeout`) before it finds the first scenario. After one or more
///   scenarios, the function returns those scenarios as `Ok`.
/// - The error that `callback` returns. The first callback error stops the batch.
/// - [`ScenarioGenError::ExtractionFailed`], [`ScenarioGenError::Z3ModelParsing`] or
///   [`ScenarioGenError::ActorNotFound`] if a blocking clause or the extraction of the Z3
///   model fails. These are internal errors.
pub fn generate_multiple_scenarios_from_spec<F>(
    mut spec: dsl::types::ScenarioSpec,
    num_scenarios: usize,
    options: &GenerateOptions,
    callback: Option<F>,
) -> Result<Vec<Scenario>>
where
    F: FnMut(usize, &Scenario) -> Result<()>,
{
    dsl::parser::place_at_zone_distance(&mut spec)?;
    let ltl_formula = ltl::generator::LTLGenerator::generate(&spec)?;
    solver::multi_solve::generate_scenarios(&spec, &ltl_formula, num_scenarios, options, callback)
}

/// Export a scenario to OpenSCENARIO XML format
///
/// Converts an internally generated scenario to OpenSCENARIO (.xosc) format
/// for use with OpenSCENARIO-compliant simulation platforms (e.g. CARLA).
///
/// # Arguments
/// * `scenario` - The scenario to export
///
/// # Returns
/// XML string in OpenSCENARIO format
///
/// # Errors
/// Returns error if XML serialization fails
///
/// # Example
/// ```no_run
/// use scenario_weaver::{generate_single_scenario, export_scenario_to_xosc};
///
/// let yaml = std::fs::read_to_string("scenario.yaml").unwrap();
/// let scenario = generate_single_scenario(&yaml).unwrap();
/// let xosc_xml = export_scenario_to_xosc(&scenario).unwrap();
/// std::fs::write("scenario.xosc", xosc_xml).unwrap();
/// ```
pub fn export_scenario_to_xosc(scenario: &Scenario) -> Result<String> {
    scenario::export_to_xosc(scenario)
}

/// Export a scenario to OpenSCENARIO XML format with an OpenDRIVE road reference
///
/// Embeds a `<RoadNetwork><LogicFile>` reference to `xodr_path` inside the
/// generated .xosc.  Use a relative path so the two files stay portable.
pub fn export_scenario_to_xosc_with_road_file(
    scenario: &Scenario,
    xodr_path: &str,
) -> Result<String> {
    scenario::export_to_xosc_with_road_file(scenario, xodr_path)
}

/// Export a scenario to SVG format for visualization
///
/// Generates an SVG file showing vehicle trajectories, lane layout, and safety metrics.
///
/// # Example
/// ```no_run
/// use scenario_weaver::{generate_single_scenario, export_scenario_to_svg};
///
/// let yaml = std::fs::read_to_string("scenario.yaml").unwrap();
/// let scenario = generate_single_scenario(&yaml).unwrap();
/// let svg = export_scenario_to_svg(&scenario).unwrap();
/// std::fs::write("scenario.svg", svg).unwrap();
/// ```
pub fn export_scenario_to_svg(scenario: &Scenario) -> Result<String> {
    scenario::export_to_svg(scenario)
}

/// Export a scenario to animated GIF format
///
/// Generates a GIF animation showing vehicle trajectories evolving over time
/// at 10 FPS with real-time metrics displayed as text overlay.
///
/// # Example
/// ```no_run
/// use scenario_weaver::{generate_single_scenario, export_scenario_to_gif};
///
/// let yaml = std::fs::read_to_string("scenario.yaml").unwrap();
/// let scenario = generate_single_scenario(&yaml).unwrap();
/// let gif_bytes = export_scenario_to_gif(&scenario).unwrap();
/// std::fs::write("scenario.gif", gif_bytes).unwrap();
/// ```
pub fn export_scenario_to_gif(scenario: &Scenario) -> Result<Vec<u8>> {
    scenario::export_to_gif(scenario)
}

/// Export a scenario to animated GIF format with custom resolution
///
/// # Example
/// ```no_run
/// use scenario_weaver::{generate_single_scenario, export_scenario_to_gif_with_resolution, Resolution};
///
/// let yaml = std::fs::read_to_string("scenario.yaml").unwrap();
/// let scenario = generate_single_scenario(&yaml).unwrap();
/// let gif_bytes = export_scenario_to_gif_with_resolution(&scenario, Resolution::High).unwrap();
/// std::fs::write("scenario.gif", gif_bytes).unwrap();
/// ```
pub fn export_scenario_to_gif_with_resolution(
    scenario: &Scenario,
    resolution: scenario::Resolution,
) -> Result<Vec<u8>> {
    scenario::export_to_gif_with_resolution(scenario, resolution)
}

/// Export a scenario to OpenDRIVE XML format
///
/// Generates an OpenDRIVE 1.7 road network file (.xodr) from the scenario's
/// `RoadSpec`. A straight road gives one road (road `"0"`). A `t_junction`
/// road gives three arm roads, three connecting roads (roads `"1"` to `"6"`)
/// and one junction (junction `"100"`).
///
/// Pass the spec that made the scenario. The exporter reads these keys of it:
/// - `rules.sidewalk_width` sets the floor of the sidewalk width.
/// - `rules.road_length_per_second` sets the fallback length, when the road has
///   no `road_length`.
/// - `max_velocity` sets `<speed max="...">` of each road. This is the limit that
///   the validator checks. When the spec has no `max_velocity`, the limit comes
///   from the trajectories: the fastest speed of any actor, rounded up to a
///   multiple of 5 m/s, with a floor of 30 m/s.
///
/// # Errors
/// Returns an error if XML serialization fails.
pub fn export_scenario_to_xodr(
    scenario: &Scenario,
    spec: &dsl::types::ScenarioSpec,
) -> Result<String> {
    scenario::export_to_xodr(scenario, &spec.rules, spec.max_velocity)
}

/// Export a scenario to OpenLabel 1.0.0 JSON format
///
/// Generates an OpenLabel file containing scenario metadata, one `objects`
/// entry per actor (named identically to the corresponding `.xosc`
/// `<ScenarioObject name="...">`, so the two files can be joined by name),
/// one `frames` entry per timestep carrying each actor's position at that
/// time, and semantic tags (scenario category, lane-change direction, actor
/// roles, behaviors).
///
/// # Example
/// ```no_run
/// use scenario_weaver::{generate_single_scenario, export_scenario_to_openlabel};
///
/// let yaml = std::fs::read_to_string("scenario.yaml").unwrap();
/// let scenario = generate_single_scenario(&yaml).unwrap();
/// let ol_json = export_scenario_to_openlabel(&scenario).unwrap();
/// std::fs::write("scenario.ol.json", ol_json).unwrap();
/// ```
pub fn export_scenario_to_openlabel(scenario: &Scenario) -> Result<String> {
    scenario::export_to_openlabel(scenario)
}

/// Re-export the Resolution type for GIF export configuration
pub use scenario::Resolution;

#[cfg(test)]
mod tests {
    use super::*;

    /// T7 (F25): a solver `Unknown` on the single-scenario paths must reach the caller as
    /// `SolverUnknown`, the same error as the multi-scenario path. It is not an encoding
    /// error and not a proof that no scenario exists. Both `generate_with_solver` and
    /// `generate_with_optimizer` send their verdict through `require_sat`. A real Z3
    /// `unknown` needs an encoding outside decidable linear arithmetic, so the verdict is
    /// given directly, as in `multi_solve`'s
    /// `unknown_on_first_attempt_reports_solver_unknown_not_unsatisfiable`.
    #[test]
    fn require_sat_maps_each_verdict_to_its_error() {
        assert!(matches!(require_sat(SatResult::Sat), Ok(())));
        assert!(matches!(
            require_sat(SatResult::Unsat),
            Err(ScenarioGenError::Unsatisfiable)
        ));
        match require_sat(SatResult::Unknown) {
            Err(ScenarioGenError::SolverUnknown) => {}
            other => panic!("expected Err(SolverUnknown), got {other:?}"),
        }
    }
}
