//! CLI for ScenarioWeaver

use anyhow::{Context, Result};
use clap::Parser;
use std::path::PathBuf;
use tracing::Level;

/// Optimization target options.
///
/// These are the *CLI* spellings (kebab-case). The YAML field `optimization_target:` uses
/// snake_case for the same set (`minimize_ttc`, ...); the two are not interchangeable.
#[derive(Clone, Debug, clap::ValueEnum)]
enum OptimizeTarget {
    /// Minimize the smallest same-lane time-to-collision (worst near-miss)
    MinTtc,
    /// Minimize the smallest same-lane gap (closest approach)
    MinDistance,
    /// Maximize the highest same-lane closing speed (most severe interaction); use
    /// max-ttc if what you want is the safest scenario
    MaxSeverity,
    /// Maximize the smallest same-lane time-to-collision (safest scenario by TTC, which is
    /// not the same as the largest gap)
    MaxTtc,
    /// Minimize the post-encroachment time of the pairs whose paths cross or merge (needs
    /// such a pair, for example on a `t_junction` road)
    MinPet,
}

#[derive(Parser)]
#[command(name = "scenario-weaver")]
#[command(about = "Generate driving scenarios using LTL + Z3", long_about = None)]
#[command(version)]
struct Cli {
    /// Input YAML specification file
    #[arg(short, long, value_name = "FILE")]
    input: PathBuf,

    /// Output directory for generated scenarios
    #[cfg_attr(
        feature = "test-support",
        arg(
            short,
            long,
            value_name = "DIR",
            required_unless_present = "pin_check",
            conflicts_with = "pin_check"
        )
    )]
    #[cfg_attr(
        not(feature = "test-support"),
        arg(short, long, value_name = "DIR", required = true)
    )]
    output: Option<PathBuf>,

    /// Number of scenarios to generate (overrides YAML file)
    #[arg(short, long)]
    num: Option<usize>,

    /// Enable verbose logging
    #[arg(short, long)]
    verbose: bool,

    /// Override constraint modes to violate all safety constraints
    #[arg(long)]
    adversarial: bool,

    /// Optimization target: find optimal scenarios instead of any satisfying solution
    #[arg(long, value_enum)]
    optimize: Option<OptimizeTarget>,

    /// Seed for multi-scenario diversity. It needs more than one scenario: with one
    /// scenario the command stops with an error.
    ///
    /// Drives the Latin-hypercube strata that spread a batch across the spec's declared
    /// ranges. The same seed gives the same scenarios. The `scenario_id` comes from
    /// the content of a scenario, so it is equal too. The files also hold a date. With the
    /// environment variable `SOURCE_DATE_EPOCH` set, two runs give equal files.
    /// A different seed gives a different, equally valid batch. Defaults to a fixed
    /// constant.
    #[arg(long)]
    seed: Option<u64>,

    /// Time limit of each Z3 check, in seconds (for example `60` or `0.5`). A check that
    /// reaches the limit gives the error "Z3 solver returned UNKNOWN". A batch that has one
    /// or more scenarios when the limit is reached keeps them. Default: no limit.
    #[cfg_attr(
        feature = "test-support",
        arg(long, value_name = "SECONDS", value_parser = parse_timeout, conflicts_with = "pin_check")
    )]
    #[cfg_attr(
        not(feature = "test-support"),
        arg(long, value_name = "SECONDS", value_parser = parse_timeout)
    )]
    timeout: Option<std::time::Duration>,

    /// Check that the encoder of the input spec accepts the trajectories of a scenario JSON
    /// file. Prints `SAT` or `UNSAT` on stdout and exits with 0 for SAT, 3 for UNSAT and 1
    /// for an error. Writes no files.
    ///
    /// The check pins the world position and velocity of each actor at each step (box
    /// 1e-6). It includes the LTL, the safety set and the scenario constraints. It does not
    /// include the diversity constraints of a multi-scenario run or the optimizer
    /// objective: pin each `scenario_<n>.json` alone against the spec. `--adversarial`
    /// applies. `-n`, `--optimize` and `--seed` do not.
    #[cfg(feature = "test-support")]
    #[arg(long, value_name = "SCENARIO_JSON", hide = true)]
    pin_check: Option<PathBuf>,
}

/// Parse the value of `--timeout`: a finite number of seconds above 0.
fn parse_timeout(text: &str) -> std::result::Result<std::time::Duration, String> {
    let seconds: f64 = text
        .parse()
        .map_err(|_| format!("`{text}` is not a number of seconds"))?;
    if !seconds.is_finite() || seconds <= 0.0 {
        return Err(format!("`{text}` is not above 0 seconds"));
    }
    std::time::Duration::try_from_secs_f64(seconds).map_err(|e| format!("`{text}`: {e}"))
}

/// The exit code of `--pin-check` for UNSAT. An error exits with 1.
#[cfg(feature = "test-support")]
const PIN_CHECK_UNSAT_EXIT: i32 = 3;

fn main() -> Result<()> {
    let cli = Cli::parse();

    // Setup logging
    let log_level = if cli.verbose {
        Level::DEBUG
    } else {
        Level::INFO
    };

    let logger = tracing_subscriber::fmt()
        .with_max_level(log_level)
        .with_target(false);
    // The verdict of `--pin-check` is the only line on stdout.
    #[cfg(feature = "test-support")]
    if cli.pin_check.is_some() {
        logger.with_writer(std::io::stderr).init();
    } else {
        logger.init();
    }
    #[cfg(not(feature = "test-support"))]
    logger.init();

    tracing::info!("ScenarioWeaver");
    tracing::info!("Loading specification from: {:?}", cli.input);

    // Parse specification, resolving `imports:` relative to the input file's
    // own directory (parse_yaml_file, not the import-blind parse_yaml + read_to_string
    // that used to live here).
    let mut spec = scenario_weaver::dsl::parser::parse_yaml_file(&cli.input)
        .with_context(|| format!("Failed to load specification from {}", cli.input.display()))?;

    // Apply CLI override for adversarial mode
    if cli.adversarial {
        use scenario_weaver::dsl::types::{ConstraintModes, ConstraintShorthand};
        tracing::warn!("CLI override: Setting all constraints to VIOLATE mode");
        spec.constraint_modes = ConstraintModes::Shorthand(ConstraintShorthand::ViolateAll);
    }

    #[cfg(feature = "test-support")]
    if let Some(json_path) = &cli.pin_check {
        let json = std::fs::read_to_string(json_path)
            .with_context(|| format!("Failed to read {}", json_path.display()))?;
        let scenario: scenario_weaver::scenario::model::Scenario = serde_json::from_str(&json)
            .with_context(|| format!("Failed to parse {}", json_path.display()))?;
        let sat = scenario_weaver::pin_check(spec, &scenario)
            .with_context(|| format!("Failed to pin {}", json_path.display()))?;
        println!("{}", if sat { "SAT" } else { "UNSAT" });
        std::process::exit(if sat { 0 } else { PIN_CHECK_UNSAT_EXIT });
    }
    // clap requires `-o` when `--pin-check` is absent.
    let output = cli.output.context("--output is required")?;

    // Apply CLI override for optimization target
    if let Some(optimize) = &cli.optimize {
        use scenario_weaver::dsl::types::OptimizationTarget;
        let target = match optimize {
            OptimizeTarget::MinTtc => OptimizationTarget::MinimizeTtc,
            OptimizeTarget::MinDistance => OptimizationTarget::MinimizeDistance,
            OptimizeTarget::MaxSeverity => OptimizationTarget::MaximizeSeverity,
            OptimizeTarget::MaxTtc => OptimizationTarget::MaximizeTtc,
            OptimizeTarget::MinPet => OptimizationTarget::MinimizePet,
        };
        tracing::info!("CLI override: Optimization target set to {:?}", target);
        spec.optimization_target = target;
        // The CLI target is for all pairs, so it replaces a YAML `optimize:` key.
        spec.optimize = None;
    }

    let num_scenarios = cli.num.unwrap_or(spec.num_scenarios);
    if cli.seed.is_some() && num_scenarios == 1 {
        anyhow::bail!(
            "--seed has no effect for one scenario: it sets the spread of a batch. \
             Use -n 2 or more, or remove --seed"
        );
    }
    // The options of the generate call: the seed of a batch and the time limit of each Z3
    // check.
    let mut options = scenario_weaver::GenerateOptions::default().with_timeout(cli.timeout);
    if let Some(seed) = cli.seed {
        options = options.with_seed(seed);
    }
    // The YAML key `optimization_target` is not set by the user when `--optimize` is.
    // A spec error that names the key names the flag instead.
    let optimize_flag = cli.optimize.as_ref().and_then(|target| {
        use clap::ValueEnum;
        target
            .to_possible_value()
            .map(|value| format!("--optimize {}", value.get_name()))
    });
    let name_flag = |error: scenario_weaver::error::ScenarioGenError| match (&optimize_flag, error)
    {
        (Some(flag), scenario_weaver::error::ScenarioGenError::InvalidSpec(message)) => {
            scenario_weaver::error::ScenarioGenError::InvalidSpec(
                message.replace("optimization_target", flag),
            )
        }
        (_, error) => error,
    };
    // The XODR export reads `rules:` and `max_velocity`. `spec` moves into the
    // generator below.
    let export_spec = spec.clone();

    tracing::info!("Generating {} scenario(s)...", num_scenarios);

    // Generate scenarios - use _from_spec variants to avoid YAML round-trip
    let scenarios = if num_scenarios == 1 {
        vec![
            scenario_weaver::generate_single_scenario_from_spec(spec, &options)
                .map_err(name_flag)?,
        ]
    } else {
        let output_dir = output.clone();
        let callback_spec = export_spec.clone();
        let callback = |i: usize,
                        scenario: &scenario_weaver::scenario::model::Scenario|
         -> scenario_weaver::error::Result<()> {
            write_scenario(scenario, &callback_spec, &output_dir, i, num_scenarios)
                .map_err(|e| scenario_weaver::error::ScenarioGenError::OutputWrite(e.to_string()))
        };
        // Cloned rather than moved: `spec` is needed again below (the
        // diversity report is computed against the declared position/speed
        // ranges), and the generator only needs a `&ScenarioSpec` internally
        // despite taking one by value here.
        let diversity_spec = spec.clone();
        tracing::info!("Diversity seed: {}", options.seed);
        let scenarios = scenario_weaver::generate_multiple_scenarios_from_spec(
            spec,
            num_scenarios,
            &options,
            Some(callback),
        )
        .map_err(name_flag)?;

        // A batch of one scenario has no pairwise distance to report; see
        // `DiversityReport`'s own `Display` for why that prints "n/a" rather than a
        // misleading 0.0. Reported here, not in `solver::multi_solve`,
        // since it needs the CLI-level `spec` this binary already holds.
        let diversity = scenario_weaver::scenario::scenario_diversity(&diversity_spec, &scenarios);
        tracing::info!("{diversity}");

        scenarios
    };

    if scenarios.len() < num_scenarios {
        // The count is short when no scenario with a different start state fits, or when a
        // Z3 check reached the limit of `--timeout` (the library logs the second case).
        let reason = if cli.timeout.is_some() {
            "no more scenarios with a different start state, or the Z3 time limit was reached."
        } else {
            "no more scenarios with a different start state."
        };
        tracing::warn!(
            "Generated {} of {} scenarios: {}",
            scenarios.len(),
            num_scenarios,
            reason
        );
    }
    tracing::info!("Successfully generated {} scenario(s)", scenarios.len());

    // Write output for single scenario (multiple scenarios written via callback)
    if num_scenarios == 1 {
        write_scenarios(&scenarios, &export_spec, &output)?;
    } else {
        // For multiple scenarios, print summary since files already written via callback
        tracing::info!(
            "Wrote {} scenario(s) ({}) to directory: {:?}",
            scenarios.len(),
            WRITTEN_FORMATS,
            output
        );
    }

    if scenarios.len() == 1 {
        print_scenario_summary(&scenarios[0]);
    } else {
        for (i, scenario) in scenarios.iter().enumerate() {
            println!("\n--- Scenario {} ---", i);
            print_scenario_summary(scenario);
        }
    }

    tracing::info!("Done!");
    Ok(())
}

/// Write a single scenario to a directory
fn write_scenario(
    scenario: &scenario_weaver::scenario::model::Scenario,
    spec: &scenario_weaver::dsl::types::ScenarioSpec,
    output_dir: &PathBuf,
    index: usize,
    total_scenarios: usize,
) -> Result<()> {
    std::fs::create_dir_all(output_dir)?;

    // For single scenario, use "scenario" as base name.
    // For multiple scenarios, use "scenario_0", "scenario_1", etc.
    let base = if total_scenarios == 1 {
        "scenario".to_string()
    } else {
        format!("scenario_{}", index)
    };

    let json_path = output_dir.join(format!("{}.json", base));
    let json = serde_json::to_string_pretty(scenario)?;
    std::fs::write(&json_path, json)?;
    tracing::debug!("Wrote JSON to: {:?}", json_path);

    // Write XODR first so the filename is ready for the XOSC reference
    let xodr_filename = format!("{}.xodr", base);
    let xodr_path = output_dir.join(&xodr_filename);
    let xodr_xml = scenario_weaver::export_scenario_to_xodr(scenario, spec)?;
    std::fs::write(&xodr_path, xodr_xml)?;
    tracing::debug!("Wrote XODR to: {:?}", xodr_path);

    let xosc_path = output_dir.join(format!("{}.xosc", base));
    let xosc_xml =
        scenario_weaver::export_scenario_to_xosc_with_road_file(scenario, &xodr_filename)?;
    std::fs::write(&xosc_path, xosc_xml)?;
    tracing::debug!("Wrote XOSC to: {:?}", xosc_path);

    let svg_path = output_dir.join(format!("{}.svg", base));
    let svg = scenario_weaver::export_scenario_to_svg(scenario)?;
    std::fs::write(&svg_path, svg)?;
    tracing::debug!("Wrote SVG to: {:?}", svg_path);

    let gif_path = output_dir.join(format!("{}.gif", base));
    let gif_bytes = scenario_weaver::export_scenario_to_gif(scenario)?;
    std::fs::write(&gif_path, gif_bytes)?;
    tracing::debug!("Wrote GIF to: {:?}", gif_path);

    let openlabel_path = output_dir.join(format!("{}.ol.json", base));
    let openlabel = scenario_weaver::export_scenario_to_openlabel(scenario)?;
    std::fs::write(&openlabel_path, openlabel)?;
    tracing::debug!("Wrote OpenLabel to: {:?}", openlabel_path);

    Ok(())
}

/// The formats that `write_scenario` writes for each scenario.
const WRITTEN_FORMATS: &str = "JSON+XOSC+XODR+SVG+GIF+OL";

/// Write scenarios to a directory (handles both single and multiple scenarios)
fn write_scenarios(
    scenarios: &[scenario_weaver::scenario::model::Scenario],
    spec: &scenario_weaver::dsl::types::ScenarioSpec,
    output_dir: &PathBuf,
) -> Result<()> {
    for (i, scenario) in scenarios.iter().enumerate() {
        write_scenario(scenario, spec, output_dir, i, scenarios.len())?;
    }

    tracing::info!(
        "Wrote {} scenario(s) ({}) to directory: {:?}",
        scenarios.len(),
        WRITTEN_FORMATS,
        output_dir
    );

    Ok(())
}

/// Print a summary of the scenario
fn print_scenario_summary(scenario: &scenario_weaver::scenario::model::Scenario) {
    println!("Scenario ID: {}", scenario.scenario_id);
    println!("Type: {}", scenario.scenario_type);
    println!("Duration: {:.1}s", scenario.duration);
    println!(
        "Time steps: {}",
        scenario.actors.first().map_or(0, |a| a.states.len())
    );

    // Print actor initial conditions
    let straight = scenario.road.as_straight().is_some();
    for actor in &scenario.actors {
        let Some(initial) = actor.states.first() else {
            continue;
        };
        match initial.frenet.as_ref().filter(|_| !straight) {
            // A junction has no lane index and no straight-road position: name the path and
            // the distance along it.
            Some(frame) => println!(
                "  {} [{}]: path={}, s={:.2}, speed={:.2}",
                actor.id, actor.role, frame.path, frame.s, frame.s_dot
            ),
            None => println!(
                "  {} [{}]: lane={}, pos=({:.2}, {:.2}), vel=({:.2}, {:.2})",
                actor.id,
                actor.role,
                initial.lane(),
                initial.position().x,
                initial.position().y,
                initial.velocity().vx,
                initial.velocity().vy
            ),
        }
    }

    // Print validation metrics
    println!("\nValidation Metrics:");
    println!(
        "  Min TTC: {}",
        scenario_weaver::scenario::model::format_optional_metric(scenario.validation.min_ttc, "s")
    );
    println!(
        "  Min Distance: {}",
        scenario_weaver::scenario::model::format_optional_metric(
            scenario.validation.min_distance,
            "m"
        )
    );
    for pair in &scenario.validation.pet {
        let first = pair.first.as_deref().unwrap_or("none");
        let pet = match (pair.steps, pair.seconds) {
            (Some(steps), Some(seconds)) => format!("{steps} steps ({seconds:.2}s)"),
            _ => "not evaluated".to_string(),
        };
        println!(
            "  PET {} / {}: first={}, {}",
            pair.actors[0], pair.actors[1], first, pet
        );
    }
    println!(
        "  All Constraints Satisfied: {}",
        scenario.validation.all_constraints_satisfied
    );

    if !scenario.validation.safety_violations.is_empty() {
        println!("\n  Safety Violations:");
        for violation in &scenario.validation.safety_violations {
            println!("    - {}", violation);
        }
    }
}
