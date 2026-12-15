//! LTL formula generation from DSL specifications

use crate::dsl::types::ScenarioSpec;
use crate::error::{Result, ScenarioGenError};

/// Generates LTL formulas from a [`ScenarioSpec`] by combining behavioral
/// constraints (from the scenario model) with safety constraints (TTC, distance, etc.).
pub struct LTLGenerator;

impl LTLGenerator {
    /// Generate the complete LTL formula for a scenario.
    ///
    /// Combines the scenario-specific behavioral formula (lane changes, ordering)
    /// with pairwise safety constraints (TTC, distance) according to the
    /// configured [`ConstraintModes`](crate::dsl::types::ConstraintModes).
    ///
    /// **Canonical validation point.** All public generation paths
    /// (`generate_single_scenario_from_spec`, `generate_multiple_scenarios_from_spec`)
    /// funnel through here, so validation runs exactly once per call — on both
    /// the full [`ScenarioSpec`] (`spec.validate()`, the DSL-level checks such
    /// as lane bounds, horizon, and time-step limits) and the scenario-type
    /// model (`model.validate()`, e.g. actor count and manoeuvre presence).
    /// A spec parsed via `dsl::parser::parse_yaml`/`parse_yaml_file` was
    /// already validated once there, so this re-validates it; that is
    /// deliberate — a spec mutated after parsing (as `generate_single_scenario_from_spec`
    /// callers and many tests do, e.g. overriding `spec.duration`) must not
    /// bypass these checks, and re-running cheap arithmetic/string checks on
    /// an already-valid spec costs nothing on the hot path.
    /// Callers must not call `model.validate()` themselves before invoking this.
    pub fn generate(spec: &ScenarioSpec) -> Result<crate::ltl::formula::LTLFormula> {
        spec.validate().map_err(ScenarioGenError::InvalidSpec)?;

        let model = spec.scenario_type.get_model();
        model.validate(spec)?;

        let behavior = model.generate_ltl(spec)?;

        // generate_safety() uses the trait default (pairwise TTC + distance) unless the
        // scenario type overrides it.
        let safety = model.generate_safety(spec)?;

        let formula = behavior.and(safety);
        crate::ltl::pairs::check_pair_relations(
            &formula,
            &crate::road::lane_graph(spec)?,
            &crate::solver::encoder::actor_paths(spec),
        )
        .map_err(ScenarioGenError::InvalidSpec)?;
        Ok(formula)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dsl::types::{ConstraintMode, ConstraintModes};
    use crate::ltl::formula::LTLFormula;
    use crate::test_support::{
        cut_in_from_left_spec, cut_in_from_right_spec, pass_spec, pass_with_oncoming_spec,
        pedestrian_crossing_spec,
    };

    #[test]
    fn test_generate_cut_in_from_right() {
        let spec = cut_in_from_right_spec();
        let formula = LTLGenerator::generate(&spec).unwrap();

        println!("Generated LTL formula:");
        println!("{}", formula);

        // Should be a conjunction (AND)
        assert!(matches!(formula, LTLFormula::And(_, _)));
    }

    #[test]
    fn test_cut_in_from_right_formula_structure() {
        let spec = cut_in_from_right_spec();
        let formula = LTLGenerator::generate(&spec).unwrap();

        let formula_str = format!("{}", formula);
        assert!(formula_str.contains("InLane"));
        assert!(formula_str.contains("Ahead"));
        assert!(formula_str.contains("G(")); // Safety constraints
    }

    #[test]
    fn test_generate_cut_in_from_left() {
        let spec = cut_in_from_left_spec();
        let formula = LTLGenerator::generate(&spec).unwrap();

        let formula_str = format!("{}", formula);
        assert!(formula_str.contains("InLane"));
        assert!(matches!(formula, LTLFormula::And(_, _)));
    }

    #[test]
    fn test_generate_pass() {
        let spec = pass_spec();
        let formula = LTLGenerator::generate(&spec).unwrap();

        assert!(matches!(formula, LTLFormula::And(_, _)));
        let formula_str = format!("{}", formula);
        assert!(formula_str.contains("InLane"));
    }

    #[test]
    fn test_generate_pass_with_oncoming() {
        let spec = pass_with_oncoming_spec();
        let formula = LTLGenerator::generate(&spec).unwrap();

        let formula_str = format!("{}", formula);
        // The safety constraints of all pairs, the oncoming traffic too
        assert!(formula_str.contains("G("));
    }

    #[test]
    fn test_generate_pedestrian_crossing() {
        let spec = pedestrian_crossing_spec();
        let formula = LTLGenerator::generate(&spec).unwrap();

        let formula_str = format!("{}", formula);
        assert!(formula_str.contains("PedestrianTTC"));
    }

    #[test]
    fn test_generate_validation_failure() {
        let mut spec = cut_in_from_right_spec();
        // Remove lane changes from NPC — EnterLead requires at least one
        spec.actors[1].lane_changes = vec![];

        let result = LTLGenerator::generate(&spec);
        assert!(result.is_err());
        let err_str = format!("{}", result.unwrap_err());
        assert!(err_str.contains("lane_change"));
    }

    #[test]
    fn test_generate_with_constraint_mode_ignore() {
        let mut spec = cut_in_from_right_spec();
        spec.constraint_modes = ConstraintModes::Detailed {
            min_ttc: ConstraintMode::Ignore,
            min_distance: ConstraintMode::Ignore,
            max_velocity: ConstraintMode::Ignore,
            min_velocity: ConstraintMode::Ignore,
            min_lateral_distance: ConstraintMode::Ignore,
            max_relative_velocity: ConstraintMode::Ignore,
            zone_order: ConstraintMode::Enforce,
            pet: ConstraintMode::Enforce,
        };

        let formula = LTLGenerator::generate(&spec).unwrap();
        let formula_str = format!("{}", formula);
        // With all constraints ignored, no TTC or distance references
        assert!(!formula_str.contains("TTC"));
        assert!(!formula_str.contains("DistanceGT"));
    }

    #[test]
    fn test_generate_with_constraint_mode_violate() {
        let mut spec = cut_in_from_right_spec();
        spec.constraint_modes = ConstraintModes::Detailed {
            min_ttc: ConstraintMode::Enforce,
            min_distance: ConstraintMode::Violate,
            max_velocity: ConstraintMode::Enforce,
            min_velocity: ConstraintMode::Ignore,
            min_lateral_distance: ConstraintMode::Ignore,
            max_relative_velocity: ConstraintMode::Ignore,
            zone_order: ConstraintMode::Enforce,
            pet: ConstraintMode::Enforce,
        };

        let formula = LTLGenerator::generate(&spec).unwrap();
        let formula_str = format!("{}", formula);
        // Violate mode negates the constraint: F(NOT DistanceGT(...))
        assert!(formula_str.contains("DistanceGT"));
        assert!(formula_str.contains("\u{00ac}")); // ¬ negation
    }
}
