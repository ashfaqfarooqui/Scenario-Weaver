//! Z3 backend abstraction
//!
//! This module provides a trait abstraction over Z3's `Solver` and `Optimize` types,
//! allowing the encoder to work with either backend without code duplication.

use z3::ast::{Bool, Real};
use z3::{Model, Optimize, SatResult, Solver};

/// Trait abstracting common Z3 solver/optimizer operations
///
/// Both `Solver` and `Optimize` implement this interface, allowing
/// the encoder to be generic over the backend.
pub trait Z3Backend {
    /// Assert a constraint (takes reference to match z3 API)
    fn assert(&self, constraint: &Bool);

    /// Check satisfiability
    fn check(&self) -> SatResult;

    /// Get the model (satisfying assignment) if SAT
    fn get_model(&self) -> Option<Model>;
}

/// Backend using Z3's standard Solver (SAT checking only)
pub struct SolverBackend {
    solver: Solver,
}

impl SolverBackend {
    /// Create a new solver backend
    pub fn new() -> Self {
        Self {
            solver: Solver::new(),
        }
    }
}

impl Default for SolverBackend {
    fn default() -> Self {
        Self::new()
    }
}

impl Z3Backend for SolverBackend {
    fn assert(&self, constraint: &Bool) {
        self.solver.assert(constraint);
    }

    fn check(&self) -> SatResult {
        self.solver.check()
    }

    fn get_model(&self) -> Option<Model> {
        self.solver.get_model()
    }
}

/// Optimization target for the optimizer backend.
///
/// The backend-side twin of [`crate::dsl::types::OptimizationTarget`], mapped by
/// `crate::dsl_target_to_backend_target`. The objective each one encodes lives in
/// `src/solver/objectives.rs`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum OptimizationTarget {
    /// Minimize the smallest same-lane time-to-collision, over the `rules.ttc_levels` ladder
    /// (LRA). Finds the worst near-miss the constraints allow.
    MinimizeTtc,
    /// Minimize distance: find the closest same-lane approach (pure geometry)
    MinimizeDistance,
    /// **Maximize** severity: find the highest same-lane closing speed (pure dynamics).
    MaximizeSeverity,
    /// Maximize the smallest same-lane time-to-collision, over the `rules.ttc_levels` ladder.
    /// Finds the safest scenario **by TTC**, which is not the same as the largest gap.
    MaximizeTtc,
    /// Minimize the post-encroachment time (PET) of a pair whose paths cross, in whole steps
    /// of `time_step`.
    MinimizePet,
}

/// Backend using Z3's Optimize (supports optimization objectives)
pub struct OptimizerBackend {
    optimizer: Optimize,
    /// Optimization target
    target: OptimizationTarget,
    /// The objective variable being optimized
    objective_var: Option<Real>,
    /// Optimal value found (after solving)
    optimal_value: Option<f64>,
}

impl OptimizerBackend {
    /// Create a new optimizer backend with the given target
    pub fn new(target: OptimizationTarget) -> Self {
        Self {
            optimizer: Optimize::new(),
            target,
            objective_var: None,
            optimal_value: None,
        }
    }

    /// Get the optimization target
    pub fn target(&self) -> OptimizationTarget {
        self.target
    }

    /// Set the objective variable to minimize
    pub fn minimize(&mut self, objective: &Real) {
        self.optimizer.minimize(objective);
    }

    /// Set the objective variable to maximize
    pub fn maximize(&mut self, objective: &Real) {
        self.optimizer.maximize(objective);
    }

    /// Store the objective variable for later extraction
    pub fn set_objective_var(&mut self, var: Real) {
        self.objective_var = Some(var);
    }

    /// Get the optimal value after solving
    pub fn get_optimal_value(&self) -> Option<f64> {
        self.optimal_value
    }

    /// Extract optimal value from model
    pub fn extract_optimal_value(&mut self, model: &Model) {
        if let Some(ref obj_var) = self.objective_var {
            self.optimal_value = match crate::solver::encoder_utils::extract_real(model, obj_var) {
                Ok(value) => Some(value),
                Err(err) => {
                    tracing::warn!("Failed to read Z3 optimal value: {}", err);
                    None
                }
            };
        }
    }
}

impl Z3Backend for OptimizerBackend {
    fn assert(&self, constraint: &Bool) {
        self.optimizer.assert(constraint);
    }

    fn check(&self) -> SatResult {
        self.optimizer.check(&[])
    }

    fn get_model(&self) -> Option<Model> {
        self.optimizer.get_model()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_solver_backend() {
        let cfg = z3::Config::new();
        z3::with_z3_config(&cfg, || {
            let backend = SolverBackend::new();

            // Simple satisfiable constraint
            let x = Real::new_const("x");
            let five = Real::from_rational(5, 1);
            backend.assert(&x.gt(&five));

            assert_eq!(backend.check(), SatResult::Sat);
            assert!(backend.get_model().is_some());
        });
    }

    #[test]
    fn test_optimizer_backend() {
        let cfg = z3::Config::new();
        z3::with_z3_config(&cfg, || {
            let mut backend = OptimizerBackend::new(OptimizationTarget::MinimizeTtc);

            // x >= 5, x <= 10, minimize x
            let x = Real::new_const("x");
            let five = Real::from_rational(5, 1);
            let ten = Real::from_rational(10, 1);

            backend.assert(&x.ge(&five));
            backend.assert(&x.le(&ten));
            backend.minimize(&x);
            backend.set_objective_var(x);

            assert_eq!(backend.check(), SatResult::Sat);

            let model = backend.get_model().unwrap();
            backend.extract_optimal_value(&model);

            // Optimal value should be exactly 5 (or very close due to floating point)
            let opt = backend.get_optimal_value().unwrap();
            assert!((opt - 5.0).abs() < 0.01, "Expected 5.0, got {}", opt);
        });
    }
}
