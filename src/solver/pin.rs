//! The pin check: does the encoder of a spec accept a given trajectory?
//!
//! A cross-check proves that a change of the form of constraints is not a change of meaning.
//! The encoder of one commit gets the trajectories of a scenario that another commit
//! generated, and Z3 checks SAT. A change of form passes in both directions. A change of
//! meaning fails in one direction or in both.
//!
//! The JSON of a scenario holds world values. Each encoder maps them into its own path frame
//! here, so a change of the path frame (for example a backward actor on its own path) does
//! not change the check.

use z3::ast::Real;
use z3::SatResult;

use crate::dsl::types::{ActorRole, ScenarioSpec};
use crate::error::{Result, ScenarioGenError};
use crate::road::Path;
use crate::scenario::model::Scenario;
use crate::solver::backend::Z3Backend;
use crate::solver::encoder::EncoderAccessor;
use crate::solver::encoder_utils::real_from_f64;
use crate::solver::multi_solve::encode_standard_pipeline;
use crate::solver::{GenericEncoder, Z3Encoder};

/// The half width of the box about each pinned value. The JSON holds the `f64` of a Z3
/// rational, thus an equality would reject the exact solution. Equal to
/// `tests/common/invariants.rs::TOL`.
const PIN_BOX: f64 = 1e-6;

/// A point closer than this to the end of a segment is on that segment.
const SEGMENT_TOL: f64 = 1e-9;

/// Build the encoder of `spec` as a single SAT solve does, pin each actor of `spec` to its
/// trajectory in `scenario` at each step, and check.
///
/// The pin includes the LTL, the safety set and the constraints of the scenario type. It
/// does not include the diversity constraints of a multi-solve (strata and blocking
/// clauses) or an optimizer objective. Thus the check sets `num_scenarios` to 1 and
/// ignores `optimization_target`.
///
/// # Errors
/// - Each error of the LTL generation (an invalid spec).
/// - [`ScenarioGenError::ActorNotFound`] if `scenario` has no trajectory for an actor of
///   `spec`.
/// - [`ScenarioGenError::InvalidSpec`] if a trajectory has a step count other than the
///   horizon of `spec` plus one.
pub(crate) fn pin_check(mut spec: ScenarioSpec, scenario: &Scenario) -> Result<SatResult> {
    // One scenario, thus no diversity plan.
    spec.num_scenarios = 1;
    let scenario_model = spec.scenario_type.get_model();
    let ltl_formula = crate::ltl::generator::LTLGenerator::generate(&spec)?;
    let cfg = z3::Config::new();
    z3::with_z3_config(&cfg, || {
        let mut encoder = Z3Encoder::new(spec);
        encode_standard_pipeline(&mut encoder, &ltl_formula, &*scenario_model)?;
        pin_trajectories(&mut encoder, scenario)?;
        Ok(encoder.check())
    })
}

/// Assert `|v − v*| ≤ PIN_BOX` for `s`, `d`, `s_dot` and `d_dot` of each actor at each step.
/// `v*` is the world state of the trajectory, mapped into the path frame of the actor.
fn pin_trajectories<B: Z3Backend + 'static>(
    encoder: &mut GenericEncoder<B>,
    scenario: &Scenario,
) -> Result<()> {
    let mut boxes = Vec::new();
    for actor in &encoder.spec.actors {
        let id = actor.id.as_str();
        let trajectory = scenario
            .actors
            .iter()
            .find(|a| a.id == id)
            .ok_or_else(|| ScenarioGenError::ActorNotFound(id.to_string()))?;
        if trajectory.states.len() != encoder.horizon + 1 {
            return Err(ScenarioGenError::InvalidSpec(format!(
                "actor '{id}' has {} states, the spec has {} steps",
                trajectory.states.len(),
                encoder.horizon + 1
            )));
        }
        let path = encoder
            .road_graph()
            .path(encoder.actor_path(id))
            .ok_or_else(|| {
                ScenarioGenError::ExtractionFailed(format!("actor '{id}' has no path"))
            })?;
        for (t, state) in trajectory.states.iter().enumerate() {
            let (p, v) = (state.position(), state.velocity());
            // The extraction writes the variables of a pedestrian as its world state
            // (`extract_pedestrian_trajectory`). Each other actor goes through its path.
            let pinned = if actor.role == ActorRole::Pedestrian {
                [p.x, p.y, v.vx, v.vy]
            } else {
                world_to_path(path, p.x, p.y, v.vx, v.vy)
            };
            let vars = [
                encoder.get_s(id, t),
                encoder.get_d(id, t),
                encoder.get_s_dot(id, t),
                encoder.get_d_dot(id, t),
            ];
            for (var, value) in vars.into_iter().zip(pinned) {
                boxes.push(pin_box(var, value));
            }
        }
    }
    for constraint in &boxes {
        encoder.assert_constraint(constraint);
    }
    Ok(())
}

/// `value − PIN_BOX ≤ var ≤ value + PIN_BOX`.
fn pin_box(var: &Real, value: f64) -> z3::ast::Bool {
    let lo = real_from_f64(value - PIN_BOX);
    let hi = real_from_f64(value + PIN_BOX);
    z3::ast::Bool::and(&[&var.ge(&lo), &var.le(&hi)])
}

/// The inverse of [`path_to_world`](crate::solver::coordinate_encoder::path_to_world) for
/// position and velocity: `[s, d, s_dot, d_dot]` of the world state on `path`.
///
/// The segment is the first one that holds the point (as `Path::segment_at` does at the
/// end of a segment), or the last one. With the heading `h` and the curvature `κ` of the
/// segment at the point, and `q = 1 - κ·d`: `s_dot = (v · t) / q` and `d_dot = v · n`, with
/// `t = (cos h, sin h)` and `n = (-sin h, cos h)`. On the straight road (`h = 0`, `κ = 0`)
/// the map is the identity.
fn world_to_path(path: &Path, x: f64, y: f64, vx: f64, vy: f64) -> [f64; 4] {
    let mut start = 0.0;
    let last = path.reference.len() - 1;
    for (i, seg) in path.reference.iter().enumerate() {
        let (local, d) = seg.local((x, y));
        if local <= seg.length + SEGMENT_TOL || i == last {
            let (sin, cos) = seg.point_at(local).heading.sin_cos();
            let q = 1.0 - seg.curvature * d;
            let s_dot = (vx * cos + vy * sin) / q;
            let d_dot = -vx * sin + vy * cos;
            return [start + local, d, s_dot, d_dot];
        }
        start += seg.length;
    }
    unreachable!("a compiled path has at least one segment")
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::test_support::cut_in_from_right_spec;

    /// The pin check accepts the solution of a spec, and rejects it when one position moves
    /// by 1 m. A pin with no box (or a box that does not hold the pinned value) gives SAT in
    /// the second case: then the check passes each change of an encoder in silence.
    #[test]
    fn pin_check_accepts_the_solution_and_rejects_a_moved_position() {
        let spec = cut_in_from_right_spec();
        let scenario = crate::generate_single_scenario_from_spec(
            spec.clone(),
            &crate::GenerateOptions::default(),
        )
        .expect("the cut-in spec solves");
        assert_eq!(
            pin_check(spec.clone(), &scenario).expect("the pin encodes"),
            SatResult::Sat,
            "the encoder must accept its own solution"
        );

        let mut moved = scenario;
        let npc = moved
            .actors
            .iter_mut()
            .find(|a| a.id == "npc")
            .expect("the cut-in has an npc");
        let mid = npc.states.len() / 2;
        npc.states[mid].cartesian.position.x += 1.0;
        assert_eq!(
            pin_check(spec, &moved).expect("the pin encodes"),
            SatResult::Unsat,
            "a position moved by 1 m breaks the kinematics of the pinned trajectory"
        );
    }

    /// On a curve, the inverse map gives back the path state that `path_to_world` mapped.
    #[test]
    fn world_to_path_inverts_path_to_world_on_the_left_turn() {
        use crate::road::{compile, RoadNetwork};
        use crate::solver::coordinate_encoder::path_to_world;
        let graph = compile(&RoadNetwork::t_junction(3.5, 2.0, 50.0)).expect("the T compiles");
        let path = graph.path("left_turn").expect("left-turn path");
        // On the stem line, on the arc (with an offset), and on the north line.
        for state in [
            [20.0, 0.3, 8.0, -0.4],
            [57.0, -0.6, 7.0, 0.8],
            [70.0, 0.2, 9.0, 0.1],
        ] {
            let [s, d, s_dot, d_dot] = state;
            let (p, v, _) = path_to_world(path, s, d, s_dot, d_dot, 0.0, 0.0);
            let back = world_to_path(path, p.x, p.y, v.vx, v.vy);
            for (got, want) in back.into_iter().zip(state) {
                assert!(
                    (got - want).abs() <= 1e-9,
                    "{state:?} maps back to {back:?}"
                );
            }
        }
    }
}
