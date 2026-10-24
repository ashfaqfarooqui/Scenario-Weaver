//! Trait definition for coordinate system encoders
//!
//! This module defines the `CoordinateEncoder` trait that abstracts over
//! different coordinate systems (Cartesian, Bicycle, etc.).

use z3::ast::{Int, Real};
use z3::Model;

use crate::dsl::types::ScenarioSpec;
use crate::error::{Result, ScenarioGenError};
use crate::road::{LaneGraph, Path};
use crate::scenario::model::{Acceleration, Position, Velocity};
use crate::scenario::ActorTrajectory;
use crate::solver::backend::Z3Backend;
use crate::solver::encoder::actor_paths;

/// Trait for coordinate-system-specific encoding logic
///
/// Each coordinate system (Cartesian, Bicycle) implements this trait
/// to provide its own variable creation, kinematics, and constraint encoding.
///
/// # Method usage notes (verified against a fresh grep for call sites)
///
/// `encode_velocity_constraints()` and `encode_acceleration_constraints()` are
/// both called unconditionally from every entry point that builds a
/// `GenericEncoder` — `src/lib.rs` (the main generation path),
/// `src/solver/multi_solve.rs`, and `src/solver/objectives.rs` (the optimizer
/// paths) — precisely *because* `GenericEncoder` is coordinate-system-generic
/// and none of those callers know or care which concrete encoder they hold.
/// That is what the trait is for, and it is why leaving one implementor a
/// no-op is not itself a defect: a doc comment that calls the same methods
/// "not currently called" would hide that `BicycleEncoder`'s implementation
/// is load-bearing.
///
/// - `encode_velocity_constraints()`: a no-op for `CartesianEncoder` — the
///   direction-sign half of velocity is asserted by
///   `encode_lane_velocity_constraints()` instead, and the `max_velocity`
///   ceiling (when the spec declares one) is enforced coordinate-system-
///   agnostically as a `VelocityLT` proposition
///   (`src/scenarios/mod.rs` lowers `spec.max_velocity`, `src/ltl/encode.rs`
///   encodes it against `get_s_dot`, which both encoders
///   implement). For `BicycleEncoder` this method asserts that same
///   `max_velocity` ceiling directly on `speed_v` — redundant with the
///   proposition when one fires, but this is the encoder's only unconditional
///   enforcement of it, since not every spec reaches a `VelocityLT` atom.
///
/// - `encode_acceleration_constraints()`: a no-op for `CartesianEncoder`,
///   which asserts the acceleration band inline in `encode_kinematics()`
///   instead. For `BicycleEncoder` this method is where that band is
///   asserted; `encode_kinematics()` does not do it there.
///
/// - `encode_lateral_velocity_bounds()`: real in both implementors.
///   `CartesianEncoder` applies a flat `|vy| <= 2.0` m/s cap.
///   `BicycleEncoder` additionally derives a tighter bound from the heading
///   coupling (`vy = v̄*θ`, `|θ| <= atan(LATERAL_VELOCITY_RATIO)`, from `encoders::LATERAL_VELOCITY_RATIO`) before applying the same
///   2.0 m/s absolute cap — it is not a no-op: steering constraints alone
///   do not relate `θ`/`δ` to `vy`.
pub trait CoordinateEncoder<B: Z3Backend> {
    // === Core Encoding ===

    /// Create Z3 variables for all actors across the time horizon
    fn create_variables(&mut self, horizon: usize, spec: &ScenarioSpec);

    /// Encode kinematic equations (velocity/acceleration integration)
    fn encode_kinematics(&mut self, dt: f64);

    /// Encode initial conditions from scenario specification
    fn encode_initial_conditions(&mut self);

    /// Encode velocity constraints (min/max bounds)
    ///
    /// Called unconditionally from every generation and optimizer entry
    /// point. See the trait-level doc comment for what each implementor
    /// actually does with it — it is not a no-op for either coordinate
    /// system, only redundant with other enforcement for one of them.
    fn encode_velocity_constraints(&mut self);

    /// Encode acceleration constraints (min/max bounds)
    ///
    /// Called unconditionally from every generation and optimizer entry
    /// point. A no-op for `CartesianEncoder` (asserted inline in
    /// `encode_kinematics()` instead); for `BicycleEncoder` this is where
    /// the acceleration band is asserted. See the trait-level doc comment.
    fn encode_acceleration_constraints(&mut self);

    // === Extraction ===

    /// Extract actor trajectory from Z3 model
    ///
    /// Converts Z3 variable values into an ActorTrajectory object
    fn extract_actor_trajectory(
        &self,
        model: &Model,
        actor_id: &str,
        role: &str,
    ) -> Result<ActorTrajectory>;

    // === Accessors ===

    /// Get the path position `s` (distance along the path reference line) for an actor at a given time
    fn get_s(&self, actor_id: &str, time: usize) -> &Real;

    /// Get the path offset `d` (lateral offset from the path reference line) for an actor at a given time
    fn get_d(&self, actor_id: &str, time: usize) -> &Real;

    /// Get the rate of change `s_dot` of the path position for an actor at a given time
    fn get_s_dot(&self, actor_id: &str, time: usize) -> &Real;

    /// Get lane variable for an actor at a given time
    fn get_lane_var(&self, actor_id: &str, time: usize) -> &Int;

    /// Get the rate of change `d_dot` of the path offset for an actor at a given time
    fn get_d_dot(&self, actor_id: &str, time: usize) -> &Real;

    // === Lane Constraints ===

    /// Encode lane-based velocity direction constraints
    ///
    /// Constrains velocity direction based on actor direction (forward/backward lanes)
    /// Also adds lane bounds and single-lane-jump constraints
    fn encode_lane_velocity_constraints(&mut self);

    /// Encode lateral velocity bounds for realistic lane changes
    ///
    /// Constrains lateral velocity to allow single-timestep lane changes.
    /// Real, and not a no-op, in both implementors — see the trait-level doc
    /// comment.
    fn encode_lateral_velocity_bounds(&mut self);

    // === Backend Access ===

    /// Get reference to the Z3 backend
    fn backend(&self) -> &B;

    /// Get mutable reference to the Z3 backend
    fn backend_mut(&mut self) -> &mut B;
}

/// The path of `actor_id` in `graph`, from [`actor_paths`].
///
/// # Errors
/// `ExtractionFailed` if the actor has no path, or if its path is not in `graph`.
pub(crate) fn actor_path<'g>(
    graph: &'g LaneGraph,
    spec: &ScenarioSpec,
    actor_id: &str,
) -> Result<&'g Path> {
    actor_paths(spec)
        .get(actor_id)
        .and_then(|id| graph.path(id))
        .ok_or_else(|| {
            ScenarioGenError::ExtractionFailed(format!("actor '{actor_id}' has no path"))
        })
}

/// The heading of an actor relative to the path tangent, from its path velocity.
/// `at_rest` is the result when `s_dot` and `d_dot` are both zero (the rule is in the doc of
/// [`FrenetState::heading`](crate::scenario::model::FrenetState::heading)).
pub(crate) fn velocity_heading(s_dot: f64, d_dot: f64, at_rest: f64) -> f64 {
    if s_dot == 0.0 && d_dot == 0.0 {
        at_rest
    } else {
        d_dot.atan2(s_dot)
    }
}

/// The world position, velocity and acceleration of the path state
/// `(s, d, s_dot, d_dot, s_ddot, d_ddot)` on `path`.
///
/// Let `h` and `κ` be the heading and the curvature of the reference line at `s`, with the
/// tangent `t = (cos h, sin h)` and the normal `n = (-sin h, cos h)`. The curvature is
/// constant on a segment, so `dt/ds = κ·n` and `dn/ds = -κ·t`. With `q = 1 - κ·d`:
///
/// - position: `to_world(s, d)`, that is the reference point at `s` plus `d·n`
/// - velocity: `s_dot·q·t + d_dot·n`
/// - acceleration: `(s_ddot·q - 2·κ·s_dot·d_dot)·t + (d_ddot + κ·s_dot²·q)·n`
///
/// On a line with `h = 0` (the straight road) `cos h = 1`, `sin h = 0` and `κ = 0`. Then each
/// output is equal to its input bit for bit (with no `-0.0` input; Z3 gives none): `x = s`,
/// `y = d`, `vx = s_dot`, `vy = d_dot`, `ax = s_ddot`, `ay = d_ddot`. At the end of a segment
/// the map uses that segment, as [`Path::segment_at`] does.
#[cfg_attr(
    not(test),
    expect(dead_code, reason = "SWJ-24 and SWJ-25 call this from the extraction")
)]
pub(crate) fn path_to_world(
    path: &Path,
    s: f64,
    d: f64,
    s_dot: f64,
    d_dot: f64,
    s_ddot: f64,
    d_ddot: f64,
) -> (Position, Velocity, Acceleration) {
    let (segment, local) = path.segment_at(s);
    let pose = segment.pose_at(local, d);
    let k = segment.curvature;
    let q = 1.0 - k * d;
    let (sin, cos) = pose.heading.sin_cos();
    // A vector with the tangent part `along` and the normal part `across`, in the world.
    let world = |along: f64, across: f64| (along * cos - across * sin, along * sin + across * cos);
    let (vx, vy) = world(s_dot * q, d_dot);
    let (ax, ay) = world(
        s_ddot * q - 2.0 * k * s_dot * d_dot,
        d_ddot + k * s_dot * s_dot * q,
    );
    (
        Position::new(pose.x, pose.y),
        Velocity::new(vx, vy),
        Acceleration::new(ax, ay),
    )
}

/// The world heading at `(s, d)` on `path`: the heading of the path tangent plus `relative`,
/// in `(-π, π]`.
pub(crate) fn world_heading(path: &Path, s: f64, d: f64, relative: f64) -> f64 {
    use std::f64::consts::{PI, TAU};
    let h = path.to_world(s, d).heading + relative;
    if h > PI {
        h - TAU
    } else if h <= -PI {
        h + TAU
    } else {
        h
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dsl::types::StraightRoadSpec;
    use crate::road::{compile, RoadNetwork, STRAIGHT_PATH};
    use std::f64::consts::{FRAC_PI_2, FRAC_PI_4};

    const TOL: f64 = 1e-9;

    fn close(actual: f64, expected: f64, what: &str) {
        assert!(
            (actual - expected).abs() <= TOL,
            "{what}: got {actual}, expected {expected}"
        );
    }

    /// The T-junction with `w = 3.5`, `corner c = 2` and arms of `L = 50` (as in the road
    /// compiler tests). The left turn is the stem line from `(-w - c - L, -w/2)` with heading
    /// 0, a quarter arc of radius `R = 1.5·w + c` about `C = (-w - c, w + c)`, and the north
    /// line from `(w/2, w + c)` with heading +90°.
    fn left_turn() -> (Path, f64, f64) {
        let (w, c, arm) = (3.5, 2.0, 50.0);
        let graph = compile(&RoadNetwork::t_junction(w, c, arm)).expect("the T-junction compiles");
        let path = graph.path("left_turn").expect("left-turn path").clone();
        (path, arm, 1.5 * w + c)
    }

    /// At a speed `v` on the lane centre (`d = 0`, `d_dot = 0`, `s_ddot = 0`), the world point
    /// and heading at `s` are the closed form of the left turn, the velocity is `v` along the
    /// heading, and the acceleration is `κ·v²` towards the centre of the arc (0 on a line).
    #[test]
    fn path_to_world_on_the_left_turn_matches_the_closed_form() {
        let (path, arm, r) = left_turn();
        let (w, c) = (3.5, 2.0);
        let (cx, cy) = (-w - c, w + c);
        let v = 8.0;
        // (what, s, x, y, heading, curvature)
        let rows = [
            ("start of the path", 0.0, -w - c - arm, -w / 2.0, 0.0, 0.0),
            // At `s = arm` the map uses the stem line, which ends there (`Path::segment_at`).
            ("start of the arc", arm, cx, -w / 2.0, 0.0, 0.0),
            (
                "half-way along the arc",
                arm + r * FRAC_PI_4,
                cx + r * FRAC_PI_4.sin(),
                cy - r * FRAC_PI_4.cos(),
                FRAC_PI_4,
                1.0 / r,
            ),
            (
                "end of the arc",
                arm + r * FRAC_PI_2,
                w / 2.0,
                cy,
                FRAC_PI_2,
                1.0 / r,
            ),
        ];
        for (what, s, x, y, heading, k) in rows {
            let (p, vel, acc) = path_to_world(&path, s, 0.0, v, 0.0, 0.0, 0.0);
            close(p.x, x, &format!("x at the {what}"));
            close(p.y, y, &format!("y at the {what}"));
            close(
                world_heading(&path, s, 0.0, 0.0),
                heading,
                &format!("heading at the {what}"),
            );
            close(vel.vx, v * heading.cos(), &format!("vx at the {what}"));
            close(vel.vy, v * heading.sin(), &format!("vy at the {what}"));
            // The left normal `(-sin h, cos h)` points to the centre of a left arc.
            close(
                acc.ax,
                -k * v * v * heading.sin(),
                &format!("ax at the {what}"),
            );
            close(
                acc.ay,
                k * v * v * heading.cos(),
                &format!("ay at the {what}"),
            );
        }
    }

    /// On the arc, with all six path values not zero, the world velocity and acceleration
    /// are the first and second time derivatives of the world position. The test takes the
    /// derivatives by central differences of `to_world` along `s(t)`, `d(t)` of constant
    /// path acceleration. A wrong `1 - κ·d` factor or a missing `-2·κ·s_dot·d_dot` term gives
    /// an error of the order of 0.1 m/s or m/s², far above the tolerance.
    #[test]
    fn path_to_world_on_the_arc_is_the_time_derivative_of_the_position() {
        let (path, arm, r) = left_turn();
        let (s0, d0, s_dot, d_dot, s_ddot, d_ddot) =
            (arm + 0.5 * r * FRAC_PI_4, 0.6, 7.0, -0.8, 1.5, 0.4);
        let at = |t: f64| {
            let p = path.to_world(
                s0 + s_dot * t + 0.5 * s_ddot * t * t,
                d0 + d_dot * t + 0.5 * d_ddot * t * t,
            );
            (p.x, p.y)
        };
        let h = 1e-3;
        let (prev, here, next) = (at(-h), at(0.0), at(h));
        let (_, vel, acc) = path_to_world(&path, s0, d0, s_dot, d_dot, s_ddot, d_ddot);
        let tol = 1e-5;
        for (what, actual, expected) in [
            ("vx", vel.vx, (next.0 - prev.0) / (2.0 * h)),
            ("vy", vel.vy, (next.1 - prev.1) / (2.0 * h)),
            ("ax", acc.ax, (next.0 - 2.0 * here.0 + prev.0) / (h * h)),
            ("ay", acc.ay, (next.1 - 2.0 * here.1 + prev.1) / (h * h)),
        ] {
            assert!(
                (actual - expected).abs() <= tol,
                "{what}: map gives {actual}, finite difference gives {expected}"
            );
        }
    }

    /// On the straight road the map is the identity, bit for bit: the extraction of SWJ-24 and
    /// SWJ-25 writes these values, and the equal-output check compares them exactly.
    #[test]
    fn path_to_world_on_the_straight_road_gives_the_path_values_unchanged() {
        let road = StraightRoadSpec {
            num_lanes: 3,
            lane_width: 3.7,
            lane_directions: vec![1, 1, -1],
            road_length: Some(300.0),
        };
        let graph = compile(&RoadNetwork::Straight(road)).expect("the straight road compiles");
        let path = graph.path(STRAIGHT_PATH).expect("the straight path");
        for row in [
            [0.0, 1.85, 13.9, 0.0, 0.0, 0.0],
            [123.456, 5.55, 27.3, -0.7, -2.35, 0.15],
            [310.2, 9.25, -12.1, 1.3, 0.8, -0.45],
        ] {
            let [s, d, s_dot, d_dot, s_ddot, d_ddot] = row;
            let (p, vel, acc) = path_to_world(path, s, d, s_dot, d_dot, s_ddot, d_ddot);
            assert_eq!(
                [p.x, p.y, vel.vx, vel.vy, acc.ax, acc.ay].map(f64::to_bits),
                row.map(f64::to_bits),
                "world state of {row:?}"
            );
        }
    }
}
