//! Shared 2D point-mass encoder helpers
//!
//! Provides reusable functions for encoding pedestrian dynamics in Z3.
//! Pedestrians use a simple 2D point-mass model (no steering, no heading).
//!
//! Both `CartesianEncoder` and `BicycleEncoder` call these helpers, and the
//! Cartesian encoder additionally uses [`encode_pedestrian_kinematics_step`]
//! for its *vehicles*: the Cartesian model is a 2D point mass for every actor,
//! and a vehicle's `d_dot` there is chained to its `ay` exactly like a
//! pedestrian's, rather than left as a free lateral acceleration that bounds
//! nothing and would put fiction in the exported `.xosc`. There is one
//! integration step, used by everything the Cartesian encoder emits.
//!
//! All conversions from `f64` go through [`real_from_f64`], which is exact for
//! every value a spec can hold; the ad-hoc `(x * 10.0) as i64` truncations this
//! module used to carry silently rounded, e.g., a 0.05 m/s bound to 0.0.

use z3::ast::{Int, Real};
use z3::Model;

use crate::dsl::types::{ActorSpec, RulesSpec};
use crate::error::Result;
use crate::road::Path;
use crate::scenario::model::{
    Acceleration, ActorTrajectory, CartesianState, FrenetState, Position, State, Velocity,
};
use crate::solver::backend::Z3Backend;
use crate::solver::coordinate_encoder::{velocity_heading, world_heading};
use crate::solver::encoder_utils::{extract_int, extract_real, real_from_f64};

/// The pedestrian's speed cap, selected by `behavior.walking_mode`.
fn pedestrian_max_speed(actor: &ActorSpec, rules: &RulesSpec) -> f64 {
    actor
        .behavior
        .get("walking_mode")
        .map_or(rules.pedestrian_walk_speed, |mode| match mode.as_str() {
            Some("run") => rules.pedestrian_run_speed,
            _ => rules.pedestrian_walk_speed,
        })
}

/// The actor's acceleration range, clamped to the pedestrian physics limits.
fn pedestrian_accel_range(actor: &ActorSpec, rules: &RulesSpec) -> (f64, f64) {
    (
        actor.acceleration.min().max(-rules.pedestrian_acceleration),
        actor.acceleration.max().min(rules.pedestrian_acceleration),
    )
}

/// Whether the pedestrian crosses the road toward the larger `d`: from the kerb at `d < 0` to
/// the kerb at `d > road_width`. Read from `behavior.direction`, the crossing-direction field
/// that the scenario model and the start-kerb placement both use.
///
/// The key names the sides as the ego sees them on its path. The pedestrian crosses
/// the cross-section of `road_fwd`, and the ego of a `pedestrian_crossing` drives on `road_fwd`
/// (`PedestrianCrossingModel::validate`). There `d = y` is positive to the left of the ego.
/// Thus:
///
/// - `left_to_right` goes from the ego left (`d > road_width`) to the ego right (`d < 0`),
///   toward the smaller `d`.
/// - `right_to_left` goes from the ego right to the ego left, toward the larger `d`.
///
/// Without the key, the pedestrian crosses toward the larger `d`, as for `right_to_left`.
pub(crate) fn pedestrian_crosses_toward_larger_d(actor: &ActorSpec) -> bool {
    actor.behavior.get("direction").and_then(|v| v.as_str()) != Some("left_to_right")
}

/// The authored crossing speed, capped by the walking/running limit. This is
/// the magnitude the authored `initial_speed:` puts on the lateral (crossing) axis
/// `d_dot`; the sign is applied by the caller from the crossing direction.
fn pedestrian_crossing_speed_band(actor: &ActorSpec, rules: &RulesSpec) -> (f64, f64) {
    let max_speed = pedestrian_max_speed(actor, rules);
    (
        actor.initial_speed.min().min(max_speed),
        actor.initial_speed.max().min(max_speed),
    )
}

/// Encode the initial state constraints for a pedestrian at t=0.
///
/// - `s[0]`: range or fixed from `actor.position`
/// - `d[0]`: the kerb the pedestrian crosses *from* — the sidewalk on the ego
///   right (`d = -SIDEWALK_WIDTH / 2`) for a `right_to_left` crossing, the
///   sidewalk on the ego left (`d = road_width + SIDEWALK_WIDTH / 2`) for
///   `left_to_right` ([`pedestrian_crosses_toward_larger_d`]).
///   A pedestrian has no lane, so its `d` is not a lane centre.
/// - `s_dot[0]`: pinned to `0` — the along-road velocity of a *crossing*
///   pedestrian is ≈0; the authored `initial_speed:` is the crossing speed, not an
///   along-road drift.
/// - `d_dot[0]`: the authored `initial_speed:` range on the lateral (crossing) axis,
///   signed by the crossing direction (`behavior.direction`) and capped by the
///   walk/run limit. A pedestrian may begin the scenario already in motion
///   across the road at walking speed, so this is a range, not a standstill.
/// - `ax[0]`: bounded by actor acceleration range, clamped to pedestrian limits
/// - `ay[0]`: left UNCONSTRAINED
///
/// The `initial_speed:` field belongs on `d_dot`, not `s_dot`, because a `pedestrian_crossing`
/// is defined entirely by predicates on `d` (`CrossingRoad` and the settle band):
/// the crossing motion is lateral. Pinning it to `s_dot` (the old behaviour) let
/// the authored speed decay to a standstill while the crossing ran at the raw
/// walk cap, and left `s_dot` free to sign-flip — a pedestrian walking backwards
/// along the road.
#[allow(clippy::too_many_arguments)]
pub fn encode_pedestrian_initial_state<B: Z3Backend>(
    backend: &B,
    px: &[Real],
    py: &[Real],
    vx: &[Real],
    vy: &[Real],
    ax: &[Real],
    _ay: &[Real],
    actor: &ActorSpec,
    road_width: f64,
    rules: &RulesSpec,
) {
    // s[0]: position range or fixed
    let pos_min = actor.position.min();
    let pos_max = actor.position.max();
    if (pos_min - pos_max).abs() < 1e-6 {
        backend.assert(&px[0].eq(real_from_f64(pos_min)));
    } else {
        backend.assert(&px[0].ge(real_from_f64(pos_min)));
        backend.assert(&px[0].le(real_from_f64(pos_max)));
    }

    // d[0]: the kerb the pedestrian steps off, NOT a lane centre — a
    // pedestrian has no lane. It starts on the sidewalk opposite the side it
    // crosses towards, so the generated crossing traverses the whole road:
    // a crossing toward the larger `d` (`right_to_left`) starts on the
    // sidewalk at d < 0, the ego right; a `left_to_right` one on the sidewalk
    // at d > road_width, the ego left. The sign is read from
    // `behavior.direction`, the same field the scenario model uses to pick
    // the target sidewalk; absent it, the crossing starts at d < 0.
    let toward_larger_d = pedestrian_crosses_toward_larger_d(actor);
    let py_initial = if toward_larger_d {
        -rules.sidewalk_width / 2.0
    } else {
        road_width + rules.sidewalk_width / 2.0
    };
    backend.assert(&py[0].eq(real_from_f64(py_initial)));

    // s_dot[0]: the along-road velocity of a crossing pedestrian is ≈0. Pinned to
    // 0, not to `initial_speed:` — `initial_speed:` is the crossing speed and now lives on d_dot.
    backend.assert(&vx[0].eq(real_from_f64(0.0)));

    // d_dot[0]: the authored crossing speed on the lateral axis, signed by the
    // crossing direction. A signed value in the speed band is "already in
    // motion across the road at walking speed" — the affordance the old free
    // d_dot[0] provided, now pinned to the authored speed rather than the raw cap.
    let (speed_lo, speed_hi) = pedestrian_crossing_speed_band(actor, rules);
    let (vy_min, vy_max) = if toward_larger_d {
        (speed_lo, speed_hi)
    } else {
        (-speed_hi, -speed_lo)
    };
    if (vy_min - vy_max).abs() < 1e-6 {
        backend.assert(&vy[0].eq(real_from_f64(vy_min)));
    } else {
        backend.assert(&vy[0].ge(real_from_f64(vy_min)));
        backend.assert(&vy[0].le(real_from_f64(vy_max)));
    }

    // ax[0]: bounded by actor acceleration range, clamped to pedestrian limits
    let (accel_min, accel_max) = pedestrian_accel_range(actor, rules);
    if (accel_min - accel_max).abs() < 1e-6 {
        backend.assert(&ax[0].eq(real_from_f64(accel_min)));
    } else {
        backend.assert(&ax[0].ge(real_from_f64(accel_min)));
        backend.assert(&ax[0].le(real_from_f64(accel_max)));
    }

    // ay[0]: UNCONSTRAINED
}

/// Encode one kinematics timestep of the 2D point-mass model.
///
/// Asserts, on both axes, the exact constant-acceleration update written in
/// trapezoidal form:
/// - `s_t1 = s_t + (s_dot_t + s_dot_t1) * dt/2`  (≡ `s + s_dot*dt + ½*ax*dt²`)
/// - `d_t1 = d_t + (d_dot_t + d_dot_t1) * dt/2`  (≡ `d + d_dot*dt + ½*ay*dt²`)
/// - `s_dot_t1 = s_dot_t + ax_t * dt`
/// - `d_dot_t1 = d_dot_t + ay_t * dt`
///
/// The trapezoidal form is identical to the explicit one given the velocity
/// updates asserted alongside it, and is the cheaper of the two for Z3 because
/// it leaves position coupled only to the velocity chain.
/// Everything here is constant × variable, so the encoding stays in QF_LRA.
///
/// `half_dt` must be `dt / 2`; it is passed in rather than derived so the
/// caller builds both numerals once for the whole horizon.
#[allow(clippy::too_many_arguments)]
pub fn encode_pedestrian_kinematics_step<B: Z3Backend>(
    backend: &B,
    px_t: &Real,
    px_t1: &Real,
    py_t: &Real,
    py_t1: &Real,
    vx_t: &Real,
    vx_t1: &Real,
    vy_t: &Real,
    vy_t1: &Real,
    ax_t: &Real,
    ay_t: &Real,
    dt: &Real,
    half_dt: &Real,
) {
    // vx_t1 = vx_t + ax_t * dt
    let expected_vx = vx_t + &(ax_t * dt);
    backend.assert(&vx_t1.eq(&expected_vx));

    // vy_t1 = vy_t + ay_t * dt
    let expected_vy = vy_t + &(ay_t * dt);
    backend.assert(&vy_t1.eq(&expected_vy));

    // px_t1 = px_t + (vx_t + vx_t1) * dt/2
    let expected_px = px_t + &((vx_t + vx_t1) * half_dt);
    backend.assert(&px_t1.eq(&expected_px));

    // py_t1 = py_t + (vy_t + vy_t1) * dt/2
    let expected_py = py_t + &((vy_t + vy_t1) * half_dt);
    backend.assert(&py_t1.eq(&expected_py));
}

/// Encode per-step bounds for a pedestrian's velocity and acceleration.
///
/// - Acceleration bounds: clamp actor range to `[-1.0, +1.0]` for both axes
/// - Speed octagon: `|s_dot| <= v`, `|d_dot| <= v` and `|s_dot| + |d_dot| <= sqrt(2)*v`
pub fn encode_pedestrian_bounds_step<B: Z3Backend>(
    backend: &B,
    vx_t: &Real,
    vy_t: &Real,
    ax_t: &Real,
    ay_t: &Real,
    actor: &ActorSpec,
    rules: &RulesSpec,
) {
    // Acceleration bounds: clamp to pedestrian limits [-1.0, +1.0]
    let (accel_min, accel_max) = pedestrian_accel_range(actor, rules);
    let ax_min_real = real_from_f64(accel_min);
    let ax_max_real = real_from_f64(accel_max);

    backend.assert(&ax_t.ge(&ax_min_real));
    backend.assert(&ax_t.le(&ax_max_real));
    backend.assert(&ay_t.ge(&ax_min_real));
    backend.assert(&ay_t.le(&ax_max_real));

    // Speed octagon:
    //     |s_dot| <= v,  |d_dot| <= v,  |s_dot| + |d_dot| <= sqrt(2)*v
    //
    // The last pair of half-planes is what makes this an octagon rather than
    // a box. A plain box contains the disk and would let a pedestrian walk at
    // sqrt(2)*v on the diagonal; compensating by dividing the speed constants
    // by sqrt(2) would fix the diagonal but cap every other direction too —
    // a pedestrian crossing perpendicular to the road, the dominant case
    // here, should reach the full 2.0 m/s rather than being capped at
    // 1.41 m/s.
    //
    // `|s_dot| + |d_dot| <= c` is four linear constraints, one per sign
    // combination, asserted unconditionally: no Bool selector, no case split,
    // so this is propagation rather than search and the encoding stays in
    // QF_LRA. The disk `s_dot^2 + d_dot^2 <= v^2` would be exact but nonlinear —
    // QF_NRA with the Int lane variable in the same problem, where Z3 answers
    // `unknown` and `Optimize` has no support for the objective at all.
    let max_speed = pedestrian_max_speed(actor, rules);
    let max_speed_real = real_from_f64(max_speed);
    let neg_max_speed_real = real_from_f64(-max_speed);

    backend.assert(&vx_t.ge(&neg_max_speed_real));
    backend.assert(&vx_t.le(&max_speed_real));
    backend.assert(&vy_t.ge(&neg_max_speed_real));
    backend.assert(&vy_t.le(&max_speed_real));

    let diag_real = real_from_f64(max_speed * std::f64::consts::SQRT_2);
    let sum = vx_t + vy_t;
    let diff = vx_t - vy_t;
    backend.assert(&sum.le(&diag_real));
    backend.assert(&diff.le(&diag_real));
    backend.assert(&(&Real::from_rational(0_i64, 1_i64) - &sum).le(&diag_real));
    backend.assert(&(&Real::from_rational(0_i64, 1_i64) - &diff).le(&diag_real));

    // Crossing model on top of the physical octagon.
    //
    // The octagon above is the outer physical envelope. It is not enough on its
    // own: it lets `d_dot` climb to the raw walk/run cap mid-cross (so the authored
    // `initial_speed:` only seeds t=0 and the crossing runs at the cap), and it leaves
    // `s_dot` free to sign-flip step to step (a pedestrian drifting, even walking
    // backwards, along the road). Both are wrong for a perpendicular crossing.
    //
    // So, at every step:
    //   - `s_dot = 0`: a crossing pedestrian has no along-road motion.
    //   - `d_dot` is signed by the crossing direction and bounded by the AUTHORED
    //     speed, not merely the walk/run cap, so `initial_speed:` governs the crossing
    //     across the whole horizon rather than only at t=0.
    //
    // The signed bound keeps a slack end at 0 (`d_dot >= 0` for right-to-left,
    // `d_dot <= 0` for left-to-right) rather than pinning `|d_dot|` into the band:
    // the pedestrian must still be able to decelerate to a stop as it settles
    // on the far kerb, which a hard lower bound would forbid. All four are
    // linear bounds on existing variables, so this stays in QF_LRA.
    let zero = Real::from_rational(0_i64, 1_i64);
    backend.assert(&vx_t.eq(&zero));

    let (_, authored_max) = pedestrian_crossing_speed_band(actor, rules);
    let authored_max_real = real_from_f64(authored_max);
    if pedestrian_crosses_toward_larger_d(actor) {
        backend.assert(&vy_t.ge(&zero));
        backend.assert(&vy_t.le(&authored_max_real));
    } else {
        backend.assert(&vy_t.le(&zero));
        backend.assert(&vy_t.ge(real_from_f64(-authored_max)));
    }
}

/// Bound a pedestrian's lateral position to the drivable surface plus the
/// sidewalk margin on either side, at a single step.
///
/// `-SIDEWALK_WIDTH <= d <= road_width + SIDEWALK_WIDTH`. Constants only
/// (`road_width` is a per-spec constant the caller computes once from
/// `lane_width * num_lanes`), so this stays in QF_LRA.
///
/// The crossing goal `F(CrossingRoad)` constrains `d` at one instant only, and the settle
/// band (`pedestrian_crossing.rs`) constrains it at the last steps only. This function bounds
/// `d` into the `SIDEWALK_WIDTH` strip at every step. It reuses the same `SIDEWALK_WIDTH` the
/// `.xodr` exporter's
/// `sidewalk_widths` floors against, rather than a second copy of the
/// constant.
pub fn encode_pedestrian_lateral_containment<B: Z3Backend>(
    backend: &B,
    py_t: &Real,
    road_width: f64,
    rules: &RulesSpec,
) {
    let lower = real_from_f64(-rules.sidewalk_width);
    let upper = real_from_f64(road_width + rules.sidewalk_width);
    backend.assert(&py_t.ge(&lower));
    backend.assert(&py_t.le(&upper));
}

/// Extract a pedestrian's trajectory from the Z3 model.
///
/// Builds an `ActorTrajectory` with `role = "pedestrian"` by reading
/// position, velocity, acceleration, and lane values at each timestep.
/// The variables are the path variables of the pedestrian on `path`. On the
/// straight road they are also the world values.
#[allow(clippy::too_many_arguments)]
pub fn extract_pedestrian_trajectory(
    model: &Model,
    actor: &ActorSpec,
    path: &Path,
    px: &[Real],
    py: &[Real],
    vx: &[Real],
    vy: &[Real],
    ax: &[Real],
    ay: &[Real],
    lanes: &[Int],
    horizon: usize,
    dt: f64,
) -> Result<ActorTrajectory> {
    let mut trajectory = ActorTrajectory::new(actor.id.clone(), "pedestrian".to_string());
    trajectory.dimensions = actor.resolved_dimensions();
    let at_rest = if pedestrian_crosses_toward_larger_d(actor) {
        std::f64::consts::FRAC_PI_2
    } else {
        -std::f64::consts::FRAC_PI_2
    };

    for t in 0..=horizon {
        let time = t as f64 * dt;

        let px_val = extract_real(model, &px[t])?;
        let py_val = extract_real(model, &py[t])?;
        let vx_val = extract_real(model, &vx[t])?;
        let vy_val = extract_real(model, &vy[t])?;
        let ax_val = extract_real(model, &ax[t])?;
        let ay_val = extract_real(model, &ay[t])?;
        let lane_val = extract_int(model, &lanes[t])?;

        let relative = velocity_heading(vx_val, vy_val, at_rest);
        let state = State {
            time,
            cartesian: CartesianState {
                position: Position::new(px_val, py_val),
                velocity: Velocity::new(vx_val, vy_val),
                acceleration: Acceleration::new(ax_val, ay_val),
                lane: lane_val,
            },
            frenet: Some(FrenetState {
                path: path.id.clone(),
                s: px_val,
                d: py_val,
                s_dot: vx_val,
                d_dot: vy_val,
                s_ddot: ax_val,
                d_ddot: ay_val,
                heading: world_heading(path, px_val, py_val, relative),
            }),
        };

        trajectory.add_state(state);
    }

    Ok(trajectory)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dsl::types::{ActorRole, ActorSpec, ValueOrRange};
    use crate::solver::backend::SolverBackend;
    use crate::solver::encoder_utils::extract_real;
    use std::collections::HashMap;
    use z3::{Config, SatResult};

    /// Helper: the one path of the straight road of the `cut_in_left` test spec
    fn straight_path() -> crate::road::Path {
        crate::road::straight_graph(&crate::test_support::cut_in_from_right_spec())
            .path(crate::road::STRAIGHT_FWD)
            .unwrap()
            .clone()
    }

    /// Helper: create a basic walking pedestrian spec
    fn make_pedestrian(id: &str, lane: usize, position: ValueOrRange) -> ActorSpec {
        ActorSpec {
            id: id.to_string(),
            distance_to_zone: None,
            role: ActorRole::Pedestrian,
            lane,
            position,
            initial_speed: ValueOrRange::Range([0.5, 1.0]),
            acceleration: ValueOrRange::Range([-0.5, 0.5]),
            speed_limits: None,
            path: None,
            behavior: HashMap::new(),
            lane_changes: vec![],
            bicycle_params: None,
            dimensions: None,
        }
    }

    /// Helper: create a running pedestrian spec
    fn make_running_pedestrian(id: &str, lane: usize, position: ValueOrRange) -> ActorSpec {
        let mut behavior = HashMap::new();
        behavior.insert(
            "walking_mode".to_string(),
            serde_json::Value::String("run".to_string()),
        );
        ActorSpec {
            id: id.to_string(),
            distance_to_zone: None,
            role: ActorRole::Pedestrian,
            lane,
            position,
            initial_speed: ValueOrRange::Range([2.0, 3.0]),
            acceleration: ValueOrRange::Range([-1.0, 1.0]),
            speed_limits: None,
            path: None,
            behavior,
            lane_changes: vec![],
            bicycle_params: None,
            dimensions: None,
        }
    }

    /// Helper to parse a Z3 real AST to f64
    fn eval_real_val(model: &z3::Model, var: &Real) -> f64 {
        extract_real(model, var).unwrap()
    }

    // ==================== encode_pedestrian_initial_state ====================

    #[test]
    fn test_initial_state_fixed_position() {
        let cfg = Config::new();
        z3::with_z3_config(&cfg, || {
            let backend = SolverBackend::new();
            // lane 1 is deliberate: a pedestrian's lane must NOT influence its
            // start position — it is placed on a kerb, not in a lane centre.
            let actor = make_pedestrian("ped1", 1, ValueOrRange::Value(10.0));
            let road_width = 7.0;

            // Create variables (horizon=0 means just 1 timestep)
            let px = vec![Real::new_const("px_0")];
            let py = vec![Real::new_const("py_0")];
            let vx = vec![Real::new_const("vx_0")];
            let vy = vec![Real::new_const("vy_0")];
            let ax = vec![Real::new_const("ax_0")];
            let ay = vec![Real::new_const("ay_0")];

            encode_pedestrian_initial_state(
                &backend,
                &px,
                &py,
                &vx,
                &vy,
                &ax,
                &ay,
                &actor,
                road_width,
                &RulesSpec::default(),
            );

            assert_eq!(backend.check(), SatResult::Sat);
            let model = backend.get_model().unwrap();

            // px should be exactly 10.0
            let px_val = eval_real_val(&model, &px[0]);
            assert!(
                (px_val - 10.0).abs() < 0.01,
                "px should be 10.0, got {}",
                px_val
            );

            // py is the kerb at d < 0 (-SIDEWALK_WIDTH/2 = -1.0), the ego right,
            // with no explicit direction: not the lane 1 centre it used to be
            // pinned to.
            let py_val = eval_real_val(&model, &py[0]);
            assert!(
                (py_val + 1.0).abs() < 0.01,
                "py should be -1.0 (the kerb on the ego right), got {}",
                py_val
            );

            // vx is the along-road velocity of a crossing pedestrian: pinned
            // to 0, not the authored speed (which now lives on the lateral
            // crossing axis vy).
            let vx_val = eval_real_val(&model, &vx[0]);
            assert!(
                vx_val.abs() < 0.01,
                "vx[0] should be 0 (no along-road drift), got {}",
                vx_val
            );

            // vy carries the authored crossing speed, signed +ve for the
            // default direction (toward the larger d). `make_pedestrian` declares
            // [0.5, 1.0], inside the walking cap, so that is the band.
            let vy_val = eval_real_val(&model, &vy[0]);
            assert!(
                vy_val >= 0.5 - 0.01 && vy_val <= 1.0 + 0.01,
                "vy[0] should carry the authored speed [0.5, 1.0], got {}",
                vy_val
            );

            // ax should be in [-0.5, 0.5] (clamped to pedestrian limits)
            let ax_val = eval_real_val(&model, &ax[0]);
            assert!(
                ax_val >= -0.5 - 0.01 && ax_val <= 0.5 + 0.01,
                "ax should be in [-0.5, 0.5], got {}",
                ax_val
            );
        });
    }

    #[test]
    fn test_initial_state_range_position() {
        let cfg = Config::new();
        z3::with_z3_config(&cfg, || {
            let backend = SolverBackend::new();
            let actor = make_pedestrian("ped1", 0, ValueOrRange::Range([5.0, 15.0]));
            let road_width = 7.0;

            let px = vec![Real::new_const("px_0")];
            let py = vec![Real::new_const("py_0")];
            let vx = vec![Real::new_const("vx_0")];
            let vy = vec![Real::new_const("vy_0")];
            let ax = vec![Real::new_const("ax_0")];
            let ay = vec![Real::new_const("ay_0")];

            encode_pedestrian_initial_state(
                &backend,
                &px,
                &py,
                &vx,
                &vy,
                &ax,
                &ay,
                &actor,
                road_width,
                &RulesSpec::default(),
            );

            assert_eq!(backend.check(), SatResult::Sat);
            let model = backend.get_model().unwrap();

            // px should be in [5.0, 15.0]
            let px_val = eval_real_val(&model, &px[0]);
            assert!(
                px_val >= 5.0 - 0.01 && px_val <= 15.0 + 0.01,
                "px should be in [5, 15], got {}",
                px_val
            );

            // py is the kerb at d < 0 (-SIDEWALK_WIDTH/2 = -1.0), the ego right,
            // independent of the px range and of the (ignored) lane.
            let py_val = eval_real_val(&model, &py[0]);
            assert!(
                (py_val + 1.0).abs() < 0.01,
                "py should be -1.0 (the kerb on the ego right), got {}",
                py_val
            );
        });
    }

    #[test]
    fn test_initial_state_left_to_right_starts_on_the_kerb_on_the_ego_left() {
        let cfg = Config::new();
        z3::with_z3_config(&cfg, || {
            let backend = SolverBackend::new();
            let mut actor = make_pedestrian("ped1", 0, ValueOrRange::Value(10.0));
            actor.behavior.insert(
                "direction".to_string(),
                serde_json::Value::String("left_to_right".to_string()),
            );
            // Two 3.5 m lanes: the road spans py in [0, 7]. The ego drives on
            // `road_fwd` in +x, thus its left is +y, and the kerb on
            // its left has the centre road_width + SIDEWALK_WIDTH/2 = 7 + 1 = 8.0.
            let road_width = 7.0;

            let px = vec![Real::new_const("px_0")];
            let py = vec![Real::new_const("py_0")];
            let vx = vec![Real::new_const("vx_0")];
            let vy = vec![Real::new_const("vy_0")];
            let ax = vec![Real::new_const("ax_0")];
            let ay = vec![Real::new_const("ay_0")];

            encode_pedestrian_initial_state(
                &backend,
                &px,
                &py,
                &vx,
                &vy,
                &ax,
                &ay,
                &actor,
                road_width,
                &RulesSpec::default(),
            );

            assert_eq!(backend.check(), SatResult::Sat);
            let model = backend.get_model().unwrap();

            let py_val = eval_real_val(&model, &py[0]);
            assert!(
                (py_val - 8.0).abs() < 0.01,
                "py should be 8.0 (the kerb on the ego left), got {}",
                py_val
            );
        });
    }

    #[test]
    fn test_initial_state_vy_carries_signed_crossing_speed() {
        let cfg = Config::new();
        z3::with_z3_config(&cfg, || {
            let backend = SolverBackend::new();
            let actor = make_pedestrian("ped1", 0, ValueOrRange::Value(10.0));
            let road_width = 3.5;

            let px = vec![Real::new_const("px_0")];
            let py = vec![Real::new_const("py_0")];
            let vx = vec![Real::new_const("vx_0")];
            let vy = vec![Real::new_const("vy_0")];
            let ax = vec![Real::new_const("ax_0")];
            let ay = vec![Real::new_const("ay_0")];

            encode_pedestrian_initial_state(
                &backend,
                &px,
                &py,
                &vx,
                &vy,
                &ax,
                &ay,
                &actor,
                road_width,
                &RulesSpec::default(),
            );

            // vy[0] is no longer free: it carries the authored crossing speed.
            // Forcing it to 99.0 (far above the band) must now be UNSAT — the
            // old model left vy[0] unconstrained and this was SAT.
            let big_val = Real::from_rational(990, 10);
            backend.assert(&vy[0].eq(&big_val));

            assert_eq!(
                backend.check(),
                SatResult::Unsat,
                "vy[0] should be pinned to the authored crossing-speed band"
            );
        });
    }

    #[test]
    fn test_initial_state_ay_unconstrained() {
        let cfg = Config::new();
        z3::with_z3_config(&cfg, || {
            let backend = SolverBackend::new();
            let actor = make_pedestrian("ped1", 0, ValueOrRange::Value(10.0));
            let road_width = 3.5;

            let px = vec![Real::new_const("px_0")];
            let py = vec![Real::new_const("py_0")];
            let vx = vec![Real::new_const("vx_0")];
            let vy = vec![Real::new_const("vy_0")];
            let ax = vec![Real::new_const("ax_0")];
            let ay = vec![Real::new_const("ay_0")];

            encode_pedestrian_initial_state(
                &backend,
                &px,
                &py,
                &vx,
                &vy,
                &ax,
                &ay,
                &actor,
                road_width,
                &RulesSpec::default(),
            );

            // Assert ay must be 50.0 (way outside pedestrian limits) to prove it's unconstrained
            let big_val = Real::from_rational(500, 10);
            backend.assert(&ay[0].eq(&big_val));

            assert_eq!(
                backend.check(),
                SatResult::Sat,
                "ay[0] should be unconstrained"
            );
        });
    }

    #[test]
    fn test_initial_state_running_speed_bounds() {
        let cfg = Config::new();
        z3::with_z3_config(&cfg, || {
            let backend = SolverBackend::new();
            let actor = make_running_pedestrian("runner", 0, ValueOrRange::Value(5.0));
            let road_width = 3.5;

            let px = vec![Real::new_const("px_0")];
            let py = vec![Real::new_const("py_0")];
            let vx = vec![Real::new_const("vx_0")];
            let vy = vec![Real::new_const("vy_0")];
            let ax = vec![Real::new_const("ax_0")];
            let ay = vec![Real::new_const("ay_0")];

            encode_pedestrian_initial_state(
                &backend,
                &px,
                &py,
                &vx,
                &vy,
                &ax,
                &ay,
                &actor,
                road_width,
                &RulesSpec::default(),
            );

            // The crossing speed lives on vy now. Forcing it past the running
            // cap must be UNSAT (the runner's authored [2.0, 3.0] sits under
            // the 5.0 run cap, so the effective ceiling is the authored 3.0).
            let too_fast = Real::from_rational(
                (RulesSpec::default().pedestrian_run_speed * 10.0) as i64 + 1,
                10,
            );
            backend.assert(&vy[0].gt(&too_fast));

            assert_eq!(
                backend.check(),
                SatResult::Unsat,
                "vx > run_max_speed should be UNSAT"
            );
        });
    }

    // ==================== encode_pedestrian_kinematics_step ====================

    #[test]
    fn test_kinematics_step_computes_correctly() {
        let cfg = Config::new();
        z3::with_z3_config(&cfg, || {
            let backend = SolverBackend::new();

            let px_t = Real::new_const("px_0");
            let px_t1 = Real::new_const("px_1");
            let py_t = Real::new_const("py_0");
            let py_t1 = Real::new_const("py_1");
            let vx_t = Real::new_const("vx_0");
            let vx_t1 = Real::new_const("vx_1");
            let vy_t = Real::new_const("vy_0");
            let vy_t1 = Real::new_const("vy_1");
            let ax_t = Real::new_const("ax_0");
            let ay_t = Real::new_const("ay_0");
            let dt = Real::from_rational(5, 10); // 0.5s
            let half_dt = Real::from_rational(25, 100); // dt / 2

            // Fix initial state: px=10, py=5, vx=1.0, vy=0.5, ax=0.2, ay=-0.1
            backend.assert(&px_t.eq(&Real::from_rational(100, 10)));
            backend.assert(&py_t.eq(&Real::from_rational(50, 10)));
            backend.assert(&vx_t.eq(&Real::from_rational(10, 10)));
            backend.assert(&vy_t.eq(&Real::from_rational(5, 10)));
            backend.assert(&ax_t.eq(&Real::from_rational(2, 10)));
            backend.assert(&ay_t.eq(&Real::from_rational(-1, 10)));

            encode_pedestrian_kinematics_step(
                &backend, &px_t, &px_t1, &py_t, &py_t1, &vx_t, &vx_t1, &vy_t, &vy_t1, &ax_t, &ay_t,
                &dt, &half_dt,
            );

            assert_eq!(backend.check(), SatResult::Sat);
            let model = backend.get_model().unwrap();

            // The position update is the exact constant-acceleration one,
            // p + v*dt + 1/2*a*dt^2, written trapezoidally, not the
            // forward-Euler p + v*dt; the two differ by 1/2*a*dt^2 exactly.
            //
            // px_t1 = 10.0 + 1.0*0.5 + 0.5*0.2*0.25 = 10.525
            let px1 = eval_real_val(&model, &px_t1);
            assert!(
                (px1 - 10.525).abs() < 1e-9,
                "px_t1 should be 10.525, got {}",
                px1
            );

            // py_t1 = 5.0 + 0.5*0.5 + 0.5*(-0.1)*0.25 = 5.2375
            let py1 = eval_real_val(&model, &py_t1);
            assert!(
                (py1 - 5.2375).abs() < 1e-9,
                "py_t1 should be 5.2375, got {}",
                py1
            );

            // vx_t1 = 1.0 + 0.2 * 0.5 = 1.1
            let vx1 = eval_real_val(&model, &vx_t1);
            assert!((vx1 - 1.1).abs() < 0.01, "vx_t1 should be 1.1, got {}", vx1);

            // vy_t1 = 0.5 + (-0.1) * 0.5 = 0.45
            let vy1 = eval_real_val(&model, &vy_t1);
            assert!(
                (vy1 - 0.45).abs() < 0.01,
                "vy_t1 should be 0.45, got {}",
                vy1
            );
        });
    }

    #[test]
    fn test_kinematics_multi_step_trajectory() {
        let cfg = Config::new();
        z3::with_z3_config(&cfg, || {
            let backend = SolverBackend::new();
            let horizon = 4;
            let dt = Real::from_rational(5, 10); // 0.5s
            let half_dt = Real::from_rational(25, 100); // dt / 2

            // Create variable arrays for 5 timesteps (horizon+1)
            let px: Vec<_> = (0..=horizon)
                .map(|t| Real::new_const(format!("px_{}", t)))
                .collect();
            let py: Vec<_> = (0..=horizon)
                .map(|t| Real::new_const(format!("py_{}", t)))
                .collect();
            let vx: Vec<_> = (0..=horizon)
                .map(|t| Real::new_const(format!("vx_{}", t)))
                .collect();
            let vy: Vec<_> = (0..=horizon)
                .map(|t| Real::new_const(format!("vy_{}", t)))
                .collect();
            let ax: Vec<_> = (0..horizon)
                .map(|t| Real::new_const(format!("ax_{}", t)))
                .collect();
            let ay: Vec<_> = (0..horizon)
                .map(|t| Real::new_const(format!("ay_{}", t)))
                .collect();

            // Fix initial state
            backend.assert(&px[0].eq(&Real::from_rational(0, 1)));
            backend.assert(&py[0].eq(&Real::from_rational(0, 1)));
            backend.assert(&vx[0].eq(&Real::from_rational(10, 10))); // 1.0 m/s
            backend.assert(&vy[0].eq(&Real::from_rational(5, 10))); // 0.5 m/s

            // Fix constant acceleration
            for t in 0..horizon {
                backend.assert(&ax[t].eq(&Real::from_rational(0, 1))); // zero ax
                backend.assert(&ay[t].eq(&Real::from_rational(0, 1))); // zero ay
            }

            // Encode kinematics for each step
            for t in 0..horizon {
                encode_pedestrian_kinematics_step(
                    &backend,
                    &px[t],
                    &px[t + 1],
                    &py[t],
                    &py[t + 1],
                    &vx[t],
                    &vx[t + 1],
                    &vy[t],
                    &vy[t + 1],
                    &ax[t],
                    &ay[t],
                    &dt,
                    &half_dt,
                );
            }

            assert_eq!(backend.check(), SatResult::Sat);
            let model = backend.get_model().unwrap();

            // With constant velocity (ax=ay=0), position should increase linearly
            // px at t=4: 0 + 1.0 * 0.5 * 4 = 2.0
            let px_final = eval_real_val(&model, &px[horizon]);
            assert!(
                (px_final - 2.0).abs() < 0.01,
                "px[4] should be 2.0, got {}",
                px_final
            );

            // py at t=4: 0 + 0.5 * 0.5 * 4 = 1.0
            let py_final = eval_real_val(&model, &py[horizon]);
            assert!(
                (py_final - 1.0).abs() < 0.01,
                "py[4] should be 1.0, got {}",
                py_final
            );
        });
    }

    // ==================== encode_pedestrian_bounds_step ====================

    #[test]
    fn test_bounds_step_enforces_speed_limit() {
        let cfg = Config::new();
        z3::with_z3_config(&cfg, || {
            let backend = SolverBackend::new();
            let actor = make_pedestrian("ped1", 0, ValueOrRange::Value(0.0));

            let vx = Real::new_const("vx");
            let vy = Real::new_const("vy");
            let ax = Real::new_const("ax");
            let ay = Real::new_const("ay");

            encode_pedestrian_bounds_step(
                &backend,
                &vx,
                &vy,
                &ax,
                &ay,
                &actor,
                &RulesSpec::default(),
            );

            // Try to force vx > max walking speed => UNSAT
            let too_fast = Real::from_rational(
                (RulesSpec::default().pedestrian_walk_speed * 10.0) as i64 + 1,
                10,
            );
            backend.assert(&vx.gt(&too_fast));

            assert_eq!(
                backend.check(),
                SatResult::Unsat,
                "vx > walk_max should be UNSAT"
            );
        });
    }

    #[test]
    fn test_bounds_step_enforces_negative_speed_limit() {
        let cfg = Config::new();
        z3::with_z3_config(&cfg, || {
            let backend = SolverBackend::new();
            let actor = make_pedestrian("ped1", 0, ValueOrRange::Value(0.0));

            let vx = Real::new_const("vx");
            let vy = Real::new_const("vy");
            let ax = Real::new_const("ax");
            let ay = Real::new_const("ay");

            encode_pedestrian_bounds_step(
                &backend,
                &vx,
                &vy,
                &ax,
                &ay,
                &actor,
                &RulesSpec::default(),
            );

            // Try to force vx < -max walking speed => UNSAT
            let too_neg = Real::from_rational(
                ((-RulesSpec::default().pedestrian_walk_speed) * 10.0) as i64 - 1,
                10,
            );
            backend.assert(&vx.lt(&too_neg));

            assert_eq!(
                backend.check(),
                SatResult::Unsat,
                "vx < -walk_max should be UNSAT"
            );
        });
    }

    #[test]
    fn test_bounds_step_enforces_acceleration_limit() {
        let cfg = Config::new();
        z3::with_z3_config(&cfg, || {
            let backend = SolverBackend::new();
            let actor = make_pedestrian("ped1", 0, ValueOrRange::Value(0.0));

            let vx = Real::new_const("vx");
            let vy = Real::new_const("vy");
            let ax = Real::new_const("ax");
            let ay = Real::new_const("ay");

            encode_pedestrian_bounds_step(
                &backend,
                &vx,
                &vy,
                &ax,
                &ay,
                &actor,
                &RulesSpec::default(),
            );

            // The actor spec has acceleration [-0.5, 0.5], which is within pedestrian limits [-1, 1]
            // So the effective limit is [-0.5, 0.5]
            // Force ax > 0.5 => UNSAT
            let too_high = Real::from_rational(6, 10); // 0.6
            backend.assert(&ax.gt(&too_high));

            assert_eq!(
                backend.check(),
                SatResult::Unsat,
                "ax > 0.5 should be UNSAT"
            );
        });
    }

    #[test]
    fn test_bounds_step_running_mode_higher_speed() {
        let cfg = Config::new();
        z3::with_z3_config(&cfg, || {
            let backend = SolverBackend::new();
            let actor = make_running_pedestrian("runner", 0, ValueOrRange::Value(0.0));

            let vx = Real::new_const("vx");
            let vy = Real::new_const("vy");
            let ax = Real::new_const("ax");
            let ay = Real::new_const("ay");

            encode_pedestrian_bounds_step(
                &backend,
                &vx,
                &vy,
                &ax,
                &ay,
                &actor,
                &RulesSpec::default(),
            );

            // The crossing speed is on vy. Force vy = 3.0 (above the walk limit,
            // and the runner's authored max) => should be SAT for a runner
            // authored at [2.0, 3.0]. (vx is now pinned to 0, so the old
            // vx=3.0 assertion would be UNSAT — speed no longer lives on vx.)
            let v_3 = Real::from_rational(30, 10);
            backend.assert(&vy.eq(&v_3));

            assert_eq!(
                backend.check(),
                SatResult::Sat,
                "vy=3.0 should be SAT for runner"
            );
        });
    }

    #[test]
    fn test_bounds_step_lateral_speed_limited() {
        let cfg = Config::new();
        z3::with_z3_config(&cfg, || {
            let backend = SolverBackend::new();
            let actor = make_pedestrian("ped1", 0, ValueOrRange::Value(0.0));

            let vx = Real::new_const("vx");
            let vy = Real::new_const("vy");
            let ax = Real::new_const("ax");
            let ay = Real::new_const("ay");

            encode_pedestrian_bounds_step(
                &backend,
                &vx,
                &vy,
                &ax,
                &ay,
                &actor,
                &RulesSpec::default(),
            );

            // Force vy > walk max speed => UNSAT
            let too_fast = Real::from_rational(
                (RulesSpec::default().pedestrian_walk_speed * 10.0) as i64 + 1,
                10,
            );
            backend.assert(&vy.gt(&too_fast));

            assert_eq!(
                backend.check(),
                SatResult::Unsat,
                "vy > walk_max should be UNSAT"
            );
        });
    }

    // ==================== extract_pedestrian_trajectory ====================

    #[test]
    fn test_extract_trajectory_from_model() {
        let cfg = Config::new();
        z3::with_z3_config(&cfg, || {
            let backend = SolverBackend::new();
            let horizon = 2;
            let dt_val = 0.5;
            let dt = Real::from_rational(5, 10);
            let half_dt = Real::from_rational(25, 100); // dt / 2

            // Create variables
            let px: Vec<_> = (0..=horizon)
                .map(|t| Real::new_const(format!("px_{}", t)))
                .collect();
            let py: Vec<_> = (0..=horizon)
                .map(|t| Real::new_const(format!("py_{}", t)))
                .collect();
            let vx: Vec<_> = (0..=horizon)
                .map(|t| Real::new_const(format!("vx_{}", t)))
                .collect();
            let vy: Vec<_> = (0..=horizon)
                .map(|t| Real::new_const(format!("vy_{}", t)))
                .collect();
            let ax: Vec<_> = (0..=horizon)
                .map(|t| Real::new_const(format!("ax_{}", t)))
                .collect();
            let ay: Vec<_> = (0..=horizon)
                .map(|t| Real::new_const(format!("ay_{}", t)))
                .collect();
            let lanes: Vec<_> = (0..=horizon)
                .map(|t| Int::new_const(format!("lane_{}", t)))
                .collect();

            // Fix initial state and constant dynamics
            backend.assert(&px[0].eq(&Real::from_rational(0, 1)));
            backend.assert(&py[0].eq(&Real::from_rational(35, 10))); // 3.5
            backend.assert(&vx[0].eq(&Real::from_rational(10, 10))); // 1.0
            backend.assert(&vy[0].eq(&Real::from_rational(5, 10))); // 0.5
            backend.assert(&ax[0].eq(&Real::from_rational(0, 1)));
            backend.assert(&ay[0].eq(&Real::from_rational(0, 1)));

            for t in 0..=horizon {
                backend.assert(&lanes[t].eq(&Int::from_i64(1)));
            }

            // Encode kinematics for 2 steps
            for t in 0..horizon {
                // Keep acceleration constant at 0 for later steps
                if t > 0 {
                    backend.assert(&ax[t].eq(&Real::from_rational(0, 1)));
                    backend.assert(&ay[t].eq(&Real::from_rational(0, 1)));
                }
                encode_pedestrian_kinematics_step(
                    &backend,
                    &px[t],
                    &px[t + 1],
                    &py[t],
                    &py[t + 1],
                    &vx[t],
                    &vx[t + 1],
                    &vy[t],
                    &vy[t + 1],
                    &ax[t],
                    &ay[t],
                    &dt,
                    &half_dt,
                );
            }

            assert_eq!(backend.check(), SatResult::Sat);
            let model = backend.get_model().unwrap();

            let actor = make_pedestrian("ped1", 1, ValueOrRange::Value(0.0));
            let trajectory = extract_pedestrian_trajectory(
                &model,
                &actor,
                &straight_path(),
                &px,
                &py,
                &vx,
                &vy,
                &ax,
                &ay,
                &lanes,
                horizon,
                dt_val,
            )
            .unwrap();

            assert_eq!(trajectory.id, "ped1");
            assert_eq!(trajectory.role, ActorRole::Pedestrian);
            assert_eq!(trajectory.states.len(), 3); // horizon+1

            // Check first state
            let s0 = &trajectory.states[0];
            assert!((s0.time - 0.0).abs() < 0.001);
            assert!((s0.cartesian.position.x - 0.0).abs() < 0.01);
            assert!((s0.cartesian.position.y - 3.5).abs() < 0.01);
            assert!((s0.cartesian.velocity.vx - 1.0).abs() < 0.01);
            assert!((s0.cartesian.velocity.vy - 0.5).abs() < 0.01);
            assert_eq!(s0.cartesian.lane, 1);

            // Check second state (t=0.5)
            let s1 = &trajectory.states[1];
            assert!((s1.time - 0.5).abs() < 0.001);
            assert!((s1.cartesian.position.x - 0.5).abs() < 0.01); // 0 + 1.0*0.5
            assert!((s1.cartesian.position.y - 3.75).abs() < 0.01); // 3.5 + 0.5*0.5

            // Check third state (t=1.0)
            let s2 = &trajectory.states[2];
            assert!((s2.time - 1.0).abs() < 0.001);
            assert!((s2.cartesian.position.x - 1.0).abs() < 0.01); // 0.5 + 1.0*0.5
            assert!((s2.cartesian.position.y - 4.0).abs() < 0.01); // 3.75 + 0.5*0.5
        });
    }

    // ==================== Integration test: full pedestrian lifecycle ====================

    #[test]
    fn test_full_pedestrian_encode_and_extract() {
        let cfg = Config::new();
        z3::with_z3_config(&cfg, || {
            let backend = SolverBackend::new();
            let actor = make_pedestrian("ped_cross", 0, ValueOrRange::Value(20.0));
            let road_width = 3.5;
            let horizon = 4;
            let dt_val = 0.5;
            let dt = Real::from_rational(5, 10);
            let half_dt = Real::from_rational(25, 100); // dt / 2

            // Create variables
            let px: Vec<_> = (0..=horizon)
                .map(|t| Real::new_const(format!("px_{}", t)))
                .collect();
            let py: Vec<_> = (0..=horizon)
                .map(|t| Real::new_const(format!("py_{}", t)))
                .collect();
            let vx: Vec<_> = (0..=horizon)
                .map(|t| Real::new_const(format!("vx_{}", t)))
                .collect();
            let vy: Vec<_> = (0..=horizon)
                .map(|t| Real::new_const(format!("vy_{}", t)))
                .collect();
            let ax: Vec<_> = (0..=horizon)
                .map(|t| Real::new_const(format!("ax_{}", t)))
                .collect();
            let ay: Vec<_> = (0..=horizon)
                .map(|t| Real::new_const(format!("ay_{}", t)))
                .collect();
            let lanes: Vec<_> = (0..=horizon)
                .map(|t| Int::new_const(format!("lane_{}", t)))
                .collect();

            // Fix lanes (pedestrian stays on lane 0 throughout)
            for t in 0..=horizon {
                backend.assert(&lanes[t].eq(&Int::from_i64(0)));
            }

            // 1. Encode initial state
            encode_pedestrian_initial_state(
                &backend,
                &px,
                &py,
                &vx,
                &vy,
                &ax,
                &ay,
                &actor,
                road_width,
                &RulesSpec::default(),
            );

            // 2. Encode kinematics and bounds for each step
            for t in 0..horizon {
                encode_pedestrian_kinematics_step(
                    &backend,
                    &px[t],
                    &px[t + 1],
                    &py[t],
                    &py[t + 1],
                    &vx[t],
                    &vx[t + 1],
                    &vy[t],
                    &vy[t + 1],
                    &ax[t],
                    &ay[t],
                    &dt,
                    &half_dt,
                );
                encode_pedestrian_bounds_step(
                    &backend,
                    &vx[t],
                    &vy[t],
                    &ax[t],
                    &ay[t],
                    &actor,
                    &RulesSpec::default(),
                );
            }
            // Also bound the final velocity step
            encode_pedestrian_bounds_step(
                &backend,
                &vx[horizon],
                &vy[horizon],
                &ax[horizon - 1],
                &ay[horizon - 1],
                &actor,
                &RulesSpec::default(),
            );

            assert_eq!(
                backend.check(),
                SatResult::Sat,
                "Full pedestrian encoding should be SAT"
            );
            let model = backend.get_model().unwrap();

            // 3. Extract trajectory
            let trajectory = extract_pedestrian_trajectory(
                &model,
                &actor,
                &straight_path(),
                &px,
                &py,
                &vx,
                &vy,
                &ax,
                &ay,
                &lanes,
                horizon,
                dt_val,
            )
            .unwrap();

            assert_eq!(trajectory.states.len(), horizon + 1);
            assert_eq!(trajectory.role, ActorRole::Pedestrian);

            // Verify physics consistency: the extracted trajectory must satisfy
            // the exact constant-acceleration update on both axes, and the
            // velocity update that goes with it. Asserted at 1e-9, not the 0.05
            // this used to allow against a forward-Euler expectation: Z3 values
            // are exact rationals, so the residual is zero to the last bit.
            let half_dt2 = 0.5 * dt_val * dt_val;
            for t in 0..horizon {
                let s = &trajectory.states[t];
                let s_next = &trajectory.states[t + 1];
                let (p, v, a) = (
                    &s.cartesian.position,
                    &s.cartesian.velocity,
                    &s.cartesian.acceleration,
                );

                let expected_px = p.x + v.vx * dt_val + a.ax * half_dt2;
                let expected_py = p.y + v.vy * dt_val + a.ay * half_dt2;

                assert!(
                    (s_next.cartesian.position.x - expected_px).abs() < 1e-9,
                    "px mismatch at t={}: {} vs expected {}",
                    t + 1,
                    s_next.cartesian.position.x,
                    expected_px
                );
                assert!(
                    (s_next.cartesian.position.y - expected_py).abs() < 1e-9,
                    "py mismatch at t={}: {} vs expected {}",
                    t + 1,
                    s_next.cartesian.position.y,
                    expected_py
                );
                assert!(
                    (s_next.cartesian.velocity.vx - (v.vx + a.ax * dt_val)).abs() < 1e-9,
                    "vx mismatch at t={}: {} vs expected {}",
                    t + 1,
                    s_next.cartesian.velocity.vx,
                    v.vx + a.ax * dt_val
                );
                assert!(
                    (s_next.cartesian.velocity.vy - (v.vy + a.ay * dt_val)).abs() < 1e-9,
                    "vy mismatch at t={}: {} vs expected {}",
                    t + 1,
                    s_next.cartesian.velocity.vy,
                    v.vy + a.ay * dt_val
                );
            }

            // Verify speed bounds hold at every step
            for t in 0..=horizon {
                let s = &trajectory.states[t];
                assert!(
                    s.cartesian.velocity.vx.abs()
                        <= RulesSpec::default().pedestrian_walk_speed + 0.05,
                    "vx out of bounds at t={}: {}",
                    t,
                    s.cartesian.velocity.vx
                );
                assert!(
                    s.cartesian.velocity.vy.abs()
                        <= RulesSpec::default().pedestrian_walk_speed + 0.05,
                    "vy out of bounds at t={}: {}",
                    t,
                    s.cartesian.velocity.vy
                );
            }
        });
    }
}
