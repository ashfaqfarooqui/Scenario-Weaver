//! Cartesian coordinate system encoder
//!
//! Implements the CoordinateEncoder trait for Cartesian (x, y) coordinates.
//! This encoder handles vehicle kinematics in 2D Cartesian space with
//! lane-based constraints.

use std::collections::{BTreeMap, HashMap};
use std::ops::Add;
use z3::ast::{Int, Real};
use z3::Model;

use crate::dsl::types::{ActorRole, ActorSpec, ScenarioSpec};
use crate::error::{Result, ScenarioGenError};
use crate::road::{Interval, LaneGraph, Path};
use crate::scenario::model::{ActorTrajectory, CartesianState, FrenetState, State};
use crate::solver::backend::Z3Backend;
use crate::solver::coordinate_encoder::{
    path_to_world, velocity_heading, world_heading, CoordinateEncoder,
};
use crate::solver::encoder::actor_paths;
use crate::solver::encoder_utils::{
    collect_lane_change_data, collect_vehicle_initial_state, encode_curve_speed_cap, extract_int,
    extract_real, real_from_f64,
};
use crate::solver::encoders::pedestrian::{
    encode_pedestrian_bounds_step, encode_pedestrian_initial_state,
    encode_pedestrian_kinematics_step, encode_pedestrian_lateral_containment,
    extract_pedestrian_trajectory,
};

/// How the lanes of a path lie across it, in `d`.
#[derive(Debug, Clone, Copy)]
enum LateralFrame {
    /// The lanes are side by side (the straight road). Lane `i` is the band
    /// `[i·w, (i+1)·w]` with its centre at `d = i·w + w/2`. The lane variable can change.
    SideBySide { lane_width: f64, lanes: usize },
    /// The lanes follow each other in `s`, in one band of `d` (a junction path). `d` stays
    /// in the band and the lane variable keeps one value. The encoder does not encode a lane
    /// change on such a path (DESIGN.md, *Scope → Out*).
    OneBand { band: Interval },
}

/// Cartesian coordinate system encoder
///
/// Uses (x, y) position variables and manages lane-based constraints
/// for vehicle motion. The variables are the path frame of each actor: `x` is `s` and `y`
/// is `d` on the path of the actor. The extraction maps them to the world.
pub struct CartesianEncoder<B: Z3Backend> {
    /// Z3 backend (Solver or Optimizer)
    backend: B,

    /// Scenario specification
    spec: ScenarioSpec,

    /// Lane graph of the road
    lane_graph: LaneGraph,

    /// The path in `lane_graph` of each actor, from [`actor_paths`]. An actor whose path
    /// is not in `lane_graph` has no entry; validation rejects such a spec.
    paths: BTreeMap<String, Path>,

    /// Number of time steps
    horizon: usize,

    // Variable maps: actor_id -> Vec<variable> (one per time step)
    /// Longitudinal positions (m)
    positions_x: HashMap<String, Vec<Real>>,

    /// Lateral positions (m)
    positions_y: HashMap<String, Vec<Real>>,

    /// Longitudinal velocities (m/s)
    velocities_x: HashMap<String, Vec<Real>>,

    /// Lateral velocities (m/s)
    velocities_y: HashMap<String, Vec<Real>>,

    /// Lane numbers (integer)
    lanes: HashMap<String, Vec<Int>>,

    /// Longitudinal accelerations (m/s²)
    accelerations_x: HashMap<String, Vec<Real>>,

    /// Lateral accelerations (m/s²)
    accelerations_y: HashMap<String, Vec<Real>>,
}

impl<B: Z3Backend> CartesianEncoder<B> {
    /// Create a new Cartesian encoder
    pub fn new(spec: ScenarioSpec, road: LaneGraph, backend: B) -> Self {
        let horizon = spec.num_time_steps();
        let paths = actor_paths(&spec)
            .into_iter()
            .filter_map(|(actor, id)| road.path(&id).map(|path| (actor, path.clone())))
            .collect();

        Self {
            backend,
            spec,
            lane_graph: road,
            paths,
            horizon,
            positions_x: HashMap::new(),
            positions_y: HashMap::new(),
            velocities_x: HashMap::new(),
            velocities_y: HashMap::new(),
            lanes: HashMap::new(),
            accelerations_x: HashMap::new(),
            accelerations_y: HashMap::new(),
        }
    }

    /// The path of `actor_id`, or `None` if the actor has no path in the lane graph.
    fn path(&self, actor_id: &str) -> Option<&Path> {
        self.paths.get(actor_id)
    }

    /// The path of `actor_id`, for the encoding.
    ///
    /// # Panics
    /// If the actor has no path in the lane graph. Validation rejects such a spec.
    fn expect_path(&self, actor_id: &str) -> &Path {
        &self.paths[actor_id]
    }

    /// How the lanes of the path of `actor_id` lie across it.
    fn lateral_frame(&self, actor_id: &str) -> LateralFrame {
        let path = self.expect_path(actor_id);
        // A compiled path has at least one lane.
        let first = &path.lanes[0];
        if path.lanes.iter().all(|pl| pl.s == first.s) {
            LateralFrame::SideBySide {
                lane_width: self.lane_graph.band_width(&path.id, 0),
                lanes: path.lanes.len(),
            }
        } else {
            LateralFrame::OneBand {
                band: path.lanes.iter().fold(first.d, |band, pl| band.hull(pl.d)),
            }
        }
    }

    /// Encode lane-position coupling at a specific time step
    ///
    /// Constrains d = lane * lane_width + lane_width/2 when the lanes are side by side, and
    /// `d` = the centre of the band on a path with one band.
    fn encode_lane_position_coupling_at_time(&mut self, actor_id: &str, t: usize) {
        let lane_var = &self.lanes[actor_id][t];
        let py_var = &self.positions_y[actor_id][t];

        match self.lateral_frame(actor_id) {
            LateralFrame::SideBySide { lane_width, .. } => {
                let lane_width_real = real_from_f64(lane_width);
                let half_width = real_from_f64(lane_width / 2.0);

                // d = lane * lane_width + lane_width/2
                let lane_real = lane_var.to_real();
                let expected_py = lane_real * &lane_width_real + &half_width;
                self.backend.assert(&py_var.eq(&expected_py));
            }
            LateralFrame::OneBand { band } => {
                let centre = real_from_f64(0.5 * (band.lo + band.hi));
                self.backend.assert(&py_var.eq(&centre));
            }
        }
    }

    /// Encode lane-position *bracketing* at a specific time step:
    /// `|d - (lane*lane_width + lane_width/2)| <= lane_width/2`.
    ///
    /// This is the mid-manoeuvre counterpart of
    /// [`Self::encode_lane_position_coupling_at_time`]. While a vehicle is
    /// between two lane centres `d` cannot equal a centre, so the equality
    /// coupling cannot be asserted — but `lane` must still name the lane the
    /// vehicle is *physically in*. Bracketing says exactly that: `lane` is the
    /// index of the lane whose 3.5 m-wide strip contains `d`.
    ///
    /// A fixed schedule (`lane == source` for every step of the window,
    /// `lane == target` only at its last step) would instead let `d` reach
    /// the target centre seconds before `lane` acknowledged it, and every
    /// consumer keyed on `lane` — the TTC proposition's `same_lane_discrete`,
    /// `same_lane_gap`, `compute_validation_metrics` — would read the
    /// actors as separated during exactly the window a cut-in is about.
    ///
    /// `lane.to_real() * lane_width` is constant x variable, so this stays
    /// linear; it does move the window steps from pure QF_LRA into mixed
    /// integer-real linear arithmetic, which is still decidable and still fine
    /// for `Optimize`. Note the surrounding code was already mixed: the
    /// source/target lane centres a few lines below are built from the same
    /// `Int::to_real()` coercion.
    ///
    /// On a path with one band, this is `d` in the band.
    fn encode_lane_position_bracket_at_time(&mut self, actor_id: &str, t: usize) {
        let lane_var = &self.lanes[actor_id][t];
        let py_var = &self.positions_y[actor_id][t];

        let lane_width = match self.lateral_frame(actor_id) {
            LateralFrame::SideBySide { lane_width, .. } => lane_width,
            LateralFrame::OneBand { band } => {
                self.backend.assert(&py_var.ge(real_from_f64(band.lo)));
                self.backend.assert(&py_var.le(real_from_f64(band.hi)));
                return;
            }
        };
        let lane_width_real = real_from_f64(lane_width);
        let half_width = real_from_f64(lane_width / 2.0);

        let centre = lane_var.to_real() * &lane_width_real + &half_width;
        let offset = py_var - &centre;
        self.backend.assert(&offset.le(&half_width));
        self.backend.assert(&offset.ge(&-&half_width));
    }

    /// A step in which a vehicle is not changing lanes: pinned to the lane
    /// centre, and not moving laterally at all.
    ///
    /// The `d_dot = 0` half is the counterpart of the bicycle encoder's
    /// stable-phase rule. Pinning `d` alone leaves a
    /// sawtooth: `d[t+1] = d[t] + (d_dot[t] + d_dot[t+1])*dt/2` with `d` fixed
    /// admits any `d_dot[t+1] = -d_dot[t]`, so with `|ay| <= 2` and `dt = 0.1` the
    /// solver would alternate `d_dot` between ±0.1 m/s while parked on the lane
    /// centre — kinematically consistent, physically nonsense, and enough to
    /// break the `d_dot/s_dot <= LATERAL_VELOCITY_RATIO` heading-ratio tests once the vehicle has
    /// braked and `s_dot` is small. `d_dot = 0` on a pinned step forces `ay = 0`
    /// there through the velocity chain.
    fn encode_stable_lateral_state_at_time(&mut self, actor_id: &str, t: usize) {
        self.encode_lane_position_coupling_at_time(actor_id, t);
        let zero = Real::from_rational(0_i64, 1_i64);
        let vy_var = &self.velocities_y[actor_id][t];
        self.backend.assert(&vy_var.eq(&zero));
    }

    /// Encode initial state for a single actor (Cartesian-specific)
    fn encode_actor_initial_state(
        &mut self,
        actor_id: &str,
        lane: usize,
        pos_min: f64,
        pos_max: f64,
        speed_min: f64,
        speed_max: f64,
        accel_min: f64,
        accel_max: f64,
        _role: ActorRole,
        direction: i32,
    ) {
        // Lane at t=0
        let lane_var = &self.lanes[actor_id][0];
        let lane_val = Int::from_i64(lane as i64);
        self.backend.assert(&lane_var.eq(&lane_val));

        // Position at t=0
        let px_var = &self.positions_x[actor_id][0];
        if (pos_min - pos_max).abs() < 1e-6 {
            // Fixed value
            let pos_val = real_from_f64(pos_min);
            self.backend.assert(&px_var.eq(&pos_val));
        } else {
            // Range
            let min_val = real_from_f64(pos_min);
            let max_val = real_from_f64(pos_max);
            self.backend.assert(&px_var.ge(&min_val));
            self.backend.assert(&px_var.le(&max_val));
        }

        // Velocity at t=0
        // Use actor direction: speed is magnitude, s_dot sign depends on direction
        let vx_var = &self.velocities_x[actor_id][0];

        if (speed_min - speed_max).abs() < 1e-6 {
            // Fixed value
            let speed = if direction == 1 {
                speed_min
            } else {
                -speed_min
            };
            let speed_val = real_from_f64(speed);
            self.backend.assert(&vx_var.eq(&speed_val));
        } else {
            // Range
            if direction == 1 {
                // Forward: s_dot in [speed_min, speed_max]
                let min_val = real_from_f64(speed_min);
                let max_val = real_from_f64(speed_max);
                self.backend.assert(&vx_var.ge(&min_val));
                self.backend.assert(&vx_var.le(&max_val));
            } else {
                // Backward: s_dot in [-speed_max, -speed_min]
                let min_val = real_from_f64(-speed_max);
                let max_val = real_from_f64(-speed_min);
                self.backend.assert(&vx_var.ge(&min_val));
                self.backend.assert(&vx_var.le(&max_val));
            }
        }

        // Initial lateral velocity: zero (not changing lanes initially).
        let vy_var = &self.velocities_y[actor_id][0];
        let zero = Real::from_rational(0_i64, 1_i64);
        self.backend.assert(&vy_var.eq(&zero));

        // Initial acceleration at t=0
        let ax_var = &self.accelerations_x[actor_id][0];
        if (accel_min - accel_max).abs() < 1e-6 {
            // Fixed acceleration
            let accel_val = real_from_f64(accel_min);
            self.backend.assert(&ax_var.eq(&accel_val));
        } else {
            // Acceleration range
            let min_val = real_from_f64(accel_min);
            let max_val = real_from_f64(accel_max);
            self.backend.assert(&ax_var.ge(&min_val));
            self.backend.assert(&ax_var.le(&max_val));
        }

        // Initial lateral acceleration: zero (not changing lanes initially).
        let ay_var = &self.accelerations_y[actor_id][0];
        self.backend.assert(&ay_var.eq(&zero));

        // Encode initial lane-position coupling
        self.encode_lane_position_coupling_at_time(actor_id, 0);
    }

    /// Encode smooth lane transition over multiple time steps
    ///
    /// Constrains lateral position to gradually transition from source lane center
    /// to target lane center over the specified time window.
    ///
    /// Returns `true` if the window was encoded. `false` means the manoeuvre
    /// spans no simulated step, or the path of the actor has one band
    /// ([`LateralFrame::OneBand`]), and nothing at all was asserted over
    /// `[start_step, end_step]` — the caller must then cover those steps
    /// itself (see `encode_lane_coupling_with_lane_changes`).
    fn encode_smooth_lane_transition(
        &mut self,
        actor_id: &str,
        start_step: usize,
        end_step: usize,
        direction: crate::dsl::types::LaneChangeDirection,
    ) -> bool {
        // Defense-in-depth: skip encoding if lane change is beyond horizon.
        //
        // Reporting a discarded window via the `bool` return (rather than
        // silently swallowing it) matters because the caller's stable-phase
        // loops skip `[start_step, end_step]` either way: a discarded window
        // would otherwise leave those steps with *no* lateral constraint —
        // `d` held only by the kinematic chain and `lane` by nothing at all,
        // free to disagree with each other. `ScenarioSpec::validate` rejects
        // specs that would reach this branch from the public API, so it
        // should be unreachable; the defensive reporting stays in case that
        // invariant ever slips.
        if start_step >= self.horizon || start_step >= end_step {
            return false;
        }

        // A path with one band has no lane beside the actor. The caller keeps the actor on
        // the centre of the band for these steps.
        let LateralFrame::SideBySide { lane_width, .. } = self.lateral_frame(actor_id) else {
            return false;
        };
        let lane_width_real = real_from_f64(lane_width);

        // Get source lane from step before transition starts
        let source_lane = &self.lanes[actor_id][start_step.saturating_sub(1)];

        // Calculate target lane, accounting for actor's direction of travel.
        // For a forward actor (direction=1): Right=lane+1, Left=lane-1 (road-frame).
        // For a backward actor (direction=-1): Right=lane-1, Left=lane+1 (road-frame),
        // because the actor's "right" is the opposite road-frame direction.
        let actor_direction = self
            .spec
            .actors
            .iter()
            .find(|a| a.id == actor_id)
            .map_or(1, |a| a.direction);
        let lane_delta = match direction {
            crate::dsl::types::LaneChangeDirection::Right => actor_direction as i64,
            crate::dsl::types::LaneChangeDirection::Left => -(actor_direction as i64),
        };
        let target_lane_int = source_lane.add(&Int::from_i64(lane_delta));

        // Get source and target lane centers
        let half_width = real_from_f64(lane_width / 2.0);
        let source_center = source_lane.to_real() * &lane_width_real + &half_width;
        let target_center = target_lane_int.to_real() * &lane_width_real + &half_width;

        // (The `num_steps == 0` guard that used to sit here was dead: the
        // `start_step >= end_step` return above already covers it, and it was
        // the second of two early returns that told the caller nothing.)

        // Soft constraints: constrain lateral position near source at start and target at end
        // Allow Z3 to discover smooth curve trajectory instead of forcing linear interpolation
        let tolerance = Real::from_rational(5_i64, 10_i64); // 0.5m tolerance

        // Constrain lateral position near source at start (soft)
        let py_start = &self.positions_y[actor_id][start_step];
        self.backend
            .assert(&py_start.ge(&(&source_center - &tolerance)));
        self.backend
            .assert(&py_start.le(&(&source_center + &tolerance)));

        // Constrain lateral position near target at end (soft)
        let py_end = &self.positions_y[actor_id][end_step.min(self.horizon)];
        self.backend
            .assert(&py_end.ge(&(&target_center - &tolerance)));
        self.backend
            .assert(&py_end.le(&(&target_center + &tolerance)));

        // Constrain lateral velocity using velocity ratio: |d_dot| <= k * |s_dot|
        // This ensures realistic heading angles and prevents sideways-only motion
        // The ratio corresponds to ~8.5° max heading angle (arctan of the ratio ≈ 8.53°)
        let k = real_from_f64(self.spec.rules.lateral_velocity_ratio);

        // Get actor direction to handle forward/backward lanes
        let actor = self
            .spec
            .actors
            .iter()
            .find(|a| a.id == actor_id)
            .expect("Actor must exist");

        // From start_step - 1, not start_step: d is pinned to the lane centre
        // for every t < start_step, and d[start_step] = d[start_step-1] +
        // d_dot[start_step-1]*dt, so d_dot[start_step-1] is the first lateral
        // velocity that is free to be non-zero. Bounding only from start_step
        // left that one step covered by nothing but the |d_dot| <= 2 m/s cap; Z3
        // used to pick 0 there and the ratio tests passed by luck, until the
        // corrected lane centres moved the solution and it picked -2.0
        // (d_dot/s_dot = 0.41 against the `LATERAL_VELOCITY_RATIO` limit) on cut_in_left.
        let ratio_start = start_step.saturating_sub(1);
        for t in ratio_start..=end_step.min(self.horizon) {
            let vx_t = &self.velocities_x[actor_id][t];
            let vy_t = &self.velocities_y[actor_id][t];

            // Compute |s_dot| * k for ratio bound
            // For forward lanes (direction = 1): |s_dot| = s_dot (positive)
            // For backward lanes (direction = -1): |s_dot| = -s_dot (make positive)
            let abs_vx = if actor.direction == 1 {
                vx_t.clone()
            } else {
                -vx_t // Negate to get positive magnitude
            };

            // Velocity ratio constraint: |d_dot| <= k * |s_dot|
            let max_vy = &abs_vx * &k;
            self.backend.assert(&vy_t.ge(&-&max_vy));
            self.backend.assert(&vy_t.le(&max_vy));
        }

        // Lane variable during the transition.
        //
        // `lane` is derived from `d` rather than pinned on a fixed schedule:
        // at every step of the window `lane` must be the index of the lane
        // physically containing `d`. A schedule that pins `lane == source`
        // for every step of the window and `lane == target` only at the last
        // one, independently of where `d` actually is, would let the solver
        // sit on the target lane centre for seconds while `lane` still reads
        // `source`.
        //
        // The timing is still enforced without a schedule: `d[start_step]`
        // is pinned within 0.5 m of the source centre and `d[end_step]`
        // within 0.5 m of the target centre (above), and 0.5 m is inside the
        // 1.75 m half-width, so the bracket forces `lane[start_step] ==
        // source` and `lane[end_step] == target` on its own.
        for t in start_step..=end_step.min(self.horizon) {
            self.encode_lane_position_bracket_at_time(actor_id, t);
        }

        // `max_lateral_acceleration` is not applied here, over the
        // lane-change window: since `ay` is chained to `d_dot` for every actor,
        // it is a real envelope everywhere, so `encode_kinematics` applies it
        // at every step instead.

        true
    }
}

impl<B: Z3Backend> CoordinateEncoder<B> for CartesianEncoder<B> {
    fn create_variables(&mut self, horizon: usize, spec: &ScenarioSpec) {
        for actor in &spec.actors {
            let actor_id = &actor.id;

            let mut px_vars = Vec::new();
            let mut py_vars = Vec::new();
            let mut vx_vars = Vec::new();
            let mut vy_vars = Vec::new();
            let mut lane_vars = Vec::new();
            let mut ax_vars = Vec::new();
            let mut ay_vars = Vec::new();

            // Create variables for each time step
            for t in 0..=horizon {
                px_vars.push(Real::new_const(format!("{}_px_{}", actor_id, t)));
                py_vars.push(Real::new_const(format!("{}_py_{}", actor_id, t)));
                vx_vars.push(Real::new_const(format!("{}_vx_{}", actor_id, t)));
                vy_vars.push(Real::new_const(format!("{}_vy_{}", actor_id, t)));
                lane_vars.push(Int::new_const(format!("{}_lane_{}", actor_id, t)));
                ax_vars.push(Real::new_const(format!("{}_ax_{}", actor_id, t)));
                ay_vars.push(Real::new_const(format!("{}_ay_{}", actor_id, t)));
            }

            self.positions_x.insert(actor_id.clone(), px_vars);
            self.positions_y.insert(actor_id.clone(), py_vars);
            self.velocities_x.insert(actor_id.clone(), vx_vars);
            self.velocities_y.insert(actor_id.clone(), vy_vars);
            self.lanes.insert(actor_id.clone(), lane_vars);
            self.accelerations_x.insert(actor_id.clone(), ax_vars);
            self.accelerations_y.insert(actor_id.clone(), ay_vars);
        }
    }

    fn encode_kinematics(&mut self, dt: f64) {
        let dt_real = real_from_f64(dt);
        // Half of dt, for the trapezoidal position updates in the shared
        // point-mass step below.
        let half_dt = real_from_f64(dt / 2.0);
        let zero = Real::from_rational(0_i64, 1_i64);

        // `max_lateral_acceleration` is a hard envelope, not a safety metric:
        // it has no `ConstraintMode` of its own and `tests/common/invariants.rs`
        // treats it as unconditional. It bounds the acceleration that
        // actually drives `d_dot`, at every step, not only over lane-change
        // windows.
        let max_ay = real_from_f64(self.spec.max_lateral_acceleration);
        let neg_max_ay = real_from_f64(-self.spec.max_lateral_acceleration);

        for actor in &self.spec.actors {
            let actor_id = &actor.id;
            let is_pedestrian = actor.role == ActorRole::Pedestrian;
            let path = self.expect_path(actor_id);

            // Road width for the pedestrian lateral-containment bound below:
            // a constant of the path, computed once for the whole horizon.
            let road_width = self.lane_graph.cross_section_width(&path.id);

            // The curve speed cap of each curved segment of the path. A path of lines (the
            // straight road) gives no rule.
            for rule in encode_curve_speed_cap(
                &self.positions_x[actor_id],
                &self.velocities_x[actor_id],
                &path.curvature_profile(),
                self.spec.rules.curve_lateral_acceleration,
            ) {
                self.backend.assert(&rule);
            }

            let ax_min_real = real_from_f64(actor.acceleration.min());
            let ax_max_real = real_from_f64(actor.acceleration.max());

            // Bounds run to the horizon inclusive. The trapezoidal position
            // update reads v[t+1], so v[horizon] and — through the velocity
            // chain — a[horizon] appear in the encoding; a bound that stopped
            // at horizon-1 would leave the last extracted acceleration free to
            // be anything at all, which is what the reported `ay` used to be
            // for every vehicle at every step.
            for t in 0..=self.horizon {
                let vx_t = &self.velocities_x[actor_id][t];
                let vy_t = &self.velocities_y[actor_id][t];
                let ax_t = &self.accelerations_x[actor_id][t];
                let ay_t = &self.accelerations_y[actor_id][t];

                if is_pedestrian {
                    // Acceleration clamped to the pedestrian limits on both
                    // axes, plus the linearised speed *octagon*
                    // |s_dot| <= v, |d_dot| <= v, |s_dot| + |d_dot| <= sqrt(2)*v.
                    //
                    // The octagon replaces the quadratic disk
                    // s_dot^2 + d_dot^2 <= v^2 so the encoding stays in QF_LRA
                    // (10-20x faster, and the optimiser works at all), and is
                    // tighter than a plain box, which is over-conservative by
                    // sqrt(2) on the diagonal — a pedestrian crossing
                    // perpendicular to the road, the dominant case in this
                    // corpus, should be able to reach the full 2.0 m/s rather
                    // than being capped at 1.41 m/s to compensate.
                    encode_pedestrian_bounds_step(
                        &self.backend,
                        vx_t,
                        vy_t,
                        ax_t,
                        ay_t,
                        actor,
                        &self.spec.rules,
                    );

                    // `d` bounded to the drivable surface plus the sidewalk
                    // margin, at every step — not only where `OnSidewalk`
                    // happens to pin one instant. Without this, Z3 is free to
                    // place a pedestrian arbitrarily far past the sidewalk
                    // strip everywhere `OnSidewalk` isn't literally asserted.
                    encode_pedestrian_lateral_containment(
                        &self.backend,
                        &self.positions_y[actor_id][t],
                        road_width,
                        &self.spec.rules,
                    );
                } else {
                    self.backend.assert(&ax_t.ge(&ax_min_real));
                    self.backend.assert(&ax_t.le(&ax_max_real));
                    self.backend.assert(&ay_t.ge(&neg_max_ay));
                    self.backend.assert(&ay_t.le(&max_ay));
                }

                // Ego without lane changes never changes lanes (d_dot = 0, and
                // therefore ay = 0 through the chain below).
                if actor.role == ActorRole::Ego && actor.lane_changes.is_empty() {
                    self.backend.assert(&vy_t.eq(&zero));
                }

                if t == self.horizon {
                    continue;
                }

                // One integration step, both axes, for every actor.
                //
                // This is the C2 fix. `d_dot[t+1] = d_dot[t] + ay[t]*dt` used to sit
                // inside an `if role == Pedestrian` branch while the `d`
                // update below it applied to everyone, so for a vehicle
                // nothing connected `ay` to `d_dot`: `max_lateral_acceleration`
                // bounded a variable that constrained nothing, the `ay` in
                // scenario.json and the .xosc was fiction, and `d_dot` sign-flipped
                // step to step (cut_in_left's npc ran 1.28 -> -1.73 -> 1.12 with
                // ay = 0.000 reported throughout). The equations are the same
                // 2D point-mass equations for vehicles and pedestrians alike in
                // this coordinate system, so there is now one copy of them, in
                // `encoders::pedestrian`.
                //
                // With `d_dot` chained the lateral position update is trapezoidal
                // for everyone too — the null space that forced vehicles onto
                // forward Euler (d[t+1] = d[t] for any d_dot[t+1] = -d_dot[t], so a
                // parked vehicle could sawtooth d_dot between +2 and -2 at no
                // cost) is closed by the bounded `ay` behind `d_dot`.
                encode_pedestrian_kinematics_step(
                    &self.backend,
                    &self.positions_x[actor_id][t],
                    &self.positions_x[actor_id][t + 1],
                    &self.positions_y[actor_id][t],
                    &self.positions_y[actor_id][t + 1],
                    vx_t,
                    &self.velocities_x[actor_id][t + 1],
                    vy_t,
                    &self.velocities_y[actor_id][t + 1],
                    ax_t,
                    ay_t,
                    &dt_real,
                    &half_dt,
                );
            }
        }

        // Lane-position coupling with smooth lane change support
        // Use shared utility to collect lane change data
        let lane_changes_data = collect_lane_change_data(&self.spec, self.horizon);

        // Collect actor IDs and roles to avoid borrow checker issues
        let actor_data: Vec<_> = self
            .spec
            .actors
            .iter()
            .filter(|a| a.role != ActorRole::Pedestrian)
            .map(|a| (a.id.clone(), a.role))
            .collect();

        for (actor_id, _role) in actor_data {
            // Check if this actor has lane_changes
            if let Some(changes) = lane_changes_data.get(&actor_id) {
                if changes.is_empty() {
                    // No lane changes: enforce coupling at all time steps
                    for t in 0..=self.horizon {
                        self.encode_stable_lateral_state_at_time(&actor_id, t);
                    }
                } else {
                    // Multiple lane changes: encode phases
                    let first_start = changes[0].start_step;

                    // Before first lane change: enforce lane-position coupling
                    for t in 0..first_start.min(self.horizon) {
                        self.encode_stable_lateral_state_at_time(&actor_id, t);
                    }

                    // Process each lane change and intermediate phases
                    for (i, lc) in changes.iter().enumerate() {
                        // Encode smooth transition for this lane change
                        let encoded = self.encode_smooth_lane_transition(
                            &actor_id,
                            lc.start_step,
                            lc.end_step,
                            lc.direction,
                        );

                        // A window the transition declined to encode is not a
                        // manoeuvre, so its steps belong to the surrounding
                        // stable phase rather than to nobody. Without this the
                        // loops below skip them and they end up with no
                        // lateral constraint at all.
                        if !encoded {
                            for t in lc.start_step..=lc.end_step.min(self.horizon) {
                                self.encode_stable_lateral_state_at_time(&actor_id, t);
                            }
                        }

                        // After this lane change: enforce coupling until next change or end
                        let next_start = if i + 1 < changes.len() {
                            changes[i + 1].start_step
                        } else {
                            self.horizon + 1
                        };

                        for t in (lc.end_step + 1)..next_start.min(self.horizon + 1) {
                            self.encode_stable_lateral_state_at_time(&actor_id, t);
                        }
                    }
                }
            } else {
                // No lane changes: enforce coupling at all time steps
                for t in 0..=self.horizon {
                    self.encode_stable_lateral_state_at_time(&actor_id, t);
                }
            }
        }
    }

    fn encode_initial_conditions(&mut self) {
        // Pedestrians go through the shared point-mass helper
        // (`encode_pedestrian_initial_state`): the same s range, d[0] pinned
        // to a sidewalk (the side opposite the crossing target), s_dot[0] = 0,
        // the `initial_speed:` range, capped by the walking or running limit
        // and signed by the crossing direction, on d_dot[0], and the
        // acceleration range clamped to the pedestrian limits for ax[0].
        // Only ay[0] is left free. The vehicle block below would instead
        // force d_dot[0] = ay[0] = 0 and lock s_dot[0] to the sign of `direction`.
        //
        // Cloned so the `&mut self` calls in the loop do not collide with a
        // borrow of `self.spec`, the same reason the vehicle path collects its
        // fields into a tuple first.
        let pedestrians: Vec<ActorSpec> = self
            .spec
            .actors
            .iter()
            .filter(|a| a.role == ActorRole::Pedestrian)
            .cloned()
            .collect();
        for actor in &pedestrians {
            let actor_id = &actor.id;
            let road_width = self
                .lane_graph
                .cross_section_width(&self.expect_path(actor_id).id);
            let lane_var = &self.lanes[actor_id][0];
            // `try_from` rather than `as`: a lane index is a `usize` and the
            // wrapping cast the rest of this file still uses is a live lint.
            let lane_val = Int::from_i64(i64::try_from(actor.lane).unwrap_or(i64::MAX));
            self.backend.assert(&lane_var.eq(&lane_val));
            encode_pedestrian_initial_state(
                &self.backend,
                &self.positions_x[actor_id],
                &self.positions_y[actor_id],
                &self.velocities_x[actor_id],
                &self.velocities_y[actor_id],
                &self.accelerations_x[actor_id],
                &self.accelerations_y[actor_id],
                actor,
                road_width,
                &self.spec.rules,
            );
            // No lane-position coupling for a pedestrian: it has no lane, and
            // `encode_pedestrian_initial_state` has already placed d[0] on a
            // kerb. Pinning d[0] to the lane centre here (the old behaviour)
            // both put the pedestrian in the middle of the road and, now that
            // the helper starts it on the sidewalk, directly contradicts it.
            // Per-step d has no lane coupling for pedestrians. The lateral
            // containment bound above limits it to the road plus the sidewalk
            // margin, so this was the only step that coupled them at all.
        }

        // Collect all actor data upfront to avoid borrow checker issues
        // (shared with BicycleEncoder via `collect_vehicle_initial_state`).
        for v in collect_vehicle_initial_state(&self.spec) {
            self.encode_actor_initial_state(
                &v.actor_id,
                v.lane,
                v.pos_min,
                v.pos_max,
                v.speed_min,
                v.speed_max,
                v.accel_min,
                v.accel_max,
                v.role,
                v.direction,
            );
        }
    }

    fn encode_velocity_constraints(&mut self) {
        // Velocity direction constraints are handled by encode_lane_velocity_constraints().
        // This trait method is intentionally a no-op for CartesianEncoder.
    }

    fn encode_acceleration_constraints(&mut self) {
        // NOTE: This is a no-op for CartesianEncoder because acceleration constraints
        // are already encoded within encode_kinematics() for each actor at each timestep.
        // BicycleEncoder uses this method to enforce acceleration bounds separately.
    }

    fn extract_actor_trajectory(
        &self,
        model: &Model,
        actor_id: &str,
        role: &str,
    ) -> Result<ActorTrajectory> {
        // Pedestrians go through the shared extractor. The Cartesian variables
        // already are (px, py, vx, vy, ax, ay), so this reads the same values
        // the loop below would; routing it through one function keeps the
        // Bicycle encoder — where the mapping is not the identity — honest.
        let path = self.path(actor_id).ok_or_else(|| {
            ScenarioGenError::ExtractionFailed(format!("actor '{actor_id}' has no path"))
        })?;
        if let Some(actor) = self
            .spec
            .get_actor(actor_id)
            .filter(|a| a.role == ActorRole::Pedestrian)
        {
            return extract_pedestrian_trajectory(
                model,
                actor,
                path,
                &self.positions_x[actor_id],
                &self.positions_y[actor_id],
                &self.velocities_x[actor_id],
                &self.velocities_y[actor_id],
                &self.accelerations_x[actor_id],
                &self.accelerations_y[actor_id],
                &self.lanes[actor_id],
                self.horizon,
                self.spec.time_step,
            );
        }

        let mut trajectory = ActorTrajectory::new(actor_id.to_string(), role.to_string());
        if let Some(actor) = self.spec.get_actor(actor_id) {
            trajectory.dimensions = actor.resolved_dimensions();
        }
        let at_rest = if self.spec.get_actor(actor_id).map_or(1, |a| a.direction) == 1 {
            0.0
        } else {
            std::f64::consts::PI
        };

        for t in 0..=self.horizon {
            let time = t as f64 * self.spec.time_step;

            // The path frame, from the path variables. The accelerations have no path
            // accessor: `accelerations_x` and `accelerations_y` are `s_ddot` and `d_ddot`.
            let s = extract_real(model, self.get_s(actor_id, t))?;
            let d = extract_real(model, self.get_d(actor_id, t))?;
            let s_dot = extract_real(model, self.get_s_dot(actor_id, t))?;
            let d_dot = extract_real(model, self.get_d_dot(actor_id, t))?;
            let s_ddot = extract_real(model, &self.accelerations_x[actor_id][t])?;
            let d_ddot = extract_real(model, &self.accelerations_y[actor_id][t])?;
            let lane = extract_int(model, &self.lanes[actor_id][t])?;
            let relative = velocity_heading(s_dot, d_dot, at_rest);

            // The world state is the path state on the path. On the straight road this map
            // is the identity, bit for bit.
            let (position, velocity, acceleration) =
                path_to_world(path, s, d, s_dot, d_dot, s_ddot, d_ddot);

            let state = State {
                time,
                cartesian: CartesianState {
                    position,
                    velocity,
                    acceleration,
                    lane,
                },
                frenet: Some(FrenetState {
                    path: path.id.clone(),
                    s,
                    d,
                    s_dot,
                    d_dot,
                    s_ddot,
                    d_ddot,
                    heading: world_heading(path, s, d, relative),
                }),
            };

            trajectory.add_state(state);
        }

        Ok(trajectory)
    }

    fn get_s(&self, actor_id: &str, time: usize) -> &Real {
        &self.positions_x[actor_id][time]
    }

    fn get_d(&self, actor_id: &str, time: usize) -> &Real {
        &self.positions_y[actor_id][time]
    }

    fn get_s_dot(&self, actor_id: &str, time: usize) -> &Real {
        &self.velocities_x[actor_id][time]
    }

    fn get_lane_var(&self, actor_id: &str, time: usize) -> &Int {
        &self.lanes[actor_id][time]
    }

    fn get_d_dot(&self, actor_id: &str, time: usize) -> &Real {
        &self.velocities_y[actor_id][time]
    }

    fn encode_lane_velocity_constraints(&mut self) {
        let zero = Real::from_rational(0_i64, 1_i64);

        for actor in &self.spec.actors {
            let actor_id = &actor.id;

            // Skip pedestrians - they don't follow lane-based kinematics
            if actor.role == ActorRole::Pedestrian {
                continue;
            }

            // Use actor's direction (independent of lane direction)
            let direction = actor.direction;

            for t in 0..=self.horizon {
                let vx_t = &self.velocities_x[actor_id][t];

                if direction == 1 {
                    // Forward: s_dot >= 0
                    self.backend.assert(&vx_t.ge(&zero));
                } else {
                    // Backward: s_dot <= 0
                    self.backend.assert(&vx_t.le(&zero));
                }
            }
        }

        // Add lane bounds: 0 <= lane < num_lanes for all actors and time steps, on a path
        // with lanes side by side. On a path with one band, the lane keeps its value.
        let zero_lane = Int::from_i64(0);

        for actor in &self.spec.actors {
            let actor_id = &actor.id;
            let lanes = &self.lanes[actor_id];
            match self.lateral_frame(actor_id) {
                LateralFrame::SideBySide {
                    lanes: num_lanes, ..
                } => {
                    let max_lane = Int::from_i64((num_lanes - 1) as i64);
                    for lane_var in &lanes[..=self.horizon] {
                        self.backend.assert(&lane_var.ge(&zero_lane));
                        self.backend.assert(&lane_var.le(&max_lane));
                    }
                }
                LateralFrame::OneBand { .. } => {
                    for lane_var in &lanes[1..=self.horizon] {
                        self.backend.assert(&lane_var.eq(&lanes[0]));
                    }
                }
            }
        }

        // Add single-lane-jump constraint: |lane[t+1] - lane[t]| <= 1
        // Prevents vehicles from jumping multiple lanes at once
        let one = Int::from_i64(1);
        let neg_one = Int::from_i64(-1);

        for actor in &self.spec.actors {
            if actor.role != ActorRole::Ego || !actor.lane_changes.is_empty() {
                // Apply lane-jump constraint to NPCs and ego with lane changes
                let actor_id = &actor.id;
                for t in 0..self.horizon {
                    let lane_t = &self.lanes[actor_id][t];
                    let lane_t1 = &self.lanes[actor_id][t + 1];
                    let diff = lane_t1 - lane_t;
                    // -1 <= diff <= 1
                    self.backend.assert(&diff.ge(&neg_one));
                    self.backend.assert(&diff.le(&one));
                }
            }
        }
    }

    fn encode_lateral_velocity_bounds(&mut self) {
        // Use realistic lateral velocity bound for vehicles
        // For 3.5m lane change over 3s with dt=0.1s: d_dot ≈ 1.17 m/s (realistic)
        // Setting max to 2.0 m/s (`rules.max_lateral_speed`) allows for smooth lane changes
        let max_vy = self.spec.rules.max_lateral_speed; // m/s
        let max_vy_real = real_from_f64(max_vy);
        let neg_max_vy_real = real_from_f64(-max_vy);

        for actor in &self.spec.actors {
            if actor.role == ActorRole::Pedestrian {
                // A pedestrian crosses on the lateral axis. The pedestrian speed
                // rules set its limit, not the vehicle lateral cap.
                continue;
            }
            if actor.role != ActorRole::Ego || !actor.lane_changes.is_empty() {
                // Apply lateral velocity bounds to NPCs and ego with lane changes
                let actor_id = &actor.id;
                for t in 0..=self.horizon {
                    let vy_t = &self.velocities_y[actor_id][t];
                    self.backend.assert(&vy_t.ge(&neg_max_vy_real));
                    self.backend.assert(&vy_t.le(&max_vy_real));
                }
            }
        }
    }

    fn backend(&self) -> &B {
        &self.backend
    }

    fn backend_mut(&mut self) -> &mut B {
        &mut self.backend
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dsl::types::{
        ActorRole, ActorSpec, LaneChangeConfig, LaneChangeDirection, ValueOrRange,
    };
    use crate::solver::backend::SolverBackend;
    use crate::solver::coordinate_encoder::CoordinateEncoder;
    use crate::test_support::cut_in_left_spec;
    use z3::{Config, SatResult};

    fn create_test_spec() -> ScenarioSpec {
        let mut spec = cut_in_left_spec();
        spec.actors[1].initial_speed = ValueOrRange::Range([10.0, 20.0]);
        spec
    }

    /// Helper to parse a Z3 real AST to f64
    fn eval_real(model: &z3::Model, var: &Real) -> f64 {
        crate::solver::encoder_utils::extract_real(model, var).unwrap()
    }

    /// Helper to parse a Z3 int AST to i64
    fn eval_int(model: &z3::Model, var: &Int) -> i64 {
        crate::solver::encoder_utils::extract_int(model, var).unwrap() as i64
    }

    fn approx_eq(a: f64, b: f64, eps: f64) -> bool {
        (a - b).abs() < eps
    }

    #[test]
    fn test_encode_initial_conditions() {
        let cfg = Config::new();
        z3::with_z3_config(&cfg, || {
            let spec = create_test_spec();
            let backend = SolverBackend::new();
            // CartesianEncoder alone, because the test reads its private variables.
            let mut encoder =
                CartesianEncoder::new(spec.clone(), crate::road::straight_graph(&spec), backend);
            encoder.create_variables(20, &spec);
            encoder.encode_initial_conditions();

            assert_eq!(encoder.backend.check(), SatResult::Sat);
            let model = encoder.backend.get_model().unwrap();

            // Ego at fixed position 50.0
            let ego_px = eval_real(&model, &encoder.positions_x["ego"][0]);
            assert!(approx_eq(ego_px, 50.0, 0.01));

            // Ego speed 15.0
            let ego_vx = eval_real(&model, &encoder.velocities_x["ego"][0]);
            assert!(approx_eq(ego_vx, 15.0, 0.01));

            // Ego lane 1
            let ego_lane = eval_int(&model, &encoder.lanes["ego"][0]);
            assert_eq!(ego_lane, 1);

            // NPC position in [60, 80]
            let npc_px = eval_real(&model, &encoder.positions_x["npc"][0]);
            assert!(npc_px >= 59.99 && npc_px <= 80.01);

            // NPC speed in [10, 20]
            let npc_vx = eval_real(&model, &encoder.velocities_x["npc"][0]);
            assert!(npc_vx >= 9.99 && npc_vx <= 20.01);

            // NPC lane 0
            let npc_lane = eval_int(&model, &encoder.lanes["npc"][0]);
            assert_eq!(npc_lane, 0);
        });
    }

    #[test]
    fn test_encode_kinematics() {
        let cfg = Config::new();
        z3::with_z3_config(&cfg, || {
            let spec = create_test_spec();
            let backend = SolverBackend::new();
            // CartesianEncoder alone, because the test reads its private variables.
            let mut encoder =
                CartesianEncoder::new(spec.clone(), crate::road::straight_graph(&spec), backend);
            encoder.create_variables(20, &spec);
            encoder.encode_initial_conditions();
            encoder.encode_kinematics(0.5);
            encoder.encode_lane_velocity_constraints();

            assert_eq!(encoder.backend.check(), SatResult::Sat);
            let model = encoder.backend.get_model().unwrap();

            let dt = 0.5;
            let px0 = eval_real(&model, &encoder.positions_x["ego"][0]);
            let px1 = eval_real(&model, &encoder.positions_x["ego"][1]);
            let vx0 = eval_real(&model, &encoder.velocities_x["ego"][0]);
            let vx1 = eval_real(&model, &encoder.velocities_x["ego"][1]);
            let ax0 = eval_real(&model, &encoder.accelerations_x["ego"][0]);

            // Velocity is exact: vx[1] = vx[0] + ax[0]*dt.
            assert!(
                approx_eq(vx1, vx0 + ax0 * dt, 1e-9),
                "vx1={vx1} expected={}",
                vx0 + ax0 * dt
            );

            // Position carries the second-order term:
            //   px[1] = px[0] + vx[0]*dt + 0.5*ax[0]*dt^2
            // This is the trapezoidal form, not the forward-Euler
            // `px0 + vx0*dt`: the two differ by 0.5*ax*dt^2 — 0.375 m per
            // step at ax = 3, dt = 0.5 — and the 1e-9 tolerance here is the
            // exactness Z3's rationals actually give.
            let expected_px1 = px0 + vx0 * dt + 0.5 * ax0 * dt * dt;
            assert!(
                approx_eq(px1, expected_px1, 1e-9),
                "px1={px1} expected={expected_px1} (px0={px0}, vx0={vx0}, ax0={ax0})"
            );
            // Equivalently, the trapezoidal form the encoder asserts.
            assert!(
                approx_eq(px1, px0 + (vx0 + vx1) * dt / 2.0, 1e-9),
                "px1={px1} disagrees with the trapezoidal form"
            );

            // The ego is a vehicle, so its lateral update stays forward Euler
            // — see encode_kinematics.
            let py0 = eval_real(&model, &encoder.positions_y["ego"][0]);
            let py1 = eval_real(&model, &encoder.positions_y["ego"][1]);
            let vy0 = eval_real(&model, &encoder.velocities_y["ego"][0]);

            let expected_py1 = py0 + vy0 * dt;
            assert!(
                approx_eq(py1, expected_py1, 1e-9),
                "py1={py1} expected={expected_py1}"
            );
        });
    }

    #[test]
    fn test_lane_velocity_constraints_forward() {
        let cfg = Config::new();
        z3::with_z3_config(&cfg, || {
            let mut spec = create_test_spec();
            spec.actors = vec![ActorSpec {
                id: "fwd".to_string(),
                role: ActorRole::Ego,
                lane: 0,
                position: ValueOrRange::Value(0.0),
                initial_speed: ValueOrRange::Value(10.0),
                acceleration: ValueOrRange::Range([-2.0, 2.0]),
                speed_limits: None,
                direction: 1,
                behavior: HashMap::new(),
                lane_changes: vec![],
                bicycle_params: None,
                dimensions: None,
            }];
            spec.duration = 2.0;
            spec.time_step = 0.5;

            let backend = SolverBackend::new();
            // CartesianEncoder alone, because the test reads its private variables.
            let mut encoder =
                CartesianEncoder::new(spec.clone(), crate::road::straight_graph(&spec), backend);
            let horizon = spec.num_time_steps();
            encoder.create_variables(horizon, &spec);
            encoder.encode_initial_conditions();
            encoder.encode_kinematics(0.5);
            encoder.encode_lane_velocity_constraints();

            assert_eq!(encoder.backend.check(), SatResult::Sat);
            let model = encoder.backend.get_model().unwrap();

            // All vx should be >= 0 for forward actor
            for t in 0..=horizon {
                let vx = eval_real(&model, &encoder.velocities_x["fwd"][t]);
                assert!(vx >= -0.01, "vx[{}]={} should be >= 0", t, vx);
            }

            // Lane should be bounded [0, num_lanes-1]
            for t in 0..=horizon {
                let lane = eval_int(&model, &encoder.lanes["fwd"][t]);
                assert!(lane >= 0 && lane <= 1, "lane[{}]={} out of bounds", t, lane);
            }
        });
    }

    #[test]
    fn test_lane_velocity_constraints_backward() {
        let cfg = Config::new();
        z3::with_z3_config(&cfg, || {
            let mut spec = create_test_spec();
            spec.actors = vec![ActorSpec {
                id: "bwd".to_string(),
                role: ActorRole::Ego,
                lane: 0,
                position: ValueOrRange::Value(100.0),
                initial_speed: ValueOrRange::Value(10.0),
                acceleration: ValueOrRange::Range([-2.0, 2.0]),
                speed_limits: None,
                direction: -1,
                behavior: HashMap::new(),
                lane_changes: vec![],
                bicycle_params: None,
                dimensions: None,
            }];
            spec.duration = 2.0;
            spec.time_step = 0.5;

            let backend = SolverBackend::new();
            // CartesianEncoder alone, because the test reads its private variables.
            let mut encoder =
                CartesianEncoder::new(spec.clone(), crate::road::straight_graph(&spec), backend);
            let horizon = spec.num_time_steps();
            encoder.create_variables(horizon, &spec);
            encoder.encode_initial_conditions();
            encoder.encode_kinematics(0.5);
            encoder.encode_lane_velocity_constraints();

            assert_eq!(encoder.backend.check(), SatResult::Sat);
            let model = encoder.backend.get_model().unwrap();

            // All vx should be <= 0 for backward actor
            for t in 0..=horizon {
                let vx = eval_real(&model, &encoder.velocities_x["bwd"][t]);
                assert!(vx <= 0.01, "vx[{}]={} should be <= 0", t, vx);
            }
        });
    }

    #[test]
    fn test_smooth_lane_transition() {
        let cfg = Config::new();
        z3::with_z3_config(&cfg, || {
            let mut spec = create_test_spec();
            // Single actor with a lane change from lane 0 to lane 1 (Right for direction=1)
            spec.actors = vec![ActorSpec {
                id: "lc".to_string(),
                role: ActorRole::Npc,
                lane: 0,
                position: ValueOrRange::Value(50.0),
                initial_speed: ValueOrRange::Value(15.0),
                acceleration: ValueOrRange::Range([-2.0, 2.0]),
                speed_limits: None,
                direction: 1,
                behavior: HashMap::new(),
                lane_changes: vec![LaneChangeConfig {
                    direction: LaneChangeDirection::Right,
                    start_time: ValueOrRange::Value(1.0),
                    duration: ValueOrRange::Value(3.0),
                }],
                bicycle_params: None,
                dimensions: None,
            }];
            spec.duration = 5.0;
            spec.time_step = 0.5;

            let backend = SolverBackend::new();
            // CartesianEncoder alone, because the test reads its private variables.
            let mut encoder =
                CartesianEncoder::new(spec.clone(), crate::road::straight_graph(&spec), backend);
            let horizon = spec.num_time_steps();
            encoder.create_variables(horizon, &spec);
            encoder.encode_initial_conditions();
            encoder.encode_kinematics(0.5);
            encoder.encode_lane_velocity_constraints();
            encoder.encode_lateral_velocity_bounds();

            assert_eq!(encoder.backend.check(), SatResult::Sat);
            let model = encoder.backend.get_model().unwrap();

            // Before transition (t=0): lane should be 0
            let lane_0 = eval_int(&model, &encoder.lanes["lc"][0]);
            assert_eq!(lane_0, 0, "Source lane should be 0");

            // After transition (start=step2, duration=6 steps, end=step8): lane should be 1
            // start_time=1.0 / dt=0.5 => start_step=2, duration=3.0/0.5=6 => end_step=8
            let lane_end = eval_int(&model, &encoder.lanes["lc"][8]);
            assert_eq!(lane_end, 1, "Target lane should be 1 after transition");

            // During transition, check vy/vx ratio <= LATERAL_VELOCITY_RATIO
            for t in 2..=8 {
                let vx = eval_real(&model, &encoder.velocities_x["lc"][t]);
                let vy = eval_real(&model, &encoder.velocities_y["lc"][t]);
                if vx.abs() > 0.1 {
                    let ratio = vy.abs() / vx.abs();
                    assert!(
                        ratio <= 0.16,
                        "vy/vx ratio at t={} is {} (vy={}, vx={})",
                        t,
                        ratio,
                        vy,
                        vx
                    );
                }
            }
        });
    }

    #[test]
    fn test_extract_actor_trajectory() {
        let cfg = Config::new();
        z3::with_z3_config(&cfg, || {
            let mut spec = create_test_spec();
            spec.actors = vec![ActorSpec {
                id: "ego".to_string(),
                role: ActorRole::Ego,
                lane: 0,
                position: ValueOrRange::Value(0.0),
                initial_speed: ValueOrRange::Value(10.0),
                acceleration: ValueOrRange::Range([0.0, 0.0]),
                speed_limits: None,
                direction: 1,
                behavior: HashMap::new(),
                lane_changes: vec![],
                bicycle_params: None,
                dimensions: None,
            }];
            spec.duration = 3.0;
            spec.time_step = 0.5;

            let backend = SolverBackend::new();
            // CartesianEncoder alone, because the test reads its private variables.
            let mut encoder =
                CartesianEncoder::new(spec.clone(), crate::road::straight_graph(&spec), backend);
            let horizon = spec.num_time_steps();
            encoder.create_variables(horizon, &spec);
            encoder.encode_initial_conditions();
            encoder.encode_kinematics(0.5);
            encoder.encode_lane_velocity_constraints();

            assert_eq!(encoder.backend.check(), SatResult::Sat);
            let model = encoder.backend.get_model().unwrap();

            let trajectory = encoder
                .extract_actor_trajectory(&model, "ego", "ego")
                .unwrap();

            // Should have horizon+1 states
            assert_eq!(trajectory.states.len(), horizon + 1);

            // Positions should be monotonically increasing for forward actor
            for i in 1..trajectory.states.len() {
                let prev_px = trajectory.states[i - 1].cartesian.position.x;
                let curr_px = trajectory.states[i].cartesian.position.x;
                assert!(
                    curr_px >= prev_px - 0.01,
                    "Position not monotonic: px[{}]={} < px[{}]={}",
                    i,
                    curr_px,
                    i - 1,
                    prev_px
                );
            }

            // Lane values should be valid
            for state in &trajectory.states {
                assert!(state.cartesian.lane <= 1);
            }
        });
    }

    /// The default T-junction: lanes of `W` m, a corner of 2 m and arms of `ARM` m. The
    /// `left_turn` path is the stem line on `s ∈ [0, ARM]`, a quarter arc of radius
    /// `1.5·W + 2 = 7.25` m, and the north line.
    const W: f64 = 3.5;
    const ARM: f64 = 50.0;
    const RADIUS: f64 = 1.5 * W + 2.0;

    /// A solved encoder with one ego on the `left_turn` path, with no lane change. Each
    /// step is 0.5 s. The scenario models do not put an actor on a junction path yet, so
    /// the test sets the path of the ego.
    fn solve_on_left_turn(
        position: f64,
        speed: f64,
        duration: f64,
    ) -> (CartesianEncoder<SolverBackend>, SatResult) {
        let mut spec = create_test_spec();
        spec.road = Some(crate::dsl::types::RoadSpec::TJunction(
            crate::dsl::types::TJunctionSpec {
                lane_width: W,
                corner: 2.0,
                arm_length: ARM,
            },
        ));
        spec.actors = vec![ActorSpec {
            id: "ego".to_string(),
            role: ActorRole::Ego,
            lane: 0,
            position: ValueOrRange::Value(position),
            initial_speed: ValueOrRange::Value(speed),
            acceleration: ValueOrRange::Range([-1.0, 1.0]),
            speed_limits: None,
            direction: 1,
            behavior: HashMap::new(),
            lane_changes: vec![],
            bicycle_params: None,
            dimensions: None,
        }];
        spec.duration = duration;
        spec.time_step = 0.5;
        let graph = crate::road::lane_graph(&spec).expect("the T-junction compiles");
        let left_turn = graph.path("left_turn").expect("left-turn path").clone();
        let mut encoder = CartesianEncoder::new(spec.clone(), graph, SolverBackend::new());
        encoder.paths.insert("ego".to_string(), left_turn);
        encoder.create_variables(spec.num_time_steps(), &spec);
        encoder.encode_initial_conditions();
        encoder.encode_kinematics(spec.time_step);
        encoder.encode_lane_velocity_constraints();
        encoder.encode_lateral_velocity_bounds();
        let result = encoder.backend.check();
        (encoder, result)
    }

    /// An ego that drives from the stem, over the arc, onto the north line: each extracted
    /// world state is its path state mapped by the path (the `PathFrame` comparison), `d`
    /// stays on the centre of the one band, and the lane keeps its value. The last state is
    /// on the north line, at the world `x = W/2`, with the heading +90°.
    #[test]
    fn test_left_turn_world_state_is_the_path_state_on_the_curve() {
        let cfg = Config::new();
        z3::with_z3_config(&cfg, || {
            let (encoder, result) = solve_on_left_turn(45.0, 4.0, 5.0);
            assert_eq!(result, SatResult::Sat);
            let model = encoder.backend.get_model().unwrap();
            let trajectory = encoder
                .extract_actor_trajectory(&model, "ego", "ego")
                .unwrap();
            let path = encoder
                .lane_graph
                .path("left_turn")
                .expect("left-turn path");
            let arc_end = ARM + RADIUS * std::f64::consts::FRAC_PI_2;

            let lane = trajectory.states[0].cartesian.lane;
            for st in &trajectory.states {
                let f = st.frenet.as_ref().expect("path frame");
                assert_eq!(f.path, "left_turn");
                let (p, v, a) = path_to_world(path, f.s, f.d, f.s_dot, f.d_dot, f.s_ddot, f.d_ddot);
                let (cp, cv, ca) = (
                    &st.cartesian.position,
                    &st.cartesian.velocity,
                    &st.cartesian.acceleration,
                );
                let pairs = [
                    ("x", cp.x, p.x),
                    ("y", cp.y, p.y),
                    ("vx", cv.vx, v.vx),
                    ("vy", cv.vy, v.vy),
                    ("ax", ca.ax, a.ax),
                    ("ay", ca.ay, a.ay),
                ];
                for (name, got, want) in pairs {
                    assert!(
                        (got - want).abs() <= 1e-6,
                        "t={}: {name} = {got}, the path frame (s={}, d={}) maps to {want}",
                        st.time,
                        f.s,
                        f.d
                    );
                }
                assert!(
                    f.d.abs() <= 1e-9,
                    "t={}: d = {} off the band centre",
                    st.time,
                    f.d
                );
                assert_eq!(st.cartesian.lane, lane, "t={}: the lane changed", st.time);
            }

            let last = trajectory.states.last().unwrap();
            let s_last = last.frenet.as_ref().unwrap().s;
            assert!(
                s_last > arc_end,
                "the ego ends at s = {s_last}, before the arc end"
            );
            assert!(
                (last.cartesian.position.x - W / 2.0).abs() <= 1e-6,
                "on the north line x = W/2, got {}",
                last.cartesian.position.x
            );
            let heading = last.frenet.as_ref().unwrap().heading;
            assert!(
                (heading - std::f64::consts::FRAC_PI_2).abs() <= 1e-6,
                "on the north line the heading is +90°, got {heading}"
            );
        });
    }

    /// The curve speed cap on the arc of `left_turn` is `sqrt(a_lat · R)`, with `a_lat` the
    /// `rules.curve_lateral_acceleration` of the spec (default 3 m/s², a cap of about
    /// 4.66 m/s). An ego that starts on the arc above the cap is unsat; below the cap it is
    /// sat.
    #[test]
    fn test_left_turn_speed_on_the_arc_is_capped() {
        let cfg = Config::new();
        z3::with_z3_config(&cfg, || {
            let cap = (create_test_spec().rules.curve_lateral_acceleration * RADIUS).sqrt();
            // (what, speed at s = ARM + 2 on the arc, expected)
            let rows = [
                ("above the cap", cap + 0.5, SatResult::Unsat),
                ("below the cap", cap - 0.5, SatResult::Sat),
            ];
            for (what, speed, expected) in rows {
                let (_, result) = solve_on_left_turn(ARM + 2.0, speed, 1.0);
                assert_eq!(result, expected, "{what}: speed {speed}, cap {cap}");
            }
        });
    }
}
