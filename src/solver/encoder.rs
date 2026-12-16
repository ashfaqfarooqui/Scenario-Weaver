//! Z3 constraint encoder
//!
//! `GenericEncoder` is a delegating façade over the coordinate-specific encoders
//! (`CartesianEncoder`/`BicycleEncoder`, via the `CoordinateEncoder` trait): variable
//! creation, kinematics, and the coordinate-specific constraints all go through it. This
//! file also keeps a handful of items shared by more than one of the modules split
//! out of it — the pair guards `pair_frame` and `same_lane_guard`, and the
//! `METRIC_TOL`/`TTC_CLOSING_SPEED_EPSILON` tolerances the encoder,
//! `src/ltl/encode.rs` and `src/scenario/metrics.rs` all have to agree on. The measures
//! (gap, closing speed, TTC, speed) are in `src/solver/measures.rs`.

use std::collections::BTreeMap;

use z3::ast::{Bool, Int, Real};
use z3::SatResult;

use crate::dsl::types::{CoordinateSystem, ScenarioSpec};
use crate::road::{LaneGraph, PairRelation, PathId};
use crate::solver::backend::{SolverBackend, Z3Backend};
use crate::solver::coordinate_encoder::CoordinateEncoder;
use crate::solver::encoder_utils::{encode_same_lane_constraint, real_from_f64};
use crate::solver::encoders::bicycle::BicycleEncoder;
use crate::solver::encoders::cartesian::CartesianEncoder;
/// Width, in metres, of the sidewalk strip on either side of the drivable road surface.
///
/// The settle band of the pedestrian crossing and `encode_pedestrian_lateral_containment` use this strip,
/// and `src/scenario/xodr_exporter.rs` emits a matching `LaneType::Sidewalk`
/// of this width so the two agree. 2.0 m is a conventional urban sidewalk width and
/// comfortably covers the corpus's measured excursions (pedestrian_running/pedestrian_crossing
/// ~2.0 m; pedestrian_wide_road ~0.44 m).
// Not API: `pub` and hidden only for the test oracle. Users:
// `tests/common/invariants.rs` (`check_containment`, `check_pedestrian_crossing_liveness`)
// and `tests/pedestrian_physics_test.rs` (`test_pedestrian_arrives_and_settles_on_the_far_kerb`,
// `test_hesitate_walking_mode_pauses_inside_the_window`).
#[doc(hidden)]
pub const SIDEWALK_WIDTH: f64 = 2.0;

/// The path of each actor of `spec`, by actor id. The scenario model of the spec gives the
/// paths (`ScenarioModel::actor_paths`).
pub(crate) fn actor_paths(spec: &ScenarioSpec) -> BTreeMap<String, PathId> {
    spec.scenario_type.get_model().actor_paths(spec)
}

/// Trait providing read-only access to Z3 variables for scenario-specific constraints.
///
/// This abstraction allows scenario models to work with any backend (Solver or Optimizer)
/// without being tied to a concrete encoder type.
pub(crate) trait EncoderAccessor {
    /// The lane graph of the road, compiled once for the whole solve
    fn road_graph(&self) -> &LaneGraph;
    /// The id of the path in [`Self::road_graph`] that the actor drives on
    fn actor_path(&self, actor_id: &str) -> &str;
    /// Get lane variable for an actor at a given time step
    fn get_lane_var(&self, actor_id: &str, time: usize) -> &Int;
    /// Get the path position `s` (distance along the path reference line)
    fn get_s(&self, actor_id: &str, time: usize) -> &Real;
    /// Get the path offset `d` (lateral offset from the path reference line)
    fn get_d(&self, actor_id: &str, time: usize) -> &Real;
    /// Get the rate of change `s_dot` of the path position
    fn get_s_dot(&self, actor_id: &str, time: usize) -> &Real;
    /// Get the rate of change `d_dot` of the path offset
    fn get_d_dot(&self, actor_id: &str, time: usize) -> &Real;
}

impl<B: Z3Backend + 'static> EncoderAccessor for GenericEncoder<B> {
    fn road_graph(&self) -> &LaneGraph {
        &self.lane_graph
    }
    fn actor_path(&self, actor_id: &str) -> &str {
        &self.actor_paths[actor_id]
    }
    fn get_lane_var(&self, actor_id: &str, time: usize) -> &Int {
        self.coord_encoder.get_lane_var(actor_id, time)
    }
    fn get_s(&self, actor_id: &str, time: usize) -> &Real {
        self.coord_encoder.get_s(actor_id, time)
    }
    fn get_d(&self, actor_id: &str, time: usize) -> &Real {
        self.coord_encoder.get_d(actor_id, time)
    }
    fn get_s_dot(&self, actor_id: &str, time: usize) -> &Real {
        self.coord_encoder.get_s_dot(actor_id, time)
    }
    fn get_d_dot(&self, actor_id: &str, time: usize) -> &Real {
        self.coord_encoder.get_d_dot(actor_id, time)
    }
}

/// Z3 SMT encoder for scenario constraints (generic over backend)
///
/// A thin facade that dispatches to coordinate-specific encoders
/// (CartesianEncoder or BicycleEncoder) via the CoordinateEncoder trait.
///
/// Works with either `SolverBackend` (SAT checking) or `OptimizerBackend`
/// (optimization objectives). The type alias `Z3Encoder = GenericEncoder<SolverBackend>`
/// is provided for the common SAT-solving case.
///
/// Supports both Cartesian (x, y) and Bicycle (x, y, θ, v) coordinate systems.
///
/// Note: In Z3 0.19, the context is managed internally and is implicit
/// within the `with_z3_config()` callback scope.
pub struct GenericEncoder<B: Z3Backend> {
    /// Coordinate-specific encoder (Cartesian or Bicycle)
    pub(crate) coord_encoder: Box<dyn CoordinateEncoder<B>>,

    /// Original scenario specification
    pub(crate) spec: ScenarioSpec,

    /// Lane graph of the road, compiled once from the spec
    pub(crate) lane_graph: LaneGraph,

    /// The path in `lane_graph` of each actor, from [`actor_paths`]
    actor_paths: BTreeMap<String, PathId>,

    /// Number of time steps in the scenario
    pub(crate) horizon: usize,
}

/// Type alias for backward compatibility - uses Solver backend
pub type Z3Encoder = GenericEncoder<SolverBackend>;

impl<B: Z3Backend + 'static> GenericEncoder<B> {
    /// Create a new encoder with a specific backend
    ///
    /// Dispatches to the appropriate coordinate-specific encoder based on the
    /// coordinate system specified in the scenario spec.
    ///
    /// Note: This must be called within a `z3::with_z3_config()` callback.
    ///
    /// # Panics
    /// If the road of `spec` does not compile. `ScenarioSpec::validate` rejects such a spec,
    /// and generation validates the spec before it makes an encoder.
    pub fn with_backend(spec: ScenarioSpec, backend: B) -> Self {
        let horizon = spec.num_time_steps();
        let road = crate::road::lane_graph(&spec)
            .unwrap_or_else(|e| panic!("a validated spec has a road that compiles: {e}"));

        // Dispatch to appropriate encoder based on coordinate system
        let coord_encoder: Box<dyn CoordinateEncoder<B>> = match spec.coordinate_system {
            CoordinateSystem::Cartesian => {
                Box::new(CartesianEncoder::new(spec.clone(), road.clone(), backend))
            }
            CoordinateSystem::Bicycle => {
                Box::new(BicycleEncoder::new(spec.clone(), road.clone(), backend))
            }
        };

        let actor_paths = actor_paths(&spec);
        Self {
            coord_encoder,
            spec,
            lane_graph: road,
            actor_paths,
            horizon,
        }
    }

    /// Get the time horizon
    #[cfg(test)]
    pub fn horizon(&self) -> usize {
        self.horizon
    }
}

impl Z3Encoder {
    /// Create a new Z3 encoder for the given specification (backward compatible)
    ///
    /// Note: This must be called within a `z3::with_z3_config()` callback.
    pub fn new(spec: ScenarioSpec) -> Self {
        Self::with_backend(spec, SolverBackend::new())
    }
}

impl<B: Z3Backend + 'static> GenericEncoder<B> {
    /// Encode scenario-specific Z3 constraints
    ///
    /// This calls the trait method to allow scenarios to add custom Z3 assertions
    /// beyond the standard LTL and safety encodings.
    pub fn encode_scenario_specific_constraints(
        &self,
        model: &dyn crate::scenarios::ScenarioModel,
    ) -> crate::error::Result<()> {
        model.add_z3_constraints(&self.spec, self, self.coord_encoder.backend(), self.horizon)
    }

    /// Create all Z3 variables for the scenario
    ///
    /// Delegates to the coordinate-specific encoder.
    pub fn create_variables(&mut self) {
        self.coord_encoder
            .create_variables(self.horizon, &self.spec);
    }

    /// Encode initial conditions from the DSL specification
    pub fn encode_initial_conditions(&mut self) {
        self.coord_encoder.encode_initial_conditions();
    }

    /// Encode kinematic constraints with acceleration support
    pub fn encode_kinematics(&mut self) {
        self.coord_encoder.encode_kinematics(self.spec.time_step);
    }

    /// Encode speed upper bounds for all actors
    pub fn encode_velocity_constraints(&mut self) {
        self.coord_encoder.encode_velocity_constraints();
    }

    /// Encode lane-based velocity constraints, plus the forward-progress floor
    /// and the opt-in per-actor `speed_limits`.
    pub fn encode_lane_velocity_constraints(&mut self) {
        self.coord_encoder.encode_lane_velocity_constraints();
        self.encode_forward_progress();
        self.encode_speed_limits();
        self.encode_path_extent();
    }

    /// Require every vehicle to actually traverse the scenario.
    ///
    /// The coordinate encoders assert only a sign condition on the speed along the
    /// path (`s_dot >= 0`) and `min_velocity` defaults to
    /// `ConstraintMode::Ignore`, so without this, "everybody stops" would be a
    /// legal answer to every specification — and a very attractive one, because a
    /// pair of parked cars satisfies every distance and TTC threshold
    /// trivially. Without it, on `cut_in_left` both vehicles could come to a dead
    /// stop 98 m apart and the result would still be emitted with
    /// `all_constraints_satisfied: true`; on all three pedestrian examples the
    /// only vehicle would stand still for a majority of the horizon.
    ///
    /// The constraint is on net displacement over the whole horizon:
    ///
    /// ```text
    /// s[horizon] - s[0]  >=  f * v_declared_min * duration
    /// ```
    ///
    /// One inequality per vehicle, `f * v * T` a compile-time constant, so it
    /// is a single linear bound that propagates rather than a case split.
    ///
    /// Displacement rather than a per-step speed floor, deliberately: braking
    /// hard — to a standstill, briefly — is legitimate driving, and is the
    /// whole point of a scenario with a pedestrian in the road. What is not
    /// legitimate is standing still for most of the scenario. A per-step floor
    /// would forbid the first to prevent the second.
    ///
    /// Pedestrians are excluded: they cross the road, so their longitudinal
    /// displacement is near zero by design, and `PEDESTRIAN_*` already bounds
    /// their speed on both axes.
    ///
    /// The base speed of both floors is `speed_limits.min()` when the actor sets
    /// `speed_limits`, else `initial_speed.min()`. The start range
    /// can be higher than the floor that the author gives. For example,
    /// `initial_speed: [8, 10]` and `speed_limits: [2, 15]` would require a mean speed
    /// and a final speed of 4 m/s, but the author permits 2 m/s. With `speed_limits`,
    /// the two floors are 1 m/s. The per-step floor `min` of
    /// [`Self::encode_speed_limits`] already gives both, so the two floors do not
    /// change the set of solutions. They stay because they make the solve faster:
    /// without them, `head_on_near_miss_bicycle` is 8x slower (1.8 s to 14.6 s).
    ///
    /// A second, narrower floor applies alongside the displacement one: the
    /// longitudinal speed at the *final* step must be back up to
    /// `TERMINAL_SPEED_FRACTION` of the actor's declared initial speed. The
    /// displacement floor alone only bounds an average over the horizon, and
    /// the cheapest way to satisfy an average is a monotone decay to zero —
    /// which is exactly the solution Z3 was finding: an oncoming vehicle that
    /// coasts to a dead stop and stays there is not a near miss, however
    /// satisfiable it is. Bounding only the terminal step (not every step)
    /// leaves interior steps free to dip to zero and recover, so a genuine
    /// emergency stop for a pedestrian in the road remains legal — it is a dip,
    /// not an ending state. Both bounds are one linear inequality per actor
    /// against a compile-time constant, so this stays in QF_LRA.
    ///
    /// The terminal floor is narrowed to the actors that can meet it. "A dip,
    /// not an ending state" covers a stop in the middle of the horizon and says
    /// nothing about a stop *at* it, and a spec can demand exactly that: with
    /// `initial_speed: 20.0` and `acceleration: [-5.0, -1.9]` the declared band forces
    /// the actor to shed at least 1.9 m/s² at every step, so it reaches the
    /// horizon at 1 m/s at the very fastest — a braking manoeuvre that ends at
    /// rest, which is the whole scenario. The displacement floor accepts it
    /// (braking at the declared -1.9 m/s² covers 105 m against the 100 m it
    /// requires, and the shipped trajectory rides that floor exactly); the
    /// terminal floor, which wants 10 m/s, made it UNSAT on its own. So the
    /// terminal bound is emitted only when
    /// `speed.max() + acceleration.max() * duration >= TERMINAL_SPEED_FRACTION *
    /// speed.min()`, i.e. only when the actor's declared dynamics can reach it.
    /// Nothing is relaxed for an actor
    /// that *could* hold its speed and simply chose not to; the terminal floor
    /// still applies to that case.
    fn encode_forward_progress(&mut self) {
        use crate::dsl::types::ActorRole;

        let forward_progress_fraction = self.spec.rules.forward_progress_fraction;
        let terminal_speed_fraction = self.spec.rules.terminal_speed_fraction;

        let duration = self.spec.duration;
        let horizon = self.horizon;

        let bounds: Vec<(String, f64, Option<f64>)> = self
            .spec
            .actors
            .iter()
            .filter(|a| a.role != ActorRole::Pedestrian)
            .filter_map(|a| {
                // `speed_limits.min()` holds at every step, so it replaces the start
                // range as the base speed of both floors.
                let floor_speed = a
                    .speed_limits
                    .as_ref()
                    .map_or_else(|| a.initial_speed.min(), |limits| limits.min());
                let displacement_required = forward_progress_fraction * floor_speed * duration;

                // The terminal-speed floor is asserted only where the
                // actor's own declared dynamics can actually meet it. The
                // velocity chain is `v[t+1] = v[t] + a[t]*dt` with
                // `a[t]` in the declared band at every step, so the fastest
                // the actor can be travelling along its path at the horizon is
                // `speed.max() + a_along_max * duration` — the same envelope
                // `BicycleEncoder::reachable_speed_span` already computes for
                // its speed buckets. When a spec pins the band strictly
                // negative (`acceleration: [-5.0, -1.9]` — a declared braking
                // manoeuvre), that ceiling is below the floor and the floor
                // is unsatisfiable *by construction*: it makes the spec UNSAT
                // on its own, whatever else the scenario says. That is not a
                // near-miss being rejected, it is a bound contradicting the
                // dynamics the user declared, so it is not asserted at all.
                //
                // Both coordinate systems bound the acceleration along the path of the
                // actor, and the path points in its direction of travel. Thus
                // the largest acceleration along the path is `acceleration.max()`.
                let terminal_speed_required = terminal_speed_fraction * floor_speed;
                let terminal_speed_reachable =
                    a.initial_speed.max() + a.acceleration.max() * duration;
                let terminal_bound = (terminal_speed_reachable >= terminal_speed_required)
                    .then_some(terminal_speed_required);

                (floor_speed > 0.0).then(|| (a.id.clone(), displacement_required, terminal_bound))
            })
            .collect();

        for (actor_id, displacement_required, terminal_speed_required) in bounds {
            let start = self.get_s(&actor_id, 0).clone();
            let end = self.get_s(&actor_id, horizon).clone();
            let travelled = &end - &start;
            let displacement_bound = real_from_f64(displacement_required);
            let displacement_constraint = travelled.ge(&displacement_bound);
            self.coord_encoder
                .backend_mut()
                .assert(&displacement_constraint);

            let Some(terminal_speed_required) = terminal_speed_required else {
                continue;
            };
            let final_vel = self.get_s_dot(&actor_id, horizon).clone();
            let terminal_bound = real_from_f64(terminal_speed_required);
            let terminal_constraint = final_vel.ge(&terminal_bound);
            self.coord_encoder
                .backend_mut()
                .assert(&terminal_constraint);
        }
    }

    /// Hold each actor that sets `speed_limits: [min, max]` inside that range at every
    /// step, from `t = 0` to the horizon.
    ///
    /// `initial_speed` bounds only `v[0]`. `encode_forward_progress` above bounds the
    /// mean speed over the horizon and the speed at the last step. Nothing else bounds
    /// the steps between them, so the solver can give a vehicle that leaves the speed
    /// range of the author. For an actor with `speed_limits`, the two bounds above
    /// read `min` and follow from the per-step floor below. Each step gets two linear
    /// bounds:
    ///
    /// ```text
    /// s_dot[t]  >=  min
    /// s_dot[t]  <=  max
    /// ```
    ///
    /// Both bounds are constants, so this is a pair of linear
    /// bounds for each actor and step: QF_LRA, the same as the two floors above.
    ///
    /// The key is opt-in for each actor. A per-step floor on all actors is what
    /// `encode_forward_progress` does not do: a vehicle that brakes to a stop for a
    /// pedestrian is correct driving. The author tells which vehicles are traffic that
    /// holds a speed and which vehicle is under test.
    ///
    /// `get_s_dot` is the speed along the path in both coordinate systems (Cartesian
    /// `vx`, the bicycle model's `speed_v`). The path points in the direction of travel,
    /// thus the bound has no sign.
    ///
    /// Pedestrians are not included, and `ScenarioSpec::validate` rejects the key on
    /// one. The speed of a pedestrian is its crossing speed `vy`, and its `vx` is zero,
    /// so an along-track range is UNSAT.
    fn encode_speed_limits(&mut self) {
        use crate::dsl::types::ActorRole;

        let horizon = self.horizon;
        let bounds: Vec<(String, f64, f64)> = self
            .spec
            .actors
            .iter()
            .filter(|a| a.role != ActorRole::Pedestrian)
            .filter_map(|a| {
                let limits = a.speed_limits.as_ref()?;
                Some((a.id.clone(), limits.min(), limits.max()))
            })
            .collect();

        for (actor_id, floor, ceiling) in bounds {
            let (lower, upper) = (real_from_f64(floor), real_from_f64(ceiling));
            for t in 0..=horizon {
                let vel = self.get_s_dot(&actor_id, t).clone();
                let lower_constraint = vel.ge(&lower);
                let upper_constraint = vel.le(&upper);
                self.coord_encoder.backend_mut().assert(&lower_constraint);
                self.coord_encoder.backend_mut().assert(&upper_constraint);
            }
        }
    }

    /// Keep every vehicle on its path: `s <= length` at the last step.
    ///
    /// The kinematic chain gives `s[t+1]` from `s[t]` and the speed. Nothing else bounds
    /// `s` from above, so a fast actor can drive past the end of its path. The export
    /// then writes a position that the path does not have, and esmini stops the actor at
    /// the road end (F-SWP33-5: `s = 112.44` on a path of 111 m, 1.438 m of error). The
    /// length of the path is the sum of its segments (`Path::length`); on the straight
    /// road it is `road_length`.
    ///
    /// The bound is one constant for each vehicle, thus the problem stays in QF_LRA. It is
    /// on the last step only: `s_dot >= 0` at every step makes `s` non-decreasing, thus
    /// the last step has the largest `s`. The floor `s >= 0` follows from the start
    /// position.
    ///
    /// Pedestrians are not included. They cross the road, and their `s` stays near the
    /// start (the same reason as in [`Self::encode_forward_progress`]).
    fn encode_path_extent(&mut self) {
        use crate::dsl::types::ActorRole;

        let bounds: Vec<(String, f64)> = self
            .spec
            .actors
            .iter()
            .filter(|a| a.role != ActorRole::Pedestrian)
            .filter_map(|a| {
                let path = self.lane_graph.path(self.actor_paths.get(&a.id)?)?;
                Some((a.id.clone(), path.length()))
            })
            .collect();

        for (actor_id, length) in bounds {
            let end = self.get_s(&actor_id, self.horizon).clone();
            let constraint = end.le(real_from_f64(length));
            self.coord_encoder.backend_mut().assert(&constraint);
        }
    }

    /// Encode lateral velocity bounds for realistic lane changes
    pub fn encode_lateral_velocity_bounds(&mut self) {
        self.coord_encoder.encode_lateral_velocity_bounds();
    }

    /// Check if the constraints are satisfiable (for testing)
    pub fn check(&self) -> SatResult {
        self.coord_encoder.backend().check()
    }

    /// Get the Z3 model (for testing)
    pub fn get_model(&self) -> Option<z3::Model> {
        self.coord_encoder.backend().get_model()
    }

    // === Variable Accessor Methods ===
    // These provide access to Z3 variables for scenario-specific constraints

    /// Get the path position `s` (distance along the path reference line) for an actor at a given time
    pub fn get_s(&self, actor_id: &str, time: usize) -> &Real {
        self.coord_encoder.get_s(actor_id, time)
    }

    /// Get the path offset `d` (lateral offset from the path reference line) for an actor at a given time
    pub fn get_d(&self, actor_id: &str, time: usize) -> &Real {
        self.coord_encoder.get_d(actor_id, time)
    }

    /// Get the rate of change `s_dot` of the path position for an actor at a given time
    pub fn get_s_dot(&self, actor_id: &str, time: usize) -> &Real {
        self.coord_encoder.get_s_dot(actor_id, time)
    }

    /// Get the rate of change `d_dot` of the path offset for an actor at a given time
    pub fn get_d_dot(&self, actor_id: &str, time: usize) -> &Real {
        self.coord_encoder.get_d_dot(actor_id, time)
    }

    // === Coordinate-specific accessors (for multi_solve.rs blocking clauses) ===

    /// Get Cartesian y position (maps to lateral position)
    pub fn get_position_y(&self, actor_id: &str, time: usize) -> &Real {
        self.get_d(actor_id, time)
    }

    /// Get Cartesian y velocity (maps to lateral velocity)
    pub fn get_velocity_y(&self, actor_id: &str, time: usize) -> &Real {
        self.get_d_dot(actor_id, time)
    }

    /// Assert a constraint directly to the backend
    pub fn assert_constraint(&mut self, constraint: &Bool) {
        self.coord_encoder.backend_mut().assert(constraint);
    }

    // === LTL Encoding ===

    /// Encode LTL formula into Z3 constraints using bounded model checking
    ///
    /// This is the core of Phase 7. We expand temporal operators over the
    /// finite time horizon, converting them into Boolean combinations of
    /// propositions at different time steps.
    pub fn encode_ltl(&mut self, formula: &crate::ltl::formula::LTLFormula) {
        // Encode the formula starting at time 0, with full horizon
        let constraint =
            crate::ltl::encode::encode_ltl_bounded(self, &self.spec, formula, 0, self.horizon);
        self.coord_encoder.backend_mut().assert(&constraint);
    }
}

/// The static part of the guard of a pair atom: how the frames of actors `a` and `b` map onto
/// one frame. [`pair_frame`] reads it from the pair relation of their paths.
///
/// [`PairFrame::s`], [`PairFrame::s_dot`] and [`PairFrame::d`] give the values of `a` and `b`
/// on one frame, in the direction of travel of `a`:
///
/// - `Parallel` and `Merge`: the frame of `b`. `s_a` becomes `s_a + offset`. The two paths go
///   in one direction, thus this frame is the frame of `a` with an offset. `s_dot` and `d` do
///   not change.
/// - `Opposing`: the frame of `a`. `s_b` becomes `length - s_b`, `s_dot_b` becomes `-s_dot_b`
///   and `d_b` becomes `-d_b`. The two reference lines are on `y = 0`, so the map of `d` has no
///   offset.
///
/// Two actors on one path of the straight road are `Parallel { offset: 0 }`. For that frame
/// the three maps and [`PairFrame::and`] give their input back and add no term to the Z3
/// input.
pub(crate) enum PairFrame {
    /// One shared frame at each step: `s_b = s_a + offset`.
    Parallel { offset: f64 },
    /// A shared frame only after the merge point: `s_b = s_a + offset` when `after` holds.
    Merge { offset: f64, after: Bool },
    /// One shared frame at each step, in opposite directions: `s_b = length - s_a`.
    Opposing { length: f64 },
    /// No shared frame (`Crossing`, `None`). Each pair guard is `false`.
    Disjoint,
}

impl PairFrame {
    /// `(s_a, s_b)` on one frame: `(s_a + offset, s_b)` on `Parallel` and `Merge`,
    /// `(s_a, length - s_b)` on `Opposing`. On `Disjoint`, `(s_a, s_b)`, because each guard is
    /// `false` there.
    pub(crate) fn s(&self, s_a: &Real, s_b: &Real) -> (Real, Real) {
        match self {
            PairFrame::Parallel { offset } | PairFrame::Merge { offset, .. } if *offset != 0.0 => {
                (s_a + real_from_f64(*offset), s_b.clone())
            }
            PairFrame::Opposing { length } => (s_a.clone(), real_from_f64(*length) - s_b),
            _ => (s_a.clone(), s_b.clone()),
        }
    }

    /// `(s_dot_a, s_dot_b)` on one frame: `(s_dot_a, -s_dot_b)` on `Opposing`, unchanged on
    /// the other frames.
    pub(crate) fn s_dot(&self, s_dot_a: &Real, s_dot_b: &Real) -> (Real, Real) {
        self.mirror_b(s_dot_a, s_dot_b)
    }

    /// `(d_a, d_b)` on one frame: `(d_a, -d_b)` on `Opposing`, unchanged on the other frames.
    pub(crate) fn d(&self, d_a: &Real, d_b: &Real) -> (Real, Real) {
        self.mirror_b(d_a, d_b)
    }

    /// `(a, -b)` on `Opposing`, `(a, b)` on the other frames.
    fn mirror_b(&self, a: &Real, b: &Real) -> (Real, Real) {
        match self {
            PairFrame::Opposing { .. } => (a.clone(), -b),
            PairFrame::Parallel { .. } | PairFrame::Merge { .. } | PairFrame::Disjoint => {
                (a.clone(), b.clone())
            }
        }
    }

    /// `frame ∧ atom`: the atom on `Parallel` and `Opposing`, `after ∧ atom` on `Merge`,
    /// `false` on `Disjoint`.
    pub(crate) fn and(&self, atom: Bool) -> Bool {
        match self {
            PairFrame::Parallel { .. } | PairFrame::Opposing { .. } => atom,
            PairFrame::Merge { after, .. } => Bool::and(&[after, &atom]),
            PairFrame::Disjoint => Bool::from_bool(false),
        }
    }

    /// `frame ⟹ atom`: the atom on `Parallel` and `Opposing`, `after ⟹ atom` on `Merge`,
    /// `true` on `Disjoint`.
    pub(crate) fn implies(&self, atom: Bool) -> Bool {
        match self {
            PairFrame::Parallel { .. } | PairFrame::Opposing { .. } => atom,
            PairFrame::Merge { after, .. } => after.implies(&atom),
            PairFrame::Disjoint => Bool::from_bool(true),
        }
    }
}

/// The [`PairFrame`] of actors `a` and `b` at step `time`, from the relation of their paths in
/// the lane graph. An unknown path gives `Disjoint`. For `Merge`, both actors must be at or
/// past their merge points.
pub(crate) fn pair_frame(
    accessor: &dyn EncoderAccessor,
    a: &str,
    b: &str,
    time: usize,
) -> PairFrame {
    let relation = accessor
        .road_graph()
        .relation(accessor.actor_path(a), accessor.actor_path(b));
    match relation {
        Some(PairRelation::Parallel { offset }) => PairFrame::Parallel { offset: *offset },
        Some(PairRelation::Merge { point_a, point_b }) => PairFrame::Merge {
            offset: point_b - point_a,
            after: Bool::and(&[
                &accessor.get_s(a, time).ge(real_from_f64(*point_a)),
                &accessor.get_s(b, time).ge(real_from_f64(*point_b)),
            ]),
        },
        Some(PairRelation::Opposing { length }) => PairFrame::Opposing { length: *length },
        Some(PairRelation::Split { .. } | PairRelation::Crossing { .. } | PairRelation::None)
        | None => PairFrame::Disjoint,
    }
}

/// The "same lane" guard of the pair `a`, `b` at step `time`: the pair has a shared frame
/// (`frame`, from [`pair_frame`] for this pair and step), and the dynamic same-lane test
/// [`encode_same_lane_constraint`] holds. This is the one caller of that test outside
/// `encoder_utils.rs`. On `Disjoint` the guard is `false`.
pub(crate) fn same_lane_guard(
    accessor: &dyn EncoderAccessor,
    frame: &PairFrame,
    a: &str,
    b: &str,
    time: usize,
) -> Bool {
    if matches!(frame, PairFrame::Disjoint) {
        return Bool::from_bool(false);
    }
    // The lane ids are the same on each path of the straight road, thus the lane variables
    // need no map.
    let (d_a, d_b) = frame.d(accessor.get_d(a, time), accessor.get_d(b, time));
    frame.and(encode_same_lane_constraint(
        accessor.get_lane_var(a, time),
        accessor.get_lane_var(b, time),
        &d_a,
        &d_b,
        accessor.road_graph().band_width(accessor.actor_path(a), 0),
    ))
}

/// Closing-speed floor, in m/s, below which a pair is not treated as approaching.
///
/// The measures of `src/solver/measures.rs` use it in each form: the `Ttcgt` atom, the
/// `Approaching` atom, the optimizer conflicts and the `f64` TTC of the validator and the GIF
/// overlay. The pedestrian TTC uses it too: the `PedestrianTTCGT` guard and
/// `PedestrianTTCGuard` atom in Z3, and `pedestrian_step_metrics` in the validator. The objective must define TTC over exactly the states
/// the validator then measures it on, or the tool optimises one quantity and reports
/// another.
pub(crate) const TTC_CLOSING_SPEED_EPSILON: f64 = 0.01;
/// A breach is only a breach beyond the representation error.
///
/// The encoder asserts `distance >= min_distance` and
/// `gap >= min_ttc * closing_speed` as exact rationals, and it
/// asserts them non-strictly, so Z3 answers *on* the boundary:
/// `min_distance` comes back as exactly 5, `gap` as exactly
/// `3 * closing_speed`. Rendering those rationals as `f64` and then
/// *dividing* to recover a TTC does not round back to the same number — an
/// exactly-satisfying solution reports `2.999999999999999 < 3.00`, and the
/// validator called that a violation of a constraint the solver had
/// proved.
///
/// 1e-6 is the tolerance `tests/common/invariants.rs` uses for the same
/// reason and for the same quantities. It is the rational-to-double
/// rounding error, not an allowance for modelling error: the discrepancies
/// it excuses are ~1e-15.
pub(crate) const METRIC_TOL: f64 = 1e-6;
impl<B: Z3Backend + 'static> GenericEncoder<B> {
    /// Encode global max acceleration constraints (if specified)
    pub fn encode_acceleration_constraints(&mut self) {
        self.coord_encoder.encode_acceleration_constraints();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dsl::types::{
        ActorRole, ActorSpec, LaneChangeConfig, LaneChangeDirection, RoadSpec, ScenarioType,
        ValueOrRange,
    };
    use crate::ltl::formula::LTLFormula;
    use crate::solver::backend::SolverBackend;
    use crate::solver::encoder_utils::extract_real;
    use crate::solver::multi_solve::test_support::{encoder_with_formula, standard_encoder};
    use crate::test_support::{
        actor, cut_in_from_right_spec, road, spec, two_actor_diff_lane_spec,
        two_actor_same_lane_spec,
    };

    use z3::Config;

    /// The same head-on situation under each coordinate system: the ego on `road_fwd` in
    /// lane 0, the npc oncoming on `road_bwd` in lane 1. The closing speed of the pair is
    /// `v_ego + v_npc` (they approach each other). Each encoder gives `s_dot >= 0` on the
    /// path of each actor, and the measures map the two speeds onto one frame
    /// (`PairFrame::s_dot`). Thus the two encoders must give the same closing speed. Before
    /// the path pointed in the direction of travel, the bicycle `get_s_dot` gave the unsigned speed on the one shared path, and
    /// the bicycle closing speed was `|v_ego - v_npc|`.
    fn oncoming_spec(coord: crate::dsl::types::CoordinateSystem) -> ScenarioSpec {
        let mut spec = two_actor_same_lane_spec();
        spec.coordinate_system = coord;
        spec.road = Some(road(vec![1, -1]));
        spec.actors[0].lane = 0;
        spec.actors[0].initial_speed = ValueOrRange::Value(10.0);
        spec.actors[1].initial_speed = ValueOrRange::Value(8.0);
        spec.actors[1].position = ValueOrRange::Value(100.0);
        spec
    }

    /// The relative speed of the pair at `t = 0` on one frame
    /// (`measures::relative_speed`, the unsigned difference of the two speeds; the TTC reads
    /// `DirectedConflict::closing`), for the [`oncoming_spec`] built under `coord`.
    fn oncoming_closing_speed(coord: crate::dsl::types::CoordinateSystem) -> f64 {
        let cfg = Config::new();
        let mut closing = None;
        z3::with_z3_config(&cfg, || {
            let spec = oncoming_spec(coord);
            // The npc has no lane change, so the spec is not a valid cut-in: use the
            // full pipeline with no LTL goal.
            let encoder = encoder_with_formula(spec, SolverBackend::new(), &LTLFormula::True);
            assert_eq!(encoder.check(), SatResult::Sat);
            let model = encoder.get_model().unwrap();
            let speed = crate::solver::measures::relative_speed(&encoder, "ego", "npc", 0);
            closing = Some(extract_real(&model, &speed).unwrap());
        });
        closing.unwrap()
    }

    /// The actors start at `x = 250` and `x = 270` on the 300 m road: a backward actor drives
    /// towards `x = 0`, and 150 m at 15 m/s must stay on the path.
    fn backward_lane_change_spec(coord: crate::dsl::types::CoordinateSystem) -> ScenarioSpec {
        let params = || {
            Some(crate::dsl::types::BicycleParams {
                wheelbase: 2.7,
                max_steering_angle: 0.5,
                max_steering_rate: 0.5,
            })
        };
        let ego = ActorSpec {
            path: None,
            bicycle_params: params(),
            dimensions: None,
            ..actor(
                "ego",
                ActorRole::Ego,
                0,
                ValueOrRange::Value(250.0),
                ValueOrRange::Value(15.0),
            )
        };
        let npc = ActorSpec {
            path: None,
            lane_changes: vec![LaneChangeConfig {
                direction: LaneChangeDirection::Right,
                start_time: 2.5,
                duration: 3.0,
            }],
            bicycle_params: params(),
            dimensions: None,
            ..actor(
                "npc",
                ActorRole::Npc,
                1,
                ValueOrRange::Value(270.0),
                ValueOrRange::Value(15.0),
            )
        };
        ScenarioSpec {
            road: Some(road(vec![-1, -1, -1])),
            coordinate_system: coord,
            bicycle_config: Some(crate::dsl::types::BicycleConfig {
                default_wheelbase: 2.7,
                default_max_steering_angle: 0.5,
                default_max_steering_rate: 0.5,
            }),
            ..spec(ScenarioType::EnterLead, vec![ego, npc])
        }
    }

    /// The signed change of the world `y` of `npc` from `t = 0` to the horizon, under
    /// `coord`, for the [`backward_lane_change_spec`] built with that coordinate system.
    fn backward_lane_change_delta(coord: crate::dsl::types::CoordinateSystem) -> f64 {
        let cfg = Config::new();
        let mut delta = None;
        z3::with_z3_config(&cfg, || {
            let spec = backward_lane_change_spec(coord);
            // `LTLGenerator` rejects this spec as a cut-in: use the full pipeline
            // with no LTL goal. The lane change itself is not an LTL goal.
            let encoder = encoder_with_formula(spec, SolverBackend::new(), &LTLFormula::True);
            assert_eq!(encoder.check(), SatResult::Sat, "{coord:?} should be SAT");
            let model = encoder.get_model().unwrap();
            let scenario = encoder.extract_scenario(&model).unwrap();
            let npc = scenario.get_actor("npc").unwrap();
            let (first, last) = (&npc.states[0], npc.states.last().unwrap());
            delta = Some(last.position().y - first.position().y);
        });
        delta.unwrap()
    }

    /// `LaneChangeDirection::Right`/`Left` are the physical sides of the
    /// actor, not an absolute lane-index step (see the doc comment on
    /// `LaneChangeDirection` and `LateralFrame::lane_change_delta`: `Right` is
    /// the lane at the smaller `d` on the path of the actor).
    /// `backward_lane_change_spec` puts `npc` on `road_bwd`, performing a
    /// `Right` lane change on the *same* YAML under both coordinate systems;
    /// the two must move it the same way in the world.
    #[test]
    fn test_backward_actor_lane_change_direction_matches_across_coordinate_systems() {
        let cartesian_delta =
            backward_lane_change_delta(crate::dsl::types::CoordinateSystem::Cartesian);
        // The actor drives in `-x` (heading π). Its right is the heading
        // minus π/2, thus `+y`. A `Right` lane change is one `lane_width` of
        // +3.5 m in the world `y`: an *increase* of the lane index (1 to 2).
        assert!(
            (cartesian_delta - 3.5).abs() < 1e-6,
            "cartesian: backward actor's Right lane change should move to +y \
             (delta +3.5), got {cartesian_delta}"
        );

        let bicycle_delta =
            backward_lane_change_delta(crate::dsl::types::CoordinateSystem::Bicycle);
        assert!(
            (bicycle_delta - cartesian_delta).abs() < 1e-6,
            "bicycle's lane-change delta ({bicycle_delta}) must agree with cartesian's \
             ({cartesian_delta}) for the same backward-actor Right lane change: both must \
             treat Right/Left as the physical sides of the actor"
        );
    }

    #[test]
    fn test_bicycle_oncoming_closing_speed_matches_cartesian() {
        let cartesian_closing =
            oncoming_closing_speed(crate::dsl::types::CoordinateSystem::Cartesian);
        assert!(
            (cartesian_closing - 18.0).abs() < 1e-6,
            "cartesian closing speed should be v_ego + v_npc = 18.0 m/s, got {cartesian_closing}"
        );

        let bicycle_closing = oncoming_closing_speed(crate::dsl::types::CoordinateSystem::Bicycle);
        assert!(
            (bicycle_closing - cartesian_closing).abs() < 1e-6,
            "bicycle closing speed ({bicycle_closing}) must agree with cartesian's \
             ({cartesian_closing}) for the same head-on situation: get_s_dot must \
             return a signed velocity, not speed_v's unsigned magnitude"
        );
    }

    #[test]
    fn test_encode_initial_conditions() {
        let cfg = Config::new();
        z3::with_z3_config(&cfg, || {
            let encoder = standard_encoder(cut_in_from_right_spec());
            assert_eq!(encoder.check(), SatResult::Sat);
            let model = encoder.get_model().unwrap();

            let ego_pos = extract_real(&model, encoder.get_s("ego", 0)).unwrap();
            let npc_pos = extract_real(&model, encoder.get_s("npc", 0)).unwrap();
            let ego_spd = extract_real(&model, encoder.get_s_dot("ego", 0)).unwrap();

            assert!(
                (ego_pos - 50.0).abs() < 0.1,
                "ego_pos should be ~50.0, got {}",
                ego_pos
            );
            assert!(
                (ego_spd - 15.0).abs() < 0.1,
                "ego_speed should be ~15.0, got {}",
                ego_spd
            );
            assert!(
                (60.0..=80.0).contains(&npc_pos),
                "npc_pos should be in [60,80], got {}",
                npc_pos
            );
        });
    }

    #[test]
    fn test_lane_position_coupling() {
        let cfg = Config::new();
        z3::with_z3_config(&cfg, || {
            let encoder = standard_encoder(cut_in_from_right_spec());
            assert_eq!(encoder.check(), SatResult::Sat);
            let model = encoder.get_model().unwrap();

            // Ego in lane 1: py = 1 * 3.5 + 1.75 = 5.25. NPC in lane 0: py = 1.75.
            let ego_py = extract_real(&model, encoder.get_d("ego", 0)).unwrap();
            let npc_py = extract_real(&model, encoder.get_d("npc", 0)).unwrap();

            // Exact lane centres: lane*width + width/2 with width = 3.5.
            // A tolerance as wide as 0.5 m would also accept 1.70 / 5.20, which
            // is what a `half_width` built as `(lane_width * 5.0) as i64 / 10`
            // (17.5 truncated to 17) produces instead. 1e-9 is the exactness
            // Z3's rationals give.
            assert!(
                (ego_py - 5.25).abs() < 1e-9,
                "ego_py should be exactly 5.25, got {}",
                ego_py
            );
            assert!(
                (npc_py - 1.75).abs() < 1e-9,
                "npc_py should be exactly 1.75, got {}",
                npc_py
            );
        });
    }

    #[test]
    fn test_kinematics() {
        let cfg = Config::new();
        z3::with_z3_config(&cfg, || {
            let encoder = standard_encoder(cut_in_from_right_spec());
            assert_eq!(encoder.check(), SatResult::Sat);
            let model = encoder.get_model().unwrap();

            let px0 = extract_real(&model, encoder.get_s("ego", 0)).unwrap();
            let px1 = extract_real(&model, encoder.get_s("ego", 1)).unwrap();
            let vx0 = extract_real(&model, encoder.get_s_dot("ego", 0)).unwrap();
            let vx1 = extract_real(&model, encoder.get_s_dot("ego", 1)).unwrap();

            // px[1] = px[0] + vx[0]*dt + 0.5*ax[0]*dt^2 with dt = 0.5.
            // A forward-Euler form (px0 + vx0*0.5) would be short by
            // 0.5*ax*dt^2 whenever the solver picks a non-zero ax.
            // ax[0] = (vx[1] - vx[0]) / dt, since the velocity update is exact.
            let dt = 0.5;
            let ax0 = (vx1 - vx0) / dt;
            let expected = px0 + vx0 * dt + 0.5 * ax0 * dt * dt;
            assert!(
                (px1 - expected).abs() < 1e-9,
                "kinematic relation violated: px1={px1}, expected {expected} \
                 (px0={px0}, vx0={vx0}, ax0={ax0})"
            );
        });
    }

    #[test]
    fn test_full_cut_in_scenario() {
        let cfg = Config::new();
        z3::with_z3_config(&cfg, || {
            let encoder = standard_encoder(cut_in_from_right_spec());
            assert_eq!(
                encoder.check(),
                SatResult::Sat,
                "Full cut-in scenario should be satisfiable"
            );
            let model = encoder.get_model().unwrap();

            let ego_lane_0 = model.eval(encoder.get_lane_var("ego", 0), true).unwrap();
            let npc_lane_0 = model.eval(encoder.get_lane_var("npc", 0), true).unwrap();
            assert_eq!(ego_lane_0.to_string(), "1");
            assert_eq!(npc_lane_0.to_string(), "0");

            let npc_reaches_lane_1 = (0..=encoder.horizon).any(|t| {
                model
                    .eval(encoder.get_lane_var("npc", t), true)
                    .unwrap()
                    .to_string()
                    == "1"
            });
            assert!(npc_reaches_lane_1, "NPC should eventually change to lane 1");
        });
    }

    /// An actor cannot be in two lanes at one time step. Each row builds a fresh
    /// encoder.
    #[test]
    fn test_unsatisfiable_constraints() {
        use crate::ltl::formula::{LaneRef, Proposition};

        let in_lane = |lane| {
            LTLFormula::Atom(Proposition::InLane {
                actor: "ego".to_string(),
                lane: LaneRef::Index(lane),
            })
        };
        let rows = [
            (in_lane(0), SatResult::Sat),
            (in_lane(1), SatResult::Sat),
            (
                LTLFormula::And(Box::new(in_lane(0)), Box::new(in_lane(1))),
                SatResult::Unsat,
            ),
        ];
        for (formula, expected) in rows {
            let cfg = Config::new();
            z3::with_z3_config(&cfg, || {
                // Variables only, no other step: the initial conditions alone pin
                // the ego to lane 1, so they would make `InLane(ego, 0)` UNSAT
                // for a different reason.
                let mut encoder = Z3Encoder::new(two_actor_same_lane_spec());
                encoder.create_variables();
                encoder.encode_ltl(&formula);
                assert_eq!(encoder.check(), expected, "{formula:?}");
            });
        }
    }

    /// The forward-progress floor and the terminal-speed floor read `speed_limits.min()`
    /// when the actor sets it. The npc starts in `[8, 10]` m/s. Without
    /// `speed_limits`, the floors ask for a mean of 4 m/s over 5 s (20 m) and a final
    /// speed of 4 m/s. With `speed_limits: [2, 15]`, the author permits 2 m/s at every
    /// step and the floors ask for 1 m/s, so a slow npc is SAT. Each row adds one
    /// bound that only a slow npc meets.
    #[test]
    fn test_forward_progress_floors_yield_to_speed_limits() {
        type SlowBound = fn(&Z3Encoder) -> Bool;
        let travels_at_most_15_m = |encoder: &Z3Encoder| {
            let start = encoder.get_s("npc", 0).clone();
            let end = encoder.get_s("npc", encoder.horizon).clone();
            (&end - &start).le(real_from_f64(15.0))
        };
        let ends_at_most_3_m_s = |encoder: &Z3Encoder| {
            encoder
                .get_s_dot("npc", encoder.horizon)
                .le(real_from_f64(3.0))
        };
        let slow_bounds: [(&str, SlowBound); 2] = [
            ("displacement <= 15 m", travels_at_most_15_m),
            ("final speed <= 3 m/s", ends_at_most_3_m_s),
        ];
        for (name, slow_bound) in slow_bounds {
            for (speed_limits, expected) in [
                (None, SatResult::Unsat),
                (Some(ValueOrRange::Range([2.0, 15.0])), SatResult::Sat),
            ] {
                let cfg = Config::new();
                z3::with_z3_config(&cfg, || {
                    let mut spec = two_actor_diff_lane_spec();
                    spec.actors[1].initial_speed = ValueOrRange::Range([8.0, 10.0]);
                    spec.actors[1].speed_limits = speed_limits.clone();
                    // The npc has no lane change, so the spec is not a valid cut-in:
                    // use the full pipeline with no LTL goal.
                    let mut encoder =
                        encoder_with_formula(spec, SolverBackend::new(), &LTLFormula::True);
                    let bound = slow_bound(&encoder);
                    encoder.coord_encoder.backend_mut().assert(&bound);
                    assert_eq!(
                        encoder.check(),
                        expected,
                        "{name}, speed_limits {speed_limits:?}"
                    );
                });
            }
        }
    }

    /// An actor cannot drive past the end of its path (F-SWP33-5). The npc starts at 100 m
    /// at 15 m/s, thus it can reach 165 m after 5 s. On a road of 200 m that is legal (SAT).
    /// On a road of 160 m no answer puts the npc at 165 m (UNSAT). Before
    /// `encode_path_extent`, both rows were SAT.
    #[test]
    fn test_actor_cannot_pass_the_end_of_its_path() {
        for (road_length, expected) in [(200.0, SatResult::Sat), (160.0, SatResult::Unsat)] {
            let cfg = Config::new();
            z3::with_z3_config(&cfg, || {
                let mut spec = two_actor_diff_lane_spec();
                if let Some(RoadSpec::Straight(road)) = &mut spec.road {
                    road.road_length = Some(road_length);
                }
                let mut encoder =
                    encoder_with_formula(spec, SolverBackend::new(), &LTLFormula::True);
                let beyond = encoder
                    .get_s("npc", encoder.horizon)
                    .ge(real_from_f64(165.0));
                encoder.coord_encoder.backend_mut().assert(&beyond);
                assert_eq!(encoder.check(), expected, "road_length {road_length}");
            });
        }
    }

    // ===== Group 2: TTC constraint encoding =====

    /// `G(Ttcgt(ego, npc, 3))` on a same-lane pair where the ego closes at 5 m/s.
    /// A 50 m gap gives TTC 10 s at t = 0 (SAT). A 10 m gap gives TTC 2 s at
    /// t = 0 (UNSAT). The `True` row proves that the 10 m spec is SAT without
    /// the TTC bound.
    #[test]
    fn test_ttc_constraint_same_lane_approaching() {
        use crate::ltl::formula::Proposition;

        let ttc_gt_3 = LTLFormula::Atom(Proposition::Ttcgt {
            actor1: "ego".to_string(),
            actor2: "npc".to_string(),
            ttc: 3.0,
        })
        .always();
        let rows = [
            (100.0, ttc_gt_3.clone(), SatResult::Sat),
            (60.0, LTLFormula::True, SatResult::Sat),
            (60.0, ttc_gt_3, SatResult::Unsat),
        ];
        for (npc_position, formula, expected) in rows {
            let cfg = Config::new();
            z3::with_z3_config(&cfg, || {
                let mut spec = two_actor_same_lane_spec();
                spec.actors[1].position = ValueOrRange::Value(npc_position);
                // The npc has no lane change, so the spec is not a valid cut-in:
                // the test gives its own formula.
                let encoder = encoder_with_formula(spec, SolverBackend::new(), &formula);
                assert_eq!(
                    encoder.check(),
                    expected,
                    "npc at {npc_position} m, formula {formula:?}"
                );
            });
        }
    }

    #[test]
    fn test_ttc_constraint_different_lanes_unconstrained() {
        let cfg = Config::new();
        z3::with_z3_config(&cfg, || {
            use crate::ltl::formula::Proposition;

            // Actors in different lanes — TTC constraint is trivially satisfied.
            // Always TTC > 100.0 (very high threshold, but different lanes so no issue)
            let formula = LTLFormula::Atom(Proposition::Ttcgt {
                actor1: "ego".to_string(),
                actor2: "npc".to_string(),
                ttc: 100.0,
            })
            .always();
            // The npc has no lane change, so the spec is not a valid cut-in: the
            // test gives its own formula.
            let encoder =
                encoder_with_formula(two_actor_diff_lane_spec(), SolverBackend::new(), &formula);

            assert_eq!(encoder.check(), SatResult::Sat);
        });
    }
}
